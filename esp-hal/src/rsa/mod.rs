//! # RSA (Rivest–Shamir–Adleman) accelerator.
//!
//! ## Overview
//!
//! The RSA accelerator provides hardware support for high precision computation
//! used in various RSA asymmetric cipher algorithms by significantly reducing
//! their software complexity. Compared with RSA algorithms implemented solely
//! in software, this hardware accelerator can speed up RSA algorithms
//! significantly.
//!
//! ## Configuration
//!
//! The RSA accelerator also supports operands of different lengths, which
//! provides more flexibility during the computation.

#[cfg_attr(rsa_version = "1", path = "low_level/v1.rs")]
#[cfg_attr(rsa_version = "2", path = "low_level/v2.rs")]
#[cfg_attr(rsa_version = "3", path = "low_level/v3.rs")]
mod low_level;

use core::{marker::PhantomData, ptr::NonNull, task::Poll};

#[cfg(rsa_version = "1")]
use esp_sync::NonReentrantMutex;
use procmacros::{handler, ram};

use crate::{
    Async,
    Blocking,
    DriverMode,
    asynch::AtomicWaker,
    interrupt::InterruptHandler,
    pac,
    peripherals::{RSA, SYSTEM},
    rtc_cntl::WakeLock,
    system::{
        CryptoClockGuard,
        GenericPeripheralGuard,
        Peripheral as PeripheralEnable,
        PeripheralClockControl,
    },
    trm_markdown_link,
    work_queue::{self, Status, VTable, WorkQueue, WorkQueueDriver, WorkQueueFrontend},
};

/// RSA peripheral driver.
pub struct Rsa<'d, Dm: DriverMode> {
    rsa: RSA<'d>,
    // RSA configuration registers cannot be read reliably while an operation is in progress.
    config: Config,
    phantom: PhantomData<Dm>,
    _guard: RsaGuard,
}

/// RSA accelerator configuration.
///
/// The default is the most secure: constant time on and search acceleration off. The ESP32 has
/// neither option, so its `Config` is empty.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// Constant time operation for modular exponentiation.
    ///
    /// Turning it off makes modular exponentiation faster for an exponent with many 0 bits,
    /// and exposes the exponent to timing-based side-channel attacks. Turn it off only for a
    /// public exponent, such as when verifying a signature.
    ///
    /// Default value: `true`.
    #[cfg(not(rsa_version = "1"))]
    constant_time: bool,

    /// Search acceleration for modular exponentiation.
    ///
    /// Turning it on makes modular exponentiation faster by skipping the exponent's bits above
    /// its most significant set bit, and exposes the exponent's length. Turn it on only for a
    /// public exponent, such as when verifying a signature.
    ///
    /// Default value: `false`.
    #[cfg(not(rsa_version = "1"))]
    search_acceleration: bool,
}

#[cfg_attr(rsa_version = "1", expect(clippy::derivable_impls))]
impl Default for Config {
    fn default() -> Self {
        Self {
            #[cfg(not(rsa_version = "1"))]
            constant_time: true,
            #[cfg(not(rsa_version = "1"))]
            search_acceleration: false,
        }
    }
}

/// RSA configuration error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {}

// There are two distinct peripheral versions: ESP32, and all else. There is a naming split in the
// later devices, and they use different (memory size, operand size increment) parameters, but they
// are largely the same.

/// How many words are there in an operand size increment.
///
/// I.e. if the RSA hardware works with operands of 512, 1024, 1536, ... bits, the increment is 512
/// bits, or 16 words.
const WORDS_PER_INCREMENT: u32 = property!("rsa.size_increment") / 32;

struct RsaGuard {
    _guard: GenericPeripheralGuard<{ PeripheralEnable::Rsa as u8 }>,
    _clock_guard: CryptoClockGuard,
}

impl RsaGuard {
    fn new() -> Self {
        let _clock_guard = CryptoClockGuard::new();
        let _guard = GenericPeripheralGuard::new();
        cfg_select! {
            rsa_version = "1" => {
                SYSTEM::regs()
                    .rsa_pd_ctrl()
                    .modify(|_, w| w.rsa_pd().clear_bit());
            }
            esp32s31 => {
                SYSTEM::regs()
                    .rsa_mem_lp_ctrl()
                    .modify(|_, w| w.rsa_mem_lp_en().clear_bit());
            }
            _ => {
                SYSTEM::regs().rsa_pd_ctrl().modify(|_, w| {
                    w.rsa_mem_force_pd().clear_bit();
                    w.rsa_mem_force_pu().set_bit();
                    w.rsa_mem_pd().clear_bit()
                });
            }
        }

        Self {
            _guard,
            _clock_guard,
        }
    }
}

impl Drop for RsaGuard {
    fn drop(&mut self) {
        unsafe {
            // Stopping the peripheral's clock source pends an interrupt. Since the clocks
            // are stopped when the handler runs, we're not able to clear the interrupt flag,
            // which means the interrupt handler keeps getting triggered indefinitely.
            // To prevent this, we disable interrupts manually before stopping the peripheral.
            crate::peripherals::RSA::steal().disable_peri_interrupt_on_all_cores();
        }

        cfg_select! {
            rsa_version = "1" => {
                SYSTEM::regs()
                    .rsa_pd_ctrl()
                    .modify(|_, w| w.rsa_pd().set_bit());
            }
            esp32s31 => {
                SYSTEM::regs()
                    .rsa_mem_lp_ctrl()
                    .modify(|_, w| w.rsa_mem_lp_en().set_bit());
            }
            _ => {
                SYSTEM::regs().rsa_pd_ctrl().modify(|_, w| {
                    w.rsa_mem_force_pd().clear_bit();
                    w.rsa_mem_force_pu().clear_bit();
                    w.rsa_mem_pd().set_bit()
                });
            }
        }
    }
}

impl<'d> Rsa<'d, Blocking> {
    /// Creates a new instance in [Blocking] mode, with the given configuration.
    ///
    /// Optionally an interrupt handler can be bound.
    pub fn new(rsa: RSA<'d>, config: Config) -> Result<Self, ConfigError> {
        let this = Self {
            rsa,
            config,
            phantom: PhantomData,
            _guard: RsaGuard::new(),
        };

        while !this.ready() {}

        this.write_config(&this.config);
        Ok(this)
    }

    /// Reconfigures the RSA driver to operate in asynchronous mode.
    pub fn into_async(mut self) -> Rsa<'d, Async> {
        self.set_interrupt_handler(rsa_interrupt_handler);
        self.enable_disable_interrupt(true);

        Rsa {
            rsa: self.rsa,
            config: self.config,
            phantom: PhantomData,
            _guard: self._guard,
        }
    }

    /// Enables or disables the RSA interrupt.
    ///
    /// When enabled rsa peripheral would generate an interrupt when a operation
    /// is finished.
    pub fn enable_disable_interrupt(&mut self, enable: bool) {
        self.internal_enable_disable_interrupt(enable);
    }

    /// Registers an interrupt handler for the RSA peripheral.
    ///
    /// Replaces any previously registered interrupt handlers.
    #[instability::unstable]
    pub fn set_interrupt_handler(&mut self, handler: InterruptHandler) {
        self.rsa.disable_peri_interrupt_on_all_cores();
        self.rsa.bind_peri_interrupt(handler);
    }
}

impl crate::private::Sealed for Rsa<'_, Blocking> {}

#[instability::unstable]
impl crate::interrupt::InterruptConfigurable for Rsa<'_, Blocking> {
    fn set_interrupt_handler(&mut self, handler: InterruptHandler) {
        self.set_interrupt_handler(handler);
    }
}

impl<'d> Rsa<'d, Async> {
    fn abort(&mut self) {
        let mut reset = || {
            PeripheralClockControl::reset(PeripheralEnable::Rsa);
            while !self.ready() {}
            self.clear_interrupt();
        };

        cfg_select! {
            rsa_version = "1" => SIGNALED.with(|signaled| {
                // Serialize reset with the interrupt handler's completion register access.
                reset();
                *signaled = false;
            }),
            _ => reset(),
        }
        self.write_config(&self.config);
    }

    /// Reconfigures the RSA driver to operate in [`Blocking`] mode.
    pub fn into_blocking(self) -> Rsa<'d, Blocking> {
        self.internal_enable_disable_interrupt(false);
        self.rsa.disable_peri_interrupt_on_all_cores();

        Rsa {
            rsa: self.rsa,
            config: self.config,
            phantom: PhantomData,
            _guard: self._guard,
        }
    }
}

impl<'d, Dm: DriverMode> Rsa<'d, Dm> {
    fn internal_enable_disable_interrupt(&self, enable: bool) {
        low_level::enable_disable_interrupt(self.regs(), enable);
    }

    fn regs(&self) -> &pac::rsa::RegisterBlock {
        self.rsa.register_block()
    }

    /// Returns whether RSA memory blocks are initialized after reset.
    fn ready(&self) -> bool {
        low_level::ready(self.regs())
    }

    /// Starts the modular exponentiation operation.
    fn start_modexp(&self) {
        self.start_operation(low_level::start_modexp);
    }

    /// Starts the multiplication operation.
    fn start_multi(&self) {
        self.start_operation(low_level::start_multi);
    }

    /// Starts the modular multiplication operation.
    fn start_modmulti(&self) {
        self.start_operation(low_level::start_modmulti);
    }

    fn start_operation(&self, start: impl FnOnce(&pac::rsa::RegisterBlock)) {
        cfg_select! {
            rsa_version = "1" => SIGNALED.with(|signaled| {
                *signaled = false;
                start(self.regs());
            }),
            _ => start(self.regs()),
        }
    }

    /// Clears the RSA interrupt flag.
    fn clear_interrupt(&mut self) {
        low_level::clear_interrupt(self.regs());
    }

    /// Returns whether the RSA peripheral is idle.
    fn is_idle(&self) -> bool {
        cfg_select! {
            rsa_version = "1" => {
                SIGNALED.with(|signaled| *signaled || low_level::is_idle(self.regs()))
            }
            _ => low_level::is_idle(self.regs()),
        }
    }

    fn wait_for_idle(&mut self) {
        while !self.is_idle() {}
        self.clear_interrupt();
    }

    /// Writes the result size of the multiplication.
    fn write_multi_mode(&mut self, mode: u32, modular: bool) {
        low_level::write_multi_mode(self.regs(), mode, modular);
    }

    /// Writes the result size of the modular exponentiation.
    fn write_modexp_mode(&mut self, mode: u32) {
        low_level::write_modexp_mode(self.regs(), mode);
    }

    fn write_operand_b(&mut self, operand: &[u32]) {
        for (reg, op) in self.regs().y_mem_iter().zip(operand.iter().copied()) {
            reg.write(|w| unsafe { w.bits(op) });
        }
    }

    fn write_modulus(&mut self, modulus: &[u32]) {
        for (reg, op) in self.regs().m_mem_iter().zip(modulus.iter().copied()) {
            reg.write(|w| unsafe { w.bits(op) });
        }
    }

    fn write_mprime(&mut self, m_prime: u32) {
        self.regs().m_prime().write(|w| unsafe { w.bits(m_prime) });
    }

    fn write_operand_a(&mut self, operand: &[u32]) {
        for (reg, op) in self.regs().x_mem_iter().zip(operand.iter().copied()) {
            reg.write(|w| unsafe { w.bits(op) });
        }
    }

    fn write_multi_operand_b(&mut self, operand: &[u32]) {
        for (reg, op) in self
            .regs()
            .z_mem_iter()
            .skip(operand.len())
            .zip(operand.iter().copied())
        {
            reg.write(|w| unsafe { w.bits(op) });
        }
    }

    fn write_r(&mut self, r: &[u32]) {
        for (reg, op) in self.regs().z_mem_iter().zip(r.iter().copied()) {
            reg.write(|w| unsafe { w.bits(op) });
        }
    }

    fn read_out(&self, outbuf: &mut [u32]) {
        for (reg, op) in self.regs().z_mem_iter().zip(outbuf.iter_mut()) {
            *op = reg.read().bits();
        }

        #[cfg(clear_crypto_secrets)]
        self.clear_secrets();
    }

    /// Removes the operands and intermediate results from the peripheral.
    #[cfg(clear_crypto_secrets)]
    fn clear_secrets(&self) {
        for reg in self.regs().x_mem_iter() {
            reg.write(|w| unsafe { w.bits(0) });
        }
        for reg in self.regs().y_mem_iter() {
            reg.write(|w| unsafe { w.bits(0) });
        }
        for reg in self.regs().z_mem_iter() {
            reg.write(|w| unsafe { w.bits(0) });
        }
        for reg in self.regs().m_mem_iter() {
            reg.write(|w| unsafe { w.bits(0) });
        }
    }

    fn read_results(&mut self, outbuf: &mut [u32]) {
        self.wait_for_idle();
        self.read_out(outbuf);
    }

    /// Applies a new configuration.
    ///
    /// For more information on the options, refer to the
    #[doc = trm_markdown_link!("rsa")]
    pub fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.config = *config;
        self.write_config(config);
        Ok(())
    }

    fn write_config(&self, _config: &Config) {
        #[cfg(not(rsa_version = "1"))]
        {
            self.regs()
                .constant_time()
                .write(|w| w.constant_time().bit(_config.constant_time));
            self.regs()
                .search_enable()
                .write(|w| w.search_enable().bit(_config.search_acceleration));
        }
    }

    /// Sets the search position in the RSA hardware.
    #[cfg(not(rsa_version = "1"))]
    fn write_search_position(&mut self, search_position: u32) {
        self.regs()
            .search_pos()
            .write(|w| unsafe { w.bits(search_position) });
    }
}

/// Defines the input size of an RSA operation.
pub trait RsaMode: crate::private::Sealed {
    /// The input data type used for the operation.
    type InputType: AsRef<[u32]> + AsMut<[u32]>;
}

/// Defines the output type of RSA multiplications.
pub trait Multi: RsaMode {
    /// The type of the output produced by the operation.
    type OutputType: AsRef<[u32]> + AsMut<[u32]>;
}

/// Defines the exponentiation and multiplication lengths for RSA operations.
pub mod operand_sizes {
    for_each_rsa_exponentiation!(
        ($x:literal) => {
            paste::paste! {
                #[doc = concat!(stringify!($x), "-bit RSA operation.")]
                pub struct [<Op $x>];

                impl crate::private::Sealed for [<Op $x>] {}
                impl crate::rsa::RsaMode for [<Op $x>] {
                    type InputType = [u32; $x / 32];
                }
            }
        };
    );

    for_each_rsa_multiplication!(
        ($x:literal) => {
            impl crate::rsa::Multi for paste::paste!( [<Op $x>] ) {
                type OutputType = [u32; $x * 2 / 32];
            }
        };
    );
}

/// Support for the RSA peripheral's modular exponentiation feature that could be
/// used to find the `(base ^ exponent) mod modulus`.
///
/// Operands are equal-length arrays of `u32` words, least significant word first.
pub struct RsaModularExponentiation<'a, 'd, T: RsaMode, Dm: DriverMode> {
    rsa: &'a mut Rsa<'d, Dm>,
    exponent: &'a T::InputType,
    modulus: &'a T::InputType,
    m_prime: u32,
}

impl<'a, 'd, T: RsaMode, Dm: DriverMode, const N: usize> RsaModularExponentiation<'a, 'd, T, Dm>
where
    T: RsaMode<InputType = [u32; N]>,
{
    /// Creates a new modular exponentiation operation.
    ///
    /// Borrows `exponent` and `modulus` for as long as this object is in use.
    ///
    /// `m_prime` could be calculated using `-(modular multiplicative inverse of
    /// modulus) mod 2^32`.
    ///
    /// For more information refer to the
    #[doc = trm_markdown_link!("rsa")]
    pub fn new(
        rsa: &'a mut Rsa<'d, Dm>,
        exponent: &'a T::InputType,
        modulus: &'a T::InputType,
        m_prime: u32,
    ) -> Self {
        Self {
            rsa,
            exponent,
            modulus,
            m_prime,
        }
    }

    fn set_up_exponentiation(&mut self, base: &T::InputType, r: &T::InputType) {
        self.rsa
            .write_modexp_mode(N as u32 / WORDS_PER_INCREMENT - 1);
        self.rsa.write_operand_b(self.exponent);
        self.rsa.write_modulus(self.modulus);
        self.rsa.write_mprime(self.m_prime);

        #[cfg(not(rsa_version = "1"))]
        if self.rsa.config.search_acceleration {
            self.rsa
                .write_search_position(Self::find_search_pos(self.exponent));
        }

        self.rsa.write_operand_a(base);
        self.rsa.write_r(r);
    }

    /// Starts the modular exponentiation operation.
    ///
    /// `r` can be calculated using `2 ^ ( bitlength * 2 ) mod modulus`.
    ///
    /// For more information refer to the
    #[doc = trm_markdown_link!("rsa")]
    pub fn start_exponentiation(&mut self, base: &T::InputType, r: &T::InputType) {
        self.set_up_exponentiation(base, r);
        self.rsa.start_modexp();
    }

    /// Reads the result to the given buffer.
    ///
    /// This is a blocking function: it waits for the RSA operation to complete,
    /// then reads the results into the provided buffer. `start_exponentiation` must be
    /// called before calling this function.
    pub fn read_results(&mut self, outbuf: &mut T::InputType) {
        self.rsa.read_results(outbuf);
    }

    #[cfg(not(rsa_version = "1"))]
    fn find_search_pos(exponent: &T::InputType) -> u32 {
        for (i, byte) in exponent.iter().rev().enumerate() {
            if *byte == 0 {
                continue;
            }
            return (exponent.len() * 32) as u32 - (byte.leading_zeros() + i as u32 * 32) - 1;
        }
        0
    }
}

/// Support for the RSA peripheral's modular multiplication feature that could be
/// used to find the `(operand a * operand b) mod modulus`.
///
/// Operands are equal-length arrays of `u32` words, least significant word first.
pub struct RsaModularMultiplication<'a, 'd, T, Dm>
where
    T: RsaMode,
    Dm: DriverMode,
{
    rsa: &'a mut Rsa<'d, Dm>,
    operand_a: &'a T::InputType,
    modulus: &'a T::InputType,
    r: &'a T::InputType,
    m_prime: u32,
}

impl<'a, 'd, T, Dm, const N: usize> RsaModularMultiplication<'a, 'd, T, Dm>
where
    T: RsaMode<InputType = [u32; N]>,
    Dm: DriverMode,
{
    /// Creates a new modular multiplication operation.
    ///
    /// Borrows `operand_a`, `modulus`, and `r` for as long as this object is in use.
    ///
    /// - `r` can be calculated using `2 ^ ( bitlength * 2 ) mod modulus`.
    /// - `m_prime` can be calculated using `-(modular multiplicative inverse of modulus) mod 2^32`.
    ///
    /// For more information refer to the
    #[doc = trm_markdown_link!("rsa")]
    pub fn new(
        rsa: &'a mut Rsa<'d, Dm>,
        operand_a: &'a T::InputType,
        modulus: &'a T::InputType,
        r: &'a T::InputType,
        m_prime: u32,
    ) -> Self {
        Self {
            rsa,
            operand_a,
            modulus,
            r,
            m_prime,
        }
    }

    fn set_up_modular_multiplication(&mut self) {
        self.rsa
            .write_multi_mode(N as u32 / WORDS_PER_INCREMENT - 1, true);
        self.rsa.write_mprime(self.m_prime);
        self.rsa.write_modulus(self.modulus);
        self.rsa.write_operand_a(self.operand_a);
        self.rsa.write_r(self.r);
    }

    /// Starts the modular multiplication operation.
    ///
    /// For more information refer to the
    #[doc = trm_markdown_link!("rsa")]
    pub fn start_modular_multiplication(&mut self, operand_b: &T::InputType) {
        self.set_up_modular_multiplication();
        cfg_select! {
            rsa_version = "1" => {
                self.rsa.start_multi();
                self.rsa.wait_for_idle();
                self.rsa.write_operand_a(operand_b);
            }
            _ => self.rsa.write_operand_b(operand_b),
        }
        self.rsa.start_modmulti();
    }

    /// Reads the result to the given buffer.
    ///
    /// This is a blocking function: it waits for the RSA operation to complete,
    /// then reads the results into the provided buffer. `start_modular_multiplication` must be
    /// called before calling this function.
    pub fn read_results(&mut self, outbuf: &mut T::InputType) {
        self.rsa.read_results(outbuf);
    }
}

/// Support for the RSA peripheral's large number multiplication feature that could
/// be used to find the `operand a * operand b`.
///
/// Operands are equal-length arrays of `u32` words, least significant word first.
pub struct RsaMultiplication<'a, 'd, T, Dm>
where
    T: RsaMode + Multi,
    Dm: DriverMode,
{
    rsa: &'a mut Rsa<'d, Dm>,
    operand_a: &'a T::InputType,
}

impl<'a, 'd, T, Dm, const N: usize> RsaMultiplication<'a, 'd, T, Dm>
where
    T: RsaMode<InputType = [u32; N]>,
    T: Multi,
    Dm: DriverMode,
{
    /// Creates a new multiplication operation.
    ///
    /// Borrows `operand_a` for as long as this object is in use.
    pub fn new(rsa: &'a mut Rsa<'d, Dm>, operand_a: &'a T::InputType) -> Self {
        Self { rsa, operand_a }
    }

    /// Starts the multiplication operation.
    pub fn start_multiplication(&mut self, operand_b: &T::InputType) {
        self.set_up_multiplication(operand_b);
        self.rsa.start_multi();
    }

    /// Reads the result to the given buffer.
    ///
    /// This is a blocking function: it waits for the RSA operation to complete,
    /// then reads the results into the provided buffer. `start_multiplication` must be
    /// called before calling this function.
    pub fn read_results<const O: usize>(&mut self, outbuf: &mut T::OutputType)
    where
        T: Multi<OutputType = [u32; O]>,
    {
        self.rsa.read_results(outbuf);
    }

    fn set_up_multiplication(&mut self, operand_b: &T::InputType) {
        // Non-modular multiplication result is twice as wide as its operands.
        self.rsa
            .write_multi_mode(2 * N as u32 / WORDS_PER_INCREMENT - 1, false);
        self.rsa.write_operand_a(self.operand_a);
        self.rsa.write_multi_operand_b(operand_b);
    }
}

static WAKER: AtomicWaker = AtomicWaker::new();
#[cfg(rsa_version = "1")]
static SIGNALED: NonReentrantMutex<bool> = NonReentrantMutex::new(false);

/// An in-flight RSA operation.
#[must_use = "futures do nothing unless you `.await` or poll them"]
struct RsaFuture<'a, 'd> {
    driver: &'a mut Rsa<'d, Async>,
    finished: bool,
    _wake_lock: WakeLock,
}

impl<'a, 'd> RsaFuture<'a, 'd> {
    fn start(driver: &'a mut Rsa<'d, Async>, start: impl FnOnce(&Rsa<'d, Async>)) -> Self {
        let wake_lock = WakeLock::new();
        driver.internal_enable_disable_interrupt(true);
        start(driver);

        Self {
            driver,
            finished: false,
            _wake_lock: wake_lock,
        }
    }

    fn is_done(&self) -> bool {
        cfg_select! {
            rsa_version = "1" => SIGNALED.with(|signaled| *signaled),
            _ => self.driver.is_idle(),
        }
    }
}

impl Drop for RsaFuture<'_, '_> {
    fn drop(&mut self) {
        self.driver.internal_enable_disable_interrupt(false);
        if self.finished {
            self.driver.clear_interrupt();
        } else {
            self.driver.abort();
        }
    }
}

impl core::future::Future for RsaFuture<'_, '_> {
    type Output = ();

    fn poll(
        mut self: core::pin::Pin<&mut Self>,
        cx: &mut core::task::Context<'_>,
    ) -> core::task::Poll<Self::Output> {
        WAKER.register(cx.waker());
        if self.is_done() {
            self.finished = true;
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    }
}

impl<T: RsaMode, const N: usize> RsaModularExponentiation<'_, '_, T, Async>
where
    T: RsaMode<InputType = [u32; N]>,
{
    /// Asynchronously performs an RSA modular exponentiation operation.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping a pending future aborts the operation and leaves `outbuf` unchanged.
    /// You can retry the operation.
    pub async fn exponentiation(
        &mut self,
        base: &T::InputType,
        r: &T::InputType,
        outbuf: &mut T::InputType,
    ) {
        self.set_up_exponentiation(base, r);
        RsaFuture::start(self.rsa, Rsa::start_modexp).await;
        self.rsa.read_out(outbuf);
    }
}

impl<T: RsaMode, const N: usize> RsaModularMultiplication<'_, '_, T, Async>
where
    T: RsaMode<InputType = [u32; N]>,
{
    /// Asynchronously performs an RSA modular multiplication operation.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping a pending future aborts the operation and leaves `outbuf` unchanged.
    /// You can retry the operation.
    pub async fn modular_multiplication(
        &mut self,
        operand_b: &T::InputType,
        outbuf: &mut T::InputType,
    ) {
        self.set_up_modular_multiplication();
        cfg_select! {
            rsa_version = "1" => {
                RsaFuture::start(self.rsa, Rsa::start_multi).await;
                self.rsa.write_operand_a(operand_b);
            }
            _ => self.rsa.write_operand_b(operand_b),
        }

        RsaFuture::start(self.rsa, Rsa::start_modmulti).await;
        self.rsa.read_out(outbuf);
    }
}

impl<T: RsaMode + Multi, const N: usize> RsaMultiplication<'_, '_, T, Async>
where
    T: RsaMode<InputType = [u32; N]>,
{
    /// Asynchronously performs an RSA multiplication operation.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping a pending future aborts the operation and leaves `outbuf` unchanged.
    /// You can retry the operation.
    pub async fn multiplication<const O: usize>(
        &mut self,
        operand_b: &T::InputType,
        outbuf: &mut T::OutputType,
    ) where
        T: Multi<OutputType = [u32; O]>,
    {
        self.set_up_multiplication(operand_b);
        RsaFuture::start(self.rsa, Rsa::start_multi).await;
        self.rsa.read_out(outbuf);
    }
}

#[handler]
/// Interrupt handler for RSA.
pub(super) fn rsa_interrupt_handler() {
    let rsa = RSA::regs();

    cfg_select! {
        rsa_version = "1" => SIGNALED.with(|signaled| {
            // A blocking read may have already acknowledged this interrupt.
            if low_level::is_idle(rsa) {
                *signaled = true;
                low_level::clear_interrupt(rsa);
            }
        }),
        _ => low_level::clear_interrupt(rsa),
    }

    WAKER.wake();
}

static RSA_WORK_QUEUE: WorkQueue<RsaWorkItem> = WorkQueue::new();
const RSA_VTABLE: VTable<RsaWorkItem> = VTable {
    post: |driver, item| {
        // Start processing immediately.
        let driver = unsafe { RsaBackend::from_raw(driver) };
        Some(driver.process_item(item))
    },
    poll: |driver, item| {
        let driver = unsafe { RsaBackend::from_raw(driver) };
        driver.process_item(item)
    },
    cancel: |driver, item| {
        let driver = unsafe { RsaBackend::from_raw(driver) };
        driver.cancel(item)
    },
    stop: |driver| {
        let driver = unsafe { RsaBackend::from_raw(driver) };
        driver.deinitialize()
    },
};

#[derive(Default)]
enum RsaBackendState<'d> {
    #[default]
    Idle,
    Initializing(Rsa<'d, Blocking>),
    Ready(Rsa<'d, Blocking>),
    #[cfg(rsa_version = "1")]
    ModularMultiplicationRoundOne(Rsa<'d, Blocking>),
    Processing(Rsa<'d, Blocking>),
}

#[procmacros::doc_replace]
/// RSA processing backend.
///
/// The backend processes work items placed in the RSA work queue. The backend needs to be created
/// and started for operations to be processed. Operations can be performed on the RSA accelerator
/// without carrying around the peripheral singleton, or the driver.
///
/// The [`RsaContext`] struct can enqueue work items that this backend will process.
///
/// # Examples
///
/// ```rust, no_run
/// # {before_snippet}
/// use esp_hal::rsa::{RsaBackend, RsaContext, operand_sizes::Op512};
/// #
/// let mut rsa_backend = RsaBackend::new(peripherals.RSA);
/// let _driver = rsa_backend.start();
///
/// async fn perform_512bit_big_number_multiplication(
///     operand_a: &[u32; 16],
///     operand_b: &[u32; 16],
///     result: &mut [u32; 32],
/// ) {
///     let mut rsa = RsaContext::new();
///
///     let mut handle = rsa.multiply::<Op512>(operand_a, operand_b, result);
///     handle.wait().await;
/// }
/// # {after_snippet}
/// ```
pub struct RsaBackend<'d> {
    peri: RSA<'d>,
    state: RsaBackendState<'d>,
}

impl<'d> RsaBackend<'d> {
    #[procmacros::doc_replace]
    /// Creates a new RSA backend.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::rsa::RsaBackend;
    /// #
    /// let mut rsa = RsaBackend::new(peripherals.RSA);
    /// # {after_snippet}
    /// ```
    pub fn new(rsa: RSA<'d>) -> Self {
        Self {
            peri: rsa,
            state: RsaBackendState::Idle,
        }
    }

    #[procmacros::doc_replace]
    /// Registers the RSA driver to process RSA operations.
    ///
    /// The driver stops operating when the returned object is dropped.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::rsa::RsaBackend;
    /// #
    /// let mut rsa = RsaBackend::new(peripherals.RSA);
    /// // Start the backend, which allows processing RSA operations.
    /// let _backend = rsa.start();
    /// # {after_snippet}
    /// ```
    pub fn start(&mut self) -> RsaWorkQueueDriver<'_, 'd> {
        RsaWorkQueueDriver {
            inner: WorkQueueDriver::new(self, RSA_VTABLE, &RSA_WORK_QUEUE),
        }
    }

    // WorkQueue callbacks. They may run in any context.

    unsafe fn from_raw<'any>(ptr: NonNull<()>) -> &'any mut Self {
        unsafe { ptr.cast::<RsaBackend<'_>>().as_mut() }
    }

    fn process_item(&mut self, item: &mut RsaWorkItem) -> work_queue::Poll {
        // Use `low_level` here. `Rsa::is_idle` and `Rsa::start_*` use `SIGNALED`, which only
        // `rsa_interrupt_handler` updates.
        match core::mem::take(&mut self.state) {
            RsaBackendState::Idle => {
                let driver = Rsa {
                    rsa: unsafe { self.peri.clone_unchecked() },
                    config: Config::default(),
                    phantom: PhantomData,
                    _guard: RsaGuard::new(),
                };
                self.state = RsaBackendState::Initializing(driver);
                work_queue::Poll::Pending(true)
            }
            RsaBackendState::Initializing(mut rsa) => {
                // Wait for the peripheral to finish initializing. Ideally we need a way to
                // instruct the work queue to wake the polling task immediately.
                self.state = if rsa.ready() {
                    rsa.set_interrupt_handler(rsa_work_queue_handler);
                    low_level::clear_interrupt(rsa.regs());
                    rsa.enable_disable_interrupt(true);
                    RsaBackendState::Ready(rsa)
                } else {
                    RsaBackendState::Initializing(rsa)
                };
                work_queue::Poll::Pending(true)
            }
            RsaBackendState::Ready(mut rsa) => {
                rsa.write_config(&item.config);

                match item.operation {
                    RsaOperation::Multiplication { x, y } => {
                        let n = x.len() as u32;
                        rsa.write_operand_a(unsafe { x.as_ref() });

                        // Non-modular multiplication result is twice as wide as its operands.
                        rsa.write_multi_mode(2 * n / WORDS_PER_INCREMENT - 1, false);
                        rsa.write_multi_operand_b(unsafe { y.as_ref() });
                        low_level::start_multi(rsa.regs());
                    }

                    RsaOperation::ModularMultiplication {
                        x,
                        #[cfg(not(rsa_version = "1"))]
                        y,
                        m,
                        m_prime,
                        r: r_inv,
                        ..
                    } => {
                        let n = x.len() as u32;
                        rsa.write_operand_a(unsafe { x.as_ref() });

                        rsa.write_multi_mode(n / WORDS_PER_INCREMENT - 1, true);

                        #[cfg(not(rsa_version = "1"))]
                        rsa.write_operand_b(unsafe { y.as_ref() });

                        rsa.write_modulus(unsafe { m.as_ref() });
                        rsa.write_mprime(m_prime);
                        rsa.write_r(unsafe { r_inv.as_ref() });

                        low_level::start_modmulti(rsa.regs());

                        #[cfg(rsa_version = "1")]
                        {
                            // ESP32 requires a two-step process where Y needs to be written to the
                            // X memory.
                            self.state = RsaBackendState::ModularMultiplicationRoundOne(rsa);

                            return work_queue::Poll::Pending(false);
                        }
                    }
                    RsaOperation::ModularExponentiation {
                        x,
                        y,
                        m,
                        m_prime,
                        r_inv,
                    } => {
                        let n = x.len() as u32;
                        rsa.write_operand_a(unsafe { x.as_ref() });

                        rsa.write_modexp_mode(n / WORDS_PER_INCREMENT - 1);
                        rsa.write_operand_b(unsafe { y.as_ref() });
                        rsa.write_modulus(unsafe { m.as_ref() });
                        rsa.write_mprime(m_prime);
                        rsa.write_r(unsafe { r_inv.as_ref() });

                        #[cfg(not(rsa_version = "1"))]
                        if item.config.search_acceleration {
                            fn find_search_pos(exponent: &[u32]) -> u32 {
                                for (i, byte) in exponent.iter().rev().enumerate() {
                                    if *byte == 0 {
                                        continue;
                                    }
                                    return (exponent.len() * 32) as u32
                                        - (byte.leading_zeros() + i as u32 * 32)
                                        - 1;
                                }
                                0
                            }
                            rsa.write_search_position(find_search_pos(unsafe { y.as_ref() }));
                        }

                        low_level::start_modexp(rsa.regs());
                    }
                }

                self.state = RsaBackendState::Processing(rsa);

                work_queue::Poll::Pending(false)
            }

            #[cfg(rsa_version = "1")]
            RsaBackendState::ModularMultiplicationRoundOne(mut rsa) => {
                if low_level::is_idle(rsa.regs()) {
                    let RsaOperation::ModularMultiplication { y, .. } = item.operation else {
                        unreachable!();
                    };

                    low_level::clear_interrupt(rsa.regs());

                    // Y needs to be written to the X memory.
                    rsa.write_operand_a(unsafe { y.as_ref() });
                    low_level::start_modmulti(rsa.regs());

                    self.state = RsaBackendState::Processing(rsa);
                } else {
                    // Wait for the operation to complete
                    self.state = RsaBackendState::ModularMultiplicationRoundOne(rsa);
                }
                work_queue::Poll::Pending(false)
            }

            RsaBackendState::Processing(rsa) => {
                if low_level::is_idle(rsa.regs()) {
                    low_level::clear_interrupt(rsa.regs());
                    rsa.read_out(unsafe { item.result.as_mut() });

                    self.state = RsaBackendState::Ready(rsa);
                    work_queue::Poll::Ready(Status::Completed)
                } else {
                    self.state = RsaBackendState::Processing(rsa);
                    work_queue::Poll::Pending(false)
                }
            }
        }
    }

    fn cancel(&mut self, _item: &mut RsaWorkItem) {
        // Drop the driver to reset it. We don't read the result, so the work item remains
        // unchanged, effectively cancelling it.
        self.state = RsaBackendState::Idle;
    }

    fn deinitialize(&mut self) {
        self.state = RsaBackendState::Idle;
    }
}

/// An active work queue driver.
///
/// This object must be kept around, otherwise RSA operations will never complete.
///
/// For a usage example, see [`RsaBackend`].
pub struct RsaWorkQueueDriver<'t, 'd> {
    inner: WorkQueueDriver<'t, RsaBackend<'d>, RsaWorkItem>,
}

impl<'t, 'd> RsaWorkQueueDriver<'t, 'd> {
    /// Finishes processing the current work queue item, then stops the driver.
    pub fn stop(self) -> impl Future<Output = ()> {
        self.inner.stop()
    }
}

#[derive(Clone)]
struct RsaWorkItem {
    config: Config,

    // The operation to execute.
    operation: RsaOperation,
    result: NonNull<[u32]>,
}

unsafe impl Sync for RsaWorkItem {}
unsafe impl Send for RsaWorkItem {}

#[derive(Clone)]
enum RsaOperation {
    // Z = X * Y
    // len(Z) = len(X) + len(Y)
    Multiplication {
        x: NonNull<[u32]>,
        y: NonNull<[u32]>,
    },
    // Z = X * Y mod M
    ModularMultiplication {
        x: NonNull<[u32]>,
        y: NonNull<[u32]>,
        m: NonNull<[u32]>,
        r: NonNull<[u32]>,
        m_prime: u32,
    },
    // Z = X ^ Y mod M
    ModularExponentiation {
        x: NonNull<[u32]>,
        y: NonNull<[u32]>,
        m: NonNull<[u32]>,
        r_inv: NonNull<[u32]>,
        m_prime: u32,
    },
}

#[handler]
#[ram]
fn rsa_work_queue_handler() {
    // Only `process_item` clears the interrupt. A clear here can drop the completion of the
    // operation that `process` started.
    RSA_WORK_QUEUE.process();
}

/// An RSA work queue user.
///
/// This object allows performing [big number multiplication][Self::multiply], [big number modular
/// multiplication][Self::modular_multiply] and [big number modular
/// exponentiation][Self::modular_exponentiate] with hardware acceleration. To perform these
/// operations, the [`RsaBackend`] must be started, otherwise these operations will never complete.
#[cfg_attr(
    not(rsa_version = "1"),
    doc = " \nThe context is created with a secure configuration by default. You can enable hardware acceleration
    options using [enable_search_acceleration][Self::enable_search_acceleration] and
    [enable_acceleration][Self::enable_acceleration] when appropriate."
)]
#[derive(Clone)]
pub struct RsaContext {
    frontend: WorkQueueFrontend<RsaWorkItem>,
}

impl Default for RsaContext {
    fn default() -> Self {
        Self::new()
    }
}

impl RsaContext {
    /// Creates a new context.
    pub fn new() -> Self {
        Self {
            frontend: WorkQueueFrontend::new(RsaWorkItem {
                config: Config::default(),
                operation: RsaOperation::Multiplication {
                    x: NonNull::from(&[]),
                    y: NonNull::from(&[]),
                },
                result: NonNull::from(&mut []),
            }),
        }
    }

    #[cfg(not(rsa_version = "1"))]
    /// Enables search acceleration.
    ///
    /// When enabled it would increase the performance of modular
    /// exponentiation by discarding the exponent's bits before the most
    /// significant set bit.
    ///
    /// Compromises security by effectively decreasing the key length.
    ///
    /// For more information refer to the
    #[doc = trm_markdown_link!("rsa")]
    pub fn enable_search_acceleration(&mut self) {
        self.frontend.data_mut().config.search_acceleration = true;
    }

    #[cfg(not(rsa_version = "1"))]
    /// Enables acceleration by disabling constant time operation.
    ///
    /// Disabling constant time operation increases the performance of modular
    /// exponentiation by simplifying the calculation concerning the 0 bits
    /// of the exponent. I.e. the less the Hamming weight, the greater the
    /// performance.
    ///
    /// Compromises security by enabling timing-based side-channel attacks.
    ///
    /// For more information refer to the
    #[doc = trm_markdown_link!("rsa")]
    pub fn enable_acceleration(&mut self) {
        self.frontend.data_mut().config.constant_time = false;
    }

    fn post(&mut self) -> RsaHandle<'_> {
        RsaHandle(self.frontend.post(&RSA_WORK_QUEUE))
    }

    #[procmacros::doc_replace]
    /// Starts a modular exponentiation operation, performing `Z = X ^ Y mod M`.
    ///
    /// Software needs to pre-calculate the following values:
    ///
    /// - `r`: `2 ^ ( bitlength * 2 ) mod M`.
    /// - `m_prime` can be calculated using `-(modular multiplicative inverse of M) mod 2^32`.
    ///
    /// It is relatively easy to calculate these values using the `crypto-bigint` crate:
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// use crypto_bigint::{U512, Uint};
    /// const fn compute_r(modulus: &U512) -> U512 {
    ///     let mut d = [0_u32; U512::LIMBS * 2 + 1];
    ///     d[d.len() - 1] = 1;
    ///     let d = Uint::from_words(d);
    ///     d.wrapping_rem_vartime(&modulus.resize()).resize()
    /// }
    ///
    /// const fn compute_mprime(modulus: &U512) -> u32 {
    ///     let m_inv = modulus
    ///         .invert_mod2k(32)
    ///         .expect_copied("modulus must be odd")
    ///         .to_words()[0];
    ///     (-1 * m_inv as i64 & (u32::MAX as i64)) as u32
    /// }
    ///
    /// // Inputs
    /// const X: U512 = Uint::from_be_hex(
    ///     "c7f61058f96db3bd87dbab08ab03b4f7f2f864eac249144adea6a65f97803b719d8ca980b7b3c0389c1c7c6\
    ///    7dc353c5e0ec11f5fc8ce7f6073796cc8f73fa878",
    /// );
    /// const Y: U512 = Uint::from_be_hex(
    ///     "1763db3344e97be15d04de4868badb12a38046bb793f7630d87cf100aa1c759afac15a01f3c4c83ec2d2f66\
    ///    6bd22f71c3c1f075ec0e2cb0cb29994d091b73f51",
    /// );
    /// const M: U512 = Uint::from_be_hex(
    ///     "6b6bb3d2b6cbeb45a769eaa0384e611e1b89b0c9b45a045aca1c5fd6e8785b38df7118cf5dd45b9b63d293b\
    ///    67aeafa9ba25feb8712f188cb139b7d9b9af1c361",
    /// );
    ///
    /// // Values derived using the functions we defined above:
    /// let r = compute_r(&M);
    /// let mprime = compute_mprime(&M);
    ///
    /// use esp_hal::rsa::{RsaContext, operand_sizes::Op512};
    ///
    /// // Now perform the actual computation:
    /// let mut rsa = RsaContext::new();
    /// let mut outbuf = [0; 16];
    /// let mut handle = rsa.modular_multiply::<Op512>(
    ///     X.as_words(),
    ///     Y.as_words(),
    ///     M.as_words(),
    ///     r.as_words(),
    ///     mprime,
    ///     &mut outbuf,
    /// );
    /// handle.wait_blocking();
    /// # {after_snippet}
    /// ```
    ///
    /// Returns an [`RsaHandle`] for the asynchronous calculation that can be used to poll the
    /// status of the calculation, to wait for it to finish, or to cancel the operation (by
    /// dropping the handle).
    ///
    /// When the operation is completed, the result is stored in `result`
    pub fn modular_exponentiate<'t, OP>(
        &'t mut self,
        x: &'t OP::InputType,
        y: &'t OP::InputType,
        m: &'t OP::InputType,
        r: &'t OP::InputType,
        m_prime: u32,
        result: &'t mut OP::InputType,
    ) -> RsaHandle<'t>
    where
        OP: RsaMode,
    {
        self.frontend.data_mut().operation = RsaOperation::ModularExponentiation {
            x: NonNull::from(x.as_ref()),
            y: NonNull::from(y.as_ref()),
            m: NonNull::from(m.as_ref()),
            r_inv: NonNull::from(r.as_ref()),
            m_prime,
        };
        self.frontend.data_mut().result = NonNull::from(result.as_mut());
        self.post()
    }

    /// Starts a modular multiplication operation, performing `Z = X * Y mod M`.
    ///
    /// Software needs to pre-calculate the following values:
    ///
    /// - `r`: `2 ^ ( bitlength * 2 ) mod M`.
    /// - `m_prime` can be calculated using `-(modular multiplicative inverse of M) mod 2^32`.
    ///
    /// For an example how these values can be calculated and used, see
    /// [Self::modular_exponentiate].
    ///
    /// Returns an [`RsaHandle`] for the asynchronous calculation that can be used to poll the
    /// status of the calculation, to wait for it to finish, or to cancel the operation (by
    /// dropping the handle).
    ///
    /// When the operation is completed, the result is stored in `result`
    pub fn modular_multiply<'t, OP>(
        &'t mut self,
        x: &'t OP::InputType,
        y: &'t OP::InputType,
        m: &'t OP::InputType,
        r: &'t OP::InputType,
        m_prime: u32,
        result: &'t mut OP::InputType,
    ) -> RsaHandle<'t>
    where
        OP: RsaMode,
    {
        self.frontend.data_mut().operation = RsaOperation::ModularMultiplication {
            x: NonNull::from(x.as_ref()),
            y: NonNull::from(y.as_ref()),
            m: NonNull::from(m.as_ref()),
            r: NonNull::from(r.as_ref()),
            m_prime,
        };
        self.frontend.data_mut().result = NonNull::from(result.as_mut());
        self.post()
    }

    #[procmacros::doc_replace]
    /// Starts a multiplication operation, performing `Z = X * Y`.
    ///
    /// Returns an [`RsaHandle`] for the asynchronous calculation that can be used to poll the
    /// status of the calculation, to wait for it to finish, or to cancel the operation (by
    /// dropping the handle).
    ///
    /// When the operation is completed, the result is stored in `result`. The `result` is twice as
    /// wide as the inputs.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    ///
    /// // Inputs
    /// # let x: [u32; 16] = [0; 16];
    /// # let y: [u32; 16] = [0; 16];
    /// // let x: [u32; 16] = [...];
    /// // let y: [u32; 16] = [...];
    /// let mut outbuf = [0; 32];
    ///
    /// use esp_hal::rsa::{RsaContext, operand_sizes::Op512};
    ///
    /// // Now perform the actual computation:
    /// let mut rsa = RsaContext::new();
    /// let mut handle = rsa.multiply::<Op512>(&x, &y, &mut outbuf);
    /// handle.wait_blocking();
    /// # {after_snippet}
    /// ```
    pub fn multiply<'t, OP>(
        &'t mut self,
        x: &'t OP::InputType,
        y: &'t OP::InputType,
        result: &'t mut OP::OutputType,
    ) -> RsaHandle<'t>
    where
        OP: Multi,
    {
        self.frontend.data_mut().operation = RsaOperation::Multiplication {
            x: NonNull::from(x.as_ref()),
            y: NonNull::from(y.as_ref()),
        };
        self.frontend.data_mut().result = NonNull::from(result.as_mut());
        self.post()
    }
}

/// The handle to the pending RSA operation.
pub struct RsaHandle<'t>(work_queue::Handle<'t, RsaWorkItem>);

impl RsaHandle<'_> {
    /// Polls the status of the work item.
    #[inline]
    pub fn poll(&mut self) -> bool {
        self.0.poll()
    }

    /// Blocks until the work item is processed.
    #[inline]
    pub fn wait_blocking(self) {
        self.0.wait_blocking();
    }

    /// Waits for the work item to be processed.
    #[inline]
    pub fn wait(&mut self) -> impl Future<Output = Status> {
        self.0.wait()
    }
}
