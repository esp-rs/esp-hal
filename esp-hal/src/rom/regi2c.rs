use esp_sync::CountingLock;

use crate::soc::regi2c::{regi2c_read, regi2c_write};

/// Serializes accesses to the analog I2C master, which esp-hal shares with the PHY library.
///
/// The lock masks interrupts, and on multi-core chips it spins while another core holds it. So
/// that two cores cannot wait for each other:
/// - Code that needs both locks takes this one within
///   [`ClockTree::with`](crate::soc::clocks::ClockTree::with), as the PLL setup does. Code that
///   holds this lock does not call `ClockTree::with`.
/// - Do not wait for another core while holding it. Light sleep parks the other core before it
///   takes the lock, and the PSRAM retime needs the other core parked before the clock tree lock.
///   The park request is an interrupt, which this lock masks, so a parked core does not hold it.
pub(crate) static REGI2C_LOCK: CountingLock = CountingLock::new();

/// Locks the analog I2C master, for callers outside esp-hal that access it.
///
/// The lock disables interrupts on the calling core. Calls nest, and only the outermost
/// [`regi2c_exit_critical`] releases the lock and restores the interrupt state.
///
/// # Safety
///
/// - Each call must be paired with a [`regi2c_exit_critical`] on the same core.
/// - The caller must release this lock and all other locks, including critical sections, in the
///   reverse order it acquired them. Otherwise a release restores the interrupt state while a lock
///   taken later still needs interrupts disabled.
#[cfg(feature = "rt")]
#[crate::ram]
#[unsafe(no_mangle)]
unsafe extern "C" fn regi2c_enter_critical() {
    unsafe { REGI2C_LOCK.acquire() };
}

/// Unlocks the analog I2C master locked by [`regi2c_enter_critical`].
///
/// # Panics
///
/// Panics if the lock is not acquired.
///
/// # Safety
///
/// - Each call must be paired with an earlier [`regi2c_enter_critical`] on the same core.
/// - The release order must follow the rules of [`regi2c_enter_critical`].
#[cfg(feature = "rt")]
#[crate::ram]
#[unsafe(no_mangle)]
unsafe extern "C" fn regi2c_exit_critical() {
    unsafe { REGI2C_LOCK.release() };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct RegI2cMaster {
    pub master: u8,
    pub host_id: u8,
}

impl RegI2cMaster {
    pub const fn new(master: u8, host_id: u8) -> Self {
        Self { master, host_id }
    }

    #[allow(unused)]
    pub fn write(&self, reg: u8, data: u8) {
        REGI2C_LOCK.lock(|| self.write_unlocked(reg, data));
    }

    #[allow(unused)]
    pub fn read(&self, reg: u8) -> u8 {
        REGI2C_LOCK.lock(|| self.read_unlocked(reg))
    }

    // On the chips that slow PSRAM down for light sleep, the sleep sets the MPLL with the caches
    // suspended. The `*_unlocked` accessors must then be inlined into the RAM caller. With code in
    // PSRAM, the start-up also calls them before the code is in PSRAM. On other chips, the
    // accessors end in flash or ROM code anyway, and inlining only copies them into each call site.

    /// Writes `reg` without taking the lock.
    ///
    /// The caller must hold [`REGI2C_LOCK`], or run before `main`.
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn write_unlocked(&self, reg: u8, data: u8) {
        regi2c_write(self.master, self.host_id, reg, data);
    }

    /// Reads `reg` without taking the lock.
    ///
    /// The caller must hold [`REGI2C_LOCK`], or run before `main`.
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn read_unlocked(&self, reg: u8) -> u8 {
        regi2c_read(self.master, self.host_id, reg)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct RegI2cRegister {
    master: RegI2cMaster,
    reg_add: u8,
}

impl RegI2cRegister {
    pub const fn new(master: RegI2cMaster, reg_add: u8) -> Self {
        Self { master, reg_add }
    }

    #[allow(unused)]
    pub fn write_reg(&self, data: u8) {
        self.master.write(self.reg_add, data);
    }

    #[allow(unused)]
    pub fn read(&self) -> u8 {
        self.master.read(self.reg_add)
    }

    /// Writes the register without taking the lock. See [`RegI2cMaster::write_unlocked`].
    #[allow(unused)]
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn write_reg_unlocked(&self, data: u8) {
        self.master.write_unlocked(self.reg_add, data);
    }

    /// Reads the register without taking the lock. See [`RegI2cMaster::read_unlocked`].
    #[allow(unused)]
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn read_unlocked(&self) -> u8 {
        self.master.read_unlocked(self.reg_add)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct RawRegI2cField {
    register: RegI2cRegister,
    msb: u8,
    lsb: u8,
}

impl RawRegI2cField {
    #[allow(unused)]
    pub const fn new(register: RegI2cRegister, msb: u8, lsb: u8) -> Self {
        ::core::assert!(lsb <= msb && msb < 8);
        Self { register, msb, lsb }
    }

    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    const fn mask(&self) -> u8 {
        const fn lower_n_bits(bits: u8) -> u8 {
            !((u32::MAX << bits) as u8)
        }

        lower_n_bits(self.msb - self.lsb + 1)
    }

    #[allow(unused)]
    pub fn read(&self) -> u8 {
        (self.register.read() >> self.lsb) & self.mask()
    }

    #[allow(unused)]
    pub fn write_field(&self, data: u8) {
        REGI2C_LOCK.lock(|| self.write_field_unlocked(data));
    }

    /// Writes the field without taking the lock. See [`RegI2cMaster::write_unlocked`].
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn write_field_unlocked(&self, data: u8) {
        let master = self.register.master;
        let reg = self.register.reg_add;
        let mask = self.mask() << self.lsb;
        let bits = master.read_unlocked(reg);
        master.write_unlocked(reg, (bits & !mask) | ((data << self.lsb) & mask));
    }
}

macro_rules! define_regi2c {
    ($(master: $master_name:ident($master:literal, $hostid:literal) {
        $(reg: $register_name:ident($register:literal) {
            $(field: $field_name:ident ( $msb:literal .. $lsb:literal )),*
        })*
    })+) => {
        $(
            #[allow(unused)]
            pub(crate) const $master_name: RegI2cMaster = RegI2cMaster::new($master, $hostid);

            $(
                #[allow(unused)]
                pub(crate) const $register_name: RegI2cRegister = RegI2cRegister::new($master_name, $register);

                $(
                    #[allow(unused)]
                    pub(crate) const $field_name: RawRegI2cField = RawRegI2cField::new($register_name, $msb, $lsb);
                )*
            )*
        )+
    };
}
pub(crate) use define_regi2c;
