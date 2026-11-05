use esp_sync::RawMutex;

use crate::soc::regi2c::{regi2c_read, regi2c_write};

/// Serializes accesses to the analog I2C master, which esp-hal shares with the PHY library.
pub static LOCK: RawMutex = RawMutex::new();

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

    // On the chips that slow PSRAM down for light sleep, the sleep sets the MPLL with the caches
    // suspended. The accessors in this file must then be inlined into the RAM caller. With code in
    // PSRAM, the start-up also calls them before the code is in PSRAM. On other chips, the
    // accessors end in flash or ROM code anyway, and inlining only copies them into each call site.
    #[allow(unused)]
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn write(&self, reg: u8, data: u8) {
        LOCK.lock(|| regi2c_write(self.master, self.host_id, reg, data));
    }

    #[allow(unused)]
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn read(&self, reg: u8) -> u8 {
        LOCK.lock(|| regi2c_read(self.master, self.host_id, reg))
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
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn write_reg(&self, data: u8) {
        self.master.write(self.reg_add, data);
    }

    #[allow(unused)]
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn read(&self) -> u8 {
        self.master.read(self.reg_add)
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
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn read(&self) -> u8 {
        (self.register.read() >> self.lsb) & self.mask()
    }

    #[allow(unused)]
    #[cfg_attr(
        all(any(psram_idle_low_speed_switch, code_in_psram), not(is_debug_build)),
        inline(always)
    )]
    pub fn write_field(&self, data: u8) {
        let mask = self.mask() << self.lsb;
        LOCK.lock(|| {
            let bits = self.register.read();
            self.register
                .write_reg((bits & !mask) | ((data << self.lsb) & mask));
        });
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
