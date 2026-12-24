pub(crate) mod aes;
pub(crate) mod canfd;
pub(crate) mod dac;
pub(crate) mod dma;
pub(crate) mod ecc;
pub(crate) mod etm;
pub(crate) mod gpio;
pub(crate) mod i2c_master;
pub(crate) mod i2s;
pub(crate) mod interrupt;
pub(crate) mod ledc;
pub(crate) mod lp_io;
pub(crate) mod pcnt;
pub(crate) mod psram;
pub(crate) mod rmt;
pub(crate) mod rsa;
pub(crate) mod sdm;
pub(crate) mod sdmmc;
pub(crate) mod sha;
pub(crate) mod sleep;
pub(crate) mod soc;
pub(crate) mod spi_master;
pub(crate) mod spi_slave;
pub(crate) mod temp_sensor;
pub(crate) mod timergroup;
pub(crate) mod uart;

pub(crate) use aes::*;
pub(crate) use canfd::*;
pub(crate) use dac::*;
pub(crate) use dma::*;
pub(crate) use ecc::*;
pub(crate) use etm::*;
pub(crate) use gpio::*;
pub(crate) use i2c_master::*;
pub(crate) use i2s::*;
pub(crate) use interrupt::*;
pub(crate) use ledc::*;
pub(crate) use lp_io::*;
pub(crate) use pcnt::*;
pub(crate) use psram::*;
pub(crate) use rmt::*;
pub(crate) use sdm::*;
pub(crate) use sdmmc::*;
pub(crate) use sha::*;
pub(crate) use sleep::*;
pub(crate) use soc::*;
pub(crate) use spi_master::*;
pub(crate) use spi_slave::*;
pub(crate) use temp_sensor::*;
pub(crate) use timergroup::*;
pub(crate) use uart::*;

use crate::support_status::{DriverStability, SupportStatus, SupportStatusLevel};

pub(crate) trait GenericProperty {
    fn cfgs(&self) -> Option<Vec<String>> {
        None
    }

    fn macros(&self) -> Option<proc_macro2::TokenStream> {
        None
    }

    fn property_macro_branches(&self) -> proc_macro2::TokenStream {
        quote::quote! {}
    }
}

impl<T: GenericProperty> GenericProperty for Option<T> {
    fn cfgs(&self) -> Option<Vec<String>> {
        self.as_ref().and_then(|v| v.cfgs())
    }

    fn macros(&self) -> Option<proc_macro2::TokenStream> {
        self.as_ref().and_then(|v| v.macros())
    }

    fn property_macro_branches(&self) -> proc_macro2::TokenStream {
        self.as_ref()
            .map(|v| v.property_macro_branches())
            .unwrap_or_default()
    }
}

/// Represents a value in the driver configuration.
pub(crate) enum Value {
    Unset,
    /// A numeric value. The generated macro will not include a type suffix
    /// (i.e. will not be generated as `0u32`).
    Number(u32),
    /// A boolean value. If true, the value is included in the cfg symbols.
    Boolean(bool),
    /// A string.
    String(String),
    /// A list of numeric values. A for-each macro is generated for the list.
    NumberList(Vec<u32>),
    /// A list of strings. A separate symbol is generated for each string.
    StringList(Vec<String>),
    /// A generic object.
    Generic(Box<dyn GenericProperty>),
}

impl From<Option<u32>> for Value {
    fn from(value: Option<u32>) -> Self {
        match value {
            Some(v) => Value::Number(v),
            None => Value::Unset,
        }
    }
}

/// An empty configuration, used when a driver just wants to declare that
/// it supports a peripheral, but does not have any configuration options.
#[derive(Debug, Default, Clone, serde::Deserialize, serde::Serialize)]
pub(crate) struct EmptyInstanceConfig {}

/// A peripheral instance for which a driver is implemented.
#[derive(Debug, Default, Clone, serde::Deserialize, serde::Serialize)]
pub(crate) struct PeriInstance<I = EmptyInstanceConfig> {
    /// The name of the instance
    pub name: String,
    #[serde(flatten)]
    pub instance_config: I,
}

/// Accepts either a sequence of `{ name, ... }` tables or a map keyed by instance name.
pub(crate) fn deserialize_peri_instances<'de, D, I>(
    deserializer: D,
) -> Result<Vec<PeriInstance<I>>, D::Error>
where
    D: serde::Deserializer<'de>,
    I: serde::Deserialize<'de>,
{
    struct InstancesVisitor<I>(core::marker::PhantomData<I>);

    impl<'de, I: serde::Deserialize<'de>> serde::de::Visitor<'de> for InstancesVisitor<I> {
        type Value = Vec<PeriInstance<I>>;

        fn expecting(&self, formatter: &mut core::fmt::Formatter) -> core::fmt::Result {
            formatter.write_str("a sequence or a map of peripheral instances")
        }

        fn visit_seq<A>(self, mut seq: A) -> Result<Self::Value, A::Error>
        where
            A: serde::de::SeqAccess<'de>,
        {
            let mut instances = Vec::new();
            while let Some(instance) = seq.next_element()? {
                instances.push(instance);
            }
            Ok(instances)
        }

        fn visit_map<A>(self, mut map: A) -> Result<Self::Value, A::Error>
        where
            A: serde::de::MapAccess<'de>,
        {
            let mut instances = Vec::new();
            while let Some((name, instance_config)) = map.next_entry()? {
                instances.push(PeriInstance {
                    name,
                    instance_config,
                });
            }
            Ok(instances)
        }
    }

    deserializer.deserialize_any(InstancesVisitor(core::marker::PhantomData))
}

/// A single cell in the peripheral support table.
pub(crate) struct SupportItem {
    /// The human-readable name of the driver in the table (leftmost cell.)
    pub name: &'static str,
    /// The ID of the driver ([device.<config_group>]) in the TOML, that this
    /// item corresponds to.
    pub config_group: &'static str,
    /// The heading of the table the driver is listed in. Groups are written in
    /// the order they first appear in.
    pub group: &'static str,
    /// Driver-wide API stability status.
    pub stability: DriverStability,
    /// If true, this driver is not shown in the peripheral support table.
    pub hide_from_peri_table: bool,
}

fn default_cpu_pmp_granularity() -> Option<u32> {
    Some(4)
}

fn default_temp_sensor_minus40_to_20c_offset() -> u32 {
    200
}

/// Define driver configuration structs, and a PeriConfig struct
/// that contains all of them.
macro_rules! driver_configs {
    (@ignore $t:tt) => {};
    (@property (u32)            $self:ident, $config:ident) => { Value::Number($self.$config) };
    (@property (bool)           $self:ident, $config:ident) => { Value::Boolean($self.$config) };
    (@property (String)         $self:ident, $config:ident) => { Value::String($self.$config.clone()) };
    (@property (Vec<u32>)       $self:ident, $config:ident) => { Value::NumberList($self.$config.clone()) };
    (@property (Vec<String>)    $self:ident, $config:ident) => { Value::StringList($self.$config.clone()) };
    (@property (Option<u32>)    $self:ident, $config:ident) => { Value::from($self.$config) };
    (@property (Option<String>) $self:ident, $config:ident) => { $self.$config.clone().map_or(Value::Unset, Value::String) };
    (@property ($($other:ty)*)  $self:ident, $config:ident) => { Value::Generic(Box::new($self.$config.clone())) };
    (@is_optional Option<$t:ty>) => { true };
    (@is_optional $t:ty) => { false };

    (@default $default:literal) => { $default };
    (@default $default:literal $opt:literal) => { $opt };
    (@stability) => { DriverStability::Unstable };
    (@stability $stability:expr) => { $stability };

    // Creates a single struct
    (@one
        $struct:ident $(<$instance_config:ident>)? ($group:ident) {
            $(
                $(#[$meta:meta])* $config:ident: $ty:tt $(<$generic:tt>)?,
            )*
        }
    ) => {
        #[derive(Debug, Clone, serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        pub(crate) struct $struct {
            #[serde(default)]
            #[serde(deserialize_with = "crate::support_status::string_or_struct")]
            pub support_status: SupportStatus,

            // The list of peripherals for which this driver is implemented.
            // If empty, the driver supports a single instance only.
            #[serde(default)]
            #[serde(deserialize_with = "deserialize_peri_instances")]
            pub instances: Vec<PeriInstance $(<$instance_config>)?>,
            $(
                $(#[$meta])*
                pub $config: $ty $(<$generic>)?
            ),*
        }

        impl $struct {
            fn properties(&self) -> impl Iterator<Item = (&str, bool, Value)> {
                [$( // for each property, generate a tuple
                    (
                        /* name: */  concat!(stringify!($group), ".", stringify!($config)),
                        /* is_optional: */ driver_configs!(@is_optional $ty $(<$generic>)?),
                        /* value: */ driver_configs!(@property ($ty $(<$generic>)?) self, $config),
                    ),
                )*].into_iter()
            }
        }
    };

    // Repeat pattern for multiple structs, arranged into the groups of the
    // peripheral support table.
    ($(
        // The heading the group is written under in the support table. The
        // groups appear in the table in the order they are declared in.
        group $table_group:literal [
            $(
                $struct:ident $(<$instance_config:ident>)? {
                    // This name will be emitted as a cfg symbol, to activate a driver.
                    driver: $driver:ident,

                    // Driver name, used in the generated documentation.
                    name: $name:literal,

                    $(stability: $stability:expr,)?

                    $(hide_from_peri_table: $hide:literal,)?

                    // When set, the type must provide `fn computed_properties(&self) -> impl Iterator<Item = (&str, bool, Value)>`.
                    // The iterator yields `(name_with_prefix, optional, value)`.
                    $(has_computed_properties: $computed:literal,)?

                    properties: $tokens:tt
                },
            )+
        ]
    )+) => {
        // Implement the config driver and DriverConfig trait for each driver
        $($(
            driver_configs!(@one $struct $(<$instance_config>)? ($driver) $tokens);
        )+)+

        // Generate a single PeriConfig struct that contains all the drivers. Each of the
        // drivers is optional to support devices that may not have all peripherals.
        #[derive(Default, Debug, Clone, serde::Deserialize)]
        pub(crate) struct PeriConfig {
            $($(
                // Each driver is an optional struct.
                #[serde(default)]
                pub(crate) $driver: Option<$struct>,
            )+)+
        }

        impl PeriConfig {
            pub fn drivers() -> &'static [SupportItem] {
                &[
                    $($(
                        SupportItem {
                            name: $name,
                            config_group: stringify!($driver),
                            group: $table_group,
                            stability: driver_configs!(@stability $($stability)?),
                            hide_from_peri_table: driver_configs!(@default false $($hide)?),
                        },
                    )+)+
                ]
            }

            /// Returns an iterator over all driver names, that are
            /// available on the selected device.
            pub fn driver_names(&self) -> impl Iterator<Item = &str> {
                [$($(
                    self.$driver.as_ref().and_then(|d| {
                        if d.support_status.is_supported() {
                            Some(stringify!($driver))
                        } else {
                            None
                        }
                    }),
                )*)*].into_iter().flatten()
            }

            pub fn driver_instances(&self) -> impl Iterator<Item = String> {
                // Collect into a vector. This compiles faster than chaining iterators.
                let mut instances = vec![];
                $($(
                    if let Some(driver) = &self.$driver
                        && driver.support_status.is_supported() {
                        instances.extend(driver.instances.iter().map(|i| {
                            format!("{}.{}", stringify!($driver), i.name)
                        }));
                    }
                )*)*
                instances.into_iter()
            }

            /// Returns an iterator over all properties of all peripherals.
            ///
            /// (property name, optional?, value)
            pub fn properties(&self) -> impl Iterator<Item = (&str, bool, Value)> {
                // Collect into a vector. This compiles faster than chaining iterators.
                let mut properties = vec![];
                $($(
                    if let Some(driver) = &self.$driver {
                        if driver.support_status.is_supported() {
                            properties.extend(driver.properties());
                            $(
                                driver_configs!(@ignore $computed);
                                properties.extend(driver.computed_properties());
                            )?
                        }
                    }
                )*)*
                properties.into_iter()
            }

            /// Returns the support status of a peripheral by its name.
            pub fn support_status(&self, driver: &str) -> SupportStatus {
                let maybe_status = match driver {
                    $($(stringify!($driver) => self.$driver.as_ref().map(|p| p.support_status),)*)*
                    _ => None,
                };
                maybe_status.unwrap_or(SupportStatus { status: SupportStatusLevel::NotAvailable, issue: None })
            }
        }
    };
}

driver_configs![
    group "GPIO" [
        GpioProperties {
            driver: gpio,
            name: "GPIO",
            stability: DriverStability::Stable,
            has_computed_properties: true,
            properties: {
                /// Digital GPIO register-layout generation derived from the chip SVD.
                version: u32,
                #[serde(default)]
                has_input_sync: bool,
                gpio_function: u32,
                constant_0_input: u32,
                constant_1_input: u32,
                #[serde(default)]
                remap_iomux_pin_registers: bool,
                #[serde(default)] // currently 0 in all devices
                func_in_sel_offset: u32,
                /// Whether the digital pads must be isolated in software when a power domain that
                /// feeds them is powered down (`SOC_GPIO_NEED_SOFT_ISOLATE_DURING_PD` in ESP-IDF).
                ///
                /// This is independent of `sleep.deep_sleep_needs_gpio_isolation`. That flag covers
                /// chips that cannot hold a single pad through a deep sleep. This flag covers chips
                /// that can hold a pad, but still leak current unless software disconnects the
                /// unused digital pads.
                #[serde(default)]
                need_soft_isolate_during_pd: bool,

                #[serde(flatten)]
                pins_and_signals: GpioPinsAndSignals,
            }
        },
        DedicatedGpioProperties {
            driver: dedicated_gpio,
            name: "Dedicated GPIO",
            properties: {
                /// Low-level access generation derived from CPU instruction/CSR support.
                version: String,
                #[serde(default)]
                needs_initialization: bool,
                #[serde(flatten)]
                channel_properties: DedicatedGpioChannels,
            }
        },
        IoMuxProperties {
            driver: io_mux,
            name: "IOMUX",
            properties: {}
        },
        LpIoProperties {
            driver: lp_io,
            name: "LP IO",
            properties: {
                /// Low-level implementation selected for the chip's RTC/LP IO block.
                version: String,

                #[serde(flatten)]
                signals: LpIoSignals,
            }
        },
    ]

    group "Serial interfaces" [
        UartProperties<UartInstanceConfig> {
            driver: uart,
            name: "UART",
            stability: DriverStability::Stable,
            properties: {
                ram_size: u32,
                version: u32,
                #[serde(default)]
                peripheral_controls_mem_clk: bool,
                // Whether the MCU has a CLK_CONF register _in_ the UART peripheral.
                #[serde(default)]
                has_sclk_divider: bool,
                // Whether the UART's CLK_CONF register has an SCLK enable bit.
                #[serde(default)]
                has_sclk_enable: bool,
            }
        },
        LpUartProperties {
            driver: lp_uart,
            name: "LP UART",
            properties: {
                ram_size: u32,
            }
        },
        UhciProperties {
            driver: uhci,
            name: "UHCI",
            properties: {
                #[serde(default)]
                combined_uart_selector_field: bool,
            }
        },
        I2cMasterProperties<I2cMasterInstanceConfig> {
            driver: i2c_master,
            name: "I2C master",
            stability: DriverStability::Stable,
            properties: {
                /// Register-layout generation derived from the chip SVD. Also bumped when only the
                /// function clock configuration differs.
                version: u32,
                #[serde(default)]
                has_fsm_timeouts: bool,
                #[serde(default)]
                has_hw_bus_clear: bool,
                #[serde(default)]
                has_bus_timeout_enable: bool,
                #[serde(default)]
                separate_filter_config_registers: bool,
                #[serde(default)]
                can_estimate_nack_reason: bool,
                #[serde(default)]
                has_conf_update: bool,
                #[serde(default)]
                has_reliable_fsm_reset: bool,
                #[serde(default)]
                has_arbitration_en: bool,
                #[serde(default)]
                has_tx_fifo_watermark: bool,
                #[serde(default)]
                bus_timeout_is_exponential: bool,
                /// Whether `I2C_SCL_SP_CONF_REG` has `scl_pd_en`/`sda_pd_en` bits for
                /// actively holding a line low. All chips except ESP32 have these.
                #[serde(default)]
                has_pd_en: bool,
                #[serde(default)]
                i2c0_data_register_ahb_address: Option<u32>,
                max_bus_timeout: u32,
                ll_intr_mask: u32,
                fifo_size: u32,
            }
        },
        LpI2cMasterProperties {
            driver: lp_i2c_master,
            name: "LP I2C master",
            properties: {
                /// Low-level implementation selected for the chip's low-power I2C master.
                ///
                /// The `rtc_i2c*` variants describe the RTC_I2C peripheral, which transfers through a
                /// single data register and always needs a slave sub-register address. The `lp_i2c`
                /// variant describes the FIFO-based LP_I2C peripheral.
                version: String,
                /// Depth of the TX/RX FIFOs. Unset on peripherals that have no FIFO.
                fifo_size: Option<u32>,
            }
        },
        I2cSlaveProperties {
            driver: i2c_slave,
            name: "I2C slave",
            properties: {}
        },
        I3cMasterProperties {
            driver: i3c_master,
            name: "I3C master",
            properties: {}
        },
        I3cSlaveProperties {
            driver: i3c_slave,
            name: "I3C slave",
            properties: {}
        },
        SpiMasterProperties<SpiMasterInstanceConfig> {
            driver: spi_master,
            name: "SPI master",
            stability: DriverStability::Stable,
            properties: {
                /// Register-layout generation derived from the chip SVD.
                version: u32,
                /// FIFO size in bytes.
                fifo_size: u32,
                /// Bit-order fields are single-bit booleans instead of multi-bit fields.
                #[serde(default)]
                bit_order_is_bool: bool,
                #[serde(default)]
                has_octal: bool,
                #[serde(default)]
                has_app_interrupts: bool,
                #[serde(default)]
                has_dma_segmented_transfer: bool,
                /// The PCR has a clock pre-divider before the SPI peripheral.
                #[serde(default)]
                has_clk_pre_div: bool,
                /// SPI DMA can read flash memory directly.
                #[serde(default)]
                dma_can_access_flash: bool,
            }
        },
        SpiSlaveProperties<SpiSlaveInstanceConfig> {
            driver: spi_slave,
            name: "SPI slave",
            properties: {}
        },
        LpSpiMasterProperties {
            driver: lp_spi_master,
            name: "LP SPI master",
            properties: {}
        },
        LpSpiSlaveProperties {
            driver: lp_spi_slave,
            name: "LP SPI slave",
            properties: {}
        },
        I2sProperties<I2sInstanceConfig> {
            driver: i2s,
            name: "I2S",
            // The `supports_pdm_tx`/`supports_pdm_rx`/`supports_pcm2pdm`/`supports_pdm2pcm`
            // flags are derived from the per-instance PDM configuration.
            has_computed_properties: true,
            properties: {
                /// Register-layout generation derived from the chip SVD.
                version: Option<u32>,
                /// Width of the MCLK divider field in the I2S clock register.
                mclk_divider_bit_width: Option<u32>,
                /// Largest WS divider value supported by the peripheral.
                max_ws_width: Option<u32>,
                #[serde(default)]
                /// Whether I2S clock/reset control is performed via PCR.
                clock_configured_by_pcr: bool,
                #[serde(default)]
                /// Whether I2S clock/reset control is performed via HP_SYS_CLKRST.
                clock_configured_by_hp_sys_clkrst: bool,
                #[serde(default)]
                /// Whether the chip supports the RX high-pass filter in PDM mode (ESP32-P4).
                supports_pdm_rx_hp_filter: bool,
            }
        },
        LpI2sProperties {
            driver: lp_i2s,
            name: "LP I2S",
            properties: {}
        },
        ParlIoProperties {
            driver: parl_io,
            name: "PARL_IO",
            properties: {
                /// Register block.
                ///
                /// `1` uses `tx_cfg0` and `rx_cfg0`, stores a byte length, and shares one interrupt.
                /// `2` uses separate data, clock, and general registers, stores a bit length, and
                /// has separate TX and RX interrupts.
                version: u32,
                /// Number of data lines on the TX unit and on the RX unit.
                ///
                /// The driver accepts 8 and 16.
                max_data_width: u32,
                /// The TX unit has a dedicated chip-select output, `PARL_TX_CS`.
                ///
                /// When this is false, the most significant TX data line carries the valid signal.
                #[serde(default)]
                has_tx_cs: bool,
            }
        },
        RmtProperties {
            driver: rmt,
            name: "RMT",
            properties: {
                ram_start: u32,
                channel_ram_size: u32,
                channels: RmtChannelConfig,
                #[serde(default)]
                has_tx_immediate_stop: bool,
                #[serde(default)]
                has_tx_loop_count: bool,
                #[serde(default)]
                has_tx_loop_auto_stop: bool,
                #[serde(default)]
                has_tx_carrier_data_only: bool,
                #[serde(default)]
                has_tx_sync: bool,
                #[serde(default)]
                has_rx_wrap: bool,
                #[serde(default)]
                has_rx_demodulation: bool,
                #[serde(default)]
                has_per_channel_clock: bool,
            }
        },
        Sdmmc {
            driver: sdmmc,
            name: "SDMMC/SDIO host",
            properties: {
                delay_phase_num: Option<u32>,
                has_iomux: bool,
                has_gpio_matrix: bool,
                psram_dma: bool,
                uhs: bool,
                /// Per-slot signal routing; generates `for_each_sdmmc!`.
                #[serde(default)]
                slot_config: SdmmcSlots,
            }
        },
        SdSlaveProperties {
            driver: sd_slave,
            name: "SDIO slave",
            properties: {}
        },
        TwaiProperties {
            driver: twai,
            name: "TWAI",
            properties: {}
        },
        CanFdProperties<CanFdInstanceConfig> {
            driver: canfd,
            name: "CANFD",
            properties: {}
        },
        UsbOtgProperties {
            driver: usb_otg,
            name: "USB OTG FS",
            properties: {
                fifo_depth_words: u32,
                tx_fifo_count: u32,
            }
        },
        UsbOtgHsProperties {
            driver: usb_otg_hs,
            name: "USB OTG HS",
            properties: {
                fifo_depth_words: u32,
                tx_fifo_count: u32,
            }
        },
        UsbSerialJtagProperties {
            driver: usb_serial_jtag,
            name: "USB Serial/JTAG",
            properties: {
                /// The analog pad groups that the USB Serial/JTAG controller can use, for example
                /// `USJ` for the `USJ_DM`/`USJ_DP` pins.
                phy_pads: Vec<String>,
            }
        },
    ]

    group "Wireless and networking" [
        BluetoothProperties {
            driver: bt,
            name: "Bluetooth",
            properties: {
                controller: String,
                /// Whether the CPU clock must stay at its configured frequency while the
                /// controller uses the PHY.
                #[serde(default)]
                requires_fast_cpu: bool,
                /// Whether the controller supports Bluetooth Classic (BR/EDR) next to BLE.
                #[serde(default)]
                bredr: bool,
            }
        },
        WifiProperties {
            driver: wifi,
            name: "WIFI",
            properties: {
                #[serde(default)]
                has_wifi6: bool,
                mac_version: u32,
                #[serde(default)]
                has_5g: bool,
                #[serde(default)]
                csi_supported: bool,
                /// The Wi-Fi blobs contain Wi-Fi Aware (NAN) code (`SOC_WIFI_NAN_SUPPORT`).
                #[serde(default)]
                has_nan: bool,
                /// The Wi-Fi blobs contain Fine Timing Measurement code (`SOC_WIFI_FTM_SUPPORT`).
                #[serde(default)]
                has_ftm: bool,
                /// Whether the CPU clock must stay at its configured frequency while the modem is
                /// awake.
                #[serde(default)]
                requires_fast_cpu: bool,
            }
        },
        IeeeProperties {
            driver: ieee802154,
            name: "IEEE 802.15.4",
            properties: {
                /// Whether the CPU clock must stay at its configured frequency while the radio is
                /// awake.
                #[serde(default)]
                requires_fast_cpu: bool,
            }
        },
        EthernetProperties {
            driver: ethernet,
            name: "Ethernet",
            properties: {
                #[serde(default)]
                mii_via_gpio_matrix: bool,
                /// When true, the RX FIFO can hold a full frame and DMAOMR.RSF is
                /// enabled so the DMA can drop FCS/length errors as complete frames.
                #[serde(default)]
                rx_store_and_forward: bool,
                /// When true, Type-2 RX IP checksum offload (`MAC.config.IPC`) is
                /// enabled and the driver inspects RDES4. False on chips whose COE
                /// can false-positive on valid frames.
                #[serde(default)]
                rx_checksum_offload: bool,
                /// When true, TX IP/TCP/UDP checksum insertion (`TDES0.CIC`) is
                /// enabled and DMAOMR.TSF is set so the MAC sees the whole frame.
                /// Requires a TX FIFO that can hold a full frame.
                #[serde(default)]
                tx_checksum_offload: bool,
                /// Programmable DMA burst length (`DMABUSMODE.PBL`). A 32-beat burst
                /// overflows the AXI bus on some chips.
                dma_burst_len: u32,
                /// The alignment, in bytes, that the EMAC DMA needs for each descriptor and
                /// buffer.
                dma_alignment: u32,
                /// When true, the MAC exposes RGMII (1000 Mbps) pads in addition to RMII/MII.
                #[serde(default)]
                has_rgmii: bool,
            }
        },
        PhyProperties {
            driver: phy,
            name: "PHY",
            hide_from_peri_table: true,
            properties: {
                #[serde(default)]
                combo_module: bool,
                #[serde(default)]
                backed_up_digital_register_count: Option<u32>,
                /// The PHY hops frequency in hardware, and its clock must stay on until a hop is
                /// done.
                #[serde(default)]
                hw_freq_hop: bool,
            }
        },
    ]

    group "Display and camera" [
        CameraProperties {
            driver: camera,
            name: "Camera interface", // LCD_CAM, ESP32 I2S, S2 SPI
            properties: {}
        },
        MipiCsiProperties {
            driver: mipi_csi,
            name: "MIPI-CSI",
            properties: {}
        },
        MipiDsiProperties {
            driver: mipi_dsi,
            name: "MIPI-DSI",
            properties: {}
        },
        RgbProperties {
            driver: rgb_display,
            name: "RGB display", // LCD_CAM, ESP32 I2S, S2 I2S
            properties: {
                output_lines: u32,
                /// `LCD_RGB_VERTICAL`, `LCD_RGB_HORIZONTAL`, `LCD_RGB_BLANK` and `LCD_RGB_CTRL`
                /// hold the timing, and `LCD_RGB_MODE_EN` is in `LCD_MISC`. The other layout
                /// stores the timing in `LCD_CTRL`, `LCD_CTRL1` and `LCD_CTRL2`, and
                /// `LCD_RGB_MODE_EN` in `LCD_CTRL`.
                #[serde(default)]
                has_rgb_timing_registers: bool,
            }
        },
        SpiLcdProperties {
            driver: spi_lcd,
            name: "SPI LCD interface", // The LCD mode of the S2's GP-SPI2
            properties: {}
        },
    ]

    group "Signal processing" [
        BitScramblerProperties {
            driver: bit_scrambler,
            name: "Bit Scrambler",
            properties: {}
        },
        ImageSignalProcessorProperties {
            driver: isp,
            name: "Image Signal Processor",
            properties: {}
        },
        PixelProcessingAcceleratorProperties {
            driver: pixel_accelerator,
            name: "Pixel Processing Accelerator",
            properties: {}
        },
        JpegProperties {
            driver: jpeg,
            name: "JPEG Codec",
            properties: {}
        },
        H264Properties {
            driver: h264_encoder,
            name: "H.264 encoder",
            properties: {}
        },
        AudioSampleRateConverterProperties {
            driver: asrc,
            name: "Audio Sample Rate Converter",
            properties: {}
        },
        CordicProperties {
            driver: cordic,
            name: "CORDIC accelerator",
            properties: {}
        },
        VoiceActivityDetectionProperties {
            driver: vad,
            name: "Voice Activity Detection",
            properties: {}
        },
    ]

    group "Analog" [
        AdcProperties {
            driver: adc,
            name: "ADC",
            properties: {
                #[serde(default)]
                controller: Option<String>,
                #[serde(default)]
                channel_count: Option<u32>,

                #[serde(default)]
                line_calibration: bool,
                #[serde(default)]
                curve_calibration: bool,
                #[serde(default)]
                basic_calibration: bool,
                #[serde(default)]
                calibration_v1_scheme_supported: bool,
                #[serde(default)]
                channel_compensation: bool,

                #[serde(default)]
                pcr_clock: bool,
                #[serde(default)]
                pcr_sar_clk_div: bool,
                #[serde(default)]
                sar_power_override: bool,
            }
        },
        AvcProperties {
            driver: avc,
            name: "Analog Voltage Comparator",
            properties: {}
        },
        BodProperties {
            driver: bod,
            name: "Brownout detector",
            properties: {}
        },
        DacProperties {
            driver: dac,
            name: "DAC",
            properties: {
                /// Register layout used by the DAC controller.
                ///
                /// `1` uses RTC_IO and SENS; `2` uses a dedicated DAC register block.
                #[serde(default)]
                version: u32,
                #[serde(default)]
                channel_count: DacChannels,
                /// Number of bits in a direct-output DAC code.
                #[serde(default)]
                resolution: u32,
            }
        },
        TempProperties {
            driver: temp_sensor,
            name: "Temperature sensor",
            properties: {
                #[serde(default)]
                register_block: TempSensorRegisterBlock,
                /// Shortest settle time after power-up or a range change, in microseconds.
                /// The sensor needs this time at every clock frequency.
                #[serde(default)]
                min_stabilization_time_us: u32,
                /// DAC offset of the -40 °C to 20 °C range, in hundredths of a DAC step.
                #[serde(default = "default_temp_sensor_minus40_to_20c_offset")]
                minus40_to_20c_offset: u32,
            }
        },
        TouchProperties {
            driver: touch,
            name: "Touch",
            properties: {
                /// Generation of the touch sensor hardware.
                ///
                /// `1` counts charge cycles in a fixed time; `2` times a fixed number of charge
                /// cycles.
                #[serde(default)]
                version: u32,
            }
        },
    ]

    group "Timers and motor control" [
        LedcProperties {
            driver: ledc,
            name: "LEDC",
            properties: {
                /// Register-layout generation derived from the chip SVD.
                version: u32,
                /// Number of channels in each speed mode.
                channel_count: u32,
                /// Number of timers in each speed mode.
                timer_count: u32,
                /// Width of the timer counter, which is the largest duty resolution in bits.
                timer_bit_width: u32,
                /// Whether the chip has high-speed timers and channels besides the low-speed ones.
                #[serde(default)]
                has_high_speed_mode: bool,
            }
        },
        Dma2dProperties {
            driver: dma2d,
            name: "2D DMA",
            properties: {
                tx_channel_count: u32,
                rx_channel_count: u32,
            }
        },
        McpwmProperties {
            driver: mcpwm,
            name: "MCPWM",
            properties: {}
        },
        PcntProperties<PcntInstanceConfig> {
            driver: pcnt,
            name: "PCNT",
            properties: {}
        },
        LpTimer {
            driver: lp_timer,
            name: "RTC Timekeeping",
            properties: {}
        },
        SdmProperties {
            driver: sdm,
            name: "SDM",
            properties: {
                /// Number of sigma-delta channels.
                channel_count: SdmChannels,
            }
        },
        SysTimerProperties {
            driver: systimer,
            name: "SYSTIMER",
            properties: {}
        },
        TimersProperties {
            driver: timergroup,
            name: "Timers",
            properties: {
                #[serde(default)]
                timg_has_timer1: bool,
                #[serde(default)]
                timg_has_divcnt_rst: bool,
                #[serde(default)]
                wdt_has_conf_update: bool,

                #[serde(default)]
                rc_fast_calibration: Option<RcFastCalibrationProperties>,
                #[serde(default)]
                rc_slow_calibration: Option<RcSlowCalibrationProperties>,
            }
        },
    ]

    group "Cryptography and security" [
        AesProperties {
            driver: aes,
            name: "AES",
            properties: {
                key_length: AesKeyLength,
                #[serde(default)]
                dma_mode: Vec<String>,
                has_split_text_registers: bool,
                endianness_configurable: bool,
            }
        },
        DsProperties {
            driver: ds,
            name: "RSA Digital Signature",
            properties: {}
        },
        EcdsaProperties {
            driver: ecdsa,
            name: "ECDSA Digital Signature",
            properties: {}
        },
        EccProperties {
            driver: ecc,
            name: "ECC",
            properties: {
                #[serde(default)]
                zero_extend_writes: bool,
                #[serde(default)]
                separate_jacobian_point_memory: bool, // Qx, Qy, Qz memory blocks
                #[serde(default)]
                has_memory_clock_gate: bool, // ECC_MULT_MEM_CLOCK_GATE_FORCE_ON
                #[serde(default)]
                supports_enhanced_security: bool, // ECC_MULT_SECURITY_MODE
                #[serde(flatten)]
                extras: EccDriverProperties,
            }
        },
        HmacProperties {
            driver: hmac,
            name: "HMAC",
            properties: {}
        },
        KeyManagerProperties {
            driver: key_manager,
            name: "Key Manager",
            properties: {}
        },
        RngProperties {
            driver: rng,
            name: "RNG",
            stability: DriverStability::Stable,
            properties: {
                apb_cycle_wait_num: u32,
                #[serde(default)]
                trng_supported: bool,
                // true if RNG is not its own peripheral - triggers a different register naming scheme
                #[serde(default)]
                is_lp_sys: bool,
            }
        },
        RsaProperties {
            driver: rsa,
            name: "RSA",
            has_computed_properties: true,
            properties: {
                /// Register-layout generation derived from the chip SVD.
                version: u32,
                size_increment: u32,
                memory_size_bytes: u32,
            }
        },
        ShaProperties {
            driver: sha,
            name: "SHA",
            properties: {
                #[serde(default)]
                algo: ShaAlgoMap,
            }
        },
    ]

    group "Low power" [
        SleepProperties {
            driver: sleep,
            name: "Light/deep sleep",
            properties: {
                #[serde(default)]
                light_sleep: bool,
                #[serde(default)]
                deep_sleep: bool,
                #[serde(default)]
                wakeup_sources: WakeupSources,
                /// The register generation of the `ext1` wakeup path, which wakes on a mask of pads.
                ///
                /// 1: `RTC_CNTL.ext_wakeup1`, with one level bit for all the pads in the mask.
                /// 2: `LP_AON.ext_wakeup_cntl`, with one level for each pad.
                /// 3: `PMU` ext wakeup, with one level for each pad.
                ext1_version: Option<u32>,
                /// The register generation of the per-pin wakeup path. This path wakes the chip while the
                /// high-performance GPIO peripheral is powered down, and thus also from deep sleep.
                ///
                /// 1: RTC_IO, one register for each pad. 2: `RTC_CNTL_GPIO_WAKEUP`. 3: LP_IO, one
                /// register for each pad.
                ///
                /// Not set for esp32h2, where the `ext1` registers are the per-pin path. Only version 3
                /// supports edge triggers.
                pin_wakeup_version: Option<u32>,
                /// Whether deep-sleep entry must isolate the digital pads to prevent a leakage current.
                #[serde(default)]
                deep_sleep_needs_gpio_isolation: bool,
                /// CPU retention capabilities and reachable retention-memory bounds.
                ///
                /// Not `Option`: an absent table must emit no symbols at all, and an optional
                /// property also emits `<name>_is_set`, which would claim retention on the chips
                /// that have none. `cfgs()` returns `None` when the table is empty.
                #[serde(default)]
                retention: SleepRetentionProperties,
                /// Whether `wait_for_interrupt` can switch the CPU clock to XTAL_CLK. No peripheral
                /// function clock may derive from the CPU clock or from the bus clocks.
                #[serde(default)]
                idle_frequency_scaling: bool,
            }
        },
        UlpFsmProperties {
            driver: ulp_fsm,
            name: "ULP (FSM)",
            properties: {}
        },
        UlpRiscvProperties {
            driver: ulp_riscv,
            name: "ULP (RISC-V)",
            properties: {}
        },
    ]

    group "System" [
        AssistDebugProperties {
            driver: assist_debug,
            name: "ASSIST_DEBUG",
            properties: {
                #[serde(default)]
                has_sp_monitor: bool,
                #[serde(default)]
                has_region_monitor: bool,
            }
        },
        DmaProperties {
            driver: dma,
            name: "DMA",
            properties: {
                /// When true, memory-to-memory setup requires a real DMA peripheral (e.g. ESP32-C3/S3).
                #[serde(default)]
                mem2mem_requires_peripheral: bool,
                #[serde(default)]
                ext_mem_configurable_block_size: bool,
                #[serde(default)]
                separate_in_out_interrupts: bool,
                #[serde(default)]
                gdma_version: Option<u32>,
                /// Not `Option<PsramMaxBurst>`: an optional property also emits
                /// `dma_psram_max_burst_is_set` when the value is absent.
                #[serde(default)]
                psram_max_burst: PsramMaxBurst,
                #[serde(default)]
                engines: DmaEngines,
            }
        },
        EtmProperties {
            driver: etm,
            name: "ETM",
            properties: {
                /// Number of ETM channels.
                channel_count: EtmChannels,

                #[serde(flatten)]
                signals: EtmSignals,
            }
        },
        InterruptProperties {
            driver: interrupts,
            name: "Interrupts",
            properties: {
                status_registers: u32,
                controller: InterruptControllerProperties,
                context_switch_source: ContextSwitchSource,
                #[serde(flatten)]
                software_interrupt_properties: SoftwareInterruptProperties,
            }
        },
        MmuProperties {
            driver: mmu,
            name: "MMU",
            hide_from_peri_table: true,
            properties: {
                /// MMU page size in bytes.
                page_size: u32,
                /// Total number of MMU table entries.
                entry_num: u32,
            }
        },
        FlashProperties {
            driver: flash,
            name: "Flash",
            properties: {}
        },
        PsramProperties {
            driver: psram,
            name: "PSRAM",
            properties: {
                driver: PsramDriver,
                #[serde(default)]
                octal_spi: bool,
                #[serde(default)]
                hex_spi: bool,
                /// The chip supports the `code-in-psram` esp-config option.
                #[serde(default)]
                supports_code_in_psram: bool,
                /// PSRAM has its own MMU and address window, apart from flash.
                #[serde(default)]
                separate_window: bool,
                /// The MSPI can tune the flash and PSRAM input timing.
                #[serde(default)]
                has_timing_tuning: bool,
                extmem_origin: u32,
                /// Whether PSRAM must switch to a low speed while the CPU clock comes from
                /// XTAL_CLK, because the AXI bus clock limits the PSRAM clock.
                #[serde(default)]
                idle_low_speed_switch: bool,
            }
        },
        RomProperties {
            driver: rom,
            name: "ROM",
            hide_from_peri_table: true,
            properties: {
                #[serde(default)]
                has_crc_le: bool,
                #[serde(default)]
                has_crc_be: bool,
                #[serde(default)]
                has_md5_bsd: bool,
                #[serde(default)]
                has_md5_mbedtls: bool,
                #[serde(default)]
                no_libgcc: bool,
                /// Flash offset of the 2nd-stage bootloader that the ROM loads.
                /// ESP-IDF: `ESP_ROM_BOOTLOADER_OFFSET_FLASH`.
                bootloader_offset: u32,
                /// The ROM loads the recovery bootloader at the offset in eFuse when the primary
                /// bootloader fails to load. ESP-IDF: `SOC_RECOVERY_BOOTLOADER_SUPPORTED`.
                #[serde(default)]
                has_recovery_bootloader: bool,
                /// The ROM leaves PMA entries enabled, which a 2nd-stage bootloader must replace.
                #[serde(default)]
                configures_pma: bool,
            }
        },
        SocProperties {
            driver: soc,
            name: "SOC",
            hide_from_peri_table: true,
            properties: {
                #[serde(default)]
                cpu_has_branch_predictor: bool,
                #[serde(default)]
                cpu_has_csr_pc: bool,
                // Interrupts can fire mid-instruction while mstatus.mie is cleared, masking them
                // requires raising the interrupt threshold as well.
                #[serde(default)]
                cpu_has_zcmp_workaround: bool,
                #[serde(default)]
                multi_core_enabled: bool,
                /// The bootloader sets the PMA entries on core 0 only. Core 1 must copy them.
                #[serde(default)]
                cpu_pma_needs_core1_setup: bool,
                #[serde(default)]
                cpu_csr_prv_mode: Option<u32>,
                #[serde(default)]
                internal_memory_cached: bool,
                /// Whether the cache is in the CPU power domain. A CPU power-down loses the dirty
                /// cache lines.
                #[serde(default)]
                cpu_powers_down_cache: bool,
                /// Whether a single cache write-back pass can miss dirty lines on concurrent
                /// writes and therefore requires two consecutive sync passes.
                #[serde(default)]
                cache_writeback_needs_sync_twice: bool,
                #[serde(default)]
                has_swd_watchdog: bool,
                /// New CPU and bus clock dividers take effect only after a shared update signal.
                #[serde(default)]
                has_bus_clock_update: bool,
                /// The hardware can lower APB_CLK while the APB bus is idle.
                #[serde(default)]
                has_apb_frequency_reduction: bool,
                #[serde(default)]
                cpu_mcause_mask: u32,
                /// PMP address matching granularity, in bytes.
                /// ESP-IDF: `SOC_CPU_PMP_REGION_GRANULARITY`.
                #[serde(default = "default_cpu_pmp_granularity")]
                cpu_pmp_granularity: Option<u32>,
                #[serde(flatten)]
                config: SocConfig,
            }
        },
    ]
];
