//! Metadata for Espressif devices, primarily intended for use in build scripts.
mod cfg;

use core::str::FromStr;
use std::{
    fmt::Write,
    path::{Path, PathBuf},
    sync::OnceLock,
};

use anyhow::{Context, Result, bail, ensure};
use cfg::PeriConfig;
use indexmap::IndexMap;
pub use proc_macro2::TokenStream;
use quote::{format_ident, quote};

mod include;
mod support_status;

use crate::{
    cfg::{SupportItem, Value},
    support_status::{DriverStability, SupportStatus, SupportStatusLevel},
};

/// Path of the metadata cache shared with the devtool.
pub fn cache_path(workspace: &Path) -> PathBuf {
    workspace.join("target").join("esp-metadata-cache.toml")
}

/// Hash of everything the generated metadata is derived from.
///
/// Covers the device descriptions as well as the code deriving symbols from
/// them, so that changing either invalidates the cache. Contents are hashed
/// rather than modification times, which `git checkout` shuffles.
///
/// The devtool reimplements this to validate the cache; keep both in sync.
pub fn input_hash(workspace: &Path) -> Result<String> {
    use sha2::Digest;

    let root = workspace.join("esp-metadata");
    let mut files = vec![];
    for entry in walkdir::WalkDir::new(&root)
        .sort_by_file_name()
        .into_iter()
        .filter_entry(|e| e.file_name() != "target")
    {
        let path = entry?.into_path();
        if path.is_file() {
            files.push(path);
        }
    }

    let mut hasher = sha2::Sha256::new();
    for file in files {
        let relative = file.strip_prefix(&root).unwrap();
        hasher.update(relative.to_string_lossy().replace('\\', "/").as_bytes());
        // Git checks text files out as CRLF on Windows. That is not a metadata change.
        let contents = std::fs::read_to_string(&file)
            .with_context(|| format!("Failed to read {}", file.display()))?
            .replace("\r\n", "\n");
        hasher.update(contents.as_bytes());
    }

    Ok(format!("{:x}", hasher.finalize()))
}

fn load_device_config(relative_path: &str) -> Config {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let path = manifest_dir.join(relative_path);
    log::debug!("Loading device config from {}", path.display());
    let content = std::fs::read_to_string(&path)
        .with_context(|| format!("Failed to read device configuration: {}", path.display()))
        .unwrap();

    let devices_dir = manifest_dir.join("devices");
    let content = include::expand_includes(&content, &path, &devices_dir)
        .with_context(|| {
            format!(
                "Failed to expand includes in device configuration: {}",
                path.display()
            )
        })
        .unwrap();

    let mut config: Config = toml::from_str(&content)
        .with_context(|| format!("Failed to parse device configuration: {}", path.display()))
        .unwrap();

    if let Some(dma) = config.device.peri_config.dma.as_mut() {
        dma.engines.set_psram_max_burst(dma.psram_max_burst);
    }

    config
        .validate()
        .with_context(|| {
            format!(
                "Failed to validate device configuration: {}",
                path.display()
            )
        })
        .unwrap();

    config
}

macro_rules! cached_device_config {
    ($file:literal) => {{
        static LOADED_TOML: OnceLock<Config> = OnceLock::new();
        LOADED_TOML.get_or_init(|| load_device_config($file))
    }};
}

/// Defines an enum together with the string each variant maps to, and the
/// conversions between the two.
macro_rules! string_enum {
    (
        $(#[$meta:meta])*
        pub enum $name:ident {
            $($(#[$variant_meta:meta])* $variant:ident = $string:literal),* $(,)?
        }
    ) => {
        $(#[$meta])*
        pub enum $name {
            $($(#[$variant_meta])* $variant,)*
        }

        impl $name {
            /// All variants, in declaration order.
            pub const ALL: &'static [Self] = &[$(Self::$variant),*];

            /// Returns an iterator over all variants.
            pub fn iter() -> impl Iterator<Item = Self> {
                Self::ALL.iter().copied()
            }

            /// Returns the string representation of this variant.
            pub fn as_str(self) -> &'static str {
                match self {
                    $(Self::$variant => $string,)*
                }
            }
        }

        impl AsRef<str> for $name {
            fn as_ref(&self) -> &str {
                self.as_str()
            }
        }

        impl core::fmt::Display for $name {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str(self.as_str())
            }
        }

        impl std::str::FromStr for $name {
            type Err = anyhow::Error;

            fn from_str(s: &str) -> Result<Self> {
                match s {
                    $($string => Ok(Self::$variant),)*
                    _ => bail!("Unknown {}: '{s}'", stringify!($name)),
                }
            }
        }
    };
}

string_enum! {
    /// Supported device architectures.
    #[derive(
        Debug,
        Clone,
        Copy,
        PartialEq,
        Eq,
        PartialOrd,
        Ord,
        serde::Deserialize,
        serde::Serialize,
    )]
    #[serde(rename_all = "lowercase")]
    pub enum Arch {
        /// RISC-V architecture
        RiscV = "riscv",
        /// Xtensa architecture
        Xtensa = "xtensa",
    }
}

string_enum! {
    /// Device core count.
    #[derive(
        Debug,
        Clone,
        Copy,
        PartialEq,
        Eq,
        PartialOrd,
        Ord,
        serde::Deserialize,
        serde::Serialize,
    )]
    pub enum Cores {
        /// Single CPU core
        #[serde(rename = "single_core")]
        Single = "single_core",
        /// Two or more CPU cores
        #[serde(rename = "multi_core")]
        Multi = "multi_core",
    }
}

string_enum! {
    /// Supported devices.
    #[derive(
        Debug,
        Clone,
        Copy,
        PartialEq,
        Eq,
        PartialOrd,
        Ord,
        Hash,
        serde::Deserialize,
        serde::Serialize,
    )]
    #[serde(rename_all = "kebab-case")]
    pub enum Chip {
        /// ESP32
        Esp32 = "esp32",
        /// ESP32-C2, ESP8684
        Esp32c2 = "esp32c2",
        /// ESP32-C3, ESP8685
        Esp32c3 = "esp32c3",
        /// ESP32-C5
        Esp32c5 = "esp32c5",
        /// ESP32-C6
        Esp32c6 = "esp32c6",
        /// ESP32-C61
        Esp32c61 = "esp32c61",
        /// ESP32-H2
        Esp32h2 = "esp32h2",
        /// ESP32-H21
        Esp32h21 = "esp32h21",
        /// ESP32-H4
        Esp32h4 = "esp32h4",
        /// ESP32-P4 (chip revision v3.x / eco5 only)
        Esp32p4 = "esp32p4",
        /// ESP32-S2
        Esp32s2 = "esp32s2",
        /// ESP32-S3
        Esp32s3 = "esp32s3",
        /// ESP32-S31
        Esp32s31 = "esp32s31",
    }
}

impl Chip {
    pub fn from_cargo_feature() -> Result<Self> {
        let all_chips = Chip::iter().map(|c| c.to_string()).collect::<Vec<_>>();

        let mut chip = None;
        for c in all_chips.iter() {
            if std::env::var(format!("CARGO_FEATURE_{}", c.to_uppercase())).is_ok() {
                if chip.is_some() {
                    bail!(
                        "Expected exactly one of the following features to be enabled: {}",
                        all_chips.join(", ")
                    );
                }
                chip = Some(c);
            }
        }

        let Some(chip) = chip else {
            bail!(
                "Expected exactly one of the following features to be enabled: {}",
                all_chips.join(", ")
            );
        };

        Ok(Self::from_str(chip.as_str()).unwrap())
    }

    pub fn target(&self) -> String {
        Config::for_chip(self).device.target.clone()
    }

    pub fn has_lp_core(&self) -> bool {
        use Chip::*;
        // TODO this should be checking for lp_core_driver_supported
        matches!(self, Esp32c6 | Esp32s2 | Esp32s3)
    }

    pub fn lp_target(&self) -> Result<&'static str> {
        match self {
            Chip::Esp32c5 | Chip::Esp32c6 => Ok("riscv32imac-unknown-none-elf"),
            Chip::Esp32s2 | Chip::Esp32s3 => Ok("riscv32imc-unknown-none-elf"),
            _ => bail!("Chip does not contain an LP core: '{self}'"),
        }
    }

    pub fn name(&self) -> &str {
        match self {
            Chip::Esp32 => "Esp32",
            Chip::Esp32c2 => "Esp32c2",
            Chip::Esp32c3 => "Esp32c3",
            Chip::Esp32c5 => "Esp32c5",
            Chip::Esp32c6 => "Esp32c6",
            Chip::Esp32c61 => "Esp32c61",
            Chip::Esp32h2 => "Esp32h2",
            Chip::Esp32h4 => "Esp32h4",
            Chip::Esp32h21 => "Esp32h21",
            Chip::Esp32p4 => "Esp32p4",
            Chip::Esp32s2 => "Esp32s2",
            Chip::Esp32s3 => "Esp32s3",
            Chip::Esp32s31 => "Esp32s31",
        }
    }

    pub fn pretty_name(&self) -> &str {
        match self {
            Chip::Esp32 => "ESP32",
            Chip::Esp32c2 => "ESP32-C2",
            Chip::Esp32c3 => "ESP32-C3",
            Chip::Esp32c5 => "ESP32-C5",
            Chip::Esp32c6 => "ESP32-C6",
            Chip::Esp32c61 => "ESP32-C61",
            Chip::Esp32h2 => "ESP32-H2",
            Chip::Esp32h4 => "ESP32-H4",
            Chip::Esp32h21 => "ESP32-H21",
            Chip::Esp32p4 => "ESP32-P4",
            Chip::Esp32s2 => "ESP32-S2",
            Chip::Esp32s3 => "ESP32-S3",
            Chip::Esp32s31 => "ESP32-S31",
        }
    }

    pub fn is_xtensa(&self) -> bool {
        matches!(self, Chip::Esp32 | Chip::Esp32s2 | Chip::Esp32s3)
    }

    pub fn is_riscv(&self) -> bool {
        !self.is_xtensa()
    }

    pub fn list_of_possible_symbols() -> &'static IndexMap<String, Option<Vec<String>>> {
        type SymbolMap = IndexMap<String, Option<Vec<String>>>;
        static CACHED_SYMBOLS: OnceLock<SymbolMap> = OnceLock::new();
        CACHED_SYMBOLS.get_or_init(|| {
            let mut cfgs: SymbolMap = SymbolMap::new();

            for chip in Chip::iter() {
                let config = Config::for_chip(&chip);
                for symbol in config.all() {
                    if let Some((symbol_name, symbol_value)) = symbol.split_once('=') {
                        let symbol_name = symbol_name.trim().replace('.', "_");
                        let symbol_value = symbol_value.trim().to_string();

                        let entry = cfgs.entry(symbol_name).or_default();
                        let vec = entry.get_or_insert_with(Vec::new);

                        // Avoid duplicates in the same cfg.
                        if !vec.contains(&symbol_value) {
                            vec.push(symbol_value);
                        }
                    } else {
                        // https://doc.rust-lang.org/cargo/reference/build-scripts.html#rustc-check-cfg
                        let cfg = symbol.trim().replace('.', "_");

                        if !cfgs.contains_key(&cfg) {
                            cfgs.insert(cfg, None);
                        }
                    }
                }
            }

            cfgs
        })
    }
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct MemoryRegion {
    name: String,
    start: u32,
    end: u32,
}

#[derive(Debug, Clone, serde::Deserialize, serde::Serialize)]
pub struct PeripheralDef {
    /// The name of the esp-hal peripheral singleton
    name: String,
    /// When omitted, same as `name`
    #[serde(default, rename = "pac")]
    pac_name: Option<String>,
    /// Whether or not the peripheral has a PAC counterpart
    #[serde(default, rename = "virtual")]
    is_virtual: bool,
    /// List of related interrupt signals
    #[serde(default)]
    interrupts: IndexMap<String, String>,
    /// If the peripheral is DMA eligible, this defines the peripheral selector value.
    #[serde(default)]
    dma_peripheral: Option<u32>,
    /// Set to true to hide a peripheral from the Peripherals struct.
    #[serde(default)]
    hidden: bool,
    /// If the peripheral isn't specifically named by a driver, this field can be used to mark it
    /// as stable.
    #[serde(default)]
    stable: bool,

    /// Instantiates a clock group for the peripheral.
    #[serde(default)]
    clock_group: Option<String>,
}

impl PeripheralDef {
    fn symbol_name(&self) -> String {
        format!("soc_has_{}", self.name.to_lowercase())
    }
}

#[derive(Debug, Clone, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Device {
    name: String,
    arch: Arch,
    target: String,
    cores: usize,
    datasheet: String,
    trm: String,
    #[serde(default)]
    support_note: String,

    // Peripheral driver configuration:
    #[serde(flatten)]
    peri_config: PeriConfig,
}

// Output a Display-able value as a TokenStream, intended to generate numbers
// without the type suffix.
fn number(n: impl std::fmt::Display) -> TokenStream {
    TokenStream::from_str(&format!("{n}")).unwrap()
}
fn number_hex(n: impl std::fmt::Display + std::fmt::UpperHex) -> TokenStream {
    TokenStream::from_str(&format!("{n:#X}")).unwrap()
}

/// Device configuration file format.
#[derive(Debug, Clone, serde::Deserialize)]
pub struct Config {
    device: Device,
    #[serde(skip)]
    all_symbols: OnceLock<Vec<String>>,
}

impl Config {
    /// The configuration for the specified chip.
    pub fn for_chip(chip: &Chip) -> &Self {
        match chip {
            Chip::Esp32 => cached_device_config!("devices/esp32/soc.toml"),
            Chip::Esp32c2 => cached_device_config!("devices/esp32c2/soc.toml"),
            Chip::Esp32c3 => cached_device_config!("devices/esp32c3/soc.toml"),
            Chip::Esp32c5 => cached_device_config!("devices/esp32c5/soc.toml"),
            Chip::Esp32c6 => cached_device_config!("devices/esp32c6/soc.toml"),
            Chip::Esp32c61 => cached_device_config!("devices/esp32c61/soc.toml"),
            Chip::Esp32h2 => cached_device_config!("devices/esp32h2/soc.toml"),
            Chip::Esp32h21 => cached_device_config!("devices/esp32h21/soc.toml"),
            Chip::Esp32h4 => cached_device_config!("devices/esp32h4/soc.toml"),
            Chip::Esp32p4 => cached_device_config!("devices/esp32p4/soc.toml"),
            Chip::Esp32s2 => cached_device_config!("devices/esp32s2/soc.toml"),
            Chip::Esp32s3 => cached_device_config!("devices/esp32s3/soc.toml"),
            Chip::Esp32s31 => cached_device_config!("devices/esp32s31/soc.toml"),
        }
    }

    /// Create an empty configuration
    pub fn empty() -> Self {
        Self {
            device: Device {
                name: String::new(),
                arch: Arch::RiscV,
                target: String::new(),
                cores: 1,
                datasheet: String::new(),
                trm: String::new(),
                peri_config: PeriConfig::default(),
                support_note: String::new(),
            },
            all_symbols: OnceLock::new(),
        }
    }

    fn validate(&self) -> Result<()> {
        for instance in self.device.peri_config.driver_instances() {
            let (driver, peri) = instance.split_once('.').unwrap();
            ensure!(
                self.peripherals()
                    .iter()
                    .any(|p| p.name.eq_ignore_ascii_case(peri)),
                "Driver {driver} marks an implementation for '{peri}' but this peripheral is not defined for '{}'",
                self.device.name
            );
        }

        if let Some(dac) = self.device.peri_config.dac.as_ref()
            && dac.support_status.is_supported()
        {
            ensure!(
                dac.channel_count.count > 0,
                "DAC needs at least one channel"
            );
            ensure!(
                (1..=2).contains(&dac.version),
                "Unsupported DAC register layout"
            );
            ensure!(
                (1..=16).contains(&dac.resolution),
                "DAC resolution must be 1..=16 bits"
            );
        }

        if let Some(dma) = self.device.peri_config.dma.as_ref() {
            dma.engines
                .validate_mem2mem(dma.mem2mem_requires_peripheral)?;
            dma.engines.validate_psram(dma.psram_max_burst)?;
            dma.engines.validate_bursts()?;
        }

        if let Some(adc) = &self.device.peri_config.adc
            && adc.support_status.is_supported()
        {
            let chip = &self.device.name;
            ensure!(
                matches!(
                    adc.controller.as_deref(),
                    None | Some("rtc") | Some("digital")
                ),
                "{chip}: adc.controller must be rtc, digital, or unset"
            );
            if adc.controller.as_deref() == Some("digital") {
                ensure!(
                    adc.channel_count.is_some_and(|count| count > 0),
                    "{chip}: digital ADC needs adc.channel_count"
                );
            }
        }

        Ok(())
    }

    /// The name of the device.
    pub fn name(&self) -> String {
        self.device.name.clone()
    }

    /// The CPU architecture of the device.
    pub fn arch(&self) -> Arch {
        self.device.arch
    }

    /// The core count of the device.
    pub fn cores(&self) -> Cores {
        if self.device.cores > 1 {
            Cores::Multi
        } else {
            Cores::Single
        }
    }

    /// The peripherals of the device.
    pub fn peripherals(&self) -> &[PeripheralDef] {
        self.device
            .peri_config
            .soc
            .as_ref()
            .map(|props| props.config.peripherals.as_slice())
            .unwrap_or(&[])
    }

    /// All configuration values for the device.
    pub fn all(&self) -> &[String] {
        self.all_symbols.get_or_init(|| {
            let mut all = vec![
                self.device.name.clone(),
                self.device.arch.to_string(),
                match self.cores() {
                    Cores::Single => String::from("single_core"),
                    Cores::Multi => String::from("multi_core"),
                },
            ];
            all.extend(self.peripherals().iter().map(|p| p.symbol_name()));
            all.extend(
                self.device
                    .peri_config
                    .driver_names()
                    .map(|name| format!("{name}_driver_supported")),
            );
            all.extend(self.device.peri_config.driver_instances());

            all.extend(
                self.device
                    .peri_config
                    .properties()
                    .filter_map(|(name, optional, value)| {
                        let is_unset = matches!(value, Value::Unset);
                        let mut syms = match value {
                            Value::Boolean(true) => Some(vec![name.to_string()]),
                            Value::NumberList(_) => None,
                            Value::String(value) => Some(vec![format!("{name}=\"{value}\"")]),
                            Value::Generic(v) => v.cfgs(),
                            Value::StringList(values) => Some(
                                values
                                    .iter()
                                    .map(|val| {
                                        format!(
                                            "{name}_{}",
                                            val.to_lowercase().replace("-", "_").replace("/", "_")
                                        )
                                    })
                                    .collect(),
                            ),
                            Value::Number(value) => Some(vec![format!("{name}=\"{value}\"")]),
                            _ => None,
                        };

                        if optional && !is_unset {
                            syms.get_or_insert_default().push(format!("{name}_is_set"));
                        }

                        syms
                    })
                    .flatten(),
            );
            all
        })
    }

    /// Does the configuration contain `item`?
    pub fn contains(&self, item: &str) -> bool {
        // Normalize the item to match the exact name of the symbols.
        let normalized = item.replace('.', "_");
        self.all().iter().any(|i| i.replace('.', "_") == normalized)
    }

    pub fn generate_metadata(&self) -> TokenStream {
        let properties = self.generate_properties();
        let peris = self.generate_peripherals();
        let gpios = self.generate_gpios();

        quote! {
            #properties
            #peris
            #gpios
        }
    }

    fn generate_properties(&self) -> TokenStream {
        let chip_name = self.name();
        let chip_pretty_name = Chip::from_str(&chip_name)
            .expect("Valid chip name")
            .pretty_name()
            .to_string();

        // Translate the chip properties into a macro that can be used in esp-hal:
        let arch = self.device.arch.as_ref();
        let cores = number(self.device.cores);
        let trm = &self.device.trm;

        let mut macros = vec![];

        let peripheral_properties =
            self.device
                .peri_config
                .properties()
                .flat_map(|(name, _optional, value)| match value {
                    Value::Number(value) => {
                        let value = number(value); // ensure no numeric suffix is added
                        quote! {
                            (#name) => { #value };
                            (#name, str) => { stringify!(#value) };
                        }
                    }
                    Value::Boolean(value) => quote! {
                        (#name) => { #value };
                    },
                    Value::String(value) => quote! {
                        (#name) => { #value };
                    },
                    Value::NumberList(numbers) => {
                        let numbers = numbers.into_iter().map(number).collect::<Vec<_>>();
                        macros.push(generate_for_each_macro(
                            &name.replace(".", "_"),
                            &[("all", &numbers)],
                        ));
                        quote! {}
                    }
                    Value::Generic(v) => {
                        if let Some(for_each) = v.macros() {
                            macros.push(for_each);
                        }
                        v.property_macro_branches()
                    }
                    Value::Unset | Value::StringList(_) => {
                        quote! {}
                    }
                });

        quote! {
            /// The name of the chip as `&str`
            ///
            /// # Example
            ///
            /// ```rust, no_run
            /// use esp_hal::chip;
            /// let chip_name = chip!();
            #[doc = concat!("assert_eq!(chip_name, ", chip!(), ")")]
            /// ```
            #[macro_export]
            #[cfg_attr(docsrs, doc(cfg(feature = "_device-selected")))]
            macro_rules! chip {
                () => { #chip_name };
            }

            /// The pretty name of the chip as `&str`
            ///
            /// # Example
            ///
            /// ```rust, no_run
            /// use esp_hal::chip;
            /// let chip_name = chip_pretty!();
            #[doc = concat!("assert_eq!(chip_name, ", chip_pretty!(), ")")]
            /// ```
            #[macro_export]
            #[cfg_attr(docsrs, doc(cfg(feature = "_device-selected")))]
            macro_rules! chip_pretty {
                () => { #chip_pretty_name };
            }

            /// The properties of this chip and its drivers.
            #[macro_export]
            #[cfg_attr(docsrs, doc(cfg(feature = "_device-selected")))]
            macro_rules! property {
                ("chip") => { #chip_name };
                ("arch") => { #arch };
                ("cores") => { #cores };
                ("cores", str) => { stringify!(#cores) };
                ("trm") => { #trm };
                #(#peripheral_properties)*
            }

            #(#macros)*
        }
    }

    fn generate_gpios(&self) -> TokenStream {
        let Some(gpio) = self.device.peri_config.gpio.as_ref() else {
            // No GPIOs defined, nothing to do.
            return quote! {};
        };

        cfg::generate_gpios(
            gpio,
            self.device.peri_config.lp_io.as_ref().map(|lp| &lp.signals),
        )
    }

    fn generate_peripherals(&self) -> TokenStream {
        let mut tokens = TokenStream::new();

        // TODO: repeat for all drivers that have Instance traits
        if let Some(peri) = self.device.peri_config.i2c_master.as_ref() {
            tokens.extend(cfg::generate_i2c_master_peripherals(
                peri,
                self.peripherals(),
            ));
        };
        if let Some(peri) = self.device.peri_config.i2s.as_ref() {
            tokens.extend(cfg::generate_i2s_peripherals(peri));
        };
        if let Some(peri) = self.device.peri_config.uart.as_ref() {
            tokens.extend(cfg::generate_uart_peripherals(peri));
        }
        if let Some(peri) = self.device.peri_config.spi_master.as_ref() {
            tokens.extend(cfg::generate_spi_master_peripherals(peri));
        };
        if let Some(peri) = self.device.peri_config.spi_slave.as_ref() {
            tokens.extend(cfg::generate_spi_slave_peripherals(peri));
        };
        if let Some(peri) = self.device.peri_config.pcnt.as_ref() {
            tokens.extend(cfg::generate_pcnt_peripherals(peri));
        };
        if let Some(peri) = self.device.peri_config.canfd.as_ref() {
            tokens.extend(cfg::generate_canfd_peripherals(peri));
        };
        if let Some(peri) = self.device.peri_config.ledc.as_ref()
            && peri.support_status.is_supported()
        {
            tokens.extend(cfg::generate_ledc_peripherals(peri));
        };

        tokens.extend(self.generate_peripherals_macro());

        tokens
    }

    fn generate_peripherals_macro(&self) -> TokenStream {
        let mut all_peripherals = vec![];
        let mut singleton_peripherals = vec![];
        let mut dma_peripherals: Vec<(String, u32, proc_macro2::Ident)> = vec![];
        let mut dma2d_channels = TokenStream::new();

        let mut stable_peris = vec![];

        for p in self.peripherals().iter() {
            if p.stable && !stable_peris.contains(&p.name.as_str()) {
                stable_peris.push(p.name.as_str());
            }
        }

        if let Some(gpio) = self.device.peri_config.gpio.as_ref() {
            for gpio in gpio.pins_and_signals.pins.iter() {
                let pin = format_ident!("GPIO{}", gpio.pin);
                let mut docs = format!("GPIO{} peripheral singleton", gpio.pin);

                let limitations = gpio.limitations();

                if !limitations.is_empty() {
                    // Append a marker and an explanation to the short description
                    let limitations = limitations
                        .iter()
                        .map(|limitation| format!("<li>{}</li>", limitation))
                        .collect::<Vec<_>>()
                        .join("\n");
                    write!(
                        &mut docs,
                        r#" (Limitations exist)

<section class="warning">
This pin may be available with certain limitations. Check your hardware to make sure whether you can use it.
<ul>
{limitations}
</ul>
</section>"#,
                    )
                    .unwrap();
                }
                let docs = docs.lines();
                let tokens = quote! {
                    #(#[doc = #docs])* #pin <= virtual ()
                };
                all_peripherals.push(quote! { @peri_type #tokens });

                // The pin type is always defined - drivers and the `for_each_gpio` family of
                // macros refer to it unconditionally. Only the `Peripherals` field is hidden, so
                // that an application cannot safely take a pin the crystal is driving.
                let cfg = if gpio.is_xtal32k() {
                    quote! { #[cfg(not(use_xtal32k))] }
                } else {
                    quote! {}
                };
                singleton_peripherals.push(stable_singleton(&cfg, &pin));
            }
        }

        if let Some(dma) = self.device.peri_config.dma.as_ref() {
            for engine in dma.engines.engines.iter() {
                for channel in engine.channels.iter() {
                    let ch_name = format_ident!("{}", channel.name);
                    let singleton_doc = format!("{} peripheral singleton", channel.name);
                    let pac = match &channel.pac {
                        Some(pac_name) => format_ident!("{}", pac_name),
                        None => format_ident!("virtual"),
                    };
                    let interrupts: Vec<TokenStream> = match (
                        &channel.interrupt,
                        &channel.interrupt_in,
                        &channel.interrupt_out,
                    ) {
                        (Some(interrupt), None, None) => {
                            let interrupt = format_ident!("{}", interrupt);
                            vec![quote! {
                                #interrupt: { bind_dma_interrupt, enable_dma_interrupt, disable_dma_interrupt }
                            }]
                        }
                        (None, Some(interrupt_in), Some(interrupt_out)) => {
                            let interrupt_in = format_ident!("{}", interrupt_in);
                            let interrupt_out = format_ident!("{}", interrupt_out);
                            vec![
                                quote! { #interrupt_in: { bind_dma_in_interrupt, enable_dma_in_interrupt, disable_dma_in_interrupt } },
                                quote! { #interrupt_out: { bind_dma_out_interrupt, enable_dma_out_interrupt, disable_dma_out_interrupt } },
                            ]
                        }
                        _ => vec![],
                    };
                    let tokens = quote! {
                        #[doc = #singleton_doc] #ch_name <= #pac ( #(#interrupts),* )
                    };
                    all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                    singleton_peripherals.push(unstable_singleton(&quote! {}, &ch_name));
                }
            }
        }

        if let Some(dma2d) = self.device.peri_config.dma2d.as_ref()
            && dma2d.support_status.is_supported()
        {
            let mut tx = vec![];
            let mut rx = vec![];
            for (direction, variant_prefix, count, channels) in [
                ("TX", "Tx", dma2d.tx_channel_count, &mut tx),
                ("RX", "Rx", dma2d.rx_channel_count, &mut rx),
            ] {
                for index in 0..count {
                    let name = format_ident!("DMA2D_{direction}_CH{index}");
                    let variant = format_ident!("{variant_prefix}Ch{index}");
                    let docs = format!("{name} peripheral singleton");
                    let index = number(index);
                    all_peripherals.push(quote! {
                        @peri_type #[doc = #docs] #name <= virtual () (unstable)
                    });
                    singleton_peripherals.push(unstable_singleton(&quote! {}, &name));
                    channels.push(quote! { #index, #name, #variant });
                }
            }
            dma2d_channels = generate_for_each_macro("dma2d_channel", &[("tx", &tx), ("rx", &rx)]);
        }

        if let Some(pcnt) = self.device.peri_config.pcnt.as_ref()
            && pcnt.support_status.is_supported()
        {
            for instance in pcnt.instances.iter() {
                for unit in 0..instance.instance_config.units.len() {
                    let name = format_ident!("{}", cfg::singleton_name(&instance.name, unit));
                    let singleton_doc = format!("{} peripheral singleton", name);
                    let tokens = quote! {
                        #[doc = #singleton_doc] #name <= virtual ()
                    };
                    all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                    singleton_peripherals.push(unstable_singleton(&quote! {}, &name));
                }
            }
        }

        if let Some(dac) = self.device.peri_config.dac.as_ref()
            && dac.support_status.is_supported()
        {
            for channel in 1..=dac.channel_count.count {
                let name = format_ident!("DAC{channel}");
                let singleton_doc = format!("{name} peripheral singleton");
                let tokens = quote! {
                    #[doc = #singleton_doc] #name <= virtual ()
                };
                all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                singleton_peripherals.push(unstable_singleton(&quote! {}, &name));
            }
        }

        if let Some(sdmmc) = self.device.peri_config.sdmmc.as_ref()
            && sdmmc.support_status.is_supported()
        {
            for index in 0..sdmmc.slot_config.len() {
                let name = format_ident!("SDMMC_SLOT{index}");
                let singleton_doc = format!("SDMMC slot {index}.");
                let tokens = quote! {
                    #[doc = #singleton_doc] #name <= virtual ()
                };
                all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                singleton_peripherals.push(unstable_singleton(&quote! {}, &name));
            }
        }

        if let Some(rmt) = self.device.peri_config.rmt.as_ref()
            && rmt.support_status.is_supported()
        {
            for (channel, capability) in rmt.channels.0.iter().enumerate() {
                let name = format_ident!("RMT_CH{channel}");
                let direction = match capability {
                    cfg::RmtChannelCapability::Tx => "Transmit only.",
                    cfg::RmtChannelCapability::Rx => "Receive only.",
                    cfg::RmtChannelCapability::RxTx => "Transmit or receive.",
                };
                let singleton_doc = format!("RMT channel {channel}. {direction}");
                let tokens = quote! {
                    #[doc = #singleton_doc] #name <= virtual ()
                };
                all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                singleton_peripherals.push(unstable_singleton(&quote! {}, &name));
            }
        }

        if let Some(sdm) = self.device.peri_config.sdm.as_ref()
            && sdm.support_status.is_supported()
        {
            for channel in 0..sdm.channel_count.count {
                let ch_name = format_ident!("SDM_CH{channel}");
                let singleton_doc = format!("SDM_CH{channel} peripheral singleton");
                let tokens = quote! {
                    #[doc = #singleton_doc] #ch_name <= virtual ()
                };
                all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                singleton_peripherals.push(unstable_singleton(&quote! {}, &ch_name));
            }
        }

        if let Some(ledc) = self.device.peri_config.ledc.as_ref()
            && ledc.support_status.is_supported()
        {
            for singleton in cfg::ledc_timers(ledc)
                .into_iter()
                .chain(cfg::ledc_channels(ledc))
            {
                let name = format_ident!("{}", singleton.name);
                let singleton_doc = format!("{name} peripheral singleton");
                let tokens = quote! {
                    #[doc = #singleton_doc] #name <= virtual ()
                };
                all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                singleton_peripherals.push(unstable_singleton(&quote! {}, &name));
            }
        }

        if let Some(etm) = self.device.peri_config.etm.as_ref()
            && etm.support_status.is_supported()
        {
            for channel in 0..etm.channel_count.count {
                let name = format_ident!("ETM_CH{channel}");
                let singleton_doc = format!("{name} peripheral singleton");
                let tokens = quote! {
                    #[doc = #singleton_doc] #name <= virtual ()
                };
                all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                singleton_peripherals.push(unstable_singleton(&quote! {}, &name));
            }
        }

        for peri in self.peripherals().iter() {
            let hal = format_ident!("{}", peri.name);
            let pac = if peri.is_virtual {
                format_ident!("virtual")
            } else {
                format_ident!("{}", peri.pac_name.as_deref().unwrap_or(peri.name.as_str()))
            };
            // Make sure we have a stable order
            let mut interrupts = peri.interrupts.iter().collect::<Vec<_>>();
            interrupts.sort_by_key(|(k, _)| k.as_str());
            let interrupts = interrupts.iter().map(|(k, v)| {
                let pac_interrupt_name = format_ident!("{v}");
                let bind = format_ident!("bind_{k}_interrupt");
                let enable = format_ident!("enable_{k}_interrupt");
                let disable = format_ident!("disable_{k}_interrupt");
                quote! { #pac_interrupt_name: { #bind, #enable, #disable } }
            });
            let singleton_doc = format!("{} peripheral singleton", peri.name);
            let tokens = quote! {
                #[doc = #singleton_doc] #hal <= #pac ( #(#interrupts),* )
            };
            if stable_peris
                .iter()
                .any(|p| peri.name.eq_ignore_ascii_case(p))
            {
                all_peripherals.push(quote! { @peri_type #tokens });
                if !peri.hidden {
                    singleton_peripherals.push(stable_singleton(&quote! {}, &hal));
                }
            } else {
                all_peripherals.push(quote! { @peri_type #tokens (unstable) });
                if !peri.hidden {
                    singleton_peripherals.push(unstable_singleton(&quote! {}, &hal));
                }
            }
        }

        if let Some(dma) = self.device.peri_config.dma.as_ref() {
            for engine in dma.engines.engines.iter() {
                use convert_case::{Case, Casing};
                let channel = engine.name.from_case(Case::Snake).to_case(Case::Pascal);
                let any_channel = format_ident!("{channel}Channel");
                for instance in &engine.peripheral_instances {
                    dma_peripherals.push((
                        instance.name.clone(),
                        instance.dma_id,
                        any_channel.clone(),
                    ));
                }
            }
        }

        dma_peripherals.sort_by_key(|(_, dma_id, _)| *dma_id);

        let mut dma_eligible = vec![];
        for (name, dma_id, any_channel) in dma_peripherals {
            use convert_case::{Boundary, Case, Casing, pattern};

            let peri = format_ident!("{}", name);
            let dma_id_num = number(dma_id);
            let variant_name = format_ident!(
                "{}",
                name.from_case(Case::Custom {
                    boundaries: &[Boundary::LOWER_UPPER, Boundary::UNDERSCORE],
                    pattern: pattern::capital,
                    delim: "",
                })
                .to_case(Case::Pascal)
            );
            dma_eligible.push(quote! { #peri, #variant_name, #dma_id_num, #any_channel });
        }

        dma2d_channels.extend(generate_for_each_macro(
            "peripheral",
            &[
                ("all", &all_peripherals),
                ("singletons", &singleton_peripherals),
                ("dma_eligible", &dma_eligible),
            ],
        ));
        dma2d_channels
    }

    pub fn active_cfgs(&self) -> Vec<String> {
        let mut cfgs = vec![];

        // Define all necessary configuration symbols for the configured device:
        for symbol in self.all() {
            cfgs.push(symbol.replace('.', "_"));
        }

        cfgs
    }

    /// For each symbol generates a cargo directive that activates it.
    pub fn list_of_cfgs(&self) -> Vec<String> {
        self.active_cfgs()
            .iter()
            .map(|cfg| format!("cargo:rustc-cfg={cfg}"))
            .collect()
    }
}

// A stable entry of the `singletons` branch of `for_each_peripheral!`.
fn stable_singleton(cfg: &TokenStream, name: &proc_macro2::Ident) -> TokenStream {
    quote! { #cfg #name }
}

// An unstable entry of the `singletons` branch of `for_each_peripheral!`.
// `cfg` is repeated due to a rust limitation.
fn unstable_singleton(cfg: &TokenStream, name: &proc_macro2::Ident) -> TokenStream {
    quote! { #cfg #name (unstable #cfg) }
}

type Branch<'a> = (&'a str, &'a [TokenStream]);

fn generate_for_each_macro(name: &str, branches: &[Branch<'_>]) -> TokenStream {
    let macro_name = format_ident!("for_each_{name}");

    let flat_branches = branches.iter().flat_map(|b| b.1.iter());
    let repeat_names = branches.iter().map(|b| TokenStream::from_str(b.0).unwrap());
    let repeat_branches = branches.iter().map(|b| b.1);
    let inner = format_ident!("_for_each_inner_{name}");

    quote! {
        // This macro is called in esp-hal to implement a driver's
        // Instance trait for available peripherals. It works by defining, then calling an inner
        // macro that substitutes the properties into the template provided by the call in esp-hal.
        #[macro_export]
        #[cfg_attr(docsrs, doc(cfg(feature = "_device-selected")))]
        macro_rules! #macro_name {
            (
                $($pattern:tt => $code:tt;)*
            ) => {
                macro_rules! #inner {
                    $(($pattern) => $code;)*
                    ($other:tt) => {}
                }

                // Generate single macro calls with each branch
                // Usage:
                // ```
                // for_each_x! {
                //     ( $pattern ) => {
                //         $code
                //     }
                // }
                // ```
                #( #inner!(( #flat_branches ));)*

                // Generate a single macro call with all branches.
                // Usage:
                // ```
                // for_each_x! {
                //     (all $( ($pattern) ),*) => {
                //         $( $code )*
                //     }
                // }
                // ```
                #( #inner!( (#repeat_names #( (#repeat_branches) ),*) ); )*
            };
        }
    }
}

pub fn generate_build_script_utils() -> TokenStream {
    // The union of every chip's symbols, deduplicated while preserving first-seen order.
    // This is the list of all symbols that any supported chip can possibly define.
    let all_possible_symbols = {
        let possible_symbols = Chip::list_of_possible_symbols();
        let mut cfgs = Vec::with_capacity(possible_symbols.len());
        for (sym, values) in possible_symbols.iter() {
            if values.is_none() {
                cfgs.push(sym.to_string());
            }
        }

        for (sym, values) in possible_symbols.iter() {
            if let Some(values) = values {
                cfgs.push(format!("{sym}, values({})", values.join(",")));
            }
        }
        cfgs
    };

    let chip = Chip::iter()
        .map(|c| format_ident!("{}", c.name()))
        .collect::<Vec<_>>();
    let feature_env = Chip::iter().map(|c| format!("CARGO_FEATURE_{}", c.as_ref().to_uppercase()));
    let name = Chip::iter()
        .map(|c| c.as_ref().to_string())
        .collect::<Vec<_>>();
    let all_chip_features = name.join(", ");
    let config = Chip::iter().map(|chip| {
        let config = Config::for_chip(&chip);
        let symbols = config.active_cfgs();
        let arch = config.device.arch.to_string();
        let target = config.device.target.as_str();
        let cfgs = config.list_of_cfgs();
        let soc_config = config.device.peri_config.soc.as_ref().unwrap();
        let memory_regions = soc_config.config.memory_map.ranges.iter().map(|r| {
            let name = r.name.as_str();
            let start = number_hex(r.range.start);
            let end = number_hex(r.range.end);
            quote! {
                (#name, MemoryRegion {
                    address_range: #start .. #end,
                })
            }
        });
        let pins = config
            .device
            .peri_config
            .gpio
            .as_ref()
            .map(|gpio| {
                gpio.pins_and_signals
                    .pins
                    .iter()
                    .map(|pin| {
                        let num = number(pin.pin);
                        let limitations = pin.limitations().into_iter().map(|limitation| {
                            let mut value = String::new();
                            serde::Serialize::serialize(
                                &limitation,
                                toml::ser::ValueSerializer::new(&mut value),
                            )
                            .expect("Serializing limitations should be infallible");

                            TokenStream::from_str(&value)
                                .expect("Valid TOML string can be re-parsed as Rust strings")
                        });
                        quote! {
                            PinInfo {
                                pin: #num,
                                limitations: &[#(#limitations,)*],
                            }
                        }
                    })
                    .collect::<Vec<_>>()
            })
            .unwrap_or_default();
        quote! {
            Config {
                architecture: #arch,
                target: #target,
                symbols: &[
                    #(#symbols,)*
                ],
                cfgs: &[
                    #(#cfgs,)*
                ],
                memory_layout: &MemoryLayout {
                    regions: &[
                        #(#memory_regions,)*
                    ],
                },
                pins: &[
                    #(#pins,)*
                ]
            }
        }
    });

    let bail_message = format!(
        "Expected exactly one of the following features to be enabled: {all_chip_features}"
    );

    let from_str_err = format!("Unknown chip {{s}}. Possible options: {all_chip_features}");

    quote! {
        use core::ops::Range;

        extern crate alloc;

        // make it possible to build documentation without `std`.
        #[cfg(docsrs)]
        macro_rules! println {
            ($($any:tt)*) => {};
        }

        #[doc(hidden)]
        #[macro_export]
        macro_rules! __assert_features_logic {
            ($op:tt, $limit:expr, $msg:literal, $($feature:literal),+ $(,)?) => {{
                let enabled: Vec<&str> = [
                    $( if cfg!(feature = $feature) { Some($feature) } else { None }, )+
                ]
                .into_iter()
                .flatten()
                .collect();

                assert!(
                    enabled.len() $op $limit,
                    concat!($msg, ": {}.\nCurrently enabled: {}. This might be caused by enabled default features.\n"),
                    [$($feature),+].join(", "),
                    if enabled.is_empty() {
                        "none".to_string()
                    } else {
                        enabled.join(", ")
                    }
                );
            }};
        }

        #[macro_export]
        macro_rules! assert_unique_features {
            ($($f:literal),+ $(,)?) => {
                $crate::__assert_features_logic!(
                    <=,
                    1,
                    "\nAt most one of the following features must be enabled",
                    $($f),+
                );
            };
        }

        #[macro_export]
        macro_rules! assert_unique_used_features {
            ($($f:literal),+ $(,)?) => {
                $crate::__assert_features_logic!(
                    ==,
                    1,
                    "\nExactly one of the following features must be enabled",
                    $($f),+
                );
            };
        }

        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        #[cfg_attr(docsrs, doc(cfg(feature = "build-script")))]
        pub enum Chip {
            #(#chip),*
        }

        impl core::str::FromStr for Chip {
            type Err = alloc::string::String;

            fn from_str(s: &str) -> Result<Self, Self::Err> {
                match s {
                    #( #name => Ok(Self::#chip), )*
                    _ => Err(alloc::format!(#from_str_err)),
                }
            }
        }

        impl Chip {
            /// Tries to extract the active chip from the active cargo features.
            ///
            /// Exactly one device feature must be enabled for this function to succeed.
            pub fn from_cargo_feature() -> Result<Self, &'static str> {
                let all_chips = [
                    #((#feature_env, Self::#chip)),*
                ];

                let mut chip = None;

                for (env, c) in all_chips {
                    if std::env::var(env).is_ok() {
                        if chip.is_some() {
                            return Err(#bail_message);
                        }
                        chip = Some(c);
                    }
                }

                match chip {
                    Some(chip) => Ok(chip),
                    None => Err(#bail_message),
                }
            }

            /// Returns whether the current chip uses the Tensilica Xtensa ISA.
            pub fn is_xtensa(self) -> bool {
                self.config().architecture == "xtensa"
            }

            /// The target triple of the current chip.
            pub fn target(self) -> &'static str {
                self.config().target
            }

            /// The simple name of the current chip.
            ///
            /// ## Example
            ///
            /// ```rust,no_run
            /// assert_eq!(Chip::Esp32s3.name(), "esp32s3");
            /// ```
            pub fn name(self) -> &'static str {
                match self {
                    #( Self::#chip => #name ),*
                }
            }

            /// Returns whether the chip configuration contains the given symbol.
            ///
            /// This function is a short-hand for `self.all_symbols().contains(&symbol)`.
            ///
            /// ## Example
            ///
            /// ```rust,no_run
            /// assert!(Chip::Esp32s3.contains("soc_has_pcnt"));
            /// ```
            pub fn contains(self, symbol: &str) -> bool {
                self.all_symbols().contains(&symbol)
            }

            /// Calling this function will define all cfg symbols for the firmware crate to use.
            pub fn define_cfgs(self) {
                self.config().define_cfgs()
            }

            /// Returns all symbols as a big slice.
            ///
            /// ## Example
            ///
            /// ```rust,no_run
            /// assert!(Chip::Esp32s3.all_symbols().contains("soc_has_pcnt"));
            /// ```
            pub fn all_symbols(&self) -> &'static [&'static str] {
                self.config().symbols
            }

            /// Returns memory layout information.
            pub fn memory_layout(&self) -> &'static MemoryLayout {
                self.config().memory_layout
            }

            /// Returns information about all pins.
            pub fn pins(&self) -> &'static [PinInfo] {
                self.config().pins
            }

            /// Returns an iterator over all chips.
            ///
            /// ## Example
            ///
            /// ```rust,no_run
            /// assert!(Chip::iter().any(|c| c == Chip::Esp32));
            /// ```
            pub fn iter() -> impl Iterator<Item = Chip> {
                [
                    #( Self::#chip ),*
                ]
                .into_iter()
            }

            fn config(self) -> Config {
                match self {
                    #( Self::#chip => #config ),*
                }
            }

            /// Returns the list of all symbols that any supported chip can define.
            ///
            /// Unlike [`Chip::all_symbols`], which returns the symbols defined for the
            /// selected chip, this returns the union of the symbols across every chip.
            ///
            /// Key-value configurations are returned with the syntax `cfg(<symbol>, values(<values>))`,
            /// as used by `cargo:rustc-check-cfg` directives.
            pub fn all_possible_symbols() -> &'static [&'static str] {
                &[
                    #(#all_possible_symbols,)*
                ]
            }
        }

        /// Information about a memory region.
        pub struct MemoryRegion {
            address_range: Range<u32>,
        }

        impl MemoryRegion {
            /// Returns the address range of the memory region.
            pub fn range(&self) -> Range<u32> {
                self.address_range.clone()
            }

            /// Returns the size of the memory region in bytes.
            pub fn size(&self) -> u32 {
                self.address_range.end - self.address_range.start
            }
        }

        /// Information about the memory layout of a chip.
        pub struct MemoryLayout {
            regions: &'static [(&'static str, MemoryRegion)],
        }

        impl MemoryLayout {
            /// Returns the memory region with the given name.
            pub fn region(&self, name: &str) -> Option<&'static MemoryRegion> {
                self.regions
                    .iter()
                    .find_map(|(n, r)| if *n == name { Some(r) } else { None })
            }
        }

        /// Information about a specific pin.
        #[non_exhaustive]
        pub struct PinInfo {
            /// The pin number.
            pub pin: usize,

            /// The list of possible restriction categories for this pin.
            ///
            /// This can include "strapping", "spi_psram", etc.
            pub limitations: &'static [&'static str],
        }

        struct Config {
            architecture: &'static str,
            target: &'static str,
            symbols: &'static [&'static str],
            cfgs: &'static [&'static str],
            memory_layout: &'static MemoryLayout,
            pins: &'static [PinInfo],
        }

        impl Config {
            fn define_cfgs(&self) {
                emit_check_cfg_directives();
                for cfg in self.cfgs {
                    println!("{cfg}");
                }
            }
        }

        /// Prints `cargo:rustc-check-cfg` lines.
        pub fn emit_check_cfg_directives() {
            println!("cargo:rustc-check-cfg=cfg(not_really_docsrs)");
            println!("cargo:rustc-check-cfg=cfg(semver_checks)");

            for cfg in Chip::all_possible_symbols() {
                println!("cargo:rustc-check-cfg=cfg({cfg})");
            }
        }
    }
}

pub fn generate_lib_rs() -> TokenStream {
    let chips = Chip::iter().map(|c| {
        let feature = format!("{c}");
        let file = format!("_generated_{c}.rs");
        quote! {
            #[cfg(feature = #feature)]
            include!(#file);
        }
    });

    quote! {
        //! # (Generated) metadata for Espressif MCUs.
        //!
        //! This crate provides properties that are specific to various Espressif microcontrollers,
        //! and provides macros to work with peripherals, pins, and various other parts of the chips.
        //!
        //! This crate can be used both in firmware, as well as in build scripts, but the usage is different.
        //!
        //! ## Usage in build scripts
        //!
        //! To use the `Chip` enum, add the crate to your `Cargo.toml` build
        //! dependencies, with the `build-script` feature:
        //!
        //! ```toml
        //! [build-dependencies]
        //! esp-metadata-generated = { version = "...", features = ["build-script"] }
        //! ```
        //!
        //! ## Usage in firmware
        //!
        //! To use the various macros, add the crate to your `Cargo.toml` dependencies.
        //! A device-specific feature needs to be enabled in order to use the crate, usually
        //! picked by the user:
        //!
        //! ```toml
        //! [dependencies]
        //! esp-metadata-generated = { version = "..." }
        //! # ...
        //!
        //! [features]
        //! esp32 = ["esp-metadata-generated/esp32"]
        //! esp32c2 = ["esp-metadata-generated/esp32c2"]
        //! # ...
        //! ```
        //!
        //! ## `for_each` macros
        //!
        //! The basic syntax of this macro looks like a macro definition with two distinct syntax options:
        //!
        //! ```rust, no_run
        //! for_each_peripherals! {
        //!     // Individual matcher, invoked separately for each peripheral instance
        //!     ( <individual match syntax> ) => { /* some code */ };
        //!
        //!     // Repeated matcher, invoked once with all peripheral instances
        //!     ( all $( (<individual match syntax>) ),* ) => { /* some code */ };
        //! }
        //! ```
        //!
        //! You can specify any number of matchers in the same invocation.
        //!
        //! > The way code is generated, you will need to use the full `return` syntax to return any
        //! > values from code generated with these macros.
        //!
        //! ### Using the individual matcher
        //!
        //! In this use case, each item's data is individually passed through the macro. This can be used to
        //! generate code for each item separately, allowing specializing the implementation where needed.
        //!
        //! ```rust,no_run
        //! for_each_gpio! {
        //!   // Example data: `(0, GPIO0 (_5 => EMAC_TX_CLK) (_1 => CLK_OUT1 _5 => EMAC_TX_CLK) ([Input] [Output]))`
        //!   ($n:literal, $gpio:ident ($($digital_input_function:ident => $digital_input_signal:ident)*) ($($digital_output_function:ident => $digital_output_signal:ident)*) ($($pin_attribute:ident)*)) => { /* some code */ };
        //!
        //!   // You can create matchers with data filled in. This example will specifically match GPIO2
        //!   ($n:literal, GPIO2 $input_af:tt $output_af:tt $attributes:tt) => { /* Additional case only for GPIO2 */ };
        //! }
        //! ```
        //!
        //! Different macros can have multiple different syntax options for their individual matchers, usually
        //! to provide more detailed information, while preserving simpler syntax for more basic use cases.
        //! Consult each macro's documentation for available options.
        //!
        //! ### Repeated matcher
        //!
        //! With this option, all data is passed through the macro all at once. This form can be used to,
        //! for example, generate struct fields. If the macro has multiple individual matcher options,
        //! there are separate repeated matchers for each of the options.
        //!
        //! To use this option, start the match pattern with the name of the individual matcher option. When
        //! there is only a single individual matcher option, its repeated matcher is named `all` unless
        //! otherwise specified by the macro.
        //!
        //! ```rust,no_run
        //! // Example usage to create a struct containing all GPIOs:
        //! for_each_gpio! {
        //!     (all $( ($n:literal, $gpio:ident $_af_ins:tt $_af_outs:tt $_attrs:tt) ),*) => {
        //!         struct Gpios {
        //!             $(
        //!                 #[doc = concat!(" The ", stringify!($n), "th GPIO pin")]
        //!                 pub $gpio: Gpio<$n>,
        //!             )*
        //!         }
        //!     };
        //! }
        //! ```
        #![cfg_attr(docsrs, feature(doc_cfg))]
        #![cfg_attr(not(feature = "build-script"), no_std)]

        #(#chips)*

        #[cfg(any(feature = "build-script", docsrs))]
        include!( "_build_script_utils.rs");

        #[cfg(feature = "build-script")]
        mod linker_scripts;
        #[cfg(feature = "build-script")]
        pub use linker_scripts::LinkerScriptRenderer;
    }
}

impl SupportItem {
    fn chip_status(&self, chip: Chip) -> SupportStatus {
        Config::for_chip(&chip)
            .device
            .peri_config
            .support_status(self.config_group)
    }

    /// Returns true if this driver is supported (partially or fully) on at least one chip.
    fn is_implemented(&self) -> bool {
        Chip::iter().any(|chip| self.chip_status(chip).is_supported())
    }

    /// Returns the driver-wide icon and optional tracking issue for the README summary table.
    fn readme_status(&self) -> (&'static str, Option<u32>) {
        if self.is_implemented() {
            (self.stability.icon(), self.stability.issue())
        } else {
            let mut not_supported = Chip::iter().filter_map(|chip| {
                let status = self.chip_status(chip);
                (status.status == SupportStatusLevel::NotSupported).then_some(status.issue)
            });

            let shared_issue = not_supported.next().flatten().and_then(|first| {
                not_supported
                    .all(|issue| issue == Some(first))
                    .then_some(first)
            });

            (SupportStatusLevel::NotSupported.icon(), shared_issue)
        }
    }

    fn write_html_api_cell(&self, output: &mut impl Write) -> std::fmt::Result {
        if self.is_implemented() {
            write_html_status_cell(
                output,
                Some("api-col"),
                self.stability.icon(),
                self.stability.short_label(),
                self.stability.issue(),
            )
        } else {
            write!(
                output,
                r#"<td class="api-col"><span class="not-impl" title="Not supported">—</span></td>"#
            )
        }
    }
}

impl SupportStatus {
    fn write_html_cell(&self, output: &mut impl Write) -> std::fmt::Result {
        match self.status {
            SupportStatusLevel::NotAvailable => {
                write!(
                    output,
                    r#"<td class="na-cell" title="Not available">—</td>"#
                )
            }
            level => write_html_status_cell(output, None, level.icon(), level.status(), self.issue),
        }
    }
}

fn visible_driver_groups() -> Vec<(&'static str, Vec<&'static SupportItem>)> {
    // A group is written where its first driver is declared, so the order of
    // the tables is controlled by the order of the driver definitions.
    let mut groups: Vec<(&'static str, Vec<&'static SupportItem>)> = Vec::new();
    for driver in PeriConfig::drivers()
        .iter()
        .filter(|driver| !driver.hide_from_peri_table)
    {
        if let Some((_, drivers)) = groups.iter_mut().find(|(group, _)| *group == driver.group) {
            drivers.push(driver);
        } else {
            groups.push((driver.group, vec![driver]));
        }
    }
    groups
}

/// Returns the `(chip, driver name)` pairs of the support table that are marked as
/// partially supported, but do not link to an issue that says what is missing.
pub fn partial_support_without_issue() -> Vec<(Chip, &'static str)> {
    let mut unlinked = Vec::new();
    for driver in PeriConfig::drivers()
        .iter()
        .filter(|driver| !driver.hide_from_peri_table)
    {
        for chip in Chip::iter() {
            let status = driver.chip_status(chip);
            if status.status == SupportStatusLevel::Partial && status.issue.is_none() {
                unlinked.push((chip, driver.name));
            }
        }
    }
    unlinked
}

const PERIPHERAL_SUPPORT_INDEX_URL: &str =
    "https://docs.espressif.com/projects/rust/esp-hal/main/index.html";

fn group_slug(group: &str) -> String {
    group.to_ascii_lowercase().replace(' ', "-")
}

pub fn generate_chip_support_status(output: &mut impl Write) -> std::fmt::Result {
    writeln!(
        output,
        "For a detailed per-chip support matrix, see the [documentation index]({PERIPHERAL_SUPPORT_INDEX_URL}#peripheral-support)."
    )?;
    writeln!(output)?;

    // The legend applies to every table, so it is written once, before the
    // first one.
    DriverStability::write_legend(output)?;
    writeln!(output)?;

    let mut issues = Vec::new();
    for (group, drivers) in visible_driver_groups() {
        let slug = group_slug(group);
        writeln!(
            output,
            "### [{group}]({PERIPHERAL_SUPPORT_INDEX_URL}#{slug})"
        )?;
        writeln!(output)?;
        write_support_table(output, &drivers, &mut issues)?;
        writeln!(output)?;
    }

    // Print issue link definitions
    issues.sort();
    issues.dedup();

    if !issues.is_empty() {
        writeln!(
            output,
            "[^1]: This cell is clickable and will open the peripheral's issue on GitHub"
        )?;
        writeln!(output)?;
    }
    for issue in issues {
        writeln!(
            output,
            "[{issue}]: https://github.com/esp-rs/esp-hal/issues/{issue}"
        )?;
    }

    Ok(())
}

/// Writes the support table of a single driver group, and collects the issues
/// its cells link to.
fn write_support_table(
    output: &mut impl Write,
    drivers: &[&SupportItem],
    issues: &mut Vec<u32>,
) -> std::fmt::Result {
    let nothing = "";
    let status_header = "Status";

    // The width of the first column is calculated per table, so that adding a
    // driver only reflows the table it is added to.
    let driver_col_width = std::iter::once("Driver")
        .chain(drivers.iter().map(|driver| driver.name))
        .map(|c| c.len())
        .max()
        .unwrap();

    // Header
    writeln!(
        output,
        "| {:driver_col_width$} | {status_header} |",
        "Driver"
    )?;

    // Header separator
    writeln!(
        output,
        "| {nothing:-<driver_col_width$} |:{nothing:-<width$}:|",
        width = status_header.len()
    )?;

    // Driver support status
    for driver in drivers {
        let name = driver.name;
        let (icon, issue) = driver.readme_status();
        // VSCode displays emojis just a bit wider than 2 characters, making this
        // approximation a bit too wide but good enough.
        let status_cell_width = status_header.len() - !icon.is_empty() as usize;

        write!(output, "| {name:driver_col_width$} |")?;
        if let Some(issue) = issue {
            writeln!(output, " [{icon}][{issue}] [^1] |")?;
            issues.push(issue);
        } else {
            writeln!(output, " {icon:status_cell_width$} |")?;
        }
    }

    Ok(())
}

/// Generates the collapsible HTML peripheral support groups for the `esp-hal`
/// documentation index page.
pub fn generate_chip_support_status_html(output: &mut impl Write) -> std::fmt::Result {
    let chip_headers: String = Chip::iter()
        .map(|chip| format!("<th>{}</th>", chip.pretty_name()))
        .collect();

    for (group, drivers) in visible_driver_groups() {
        let slug = group_slug(group);
        let count = drivers.len();
        let driver_word = if count == 1 { "driver" } else { "drivers" };

        writeln!(
            output,
            r#"        <details class="peri-group" id="{slug}">
          <summary class="peri-group-summary">
            <span>{group}</span>
            <span class="peri-group-count">{count} {driver_word}</span>
          </summary>
          <div class="peri-table-wrap">
            <table class="peri-table">
              <thead>
                <tr>
                  <th class="driver-col">Driver</th>
                  <th class="api-col">API</th>
                  {chip_headers}
                </tr>
              </thead>
              <tbody>"#
        )?;

        for driver in drivers {
            write!(
                output,
                r#"                <tr><td class="driver-col">{}</td>"#,
                driver.name
            )?;
            driver.write_html_api_cell(output)?;
            for chip in Chip::iter() {
                driver.chip_status(chip).write_html_cell(output)?;
            }
            writeln!(output, "</tr>")?;
        }

        writeln!(
            output,
            r#"              </tbody>
            </table>
          </div>
        </details>"#
        )?;
    }

    Ok(())
}

fn write_html_status_cell(
    output: &mut impl Write,
    class: Option<&str>,
    icon: &str,
    label: &str,
    issue: Option<u32>,
) -> std::fmt::Result {
    let class_attr = match class {
        Some(c) => format!(r#" class="{c}""#),
        None => String::new(),
    };
    if let Some(issue) = issue {
        write!(
            output,
            r#"<td{class_attr}><a class="issue-link" href="https://github.com/esp-rs/esp-hal/issues/{issue}" title="{label} (issue #{issue})">{icon}</a></td>"#
        )
    } else {
        write!(
            output,
            r#"<td{class_attr}><span title="{label}">{icon}</span></td>"#
        )
    }
}

pub fn generate_supported_devices_table(output: &mut impl Write) -> std::fmt::Result {
    writeln!(output, "| Chip  | Documentation | Target | Note  |")?;
    writeln!(output, "| :---: | :-----------: | :----: | :---: |")?;

    for chip in Chip::iter() {
        let config = Config::for_chip(&chip);
        writeln!(
            output,
            "| {pretty} | [Datasheet][{chip}-datasheet] [TRM][{chip}-trm] | `{target}` | {note} |",
            pretty = chip.pretty_name(),
            target = config.device.target,
            note = config.device.support_note,
        )?;
    }

    writeln!(output)?;

    for chip in Chip::iter() {
        let config = Config::for_chip(&chip);
        writeln!(output, "[{chip}-datasheet]: {}", config.device.datasheet)?;
        writeln!(output, "[{chip}-trm]: {}", config.device.trm)?;
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn supported_devices_table_uses_metadata() {
        let mut table = String::new();
        generate_supported_devices_table(&mut table).unwrap();

        for chip in Chip::iter() {
            let config = Config::for_chip(&chip);
            assert!(table.contains(&config.device.datasheet));
            assert!(table.contains(&config.device.trm));
            assert!(table.contains(&config.device.target));
        }
    }
}
