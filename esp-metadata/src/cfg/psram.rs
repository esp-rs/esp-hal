use crate::cfg::GenericProperty;

/// The PSRAM driver family. Each value is a module of `esp_hal::psram`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PsramDriver {
    /// The ESP32 PSRAM driver.
    Esp32,
    /// The ESP32-S2 and ESP32-S3 drivers.
    Xtensa,
    /// The quad SPI driver of the RISC-V chips.
    Quad,
    /// The octal and hex SPI driver.
    OctHex,
}

/// Generates the `psram_driver` cfg.
impl GenericProperty for PsramDriver {
    fn cfgs(&self) -> Option<Vec<String>> {
        let driver = match self {
            Self::Esp32 => "esp32",
            Self::Xtensa => "xtensa",
            Self::Quad => "quad",
            Self::OctHex => "oct_hex",
        };

        Some(vec![format!("psram_driver=\"{driver}\"")])
    }
}
