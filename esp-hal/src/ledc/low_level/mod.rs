//! Register access for the LEDC driver.
//!
//! - `v1`: ESP32. Has a high-speed (HS) and a low-speed (LS) group.
//! - `v2`: ESP32-S2, ESP32-S3, ESP32-C2, ESP32-C3. LS only.
//! - `v3`: ESP32-C5, ESP32-C6, ESP32-H2. LS only, fade settings are in the gamma registers.
//!
//! How the hardware works:
//!
//! - A timer counts from 0 to `2^duty_res - 1` and wraps. One round is one PWM period.
//! - A channel output is high while the counter is between HPOINT and HPOINT + duty. The driver
//!   keeps HPOINT = 0, so the output is high for the first `duty` counts.
//! - The channel reads the duty register only when a fade starts (`duty_start`). A fade adds or
//!   subtracts `duty_per_step` every `cycles_per_step` periods, `duty_steps` times. To set a duty
//!   without fading, the driver starts a fade of 1 step that adds 0.
//! - The hardware sets `duty_chng_end` when a fade ends.
//! - LS timers and channels apply new values only after `para_up`. HS ones apply them by themselves
//!   at the next period. v2 and v3 ignore `high_speed`.
//! - The divisor has 8 fractional bits (256 = 1.0), the duty register has 4 (`duty << 4`).

#[cfg_attr(ledc_version = "1", path = "v1.rs")]
#[cfg_attr(ledc_version = "2", path = "v2.rs")]
#[cfg_attr(ledc_version = "3", path = "v3.rs")]
mod version;

pub(super) use version::*;
