use proc_macro2::TokenStream;
use quote::{format_ident, quote};

use crate::{cfg::LedcProperties, generate_for_each_macro, number};

/// A virtual timer or channel singleton of the LEDC peripheral.
pub(crate) struct LedcSingleton {
    pub(crate) name: String,
    variant: String,
    index: u32,
    high_speed: bool,
}

fn singletons(ledc: &LedcProperties, kind: (&str, &str), count: u32) -> Vec<LedcSingleton> {
    let speed_modes: &[(&str, &str, bool)] = if ledc.has_high_speed_mode {
        &[("", "", false), ("HS_", "Hs", true)]
    } else {
        &[("", "", false)]
    };

    speed_modes
        .iter()
        .flat_map(|&(infix, variant_infix, high_speed)| {
            (0..count).map(move |index| LedcSingleton {
                name: format!("LEDC_{infix}{}{index}", kind.0),
                variant: format!("Ledc{variant_infix}{}{index}", kind.1),
                index,
                high_speed,
            })
        })
        .collect()
}

/// Returns the timer singletons: `LEDC_TIMERn`, and `LEDC_HS_TIMERn` on chips with high-speed
/// mode.
pub(crate) fn ledc_timers(ledc: &LedcProperties) -> Vec<LedcSingleton> {
    singletons(ledc, ("TIMER", "Timer"), ledc.timer_count)
}

/// Returns the channel singletons: `LEDC_CHn`, and `LEDC_HS_CHn` on chips with high-speed mode.
pub(crate) fn ledc_channels(ledc: &LedcProperties) -> Vec<LedcSingleton> {
    singletons(ledc, ("CH", "Ch"), ledc.channel_count)
}

/// Generates `for_each_ledc_timer!` and `for_each_ledc_channel!`, which implement the LEDC
/// `Instance` traits for each singleton.
pub(crate) fn generate_ledc_peripherals(ledc: &LedcProperties) -> TokenStream {
    let timers = ledc_timers(ledc)
        .iter()
        .map(|timer| {
            let peri = format_ident!("{}", timer.name);
            let variant = format_ident!("{}", timer.variant);
            let index = number(timer.index);
            let high_speed = timer.high_speed;
            quote! { #index, #peri, #variant, #high_speed }
        })
        .collect::<Vec<_>>();

    let channels = ledc_channels(ledc)
        .iter()
        .map(|channel| {
            let peri = format_ident!("{}", channel.name);
            let variant = format_ident!("{}", channel.variant);
            let speed = if channel.high_speed { "HS" } else { "LS" };
            let signal = format_ident!("LEDC_{speed}_SIG{}", channel.index);
            let index = number(channel.index);
            let high_speed = channel.high_speed;
            quote! { #index, #peri, #variant, #signal, #high_speed }
        })
        .collect::<Vec<_>>();

    let timers = generate_for_each_macro("ledc_timer", &[("all", &timers)]);
    let channels = generate_for_each_macro("ledc_channel", &[("all", &channels)]);

    quote! {
        #timers
        #channels
    }
}
