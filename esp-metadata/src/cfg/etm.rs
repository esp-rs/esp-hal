use proc_macro2::TokenStream;
use quote::{format_ident, quote};

use crate::{cfg::GenericProperty, generate_for_each_macro, number};

/// A row of the event or task table in the ETM chapter of the TRM.
#[derive(Clone, Debug, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct EtmSignal {
    name: String,
    id: u8,
}

/// The events and tasks of [device.etm].
#[derive(Clone, Debug, Default, serde::Deserialize)]
pub(crate) struct EtmSignals {
    #[serde(default)]
    events: Vec<EtmSignal>,
    #[serde(default)]
    tasks: Vec<EtmSignal>,
}

impl GenericProperty for EtmSignals {
    fn macros(&self) -> Option<TokenStream> {
        let render = |signals: &[EtmSignal]| {
            signals
                .iter()
                .map(|signal| {
                    let name = format_ident!("{}", signal.name);
                    let id = number(signal.id);
                    quote! { #name, #id }
                })
                .collect::<Vec<_>>()
        };
        let events = generate_for_each_macro("etm_event", &[("all", &render(&self.events))]);
        let tasks = generate_for_each_macro("etm_task", &[("all", &render(&self.tasks))]);

        Some(quote! {
            #events
            #tasks
        })
    }
}

#[derive(Clone, Debug, serde::Deserialize)]
#[serde(transparent)]
pub struct EtmChannels {
    pub(crate) count: u32,
}

impl GenericProperty for EtmChannels {
    fn macros(&self) -> Option<TokenStream> {
        let channels = (0..self.count)
            .map(|channel| {
                let peri = format_ident!("ETM_CH{channel}");
                let variant = format_ident!("EtmCh{channel}");
                let channel = number(channel);
                quote! { #channel, #peri, #variant }
            })
            .collect::<Vec<_>>();

        Some(generate_for_each_macro(
            "etm_channel",
            &[("channels", &channels)],
        ))
    }

    fn property_macro_branches(&self) -> TokenStream {
        let count = number(self.count);

        quote! {
            ("etm.channel_count") => {
                #count
            };
            ("etm.channel_count", str) => {
                stringify!(#count)
            };
        }
    }
}
