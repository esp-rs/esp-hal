use proc_macro2::TokenStream;
use quote::format_ident;

use crate::{cfg::GenericProperty, generate_for_each_macro, number};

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
                quote::quote! { #channel, #peri, #variant }
            })
            .collect::<Vec<_>>();

        Some(generate_for_each_macro(
            "etm_channel",
            &[("channels", &channels)],
        ))
    }

    fn property_macro_branches(&self) -> TokenStream {
        let count = number(self.count);

        quote::quote! {
            ("etm.channel_count") => {
                #count
            };
            ("etm.channel_count", str) => {
                stringify!(#count)
            };
        }
    }
}
