use proc_macro2::{Ident, Span, TokenStream};
use syn::{Item, Token, parse::Parser, parse2, punctuated::Punctuated, spanned::Spanned};

pub fn ram(args: TokenStream, input: TokenStream) -> TokenStream {
    expand(args, input, true)
}

#[cfg(any(test, feature = "__esp_idf_bootloader"))]
pub fn reclaimed(args: TokenStream, input: TokenStream) -> TokenStream {
    expand(quote::quote!(reclaimed, #args), input, false)
}

fn expand(args: TokenStream, input: TokenStream, deprecate_reclaimed: bool) -> TokenStream {
    let attr_args = match Punctuated::<syn::Meta, Token![,]>::parse_terminated.parse2(args) {
        Ok(v) => v,
        Err(e) => return e.to_compile_error(),
    };

    let mut rtc_fast = false;
    let mut rtc_slow = false;
    let mut checked = false;
    let mut dram2_uninit = false;
    let mut dcache_reclaimed = false;
    let mut persistent = false;
    let mut zeroed = false;
    let mut uncached = false;
    let mut psram = false;

    for attr_arg in &attr_args {
        match attr_arg {
            syn::Meta::List(list) if list.path.is_ident("unstable") => {
                let nested = &list.tokens;
                let nested_args = match Punctuated::<syn::Meta, Token![,]>::parse_terminated
                    .parse2(nested.clone())
                {
                    Ok(v) => v,
                    Err(e) => return e.to_compile_error(),
                };

                for meta in nested_args {
                    match meta {
                        syn::Meta::Path(path) => {
                            let Some(ident) = path.get_ident() else {
                                return syn::Error::new(
                                    path.span(),
                                    "Expected identifier inside `unstable(...)`",
                                )
                                .into_compile_error();
                            };
                            let arg = match ident {
                                i if i == "rtc_fast" => &mut rtc_fast,
                                i if i == "rtc_slow" => &mut rtc_slow,
                                i if i == "checked" => &mut checked,
                                i if i == "persistent" => &mut persistent,
                                i if i == "dcache_reclaimed" => &mut dcache_reclaimed,
                                i if i == "zeroed" => &mut zeroed,
                                i if i == "uncached" => &mut uncached,
                                i if i == "psram" => &mut psram,
                                i => {
                                    return syn::Error::new(
                                        i.span(),
                                        format!("Unknown unstable argument `{i}`"),
                                    )
                                    .into_compile_error();
                                }
                            };

                            if *arg {
                                return syn::Error::new(
                                    ident.span(),
                                    format!("Argument `{ident}` is already set"),
                                )
                                .into_compile_error();
                            }

                            *arg = true;
                        }
                        _ => {
                            return syn::Error::new(
                                list.span(),
                                "Expected identifiers inside `unstable(...)`",
                            )
                            .into_compile_error();
                        }
                    }
                }
            }

            syn::Meta::Path(path) => {
                let Some(ident) = path.get_ident() else {
                    return syn::Error::new(path.span(), "Expected identifier")
                        .into_compile_error();
                };
                let arg = match ident {
                    i if i == "reclaimed" => {
                        if !cfg!(test) && !cfg!(feature = "__esp_idf_bootloader") {
                            return syn::Error::new(
                                ident.span(),
                                "`ram(reclaimed)` requires the esp-idf bootloader",
                            )
                            .into_compile_error();
                        }

                        &mut dram2_uninit
                    }
                    _ => {
                        return syn::Error::new(
                            ident.span(),
                            format!("`{ident}` must be wrapped in `unstable(...)`"),
                        )
                        .into_compile_error();
                    }
                };

                if *arg {
                    return syn::Error::new(
                        ident.span(),
                        format!("Argument `{ident}` is already set"),
                    )
                    .into_compile_error();
                }
                *arg = true;
            }

            _ => {
                return syn::Error::new(attr_arg.span(), "Unsupported attribute syntax for `ram`")
                    .into_compile_error();
            }
        }
    }

    let item: Item = crate::unwrap_or_compile_error!(parse2(input));

    #[cfg(not(feature = "rtc-slow"))]
    if rtc_slow {
        return syn::Error::new(
            Span::call_site(),
            "rtc_slow is not available for this target",
        )
        .into_compile_error();
    }

    #[cfg(not(feature = "rtc-fast"))]
    if rtc_fast {
        return syn::Error::new(
            Span::call_site(),
            "rtc_fast is not available for this target",
        )
        .into_compile_error();
    }

    #[cfg(not(feature = "dcache-reclaimed"))]
    if dcache_reclaimed {
        return syn::Error::new(
            Span::call_site(),
            "dcache_reclaimed is not available for this target",
        )
        .into_compile_error();
    }

    #[cfg(not(feature = "uncached"))]
    if uncached {
        return syn::Error::new(
            Span::call_site(),
            "uncached is not available for this target",
        )
        .into_compile_error();
    }

    let is_fn = matches!(item, Item::Fn(_));

    // The memory option comes before the initialization option.
    let options = [
        (rtc_fast, "rtc_fast"),
        (rtc_slow, "rtc_slow"),
        (checked, "checked"),
        (dram2_uninit, "reclaimed"),
        (dcache_reclaimed, "dcache_reclaimed"),
        (uncached, "uncached"),
        (psram, "psram"),
        (persistent, "persistent"),
        (zeroed, "zeroed"),
    ]
    .into_iter()
    .filter_map(|(set, name)| set.then_some(name))
    .collect::<Vec<_>>();

    // The `.ram.` part prevents a clash with named sections, such as `.rwtext.interrupt`.
    let section_name = match (is_fn, options.as_slice()) {
        (true, []) => Ok(".rwtext.ram"),
        (true, ["rtc_fast"]) => Ok(".rtc_fast.text.ram"),
        (true, ["rtc_slow"]) => Ok(".rtc_slow.text.ram"),
        (true, ["checked"]) => Ok(".rwtext.checked"),

        (false, []) => Ok(".data"),
        (false, ["reclaimed"]) => Ok(".dram2_uninit"),
        (false, ["reclaimed", "zeroed"]) => Ok(".dram2_uninit.bss"),
        (false, ["dcache_reclaimed"]) => Ok(".dcache_reclaimed_uninit"),

        (false, ["uncached"]) => Ok(".uncached.data"),
        (false, ["uncached", "zeroed"]) => Ok(".uncached.bss"),

        (false, ["psram"]) => Ok(".psram.data"),
        // The compiler emits a static as NOBITS only when the section name starts with `.bss`.
        (false, ["psram", "zeroed"]) => Ok(".bss.psram"),

        (false, ["rtc_fast"]) => Ok(".rtc_fast.data"),
        (false, ["rtc_fast", "persistent"]) => Ok(".rtc_fast.persistent"),
        (false, ["rtc_fast", "zeroed"]) => Ok(".rtc_fast.bss"),

        (false, ["rtc_slow"]) => Ok(".rtc_slow.data"),
        (false, ["rtc_slow", "persistent"]) => Ok(".rtc_slow.persistent"),
        (false, ["rtc_slow", "zeroed"]) => Ok(".rtc_slow.bss"),

        _ => Err(()),
    };

    // Items with the same `link_section` share one input section. The linker keeps or drops an
    // input section whole, so each item gets a separate section. The module path tells two items
    // of one name apart.
    let section = match (&item, section_name) {
        (Item::Fn(function), Ok(section_name)) => {
            let base = format!("{section_name}.");
            let name = function.sig.ident.to_string();
            // A naked function does not accept an `inline` attribute.
            let inline = (!is_naked(&function.attrs)).then(|| {
                quote::quote! {
                    #[inline(never)] // make certain function is not inlined
                }
            });
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(#base, ::core::module_path!(), ".", #name))]
                #inline
            }
        }
        (Item::Static(static_item), Ok(section_name)) => {
            let base = format!("{section_name}.");
            let name = static_item.ident.to_string();
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(#base, ::core::module_path!(), ".", #name))]
            }
        }
        (_, Ok(section_name)) => quote::quote! {
            #[unsafe(link_section = #section_name)]
        },
        (_, Err(_)) => {
            return syn::Error::new(Span::call_site(), "Invalid combination of ram arguments")
                .into_compile_error();
        }
    };

    let trait_check = if zeroed {
        Some("zeroable")
    } else if persistent {
        Some("persistable")
    } else if dram2_uninit || dcache_reclaimed {
        Some("uninit")
    } else {
        None
    };
    let trait_check = trait_check.map(|name| {
        let hal = hal_crate();

        let assertion = quote::format_ident!("assert_is_{name}");
        let Item::Static(ref item) = item else {
            return syn::Error::new(Span::call_site(), "Expected a `static`").into_compile_error();
        };
        let ty = &item.ty;
        quote::quote! {
            const _: () = #hal::__macro_implementation::#assertion::<#ty>();
        }
    });

    let psram_check = psram.then(|| {
        let hal = hal_crate();
        quote::quote! {
            const _: () = #hal::__macro_implementation::assert_psram_available();
        }
    });

    let deprecation = (dram2_uninit && deprecate_reclaimed).then(|| {
        let hal = hal_crate();
        // `#[allow(deprecated)]` on the static has to reach the `const` that uses the deprecated
        // item. An expectation stays on the static only, as it would go unfulfilled on one of them.
        let lint_attrs = match &item {
            Item::Static(item) => item
                .attrs
                .iter()
                .filter(|a| {
                    ["allow", "warn", "deny", "forbid"]
                        .iter()
                        .any(|lint| a.path().is_ident(lint))
                })
                .collect(),
            _ => Vec::new(),
        };
        quote::quote! {
            #(#lint_attrs)*
            const _: () = #hal::__macro_implementation::ram_reclaimed_is_deprecated();
        }
    });

    quote::quote! {
        #section
        #item
        #trait_check
        #psram_check
        #deprecation
    }
}

fn is_naked(attrs: &[syn::Attribute]) -> bool {
    attrs.iter().any(|attr| {
        attr.path().is_ident("naked")
            || (attr.path().is_ident("unsafe")
                && attr
                    .parse_args::<syn::Path>()
                    .is_ok_and(|path| path.is_ident("naked")))
    })
}

/// The path to esp-hal in the crate that uses the attribute, or `crate` inside esp-hal.
fn hal_crate() -> Ident {
    use proc_macro_crate::{FoundCrate, crate_name};

    Ident::new(
        match crate_name("esp-hal") {
            Ok(FoundCrate::Name(ref name)) => name,
            _ => "crate",
        },
        Span::call_site(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_rwtext() {
        let result = ram(
            quote::quote! {}.into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rwtext.ram.", ::core::module_path!(), ".", "foo"))]
                #[inline (never)]
                fn foo () { }
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-fast")]
    #[test]
    fn test_rtc_fast_text() {
        let result = ram(
            quote::quote! {
                unstable(rtc_fast)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_fast.text.ram.", ::core::module_path!(), ".", "foo"))]
                #[inline (never)]
                fn foo () { }
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-slow")]
    #[test]
    fn test_rtc_slow_text() {
        let result = ram(
            quote::quote! {
                unstable(rtc_slow)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_slow.text.ram.", ::core::module_path!(), ".", "foo"))]
                #[inline (never)]
                fn foo () { }
            }
            .to_string()
        );
    }

    #[test]
    fn test_checked_text() {
        let result = ram(
            quote::quote! {
                unstable(checked)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rwtext.checked.", ::core::module_path!(), ".", "foo"))]
                #[inline (never)]
                fn foo () { }
            }
            .to_string()
        );
    }

    #[test]
    fn test_cache_suspend_safe_is_unknown() {
        let result = ram(
            quote::quote! {
                unstable(cache_suspend_safe)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Unknown unstable argument `cache_suspend_safe`" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_checked_naked() {
        let result = ram(
            quote::quote! {
                unstable(checked)
            }
            .into(),
            quote::quote! {
                #[unsafe(naked)]
                extern "C" fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rwtext.checked.", ::core::module_path!(), ".", "foo"))]
                #[unsafe(naked)]
                extern "C" fn foo () { }
            }
            .to_string()
        );
    }

    #[test]
    fn test_checked_static() {
        let result = ram(
            quote::quote! {
                unstable(checked)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Invalid combination of ram arguments" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_data() {
        let result = ram(
            quote::quote! {}.into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".data.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO:[u8;10] = [0;10];
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-fast")]
    #[test]
    fn test_rtc_fast_data() {
        let result = ram(
            quote::quote! {
                unstable(rtc_fast)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_fast.data.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO:[u8;10] = [0;10];
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-slow")]
    #[test]
    fn test_rtc_slow_data() {
        let result = ram(
            quote::quote! {
                unstable(rtc_slow)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_slow.data.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO:[u8;10] = [0;10];
            }
            .to_string()
        );
    }

    #[test]
    fn test_ram_reclaimed_deprecated() {
        let result = ram(
            quote::quote! {
                reclaimed
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(".dram2_uninit.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO: [u8;10] = [0;10];
                const _ : () = crate::__macro_implementation::assert_is_uninit::<[u8;10]>();
                const _ : () = crate::__macro_implementation::ram_reclaimed_is_deprecated();
            }
            .to_string()
        );
    }

    #[test]
    fn test_ram_reclaimed_deprecated_propagates_lint_attrs() {
        let result = ram(
            quote::quote! {
                reclaimed
            }
            .into(),
            quote::quote! {
                #[allow(deprecated)]
                #[expect(static_mut_refs)]
                static mut FOO: core::mem::MaybeUninit<u8> = core::mem::MaybeUninit::uninit();
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(".dram2_uninit.", ::core::module_path!(), ".", "FOO"))]
                #[allow(deprecated)]
                #[expect(static_mut_refs)]
                static mut FOO: core::mem::MaybeUninit<u8> = core::mem::MaybeUninit::uninit();
                const _ : () = crate::__macro_implementation::assert_is_uninit::<core::mem::MaybeUninit<u8> >();
                #[allow(deprecated)]
                const _ : () = crate::__macro_implementation::ram_reclaimed_is_deprecated();
            }
            .to_string()
        );
    }

    #[test]
    fn test_reclaimed() {
        let result = reclaimed(
            quote::quote! {}.into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(".dram2_uninit.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO: [u8;10] = [0;10];
                const _ : () = crate::__macro_implementation::assert_is_uninit::<[u8;10]>();
            }
            .to_string()
        );
    }

    #[test]
    fn test_reclaimed_zeroed() {
        let result = reclaimed(
            quote::quote! {
                unstable(zeroed)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(".dram2_uninit.bss.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO: [u8;10] = [0;10];
                const _ : () = crate::__macro_implementation::assert_is_zeroable::<[u8;10]>();
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-fast")]
    #[test]
    fn test_rtc_fast_data_zeroed() {
        let result = ram(
            quote::quote! {
                unstable(rtc_fast,zeroed)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_fast.bss.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO:[u8;10] = [0;10];
                const _: () = crate::__macro_implementation::assert_is_zeroable::<[u8; 10]>();
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-fast")]
    #[test]
    fn test_rtc_fast_data_persistent() {
        let result = ram(
            quote::quote! {
                unstable(rtc_fast,persistent)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_fast.persistent.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO:[u8;10] = [0;10];
                const _: () = crate::__macro_implementation::assert_is_persistable::<[u8; 10]>();
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-slow")]
    #[test]
    fn test_rtc_slow_data_zeroed() {
        let result = ram(
            quote::quote! {
                unstable(rtc_slow,zeroed)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_slow.bss.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO:[u8;10] = [0;10];
                const _: () = crate::__macro_implementation::assert_is_zeroable::<[u8; 10]>();
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-slow")]
    #[test]
    fn test_rtc_slow_data_persistent() {
        let result = ram(
            quote::quote! {
                unstable(rtc_slow,persistent)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe (link_section = ::core::concat!(".rtc_slow.persistent.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO:[u8;10] = [0;10];
                const _: () = crate::__macro_implementation::assert_is_persistable::<[u8; 10]>();
            }
            .to_string()
        );
    }

    #[test]
    fn test_illegal_arg() {
        let result = ram(
            quote::quote! {
                test()
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Unsupported attribute syntax for `ram`" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_illegal_arg2() {
        let result = ram(
            quote::quote! {
                unstable(unstable(unstable))
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Expected identifiers inside `unstable(...)`" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_illegal_arg3() {
        let result = ram(
            quote::quote! {
                unstable(unknown)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Unknown unstable argument `unknown`" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_illegal_arg4() {
        let result = ram(
            quote::quote! {
                unstable(rtc_fast,rtc_fast)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Argument `rtc_fast` is already set" }
            }
            .to_string()
        );
    }

    #[cfg(all(feature = "rtc-slow", feature = "rtc-fast"))]
    #[test]
    fn test_illegal_arg5() {
        let result = ram(
            quote::quote! {
                unstable(rtc_slow,rtc_fast)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Invalid combination of ram arguments" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_illegal_arg6() {
        let result = ram(
            quote::quote! {
                rtc_fast
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "`rtc_fast` must be wrapped in `unstable(...)`" }
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-fast")]
    #[test]
    fn test_rtc_fast_data_persistent_on_local_var() {
        let result = ram(
            quote::quote! {
                unstable(rtc_fast,persistent)
            }
            .into(),
            quote::quote! {
                mut foo: [u8; 10] = [0; 10];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "expected one of: `fn`, `extern`, `use`, `static`, `const`, `unsafe`, `mod`, `type`, `struct`, `enum`, `union`, `trait`, `auto`, `impl`, `default`, `macro`, identifier, `self`, `super`, `crate`, `::`" }
            }
            .to_string()
        );
    }

    #[cfg(feature = "rtc-fast")]
    #[test]
    fn test_rtc_fast_data_persistent_on_non_static() {
        let result = ram(
            quote::quote! {
                unstable(rtc_fast,persistent)
            }
            .into(),
            quote::quote! {
                struct Foo {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ".rtc_fast.persistent")]
                struct Foo { }
                ::core::compile_error!{ "Expected a `static`" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_uncached_availablility() {
        let result = ram(
            quote::quote! {
                unstable(uncached)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 4] = [0; 4];
            }
            .into(),
        );

        let expectation = cfg_select! {
            feature = "uncached" => quote::quote! {
                #[unsafe(link_section = ::core::concat!(".uncached.data.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO: [u8; 4] = [0; 4];
            },
            _ => quote::quote! {
                ::core::compile_error!{ "uncached is not available for this target" }
            },
        };

        assert_eq!(result.to_string(), expectation.to_string());
    }

    #[cfg(feature = "uncached")]
    #[test]
    fn test_uncached_bss() {
        let result = ram(
            quote::quote! {
                unstable(uncached, zeroed)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 4] = [0; 4];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(".uncached.bss.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO: [u8; 4] = [0; 4];
                const _: () = crate::__macro_implementation::assert_is_zeroable::<[u8; 4]>();
            }
            .to_string()
        );
    }

    #[cfg(feature = "uncached")]
    #[test]
    fn test_uncached_persistent() {
        let result = ram(
            quote::quote! {
                unstable(uncached, persistent)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 4] = [0; 4];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Invalid combination of ram arguments" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_psram_zeroed() {
        let result = ram(
            quote::quote! {
                unstable(psram, zeroed)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 4] = [0; 4];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(".bss.psram.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO: [u8; 4] = [0; 4];
                const _: () = crate::__macro_implementation::assert_is_zeroable::<[u8; 4]>();
                const _: () = crate::__macro_implementation::assert_psram_available();
            }
            .to_string()
        );
    }

    #[test]
    fn test_psram() {
        let result = ram(
            quote::quote! {
                unstable(psram)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 4] = [1; 4];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                #[unsafe(link_section = ::core::concat!(".psram.data.", ::core::module_path!(), ".", "FOO"))]
                static mut FOO: [u8; 4] = [1; 4];
                const _: () = crate::__macro_implementation::assert_psram_available();
            }
            .to_string()
        );
    }

    #[test]
    fn test_psram_persistent() {
        let result = ram(
            quote::quote! {
                unstable(psram, persistent)
            }
            .into(),
            quote::quote! {
                static mut FOO: [u8; 4] = [0; 4];
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Invalid combination of ram arguments" }
            }
            .to_string()
        );
    }

    #[test]
    fn test_psram_fn() {
        let result = ram(
            quote::quote! {
                unstable(psram)
            }
            .into(),
            quote::quote! {
                fn foo() {}
            }
            .into(),
        );

        assert_eq!(
            result.to_string(),
            quote::quote! {
                ::core::compile_error!{ "Invalid combination of ram arguments" }
            }
            .to_string()
        );
    }
}
