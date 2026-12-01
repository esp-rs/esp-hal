//! Clock multiplexer support.

use anyhow::{Context, Result};
use convert_case::{Boundary, Case, Casing, pattern};
use proc_macro2::{Ident, TokenStream};
use quote::{format_ident, quote};
use serde::Deserialize;
use somni_parser::ast;

use crate::cfg::{
    ClockTreeNodeInstance,
    clock_tree::{
        Bounds,
        ClockTreeNodeType,
        ConfiguresExpression,
        EarlyInit,
        RootSource,
        RootSourceArm,
        SourceFrequencySignature,
        ValidationContext,
        config_type_name,
        rustc_cfg_attr,
    },
    soc::ProcessedClockData,
};

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Multiplexer {
    /// The unique name of the clock tree item.
    ///
    /// Empty when this multiplexer is a group preset; the map key / instantiating clock supplies
    /// the name.
    #[serde(default)]
    pub name: String,

    #[serde(default)]
    always_on: bool,

    #[serde(default)]
    wake_locking: bool,

    /// Generate `<node>_early_init_<variant>` for each variant whose source is `early_init`, or
    /// always on without an enable. The function selects the variant and requests the node before
    /// `main`, without the lock, logging, or a panic path. It needs `ClockTree::unlocked`, and
    /// calls `configure_<node>_early_impl` and `enable_<node>_early_impl`, which the HAL provides.
    /// With `early_init = "<cfg>"`, the functions exist only under that cfg.
    ///
    /// Not supported with `always_on`, `wake_locking`, or `configures`.
    #[serde(default)]
    early_init: EarlyInit,

    /// A new selection applies at the bus clock update, so the CPU runs from the old source until
    /// then. For this multiplexer, the generator emits `hold_root_clock_source` and
    /// `release_root_clock_source`. At most one multiplexer has this flag, and only on a chip with
    /// a bus clock update.
    #[serde(default)]
    applies_at_bus_clock_update: bool,

    /// Optional `#[cfg(...)]` expression. The node is omitted when the condition is false.
    #[serde(default)]
    cfg: Option<String>,

    // reject: Option<RejectExpression>,
    pub variants: Vec<MultiplexerVariant>,
}

impl Multiplexer {
    pub(crate) fn set_wake_locking(&mut self, wake_locking: bool) {
        self.wake_locking = wake_locking;
    }

    pub(crate) fn set_always_on(&mut self, always_on: bool) {
        self.always_on = always_on;
    }

    pub(crate) fn applies_at_bus_clock_update(&self) -> bool {
        self.applies_at_bus_clock_update
    }
}

impl ClockTreeNodeType for Multiplexer {
    fn name(&self) -> &str {
        &self.name
    }

    fn output_bounds(&self, instance: &ClockTreeNodeInstance, tree: &ProcessedClockData) -> Bounds {
        variant_bounds(&self.variants, instance, tree)
    }

    fn always_on(&self) -> bool {
        self.always_on
    }

    fn wake_locking(&self) -> bool {
        self.wake_locking
    }

    fn early_init(&self) -> EarlyInit {
        self.early_init.clone()
    }

    /// One function per variant: a `match` on the variant would reach the request of a source that
    /// cannot start early.
    fn early_init_functions(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> Result<TokenStream> {
        let name = instance.name_str();
        anyhow::ensure!(
            self.is_configurable() && !self.has_configures(),
            "Clock node `{name}`: `early_init` needs a configurable multiplexer without `configures`"
        );
        let ty_name = instance.config_type_name();
        let receiver = instance.properties.receiver();
        let config_field = instance.properties.indexed_config_accessor();
        let hal_impl = instance.early_configure_impl_name();
        let cache_name = instance.freq_cache_static_name();
        let cache = if instance.properties.receiver.is_some() {
            quote! { #cache_name[self as usize] }
        } else {
            quote! { #cache_name }
        };

        let mut functions = vec![];
        for variant in &self.variants {
            let upstream = instance.resolve_node(tree, &variant.outputs);
            let (Some(source), Some(frequency)) = (
                upstream.early_request_call(instance)?,
                upstream.early_frequency_expr(tree),
            ) else {
                continue;
            };
            let cache_store = (!instance.skips_frequency_cache(tree)).then(|| {
                quote! { #cache.store(#frequency, ::core::sync::atomic::Ordering::Release); }
            });
            let variant_name = variant.config_enum_variant_name();
            let fn_name =
                instance.suffix_function(&format!("early_init_{}", variant.name.to_lowercase()));
            let cfg_attr = variant.cfg_attr();
            let early_cfg_attrs = instance.early_cfg_attrs();
            let request = instance.early_request_body(source);
            let doc = format!(
                " Selects `{}` for `{name}` and requests `{name}` before `main`, as `{}` and `{}` do. See `ClockTree::unlocked`.",
                variant.outputs,
                instance.config_apply_function_name(),
                instance.request_fn_name()
            );
            functions.push(quote! {
                #early_cfg_attrs
                #cfg_attr
                #[doc = #doc]
                #[inline(always)]
                pub(crate) fn #fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                    #config_field = Some(#ty_name::#variant_name);
                    #cache_store
                    #(#receiver.)* #hal_impl(clocks, #ty_name::#variant_name);
                    #request
                }
            });
        }
        anyhow::ensure!(
            !functions.is_empty(),
            "Clock node `{name}`: no source of this `early_init` multiplexer can start early"
        );

        Ok(quote! { #(#functions)* })
    }

    fn rustc_cfg(&self) -> Option<&str> {
        self.cfg.as_deref()
    }

    fn input_clocks(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> Vec<String> {
        self.upstream_clocks()
            .map(|c| instance.resolve_node(tree, c).name_str().clone())
            .collect()
    }

    fn validate_source_data(
        &self,
        instance: &ClockTreeNodeInstance,
        ctx: &ValidationContext<'_>,
    ) -> Result<()> {
        let mut default = None;
        for variant in &self.variants {
            if variant.default {
                if default.is_some() {
                    anyhow::bail!("Multiplexer {} has multiple default options", self.name);
                }
                default = Some(variant.name.as_str());
            }
            variant
                .validate_source_data(instance, ctx)
                .with_context(|| {
                    format!(
                        "Multiplexer option {}/{} has incorrect data",
                        self.name, variant.name
                    )
                })?;
        }

        Ok(())
    }

    fn is_configurable(&self) -> bool {
        self.upstream_clocks().count() > 1
    }

    fn validate_configures_expr(
        &self,
        instance: &ClockTreeNodeInstance,
        expr: &ConfiguresExpression,
    ) -> Result<()> {
        anyhow::ensure!(
            expr.effect().property.is_none(),
            "Multiplexer config expression for `{}` must not have a property",
            instance.name_str()
        );
        let ast::RightHandExpression::Variable { variable } = &expr.effect().value else {
            anyhow::bail!(
                "Multiplexer config expression for `{}` must be a name",
                instance.name_str()
            );
        };

        let clock_name = instance.name_str();

        let name = expr.name(*variable);
        if !self.variant_names().any(|v| v == name) {
            anyhow::bail!("Multiplexer `{clock_name}` does not have variant `{name}`");
        }

        Ok(())
    }

    fn apply_configuration(
        &self,
        instance: &ClockTreeNodeInstance,
        expr: &ConfiguresExpression,
        _tree: &ProcessedClockData,
    ) -> TokenStream {
        let ast::RightHandExpression::Variable { variable } = &expr.effect().value else {
            unreachable!()
        };

        let config_function = instance.config_apply_function_name();
        let enum_name = instance.config_type_name();

        let configured_name = expr.name(*variable);
        let variant = self
            .variants
            .iter()
            .find(|variant| variant.name == configured_name)
            .unwrap()
            .config_enum_variant_name();

        quote! {
            #config_function(clocks, #enum_name::#variant);
        }
    }

    fn config_apply_function(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        self.impl_config_apply_function(instance, tree)
    }

    fn has_configures(&self) -> bool {
        self.variants
            .iter()
            .any(|variant| !variant.configures.is_empty())
    }

    fn root_source(
        &self,
        instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> RootSource {
        let ty_name = instance.config_type_name();
        let arms = self
            .variants
            .iter()
            .map(|variant| {
                let name = variant.config_enum_variant_name();
                RootSourceArm {
                    cfg_attr: variant.cfg_attr(),
                    pattern: quote! { #ty_name::#name },
                    upstream: variant.outputs.clone(),
                }
            })
            .collect();

        RootSource::Selector {
            subject: quote! { config },
            arms,
        }
    }

    fn node_source_frequency_impl(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> SourceFrequencySignature {
        if self.has_configures() {
            return SourceFrequencySignature::Skip;
        }

        let ty_name = instance.config_type_name();
        let mut variant_frequencies = Vec::with_capacity(self.variants.len());
        let mut variants = Vec::with_capacity(self.variants.len());
        for variant in &self.variants {
            let cfg_attr = variant.cfg_attr();
            let name = variant.config_enum_variant_name();
            let upstream_node = instance.resolve_node(tree, &variant.outputs);
            let Some(frequency) = upstream_node.try_frequency_expr(tree) else {
                return SourceFrequencySignature::Skip;
            };
            variants.push(quote! { #cfg_attr #ty_name::#name });
            variant_frequencies.push(frequency);
        }

        if self.is_configurable() && !self.config_frequency_needs_instance(instance, tree) {
            return SourceFrequencySignature::SameAsConfig;
        }

        SourceFrequencySignature::Selector {
            param_type: quote! { #ty_name },
            param_name: format_ident!("source"),
            body: quote! {
                match source {
                    #(#variants => #variant_frequencies,)*
                }
            },
        }
    }

    fn config_frequency_needs_instance(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> bool {
        self.variants.iter().any(|variant| {
            instance
                .resolve_node(tree, &variant.outputs)
                .properties
                .receiver
                .is_some()
        })
    }

    fn skips_frequency_cache(
        &self,
        _instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> bool {
        self.variants.len() == 1
    }

    fn node_frequency_impl(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        _frequency_receiver: &[TokenStream],
    ) -> TokenStream {
        let ty_name = instance.config_type_name();
        let variants = self
            .variants
            .iter()
            .map(|variant| {
                let cfg_attr = variant.cfg_attr();
                let name = variant.config_enum_variant_name();
                quote! { #cfg_attr #ty_name::#name }
            })
            .collect::<Vec<_>>();

        let variant_frequencies = self
            .variants
            .iter()
            .map(|variant| {
                let upstream_node = instance.resolve_node(tree, &variant.outputs);
                if let Some(frequency) = upstream_node.try_frequency_expr(tree) {
                    frequency
                } else {
                    let frequency_fn = upstream_node.frequency_function_name();
                    let receiver = upstream_node.properties.receiver();
                    quote! { #(#receiver.)* #frequency_fn() }
                }
            })
            .collect::<Vec<_>>();

        if variant_frequencies.len() > 1 {
            quote! {
                match config {
                    #(#variants => #variant_frequencies,)*
                }
            }
        } else {
            let variant_frequency = variant_frequencies.first().unwrap();
            quote! { #variant_frequency }
        }
    }

    fn config_type(&self, instance: &ClockTreeNodeInstance) -> TokenStream {
        let clock_name = instance.name_str();
        let ty_name = instance.config_type_name();

        let derive_default = if self.variants.iter().any(|v| v.default) {
            quote! { Default, }
        } else {
            quote! {}
        };
        let cfg_attr = instance.rustc_cfg_attr();
        let variants = self.variants.iter().map(|v| v.config_enum_variant());

        let docline =
            format!("The list of clock signals that the `{clock_name}` multiplexer can output.");
        quote! {
            #cfg_attr
            #[doc = #docline]
            #[derive(Debug, #derive_default Clone, Copy, PartialEq, Eq, Hash)]
            #[cfg_attr(feature = "defmt", derive(defmt::Format))]
            pub enum #ty_name {
                #(#variants)*
            }
        }
    }

    fn affected_nodes<'s>(&'s self) -> Vec<&'s str> {
        self.configures().collect()
    }

    fn request_direct_dependencies(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        let config_field = instance.properties.indexed_config_accessor();
        self.impl_request_upstream(instance, tree, quote! { unwrap!(#config_field) })
    }

    fn release_direct_dependencies(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        let config_field = instance.properties.indexed_config_accessor();
        self.impl_release_upstream(instance, tree, quote! { unwrap!(#config_field) })
    }

    fn property_macro_branches(
        &self,
        path: &str,
        group: &str,
        config_type_stem: &str,
    ) -> TokenStream {
        if !self.is_configurable() {
            return quote! {};
        }

        let ty = config_type_name(group, config_type_stem);
        let options = self.variants.iter().map(|variant| {
            let cfg_attr = variant.cfg_attr();
            let variant = variant.config_enum_variant_name();
            quote! { #cfg_attr crate::soc::clocks::#ty::#variant }
        });

        quote! {
            (#path) => {
                [#(#options),*]
            };
        }
    }
}

impl Multiplexer {
    fn upstream_clocks(&self) -> impl Iterator<Item = &str> {
        self.variants.iter().map(|v| v.outputs.as_str())
    }

    fn variant_names(&self) -> impl Iterator<Item = &str> {
        self.variants.iter().map(|v| v.name.as_str())
    }

    pub fn configures(&self) -> impl Iterator<Item = &str> {
        self.variants
            .iter()
            .flat_map(|v| v.configures.iter().map(|c| c.effect().node.as_str()))
    }

    pub fn impl_config_apply_function(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        let ty_name = instance.config_type_name();
        let apply_fn_name = instance.config_apply_function_name();
        let hal_impl = format_ident!("{}_impl", apply_fn_name);
        let config_field = instance.properties.indexed_config_accessor();
        let receiver = instance.properties.receiver();
        let refresh_fn = instance.refresh_downstream_function_name();
        let refresh_call = if instance.properties.receiver.is_some() {
            quote! { #refresh_fn(clocks, self); }
        } else {
            quote! { #refresh_fn(clocks); }
        };

        let hal_impl = quote! { #(#receiver.)*#hal_impl };

        let request_upstream = self.impl_request_upstream(instance, tree, quote! { new_selector });
        let release_upstream = self.impl_release_upstream(instance, tree, quote! { old_selector });

        let cfgs = self
            .variants
            .iter()
            .filter_map(|variant| {
                if variant.configures.is_empty() {
                    return None;
                }

                let mut variant_configures = quote! {};

                for cfg_expr in variant.configures.iter() {
                    let affected_node = instance.resolve_node(tree, &cfg_expr.effect().node);
                    let config_expr = affected_node.apply_configuration(&cfg_expr, tree);

                    variant_configures = quote! {
                        #variant_configures
                        #config_expr
                    };
                }

                let name = variant.config_enum_variant_name();
                let cfg_attr = variant.cfg_attr();

                Some(quote! {
                    #cfg_attr
                    #ty_name::#name => {
                        #variant_configures
                    }
                })
            })
            .collect::<Vec<_>>();

        let configures = if cfgs.is_empty() {
            quote! {}
        } else {
            quote! {
                match new_selector {
                    #(#cfgs,)*
                }
            }
        };

        let apply_impl = if let Some(refcount_accessor) = instance.properties.refcount_accessor()
            && !instance.properties.always_on()
        {
            quote! {
                let active = #refcount_accessor > 0;
                if active {
                    #request_upstream
                }
                #hal_impl(clocks, old_selector, new_selector);
                if active && let Some(old_selector) = old_selector {
                    #release_upstream
                }
            }
        } else {
            quote! {
                #request_upstream
                #hal_impl(clocks, old_selector, new_selector);
                if let Some(old_selector) = old_selector {
                    #release_upstream
                }
            }
        };

        let hold_source = self
            .applies_at_bus_clock_update
            .then(|| self.impl_hold_source(instance, tree));

        quote! {
            pub fn #apply_fn_name(#(#receiver,)* clocks: &mut ClockTree, new_selector: #ty_name) {
                let old_selector = #config_field.replace(new_selector);

                #refresh_call

                #configures

                #apply_impl
            }

            #hold_source
        }
    }

    /// Generates `hold_root_clock_source` and `release_root_clock_source` for a multiplexer without
    /// instances.
    fn impl_hold_source(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        let name = instance.name_str();
        let ty_name = instance.config_type_name();
        let config_field = instance.properties.indexed_config_accessor();
        let request_upstream = self.impl_request_upstream(instance, tree, quote! { selector });
        let release_upstream = self.impl_release_upstream(instance, tree, quote! { selector });
        let held = match instance.properties.refcount_accessor() {
            Some(refcount) if !instance.properties.always_on() => {
                quote! { if #refcount > 0 { #config_field } else { None } }
            }
            _ => config_field,
        };
        let hold_doc = format!(
            " Requests the source that `{name}` uses, and returns its selection for `release_root_clock_source`."
        );

        quote! {
            #[doc = #hold_doc]
            #[must_use]
            pub(crate) fn hold_root_clock_source(clocks: &mut ClockTree) -> Option<#ty_name> {
                let held = #held;
                if let Some(selector) = held {
                    #request_upstream
                }
                held
            }

            /// Releases the source that `hold_root_clock_source` requested.
            pub(crate) fn release_root_clock_source(clocks: &mut ClockTree, held: Option<#ty_name>) {
                if let Some(selector) = held {
                    #release_upstream
                }
            }
        }
    }

    fn impl_request_upstream(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        config_var: TokenStream,
    ) -> TokenStream {
        if self.variants.len() > 1 {
            let ty_name = instance.config_type_name();
            let request_upstream_branches = self.variants.iter().map(|variant| {
                let cfg_attr = variant.cfg_attr();
                let match_arm = variant.config_enum_variant_name();

                let upstream_node = instance.resolve_node(tree, &variant.outputs);
                let receiver = upstream_node.properties.receiver();
                let func = upstream_node.request_fn_name();
                quote! {
                    #cfg_attr
                    #ty_name::#match_arm => #(#receiver.)*#func(clocks)
                }
            });

            quote! {
                match #config_var {
                    #(#request_upstream_branches,)*
                }
            }
        } else {
            let function = self
                .variants
                .first()
                .map(|variant| {
                    let upstream_node = instance.resolve_node(tree, &variant.outputs);
                    let receiver = upstream_node.properties.receiver();
                    let func = upstream_node.request_fn_name();
                    quote! { #(#receiver.)*#func }
                })
                .into_iter();

            quote! {
                #(#function(clocks);)*
            }
        }
    }

    fn impl_release_upstream(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        config_var: TokenStream,
    ) -> TokenStream {
        if self.variants.len() > 1 {
            let ty_name = instance.config_type_name();
            let release_upstream_branches = self.variants.iter().map(|variant| {
                let cfg_attr = variant.cfg_attr();
                let match_arm = variant.config_enum_variant_name();
                let upstream_node = instance.resolve_node(tree, &variant.outputs);
                let receiver = upstream_node.properties.receiver();
                let func = upstream_node.release_fn_name();
                quote! {
                    #cfg_attr
                    #ty_name::#match_arm => #(#receiver.)*#func(clocks)
                }
            });
            quote! {
                match #config_var {
                    #(#release_upstream_branches,)*
                }
            }
        } else {
            let function = self
                .variants
                .first()
                .map(|variant| {
                    let upstream_node = instance.resolve_node(tree, &variant.outputs);
                    let receiver = upstream_node.properties.receiver();
                    let func = upstream_node.release_fn_name();
                    quote! { #(#receiver.)*#func }
                })
                .into_iter();

            quote! {
                #(#function(clocks);)*
            }
        }
    }
}

/// Returns the range of frequencies a mux over `variants` can output.
pub(super) fn variant_bounds(
    variants: &[MultiplexerVariant],
    instance: &ClockTreeNodeInstance,
    tree: &ProcessedClockData,
) -> Bounds {
    let mut bounds = None;
    for variant in variants {
        let variant = instance.upstream_bounds(tree, &variant.outputs);
        bounds = Some(match bounds {
            Some(bounds) => Bounds::union(bounds, variant),
            None => variant,
        });
    }

    bounds.unwrap_or(Bounds::UNKNOWN)
}

#[derive(Debug, Clone, Deserialize)]
pub struct MultiplexerVariant {
    pub name: String,
    pub outputs: String,
    #[serde(default, deserialize_with = "super::list_from_str")]
    pub configures: Vec<ConfiguresExpression>,
    #[serde(default)]
    pub default: bool,
    /// Optional `#[cfg(...)]` expression. The variant is omitted when the condition is false.
    #[serde(default)]
    pub cfg: Option<String>,
}
impl MultiplexerVariant {
    pub fn cfg_attr(&self) -> TokenStream {
        rustc_cfg_attr(self.cfg.as_deref())
    }

    pub fn config_enum_variant_name(&self) -> Ident {
        format_ident!(
            "{}",
            self.name
                .from_case(Case::Custom {
                    boundaries: &[Boundary::LOWER_UPPER, Boundary::UNDERSCORE],
                    pattern: pattern::capital,
                    delim: "",
                })
                .to_case(Case::Pascal)
        )
    }

    pub fn config_enum_variant(&self) -> TokenStream {
        let docline = format!(" Selects `{}`.", self.outputs);
        let name = self.config_enum_variant_name();
        let cfg_attr = self.cfg_attr();

        let default = if self.default {
            quote! {
                #[default]
            }
        } else {
            quote! {}
        };

        quote! {
            #cfg_attr
            #default
            #[doc = #docline]
            #name,
        }
    }

    pub fn validate_source_data(
        &self,
        instance: &ClockTreeNodeInstance,
        ctx: &ValidationContext<'_>,
    ) -> Result<()> {
        anyhow::ensure!(
            ctx.has_clock(instance, &self.outputs),
            "Clock source {} not found",
            self.outputs
        );

        for (index, config) in self.configures.iter().enumerate() {
            let Some(clock) = ctx.clock(instance, &config.effect().node) else {
                anyhow::bail!("Clock source {} not found", config.effect().node);
            };

            clock
                .validate_configures_expr(config)
                .with_context(|| format!("Incorrect `configures` expression at index {index}"))?;
        }

        Ok(())
    }
}
