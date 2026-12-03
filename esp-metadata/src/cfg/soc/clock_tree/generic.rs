//! Represents a generic clock node.

use std::{
    collections::{HashMap, HashSet},
    fmt,
    str::FromStr,
};

use anyhow::{Context, Result};
use convert_case::{Case, Casing};
use indexmap::IndexMap;
use proc_macro2::{Ident, TokenStream};
use quote::{format_ident, quote};
use serde::{self, Deserialize, de};
use somni_parser::ast;

use crate::{
    cfg::{
        ClockTreeNodeInstance,
        clock_tree::{
            Bounds,
            ClockTreeNodeType,
            ConfiguresExpression,
            EarlyInit,
            Expression,
            RejectExpression,
            RootSource,
            RootSourceArm,
            SourceFrequencySignature,
            ValidationContext,
            ValuesExpression,
            expr_compiler::{ExprCompiler, Operand},
            mux::{MultiplexerVariant, variant_bounds},
        },
        soc::{ApplyTarget, ProcessedClockData},
    },
    number,
};

/// Returns the name of the enum type generated for an enumerated node parameter.
///
/// `group` is the template group the node belongs to, or an empty string for standalone nodes.
fn param_type_name(group: &str, node: &str, param_name: &str) -> Ident {
    let enum_name_prefix = if group.is_empty() {
        node.to_string()
    } else {
        format!("{group}_{node}")
    }
    .from_case(Case::Constant)
    .to_case(Case::Pascal);
    let enum_param_name = param_name.from_case(Case::Snake).to_case(Case::Pascal);
    format_ident!("{enum_name_prefix}{enum_param_name}")
}

/// Configurable parameter kinds.
#[derive(Debug, Clone)]
enum NodeParameter {
    /// A number that will be substituted into the expression. Usually a configurable divider value.
    Value(ValuesExpression),

    /// A configurable source clock, representing a clock multiplexer.
    Source(Vec<MultiplexerVariant>),
}

impl<'de> Deserialize<'de> for NodeParameter {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        struct Visitor;

        impl<'de> de::Visitor<'de> for Visitor {
            type Value = NodeParameter;

            fn expecting(&self, formatter: &mut fmt::Formatter) -> fmt::Result {
                formatter.write_str("divider spec or list of mux inputs")
            }

            fn visit_str<E>(self, value: &str) -> Result<NodeParameter, E>
            where
                E: de::Error,
            {
                ValuesExpression::from_str(value)
                    .map(NodeParameter::Value)
                    .map_err(|err| E::custom(format!("string is not a valid divider spec: {err}")))
            }

            fn visit_seq<S>(self, seq: S) -> std::result::Result<NodeParameter, S::Error>
            where
                S: de::SeqAccess<'de>,
            {
                Vec::deserialize(de::value::SeqAccessDeserializer::new(seq))
                    .map(NodeParameter::Source)
            }
        }

        deserializer.deserialize_any(Visitor)
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Generic {
    /// The unique name of the clock tree item.
    ///
    /// Empty when this node is a group preset; the map key / instantiating clock supplies the
    /// name.
    #[serde(default)]
    pub name: String,

    #[serde(default)]
    always_on: bool,

    /// Counts the consumers of an `always_on` node.
    #[serde(default)]
    refcounted: bool,

    #[serde(default)]
    wake_locking: bool,

    /// Generate `<node>_early_init_<source>` for each source that can start early, as on a
    /// multiplexer. The node must have a source parameter.
    ///
    /// Not supported with `reject` or `wake_locking`.
    #[serde(default)]
    early_init: EarlyInit,

    /// Optional `#[cfg(...)]` expression. The node is omitted when the condition is false.
    #[serde(default)]
    cfg: Option<String>,

    /// The expression that calculates the clock node's output frequency.
    output: Expression,

    /// If set, this expression will be used to validate the clock configuration.
    ///
    /// The expression may refer to clock sources, or any of the clock tree item's properties (e.g.
    /// `divisor`).
    #[serde(default)]
    reject: Option<RejectExpression>,

    /// Variables in the output expression.
    #[serde(default)]
    params: IndexMap<String, NodeParameter>,
}

impl Generic {
    pub(crate) fn set_wake_locking(&mut self, wake_locking: bool) {
        self.wake_locking = wake_locking;
    }

    pub(crate) fn set_always_on(&mut self, always_on: bool) {
        self.always_on = always_on;
    }
}

impl Generic {
    /// Generates one function for each source. A `match` on the source would also call the request
    /// of a source that cannot start early.
    fn early_init_variant_functions(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        variants: &[MultiplexerVariant],
    ) -> Result<TokenStream> {
        let name = instance.name_str();
        let source_param = self.clock_source_parameter();
        let source_field = format_ident!("{source_param}");
        let source_ty = self.param_type_name(instance, source_param);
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
        for variant in variants {
            let upstream = instance.resolve_node(tree, &variant.outputs);
            let (Some(source), Some(frequency)) = (
                upstream.early_request_call(instance)?,
                upstream.early_frequency_expr(tree),
            ) else {
                continue;
            };
            let mut variables = HashMap::new();
            variables.insert(
                source_param,
                Operand::new(frequency, instance.upstream_bounds(tree, &variant.outputs)),
            );
            for (var, param) in self.params.iter() {
                if let NodeParameter::Value(values) = param {
                    let param_fn = format_ident!("{var}");
                    variables.insert(
                        var.as_str(),
                        Operand::new(quote! { config.#param_fn() }, values.bounds()),
                    );
                }
            }
            let output = self.output.to_rust(variables, instance, tree);
            let cache_store = (!instance.skips_frequency_cache(tree)).then(|| {
                quote! { #cache.store(#output, ::core::sync::atomic::Ordering::Release); }
            });
            let variant_name = variant.config_enum_variant_name();
            let fn_name =
                instance.suffix_function(&format!("early_init_{}", variant.name.to_lowercase()));
            let cfg_attr = variant.cfg_attr();
            let early_cfg_attrs = instance.early_cfg_attrs();
            let request = instance.early_request_body(source);
            let doc = format!(
                " Configures `{name}` with `{}` as its source and requests it before `main`. See `ClockTree::unlocked`.",
                variant.outputs
            );
            functions.push(quote! {
                #early_cfg_attrs
                #cfg_attr
                #[doc = #doc]
                #[inline(always)]
                pub(crate) fn #fn_name(#(#receiver,)* clocks: &mut ClockTree, config: #ty_name) {
                    let config = #ty_name { #source_field: #source_ty::#variant_name, ..config };
                    #config_field = Some(config);
                    #cache_store
                    #(#receiver.)* #hal_impl(clocks, config);
                    #request
                }
            });
        }
        anyhow::ensure!(
            !functions.is_empty(),
            "Clock node `{name}`: no source of this `early_init` node can start early"
        );
        Ok(quote! { #(#functions)* })
    }
}

impl ClockTreeNodeType for Generic {
    fn name(&self) -> &str {
        &self.name
    }

    fn output_bounds(&self, instance: &ClockTreeNodeInstance, tree: &ProcessedClockData) -> Bounds {
        let mut variables = IndexMap::new();

        for (name, param) in self.params.iter() {
            let bounds = match param {
                NodeParameter::Value(values) => values.bounds(),
                NodeParameter::Source(variants) => variant_bounds(variants, instance, tree),
            };
            variables.insert(name.as_str(), bounds);
        }

        self.output.bounds_in_tree(&variables, instance, tree)
    }

    fn input_clocks(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> Vec<String> {
        self.upstream_clocks()
            .to_names()
            .into_iter()
            .map(|c| instance.resolve_node(tree, &c).name_str().clone())
            .collect()
    }

    fn always_on(&self) -> bool {
        self.always_on
    }

    fn refcounted(&self) -> bool {
        self.refcounted
    }

    fn wake_locking(&self) -> bool {
        self.wake_locking
    }

    fn early_init(&self) -> EarlyInit {
        self.early_init.clone()
    }

    fn early_init_functions(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> Result<TokenStream> {
        let name = instance.name_str();
        anyhow::ensure!(
            self.reject.is_none(),
            "Clock node `{name}`: `early_init` is not supported with `reject`"
        );
        let ClockSource::Mux(variants) = self.upstream_clocks() else {
            anyhow::bail!("Clock node `{name}`: `early_init` needs a source parameter");
        };
        self.early_init_variant_functions(instance, tree, variants)
    }

    fn rustc_cfg(&self) -> Option<&str> {
        self.cfg.as_deref()
    }

    fn validate_source_data(
        &self,
        instance: &ClockTreeNodeInstance,
        ctx: &ValidationContext<'_>,
    ) -> Result<()> {
        let mut result = None;
        let mut seen = HashSet::new();
        let mut has_source = false;

        self.output.visit_variables(|v| {
            match self.params.get(v) {
                Some(NodeParameter::Value(_)) => return,
                Some(NodeParameter::Source(variants)) => {
                    if has_source {
                        result = Some(Err(anyhow::anyhow!(
                            "Multiple clock sources are not supported"
                        )));
                        return;
                    }
                    has_source = true;
                    if variants.is_empty() && matches!(result, None | Some(Ok(()))) {
                        result = Some(Err(anyhow::anyhow!(
                            "{v} represents a multiplexer with no inputs"
                        )));
                        return;
                    }
                }
                _ => {
                    if !ctx.has_clock(instance, v) && matches!(result, None | Some(Ok(()))) {
                        result = Some(Err(anyhow::anyhow!("{v} is not a valid clock signal name")));
                    }
                }
            }

            if seen.insert(v) {
                if result.is_none() {
                    result = Some(Ok(()));
                } else if matches!(result, Some(Ok(()))) {
                    result = Some(Err(anyhow::anyhow!(
                        "Clock nodes cannot have more than one source clock"
                    )));
                }
            }
        });

        let mut default = None;
        for (name, param) in &self.params {
            let NodeParameter::Source(variants) = param else {
                continue;
            };

            for variant in variants.iter() {
                if variant.default {
                    if default.is_some() {
                        anyhow::bail!(
                            "Node parameter {}/{} has multiple default options",
                            self.name,
                            name
                        );
                    }
                    default = Some(variant.name.as_str());
                }
                variant
                    .validate_source_data(instance, ctx)
                    .with_context(|| {
                        format!(
                            "Node option {}/{}/{} has incorrect data",
                            self.name, name, variant.name
                        )
                    })?;
            }
        }

        result.unwrap_or_else(|| Err(anyhow::anyhow!("Clock node has no source clock")))
    }

    fn is_configurable(&self) -> bool {
        let mut contains_param = false;
        self.output.visit_variables(|var| {
            contains_param |= self.params.contains_key(var);
        });
        contains_param
    }

    fn config_apply_function(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        let num_inputs = self.upstream_clocks().len();

        let ty_name = instance.config_type_name();
        let apply_fn_name = instance.config_apply_function_name();
        let hal_impl = format_ident!("{apply_fn_name}_impl");
        let receiver = instance.properties.receiver();
        let hal_impl = quote! { #(#receiver.)* #hal_impl };
        let refresh_fn = instance.refresh_downstream_function_name();
        let refresh_call = if instance.properties.receiver.is_some() {
            quote! { #refresh_fn(clocks, self); }
        } else {
            quote! { #refresh_fn(clocks); }
        };

        // TODO: support reject exprs - implement `value(node, property)` in expressions

        let func_body = if num_inputs == 1 {
            let hal_target = if instance.update_group.is_some() {
                quote! { group }
            } else {
                quote! { clocks }
            };
            // An always-on node holds its source from the first configuration on.
            let hold_upstream = if instance.properties.always_on() {
                let request_upstream =
                    self.impl_request_upstream(instance, tree, quote! { config });
                quote! {
                    if old_config.is_none() {
                        #request_upstream
                    }
                }
            } else {
                quote! {}
            };
            quote! {
                #hold_upstream
                #hal_impl(#hal_target, old_config, config);
            }
        } else {
            let request_upstream = self.impl_request_upstream(instance, tree, quote! { config });
            let release_upstream =
                self.impl_release_upstream(instance, tree, quote! { old_config });

            // Selecting a mux input may affect other nodes' configurations.
            let configures = if let Some((mux_param, NodeParameter::Source(mux_inputs))) = self
                .params
                .iter()
                .find(|(_, param)| matches!(param, NodeParameter::Source(_)))
                && mux_inputs
                    .iter()
                    .any(|variant| !variant.configures.is_empty())
            {
                let mux_param_field = format_ident!("{mux_param}");
                let param_ty_name = self.param_type_name(instance, mux_param);
                let branches = mux_inputs.iter().filter_map(|variant| {
                    let cfg_attr = variant.cfg_attr();
                    let name = variant.config_enum_variant_name();
                    let variant_configures = variant.configures.iter().map(|cfg_expr| {
                        let affected_node = instance.resolve_node(tree, &cfg_expr.effect().node);
                        affected_node.apply_configuration(cfg_expr, tree)
                    });

                    Some(quote! {
                        #cfg_attr
                        #param_ty_name::#name => {
                            #(#variant_configures)*
                        }
                    })
                });

                quote! {
                    match config.#mux_param_field {
                        #(#branches,)*
                    }
                }
            } else {
                quote! {}
            };

            if let Some(refcount_accessor) = instance.properties.refcount_accessor()
                && !instance.properties.always_on()
            {
                quote! {
                    #configures
                    let active = #refcount_accessor > 0;
                    if active {
                        #request_upstream
                    }
                    #hal_impl(clocks, old_config, config);
                    if active && let Some(old_config) = old_config {
                        #release_upstream
                    }
                }
            } else {
                quote! {
                    #configures
                    #request_upstream
                    #hal_impl(clocks, old_config, config);
                    if let Some(old_config) = old_config {
                        #release_upstream
                    }
                }
            }
        };

        let reject_exprs = self.reject.as_ref().map(|reject| {
            let mut variables = HashMap::new();

            for (var, param) in self.params.iter() {
                let param_fn = format_ident!("{}", var);
                variables.insert(
                    var.as_str(),
                    Operand::new(
                        quote! { config.#param_fn() },
                        self.param_bounds(param, instance, tree),
                    ),
                );
            }

            reject.to_rust(variables, instance, tree)
        });

        let config_field = instance.properties.indexed_config_accessor();
        let (params, clock_binding) = if instance.update_group.is_some() {
            let target = instance.config_apply_target(ApplyTarget::Used);
            (
                quote! { #target },
                quote! { let clocks = &mut *group.clocks; },
            )
        } else {
            (quote! { #(#receiver,)* clocks: &mut ClockTree }, quote! {})
        };

        quote! {
            pub fn #apply_fn_name(#params, config: #ty_name) {
                #reject_exprs
                #clock_binding
                let old_config = #config_field.replace(config);

                #refresh_call

                #func_body
            }
        }
    }

    fn update_group_release(
        &self,
        instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
        _selector: TokenStream,
    ) -> Result<Option<TokenStream>> {
        anyhow::ensure!(
            self.upstream_clocks().len() == 1,
            "Clock node `{}`: a generic node with a source parameter can not be in an update group",
            instance.name_str()
        );
        Ok(None)
    }

    fn validate_configures_expr(
        &self,
        instance: &ClockTreeNodeInstance,
        expr: &ConfiguresExpression,
    ) -> Result<()> {
        anyhow::ensure!(
            self.is_configurable(),
            "Clock node `{}` is not configurable",
            instance.name_str()
        );
        let clock_name = instance.name_str();

        let (param, v) = if let Some(property) = expr.effect().property.as_ref() {
            self.params.get_key_value(property).ok_or_else(|| {
                anyhow::anyhow!("Clock node does not have property `{}`", property)
            })?
        } else {
            anyhow::ensure!(
                self.params.len() == 1,
                "Configuring nodes with multiple parameters requires specifying a property",
            );
            self.params.get_index(0).unwrap()
        };

        if let NodeParameter::Source(variants) = v {
            let ast::RightHandExpression::Variable { variable } = &expr.effect().value else {
                anyhow::bail!("Multiplexer parameters can only be changed to names");
            };

            let name = expr.name(*variable);
            if !variants.iter().any(|v| v.name == name) {
                anyhow::bail!("Multiplexer `{clock_name}/{param}` does not have variant `{name}`");
            }
        }

        Ok(())
    }

    fn apply_configuration(
        &self,
        instance: &ClockTreeNodeInstance,
        expr: &ConfiguresExpression,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        let effect = expr.effect();

        let (param_name, v) = if let Some(property) = effect.property.as_ref() {
            (property, &self.params[property])
        } else {
            if self.params.len() != 1 {
                panic!(
                    "multi-parameter generic nodes must specify a property in configures expression"
                );
            }
            self.params.get_index(0).unwrap()
        };

        let receiver = instance.properties.receiver();

        let cfg_value =
            match v {
                NodeParameter::Value(values) => {
                    let mut variables = HashMap::new();
                    for clock in tree.clock_tree.values() {
                        let clock_name = clock.name_str().as_str();
                        let frequency_fn = clock.frequency_function_name();
                        variables.insert(
                            clock_name,
                            Operand::new(quote! { #frequency_fn() }, clock.output_bounds(tree)),
                        );
                    }

                    let cfg_expr_code = ExprCompiler::new(&variables)
                        .compile_right_hand_expression(&expr.source, &effect.value, instance, tree);

                    if values.as_enum_values().is_some() {
                        let ty_name = self.param_type_name(instance, param_name);
                        quote! {
                            #ty_name::new(#cfg_expr_code)
                        }
                    } else {
                        cfg_expr_code
                    }
                }
                NodeParameter::Source(variants) => {
                    let ast::RightHandExpression::Variable { variable } = &effect.value else {
                        unreachable!()
                    };

                    let enum_name = self.param_type_name(instance, param_name);

                    let configured_name = expr.name(*variable);
                    let variant = variants
                        .iter()
                        .find(|variant| variant.name == configured_name)
                        .unwrap()
                        .config_enum_variant_name();

                    quote! {
                        #enum_name::#variant
                    }
                }
            };

        let node_name = instance.name_str();
        let config_function = instance.config_apply_function_name();
        let state = instance.config_type_name();
        if let Some(property) = effect.property.as_ref() {
            let read_config_function = instance.current_config_function_name();
            let property = format_ident!("{}", property);
            quote! {
                let mut config_value = unwrap!(
                    #(#receiver.)*#read_config_function(clocks),
                    concat!("Attempted to change ", stringify!(#property), " on ", #node_name, " which has not yet been configured."),
                );

                config_value.#property = #cfg_value;

                #(#receiver.)* #config_function(clocks, config_value);
            }
        } else {
            quote! {
                let config_value = #state::new(#cfg_value);
                #(#receiver.)* #config_function(clocks, config_value);
            }
        }
    }

    fn has_configures(&self) -> bool {
        self.params.values().any(|param| {
            if let NodeParameter::Source(variants) = param {
                variants
                    .iter()
                    .any(|variant| !variant.configures.is_empty())
            } else {
                false
            }
        })
    }

    fn root_source(
        &self,
        instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> RootSource {
        let source_param_name = self.clock_source_parameter();
        match self.upstream_clocks() {
            ClockSource::Fixed(input) => RootSource::PassThrough(input.to_string()),
            ClockSource::Mux(inputs) => {
                let ty_name = self.param_type_name(instance, source_param_name);
                let param_name = format_ident!("{source_param_name}");
                let arms = inputs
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
                    subject: quote! { config.#param_name() },
                    arms,
                }
            }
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

        let source_param_name = self.clock_source_parameter();
        match self.upstream_clocks() {
            ClockSource::Fixed(input) => {
                let source_node = instance.resolve_node(tree, input);
                let Some(body) = source_node.try_frequency_expr(tree) else {
                    return SourceFrequencySignature::Skip;
                };
                SourceFrequencySignature::Parameterless(body)
            }
            ClockSource::Mux(inputs) => {
                let ty_name = self.param_type_name(instance, source_param_name);
                let param_name = format_ident!("{source_param_name}");

                let mut variants = Vec::with_capacity(inputs.len());
                let mut variant_frequencies = Vec::with_capacity(inputs.len());
                for variant in inputs {
                    let cfg_attr = variant.cfg_attr();
                    let name = variant.config_enum_variant_name();
                    let source_node = instance.resolve_node(tree, &variant.outputs);
                    let Some(frequency) = source_node.try_frequency_expr(tree) else {
                        return SourceFrequencySignature::Skip;
                    };
                    variants.push(quote! { #cfg_attr #ty_name::#name });
                    variant_frequencies.push(frequency);
                }

                SourceFrequencySignature::Selector {
                    param_type: quote! { #ty_name },
                    param_name: param_name.clone(),
                    body: quote! {
                        match #param_name {
                            #(#variants => #variant_frequencies,)*
                        }
                    },
                }
            }
        }
    }

    fn config_frequency_needs_instance(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> bool {
        self.upstream_source_nodes(instance, tree)
            .into_iter()
            .any(|node| node.properties.receiver.is_some())
    }

    fn skips_frequency_cache(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> bool {
        if self.config_frequency_needs_instance(instance, tree) {
            return false;
        }

        // Pass-through to a single upstream node (e.g. UART::MEM_CLOCK → UART_MEM_CLK).
        if self.params.is_empty() {
            let mut upstream_nodes = Vec::new();
            self.output.visit_variables(|var| {
                if self.params.get(var).is_none() {
                    upstream_nodes.push(var);
                }
            });

            return upstream_nodes.len() == 1 && self.output.source.trim() == upstream_nodes[0];
        }

        // Single-variant source mux with pass-through output (e.g. I2C::FUNCTION_CLOCK → sclk).
        if self.params.len() == 1 {
            let (param_name, param) = self.params.iter().next().unwrap();
            if let NodeParameter::Source(variants) = param {
                return variants.len() == 1 && self.output.source.trim() == param_name;
            }
        }

        false
    }

    fn node_frequency_impl(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        frequency_receiver: &[TokenStream],
    ) -> TokenStream {
        let mut variables = HashMap::new();

        // Source clock
        let source_param_name = self.clock_source_parameter();
        let source_frequency_tokens = match self.upstream_clocks() {
            ClockSource::Fixed(input) => {
                let source_node = instance.resolve_node(tree, &input);
                source_node.frequency_call_with_receiver(frequency_receiver)
            }
            ClockSource::Mux(inputs) if inputs.len() == 1 => {
                let source_node = instance.resolve_node(tree, &inputs[0].outputs);
                source_node.frequency_call_with_receiver(frequency_receiver)
            }
            ClockSource::Mux(inputs) => {
                let ty_name = self.param_type_name(instance, source_param_name);
                let source_param_name = format_ident!("{source_param_name}");

                let (variants, variant_frequencies) = inputs
                    .iter()
                    .map(|variant| {
                        let cfg_attr = variant.cfg_attr();
                        let name = variant.config_enum_variant_name();
                        let source_node = instance.resolve_node(tree, &variant.outputs);

                        (
                            quote! { #cfg_attr #ty_name::#name },
                            source_node.frequency_call_with_receiver(frequency_receiver),
                        )
                    })
                    .unzip::<_, _, Vec<_>, Vec<_>>();

                quote! {
                    match config.#source_param_name {
                        #(#variants => #variant_frequencies,)*
                    }
                }
            }
        };
        let source_bounds = match self.upstream_clocks() {
            ClockSource::Fixed(input) => instance.upstream_bounds(tree, input),
            ClockSource::Mux(inputs) => variant_bounds(inputs, instance, tree),
        };
        variables.insert(
            source_param_name,
            Operand::new(source_frequency_tokens, source_bounds),
        );

        // Numeric parameters
        variables.extend(self.params.iter().flat_map(|(var, p)| {
            if let NodeParameter::Value(values) = p {
                let param_fn = format_ident!("{var}");
                Some((
                    var.as_str(),
                    Operand::new(quote! { config.#param_fn() }, values.bounds()),
                ))
            } else {
                None
            }
        }));

        self.output.to_rust(variables, instance, tree)
    }

    fn config_type(&self, instance: &ClockTreeNodeInstance) -> TokenStream {
        let clock_name = instance.name_str();
        let ty_name = instance.config_type_name();

        let enum_types = self
            .params
            .keys()
            .filter_map(|param_name| self.parameter_config_type_impl(instance, param_name))
            .collect::<Vec<_>>();

        let (field_types, field_names) = self
            .params
            .keys()
            .map(|param| {
                (
                    self.param_type_name(instance, param),
                    format_ident!("{param}"),
                )
            })
            .unzip::<_, _, Vec<_>, Vec<_>>();

        let mut panic_docs = vec![];
        let param_asserts = self
            .params
            .iter()
            .filter_map(|(param_name, parameter)| {
                self.param_validator_assert(instance, param_name, parameter, &mut panic_docs)
            })
            .collect::<Vec<_>>();

        let expr = &self.output.source;
        let docs = format!(
            r" Configures the `{clock_name}` clock node.

 The output is calculated as `OUTPUT = {expr}`."
        );
        let docs = docs.lines();

        let param_accessors = self.params.iter().map(|(param_name, param)| {
            let param_ty = self.param_type_name(instance, param_name);
            let param_name = format_ident!("{param_name}");

            // The `early_init` functions call the accessors, and must not call into `.text`.
            match param {
                NodeParameter::Value(_) => {
                    quote! {
                        #[inline(always)]
                        pub fn #param_name(self) -> u32 {
                            self.#param_name as u32
                        }
                    }
                }
                NodeParameter::Source(_) => {
                    quote! {
                        pub fn #param_name(self) -> #param_ty {
                            self.#param_name
                        }
                    }
                }
            }
        });

        // Transform panics docs into individual doc lines and prepend heading
        let mut constructor_docs = vec![];
        constructor_docs.push(format!(
            "Creates a new configuration for the {} clock node.",
            self.name
        ));
        if !panic_docs.is_empty() {
            constructor_docs.push(String::new());
            constructor_docs.push(String::from("## Panics"));

            for doc in panic_docs.iter() {
                constructor_docs.extend(doc.lines().map(String::from));
            }
        }

        quote! {
            #(#enum_types)*

            #(#[doc = #docs])*
            #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
            #[cfg_attr(feature = "defmt", derive(defmt::Format))]
            pub struct #ty_name {
                #(#field_names: #field_types),*
            }

            impl #ty_name {
                #(#[doc = #constructor_docs])*
                pub const fn new(#(#field_names: #field_types),*) -> Self {
                    #(#param_asserts)*

                    Self {
                        #(#field_names),*
                    }
                }

                #(#param_accessors)*
            }
        }
    }

    fn affected_nodes(&self) -> Vec<&str> {
        self.params
            .iter()
            .filter_map(|(_, v)| {
                if let NodeParameter::Source(v) = v {
                    Some(v) // For each mux param (expect at most 1)
                } else {
                    None
                }
            })
            .flat_map(|v| {
                // List the targets of `configures` expressions
                v.iter()
                    .flat_map(|v| v.configures.iter())
                    .map(|c| c.effect().node.as_str())
            })
            .collect()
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
        let mut branches = quote! {};
        for (param_name, param) in self.params.iter() {
            let path = format!("{path}.{param_name}");

            match param {
                NodeParameter::Value(values) => {
                    if let Some((from, to)) = values.as_range() {
                        let from = number(from);
                        let to = number(to);
                        branches.extend(quote! {
                            (#path) => {
                                (#from, #to)
                            };
                        })
                    } else if let Some(options) = values.as_enum_values() {
                        let options = options.into_iter().map(number);
                        branches.extend(quote! {
                            (#path) => {
                                [#(#options),*]
                            };
                        })
                    }
                }
                NodeParameter::Source(variants) => {
                    let ty = param_type_name(group, config_type_stem, param_name);
                    let options = variants.iter().map(|variant| {
                        let cfg_attr = variant.cfg_attr();
                        let variant = variant.config_enum_variant_name();
                        quote! { #cfg_attr crate::soc::clocks::#ty::#variant }
                    });
                    branches.extend(quote! {
                        (#path) => {
                            [#(#options),*]
                        };
                    })
                }
            }
        }
        branches
    }
}

enum ClockSource<'d> {
    Fixed(&'d str),
    Mux(&'d [MultiplexerVariant]),
}

#[allow(clippy::len_without_is_empty, reason = "Cannot be empty")]
impl ClockSource<'_> {
    fn to_names(&self) -> Vec<String> {
        match self {
            ClockSource::Fixed(name) => vec![name.to_string()],
            ClockSource::Mux(variants) => variants.iter().map(|v| v.outputs.clone()).collect(),
        }
    }

    fn len(&self) -> usize {
        match self {
            ClockSource::Fixed(_) => 1,
            ClockSource::Mux(variants) => variants.len(),
        }
    }
}

impl Generic {
    fn upstream_source_nodes<'a>(
        &'a self,
        instance: &'a ClockTreeNodeInstance,
        tree: &'a ProcessedClockData,
    ) -> Vec<&'a ClockTreeNodeInstance> {
        match self.upstream_clocks() {
            ClockSource::Fixed(input) => vec![instance.resolve_node(tree, &input)],
            ClockSource::Mux(inputs) => inputs
                .iter()
                .map(|variant| instance.resolve_node(tree, &variant.outputs))
                .collect(),
        }
    }

    /// Returns the range of values a parameter can take.
    fn param_bounds(
        &self,
        param: &NodeParameter,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> Bounds {
        match param {
            NodeParameter::Value(values) => values.bounds(),
            NodeParameter::Source(variants) => variant_bounds(variants, instance, tree),
        }
    }

    fn upstream_clocks(&self) -> ClockSource<'_> {
        let input_name = self.clock_source_parameter();

        // Either our source clock is a configurable parameter, or the expression references a node.
        match self.params.get(input_name) {
            Some(NodeParameter::Source(mux_inputs)) => ClockSource::Mux(mux_inputs),
            Some(_) => unreachable!(),
            None => ClockSource::Fixed(input_name),
        }
    }

    fn clock_source_parameter(&self) -> &str {
        let mut upstream = None;
        self.output.visit_variables(|var| {
            if matches!(self.params.get(var), None | Some(NodeParameter::Source(_))) {
                upstream = Some(var);
            }
        });

        // We've validated that there is exactly one clock source.
        upstream.unwrap()
    }

    fn impl_source_operation(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        config_var: TokenStream,
        op: impl Fn(&ClockTreeNodeInstance) -> Ident,
    ) -> TokenStream {
        let single_source = match self.upstream_clocks() {
            ClockSource::Fixed(name) => name,
            ClockSource::Mux(mux_inputs) => {
                let param = self.clock_source_parameter();
                let ty_name = self.param_type_name(instance, param);
                let request_upstream_branches = mux_inputs.iter().map(|variant| {
                    let cfg_attr = variant.cfg_attr();
                    let match_arm = variant.config_enum_variant_name();
                    let upstream_node = instance.resolve_node(tree, &variant.outputs);
                    let upstream_receiver = upstream_node.properties.receiver();
                    let function = op(upstream_node);
                    quote! {
                        #cfg_attr
                        #ty_name::#match_arm => #(#upstream_receiver.)*#function(clocks)
                    }
                });

                let param = format_ident!("{param}");
                return quote! {
                    match #config_var.#param {
                        #(#request_upstream_branches,)*
                    }
                };
            }
        };

        // Single option, generate a function call
        let upstream_node = instance.resolve_node(tree, single_source);
        let function = op(upstream_node);
        let upstream_receiver = upstream_node.properties.receiver();
        quote! {
            #(#upstream_receiver.)*#function(clocks);
        }
    }

    fn impl_request_upstream(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        config_var: TokenStream,
    ) -> TokenStream {
        self.impl_source_operation(instance, tree, config_var, |node| node.request_fn_name())
    }

    fn impl_release_upstream(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        config_var: TokenStream,
    ) -> TokenStream {
        self.impl_source_operation(instance, tree, config_var, |node| node.release_fn_name())
    }

    fn param_type_name(&self, instance: &ClockTreeNodeInstance, param_name: &str) -> Ident {
        // Numeric parameter
        if let NodeParameter::Value(ve) = &self.params[param_name]
            && ve.as_range().is_some()
        {
            // TODO: use smallest type that fits the range
            return format_ident!("u32");
        }

        // Enum parameter
        param_type_name(
            &instance.group_template,
            instance.config_type_stem(),
            param_name,
        )
    }

    fn parameter_config_type_impl(
        &self,
        instance: &ClockTreeNodeInstance,
        param_name: &str,
    ) -> Option<TokenStream> {
        let mut derive_default = quote! {};
        let enum_name = self.param_type_name(instance, param_name);
        match &self.params[param_name] {
            NodeParameter::Value(ve) if ve.as_range().is_some() => {
                // Numeric parameter
                return None;
            }
            NodeParameter::Value(ve) => {
                let raw_value = ve
                    .as_enum_values()
                    .unwrap()
                    .into_iter()
                    .map(number)
                    .collect::<Vec<_>>();

                let variant_ident = raw_value
                    .iter()
                    .map(|divisor| format_ident!("_{divisor}"))
                    .collect::<Vec<_>>();

                let variants =
                    raw_value
                        .iter()
                        .zip(variant_ident.iter())
                        .map(|(divisor, variant)| {
                            let value_doc = format!(" Selects `{param_name} = {divisor}`.");
                            let v = number(divisor);
                            quote! {
                                #[doc = #value_doc]
                                #variant = #v,
                            }
                        });

                let unknown_variant_error =
                    format!("Invalid {} {} value", instance.name_str(), param_name);

                Some(quote! {
                    #[derive(Debug, #derive_default Clone, Copy, PartialEq, Eq, Hash)]
                    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
                    pub enum #enum_name {
                        #(#variants)*
                    }

                    impl #enum_name {
                        /// Creates a new parameter value from a raw number.
                        pub const fn new(raw: u32) -> Self {
                            match raw {
                                #(#raw_value => Self::#variant_ident,)*
                                _ => ::core::panic!(#unknown_variant_error),
                            }
                        }
                    }
                })
            }
            NodeParameter::Source(variants) => {
                if variants.iter().any(|v| v.default) {
                    derive_default = quote! { Default, };
                }
                let variants = variants.iter().map(|v| v.config_enum_variant());

                Some(quote! {
                    #[derive(Debug, #derive_default Clone, Copy, PartialEq, Eq, Hash)]
                    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
                    pub enum #enum_name {
                        #(#variants)*
                    }
                })
            }
        }
    }

    fn param_validator_assert(
        &self,
        instance: &ClockTreeNodeInstance,
        param_name: &str,
        parameter: &NodeParameter,
        panic_docs: &mut Vec<String>,
    ) -> Option<TokenStream> {
        let (min, max) = if let NodeParameter::Value(ve) = parameter
            && let Some(range) = ve.as_range()
        {
            // Only numeric parameters are validated
            range
        } else {
            return None;
        };

        panic_docs.push(format!(
            r#"
Panics if the {param_name} value is outside the
valid range ({min} ..= {max})."#
        ));

        let clock_name = instance.name_str();
        let assert_failed =
            format!("`{clock_name}` {param_name} must be between {min} and {max} (inclusive).");

        // Divisor is always unsigned, avoid generating trivial `>= 0`.
        let param_name = format_ident!("{param_name}");
        let max = number(max);

        // TODO: skip if all values of the type are allowed
        Some(if min == 0 {
            quote! { ::core::assert!(#param_name <= #max, #assert_failed); }
        } else {
            let min = number(min);
            quote! { ::core::assert!(#param_name >= #min && #param_name <= #max, #assert_failed); }
        })
    }
}
