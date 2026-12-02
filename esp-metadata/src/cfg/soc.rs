use std::{
    cell::RefCell,
    collections::{HashMap, HashSet},
    ops::Range,
    str::FromStr,
};

use anyhow::{Context, Result};
use convert_case::{Boundary, Case, Casing, StateConverter, pattern};
use indexmap::{IndexMap, IndexSet};
use proc_macro2::{Ident, TokenStream};
use quote::{format_ident, quote};
use serde::{Deserialize, Serialize};

use crate::{
    PeripheralDef,
    cfg::clock_tree::{
        Bounds,
        ClockNodeFunctions,
        ClockTreeItem,
        ClockTreeNodeType,
        ConfiguresExpression,
        DependencyGraph,
        EarlyInit,
        Function,
        ManagementProperties,
        SourceFrequencySignature,
        ValidationContext,
    },
    number,
    number_hex,
};

pub mod clock_tree;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SocConfig {
    #[serde(default)]
    pub peripherals: Vec<PeripheralDef>,
    #[serde(default)]
    pub clocks: DeviceClocks,
    pub memory_map: MemoryMap,
}

impl super::GenericProperty for SocConfig {
    fn cfgs(&self) -> Option<Vec<String>> {
        let mut cfgs = vec![];

        cfgs.extend(self.clocks.cfgs(self));
        cfgs.extend(self.memory_map.cfgs());

        Some(cfgs)
    }

    fn macros(&self) -> Option<TokenStream> {
        let mut tokens = quote! {};

        tokens.extend(self.clocks.macros(self));
        tokens.extend(self.memory_map.macros());

        Some(tokens)
    }

    fn property_macro_branches(&self) -> TokenStream {
        self.clocks.property_macro_branches()
    }
}

/// Memory region.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MemoryRange {
    pub name: String,
    #[serde(flatten)]
    pub range: Range<u32>,
}

/// Memory regions.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MemoryMap {
    pub ranges: Vec<MemoryRange>,
}

impl MemoryMap {
    fn macros(&self) -> TokenStream {
        let region_branches = self.ranges.iter().map(|region| {
            let name = region.name.to_uppercase();
            let start = number_hex(region.range.start as usize);
            let end = number_hex(region.range.end as usize);
            let size = format!(
                "{}",
                region.range.end as usize - region.range.start as usize
            );

            quote! {
                ( #name ) => {
                    #start .. #end
                };
                ( size as str, #name ) => {
                    #size
                };
            }
        });

        quote! {
            /// Macro to get the address range of the given memory region.
            ///
            /// This macro provides two syntax options for each memory region:
            ///
            /// - `memory_range!("region_name")` returns the address range as a range expression (`start..end`).
            /// - `memory_range!(size as str, "region_name")` returns the size of the region as a string literal.
            #[macro_export]
            #[cfg_attr(docsrs, doc(cfg(feature = "_device-selected")))]
            macro_rules! memory_range {
                #(#region_branches)*
            }
        }
    }

    fn cfgs(&self) -> Vec<String> {
        self.ranges
            .iter()
            .map(|region| format!("has_{}_region", region.name.to_lowercase()))
            .collect()
    }
}

/// Represents the clock sources and clock distribution tree in the SoC.
#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SystemClocks {
    clock_tree: Vec<ClockTreeItem>,

    /// Clock template groups.
    #[serde(default)]
    template_groups: Vec<ClockGroup>,

    /// Sets of nodes whose changes the hardware applies together.
    #[serde(default)]
    update_groups: Vec<UpdateGroup>,
}

/// Clock nodes whose register writes take effect together, when the HAL triggers the update.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct UpdateGroup {
    name: String,
    nodes: Vec<String>,
}

fn update_group_type_name(group: &str) -> Ident {
    format_ident!("{}", group.from_case(Case::Constant).to_case(Case::Pascal))
}

fn update_group_open_fn_name(group: &str) -> Ident {
    format_ident!("{}", group.from_case(Case::Constant).to_case(Case::Snake))
}

fn update_group_exit_fn_name(group: &str) -> Ident {
    format_ident!(
        "{}_exit_impl",
        group.from_case(Case::Constant).to_case(Case::Snake)
    )
}

// One group is one contiguous span of the configuration order, and one opener runs it.
fn group_config_steps(steps: Vec<(Option<String>, TokenStream)>) -> Result<Vec<TokenStream>> {
    let mut last = HashMap::new();
    for (idx, (group, _)) in steps.iter().enumerate() {
        if let Some(group) = group {
            last.insert(group.clone(), idx);
        }
    }

    let mut grouped = vec![];
    let mut steps = steps.into_iter().enumerate();
    while let Some((idx, (group, step))) = steps.next() {
        let Some(group) = group else {
            grouped.push(step);
            continue;
        };
        let mut span = vec![step];
        for (_, (other, step)) in steps.by_ref().take(last[&group] - idx) {
            match other {
                Some(other) if other == group => span.push(step),
                Some(other) => anyhow::bail!(
                    "The update groups `{group}` and `{other}` overlap in the configuration order"
                ),
                // A step outside the group calls `configure_*` with `clocks`.
                None => span.push(quote! {
                    {
                        let clocks = &mut *group.clocks;
                        #step
                    }
                }),
            }
        }
        let open_fn = update_group_open_fn_name(&group);
        grouped.push(quote! {
            clocks.#open_fn(|group| {
                #(#span)*
            });
        });
    }

    Ok(grouped)
}

#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct ClockGroup {
    group: String,
    /// Reusable node definitions for this group. Map keys are preset names (TOML 1.1).
    #[serde(default)]
    presets: IndexMap<String, ClockTreeItem>,
    clocks: Vec<GroupClock>,
}

/// A clock in a template group: a full node, or an instantiation of a group preset.
#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
enum GroupClock {
    Inline(ClockTreeItem),
    Preset(PresetClockRef),
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct PresetClockRef {
    name: String,
    preset: String,
    #[serde(default)]
    wake_locking: Option<bool>,
    #[serde(default)]
    always_on: Option<bool>,
}

struct ResolvedGroupClock {
    item: ClockTreeItem,
    /// Name used to generate `*Config` types (`CLK` → `ParlIoClkConfig`).
    config_type_stem: String,
}

impl ClockGroup {
    fn resolved_clocks(&self) -> Result<Vec<ResolvedGroupClock>> {
        self.clocks
            .iter()
            .map(|clock| match clock {
                GroupClock::Inline(item) => Ok(ResolvedGroupClock {
                    config_type_stem: item.name().to_string(),
                    item: item.clone(),
                }),
                GroupClock::Preset(inst) => {
                    let mut item = self.presets.get(&inst.preset).cloned().ok_or_else(|| {
                        anyhow::anyhow!(
                            "Clock group `{}` has no preset `{}`",
                            self.group,
                            inst.preset
                        )
                    })?;
                    item.set_name(inst.name.clone());
                    if let Some(wake_locking) = inst.wake_locking {
                        item.set_wake_locking(wake_locking);
                    }
                    if let Some(always_on) = inst.always_on {
                        item.set_always_on(always_on);
                    }
                    Ok(ResolvedGroupClock {
                        item,
                        config_type_stem: inst.preset.clone(),
                    })
                }
            })
            .collect()
    }
}

pub(crate) struct ProcessedClockData {
    /// All instantiated clock tree nodes.
    clock_tree: IndexMap<String, ClockTreeNodeInstance>,

    /// Clock template groups and the instances of those groups.
    ///
    /// For each group, we generate an enum that lists the instances.
    group_instances: IndexMap<String, IndexSet<String>>,

    /// System clock graph.
    dependency_graph: DependencyGraph,
}

pub(crate) struct ClockTreeNodeInstance {
    node: Box<dyn ClockTreeNodeType>,

    include_in_global_config: bool,

    /// Name of the instantiated clock tree node.
    ///
    /// Must be in CONSTANT_CASE, e.g. UART0_FUNCTION_CLOCK.
    name: String,

    /// Name of the group (e.g. peripheral) this tree node belongs to.
    ///
    /// Must be in CONSTANT_CASE, e.g. UART0.
    group_instance: String,

    /// Name of the template group used to instantiate this clock tree node.
    ///
    /// Must be in CONSTANT_CASE, e.g. UART.
    group_template: String,

    /// Stem for the generated config type. For a preset instantiation this is the preset name
    /// (e.g. `CLK` → `ParlIoClkConfig`), otherwise the template node name.
    config_type_stem: String,

    /// The update group this node belongs to, in CONSTANT_CASE.
    update_group: Option<String>,

    properties: ManagementProperties,
}

enum ApplyTarget {
    Used,
    Unused,
}

impl ClockTreeNodeInstance {
    fn update_group_type(&self) -> Option<Ident> {
        self.update_group.as_deref().map(update_group_type_name)
    }

    fn update_group_release_field(&self) -> Ident {
        format_ident!("{}_release", self.properties.name)
    }

    fn config_apply_target(&self, names: ApplyTarget) -> TokenStream {
        let (group_name, clocks_name) = match names {
            ApplyTarget::Used => (format_ident!("group"), format_ident!("clocks")),
            ApplyTarget::Unused => (format_ident!("_group"), format_ident!("_clocks")),
        };
        match self.update_group_type() {
            Some(ty) => quote! { #group_name: &mut #ty<'_> },
            None => quote! { #clocks_name: &mut ClockTree },
        }
    }

    /// Returns which clock nodes' configurations are affected when this node is configured.
    // TODO: pass instance to apply template naming scheme to returned clocks
    // (e.g. FUNCTION_CLOCK -> UART0_FUNCTION_CLOCK)
    fn affected_nodes(&self) -> Vec<&str> {
        self.node.affected_nodes()
    }

    fn validate_source_data(&self, ctx: &ValidationContext<'_>) -> Result<()> {
        self.node.validate_source_data(self, ctx)
    }

    fn is_configurable(&self) -> bool {
        self.node.is_configurable()
    }

    fn config_type(&self) -> TokenStream {
        self.node.config_type(self)
    }

    fn config_documentation(&self) -> Option<String> {
        self.node.config_documentation(self)
    }

    fn node_frequency_impl(
        &self,
        tree: &ProcessedClockData,
        frequency_receiver: &[TokenStream],
    ) -> TokenStream {
        self.node
            .node_frequency_impl(self, tree, frequency_receiver)
    }

    fn config_frequency_needs_instance(&self, tree: &ProcessedClockData) -> bool {
        self.node.config_frequency_needs_instance(self, tree)
    }

    fn skips_frequency_cache(&self, tree: &ProcessedClockData) -> bool {
        self.node.skips_frequency_cache(self, tree)
    }

    fn emits_config_type(&self, tree: &ProcessedClockData) -> bool {
        self.is_configurable()
            || matches!(
                self.node_source_frequency_signature(tree),
                SourceFrequencySignature::Selector { .. }
            )
    }

    fn frequency_call_with_receiver(&self, frequency_receiver: &[TokenStream]) -> TokenStream {
        let frequency_fn = self.frequency_function_name();
        let receiver = if self.properties.receiver.is_some() && !frequency_receiver.is_empty() {
            frequency_receiver
        } else {
            self.properties.receiver()
        };
        quote! { #(#receiver.)*#frequency_fn() }
    }

    fn node_source_frequency_signature(
        &self,
        tree: &ProcessedClockData,
    ) -> SourceFrequencySignature {
        self.node.node_source_frequency_impl(self, tree)
    }

    fn frequency_call(&self) -> TokenStream {
        let frequency_fn = self.frequency_function_name();
        let receiver = self.properties.receiver();
        quote! { #(#receiver.)*#frequency_fn() }
    }

    /// Returns a frequency query expression when the node does not require an instance
    /// receiver. Per-instance cached frequencies cannot be queried without `self`.
    fn try_frequency_call(&self) -> Option<TokenStream> {
        if self.properties.receiver.is_some() {
            None
        } else {
            Some(self.frequency_call())
        }
    }

    /// Frequency of this node when it can be evaluated without an instance receiver.
    ///
    /// Non-configurable per-instance nodes still have a closed-form formula (for example a
    /// fixed divider from a system clock), so their frequency can be inlined even though
    /// `try_frequency_call` rejects the method form that takes `self`.
    fn try_frequency_expr(&self, tree: &ProcessedClockData) -> Option<TokenStream> {
        if let Some(freq) = self.try_frequency_call() {
            return Some(freq);
        }
        if !self.is_configurable() {
            return Some(self.node_frequency_impl(tree, &[]));
        }
        None
    }

    fn always_on(&self) -> bool {
        self.node.always_on()
    }

    fn wake_locking(&self) -> bool {
        self.node.wake_locking()
    }

    fn early_init(&self) -> bool {
        self.node.early_init().is_set()
    }

    /// Returns the node's `cfg` attribute and its `early_init` attribute, for each early function.
    fn early_cfg_attrs(&self) -> TokenStream {
        let node_cfg = self.rustc_cfg_attr();
        let early_cfg = self.node.early_init().cfg_attr();
        quote! { #node_cfg #early_cfg }
    }

    fn early_request_fn_name(&self) -> Ident {
        format_ident!("{}_early", self.request_fn_name())
    }

    /// The HAL function that the `early_init` functions call instead of `configure_<node>_impl`.
    fn early_configure_impl_name(&self) -> Ident {
        format_ident!("{}_early_impl", self.config_apply_function_name())
    }

    /// The HAL function that the `early_init` functions call instead of `enable_<node>_impl`.
    fn early_enable_impl_name(&self) -> Ident {
        format_ident!("{}_early_impl", self.enable_fn_name())
    }

    /// Returns whether a request of the node calls the HAL's enable function.
    fn requests_enable(&self) -> bool {
        self.properties.refcount_accessor().is_some() || self.properties.has_enable()
    }

    /// Generates stubs of the HAL functions that the `early_init` functions call.
    fn early_hal_functions(&self) -> Vec<TokenStream> {
        let receiver = self.properties.receiver();
        let mut functions = vec![];
        if self.is_configurable() {
            let ty_name = self.config_type_name();
            let configure = self.early_configure_impl_name();
            functions.push(quote! {
                fn #configure(#(#receiver,)* _clocks: &mut ClockTree, _config: #ty_name) {
                    todo!()
                }
            });
        }
        if self.requests_enable() {
            let enable = self.early_enable_impl_name();
            functions.push(quote! {
                fn #enable(#(#receiver,)* _clocks: &mut ClockTree) {
                    todo!()
                }
            });
        }
        functions
    }

    /// Returns the statement with which the `early_init` node `user` starts this node as its
    /// source. Returns `None` if the node cannot start early. An always-on source without an enable
    /// needs no statement.
    fn early_request_call(&self, user: &ClockTreeNodeInstance) -> Result<Option<TokenStream>> {
        if self.early_init() && self.node.has_early_request() {
            let (early_init, user_early_init) = (self.node.early_init(), user.node.early_init());
            anyhow::ensure!(
                early_init.covers(&user_early_init),
                "Clock node `{}` has `early_init = {user_early_init}`, so its source `{}` must have the same `early_init`, not `{early_init}`",
                user.name_str(),
                self.name_str()
            );
            let request_fn_name = self.early_request_fn_name();
            Ok(Some(quote! { #request_fn_name(clocks); }))
        } else if self.properties.always_on()
            && !self.properties.has_enable()
            && self.properties.refcount_accessor().is_none()
        {
            Ok(Some(quote! {}))
        } else {
            Ok(None)
        }
    }

    /// Returns an expression for the node's frequency that calls no function, if there is one.
    fn early_frequency_expr(&self, tree: &ProcessedClockData) -> Option<TokenStream> {
        if self.properties.receiver.is_some() {
            return None;
        }
        if self.is_configurable() {
            let cache_name = self.freq_cache_static_name();
            return (self.early_init() && !self.skips_frequency_cache(tree))
                .then(|| quote! { #cache_name.load(::core::sync::atomic::Ordering::Acquire) });
        }
        let frequency = self.node_frequency_impl(tree, &[]);
        let constant = frequency
            .to_string()
            .replace('_', "")
            .parse::<u64>()
            .is_ok();
        constant.then_some(frequency)
    }

    /// Returns the body of an early request. It counts the user, and on the first one starts the
    /// `sources` and enables the node.
    fn early_request_body(&self, sources: TokenStream) -> TokenStream {
        let enable_early_impl = self.early_enable_impl_name();
        let receiver = self.properties.receiver();
        let refcount_accessor = self.properties.refcount_accessor();
        let enable = if self.requests_enable() {
            quote! { #(#receiver.)* #enable_early_impl(clocks); }
        } else {
            quote! {}
        };
        match refcount_accessor {
            Some(refcount) => quote! {
                let first = #refcount == 0;
                #refcount = #refcount.saturating_add(1);
                if first {
                    #sources
                    #enable
                }
            },
            None => quote! {
                #sources
                #enable
            },
        }
    }

    /// Returns `request_<node>_early`, which requests the node as `request_<node>` does, for
    /// another `early_init` node.
    fn early_request_function(&self, sources: TokenStream) -> TokenStream {
        let request_fn_name = self.early_request_fn_name();
        let receiver = self.properties.receiver();
        let body = self.early_request_body(sources);
        let doc = format!(
            " Requests `{}` before `main`, as `{}` does. See `ClockTree::unlocked`.",
            self.name_str(),
            self.request_fn_name()
        );
        let cfg_attrs = self.early_cfg_attrs();
        quote! {
            #cfg_attrs
            #[doc = #doc]
            #[inline(always)]
            pub(crate) fn #request_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                #body
            }
        }
    }

    fn input_clocks(&self, tree: &ProcessedClockData) -> Vec<String> {
        self.node.input_clocks(self, tree)
    }

    /// Returns the name of the clock configuration type. The corresponding field in the
    /// `ClockConfig` struct will have this type.
    fn config_type_name(&self) -> Ident {
        clock_tree::config_type_name(&self.group_template, &self.config_type_stem)
    }

    pub(crate) fn config_type_stem(&self) -> &str {
        &self.config_type_stem
    }

    fn apply_configuration(
        &self,
        expr: &ConfiguresExpression,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        self.node.apply_configuration(self, expr, tree)
    }

    fn name(&self) -> StateConverter<'_, String> {
        self.name_str().from_case(Case::Constant)
    }

    fn name_str<'a>(&'a self) -> &'a String {
        &self.name
    }

    fn prefix_function(&self, prefix: &str) -> Ident {
        if self.properties.receiver.is_some() {
            format_ident!(
                "{prefix}_{}",
                self.node
                    .name()
                    .from_case(Case::Constant)
                    .to_case(Case::Snake)
            )
        } else {
            let name = self.name().to_case(Case::Snake);
            format_ident!("{prefix}_{name}")
        }
    }

    fn suffix_function(&self, suffix: &str) -> Ident {
        if self.properties.receiver.is_some() {
            format_ident!(
                "{}_{suffix}",
                self.node
                    .name()
                    .from_case(Case::Constant)
                    .to_case(Case::Snake)
            )
        } else {
            let name = self.name().to_case(Case::Snake);
            format_ident!("{name}_{suffix}")
        }
    }

    fn enable_fn_name(&self) -> Ident {
        self.prefix_function("enable")
    }

    fn request_fn_name(&self) -> Ident {
        self.prefix_function("request")
    }

    fn release_fn_name(&self) -> Ident {
        self.prefix_function("release")
    }

    fn frequency_function_name(&self) -> Ident {
        self.suffix_function("frequency")
    }

    fn rustc_cfg_attr(&self) -> TokenStream {
        clock_tree::rustc_cfg_attr(self.node.rustc_cfg())
    }

    fn config_frequency_function_name(&self) -> Ident {
        self.suffix_function("config_frequency")
    }

    fn source_frequency_function_name(&self) -> Ident {
        self.suffix_function("source_frequency")
    }

    fn root_source_function_name(&self) -> Ident {
        self.suffix_function("root_source")
    }

    /// Returns the name this node has as a variant of the `ClockSource` enum.
    fn clock_source_variant_name(&self) -> Ident {
        format_ident!("{}", self.name().to_case(Case::Pascal))
    }

    fn config_apply_function_name(&self) -> Ident {
        self.prefix_function("configure")
    }

    fn node_ident_base(&self) -> String {
        if self.group_template.is_empty() {
            self.name.clone()
        } else {
            format!("{}_{}", self.group_template, self.node.name())
        }
    }

    pub(super) fn freq_cache_static_name(&self) -> Ident {
        format_ident!("{}_FREQ_CACHE", self.node_ident_base())
    }

    fn adjusted_frequency_static_name(&self) -> Ident {
        format_ident!("{}_FREQUENCY", self.node_ident_base())
    }

    /// Returns true if the node needs a function that refreshes its downstream frequency caches.
    fn has_refresh_downstream_function(&self) -> bool {
        self.is_configurable() || self.node.adjustable_range().is_some()
    }

    pub(super) fn refresh_downstream_function_name(&self) -> Ident {
        format_ident!(
            "refresh_{}_downstream",
            self.node_ident_base().to_lowercase()
        )
    }

    fn current_config_function_name(&self) -> Ident {
        self.suffix_function("config")
    }

    fn config_current_function(&self, _tree: &ProcessedClockData) -> TokenStream {
        if self.is_configurable() {
            let ty_name = self.config_type_name();
            let config_field = self.properties.indexed_config_accessor();
            let fn_name = self.current_config_function_name();
            let receiver = self.properties.receiver();
            quote! {
                pub fn #fn_name(#(#receiver,)* clocks: &mut ClockTree) -> Option<#ty_name> {
                    #config_field
                }
            }
        } else {
            quote! {}
        }
    }

    fn node_functions(&self, tree: &ProcessedClockData) -> ClockNodeFunctions {
        let ty_name = if self.is_configurable() {
            Some(self.config_type_name())
        } else {
            None
        };

        let request_fn_name = self.request_fn_name();
        let release_fn_name = self.release_fn_name();
        let enable_fn_name = self.enable_fn_name();
        let enable_fn_impl_name = format_ident!("{}_impl", enable_fn_name);
        let always_on = self.properties.always_on();

        let request_direct_dependencies = self.node.request_direct_dependencies(self, tree);
        let release_direct_dependencies = self.node.release_direct_dependencies(self, tree);

        // Only configurable clock nodes have an apply fn
        let apply_fn = ty_name
            .as_ref()
            .map(|_| self.node.config_apply_function(self, tree));
        let current_config_fn = self.config_current_function(tree);
        let apply_fn_impl = ty_name
            .as_ref()
            .map(|_| self.config_apply_impl_function())
            .unwrap_or_default();
        let needs_instance = self.config_frequency_needs_instance(tree);
        let config_frequency_receiver = if needs_instance {
            vec![quote! { self }]
        } else {
            vec![]
        };
        let frequency_function_impl =
            self.node_frequency_impl(tree, config_frequency_receiver.as_slice());
        let frequency_function_name = self.frequency_function_name();
        let config_frequency_function_name = self.config_frequency_function_name();
        let source_frequency_function_name = self.source_frequency_function_name();
        let receiver = self.properties.receiver();
        let source_frequency_impl = match self.node_source_frequency_signature(tree) {
            SourceFrequencySignature::Skip => quote! {},
            SourceFrequencySignature::Parameterless(body) => {
                quote! {
                    pub fn #source_frequency_function_name() -> u32 {
                        #body
                    }
                }
            }
            SourceFrequencySignature::SameAsConfig => {
                let path = if receiver.is_empty() {
                    quote! {}
                } else {
                    quote! { Self:: }
                };
                quote! {
                    pub fn #source_frequency_function_name(source: #ty_name) -> u32 {
                        #path #config_frequency_function_name(source)
                    }
                }
            }
            SourceFrequencySignature::Selector {
                param_type,
                param_name,
                body,
            } => {
                quote! {
                    pub fn #source_frequency_function_name(#param_name: #param_type) -> u32 {
                        #body
                    }
                }
            }
        };

        let log_msg = |msg: &str| {
            if receiver.is_empty() {
                let msg = format!("{msg} {}", self.name_str());
                quote! { #msg }
            } else {
                let msg = format!("{msg} {{:?}}::{}", self.node.name());
                quote! { #msg, #(#receiver)* }
            }
        };

        let enable_trace = log_msg("Enabling");
        let disable_trace = log_msg("Disabling");

        let request_trace = log_msg("Requesting");
        let release_trace = log_msg("Releasing");

        let (acquire_wake_lock, release_wake_lock) = if self.properties.wake_locking() {
            (
                quote! { crate::rtc_cntl::WakeLock::acquire(); },
                quote! { crate::rtc_cntl::WakeLock::release(); },
            )
        } else {
            (quote! {}, quote! {})
        };

        let refcount_accessor = self.properties.refcount_accessor();
        ClockNodeFunctions {
            impl_type: if self.properties.receiver.is_some() {
                Some(format_ident!(
                    "{}Instance",
                    self.group_template
                        .from_case(Case::Constant)
                        .to_case(Case::Pascal)
                ))
            } else {
                None
            },
            cfg: self.node.rustc_cfg().map(str::to_string),
            request: Function {
                _name: request_fn_name.to_string(),
                implementation: if always_on && let Some(refcount_accessor) = &refcount_accessor {
                    // The node holds its sources permanently, so only the consumer count changes.
                    quote! {
                        pub fn #request_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#request_trace);
                            if increment_reference_count(&mut #refcount_accessor) {
                                #(#receiver.)* #enable_fn_impl_name(clocks, true);
                            }
                        }
                    }
                } else if always_on {
                    quote! {
                        fn #request_fn_name(#(#receiver,)* _clocks: &mut ClockTree) { }
                    }
                } else if let Some(refcount_accessor) = &refcount_accessor {
                    quote! {
                        pub fn #request_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#request_trace);
                            if increment_reference_count(&mut #refcount_accessor) {
                                trace!(#enable_trace);
                                #acquire_wake_lock
                                #request_direct_dependencies
                                #(#receiver.)* #enable_fn_impl_name(clocks, true);
                            }
                        }
                    }
                } else if self.properties.has_enable() {
                    quote! {
                        pub fn #request_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#enable_trace);
                            #request_direct_dependencies
                            #(#receiver.)* #enable_fn_impl_name(clocks, true);
                        }
                    }
                } else {
                    quote! {
                        pub fn #request_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#request_trace);
                            #request_direct_dependencies
                        }
                    }
                },
            },
            release: Function {
                _name: release_fn_name.to_string(),
                implementation: if always_on && let Some(refcount_accessor) = &refcount_accessor {
                    quote! {
                        pub fn #release_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#release_trace);
                            if decrement_reference_count(&mut #refcount_accessor) {
                                #(#receiver.)* #enable_fn_impl_name(clocks, false);
                            }
                        }
                    }
                } else if always_on {
                    quote! {
                        fn #release_fn_name(#(#receiver,)* _clocks: &mut ClockTree) { }
                    }
                } else if let Some(refcount_accessor) = &refcount_accessor {
                    quote! {
                        pub fn #release_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#release_trace);
                            if decrement_reference_count(&mut #refcount_accessor) {
                                trace!(#disable_trace);
                                #release_wake_lock
                                #(#receiver.)* #enable_fn_impl_name(clocks, false);
                                #release_direct_dependencies
                            }
                        }
                    }
                } else if self.properties.has_enable() {
                    quote! {
                        pub fn #release_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#disable_trace);
                            #(#receiver.)* #enable_fn_impl_name(clocks, false);
                            #release_direct_dependencies
                        }
                    }
                } else {
                    quote! {
                        pub fn #release_fn_name(#(#receiver,)* clocks: &mut ClockTree) {
                            trace!(#release_trace);
                            #release_direct_dependencies
                        }
                    }
                },
            },

            apply_config: Function {
                _name: self.config_apply_function_name().to_string(),
                implementation: quote! { #apply_fn },
            },

            current_config: Function {
                _name: self.current_config_function_name().to_string(),
                implementation: quote! { #current_config_fn },
            },

            source_frequency: Function {
                _name: source_frequency_function_name.to_string(),
                implementation: source_frequency_impl,
            },

            early_init: quote! {},

            frequency: Function {
                _name: frequency_function_name.to_string(),
                implementation: if self.is_configurable() && self.skips_frequency_cache(tree) {
                    let live_frequency_impl =
                        self.node_frequency_impl(tree, config_frequency_receiver.as_slice());
                    let config_fn_self = needs_instance.then_some(quote! { self }).into_iter();

                    quote! {
                        #[allow(unused_variables)]
                        pub fn #config_frequency_function_name(
                            #(#config_fn_self,)*
                            config: #ty_name,
                        ) -> u32 {
                            #frequency_function_impl
                        }

                        pub fn #frequency_function_name(#(#receiver)*) -> u32 {
                            #live_frequency_impl
                        }
                    }
                } else if self.is_configurable() {
                    let cache_name = self.freq_cache_static_name();
                    let cache_load = if self.properties.receiver.is_some() {
                        quote! { #cache_name[self as usize].load(::core::sync::atomic::Ordering::Acquire) }
                    } else {
                        quote! { #cache_name.load(::core::sync::atomic::Ordering::Acquire) }
                    };
                    let config_fn_self = needs_instance.then_some(quote! { self }).into_iter();

                    quote! {
                        pub fn #config_frequency_function_name(
                            #(#config_fn_self,)*
                            config: #ty_name,
                        ) -> u32 {
                            #frequency_function_impl
                        }

                        #[inline(always)]
                        pub fn #frequency_function_name(#(#receiver)*) -> u32 {
                            #cache_load
                        }
                    }
                } else if let Some((min, max)) = self.node.adjustable_range() {
                    let static_name = self.adjusted_frequency_static_name();
                    let nominal_function_name = self.suffix_function("nominal_frequency");
                    let set_function_name = self.prefix_function("set");
                    let set_function_name = format_ident!("{set_function_name}_frequency");
                    let refresh_fn = self.refresh_downstream_function_name();
                    let out_of_range_msg = format!(
                        "Ignoring out-of-range {} frequency: {{}} Hz",
                        self.name_str()
                    );
                    let update_msg = format!(
                        "Updating {} frequency to {{}} Hz (nominal {{}} Hz)",
                        self.name_str()
                    );
                    let min = number(min);
                    let max = number(max);

                    quote! {
                        static #static_name: ::core::sync::atomic::AtomicU32 =
                            ::core::sync::atomic::AtomicU32::new(#nominal_function_name());

                        pub const fn #nominal_function_name() -> u32 {
                            #frequency_function_impl
                        }

                        #[inline(always)]
                        pub fn #frequency_function_name() -> u32 {
                            #static_name.load(::core::sync::atomic::Ordering::Acquire)
                        }

                        pub fn #set_function_name(clocks: &mut ClockTree, frequency: u32) {
                            if !(#min..=#max).contains(&frequency) {
                                warn!(#out_of_range_msg, frequency);
                                return;
                            }
                            debug!(#update_msg, frequency, #nominal_function_name());
                            #static_name.store(frequency, ::core::sync::atomic::Ordering::Release);
                            #refresh_fn(clocks);
                        }
                    }
                } else {
                    quote! {
                        #[inline(always)]
                        pub fn #frequency_function_name(#(#receiver)*) -> u32 {
                            #frequency_function_impl
                        }
                    }
                },
            },

            hal_functions: vec![
                if (!always_on || refcount_accessor.is_some())
                    && (refcount_accessor.is_some() || self.properties.has_enable())
                {
                    quote! {
                        fn #enable_fn_impl_name(#(#receiver,)* _clocks: &mut ClockTree, _en: bool) {
                            todo!()
                        }
                    }
                } else {
                    quote! {}
                },
                apply_fn_impl,
            ],
        }
    }

    /// Generates a stub implementation that the HAL needs to provide.
    fn config_apply_impl_function(&self) -> TokenStream {
        let ty_name = self.config_type_name();
        let apply_fn_name = self.config_apply_function_name();
        let hal_impl = format_ident!("{}_impl", apply_fn_name);
        let receiver = self.properties.receiver();
        let target = self.config_apply_target(ApplyTarget::Unused);

        quote! {
            fn #hal_impl(#(#receiver,)* #target, _old_config: Option<#ty_name>, _new_config: #ty_name) {
                todo!()
            }
        }
    }

    fn resolve_node<'tree>(
        &self,
        tree: &'tree ProcessedClockData,
        clock: &str,
    ) -> &'tree ClockTreeNodeInstance {
        self.try_resolve_node(tree, clock)
            .unwrap_or_else(|| panic!("Clock node {clock} not found"))
    }

    fn try_resolve_node<'tree>(
        &self,
        tree: &'tree ProcessedClockData,
        clock: &str,
    ) -> Option<&'tree ClockTreeNodeInstance> {
        let local_node = format!("{}_{}", self.group_instance, clock);
        tree.try_get_node(&local_node)
            .or_else(|| tree.try_get_node(clock))
    }

    /// Returns the range of frequencies this node can output.
    pub(super) fn output_bounds(&self, tree: &ProcessedClockData) -> Bounds {
        self.node.output_bounds(self, tree).as_frequency()
    }

    /// Returns the range of values `clock` can take, where `clock` names an upstream clock node.
    ///
    /// Unknown names resolve to [`Bounds::UNKNOWN`]; the caller may be looking at an expression
    /// variable that isn't a clock node at all.
    pub(super) fn upstream_bounds(&self, tree: &ProcessedClockData, clock: &str) -> Bounds {
        self.try_resolve_node(tree, clock)
            .map_or(Bounds::UNKNOWN, |node| node.output_bounds(tree))
    }

    fn validate_configures_expr(&self, expr: &ConfiguresExpression) -> Result<()> {
        self.node.validate_configures_expr(self, expr)
    }
}

impl ProcessedClockData {
    /// Returns a node by its name (e.g. `XTAL_CLK`), or None if not found.
    fn try_get_node(&self, name: &str) -> Option<&ClockTreeNodeInstance> {
        self.clock_tree.get(name)
    }
}

impl SystemClocks {
    fn generate_macro(&self, tree: &ProcessedClockData) -> Result<TokenStream> {
        let mut clock_tree_node_defs = vec![];
        let mut clock_tree_node_impls = IndexMap::<_, Vec<_>>::new();
        let mut provided_function_doclines = IndexMap::<_, Vec<_>>::new();
        let mut clock_tree_node_state_getter_doclines = vec![];
        let mut clock_tree_state_funcs = vec![];
        let mut clock_tree_state_func_return_types = vec![];
        let mut clock_tree_state_field_names = vec![];
        let mut clock_tree_state_accessors = vec![];
        let mut clock_tree_state_field_types = vec![];
        let mut clock_tree_state_field_initializers = vec![];
        let mut clock_tree_refcount_field_decls = vec![];
        let mut clock_tree_refcount_field_inits = vec![];
        let mut configurable_fields = vec![];
        let mut system_config_steps = HashMap::new();

        let mut first_instances = HashSet::new();
        let mut emitted_config_types = HashSet::new();
        let mut instance_enums = Vec::new();

        for (group_template, instances) in tree.group_instances.iter() {
            let enum_name = format_ident!(
                "{}Instance",
                group_template
                    .from_case(Case::Constant)
                    .to_case(Case::Pascal)
            );
            let variants = instances
                .iter()
                .map(|v| format_ident!("{}", v.from_case(Case::Constant).to_case(Case::Pascal)));
            let idxs = (0..).map(number);
            instance_enums.push(quote! {
                #[derive(Clone, Copy, PartialEq, Eq, Debug)]
                #[cfg_attr(feature = "defmt", derive(defmt::Format))]
                pub enum #enum_name {
                    #(#variants = #idxs,)*
                }
            });
        }

        for clock_item in tree.clock_tree.values() {
            // Generate code for all clock tree nodes
            let is_first_instance = first_instances.insert(format!(
                "{}_{}",
                clock_item.group_template,
                clock_item.node.name()
            ));
            if is_first_instance {
                let cfg_attr = clock_item.rustc_cfg_attr();
                if clock_item.emits_config_type(tree) {
                    let type_key = clock_item.config_type_name().to_string();
                    if emitted_config_types.insert(type_key) {
                        let config_type = clock_item.config_type();
                        clock_tree_node_defs.push(quote! {
                            #cfg_attr
                            #config_type
                        });
                    }
                }

                let instance_count =
                    if let Some(instances) = tree.group_instances.get(&clock_item.group_template) {
                        Some(number(instances.len()))
                    } else {
                        None
                    };

                if let Some(refcount_field) = clock_item.properties.refcount_field() {
                    if let Some(instance_count) = instance_count.as_ref() {
                        clock_tree_refcount_field_decls.push(quote! {
                            #cfg_attr
                            pub(crate) #refcount_field: [u32; #instance_count]
                        });
                        clock_tree_refcount_field_inits.push(quote! {
                            #cfg_attr
                            #refcount_field: [0; #instance_count]
                        });
                    } else {
                        clock_tree_refcount_field_decls.push(quote! {
                            #cfg_attr
                            pub(crate) #refcount_field: u32
                        });
                        clock_tree_refcount_field_inits.push(quote! {
                            #cfg_attr
                            #refcount_field: 0
                        });
                    }
                }

                if let Some(type_name) = clock_item.properties.type_name() {
                    clock_tree_state_field_names.push(clock_item.properties.field_name());

                    if let Some(instance_count) = instance_count.as_ref() {
                        clock_tree_state_field_types.push(quote! { [#type_name; #instance_count] });
                        clock_tree_state_field_initializers
                            .push(quote! { [None; #instance_count] });
                    } else {
                        clock_tree_state_field_types.push(type_name);
                        clock_tree_state_field_initializers.push(quote! {None});
                    }
                }
            }

            if let Some(type_name) = clock_item.properties.type_name() {
                clock_tree_state_funcs.push(format_ident!(
                    "{}",
                    clock_item
                        .name
                        .from_case(Case::Constant)
                        .to_case(Case::Snake)
                ));
                clock_tree_state_func_return_types.push(type_name.clone());
                clock_tree_state_accessors.push(clock_item.properties.instance_config_accessor());

                clock_tree_node_state_getter_doclines.push(format!(
                    "Returns the current configuration of the {} clock tree node",
                    clock_item.name_str(),
                ));
            }

            let mut node_funcs = clock_item.node_functions(tree);
            if clock_item.early_init() {
                anyhow::ensure!(
                    !clock_item.properties.always_on() && !clock_item.wake_locking(),
                    "Clock node `{}`: `early_init` is not supported with `always_on` or `wake_locking`",
                    clock_item.name_str()
                );
                node_funcs.early_init = clock_item.node.early_init_functions(clock_item, tree)?;
                node_funcs
                    .hal_functions
                    .extend(clock_item.early_hal_functions());
            }
            if !node_funcs.hal_functions.is_empty() && is_first_instance {
                let mut doclines = vec![];
                let header = if clock_item.group_template.is_empty() {
                    format!(" // {}", clock_item.name_str())
                } else {
                    format!(
                        " // {}_{}",
                        clock_item.group_template,
                        clock_item.node.name()
                    )
                };
                doclines.push(quote! {
                    #[doc = ""]
                    #[doc = #header]
                    #[doc = ""]
                });
                for func in node_funcs.hal_functions.iter() {
                    if func.is_empty() {
                        continue;
                    }
                    if let Some(cfg) = clock_item.node.rustc_cfg() {
                        let cfg_doc = format!(" #[cfg({cfg})]");
                        doclines.push(quote! {
                            #[doc = #cfg_doc]
                        });
                    }
                    let func = func.to_string();
                    doclines.push(quote! {
                        #[doc = #func]
                        #[doc = ""] // empty line between functions
                    });
                }
                provided_function_doclines
                    .entry(node_funcs.impl_type.clone())
                    .or_default()
                    .extend_from_slice(&doclines);
            }

            if is_first_instance {
                clock_tree_node_impls
                    .entry(node_funcs.impl_type.clone())
                    .or_default()
                    .push(node_funcs);
            }

            if clock_item.is_configurable() && clock_item.include_in_global_config {
                // Generate code for the global clock configuration
                let config_type_name = clock_item.config_type_name();
                let config_apply_function_name = clock_item.config_apply_function_name();

                let item = clock_item.name().to_case(Case::Snake);

                let name = format_ident!("{}", item);

                let docline = clock_item.config_documentation().map(|doc| {
                    // TODO: add explanation what happens if the field is left `None`.
                    let doc = doc.lines();
                    quote! { #(#[doc = #doc])* }
                });

                let cfg_attr = clock_item.rustc_cfg_attr();

                configurable_fields.push(quote! {
                    #cfg_attr
                    #docline
                    pub #name: Option<#config_type_name>,
                });

                let target = if clock_item.update_group.is_some() {
                    quote! { group }
                } else {
                    quote! { clocks }
                };
                system_config_steps.insert(
                    clock_item.name_str(),
                    (
                        clock_item.update_group.clone(),
                        quote! {
                            #cfg_attr
                            if let Some(config) = self.#name {
                                #config_apply_function_name(#target, config);
                            }
                        },
                    ),
                );
            }
        }

        let system_config_steps = tree
            .dependency_graph
            .iter()
            .filter_map(|node| system_config_steps.remove(&node))
            .collect::<Vec<_>>();
        let system_config_steps = group_config_steps(system_config_steps)?;

        let mut update_group_defs = vec![];
        for group in self.update_groups.iter() {
            let ty = update_group_type_name(&group.name);
            let open_fn = update_group_open_fn_name(&group.name);
            let exit_fn = update_group_exit_fn_name(&group.name);

            let mut release_fields = vec![];
            let mut release_field_inits = vec![];
            let mut releases = vec![];
            for name in group.nodes.iter() {
                let node = tree.try_get_node(name).unwrap();
                let Some(release) =
                    node.node
                        .update_group_release(node, tree, quote! { old_selector })?
                else {
                    continue;
                };
                let field = node.update_group_release_field();
                let config_ty = node.config_type_name();
                let cfg_attr = node.rustc_cfg_attr();
                release_fields.push(quote! {
                    #cfg_attr
                    #field: Option<#config_ty>,
                });
                release_field_inits.push(quote! {
                    #cfg_attr
                    #field: None,
                });
                releases.push(quote! {
                    #cfg_attr
                    if let Some(old_selector) = self.#field {
                        #release
                    }
                });
            }

            let ty_doc = format!(
                " Proof that the code runs inside `ClockTree::{open_fn}`, for the nodes of the `{}` update group.",
                group.name
            );
            let open_doc = format!(
                " Runs `f` with a [`{ty}`], then applies its changes to the `{}` update group with one update.",
                group.name
            );
            let exit_header = format!(" // {} update group", group.name);
            let exit_stub = quote! {
                fn #exit_fn(_group: &mut #ty<'_>) {
                    todo!()
                }
            }
            .to_string();
            provided_function_doclines
                .entry(None)
                .or_default()
                .extend_from_slice(&[quote! {
                    #[doc = ""]
                    #[doc = #exit_header]
                    #[doc = ""]
                    #[doc = #exit_stub]
                    #[doc = ""]
                }]);

            update_group_defs.push(quote! {
                #[doc = #ty_doc]
                pub struct #ty<'a> {
                    clocks: &'a mut ClockTree,
                    #(#release_fields)*
                }

                impl #ty<'_> {
                    // Kept out of the generic opener and never inlined: some openers run from RAM,
                    // and each inlined copy of the exit and the releases would land there.
                    #[inline(never)]
                    fn finish(mut self, update: bool) {
                        // Without the update, the hardware may still run from the old sources.
                        if !update {
                            return;
                        }
                        #exit_fn(&mut self);
                        let clocks = &mut *self.clocks;
                        #(#releases)*
                    }
                }

                impl ClockTree {
                    #[doc = #open_doc]
                    ///
                    /// The multiplexers of the group keep the sources they used before `f` until
                    /// the update applies.
                    ///
                    /// The update runs when `f` returns `()` or `true`.
                    /// `f` must return `false` only when it changed nothing.
                    /// On `false`, the old sources stay requested.
                    pub fn #open_fn<R: UpdateGroupResult>(
                        &mut self,
                        f: impl FnOnce(&mut #ty<'_>) -> R,
                    ) -> R {
                        let mut group = #ty {
                            clocks: self,
                            #(#release_field_inits)*
                        };
                        let result = f(&mut group);
                        group.finish(result.needs_update());
                        result
                    }
                }
            });
        }

        if !update_group_defs.is_empty() {
            update_group_defs.push(quote! {
                /// Return type of an update group closure.
                pub trait UpdateGroupResult: update_group_result::Sealed {
                    /// Returns whether the update runs.
                    fn needs_update(&self) -> bool;
                }

                impl UpdateGroupResult for () {
                    fn needs_update(&self) -> bool {
                        true
                    }
                }

                impl UpdateGroupResult for bool {
                    fn needs_update(&self) -> bool {
                        *self
                    }
                }

                mod update_group_result {
                    pub trait Sealed {}

                    impl Sealed for () {}
                    impl Sealed for bool {}
                }
            });
        }

        let clock_tree_node_impls = clock_tree_node_impls
            .into_iter()
            .map(|(impl_type, node_funcs)| {
                let impl_block = node_funcs.iter().map(|func| func.implement_functions());
                if let Some(impl_type) = impl_type {
                    quote! {
                        impl #impl_type {
                            #(#impl_block)*
                        }
                    }
                } else {
                    quote! {
                        #(#impl_block)*
                    }
                }
            })
            .collect::<Vec<_>>();

        let provided_function_doclines = provided_function_doclines
            .into_iter()
            .map(|(impl_type, doclines)| {
                if let Some(impl_type) = impl_type {
                    let impl_type_line = format!("impl {impl_type} {{");
                    quote! {
                        #[doc = #impl_type_line]
                            #(#doclines)*
                        #[doc = "}"]
                    }
                } else {
                    quote! {
                        #(#doclines)*
                    }
                }
            })
            .collect::<Vec<_>>();

        // Build AtomicU32 cache statics and per-node downstream refresh functions.
        // refresh_stmt_by_key holds the token stream that refreshes one configurable node:
        //   - scalar nodes: refreshes that single node
        //   - template nodes: refreshes `instance` (a local variable) of that template
        let mut freq_cache_statics: Vec<TokenStream> = vec![];
        let mut refresh_stmt_by_key: IndexMap<String, TokenStream> = IndexMap::new();
        let mut seen_cache_templates: HashSet<String> = HashSet::new();

        for node_name in tree.dependency_graph.iter() {
            let Some(node) = tree.try_get_node(&node_name) else {
                continue;
            };
            if !node.is_configurable() || node.skips_frequency_cache(tree) {
                continue;
            }

            let template_key = node.node_ident_base();

            if !seen_cache_templates.insert(template_key.clone()) {
                continue;
            }

            let cache_name = node.freq_cache_static_name();
            let config_freq_fn = node.config_frequency_function_name();
            let cfg_attr = node.rustc_cfg_attr();

            if node.properties.receiver.is_some() {
                let instances = tree.group_instances.get(&node.group_template).unwrap();
                let instance_count = number(instances.len());
                let field_name = node.properties.field_name();
                let instance_type = format_ident!(
                    "{}Instance",
                    node.group_template
                        .from_case(Case::Constant)
                        .to_case(Case::Pascal)
                );

                freq_cache_statics.push(quote! {
                    #cfg_attr
                    static #cache_name: [::core::sync::atomic::AtomicU32; #instance_count] =
                        [const { ::core::sync::atomic::AtomicU32::new(0) }; #instance_count];
                });
                // Refresh stmt for template nodes uses an `instance` variable (passed by caller).
                let config_freq_call = if node.config_frequency_needs_instance(tree) {
                    quote! { instance.#config_freq_fn(config) }
                } else {
                    quote! { #instance_type::#config_freq_fn(config) }
                };
                refresh_stmt_by_key.insert(
                    template_key.clone(),
                    quote! {
                        if let Some(config) = clocks.#field_name[instance as usize] {
                            #cache_name[instance as usize].store(
                                #config_freq_call,
                                ::core::sync::atomic::Ordering::Release,
                            );
                        }
                    },
                );
            } else {
                let config_field = node.properties.indexed_config_accessor();

                freq_cache_statics.push(quote! {
                    #cfg_attr
                    static #cache_name: ::core::sync::atomic::AtomicU32 =
                        ::core::sync::atomic::AtomicU32::new(0);
                });
                refresh_stmt_by_key.insert(
                    template_key,
                    quote! {
                        if let Some(config) = #config_field {
                            #cache_name.store(
                                #config_freq_fn(config),
                                ::core::sync::atomic::Ordering::Release,
                            );
                        }
                    },
                );
            }
        }

        // Helper: generates a `for child_instance in [...] { fn1(...); fn2(...); ... }` loop
        // for a template-group child node.
        let template_group_loop = |tree: &ProcessedClockData, group: &str, fns: &[Ident]| {
            let instances = tree.group_instances.get(group).unwrap();
            let child_enum = format_ident!(
                "{}Instance",
                group.from_case(Case::Constant).to_case(Case::Pascal)
            );
            let variants: Vec<_> = instances
                .iter()
                .map(|v| format_ident!("{}", v.from_case(Case::Constant).to_case(Case::Pascal)))
                .collect();
            quote! {
                for child_instance in [#(#child_enum::#variants,)*] {
                    #(#fns(clocks, child_instance);)*
                }
            }
        };

        // For each configurable node, emit a targeted downstream refresh function.
        // Each function refreshes itself and delegates to its direct configurable children's
        // refresh functions, forming a call chain instead of inlining everything.
        let mut downstream_refresh_fns: Vec<TokenStream> = vec![];
        let mut seen_refresh_fns: HashSet<String> = HashSet::new();

        for node_name in tree.dependency_graph.iter() {
            let Some(node) = tree.try_get_node(&node_name) else {
                continue;
            };
            if !node.has_refresh_downstream_function() {
                continue;
            }

            let template_key = node.node_ident_base();

            if !seen_refresh_fns.insert(template_key.clone()) {
                continue;
            }

            let fn_name = node.refresh_downstream_function_name();
            let self_stmt = refresh_stmt_by_key.get(&template_key).cloned();
            let cfg_attr = node.rustc_cfg_attr();

            // Build calls to direct configurable children's refresh functions.
            let children = tree
                .dependency_graph
                .configurable_children_of(&node_name, tree);

            if node.properties.receiver.is_some() {
                // Template node: function takes a typed instance parameter.
                // Same-template children receive the current instance; others loop over instances.
                let enum_name = format_ident!(
                    "{}Instance",
                    node.group_template
                        .from_case(Case::Constant)
                        .to_case(Case::Pascal)
                );
                // Group cross-template children by group_template for a single loop per group.
                let mut cross_template_fns: IndexMap<String, IndexSet<String>> = IndexMap::new();
                let mut child_calls: Vec<TokenStream> = children
                    .iter()
                    .filter_map(|child_name| {
                        let child = tree.try_get_node(child_name)?;
                        let child_fn = child.refresh_downstream_function_name();
                        if child.group_template == node.group_template {
                            Some(quote! { #child_fn(clocks, instance); })
                        } else if child.properties.receiver.is_some() {
                            cross_template_fns
                                .entry(child.group_template.clone())
                                .or_default()
                                .insert(child_fn.to_string());
                            None
                        } else {
                            Some(quote! { #child_fn(clocks); })
                        }
                    })
                    .collect();
                for (group, fns) in &cross_template_fns {
                    let fns: Vec<Ident> = fns.iter().map(|s| format_ident!("{s}")).collect();
                    child_calls.push(template_group_loop(tree, group, &fns));
                }
                downstream_refresh_fns.push(quote! {
                    #cfg_attr
                    fn #fn_name(clocks: &mut ClockTree, instance: #enum_name) {
                        #self_stmt
                        #(#child_calls)*
                    }
                });
            } else {
                // System (scalar) node: no instance parameter.
                // Group template children by group_template for a single loop per group.
                let mut template_group_fns: IndexMap<String, IndexSet<String>> = IndexMap::new();
                let mut child_calls: Vec<TokenStream> = children
                    .iter()
                    .filter_map(|child_name| {
                        let child = tree.try_get_node(child_name)?;
                        let child_fn = child.refresh_downstream_function_name();
                        if child.properties.receiver.is_some() {
                            template_group_fns
                                .entry(child.group_template.clone())
                                .or_default()
                                .insert(child_fn.to_string());
                            None
                        } else {
                            Some(quote! { #child_fn(clocks); })
                        }
                    })
                    .collect();
                for (group, fns) in &template_group_fns {
                    let fns: Vec<Ident> = fns.iter().map(|s| format_ident!("{s}")).collect();
                    child_calls.push(template_group_loop(tree, group, &fns));
                }
                downstream_refresh_fns.push(quote! {
                    #cfg_attr
                    fn #fn_name(clocks: &mut ClockTree) {
                        #self_stmt
                        #(#child_calls)*
                    }
                });
            }
        }

        // The clock source each node runs on. Sleep code keeps the answer powered, so that a
        // peripheral which must keep running through a sleep does not have to know what feeds it.
        let mut clock_source_variants: Vec<TokenStream> = vec![];
        let mut root_source_fns: Vec<TokenStream> = vec![];
        let mut resolvable_nodes: HashSet<String> = HashSet::new();

        for node_name in tree.dependency_graph.iter() {
            let Some(node) = tree.try_get_node(&node_name) else {
                continue;
            };

            // A node of a template group has one configuration per instance, and nothing needs a
            // clock of one through a sleep yet.
            if node.properties.receiver.is_some() {
                continue;
            }

            let cfg_attr = node.rustc_cfg_attr();
            let fn_name = node.root_source_function_name();
            let docline = format!(
                " Returns the clock source that `{}` currently runs on.",
                node.name_str()
            );

            // Resolve an upstream node to the call that answers for it, or give up if that node
            // has no answer itself.
            let upstream_call = |name: &str| {
                let upstream = node.resolve_node(tree, name);
                resolvable_nodes
                    .contains(upstream.name_str())
                    .then(|| upstream.root_source_function_name())
            };

            // A source answers without reading the tree.
            let mut param = quote! { clocks };

            let body = match node.node.root_source(node, tree) {
                clock_tree::RootSource::Itself => {
                    let variant = node.clock_source_variant_name();
                    let docline = format!(" `{}`.", node.name_str());
                    clock_source_variants.push(quote! {
                        #cfg_attr
                        #[doc = #docline]
                        #variant,
                    });

                    param = quote! { _clocks };
                    quote! { Some(ClockSource::#variant) }
                }
                clock_tree::RootSource::PassThrough(upstream) => {
                    let Some(call) = upstream_call(&upstream) else {
                        continue;
                    };
                    quote! { #call(clocks) }
                }
                // A selector with a single option has no configuration to read.
                clock_tree::RootSource::Selector { arms, .. } if !node.is_configurable() => {
                    let [arm] = arms.as_slice() else {
                        continue;
                    };
                    let Some(call) = upstream_call(&arm.upstream) else {
                        continue;
                    };
                    quote! { #call(clocks) }
                }
                clock_tree::RootSource::Selector { subject, arms } => {
                    let mut branches = Vec::with_capacity(arms.len());
                    for arm in arms.iter() {
                        let Some(call) = upstream_call(&arm.upstream) else {
                            break;
                        };
                        let cfg_attr = &arm.cfg_attr;
                        let pattern = &arm.pattern;
                        branches.push(quote! { #cfg_attr #pattern => #call(clocks), });
                    }
                    if branches.len() != arms.len() {
                        continue;
                    }

                    let config_field = node.properties.indexed_config_accessor();
                    quote! {
                        let config = #config_field?;
                        match #subject {
                            #(#branches)*
                        }
                    }
                }
                clock_tree::RootSource::Unknown => continue,
            };

            resolvable_nodes.insert(node.name_str().clone());
            root_source_fns.push(quote! {
                #cfg_attr
                #[doc = #docline]
                pub fn #fn_name(#param: &mut ClockTree) -> Option<ClockSource> {
                    #body
                }
            });
        }

        // A chip without a clock tree has no sources to name, and an empty enum is not useful.
        let clock_sources = (!clock_source_variants.is_empty()).then(|| {
            quote! {
                /// The clock sources of the device.
                ///
                /// A clock source is a node of the clock tree that other nodes derive their output
                /// from. Ask a node which source it runs on with its `..._root_source` function.
                #[derive(Debug, enumset::EnumSetType)]
                #[cfg_attr(feature = "defmt", derive(defmt::Format))]
                pub enum ClockSource {
                    #(#clock_source_variants)*
                }

                #(#root_source_fns)*
            }
        });

        let mut early_cfgs: Vec<EarlyInit> = vec![];
        for early_init in tree.clock_tree.values().map(|node| node.node.early_init()) {
            if early_init.is_set() && !early_cfgs.contains(&early_init) {
                early_cfgs.push(early_init);
            }
        }
        let unlocked_cfg = match early_cfgs.as_slice() {
            [] => None,
            cfgs if cfgs.contains(&EarlyInit::Bool(true)) => Some(quote! {}),
            [cfg] => Some(cfg.cfg_attr()),
            cfgs => {
                let cfgs = cfgs.iter().filter_map(|cfg| match cfg {
                    EarlyInit::Cfg(cfg) => Some(format_ident!("{}", cfg)),
                    EarlyInit::Bool(_) => None,
                });
                Some(quote! { #[cfg(any(#(#cfgs),*))] })
            }
        };
        let unlocked = unlocked_cfg.map(|cfg_attr| {
            quote! {
                /// Returns the clock tree without taking the lock, for the early-init functions.
                ///
                /// # Safety
                ///
                /// The safety rules of `esp_sync::NonReentrantMutex::as_mut_unchecked` apply.
                #cfg_attr
                #[inline(always)]
                pub(crate) unsafe fn unlocked() -> &'static mut ClockTree {
                    unsafe { CLOCK_TREE.as_mut_unchecked() }
                }
            }
        });

        Ok(quote! {
            #[macro_export]
            /// ESP-HAL must provide implementation for the following functions:
            /// ```rust, no_run
            #(#provided_function_doclines)*
            /// ```
            macro_rules! define_clock_tree_types {
                () => {
                    #(#instance_enums)*
                    #(#clock_tree_node_defs)*

                    /// Represents the device's clock tree.
                    pub struct ClockTree {
                        #(#clock_tree_state_field_names: #clock_tree_state_field_types,)*
                        #(#clock_tree_refcount_field_decls,)*
                    }
                    impl ClockTree {
                        /// Locks the clock tree for exclusive access.
                        pub fn with<R>(f: impl FnOnce(&mut ClockTree) -> R) -> R {
                            CLOCK_TREE.with(f)
                        }

                        #unlocked

                        #(
                            #[doc = #clock_tree_node_state_getter_doclines]
                            pub fn #clock_tree_state_funcs(&self) -> #clock_tree_state_func_return_types {
                                #clock_tree_state_accessors
                            }
                        )*
                    }

                    static CLOCK_TREE: ::esp_sync::NonReentrantMutex<ClockTree> =
                        ::esp_sync::NonReentrantMutex::new(ClockTree {
                            #(#clock_tree_state_field_names: #clock_tree_state_field_initializers,)*
                            #(#clock_tree_refcount_field_inits,)*
                        });

                    #(#freq_cache_statics)*

                    #clock_sources

                    #(#clock_tree_node_impls)*

                    #(#update_group_defs)*

                    /// Clock tree configuration.
                    ///
                    /// The fields of this struct are optional, with the following caveats:
                    /// - If `XTAL_CLK` is not specified, the crystal frequency will be automatically detected
                    ///   if possible.
                    /// - The CPU and its upstream clock nodes will be set to a default configuration.
                    /// - Other unspecified clock sources will not be useable by peripherals.
                    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
                    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
                    #[instability::unstable]
                    pub struct ClockConfig {
                        #(#configurable_fields)*
                    }

                    impl ClockConfig {
                        fn apply(&self, clocks: &mut ClockTree) {
                            #(#system_config_steps)*
                        }
                    }

                    // static CLOCK_BITMAP: ::portable_atomic::AtomicU32 = ::portable_atomic::AtomicU32::new(0);
                    fn increment_reference_count(refcount: &mut u32) -> bool {
                        let first = *refcount == 0;
                        // CLOCK_BITMAP.fetch_or(!clock_id, Ordering::Relaxed);
                        *refcount = unwrap!(refcount.checked_add(1), "Reference count overflow");
                        first
                    }
                    fn decrement_reference_count(refcount: &mut u32) -> bool {
                        *refcount = refcount.saturating_sub(1);
                        let last = *refcount == 0;
                        // CLOCK_BITMAP.fetch_and(!clock_id, Ordering::Relaxed);
                        last
                    }
                    #(#downstream_refresh_fns)*
                };
            }
        })
    }

    fn property_macro_branches(&self) -> TokenStream {
        let mut branches = quote! {};
        let path = format!("clock_tree");
        branches.extend(self.clock_tree.iter().map(|node| {
            let path = format!(
                "{path}.{}",
                node.name().from_case(Case::Constant).to_case(Case::Snake)
            );
            node.property_macro_branches(&path, "", node.name())
        }));
        branches.extend(self.template_groups.iter().flat_map(|group| {
            group
                .resolved_clocks()
                .unwrap_or_else(|err| panic!("{err}"))
                .into_iter()
                .map(|resolved| {
                    let path = format!(
                        "{path}.{}.{}",
                        group.group.from_case(Case::Constant).to_case(Case::Snake),
                        resolved
                            .item
                            .name()
                            .from_case(Case::Constant)
                            .to_case(Case::Snake)
                    );
                    resolved.item.property_macro_branches(
                        &path,
                        &group.group,
                        &resolved.config_type_stem,
                    )
                })
        }));
        branches
    }
}

/// A named template. Can contain `{{placeholder}}` placeholders that will be substituted with
/// actual values.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Template {
    /// The name of the template. Other templates can substitute this template's value by using the
    /// `{{name}}` placeholder.
    pub name: String,

    /// The value of the template. Can contain `{{placeholder}}` placeholders that will be
    /// substituted with actual values.
    pub value: String,
}

/// A named peripheral clock signal. These are extracted from the SoC's TRM. Each element generates
/// a `Peripheral::Variant`, and code branches to enable/disable the clock signal, as well as to
/// assert the reset signal of the peripheral.
///
/// `template_params` is a map of substitutions, which will overwrite the defaults set in
/// `PeripheralClocks`. This way each peripheral clock signal can either simply use the defaults,
/// or override them with custom values in case they don't fit the scheme for some reason.
#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PeripheralClock {
    /// The name of the peripheral clock signal. Usually specified as CamelCase. Also determines
    /// the value of the `peripheral` template parameter, by converting the name to snake_case.
    pub name: String,

    /// Custom template parameters. These will override the defaults set in `PeripheralClocks`.
    #[serde(default)]
    template_params: HashMap<String, String>,

    /// Prevents resetting and disabling the peripheral on startup. Either `true`, or the name of
    /// a cfg (usually an esp-hal config option) that decides it when esp-hal is compiled.
    // TODO: TIMG0 is not necessary outside of clock calibrations when the device has Systimer.
    #[serde(default)]
    keep_enabled: KeepEnabled,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(untagged)]
enum KeepEnabled {
    Bool(bool),
    Cfg(String),
}

impl Default for KeepEnabled {
    fn default() -> Self {
        Self::Bool(false)
    }
}

#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PeripheralClocks {
    pub(crate) templates: Vec<Template>,
    pub(crate) peripheral_clocks: Vec<PeripheralClock>,
}

impl PeripheralClocks {
    fn generate_macro(&self, _tree: &ProcessedClockData) -> Result<TokenStream> {
        let mut clocks = self.peripheral_clocks.clone();
        clocks.sort_by(|a, b| a.name.cmp(&b.name));

        let doclines = clocks.iter().map(|clock| {
            format!(
                "{} peripheral clock signal",
                clock
                    .name
                    .from_case(Case::Custom {
                        boundaries: &[Boundary::LOWER_UPPER, Boundary::DIGIT_UPPER],
                        pattern: pattern::capital,
                        delim: "",
                    })
                    .to_case(Case::UpperSnake)
            )
        });
        let clock_names = clocks
            .iter()
            .map(|clock| format_ident!("{}", clock.name))
            .collect::<Vec<_>>();
        let keep_enabled = clocks.iter().filter_map(|clock| {
            let name = format_ident!("{}", clock.name);
            match &clock.keep_enabled {
                KeepEnabled::Bool(true) => Some(quote! { Self::#name, }),
                KeepEnabled::Bool(false) => None,
                KeepEnabled::Cfg(cfg) => {
                    let cfg = format_ident!("{}", cfg);
                    Some(quote! { #[cfg(#cfg)] Self::#name, })
                }
            }
        });

        let clk_en_arms = clocks
            .iter()
            .map(|clock| {
                let clock_name = format_ident!("{}", clock.name);
                let clock_en = self.clk_en(clock)?;

                Ok(quote! {
                    Peripheral::#clock_name => {
                        #clock_en
                    }
                })
            })
            .collect::<Result<Vec<_>>>()?;
        let rst_arms = clocks
            .iter()
            .map(|clock| {
                let clock_name = format_ident!("{}", clock.name);
                let rst = self.rst(clock)?;

                Ok(quote! {
                    Peripheral::#clock_name => {
                        #rst
                    }
                })
            })
            .collect::<Result<Vec<_>>>()?;

        Ok(quote! {
            /// Implement the `Peripheral` enum and enable/disable/reset functions.
            ///
            /// This macro is intended to be placed in `esp_hal::system`.
            #[macro_export]
            #[cfg_attr(docsrs, doc(cfg(feature = "_device-selected")))]
            macro_rules! implement_peripheral_clocks {
                () => {
                    #[doc(hidden)]
                    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
                    #[repr(u8)]
                    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
                    pub enum Peripheral {
                        #(
                            #[doc = #doclines]
                            #clock_names,
                        )*
                    }

                    impl Peripheral {
                        const KEEP_ENABLED: &[Peripheral] = &[
                            #(#keep_enabled)*
                        ];

                        const COUNT: usize = Self::ALL.len();

                        const ALL: &[Self] = &[
                            #(
                                Self::#clock_names,
                            )*
                        ];
                    }

                    unsafe fn enable_internal_racey(peripheral: Peripheral, enable: bool) {
                        match peripheral {
                            #(#clk_en_arms)*
                        }
                    }

                    unsafe fn assert_peri_reset_racey(peripheral: Peripheral, reset: bool) {
                        match peripheral {
                            #(#rst_arms)*
                        }
                    }
                }
            }
        })
    }

    fn substitute_into(
        &self,
        template_name: &str,
        periph: &PeripheralClock,
    ) -> Result<TokenStream> {
        fn placeholder(name: &str) -> String {
            // format! would work but it needs an insane syntax to escape the curly braces.
            let mut output = String::with_capacity(name.len() + 4);
            output.push_str("{{");
            output.push_str(name);
            output.push_str("}}");
            output
        }

        let mut substitutions = HashMap::new();
        for template in &self.templates {
            substitutions.insert(placeholder(&template.name), template.value.clone());
        }
        substitutions.insert(
            placeholder("peripheral"),
            periph
                .name
                .from_case(Case::Custom {
                    boundaries: &[Boundary::LOWER_UPPER, Boundary::DIGIT_UPPER],
                    pattern: pattern::capital,
                    delim: "",
                })
                .to_case(Case::Snake),
        );
        // Peripheral-specific keys overwrite template defaults
        for (key, value) in periph.template_params.iter() {
            substitutions.insert(placeholder(key), value.clone());
        }

        let template_key = placeholder(template_name);
        let mut template = substitutions[&template_key].clone();

        // Replace while there are substitutions left
        loop {
            let mut found = false;
            for (key, value) in substitutions.iter() {
                if template.contains(key) {
                    template = template.replace(key, value);
                    found = true;
                }
            }
            if !found {
                break;
            }
        }

        match TokenStream::from_str(&template) {
            Ok(tokens) => Ok(tokens),
            Err(err) => anyhow::bail!("Failed to inflate {template_name}: {err}"),
        }
    }

    fn clk_en(&self, periph: &PeripheralClock) -> Result<TokenStream> {
        self.substitute_into("clk_en_template", periph)
            .with_context(|| format!("Failed to generate clock enable code for {}", periph.name))
    }

    fn rst(&self, periph: &PeripheralClock) -> Result<TokenStream> {
        self.substitute_into("rst_template", periph)
            .with_context(|| format!("Failed to generate reset code for {}", periph.name))
    }
}

#[derive(Debug, Default, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DeviceClocks {
    #[serde(default)]
    pub(crate) system_clocks: SystemClocks,

    #[serde(default)]
    pub(crate) peripheral_clocks: PeripheralClocks,
}

impl DeviceClocks {
    /// Returns an iterator over the clock tree items.
    fn process(&self, config: &SocConfig) -> Result<ProcessedClockData> {
        let mut clock_tree = self
            .system_clocks
            .clock_tree
            .iter()
            .map(|node| {
                let node_name = node.name();
                let name = node.name().to_string();
                let node = ClockTreeNodeInstance {
                    node: node.boxed(),
                    include_in_global_config: true,
                    name: name.clone(),
                    group_instance: String::new(),
                    group_template: String::new(),
                    config_type_stem: name.clone(),
                    update_group: None,
                    properties: ManagementProperties {
                        name: format_ident!(
                            "{}",
                            name.from_case(Case::Constant).to_case(Case::Snake)
                        ),
                        state_ty: None,
                        refcounted: false,
                        has_enable: false,
                        always_on: false,
                        wake_locking: false,
                        receiver: None,
                        accessor: None, // System clocks are never collected in an array
                    },
                };

                (node_name.to_string(), RefCell::new(node))
            })
            .collect::<IndexMap<_, _>>();

        for peri in config.peripherals.iter() {
            let Some(group_name) = peri.clock_group.as_ref() else {
                // Peripheral doesn't have a clock tree entry.
                continue;
            };

            // Instantiate template group
            let peri_name = peri.name.from_case(Case::Ada).to_case(Case::Constant);

            // A peripheral can have any number of clock sources. We'll turn them into clock tree
            // nodes here.
            for resolved in self
                .system_clocks
                .template_groups
                .iter()
                .find(|g| g.group == *group_name)
                .ok_or_else(|| anyhow::anyhow!("Clock group {group_name} not found"))?
                .resolved_clocks()?
            {
                let def = &resolved.item;
                let name = format!("{peri_name}_{}", def.name());
                let instance_ty = format_ident!(
                    "{}Instance",
                    group_name.from_case(Case::Constant).to_case(Case::Pascal)
                );
                let instance_variant = format_ident!(
                    "{}",
                    peri_name.from_case(Case::Constant).to_case(Case::Pascal)
                );
                let node = ClockTreeNodeInstance {
                    node: def.boxed(),
                    include_in_global_config: false,
                    name: name.clone(),
                    group_instance: peri_name.clone(),
                    group_template: group_name.clone(),
                    config_type_stem: resolved.config_type_stem.clone(),
                    update_group: None,
                    properties: ManagementProperties {
                        name: format_ident!(
                            "{}",
                            format!("{group_name}_{}", def.name())
                                .from_case(Case::Constant)
                                .to_case(Case::Snake)
                        ),
                        state_ty: None,
                        refcounted: false,
                        has_enable: false,
                        always_on: false,
                        wake_locking: false,
                        receiver: Some(quote! { self }),
                        accessor: Some(quote! { #instance_ty::#instance_variant as usize }),
                    },
                };

                clock_tree.insert(node.name.clone(), RefCell::new(node));
            }
        }

        for group in self.system_clocks.update_groups.iter() {
            for name in group.nodes.iter() {
                let mut node = clock_tree
                    .get(name)
                    .ok_or_else(|| {
                        anyhow::anyhow!("Update group `{}`: no clock node `{name}`", group.name)
                    })?
                    .borrow_mut();
                anyhow::ensure!(
                    node.group_template.is_empty(),
                    "Update group `{}`: `{name}` belongs to a template group",
                    group.name
                );
                anyhow::ensure!(
                    node.is_configurable(),
                    "Update group `{}`: `{name}` is not configurable",
                    group.name
                );
                anyhow::ensure!(
                    !node.early_init() && !node.node.has_configures(),
                    "Update group `{}`: `{name}` has `early_init` or `configures`",
                    group.name
                );
                if let Some(other) = node.update_group.replace(group.name.clone()) {
                    anyhow::bail!(
                        "`{name}` is in the update groups `{other}` and `{}`",
                        group.name
                    );
                }
            }
        }
        for node in clock_tree.values() {
            let node = node.borrow();
            for affected in node.affected_nodes() {
                if let Some(group) = clock_tree
                    .get(affected)
                    .and_then(|n| n.borrow().update_group.clone())
                {
                    anyhow::bail!(
                        "`{}` configures `{affected}`, which is in the update group `{group}`",
                        node.name_str()
                    );
                }
            }
        }

        ValidationContext {
            tree: clock_tree
                .values()
                .map(|item| unsafe {
                    // Safety: we're not mutating the item, so immutable borrow should be ok without
                    // the guard wrapper.
                    item.try_borrow_unguarded().unwrap()
                })
                .collect::<Vec<_>>()
                .as_slice(),
        }
        .run_validation()?;

        // Apply legacy sorting to avoid reordering generated code.
        let mut sorted_clocks = IndexSet::new();

        for idx in 0..clock_tree.len() {
            let node = &clock_tree[idx].borrow();

            // If item A configures item B, then item B is a dependent clock tree item. Sort the
            // dependent clocks to be before their configuring nodes.
            for clock in node.affected_nodes() {
                let (aff_idx, _, affected) = clock_tree.get_full(clock).unwrap();
                affected.borrow_mut().include_in_global_config = false;

                sorted_clocks.insert(aff_idx);
            }

            // Each tree item tells its own clock type, except for dependent items. If something has
            // already been classified, we can only change it from its kind to dependent.
            sorted_clocks.insert(idx);
        }

        // Now sort the nodes according to the order we've established.
        let clock_tree = {
            // ClockTreeNodeInstance is not Clone, so let's turn the vector into a vector of
            // optionals that we can take from.
            let mut clock_tree = clock_tree
                .into_iter()
                .map(|(_, n)| Some(n.into_inner()))
                .collect::<Vec<_>>();
            let mut sorted = IndexMap::with_capacity(clock_tree.len());
            for idx in sorted_clocks {
                let node = clock_tree[idx].take().unwrap();
                sorted.insert(node.name.clone(), node);
            }
            sorted
        };

        let mut tree = ProcessedClockData {
            clock_tree,
            group_instances: IndexMap::new(),
            dependency_graph: DependencyGraph::empty(),
        };

        // To compute refcount requirement and correct initialization order, we need to be able to
        // access direct dependencies (downstream clocks). As it is simpler to define
        // dependents (inputs), we have to do a bit of maths.
        tree.dependency_graph = DependencyGraph::build_from(&tree);

        for node in tree.clock_tree.values_mut() {
            // If there's a single dependent clock, we can piggyback on its refcount.
            // Note that this is only valid if the clock node is not expected to be manually
            // managed. In the current model, manually managed clocks have 0 consumers.
            let has_one_direct_dependent = tree.dependency_graph.users(node.name_str()).len() == 1;

            // Peripheral nodes are always refcounted, because we can't assume which node is
            // referred to by the drivers.
            let is_peripheral_node = !node.group_instance.is_empty();

            if node.node.refcounted() && !node.always_on() {
                anyhow::bail!(
                    "Clock node `{}` is `refcounted` but not `always_on`; \
                     other nodes get a reference count when they need one.",
                    node.name_str()
                );
            }

            node.properties.refcounted = node.node.refcounted()
                || is_peripheral_node
                || !(node.always_on() || has_one_direct_dependent);

            // Always-on clock sources don't need enable functions.
            node.properties.has_enable =
                !(node.always_on() && tree.dependency_graph.inputs(node.name_str()).is_empty());
            node.properties.state_ty = if node.is_configurable() {
                let type_name = node.config_type_name();
                Some(quote! { Option<#type_name> })
            } else {
                None
            };
            node.properties.always_on = node.always_on();
            node.properties.wake_locking = node.wake_locking();

            if node.wake_locking() && !node.properties.refcounted {
                anyhow::bail!(
                    "Clock node `{}` is `wake_locking` but not reference-counted; \
                     it has no enable/disable edges to acquire and release the wake lock.",
                    node.name_str()
                );
            }
            if node.wake_locking() && node.always_on() {
                anyhow::bail!(
                    "Clock node `{}` is both `always_on` and `wake_locking`; \
                     an always-on clock would pin the wake lock forever.",
                    node.name_str()
                );
            }

            if !node.group_template.is_empty() {
                tree.group_instances
                    .entry(node.group_template.clone())
                    .or_default()
                    .insert(node.group_instance.clone());
            }
        }

        Ok(tree)
    }

    fn cfgs(&self, config: &SocConfig) -> Vec<String> {
        let mut cfgs = vec![];

        let mut push_node_cfgs = |name: String, node: &ClockTreeItem| {
            let snake = name.from_case(Case::Constant).to_case(Case::Snake);
            cfgs.push(format!("soc_has_clock_node_{snake}"));
            if node.is_configurable() {
                cfgs.push(format!("soc_clock_node_{snake}_is_configurable"));
            }
        };

        for node in config.clocks.system_clocks.clock_tree.iter() {
            push_node_cfgs(node.name().to_string(), node);
        }
        for group in config.clocks.system_clocks.template_groups.iter() {
            for resolved in group
                .resolved_clocks()
                .unwrap_or_else(|err| panic!("{err}"))
            {
                push_node_cfgs(
                    format!("{}_{}", group.group, resolved.item.name()),
                    &resolved.item,
                );
            }
        }

        cfgs
    }

    fn macros(&self, config: &SocConfig) -> TokenStream {
        let processed_clocks = self.process(config).unwrap();

        let system_clocks = match self.system_clocks.generate_macro(&processed_clocks) {
            Ok(tokens) => tokens,
            Err(err) => panic!(
                "{:?}",
                err.context("Failed to generate system clock control code")
            ),
        };
        let peripheral_clocks = match self.peripheral_clocks.generate_macro(&processed_clocks) {
            Ok(tokens) => tokens,
            Err(err) => panic!(
                "{:?}",
                err.context("Failed to generate peripheral clock control macro")
            ),
        };

        quote! {
            #system_clocks
            #peripheral_clocks
        }
    }

    fn property_macro_branches(&self) -> TokenStream {
        self.system_clocks.property_macro_branches()
    }
}
