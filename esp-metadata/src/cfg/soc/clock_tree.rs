//! Represents the clock tree of an MCU.
//!
//! The clock tree consists of:
//! - Clock sources
//!     - May be configurable or fixed.
//!     - If configurable, the parameter is the desired output frequency.
//! - "Derived" clock sources, which act as clock sources derived from other clock sources.
//! - Clock dividers
//! - Clock muxes
//! - Clock gates
//!
//! Some clock sources are fixed, others are configurable. Some multiplexers and dividers are
//! configured by other elements, others are user-configurable. The output, and some other
//! parameters, of the items is encoded as an expression.
//!
//! Code generation:
//! - An input enum for configurable multiplexers
//!     - we need to deduce which multiplexers are configurable and which are automatically
//!       configured.
//! - `configure` functions with some code filled out
//!     - `configure_impl` function calls for every item, that esp-hal must implement.
//!     - calls to upstream clock tree item `configure` functions
//! - Reference counts
//!     - `esp_hal::init` is the only place where system multiplexers are configured. Peripheral
//!       clock sources can freely be configured by the drivers. Perhaps low power is an exception?
//! - A `clock_source_in_use` bitmap
//!     - This is useful for quickly entering/skipping light sleep in auto-lightsleep mode.
//! - request/release functions that update the reference counts and the bitmap
//! - A way to access output frequency values. Ideally, cached.
//! - For a node marked `early_init = "<cfg>"`: functions that start the node before `main`, under
//!   that cfg. They call `configure_<node>_early_impl` and `enable_<node>_early_impl`, which
//!   esp-hal implements.

// TODO: some clock sources don't _really_ need refcount. This needs analysis to see which nodes can
//       be simplified. (Probably the ones that only have one user, or those that are always on).
// TODO: ClockConfig doc comment should be tailored to the specific chip
// TODO: finalize public API
// TODO: classified clocks should be returned in a topological order
// TODO: ClockConfig should configure clocks in topological order

use std::{any::Any, collections::HashMap, str::FromStr};

use anyhow::{Context, Result};
use indexmap::{IndexMap, IndexSet};
use proc_macro2::{Ident, TokenStream};
use quote::{format_ident, quote};
use serde::{
    Deserialize,
    Deserializer,
    de::{self, SeqAccess, Visitor},
};
use somni_expr::error::MarkInSource;
use somni_parser::{ast, lexer::Token, parser::DefaultTypeSet};

use crate::cfg::{
    clock_tree::{
        expr_compiler::{ExprCompiler, Operand},
        generic::Generic,
        mux::Multiplexer,
        source::{DerivedClockSource, Source},
    },
    soc::{ClockTreeNodeInstance, ProcessedClockData},
};

mod expr_compiler;
mod generic;
mod mux;
mod source;

/// Builds `#[cfg(...)]` from a metadata `cfg` property, or an empty token stream.
pub(crate) fn rustc_cfg_attr(cfg: Option<&str>) -> TokenStream {
    let Some(cfg) = cfg.filter(|cfg| !cfg.is_empty()) else {
        return quote! {};
    };
    let cfg = TokenStream::from_str(cfg).unwrap_or_else(|err| {
        panic!("Invalid clock-tree `cfg` expression `{cfg}`: {err}");
    });
    quote! { #[cfg(#cfg)] }
}

/// The `early_init` property of a clock node. It is `false`, `true`, or the name of the cfg under
/// which the node's early functions exist.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub(crate) enum EarlyInit {
    Bool(bool),
    Cfg(String),
}

impl Default for EarlyInit {
    fn default() -> Self {
        Self::Bool(false)
    }
}

impl EarlyInit {
    /// Returns whether the node has early functions in some build.
    pub(crate) fn is_set(&self) -> bool {
        *self != Self::Bool(false)
    }

    /// Returns whether the early functions of `self` exist in every build that has those of
    /// `user`.
    pub(crate) fn covers(&self, user: &EarlyInit) -> bool {
        *self == Self::Bool(true) || self == user
    }

    /// Returns `#[cfg(<name>)]`, or nothing for `true`.
    pub(crate) fn cfg_attr(&self) -> TokenStream {
        match self {
            Self::Cfg(cfg) => {
                let cfg = format_ident!("{}", cfg);
                quote! { #[cfg(#cfg)] }
            }
            Self::Bool(_) => quote! {},
        }
    }
}

impl std::fmt::Display for EarlyInit {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Bool(value) => write!(f, "{value}"),
            Self::Cfg(cfg) => write!(f, "\"{cfg}\""),
        }
    }
}

/// Returns the name of the config type generated for a node.
///
/// `group` is the template group the node belongs to, or an empty string for standalone nodes.
pub(crate) fn config_type_name(group: &str, node: &str) -> Ident {
    use convert_case::{Case, Casing};

    let type_name = if group.is_empty() {
        node.to_string()
    } else {
        format!("{group}_{node}")
    }
    .from_case(Case::Constant)
    .to_case(Case::Pascal);

    format_ident!("{type_name}Config")
}

#[derive(Clone)]
pub(crate) struct Function {
    pub _name: String,
    pub implementation: TokenStream,
}

/// One arm of a [`RootSource::Selector`].
pub(crate) struct RootSourceArm {
    /// The `#[cfg(...)]` of the selected option, if it has one.
    pub cfg_attr: TokenStream,
    /// The configuration value that selects this arm.
    pub pattern: TokenStream,
    /// The name of the node this arm selects.
    pub upstream: String,
}

/// How a clock tree node reaches the clock source it runs on.
pub(crate) enum RootSource {
    /// The node is a clock source.
    Itself,

    /// The node always runs on the output of one other node.
    PassThrough(String),

    /// The node's configuration selects which other node it runs on.
    Selector {
        /// The value to match, with the node's configuration in scope as `config`.
        subject: TokenStream,
        arms: Vec<RootSourceArm>,
    },

    /// The node cannot answer.
    Unknown,
}

pub(crate) enum SourceFrequencySignature {
    Skip,
    Parameterless(TokenStream),
    /// Same signature and result as the node's `config_frequency` function.
    SameAsConfig,
    Selector {
        param_type: TokenStream,
        param_name: Ident,
        body: TokenStream,
    },
}

pub(crate) struct ClockNodeFunctions {
    pub impl_type: Option<Ident>,
    pub cfg: Option<String>,

    pub request: Function,
    pub release: Function,
    pub apply_config: Function,
    pub current_config: Function,

    pub frequency: Function,
    pub source_frequency: Function,
    pub early_init: TokenStream,
    pub hal_functions: Vec<TokenStream>,
}

impl ClockNodeFunctions {
    pub fn implement_functions(&self) -> TokenStream {
        let cfg_attr = rustc_cfg_attr(self.cfg.as_deref());
        let wrap = |implementation: &TokenStream| {
            if implementation.is_empty() {
                quote! {}
            } else {
                quote! {
                    #cfg_attr
                    #implementation
                }
            }
        };

        let apply_impl = wrap(&self.apply_config.implementation);
        let current_config_impl = wrap(&self.current_config.implementation);
        let request_impl = wrap(&self.request.implementation);
        let release_impl = wrap(&self.release.implementation);
        let frequency_impl = wrap(&self.frequency.implementation);
        let source_frequency_impl = wrap(&self.source_frequency.implementation);
        // Each early function has its own cfg attributes.
        let early_init = &self.early_init;

        quote! {
            #apply_impl
            #current_config_impl
            #request_impl
            #release_impl
            #frequency_impl
            #source_frequency_impl
            #early_init
        }
    }
}

pub struct ValidationContext<'c> {
    pub tree: &'c [&'c ClockTreeNodeInstance],
}

impl<'c> ValidationContext<'c> {
    pub fn has_clock(&self, instance: &ClockTreeNodeInstance, clk: &str) -> bool {
        self.clock(instance, clk).is_some()
    }

    fn clock(&self, instance: &ClockTreeNodeInstance, clk: &str) -> Option<&ClockTreeNodeInstance> {
        let local_clk = format!("{}_{}", instance.group_instance, clk);
        self.tree
            .iter()
            .cloned()
            .find(|item| [&local_clk, clk].contains(&item.name_str().as_str()))
    }

    pub(crate) fn run_validation(&self) -> Result<()> {
        for node in self.tree {
            node.validate_source_data(self)
                .with_context(|| format!("Invalid clock tree item: {}", node.name_str()))?;
        }

        Ok(())
    }
}

pub(crate) struct DependencyGraph {
    /// Direct upstream -> downstream clock relationships
    graph: IndexMap<String, Vec<String>>,
    /// Direct downstream -> upstream clock relationships
    reverse_graph: IndexMap<String, Vec<String>>,
}

impl DependencyGraph {
    pub fn empty() -> Self {
        Self {
            graph: IndexMap::new(),
            reverse_graph: IndexMap::new(),
        }
    }

    pub(super) fn build_from(clock_tree: &ProcessedClockData) -> Self {
        let mut dependency_graph = IndexMap::new();
        let mut reverse_dependency_graph = IndexMap::new();

        for node in clock_tree.clock_tree.values() {
            dependency_graph.insert(node.name.clone(), Vec::new());
            reverse_dependency_graph.insert(node.name.clone(), Vec::new());
        }

        for node in clock_tree.clock_tree.values() {
            let node_name = node.name_str();

            for input in node.input_clocks(clock_tree) {
                let graph_node = &mut dependency_graph[&input];
                if !graph_node.contains(node_name) {
                    graph_node.push(node_name.clone());
                }

                let reverse_node = &mut reverse_dependency_graph[node_name];
                if !reverse_node.contains(&input) {
                    reverse_node.push(input);
                }
            }
        }

        DependencyGraph {
            graph: dependency_graph,
            reverse_graph: reverse_dependency_graph,
        }
    }

    pub fn inputs(&self, clk: &str) -> &[String] {
        self.reverse_graph
            .get(clk)
            .map(|v| v.as_slice())
            .unwrap_or_default()
    }

    pub fn users(&self, clk: &str) -> &[String] {
        self.graph
            .get(clk)
            .map(|v| v.as_slice())
            .unwrap_or_default()
    }

    /// Returns the names of nodes in a topological order.
    pub fn iter(&self) -> impl Iterator<Item = String> {
        topological_sort(&self.reverse_graph)
    }

    /// Returns the nearest configurable nodes directly downstream of `node`, in topological order.
    /// The search stops at each configurable node found (does not look through them).
    pub fn configurable_children_of(&self, node: &str, tree: &ProcessedClockData) -> Vec<String> {
        let mut found: IndexSet<String> = IndexSet::new();
        let mut visited: IndexSet<String> = IndexSet::new();
        let mut queue: Vec<String> = self.users(node).to_vec();
        while let Some(n) = queue.pop() {
            if !visited.insert(n.clone()) {
                continue;
            }
            match tree.try_get_node(&n) {
                Some(inst) if inst.is_configurable() => {
                    found.insert(n);
                }
                _ => {
                    for user in self.users(&n) {
                        queue.push(user.clone());
                    }
                }
            }
        }
        self.iter().filter(|n| found.contains(n.as_str())).collect()
    }
}

fn topological_sort(dep_graph: &IndexMap<String, Vec<String>>) -> impl Iterator<Item = String> {
    let mut sorted = Vec::new();
    let mut dep_graph = dep_graph.clone();
    while !dep_graph.is_empty() {
        dep_graph.retain(|node, deps| {
            deps.retain(|dep| !sorted.contains(dep));

            if deps.is_empty() {
                sorted.push(node.clone());
                false
            } else {
                true
            }
        });
    }

    sorted.into_iter()
}

#[derive(Debug)]
pub(crate) struct ManagementProperties {
    pub name: Ident,
    pub state_ty: Option<TokenStream>,
    pub refcounted: bool,
    pub has_enable: bool,

    /// This clock node is considered always running.
    pub always_on: bool,

    /// This clock node holds a wake lock while it is enabled.
    pub wake_locking: bool,

    pub receiver: Option<TokenStream>,
    pub accessor: Option<TokenStream>,
}

impl ManagementProperties {
    /// Name of the node's current configuration field in the ClockTree struct.
    pub fn field_name(&self) -> Ident {
        self.name.clone()
    }

    pub fn type_name(&self) -> Option<TokenStream> {
        self.state_ty.clone()
    }

    pub fn refcount_field(&self) -> Option<Ident> {
        if self.refcounted {
            Some(format_ident!("{}_refcount", self.name))
        } else {
            None
        }
    }

    pub fn refcount_accessor(&self) -> Option<TokenStream> {
        let receiver = self.receiver.as_ref().into_iter();
        self.refcount_field()
            .map(|field| quote! { clocks.#field #([#receiver as usize])* })
    }

    pub fn has_enable(&self) -> bool {
        self.has_enable
    }

    pub fn always_on(&self) -> bool {
        self.always_on
    }

    pub fn wake_locking(&self) -> bool {
        self.wake_locking
    }

    /// For peripheral clocks, returns a receiver expression (`self`).
    pub fn receiver(&self) -> &[TokenStream] {
        self.receiver.as_slice()
    }

    /// Returns an expression that accesses the node's current configuration field in the ClockTree
    /// struct. This function takes the node's instance as the receiver and uses it to index into
    /// the configuration array.
    pub fn indexed_config_accessor(&self) -> TokenStream {
        let node_field = &self.name;
        let receiver = self.receiver.as_ref().into_iter();
        quote! { clocks.#node_field #([#receiver as usize])* }
    }

    /// Returns an expression that accesses the index's current configuration field in the ClockTree
    /// struct. This function hardcodes the node's actual variant.
    pub fn instance_config_accessor(&self) -> TokenStream {
        let node_field = &self.name;
        let accessor = self.accessor.as_ref().into_iter();
        quote! { self.#node_field #([#accessor])* }
    }
}

/// The range of values an expression or a clock node's output can take.
///
/// Bounds are used to decide where 32-bit arithmetic is enough, and where the generated code has
/// to compute in 64 bits to avoid overflowing. They are conservative: a wider range than the real
/// one only costs a few casts in the generated code, a narrower one would generate code that
/// overflows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Bounds {
    pub min: u64,
    pub max: u64,
}

impl Bounds {
    /// The bounds of a value we know nothing about, other than that it is a `u32`.
    pub const UNKNOWN: Self = Self {
        min: 0,
        max: u32::MAX as u64,
    };

    pub fn exact(value: u64) -> Self {
        Self {
            min: value,
            max: value,
        }
    }

    pub fn new(min: u64, max: u64) -> Self {
        Self { min, max }
    }

    /// Widens `self` to also contain `other`.
    pub fn union(self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    pub fn fits_in_u32(self) -> bool {
        self.max <= u32::MAX as u64
    }

    /// Clamps the bounds to the `u32` range in which frequencies are stored.
    pub fn as_frequency(self) -> Self {
        Self {
            min: self.min.min(u32::MAX as u64),
            max: self.max.min(u32::MAX as u64),
        }
    }

    /// Returns the bounds of `self <op> other`, where `op` is one of the supported arithmetic
    /// operators. Returns `None` for operators that don't produce a number.
    pub fn apply_operator(self, operator: &str, other: Self) -> Option<Self> {
        // Saturate instead of overflowing: a saturated bound is still an upper bound, and it means
        // the generated code is widened, which is what we want for an expression this extreme.
        let bounds = match operator {
            "+" => Self::new(
                self.min.saturating_add(other.min),
                self.max.saturating_add(other.max),
            ),
            "-" => Self::new(
                self.min.saturating_sub(other.max),
                self.max.saturating_sub(other.min),
            ),
            "*" => Self::new(
                self.min.saturating_mul(other.min),
                self.max.saturating_mul(other.max),
            ),
            // A zero divisor panics at runtime, so assume the divisor is at least 1.
            "/" => Self::new(self.min / other.max.max(1), self.max / other.min.max(1)),
            "%" => Self::new(0, self.max.min(other.max.saturating_sub(1))),
            _ => return None,
        };

        Some(bounds)
    }
}

/// Common interface for clock node types.
pub(crate) trait ClockTreeNodeType: Any {
    fn name(&self) -> &str;

    /// Returns the range of frequencies this node can output.
    ///
    /// The default implementation gives up and returns [`Bounds::UNKNOWN`].
    fn output_bounds(
        &self,
        _instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> Bounds {
        Bounds::UNKNOWN
    }

    /// Returns the range (`min`, `max`) that the node's frequency can be adjusted to at runtime,
    /// or `None` if the node is not adjustable.
    fn adjustable_range(&self) -> Option<(u32, u32)> {
        None
    }

    /// Returns which clock nodes' configurations are affected when this node is configured.
    // TODO: pass instance to apply template naming scheme to returned clocks
    // (e.g. FUNCTION_CLOCK -> UART0_FUNCTION_CLOCK)
    fn affected_nodes<'s>(&'s self) -> Vec<&'s str> {
        vec![]
    }

    fn input_clocks(
        &self,
        _instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> Vec<String> {
        vec![]
    }

    /// Returns how the node reaches the clock source it runs on.
    ///
    /// Sleep code needs this to keep a clock running through a sleep: it asks a node for the source
    /// it currently runs on, and keeps that source powered. The default implementation has no
    /// answer, which leaves the node without a getter.
    fn root_source(
        &self,
        _instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> RootSource {
        RootSource::Unknown
    }

    fn always_on(&self) -> bool {
        false
    }
    /// Returns `true` if an `always_on` node counts its consumers.
    fn refcounted(&self) -> bool {
        false
    }
    fn wake_locking(&self) -> bool {
        false
    }
    /// Returns the node's `early_init` property, see [`ClockTreeNodeType::early_init_functions`].
    fn early_init(&self) -> EarlyInit {
        EarlyInit::default()
    }
    /// Returns `true` if the node's `early_init` functions include `request_<node>_early`, so that
    /// another `early_init` node can start it as its source.
    fn has_early_request(&self) -> bool {
        false
    }
    /// Generates the node's `early_init` functions. Only sources, derived sources, and
    /// multiplexers support them.
    fn early_init_functions(
        &self,
        instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> Result<TokenStream> {
        anyhow::bail!(
            "Clock node `{}`: `early_init` is not supported on this node type",
            instance.name_str()
        )
    }
    fn validate_source_data(
        &self,
        instance: &ClockTreeNodeInstance,
        ctx: &ValidationContext<'_>,
    ) -> Result<()>;
    fn is_configurable(&self) -> bool;
    fn config_apply_function(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream;

    fn node_frequency_impl(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
        frequency_receiver: &[TokenStream],
    ) -> TokenStream;

    /// Returns true when `config_frequency` must take an `instance` parameter because its
    /// frequency formula reads a per-instance upstream node's cached frequency.
    fn config_frequency_needs_instance(
        &self,
        _instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> bool {
        false
    }

    /// Returns true when a configurable node's output frequency is a direct alias of a single
    /// upstream node, so a dedicated frequency cache would only duplicate that upstream value.
    fn skips_frequency_cache(
        &self,
        _instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
    ) -> bool {
        false
    }

    fn has_configures(&self) -> bool {
        false
    }

    /// Returns the release of `selector`. The group runs it after the exit.
    ///
    /// `None` means that the node keeps its source.
    fn update_group_release(
        &self,
        instance: &ClockTreeNodeInstance,
        _tree: &ProcessedClockData,
        _selector: TokenStream,
    ) -> Result<Option<TokenStream>> {
        anyhow::bail!(
            "Clock node `{}`: this node type can not be in an update group",
            instance.name_str()
        )
    }

    fn node_source_frequency_impl(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> SourceFrequencySignature {
        let _ = (instance, tree);
        SourceFrequencySignature::Skip
    }

    /// Returns the documentation for the clock configuration, which will be placed on the
    /// `ClockConfig` field.
    fn config_documentation(&self, instance: &ClockTreeNodeInstance) -> Option<String> {
        Some(format!(" `{}` configuration.", instance.name_str()))
    }

    fn validate_configures_expr(
        &self,
        _instance: &ClockTreeNodeInstance,
        _expr: &ConfiguresExpression,
    ) -> Result<()> {
        anyhow::bail!("Configures expressions are not supported")
    }

    fn apply_configuration(
        &self,
        instance: &ClockTreeNodeInstance,
        _expr: &ConfiguresExpression,
        _tree: &ProcessedClockData,
    ) -> TokenStream {
        if instance.is_configurable() {
            unimplemented!();
        } else {
            quote! {}
        }
    }

    fn config_type(&self, instance: &ClockTreeNodeInstance) -> TokenStream;

    fn request_direct_dependencies(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream;
    fn release_direct_dependencies(
        &self,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream;

    /// Generates `property!` branches for the node's configurable parameters.
    ///
    /// `group` is the name of the template group the node belongs to, or an empty string for
    /// standalone nodes. It is needed to reconstruct the names of the generated config types.
    ///
    /// `config_type_stem` is the clock name used in the generated config type (`PARL_IO` + `CLK` →
    /// `ParlIoClkConfig`). For a preset instantiation this is the preset name, not the node name.
    fn property_macro_branches(
        &self,
        _path: &str,
        _group: &str,
        _config_type_stem: &str,
    ) -> TokenStream {
        quote! {}
    }

    /// Optional `#[cfg(...)]` expression that disables this node when false.
    fn rustc_cfg(&self) -> Option<&str> {
        None
    }
}

/// Represents a clock tree item.
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type")]
pub enum ClockTreeItem {
    #[serde(rename = "mux")]
    Multiplexer(Multiplexer),

    #[serde(rename = "source")]
    Source(Source),

    #[serde(rename = "generic")]
    Generic(Generic),

    #[serde(rename = "derived")]
    Derived(DerivedClockSource),
}

impl ClockTreeItem {
    pub(crate) fn name(&self) -> &str {
        match self {
            ClockTreeItem::Multiplexer(mux) => mux.name.as_str(),
            ClockTreeItem::Source(src) => src.name.as_str(),
            ClockTreeItem::Generic(div) => div.name.as_str(),
            ClockTreeItem::Derived(drv) => drv.source_options.name.as_str(),
        }
    }

    pub(crate) fn boxed(&self) -> Box<dyn ClockTreeNodeType> {
        match self {
            ClockTreeItem::Multiplexer(mux) => Box::new(mux.clone()),
            ClockTreeItem::Source(src) => Box::new(src.clone()),
            ClockTreeItem::Generic(div) => Box::new(div.clone()),
            ClockTreeItem::Derived(drv) => Box::new(drv.clone()),
        }
    }

    pub(crate) fn is_configurable(&self) -> bool {
        match self {
            ClockTreeItem::Multiplexer(mux) => mux.is_configurable(),
            ClockTreeItem::Source(src) => src.is_configurable(),
            ClockTreeItem::Generic(div) => div.is_configurable(),
            ClockTreeItem::Derived(drv) => drv.is_configurable(),
        }
    }

    pub(crate) fn property_macro_branches(
        &self,
        path: &str,
        group: &str,
        config_type_stem: &str,
    ) -> TokenStream {
        match self {
            ClockTreeItem::Multiplexer(mux) => {
                mux.property_macro_branches(path, group, config_type_stem)
            }
            ClockTreeItem::Source(src) => {
                src.property_macro_branches(path, group, config_type_stem)
            }
            ClockTreeItem::Generic(div) => {
                div.property_macro_branches(path, group, config_type_stem)
            }
            ClockTreeItem::Derived(drv) => {
                drv.property_macro_branches(path, group, config_type_stem)
            }
        }
    }

    pub(crate) fn set_name(&mut self, name: String) {
        match self {
            ClockTreeItem::Multiplexer(mux) => mux.name = name,
            ClockTreeItem::Source(src) => src.name = name,
            ClockTreeItem::Generic(div) => div.name = name,
            ClockTreeItem::Derived(drv) => drv.source_options.name = name,
        }
    }

    pub(crate) fn set_wake_locking(&mut self, wake_locking: bool) {
        match self {
            ClockTreeItem::Multiplexer(mux) => mux.set_wake_locking(wake_locking),
            ClockTreeItem::Source(src) => src.set_wake_locking(wake_locking),
            ClockTreeItem::Generic(div) => div.set_wake_locking(wake_locking),
            ClockTreeItem::Derived(drv) => drv.source_options.set_wake_locking(wake_locking),
        }
    }

    pub(crate) fn set_always_on(&mut self, always_on: bool) {
        match self {
            ClockTreeItem::Multiplexer(mux) => mux.set_always_on(always_on),
            ClockTreeItem::Source(src) => src.set_always_on(always_on),
            ClockTreeItem::Generic(div) => div.set_always_on(always_on),
            ClockTreeItem::Derived(drv) => drv.source_options.set_always_on(always_on),
        }
    }
}

// Based on https://serde.rs/string-or-struct.html
pub(super) fn list_from_str<'de, D>(deserializer: D) -> Result<Vec<ConfiguresExpression>, D::Error>
where
    D: Deserializer<'de>,
{
    struct ConfigVisitor;

    impl<'de> Visitor<'de> for ConfigVisitor {
        type Value = Vec<ConfiguresExpression>;

        fn expecting(&self, formatter: &mut std::fmt::Formatter) -> std::fmt::Result {
            formatter.write_str("list of strings")
        }

        fn visit_seq<S>(self, list: S) -> Result<Vec<ConfiguresExpression>, S::Error>
        where
            S: SeqAccess<'de>,
        {
            // `SeqAccessDeserializer` is a wrapper that turns a `SeqAccess`
            // into a `Deserializer`, allowing it to be used as the input to T's
            // `Deserialize` implementation. T then deserializes itself using
            // the entries from the map visitor.
            Deserialize::deserialize(de::value::SeqAccessDeserializer::new(list))
        }
    }

    deserializer.deserialize_any(ConfigVisitor)
}

/// Two options:
/// - Multiplexer = variant
/// - Divider = value
#[derive(Debug, Clone)]
pub struct ConfiguresExpression {
    effect: ConfiguresEffect,
    source: String,
}

#[derive(Debug, Clone)]
pub struct ConfiguresEffect {
    node: String,
    property: Option<String>,
    value: ast::RightHandExpression<DefaultTypeSet>,
}

impl ConfiguresExpression {
    pub(crate) fn effect(&self) -> &ConfiguresEffect {
        &self.effect
    }

    pub(crate) fn name(&self, token: Token) -> &str {
        token.source(&self.source)
    }
}

impl<'de> Deserialize<'de> for ConfiguresExpression {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let s = String::deserialize(deserializer)?;
        Ok(Self::from_str(&s).unwrap())
    }
}

impl FromStr for ConfiguresExpression {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let value = somni_parser::parser::parse_expression(s)
            .map_err(|e| format!("Failed to parse expression: {}", e))?;

        let effect = match &value {
            ast::Expression::Assignment {
                left_expr,
                operator: _,
                right_expr,
            } => ConfiguresEffect {
                // NODE = VALUE
                node: if let ast::LeftHandExpression::Name { variable } = left_expr {
                    variable.source(s).to_string()
                } else {
                    return Err(format!("Invalid config expression: {}", s));
                },
                property: None,
                value: right_expr.clone(),
            },
            ast::Expression::Expression {
                expression: ast::RightHandExpression::FunctionCall { name, arguments },
            } if name.source(s) == "configure" => {
                // configure(NODE, property, VALUE)
                if arguments.len() != 3 {
                    return Err(format!("Invalid config expression: {}", s));
                }
                let ast::RightHandExpression::Variable { variable } = &arguments[0] else {
                    return Err(format!(
                        "Node name in configure expression must be an identifier: {s}"
                    ));
                };
                let node = variable.source(s).to_string();

                let ast::RightHandExpression::Variable { variable } = &arguments[1] else {
                    return Err(format!(
                        "Property name in configure expression must be an identifier: {s}"
                    ));
                };
                let property = Some(variable.source(s).to_string());

                ConfiguresEffect {
                    node,
                    property,
                    value: arguments[2].clone(),
                }
            }
            _ => return Err(format!("Invalid config expression: {}", s)),
        };

        Ok(ConfiguresExpression {
            effect,
            source: s.to_string(),
        })
    }
}

fn human_readable_frequency(mut output: u64) -> (u64, &'static str) {
    let units = ["Hz", "kHz", "MHz", "GHz"];

    let mut index = 0;
    while output >= 1000 && index < units.len() {
        output /= 1000;
        index += 1;
    }

    (output, units[index])
}

#[derive(Debug, Default, Clone)]
pub struct ValuesExpression(Vec<ValueFragment>);

impl ValuesExpression {
    /// Returns the range of values the parameter can take.
    fn bounds(&self) -> Bounds {
        let mut bounds = None;
        for fragment in self.0.iter() {
            let fragment = match fragment {
                ValueFragment::FixedFrequency(value) => Bounds::exact(*value as u64),
                ValueFragment::Range(min, max) => Bounds::new(*min as u64, *max as u64),
            };
            bounds = Some(match bounds {
                Some(bounds) => Bounds::union(bounds, fragment),
                None => fragment,
            });
        }

        bounds.unwrap_or(Bounds::UNKNOWN)
    }

    fn as_enum_values(&self) -> Option<Vec<u32>> {
        let frequencies = self
            .0
            .iter()
            .filter_map(|v| match v {
                ValueFragment::FixedFrequency(freq) => Some(*freq),
                _ => None,
            })
            .collect::<Vec<_>>();

        if frequencies.len() == self.0.len() {
            Some(frequencies)
        } else {
            None
        }
    }

    fn as_range(&self) -> Option<(u32, u32)> {
        if let [ValueFragment::Range(min, max)] = self.0.as_slice() {
            Some((*min, *max))
        } else {
            None
        }
    }
}

impl FromStr for ValuesExpression {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let fragments = s
            .split(',')
            .map(|s| s.trim().parse())
            .collect::<Result<Vec<_>, _>>()?;
        Ok(ValuesExpression(fragments))
    }
}

impl<'de> Deserialize<'de> for ValuesExpression {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let s = String::deserialize(deserializer)?;
        FromStr::from_str(&s).map_err(de::Error::custom)
    }
}

#[derive(Debug, Clone, Deserialize)]
pub enum ValueFragment {
    FixedFrequency(u32),
    Range(u32, u32),
}

impl FromStr for ValueFragment {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        fn parse_number(s: &str) -> Result<u32, String> {
            let s = s.replace('_', "");
            let s = s.trim();

            let result = if s.starts_with("0x") {
                u32::from_str_radix(&s[2..], 16)
            } else if s.starts_with("0o") {
                u32::from_str_radix(&s[2..], 8)
            } else if s.starts_with("0b") {
                u32::from_str_radix(&s[2..], 2)
            } else {
                s.parse()
            };

            result.map_err(|e| format!("Failed to parse {s}: {e}"))
        }

        if let Some((start, end_incl)) = s.split_once("..=") {
            let start = parse_number(start)?;
            let end = parse_number(end_incl)?;
            Ok(ValueFragment::Range(start, end))
        } else if let Some((start, end_excl)) = s.split_once("..") {
            let start = parse_number(start)?;
            let end = parse_number(end_excl)?;
            Ok(ValueFragment::Range(start, end - 1))
        } else {
            let value = parse_number(s)?;
            Ok(ValueFragment::FixedFrequency(value))
        }
    }
}

// Asserts that will be run before configuring a node.
//
// Referring to a node by name resolves to its output frequency. `property(NODE)` resolves to the
// node's property value.
#[derive(Debug, Clone, Deserialize)]
pub struct RejectExpression(Expression);
impl RejectExpression {
    fn to_rust<'a>(
        &'a self,
        mut variables: HashMap<&'a str, Operand>,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        let mut patterns = vec![];

        self.0.visit_variables(|var| {
            if !variables.contains_key(var) {
                // Referring to a node by name resolves to its output frequency.
                let node = instance.resolve_node(tree, var);
                let freq_fn = node.frequency_function_name();
                variables.insert(
                    var,
                    Operand::new(quote! { #freq_fn() }, node.output_bounds(tree)),
                );

                // Only run the assert if the referenced nodes have been configured
                let config_field = node.properties.indexed_config_accessor();
                patterns.push(quote! { #config_field.is_some() });
            }
        });

        let reject_expr = self.0.to_rust(variables, instance, tree);

        let message = format!(
            "Invalid `{}` configuration: `{}`",
            instance.name_str(),
            self.0.source.trim()
        );
        let assert_reject = quote! {
            assert!(!(#reject_expr), #message);
        };

        if patterns.is_empty() {
            assert_reject
        } else {
            quote! {
                if #(#patterns)&&* {
                    #assert_reject
                }
            }
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) struct Expression {
    source: String,
    expr: ast::RightHandExpression<DefaultTypeSet>,
}

impl Expression {
    fn lookup(&self, token: Token) -> &str {
        token.source(&self.source)
    }

    fn expr(&self) -> &ast::RightHandExpression<DefaultTypeSet> {
        &self.expr
    }

    fn visit_variables<'s>(&'s self, mut f: impl FnMut(&'s str)) {
        fn visit_variables(
            expr: &ast::RightHandExpression<DefaultTypeSet>,
            f: &mut impl FnMut(Token),
        ) {
            match expr {
                ast::RightHandExpression::Variable { variable } => f(*variable),
                ast::RightHandExpression::Literal { .. } => {}
                ast::RightHandExpression::UnaryOperator { operand, .. } => {
                    visit_variables(operand, f);
                }
                ast::RightHandExpression::BinaryOperator { operands, .. } => {
                    visit_variables(&operands[0], f);
                    visit_variables(&operands[1], f);
                }
                ast::RightHandExpression::FunctionCall { name: _, arguments } => {
                    // This will ensure the user knows the node is referenced in the expression. A
                    // bit of a convention over specification, though.
                    visit_variables(&arguments[0], f);
                }
                _ => unimplemented!("Unsupported expression: {:#?}", expr),
            }
        }

        visit_variables(self.expr(), &mut |token| f(self.lookup(token)))
    }

    fn to_rust(
        &self,
        variables: HashMap<&str, Operand>,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> TokenStream {
        ExprCompiler::new(&variables).compile_expression(self, instance, tree)
    }

    /// Solves the expression at codegen time, with every variable bound to a fixed value.
    ///
    /// Returns `None` if the expression can't be solved, e.g. because it divides by zero or calls
    /// a function.
    fn solve(&self, values: &IndexMap<&str, u64>) -> Option<u64> {
        let mut ctx = somni_expr::Context::new();
        for (name, value) in values.iter() {
            ctx.add_variable(name, *value);
        }

        ctx.evaluate_parsed::<u64>(
            &self.source,
            &ast::Expression::Expression {
                expression: self.expr.clone(),
            },
        )
        .ok()
    }

    /// Returns the range of values the expression can evaluate to.
    ///
    /// The expression is solved at every combination of its variables' extremes. This is more
    /// accurate than propagating bounds through the operators one by one, because a variable that
    /// appears multiple times (like `a` in `SOURCE * a / (N * a + b)`) takes the same value in
    /// every place it appears.
    fn bounds(&self, variables: &IndexMap<&str, Bounds>) -> Bounds {
        // Solving 2^n times is only reasonable for the handful of variables a clock node has.
        if variables.len() > 8 {
            return Bounds::UNKNOWN;
        }

        let mut bounds: Option<Bounds> = None;
        for corner in 0..1u32 << variables.len() {
            let values = variables
                .iter()
                .enumerate()
                .map(|(index, (name, variable))| {
                    let value = if corner & (1 << index) == 0 {
                        variable.min
                    } else {
                        variable.max
                    };
                    (*name, value)
                })
                .collect::<IndexMap<_, _>>();

            if let Some(value) = self.solve(&values) {
                let value = Bounds::exact(value);
                bounds = Some(match bounds {
                    Some(bounds) => bounds.union(value),
                    None => value,
                });
            }
        }

        bounds.unwrap_or(Bounds::UNKNOWN)
    }

    /// Returns the bounds of the expression, looking up the bounds of any variable that isn't
    /// listed in `known` as a clock node's output.
    fn bounds_in_tree<'s>(
        &'s self,
        known: &IndexMap<&'s str, Bounds>,
        instance: &ClockTreeNodeInstance,
        tree: &ProcessedClockData,
    ) -> Bounds {
        let mut variables = known.clone();

        self.visit_variables(|variable| {
            if !variables.contains_key(variable) {
                variables.insert(variable, instance.upstream_bounds(tree, variable));
            }
        });

        self.bounds(&variables)
    }
}

impl<'de> Deserialize<'de> for Expression {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        let s = String::deserialize(deserializer)?;
        match somni_parser::parser::parse_expression::<DefaultTypeSet>(&s) {
            Ok(ast::Expression::Expression { expression }) => Ok(Expression {
                source: s,
                expr: expression,
            }),

            Ok(_) => Err(de::Error::custom("Assignments are not supported")),
            Err(err) => Err(de::Error::custom(format!(
                "Invalid expression: {}",
                MarkInSource(&s, err.location, "Expression error", &err.error)
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn expression(source: &str) -> Expression {
        let ast::Expression::Expression { expression } =
            somni_parser::parser::parse_expression::<DefaultTypeSet>(source).unwrap()
        else {
            unreachable!()
        };

        Expression {
            source: source.to_string(),
            expr: expression,
        }
    }

    #[test]
    fn operator_bounds_are_conservative() {
        let a = Bounds::new(2, 10);
        let b = Bounds::new(3, 4);

        assert_eq!(a.apply_operator("+", b), Some(Bounds::new(5, 14)));
        assert_eq!(a.apply_operator("-", b), Some(Bounds::new(0, 7)));
        assert_eq!(a.apply_operator("*", b), Some(Bounds::new(6, 40)));
        assert_eq!(a.apply_operator("/", b), Some(Bounds::new(0, 3)));
        assert_eq!(a.apply_operator("%", b), Some(Bounds::new(0, 3)));

        // Comparisons don't produce a number.
        assert_eq!(a.apply_operator("<", b), None);
    }

    #[test]
    fn division_by_a_possibly_zero_value_assumes_a_divisor_of_one() {
        let bounds = Bounds::new(0, 100).apply_operator("/", Bounds::new(0, 4));
        assert_eq!(bounds, Some(Bounds::new(0, 100)));
    }

    #[test]
    fn expression_bounds_account_for_repeated_variables() {
        let expr = expression("(sclk * div_a) / (div_num * div_a + div_b)");

        let variables = IndexMap::from_iter([
            ("sclk", Bounds::new(40_000_000, 240_000_000)),
            ("div_num", Bounds::new(2, 256)),
            ("div_a", Bounds::new(1, 63)),
            ("div_b", Bounds::new(0, 63)),
        ]);

        // The largest output is reached at div_num = 2, div_b = 0, for any div_a. Solving the
        // expression keeps div_a consistent between the two places it appears, so the result
        // isn't inflated to sclk * 63.
        assert_eq!(expr.bounds(&variables), Bounds::new(125_391, 120_000_000));
    }
}
