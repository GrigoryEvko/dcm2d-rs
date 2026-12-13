//! The t nodes (task C.1ml): the parameter of a bond on a parametric curve as a scalar g node.
//!
//! # What a t node is in the original
//!
//! Without t nodes, the parameter of a point on a parametric curve (an ellipse, a spline, a parametric curve, or a
//! conic) is a p node (`DCM2_p_node`, refer to [`super::p_node`]): an object of the bond, outside the graph. With t
//! nodes, the parameter is a g node of the type 27 (`T_NODE`) with a `DCM2_scalar_freedom` geometry (+208), which
//! holds the value t. Then the parameter takes part in the graph: the partition, the prune rules, the resolve, the
//! compute, and the numeric solve see it as one more geometry with one freedom.
//!
//! The classes (0x268 bytes or more, all with the g node base):
//!
//! - `DCM2_t_node` (vtable 0xe288f0): the t node of a bond (+528, the `DCM2_h_node` on the curve, whose +80 holds
//!   the t node). `+536` is the t star, `+544` the "value is set" byte, `+560` the parametric end, `+568` the start value
//!   (−1.0 from the constructor), and `+600` the bond of a `DCM2_t_d_node` on the t node.
//! - `DCM2_llt_node` (vtable 0xe29508): a long-lived t node with no bond. The g node of the curve keeps a list of its
//!   long-lived t nodes (+400, `verify_llt_on_g_list`). `DCM2_make_t_curve_length_d_node` (0xaf2340) makes two of
//!   them for a CURVE_LENGTH, and `DCM2_make_t_equal_derivative_d_node` (0xaf4fc0, 0xaf5140) for the equal
//!   derivatives.
//! - `DCM2_ic_t_node`: the t node of an interpolation condition of a spline (`DCM2_ic_node::process_t_interp_g_coi`,
//!   0x620fa0).
//! - `DCM2_t_of_p_node`: the t node of an application p node (`DCM2_g_node::process_p_nodes`, 0xb13480, and the
//!   static `make_t_node`, 0xaf6d10).
//!
//! The constructors write the g node type 27 and leave the node out of the counts. `DCM2_t_node::initialise`
//! (0xb02580) and `DCM2_t_node::activate` (0xafefb0) add one to the global data count +148 (a fixed t node, +140 not 0)
//! or +152 (a free t node). `DCM2_t_node::erase` (0xb02470) takes it away again. A t node with a bond gets a t star
//! in `activate` (`construct_t_star`, 0xafed40): one `DCM2_t_star` (a `DCM2_star_node`, vtable 0xdd81f8, with the bond
//! at +552) and three `DCM2_t_star_d_node` (a `DCM2_star_d_node` of the type `T_VALUE`, vtable 0xe2c678), one on the
//! curve (slot 377 of the t node), one on the other g node of the bond (slot 372, `other_g_node`), and one on the t
//! node. Thus the bond of the curve and the point becomes a star of three nodes, as a MIDPOINT does in
//! [`super::star`].
//!
//! A `DCM2_t_d_node` (vtable 0xe23848) is a d node with its two bonds on two t nodes, the curve at +312, and a third
//! bond on the curve at +304 (a `DCM2_hx_node` in the list +432 of the curve). The CURVE_LENGTH of a curve with t
//! nodes is a `DCM2_t_d_node` (vtable 0xe22dc0) between its two long-lived t nodes.
//!
//! # When the original uses t nodes
//!
//! `DCM2_idimension_system::use_t_nodes()` (0xaf7ca0) is true if the manager globals byte +16 is set or if the global
//! data has a t node (the counts +148 and +152). Only two writers set the byte: the backdoor `DCM2_set_use_t_nodes(ds,
//! 1)` (0x2b2ea0, `set_create_t_nodes`, 0x5a6800), and `consider_t_nodes` (0xaf7ba0) of `initialise_nodes` with option
//! 1038100 or the object +3280 and a model of `model_supported_for_foa` (0x535ae0). The second writer also sets the
//! byte +17, and `switch_off_temp_t_nodes` (0xaf7c60) of `tidy_up` clears the two bytes again.
//!
//! The byte has two kinds of readers. The first kind is the gate of the type classes,
//! `DCM2_manager_globals::use_type_classes` (0x62fa30 with its inline callers): the byte, option 1038100, or option
//! 10510 above 0 ([`System::use_type_classes`]). The second kind reads `use_t_nodes` and selects the t node path: a t
//! node in the place of a p node (`DCM2_h_node::make_fixed_parameter`, 0x85a5a0), the t node forms of `add_d`, the
//! t node rules of `prune_overconstrained`, and the t node branches of the resolve and of the numeric solve.
//!
//! # How the port fits them
//!
//! A t node is a [`super::nodes::GNode`] with the type 27, as the original has it: the same arena, the same lists,
//! and the same bonds. The data of the subclasses (+528 and after) goes into one optional field of the g node, as the
//! hub of a PGM loop dimension and the star nodes do. The t star is a star g node of [`super::star`] with its own
//! kind, and the t star d nodes and the `DCM2_t_d_node` are d nodes with an optional field of their class data. Thus
//! each walk of the port that knows the g nodes, the d nodes, and the bonds also walks the t nodes, and no second
//! graph exists.
//!
//! # What the port has
//!
//! The byte +16 has its two kinds of readers: [`System::use_t_nodes`] and [`System::use_type_classes`].
//!
//! The data: [`TNodeData`] in [`GNode::t_node`] (the fields +528 thru +624 and the scalar value of the geometry), the
//! t node of a bond in [`super::nodes::Bond::t_node`] (+80), the class of a t d node in [`DNode::t_d`], and the llt
//! list of a curve in [`GNode::llt_nodes`] (+400).
//!
//! The paths (the submodules `create` and `lifecycle`):
//!
//! - The llt nodes, and the t forms of `add_d`: the CURVE_LENGTH (`DCM2_make_t_curve_length_d_node`, 0xaf2340) and
//!   the equal derivatives on one curve and on two geometries (0xaf4fc0, 0xaf5140), with the start values of the llt
//!   nodes (`initialise_value_from_td`, 0xaff200).
//! - The t forms of `DCM_parameter_node_at_end` and of `DCM_parameter_node` of a t d node: the llt node becomes an
//!   external node with the application pointer of the parameter node (`make_external`, 0xafec70).
//! - The initialise of a t node (0xb02580) with its count in the global data, the initialise for the resolve of its
//!   scalar freedom, and its clean up (an llt node stays).
//! - The activate of a `DCM2_t_curve_length_d_node` (0xaf1fd0): the tcl star (a star g node of the kind
//!   [`super::star::StarKind::TCurveLength`]) with its three star d nodes of the type 25, and the prune of the d node.
//! - The alignment of a `DCM2_t_equal_derivative_d_node` (0xaf59a0) with `current_alignment` (0xaf56f0).
//! - The t stack of the partition walk (`DCM2_t_node::associated`, 0x6a27d0, and `DCM2_t_d_node::associated`,
//!   0x6a9350), and the curve of a t d node end as the geometry of its help object.
//! - The walks of the rules of the equal t values of `DCM2_make_t_node_implications` (0xb0fb60, the submodules
//!   `implications`, `imply_equal_t`, and `occ`): each rule reads the bonds, the classes, and the t nodes as the
//!   original does. `make_equal_t_value` makes the t value g nodes ([`super::value_nodes`]), and each call that makes
//!   a constraint is a named stop.
//! - The satisfied test of a t star d node (`DCM2_t_star::satisfied`, 0xb2d7f0) and of an `EQUAL_T` d node.
//! - Task C.1pr: the prune in parallel with a DEPENDENCE (the submodule `parallel`), the ic t node of a `G_COI`
//!   condition (the submodule `interp`), the t node steps of `not_resolvable` (the submodule `subdiagram`), the clean
//!   up and the erase of a t node with a bond, and the t stars of `DCM2_d_node::prune` (0x4145f0).
//!
//! Each other function of the original that makes a t node, or that acts only on t nodes, is a named stop with its
//! name and address (`t_node_stop` and `System::stop_with_t_nodes`), at the first point where the path of the
//! original changes: the t node of a bond (`make_fixed_parameter` and `make_t_node`, 0xafd100), its t star
//! (`construct_t_star`, 0xafed40), the ted stars (0xaf70b0), the implications of the equal t values, the subdiagram
//! with t nodes, the output and the erase of a t node, and the C functions on a parameter node that is a t node.
//!
//! # What is better structured than the original
//!
//! - The original has four C++ classes of t nodes, each with about 60 overrides of the g node vtable. The port keeps
//!   one g node type with one optional box of data: the few slots that differ (the initialise, the associated walk,
//!   the clean up) are explicit branches at their callers, and each other walk sees a t node as one more g node.
//! - The test of slot 375 (`value_from_h`) comes from the two optional bonds (+528 and +600), not from a virtual call.
//! - The class of a t d node is the enum [`TDKind`] in place of three vtables, and the curve of the d node is the
//!   third geometry of the d node, as for the other d nodes with an hx node.
//! - The tcl star uses the star g node of the midpoint star (`new_star_g_node`) with its own kind: no second star
//!   class.

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

mod create;
mod fixed_parameter;
mod implications;
mod imply_equal_t;
mod interp;
mod lifecycle;
mod occ;
mod parallel;
mod subdiagram;
mod ted;

pub use ted::{TedDNodeClass, value_type_of};

/// The task of the t nodes, for the texts of the named stops.
pub const TASK: &str = "C.1ml";

/// The class of a t node: the vtable that its constructor writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TNodeKind {
    /// `DCM2_t_node` (0x268 bytes, vtable 0xe288f0): the t node of a bond on a curve
    Bond,
    /// `DCM2_llt_node` (0x278 bytes, vtable 0xe29508): a long-lived t node with no bond, on a curve
    LongLived,
    /// `DCM2_ic_t_node` (0x270 bytes, vtable 0xe2a120): the t node of the COINCIDENT bond of a `G_COI` interpolation
    /// condition of a spline (`process_t_interp_g_coi`, 0x620fa0). Its value is the parameter of the condition.
    Interp,
}

/// The data of a t node: the fields +528 thru +624 of `DCM2_t_node` and `DCM2_llt_node`, and the value of its
/// geometry, a `DCM2_scalar_freedom` (0x88 bytes, constructor 0x59a3b0) of the type 27.
///
/// The constructors (0xafea90, 0xb01160) write −1.0 into +568 and 0 into the other fields. The port keeps the fields
/// that a ported function reads or writes.
#[derive(Clone, Debug)]
pub struct TNodeData {
    /// The class of the node
    pub kind: TNodeKind,
    /// The bond (+528) of a `DCM2_t_node`: the bond on the curve whose +80 holds this node. `None` for an llt node.
    pub bond: Option<Id<Bond>>,
    /// The t star (+536): `construct_t_star` (0xafed40) of `activate` makes it. `None` until then.
    pub star: Option<Id<GNode>>,
    /// The curve of an llt node (slot 377, `DCM2_llt_node::parametric`, 0xafdc40): the owner of the llt list of the
    /// curve (+400) that holds the node of +624. `None` for a `DCM2_t_node`.
    pub curve: Option<Id<GNode>>,
    /// The bond of a t d node on this node (+600): the constructors of `DCM2_t_d_node` (0xaf2550, 0xaf2720) write it
    /// for a t node whose value does not come from its own bond (slot 375). `None` until then.
    pub t_d_bond: Option<Id<Bond>>,
    /// The byte +544: the start value of the geometry is set (`initialise_value_from_td`, 0xaff200, writes 1).
    /// `DCM2_t_node::initialise` (0xb02580) writes 0.
    pub value_set: bool,
    /// The parametric end (+560): `DCM2_t_node::set_parametric_end` (0xaff540) of `make_fixed_parameter` writes it.
    /// The constructors write 0.
    pub parametric_end: i32,
    /// The start value (+568): −1.0 from the constructors
    pub start_value: f64,
    /// The byte +584: the node is the defined parameter of an interpolation condition (the ic node goes to +592). Only
    /// `DCM2_ic_node::process_interp_dependent` (0x627ab0) writes 1, for a point whose bond has a defined parameter
    /// (`has_defined_parameter`), a path that the port stops at. The constructors, `init_common` (0xafec00), and
    /// `clean_up` (0xb026b0) write 0. `t_node_prune_in_parallel_with_dependence` (0xb144b0) and `prune_over_rigid`
    /// (0xb008a0) read it.
    pub interp_parameter: bool,
    /// The interpolation condition (+592, a `DCM2_ic_node`): the spline and the index of the condition. The writers
    /// are `process_interp_dependent` (0x627ab0, with the byte +584) and the constructor of a `DCM2_ic_t_node`
    /// (0xb04040), two paths that the port stops at. `not_resolvable` (0xab9bb0) reads it.
    pub interp_condition: Option<(Id<GNode>, usize)>,
    /// The parameter of the condition at the constructor of a `DCM2_ic_t_node` (+616). `update_frozen_value`
    /// (0xb01530) compares it. 0.0 for the other classes.
    pub interp_start: f64,
    /// The start value of the scalar freedom (+56 of the geometry). The constructor writes 0.
    pub start: f64,
    /// The five transforms of the scalar freedom (+64 thru +96), refer to [`crate::model::scalar_freedom`]. The
    /// constructor writes 0.
    pub transforms: [f64; 5],
    /// The byte +128 of the scalar freedom (`undo_for_dynamic`): the constructor writes the dword 1
    pub undo_for_dynamic: bool,
    /// The byte +616 of an llt node (`set_long_lived_internal`, slot 370, 0xb04a50): the constructor writes 1, and
    /// `make_external` (0xafec70) writes 0. A `DCM2_t_node` has no such byte (its slot 370, 0xb04980, is empty).
    pub long_lived_internal: bool,
}

impl TNodeData {
    /// The data of a new t node of the class `kind`: the writes of the constructors. O(1).
    #[must_use]
    pub const fn new(kind: TNodeKind) -> Self {
        Self {
            kind,
            bond: None,
            star: None,
            curve: None,
            t_d_bond: None,
            value_set: false,
            parametric_end: 0,
            start_value: -1.0,
            interp_parameter: false,
            interp_condition: None,
            interp_start: 0.0,
            start: 0.0,
            transforms: [0.0; 5],
            undo_for_dynamic: true,
            long_lived_internal: matches!(kind, TNodeKind::LongLived),
        }
    }

    /// Slot 375 (`DCM2_t_node::value_from_h`, 0xafda50): `true` if the node has a bond (+528) and no bond of a t d
    /// node (+600). An llt node gives `false`. O(1).
    #[must_use]
    pub const fn value_from_h(&self) -> bool {
        self.t_d_bond.is_none() && self.bond.is_some()
    }
}

/// The class of a t d node: the vtable that its constructor writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TDKind {
    /// `DCM2_t_curve_length_d_node` (vtable 0xe22dc0) of `DCM2_make_t_curve_length_d_node` (0xaf2340)
    CurveLength,
    /// `DCM2_t_equal_derivative_d_node` (vtable 0xe263c0) of `DCM2_make_t_equal_derivative_d_node` (0xaf4fc0,
    /// 0xaf5140). The function writes +328 = 1 and +336 = null.
    EqualDerivative,
}

/// The fields of a `DCM2_t_d_node` (0x150 bytes, constructors 0xaf2550 and 0xaf2720) after the d node base. The curve
/// (+312) and its hx node (+304) are in [`DNode::extra`], and the dimension data (+320) is the data of the d node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct TDNodeClass {
    /// The class of the d node
    pub kind: TDKind,
    /// The tcl star (+328) of a `DCM2_t_curve_length_d_node`: its `activate` (0xaf1fd0) makes it. The constructor
    /// writes null.
    pub tcl_star: Option<Id<GNode>>,
}

/// The fields of a `DCM2_application_equal_t_node` (0x140 bytes, vtable 0xe26e48, constructor 0xaf7860) after the d
/// node base: the EQUAL_T (72) of `DCM_add_dp` between two t parameter nodes. The two ends are the t nodes of the
/// bonds (`tact`, 0xaf7930, and `toth`, 0xaf7950).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct AppEqualT {
    /// The byte +312: `initialise` (0xaf79c0) writes 1 if the two t nodes are fixed. The constructor writes 0.
    pub both_fixed: bool,
    /// The byte +313: `initialise` writes 1 if the two fixed t nodes have different values, else 0. The constructor
    /// writes 0.
    pub values_differ: bool,
}

/// The d node types that `model_supported_for_foa` (0x535ae0) accepts: the mask 0x2F7 for the types 0 thru 9, and
/// the mask 0x10000000000C4FFF for the types 12 thru 72. O(1).
const fn foa_supported_d_type(kind: i32) -> bool {
    match kind {
        0..=9 => (0x2F7_u64 >> kind) & 1 != 0,
        12..=72 => (0x1000_0000_000C_4FFF_u64 >> (kind - 12)) & 1 != 0,
        _ => false,
    }
}

/// Stop with the name and the address of a function of the original that makes or reads t nodes, which the port does
/// not have yet.
///
/// # Panics
///
/// Always.
#[track_caller]
pub(crate) fn t_node_stop(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) with t nodes has no port (task {TASK})")
}

impl<F: Application> System<F> {
    /// The manager globals byte +16 (`set_create_t_nodes`, 0x5a6800): the backdoor `DCM2_set_use_t_nodes(ds, 1)`
    /// sets it. O(1).
    #[must_use]
    pub const fn create_t_nodes(&self) -> bool {
        self.globals.backdoor.create_t_nodes
    }

    /// `DCM2_idimension_system::use_t_nodes()` (0xaf7ca0) of the partition `p`: the manager globals byte +16, or a sum
    /// of the two t node counts of the global data (+148 and +152) that is more than 0. O(1).
    #[must_use]
    pub fn use_t_nodes(&self, p: Id<Partition>) -> bool {
        self.create_t_nodes() || self.partitions[p].global_data.t_nodes > 0
    }

    /// `DCM2_idimension_system::consider_t_nodes()` (0xaf7ba0) of the partition `p` in `initialise_nodes` (0x640540),
    /// after the initialise of the lists. O(1), plus [`Self::model_supported_for_foa`].
    ///
    /// With no t node in the global data (+148 + +152 is 0 or less) and the manager globals byte +16 clear: if the
    /// object +3280 (null in the port) exists or option 1038100 is on, `model_supported_for_foa(true)` (0x535ae0)
    /// decides. With the result `true`, `set_create_t_nodes(1)` and `set_temp_create_t_nodes(1)` switch on the t
    /// nodes for this solve, and `tidy_up` switches them off again. Measured with `gdb` in the feat session of the
    /// seed 2444 (option 1038100): 63 calls of `model_supported_for_foa`, and 49 calls of
    /// `set_temp_create_t_nodes(1)` from this function.
    ///
    /// Thus a model that [`Self::model_supported_for_foa`] refuses keeps the path with no t node, and the other models
    /// go to the t node path for this solve.
    pub(crate) fn consider_t_nodes(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.t_nodes > 0 || self.create_t_nodes() {
            return;
        }
        if self.globals.options.flag(crate::options::keys::X2D_BEHAVIOUR) && self.model_supported_for_foa(p, true) {
            let flags = &mut self.globals.backdoor;
            flags.create_t_nodes = true;
            flags.t_nodes_used = true;
            flags.temp_create_t_nodes = true;
        }
    }

    /// Stop at `apply_necessary_move_transforms` (0x702060) or `reset_necessary_move_transforms` (0x7025b0) of the
    /// partition `p`, which the t node paths of `seek_numerical` and `disconnector_s_index` call. The two functions act
    /// only with the last command (+2800) 4 or 7 (a move) and model changes (+2664) with a count (+24) more than 0.
    /// Else they do nothing (the apply gives `true`). O(1).
    ///
    /// # Panics
    ///
    /// If the two functions act: `stack_necessary_moves` (0x6fef70) and the move transforms of its flagged nodes have
    /// no port.
    #[track_caller]
    pub(crate) fn necessary_move_transforms_gate(&self, p: Id<Partition>, what: &str, address: u32) {
        let partition = &self.partitions[p];
        let moving = matches!(partition.last_command, 4 | 7);
        if moving && partition.model_changes.as_ref().is_some_and(|c| !c.nodes.is_empty()) {
            t_node_stop(
                &format!("the necessary move transforms (0x702060, stack_necessary_moves) of {what}"),
                address,
            );
        }
    }

    /// `DCM2_idimension_system::switch_off_temp_t_nodes()` (0xaf7c60) of `tidy_up`, `internal_tidy_up`, and
    /// `clean_up_abort`: with the manager globals byte +17, `set_create_t_nodes(0)` and `set_temp_create_t_nodes(0)`.
    /// O(1).
    pub(crate) fn switch_off_temp_t_nodes(&mut self) {
        let flags = &mut self.globals.backdoor;
        if flags.temp_create_t_nodes {
            flags.create_t_nodes = false;
            flags.temp_create_t_nodes = false;
        }
    }

    /// `DCM2_idimension_system::model_supported_for_foa(a1)` (0x535ae0) of the partition `p`: `true` if the first
    /// order analysis (and thus the temporary t nodes) supports each node of the partition. `consider_t_nodes` gives
    /// `a1` true, and the first-order test (`DCM2_idimension_system::test_fo_generation`, 0x5398f0) gives false.
    /// O(n + m + e) in the g nodes with the members of their sets, the d nodes, and the e nodes.
    ///
    /// 1. Each node of `unknown_list` (+56), from the head: a copy node (slot 304, `a_copy_g_node`) or a node that
    ///    `supported_gnode(g, false, a1)` (0x535610, refer to `supported_g_node`) refuses gives `false`. A set
    ///    (the type bits 0x4000380 at +28) gets the same test on each node of its member list (slot 228, then
    ///    `glist`, +536).
    /// 2. Each d node of `dimension_list` (+104), from the head, that is an equal derivative d node (slot 242), or
    ///    that is not of the type 17 and not between rigid nodes (slot 147, `between_rigid(false)`), must have one of
    ///    the types 0 thru 2, 4 thru 7, 9, 12 thru 23, 26, 30, 31, or 72 (the masks 0x2F7 and 0x10000000000C4FFF).
    /// 3. An inequality e node of the e node list (+184, slot 160) gives `false`.
    ///
    /// The `DCM2_apply_transforms` object of the original (the state 0) changes no value that the tests read.
    #[must_use]
    pub fn model_supported_for_foa(&self, p: Id<Partition>, a1: bool) -> bool {
        const SET_BITS: u32 = 0x400_0380;
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.g_nodes[g].copy_of.is_some() || !self.supported_g_node(g, false, a1) {
                return false;
            }
            if self.geometry(g).type_bit & SET_BITS != 0 {
                let members = self.set_members_list(g);
                for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    if self.g_nodes[m].copy_of.is_some() || !self.supported_g_node(m, false, a1) {
                        return false;
                    }
                }
            }
        }
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            let kind = self.d_nodes[d].kind.0;
            let tested = self.d_nodes[d].equal_derivative.is_some() || (kind != 17 && !self.foa_between_rigid(d));
            if tested && !foa_supported_d_type(kind) {
                return false;
            }
        }
        if let Some(equations) = self.partitions[p].equations {
            if nodes_of(&self.e_nodes, &self.e_lists, equations)
                .into_iter()
                .any(|e| self.e_nodes[e].class.inequality())
            {
                return false;
            }
        }
        true
    }

    /// Slot 147 of a d node with the argument `false`: `DCM2_star_d_node::between_rigid` (0x9cbfe0) for a star d node
    /// (the three nodes of the star are `unmovable(false)`, or the three are in one rigid set), else the base function
    /// ([`Self::d_between_rigid`]). O(1).
    pub(crate) fn foa_between_rigid(&self, d: Id<DNode>) -> bool {
        if self.star_of_d(d).is_none() {
            return self.d_between_rigid(d, false);
        }
        let (a, b) = self.star_other_two_nodes(d);
        let own = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        if self.unmovable(own) && self.unmovable(a) && self.unmovable(b) {
            return true;
        }
        let rigid_set = |g: Id<GNode>| self.my_set(g).filter(|&set| self.geometry(set).kind.0 == 10);
        rigid_set(own).is_some_and(|set| rigid_set(a) == Some(set) && rigid_set(b) == Some(set))
    }

    /// The static `supported_gnode(g, a2, a3)` (0x535610) of `model_supported_for_foa` (a2 `false`) and of
    /// `resolved_model_supported_for_foa` (a2 `true`, a3 `false`). O(b) in the bonds of `g`.
    ///
    /// - An ellipse (the type 3) needs L ≤ the major radius and L ≤ the minor radius (slots 57 and 58 with `true`),
    ///   with L the linear resolution (manager globals +88). Each compare is `comisd` with `jbe`.
    /// - The types 22 and 24 give `false`, and the type 23 gives `a2`.
    /// - A t node (the type 27) gives `true` (slot 279, `t_node`, is not null).
    /// - A spline (the type 5) gives `a3` or not `regenerating_depending_on_regenerating` (0x535370,
    ///   [`Self::regenerating_depending_on_regenerating`]).
    /// - A parametric curve or a conic (the types 4 and 6) refer to [`Self::supported_regenerated_curve`].
    /// - Each other type gives `true`.
    pub(crate) fn supported_g_node(&self, g: Id<GNode>, a2: bool, a3: bool) -> bool {
        match self.geometry(g).kind.0 {
            3 => {
                let view = self.bond_globals().view;
                let geometry = self.quiet_geometry(g);
                let linear = self.globals.resolutions.linear;
                // `comisd L, a` with `ja` to the result 0, then `comisd L, b` with `setbe`.
                crate::branch::jbe(linear, geometry.ellipse_major_radius(&view, true))
                    && crate::branch::jbe(linear, geometry.ellipse_minor_radius(&view, true))
            }
            4 | 6 => self.supported_regenerated_curve(g, a3),
            5 => a3 || !self.regenerating_depending_on_regenerating(g),
            22 | 24 => false,
            23 => a2,
            _ => true,
        }
    }

    /// Slot 377 (`parametric`) of the t node `t`: the curve of the node. O(1).
    ///
    /// `DCM2_t_node::parametric` (0xafdb80) gives the g node of the bond (+528). The fields +552 and +608 of a node
    /// with no bond belong to classes that the port does not make. `DCM2_llt_node::parametric` (0xafdc40) gives the
    /// owner of its llt list: its curve. `None` for a g node that is not a t node.
    #[must_use]
    pub fn t_parametric(&self, t: Id<GNode>) -> Option<Id<GNode>> {
        let data = self.g_nodes[t].t_node.as_deref()?;
        match data.kind {
            TNodeKind::LongLived => data.curve,
            TNodeKind::Bond | TNodeKind::Interp => data.bond.map(|h| self.bonds[h].g_node),
        }
    }

    /// Stop if the partition `p` uses t nodes: the t node path of the function `what` (at `address`) has no port.
    ///
    /// # Panics
    ///
    /// If [`Self::use_t_nodes`] is true for `p`.
    #[track_caller]
    pub(crate) fn stop_with_t_nodes(&self, p: Id<Partition>, what: &str, address: u32) {
        if self.use_t_nodes(p) {
            t_node_stop(what, address);
        }
    }

    /// `DCM2_imply_more_from_t_nodes(system)` (0xb0f300) of the partition `p`, at the decompiled line 1467 of
    /// `prune_overconstrained`. The result is `true` if a rule changed the graph. O(n) in the nodes of `unknown_list`.
    ///
    /// Without `use_t_nodes` the result is `false`. Else:
    ///
    /// 1. `DCM2_imply_from_offset_t_nodes` (0xb13140) acts only with an offset curve (the global data count +36).
    /// 2. `DCM2_equal_t_occ::imply_from_equal_derivatives()` (0xb0efa0): with a node in `unknown_list`, the list form
    ///    (0xb0eef0) walks the nodes. A circle gets `merge_equal_curvatures` (0xb078d0), which reads only its bonds
    ///    of the type 75 (`T_CURVATURE`), and a point gets `imply_equal_direction_on_singular_tangents` (0xb0e9d0),
    ///    which reads only the COINCIDENT bonds with a t node at the other end (+80). A set gets the same walk of
    ///    its members. Then the walk of the t nodes (slot 281) of `unknown_list`.
    ///
    /// Thus with no offset curve, no step acts, and the result is `false`. The `T_CURVATURE` d nodes come only from
    /// the t node form of the equal derivatives (`DCM2_make_t_equal_derivative_d_node`).
    ///
    /// # Panics
    ///
    /// With `use_t_nodes`, for an offset curve in the partition (`DCM2_imply_from_offset_t_nodes` has no port), for a
    /// value g node in the unknown list, and for the panics of [`Self::imply_equal_derivatives_of_list`].
    pub(crate) fn imply_more_from_t_nodes(&self, p: Id<Partition>) -> bool {
        if !self.use_t_nodes(p) {
            return false;
        }
        if self.partitions[p].global_data.offsets > 0 {
            t_node_stop(
                "DCM2_imply_from_offset_t_nodes of DCM2_imply_more_from_t_nodes",
                0xb1_3140,
            );
        }
        // `DCM2_equal_t_occ::imply_from_equal_derivatives()` (0xb0efa0): an empty `unknown_list` gives `false`. The
        // point branch of the list form reads the t values of the t nodes (`my_t_value`), and the walk of the value g
        // nodes (slot 281, the slots 372 thru 374) follows the list form: with a value g node in the list, these walks
        // have no port.
        let unknown = self.partitions[p].unknown;
        if nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .any(|g| self.g_nodes[g].value_node.is_some())
        {
            t_node_stop(
                "DCM2_equal_t_occ::imply_from_equal_derivatives with a value g node (verify, prune, and \
                 imply_equivalences of the value g nodes)",
                0xb0_efa0,
            );
        }
        self.imply_equal_derivatives_of_list(unknown)
    }

    /// `DCM2_equal_t_occ::imply_from_equal_derivatives(list)` (0xb0eef0): the walk of the nodes of `list` from the head.
    /// O(n + b) in the nodes and their bonds.
    ///
    /// - A circle (the types 2 and 12) gets `merge_equal_curvatures` (0xb078d0): the walk of its active bonds (the
    ///   first +16 bonds, from the head) with a d node of the type 75 (`T_CURVATURE`). The second such bond merges the
    ///   scalar value g nodes at the other ends and prunes the d nodes.
    /// - A point (the type 0) gets `imply_equal_direction_on_singular_tangents` (0xb0e9d0) of its class. That walk
    ///   needs the t value g node (`my_t_value`) of a t node at the other end of a COINCIDENT. The caller stops for a
    ///   value g node in the unknown list (the list of each t value g node), thus the walk does nothing here.
    /// - Each other node with a member list (slot 26, a set) gets the same walk of the list.
    ///
    /// # Panics
    ///
    /// For a circle with two active `T_CURVATURE` bonds: the merge of their value g nodes has no port.
    fn imply_equal_derivatives_of_list(&self, list: Id<crate::model::list::NodeList<GNode>>) -> bool {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            match self.geometry(g).kind.0 {
                2 | 12 => {
                    let curvatures = self
                        .active_bonds(g)
                        .into_iter()
                        .filter(|&h| {
                            self.d_nodes[self.bonds[h].d_node].kind == crate::model::kinds::ConstraintKind::T_CURVATURE
                        })
                        .count();
                    if curvatures > 1 {
                        t_node_stop(
                            "DCM2_equal_t_occ::merge_equal_curvatures (the merge of two value g nodes)",
                            0xb0_78d0,
                        );
                    }
                }
                0 => {}
                _ => {
                    if self.g_nodes[g].app_set.is_some() {
                        self.imply_equal_derivatives_of_list(self.set_members_list(g));
                    }
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// The system with the point 1 in one partition, and the id of that partition.
    fn system_with_partition() -> (System<TestApp>, Id<Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let p = s.partition_of(g);
        (s, p)
    }

    #[test]
    fn the_byte_or_a_t_node_count_gives_use_t_nodes() {
        let (mut s, p) = system_with_partition();
        assert!(!s.use_t_nodes(p));
        s.globals.backdoor.create_t_nodes = true;
        assert!(s.use_t_nodes(p));
        s.globals.backdoor.create_t_nodes = false;
        s.partitions[p].global_data.t_nodes = 1;
        assert!(s.use_t_nodes(p));
    }

    #[test]
    fn the_first_order_analysis_supports_the_types_of_the_two_masks() {
        let supported: Vec<i32> = (-1..80).filter(|&k| foa_supported_d_type(k)).collect();
        let mut expected = vec![0, 1, 2, 4, 5, 6, 7, 9];
        expected.extend(12..=23);
        expected.extend([26, 30, 31, 72]);
        assert_eq!(supported, expected);
    }

    #[test]
    fn option_1038100_switches_on_the_temporary_t_nodes_until_the_switch_off() {
        let (mut s, p) = system_with_partition();
        s.consider_t_nodes(p);
        assert!(!s.create_t_nodes());
        let _ = s
            .globals
            .options
            .set_key(crate::options::keys::X2D_BEHAVIOUR, 1, || false);
        assert!(s.model_supported_for_foa(p, true));
        s.consider_t_nodes(p);
        let flags = &s.globals.backdoor;
        assert!(flags.create_t_nodes && flags.temp_create_t_nodes && flags.t_nodes_used);
        s.switch_off_temp_t_nodes();
        let flags = &s.globals.backdoor;
        assert!(!flags.create_t_nodes && !flags.temp_create_t_nodes && flags.t_nodes_used);
    }

    #[test]
    fn the_switch_off_keeps_the_t_nodes_of_the_backdoor() {
        let (mut s, _) = system_with_partition();
        s.globals.backdoor.create_t_nodes = true;
        s.switch_off_temp_t_nodes();
        assert!(s.create_t_nodes());
    }

    #[test]
    fn an_ellipse_with_a_minor_radius_less_than_the_resolution_is_not_supported() {
        // A new geometry goes into the main partition, thus each ellipse gets its own system.
        let supported = |minor: f64| {
            let mut app = TestApp::default();
            app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, minor));
            let mut s = System::new(app, 1.0e-8, 1000.0);
            let g = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
            s.model_supported_for_foa(s.partition_of(g), true)
        };
        assert!(!supported(1.0e-12));
        assert!(supported(2.0));
    }

    #[test]
    fn a_node_with_no_type_class_has_no_dependents() {
        let (s, p) = system_with_partition();
        let g = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)[0];
        assert!(s.stack_dependents(g).is_empty());
    }

    #[test]
    fn the_stop_names_the_function_and_the_address() {
        let (mut s, p) = system_with_partition();
        s.stop_with_t_nodes(p, "nothing", 0x1);
        s.globals.backdoor.create_t_nodes = true;
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.stop_with_t_nodes(p, "DCM2_example", 0xabc);
        }))
        .expect_err("a stop");
        let text = stop.downcast_ref::<String>().expect("a text");
        assert_eq!(text, "DCM2_example (0xabc) with t nodes has no port (task C.1ml)");
    }
}
