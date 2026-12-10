//! The p nodes: `DCM2_p_node` (0x108 bytes, constructor 0x856ec0, vtable 0xe0c8c8), the parameter of the help point of
//! a d node on a curve (notes section 47), and the d node `DCM_EQUAL_PARAMETER` (17) between two p nodes.
//!
//! The library makes a p node only in two conditions:
//!
//! - `parameter_node(app, g, d)` (0x8577a0): the geometry `g` has the alias 3 (`DCM2_combination_ok_for_p_node`,
//!   0x856090). The alias 3 identifies an ellipse, a parametric curve, a spline, a conic, or an offset curve.
//! - `parameter_node(app, d, end)` (0x857c60): the dimension data of `d` is single-geometry dimension data (slot 48,
//!   `single_geometry`). `DCM2_d_node::new_dd_from_hps` (0x405580) makes such data for a d node with one geometry two
//!   times, or for a `DCM_CURVE_LENGTH` with one geometry.
//!
//! The oracle measured that `DCM_parameter_node` and `DCM_parameter_node_at_end` give null, with no callback, on a
//! circle, on a line, and at the ends of a d node between two geometries.
//!
//! COMSOL calls `status(p_node *)` on each new p node with no null test (`CGParameter::addRemoveDcmEntities`, BCH
//! 0x7fdc0), and the manager (0x692990) reads the node. Thus COMSOL makes p nodes only on curves.
//!
//! # The object
//!
//! A p node is a `DCM2_s_node`: the list fields (+8, +16, +24), the global data (+56), the manager globals (+64), and
//! the internal statuses (+72 to +88). The list is the p node list of its g node (g node +184): a new node goes to the
//! head. The other fields (measured with `gdb` in `e2_p_node_term` and `e2_equal_parameter`):
//!
//! | Offset | Field | After `DCM_parameter_node` |
//! |---|---|---|
//! | +112 | the h node (the bond of the d node on the g node). The h node +88 holds the p node. | the bond |
//! | +136 | the list of the `DCM2_pncf_node` terms of the e nodes | null |
//! | +168 | the array of the application EQUAL_PARAMETER d nodes, the newest first, null-terminated | null |
//! | +176 | the freedom data | null |
//! | +184 | the flag word | 9 (bit 0: an application node, bit 3) |
//! | +192 | the application pointer | the argument |
//! | +248 | the fixed state: 0 fixed, 1 frozen, 2 free | 2 |
//! | +252, +260 | the two previous public statuses | 0, 0 |
//! | +256 | the public status (`DCM_status_p`) | 0 |
//!
//! The d node of the bond gets the bit 0x10 of its flag word +296. The global data counters +136, +140, and +144 count
//! the p nodes (refer to [`PNodeCounts`]).
//!
//! # The measured facts of `e2_equal_parameter` and `e2_p_node_term` (oracle records and `gdb`)
//!
//! - `DCM_parameter_node` gives a p node with no callback, and `DCM_status_p` gives 0.
//! - `DCM_add_dp` gives a d node with no callback for two p nodes on one ellipse, and null for two ellipses.
//! - After the solve, the d node has the status 11 (`D_SOLVED`), and the two p nodes have the status 11
//!   (`G_UNDER_DEFINED`): the two points can move together along the ellipse. `DCM_constraint_balance` counts the d
//!   node as one constraint.
//! - `DCM_fix_p` makes the status of the p node 1 (`G_FIXED`). After the next solve, the other p node has the status
//!   10 (`G_WELL_DEFINED`).
//! - `DCM_erase_p` sends `erased_node(5, p, ap)`. The delete of the system sends it in the erase of the d node of the
//!   p node, after the variable of the d node and before the callback of the d node.
//! - `DCM_add_p_to_e` gives 1 for a non-linear equation with no callback, and also 1 for a linear equation, with one
//!   `equation_constant_value`. A second add removes the term and gives 0. The partition function (0x62d260) does not
//!   ask `can_i_add` (0x458d10), thus a linear equation also accepts the term.
//!
//! # The solve
//!
//! The solve of a partition with p nodes calls about 40 functions of the p nodes (`gdb` hit counts in the two
//! scenarios): `set_p_node_statuses`, `set_p_node_compute_statuses`, `mark_effectively_fixed_p_nodes`,
//! `initialise_before_preprocess`, `find_equal_p_nodes`, `fix_p_nodes`, and others. The walk of `partition()` is in
//! the module `partition::p_nodes`, the initialise and the preprocess are in the module `p_node_solve`, and the first
//! p node rules of `prune_overconstrained` and the p node symmetries are in the module `p_node_rules`. The steps after
//! the prune stop with `stop_at_p_nodes_in` for a partition with a p node where they have no port.

use std::collections::HashMap;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::{GNodeStatus, NodeType};
use dcm_types::ffi;

use super::delete::p_handle;
use super::e_node::ENode;
use super::edit::status_slot;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::{Partition, System};
use crate::construct::ellipse::help_point_available_at;
use crate::measure::residual::effective_type;
use crate::model::arena::{Arena, Id};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Linked, Links, NodeList, move_to_list};
use crate::model::status::{convert_not_consistent, g_node_status_of};
use crate::options::keys;

/// The task that makes the p nodes on curves: the help points and the parameters of ellipses and splines.
const CURVES: &str = "B.2 (part p, the p nodes on curves)";

/// The internal status `UNKNOWN` (16) of `DCM2_s_node::set_status`.
const UNKNOWN: i32 = 16;

/// Bit 0 of the flag word +184: the application made the node (`parameter_node`). Only such a node sends
/// `erased_node`, and only such a node counts in [`PNodeCounts::application`].
pub const APPLICATION: u32 = 0x1;
/// Bit 1 of the flag word +184: `initialise` (0x856fd0) clears it. `last_evaluation_type` (0x6971d0) gives it for a
/// partially incremental evaluation.
pub const INCREMENTAL: u32 = 0x2;
/// Bit 2 of the flag word +184: `mark_effectively_fixed_p_nodes` (0x855c00) sets it on two p nodes of a curve with the
/// same equal parameter, if a perpendicular line with a fixed set holds them.
pub const EFFECTIVELY_FIXED: u32 = 0x4;
/// Bit 3 of the flag word +184: `parameter_node` (0x8577a0) sets it at its end.
pub const ASKED: u32 = 0x8;
/// Bit 4 of the flag word +184: `fix` (0x854840) of a node with no application bit sets it for the fixed state 0.
pub const FIXED_BIT: u32 = 0x10;
/// Bit 5 of the flag word +184: `freeze` (0x854a70) sets it. `DCM2_g_node::process_p_nodes` (0xb13480) and
/// `DCM2_t_of_p_node::just_constructed` (0xb13440) of the t nodes read it.
pub const FROZEN_BIT: u32 = 0x20;
/// Bit 6 of the flag word +184: a node with this bit sends no `erased_node`. A new application pointer clears it.
pub const NO_APPLICATION: u32 = 0x40;

/// The bit 0x10 of the d node flag word +296: the d node has a p node on a bond (the constructor 0x856ec0 sets it).
pub const D_HAS_P_NODE: u32 = 0x10;

/// The slots of the primary vtable of `DCM2_equal_parameter_d_node` (EQUAL_PARAMETER, 17, vtable 0xdc1b70) that differ
/// from the base vtable 0xdb7590 (measured with `gdb`), by slot: the slot, the function, and its address. The
/// destructors (slots 0 and 1) and the export functions (slots 150 and 151) are not in the table. The slots 176, 177,
/// 180, and 181 give the fields +312, +320, +328, and +336 of [`EqualParameterD`].
pub const EQUAL_PARAMETER_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (21, "DCM2_equal_parameter_d_node::erase", 0x46_a9b0),
    (37, "DCM2_equal_parameter_d_node::clean_up", 0x46_a9a0),
    (42, "DCM2_equal_parameter_d_node::compute_output_status", 0x46_aa50),
    (77, "DCM2_equal_parameter_d_node::equal_size", 0x46_e770),
    (107, "DCM2_equal_parameter_d_node::satisfied", 0x46_6d30),
    (118, "DCM2_equal_parameter_d_node::associated", 0x6a_9310),
    (146, "DCM2_equal_parameter_d_node::application_between_rigid", 0x6f_a420),
    (176, "DCM2_equal_parameter_d_node::eq_dist_gn3", 0x46_e750),
    (177, "DCM2_equal_parameter_d_node::eq_dist_gn4", 0x46_e760),
    (180, "DCM2_equal_parameter_d_node::eq_para_pn1", 0x46_e730),
    (181, "DCM2_equal_parameter_d_node::eq_para_pn2", 0x46_e740),
];

/// Stop at a path of the p nodes that has no port.
#[cold]
#[track_caller]
pub(crate) fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the p nodes comes with task {CURVES}")
}

/// A term of an e node on a p node: `DCM2_pncf_node` (0x48 bytes) in the list +136 of the p node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PTerm {
    /// The e node of the term (the pncf node +56)
    pub equation: Id<ENode>,
    /// The application pointer of the term (the argument of `DCM_add_p_to_e`)
    pub app: AppPtr,
}

/// A p node: `DCM2_p_node` (0x108 bytes, constructor 0x856ec0). Refer to the module documentation for the offsets.
#[derive(Debug)]
pub struct PNode {
    /// The list fields (+8, +16, +24): the list is the p node list of the g node of the bond (g node +184)
    pub links: Links<PNode>,
    /// The h node (+112): the bond of the d node on the g node of the p node
    pub bond: Id<Bond>,
    /// The g node of the p node list (+8, then +16 of the list): the g node of the bond when the constructor runs.
    /// A bond that moves onto a copy of the g node does not move the p node into a different list.
    pub g_node: Id<GNode>,
    /// The internal statuses of the s node (+72, +76, +80). The constructor writes 16 (`UNKNOWN`). The apply state
    /// selects one of them.
    pub s_status: [i32; 3],
    /// The two stored internal statuses of the s node (+84, +88). The constructor writes 16.
    pub stored_status: [i32; 2],
    /// The flag word (+184). Refer to [`APPLICATION`] and the other bit constants.
    pub flags: u32,
    /// The application pointer (+192)
    pub app: AppPtr,
    /// The fixed state (+248): [`FixedState::FREE`] from the constructor, [`FixedState::FIXED`] after `DCM_fix_p`
    pub fixed: FixedState,
    /// The public status (+256), a `g_node_status`. `DCM_status_p` gives it.
    pub status: i32,
    /// The two previous public statuses (+252, +260)
    pub previous_status: [i32; 2],
    /// The terms of the e nodes (the `DCM2_pncf_node` list +136), the newest first
    pub terms: Vec<PTerm>,
    /// The application EQUAL_PARAMETER d nodes (the array +168), the newest first
    pub equal_parameters: Vec<Id<DNode>>,
    /// The walk flag of `partition()` (the flag word +32 with the flag of `DCM2_all_associated`)
    pub walk: bool,
    /// The parametric end (+216, `set_parametric_end`, 0x854120). The constructor and `initialise_before_preprocess`
    /// (0x858500) write 0. `on_the_end` (0x8544a0) tests for 1 and 2.
    pub parametric_end: i32,
    /// The bond +120: the first bond of the PARAMETER_VALUE d node of `make_parameter_bond` (0x858440). The clean up
    /// of the g node (`DCM2_p_node::clean_up`, 0x856840) writes null.
    pub parameter_bond: Option<Id<Bond>>,
    /// The dependence bond +128: `add_implied_equal_para` (0x467500) writes the dependence bond of a passive
    /// COINCIDENT (the d node type 15 or 24) into the p node of that COINCIDENT. The constructor writes null.
    pub dependence: Option<Id<Bond>>,
    /// The variable g node +144 of the terms: `initialise_before_preprocess` (0x858500) of a node with terms makes it,
    /// with its `DCM2_var_para_d_node` ([`PNodes::var_para`]). The erase of that d node or of the variable writes null.
    pub variable: Option<Id<GNode>>,
}

impl Linked for PNode {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// The p node counters of the global data of a partition (+136, +140, +144). `DCM2_p_node::initialise` (0x856fd0)
/// adds each p node, and `DCM2_global_data::zero` (0x5a6160) clears them. `DCM_fix_p` moves a node between the free and
/// the fixed counter, and it does not change +140. Measured with `gdb` in `e2_equal_parameter`: (1, 0, 0) after the
/// first add, (2, 2, 0) after the first solve, (1, 2, 1) after the fix, and (1, 1, 1) after the second solve.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct PNodeCounts {
    /// +136: the p nodes with a fixed state that is not 0
    pub free: i32,
    /// +140: the p nodes of +136 with the application bit (bit 0 of +184)
    pub application: i32,
    /// +144: the p nodes with the fixed state 0
    pub fixed: i32,
}

/// The fields of a `DCM2_equal_parameter_d_node` (0x160 bytes, vtable 0xdc1b70): the d node `DCM_EQUAL_PARAMETER`
/// (17) of `DCM_add_dp`. The two bonds of the d node are on the two geometries of the d node of the first p node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct EqualParameterD {
    /// The two geometries of the d node of the second p node (+312, +320: slots 176 and 177, `eq_dist_gn3` and
    /// `eq_dist_gn4`)
    pub geometries: [Id<GNode>; 2],
    /// The two p nodes (+328, +336: slots 180 and 181, `eq_para_pn1` and `eq_para_pn2`)
    pub p_nodes: [Id<PNode>; 2],
    /// The equal parameter g node (+344, slot 77 `equal_size`): `construct` (0x46b750) writes it, and `clean_up`
    /// (0x46a9a0) writes null. A d node of `DCM_add_dp` gets no construct.
    pub size: Option<Id<GNode>>,
}

/// The p nodes of a system and their links to the other nodes. The original keeps the links in the nodes. The port
/// keeps them here, thus the g nodes, the bonds, the d nodes, and the e nodes have no field for them.
#[derive(Debug, Default)]
pub struct PNodes {
    /// The p nodes
    pub nodes: Arena<PNode>,
    /// The p node lists, one for each g node with a p node
    pub lists: Arena<NodeList<PNode>>,
    /// The p node list of each g node that has one (g node +184). A list stays after the erase of its last node.
    pub by_g: HashMap<Id<GNode>, Id<NodeList<PNode>>>,
    /// The p node of each bond that has one (h node +88)
    pub by_bond: HashMap<Id<Bond>, Id<PNode>>,
    /// The fields of each EQUAL_PARAMETER d node of `DCM_add_dp`
    pub equal_parameters: HashMap<Id<DNode>, EqualParameterD>,
    /// The p node terms of each e node (the stack +248 of the e node), the newest first
    pub e_terms: HashMap<Id<ENode>, Vec<Id<PNode>>>,
    /// The p node (+312, slot 182 `var_para_pnode`) of each `DCM2_var_para_d_node` (0x140 bytes, vtable 0xe30000):
    /// the PARAMETER_VALUE d node of the variable of the terms of a p node. Slot 78 (`var_para_d_node`) of a d node
    /// is `true` only for these d nodes.
    pub var_para: HashMap<Id<DNode>, Id<PNode>>,
}

impl<F: Application> System<F> {
    /// Return the two geometries of the d node `d`: the g node of the first h node (+120) and of the second h node
    /// (+120, then +64). O(1).
    fn d_node_geometries(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|bond| self.bonds[bond].g_node)
    }

    /// `DCM2_p_node::parametric()` (0x853040): the g node of the p node list of `p` (the list +8, its +16). O(1).
    ///
    /// The constructor puts the p node into the list of the g node of its bond, and no function moves it into a
    /// different list. Thus a bond that moves onto a copy of the g node (a split) does not change the result. Measured
    /// in the generated `api` session of the seed 3837: `DCM2_equal_para::parametric(true)` (0x485880) compares this
    /// g node with slot 62 (`original`) of the copy of an ellipse at the end of an internal d node (the type 46), and
    /// the original selects the ellipse, not the point at the other end (no call of
    /// `DCM2_parameter_row::write_residual`, 0x71c9c0, has a curve other than the ellipse).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn parametric(&self, p: Id<PNode>) -> Id<GNode> {
        self.p_nodes.nodes[p].g_node
    }

    /// Return the partition of the p node `p`: slot 28 (`idim_sys`) of its g node. O(1).
    #[must_use]
    pub fn partition_of_p(&self, p: Id<PNode>) -> Id<Partition> {
        self.partition_of(self.parametric(p))
    }

    /// Stop at a step of the solve of the partition `p` if a p node is in it: the steps of the p nodes in a solve
    /// (refer to the module documentation) have no port. O(n) in the p nodes.
    ///
    /// `gdb` measured the first two such steps of `DCM_re_evaluate` in `e2_p_node_term`: the walk of
    /// `DCM2_idim_sys_manager::partition` (0x6ac5a0, the stack of the p nodes of `DCM2_all_associated` and
    /// `DCM2_p_node::associated`, 0x6a2a50) after its second `abort_dcm`, and `DCM2_p_node::initialise` (0x856fd0) in
    /// `initialise_nodes`.
    ///
    /// # Panics
    ///
    /// If a p node is in the partition `p`.
    #[track_caller]
    pub(crate) fn stop_at_p_nodes_in(&self, p: Id<Partition>, function: &str, address: u32) {
        if self
            .p_nodes
            .nodes
            .iter()
            .any(|(node, _)| self.partition_of_p(node) == p)
        {
            not_ported(&format!("{function} of a partition with p nodes"), address);
        }
    }

    /// `DCM2_idimension_system::parameter_node(app, g, d, false, &added)` (0x8577a0): the p node of the d node `d` on
    /// the geometry `g`. O(n) in the p nodes of `g`.
    ///
    /// The steps of the original:
    ///
    /// 1. If the two h nodes of `d` are on one g node, and `DCM2_d_node::system(false)` (slot 1032, 0x3fe2b0) is
    ///    false, the result is null.
    /// 2. `DCM2_g_node::parameter_node(g, d)` (0x854dc0) finds a p node of `g` for `d` from before. Refer to
    ///    [`Self::existing_p_node`]. The p node gets the application pointer again.
    /// 3. The h node of the p node: the first h node if `g` is the first geometry of `d`, the second h node if `g` is
    ///    the second geometry. For a different `g`, `DCM2_g_node::find_bond_on_family` (0x857250).
    /// 4. If `DCM2_combination_ok_for_p_node(g, d)` (0x856090) is false, the result is null. Refer to
    ///    [`Self::combination_ok_for_p_node`].
    /// 5. A new p node (0x856ec0) in the p node list of `g` (+184). Refer to `new_p_node`.
    /// 6. The inline copy of `DCM2_p_node::initialise` (0x856fd0): `DCM2_s_node::set_status_slots_from_current`
    ///    (0x9d6530, measured: not the p node override 0x857070), the statuses +252 and +260 from +256 if the PGM solve
    ///    iteration (manager +2224) is 1, and the counters. Refer to [`Self::initialise_p_node`].
    /// 7. The application pointer +192, the bit 0 of +184 (and the bit 6 cleared for a pointer that is not null), and
    ///    the bit 3 of +184.
    ///
    /// # Panics
    ///
    /// For a d node with one geometry two times (step 1), for a geometry that is not a geometry of `d` (step 3), and
    /// for the paths of [`Self::existing_p_node`] that have no port: task B.2 (part p).
    pub fn p_node_on_geometry(&mut self, ap: AppPtr, g: Id<GNode>, d: Id<DNode>) -> Option<Id<PNode>> {
        let [g1, g2] = self.d_node_geometries(d);
        if g1 == g2 {
            not_ported(
                "DCM2_d_node::system(false) in parameter_node for a d node with one geometry two times",
                0x3f_e2b0,
            );
        }
        if let Some(p) = self.existing_p_node(g, d) {
            self.set_p_node_application(p, ap);
            return Some(p);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let h = if g == g1 {
            h1
        } else if g == g2 {
            h2
        } else {
            not_ported(
                "DCM2_g_node::find_bond_on_family in parameter_node for a geometry that is not a geometry of the d \
                 node",
                0x85_7250,
            )
        };
        if !self.combination_ok_for_p_node(g, d) {
            return None;
        }
        let p = self.new_p_node(h);
        self.initialise_p_node(p);
        self.set_p_node_application(p, ap);
        Some(p)
    }

    /// `DCM2_g_node::make_parameter_node(d, &p, &added)` (0x857540) on the g node `g`: the internal p node of the d
    /// node `d` on `g`, as `make_fixed_parameter` (0x85a5a0) makes it. The result is `None` for the result 0 of the
    /// original, else the p node and the output flag `added` (`true` for a new node). O(n) in the p nodes of `g`.
    ///
    /// The steps are those of [`Self::p_node_on_geometry`] with no application part: a p node from before
    /// ([`Self::existing_p_node`]) gives 1 with no change, a new node gets the inline `initialise` (the counters with
    /// the flag word 0), and the bits 0 and 3 of +184 stay clear. Thus `DCM2_d_node::clean_up` erases the node, and
    /// it sends no `erased_node`.
    ///
    /// # Panics
    ///
    /// As [`Self::p_node_on_geometry`].
    pub fn make_parameter_node(&mut self, g: Id<GNode>, d: Id<DNode>) -> Option<(Id<PNode>, bool)> {
        let [g1, g2] = self.d_node_geometries(d);
        if g1 == g2 {
            not_ported(
                "DCM2_d_node::system(false) in make_parameter_node for a d node with one geometry two times",
                0x3f_e2b0,
            );
        }
        if let Some(p) = self.existing_p_node(g, d) {
            return Some((p, false));
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let h = if g == g1 {
            h1
        } else if g == g2 {
            h2
        } else {
            not_ported(
                "DCM2_g_node::find_bond_on_family in make_parameter_node for a geometry that is not a geometry of the d \
                 node",
                0x85_7250,
            )
        };
        if !self.combination_ok_for_p_node(g, d) {
            return None;
        }
        let p = self.new_p_node(h);
        self.initialise_p_node(p);
        Some((p, true))
    }

    /// The end of `parameter_node` (0x8577a0, the labels 5 and 9): the application pointer +192, the bit 6 of +184
    /// cleared for a pointer that is not null, and the bits 0 and 3 of +184. O(1).
    fn set_p_node_application(&mut self, p: Id<PNode>, ap: AppPtr) {
        let node = &mut self.p_nodes.nodes[p];
        node.app = ap;
        if !ap.is_null() {
            node.flags &= !NO_APPLICATION;
        }
        node.flags |= APPLICATION | ASKED;
    }

    /// `DCM2_g_node::parameter_node(d)` (0x854dc0, const) on the g node `g`: the p node of `g` for the d node `d`, or
    /// `None`. O(1) for the paths of the port.
    ///
    /// For a type other than 46 (`PARAMETER_VALUE`), the h node of `d` on `g` (the first h node if `g` is its g node,
    /// else the second) gives its p node (+88) if the parametric g node of that p node is `g`. Else, if the d node
    /// has no bit 0x10 in +296, the result is null. Else (also for the type 46), the search:
    ///
    /// 1. `an_internal_equal_parameter_value` (0x40caa0: the handler +288 is not null and the type is 46) with `g`
    ///    as the g node of the first h node gives `equal_para_pnode`.
    /// 2. Slot 78 (`var_para_d_node`) is `true` only for a `DCM2_var_para_d_node`: with `g` as the g node of the
    ///    first h node, it gives slot 182 (`var_para_pnode`). Then the type 46 with a `g` that is not the g node of the
    ///    first h node gives null.
    /// 3. The walk of the p node list of slot 63 of `g` (`original`, 0x5eef90), from the head: for the type 46, the
    ///    first p node whose bond +120 ([`PNode::parameter_bond`]) is a bond of `d`, else the first p node whose bond
    ///    is a bond of `d`. With no such node, the result is null.
    ///
    /// The search occurs for a d node whose p node `DCM_erase_p` erased: the bit 0x10 stays on the d node.
    #[must_use]
    pub fn existing_p_node(&self, g: Id<GNode>, d: Id<DNode>) -> Option<Id<PNode>> {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        let first = self.bonds[h1].g_node;
        if node.kind.0 != 46 {
            let h = if g == first { h1 } else { h2 };
            if let Some(&p) = self.p_nodes.by_bond.get(&h)
                && self.parametric(p) == g
            {
                return Some(p);
            }
            if node.flags & D_HAS_P_NODE == 0 {
                return None;
            }
        }
        if node.kind.0 == 46
            && g == first
            && let Some(super::equal_distance::EqualLink::Parameter { p_node, .. }) = node.equal
        {
            return Some(p_node);
        }
        if g == first
            && let Some(p) = self.var_para_pnode(d)
        {
            return Some(p);
        }
        if node.kind.0 == 46 && g != first {
            return None;
        }
        let owner = self.split_original(g);
        let list = self.p_nodes.by_g.get(&owner)?;
        let of_d = |bond: Id<Bond>| self.bonds.get(bond).is_some_and(|b| b.d_node == d);
        crate::model::list::nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, *list)
            .into_iter()
            .find(|&p| {
                let q = &self.p_nodes.nodes[p];
                if node.kind.0 == 46 {
                    q.parameter_bond.is_some_and(of_d)
                } else {
                    of_d(q.bond)
                }
            })
    }

    /// `DCM2_p_node::DCM2_p_node(h, list, globals, data)` (0x856ec0) on the bond `h`: a new p node at the head of the
    /// p node list of the g node of `h`. `parameter_node` (0x8577a0) makes the list first if the g node has none
    /// (a `DCM2_node_list` of 0x18 bytes at g node +184). O(1).
    ///
    /// The fields of the module documentation. `DCM2_s_node::set_status(16, false)` and
    /// `set_status_slots_from_current` give 16 to each internal status. Then `complete_construction`: the h node +88
    /// gets the p node, the d node of `h` gets the bit 0x10 of +296, and `store_in_cache` (0x9d6e60) does nothing
    /// (the nodes info cache, manager +2464 +2464, is null).
    pub(crate) fn new_p_node(&mut self, h: Id<Bond>) -> Id<PNode> {
        let g = self.bonds[h].g_node;
        let list = match self.p_nodes.by_g.get(&g) {
            Some(&list) => list,
            None => {
                let list = self.p_nodes.lists.insert(NodeList::new());
                self.p_nodes.by_g.insert(g, list);
                list
            }
        };
        let p = self.p_nodes.nodes.insert(PNode {
            links: Links::default(),
            bond: h,
            g_node: g,
            s_status: [UNKNOWN; 3],
            stored_status: [UNKNOWN; 2],
            flags: 0,
            app: AppPtr::NULL,
            fixed: FixedState::FREE,
            status: 0,
            previous_status: [0, 0],
            terms: Vec::new(),
            equal_parameters: Vec::new(),
            walk: false,
            parametric_end: 0,
            parameter_bond: None,
            dependence: None,
            variable: None,
        });
        move_to_list(&mut self.p_nodes.nodes, &mut self.p_nodes.lists, p, Some(list), None);
        self.take_handle(super::delete::p_handle(p));
        self.p_nodes.by_bond.insert(h, p);
        let d = self.bonds[h].d_node;
        self.d_nodes[d].flags |= D_HAS_P_NODE;
        p
    }

    /// `DCM2_combination_ok_for_p_node(g, d)` (0x856090): `true` if the d node `d` can have a p node on the geometry
    /// `g`. O(1).
    ///
    /// 1. `DCM2_dm_effective_type` (0x38b090) of the dimension data of `d` (slot 40). The type 0 (DISTANCE,
    ///    COINCIDENT, TANGENT, and NORMAL) calls slot 245 (`external_equal_d_node`) and ignores its result. A different
    ///    type with no equal derivative d node (slot 243 is the base function 0x287850 for each d node of the port) and
    ///    with no internal equal derivative (`an_internal_equal_derivative`, 0x40b710, the handler +288) gives 0,
    ///    because slot 245 is the base function 0x287870, which gives null.
    /// 2. The alias of the geometry (slot 3) that is not 3 gives 0.
    /// 3. Else `DCM2_dimension_data::help_point_available(g)` (0x386220): the help object of the end of `g`. The end
    ///    is the first end with the geometry `g` (`matches_fp`, 0x380470).
    ///
    /// # Panics
    ///
    /// For a type other than 0 with a handler at +288: slot 6 of the handler in `an_internal_equal_derivative`
    /// (task B.4).
    #[must_use]
    pub fn combination_ok_for_p_node(&self, g: Id<GNode>, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if effective_type(node.data.kind).0 != 0 {
            assert!(
                node.equal.is_none(),
                "an_internal_equal_derivative (0x40b710) with a handler at +288 in DCM2_combination_ok_for_p_node \
                 (0x856090) comes with task B.4"
            );
            return false;
        }
        let kind = self.geometry(g).kind;
        if kind.class_alias() != GeometryKind::ELLIPSE {
            return false;
        }
        let [g1, g2] = self.d_node_geometries(d);
        if g != g1 && g != g2 {
            return false;
        }
        help_point_available_at(&node.data, g == g1, kind)
    }

    /// `DCM2_idimension_system::parameter_node(app, d, end, false)` (0x857c60): the p node of the end `end` of the d
    /// node `d`. O(1).
    ///
    /// 1. Slot 6 (`single_geometry`) of the dimension data of `d` that gives 0 gives null: only a
    ///    `DCM2_single_geometry_dimension_data` (0x388eb0) gives 1.
    /// 2. The end selects the h node: 0 the first (+120), 1 its pair (+64), and each other value gives null.
    /// 3. `DCM2_g_node::parameter_node(g, h)` (0x854f50, [`Self::parameter_node_of_bond`]) on the g node of the first
    ///    h node finds a p node from before. Else a new p node (0x856ec0, `new_p_node`) in the p node list of the g
    ///    node, with the inline `DCM2_p_node::initialise` (refer to [`Self::initialise_p_node`]). The original makes no
    ///    `DCM2_combination_ok_for_p_node` test here.
    /// 4. The application pointer +192, the bit 0 of +184 (and the bit 6 cleared for a pointer that is not null), and
    ///    the bit 3 of +184.
    pub fn p_node_at_end(&mut self, ap: AppPtr, d: Id<DNode>, end: i32) -> Option<Id<PNode>> {
        if !self.d_nodes[d].data.single_geometry {
            return None;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let h = match end {
            0 => h1,
            1 => h2,
            _ => return None,
        };
        let g = self.bonds[h1].g_node;
        let p = if let Some(p) = self.parameter_node_of_bond(g, h) {
            p
        } else {
            let p = self.new_p_node(h);
            self.initialise_p_node(p);
            p
        };
        self.set_p_node_application(p, ap);
        Some(p)
    }

    /// `DCM2_idim_sys_manager::status(DCM2_p_node *)` (0x692990): the public status +256 of the p node
    /// (`DCM2_idimension_system::status`, 0x854d10), with the conversion of the status version (option 10060): 6, 7,
    /// and 8 become 5 for the version 400. O(1).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn p_node_status(&self, p: Id<PNode>) -> i32 {
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        convert_not_consistent(version, self.p_nodes.nodes[p].status)
    }

    /// `DCM2_p_node::dcm_status()` (0x8531c0): the public status of the fixed state. Frozen gives 2 (`G_FROZEN`),
    /// fixed gives 1 (`G_FIXED`), and free gives the map `CSWTCH.576` (0xba3840) of the internal status of the apply
    /// state. O(1).
    #[must_use]
    pub fn p_node_dcm_status(&self, p: Id<PNode>) -> i32 {
        let node = &self.p_nodes.nodes[p];
        match node.fixed {
            FixedState::FROZEN => 2,
            FixedState::FREE => g_node_status_of(node.s_status[status_slot(self.globals.apply_state.0)]),
            other => i32::from(other == FixedState::FIXED),
        }
    }

    /// `DCM2_pn_change_status(old, new, ap, version, globals)` (0x5c2240): the callback `p_status` on a change of the
    /// public status. `DCM2_frustum_wrapper::p_status` (0x560600) converts the two values for the status version, and
    /// it has no test of a null application pointer. O(1).
    pub(crate) fn p_change_status(&self, old: i32, new: i32, ap: AppPtr) {
        if old == new {
            return;
        }
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        let status = |v: i32| {
            let v = convert_not_consistent(version, v);
            GNodeStatus::try_from(ffi::g_node_status(v)).expect("the status maps give the values 0 to 11 only")
        };
        self.app.p_status(status(old), status(new), ap);
    }

    /// `DCM2_idim_sys_manager::fix(DCM2_p_node *)` (0x692f80): the partition `fix` (0x854840), then the delete of the
    /// two checkers. A fixed node becomes free, and a free or frozen node becomes fixed. O(1).
    ///
    /// The partition `fix`: `reset(0, 0, 1, 0)`. Then for an application node (bit 0 of +184):
    ///
    /// - A free node: +252 gets the public status of [`Self::p_node_dcm_status`]. The fixed state becomes 0, and the
    ///   counters +144 and +136 change by +1 and −1. The new status is 1 (`G_FIXED`).
    /// - A frozen node: +252 gets 2, then the same steps.
    /// - A fixed node: +252 gets 1, the fixed state becomes 2, slot 232 (`set_status(16, false)`) writes `UNKNOWN`,
    ///   and the counters change by −1 and +1. The new status is the map of `UNKNOWN`, that is 0.
    /// - Then +256 gets the new status, `p_status(+252, +256)` on a change, and +260 and +252 get +256.
    ///
    /// A node with no bit 0 changes only its fixed state, the bit 4 of +184, and the two counters.
    pub fn fix_p_node(&mut self, p: Id<PNode>) {
        self.fix_or_freeze_p_node(p, false);
    }

    /// `DCM2_idim_sys_manager::freeze(DCM2_p_node *)` (0x693020) of the backdoor `DCM2_freeze_p_node`: the partition
    /// `freeze` (0x854a70), then the delete of the two checkers. The partition `freeze` is the partition `fix` with one
    /// more step after the reset: the flag word +184 gets the bit 5 (0x20). Thus the fixed state changes as with
    /// [`Self::fix_p_node`]: the function never writes the frozen state 1. For a node with no application bit, the
    /// bits 4 and 5 are then the bits of `fix` with the bit 5 set. Only the t nodes and the export read the bit 5. O(1).
    pub fn freeze_p_node(&mut self, p: Id<PNode>) {
        self.fix_or_freeze_p_node(p, true);
    }

    /// The work of [`Self::fix_p_node`] (with `freeze` false) and of [`Self::freeze_p_node`].
    fn fix_or_freeze_p_node(&mut self, p: Id<PNode>, freeze: bool) {
        let partition = self.partition_of_p(p);
        self.reset(partition, true);
        if freeze {
            self.p_nodes.nodes[p].flags |= FROZEN_BIT;
        }
        let node = &self.p_nodes.nodes[p];
        let to_fixed = node.fixed != FixedState::FIXED;
        if node.flags & APPLICATION == 0 {
            self.fix_internal_p_node(p);
            self.re_evaluate_checker = None;
            self.dynamic_checker = None;
            return;
        }
        let old = self.p_node_dcm_status(p);
        let k = status_slot(self.globals.apply_state.0);
        let counts = &mut self.partitions[partition].global_data.p_nodes;
        let node = &mut self.p_nodes.nodes[p];
        node.previous_status[0] = old;
        let new = if to_fixed {
            node.fixed = FixedState::FIXED;
            counts.fixed += 1;
            counts.free -= 1;
            1
        } else {
            node.fixed = FixedState::FREE;
            node.s_status[k] = UNKNOWN;
            counts.fixed -= 1;
            counts.free += 1;
            g_node_status_of(UNKNOWN)
        };
        node.status = new;
        let ap = node.app;
        self.p_change_status(old, new, ap);
        let node = &mut self.p_nodes.nodes[p];
        node.previous_status = [node.status; 2];
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// `DCM2_idim_sys_manager::erase(DCM2_p_node *)` (0x6921e0). O(b) in the bonds of the g node of `p`.
    ///
    /// The test of the globals byte +25 (0 in the port) lets the erase occur, and slot 37 (`erasing`) is the base
    /// function. Then `DCM2_idimension_system::erase_node(p)` (0x854cb0): `check_recursion` is false, `reset(0, 0, 1,
    /// 0)` of the partition, slot 21 of the p node (`erase_p_node`), and `clean_erase_stack` (no state in the
    /// port). Then the delete of the two checkers.
    pub fn erase_application_p_node(&mut self, p: Id<PNode>) {
        let partition = self.partition_of_p(p);
        self.reset(partition, true);
        self.erase_p_node(p);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// Slot 21 of a p node: `DCM2_p_node::erase()` (0x857eb0). The erase of a bond also calls it for the p node of
    /// the bond (`DCM2_h_node::erase`, 0x61e200). O(b) in the bonds of the g node of `p`.
    ///
    /// 1. The h node +88 becomes null. The freedom data (+176) is null in the port.
    /// 2. An application node with no bit 6 calls `erasing` of the partition, which pushes the node on the erase stack
    ///    of the manager (no state in the port).
    /// 3. The dimension data of the d node of the h node is not single-geometry data (slot 48), thus
    ///    `DCM2_d_node::unlock_help_points(d, g)` (0x8566f0): if `help_point_available(g)`, the help object of the
    ///    end of `g` gets 0 at +28.
    /// 4. The object +120 ([`PNode::parameter_bond`]): if it is not null and has a d node (+56), slot 21 of that d node
    ///    ([`Self::erase_between_fixed`] for a system d node). The erase of the PARAMETER_VALUE d node releases the p
    ///    node (`release_parameter_value_p_node`), thus +120 becomes null.
    /// 5. `erase_multi_way_constraints(p)` (0x63a820): the erase of the EQUAL_PARAMETER d nodes of the bond list of
    ///    the g node (and of its dormant list, which the port does not have) whose slot 180 or 181 is `p` (refer to
    ///    [`Self::erase_multi_way_constraints`]).
    /// 6. An application node with no bit 6 sends `erased_node(5, p, ap)`.
    /// 7. The term list +136 and the array +168 go, and the node leaves its list (`DCM2_node::erase`).
    ///
    /// # Panics
    ///
    /// For an application PARAMETER_VALUE d node at the object +120 (step 4), and for the panics of
    /// [`Self::erase_multi_way_constraints`].
    pub(crate) fn erase_p_node(&mut self, p: Id<PNode>) {
        let h = self.p_nodes.nodes[p].bond;
        self.p_nodes.by_bond.remove(&h);
        let (d, g) = (self.bonds[h].d_node, self.bonds[h].g_node);
        self.unlock_help_point(d, g);
        if let Some(parameter) = self.p_nodes.nodes[p].parameter_bond
            && let Some(pd) = self.bonds.get(parameter).map(|b| b.d_node)
            && self.d_nodes.contains(pd)
        {
            if !self.d_system(pd) {
                not_ported(
                    "DCM2_p_node::erase of a p node with an application PARAMETER_VALUE d node (the object +120)",
                    0x85_7eb0,
                );
            }
            // Slot 21 of the system PARAMETER_VALUE d node: its erase releases this p node (+120 becomes null).
            self.erase_between_fixed(pd);
        }
        self.erase_multi_way_constraints(p, g);
        let node = &self.p_nodes.nodes[p];
        if node.flags & NO_APPLICATION == 0 && node.flags & APPLICATION != 0 {
            self.app.erased_node(NodeType::PNode, p_handle(p), node.app);
        }
        for term in self.p_nodes.nodes[p].terms.clone() {
            if let Some(stack) = self.p_nodes.e_terms.get_mut(&term.equation) {
                stack.retain(|&other| other != p);
            }
        }
        move_to_list(&mut self.p_nodes.nodes, &mut self.p_nodes.lists, p, None, None);
        self.p_nodes.nodes.remove(p).expect("a live p node");
    }

    /// `DCM2_idimension_system::erase_multi_way_constraints(p)` (0x63a820) of the p node `p` on its parametric `g`:
    /// the walk of the bond list (+168) of `g`, then of its dormant list (which the port does not have), with
    /// 0x63a6b0. O(b) in the bonds of `g`, plus the erases.
    ///
    /// Each bond from the head whose d node has no flag of a new `DCM2_flagged_nodes`, and that is an EQUAL_PARAMETER
    /// (17) with `p` at slot 180 or 181 (`eq_para_pn1`, `eq_para_pn2`), or an internal equal parameter value (46) whose
    /// `equal_para_pnode` is `p`, pushes its d node (with the flag). Then each pop gets slot 21 (`erase`, refer to
    /// [`Self::erase_d_node`]), thus the last push goes first.
    ///
    /// The delete of the system removes a d node and keeps its bonds in the lists, thus the walk skips a bond whose d
    /// node is not live.
    ///
    /// # Panics
    ///
    /// For an internal equal parameter value of `p`: its erase (the equal parameter handler +288) comes with task B.2
    /// (part p).
    fn erase_multi_way_constraints(&mut self, p: Id<PNode>, g: Id<GNode>) {
        let bonds = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let mut stack: Vec<Id<DNode>> = Vec::new();
        for bond in bonds {
            let other = self.bonds[bond].d_node;
            let Some(node) = self.d_nodes.get(other) else {
                continue;
            };
            if stack.contains(&other) {
                continue;
            }
            let equal_parameter = self
                .p_nodes
                .equal_parameters
                .get(&other)
                .is_some_and(|e| e.p_nodes.contains(&p));
            let internal = node.kind.0 == 46
                && matches!(node.equal, Some(super::equal_distance::EqualLink::Parameter { p_node, .. }) if p_node == p);
            if internal {
                not_ported(
                    "the erase of an internal equal parameter value in erase_multi_way_constraints (0x63a6b0)",
                    0x63_a6b0,
                );
            }
            if equal_parameter {
                stack.push(other);
            }
        }
        while let Some(d) = stack.pop() {
            self.erase_d_node(d);
        }
    }

    /// The p nodes in `DCM2_d_node::clean_up` (slot 37, 0x414c90) of the d node `d`, after the moves of its bonds: the
    /// p node of the first bond, then of the second bond, gets slot 21 ([`Self::erase_p_node`]) if
    /// `DCM2_p_node::system_for_PGM(false)` (0x853160) is true, that is if the bit 3 of +184 is clear. A p node of
    /// `parameter_node` has the bit, thus it stays. O(b) in the bonds of the g nodes.
    pub(crate) fn clean_up_p_nodes_of_d(&mut self, d: Id<DNode>) {
        for h in self.d_nodes[d].bonds {
            if let Some(&p) = self.p_nodes.by_bond.get(&h)
                && self.p_nodes.nodes[p].flags & ASKED == 0
            {
                self.erase_p_node(p);
            }
        }
    }

    /// The end of `DCM2_g_node::clean_up` (slot 37, 0x5fb440) of the g node `g` that the function does not erase:
    /// slot 37 (`DCM2_p_node::clean_up`, 0x856840) on each p node of the list +184, from the head. O(n) in the p nodes
    /// of `g`.
    ///
    /// `DCM2_p_node::clean_up`: the fields +120 and +128 become null, the d node of the bond loses the bits 0x20,
    /// 0x40, and 0x80 of +296, and `DCM2_d_node::unlock_help_points(d, g)` (0x8566f0) writes 0 into +28 of the help
    /// object of the end of `g`. Then +152 and +160 become null. Of the fields +120 to +160, the port keeps only +120
    /// ([`PNode::parameter_bond`]).
    pub(crate) fn clean_up_p_nodes_of_g(&mut self, g: Id<GNode>) {
        let Some(&list) = self.p_nodes.by_g.get(&g) else {
            return;
        };
        for p in crate::model::list::nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
            self.p_nodes.nodes[p].parameter_bond = None;
            let h = self.p_nodes.nodes[p].bond;
            let d = self.bonds[h].d_node;
            self.d_nodes[d].flags &= !0xE0;
            self.unlock_help_point(d, g);
        }
    }

    /// `DCM2_d_node::unlock_help_points(d, g)` (0x8566f0) for a geometry `g` of the d node `d` with dimension data
    /// that is not single-geometry data: refer to [`Self::set_help_point_lock`]. O(1).
    fn unlock_help_point(&mut self, d: Id<DNode>, g: Id<GNode>) {
        self.set_help_point_lock(d, g, false);
    }

    /// The write of `DCM2_d_node::lock_help_points(d, g)` (0x856560, `locked`) or `unlock_help_points(d, g)`
    /// (0x8566f0) for a geometry `g` of the d node `d` with dimension data that is not single-geometry data: if
    /// `help_point_available(g)`, the help object of the end of `g` (the first end with `g`, slot 16 of the data)
    /// gets 1 (or 0) at +28. Single-geometry data (slot 48) with a g node gives 0 at once and changes nothing. O(1).
    pub(crate) fn set_help_point_lock(&mut self, d: Id<DNode>, g: Id<GNode>, locked: bool) {
        if self.d_nodes[d].data.single_geometry {
            return;
        }
        let first = g == self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let kind = self.geometry(g).kind;
        let data = &mut self.d_nodes[d].data;
        if !help_point_available_at(data, first, kind) {
            return;
        }
        let i = usize::from(!first);
        if let Some(end) = data.parameters[i].as_mut() {
            end.help.dword_28 = i32::from(locked);
        } else if let Some(end) = data.vectors[i].as_mut() {
            end.dword_28 = i32::from(locked);
        }
    }

    /// `DCM2_d_node::lock_help_points(null)` (0x856560, `locked`) or `unlock_help_points(null)` (0x8566f0) of the d
    /// node `d` with dimension data that is not single-geometry data: [`Self::set_help_point_lock`] for the g node of
    /// the bond +120, then for the g node of its pair. O(1).
    ///
    /// Single-geometry data (slot 48) writes 1 (or 0) at +28 of the help objects of its two ends
    /// (`enquire_help_points`).
    pub(crate) fn set_help_points_lock(&mut self, d: Id<DNode>, locked: bool) {
        if self.d_nodes[d].data.single_geometry {
            for end in self.d_nodes[d].data.parameters.iter_mut().flatten() {
                end.help.dword_28 = i32::from(locked);
            }
            return;
        }
        let h = self.d_nodes[d].bonds[0];
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        for g in [self.bonds[h].g_node, self.bonds[pair].g_node] {
            self.set_help_point_lock(d, g, locked);
        }
    }

    /// The p nodes of the two bonds of the d node `d` in the erase of `d` (slot 21 of the second bond, then of the
    /// first bond, `DCM2_h_node::erase`, 0x61e200). The delete of the system calls it. O(b) in the bonds of the g nodes.
    pub(crate) fn erase_p_nodes_of_bonds(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        for h in [h2, h1] {
            if let Some(&p) = self.p_nodes.by_bond.get(&h) {
                self.erase_p_node(p);
            }
        }
    }

    /// The PARAMETER_VALUE part of `DCM2_d_node::erase` (slot 21, 0x414e70, the decompiled lines 62 thru 87) for the
    /// d node `d`: a type 46 with no equal derivative handler (+288) releases the p nodes of `find_pnodes` (0x8564b0).
    /// The result is the released p node. O(n) in the p nodes of the g node of the first bond.
    ///
    /// `DCM2_g_node::parameter_node(g, h)` (0x854f50) gives null for the second h node of a type 46. Thus only the
    /// first h node h1 can give a p node ([`Self::parameter_value_p_node`]): the p node of a `DCM2_var_para_d_node`
    /// (slot 78 is `true`, then slot 182), else the first p node of the original of its g node (slot 63, the list
    /// +184) whose bond +120 ([`PNode::parameter_bond`]) is h1. That p node gets +144 = null
    /// ([`PNode::variable`]), then `unset_variable_help_parameter(active_end)` (0x3871c0) on the
    /// dimension data of the d node of its bond: the bit 3 of the flag word +36 of the end of the bond clears. Then
    /// +120 becomes null.
    ///
    /// Measured with `gdb` in the reset of `b3_comsol_spline`: the p node of each implied COINCIDENT has +120 = null at
    /// its erase, after the erase of the PARAMETER_VALUE d node before it in the system dimension list.
    pub(crate) fn release_parameter_value_p_node(&mut self, d: Id<DNode>) -> Option<Id<PNode>> {
        let node = &self.d_nodes[d];
        if node.kind.0 != 46 || node.equal.is_some() {
            self.p_nodes.var_para.remove(&d);
            return None;
        }
        let p = self.parameter_value_p_node(d)?;
        self.p_nodes.var_para.remove(&d);
        self.p_nodes.nodes[p].variable = None;
        let h = self.p_nodes.nodes[p].bond;
        let pd = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[pd].bonds[0] != h);
        let data = &mut self.d_nodes[pd].data;
        if let Some(e) = data.parameters[end].as_mut() {
            e.mask &= !8;
        }
        if let Some(e) = data.vectors[end].as_mut() {
            e.mask &= !8;
        }
        self.p_nodes.nodes[p].parameter_bond = None;
        Some(p)
    }

    /// The stop of `stop_at_override` (refer to `super::derived`) for an EQUAL_PARAMETER d node of `DCM_add_dp`, with
    /// the table [`EQUAL_PARAMETER_D_OVERRIDES`]. `clean_up_d_node` runs slot 37 (`clean_up`) of the class before this
    /// stop, thus only a different caller of slot 37 stops. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If the class `DCM2_equal_parameter_d_node` overrides `slot`.
    #[track_caller]
    pub(crate) fn stop_at_equal_parameter_override(&self, d: Id<DNode>, slot: u16) {
        if !self.p_nodes.equal_parameters.contains_key(&d) {
            return;
        }
        if let Some(&(_, name, address)) = EQUAL_PARAMETER_D_OVERRIDES.iter().find(|o| o.0 == slot) {
            not_ported(&format!("{name} (slot {slot})"), address);
        }
    }

    /// The steps of `DCM2_equal_parameter_d_node::erase` (slot 21, 0x46a9b0) before the base `DCM2_d_node::erase` of
    /// the EQUAL_PARAMETER d node `d`. A d node of another class does not change. O(n) in the application d nodes of
    /// the p nodes and of the g nodes.
    ///
    /// 1. `DCM2_p_node::remove_application_d_node` (0x8541c0) of the p node +328, then of +336: the d node leaves the
    ///    array +168 of the p node.
    /// 2. `DCM2_g_node::remove_application_d_node` (0x5e71a0) of g3 (+312, slot 176 `eq_dist_gn3`), then of g4
    ///    (+320, slot 177): the first entry of the d node leaves the application v nodes of the origins (+240).
    ///
    /// Then the object of the class goes, thus the port removes the fields of `d` ([`EqualParameterD`]). A later walk
    /// of the bond lists (`erase_multi_way_constraints`) then does not find the d node.
    pub(crate) fn erase_equal_parameter_links(&mut self, d: Id<DNode>) {
        let Some(equal) = self.p_nodes.equal_parameters.remove(&d) else {
            return;
        };
        for p in equal.p_nodes {
            if let Some(node) = self.p_nodes.nodes.get_mut(p) {
                super::erase::remove_first(&mut node.equal_parameters, &d);
            }
        }
        for g in equal.geometries {
            if let Some(node) = self.g_nodes.get_mut(g) {
                super::erase::remove_first(&mut node.app_d_nodes, &d);
            }
        }
    }

    /// `DCM2_idim_sys_manager::add_d(app, p1, p2)` (0x68ef00): the d node `DCM_EQUAL_PARAMETER` (17) between two p
    /// nodes. O(n) in the application d nodes of the four geometries.
    ///
    /// The manager asks slot 7 (`allowed_to_add_v`), which is the base function with no test. A null p node gives
    /// null, with no other step. Else the manager merges the partitions of `p1` and `p2` (in this sequence), calls
    /// `add_equal_parameter_d_node`, deletes the two checkers, and calls slot 31 (`new_v_node`, the base
    /// function).
    pub fn equal_parameter_d_node(
        &mut self,
        ad: AppPtr,
        p1: Option<Id<PNode>>,
        p2: Option<Id<PNode>>,
    ) -> Option<Id<DNode>> {
        let (Some(p1), Some(p2)) = (p1, p2) else {
            return None;
        };
        let (a, b) = (self.partition_of_p(p1), self.partition_of_p(p2));
        let partition = self.merge(a, b);
        let d = self.add_equal_parameter_d_node(partition, ad, p1, p2);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        d
    }

    /// `DCM2_idimension_system::add_d(app, p1, p2)` (0x468fc0) in the partition `partition`. O(n) in the application d
    /// nodes of the four geometries.
    ///
    /// 1. If the parametric g nodes of `p1` and `p2` are different, the result is null (measured: two ellipses).
    /// 2. `reset(0, 0, 1, 0)`.
    /// 3. A `DCM2_d_node` (0x405980) of the type 17 with no dimension (thus no callback) between the two geometries
    ///    of the d node of `p1`, at the head of the dimension list (+104), with the vtable 0xdc1b70 and the fields of
    ///    [`EqualParameterD`]. `just_constructed`. The original calls no `activate` here.
    /// 4. `add_application_d_node` on the two geometries of the bonds, then on +312 and +320 (each g node keeps one
    ///    entry), and `DCM2_p_node::add_application_d_node` (0x854130) on `p1` and `p2`: the new d node goes to the
    ///    start of the array +168.
    pub(crate) fn add_equal_parameter_d_node(
        &mut self,
        partition: Id<Partition>,
        ad: AppPtr,
        p1: Id<PNode>,
        p2: Id<PNode>,
    ) -> Option<Id<DNode>> {
        if self.parametric(p1) != self.parametric(p2) {
            return None;
        }
        self.reset(partition, true);
        let ends = |s: &Self, p: Id<PNode>| -> [Id<GNode>; 2] {
            let h = s.p_nodes.nodes[p].bond;
            let pair = s.bonds[h].pair.expect("a bond of a d node has a pair");
            [s.bonds[h].g_node, s.bonds[pair].g_node]
        };
        let [g1, g2] = ends(self, p1);
        let [g3, g4] = ends(self, p2);
        let d = self.new_d_node(partition, ad, g1, g2, ConstraintKind(17));
        self.p_nodes.equal_parameters.insert(
            d,
            EqualParameterD {
                geometries: [g3, g4],
                p_nodes: [p1, p2],
                size: None,
            },
        );
        self.just_constructed(d);
        for g in [g1, g2, g3, g4] {
            let list = &mut self.g_nodes[g].app_d_nodes;
            if !list.contains(&d) {
                list.push(d);
            }
        }
        for p in [p1, p2] {
            self.p_nodes.nodes[p].equal_parameters.insert(0, d);
        }
        Some(d)
    }

    /// `DCM2_idim_sys_manager::add_v_to_e(app, e, p)` (0x68fec0): add the p node `p` to the e node `e`, or remove it.
    /// The result is 1 for a new term and 0 for a removed term. O(t) in the terms of `p` and `e`.
    ///
    /// 1. The manager merges the partitions of `e` and `p` (in this sequence).
    /// 2. `DCM2_idimension_system::add_p_to_e(app, e, p)` (0x62d260): `check_recursion` is false. If the term list
    ///    +136 of `p` has a term of `e`, slot 21 erases that term (the pncf node leaves the list of `p` and the stack
    ///    +248 of `e`), and the result is 0. Else a new `DCM2_pncf_node` goes into the list of `p` and to the start of
    ///    the stack of `e`, then `changed(e, CHANGED_UNTIL_RE_EVALUATE)` and slot 50 of `e` (`update_cache(true)`). A
    ///    linear equation thus reads `equation_constant_value`. The function asks no `can_i_add` and makes no reset.
    /// 3. The manager: a result 0 with the partitions active (manager byte +32) pushes the partition on the
    ///    repartition stack. Then the delete of the two checkers, and slot 34 (`add_v2e`, the base function).
    pub fn add_p_term(&mut self, ac: AppPtr, e: Id<ENode>, p: Id<PNode>) -> i32 {
        let (a, b) = (self.partition_of_e(e), self.partition_of_p(p));
        let partition = self.merge(a, b);
        let old = self.p_nodes.nodes[p].terms.iter().position(|t| t.equation == e);
        let result = if let Some(i) = old {
            self.p_nodes.nodes[p].terms.remove(i);
            if let Some(stack) = self.p_nodes.e_terms.get_mut(&e) {
                stack.retain(|&other| other != p);
            }
            0
        } else {
            self.p_nodes.nodes[p].terms.insert(0, PTerm { equation: e, app: ac });
            self.p_nodes.e_terms.entry(e).or_default().insert(0, p);
            self.changed_e(partition, e, 0);
            self.update_e_cache(e, true);
            1
        };
        if result == 0 && self.partitioned {
            self.set_requires_partitioning(partition);
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// The p node terms of the e node `e` in its erase (`DCM2_e_node::erase`, 0x45ba60): slot 21 of each pncf node of
    /// the stack +248, which leaves the term list of its p node. O(t) in the terms.
    pub(crate) fn erase_p_terms_of_e(&mut self, e: Id<ENode>) {
        let Some(stack) = self.p_nodes.e_terms.remove(&e) else {
            return;
        };
        for p in stack {
            if let Some(node) = self.p_nodes.nodes.get_mut(p) {
                node.terms.retain(|t| t.equation != e);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// The system of the probe of the p nodes: a circle 1 with the point 2 on it (the coincident 10), and a line 4 with
    /// the point 5 on it (the coincident 12).
    fn system() -> (System<TestApp>, [Id<GNode>; 4], [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 2.0));
        app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        app.shapes.insert(4, Shape::Line([0.0, 5.0], [1.0, 0.0]));
        app.shapes.insert(5, Shape::Point([1.0, 5.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(12, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 4, 5].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d10 = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let d12 = s.add_d(AppPtr::from_addr(12), g[3], g[2]).expect("a coincident");
        let _ = s.app.take_log();
        (s, g, [d10, d12])
    }

    #[test]
    fn a_circle_and_a_line_give_no_p_node_and_no_callback() {
        let (mut s, g, [d10, d12]) = system();
        assert!(!s.combination_ok_for_p_node(g[0], d10));
        assert!(!s.combination_ok_for_p_node(g[2], d12));
        assert_eq!(s.parameter_node(AppPtr::from_addr(20), g[0], d10), None);
        assert_eq!(s.parameter_node(AppPtr::from_addr(22), g[2], d12), None);
        // The point of a coincident has the alias of a point: also no p node.
        assert_eq!(s.parameter_node(AppPtr::from_addr(21), g[1], d10), None);
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.d_nodes[d10].flags & D_HAS_P_NODE, 0);
    }

    #[test]
    fn the_ends_of_a_d_node_between_two_geometries_give_no_p_node() {
        let (mut s, _, [d10, d12]) = system();
        assert_eq!(s.parameter_node_at_end(AppPtr::from_addr(23), d10, 0), None);
        assert_eq!(s.parameter_node_at_end(AppPtr::from_addr(24), d12, 1), None);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_null_p_node_gives_no_equal_parameter_d_node() {
        let (mut s, g, [_, _]) = ellipse_system();
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d_of(&s, 10));
        let before = s.d_nodes.iter().count();
        assert_eq!(s.add_dp(AppPtr::from_addr(30), None, None), None);
        assert_eq!(s.add_dp(AppPtr::from_addr(30), p, None), None);
        assert_eq!(s.add_dp(AppPtr::from_addr(30), None, p), None);
        assert_eq!(s.d_nodes.iter().count(), before);
        assert!(s.app.take_log().is_empty());
    }

    /// The system of `e2_equal_parameter`: the ellipse 1, the point 2 on it (the coincident 10 with the help parameter
    /// 0.2 at the end of the ellipse), and the point 3 on it (the coincident 11 with the help parameter 1.1).
    fn ellipse_system() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.shapes.insert(3, Shape::Point([-0.5, 2.1]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        app.help_parameters.borrow_mut().insert((11, 1), 1.1);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d10 = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let d11 = s.add_d(AppPtr::from_addr(11), g[2], g[0]).expect("a coincident");
        let _ = s.app.take_log();
        (s, g, [d10, d11])
    }

    /// Return the d node with the application pointer `id`.
    fn d_of(s: &System<TestApp>, id: usize) -> Id<DNode> {
        s.d_nodes
            .iter()
            .find(|(_, node)| node.app == AppPtr::from_addr(id))
            .map(|(d, _)| d)
            .expect("a d node")
    }

    #[test]
    fn the_combination_of_an_ellipse_needs_a_help_object_at_its_end() {
        // Measured with gdb at 0x8578f3 in e2_p_node_term and e2_equal_parameter: the result 1 for each p node.
        let (mut s, g, [d10, d11]) = ellipse_system();
        assert!(s.combination_ok_for_p_node(g[0], d10) && s.combination_ok_for_p_node(g[0], d11));
        // The point has the alias of a point. With no help object at the end of the ellipse, the result is 0.
        assert!(!s.combination_ok_for_p_node(g[1], d10));
        s.d_nodes[d11].data.help_points[1] = false;
        s.d_nodes[d11].data.parameters[1] = None;
        assert!(!s.combination_ok_for_p_node(g[0], d11));
        // A help object at the end of the point only does not count for the ellipse.
        let end = s.d_nodes[d10].data.parameters[1];
        s.d_nodes[d11].data.parameters[0] = end;
        s.d_nodes[d11].data.help_points[0] = true;
        assert!(!s.combination_ok_for_p_node(g[0], d11));
        // A type with an effective type other than 0 gives 0: slot 245 is null.
        s.d_nodes[d10].data.kind = ConstraintKind::PARALLEL;
        assert!(!s.combination_ok_for_p_node(g[0], d10));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_p_node_of_an_ellipse_has_the_measured_fields() {
        // Measured with gdb at 0x854d10 in e2_equal_parameter after the two adds: +184 = 9, +248 = 2, +256 = 0, the
        // statuses 16, the d node +296 = 0x10, and the counters (2, 0, 0).
        let (mut s, g, [d10, d11]) = ellipse_system();
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11).expect("a p node");
        assert!(s.app.take_log().is_empty());
        for (p, d, ap) in [(p20, d10, 20), (p21, d11, 21)] {
            let node = &s.p_nodes.nodes[p];
            assert_eq!(node.flags, APPLICATION | ASKED);
            assert_eq!(node.app, AppPtr::from_addr(ap));
            assert_eq!(node.fixed, FixedState::FREE);
            assert_eq!((node.status, node.previous_status), (0, [0, 0]));
            assert_eq!((node.s_status, node.stored_status), ([16; 3], [16; 2]));
            assert_eq!(s.d_nodes[d].flags, D_HAS_P_NODE);
            assert_eq!(s.parametric(p), g[0]);
            assert_eq!(s.p_node_status(p), 0);
            assert_eq!(s.p_node_dcm_status(p), 0);
        }
        let partition = s.partition_of(g[0]);
        let counts = s.partitions[partition].global_data.p_nodes;
        assert_eq!(
            counts,
            PNodeCounts {
                free: 2,
                application: 0,
                fixed: 0
            }
        );
        // A new node goes to the head of the p node list of the ellipse.
        let list = s.p_nodes.by_g[&g[0]];
        assert_eq!(s.p_nodes.lists[list].head(), Some(p21));
        // The second call for the same pair gives the same node with the new pointer.
        assert_eq!(s.parameter_node(AppPtr::from_addr(22), g[0], d10), Some(p20));
        assert_eq!(s.p_nodes.nodes[p20].app, AppPtr::from_addr(22));
        // The point of the coincident with the p node: the bit 0x10 of the d node makes the search of 0x854dc0 go on.
        assert_eq!(s.existing_p_node(g[0], d11), Some(p21));
    }

    #[test]
    fn make_parameter_node_makes_an_internal_node_once() {
        let (mut s, g, [d10, d11]) = ellipse_system();
        let (p, added) = s.make_parameter_node(g[0], d10).expect("a p node");
        assert!(added);
        let node = &s.p_nodes.nodes[p];
        assert_eq!((node.flags, node.app, node.fixed), (0, AppPtr::NULL, FixedState::FREE));
        let partition = s.partition_of(g[0]);
        assert_eq!(s.partitions[partition].global_data.p_nodes.free, 1);
        assert_eq!(s.make_parameter_node(g[0], d10), Some((p, false)));
        // The point has the alias of a point: the result 0. (The d node 10 has the bit 0x10, thus the original goes on
        // to a search of 0x854dc0 for its point. The d node 11 has no bit.)
        assert_eq!(s.make_parameter_node(g[2], d11), None);
        // The node has no bit 3 of +184, thus the clean up of its d node erases it, with no callback.
        s.clean_up_p_nodes_of_d(d10);
        assert!(!s.p_nodes.nodes.contains(p));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn fix_makes_the_status_one_and_moves_the_counters() {
        // Measured: DCM_fix_p gives the status 1 and changes the counters (2, 2, 0) of a solve to (1, 2, 1).
        let (mut s, g, [d10, _]) = ellipse_system();
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        s.fix_p_node(p);
        let node = &s.p_nodes.nodes[p];
        assert_eq!(
            (node.fixed, node.status, node.previous_status),
            (FixedState::FIXED, 1, [1, 1])
        );
        let partition = s.partition_of(g[0]);
        assert_eq!(
            s.partitions[partition].global_data.p_nodes,
            PNodeCounts {
                free: 0,
                application: 0,
                fixed: 1
            }
        );
        // The callback p_status gets (0, 1). A second fix makes the node free with the status 0.
        assert_eq!(s.app.take_log(), vec!["p_status(0, 1, 20)".to_owned()]);
        s.fix_p_node(p);
        let node = &s.p_nodes.nodes[p];
        assert_eq!(
            (node.fixed, node.status, node.previous_status),
            (FixedState::FREE, 0, [0, 0])
        );
        assert_eq!(s.app.take_log(), vec!["p_status(1, 0, 20)".to_owned()]);
    }

    #[test]
    fn the_equal_parameter_d_node_joins_the_two_ends_of_each_p_node() {
        let (mut s, g, [d10, d11]) = ellipse_system();
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11).expect("a p node");
        let d = s.add_dp(AppPtr::from_addr(13), Some(p20), Some(p21)).expect("a d node");
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.d_nodes[d].kind, ConstraintKind(17));
        assert_eq!(s.d_nodes[d].rows, 1);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert_eq!((s.bonds[h1].g_node, s.bonds[h2].g_node), (g[0], g[1]));
        let data = s.p_nodes.equal_parameters[&d];
        assert_eq!(data.geometries, [g[0], g[2]]);
        assert_eq!(data.p_nodes, [p20, p21]);
        assert_eq!(s.p_nodes.nodes[p20].equal_parameters, vec![d]);
        assert_eq!(s.p_nodes.nodes[p21].equal_parameters, vec![d]);
        // The ellipse keeps one entry for the d node.
        assert_eq!(s.g_nodes[g[0]].app_d_nodes.iter().filter(|&&x| x == d).count(), 1);
        assert!(s.g_nodes[g[2]].app_d_nodes.contains(&d));
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_parameter_d_node::erase (slot 21) (0x46a9b0)")]
    fn the_erase_of_an_equal_parameter_d_node_stops_at_its_override() {
        let (mut s, g, [d10, d11]) = ellipse_system();
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10);
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11);
        let d = s.add_dp(AppPtr::from_addr(13), p20, p21).expect("a d node");
        // A d node of a different type and a slot with no row do not stop.
        s.stop_at_equal_parameter_override(d10, 21);
        s.stop_at_override(d, 51);
        s.stop_at_override(d, 21);
    }

    #[test]
    fn the_delete_sends_the_p_node_before_its_d_node() {
        // The record of e2_equal_parameter: erased_node(5, p) comes immediately before erased_node(1, d) of its d node.
        // The d node 11 goes first and keeps its bonds in the list of the ellipse.
        let (mut s, g, [d10, _]) = ellipse_system();
        let _ = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let _ = s.app.take_log();
        let app = s.delete();
        assert_eq!(
            app.take_log(),
            [
                "erased_node(1, 11)",
                "erased_node(5, 20)",
                "erased_node(1, 10)",
                "erased_node(0, 3)",
                "erased_node(0, 2)",
                "erased_node(0, 1)",
            ]
            .map(str::to_owned)
        );
    }

    #[test]
    fn fix_of_a_node_with_no_application_bit_changes_only_its_state() {
        let (mut s, g, [d10, _]) = ellipse_system();
        let (p, _) = s.make_parameter_node(g[0], d10).expect("a p node");
        let partition = s.partition_of(g[0]);
        s.fix_p_node(p);
        let node = &s.p_nodes.nodes[p];
        assert_eq!((node.fixed, node.flags, node.status), (FixedState::FIXED, FIXED_BIT, 0));
        let counts = s.partitions[partition].global_data.p_nodes;
        assert_eq!((counts.free, counts.fixed), (0, 1));
        s.fix_p_node(p);
        let node = &s.p_nodes.nodes[p];
        assert_eq!((node.fixed, node.flags), (FixedState::FREE, 0));
        assert!(s.app.take_log().is_empty());
    }

    /// `DCM2_equal_parameter_d_node::erase` (0x46a9b0): the two p nodes lose the d node, and the d node sends its
    /// callback.
    #[test]
    fn the_erase_of_an_equal_parameter_d_node_leaves_its_p_nodes() {
        let (mut s, g, [d10, d11]) = ellipse_system();
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11).expect("a p node");
        let d = s.add_dp(AppPtr::from_addr(13), Some(p20), Some(p21)).expect("a d node");
        assert_eq!(s.p_nodes.nodes[p20].equal_parameters, [d]);
        let _ = s.app.take_log();
        s.erase_d(d);
        assert!(s.p_nodes.nodes[p20].equal_parameters.is_empty());
        assert!(s.p_nodes.nodes[p21].equal_parameters.is_empty());
        assert!(!s.p_nodes.equal_parameters.contains_key(&d));
        assert!(s.app.take_log().contains(&"erased_node(1, 13)".to_owned()));
    }

    /// The erase of a p node erases the EQUAL_PARAMETER d node of the p node first (`erase_multi_way_constraints`,
    /// 0x63a820): its callback comes before the callback of the p node.
    #[test]
    fn the_erase_of_a_p_node_erases_its_equal_parameter_d_node_first() {
        let (mut s, g, [d10, d11]) = ellipse_system();
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let p21 = s.parameter_node(AppPtr::from_addr(21), g[0], d11).expect("a p node");
        let d = s.add_dp(AppPtr::from_addr(13), Some(p20), Some(p21)).expect("a d node");
        let _ = s.app.take_log();
        s.erase_application_p_node(p20);
        let log = s.app.take_log();
        let at = |x: &str| {
            log.iter()
                .position(|l| l == x)
                .unwrap_or_else(|| panic!("{x} in {log:?}"))
        };
        assert!(at("erased_node(1, 13)") < at("erased_node(5, 20)"));
        assert!(!s.d_nodes.contains(d));
        assert!(s.p_nodes.nodes[p21].equal_parameters.is_empty());
    }

    #[test]
    fn two_p_nodes_on_two_ellipses_give_no_d_node() {
        let (mut s, g, [d10, _]) = ellipse_system();
        s.app.shapes.insert(4, Shape::Ellipse([9.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        s.app.shapes.insert(5, Shape::Point([12.0, 0.0]));
        s.app.dimensions.insert(14, (DType::Coincident, 0.0));
        s.app.help_parameters.borrow_mut().insert((14, 4), 0.5);
        let e2 = s.add_g(AppPtr::from_addr(4)).expect("an ellipse");
        let point = s.add_g(AppPtr::from_addr(5)).expect("a point");
        let d14 = s.add_d(AppPtr::from_addr(14), point, e2).expect("a coincident");
        let p20 = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let p24 = s.parameter_node(AppPtr::from_addr(24), e2, d14).expect("a p node");
        let _ = s.app.take_log();
        assert_eq!(s.add_dp(AppPtr::from_addr(13), Some(p20), Some(p24)), None);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_erase_sends_the_callback_and_unlocks_the_end() {
        let (mut s, g, [d10, _]) = ellipse_system();
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let h = s.p_nodes.nodes[p].bond;
        s.d_nodes[d10].data.parameters[1]
            .as_mut()
            .expect("the end")
            .help
            .dword_28 = 1;
        s.erase_application_p_node(p);
        assert_eq!(s.app.take_log(), vec!["erased_node(5, 20)".to_owned()]);
        assert!(!s.p_nodes.nodes.contains(p));
        assert!(!s.p_nodes.by_bond.contains_key(&h));
        assert_eq!(s.d_nodes[d10].data.parameters[1].expect("the end").help.dword_28, 0);
        // The list of the ellipse stays, and the d node keeps its bit.
        assert!(s.p_nodes.by_g.contains_key(&g[0]));
        assert_eq!(s.d_nodes[d10].flags & D_HAS_P_NODE, D_HAS_P_NODE);
    }

    #[test]
    fn a_d_node_whose_p_node_was_erased_gets_a_new_p_node_after_the_search() {
        let (mut s, g, [d10, d11]) = ellipse_system();
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let other = s.parameter_node(AppPtr::from_addr(21), g[0], d11).expect("a p node");
        s.erase_application_p_node(p);
        let _ = s.app.take_log();
        assert_eq!(s.d_nodes[d10].flags & D_HAS_P_NODE, D_HAS_P_NODE, "the bit stays");
        // The search walks the list of the ellipse: the p node of d11 is not a p node of d10.
        assert_eq!(s.existing_p_node(g[0], d10), None);
        assert_eq!(s.existing_p_node(g[0], d11), Some(other));
        let q = s
            .parameter_node(AppPtr::from_addr(22), g[0], d10)
            .expect("a new p node");
        assert_ne!(q, other);
        assert_eq!(s.p_nodes.nodes[q].app, AppPtr::from_addr(22));
        assert!(s.app.take_log().is_empty());
        // A p node that is not on the bond of the d node: the search finds it in the list of the ellipse.
        let h = s.p_nodes.nodes[q].bond;
        s.p_nodes.by_bond.remove(&h);
        assert_eq!(s.existing_p_node(g[0], d10), Some(q));
    }

    #[test]
    fn a_term_goes_into_each_equation_and_a_second_add_removes_it() {
        let (mut s, g, [d10, _]) = ellipse_system();
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        s.app.equations.insert(30, (1, 0.0));
        s.app.equations.insert(33, (0, -0.5));
        let e30 = s.add_e(AppPtr::from_addr(30)).expect("a non-linear equation");
        let e33 = s.add_e(AppPtr::from_addr(33)).expect("a linear equation");
        let _ = s.app.take_log();
        assert_eq!(s.add_p_term(AppPtr::from_addr(31), e30, p), 1);
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.add_p_term(AppPtr::from_addr(34), e33, p), 1);
        assert_eq!(s.app.take_log().len(), 1, "one equation_constant_value");
        let terms: Vec<_> = s.p_nodes.nodes[p].terms.iter().map(|t| t.equation).collect();
        assert_eq!(terms, vec![e33, e30]);
        assert_eq!(s.add_p_term(AppPtr::from_addr(31), e30, p), 0);
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.p_nodes.e_terms[&e30], Vec::<Id<PNode>>::new());
        s.erase_p_terms_of_e(e33);
        assert!(s.p_nodes.nodes[p].terms.is_empty());
    }

    /// The p node statuses of `set_solved_statuses` have a port for an ellipse: `values_differ` gives the p node of an
    /// ellipse the internal status 12 or 13. The test erases the second COINCIDENT, because an ellipse with two points
    /// on it gives the code 23 of the local subdiagram (`ellipse_resolvable`, 0x9096c0), which has no port for an
    /// ellipse.
    #[test]
    fn a_solve_with_a_p_node_on_an_ellipse_gives_the_p_node_a_solved_status() {
        let (mut s, g, [d10, d11]) = ellipse_system();
        s.erase_d(d11);
        let partition = s.partition_of(g[0]);
        // No p node: no stop.
        s.stop_at_p_nodes_in(partition, "the walk of partition()", 0x6a_c5a0);
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        let _ = s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        assert!(matches!(s.p_nodes.nodes[p].s_status[0], 12 | 13));
    }

    #[test]
    fn the_clean_up_keeps_an_application_p_node_and_unlocks_its_end() {
        let (mut s, g, [d10, _]) = ellipse_system();
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d10).expect("a p node");
        s.d_nodes[d10].flags |= 0xE0;
        s.d_nodes[d10].data.parameters[1]
            .as_mut()
            .expect("the end")
            .help
            .dword_28 = 1;
        s.clean_up_p_nodes_of_d(d10);
        assert!(s.p_nodes.nodes.contains(p), "the bit 3 of +184 keeps the node");
        s.clean_up_p_nodes_of_g(g[0]);
        assert_eq!(s.d_nodes[d10].flags, D_HAS_P_NODE);
        assert_eq!(s.d_nodes[d10].data.parameters[1].expect("the end").help.dword_28, 0);
        // A node with no bit 3 goes, with no callback because it has no bit 0.
        s.p_nodes.nodes[p].flags = 0;
        s.clean_up_p_nodes_of_d(d10);
        assert!(!s.p_nodes.nodes.contains(p));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    #[should_panic(expected = "find_bond_on_family")]
    fn a_geometry_that_is_not_of_the_d_node_stops() {
        let (mut s, g, [d10, _]) = system();
        let _ = s.parameter_node(AppPtr::from_addr(20), g[2], d10);
    }
}
