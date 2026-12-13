//! The satisfied statuses of the API (task S.3): `DCM2_d_node::model_satisfied` (slot 259, 0x6fc570) and the check
//! of a model, `DCM2_model_satisfied::check` (0x6fdc80).
//!
//! `DCM_d_satisfied` asks slot 259 of one d node. `DCM_model_satisfied` and `DCM_degree_of_singularity` ask each
//! node of each partition: `check_dl` (0x6f9200) the d nodes, `check_rl` (0x6f9420) the r nodes, and `check_el`
//! (0x6f97d0) the e nodes. Each status goes onto one stack of `DCM2_model_satisfied_data` ([`ModelSatisfiedData`]).
//! Then `ret` (0x6f9090) sends the statuses of the stacks of the failures (`output_satisfied_status`, slot 49) and
//! gives the result.
//!
//! The port has no rigid set g node (`DCM2_g_node::my_set` gives null, refer to [`System::my_set`]). The high-level
//! PGM d nodes of the main partition get slot 51 of the profile manager (manager globals +344) at the end of
//! `check_dl` (refer to `check_high_level`).

pub(super) mod help_points;

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::enums::SatisfiedStatus;
use dcm_types::ffi;

use super::no_cache::LineRead;
use super::nodes::{DNode, FixedState, GNode, RNode};
use super::p_node::{EqualParameterD, PNode};
use super::patterns::lpattern_value;
use super::queries::Walked;
use super::{Partition, System};
use crate::construct::bond::BondData;
use crate::construct::identical::equal_radii;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// `DCM_SS_NOT_SATISFIED`
pub const SS_NOT_SATISFIED: i32 = 1;
/// `DCM_SS_UNSUPPORTED_TYPE`
pub const SS_UNSUPPORTED_TYPE: i32 = 2;
/// `DCM_SS_SATISFIED`
pub const SS_SATISFIED: i32 = 3;
/// `DCM_SS_HELP_POINTS_NOT_SATISFIED`
pub const SS_HELP_POINTS_NOT_SATISFIED: i32 = 4;
/// `DCM_SS_NOT_CHECKED`
pub const SS_NOT_CHECKED: i32 = 5;

/// Option 10275 (`FMS_FAST_QUIT`, default 0): the check of a model stops at the first failure (the byte +5280 of
/// the data).
const FAST_QUIT: i32 = 10_275;

/// The type bits of a geometry that `use_hps` (0x6f7030) and the transform reads of `satisfied` skip.
const NOT_PLAIN_GEOMETRY: u32 = 0x0A70_3800;

/// The global fixed state of a free node (`DCM2_g_node::global_fixed_state`, 0x5e6490).
const GLOBALLY_FREE: i32 = 2;

/// The bit 0x20 of the dimension data flags (+120): `DCM2_frustum_wrapper::d_satisfied_status` (0x560230) and
/// `r_satisfied_status` (0x560260) send no callback with it.
const DATA_NO_OUTPUT: u32 = 0x20;

/// The bit 2 of the flag word of an equation (+20): `DCM2_frustum_wrapper::e_satisfied_status` (0x560290) sends no
/// callback with it.
const EQUATION_NO_OUTPUT: u32 = 0x4;

/// The type bits of a circle (0x404): `DCM2_geometries_patterned` (0x5c1c20) lets two circles of different types
/// through its type test.
const CIRCLE_BITS: u32 = 0x404;

/// A saved pattern of `flag_patterns` (0x6fd650): an entry of `DCM2_pattern_gs_and_values` (0x18 bytes, the add at
/// 0x6f85f0). The port keeps only the linear patterns, thus the sense (+16, 1) and the byte +20 (`sense_determined`,
/// `false`) have no reader.
#[derive(Clone, Copy, Debug)]
struct SavedPattern {
    /// The pattern node (+0)
    node: Id<GNode>,
    /// `pattern_value(true)` (slot 86) before the check (+8)
    value: f64,
}

/// `DCM2_model_satisfied_data`: the five stacks of the nodes by status (0x6f8bd0). Each push puts the node at the top
/// of its stack, thus `ret` reads each stack from the last push.
#[derive(Clone, Default, PartialEq, Eq, Debug)]
pub struct ModelSatisfiedData {
    /// The stack of `DCM_SS_SATISFIED` (+1024 thru +1048)
    pub satisfied: Vec<Walked>,
    /// The stack of `DCM_SS_HELP_POINTS_NOT_SATISFIED` (+2080 thru +2104)
    pub help_points: Vec<Walked>,
    /// The stack of `DCM_SS_NOT_SATISFIED` (+3136 thru +3160)
    pub not_satisfied: Vec<Walked>,
    /// The stack of `DCM_SS_NOT_CHECKED` (+4192 thru +4216)
    pub not_checked: Vec<Walked>,
    /// The stack of `DCM_SS_UNSUPPORTED_TYPE` (+5248 thru +5272)
    pub unsupported: Vec<Walked>,
}

impl ModelSatisfiedData {
    /// `DCM2_model_satisfied_data::push(v, status)` (0x6f8bd0). A status that is not a value of the enum goes onto no
    /// stack. O(1) amortized.
    pub fn push(&mut self, v: Walked, status: i32) {
        let stack = match status {
            SS_NOT_SATISFIED => &mut self.not_satisfied,
            SS_UNSUPPORTED_TYPE => &mut self.unsupported,
            SS_SATISFIED => &mut self.satisfied,
            SS_HELP_POINTS_NOT_SATISFIED => &mut self.help_points,
            SS_NOT_CHECKED => &mut self.not_checked,
            _ => return,
        };
        stack.push(v);
    }

    /// The test of `DCM2_idim_sys_manager::model_satisfied` (0x6fdd40) after each partition with option 10275: one of
    /// the stacks of the failures is not empty. O(1).
    #[must_use]
    pub fn has_failures(&self) -> bool {
        !(self.unsupported.is_empty() && self.not_satisfied.is_empty() && self.help_points.is_empty())
    }

    /// The result of `ret` (0x6f9090): `DCM_SS_NOT_SATISFIED` if the stack of the failures is not empty, else
    /// `DCM_SS_HELP_POINTS_NOT_SATISFIED`, else `DCM_SS_UNSUPPORTED_TYPE`, else `DCM_SS_SATISFIED`. O(1).
    #[must_use]
    pub fn result(&self) -> i32 {
        if !self.not_satisfied.is_empty() {
            SS_NOT_SATISFIED
        } else if !self.help_points.is_empty() {
            SS_HELP_POINTS_NOT_SATISFIED
        } else if !self.unsupported.is_empty() {
            SS_UNSUPPORTED_TYPE
        } else {
            SS_SATISFIED
        }
    }
}

/// Convert a `DCM_satisfied_status` value to the enum of the callbacks.
///
/// # Panics
///
/// For a value that is not a status.
fn satisfied_status(status: i32) -> SatisfiedStatus {
    SatisfiedStatus::try_from(ffi::DCM_satisfied_status(status)).expect("a DCM_satisfied_status value")
}

/// `DCM2_check_alignment_against_bit_1_of_root(flag, root, fallback)` (0x85bd20). O(1).
///
/// A root less than 1 (`sub eax, 1` with `js`) gives `!fallback`. Else the flag selects the bit 0 of the root
/// (`true`) or the bit 0 of root − 1 (`false`).
#[must_use]
pub const fn check_alignment_against_bit_1_of_root(flag: bool, root: i32, fallback: bool) -> bool {
    let less = root.wrapping_sub(1);
    if less < 0 {
        return !fallback;
    }
    if flag { root & 1 != 0 } else { less & 1 != 0 }
}

impl<F: Application> System<F> {
    /// The three g nodes of the test of slot 146: the two ends, and the third geometry of SYMMETRIC (+312) and of
    /// MIDPOINT (+320). O(1).
    fn rigid_test_nodes(&self, d: Id<DNode>) -> Vec<Id<super::nodes::GNode>> {
        let node = &self.d_nodes[d];
        let mut nodes: Vec<_> = node.bonds.iter().map(|&h| self.bonds[h].g_node).collect();
        if matches!(node.kind, ConstraintKind::SYMMETRIC | ConstraintKind::MIDPOINT) {
            nodes.push(node.extra[0].expect("a SYMMETRIC or a MIDPOINT d node keeps its third geometry"));
        }
        nodes
    }

    /// The set walk of the slots 146 (`application_between_rigid`): `true` if, for some choice of a node or one of
    /// its split children (`DCM2_g_node::child(k)` from the index 0) for each of `nodes`, the set (`my_set`) of the
    /// choice of the first node is not null, is not a system set (slot 55), has the type 10 or `any_type`, and is the
    /// set of each other choice. O(Πc) in the counts of the children.
    #[must_use]
    pub fn nodes_in_one_set(&self, nodes: &[Id<GNode>], any_type: bool) -> bool {
        let choices = |g: Id<GNode>| {
            let mut all = vec![g];
            if let Some(children) = self.split_nodes.children.get(&g) {
                all.extend(children.iter().copied());
            }
            all
        };
        let Some((&first, others)) = nodes.split_first() else {
            return false;
        };
        choices(first).into_iter().any(|a| {
            let Some(set) = self.my_set(a) else {
                return false;
            };
            let usable = !self.system_node(set) && (any_type || self.geometry(set).kind.0 == 10);
            usable
                && others
                    .iter()
                    .all(|&g| choices(g).into_iter().any(|b| self.my_set(b) == Some(set)))
        })
    }

    /// `application_between_rigid()` (slot 146) of a d node: `true` if the application does not check the d node in
    /// a model check with `all` false. O(1).
    ///
    /// The base (0x6fa4c0) gives `false` for a d node with a variable (+128, `DCM2_v_node::variable_g`). The base,
    /// SYMMETRIC (0x6fa020, with the axis +312), and MIDPOINT (0x6f9ea0, with the midpoint +320) give `true` if no
    /// node has the global fixed state 2 (free). Else they give `true` only if the nodes (or their split children) are
    /// in one set that is not a system set ([`Self::nodes_in_one_set`]): a rigid set (the type 10), or for the base
    /// and a d node type that is not 0, a set of each type. A PATTERNED d node
    /// uses its own slot 146 (0x6fa1a0), and so do an EQUAL_DISTANCE (0x6fa240) and an EQUAL_PARAMETER of
    /// `DCM_add_dp` (0x6fa420).
    ///
    /// # Panics
    ///
    /// For a different override of slot 146: task S.3.
    #[must_use]
    pub fn d_application_between_rigid(&self, d: Id<DNode>) -> bool {
        if let Some(data) = self.patterned_d(d) {
            return self.patterned_application_between_rigid(d, data.pattern);
        }
        let kind = self.d_nodes[d].kind;
        if kind == ConstraintKind::EQUAL_DISTANCE {
            return self.equal_distance_application_between_rigid(d);
        }
        if let Some(equal) = self.p_nodes.equal_parameters.get(&d).copied() {
            return self.equal_parameter_application_between_rigid(d, equal);
        }
        let three = matches!(kind, ConstraintKind::SYMMETRIC | ConstraintKind::MIDPOINT);
        if !three {
            self.stop_at_override(d, 146);
            if self.dimension_has_variable(d) {
                return false;
            }
        }
        let nodes = self.rigid_test_nodes(d);
        if nodes.iter().all(|&g| self.global_fixed_state(g) != GLOBALLY_FREE) {
            return true;
        }
        // The base accepts a set of each type for a d node type that is not 0 (a DISTANCE).
        self.nodes_in_one_set(&nodes, !three && kind.0 != 0)
    }

    /// `DCM2_equal_distance_d_node::application_between_rigid()` (slot 146, 0x6fa240) of the EQUAL_DISTANCE `d`:
    /// `true` if g1, g2, g3 (+312), and g4 (+320) have no global fixed state 2 (free), in this sequence. Else the
    /// result is `true` only if the four nodes (or their split children) are in one rigid set of the type 10
    /// ([`Self::nodes_in_one_set`]). O(1).
    fn equal_distance_application_between_rigid(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        let [g3, g4] = node
            .extra
            .map(|g| g.expect("an EQUAL_DISTANCE d node keeps g3 (+312) and g4 (+320)"));
        let nodes = [g1, g2, g3, g4];
        if nodes.iter().all(|&g| self.global_fixed_state(g) != GLOBALLY_FREE) {
            return true;
        }
        self.nodes_in_one_set(&nodes, false)
    }

    /// `DCM2_equal_parameter_d_node::application_between_rigid()` (slot 146, 0x6fa420) of the EQUAL_PARAMETER `d` of
    /// `DCM_add_dp`: `true` if the two p nodes (+328, +336) are fixed (+248 is 0). Else `true` only if `my_set` of the
    /// two ends, of g3 (+312), and of g4 (+320) is the same set, which is not null. The original does not test the
    /// type of the set. O(d) in the depth of the sets.
    fn equal_parameter_application_between_rigid(&self, d: Id<DNode>, equal: EqualParameterD) -> bool {
        let fixed = |p: Id<PNode>| self.p_nodes.nodes[p].fixed == FixedState::FIXED;
        if equal.p_nodes.into_iter().all(fixed) {
            return true;
        }
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let [g3, g4] = equal.geometries;
        let Some(set) = self.my_set(g1) else {
            return false;
        };
        [g2, g3, g4].into_iter().all(|g| self.my_set(g) == Some(set))
    }

    /// `DCM2_patterned_d_node::application_between_rigid()` (slot 146, 0x6fa1a0) of the PATTERNED d node `d` with the
    /// pattern node `pattern`: `false` if one of the two ends, the pattern node, or the reference of the pattern
    /// (`pattern_reference`, +528) has the global fixed state 2 (free), in this sequence. Else `true`. O(1).
    fn patterned_application_between_rigid(&self, d: Id<DNode>, pattern: Id<GNode>) -> bool {
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let reference = self.g_nodes[pattern]
            .pattern
            .as_ref()
            .expect("a pattern node has a reference")
            .reference;
        [g1, g2, pattern, reference]
            .into_iter()
            .all(|g| self.global_fixed_state(g) != GLOBALLY_FREE)
    }

    /// `DCM2_r_node::application_between_rigid()` (slot 146, 0x6f9de0). O(1).
    ///
    /// An r node with a variable (+128, `DCM_add_vr`) gives `false`. A fixed node (+140 is 0) with no lock fixing
    /// ([`Self::fixing_by_lock`], 0x5e5670, which the original asks only for a fixed node) gives `true`. Else the
    /// result is `true` only if the node or a split child is in a rigid set of the type 10 that is not a system set
    /// ([`Self::nodes_in_one_set`]). The lock r node and the other r node classes use this slot of the base class
    /// (the vtables 0xe0fa80, 0xe11670, 0xe110f8, and 0xe0fff8).
    #[must_use]
    pub fn r_application_between_rigid(&self, r: Id<RNode>) -> bool {
        if self.r_nodes[r].variable.is_some() {
            return false;
        }
        !self.r_application_calls_my_set(r) || self.nodes_in_one_set(&[self.radius_bond_owner(r)], false)
    }

    /// Return `true` if slot 146 of the r node `r` ([`Self::r_application_between_rigid`], 0x6f9de0) gets to the
    /// loop of `my_set`: an r node with no variable whose g node is not fixed, or is fixed by a lock. O(1).
    #[must_use]
    fn r_application_calls_my_set(&self, r: Id<RNode>) -> bool {
        if self.r_nodes[r].variable.is_some() {
            return false;
        }
        // The g node of the list of the radius bond (`*(*(r +120) +8) +24`), not the geometry node +240.
        let g = self.radius_bond_owner(r);
        let fixed = self.g_nodes[g].fixed == FixedState::FIXED;
        !fixed || self.fixing_by_lock(g)
    }

    /// `DCM2_d_node::model_satisfied()` (slot 259, 0x6fc570) of the base class: a `DCM_satisfied_status`. The caller
    /// sets the resolutions of the query in the manager globals. O(1).
    ///
    /// 1. Slot 168 (`a_high_level_pgm_d_node`) gives `false`: the port has no high level d node.
    /// 2. A directed distance (`DCM2_d_node::directed_distance` 1, 2, or 3) uses
    ///    `fixed_direction_distance_satisfied` (0x6faa70).
    /// 3. A PATTERNED d node (slot 219) uses `patterned_d_node_satisfied_in_ms` (0x6f7120), and a SYMMETRIC (slot
    ///    226) uses `DCM2_geometries_symmetric` and the pp alignment (`symmetric_model_satisfied`).
    /// 4. `use_hps` (0x6f7030): a help point of the dimension data (`help_point_available`, +32 for g1 and +40 for
    ///    g2) at an end with none of the type bits 0xA703800. The help point path measures the help points (refer to
    ///    the module `help_points`).
    /// 5. With `imply_aligned_parallel` (0x417340) or `directly_pp_aligned` (0x417400: PARALLEL, PERPENDICULAR,
    ///    SYMMETRIC, or a circular pattern), and a pp alignment a of the data more than 1 (an unsigned compare), slot
    ///    172 (`direction(true, true)`) of g1 and then of g2 gives d1 and d2. A PERPENDICULAR uses m = d1 × d2, the
    ///    other types m = d1 · d2. With a = 5 for a PERPENDICULAR, or a = 2 for the other types, the test is m > A,
    ///    else A > m (A the angular resolution). The result is 1 if the test is `false`.
    /// 6. The result is 3 if slot 107 (`satisfied(0, 0, false)`, [`Self::d_node_satisfied`]) is `true`, else 1.
    ///
    /// # Panics
    ///
    /// For a PATTERNED d node with no pattern data, and for the panics of the path 2 (with help points), of the paths of a PATTERNED and of
    /// a SYMMETRIC d node, of the help point path, of the EQUAL_DISTANCE override of slot 259 (0x6fc300), and of
    /// [`Self::d_node_satisfied`] (task S.3).
    #[must_use]
    pub fn d_model_satisfied(&self, d: Id<DNode>) -> i32 {
        if self.d_nodes[d].kind == ConstraintKind::EQUAL_DISTANCE {
            return self.equal_distance_model_satisfied(d);
        }
        // Slot 259 of a `DCM2_equal_derivative_d_node` (0x6fb690).
        if self.equal_derivative_class(d).is_some() {
            return self.equal_derivative_model_satisfied(d);
        }
        self.stop_at_override(d, 259);
        let node = &self.d_nodes[d];
        if self.d_directed_distance(d).0 != 0 {
            return self.fixed_direction_distance_satisfied(d);
        }
        if self.patterned_d(d).is_some() {
            return if self.patterned_satisfied_in_check(d) {
                SS_SATISFIED
            } else {
                SS_NOT_SATISFIED
            };
        }
        assert!(
            node.kind != ConstraintKind::PATTERNED,
            "patterned_d_node_satisfied_in_ms (0x6f7120) of a PATTERNED d node with no pattern data comes with task S.3"
        );
        if node.kind == ConstraintKind::SYMMETRIC {
            return self.symmetric_model_satisfied(d);
        }
        if self.use_help_points(d) {
            return self.help_points_model_satisfied(d);
        }
        if !self.model_pp_aligned(d) {
            return SS_NOT_SATISFIED;
        }
        if self.d_node_satisfied(d) {
            SS_SATISFIED
        } else {
            SS_NOT_SATISFIED
        }
    }

    /// The SYMMETRIC path of `DCM2_d_node::model_satisfied` (0x6fc570, decompiled lines 148 thru 181): slot 226
    /// (`symmetric_d_node`) gives the d node. O(1).
    ///
    /// 1. With a and b the geometries of the two bonds, the axis X (slot 287, `symmetry_axis`, +312), and the
    ///    resolutions L and A of the check (manager globals +88 and +96): `DCM2_geometries_symmetric(a, b, X, L, A)`
    ///    ([`super::symmetric::geometries_symmetric`]) `false` gives `DCM_SS_NOT_SATISFIED` (1).
    /// 2. The pp alignment p of the dimension data (slot 40): 0 gives `DCM_SS_SATISFIED` (3).
    /// 3. Else d1 and d2, the directions of a and b (slot 172 with `(1, 1)`, in this sequence), and r =
    ///    `DCM2_gm_reflect_dir(d1, X)` (slot 52 of X with `(true, true)`). The flag is `r % d2 > −A` (the scalar
    ///    product, `comisd` with `seta`).
    /// 4. p = 1: `DCM2_check_alignment_against_bit_1_of_root(flag, root(1), false)` (0x85bd20,
    ///    [`check_alignment_against_bit_1_of_root`]). Else the flag XOR (p ≠ 2). `false` gives 1, else 3.
    ///
    /// Measured with `gdb` in the generated CAD models 2837, 1498, 3113, and 2397 (each in `DCM_model_satisfied` and
    /// `DCM_degree_of_singularity`): two SYMMETRIC d nodes of two points and one of two lines, each with a line as the
    /// axis, give `DCM2_geometries_symmetric` 1, p = 0, and the result 3.
    ///
    /// # Panics
    ///
    /// For the geometry types of `DCM2_geometries_symmetric` that the port does not have (the parametric curves and
    /// the types 5 and 6, task S.3).
    fn symmetric_model_satisfied(&self, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        let axis = node.extra[0].expect("a SYMMETRIC d node has its axis at +312");
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let (a, b, x) = (self.bond_geometry(g1), self.bond_geometry(g2), self.bond_geometry(axis));
        let symmetric =
            super::symmetric::geometries_symmetric(&a, &b, &x, r.linear, r.angular, &view).unwrap_or_else(|| {
                panic!(
                    "DCM2_geometries_symmetric (0x5c9eb0) of the types {} and {} in DCM2_d_node::model_satisfied \
                     (0x6fc570) comes with task S.3",
                    a.kind.0, b.kind.0
                )
            });
        if !symmetric {
            return SS_NOT_SATISFIED;
        }
        let data = &node.data;
        let alignment = data.pp_alignment();
        if alignment == 0 {
            return SS_SATISFIED;
        }
        let d1 = a.direction(&view);
        let d2 = b.direction(&view);
        let reflected = crate::construct::three_ended::reflect_dir(d1, x.line_direction(&view, true, true));
        let flag = reflected.dot(d2) > -r.angular;
        let aligned = if alignment == 1 {
            check_alignment_against_bit_1_of_root(flag, data.root(1), false)
        } else {
            flag ^ (alignment != 2)
        };
        if aligned { SS_SATISFIED } else { SS_NOT_SATISFIED }
    }

    /// `fixed_direction_distance_satisfied(d, n)` (0x6faa70, static) of `DCM2_d_node::model_satisfied` (0x6fc570) for
    /// a directed distance. O(1).
    ///
    /// With no help point at an end (`use_hps`, [`Self::use_help_points`]), the result is 3 if slot 107
    /// (`satisfied(1, 0, false)`, the option 1) gives `true`, else 1. The direction n (u for the type 1) is read only
    /// with help points.
    ///
    /// # Panics
    ///
    /// For a help point at an end (the turning points of the two ends on a line with the direction n, and the half
    /// spaces): task S.3. Also as [`Self::d_node_satisfied_option`].
    fn fixed_direction_distance_satisfied(&self, d: Id<DNode>) -> i32 {
        assert!(
            !self.use_help_points(d),
            "the help points of fixed_direction_distance_satisfied (0x6faa70) come with task S.3"
        );
        if self.d_node_satisfied_option(d, 1) {
            SS_SATISFIED
        } else {
            SS_NOT_SATISFIED
        }
    }

    /// `use_hps(d)` (0x6f7030): an end with none of the type bits 0xA703800 has a help object in its end of the
    /// dimension data (+32 for g1, +40 for g2). The two ends have no t node. O(1).
    fn use_help_points(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let data = &node.data;
        node.bonds.iter().enumerate().any(|(i, &h)| {
            let plain = self.geometry(self.bonds[h].g_node).type_bit & NOT_PLAIN_GEOMETRY == 0;
            plain && (data.parameters[i].is_some() || data.vectors[i].is_some())
        })
    }

    /// The pp alignment test of `DCM2_d_node::model_satisfied` (0x6fc570, decompiled lines 293 thru 331): `false` if
    /// the alignment of the directions fails. O(1).
    fn model_pp_aligned(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let directly = matches!(node.kind.0, 4 | 5 | 9) || self.patterned_d(d).is_some_and(|data| data.circular);
        if !(self.imply_aligned_parallel(d) || directly) {
            return true;
        }
        let alignment = node.data.pp_alignment() as u32;
        if alignment <= 1 {
            return true;
        }
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        for g in [g1, g2] {
            self.record_line_reads(g, &[LineRead::Direction]);
        }
        let view = self.bond_globals().view;
        let quiet = |g| crate::construct::geometry::BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        };
        let (d1, d2) = (
            quiet(g1).line_direction(&view, true, true),
            quiet(g2).line_direction(&view, true, true),
        );
        let a = self.globals.resolutions.angular;
        let (m, reversed) = match node.kind {
            ConstraintKind::PERPENDICULAR => (d1.cross(d2), alignment == 5),
            ConstraintKind::SYMMETRIC | ConstraintKind::PATTERNED => {
                unreachable!("model_satisfied (0x6fc570) tests a SYMMETRIC or a PATTERNED d node before this test")
            }
            _ => (d1.dot(d2), alignment == 2),
        };
        if reversed { m > a } else { a > m }
    }

    /// `DCM2_model_satisfied::check(data, all, linear, size)` (0x6fdc80) of the partition `p`. O(n) in the nodes of
    /// the partition.
    ///
    /// The manager globals get the linear resolution `linear` and the angular resolution `linear / size` (+88 and +96)
    /// during the check. `flag_patterns` (0x6fd650) marks the d nodes of the patterns that fail, and writes a value
    /// into each other pattern (refer to `flag_patterns`). Then `check_dl`, and if it gives `true` or the fast quit
    /// is off, `check_rl`, and in the same way `check_el`. Each check walks its list from the head, and pushes a
    /// status for each node:
    ///
    /// - A d node: with `all` false and slot 146 `true` ([`Self::d_application_between_rigid`]), 5
    ///   (`DCM_SS_NOT_CHECKED`). Else 1 for a d node with the flag of `flag_patterns`, else slot 259
    ///   ([`Self::d_model_satisfied`]).
    /// - An r node: with `all` false and slot 146 `true` ([`Self::r_application_between_rigid`]), 5. Else 3 if slot
    ///   107 (`satisfied(1, 0, false)`, [`Self::r_node_satisfied`]) is `true`, else 1.
    /// - An e node: 3 if slot 107 ([`Self::e_node_satisfied`]) is `true`, else 1.
    ///
    /// With the fast quit (option 10275), a status that is not 3 or 5 stops the check. After the d nodes, `check_dl`
    /// asks the profile manager for the high-level list (+2392) of the main partition (refer to
    /// `check_high_level`).
    ///
    /// # Panics
    ///
    /// For a circular pattern in `flag_patterns` (task S.3), and for the panics of the measures.
    pub fn check_model(&mut self, p: Id<Partition>, all: bool, linear: f64, size: f64, data: &mut ModelSatisfiedData) {
        let fast_quit = self.globals.options.flag(FAST_QUIT);
        let kept = self.globals.resolutions;
        self.globals.resolutions.linear = linear;
        self.globals.resolutions.angular = linear / size;
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        let (failed, saved) = self.flag_patterns(&dimensions);
        // The rule of the three checks: a status that is not 3 or 5 (or a node after a failure) reads the fast quit.
        let next = |ok: &mut bool, status: i32| -> bool {
            if !matches!(status, SS_SATISFIED | SS_NOT_CHECKED) || !*ok {
                *ok = fast_quit;
                return !fast_quit;
            }
            true
        };
        let mut ok = true;
        let has_dimensions = !dimensions.is_empty();
        for d in dimensions {
            let status = if !all && self.d_application_between_rigid(d) {
                SS_NOT_CHECKED
            } else if failed.contains(&d) {
                SS_NOT_SATISFIED
            } else {
                self.d_model_satisfied(d)
            };
            data.push(Walked::D(d), status);
            if !next(&mut ok, status) {
                ok = false;
                break;
            }
        }
        // The end of `check_dl` (LABEL_21): a partition with no d node returns at the start (0x6f9220), and a stop of
        // the fast quit does not come here.
        let stopped = fast_quit && !ok;
        if !stopped && has_dimensions && p == self.main {
            ok = self.check_high_level(ok, next);
        }
        if ok || !fast_quit {
            ok = true;
            let radii = self.partitions[p]
                .radii
                .map(|l| nodes_of(&self.r_nodes, &self.r_lists, l));
            for r in radii.unwrap_or_default() {
                let status = if !all && self.r_application_between_rigid(r) {
                    SS_NOT_CHECKED
                } else if self.r_node_satisfied(r) {
                    SS_SATISFIED
                } else {
                    SS_NOT_SATISFIED
                };
                data.push(Walked::R(r), status);
                if !next(&mut ok, status) {
                    ok = false;
                    break;
                }
            }
            if ok || !fast_quit {
                ok = true;
                let equations = self.partitions[p]
                    .equations
                    .map(|l| nodes_of(&self.e_nodes, &self.e_lists, l));
                for e in equations.unwrap_or_default() {
                    let status = if self.e_node_satisfied(e) {
                        SS_SATISFIED
                    } else {
                        SS_NOT_SATISFIED
                    };
                    data.push(Walked::E(e), status);
                    if !next(&mut ok, status) {
                        break;
                    }
                }
            }
        }
        self.globals.resolutions = kept;
        self.restore_pattern_values(saved);
        self.send_frustum_reads();
    }

    /// The end of `DCM2_model_satisfied::check_dl` (LABEL_21, 0x6f9358): slot 51 of the registered profile manager
    /// (manager globals +344) for each node of the high-level list (+2392), from the head. `ok` is the result of the
    /// d nodes, and `next` is the rule of the fast quit of [`Self::check_model`]. The result is the new `ok`, which is
    /// also the result of `check_dl`. O(h) in the high-level d nodes.
    ///
    /// The arguments of slot 51 are the node, the linear resolution of the manager globals (+88), and its quotient by
    /// the angular resolution (+96, `divsd` at 0x6f93d4). With the answer `true`, a status other than 0 goes onto
    /// its stack (0x6f9400). Then each answer reads the status (0x6f93e3): a status that is not 3 or 5 makes the
    /// result `false`, and with the fast quit (+5280) it stops the walk.
    ///
    /// The port keeps no high-level d node on the stacks of [`ModelSatisfiedData`]: `ret` (0x6f9090) and the result
    /// read only the stacks of the failures, thus the statuses 3 and 5 have no reader.
    ///
    /// # Panics
    ///
    /// For a failure status (1, 2, or 4) with the answer `true`: `ret` sends it through slot 49 of the node,
    /// `DCM2_d_node::output_satisfied_status` (0x6f9cc0), whose high-level branch (slot 82 of the high frustum
    /// wrapper at manager globals +208) has no port.
    fn check_high_level(&self, mut ok: bool, next: impl Fn(&mut bool, i32) -> bool) -> bool {
        let Some(manager) = self.pgm.shared_manager() else {
            return ok;
        };
        let r = self.globals.resolutions;
        for h in self.pgm.order.clone() {
            let (answered, status) = manager.high_level_satisfied(h, r.linear, r.linear / r.angular);
            if answered
                && matches!(
                    status,
                    SS_NOT_SATISFIED | SS_UNSUPPORTED_TYPE | SS_HELP_POINTS_NOT_SATISFIED
                )
            {
                crate::pgm::not_ported(
                    "a failure status of slot 51 for a high-level PGM d node in DCM2_model_satisfied::check_dl: the \
                     output of DCM2_d_node::output_satisfied_status through slot 82 of the high frustum wrapper \
                     (0x6f9cc0)",
                    0x6f_9400,
                );
            }
            if !next(&mut ok, status) {
                return false;
            }
        }
        ok
    }

    /// `DCM2_model_satisfied::flag_patterns()` (0x6fd650) on the dimension list `dimensions` of a check: the PATTERNED
    /// d nodes whose patterns fail, and the saved values of the patterns that the function changes. O(d), plus the
    /// measures.
    ///
    /// 1. Each PATTERNED d node (slot 219) of the list, from the head, whose pattern has no value of the application
    ///    (slot 105, the byte +400) goes into the group of its pattern node. The first d node of a pattern makes the
    ///    group, and the pattern node gets the flag of the function.
    /// 2. The groups go from the last group made to the first, and the d nodes of a group from the last d node added
    ///    to the first (the two stacks of the original). A linear pattern (the type 16) gives
    ///    [`Self::pattern_value_from_d_nodes`] (`DCM2_pattern_g_and_ds::cv_linear`, 0x6f7260).
    /// 3. With a value, `DCM2_pattern_gs_and_values::add` (0x6f85f0) saves slot 86 (`pattern_value(true)`), the sense
    ///    (slot 96, 1 for a linear pattern), and slot 102 (`sense_determined`, `false` for a linear pattern). Then slot
    ///    211 (`initialise_pattern_value`) writes the value. Slot 99 of a linear pattern gives no circular pattern,
    ///    thus `init_sense` does not occur.
    /// 4. With no value, each d node of the group gets the flag of the check (slot 18, the base `set_flag`): the
    ///    check gives `DCM_SS_NOT_SATISFIED` for it.
    ///
    /// # Panics
    ///
    /// For a circular pattern (`DCM2_pattern_g_and_ds::cv_circular`, 0x6f7560, task S.3), and for the panics of
    /// [`Self::pattern_value_from_d_nodes`].
    fn flag_patterns(&mut self, dimensions: &[Id<DNode>]) -> (HashSet<Id<DNode>>, Vec<SavedPattern>) {
        let mut groups: Vec<(Id<GNode>, Vec<Id<DNode>>)> = Vec::new();
        for &d in dimensions {
            let Some(pattern) = self.patterned_d(d).map(|data| data.pattern) else {
                continue;
            };
            if self.geometry(pattern).pattern.is_some_and(|data| data.app_supplies) {
                continue;
            }
            match groups.iter_mut().find(|group| group.0 == pattern) {
                Some(group) => group.1.push(d),
                None => groups.push((pattern, vec![d])),
            }
        }
        let mut failed = HashSet::new();
        let mut saved = Vec::new();
        for (pattern, members) in groups.into_iter().rev() {
            let members: Vec<Id<DNode>> = members.into_iter().rev().collect();
            assert!(
                self.geometry(pattern).kind == GeometryKind::LINEAR_PATTERN,
                "DCM2_pattern_g_and_ds::cv_circular (0x6f7560) of flag_patterns (0x6fd650) comes with task S.3"
            );
            if let Some(value) = self.pattern_value_from_d_nodes(pattern, &members) {
                saved.push(SavedPattern {
                    node: pattern,
                    value: self.pattern_value(pattern, true),
                });
                self.initialise_pattern_value(pattern, value);
            } else {
                failed.extend(members);
            }
        }
        (failed, saved)
    }

    /// `DCM2_pattern_g_and_ds::cv_linear(&value)` (0x6f7260) of the linear pattern node `pattern` and its PATTERNED d
    /// nodes `members`, in the sequence of the stack: the common value of the pattern, or `None` (the result 0). L
    /// and A are the linear and the angular resolutions of the check (manager globals +88 and +96). O(n) in the d
    /// nodes.
    ///
    /// For each d node with the geometries g1 and g2 of its two ends:
    ///
    /// 1. Slot 214 of the pattern (`set_fdirection`, 0x5b0870) writes slot 52 (`line_direction(true, true)`) of the
    ///    reference into the axis (+408). The pattern keeps this axis after the check.
    /// 2. Two lines with `A > |d1 × d2|` (the directions of g2 and then g1) and `L > |(p1 − p2) × d1|` (the direction
    ///    of g1, then the base points of g2 and g1, slot 51) give no value: the loop goes to the next d node.
    /// 3. Else [`lpattern_value`] of `DCM2_bond_data(g1, g2, pattern, data)` (0x2bc3c0), with the multiplier of
    ///    `(g2, g1)`. No value gives `None`. The first value is the value of the pattern. A value with
    ///    `|v − value| > L` gives `None`.
    ///
    /// With no value from the loop, the result is 0.0.
    fn pattern_value_from_d_nodes(&mut self, pattern: Id<GNode>, members: &[Id<DNode>]) -> Option<f64> {
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let reference = self.g_nodes[pattern]
            .pattern
            .as_ref()
            .expect("a linear pattern node has a reference")
            .reference;
        let mut value = None;
        for &d in members {
            let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
            let axis = self.bond_geometry(reference).line_direction(&view, true, true);
            self.geometry_mut(pattern)
                .pattern
                .as_mut()
                .expect("a pattern geometry")
                .axis = axis;
            let lines = [g1, g2].map(|g| self.geometry(g).kind) == [GeometryKind::LINE; 2];
            if lines {
                let (a, b) = (self.bond_geometry(g1), self.bond_geometry(g2));
                let d2 = b.line_direction(&view, true, true);
                let d1 = a.line_direction(&view, true, true);
                if r.angular > d1.cross(d2).abs() {
                    let d1 = a.line_direction(&view, true, true);
                    let p2 = b.line_base_point(&view);
                    let p1 = a.line_base_point(&view);
                    if r.linear > (p1 - p2).cross(d1).abs() {
                        continue;
                    }
                }
            }
            let data = self.d_nodes[d].data;
            let mut bond = BondData::new(
                Some(self.bond_geometry(g1)),
                Some(self.bond_geometry(g2)),
                Some(data),
                true,
                0.0,
                Some(self.bond_geometry(pattern)),
                self.bond_globals(),
            );
            bond.pattern_multiplier = self.signed_pattern_multiplier(d, g2, g1);
            let v = lpattern_value(&bond)?;
            match value {
                None => value = Some(v),
                Some(first) if (v - first).abs() > r.linear => return None,
                Some(_) => {}
            }
        }
        Some(value.unwrap_or(0.0))
    }

    /// `check_pattern(d, &status)` (0x6f7ff0, static) of `DCM2_idim_sys_manager::satisfied(d, linear, size)`: the
    /// status of a PATTERNED d node, or `None` (the result 0) for a d node that is not PATTERNED (slot 219 gives null)
    /// or whose pattern has a value of the application (slot 105, the byte +400). Then the caller uses slot 259. The
    /// caller sets the resolutions of the query in the manager globals. O(d) in the d nodes of the partition, plus the
    /// measures.
    ///
    /// 1. Each PATTERNED d node of the dimension list of the partition (+104), from the head, with the same pattern
    ///    node goes onto a stack. `d` is one of them.
    /// 2. A linear pattern (the type 16) gives [`Self::pattern_value_from_d_nodes`] (`cv_linear`, 0x6f7260) of the
    ///    stack, from the top.
    /// 3. No value gives `DCM_SS_NOT_SATISFIED`. Else slot 86 (`pattern_value(true)`) is kept, slot 211
    ///    (`initialise_pattern_value`) writes the value, and `patterned_d_node_satisfied_in_ms` (0x6f7120,
    ///    [`Self::patterned_satisfied_in_check`]) gives 3 or 1. Then slot 211 writes the kept value. Slot 99 of a
    ///    linear pattern gives no circular pattern, thus the sense does not change.
    ///
    /// # Panics
    ///
    /// For a circular pattern (`DCM2_pattern_g_and_ds::cv_circular`, 0x6f7560, task S.3), and for the panics of the
    /// measures.
    pub(crate) fn check_pattern(&mut self, d: Id<DNode>) -> Option<i32> {
        let pattern = self.patterned_d(d)?.pattern;
        if self.geometry(pattern).pattern.is_some_and(|data| data.app_supplies) {
            return None;
        }
        let p = self.partition_of_d(d);
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        let members: Vec<Id<DNode>> = (dimensions.into_iter().rev())
            .filter(|&e| self.patterned_d(e).is_some_and(|data| data.pattern == pattern))
            .collect();
        assert!(
            self.geometry(pattern).kind == GeometryKind::LINEAR_PATTERN,
            "DCM2_pattern_g_and_ds::cv_circular (0x6f7560) of check_pattern (0x6f7ff0) comes with task S.3"
        );
        let Some(value) = self.pattern_value_from_d_nodes(pattern, &members) else {
            return Some(SS_NOT_SATISFIED);
        };
        let kept = self.pattern_value(pattern, true);
        self.initialise_pattern_value(pattern, value);
        let satisfied = self.patterned_satisfied_in_check(d);
        self.initialise_pattern_value(pattern, kept);
        Some(if satisfied { SS_SATISFIED } else { SS_NOT_SATISFIED })
    }

    /// `~DCM2_pattern_gs_and_values` (0x6f8730) after the check of a partition: each saved pattern, from the last
    /// saved, gets its saved value with slot 211 (`initialise_pattern_value`). Slot 99 of a linear pattern gives no
    /// circular pattern, thus the sense does not change. O(n) in the saved patterns.
    fn restore_pattern_values(&mut self, saved: Vec<SavedPattern>) {
        for entry in saved.into_iter().rev() {
            self.initialise_pattern_value(entry.node, entry.value);
        }
    }

    /// `patterned_d_node_satisfied_in_ms(d)` (0x6f7120) of the PATTERNED d node `d`: `true` if the two ends are
    /// patterned. O(1).
    ///
    /// m is slot 22 of the dimension data (`pattern_multiplier(g1, g2)`). The test is [`Self::geometries_patterned`]
    /// with the resolutions of the check. Then the pp alignment a of the data: 0 gives `true`. Else, with the flag of
    /// the test, the result is a = 2, and without the flag, a ≠ 2.
    ///
    /// # Panics
    ///
    /// For the alignment 1 (`DCM2_check_alignment_against_bit_1_of_root`, task S.3), and for the panics of
    /// [`Self::geometries_patterned`].
    fn patterned_satisfied_in_check(&self, d: Id<DNode>) -> bool {
        let pattern = self.patterned_d(d).expect("a PATTERNED d node").pattern;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let m = self.signed_pattern_multiplier(d, g1, g2);
        let (patterned, flag) = self.geometries_patterned(g1, g2, pattern, m);
        if !patterned {
            return false;
        }
        match self.d_nodes[d].data.pp_alignment() {
            0 => true,
            1 => panic!(
                "DCM2_check_alignment_against_bit_1_of_root of patterned_d_node_satisfied_in_ms (0x6f7120) comes with \
                 task S.3"
            ),
            a => flag == (a == 2),
        }
    }

    /// `DCM2_geometries_patterned(a, b, P, m, L, A, &flag)` (0x5c1c20): `true` if the geometries `a` and `b` are
    /// patterned by the pattern `p` with the multiplier `m`, and the flag of slot 179. L and A are the linear and the
    /// angular resolutions (manager globals +88 and +96). O(1).
    ///
    /// 1. The flag is 1. Two different types that are not two circles (the type bits 0x404) give `false`. m = 0 gives
    ///    `false`.
    /// 2. Slot 179 (`angle_patterned`, [`Self::angle_patterned_flag`]) and then slot 180 (`centre_patterned`,
    ///    [`Self::centre_patterned`]) of P must be `true`. The disassembly gives each slot the arguments
    ///    `(a, b, m, L, A)`, and slot 179 also the flag.
    /// 3. Two circles (the types 2 and 12) give `DCM2_equal_radii(a, b, L)` (0x5c0600). The other types give `true`.
    ///
    /// # Panics
    ///
    /// For a pattern that is not linear or circular (the type 26 of a 2D pattern), and for ends that are not points,
    /// lines, or circles (task S.3).
    pub(crate) fn geometries_patterned(&self, a: Id<GNode>, b: Id<GNode>, p: Id<GNode>, m: i32) -> (bool, bool) {
        let (ga, gb) = (self.geometry(a), self.geometry(b));
        let circles = ga.type_bit & CIRCLE_BITS != 0 && gb.type_bit & CIRCLE_BITS != 0;
        if (ga.kind != gb.kind && !circles) || m == 0 {
            return (false, true);
        }
        let plain = [ga.kind, gb.kind].iter().all(|k| {
            matches!(
                *k,
                GeometryKind::POINT | GeometryKind::LINE | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            )
        });
        assert!(
            plain
                && matches!(
                    self.geometry(p).kind,
                    GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
                ),
            "DCM2_geometries_patterned (0x5c1c20) of the geometry types {} and {} and the pattern type {} comes with \
             task S.3",
            ga.kind.0,
            gb.kind.0,
            self.geometry(p).kind.0
        );
        let (angle, flag) = self.angle_patterned_flag(a, b, p, m, true);
        if !angle || !self.centre_patterned(a, b, p, m) {
            return (false, flag);
        }
        if matches!(ga.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE) {
            let view = self.bond_globals().view;
            let linear = self.globals.resolutions.linear;
            let equal = equal_radii(&self.bond_geometry(a), &self.bond_geometry(b), linear, &view);
            return (equal, flag);
        }
        (true, flag)
    }

    /// `DCM2_model_satisfied_data::ret()` (0x6f9090): send the statuses of the failures, and give the result of
    /// [`ModelSatisfiedData::result`]. O(n) in the nodes of the stacks.
    ///
    /// Slot 49 (`output_satisfied_status`) of each node of the stack of the status 4, then of the status 1, then of
    /// the status 2, each from the last push. A d node (0x6f9cc0) and an r node (0x6f9d60) send `d_satisfied_status`
    /// or `r_satisfied_status` with the application pointer of the data, if the bit 0x20 of the data flags (+120) is
    /// clear. An e node (0x6f9d90) sends `e_satisfied_status` if its equation has an application pointer (+32) and
    /// the bit 2 of its flags (+20) is clear.
    pub fn output_model_satisfied(&self, data: &ModelSatisfiedData) -> i32 {
        self.output_model_satisfied_with(data, false)
    }

    /// `ret` (0x6f9090) as [`Self::output_model_satisfied`], with the option to block the three satisfied status
    /// callbacks. O(n) in the nodes of the stacks.
    ///
    /// `blocked` is `true` while `DCM2_temp_block_frustum_output` of the mode 2 decorates the frustum: the
    /// `model_satisfied` of `degree_of_singularity` (0x6fdd40 with the last argument `false`). `build` (0x55bff0)
    /// gives `DCM2_block_satisfied_op_calls` (vtable 0xd92968) for the mode 2, and its `block_call` (0x55bed0) gives
    /// `true` for the codes 19 thru 21: `d_satisfied_status`, `r_satisfied_status`, and `e_satisfied_status`. The
    /// blocker drops each of these calls. Slot 49 of a v node sends no other callback, thus a blocked walk sends no
    /// callback.
    pub(crate) fn output_model_satisfied_with(&self, data: &ModelSatisfiedData, blocked: bool) -> i32 {
        let stacks = [
            (&data.help_points, SS_HELP_POINTS_NOT_SATISFIED),
            (&data.not_satisfied, SS_NOT_SATISFIED),
            (&data.unsupported, SS_UNSUPPORTED_TYPE),
        ];
        for (stack, status) in stacks {
            for &v in stack.iter().rev() {
                self.output_satisfied_status(v, status, blocked);
            }
        }
        data.result()
    }

    /// Slot 49 (`output_satisfied_status(status)`) of a v node. If `blocked`, the blocker of the mode 2 drops the
    /// callback (refer to [`Self::output_model_satisfied_with`]). O(1).
    fn output_satisfied_status(&self, v: Walked, status: i32, blocked: bool) {
        let status_value = satisfied_status(status);
        if blocked {
            return;
        }
        match v {
            Walked::D(d) => {
                let node = &self.d_nodes[d];
                if node.data.flags & DATA_NO_OUTPUT == 0 {
                    self.app.d_satisfied_status(status_value, node.app);
                }
            }
            Walked::R(r) => {
                let node = &self.r_nodes[r];
                if node.data.flags & DATA_NO_OUTPUT == 0 {
                    self.app.r_satisfied_status(status_value, node.app);
                }
            }
            Walked::E(e) => {
                let equation = &self.e_nodes[e].equation;
                if !equation.app.is_null() && equation.flags & EQUATION_NO_OUTPUT == 0 {
                    self.app.e_satisfied_status(status_value, equation.app);
                }
            }
            Walked::G(_) | Walked::V(_) | Walked::P(_) => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_result_of_the_stacks_takes_the_worst_failure() {
        let mut data = ModelSatisfiedData::default();
        assert_eq!(data.result(), SS_SATISFIED);
        let d = Walked::G(crate::model::arena::Arena::<crate::system::nodes::GNode>::new().next_id());
        data.push(d, SS_NOT_CHECKED);
        data.push(d, SS_SATISFIED);
        assert!(!data.has_failures());
        assert_eq!(data.result(), SS_SATISFIED);
        data.push(d, SS_UNSUPPORTED_TYPE);
        assert_eq!(data.result(), SS_UNSUPPORTED_TYPE);
        data.push(d, SS_HELP_POINTS_NOT_SATISFIED);
        assert_eq!(data.result(), SS_HELP_POINTS_NOT_SATISFIED);
        data.push(d, SS_NOT_SATISFIED);
        assert_eq!(data.result(), SS_NOT_SATISFIED);
        data.push(d, 7);
        assert!(data.has_failures());
    }

    #[test]
    fn the_alignment_against_bit_1_of_the_root_reads_the_root_or_the_root_minus_1() {
        assert!(check_alignment_against_bit_1_of_root(true, 0, false));
        assert!(!check_alignment_against_bit_1_of_root(false, -3, true));
        // `sub eax, 1` of the smallest root gives the largest positive value: no `js`.
        assert!(check_alignment_against_bit_1_of_root(false, i32::MIN, true));
        assert!(check_alignment_against_bit_1_of_root(true, 1, false));
        assert!(!check_alignment_against_bit_1_of_root(false, 1, false));
        assert!(!check_alignment_against_bit_1_of_root(true, 2, false));
        assert!(check_alignment_against_bit_1_of_root(false, 2, false));
    }

    /// The status of `DCM2_d_node::model_satisfied` for a SYMMETRIC d node of `first` and `second` about the
    /// horizontal line 3, with the pp alignment `alignment` and the roots `roots` of the data.
    fn symmetric_status(
        first: crate::system::test_app::Shape,
        second: crate::system::test_app::Shape,
        alignment: i32,
        roots: [i32; 2],
    ) -> i32 {
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, first);
        s.app.shapes.insert(2, second);
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two geometries and an axis");
        s.d_nodes[d].data.alignments[0] = alignment;
        s.d_nodes[d].data.roots = roots;
        s.d_model_satisfied(d)
    }

    #[test]
    fn a_symmetric_d_node_tests_the_reflection_and_then_the_alignment() {
        use crate::system::test_app::Shape;
        let point = |x: f64, y: f64| Shape::Point([x, y]);
        assert_eq!(
            symmetric_status(point(0.5, 1.0), point(0.5, -1.0), 0, [0, 0]),
            SS_SATISFIED
        );
        assert_eq!(
            symmetric_status(point(0.5, 1.0), point(0.5, -1.5), 0, [0, 0]),
            SS_NOT_SATISFIED
        );
        // The reflection of the direction (1, 1) is (1, −1), and its scalar product with the direction of the second
        // line is 1 (the same direction) or −1 (the opposite direction).
        let first = || Shape::Line([0.0, 1.0], [1.0, 1.0]);
        let line = |dx: f64, dy: f64| Shape::Line([0.0, -1.0], [dx, dy]);
        let (same, opposite) = (line(1.0, -1.0), line(-1.0, 1.0));
        assert_eq!(symmetric_status(first(), same, 2, [0, 0]), SS_SATISFIED);
        assert_eq!(symmetric_status(first(), opposite, 2, [0, 0]), SS_NOT_SATISFIED);
        assert_eq!(symmetric_status(first(), opposite, 3, [0, 0]), SS_SATISFIED);
        assert_eq!(symmetric_status(first(), same, 3, [0, 0]), SS_NOT_SATISFIED);
        // The alignment 1 reads the root of the chirality 1.
        assert_eq!(symmetric_status(first(), same, 1, [0, 1]), SS_SATISFIED);
        assert_eq!(symmetric_status(first(), same, 1, [0, 2]), SS_NOT_SATISFIED);
        assert_eq!(symmetric_status(first(), opposite, 1, [0, 2]), SS_SATISFIED);
        assert_eq!(
            symmetric_status(first(), Shape::Line([0.0, -0.5], [1.0, -1.0]), 0, [0, 0]),
            SS_NOT_SATISFIED,
            "a parallel line that is not the reflection"
        );
    }

    /// The check of a PATTERNED d node with the multiplier 2 of the points 2 and 3 on a linear pattern of the
    /// horizontal line 1. The result is the status of the d node and the value of the pattern after the check.
    fn check_pattern(end: [f64; 2]) -> (Vec<Walked>, Vec<Walked>, f64) {
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point(end));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        let main = s.main;
        s.initialise_g_node(main, pattern);
        s.prepare_patterned_for_resolve(d, true);
        let mut data = ModelSatisfiedData::default();
        s.check_model(main, true, 1.0e-8, 1000.0, &mut data);
        let value = s.geometry(pattern).pattern.map_or(f64::NAN, |p| p.value);
        (data.satisfied, data.not_satisfied, value)
    }

    #[test]
    fn the_check_of_a_linear_pattern_uses_the_value_of_its_points_and_then_restores_it() {
        let (satisfied, failed, value) = check_pattern([3.25, 0.0]);
        assert_eq!(satisfied.len(), 1, "the step 1.625 patterns the two points");
        assert!(failed.is_empty());
        assert_eq!(
            value.to_bits(),
            0.0_f64.to_bits(),
            "the destructor writes the saved value"
        );
        let (satisfied, failed, _) = check_pattern([3.25, 0.5]);
        assert!(satisfied.is_empty());
        assert_eq!(failed.len(), 1, "the second point is not on the line of the pattern");
    }
}
