//! The satisfied statuses of the API (task S.3): `DCM2_d_node::model_satisfied` (slot 259, 0x6fc570) and the check
//! of a model, `DCM2_model_satisfied::check` (0x6fdc80).
//!
//! `DCM_d_satisfied` asks slot 259 of one d node. `DCM_model_satisfied` and `DCM_degree_of_singularity` ask each
//! node of each partition: `check_dl` (0x6f9200) the d nodes, `check_rl` (0x6f9420) the r nodes, and `check_el`
//! (0x6f97d0) the e nodes. Each status goes onto one stack of `DCM2_model_satisfied_data` ([`ModelSatisfiedData`]).
//! Then `ret` (0x6f9090) sends the statuses of the stacks of the failures (`output_satisfied_status`, slot 49) and
//! gives the result.
//!
//! The port has no rigid set g node (`DCM2_g_node::my_set` gives null, refer to [`System::my_set`]), no extension
//! object (manager globals +344), and no high level d node (slot 168 gives `false`).

use dcm_frustum::app::Application;
use dcm_types::enums::SatisfiedStatus;
use dcm_types::ffi;

use super::no_cache::LineRead;
use super::nodes::{DNode, RNode};
use super::queries::Walked;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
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

    /// `application_between_rigid()` (slot 146) of a d node: `true` if the application does not check the d node in
    /// a model check with `all` false. O(1).
    ///
    /// The base (0x6fa4c0) gives `false` for a d node with a variable (+128, `DCM2_v_node::variable_g`). The base,
    /// SYMMETRIC (0x6fa020, with the axis +312), and MIDPOINT (0x6f9ea0, with the midpoint +320) give `true` if no
    /// node has the global fixed state 2 (free). Else they give `true` only if the nodes (or their children) are in
    /// one rigid set (`my_set` of the type 10): the port has no set, thus the result is `false`.
    ///
    /// # Panics
    ///
    /// For a different override of slot 146 (EQUAL_DISTANCE, PATTERNED, EQUAL_PARAMETER): task S.3.
    #[must_use]
    pub fn d_application_between_rigid(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind;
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
        debug_assert!(nodes.iter().all(|&g| self.my_set(g).is_none()));
        false
    }

    /// `DCM2_r_node::application_between_rigid()` (slot 146, 0x6f9de0). O(1).
    ///
    /// An r node with a variable (+128) gives `false`: the port makes no variable of an r node (`DCM_add_vr`, task
    /// B.2). A fixed node (+140 is 0) with no lock fixing (`fixing_by_lock(g, true)`) gives `true`. Else the result is
    /// `true` only if the node or a child is in a rigid set of the type 10: the port has no set, thus `false`.
    ///
    /// # Panics
    ///
    /// For an r node with a lock: `DCM2_g_node::fixing_by_lock` (0x5e5f50) comes with task S.3.
    #[must_use]
    pub fn r_application_between_rigid(&self, r: Id<RNode>) -> bool {
        let node = &self.r_nodes[r];
        assert!(
            node.lock.is_none(),
            "DCM2_g_node::fixing_by_lock in DCM2_r_node::application_between_rigid (0x6f9de0) comes with task S.3"
        );
        self.g_nodes[node.g_node].fixed == super::nodes::FixedState::FIXED
    }

    /// `DCM2_d_node::model_satisfied()` (slot 259, 0x6fc570) of the base class: a `DCM_satisfied_status`. The caller
    /// sets the resolutions of the query in the manager globals. O(1).
    ///
    /// 1. Slot 168 (`a_high_level_pgm_d_node`) gives `false`: the port has no high level d node.
    /// 2. A directed distance (`DCM2_d_node::directed_distance` 1, 2, or 3) uses
    ///    `fixed_direction_distance_satisfied` (0x6faa70).
    /// 3. A PATTERNED d node (slot 219) uses `patterned_d_node_satisfied_in_ms` (0x6f7120), and a SYMMETRIC (slot
    ///    226) uses `DCM2_geometries_symmetric` and the pp alignment.
    /// 4. `use_hps` (0x6f7030): a help point of the dimension data (`help_point_available`, +32 for g1 and +40 for
    ///    g2) at an end with none of the type bits 0xA703800. The help point path measures the help points.
    /// 5. With `imply_aligned_parallel` (0x417340) or `directly_pp_aligned` (0x417400: PARALLEL, PERPENDICULAR,
    ///    SYMMETRIC, or a circular pattern), and a pp alignment a of the data more than 1 (an unsigned compare), slot
    ///    172 (`direction(true, true)`) of g1 and then of g2 gives d1 and d2. A PERPENDICULAR uses m = d1 × d2, the
    ///    other types m = d1 · d2. With a = 5 for a PERPENDICULAR, or a = 2 for the other types, the test is m > A,
    ///    else A > m (A the angular resolution). The result is 1 if the test is `false`.
    /// 6. The result is 3 if slot 107 (`satisfied(0, 0, false)`, [`Self::d_node_satisfied`]) is `true`, else 1.
    ///
    /// # Panics
    ///
    /// For the paths 2, 3, and 4, for an override of slot 259 (EQUAL_DISTANCE, 0x6fc300), and for the panics of
    /// [`Self::d_node_satisfied`] (task S.3).
    #[must_use]
    pub fn d_model_satisfied(&self, d: Id<DNode>) -> i32 {
        self.stop_at_override(d, 259);
        let node = &self.d_nodes[d];
        assert!(
            self.d_directed_distance(d).0 == 0,
            "fixed_direction_distance_satisfied (0x6faa70) of DCM2_d_node::model_satisfied comes with task S.3"
        );
        assert!(
            self.patterned_d(d).is_none() && node.kind != ConstraintKind::PATTERNED,
            "patterned_d_node_satisfied_in_ms (0x6f7120) of DCM2_d_node::model_satisfied comes with task S.3"
        );
        assert!(
            node.kind != ConstraintKind::SYMMETRIC,
            "DCM2_geometries_symmetric of DCM2_d_node::model_satisfied (0x6fc570) comes with task S.3"
        );
        assert!(
            !self.use_help_points(d),
            "the help points (relaxed_hps, 0x6fbcb0) of DCM2_d_node::model_satisfied (0x6fc570) come with task S.3"
        );
        if !self.model_pp_aligned(d) {
            return SS_NOT_SATISFIED;
        }
        if self.d_node_satisfied(d) {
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
    /// during the check. `flag_patterns` (0x6fd650) marks the d nodes of the patterns that fail: the port stops for a
    /// pattern. Then `check_dl`, and if it gives `true` or the fast quit is off, `check_rl`, and in the same way
    /// `check_el`. Each check walks its list from the head, and pushes a status for each node:
    ///
    /// - A d node: with `all` false and slot 146 `true` ([`Self::d_application_between_rigid`]), 5
    ///   (`DCM_SS_NOT_CHECKED`). Else slot 259 ([`Self::d_model_satisfied`]).
    /// - An r node: with `all` false and slot 146 `true` ([`Self::r_application_between_rigid`]), 5. Else 3 if slot
    ///   107 (`satisfied(1, 0, false)`, [`Self::r_node_satisfied`]) is `true`, else 1.
    /// - An e node: 3 if slot 107 ([`Self::e_node_satisfied`]) is `true`, else 1.
    ///
    /// With the fast quit (option 10275), a status that is not 3 or 5 stops the check. The port has no extension
    /// object, thus `check_dl` asks no extension list (+2392).
    ///
    /// # Panics
    ///
    /// For a PATTERNED d node in the dimension list (`flag_patterns`, task S.3), and for the panics of the measures.
    pub fn check_model(&mut self, p: Id<Partition>, all: bool, linear: f64, size: f64, data: &mut ModelSatisfiedData) {
        let fast_quit = self.globals.options.flag(FAST_QUIT);
        let kept = self.globals.resolutions;
        self.globals.resolutions.linear = linear;
        self.globals.resolutions.angular = linear / size;
        let dimensions = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        assert!(
            dimensions.iter().all(|&d| self.patterned_d(d).is_none()),
            "DCM2_model_satisfied::flag_patterns (0x6fd650) of a PATTERNED d node comes with task S.3"
        );
        // The rule of the three checks: a status that is not 3 or 5 (or a node after a failure) reads the fast quit.
        let next = |ok: &mut bool, status: i32| -> bool {
            if !matches!(status, SS_SATISFIED | SS_NOT_CHECKED) || !*ok {
                *ok = fast_quit;
                return !fast_quit;
            }
            true
        };
        let mut ok = true;
        for d in dimensions {
            let status = if !all && self.d_application_between_rigid(d) {
                SS_NOT_CHECKED
            } else {
                self.d_model_satisfied(d)
            };
            data.push(Walked::D(d), status);
            if !next(&mut ok, status) {
                ok = false;
                break;
            }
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
        self.send_frustum_reads();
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
        let stacks = [
            (&data.help_points, SS_HELP_POINTS_NOT_SATISFIED),
            (&data.not_satisfied, SS_NOT_SATISFIED),
            (&data.unsupported, SS_UNSUPPORTED_TYPE),
        ];
        for (stack, status) in stacks {
            for &v in stack.iter().rev() {
                self.output_satisfied_status(v, status);
            }
        }
        data.result()
    }

    /// Slot 49 (`output_satisfied_status(status)`) of a v node. O(1).
    fn output_satisfied_status(&self, v: Walked, status: i32) {
        let status_value = satisfied_status(status);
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
            Walked::G(_) | Walked::V(_) => {}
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
}
