//! Walk 2 of `DCM2_process_equal_parameters` (0x46c5d0): `add_implied_equal_para` (0x467500, static) with its static
//! helper `implied_coincident` (0x466e70), `DCM2_separated_spline_point` (0x9382c0), and the search for the equal
//! parameter class of a p node: `DCM2_g_node::find_equal_para` (0x4693c0) and `DCM2_p_node::equal_para` (0x853e80).
//!
//! The class `DCM2_equal_para` (vtable 0xdc7e70, the equal size of two p nodes with the same parameter) has no port.
//! Thus `find_equal_para` gives null for each p node of the port, and `add_implied_equal_para` stops at the calls that
//! need the class or a large callee subtree: `DCM2_st_same_point_tangent` (0xa8c130) and
//! `DCM2_p_node_util::make_equal_para` (0x858ef0).
//!
//! `gdb` measured the sixth `re_evaluate` of `x2_comsol_spline` (step 376), with the results of the calls:
//!
//! 1. `add_implied_equal_para` of the spline: for each of its four COINCIDENT bonds to a point, from the head of the
//!    bond list, `DCM2_separated_spline_point` (result 0, the spline has no set) and then `implied_coincident(P, L)`
//!    for the TANGENT line L (results 0, 0, 0, 1). The four bonds are passive. Only the fourth point P4 has a
//!    dependence bond (the type 15) of the spline.
//! 2. For P4: `make_parameter_node` of the COINCIDENT (a fixed p node from before) and of the TANGENT (a new free p
//!    node), `DCM2_p_node::equal_para` of the TANGENT p node (null), two `DCM2_collect_bond_data`, and
//!    `DCM2_st_same_point_tangent` with the result 1.
//! 3. In `DCM2_st_same_point_tangent`: `dm_help_point` (t = 0.0 on the spline), `DCM2_gm_turning_point` of the spline
//!    and the line (`DCM2_parametric_turning_point`, t = 0.3466), three `DCM2_geometry::parameter_values_equal`
//!    (0x76dee0, the first with the values 0.0 and 1.0), and three `DCM2_parametric_turning_bounds` (0x780820).
//! 4. Then five `implied_coincident` calls of the nearest COINCIDENT walk, and `make_equal_para` with the result 1.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::edit::status_slot;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::p_node::{PNode, not_ported};
use crate::branch::jbe;
use crate::construct::ellipse::help_point_available_at;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The d node type 15: a dependence (the dependent geometry is the g node of the first bond).
const DEPENDENCE: i32 = 15;
/// The d node type 24: a second dependence type that `add_implied_equal_para` accepts.
const DEPENDENCE_24: i32 = 24;
/// The d node type 40: a symmetry bond (a bond of a geometry to the star of a symmetry).
const SYMMETRY_BOND: i32 = 40;
/// The internal status 15 of a d node: `add_implied_equal_para` does not look for a dependence bond of a COINCIDENT
/// with this status.
const STATUS_15: i32 = 15;
/// The bit 0x2 of the d node flag word +296 that `add_implied_equal_para` tests on the implied COINCIDENT.
const BIT_2: u32 = 0x2;
/// The bit 0x20 of the d node flag word +296 (a d node with a parameter bond, `make_parameter_bond`).
const PARAMETER_BIT: u32 = 0x20;
/// The relative tolerance of the two DISTANCE values in the ellipse test of `add_implied_equal_para` (0x467500).
const DISTANCE_TOLERANCE: f64 = 0.0001;

/// The result of `implied_coincident(a1, a2, &d, &star, &component)` (0x466e70): the COINCIDENT d node `d`, the star d
/// node of a symmetry (`None` for the paths of the port), and the star component (0 for the paths of the port).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ImpliedCoincident {
    /// The COINCIDENT d node (a3)
    pub d: Id<DNode>,
    /// The d node of the symmetry bond (a4)
    pub star: Option<Id<DNode>>,
    /// The star component (a5): 1 for a symmetry with a line axis, 2 for a circle
    pub component: i32,
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::find_equal_para(g2, p, active_only)` (0x4693c0) on `g1`: the `DCM2_equal_para` class of the p node
    /// `p`. O(b) in the bonds of `g1`.
    ///
    /// The function walks the bond list of `g1` (+168) from the head: the active count (+16) of the list with
    /// `active_only`, else all the bonds (`DCM2_node_list::node_count`). The first bond of an internal equal dimension
    /// (the d node +288 is not null) to `g2` whose `equal_para_pnode` is `p` gives slot 275 of its d node
    /// (`DCM2_d_node::equal_para`, 0x402050: slot 272 of the equal size of its hes node). Else the result is null.
    ///
    /// The equal distance handler gives a null `equal_para_pnode` (0x471360), and the port has no equal parameter
    /// handler. Thus the result is `None` for each p node of the port.
    ///
    /// # Panics
    ///
    /// For a bond whose handler gives `p`: slot 275 needs the class `DCM2_equal_para`.
    #[must_use]
    pub fn find_equal_para(&self, g1: Id<GNode>, g2: Id<GNode>, p: Id<PNode>, active_only: bool) -> Option<Id<GNode>> {
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds);
        let count = if active_only {
            usize::try_from(self.g_nodes[g1].bond_counts.0[0]).unwrap_or(0)
        } else {
            bonds.len()
        };
        for &h in bonds.iter().take(count) {
            // The earlier port of `find_equal_p_nodes` read the d node with `get`. No measure shows if a bond list can
            // hold a bond of an erased d node here, thus the read stays.
            let d = self.bonds[h].d_node;
            let internal = self.d_nodes.get(d).is_some() && self.an_internal_equal_dimension(d);
            if internal && self.partner(h) == g2 && self.equal_para_pnode(d) == Some(p) {
                not_ported(
                    "slot 275 (DCM2_d_node::equal_para) of an internal equal parameter d node in \
                     DCM2_g_node::find_equal_para",
                    0x46_93c0,
                );
            }
        }
        None
    }

    /// `DCM2_p_node::equal_para(p, true)` (0x853e80): [`Self::find_equal_para`] on the two geometries of the d node of
    /// the bond of `p` (the d node +120 and its pair), with the active bonds only. O(b) in the bonds of the first
    /// geometry.
    pub(crate) fn equal_para_of_p_node(&self, p: Id<PNode>) -> Option<Id<GNode>> {
        let d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        self.find_equal_para(self.bonds[h1].g_node, self.bonds[h2].g_node, p, true)
    }

    /// `DCM2_p_node_util::equal_parameter(a, b, true)` (0x8568e0): `true` if `a` has an equal parameter class
    /// ([`Self::equal_para_of_p_node`]) and `b` has the same class. O(b) in the bonds of the two first geometries.
    pub(crate) fn equal_parameter(&self, a: Id<PNode>, b: Id<PNode>) -> bool {
        self.equal_para_of_p_node(a)
            .is_some_and(|class| self.equal_para_of_p_node(b) == Some(class))
    }

    /// `add_implied_equal_para(g, unknown_list, system_dimension_list)` (0x467500, static) of the curve `g`, whose
    /// offset base has the alias 3: the number of new equal parameter classes. O(c t b) in the COINCIDENT and TANGENT
    /// bonds of `g` and the bonds of the walks.
    ///
    /// 1. An ellipse (the type 3) with two or more active TANGENT bonds gets the ellipse test
    ///    (`ellipse_between_fixed_lines`). A `true` result gives the result 0 at once.
    /// 2. The walk of the bond list (+168) of `g` from the head, also the passive bonds. Each COINCIDENT bond h to a
    ///    point P with no flag gets the steps 3 to 5. A point with the set of `g` (`my_set`) does not change.
    /// 3. For a passive h: the first active bond of `g` with a d node of the type 15 or 24, whose dependent is `g` and
    ///    whose other geometry is P (only if the status of the d node of h is not 15). With no such bond, P must be a
    ///    separated spline point ([`Self::separated_spline_point`]) far from the curve, else h does not change.
    /// 4. P gets the flag. Then each TANGENT bond of `g` from the head, until the first passive bond, to a node L that
    ///    `implied_coincident(P, L)` ([`Self::implied_coincident`]) accepts. A found dependence bond also needs a
    ///    line, a circle, or the type 12 for L, or the test of the parameter values of the two p nodes of L.
    /// 5. The p nodes of h and of the TANGENT (`make_parameter_node`). The p node of h gets the dependence bond (+128).
    ///    If one of them is free, or has no equal parameter class with a fixed p node, the bond data of the two bonds
    ///    goes to `DCM2_st_same_point_tangent` (`st_same_point_tangent`). Then the nearest COINCIDENT walk
    ///    (`nearest_coincident_of_tangent`), the circle test, and `DCM2_p_node_util::make_equal_para`.
    ///
    /// At the end, each flagged point loses its flag (`reset_flag_on_identicals`).
    ///
    /// # Panics
    ///
    /// At the named stops of `st_same_point_tangent`, [`Self::implied_coincident`], and
    /// [`Self::separated_spline_point`]. Also for the circle test of a curve that is not a spline, for
    /// `make_equal_para`, and for the rigid star components of a symmetry.
    pub fn add_implied_equal_para(&mut self, g: Id<GNode>) -> i32 {
        if self.geometry(g).kind == GeometryKind::ELLIPSE
            && self.active_of_kind(g, ConstraintKind::TANGENT).len() > 1
            && self.ellipse_between_fixed_lines(g)
        {
            return 0;
        }
        let mut flagged = HashSet::new();
        let mut count = 0;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let point = self.partner(h);
            if self.geometry(point).kind != GeometryKind::POINT || flagged.contains(&point) {
                continue;
            }
            let set = self.my_set(g);
            if set.is_some() && self.my_set(point) == set {
                continue;
            }
            let dependence = if self.bonds[h].passive {
                let found = self.dependence_bond_of(g, h, point);
                let far = self.separated_spline_point(g, point).is_none_or(|_| {
                    not_ported(
                        "the distance of a separated spline point (DCM2_parametric_projected_point) in \
                         add_implied_equal_para",
                        0x46_7500,
                    )
                });
                if found.is_none() && far {
                    continue;
                }
                found
            } else {
                None
            };
            self.flag_active_identicals(point, &mut flagged);
            count += self.implied_equal_para_tangents(g, h, point, dependence);
        }
        count
    }

    /// Step 3 of [`Self::add_implied_equal_para`]: the first active bond of `g` (the active count +16 of the list,
    /// from the head) with a d node of the type 15 or 24 whose dependent (`DCM2_d_node::dependent`, the g node of the
    /// first bond) is `g` and whose other geometry is `point`. `None` if the status of the d node of `h` is 15. O(b).
    fn dependence_bond_of(&self, g: Id<GNode>, h: Id<Bond>, point: Id<GNode>) -> Option<Id<Bond>> {
        let k = status_slot(self.globals.apply_state.0);
        if self.d_nodes[self.bonds[h].d_node].s_status[k] == STATUS_15 {
            return None;
        }
        self.active_bonds(g).into_iter().find(|&m| {
            let x = &self.d_nodes[self.bonds[m].d_node];
            matches!(x.kind.0, DEPENDENCE | DEPENDENCE_24)
                && self.bonds[x.bonds[0]].g_node == g
                && self.partner(m) == point
        })
    }

    /// Steps 4 and 5 of [`Self::add_implied_equal_para`] for the COINCIDENT bond `h` of `g` to `point`, with the
    /// dependence bond `dependence` of step 3: the number of new equal parameter classes. O(t b) in the TANGENT bonds
    /// of `g` and the bonds of the walks.
    fn implied_equal_para_tangents(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        point: Id<GNode>,
        dependence: Option<Id<Bond>>,
    ) -> i32 {
        let mut count = 0;
        for k in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.bonds[k].passive {
                break;
            }
            let tangent = self.bonds[k].d_node;
            if self.d_nodes[tangent].kind != ConstraintKind::TANGENT {
                continue;
            }
            let line = self.partner(k);
            let set = self.my_set(line);
            if set.is_some() && (set == self.my_set(g) || set == self.my_set(point)) {
                continue;
            }
            let Some(implied) = self.implied_coincident(point, line) else {
                continue;
            };
            let accepted = (self.d_nodes[implied.d].flags & BIT_2 == 0 || implied.star.is_some())
                && (self.g_nodes[g].fixed != FixedState::FIXED
                    || self.d_nodes[tangent].flags & PARAMETER_BIT == 0
                    || self.fixed_set_node(point, None).is_none());
            if !accepted || (dependence.is_some() && !self.dependent_tangent_accepted(line, implied.d, tangent)) {
                continue;
            }
            if self.implied_equal_para_of(g, h, k, line, dependence, implied) {
                count += 1;
            }
        }
        count
    }

    /// The test of step 4 of [`Self::add_implied_equal_para`] for a COINCIDENT with a dependence bond: `true` for a
    /// line, a circle, or the type 12 at `line`. For a different curve, the implied COINCIDENT `implied` and the
    /// TANGENT `tangent` must have the bit 0x20 of +296, a fixed p node on `line` each, and equal parameter values
    /// (slot 85 of the geometry of `line`). The implied COINCIDENT must not be passive (slot 106). O(n) in the p nodes.
    fn dependent_tangent_accepted(&self, line: Id<GNode>, implied: Id<DNode>, tangent: Id<DNode>) -> bool {
        if matches!(self.geometry(line).kind.0, 1 | 2 | 12) {
            return true;
        }
        let [b1, b2] = self.d_nodes[implied].bonds;
        if (self.bonds[b1].passive && self.bonds[b2].passive)
            || self.d_nodes[implied].flags & PARAMETER_BIT == 0
            || self.d_nodes[tangent].flags & PARAMETER_BIT == 0
        {
            return false;
        }
        let fixed = |d: Id<DNode>| {
            self.existing_p_node(line, d)
                .filter(|&q| self.p_nodes.nodes[q].fixed == FixedState::FIXED)
        };
        let (Some(on_implied), Some(on_tangent)) = (fixed(implied), fixed(tangent)) else {
            return false;
        };
        // The disassembly gives xmm0 the value of the p node of the implied COINCIDENT, and xmm1 the other value.
        let a = self.p_node_parameter_value(on_implied);
        let b = self.p_node_parameter_value(on_tangent);
        self.parameter_values_equal(line, a, b)
    }

    /// Step 5 of [`Self::add_implied_equal_para`] for the COINCIDENT bond `h` and the TANGENT bond `k` of `g` to
    /// `line`: `true` if `make_equal_para` made or found an equal parameter class. O(t b) in the bonds of the walks.
    fn implied_equal_para_of(
        &mut self,
        g: Id<GNode>,
        h: Id<Bond>,
        k: Id<Bond>,
        line: Id<GNode>,
        dependence: Option<Id<Bond>>,
        implied: ImpliedCoincident,
    ) -> bool {
        let Some((on_point, _)) = self.make_parameter_node(g, self.bonds[h].d_node) else {
            return false;
        };
        if dependence.is_some() {
            self.p_nodes.nodes[on_point].dependence = dependence;
        }
        let Some((on_tangent, _)) = self.make_parameter_node(g, self.bonds[k].d_node) else {
            return false;
        };
        let free = |s: &Self, q: Id<PNode>| s.p_nodes.nodes[q].fixed != FixedState::FIXED;
        let without_fixed = |s: &Self, q: Id<PNode>| {
            s.equal_para_of_p_node(q)
                .is_none_or(|class| s.n_fixed_pnode(class) <= 0)
        };
        let first = free(self, on_point) || (free(self, on_tangent) && without_fixed(self, on_tangent));
        if !first || !(free(self, on_tangent) || without_fixed(self, on_point)) {
            return false;
        }
        if !self.st_same_point_tangent(h, k) {
            return false;
        }
        if self.geometry(g).kind != GeometryKind::ELLIPSE && self.geometry(line).kind == GeometryKind::LINE {
            let a = self.p_node_parameter_value(on_point);
            let b = self.p_node_parameter_value(on_tangent);
            if !self.parameter_values_equal(g, a, b) && self.zero_curvature_section(g, a, b) {
                return false;
            }
        }
        let nearest = self.nearest_coincident_of_tangent(g, k, line);
        if nearest.is_some_and(|x| x != self.bonds[h].d_node) {
            return false;
        }
        if self.geometry(g).kind != GeometryKind::SPLINE {
            let circle = self
                .active_of_kind(line, ConstraintKind::TANGENT)
                .into_iter()
                .any(|m| matches!(self.geometry(self.partner(m)).kind.0, 2 | 12));
            if circle {
                not_ported(
                    "the circle test of add_implied_equal_para (slot 165 and effectively_fixed_radius) for a curve \
                     that is not a spline",
                    0x46_7500,
                );
            }
        }
        if !self.make_equal_para(on_point, on_tangent) {
            return false;
        }
        if implied.star.is_some() {
            not_ported(
                "prune_centre_component and prune_angle_component of the star of an implied COINCIDENT in \
                 add_implied_equal_para",
                0x46_7500,
            );
        }
        true
    }

    /// The nearest COINCIDENT walk of [`Self::add_implied_equal_para`] (0x467c00 thru 0x467d55) for the TANGENT bond
    /// `k` of `g` to `line`: the COINCIDENT d node of `g` whose help parameter on `g` is nearest to the help parameter
    /// of the TANGENT. O(b) in the bonds of `g`.
    ///
    /// The dependees of `g` get a flag (slot 128, [`Self::curve_dependees`]). The walk takes each COINCIDENT d node
    /// of the bond list of `g` (also the passive bonds) with a help point on `g` (`help_point_available`), with an
    /// active bond or a dependee at the other end, and with `implied_coincident(other, line)`. The distance is |slot
    /// 197 (`enquire_help_parameter(g)`) − t|, with t the help parameter of the TANGENT. A d node becomes the result
    /// if there is no result, or if the old distance minus the accuracy (slot 187) is more than the new distance.
    fn nearest_coincident_of_tangent(&self, g: Id<GNode>, k: Id<Bond>, line: Id<GNode>) -> Option<Id<DNode>> {
        let dependees = self.curve_dependees(g);
        let accuracy = self.parametric_accuracy(g);
        let t = self.enquire_help_parameter(self.bonds[k].d_node, g);
        let kind = self.geometry(g).kind;
        let mut best: Option<Id<DNode>> = None;
        let mut best_distance = 0.0;
        for m in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[m].d_node;
            if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node == g;
            let other = self.partner(m);
            if !help_point_available_at(&self.d_nodes[d].data, first, kind)
                || (self.bonds[m].passive && !dependees.contains(&other))
                || self.implied_coincident(other, line).is_none()
            {
                continue;
            }
            let distance = (self.enquire_help_parameter(d, g) - t).abs();
            // 0x467ce0: `comisd old − accuracy, new` with `ja` to the new result. A NaN keeps the old result.
            if best.is_some() && jbe(best_distance - accuracy, distance) {
                continue;
            }
            best = Some(d);
            best_distance = distance;
        }
        best
    }

    /// Slot 187 of the geometry of `g` (the parametric accuracy, +1496). O(1).
    ///
    /// # Panics
    ///
    /// For a curve that is not a spline: the port reads the accuracy only from the spline limits.
    fn parametric_accuracy(&self, g: Id<GNode>) -> f64 {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            not_ported(
                "slot 187 (the parametric accuracy) of a curve that is not a spline",
                0x46_7500,
            );
        }
        self.spline(g).limits.accuracy(self.globals.resolutions.relative)
    }

    /// `DCM2_st_same_point_tangent(b1, b2, false)` (0xa8c130) with the bond data of the COINCIDENT bond `h` and of the
    /// TANGENT bond `k` (`DCM2_collect_bond_data`, 0x61e030: slot 326 `load_into_bond(b, h, null, false)`). For a
    /// passive `h` with no parameter bits (+28 and +32 of the help point are not 1), the original gives the bit +28 to
    /// the help point of the first bond data for the call. O(1).
    ///
    /// # Panics
    ///
    /// Always: the function needs `DCM2_parametric_turning_bounds` (0x780820), the evaluation branch of
    /// `DCM2_geometry::parameter_values_equal` (0x76dee0), the slots 66 and 72 of the geometry, and the case of a
    /// spline and a line of `DCM2_gm_turning_point`. The measured path of `x2_comsol_spline` (step 376) has each of
    /// them (refer to the module documentation).
    fn st_same_point_tangent(&self, h: Id<Bond>, k: Id<Bond>) -> bool {
        let _ = (h, k);
        not_ported(
            "DCM2_st_same_point_tangent (DCM2_parametric_turning_bounds and parameter_values_equal) of a COINCIDENT \
             and a TANGENT in add_implied_equal_para",
            0xa8_c130,
        )
    }

    /// `DCM2_g_misc::zero_curvature_section(geometry, a, b)` (0x5d5b10) of the curve `g`. O(1).
    ///
    /// # Panics
    ///
    /// Always: the function has no port.
    fn zero_curvature_section(&self, g: Id<GNode>, a: f64, b: f64) -> bool {
        let _ = (g, a, b);
        not_ported(
            "DCM2_g_misc::zero_curvature_section in add_implied_equal_para",
            0x5d_5b10,
        )
    }

    /// `DCM2_p_node_util::make_equal_para(p1, p2, unknown_list, system_dimension_list)` (0x858ef0): the equal
    /// parameter class of the p nodes `p1` and `p2`. O(1).
    ///
    /// # Panics
    ///
    /// Always: the function makes a `DCM2_equal_para` g node (0xa78 bytes, `new_equal_size_class`) and two internal
    /// PARAMETER_VALUE d nodes with an equal parameter handler (`make_equal_parameter`, 0x4692c0). The class has no
    /// port.
    fn make_equal_para(&self, p1: Id<PNode>, p2: Id<PNode>) -> bool {
        let _ = (p1, p2);
        not_ported(
            "DCM2_p_node_util::make_equal_para (the class DCM2_equal_para) in add_implied_equal_para",
            0x85_8ef0,
        )
    }

    /// `DCM2_equal_para::n_fixed_pnode(null)` (0x485790) of the equal parameter class `class`. O(1).
    ///
    /// # Panics
    ///
    /// Always: [`Self::find_equal_para`] gives no class in the port.
    fn n_fixed_pnode(&self, class: Id<GNode>) -> i32 {
        let _ = class;
        not_ported("DCM2_equal_para::n_fixed_pnode", 0x48_5790)
    }

    /// The test of an ellipse with two or more active TANGENT bonds at the start of [`Self::add_implied_equal_para`]
    /// (0x467560 thru 0x4677e0): `true` if two TANGENT lines with a fixed set have a COINCIDENT point Q on the two
    /// lines, and Q has two COINCIDENT points R and S on the ellipse and on the first line, with DISTANCE d nodes from
    /// Q of the same value (a relative tolerance of 0.0001). O(t² c²) in the TANGENT and COINCIDENT bonds.
    ///
    /// The TANGENT bonds come from the top of the stack (`store_all_active(7)`). Each DISTANCE d node of the walk must
    /// not be an internal equal distance, not renormalised (slot 82, [`Self::d_directed`]), and with no variable
    /// (+128).
    fn ellipse_between_fixed_lines(&self, g: Id<GNode>) -> bool {
        let tangents = self.active_of_kind(g, ConstraintKind::TANGENT);
        let distances = self.active_of_kind(g, ConstraintKind::DISTANCE);
        if distances.is_empty() || self.active_of_kind(g, ConstraintKind::COINCIDENT).len() <= 1 {
            return false;
        }
        let fixed_line = |h: Id<Bond>| {
            let line = self.partner(h);
            (self.geometry(line).kind == GeometryKind::LINE && self.fixed_set_node(line, None).is_some())
                .then_some(line)
        };
        for (i, &a) in tangents.iter().enumerate() {
            let Some(first) = fixed_line(a) else {
                continue;
            };
            for &b in &tangents[i + 1..] {
                let Some(second) = fixed_line(b) else {
                    continue;
                };
                if self.common_point_with_equal_distances(g, first, second, &distances) {
                    return true;
                }
            }
        }
        false
    }

    /// The inner walks of [`Self::ellipse_between_fixed_lines`] for the two fixed TANGENT lines `first` and `second`
    /// of the ellipse `g`, with the active DISTANCE bonds `distances` of `g`. O(d c²).
    fn common_point_with_equal_distances(
        &self,
        g: Id<GNode>,
        first: Id<GNode>,
        second: Id<GNode>,
        distances: &[Id<Bond>],
    ) -> bool {
        let plain = |d: Id<DNode>| {
            !self.an_internal_equal_distance(d) && !self.d_directed(d) && !self.dimension_has_variable(d)
        };
        for &h in distances {
            let d = self.bonds[h].d_node;
            let q = self.partner(h);
            if !plain(d) || !self.coincident_to(q, first) || !self.coincident_to(q, second) {
                continue;
            }
            let on_q = self.active_of_kind(q, ConstraintKind::DISTANCE);
            if i32::try_from(on_q.len()).unwrap_or(i32::MAX) <= 2 {
                continue;
            }
            for &r in &on_q {
                let dr = self.bonds[r].d_node;
                let rp = self.partner(r);
                if !plain(dr)
                    || self.geometry(rp).kind != GeometryKind::POINT
                    || !self.coincident_to(rp, g)
                    || !self.coincident_to(rp, first)
                {
                    continue;
                }
                let class = self.g_nodes[rp].identity_class;
                let equal = on_q.iter().any(|&s| {
                    let ds = self.bonds[s].d_node;
                    let sp = self.partner(s);
                    let sc = self.g_nodes[sp].identity_class;
                    // 0x468c72: `comisd |a − b|, a·0.0001` with `ja` to the next d node. A NaN is a match.
                    plain(ds)
                        && self.geometry(sp).kind == GeometryKind::POINT
                        && (sc <= 0 || sc != class)
                        && self.coincident_to(sp, g)
                        && self.coincident_to(sp, second)
                        && {
                            let a = self.d_nodes[dr].data.value();
                            jbe((a - self.d_nodes[ds].data.value()).abs(), a * DISTANCE_TOLERANCE)
                        }
                });
                if equal {
                    return true;
                }
            }
        }
        false
    }

    /// `implied_coincident(a1, a2, &d, &star, &component)` (0x466e70, static): the COINCIDENT of `a1` that makes `a1`
    /// coincident to `a2`, or `None`. O(b) in the bonds of `a1`.
    ///
    /// 1. The COINCIDENT bonds of `a1` (`store_all_bonds(6)`, also the passive bonds, from the top). The first active
    ///    bond to a node with the identity class (+144, more than 0) of `a2` gives its d node. The last passive such
    ///    bond is kept.
    /// 2. With a kept bond: the active dependence bonds (the type 15) of `a1` from the top. The first one whose
    ///    dependent (the g node of the first bond) has the class of `a2` gives the kept d node.
    /// 3. Else the symmetry part: the symmetry bonds (the type 40) of `a1` and `a2` and the concentric points of two
    ///    circles. With no symmetry bond on `a1`, the result is `None`.
    ///
    /// # Panics
    ///
    /// For a symmetry bond on `a1` at step 3: `DCM2_g_node::symmetric`, `equal_radius`, `symmetric_to`, `concentric`,
    /// and the slots 287, 303, and 304 of the symmetry d nodes have no port in this function.
    #[must_use]
    pub fn implied_coincident(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<ImpliedCoincident> {
        let class = self.g_nodes[a2].identity_class;
        let same = |n: Id<GNode>| {
            let c = self.g_nodes[n].identity_class;
            c > 0 && c == class
        };
        let mut bonds = Vec::new();
        self.store_all_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut bonds);
        let mut kept = None;
        for &h in bonds.iter().rev() {
            if !same(self.partner(h)) {
                continue;
            }
            kept = Some(self.bonds[h].d_node);
            if !self.bonds[h].passive {
                return kept.map(Self::plain_implied);
            }
        }
        if let Some(d) = kept {
            let dependences = self.active_of_kind(a1, ConstraintKind(DEPENDENCE));
            let found = dependences.into_iter().any(|m| {
                let x = &self.d_nodes[self.bonds[m].d_node];
                same(self.bonds[x.bonds[0]].g_node)
            });
            if found {
                return Some(Self::plain_implied(d));
            }
        }
        let mut symmetries = Vec::new();
        self.store_all_bonds_of_kind(a1, ConstraintKind(SYMMETRY_BOND), None, &mut symmetries);
        if !symmetries.is_empty() {
            not_ported(
                "the symmetry part of implied_coincident (symmetric, equal_radius, and the slots 287, 303, and 304)",
                0x46_6e70,
            );
        }
        None
    }

    /// The result of [`Self::implied_coincident`] with the d node `d` and no symmetry.
    const fn plain_implied(d: Id<DNode>) -> ImpliedCoincident {
        ImpliedCoincident {
            d,
            star: None,
            component: 0,
        }
    }

    /// `DCM2_separated_spline_point(curve, point)` (0x9382c0): the identical of `point` (`stack_all_identicals`, from
    /// the top) in the set of `curve` (`my_set`), or `None`. A curve with no set gives `None` at once. O(n) in the
    /// identicals of `point`.
    ///
    /// # Panics
    ///
    /// For a curve with a set: the port has no set g nodes, thus no identical walk.
    #[must_use]
    pub fn separated_spline_point(&self, curve: Id<GNode>, point: Id<GNode>) -> Option<Id<GNode>> {
        let _set = self.my_set(curve)?;
        let _ = point;
        not_ported("the identicals of a set in DCM2_separated_spline_point", 0x93_82c0)
    }
}
