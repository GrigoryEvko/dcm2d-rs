//! Walk 2 of `DCM2_process_equal_parameters` (0x46c5d0): `add_implied_equal_para` (0x467500, static) with its static
//! helper `implied_coincident` (0x466e70), `DCM2_separated_spline_point` (0x9382c0), and the search for the equal
//! parameter class of a p node: `DCM2_g_node::find_equal_para` (0x4693c0) and `DCM2_p_node::equal_para` (0x853e80).
//!
//! The class `DCM2_equal_para` (vtable 0xdc7e70, the equal size of two p nodes with the same parameter) has no port.
//! Thus `find_equal_para` gives null for each p node of the port. `DCM2_st_same_point_tangent` (0xa8c130) uses the
//! turning bounds of [`crate::construct::turning_bounds`].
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
    /// The equal distance handler gives a null `equal_para_pnode` (0x471360). The equal parameter handler of an internal
    /// PARAMETER_VALUE gives its p node.
    #[must_use]
    pub fn find_equal_para(&self, g1: Id<GNode>, g2: Id<GNode>, p: Id<PNode>, active_only: bool) -> Option<Id<GNode>> {
        self.find_equal_para_of(g1, g2, Some(p), active_only)
    }

    /// [`Self::find_equal_para`] with the p node `p`, or with a null p node (`None`): then the first bond of an
    /// internal equal dimension to `g2` gives the result, with no test of `equal_para_pnode`. Slot 275 of a d node
    /// that is not of an equal parameter gives null. O(b) in the bonds of `g1`.
    #[must_use]
    pub(crate) fn find_equal_para_of(
        &self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        p: Option<Id<PNode>>,
        active_only: bool,
    ) -> Option<Id<GNode>> {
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
            if internal && self.partner(h) == g2 && p.is_none_or(|p| self.equal_para_pnode(d) == Some(p)) {
                return self.equal_para_of(d);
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

    /// Slot 187 of the geometry of `g` (the parametric accuracy, +1496 of a spline, +440 of an ellipse): the accuracy
    /// of the parametric limits (`calc_par_acc`), with the period 2π for an ellipse. O(1).
    ///
    /// # Panics
    ///
    /// For a curve that is not a spline or an ellipse: the port reads the accuracy only from these limits.
    pub(crate) fn parametric_accuracy(&self, g: Id<GNode>) -> f64 {
        let relative = self.globals.resolutions.relative;
        match self.geometry(g).kind {
            GeometryKind::SPLINE => self.spline(g).limits.accuracy(relative),
            GeometryKind::ELLIPSE => crate::model::help_parameter::ParametricLimits::ELLIPSE.accuracy(relative),
            _ => not_ported(
                "slot 187 (the parametric accuracy) of a curve that is not a spline or an ellipse",
                0x46_7500,
            ),
        }
    }

    /// `DCM2_dim_end::dm_help_point(geometry, hp)` (0x38c340) of the end of the bond `b` on its curve (the alias 3),
    /// with `hp` a new help parameter of the curve (`DCM2_help_point(geometry, false)`, 0x61c740). O(1).
    ///
    /// The help parameter gets `new_parameter` (slot 8) of `DCM2_dimension_data::dimension_parameter` (0x384810) of
    /// the end, in the limits of the curve. The second value is `true` if the help object of the end is locked (+28
    /// or +32 is 1): then the original sets +28 of `hp`. `None` if the end has no help object (the d node data +24 of
    /// the end is null), where the original writes the point of the geometry (slot 169) into `hp`.
    pub(crate) fn curve_end_help_parameter(
        &self,
        b: Id<Bond>,
    ) -> Option<(crate::model::help_parameter::HelpParameter, bool)> {
        let globals = self.bond_globals();
        let curve = self.bond_geometry(self.bonds[b].g_node);
        let limits = super::normal_help::curve_limits(&curve);
        let d = &self.d_nodes[self.bonds[b].d_node];
        let end = d.data.parameters[usize::from(d.bonds[1] == b)]?;
        let mut help = crate::model::help_parameter::HelpParameter::new(false);
        help.new_parameter(end.help.parameter(globals.view.state, true), limits, globals.epsilon);
        Some((help, end.help.locked()))
    }

    /// `DCM2_st_same_point_tangent(b1, b2, false)` (0xa8c130) with the bond data of the COINCIDENT bond `h` and of the
    /// TANGENT bond `k` (`DCM2_collect_bond_data`, 0x61e030: slot 326 `load_into_bond(b, h, null, false)`). For a
    /// passive `h` with no parameter bits (+28 and +32 of the help point are not 1), the original gives the bit +28 to
    /// the help point of the first bond data for the call. O(1).
    ///
    /// The steps of the port, with C the curve, P the point of `h`, and L the line of `k`:
    ///
    /// 1. `dm_help_point` of the end of C of `h` gives the help parameter H1 (the parameter of the help object of the
    ///    end, `new_parameter` in the limits of C). A locked H1 (+28 or +32 is 1) gives H1′ = H1 and P′ = the point P
    ///    (slot 169). Else `DCM2_gm_turning_point(C, H1, P)`: the point case of `DCM2_ellipse_turning_point`
    ///    (0x446fb0) for an ellipse, else the projection of P onto C (`DCM2_parametric_projected_point`, 0x77dc90)
    ///    from H1. A failed turning point gives `false`.
    /// 2. `dm_help_point` of the end of C of `k` gives H2, and `dm_help_point_f` gives the point of L (slot 169) as
    ///    the help vector of L. With H2 not locked, `DCM2_gm_turning_point(C, H2, L)`: the line case of
    ///    `DCM2_ellipse_turning_point` or of `DCM2_parametric_turning_point` (0x781de0) gives H2′. A failed turning
    ///    point gives `false`.
    /// 3. If L (manager globals +88) is more than |H1′ − H2′| (`vector(true)` of the two, `D3U_vec2::length`), the
    ///    result is `true`.
    /// 4. With t1 and t2 the parameters of H1′ and H2′ and the limits of C (slot 66): t1 at the upper limit and t2 at
    ///    the lower limit (`parameter_values_equal`, slot 85), or the opposite, gives `false`.
    /// 5. (b0, b1) are the turning bounds of H1′ with P ([`parametric_turning_bounds`]). A locked H1′ (and a free H2′)
    ///    gives (lo, hi) of the turning bounds of H2′ with L, widened to the parameter of H2. Else lo = t2 and hi =
    ///    10a + t2, with a the parametric accuracy of C.
    /// 6. For an ellipse, b0 and b1 increase by π if the dot product of the directions (slot 172) of the curve of the
    ///    two bond data is negative. The two bond data have the same curve here, thus the product is not negative.
    /// 7. [`overlapping_bounds`] of (b0, b1) and (lo, hi) must be `true`, else the result is `false`.
    /// 8. If the turning bounds of H2′ with L succeed, with lo′ = lo − a and hi′ = a + hi: the parameter of H2 and t2
    ///    strictly in (lo′, hi′), and t1 not in [lo′, hi′], give `false`.
    /// 9. The alias of L (slot 3) is not 3, thus the result is `true`.
    ///
    /// The tests of the identical points and the parallel tangents of the original (`DCM2_vec_2d::identical`,
    /// `tangent_direction`) give values that only a partner with the alias 3 reads in step 9.
    ///
    /// # Panics
    ///
    /// For a locked H2 (the branches of `new_parameter` of the two help points), and for the panics of the turning
    /// points, the turning bounds, and `parameter_values_equal`.
    pub(crate) fn st_same_point_tangent(&self, h: Id<Bond>, k: Id<Bond>) -> bool {
        use crate::construct::spline_root::{help_parameter_point, parametric_line_turning_point};
        use crate::construct::turning_bounds::{overlapping_bounds, parametric_accuracy, parametric_turning_bounds};
        use crate::model::help_parameter::HelpParameter;
        let globals = self.bond_globals();
        let ctx = globals.view;
        let curve_node = self.bonds[h].g_node;
        let curve = self.bond_geometry(curve_node);
        let limits = super::normal_help::curve_limits(&curve);
        let end_help = |b: Id<Bond>| {
            self.curve_end_help_parameter(b).unwrap_or_else(|| {
                not_ported(
                    "dm_help_point of a curve end with no help parameter in DCM2_st_same_point_tangent",
                    0xa8_c130,
                )
            })
        };
        let (h1, locked) = end_help(h);
        let point = self.bond_geometry(self.partner(h));
        let line_kind = self.geometry(self.partner(k)).kind;
        if line_kind != GeometryKind::LINE || point.kind != GeometryKind::POINT {
            not_ported(
                "DCM2_gm_turning_point of a curve and a partner that is not a point or a line in \
                 DCM2_st_same_point_tangent",
                0xa8_c130,
            );
        }
        let h1_out = if locked {
            // The help point of the turning point gets `set_value(parameter(true))` of H1 and +28 = 1.
            HelpParameter { dword_28: 1, ..h1 }
        } else if curve.kind == GeometryKind::ELLIPSE {
            let mut out = HelpParameter::new(false);
            let mut hp = crate::measure::dimension_points::HelpVector::default();
            if !crate::construct::ellipse::ellipse_point_turning_point(&curve, &h1, &point, &mut out, &mut hp, &globals)
            {
                return false;
            }
            out
        } else {
            let p = point.value(&ctx);
            let t0 = h1.parameter(ctx.state, true);
            let (ok, _, t) = crate::construct::spline_root::parametric_projected_point(p, t0, &curve, &globals);
            if !ok {
                return false;
            }
            let mut out = HelpParameter::new(false);
            out.new_parameter(t, limits, globals.epsilon);
            out
        };
        let (h2, locked) = end_help(k);
        if locked {
            not_ported(
                "the locked help parameter of the TANGENT in DCM2_st_same_point_tangent",
                0xa8_c130,
            );
        }
        let line = self.bond_geometry(self.partner(k));
        let h2_out = if curve.kind == GeometryKind::ELLIPSE {
            let mut out = HelpParameter::new(false);
            let mut hl = crate::measure::dimension_points::HelpVector::default();
            if !crate::construct::ellipse::ellipse_line_turning_point(&curve, &h2, &line, &mut out, &mut hl, &globals) {
                return false;
            }
            out
        } else {
            let Some((out, _)) = parametric_line_turning_point(&curve, &h2, &line, &globals, 0) else {
                return false;
            };
            out
        };
        let a = help_parameter_point(&curve, &h1_out, &ctx);
        let b = help_parameter_point(&curve, &h2_out, &ctx);
        if globals.linear > (a - b).length() {
            return true;
        }
        let t1 = h1_out.parameter(ctx.state, true);
        let t2 = h2_out.parameter(ctx.state, true);
        if limits.limited {
            // The two points at the opposite limits (0xa8c6f5 thru 0xa8c798).
            let equal = |x: f64, y: f64| self.parameter_values_equal(curve_node, x, y);
            if equal(t1, limits.hi) && equal(t2, limits.lo) {
                return false;
            }
            if equal(t1, limits.lo) && equal(t2, limits.hi) {
                return false;
            }
        }
        let (_, mut b0, mut b1) = parametric_turning_bounds(&curve, &h1_out, &point, None, &globals);
        let (lo, hi) = if !h1_out.locked() || h2_out.locked() {
            let accuracy = parametric_accuracy(&curve, &globals);
            (t2, accuracy * 10.0 + t2)
        } else {
            let (_, mut lo, mut hi) = parametric_turning_bounds(&curve, &h2_out, &line, None, &globals);
            let p = h2.parameter(ctx.state, true);
            if lo > p {
                lo = p;
            }
            if p > hi {
                hi = p;
            }
            (lo, hi)
        };
        if curve.kind == GeometryKind::ELLIPSE {
            // The directions (slot 172) of the curve of the two bond data, which are the same geometry here.
            let d = curve.direction(&ctx);
            if 0.0 > d.dot(d) {
                b0 += core::f64::consts::PI;
                b1 += core::f64::consts::PI;
            }
        }
        if !overlapping_bounds(&curve, &globals, b0, b1, lo, hi) {
            return false;
        }
        let (ok, lo, hi) = parametric_turning_bounds(&curve, &h2_out, &line, None, &globals);
        if ok {
            let accuracy = parametric_accuracy(&curve, &globals);
            let p = h2.parameter(ctx.state, true);
            let lo = lo - accuracy;
            let hi = accuracy + hi;
            if p > lo && hi > p && t2 > lo && hi > t2 && (lo > t1 || t1 > hi) {
                return false;
            }
        }
        // The alias (slot 3) of the line of the TANGENT is 1, not 3, thus the result is `true` (0xa8cb10).
        true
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
    /// 1. The classes E1 and E2 of `p1` and `p2` ([`Self::equal_parameter_of_ends`], the active bonds only).
    /// 2. With no class: `new_equal_size_class`, a new `DCM2_equal_para` with the g2 globals of the g node of `p1`, at
    ///    the head of the unknown list, `DCM2_equal_scalar::initialise`, and the identity class +2508 + 1 at +144.
    ///    Then `make_equal_parameter` (0x4692c0) of `p1` and of `p2` with no origin.
    /// 3. E1 = E2: no change. Only E2: `make_equal_parameter` of `p1` in E2. Only E1: of `p2` in E1.
    ///
    /// The result is 1.
    ///
    /// # Panics
    ///
    /// For two different classes: slot 368 of E1 (`DCM2_equal_size::make_equal`, the merge of the classes), task B.3.
    pub(crate) fn make_equal_para(&mut self, p1: Id<PNode>, p2: Id<PNode>) -> bool {
        let e1 = self.equal_parameter_of_ends(p1);
        let e2 = self.equal_parameter_of_ends(p2);
        let p = self.partition_of_p(p1);
        let list = self.partitions[p].system_dimensions;
        match (e1, e2) {
            (None, None) => {
                self.partitions[p].plan.equal_size_classes += 1;
                let class = self.partitions[p].plan.equal_size_classes;
                let size = self.new_equal_size(p, class, super::equal_distance::EqualSizeKind::Para);
                self.partitions[p].plan.identity_count += 1;
                self.g_nodes[size].identity_class = self.partitions[p].plan.identity_count;
                self.make_equal_parameter(p1, size, list, None);
                self.make_equal_parameter(p2, size, list, None);
            }
            (Some(a), Some(b)) if a == b => {}
            (None, Some(b)) => {
                self.make_equal_parameter(p1, b, list, None);
            }
            (Some(a), None) => {
                self.make_equal_parameter(p2, a, list, None);
            }
            (Some(_), Some(_)) => not_ported(
                "the merge of two equal parameter classes (slot 368) in DCM2_p_node_util::make_equal_para",
                0x85_8ef0,
            ),
        }
        true
    }

    /// `DCM2_g_node::find_equal_para(g2, p, true)` (0x4693c0) on the g node of the p node `p`, with g2 the other end
    /// of the d node of its bond, as `make_equal_para` (0x858ef0) calls it. O(b) in the bonds of the g node.
    fn equal_parameter_of_ends(&self, p: Id<PNode>) -> Option<Id<GNode>> {
        let h = self.p_nodes.nodes[p].bond;
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        self.find_equal_para(self.parametric(p), self.bonds[pair].g_node, p, true)
    }

    /// `DCM2_equal_para::n_fixed_pnode(null)` (0x485790) of the equal parameter class `class`: the number of the
    /// active hes nodes (the count +16, from the head) whose p node (`equal_para_pnode`) is fixed (+248 is 0). O(h).
    pub(crate) fn n_fixed_pnode(&self, class: Id<GNode>) -> i32 {
        let es = self.equal_size(class);
        let active = &es.hes[..es.active.min(es.hes.len())];
        let fixed = active
            .iter()
            .filter_map(|&x| self.equal_para_pnode(x))
            .filter(|&q| self.p_nodes.nodes[q].fixed == FixedState::FIXED)
            .count();
        i32::try_from(fixed).unwrap_or(i32::MAX)
    }

    /// The p node q of `DCM2_equal_para::n_fixed_pnode(&q)` (0x485790) of the equal parameter class `class`: the last
    /// fixed p node of the walk of [`Self::n_fixed_pnode`], or `None` if the count is 0. O(h).
    pub(crate) fn last_fixed_pnode(&self, class: Id<GNode>) -> Option<Id<PNode>> {
        let es = self.equal_size(class);
        let active = &es.hes[..es.active.min(es.hes.len())];
        active
            .iter()
            .rev()
            .filter_map(|&x| self.equal_para_pnode(x))
            .find(|&q| self.p_nodes.nodes[q].fixed == FixedState::FIXED)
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
    /// 3. Else the symmetry part (the private `implied_coincident_by_symmetry`): the symmetry bonds (the type 40) of
    ///    `a1` and `a2` and the concentric points of two circles. With no symmetry bond on `a1`, the result is `None`.
    ///
    /// # Panics
    ///
    /// As `self_symmetric_with` and `symmetric_to` in the symmetry part.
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
        self.implied_coincident_by_symmetry(a1, a2)
    }

    /// The symmetry part of `implied_coincident(a1, a2, &d, &star, &component)` (0x466e70, the decompiled lines 138 to
    /// 266). O(s₁·s₂·b) in the symmetry bonds of the two nodes and the COINCIDENT bonds.
    ///
    /// C1 and C2 are the centres (`concentric_point(g, false)`) of `a1` and `a2` if they are circles (the types 2 and
    /// 12). S1 and S2 are the symmetry bonds (the type 40) of `a1` and `a2` (`store_all_bonds(40)`, also the passive
    /// ones), read from the top. For each bond h of S1 with the star partner P1, the d node D1, and the axis X1 (slot
    /// 287):
    ///
    /// 1. A passive h needs C1, `equal_radius(a1, P1, false)`, the centre Q of P1, and Q symmetric to C1 about X1
    ///    (`DCM2_g_node::symmetric`). Else the next bond.
    /// 2. If `a2` is symmetric to itself about X1 (slot 261 with `false`): with an active angle component of D1 (slot
    ///    303), the COINCIDENT of P1 and `a2` (`coincident_to(P1, a2, &d)`) gives the result with the star D1 and the
    ///    component 2 for a line `a2`. Else the next bond of S1.
    /// 3. Else each bond k of S2 with the star partner P2, the d node D2, and the axis X2 whose identity class (+144,
    ///    more than 0) is the class of X1: a passive k needs C2, `equal_radius(a2, P2, false)`, a centre of P2, and the
    ///    node M = `symmetric_to(C2, X2, false, &D2, false, false)` concentric to P2 (`symmetric_to` can write a new
    ///    D2). Then, with an active centre component of D2 (slot 304), the COINCIDENT of P1 and P2 gives the result
    ///    with the star D2 and the component 1 for a line `a2`, or 2 for a circle `a2`.
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetric_with`] and [`Self::symmetric_to`].
    fn implied_coincident_by_symmetry(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<ImpliedCoincident> {
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let centre = |g: Id<GNode>| circle(g).then(|| self.concentric_point(g, false)).flatten();
        let (c1, c2) = (centre(a1), centre(a2));
        let s1 = self.all_bonds_stack(a1, ConstraintKind(SYMMETRY_BOND));
        let s2 = self.all_bonds_stack(a2, ConstraintKind(SYMMETRY_BOND));
        let axis_of = |d: Id<DNode>| {
            let star = self
                .symmetry_star_of_d(d)
                .expect("a SYMMETRY d node (the type 40) is a star d node of a symmetry star");
            self.star_third_node(star)
        };
        let line = self.geometry(a2).kind == GeometryKind::LINE;
        for &h in &s1 {
            let (d1, p1) = (self.bonds[h].d_node, self.star_partner(h));
            let x1 = axis_of(d1);
            if self.bonds[h].passive {
                let symmetric = c1.is_some_and(|c1| {
                    self.equal_radius_classes(a1, p1)
                        && self
                            .concentric_point(p1, false)
                            .is_some_and(|q| self.g_symmetric(q, c1, x1))
                });
                if !symmetric {
                    continue;
                }
            }
            if self.self_symmetric_with(a2, x1, false) {
                if !self.active_angle_component(d1) {
                    continue;
                }
                let Some(d) = self.coincident_d_node(p1, a2) else {
                    continue;
                };
                return Some(ImpliedCoincident {
                    d,
                    star: Some(d1),
                    component: if line { 2 } else { 0 },
                });
            }
            let class = self.g_nodes[x1].identity_class;
            for &k in &s2 {
                let (mut d2, p2) = (self.bonds[k].d_node, self.star_partner(k));
                if class <= 0 || class != self.g_nodes[axis_of(d2)].identity_class {
                    continue;
                }
                if self.bonds[k].passive {
                    let Some(c2) = c2 else { continue };
                    if !self.equal_radius_classes(a2, p2) || self.concentric_point(p2, false).is_none() {
                        continue;
                    }
                    let Some((m, written)) = self.symmetric_to(c2, axis_of(d2)) else {
                        continue;
                    };
                    d2 = written.unwrap_or(d2);
                    if !self.concentric(m, p2) {
                        continue;
                    }
                }
                if !self.active_centre_component(d2) {
                    continue;
                }
                let Some(d) = self.coincident_d_node(p1, p2) else {
                    continue;
                };
                let component = if line {
                    1
                } else if circle(a2) {
                    2
                } else {
                    0
                };
                return Some(ImpliedCoincident {
                    d,
                    star: Some(d2),
                    component,
                });
            }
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
    /// the top) in the set of `curve` (`my_set(false)`), or `None`. A curve with no set gives `None` at once. The
    /// stack holds `point` and its identicals ([`Self::prg_stack_all_identicals`]), and the pops start at the last
    /// push. O(k·b) in the identicals of `point` and their bonds.
    #[must_use]
    pub fn separated_spline_point(&self, curve: Id<GNode>, point: Id<GNode>) -> Option<Id<GNode>> {
        let set = self.my_set(curve)?;
        self.prg_stack_all_identicals(point)
            .into_iter()
            .rev()
            .find(|&x| self.my_set(x) == Some(set))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1, 2, and 3, of which 1 and 2 are in one internal set, and 3 is in no set.
    fn points_and_a_set() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([2.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        s.add_to_set(points[0], set);
        s.add_to_set(points[1], set);
        (s, points)
    }

    #[test]
    fn a_point_in_the_set_of_the_curve_is_its_own_separated_point() {
        let (s, [a, b, _]) = points_and_a_set();
        assert_eq!(s.separated_spline_point(a, b), Some(b));
    }

    #[test]
    fn a_point_with_no_identical_in_the_set_has_no_separated_point() {
        let (s, [a, _, c]) = points_and_a_set();
        assert_eq!(s.separated_spline_point(a, c), None);
        // A curve with no set gives no separated point, also for a point in a set.
        assert_eq!(s.separated_spline_point(c, a), None);
    }
}
