//! The pre-solve case 5 of `DCM2_subdiagram_pre_solve` (0x870350): an arc length equation whose circle, centre,
//! lines, and two end points are in a known configuration (task B.3).

use dcm_frustum::app::Application;

use super::super::node::contains_member;
use super::super::subdiagram::Subdiagram;
use crate::construct::bond::BondData;
use crate::construct::circle_centre::t_c_cp_1d;
use crate::construct::points_lines::two_bonds::{r_2d, t_2d};
use crate::measure::residual::d_node_angle;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::circle_root::measured_circle_root;
use crate::system::e_node::{ENode, EType};
use crate::system::newton_1d::{Newton1d, Nr1Interface};
use crate::system::nodes::{DNode, GNode, RNode, VNode};

/// The type bits of a geometry with a radius (`measured_circle_root` tests them first, as `dm_circle_root`).
const RADIUS_TYPE_BITS: u32 = 0x404;

/// The interfaces `DCM2_arc_length_radius_NR_solver` (vtable 0xd98f28) and `DCM2_arc_length_radius_NR_solver_other`
/// (vtable 0xd98fa0) of `approximation_for_radius_for_case_5`: the residual of the arc length of a circle with the
/// radius R and the chord c. Each field gives its offset in the object.
struct ArcLengthRadiusSolver {
    /// The arc length L (+8)
    length: f64,
    /// The chord c (+16)
    chord: f64,
    /// The tolerance (+24): the linear accuracy (g2 globals +88)
    tolerance: f64,
    /// The low tolerance (+32): the linear resolution (manager globals +88)
    low: f64,
    /// `true` for the second class, whose arc is more than a half circle
    other: bool,
}

impl Nr1Interface for ArcLengthRadiusSolver {
    /// `NR1_data(r, d, R)` (0x86d4d0, and 0x86d620 for the second class). The result is `false` if the tolerance is
    /// more than R, or if 1 − tolerance is not more than |s| with s = c / (2R). The first class gives
    /// r = L − asin(s)·2R and d = (1 / √(1 − s²))·(c / R) − 2·asin(s). The second class gives
    /// r = L − (asin(−s) + π)·2R and d = −2a − (1 / √(1 − s²))·(c / R) with a = asin(−s) + π.
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        use d3u::maths;
        const PI: f64 = std::f64::consts::PI;
        if self.tolerance > x {
            return false;
        }
        let twice = x + x;
        let s = self.chord / twice;
        if crate::branch::jbe(1.0 - self.tolerance, s.abs()) {
            return false;
        }
        // The original takes `sqrtsd`, or the `sqrt` of the library for a negative argument. After the test above
        // the argument is positive, and the two give the same bits.
        let root = maths::sqrt;
        if self.other {
            *r = self.length - (maths::asin(-s) + PI) * twice;
            let a = maths::asin(-s) + PI;
            let q = self.chord / x;
            let sq = root(1.0 - s * s);
            *d = -(a + a) - (1.0 / sq) * q;
        } else {
            *r = self.length - maths::asin(s) * twice;
            let s2 = self.chord / twice;
            let a = maths::asin(s2);
            let q = self.chord / x;
            let sq = root(1.0 - s2 * s2);
            *d = (1.0 / sq) * q - (a + a);
        }
        true
    }

    /// `NR1_solved(r)` (0x871480, 0x8714d0): the tolerance (+24) is more than |r|.
    fn solved(&self, r: f64) -> bool {
        self.tolerance > r.abs()
    }

    /// `NR1_solved_low(r)` (0x8714a0, 0x8714f0): the low tolerance (+32) is more than |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.low > r.abs()
    }

    /// `NR1_max_step(&max)` (0x86d4b0, 0x86d4c0): the chord (+16), and the result 1.
    fn max_step(&self) -> Option<f64> {
        Some(self.chord)
    }
}

/// The result of `DCM2_e_node_util::arc_length_equation(e, &value, &v1, &v2)` (0x45c200) for an arc length equation.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ArcLengthEquation {
    /// The value of the arc length (`value`): the value of the dimension data of the arc length d node
    pub value: f64,
    /// The variable of the winding angle (`v1`): the variable of the term whose `DCM2_variable` has the byte +131
    pub angle: Id<GNode>,
    /// The variable of the radius (`v2`): the variable of the other term
    pub radius: Id<GNode>,
}

/// The eight nodes of `find_case_5_configuration` (0x86f2d0), in the order of its arguments.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Case5Configuration {
    /// The circle member (a1): a circle (the type 2 or 12) with one active radius
    pub circle: Id<GNode>,
    /// The centre (a2): the active concentric point of the circle
    pub centre: Id<GNode>,
    /// The first line (a3): the original (slot 62) of the first node of the angle d node
    pub line_1: Id<GNode>,
    /// The second line (a4): the original (slot 62) of the second node of the angle d node
    pub line_2: Id<GNode>,
    /// The first end point (a5): a fixed point on the circle and on the first line
    pub point_1: Id<GNode>,
    /// The second end point (a6): a fixed point on the circle and on the second line
    pub point_2: Id<GNode>,
    /// The angle d node (a7) whose variable is the winding angle variable
    pub angle: Id<DNode>,
    /// The r node (a8) of the active radius of the circle, whose variable is the radius variable
    pub radius: Id<RNode>,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_pre_solve::pre_solve_case_5()` (0x870350): more than 5 members, more than 9 v records, and
    /// more than 1 fixed neighbour, with an arc length equation. Else the result is `false`. O(e·(n + v·f)).
    ///
    /// The loop of a large subdiagram reads only the v records that are e nodes (slot 4, `an_e_node`). The v array
    /// of the original (+64) holds the d, r, and e records. The port keeps the e records in
    /// [`Subdiagram::equations`]. Thus a large subdiagram with no e record gives `false` (measured in `c8_polygon`).
    ///
    /// An e record continues only if [`Self::arc_length_equation`] gives L and the two variables, and
    /// [`Self::find_case_5_configuration`] finds the configuration. Else the loop goes to the next record. Then:
    ///
    /// 1. c is the length of P1 − P2, with the values (slot 169, `value(true)`) of the two end points (P2 first).
    ///    [`Self::approximation_for_radius_for_case_5`] of c and L gives R, or the loop goes to the next record. A
    ///    radius with L > |R| (L the linear resolution, manager globals +88) also goes to the next record.
    /// 2. The radius variable gets R (slot 369, `set_value`). θ0 is the value of the winding angle variable, and
    ///    θ = L / R its new value (slot 369). The flag F is θ0 > π and π > θ, or else θ > π and π > θ0.
    /// 3. The line loop ([`Self::case_5_lines`]) on the members.
    /// 4. Each member with the identity class of the centre (more than 0) gets
    ///    [`Self::point_from_two_distances`]`(M, P1, P2, R, F)`.
    /// 5. The line loop again, but a member with the identity class of the circle (more than 0) first gets
    ///    `DCM2_t_make_concentric(M, centre, T)`, slot 38 of its geometry, and [`Self::radius_from_coi_point`]`(M,
    ///    P1)`, in the place of the line tests.
    ///
    /// The result is `true` after step 5 of an e record, and the loop continues with the next e record. O(e·n).
    ///
    /// # Panics
    ///
    /// For the panics of the constructions.
    pub fn pre_solve_case_5(&mut self, s: &Subdiagram) -> bool {
        const PI: f64 = std::f64::consts::PI;
        let large = s.g.len() > 5 && s.v.len() + s.equations.len() > 9 && s.fixed.len() > 1;
        if !large {
            return false;
        }
        let mut result = false;
        for &e in &s.equations {
            let Some(arc) = self.arc_length_equation(e) else {
                continue;
            };
            let Some(c) = self.find_case_5_configuration(s, arc.angle, arc.radius) else {
                continue;
            };
            let view = self.bond_globals().view;
            let p2 = self.bond_geometry(c.point_2).value(&view);
            let p1 = self.bond_geometry(c.point_1).value(&view);
            let Some(radius) = self.approximation_for_radius_for_case_5((p1 - p2).length(), arc.value) else {
                continue;
            };
            if self.globals.resolutions.linear > radius.abs() {
                continue;
            }
            self.variable_g_set_value(arc.radius, radius);
            let old = self.variable_g_value_in(arc.angle, self.globals.apply_state);
            let angle = arc.value / radius;
            self.variable_g_set_value(arc.angle, angle);
            let flip = if old > PI && PI > angle {
                true
            } else {
                angle > PI && PI > old
            };
            self.case_5_lines(s, &c, false);
            let class = self.g_nodes[c.centre].identity_class;
            if class > 0 {
                for record in &s.g {
                    if self.g_nodes[record.node].identity_class == class {
                        let _ = self.point_from_two_distances(record.node, c.point_1, c.point_2, radius, flip);
                    }
                }
            }
            self.case_5_lines(s, &c, true);
            result = true;
        }
        result
    }

    /// The line loops of `pre_solve_case_5` (0x870350, the steps 3 and 5): each member M from the start. O(n·b) in
    /// the members and their COINCIDENT bonds.
    ///
    /// With `circle` (the step 5), a member with the identity class of the circle (more than 0) gets
    /// `DCM2_t_make_concentric(M, centre, T)` from the identity, slot 38 of its geometry (`apply_transform(T,
    /// false)`), and [`Self::radius_from_coi_point`]`(M, P1)`, and the loop goes to the next member.
    ///
    /// M goes with the first line if it has the identity class of the line (more than 0), or if slot 113 of M
    /// (`angle_only`) is true and M is parallel to the line (`DCM2_g_node::parallel`), or if the original of M (slot
    /// 62) is `coincident_to` the centre and then the first end point. Then M gets
    /// [`Self::case_5_line_through_points`]`(M, centre, P1)`. Else the same tests with the second line and the second
    /// end point give `line_through_points(M, centre, P2)`.
    pub fn case_5_lines(&mut self, s: &Subdiagram, c: &Case5Configuration, circle: bool) {
        for record in &s.g {
            let m = record.node;
            let class = self.g_nodes[m].identity_class;
            if circle {
                let own = self.g_nodes[c.circle].identity_class;
                if own > 0 && own == class {
                    let t = self.ctf_t_make_concentric(m, c.centre);
                    self.gm_transform(m, &t);
                    let _ = self.radius_from_coi_point(m, c.point_1);
                    continue;
                }
            }
            if self.case_5_line_match(m, c.line_1, c.centre, c.point_1) {
                let _ = self.case_5_line_through_points(m, c.centre, c.point_1);
            } else if self.case_5_line_match(m, c.line_2, c.centre, c.point_2) {
                let _ = self.case_5_line_through_points(m, c.centre, c.point_2);
            }
        }
    }

    /// The test of a member `m` for the line `line` in [`Self::case_5_lines`]. O(b) in the COINCIDENT bonds.
    fn case_5_line_match(&self, m: Id<GNode>, line: Id<GNode>, centre: Id<GNode>, point: Id<GNode>) -> bool {
        let class = self.g_nodes[line].identity_class;
        if class > 0 && self.g_nodes[m].identity_class == class {
            return true;
        }
        if self.angle_only(m) && self.g_parallel(line, m) {
            return true;
        }
        self.coincident_to(self.split_original(m), centre) && self.coincident_to(self.split_original(m), point)
    }

    /// `DCM2_subdiagram_pre_solve::approximation_for_radius_for_case_5(c, L, &R)` (0x86f890): the radius R of a
    /// circle whose arc of the length L has the chord c, or `None` if |c / L| is more than 1. O(k) in the iterations of
    /// the two solves.
    ///
    /// 1. x = c / L. x > 1 or −1 > x gives `None` (`comisd` with `ja`, thus a NaN continues).
    /// 2. The estimate is R0 = c / (2·cos(π/2 − 2·acos(x))).
    /// 3. `DCM2_newtraph_1D::run_solver(&R, R0, false, mg, g2, 0)` with a `DCM2_arc_length_radius_NR_solver` (the
    ///    vtable 0xd98f28) gives R if it succeeds. Else the same solve with a
    ///    `DCM2_arc_length_radius_NR_solver_other` (0xd98fa0) gives R if it succeeds. Else R is R0.
    #[must_use]
    pub fn approximation_for_radius_for_case_5(&self, chord: f64, length: f64) -> Option<f64> {
        use d3u::maths;
        const HALF_PI: f64 = std::f64::consts::FRAC_PI_2;
        let x = chord / length;
        if !x.is_nan() && !(-1.0..=1.0).contains(&x) {
            return None;
        }
        let a = maths::acos(x);
        let cosine = maths::cos(HALF_PI - (a + a));
        let estimate = chord / (cosine + cosine);
        let (angular, relative) = (self.globals.resolutions.angular, self.globals.resolutions.relative);
        for other in [false, true] {
            let mut si = ArcLengthRadiusSolver {
                length,
                chord,
                tolerance: self.globals.linear_accuracy,
                low: self.globals.resolutions.linear,
                other,
            };
            if let (true, Some(r)) = Newton1d::default().run_solver(&mut si, estimate, false, 0, angular, relative) {
                return Some(r);
            }
        }
        Some(estimate)
    }

    /// The dimension data and the bond of one end of a construction of the pre-solve: `DCM2_dimension(kind, value,
    /// NON_RIGID)`, the dimension data constructor on the geometries of `g` and `partner` with no application pointer,
    /// and `initialise(true, false)`. The bond is `DCM2_bond_data(g, partner, data, true, v, null)` with v the value of
    /// the data. O(1).
    #[must_use]
    pub fn pre_solve_bond(&self, g: Id<GNode>, partner: Id<GNode>, kind: ConstraintKind, value: f64) -> BondData<'_> {
        let kinds = (self.geometry(g).kind, self.geometry(partner).kind);
        let linear = self.globals.resolutions.linear;
        let mut data = DimensionData::new_with_resolution(kind, false, value, 0, None, Some(kinds), linear);
        data.initialise_roots(true);
        let v = data.value();
        BondData::new(
            Some(self.bond_geometry(g)),
            Some(self.bond_geometry(partner)),
            Some(data),
            true,
            v,
            None,
            self.bond_globals(),
        )
    }

    /// `DCM2_subdiagram_pre_solve::line_through_points(g, a, b)` (0x86fdb0): the bonds of two COINCIDENT (the type 6,
    /// the value 0.0) from `g` to `a` and to `b` ([`Self::pre_solve_bond`], with the value 0.0 of the bond), the root
    /// `DCM2_r_2d(A, B, false, null)`, and `DCM2_t_2d(A, B, root, T, false, false, 0.0)` from the identity. If the
    /// status is not 0, slot 38 of the geometry of `g` (`apply_transform(T, false)`), and the result is `true`. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`r_2d`] and [`t_2d`].
    pub fn case_5_line_through_points(&mut self, g: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        let mut t = Transform2d::IDENTITY;
        let status = {
            let mut first = self.pre_solve_bond(g, a, ConstraintKind::COINCIDENT, 0.0);
            let mut second = self.pre_solve_bond(g, b, ConstraintKind::COINCIDENT, 0.0);
            let root = r_2d(&mut first, &mut second, false, None);
            t_2d(&mut first, &mut second, root, &mut t, false, None)
        };
        if status == TStatus::Failed {
            return false;
        }
        self.gm_transform(g, &t);
        true
    }

    /// `DCM2_subdiagram_pre_solve::point_from_two_distances(g, a, b, d, flip)` (0x86fa60): the bonds of two DISTANCE
    /// (the type 0) of the value `d` from `g` to `a` and to `b` ([`Self::pre_solve_bond`]), the root
    /// `DCM2_r_2d(A, B, false, null)`, with `flip` `DCM2_dm_flip_circle_root(root, 1)`, and `DCM2_t_2d(A, B, root, T,
    /// false, false, 0.0)` from the identity. If the status is not 0, slot 38 of the geometry of `g`, and the result
    /// is `true`. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`r_2d`] and [`t_2d`].
    pub fn point_from_two_distances(&mut self, g: Id<GNode>, a: Id<GNode>, b: Id<GNode>, d: f64, flip: bool) -> bool {
        let mut t = Transform2d::IDENTITY;
        let status = {
            let mut first = self.pre_solve_bond(g, a, ConstraintKind::DISTANCE, d);
            let mut second = self.pre_solve_bond(g, b, ConstraintKind::DISTANCE, d);
            let root = r_2d(&mut first, &mut second, false, None);
            let root = if flip { CircleRoot(root).flip(1).0 } else { root };
            t_2d(&mut first, &mut second, root, &mut t, false, None)
        };
        if status == TStatus::Failed {
            return false;
        }
        self.gm_transform(g, &t);
        true
    }

    /// `DCM2_subdiagram_pre_solve::radius_from_coi_point(g, p)` (0x8700d0): the circle `g` keeps its centre and goes
    /// through the point `p`. O(1).
    ///
    /// 1. d is the length of C − P, with the values (slot 169) of `p` (first) and of `g`.
    /// 2. The dimension data of a COINCIDENT (the type 6) with the value d from `g` to `p`, and `initialise(true,
    ///    false)`. The root is `dm_circle_root(false)` of the data ([`measured_circle_root`] for a circle end).
    /// 3. The bond `DCM2_bond_data(g, p, first end, 0.0)` (0x2bb7c0) with the root argument (+44) of step 2.
    /// 4. `DCM2_t_c_cp_1d(g, B, T)` from the identity ([`t_c_cp_1d`], the centre is not the partner). If the status
    ///    is not 0, slot 38 of the geometry of `g`, and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`measured_circle_root`] and [`t_c_cp_1d`].
    pub fn radius_from_coi_point(&mut self, g: Id<GNode>, p: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let pv = self.bond_geometry(p).value(&view);
        let gv = self.bond_geometry(g).value(&view);
        let d = (gv - pv).length();
        let mut t = Transform2d::IDENTITY;
        let status = {
            let kinds = (self.geometry(g).kind, self.geometry(p).kind);
            let linear = self.globals.resolutions.linear;
            let mut data =
                DimensionData::new_with_resolution(ConstraintKind::COINCIDENT, false, d, 0, None, Some(kinds), linear);
            data.initialise_roots(true);
            let (circle, point) = (self.bond_geometry(g), self.bond_geometry(p));
            let radius = |x: Id<GNode>| self.geometry(x).type_bit & RADIUS_TYPE_BITS != 0;
            let root = if radius(g) || radius(p) {
                measured_circle_root(&circle, &point, &view, linear).0
            } else {
                0
            };
            let bond = BondData::with_root(
                Some(circle),
                Some(point),
                Some(data),
                true,
                root,
                0.0,
                self.bond_globals(),
            );
            t_c_cp_1d(&circle, false, &bond, &mut t)
        };
        if status == TStatus::Failed {
            return false;
        }
        self.gm_transform(g, &t);
        true
    }

    /// `DCM2_e_node_util::arc_length_equation(e, &value, &v1, &v2)` (0x45c200): the value and the two variables of
    /// `e` if `e` is the equation of an arc length, else `None`. O(1).
    ///
    /// The steps of the original:
    ///
    /// 1. Slot 154 of the e node (`DCM2_e_node::linear_equation`, 0x458160) is slot 6 of the equation object:
    ///    `DCM2_linear_equation::linear_equation` (0x45d870) gives 1, and the base `DCM2_equation` (0x45d760) gives
    ///    0. Thus each equation that is not `DCM_NON_LINEAR_EQUATION` gives `None`.
    /// 2. The number of cf nodes of the stack (+240, the count at +1040) must be 2.
    /// 3. Slot 309 (`variable_g_node`) of the node of each of the two cf nodes must give a variable.
    /// 4. The byte +131 of the `DCM2_variable` (+208) of one variable, and only one, must be set: that variable is
    ///    the winding angle variable `v1`, and the other is the radius variable `v2`.
    /// 5. With an associated d node (`DCM2_e_node::associated_d_node`, 0x45ad40: slot 65 of the v node at +280), the
    ///    type (+236) must be 31 (ARC_LENGTH). The value is `DCM2_dimension_data::value` of its dimension data (slot
    ///    40), and the result is 1.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 14052: the e node has the vtable 0xdbea40, slot 154 is
    /// 0x458160, the equation object has the vtable 0xd8f580, the type 0, the flags 2, and one cf node. The result
    /// is 0.
    ///
    /// # Panics
    ///
    /// For an equation with no associated d node that passes step 4: the path of `DCM2_rand` and
    /// `matching_derivative_and_sign` comes with task B.3.
    #[must_use]
    pub fn arc_length_equation(&self, e: Id<ENode>) -> Option<ArcLengthEquation> {
        let node = &self.e_nodes[e];
        if node.equation.kind != EType::NON_LINEAR || node.terms.len() != 2 {
            return None;
        }
        let [first, second] = [node.terms[0], node.terms[1]].map(|t| (t.component.is_none()).then_some(t.variable));
        let (first, second) = (
            first.filter(|&v| self.is_variable_g(v))?,
            second.filter(|&v| self.is_variable_g(v))?,
        );
        let (angle, radius) = match (self.variable_angle_flag(first), self.variable_angle_flag(second)) {
            (true, false) => (first, second),
            (false, true) => (second, first),
            _ => return None,
        };
        let Some(d) = self.arc_length_of_e(e) else {
            panic!(
                "the DCM2_rand path of arc_length_equation (0x45c200) for an equation with no associated d node comes \
                 with task B.3"
            );
        };
        (self.d_nodes[d].kind == ConstraintKind::ARC_LENGTH).then(|| ArcLengthEquation {
            value: self.d_nodes[d].data.value(),
            angle,
            radius,
        })
    }

    /// The byte +131 of the `DCM2_variable` (+208) of the variable g node `v`. The constructor (0xb7db30) and
    /// `set_angle` (0xb7dd20) set it together with the kind 1 (+556), for a variable of an angle (slot 105 of its v
    /// node) or of an arc length winding angle. O(1).
    fn variable_angle_flag(&self, v: Id<GNode>) -> bool {
        let node = &self.g_nodes[v];
        if let Some(public) = node.public_variable.as_deref() {
            return public.kind == 1;
        }
        node.variable
            .as_deref()
            .is_some_and(|chain| d_node_angle(self.d_nodes[chain.d_node].kind, false))
    }

    /// `DCM2_subdiagram_pre_solve::find_case_5_configuration(...)` (0x86f2d0) with the winding angle variable `angle`
    /// (a9) and the radius variable `radius` (a10). The result is the configuration, or `None` (the original writes
    /// null into each output). O(n·v·f) in the members, the v records, and the fixed neighbours.
    ///
    /// For each member from the start that is a circle (the type 2 or 12):
    ///
    /// 1. `store_all_active_radii` must give one radius bond. Its r node must have a variable, the variable must be
    ///    `radius`, and the subdiagram must contain it (`contains(g, false, true)`). The concentric point of the
    ///    circle (`concentric_point(true)`) must not be null: it is the centre.
    /// 2. For each v record from the start with a d node (slot 80, `a_d_node`) that is an angle (slot 105) and whose
    ///    variable is `angle`: the originals (slot 62) of its two nodes must be lines that are coincident to the
    ///    centre (`all_coincident_to`). Then each fixed neighbour from the start that is a point and that is
    ///    coincident to the circle becomes the first end point if it is coincident to the first line, and the second
    ///    end point if it is coincident to the second line. When the two end points are set, the result is the
    ///    configuration.
    ///
    /// The two end points stay from one v record and one member to the next: the original writes them only at the
    /// start and at the end of a search with no result.
    #[must_use]
    pub fn find_case_5_configuration(
        &self,
        s: &Subdiagram,
        angle: Id<GNode>,
        radius: Id<GNode>,
    ) -> Option<Case5Configuration> {
        let mut point_1 = None;
        let mut point_2 = None;
        for record in &s.g {
            let circle = record.node;
            if !matches!(
                self.geometry(circle).kind,
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            ) {
                continue;
            }
            let radii = self.store_all_active_radii(circle);
            let &[hr] = radii.as_slice() else {
                continue;
            };
            let r = self.radius_bonds[hr].r_node;
            if self.r_nodes[r].variable != Some(radius) || !contains_member(s, radius) {
                continue;
            }
            let Some(centre) = self.concentric_point(circle, true) else {
                continue;
            };
            for v in &s.v {
                let VNode::D(d) = v.node else {
                    continue;
                };
                if !d_node_angle(self.d_nodes[d].kind, false) || self.dimension_variables.get(&d) != Some(&angle) {
                    continue;
                }
                let [line_1, line_2] = self.d_nodes[d].bonds.map(|h| self.split_original(self.bonds[h].g_node));
                let lines = self.geometry(line_1).kind == GeometryKind::LINE
                    && self.geometry(line_2).kind == GeometryKind::LINE;
                if !lines || !self.all_coincident_to(line_1, centre) || !self.all_coincident_to(line_2, centre) {
                    continue;
                }
                for f in &s.fixed {
                    let point = f.node;
                    if self.geometry(point).kind != GeometryKind::POINT || !self.all_coincident_to(circle, point) {
                        continue;
                    }
                    if self.all_coincident_to(self.split_original(line_1), point) {
                        point_1 = Some(point);
                    }
                    if self.all_coincident_to(self.split_original(line_2), point) {
                        point_2 = Some(point);
                    }
                    if let (Some(point_1), Some(point_2)) = (point_1, point_2) {
                        return Some(Case5Configuration {
                            circle,
                            centre,
                            line_1,
                            line_2,
                            point_1,
                            point_2,
                            angle: d,
                            radius: r,
                        });
                    }
                }
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// An arc of the radius 1.5 and the angle 2.0 (less than π) gives its radius from the chord and the length to the
    /// linear accuracy. The first solver converges.
    #[test]
    fn the_radius_of_a_short_arc_comes_from_its_chord() {
        let (s, ..) = free_angle_lines();
        let (radius, angle) = (1.5_f64, 2.0_f64);
        let chord = 2.0 * radius * d3u::maths::sin(angle / 2.0);
        let found = s
            .approximation_for_radius_for_case_5(chord, radius * angle)
            .expect("a chord that is shorter than the arc gives a radius");
        assert!((found - radius).abs() < 1.0e-6, "{found}");
    }

    /// A chord that is longer than the arc gives no radius, and a NaN ratio continues to the estimate.
    #[test]
    fn a_chord_longer_than_the_arc_gives_no_radius() {
        let (s, ..) = free_angle_lines();
        assert_eq!(s.approximation_for_radius_for_case_5(3.0, 2.0), None);
        assert_eq!(s.approximation_for_radius_for_case_5(-3.0, 2.0), None);
        assert!(s.approximation_for_radius_for_case_5(f64::NAN, 2.0).is_some());
    }

    /// The first solver has no residual for a radius less than half the chord, and the residual of the second solver
    /// is the arc length minus the arc of the long side.
    #[test]
    fn the_two_solvers_give_the_short_and_the_long_arc() {
        let mut si = ArcLengthRadiusSolver {
            length: 4.0,
            chord: 2.0,
            tolerance: 1.0e-10,
            low: 1.0e-8,
            other: false,
        };
        let (mut r, mut d) = (0.0, 0.0);
        assert!(!si.data(&mut r, &mut d, 0.9));
        assert!(si.data(&mut r, &mut d, 1.0e6));
        assert!((r - 2.0).abs() < 1.0e-6);
        si.other = true;
        assert!(si.data(&mut r, &mut d, 2.0));
        let long = (std::f64::consts::PI - d3u::maths::asin(0.5)) * 4.0;
        assert!((r - (4.0 - long)).abs() < 1.0e-12);
        assert_eq!(si.max_step(), Some(2.0));
        assert!(si.solved(1.0e-11) && !si.solved(1.0e-9) && si.solved_low(1.0e-9));
    }

    /// Two free lines have no circle member, thus no configuration, and the small subdiagram is not the case 5.
    #[test]
    fn a_subdiagram_with_no_arc_length_equation_is_not_the_case_5() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        assert!(s.find_case_5_configuration(&sub, l2, l2).is_none());
        assert!(!s.pre_solve_case_5(&sub));
    }
}
