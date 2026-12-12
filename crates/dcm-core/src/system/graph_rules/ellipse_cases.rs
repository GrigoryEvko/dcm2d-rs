//! The ellipse cases of `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80, decompiled lines 1234 to
//! 1869).
//!
//! With an ellipse count (global data +16) more than 0, the rule walks the g nodes of `unknown_list` from the head.
//! Each ellipse (the type 3) with no flag and with no parametric extension (slots 108 and 109 of the geometry,
//! `parametric_lower_extension` and `parametric_upper_extension`, which are null in the port) gets these steps, in
//! this sequence. The result of the rule is the OR of the results, and the walk then gives the flag to the ellipse
//! and to its active identicals (`set_flag_on_identicals`):
//!
//! 1. `prune_ellipse_case_1` (0xa259d0), `_2` (0xa235c0), `_3` (0xa2ce90), and `_4` (0xa24960). The original calls
//!    each one, also after a `true` result.
//! 2. The inline tangent test of the decompiled lines 1266 to 1431 ([`System::ellipse_tangent_line_prunes`]).
//! 3. `prune_ellipse_case_6` (0xa23b30).
//! 4. The inline tests of the lines 1442 to 1531 and 1533 to 1686 ([`System::ellipse_concentric_tangent_prunes`] and
//!    [`System::ellipse_circle_coincident_prunes`]).
//! 5. `prune_ellipse_case_9` (0xa21720).
//! 6. The inline tangent test of the lines 1691 to 1797 ([`System::ellipse_parallel_tangent_prunes`]).
//! 7. `DCM2_process_circle_ellipse_concentrics(system, true)` (0xa0fb40), then `prune_ellipse_rigid_distances(e,
//!    true)` and `(e, false)` (0xa2aa60).
//!
//! The stacks of `store_all_active` are read from the top (the last push first). A stack stays as it is after a
//! prune in the walk, as in the original. Each `prune(14)` is slot 58 of the d node ([`System::ellipse_case_prune`]).
//!
//! Measured with `gdb` in the generated CAD models of the seeds 19, 27, 123, 150, 158, 225, 237, 327, and 339 (the
//! stop of the guard of task B.3 before this port): each case and each step gives `false`. The only calls of
//! `DCM2_d_node::satisfied` in the rule are the calls `satisfied(1, 0, false)` of the COINCIDENT items of the point
//! class in `prune_ellipse_rigid_distances(e, true)` (the return address 0xa2abee), 59 calls, each with the result
//! `true`.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::construct::ellipse::dm_get_parameter;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::jiggle::cvttsd2si;
use crate::system::nodes::{Bond, DNode, GNode, RNode};
use crate::system::type_classes::{FcState, GComp, InternalFreedom, TypeClass};
use crate::system::{Partition, System};
use d3u::geom::Vec2;

/// The d node type of a star d node of a symmetry star (`SYMMETRY`)
const SYMMETRY: ConstraintKind = ConstraintKind(40);
/// The d node type of a star d node of a rigid star
const RIGID_STAR_D: i32 = 42;
/// The d node type of a parameter value
const PARAMETER_VALUE: ConstraintKind = ConstraintKind(46);
/// The dimension type of the major radius of an ellipse
const MAJOR_RADIUS: i32 = 10;
/// The dimension type of the minor radius of an ellipse
const MINOR_RADIUS: i32 = 11;
/// `dbl_B89C38`: π/4
const QUARTER_PI: f64 = std::f64::consts::FRAC_PI_4;
/// `dbl_B879B0`: π/2
const HALF_PI: f64 = std::f64::consts::FRAC_PI_2;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// The quadrant of a parameter t of an ellipse in `prune_ellipse_case_1` (0xa259d0): `cvttsd2si(roundsd((t + π/4) /
/// (π/2), 9)) % 4`. The mode 9 of `roundsd` rounds down, and the remainder has the sign of the dividend. O(1).
fn quadrant(t: f64) -> i32 {
    cvttsd2si(((t + QUARTER_PI) / HALF_PI).floor()) % 4
}

impl<F: Application> System<F> {
    /// The walk of the ellipses of `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80, `LABEL_165`) on
    /// `unknown_list` of `p`. `incoming` is the result of the rule before the walk. The result is the result of the
    /// rule. O(n · b⁵) for n nodes and b bonds of a node.
    ///
    /// Refer to the module doc for the steps.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub(crate) fn prune_ellipse_cases(&mut self, p: Id<Partition>, incoming: bool) -> bool {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut flagged = HashSet::new();
        let mut result = incoming;
        for e in nodes {
            if self.geometry(e).kind != GeometryKind::ELLIPSE || flagged.contains(&e) {
                continue;
            }
            result = self.prune_one_ellipse(p, e, result);
            self.flag_active_identicals(e, &mut flagged);
        }
        result
    }

    /// The steps of the module doc for the ellipse `e`. `result` is the result of the rule before the steps. O(b⁵)
    /// for b bonds of a node.
    fn prune_one_ellipse(&mut self, p: Id<Partition>, e: Id<GNode>, result: bool) -> bool {
        let case_1 = self.prune_ellipse_case_1(e);
        let case_2 = self.prune_ellipse_case_2(e);
        let case_3 = self.prune_ellipse_case_3(e);
        let case_4 = self.prune_ellipse_case_4(e);
        let mut result = result | case_1 | case_2 | case_3 | case_4;
        result |= self.ellipse_tangent_line_prunes(e);
        result |= self.prune_ellipse_case_6(e);
        result |= self.ellipse_concentric_tangent_prunes(e);
        result |= self.ellipse_circle_coincident_prunes(e);
        result |= self.prune_ellipse_case_9(e);
        result |= self.ellipse_parallel_tangent_prunes(e);
        let concentrics = self.process_circle_ellipse_concentrics(p, true);
        let minor = self.prune_ellipse_rigid_distances(e, true);
        let major = self.prune_ellipse_rigid_distances(e, false);
        result | concentrics | minor | major
    }

    /// The d node of the bond `h` (h +56). O(1).
    fn bond_d(&self, h: Id<Bond>) -> Id<DNode> {
        self.bonds[h].d_node
    }

    /// The geometry type of `g`. O(1).
    fn kind_of(&self, g: Id<GNode>) -> GeometryKind {
        self.geometry(g).kind
    }

    /// `true` if `a` and `b` have the same identity class (+144) and that class is more than 0. O(1).
    pub(crate) fn same_identity(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].identity_class;
        class > 0 && class == self.g_nodes[b].identity_class
    }

    /// `DCM2_g_node::parallel(b)` or `DCM2_g_node::perpendicular(b)` of `a` (0x48d0b0 and 0x48d0d0). O(1).
    fn parallel_or_perpendicular(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        self.g_parallel(a, b) || self.perpendicular(a, b)
    }

    /// `DCM2_g_node::coincident_to(g, null, stack)` (0x5f2150) with a given stack: `true` if a bond of `stack`, from
    /// its top, goes to a node with an identity class more than 0 that is the class of `g`. O(b).
    fn coincident_in_stack(&self, stack: &[Id<Bond>], g: Id<GNode>) -> bool {
        stack.iter().any(|&h| self.same_identity(self.other_node(h), g))
    }

    /// `DCM2_g_node::implied_coincident_to(g, &d)` (0x5f28e0) of the point `a`: the result and the d node of the
    /// first part. O(b).
    ///
    /// 1. The first active COINCIDENT of `a` from the top ([`Self::coincident_d_node`]) gives `true` and its d node.
    /// 2. Else the stacks A and G of the active PARAMETER_VALUE (46) bonds of `a` and of `g`. If one of the two stacks
    ///    is empty, the result is `false`. The second part gives no d node.
    /// 3. Each bond h of A, in the sequence of the stack, whose d node is an internal equal parameter value
    ///    (`an_internal_equal_parameter_value`, 0x40caa0): each bond k of G whose other node has the identity class
    ///    of the other node of h, and whose d node is also an internal equal parameter value with the same size class
    ///    (+544 of slot 77, `equal_size`), gives `true`.
    /// 4. Each bond h of A with the other node C: the p node P of C and the d node of h (`parameter_node`, 0x854dc0)
    ///    that is fixed (+248 is 0). Each bond k of G whose other node D has the identity class of C, with a fixed p
    ///    node Q of D and the d node of k: slot 85 of the geometry of C (`parameter_values_equal`) with the values of
    ///    P and Q (`DCM2_p_node::parameter_value`, 0x853440) gives `true` if it is `true`.
    /// 5. Else `false`.
    ///
    /// O(b²) in the PARAMETER_VALUE bonds of the two nodes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::p_node_parameter_value`] and [`Self::parameter_values_equal`].
    pub(crate) fn implied_coincident_to(&self, a: Id<GNode>, g: Id<GNode>) -> (bool, Option<Id<DNode>>) {
        if let Some(d) = self.coincident_d_node(a, g) {
            return (true, Some(d));
        }
        let mut own = Vec::new();
        self.store_active_bonds_of_kind(a, PARAMETER_VALUE, None, &mut own);
        if own.is_empty() {
            return (false, None);
        }
        let mut other = Vec::new();
        self.store_active_bonds_of_kind(g, PARAMETER_VALUE, None, &mut other);
        if other.is_empty() {
            return (false, None);
        }
        let size_class = |d: Id<DNode>| self.internal_equal_parameter_class(d);
        for &h in &own {
            let Some(class) = size_class(self.bond_d(h)) else {
                continue;
            };
            let curve = self.other_node(h);
            let matched = other
                .iter()
                .any(|&k| self.same_identity(self.other_node(k), curve) && size_class(self.bond_d(k)) == Some(class));
            if matched {
                return (true, None);
            }
        }
        let fixed_p = |g: Id<GNode>, h: Id<Bond>| {
            self.g_parameter_node(g, self.bond_d(h))
                .filter(|&p| self.p_nodes.nodes[p].fixed == crate::system::nodes::FixedState::FIXED)
        };
        for &h in &own {
            let curve = self.other_node(h);
            let Some(p) = fixed_p(curve, h) else { continue };
            for &k in &other {
                let partner = self.other_node(k);
                if !self.same_identity(partner, curve) {
                    continue;
                }
                let Some(q) = fixed_p(partner, k) else { continue };
                let (v1, v2) = (self.p_node_parameter_value(p), self.p_node_parameter_value(q));
                if self.parameter_values_equal(curve, v1, v2) {
                    return (true, None);
                }
            }
        }
        (false, None)
    }

    /// The size class (+544 of slot 77, `equal_size`) of `d` if `d` is an internal equal parameter value
    /// (`an_internal_equal_parameter_value`, 0x40caa0: the helper object +288 is not null and the type is 46), else
    /// `None`. O(1).
    fn internal_equal_parameter_class(&self, d: Id<DNode>) -> Option<i32> {
        match self.d_nodes[d].equal {
            Some(crate::system::equal_distance::EqualLink::Parameter { size, .. })
                if self.d_nodes[d].kind == PARAMETER_VALUE =>
            {
                Some(self.equal_size(size).class)
            }
            _ => None,
        }
    }

    /// Slot 58 (`DCM2_d_node::prune(14)`, 0x4145f0) of `d` in the ellipse cases: [`Self::prune_without_t_nodes`]
    /// with the status 14. O(1).
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (+288): its prune comes with task B.4.
    fn ellipse_case_prune(&mut self, d: Id<DNode>) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) in the ellipse cases of \
             DCM2_prune_overconstrained_circle_and_ellipse_cases (0xa41d80) comes with task B.4"
        );
        self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }

    /// `DCM2_prune_repeated_constraint(d, second, null, false, false)` (0x8e70d0) and
    /// `DCM2_prune_repeated_equal_distance(d, null, false)` (0x8e63f0) after a prune. O(L·b²).
    fn ellipse_case_repeated(&mut self, d: Id<DNode>, second: Option<Id<DNode>>) {
        let _ = self.prune_repeated_constraint_with(d, second, false, false);
        self.prune_repeated_equal_distance_with_hits(d, &[]);
    }

    /// `prune_ellipse_case_1(e)` (0xa259d0, static). O(b³) for b bonds of a node.
    ///
    /// S is `store_all_active(6, 7)` (COINCIDENT and TANGENT) of `e`. For each COINCIDENT h of S to a node P, and each
    /// active COINCIDENT of P to a circle C that is concentric with `e`: each TANGENT k of S to a node of the identity
    /// class of C, and each active COINCIDENT of P to a line L that is parallel or perpendicular to `e`. Then t1 and
    /// t2 are `DCM2_dim_end::dm_get_parameter` of h (the curve of h, with P) and of k (with C), and q1 and q2 their
    /// quadrants ([`quadrant`]). If `e` and L are parallel and q1 and q2 are even, or else if q1 and q2 are odd, the
    /// COINCIDENT of P and C gets `prune(14)`, `DCM2_prune_repeated_constraint(d, null, null, false, false)`, and
    /// `DCM2_prune_repeated_equal_distance(d, null, false)`, and the walk goes to the next COINCIDENT of P.
    ///
    /// # Panics
    ///
    /// For the panics of `dm_get_parameter` and of the prunes.
    fn prune_ellipse_case_1(&mut self, e: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        let kinds = [
            ConstraintKind::COINCIDENT,
            ConstraintKind::TANGENT,
            ConstraintKind::TANGENT,
        ];
        self.store_all_active_of_kinds(e, kinds, None, &mut stack);
        stack.reverse();
        let mut result = false;
        for &h in &stack {
            if self.d_nodes[self.bond_d(h)].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let point = self.other_node(h);
            let point_bonds = self.active_stack(point, ConstraintKind::COINCIDENT);
            'circle: for &hc in &point_bonds {
                let circle = self.other_node(hc);
                if !is_circle(self.kind_of(circle)) || !self.concentric(circle, e) {
                    continue;
                }
                for &k in &stack {
                    let partner = self.other_node(k);
                    if self.d_nodes[self.bond_d(k)].kind != ConstraintKind::TANGENT
                        || !self.same_identity(partner, circle)
                    {
                        continue;
                    }
                    for &hl in &point_bonds {
                        let line = self.other_node(hl);
                        if self.kind_of(line) != GeometryKind::LINE || !self.parallel_or_perpendicular(line, e) {
                            continue;
                        }
                        let t1 = self.ellipse_end_parameter(h, point);
                        let t2 = self.ellipse_end_parameter(k, circle);
                        let (q2, q1) = (quadrant(t2), quadrant(t1));
                        let act = if self.g_parallel(e, line) {
                            (q1 | q2) & 1 == 0
                        } else {
                            q2 & 1 != 0 && q1 & 1 != 0
                        };
                        if act {
                            let d = self.bond_d(hc);
                            self.ellipse_case_prune(d);
                            self.ellipse_case_repeated(d, None);
                            result = true;
                            continue 'circle;
                        }
                    }
                }
            }
        }
        result
    }

    /// `DCM2_dim_end::dm_get_parameter(&t, curve, other, null)` (0x392ea0) of the end of the bond `h` (the first end
    /// if `h` is the bond +120 of its d node, `DCM2_h_node::dim_end`), with the geometry of the g node of `h` as the
    /// curve. The result is t: the original does not read the success. O(k) in the iterations of the projection.
    fn ellipse_end_parameter(&self, h: Id<Bond>, other: Id<GNode>) -> f64 {
        let d = self.bond_d(h);
        let first = self.d_nodes[d].bonds[0] == h;
        let globals = self.bond_globals();
        let curve = self.bond_geometry(self.bonds[h].g_node);
        let partner = self.bond_geometry(other);
        dm_get_parameter(&self.d_nodes[d].data, first, &curve, &partner, &globals).1
    }

    /// `prune_ellipse_case_2(e)` (0xa235c0, static). O(b⁵) for b bonds of a node.
    ///
    /// C is the concentric point of `e` (`concentric_point(false)`), and A the active COINCIDENT bonds of `e`. For each
    /// bond of A to a node X, each active COINCIDENT of X to a line L, and each COINCIDENT of L to a node of the
    /// identity class of C (the walk runs again for each such bond): each COINCIDENT of L to a node Y that is not in
    /// the class of X, and each bond of A to a node of the class of Y, each active COINCIDENT of Y to an ellipse E2
    /// that is not in the class of `e` and is concentric with `e`. If an active COINCIDENT of X goes to the class of
    /// E2, the COINCIDENT of Y and E2 gets `prune(14)`, `DCM2_prune_repeated_constraint(d, that COINCIDENT of X, null,
    /// false, false)`, and `DCM2_prune_repeated_equal_distance(d, null, false)`.
    fn prune_ellipse_case_2(&mut self, e: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(e, false) else {
            return false;
        };
        let own = self.active_stack(e, ConstraintKind::COINCIDENT);
        let mut result = false;
        for &hx in &own {
            let x = self.other_node(hx);
            let x_bonds = self.active_stack(x, ConstraintKind::COINCIDENT);
            for &hl in &x_bonds {
                let line = self.other_node(hl);
                if self.kind_of(line) != GeometryKind::LINE {
                    continue;
                }
                let line_bonds = self.active_stack(line, ConstraintKind::COINCIDENT);
                for &hc in &line_bonds {
                    if !self.same_identity(self.other_node(hc), centre) {
                        continue;
                    }
                    for &hy in &line_bonds {
                        let y = self.other_node(hy);
                        if self.same_identity(y, x) {
                            continue;
                        }
                        for &ha in &own {
                            if !self.same_identity(self.other_node(ha), y) {
                                continue;
                            }
                            result |= self.ellipse_case_2_prunes(e, y, &x_bonds);
                        }
                    }
                }
            }
        }
        result
    }

    /// The inner walk of [`Self::prune_ellipse_case_2`] on the active COINCIDENT bonds of `y`, with `x_bonds` the
    /// active COINCIDENT bonds of X. O(b²).
    fn ellipse_case_2_prunes(&mut self, e: Id<GNode>, y: Id<GNode>, x_bonds: &[Id<Bond>]) -> bool {
        let mut result = false;
        for h in self.active_stack(y, ConstraintKind::COINCIDENT) {
            let other = self.other_node(h);
            if self.kind_of(other) != GeometryKind::ELLIPSE || self.same_identity(other, e) {
                continue;
            }
            if !self.concentric(other, e) {
                continue;
            }
            let Some(&hx) = x_bonds.iter().find(|&&k| self.same_identity(self.other_node(k), other)) else {
                continue;
            };
            let d = self.bond_d(h);
            let second = self.bond_d(hx);
            self.ellipse_case_prune(d);
            self.ellipse_case_repeated(d, Some(second));
            result = true;
        }
        result
    }

    /// `prune_ellipse_case_3(e)` (0xa2ce90, static). O(b³) for b bonds of a node.
    ///
    /// C is the concentric point of `e`. For each active TANGENT of `e` to a line L, each active COINCIDENT of `e` to
    /// a point P that is implied coincident to L ([`Self::implied_coincident_to`], with its d node I), and each active
    /// COINCIDENT k of C to a line M that is parallel or perpendicular to `e` and perpendicular to L: if an active
    /// COINCIDENT D of M goes to the class of P, D gets `prune(14)` and `DCM2_prune_repeated_constraint(D, stack,
    /// true)` (0x8e72d0) with the stack of I (if not null), the d node of k, and the d node of the COINCIDENT of `e`
    /// and P.
    fn prune_ellipse_case_3(&mut self, e: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(e, false) else {
            return false;
        };
        let mut result = false;
        for ht in self.active_stack(e, ConstraintKind::TANGENT) {
            let line = self.other_node(ht);
            if self.kind_of(line) != GeometryKind::LINE {
                continue;
            }
            for hp in self.active_stack(e, ConstraintKind::COINCIDENT) {
                let point = self.other_node(hp);
                if self.kind_of(point) != GeometryKind::POINT {
                    continue;
                }
                let (implied, implied_d) = self.implied_coincident_to(point, line);
                if !implied {
                    continue;
                }
                for hm in self.active_stack(centre, ConstraintKind::COINCIDENT) {
                    let m = self.other_node(hm);
                    if self.kind_of(m) != GeometryKind::LINE
                        || !self.parallel_or_perpendicular(m, e)
                        || !self.perpendicular(m, line)
                    {
                        continue;
                    }
                    let Some(d) = self.coincident_d_node(m, point) else {
                        continue;
                    };
                    self.ellipse_case_prune(d);
                    let mut used = vec![self.bond_d(hm), self.bond_d(hp)];
                    used.extend(implied_d);
                    self.prune_repeated_constraint_of_stack(d, &used, true);
                    result = true;
                }
            }
        }
        result
    }

    /// `prune_ellipse_case_4(e)` (0xa24960, static). O(b⁴) for b bonds of a node.
    ///
    /// C is the concentric point of `e`, A the active COINCIDENT bonds and T the active TANGENT bonds of `e`. With
    /// one bond or less in A or in T, the result is `false`. For each bond of T (not passive) to a line L1, and each
    /// bond a of A (not passive) to a point P1 with an active COINCIDENT D1 to the class of L1: each bond of T (not
    /// passive) to a line L2 parallel to L1 and not in its class, and each bond of A to a point P2 that is not in the
    /// class of P1, with an active COINCIDENT D2 to the class of L2. If the line N through P1 and P2
    /// (`line_through_points`) exists and C is coincident to N, D2 gets `prune(14)` and
    /// `DCM2_prune_repeated_constraint(D2, D1, null, false, false)`. Then the active SYMMETRY bonds of P1, from the
    /// top: the first one whose star partner is in the class of P2, and whose axis (slot 287) is perpendicular to N
    /// and coincident to C, gives `prune(14)` to the COINCIDENT of P2 and `e`. The walks stop when a becomes passive.
    ///
    /// # Panics
    ///
    /// For a P2 with no COINCIDENT to `e` at the last prune (the original reads a d node that it did not write).
    fn prune_ellipse_case_4(&mut self, e: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(e, false) else {
            return false;
        };
        let own = self.active_stack(e, ConstraintKind::COINCIDENT);
        if own.len() <= 1 {
            return false;
        }
        let tangents = self.active_stack(e, ConstraintKind::TANGENT);
        if tangents.len() <= 1 {
            return false;
        }
        let mut result = false;
        for &h1 in &tangents {
            if self.bonds[h1].passive {
                continue;
            }
            let l1 = self.other_node(h1);
            if self.kind_of(l1) != GeometryKind::LINE {
                continue;
            }
            for &a in &own {
                if self.bonds[a].passive {
                    continue;
                }
                let p1 = self.other_node(a);
                if self.kind_of(p1) != GeometryKind::POINT {
                    continue;
                }
                let Some(d1) = self.coincident_d_node(p1, l1) else {
                    continue;
                };
                result |= self.ellipse_case_4_pairs(e, centre, (a, p1, l1, d1), &own, &tangents);
            }
        }
        result
    }

    /// The inner walks of [`Self::prune_ellipse_case_4`] for the bond `a` of A to P1, the line L1, and D1. O(b³).
    fn ellipse_case_4_pairs(
        &mut self,
        e: Id<GNode>,
        centre: Id<GNode>,
        (a, p1, l1, d1): (Id<Bond>, Id<GNode>, Id<GNode>, Id<DNode>),
        own: &[Id<Bond>],
        tangents: &[Id<Bond>],
    ) -> bool {
        let mut result = false;
        for &h2 in tangents {
            if self.bonds[a].passive {
                break;
            }
            if self.bonds[h2].passive {
                continue;
            }
            let l2 = self.other_node(h2);
            if self.kind_of(l2) != GeometryKind::LINE || !self.g_parallel(l2, l1) || self.same_identity(l2, l1) {
                continue;
            }
            for &b in own {
                if self.bonds[a].passive {
                    break;
                }
                let p2 = self.other_node(b);
                if self.kind_of(p2) != GeometryKind::POINT || self.same_identity(p2, p1) {
                    continue;
                }
                let Some(d2) = self.coincident_d_node(p2, l2) else {
                    continue;
                };
                let Some(n) = self.line_through_points(p1, p2) else {
                    continue;
                };
                if !self.coincident_to(centre, n) {
                    continue;
                }
                self.ellipse_case_prune(d2);
                let _ = self.prune_repeated_constraint_with(d2, Some(d1), false, false);
                for hs in self.active_stack(p1, SYMMETRY) {
                    if !self.same_identity(self.star_partner(hs), p2) {
                        continue;
                    }
                    let axis = self.star_axis(self.bond_d(hs));
                    if self.perpendicular(axis, n) && self.coincident_to(axis, centre) {
                        let d = self.coincident_d_node(p2, e).expect(
                            "prune_ellipse_case_4 (0xa24960) reads the COINCIDENT of the point and the ellipse that \
                             coincident_to writes",
                        );
                        self.ellipse_case_prune(d);
                        break;
                    }
                }
                result = true;
            }
        }
        result
    }

    /// The inline test of the decompiled lines 1266 to 1431 of 0xa41d80 for the ellipse `e`. O(b³).
    ///
    /// C is the concentric point of `e` (with no C, the result is `false`). For each active TANGENT of `e` to a line L
    /// with a fixed direction u (`DCM2_g_node::fixed_direction`, [`Self::fixed_direction`]), each active COINCIDENT of
    /// `e` to a node P that is coincident to L, and each active COINCIDENT of C to a line M with an active COINCIDENT
    /// D to the class of P, where M is parallel or perpendicular to `e`: the first such M gives the reference r (u if
    /// M is perpendicular to `e`, else (u.y, −u.x)). Each later M gives `prune(14)` to D if M is perpendicular to `e`
    /// and A > |u × r| (`comisd` with `jbe`, thus a NaN gives no prune), or if M is parallel to `e` and A > |u · r|. A
    /// is the angular resolution.
    fn ellipse_tangent_line_prunes(&mut self, e: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(e, false) else {
            return false;
        };
        let centre_bonds = self.active_stack(centre, ConstraintKind::COINCIDENT);
        let tangents = self.active_stack(e, ConstraintKind::TANGENT);
        let own = self.active_stack(e, ConstraintKind::COINCIDENT);
        let angular = self.globals.resolutions.angular;
        let mut reference: Option<Vec2> = None;
        let mut result = false;
        for &ht in &tangents {
            let line = self.other_node(ht);
            if self.kind_of(line) != GeometryKind::LINE {
                continue;
            }
            let Some(u) = self.fixed_direction(line) else {
                continue;
            };
            for &hp in &own {
                let point = self.other_node(hp);
                if !self.coincident_to(point, line) || centre_bonds.is_empty() {
                    continue;
                }
                for &hm in &centre_bonds {
                    let m = self.other_node(hm);
                    if self.kind_of(m) != GeometryKind::LINE {
                        continue;
                    }
                    let Some(d) = self.coincident_d_node(m, point) else {
                        continue;
                    };
                    let parallel = self.g_parallel(m, e);
                    let perpendicular = self.perpendicular(m, e);
                    if !parallel && !perpendicular {
                        continue;
                    }
                    if let Some(r) = reference {
                        let prune = (perpendicular && !jbe(angular, u.cross(r).abs()))
                            || (parallel && !jbe(angular, u.dot(r).abs()));
                        if prune {
                            self.ellipse_case_prune(d);
                            result = true;
                        }
                    } else {
                        reference = Some(if perpendicular { u } else { Vec2::new(u.y, -u.x) });
                    }
                }
            }
        }
        result
    }

    /// `prune_ellipse_case_6(e)` (0xa23b30, static). O(b⁴) for b bonds of a node.
    ///
    /// C is the concentric point of `e`, and T the active TANGENT bonds of `e`. For each bond of T to an ellipse E2
    /// that is not in the class of `e` and is concentric with `e`, each bond of T to a line L perpendicular to `e`,
    /// and each active SYMMETRY bond s of L with an active centre component (slot 304), whose axis X (slot 287) is
    /// parallel to L and coincident to C, and whose star partner is tangent to E2: each active COINCIDENT of `e` to a
    /// point Q coincident to L. If an active SYMMETRY bond of Q has an axis in the class of X and a star partner
    /// coincident to E2, the TANGENT of `e` and E2 gets `prune(14)`, and the walk goes to the next bond of T.
    fn prune_ellipse_case_6(&mut self, e: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(e, false) else {
            return false;
        };
        let tangents = self.active_stack(e, ConstraintKind::TANGENT);
        let mut result = false;
        for &h in &tangents {
            let other = self.other_node(h);
            if self.kind_of(other) != GeometryKind::ELLIPSE || self.same_identity(other, e) {
                continue;
            }
            if !self.concentric(other, e) {
                continue;
            }
            if self.ellipse_case_6_symmetry(e, centre, other, &tangents) {
                self.ellipse_case_prune(self.bond_d(h));
                result = true;
            }
        }
        result
    }

    /// The test of [`Self::prune_ellipse_case_6`] for the ellipse E2 (`other`): `true` if the walk finds the
    /// symmetry. O(b³).
    fn ellipse_case_6_symmetry(
        &self,
        e: Id<GNode>,
        centre: Id<GNode>,
        other: Id<GNode>,
        tangents: &[Id<Bond>],
    ) -> bool {
        for &hl in tangents {
            let line = self.other_node(hl);
            if self.kind_of(line) != GeometryKind::LINE || !self.perpendicular(line, e) {
                continue;
            }
            for hs in self.active_stack(line, SYMMETRY) {
                let star_d = self.bond_d(hs);
                if !self.active_centre_component(star_d) {
                    continue;
                }
                let axis = self.star_axis(star_d);
                if !self.g_parallel(axis, line) || !self.coincident_to(axis, centre) {
                    continue;
                }
                if !self.tangent_to(self.star_partner(hs), other) {
                    continue;
                }
                for hq in self.active_stack(e, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(hq);
                    if self.kind_of(q) != GeometryKind::POINT || !self.coincident_to(q, line) {
                        continue;
                    }
                    let found = self.active_stack(q, SYMMETRY).into_iter().any(|k| {
                        let x = self.star_axis(self.bond_d(k));
                        self.same_identity(axis, x) && self.coincident_to(self.star_partner(k), other)
                    });
                    if found {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// The inline test of the decompiled lines 1442 to 1531 of 0xa41d80 for the ellipse `e`. O(b²).
    ///
    /// C is the concentric point of `e` (with no C, the result is `false`). For each active TANGENT h of `e` to an
    /// ellipse E2 that is not in the class of `e`, is concentric with C, and is parallel or perpendicular to `e`: the
    /// first active COINCIDENT of `e` to a point P that is coincident to E2, where the line through P and C
    /// (`line_through_points`) exists and is parallel or perpendicular to `e`, gives `prune(14)` and
    /// `DCM2_prune_repeated_constraint(d, null, null, false, false)` to the d node of h.
    fn ellipse_concentric_tangent_prunes(&mut self, e: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(e, false) else {
            return false;
        };
        let mut result = false;
        for h in self.active_stack(e, ConstraintKind::TANGENT) {
            let other = self.other_node(h);
            if self.kind_of(other) != GeometryKind::ELLIPSE || self.same_identity(e, other) {
                continue;
            }
            if !self.concentric(other, centre) || !self.parallel_or_perpendicular(e, other) {
                continue;
            }
            let found = self.active_stack(e, ConstraintKind::COINCIDENT).into_iter().any(|hp| {
                let point = self.other_node(hp);
                self.kind_of(point) == GeometryKind::POINT
                    && self.coincident_to(point, other)
                    && self
                        .line_through_points(point, centre)
                        .is_some_and(|line| self.parallel_or_perpendicular(line, e))
            });
            if found {
                let d = self.bond_d(h);
                self.ellipse_case_prune(d);
                let _ = self.prune_repeated_constraint_with(d, None, false, false);
                result = true;
            }
        }
        result
    }

    /// The inline test of the decompiled lines 1533 to 1686 of 0xa41d80 for the ellipse `e`. O(b³).
    ///
    /// C is the concentric point of `e` (with no C, the result is `false`), and S the active COINCIDENT bonds of `e`.
    /// For each bond of S to a point X with more than one active COINCIDENT, each active COINCIDENT of X to a circle
    /// K concentric with C that has more than one active COINCIDENT, and each active COINCIDENT of K to a point Z
    /// that is not in the class of X: if a bond of S goes to the class of Z, the line N through C and X exists, and
    /// an active COINCIDENT D of N goes to the class of Z, D gets `prune(14)`.
    fn ellipse_circle_coincident_prunes(&mut self, e: Id<GNode>) -> bool {
        let Some(centre) = self.concentric_point(e, false) else {
            return false;
        };
        let own = self.active_stack(e, ConstraintKind::COINCIDENT);
        let mut result = false;
        for &hx in &own {
            let x = self.other_node(hx);
            if self.kind_of(x) != GeometryKind::POINT {
                continue;
            }
            let x_bonds = self.active_stack(x, ConstraintKind::COINCIDENT);
            if x_bonds.len() <= 1 {
                continue;
            }
            for hk in x_bonds {
                let circle = self.other_node(hk);
                if !is_circle(self.kind_of(circle)) || !self.concentric(circle, centre) {
                    continue;
                }
                let circle_bonds = self.active_stack(circle, ConstraintKind::COINCIDENT);
                if circle_bonds.len() <= 1 {
                    continue;
                }
                for hz in circle_bonds {
                    let z = self.other_node(hz);
                    if self.kind_of(z) != GeometryKind::POINT || self.same_identity(z, x) {
                        continue;
                    }
                    if !self.coincident_in_stack(&own, z) {
                        continue;
                    }
                    let Some(line) = self.line_through_points(centre, x) else {
                        continue;
                    };
                    let Some(d) = self.coincident_d_node(line, z) else {
                        continue;
                    };
                    self.ellipse_case_prune(d);
                    result = true;
                }
            }
        }
        result
    }

    /// `prune_ellipse_case_9(e)` (0xa21720, static). O(b⁶) for b bonds of a node.
    ///
    /// T is the active TANGENT bonds of `e`. With two bonds or less, the result is `false`. For each bond of T to a
    /// line L1, each active COINCIDENT c of L1 to a point P coincident to `e`, and each active COINCIDENT of P to a
    /// line L2 not in the class of L1: each bond of T to a line L3 parallel to L2 and in no class of L2, each bond of T
    /// to a line L4 parallel to L3 and in no class of L2 or L3, each active COINCIDENT of L4 to a point Q, and each
    /// active SYMMETRY bond of Q whose star partner R is a point coincident to `e` and to L3, with an axis X (slot
    /// 287) perpendicular to L1. Then each active COINCIDENT of R to a line M not in the class of L3 and parallel to
    /// L1: if M is coincident to Q, c gets `prune(14)`. Else each active COINCIDENT of M to a point W in no class of R
    /// or Q that is coincident to L2 and to X gives `prune(14)` to c.
    fn prune_ellipse_case_9(&mut self, e: Id<GNode>) -> bool {
        let tangents = self.active_stack(e, ConstraintKind::TANGENT);
        if tangents.len() <= 2 {
            return false;
        }
        let mut result = false;
        for &h1 in &tangents {
            let l1 = self.other_node(h1);
            if self.kind_of(l1) != GeometryKind::LINE {
                continue;
            }
            for c in self.active_stack(l1, ConstraintKind::COINCIDENT) {
                let point = self.other_node(c);
                if self.kind_of(point) != GeometryKind::POINT || !self.coincident_to(point, e) {
                    continue;
                }
                for h2 in self.active_stack(point, ConstraintKind::COINCIDENT) {
                    let l2 = self.other_node(h2);
                    if self.kind_of(l2) != GeometryKind::LINE || self.same_identity(l2, l1) {
                        continue;
                    }
                    result |= self.ellipse_case_9_lines(e, l1, l2, c, &tangents);
                }
            }
        }
        result
    }

    /// The walk of [`Self::prune_ellipse_case_9`] on L3 and L4 for L1, L2, and the COINCIDENT c. O(b⁴).
    fn ellipse_case_9_lines(
        &mut self,
        e: Id<GNode>,
        l1: Id<GNode>,
        l2: Id<GNode>,
        c: Id<Bond>,
        tangents: &[Id<Bond>],
    ) -> bool {
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut result = false;
        for &h3 in tangents {
            let l3 = self.other_node(h3);
            let c3 = class(self, l3);
            if !((c3 <= 0 || class(self, l2) != c3) && self.kind_of(l3) == GeometryKind::LINE) {
                continue;
            }
            if !self.g_parallel(l3, l2) {
                continue;
            }
            for &h4 in tangents {
                let l4 = self.other_node(h4);
                let c4 = class(self, l4);
                if !((c4 <= 0 || (c4 != class(self, l3) && c4 != class(self, l2)))
                    && self.kind_of(l4) == GeometryKind::LINE)
                {
                    continue;
                }
                if !self.g_parallel(l4, l3) {
                    continue;
                }
                for hq in self.active_stack(l4, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(hq);
                    if self.kind_of(q) != GeometryKind::POINT {
                        continue;
                    }
                    for hs in self.active_stack(q, SYMMETRY) {
                        let r = self.star_partner(hs);
                        if self.kind_of(r) != GeometryKind::POINT
                            || !self.coincident_to(r, e)
                            || !self.coincident_to(r, l3)
                        {
                            continue;
                        }
                        let axis = self.star_axis(self.bond_d(hs));
                        if !self.perpendicular(axis, l1) {
                            continue;
                        }
                        result |= self.ellipse_case_9_prunes([l1, l2, l3, q, r, axis], c);
                    }
                }
            }
        }
        result
    }

    /// The prunes of [`Self::prune_ellipse_case_9`] for the lines L1, L2, and L3, the points Q and R, and the axis X.
    /// O(b²).
    fn ellipse_case_9_prunes(&mut self, [l1, l2, l3, q, r, axis]: [Id<GNode>; 6], c: Id<Bond>) -> bool {
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut result = false;
        for hm in self.active_stack(r, ConstraintKind::COINCIDENT) {
            let m = self.other_node(hm);
            let cm = class(self, m);
            if !((cm <= 0 || cm != class(self, l3)) && self.kind_of(m) == GeometryKind::LINE && self.g_parallel(m, l1))
            {
                continue;
            }
            if self.coincident_to(m, q) {
                self.ellipse_case_prune(self.bond_d(c));
                result = true;
                continue;
            }
            for hw in self.active_stack(m, ConstraintKind::COINCIDENT) {
                let w = self.other_node(hw);
                let cw = class(self, w);
                if !((cw <= 0 || (cw != class(self, r) && cw != class(self, q)))
                    && self.kind_of(w) == GeometryKind::POINT)
                {
                    continue;
                }
                if self.coincident_to(w, l2) && self.coincident_to(w, axis) {
                    self.ellipse_case_prune(self.bond_d(c));
                    result = true;
                }
            }
        }
        result
    }

    /// The inline test of the decompiled lines 1691 to 1797 of 0xa41d80 for the ellipse `e`. O(b³).
    ///
    /// T is the active TANGENT bonds of `e`. For each bond of T to a line L1, each active TANGENT of L1 to a circle or
    /// an ellipse Q that is not in the class of `e` and is concentric with `e`, and each bond of T to a line L2 that
    /// is not in the class of L1 and is parallel to L1: the first active TANGENT of L2 to the class of Q
    /// (`tangent_to`) gets `prune(14)`.
    fn ellipse_parallel_tangent_prunes(&mut self, e: Id<GNode>) -> bool {
        let tangents = self.active_stack(e, ConstraintKind::TANGENT);
        let mut result = false;
        for &h1 in &tangents {
            let l1 = self.other_node(h1);
            if self.kind_of(l1) != GeometryKind::LINE {
                continue;
            }
            for hq in self.active_stack(l1, ConstraintKind::TANGENT) {
                let q = self.other_node(hq);
                if !matches!(self.kind_of(q).0, 2 | 3 | 12) || self.same_identity(q, e) || !self.concentric(q, e) {
                    continue;
                }
                for &h2 in &tangents {
                    let l2 = self.other_node(h2);
                    if self.kind_of(l2) != GeometryKind::LINE || self.same_identity(l2, l1) {
                        continue;
                    }
                    if !self.g_parallel(l2, l1) {
                        continue;
                    }
                    let Some(h) = self.tangent_bond_to(l2, q) else {
                        continue;
                    };
                    self.ellipse_case_prune(self.bond_d(h));
                    result = true;
                }
            }
        }
        result
    }

    /// `DCM2_process_circle_ellipse_concentrics(system, a2)` (0xa0fb40) of the partition `p`. O(k·m²) for k ellipse
    /// classes with m items each.
    ///
    /// With no `use_type_classes`, the result is `false`. Else for each class of the ellipse table (the index 4) of
    /// the active tt, from the head, with no contradiction and a member, and with P its centre class
    /// (`DCM2_type_class::type_class(512)`): each item i of the class whose d node is a TANGENT (7) that is not
    /// passive (slot 106) with the root 2 of the chirality 1 (`DCM2_dimension_data::root(1)`), whose partner class K is
    /// a circle class (514) with no contradiction. With `a2`, the centre class of K must be P. Without `a2`, it must
    /// not be P, and slot 36 (`can_be_merged`) of the centre class of K with P must give `true`. Then each item after
    /// i with the same tests and the partner class K calls `same_ellipse_tangent` (0x9fcad0) of the two bonds.
    ///
    /// # Panics
    ///
    /// For the call of `same_ellipse_tangent`: its bond data (`DCM2_collect_bond_data` and
    /// `DCM2_st_same_tangent_on_one`), the prunes of the path with `a2`, and the make of a CONCENTRIC and a PARALLEL
    /// (with a constraint loop) of the path without `a2` come with task B.3. And for the panics of the readers of the
    /// type classes and of `can_be_merged`.
    pub(crate) fn process_circle_ellipse_concentrics(&mut self, p: Id<Partition>, a2: bool) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tt = self.active_tt(p);
        if !self.ellipse_tables_complete(p, tt) {
            return false;
        }
        // `can_be_merged` moves geometry copies (`&mut self`), thus the walk keeps the class list, not a borrow.
        let classes = self.type_classes.classes_of(p, tt, 4);
        for class in classes {
            let c = self.type_classes.class(class);
            if c.includes_contradiction() || c.members.is_empty() {
                continue;
            }
            let items = c.items.clone();
            let centre = self.sub_class_of(class, GComp::POSITION);
            for (i, &item) in items.iter().enumerate() {
                let Some(circle) = self.concentric_tangent_item(item) else {
                    continue;
                };
                let circle_centre = self.sub_class_of(circle, GComp::POSITION);
                if a2 {
                    if centre != circle_centre {
                        continue;
                    }
                } else {
                    if centre == circle_centre {
                        continue;
                    }
                    let (Some(a), Some(b)) = (circle_centre, centre) else {
                        panic!(
                            "DCM2_process_circle_ellipse_concentrics (0xa0fb40) calls slot 36 of a null centre class"
                        );
                    };
                    let merged = self
                        .can_be_merged(a, b)
                        .unwrap_or_else(|e| panic!("DCM2_process_circle_ellipse_concentrics (0xa0fb40) stops at {e}"));
                    if !merged {
                        continue;
                    }
                }
                let second = items[i + 1..]
                    .iter()
                    .any(|&next| self.concentric_tangent_item(next) == Some(circle));
                assert!(
                    !second,
                    "same_ellipse_tangent (0x9fcad0) of two tangents of an ellipse and a circle in \
                     DCM2_process_circle_ellipse_concentrics (0xa0fb40) comes with task B.3"
                );
            }
        }
        false
    }

    /// The tests of an item of an ellipse class in [`Self::process_circle_ellipse_concentrics`]: the partner class if
    /// the d node of the item is a TANGENT that is not passive with the root 2 of the chirality 1, and the partner
    /// class is a circle class (514) with no contradiction. O(1).
    fn concentric_tangent_item(&self, item: Id<crate::system::type_classes::TcItem>) -> Option<Id<TypeClass>> {
        let tc = &self.type_classes;
        let it = tc.item(item)?;
        let d = self.bond_d(it.bond);
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        if node.kind != ConstraintKind::TANGENT || (self.bonds[h1].passive && self.bonds[h2].passive) {
            return None;
        }
        if node.data.root(1) != 2 {
            return None;
        }
        let partner = self.partner_class(item);
        let class = tc.class(partner);
        (class.kind() == GComp::CIRCLE && !class.includes_contradiction()).then_some(partner)
    }

    /// The class of the partner item of `item` (item +80 → +8 → +24). O(1).
    ///
    /// # Panics
    ///
    /// For an item with no partner: the original reads a null pointer.
    pub(crate) fn partner_class(&self, item: Id<crate::system::type_classes::TcItem>) -> Id<TypeClass> {
        let tc = &self.type_classes;
        let partner = tc
            .item(item)
            .and_then(|it| it.partner)
            .expect("a bond item of a type class has a partner item (+80)");
        tc.item(partner)
            .expect("the partner item of a bond item is not erased")
            .class
    }

    /// `DCM2_type_class::type_class(comp)` (0xb33f30) of `c`: with `comp` a sub component of the kind of `c`, the
    /// class of the type node of the first member of `c` for `comp` in the active tt of its global data (+216), else
    /// `None`. Thus a local class of a set (the tt 2) gives the class of its first member in the active tt. O(1).
    pub(crate) fn sub_class_of(&self, c: Id<TypeClass>, comp: GComp) -> Option<Id<TypeClass>> {
        let class = self.type_classes.class(c);
        if !class.kind().has_sub_component(comp) {
            return None;
        }
        let &first = class.members.first()?;
        let tt = self.active_tt(class.partition);
        self.type_classes.type_class_unchecked(first, comp, tt)
    }

    /// `true` if the types tables of `p` and `tt` are complete: the make of the classes met no case that the port
    /// does not have. O(1).
    ///
    /// With a deferred case of the make (`make::DEFERRED_MARKS`, refer to the doc of `TypeClasses`), the tables are
    /// not complete, and the port cannot read the classes. Such a partition has no part child with no cache. Thus the
    /// `satisfied` calls of [`Self::prune_ellipse_rigid_distances`] make no callback, and the port gives `false` for
    /// the two readers of the classes, as before their port. Open item (task B.5, part t): the original reads the
    /// classes there, and it can act.
    fn ellipse_tables_complete(&self, p: Id<Partition>, tt: u8) -> bool {
        self.type_classes
            .tables
            .get(&(p, tt))
            .is_none_or(|t| t.unported.is_none())
    }

    /// `DCM2_internal_freedom::non_rigid_r_node()` (0x65fee0) of `f`: for each member from the head, the first r node
    /// of its radius bonds (+176, from the head) of the dimension type of the member that is not rigid (+232 bit 0)
    /// and has no variable (+128, none in the port). O(m·r).
    fn non_rigid_r_node(&self, f: &InternalFreedom) -> Option<Id<RNode>> {
        f.members.iter().find_map(|member| {
            let list = self.g_nodes[member.g].radius_bonds?;
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .map(|hr| self.radius_bonds[hr].r_node)
                .find(|&r| self.r_nodes[r].kind.0 == member.dim && !self.r_nodes[r].rigid)
        })
    }

    /// `prune_ellipse_rigid_distances(e, minor)` (0xa2aa60, static). O(m) for m items of the classes, plus the reads
    /// of `satisfied`.
    ///
    /// 1. With no `use_type_classes`, `false`. E is the ellipse class of `e` (slot 334 with 519), and V its direction
    ///    class (`direction_class`). A contradiction of E or V gives `false`. With `minor`, the axis class A is V and
    ///    the dimension type is 11. Else A is the perpendicular class of V (slot 30, null gives `false`), with no
    ///    contradiction, and the type is 10.
    /// 2. F is the internal freedom of `e` for that type. The state 0 of F with a non-rigid r node
    ///    ([`Self::non_rigid_r_node`]) gives `false`, and a state other than 0 and 3 gives `false`.
    /// 3. The items of the point class of `e` from the head: the first item that is not passive, of a COINCIDENT d
    ///    node, whose partner class L1 is a line class (1025) with no contradiction, where `satisfied(1, 0, false)`
    ///    of the d node gives `true` (refer to [`Self::d_node_satisfied`]) and the direction class of L1 is A.
    /// 4. The items of E from the head: the TANGENT items with the same tests (with the direction test before
    ///    `satisfied`) and a partner class that is not L1 give L2, then a different L3. With no L1 and no L2, `false`.
    /// 5. `collect_ellipse_distances` on L1 (with L2, L3, and the factor 1), L2 (with L3, the factor 0.5), and L3 (the
    ///    factor 0.5) ([`Self::collect_ellipse_distances`]). A `false` result gives `false`.
    /// 6. With more than one bond on the stack (or one, if F is fixed), each d node from the top gets `prune(14)`,
    ///    `DCM2_prune_repeated_constraint(d, null, null, false, false)`, and `DCM2_prune_repeated_equal_distance(d,
    ///    null, false)`, but the first one does not if F is not fixed. The result is `true` after a prune.
    ///
    /// # Panics
    ///
    /// For a null ellipse class, direction class, internal freedom, or point class (the original reads a null
    /// pointer). For the constraint
    /// loop of the act, for a rigid star d node (`DCM2_rigid_star_node::prune_centre_component`), and for the panics of
    /// the readers: task B.3.
    pub(crate) fn prune_ellipse_rigid_distances(&mut self, e: Id<GNode>, minor: bool) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let p = self.partition_of(e);
        let tt = self.active_tt(p);
        if !self.ellipse_tables_complete(p, tt) {
            return false;
        }
        let tc = &self.type_classes;
        let null = |what: &str| -> ! {
            panic!("prune_ellipse_rigid_distances (0xa2aa60) reads the null {what} of an ellipse");
        };
        let ellipse = tc
            .type_class_unchecked(e, GComp::ELLIPSE, tt)
            .unwrap_or_else(|| null("ellipse class"));
        if tc.class(ellipse).includes_contradiction() {
            return false;
        }
        let direction = tc
            .type_class_unchecked(e, GComp::DIRECTION, tt)
            .unwrap_or_else(|| null("direction class"));
        if tc.class(direction).includes_contradiction() {
            return false;
        }
        let (axis, dim) = if minor {
            (direction, MINOR_RADIUS)
        } else {
            let Some(perpendicular) = tc.class(direction).perpendicular else {
                return false;
            };
            if tc.class(perpendicular).includes_contradiction() {
                return false;
            }
            (perpendicular, MAJOR_RADIUS)
        };
        let f = self
            .internal_freedom_of(e, dim, tt)
            .unwrap_or_else(|| null("internal freedom"));
        let freedom = &self.type_classes.freedoms[f];
        let fixed = match freedom.value.state {
            FcState::Free => {
                if self.non_rigid_r_node(freedom).is_some() {
                    return false;
                }
                false
            }
            FcState::Fixed => true,
            _ => return false,
        };
        let point_class = tc
            .type_class_unchecked(e, GComp::POSITION, tt)
            .unwrap_or_else(|| null("point class"));
        let line_1 = self.rigid_distance_point_line(point_class, axis);
        let (line_2, line_3) = self.rigid_distance_tangent_lines(ellipse, axis, line_1);
        if line_1.is_none() && line_2.is_none() {
            return false;
        }
        let mut stack = Vec::new();
        // `DCM2_internal_freedom::fixed(&v)` (0x65fba0): the state 3 gives `DCM2_constrained_value::value(0)` (0x304230,
        // the value +72 with no range, refer to `ConstrainedValue`). `stack_all_rigid_r` only gives the r node of the
        // constraint loop, which the port does not have (the stop below).
        let mut value = if fixed { freedom.value.values[0] } else { 0.0 };
        let calls = [
            (line_1, line_2, line_3, true),
            (line_2, line_3, None, false),
            (line_3, None, None, false),
        ];
        for (class, a2, a3, full) in calls {
            let Some(class) = class else { continue };
            if !self.collect_ellipse_distances(class, [a2, a3], ellipse, &mut stack, (fixed, &mut value), full) {
                return false;
            }
        }
        if stack.is_empty() || !(fixed || stack.len() > 1) {
            return false;
        }
        let top = self.bond_d(*stack.last().expect("the stack is not empty"));
        let p = self.partition_of_d(top);
        assert!(
            !self.collect_constraint_loops(p, 0),
            "the constraint loop of prune_ellipse_rigid_distances (0xa2aa60, update_cl) comes with task B.3"
        );
        let mut prune = fixed;
        let mut result = false;
        while let Some(h) = stack.pop() {
            let d = self.bond_d(h);
            if !prune {
                prune = true;
                continue;
            }
            assert!(
                self.d_nodes[d].kind.0 != RIGID_STAR_D,
                "DCM2_rigid_star_node::prune_centre_component in prune_ellipse_rigid_distances (0xa2aa60) comes with \
                 task B.3"
            );
            self.ellipse_case_prune(d);
            self.ellipse_case_repeated(d, None);
            result = true;
        }
        result
    }

    /// The walk of the step 3 of [`Self::prune_ellipse_rigid_distances`] on the items of the point class: the partner
    /// class of the first COINCIDENT item that passes the tests. The direction test is after `satisfied` (the
    /// decompiled lines 159 to 173). O(m) plus the reads of `satisfied`.
    fn rigid_distance_point_line(&self, point_class: Id<TypeClass>, axis: Id<TypeClass>) -> Option<Id<TypeClass>> {
        let tc = &self.type_classes;
        for &item in &tc.class(point_class).items {
            let Some(it) = tc.item(item) else { continue };
            let d = self.bond_d(it.bond);
            if it.passive || self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let partner = self.partner_class(item);
            let c = tc.class(partner);
            if c.includes_contradiction() || c.kind() != GComp::LINE {
                continue;
            }
            // `satisfied(1, 0, false)` (slot 107): the option 1 measures with no correction.
            if self.d_node_satisfied_option(d, 1) && self.sub_class_of(partner, GComp::DIRECTION) == Some(axis) {
                return Some(partner);
            }
        }
        None
    }

    /// The walk of the step 4 of [`Self::prune_ellipse_rigid_distances`] on the items of the ellipse class: L2 and
    /// L3. Each TANGENT item that is not passive, with a partner class that is a line class with no contradiction,
    /// that is not `line_1`, whose direction class is `axis`, and where `satisfied(1, 0, false)` gives `true` (the
    /// decompiled lines 203 to 216), is a candidate. O(m) plus the reads of `satisfied`.
    fn rigid_distance_tangent_lines(
        &self,
        ellipse: Id<TypeClass>,
        axis: Id<TypeClass>,
        line_1: Option<Id<TypeClass>>,
    ) -> (Option<Id<TypeClass>>, Option<Id<TypeClass>>) {
        let tc = &self.type_classes;
        let mut line_2 = None;
        for &item in &tc.class(ellipse).items {
            let Some(it) = tc.item(item) else { continue };
            let d = self.bond_d(it.bond);
            if it.passive || self.d_nodes[d].kind != ConstraintKind::TANGENT {
                continue;
            }
            let partner = self.partner_class(item);
            let c = tc.class(partner);
            if c.includes_contradiction() || c.kind() != GComp::LINE || Some(partner) == line_1 {
                continue;
            }
            // `satisfied(1, 0, false)` (slot 107): the option 1 measures with no correction.
            if self.sub_class_of(partner, GComp::DIRECTION) != Some(axis) || !self.d_node_satisfied_option(d, 1) {
                continue;
            }
            match line_2 {
                Some(l2) if l2 != partner => return (line_2, Some(partner)),
                Some(_) => {}
                None => line_2 = Some(partner),
            }
        }
        (line_2, None)
    }

    /// `collect_ellipse_distances(a1, a2, a3, a4, stack, &have, &value, full)` (0xa2a5e0, static) on the items of the
    /// line class `a1` from the head. `others` is a2 and a3, `ellipse` is a4, and `(have, value)` are the flag and
    /// the value of the caller. The caller sets the flag only for a fixed internal freedom, and this function does
    /// not change it. The result is `false` for a reject. O(m) plus the reads of `satisfied`.
    ///
    /// Each item that is not passive with a DISTANCE (0) d node with no variable and the class number 0: a d node that
    /// is not rigid (+232 bit 0) gives `false`. With `satisfied(1, 0, false)`, the value v (slot 95, the half of it
    /// without `full`) and the partner class K. If K is `ellipse`, a2, or a3, the bond goes onto the stack. Then with
    /// the flag, |value − v| more than L (`comisd` with `jbe`) gives `false`, and without the flag the value becomes
    /// v.
    ///
    /// # Panics
    ///
    /// For a rigid star d node (the type 42): its pattern value (`DCM2_pattern_node::rigid_value`) comes with task
    /// B.3.
    fn collect_ellipse_distances(
        &self,
        a1: Id<TypeClass>,
        others: [Option<Id<TypeClass>>; 2],
        ellipse: Id<TypeClass>,
        stack: &mut Vec<Id<Bond>>,
        (have, value): (bool, &mut f64),
        full: bool,
    ) -> bool {
        let tc = &self.type_classes;
        let linear = self.globals.resolutions.linear;
        for &item in &tc.class(a1).items {
            let Some(it) = tc.item(item) else { continue };
            if it.passive {
                continue;
            }
            let d = self.bond_d(it.bond);
            let node = &self.d_nodes[d];
            match node.kind.0 {
                0 => {}
                RIGID_STAR_D => panic!(
                    "the rigid star d node of collect_ellipse_distances (0xa2a5e0, DCM2_pattern_node::rigid_value) \
                     comes with task B.3"
                ),
                _ => continue,
            }
            if self.dimension_has_variable(d) || self.class_number(d) != 0 {
                continue;
            }
            if !node.rigid {
                return false;
            }
            // `satisfied(1, 0, false)` (slot 107 at 0xa2a5e0): the option 1 measures with no correction.
            if !self.d_node_satisfied_option(d, 1) {
                continue;
            }
            let partner = self.partner_class(item);
            let measured = self.solved_value(d);
            let v = if full { measured } else { 0.5 * measured };
            if partner != ellipse && !others.contains(&Some(partner)) {
                continue;
            }
            stack.push(it.bond);
            if have {
                if !jbe((*value - v).abs(), linear) {
                    return false;
                }
            } else {
                *value = v;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::quadrant;
    use crate::model::arena::Id;
    use crate::model::kinds::GeometryKind;
    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The ellipse 1 with the centre (0, 0), the parallel lines 2 (y = 1) and 3 (y = −1) tangent to it, and the
    /// circle 4 with the same centre, tangent to the two lines. Return the system, the ellipse, and the TANGENT d
    /// nodes of the circle and the lines 2 and 3.
    ///
    /// The port has no `add_d` of a TANGENT of an ellipse and a line (`DCM2_ellipse_turning_point`, task B.3). Thus
    /// the node 1 starts as a circle, and its geometry type becomes the ellipse after the `add_d` calls. The rules of
    /// the module read only the type and the classes.
    fn parallel_tangents() -> (System<TestApp>, Id<GNode>, [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, -1.0], [1.0, 0.0]));
        app.shapes.insert(4, Shape::Circle([0.0, 0.0], 1.0));
        for id in 20..24 {
            app.dimensions.insert(id, (DType::Tangent, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let [ellipse, line_2, line_3, circle] = g;
        let mut circle_tangents = Vec::new();
        for (id, a, b) in [
            (20, ellipse, line_2),
            (21, ellipse, line_3),
            (22, line_2, circle),
            (23, line_3, circle),
        ] {
            let d = s.add_d(AppPtr::from_addr(id), a, b).expect("a tangent");
            if id >= 22 {
                circle_tangents.push(d);
            }
        }
        s.geometry_mut(ellipse).kind = GeometryKind::ELLIPSE;
        for (x, identity, parallel, concentric) in [
            (ellipse, 1, 7, 6),
            (line_2, 2, 5, 0),
            (line_3, 3, 5, 0),
            (circle, 4, 0, 6),
        ] {
            s.g_nodes[x].identity_class = identity;
            s.g_nodes[x].classes[0] = parallel;
            s.g_nodes[x].classes[1] = concentric;
        }
        (s, ellipse, [circle_tangents[0], circle_tangents[1]])
    }

    #[test]
    fn a_circle_tangent_to_two_parallel_tangents_of_the_ellipse_loses_one_tangent() {
        let (mut s, ellipse, tangents) = parallel_tangents();
        assert!(s.ellipse_parallel_tangent_prunes(ellipse));
        let pruned = tangents.map(|d| s.d_status(d) == NodeStatus::Pruned as i32);
        assert_eq!(pruned.iter().filter(|&&p| p).count(), 1);
    }

    #[test]
    fn a_circle_that_is_not_concentric_keeps_its_tangents() {
        let (mut s, ellipse, tangents) = parallel_tangents();
        let circle = s.d_nodes[tangents[0]].bonds.map(|h| s.bonds[h].g_node)[1];
        s.g_nodes[circle].classes[1] = 8;
        assert!(!s.ellipse_parallel_tangent_prunes(ellipse));
        assert!(tangents.iter().all(|&d| s.d_status(d) != NodeStatus::Pruned as i32));
    }

    #[test]
    fn the_cases_with_no_concentric_point_give_false() {
        let (mut s, ellipse, tangents) = parallel_tangents();
        assert!(!s.prune_ellipse_case_2(ellipse));
        assert!(!s.prune_ellipse_case_3(ellipse));
        assert!(!s.prune_ellipse_case_4(ellipse));
        assert!(!s.prune_ellipse_case_6(ellipse));
        assert!(!s.ellipse_tangent_line_prunes(ellipse));
        assert!(!s.ellipse_concentric_tangent_prunes(ellipse));
        assert!(!s.ellipse_circle_coincident_prunes(ellipse));
        assert!(tangents.iter().all(|&d| s.d_status(d) != NodeStatus::Pruned as i32));
    }

    #[test]
    fn the_quadrant_rounds_down_and_keeps_the_sign_of_the_remainder() {
        assert_eq!(quadrant(0.0), 0);
        assert_eq!(quadrant(std::f64::consts::FRAC_PI_2), 1);
        assert_eq!(quadrant(std::f64::consts::PI), 2);
        assert_eq!(quadrant(-std::f64::consts::FRAC_PI_2), -1);
        assert_eq!(quadrant(5.0 * std::f64::consts::FRAC_PI_2), 1);
        assert_eq!(quadrant(f64::NAN), i32::MIN % 4);
    }
}
