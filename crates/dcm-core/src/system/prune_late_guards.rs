//! The guards of six rules of `prune_overconstrained` (0x644410) after the decompiled line 1283 that the port does
//! not have (tasks C.1gk, C.1gp, and C.1np). Each guard reads the tests of its rule up to the act that the measure of task
//! C.1gk saw, and stops there with a named panic. A guard can stop also where the original does not act, because it
//! does not do the last tests of the act (refer to each guard).
//!
//! The measure: `gdb` on the original with a breakpoint on each function that changes the graph, between the call and
//! the return of the rule, on the generated CAD and COMSOL profiles (size 30) and on the first 10,222 models of the
//! `wide` profile. Refer to the table of the module `prune_rules`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::effectively_fixed::geometries_coincident;
use super::nodes::{Bond, GNode};
use super::type_classes::FcState;
use super::type_classes::internal_freedom::RADIUS;
use super::zero_tangent_triangle::touch_point;
use super::{Partition, System};
use crate::branch::jbe;
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The internal type 41: the d node of a symmetry star that `DCM2_symmetric_d_node::make_star` makes.
const SYMMETRY_STAR: i32 = 41;
/// The d node type 40: a bond of a symmetry star.
const SYMMETRY: ConstraintKind = ConstraintKind(40);

/// The data of a `DCM2_sym_chain_pruner` (constructor 0xa95b30) that the port reads.
struct SymChainPruner {
    /// The fixed set F of the g node of the bond (+0)
    first: Id<GNode>,
    /// The fixed set S of the last `do_prune_1` with a fixed set (+8), or `None` (null)
    second: Option<Id<GNode>>,
    /// The bond (+16)
    h: Id<Bond>,
    /// The fixed direction u of the axis (+24)
    direction: Vec2,
    /// The nodes with the flag of the pruner (+40), in the sequence of the flags
    flagged: Vec<Id<GNode>>,
}

/// `DCM2_st_prune_imply_er_case_3(a1, a2)` (0xa88190): `true` if the centres of the two circles that move are at
/// the same side of the line through the two touch points. `a1` is the bond data of the COINCIDENT of the circle C to
/// the point P, and `a2` of the COINCIDENT of the circle E to the point Q. O(1).
///
/// 1. p1 and p2 are the touch points of `a1` and of `a2` ([`touch_point`]), in this sequence. c1 and c2 are the
///    centres of the geometries that move (slot 53 with `true`), `a1` first.
/// 2. v = p2 − p1. If the linear resolution L is not more than |v| (`comisd` with `jbe`, thus also for a NaN), u is
///    `D3U_normalise(v)`. Else u is `!D3U_normalise(c1 − c2)` = (y, −x), with the two centres read again.
/// 3. a = `D3U_normalise(c1 − p1)` and b = `D3U_normalise(c2 − p1)`. The result is `(u × a)·(u × b) > −A` (`comisd`
///    with `setnbe`, thus a NaN gives `false`). A is the angular resolution, and `×` is `D3U_vec2::operator*`.
///
/// # Panics
///
/// As [`touch_point`].
fn st_prune_imply_er_case_3(a1: &BondData, a2: &BondData) -> bool {
    let (linear, angular) = (a1.globals.linear, a1.globals.angular);
    let p1 = touch_point(a1);
    let p2 = touch_point(a2);
    let c1 = a1.moving().value(a1.view());
    let c2 = a2.moving().value(a2.view());
    let v = p2 - p1;
    let u = if jbe(linear, v.length()) {
        v.normalised()
    } else {
        let n = (c1 - c2).normalised();
        d3u::geom::Vec2::new(n.y, -n.x)
    };
    let a = (c1 - p1).normalised();
    let b = (c2 - p1).normalised();
    u.cross(a) * u.cross(b) > -angular
}

/// `DCM2_st_implied_parallel_case_1(a1, a2)` (0xa86f60): `true` if the two circles that move touch their tangent
/// line at the same side of the line through their centres. `a1` and `a2` are the bond data of the TANGENT bonds of
/// the two circles. O(1).
///
/// 1. c1 and c2 are the centres of the geometries that move (slot 53 with `true`), `a1` first. v = c1 − c2. If the
///    linear resolution L is more than |v| (`comisd` with `jbe`, thus also for a NaN), the result is `false`.
/// 2. u = `D3U_normalise(v)`. p1 and p2 are the touch points of `a1` and of `a2` ([`touch_point`]).
/// 3. The result is `L² <= ((p2 − c2) × u)·((p1 − c1) × u)` (`comisd` with `jbe`, thus a NaN gives `false`), with
///    `×` the `D3U_vec2::operator*` of two vectors.
///
/// # Panics
///
/// As [`touch_point`].
pub(crate) fn st_implied_parallel_case_1(a1: &BondData, a2: &BondData) -> bool {
    let linear = a1.globals.linear;
    let c1 = a1.moving().value(a1.view());
    let c2 = a2.moving().value(a2.view());
    let v = c1 - c2;
    if !jbe(linear, v.length()) {
        return false;
    }
    let u = v.normalised();
    let p1 = touch_point(a1);
    let p2 = touch_point(a2);
    jbe(linear * linear, (p2 - c2).cross(u) * (p1 - c1).cross(u))
}

impl<F: Application> System<F> {
    /// `true` for a circle type (2 or 12). O(1).
    fn circle_type(&self, g: Id<GNode>) -> bool {
        matches!(self.geometry(g).kind.0, 2 | 12)
    }

    /// `DCM2_constraints_implied_by_circle_tangents(unknown_list, null, global)` (0xa14450, decompiled line 1619 of
    /// `prune_overconstrained`, the caller reads no result). O(c·b²) for c circles with b TANGENT and DISTANCE bonds.
    ///
    /// With a null list, the rule reads each circle C (the types 2 and 12) of `unknown_list` with no flag (the flag
    /// goes to C and its identicals). C must have a concentric point Z (`concentric_point(false)`), and the r node of
    /// the first radius bond of C (the list +176, `DCM2_hr_node::radius_node`) must be a rigid (+232 bit 0) RADIUS.
    /// With r its value (slot 95), each active TANGENT of C (`store_all_active(7)`, from the top) to a line L gives:
    ///
    /// 1. If r is 0 and Z is coincident to L (`coincident_to`): slot 58 of the TANGENT with the status 14 (0xa14b4e).
    /// 2. Else the first active DISTANCE of Z (`store_all_active(0)`, from the top) to L whose d node is rigid with
    ///    the value r (the compare is exact): slot 58 of that DISTANCE with the status 14.
    ///
    /// After one prune the rule goes to the next circle. Not ported: the second part of the rule (decompiled lines 549
    /// to 1186, with the TANGENT count of the global data), which makes no change in the measure.
    ///
    /// Measured with `gdb` (a breakpoint on each make and prune of the rule, task C.1gs): only the CAD seed 13921
    /// (size 30) acts, 26 times at 0xa14b4e (the prune of the TANGENT).
    ///
    /// # Panics
    ///
    /// For the panics of the prunes.
    pub(crate) fn circle_tangents_null_list(&mut self, p: Id<Partition>) {
        let mut flagged = std::collections::HashSet::new();
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.circle_type(c) || flagged.contains(&c) {
                continue;
            }
            self.flag_active_identicals(c, &mut flagged);
            let Some(centre) = self.concentric_point(c, false) else {
                continue;
            };
            let Some(list) = self.g_nodes[c].radius_bonds else {
                continue;
            };
            let Some(&first) = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list).first() else {
                continue;
            };
            let r = self.radius_bonds[first].r_node;
            if !self.r_nodes[r].rigid || self.r_nodes[r].kind != ConstraintKind::RADIUS {
                continue;
            }
            let radius = self.r_nodes[r].data.value();
            for h in self.active_stack(c, ConstraintKind::TANGENT) {
                let line = self.other_node(h);
                if self.geometry(line).kind != GeometryKind::LINE {
                    continue;
                }
                let pruned = if radius == 0.0 && self.coincident_to(centre, line) {
                    Some(self.bonds[h].d_node)
                } else {
                    self.active_stack(centre, ConstraintKind::DISTANCE)
                        .into_iter()
                        .map(|k| (k, self.bonds[k].d_node))
                        .find(|&(k, d)| {
                            self.other_node(k) == line
                                && self.d_nodes[d].rigid
                                && self.d_nodes[d].data.value() == radius
                        })
                        .map(|(_, d)| d)
                };
                if let Some(d) = pruned {
                    let _ = self.prune_d_node(d, NodeStatus::Pruned);
                    break;
                }
            }
        }
    }

    /// The case 2 of [`Self::constraints_implied_by_equal_radii`] (decompiled lines 70 thru 160): each active TANGENT
    /// of the circle `c` (`store_all_active(7)`, from the top) to a circle D of a different identity class with the
    /// equal radius class of `c`, whose `tangent_alignment` (the data +84) is not 1 and whose circle root of the
    /// chirality 1 is not `DCM2_dm_circle_root_tangent_outside`, makes the IDENTICAL of `c` and D (`make_constraint(c,
    /// 8, D, system_dimension_list, null, null, NOT_SPECIFIED, false, true)` at 0x8dbe55). The walk continues after a
    /// make. Measured with `gdb` in `cad_13921_30`. O(b) plus the makes.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    fn equal_radii_case_2(&mut self, p: Id<Partition>, c: Id<GNode>) -> bool {
        let mut changed = false;
        for h in self.active_stack(c, ConstraintKind::TANGENT) {
            let d = self.other_node(h);
            if !self.circle_type(d) || self.same_identity(d, c) || !self.equal_radius_classes(d, c) {
                continue;
            }
            let t = self.bonds[h].d_node;
            if self.d_nodes[t].data.tan_alignment() == 1
                || crate::measure::roots::CircleRoot(self.d_nodes[t].circle_roots[1]).tangent_outside()
            {
                continue;
            }
            // The constraint loop "imply_er_case_2": `add(t)`, `add_path(c, D, 2)`, then `add_implied` of the new
            // IDENTICAL. The port keeps it with the loops of the identical circles.
            use crate::system::graph_rules::{CircleLoopStep, IdenticalCircleLoop};
            let looped = self.collect_constraint_loops(p, 0).then(|| {
                self.add_path_steps(vec![
                    CircleLoopStep::Add(t),
                    CircleLoopStep::Path(c, d, super::type_classes::GComp(2)),
                ])
            });
            let list = self.partitions[p].system_dimensions;
            let implied = self.make_identical(p, c, d, list);
            if let Some(steps) = looped {
                self.partitions[p]
                    .plan
                    .identical_circle_loops
                    .push(IdenticalCircleLoop { steps, implied });
            }
            changed = true;
        }
        changed
    }

    /// `DCM2_constraints_implied_by_equal_radii(unknown_list, system_dimension_list, +56, global)` (0x8db5f0, decompiled
    /// line 1295 of `prune_overconstrained`) with the act of the cases 2 and 3. The result is `true` if the rule made a
    /// d node. O(c·b³) for c circles with b COINCIDENT bonds.
    ///
    /// The rule acts only with an EQUAL_RADIUS count (global data +56) that is not 0. It walks `unknown_list` from the
    /// head. Each circle C (the types 2 and 12) with no flag of the `DCM2_auto_reset_flag` of the rule gets the flag on
    /// it and its identicals (`set_flag_on_identicals`, [`Self::flag_identicals_in_order`]), then the cases:
    ///
    /// - The case 2: [`Self::equal_radii_case_2`].
    /// - `prune_imply_er_case_3` (lines 345 thru 515): an active COINCIDENT of C to a point P, an active COINCIDENT of P
    ///   to a circle E of a different identity class with the equal radius class of C (not two fixed sets), and an
    ///   active COINCIDENT of E to a point Q of a different identity class from P that is coincident to C. If no line
    ///   goes through P and Q, or C and E are not symmetric about it, and if [`st_prune_imply_er_case_3`] of the bond
    ///   data of the two COINCIDENT bonds (C to P, E to Q) is `true`, the original makes the IDENTICAL of C and E
    ///   (`make_constraint` at 0x8dc237) into `system_dimension_list`. Measured: the CAD seeds 1054, 9280, 20783, and
    ///   39458. The walk takes the three COINCIDENT stacks from the top. The first Q that passes the two tests makes
    ///   the IDENTICAL, and the walk goes to the next E of P. With `collect_constraint_loops(2)` the original makes
    ///   the constraint loop "prune_imply_er_case_3", which the port does not have.
    ///
    /// The other cases of the rule (`prune_imply_er_case_1`, the concentric point case, and the tangent line case)
    /// change nothing in the measure.
    ///
    /// # Panics
    ///
    /// For the constraint loops of the cases 2 and 3. Also as [`st_prune_imply_er_case_3`] and
    /// [`Self::make_identical`].
    pub(crate) fn constraints_implied_by_equal_radii(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_radii == 0 {
            return false;
        }
        let mut flagged = Vec::new();
        let mut changed = false;
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.circle_type(c) || flagged.contains(&c) {
                continue;
            }
            self.flag_identicals_in_order(c, &mut flagged);
            changed |= self.equal_radii_case_2(p, c);
            for hp in self.active_stack(c, ConstraintKind::COINCIDENT) {
                let point = self.other_node(hp);
                if self.geometry(point).kind != GeometryKind::POINT {
                    continue;
                }
                changed |= self.equal_radii_case_3(p, c, hp);
            }
        }
        changed
    }

    /// The case 3 of [`Self::constraints_implied_by_equal_radii`] for the circle `c` and its COINCIDENT bond `hp` to a
    /// point: `true` if it made an IDENTICAL. O(b²).
    fn equal_radii_case_3(&mut self, p: Id<Partition>, c: Id<GNode>, hp: Id<Bond>) -> bool {
        let point = self.other_node(hp);
        let mut changed = false;
        for he in self.active_stack(point, ConstraintKind::COINCIDENT) {
            let e = self.other_node(he);
            if !self.circle_type(e) || self.same_identity(e, c) || !self.equal_radius_classes(e, c) {
                continue;
            }
            if self.fixed_set_node(c, None).is_some() && self.fixed_set_node(e, None).is_some() {
                continue;
            }
            for hq in self.active_stack(e, ConstraintKind::COINCIDENT) {
                let q = self.other_node(hq);
                if self.geometry(q).kind != GeometryKind::POINT
                    || self.same_identity(q, point)
                    || !self.coincident_to(q, c)
                {
                    continue;
                }
                let symmetric = self
                    .line_through_points(point, q)
                    .is_some_and(|line| self.g_symmetric(c, e, line));
                if symmetric {
                    continue;
                }
                let b1 = self.load_into_bond(hp, false).0;
                let b2 = self.load_into_bond(hq, false).0;
                if !st_prune_imply_er_case_3(&b1, &b2) {
                    continue;
                }
                assert!(
                    !self.collect_constraint_loops(p, 2),
                    "the constraint loop \"prune_imply_er_case_3\" of DCM2_constraints_implied_by_equal_radii \
                     (0x8db5f0) comes with task C.1gk"
                );
                let list = self.partitions[p].system_dimensions;
                self.make_identical(p, c, e, list);
                changed = true;
                break;
            }
        }
        changed
    }

    /// The guard of `DCM2_imply_zero_radii(system)` (0xa1ef80, decompiled line 1488 of `prune_overconstrained`) for
    /// types tables that are not complete: [`Self::imply_zero_radii`] cannot read the classes then. O(c·b) for c
    /// circles with b bonds, plus the walks of `concentric_point`.
    ///
    /// The rule acts only with `use_type_classes`. It walks the circle classes (the list +40 of the active types
    /// table). Each of its three acts makes the radius of a circle C zero:
    ///
    /// 1. The centre class of C (`DCM2_g_node::point_class`) is COINCIDENT to the class of C (slot 32):
    ///    `add_zero_radius_constraint` (0xa1eda0). Measured: the CAD seed 13921 (size 30), which stops before at the
    ///    zero radius test of `valid_radius`.
    /// 2. An active TANGENT item of the class of C to a class X (the kinds 514 and 1025) to which the centre class is
    ///    COINCIDENT: the same act, for X of the kind 514 only with the tests of slot 126 and with a radius that is
    ///    not more than the linear resolution.
    /// 3. A fixed radius (the state 3 of the constrained value of the internal freedom) less than the linear
    ///    resolution, and no concentric point: `DCM2_g_node::make_concentric_point`.
    ///
    /// The guard reads the graph and not the classes: the concentric point (`concentric_point(false)`) of C for the
    /// centre class, and the internal freedom of the radius of C.
    ///
    /// # Panics
    ///
    /// Where one of the three acts can occur, before the last tests of the act: task C.1gp.
    pub(crate) fn guard_imply_zero_radii(&self, p: Id<Partition>) {
        if !self.use_type_classes() {
            return;
        }
        let tt = self.active_tt(p);
        let linear = self.globals.resolutions.linear;
        for c in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.circle_type(c) {
                continue;
            }
            if let Some(centre) = self.concentric_point(c, false) {
                if self.zero_radius_refused(c, tt) {
                    continue;
                }
                let view = self.bond_globals().view;
                let small = jbe(self.bond_geometry(c).radius(&view), linear);
                let tangent_through_centre = self.active_stack(c, ConstraintKind::TANGENT).into_iter().any(|h| {
                    let x = self.other_node(h);
                    (!self.circle_type(x) || small) && self.coincident_to(centre, x)
                });
                assert!(
                    !self.coincident_to(centre, c) && !tangent_through_centre,
                    "the zero radius of a circle through its centre of DCM2_imply_zero_radii (0xa1ef80) comes with task \
                     C.1gp"
                );
            } else if let Some(f) = self.internal_freedom_of(c, RADIUS, tt) {
                let value = &self.type_classes.freedoms[f].value;
                assert!(
                    !(value.state == FcState::Fixed && linear > value.values[0]),
                    "the concentric point of a circle with a fixed zero radius of DCM2_imply_zero_radii (0xa1ef80) \
                     comes with task C.1gp"
                );
            }
        }
    }

    /// The first test of `add_zero_radius_constraint(c, ..)` (0xa1eda0): it makes nothing if the internal freedom of
    /// the index 0 of `c` (the radius) is contradicted (the state 5) or `directly_fixed` (0x65fa00). The guard reads
    /// `directly_fixed` as the state 3 (fixed) with a member that is not free (+140 is not 0) or that has an active
    /// rigid radius r node of its type: the original reads slot 94 (`unmovable`) and `my_set` of the member, and the
    /// variable (+128) of the r node. O(m·r) for m members with r radius bonds.
    fn zero_radius_refused(&self, c: Id<GNode>, tt: u8) -> bool {
        let Some(f) = self.internal_freedom_of(c, RADIUS, tt) else {
            return false;
        };
        let freedom = &self.type_classes.freedoms[f];
        match freedom.value.state {
            FcState::Contradicted => true,
            FcState::Fixed => freedom.members.iter().any(|m| {
                self.g_nodes[m.g].fixed.0 != 0
                    || self.store_all_active_radii(m.g).into_iter().any(|hr| {
                        let r = &self.r_nodes[self.radius_bonds[hr].r_node];
                        r.rigid && r.kind.0 == m.dim
                    })
            }),
            _ => false,
        }
    }

    /// `true` if the lines `a` and `b` have one direction class (`DCM2_g_node::direction_class`), or, without the
    /// classes, one parallel class (+148). O(1).
    fn same_direction(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        match (self.direction_class(a), self.direction_class(b)) {
            (Ok(Some(x)), Ok(Some(y))) => x == y,
            _ => self.g_parallel(a, b),
        }
    }

    /// The guard of `DCM2_imply_half_hotdogs(system)` (0xa0e6c0, decompiled line 1498 of `prune_overconstrained`).
    /// O(c²·b²) for c circles with b TANGENT bonds, plus the walks of `concentric_point` and `line_through_points`.
    ///
    /// The rule acts only with `use_type_classes`. For a circle C (a class of the list +40 of the active types table
    /// with a radius freedom that is not contradicted and not fixed at a zero value) with an active TANGENT item to a
    /// line L, the class flags give the lines M through the centre of C (COINCIDENT items of the centre class) and the
    /// points on these lines. Then:
    ///
    /// 1. For a circle E with an active TANGENT to L, whose centre is on a line M, and with the same radius freedom
    ///    as C: if M is not parallel to L (the direction class), the original makes a PARALLEL of L and M
    ///    (`make_constraint` with 4). Measured: the CAD seed 31895 and the COMSOL seed 14899.
    /// 2. The same with a different radius freedom of E: if M is parallel to L, the original makes an EQUAL_RADIUS of
    ///    C and E (`make_constraint` with 12).
    /// 3. A circle F with the radius freedom of C and no TANGENT to L, whose centre is on a line M parallel to L: the
    ///    original makes a TANGENT of F and L with a help point (`make_constraint` with 7), and COINCIDENT constraints
    ///    of the lines tangent to C.
    ///
    /// The guard does the test of the side of the two circles of the acts 1 and 2 ([`st_implied_parallel_case_1`]).
    /// It does not do the tests of the radii against the linear resolution, `allowed_implication`, and
    /// `causes_tc_contradiction`. It reads the concentric points of the circles for the centre classes, the line
    /// through two centres (`line_through_points(true)`) for the line classes, the direction classes, and the radius
    /// freedoms (`equal_internal_freedom`). Without the direction classes, it reads the parallel classes (+148): the
    /// guard of the first version, with the parallel classes and without the test of the side, stopped the agreeing
    /// CAD seed 20841.
    ///
    /// # Panics
    ///
    /// Where one of the three acts can occur, before the last tests of the act: task C.1gp.
    pub(crate) fn guard_imply_half_hotdogs(&mut self, p: Id<Partition>) {
        if !self.use_type_classes() {
            return;
        }
        let tt = self.active_tt(p);
        let circles: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| self.circle_type(g))
            .collect();
        for &c in &circles {
            let Some(cc) = self.concentric_point(c, false) else {
                continue;
            };
            for h in self.active_stack(c, ConstraintKind::TANGENT) {
                let line = self.other_node(h);
                if self.geometry(line).kind != GeometryKind::LINE {
                    continue;
                }
                for &e in &circles {
                    if e == c || self.same_identity(e, c) {
                        continue;
                    }
                    let Some(ce) = self.concentric_point(e, false).filter(|&x| !self.same_identity(x, cc)) else {
                        continue;
                    };
                    let Some(m) = self.line_through_points(cc, ce) else {
                        continue;
                    };
                    let parallel = self.same_direction(m, line);
                    let equal = self.equal_internal_freedom(c, RADIUS, e, tt);
                    let tangent = self
                        .active_stack(e, ConstraintKind::TANGENT)
                        .into_iter()
                        .find(|&x| self.same_node_or_identity(self.other_node(x), line));
                    let acts = match tangent {
                        Some(he) => {
                            let (allowed, contradiction) = if equal {
                                (self.allowed_implication(m, line), self.parallel_contradiction(m, line))
                            } else {
                                (
                                    self.allowed_implication(c, e),
                                    self.equal_radius_contradiction(c, e, tt),
                                )
                            };
                            equal != parallel && allowed && !contradiction && {
                                let b1 = self.load_into_bond(h, false).0;
                                let b2 = self.load_into_bond(he, false).0;
                                st_implied_parallel_case_1(&b1, &b2)
                            }
                        }
                        None => equal && parallel && self.allowed_implication(e, line),
                    };
                    assert!(
                        !acts,
                        "the PARALLEL, EQUAL_RADIUS, or TANGENT of two circles with a common tangent line of \
                         DCM2_imply_half_hotdogs (0xa0e6c0) comes with task C.1gp"
                    );
                }
            }
        }
    }

    /// `DCM2_g_node::causes_tc_contradiction(b, PARALLEL)` (0x5e6ac0) of the line `a`: with the two direction classes,
    /// `!can_be_merged` (slot 36) of the class of `a` and the class of `b`. Without a class, `false`. O(m) in the
    /// items of the classes.
    ///
    /// # Panics
    ///
    /// For an error of slot 36 (a case that the port does not have): task C.1gp.
    pub(crate) fn parallel_contradiction(&mut self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (Ok(Some(x)), Ok(Some(y))) = (self.direction_class(a), self.direction_class(b)) else {
            return false;
        };
        let merged = self.can_be_merged(x, y).unwrap_or_else(|e| {
            panic!(
                "causes_tc_contradiction (0x5e6ac0) in the guard of DCM2_imply_half_hotdogs stops at {e}: task C.1gp"
            )
        });
        !merged
    }

    /// `DCM2_g_node::causes_tc_contradiction(b, EQUAL_RADIUS)` (0x5e6ac0) of the circle `a`: with the two internal
    /// freedoms of the component 2 (the radius, the index 0), `!DCM2_internal_freedom::can_be_merged` (0x65ebc0).
    /// Without one of them, `false`. O(1).
    pub(crate) fn equal_radius_contradiction(&self, a: Id<GNode>, b: Id<GNode>, tt: u8) -> bool {
        match (
            self.internal_freedom_of(a, RADIUS, tt),
            self.internal_freedom_of(b, RADIUS, tt),
        ) {
            (Some(x), Some(y)) => {
                let freedoms = &self.type_classes.freedoms;
                !super::patterns::internal_freedoms_can_be_merged(&freedoms[x], &freedoms[y])
            }
            _ => false,
        }
    }

    /// `true` if `a` and `b` are one node or have the same identity class (+144, more than 0). O(1).
    fn same_node_or_identity(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        a == b || self.same_identity(a, b)
    }

    /// The guard of `DCM2_prune_sym_fixed_occ(system_dimension_list)` (0xa96b70, decompiled line 2054 of
    /// `prune_overconstrained`). O(s·b³) for s symmetry star d nodes.
    ///
    /// For each d node S of the type 41 of the list that does not `ignore`, with a point as its first star geometry
    /// (slot 282), the rule calls `prune_occ_to_fixed_1` to `_6` on the first star d node of the star. Only
    /// `prune_occ_to_fixed_3` (0xa8e2d0) changes the graph in the measure (the CAD seed 7725):
    ///
    /// 1. The axis X (`symmetry_axis`, slot 287) must be a line. With A the g node of the first bond of the star d
    ///    node and B its star partner (slot 277), exactly one of A and B must have a fixed set F
    ///    (`DCM2_g_node::fixed_set`). Let G be the other one.
    /// 2. For each active COINCIDENT of G to a line L, each active COINCIDENT of L to a point Q of a different identity
    ///    class from G, and each active SYMMETRY (40) bond of Q whose axis has the identity class of X: the star
    ///    partner of the bond must have a fixed set.
    /// 3. Then the original tests `angle_to_fixed` of X and L and the geometry, and gives `prune(14)` (slot 58) to the
    ///    COINCIDENT of L and Q.
    ///
    /// # Panics
    ///
    /// At the step 3, before its tests: task C.1gk.
    pub(crate) fn guard_prune_sym_fixed_occ(&mut self, p: Id<Partition>) {
        for s in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            if self.d_nodes[s].kind.0 != SYMMETRY_STAR || self.d_ignore(s) {
                continue;
            }
            let Some(star) = self.symmetry_star_of_d(s) else {
                continue;
            };
            if self.geometry(self.gact_node(star)).kind != GeometryKind::POINT {
                continue;
            }
            let [first, second, _] = self.star_d_nodes(star);
            self.guard_prune_occ_to_fixed_3(first);
            if !self.prune_occ_to_fixed_4(self.d_nodes[first].bonds[0]) {
                self.prune_occ_to_fixed_4(self.d_nodes[second].bonds[0]);
            }
        }
    }

    /// The guard of the third loop of `DCM2_prune_rigid_dimensions(unknown_list, dimension_list, a3, globals, data)`
    /// (0x4fad80, decompiled lines 470 thru 636, called at the line 2058 of `prune_overconstrained` without the byte
    /// +19). O(n·b) in the nodes and the bonds of the unknown list.
    ///
    /// The rule returns at once if the manager globals byte +235 (`preprocess_rigid_dimensions`) is clear, or if a3
    /// (the global data +128, the count of the rigid d nodes of `pre_process`) is 0. The port does not keep that
    /// count, thus the guard reads the rigid bonds themselves. The third loop walks the unknown list. A node with the
    /// byte +235, with a rigid d node (+232 bit 0) on one of its first (active count) bonds, or with a rigid r node on
    /// one of its first radius bonds, goes on:
    ///
    /// - A line or a circle (the types 1, 2, and 12) gets `DCM2_constrained_to_fixed(stacks, g, null)` and
    ///   `prune_redundant_constraints(null)`. The analysis can prune, or not. The port has no port of the constructor
    ///   with the stacks (0x4ef9e0), thus this branch does nothing.
    /// - A point (the type 0): for each active COINCIDENT (`store_all_active(6)`, from the bottom of the stack) to a
    ///   line L, the rule moves L through the point, calls `prune(14)` of the COINCIDENT (slot 58), the analysis of
    ///   the point and L, `unprune` (slot 203), and `reset_geometries`. The prune and the unprune move the two bonds
    ///   of the COINCIDENT to the heads of their lists, thus this branch always changes the graph.
    ///
    /// The first loop (`recurse_angle_loops` of the rigid ANGLE d nodes of lines, and `prune(14)` of the d node of
    /// `find_path_between`) and the second loop (a3 more than 2: `prune(14)` of a rigid DISTANCE of a line triangle)
    /// have no guard. The measure of task C.1gk saw no change in the rule.
    ///
    /// Measured with `gdb` in the `matrix` seed 1763: the point 2 with a rigid ARC_LENGTH gives `prune_without_t_nodes`
    /// and `unprune` to its COINCIDENT to the line 9. Then the COINCIDENT is the first bond of the line 9.
    ///
    /// Measured with `gdb` in the `matrix` seeds 4137 and 2098 (task C.1qc), which differ by a few ULP in a transform:
    /// the line branch runs (98 and 38 times) with a line that has a rigid ANGLE (4137: the line 22, ANGLE 38; 2098:
    /// the line 15, ANGLE 32). The analysis turns the line with `make_angled` (0x4d4d50, `DCM2_t_l_l_a`: s =
    /// −5.0e-16 and a translation of −2.95e-15) and `DCM2_occ_to_fixed_stacks::reset_geometries` (0x4e36d0) puts it
    /// back: the value of the line after the reset has the same bits as before. In 4137 the first difference is the
    /// base point of the line 22 after the next `DCM2_g_g_g_compute` (2.4135025755943138 in the original, ...142 in the
    /// port), with the same Newton steps before it. Thus the first place to examine is the result of the analysis on
    /// the graph (`prune_redundant_constraints`) and on the slots of the line, which the port does not run.
    ///
    /// Measured with `gdb` in the recorded `matrix` seed 4137 (task C.1qg): at the entry of each constructor with the
    /// stacks (0x4daa20) the slot 0 of the line 22 is the identity, thus the resets of the transforms give the slots
    /// back. The analysis prunes nothing (no `DCM2_constrained_to_fixed::prune`, 0x4d8be0). Between the constructor
    /// and `DCM2_occ_to_fixed_stacks::reset_geometries`, the destructor calls `DCM2_dimension_data::reset_help_points
    /// (false, false)` (0x37fe20) 194 times: 46 times on the ANGLE 38, 52 times on the d node 45, and 96 times on the
    /// d node 47 (the application pointers 0xdc00260, 0xdc002d0, and 0xdc002f0), with no `update_hp_cache`. Each call
    /// clears +32 of the help objects and calls slot 23 (`reset_for_compute`) in the apply state. The port makes none
    /// of these resets, thus the help objects of these d nodes keep their state into the next compute. The port of the
    /// branch needs the stacks object: `set_int` (0x4e3180 and 0x4e35e0) pushes each g node and d node, flags each g
    /// node with all its components fixed and its active COINCIDENT d nodes to fixed partners (the flag F of the third
    /// loop, which skips the flagged nodes in the later calls), and about 30 analysis functions read the stacks
    /// (`fixed` 0x4e3850, `fixed_both_ends_of` 0x4e3840).
    ///
    /// # Panics
    ///
    /// For the point branch, before its prune: task K.3.
    pub(crate) fn guard_prune_rigid_dimensions(&self, p: Id<Partition>) {
        if !self.globals.backdoor.preprocess_rigid_dimensions {
            return;
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind != GeometryKind::POINT || !self.rigid_bond_or_radius(g) {
                continue;
            }
            let mut stack = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
            assert!(
                stack
                    .iter()
                    .all(|&h| self.geometry(self.other_node(h)).kind != GeometryKind::LINE),
                "the prune and the unprune of the COINCIDENT of a point with a rigid d node to a line in \
                 DCM2_prune_rigid_dimensions (0x4fad80) come with task K.3"
            );
        }
    }

    /// The test of the third loop of `DCM2_prune_rigid_dimensions` (0x4fad80): `true` if the d node of one of the
    /// first (active count) bonds of `g` is rigid (+232 bit 0), or if the r node of one of the first (active count)
    /// radius bonds is rigid. O(b) in the bonds.
    fn rigid_bond_or_radius(&self, g: Id<GNode>) -> bool {
        if self
            .active_bonds(g)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].rigid)
        {
            return true;
        }
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return false;
        };
        let n = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(n)
            .any(|h| self.r_nodes[self.radius_bonds[h].r_node].rigid)
    }

    /// `prune_occ_to_fixed_4(h)` (0xa96a20, static) for the first bond `h` of a star d node of a symmetry star. The
    /// result is `true` if the chain of the pruner closes. O(s·b) in the symmetry chain.
    ///
    /// The g node G of `h` must be a point with a fixed set F (`DCM2_g_node::fixed_set`). Then a
    /// `DCM2_sym_chain_pruner` with F and `h` gives `prune_all` ([`Self::sym_chain_prune_all`]). Else the result is
    /// `false`.
    fn prune_occ_to_fixed_4(&mut self, h: Id<Bond>) -> bool {
        let g = self.bonds[h].g_node;
        if self.geometry(g).kind != GeometryKind::POINT {
            return false;
        }
        let Some(first) = self.fixed_set_node(g, None) else {
            return false;
        };
        let mut pruner = SymChainPruner {
            first,
            second: None,
            h,
            direction: Vec2::ZERO,
            flagged: Vec::new(),
        };
        self.sym_chain_prune_all(&mut pruner)
    }

    /// `DCM2_sym_chain_pruner::prune_all()` (0xa965e0). O(s·b) in the symmetry chain.
    ///
    /// With D the d node of the bond of the pruner and X its axis (slot 287):
    ///
    /// 1. D must have an active centre component (slot 304) and an active angle component (slot 303), and X a fixed
    ///    direction u (`DCM2_g_node::fixed_direction`, which can read the application). Else the result is `false`.
    /// 2. The identicals of F and of X get the flag of the pruner. Then `do_prune_1(P, F, X)`
    ///    ([`Self::sym_chain_do_prune_1`]) with P the star partner of the bond. Its result is the result.
    /// 3. With the result `true`: slot 268 of D (`prune_angle_component`). Then for each active AXIS_SYMMETRY bond of
    ///    X, from the top of the stack, with A and O the ends of its star (slots 282 and 283): if A is a line, and
    ///    `bounding_line(A, true)` and `do_prune_2(A)` give `true`, or `bounding_line(O, true)` and `do_prune_2(O)`,
    ///    slot 58 of D (`prune(14)`) and the loop stops.
    ///
    /// The flags go at the end. The flag of the original is a bit of each node (+32), thus the pruner keeps the
    /// flagged nodes.
    ///
    /// # Panics
    ///
    /// For a d node with no axis, and for the panics of the two prunes.
    fn sym_chain_prune_all(&mut self, pruner: &mut SymChainPruner) -> bool {
        let d = self.bonds[pruner.h].d_node;
        if !self.active_centre_component(d) || !self.active_angle_component(d) {
            return false;
        }
        let axis = self
            .symmetry_axis(d)
            .expect("the star d node of DCM2_sym_chain_pruner::prune_all (0xa965e0) has an axis (slot 287)");
        let Some(u) = self.fixed_direction(axis) else {
            return false;
        };
        pruner.direction = u;
        self.flag_identicals_in_order(pruner.first, &mut pruner.flagged);
        self.flag_identicals_in_order(axis, &mut pruner.flagged);
        let partner = self.star_partner(pruner.h);
        let first = pruner.first;
        if !self.sym_chain_do_prune_1(pruner, partner, Some((first, axis))) {
            return false;
        }
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node with an active centre component is a star d node of a symmetry star");
        self.prune_rigid_star_angle_component(star);
        for hb in self.active_stack(axis, ConstraintKind::AXIS_SYMMETRY) {
            let (a, o, _) = self.symmetry_star_nodes(self.bonds[hb].d_node);
            if self.geometry(a).kind != GeometryKind::LINE {
                continue;
            }
            let closes = (self.sym_chain_bounding_line(pruner, a, true) && self.sym_chain_do_prune_2(pruner, a))
                || (self.sym_chain_bounding_line(pruner, o, true) && self.sym_chain_do_prune_2(pruner, o));
            if closes {
                self.prune_symmetry_star_d_with(d, NodeStatus::Pruned);
                break;
            }
        }
        true
    }

    /// `DCM2_sym_chain_pruner::do_prune_1(g, a2, a3)` (0xa95be0). The pair `ends` is (`a2`, `a3`) of the original,
    /// which are both null or both not null. O(s·b) in the symmetry chain.
    ///
    /// `g` gets the flag. With n = (u.y, −u.x) of the direction u of the pruner:
    ///
    /// - If `g` has a fixed set S, S becomes the second node of the pruner (+8). If |(S − F) × n| is not more than the
    ///   linear resolution L, the result is `true` with no `ends`. With `ends` (a2, a3): w is the fixed direction of
    ///   a3 (0 if it has none), and e = S − S2 with S2 the fixed set of a2 (slot 169 of the two geometries). If
    ///   |`D3U_vec2::normalise`(e) · w| is not less than the angular resolution A, the result is L > |e × (w.y, −w.x)|.
    ///   Else the result is `true`. If the first test fails, the result is `false`.
    /// - Else for each active SYMMETRY bond of `g` from the top of the stack, whose d node has an active centre and
    ///   angle component, and whose star partner Q has no flag: with X the axis of the d node, if X has a fixed
    ///   direction v with |v × u| not more than A, and `do_prune_1(Q)` with no `ends` gives `true`, X gets the flag
    ///   and the result is `true`. Else the result is `false`.
    fn sym_chain_do_prune_1(
        &mut self,
        pruner: &mut SymChainPruner,
        g: Id<GNode>,
        ends: Option<(Id<GNode>, Id<GNode>)>,
    ) -> bool {
        self.flag_identicals_in_order(g, &mut pruner.flagged);
        let globals = self.bond_globals();
        let view = globals.view;
        let u = pruner.direction;
        if let Some(set) = self.fixed_set_node(g, None) {
            pruner.second = Some(set);
            let n = Vec2::new(u.y, -u.x);
            let first = self.bond_geometry(pruner.first).value(&view);
            let second = self.bond_geometry(set).value(&view);
            if (second - first).cross(n).abs() > globals.linear {
                return false;
            }
            let Some((a2, a3)) = ends else {
                return true;
            };
            let w = self.fixed_direction(a3).unwrap_or(Vec2::ZERO);
            let s = self.bond_geometry(set).value(&view);
            let other = self
                .fixed_set_node(a2, None)
                .expect("a2 of DCM2_sym_chain_pruner::do_prune_1 (0xa95be0) has a fixed set");
            let s2 = self.bond_geometry(other).value(&view);
            let e = (s - s2).normalised();
            if globals.angular <= e.dot(w).abs() {
                let m = Vec2::new(w.y, -w.x);
                return globals.linear > (s - s2).cross(m).abs();
            }
            return true;
        }
        for h in self.active_stack(g, SYMMETRY) {
            let d = self.bonds[h].d_node;
            if !self.active_centre_component(d) || !self.active_angle_component(d) {
                continue;
            }
            let partner = self.star_partner(h);
            if pruner.flagged.contains(&partner) {
                continue;
            }
            let axis = self
                .symmetry_axis(d)
                .expect("a SYMMETRY d node of DCM2_sym_chain_pruner::do_prune_1 (0xa95be0) has an axis");
            let Some(v) = self.fixed_direction(axis) else {
                continue;
            };
            if v.cross(u).abs() <= globals.angular && self.sym_chain_do_prune_1(pruner, partner, None) {
                self.flag_identicals_in_order(axis, &mut pruner.flagged);
                return true;
            }
        }
        false
    }

    /// `DCM2_sym_chain_pruner::do_prune_2(g)` (0xa963a0). O(s·b) in the symmetry chain.
    ///
    /// `g` gets the flag. If `bounding_line(g, false)` gives `true`, the result is `true`. Else for each active
    /// SYMMETRY bond of `g` from the top of the stack, whose d node has an active centre component (slot 304), and
    /// whose star partner Q has no flag: if Q has a fixed direction v with |v × u| not more than A, the axis of the d
    /// node has the flag, and `do_prune_2(Q)` gives `true`, the result is `true`. Else the result is `false`.
    fn sym_chain_do_prune_2(&mut self, pruner: &mut SymChainPruner, g: Id<GNode>) -> bool {
        self.flag_identicals_in_order(g, &mut pruner.flagged);
        if self.sym_chain_bounding_line(pruner, g, false) {
            return true;
        }
        let angular = self.bond_globals().angular;
        for h in self.active_stack(g, SYMMETRY) {
            let d = self.bonds[h].d_node;
            if !self.active_centre_component(d) {
                continue;
            }
            let partner = self.star_partner(h);
            if pruner.flagged.contains(&partner) {
                continue;
            }
            let Some(v) = self.fixed_direction(partner) else {
                continue;
            };
            let axis_flagged = self.symmetry_axis(d).is_some_and(|x| pruner.flagged.contains(&x));
            if v.cross(pruner.direction).abs() <= angular && axis_flagged && self.sym_chain_do_prune_2(pruner, partner)
            {
                return true;
            }
        }
        false
    }

    /// `DCM2_sym_chain_pruner::bounding_line(g, a2)` (0xa960f0). O(b) in the COINCIDENT bonds of `g`.
    ///
    /// R is the first node of the pruner (F) with `a2`, else its second node (S). The line `g` must have a fixed
    /// direction v with |v × u| not more than the angular resolution A. Then for each active COINCIDENT bond of `g`
    /// from the top of the stack, to a point with a fixed set T: the line through T (slot 50) with the direction v
    /// must coincide with R (`DCM2_geometries_coincident`), and then the result is `true`. Else `false`.
    ///
    /// # Panics
    ///
    /// For the second node with no value (the original then reads a null node), and for the panics of
    /// [`geometries_coincident`].
    fn sym_chain_bounding_line(&self, pruner: &SymChainPruner, g: Id<GNode>, a2: bool) -> bool {
        let reference = || {
            if a2 {
                pruner.first
            } else {
                pruner
                    .second
                    .expect("the second node of DCM2_sym_chain_pruner::bounding_line (0xa960f0) is set")
            }
        };
        let globals = self.bond_globals();
        let Some(v) = self.fixed_direction(g) else {
            return false;
        };
        if v.cross(pruner.direction).abs() > globals.angular {
            return false;
        }
        let view = globals.view;
        for h in self.active_stack(g, ConstraintKind::COINCIDENT) {
            let q = self.other_node(h);
            if self.geometry(q).kind != GeometryKind::POINT {
                continue;
            }
            let Some(set) = self.fixed_set_node(q, None) else {
                continue;
            };
            let line = BondGeometry::new(
                GeometryKind::LINE,
                GeometryValue::Line {
                    point: self.bond_geometry(set).value(&view),
                    direction: v,
                },
            );
            if geometries_coincident(
                &line,
                &self.bond_geometry(reference()),
                globals.linear,
                globals.angular,
                &globals,
            ) {
                return true;
            }
        }
        false
    }

    /// `prune_occ_to_fixed_3(d)` (0xa8e2d0) for the first star d node `d` of [`Self::guard_prune_sym_fixed_occ`]: the
    /// steps 1 and 2, then for each SYMMETRY bond with a fixed star partner set P (`fixed_set`) the step 3. O(b³).
    ///
    /// 3. W is `angle_to_fixed(X)` and V is `angle_to_fixed(L)`, each read one time (W for the function, V for each L).
    ///    A W or V that is null, or that is not `parallel` or `perpendicular` to X (or to L), stops the function. u is
    ///    the direction of V (slot 172 with `(1, 1)`), turned to (u.y, −u.x) if V is perpendicular to L, and w the
    ///    direction of W, turned in the same way if W is perpendicular to X. r = (2·w)·(u % w) − u. e = p(F) − p(P)
    ///    with the values of the geometries of the two sets (slot 50). If L > |e × r|, or else A > |D3U_normalise(e) ×
    ///    r| (with L and A the resolutions of the globals of X), slot 58 (`prune(14)`) of the d node of the COINCIDENT
    ///    of L and Q.
    ///
    /// Measured with `gdb` in `cad_7725_30`.
    fn guard_prune_occ_to_fixed_3(&mut self, d: Id<super::nodes::DNode>) {
        let Some(axis) = self.symmetry_axis(d) else {
            return;
        };
        if self.geometry(axis).kind != GeometryKind::LINE {
            return;
        }
        let h = self.d_nodes[d].bonds[0];
        let a = self.bonds[h].g_node;
        let b = self.star_partner(h);
        let (fa, fb) = (self.fixed_set_node(a, None), self.fixed_set_node(b, None));
        if fa.is_some() == fb.is_some() {
            return;
        }
        let (free, set) = match (fa, fb) {
            (_, Some(f)) => (a, f),
            (Some(f), None) => (b, f),
            (None, None) => return,
        };
        let parallel = |s: &Self, x: Id<GNode>, y: Id<GNode>| {
            let c = s.g_nodes[x].classes[0];
            c != 0 && s.g_nodes[y].classes[0] == c
        };
        let usable = |s: &Self, f: Option<Id<GNode>>, x: Id<GNode>| {
            f.is_some_and(|f| parallel(s, f, x) || s.perpendicular(f, x))
        };
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        let mut w_fixed: Option<Id<GNode>> = None;
        for hl in self.active_stack(free, ConstraintKind::COINCIDENT) {
            let line = self.other_node(hl);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let mut v_fixed: Option<Id<GNode>> = None;
            for hq in self.active_stack(line, ConstraintKind::COINCIDENT) {
                let q = self.other_node(hq);
                if self.geometry(q).kind != GeometryKind::POINT || self.same_identity(q, free) {
                    continue;
                }
                for hs in self.active_stack(q, SYMMETRY) {
                    let ds = self.bonds[hs].d_node;
                    if !self.symmetry_axis(ds).is_some_and(|x| self.same_identity(x, axis)) {
                        continue;
                    }
                    let Some(partner_set) = self.fixed_set_node(self.star_partner(hs), None) else {
                        continue;
                    };
                    if w_fixed.is_none() {
                        w_fixed = self.angle_to_fixed(axis);
                        if !usable(self, w_fixed, axis) {
                            return;
                        }
                    }
                    if v_fixed.is_none() {
                        v_fixed = self.angle_to_fixed(line);
                        if !usable(self, v_fixed, line) {
                            return;
                        }
                    }
                    let (wf, vf) = (w_fixed.expect("W is read"), v_fixed.expect("V is read"));
                    let turned = |s: &Self, f: Id<GNode>, x: Id<GNode>| {
                        let u = s.bond_geometry(f).direction(&view);
                        if s.perpendicular(f, x) { Vec2::new(u.y, -u.x) } else { u }
                    };
                    let u = turned(self, vf, line);
                    let w = turned(self, wf, axis);
                    let r = Vec2::new(2.0 * w.x, 2.0 * w.y) * u.dot(w) - u;
                    let pp = self.bond_geometry(partner_set).value(&view);
                    let pf = self.bond_geometry(set).value(&view);
                    let e = pf - pp;
                    if linear > e.cross(r).abs() || angular > crate::measure::derivative::normalise(e).cross(r).abs() {
                        let coincident = self.bonds[hq].d_node;
                        assert!(
                            self.d_nodes[coincident].equal.is_none(),
                            "DCM2_d_node::prune (0x4145f0) of a COINCIDENT with a helper object (+288) in \
                             prune_occ_to_fixed_3 (0xa8e2d0) comes with task C.1gk"
                        );
                        self.prune_without_t_nodes(coincident, crate::model::NodeStatus::Pruned);
                    }
                }
            }
        }
    }
}
