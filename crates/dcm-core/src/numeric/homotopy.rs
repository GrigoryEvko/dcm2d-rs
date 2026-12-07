//! `DCM2_subdiagram_homotopy` (0xB0 bytes, notes section 68) and `DCM2_subdiagram::solve_numerically_using_homotopy`
//! (0x760300): the solve of a failed compute in steps of a parameter t from 0 to 1.
//!
//! At the step t, each support (a fixed neighbour with a transform that is not the identity) gets the part t of its
//! transform, and each unsatisfied dimension gets the value `target·t + (1 − t)·start`. After a success, t increases.
//! After a failure, the state of the last success comes back, and the step size h becomes h/2.
//!
//! Measured with `gdb` (task N.7, part h) in the CAD models of the seeds 1914, 2082, 13966, 17781, and 1814: the
//! unsatisfied dimensions are r nodes of the MAJOR_RADIUS (10) and the MINOR_RADIUS (11) of an ellipse, and each
//! support transform has the scale kind 0. In 2082 the solves give 3, 3, 0, 0, 0, 0 at t = 0, 0.5, 1, 0.75, 0.625,
//! and 0.5625. Then h = 0.03125 is less than 0.05, and the result is 0. The port gives the same results, the same
//! iteration counts (4 of 40 at the first solve, a sum of 29 at the last), the same target 1.07 and start 1.1 of the
//! MINOR_RADIUS, and the same bits of the two support translations (0x1.4e7df53b2c824p-4, 0x1.38229a8506f00p-6 and
//! −0x1.d0b61752245c0p-8, 0x1.35ceba36c2e80p-4).

use dcm_frustum::app::Application;

use std::f64::consts::{PI, TAU};

use super::cache::{RESTORE_DETAIL_0, StateCache};
use super::identity::then_offset_2;
use super::newton::{NewtonParameters, SOLVED_LOOSE, SOLVED_TIGHT};
use super::subdiagram::Subdiagram;
use crate::branch::jbe;
use crate::construct::circle_centre::then_offset_1;
use crate::measure::correct_points::{PointTolerances, dm_distance_with_globals};
use crate::measure::m_1d::{dm_distance_m_1d, takes_m_1d};
use crate::model::arena::Id;
use crate::model::dimension::flags::NEGATE_POINT_DISTANCE;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::transform::Transform2d;
use crate::system::nodes::{DNode, GNode, VNode};
use crate::system::{Partition, System};

/// The offset bit of a d node (+296 bit 2): `measure_dimension` goes to `measure_offset_dimension` (0x409e80).
const OFFSET_DIMENSION: u32 = 4;

/// The angle wrap of `init_unsatisfied_dimensions` (0xaa2370, the two loops): m moves by 2π until it is at most π
/// from t. O(k) in the turns.
///
/// 1. If π > |m − t| (`comisd π, e` with `ja`), m does not change.
/// 2. The step is 2π if `!(t < m)` (`cmpnltsd t, m` and `blendvpd`), else −2π.
/// 3. If |m − t| ≤ π (`comisd e, π` with `jbe`, also a NaN), m does not change. Else m gets the step until
///    |m − t| > π is false (`ja`).
#[must_use]
pub fn wrap_angle(t: f64, m: f64) -> f64 {
    let e = (m - t).abs();
    if PI > e {
        return m;
    }
    let step = if t < m { -TAU } else { TAU };
    if jbe(e, PI) {
        return m;
    }
    let mut m = m;
    loop {
        m += step;
        if jbe((m - t).abs(), PI) {
            return m;
        }
    }
}

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The degenerate attempts of the parameters of `solve_numerically`.
const DEGENERATE_ATTEMPTS: i32 = 7;

/// The types of the dimensions that the homotopy can deform: 0, 1, 3, 10, 11, 35, and 43 (the clear bits of
/// 0xFFFFFFF7FFFFF3F5 for the types up to 35, and 43).
pub const DEFORMABLE: [i32; 7] = [0, 1, 3, 10, 11, 35, 43];

/// The state of a `DCM2_subdiagram_homotopy`. Each field gives its offset. The constructor reads the constants at
/// 0xBA7970, 0xB989A0, 0xBA7980, and 0xBA7990.
#[derive(Clone, PartialEq, Debug)]
pub struct Homotopy {
    /// The byte +16: the last solve gave 2 or 3
    pub succeeded: bool,
    /// The byte +17: the steps continue. A failure at t = 0 clears it.
    pub going: bool,
    /// The dword +20: the Newton iterations of the last solve
    pub iterations: i32,
    /// The dword +24: the iteration limit N of the last solve
    pub limit: i32,
    /// The dword +28: the sum of the Newton iterations
    pub total: i32,
    /// The dword +32: the limit of the sum, 100
    pub total_limit: i32,
    /// The double +40: the parameter of the last success
    pub last_good: f64,
    /// The cache +48 (with the supports): the state of the last success
    pub cache: StateCache,
    /// The supports (+60 is the count, +64 the nodes, +72 the transforms): the fixed neighbours with a transform
    /// that is not the identity, and that transform, in the reverse order of the records
    pub supports: Vec<(Id<GNode>, Transform2d)>,
    /// The unsatisfied dimensions (+80 is the count, +88 the nodes, +96 the targets, +104 the starts): the v node,
    /// the solved value (slot 95), and the measure (slot 93), in the reverse order of the records
    pub dimensions: Vec<(VNode, f64, f64)>,
    /// The double +112: the parameter t
    pub t: f64,
    /// The double +120: the step size h
    pub h: f64,
    /// The double +128: the growth factor of h after a success, 0.35
    pub growth: f64,
    /// The double +136: h after the success at t = 0, 0.5
    pub first: f64,
    /// The double +144: the largest h, 1.0
    pub largest: f64,
    /// The double +152: the smallest h, 0.05
    pub smallest: f64,
    /// The dword +160: the number of solves
    pub solves: i32,
    /// The dword +164: the limit of the solves, 12
    pub solve_limit: i32,
    /// The byte +168: the solve at t = 1 succeeded
    pub done: bool,
}

impl Homotopy {
    /// `DCM2_subdiagram_homotopy::is_identity()` (0xaa1ba0): no support and no unsatisfied dimension. O(1).
    #[must_use]
    pub fn is_identity(&self) -> bool {
        self.supports.is_empty() && self.dimensions.is_empty()
    }

    /// The tests of `should_continue` (0xaa1bc0) after the test for a user abort: the byte +17, not the byte +168,
    /// h ≥ 0.05, the sum of the iterations less than 100, and less than 12 solves. O(1).
    #[must_use]
    pub fn may_continue(&self) -> bool {
        self.going
            && !self.done
            && self.smallest <= self.h
            && self.total < self.total_limit
            && self.solves < self.solve_limit
    }

    /// `update_newton_iteration_counts(i, n)` (0xaa1b80): the sum gets i, and +20 and +24 get i and n. O(1).
    pub const fn update_newton_iteration_counts(&mut self, iterations: i32, limit: i32) {
        self.total += iterations;
        self.iterations = iterations;
        self.limit = limit;
    }

    /// The step size after a success at t > 0 (`increase_step_size`, 0xaa2970): `(c·q·q + 1)·h` with
    /// `q = (N − i)/(N − 1)`, in this order of the operations. O(1).
    #[must_use]
    pub fn increased_step(&self) -> f64 {
        let q = f64::from(self.limit - self.iterations) / f64::from(self.limit - 1);
        (self.growth * q * q + 1.0) * self.h
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_homotopy(subdiagram, M, g2)` (0xaa2c30): the constants, a cache with the supports, then
    /// [`Self::homotopy_supports`] and [`Self::homotopy_dimensions`]. O(n + m).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::state_cache`] and of the two steps.
    #[must_use]
    pub fn new_homotopy(&self, s: &Subdiagram) -> Homotopy {
        Homotopy {
            succeeded: false,
            going: true,
            iterations: 0,
            limit: 0,
            total: 0,
            total_limit: 100,
            last_good: 0.0,
            cache: self.state_cache(s, true),
            supports: self.homotopy_supports(s),
            dimensions: self.homotopy_dimensions(s),
            t: 0.0,
            h: 1.0,
            growth: 0.35,
            first: 0.5,
            largest: 1.0,
            smallest: 0.05,
            solves: 0,
            solve_limit: 12,
            done: false,
        }
    }

    /// `init_transformed_supports(M, g2)` (0xaa1c60): each fixed neighbour with none of the type bits 0xA703800 and
    /// a transform (`DCM2_geometry::transform`) that is not the identity (`am_i_identity(10ε, Lg)`). The stack gives
    /// the reverse order of the records. O(n) in the fixed neighbours.
    ///
    /// # Panics
    ///
    /// For a support that is a set: the children of the set also go onto the stack.
    #[must_use]
    pub fn homotopy_supports(&self, s: &Subdiagram) -> Vec<(Id<GNode>, Transform2d)> {
        let state = self.globals.apply_state;
        let r = self.globals.resolutions;
        let accuracy = self.globals.linear_accuracy;
        let mut stack = Vec::new();
        for f in &s.fixed {
            let geometry = self.geometry(f.node);
            if geometry.type_bit & NOT_GEOMETRY_BITS != 0 {
                continue;
            }
            let t = geometry.slots.read(state, r.angular, r.relative);
            if t.am_i_identity(r.relative, accuracy) {
                continue;
            }
            assert!(
                geometry.type_bit & SET_TYPE_BITS == 0,
                "the children of a set support in init_transformed_supports (0xaa1c60) come with task N.7 (part h)"
            );
            stack.push((f.node, t));
        }
        stack.reverse();
        stack
    }

    /// `init_unsatisfied_dimensions(M)` (0xaa2370): each v record of a d node (slot 3) or an r node (slot 7) that is
    /// not renormalised (slot 82), of a type of [`DEFORMABLE`], whose measure m (slot 93, `measure_dimension(&m, true,
    /// …)`, `homotopy_measure`) succeeds and is not at its solved value t (slot 95). O(m) in the v records.
    ///
    /// 1. With `t·m ≥ 0` (`comisd 0.0, t·m` with `jbe`: a NaN product also goes here), a type other than the ANGLE (1)
    ///    goes to the linear test.
    /// 2. With a different sign, a type other than the ANGLE goes to the linear test only for a DISTANCE (0) d node
    ///    with `half_space_set` (0x40e730) or a type 43 d node with `dd_alignment_set` (0x40e900).
    /// 3. An ANGLE gets [`wrap_angle`] of m. Then the record goes to the linear test if A ≤ |t − m| (`comisd A, e`
    ///    with `jbe`).
    /// 4. The linear test: the record is unsatisfied unless L > |t − m| (`comisd L, e` with `ja`).
    ///
    /// The stack gives the reverse order of the records. The second loop reads t and measures each record of the
    /// stack again, and an ANGLE gets [`wrap_angle`] again. The m of a measure that writes no value stays the m of
    /// the last measure (the local of the original, 0.0 at the start of the second loop).
    ///
    /// Slot 82 of a plain r node (0x93dd40) gives 0. Slot 82 of a `DCM2_renormalise_r_node` (0x93dec0, refer to
    /// [`Self::r_renormalised`]) and of a `DCM2_renormalise_d_node` gives 1. Measured with `gdb` in the CAD model of
    /// the seed 1567: the RADIUS (3) r node of the type `DCM2_renormalise_r_node` gets no measure.
    ///
    /// # Panics
    ///
    /// For the panics of `homotopy_measure`: an r node with a measure that fails, an offset d node, a directed
    /// DISTANCE, and the panics of the distance measures.
    #[must_use]
    pub fn homotopy_dimensions(&self, s: &Subdiagram) -> Vec<(VNode, f64, f64)> {
        let r = self.globals.resolutions;
        let mut stack = Vec::new();
        let mut m = 0.0;
        for record in &s.v {
            let v = record.node;
            let renormalised = match v {
                VNode::R(n) => self.r_renormalised(n),
                VNode::D(d) => self.split_nodes.renormalised.contains_key(&d),
            };
            if renormalised {
                continue;
            }
            let kind = self.v_kind(v);
            if !DEFORMABLE.contains(&kind) {
                continue;
            }
            let t = self.homotopy_solved_value(v);
            let (measured, value) = self.homotopy_measure(v, m);
            m = value;
            if !measured {
                continue;
            }
            let linear_test = if kind == 1 {
                m = wrap_angle(t, m);
                jbe(r.angular, (t - m).abs())
            } else if jbe(0.0, t * m) {
                true
            } else {
                match v {
                    VNode::D(d) if kind == 0 => self.d_nodes[d].data.half_spaces != [0, 0],
                    VNode::D(d) if kind == 43 => matches!(self.d_nodes[d].data.dd_alignment_state, 1 | 2),
                    _ => false,
                }
            };
            // `comisd L, e` with `ja` to the skip: a NaN goes onto the stack.
            if linear_test && jbe(r.linear, (t - m).abs()) {
                stack.push(v);
            }
        }
        let mut m = 0.0;
        stack
            .into_iter()
            .rev()
            .map(|v| {
                let t = self.homotopy_solved_value(v);
                m = self.homotopy_measure(v, m).1;
                if self.v_kind(v) == 1 {
                    m = wrap_angle(t, m);
                }
                (v, t, m)
            })
            .collect()
    }

    /// The type of a d node or an r node (+236). O(1).
    fn v_kind(&self, v: VNode) -> i32 {
        match v {
            VNode::R(n) => self.r_nodes[n].kind.0,
            VNode::D(d) => self.d_nodes[d].kind.0,
        }
    }

    /// Slot 95 (`solved_value`) of a v node of `init_unsatisfied_dimensions`: [`Self::r_solved_value`] of an r node,
    /// [`Self::solved_value`] (0x400f60) of a d node. O(1).
    pub(crate) fn homotopy_solved_value(&self, v: VNode) -> f64 {
        match v {
            VNode::R(n) => self.r_solved_value(n),
            VNode::D(d) => self.solved_value(d),
        }
    }

    /// Slot 93 of a v node in `init_unsatisfied_dimensions` (0xaa2370): `measure_dimension(&m, true, false, false,
    /// null, null)`. `m` is the value of the local before the call. The result is the flag and the value of the
    /// local after the call. O(1).
    ///
    /// - An r node: slot 93 is its slot 92 (`DCM2_r_node::measured_value`, [`Self::removed_measured_value`]).
    /// - A d node: `DCM2_d_node::measure_dimension` (0x415ac0), refer to [`Self::homotopy_measure_d`].
    ///
    /// # Panics
    ///
    /// For an r node with a measure that fails, and for the panics of [`Self::homotopy_measure_d`].
    pub(crate) fn homotopy_measure(&self, v: VNode, m: f64) -> (bool, f64) {
        match v {
            VNode::R(_) => {
                let value = self
                    .removed_measured_value(v)
                    .expect("the measure of an r node in init_unsatisfied_dimensions (0xaa2370) succeeds");
                (true, value)
            }
            VNode::D(d) => self.homotopy_measure_d(d, m),
        }
    }

    /// `DCM2_d_node::measure_dimension(&m, true, false, false, null, null)` (slot 93, 0x415ac0) of a d node of a type
    /// of [`DEFORMABLE`]. `m` is the value before the call. The result is the flag and m after the call. O(1).
    ///
    /// 1. An offset (+296 bit 2) goes to `measure_offset_dimension` (0x409e80).
    /// 2. With a4 = `false`, the ends are the geometries of the bonds +120 and its pair +64.
    /// 3. A DISTANCE (0) with a directed record (`directed_distance`, 0x408630) goes to `measure_directed_distance(&m,
    ///    true, null, null)` (0x4157f0).
    /// 4. Each other DISTANCE goes to `measure_undirected_distance(&m, true, false, false, null, null)` (0x40a310):
    ///    slot 95 gives the target (xmm0 of the call at 0x40a33c), then `DCM2_dm_distance(&m, g1, g2, data, root,
    ///    true, target, null, null, null, false)` (0x395570) with the root +244. The path of `DCM2_m_1d` reads the
    ///    argument `correct` only with two help points, thus it is the path of
    ///    [`Self::d_measured_value_in_present_state`]. Else [`dm_distance_with_globals`] with the correction of the
    ///    points (an ellipse end and a curve end read the globals of the projection). With
    ///    a3 = `false`, the signs of the roots do not change m. Last, m changes its sign if
    ///    `DCM2_dm_factorisable_chirality(g1, g2)` (0x38d890) is false (two points) and the data has the bit 0 of
    ///    the byte +122.
    /// 5. An ANGLE (1) gives `DCM2_dm_measured_value(1, &m, g1, g2)` (0x38aaa0): for two lines, the angle of the two
    ///    directions ([`Self::dm_measured_angle`]). The flag is always true.
    /// 6. The types 3, 10, 11 (the switch at 0x415b6c), 35 (`v < 35`), and 43 (`v − 40 > 3`) give `false` and write
    ///    no value.
    ///
    /// Measured with `gdb` in the CAD models of the seeds 7939, 1567, 8177, and 12219 (size 30): a breakpoint at the
    /// two calls of slot 93 (0xaa24ef and 0xaa26c4), with t (rbp − 0x468) before and m (rbp − 0x458) after. Each d
    /// node is a DISTANCE with +296 = 0x8000 that goes to `measure_undirected_distance` and `DCM2_dm_distance`. The
    /// port gives the same bits, for example t = 0x400599999999999a and m = 0x4005aa766224e2f9 in 7939, and t =
    /// 0x3ff7333333333334 and m = 0x3ff3333333333334 in 8177.
    ///
    /// # Panics
    ///
    /// For an offset and for a directed DISTANCE (task N.7, part h), and for the panics of [`dm_distance_with_globals`] and
    /// [`dm_distance_m_1d`].
    fn homotopy_measure_d(&self, d: Id<DNode>, m: f64) -> (bool, f64) {
        let node = &self.d_nodes[d];
        assert!(
            node.flags & OFFSET_DIMENSION == 0,
            "measure_offset_dimension (0x409e80) of measure_dimension in init_unsatisfied_dimensions (0xaa2370) \
             comes with task N.7 (part h)"
        );
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        match node.kind {
            ConstraintKind::DISTANCE => {
                assert!(
                    self.d_directed_distance(d).0 == 0,
                    "measure_directed_distance (0x4157f0) with a2 in init_unsatisfied_dimensions (0xaa2370) comes \
                     with task N.7 (part h)"
                );
                let target = self.solved_value(d);
                let globals = self.bond_globals();
                let (a, b) = (self.bond_geometry(g1), self.bond_geometry(g2));
                let root = node.circle_roots[1];
                let data = &node.data;
                let (measured, m) = if takes_m_1d(&a, &b, data, root) {
                    dm_distance_m_1d(&a, &b, data, root, globals)
                } else {
                    let tol = PointTolerances {
                        linear: globals.linear,
                        accuracy: globals.accuracy,
                        prepare_undone: self.globals.prepare_undone,
                        circle_help_points: globals.circle_help_points,
                    };
                    // The correction of an ellipse end or a curve end reads the globals of the projection.
                    dm_distance_with_globals(&a, &b, data, root, true, target, &globals, tol)
                };
                let points = a.kind == GeometryKind::POINT && b.kind == GeometryKind::POINT;
                let negate = points && data.flags & NEGATE_POINT_DISTANCE != 0;
                (measured, if negate { -m } else { m })
            }
            // The case of two lines (the alias 1) reads only slot 172 (`direction(true, true)`) of g1, then of g2.
            // Measured with `gdb` in the ineq session 2155: a fixed line with no cache sends `line_direction` and no
            // `line_point` in `init_unsatisfied_dimensions`.
            ConstraintKind::ANGLE => (true, self.dm_measured_angle(g1, g2)),
            _ => (false, m),
        }
    }

    /// `deform_transformed_supports(M)` (0xaa2f10) and `deform_unsatisfied_dimensions()` (0xaa31d0) at the parameter
    /// t. O(k) in the supports and the dimensions.
    ///
    /// - A support gets the identity at t = 0 and its transform T at t = 1. Else `set_rotation(rotation(T, 10ε)·t)`,
    ///   `then_scale((1 − t) + t)` (the scale of kind 0), `then_translate(t·translation(T))`, `then_offset_1(t·o1)`,
    ///   and `then_offset_2(t·o2)`. Then `DCM2_geometry::set_transform(T(t), false)`.
    /// - A dimension gets the start at t = 0 and the target at t = 1. Else `target·t + (1 − t)·start`. Then
    ///   `set_fvalue`.
    ///
    /// # Panics
    ///
    /// For a support transform with a scale of a kind other than 0 between t = 0 and t = 1.
    pub fn deform_homotopy(&mut self, h: &Homotopy) {
        let relative = self.globals.resolutions.relative;
        let t = h.t;
        for &(g, transform) in &h.supports {
            let mut v = Transform2d::IDENTITY;
            if t == 1.0 {
                v.copy_from(&transform);
            } else if t != 0.0 {
                let angle = if relative > transform.s.abs() && relative > transform.c.abs() {
                    0.0
                } else {
                    d3u::maths::atan2(transform.s, transform.c)
                };
                v.set_rotation(angle * t);
                assert!(
                    transform.scale.kind() == 0,
                    "the scale of a support transform in deform_transformed_supports (0xaa2f10) comes with task B.5"
                );
                let scale = (1.0 - t) + t;
                v.tx *= scale;
                v.ty *= scale;
                v.set_scale(scale);
                let translation = transform.translation();
                v.then_translate(d3u::geom::Vec2::new(t * translation.x, t * translation.y));
                then_offset_1(&mut v, t * transform.offset_1);
                then_offset_2(&mut v, t * transform.offset_2);
            }
            self.geometry_set_transform(g, &v);
        }
        for &(v, target, start) in &h.dimensions {
            let value = if t == 0.0 {
                start
            } else if t == 1.0 {
                target
            } else {
                target * t + (1.0 - t) * start
            };
            self.data_mut(v).value = value;
        }
    }

    /// `DCM2_subdiagram_homotopy::next(M, g2)` (0xaa32d0): the next parameter after a solve. O(n + m) for the save or
    /// the restore.
    ///
    /// 1. After a failure at t = 0, the steps stop (+17 = 0). After a success at t = 1, +168 becomes 1.
    /// 2. After a success: +40 = t, `save_state_to_cache`, and h becomes 0.5 at t = 0, else
    ///    [`Homotopy::increased_step`].
    /// 3. After a failure: t = +40, the restore of the cache with the detail 0, and h = h/2.
    /// 4. h becomes at most 1.0. Then t + h, or 1 with h = 1 − +40 if t + h > 1. Then the deform at the new t.
    ///
    /// # Panics
    ///
    /// For the panics of the save, the restore, and [`Self::deform_homotopy`].
    pub fn homotopy_next(&mut self, h: &mut Homotopy, s: &mut Subdiagram) {
        let (t, success) = (h.t, h.succeeded);
        if t == 0.0 && h.solves > 0 && !success {
            h.going = false;
            return;
        }
        if t == 1.0 && h.solves > 0 && success {
            h.done = true;
            return;
        }
        let base;
        if success {
            h.last_good = t;
            h.cache = self.state_cache(s, true);
            base = t;
            h.h = if t == 0.0 { h.first } else { h.increased_step() };
        } else {
            h.t = h.last_good;
            self.restore_state_from_cache(&h.cache, s, RESTORE_DETAIL_0);
            base = h.t;
            h.h *= 0.5;
        }
        if h.h > h.largest {
            h.h = h.largest;
        }
        let next = base + h.h;
        if next <= 1.0 {
            h.t = next;
        } else {
            h.t = 1.0;
            h.h = 1.0 - h.last_good;
        }
        self.deform_homotopy(h);
    }

    /// `DCM2_subdiagram::solve_numerically_using_homotopy(normal, propagate, size, f, &residual, &done)` (0x760300):
    /// the result is 3, 2, or 0. O(solves · (n + m) and the cost of the solves).
    ///
    /// 1. [`Self::new_homotopy`]. An identity homotopy gives 0.
    /// 2. `begin`: t = 0 and the deform.
    /// 3. While `should_continue` (no user abort and [`Homotopy::may_continue`]): the setup of the pass f (+178 = 0,
    ///    the restore of S_o, `propagate_support_transforms` with `propagate`, and +363 = (f5 = 1)), then
    ///    [`Self::process_for_compute`] with the flags of f. A failure gives 0 and ends the loop. Then
    ///    [`Self::solve_numerically`], `tidy_up`, the counts, and [`Self::homotopy_next`].
    /// 4. The result is the result of the last solve if the solve at t = 1 succeeded (+168), else 0.
    ///
    /// The solve statuses of the g2 globals (`private_increment` and `private_set_worst`): the position 31 gets 1 at
    /// step 2, and after the loop the position 30 and the worst value 17 get the count of the solves.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    ///
    /// The deformed value of a dimension stays in its data after a failed homotopy: the destructor of
    /// `DCM2_subdiagram_homotopy` (0xaa2d30) only releases the arrays. Measured with `gdb` in the COMSOL models of the
    /// seeds 14008, 14752, and 16674 (size 30): after the failed homotopy and the last chance of the numeric node,
    /// `compute_resolved` (0x64c890) runs `compute_in_steps(false, …)` with the distance step handler (the module
    /// `system::compute::distance_steps`), and the steps start more homotopies.
    #[allow(clippy::too_many_arguments, reason = "the arguments of the original")]
    pub fn solve_numerically_using_homotopy(
        &mut self,
        p: Id<Partition>,
        s: &mut Subdiagram,
        normal: bool,
        propagate: bool,
        size_origin: Option<f64>,
        f: &[i32; 9],
        residual: &mut f64,
    ) -> i32 {
        use crate::system::solve_statuses::Stat;
        let mut h = self.new_homotopy(s);
        if h.is_identity() {
            return 0;
        }
        // The solve statuses of the g2 globals of the subdiagram (+16): 31 gets 1 before `begin`, and after the loop
        // 30 and the worst value 17 get the count of the solves (+160).
        self.subdiagram_statuses(s)
            .increment(Stat::SubdiagramHomotopyNumCalls, 1);
        self.deform_homotopy(&h);
        // The byte +448 gets f1 = 0 of the pass (0x76043f). The fixed help points are gone after the passes, and
        // `tidy_up` clears the byte after the first solve.
        s.fixed_hp_pass = f[1] == 0;
        let mut status = 0;
        while !self.user_abort(false) && h.may_continue() {
            s.modified = false;
            s.flag_363 = f[5] == 1;
            if let (Some(size), Some(origin)) = (s.size.as_mut(), size_origin) {
                size.size_origin = origin;
            }
            if propagate {
                self.propagate_support_transforms(s);
            }
            let (processed, flag) = self.process_for_compute(p, s, f[0] == 0, f[1] == 0, f[6] == 0);
            if !processed {
                self.delete_rows(s);
                self.tidy_up_fixed_hp(s);
                status = 0;
                break;
            }
            let params = NewtonParameters {
                process_flag: flag,
                translations: f[6] == 0,
                normal,
                degenerate_attempts: DEGENERATE_ATTEMPTS,
                degenerate: f[2] == 1,
            };
            let result = self.solve_numerically(s, &params);
            status = result.status;
            *residual = result.residual;
            self.delete_rows(s);
            self.tidy_up_fixed_hp(s);
            h.solves += 1;
            h.update_newton_iteration_counts(result.iterations, result.limit);
            h.succeeded = matches!(status, SOLVED_LOOSE | SOLVED_TIGHT);
            self.homotopy_next(&mut h, s);
        }
        let statuses = self.subdiagram_statuses(s);
        statuses.increment(Stat::SubdiagramHomotopyNumTotLoops, h.solves);
        statuses.set_worst(Stat::WorstNumSubdiagramHomotopySteps, h.solves);
        if h.done { status } else { 0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A homotopy with the constants of the constructor and no support or dimension.
    fn empty() -> Homotopy {
        Homotopy {
            succeeded: false,
            going: true,
            iterations: 0,
            limit: 0,
            total: 0,
            total_limit: 100,
            last_good: 0.0,
            cache: StateCache::default(),
            supports: Vec::new(),
            dimensions: Vec::new(),
            t: 0.0,
            h: 1.0,
            growth: 0.35,
            first: 0.5,
            largest: 1.0,
            smallest: 0.05,
            solves: 0,
            solve_limit: 12,
            done: false,
        }
    }

    /// The deform at t = 0.5 gives the dimension `target·t + (1 − t)·start` and the support half of its translation.
    /// At t = 0 the support gets the identity.
    #[test]
    fn the_deform_at_a_half_step() {
        let (mut s, sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        let r11 = sub.v[2].node;
        let c2 = sub.g[0].node;
        let mut support = Transform2d::IDENTITY;
        support.tx = 0.5;
        support.ty = 0.25;
        let mut h = Homotopy {
            supports: vec![(c2, support)],
            dimensions: vec![(r11, 1.07, 1.1)],
            t: 0.5,
            ..empty()
        };
        assert!(!h.is_identity());
        s.deform_homotopy(&h);
        assert_eq!(
            s.data(r11).value.to_bits(),
            (1.07 * 0.5 + (1.0 - 0.5) * 1.1_f64).to_bits()
        );
        let k = s.globals.apply_state.slot();
        let slot = s.geometry(c2).slots.slots[k];
        assert_eq!((slot.tx, slot.ty, slot.c, slot.s), (0.25, 0.125, 1.0, 0.0));
        h.t = 0.0;
        s.deform_homotopy(&h);
        assert_eq!(s.data(r11).value, 1.1);
        assert_eq!(s.geometry(c2).slots.slots[k], Transform2d::IDENTITY);
    }

    /// The r node radius of the circle is satisfied, thus the homotopy has no unsatisfied dimension. A value that
    /// differs from the measure by more than L gives one.
    #[test]
    fn an_unsatisfied_radius_is_a_dimension_of_the_homotopy() {
        let (mut s, sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        let r11 = sub.v[2].node;
        assert!(s.homotopy_dimensions(&sub).is_empty());
        s.data_mut(r11).value = 1.5;
        assert_eq!(s.homotopy_dimensions(&sub), vec![(r11, 1.5, 1.0)]);
    }

    /// The step after the success at t = 0.5 of the seed 2082 (5 iterations of 40): h = (0.35·(35/39)² + 1)·0.5,
    /// thus t + h > 1 and the next t is 1.
    #[test]
    fn the_step_after_a_success_grows() {
        let mut h = empty();
        assert!(h.is_identity() && h.may_continue());
        h.h = 0.5;
        h.update_newton_iteration_counts(5, 40);
        h.update_newton_iteration_counts(4, 40);
        assert_eq!((h.total, h.iterations, h.limit), (9, 4, 40));
        h.iterations = 5;
        let q = 35.0 / 39.0;
        assert_eq!(h.increased_step().to_bits(), ((0.35 * q * q + 1.0) * 0.5_f64).to_bits());
        assert!(0.5 + h.increased_step() > 1.0);
        h.h = 0.03125;
        assert!(!h.may_continue());
    }

    /// An angle within π of t stays. An angle farther than π moves by 2π toward t until it is within π, and a NaN
    /// stays.
    #[test]
    fn the_angle_wrap_moves_by_full_turns_toward_the_solved_value() {
        assert_eq!(wrap_angle(0.5, 3.0), 3.0);
        assert_eq!(wrap_angle(0.0, PI), PI);
        assert_eq!(wrap_angle(0.0, 7.0).to_bits(), (7.0 - TAU).to_bits());
        assert_eq!(wrap_angle(0.0, -15.0).to_bits(), (-15.0 + TAU + TAU).to_bits());
        assert!(wrap_angle(0.0, f64::NAN).is_nan());
    }
}
