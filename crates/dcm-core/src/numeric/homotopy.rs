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

use super::cache::{RESTORE_DETAIL_0, StateCache};
use super::identity::then_offset_2;
use super::newton::{NewtonParameters, SOLVED_LOOSE, SOLVED_TIGHT};
use super::subdiagram::Subdiagram;
use crate::construct::circle_centre::then_offset_1;
use crate::model::arena::Id;
use crate::model::transform::Transform2d;
use crate::system::nodes::{GNode, VNode};
use crate::system::{Partition, System};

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

    /// `init_unsatisfied_dimensions(M)` (0xaa2370): each v record of a d node or an r node that is not renormalised
    /// (slot 82), of a type of [`DEFORMABLE`], whose measure m (slot 93, `measure_dimension(&m, true, …)`) is not at
    /// its solved value t (slot 95). O(m) in the v records.
    ///
    /// For a type other than an ANGLE: with `t·m ≥ 0`, the record is unsatisfied if `L ≤ |t − m|`. With a different
    /// sign, only a DISTANCE with `half_space_set` or the type 43 with `dd_alignment_set` goes on. The stack gives
    /// the reverse order of the records, and the second loop measures each record again.
    ///
    /// Slot 82 of a plain r node (0x93dd40) gives 0, and slot 93 of an r node is its slot 92
    /// (`DCM2_r_node::measured_value`, [`Self::removed_measured_value`]).
    ///
    /// # Panics
    ///
    /// For a d node of a type of [`DEFORMABLE`]: `measure_dimension` with a2 = `true` calls `DCM2_dm_distance` with
    /// the correction of the points. For an r node with a measure that fails.
    #[must_use]
    pub fn homotopy_dimensions(&self, s: &Subdiagram) -> Vec<(VNode, f64, f64)> {
        let linear = self.globals.resolutions.linear;
        let mut stack = Vec::new();
        for record in &s.v {
            let v = record.node;
            let n = match v {
                VNode::R(n) => n,
                VNode::D(d) => {
                    let renormalised = self.split_nodes.renormalised.contains_key(&d);
                    assert!(
                        renormalised || !DEFORMABLE.contains(&self.d_nodes[d].kind.0),
                        "measure_dimension (0x415ac0) of a d node with a2 in init_unsatisfied_dimensions (0xaa2370) \
                         comes with task N.7 (part h)"
                    );
                    continue;
                }
            };
            let kind = self.r_nodes[n].kind.0;
            if !DEFORMABLE.contains(&kind) {
                continue;
            }
            assert!(
                kind != 1,
                "the ANGLE r node of init_unsatisfied_dimensions (0xaa2370) comes with task N.7 (part h)"
            );
            let target = self.r_solved_value(n);
            let start = self
                .removed_measured_value(v)
                .expect("the measure of an r node in init_unsatisfied_dimensions (0xaa2370) succeeds");
            // `comisd 0.0, t·m` with `jbe`: a NaN product goes on to the test of the sign.
            if target * start >= 0.0 {
                if linear <= (target - start).abs() {
                    stack.push(v);
                }
                continue;
            }
            assert!(
                !matches!(kind, 0 | 43),
                "half_space_set and dd_alignment_set of init_unsatisfied_dimensions (0xaa2370) come with task N.7 \
                 (part h)"
            );
        }
        stack
            .into_iter()
            .rev()
            .map(|v| {
                let VNode::R(n) = v else {
                    unreachable!("the stack has only r nodes")
                };
                let target = self.r_solved_value(n);
                let start = self
                    .removed_measured_value(v)
                    .expect("the measure of an r node in init_unsatisfied_dimensions (0xaa2370) succeeds");
                (v, target, start)
            })
            .collect()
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
    /// The statistics of the g2 globals (`private_increment` and `private_set_worst`) are not in the port.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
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
        let mut h = self.new_homotopy(s);
        if h.is_identity() {
            return 0;
        }
        self.deform_homotopy(&h);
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
            h.solves += 1;
            h.update_newton_iteration_counts(result.iterations, result.limit);
            h.succeeded = matches!(status, SOLVED_LOOSE | SOLVED_TIGHT);
            self.homotopy_next(&mut h, s);
        }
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
}
