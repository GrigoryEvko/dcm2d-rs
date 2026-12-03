//! The compute of the star of a MIDPOINT (task B.4, part d): the compute of the star g node and the propagation
//! transform of a node with a bond to the star.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::transform::{Scale, Transform2d};
use crate::system::System;
use crate::system::nodes::GNode;

/// `DCM2_transform_2d::am_i_translation_only(E, &v)` (0xb1a480): v is the translation (+40). The result is `true` if
/// `E > |s|` (`comisd` with `ja` at 0x1a49d, thus a NaN gives `false`), the scale (+16) is the identity, and
/// `c > 0.0`. O(1).
///
/// # Panics
///
/// For a scale that is not the identity: slot 17 of the scale object is not ported (task B.4).
#[must_use]
pub fn am_i_translation_only(t: &Transform2d, e: f64) -> (bool, Vec2) {
    let v = Vec2::new(t.tx, t.ty);
    if crate::branch::jbe(e, t.s.abs()) {
        return (false, v);
    }
    assert!(
        matches!(t.scale, Scale::Identity),
        "slot 17 of the scale in DCM2_transform_2d::am_i_translation_only (0xb1a480) comes with task B.4"
    );
    (t.c > 0.0, v)
}

impl<F: Application> System<F> {
    /// `DCM2_star_node::compute(args)` (slot 185, 0x9ccd40). The result is `true`. O(n) in the bonds of the star.
    ///
    /// 1. Slot 186 (`restore_graph`) of the star.
    /// 2. For each active bond of the star, from the head: `set_worst_t_status` of the star with the t status of the
    ///    g node of the partner bond.
    pub fn star_compute(&mut self, star: Id<GNode>) -> bool {
        self.restore_graph(star);
        let active = self.active_bonds(star);
        for h in active {
            let t = self.t_status(self.other_node(h));
            self.set_worst_t_status(star, t);
        }
        true
    }

    /// `midpoint_propagation_transform(centre, a, b, c, T)` (0x2f8ad0) with `centre` = `true`: the propagation
    /// transform of the centre g3 from the two ends. `DCM2_rigid_set_g_compute` (0x2fa020) calls it for a bond of
    /// the type 48 with a = the partner (+8, gact), b = the copy of the geometry that moves (+0), and c = the third end
    /// (+48, goth). O(1).
    ///
    /// 1. T1 and T2 come from `transform_for_propagation_onto` (0x5bca70) of gact and of goth onto b. b is a
    ///    `DCM2_copy_geometry` with bit 0 of the byte +372 set (measured in `b4_midpoint_points`), thus T1 and T2 are
    ///    copies of slot S(state) of gact and of goth, also in the states that compose with slot 1.
    /// 2. If T1 and T2 are the identity (`am_i_identity(E, Lg)`), T does not change.
    /// 3. If one of the two is the identity: P is T1 if T1 is not the identity, else T2. If P is only a translation v
    ///    ([`am_i_translation_only`]), T gets the translation `0.5·v` (`then_translate`). Else T becomes a copy of P.
    /// 4. Else: `set_average(T1, T2)`, with the tolerances of `set_propagation_transform`.
    ///
    /// # Panics
    ///
    /// For the panics of [`am_i_translation_only`].
    pub fn midpoint_propagation_transform(&self, star: Id<GNode>, t: &mut Transform2d) {
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let slot = self.globals.apply_state.slot();
        let (mut t1, mut t2) = (Transform2d::IDENTITY, Transform2d::IDENTITY);
        t1.copy_from(&self.geometry(gact).slots.slots[slot]);
        t2.copy_from(&self.geometry(goth).slots.slots[slot]);
        self.midpoint_centre_transform(&t1, &t2, t);
    }

    /// The steps 2 to 4 of `midpoint_propagation_transform(true, a, b, c, T)` (0x2f8ad0) with the two transforms
    /// T1 (of a onto b) and T2 (of c onto b): refer to [`Self::midpoint_propagation_transform`]. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`am_i_translation_only`].
    pub fn midpoint_centre_transform(&self, t1: &Transform2d, t2: &Transform2d, t: &mut Transform2d) {
        let r = self.globals.resolutions;
        let lg = self.globals.linear_accuracy;
        let (id1, id2) = (t1.am_i_identity(r.relative, lg), t2.am_i_identity(r.relative, lg));
        if id1 && id2 {
            return;
        }
        if id1 || id2 {
            let p = if id1 { t2 } else { t1 };
            let (only, v) = am_i_translation_only(p, r.relative);
            if only {
                t.then_translate(Vec2::new(0.5 * v.x, 0.5 * v.y));
            } else {
                t.copy_from(p);
            }
            return;
        }
        t.set_average(t1, t2, r.linear, r.relative, lg);
    }

    /// `midpoint_propagation_transform(false, a, b, c, T)` (0x2f8ad0) for an end `a` of a midpoint star with the
    /// centre b and the other end c, with M the transform of b onto a and O the transform of c onto a
    /// (`DCM2_geometry::transform_for_propagation_onto`). O(1).
    ///
    /// 1. T becomes a copy of M (`operator=`), then `M ∘ T` (`DCM2_transform_2d::apply(M, T, A, E, false)`, with the
    ///    angular resolution A and the relative resolution E of the g2 globals of a).
    /// 2. M becomes the inverse of O (`set_inverse(O, E)`, which reads M), then T becomes `M ∘ T`.
    ///
    /// Thus the end moves by the transform of the centre two times, and back by the transform of the other end.
    pub fn midpoint_end_transform(&self, m: &Transform2d, o: &Transform2d, t: &mut Transform2d) {
        let r = self.globals.resolutions;
        let mut m = *m;
        t.copy_from(&m);
        m.compose_onto(t, r.angular, r.relative, false);
        m.set_inverse(o, r.relative);
        m.compose_onto(t, r.angular, r.relative, false);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_translation_is_only_a_translation_and_a_turn_is_not() {
        let mut t = Transform2d::IDENTITY;
        t.then_translate(Vec2::new(2.0, -1.0));
        assert_eq!(am_i_translation_only(&t, 1.0e-10), (true, Vec2::new(2.0, -1.0)));
        t.s = 0.5;
        assert!(!am_i_translation_only(&t, 1.0e-10).0);
        t.s = f64::NAN;
        assert!(!am_i_translation_only(&t, 1.0e-10).0, "a NaN gives false");
    }

    #[test]
    fn the_centre_moves_by_half_of_the_translation_of_one_end() {
        let (mut s, g, d) = super::super::tests::midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let mut move_g2 = Transform2d::IDENTITY;
        move_g2.then_translate(Vec2::new(2.0, 4.0));
        s.gm_transform(g[1], &move_g2);
        let mut t = Transform2d::IDENTITY;
        s.midpoint_propagation_transform(star, &mut t);
        assert_eq!((t.tx, t.ty, t.c, t.s), (1.0, 2.0, 1.0, 0.0));
    }

    /// The end moves by two times the translation of the centre, and back by the translation of the other end.
    #[test]
    fn an_end_moves_by_two_times_the_centre_less_the_other_end() {
        let (s, ..) = super::super::tests::midpoint();
        let (mut m, mut o) = (Transform2d::IDENTITY, Transform2d::IDENTITY);
        m.then_translate(Vec2::new(1.0, 2.0));
        o.then_translate(Vec2::new(0.5, -1.0));
        let mut t = Transform2d::IDENTITY;
        s.midpoint_end_transform(&m, &o, &mut t);
        assert_eq!((t.tx, t.ty, t.c, t.s), (1.5, 5.0, 1.0, 0.0));
    }

    #[test]
    fn the_star_compute_takes_the_worst_t_status_of_the_ends() {
        let (mut s, _, d) = super::super::tests::midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        assert!(s.star_compute(star));
        assert_eq!(s.t_status(star), crate::model::status::TStatus::Exact);
    }
}
