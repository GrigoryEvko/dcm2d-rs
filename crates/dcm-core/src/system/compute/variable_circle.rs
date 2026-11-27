//! The compute of a variable circle with all its freedoms in two bonds (task G.7, part d): the branch of
//! `DCM2_g_g_g_compute` (0x5619a0) at 0x561d99, `var_circ_compute` (0x561180), and `DCM2_circle_centre_radius`
//! (0x2e43d0).
//!
//! A circle with no radius dimension has three freedoms. A CONCENTRIC bond (two rows) and a bond of one row hold all
//! of them. Then the compute moves the circle to the CONCENTRIC partner, and the second bond gives the radius
//! (`DCM2_t_c_cp_1d`, [`t_c_cp_1d`]).

use dcm_frustum::app::Application;

use super::{half_space, not_ported};
use crate::construct::bond::BondData;
use crate::construct::circle_centre::{measures_ok, t_c_cp_1d};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The option "strict chirality" (`DCM_OP_CHIRALITY_STRICT`): `DCM2_circle_centre_radius` reads it.
const CHIRALITY_STRICT: i32 = 10150;

impl<F: Application> System<F> {
    /// The branch of `DCM2_g_g_g_compute(h1, h2, prop, b)` (0x5619a0, from 0x561d99) for a variable circle `n` whose
    /// two bonds have all its freedoms. O(n) in the bonds of the node.
    ///
    /// 1. With `prop`: T1 and T2 are `transform_for_propagation_onto` of the partners of h1 and h2 onto `n`. Their
    ///    average (`set_average` with L, E, and Lg) moves the circle (`DCM2_gm_transform`). The propagation transform
    ///    of a support (`support_propagation_transform`) is not used here.
    /// 2. If h1 is a CONCENTRIC (+236 = 2) and h2 is not to the centre: [`Self::var_circ_compute`]`(h1, h2)`.
    /// 3. Else if h2 is a CONCENTRIC and h1 is not to the centre: [`Self::var_circ_compute`]`(h2, h1)`.
    /// 4. Else the result is `FAILED`.
    ///
    /// The caller applies no transform after this branch.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::transform_for_propagation_onto`] and [`Self::var_circ_compute`].
    pub(super) fn variable_circle_g_g_g_compute(
        &mut self,
        n: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        prop: bool,
    ) -> TStatus {
        if prop {
            let (mut t1, mut t2) = (Transform2d::IDENTITY, Transform2d::IDENTITY);
            self.transform_for_propagation_onto(self.partner(h1), n, &mut t1);
            self.transform_for_propagation_onto(self.partner(h2), n, &mut t2);
            let r = self.globals.resolutions;
            let mut average = Transform2d::IDENTITY;
            average.set_average(&t1, &t2, r.linear, r.relative, self.globals.linear_accuracy);
            self.gm_transform(n, &average);
        }
        let concentric = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::CONCENTRIC;
        if concentric(self, h1) && !self.to_circle_centre(h2) {
            self.var_circ_compute(h1, h2)
        } else if concentric(self, h2) && !self.to_circle_centre(h1) {
            self.var_circ_compute(h2, h1)
        } else {
            TStatus::Failed
        }
    }

    /// `var_circ_compute(h1, h2)` (0x561180): the circle of the CONCENTRIC bond `h1` from its partner and the second
    /// bond `h2`. O(1).
    ///
    /// 1. The loader of the d node of `h2` with a null node and no value (d node slot 326 with `(h2, null, false)`).
    /// 2. `set_half_space` writes the half spaces of the dimension data (slot 40, +92 and +96) to the bond (+112 and
    ///    +116).
    /// 3. The value of the bond (+64) becomes `DCM2_d_node::solved_value` (d node slot 95).
    /// 4. [`Self::circle_centre_radius`] with the partner of `h1` as the centre.
    ///
    /// # Panics
    ///
    /// For an internal equal distance (d node slot 156), and for a result `FAILED`: the flips of the circle roots
    /// (`DCM2_dm_comp_is_ambiguous`, `DCM2_dynamic_root_update`) and `DCM2_invert_circle` come with task G.7. Also
    /// for the panics of [`Self::load_into_bond`] and [`Self::circle_centre_radius`].
    pub(super) fn var_circ_compute(&mut self, h1: Id<Bond>, h2: Id<Bond>) -> TStatus {
        let d = self.bonds[h2].d_node;
        // `circle_centre_radius` moves the circle while it keeps the bond, thus the bond borrows no spline.
        let mut b = self
            .load_into_bond(h2, false)
            .0
            .detached("var_circ_compute", 0x56_1180, "B.3");
        let hs = self.d_nodes[self.original_data_owner(d)].data.half_spaces;
        b.half_spaces = [half_space(hs[0]), half_space(hs[1])];
        if self.an_internal_equal_distance(d) {
            not_ported(
                "slot 156 of an internal equal distance in var_circ_compute",
                0x56_1208,
                "G.7",
            );
        }
        b.value = self.solved_value(d);
        let centre = self.partner(h1);
        let r = self.circle_centre_radius(centre, h2, &mut b);
        if r == TStatus::Failed {
            not_ported(
                "the root flips and DCM2_invert_circle of var_circ_compute",
                0x56_1288,
                "G.7",
            );
        }
        r
    }

    /// `DCM2_circle_centre_radius(centre, b)` (0x2e43d0) for the bond `b` of `h`: move the circle of `h` to the
    /// geometry of the node `centre`. O(1).
    ///
    /// 1. [`t_c_cp_1d`] writes T into an identity transform. `FAILED` gives `FAILED`.
    /// 2. `DCM2_gm_transform(T, circle)` moves the circle of the node. The bond then reads the moved circle.
    /// 3. [`measures_ok`]`(b, true)`: `false` gives `FAILED`.
    /// 4. The option "strict chirality" (10150) tests the root of a TANGENT or a DISTANCE. Else the result is `EXACT`.
    ///
    /// # Panics
    ///
    /// With the option 10150 for a DISTANCE (0) or a TANGENT (7): `DCM2_dimension_root_changed` and slot 30 of the
    /// dimension data come with task G.7. Also for the panics of [`t_c_cp_1d`] and [`measures_ok`].
    pub(super) fn circle_centre_radius(
        &mut self,
        centre: Id<GNode>,
        h: Id<Bond>,
        b: &mut BondData<'static>,
    ) -> TStatus {
        let n = self.bonds[h].g_node;
        let mut t = Transform2d::IDENTITY;
        let r = t_c_cp_1d(&self.bond_geometry(centre), centre == self.partner(h), b, &mut t);
        if r == TStatus::Failed {
            return r;
        }
        self.gm_transform(n, &t);
        b.moving = Some(
            self.bond_geometry(n)
                .detached("DCM2_circle_centre_radius", 0x2e_43d0, "B.3"),
        );
        if !measures_ok(b, true) {
            return TStatus::Failed;
        }
        if self.globals.options.flag(CHIRALITY_STRICT) && matches!(b.kind.0, 0 | 7) {
            not_ported(
                "the strict chirality (option 10150) of DCM2_circle_centre_radius",
                0x2e_4505,
                "G.7",
            );
        }
        r
    }
}
