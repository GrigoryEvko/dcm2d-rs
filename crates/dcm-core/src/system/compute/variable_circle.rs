//! The compute of a variable circle with all its freedoms in two bonds (task G.7, part d): the branch of
//! `DCM2_g_g_g_compute` (0x5619a0) at 0x561d99, `var_circ_compute` (0x561180), and `DCM2_circle_centre_radius`
//! (0x2e43d0).
//!
//! A circle with no radius dimension has three freedoms. A CONCENTRIC bond (two rows) and a bond of one row hold all
//! of them. Then the compute moves the circle to the CONCENTRIC partner, and the second bond gives the radius
//! (`DCM2_t_c_cp_1d`, [`t_c_cp_1d`]).
//!
//! Two bonds with fewer rows give `DCM2_variable_circle_set_g_g_compute` (0x2fc8a0).

use dcm_frustum::app::Application;

use super::{half_space, not_ported};
use crate::construct::bond::{BondData, RADIUS_TYPE_BITS, flags};
use crate::construct::circle_centre::{measures_ok, t_c_cp_1d, valid_radius};
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::PointTolerances;
use crate::measure::dimension_points::dm_measures_ok_with_points;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::dynamic_root::{LOOP_PARAMETRIC_REVERSAL, dimension_root_changed};
use crate::system::nodes::{Bond, GNode};

/// The option "strict chirality" (`DCM_OP_CHIRALITY_STRICT`): `DCM2_circle_centre_radius` reads it.
const CHIRALITY_STRICT: i32 = 10150;

/// The type 15 of a partner, for which the compute applies no propagation transform.
const NO_PROPAGATION_KIND: GeometryKind = GeometryKind(15);

/// The alias of a curve partner (`gm_alias_f`).
const CURVE: GeometryKind = GeometryKind(3);

impl<F: Application> System<F> {
    /// Move a variable circle `g` with two bonds that do not hold all its freedoms:
    /// `DCM2_variable_circle_set_g_g_compute(g, h1, h2, root, prop, T, null)` (0x2fc8a0). The construction writes T,
    /// and the caller applies it. O(n) in the bonds of the node, plus the construction.
    ///
    /// 1. The solver `(2, geometry of g)` (0x58a920) has +1656 = 0, +1657 = 1, the internal freedoms 3, and the root
    ///    `root` at +1644. Each bond comes from the loader with the node `g` and the value
    ///    ([`Self::load_into_bond_with_node`]). The original does not test the result of the loader.
    /// 2. Two bonds to the centre (+129), or two curve partners, go to `DCM2_rigid_set_g_g_compute`.
    /// 3. The status of the values is the worse `value_t_status` (d node slot 96) of the two d nodes: `Exact` for a
    ///    d node with no value node.
    /// 4. A copy of the circle becomes the geometry that moves of the two bonds. With `prop` and no partner of the
    ///    type 15: P is the propagation transform ([`Self::set_propagation_transform`]). P goes onto T, and P moves
    ///    the copy.
    /// 5. `process_t_value` of each bond reads the t node of its pair (+64, then +80). The port has no t node, thus it
    ///    does nothing.
    /// 6. Each bond gets the root `circle_root(1)` of its d node (+244) at +44, then `compute(T)` runs. A failure
    ///    with no bond to the centre goes to `DCM2_invert_circle` and a second try.
    /// 7. A d node with the dimension flag 0x1000 loses it, and `DCM2_dynamic_root_update` runs (no measured call).
    /// 8. After a success, T moves a copy of the circle. A copy with a radius that is not valid gives `Failed`. Each
    ///    bond with no bond to the centre needs `dm_measures_ok` of the moved copy and the partner, with the root
    ///    (+44) and the order byte (+40) of the bond ([`dm_measures_ok_with_points`], with L, the linear accuracy, and
    ///    the byte +136 of the globals). Else the result is `Failed`.
    /// 9. The result is the worse of the status of the compute and the status of step 3.
    ///
    /// Measured with `gdb` in `x2_comsol_circles` (six calls from `DCM2_g_g_g_compute`, the first at the abort 4343):
    /// the root 1, `prop`, no star set, no bond to the centre, the roots 79 and 70, one row in each bond, the compute
    /// status 2 through `variable_circle_compute_from_two` and `DCM2_t_c_pl`, and two calls of `dm_measures_ok`.
    ///
    /// # Panics
    ///
    /// For the steps that no scenario reaches (task G.7): step 2, one bond to the centre, the inversion of step 6, the
    /// flag 0x1000 of step 7, the two failures of step 8, and "use best code" for the copy. Also as the loader and the
    /// construction.
    pub fn variable_circle_set_g_g_compute(
        &mut self,
        g: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        root: i32,
        prop: bool,
        t: &mut Transform2d,
    ) -> TStatus {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let (mut b1, _) = self.load_into_bond_with_node(h1, g, true);
        let (mut b2, _) = self.load_into_bond_with_node(h2, g, true);
        if (b1.to_centre && b2.to_centre) || (b1.gm_alias_f() == CURVE && b2.gm_alias_f() == CURVE) {
            not_ported(
                "DCM2_rigid_set_g_g_compute of DCM2_variable_circle_set_g_g_compute",
                0x2f_ce50,
                "G.7",
            );
        }
        if b1.to_centre || b2.to_centre {
            not_ported(
                "one bond to the centre in DCM2_variable_circle_set_g_g_compute",
                0x2f_c9a2,
                "G.7",
            );
        }
        let st = TStatus::Exact.worse(TStatus::Exact);
        assert!(
            !self.globals.use_best_code,
            "the copy of DCM2_variable_circle_set_g_g_compute (0x2fc9ff) with use best code is not ported"
        );
        let circle = BondGeometry {
            copy: true,
            ..b1.moving.expect("a loaded bond has the geometry of its node")
        };
        b1.load_geom(circle, false);
        b2.load_geom(circle, false);
        let (p1, p2) = (self.partner(h1), self.partner(h2));
        if prop && self.geometry(p1).kind != NO_PROPAGATION_KIND && self.geometry(p2).kind != NO_PROPAGATION_KIND {
            let mut p = Transform2d::IDENTITY;
            self.set_propagation_transform(&mut p, h1, h2);
            let view = *b1.view();
            p.compose_onto(t, view.angular, view.epsilon, false);
            for b in [&mut b1, &mut b2] {
                if let Some(m) = b.moving.as_mut() {
                    m.apply_transform(&p, &view);
                }
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        solver.root = root;
        solver.bonds[0].root_argument = self.d_nodes[d1].circle_roots[1];
        solver.bonds[1].root_argument = self.d_nodes[d2].circle_roots[1];
        let r = solver.compute(t);
        if r == TStatus::Failed {
            not_ported(
                "DCM2_invert_circle after a failed compute in DCM2_variable_circle_set_g_g_compute",
                0x2f_cc5a,
                "G.7",
            );
        }
        // `DCM2_dynamic_root_update` changes the dimension data before the measures. No scenario sets the flag here.
        let flagged = solver.bonds.iter().zip([d1, d2]).any(|(b, d)| {
            let copy = b.dimension.map_or(0, |data| data.flags);
            (copy | self.d_nodes[d].data.flags) & flags::RADIUS_INVERTS_ALIGNMENT != 0
        });
        if flagged {
            not_ported(
                "DCM2_dynamic_root_update for the flag 0x1000 in DCM2_variable_circle_set_g_g_compute",
                0x2f_ce99,
                "G.7",
            );
        }
        let view = *solver.bonds[0].view();
        let mut moved = self.bond_geometry(g);
        moved.apply_transform(t, &view);
        let linear = solver.bonds[0].globals.linear;
        // The original gives `Failed` for a radius that is not valid (0x2fd0c5) and for a measure that does not agree
        // (0x2fd05a and 0x2fd09c). No scenario reaches these branches.
        if moved.type_bit() & RADIUS_TYPE_BITS != 0 && !valid_radius(moved.radius(&view), linear) {
            not_ported(
                "a moved circle with a radius that is not valid in DCM2_variable_circle_set_g_g_compute",
                0x2f_d0c5,
                "G.7",
            );
        }
        for b in &solver.bonds {
            let data = b.dimension.expect("a bond of a d node has dimension data");
            let resolutions = (b.globals.linear, b.globals.angular);
            let points = PointTolerances {
                linear: b.globals.linear,
                accuracy: b.globals.accuracy,
                prepare_undone: self.globals.prepare_undone,
                circle_help_points: b.globals.circle_help_points,
            };
            if !dm_measures_ok_with_points(
                &moved,
                b.fixed(),
                &data,
                b.root_argument,
                b.order,
                false,
                false,
                &view,
                resolutions,
                Some(points),
            ) {
                not_ported(
                    "a measure that does not agree after DCM2_variable_circle_set_g_g_compute",
                    0x2f_d05a,
                    "G.7",
                );
            }
        }
        r.worse(st)
    }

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
    /// 4. With the option "strict chirality" (10150), for a DISTANCE (0) or a TANGENT (7) (the type +92):
    ///    [`dimension_root_changed`]`(g1, g2, dd, 1)` of the bond geometries, with g1 the geometry that moves (+0) and
    ///    g2 the fixed partner (+8) if the order byte (+40) is set, else the reverse. A changed root that slot 30 of the
    ///    dimension data (`root_changed_due_to_loop_parametric_edge_reversal`, 0x81fd80) does not explain gives
    ///    `FAILED`.
    /// 5. Else the result of step 1 (`EXACT`).
    ///
    /// # Panics
    ///
    /// For the panics of [`t_c_cp_1d`], [`measures_ok`], and [`dimension_root_changed`].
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
            let moving = b
                .moving
                .expect("the bond of DCM2_circle_centre_radius has the moved circle (+0)");
            let fixed = b
                .fixed
                .expect("the bond of DCM2_circle_centre_radius has a fixed partner (+8)");
            let (g1, g2) = if b.order { (moving, fixed) } else { (fixed, moving) };
            let data = b
                .dimension
                .expect("the bond of DCM2_circle_centre_radius has its dimension data (+16)");
            if dimension_root_changed(&g1, &g2, &data, 1, self.bond_globals()) && !LOOP_PARAMETRIC_REVERSAL {
                return TStatus::Failed;
            }
        }
        r
    }
}
