//! The compute of a variable circle with all its freedoms in two bonds (task G.7, part d): the branch of
//! `DCM2_g_g_g_compute` (0x5619a0) at 0x561d99, `var_circ_compute` (0x561180), and `DCM2_circle_centre_radius`
//! (0x2e43d0).
//!
//! A circle with no radius dimension has three freedoms. A CONCENTRIC bond (two rows) and a bond of one row hold all
//! of them. Then the compute moves the circle to the CONCENTRIC partner, and the second bond gives the radius
//! (`DCM2_t_c_cp_1d`, [`t_c_cp_1d_with`]).
//!
//! Two bonds with fewer rows give `DCM2_variable_circle_set_g_g_compute` (0x2fc8a0).

use dcm_frustum::app::Application;

use super::{half_space, not_ported};
use crate::construct::bond::{BondData, RADIUS_TYPE_BITS, flags};
use crate::construct::circle_centre::{measures_ok, t_c_cp_1d_with, valid_radius_with};
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::construct::geometry::BondGeometry;
use crate::measure::correct_points::PointTolerances;
use crate::measure::dimension_points::dm_measures_ok_with_points;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::dynamic_root::{LOOP_PARAMETRIC_REVERSAL, dimension_root_changed};
use crate::system::nodes::{Bond, DNode, GNode};

/// The option "strict chirality" (`DCM_OP_CHIRALITY_STRICT`): `DCM2_circle_centre_radius` reads it.
const CHIRALITY_STRICT: i32 = 10150;

/// The flag 0x4000 of the dimension data (+120) that `var_circ_compute` (0x561180) changes for the first retry: the
/// next `DCM2_dynamic_root_update` flips the circle root of the first end.
const FLIP_FIRST_CIRCLE: u32 = 0x4000;

/// The flag 0x8000 of the dimension data (+120) that `var_circ_compute` (0x561180) changes for the second retry: the
/// next `DCM2_dynamic_root_update` flips the circle root of the second end.
const FLIP_SECOND_CIRCLE: u32 = 0x8000;

/// The type 15 of a partner, for which the compute applies no propagation transform.
const NO_PROPAGATION_KIND: GeometryKind = GeometryKind(15);

/// The alias of a curve partner (`gm_alias_f`).
const CURVE: GeometryKind = GeometryKind(3);

/// The flag 0x100000 of a g node (+488): `DCM2_variable_circle_set_g_g_g_compute` sets it after a failure when
/// geometry slot 60 gave `DCM_ALLOW_CIRCLE_INVERSION_OFF_STRICT` (the solver byte +1691).
const G_STRICT_INVERSION: u32 = 0x10_0000;

impl<F: Application> System<F> {
    /// Move a variable circle `g` with two bonds that do not hold all its freedoms:
    /// `DCM2_variable_circle_set_g_g_compute(g, h1, h2, root, prop, T, null)` (0x2fc8a0). The construction writes T,
    /// and the caller applies it. O(n) in the bonds of the node, plus the construction.
    ///
    /// 1. The solver `(2, geometry of g)` (0x58a920) has +1656 = 0, +1657 = 1, the internal freedoms 3, and the root
    ///    `root` at +1644. Each bond comes from the loader with the node `g` and the value
    ///    ([`Self::load_into_bond_with_node`]). The original does not test the result of the loader. The port does the
    ///    writes of the two loaders first ([`Self::load_into_bond_writes`]), then the two loads.
    /// 2. Two bonds to the centre (+129), or two curve partners, go to `DCM2_rigid_set_g_g_compute(h1, h2, root,
    ///    prop, false, T)` ([`Self::rigid_set_g_g_compute`]).
    /// 3. The status of the values is the worse `value_t_status` (d node slot 96) of the two d nodes: `Exact` for a
    ///    d node with no value node.
    /// 4. A copy of the geometry of `g` becomes the geometry that moves of the two bonds. In a localising solve
    ///    (`solving_mode_localising` of the partition of `g`), a bond to the centre keeps the geometry of the loader.
    ///    With `prop` and no partner of the type 15: P is the propagation transform
    ///    ([`Self::set_propagation_transform`]). P goes onto T, and P moves the copy.
    /// 5. `process_t_value` of each bond reads the t node of its pair (+64, then +80). The port has no t node, thus it
    ///    does nothing.
    /// 6. Each bond gets the root `circle_root(1)` of its d node (+244) at +44, then `compute(T)` runs. A failure
    ///    with no bond to the centre goes to `DCM2_invert_circle` ([`Self::invert_circle`]) and a second try.
    /// 7. A d node with the dimension flag 0x1000 loses it, and `DCM2_dynamic_root_update` runs.
    /// 8. A failure gives `Failed`. Else the tests of [`Self::variable_circle_checks`].
    /// 9. The result is the worse of the status of the compute and the status of step 3.
    ///
    /// Measured with `gdb` in `x2_comsol_circles` (six calls from `DCM2_g_g_g_compute`, the first at the abort 4343):
    /// the root 1, `prop`, no star set, no bond to the centre, the roots 79 and 70, one row in each bond, the compute
    /// status 2 through `variable_circle_compute_from_two` and `DCM2_t_c_pl`, and two calls of `dm_measures_ok`.
    ///
    /// # Panics
    ///
    /// For the inversion of step 6 ([`Self::invert_circle`]) and "use best code" for the copy. Also as the loader, the
    /// construction, and the detach of the bonds for the flag 0x1000 (a spline partner, task B.3).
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
        let writes = [h1, h2].map(|x| self.load_into_bond_writes(x, true));
        let (b1, _) = self.load_written_into_bond_with_node(h1, g, true, &writes[0]);
        let (b2, _) = self.load_written_into_bond_with_node(h2, g, true, &writes[1]);
        let centre = [b1.to_centre, b2.to_centre];
        if (centre[0] && centre[1]) || (b1.gm_alias_f() == CURVE && b2.gm_alias_f() == CURVE) {
            return self.rigid_set_g_g_compute(h1, h2, root, prop, false, t);
        }
        let localising = self.solving_mode_localising(self.partition_of(g));
        let st = TStatus::Exact.worse(TStatus::Exact);
        assert!(
            !self.globals.use_best_code,
            "the copy of DCM2_variable_circle_set_g_g_compute (0x2fc9ff) with use best code is not ported"
        );
        // A localising solve gives the copy only to the bond that does not go to the centre: the other bond keeps the
        // geometry of the loader.
        let copied = if localising {
            [!centre[0], !centre[1]]
        } else {
            [true, true]
        };
        let circle = BondGeometry {
            copy: true,
            ..self.bond_geometry(g)
        };
        let mut bonds = [b1, b2];
        for (b, &c) in bonds.iter_mut().zip(&copied) {
            if c {
                b.load_geom(circle, false);
            }
        }
        let (p1, p2) = (self.partner(h1), self.partner(h2));
        if prop && self.geometry(p1).kind != NO_PROPAGATION_KIND && self.geometry(p2).kind != NO_PROPAGATION_KIND {
            let mut p = Transform2d::IDENTITY;
            self.set_propagation_transform(&mut p, h1, h2);
            let view = *bonds[0].view();
            p.compose_onto(t, view.angular, view.epsilon, false);
            // `DCM2_gm_transform(P, copy)`: P moves the one copy, which the bonds with the copy share.
            for (b, &c) in bonds.iter_mut().zip(&copied) {
                if let (true, Some(m)) = (c, b.moving.as_mut()) {
                    m.apply_transform(&p, &view);
                }
            }
        }
        let mut solver = GeometrySolver::new(bonds.into());
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        solver.root = root;
        solver.bonds[0].root_argument = self.d_nodes[d1].circle_roots[1];
        solver.bonds[1].root_argument = self.d_nodes[d2].circle_roots[1];
        let r = solver.compute(t);
        let data = [solver.bonds[0].dimension, solver.bonds[1].dimension];
        let flag = |s: &Self, d| s.d_nodes[d].data.flags & flags::RADIUS_INVERTS_ALIGNMENT != 0;
        if r == TStatus::Failed && !centre[0] && !centre[1] {
            // The loop of two tries: `DCM2_invert_circle(g, false)` after the first failure. A circle that cannot
            // become inverted gives `Failed`. The port stops for the inversion, thus the second try does not occur.
            drop(solver);
            self.invert_circle(g, false);
            self.store_bond_help_parameters(h1, data[0]);
            self.store_bond_help_parameters(h2, data[1]);
            for d in [d1, d2] {
                self.root_update_after_flag_0x1000(d);
            }
            return TStatus::Failed;
        }
        let status = if flag(self, d1) || flag(self, d2) {
            // The bonds of the original point to the dimension data of the d nodes: the measures read the data after
            // `DCM2_dynamic_root_update`.
            let bonds: Vec<BondData<'static>> = std::mem::take(&mut solver.bonds)
                .into_iter()
                .map(|b| b.detached("DCM2_variable_circle_set_g_g_compute", 0x2f_c8a0, "B.3"))
                .collect();
            drop(solver);
            self.store_bond_help_parameters(h1, data[0]);
            self.store_bond_help_parameters(h2, data[1]);
            for d in [d1, d2] {
                self.root_update_after_flag_0x1000(d);
            }
            let data = [d1, d2].map(|d| Some(self.d_nodes[d].data));
            self.variable_circle_checks(&bonds, [h1, h2], centre, data, r, t)
        } else {
            let status = self.variable_circle_checks(&solver.bonds, [h1, h2], centre, data, r, t);
            drop(solver);
            self.store_bond_help_parameters(h1, data[0]);
            self.store_bond_help_parameters(h2, data[1]);
            status
        };
        if status == TStatus::Failed {
            return status;
        }
        status.worse(st)
    }

    /// The tests of `DCM2_variable_circle_set_g_g_compute` (0x2fc8a0) after the compute with the result `r` and the
    /// transform T, for the bonds of the solver and the dimension data `data` of the two d nodes. O(1).
    ///
    /// 1. The result `Failed` gives `Failed`.
    /// 2. T moves a copy of the geometry of the node of each bond (h +8, +24). A copy with a radius type bit (0x404)
    ///    and a radius that is not valid (`DCM2_g_misc::valid_radius` with L) gives `Failed`.
    /// 3. Each bond that does not go to the centre needs `dm_measures_ok` of its moved copy and its partner (+8), with
    ///    the root (+44) and the order byte (+40) of the bond ([`dm_measures_ok_with_points`], with L, the linear
    ///    accuracy, and the byte +136 of the globals). Else the result is `Failed`.
    ///
    /// # Panics
    ///
    /// For a bond with no dimension data, and as [`dm_measures_ok_with_points`].
    #[must_use]
    pub fn variable_circle_checks(
        &self,
        bonds: &[BondData<'_>],
        h: [Id<Bond>; 2],
        centre: [bool; 2],
        data: [Option<crate::model::dimension::DimensionData>; 2],
        r: TStatus,
        t: &Transform2d,
    ) -> TStatus {
        if r == TStatus::Failed {
            return r;
        }
        let view = *bonds[0].view();
        let moved = h.map(|h| {
            let mut m = self.bond_geometry(self.bonds[h].g_node);
            m.apply_transform(t, &view);
            m
        });
        for ((m, b), hh) in moved.iter().zip(bonds).zip(h) {
            // Slot 59 of the moved copy asks the original geometry of the node (`DCM2_copy_geometry::internal`).
            let g = self.bonds[hh].g_node;
            if m.type_bit() & RADIUS_TYPE_BITS != 0
                && !valid_radius_with(m.radius(&view), b.globals.linear, || self.allow_zero_radius(g))
            {
                return TStatus::Failed;
            }
        }
        for i in 0..2 {
            let b = &bonds[i];
            if centre[i] {
                continue;
            }
            let data = data[i].expect("a bond of a d node has dimension data");
            let points = PointTolerances {
                linear: b.globals.linear,
                accuracy: b.globals.accuracy,
                prepare_undone: self.globals.prepare_undone,
                circle_help_points: b.globals.circle_help_points,
            };
            if !dm_measures_ok_with_points(
                &moved[i],
                b.fixed(),
                &data,
                b.root_argument,
                b.order,
                false,
                false,
                &view,
                (b.globals.linear, b.globals.angular),
                Some(points),
            ) {
                return TStatus::Failed;
            }
        }
        r
    }

    /// Move a variable circle `g` with three bonds: `DCM2_variable_circle_set_g_g_g_compute(g, h1, h2, h3, root, prop,
    /// T, null)` (0x2fbad0). The construction writes T, and the caller applies it. O(1) plus the construction.
    ///
    /// 1. A third d node of the type 46 (`PARAMETER_VALUE`) goes to `var_circ_with_param_compute` (task B.3).
    /// 2. The solver `(3, geometry of g)` (+1656 = 0) gets the root `root` (+1644). Each bond comes from the loader with
    ///    the node `g` and the value ([`Self::load_into_bond_with_node`]). The port does the writes of the three
    ///    loaders first ([`Self::load_into_bond_writes`]: a renormalised d node or an internal equal distance), then
    ///    the three loads.
    /// 3. With the aliases (a0, a1, a2) of the partners: a curve (3) with a second alias that is not 0 goes to the
    ///    local subdiagram of `g` (task B.3).
    /// 4. The status of the values is the worse `value_t_status` (d node slot 96) of the three d nodes: `Exact` for a
    ///    d node with no value node. With no star set, the bonds keep the geometries of the loader.
    /// 5. Each bond gets the root `circle_root(1)` of its d node at +44, then `compute(T)` runs. A failure goes to
    ///    `DCM2_invert_circle` ([`Self::invert_circle`]) and a second try.
    /// 6. A d node with the dimension flag 0x1000 loses it, and `DCM2_dynamic_root_update` runs.
    /// 7. After a success, T moves a copy of the geometry of the node of each bond (h +8, +24). Each bond that does not
    ///    go to the centre (+129) needs `dm_measures_ok` of its moved copy and its partner, with the root (+44) and the
    ///    order byte (+40) of the bond. Else the result is `Failed`.
    /// 8. The result is the worse of the status of the compute and the status of step 4.
    ///
    /// # Panics
    ///
    /// For the steps 1 and 3 (task B.3), for the inversion of step 5, and as the loader and the construction.
    pub fn variable_circle_set_g_g_g_compute(
        &mut self,
        g: Id<GNode>,
        h: [Id<Bond>; 3],
        root: i32,
        prop: bool,
        t: &mut Transform2d,
    ) -> TStatus {
        let _ = prop;
        let d = h.map(|x| self.bonds[x].d_node);
        if self.d_nodes[d[2]].kind.0 == 46 {
            not_ported(
                "var_circ_with_param_compute of DCM2_variable_circle_set_g_g_g_compute",
                0x2f_bad0,
                "B.3",
            );
        }
        let writes = h.map(|x| self.load_into_bond_writes(x, true));
        let bonds: Vec<BondData<'_>> = (0..3)
            .map(|i| self.load_written_into_bond_with_node(h[i], g, true, &writes[i]).0)
            .collect();
        let alias = [0, 1, 2].map(|i| bonds[i].gm_alias_f().0);
        let curve = alias.iter().position(|&a| a == CURVE.0);
        if let Some(i) = curve {
            if alias.iter().enumerate().any(|(j, &a)| j != i && a != 0) {
                not_ported(
                    "the local subdiagram of DCM2_variable_circle_set_g_g_g_compute",
                    0x2f_bad0,
                    "B.3",
                );
            }
        }
        let st = TStatus::Exact.worse(TStatus::Exact).worse(TStatus::Exact);
        let centre = [0, 1, 2].map(|i| bonds[i].to_centre);
        let mut solver = GeometrySolver::new(bonds);
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        solver.root = root;
        for (b, &x) in solver.bonds.iter_mut().zip(&d) {
            b.root_argument = self.d_nodes[x].circle_roots[1];
        }
        solver.geometry_inversion = self.geometry(g).inversion_376;
        let (r, cache) = self.compute_answering(&mut solver, t, g);
        let (strict, through_infinity) = (solver.inversion_strict, solver.invert_through_infinity);
        let data = [0, 1, 2].map(|i| solver.bonds[i].dimension);
        let flagged = d
            .iter()
            .any(|&x| self.d_nodes[x].data.flags & flags::RADIUS_INVERTS_ALIGNMENT != 0);
        if r == TStatus::Failed || flagged {
            drop(solver);
            if let Some(word) = cache {
                self.geometry_mut(g).flags_372 = word;
            }
            if r == TStatus::Failed {
                // The loop of two tries: the byte +1691 of the solver sets the flag 0x100000 of g (+488), and the
                // byte +1689 is the argument of `DCM2_invert_circle`. A circle that can become inverted stops in
                // `invert_circle`, thus the port has no second try.
                if strict {
                    self.g_nodes[g].flags |= G_STRICT_INVERSION;
                }
                self.invert_circle(g, through_infinity);
            }
            for (&x, dimension) in h.iter().zip(data) {
                self.store_bond_help_parameters(x, dimension);
            }
            for x in d {
                self.root_update_after_flag_0x1000(x);
            }
            if r == TStatus::Failed {
                return r;
            }
            not_ported(
                "the measures after the flag 0x1000 in DCM2_variable_circle_set_g_g_g_compute",
                0x2f_bad0,
                "G.7",
            );
        }
        let view = *solver.bonds[0].view();
        for (i, &x) in h.iter().enumerate() {
            if centre[i] {
                continue;
            }
            let b = &solver.bonds[i];
            let mut moved = self.bond_geometry(self.bonds[x].g_node);
            moved.apply_transform(t, &view);
            let dimension = data[i].expect("a bond of a d node has dimension data");
            let points = PointTolerances {
                linear: b.globals.linear,
                accuracy: b.globals.accuracy,
                prepare_undone: self.globals.prepare_undone,
                circle_help_points: b.globals.circle_help_points,
            };
            let ok = dm_measures_ok_with_points(
                &moved,
                b.fixed(),
                &dimension,
                b.root_argument,
                b.order,
                false,
                false,
                &view,
                (b.globals.linear, b.globals.angular),
                Some(points),
            );
            if !ok {
                drop(solver);
                if let Some(word) = cache {
                    self.geometry_mut(g).flags_372 = word;
                }
                for (&x, dimension) in h.iter().zip(data) {
                    self.store_bond_help_parameters(x, dimension);
                }
                return TStatus::Failed;
            }
        }
        drop(solver);
        if let Some(word) = cache {
            self.geometry_mut(g).flags_372 = word;
        }
        for (&x, dimension) in h.iter().zip(data) {
            self.store_bond_help_parameters(x, dimension);
        }
        r.worse(st)
    }

    /// `DCM2_invert_circle(g, through_infinity)` (0x4614b0): `DCM2_geometry::can_be_inverted` (0x5bbb40) of the
    /// geometry of `g`. The result `false` changes nothing. O(1) plus one callback at most.
    ///
    /// After `can_be_inverted`, the original toggles the inversion flag and writes `through_infinity` with
    /// `set_inverted_through_infinity`.
    ///
    /// # Panics
    ///
    /// For a circle that can become inverted: `toggle_inversion_flag`, `set_inverted_through_infinity`, and
    /// `DCM2_dynamic_root_update` of the bonds come with task G.7.
    pub fn invert_circle(&mut self, g: Id<GNode>, through_infinity: bool) -> bool {
        let _ = through_infinity;
        if !self.can_be_inverted(g) {
            return false;
        }
        not_ported("toggle_inversion_flag of DCM2_invert_circle", 0x46_14b0, "G.7")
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
    /// 5. After `FAILED`, for each component k of 0 and 1 that `DCM2_dm_comp_is_ambiguous(circle_root(1), k)`
    ///    accepts: [`Self::flip_and_update`] with the flag 0x4000 (k = 0) or 0x8000 (k = 1), and step 4 again. A
    ///    result that is not `FAILED` is the result. Else the second [`Self::flip_and_update`] with the same flag.
    /// 6. Then `DCM2_invert_circle(circle, false)` ([`Self::invert_circle`]): `true` gives step 4 again, and its
    ///    result. Else the result is `FAILED`.
    ///
    /// # Panics
    ///
    /// For an internal equal distance (d node slot 156). Also for the panics of [`Self::load_into_bond`],
    /// [`Self::circle_centre_radius`], [`Self::d_dynamic_root_update`], and [`Self::invert_circle`].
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
        if r != TStatus::Failed {
            return r;
        }
        for (side, flag) in [(0, FLIP_FIRST_CIRCLE), (1, FLIP_SECOND_CIRCLE)] {
            if !CircleRoot(self.d_nodes[d].circle_roots[1]).is_ambiguous(side) {
                continue;
            }
            self.flip_and_update(d, flag, &mut b);
            let r = self.circle_centre_radius(centre, h2, &mut b);
            if r != TStatus::Failed {
                return r;
            }
            self.flip_and_update(d, flag, &mut b);
        }
        let circle = self.bonds[h1].g_node;
        if self.invert_circle(circle, false) {
            return self.circle_centre_radius(centre, h2, &mut b);
        }
        TStatus::Failed
    }

    /// One flip of the retries of `var_circ_compute` (0x561180): the flag `flag` of the dimension data (+120) of `d`
    /// changes (`xor`), then `DCM2_dynamic_root_update(d)` ([`Self::d_dynamic_root_update`]). The bond `b` holds a
    /// pointer to that data in the original, thus its copy gets the data again. Then the root of the bond (+44) becomes
    /// `DCM2_d_node::circle_root(d, 1)` (0x405ba0, +244): the original writes it after each flip (the local v21 of the
    /// decompiled text is the bond +44). O(1), plus the update.
    ///
    /// Measured with `gdb` in the CAD model of the seed 37607 (the second `DCM_re_evaluate(1)`, step 765): the flip of
    /// the second circle root gives `DCM2_t_c_cp_1d` the result 2 with the new root.
    fn flip_and_update(&mut self, d: Id<DNode>, flag: u32, b: &mut BondData<'static>) {
        self.d_nodes[d].data.flags ^= flag;
        self.d_dynamic_root_update(d);
        b.dimension = Some(self.d_nodes[d].data);
        b.root_argument = self.d_nodes[d].circle_roots[1];
    }

    /// `DCM2_circle_centre_radius(centre, b)` (0x2e43d0) for the bond `b` of `h`: move the circle of `h` to the
    /// geometry of the node `centre`. O(1).
    ///
    /// 1. [`t_c_cp_1d_with`] writes T into an identity transform, with `allow_zero_radius` of the circle for the zero
    ///    radius test. `FAILED` gives `FAILED`.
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
    /// For the panics of [`t_c_cp_1d_with`], [`measures_ok`], and [`dimension_root_changed`].
    pub(super) fn circle_centre_radius(
        &mut self,
        centre: Id<GNode>,
        h: Id<Bond>,
        b: &mut BondData<'static>,
    ) -> TStatus {
        let n = self.bonds[h].g_node;
        let mut t = Transform2d::IDENTITY;
        let r = t_c_cp_1d_with(
            &self.bond_geometry(centre),
            centre == self.partner(h),
            b,
            &mut t,
            || self.allow_zero_radius(n),
        );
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
