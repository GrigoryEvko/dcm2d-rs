//! The roots and the computes of a symmetric pair without a support between its two ends: the functions of
//! `DCM2_star_set_base` (`DCM2_star_set_base_g_root`, 0x9448f0, `DCM2_star_set_base_g_g_root`, 0x947430,
//! `DCM2_star_set_base_g_g_g_root`, 0x9479f0, and `DCM2_star_set_base_g_g_compute`, 0x2fd370) with the pair as the
//! star set, and the slots 367 (`root_support`, 0xae2ef0), 368 (`compute_support`, 0xae2c20), and 369
//! (`solve_geometry`, 0xae2e90) of the pair.
//!
//! The ladder resolved set (`sets/ladder_set.rs`) has its own copies of the rigid set functions with its own slots.
//! The two modules have the same three helpers of `DCM2_bond_data` and `DCM2_copy_geometry`.
// TODO(task B.4): move `reset_original`, `root_with_flag`, and `update_tangent_aligned` into `construct::bond` for
// the two modules.

use dcm_frustum::app::Application;

use super::not_ported;
use crate::construct::bond::BondData;
use crate::construct::dispatch::GeometrySolver;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The d node type `EQUAL_RADIUS` (12)
const EQUAL_RADIUS: i32 = 12;
/// The bit 0x1000 of the flags (+120) of the dimension data: `update_tangent_aligned` flips the alignment
const FLIP_ALIGNMENT: u32 = 0x1000;
/// The type bits 0x404 of `update_tangent_aligned`
const TANGENT_ALIGNED_BITS: u32 = 0x404;

/// `DCM2_bond_data::update_tangent_aligned()` (0x2be0b0): the alignment byte (+240) from the bit 0x10 of the flags
/// of the dimension data (+16, +120). With the bit 0x1000, the byte becomes the opposite if one of the two geometries
/// has a type bit of 0x404 and the other does not. A bond with no dimension data does not change. O(1).
///
/// # Panics
///
/// For a bond with dimension data and no geometry that moves: the original reads the type bit through a null pointer.
fn update_tangent_aligned(b: &mut BondData) {
    let Some(data) = b.dimension else { return };
    let aligned = data.flags & 0x10 != 0;
    b.alignment = aligned;
    if data.flags & FLIP_ALIGNMENT != 0 {
        let fixed = b.fixed.is_some_and(|f| f.type_bit() & TANGENT_ALIGNED_BITS != 0);
        let moving = b
            .moving
            .expect("update_tangent_aligned (0x2be0b0) reads the type bit of the geometry that moves")
            .type_bit()
            & TANGENT_ALIGNED_BITS
            != 0;
        if fixed != moving {
            b.alignment = !aligned;
        }
    }
}

/// `DCM2_copy_geometry::reset_original(g)` (0x5bc390): a copy of `g` with the transforms of `g`. O(1).
///
/// # Panics
///
/// With "use best code": the identity slots of the object +400 come with task B.4.
fn reset_original<'a>(g: BondGeometry<'a>, best_code: bool) -> BondGeometry<'a> {
    assert!(
        !best_code,
        "DCM2_copy_geometry::reset_original (0x5bc390) with use best code (the object +400) comes with task B.4"
    );
    BondGeometry { copy: true, ..g }
}

/// `root()` of a geometry solver with the flag `ok` of the caller (`DCM2_geometry_solver(n, ok)`). O(1) plus the root
/// function.
fn root_with_flag(solver: &mut GeometrySolver, ok: Option<&mut bool>) -> i32 {
    solver.flag = ok.as_deref().copied();
    let root = solver.root();
    if let (Some(ok), Some(value)) = (ok, solver.flag) {
        *ok = value;
    }
    root
}

impl<F: Application> System<F> {
    /// The roots of `DCM2_symmetric_pair::find_root_number` (0xae2970) without +560. n is the count of the supports,
    /// and k is n minus 1 with +561, else n. O(1) plus the root function.
    ///
    /// - k = 1: `DCM2_star_set_base_g_root(pair, s0, ok)`, which is `DCM2_rigid_set_g_root(s0, false, pair, ok)`
    ///   (0x944840). With a star set, that function gives 0 and does not read the bond.
    /// - k = 2: `DCM2_star_set_base_g_g_root(pair, gact, s0, s1, c, ok)` (0x947430). c is `true` if gact is a circle
    ///   (the types 2 and 12) and slot 200 (`n_internal_constraints`) of gact and of goth is 0. Without c, the root is
    ///   [`Self::pair_rigid_set_g_g_root`] of s0 and s1. With c, an `EQUAL_RADIUS` support (the type 12) gives the
    ///   root of the other support (0, as for k = 1), and else `DCM2_variable_circle_set_g_g_root` (0x9470c0).
    /// - k = 3: `DCM2_star_set_base_g_g_g_root(pair, gact, s0, s1, s2, ok)` (0x9479f0): the first `EQUAL_RADIUS`
    ///   support of s0, s1, and s2 gives [`Self::pair_rigid_set_g_g_root`] of the other two, and else
    ///   `DCM2_variable_circle_set_g_g_g_root` (0x9474c0).
    /// - Each other k: −1.
    ///
    /// Measured in the generated models (size 30) that stopped here before this port (186 COMSOL and CAD models after
    /// the port of the s index of a symmetric pair, and 90 models of the baseline): each pair has two supports and no
    /// +561, gact is a point (269 models) or a line (7 models), and one support is on gact and the other on goth.
    ///
    /// # Panics
    ///
    /// For a variable circle (`DCM2_variable_circle_set_g_g_root` and `DCM2_variable_circle_set_g_g_g_root`, task
    /// B.4), and as [`Self::pair_rigid_set_g_g_root`].
    pub fn pair_star_set_root(&mut self, pair: Id<GNode>, supports: &[Id<Bond>], ok: Option<&mut bool>) -> i32 {
        let data = self.pair_data(pair);
        let star = data.star;
        let k = supports.len() + usize::from(!data.line_three) - 1;
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let circle = matches!(self.geometry(gact).kind.0, 2 | 12)
            && self.n_internal_constraints(gact) == 0
            && self.n_internal_constraints(goth) == 0;
        let radius = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind.0 == EQUAL_RADIUS;
        match k {
            1 => 0,
            2 => {
                let (s0, s1) = (supports[0], supports[1]);
                if !circle {
                    self.pair_rigid_set_g_g_root(pair, s0, s1, ok)
                } else if radius(self, s0) || radius(self, s1) {
                    0
                } else {
                    not_ported(
                        "DCM2_variable_circle_set_g_g_root of a symmetric pair",
                        0x94_70c0,
                        "B.4",
                    )
                }
            }
            3 => {
                let (s0, s1, s2) = (supports[0], supports[1], supports[2]);
                if radius(self, s0) {
                    self.pair_rigid_set_g_g_root(pair, s1, s2, ok)
                } else if radius(self, s1) {
                    self.pair_rigid_set_g_g_root(pair, s0, s2, ok)
                } else if radius(self, s2) {
                    self.pair_rigid_set_g_g_root(pair, s0, s1, ok)
                } else {
                    not_ported(
                        "DCM2_variable_circle_set_g_g_g_root of a symmetric pair",
                        0x94_74c0,
                        "B.4",
                    )
                }
            }
            _ => -1,
        }
    }

    /// `DCM2_rigid_set_g_g_root(h1, h2, false, pair, ok)` (0x946e30) with the symmetric pair as the star set. O(1)
    /// plus the root function.
    ///
    /// 1. Slot 326 (`load_into_bond`) of the d nodes of `h1` and `h2` takes no value.
    /// 2. The four geometries of the two bonds become copies (`reset_original`): the geometry that moves and the
    ///    partner of each bond.
    /// 3. Slot 367 (`root_support`, [`Self::pair_root_support`]) of the two partners, then slot 369
    ///    (`solve_geometry`, [`Self::pair_solve_geometry`]) of the two geometries that move.
    /// 4. If the effective types (slot 155) of the two d nodes are 0, `common_line_for_pp_pp_translate` (0x946750) can
    ///    give a line for the third end (+48) of the two bonds.
    /// 5. The solver `(2, ok)` with the byte +1657 (the argument `false`). The copies of the dimension data go back
    ///    to the d nodes.
    ///
    /// # Panics
    ///
    /// For a common line (task G.7), with "use best code" (`reset_original`), and for the panics of the two slots.
    pub fn pair_rigid_set_g_g_root(
        &mut self,
        pair: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        ok: Option<&mut bool>,
    ) -> i32 {
        let (mut b1, _) = self.load_into_bond(h1, false);
        let (mut b2, _) = self.load_into_bond(h2, false);
        let best = self.globals.use_best_code;
        let moving = "a loaded bond has the geometry of its node";
        let (mut m1, mut m2) = (
            reset_original(b1.moving.expect(moving), best),
            reset_original(b2.moving.expect(moving), best),
        );
        let fixed = "a loaded bond has its partner";
        let (mut f1, mut f2) = (
            reset_original(b1.fixed.expect(fixed), best),
            reset_original(b2.fixed.expect(fixed), best),
        );
        self.pair_root_support(pair, h1, &mut f1);
        self.pair_root_support(pair, h2, &mut f2);
        self.pair_solve_geometry(pair, h1, &mut m1);
        self.pair_solve_geometry(pair, h2, &mut m2);
        b1.load_geom(m1, false);
        b2.load_geom(m2, false);
        b1.load_geom_f(f1);
        b2.load_geom_f(f2);
        let distance = |h: Id<Bond>| self.d_effective_type(self.bonds[h].d_node) == ConstraintKind::DISTANCE;
        if distance(h1) && distance(h2) {
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let (p1, p2) = (self.partner(h1), self.partner(h2));
            if self.common_line_entry(g1, g2, p1, p2) {
                let (function, address) = ("DCM2_rigid_set_g_g_root", 0x94_6e30);
                let b = [b1, b2].map(|b| b.detached(function, address, "B.3"));
                [b1, b2] = self.load_common_line([h1, h2], b, function, address);
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.apply = true;
        solver.translate_only = false;
        let root = root_with_flag(&mut solver, ok);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_roots(h1, data1);
        self.store_bond_roots(h2, data2);
        root
    }

    /// `DCM2_symmetric_pair::root_support(h, F)` (slot 367, 0xae2ef0): if the own node of `h` is not gact, the copy F
    /// of its partner goes through `DCM2_gm_reflect(F, A)` (0x5c88a0), with A the axis of the star (the node of the
    /// first bond of the third star d node, +544). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::t_make_symmetric_geometry`].
    pub fn pair_root_support(&self, pair: Id<GNode>, h: Id<Bond>, f: &mut BondGeometry<'_>) {
        let star = self.pair_data(pair).star;
        if self.bonds[h].g_node != self.gact_node(star) {
            let axis = self.bond_geometry(self.star_third_node(star));
            self.gm_reflect_geometry(f, &axis);
        }
    }

    /// `DCM2_symmetric_pair::solve_geometry(h, M)` (slot 369, 0xae2e90): if the own node of `h` is not gact, the
    /// copy M of its geometry becomes identical to the geometry of gact (`DCM2_gm_make_identical(M, gact, 1,
    /// false)`, 0x5c75b0). O(1).
    ///
    /// For a point (the types 0 and 12), the reads of slot 169 (`value(true)`) of M and then of gact, and M gets the
    /// translation of the difference (`DCM2_geometry::then_translate(v, false)`, 0x5ba830) in the slot of the present
    /// state. For a line (the type 1), `DCM2_gm_make_parallel(M, gact, 1)` turns M parallel to gact about its base
    /// point. Then the reads of the base point of M (slot 51) two times, and M gets the translation from the base
    /// point to its projection onto gact.
    ///
    /// # Panics
    ///
    /// For each other type: the other cases of 0x5c75b0 come with task B.4.
    pub fn pair_solve_geometry(&self, pair: Id<GNode>, h: Id<Bond>, m: &mut BondGeometry<'_>) {
        let gact = self.gact_node(self.pair_data(pair).star);
        if self.bonds[h].g_node == gact {
            return;
        }
        let view = self.bond_globals().view;
        match m.kind.0 {
            0 | 12 => {
                let p = m.value(&view);
                let q = self.bond_geometry(gact).value(&view);
                m.slots.slots[view.state.slot()].then_translate(q - p);
            }
            1 => {
                // `DCM2_gm_make_parallel(M, gact, 1)` (0x5c6800): `DCM2_t_make_parallel(M, gact, 1, T)` (0xb1ed50)
                // from the identity, then slot 38 of M. The root 1 keeps the direction of gact.
                let target = self.bond_geometry(gact);
                let d2 = target.direction(&view);
                let d1 = m.direction(&view);
                let centre = if m.type_bit() & crate::construct::bond::POSITION_TYPE_BITS != 0 {
                    m.value(&view)
                } else {
                    d3u::geom::Vec2::ZERO
                };
                let r = self.globals.resolutions;
                let mut t = Transform2d::IDENTITY;
                t.then_rotate_composed(centre, d2.cross(d1), d2.dot(d1), r.linear, r.angular, r.relative);
                m.apply_transform(&t, &view);
                // The base point (slot 51) two times, then its projection onto gact (`DCM2_gm_projected_point`).
                let p = m.line_base_point(&view);
                let base = m.line_base_point(&view);
                let q = crate::system::compute::ln_projected_point(base, &target, &view);
                m.slots.slots[view.state.slot()].then_translate(q - p);
            }
            kind => not_ported(
                &format!("DCM2_gm_make_identical of a copy of the type {kind} in DCM2_symmetric_pair::solve_geometry"),
                0x5c_75b0,
                "B.4",
            ),
        }
    }

    /// The path of `DCM2_symmetric_pair::compute_root` (0xae34b0, decompiled lines 194 thru 246) without +560: the
    /// status of the construction, and T. O(n) in the supports, plus the construction.
    ///
    /// k is the count of the supports, minus 1 with +561. The status W is the worst t status of the other nodes of
    /// the first k supports, from `Exact`. Then:
    ///
    /// - k = 2: `DCM2_star_set_base_g_g_compute(pair, gact, s0, s1, root, T, c)` (0x2fd370), with c the flag of
    ///   `DCM2_gm_make_radii_equal` (false for each type but a circle). Without c, that is
    ///   [`Self::pair_rigid_set_g_g_compute`] of s0 and s1.
    /// - k = 1: `DCM2_star_set_base_g_compute` (0x2fad30), that is `DCM2_rigid_set_g_compute` with a star set
    ///   ([`Self::pair_rigid_set_g_compute`]).
    /// - k = 3: `DCM2_star_set_base_g_g_g_compute` (0x2fc770).
    /// - Each other k gives 0.
    ///
    /// The result is the worse of the status and W.
    ///
    /// # Panics
    ///
    /// For k = 3 (0x2fc770): task B.4. For c (the circles stop before this function). And as
    /// [`Self::pair_rigid_set_g_compute`] and [`Self::pair_rigid_set_g_g_compute`].
    pub fn pair_star_set_compute(&mut self, pair: Id<GNode>, supports: &[Id<Bond>], t: &mut Transform2d) -> TStatus {
        let data = self.pair_data(pair);
        let k = supports.len().saturating_sub(usize::from(data.line_three));
        let worst = supports[..k]
            .iter()
            .fold(TStatus::Exact, |w, &h| w.worse(self.t_status(self.other_node(h))));
        let root = self.g_nodes[pair].root_number;
        let status = match k {
            2 => self.pair_rigid_set_g_g_compute(pair, supports[0], supports[1], root, t),
            1 => self.pair_rigid_set_g_compute(pair, supports[0], t),
            3 => not_ported("DCM2_star_set_base_g_g_g_compute of a symmetric pair", 0x2f_c770, "B.4"),
            _ => TStatus::Failed,
        };
        status.worse(worst)
    }

    /// `DCM2_rigid_set_g_compute(h, root, false, false, T, pair)` (0x2fa020) with the symmetric pair as the star set,
    /// the call of `DCM2_star_set_base_g_compute` (0x2fad30). The construction writes T. O(1) plus the construction.
    ///
    /// 1. The load of the bond with a value (slot 326). A failed load gives 0.
    /// 2. The copy of the geometry that moves (`reset_original` and `copy_transforms_from`) goes into the bond if the
    ///    partner is not of the type 15, or if it is a midpoint star (slot 112).
    /// 3. The star set part: the partner becomes a copy (`reset_original`, `load_geom_f`), slot 368 (`compute_support`,
    ///    [`Self::pair_compute_support`]) maps the copy and can change the value of the bond, then
    ///    `update_tangent_aligned`, the new value, `load_geom` of the copy of step 2 again, and slot 369
    ///    (`solve_geometry`, [`Self::pair_solve_geometry`]) of that copy.
    /// 4. The arguments `prop` and `b4` are `false`: no propagation transform, and the solver has no translation-only
    ///    form.
    /// 5. `compute(T)` of the solver, the help parameters, and the dimension flag 0x1000 (`DCM2_dynamic_root_update`).
    ///    The status is the worse of the result and slot 96 (`value_t_status`, 2 for a d node with no value node).
    ///
    /// As in [`Self::pair_rigid_set_g_g_compute`], the port reads the dimension data again after slot 368.
    ///
    /// # Panics
    ///
    /// For the type 81, for a linear pattern with a PARALLEL (the step at `LABEL_17`), for an internal equal distance
    /// (the translation of its concentric points), and with "use best code": task B.4. And as the two slots.
    pub fn pair_rigid_set_g_compute(&mut self, pair: Id<GNode>, h: Id<Bond>, t: &mut Transform2d) -> TStatus {
        let (function, address) = ("DCM2_rigid_set_g_compute with a symmetric pair", 0x2f_a020);
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind;
        assert!(
            kind.0 != 81 && !self.an_internal_equal_distance(d) && !self.globals.use_best_code,
            "the type 81, an internal equal distance, or use best code of {function} ({address:#x}) comes with task B.4"
        );
        let w = self.load_into_bond_writes(h, true);
        let (b, ok) = self.load_written_into_bond(h, true, &w);
        if !ok {
            return TStatus::Failed;
        }
        let mut b = b.detached(function, address, "B.4");
        let partner = self.partner(h);
        let midstar = self.g_nodes[partner]
            .star
            .as_ref()
            .is_some_and(|s| s.kind == crate::system::star::StarKind::Midpoint);
        let moving = b.moving.expect("a loaded bond has the geometry of its node");
        let mut copy = BondGeometry { copy: true, ..moving };
        if self.geometry(partner).kind.0 != 15 || midstar {
            b.load_geom(copy, false);
        }
        let mut f = reset_original(b.fixed.expect("a loaded bond has its partner"), false);
        let mut value = b.value;
        self.pair_compute_support(pair, h, &mut f, &mut value);
        b.load_geom_f(f);
        if b.dimension.is_some() {
            let owner = self.dimension_data_owner(d);
            b.dimension = Some(self.d_nodes[owner].data);
        }
        update_tangent_aligned(&mut b);
        b.value = value;
        b.load_geom(copy, false);
        self.pair_solve_geometry(pair, h, &mut copy);
        b.moving = Some(copy);
        assert!(
            !(self.geometry(self.bonds[h].g_node).kind == crate::model::kinds::GeometryKind::LINEAR_PATTERN
                && kind == ConstraintKind::PARALLEL),
            "the linear pattern step of {function} ({address:#x}) comes with task B.4"
        );
        let mut solver = GeometrySolver::new(vec![b]);
        solver.translate_only = false;
        let r = solver.compute(t);
        self.store_bond_help_parameters(h, solver.bonds[0].dimension);
        self.root_update_after_flag_0x1000(d);
        r.worse(TStatus::Exact)
    }

    /// `DCM2_rigid_set_g_g_compute(h1, h2, root, false, false, T, pair, false)` (0x2fad50) with the symmetric pair as
    /// the star set. The construction writes T. O(1) plus the construction.
    ///
    /// 1. The writes of the two loaders, then the two loads with a value. A failed load gives 0.
    /// 2. The geometries that move become copies with the transforms of the geometries (`copy_transforms_from`).
    /// 3. The partners become copies (`reset_original`). Slot 368 (`compute_support`,
    ///    [`Self::pair_compute_support`]) maps each partner and can change the value of each bond. Then
    ///    `update_tangent_aligned` of each bond, and slot 369 (`solve_geometry`, [`Self::pair_solve_geometry`]) of
    ///    the two geometries that move.
    /// 4. No propagation transform: the argument `prop` is `false`.
    /// 5. The common line test, then `compute(T)` of the solver with the root at +1644 and +1657 = 0.
    /// 6. The bit 0x1000 of the data of each d node gives `DCM2_dynamic_root_update`
    ///    (`root_update_after_flag_0x1000`). The π-flip guard does not run with a star set.
    ///
    /// The bonds of the original point to the dimension data of the d nodes. Thus the port reads the data again after
    /// slot 368, which writes it. The read takes the data of the owner of slot 170 ([`Self::dimension_data_owner`])
    /// and does not call slot 170 again: for a renormalised d node, slot 170 calls `DCM2_g_g_root`, which writes the
    /// roots again and removes the roots of `DCM2_dynamic_root_update` in slot 368 (measured with `gdb` in the CAD
    /// model of seed 14701: the root of the line distance in `t_pp_pl_translate`, 0xb1dac0, is 2).
    ///
    /// # Panics
    ///
    /// For "use best code", for a common line (task G.7), for a failed first load after the writes of a second
    /// loader (task B.4, part r), and for the panics of the two slots.
    pub fn pair_rigid_set_g_g_compute(
        &mut self,
        pair: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        root: i32,
        t: &mut Transform2d,
    ) -> TStatus {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let w1 = self.load_into_bond_writes(h1, true);
        let w2 = self.load_into_bond_writes(h2, true);
        let (b1, ok1) = self.load_written_into_bond(h1, true, &w1);
        if !ok1 {
            assert!(
                !self.loader_writes(d2),
                "the writes of the second loader of DCM2_rigid_set_g_g_compute (0x2fad50) before a failed first load \
                 come with task B.4 (part r)"
            );
            return TStatus::Failed;
        }
        let (b2, ok2) = self.load_written_into_bond(h2, true, &w2);
        if !ok2 {
            return TStatus::Failed;
        }
        assert!(
            !self.globals.use_best_code,
            "the copies of DCM2_rigid_set_g_g_compute (0x2fad50) with use best code are not ported"
        );
        // The bonds hold geometries that borrow the system. The port detaches them, because slot 368 writes the
        // system.
        let detach = |b: BondData<'_>| b.detached("DCM2_rigid_set_g_g_compute with a star set", 0x2f_ad50, "B.4");
        let (mut b1, mut b2) = (detach(b1), detach(b2));
        let mut f1 = reset_original(b1.fixed.expect("a loaded bond has its partner"), false);
        let mut f2 = reset_original(b2.fixed.expect("a loaded bond has its partner"), false);
        for b in [&mut b1, &mut b2] {
            let g = b.moving.expect("a loaded bond has the geometry of its node");
            b.load_geom(BondGeometry { copy: true, ..g }, false);
        }
        let (mut v1, mut v2) = (b1.value, b2.value);
        self.pair_compute_support(pair, h1, &mut f1, &mut v1);
        self.pair_compute_support(pair, h2, &mut f2, &mut v2);
        (b1.value, b2.value) = (v1, v2);
        b1.load_geom_f(f1);
        b2.load_geom_f(f2);
        for (b, d) in [(&mut b1, d1), (&mut b2, d2)] {
            if b.dimension.is_some() {
                let owner = self.dimension_data_owner(d);
                b.dimension = Some(self.d_nodes[owner].data);
            }
            update_tangent_aligned(b);
        }
        let (mut m1, mut m2) = (
            b1.moving.expect("a loaded bond has the geometry of its node"),
            b2.moving.expect("a loaded bond has the geometry of its node"),
        );
        self.pair_solve_geometry(pair, h1, &mut m1);
        self.pair_solve_geometry(pair, h2, &mut m2);
        b1.moving = Some(m1);
        b2.moving = Some(m2);
        if b1.effective_type() == ConstraintKind::DISTANCE && b2.effective_type() == ConstraintKind::DISTANCE {
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let (p1, p2) = (self.partner(h1), self.partner(h2));
            if self.common_line_entry(g1, g2, p1, p2) {
                [b1, b2] = self.load_common_line([h1, h2], [b1, b2], "DCM2_rigid_set_g_g_compute", 0x2f_ad50);
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.root = root;
        solver.translate_only = false;
        let r = solver.compute(t);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_help_parameters(h1, data1);
        self.store_bond_help_parameters(h2, data2);
        for d in [d1, d2] {
            self.root_update_after_flag_0x1000(d);
        }
        r.worse(TStatus::Exact)
    }

    /// `DCM2_symmetric_pair::compute_support(h, F, &v)` (slot 368, 0xae2c20). O(1).
    ///
    /// For a bond whose own node is not gact:
    ///
    /// 1. The copy F of the partner goes through `DCM2_gm_reflect(F, A)` (0x5c88a0), with A the axis of the star.
    /// 2. D is the data of slot 170 (`compute_dimension_data`) of the d node d of `h`, and r is `root(1)` of the
    ///    dimension data of the SYMMETRIC d node of the star (+560, slot 40).
    /// 3. An angle (slot 155 gives 1) negates the value v, and r = 2 adds π to v.
    /// 4. Else, if the two ends of d are lines, the flags (+120) of D get the bit 0x1000 unless the first end of d is
    ///    the own node of `h` and r is not 1. If they are not two lines, the flags get the bit if F or the own node
    ///    of `h` is a line and r is not 2.
    /// 5. `DCM2_dynamic_root_update` of d ([`Self::d_dynamic_root_update`]).
    ///
    /// # Panics
    ///
    /// As [`Self::t_make_symmetric_geometry`] and [`Self::d_dynamic_root_update`].
    pub fn pair_compute_support(&mut self, pair: Id<GNode>, h: Id<Bond>, f: &mut BondGeometry<'_>, value: &mut f64) {
        let star = self.pair_data(pair).star;
        let own = self.bonds[h].g_node;
        if own == self.gact_node(star) {
            return;
        }
        let axis = self.bond_geometry(self.star_third_node(star));
        self.gm_reflect_geometry(f, &axis);
        let d = self.bonds[h].d_node;
        let owner = self.compute_dimension_data(d);
        let origin = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a symmetry star has its data")
            .origin;
        let root = self.d_nodes[origin].data.root(1);
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind.0 == 1;
        if self.d_effective_type(d) == ConstraintKind::ANGLE {
            *value = -*value;
            if root == 2 {
                *value += std::f64::consts::PI;
            }
        } else {
            let [first, second] = self.d_nodes[d].bonds.map(|x| self.bonds[x].g_node);
            let flip = if line(self, first) && line(self, second) {
                first != own || root == 1
            } else {
                (f.kind.0 == 1 || line(self, own)) && root != 2
            };
            if flip {
                self.d_nodes[owner].data.flags |= FLIP_ALIGNMENT;
            }
        }
        self.d_dynamic_root_update(d);
    }
}
