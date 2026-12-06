//! The supports path of `DCM2_g_node::calculate_underdefined_statuses` (slot 103, 0xb4c490) for a regenerated
//! parametric: `DCM2_g_node_data::get_supports_basic_underdef_status` (0xb4bfc0), its spline version (0xb4c3d0), and
//! `DCM2_underdef_g_status_calc::calculate_regenerated` (0xb63ee0) with the parts of its helpers that the scenarios
//! reach.
//!
//! `gdb` measured the path in `b3_comsol_spline` (step 19, abort count 246) and in each spline call of
//! `x2_comsol_spline` (from step 49, abort counts 597, 844, 1179, 1451, and more). Each call has the same path:
//!
//! 1. The supports walk the four control points from the top of the stack of `stack_all_defining_dependees`. The
//!    first free control point with the internal status 13 and the under-defined bits 16 gives 0x2000.
//! 2. The rigidity of the spline is 3, thus the spline version adds no bit.
//! 3. `calculate_regenerated` gets the four points. `get_transform_from_rigid_scalable` gives `false`, no line and no
//!    scale geometry is in the list, and `get_two_furthest_points` gives two points. `get_transform_from_two_points`
//!    gives `true`: the rigid transform in b3 (the two points are fixed) and the isotropic transform in x2.
//!    `check_transform_consistent` gives `false` at the second point. Thus the result is 0, and the bits are 0x2000.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::transform::{Scale, Transform2d};
use crate::model::view::ApplyState;

/// The bit of the supports for an under-defined dependee (0x2000).
pub const UNDERDEFINED_DEPENDEE: i32 = 0x2000;

/// The bit of the supports for an under-defined variable dependee (0x4000).
const UNDERDEFINED_VARIABLE: i32 = 0x4000;

/// The bits that stop the walk of the supports (0x6000, the value 24576 of 0xb4bfc0).
const FULL_BITS: i32 = 0x6000;

/// The bit that the conic version of the supports (0xb4c3a0) gives for an under-defined variable dependee (0x1000).
const CONIC_VARIABLE: i32 = 0x1000;

/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;

/// The bits of the under-defined status of a dependee that stop the walk of the supports (`test ah, 0x50`).
const STOP_BITS: i32 = 0x5000;

/// The type bits (0x603800) of the dependees that the regenerated path of 0xb4c490 does not put into its list.
const SKIPPED_DEPENDEES: u32 = 0x0060_3800;

/// The rigidities of `DCM_bs_rigidity` that read the set of the spline (0xb4c3f0): `UNI_SCALABLE` (2) and
/// `BI_SCALABLE` (4, `DCM2_spline_g_node_data::bi_scalable`, 0x719ac0).
const SET_RIGIDITIES: [i32; 2] = [2, 4];

/// `DCM2_transform_generator::rigid_trf_to_equalise(A, u, A', u')` (0xb29810): the rigid transform that moves the
/// point `a` to `a1` and turns the unit vector `u` onto `u1`. O(1).
///
/// c = u1 % u (`operator%`, 0xb5f160) and s = u1 × u (`operator*`, 0xb5f1a0). The translation is
/// a1 − ((a.x·c) + (a.y·s), (c·a.y) − (s·a.x)). The offsets are 0 and the scale is the identity.
#[must_use]
pub fn rigid_trf_to_equalise(a: Vec2, u: Vec2, a1: Vec2, u1: Vec2) -> Transform2d {
    let c = u1.dot(u);
    let s = u1.cross(u);
    let r = Vec2::new((a.x * c) + (a.y * s), (c * a.y) - (s * a.x));
    let t = a1 - r;
    Transform2d {
        c,
        s,
        tx: t.x,
        ty: t.y,
        ..Transform2d::IDENTITY
    }
}

/// `DCM2_transform_generator::rigid_trf_two_points(A, B, A', B', &d)` (0xb299e0): the rigid transform of the two
/// points `a` and `b` onto `a1` and `b1`. The double argument is not read. O(1).
///
/// The directions are `D3U_vec2::normalised` (0xb5f7f0, the same operations as [`Vec2::normalised`]) of a1 − b1 and
/// a − b. Then [`rigid_trf_to_equalise`].
#[must_use]
pub fn rigid_trf_two_points(a: Vec2, b: Vec2, a1: Vec2, b1: Vec2) -> Transform2d {
    let u1 = (a1 - b1).normalised();
    let u = (a - b).normalised();
    rigid_trf_to_equalise(a, u, a1, u1)
}

/// `DCM2_transform_generator::iso_trf_to_equalise(A, u, A', u', &k)` (0xb29b20): the transform with the isotropic
/// scale `k` that moves `a` to `a1` and turns `u` onto `u1`. O(1).
///
/// c = u1 % u and s = u1 × u. The translation is a1 − k·((s·a.y) + (c·a.x), (c·a.y) − (s·a.x)), with the product of
/// `operator*(double, D3U_vec2)` (0xb5f240, `mulpd`). The scale is a new kind-1 object with λ = k, and the offsets
/// are 0.
#[must_use]
pub fn iso_trf_to_equalise(a: Vec2, u: Vec2, a1: Vec2, u1: Vec2, k: f64) -> Transform2d {
    let c = u1.dot(u);
    let s = u1.cross(u);
    let r = Vec2::new((s * a.y) + (c * a.x), (c * a.y) - (s * a.x));
    let t = a1 - Vec2::new(r.x * k, r.y * k);
    Transform2d {
        scale: Scale::Iso(k),
        c,
        s,
        tx: t.x,
        ty: t.y,
        ..Transform2d::IDENTITY
    }
}

/// `DCM2_transform_generator::iso_trf_two_points(A, B, A', B', &d)` (0xb29c40): the transform with an isotropic
/// scale of the two points `a` and `b` onto `a1` and `b1`. The double argument is not read. O(1).
///
/// k = sqrt(`length_sqrd`(a1 − b1) / `length_sqrd`(a − b)) (0xb5f040, x·x + y·y). A negative ratio goes to the C
/// `sqrt`, and the other values to `sqrtsd`. Then the directions of a1 − b1 and a − b (`D3U_vec2::normalised`), and
/// [`iso_trf_to_equalise`].
#[must_use]
pub fn iso_trf_two_points(a: Vec2, b: Vec2, a1: Vec2, b1: Vec2) -> Transform2d {
    let v = a - b;
    let v1 = a1 - b1;
    let k = d3u::maths::sqrt(v1.length_squared() / v.length_squared());
    let u1 = v1.normalised();
    let u = v.normalised();
    iso_trf_to_equalise(a, u, a1, u1, k)
}

/// The values of `DCM2_underdef_g_status_calc` that `calculate_regenerated` (0xb63ee0) reads: the distance threshold
/// d (+40), the angle threshold a (+48), the state `at` (+56), and the geometry vector of the dependees (+32).
#[derive(Clone, Debug)]
pub struct RegeneratedCalc {
    /// The distance threshold d (+40)
    pub d: f64,
    /// The angle threshold a (+48)
    pub a: f64,
    /// The state of the jiggled compute (+56)
    pub at: ApplyState,
    /// The g nodes of the geometries of the dependees (the geometry vector at +32: the data +80, the count +88)
    pub dependees: Vec<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::regenerated_anywhere()` (slot 126, 0x2772f0): slot 7 of the node data,
    /// `DCM2_g_node_data::regenerated_anywhere` (0x5df430). O(b) in the bonds of `g`.
    ///
    /// A geometry type outside 4 to 6 gives `false`. A regenerated parametric ([`Self::a_regenerated_parametric`] with
    /// `false`) gives `true`. Else the walk of the null-terminated array +16 of the split data +112 (0x5df46c): the
    /// split children of a `DCM2_split_parent_data` (0x9ae2a0, the array is null with no child). A child that is
    /// regenerated anywhere (slot 126) gives `true`. The array +16 of a `DCM2_split_child_data` is null (0x9ae470),
    /// thus a split child has no walk. O(c) in the split children, plus the bonds of each one.
    #[must_use]
    pub fn regenerated_anywhere(&self, g: Id<GNode>) -> bool {
        // `DCM2_copy_g_node::regenerated_anywhere` (0x31d470): slot 126 of the copy base (slot 303, the original).
        if let Some(original) = self.g_nodes[g].copy_of {
            return self.regenerated_anywhere(original);
        }
        if !(4..=6).contains(&self.geometry(g).kind.0) {
            return false;
        }
        if self.a_regenerated_parametric(g, false) {
            return true;
        }
        self.split_nodes
            .parent
            .iter()
            .any(|(&child, &parent)| parent == g && self.regenerated_anywhere(child))
    }

    /// The position of a point dependee in the present apply-transforms state: slot 50 (`point_value(true)`). O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point (task B.3).
    fn dependee_point(&self, g: Id<GNode>) -> Vec2 {
        match self.read_value(g) {
            Some(GeometryValue::Point { position }) => self.transformed_position(g, position),
            _ => panic!(
                "the regenerated under-defined path of a dependee of the geometry type {} comes with task B.3",
                self.geometry(g).kind.0
            ),
        }
    }

    /// `get_point_and_jiggled(G, &p, &p', null, s0, apply, at)` (0xb60400) of a point: p is slot 50 in the present
    /// state s0, and p' is slot 50 in the state `at`. Then the state is s0 again. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point (task B.3).
    pub fn point_and_jiggled(&mut self, g: Id<GNode>, at: ApplyState) -> (Vec2, Vec2) {
        let s0 = self.globals.apply_state;
        let p = self.dependee_point(g);
        self.globals.apply_state = at;
        let jiggled = self.dependee_point(g);
        self.globals.apply_state = s0;
        (p, jiggled)
    }

    /// `DCM2_g_node_data::get_supports_basic_underdef_status(&flag, f, at, a4)` (0xb4bfc0) of the curve `g`. Return
    /// the bits and the flag. O(n²) in the n dependees (refer to [`Self::stack_all_defining_dependees`]).
    ///
    /// The curve is regenerated ([`Self::regenerated_anywhere`]). Slot 16 of the node data
    /// ([`Self::stack_all_defining_dependees`]) makes the stack, and the walk takes the dependees from its top (the
    /// last push first). The walk stops when the bits are 0x6000. A dependee with an internal status other than 13
    /// does not act. A dependee with the status 13 must have a fixed state (+140) more than 1 (unsigned).
    ///
    /// - A variable dependee (slot 309, `variable_g`, 0x60e5f0, is not null) adds 0x4000 if the bits do not have
    ///   0x4000 and its under-defined bits are more than 0. Bits of −1 (+508) take slot 103 of the variable
    ///   ([`Self::variable_g_underdefined`]).
    /// - Another dependee, if the bits do not have 0x2000, reads its under-defined bits c (+508). Bits of −1 give no
    ///   bit for a regenerated dependee (slot 126), else slot 103 of the dependee (`calculate_underdefined_statuses(f,
    ///   at, false, false, false)`, [`Self::calculate_underdefined_statuses`]). A c more than 0 with one of the bits
    ///   0x5000 gives the flag and the bits 0x6000. Else c more than 0 adds 0x2000, but not for a line dependee of a
    ///   spline with no bit 8 in c.
    ///
    /// `gdb` measured the conic of the seed 295 of the `api` profile: its rho variable has the status 13, the bits −1
    /// (+508), the byte +552 = 0, and `at` = 13.
    ///
    /// # Panics
    ///
    /// For a curve that is not regenerated (the result 0 at 0xb4c033), and for a dependee with the status 13, the
    /// fixed state 0 or 1, and a4 (the drag test, 0xb4c132): task B.3. Also for the panics of slot 103.
    pub fn supports_basic_underdef_status(&mut self, g: Id<GNode>, f: bool, at: ApplyState, a4: bool) -> (i32, bool) {
        assert!(
            self.regenerated_anywhere(g),
            "get_supports_basic_underdef_status (0xb4c033) of a curve that is not regenerated comes with task B.3"
        );
        let stack = self.stack_all_defining_dependees(g);
        let mut bits = 0;
        let mut flag = false;
        for &dependee in stack.iter().rev() {
            if bits == FULL_BITS {
                break;
            }
            if self.g_status(dependee) != UNDER_DEF {
                continue;
            }
            // `cmp dword [rbp+0x8c], 1` with `ja` (0xb4c125): an unsigned compare, thus only 0 and 1 go to the test of
            // a4 and of the drag. Without a4, such a dependee does not act.
            let held = matches!(self.g_nodes[dependee].fixed.0, 0 | 1);
            if held && !a4 {
                continue;
            }
            assert!(
                !held,
                "get_supports_basic_underdef_status (0xb4c132) of a fixed or frozen dependee with the status 13 (a4 = \
                 {a4}) comes with task B.3"
            );
            if self.is_variable_g(dependee) {
                if bits & UNDERDEFINED_VARIABLE == 0 {
                    let mut c = self.g_nodes[dependee].underdefined;
                    if c == -1 {
                        c = self.variable_g_underdefined(dependee, at);
                    }
                    if c > 0 {
                        bits |= UNDERDEFINED_VARIABLE;
                    }
                }
                continue;
            }
            if bits & UNDERDEFINED_DEPENDEE != 0 {
                continue;
            }
            let mut c = self.g_nodes[dependee].underdefined;
            if c == -1 {
                if self.regenerated_anywhere(dependee) {
                    continue;
                }
                c = self.calculate_underdefined_statuses(dependee, f, at, false, false);
            }
            if c <= 0 {
                continue;
            }
            if c & STOP_BITS != 0 {
                flag = true;
                bits = FULL_BITS;
            } else if self.geometry(g).kind != GeometryKind::SPLINE
                || self.geometry(dependee).kind != GeometryKind::LINE
                || c & 8 != 0
            {
                bits |= UNDERDEFINED_DEPENDEE;
            }
        }
        (bits, flag)
    }

    /// `DCM2_variable_g_node::calculate_underdefined_statuses(f, at, ...)` (slot 103, 0xb4bd20) of the variable `v`:
    /// 1 if the values of the present state and of the state `at` differ by more than the tolerance, else 0. O(1).
    ///
    /// With A the angular, E the relative, and L the linear resolution of the manager globals (+96, +104, and +88), and
    /// m = `minsd(A, 1000·E)`, the tolerance is `maxsd(A, m)`. A variable with the byte +552 (a distance variable,
    /// [`Self::variable_resolution_byte`]) uses `maxsd(L, maxsd(m, 10·Lg))`, with Lg the linear accuracy of the g2
    /// globals. The rho variable of a conic has no v node and no equations, thus its byte is 0 (`gdb` measured 0). The
    /// compare is `comisd` with `setnbe`, thus a NaN gives 0.
    #[must_use]
    pub fn variable_g_underdefined(&self, v: Id<GNode>, at: ApplyState) -> i32 {
        let node = &self.g_nodes[v];
        let value = |state| {
            crate::system::variables::variable_g_value_of(node, state)
                .unwrap_or_else(|| panic!("slot 103 (0xb4bd20) of a node that is not a variable g node"))
        };
        let (now, then) = (value(self.globals.apply_state), value(at));
        let r = &self.globals.resolutions;
        let relative = 1000.0 * r.relative;
        let low = if r.angular < relative { r.angular } else { relative };
        let distance = node.rho_variable.is_none() && self.variable_resolution_byte(v);
        let tolerance = if distance {
            let lg = 10.0 * self.globals.linear_accuracy;
            let m = if low > lg { low } else { lg };
            if r.linear > m { r.linear } else { m }
        } else if r.angular > low {
            r.angular
        } else {
            low
        };
        i32::from((now - then).abs() > tolerance)
    }

    /// `DCM2_spline_g_node_data::get_supports_basic_underdef_status(&flag, f, at, a4)` (slot 40 of the node data,
    /// 0xb4c3d0): [`Self::supports_basic_underdef_status`], then the bits of the set of a scalable spline. O(n²).
    ///
    /// A rigidity (node data +36) that is not 2 or 4 adds no bit (slot 27 of the node data is
    /// `DCM2_spline_g_node_data::bi_scalable`, 0x719ac0, measured).
    ///
    /// # Panics
    ///
    /// For the rigidities 2 and 4: the bits 0x40000, 0x20000, 0x200000, and 0x80000 from +508 of `my_set` (0xb4c401)
    /// come with task B.5. Also for the panics of [`Self::supports_basic_underdef_status`].
    pub fn spline_supports_basic_underdef_status(
        &mut self,
        g: Id<GNode>,
        f: bool,
        at: ApplyState,
        a4: bool,
    ) -> (i32, bool) {
        let result = self.supports_basic_underdef_status(g, f, at, a4);
        let rigidity = self.spline(g).rigidity;
        assert!(
            !SET_RIGIDITIES.contains(&rigidity),
            "the set bits of DCM2_spline_g_node_data::get_supports_basic_underdef_status (0xb4c3d0) of the rigidity \
             {rigidity} come with task B.5"
        );
        result
    }

    /// `DCM2_conic_g_node_data::get_supports_basic_underdef_status(&flag, f, at, a4)` (slot 40 of the node data,
    /// 0xb4c3a0): [`Self::supports_basic_underdef_status`]. Bits with 0x4000 (an under-defined variable, the rho)
    /// become their bit 0x2000 plus 0x1000. O(n²).
    ///
    /// `gdb` measured the result 0x3000 (the callback `new_underdefined_status`) for the conic of the seed 295 of the
    /// `api` profile.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::supports_basic_underdef_status`].
    pub fn conic_supports_basic_underdef_status(
        &mut self,
        g: Id<GNode>,
        f: bool,
        at: ApplyState,
        a4: bool,
    ) -> (i32, bool) {
        let (bits, flag) = self.supports_basic_underdef_status(g, f, at, a4);
        if bits & UNDERDEFINED_VARIABLE != 0 {
            return ((bits & UNDERDEFINED_DEPENDEE) | CONIC_VARIABLE, flag);
        }
        (bits, flag)
    }

    /// The regenerated path of `calculate_underdefined_statuses(f, at, a3, a4, a5)` (0xb4c571 thru 0xb4c9fa) for the
    /// regenerated curve `g` with the thresholds d and a. O(n²) in the n dependees.
    ///
    /// 1. Slot 13 of the node data (`offset_base`) gives the curve itself, and its slot 106 is the base
    ///    `DCM2_g_node::get_supports_basic_underdef_status`, thus slot 40 of the node data gives the bits
    ///    ([`Self::spline_supports_basic_underdef_status`] or [`Self::conic_supports_basic_underdef_status`] with f,
    ///    `at`, and a4). A parametric curve of the application has the base node data, thus slot 40 is the base function
    ///    ([`Self::supports_basic_underdef_status`]).
    /// 2. Slot 12 of the node data is the base `offset_node`: no offset path.
    /// 3. With the flag, or with bits that do not have 0x2000, the result is the bits (the jump at 0xb4c5fd to the
    ///    return). Else slot 16 of the node data makes the stack again. The dependees from its top whose type bits
    ///    have none of 0x603800 and that are not regenerated parametrics go into the geometry vector, and
    ///    [`Self::calculate_regenerated`] adds its bits.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a spline, a conic, or a parametric curve (slot 40 of the other node data), for an
    /// offset curve, and for the panics of the called functions: task B.3.
    pub fn regenerated_underdefined_statuses(
        &mut self,
        g: Id<GNode>,
        f: bool,
        at: ApplyState,
        a4: bool,
        (d, a): (f64, f64),
    ) -> i32 {
        let kind = self.geometry(g).kind;
        assert!(
            kind == GeometryKind::SPLINE || kind == GeometryKind::CONIC || kind == GeometryKind::PARAMETRIC,
            "the supports of a regenerated parametric of the geometry type {} (slot 40 of the node data) come with \
             task B.3",
            kind.0
        );
        assert!(
            self.offset_base(g) == g,
            "the offset path of calculate_underdefined_statuses (0xb4c680) comes with task B.3"
        );
        let (mut bits, flag) = match kind {
            GeometryKind::CONIC => self.conic_supports_basic_underdef_status(g, f, at, a4),
            GeometryKind::SPLINE => self.spline_supports_basic_underdef_status(g, f, at, a4),
            _ => self.supports_basic_underdef_status(g, f, at, a4),
        };
        if flag || bits & UNDERDEFINED_DEPENDEE == 0 {
            return bits;
        }
        let stack = self.stack_all_defining_dependees(g);
        let mut dependees = Vec::with_capacity(stack.len());
        for &dependee in stack.iter().rev() {
            let skipped = self.geometry(dependee).type_bit & SKIPPED_DEPENDEES != 0
                || self.a_regenerated_parametric(dependee, false);
            if !skipped {
                dependees.push(dependee);
            }
        }
        let calc = RegeneratedCalc { d, a, at, dependees };
        bits |= self.calculate_regenerated(&calc);
        bits
    }

    /// `DCM2_underdef_g_status_calc::calculate_regenerated()` (0xb63ee0) for a geometry vector of points. O(n) in the
    /// n points.
    ///
    /// With points only, `get_transform_from_rigid_scalable` (0xb61700) gives `false` (no type 4 to 6 or 18 to 21),
    /// the search of a line or a type 3 (0xb64093) finds none, and `get_scale` (0xb63e20) finds no type 2, 3, or 12.
    /// Thus [`Self::two_furthest_points`] gets the flag `true`. With no point B (one point, or all points near A), the
    /// result is 0x10000 (the decompiled `stru_10000`). Else [`Self::transform_from_two_points`] makes T. A transform
    /// that [`Self::check_transform_consistent`] rejects gives 0.
    ///
    /// A consistent T (0xb63f90) that is the identity (`am_i_identity(a, d)`) gives 0. Else the rotation of T
    /// (`DCM2_transform_2d::rotation(a)`, 0xb1a6d0: `atan2(s, c)`, or 0.0 if a is more than |s| and |c|) is a rotation
    /// if a is not more than its absolute value (`comisd` with `jbe`, thus a NaN is a rotation).
    ///
    /// - The scale kind 0, or slot 17 of the scale (`is_identity(a)`, 0xb64194) `true`: no rotation gives 0x10000. A
    ///   rotation gives 0x18000 if [`Self::check_if_has_translation`] with `a2` false gives `true`, else 0x8000
    ///   (0x18000 plus the word 0xFFFF0000, `-!v22` with `LOWORD` 0, at the decompiled label 54).
    /// - Else `check_if_has_translation(T, true, rotation)`, then the bits: 0x20000 if |λ1 − 1| is more than a (slot
    ///   28), 0x200000 for the kind 2 if |λ2 − 1| is more than a (slot 29), 0x40000 for a rotation, and 0x80000 for a
    ///   translation.
    ///
    /// `gdb` measured the generated CAD model of the seed 11651 (the second `re_evaluate`): four consistent transforms
    /// with the scale kind 0 and the rotations −0.00039468386621347416 and 0.0010615600983615661, with the results
    /// 0x18000 and 0x8000. The CAD seeds 6504 and 6929 give the result 0x10000 for the kind 0 and a rotation of about
    /// 3e-16.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, for a transform from two
    /// points that fails (0xb64109), and for a scale that is not the identity (the scaled path of
    /// `check_if_has_translation`): task B.3.
    pub fn calculate_regenerated(&mut self, calc: &RegeneratedCalc) -> i32 {
        for &g in &calc.dependees {
            assert!(
                self.geometry(g).kind == GeometryKind::POINT,
                "calculate_regenerated (0xb63ee0) of a dependee of the geometry type {} comes with task B.3",
                self.geometry(g).kind.0
            );
        }
        // With no point B (one point, or the points near A), no line, and no scale, the result is 0x10000 (0xb63f66).
        let (Some(first), Some(second)) = self.two_furthest_points(calc) else {
            return 0x1_0000;
        };
        let mut t = Transform2d::IDENTITY;
        assert!(
            self.transform_from_two_points(&mut t, first, second, calc),
            "calculate_regenerated (0xb64109) of two points that give no transform comes with task B.3"
        );
        if !self.check_transform_consistent(&t, calc) || t.am_i_identity(calc.a, calc.d) {
            return 0;
        }
        let rotation = if calc.a > t.s.abs() && calc.a > t.c.abs() {
            0.0
        } else {
            d3u::maths::atan2(t.s, t.c)
        };
        // `comisd a, |rotation|` with `jbe` (0xb63fcb): a NaN rotation is a rotation.
        let rotated = crate::branch::jbe(calc.a, rotation.abs());
        // Slot 17 (+136) of the scale with a: the identity scale (kind 0) does not call it.
        if t.scale.kind() == 0 || t.scale.is_identity(calc.a) {
            if !rotated {
                return 0x1_0000;
            }
            return if self.check_if_has_translation(&t, calc) {
                0x1_8000
            } else {
                0x8000
            };
        }
        let has_translation = self.check_if_has_scaled_translation(&t, calc, rotated);
        let mut bits = i32::from((t.scale.lambda1() - 1.0).abs() > calc.a) << 17;
        if t.scale.kind() == 2 && (t.scale.lambda2() - 1.0).abs() > calc.a {
            bits |= 0x20_0000;
        }
        if rotated {
            bits |= 0x4_0000;
        }
        if has_translation {
            bits |= 0x8_0000;
        }
        bits
    }

    /// `DCM2_underdef_g_status_calc::check_if_has_translation(T, true, rotated)` (0xb635d0) of a transform with a
    /// scale that is not the identity: `true` if no point is the fixed point of T. O(n) in the n points.
    ///
    /// 1. d becomes `maxsd(L, d)` with the linear resolution L, and v = −((0, 0) + (tx, ty)).
    /// 2. With a > |c| (`ucomisd` with `cmova`, thus a NaN keeps it), `rotated` becomes `false`.
    /// 3. λ is slot 28 of the scale (λ1), and q = (λ + λ)·c − λ·λ − 1.0.
    /// 4. If E > |q| (manager globals +104) or `rotated` is `false`: v becomes v · (1.0 / (λ − 1.0)).
    /// 5. Else w = v − λ·(c·v.x − s·v.y, c·v.y + s·v.x) (`addsubpd`), and e = −2.0·log10(|λ − 1.0|). With f =
    ///    −log10(1.0 − c) if 1.0 > c, else 15.0: the exponent x is −0.0 if e < 0 and c is not less than 1.0, else
    ///    −(15.0 − max(f, e)) with e = 0 for e < 0 (`comisd f, e` with `ja` selects f). Then 10^x · 10.0 replaces
    ///    d if it is more, and v becomes w / q.
    /// 6. Each point from index 0 (slot 50): `false` if d is more than |length(p − v)| (`comisd` with `ja`). Else the
    ///    result is `true`.
    ///
    /// Measured with `gdb` in `cad_22306_30` (the iso scale of kind 1, with `rotated` false): step 4.
    ///
    /// # Panics
    ///
    /// For an orthogonal scale (kind 2), whose slot 28 the port does not measure (task B.3).
    fn check_if_has_scaled_translation(&self, t: &Transform2d, calc: &RegeneratedCalc, rotated: bool) -> bool {
        use d3u::maths::{log10, pow};
        assert!(
            t.scale.kind() == 1,
            "check_if_has_translation (0xb635d0) of a transform with the scale kind {} comes with task B.3",
            t.scale.kind()
        );
        let linear = self.globals.resolutions.linear;
        let mut d = if linear > calc.d { linear } else { calc.d };
        let mut v = (Vec2::new(0.0, 0.0) + Vec2::new(t.tx, t.ty)) * -1.0;
        let rotated = rotated && crate::branch::jbe(calc.a, t.c.abs());
        let lambda = t.scale.lambda1();
        let q = (lambda + lambda) * t.c - lambda * lambda - 1.0;
        if self.globals.resolutions.relative > q.abs() || !rotated {
            v = v * (1.0 / (lambda - 1.0));
        } else {
            let turned = Vec2::new(t.c * v.x - t.s * v.y, t.c * v.y + t.s * v.x);
            let w = v - Vec2::new(turned.x * lambda, turned.y * lambda);
            let e = -2.0 * log10((lambda - 1.0).abs());
            let exponent = if 0.0 > e && crate::branch::jbe(1.0, t.c) {
                -0.0
            } else {
                let e = if 0.0 > e { 0.0 } else { e };
                let f = if 1.0 > t.c { -log10(1.0 - t.c) } else { 15.0 };
                -(if f > e { 15.0 - f } else { 15.0 - e })
            };
            let bound = pow(10.0, exponent) * 10.0;
            if bound > d {
                d = bound;
            }
            v = Vec2::new(w.x / q, w.y / q);
        }
        calc.dependees
            .iter()
            .all(|&g| crate::branch::jbe(d, (self.dependee_point(g) - v).length().abs()))
    }

    /// `DCM2_underdef_g_status_calc::check_if_has_translation(T, false, true)` (0xb635d0) of a geometry vector of
    /// points: `true` if no point is the centre of the rotation of T. O(n) in the n points.
    ///
    /// 1. d becomes `maxsd(L, d)` with the linear resolution L (manager globals +88). The original writes it into the
    ///    calculator (+40), and the caller reads no d after the call.
    /// 2. v = −((0, 0) + (tx, ty)).
    /// 3. With E (manager globals +104) not more than |s|: x = 1.0 if s is more than 1.0, else `maxsd(−1.0, s)`. Then
    ///    t = `tan(asin(x) × 0.5)`, and the centre is ((−v.x) × 0.5 − v.y / (t + t), v.x / (t + t) − v.y × 0.5).
    /// 4. Each point from index 0 (slot 50, `value(true)`, in the present state): `false` if d is more than |length(p
    ///    − centre)| (`comisd` with `ja`). Else the result is `true`.
    ///
    /// # Panics
    ///
    /// For E more than |s| (the result |v| > L, 0xb63a38, task B.3).
    pub fn check_if_has_translation(&self, t: &Transform2d, calc: &RegeneratedCalc) -> bool {
        let linear = self.globals.resolutions.linear;
        let d = if linear > calc.d { linear } else { calc.d };
        let v = (Vec2::new(0.0, 0.0) + Vec2::new(t.tx, t.ty)) * -1.0;
        assert!(
            crate::branch::jbe(self.globals.resolutions.relative, t.s.abs()),
            "check_if_has_translation (0xb63a38) of a transform with no sine comes with task B.3"
        );
        let x = if t.s > 1.0 {
            1.0
        } else {
            crate::system::prepare::maxsd(-1.0, t.s)
        };
        let half = d3u::maths::tan(d3u::maths::asin(x) * 0.5);
        let two = half + half;
        let centre = Vec2::new((-v.x) * 0.5 - v.y / two, v.x / two - v.y * 0.5);
        calc.dependees
            .iter()
            .all(|&g| crate::branch::jbe(d, (self.dependee_point(g) - centre).length().abs()))
    }

    /// `DCM2_underdef_g_status_calc::get_two_furthest_points(&A, &B, null, true)` (0xb63ab0) of a geometry vector of
    /// points: the two points that are farthest apart, in the walk of the vector from index 0. O(n).
    ///
    /// The first point becomes A. For each next point v, a point near A (`d > |pA.x − v.x|` and `d > |pA.y − v.y|`,
    /// `comisd` with `jbe` and `ja`, the skip at 0xb63bd1) does not count. Else s1 = (pA.y − v.y)² + (pA.x − v.x)².
    /// With no B, v becomes B with the best value s1 (0xb63d60). Else s2 is the squared length of pB − v:
    ///
    /// - s1 > s2 (`comisd` with `jbe` at 0xb63c18): v replaces B if s1 > best (0xb63d90).
    /// - Else (also a NaN): v replaces A if s2 > best (0xb63d10), and the best value becomes s2.
    ///
    /// `gdb` measured the arms of B in `b3_comsol_spline` and `x2_comsol_spline`. The skip and the replace of A are
    /// from the disassembly.
    #[must_use]
    pub fn two_furthest_points(&self, calc: &RegeneratedCalc) -> (Option<Id<GNode>>, Option<Id<GNode>>) {
        let d = calc.d;
        let mut first: Option<(Id<GNode>, Vec2)> = None;
        let mut second: Option<(Id<GNode>, Vec2)> = None;
        let mut best = 0.0;
        for &g in &calc.dependees {
            let v = self.dependee_point(g);
            let Some((_, pa)) = first else {
                first = Some((g, v));
                continue;
            };
            let dx = pa.x - v.x;
            let dy = pa.y - v.y;
            if d > dx.abs() && d > dy.abs() {
                continue;
            }
            let s1 = (dy * dy) + (dx * dx);
            let Some((_, pb)) = second else {
                second = Some((g, v));
                best = s1;
                continue;
            };
            let s2 = (pb - v).length_squared();
            if s1 > s2 {
                if s1 > best {
                    second = Some((g, v));
                    best = s1;
                }
            } else if s2 > best {
                first = Some((g, v));
                best = s2;
            }
        }
        (first.map(|(g, _)| g), second.map(|(g, _)| g))
    }

    /// `DCM2_underdef_g_status_calc::get_transform_from_two_points(T, A, B, null)` (0xb620c0) of two points. Return
    /// `true` and write T. O(1).
    ///
    /// The values of A and of B come from [`Self::point_and_jiggled`] (A, then B). L1 = |length(pA − pB)| and L2 =
    /// |length(pA' − pB')| (`D3U_vec2::length`, 0xb5f680). If `d > |L1 − L2|` (`comisd` with `ja`), T is
    /// [`rigid_trf_two_points`], else [`iso_trf_two_points`], copied with `DCM2_transform_2d::operator=`. The state
    /// `at` that the original sets before the lengths (0xb622aa) has no effect on the vector operations.
    ///
    /// # Panics
    ///
    /// For `d > L1` or `d > L2` (the result `false`, 0xb622e6 and 0xb6231f): task B.3.
    pub fn transform_from_two_points(
        &mut self,
        t: &mut Transform2d,
        first: Id<GNode>,
        second: Id<GNode>,
        calc: &RegeneratedCalc,
    ) -> bool {
        let (pa, pa1) = self.point_and_jiggled(first, calc.at);
        let (pb, pb1) = self.point_and_jiggled(second, calc.at);
        let d = calc.d;
        // `comisd d, L` with `ja` to the result `false`: a NaN length goes on.
        let l1 = (pa - pb).length().abs();
        assert!(
            crate::branch::jbe(d, l1),
            "get_transform_from_two_points (0xb622e6) of two points nearer than d comes with task B.3"
        );
        let l2 = (pa1 - pb1).length().abs();
        assert!(
            crate::branch::jbe(d, l2),
            "get_transform_from_two_points (0xb6231f) of two jiggled points nearer than d comes with task B.3"
        );
        let generated = if d > (l1 - l2).abs() {
            rigid_trf_two_points(pa, pb, pa1, pb1)
        } else {
            iso_trf_two_points(pa, pb, pa1, pb1)
        };
        t.copy_from(&generated);
        true
    }

    /// `DCM2_underdef_g_status_calc::check_transform_consistent(T)` (0xb62c40) of a geometry vector of points: `true` if
    /// T moves each point onto its jiggled value to the distance d. O(n).
    ///
    /// For each point from index 0: (p, p') from [`Self::point_and_jiggled`], then `false` if
    /// length(T(p) − p') > d (`DCM2_transform_2d::apply(DCM2_vec_2d *)`, 0xb18e00, and `comisd` with `ja`). The
    /// direction (`get_direction_and_jiggled`, 0xb60120) and the scale (`get_scale_and_jiggled`, 0xb602c0) of a point
    /// give `false`, and a point (a type 3 or less) has no transform test.
    ///
    /// # Panics
    ///
    /// For a scale of T with λ1 (slot 28) exactly 0 (the result `false` at 0xb62c67): task B.3.
    pub fn check_transform_consistent(&mut self, t: &Transform2d, calc: &RegeneratedCalc) -> bool {
        assert!(
            t.scale.kind() == 0 || t.scale.lambda1() != 0.0,
            "check_transform_consistent (0xb62c67) of a transform with the scale 0 comes with task B.3"
        );
        for &g in &calc.dependees {
            let (p, jiggled) = self.point_and_jiggled(g, calc.at);
            if (t.apply(p) - jiggled).length() > calc.d {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::Partition;
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::test_app::{Shape, TestApp};

    /// Uniform cubic knots: no end is clamped, thus the spline gets only the four DEPENDENCE bonds.
    const UNIFORM: [f64; 8] = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];

    /// The threshold d of the measured calls: 1000·E (0x3d83880000000000).
    const D: f64 = f64::from_bits(0x3d83_8800_0000_0000);

    /// The state of the jiggled compute in the post mode: slot 2.
    const AT: ApplyState = ApplyState(12);

    /// Make a vector from the bits of its coordinates.
    fn bits(x: u64, y: u64) -> Vec2 {
        Vec2::new(f64::from_bits(x), f64::from_bits(y))
    }

    /// A free spline of four point g nodes (the COMSOL form 0x3c7) after `process_spline_g_nodes`. The first and the
    /// last point are fixed. Return the system, the partition, the spline, and the points.
    fn processed() -> (System<TestApp>, Id<Partition>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]].iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        s.fix(points[0]);
        s.fix(points[3]);
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 3,
            cp_n: 4,
            knots: &UNIFORM,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        assert!(s.partition());
        let p = s.partition_of(g);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.process_spline_g_nodes(p));
        (s, p, g, points)
    }

    /// Move the jiggled value (slot 2) of a point by a translation.
    fn jiggle(s: &mut System<TestApp>, g: Id<GNode>, tx: f64, ty: f64) {
        let geometry = s.g_nodes[g].geometry;
        s.geometries[geometry].slots.slots[2] = Transform2d {
            tx,
            ty,
            ..Transform2d::IDENTITY
        };
    }

    #[test]
    fn the_isotropic_transform_of_two_points_gives_the_measured_bits() {
        // The first call of x2_comsol_spline (abort count 597).
        let a = bits(0x4011_9999_9999_999a, 0);
        let a1 = bits(0x4011_9a6e_1d2c_518c, 0x3f51_9747_8c35_997f);
        let b = bits(0x400b_3333_3333_3333, 0x3fec_cccc_cccc_cccd);
        let b1 = bits(0x400b_34be_4512_2aae, 0x3fec_d7f6_8f9b_cf86);
        assert_eq!((a - b).length().to_bits(), 0x3ff5_869a_ba97_c6f8);
        let t = iso_trf_two_points(a, b, a1, b1);
        assert_eq!(t.scale, Scale::Iso(f64::from_bits(0x3ff0_00b7_ce16_d85a)));
        assert_eq!(
            [t.c, t.s, t.tx, t.ty].map(f64::to_bits),
            [
                0x3fef_ffff_fb60_4b62,
                0x3f21_33d7_c32c_4000,
                0x3f04_ad3c_aea0_0000,
                0x3f5b_0dd1_4ebf_09de
            ]
        );
        assert_eq!((t.offset_1, t.offset_2), (0.0, 0.0));
        // The `InterpolationCurve` of x2_comsol_spline (abort count 844).
        let a = bits(0x3fb9_9999_9999_999a, 0xbfb9_9999_9999_999a);
        let a1 = bits(0x3fb9_b809_e9c7_0b8a, 0xbfb9_490c_4649_6456);
        let b = bits(0x4003_3333_3333_3333, 0x3ff0_0000_0000_0000);
        let b1 = bits(0x4003_3494_fa1c_4fa1, 0x3ff0_0383_38ae_8cd0);
        assert_eq!((a - b).length().to_bits(), 0x4004_6565_5f12_2ff6);
        let t = iso_trf_two_points(a, b, a1, b1);
        assert_eq!(t.scale, Scale::Iso(f64::from_bits(0x3ff0_000c_1d9b_02ab)));
        assert_eq!(
            [t.c, t.s, t.tx, t.ty].map(f64::to_bits),
            [
                0x3fef_ffff_f881_f602,
                0x3f25_e5d0_661f_9000,
                0x3f3f_753e_da07_0800,
                0x3f54_6e3e_c8c8_0ec0
            ]
        );
    }

    #[test]
    fn the_rigid_transform_of_two_fixed_points_is_the_identity() {
        // b3_comsol_spline (abort count 246): the two fixed end points.
        let a = Vec2::new(4.0, 0.0);
        let b = Vec2::ZERO;
        let t = rigid_trf_two_points(a, b, a, b);
        assert_eq!(t, Transform2d::IDENTITY);
        // A half turn about the origin.
        let t = rigid_trf_two_points(a, b, Vec2::new(-4.0, 0.0), b);
        assert_eq!((t.c, t.s, t.tx, t.ty), (-1.0, 0.0, 0.0, 0.0));
        assert_eq!(t.apply(Vec2::new(1.0, 2.0)), Vec2::new(-1.0, -2.0));
    }

    #[test]
    fn the_furthest_points_of_the_control_points_are_the_two_ends() {
        let (s, _, g, points) = processed();
        let stack = s.stack_all_defining_dependees(g);
        let calc = RegeneratedCalc {
            d: D,
            a: D,
            at: AT,
            dependees: stack.iter().rev().copied().collect(),
        };
        // From the top of the stack: (4, 0), (3, 2), (1, 2), (0, 0). The measured b3 call gives the first and the last:
        // (3, 2) becomes B, then (1, 2) and (0, 0) replace B.
        assert_eq!(s.two_furthest_points(&calc), (Some(points[3]), Some(points[0])));
    }

    #[test]
    fn the_points_near_the_first_point_do_not_count() {
        let (s, _, g, _) = processed();
        let dependees = s.stack_all_defining_dependees(g);
        let calc = RegeneratedCalc {
            d: 10.0,
            a: D,
            at: AT,
            dependees: dependees.clone(),
        };
        assert_eq!(s.two_furthest_points(&calc), (Some(dependees[0]), None));
    }

    #[test]
    fn a_point_farther_from_the_second_point_replaces_the_first() {
        let (s, _, _, points) = processed();
        let calc = |dependees| RegeneratedCalc {
            d: D,
            a: D,
            at: AT,
            dependees,
        };
        // (0, 0) is A and (4, 0) is B with 16. For (1, 2), s1 = 5 is not more than s2 = 13, and 13 is not more than 16.
        let order = calc(vec![points[0], points[3], points[1]]);
        assert_eq!(s.two_furthest_points(&order), (Some(points[0]), Some(points[3])));
        // (1, 2) is A and (0, 0) is B with 5. For (4, 0), s1 = 13 is not more than s2 = 16: (4, 0) replaces A.
        let order = calc(vec![points[1], points[0], points[3]]);
        assert_eq!(s.two_furthest_points(&order), (Some(points[3]), Some(points[0])));
    }

    #[test]
    fn regenerated_anywhere_is_true_only_for_a_free_spline() {
        let (s, _, g, points) = processed();
        assert!(s.regenerated_anywhere(g));
        assert!(!s.regenerated_anywhere(points[1]));
    }

    #[test]
    fn a_fixed_spline_with_no_split_child_is_not_regenerated_anywhere() {
        let (mut s, _, g, _) = processed();
        s.fix(g);
        assert!(!s.regenerated_anywhere(g));
    }

    #[test]
    #[should_panic(expected = "get_supports_basic_underdef_status (0xb4c132) of a fixed or frozen dependee")]
    fn a_fixed_control_point_with_the_status_13_stops() {
        let (mut s, _, g, points) = processed();
        s.set_node_status(points[0], UNDER_DEF);
        assert_eq!(s.spline_supports_basic_underdef_status(g, false, AT, false), (0, false));
        let _ = s.spline_supports_basic_underdef_status(g, false, AT, true);
    }

    #[test]
    fn the_solved_status_of_a_spline_with_a_jiggled_free_control_point_is_13_with_the_supports_bit() {
        let (mut s, _, g, points) = processed();
        for &cp in &points[1..3] {
            s.set_node_status(cp, UNDER_DEF);
            s.g_nodes[cp].underdefined = 16;
        }
        jiggle(&mut s, points[2], 0.25, 0.0);
        s.set_solved_status(g, false, AT);
        assert_eq!(
            (s.g_status(g), s.g_nodes[g].underdefined),
            (UNDER_DEF, UNDERDEFINED_DEPENDEE)
        );
    }

    #[test]
    fn a_jiggled_free_control_point_gives_the_bit_of_the_supports_and_no_regenerated_bit() {
        let (mut s, _, g, points) = processed();
        s.globals.apply_state = ApplyState(0);
        assert_eq!(s.spline_supports_basic_underdef_status(g, false, AT, false), (0, false));
        for &cp in &points[1..3] {
            s.set_node_status(cp, UNDER_DEF);
            s.g_nodes[cp].underdefined = 16;
        }
        assert_eq!(
            s.spline_supports_basic_underdef_status(g, false, AT, false),
            (UNDERDEFINED_DEPENDEE, false)
        );
        jiggle(&mut s, points[2], 0.25, 0.0);
        assert_eq!(
            s.regenerated_underdefined_statuses(g, false, AT, false, (D, D)),
            UNDERDEFINED_DEPENDEE,
            "the jiggled point is not on the transform of the two fixed ends"
        );
        // The rigid transform of the ends is the identity, and it moves the unjiggled points onto themselves.
        let stack = s.stack_all_defining_dependees(g);
        let calc = RegeneratedCalc {
            d: D,
            a: D,
            at: AT,
            dependees: stack.iter().rev().copied().collect(),
        };
        assert!(!s.check_transform_consistent(&Transform2d::IDENTITY, &calc));
        jiggle(&mut s, points[2], 0.0, 0.0);
        assert!(s.check_transform_consistent(&Transform2d::IDENTITY, &calc));
        assert_eq!(s.globals.apply_state, ApplyState(0), "the reads put the state back");
    }

    /// Give each point the jiggled value of a rotation by the angle `theta` about `centre` (slot 2).
    fn rotate_about(s: &mut System<TestApp>, points: &[Id<GNode>], theta: f64, centre: Vec2) {
        let (c, sn) = (d3u::maths::cos(theta), d3u::maths::sin(theta));
        let moved = Vec2::new(c * centre.x - sn * centre.y, sn * centre.x + c * centre.y);
        for &g in points {
            let geometry = s.g_nodes[g].geometry;
            s.geometries[geometry].slots.slots[2] = Transform2d {
                c,
                s: sn,
                tx: centre.x - moved.x,
                ty: centre.y - moved.y,
                ..Transform2d::IDENTITY
            };
        }
    }

    #[test]
    fn a_consistent_transform_with_no_move_gives_no_bit() {
        let (mut s, _, g, points) = processed();
        s.set_node_status(points[1], UNDER_DEF);
        s.g_nodes[points[1]].underdefined = 16;
        assert_eq!(
            s.regenerated_underdefined_statuses(g, false, AT, false, (D, D)),
            UNDERDEFINED_DEPENDEE
        );
    }

    #[test]
    fn a_rotation_gives_the_bits_of_its_centre() {
        // The centre of the rotation is the first control point: the label 54 gives 0x8000. Else 0x18000.
        let (mut s, _, g, points) = processed();
        s.set_node_status(points[1], UNDER_DEF);
        s.g_nodes[points[1]].underdefined = 16;
        rotate_about(&mut s, &points, 0.001, Vec2::new(0.0, 0.0));
        assert_eq!(
            s.regenerated_underdefined_statuses(g, false, AT, false, (D, D)),
            UNDERDEFINED_DEPENDEE | 0x8000
        );
        rotate_about(&mut s, &points, 0.001, Vec2::new(10.0, 10.0));
        assert_eq!(
            s.regenerated_underdefined_statuses(g, false, AT, false, (D, D)),
            UNDERDEFINED_DEPENDEE | 0x1_8000
        );
    }

    #[test]
    #[should_panic(expected = "check_if_has_translation (0xb63a38) of a transform with no sine")]
    fn a_translation_with_no_sine_stops() {
        let (s, _, _, points) = processed();
        let calc = RegeneratedCalc {
            d: D,
            a: D,
            at: AT,
            dependees: points,
        };
        let t = Transform2d {
            tx: 1.0,
            ..Transform2d::IDENTITY
        };
        let _ = s.check_if_has_translation(&t, &calc);
    }

    #[test]
    #[should_panic(expected = "of the rigidity 4 come with task B.5")]
    fn a_bi_scalable_spline_stops() {
        let (mut s, _, g, _) = processed();
        s.spline_mut(g).rigidity = 4;
        let _ = s.spline_supports_basic_underdef_status(g, false, AT, false);
    }
}
