//! The reads of the copy of a curve (`DCM2_copy_parametric`, 0x260 bytes, vtable 0xdde850) in a bond.
//!
//! `DCM_add_copy_g` makes a copy node of the type 4 with a `DCM2_copy_parametric` geometry (refer to
//! [`crate::system::copy`]). The copy keeps no curve of its own. Each read of a point, a derivative, a value, or a
//! direction reads its original (the geometry +504) in the present view, and then applies the copy transform of slot
//! 125 (`DCM2_copy_parametric::copy_transform`, 0x5d21c0). That transform moves the original from its present position
//! and direction to the frame that the copy keeps (+568 and +584), and then applies the transform of the present state
//! of the copy.
//!
//! The original is the geometry of a different g node of the system. A bond geometry of the port is a value, thus the
//! copy holds a reference to the system ([`CopyOriginals`]), which gives the bond geometry of the original at each
//! read, as the pointer +504 of the original does.

use d3u::geom::Vec2;

use super::geometry::{BondGeometry, ViewContext};
use super::parametric::Wanted;
use super::spline_root::CurveDerivatives;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::copy::CopyParametric;
use crate::system::nodes::GNode;

/// The source of the bond geometry of the original of a copy: the system of the copy.
pub trait CopyOriginals {
    /// The bond geometry of the g node `g` (`System::bond_geometry`).
    fn original_geometry(&self, g: Id<GNode>) -> BondGeometry<'_>;
}

/// The copy of a curve that a bond reads: the fields of the `DCM2_copy_parametric`, the g node of its original, and
/// the system that gives the geometry of the original.
///
/// The original reads the copy through the pointer of the geometry. Thus two references are equal if they borrow the
/// same copy data.
#[derive(Clone, Copy)]
pub struct CopyRef<'a> {
    /// The fields +512 thru +600 of the copy
    pub data: &'a CopyParametric,
    /// The g node of the original (the copy node +528, whose geometry is the copy geometry +504)
    pub original: Id<GNode>,
    /// The system of the copy
    pub source: &'a dyn CopyOriginals,
    /// L, the linear resolution of the manager globals (+88), which `copy_transform` gives to `then_rotate`
    pub linear: f64,
}

impl PartialEq for CopyRef<'_> {
    /// Compare the addresses of the two copies, not their contents. O(1).
    fn eq(&self, other: &Self) -> bool {
        core::ptr::eq(self.data, other.data)
    }
}

impl core::fmt::Debug for CopyRef<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("CopyRef")
            .field("data", self.data)
            .field("original", &self.original)
            .field("linear", &self.linear)
            .finish_non_exhaustive()
    }
}

// A panic of the port stops the process, and a test that catches a panic of a construction does not read the curve
// after it. Thus a reference to a copy is unwind safe, as the other parts of a bond geometry.
impl core::panic::UnwindSafe for CopyRef<'_> {}
impl core::panic::RefUnwindSafe for CopyRef<'_> {}

/// The rotation of a transform alone, as the copy applies it to a derivative with packed instructions:
/// `((y·s) + (x·c), (y·c) + (x·(−s)))`. O(1).
fn rotate(t: &Transform2d, d: Vec2) -> Vec2 {
    Vec2::new((d.y * t.s) + (d.x * t.c), (d.y * t.c) + (d.x * -t.s))
}

/// The same context in the state 0: a read with `transformed` false of a geometry that is not a copy gives the value
/// of the read in the state 0.
const fn untransformed(ctx: &ViewContext) -> ViewContext {
    ViewContext {
        state: ApplyState(0),
        ..*ctx
    }
}

impl<'a> BondGeometry<'a> {
    /// The copy that the geometry borrows. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not a copy of a curve.
    #[must_use]
    pub fn copy_curve(&self) -> CopyRef<'a> {
        self.copy_parametric
            .expect("the geometry of a copy borrows its copy data (BondGeometry::copy_parametric)")
    }

    /// The geometry of the original of a copy: slot 302 (`copy_parent`, 0x5d2170) of the copy. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not a copy of a curve.
    #[must_use]
    pub fn copy_original(&self) -> BondGeometry<'a> {
        let copy = self.copy_curve();
        copy.source.original_geometry(copy.original)
    }

    /// Slot 125, `DCM2_copy_parametric::copy_transform(T, transformed)` (0x5d21c0). Return the result and T. O(1),
    /// plus the reads of the original.
    ///
    /// A copy whose transform of the application is not rigid (the byte +600) gives the transform +512 and 1. Else
    /// T starts as the identity with the translation P − V, where P is the position of the copy (+568) and V is slot
    /// 169 of the original (`value(true)`). Then `then_rotate(P, D × E, D · E, L, A, E)` (0xb199c0) turns T around P,
    /// where D is the direction of the copy (+584) and E is slot 172 of the original (`direction(true, true)`). Thus T
    /// moves the original from its present frame to the frame of the copy. With `transformed` in a state that is not
    /// 0, T becomes the transform of the present state of the copy after T (`DCM2_transform_2d::apply(T, A, E,
    /// false)`, 0xb194e0). The result is 2.
    ///
    /// # Panics
    ///
    /// For the panics of the reads of the original.
    #[must_use]
    pub fn copy_transform(&self, ctx: &ViewContext, transformed: bool) -> (i32, Transform2d) {
        let copy = self.copy_curve();
        let data = copy.data;
        if data.not_rigid {
            return (1, data.transform);
        }
        let original = self.copy_original();
        let value = original.value(ctx);
        let direction = original.direction(ctx);
        let mut t = Transform2d::IDENTITY;
        t.set_translation(data.position - value);
        let u = data.direction.cross(direction);
        let v = data.direction.dot(direction);
        t.then_rotate_composed(data.position, u, v, copy.linear, ctx.angular, ctx.epsilon);
        if transformed && ctx.state.0 != 0 {
            self.transform(ctx)
                .compose_onto(&mut t, ctx.angular, ctx.epsilon, false);
        }
        (2, t)
    }

    /// Slot 61, `DCM2_copy_parametric::parametric_evaluator(t, P, P′, P″, null, transformed, side, false)` (0x5d2c50),
    /// for the outputs `wanted`. The outputs that the caller does not want are zero. O(1), plus the reads of the
    /// original.
    ///
    /// Slot 61 of the original gives the outputs at t with `transformed` true and the same side. Then T of slot 125
    /// (`copy_transform(T, transformed)`) moves P (`apply` with the tolerance E), and the derivatives get only the
    /// rotation of T.
    ///
    /// # Panics
    ///
    /// For the panics of the evaluator of the original ([`Self::curve_evaluator`]).
    #[must_use]
    pub fn copy_evaluator(
        &self,
        ctx: &ViewContext,
        t: f64,
        transformed: bool,
        side: i32,
        wanted: Wanted,
    ) -> CurveDerivatives {
        let original = self.copy_original();
        let mut out = original.curve_evaluator(ctx, t, true, side, wanted);
        let (_, tr) = self.copy_transform(ctx, transformed);
        let [want_p, want_d1, want_d2] = wanted;
        if want_p {
            out.point = tr.apply_with_tolerance(out.point, ctx.epsilon);
        }
        if want_d1 {
            out.first = rotate(&tr, out.first);
        }
        if want_d2 {
            out.second = rotate(&tr, out.second);
        }
        out
    }

    /// Slot 169, `DCM2_copy_parametric::value(transformed)` (0x5d2600): slot 169 of the original with `true`, moved by
    /// T of slot 125 (`copy_transform(T, transformed)`, then `apply` with the tolerance E). O(1), plus the reads of the
    /// original.
    ///
    /// # Panics
    ///
    /// For the panics of the reads of the original.
    #[must_use]
    pub fn copy_value(&self, ctx: &ViewContext, transformed: bool) -> Vec2 {
        let p = self.copy_original().value(ctx);
        let (_, tr) = self.copy_transform(ctx, transformed);
        tr.apply_with_tolerance(p, ctx.epsilon)
    }

    /// Slot 65, `DCM2_copy_parametric::parametric_direction(transformed, normalise)` (0x5d28b0): slot 65 of the
    /// original with `(true, false)`, turned by the rotation of T of slot 125 (`copy_transform(T, transformed)`), then
    /// `D3U_vec2::normalise` with `normalise`. Slot 172 (`DCM2_copy_parametric::direction`, 0x5d20e0) is slot 65 with
    /// the same arguments. O(1), plus the reads of the original.
    ///
    /// # Panics
    ///
    /// For the panics of slot 65 of the original ([`Self::curve_parametric_direction`]).
    #[must_use]
    pub fn copy_direction(&self, ctx: &ViewContext, transformed: bool, normalise: bool) -> Vec2 {
        let d = self.copy_original().curve_parametric_direction(ctx, true, false);
        let (_, tr) = self.copy_transform(ctx, transformed);
        let d = rotate(&tr, d);
        if normalise { d.normalised() } else { d }
    }

    /// Slot 61 (`parametric_evaluator(t, P, P′, P″, null, transformed, side, false)`) of a curve, for the outputs
    /// `wanted`. The outputs that the caller does not want are zero. O(p²) in the degree of a spline.
    ///
    /// - A parametric curve of the application: [`Self::parametric_app_evaluator`], or [`Self::copy_evaluator`] for a
    ///   copy.
    /// - A spline: [`Self::spline_evaluator`].
    /// - A conic: [`Self::conic_evaluator`], which reads no side.
    ///
    /// # Panics
    ///
    /// For the other types (the copy of an offset curve comes with task C.1kj), and for the panics of the evaluators.
    #[must_use]
    pub fn curve_evaluator(
        &self,
        ctx: &ViewContext,
        t: f64,
        transformed: bool,
        side: i32,
        wanted: Wanted,
    ) -> CurveDerivatives {
        let all = match self.kind {
            GeometryKind::PARAMETRIC => return self.parametric_app_evaluator(ctx, t, transformed, side, wanted),
            GeometryKind::SPLINE => self.spline_evaluator(ctx, t, transformed, side),
            GeometryKind::CONIC => self.conic_evaluator(ctx, t, transformed),
            kind => panic!(
                "slot 61 (parametric_evaluator) of the original of a copy of the type {} (DCM2_copy_parametric, \
                 0x5d2c50) comes with task C.1kj",
                kind.0
            ),
        };
        let [want_p, want_d1, want_d2] = wanted;
        let keep = |w: bool, v: Vec2| if w { v } else { Vec2::ZERO };
        CurveDerivatives {
            point: keep(want_p, all.point),
            first: keep(want_d1, all.first),
            second: keep(want_d2, all.second),
        }
    }

    /// Slot 65 (`parametric_direction(transformed, normalise)`) of a curve: [`Self::spline_direction`] for a spline,
    /// and [`Self::copy_direction`] for a copy. O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the other types: slot 65 of a parametric curve of the application (0x771b40) and of a conic (0x305880)
    /// with these arguments come with task C.1kj.
    #[must_use]
    pub fn curve_parametric_direction(&self, ctx: &ViewContext, transformed: bool, normalise: bool) -> Vec2 {
        if self.copy_parametric.is_some() {
            return self.copy_direction(ctx, transformed, normalise);
        }
        match self.kind {
            GeometryKind::SPLINE => self.spline_direction(ctx, transformed, normalise),
            kind => panic!(
                "slot 65 (parametric_direction) of the original of a copy of the type {} (DCM2_copy_parametric, \
                 0x5d28b0) comes with task C.1kj",
                kind.0
            ),
        }
    }

    /// The position (+568) and the direction (+584) of the frame of a copy:
    /// `DCM2_copy_parametric::initialise_coordinate_system` (0x5d3900) with the transform `transform` (+512) of the
    /// application. O(1), plus the reads of the original.
    ///
    /// The original (slot 114 of the geometry +504, `offset_parent`, which is the geometry itself for a curve that is
    /// not an offset) gives slot 169 with `false` and slot 172 with `(false, true)`. The position is that value moved
    /// by the transform (`apply` with the tolerance E), and the direction is that direction turned by the rotation
    /// (c, s) of the transform: `((s·y) + (c·x), (c·y) + ((−s)·x))` with packed instructions.
    ///
    /// # Panics
    ///
    /// For the panics of the reads of the original.
    #[must_use]
    pub fn copy_frame(&self, ctx: &ViewContext, transform: &Transform2d) -> (Vec2, Vec2) {
        let original = self.copy_original();
        let state_0 = untransformed(ctx);
        let position = transform.apply_with_tolerance(original.value(&state_0), ctx.epsilon);
        let d = original.direction(&state_0);
        let direction = Vec2::new(
            (transform.s * d.y) + (transform.c * d.x),
            (transform.c * d.y) + ((-transform.s) * d.x),
        );
        (position, direction)
    }
}
