//! The geometry of a bond and its transformed reads (notes sections 94.4 and 110.5).
//!
//! A construction reads the geometry in the present view: the cached value of the application, with the
//! transform that the apply-transforms state selects. Then it writes a transform. Some constructions apply a
//! transform to a copy of a geometry and read the copy again. Thus a bond keeps each geometry as its cached
//! value and its five transform slots, and evaluates each read on demand.
//!
//! The original reads through the frustum each time when manager globals byte +146 is set and the geometry
//! has a frustum (byte +32 AND 7). This module does not port that path.
//!
//! A geometry with no cache (the plain `DCM2_geometry` of a part child) calls the application at each read of its
//! value: `line_base_point` (0x5b71c0) and `line_direction` (0x5b99e0). A construction of the port is a pure function,
//! thus it cannot call the application. Each read of such a geometry goes into the read log of this thread
//! ([`record_frustum_read`]) with the value that the read used. The system sends the callbacks of the log, in their
//! order, before its next callback (`System::send_frustum_reads`), and makes sure that each answer is that value.

use std::cell::RefCell;

use d3u::geom::Vec2;
use dcm_types::AppPtr;

use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::transform::{Scale, Transform2d};
use crate::model::view::{ApplyState, TransformSlots};

/// The values of the globals that a read or a write of a geometry uses.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ViewContext {
    /// The apply-transforms state (g2 globals +0). The state 0 reads the cached value with no transform.
    pub state: ApplyState,
    /// A, the angular resolution (manager globals +96): the tolerance of the composition of two transforms
    pub angular: f64,
    /// E, 10 epsilon (manager globals +104): the tolerance of the composition and of the scale
    pub epsilon: f64,
    /// The byte at g2 globals +9: the `renorm` argument of a write of a transform slot
    pub renorm: bool,
}

/// One read of a geometry with no cache: the application callback that the original calls, the application
/// pointer, and the raw value that the port used for the read.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum FrustumRead {
    /// `DCM_line_point` from `DCM2_geometry::line_base_point` (0x5b71c0): the base point
    LinePoint(AppPtr, Vec2),
    /// `DCM_line_direction` from `DCM2_geometry::line_direction` (0x5b99e0): the direction before the transform and
    /// before `D3U_normalise`
    LineDirection(AppPtr, Vec2),
}

thread_local! {
    /// The reads of the geometries with no cache that the system did not send yet, in their order
    static FRUSTUM_READS: RefCell<Vec<FrustumRead>> = const { RefCell::new(Vec::new()) };
}

/// Add one read of a geometry with no cache to the read log of this thread. O(1) amortized.
pub fn record_frustum_read(read: FrustumRead) {
    FRUSTUM_READS.with(|log| log.borrow_mut().push(read));
}

/// Remove all reads from the read log of this thread, and return them in their order. O(1).
#[must_use]
pub fn take_frustum_reads() -> Vec<FrustumRead> {
    FRUSTUM_READS.with(|log| std::mem::take(&mut *log.borrow_mut()))
}

/// The number of reads in the read log of this thread. O(1).
#[must_use]
pub fn frustum_read_count() -> usize {
    FRUSTUM_READS.with(|log| log.borrow().len())
}

/// Remove the reads `range` from the read log of this thread, and return them in their order. O(r) in the reads.
///
/// # Panics
///
/// If the range is not in the log.
pub fn remove_frustum_reads(range: std::ops::Range<usize>) -> Vec<FrustumRead> {
    FRUSTUM_READS.with(|log| log.borrow_mut().drain(range).collect())
}

/// A copy of the reads `range` of the read log of this thread, in their order. O(r) in the reads.
///
/// # Panics
///
/// If the range is not in the log.
#[must_use]
pub fn frustum_reads_of(range: std::ops::Range<usize>) -> Vec<FrustumRead> {
    FRUSTUM_READS.with(|log| log.borrow()[range].to_vec())
}

/// One geometry of a bond: the type, the cached value, and the five transform slots.
///
/// The original keeps the cached value of a point at +392, of a line at +424 (the base point) and +440 (the
/// direction), and of a circle at +424 (the centre) and +440 (the radius). The transform slots are at +56
/// thru +335.
///
/// The lifetime `'a` is the lifetime of the spline curve that the geometry borrows from its system
/// ([`Self::spline`]). A geometry with no spline can have each lifetime, for example `'static`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BondGeometry<'a> {
    /// The type (+24)
    pub kind: GeometryKind,
    /// The cached value of the application
    pub value: GeometryValue,
    /// The five transform slots
    pub slots: TransformSlots,
    /// The geometry is a `DCM2_copy_geometry`: a copy with its own transforms that reads the cached values of the
    /// geometry of the node. Only its line direction is different, refer to [`Self::line_direction`].
    pub copy: bool,
    /// The application pointer of a geometry with no cache (`Geometry::frustum_reads`), or `None`. Then
    /// [`Self::value`] holds the last answers of the application, and each read of the base point or of the
    /// direction goes into the read log ([`record_frustum_read`]).
    pub frustum: Option<AppPtr>,
    /// The curve of a spline, borrowed from the spline data of the system, or `None`. The original reads the curve
    /// through the pointer of the geometry. Refer to [`super::spline_root`].
    pub spline: Option<super::spline_root::SplineRef<'a>>,
    /// The base curve and the distance of an offset curve, or `None`. The value of an offset curve is the value of its
    /// base curve. Refer to [`super::offset`].
    pub offset: Option<super::offset::OffsetCurve<'a>>,
    /// The curve of the active cache of a conic (the pointer +720, else "app-con"), borrowed from the conic data of the
    /// system, or `None`. Refer to [`ConicRef`].
    pub conic: Option<ConicRef<'a>>,
    /// The parametric curve of the application, borrowed from the system with the application, or `None`. Refer to
    /// [`super::parametric::ParametricRef`].
    pub parametric: Option<super::parametric::ParametricRef<'a>>,
    /// The copy of a curve (`DCM2_copy_parametric`), with the system that gives its original, or `None`. A copy also
    /// has [`Self::parametric`] for its `DCM2_parametric` part. Refer to [`super::copy_parametric`].
    pub copy_parametric: Option<super::copy_parametric::CopyRef<'a>>,
    /// The identity of the geometry of the system (the slot of the geometry in the arena of the system), or `None`
    /// for a geometry that a construction or a test makes. The original compares the pointers of two geometries
    /// (for example the partners +8 of two bonds in `DCM2_r_pp_papa`, 0x78bbc0): two bond geometries of one system
    /// geometry have the same identity.
    pub identity: Option<usize>,
}

/// The conic that a bond reads: the curve of the active cache of the `DCM2_conic`, borrowed from the conic data of the
/// system, and Lg, the linear accuracy of the g2 globals (+88), which the conic reads through its pointer +8.
///
/// The original reads the curve through the pointer of the geometry. Thus two references are equal if they borrow the
/// same curve (refer to the [`PartialEq`] implementation).
#[derive(Clone, Copy, Debug)]
pub struct ConicRef<'a> {
    /// The rational Bezier curve
    pub curve: &'a crate::model::conic::CcCurve,
    /// Lg, the linear accuracy of the g2 globals (+88)
    pub accuracy: f64,
    /// The axis direction (+80) of the active cache, which `DCM2_conic::parametric_direction` (0x305880) reads
    pub axis_direction: Vec2,
    /// The `DCM_conic_type` of "app-con" (+616, slot 151 `conic_type`)
    pub kind: i32,
}

impl ConicRef<'_> {
    /// `DCM2_conic::bezier_conic` (slot 152, 0x307b60): `DCM2_con_2d::bezier_conic` of "app-con", that is the type
    /// (+616) not more than 2 in an unsigned compare. O(1).
    #[must_use]
    pub fn bezier(&self) -> bool {
        u32::try_from(self.kind).is_ok_and(|k| k <= 2)
    }
}

impl PartialEq for ConicRef<'_> {
    /// Compare the addresses of the two curves, not their contents. O(1).
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self.curve, other.curve)
    }
}

impl BondGeometry<'_> {
    /// Make a geometry with identity transforms that is not a copy.
    #[must_use]
    pub fn new(kind: GeometryKind, value: GeometryValue) -> Self {
        Self {
            kind,
            value,
            slots: TransformSlots::default(),
            copy: false,
            frustum: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: None,
            copy_parametric: None,
            identity: None,
        }
    }

    /// The geometry with no borrow of a spline curve. O(1).
    ///
    /// A caller that changes its system while it keeps a geometry of that system uses this form, because the borrow
    /// of a curve does not let the system change. The original keeps a pointer and has no such limit.
    ///
    /// # Panics
    ///
    /// If the geometry is a spline: `function` (at `address`) of a spline comes with task `task`.
    #[must_use]
    pub fn detached(self, function: &str, address: u32, task: &str) -> BondGeometry<'static> {
        assert!(
            self.spline.is_none(),
            "{function} ({address:#x}) of a spline comes with task {task}"
        );
        assert!(
            self.conic.is_none(),
            "{function} ({address:#x}) of a conic comes with task C.1et"
        );
        assert!(
            self.parametric.is_none(),
            "{function} ({address:#x}) of a parametric curve comes with task CB.P"
        );
        assert!(
            self.copy_parametric.is_none(),
            "{function} ({address:#x}) of the copy of a curve comes with task C.1kj"
        );
        // The detached offset of a spline, a conic, or a parametric curve keeps no base curve: an evaluation of it
        // stops at the read of the curve of its base.
        let offset = self.offset.map(|offset| super::offset::OffsetCurve {
            base_curve: super::offset::BaseCurve::default(),
            ..offset
        });
        BondGeometry {
            kind: self.kind,
            value: self.value,
            slots: self.slots,
            copy: self.copy,
            frustum: self.frustum,
            spline: None,
            offset,
            conic: None,
            parametric: None,
            copy_parametric: None,
            identity: self.identity,
        }
    }

    /// Record a read of a geometry with no cache. A geometry with a cache records nothing.
    ///
    /// # Panics
    ///
    /// If the geometry with no cache is not a line: a part child is the copy of a split node, which is a line.
    fn record(&self, read: impl FnOnce(AppPtr) -> FrustumRead) {
        if let Some(app) = self.frustum {
            assert!(
                self.kind == GeometryKind::LINE,
                "a read of a geometry of type {} with no cache (0x5b4110) is not ported: task K.3",
                self.kind.0
            );
            record_frustum_read(read(app));
        }
    }

    /// The type bit (+28): `DCM2_type_to_type_bp` (0x5b3830) of the type.
    #[must_use]
    pub fn type_bit(&self) -> u32 {
        self.kind.type_bit()
    }

    /// The alias: geometry slot 3.
    #[must_use]
    pub const fn alias(&self) -> GeometryKind {
        self.kind.class_alias()
    }

    /// The transform of the present state: `DCM2_geometry::transform` (0x5b4480).
    #[must_use]
    pub fn transform(&self, ctx: &ViewContext) -> Transform2d {
        self.slots.read(ctx.state, ctx.angular, ctx.epsilon)
    }

    /// Apply the transform of the present state to a point: `DCM2_geometry::apply_transform_to` (0x5b6f50).
    ///
    /// The code skips the transform only if it is exactly the identity: c = 1.0, s = 0.0, the two offsets and
    /// the translation 0.0 (each compare is `!=`, thus a NaN applies the transform), and a scale of kind 0, or
    /// a scale that is exactly 1.0 (scale slot 15, 0xb1b9c0 and 0xb1ba70). Else it calls
    /// `apply(p, E)` (0xb18cd0).
    #[must_use]
    pub fn apply_transform_to(&self, p: Vec2, ctx: &ViewContext) -> Vec2 {
        let t = self.transform(ctx);
        let moves = t.c != 1.0 || t.s != 0.0 || t.offset_1 != 0.0 || t.offset_2 != 0.0 || t.tx != 0.0 || t.ty != 0.0;
        let scales = match t.scale {
            Scale::Identity => false,
            Scale::Iso(lambda) => lambda != 1.0,
            Scale::Orth { lambda1, lambda2, .. } => !(lambda1 == 1.0 && lambda2 == 1.0),
        };
        if moves || scales {
            t.apply_with_tolerance(p, ctx.epsilon)
        } else {
            p
        }
    }

    /// Apply the rotation of the present state to a direction: `DCM2_geometry::apply_tr_rotation_to` (0x5b98a0).
    ///
    /// The code turns the direction only if c ≠ 1.0 or s ≠ 0.0. The packed instructions give
    /// `x' = (c·x) + (y·s)` and `y' = ((−s)·x) + (y·c)`. The scale and the translation have no effect.
    #[must_use]
    pub fn apply_rotation_to(&self, d: Vec2, ctx: &ViewContext) -> Vec2 {
        let t = self.transform(ctx);
        if t.c != 1.0 || t.s != 0.0 {
            Vec2::new((t.c * d.x) + (d.y * t.s), ((-t.s) * d.x) + (d.y * t.c))
        } else {
            d
        }
    }

    /// Apply offset 1 of the present state to a radius: `DCM2_geometry::apply_tr_offset_1_to` (0x5b86d0).
    ///
    /// The result is `o1 + r` if o1 ≠ 0.0 (thus also for a NaN o1), and `r` if not.
    #[must_use]
    pub fn apply_offset_1_to(&self, r: f64, ctx: &ViewContext) -> f64 {
        let o1 = self.transform(ctx).offset_1;
        if o1 != 0.0 { o1 + r } else { r }
    }

    /// Apply offset 2 of the present state to a value: `DCM2_geometry::apply_tr_offset_2_to` (0x5b9560).
    ///
    /// The result is `o2 + v` if o2 ≠ 0.0 (thus also for a NaN o2), and `v` if not.
    #[must_use]
    pub fn apply_offset_2_to(&self, v: f64, ctx: &ViewContext) -> f64 {
        let o2 = self.transform(ctx).offset_2;
        if o2 != 0.0 { o2 + v } else { v }
    }

    /// The two values of a 2D pattern: slot 87, `DCM2_patt2d::patt2d_values(&v1, &v2, transformed)` (0x5b9720).
    ///
    /// The values (+392, +400). With `transformed` and a state other than 0, offset 1 of the present state goes into
    /// the first value and offset 2 into the second value.
    ///
    /// # Panics
    ///
    /// If the geometry is not a 2D pattern.
    #[must_use]
    pub fn patt2d_values(&self, ctx: &ViewContext, transformed: bool) -> [f64; 2] {
        let GeometryValue::Pattern2d { values, .. } = self.value else {
            panic!(
                "patt2d_values (slot 87) of a geometry that is not a 2D pattern: {:?}",
                self.value
            );
        };
        if transformed && ctx.state.0 != 0 {
            [
                self.apply_offset_1_to(values[0], ctx),
                self.apply_offset_2_to(values[1], ctx),
            ]
        } else {
            values
        }
    }

    /// The two directions of a 2D pattern: slot 91, `DCM2_patt2d::patt2d_directions(&u1, &u2, true)` (0x5b07e0), that
    /// is slot 172 (`direction(true, true)`) of the two reference geometries in the present view. The reads of a
    /// reference with no cache go into the read log at each call ([`record_frustum_read`]), as the original asks the
    /// application at each call. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not a 2D pattern.
    #[must_use]
    pub fn patt2d_directions(&self) -> [Vec2; 2] {
        let GeometryValue::Pattern2d { directions, reads, .. } = self.value else {
            panic!(
                "patt2d_directions (slot 91) of a geometry that is not a 2D pattern: {:?}",
                self.value
            );
        };
        for read in reads.into_iter().flatten() {
            record_frustum_read(read);
        }
        directions
    }

    /// The position in the present view: slot 169, `value(true)` (`DCM2_geometry::value`, 0x5b0f50).
    ///
    /// A point gives `point_value(true)` (0x5b7a20), a line gives `line_base_point(true)` (slot 51), a circle
    /// gives `circle_centre(true)`, and an ellipse gives `ellipse_centre(true)` (slot 55). The state 0 gives the cached
    /// value with no transform. The ellipse is measured with `gdb` in `b3_cad_concentric_ellipse`: the calls of
    /// `DCM2_t_make_concentric` (state 1) and of `DCM2_t_p_p_dd` through `DCM2_copy_geometry::value` (states 4 and 12)
    /// give the cached centre. A spline and a copy of a spline give the start of the curve (`DCM2_spline::value`,
    /// 0x5dd270).
    ///
    /// # Panics
    ///
    /// For a type other than a point, a line, a circle, an ellipse, a spline, or a pattern (the other curves come with
    /// task B.3), or if the cached value does not agree with the type.
    #[must_use]
    pub fn value(&self, ctx: &ViewContext) -> Vec2 {
        if self.copy_parametric.is_some() {
            // `DCM2_copy_parametric::value(true)` (0x5d2600).
            return self.copy_value(ctx, true);
        }
        if super::spline_root::is_offset_curve(self.kind) && self.offset.is_some() {
            // `DCM2_offset_parametric::value(true)` (0x5d7ae0, also slot 169 of an offset spline) and
            // `DCM2_offset_conic::value(true)` (0x5d9be0): with the manager globals byte +19 ("use best code"), slot 169
            // of the base. Else slot 66 gives the limits (hi, lo), then Q of slot 61 at lo (Q only, `true`, the side
            // 2).
            if self.offset_curve().best_code {
                return self.offset_base().value(ctx);
            }
            let lo = self.spline_limits().lo;
            return self
                .offset_curve_evaluator(ctx, lo, true, super::spline_root::PN_DEFAULT, false)
                .point;
        }
        if self.parametric.is_some() {
            // `DCM2_parametric::value(transformed)` (0x76d280): slot 66 gives the limits (hi, lo), then P of slot 61 at
            // lo (P only, `transformed`, the side `DCM_PN_DEFAULT`). The evaluator applies the transform itself.
            let lo = self.spline_limits().lo;
            return self
                .parametric_app_evaluator(
                    ctx,
                    lo,
                    true,
                    super::spline_root::PN_DEFAULT,
                    super::parametric::POINT_ONLY,
                )
                .point;
        }
        let raw = match (self.kind, self.value) {
            (GeometryKind::POINT, GeometryValue::Point { position }) => position,
            (GeometryKind::LINE, GeometryValue::Line { point, .. }) => {
                self.record(|app| FrustumRead::LinePoint(app, point));
                point
            }
            (GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE, GeometryValue::Circle { centre, .. }) => centre,
            // `DCM2_ellipse::value` (0x43eb00) is slot 55, `ellipse_centre(true)` (0x43ea70): the centre (+536) with the
            // transform of the state.
            (GeometryKind::ELLIPSE, GeometryValue::Ellipse { .. }) => return self.ellipse_centre(ctx, true),
            // Slot 169 of `DCM2_offset_ellipse` is `DCM2_orig_offset_curve::value(a1)` (0x5d7a80): slot 169 of the base
            // curve (+392, `offset_base`) with the same flag, thus the centre of the base ellipse with its own
            // transform.
            (GeometryKind::OFFSET_ELLIPSE, GeometryValue::Ellipse { .. }) if self.offset.is_some() => {
                return self.offset_base().value(ctx);
            }
            // The type 16 is the default case: (0.0, 0.0) with no transform.
            (GeometryKind::LINEAR_PATTERN, GeometryValue::Pattern { .. }) => return Vec2::ZERO,
            // The type 17 gives slot 95, `pattern_centre(true)` (0x5b77e0): the centre (+408) with the transform.
            (GeometryKind::CIRCULAR_PATTERN, GeometryValue::Pattern { axis, .. }) => axis,
            // Slot 169 of `DCM2_spline` (read in the relocations of the vtable 0xdaad28) is `DCM2_spline::value`
            // (0x5dd270): `DCM2_bs2_curve::start` of the curve, then `apply_transform_to` in a state that is not 0. A
            // copy (`DCM2_copy_geometry::value`, 0x5b7520) reads slot 169 of the spline with `false` (the type bits
            // 0xD0000 are clear) and applies its own transform in the same way.
            (GeometryKind::SPLINE, GeometryValue::Spline) => {
                crate::system::spline_measure::spline_start(self.spline_curve().curve)
            }
            // `DCM2_conic::value(true)` (0x306080): with the byte +520 at 0 (no CONCENTRIC on the conic, refer to
            // `process_conic`) and no extension, the point of slot 62 (`smooth_evaluator`) at 0.5, then
            // `apply_transform_to` in a state that is not 0.
            (GeometryKind::CONIC, GeometryValue::Conic) => {
                let conic = self
                    .conic
                    .expect("the geometry of a conic borrows its curve (BondGeometry::conic)");
                conic.curve.evaluate(0.5).1
            }
            (kind, value) => {
                panic!("the value of a geometry of type {kind} with the value {value:?} comes with task B.3")
            }
        };
        self.transformed_point(raw, ctx)
    }

    /// The base point of a line in the present view: slot 51, `line_base_point(true)` (0x5b71c0).
    ///
    /// # Panics
    ///
    /// If the geometry is not a line.
    #[must_use]
    pub fn line_base_point(&self, ctx: &ViewContext) -> Vec2 {
        match self.value {
            GeometryValue::Line { point, .. } => {
                self.record(|app| FrustumRead::LinePoint(app, point));
                self.transformed_point(point, ctx)
            }
            other => panic!("line_base_point (slot 51) of a geometry that is not a line: {other:?}"),
        }
    }

    /// The direction of a line: slot 52, `DCM2_line::line_direction(transformed, normalise)` (0x5b9fc0).
    ///
    /// With `transformed` and a state other than 0, the rotation of the present state turns the cached direction.
    /// With `normalise`, `D3U_normalise` (0xb5f8e0) runs on the result.
    ///
    /// A copy uses `DCM2_copy_geometry::line_direction` (0x5bcd40). It gets the direction of the geometry of the node
    /// with `(false, true)`, thus the cached direction after `D3U_normalise`. Then it turns that direction with its
    /// own transforms, as the line does. Last, it calls `D3U_normalise` again and ignores `normalise`.
    ///
    /// # Panics
    ///
    /// If the geometry is not a line.
    #[must_use]
    pub fn line_direction(&self, ctx: &ViewContext, transformed: bool, normalise: bool) -> Vec2 {
        let GeometryValue::Line { direction, .. } = self.value else {
            panic!(
                "line_direction (slot 52) of a geometry that is not a line: {:?}",
                self.value
            );
        };
        self.record(|app| FrustumRead::LineDirection(app, direction));
        let mut d = if self.copy { direction.normalised() } else { direction };
        if transformed && ctx.state.0 != 0 {
            d = self.apply_rotation_to(d, ctx);
        }
        if normalise || self.copy { d.normalised() } else { d }
    }

    /// The value of a pattern: slot 86, `DCM2_pattern::pattern_value(true)` (0x5b8bb0). The value (+392), plus the
    /// offset 1 of the present state if the state is not 0 and the offset is not 0 (`apply_tr_offset_1_to`).
    ///
    /// # Panics
    ///
    /// If the geometry is not a pattern.
    #[must_use]
    pub fn pattern_value(&self, ctx: &ViewContext) -> f64 {
        let GeometryValue::Pattern { value, .. } = self.value else {
            panic!(
                "pattern_value (slot 86) of a geometry that is not a pattern: {:?}",
                self.value
            );
        };
        if ctx.state.0 != 0 {
            self.apply_offset_1_to(value, ctx)
        } else {
            value
        }
    }

    /// The direction of a linear pattern: slot 94, `DCM2_linear_pattern::pattern_direction(transformed, normalise)`
    /// (0x5ba0a0). Slot 172 (`DCM2_linear_pattern::direction`, 0x5ba130) gives the same.
    ///
    /// The axis (+408). With `transformed` and a state other than 0, the rotation of the present state turns it
    /// (`apply_tr_rotation_to`). With `normalise`, `D3U_normalise` (0xb5f8e0) runs on the result.
    ///
    /// A copy uses `DCM2_copy_geometry::pattern_direction` (0x5bcf40). It gets the direction of the geometry of the
    /// node with `(false, true)`, thus the axis after `D3U_normalise`. With `transformed`, it turns that direction with
    /// its own transforms (if the state is not 0) and calls `D3U_normalise` again, also without `normalise`. Slot 172
    /// of a copy (`DCM2_copy_geometry::direction`, 0x5bcff0) gives the same result for `(true, true)`. The two calls of
    /// `D3U_normalise` can give a result that is 1 ULP from the result of one call (the CAD seed 6729, measured with
    /// `gdb` at 0x2faa39: (`bfe47c63fe7efc98`, `bfe89544cafec8b8`), and one call gives (`…fc97`, `…c8b7`)).
    ///
    /// # Panics
    ///
    /// If the geometry is not a pattern.
    #[must_use]
    pub fn pattern_direction(&self, ctx: &ViewContext, transformed: bool, normalise: bool) -> Vec2 {
        let GeometryValue::Pattern { axis, .. } = self.value else {
            panic!(
                "pattern_direction (slot 94) of a geometry that is not a pattern: {:?}",
                self.value
            );
        };
        let axis = if self.copy { axis.normalised() } else { axis };
        let d = if transformed && ctx.state.0 != 0 {
            self.apply_rotation_to(axis, ctx)
        } else {
            axis
        };
        if normalise || (self.copy && transformed) {
            d.normalised()
        } else {
            d
        }
    }

    /// The direction in the present view: slot 172, `direction(true, true)` (`DCM2_geometry::direction`, 0x5b0bd0).
    ///
    /// A line gives slot 52 with `(true, true)`, and a linear pattern slot 94 with `(true, true)`. An ellipse gives slot
    /// 56 and a spline slot 65 ([`Self::spline_direction`]), each with `(true, true)`. An offset ellipse gives the
    /// direction of its base ellipse. A point and a circle give (0.0, 0.0), and a copy of a point or of a circle gives
    /// (1.0, 0.0).
    ///
    /// # Panics
    ///
    /// For the other curves (task B.3), and for the panics of the slots.
    #[must_use]
    pub fn direction(&self, ctx: &ViewContext) -> Vec2 {
        match self.kind {
            GeometryKind::LINE => self.line_direction(ctx, true, true),
            GeometryKind::LINEAR_PATTERN => self.pattern_direction(ctx, true, true),
            // `DCM2_ellipse::direction` (0x43ed80) is slot 56 with `(true, true)`.
            GeometryKind::ELLIPSE => self.ellipse_direction(ctx, true, true),
            // `DCM2_parametric::direction` (0x76d2e0) is slot 65 with `(true, true)`.
            GeometryKind::SPLINE => self.spline_direction(ctx, true, true),
            // `DCM2_copy_parametric::direction` (0x5d20e0) is its slot 65 with `(true, true)`.
            GeometryKind::PARAMETRIC if self.copy_parametric.is_some() => self.copy_direction(ctx, true, true),
            // `DCM2_parametric::direction` (0x76d2e0) is slot 65, `DCM2_parametric::parametric_direction(true, true)`
            // (0x771b40), with the manager globals byte +146 at 0: the direction +392, turned by the rotation of a
            // state that is not 0 (`apply_tr_rotation_to`), then `D3U_normalise`.
            GeometryKind::PARAMETRIC if self.parametric.is_some() => {
                let d = self.parametric_curve().curve.direction;
                let d = if ctx.state.0 != 0 {
                    self.apply_rotation_to(d, ctx)
                } else {
                    d
                };
                d.normalised()
            }
            // `DCM2_conic::parametric_direction(true, true)` (0x305880): the axis direction of the active cache, turned
            // by the rotation of a state that is not 0 (`apply_tr_rotation_to`), then `D3U_vec2::normalised`.
            GeometryKind::CONIC => {
                let conic = self
                    .conic
                    .expect("the geometry of a conic borrows its curve (BondGeometry::conic)");
                let d = if ctx.state.0 != 0 {
                    self.apply_rotation_to(conic.axis_direction, ctx)
                } else {
                    conic.axis_direction
                };
                d.normalised()
            }
            // `DCM2_geometry::direction` (0x5b0bd0) of an offset curve is slot 65, `DCM2_offset_curve::
            // parametric_direction` (0x5d6c40), which asks slot 65 of the base curve (+392) with the same arguments. Slot
            // 65 of an ellipse is `DCM2_parametric::parametric_direction` (0x771b40): with the manager globals byte +146
            // at 0, the direction +392, which `update_cached_value` (0x43f120) and `set_direction` (0x43e8a0) keep equal
            // to the cached direction +552. Thus it is slot 56 of the base with `(true, true)`. Measured with `gdb` in
            // the API seed 378 (`DCM2_geometries_parallel` of the deduce).
            GeometryKind::OFFSET_ELLIPSE => self.offset_base().ellipse_direction(ctx, true, true),
            // The same slot 65 (0x5d6c40) of an offset of a parametric curve, a conic, or a spline asks slot 65 of the
            // base with `(true, true)`, which is the direction (slot 172) of the base: the types 4 thru 6 take slot
            // 65 in `DCM2_geometry::direction`.
            kind if super::spline_root::is_offset_curve(kind) => self.offset_base().direction(ctx),
            // `DCM2_copy_geometry::direction(true, true)` (0x5bcff0) normalises the direction (0, 0) of its original
            // with `D3U_vec2::normalise` (0xb5f710), which gives (1, 0) for a zero vector. Measured with `gdb` in the
            // `matrix` seed 4182: `DCM2_t_l_l_a` of the copy of the point 5 in the compute of a symmetric pair turns
            // the copy by the value of its bond (c = −0.98730653364989784, s = 0.1588263473489937), and the propagation
            // of `DCM2_rigid_set_g_compute` gives that turn to the line 12.
            GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE if self.copy => {
                Vec2::new(1.0, 0.0)
            }
            GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => Vec2::ZERO,
            kind => panic!("the direction (slot 172) of a geometry of type {kind} comes with task B.3"),
        }
    }

    /// The radius in the present view: slot 54, `DCM2_circle::circle_radius(true)` (0x5b8b40).
    ///
    /// The cached radius (+440), with offset 1 of the present state for a state other than 0.
    ///
    /// # Panics
    ///
    /// If the geometry is not a circle. The constructions read the radius only for the type bits 0x404.
    #[must_use]
    pub fn radius(&self, ctx: &ViewContext) -> f64 {
        let GeometryValue::Circle { radius, .. } = self.value else {
            panic!(
                "circle_radius (slot 54) of a geometry that is not a circle: {:?}",
                self.value
            );
        };
        if ctx.state.0 != 0 {
            self.apply_offset_1_to(radius, ctx)
        } else {
            radius
        }
    }

    /// Apply a transform to the geometry: geometry slot 38, `apply_transform(T, false)` (0x5b1990), as
    /// `DCM2_gm_transform` (0x5bf310) calls it.
    ///
    /// The slot of the present state becomes `T ∘ slot`.
    pub fn apply_transform(&mut self, t: &Transform2d, ctx: &ViewContext) {
        self.slots
            .apply(ctx.state, t, false, ctx.angular, ctx.epsilon, ctx.renorm);
    }

    /// Apply the transform of the present state to a cached point, for a state other than 0.
    fn transformed_point(&self, p: Vec2, ctx: &ViewContext) -> Vec2 {
        if ctx.state.0 != 0 {
            self.apply_transform_to(p, ctx)
        } else {
            p
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx(state: i32) -> ViewContext {
        ViewContext {
            state: ApplyState(state),
            angular: 1.0e-11,
            epsilon: 10.0 * f64::EPSILON,
            renorm: false,
        }
    }

    fn line() -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(1.0, 2.0),
                direction: Vec2::new(3.0, 4.0),
            },
        )
    }

    /// `DCM2_copy_geometry::direction(true, true)` (0x5bcff0) normalises (0, 0) to (1, 0) (`D3U_vec2::normalise`,
    /// 0xb5f710). A point that is not a copy gives (0, 0) (`DCM2_geometry::direction`, 0x5b0bd0).
    #[test]
    fn a_copy_of_a_point_has_the_direction_1_0() {
        let point = BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(2.0, 3.0),
            },
        );
        assert_eq!(point.direction(&ctx(1)), Vec2::ZERO);
        let copy = BondGeometry { copy: true, ..point };
        assert_eq!(copy.direction(&ctx(1)), Vec2::new(1.0, 0.0));
    }

    #[test]
    fn the_state_0_reads_the_cached_values() {
        let mut g = line();
        g.slots.slots[0].set_translation(Vec2::new(5.0, 0.0));
        let c = ctx(0);
        assert_eq!(g.value(&c), Vec2::new(1.0, 2.0));
        assert_eq!(g.line_direction(&c, true, false), Vec2::new(3.0, 4.0));
        assert_eq!(g.direction(&c), Vec2::new(0.6, 0.8));
    }

    #[test]
    fn the_state_4_reads_slot_0_after_slot_1() {
        let mut g = line();
        g.slots.slots[0].set_translation(Vec2::new(5.0, 0.0));
        g.slots.slots[1].set_rotation(core::f64::consts::FRAC_PI_2);
        let c = ctx(4);
        let t = g.transform(&c);
        assert_eq!(g.value(&c), t.apply_with_tolerance(Vec2::new(1.0, 2.0), c.epsilon));
        // The rotation of the read: x' = c·x + y·s and y' = (−s)·x + y·c.
        let d = g.line_direction(&c, true, false);
        assert_eq!(d, Vec2::new((t.c * 3.0) + (4.0 * t.s), ((-t.s) * 3.0) + (4.0 * t.c)));
        // An exact identity does not change the point, also with a scale of exactly 1.0.
        let mut iso = line();
        iso.slots.slots[0].scale = Scale::Iso(1.0);
        assert_eq!(iso.value(&c), Vec2::new(1.0, 2.0));
    }

    #[test]
    fn the_radius_adds_offset_1_only_after_the_state_0() {
        let mut g = BondGeometry::new(
            GeometryKind::CIRCLE,
            GeometryValue::Circle {
                centre: Vec2::ZERO,
                radius: 2.0,
            },
        );
        g.slots.slots[0].offset_1 = 0.5;
        assert_eq!(g.radius(&ctx(0)), 2.0);
        assert_eq!(g.radius(&ctx(1)), 2.5);
    }

    #[test]
    fn the_value_of_an_ellipse_is_its_centre_in_the_present_view() {
        let mut g = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 2.0),
                direction: Vec2::new(0.6, 0.8),
                major_radius: 3.0,
                minor_radius: 1.0,
            },
        );
        g.slots.slots[0].set_translation(Vec2::new(5.0, 0.0));
        g.slots.slots[0].offset_1 = 0.5;
        assert_eq!(g.value(&ctx(0)), Vec2::new(1.0, 2.0));
        assert_eq!(g.value(&ctx(1)), Vec2::new(6.0, 2.0));
        assert_eq!(g.value(&ctx(1)), g.ellipse_centre(&ctx(1), true));
    }

    #[test]
    fn a_detached_geometry_keeps_each_field() {
        let mut g = line();
        g.slots.slots[0].set_translation(Vec2::new(5.0, 0.0));
        g.copy = true;
        g.frustum = Some(AppPtr::from_addr(0x40));
        assert_eq!(g.detached("the read", 0x5b_0f50, "B.3"), g);
    }

    #[test]
    #[should_panic(expected = "the read (0x5b0f50) of a spline comes with task B.3")]
    fn a_detached_spline_stops() {
        let curve =
            crate::model::spline::BsCurve::new(1, vec![0.0, 0.0, 1.0, 1.0], vec![[0.0, 0.0, 1.0], [1.0, 0.0, 1.0]]);
        let limits = crate::model::help_parameter::ParametricLimits {
            limited: true,
            lo: 0.0,
            hi: 1.0,
        };
        let g = BondGeometry {
            spline: Some(super::super::spline_root::SplineRef::new(&curve, limits)),
            ..BondGeometry::new(GeometryKind::SPLINE, GeometryValue::Spline)
        };
        let _ = g.detached("the read", 0x5b_0f50, "B.3");
    }

    #[test]
    fn a_write_goes_to_the_slot_of_the_state() {
        let mut g = BondGeometry::new(GeometryKind::POINT, GeometryValue::Point { position: Vec2::ZERO });
        let mut shift = Transform2d::IDENTITY;
        shift.set_translation(Vec2::new(1.0, 2.0));
        let c = ctx(5);
        g.apply_transform(&shift, &c);
        assert_eq!(g.slots.slots[2].translation(), Vec2::new(1.0, 2.0));
        assert_eq!(g.value(&c), Vec2::new(1.0, 2.0));
    }
}
