//! The ellipse of a bond: the reads of `DCM2_ellipse` (vtable 0xDBDB38), its evaluator, the projection of a point
//! onto it, and the root of a point with an ellipse partner (`DCM2_r_p_pa`, 0x7892f0), task B.3 (notes section 123).
//!
//! The path of the root is measured with `gdb` in `b3_point_ellipse_distance`: `DCM2_r_p_pa`, then
//! `DCM2_dim_end::dm_get_parameter`, `DCM2_dm_relax_parameter`, `DCM2_gm_turning_point`, and
//! `ellipse_projected_point`. The 1-D Newton solve of the projection converges, and the evaluator gives the point and
//! the tangent at the parameter.
//!
//! An ellipse has no extension (slots 108 and 109 give null), no limits, and no discontinuity. Thus the extension
//! paths, `snapped_parameter`, and `in_parameter_discontinuity` have no effect. The manager globals byte +146 is 0 in
//! the port, thus no read goes to the frustum.

use d3u::geom::Vec2;

use super::bond::{BondData, BondGlobals};
use super::geometry::{BondGeometry, ViewContext};
use crate::measure::correct_points::{PointTolerances, find_help_points};
use crate::measure::dimension_points::{HelpVector, dm_help_point_with_byte};
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::{Scale, Transform2d};
use crate::system::newton_1d::{ANGLE_MAX_STEP, Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};

/// The type bits of `DCM2_dm_relax_parameter` (0x391ac0) that use the parametric solvers: the mask 0xD0070.
const PARAMETRIC_RELAX_BITS: u32 = 0x000D_0070;
/// The flag of the dimension data (+123 bit 0) that keeps the help vector of an end with no help object at (0, 0).
const NO_END_VALUE: u32 = 0x0100_0000;
/// The flag of the dimension data (+122 bit 0x40) for the help points of the data.
const DATA_HELP_POINTS: u32 = 0x40_0000;

/// Panic for a function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// Divide each component by `s`: `D3U_vec2::operator/(double)` (`divpd`).
pub(super) fn div(v: Vec2, s: f64) -> Vec2 {
    Vec2::new(v.x / s, v.y / s)
}

/// The point and its first three derivatives at a parameter of an ellipse: the outputs of slot 61.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EllipseDerivatives {
    /// P(t)
    pub point: Vec2,
    /// P′(t)
    pub first: Vec2,
    /// P″(t)
    pub second: Vec2,
    /// P‴(t)
    pub third: Vec2,
}

/// The reads of an ellipse (the slots 55 thru 58 and 61 of `DCM2_ellipse`).
impl BondGeometry<'_> {
    /// The four cached values of the ellipse.
    ///
    /// # Panics
    ///
    /// If the geometry is not an ellipse.
    fn ellipse_value(&self) -> (Vec2, Vec2, f64, f64) {
        match self.value {
            GeometryValue::Ellipse {
                centre,
                direction,
                major_radius,
                minor_radius,
            } => (centre, direction, major_radius, minor_radius),
            other => panic!("a read of an ellipse (slots 55 thru 58) of a geometry that is not an ellipse: {other:?}"),
        }
    }

    /// `DCM2_geometry::apply_tr_scale_to(&r)` (0x5b84e0): a scale of the kind 0 does not change r. Each other scale
    /// gives λ·r with λ the slot 26 of the scale.
    fn apply_scale_to(&self, r: f64, ctx: &ViewContext) -> f64 {
        match self.transform(ctx).scale {
            Scale::Identity => r,
            scale => scale.iso_scale() * r,
        }
    }

    /// The centre: slot 55, `DCM2_ellipse::ellipse_centre(transformed)` (0x43ea70). The cached centre (+536), with
    /// the transform of the state when `transformed` is set and the state is not 0. O(1).
    #[must_use]
    pub fn ellipse_centre(&self, ctx: &ViewContext, transformed: bool) -> Vec2 {
        let (centre, ..) = self.ellipse_value();
        if transformed && ctx.state.0 != 0 {
            self.apply_transform_to(centre, ctx)
        } else {
            centre
        }
    }

    /// The direction: slot 56, `DCM2_ellipse::ellipse_direction(transformed, normalise)` (0x43eca0). The cached
    /// direction (+552), turned by the rotation of the state when `transformed` is set and the state is not 0, then
    /// `D3U_normalise` with `normalise`. O(1).
    ///
    /// `DCM2_copy_geometry::ellipse_direction` (0x43f920) of a copy ([`BondGeometry::copy`]) reads slot 56 of the
    /// parent with `(false, true)`, thus it normalises the cached direction before the rotation. Measured with `gdb`
    /// in the CAD model of the seed 4094: `DCM2_t_make_identical` of the restore of the state cache turns the ellipse
    /// onto its copy with the sine 0x3C90000000000001, which only the normalised direction of the copy gives.
    #[must_use]
    pub fn ellipse_direction(&self, ctx: &ViewContext, transformed: bool, normalise: bool) -> Vec2 {
        let (_, direction, ..) = self.ellipse_value();
        let direction = if self.copy { direction.normalised() } else { direction };
        let d = if transformed && ctx.state.0 != 0 {
            self.apply_rotation_to(direction, ctx)
        } else {
            direction
        };
        if normalise { d.normalised() } else { d }
    }

    /// The major radius: slot 57, `DCM2_ellipse::ellipse_major_radius(transformed)` (0x43ef80). The cached radius
    /// (+568), then the scale and the offset 1 of the state when `transformed` is set and the state is not 0. O(1).
    ///
    /// # Panics
    ///
    /// For a scale of a kind other than 0 (task B.3).
    #[must_use]
    pub fn ellipse_major_radius(&self, ctx: &ViewContext, transformed: bool) -> f64 {
        let (_, _, a, _) = self.ellipse_value();
        if transformed && ctx.state.0 != 0 {
            self.apply_offset_1_to(self.apply_scale_to(a, ctx), ctx)
        } else {
            a
        }
    }

    /// The minor radius: slot 58, `DCM2_ellipse::ellipse_minor_radius(transformed)` (0x43f0a0). As
    /// [`Self::ellipse_major_radius`] with the cached radius (+576) and the offset 2. O(1).
    ///
    /// # Panics
    ///
    /// For a scale of a kind other than 0 (task B.3).
    #[must_use]
    pub fn ellipse_minor_radius(&self, ctx: &ViewContext, transformed: bool) -> f64 {
        let (.., b) = self.ellipse_value();
        if transformed && ctx.state.0 != 0 {
            self.apply_offset_2_to(self.apply_scale_to(b, ctx), ctx)
        } else {
            b
        }
    }

    /// The evaluator: slot 61, `DCM2_ellipse::parametric_evaluator(t, P, P′, P″, P‴, transformed, side, false)`
    /// (0x443870) of an ellipse with no extension. The side has no effect. O(1).
    ///
    /// With d = `ellipse_direction(transformed, true)`, A = a·d (or (0, 0) if a < ε₁₀) and B = (−b)·(d.y, −d.x) (or
    /// (0, 0) if b < ε₁₀), and (s, c) = `sincos(t)`: P = (centre + A·c) + B·s, P′ = (−A)·s + B·c, P″ = (−A)·c − B·s,
    /// and P‴ = A·s − B·c.
    #[must_use]
    pub fn ellipse_evaluator(&self, ctx: &ViewContext, t: f64, transformed: bool) -> EllipseDerivatives {
        let (s, c) = d3u::maths::sincos(t);
        let d = self.ellipse_direction(ctx, transformed, true);
        let a = self.ellipse_major_radius(ctx, transformed);
        let major = if a < ctx.epsilon { Vec2::ZERO } else { d * a };
        let b = self.ellipse_minor_radius(ctx, transformed);
        let centre = self.ellipse_centre(ctx, transformed);
        let minor = if b < ctx.epsilon {
            Vec2::ZERO
        } else {
            Vec2::new(d.y, -d.x) * -b
        };
        EllipseDerivatives {
            point: (centre + major * c) + minor * s,
            first: (-major) * s + minor * c,
            second: (-major) * c - minor * s,
            third: major * s - minor * c,
        }
    }

    /// The evaluator of a copy of an ellipse: slot 61, `DCM2_copy_geometry::parametric_evaluator` (0x775fe0) with
    /// `transformed`, the side 2, and the manager globals byte +19 clear, which calls `copy_evaluator` (0x76e1f0) with
    /// the parent and the transform T of the present state of the copy (the identity without `transformed` or in the
    /// state 0). `lg` is Lg (g2 globals +88). O(1).
    ///
    /// The parent gives c (slot 55 with `false`), d (slot 56 with `(false, true)`, thus normalised), a, and b (slots 57
    /// and 58 with `false`). Unless `am_i_offset_identity(E, Lg)` of T, a becomes a + o1, b becomes b + o2, d turns by
    /// the rotation of T (`(d.y·s) + (d.x·c)`, `(d.y·c) + (d.x·(−s))`), and c becomes `apply(T, c, E)`. Then A, B, and
    /// the derivatives as in [`Self::ellipse_evaluator`].
    ///
    /// # Panics
    ///
    /// If the geometry is not an ellipse.
    #[must_use]
    pub fn copy_ellipse_evaluator(&self, ctx: &ViewContext, t: f64, transformed: bool, lg: f64) -> EllipseDerivatives {
        let (s, c) = d3u::maths::sincos(t);
        let (mut centre, direction, mut a, mut b) = self.ellipse_value();
        let mut d = direction.normalised();
        if transformed && ctx.state.0 != 0 {
            let tr = self.transform(ctx);
            if !tr.am_i_offset_identity(ctx.epsilon, lg) {
                a += tr.offset_1;
                b += tr.offset_2;
                d = Vec2::new((d.y * tr.s) + (d.x * tr.c), (d.y * tr.c) + (d.x * (-tr.s)));
                centre = tr.apply_with_tolerance(centre, ctx.epsilon);
            }
        }
        let major = if a < ctx.epsilon { Vec2::ZERO } else { d * a };
        let minor = if b < ctx.epsilon {
            Vec2::ZERO
        } else {
            Vec2::new(d.y, -d.x) * -b
        };
        EllipseDerivatives {
            point: (centre + major * c) + minor * s,
            first: (-major) * s + minor * c,
            second: (-major) * c - minor * s,
            third: major * s - minor * c,
        }
    }

    /// Slot 61 of an ellipse or of a copy of an ellipse: [`Self::copy_ellipse_evaluator`] for a `DCM2_copy_geometry`
    /// ([`BondGeometry::copy`]), else [`Self::ellipse_evaluator`]. `lg` is Lg (g2 globals +88). O(1).
    #[must_use]
    pub fn slot_61_ellipse(&self, ctx: &ViewContext, t: f64, transformed: bool, lg: f64) -> EllipseDerivatives {
        if self.copy {
            self.copy_ellipse_evaluator(ctx, t, transformed, lg)
        } else {
            self.ellipse_evaluator(ctx, t, transformed)
        }
    }

    /// `DCM2_ellipse_vectors(g, &A, &B)` (0x43fbb0): A = a·d and B = (−b)·(d.y, −d.x), with d =
    /// `ellipse_direction(true, true)`, a and b the transformed radii. No test of the radii. O(1).
    #[must_use]
    pub fn ellipse_vectors(&self, ctx: &ViewContext) -> (Vec2, Vec2) {
        let d = self.ellipse_direction(ctx, true, true);
        let a = self.ellipse_major_radius(ctx, true);
        let major = d * a;
        let b = self.ellipse_minor_radius(ctx, true);
        (major, Vec2::new(d.y, -d.x) * -b)
    }
}

/// The parametric limits and the accuracy of an ellipse (+440, `calc_par_acc` with the period 2π).
fn ellipse_accuracy(relative: f64) -> f64 {
    ParametricLimits::ELLIPSE.accuracy(relative)
}

/// The data of the projection of a point onto an ellipse: `DCM2_ell_proj_point_data` (constructor 0x4429e0, vtable
/// 0xd8f0a8), the interface of the 1-D Newton solve.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EllProjPointData {
    /// centre − p (+8), with the transformed centre (slot 55 with `true`)
    pub offset: Vec2,
    /// A of `DCM2_ellipse_vectors` (+32)
    pub major: Vec2,
    /// B of `DCM2_ellipse_vectors` (+48)
    pub minor: Vec2,
    /// A·A − B·B (+64)
    pub k: f64,
    /// The byte +192: the parameter is not mapped into the period
    pub unmapped: bool,
    /// ε₁₀, the relative resolution (manager globals +104)
    pub relative: f64,
    /// L, the linear resolution (manager globals +88)
    pub linear: f64,
    /// Lg, the linear accuracy (g2 globals +88)
    pub accuracy: f64,
}

impl EllProjPointData {
    /// `DCM2_ell_proj_point_data(p, g, unmapped)` (0x4429e0). O(1).
    #[must_use]
    pub fn new(p: Vec2, g: &BondGeometry, unmapped: bool, globals: &BondGlobals) -> Self {
        let ctx = &globals.view;
        let offset = g.ellipse_centre(ctx, true) - p;
        let (major, minor) = g.ellipse_vectors(ctx);
        Self {
            offset,
            major,
            minor,
            k: major.dot(major) - minor.dot(minor),
            unmapped,
            relative: globals.epsilon,
            linear: globals.linear,
            accuracy: globals.accuracy,
        }
    }
}

impl Nr1Interface for EllProjPointData {
    /// `DCM2_ell_proj_point_data::NR1_data(r, d, x)` (0x43ca00). With (s, c) = `sincos(x)`, Q = (offset + A·c) + B·s
    /// and T = (−A)·s + B·c, |T| = √(T·T). The result is `false` if ε₁₀ is more than |T| (`comisd` with `jbe`, thus a
    /// NaN gives `true`). Else u = T/|T|, r = Q·u, and d = Q·((((−A)·c − B·s) − (((u·k)·s)·c)/|T|)/|T|) + |T|. O(1).
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let (s, c) = d3u::maths::sincos(x);
        let q = (self.offset + self.major * c) + self.minor * s;
        let t = (-self.major) * s + self.minor * c;
        let len = d3u::maths::sqrt(t.dot(t));
        if !crate::branch::jbe(self.relative, len) {
            return false;
        }
        let u = div(t, len);
        *r = q.dot(u);
        let curve = div(((u * self.k) * s) * c, len);
        let dt = div(((-self.major) * c - self.minor * s) - curve, len);
        *d = q.dot(dt) + len;
        true
    }

    /// `NR1_solved(r)` (0x44a150): Lg > |r|.
    fn solved(&self, r: f64) -> bool {
        self.accuracy > r.abs()
    }

    /// `NR1_solved_low(r)` (0x44a170): L > |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.linear > r.abs()
    }

    /// Slot 6 is `DCM2_off_ell_cusp_data::NR1_max_step` (0x43c330): π/2.
    fn max_step(&self) -> Option<f64> {
        Some(ANGLE_MAX_STEP)
    }

    /// `NR1_bounds` (0x43c360): the `DCM2_ellipse_limits` at +72.
    fn limits(&self) -> Nr1Limits {
        Nr1Limits::Ellipse {
            unmapped: self.unmapped,
        }
    }

    /// `geom` (0x44a190): the ellipse.
    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: GeometryKind::ELLIPSE,
            accuracy: ellipse_accuracy(self.relative),
        })
    }
}

/// `ellipse_projected_point(p, t, g, unmapped, &failed)` (0x4451b0) of an ellipse with no extension: the parameter of
/// the point of the ellipse nearest to p, from the start parameter t. The result is the parameter and the flag
/// `failed`. O(k) in the iterations of the solve, a maximum of 40.
///
/// The 1-D Newton solve (`run_solver` with the option 10120 and the mode 0) of [`EllProjPointData`]. A failed solve
/// takes `bisect_projection`, the bisection of the original.
///
/// # Panics
///
/// For the panics of [`Newton1d::run_solver`].
#[must_use]
pub fn ellipse_projected_point(
    p: Vec2,
    t: f64,
    g: &BondGeometry,
    unmapped: bool,
    globals: &BondGlobals,
) -> (f64, bool) {
    let mut data = EllProjPointData::new(p, g, unmapped, globals);
    let mut solver = Newton1d::default();
    let (ok, value) = solver.run_solver(
        &mut data,
        t,
        globals.minimize_help_parameter_change,
        0,
        globals.angular,
        globals.epsilon,
    );
    if !ok {
        let (t, solved) = bisect_projection(&mut data, t);
        return (t, !solved);
    }
    (value.unwrap_or(t), false)
}

/// The step of the bracket of [`bisect_projection`] (the double 0.2 at 0xb89f20).
const BRACKET_STEP: f64 = 0.2;
/// The maximum number of the halvings of [`bisect_projection`] (`mov r12d, 64h`).
const HALVINGS: i32 = 100;

/// The bisection of `ellipse_projected_point` (0x4451b0) after a failed Newton solve from t₀. The result is the
/// parameter and `true` for a solution. O(k) in the steps of the bracket (a maximum of 8) and the halvings (a maximum
/// of 100).
///
/// 1. The bracket: lo = lo − 0.2 and hi = 0.2 + hi (the same bits as hi + 0.2), from lo = hi = t₀. The residuals r_lo and r_hi are slot 0
///    (`NR1_data`) at lo, then at hi. A failed evaluation gives (t₀, `false`). The bracket continues while
///    r_lo·r_hi > 0 and π > hi − lo (`comisd` with `jbe`, thus a NaN stops).
/// 2. If not 0 > r_lo·r_hi (also a NaN): (t₀, `false`).
/// 3. Each halving: m = (lo + hi)·0.5 and r = `NR1_data(m)`. A failed evaluation gives (m, `false`), and Lg > |r|
///    gives (m, `true`). If 0 ≥ r_hi·r (`comisd` with `jnb`, thus a NaN goes to the other branch), lo = m. Else
///    r_hi = r and hi = m. The original also writes r_lo = r, which it does not read again. After the halving 100:
///    (m, `false`).
fn bisect_projection(data: &mut EllProjPointData, t0: f64) -> (f64, bool) {
    let (mut lo, mut hi) = (t0, t0);
    let (mut r_lo, mut r_hi, mut derivative) = (0.0, 0.0, 0.0);
    loop {
        lo -= BRACKET_STEP;
        hi += BRACKET_STEP;
        if !data.data(&mut r_lo, &mut derivative, lo) || !data.data(&mut r_hi, &mut derivative, hi) {
            return (t0, false);
        }
        if crate::branch::jbe(r_lo * r_hi, 0.0) || crate::branch::jbe(core::f64::consts::PI, hi - lo) {
            break;
        }
    }
    if crate::branch::jbe(0.0, r_lo * r_hi) {
        return (t0, false);
    }
    let mut left = HALVINGS;
    loop {
        let m = (lo + hi) * 0.5;
        let mut r = 0.0;
        if !data.data(&mut r, &mut derivative, m) {
            return (m, false);
        }
        if data.accuracy > r.abs() {
            return (m, true);
        }
        left -= 1;
        if left == 0 {
            return (m, false);
        }
        if 0.0 >= r_hi * r {
            lo = m;
        } else {
            (r_hi, hi) = (r, m);
        }
    }
}

/// The help parameter of a stack `DCM2_help_point(g, unmapped)` (0x61c610 with the mask 0x3C0078) and its
/// `new_parameter` (slot 8): the parameter goes into the period of the ellipse.
fn new_parameter(help: &mut HelpParameter, t: f64, globals: &BondGlobals) {
    help.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
}

/// The ellipse of the solve of `DCM2_ellipse_turning_point` (0x446fb0) for the curve of the help parameters: the curve
/// itself for an ellipse, and its base ellipse (slot 114) for an offset of an ellipse with no extension
/// (`DCM2_offset_ellipse_turning_point`, 0x5dab60). The help parameters stay those of the curve: their geometry (+64)
/// is the offset, thus `vector(true)` gives the points of the offset. O(1).
fn turning_ellipse<'g>(curve: &BondGeometry<'g>) -> BondGeometry<'g> {
    if curve.kind == GeometryKind::OFFSET_ELLIPSE {
        curve.offset_base()
    } else {
        *curve
    }
}

/// The case of a point of `DCM2_ellipse_turning_point(e, he, p, hp, he′, hp′, null)` (0x446fb0) with an ellipse with no
/// extension, or of an offset of an ellipse with its base ellipse (refer to [`turning_ellipse`]). O(k) in the
/// iterations of the projection.
///
/// The start parameter is `he.parameter(true)`. The point (slot 50 with `true`) goes into `hp′`, and
/// [`ellipse_projected_point`] of `hp′.vector(true)` writes `he′` with `new_parameter`. The result is 1.
pub(crate) fn ellipse_point_turning_point(
    curve: &BondGeometry,
    he: &HelpParameter,
    point: &BondGeometry,
    he_out: &mut HelpParameter,
    hp_out: &mut HelpVector,
    globals: &BondGlobals,
) -> bool {
    let ellipse = turning_ellipse(curve);
    let state = globals.view.state;
    let t0 = he.parameter(state, true);
    hp_out.new_vector(point.value(&globals.view));
    let p = hp_out.vector(state, true);
    let (t, _) = ellipse_projected_point(p, t0, &ellipse, he.unmapped, globals);
    new_parameter(he_out, t, globals);
    true
}

/// The case of a line of `DCM2_ellipse_turning_point(e, he, l, hl, he′, hl′, null)` (0x446fb0) with an ellipse with no
/// extension, or of an offset of an ellipse with its base ellipse (refer to [`turning_ellipse`]). The result is the
/// result of [`ellipse_projected_line`] (always 1). O(1).
///
/// With t₀ = `he.parameter(true)`, d the direction of the line (slot 52 with `(true, true)`), and b its base point
/// (slot 51 with `true`), in this sequence: `he′` gets `new_parameter` of the parameter of [`ellipse_projected_line`]
/// on the ellipse, and `hl′` gets `new_vector` of the projection of `he′.vector(true)` (the point of `curve`) onto the
/// line (`DCM2_gm_projected_point`).
///
/// # Panics
///
/// For the states 6 and 9 of [`help_parameter_point`].
pub(crate) fn ellipse_line_turning_point(
    curve: &BondGeometry,
    he: &HelpParameter,
    line: &BondGeometry,
    he_out: &mut HelpParameter,
    hl_out: &mut HelpVector,
    globals: &BondGlobals,
) -> bool {
    let ellipse = turning_ellipse(curve);
    let ctx = &globals.view;
    let t0 = he.parameter(ctx.state, true);
    let d = line.line_direction(ctx, true, true);
    let b = line.line_base_point(ctx);
    let t = ellipse_projected_line(b, d, t0, &ellipse, globals);
    new_parameter(he_out, t, globals);
    let p = help_parameter_point(curve, he_out, ctx);
    hl_out.new_vector(crate::measure::dimension_points::gm_projected_point(p, line, globals).0);
    true
}

/// The sign step of `DCM2_ellipse_projected_line` (0x443100): −π for v < 0 or a NaN (`comisd` with `jb`), 0 for
/// v = 0 (`cmovbe`), and π else. O(1).
fn half_turn_towards(v: f64) -> f64 {
    use core::f64::consts::PI;
    if crate::branch::jb(v, 0.0) {
        -PI
    } else if v <= 0.0 {
        0.0
    } else {
        PI
    }
}

/// `DCM2_ellipse_projected_line(b, d, t₀, e, &t)` (0x443100) of an ellipse with no extension: the parameter of the
/// point of the ellipse where the tangent is parallel to the line with the base point b and the direction d, near the
/// start parameter t₀. The result 1 of the original is not returned. O(1).
///
/// 1. With (A, B) of [`BondGeometry::ellipse_vectors`]: x = `atan2(B × d, A × d)` (`operator*` is the cross product).
/// 2. If E (manager globals +104) is more than |`map_into_range`(|t₀ − x|, 0, π) − π/2| (`comisd` with `ja`), and
///    the centre (slot 55) is not on the line (`DCM2_ray_2d::coincident_to_vec`: L > |(c − b) × d| is false), the
///    result is [`ellipse_parameter_line`].
/// 3. Else, if |t₀ − x| > π/2: x moves by a half turn to the side of t₀ (−π for a negative difference or a NaN, 0
///    for 0, and π else), and then again
///    while |t₀ − x| > π/2, for a maximum of four steps (each `comisd` with `jbe`, thus a NaN stops). The result is x.
#[must_use]
pub fn ellipse_projected_line(b: Vec2, d: Vec2, t0: f64, ellipse: &BondGeometry, globals: &BondGlobals) -> f64 {
    use core::f64::consts::{FRAC_PI_2, PI};
    let ctx = &globals.view;
    let (major, minor) = ellipse.ellipse_vectors(ctx);
    let x = d3u::maths::atan2(minor.cross(d), major.cross(d));
    let offset = (t0 - x).abs();
    let near_half = (crate::system::patterns::map_into_range(offset, 0.0, PI) - FRAC_PI_2).abs();
    if globals.epsilon > near_half {
        let c = ellipse.ellipse_centre(ctx, true);
        let on_line = globals.linear > (c - b).cross(d).abs();
        if !on_line {
            return ellipse_parameter_line(b, d, ellipse, ctx);
        }
    }
    turn_towards(t0, x)
}

/// The half turns of `DCM2_ellipse_projected_line` (0x443100) and of the line case of `DCM2_ellipse_normal_tp`
/// (0x4485a0): while |t₀ − x| > π/2, x moves by a half turn to the side of t₀ ([`half_turn_towards`]), for a maximum
/// of four steps. Each compare is `comisd` with `jbe`, thus a NaN stops. O(1).
fn turn_towards(t0: f64, x: f64) -> f64 {
    use core::f64::consts::FRAC_PI_2;
    let mut x = x;
    for _ in 0..4 {
        if crate::branch::jbe((t0 - x).abs(), FRAC_PI_2) {
            break;
        }
        x += half_turn_towards(t0 - x);
    }
    x
}

/// The line case of `DCM2_gm_normal_tp(curve, hc, line, hl, hc′, hl′, nr)` (0x5d0780) for an ellipse with no
/// extension: `DCM2_ellipse_normal_tp` (0x4485a0). The result is hc′ and hl′. O(1).
///
/// 1. t₀ = `hc.parameter(true)` (slot 4), d = the direction of the line (slot 52 with `(true, true)`), and n = (d.y,
///    −d.x).
/// 2. With (A, B) of [`BondGeometry::ellipse_vectors`]: x = `atan2(B × n, A × n)`, the parameter where the tangent of
///    the ellipse is parallel to n. Then the half turns of `DCM2_ellipse_projected_line` move x near t₀.
/// 3. hc′ gets `new_parameter(x)` (slot 8, into the period). hl′ gets the projection of `hc′.vector(true)` onto the
///    line (`DCM2_gm_projected_point`). The result of the original is 1.
///
/// The argument `out` is the help parameter hc′ before the call, which keeps its other fields. In `get_help_points`
/// (0x73fa20), hc′ is hc and hl′ is hl. In `l_pa_normal_satisfied` (0x741030), hc′ is a new help parameter.
///
/// Measured with `gdb` at the return of 0x4485a0 in the wide sessions of the seeds 371 and 413 (size 30, option
/// 10290 at 0): the base of hc′ `0x400B638307041F8A` and hl′ (`0x400148BE4A7DFC5F`, `0x400DBB30128BBE89`) in 371,
/// and `0x3FEBEE908344002A` with (`0xBFF522DA6FC1EB04`, `0x3FE3A3035DE8E91B`) in 413, as the port.
///
/// # Panics
///
/// For the states 6 and 9 of [`help_parameter_point`].
#[must_use]
pub fn ellipse_line_normal_tp(
    ellipse: &BondGeometry,
    hc: &HelpParameter,
    line: &BondGeometry,
    globals: &BondGlobals,
    out: HelpParameter,
) -> (HelpParameter, Vec2) {
    let ctx = &globals.view;
    let t0 = hc.parameter(ctx.state, true);
    let d = line.line_direction(ctx, true, true);
    let n = Vec2::new(d.y, -d.x);
    let (major, minor) = ellipse.ellipse_vectors(ctx);
    let x = turn_towards(t0, d3u::maths::atan2(minor.cross(n), major.cross(n)));
    let mut out = out;
    new_parameter(&mut out, x, globals);
    let p = help_parameter_point(ellipse, &out, ctx);
    (
        out,
        crate::measure::dimension_points::gm_projected_point(p, line, globals).0,
    )
}

/// The line case of `DCM2_gm_normal_np(line, curve, hl, hc)` (0x5d1650) for an ellipse with no extension:
/// `DCM2_ellipse_normal_np(ellipse, line, he, hl)` (0x449160). The result is the help parameter and the help vector.
/// O(1).
///
/// 1. d = the direction of the line (slot 52 with `(true, true)`), n = (d.y, −d.x), and x = `atan2(B × n, A × n)`
///    with (A, B) of [`BondGeometry::ellipse_vectors`].
/// 2. P1 and P2 are the points of the ellipse at x and at x + π (slot 61 with `true` and the side 2), and Q1 and Q2
///    their projections onto the line (`DCM2_gm_projected_point`).
/// 3. If |P2 − Q2| + E ≤ |P1 − Q1| (`comisd` with `jbe`: a NaN takes this branch), the help parameter gets
///    `new_parameter(x + π)` and the help vector Q2. Else x and Q1. The result of the original is 1.
#[must_use]
pub fn ellipse_line_normal_np(
    ellipse: &BondGeometry,
    line: &BondGeometry,
    globals: &BondGlobals,
) -> (HelpParameter, Vec2) {
    let ctx = &globals.view;
    let d = line.line_direction(ctx, true, true);
    let n = Vec2::new(d.y, -d.x);
    let (major, minor) = ellipse.ellipse_vectors(ctx);
    let x = d3u::maths::atan2(minor.cross(n), major.cross(n));
    let opposite = x + core::f64::consts::PI;
    let p1 = ellipse.ellipse_evaluator(ctx, x, true).point;
    let p2 = ellipse.ellipse_evaluator(ctx, opposite, true).point;
    let q1 = crate::measure::dimension_points::gm_projected_point(p1, line, globals).0;
    let q2 = crate::measure::dimension_points::gm_projected_point(p2, line, globals).0;
    let near = (p1 - q1).length();
    let mut help = HelpParameter::new(false);
    if crate::branch::jbe((p2 - q2).length() + globals.epsilon, near) {
        new_parameter(&mut help, opposite, globals);
        (help, q2)
    } else {
        new_parameter(&mut help, x, globals);
        (help, q1)
    }
}

/// `ellipse_tangent(g, t)` (0x43fc90, static) of an ellipse with no extension: (−A)·s + B·c, with (s, c) =
/// `sincos(t)` and (A, B) of [`BondGeometry::ellipse_vectors`]. O(1).
pub(crate) fn ellipse_tangent(g: &BondGeometry, t: f64, ctx: &ViewContext) -> Vec2 {
    let (s, c) = d3u::maths::sincos(t);
    let (major, minor) = g.ellipse_vectors(ctx);
    (-major) * s + minor * c
}

/// The case of a circle (the types 2 and 12) of `DCM2_ellipse_turning_point(e, he, c, hc, he′, hc′, null)` (0x446fb0)
/// with an ellipse with no extension, or of an offset of an ellipse with its base ellipse (refer to
/// [`turning_ellipse`]). The result is 1. O(k) in the iterations of the projection.
///
/// 1. [`ellipse_projected_point`] of the centre q of the circle (slot 53 with `true`) on the ellipse, from the start
///    parameter `he.parameter(true)` and with the byte `unmapped` of `he`, writes `he′` with `new_parameter`.
/// 2. P = `he′.vector(true)` ([`help_parameter_point`] on `curve`: the point of the offset for an offset) and
///    n = q − P. If L is more than |n| (the centre is on the curve), n = (T.y, −T.x) with T = [`ellipse_tangent`] of
///    the ellipse at the parameter of P − (centre of the ellipse) ([`ellipse_parameter`]).
/// 3. With u = `normalise(n)` and r the radius (slot 54): the near point q + r·u and the far point 2·q − (q + r·u).
///    `hc′` gets the far point if `normalise(hc.vector(true) − q)·u` ≤ Lg (`comisd` with `jbe`, thus also for a NaN),
///    else the near point.
///
/// # Panics
///
/// For the states 6 and 9 of [`help_parameter_point`], and for the panics of the projection.
pub(crate) fn ellipse_circle_turning_point(
    curve: &BondGeometry,
    he: &HelpParameter,
    circle: &BondGeometry,
    hc: &HelpVector,
    he_out: &mut HelpParameter,
    hc_out: &mut HelpVector,
    globals: &BondGlobals,
) -> bool {
    let ellipse = &turning_ellipse(curve);
    let ctx = &globals.view;
    let state = ctx.state;
    let t0 = he.parameter(state, true);
    let q = circle.value(ctx);
    let (t, _) = ellipse_projected_point(q, t0, ellipse, he.unmapped, globals);
    new_parameter(he_out, t, globals);
    let mut n = q - help_parameter_point(curve, he_out, ctx);
    if globals.linear > n.length() {
        let v = help_parameter_point(curve, he_out, ctx) - ellipse.ellipse_centre(ctx, true);
        let tangent = ellipse_tangent(ellipse, ellipse_parameter(ellipse, v, globals), ctx);
        n = Vec2::new(tangent.y, -tangent.x);
    }
    let u = n.normalised();
    let near = q + u * circle.radius(ctx);
    let far = q * 2.0 - near;
    let side = (hc.vector(state, true) - q).normalised().dot(u);
    hc_out.new_vector(if crate::branch::jbe(side, globals.accuracy) {
        far
    } else {
        near
    });
    true
}

/// The index of the end `first` of the dimension data: +32 (end 0) for the first end, +40 (end 1) for the other.
const fn end_index(first: bool) -> usize {
    if first { 0 } else { 1 }
}

/// `DCM2_dimension_data::help_point_available(g)` (0x386220) for a geometry g of the type `kind` at the end `first`.
/// O(1).
///
/// The original asks `enquire_help_point(g)` (slot 16, 0x382d00) for a type of the mask 0x3C107C. That function finds
/// the end with the frustum pointer of g (`matches_fp`, 0x380470, end 0 first) and gives its help object. Thus the
/// result is the mask test and the help object of that end, not of the other end.
pub(crate) fn help_point_available_at(data: &DimensionData, first: bool, kind: GeometryKind) -> bool {
    crate::measure::dimension_points::help_point_available(data, kind) && data.help_points[end_index(first)]
}

/// `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) for the end with a help parameter of an ellipse: `hp` gets
/// `new_parameter(dimension_parameter(first))`, that is `parameter(true)` of the help object of the end (the manager
/// globals byte +146 is 0, 0x386340). The result is `true` if the end is locked (+28 or +32 is 1), which sets +28 of
/// `hp` in the original. O(1).
///
/// An end with no help object (+24 is null, `help_points` is clear) takes the other branch: unless the flag
/// 0x01000000 of the data (+123 bit 0) is set, `hp` gets `new_vector(value(true))` (slot 7, 0x61a140), that is the
/// base +120 = `DCM2_ellipse_parameter(g, v − centre)`. The value (slot 169) of an ellipse is its centre (slot 55
/// with `true`), thus v − centre is (0, 0), and L > 0 gives 0.0. The result is `false`.
///
/// # Panics
///
/// If the end has a help object that is not a help parameter, or if L is not more than 0.
pub(crate) fn parameter_end_help_point(
    data: &DimensionData,
    first: bool,
    hp: &mut HelpParameter,
    globals: &BondGlobals,
) -> bool {
    let i = end_index(first);
    if !data.help_points[i] && data.parameters[i].is_none() {
        if data.flags & NO_END_VALUE == 0 {
            assert!(
                globals.linear > 0.0,
                "DCM2_ellipse_parameter (0x4402e0) of a zero vector with L ≤ 0 in dm_help_point (0x38c340)"
            );
            hp.base = 0.0;
        }
        return false;
    }
    let Some(end) = data.parameters[i] else {
        panic!(
            "dm_help_point (0x38c340) of an ellipse end with a help object that is not a help parameter comes with task G.7"
        )
    };
    new_parameter(hp, end.help.parameter(globals.view.state, true), globals);
    end.help.locked()
}

/// `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) for a stack help vector `hp` of the geometry g at the end `first`
/// of the dimension data. O(1) and the projection.
///
/// - An end with a help vector: `vector(true)` of the help object, the transform of g in a state that is not 0, and
///   the projection onto g ([`crate::measure::help_root::vector_end_help_point`]).
/// - An end with no help object: [`plain_end_help_point`].
///
/// # Panics
///
/// For an end with a help parameter (the stack help point of the caller is then a help parameter, refer to
/// [`dm_relax_parameter`]), for a help object with no data, and for the panics of the two functions.
#[must_use]
pub fn dim_end_help_point(data: &DimensionData, first: bool, g: &BondGeometry, globals: &BondGlobals) -> HelpVector {
    let i = end_index(first);
    if let Some(end) = data.vectors[i] {
        return crate::measure::help_root::vector_end_help_point(&end, g, globals);
    }
    assert!(
        data.parameters[i].is_none(),
        "dm_help_point (0x38c340) of an end with a help parameter and a stack help vector comes with task G.7"
    );
    plain_end_help_point(data, first, g, &globals.view)
}

/// `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) for an end with no help object: unless the flag 0x01000000 of the
/// data (+123 bit 0) is set, `hp` gets `value(true)` of g (slot 169). The result is 0. O(1).
///
/// # Panics
///
/// If the end has a help point (a help vector of the projection, task G.7), or if g gets no help vector.
#[must_use]
pub fn plain_end_help_point(data: &DimensionData, first: bool, g: &BondGeometry, ctx: &ViewContext) -> HelpVector {
    let i = end_index(first);
    assert!(
        data.parameters[i].is_none() && !data.help_points[i],
        "dm_help_point (0x38c340) of an end with a help vector comes with task G.7"
    );
    let mut hp = HelpVector::new(g.kind).unwrap_or_else(|| {
        panic!(
            "dm_help_point (0x38c340) of the geometry type {} with no help vector comes with task G.7",
            g.kind.0
        )
    });
    if data.flags & NO_END_VALUE == 0 {
        hp.new_vector(g.value(ctx));
    }
    hp
}

/// `DCM2_dm_relax_parameter(&t, first, curve, data, other, nr)` (0x391ac0) for an ellipse curve with a help parameter
/// at the end `first` and a point at the other end with no help object. The result is the success and t. O(k) in the
/// iterations of the projection.
///
/// The two ends write the help points (`dm_help_point`). Then `DCM2_gm_turning_point` of the ellipse (type bits not
/// in 0xD0070) and the other end gives t in a new help parameter: `ellipse_point_turning_point`,
/// `ellipse_line_turning_point`, or `ellipse_circle_turning_point` with the help vector of the circle end. A
/// failure gives `parameter(true)` of the help point of the curve (`snapped_parameter` has no effect).
///
/// # Panics
///
/// For a curve that is not an ellipse, for the type 18 (`DCM2_gm_normal_tp`, task B.3), for an other end that is not a
/// point, a line, or a circle, and for an end of the curve with no help parameter.
#[must_use]
pub fn dm_relax_parameter(
    data: &DimensionData,
    first: bool,
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64) {
    // The type bits 0x10 (parametric), 0x20 (spline), 0x40 (conic), and the bits of the offsets of these curves are in
    // the mask 0xD0070: `DCM2_parametric_turning_point`.
    if matches!(
        curve.kind,
        GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
    ) || super::spline_root::is_offset_curve(curve.kind)
    {
        return super::spline_root::dm_relax_parameter(data, first, curve, other, globals);
    }
    let state = globals.view.state;
    let unmapped = |i: usize| data.parameters[i].is_some_and(|e| e.help.unmapped);
    let mut he = HelpParameter::new(unmapped(end_index(first)));
    if data.parameters[end_index(first)].is_none() && !help_point_available_at(data, first, curve.kind) {
        // The decompiled lines 260 thru 297: no help point at the end of the curve.
        return match curve.kind {
            GeometryKind::ELLIPSE if data.kind.0 == 18 => {
                not_ported("DCM2_ellipse_normal_near_point of dm_relax_parameter", 0x39_1ac0, "B.3")
            }
            GeometryKind::ELLIPSE => {
                if super::ellipse_near::ellipse_near_point(curve, other, &mut he, globals) == 0 {
                    return (false, 0.0);
                }
                (true, he.parameter(state, true))
            }
            GeometryKind::OFFSET_ELLIPSE if data.kind.0 == 18 => not_ported(
                "DCM2_ellipse_normal_near_point of an offset ellipse in dm_relax_parameter",
                0x39_1ac0,
                "C.1ew",
            ),
            GeometryKind::OFFSET_ELLIPSE => {
                // The decompiled lines 255 thru 271: the near point of the base ellipse (slot 114) with a new help
                // parameter of the base (the byte "unmapped" clear), then `new_parameter` of the help parameter of the
                // offset, and slot 227 (`snapped_parameter`, 0x2745c0) gives the parameter without a change.
                let base = curve.offset_base();
                let mut hb = HelpParameter::new(false);
                if super::ellipse_near::ellipse_near_point(&base, other, &mut hb, globals) == 0 {
                    return (false, 0.0);
                }
                new_parameter(&mut he, hb.parameter(state, true), globals);
                (true, he.parameter(state, true))
            }
            _ => (false, 0.0),
        };
    }
    assert!(
        matches!(curve.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE)
            && curve.type_bit() & PARAMETRIC_RELAX_BITS == 0,
        "DCM2_dm_relax_parameter (0x391ac0) of the geometry type {} comes with task B.3",
        curve.kind.0
    );
    parameter_end_help_point(data, first, &mut he, globals);
    // The help point of the other end is only read in the case of a circle. In the other cases, its asserts give the
    // stops.
    let other_help = dim_end_help_point(data, !first, other, globals);
    if data.kind.0 == 18 {
        not_ported("DCM2_gm_normal_tp of an ellipse", 0x39_1ac0, "B.3");
    }
    assert!(
        matches!(other.kind.0, 0 | 1 | 2 | 12),
        "DCM2_ellipse_turning_point (0x446fb0) of an ellipse and the geometry type {} comes with task B.3",
        other.kind.0
    );
    let mut he_out = HelpParameter::new(he.unmapped);
    let mut hp_out = HelpVector::default();
    // `DCM2_gm_turning_point` (0x5cf0e0) of the type 19 is `DCM2_offset_ellipse_turning_point` (0x5dab60): with no
    // extension on the offset or on its base, the turning point of the base ellipse (slot 114) with the help points of
    // the offset (refer to `turning_ellipse`).
    let ok = match other.kind {
        GeometryKind::LINE => ellipse_line_turning_point(curve, &he, other, &mut he_out, &mut hp_out, globals),
        GeometryKind::POINT => ellipse_point_turning_point(curve, &he, other, &mut he_out, &mut hp_out, globals),
        _ => ellipse_circle_turning_point(curve, &he, other, &other_help, &mut he_out, &mut hp_out, globals),
    };
    let t = if ok {
        he_out.parameter(state, true)
    } else {
        he.parameter(state, true)
    };
    (ok, t)
}

/// `DCM2_dim_end::dm_get_parameter(&t, curve, other, nr)` (0x392ea0) for the end `first` with a help parameter of an
/// ellipse. The result is the success and t. O(k) in the iterations of the projection.
///
/// A locked end gives `true` and `parameter(true)` of its help point. An end that is not locked gives
/// [`dm_relax_parameter`].
///
/// # Panics
///
/// For a locked end of an offset ellipse (its bound handler, task C.1gc), and for the panics of
/// [`dm_relax_parameter`].
#[must_use]
pub fn dm_get_parameter(
    data: &DimensionData,
    first: bool,
    curve: &BondGeometry,
    other: &BondGeometry,
    globals: &BondGlobals,
) -> (bool, f64) {
    if matches!(
        curve.kind,
        GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
    ) || super::spline_root::is_offset_curve(curve.kind)
    {
        return super::spline_root::dm_get_parameter(data, first, curve, other, globals);
    }
    let unmapped = data.parameters[end_index(first)].is_some_and(|e| e.help.unmapped);
    let mut hp = HelpParameter::new(unmapped);
    if parameter_end_help_point(data, first, &mut hp, globals) {
        // A locked end (+28 or +32 of the help object is 1, for example after the compute of an equal parameter):
        // slot 227 of the ellipse (`DCM2_parametric::snapped_parameter`, 0x307ba0) gives `parameter(true)` of the
        // help point with no change, because an ellipse has no discontinuity. Slot 199 (`bounds_handler`, 0x76d300)
        // of an ellipse with no extension gives no bound handler, thus the `nr_info` of the caller does not change.
        if curve.kind != GeometryKind::ELLIPSE {
            not_ported(
                "dm_get_parameter of a locked help parameter of an offset ellipse",
                0x39_2ea0,
                "C.1gc",
            );
        }
        return (true, hp.parameter(globals.view.state, true));
    }
    dm_relax_parameter(data, first, curve, other, globals)
}

/// The root of a point with a parametric partner: `DCM2_r_p_pa(b)` (0x7892f0) for an ellipse, an offset ellipse, a
/// parametric curve, a spline, or a conic partner. The result is 0. O(k) in the iterations of the projection. A
/// parametric curve, a spline, and a conic use the functions of [`super::spline_root`] for the parameter and the
/// evaluator: the original reads each partner through its slots, and a conic has no discontinuity.
///
/// 1. The side of the partner (`pn_discon_side_f`): 2 with no dimension data or with the bit 0x10 of the mask of the
///    end of the partner clear. Else `mask & 0x20 == 0`.
/// 2. The side 2: `dm_get_parameter` on the end of the partner. A success gives t, and the discontinuity of the
///    `nr_info` is null for an ellipse. A failure gives the current parameter of the end of the partner. Other sides
///    give the current parameter.
/// 3. P and P′ of the partner at t (slot 61 with `true`).
/// 4. If L is more than |P − p| and the partner is a circle (0x404), p becomes 2p − (dimension point).
/// 5. The root is 2 if 0 > (p − P) × P′, else 1.
/// 6. With w = p − (dimension point): if |w| ≤ L (or a NaN), the side is (−L)·L > (p − P) × P′, with two calls of
///    `set_alignment_on_dim_data`. Else the side is `normalise((w.y, −w.x))·normalise(P′) > (−L)·L`.
///
/// # Panics
///
/// For a partner of another type (task G.7), for a bond with no dimension data (the current
/// parameter of no dimension end), and for the panics of [`dm_get_parameter`] and of the evaluator.
pub fn r_p_pa(b: &mut BondData) -> i32 {
    let globals = b.globals;
    let ctx = globals.view;
    let curve = *b.fixed();
    assert!(
        matches!(
            curve.kind,
            GeometryKind::ELLIPSE
                | GeometryKind::PARAMETRIC
                | GeometryKind::SPLINE
                | GeometryKind::CONIC
                | GeometryKind::OFFSET_ELLIPSE
        ) || super::spline_root::is_offset_curve(curve.kind),
        "DCM2_r_p_pa (0x7892f0) of the partner type {} comes with task G.7",
        curve.kind.0
    );
    let p = b.gm_value();
    let data = b
        .dimension
        .expect("DCM2_r_p_pa (0x7892f0) of a bond with no dimension data comes with task B.3");
    let partner_first = !b.order;
    let side = pn_discon_side_f(b);
    let current = || current_parameter_f(&data, partner_first, &ctx);
    let t = if side == 2 {
        let (ok, t) = dm_get_parameter(&data, partner_first, &curve, b.moving(), &globals);
        if ok { t } else { current() }
    } else {
        current()
    };
    let (point, first) = super::spline_root::parametric_point(&curve, &ctx, t, side);
    let mut p = p;
    let l = globals.linear;
    if l > (point - p).length() && b.f_a_circle() {
        p = p * 2.0 - b.dimension_point();
    }
    let v5 = (p - point).cross(first);
    b.set_root(i32::from(0.0 > v5) + 1);
    let w = b.gm_value() - b.dimension_point();
    if crate::branch::jbe(w.length(), l) {
        let side = (-l) * l > v5;
        b.set_alignment_on_dim_data(side, false);
        b.set_alignment_on_dim_data(side, false);
    } else {
        let n = Vec2::new(w.y, -w.x).normalised();
        let side = n.dot(first.normalised()) > (-l) * l;
        b.set_alignment_on_dim_data(side, false);
    }
    0
}

/// The root of a parametric geometry that moves with a point partner: `DCM2_r_pa_p(b)` (0x789d00) for an ellipse or
/// a spline. The result is 0. O(k) in the iterations of the projection. Slot 61 gets the side of step 1, and
/// `anti_aligned_offset` (0x785540) is `false` for a geometry that is not an offset of an ellipse (slot 114 of the type
/// 3).
///
/// 1. q is the value of the partner (`gm_value_f`). The side of the end of the ellipse ([`pn_discon_side`]) 2 gives t
///    of [`dm_relax_parameter`] on that end. The original does not read the success, and the discontinuity of the
///    `nr_info` is null for an ellipse. The other sides give `parameter(true)` of that end (`current_parameter`,
///    0x2be2d0).
/// 2. P and P′ of the ellipse at t (slot 61 with `true`).
/// 3. If L is more than |P − q| and the partner is a circle (`f_a_circle`), q becomes 2q − (dimension point of the
///    partner).
/// 4. v = (q − P) × P′ (`D3U_vec2::operator*`), and `set_alignment_on_dim_data((−L)·L > v, false)`.
/// 5. `anti_aligned_offset` is `false` for an ellipse. The root is 2 if 0 > v, else 1.
///
/// # Panics
///
/// For a geometry that moves that is not an ellipse or a spline (task G.7), for a bond with no dimension data, and for
/// the panics of [`dm_relax_parameter`], [`current_parameter_f`], and the evaluator.
pub fn r_pa_p(b: &mut BondData) -> i32 {
    let globals = b.globals;
    let ctx = globals.view;
    let curve = *b.moving();
    assert!(
        matches!(
            curve.kind,
            GeometryKind::ELLIPSE
                | GeometryKind::PARAMETRIC
                | GeometryKind::SPLINE
                | GeometryKind::CONIC
                | GeometryKind::OFFSET_ELLIPSE
        ) || super::spline_root::is_offset_curve(curve.kind),
        "DCM2_r_pa_p (0x789d00) of the geometry type {} comes with task G.7",
        curve.kind.0
    );
    let mut q = b.gm_value_f();
    let data = b
        .dimension
        .expect("DCM2_r_pa_p (0x789d00) of a bond with no dimension data comes with task B.3");
    let moving_first = b.order;
    let side = pn_discon_side(b);
    let t = if side == 2 {
        dm_relax_parameter(&data, moving_first, &curve, b.fixed(), &globals).1
    } else {
        current_parameter_f(&data, moving_first, &ctx)
    };
    let (point, first) = super::spline_root::parametric_point(&curve, &ctx, t, side);
    let l = globals.linear;
    if l > (point - q).length() && b.f_a_circle() {
        q = q * 2.0 - b.dimension_point_f();
    }
    let v = (q - point).cross(first);
    b.set_alignment_on_dim_data((-l) * l > v, false);
    let v = if anti_aligned_offset(&curve, &ctx, t, l) { -v } else { v };
    b.set_root(i32::from(v < 0.0) + 1);
    0
}

/// `anti_aligned_offset(g, t)` (0x785540, static): `true` for an offset of an ellipse (slot 114 of the type 3, not the
/// geometry itself) whose tangent at t points against the tangent of its base: P′ of the offset and P′ of the base
/// (slot 61 with `true` and the side 2) with P′·P′ᵦ < −L·L (`comisd` with `jbe`, thus a NaN gives `false`). Each other
/// geometry gives `false`. O(1).
pub(crate) fn anti_aligned_offset(g: &BondGeometry, ctx: &ViewContext, t: f64, l: f64) -> bool {
    if g.kind != GeometryKind::OFFSET_ELLIPSE {
        return false;
    }
    let base = g.offset_base();
    if base.kind != GeometryKind::ELLIPSE {
        return false;
    }
    let first = g.offset_evaluator(ctx, t, true, false).first;
    let base_first = base.ellipse_evaluator(ctx, t, true).first;
    !crate::branch::jbe((-l) * l, first.dot(base_first))
}

/// `DCM2_bond_data::pn_discon_side()` (0x2be120): slot 10 of the dimension data with the geometry that moves, that is
/// the side of the discontinuity at the end of that geometry. 2 with no dimension data, with no help parameter at
/// that end, or with the bit 0x10 of the mask of that end clear. Else 1 if the bit 0x20 is clear, and 0 if it is set.
/// O(1).
#[must_use]
pub fn pn_discon_side(b: &BondData) -> i32 {
    b.dimension
        .and_then(|d| d.parameters[end_index(b.order)])
        .map_or(2, |e| {
            if e.mask & 0x10 == 0 {
                2
            } else {
                i32::from(e.mask & 0x20 == 0)
            }
        })
}

/// `DCM2_bond_data::pn_discon_side_f()` (0x2be150): the side of the discontinuity at the end of the partner. 2 with no
/// dimension data, with no help parameter at the end of the partner, or with the bit 0x10 of the mask of that end clear.
/// Else 1 if the bit 0x20 is clear, and 0 if it is set. O(1).
#[must_use]
pub fn pn_discon_side_f(b: &BondData) -> i32 {
    b.dimension
        .and_then(|d| d.parameters[end_index(!b.order)])
        .map_or(2, |e| {
            if e.mask & 0x10 == 0 {
                2
            } else {
                i32::from(e.mask & 0x20 == 0)
            }
        })
}

/// `DCM2_bond_data::current_parameter_f(&t)` (0x2be300): `parameter_value` of the end `first` of the dimension data,
/// that is `parameter(true)` of its help parameter. O(1).
///
/// # Panics
///
/// For an end with no help parameter. The original then writes no t (task G.7).
#[must_use]
pub fn current_parameter_f(data: &DimensionData, first: bool, ctx: &ViewContext) -> f64 {
    current_parameter_checked(Some(data), first, ctx)
        .expect("current_parameter_f (0x2be300) of an end with no help parameter comes with task G.7")
}

/// `DCM2_bond_data::current_parameter_f(&t)` (0x2be300) with its result. The original returns 0 and writes no t if
/// the bond has no dimension end (+24) or the other end has no help object (its +24): that gives `None` here. Else
/// `parameter_value` of that end, `parameter(true)` of its help parameter. O(1).
#[must_use]
pub fn current_parameter_checked(data: Option<&DimensionData>, first: bool, ctx: &ViewContext) -> Option<f64> {
    let end = data?.parameters[end_index(first)]?;
    Some(end.help.parameter(ctx.state, true))
}

/// `DCM2_dm_set_help_parameter(g, data, t, null)` (0x38c9b0) for the end `first` of the dimension data, with `kind`
/// the type of the geometry g of that end. O(1).
///
/// The function acts only if `DCM2_dimension_data::help_point_available(g)` (0x386220, `help_point_available_at` of
/// the end `first`) is `true`. Then
/// `DCM2_dimension_data::set_help_parameter(g, t, null)` (0x386650) finds the end of g, and
/// `DCM2_dim_end::set_help_parameter(t, null)` (0x3898a0) acts if the help object is not locked (+28 and +32 are not
/// 1): slot 30 ([`HelpParameter::set_value`]) in the state `state`, the bit 0 of the mask (+36), and the status (+32) 2.
/// Slot 30 of a help vector (`DCM2_help_vector::set_value(double)`, 0x619b40) is a `ret`, thus an end with a help
/// vector gets only the mask bit and the status. An end with no help object does not change.
///
/// # Panics
///
/// For an end with a help object and no data of a help parameter or a help vector.
pub fn dm_set_help_parameter(
    data: &mut DimensionData,
    first: bool,
    kind: GeometryKind,
    t: f64,
    state: crate::model::view::ApplyState,
) {
    dm_set_help_parameter_with_info(data, first, kind, t, state, None);
}

/// The status of a help object after `DCM2_dim_end::set_help_parameter(t, nr)` (0x3898a0) with the `nr_info` of a
/// 1-D solve. `info` is +8 of the `nr_info`, the status of the solver. The `nr_info` of a solve has +4 = 1 (refer to
/// [`NrSolveInfo`](super::spline_root::NrSolveInfo)). The statuses 3 thru 5 give 1, the statuses 15, 17, and 18 give
/// 0, and the other statuses keep 2. O(1).
#[must_use]
pub const fn help_status_after_solve(info: i32) -> i32 {
    match info {
        3..=5 => 1,
        15 | 17 | 18 => 0,
        _ => 2,
    }
}

/// `DCM2_dm_set_help_parameter(g, data, t, nr)` (0x38c9b0) with the `nr_info` `info` of a 1-D solve, or a null
/// `nr_info` for `None`. As [`dm_set_help_parameter`], then a help object that changes gets the status
/// [`help_status_after_solve`] of the status of the solve. O(1).
///
/// # Panics
///
/// As [`dm_set_help_parameter`].
pub fn dm_set_help_parameter_with_info(
    data: &mut DimensionData,
    first: bool,
    kind: GeometryKind,
    t: f64,
    state: crate::model::view::ApplyState,
    info: Option<super::spline_root::NrSolveInfo>,
) {
    if !help_point_available_at(data, first, kind) {
        return;
    }
    let status = info.map_or(2, |i| help_status_after_solve(i.status));
    let i = end_index(first);
    if let Some(end) = data.vectors[i].as_mut() {
        if !end.locked() {
            end.mask |= 1;
            end.status = status;
        }
        return;
    }
    let Some(end) = data.parameters[i].as_mut() else {
        assert!(
            !data.help_points[i],
            "DCM2_dim_end::set_help_parameter (0x3898a0) of an end with a help object and no data is not in the slice"
        );
        return;
    };
    if end.help.locked() {
        return;
    }
    end.help.set_value(state, t);
    end.mask |= 1;
    end.status = status;
}

/// The construction of a point with a parametric partner: `DCM2_t_p_pa(b, T)` (0x78cc00) for an ellipse partner with
/// no discontinuity. T gets the translation of the point, and the help parameter of the end of the ellipse in the copy
/// of the dimension data gets the parameter t. The result is [`TStatus::Exact`], or [`TStatus::Failed`] for a tangent
/// shorter than ε₁₀. O(k) in the iterations of the projection.
///
/// `DCM2_t_p_pa` goes to `t_p_pa_minimum` (0x78c7e0) if the type of the geometry that moves (+140) is not 0 and
/// `DCM2_bond_data::help_point_available` (0x2be180) is `false`. Else the static `t_p_pa` (0x788c50):
///
/// 1. The side of [`pn_discon_side_f`]. The side 2 gives t of [`dm_get_parameter`] on the end of the partner (the
///    result of the function is not read), and the discontinuity of the `nr_info`, which is null for an ellipse. The
///    other sides give t of [`current_parameter_f`].
/// 2. v = +64. With a specified alignment, v becomes |v|, and the sign s is −1 if the alignment byte (+240) is set,
///    else 1. Without it, s is 1 for the root 1 ([`BondData::kept_root`]) and −1 for the other roots.
/// 3. P and P′ of the partner at t (slot 61 with `true` and the side).
/// 4. If v is 0.0 (`ucomisd`, thus a NaN continues), the translation is P − p, with p = `gm_value`.
/// 5. Else, if ε₁₀ is more than |P′| (`comisd` with `jbe`), the result is 0 with no change. Else u = P′/|P′| and the
///    translation is (P − p) + (s·v)·(u.y, −u.x).
/// 6. `then_translate`, then [`dm_set_help_parameter`] of the partner with t, and the result 2.
///
/// The path with a discontinuity (`DCM2_discontinuity_checker`) does not occur for an ellipse. An offset of an ellipse
/// takes the same steps with its own evaluator: the static `t_p_pa` (0x788c50) has no test of `anti_aligned_offset`.
///
/// # Panics
///
/// For `t_p_pa_minimum`, for a partner that is not an ellipse, an offset of an ellipse, a spline, a conic, or a
/// parametric curve (task G.7), for a
/// bond with no dimension data, and for
/// the panics of [`dm_get_parameter`].
pub fn t_p_pa(b: &mut BondData, t: &mut Transform2d) -> TStatus {
    // `DCM2_bond_data::help_point_available` asks for the geometry that moves (+0), at the end `b.order`.
    let help_point_available = b
        .dimension
        .is_some_and(|d| help_point_available_at(&d, b.order, b.moving().kind));
    if b.moving_kind.0 != 0 && !help_point_available {
        return t_p_pa_minimum(b, t);
    }
    let globals = b.globals;
    let ctx = globals.view;
    let curve = *b.fixed();
    assert!(
        matches!(
            curve.kind,
            GeometryKind::ELLIPSE
                | GeometryKind::PARAMETRIC
                | GeometryKind::SPLINE
                | GeometryKind::OFFSET_ELLIPSE
                | GeometryKind::CONIC
        ),
        "DCM2_t_p_pa (0x78cc00) of the partner type {} comes with task G.7",
        curve.kind.0
    );
    let data = b
        .dimension
        .expect("DCM2_t_p_pa (0x78cc00) of a bond with no dimension data comes with task B.3");
    let partner_first = !b.order;
    let side = pn_discon_side_f(b);
    let parameter = if side == 2 {
        dm_get_parameter(&data, partner_first, &curve, b.moving(), &globals).1
    } else {
        current_parameter_f(&data, partner_first, &ctx)
    };
    let v = b.value;
    let (magnitude, sign) = if b.alignment_specified() {
        (v.abs(), if b.alignment { -1 } else { 1 })
    } else {
        (v, if b.kept_root() == 1 { 1 } else { -1 })
    };
    let (point, first) = super::spline_root::parametric_point(&curve, &ctx, parameter, side);
    let translation = if magnitude == 0.0 {
        point - b.gm_value()
    } else {
        let len = first.length();
        if !crate::branch::jbe(globals.epsilon, len) {
            return TStatus::Failed;
        }
        let u = div(first, len);
        let normal = Vec2::new(u.y, -u.x) * (f64::from(sign) * magnitude);
        (point - b.gm_value()) + normal
    };
    t.then_translate(translation);
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, partner_first, curve.kind, parameter, ctx.state);
    }
    TStatus::Exact
}

/// The maximum number of the iterations of [`t_p_pa_minimum`] (the counter 40 at 0x78c8d8).
const T_P_PA_MINIMUM_ITERATIONS: u32 = 40;

/// The static `t_p_pa_minimum(b, T)` (0x78c7e0) of `DCM2_t_p_pa` (0x78cc00): a geometry that moves and is not a point
/// (+140 not 0), with no help point available, moves along the normal of the parametric partner. The result is
/// [`TStatus::Exact`], or [`TStatus::Failed`] for a tangent shorter than ε₁₀ or for 40 iterations with no success.
/// O(k) in the iterations, each with the projection of `dm_get_parameter`.
///
/// 1. A copy of the geometry that moves (`DCM2_copy_geometry`), and a copy of the bond with the copy loaded
///    (`load_geom(copy, false)`). With v = +64: a specified alignment gives |v| and the sign −1 for the alignment byte
///    (+240), else 1. Without it, the sign is 1 for the root 1 ([`BondData::kept_root`]), else −1.
/// 2. The accumulated transform A starts as the identity. Each iteration: p = `value(true)` of the copy, t of
///    [`dm_get_parameter`] on the end of the partner (the curve is the partner, the other geometry is the copy), and
///    P, P′ of the partner at t (slot 61 with `true` and the side of [`pn_discon_side_f`] of `b`). If ε₁₀ > |P′|, the
///    result is [`TStatus::Failed`]. Else u = P′/|P′|, `A.then_translate((P − p) + (s·v)·(u.y, −u.x))`, and
///    `DCM2_gm_transform(A, copy)` (the copy gets the accumulated transform A again).
/// 3. The iterations stop when the root argument (+44) is not a minimum-distance root, or when
///    `measures_ok(false)` of the copy of the bond is true. Else, after 40 iterations, the result is
///    [`TStatus::Failed`].
/// 4. T becomes A ∘ T (`DCM2_transform_2d::apply`, with the angular resolution and ε₁₀), and
///    `DCM2_dm_set_help_parameter` writes t into the end of the partner. The result is [`TStatus::Exact`].
///
/// Measured in the feat sessions of the task C.1nk: 451 sessions reach this function after the near point of
/// `dm_parametric_dimension_point` for a DISTANCE with no help object.
///
/// # Panics
///
/// For a bond with no dimension data (the original reads a null end), and for the panics of [`dm_get_parameter`] and
/// [`crate::construct::circle_centre::measures_ok`].
fn t_p_pa_minimum(b: &mut BondData, t: &mut Transform2d) -> TStatus {
    let globals = b.globals;
    let ctx = globals.view;
    let curve = *b.fixed();
    let data = b
        .dimension
        .expect("t_p_pa_minimum (0x78c7e0) of a bond with no dimension data reads a null dimension end");
    let partner_first = !b.order;
    let (magnitude, sign) = if b.alignment_specified() {
        (b.value.abs(), if b.alignment { -1 } else { 1 })
    } else {
        (b.value, if b.kept_root() == 1 { 1 } else { -1 })
    };
    let side = pn_discon_side_f(b);
    let minimum = crate::measure::roots::CircleRoot(b.root_argument).is_minimum_distance();
    let mut copy = BondGeometry {
        copy: true,
        ..*b.moving()
    };
    let mut bond = *b;
    bond.load_geom(copy, false);
    let mut accumulated = Transform2d::IDENTITY;
    let mut parameter;
    let mut left = T_P_PA_MINIMUM_ITERATIONS;
    loop {
        let p = copy.value(&ctx);
        parameter = dm_get_parameter(&data, partner_first, &curve, &copy, &globals).1;
        let (point, first) = super::spline_root::parametric_point(&curve, &ctx, parameter, side);
        let len = first.length();
        if globals.epsilon > len {
            return TStatus::Failed;
        }
        let u = div(first, len);
        let normal = Vec2::new(u.y, -u.x) * (f64::from(sign) * magnitude);
        accumulated.then_translate((point - p) + normal);
        copy.apply_transform(&accumulated, &ctx);
        bond.load_geom(copy, false);
        if !minimum || crate::construct::circle_centre::measures_ok(&bond, false) {
            break;
        }
        left -= 1;
        if left == 0 {
            return TStatus::Failed;
        }
    }
    accumulated.compose_onto(t, globals.angular, globals.epsilon, false);
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, partner_first, curve.kind, parameter, ctx.state);
    }
    TStatus::Exact
}

/// The construction of an ellipse that moves with a point partner: `DCM2_t_pa_p(b, T, a3)` (0x789930) with no
/// discontinuity. T gets the translation that puts the ellipse at the point, and the help parameter of the end of the
/// ellipse gets the parameter t. The result is [`TStatus::Exact`]. O(k) in the iterations of the projection.
///
/// 1. q is the value of the partner (`gm_value_f`). The side of the end of the partner ([`pn_discon_side_f`]) 2 gives
///    t of [`dm_get_parameter`] on the end of the ellipse (+24), with the ellipse as the curve. The result of the
///    function is not read, and the discontinuity of the `nr_info` is null for an ellipse. The other sides give
///    `current_parameter` (0x2be2d0), that is [`current_parameter_f`] of the end of the ellipse.
/// 2. s = −1.0 if the root ([`BondData::kept_root`]) is 2, else 1.0. Then sv = s·v, with v = +64.
/// 3. `DCM2_parametric_derivatives` (0x77cdb0, then 0x77c850, [`super::spline_root::parametric_derivatives`]): P and P′ at t (slot 61
///    with `true` and the side), and u = P′/w with w = √(P′·P′). If w < ε (`cmpltsd` and `blendvpd`, thus a NaN
///    stays), w is 1.0. The ellipse of a rigid compute is a copy, thus slot 61 is the evaluator of a copy
///    ([`BondGeometry::copy_ellipse_evaluator`]). Measured with `gdb` in the CAD seed 6383.
/// 4. The translation is q − (P + sv·(u.y, −u.x)).
/// 5. [`dm_set_help_parameter`] of the ellipse with t, then `then_translate`, and the result 2.
///
/// The argument `a3` has no effect. The path with a discontinuity (`DCM2_discontinuity_checker`) does not occur for an
/// ellipse. A spline takes the same steps: its `dm_get_parameter` ([`super::spline_root::dm_get_parameter`]) leaves
/// the `nr_info` with no discontinuity, and slot 61 is the spline evaluator. `gdb` measured the CAD seed 22634: the two
/// calls of `DCM2_rigid_set_g_compute` move a spline (the type 5) to a point, and no `DCM2_discontinuity_checker` is
/// made. A parametric curve of the application (the type 4) with no discontinuity takes the same steps: slot 61 asks
/// the application for P, P′, and P″ (`DCM2_curve_data`).
///
/// # Panics
///
/// For a geometry that moves that is not an ellipse, a spline, or a parametric curve (task G.7), for a parametric
/// curve with discontinuities or a copy of a parametric curve (the `DCM2_discontinuity_checker` path, task G.7), for a
/// bond with no dimension data (task B.3), and for the panics of [`dm_get_parameter`] and [`current_parameter_f`].
pub fn t_pa_p(b: &mut BondData, t: &mut Transform2d) -> TStatus {
    let globals = b.globals;
    let ctx = globals.view;
    let curve = *b.moving();
    assert!(
        matches!(
            curve.kind,
            GeometryKind::ELLIPSE | GeometryKind::SPLINE | GeometryKind::PARAMETRIC
        ),
        "DCM2_t_pa_p (0x789930) of the geometry type {} comes with task G.7",
        curve.kind.0
    );
    assert!(
        curve.kind != GeometryKind::PARAMETRIC
            || (curve.copy_parametric.is_none()
                && curve.parametric.is_some_and(|r| r.curve.discontinuities.count() == 0)),
        "the DCM2_discontinuity_checker of DCM2_t_pa_p (0x789930) of a copy or of a parametric curve with \
         discontinuities comes with task G.7"
    );
    let q = b.gm_value_f();
    let data = b
        .dimension
        .expect("DCM2_t_pa_p (0x789930) of a bond with no dimension data comes with task B.3");
    let moving_first = b.order;
    let side = pn_discon_side_f(b);
    let parameter = if side == 2 {
        dm_get_parameter(&data, moving_first, &curve, b.fixed(), &globals).1
    } else {
        current_parameter_f(&data, moving_first, &ctx)
    };
    let sign = if b.kept_root() == 2 { -1.0 } else { 1.0 };
    let sv = sign * b.value;
    // The ellipse of a rigid compute is a copy: slot 61 of a copy is the copy evaluator (0x775fe0).
    let e = super::spline_root::parametric_derivatives(&curve, parameter, side, &globals);
    let u = e.tangent;
    let translation = q - (e.point + Vec2::new(u.y, -u.x) * sv);
    if let Some(d) = b.dimension.as_mut() {
        dm_set_help_parameter(d, moving_first, curve.kind, parameter, ctx.state);
    }
    t.then_translate(translation);
    TStatus::Exact
}

/// Return `true` for the two circle types (2 and 12): the type bits 0x404 of a geometry with a radius. O(1).
fn is_circle(g: &BondGeometry) -> bool {
    matches!(g.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
}

/// Return the end of the ellipse of a constraint between an ellipse (or an offset of an ellipse) and a point, a line,
/// or a circle: 1 if g2 is the ellipse, else 0. O(1).
///
/// # Panics
///
/// For other pairs of types: `DCM2_get_dimension_points` (0x38dea0) of the pair comes with task B.3.
#[must_use]
pub fn ellipse_end(g1: &BondGeometry, g2: &BondGeometry) -> usize {
    let ellipse = |g: &BondGeometry| matches!(g.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE);
    let plain = |g: &BondGeometry| matches!(g.kind, GeometryKind::POINT | GeometryKind::LINE) || is_circle(g);
    if plain(g1) && ellipse(g2) {
        return 1;
    }
    assert!(
        ellipse(g1) && plain(g2),
        "DCM2_get_dimension_points (0x38dea0) of the types {} and {} comes with task B.3",
        g1.kind.0,
        g2.kind.0
    );
    0
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for an ellipse with a help parameter at its end
/// and a point or a line at the other end, with stack help points h1 and h2 (`unmapped` 0). The result is 3, the point
/// of h1, the point of h2, and the help parameter of the ellipse end (h1 or h2). O(1), plus the projection of a point
/// in the turning point.
///
/// `help_point_available` is `true` for the ellipse, and `false` for the point and the line (their types are not in
/// the mask 0x3C107C). The help point of the ellipse gets t = `parameter(true)` of the help object of its end from
/// slot 15 of the data (`DCM2_dimension_data::help_parameter(first, &t)`, 0x37fdf0). With the manager globals byte
/// +146 clear, `frustum_dimension_parameter` (0x386340) gives bit 0 of the flag word +36 of the end as the result.
/// The two sides (slot 11 of the data) are 2. Then the decompiled label 17 runs:
///
/// - Bit 0 set (a solve wrote the parameter): the help point of the ellipse gets `new_parameter(t)`. If the manager
///   globals byte +19 (`best_code`) is clear, or if the other end has a type bit of 0x405 (a point), the help point of
///   the ellipse end gets that help parameter (`new_value`, slot 6), and the help point of the other end gets
///   `DCM2_gm_projected_point` of P(t) onto the other end: the point itself (slot 169), or `DCM2_ln_projected_point`
///   (0x5c2d40) for a line. These projections do not fail. For a line, the original then calls `asin` of the cross
///   product of the two tangent directions only for a value that is not in [−1, 1], which has no effect.
/// - Bit 0 clear: the label 42. `DCM2_dm_help_point` (0x38c5c0) gives the other end its value (slot 169, the result
///   0) and the ellipse `new_parameter(dimension_parameter(first))` (the result 1, as `parameter_end_help_point`). The
///   other end gets the projection of P(t) onto it. Then `DCM2_gm_turning_point` (0x5cf0e0) goes to the case of a
///   point or of a line of `DCM2_ellipse_turning_point` with the ellipse first (`ellipse_point_turning_point` and
///   `ellipse_line_turning_point`, the result 1). An offset of an ellipse with no extension
///   (`DCM2_offset_ellipse_turning_point`, 0x5dab60) uses the turning point of its base (slot 114).
///   `find_help_points` (0x38a0b0) with the case 0 gives 3 for two types with no radius (the mask 0x404).
///
/// `globals` is `None` for a caller that does not know the globals of the bonds. Gdb measured the two paths in the
/// wide session of the seed 1848 (size 30): a TANGENT between the ellipse 3 (end 0) and a line. In the state 1, bit 0
/// is clear: `DCM2_dm_distance` of `passify_unusable_dimensions` (`satisfied(1, 0, 0)`, no correction) gives m =
/// `0x3CC11687A8AE14A3`, as the port. In the state 4 (the support of a NORMAL), bit 0 is set: t =
/// `0x4017E9093915CB8E`, P = (`0x400266E13621DA9E`, `0xBFDDE3D7DFA23017`), and the projection onto the line
/// (`0x400266E13621DA9E`, `0xBFDDE3D7DFA23019`).
///
/// # Panics
///
/// - For the pairs that [`ellipse_end`] rejects, and if the ellipse end has no help parameter (task G.7).
/// - For a line with bit 0 set and the byte +19 set: the path with `DCM2_nr_info` and slot 232 of the help point of
///   the line (task B.3).
/// - With no `globals`, for a line, and for bit 0 clear.
#[must_use]
pub fn point_ellipse_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    ctx: &ViewContext,
    globals: Option<&BondGlobals>,
) -> (i32, Vec2, Vec2, HelpParameter) {
    point_ellipse_dimension_points_at(g1, g2, data, ctx, globals, None)
}

/// [`point_ellipse_dimension_points`] with the circle root and the tolerances of `find_help_points` (0x38a0b0) for a
/// circle with a help point at the other end ([`circle_ellipse_dimension_points`]), or `None` for a caller that does
/// not know them. O(k) in the iterations of the projection.
///
/// # Panics
///
/// As [`point_ellipse_dimension_points`].
fn point_ellipse_dimension_points_at(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    ctx: &ViewContext,
    globals: Option<&BondGlobals>,
    circle_help: Option<(i32, PointTolerances)>,
) -> (i32, Vec2, Vec2, HelpParameter) {
    let end = ellipse_end(g1, g2);
    let (ellipse, other) = if end == 1 { (g2, g1) } else { (g1, g2) };
    if !help_point_available_at(data, end == 0, ellipse.kind) && !help_point_available_at(data, end == 1, other.kind) {
        return near_dimension_points(g1, g2, ellipse, end, globals, circle_help);
    }
    if is_circle(other) {
        let globals = globals.unwrap_or_else(|| {
            panic!("DCM2_get_dimension_points (0x38dea0) of an ellipse and a circle with no globals of the bonds")
        });
        let (result, on_circle, help) =
            circle_ellipse_dimension_points(ellipse, other, data, end, globals, circle_help);
        let on_ellipse = help_parameter_point(ellipse, &help, &globals.view);
        return if end == 1 {
            (result, on_circle, on_ellipse, help)
        } else {
            (result, on_ellipse, on_circle, help)
        };
    }
    let solved = data.parameters[end].is_some_and(|e| e.mask & 1 != 0);
    let needs_globals = !solved || other.kind == GeometryKind::LINE;
    assert!(
        !needs_globals || globals.is_some(),
        "DCM2_get_dimension_points (0x38dea0) of an ellipse and the type {} with no globals of the bonds",
        other.kind.0
    );
    let (help, projected) = if solved {
        let help = point_ellipse_help_parameter(data, end, ctx);
        let on_ellipse = help_parameter_point(ellipse, &help, ctx);
        let projected = if other.kind == GeometryKind::POINT {
            other.value(ctx)
        } else {
            assert!(
                globals.is_some_and(|g| !g.best_code),
                "DCM2_get_dimension_points (0x38dea0) of an ellipse and a line with the byte use best code (manager \
                 globals +19) comes with task B.3"
            );
            let projected = crate::system::compute::ln_projected_point(on_ellipse, other, ctx);
            // `DCM2_geometry::tangent_direction` (0x5c0810) of the line: slot 52 with `(true, true)`. The result goes
            // only to `asin`, but a line with no cache logs the read.
            let _ = other.line_direction(ctx, true, true);
            projected
        };
        (help, projected)
    } else {
        let globals = globals.expect("the globals of the bonds");
        ellipse_label_42(ellipse, other, data, end, globals)
    };
    let on_ellipse = help_parameter_point(ellipse, &help, ctx);
    if end == 1 {
        (3, projected, on_ellipse, help)
    } else {
        (3, on_ellipse, projected, help)
    }
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) of an ellipse end with no help object and an
/// other end with no help point: `help_point_available` (0x386220) gives `false` for the two ends, thus the original
/// takes the path of the decompiled lines 287 thru 357 with the near points. O(k) in the iterations of the near point.
///
/// `DCM2_gm_near_point(&p, &q, g2, g1, &failed)` gives p on g1 and q on g2, and the help points get `new_vector` of
/// them ([`crate::measure::dimension_points::plain_dimension_points`]). The root 0 gives 3, or 0 for a failure. An
/// other root gives 0 for a failure, else 3 or 2 from the circle signs of the root and of
/// `DCM2_dm_build_min_dist_root`. The help parameter of the ellipse gets the base of `new_vector` (slot 7, 0x61a140,
/// [`help_parameter_of_vector`]), and its point is the point of the ellipse at that parameter.
///
/// Measured with `gdb` in the feat session of the seed 337 (`post_solve_satisfied`, 0x63b640, after the jiggled
/// compute): a DISTANCE of 3.16 with no help object between the circle 2 and the ellipse 3 calls `DCM2_gm_near_point`
/// in `DCM2_get_dimension_points`, whose result is 3, and `DCM2_correct_dimension_points` gives 1 (m = 3.16). The
/// start parameter 0.0 of the turning point gave the far side of the ellipse (m = 6.156) instead.
///
/// # Panics
///
/// With no `globals` or no circle root of the caller (the root of `DCM2_dm_distance` that the port does not know), and
/// for the panics of the near point.
fn near_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    ellipse: &BondGeometry,
    end: usize,
    globals: Option<&BondGlobals>,
    circle_help: Option<(i32, PointTolerances)>,
) -> (i32, Vec2, Vec2, HelpParameter) {
    let (Some(globals), Some((root, _))) = (globals, circle_help) else {
        not_ported(
            "DCM2_get_dimension_points of an ellipse end with no help object, with no globals or no \
             circle root of the caller",
            0x38_dea0,
            "G.7",
        )
    };
    let ctx = &globals.view;
    let (mut h1, mut h2) = (HelpVector::default(), HelpVector::default());
    let result = crate::measure::dimension_points::plain_dimension_points(
        g1,
        g2,
        root,
        &mut h1,
        &mut h2,
        ctx,
        globals.linear,
        Some(globals),
    );
    let (on_ellipse, on_other) = if end == 1 { (&h2, &h1) } else { (&h1, &h2) };
    let mut help = HelpParameter::new(false);
    if let Some(base) = help_parameter_of_vector(ellipse, on_ellipse.base, globals) {
        help.base = base;
    }
    let w_ellipse = help_parameter_point(ellipse, &help, ctx);
    let w_other = on_other.vector(ctx.state, true);
    if end == 1 {
        (result, w_other, w_ellipse, help)
    } else {
        (result, w_ellipse, w_other, help)
    }
}

/// The label 42 of [`point_ellipse_dimension_points`] for the ellipse end `end`: the help parameter of the ellipse
/// and the help vector of the other end (a point or a line) of `DCM2_gm_turning_point` (0x5cf0e0). O(k) in the
/// iterations of the projection of a point.
fn ellipse_label_42(
    ellipse: &BondGeometry,
    other: &BondGeometry,
    data: &DimensionData,
    end: usize,
    globals: &BondGlobals,
) -> (HelpParameter, Vec2) {
    let ctx = &globals.view;
    let mut he = HelpParameter::new(false);
    parameter_end_help_point(data, end == 0, &mut he, globals);
    // `DCM2_dm_help_point` of the other end (`value(true)`, slot 169), then the projection of P(t) onto it
    // (`DCM2_gm_projected_point`). The turning point does not read these help vectors, but a line with no cache logs
    // the reads.
    let _ = other.value(ctx);
    let _ =
        crate::measure::dimension_points::gm_projected_point(help_parameter_point(ellipse, &he, ctx), other, globals);
    let mut he_out = HelpParameter::new(false);
    let mut ho_out = HelpVector::default();
    // `DCM2_gm_turning_point` (0x5cf0e0) of the type 19 is `DCM2_offset_ellipse_turning_point` (0x5dab60): with no
    // extension, the turning point of the base ellipse (slot 114) with the help points of the offset.
    if other.kind == GeometryKind::POINT {
        ellipse_point_turning_point(ellipse, &he, other, &mut he_out, &mut ho_out, globals);
    } else {
        ellipse_line_turning_point(ellipse, &he, other, &mut he_out, &mut ho_out, globals);
    }
    (he_out, ho_out.vector(ctx.state, true))
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) for an ellipse with a help parameter at the end
/// `end` and a circle (the type bits 0x404) at the other end. The result is the result of the original, the point of
/// the help vector of the circle, and the help parameter of the ellipse. O(k) in the iterations of the projection.
///
/// The circle has no help point (its type is not in the mask 0x3C107C), thus the steps of the label 17 run:
///
/// - Bit 0 of the end set (a solve wrote the parameter): the type bits of a circle are in the mask 0x405, thus the
///   byte `best_code` has no effect. The ellipse end gets the help parameter of the end (`new_value`), and the circle
///   gets `DCM2_gm_projected_point` (0x5c4bb0) of P(t) onto the circle: c + r·`normalise(P − c)`. The projection
///   onto a circle does not fail, thus the result is 3. The type bits of a circle skip the tangent directions.
/// - Bit 0 clear: the type bits 0x404 of the circle skip the label 42. `DCM2_dm_help_point` (0x38c5c0) of the ellipse
///   end ([`parameter_end_help_point`]), and the help vector of the circle gets the projection of P(t) onto the circle.
///   Then `DCM2_gm_turning_point` (0x5cf0e0): with the circle first, `circle_turning_point` (0x5ce3b0) gives the
///   ellipse to `DCM2_gm_turning_point` with the ends exchanged. `DCM2_ellipse_turning_point` (0x446fb0) takes the case
///   of a circle ([`ellipse_circle_turning_point`]), whose result is 1. The result is 3 for a turning point, else 0.
///   An offset of an ellipse with no extension (`DCM2_offset_ellipse_turning_point`, 0x5dab60) uses the turning point
///   of its base (slot 114). The original does not call `find_help_points` on this path.
///
/// A circle with a help point (its type bit 0x4 is in the mask 0x3C107C) takes the label 42, or the label 56 for an
/// ellipse end with bit 0: the help parameter of the ellipse (of the solve, or of `DCM2_dm_help_point`), and the help
/// vector of the circle of `DCM2_dm_help_point` ([`dm_help_point_with_byte`]). Each end has a help object, thus no
/// projection occurs. Then the turning point, and `find_help_points` (0x38a0b0) with the case 0 of the two points
/// (`circle_help`, the circle root and the tolerances of the caller), which gives the result.
///
/// # Panics
///
/// If the ellipse end has no help parameter (task G.7), for a circle with a help point with no `circle_help`, for the
/// results 1 and 2 of `find_help_points` (the cases 1 thru 7 of `DCM2_get_improved_dimension_points` and the label 37
/// of `DCM2_dm_distance`, task B.3), and for the panics of the projection.
fn circle_ellipse_dimension_points(
    ellipse: &BondGeometry,
    circle: &BondGeometry,
    data: &DimensionData,
    end: usize,
    globals: &BondGlobals,
    circle_help: Option<(i32, PointTolerances)>,
) -> (i32, Vec2, HelpParameter) {
    let ctx = &globals.view;
    let solved = data.parameters[end].is_some_and(|e| e.mask & 1 != 0);
    if help_point_available_at(data, end == 1, circle.kind) {
        let Some((root, tol)) = circle_help else {
            panic!(
                "DCM2_get_dimension_points (0x38dea0) of an ellipse and a circle with a help point needs the root of \
                 find_help_points: task B.3"
            )
        };
        let he = if solved {
            point_ellipse_help_parameter(data, end, ctx)
        } else {
            let mut he = HelpParameter::new(false);
            parameter_end_help_point(data, end == 0, &mut he, globals);
            he
        };
        let mut hc = HelpVector::default();
        let _ = dm_help_point_with_byte(
            circle,
            data,
            end == 1,
            &mut hc,
            ctx,
            globals.accuracy,
            globals.prepare_undone,
        );
        let mut he_out = HelpParameter::new(false);
        let mut hc_out = HelpVector::default();
        ellipse_circle_turning_point(ellipse, &he, circle, &hc, &mut he_out, &mut hc_out, globals);
        let mut hv = HelpVector::default();
        hv.new_vector(help_parameter_point(ellipse, &he_out, ctx));
        let result = if end == 0 {
            find_help_points(ellipse, circle, root, &mut hv, &mut hc_out, 0, ctx, tol)
        } else {
            find_help_points(circle, ellipse, root, &mut hc_out, &mut hv, 0, ctx, tol)
        };
        assert!(
            result != 1,
            "the result 1 of find_help_points (0x38a0b0) of an ellipse and a circle with a help point (the cases 1 \
             thru 7 of DCM2_get_improved_dimension_points, and the label 37 of DCM2_dm_distance) comes with task B.3"
        );
        return (result, hc_out.vector(ctx.state, true), he_out);
    }
    let project = |help: &HelpParameter| {
        crate::measure::dimension_points::gm_projected_point(help_parameter_point(ellipse, help, ctx), circle, globals)
    };
    if solved {
        let help = point_ellipse_help_parameter(data, end, ctx);
        let (on_circle, failed) = project(&help);
        return (if failed { 0 } else { 3 }, on_circle, help);
    }
    let mut he = HelpParameter::new(false);
    parameter_end_help_point(data, end == 0, &mut he, globals);
    let mut hc = HelpVector::default();
    hc.new_vector(project(&he).0);
    let mut he_out = HelpParameter::new(false);
    let mut hc_out = HelpVector::default();
    let found = ellipse_circle_turning_point(ellipse, &he, circle, &hc, &mut he_out, &mut hc_out, globals);
    (if found { 3 } else { 0 }, hc_out.vector(ctx.state, true), he_out)
}

/// Return `true` for two ellipses with no offset: the pair of [`ellipses_dimension_points`]. O(1).
fn two_ellipses(g1: &BondGeometry, g2: &BondGeometry) -> bool {
    g1.kind == GeometryKind::ELLIPSE && g2.kind == GeometryKind::ELLIPSE
}

/// `DCM2_get_dimension_points(e1, e2, data, root, h1, h2)` (0x38dea0) for two ellipses, each with a help parameter at
/// its end. The result is the result of the original and the points of the help parameters h1 and h2. O(k) in the
/// iterations of the solve.
///
/// The two ends have a help point. The help parameter of an end with bit 0 set (a solve wrote the parameter) gets
/// `new_parameter` of `parameter(true)` of the help object of the end ([`point_ellipse_help_parameter`]), the first
/// end first. Then the label 17:
///
/// - Two ends with bit 0: with the byte `use_best_code` clear, `DCM2_gm_turning_point` with a `DCM2_nr_info`. The
///   result is 3 for a turning point, else 0.
/// - One end with bit 0: `DCM2_dm_help_point` (0x38c5c0) of the other end ([`parameter_end_help_point`]), then
///   `DCM2_gm_turning_point` with no `nr_info`. A turning point goes to `find_help_points` (0x38a0b0) with the case 0,
///   which gives 3 for two ends with no radius. Else the result is 0.
/// - No end with bit 0: the label 42. `DCM2_dm_help_point` of the first end, then of the second end. Each end has a
///   help object, thus each gives 1, and no projection occurs. A turning point goes to `find_help_points`, which gives
///   3. Else h1 and h2 get `new_value` of the help points, and the result is 0.
///
/// `DCM2_gm_turning_point` (0x5cf0e0) goes to the case 3 of `DCM2_ellipse_turning_point` (0x446fb0): `ellipse_ellipse_tp`
/// ([`super::ellipse_near::ellipse_ellipse_tp`]) from `parameter(true)` of the two help points gives (o1, o2), and h1
/// and h2 get `new_parameter` of o1 and o2. The `nr_info` only receives a copy of the info of the solve.
///
/// # Panics
///
/// For an end with no help parameter (task G.7), for two ends with bit 0 and the byte `use_best_code` (the parallel
/// tangent directions of the help points, task B.3), and for the panics of the solve.
fn ellipses_dimension_points(
    e1: &BondGeometry,
    e2: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> (i32, Vec2, Vec2) {
    assert!(
        data.parameters.iter().all(Option::is_some),
        "DCM2_get_dimension_points (0x38dea0) of two ellipses with an end with no help parameter comes with task G.7"
    );
    let ctx = &globals.view;
    let solved = |end: usize| data.parameters[end].is_some_and(|e| e.mask & 1 != 0);
    assert!(
        !(solved(0) && solved(1) && globals.best_code),
        "DCM2_get_dimension_points (0x38dea0) of two solved ellipses with use_best_code comes with task B.3"
    );
    let mut help = [HelpParameter::new(false); 2];
    for (end, h) in help.iter_mut().enumerate() {
        if solved(end) {
            *h = point_ellipse_help_parameter(data, end, ctx);
        }
    }
    for (end, h) in help.iter_mut().enumerate() {
        if !solved(end) {
            parameter_end_help_point(data, end == 0, h, globals);
        }
    }
    let [t1, t2] = help.map(|h| h.parameter(ctx.state, true));
    let (found, o1, o2) = super::ellipse_near::ellipse_ellipse_tp(e1, e2, t1, t2, globals);
    if !found {
        return (
            0,
            help_parameter_point(e1, &help[0], ctx),
            help_parameter_point(e2, &help[1], ctx),
        );
    }
    let (mut h1, mut h2) = (HelpParameter::new(false), HelpParameter::new(false));
    new_parameter(&mut h1, o1, globals);
    new_parameter(&mut h2, o2, globals);
    (
        3,
        help_parameter_point(e1, &h1, ctx),
        help_parameter_point(e2, &h2, ctx),
    )
}

/// The help point of the ellipse end `end` in [`point_ellipse_dimension_points`]: a new help parameter
/// (`DCM2_new_help_point`, 0x61c610, +72 = 3) with `new_parameter(parameter(true))` of the help object of the end.
/// O(1).
///
/// # Panics
///
/// If the end has no help parameter (task G.7).
#[must_use]
pub fn point_ellipse_help_parameter(data: &DimensionData, end: usize, ctx: &ViewContext) -> HelpParameter {
    let end = data.parameters[end]
        .expect("DCM2_get_dimension_points (0x38dea0) of an ellipse end with no help parameter comes with task G.7");
    let mut help = HelpParameter::new(false);
    help.new_parameter(
        end.help.parameter(ctx.state, true),
        ParametricLimits::ELLIPSE,
        ctx.epsilon,
    );
    help
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) for an ellipse with a help parameter
/// at its end and a point or a line at the other end ([`ellipse_end`]). The help point of the ellipse end is a new help
/// point of the ellipse (`DCM2_help_point(g, unmapped)`). The result is the result of the original and the help
/// parameter of the ellipse end. O(k) in the iterations of the projection.
///
/// [`point_ellipse_dimension_points`] gives the result 3, thus s = 1 and e = |w1 − w2|. Each compare with L (manager
/// globals +88) is `comisd` with `ja`: a NaN does not agree.
///
/// 1. If L > |e − target|, the result is 1, and the ellipse end gets the help parameter of the dimension points
///    (slot 6, `new_value`).
/// 2. The two ends have no type bit of 0x404 (no radius), thus the cases of `find_help_points` do not run. If L >
///    |−e − target|, the result is −1, with the same help parameter.
/// 3. If L > |target|: the type bits of a point (0x1), of a line (0x2), and of an ellipse (0x8) are not in the mask
///    0xD0070, thus `DCM2_gm_near_point(&p, &q, g2, g1, &failed)` (0x5ccef0) runs, with p on g1 and q on g2. For a
///    point g1, p is the point (slot 169) and q is `DCM2_gm_projected_point(p, g2, null)` (0x5c4bb0), that is
///    `DCM2_ellipse_projected_point` ([`ellipse_projected_point_of`]). The other pairs go to
///    [`crate::measure::dimension_points::gm_near_point_with_globals`]. If the near points do not fail and L > ||p −
///    q| − target|, the result is 1, and the ellipse end gets `new_vector` of its near point (slot 7,
///    `DCM2_help_parameter::new_vector`, 0x61a140): the base parameter (+120) is [`ellipse_parameter`] of the point
///    − centre (slot 55 with `true`), with no map into the period.
/// 4. Else `check_ends(g1, g2, target, h1, h2)` (0x389c80): the ellipse has the alias 3, and
///    `DCM2_ellipse::parametric_limits` (0x43c250) of an ellipse with no extension gives `false`, thus the result is
///    0 ([`crate::measure::correct_points::check_ends`]). The help point stays the new help point.
///
/// Measured with `gdb` in the CAD models of the seeds 527 and 2422 (the calls from `DCM2_dm_distance` at 0x395b43): the
/// bits of p, q, and the base of h2 agree with the port in each near-point call, for example the base
/// `0x40109167D183FDB8` and `0x4009D33C6A7AE8D8` in 527 and `0x4007B8FB928B3FE1` in 2422. In 2422, the targets 2.7 and
/// 1.61 go to `check_ends`, which gives 0.
///
/// # Panics
///
/// For the panics of [`point_ellipse_dimension_points`] and [`ellipse_projected_point_of`].
#[must_use]
pub fn point_ellipse_correct_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    target: f64,
    globals: &BondGlobals,
) -> (i32, HelpParameter) {
    point_ellipse_correct_dimension_points_at(g1, g2, data, target, globals, None)
}

/// [`point_ellipse_correct_dimension_points`] with `circle_help`, the circle root and the tolerances of the caller,
/// which an ellipse and a circle need (`ellipse_circle_correct_dimension_points`: the steps of
/// `DCM2_correct_dimension_points` with `find_help_points` and the near points). O(k) in the iterations of the
/// projection.
///
/// # Panics
///
/// For two ellipses, for an ellipse and a circle with no `circle_help`, and as
/// [`point_ellipse_correct_dimension_points`].
#[must_use]
pub fn point_ellipse_correct_dimension_points_at(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    target: f64,
    globals: &BondGlobals,
    circle_help: Option<(i32, PointTolerances)>,
) -> (i32, HelpParameter) {
    let ctx = &globals.view;
    let linear = globals.linear;
    assert!(
        !two_ellipses(g1, g2),
        "DCM2_correct_dimension_points (0x38f3c0) of two ellipses (DCM2_gm_near_point of two ellipses) comes with \
         task B.3"
    );
    let end = ellipse_end(g1, g2);
    if is_circle(g1) || is_circle(g2) {
        let circle_help = circle_help.unwrap_or_else(|| {
            panic!(
                "DCM2_correct_dimension_points (0x38f3c0) of an ellipse and a circle needs the root of \
                 find_help_points: task B.3"
            )
        });
        return ellipse_circle_correct_dimension_points(g1, g2, data, target, globals, circle_help);
    }
    let (_, w1, w2, points) = point_ellipse_dimension_points(g1, g2, data, ctx, Some(globals));
    let agrees = |e: f64| !crate::branch::jbe(linear, (e - target).abs());
    let e = (w1 - w2).length();
    if agrees(e) {
        return (1, points);
    }
    if agrees(-e) {
        return (-1, points);
    }
    let mut help = HelpParameter::new(false);
    if !crate::branch::jbe(linear, target.abs()) {
        let ellipse = if end == 1 { g2 } else { g1 };
        if ellipse.kind == GeometryKind::OFFSET_ELLIPSE {
            not_ported(
                "DCM2_gm_projected_point of an offset ellipse in DCM2_correct_dimension_points",
                0x5c_4bb0,
                "C.1ew",
            );
        }
        // `DCM2_gm_near_point(&p, &q, g2, g1, &failed)`: p on g1 and q on g2.
        let (p, q, failed) = if g1.kind == GeometryKind::POINT {
            let p = g1.value(ctx);
            (p, ellipse_projected_point_of(p, g2, globals).0, false)
        } else {
            crate::measure::dimension_points::gm_near_point_with_globals(g2, g1, linear, globals)
        };
        if !failed && agrees((p - q).length()) {
            let on_ellipse = if end == 1 { q } else { p };
            help.base = ellipse_parameter(ellipse, on_ellipse - ellipse.ellipse_centre(ctx, true), globals);
            return (1, help);
        }
    }
    let result = crate::measure::correct_points::check_ends(g1, g2, target, linear);
    (result, help)
}

/// `DCM2_correct_dimension_points(g1, g2, data, root, target, h1, h2)` (0x38f3c0) of an ellipse and a circle, with the
/// circle root and the tolerances `circle_help` of the caller. The result is the result of the original and the help
/// parameter of the ellipse end. O(k) in the iterations of the projection, plus at most seven calls of
/// [`find_help_points`].
///
/// 1. `DCM2_get_dimension_points` ([`point_ellipse_dimension_points_at`] with `circle_help`) gives w1, w2, the help
///    parameter of the ellipse, and the result. A result 0 goes to step 4. The sign s is −1 for the result 2, else 1.
///    If L > |s·|w1 − w2| − target|, the result is s, with the help parameter of the dimension points.
/// 2. The circle has a radius (the type bits 0x404), thus `find_help_points` with the cases 1 to 7 changes the help
///    points (only the help vector of the circle can get a mirror). A result 2 gives s = −1, and 3 gives s = 1. If L
///    > |s·|w1 − w2| − target| with the new points, the result is s, with the same help parameter of the ellipse.
/// 3. If L > |target| and no end has a type bit of the mask 0xD0070 (an offset ellipse has one),
///    `DCM2_gm_near_point(&p, &q, g2, g1, &failed)` gives p on g1 and q on g2. If the points do not fail and L >
///    ||p − q| − target|, the result is 1, and the ellipse end gets `new_vector` of its near point
///    ([`ellipse_parameter`] of the point − centre).
/// 4. Else `check_ends` (0x389c80), which gives 0 for two ends that are not points.
///
/// Each compare with L is `comisd` with `ja`: a NaN does not agree.
///
/// # Panics
///
/// For the panics of [`point_ellipse_dimension_points_at`], [`find_help_points`], and the near point.
fn ellipse_circle_correct_dimension_points(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    target: f64,
    globals: &BondGlobals,
    circle_help: (i32, PointTolerances),
) -> (i32, HelpParameter) {
    let ctx = &globals.view;
    let linear = globals.linear;
    let (root, tol) = circle_help;
    let agrees = |e: f64| !crate::branch::jbe(linear, (e - target).abs());
    let end = ellipse_end(g1, g2);
    let (points, w1, w2, help) = point_ellipse_dimension_points_at(g1, g2, data, ctx, Some(globals), Some(circle_help));
    if points != 0 {
        if let Some(sign) = crate::measure::correct_points::correct_circle_dimension_points(
            g1, g2, root, points, w1, w2, target, ctx, tol,
        ) {
            return (sign, help);
        }
        // An offset ellipse (the type 19) has a type bit of the mask 0xD0070, which skips the near points.
        let near_types = (g1.type_bit() | g2.type_bit()) & 0xD_0070 == 0;
        if near_types && !crate::branch::jbe(linear, target.abs()) {
            let (p, q, failed) = crate::measure::dimension_points::gm_near_point_with_globals(g2, g1, linear, globals);
            if !failed && agrees((p - q).length()) {
                let ellipse = if end == 1 { g2 } else { g1 };
                let on_ellipse = if end == 1 { q } else { p };
                let mut near = HelpParameter::new(false);
                near.base = ellipse_parameter(ellipse, on_ellipse - ellipse.ellipse_centre(ctx, true), globals);
                return (1, near);
            }
        }
    }
    let result = crate::measure::correct_points::check_ends(g1, g2, target, linear);
    (result, HelpParameter::new(false))
}

/// The measure of `DCM2_dm_distance` (0x395570) for an ellipse with a help parameter at its end and a point or a line
/// at the other end ([`ellipse_end`]), after the correction: a DISTANCE gives `DCM2_get_improved_dimension_points`
/// (0x38ed50), which is [`point_ellipse_dimension_points`] for ends with no radius. A COINCIDENT and a TANGENT give
/// [`point_ellipse_dimension_points`]. The result 3 gives m = |w2 − w1|, the result 2 gives −|w2 − w1|, and the result 0
/// gives `false` and 0.0. The
/// result is the flag and m. `globals` is `None` for a caller that does not know the globals of the bonds. O(1), plus
/// the turning point.
///
/// A circle at the other end gives the result 3 or 0 in `DCM2_get_improved_dimension_points` (0x38ed50, the type bits
/// 0x404): only the result 2 or 1 goes to `find_help_points`. Two ellipses take `ellipses_dimension_points`.
///
/// # Panics
///
/// For the help points of the data (the flag 0x40 of +122, task G.7), and for the panics of
/// [`point_ellipse_dimension_points`].
#[must_use]
pub fn point_ellipse_measured_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    ctx: &ViewContext,
    globals: Option<&BondGlobals>,
) -> (bool, f64) {
    measured_distance_at(g1, g2, data, ctx, globals, None)
}

/// [`point_ellipse_measured_distance`] with the circle root and the tolerances of `find_help_points` for a circle with
/// a help point ([`circle_ellipse_dimension_points`]). O(k) in the iterations of the projection.
///
/// # Panics
///
/// As [`point_ellipse_measured_distance`].
fn measured_distance_at(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    ctx: &ViewContext,
    globals: Option<&BondGlobals>,
    circle_help: Option<(i32, PointTolerances)>,
) -> (bool, f64) {
    assert!(
        data.flags & DATA_HELP_POINTS == 0,
        "the help points of the data in DCM2_dm_distance (0x395570) of an ellipse come with task G.7"
    );
    let (result, w1, w2) = if two_ellipses(g1, g2) {
        let globals = globals.unwrap_or_else(|| {
            panic!("DCM2_get_dimension_points (0x38dea0) of two ellipses with no globals of the bonds")
        });
        ellipses_dimension_points(g1, g2, data, globals)
    } else {
        let (result, w1, w2, _) = point_ellipse_dimension_points_at(g1, g2, data, ctx, globals, circle_help);
        (result, w1, w2)
    };
    if result == 0 {
        return (false, 0.0);
    }
    // The result 2 (the case 2 of `DCM2_dm_distance`, decompiled lines 205 thru 214) gives −w.
    let w = (w2 - w1).length();
    (true, if result == 2 { -w } else { w })
}

/// `DCM2_dm_distance(&m, g1, g2, data, root, correct, target, h1, h2, null, false)` (0x395570) for an ellipse with a
/// help parameter at its end and a point or a line at the other end ([`ellipse_end`]). The result is the flag and m.
/// O(k) in the iterations of the projection.
///
/// The data has a help point (`n_help_points` is not 0), thus the root 0 does not go to `DCM2_m_1d`. With `correct`,
/// a result other than 0 of `DCM2_correct_dimension_points` ([`point_ellipse_correct_dimension_points`]) gives m =
/// target. Else m comes from [`point_ellipse_measured_distance`]. The help points of the correction go to h1 and h2
/// only, and the callers of the port give null for h1 and h2.
///
/// # Panics
///
/// For the help points of the data (the flag 0x40 of +122, task G.7), and for the panics of
/// [`point_ellipse_correct_dimension_points`] and [`point_ellipse_measured_distance`].
#[must_use]
pub fn point_ellipse_dm_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    correct: bool,
    target: f64,
    globals: &BondGlobals,
) -> (bool, f64) {
    point_ellipse_dm_distance_at(g1, g2, data, correct, target, globals, None)
}

/// [`point_ellipse_dm_distance`] with `circle_help`, the circle root and the tolerances of the caller, which
/// `find_help_points` (0x38a0b0) reads for a circle with a help point at the other end of the ellipse. O(k) in the
/// iterations of the projection.
///
/// # Panics
///
/// As [`point_ellipse_dm_distance`].
#[must_use]
pub fn point_ellipse_dm_distance_at(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    correct: bool,
    target: f64,
    globals: &BondGlobals,
    circle_help: Option<(i32, PointTolerances)>,
) -> (bool, f64) {
    assert!(
        data.flags & DATA_HELP_POINTS == 0,
        "the help points of the data in DCM2_dm_distance (0x395570) of an ellipse come with task G.7"
    );
    if correct && point_ellipse_correct_dimension_points_at(g1, g2, data, target, globals, circle_help).0 != 0 {
        return (true, target);
    }
    measured_distance_at(g1, g2, data, &globals.view, Some(globals), circle_help)
}

/// `DCM2_ellipse_parameter(g, v)` (0x4402e0) of an ellipse with no extension: the parameter of the direction v from
/// the centre. 0.0 if L is more than |v| (`comisd` with `ja`, thus a NaN length continues). Else, with (A, B) of
/// [`BondGeometry::ellipse_vectors`], t = `atan2(A × v, (−B) × v)`, plus 2π if 0 is more than t. O(1).
#[must_use]
pub fn ellipse_parameter(g: &BondGeometry, v: Vec2, globals: &BondGlobals) -> f64 {
    if globals.linear > v.length() {
        return 0.0;
    }
    let (major, minor) = g.ellipse_vectors(&globals.view);
    let x = (-minor).cross(v);
    let y = major.cross(v);
    let t = d3u::maths::atan2(y, x);
    if 0.0 > t { t + core::f64::consts::TAU } else { t }
}

/// The base parameter (+120) that `DCM2_help_parameter::new_vector(q)` (slot 7, 0x61a140) writes for a help parameter
/// of the geometry `g`, or `None` for a type that the function does not change. There is no map into the period.
/// O(k) in the iterations of the projection of an offset ellipse.
///
/// - An ellipse (the type 3): [`ellipse_parameter`] of q − c, with c the centre (slot 55 with `true`).
/// - An offset ellipse (the type 19): with B the base ellipse (slot 114), p is `DCM2_ellipse_projected_point(q, B)`
///   ([`ellipse_projected_point_of`], the flag has no reader), and the result is [`ellipse_parameter`] of B and p − c,
///   with c the centre of B.
/// - Each other type: no change.
///
/// # Panics
///
/// For the panics of [`ellipse_projected_point_of`].
#[must_use]
pub fn help_parameter_of_vector(g: &BondGeometry, q: Vec2, globals: &BondGlobals) -> Option<f64> {
    let ctx = &globals.view;
    match g.kind {
        GeometryKind::ELLIPSE => Some(ellipse_parameter(g, q - g.ellipse_centre(ctx, true), globals)),
        GeometryKind::OFFSET_ELLIPSE => {
            let base = g.offset_base();
            let (p, _) = ellipse_projected_point_of(q, &base, globals);
            Some(ellipse_parameter(&base, p - base.ellipse_centre(ctx, true), globals))
        }
        _ => None,
    }
}

/// `DCM2_ellipse_point(g, t)` (0x43fde0) of an ellipse with no extension: (centre + A·c) + B·s, with (s, c) =
/// `sincos(t)` first, then (A, B) of [`BondGeometry::ellipse_vectors`] and the centre of slot 55 with `true`. O(1).
#[must_use]
pub fn ellipse_point(g: &BondGeometry, t: f64, ctx: &ViewContext) -> Vec2 {
    let (s, c) = d3u::maths::sincos(t);
    let (major, minor) = g.ellipse_vectors(ctx);
    (g.ellipse_centre(ctx, true) + major * c) + minor * s
}

/// `ellipse_parameter_line(base, d, g)` (0x4401b0): the parameter of the point of an ellipse with no extension where
/// the tangent is parallel to the line with the base point `base` and the direction `d`, on the side nearer to the
/// line. `DCM2_ellipse_estimate_line` (0x443560) calls it for an ellipse with no extension (slots 108 and 109). O(1).
///
/// With (A, B) of [`BondGeometry::ellipse_vectors`], t = `atan2(B × d, A × d)`. The two candidates are t and t + π,
/// with the distances `(P(t) − base) × d` and `(P(t + π) − base) × d` ([`ellipse_point`]). The result is t if the
/// first absolute value is less than the second (`cmpltsd` and `blendvpd`), else t + π. Thus a NaN gives t + π.
#[must_use]
pub fn ellipse_parameter_line(base: Vec2, d: Vec2, g: &BondGeometry, ctx: &ViewContext) -> f64 {
    let (major, minor) = g.ellipse_vectors(ctx);
    let t = d3u::maths::atan2(minor.cross(d), major.cross(d));
    let opposite = t + core::f64::consts::PI;
    let near = (ellipse_point(g, t, ctx) - base).cross(d);
    let far = (ellipse_point(g, opposite, ctx) - base).cross(d);
    if near.abs() < far.abs() { t } else { opposite }
}

/// `DCM2_ellipse_projected_point(p, g, &failed)` (0x445500): the point of the ellipse nearest to p, from the start
/// parameter [`ellipse_parameter`] of p − centre, with [`ellipse_projected_point`] (mapped) and [`ellipse_point`]. The
/// result is the point and the flag `failed`. `DCM2_gm_projected_point` (0x5c4bb0) calls it for the type 3. O(k) in
/// the iterations of the projection.
#[must_use]
pub fn ellipse_projected_point_of(p: Vec2, g: &BondGeometry, globals: &BondGlobals) -> (Vec2, bool) {
    let ctx = &globals.view;
    let t0 = ellipse_parameter(g, p - g.ellipse_centre(ctx, true), globals);
    let (t, failed) = ellipse_projected_point(p, t0, g, false, globals);
    (ellipse_point(g, t, ctx), failed)
}

/// `DCM2_offset_ellipse_projected_point(p, g, &failed)` (0x5da830) of an offset ellipse with no extension (slots 108
/// and 109 of the offset and of its base give null): the point of the offset ellipse nearest to p. The result is the
/// point and the flag `failed`. `DCM2_gm_projected_point` (0x5c4bb0) calls it for the type 19. O(k) in the
/// iterations of the projection.
///
/// With B the base ellipse (slot 114):
///
/// 1. q and the flag are [`ellipse_projected_point_of`] of p onto B.
/// 2. t is [`ellipse_parameter`] of q − c, with c the centre of B (slot 55 with `true`).
/// 3. The result is q + `offset_vector(t, true)` (slot 130, [`BondGeometry::offset_vector`]).
///
/// # Panics
///
/// If the base curve is not an ellipse, and for the panics of [`ellipse_projected_point`].
#[must_use]
pub fn offset_ellipse_projected_point(p: Vec2, g: &BondGeometry, globals: &BondGlobals) -> (Vec2, bool) {
    let ctx = &globals.view;
    let base = g.offset_base();
    let (q, failed) = ellipse_projected_point_of(p, &base, globals);
    let t = ellipse_parameter(&base, q - base.ellipse_centre(ctx, true), globals);
    (q + g.offset_vector(ctx, t, true), failed)
}

/// `DCM2_offset_ellipse_distance_to_point(p, g)` (0x5dab00): |p − q|, with q of [`offset_ellipse_projected_point`].
/// A failed projection gives 1.0. O(k) in the iterations of the projection.
///
/// # Panics
///
/// For the panics of [`offset_ellipse_projected_point`].
#[must_use]
pub fn offset_ellipse_distance_to_point(p: Vec2, g: &BondGeometry, globals: &BondGlobals) -> f64 {
    match offset_ellipse_projected_point(p, g, globals) {
        (_, true) => 1.0,
        (q, false) => (p - q).length(),
    }
}

/// `ellipse_projected_point(p, g, &status)` (0x446140) of an ellipse with no extension (slots 108 and 109 give null),
/// that is its part 0x445640: the parameter of the point of the ellipse nearest to p, and the status
/// (`DCM_near_point_return`): 0 for a failed solve, 1 for one solution, and 2 where more solutions can occur.
/// `DCM2_ellipse_near_point` (0x446980) calls it for a point. O(k) in the iterations of the projection.
///
/// With c the centre (slot 55), v = p − c, r = |v|, d the direction (slot 56), n = (d.y, −d.x), L, A, and E the
/// resolutions, a the major radius (slot 57), and b the minor radius (slot 58):
///
/// 1. t = [`ellipse_parameter`] of v, and P = [`ellipse_point`] at t.
/// 2. If `jbe(|P − c| − r, L)` or `jbe(|v · n|, L)`, and not `jb(((|c| + |p|)·0.5)·E, r)` (p is near the centre):
///    t = π/2 unless a < b (`cmpnltsd`), else 0. With Q = [`ellipse_point`] at t, t becomes t + π if not (Q.x − L >
///    c.x), and c.x > Q.x + L or (not (Q.y − L > c.y) and not `jbe(c.y, L + Q.y)`). Each "not (x > y)" is
///    `jbe(x, y)`.
/// 3. [`ellipse_projected_point`] from t. A failed solve gives the status 0.
/// 4. With (w, R) = (d, a) if `jbe(b, a)`, else (n, b), and u = v normalised: the status is 1 if `jbe(R − L, r)`.
///    Else 2 if `jbe(L, |b − a|)` and A > |u × w|. Else 1 if `jbe(L, r)`, else 2.
///
/// # Panics
///
/// As [`ellipse_projected_point`].
#[must_use]
pub fn ellipse_near_projected_point(p: Vec2, g: &BondGeometry, globals: &BondGlobals) -> (f64, i32) {
    use crate::branch::{jb, jbe};
    let ctx = &globals.view;
    let l = globals.linear;
    let c = g.ellipse_centre(ctx, true);
    let v = p - c;
    let mut t = ellipse_parameter(g, v, globals);
    let first = ellipse_point(g, t, ctx);
    let r = v.length();
    let d = g.ellipse_direction(ctx, true, true);
    let n = Vec2::new(d.y, -d.x);
    let near_axis = jbe((first - c).length() - r, l) || jbe(v.dot(n).abs(), l);
    if near_axis && !jb(((c.length() + p.length()) * 0.5) * globals.epsilon, r) {
        let b = g.ellipse_minor_radius(ctx, true);
        let a = g.ellipse_major_radius(ctx, true);
        t = if a < b { 0.0 } else { core::f64::consts::FRAC_PI_2 };
        let q = ellipse_point(g, t, ctx);
        // `comisd` with `ja`: the negation of `ja` is `jbe`.
        let flip = jbe(q.x - l, c.x) && (c.x > q.x + l || (jbe(q.y - l, c.y) && !jbe(c.y, l + q.y)));
        if flip {
            t += core::f64::consts::PI;
        }
    }
    let (t, failed) = ellipse_projected_point(p, t, g, false, globals);
    if failed {
        return (t, 0);
    }
    let b = g.ellipse_minor_radius(ctx, true);
    let a = g.ellipse_major_radius(ctx, true);
    let (w, radius) = if jbe(b, a) { (d, a) } else { (n, b) };
    let u = v.normalised();
    let status = if jbe(radius - l, r) {
        1
    } else if jbe(l, (b - a).abs()) && globals.angular > u.cross(w).abs() {
        2
    } else if jbe(l, r) {
        1
    } else {
        2
    };
    (t, status)
}

/// `DCM2_help_parameter::vector(transformed)` (slot 3, 0x61c2d0) of a help parameter of an ellipse or of an offset of
/// an ellipse: P at the parameter of `vector` ([`HelpParameter::vector_parameter`] with `true`: in the states 6 and 9
/// it does not subtract the parameter of slot 0, as `parameter` does), with slot 61 (`true` and the side 2), because
/// the two curves have no discontinuity. O(1).
///
/// # Panics
///
/// For the panics of the evaluator.
#[must_use]
pub fn help_parameter_point(g: &BondGeometry, help: &HelpParameter, ctx: &ViewContext) -> Vec2 {
    let t = help.vector_parameter(ctx.state, true);
    if g.kind == GeometryKind::OFFSET_ELLIPSE {
        return g.offset_evaluator(ctx, t, true, false).point;
    }
    g.ellipse_evaluator(ctx, t, true).point
}

/// `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) for a point g1 (end 0) and an ellipse g2 (end 1)
/// with no extension. The result is `true` if the help parameter of the ellipse gives the near point of the point.
/// O(k) in the iterations of the two projections.
///
/// The path of the decompiled label 27 (the root has no effect with no circle):
///
/// 1. The help points of the two ends (`dm_help_point`): the point, and the parameter of the end of the ellipse.
/// 2. `DCM2_gm_near_point(ellipse, point)`: the point p, and q on the ellipse ([`ellipse_projected_point_of`]).
/// 3. `DCM2_gm_turning_point(point, …)`: `point_turning_point` calls it again with the ellipse first, thus the case of
///    a point of `DCM2_ellipse_turning_point` writes the help parameter.
/// 4. If |p − centre| is not less than L: `true` only if |p − point of the help point| < L and |q − P(t)| < L. Else
///    L > |(|p − q|) − |point of the help point − P(t)||.
///
/// A line g1 takes the same path: step 2 is `DCM2_gm_near_point` of the ellipse and the line (a failed near point
/// gives `false`), and step 3 is the case of a line of `DCM2_ellipse_turning_point` with [`ellipse_projected_line`]. Two
/// types that are not a point or a line, with one
/// type of 4 or more (a spline, or a spline and an ellipse), give `false` with no read.
///
/// # Panics
///
/// For a circle (`DCM2_dm_is_min_dist_root` and `DCM2_dm_circle_signs`, task G.7) and for other pairs of types (task
/// B.3). Also for the panics of [`ellipse_projected_point`].
#[must_use]
pub fn dm_like_minimum_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> bool {
    let circle = |k: GeometryKind| k == GeometryKind::CIRCLE || k == GeometryKind::FIXED_RADIUS_CIRCLE;
    if circle(g1.kind) || circle(g2.kind) {
        not_ported("DCM2_dm_like_minimum_distance of a circle", 0x39_1440, "G.7");
    }
    let (t1, t2) = (g1.kind.0, g2.kind.0);
    if t1 > 1 && t2 > 1 && t1.max(t2) >= 4 {
        // No point or line, and a type of 4 or more (a spline, or a curve with an ellipse or a spline): the case value
        // is the larger type minus 2, thus more than 1, with no end of the type 0 or 1. The result is 0 with no help
        // point (the decompiled label 10).
        return false;
    }
    let parametric = super::spline_root::in_relax_mask;
    if parametric(g1.kind) || parametric(g2.kind) {
        return super::spline_root::dm_like_minimum_distance(g1, g2, data, globals);
    }
    if g1.kind == GeometryKind::ELLIPSE && g2.kind == GeometryKind::ELLIPSE {
        return ellipses_like_minimum_distance(g1, g2, data, globals);
    }
    let offset = |k: GeometryKind| k == GeometryKind::OFFSET_ELLIPSE;
    if (offset(g1.kind) || offset(g2.kind)) && g1.kind != GeometryKind::ELLIPSE && g2.kind != GeometryKind::ELLIPSE {
        // The type 19 is the larger type of the pair (the branch `v7 > v8` or its mirror), and its type bit 0x20000 has
        // no bit of 0xD0070, thus the label 10 gives 0.
        return false;
    }
    let plain = |k: GeometryKind| matches!(k, GeometryKind::POINT | GeometryKind::LINE);
    if g1.kind == GeometryKind::ELLIPSE && plain(g2.kind) {
        return ellipse_first_like_minimum_distance(g1, g2, data, globals);
    }
    if !plain(g1.kind) || g2.kind != GeometryKind::ELLIPSE {
        panic!(
            "DCM2_dm_like_minimum_distance (0x391440) of the types {} and {} comes with task B.3",
            g1.kind.0, g2.kind.0
        );
    }
    let ctx = &globals.view;
    let (l, state) = (globals.linear, ctx.state);
    let mut hp_point = plain_end_help_point(data, true, g1, ctx);
    let mut hp_ellipse = HelpParameter::new(false);
    parameter_end_help_point(data, false, &mut hp_ellipse, globals);
    // `DCM2_gm_near_point(&q, ellipse, g1, &failed)`: p on g1 and q on the ellipse. A failed near point gives 0. A
    // point g1 is p, and q is its projection onto the ellipse, with no flag.
    let (p, q) = if g1.kind == GeometryKind::LINE {
        let (p, q, failed) = crate::measure::dimension_points::gm_near_point_with_globals(g2, g1, l, globals);
        if failed {
            return false;
        }
        (p, q)
    } else {
        let p = g1.value(ctx);
        (p, ellipse_projected_point_of(p, g2, globals).0)
    };
    let start = hp_ellipse;
    let turned = if g1.kind == GeometryKind::LINE {
        ellipse_line_turning_point(g2, &start, g1, &mut hp_ellipse, &mut hp_point, globals)
    } else {
        ellipse_point_turning_point(g2, &start, g1, &mut hp_ellipse, &mut hp_point, globals)
    };
    if !turned {
        return false;
    }
    let centre = g2.ellipse_centre(ctx, true);
    if crate::branch::jbe(l, (g1.value(ctx) - centre).length()) {
        if l > (p - hp_point.vector(state, true)).length() {
            let on_curve = help_parameter_point(g2, &hp_ellipse, ctx);
            return !crate::branch::jbe(l, (q - on_curve).length());
        }
        false
    } else {
        let near = (p - q).length();
        let on_curve = help_parameter_point(g2, &hp_ellipse, ctx);
        let helped = hp_point.vector(state, true) - on_curve;
        l > (near - helped.length()).abs()
    }
}

/// The label 27 of `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) for an ellipse g1 (end 0) with no
/// extension and a point or a line g2 (end 1). O(k) in the iterations of the projections.
///
/// The steps of [`dm_like_minimum_distance`] with the geometries in the opposite sequence: the help parameter of the
/// end 0 and the help vector of the end 1 (`dm_help_point`), then `DCM2_gm_near_point(&p, &q, g2, g1, &failed)`
/// (p on the ellipse, q on g2, and a failure gives `false`), then `DCM2_gm_turning_point(g1, …)`, whose case of the
/// ellipse is `DCM2_ellipse_turning_point` of the ellipse and g2. Then the tests compare p with the help point of the
/// ellipse and q with the help point of g2, and |centre − value of g2| (slot 169) selects the test.
fn ellipse_first_like_minimum_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> bool {
    let ctx = &globals.view;
    let (l, state) = (globals.linear, ctx.state);
    let mut hp_ellipse = HelpParameter::new(false);
    parameter_end_help_point(data, true, &mut hp_ellipse, globals);
    let mut hp_other = plain_end_help_point(data, false, g2, ctx);
    let (p, q, failed) = crate::measure::dimension_points::gm_near_point_with_globals(g2, g1, l, globals);
    if failed {
        return false;
    }
    let start = hp_ellipse;
    let turned = if g2.kind == GeometryKind::LINE {
        ellipse_line_turning_point(g1, &start, g2, &mut hp_ellipse, &mut hp_other, globals)
    } else {
        ellipse_point_turning_point(g1, &start, g2, &mut hp_ellipse, &mut hp_other, globals)
    };
    if !turned {
        return false;
    }
    let centre = g1.ellipse_centre(ctx, true);
    let on_curve = help_parameter_point(g1, &hp_ellipse, ctx);
    if crate::branch::jbe(l, (centre - g2.value(ctx)).length()) {
        if l > (p - on_curve).length() {
            return !crate::branch::jbe(l, (q - hp_other.vector(state, true)).length());
        }
        false
    } else {
        let near = (p - q).length();
        let helped = on_curve - hp_other.vector(state, true);
        l > (near - helped.length()).abs()
    }
}

/// The label 27 of `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) for two ellipses with no extension
/// (g1 at end 0, g2 at end 1). The case value is 3 − 2 = 1, thus the label 10 goes to the label 27. O(k) in the
/// iterations of the two 2-D solves.
///
/// 1. The help parameters h1 and h2 of the two ends (`dm_help_point`, with the byte "unmapped" clear).
/// 2. `DCM2_gm_near_point(&q, g2, g1, &failed)` (0x5ccef0): p on g1 and q on g2 ([`super::ellipse_near::ellipses_near_point`]).
///    A failure gives `false`.
/// 3. `DCM2_gm_turning_point(g1, h1, g2, h2, h1, h2, null)`: `DCM2_ellipse_turning_point` (0x446fb0) of two ellipses,
///    `ellipse_ellipse_tp(g1, g2, t1, t2, null)` (0x446720), writes h1 and h2 with `new_parameter`. A failed solve
///    gives `false`.
/// 4. With c1 and c2 the values (slot 169, the centres) of g1 and g2: if L ≤ |c1 − c2| (`comisd` with `jbe` at
///    0x391840, thus a NaN takes this branch), the result is `true` only if L > |p − H1| and not L ≤ |q − H2|
///    (`ucomisd` with `cmovbe`), with H1 and H2 the points of the help parameters (`vector(true)`). Else the result is
///    L > ||p − q| − |H1 − H2|| (`setnbe`).
fn ellipses_like_minimum_distance(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    globals: &BondGlobals,
) -> bool {
    let ctx = &globals.view;
    let (l, state) = (globals.linear, ctx.state);
    let mut h1 = HelpParameter::new(false);
    parameter_end_help_point(data, true, &mut h1, globals);
    let mut h2 = HelpParameter::new(false);
    parameter_end_help_point(data, false, &mut h2, globals);
    let (p, q, failed) = crate::measure::dimension_points::gm_near_point_with_globals(g2, g1, l, globals);
    if failed {
        return false;
    }
    let (ok, o1, o2) =
        super::ellipse_near::ellipse_ellipse_tp(g1, g2, h1.parameter(state, true), h2.parameter(state, true), globals);
    new_parameter(&mut h1, o1, globals);
    new_parameter(&mut h2, o2, globals);
    if !ok {
        return false;
    }
    let (c1, c2) = (g1.ellipse_centre(ctx, true), g2.ellipse_centre(ctx, true));
    let on1 = help_parameter_point(g1, &h1, ctx);
    let on2 = help_parameter_point(g2, &h2, ctx);
    if crate::branch::jbe(l, (c1 - c2).length()) {
        if l > (p - on1).length() {
            return !crate::branch::jbe(l, (q - on2).length());
        }
        false
    } else {
        let near = (p - q).length();
        l > (near - (on1 - on2).length()).abs()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{data, globals, point};
    use crate::model::help_parameter::ParameterEnd;
    use crate::model::kinds::ConstraintKind;

    /// The fixed ellipse of `b3_point_ellipse_distance`: the centre (1, 0.5), the direction (0.6, 0.8), and the radii 3
    /// and 1.5.
    fn ellipse() -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 0.5),
                direction: Vec2::new(0.6, 0.8),
                major_radius: 3.0,
                minor_radius: 1.5,
            },
        )
    }

    /// `DCM2_offset_ellipse_distance_to_point` (0x5dab00) and its projection (0x5da830), measured with `gdb` in the
    /// API seed 21 (the first three calls, from `DCM2_geometries_coincident`): the offset of the ellipse with the
    /// centre (188, −1), the direction (1, 0), and the radii 3 and 2, at the distance 0x3fd055e6feacae42 (slot 129).
    #[test]
    fn the_offset_ellipse_projection_agrees_with_the_original() {
        let g = globals();
        let offset = BondGeometry {
            offset: Some(crate::construct::offset::OffsetCurve {
                base_kind: GeometryKind::ELLIPSE,
                base_slots: crate::model::view::TransformSlots::default(),
                distance: f64::from_bits(0x3fd0_55e6_feac_ae42),
                parent_is_base: true,
                best_code: false,
                base_curve: crate::construct::offset::BaseCurve::default(),
            }),
            ..BondGeometry::new(
                GeometryKind::OFFSET_ELLIPSE,
                GeometryValue::Ellipse {
                    centre: Vec2::new(188.0, -1.0),
                    direction: Vec2::new(1.0, 0.0),
                    major_radius: 3.0,
                    minor_radius: 2.0,
                },
            )
        };
        let v = |x: u64, y: u64| Vec2::new(f64::from_bits(x), f64::from_bits(y));
        let bits = |q: Vec2| (q.x.to_bits(), q.y.to_bits());
        let cases = [
            (
                v(0x405e_6000_0000_0000, 0x4025_0000_0000_0000),
                (0x4067_189f_29cd_dbf6, 0xbfe7_0f2d_a5da_6598),
                0x4050_106d_a83d_3211,
            ),
            (
                v(0x4067_8000_0000_0000, 0xbff0_0000_0000_0000),
                (0x4067_e82a_f37f_5657, 0xbff0_0000_0000_0000),
                0x400a_0abc_dfd5_95c0,
            ),
            (
                v(0x4067_e7d7_0229_5e77, 0xbfea_3b2a_8bec_879a),
                (0x4067_e7d7_0229_5e77, 0xbfea_3b2a_8bec_84ff),
                0x3d34_d800_0000_0000,
            ),
        ];
        for (p, q, d) in cases {
            let (projected, failed) = offset_ellipse_projected_point(p, &offset, &g);
            assert_eq!((bits(projected), failed), (q, false));
            assert_eq!(offset_ellipse_distance_to_point(p, &offset, &g).to_bits(), d);
        }
    }

    /// `DCM2_help_parameter::new_vector` (0x61a140) of the help point of `deduce_constraint` in the API seed 1699,
    /// measured with `gdb`: the ellipse with the cached centre, direction, and radii (+536 thru +576), the vector q,
    /// and the base parameter (+120) after the call.
    #[test]
    fn the_help_parameter_of_a_vector_agrees_with_the_original() {
        let f = f64::from_bits;
        let e = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(f(0xbfe0_cc3a_d913_9b14), f(0x3fd9_c26c_259f_05fd)),
                direction: Vec2::new(f(0xbfef_b608_68dc_bde3), f(0xbfc1_2976_368b_85be)),
                major_radius: f(0x3fe6_147a_e147_ae15),
                minor_radius: f(0x3fd0_0000_0000_0000),
            },
        );
        let q = Vec2::new(f(0xbf9c_c28f_5dcd_910f), f(0x3fd2_64cc_1d58_12a8));
        let t = help_parameter_of_vector(&e, q, &globals()).map(f64::to_bits);
        assert_eq!(t, Some(0x4002_abea_88d1_b51a));
        assert_eq!(help_parameter_of_vector(&point(1.0, 2.0), q, &globals()), None);
    }

    /// The bisection brackets a sign change of the residual and halves the bracket until Lg > |r|. The Newton solve
    /// gives the same root.
    #[test]
    fn the_bisection_of_the_projection_finds_the_root_of_the_residual() {
        let g = globals();
        let e = ellipse();
        let p = Vec2::new(5.0, 4.0);
        let mut data = EllProjPointData::new(p, &e, false, &g);
        let (t, solved) = bisect_projection(&mut data, 0.3);
        let (mut r, mut d) = (0.0, 0.0);
        assert!(solved && data.data(&mut r, &mut d, t) && g.accuracy > r.abs());
        let (newton, failed) = ellipse_projected_point(p, 0.3, &e, false, &g);
        assert!(!failed && (newton - t).abs() < 1.0e-6, "{newton} {t}");
    }

    #[test]
    fn the_evaluator_gives_the_point_and_the_derivatives() {
        let g = ellipse();
        let ctx = globals().view;
        let e = g.ellipse_evaluator(&ctx, 0.0, true);
        // At t = 0: P = c + A, P′ = B, P″ = −A, and P‴ = −B, with B = 1.5·(−0.8, 0.6).
        let (major, minor) = g.ellipse_vectors(&ctx);
        assert_eq!(major, Vec2::new(0.6, 0.8) * 3.0);
        assert_eq!(minor, Vec2::new(0.8, -0.6) * -1.5);
        assert_eq!(e.point, (Vec2::new(1.0, 0.5) + major * 1.0) + minor * 0.0);
        assert_eq!(e.first, (-major) * 0.0 + minor * 1.0);
        assert_eq!(e.second, (-major) * 1.0 - minor * 0.0);
        assert_eq!(e.third, major * 0.0 - minor * 1.0);
        // A radius less than ε₁₀ gives a zero vector.
        let mut flat = ellipse();
        flat.value = GeometryValue::Ellipse {
            centre: Vec2::ZERO,
            direction: Vec2::new(1.0, 0.0),
            major_radius: 2.0,
            minor_radius: 0.0,
        };
        assert_eq!(flat.ellipse_evaluator(&ctx, 0.5, true).first.y, 0.0);
    }

    /// A point far from the centre gives one solution. The centre gives the start π/2 (a ≥ b), and more solutions
    /// can occur.
    #[test]
    fn the_near_projection_gives_the_status_of_the_solutions() {
        let g = ellipse();
        let p = Vec2::new(0.0, 3.0);
        let (t, status) = ellipse_near_projected_point(p, &g, &globals());
        let start = ellipse_parameter(&g, p - Vec2::new(1.0, 0.5), &globals());
        assert_eq!(t, ellipse_projected_point(p, start, &g, false, &globals()).0);
        assert_eq!(status, 1);
        let (_, status) = ellipse_near_projected_point(Vec2::new(1.0, 0.5), &g, &globals());
        assert_eq!(status, 2);
    }

    #[test]
    fn the_projection_of_the_point_of_b3_point_ellipse_distance_gives_the_bits_of_the_original() {
        // Measured with gdb: the start 1.2 and the point (0, 3) give 0x3FF28EADA516302B.
        let (t, failed) = ellipse_projected_point(Vec2::new(0.0, 3.0), 1.2, &ellipse(), false, &globals());
        assert_eq!((t.to_bits(), failed), (0x3FF2_8EAD_A516_302B, false));
        // The residual at the result is the tangent component of Q, which is near 0.
        let mut data = EllProjPointData::new(Vec2::new(0.0, 3.0), &ellipse(), false, &globals());
        let (mut r, mut d) = (1.0, 0.0);
        assert!(data.data(&mut r, &mut d, t));
        assert!(data.solved(r) && d > 0.0);
        // A zero tangent fails.
        data.major = Vec2::ZERO;
        data.minor = Vec2::ZERO;
        assert!(!data.data(&mut r, &mut d, t));
    }

    /// A bond of the point (0, 3) and the ellipse with the help parameter 1.2 at the end of the ellipse (end 1).
    fn bond(kind: ConstraintKind) -> BondData<'static> {
        let mut d = data(kind, 1.0);
        let mut end = ParameterEnd::new(false);
        end.help.base = 1.2;
        d.parameters[1] = Some(end);
        d.help_points = [false, true];
        d.flags |= crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
        BondData::new(
            Some(point(0.0, 3.0)),
            Some(ellipse()),
            Some(d),
            true,
            1.0,
            None,
            globals(),
        )
    }

    #[test]
    fn r_p_pa_writes_the_root_and_the_side_of_the_projection() {
        let mut b = bond(ConstraintKind::DISTANCE);
        assert_eq!(r_p_pa(&mut b), 0);
        // The point is on the outer side of the ellipse: (p − P) × P′ is positive, thus the root 1.
        let t = f64::from_bits(0x3FF2_8EAD_A516_302B);
        let e = ellipse().ellipse_evaluator(&globals().view, t, true);
        assert!((Vec2::new(0.0, 3.0) - e.point).cross(e.first) > 0.0);
        assert_eq!(b.kept_root(), 1);
        // The dimension point is the point, thus |w| = 0 and the side is (−L)·L > c, that is false.
        assert!(!b.alignment);
        assert_eq!(b.dimension_point(), Vec2::new(0.0, 3.0));
    }

    #[test]
    fn a_distance_with_no_help_object_measures_the_near_points_of_the_original() {
        // Measured with gdb in the feat session of the seed 337 (the first `re_evaluate`): `DCM2_dm_distance` of the
        // DISTANCE 3.16 between the circle 2 and the ellipse 3, with no help object, the root 1, and the correction.
        // The correction fails, and m comes from the near points of `DCM2_gm_near_point`.
        let c = crate::construct::bond::tests::circle(100.0, -24.8, 1.150_000_000_000_000_1);
        let e = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(103.0, -25.150_000_000_000_002),
                direction: Vec2::new(1.0, 0.0),
                major_radius: 1.5,
                minor_radius: 0.8,
            },
        );
        let data = data(ConstraintKind::DISTANCE, 3.16);
        let g = globals();
        let tol = PointTolerances {
            linear: g.linear,
            accuracy: g.accuracy,
            prepare_undone: false,
            circle_help_points: true,
        };
        let (ok, m) = point_ellipse_dm_distance_at(&c, &e, &data, true, 3.16, &g, Some((1, tol)));
        assert!(ok);
        assert_eq!(m.to_bits(), 0.381_492_778_257_051_63_f64.to_bits());
    }

    #[test]
    fn t_p_pa_gives_the_translation_and_the_help_parameter_of_the_original() {
        // Measured with gdb in `b3_point_ellipse_distance` (the second call of the first `re_evaluate`): t, then the
        // translation (P − p) + (s·v)·(u.y, −u.x).
        let mut b = bond(ConstraintKind::DISTANCE);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_pa(&mut b, &mut t), TStatus::Exact);
        assert_eq!(
            (t.tx.to_bits(), t.ty.to_bits()),
            (0xBFA1_E161_93BE_4FF0, 0x3FA4_AFD0_7EE0_17F0)
        );
        let end = b.dimension.expect("dimension data").parameters[1].expect("an end");
        let state = globals().view.state;
        assert_eq!(end.help.parameter(state, true).to_bits(), 0x3FF2_8EAD_A516_302B);
        assert_eq!((end.mask & 1, end.status), (1, 2));
        // The value 0.0 gives the translation P − p with no normal.
        let mut b = bond(ConstraintKind::DISTANCE);
        b.value = 0.0;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_pa(&mut b, &mut t), TStatus::Exact);
        let e = ellipse().ellipse_evaluator(&globals().view, f64::from_bits(0x3FF2_8EAD_A516_302B), true);
        assert_eq!(Vec2::new(t.tx, t.ty), e.point - Vec2::new(0.0, 3.0));
    }

    #[test]
    fn r_pa_p_of_b3_ellipse_point_radii_gives_the_root_of_the_original() {
        // Measured with gdb at 0x789d00 and at set_root (0x2bea40): order 0 and the root 1.
        let mut d = data(ConstraintKind::COINCIDENT, 0.0);
        let mut end = ParameterEnd::new(false);
        end.help.base = 0.5;
        d.parameters[1] = Some(end);
        d.help_points = [false, true];
        let free = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::ZERO,
                direction: Vec2::new(1.0, 0.0),
                major_radius: 3.0,
                minor_radius: 2.0,
            },
        );
        let mut b = BondData::new(Some(free), Some(point(3.5, 1.0)), Some(d), false, 0.0, None, globals());
        assert_eq!(pn_discon_side(&b), 2);
        assert_eq!(r_pa_p(&mut b), 0);
        assert_eq!(b.kept_root(), 1);
        // A point on the other side of the tangent gives the root 2.
        let mut b = BondData::new(Some(free), Some(point(0.5, 0.2)), Some(d), false, 0.0, None, globals());
        assert_eq!(r_pa_p(&mut b), 0);
        assert_eq!(b.kept_root(), 2);
    }

    #[test]
    fn t_pa_p_moves_the_ellipse_to_the_point_and_writes_the_help_parameter() {
        let mut d = data(ConstraintKind::COINCIDENT, 0.0);
        let mut end = ParameterEnd::new(false);
        end.help.base = 0.5;
        d.parameters[1] = Some(end);
        d.help_points = [false, true];
        let free = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::ZERO,
                direction: Vec2::new(1.0, 0.0),
                major_radius: 3.0,
                minor_radius: 2.0,
            },
        );
        let ctx = globals().view;
        let q = Vec2::new(3.5, 1.0);
        let mut b = BondData::new(Some(free), Some(point(q.x, q.y)), Some(d), false, 0.0, None, globals());
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pa_p(&mut b, &mut t), TStatus::Exact);
        // The parameter of the relax goes into the help parameter of the ellipse, and the translation is q − P.
        let end = b.dimension.expect("dimension data").parameters[1].expect("an end");
        assert_eq!((end.mask & 1, end.status), (1, 2));
        let parameter = end.help.parameter(ctx.state, true);
        let e = free.ellipse_evaluator(&ctx, parameter, true);
        assert_eq!(Vec2::new(t.tx, t.ty), q - e.point);
        // The value 1 with the root 2 gives the sign −1: q − (P − (u.y, −u.x)).
        let mut b = BondData::new(Some(free), Some(point(q.x, q.y)), Some(d), false, 1.0, None, globals());
        b.value = 1.0;
        b.set_root(2);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_pa_p(&mut b, &mut t), TStatus::Exact);
        let w = d3u::maths::sqrt(e.first.dot(e.first));
        let u = div(e.first, w);
        assert_eq!(Vec2::new(t.tx, t.ty), q - (e.point + Vec2::new(u.y, -u.x) * -1.0));
    }

    #[test]
    fn the_help_point_of_a_geometry_is_the_help_object_of_its_end() {
        // The help parameter is at end 1 only. A circle at end 0 has no help point, but a circle at end 1 has one.
        let d = bond(ConstraintKind::DISTANCE).dimension.expect("dimension data");
        assert!(crate::measure::dimension_points::help_point_available(
            &d,
            GeometryKind::CIRCLE
        ));
        assert!(!help_point_available_at(&d, true, GeometryKind::CIRCLE));
        assert!(help_point_available_at(&d, false, GeometryKind::CIRCLE));
        assert!(help_point_available_at(&d, false, GeometryKind::ELLIPSE));
        // A point is not in the mask 0x3C107C.
        assert!(!help_point_available_at(&d, false, GeometryKind::POINT));
        // Thus the help parameter of end 0 does not change, and the help parameter of end 1 gets t.
        let mut data = d;
        let state = globals().view.state;
        dm_set_help_parameter(&mut data, true, GeometryKind::CIRCLE, 0.25, state);
        assert_eq!(data, d);
        dm_set_help_parameter(&mut data, false, GeometryKind::ELLIPSE, 0.25, state);
        let end = data.parameters[1].expect("an end");
        assert_eq!(
            (end.help.parameter(state, true), end.mask & 1, end.status),
            (0.25, 1, 2)
        );
    }

    #[test]
    #[should_panic(expected = "DCM2_t_pa_p (0x789930) of the geometry type 0 comes with task G.7")]
    fn t_pa_p_of_a_point_that_moves_stops() {
        let mut b = bond(ConstraintKind::DISTANCE);
        let mut t = Transform2d::IDENTITY;
        let _ = t_pa_p(&mut b, &mut t);
    }

    /// The bond of a call of `DCM2_t_p_pa` in the second `re_evaluate` of `b3_point_ellipse_distance` (the value 0.5):
    /// the state, the point p in bits, the slots 0 to 2 of the help parameter in bits, and +72.
    fn bond_of_the_second_solve(state: i32, p: [u64; 2], slots: [u64; 3], reset_state: i32) -> BondData<'static> {
        let mut d = data(ConstraintKind::DISTANCE, 0.5);
        let mut end = ParameterEnd::new(false);
        end.help.base = f64::from_bits(0x3FF2_8EAD_A516_302B);
        for (k, bits) in slots.into_iter().enumerate() {
            end.help.slots[k] = f64::from_bits(bits);
        }
        (end.help.reset_state, end.status) = (reset_state, 2);
        d.parameters[1] = Some(end);
        d.help_points = [false, true];
        // `DCM2_r_p_pa` of the activate wrote the root 1 (the point is on the outer side).
        d.set_root(1, true, 1);
        let mut g = globals();
        g.view.state = crate::model::view::ApplyState(state);
        let [x, y] = p.map(f64::from_bits);
        BondData::new(Some(point(x, y)), Some(ellipse()), Some(d), true, 0.5, None, g)
    }

    #[test]
    fn t_p_pa_of_the_second_solve_gives_the_bits_of_the_original() {
        // Measured with gdb in `b3_point_ellipse_distance` (the calls 3 and 4 of DCM2_t_p_pa, in the states 5 and 4).
        // The inputs are the inputs of the port in the same calls, which give the measured results.
        let cases = [
            (
                5,
                [0xBFA1_6813_23A7_7274, 0x4008_56C0_36C8_1BAB],
                [0xBFA4_90B1_C3A0_6100, 0x3FA4_90B1_C3A0_6100, 0xBFA4_5422_7A51_2220],
                2,
                0x3FF2_8C48_62FC_67EC,
                (0x3FD4_F440_7FA8_1830, 0xBFD8_425B_39B3_6455),
            ),
            (
                4,
                [0xBFA1_E161_93BE_4FF0, 0x4008_52BF_41FB_8060],
                [0xBFA4_90B1_C3A0_6100, 0x3FA4_90B1_C3A0_6100, 0xBFA4_DD5A_06D9_68E0],
                0,
                0x3FF2_8EAD_A516_302B,
                (0x3FD4_ECF3_084A_1A6F, 0xBFD8_35BC_F4F2_C6E9),
            ),
        ];
        for (state, p, slots, reset_state, parameter, translation) in cases {
            let mut b = bond_of_the_second_solve(state, p, slots, reset_state);
            assert_eq!(b.kept_root(), 1);
            let mut t = Transform2d::IDENTITY;
            assert_eq!(t_p_pa(&mut b, &mut t), TStatus::Exact);
            assert_eq!((t.tx.to_bits(), t.ty.to_bits()), translation, "the state {state}");
            let end = b.dimension.expect("dimension data").parameters[1].expect("an end");
            let state = crate::model::view::ApplyState(state);
            assert_eq!(end.help.parameter(state, true).to_bits(), parameter);
        }
    }

    #[test]
    fn t_p_pa_without_alignment_uses_the_sign_of_the_root_and_a_locked_end_keeps_its_parameter() {
        let mut b = bond(ConstraintKind::DISTANCE);
        let data = b.dimension.as_mut().expect("dimension data");
        data.flags &= !crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
        data.set_root(2, true, 0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_pa(&mut b, &mut t), TStatus::Exact);
        // The root 2 gives the sign −1: the point goes to the inner side of the ellipse.
        let parameter = f64::from_bits(0x3FF2_8EAD_A516_302B);
        let e = ellipse().ellipse_evaluator(&globals().view, parameter, true);
        let u = div(e.first, e.first.length());
        let expected = (e.point - Vec2::new(0.0, 3.0)) + Vec2::new(u.y, -u.x) * -1.0;
        assert_eq!(Vec2::new(t.tx, t.ty), expected);
        // A locked end does not change in dm_set_help_parameter.
        let mut data = b.dimension.expect("dimension data");
        let end = data.parameters[1].as_mut().expect("an end");
        end.help.dword_28 = 1;
        let before = *end;
        dm_set_help_parameter(&mut data, false, GeometryKind::ELLIPSE, 3.0, globals().view.state);
        assert_eq!(data.parameters[1], Some(before));
        // A point has no help point: no change.
        dm_set_help_parameter(&mut data, false, GeometryKind::POINT, 3.0, globals().view.state);
        assert_eq!(data.parameters[1], Some(before));
    }

    #[test]
    fn the_distance_of_a_point_and_an_ellipse_uses_the_help_parameter() {
        let mut data = bond(ConstraintKind::DISTANCE).dimension.expect("dimension data");
        // Bit 0 of the flag word +36: a solve wrote the parameter of the end.
        data.parameters[1].as_mut().expect("an end").mask |= 1;
        let ctx = globals().view;
        let (points, w1, w2, _) = point_ellipse_dimension_points(&point(0.0, 3.0), &ellipse(), &data, &ctx, None);
        assert_eq!((points, w1), (3, Vec2::new(0.0, 3.0)));
        assert_eq!(w2, ellipse().ellipse_evaluator(&ctx, 1.2, true).point);
        let e = (w2 - w1).length();
        let g = globals();
        let linear = g.linear;
        // A target far from e gives m = |w2 − w1|, also with `correct`.
        assert_eq!(
            point_ellipse_dm_distance(&point(0.0, 3.0), &ellipse(), &data, true, 5.0, &g),
            (true, e)
        );
        // A target near e, or near −e, gives the target.
        let near = e + 0.25 * linear;
        assert_eq!(
            point_ellipse_dm_distance(&point(0.0, 3.0), &ellipse(), &data, true, near, &g),
            (true, near)
        );
        assert_eq!(
            point_ellipse_dm_distance(&point(0.0, 3.0), &ellipse(), &data, true, -near, &g),
            (true, -near)
        );
        assert_eq!(
            point_ellipse_dm_distance(&point(0.0, 3.0), &ellipse(), &data, false, near, &g),
            (true, e)
        );
    }

    /// A TANGENT of the ellipse (end 0, with the help parameter 1.2) and a line (end 1). With bit 0 of the flag word +36,
    /// the help parameter of the end gives P, and the line gets the projection of P. With bit 0 clear, the turning
    /// point of the line gives the point where the tangent is parallel to the line (the label 42).
    #[test]
    fn the_dimension_points_of_an_ellipse_and_a_line_follow_bit_0_of_the_end() {
        let g = globals();
        let ctx = g.view;
        let mut data = data(ConstraintKind::TANGENT, 0.0);
        let mut end = ParameterEnd::new(false);
        end.help.base = 1.2;
        end.mask = 1;
        data.parameters[0] = Some(end);
        data.help_points = [true, false];
        let l = crate::construct::bond::tests::line((0.0, 5.0), (1.0, 0.0));
        let (points, w1, w2, help) = point_ellipse_dimension_points(&ellipse(), &l, &data, &ctx, Some(&g));
        assert_eq!(points, 3);
        assert_eq!(help.base, 1.2);
        assert_eq!(w1, ellipse().ellipse_evaluator(&ctx, 1.2, true).point);
        assert_eq!(w2, crate::system::compute::ln_projected_point(w1, &l, &ctx));
        // The byte "use best code" takes the path of slot 232 of the help point of the line.
        let best = BondGlobals { best_code: true, ..g };
        let stop =
            std::panic::catch_unwind(|| point_ellipse_dimension_points(&ellipse(), &l, &data, &ctx, Some(&best)));
        assert!(stop.is_err());
        // Bit 0 clear: the tangent of the ellipse at the turning point is parallel to the line.
        data.parameters[0].as_mut().expect("an end").mask = 0;
        let (points, w1, w2, help) = point_ellipse_dimension_points(&ellipse(), &l, &data, &ctx, Some(&g));
        assert_eq!(points, 3);
        let tangent = ellipse().ellipse_evaluator(&ctx, help.base, true).first;
        assert!(tangent.cross(Vec2::new(1.0, 0.0)).abs() < 1.0e-12, "{tangent:?}");
        assert_eq!(w2, crate::system::compute::ln_projected_point(w1, &l, &ctx));
        // The correction with the target |w1 − w2| agrees with the points of the turning point.
        let target = (w1 - w2).length();
        let (result, corrected) = point_ellipse_correct_dimension_points(&ellipse(), &l, &data, target, &g);
        assert_eq!((result, corrected), (1, help));
    }

    /// `DCM2_get_dimension_points` (0x38dea0) with the help points of each type
    /// ([`crate::measure::help_point::get_dimension_points`]) gives the bits of [`point_ellipse_dimension_points`]
    /// for a point and the ellipse and for the ellipse and a line, with bit 0 of the end set and clear.
    #[test]
    fn the_general_dimension_points_agree_with_the_paths_of_a_point_or_a_line_and_the_ellipse() {
        use crate::measure::correct_points::PointTolerances;
        use crate::measure::help_point::{HelpPoint, get_dimension_points};
        let g = globals();
        let ctx = g.view;
        let tol = PointTolerances {
            linear: g.linear,
            accuracy: g.accuracy,
            prepare_undone: false,
            circle_help_points: true,
        };
        let l = crate::construct::bond::tests::line((0.0, 5.0), (1.0, 0.0));
        let p = point(0.0, 3.0);
        for mask in [0, 1] {
            for (g1, g2, end) in [(&p, &ellipse(), 1), (&ellipse(), &l, 0)] {
                let mut data = data(ConstraintKind::TANGENT, 0.0);
                let mut e = ParameterEnd::new(false);
                e.help.base = 1.2;
                e.mask = mask;
                data.parameters[end] = Some(e);
                data.help_points[end] = true;
                let (points, w1, w2, _) = point_ellipse_dimension_points(g1, g2, &data, &ctx, Some(&g));
                let (mut h1, mut h2) = (HelpPoint::stack(g1.kind, false), HelpPoint::stack(g2.kind, false));
                let result = get_dimension_points(g1, g2, &data, 0, &mut h1, &mut h2, &g, tol);
                assert_eq!(result, points, "the mask {mask} and the end {end}");
                let bits = |v: Vec2| (v.x.to_bits(), v.y.to_bits());
                assert_eq!(bits(h1.vector(g1, &g)), bits(w1), "the mask {mask} and the end {end}");
                assert_eq!(bits(h2.vector(g2, &g)), bits(w2), "the mask {mask} and the end {end}");
            }
        }
    }

    /// The normal turning point of a line and the ellipse: the tangent at the new parameter is perpendicular to the
    /// line, and the half turns keep the parameter near the start. With no help parameter, the point nearer to the
    /// line of the two candidates wins.
    #[test]
    fn the_normal_points_of_a_line_and_an_ellipse_are_where_the_tangent_is_perpendicular() {
        let g = globals();
        let ctx = g.view;
        let l = crate::construct::bond::tests::line((0.0, 6.0), (1.0, 0.0));
        for start in [0.3, 2.0, 4.0, 5.5] {
            let mut hc = HelpParameter::new(false);
            hc.base = start;
            hc.dword_28 = 1;
            let (out, hl) = ellipse_line_normal_tp(&ellipse(), &hc, &l, &g, hc);
            let e = ellipse().ellipse_evaluator(&ctx, out.base, true);
            assert!(e.first.dot(Vec2::new(1.0, 0.0)).abs() < 1.0e-12, "{start} {e:?}");
            assert_eq!(hl, crate::system::compute::ln_projected_point(e.point, &l, &ctx));
            // The other fields of hc stay.
            assert_eq!(out.dword_28, 1);
            let turn = (out.base - start).abs();
            assert!(
                turn <= core::f64::consts::FRAC_PI_2 || turn >= 1.5 * core::f64::consts::PI,
                "{start} {out:?}"
            );
        }
        let (help, hl) = ellipse_line_normal_np(&ellipse(), &l, &g);
        let p = ellipse().ellipse_evaluator(&ctx, help.base, true).point;
        let other = ellipse()
            .ellipse_evaluator(&ctx, help.base + core::f64::consts::PI, true)
            .point;
        assert!((p - hl).length() < (other.y - 6.0).abs(), "{p:?} {other:?}");
    }

    /// A small target with no agreement goes to the near points: a point on the ellipse agrees, and its help parameter
    /// is the parameter of the projection. A point off the ellipse goes to `check_ends`, which gives 0 for an ellipse.
    #[test]
    fn a_small_target_far_from_the_distance_takes_the_near_points() {
        let data = bond(ConstraintKind::COINCIDENT).dimension.expect("dimension data");
        let g = globals();
        let ctx = g.view;
        let on = ellipse().ellipse_evaluator(&ctx, 2.5, true).point;
        let (result, help) = point_ellipse_correct_dimension_points(&point(on.x, on.y), &ellipse(), &data, 0.0, &g);
        assert_eq!(result, 1);
        assert!((help.parameter(ctx.state, true) - 2.5).abs() < 1.0e-9, "{help:?}");
        assert_eq!(
            point_ellipse_dm_distance(&point(on.x, on.y), &ellipse(), &data, true, 0.0, &g),
            (true, 0.0)
        );
        let (result, help) = point_ellipse_correct_dimension_points(&point(0.0, 3.0), &ellipse(), &data, 0.0, &g);
        assert_eq!((result, help), (0, HelpParameter::new(false)));
        let (_, m) = point_ellipse_dm_distance(&point(0.0, 3.0), &ellipse(), &data, true, 0.0, &g);
        assert!(m > 0.0);
    }

    #[test]
    fn the_side_of_the_partner_comes_from_the_mask_of_its_end() {
        let mut b = bond(ConstraintKind::DISTANCE);
        assert_eq!(pn_discon_side_f(&b), 2);
        let end = b.dimension.as_mut().expect("data").parameters[1]
            .as_mut()
            .expect("an end");
        end.mask = 0x10;
        assert_eq!(pn_discon_side_f(&b), 1);
        b.dimension.as_mut().expect("data").parameters[1]
            .as_mut()
            .expect("an end")
            .mask = 0x30;
        assert_eq!(pn_discon_side_f(&b), 0);
        b.dimension = None;
        assert_eq!(pn_discon_side_f(&b), 2);
    }

    #[test]
    fn a_circle_with_no_help_point_moves_along_the_normal_of_the_partner() {
        // `t_p_pa_minimum` (0x78c7e0) with a root that is not a minimum-distance root (bit 6, 0x40): one iteration.
        let mut b = bond(ConstraintKind::DISTANCE);
        b.moving_kind = GeometryKind::CIRCLE;
        b.moving = Some(crate::construct::bond::tests::circle(0.0, 3.0, 0.5));
        b.root_argument = 0x41;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(t_p_pa(&mut b, &mut t), TStatus::Exact);
        let end = b.dimension.expect("dimension data").parameters[1].expect("an end");
        let g = globals();
        let e = ellipse().ellipse_evaluator(&g.view, end.help.parameter(g.view.state, true), true);
        let moved = Vec2::new(0.0, 3.0) + Vec2::new(t.tx, t.ty);
        let tangent = div(e.first, e.first.length());
        // The centre is on the normal of the ellipse at the help parameter, at the distance |v| from the ellipse.
        assert!((moved - e.point).dot(tangent).abs() < 1.0e-12);
        assert!(((moved - e.point).length() - b.value.abs()).abs() < 1.0e-12);
    }

    #[test]
    fn dm_get_parameter_relaxes_an_end_that_is_not_locked() {
        let b = bond(ConstraintKind::COINCIDENT);
        let data = b.dimension.expect("dimension data");
        let (ok, t) = dm_get_parameter(&data, false, &ellipse(), &point(0.0, 3.0), &globals());
        assert_eq!((ok, t.to_bits()), (true, 0x3FF2_8EAD_A516_302B));
    }

    #[test]
    fn the_near_point_of_b3_point_ellipse_distance_gives_the_bits_of_the_original() {
        // Measured with gdb: the start parameter of p − centre is 0x3FF467DB286D36C3, and the projection from it gives
        // 0x3FF28EADA516302C.
        let (g, globals) = (ellipse(), globals());
        let p = Vec2::new(0.0, 3.0);
        let t0 = ellipse_parameter(&g, p - g.ellipse_centre(&globals.view, true), &globals);
        assert_eq!(t0.to_bits(), 0x3FF4_67DB_286D_36C3);
        let (t, _) = ellipse_projected_point(p, t0, &g, false, &globals);
        assert_eq!(t.to_bits(), 0x3FF2_8EAD_A516_302C);
        let (q, failed) = ellipse_projected_point_of(p, &g, &globals);
        assert_eq!((q, failed), (ellipse_point(&g, t, &globals.view), false));
        // The point of the ellipse at t is the point of the evaluator, within the rounding.
        let e = g.ellipse_evaluator(&globals.view, t, true);
        assert!((q - e.point).length() < 1.0e-15);
        // A direction shorter than L gives 0.0.
        assert_eq!(ellipse_parameter(&g, Vec2::new(1.0e-9, 0.0), &globals), 0.0);
    }

    #[test]
    fn the_help_parameter_at_the_near_point_is_like_a_minimum_distance() {
        let b = bond(ConstraintKind::DISTANCE);
        let mut data = b.dimension.expect("dimension data");
        // The point is end 0, the ellipse end 1: the class test of the two b3 scenarios gives `true`.
        assert!(dm_like_minimum_distance(
            &point(0.0, 3.0),
            &ellipse(),
            &data,
            &globals()
        ));
        // A parameter on the far side relaxes to a different turning point.
        data.parameters[1].as_mut().expect("an end").help.base = 4.0;
        assert!(!dm_like_minimum_distance(
            &point(0.0, 3.0),
            &ellipse(),
            &data,
            &globals()
        ));
        // The ellipse at the end 0 and the point at the end 1 give the same results.
        let mut swapped = data;
        swapped.parameters.swap(0, 1);
        swapped.help_points.swap(0, 1);
        assert!(!dm_like_minimum_distance(
            &ellipse(),
            &point(0.0, 3.0),
            &swapped,
            &globals()
        ));
        let near = b.dimension.and_then(|d| d.parameters[1]).expect("an end").help.base;
        swapped.parameters[0].as_mut().expect("an end").help.base = near;
        assert!(dm_like_minimum_distance(
            &ellipse(),
            &point(0.0, 3.0),
            &swapped,
            &globals()
        ));
        // The point of a help parameter is the evaluator at its parameter.
        let help = data.parameters[1].expect("an end").help;
        let ctx = globals().view;
        assert_eq!(
            help_parameter_point(&ellipse(), &help, &ctx),
            ellipse().ellipse_evaluator(&ctx, 4.0, true).point
        );
    }

    #[test]
    fn a_locked_help_parameter_gives_its_parameter_with_no_relax() {
        let b = bond(ConstraintKind::COINCIDENT);
        let mut data = b.dimension.expect("dimension data");
        let end = data.parameters[1].as_mut().expect("an end");
        end.help.dword_32 = 1;
        end.help.base = 1.25;
        // The point (0, 3) relaxes to a different parameter. The locked end keeps 1.25.
        assert_eq!(
            dm_get_parameter(&data, false, &ellipse(), &point(0.0, 3.0), &globals()),
            (true, 1.25)
        );
    }

    #[test]
    #[should_panic(expected = "DCM2_r_p_pa (0x7892f0) of the partner type 0 comes with task G.7")]
    fn a_partner_that_is_not_an_ellipse_stops() {
        let mut b = bond(ConstraintKind::DISTANCE);
        b.fixed = Some(point(1.0, 1.0));
        r_p_pa(&mut b);
    }
}
