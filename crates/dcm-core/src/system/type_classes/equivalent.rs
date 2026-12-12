//! The `DCM2_geo_2d` views of a geometry, their compare (`DCM2_geo_2d::identical`), and the move of a geometry onto
//! a view: `DCM2_g_node::transform_to_coincide` (0x591c80) and `DCM2_geometry::make_equivalent` (0x5c0ab0) (task B.5,
//! part u).
//!
//! `DCM2_geo_2d::make_from(c, geometry, true)` (0x56b4c0) makes a small object for the component c of a geometry: a
//! direction (`DCM2_dir_2d`), a position (`DCM2_pos_2d`), a circle (`DCM2_cir_2d`), a ray (`DCM2_ray_2d`), or an
//! ellipse (`DCM2_ell_2d`). The constrained geometry of a fixed class keeps such a view of its geometry (the first copy
//! at +72). A merge of a free class with a fixed class moves a member onto that view, and then asks the constraints of
//! the member ([`System::between_fixed_consistent`]).
//!
//! `make_equivalent(c, view, root)`:
//!
//! 1. The view v of the component c of the geometry ([`System::geo_2d`]), and T the identity.
//! 2. With the bit 0x80 of c, the related geometry (geometry slot 114) moves first: the port stops there.
//! 3. Slot 15 of v (`transform_to_coincide(view, T, root)`, [`GeoView::transform_to_coincide`]) writes T. A result
//!    `false` gives `false`.
//! 4. Geometry slot 38 (`apply_transform(T, false)`, [`System::gm_transform`]) moves the geometry.
//! 5. If the inversion of v and of the view are different, `DCM2_geometry::toggle_inversion_flag` (the port stops).
//! 6. The result is `DCM2_geo_2d::identical` ([`GeoView::identical`]) of a new view of the geometry and the view.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::{GComp, TypeClass};
use crate::branch::jbe;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::model::view::TransformSlots;
use crate::system::System;
use crate::system::nodes::GNode;

/// The components whose `DCM2_geo_2d::identical` (0x569d50) has a compare that the port does not have: the pattern
/// (9), the point on a curve (520), the offset ellipse (647), the parametric curves (2073, 4353, 4481, 8193, 8321,
/// 16513), the relative transform (0x8000), the transforms (196608, 196640), the sets (0x30040, 0x330000), and the
/// scalar (0x40000).
const UNPORTED_IDENTICAL: [u32; 15] = [
    9,
    520,
    647,
    2073,
    4353,
    4481,
    8193,
    8321,
    16513,
    0x8000,
    196_608,
    196_640,
    0x30040,
    0x0033_0000,
    0x0004_0000,
];

/// The full component of a geometry type: the constructor `DCM2_g_component(type)` (0x562080). O(1).
///
/// For example a point gives 512, a line 1025, a circle 514, an ellipse 519, and a spline 16385. The types 15 and
/// 22 thru 24 give 0, and a type that is not in the switch gives 2.
#[must_use]
pub(crate) const fn full_component(kind: GeometryKind) -> GComp {
    GComp(match kind.0 {
        0 => 512,
        1 => 1025,
        2 | 12 => 514,
        3 => 519,
        4 => 8193,
        5 => 16385,
        6 => 4353,
        7 => 196_640,
        8 => 0x30040,
        9 => 0x0033_0000,
        10 => 196_608,
        11 | 13 | 27 => 0x40000,
        14 => 0x80000,
        15 | 22..=24 => 0,
        16 => 9,
        17 => 520,
        18 => 8321,
        19 => 647,
        20 => 4481,
        21 => 16513,
        25 => 2073,
        26 => 0x8000,
        _ => 2,
    })
}

/// The `DCM2_spl_2d` (vtable 0xe171d8) of a spline: the constructor `DCM2_spl_2d(geometry, null)` (0x986970) and
/// `DCM2_spl_2d::init(geometry, true)` (0x9856d0).
///
/// The init reads these slots of the geometry: slot 141 (the count n of the control points), for each i slot 142
/// (`spline_control_point(i, false, true)`, in the present view) and slot 143 (`spline_weight(i, false)`), then
/// slot 144 (`spline_knot(j, false)`) for the order + n knots, with the order of slot 140. Then
/// `update_bs2_curve(order)` (0x9854e0) makes the curve with the homogeneous points (w x, w y, w), and the init
/// reads slot 70 (+216 is its inverse, the periodic flag), slot 139 (+217, the rational flag), slot 178 (+688, the
/// scale direction), and slot 43 (+704, the scalability).
#[derive(Clone, PartialEq, Debug)]
pub(crate) struct Spl2d {
    /// The control points (+384, the count at +392)
    points: Vec<Vec2>,
    /// The weights (+672)
    weights: Vec<f64>,
    /// The knots (+528, the count at +536)
    knots: Vec<f64>,
    /// The degree: the order of slot 140 minus 1
    degree: usize,
    /// The periodic flag (+216)
    periodic: bool,
    /// The rational flag (+217)
    rational: bool,
    /// The scalability (+704): 2 and 3 read the scale direction (+688)
    scalability: i32,
    /// L, the linear resolution of the manager globals (+208, then +88)
    linear: f64,
    /// E, the relative tolerance of the manager globals (+208, then +104)
    relative: f64,
}

impl Spl2d {
    /// The view of the spline `g` in the view `ctx`. O(n) in the control points.
    fn from_geometry(g: &BondGeometry, ctx: &ViewContext) -> Self {
        let spline = g.spline_curve();
        let curve = spline.curve;
        let n = curve.points.len();
        let points = (0..n)
            .map(|i| crate::construct::identical::spline_control_point(g, i, ctx))
            .collect();
        let weights = curve.points.iter().map(|p| p[2]).collect();
        let knots = curve.knots[..curve.degree + 1 + n].to_vec();
        Self {
            points,
            weights,
            knots,
            degree: curve.degree,
            periodic: spline.periodic,
            rational: curve.rational,
            scalability: spline.scalability,
            linear: spline.linear,
            relative: ctx.epsilon,
        }
    }

    /// Slot 17 (`DCM2_spl_2d::pos`, 0x983ff0): the first control point. O(1).
    fn position(&self) -> Vec2 {
        self.points[0]
    }

    /// Slot 19 (`DCM2_spl_2d::dir`, 0x9843a0): the direction of the spline, normalised by the `DCM2_dir_2d`
    /// constructor. O(p²) in the degree.
    ///
    /// 1. The scalabilities 2 and 3 give the scale direction (+688).
    /// 2. Else a periodic spline (+216) gives P1 − P0.
    /// 3. Else the start S and the end E of the curve (`DCM2_bs2_curve::start` and `end`) give E − S if |E − S| is
    ///    more than L (`comisd` with `jbe`, thus a NaN gives the next case), else P1 − S. Refer to
    ///    [`spline_2d_direction`](crate::construct::spline_root::spline_2d_direction), which has the same steps.
    ///
    /// # Errors
    ///
    /// For the scalabilities 2 and 3 (the port does not keep the scale direction), and for a rational curve (the
    /// evaluation with weights of `DCM2_bs2_curve`).
    fn direction(&self) -> Result<Vec2, String> {
        if matches!(self.scalability, 2 | 3) {
            return Err(format!(
                "the scale direction (+688) of the scalability {} in DCM2_spl_2d::dir (0x9843a0) (task B.5, part u)",
                self.scalability
            ));
        }
        if self.periodic {
            return Ok((self.points[1] - self.points[0]).normalised());
        }
        let homogeneous = self
            .points
            .iter()
            .zip(&self.weights)
            .map(|(p, &w)| [p.x * w, p.y * w, w])
            .collect();
        let curve = crate::model::spline::BsCurve::new(self.degree, self.knots.clone(), homogeneous);
        if curve.rational {
            return Err(
                "the start and the end of a rational curve in DCM2_spl_2d::dir (0x9843a0) (task B.5, part u)"
                    .to_owned(),
            );
        }
        let limits = crate::model::help_parameter::ParametricLimits {
            limited: true,
            hi: 1.0,
            lo: 0.0,
        };
        let spline = crate::construct::spline_root::SplineRef {
            linear: self.linear,
            ..crate::construct::spline_root::SplineRef::new(&curve, limits)
        };
        let (d, _) = crate::construct::spline_root::spline_2d_direction(spline);
        Ok(d.normalised())
    }

    /// `DCM2_spl_2d::identical(globals, other)` (0x9860a0): the same rational flag (+217) and periodic flag (+216),
    /// the same counts of the control points and the knots, each control point not farther than L
    /// (`DCM2_vec_2d::identical`: L > |p − q|), each knot not farther than A (the loop occurs two times), and each
    /// weight not farther than E (the globals of this view, +104). A NaN difference gives `false`. The caller gives L
    /// and A, which are the same values as the globals of the view. O(n) in the control points and the knots.
    fn identical(&self, other: &Self, linear: f64, angular: f64) -> bool {
        let relative = self.relative;
        if other.rational != self.rational
            || self.periodic != other.periodic
            || self.points.len() != other.points.len()
            || self.knots.len() != other.knots.len()
        {
            return false;
        }
        if !self
            .points
            .iter()
            .zip(&other.points)
            .all(|(&p, &q)| linear > (p - q).length())
        {
            return false;
        }
        let close = |a: &[f64], b: &[f64], tolerance: f64| a.iter().zip(b).all(|(x, y)| (x - y).abs() <= tolerance);
        close(&self.knots, &other.knots, angular)
            && close(&self.knots, &other.knots, angular)
            && close(&self.weights, &other.weights, relative)
    }
}

/// The value of a `DCM2_geo_2d` of `DCM2_geo_2d::make_from` (0x56b4c0).
#[derive(Clone, PartialEq, Debug)]
pub(crate) enum Geo2d {
    /// `DCM2_dir_2d` (the component 1): the direction (+16) after `D3U_vec2::normalise` of the constructor
    Dir(Vec2),
    /// `DCM2_pos_2d` (512): the position (+16)
    Pos(Vec2),
    /// `DCM2_cir_2d` (514)
    Cir {
        /// The centre (+32)
        centre: Vec2,
        /// The radius (+48)
        radius: f64,
        /// `DCM2_geometry::inverted` of the geometry (+56)
        inverted: bool,
    },
    /// `DCM2_ray_2d` (1024 and 1025)
    Ray {
        /// The base point (+32)
        point: Vec2,
        /// The direction (+48), as slot 52 gives it
        direction: Vec2,
    },
    /// `DCM2_ell_2d` (4, 6, and 519)
    Ell {
        /// The centre (+32)
        centre: Vec2,
        /// The major direction (+48), as slot 56 gives it
        direction: Vec2,
        /// The major radius (+64)
        major: f64,
        /// The minor radius (+72)
        minor: f64,
    },
    /// `DCM2_spl_2d` (16385)
    Spl(Box<Spl2d>),
}

/// A `DCM2_geo_2d` with its component: the wrapper of `make_from` and the object at its +8.
#[derive(Clone, PartialEq, Debug)]
pub(crate) struct GeoView {
    /// The component (slot 4, `g_comp`)
    pub comp: GComp,
    /// The value
    pub geo: Geo2d,
}

impl GeoView {
    /// Make the view of the component `comp` of a geometry in the view `ctx`: `DCM2_geo_2d::make_from(comp, g, true)`
    /// (0x56b4c0). The reads have the sequence of the original. `inverted` is `DCM2_geometry::inverted` of the
    /// geometry. O(1).
    ///
    /// - 1: slot 172 (`direction(true, true)`) of a line, an ellipse, or a conic, then the `DCM2_dir_2d` constructor
    ///   normalises it again. Slot 172 of a conic is `DCM2_parametric::direction` (0x76d2e0), thus slot 65
    ///   (`DCM2_conic::parametric_direction`, 0x305880): the axis direction, turned and normalised. Measured with `gdb`
    ///   in the `feat` model of the seed 193 (size 12): `set_class_defined` adds the three copies of a direction class
    ///   whose constrained geometry is a conic.
    /// - 512: slot 169 (`value(true)`): the position of a point, or the centre of a circle or an ellipse.
    /// - 514: slot 53 (`circle_centre(true)`, the value of a circle), then slot 54 (`circle_radius(true)`).
    /// - 1024 and 1025: slot 51 (`line_base_point(true)`), then slot 52 (`line_direction(true, true)`). The ray does
    ///   not normalise the direction again.
    /// - 4, 6, and 519: the slots 55 thru 58 of the ellipse (the centre, the direction with `(true, true)`, the major
    ///   radius, and the minor radius).
    /// - 16385 of a spline: the `DCM2_spl_2d` of [`Spl2d`].
    ///
    /// # Errors
    ///
    /// For the other components (the curves, the sets, the patterns, and the relative transform), for the component 2
    /// (a circle of a type +28 that is 4), and for a geometry type that the port does not read for the component (for
    /// example the direction of a pattern, or the ray of a curve).
    pub(crate) fn make_from(comp: GComp, g: &BondGeometry, ctx: &ViewContext, inverted: bool) -> Result<Self, String> {
        let circle = matches!(g.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
        let geo = match comp.0 {
            1 if matches!(g.kind, GeometryKind::LINE | GeometryKind::ELLIPSE | GeometryKind::CONIC) => {
                Geo2d::Dir(g.direction(ctx).normalised())
            }
            512 if circle || matches!(g.kind, GeometryKind::POINT | GeometryKind::ELLIPSE) => Geo2d::Pos(g.value(ctx)),
            514 if circle => {
                let centre = g.value(ctx);
                Geo2d::Cir {
                    centre,
                    radius: g.radius(ctx),
                    inverted,
                }
            }
            1024 | 1025 if g.kind == GeometryKind::LINE => {
                let point = g.line_base_point(ctx);
                Geo2d::Ray {
                    point,
                    direction: g.line_direction(ctx, true, true),
                }
            }
            4 | 6 | 519 if g.kind == GeometryKind::ELLIPSE => {
                let centre = g.ellipse_centre(ctx, true);
                let direction = g.ellipse_direction(ctx, true, true);
                let major = g.ellipse_major_radius(ctx, true);
                Geo2d::Ell {
                    centre,
                    direction,
                    major,
                    minor: g.ellipse_minor_radius(ctx, true),
                }
            }
            16385 if g.kind == GeometryKind::SPLINE => Geo2d::Spl(Box::new(Spl2d::from_geometry(g, ctx))),
            c => {
                return Err(format!(
                    "DCM2_geo_2d::make_from (0x56b4c0) of the component {c} and the geometry type {} (task B.5, part u)",
                    g.kind.0
                ));
            }
        };
        Ok(Self { comp, geo })
    }

    /// The error of a slot of a view that the port does not have.
    fn unported(&self, slot: &str) -> String {
        format!(
            "{slot} of the DCM2_geo_2d of the component {} (task B.5, part u)",
            self.comp.0
        )
    }

    /// Slot 17 (`pos`) of the view: the position of a point, the centre of a circle or an ellipse, or the base point
    /// of a ray. O(1).
    ///
    /// # Errors
    ///
    /// For a direction: `DCM2_geo_2d::pos` (0x563490) is not measured.
    pub(crate) fn position(&self) -> Result<Vec2, String> {
        match &self.geo {
            &(Geo2d::Pos(p)
            | Geo2d::Cir { centre: p, .. }
            | Geo2d::Ray { point: p, .. }
            | Geo2d::Ell { centre: p, .. }) => Ok(p),
            Geo2d::Spl(s) => Ok(s.position()),
            Geo2d::Dir(_) => Err(self.unported("slot 17 (pos, 0x563490)")),
        }
    }

    /// Slot 19 (`dir`) of the view: the direction of a direction (0x56e900), the normalised direction of a ray
    /// (0x56f840) or of an ellipse (0x56f760), or the direction of a spline ([`Spl2d::direction`]). O(1), and O(p²)
    /// in the degree for a spline.
    ///
    /// # Errors
    ///
    /// For a position or a circle: `DCM2_geo_2d::dir` (0x563420) is not measured. For the errors of
    /// [`Spl2d::direction`].
    pub(crate) fn direction(&self) -> Result<Vec2, String> {
        match &self.geo {
            &Geo2d::Dir(d) => Ok(d),
            Geo2d::Ray { direction, .. } | Geo2d::Ell { direction, .. } => Ok(direction.normalised()),
            Geo2d::Spl(s) => s.direction(),
            Geo2d::Pos(_) | Geo2d::Cir { .. } => Err(self.unported("slot 19 (dir, 0x563420)")),
        }
    }

    /// Slot 26 (`inverted`) of the view: the flag +56 of a circle (0x4bb570), else `false`. O(1).
    pub(crate) const fn inverted(&self) -> bool {
        matches!(self.geo, Geo2d::Cir { inverted: true, .. })
    }

    /// The turn of [`Self::transform_to_coincide`] of a direction d (a direction, a ray, or an ellipse) around the
    /// centre `p`: u is slot 19 of `target`, and `−u` if the bit 0 of `root` is 0. Then `then_rotate(p, u × d, u · d)`
    /// (0xb18430). O(1).
    fn turn_to(target: &Self, d: Vec2, p: Vec2, root: i32, t: &mut Transform2d) -> Result<(), String> {
        let mut u = target.direction()?;
        if root & 1 == 0 {
            u = -u;
        }
        let dot = u.dot(d);
        let cross = u.cross(d);
        t.then_rotate(p, cross, dot);
        Ok(())
    }

    /// Slot 15 (`transform_to_coincide(target, T, root)`) of the view: add to T the move that puts this view onto
    /// `target`. The result is `true` for each view of the port. O(1).
    ///
    /// - A position (0x563720): `then_translate(q − p)`, with q the position of `target` (slot 17).
    /// - A direction (0x563500): the turn around (0, 0) (refer to [`Self::turn_to`]).
    /// - A circle (0x5637b0): `then_translate(q − c)`, then the offset 1 (+0) becomes `r(target) − r`.
    /// - A ray (0x564890): the turn around the base point b. Then with q and e the base point and the direction of the
    ///   ray of `target` (slot 32) and n = (e.y, −e.x): `then_translate((b − ((b − q) · n)·n) − b)`.
    /// - A spline: the base `DCM2_geo_2d::transform_to_coincide` (0x563b10), because the `DCM2_spl_2d` has a
    ///   direction and a position (slots 20 and 18 give `true`): the turn around the first control point p, then
    ///   `then_translate(q − p)` with q the position of `target`.
    /// - An ellipse (0x563870): the turn around the centre c, `then_translate(q − c)`, then the offset 1 becomes the
    ///   difference of the major radii (slot 22) and the offset 2 the difference of the minor radii (slot 23).
    ///
    /// # Errors
    ///
    /// For a `target` that has no slot that the move reads (for example a ray onto a position).
    pub(crate) fn transform_to_coincide(&self, target: &Self, t: &mut Transform2d, root: i32) -> Result<bool, String> {
        match self.geo {
            Geo2d::Spl(ref s) => {
                let p = s.position();
                Self::turn_to(target, s.direction()?, p, root, t)?;
                let q = target.position()?;
                t.then_translate(q - p);
            }
            Geo2d::Pos(p) => {
                let q = target.position()?;
                t.then_translate(q - p);
            }
            Geo2d::Dir(d) => Self::turn_to(target, d, Vec2::ZERO, root, t)?,
            Geo2d::Cir { centre, radius, .. } => {
                let q = target.position()?;
                t.then_translate(q - centre);
                let Geo2d::Cir { radius: r, .. } = target.geo else {
                    return Err(target.unported("slot 21 (radius) in DCM2_cir_2d::transform_to_coincide (0x5637b0)"));
                };
                t.offset_1 = r - radius;
            }
            Geo2d::Ray { point, direction } => {
                Self::turn_to(target, direction, point, root, t)?;
                let Geo2d::Ray { point: q, direction: e } = target.geo else {
                    return Err(target.unported("slot 32 (ray) in DCM2_ray_2d::transform_to_coincide (0x564890)"));
                };
                let n = Vec2::new(e.y, -e.x);
                let s = (point - q).dot(n);
                let foot = point - (n * s);
                t.then_translate(foot - point);
            }
            Geo2d::Ell {
                centre,
                direction,
                major,
                minor,
            } => {
                Self::turn_to(target, direction, centre, root, t)?;
                let q = target.position()?;
                t.then_translate(q - centre);
                let Geo2d::Ell { major: m, minor: n, .. } = target.geo else {
                    return Err(
                        target.unported("slot 22 (major radius) in DCM2_ell_2d::transform_to_coincide (0x563870)")
                    );
                };
                t.offset_1 = m - major;
                t.offset_2 = n - minor;
            }
        }
        Ok(true)
    }

    /// `DCM2_geo_2d::identical(globals, target)` (0x56a5a0, then 0x569d50): `true` if the two views are the same in
    /// the linear resolution L and the angular resolution A. O(1).
    ///
    /// Two different components give `false`. Then the component of this view selects the compare:
    ///
    /// - 0: `true`.
    /// - 1: `DCM2_vec_2d::parallel` (0xb7fe90): A > |d × normalise(e)|, with d this direction and e the direction of
    ///   `target`.
    /// - 512: L > length(p − q).
    /// - 514 (`DCM2_cir_2d::identical`, 0x5681e0): `false` if |r(target) − r| > L, or if length(c(target) − c) > L.
    ///   Else the two inversion flags are the same.
    /// - 519 (`DCM2_ell_2d::identical`, 0x568580): L > length(c − c(target)), then A > |normalise(d) ×
    ///   normalise(d(target))|. Then |major − major(target)| > L gives `false`, and the result is |minor −
    ///   minor(target)| ≤ L.
    /// - 1025 (`DCM2_ray_2d::identical`, 0x567460): `false` if |(q − b) × d| > L, with b and d the base point and the
    ///   direction of this ray and q the base point of `target`. Else A > |normalise(d) × normalise(e)|.
    /// - 16385 (slot 50 of the two views, then `DCM2_spl_2d::identical`, 0x9860a0): [`Spl2d::identical`] with L and
    ///   A.
    /// - Each other component of the switch (for example 4, 6, and 1024) gives `false`.
    ///
    /// Each "> L" or "> A" that gives `false` is `comisd` with `ja`: a NaN does not give `false` there. Each result
    /// "A > x" or "L > x" is `false` for a NaN. The last test of the ellipse is `setbe`: a NaN gives `true`.
    ///
    /// # Errors
    ///
    /// For the components of [`UNPORTED_IDENTICAL`].
    pub(crate) fn identical(&self, target: &Self, linear: f64, angular: f64) -> Result<bool, String> {
        if target.comp != self.comp {
            return Ok(false);
        }
        let above = |x: f64, limit: f64| !jbe(x, limit);
        let parallel = |a: Vec2, b: Vec2| angular > a.cross(b).abs();
        if let (16385, Geo2d::Spl(s), Geo2d::Spl(o)) = (self.comp.0, &self.geo, &target.geo) {
            return Ok(s.identical(o, linear, angular));
        }
        let result = match (self.comp.0, self.geo.clone(), target.geo.clone()) {
            (0, ..) => true,
            (1, Geo2d::Dir(d), Geo2d::Dir(e)) => parallel(d, e.normalised()),
            (512, Geo2d::Pos(p), Geo2d::Pos(q)) => linear > (p - q).length(),
            (
                514,
                Geo2d::Cir {
                    centre,
                    radius,
                    inverted,
                },
                Geo2d::Cir {
                    centre: c,
                    radius: r,
                    inverted: i,
                },
            ) => !above((r - radius).abs(), linear) && !above((c - centre).length(), linear) && inverted == i,
            (
                519,
                Geo2d::Ell {
                    centre,
                    direction,
                    major,
                    minor,
                },
                Geo2d::Ell {
                    centre: c,
                    direction: e,
                    major: m,
                    minor: n,
                },
            ) => {
                linear > (centre - c).length()
                    && parallel(direction.normalised(), e.normalised())
                    && !above((major - m).abs(), linear)
                    && jbe((minor - n).abs(), linear)
            }
            (1025, Geo2d::Ray { point, direction }, Geo2d::Ray { point: q, direction: e }) => {
                !above((q - point).cross(direction).abs(), linear) && parallel(direction.normalised(), e.normalised())
            }
            (c, ..) if UNPORTED_IDENTICAL.contains(&c) || matches!(c, 1 | 512 | 514 | 519 | 1025 | 16385) => {
                return Err(format!(
                    "DCM2_geo_2d::identical (0x569d50) of the component {c} (task B.5, part u)"
                ));
            }
            _ => false,
        };
        Ok(result)
    }
}

/// The transforms of two g nodes that `DCM2_save_transforms` (0x5f8a10) keeps: the five slots of each geometry and
/// its inversion flag word.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SavedTransforms {
    /// The two g nodes
    nodes: [Id<GNode>; 2],
    /// The slots of each geometry
    slots: [TransformSlots; 2],
    /// The inversion flag word +376 of each geometry
    inversion: [u32; 2],
}

impl<F: Application> System<F> {
    /// The view of the component `comp` of the geometry of `g` in the present view, with the reads of the
    /// application: [`GeoView::make_from`]. O(1).
    ///
    /// A part child with no cache records each read of `make_from` (for a line: slot 51, then slot 52). Measured with
    /// `gdb` in the CAD model of the seed 13887 (size 30): each `make_equivalent` (0x5c0ab0) of a part-child line in
    /// `between_fixed_consistent` calls `DCM_line_point`, then `DCM_line_direction`, for the view before the move and
    /// again for the view after the move.
    ///
    /// # Errors
    ///
    /// For the errors of [`GeoView::make_from`].
    pub(crate) fn geo_2d(&self, g: Id<GNode>, comp: GComp) -> Result<GeoView, String> {
        let geometry = self.geometry(g);
        let inverted = geometry.inverted();
        GeoView::make_from(comp, &self.bond_geometry(g), &self.bond_globals().view, inverted)
    }

    /// The first copy (+72) of the constrained geometry of the fixed class `class` (`DCM2_geo_2d::make_from` in the
    /// `DCM2_constrained_geometry` constructor, 0x302ca0). The original keeps the view of the time of
    /// `set_fixed_excitation`. The port makes the view again from the geometry of the g node. Refer to the assumption
    /// of [`System::copy_direction`]. O(1).
    ///
    /// A class with a solved copy (`DCM2_constrained_to_excited::define_from`, 0x4ad2c0) gives the view of that copy,
    /// which the port keeps ([`super::TypeClass::solved`]).
    ///
    /// The geometry of a part child has no cache. The constructor read it when it made the copy
    /// ([`Self::fixed_excitation_reads`] sends those callbacks), and a read of the copy sends no callback. Thus the port
    /// makes the view of such a geometry from the last answers of the application, with no record of the reads.
    ///
    /// # Errors
    ///
    /// For a class with no constrained geometry, for an apply state that is not 1, and as
    /// [`GeoView::make_from`].
    pub(crate) fn class_copy(&self, class: Id<TypeClass>) -> Result<GeoView, String> {
        let c = &self.type_classes.classes[class];
        if let Some(view) = &c.solved {
            return Ok(view.clone());
        }
        let g = c.constrained_geometry.ok_or_else(|| {
            "a fixed class with no constrained geometry in DCM2_constrained_geometry (0x302ca0) (task B.5, part u)"
                .to_owned()
        })?;
        if self.globals.apply_state.0 != 1 {
            return Err(format!(
                "the copy of DCM2_constrained_geometry (0x302ca0) in the apply state {} (task B.5, part u)",
                self.globals.apply_state.0
            ));
        }
        let geometry = self.geometry(g);
        let copy = BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        };
        GeoView::make_from(c.kind(), &copy, &self.bond_globals().view, geometry.inverted())
    }

    /// `DCM2_g_node::transform_to_coincide(view, c, root)` (0x591c80): `false` for a component with the bit 0 (a
    /// direction) and the root 0, else [`Self::make_equivalent`] of the geometry of `g`. O(1).
    ///
    /// # Errors
    ///
    /// As [`Self::make_equivalent`].
    pub(crate) fn node_transform_to_coincide(
        &mut self,
        g: Id<GNode>,
        view: &GeoView,
        comp: GComp,
        root: i32,
    ) -> Result<bool, String> {
        if comp.0 & 1 != 0 && root == 0 {
            return Ok(false);
        }
        self.make_equivalent(g, view, comp, root)
    }

    /// `DCM2_geometry::make_equivalent(view, c, root)` (0x5c0ab0) of the geometry of `g`: move the geometry onto the
    /// view, then compare. Refer to the module. O(1).
    ///
    /// # Errors
    ///
    /// For a component with the bit 0x80 (the move of the related geometry, slot 114 of the geometry), for two
    /// different inversion flags (`DCM2_geometry::toggle_inversion_flag`), and for the errors of the views.
    pub(crate) fn make_equivalent(
        &mut self,
        g: Id<GNode>,
        view: &GeoView,
        comp: GComp,
        root: i32,
    ) -> Result<bool, String> {
        if comp.0 & 0x80 != 0 {
            return Err(format!(
                "the component {} with the bit 0x80 in DCM2_geometry::make_equivalent (0x5c0ab0) (task B.5, part u)",
                comp.0
            ));
        }
        let this = self.geo_2d(g, comp)?;
        let mut t = Transform2d::IDENTITY;
        if !this.transform_to_coincide(view, &mut t, root)? {
            return Ok(false);
        }
        self.gm_transform(g, &t);
        if this.inverted() != view.inverted() {
            return Err(
                "DCM2_geometry::toggle_inversion_flag in DCM2_geometry::make_equivalent (0x5c0ab0) (task B.5, part u)"
                    .to_owned(),
            );
        }
        let moved = self.geo_2d(g, comp)?;
        let r = &self.globals.resolutions;
        moved.identical(view, r.linear, r.angular)
    }

    /// `DCM2_save_transforms(g1, g2)` (0x5f8a10, then `save_trans` 0x5f88f0): keep the transforms of the two
    /// geometries. O(1).
    ///
    /// Without the byte "use best code" (manager globals +19), or if no g node is an offset node (slot 12 of the g
    /// node data), the original calls slot 341 (`save_transform`) of each g node: `DCM2_g_node_data::save_transform`
    /// (0x5de730) keeps `DCM2_geometry::transform` of the present state and the inversion, and the destructor
    /// (0x5f8cc0) calls `restore_transform` (0x5df530), which writes the kept transform into the slot of the present
    /// state. In the apply state 1 the two are slot 0, and a move of [`Self::make_equivalent`] in that state changes
    /// only slot 0. Thus a copy of the five slots gives the same result. The original also writes the inversion into
    /// the bit 30 of the g node +488, which the port does not keep.
    ///
    /// # Errors
    ///
    /// For an apply state that is not 1, and for an offset curve (the types 18 thru 21) with the byte "use best code"
    /// (the paths of the offset nodes).
    pub(crate) fn save_transforms(&self, g1: Id<GNode>, g2: Id<GNode>) -> Result<SavedTransforms, String> {
        if self.globals.apply_state.0 != 1 {
            return Err(format!(
                "DCM2_save_transforms (0x5f8a10) in the apply state {} (task B.5, part u)",
                self.globals.apply_state.0
            ));
        }
        let offset = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 18..=21);
        if self.globals.use_best_code && (offset(g1) || offset(g2)) {
            return Err(
                "the offset nodes of DCM2_save_transforms::save_trans (0x5f88f0) (task B.5, part u)".to_owned(),
            );
        }
        let keep = |g: Id<GNode>| {
            let geometry = self.geometry(g);
            (geometry.slots, geometry.inversion_376)
        };
        let ((s1, i1), (s2, i2)) = (keep(g1), keep(g2));
        Ok(SavedTransforms {
            nodes: [g1, g2],
            slots: [s1, s2],
            inversion: [i1, i2],
        })
    }

    /// The destructor of `DCM2_save_transforms` (0x5f8cc0): the second g node, then the first, get their kept
    /// transforms again ([`Self::save_transforms`]). O(1).
    pub(crate) fn restore_transforms(&mut self, saved: &SavedTransforms) {
        for i in [1, 0] {
            let geometry = self.geometry_mut(saved.nodes[i]);
            geometry.slots = saved.slots[i];
            geometry.inversion_376 = saved.inversion[i];
        }
    }

    /// `DCM2_g_node::geometrically_equivalent(c, other)` (slot 340, 0x27dc70) of `g`: the geometries of `g` and
    /// `other` agree in the component `c`. O(1).
    ///
    /// 1. The component 1: `DCM2_geometries_parallel(g, other, 0.0, A)` (0x5c00e0), with A the angular resolution.
    /// 2. The components 9, 512, 514, 519, 520, 647, 1024, 1025, 4353, 4481, 8193, 8321, 0x4001, and 0x4081:
    ///    `DCM2_geometry::equivalent(g, c, other, c)` (0x5cab40). The range 512 thru 520 is a bit test of 0x185
    ///    with the count c − 512 (`shr` uses the count mod 64). The components more than 8321 compare with 0x4001
    ///    after `and cl, 7Fh`, which clears only the bit 7.
    /// 3. The other components give `false`.
    ///
    /// `DCM2_geometry::equivalent(g, c, other, c)`: the component 512 gives `L > |v(g) − v(other)|` (slot 169 with
    /// `true`, `other` first), with L the linear resolution. The full component of the two geometry types
    /// ([`full_component`]) gives `DCM2_geometry::identical(g, other, L, A, false)`.
    ///
    /// # Panics
    ///
    /// For the component 1024 (`DCM2_ray_2d::distance_to_vec`), and for a component that is not the full component of
    /// the two types (`DCM2_geometry::equivalent(g, c, other)`, 0x5c46d0): task G.7.
    pub(crate) fn geometrically_equivalent(&self, g: Id<GNode>, c: GComp, other: Id<GNode>) -> bool {
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let (a, b) = (self.bond_geometry(g), self.bond_geometry(other));
        #[expect(
            clippy::cast_possible_wrap,
            reason = "the original compares the component as a signed dword"
        )]
        let k = c.0 as i32;
        if k == 1 {
            return crate::system::failure::rig::geometries_parallel(&a, &b, r.angular, &view);
        }
        let compared = match k {
            ..=0 => false,
            9 => true,
            512..=520 => (0x185_u64 >> (k & 63)) & 1 != 0,
            647 | 1024 | 1025 | 4353 | 4481 | 8193 | 8321 => true,
            8322.. => k & !0x80 == 0x4001,
            _ => false,
        };
        if !compared {
            return false;
        }
        if k == 512 {
            return crate::system::failure::rig::geometries_concentric(&a, &b, r.linear, &view);
        }
        assert!(
            k != 1024,
            "DCM2_ray_2d::distance_to_vec of DCM2_geometry::equivalent (0x5cab40) in geometrically_equivalent comes \
             with task G.7"
        );
        let full = |x: Id<GNode>| full_component(self.geometry(x).kind) == c;
        assert!(
            full(g) && full(other),
            "DCM2_geometry::equivalent (0x5c46d0) of the component {k} in geometrically_equivalent comes with task G.7"
        );
        crate::system::failure::rig::identical(&a, &b, r.linear, r.angular, &view)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The linear resolution of the profile `comsol_batch` (approximately 1e-8)
    const L: f64 = f64::from_bits(0x3e45_798e_e230_8c3a);
    /// The angular resolution of the profile `comsol_batch` (approximately 1e-11)
    const A: f64 = f64::from_bits(0x3da5_fd7f_e179_6496);

    fn view(comp: GComp, geo: Geo2d) -> GeoView {
        GeoView { comp, geo }
    }

    fn ray(p: [f64; 2], d: [f64; 2]) -> GeoView {
        view(
            GComp::LINE,
            Geo2d::Ray {
                point: Vec2::new(p[0], p[1]),
                direction: Vec2::new(d[0], d[1]).normalised(),
            },
        )
    }

    #[test]
    fn a_position_moves_by_the_difference() {
        let p = view(GComp::POSITION, Geo2d::Pos(Vec2::new(1.0, 2.0)));
        let q = view(GComp::POSITION, Geo2d::Pos(Vec2::new(4.0, -1.0)));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(p.transform_to_coincide(&q, &mut t, 0), Ok(true));
        assert_eq!((t.tx, t.ty, t.c, t.s), (3.0, -3.0, 1.0, 0.0));
        assert_eq!(p.identical(&q, L, A), Ok(false));
        assert_eq!(
            view(GComp::POSITION, Geo2d::Pos(t.apply(Vec2::new(1.0, 2.0)))).identical(&q, L, A),
            Ok(true)
        );
    }

    #[test]
    fn a_ray_turns_around_its_base_point_and_goes_onto_the_line() {
        let r = ray([1.0, 1.0], [1.0, 1.0]);
        let target = ray([0.0, 3.0], [1.0, 0.0]);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(r.transform_to_coincide(&target, &mut t, 1), Ok(true));
        let Geo2d::Ray { point, direction } = r.geo else {
            unreachable!()
        };
        let moved = t.apply(point);
        assert!((moved.y - 3.0).abs() < 1e-12, "{moved:?}");
        let turned = Vec2::new(
            (t.c * direction.x) + (t.s * direction.y),
            (t.c * direction.y) - (t.s * direction.x),
        );
        assert!(turned.cross(Vec2::new(1.0, 0.0)).abs() < 1e-12, "{turned:?}");
        // An even root turns the ray onto the opposite direction.
        let mut opposite = Transform2d::IDENTITY;
        assert_eq!(r.transform_to_coincide(&target, &mut opposite, 2), Ok(true));
        assert!((opposite.c - t.c).abs() > 1.0, "{opposite:?} {t:?}");
    }

    #[test]
    fn two_rays_on_one_line_are_identical() {
        let a = ray([0.0, 0.0], [1.0, 0.0]);
        assert_eq!(a.identical(&ray([5.0, 0.0], [-1.0, 0.0]), L, A), Ok(true));
        assert_eq!(a.identical(&ray([5.0, 1.0e-6], [1.0, 0.0]), L, A), Ok(false));
        assert_eq!(a.identical(&ray([0.0, 0.0], [1.0, 1.0e-6]), L, A), Ok(false));
        assert_eq!(
            a.identical(&view(GComp::POSITION, Geo2d::Pos(Vec2::ZERO)), L, A),
            Ok(false)
        );
    }

    #[test]
    fn a_circle_compares_the_radius_the_centre_and_the_inversion() {
        let c = |x: f64, r: f64, inverted: bool| {
            view(
                GComp::CIRCLE,
                Geo2d::Cir {
                    centre: Vec2::new(x, 0.0),
                    radius: r,
                    inverted,
                },
            )
        };
        assert_eq!(c(0.0, 1.0, false).identical(&c(0.0, 1.0, false), L, A), Ok(true));
        assert_eq!(c(0.0, 1.0, false).identical(&c(0.0, 1.0, true), L, A), Ok(false));
        assert_eq!(c(0.0, 1.0, false).identical(&c(0.0, 2.0, false), L, A), Ok(false));
        assert_eq!(c(0.0, 1.0, false).identical(&c(1.0, 1.0, false), L, A), Ok(false));
        // A NaN radius does not give `false` at the first compare.
        assert_eq!(c(0.0, f64::NAN, false).identical(&c(0.0, 1.0, false), L, A), Ok(true));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(
            c(1.0, 1.0, false).transform_to_coincide(&c(3.0, 2.5, false), &mut t, 0),
            Ok(true)
        );
        assert_eq!((t.tx, t.offset_1), (2.0, 1.5));
    }

    #[test]
    fn the_components_with_no_port_stop() {
        let s = view(GComp(9), Geo2d::Pos(Vec2::ZERO));
        assert!(s.identical(&s, L, A).is_err_and(|e| e.contains('9')));
        let four = view(GComp(4), Geo2d::Pos(Vec2::ZERO));
        assert_eq!(four.identical(&four, L, A), Ok(false));
    }

    /// A clamped spline of the degree 1 through the points `p`, with the weights 1.
    fn spline(p: &[[f64; 2]]) -> GeoView {
        let n = p.len();
        let mut knots = vec![0.0];
        knots.extend((0..n).map(|i| i as f64));
        knots.push((n - 1) as f64);
        view(
            GComp::SPLINE,
            Geo2d::Spl(Box::new(Spl2d {
                points: p.iter().map(|&[x, y]| Vec2::new(x, y)).collect(),
                weights: vec![1.0; n],
                knots,
                degree: 1,
                periodic: false,
                rational: false,
                scalability: 0,
                linear: L,
                relative: 10.0 * f64::EPSILON,
            })),
        )
    }

    #[test]
    fn a_spline_turns_around_its_first_control_point_and_moves_onto_the_target() {
        let s = spline(&[[1.0, 1.0], [2.0, 2.0], [3.0, 1.0]]);
        // The same shape, turned by 90 degrees around the origin.
        let target = spline(&[[-1.0, 1.0], [-2.0, 2.0], [-1.0, 3.0]]);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.transform_to_coincide(&target, &mut t, 1), Ok(true));
        let Geo2d::Spl(ref spl) = s.geo else { unreachable!() };
        let moved: Vec<Vec2> = spl.points.iter().map(|&p| t.apply(p)).collect();
        let Geo2d::Spl(ref goal) = target.geo else {
            unreachable!()
        };
        for (p, q) in moved.iter().zip(&goal.points) {
            assert!((*p - *q).length() < 1e-12, "{p:?} {q:?}");
        }
        assert_eq!(s.identical(&target, L, A), Ok(false));
        let mut copy = (**spl).clone();
        copy.points = moved;
        assert_eq!(
            view(GComp::SPLINE, Geo2d::Spl(Box::new(copy))).identical(&target, 1e-9, A),
            Ok(true)
        );
    }

    #[test]
    fn a_spline_compares_the_flags_the_counts_the_knots_and_the_weights() {
        let s = spline(&[[0.0, 0.0], [1.0, 0.0], [2.0, 1.0]]);
        assert_eq!(s.identical(&s, L, A), Ok(true));
        let edit = |f: &dyn Fn(&mut Spl2d)| {
            let Geo2d::Spl(ref spl) = s.geo else { unreachable!() };
            let mut other = (**spl).clone();
            f(&mut other);
            s.identical(&view(GComp::SPLINE, Geo2d::Spl(Box::new(other))), L, A)
        };
        assert_eq!(edit(&|o| o.periodic = true), Ok(false));
        assert_eq!(edit(&|o| o.rational = true), Ok(false));
        assert_eq!(edit(&|o| o.knots[2] += 1.0e-6), Ok(false));
        assert_eq!(edit(&|o| o.weights[1] = f64::NAN), Ok(false));
        assert_eq!(edit(&|o| o.points[2].y += 1.0e-6), Ok(false));
        // A periodic spline gives the direction P1 − P0.
        let Geo2d::Spl(ref spl) = s.geo else { unreachable!() };
        let mut periodic = (**spl).clone();
        periodic.periodic = true;
        assert_eq!(periodic.direction(), Ok(Vec2::new(1.0, 0.0)));
        // An open spline gives the normalised E − S.
        let d = spl.direction().expect("an open spline");
        assert!((d - Vec2::new(2.0, 1.0).normalised()).length() < 1e-15, "{d:?}");
        let mut scaled = (**spl).clone();
        scaled.scalability = 2;
        assert!(scaled.direction().is_err_and(|e| e.contains("+688")));
    }
}
