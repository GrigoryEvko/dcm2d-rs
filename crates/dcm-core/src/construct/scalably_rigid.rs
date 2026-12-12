//! `DCM2_scalably_rigid_geometry_analyser` (constructor 0x612a90): the transform from one transform state of a group
//! of geometries to another, if the group moves rigidly with an isotropic scale.
//!
//! The constructor keeps the geometries that do not have the flag 4, and picks a position (`DCM2_srg_position`), a
//! direction (`DCM2_srg_direction`), and a scale (`DCM2_srg_scale`) from them. Then
//! `calculate_scalably_rigid_transform` (0x613690) reads the three in two apply states, builds the transform from the
//! first state to the second, and tests it on each geometry (`do_all_geometries_satisfy_transform`, 0x612b10).
//!
//! The geometries are in the sequence of the stack walk of the original (from the top of the stack of the analyser,
//! thus the sequence in which the caller pushes them onto its own stack).

use d3u::geom::Vec2;

use super::geometry::{BondGeometry, ViewContext};
use crate::branch;
use crate::model::transform::{Scale, Transform2d};
use crate::model::view::ApplyState;
use crate::system::compute::ln_projected_point;
use crate::system::failure::rig::{geometries_concentric, geometries_parallel, identical};

/// `CSWTCH_262` at 0xb9a370: the apply state of the test of each transform slot 0 thru 3 in
/// `do_all_geometries_satisfy_transform` (0x612b10). A larger slot gives the state 0.
const TEST_STATES: [i32; 4] = [3, 0, 3, 3];

/// The resolutions that the analyser reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Resolutions {
    /// L, the linear resolution (manager globals +88). The geometries read it through their pointer +16.
    pub linear: f64,
    /// A, the angular resolution (manager globals +96)
    pub angular: f64,
    /// E, 10 epsilon (manager globals +104)
    pub epsilon: f64,
    /// Lg, the linear accuracy (g2 globals +88)
    pub accuracy: f64,
}

/// One pick of the analyser: the type (+0) and the indices of up to three geometries (+8, +16, +24).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
struct Pick {
    /// The type of the pick (+0)
    kind: u32,
    /// The geometries of the pick, as indices into the geometries of the analyser
    g: [usize; 3],
    /// The two parameters of the scale pick of a curve (`DCM2_srg_scale` +32 and +40, `determine_parameters`)
    params: [f64; 2],
}

impl Pick {
    /// A pick of the type `kind` with the geometries `g`. O(1).
    const fn new(kind: u32, g: [usize; 3]) -> Self {
        Self {
            kind,
            g,
            params: [0.0; 2],
        }
    }
}

/// `DCM2_scalably_rigid_geometry_analyser`: the geometries of the analysis (the stack +48), the three picks (+16,
/// +24, +32), and the byte +40 (the picks are made).
pub struct ScalablyRigidAnalyser<'a> {
    /// The geometries without the flag 4, in the sequence of the stack walk
    geometries: Vec<BondGeometry<'a>>,
    /// The resolutions of the manager globals and of the g2 globals
    res: Resolutions,
    /// `DCM2_srg_position` (+16)
    position: Pick,
    /// `DCM2_srg_direction` (+24)
    direction: Pick,
    /// `DCM2_srg_scale` (+32)
    scale: Pick,
    /// The byte +40: `initialise` (0x6127a0) made the three picks
    initialised: bool,
}

impl<'a> ScalablyRigidAnalyser<'a> {
    /// `DCM2_scalably_rigid_geometry_analyser(stack, mg, g2)` (0x612a90) and `initialise(stack)` (0x6127a0). `items`
    /// are the geometries in the sequence of the stack walk, each with the value of its flag 4
    /// (`DCM2_geometry::flag(4)`). `state` is the apply state of the g2 globals during the construction. O(n) in the
    /// geometries, O(n²) for the lines of the scale.
    ///
    /// A geometry of the type 10, 13, or 14, or of a type of the mask 0x5838080, stops the analysis: the byte +40
    /// stays 0, and each transform of the analyser is the identity. Else the geometries without the flag 4 go into the
    /// stack of the analyser, and the position, the direction, and the scale are picked from them.
    ///
    /// # Panics
    ///
    /// As the scale pick (`pick_scale`): for the parameters of a curve.
    pub fn new(items: Vec<(BondGeometry<'a>, bool)>, res: Resolutions, state: ApplyState) -> Self {
        let stops = items.iter().any(|(g, _)| {
            let kind = u32::try_from(g.kind.0).unwrap_or(u32::MAX);
            matches!(kind, 10 | 13 | 14) || (kind <= 26 && (0x0583_8080_u64 >> kind) & 1 != 0)
        });
        let mut analyser = Self {
            geometries: Vec::new(),
            res,
            position: Pick::default(),
            direction: Pick::default(),
            scale: Pick::default(),
            initialised: false,
        };
        if items.is_empty() || stops {
            return analyser;
        }
        analyser.geometries = items
            .into_iter()
            .filter(|(_, flag_4)| !flag_4)
            .map(|(g, _)| g)
            .collect();
        let ctx = analyser.ctx(state);
        analyser.position = analyser.pick_position(&ctx);
        analyser.direction = analyser.pick_direction(&ctx);
        analyser.scale = analyser.pick_scale(&ctx);
        analyser.initialised = true;
        analyser
    }

    /// The view of the apply state `state`. O(1).
    const fn ctx(&self, state: ApplyState) -> ViewContext {
        ViewContext {
            state,
            angular: self.res.angular,
            epsilon: self.res.epsilon,
            renorm: false,
        }
    }

    /// `DCM2_srg_position::initialise(stack)` (0x610ee0): the first point gives the type 1 at once. Else the first
    /// circle, or the first ellipse, spline, parametric, offset type 19, offset of the types 18, 20, and 21, or conic
    /// (in this sequence of preference) gives the type 1. Else a line and the first line that is not parallel to it
    /// (`DCM2_geometries_parallel` with A) give the type 3, and one line the type 2. Else the type 0. O(n).
    fn pick_position(&self, ctx: &ViewContext) -> Pick {
        let gs = &self.geometries;
        let (mut circle, mut ellipse, mut spline, mut parametric, mut conic) = (None, None, None, None, None);
        let (mut offset_19, mut offset) = (None, None);
        let (mut line_1, mut line_2): (Option<usize>, Option<usize>) = (None, None);
        for (i, g) in gs.iter().enumerate() {
            match g.kind.0 {
                0 => return Pick::new(1, [i, 0, 0]),
                1 => match line_1 {
                    None => line_1 = Some(i),
                    Some(a) if line_2.is_none() => {
                        line_2 = (!geometries_parallel(&gs[a], g, self.res.angular, ctx)).then_some(i);
                    }
                    Some(_) => {}
                },
                2 | 12 => {
                    circle.get_or_insert(i);
                }
                3 => {
                    ellipse.get_or_insert(i);
                }
                4 => {
                    parametric.get_or_insert(i);
                }
                5 => {
                    spline.get_or_insert(i);
                }
                6 => {
                    conic.get_or_insert(i);
                }
                18 | 20 | 21 => {
                    offset.get_or_insert(i);
                }
                19 => {
                    offset_19.get_or_insert(i);
                }
                _ => {}
            }
        }
        if let Some(c) = [circle, ellipse, spline, parametric, offset_19, offset, conic]
            .into_iter()
            .flatten()
            .next()
        {
            return Pick::new(1, [c, 0, 0]);
        }
        match (line_1, line_2) {
            (Some(a), None) => Pick::new(2, [a, 0, 0]),
            (Some(a), Some(b)) => Pick::new(3, [a, b, 0]),
            _ => Pick::new(0, [0; 3]),
        }
    }

    /// `DCM2_srg_position::position()` (0x611210) in the view `ctx`. O(1).
    ///
    /// The type 1 gives the value of its geometry (slot 169, `value(true)`). The type 2 projects the origin onto its
    /// line (`DCM2_ln_projected_point`), and the type 3 gives the intersection of its two lines
    /// (`DCM2_lines_intersect`), or the projection of the origin onto the first line for parallel lines. The type 0
    /// gives the origin.
    fn position(&self, ctx: &ViewContext) -> Vec2 {
        let gs = &self.geometries;
        let [a, b, _] = self.position.g;
        match self.position.kind {
            1 => gs[a].value(ctx),
            2 => ln_projected_point(Vec2::ZERO, &gs[a], ctx),
            3 => super::midstar::lines_intersect(&gs[a], &gs[b], ctx)
                .unwrap_or_else(|| ln_projected_point(Vec2::ZERO, &gs[a], ctx)),
            _ => Vec2::ZERO,
        }
    }

    /// `DCM2_srg_direction::initialise(stack)` (0x611580): the first line gives the type 2 at once. Else the first
    /// ellipse, spline, parametric, offset type 19, offset of the types 18, 20, and 21, or conic (in this sequence of
    /// preference) gives the type 2. Else the first point or circle and the first point or circle after it that is not
    /// concentric to it (`DCM2_geometries_concentric` with L) give the type 3. Else the type 1. O(n).
    fn pick_direction(&self, ctx: &ViewContext) -> Pick {
        let gs = &self.geometries;
        let (mut ellipse, mut parametric, mut spline, mut conic) = (None, None, None, None);
        let (mut offset, mut offset_19) = (None, None);
        let (mut first, mut second): (Option<usize>, Option<usize>) = (None, None);
        for (i, g) in gs.iter().enumerate() {
            match g.kind.0 {
                0 | 2 | 12 => match first {
                    None => first = Some(i),
                    Some(a) if second.is_none() => {
                        second = (!geometries_concentric(&gs[a], g, self.res.linear, ctx)).then_some(i);
                    }
                    Some(_) => {}
                },
                1 => return Pick::new(2, [i, 0, 0]),
                3 => {
                    ellipse.get_or_insert(i);
                }
                4 => {
                    parametric.get_or_insert(i);
                }
                5 => {
                    spline.get_or_insert(i);
                }
                6 => {
                    conic.get_or_insert(i);
                }
                18 | 20 | 21 => {
                    offset.get_or_insert(i);
                }
                19 => {
                    offset_19.get_or_insert(i);
                }
                _ => {}
            }
        }
        if let Some(c) = [ellipse, spline, parametric, offset_19, offset, conic]
            .into_iter()
            .flatten()
            .next()
        {
            return Pick::new(2, [c, 0, 0]);
        }
        match (first, second) {
            (Some(a), Some(b)) => Pick::new(3, [a, b, 0]),
            _ => Pick::new(1, [0; 3]),
        }
    }

    /// `DCM2_srg_direction::direction()` (0x611810) in the view `ctx`: `D3U_dir2(v, 0)` (0xb5b430, the unit vector,
    /// or (1, 0) for a length of 1e-20 or less) of v. O(1).
    ///
    /// The type 2 gives the direction of its geometry (slot 172, `direction(true, true)`). The type 3 gives
    /// v2 − v1 of the values of its two geometries (slot 169), unless they are concentric. Else v = (1, 0).
    fn direction(&self, ctx: &ViewContext) -> Vec2 {
        let gs = &self.geometries;
        let [a, b, _] = self.direction.g;
        let v = match self.direction.kind {
            2 => gs[a].direction(ctx),
            3 if !geometries_concentric(&gs[a], &gs[b], self.res.linear, ctx) => {
                let v1 = gs[a].value(ctx);
                let v2 = gs[b].value(ctx);
                v2 - v1
            }
            _ => Vec2::new(1.0, 0.0),
        };
        v.normalised()
    }

    /// The point of slot 61 of the curve `g` at `t` (`parametric_evaluator(t, &P, null, null, null, true,
    /// DCM_PN_DEFAULT, false)`) in the view `ctx`. O(p²) in the degree.
    ///
    /// # Panics
    ///
    /// For a curve that is not a spline: the evaluators of the parametric curves of the application, the conics, and
    /// the offset curves in the analyser have no port.
    fn curve_point(g: &BondGeometry, ctx: &ViewContext, t: f64) -> Vec2 {
        if g.kind.0 != 5 {
            panic!(
                "slot 61 of a curve of the type {} in DCM2_srg_scale (0x611930, 0x6124c0) comes with task B.3",
                g.kind.0
            );
        }
        g.spline_evaluator(ctx, t, true, super::spline_root::PN_DEFAULT).point
    }

    /// `DCM2_srg_scale::determine_parameters(g)` (0x611930) of the curve `g` in the view `ctx`: the two parameters of
    /// the scale (+32 and +40), or `None`. O(p²) in the degree.
    ///
    /// Slot 66 gives the limits (hi, lo) and the flag `limited`. P0 is the point at lo (slot 61). The second
    /// parameter t starts at hi, or at (hi + lo)·0.5 for a curve with no limits. Ten times: with P the point at t, a
    /// distance |P0 − P| of more than L (the linear resolution) gives (lo, t). Else t becomes (t − lo)·0.5 + lo. After
    /// ten tries, `None`.
    ///
    /// # Panics
    ///
    /// As [`Self::curve_point`].
    fn determine_parameters(&self, g: &BondGeometry, ctx: &ViewContext) -> Option<[f64; 2]> {
        let limits = g.spline_limits();
        let p0 = Self::curve_point(g, ctx, limits.lo);
        let mut t = if limits.limited {
            limits.hi
        } else {
            (limits.hi + limits.lo) * 0.5
        };
        for _ in 0..10 {
            let p = Self::curve_point(g, ctx, t);
            if (p0 - p).length() > self.res.linear {
                return Some([limits.lo, t]);
            }
            t = (t - limits.lo) * 0.5 + limits.lo;
        }
        None
    }

    /// `DCM2_srg_scale::initialise(stack)` (0x611a70). O(n) in the geometries, O(n²) in the lines.
    ///
    /// The walk keeps the lines on a stack, the first point (or circle with a radius of L or less), and the first point
    /// or such circle after it that is not concentric to it. A circle with a radius of more than L gives the type 2
    /// at once. Then, in this sequence:
    ///
    /// 1. The first ellipse gives the type 2. A spline, a parametric, an offset type 19, an offset of the types 18,
    ///    20, and 21, or a conic gives the type 2 if `determine_parameters` (0x611930) finds two parameters.
    /// 2. Two points give the type 3. No line gives the type 1, as does one line with no point.
    /// 3. A point and the first line from the top of the stack whose distance to the point is L or more give the
    ///    type 4. With one line, the type 1.
    /// 4. Two lines from the top of the stack that are parallel (with A) and not identical give the type 5.
    /// 5. With three lines or more, the walk of the decompiled lines 233 thru 345 looks for three lines with two
    ///    distinct intersections (type 6). Else the type 1.
    ///
    /// # Panics
    ///
    /// As [`Self::determine_parameters`].
    fn pick_scale(&self, ctx: &ViewContext) -> Pick {
        let gs = &self.geometries;
        let linear = self.res.linear;
        let mut lines: Vec<usize> = Vec::new();
        let (mut first, mut second): (Option<usize>, Option<usize>) = (None, None);
        let (mut ellipse, mut spline, mut parametric, mut conic) = (None, None, None, None);
        let (mut offset, mut offset_19) = (None, None);
        for (i, g) in gs.iter().enumerate() {
            let point = match g.kind.0 {
                0 => true,
                1 => {
                    lines.push(i);
                    false
                }
                2 | 12 => {
                    if g.radius(ctx) > linear {
                        return Pick::new(2, [i, 0, 0]);
                    }
                    true
                }
                3 => {
                    ellipse.get_or_insert(i);
                    false
                }
                4 => {
                    parametric.get_or_insert(i);
                    false
                }
                5 => {
                    spline.get_or_insert(i);
                    false
                }
                6 => {
                    conic.get_or_insert(i);
                    false
                }
                18 | 20 | 21 => {
                    offset.get_or_insert(i);
                    false
                }
                19 => {
                    offset_19.get_or_insert(i);
                    false
                }
                _ => false,
            };
            if point {
                match first {
                    None => first = Some(i),
                    Some(a) if second.is_none() => {
                        second = (!geometries_concentric(&gs[a], g, linear, ctx)).then_some(i);
                    }
                    Some(_) => {}
                }
            }
        }
        if let Some(e) = ellipse {
            return Pick::new(2, [e, 0, 0]);
        }
        for c in [spline, parametric, offset_19, offset, conic].into_iter().flatten() {
            if let Some(params) = self.determine_parameters(&gs[c], ctx) {
                return Pick {
                    params,
                    ..Pick::new(2, [c, 0, 0])
                };
            }
        }
        if let (Some(a), Some(b)) = (first, second) {
            return Pick::new(3, [a, b, 0]);
        }
        // The stack walk of the lines: from the top, the line that the walk pushed last.
        let walk: Vec<usize> = lines.iter().rev().copied().collect();
        let count = walk.len();
        if count == 0 || (count == 1 && first.is_none()) {
            return Pick::new(1, [0; 3]);
        }
        if let Some(a) = first {
            let p = gs[a].value(ctx);
            for &line in &walk {
                let distance = crate::measure::geometries::gm_distance_to_point(p, &gs[line], ctx);
                if branch::jbe(linear, distance) {
                    return Pick::new(4, [a, line, 0]);
                }
            }
            if count <= 1 {
                return Pick::new(1, [0; 3]);
            }
        }
        let mut base = None;
        for &line in &walk {
            match base {
                None => base = Some(line),
                Some(a) => {
                    if geometries_parallel(&gs[a], &gs[line], self.res.angular, ctx)
                        && !identical(&gs[a], &gs[line], linear, self.res.angular, ctx)
                    {
                        return Pick::new(5, [a, line, 0]);
                    }
                }
            }
        }
        if count <= 2 {
            return Pick::new(1, [0; 3]);
        }
        self.pick_three_lines(&walk, ctx)
    }

    /// The walk of three lines of `DCM2_srg_scale::initialise` (0x611a70, the decompiled lines 233 thru 345, from
    /// LABEL_66). `walk` holds the lines from the top of the stack. O(n) in the lines.
    ///
    /// a is the first line. The walk keeps b, the first later line that is not identical to a, and the flag that b is
    /// parallel to a. Each later line c:
    ///
    /// - The intersections x1 of a and b and x2 of a and c must exist, and Lg must not be more than |x1 − x2|.
    /// - With b not parallel to a: c must not be identical to a or to b. Then the type 6 with (b, a, c) if a and c are
    ///   parallel, else with (a, b, c).
    /// - With b parallel to a: c parallel to a is passed over, and the flag stays. Else c not parallel to b gives the
    ///   type 6 with (c, a, b).
    ///
    /// The walk gives the type 1 if no line c fits.
    fn pick_three_lines(&self, walk: &[usize], ctx: &ViewContext) -> Pick {
        let gs = &self.geometries;
        let (linear, angular, accuracy) = (self.res.linear, self.res.angular, self.res.accuracy);
        let a = walk[0];
        let mut b: Option<usize> = None;
        let mut parallel_b = false;
        for &c in &walk[1..] {
            let Some(b_line) = b else {
                if !identical(&gs[a], &gs[c], linear, angular, ctx) {
                    parallel_b = geometries_parallel(&gs[a], &gs[c], angular, ctx);
                    b = Some(c);
                }
                continue;
            };
            let Some(x1) = super::midstar::lines_intersect(&gs[a], &gs[b_line], ctx) else {
                continue;
            };
            let Some(x2) = super::midstar::lines_intersect(&gs[a], &gs[c], ctx) else {
                continue;
            };
            if accuracy > (x1 - x2).length() {
                continue;
            }
            if parallel_b {
                parallel_b = geometries_parallel(&gs[a], &gs[c], angular, ctx);
                if !parallel_b {
                    parallel_b = geometries_parallel(&gs[b_line], &gs[c], angular, ctx);
                    if !parallel_b {
                        return Pick::new(6, [c, a, b_line]);
                    }
                }
                continue;
            }
            if identical(&gs[a], &gs[c], linear, angular, ctx) || identical(&gs[b_line], &gs[c], linear, angular, ctx) {
                continue;
            }
            return if geometries_parallel(&gs[a], &gs[c], angular, ctx) {
                Pick::new(6, [b_line, a, c])
            } else {
                Pick::new(6, [a, b_line, c])
            };
        }
        Pick::new(1, [0; 3])
    }

    /// `DCM2_srg_scale::scale()` (0x6124c0) in the view `ctx`. O(1).
    ///
    /// - The type 2: the radius of a circle (slot 54), `(minor + major)·0.5` of an ellipse, or for a curve |P2 − P1|
    ///   of the points (slot 61) at the two parameters of `determine_parameters`.
    /// - The type 3: |v1 − v2| of the values of the two geometries (the second read first).
    /// - The type 4: `DCM2_gm_distance_to_point` of the value of the first geometry to the line.
    /// - The type 5: `DCM2_distance_between_lines`, or 0.0 for lines that are not parallel.
    /// - The type 6: |x1 − x2| of the intersections of the first line with the second and with the third, or 0.0.
    ///
    /// # Panics
    ///
    /// As [`Self::curve_point`].
    fn scale(&self, ctx: &ViewContext) -> f64 {
        let gs = &self.geometries;
        let [a, b, c] = self.scale.g;
        match self.scale.kind {
            2 => match gs[a].kind.0 {
                2 | 12 => gs[a].radius(ctx),
                3 => {
                    let major = gs[a].ellipse_major_radius(ctx, true);
                    (gs[a].ellipse_minor_radius(ctx, true) + major) * 0.5
                }
                4..=6 | 18..=21 => {
                    // The point at +32, then the point at +40, and |P2 − P1|.
                    let [t1, t2] = self.scale.params;
                    let p1 = Self::curve_point(&gs[a], ctx, t1);
                    let p2 = Self::curve_point(&gs[a], ctx, t2);
                    (p2 - p1).length()
                }
                _ => 0.0,
            },
            3 => {
                let v2 = gs[b].value(ctx);
                let v1 = gs[a].value(ctx);
                (v1 - v2).length()
            }
            4 => crate::measure::geometries::gm_distance_to_point(gs[a].value(ctx), &gs[b], ctx),
            5 => distance_between_lines(&gs[a], &gs[b], self.res.angular, ctx).unwrap_or(0.0),
            6 => {
                let x1 = super::midstar::lines_intersect(&gs[a], &gs[b], ctx);
                let x2 = super::midstar::lines_intersect(&gs[a], &gs[c], ctx);
                match (x1, x2) {
                    (Some(x1), Some(x2)) => (x1 - x2).length(),
                    _ => 0.0,
                }
            }
            _ => 0.0,
        }
    }

    /// `calculate_scalably_rigid_transform(id, &T, null, null, null)` (0x613690): `(true, T)` if T moves each geometry
    /// from the first apply state of the slot `id` to the second, else `(false, identity)`. O(n) in the geometries.
    ///
    /// The states: the slot 0 goes from 3 to 4, the slot 1 from 0 to 3, the slot 2 from 3 to 5, and the slot 3 from 3
    /// to 7. A larger slot reads the state 0 two times. In each state the analyser reads the position p, the direction
    /// d (with a direction type of more than 1), and the scale s (with a scale type of more than 1). A scale less than
    /// Lg in magnitude (`comisd` with `ja`) gives `(false, identity)` at once. Then T is the translation p2 − p1, then
    /// `then_rotate(p2, d2 × d1, d2 · d1, L, A, E)` (0xb199c0), then `then_scale(p2, s2 / s1)` (0xb18650). Last, T must
    /// satisfy each geometry (`satisfies`). Without the picks, the result is `(false, identity)`.
    ///
    /// # Panics
    ///
    /// As `scale`: for the scale of a curve.
    #[must_use]
    pub fn calculate(&self, id: usize) -> (bool, Transform2d) {
        let (ok, t, _) = self.calculate_with_scale_flag(id);
        (ok, t)
    }

    /// `calculate_scalably_rigid_transform(id, &T, null, null, &scaled)` (0x613690): [`Self::calculate`] and the
    /// flag `scaled` of the output (the decompiled lines 197 thru 217). O(n) in the geometries.
    ///
    /// The flag is `false` for a failure and for a scale type of 1 or less. Else it is `true` if the scale object of
    /// T has a kind other than 0 and is not the identity to A (slot 17, `v_am_i_identity(A)`).
    ///
    /// # Panics
    ///
    /// As [`Self::calculate`].
    #[must_use]
    pub fn calculate_with_scale_flag(&self, id: usize) -> (bool, Transform2d, bool) {
        let (ok, t) = self.calculate_transform(id);
        let scaled = ok && self.scale.kind > 1 && t.scale.kind() != 0 && !t.scale.is_identity(self.res.angular);
        (ok, t, scaled)
    }

    /// The body of [`Self::calculate`]. O(n) in the geometries.
    fn calculate_transform(&self, id: usize) -> (bool, Transform2d) {
        let mut identity = Transform2d::IDENTITY;
        identity.set_identity();
        if !self.initialised {
            return (false, identity);
        }
        let first = match id {
            1 => 0,
            0 | 2 | 3 => 3,
            _ => 0,
        };
        let second = match id {
            0 => 4,
            1 => 3,
            2 => 5,
            3 => 7,
            _ => first,
        };
        let read = |state: i32| -> Option<(Vec2, Vec2, f64)> {
            let ctx = self.ctx(ApplyState(state));
            let p = self.position(&ctx);
            let d = if self.direction.kind > 1 {
                self.direction(&ctx)
            } else {
                Vec2::ZERO
            };
            let s = if self.scale.kind > 1 {
                let s = self.scale(&ctx);
                if self.res.accuracy > s.abs() {
                    return None;
                }
                s
            } else {
                0.0
            };
            Some((p, d, s))
        };
        let Some((p1, d1, s1)) = read(first) else {
            return (false, identity);
        };
        let Some((p2, d2, s2)) = read(second) else {
            return (false, identity);
        };
        let mut t = Transform2d::IDENTITY;
        t.set_identity();
        t.set_translation(p2 - p1);
        if self.direction.kind > 1 {
            let u = d2.cross(d1);
            let v = d2.dot(d1);
            t.then_rotate_composed(p2, u, v, self.res.linear, self.res.angular, self.res.epsilon);
        }
        if self.scale.kind > 1 {
            t.then_scale_about(p2, s2 / s1);
        }
        if self.satisfies(id, &t) {
            (true, t)
        } else {
            (false, identity)
        }
    }

    /// `do_all_geometries_satisfy_transform(id, T)` (0x612b10): `true` if T and the transform slot `id` of each
    /// geometry move it to the same place, in the apply state of the slot (`CSWTCH_262`: 3, 0, 3, 3). O(n).
    ///
    /// With Ta the slot `id` of a geometry, `tol_l` = `scaled_accuracy(T, E, L)` and `tol_a` = `scaled_accuracy(T, E,
    /// A)` ([`scaled_accuracy`]), and each apply with E:
    ///
    /// - A point p (slot 50): |Ta(p) − T(p)| ≤ `tol_l`.
    /// - A line with the base point q (slot 51) and the direction d (slot 52): the turned directions da and db must
    ///   be within `tol_a`, and |(Ta(q) − T(q)) × (da + db)·0.5| ≤ `tol_l`.
    /// - A circle with the centre c and the radius r: |Ta(c) − T(c)| ≤ `tol_l`, and the radii r + o1 (times the
    ///   isotropic factor of a scale) within `tol_l`.
    /// - An ellipse: the centres and the two radii as for a circle (o1 for the major, o2 for the minor radius), and
    ///   the turned directions within `tol_a`.
    /// - A parametric, a spline, or an offset curve (the types 4, 5, and 18 thru 21): with Ta⁻¹ =
    ///   `pow(Ta, -1, L, A, E, Lg)` (0xb1ac90, which is `set_inverse(Ta, E)`) and M = `right_multiply(T, Ta⁻¹, A, E)`
    ///   (0xb1ab30, T ∘ Ta⁻¹), M must be the identity to A and L (`am_i_identity(L, A, E, Lg, false)`, 0xb1a010).
    /// - The other types pass.
    ///
    /// Each test fails with `comisd` and `ja`, thus a NaN passes, except the point and the line distances (`jbe`).
    fn satisfies(&self, id: usize, t: &Transform2d) -> bool {
        let state = TEST_STATES.get(id).copied().unwrap_or(0);
        let ctx = self.ctx(ApplyState(state));
        let e = self.res.epsilon;
        let tol_l = scaled_accuracy(t, e, self.res.linear);
        let tol_a = scaled_accuracy(t, e, self.res.angular);
        let turn = |tr: &Transform2d, d: Vec2| Vec2::new((d.y * tr.s) + (d.x * tr.c), (d.y * tr.c) + (d.x * (-tr.s)));
        let radius = |tr: &Transform2d, r: f64, offset: f64| {
            let r = r + offset;
            if tr.scale.kind() != 0 {
                tr.scale.iso_scale() * r
            } else {
                r
            }
        };
        for g in &self.geometries {
            let ta = g.slots.slots[id];
            let pass = match g.kind.0 {
                0 => {
                    let p = g.value(&ctx);
                    let a = ta.apply_with_tolerance(p, e);
                    let b = t.apply_with_tolerance(p, e);
                    branch::jbe((a - b).length(), tol_l)
                }
                1 => {
                    let q = g.line_base_point(&ctx);
                    let d = g.line_direction(&ctx, true, true);
                    let a = ta.apply_with_tolerance(q, e);
                    let b = t.apply_with_tolerance(q, e);
                    let (da, db) = (turn(&ta, d), turn(t, d));
                    branch::jbe((da - db).length(), tol_a) && {
                        let m = (da + db) * 0.5;
                        branch::jbe((a - b).cross(m).abs(), tol_l)
                    }
                }
                2 | 12 => {
                    let c = g.value(&ctx);
                    let r = g.radius(&ctx);
                    let a = ta.apply_with_tolerance(c, e);
                    let b = t.apply_with_tolerance(c, e);
                    let (ra, rb) = (radius(&ta, r, ta.offset_1), radius(t, r, t.offset_1));
                    !((a - b).length() > tol_l || (ra - rb).abs() > tol_l)
                }
                3 => {
                    let c = g.ellipse_centre(&ctx, true);
                    let d = g.ellipse_direction(&ctx, true, true);
                    let major = g.ellipse_major_radius(&ctx, true);
                    let minor = g.ellipse_minor_radius(&ctx, true);
                    let a = ta.apply_with_tolerance(c, e);
                    let b = t.apply_with_tolerance(c, e);
                    let (da, db) = (turn(&ta, d), turn(t, d));
                    let (major_a, major_b) = (radius(&ta, major, ta.offset_1), radius(t, major, t.offset_1));
                    let (minor_a, minor_b) = (radius(&ta, minor, ta.offset_2), radius(t, minor, t.offset_2));
                    !((a - b).length() > tol_l
                        || (da - db).length() > tol_a
                        || (major_a - major_b).abs() > tol_l
                        || (minor_a - minor_b).abs() > tol_l)
                }
                4 | 5 | 18..=21 => {
                    // `pow(Ta, -1, L, A, E, Lg)` is `set_inverse(Ta, E)`, then `right_multiply(T, Ta⁻¹, A, E)` and
                    // `am_i_identity(L, A, E, Lg, false)`, which tests with A and L.
                    let mut m = Transform2d::IDENTITY;
                    m.set_inverse(&ta, e);
                    t.compose_onto(&mut m, self.res.angular, e, false);
                    m.am_i_identity(self.res.angular, self.res.linear)
                }
                _ => true,
            };
            if !pass {
                return false;
            }
        }
        true
    }
}

/// `DCM2_transform_2d::scaled_accuracy(E, tol)` (0xb1a6b0): `tol` for a scale of the kind 0. Else
/// `DCM2_scale_trf_base::expected_accuracy(E, tol)` (0xb14ed0): with λ the isotropic factor (kind 1) or the larger
/// factor (kind 2, `fmax`), x = (log10(E) + 1.0) + log10(λ). The result is 10^x if x > log10(tol), else `tol`. O(1).
#[must_use]
pub fn scaled_accuracy(t: &Transform2d, epsilon: f64, tol: f64) -> f64 {
    let lambda = match t.scale {
        Scale::Identity => return tol,
        Scale::Iso(lambda) => lambda,
        Scale::Orth { lambda1, lambda2, .. } => lambda1.max(lambda2),
    };
    let x = (d3u::maths::log10(epsilon) + 1.0) + d3u::maths::log10(lambda);
    if x > d3u::maths::log10(tol) {
        d3u::maths::pow(10.0, x)
    } else {
        tol
    }
}

/// `DCM2_distance_between_lines(a1, a2, &d)` (0x5c01e0) of two lines: `None` if A > |u1 × u2| is not true (`comisd`
/// with `jbe` at 0x5c028a), thus for lines that are not parallel, else |b × m| with b = q1 − q2 of the base points
/// and m = (d1 + d2)·0.5 of the unit directions (slot 52), or (d1 − d2)·0.5 if A is more than |m| (`jbe` at
/// 0x5c038b). Each pair of reads has `g2` first. O(1).
#[must_use]
pub fn distance_between_lines(g1: &BondGeometry, g2: &BondGeometry, angular: f64, ctx: &ViewContext) -> Option<f64> {
    let u2 = g2.direction(ctx);
    let u1 = g1.direction(ctx);
    if branch::jbe(angular, u1.cross(u2).abs()) {
        return None;
    }
    let q = g2.line_base_point(ctx);
    let b = g1.line_base_point(ctx) - q;
    let d2 = g2.line_direction(ctx, true, true);
    let d1 = g1.line_direction(ctx, true, true);
    let mut m = (d1 + d2) * 0.5;
    if !branch::jbe(angular, m.length()) {
        let d2 = g2.line_direction(ctx, true, true);
        let d1 = g1.line_direction(ctx, true, true);
        m = (d1 - d2) * 0.5;
    }
    Some(b.cross(m).abs())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::GeometryKind;

    /// The resolutions of the tests.
    const RES: Resolutions = Resolutions {
        linear: 1.0e-8,
        angular: 1.0e-11,
        epsilon: 1.0e-14,
        accuracy: 1.0e-8,
    };

    /// A point at (x, y) whose slot 1 moves it by `d`.
    fn point(x: f64, y: f64, d: Vec2) -> (BondGeometry<'static>, bool) {
        let mut g = BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(x, y),
            },
        );
        g.slots.slots[1].set_translation(d);
        (g, false)
    }

    /// Two points that slot 1 moves by the same vector give the translation for the slot 1.
    #[test]
    fn two_points_moved_by_a_translation_give_the_translation() {
        let d = Vec2::new(0.5, -2.0);
        let analyser = ScalablyRigidAnalyser::new(vec![point(0.0, 0.0, d), point(3.0, 4.0, d)], RES, ApplyState(0));
        let (ok, t) = analyser.calculate(1);
        assert!(ok);
        assert_eq!(t.translation(), d);
        assert_eq!(t.scale.kind(), 0);
    }

    /// Two points that slot 1 moves by different vectors (not a rigid motion with a scale about the first point of
    /// the same angle) fail, and the result is the identity.
    #[test]
    fn points_that_do_not_move_rigidly_fail() {
        let analyser = ScalablyRigidAnalyser::new(
            vec![
                point(0.0, 0.0, Vec2::ZERO),
                point(1.0, 0.0, Vec2::ZERO),
                point(0.0, 1.0, Vec2::new(0.25, 0.0)),
            ],
            RES,
            ApplyState(0),
        );
        let (ok, t) = analyser.calculate(1);
        assert!(!ok);
        assert_eq!(t, Transform2d::IDENTITY);
    }

    /// Two points whose distance doubles give a transform with a scale: the output flag `scaled` of
    /// `calculate_scalably_rigid_transform` is set. A translation gives no flag.
    #[test]
    fn the_scaled_flag_tells_a_scale_from_a_rigid_motion() {
        let analyser = ScalablyRigidAnalyser::new(
            vec![point(0.0, 0.0, Vec2::ZERO), point(3.0, 4.0, Vec2::new(3.0, 4.0))],
            RES,
            ApplyState(0),
        );
        let (ok, t, scaled) = analyser.calculate_with_scale_flag(1);
        assert!(ok && scaled);
        assert_eq!(t.scale, Scale::Iso(2.0));
        let d = Vec2::new(0.5, -2.0);
        let analyser = ScalablyRigidAnalyser::new(vec![point(0.0, 0.0, d), point(3.0, 4.0, d)], RES, ApplyState(0));
        assert!(!analyser.calculate_with_scale_flag(1).2);
    }

    /// A geometry with the flag 4 does not go into the analysis.
    #[test]
    fn a_geometry_with_the_flag_4_does_not_count() {
        let d = Vec2::new(1.0, 1.0);
        let (bad, _) = point(5.0, 5.0, Vec2::new(9.0, 0.0));
        let analyser = ScalablyRigidAnalyser::new(
            vec![point(0.0, 0.0, d), (bad, true), point(2.0, 0.0, d)],
            RES,
            ApplyState(0),
        );
        assert!(analyser.calculate(1).0);
    }

    /// The accuracy of a transform with an isotropic scale grows with the scale: 10^(log10(E) + 1 + log10(λ)).
    #[test]
    fn scaled_accuracy_of_a_scale_grows_with_the_scale() {
        let mut t = Transform2d::IDENTITY;
        t.set_identity();
        assert_eq!(scaled_accuracy(&t, 1.0e-14, 1.0e-8).to_bits(), 1.0e-8_f64.to_bits());
        t.then_scale_about(Vec2::ZERO, 1.0e7);
        let expected = d3u::maths::pow(10.0, (d3u::maths::log10(1.0e-14) + 1.0) + d3u::maths::log10(1.0e7));
        assert_eq!(scaled_accuracy(&t, 1.0e-14, 1.0e-8).to_bits(), expected.to_bits());
    }
}
