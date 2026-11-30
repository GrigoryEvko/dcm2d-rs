//! The directions and centres of a translation: `DCM2_find_trans_dir` (0x429cf0), `DCM2_find_jiggled_centre`
//! (0x429fa0), and the search of a support that agrees with the jiggle of the geometry:
//! `DCM2_find_matching_trans_dir` (0x41fd00), `DCM2_find_matching_trans_centre` (0x41e0a0), and
//! `DCM2_find_matching_inst_dir` (0x41e5f0).
//!
//! The jiggled compute leaves a second position of each free geometry in the jiggled state (5 or 6). The difference
//! to the position of the normal state (0 or 4) is the direction of the translation. A support whose direction is
//! parallel or perpendicular to it, or whose centre keeps the distance to the geometry, gives the information of the
//! result.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::GNode;

/// The option `FCACHEING`.
const CACHEING: i32 = 10000;

/// The limit of `D3U_vec2::normalised` (0xb5f7f0). The decompiler writes 9.999999999999999e-21, which is the double
/// 1e-20.
const NORMALISED_LIMIT: f64 = 1.0e-20;

/// The result of [`System::find_trans_dir`]: the jiggle of a geometry.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(super) struct TransDir {
    /// The direction is not zero: its length is the linear resolution or more
    pub found: bool,
    /// The direction of the translation (`*a3`)
    pub direction: Vec2,
    /// The positions in the normal state (`*a4`) and in the jiggled state (`*a5`). A line writes null pointers.
    pub positions: Option<(Vec2, Vec2)>,
}

/// `D3U_vec2::normalised()` (0xb5f7f0): the vector divided by its length ([`Vec2::length`]). A zero larger coordinate,
/// or a length of [`NORMALISED_LIMIT`] or less, gives (1, 0). A NaN length divides. O(1).
pub(super) fn normalised(v: Vec2) -> Vec2 {
    let len = v.length();
    if len <= NORMALISED_LIMIT {
        return Vec2::new(1.0, 0.0);
    }
    Vec2::new(v.x / len, v.y / len)
}

/// `D3U_vec2(y, −x)` (`D3U_vec2::operator!`, 0xb5f1e0): the direction perpendicular to `v`. O(1).
pub(super) fn perpendicular(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// `DCM2_parallel_or_perp(a1, a2, out, angular, relative, a6, a7)` (0x41ed70): the direction `a2`, or its
/// perpendicular, if it agrees with the direction `a1`. O(1).
///
/// With the unit vectors u of `a1` and v of `a2` (`D3U_vec2::normalised`), `×` the cross product (`operator*`), and `·`
/// the scalar product (`operator%`):
///
/// 1. `angular > |u × v|`: v.
/// 2. With no positions: `angular > |u · v|` gives the perpendicular w = (v.y, −v.x).
/// 3. With the positions `a6` and `a7`: if `10·angular > |u × v|` and `100·relative > |(a6 − a7) × v|`, v. Else
///    `angular > |u · v|` gives w, and `10·angular > |u × w|` with `100·relative > |(a6 − a7) × w|` also gives w.
fn parallel_or_perp(a1: Vec2, a2: Vec2, angular: f64, relative: f64, positions: Option<(Vec2, Vec2)>) -> Option<Vec2> {
    let u = normalised(a1);
    let v = normalised(a2);
    if angular > u.cross(v).abs() {
        return Some(v);
    }
    let w = perpendicular(v);
    let Some((a6, a7)) = positions else {
        return (angular > u.dot(v).abs()).then_some(w);
    };
    if angular * 10.0 > u.cross(v).abs() && relative * 100.0 > (a6 - a7).cross(v).abs() {
        return Some(v);
    }
    if angular > u.dot(v).abs() {
        return Some(w);
    }
    (angular * 10.0 > u.cross(w).abs() && relative * 100.0 > (a6 - a7).cross(w).abs()).then_some(w)
}

impl<F: Application> System<F> {
    /// `DCM2_at_normal_dof(g2, globals)` (0x429c30): the state 4 with the option 10000 (`FCACHEING`) on and the
    /// cache status 4 (g2 globals +108), else 0. The manager globals +344 is null in the port. O(1).
    pub(super) fn at_normal_dof(&self) -> ApplyState {
        ApplyState(
            if self.globals.options.flag(CACHEING) && self.globals.cache_status == 4 {
                4
            } else {
                0
            },
        )
    }

    /// `DCM2_at_jiggled_dof(g2, globals)` (0x429c90): with the option 10000 on, the state 5 for the cache status 4,
    /// else 6. With the option off, 6. O(1).
    pub(super) fn at_jiggled_dof(&self) -> ApplyState {
        ApplyState(
            if self.globals.options.flag(CACHEING) && self.globals.cache_status == 4 {
                5
            } else {
                6
            },
        )
    }

    /// Slot 169 (`value(true)`, the byte 1352) of the geometry of `g` in the apply state `state`: the position of a
    /// point, the centre of a circle or an ellipse. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`crate::construct::geometry::BondGeometry::value`].
    pub(super) fn dof_value(&self, g: Id<GNode>, state: ApplyState) -> Vec2 {
        let mut view = self.bond_globals().view;
        view.state = state;
        self.bond_geometry(g).value(&view)
    }

    /// `DCM2_find_trans_dir(geometry, centre, &dir, &normal, &jiggled)` (0x429cf0) of the geometry of `g`. O(1).
    ///
    /// A line gives no positions, and its direction is [`Self::find_line_trans_dir`] of `centre`. Each other type
    /// reads the position (slot 169) in the normal state and in the jiggled state, and the direction is
    /// `jiggled − normal`. The result is `found` if `|length| >= L`, with L the linear resolution of the manager
    /// globals (+88).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::find_line_trans_dir`].
    pub(super) fn find_trans_dir(&self, g: Id<GNode>, centre: Vec2) -> TransDir {
        let (direction, positions) = if self.geometry(g).kind == GeometryKind::LINE {
            (self.find_line_trans_dir(g, centre), None)
        } else {
            let normal = self.dof_value(g, self.at_normal_dof());
            let jiggled = self.dof_value(g, self.at_jiggled_dof());
            (jiggled - normal, Some((normal, jiggled)))
        };
        TransDir {
            found: direction.length().abs() >= self.globals.resolutions.linear,
            direction,
            positions,
        }
    }

    /// `DCM2_find_jiggled_centre(geometry)` (0x429fa0): slot 169 in the jiggled state for the types 0 thru 3 and 12
    /// (an unsigned compare), else (0, 0). O(1).
    pub(super) fn find_jiggled_centre(&self, g: Id<GNode>) -> Vec2 {
        let kind = self.geometry(g).kind.0;
        if matches!(u32::try_from(kind), Ok(0..=3 | 12)) {
            self.dof_value(g, self.at_jiggled_dof())
        } else {
            Vec2::ZERO
        }
    }

    /// `DCM2_find_matching_trans_dir(dir, singles, fulls, angles, out, normal, jiggled)` (0x41fd00). O(s).
    ///
    /// 1. `DCM2_find_single_support_relationship(dir, singles, out, normal, jiggled)` (0x41f2e0): for each support
    ///    from the head, a line or an ellipse (the type with bit 1 clear is 1) gives its direction (slot 172,
    ///    `direction(true, true)`) to [`parallel_or_perp`] with the angular resolution (+96) and the tolerance
    ///    (+104) of its manager globals. Then `DCM2_match_parametric_directions` (0x41f150), which gives `false` for
    ///    a geometry that is not an alias parametric. The first match gives the result.
    /// 2. With pairwise full supports: `DCM2_find_pairwise_bisector_supports_relationship` (0x41f3b0) and
    ///    `DCM2_find_full_pairwise_line_from_two_points_supports_relationship` (0x41f930), which need two lines or
    ///    ellipses, or two points. Else the bisector of the angle supports. Refer to
    ///    [`Self::guard_bisector_supports`].
    ///
    /// # Panics
    ///
    /// For a parametric support (task B.3), and for two lines or ellipses in the pairwise supports and two points in
    /// the full supports (the equivalence finders, task T.4).
    pub(super) fn find_matching_trans_dir(
        &self,
        trans: &TransDir,
        singles: &[Id<GNode>],
        fulls: &[Id<GNode>],
        angles: &[Id<GNode>],
    ) -> Option<Vec2> {
        let r = &self.globals.resolutions;
        let view = self.bond_globals().view;
        for &s in singles {
            if self.geometry(s).kind.0 & !2 == 1 {
                let direction = self.bond_geometry(s).direction(&view);
                if let Some(out) = parallel_or_perp(trans.direction, direction, r.angular, r.relative, trans.positions)
                {
                    return Some(out);
                }
            }
            assert!(
                !self.an_alias_parametric(s),
                "DCM2_match_parametric_directions (0x41f150) of a parametric support comes with task B.3"
            );
        }
        if fulls.is_empty() {
            self.guard_bisector_supports(angles);
            return None;
        }
        self.guard_bisector_supports(fulls);
        let points = fulls
            .iter()
            .filter(|&&s| self.geometry(s).kind == GeometryKind::POINT)
            .count();
        assert!(
            points < 2,
            "DCM2_find_full_pairwise_line_from_two_points_supports_relationship (0x41f930) of two point supports \
             (DCM2_dof_pp_dir_finder) comes with task T.4"
        );
        None
    }

    /// `DCM2_find_pairwise_bisector_supports_relationship(dir, list, …)` (0x41f3b0): the originals (slot 62) of the
    /// list that are lines or ellipses go into a `DCM2_dof_bisector_lines_finder`. No such original gives `false`.
    /// One gives `false`, because `stack_lines_ellipses` (`DCM2_equivalence_finder::stack_equivalent`, 0x48b320)
    /// does not give the geometry of the query. O(s).
    ///
    /// The same holds for one point in `DCM2_find_full_pairwise_line_from_two_points_supports_relationship`
    /// (`DCM2_dof_pp_dir_finder::stack_points`).
    ///
    /// # Panics
    ///
    /// For two lines or ellipses: the equivalences and `DCM2_bisector_line` come with task T.4.
    fn guard_bisector_supports(&self, list: &[Id<GNode>]) {
        let curves = list
            .iter()
            .filter(|&&s| self.geometry(self.split_original(s)).kind.0 & !2 == 1)
            .count();
        assert!(
            curves < 2,
            "DCM2_find_pairwise_bisector_supports_relationship (0x41f3b0) of two line or ellipse supports comes with \
             task T.4"
        );
    }

    /// The type test of `DCM2_find_matching_trans_centre` (0x41e0a0) and `DCM2_find_matching_inst_dir` (0x41e5f0):
    /// the types 0, 2, 3, and 12 have a centre. O(1).
    fn has_dof_centre(&self, g: Id<GNode>) -> bool {
        matches!(self.geometry(g).kind.0, 0 | 2 | 3 | 12)
    }

    /// `DCM2_find_matching_trans_centre(g, singles, &centre)` (0x41e0a0): the centre of a support that keeps its
    /// distance to `g` in the jiggle. O(s).
    ///
    /// The positions (slot 169) of `g` in the normal state (p0) and the jiggled state (p1), and of each support with a
    /// centre (c0 and c1), give with `t = 10·A` (A the linear accuracy, g2 globals +88), `a = c1 − c0`, `b = p1 − p0`,
    /// and `e = p0 − c0`: a support with `t <= |c0 − p0|` and `(2|e| + 6|b| + 6|a|)·t > |k|`, with
    /// `k = b·b + a·a + 2e·b − 2e·a − 2b·a`, is a match. The first match gives its c0. A later match replaces it,
    /// unless `L <= |centre − c0|` (L the linear resolution) and the |k| of the kept match is not more than its |k|.
    /// A geometry with no centre gives `None`.
    pub(super) fn find_matching_trans_centre(&self, g: Id<GNode>, singles: &[Id<GNode>]) -> Option<Vec2> {
        if !self.has_dof_centre(g) {
            return None;
        }
        let (normal, jiggled) = (self.at_normal_dof(), self.at_jiggled_dof());
        let p0 = self.dof_value(g, normal);
        let p1 = self.dof_value(g, jiggled);
        let mut best: Option<(Vec2, f64)> = None;
        for &s in singles {
            if !self.has_dof_centre(s) {
                continue;
            }
            let c0 = self.dof_value(s, normal);
            let c1 = self.dof_value(s, jiggled);
            let t = 10.0 * self.globals.linear_accuracy;
            // `comisd t, |c0 − p0|` with `ja`: a NaN does not skip.
            if t > (c0 - p0).length().abs() {
                continue;
            }
            let a = c1 - c0;
            let b = p1 - p0;
            let e = p0 - c0;
            let k = b.dot(b) + a.dot(a) + (e * 2.0).dot(b) - (e * 2.0).dot(a) - (b * 2.0).dot(a);
            let six = b.length() * 6.0 + a.length() * 6.0;
            let el = e.length();
            let k = k.abs();
            // `comisd (2|e| + six)·t, |k|` with `jbe`: a NaN skips.
            if jbe((el + el + six) * t, k) {
                continue;
            }
            // `setnbe` of `comisd L, |centre − c0|`, then `ja` of `comisd kept, |k|`: a NaN keeps the match.
            let keep = best.is_some_and(|(centre, kept)| {
                jbe(self.globals.resolutions.linear, (centre - c0).length()) && jbe(kept, k)
            });
            if !keep {
                best = Some((c0, k));
            }
        }
        best.map(|(centre, _)| centre)
    }

    /// `DCM2_find_matching_inst_dir(g, singles, &dir)` (0x41e5f0): the instant direction of a parametric support.
    /// The positions of `g` in the two states are read first (slot 169). A support that is not an alias parametric
    /// (`DCM2_geom_is_parametric_curve`) is skipped. A geometry with no centre gives `None`. O(s).
    ///
    /// # Panics
    ///
    /// For a parametric support (task B.3).
    pub(super) fn find_matching_inst_dir(&self, g: Id<GNode>, singles: &[Id<GNode>]) -> Option<Vec2> {
        if !self.has_dof_centre(g) {
            return None;
        }
        let _ = self.dof_value(g, self.at_normal_dof());
        let _ = self.dof_value(g, self.at_jiggled_dof());
        assert!(
            singles.iter().all(|&s| !self.an_alias_parametric(s)),
            "DCM2_find_matching_inst_dir (0x41e5f0) of a parametric support comes with task B.3"
        );
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parallel_or_perp_gives_the_support_direction_or_its_perpendicular() {
        let (angular, relative) = (1.0e-11, 10.0 * f64::EPSILON);
        let x = Vec2::new(2.0, 0.0);
        assert_eq!(
            parallel_or_perp(x, Vec2::new(-3.0, 0.0), angular, relative, None),
            Some(Vec2::new(-1.0, 0.0))
        );
        assert_eq!(
            parallel_or_perp(x, Vec2::new(0.0, 1.0), angular, relative, None),
            Some(Vec2::new(1.0, -0.0))
        );
        assert_eq!(parallel_or_perp(x, Vec2::new(1.0, 1.0), angular, relative, None), None);
        let p = Some((Vec2::ZERO, Vec2::new(0.0, 1.0)));
        assert_eq!(parallel_or_perp(x, Vec2::new(1.0, 1.0), angular, relative, p), None);
    }

    #[test]
    fn normalised_gives_the_unit_vector_or_the_x_axis() {
        assert_eq!(normalised(Vec2::new(0.0, -2.0)), Vec2::new(0.0, -1.0));
        assert_eq!(normalised(Vec2::ZERO), Vec2::new(1.0, 0.0));
        assert_eq!(normalised(Vec2::new(1.0e-21, 0.0)), Vec2::new(1.0, 0.0));
    }
}
