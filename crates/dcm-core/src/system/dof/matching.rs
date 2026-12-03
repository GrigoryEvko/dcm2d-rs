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

/// A `DCM2_dof_pp_dir_finder` (vtable 0xd8fd00) after `initialise`: the ray (+48) and the sorted entries (+16).
struct PpDirFinder {
    /// The start of the ray (+80)
    origin: Vec2,
    /// The direction of the ray (+96)
    direction: Vec2,
    /// The held points with their measures, sorted by the measure
    entries: Vec<crate::system::partition::identicals::FinderEntry>,
}

impl PpDirFinder {
    /// `DCM2_ray_2d::distance_to_vec(p)` (0x567390) of the ray: |(p − origin) × direction|. O(1).
    fn measure(&self, p: Vec2) -> f64 {
        (p - self.origin).cross(self.direction).abs()
    }
}

/// `DCM2_box::add(p)` (0x2c22c0) of a box with one point or more: the corners `min` and `max` grow to hold `p`. Each
/// compare is `comisd` with `jbe` (or `ja`), thus a NaN coordinate goes into `max`, or into `min` if `min` is NaN.
/// O(1).
fn box_add(min: &mut Vec2, max: &mut Vec2, p: Vec2) {
    if !jbe(min.x, p.x) {
        min.x = p.x;
    } else if !jbe(p.x, max.x) {
        max.x = p.x;
    }
    if !jbe(min.y, p.y) {
        min.y = p.y;
    } else if !jbe(p.y, max.y) {
        max.y = p.y;
    }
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
    /// 2. With pairwise full supports: [`Self::find_pairwise_bisector_supports_relationship`] of the full supports,
    ///    then [`Self::find_full_pairwise_line_from_two_points_supports_relationship`].
    /// 3. Else [`Self::find_pairwise_bisector_supports_relationship`] of the angle supports.
    ///
    /// # Panics
    ///
    /// For a parametric support (task B.3), and for the panics of the two pairwise functions.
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
        if !fulls.is_empty() {
            if let Some(out) = self.find_pairwise_bisector_supports_relationship(trans, fulls) {
                return Some(out);
            }
            if let Some(out) =
                self.find_full_pairwise_line_from_two_points_supports_relationship(trans.direction, fulls)
            {
                return Some(out);
            }
        }
        self.find_pairwise_bisector_supports_relationship(trans, angles)
    }

    /// `DCM2_find_pairwise_bisector_supports_relationship(dir, list, out, normal, jiggled)` (0x41f3b0): a direction of
    /// the bisector of two lines or ellipses of `list` that agrees with the jiggle ([`parallel_or_perp`]). O(s²) in
    /// the s lines and ellipses of the list.
    ///
    /// 1. The originals (slot 62) of the list that are lines or ellipses (the type with bit 1 clear is 1), in the
    ///    sequence of the list. No such original gives `None`.
    /// 2. A `DCM2_dof_bisector_lines_finder` of the direction of the jiggle holds them, with the measure of
    ///    [`Self::bisector_finder_measure`] and the tolerance (slot 1) 100·A, with A the angular resolution
    ///    (`initialise`, 0x48ac20: the entry i is the original i, sorted with `value_sort`).
    /// 3. For each original g, `stack_lines_ellipses(g, true, stack, false)` (`stack_equivalent`, 0x48b320, with no
    ///    test of slot 0) gives the other originals of the band of its measure
    ///    ([`crate::system::partition::identicals::stack_equivalent_band`]). For each one x, from the top of the
    ///    stack: if the two curves intersect (`DCM2_bisector_line(g, x, 1, …)`, 0x5cca40), the direction of the
    ///    bisector is `D3U_vec2::normalised(u + w)`, with u and w the directions of g and x (slot 172 with `(true,
    ///    true)`). The first bisector that agrees with the jiggle (`DCM2_parallel_or_perp` with A and the tolerance
    ///    of the manager globals) gives the result.
    ///
    /// # Panics
    ///
    /// For an original with no cache: each measure and each bisector calls the application.
    fn find_pairwise_bisector_supports_relationship(&self, trans: &TransDir, list: &[Id<GNode>]) -> Option<Vec2> {
        use crate::system::partition::identicals::{FinderEntry, stack_equivalent_band, value_sort};
        let curves: Vec<Id<GNode>> = list
            .iter()
            .map(|&s| self.split_original(s))
            .filter(|&o| self.geometry(o).kind.0 & !2 == 1)
            .collect();
        if curves.is_empty() {
            return None;
        }
        let r = &self.globals.resolutions;
        let view = self.bond_globals().view;
        let tolerance = 100.0 * r.angular;
        // `filter` (0x48a8d0) reads the measure of each curve from the top of the stack of `initialise(list)`, which
        // is the head of the list. A curve with a cache gives the same value again. A part child sends
        // `DCM_line_direction` for each read (measured with `gdb` in the CAD model of the seed 35721, size 30: the
        // reads of `filter`, of `initialise`, and of `stack_equivalent`).
        for &c in &curves {
            if self.geometry(c).frustum_reads {
                let _ = self.bisector_finder_measure(c, trans.direction);
            }
        }
        let mut entries: Vec<FinderEntry> = (0..)
            .zip(&curves)
            .map(|(index, &node)| FinderEntry {
                node,
                measure: self.bisector_finder_measure(node, trans.direction),
                index,
            })
            .collect();
        if entries.len() > 1 {
            d3u::sort::heapsort(&mut entries, value_sort);
        }
        for &g in &curves {
            let own = self.g_nodes[g].geometry;
            let m = self.bisector_finder_measure(g, trans.direction);
            let others = stack_equivalent_band(&entries, m, tolerance, |e| self.g_nodes[e.node].geometry != own);
            for x in others {
                assert!(
                    !self.geometry(g).frustum_reads && !self.geometry(x).frustum_reads,
                    "the reads of a line with no cache in DCM2_bisector_line (0x5cca40) of \
                     DCM2_find_pairwise_bisector_supports_relationship (0x41f3b0) are not measured: task K.3"
                );
                let (a, b) = (self.bond_geometry(g), self.bond_geometry(x));
                if crate::construct::midstar::lines_intersect(&a, &b, &view).is_none() {
                    continue;
                }
                let direction = normalised(a.direction(&view) + b.direction(&view));
                if let Some(out) = parallel_or_perp(trans.direction, direction, r.angular, r.relative, trans.positions)
                {
                    return Some(out);
                }
            }
        }
        None
    }

    /// `DCM2_find_full_pairwise_line_from_two_points_supports_relationship(dir, list, out)` (0x41f930): the direction
    /// of the line through two points of `list` that agrees with the jiggle. O(n log n + n·k) for n points and k
    /// entries in the band of a query.
    ///
    /// 1. Two `DCM2_dof_pp_dir_finder` (0x48bcf0) of `list` ([`Self::pp_dir_finder`]): the first with the direction
    ///    `dir`, the second with the perpendicular direction (`D3U_vec2(dir.y, −dir.x)`).
    /// 2. For each point P of `list` from the head: `stack_points(P, true, stack, false)` (`stack_equivalent`,
    ///    0x48b320, with no test of slot 0) of the first finder, then of the second finder, onto one stack. Each node
    ///    Q of the stack, from the top, that has no flag gets the flag (a new flag for each P). Then
    ///    `DCM2_dof_line_from_two_points_tests(P, Q, dir, out)` (0x41efe0): for two points,
    ///    [`parallel_or_perp`] of `dir` and `value(Q) − value(P)` (slot 169) with the angular resolution (+96) and the
    ///    tolerance (+104) of the manager globals, and no positions. The first match gives the result.
    ///
    /// # Panics
    ///
    /// For a point with no cache: each read of its position calls the application (task K.3).
    fn find_full_pairwise_line_from_two_points_supports_relationship(
        &self,
        dir: Vec2,
        list: &[Id<GNode>],
    ) -> Option<Vec2> {
        use crate::system::partition::identicals::stack_equivalent_band;
        let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
        assert!(
            list.iter().all(|&g| !point(g) || !self.geometry(g).frustum_reads),
            "the reads of a point with no cache in DCM2_find_full_pairwise_line_from_two_points_supports_relationship \
             (0x41f930) are not ported: task K.3"
        );
        let finders = [
            self.pp_dir_finder(dir, list),
            self.pp_dir_finder(perpendicular(dir), list),
        ];
        let r = &self.globals.resolutions;
        let view = self.bond_globals().view;
        for &p in list.iter().filter(|&&g| point(g)) {
            let own = self.g_nodes[p].geometry;
            let position = self.bond_geometry(p).value(&view);
            // The second finder pushes last, thus its nodes are at the top of the stack.
            let mut stack = Vec::new();
            for finder in finders.iter().rev() {
                let m = finder.measure(position);
                stack.extend(stack_equivalent_band(&finder.entries, m, r.linear, |e| {
                    self.g_nodes[e.node].geometry != own
                }));
            }
            let mut flagged = std::collections::HashSet::new();
            for q in stack {
                if !flagged.insert(q) || !point(q) {
                    continue;
                }
                let v = self.bond_geometry(q).value(&view) - position;
                if let Some(out) = parallel_or_perp(dir, v, r.angular, r.relative, None) {
                    return Some(out);
                }
            }
        }
        None
    }

    /// A `DCM2_dof_pp_dir_finder(globals, dir)` (0x48bcf0) after `DCM2_equivalence_finder::initialise(list, null)`
    /// (0x48adf0). O(n log n) in the n points of `list`.
    ///
    /// The finder holds the points of `list` (`is_valid`, 0x489fa0: the type 0), from the head. Its ray (+48) starts at
    /// (0, 0) with the direction `dir`. Then `setup` (0x48a320) moves the start of the ray to the centre of the box
    /// (`DCM2_box::add`, 0x2c22c0) of the positions (slot 169) of the held points: (min + max) · 0.5. The measure
    /// (`equivalence_measure`, 0x48a480) of each held point is then its distance to the ray, and `D3U_heapsort` with
    /// `value_sort` sorts the entries. The tolerance (slot 1, 0x489f90) is the linear resolution (manager globals
    /// +88).
    fn pp_dir_finder(&self, dir: Vec2, list: &[Id<GNode>]) -> PpDirFinder {
        use crate::system::partition::identicals::{FinderEntry, value_sort};
        let view = self.bond_globals().view;
        let held: Vec<(Id<GNode>, Vec2)> = list
            .iter()
            .filter(|&&g| self.geometry(g).kind == GeometryKind::POINT)
            .map(|&g| (g, self.bond_geometry(g).value(&view)))
            .collect();
        let mut finder = PpDirFinder {
            origin: Vec2::ZERO,
            direction: dir,
            entries: Vec::new(),
        };
        if let Some((&(_, first), rest)) = held.split_first() {
            let (mut min, mut max) = (first, first);
            for &(_, p) in rest {
                box_add(&mut min, &mut max, p);
            }
            finder.origin = (min + max) * 0.5;
        }
        finder.entries = (0..)
            .zip(&held)
            .map(|(index, &(node, p))| FinderEntry {
                node,
                measure: finder.measure(p),
                index,
            })
            .collect();
        if finder.entries.len() > 1 {
            d3u::sort::heapsort(&mut finder.entries, value_sort);
        }
        finder
    }

    /// `DCM2_dof_bisector_lines_finder::equivalence_measure(g, &m)` (0x48a290) with the direction `dir` of the finder
    /// (+48): a = `DCM2_vec_2d::measured_angle(u, dir)` (0xb80130, `atan2(u × dir, u · dir)`), with u the direction
    /// of g (slot 172 with `(true, true)`). Then b = |`DCM2_map_into_range(a, −π, π)`|, and the measure is `minsd(π −
    /// b, b)`: the angle between the two directions, in [0, π/2]. O(1).
    fn bisector_finder_measure(&self, g: Id<GNode>, dir: Vec2) -> f64 {
        const PI: f64 = std::f64::consts::PI;
        let view = self.bond_globals().view;
        let u = self.bond_geometry(g).direction(&view);
        let a = d3u::maths::atan2(u.cross(dir), u.dot(dir));
        let b = crate::system::patterns::map_into_range(a, -PI, PI).abs();
        crate::system::prepare::minsd(PI - b, b)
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
    fn the_box_grows_to_hold_each_point() {
        let (mut min, mut max) = (Vec2::new(1.0, 1.0), Vec2::new(1.0, 1.0));
        box_add(&mut min, &mut max, Vec2::new(3.0, -2.0));
        box_add(&mut min, &mut max, Vec2::new(-1.0, 4.0));
        assert_eq!((min, max), (Vec2::new(-1.0, -2.0), Vec2::new(3.0, 4.0)));
    }

    /// The points (0, 0), (3, 0), and (0, 5): the two finders start their rays at the centre (1.5, 2.5) of the box.
    /// With the direction (1, 0), the first point finds the second point, and the line through them is parallel to
    /// the direction. One point gives no line.
    #[test]
    fn two_points_on_a_line_parallel_to_the_jiggle_give_its_direction() {
        use crate::system::test_app::{Shape, TestApp};
        use dcm_frustum::app::AppPtr;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = [[0.0, 0.0], [3.0, 0.0], [0.0, 5.0]]
            .into_iter()
            .zip(1..)
            .map(|(p, app)| {
                s.app.shapes.insert(app, Shape::Point(p));
                s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node")
            })
            .collect();
        let finder = s.pp_dir_finder(Vec2::new(1.0, 0.0), &g);
        assert_eq!(finder.origin, Vec2::new(1.5, 2.5));
        assert_eq!(
            finder.entries.iter().map(|e| e.measure).collect::<Vec<_>>(),
            [2.5, 2.5, 2.5]
        );
        let dir = Vec2::new(1.0, 0.0);
        assert_eq!(
            s.find_full_pairwise_line_from_two_points_supports_relationship(dir, &g),
            Some(Vec2::new(1.0, 0.0))
        );
        assert_eq!(
            s.find_full_pairwise_line_from_two_points_supports_relationship(dir, &g[..1]),
            None
        );
    }

    #[test]
    fn normalised_gives_the_unit_vector_or_the_x_axis() {
        assert_eq!(normalised(Vec2::new(0.0, -2.0)), Vec2::new(0.0, -1.0));
        assert_eq!(normalised(Vec2::ZERO), Vec2::new(1.0, 0.0));
        assert_eq!(normalised(Vec2::new(1.0e-21, 0.0)), Vec2::new(1.0, 0.0));
    }
}
