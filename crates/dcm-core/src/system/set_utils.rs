//! `DCM2_set_utils` (task C.1fg): the freedoms of the members of a set from the shapes that the members make.
//!
//! `analyse_symmetries` (0x969ee0) gives the freedoms that the members of a set leave to the set: the members of
//! the types 0, 1, 2, and 12 go into four stacks (`geometry_stacks::classify_members`, 0x9677f0), and a count
//! function of the set type tests the shapes of the stacks. `analyse_fixed_dofs` (0x9698a0) gives the freedoms that
//! the fixed members remove. The two functions return a `dof_description` in the registers rax and rdx: the
//! translations, the rotations, the scales, and a code of the shape. The decompiled code does not show rdx, thus the
//! values come from the disassembly.
//!
//! The stacks grow down, and each walk reads them from the top. Thus the record 0 of each stack is the last member
//! of its kind in the member list.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::effectively_fixed::geometries_coincident;
use super::failure::rig::{geometries_concentric, geometries_parallel, identical};
use super::nodes::{FixedState, GNode};
use super::set_node::DofDescription;
use crate::branch;
use crate::construct::geometry::BondGeometry;
use crate::construct::midstar::lines_intersect;
use crate::model::arena::Id;

/// The member types of `analyse_symmetries` (0x969ee0) that are not a line: the bits of 0x1005 (the types 0, 2, and
/// 12).
const SYMMETRY_TYPES: u64 = 0x1005;

/// A `dof_description` of the translations, the rotations, the scales, and the code of the shape (+12). O(1).
const fn dof(translations: i32, rotations: i32, scales: i32, code: i32) -> DofDescription {
    DofDescription {
        translations,
        rotations,
        scales,
        word_12: code,
    }
}

/// The description of a set with no member, and the result for a set type with no count function.
const NO_FREEDOM: DofDescription = dof(0, 0, 0, 1);

/// `DCM2_set_utils::geometry_stacks`: the members of a set in four stacks. Each vector holds its stack from the top.
#[derive(Clone, Default, Debug)]
pub(crate) struct GeometryStacks {
    /// The stack +1024: the points, and the circles with a radius less than the linear resolution
    points: Vec<Id<GNode>>,
    /// The stack +2080: the lines
    lines: Vec<Id<GNode>>,
    /// The stack +3136: the circles (the types 2 and 12) with a radius that is not less than the linear resolution
    circles: Vec<Id<GNode>>,
    /// The stack +4192: the members of the other types
    others: Vec<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// The geometry of `g` for the tests of this module. O(1).
    fn stack_geometry(&self, g: Id<GNode>) -> BondGeometry<'_> {
        self.bond_geometry(g)
    }

    /// `DCM2_geometries_coincident(a, b, L, A)` (0x5c4ab0) with the resolutions of the manager globals. O(1).
    fn stacks_coincident(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let r = self.globals.resolutions;
        let globals = self.bond_globals();
        geometries_coincident(
            &self.stack_geometry(a),
            &self.stack_geometry(b),
            r.linear,
            r.angular,
            &globals,
        )
    }

    /// `DCM2_geometries_parallel(a, b, L, A)` (0x5c00e0). O(1).
    fn stacks_parallel(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        geometries_parallel(
            &self.stack_geometry(a),
            &self.stack_geometry(b),
            self.globals.resolutions.angular,
            &view,
        )
    }

    /// `DCM2_geometry::identical(a, b, L, A, false)` (0x5c35e0). O(1).
    fn stacks_identical(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        identical(
            &self.stack_geometry(a),
            &self.stack_geometry(b),
            r.linear,
            r.angular,
            &view,
        )
    }

    /// `DCM2_parallel(v, g)` (0x5c0030): A > |v × d|, with d the direction of `g` (slot 172 with `(true, true)`).
    /// `comisd` with `setnbe`: a NaN gives `false`. O(1).
    fn vector_parallel(&self, v: Vec2, g: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let d = self.stack_geometry(g).direction(&view);
        !branch::jbe(self.globals.resolutions.angular, v.cross(d).abs())
    }

    /// `DCM2_line_intersects_point(line, p)` (0x5c04f0): L > |(p − b) × d|, with d the direction of the line (slot 52
    /// with `(true, true)`) and then b its base point (slot 51). `comisd` with `setnbe`. O(1).
    fn line_through_point(&self, line: Id<GNode>, p: Vec2) -> bool {
        let view = self.bond_globals().view;
        let geometry = self.stack_geometry(line);
        let d = geometry.direction(&view);
        let b = geometry.line_base_point(&view);
        !branch::jbe(self.globals.resolutions.linear, (p - b).cross(d).abs())
    }

    /// `DCM2_lines_intersect(a, b, &x, null)` (0x5caa30): the intersection of two lines, or `None` for parallel
    /// lines. O(1).
    fn stacks_lines_intersect(&self, a: Id<GNode>, b: Id<GNode>) -> Option<Vec2> {
        let view = self.bond_globals().view;
        lines_intersect(&self.stack_geometry(a), &self.stack_geometry(b), &view)
    }

    /// The position of a member of the point stack: slot 169 or slot 50 with `true`. O(1).
    fn stack_point(&self, g: Id<GNode>) -> Vec2 {
        let view = self.bond_globals().view;
        self.stack_geometry(g).value(&view)
    }

    /// `geometry_stacks::classify_members(list, tolerance, fixed_only, keep_locked)` (0x9677f0): the members of
    /// `set`, from the head of the list. O(m) in the members.
    ///
    /// With `fixed_only`, a member that is not fixed (+140 is not 0) is not in a stack, and without `keep_locked` a
    /// member that a lock fixes (`fixing_by_lock(true)`) is also not in a stack. A line goes to the lines, a point to
    /// the points, and a circle (the types 2 and 12) to the points if the linear resolution is more than its radius
    /// (slot 54 with `true`, `comisd` with `ja`), else to the circles. Each other type goes to the fourth stack.
    pub(crate) fn classify_members(&self, set: Id<GNode>, fixed_only: bool, keep_locked: bool) -> GeometryStacks {
        let mut stacks = GeometryStacks::default();
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        for m in self.set_members(set) {
            if fixed_only && (self.g_nodes[m].fixed != FixedState::FIXED || (!keep_locked && self.fixing_by_lock(m))) {
                continue;
            }
            match self.geometry(m).kind.0 {
                1 => stacks.lines.push(m),
                0 => stacks.points.push(m),
                2 | 12 => {
                    if linear > self.stack_geometry(m).radius(&view) {
                        stacks.points.push(m);
                    } else {
                        stacks.circles.push(m);
                    }
                }
                _ => stacks.others.push(m),
            }
        }
        stacks.points.reverse();
        stacks.lines.reverse();
        stacks.circles.reverse();
        stacks.others.reverse();
        stacks
    }

    /// `geometry_stacks::all_points_coincident(&p)` (0x968290): `true` if each point coincides with the point 0. The
    /// result `Some(p)` gives the value of the point 0 (slot 169), or (0, 0) with no point. `None` if two points do not
    /// coincide. O(p).
    fn all_points_coincident(&self, st: &GeometryStacks) -> Option<Vec2> {
        let Some(&first) = st.points.first() else {
            return Some(Vec2::ZERO);
        };
        let p = self.stack_point(first);
        st.points[1..]
            .iter()
            .all(|&q| self.stacks_coincident(first, q))
            .then_some(p)
    }

    /// `geometry_stacks::all_concentric()` (0x968000): the points coincide, and each circle is concentric
    /// (`DCM2_geometries_concentric`) with the point 0, or with the circle 0 if there is no point. O(p + c).
    fn all_concentric(&self, st: &GeometryStacks) -> bool {
        let (reference, start) = if let Some(&first) = st.points.first() {
            let _ = self.stack_point(first);
            if !st.points[1..].iter().all(|&q| self.stacks_coincident(first, q)) {
                return false;
            }
            (first, 0)
        } else {
            match st.circles.first() {
                Some(&c) => (c, 1),
                None => return true,
            }
        };
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let r = self.stack_geometry(reference);
        st.circles
            .iter()
            .skip(start)
            .all(|&c| geometries_concentric(&r, &self.stack_geometry(c), linear, &view))
    }

    /// `geometry_stacks::star_configuration_no_points(v, &along)` (0x968450): `true` if the lines go through one
    /// point. O(l).
    ///
    /// 1. With `v`, `along` starts `true`, and becomes `false` at the first line whose direction d is neither
    ///    parallel to v (A > |d × v|) nor perpendicular to it (A > |d · v|, `comisd` with `ja`).
    /// 2. With one line or no line, the result is `true`.
    /// 3. The lines identical to the line 0 are skipped. All identical lines then test the point (0, 0). Else the
    ///    intersection of the line 0 and the first line that is not identical (`DCM2_lines_intersect`, `false` for
    ///    parallel lines) is the point, and each later line must go through it (`DCM2_line_intersects_point`).
    fn star_configuration_no_points(&self, st: &GeometryStacks, v: Option<Vec2>, along: &mut bool) -> bool {
        let angular = self.globals.resolutions.angular;
        let view = self.bond_globals().view;
        if let Some(v) = v {
            *along = true;
            for &line in &st.lines {
                let d = self.stack_geometry(line).direction(&view);
                let parallel = !branch::jbe(angular, d.cross(v).abs());
                if branch::jbe(angular, d.dot(v).abs()) && !parallel {
                    *along = false;
                    break;
                }
            }
        }
        let n = st.lines.len();
        if n <= 1 {
            return true;
        }
        let first = st.lines[0];
        // All lines identical to the line 0 give LABEL_17 with v18 = 1: the lines from 1 test the point (0, 0).
        let mut point = Vec2::ZERO;
        let mut next = 1;
        for (i, &line) in st.lines.iter().enumerate().skip(1) {
            if !self.stacks_identical(first, line) {
                let Some(x) = self.stacks_lines_intersect(first, line) else {
                    return false;
                };
                point = x;
                next = i + 1;
                break;
            }
        }
        st.lines[next..].iter().all(|&l| self.line_through_point(l, point))
    }

    /// `geometry_stacks::all_points_on_line(d)` (0x968710): with two points or more, `true` if each point p_i
    /// satisfies |d × (p_i − p_0)| ≤ L (`comisd` with `ja`). With one point or no point, `false`. O(p).
    fn all_points_on_line(&self, st: &GeometryStacks, d: Vec2) -> bool {
        if st.points.len() <= 1 {
            return false;
        }
        let linear = self.globals.resolutions.linear;
        let p0 = self.stack_point(st.points[0]);
        st.points[1..]
            .iter()
            .all(|&q| branch::jbe(d.cross(self.stack_point(q) - p0).abs(), linear))
    }

    /// `geometry_stacks::all_points_on_any_line()` (the part 0x967050): `true` if the points are on one line. The
    /// callers give three points or more. O(p).
    ///
    /// The first point p_k at a distance from p_0 that is not less than L (`comisd` with `ja`) gives the direction
    /// u = (p_k − p_0) normalised. Each later point at such a distance must have |(p_i − p_0) × u| ≤ L (`jbe`).
    fn all_points_on_any_line(&self, st: &GeometryStacks) -> bool {
        let linear = self.globals.resolutions.linear;
        let p0 = self.stack_point(st.points[0]);
        let mut second: Option<Vec2> = None;
        for &q in &st.points[1..] {
            let p = self.stack_point(q);
            if !branch::jbe(linear, (p - p0).length()) {
                continue;
            }
            match second {
                None => second = Some(p),
                Some(s) => {
                    let u = (s - p0).normalised();
                    if !branch::jbe((p - p0).cross(u).abs(), linear) {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// `geometry_stacks::lines_coi_and_points_coi_to_line()` (0x967d20): `true` if the lines are identical to the
    /// line 0 and each point coincides with it. With no line, three points or more must be on one line. O(l + p).
    fn lines_coi_and_points_coi_to_line(&self, st: &GeometryStacks) -> bool {
        let Some(&first) = st.lines.first() else {
            return st.points.len() <= 2 || self.all_points_on_any_line(st);
        };
        if !st.lines[1..].iter().all(|&l| self.stacks_identical(first, l)) {
            return false;
        }
        st.points.iter().all(|&p| self.stacks_coincident(p, first))
    }

    /// `geometry_stacks::lines_par_and_points_in_perp_line()` (0x968830): `true` if the lines are parallel to the line
    /// 0, and with two points or more the points are on one line perpendicular to the lines (or on any line, with no
    /// line and three points or more). O(l + p).
    fn lines_par_and_points_in_perp_line(&self, st: &GeometryStacks) -> bool {
        if let Some(&first) = st.lines.first()
            && !st.lines[1..].iter().all(|&l| self.stacks_parallel(first, l))
        {
            return false;
        }
        if st.points.len() <= 1 {
            return true;
        }
        if let Some(&first) = st.lines.first() {
            let view = self.bond_globals().view;
            let d = self.stack_geometry(first).direction(&view);
            return self.all_points_on_line(st, Vec2::new(d.y, -d.x));
        }
        st.points.len() == 2 || self.all_points_on_any_line(st)
    }

    /// `geometry_stacks::all_lines_and_points_coincident()` (0x967e40): the points coincide with the point 0, the
    /// lines are identical to the line 0, and the point 0 coincides with the line 0. O(l + p).
    fn all_lines_and_points_coincident(&self, st: &GeometryStacks) -> bool {
        if let Some(&first) = st.points.first()
            && !st.points[1..].iter().all(|&q| self.stacks_coincident(first, q))
        {
            return false;
        }
        if let Some(&first) = st.lines.first()
            && !st.lines[1..].iter().all(|&l| self.stacks_identical(first, l))
        {
            return false;
        }
        match (st.points.first(), st.lines.first()) {
            (Some(&p), Some(&l)) => self.stacks_coincident(p, l),
            _ => true,
        }
    }

    /// `geometry_stacks::parallel_lines()` (0x968a80): with two lines or more that are all parallel to the line 0,
    /// `true` if two lines are at a distance more than L (`comisd` with `ja`). Two lines that are not parallel
    /// (`DCM2_distance_between_lines` gives `false`) give `false`. O(l²).
    fn parallel_lines(&self, st: &GeometryStacks) -> bool {
        let n = st.lines.len();
        if n <= 1 || !st.lines[1..].iter().all(|&l| self.stacks_parallel(st.lines[0], l)) {
            return false;
        }
        let linear = self.globals.resolutions.linear;
        for i in 0..n {
            for j in i + 1..n {
                match self.distance_between_lines(st.lines[i], st.lines[j]) {
                    None => return false,
                    Some(d) if d > linear => return true,
                    Some(_) => {}
                }
            }
        }
        false
    }

    /// `geometry_stacks::all_lines_along_evecs_single_e2_through_points(e1, e2)` (0x968d60): each line is parallel to
    /// e2 and coincides with the point 0 (or with a null point, if there is no point), or is parallel to e1. Then two
    /// points or more must be on a line along e2. O(l + p).
    ///
    /// # Panics
    ///
    /// For a line parallel to e2 with no point: the original reads the null point.
    fn all_lines_along_evecs_through_points(&self, st: &GeometryStacks, e1: Vec2, e2: Vec2) -> bool {
        for &line in &st.lines {
            if self.vector_parallel(e2, line) {
                let point = *st
                    .points
                    .first()
                    .expect("all_lines_along_evecs_single_e2_through_points (0x968d60) reads the point 0");
                if !self.stacks_coincident(point, line) {
                    return false;
                }
            } else if !self.vector_parallel(e1, line) {
                return false;
            }
        }
        st.points.len() <= 1 || self.all_points_on_line(st, e2)
    }

    /// `DCM2_set_utils::count_iso_freedoms(stacks)` (0x968f00): the freedoms of the members of a scalable set (or of a
    /// rigid set in `analyse_fixed_dofs`). The values come from the disassembly. O(l² + p + c).
    fn count_iso_freedoms(&self, st: &GeometryStacks) -> DofDescription {
        let (points, lines, circles) = (st.points.len(), st.lines.len(), st.circles.len());
        if points == 0 && lines == 0 && circles == 0 {
            return dof(0, 0, 0, 1);
        }
        let general = dof(1, 1, 2, 9);
        if lines == 0 {
            if !self.all_concentric(st) {
                return general;
            }
            return if circles == 0 { dof(0, 0, 2, 2) } else { dof(1, 0, 2, 3) };
        }
        if circles != 0 {
            return general;
        }
        if points != 0 {
            if self.all_points_coincident(st).is_none() {
                return general;
            }
        } else if lines == 1 {
            return dof(0, 1, 1, 4);
        } else if st.lines[1..].iter().all(|&l| self.stacks_parallel(st.lines[0], l)) {
            return dof(1, 1, 1, 7);
        }
        // 0x969030: the lines go through one point.
        let through = if points == 0 {
            self.star_configuration_no_points(st, None, &mut false)
        } else {
            match self.all_points_coincident(st) {
                Some(p) => st.lines.iter().all(|&l| self.line_through_point(l, p)),
                None => false,
            }
        };
        if through { dof(0, 1, 2, 8) } else { general }
    }

    /// `DCM2_set_utils::count_uni_scal_freedoms(stacks, e1, e2)` (0x969540): the freedoms of the members of a
    /// uni-scalable set with the scale direction e1 and its perpendicular e2. The values come from the disassembly.
    /// O(l² + p).
    fn count_uni_scal_freedoms(&self, st: &GeometryStacks, e1: Vec2, e2: Vec2) -> DofDescription {
        let (points, lines) = (st.points.len(), st.lines.len());
        if lines == 0 {
            if points == 0 {
                return dof(0, 0, 0, 1);
            }
            if self.all_points_coincident(st).is_some() {
                return dof(0, 0, 2, 2);
            }
            return if self.all_points_on_line(st, e2) {
                dof(0, 1, 2, 8)
            } else {
                dof(1, 1, 2, 9)
            };
        }
        if points != 0 {
            if self.all_lines_along_evecs_through_points(st, e1, e2) {
                return dof(0, 1, 2, 8);
            }
            if points == 1 && lines == 1 && self.stacks_coincident(st.points[0], st.lines[0]) {
                return dof(0, 1, 2, 6);
            }
            return dof(1, 1, 2, 9);
        }
        let first = st.lines[0];
        let along_e2 = self.vector_parallel(e2, first) && st.lines.iter().all(|&l| self.stacks_identical(first, l));
        if along_e2 || st.lines.iter().all(|&l| self.vector_parallel(e1, l)) {
            return dof(0, 1, 1, 4);
        }
        // 0x9696e7: each line is parallel to e1, or parallel to e2 and identical to the first such line.
        let mut along: Option<Id<GNode>> = None;
        for &l in &st.lines {
            let fits = if self.vector_parallel(e2, l) {
                match along {
                    None => {
                        along = Some(l);
                        true
                    }
                    Some(a) => self.stacks_identical(a, l),
                }
            } else {
                self.vector_parallel(e1, l)
            };
            if !fits {
                if self.parallel_lines(st) {
                    return dof(1, 1, 1, 7);
                }
                return if lines == 1 { dof(0, 1, 1, 5) } else { dof(1, 1, 2, 9) };
            }
        }
        dof(0, 1, 2, 8)
    }

    /// `DCM2_set_utils::count_bi_scal_freedoms(stacks, e1)` (0x969120): the freedoms of the members of a bi-scalable
    /// set with the first scale direction e1. The values come from the disassembly. O(l² + p).
    fn count_bi_scal_freedoms(&self, st: &GeometryStacks, e1: Vec2) -> DofDescription {
        let (points, lines) = (st.points.len(), st.lines.len());
        let spread = dof(2, 1, 2, 9);
        let through = dof(1, 1, 2, 11);
        if lines == 0 {
            if points == 0 {
                return dof(0, 0, 0, 1);
            }
            let first = st.points[0];
            if st.points[1..].iter().all(|&q| self.stacks_coincident(first, q)) {
                return dof(0, 0, 2, 2);
            }
            return if points <= 2 || self.all_points_on_any_line(st) {
                dof(1, 1, 2, 10)
            } else {
                spread
            };
        }
        if points == 0 {
            let first = st.lines[0];
            if st.lines[1..].iter().all(|&l| self.stacks_identical(first, l)) {
                return dof(0, 1, 1, 4);
            }
            if st.lines[1..].iter().all(|&l| self.stacks_parallel(first, l)) {
                return dof(1, 1, 1, 7);
            }
            let mut along = false;
            if !self.star_configuration_no_points(st, Some(e1), &mut along) {
                return spread;
            }
            return if along { dof(0, 1, 2, 8) } else { through };
        }
        if self.all_lines_and_points_coincident(st) {
            return dof(0, 1, 2, 6);
        }
        if self.lines_coi_and_points_coi_to_line(st) || self.lines_par_and_points_in_perp_line(st) {
            return dof(1, 1, 2, 10);
        }
        match self.all_points_coincident(st) {
            Some(p) if st.lines.iter().all(|&l| self.line_through_point(l, p)) => through,
            _ => spread,
        }
    }

    /// The first scale direction of a uni- or a bi-scalable set with the rotation of the set: slot 77
    /// (`uni_scalable_set_direction(true, true)`) or slot 78 (`bi_scalable_set_direction1(true, true)`). O(1).
    ///
    /// - With a cache (`DCM2_bi_scalable_set::bi_scalable_set_direction1`, 0x272fb0): the cached direction (+392) with
    ///   no normalise, turned in a state that is not 0 by the rotation of the set transform: x' = s·y + c·x and
    ///   y' = c·y + (−s)·x.
    /// - With no cache (`external_aniso_scal_set_dir(true, true)`, 0x5bb850): the callback `DCM_scale_direction`.
    ///
    /// # Panics
    ///
    /// For a set with no cache in a state that is not 0 (`apply_tr_rotation_to`, task C.1fg).
    fn turned_set_direction(&self, set: Id<GNode>) -> Vec2 {
        let state = self.globals.apply_state;
        let cached = self.g_nodes[set].app_set.as_deref().and_then(|d| d.direction);
        if state.0 == 0 {
            return self.aniso_set_direction(set, true);
        }
        let Some(d) = cached else {
            panic!("apply_tr_rotation_to of a set direction with no cache (0x5bb850) comes with task C.1fg");
        };
        let r = self.globals.resolutions;
        let t = self.geometry(set).slots.read(state, r.angular, r.relative);
        Vec2::new((t.s * d.y) + (t.c * d.x), (t.c * d.y) + ((-t.s) * d.x))
    }

    /// The count function of a set type on the stacks: `count_iso_freedoms` for the types 7 and 10 (with `rigid`),
    /// `count_uni_scal_freedoms` with the scale direction e1 and e2 = (e1.y, −e1.x) for the type 8, and
    /// `count_bi_scal_freedoms` with the first scale direction for the type 9. `None` for the other types. O(l² + p).
    fn count_freedoms(&self, set: Id<GNode>, st: &GeometryStacks, rigid: bool) -> Option<DofDescription> {
        match self.geometry(set).kind.0 {
            7 => Some(self.count_iso_freedoms(st)),
            10 if rigid => Some(self.count_iso_freedoms(st)),
            8 => {
                let e1 = self.turned_set_direction(set);
                Some(self.count_uni_scal_freedoms(st, e1, Vec2::new(e1.y, -e1.x)))
            }
            9 => {
                let e1 = self.turned_set_direction(set);
                Some(self.count_bi_scal_freedoms(st, e1))
            }
            _ => None,
        }
    }

    /// `DCM2_set_utils::analyse_symmetries(set, type, L)` (0x969ee0): the freedoms that the members of `set` leave.
    /// O(m + l² + p).
    ///
    /// 1. No member gives {0, 0, 0, 1}.
    /// 2. A member that is not a point, a line, or a circle (the types 0, 1, 2, and 12) gives {2, 1, 2, 9} for a
    ///    bi-scalable set, else {1, 1, 2, 9}.
    /// 3. Else `classify_members(L, false, true)` and the count function of the set type. The rigid set (10) has no
    ///    count function here: {0, 0, 0, 1}.
    pub(crate) fn analyse_symmetries(&self, set: Id<GNode>) -> DofDescription {
        let members = self.set_members(set);
        if members.is_empty() {
            return NO_FREEDOM;
        }
        for &m in &members {
            let kind = self.geometry(m).kind.0;
            let symmetric = kind == 1 || u32::try_from(kind).is_ok_and(|k| k <= 12 && (SYMMETRY_TYPES >> k) & 1 != 0);
            if !symmetric {
                return if self.geometry(set).kind.0 == 9 {
                    dof(2, 1, 2, 9)
                } else {
                    dof(1, 1, 2, 9)
                };
            }
        }
        let stacks = self.classify_members(set, false, true);
        self.count_freedoms(set, &stacks, false).unwrap_or(NO_FREEDOM)
    }

    /// `DCM2_g_node::fixed_offsets()` (0x76a880): `true` if an offset node of `g` (+192), or an offset of an offset in
    /// any depth, is fixed or frozen (+140 is 0 or 1). O(n) in the offsets.
    fn fixed_offsets(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g]
            .offsets
            .iter()
            .any(|&o| self.g_nodes[o].fixed.0 <= 1 || self.fixed_offsets(o))
    }

    /// `DCM2_set_utils::analyse_fixed_dofs(set, keep_locked)` (0x9698a0): the freedoms that the fixed members of `set`
    /// remove. The values come from the disassembly. O(m + l² + p).
    ///
    /// 1. A fixed set gives {1, 1, 2, 9} with `keep_locked`, or if no lock fixes it. A frozen set gives {1, 1, 2, 9}.
    /// 2. No member gives {0, 0, 0, 1}.
    /// 3. The walk of the members (from the head): a member of the type 12 sets the flag z. A member counts if it is
    ///    fixed (and with `keep_locked`, or not fixed by a lock), or if it has a fixed offset. A counted member with no
    ///    internal symmetries (`internal_symmetries`, the types 0 to 2, 12, and 13) gives {1, 1, 2, 9}. A counted
    ///    line adds to the lines, a counted point or a circle with a radius less than L (slot 54) to the points, and
    ///    a counted circle with a larger radius to the circles. With a line and a circle, a scalable or a rigid set
    ///    gives {1, 1, 2, 9}.
    /// 4. With no counted point, line, or circle, a scalable or a rigid set gives {0, 0, 0, 1}.
    /// 5. With no counted member, the result is {z, 0, 0, 1}.
    /// 6. Else `classify_members(L, true, keep_locked)` and the count function of the set type. A result with no
    ///    translation gets the translation z.
    pub(crate) fn analyse_fixed_dofs(&self, set: Id<GNode>, keep_locked: bool) -> DofDescription {
        let fixed = self.g_nodes[set].fixed;
        let general = dof(1, 1, 2, 9);
        if fixed == FixedState::FROZEN || (fixed == FixedState::FIXED && (keep_locked || !self.fixing_by_lock(set))) {
            return general;
        }
        let members = self.set_members(set);
        if members.is_empty() {
            return NO_FREEDOM;
        }
        let set_kind = self.geometry(set).kind.0;
        let iso = matches!(set_kind, 7 | 10);
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let (mut points, mut lines, mut circles) = (0, 0, 0);
        let mut zero_radius = false;
        let mut counted = false;
        for &m in &members {
            let kind = self.geometry(m).kind.0;
            if kind == 12 {
                zero_radius = true;
            }
            let free = self.g_nodes[m].fixed != FixedState::FIXED || (!keep_locked && self.fixing_by_lock(m));
            if free && !self.fixed_offsets(m) {
                continue;
            }
            if !matches!(kind, 0..=2 | 12 | 13) {
                return general;
            }
            counted = true;
            match kind {
                1 => lines += 1,
                0 => points += 1,
                2 | 12 => {
                    if linear > self.stack_geometry(m).radius(&view) {
                        points += 1;
                    } else {
                        circles += 1;
                    }
                }
                _ => {}
            }
            if lines > 0 && circles > 0 && iso {
                return general;
            }
        }
        if points == 0 && lines == 0 && circles == 0 && iso {
            return NO_FREEDOM;
        }
        if !counted {
            return dof(i32::from(zero_radius), 0, 0, 1);
        }
        let stacks = self.classify_members(set, true, keep_locked);
        let Some(mut result) = self.count_freedoms(set, &stacks, true) else {
            return dof(i32::from(zero_radius), 0, 0, 0);
        };
        if result.translations == 0 {
            result.translations = i32::from(zero_radius);
        }
        result
    }
}
