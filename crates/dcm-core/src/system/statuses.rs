//! The statuses after a solve: the under-defined bits (notes section 117) and the output statuses (notes sections
//! 74, 106, and 118).
//!
//! The under-defined bits come from a compare of two computes of each geometry: the jiggled compute in the
//! transform slot 2 and the normal compute in slot 0. A bit is set when the two values differ by more than a
//! threshold.

use d3u::geom::Vec2;

use dcm_frustum::app::Application;

use super::no_cache::LineRead;
use super::nodes::{FixedState, GNode, RNode};
use super::prepare::{Box2, maxsd, minsd};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::TStatus;
use crate::model::view::ApplyState;
use crate::options::keys;

mod overdefined;

pub use overdefined::LoopAlgorithm;

/// The type bits of the nodes that are not geometry (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The key of option 10250 (`FIDENTIFY_UDS`): the check of the singular under-defined statuses.
const IDENTIFY_UDS: i32 = 10_250;
/// The bit set of the states 4, 5, 8, and 13 (0x2130).
const COMPOSED_STATES: u32 = 0x2130;
/// The factor of the linear accuracy in the distance threshold (0x4024000000000000).
const DISTANCE_FACTOR: f64 = 10.0;
/// The factor of 10ε in the angle threshold (0x408F400000000000).
const ANGLE_FACTOR: f64 = 1000.0;
/// The ratio of the box test of `set_solved_statuses` (the double at 0xb88230).
const BOX_RATIO: f64 = 2.0;
/// The internal status `WELL_DEF`.
const WELL_DEF: i32 = 12;
/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;
/// The under-defined bit of the radius.
pub const RADIUS_BIT: i32 = 1;
/// The under-defined bit of the angle.
pub const ANGLE_BIT: i32 = 8;
/// The under-defined bit of the position.
pub const POSITION_BIT: i32 = 16;
/// The under-defined bit of the distance of an offset curve (0x800)
pub const OFFSET_DISTANCE_BIT: i32 = 0x800;
/// The under-defined bits (+508) of an under-defined equal size: `DCM2_equal_scalar::set_solved_status` (0xb4bf7a)
/// writes 0x400000.
pub const EQUAL_SCALAR_UNDERDEFINED: i32 = 0x40_0000;
/// `CSWTCH_1710` (0xb99ea0): the rank of each public g status 0 thru 11. A lower rank is a worse status.
const G_RANK: [i32; 12] = [7, 0, 1, 2, 3, 4, 4, 4, 4, 5, 6, 6];
/// `CSWTCH_70` (0xba6ba0): the rank of each public d status 0 thru 11. A lower rank is a worse status.
const D_RANK: [i32; 12] = [8, 0, 0, 1, 2, 4, 3, 3, 3, 5, 6, 7];
/// `G_FIXED`
const G_FIXED: i32 = 1;
/// `G_FROZEN`
const G_FROZEN: i32 = 2;
/// `G_OVER_DEFINED`
const G_OVER_DEFINED: i32 = 3;
/// The public d status `D_OVER_DEFINED`
const D_OVER_DEFINED: i32 = 3;
/// The public d status `D_SOLVED`
const D_SOLVED: i32 = 11;

/// Return the rank of a status in a table, or `None` for a value more than 11 (an unsigned compare).
fn rank(table: &[i32; 12], status: i32) -> Option<i32> {
    usize::try_from(status).ok().and_then(|i| table.get(i)).copied()
}

/// The rank of an s status in `DCM2_s_node::unify_statuses_after_preprocessing` (0x9d6950): the two jump tables of
/// the statuses 0 thru 16 give 23, 26, 22, 21, 24, 25, and 0 to the statuses 0, 2, 4, 5, 14, 15, and 16. Each other
/// status (also a value more than 16 or less than 0, with the unsigned compare `ja`) is its own rank.
const fn unify_rank(status: i32) -> i32 {
    match status {
        0 => 23,
        2 => 26,
        4 => 22,
        5 => 21,
        14 => 24,
        15 => 25,
        16 => 0,
        _ => status,
    }
}

/// `DCM2_s_node::unify_statuses_after_preprocessing()` (0x9d6950): the three s statuses (+72, +76, +80) all get the
/// status of slot 1 if its rank is the same as or more than the rank of slot 0 (`cmovge`, a signed compare), else
/// the status of slot 0. O(1).
#[must_use]
pub const fn unify_s_statuses(s: [i32; 3]) -> [i32; 3] {
    let unified = if unify_rank(s[1]) >= unify_rank(s[0]) {
        s[1]
    } else {
        s[0]
    };
    [unified; 3]
}

/// `DCM2_worse_d_node_status(a, b)` (0x9d6e00): `a` if the rank of `b` is more than the rank of `a`, else `b`. A
/// value of `a` more than 11 (unsigned) has the rank 0, and a value of `b` more than 11 gives `b`. O(1).
#[must_use]
pub fn worse_d_node_status(a: i32, b: i32) -> i32 {
    let rank_a = rank(&D_RANK, a).unwrap_or(0);
    match rank(&D_RANK, b) {
        Some(rank_b) if rank_b > rank_a => a,
        _ => b,
    }
}

/// The values of one geometry that the under-defined calculation reads, in the apply-transforms state.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Reads {
    /// A point: slot 50 (`point_value(true)`)
    Point(Vec2),
    /// A line: slot 52 (`line_direction(true, true)`) and slot 51 (`line_base_point(true)`)
    Line(Vec2, Vec2),
    /// A circle: slot 53 (`circle_centre(true)`) and slot 54 (`circle_radius(true)`)
    Circle(Vec2, f64),
    /// An ellipse: the slots 55 thru 58 ([`super::ellipse::EllipseReads`])
    Ellipse(super::ellipse::EllipseReads),
}

/// `DCM2_g_node::get_dist_ang_thresholds(&d, &a, t0, tA, a5, a6)` (0xb48f30): the distance and angle thresholds
/// of the under-defined calculation (notes section 117.5). O(1).
///
/// `lg` is the linear accuracy (g2 globals +88). `linear`, `angular`, and `epsilon` are L, A, and E of the manager
/// globals. The result is (d, a).
#[must_use]
pub fn dist_ang_thresholds(
    lg: f64,
    resolutions: &crate::manager::Resolutions,
    t0: TStatus,
    t_at: TStatus,
    a5: bool,
    a6: bool,
) -> (f64, f64) {
    let (mut d, mut a) = (lg, resolutions.relative);
    if !a5 {
        d = DISTANCE_FACTOR * lg;
        a = ANGLE_FACTOR * resolutions.relative;
    }
    a = minsd(resolutions.angular, a);
    d = maxsd(a, d);
    if a6 || t0.worse(t_at) == TStatus::Resolution {
        if resolutions.linear > d {
            d = resolutions.linear;
        }
        if resolutions.angular > a {
            a = resolutions.angular;
        }
    }
    (d, a)
}

/// Return `at`, the state of the jiggled compute, for the state `s` (`set_solved_statuses`, 0xb4ca80): 13 or 12 in
/// the post mode (option 17703 = 1), and 5 or 2 in the other modes. The first value is for the states 4, 5, 8, and
/// 13.
#[must_use]
pub fn jiggled_state(s: ApplyState, post: bool) -> ApplyState {
    let composed = u32::try_from(s.0).is_ok_and(|bit| bit <= 13 && (COMPOSED_STATES >> bit) & 1 == 1);
    ApplyState(match (post, composed) {
        (true, true) => 13,
        (true, false) => 12,
        (false, true) => 5,
        (false, false) => 2,
    })
}

impl<F: Application> System<F> {
    /// The line direction of the apply-transforms state: `DCM2_line::line_direction(true, true)` (slot 52,
    /// 0x5b9fc0). O(1).
    ///
    /// The cached direction (+440) turns by the rotation of the transform of the state
    /// (`DCM2_geometry::apply_tr_rotation_to`, 0x5b98a0) if the state is not 0 and (c, s) is not exactly (1, 0):
    /// (c·x + y·s, (−s)·x + y·c). The scale has no effect. Then `D3U_normalise`.
    pub(crate) fn line_direction(&self, g: Id<GNode>, direction: Vec2) -> Vec2 {
        let state = self.globals.apply_state;
        let mut u = direction;
        if state.0 != 0 {
            let r = &self.globals.resolutions;
            let t = self.geometry(g).slots.read(state, r.angular, r.relative);
            if t.c != 1.0 || t.s != 0.0 {
                u = Vec2::new((t.c * u.x) + (u.y * t.s), ((-t.s) * u.x) + (u.y * t.c));
            }
        }
        u.normalised()
    }

    /// Read the values of a geometry in the apply-transforms state, in the order of `calculate`. A line reads its
    /// direction, then its base point: the line with no cache of a part child calls `line_direction`, then
    /// `line_point` (0xb60c87 and 0xb60cb2, then 0xb60cdc and 0xb60d07).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, or a circle (tasks B.3, B.4, and B.5).
    fn underdefined_reads(&self, g: Id<GNode>) -> Reads {
        match self.read_value(g) {
            Some(GeometryValue::Point { position }) => Reads::Point(self.transformed_position(g, position)),
            Some(GeometryValue::Line { point, direction }) => {
                self.record_line_reads(g, &[LineRead::Direction, LineRead::Point]);
                let u = self.line_direction(g, direction);
                Reads::Line(u, self.transformed_position(g, point))
            }
            Some(GeometryValue::Circle { centre, radius }) => {
                let c = self.transformed_position(g, centre);
                Reads::Circle(c, self.transformed_radius(g, radius))
            }
            Some(GeometryValue::Ellipse { .. }) => Reads::Ellipse(self.ellipse_reads(g)),
            Some(GeometryValue::Spline) => panic!("the under-defined bits of a spline come with task B.3"),
            Some(GeometryValue::Conic) => panic!("the under-defined bits of a conic come with task C.1et"),
            Some(GeometryValue::Parametric) => {
                panic!("the under-defined bits of a parametric curve come with task CB.P")
            }
            Some(GeometryValue::RelativeTransform { .. }) => {
                panic!("the under-defined bits of a relative transform come with task B.4")
            }
            Some(GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. }) | None => panic!(
                "the under-defined bits of the geometry type {} come with tasks B.3, B.4, and B.5",
                self.geometry(g).kind.0
            ),
        }
    }

    /// `DCM2_underdef_g_status_calc::calculate()` (0xb60640) for a point, a line, or a circle (notes section 117.6).
    /// O(1).
    ///
    /// The function reads the values X' in the state `at`, then the values X in the current state s0, and puts s0
    /// back. Each compare is `comisd` with `setnbe` or `ja`, thus a NaN gives no bit.
    ///
    /// - A point: 16 if `length(p' − p) > d`.
    /// - A circle: 16 if `length(c' − c) > d`, plus 1 if `|r' − r| > d`.
    /// - A line: 24 if `|u' × u| > a`. Else 16 if `|(q' × u) − (q × u)| > d`. The byte a5 (+60) adds the bit 8
    ///   for `u'·u < 0`, but a solve gives a5 = false. Slot 101 (`an_angular_line`) of a `DCM2_line` gives false,
    ///   thus the bit 16 stays.
    ///
    /// # Panics
    ///
    /// For a5 = true (the test of the opposite directions, not in a solve) and for the types that are not a point,
    /// a line, or a circle.
    #[must_use]
    pub fn underdefined_calculate(&mut self, g: Id<GNode>, d: f64, a: f64, at: ApplyState, a5: bool) -> i32 {
        assert!(!a5, "the opposite direction bit of calculate is not in a solve");
        if self.geometry(g).pattern.is_some() {
            return self.pattern_underdefined_calculate(g, d, a, at);
        }
        if self.geometry(g).pattern_2d.is_some() {
            return self.pattern_2d_underdefined_calculate(g, d, a, at);
        }
        if self.is_app_set(g) {
            return self.set_underdefined_calculate(g, d, a, at);
        }
        if self.geometry(g).offset.is_some() {
            return self.offset_underdefined_calculate(g, d, a, at, a5);
        }
        // The cases 5, 6, and 26 are the same entry of the jump table as the case 4: a spline or a conic (a member of a
        // rigid set) and a relative transform node.
        if matches!(
            self.geometry(g).kind,
            crate::model::kinds::GeometryKind::PARAMETRIC
                | crate::model::kinds::GeometryKind::SPLINE
                | crate::model::kinds::GeometryKind::CONIC
                | crate::model::kinds::GeometryKind::RELATIVE_TRANSFORM
        ) {
            return self.transform_underdefined_calculate(g, d, a, at);
        }
        let s0 = self.globals.apply_state;
        self.globals.apply_state = at;
        let jiggled = self.underdefined_reads(g);
        self.globals.apply_state = s0;
        let solved = self.underdefined_reads(g);
        match (jiggled, solved) {
            (Reads::Point(p1), Reads::Point(p0)) => {
                if (p1 - p0).length() > d {
                    POSITION_BIT
                } else {
                    0
                }
            }
            (Reads::Circle(c1, r1), Reads::Circle(c0, r0)) => {
                let moved = (c1 - c0).length() > d;
                let resized = (r1 - r0).abs() > d;
                (i32::from(moved) << 4) + i32::from(resized)
            }
            (Reads::Line(u1, q1), Reads::Line(u0, q0)) => {
                let offset_1 = q1.cross(u0);
                let offset_0 = q0.cross(u0);
                if u1.cross(u0).abs() > a {
                    POSITION_BIT | ANGLE_BIT
                } else if (offset_1 - offset_0).abs() > d {
                    POSITION_BIT
                } else {
                    0
                }
            }
            (Reads::Ellipse(x1), Reads::Ellipse(x0)) => super::ellipse::ellipse_underdefined_bits(x1, x0, d, a),
            _ => unreachable!("the two reads of one geometry have the same kind"),
        }
    }

    /// The cases 4, 5, 6, 10, and 26 of `DCM2_underdef_g_status_calc::calculate()` (0xb60640, the jump table entry
    /// 0xb60750) for a parametric curve of the application, a spline, a conic, and a relative transform node: the
    /// transforms of the geometry, with no callback. O(1).
    ///
    /// T' is `DCM2_geometry::transform` (0x5b4480) in the state `at`, or the identity for `at` = 0. T is the same in
    /// the current state s0. The rotation of a transform (`DCM2_transform_2d::rotation`, 0xb1a6d0) with E (manager
    /// globals +104) is 0.0 if E is more than |s| and |c|, else `atan2(s, c)`. If |rot(T') − rot(T)| ≤ a (`comisd`
    /// with `jbe` at 0xb607f9, thus a NaN takes this branch), the result is 16 if the length of the difference of the
    /// two translations is more than d, else 0. Else the result is 24.
    fn transform_underdefined_calculate(&self, g: Id<GNode>, d: f64, a: f64, at: ApplyState) -> i32 {
        let r = self.globals.resolutions;
        let read = |state: ApplyState| {
            if state.0 == 0 {
                crate::model::transform::Transform2d::IDENTITY
            } else {
                self.geometry(g).slots.read(state, r.angular, r.relative)
            }
        };
        let rotation = |t: &crate::model::transform::Transform2d| {
            if r.relative > t.s.abs() && r.relative > t.c.abs() {
                0.0
            } else {
                d3u::maths::atan2(t.s, t.c)
            }
        };
        let (jiggled, solved) = (read(at), read(self.globals.apply_state));
        if !crate::branch::jbe((rotation(&jiggled) - rotation(&solved)).abs(), a) {
            return POSITION_BIT | ANGLE_BIT;
        }
        if (jiggled.translation() - solved.translation()).length() > d {
            POSITION_BIT
        } else {
            0
        }
    }

    /// The case of the offset curves (the types 18 thru 21) of `DCM2_underdef_g_status_calc::calculate()` (0xb60640).
    /// O(1), plus the calculate of the base curve.
    ///
    /// d′ is slot 129 (`offset_distance(true)`) in the state `at`, and d₀ the same in the current state s0 (the
    /// `DCM2_apply_transforms` of `at`, then `set_value(s0)`). The bit 0x800 goes in if |d′ − d₀| > d (`comisd` with
    /// `seta`, thus a NaN gives no bit). The result is that bit plus `calculate()` of the base curve (slot 114,
    /// `offset_base`) with the same thresholds, state, and a5.
    ///
    /// # Panics
    ///
    /// For a parent that is not the base curve (an offset of an offset, task C.1ew), and for the panics of the
    /// calculate of the base.
    fn offset_underdefined_calculate(&mut self, g: Id<GNode>, d: f64, a: f64, at: ApplyState, a5: bool) -> i32 {
        let s0 = self.globals.apply_state;
        self.globals.apply_state = at;
        let jiggled = self.offset_distance(g, true);
        self.globals.apply_state = s0;
        let solved = self.offset_distance(g, true);
        let bit = if (jiggled - solved).abs() > d {
            OFFSET_DISTANCE_BIT
        } else {
            0
        };
        let base = self.offset_geometry(g).base;
        let parent = self.g_nodes[g]
            .offset_parent
            .filter(|&p| self.g_nodes[p].geometry == base)
            .unwrap_or_else(|| {
                panic!(
                    "DCM2_underdef_g_status_calc::calculate (0xb60640) of the base of an offset of an offset curve \
                     comes with task C.1ew"
                )
            });
        self.underdefined_calculate(parent, d, a, at, a5) + bit
    }

    /// `DCM2_g_node::calculate_underdefined_statuses(f, at, a3, a4, a5)` (slot 103, 0xb4c490) for the slice (notes
    /// section 117.4). O(1).
    ///
    /// t0 is the t status at +216, and tA is 2 for `at` = 0, else the t status of the slot S(at). The thresholds
    /// come from [`dist_ang_thresholds`] with (a3, f). Slot 126 (`regenerated_anywhere`) and the offset path of
    /// slot 12 of the node data give false for a point, a line, and a circle. A regenerated curve takes the supports
    /// path ([`Self::regenerated_underdefined_statuses`]) with a4 = `false`, the value of slot 102.
    #[must_use]
    pub fn calculate_underdefined_statuses(
        &mut self,
        g: Id<GNode>,
        f: bool,
        at: ApplyState,
        a3: bool,
        a5: bool,
    ) -> i32 {
        let node = &self.g_nodes[g];
        if self.geometries[node.geometry].type_bit & NOT_GEOMETRY != 0 {
            return 0;
        }
        let t0 = node.t_status[0];
        let t_at = if at.0 == 0 {
            TStatus::Exact
        } else {
            node.t_status[at.slot()]
        };
        let (d, a) = dist_ang_thresholds(self.globals.linear_accuracy, &self.globals.resolutions, t0, t_at, a3, f);
        if self.regenerated_anywhere(g) {
            return self.regenerated_underdefined_statuses(g, f, at, false, (d, a));
        }
        let bits = self.underdefined_calculate(g, d, a, at, a5);
        // An offset node with a regenerated parametric base (`a_regenerated_parametric(base, true)`, with the base of
        // slot 13 of the node data, which is the root of the offset tree) adds slot 103 of the base, with no bit 0x1000.
        if self.g_nodes[g].offset_parent.is_some() {
            assert!(
                !self.a_regenerated_parametric(self.offset_root(g), true),
                "calculate_underdefined_statuses (0xb4c490) of an offset of a regenerated parametric comes with task \
                 C.1ew"
            );
        }
        bits
    }

    /// `DCM2_g_node::set_solved_status(f, at)` (slot 102, 0xb4b960): the internal status 13 if the under-defined
    /// bits c are more than 0 (signed), else 12, and +508 = c. O(1).
    pub fn set_solved_status(&mut self, g: Id<GNode>, f: bool, at: ApplyState) {
        // Slot 102 of a public variable and of the variable of a chain is 0xb4bb30.
        if self.is_variable_g(g) {
            self.variable_g_set_solved_status(g, f, at);
            return;
        }
        if self.g_nodes[g].equal_size.is_some() {
            self.equal_scalar_set_solved_status(g, f, at);
            return;
        }
        if self.is_app_set(g) {
            self.set_set_solved_status(g, f, at);
            return;
        }
        if self.geometry(g).type_bit & NOT_GEOMETRY != 0 {
            return;
        }
        let c = self.calculate_underdefined_statuses(g, f, at, false, false);
        self.set_g_status(g, if c <= 0 { WELL_DEF } else { UNDER_DEF });
        self.g_nodes[g].underdefined = c;
    }

    /// `DCM2_equal_scalar::set_solved_status(f, at)` (slot 102, 0xb4be10) of an equal size: the internal status 12 if
    /// the value of its scalar freedom in the present state and in the state `at` agree to the distance threshold,
    /// else 13. O(1).
    ///
    /// The thresholds come from [`dist_ang_thresholds`] with t0 (+216), tA (2 for `at` = 0, else the t status of the
    /// slot S(at)), a5 = `false`, and a6 = `f`. The byte +131 of the scalar freedom of a `DCM2_equal_dist` is 0
    /// (measured with `gdb` in `b4_equal_distance`), thus the threshold is the distance d. The compare is `comisd d,
    /// |v − v'|` with `jbe` (0xb4bf30): a NaN gives 13. The status 13 writes 0x400000 into +508, and the status 12
    /// writes 0.
    pub fn equal_scalar_set_solved_status(&mut self, g: Id<GNode>, f: bool, at: ApplyState) {
        let size = self.equal_size(g);
        let (now, then) = (size.value_in(self.globals.apply_state), size.value_in(at));
        let node = &self.g_nodes[g];
        let t_at = if at.0 == 0 {
            TStatus::Exact
        } else {
            node.t_status[at.slot()]
        };
        let r = &self.globals.resolutions;
        let (d, _) = dist_ang_thresholds(self.globals.linear_accuracy, r, node.t_status[0], t_at, false, f);
        let (status, bits) = if crate::branch::jbe(d, (now - then).abs()) {
            (UNDER_DEF, EQUAL_SCALAR_UNDERDEFINED)
        } else {
            (WELL_DEF, 0)
        };
        self.set_g_status(g, status);
        self.g_nodes[g].underdefined = bits;
    }

    /// `DCM2_g_node_list::box_geometry(box, true)` (0x72c080) on one list, from the head: the nodes that are not
    /// internal add their geometry. O(n).
    fn box_list(&self, list: Id<NodeList<GNode>>, b: &mut Box2) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !self.system_node(g) {
                self.box_node(g, b);
            }
        }
    }

    /// The flag f of `set_solved_statuses` (0xb4cb55, 0xb4cf2e thru 0xb4cf6b): the box B of the resolved list (with
    /// the origin) is more than two times as large as the model box M of `initialise_accuracies`. O(n).
    ///
    /// f = M is set, B is set, `max_side(M) > Lg` (`comisd` with `jbe`, thus a NaN gives false), and
    /// `max_side(B) / max_side(M) > 2.0` (`setnbe`).
    #[must_use]
    pub fn solved_box_flag(&self, p: Id<Partition>) -> bool {
        let mut b = Box2::UNSET;
        b.add(Vec2::ZERO);
        self.box_list(self.partitions[p].resolved, &mut b);
        let m = self.globals.model_box;
        if !m.set || !b.set {
            return false;
        }
        let side_m = m.max_side();
        let side_b = b.max_side();
        if crate::branch::jbe(side_m, self.globals.linear_accuracy) {
            return false;
        }
        side_b / side_m > BOX_RATIO
    }

    /// `DCM2_idimension_system::set_solved_statuses()` (0xb4ca80) for the slice (notes section 117.2). The result is
    /// `true`. O(n).
    ///
    /// Each node of the resolved list, from the head, first gets [`Self::set_p_node_solved_status`] with the flag of
    /// [`Self::solved_box_flag`]. Then a node with the internal status 11, 12, or 13 gets [`Self::set_solved_status`]
    /// with the flag and the state of [`jiggled_state`], but a regenerated parametric
    /// ([`Self::a_regenerated_parametric`] with `false`) goes onto a stack with
    /// [`Self::add_dependent_parametrics_to_stack`]. After the walk, slot 102 runs on the stack from its bottom. The
    /// byte +2785 becomes 1.
    ///
    /// Then [`Self::set_dependent_statuses`] on the resolved list. Slot 104 of each node of the resolved list is
    /// [`Self::check_solved_status`]. The well-defined object at +304 and `group_status_correction_1` act only through
    /// a numeric computing object ([`Self::numeric_status_corrections`]). Then the p nodes of the bonds of each node
    /// ([`Self::check_p_node_solved_statuses`]). With option 10250 (`FIDENTIFY_UDS`) on, each node of the resolved list
    /// gets `DCM2_uds_check_under_defined_status` (`uds_check_under_defined_status`, module `system::uds`), with one flag for the
    /// walk.
    ///
    /// A node with a set type bit (0x4000380) gives `set_p_node_solved_status` to each member of slot 26, from the head,
    /// not to itself.
    ///
    /// # Panics
    ///
    /// For a relative transform node in a partition with p nodes (the port keeps no member list for it, task B.5),
    /// and for the panics of the called functions.
    pub fn set_solved_statuses(&mut self, p: Id<Partition>) -> bool {
        const SET_TYPE_BITS: u32 = 0x0400_0380;
        let resolved = self.partitions[p].resolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, resolved);
        if !nodes.is_empty() {
            let f = self.solved_box_flag(p);
            let post = self.globals.options.get(keys::STATUSES_MODE) == 1;
            let at = jiggled_state(self.globals.apply_state, post);
            let k = super::edit::status_slot(self.globals.apply_state.0);
            let mut stack = Vec::new();
            for &g in &nodes {
                if self.geometry(g).type_bit & SET_TYPE_BITS == 0 {
                    self.set_p_node_solved_status(g, f);
                } else if self.is_app_set(g) {
                    for m in self.set_members(g) {
                        self.set_p_node_solved_status(m, f);
                    }
                } else {
                    self.stop_at_p_nodes_in(
                        p,
                        "set_p_node_solved_status of the members of a set in set_solved_statuses",
                        0xb4_cf08,
                    );
                }
                if !matches!(self.g_nodes[g].s_status[k], 11..=13) {
                    continue;
                }
                if self.a_regenerated_parametric(g, false) {
                    self.add_dependent_parametrics_to_stack(g, &mut stack);
                } else {
                    self.set_solved_status(g, f, at);
                }
            }
            for &g in &stack {
                self.set_solved_status(g, f, at);
            }
            self.set_dependent_statuses(resolved);
            self.numeric_status_corrections(&nodes);
            for &g in &nodes {
                self.check_solved_status_of_node(g);
            }
            self.check_p_node_solved_statuses(&nodes);
            if self.globals.options.flag(IDENTIFY_UDS) {
                let mut flagged = std::collections::BTreeSet::new();
                for &g in &nodes {
                    self.uds_check_under_defined_status(g, &mut flagged);
                }
            }
        }
        self.partitions[p].solved_statuses_set = true;
        true
    }

    /// `DCM2_idimension_system::unify_statuses_after_preprocessing()` (0x6336a0), which `prune_overconstrained`
    /// (0x644410, decompiled line 2290) calls. O(n) in the nodes of the lists.
    ///
    /// Slot 34 of each s node of ten lists, in this sequence: the dimension list (+104), the system dimension list
    /// (+144), the radius list (+160), the system radius list (+152), the resolved list (+72), the unresolved list
    /// (+80), the unknown list (+56), the unresolvable list (+88), the equation list (+184), and the system equation
    /// list (+200). `DCM2_s_node_list::unify_statuses_after_preprocessing` (0x9d6700) inlines slot 34 of
    /// `DCM2_s_node` (0x9d6950, [`unify_s_statuses`]), and no class has a different slot 34. The system equation list
    /// holds the e nodes of the arc lengths.
    pub fn unify_statuses_after_preprocessing(&mut self, p: Id<Partition>) {
        let part = &self.partitions[p];
        let d_lists = [Some(part.dimensions), Some(part.system_dimensions)];
        let r_lists = [part.radii, part.system_radii];
        let g_lists = [
            Some(part.resolved),
            Some(part.unresolved),
            Some(part.unknown),
            part.plan.unresolvable,
        ];
        let equations = [part.equations, part.system_equations];
        for list in d_lists.into_iter().flatten() {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let node = &mut self.d_nodes[d];
                node.s_status = unify_s_statuses(node.s_status);
            }
        }
        for list in r_lists.into_iter().flatten() {
            for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
                let node = &mut self.r_nodes[r];
                node.s_status = unify_s_statuses(node.s_status);
            }
        }
        for list in g_lists.into_iter().flatten() {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let node = &mut self.g_nodes[g];
                node.s_status = unify_s_statuses(node.s_status);
            }
        }
        for list in equations.into_iter().flatten() {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                let node = &mut self.e_nodes[e];
                node.s_status = unify_s_statuses(node.s_status);
            }
        }
    }
}

/// The values of the compute branches that differ between `evaluate` (0x64f570) and `re_evaluate_compute`
/// (0x64f940).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ComputeBranches {
    /// The `re_evaluate` flag (+2436): compute the statuses. `evaluate` gives `true`.
    pub flag: bool,
    /// Call `initialise_step_handlers(true)` after each `reset_for_compute`: `re_evaluate_compute` does, and
    /// `evaluate` does not
    pub step_handlers: bool,
    /// The state of the jiggled compute in the pre-jiggle mode: 5 in `evaluate` and in path A of
    /// `re_evaluate_compute`
    pub pre_jiggle_state: ApplyState,
    /// The last status of `prepare`: the selector that `tidy_up` writes into +2820
    pub last: bool,
}

/// The compute branches of a partition solve (notes sections 26.1 and 117.1).
impl<F: Application> System<F> {
    /// The compute branches and the status steps of a partition solve: `evaluate` (0x64f570, the decompiled lines
    /// 68 thru 98) and `re_evaluate_compute` (0x64f940, notes section 26.1, path A steps 4 thru 6). The result is
    /// `false` after a failed step. Then the caller calls `clean_up_abort`.
    ///
    /// 1. The pre-jiggle mode (the flag, and +2786 set: option 17703 not 1): the state `pre_jiggle_state`,
    ///    `reset_for_compute(false)`, the step handlers, [`Self::jiggle_resolved_list`] and
    ///    [`Self::jiggle_unresolved_list`] (1.0), `DCM2_dynamic_root_update_non_regenerated` on the d lists,
    ///    `compute_resolved(true, false, false)`, and `check_constraints_satisfied(1, false, +2813)`.
    /// 2. All modes: the state 4, `reset_for_compute(false)`, the step handlers, and `compute_resolved(false,
    ///    false, false)`. `evaluate` also applies slot 200 (`update_bounds`) to the geometry of the resolved list,
    ///    which is empty for the slice.
    /// 3. The post mode (the flag, and +2786 clear): [`Self::compute_jiggled_from_solved`] (false) and
    ///    [`Self::set_failing_statuses_post_evaluate`].
    /// 4. `check_constraints_satisfied(2, false, false)`, [`Self::set_solved_statuses`] with the flag only,
    ///    [`Self::position_soft_references`], and [`Self::tidy_up`] with `last`.
    ///
    /// The caller must first set the solving mode, run `prepare`, `resolve_geometries`, `initialise_for_resolve` on
    /// the three g lists, and `initialise_step_handlers(true)`, and write +2786 from option 17703 (`evaluate`:
    /// `value != 1`). The apply-transforms state can be any value: the steps write 4 or `pre_jiggle_state`.
    ///
    /// Path A of `re_evaluate_compute` (0x64f940, the decompiled lines 89 thru 175) has the same steps. Without the
    /// flag, it also runs `check_constraints_satisfied(2)`, `position_soft_references`, and `tidy_up` (LABEL_48). It
    /// writes the state after `prepare` between the pre-jiggle state 5 and the state 4, thus that write has no effect.
    /// One difference: path A stops when one of the two calls of `check_constraints_satisfied` gives `false`, and
    /// `evaluate` ignores the result. This function ignores it, because the function always gives `true` in the slice.
    pub fn compute_and_statuses(&mut self, p: Id<Partition>, branches: ComputeBranches) -> bool {
        let jiggle_mode = self.partitions[p].jiggle_mode;
        if branches.flag && jiggle_mode {
            self.globals.apply_state = branches.pre_jiggle_state;
            if !self.reset_for_compute(p, false) {
                return false;
            }
            if branches.step_handlers {
                self.initialise_step_handlers(p, true);
            }
            self.jiggle_resolved_list(p, 1.0);
            self.jiggle_unresolved_list(p, 1.0);
            self.dynamic_root_update_lists(p);
            if !self.compute_resolved(p, true, false, false) {
                return false;
            }
            let complete = self.partitions[p].compute_complete;
            self.check_constraints_satisfied(p, 1, false, complete);
        }
        self.globals.apply_state = ApplyState(4);
        if !self.reset_for_compute(p, false) {
            return false;
        }
        if branches.step_handlers {
            self.initialise_step_handlers(p, true);
        }
        if !self.compute_resolved(p, false, false, false) {
            return false;
        }
        if branches.flag
            && !jiggle_mode
            && !(self.compute_jiggled_from_solved(p, false) && self.set_failing_statuses_post_evaluate(p))
        {
            return false;
        }
        self.check_constraints_satisfied(p, 2, false, false);
        if branches.flag && !self.set_solved_statuses(p) {
            return false;
        }
        self.position_soft_references(p) && self.tidy_up(p, branches.last)
    }
}

/// The writers of the public statuses (notes sections 106.6, 113, and 118).
impl<F: Application> System<F> {
    /// `DCM2_g_node::keep_worse_g_node_status(s)` (0x5edef0): +496 becomes `s` if the rank of `s` is lower, or if
    /// the two ranks are 4 (the not-consistent statuses). O(1).
    ///
    /// An old value more than 11 (unsigned) does not change. A new value more than 11 replaces an old value with a
    /// rank more than 0. The qword +96 (the dependee of `worst_dependee_g_output_status`) is null for the nodes of
    /// the slice.
    pub fn keep_worse_g_node_status(&mut self, g: Id<GNode>, s: i32) {
        let node = &mut self.g_nodes[g];
        let Some(old) = rank(&G_RANK, node.status) else { return };
        let replace = match rank(&G_RANK, s) {
            None => old > 0,
            Some(new) => new < old || (new == 4 && old == 4),
        };
        if replace {
            node.status = s;
        }
    }

    /// `DCM2_g_node::set_output_status(s)` (slot 68, 0x2771c0) and `DCM2_g_node_data::set_output_status(s)` (slot 34
    /// of the node data, 0x5de500). O(1).
    ///
    /// A fixed node that no lock fixes (`fixing_by_lock(true)`) gives `G_FIXED`, a frozen node gives `G_FROZEN`, and
    /// each other node gives `s`. Then [`Self::keep_worse_g_node_status`]. The split parent data (+112) gives no
    /// split child. O(b) in the radius bonds, for `fixing_by_lock`.
    ///
    /// A split child calls slot 68 of its parent with `s` (`DCM2_radius_g_node::set_output_status`, 0x35c8b0). An
    /// angular child has its own slot 68: refer to [`Self::angular_set_output_status`]. A linear pattern node has its
    /// own slot 68: refer to `linear_pattern_set_output_status`.
    pub fn set_output_status(&mut self, g: Id<GNode>, s: i32) {
        if self.g_nodes[g].angular.is_some() {
            self.angular_set_output_status(g, s);
            return;
        }
        if let Some(parent) = self.g_nodes[g].original {
            self.set_output_status(parent, s);
            return;
        }
        if self.geometry(g).kind == crate::model::kinds::GeometryKind::LINEAR_PATTERN {
            self.linear_pattern_set_output_status(g, s);
            return;
        }
        // Slot 68 of a 2D pattern node is `DCM2_patt2d_g_node::set_output_status` (0x7a6110).
        if self.g_nodes[g].pattern_2d.is_some() {
            self.pattern_2d_set_output_status(g, s);
            return;
        }
        self.node_data_set_output_status(g, s);
    }

    /// `DCM2_g_node_data::set_output_status(s)` (slot 34 of the node data, 0x5de500): refer to
    /// [`Self::set_output_status`]. O(1).
    ///
    /// A split child of `make_split_child` (0x9c06d0) has a `DCM2_split_child_data` at +112 (slot 2 of the data
    /// gives it), thus it gets [`Self::split_child_set_output_status`], and its own +496 does not change.
    pub fn node_data_set_output_status(&mut self, g: Id<GNode>, s: i32) {
        if let Some(&parent) = self.split_nodes.parent.get(&g) {
            self.split_child_set_output_status(g, parent, s);
            return;
        }
        let status = match self.g_nodes[g].fixed.0 {
            0 if !self.fixing_by_lock(g) => G_FIXED,
            1 => G_FROZEN,
            _ => s,
        };
        self.keep_worse_g_node_status(g, status);
    }

    /// `DCM2_split_child_data::set_output_status(s)` (0x9aef50) of the split child `g` of `parent`. O(d) in the depth
    /// of the split parents.
    ///
    /// 1. A frozen child (+140 is 1) whose original (slot 62 of the parent: the root of the split parents) is free
    ///    (+140 is 2) gives `G_FROZEN` to slot 68 of the original. The split of a rigid set makes such a child
    ///    (`split_off_one_point`, 0x962460).
    /// 2. Slot 68 of the parent ([`Self::set_output_status`]) gets `s`.
    /// 3. A child in a set (`my_set`, the member of a split of a rigid set) gives the public status of its parent
    ///    (+496) to slot 68 of the set, if that status is not 1 (`G_FIXED`) and not 2 (`G_FROZEN`).
    ///
    /// Measured with `gdb` in the `wide` model of the seed 16416 (step 20): the split child of the spline 10 is a
    /// member of the internal set of a whole lock, and the status 10 of the spline goes to the set and then to the
    /// control points (`set_set_status`).
    pub fn split_child_set_output_status(&mut self, g: Id<GNode>, parent: Id<GNode>, s: i32) {
        if self.g_nodes[g].fixed == FixedState::FROZEN {
            let original = self.split_root(parent);
            if self.g_nodes[original].fixed == FixedState::FREE {
                self.set_output_status(original, G_FROZEN);
            }
        }
        self.set_output_status(parent, s);
        if let Some(set) = self.my_set(g) {
            let status = self.g_nodes[parent].status;
            if status != G_FIXED && status != G_FROZEN {
                self.set_output_status(set, status);
            }
        }
    }

    /// `set_list_output_statuses(DCM2_g_node_list *, bool)` (0x62d610): each node of the list from the head whose
    /// slot 55 (`system(false)`) is `system` gets `set_output_status(dcm_status())`. A set (the type bits 0x4000380)
    /// then gives the same walk to its member list (slot 26). O(n) in the nodes and the members.
    fn set_list_output_statuses_g(&mut self, list: Id<NodeList<GNode>>, system: bool) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.system_node(g) == system {
                let s = self.dcm_status(g);
                self.set_output_status(g, s);
            }
            if let Some(members) = self.g_nodes[g].app_set.as_deref().map(|d| d.members) {
                self.set_list_output_statuses_g(members, system);
            }
        }
    }

    /// Slot 256 of a set g node (`DCM2_set_g_node::set_set_status`, 0x95d430). O(m) in the members.
    ///
    /// A set with no member does nothing. A free set (+140 more than 1, an unsigned compare) with the public status
    /// s (+496) that is not 10 or 11 gives s to each member with [`Self::keep_worse_g_node_status`], and also to the
    /// split parent of a member (slot 48, `parent`). A fixed or frozen set gives `G_OVER_DEFINED` (3) in the same way
    /// for the internal status 1, and `G_NOT_CHANGED` (9) for the internal status 10. Other statuses give nothing.
    ///
    /// # Panics
    ///
    /// For a set node with no member list (task B.5).
    pub fn set_set_status(&mut self, set: Id<GNode>) {
        assert!(
            self.is_app_set(set),
            "DCM2_set_g_node::set_set_status (0x95d430) of a set node with no member list comes with task B.5"
        );
        let members = self.set_members(set);
        if members.is_empty() {
            return;
        }
        let status = if (self.g_nodes[set].fixed.0 as u32) > 1 {
            let s = self.g_nodes[set].status;
            if matches!(s, 10 | 11) {
                return;
            }
            s
        } else {
            match self.s_status(set) {
                1 => G_OVER_DEFINED,
                10 => 9,
                _ => return,
            }
        };
        for m in members {
            self.keep_worse_g_node_status(m, status);
            if let Some(&parent) = self.split_nodes.parent.get(&m) {
                self.keep_worse_g_node_status(parent, status);
            }
        }
    }

    /// `DCM2_idimension_system::process_g_node_statuses()` (0x633df0): the unresolved list, then the resolved list,
    /// for the application nodes, then the same two lists for the system nodes. O(n).
    ///
    /// Then each set of the application (slot 55 `system(false)` is `false`, the type bits 0x4000380) of the
    /// unresolved list, then of the resolved list, gets slot 256 ([`Self::set_set_status`]). Then
    /// [`Self::set_p_node_statuses`] on the unresolved list and on the resolved list.
    pub fn process_g_node_statuses(&mut self, p: Id<Partition>) {
        let (resolved, unresolved) = (self.partitions[p].resolved, self.partitions[p].unresolved);
        for system in [false, true] {
            self.set_list_output_statuses_g(unresolved, system);
            self.set_list_output_statuses_g(resolved, system);
        }
        for list in [unresolved, resolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                if !self.system_node(g) && self.geometry(g).type_bit & 0x0400_0380 != 0 {
                    self.set_set_status(g);
                }
            }
        }
        self.set_p_node_statuses(p, unresolved);
        self.set_p_node_statuses(p, resolved);
    }

    /// `DCM2_v_node::dcm_status()` (0xb86180): the public d status of the internal status of the state.
    #[must_use]
    pub fn d_dcm_status(&self, d: Id<super::nodes::DNode>) -> i32 {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        crate::model::status::d_node_status_of(self.d_nodes[d].s_status[k])
    }

    /// `DCM2_v_node::set_output_status(s, flagged)` (slot 43, 0xb854d0) with slot 42 (`compute_output_status`,
    /// 0xb85600): +216 becomes `DCM2_worse_d_node_status(+216, s)`. O(1). The type 9 has its own slot 42 (task B.4).
    /// The type 13 uses [`Self::set_equal_distance_output_status`].
    ///
    /// Slot 42 of MIDPOINT (`DCM2_midpoint_d_node::compute_output_status`, 0x6e36b0) also reads the d nodes at +328
    /// and +336, if +328 is not null: the public status (+216) of the SYMMETRIC at +328, if it is not
    /// `D_BETWEEN_FIXED` (1), else that of the COINCIDENT at +336, if it is not 1, gives the worse status with the
    /// base result. Only `DCM2_midpoint_d_node::replace_star` (0x6e6610) writes +328
    /// ([`System::midpoint_symmetries`]). Measured in `b4_midpoint_points`: +328 is null.
    ///
    /// Slot 43 of a `DCM2_copy_d_node` of `copy_bond` (`DCM2_copy_d_node::set_output_status`, 0x3fe390) calls slot 43
    /// of its original (+312) with the same arguments, and the copy does not change. Measured with `gdb` in
    /// `x2_comsol_polygon` (`set_list_output_statuses` at abort 2920 of the step 538): the six copies cn 88, 87, 73,
    /// 72, 68, and 67 give the status 11 to their originals cn 11 and cn 12.
    pub fn set_d_output_status(&mut self, d: Id<super::nodes::DNode>, s: i32) {
        if let Some(&original) = self.split_nodes.copies.get(&d) {
            self.set_d_output_status(original, s);
            return;
        }
        if self.d_is_directed(d) {
            self.directed_set_output_status(d);
            return;
        }
        if self.is_normal_d(d) {
            self.normal_set_output_status(d);
            return;
        }
        let kind = self.d_nodes[d].kind;
        if kind == crate::model::kinds::ConstraintKind::EQUAL_DISTANCE {
            self.set_equal_distance_output_status(d, s);
            return;
        }
        if kind != crate::model::kinds::ConstraintKind::SYMMETRIC && self.set_pattern_output_status(d, s) {
            return;
        }
        self.d_nodes[d].status = self.d_compute_output_status(d, s);
    }

    /// Slot 42 of the d node `d` (`compute_output_status(s)`, the base 0xb85600) for the classes whose slot 43 is the
    /// base `DCM2_v_node::set_output_status` (0xb854d0), which writes the result into +216: SYMMETRIC, the arc
    /// length, the EQUAL_PARAMETER, the external equal, the equal relative transform, the equal derivative, and the
    /// MIDPOINT classes have their own slot 42, and each other class the base, the worse of +216 and `s`. O(1).
    ///
    /// Refer to [`Self::set_d_output_status`] for the classes with their own slot 43: a copy, a directed or a normal
    /// d node, an EQUAL_DISTANCE, and the d nodes of a pattern.
    #[must_use]
    pub fn d_compute_output_status(&self, d: Id<super::nodes::DNode>, s: i32) -> i32 {
        let kind = self.d_nodes[d].kind;
        if kind == crate::model::kinds::ConstraintKind::SYMMETRIC {
            return self.symmetric_compute_output_status(d, s);
        }
        if self.is_arc_length(d) {
            return self.arc_length_compute_output_status(d, s);
        }
        // Slot 42 of an EQUAL_PARAMETER d node (`DCM2_equal_parameter_d_node::compute_output_status`, 0x46aa50): the
        // base status, then with the equal parameter (+344) the status of `CSWTCH_1257` (0xb91420, the same table as
        // `CSWTCH_570`) of slot 97 of the equal parameter.
        if let Some(e) = self.p_nodes.equal_parameters.get(&d) {
            let base = worse_d_node_status(self.d_nodes[d].status, s);
            return match e.size {
                Some(size) => self.equal_size_output_status(size, base),
                None => base,
            };
        }
        if self.is_external_equal_d(d) {
            return self.external_equal_compute_output_status(d, s);
        }
        if self.equal_relative_transform_d(d).is_some() {
            return self.equal_relative_transform_compute_output_status(d, s);
        }
        if self.d_nodes[d]
            .t_d
            .is_some_and(|c| c.kind == super::t_nodes::TDKind::EqualDerivative)
        {
            // Slot 42 of `DCM2_t_equal_derivative_d_node` (0xaf4ee0).
            return self.t_equal_derivative_output_status(d, s);
        }
        if kind != crate::model::kinds::ConstraintKind::MIDPOINT {
            self.stop_at_override(d, 42);
        }
        let mut status = worse_d_node_status(self.d_nodes[d].status, s);
        // Slot 42 of an equal derivative d node (0x45f600): the base status, then with the equal size (+320) the
        // mapped status of the equal size.
        if let Some(size) = self.equal_derivative_class(d).and_then(|c| c.equal_size) {
            return self.equal_size_output_status(size, status);
        }
        if let Some(m) = self.midpoint_symmetries.get(&d).copied() {
            const D_BETWEEN_FIXED: i32 = 1;
            let symmetric = self.d_nodes[m.symmetric].status;
            if symmetric != D_BETWEEN_FIXED {
                status = worse_d_node_status(symmetric, status);
            } else {
                let coincident = m
                    .coincident
                    .expect("compute_output_status (0x6e36b0) reads the COINCIDENT at +336 of a MIDPOINT");
                let other = self.d_nodes[coincident].status;
                if other != D_BETWEEN_FIXED {
                    status = worse_d_node_status(other, status);
                }
            }
        }
        status
    }

    /// `DCM2_external_equal_d_node::compute_output_status(s)` (slot 42, 0x4bf350) of the EQUAL constraint `d` on a
    /// size. O(1).
    ///
    /// The base status is `DCM2_v_node::compute_output_status` (the worse of +216 and `s`). The internal d node
    /// (+320) gives its public status (`dcm_status`), or `D_UNKNOWN` with no internal d node. A `D_BETWEEN_FIXED`
    /// becomes `D_SOLVED` if the size (+328) is free (+140 not 0) and the two ends of the internal d node are fixed
    /// (+140 equal to 0). The result is `DCM2_worse_d_node_status` of the two. `gdb` measured the EQUAL of the `wide`
    /// model of the seed 11493: its internal distance gives `D_NOT_CONSISTENT` (5) to the EQUAL.
    #[must_use]
    pub fn external_equal_compute_output_status(&self, d: Id<super::nodes::DNode>, s: i32) -> i32 {
        const D_UNKNOWN: i32 = 0;
        const D_BETWEEN_FIXED: i32 = 1;
        const D_SOLVED: i32 = 11;
        let base = worse_d_node_status(self.d_nodes[d].status, s);
        let data = self.external_equal[&d];
        let internal = data.internal.map_or(D_UNKNOWN, |i| {
            let status = self.d_dcm_status(i);
            let [h1, h2] = self.d_nodes[i].bonds;
            let ends_fixed = [h1, h2]
                .iter()
                .all(|&h| self.g_nodes[self.bonds[h].g_node].fixed.0 == 0);
            if status == D_BETWEEN_FIXED && self.g_nodes[data.size].fixed.0 != 0 && ends_fixed {
                D_SOLVED
            } else {
                status
            }
        });
        worse_d_node_status(internal, base)
    }

    /// `set_list_output_statuses(DCM2_d_node_list *, DCM2_global_data *)` (0x648030): each d node of `list` from the
    /// head gets `set_output_status(dcm_status())`. O(n).
    fn set_list_output_statuses_d(&mut self, list: Id<NodeList<super::nodes::DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let s = self.d_dcm_status(d);
            self.set_d_output_status(d, s);
        }
    }

    /// `DCM2_v_node::reset_status()` (0xb861a0): a not-consistent status (6 thru 9), the status 10, or the status 3
    /// (`OVER_DEF`) becomes 11 (slot 29, `set_status(11, false)`). Then +216 becomes 0 (`D_UNKNOWN`) if
    /// `DCM2_at_to_sid(state)` (0x9d6c00) is 0. O(1).
    pub fn reset_d_status(&mut self, d: Id<super::nodes::DNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let node = &mut self.d_nodes[d];
        if matches!(node.s_status[k], 3 | 6..=10) {
            node.s_status[k] = 11;
        }
        if k == 0 {
            node.status = 0;
        }
    }

    /// `DCM2_d_node_list::reset_status()` (0x72df10) on the dimension list: [`Self::reset_d_status`] for each d node
    /// from the head. `DCM2_idimension_system::reset_for_compute` (0x638420) calls it. O(n).
    pub fn reset_d_statuses(&mut self, p: Id<Partition>) {
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            self.reset_d_status(d);
        }
    }

    /// `DCM2_g_node_data::inter_eq_current()` (slot 49 of the node data, 0x5de6c0): the s node +88 gets the current
    /// internal status (`current_status`, 0x9d6fe0, the slot +72), +500 = +496, and +512 = +508. Then each p node of
    /// the p node list (+184), from the head, gets `DCM2_p_node::inter_eq_current` (0x853420): +88 gets the current
    /// internal status, and +260 = +256.
    ///
    /// The node data of a spline has its own slot 49 (`DCM2_spline_g_node_data::inter_eq_current`, 0x9894e0): before
    /// the base function, each condition of the list +344, from the head, gets `DCM2_ic_node::inter_eq_current`
    /// (0x6224d0): +208 = +212.
    pub fn g_inter_eq_current(&mut self, g: Id<GNode>) {
        if let Some(spline) = self.geometry_mut(g).spline.as_deref_mut() {
            for c in &mut spline.conditions {
                c.previous_statuses[1] = c.solve_status;
            }
        }
        let node = &mut self.g_nodes[g];
        node.stored_status[1] = node.s_status[0];
        node.previous_status[0] = node.status;
        node.previous_underdefined[0] = node.underdefined;
        for p in self.p_nodes_of_g(g) {
            let node = &mut self.p_nodes.nodes[p];
            node.stored_status[1] = node.s_status[0];
            node.previous_status[1] = node.status;
        }
    }

    /// `DCM2_v_node::inter_eq_current()` (0xb86220): +88 gets the current internal status (the slot +72), and +220 =
    /// +216. Then `DCM2_dimension_data::inter_eq_current` (0x3861f0) on the data (+112):
    /// [`super::help_parameters::dimension_data_inter_eq_current`].
    pub fn d_inter_eq_current(&mut self, d: Id<super::nodes::DNode>) {
        let node = &mut self.d_nodes[d];
        node.stored_status[1] = node.s_status[0];
        node.previous_status[0] = node.status;
        super::help_parameters::dimension_data_inter_eq_current(&mut node.data);
    }

    /// `DCM2_g_node::re_initialise(a1)` (0x5e5700) for a node of the slice: +496 and +508 get (1, 0) for a fixed node
    /// that no lock fixes (`fixing_by_lock(true)`), (2, 0) for a frozen node, and (0, −1) for a free node and for a
    /// fixed node of a lock, with no copy into +504. The flag word +488 loses the bits 2, 12, and 20 (the mask
    /// 0xFFEFEFFB). O(b) in the radius bonds, for `fixing_by_lock`.
    ///
    /// The caller first gives the object at g node +336 its update ([`Self::update_geometry_object`]) if `a1` lets it.
    /// Slot 44 of the node data (`re_initialise`) has no state in the port.
    ///
    /// A numeric node first clears the byte +370 of its subdiagram (`DCM2_numerical_g_node::re_initialise`, slot
    /// 0x35d700).
    pub fn re_initialise(&mut self, g: Id<GNode>) {
        let by_lock = self.g_nodes[g].fixed == FixedState::FIXED && self.fixing_by_lock(g);
        let node = &mut self.g_nodes[g];
        if let Some(s) = node.subdiagram.as_mut() {
            s.flag_370 = false;
        }
        (node.status, node.underdefined) = match node.fixed.0 {
            0 if !by_lock => (G_FIXED, 0),
            1 => (G_FROZEN, 0),
            _ => (0, -1),
        };
        node.flags &= 0xFFEF_EFFB;
    }

    /// The status part of the incremental path of `prepare` (0x6413f0, the decompiled lines 41 thru 106; notes
    /// section 118.3): for an undone partition (`e_status` 2), [`Self::toggle_status`] first (the decompiled lines 53
    /// thru 62), then `splines_and_conics_undo_control_points(false)` on the unresolved and the resolved list
    /// (`System::splines_undo_control_points`). Then `inter_eq_current` on the unresolved, the resolved, and the unknown
    /// list, on the dimension list, on the radius list, and on the e node list. If the spline count or the conic count
    /// of the global data (+28, +32) is not 0, `splines_and_conics_inter_eq_current` on the unknown, the resolved, and
    /// the unresolved list (`System::splines_inter_eq_current`). Then `re_initialise(command != 2)` on the resolved,
    /// the unknown, and the unresolved list in the state 0: the object at g node +336 gets its update
    /// ([`Self::update_geometry_object`]) for the command 2, and for the other commands only if the incremental compute
    /// status (+2816, `any_incremental`) is 0. The system equation list and the high-level PGM list are empty in the port.
    /// The result is the selector (+2820) that `tidy_up` writes: `true` if `e_status` is 1, or if it is 3 and the
    /// command is 2. O(n).
    pub fn incremental_statuses(&mut self, p: Id<Partition>, command: i32) -> bool {
        let e_status = self.partitions[p].e_status;
        let partition = &self.partitions[p];
        let (unknown, resolved, unresolved) = (partition.unknown, partition.resolved, partition.unresolved);
        for list in [unresolved, resolved, unknown] {
            self.check_incremental_splines(list);
        }
        if e_status == 2 {
            self.toggle_status(p);
            self.splines_undo_control_points(unresolved);
            self.splines_undo_control_points(resolved);
        }
        self.inter_eq_current(p);
        let counts = &self.partitions[p].global_data;
        if counts.splines != 0 || counts.conics != 0 {
            for list in [unknown, resolved, unresolved] {
                self.splines_inter_eq_current(list);
            }
        }
        let state = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let update = command == 2 || self.partitions[p].incremental_status == 0;
        // `DCM2_g_node_list::re_initialise` (0x726190) also walks the member list of a set, after the set.
        for list in [resolved, unknown, unresolved] {
            for g in self.g_list_tree(list) {
                if update {
                    self.update_geometry_object(g);
                }
                self.re_initialise(g);
            }
        }
        self.globals.apply_state = state;
        e_status == 1 || (e_status == 3 && command == 2)
    }

    /// `DCM2_idimension_system::inter_eq_current()` (0x638240): `inter_eq_current` on the unresolved, the resolved, and
    /// the unknown list, on the dimension list, on the radius list, and on the e node list (+184,
    /// [`Self::e_list_inter_eq_current`]), then on the high-level PGM list (+2392, `high_level_inter_eq_current`). O(n).
    pub fn inter_eq_current(&mut self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        let (unknown, resolved, unresolved) = (partition.unknown, partition.resolved, partition.unresolved);
        // `DCM2_g_node_list::inter_eq_current` (0x72a8f0) also walks the member list of a set, after the set.
        for list in [unresolved, resolved, unknown] {
            for g in self.g_list_tree(list) {
                self.g_inter_eq_current(g);
            }
        }
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            self.d_inter_eq_current(d);
        }
        // `DCM2_r_node_list::inter_eq_current` (0x72ee20) on the radius list (+160): `DCM2_v_node::inter_eq_current`, as
        // for a d node.
        if let Some(radii) = self.partitions[p].radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &mut self.r_nodes[r];
                node.stored_status[1] = node.s_status[0];
                node.previous_status[0] = node.status;
                super::help_parameters::dimension_data_inter_eq_current(&mut node.data);
            }
        }
        self.e_list_inter_eq_current(p);
        self.high_level_inter_eq_current(p);
    }

    /// `DCM2_idimension_system::process_statuses(a1, a1 == 0, 1, 1)` (0x6480f0), as `tidy_up` calls it (notes
    /// sections 74.3 and 118.2). The result is the OR of the results of `correct_pruned_output_status`
    /// (0x4154f0, in `system/midpoint.rs`). O(n).
    ///
    /// 1. Only for a1 = 0: [`Self::any_overdefined`]. For an over-defined partition, the selection of the constraint
    ///    loops: [`Self::use_constraint_loops_for_od_statuses`] and [`Self::collect_constraint_loops`] with 0, 1, and
    ///    2, and the angle loops of step 3 become possible (the argument a2). Then `correct_pruned_status` on each d
    ///    node, which acts only on the internal statuses 14 and 15. Then [`Self::set_loop_statuses`] if the loops of
    ///    the kind 0 or 1 are permitted.
    /// 2. `set_list_output_statuses` on the dimension list (+104), the system dimension list (+144), and the dimension
    ///    list again. The e lists (+184, +200) are empty. Then [`Self::process_g_node_statuses`]. Then, because a3 is
    ///    true, [`Self::set_ic_node_statuses`] on the unresolved and then on the resolved list.
    /// 3. For the angle loops: [`Self::process_overdefined_angle_loops`] if a node of the list +104 or +144 has the
    ///    public status 3 after step 2.
    /// 4. The r lists (+160, +152): `set_list_output_statuses_r`. Then `correct_pruned_output_status` on
    ///    each d node of the dimension list (+104), from the head: `compute_pruned_output_status` needs two passive
    ///    bonds. Then the lock statuses.
    ///
    /// # Panics
    ///
    /// For the path with the loops of the three kinds (option 1038700, the decompiled lines 281 thru 362) and for a
    /// pruned or redundant d node (`equivalence_chain`): task K.2.
    pub fn process_statuses(&mut self, p: Id<Partition>, a1: i32) -> bool {
        self.process_statuses_with(p, a1, a1 == 0, true, true)
    }

    /// `DCM2_idimension_system::process_statuses(a1, a2, a3, a4)` (0x6480f0) with the four arguments. Refer to
    /// [`Self::process_statuses`] for the steps. `a2` permits the angle loops of step 3, and only for a1 = 0. `a3`
    /// adds [`Self::set_ic_node_statuses`] after [`Self::process_g_node_statuses`]. Without `a4`, the r lists of step
    /// 4 get their output statuses before [`Self::process_g_node_statuses`] (the decompiled lines 154 thru 180), else
    /// after the angle loops. `autodim_evaluate` (0x2a5d00) gives (0, false, true, false). O(n).
    ///
    /// # Panics
    ///
    /// As [`Self::process_statuses`].
    pub fn process_statuses_with(&mut self, p: Id<Partition>, a1: i32, a2: bool, a3: bool, a4: bool) -> bool {
        let dimensions = self.partitions[p].dimensions;
        let mut angle_loops = false;
        if a1 == 0 {
            let mut loops = false;
            if self.any_overdefined(p) {
                angle_loops = a2;
                let kinds = [0, 1, 2]
                    .map(|kind| self.use_constraint_loops_for_od_statuses() && self.collect_constraint_loops(p, kind));
                assert!(
                    !kinds[2],
                    "the status path of process_statuses with the loops of the three kinds (0x6484c0) comes with task K.2"
                );
                loops = kinds[0] || kinds[1];
            }
            for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
                self.correct_pruned_status(d);
            }
            if loops {
                self.set_loop_statuses(p);
            }
        }
        let system_dimensions = self.partitions[p].system_dimensions;
        for list in [dimensions, system_dimensions, dimensions] {
            self.set_list_output_statuses_d(list);
        }
        self.set_e_output_statuses(p);
        if !a4 {
            self.set_list_output_statuses_r(p);
        }
        self.process_g_node_statuses(p);
        if a3 {
            let (resolved, unresolved) = (self.partitions[p].resolved, self.partitions[p].unresolved);
            self.set_ic_node_statuses(unresolved);
            self.set_ic_node_statuses(resolved);
        }
        if angle_loops && (self.any_overdefined_d(dimensions) || self.any_overdefined_d(system_dimensions)) {
            self.process_overdefined_angle_loops(p);
        }
        if a4 {
            self.set_list_output_statuses_r(p);
        }
        let mut again = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            again |= self.correct_pruned_output_status(d);
        }
        self.process_lock_statuses(p);
        again
    }

    /// Step 4 of `process_statuses` (task G.7, the decompiled lines 215 to 240): each r node of the radius list (+160)
    /// and then of the system radius list (+152), from the head, gets slot 43 (`DCM2_v_node::set_output_status`,
    /// 0xb854d0) with `dcm_status()` (0xb86180). The system radius list holds the r node of a radius drag
    /// ([`Self::set_drag_radius`]), a plain `DCM2_r_node` with the same slot 43. O(n).
    fn set_list_output_statuses_r(&mut self, p: Id<Partition>) {
        for list in [self.partitions[p].radii, self.partitions[p].system_radii]
            .into_iter()
            .flatten()
        {
            self.set_r_list_output_statuses(list);
        }
    }

    /// The walk of one r list in step 4 of `process_statuses` (0x6480f0): slot 43 with `dcm_status()` on each r node
    /// from the head. A lock r node has its own slot 43 (0x93eb40), and so has a `DCM2_int_patt_val_r_node`
    /// ([`Self::int_patt_val_set_output_status`]). O(n) in the length of the list.
    pub(crate) fn set_r_list_output_statuses(&mut self, list: Id<NodeList<RNode>>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
            let s = crate::model::status::d_node_status_of(self.r_nodes[r].s_status[k]);
            if self.int_patt_val_set_output_status(r, s) {
                continue;
            }
            let node = &mut self.r_nodes[r];
            if node.lock.is_some() {
                // Slot 43 of a lock r node is its own function (0x93eb40).
                self.set_lock_output_status(r, s);
                continue;
            }
            if node.conic_circular.is_some() {
                self.set_conic_circular_output_status(r);
                continue;
            }
            node.status = worse_d_node_status(node.status, s);
        }
    }

    /// `DCM2_conic_circular_r_node::set_output_status(s, flagged)` (slot 43, 0x93e6a0) of the r node `r`. The argument
    /// `s` has no reader. O(1).
    ///
    /// 1. v is the internal status of `r` (`DCM2_s_node::status`) and N is `r`. The e node (+256) and then the
    ///    MIDPOINT d node (+264), if each is not null, replace v and N when their internal status is less than v
    ///    (signed).
    /// 2. `DCM2_v_node::set_output_status(dcm_status(N))` (0xb854d0): +216 of `r` becomes the worse of +216 and the
    ///    public status of v.
    /// 3. If v is 3 or less, slot 29 of the conic g (the node of the list of the radius bond, +120) gets v
    ///    (`set_status(v, false)`).
    pub(crate) fn set_conic_circular_output_status(&mut self, r: Id<RNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let internal = self.r_nodes[r]
            .conic_circular
            .expect("slot 43 (0x93e6a0) of a conic circular r node");
        let mut v = self.r_nodes[r].s_status[k];
        if let Some(e) = internal.equation
            && self.e_nodes[e].s_status[k] < v
        {
            v = self.e_nodes[e].s_status[k];
        }
        if let Some(d) = internal.midpoint
            && self.d_nodes[d].s_status[k] < v
        {
            v = self.d_nodes[d].s_status[k];
        }
        let s = crate::model::status::d_node_status_of(v);
        let node = &mut self.r_nodes[r];
        node.status = worse_d_node_status(node.status, s);
        if v <= 3 {
            let g = self.radius_bond_owner(r);
            self.set_g_status(g, v);
        }
    }

    /// `DCM2_idimension_system::set_failing_statuses_post_evaluate()` (0x638890) for the slice. The result is `true`.
    /// O(n).
    ///
    /// 1. Slot 53 (`reset_positioned`) of each node of the resolved list: slot 6 of the split data. The split child
    ///    data (0x9b0690) clears the positioned byte ([`Self::reset_positioned`]). Measured with `gdb` in the
    ///    generated CAD model 17898: the two children of the model get the reset before slot 71.
    /// 2. `passify_transient_bonds` on the resolved list ([`Self::passify_transient_bonds_of_list`]), then slot 214
    ///    (`activate_transient_bonds`) on each node. A resolved set activates its supports
    ///    ([`Self::set_activate_transient_bonds`]). A variable g node has its own slot (0xb7d5d0): refer to
    ///    [`Self::public_variable_activate_transient_bonds`] and [`Self::chain_variable_activate_transient_bonds`].
    ///    The original does not call this function in `x2_comsol_params` (measured with `gdb`), thus the two slots of a
    ///    variable here come from the reading of the code only. The slot of each other node ([`Self::g_activate_transient_bonds`]) changes only an internal
    ///    equal distance. The nodes of the slice have no member list.
    /// 3. In the same walk, a node with the internal status 9 (`NOT_CONSISTENT_PENDING`) gets slot 71
    ///    ([`Self::set_uncomputed_statuses`] with `true`) and slot 105 (`rigid_scalable_conic_status_correction`,
    ///    no body for a plain node). Only a failure of the normal compute in the post mode gives the status 9.
    pub fn set_failing_statuses_post_evaluate(&mut self, p: Id<Partition>) -> bool {
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            self.reset_positioned(g);
        }
        self.passify_transient_bonds_of_list(resolved);
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            self.activate_transient_bonds_of_node(g);
            if self.s_status(g) == super::failure::NOT_CONSISTENT_PENDING {
                self.set_uncomputed_statuses(g, true);
            }
        }
        true
    }

    /// `DCM2_idimension_system::check_constraints_satisfied(a1, a2, a3)` (0x6389b0). The result is `true`. O(1).
    ///
    /// The manager globals byte +408 (a journal replay) is 0, and no journal file is open. The byte b of the
    /// manager globals +232 goes into the partition byte +2804, and b = 0 returns at once (0x638a1d). The default of
    /// b is 0 (the byte at 0xb98680), and only the backdoor `DCM2_please_check_constraints` (0x2adff0) sets it. The
    /// third argument is never read: the function reads the byte +2813 itself. The machine code (0x6389be to
    /// 0x638a1d) agrees: the byte +408, then `jfile`, then the byte +232.
    ///
    /// # Panics
    ///
    /// For the byte +232 set ([`super::Globals::please_check_constraints`]): the test of the constraints after
    /// 0x638a1f comes with task S.3.
    pub fn check_constraints_satisfied(&mut self, p: Id<Partition>, a1: i32, a2: bool, a3: bool) -> bool {
        let _ = (a1, a2, a3);
        let check = self.globals.please_check_constraints;
        self.partitions[p].check_constraints = check;
        assert!(
            !check,
            "the test of the constraints in check_constraints_satisfied (0x6389b0) with the manager globals byte +232 \
             comes with task S.3"
        );
        true
    }

    /// `DCM2_idimension_system::post_solve_satisfied(null)` (0x63b640). The result is `false` if a node is not
    /// satisfied. O(n).
    ///
    /// 1. Each d node of the dimension list (+104) that has an active bond (slot 106, `passive`, is `false`) gets the
    ///    gate of [`Self::satisfied_gate`]. Then slot 107 ([`Self::d_node_satisfied`]) and, if it is `true`,
    ///    [`Self::split_satisfied`]. If the two are not `true`, the node is not satisfied.
    /// 2. Each d node with two passive bonds gets the same gate and slot 107, but no `split_satisfied`.
    /// 3. Each r node of the radius list (+160) with the public status 11 gets slot 107 ([`Self::r_node_satisfied`]).
    /// 4. The e nodes: [`Self::post_solve_satisfied_equations`]. The slice has no spline.
    ///
    /// A d node that is not satisfied gives the result `false`. Then g1 gets slot 72
    /// ([`Self::not_changed`]`(g1, true, g2, true, null)`), and the d node gets the internal status 8: slot 29
    /// (`set_status(8, 0)`) after the solvability state 2, else slot 30 ([`Self::set_worse_d_status`]). An r node
    /// that is not satisfied gives `false`, `not_changed(g, false, null, false, null)` of the g node of the list of its
    /// radius bond (`*(*(r +120) +8) +24`, a position child after `split_position`), and slot 30 with 8. Option 1000570 (`FCORRECT_BETWEEN_RIGID_STATUSES`, default 0) with the unusable bit (+228 0x40) gives a
    /// different path in the loops 2 and 3.
    ///
    /// A part child has no cache, thus the measure of its d node calls the application. Each measure records these
    /// reads in its sequence (refer to [`Self::d_node_satisfied`]).
    ///
    /// # Panics
    ///
    /// For option 1000570 with an unusable node that is not satisfied (task L.3), and for the panics of the measures.
    pub fn post_solve_satisfied(&mut self, p: Id<Partition>) -> bool {
        use crate::model::kinds::ConstraintKind;
        const NOT_SATISFIED: i32 = 8;
        const UNUSABLE_OPTION: i32 = 1_000_570;
        use dcm_types::enums::MAndEOutcome;
        let mut result = true;
        // The outcome argument of a move: 0 (`DCM_M_AND_E_SOLVED`) at the start, and 2 (`DCM_M_AND_E_FAILED`) for
        // each node that is not solved (`solved(false)`, the statuses 1, 2, and 11) or not satisfied.
        let with_outcome = self.post_solve_outcome.is_some();
        if with_outcome {
            self.post_solve_outcome = Some(MAndEOutcome::Solved);
        }
        let solved = |status: i32| matches!(status, 1 | 2 | D_SOLVED);
        let dimensions = self.partitions[p].dimensions;
        for two_passive in [false, true] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
                let [h1, h2] = self.d_nodes[d].bonds;
                if (self.bonds[h1].passive && self.bonds[h2].passive) != two_passive {
                    continue;
                }
                let Some(state_2) = self.satisfied_gate(d) else {
                    if with_outcome && !solved(self.d_nodes[d].status) {
                        self.post_solve_outcome = Some(MAndEOutcome::Failed);
                    }
                    continue;
                };
                if !matches!(
                    self.d_nodes[d].kind,
                    ConstraintKind::SYMMETRIC | ConstraintKind::EQUAL_DISTANCE
                ) && !self.p_nodes.equal_parameters.contains_key(&d)
                {
                    self.stop_at_override(d, 107);
                }
                let satisfied = self.d_node_satisfied(d) && (two_passive || self.split_satisfied(d));
                if satisfied {
                    continue;
                }
                assert!(
                    !(two_passive && self.globals.options.flag(UNUSABLE_OPTION) && self.d_nodes[d].unusable),
                    "slot 43 of an unusable d node in post_solve_satisfied (0x63b640) with option 1000570 comes with \
                     task L.3"
                );
                result = false;
                if with_outcome {
                    self.post_solve_outcome = Some(MAndEOutcome::Failed);
                }
                let [g1, g2] = [h1, h2].map(|h| self.bonds[h].g_node);
                self.not_changed(g1, true, Some(g2), true, None);
                if state_2 {
                    self.set_d_status(d, NOT_SATISFIED);
                } else {
                    self.set_worse_d_status(d, NOT_SATISFIED);
                }
            }
        }
        if let Some(radii) = self.partitions[p].radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                if self.r_nodes[r].status != D_SOLVED {
                    if with_outcome && !solved(self.r_nodes[r].status) {
                        self.post_solve_outcome = Some(MAndEOutcome::Failed);
                    }
                    continue;
                }
                if self.r_node_satisfied(r) {
                    continue;
                }
                if with_outcome {
                    self.post_solve_outcome = Some(MAndEOutcome::Failed);
                }
                assert!(
                    !self.globals.options.flag(UNUSABLE_OPTION),
                    "an r node that is not satisfied in post_solve_satisfied (0x63b640) with option 1000570 comes \
                     with task L.3"
                );
                result = false;
                let g = self.radius_bond_owner(r);
                self.not_changed(g, false, None, false, None);
                self.set_worse_r_status(r, NOT_SATISFIED);
            }
        }
        if !self.post_solve_satisfied_equations(p) {
            result = false;
        }
        if with_outcome && let Some(list) = self.partitions[p].equations {
            let unsolved = nodes_of(&self.e_nodes, &self.e_lists, list)
                .into_iter()
                .any(|e| !solved(self.e_nodes[e].status));
            if unsolved {
                self.post_solve_outcome = Some(MAndEOutcome::Failed);
            }
        }
        result
    }

    /// The gate of slot 107 in the two d loops of `post_solve_satisfied` (0x63b640). The result is `None` if the d node
    /// gets no test, else `Some(true)` for the solvability state 2. O(1).
    ///
    /// Slot 276 (`constraint_solvability_state(0, 0, 0)`) gives the state s (an unsigned compare). The state 2 gives
    /// the test. A state 0 or 1 with t nodes (`use_t_nodes` of the partition of the d node) gives no test. Each other
    /// state gives the test only for the public status 11 (`D_SOLVED`). The argument of the original is null, thus a
    /// different status writes no outcome.
    #[must_use]
    pub fn satisfied_gate(&self, d: Id<super::nodes::DNode>) -> Option<bool> {
        let state = self.constraint_solvability_state(d, 0) as u32;
        if state == 2 {
            return Some(true);
        }
        if state <= 1 && self.use_t_nodes(self.partition_of_d(d)) {
            return None;
        }
        (self.d_nodes[d].status == D_SOLVED).then_some(false)
    }

    /// `DCM2_d_node_list::verify_support_statuses()` (0x72e5d0) on the dimension list: [`Self::verify_d_support`] on
    /// each d node from the head. The result is `false` if one call gives `false`, and the walk does not stop there.
    /// O(n).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::reset_transform`].
    pub fn verify_support_statuses(&mut self, p: Id<Partition>) -> bool {
        let dimensions = self.partitions[p].dimensions;
        let mut result = true;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            if !self.verify_d_support(d) {
                result = false;
            }
        }
        result
    }

    /// `DCM2_d_node::verify_support_statuses()` (0x412cd0). O(1).
    ///
    /// A d node with the public status 3 (`D_OVER_DEFINED`) reads the public statuses (+496) of its two ends g1 (+256)
    /// and g2 (+264). Then each end gets [`Self::keep_worse_g_node_status`] with `G_OVER_DEFINED`, also a fixed end.
    /// An end with an old status that is not 3 then gets [`Self::reset_transform_if_overdefined`]. A `true` result of
    /// g1 makes the result `false`. A `true` result of g2 returns `false` at once.
    ///
    /// The constructors write the g nodes of the two bonds into +256 and +264, and only `replace_ref` (0x403150)
    /// changes them. A trace of the original under `gdb` measures the g node of the first bond at +256 in
    /// `k2c_over_defined` and `o4_tangent_circles`. For a bond on a split child, the reference is the parent (refer to
    /// `reference_ends`).
    pub fn verify_d_support(&mut self, d: Id<super::nodes::DNode>) -> bool {
        if self.d_nodes[d].status != D_OVER_DEFINED {
            return true;
        }
        let [g1, g2] = self.reference_ends(d);
        let (old1, old2) = (self.g_nodes[g1].status, self.g_nodes[g2].status);
        self.keep_worse_g_node_status(g1, G_OVER_DEFINED);
        self.keep_worse_g_node_status(g2, G_OVER_DEFINED);
        let mut result = true;
        if old1 != G_OVER_DEFINED {
            result = !self.reset_transform_if_overdefined(g1);
        }
        if old2 != G_OVER_DEFINED && self.reset_transform_if_overdefined(g2) {
            return false;
        }
        result
    }

    /// `reset_transform_if_overdefined(g)` (0x400290). The result is `true` if the function resets the transform.
    /// O(1).
    ///
    /// The result is `false` for a geometry type that is not 0, 1, 2, or 12 (an unsigned compare with 2), for a fixed
    /// node (+140 is 0), and for a public status (+496) that is not 3 (`G_OVER_DEFINED`). A trace of the original
    /// under `gdb` measures each call of `k2c_over_defined`, `o4_tangent_circles`, and `k2_over_defined_point` on a
    /// fixed end.
    ///
    /// Else a copy of slot 0 of the geometry (+56) gets `am_i_identity(E, Lg)` (0xb1a0c0), with E the relative
    /// resolution (manager globals +104, through the g node +64) and Lg the linear accuracy (+88 of the g2 globals at
    /// the geometry +8, not the linear resolution of the manager globals). The identity gives `false`. Else slot 27
    /// (`DCM2_geometry::reset_transform(false)`, [`Self::reset_transform`]) and the result `true`.
    ///
    /// Measured with `gdb` in the 23rd evaluation of the COMSOL model of the seed 13832: Lg is 6.155545197248773e-13,
    /// and the translation (1.0969e-13, 3.5385e-12) of a point of a resolved set is not the identity, thus the
    /// transform goes back to the identity and the point sends no `transform`.
    pub fn reset_transform_if_overdefined(&mut self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        let node = &self.g_nodes[g];
        if !(kind == 12 || (kind as u32) <= 2) || node.fixed == FixedState::FIXED || node.status != G_OVER_DEFINED {
            return false;
        }
        let (epsilon, accuracy) = (self.globals.resolutions.relative, self.globals.linear_accuracy);
        if self.geometry(g).slots.slots[0].am_i_identity(epsilon, accuracy) {
            return false;
        }
        self.reset_transform(g, false);
        true
    }

    /// `DCM2_d_node_list::fix_inverted_roots()` (0x72ddc0) on the dimension list and the system dimension list. O(1)
    /// in the port.
    ///
    /// `DCM2_fix_inverted_roots` (0x4615a0) rebuilds the circle root at d node +244 when it has the bit 0x40 and the
    /// two ends have no help point. The port does not keep the circle root of a d node, thus the function has no effect.
    /// TODO(task G.7): port `DCM2_fix_inverted_roots` with the circle roots of the d node.
    pub fn fix_inverted_roots(&mut self, p: Id<Partition>) {
        let _ = p;
    }

    /// `angle_underconstrained_line(line)` (0x62e570): a line with no split parent (slot 48), no active constraint
    /// function, the global fixed state 2 (free), and no set, whose active bonds (`store_all_active`) are none, or one
    /// COINCIDENT bond to a point. O(b) in the bonds of the line.
    ///
    /// Only the active bonds count: measured with `gdb` in the api seed 3603 (`DCM_autodimension2`), the lines 11 and
    /// 15 have an angle and two coincidences, and after the solve each gets the bit 0x10000 at +488.
    fn angle_underconstrained_line(&self, g: Id<GNode>) -> bool {
        if self.split_parent(g).is_some()
            || self.n_active_cf(g) != 0
            || self.global_fixed_state(g) != 2
            || self.my_set(g).is_some()
        {
            return false;
        }
        let bonds = self.active_bonds(g);
        let Some(&top) = bonds.last() else { return true };
        let h = &self.bonds[top];
        let partner_is_point = h
            .pair
            .is_some_and(|pair| self.geometry(self.bonds[pair].g_node).kind.0 == 0);
        self.d_nodes[h.d_node].kind == crate::model::kinds::ConstraintKind::COINCIDENT
            && partner_is_point
            && bonds.len() == 1
    }

    /// `DCM2_idimension_system::mark_angle_underdefined()` (0x635280): each line of the resolved list for which
    /// `angle_underconstrained_line` is true gets the bit 0x10000 at +488. `tidy_up` inlines the same loop. O(n·b).
    pub fn mark_angle_underdefined(&mut self, p: Id<Partition>) {
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            if self.geometry(g).kind.0 == 1 && self.angle_underconstrained_line(g) {
                self.g_nodes[g].flags |= 0x1_0000;
            }
        }
    }

    /// `DCM2_idimension_system::tidy_up(null, last, null)` (0x6486b0) (notes sections 26.3 and 118). The result is
    /// `true`. O(n).
    ///
    /// 1. The selector (+2820) gets `last`. The globals byte +248 is 1 (the default), thus the transforms of the
    ///    nodes that fail stay.
    /// 2. `process_statuses(0, 1, 1, 1)`, then `set_last_apply_transforms(state)`. Then the regenerate and the store of
    ///    the splines (`tidy_up_regenerate` in `system/spline_regenerate.rs`). `fix_inverted_roots` on the dimension
    ///    list and the system dimension list. Then each node of the resolved list for which slot 124
    ///    (`numerical_g_node`) is not null gives its subdiagram to [`crate::numeric::subdiagram::Subdiagram::restore_num_occ_statuses`].
    /// 3. `process_statuses(1)` and `process_statuses(2)` while the result is `true` or `post_solve_satisfied` is
    ///    `false`. Option 17201 with `verify_support_statuses` and `post_solve_satisfied` false gives
    ///    `process_statuses(3)`. [`Self::post_solve_satisfied`] gives `false` only for a node that is not satisfied.
    /// 4. `process_excitation_comps` (0x6343b0) on the unresolvable list (+88) and the unresolved list (+80) acts only
    ///    on a node that is not fixed and has an x2d freedom (slot 356). The base `DCM2_g_node::x2d_freedom`
    ///    (0x2777a0) gives +480, which only the constructor (0x5e4ee0) and `construct` (0x5e38d0) write, with null.
    ///    Only `DCM2_p_node::x2d_freedom` (0x859120) gives an object, and the p node constructor of the port stops
    ///    (`system/p_node.rs`). Thus the function has no effect in the port. Measured with `gdb`: the two lists are
    ///    empty in each call of the four ellipse scenarios. Then `update_help_points` (`system/ellipse.rs`). A line of
    ///    the resolved list for which `angle_underconstrained_line` is true gets the bit 0x10000 at +488.
    /// 5. `e_status` (+2788) becomes 1 and the last `e_status` (+2792) its old value. The cache status becomes 3.
    ///    `reset_drag_and_move_arrays(true)` deletes the drag arrays. The caches of the parametric curves go off, and
    ///    `switch_off_temp_t_nodes` clears the temporary t nodes. The watermark and the byte "eqd resolution issues"
    ///    become 0, and +2796 becomes 1.
    pub fn tidy_up(&mut self, p: Id<Partition>, last: bool) -> bool {
        self.tidy_up_with_output(p, last);
        true
    }

    /// [`Self::tidy_up`] with its first output (v14 in the decompiled text): `true` if the loop of
    /// `process_statuses(1)` and `process_statuses(2)` ran, or if option 17201 gave `process_statuses(3)`. Its start
    /// value is the negation of `regenerate_all_splines_and_conics`, which is `true` with no spline or conic. `drag`
    /// (0x438850) gives `DCM_DRAG_FAILED` for `true`. O(n).
    pub fn tidy_up_with_output(&mut self, p: Id<Partition>, last: bool) -> bool {
        self.partitions[p].selector = last;
        let mut again = self.process_statuses(p, 0);
        self.globals.last_apply_state = self.globals.apply_state;
        let regenerated = self.tidy_up_regenerate(p);
        self.fix_inverted_roots(p);
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            if let Some(s) = self.g_nodes[g].subdiagram.as_mut() {
                s.restore_num_occ_statuses();
            }
        }
        // v10 of the decompiled text: the negation of `regenerate_all_splines_and_conics`.
        let mut failed = !regenerated;
        let mut pass = 0;
        loop {
            // The original uses a bitwise OR, thus `post_solve_satisfied` runs also when `again` is true.
            let unsatisfied = !self.post_solve_satisfied(p);
            if !(again || unsatisfied) {
                break;
            }
            failed = true;
            pass += 1;
            again = self.process_statuses(p, pass);
            if pass == 2 {
                break;
            }
        }
        if self.globals.options.flag(keys::RESET_XFORM_ON_SOME_OD)
            && !self.verify_support_statuses(p)
            && !self.post_solve_satisfied(p)
        {
            failed = true;
            self.process_statuses(p, 3);
        }
        // The outcome of a move: `DCM_M_AND_E_SOLVED` becomes `DCM_M_AND_E_SOLVED_EXACTLY` with `solved_exactly`.
        if self.post_solve_outcome == Some(dcm_types::enums::MAndEOutcome::Solved) && self.solved_exactly(p) {
            self.post_solve_outcome = Some(dcm_types::enums::MAndEOutcome::SolvedExactly);
        }
        self.update_help_points(p);
        self.mark_angle_underdefined(p);
        let partition = &mut self.partitions[p];
        partition.last_e_status = partition.e_status;
        partition.e_status = 1;
        if self.globals.cache_status != 3 {
            self.globals.cache_status = 3;
        }
        self.reset_drag_and_move_arrays(p);
        // `DCM2_g_node_list::disable_cacheing` (0x72c1e0) on the lists +56, +72, and +80 (decompiled lines 152 thru
        // 154).
        self.disable_parametric_cacheing(p);
        self.switch_off_temp_t_nodes();
        let partition = &mut self.partitions[p];
        partition.unambiguous_watermark = false;
        partition.eqd_resolution_issues = false;
        partition.tidied = true;
        partition.undo_position = 1;
        failed
    }

    /// `DCM2_idimension_system::reset_changed_status(a1, a2)` (0x65a2d0). O(n).
    ///
    /// Nothing changes if the changed status (+2776) is 0. With `a1`, the status 2 becomes 0 and 3 becomes 1. Else,
    /// with `a2`, it becomes 4. Else each node of the resolved list loses the bit 0 of +488, and the status becomes
    /// 0. Each path except "no change" also calls [`Self::reset_changed`]: `reset_changed(true)` for the statuses 2 and
    /// 3 with `a1`, else `reset_changed(false)`. With `a1`, the other statuses do not call it. The last path also
    /// writes 0 into the incremental compute status (+2816).
    pub fn reset_changed_status(&mut self, p: Id<Partition>, a1: bool, a2: bool) {
        let status = self.partitions[p].changed_status;
        if status == 0 {
            return;
        }
        let new = if a1 {
            match status {
                2 | 3 => {
                    self.reset_changed(p, true);
                    status - 2
                }
                other => other,
            }
        } else if a2 {
            self.reset_changed(p, false);
            4
        } else {
            let resolved = self.partitions[p].resolved;
            for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                self.g_nodes[g].flags &= !1;
            }
            self.partitions[p].incremental_status = 0;
            self.reset_changed(p, false);
            0
        };
        self.partitions[p].changed_status = new;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::move_to_list;
    use crate::model::transform::Transform2d;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// The unify rule of 0x9d6950, with the measured statuses of the constraint balance (step 25) of
    /// `p4_linear_pattern`: the point 3 goes from [12, 13, 11] to [13, 13, 13], and the fixed point 2 and line 1 from
    /// [12, 11, 11] to [12, 12, 12]. The ranks of the jump tables put 16 first and 2 last.
    #[test]
    fn the_unify_gives_the_three_slots_the_status_of_the_higher_rank() {
        assert_eq!(unify_s_statuses([12, 13, 11]), [13; 3]);
        assert_eq!(unify_s_statuses([12, 11, 11]), [12; 3]);
        assert_eq!(unify_s_statuses([16, 1, 11]), [1; 3]);
        assert_eq!(
            unify_s_statuses([2, 0, 11]),
            [2; 3],
            "the rank of 2 (26) is more than the rank of 0 (23)"
        );
        assert_eq!(
            unify_s_statuses([5, 4, 11]),
            [4; 3],
            "the rank of 4 (22) is more than the rank of 5 (21)"
        );
        assert_eq!(unify_s_statuses([1, 16, 11]), [1; 3]);
        assert_eq!(
            unify_s_statuses([-1, 3, 11]),
            [3; 3],
            "a negative status is its own rank"
        );
    }

    /// A split child of `make_split_child` gives its output status to its parent (0x9aef50), and its own +496 does not
    /// change. Measured in `c8_over_defined_rectangle` after step 62: the split child of the fixed point 1 has the
    /// status 0 in the unresolved list, and the point 1 keeps `G_FIXED`.
    #[test]
    fn a_split_child_gives_its_output_status_to_its_parent() {
        let (mut s, g) = solved(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        let (parent, child) = (g[0], g[1]);
        s.split_nodes.parent.insert(child, parent);
        s.g_nodes[parent].status = 0;
        s.g_nodes[child].status = 0;
        s.set_output_status(child, G_OVER_DEFINED);
        assert_eq!((s.g_nodes[parent].status, s.g_nodes[child].status), (G_OVER_DEFINED, 0));
        s.g_nodes[parent].status = 0;
        s.g_nodes[parent].fixed = FixedState::FIXED;
        s.set_output_status(child, G_OVER_DEFINED);
        assert_eq!((s.g_nodes[parent].status, s.g_nodes[child].status), (G_FIXED, 0));
    }

    /// A copy d node of `copy_bond` gives its output status to its original (0x3fe390), and its own +216 does not
    /// change. Measured in `x2_comsol_polygon` (step 538): six copies give the status 11 to their originals.
    #[test]
    fn a_copy_d_node_gives_its_output_status_to_its_original() {
        let (mut s, g) = solved(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        for app in [10, 11] {
            s.app.dimensions.insert(app, (dcm_types::enums::DType::Distance, 1.0));
        }
        let original = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let copy = s.add_d(AppPtr::from_addr(11), g[0], g[1]).expect("a distance");
        s.split_nodes.copies.insert(copy, original);
        s.d_nodes[original].status = 0;
        s.d_nodes[copy].status = 0;
        s.set_d_output_status(copy, 11);
        let expected = worse_d_node_status(0, 11);
        assert_ne!(expected, 0);
        assert_eq!((s.d_nodes[original].status, s.d_nodes[copy].status), (expected, 0));
    }

    /// A frozen split child gives `G_FROZEN` to its free original first (0x9aef50), and the worse rank of `G_FROZEN`
    /// keeps it against the status of the call.
    #[test]
    fn a_frozen_split_child_freezes_its_free_original() {
        let (mut s, g) = solved(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        s.split_nodes.parent.insert(g[1], g[0]);
        s.g_nodes[g[1]].fixed = FixedState::FROZEN;
        s.g_nodes[g[0]].status = 0;
        s.set_output_status(g[1], G_OVER_DEFINED);
        assert_eq!(s.g_nodes[g[0]].status, G_FROZEN);
    }

    /// A split child in a set gives the public status of its parent to the set (0x9aef50, the wide model of the seed
    /// 16416): the status 10 of the parent goes to the set, but `G_FIXED` does not.
    #[test]
    fn a_split_child_in_a_set_gives_the_status_of_its_parent_to_the_set() {
        let (mut s, g) = solved(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([1.0, 0.0])),
            (3, Shape::Point([2.0, 0.0])),
        ]);
        // The point 3 has the part of the set: slot 68 of a set is the base function.
        let set = g[2];
        let members = s.g_lists.insert(NodeList::new());
        s.set_lists.insert(members, set);
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g[1], Some(members), None);
        s.split_nodes.parent.insert(g[1], g[0]);
        for x in [g[0], set] {
            s.g_nodes[x].status = 0;
        }
        s.set_output_status(g[1], 10);
        assert_eq!((s.g_nodes[g[0]].status, s.g_nodes[set].status), (10, 10));
        s.g_nodes[set].status = 0;
        s.g_nodes[g[0]].fixed = FixedState::FIXED;
        s.g_nodes[g[0]].status = 0;
        s.set_output_status(g[1], 10);
        assert_eq!((s.g_nodes[g[0]].status, s.g_nodes[set].status), (G_FIXED, 0));
    }

    /// The unify of a partition writes the s statuses of each node of the resolved list (0x6336a0).
    #[test]
    fn the_unify_of_a_partition_writes_each_node_of_its_lists() {
        let (mut s, g) = solved(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        s.g_nodes[g[0]].s_status = [12, 13, 11];
        s.g_nodes[g[1]].s_status = [12, 11, 11];
        let main = s.main;
        s.unify_statuses_after_preprocessing(main);
        assert_eq!((s.g_nodes[g[0]].s_status, s.g_nodes[g[1]].s_status), ([13; 3], [12; 3]));
    }

    /// Make a system with the shapes in the resolved list, the state 4, and the internal status 11.
    fn solved(shapes: &[(usize, Shape)]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ids: Vec<_> = shapes
            .iter()
            .map(|&(a, _)| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let main = s.main;
        let resolved = s.partitions[main].resolved;
        s.globals.apply_state = ApplyState(1);
        s.initialise_accuracies(main);
        for &g in &ids {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
            s.g_nodes[g].s_status = [11; 3];
        }
        s.globals.apply_state = ApplyState(4);
        s.app.take_log();
        (s, ids)
    }

    fn shift(x: f64, y: f64) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        t.set_translation(Vec2::new(x, y));
        t
    }

    #[test]
    fn the_thresholds_follow_the_notes() {
        let r = crate::manager::Resolutions::calculate(1.0e-8, 1000.0);
        let lg = 1.110_223_024_625_156_5e-12;
        let (d, a) = dist_ang_thresholds(lg, &r, TStatus::Exact, TStatus::Exact, false, false);
        assert_eq!(a, ANGLE_FACTOR * r.relative);
        assert_eq!(d, maxsd(a, DISTANCE_FACTOR * lg));
        // The t status 1 or the flag raise the thresholds to L and A.
        for (t, flag) in [(TStatus::Resolution, false), (TStatus::Exact, true)] {
            assert_eq!(
                dist_ang_thresholds(lg, &r, TStatus::Exact, t, false, flag),
                (r.linear, r.angular)
            );
        }
        // With a5, d starts at Lg and a at E.
        let (d, a) = dist_ang_thresholds(lg, &r, TStatus::Exact, TStatus::Exact, true, false);
        assert_eq!((d, a), (maxsd(r.relative, lg), r.relative));
    }

    #[test]
    fn the_r_node_of_a_radius_drag_gets_its_output_status() {
        let (mut s, ids) = solved(&[(3, Shape::Circle([5.0, 5.0], 2.0))]);
        let r = s
            .set_drag_radius(ids[0], super::super::drag_radius::DRAG_RADIUS)
            .expect("an r node");
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        s.r_nodes[r].s_status[k] = 11;
        assert_eq!(s.r_nodes[r].status, 0);
        let main = s.main;
        s.set_list_output_statuses_r(main);
        // Measured (task X.6, `c8_radius_drag`): the r node of the system radius list (+152) has the status 11.
        assert_eq!(s.r_nodes[r].status, 11);
    }

    #[test]
    fn the_jiggled_state_follows_the_bit_set() {
        assert_eq!(jiggled_state(ApplyState(4), true), ApplyState(13));
        assert_eq!(jiggled_state(ApplyState(1), true), ApplyState(12));
        assert_eq!(jiggled_state(ApplyState(4), false), ApplyState(5));
        assert_eq!(jiggled_state(ApplyState(9), false), ApplyState(2));
        assert_eq!(jiggled_state(ApplyState(-3), true), ApplyState(12));
    }

    #[test]
    fn the_test_vectors_of_the_notes() {
        let (mut s, ids) = solved(&[
            (1, Shape::Point([1.0, 2.0])),
            (2, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (3, Shape::Circle([5.0, 5.0], 2.0)),
            (4, Shape::Circle([9.0, 5.0], 1.0)),
            (5, Shape::Point([3.0, 3.0])),
            (6, Shape::Line([0.0, 4.0], [1.0, 0.0])),
            (7, Shape::Line([0.0, 7.0], [0.0, 1.0])),
        ]);
        let [point, line, circle, ring, still, slid, turned] = ids[..] else {
            panic!("seven nodes")
        };
        // The normal compute (slot 0) and the jiggled compute (slot 2).
        s.geometry_mut(point).slots.slots[0] = shift(1.0, 0.0);
        s.geometry_mut(point).slots.slots[2] = shift(1.0, 1.0e-6);
        s.geometry_mut(line).slots.slots[2].set_rotation(1.0e-6);
        let mut moved = shift(1.0e-6, 0.0);
        moved.offset_1 = 1.0e-6;
        s.geometry_mut(circle).slots.slots[2] = moved;
        s.geometry_mut(ring).slots.slots[2].offset_1 = 1.0e-6;
        s.geometry_mut(slid).slots.slots[2] = shift(3.0, 0.0);
        s.geometry_mut(turned).slots.slots[2] = shift(1.0e-6, 0.0);
        let main = s.main;
        assert!(s.set_solved_statuses(main));
        let expected = [
            (point, 16, UNDER_DEF),
            (line, 24, UNDER_DEF),
            (circle, 17, UNDER_DEF),
            (ring, 1, UNDER_DEF),
            (still, 0, WELL_DEF),
            (slid, 0, WELL_DEF),
            (turned, 16, UNDER_DEF),
        ];
        for (g, c, status) in expected {
            assert_eq!(
                (s.g_nodes[g].underdefined, s.g_nodes[g].s_status[0]),
                (c, status),
                "{g:?}"
            );
        }
        assert!(s.partitions[main].solved_statuses_set);
        assert_eq!(s.globals.apply_state, ApplyState(4));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn tidy_up_writes_the_statuses_and_marks_the_free_lines() {
        let (mut s, ids) = solved(&[
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Point([1.0, 0.0])),
            (3, Shape::Line([0.0, 1.0], [1.0, 0.0])),
        ]);
        let main = s.main;
        s.fix(ids[2]);
        s.app.take_log();
        for &g in &ids {
            s.g_nodes[g].status = 0;
        }
        s.g_nodes[ids[1]].s_status = [13; 3];
        s.partitions[main].e_status = 0;
        s.globals.cache_status = 4;
        assert!(s.tidy_up(main, true));
        let p = &s.partitions[main];
        assert!(p.selector && p.tidied);
        assert_eq!((p.e_status, p.last_e_status), (1, 0));
        assert_eq!((s.globals.cache_status, s.globals.last_apply_state), (3, ApplyState(4)));
        // The free line with no bond gets the bit 0x10000, and the fixed line does not.
        assert_eq!(s.g_nodes[ids[0]].flags & 0x1_0000, 0x1_0000);
        assert_eq!(s.g_nodes[ids[2]].flags & 0x1_0000, 0);
        assert_eq!(
            ids.iter().map(|&g| s.g_nodes[g].status).collect::<Vec<_>>(),
            [10, 11, G_FIXED]
        );
        assert!(s.check_constraints_satisfied(main, 2, false, false));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_pre_jiggle_mode_reads_the_same_slot_with_the_state_5() {
        let (mut s, ids) = solved(&[(1, Shape::Point([1.0, 2.0])), (2, Shape::Line([0.0, 0.0], [1.0, 0.0]))]);
        s.globals.options.set_key(keys::STATUSES_MODE, 0, || false);
        s.geometry_mut(ids[0]).slots.slots[2] = shift(0.0, 1.0e-6);
        s.geometry_mut(ids[1]).slots.slots[2] = shift(5.0, 0.0);
        let main = s.main;
        assert!(s.set_solved_statuses(main));
        assert_eq!(
            (s.g_nodes[ids[0]].underdefined, s.g_nodes[ids[1]].underdefined),
            (16, 0)
        );
    }

    #[test]
    fn a_line_with_one_coincident_point_is_angle_under_constrained() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([3.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Coincident, 0.0));
        app.dimensions.insert(8, (dcm_types::enums::DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let other = s.add_g(AppPtr::from_addr(3)).expect("a point");
        s.add_d(AppPtr::from_addr(9), point, line).expect("a coincidence");
        assert!(s.angle_underconstrained_line(line));
        s.add_d(AppPtr::from_addr(8), other, line).expect("a distance");
        assert!(!s.angle_underconstrained_line(line));
    }

    #[test]
    fn reset_changed_status_follows_its_three_paths() {
        let (mut s, ids) = solved(&[(1, Shape::Point([0.0, 0.0]))]);
        let main = s.main;
        s.g_nodes[ids[0]].flags = 0x3;
        for (status, a1, a2, expected) in [
            (2, true, false, 0),
            (3, true, false, 1),
            (1, true, false, 1),
            (2, false, true, 4),
        ] {
            s.partitions[main].changed_status = status;
            s.reset_changed_status(main, a1, a2);
            assert_eq!(s.partitions[main].changed_status, expected);
        }
        assert_eq!(s.g_nodes[ids[0]].flags, 0x3);
        s.reset_changed_status(main, false, false);
        assert_eq!((s.partitions[main].changed_status, s.g_nodes[ids[0]].flags), (0, 0x2));
    }

    #[test]
    fn the_jiggled_compute_of_one_point_completes_and_restores_the_state() {
        let (mut s, _) = solved(&[(1, Shape::Point([0.0, 0.0]))]);
        let main = s.main;
        let old = s.globals.apply_state;
        assert!(s.compute_jiggled_from_solved(main, false));
        assert_eq!(s.globals.apply_state, old);
    }

    #[test]
    fn the_d_rank_table_gives_the_worse_status() {
        // D_UNKNOWN (rank 8) loses to each status. D_SOLVED (rank 7) loses to D_OVER_DEFINED (rank 0).
        assert_eq!(worse_d_node_status(0, 11), 11);
        assert_eq!(worse_d_node_status(11, 0), 11);
        assert_eq!(worse_d_node_status(3, 11), 3);
        assert_eq!(worse_d_node_status(11, 3), 3);
        // The same rank gives the second status. A value more than 11 has the rank 0 or wins.
        assert_eq!(worse_d_node_status(1, 2), 2);
        assert_eq!(worse_d_node_status(12, 11), 12);
        assert_eq!(worse_d_node_status(11, -1), -1);
    }

    #[test]
    fn keep_worse_keeps_the_first_of_two_solved_statuses() {
        let (mut s, ids) = solved(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        let g = ids[1];
        s.g_nodes[g].status = 0;
        s.keep_worse_g_node_status(g, 11);
        assert_eq!(s.g_nodes[g].status, 11);
        // G_WELL_DEFINED and G_UNDER_DEFINED have the same rank.
        s.keep_worse_g_node_status(g, 10);
        assert_eq!(s.g_nodes[g].status, 11);
        s.keep_worse_g_node_status(g, 3);
        assert_eq!(s.g_nodes[g].status, 3);
        // The not-consistent statuses replace each other.
        s.g_nodes[g].status = 6;
        s.keep_worse_g_node_status(g, 8);
        assert_eq!(s.g_nodes[g].status, 8);
        // A value more than 11 replaces a status with a rank more than 0, and an old value more than 11 stays.
        s.keep_worse_g_node_status(g, 20);
        assert_eq!(s.g_nodes[g].status, 20);
        s.keep_worse_g_node_status(g, 1);
        assert_eq!(s.g_nodes[g].status, 20);
        // A fixed node gives G_FIXED.
        s.g_nodes[ids[0]].status = 0;
        s.g_nodes[ids[0]].fixed = crate::system::nodes::FixedState::FIXED;
        s.set_output_status(ids[0], 11);
        assert_eq!(s.g_nodes[ids[0]].status, G_FIXED);
    }

    #[test]
    fn process_statuses_gives_the_measured_statuses_of_the_first_solve() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 10.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.fix(g1);
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        let main = s.main;
        s.solve_iteration = 1;
        s.globals.apply_state = ApplyState(1);
        s.initialise_nodes(main, false);
        let resolved = s.partitions[main].resolved;
        for g in [g1, g2] {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
        }
        // The internal statuses after set_solved_statuses: the free point is under-defined.
        s.globals.apply_state = ApplyState(4);
        s.g_nodes[g2].s_status = [13; 3];
        s.g_nodes[g2].underdefined = 16;
        s.d_nodes[d].s_status = [11; 3];
        s.reset_d_statuses(main);
        assert!(!s.process_statuses(main, 0));
        assert_eq!((s.g_nodes[g1].status, s.g_nodes[g2].status), (G_FIXED, 11));
        assert_eq!(s.d_nodes[d].status, 11);
        s.app.take_log();
        s.output_partition(main, false);
        assert_eq!(
            s.app.take_log(),
            [
                "g_status(0, 11, 2)",
                "new_underdefined_status(0, 16, 2)",
                "d_status(0, 11, 9)"
            ]
        );
    }

    /// The fixed point 1 and the free point 2 with a distance d in the dimension list of the main partition, in the
    /// state 4. The result is the system, the two g nodes, and the d node.
    fn one_distance() -> (System<TestApp>, [Id<GNode>; 2], Id<super::super::nodes::DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.fix(g1);
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.globals.apply_state = ApplyState(4);
        s.g_nodes[g1].status = G_FIXED;
        s.app.take_log();
        (s, [g1, g2], d)
    }

    #[test]
    fn an_over_defined_d_node_makes_its_free_end_over_defined() {
        let (mut s, [g1, g2], d) = one_distance();
        let main = s.main;
        // A d node with a different status has no effect.
        s.d_nodes[d].status = D_SOLVED;
        assert!(s.verify_support_statuses(main));
        assert_eq!((s.g_nodes[g1].status, s.g_nodes[g2].status), (G_FIXED, 0));
        // The free end with the status 3 gets no reset, and the fixed end keeps G_FIXED.
        s.d_nodes[d].status = D_OVER_DEFINED;
        s.g_nodes[g2].status = G_OVER_DEFINED;
        assert!(s.verify_support_statuses(main));
        assert_eq!((s.g_nodes[g1].status, s.g_nodes[g2].status), (G_FIXED, G_OVER_DEFINED));
        // An end of a type more than 2 (unsigned) and not 12 gets no reset.
        s.g_nodes[g2].status = 0;
        s.geometries[s.g_nodes[g2].geometry].kind = crate::model::kinds::GeometryKind(-1);
        assert!(s.verify_support_statuses(main));
        assert_eq!(s.g_nodes[g2].status, G_OVER_DEFINED);
        assert!(s.app.take_log().is_empty());
    }

    /// A free end that becomes over-defined keeps an identity transform of slot 0. A translation of slot 0 gives slot
    /// 27 (the reset of the slot of the state) and the result `false`.
    #[test]
    fn a_free_end_that_becomes_over_defined_resets_a_transform_that_is_not_the_identity() {
        let (mut s, [_, g2], d) = one_distance();
        let main = s.main;
        s.d_nodes[d].status = D_OVER_DEFINED;
        s.g_nodes[g2].status = 11;
        assert!(s.verify_support_statuses(main));
        assert_eq!(s.g_nodes[g2].status, G_OVER_DEFINED);
        let mut moved = crate::model::transform::Transform2d::IDENTITY;
        moved.set_translation(d3u::geom::Vec2::new(1.0, 0.0));
        let k = s.globals.apply_state.slot();
        let slots = &mut s.geometry_mut(g2).slots.slots;
        slots[0] = moved;
        slots[k] = moved;
        s.g_nodes[g2].status = 11;
        assert!(!s.verify_support_statuses(main));
        let t = s.geometry(g2).slots.slots[k];
        assert!(t.am_i_identity(1.0e-12, 1.0e-12));
    }

    #[test]
    fn post_solve_satisfied_tests_only_the_solved_d_nodes() {
        let (mut s, _, d) = one_distance();
        let main = s.main;
        for status in [D_OVER_DEFINED, 8, D_SOLVED] {
            s.d_nodes[d].status = status;
            assert!(s.post_solve_satisfied(main));
            assert_eq!(s.d_nodes[d].status, status);
        }
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    #[should_panic(expected = "check_constraints_satisfied (0x6389b0) with the manager globals byte +232")]
    fn the_byte_232_stops_check_constraints_satisfied() {
        let (mut s, _, _) = one_distance();
        let main = s.main;
        assert!(s.check_constraints_satisfied(main, 2, false, false));
        assert!(!s.partitions[main].check_constraints);
        s.globals.please_check_constraints = true;
        let _ = s.check_constraints_satisfied(main, 2, false, false);
    }

    /// A distance of 6 between the points (0, 0) and (3, 4): the measure is 5.
    fn one_wrong_distance() -> (System<TestApp>, [Id<GNode>; 2], Id<super::super::nodes::DNode>) {
        let (mut s, g, d) = one_distance();
        s.d_nodes[d].data.set_value(6.0);
        assert_eq!(s.d_nodes[d].data.value(), 6.0);
        (s, g, d)
    }

    #[test]
    fn a_d_node_that_is_not_satisfied_gets_the_status_8() {
        let (mut s, _, d) = one_wrong_distance();
        let main = s.main;
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        s.d_nodes[d].s_status[k] = 11;
        for status in [D_OVER_DEFINED, 8] {
            s.d_nodes[d].status = status;
            assert!(s.post_solve_satisfied(main));
        }
        s.d_nodes[d].status = D_SOLVED;
        assert!(!s.post_solve_satisfied(main));
        assert_eq!(s.d_nodes[d].s_status[k], 8);
        assert_eq!(s.d_nodes[d].status, D_SOLVED);
    }

    #[test]
    fn a_frozen_end_gives_the_test_for_each_status() {
        let (mut s, [_, g2], d) = one_wrong_distance();
        let main = s.main;
        s.g_nodes[g2].fixed = FixedState::FROZEN;
        s.d_nodes[d].status = D_OVER_DEFINED;
        assert_eq!(s.constraint_solvability_state(d, 0), 2);
        assert_eq!(s.satisfied_gate(d), Some(true));
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        s.d_nodes[d].s_status[k] = 3;
        // The state 2 writes the status 8 with slot 29, also over a status that is less than 8.
        assert!(!s.post_solve_satisfied(main));
        assert_eq!(s.d_nodes[d].s_status[k], 8);
    }

    #[test]
    fn the_incremental_path_compares_with_the_last_solve() {
        let (mut s, ids) = solved(&[(1, Shape::Point([0.0, 0.0]))]);
        let g = ids[0];
        let main = s.main;
        s.g_nodes[g].status = 11;
        s.g_nodes[g].underdefined = 16;
        s.partitions[main].e_status = 1;
        assert!(s.incremental_statuses(main, 2));
        let node = &s.g_nodes[g];
        assert_eq!((node.previous_status[0], node.previous_underdefined[0]), (11, 16));
        assert_eq!((node.status, node.underdefined), (0, -1));
        s.partitions[main].e_status = 3;
        assert!(!s.incremental_statuses(main, 6));
        assert_eq!(s.globals.apply_state, ApplyState(4));
    }

    #[test]
    fn the_reset_of_a_d_status_needs_the_slot_0() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.d_nodes[d].status = 11;
        s.d_nodes[d].s_status = [3, 8, 2];
        s.globals.apply_state = ApplyState(12);
        s.reset_d_status(d);
        assert_eq!((s.d_nodes[d].s_status, s.d_nodes[d].status), ([3, 11, 2], 11));
        s.globals.apply_state = ApplyState(4);
        s.reset_d_status(d);
        assert_eq!((s.d_nodes[d].s_status, s.d_nodes[d].status), ([11, 11, 2], 0));
        s.d_inter_eq_current(d);
        assert_eq!(s.d_nodes[d].previous_status[0], 0);
    }

    #[test]
    fn a_large_move_sets_the_box_flag_and_raises_the_thresholds() {
        let (mut s, ids) = solved(&[(1, Shape::Point([1.0, 0.0])), (2, Shape::Point([0.0, 1.0]))]);
        let main = s.main;
        assert!(!s.solved_box_flag(main));
        s.geometry_mut(ids[0]).slots.slots[0] = shift(10.0, 0.0);
        assert!(s.solved_box_flag(main));
        // A move of 1e-9 is more than d but less than L: the flag keeps the bits 0.
        s.geometry_mut(ids[1]).slots.slots[2] = shift(1.0e-9, 0.0);
        s.set_solved_statuses(main);
        assert_eq!(s.g_nodes[ids[1]].underdefined, 0);
        s.geometry_mut(ids[0]).slots.slots[0] = Transform2d::IDENTITY;
        s.set_solved_statuses(main);
        assert_eq!(s.g_nodes[ids[1]].underdefined, POSITION_BIT);
    }

    /// Slot 256 of a free set (0x95d430) gives its public status to the members if it is not 10 or 11, and a fixed set
    /// gives `G_OVER_DEFINED` for the internal status 1.
    #[test]
    fn a_set_gives_its_status_to_its_members() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        for &p in &points {
            s.add_to_set(p, set);
            s.g_nodes[p].status = 11;
        }
        s.g_nodes[set].status = 10;
        s.set_set_status(set);
        assert!(points.iter().all(|&p| s.g_nodes[p].status == 11), "10 gives nothing");
        s.g_nodes[set].status = 3;
        s.set_set_status(set);
        assert!(points.iter().all(|&p| s.g_nodes[p].status == 3));
        for &p in &points {
            s.g_nodes[p].status = 11;
        }
        s.fix(set);
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        s.g_nodes[set].s_status[k] = 1;
        s.set_set_status(set);
        assert!(points.iter().all(|&p| s.g_nodes[p].status == G_OVER_DEFINED));
    }

    /// `angle_underconstrained_line` (0x62e570) reads only the active bonds of the line. A free line with an angle and
    /// two coincidences gets the bit 0x10000 when no bond is active, or when the only active bond is a coincidence
    /// with a point (the lines 11 and 15 of the api seed 3603).
    #[test]
    fn only_the_active_bonds_decide_the_angle_underdefined_line() {
        use dcm_types::enums::DType;
        let shapes = [
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([0.0, 1.0], [0.6, -1.3])),
            (3, Shape::Point([0.0, 1.0])),
            (4, Shape::Point([0.6, -0.3])),
        ];
        let (mut s, g) = solved(&shapes);
        s.app.dimensions.extend([
            (10, (DType::Angle, 1.0)),
            (11, (DType::Coincident, 0.0)),
            (12, (DType::Coincident, 0.0)),
        ]);
        let angle = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("an angle");
        let c1 = s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("a coincidence");
        s.add_d(AppPtr::from_addr(12), g[1], g[3]).expect("a coincidence");
        let main = s.main;
        let line = g[1];
        let bond_of = |s: &System<TestApp>, d: Id<crate::system::DNode>| {
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[line].bonds)
                .into_iter()
                .find(|&h| s.bonds[h].d_node == d)
                .expect("a bond of the line")
        };
        s.mark_angle_underdefined(main);
        assert_eq!(s.g_nodes[line].flags & 0x1_0000, 0, "three active bonds");
        for d in [angle, c1] {
            let h = bond_of(&s, d);
            s.passify_bond(h);
        }
        s.mark_angle_underdefined(main);
        assert_ne!(
            s.g_nodes[line].flags & 0x1_0000,
            0,
            "one active coincidence with a point"
        );
    }
}
