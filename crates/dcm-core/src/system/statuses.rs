//! The statuses after a solve: the under-defined bits (notes section 117) and the output statuses (notes sections
//! 74, 106, and 118).
//!
//! The under-defined bits come from a compare of two computes of each geometry: the jiggled compute in the
//! transform slot 2 and the normal compute in slot 0. A bit is set when the two values differ by more than a
//! threshold.

use d3u::geom::Vec2;

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::prepare::{Box2, maxsd, minsd};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::TStatus;
use crate::model::view::ApplyState;
use crate::options::keys;

/// The type bits of the nodes that are not geometry (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;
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

/// The values of one geometry that the under-defined calculation reads, in the apply-transforms state.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Reads {
    /// A point: slot 50 (`point_value(true)`)
    Point(Vec2),
    /// A line: slot 52 (`line_direction(true, true)`) and slot 51 (`line_base_point(true)`)
    Line(Vec2, Vec2),
    /// A circle: slot 53 (`circle_centre(true)`) and slot 54 (`circle_radius(true)`)
    Circle(Vec2, f64),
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
    /// (`DCM2_geometry::apply_tr_rotation_to`, 0x5b7270) if the state is not 0 and (c, s) is not exactly (1, 0):
    /// (c·x + y·s, (−s)·x + y·c). The scale has no effect. Then `D3U_normalise`.
    fn line_direction(&self, g: Id<GNode>, direction: Vec2) -> Vec2 {
        let state = self.globals.apply_state;
        let mut u = direction;
        if state.0 != 0 {
            let r = &self.globals.resolutions;
            let t = self.g_nodes[g].geometry.slots.read(state, r.angular, r.relative);
            if t.c != 1.0 || t.s != 0.0 {
                u = Vec2::new((t.c * u.x) + (u.y * t.s), ((-t.s) * u.x) + (u.y * t.c));
            }
        }
        u.normalised()
    }

    /// Read the values of a geometry in the apply-transforms state, in the order of `calculate`.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, or a circle (tasks B.3, B.4, and B.5).
    fn underdefined_reads(&self, g: Id<GNode>) -> Reads {
        match self.g_nodes[g].geometry.cached {
            Some(GeometryValue::Point { position }) => Reads::Point(self.transformed_position(g, position)),
            Some(GeometryValue::Line { point, direction }) => {
                let u = self.line_direction(g, direction);
                Reads::Line(u, self.transformed_position(g, point))
            }
            Some(GeometryValue::Circle { centre, radius }) => {
                let c = self.transformed_position(g, centre);
                Reads::Circle(c, self.transformed_radius(g, radius))
            }
            None => panic!(
                "the under-defined bits of the geometry type {} come with tasks B.3, B.4, and B.5",
                self.g_nodes[g].geometry.kind.0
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
            _ => unreachable!("the two reads of one geometry have the same kind"),
        }
    }

    /// `DCM2_g_node::calculate_underdefined_statuses(f, at, a3, a4, a5)` (slot 103, 0xb4c490) for the slice (notes
    /// section 117.4). O(1).
    ///
    /// t0 is the t status at +216, and tA is 2 for `at` = 0, else the t status of the slot S(at). The thresholds
    /// come from [`dist_ang_thresholds`] with (a3, f). Slot 126 (`regenerated_anywhere`) and the offset path of
    /// slot 12 of the node data give false for a point, a line, and a circle.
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
        if node.geometry.type_bit & NOT_GEOMETRY != 0 {
            return 0;
        }
        let t0 = node.t_status[0];
        let t_at = if at.0 == 0 {
            TStatus::Exact
        } else {
            node.t_status[at.slot()]
        };
        let (d, a) = dist_ang_thresholds(self.globals.linear_accuracy, &self.globals.resolutions, t0, t_at, a3, f);
        self.underdefined_calculate(g, d, a, at, a5)
    }

    /// `DCM2_g_node::set_solved_status(f, at)` (slot 102, 0xb4b960): the internal status 13 if the under-defined
    /// bits c are more than 0 (signed), else 12, and +508 = c. O(1).
    pub fn set_solved_status(&mut self, g: Id<GNode>, f: bool, at: ApplyState) {
        if self.g_nodes[g].geometry.type_bit & NOT_GEOMETRY != 0 {
            return;
        }
        let c = self.calculate_underdefined_statuses(g, f, at, false, false);
        self.set_g_status(g, if c <= 0 { WELL_DEF } else { UNDER_DEF });
        self.g_nodes[g].underdefined = c;
    }

    /// `DCM2_g_node_list::box_geometry(box, true)` (0x72c080) on one list, from the head: the nodes that are not
    /// internal add their geometry. O(n).
    fn box_list(&self, list: Id<NodeList<GNode>>, b: &mut Box2) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !self.g_nodes[g].geometry.internal {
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
    /// Each node of the resolved list with the internal status 11, 12, or 13 gets [`Self::set_solved_status`] with
    /// the flag of [`Self::solved_box_flag`] and the state of [`jiggled_state`]. The byte +2785 becomes 1.
    ///
    /// The steps that do nothing in the slice: `set_p_node_solved_status` (no p nodes), `a_regenerated_parametric`
    /// (no parametric), `set_dependent_statuses` (no non-rigid set), the well-defined object at +304 (null for a
    /// plain g node), `group_status_correction_1` (it needs the object at +304), slot 104 (a debug label),
    /// `check_solved_status` of the p nodes, and `DCM2_uds_check_under_defined_status` (option 10250 is 0).
    ///
    /// # Panics
    ///
    /// For option 10250 (`FIDENTIFY_UDS`) on (task K.2).
    pub fn set_solved_statuses(&mut self, p: Id<Partition>) -> bool {
        let resolved = self.partitions[p].resolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, resolved);
        if !nodes.is_empty() {
            let f = self.solved_box_flag(p);
            let post = self.globals.options.get(keys::STATUSES_MODE) == 1;
            let at = jiggled_state(self.globals.apply_state, post);
            let k = super::edit::status_slot(self.globals.apply_state.0);
            for g in nodes {
                if matches!(self.g_nodes[g].s_status[k], 11..=13) {
                    self.set_solved_status(g, f, at);
                }
            }
            assert!(
                !self.globals.options.flag(10250),
                "the check of the under-defined statuses (option 10250) comes with task K.2"
            );
        }
        self.partitions[p].solved_statuses_set = true;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::move_to_list;
    use crate::model::transform::Transform2d;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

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
        s.g_nodes[point].geometry.slots.slots[0] = shift(1.0, 0.0);
        s.g_nodes[point].geometry.slots.slots[2] = shift(1.0, 1.0e-6);
        s.g_nodes[line].geometry.slots.slots[2].set_rotation(1.0e-6);
        let mut moved = shift(1.0e-6, 0.0);
        moved.offset_1 = 1.0e-6;
        s.g_nodes[circle].geometry.slots.slots[2] = moved;
        s.g_nodes[ring].geometry.slots.slots[2].offset_1 = 1.0e-6;
        s.g_nodes[slid].geometry.slots.slots[2] = shift(3.0, 0.0);
        s.g_nodes[turned].geometry.slots.slots[2] = shift(1.0e-6, 0.0);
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
    fn a_large_move_sets_the_box_flag_and_raises_the_thresholds() {
        let (mut s, ids) = solved(&[(1, Shape::Point([1.0, 0.0])), (2, Shape::Point([0.0, 1.0]))]);
        let main = s.main;
        assert!(!s.solved_box_flag(main));
        s.g_nodes[ids[0]].geometry.slots.slots[0] = shift(10.0, 0.0);
        assert!(s.solved_box_flag(main));
        // A move of 1e-9 is more than d but less than L: the flag keeps the bits 0.
        s.g_nodes[ids[1]].geometry.slots.slots[2] = shift(1.0e-9, 0.0);
        s.set_solved_statuses(main);
        assert_eq!(s.g_nodes[ids[1]].underdefined, 0);
        s.g_nodes[ids[0]].geometry.slots.slots[0] = Transform2d::IDENTITY;
        s.set_solved_statuses(main);
        assert_eq!(s.g_nodes[ids[1]].underdefined, POSITION_BIT);
    }
}
