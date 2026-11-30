//! `DCM2_normal_d_node` (0x148 bytes, vtable 0xdf9000, constructor 0x73ea00): the NORMAL (18) of `add_d`.
//!
//! The partition `add_d` (0x6506a0) makes this class for the type 18. The class has two fields more than a plain d
//! node: the array of the support d nodes (+312), which slot 89 (`prepare_for_resolve`, 0x743750) makes, and the
//! normal d node at +320. The constructor writes null into +312 and the node itself into +320.
//!
//! The class overrides these slots of the base vtable 0xdb7590 (measured with `gdb` in the vtables of the library):
//! 21 (`erase`, 0x7403f0), 37 (`clean_up`, 0x7403c0), 42 (`compute_output_status`, 0x73edd0), 43
//! (`set_output_status`, 0x7421c0), 89 (`prepare_for_resolve`, 0x743750), 92 (`measured_value`, 0x7405a0), 107
//! (`satisfied`, 0x741280), 133 (`construct_and_store`, 0x53e950), 153 (`calculate_enquired_help_point`, 0x740700),
//! 189 (`reset_for_compute`, 0x7422a0), 194 (`update_help_points`, 0x740450), 195 (`update_help_data`, 0x7404e0),
//! 198 (`enquire_computed_help_parameter`, 0x73ee40), 207 (`normal_constraint`, 0x743ea0, the result 1), and 208
//! (`normal_d_node`, 0x743eb0, the node itself). [`super::derived::OVERRIDES`] has the slots that have no port, and
//! the ported functions of the base class stop at them.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::branch::jbe;
use crate::measure::geometries::gm_distance_to_point;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;

/// The normal alignment `DCM_NORM_ALIGN_FREE` (3): with it, the support d nodes are not tested.
const NORM_ALIGN_FREE: i32 = 3;

/// The fields of a `DCM2_normal_d_node` after the fields of the base class.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NormalClass {
    /// The support d nodes (+312): the array of 8 that slot 89 (`prepare_for_resolve`, 0x743750) makes, or `None`
    /// (a null pointer). The constructor and slot 37 (`clean_up`, 0x7403c0) write null.
    pub supports: Option<[Option<Id<DNode>>; 8]>,
    /// The normal d node at +320, or `None` for the node itself. The constructor and slot 37 write the node itself.
    pub real: Option<Id<DNode>>,
}

/// Return `true` for the types of the parametric cases of `DCM2_normal_d_node::satisfied` (0x741280): 3 thru 6 and
/// 18 thru 21.
fn is_parametric(kind: GeometryKind) -> bool {
    matches!(kind.0, 3..=6 | 18..=21)
}

impl<F: Application> System<F> {
    /// Return the fields of the normal class of `d`, or `None` for a d node of a different class. O(1).
    #[must_use]
    pub fn normal_class(&self, d: Id<DNode>) -> Option<&NormalClass> {
        self.d_nodes[d].normal.as_ref()
    }

    /// The support array of `d` through +320, as `DCM2_normal_d_node::support` (0x73ecf0) reads it. O(1).
    ///
    /// # Panics
    ///
    /// For a node whose +320 is a different d node: the walk with `swapped_supports` comes with the copy of a normal d
    /// node (task B.4).
    fn normal_supports(&self, d: Id<DNode>) -> [Option<Id<DNode>>; 8] {
        let class = self.normal_class(d).expect("a normal d node");
        assert!(
            class.real.is_none_or(|r| r == d),
            "DCM2_normal_d_node::support (0x73ecf0) with a different d node at +320 comes with task B.4"
        );
        class.supports.unwrap_or_default()
    }

    /// `DCM2_normal_d_node::set_output_status(s, flagged)` (slot 43, 0x7421c0) with its slot 42
    /// (`compute_output_status`, 0x73edd0). O(1).
    ///
    /// The node of the walk is the normal d node, then each support d node (`support(0)` thru `support(7)`) whose
    /// internal status (`DCM2_s_node::status`) is less than the status of the node before it. The public status
    /// (+216) becomes the public status (`dcm_status`) of that node: the argument `s` and the old +216 have no
    /// effect. If the internal status of that node is 3 or less, the two g nodes of the ends (g1 first) get it
    /// (slot 29, `DCM2_g_node::set_status(status, false)`).
    pub(crate) fn normal_set_output_status(&mut self, d: Id<DNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let (mut node, mut status) = (d, self.d_nodes[d].s_status[k]);
        for x in self.normal_supports(d).into_iter().flatten() {
            if self.d_nodes[x].s_status[k] < status {
                (node, status) = (x, self.d_nodes[x].s_status[k]);
            }
        }
        self.d_nodes[d].status = self.d_dcm_status(node);
        if status <= 3 {
            for h in self.d_nodes[d].bonds {
                self.set_g_status(self.bonds[h].g_node, status);
            }
        }
    }

    /// The part of `DCM2_normal_d_node::reset_for_compute(a1)` (slot 189, 0x7422a0) after the base function
    /// (`DCM2_d_node::reset_for_compute`), which the caller runs first. O(1).
    ///
    /// With a dimension data (slot 40), the function walks the support d nodes 2 and 3 (the TANGENT supports of the
    /// two ends). A support with a p node on its end and on the end of the normal d node, each with the count +248 of
    /// 0, gets the parameter of the p node of the normal d node (slot 16 of the data, slot 21 of the internal source)
    /// and slot 189 with `false`. With no support array, the function does nothing.
    ///
    /// # Panics
    ///
    /// For a support d node 2 or 3: the p nodes of the supports come with task B.4.
    pub(crate) fn normal_reset_for_compute(&self, d: Id<DNode>) {
        let supports = self.normal_supports(d);
        assert!(
            supports[2].is_none() && supports[3].is_none(),
            "the support d nodes of DCM2_normal_d_node::reset_for_compute (0x7422a0) come with task B.4"
        );
    }

    /// `DCM2_normal_d_node::satisfied(a1, a2, false)` (slot 107, 0x741280) of the normal d node `d`. O(1) without
    /// support d nodes.
    ///
    /// 1. `relax_help_points(false, h1, h2)` (0x740240) gives the help points of the two ends. With `false`, it writes
    ///    nothing into the dimension data, and the two help points are local. The tests that the port has do not
    ///    read them: a line and a circle, in each sequence.
    /// 2. The geometric test of the two ends g1 (the bond +120) and g2 (its pair):
    ///    - A line and a circle (2 or 12): the distance of the centre of the circle (slot 53) from the line
    ///      (`DCM2_gm_distance_to_point`). With `comisd L, m` and `jbe` (0x7414b5), L ≤ m (or a NaN) gives `false`.
    ///    - Other pairs of a line or a circle with a type that has no case go to step 3.
    /// 3. With the normal alignment `DCM_NORM_ALIGN_FREE` (data +84 is 3), or with no support array (+312, also
    ///    through +320), the result is `true`. Else each support d node that is not null must be satisfied (slot
    ///    107 with `a1`, `a2`, and `false`).
    ///
    /// # Panics
    ///
    /// For the pairs that read the help points (two circles, an ellipse or a curve: tasks S.3 and B.3), and for a
    /// support array (the support d nodes of `prepare_for_resolve` come with task B.4).
    pub(crate) fn normal_satisfied(&self, d: Id<DNode>, option: i32) -> bool {
        self.assert_no_satisfied_reads(d);
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let linear = self.globals.resolutions.linear;
        let view = self.bond_globals().view;
        let line_and_circle = |line: Id<GNode>, circle: Id<GNode>| {
            let centre = self.quiet_geometry(circle).value(&view);
            let m = gm_distance_to_point(centre, &self.quiet_geometry(line), &view);
            !jbe(linear, m)
        };
        let circle = |k: GeometryKind| matches!(k.0, 2 | 12);
        let help_points = |case: &str| -> bool {
            panic!(
                "DCM2_normal_d_node::satisfied (0x741280) of {case} (the types {} and {}) needs the help points of \
                 relax_help_points (0x740240): task S.3",
                k1.0, k2.0
            )
        };
        let geometric = match k1.0 {
            1 if circle(k2) => line_and_circle(g1, g2),
            1 if is_parametric(k2) => help_points("l_pa_normal_satisfied (0x741030)"),
            2 | 12 if k2 == GeometryKind::LINE => line_and_circle(g2, g1),
            2 | 12 if circle(k2) => help_points("two circles"),
            2 | 12 if is_parametric(k2) => help_points("c_pa_normal_satisfied (0x740810)"),
            _ if is_parametric(k1) && (matches!(k2.0, 1 | 2 | 12) || is_parametric(k2)) => {
                help_points("a parametric first end")
            }
            _ => true,
        };
        if !geometric {
            return false;
        }
        if self.d_nodes[d].data.alignments[3] == NORM_ALIGN_FREE {
            return true;
        }
        let class = self.normal_class(d).expect("a normal d node");
        let real = class.real.map_or(class.supports, |r| {
            self.normal_class(r)
                .expect("+320 of a normal d node is a normal d node")
                .supports
        });
        assert!(
            real.is_none(),
            "the support d nodes of DCM2_normal_d_node::satisfied (0x741280, option {option}) come with task B.4"
        );
        true
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1 and the circle 2 (the centre (0, 0), the radius 1), the help point (1, 0) of the
    /// NORMAL 9 on the circle, and the NORMAL 9 of the line and the circle.
    fn line_and_circle(line: Shape) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([(1, line), (2, Shape::Circle([0.0, 0.0], 1.0))]);
        app.dimensions.insert(9, (DType::Normal, 0.0));
        app.dimension_points.borrow_mut().insert((9, 2), [1.0, 0.0]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.app.take_log();
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a NORMAL");
        (s, d)
    }

    #[test]
    fn a_normal_of_a_line_and_a_circle_asks_its_help_point_and_its_alignment() {
        let (s, d) = line_and_circle(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        // Measured in the recorded wide session of the seed 6056: the type, three help points of the circle, then
        // the normal alignment with the two geometries.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "dimension_point(9, 2)",
                "dimension_point(9, 2)",
                "dimension_point(9, 2)",
                "normal_alignment(9, 1, 2)"
            ]
        );
        assert_eq!(s.normal_class(d), Some(&NormalClass::default()));
        assert_eq!(s.d_nodes[d].data.alignments[3], NORM_ALIGN_FREE);
        assert_eq!(s.partitions[s.main].global_data.normals, 1);
    }

    #[test]
    fn a_line_through_the_centre_satisfies_the_normal() {
        let (s, d) = line_and_circle(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        assert!(s.d_node_satisfied(d));
        let (s, d) = line_and_circle(Shape::Line([0.0, 0.5], [1.0, 0.0]));
        assert!(!s.d_node_satisfied(d));
    }

    #[test]
    fn the_output_status_of_a_normal_is_its_own_status() {
        let (mut s, d) = line_and_circle(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.d_nodes[d].status = 9;
        s.d_nodes[d].s_status[0] = 12;
        s.set_d_output_status(d, 8);
        // The internal status 12 gives the public status 11. The old status and the argument have no effect.
        assert_eq!(s.d_nodes[d].status, 11);
        s.d_nodes[d].s_status[0] = 2;
        s.set_d_output_status(d, 11);
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        // The internal status 2 (3 or less) goes to the two ends.
        assert!(ends.iter().all(|&g| s.g_nodes[g].s_status[0] == 2));
    }

    #[test]
    #[should_panic(expected = "DCM2_normal_d_node::prepare_for_resolve (0x743750, slot 89 of the type 18)")]
    fn process_normal_constraints_stops_at_the_prepare_for_resolve_of_a_normal() {
        let (mut s, _) = line_and_circle(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let p = s.main;
        s.process_normal_constraints(p);
    }
}
