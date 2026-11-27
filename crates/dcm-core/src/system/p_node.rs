//! The p nodes: `DCM2_p_node` (0x108 bytes, constructor 0x856ec0), the parameter of the help point of a d node on a
//! curve (notes section 47), and the d node `DCM_EQUAL_PARAMETER` (17) between two p nodes.
//!
//! The library makes a p node only in two conditions:
//!
//! - `parameter_node(app, g, d)` (0x8577a0): the geometry `g` has the alias 3 (`DCM2_combination_ok_for_p_node`,
//!   0x856090). The alias 3 identifies an ellipse, a parametric curve, a spline, a conic, or an offset curve.
//! - `parameter_node(app, d, end)` (0x857c60): the dimension data of `d` is single-geometry dimension data (slot 48,
//!   `single_geometry`). `DCM2_d_node::new_dd_from_hps` (0x405580) makes such data for a d node with one geometry two
//!   times, or for a `DCM_CURVE_LENGTH` with one geometry.
//!
//! The oracle measured that `DCM_parameter_node` and `DCM_parameter_node_at_end` give null, with no callback, on a
//! circle, on a line, and at the ends of a d node between two geometries. The core stops at the add of an ellipse
//! (task B.3). Thus the port makes no p node: each path that makes one stops with a panic that names the original and
//! the task.
//!
//! COMSOL calls `status(p_node *)` on each new p node with no null test (`CGParameter::addRemoveDcmEntities`, BCH
//! 0x7fdc0), and the manager (0x692990) reads the node. Thus COMSOL makes p nodes only on curves.
//!
//! The records `e2_equal_parameter` and `e2_p_node_term` give these facts on an ellipse (measured):
//!
//! - `DCM_parameter_node` gives a p node with no callback, and `DCM_status_p` gives 0.
//! - `DCM_add_dp` gives a d node with no callback for two p nodes on one ellipse, and null for two ellipses.
//! - After the solve, the d node has the status 11 (`D_SOLVED`), and the two p nodes have the status 11
//!   (`G_UNDER_DEFINED`): the two points can move together along the ellipse. `DCM_constraint_balance` counts the d
//!   node as one constraint.
//! - `DCM_fix_p` makes the status of the p node 1 (`G_FIXED`). After the next solve, the other p node has the status
//!   10 (`G_WELL_DEFINED`).
//! - `DCM_erase_p` sends `erased_node(5, p, ap)`. The delete of the system sends it first for each remaining p node.
//! - `DCM_add_p_to_e` gives 1 for a non-linear equation with no callback, and also 1 for a linear equation, with one
//!   `equation_constant_value`. A second add removes the term and gives 0.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode};
use crate::construct::ellipse::help_point_available_at;
use crate::measure::residual::effective_type;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;

/// The task that makes the p nodes on curves: the help points and the parameters of ellipses and splines.
const CURVES: &str = "B.2 (the p nodes on curves, after the ellipses of the core, task B.3)";

/// Stop at a path of the p nodes that has no port.
#[cold]
#[track_caller]
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the p nodes comes with task {CURVES}")
}

/// A p node: `DCM2_p_node` (0x108 bytes, constructor 0x856ec0). The port makes no p node (refer to the module
/// documentation). Thus the type has only the application pointer (+192), which the add functions write first.
#[derive(Debug)]
pub struct PNode {
    /// The application pointer (+192)
    pub app: AppPtr,
}

impl<F: Application> System<F> {
    /// Return the two geometries of the d node `d`: the g node of the first h node (+120) and of the second h node
    /// (+120, then +64). O(1).
    fn d_node_geometries(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|bond| self.bonds[bond].g_node)
    }

    /// `DCM2_idimension_system::parameter_node(app, g, d, false, &added)` (0x8577a0): the p node of the d node `d` on
    /// the geometry `g`. O(1).
    ///
    /// The steps of the original:
    ///
    /// 1. If the two h nodes of `d` are on one g node, and `DCM2_d_node::system(false)` (slot 1032, 0x3fe2b0) is
    ///    false, the result is null.
    /// 2. `DCM2_g_node::parameter_node(g, d)` finds a p node of `g` for `d` from before. The port makes no p node, thus
    ///    it finds none.
    /// 3. The h node of the p node: the first h node if `g` is the first geometry of `d`, the second h node if `g` is
    ///    the second geometry. For a different `g`, `DCM2_g_node::find_bond_on_family` (0x857250).
    /// 4. If `DCM2_combination_ok_for_p_node(g, d)` (0x856090) is false, the result is null. Refer to
    ///    [`Self::combination_ok_for_p_node`].
    /// 5. A new p node (0x856ec0) in the p node list of `g` (+184), and its flags and application pointer (+184, +192).
    ///
    /// # Panics
    ///
    /// For a d node with one geometry two times (step 1), for a geometry that is not a geometry of `d` (step 3), and
    /// for the constructor of a new p node (step 5): task B.2 (the p nodes on curves).
    #[must_use]
    pub fn p_node_on_geometry(&self, ap: AppPtr, g: Id<GNode>, d: Id<DNode>) -> Option<Id<PNode>> {
        let _ = ap;
        let [g1, g2] = self.d_node_geometries(d);
        if g1 == g2 {
            not_ported(
                "DCM2_d_node::system(false) in parameter_node for a d node with one geometry two times",
                0x3f_e2b0,
            );
        }
        if g != g1 && g != g2 {
            not_ported(
                "DCM2_g_node::find_bond_on_family in parameter_node for a geometry that is not a geometry of the d \
                 node",
                0x85_7250,
            );
        }
        if !self.combination_ok_for_p_node(g, d) {
            return None;
        }
        not_ported("the p node constructor of parameter_node", 0x85_6ec0)
    }

    /// `DCM2_combination_ok_for_p_node(g, d)` (0x856090): `true` if the d node `d` can have a p node on the geometry
    /// `g`. O(1).
    ///
    /// 1. `DCM2_dm_effective_type` (0x38b090) of the dimension data of `d` (slot 40). The type 0 (DISTANCE,
    ///    COINCIDENT, TANGENT, and NORMAL) calls slot 245 (`external_equal_d_node`) and ignores its result. A different
    ///    type with no equal derivative d node (slot 243 is the base function 0x287850 for each d node of the port) and
    ///    with no internal equal derivative (`an_internal_equal_derivative`, 0x40b710, the handler +288) gives 0,
    ///    because slot 245 is the base function 0x287870, which gives null.
    /// 2. The alias of the geometry (slot 3) that is not 3 gives 0.
    /// 3. Else `DCM2_dimension_data::help_point_available(g)` (0x386220): the help object of the end of `g`. The end
    ///    is the first end with the geometry `g` (`matches_fp`, 0x380470).
    ///
    /// # Panics
    ///
    /// For a type other than 0 with a handler at +288: slot 6 of the handler in `an_internal_equal_derivative`
    /// (task B.4).
    #[must_use]
    pub fn combination_ok_for_p_node(&self, g: Id<GNode>, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if effective_type(node.data.kind).0 != 0 {
            assert!(
                node.equal.is_none(),
                "an_internal_equal_derivative (0x40b710) with a handler at +288 in DCM2_combination_ok_for_p_node \
                 (0x856090) comes with task B.4"
            );
            return false;
        }
        let kind = self.geometry(g).kind;
        if kind.class_alias() != GeometryKind::ELLIPSE {
            return false;
        }
        let [g1, g2] = self.d_node_geometries(d);
        if g != g1 && g != g2 {
            return false;
        }
        help_point_available_at(&node.data, g == g1, kind)
    }

    /// `DCM2_idimension_system::parameter_node(app, d, end, false)` (0x857c60): the p node of the end `end` of the d
    /// node `d`. O(1).
    ///
    /// The original first asks slot 48 (`single_geometry`) of the dimension data of `d`. `DCM2_dimension_data` gives
    /// 0 (0x3124f0). Only `DCM2_single_geometry_dimension_data` (vtable 0xdb6358) gives a different value, and
    /// `DCM2_d_node::new_dd_from_hps` (0x405580) makes it for a d node with one geometry two times. The port has no
    /// d node of the type `DCM_CURVE_LENGTH`. Thus a d node between two geometries gives null. Then the end selects
    /// the h node (0: the first, 1: the second, else null), and a new p node goes into the p node list of its g node.
    ///
    /// # Panics
    ///
    /// For a d node with one geometry two times: task B.2 (the p nodes on curves).
    #[must_use]
    pub fn p_node_at_end(&self, ap: AppPtr, d: Id<DNode>, end: i32) -> Option<Id<PNode>> {
        let _ = (ap, end);
        let [g1, g2] = self.d_node_geometries(d);
        if g1 != g2 {
            return None;
        }
        not_ported(
            "parameter_node at an end of a d node with single-geometry dimension data",
            0x85_7c60,
        )
    }

    /// `DCM2_idim_sys_manager::add_d(app, p1, p2)` (0x68ef00): the d node `DCM_EQUAL_PARAMETER` (17) between two p
    /// nodes. O(1).
    ///
    /// The manager asks slot 7 (`allowed_to_add_v`), which is the base function with no test. Then a null p node
    /// gives null, with no other step. For two p nodes, the manager merges their partitions, and
    /// `DCM2_idimension_system::add_d(app, p1, p2)` (0x468fc0) makes a `DCM2_equal_parameter_d_node` between the four
    /// geometries of the two d nodes of the p nodes, if `DCM2_p_node::parametric` of the two p nodes agree.
    ///
    /// # Panics
    ///
    /// For two p nodes: task B.2 (the p nodes on curves).
    #[must_use]
    pub fn equal_parameter_d_node(
        &self,
        ad: AppPtr,
        p1: Option<Id<PNode>>,
        p2: Option<Id<PNode>>,
    ) -> Option<Id<DNode>> {
        let _ = ad;
        let (Some(_), Some(_)) = (p1, p2) else {
            return None;
        };
        not_ported("DCM2_idimension_system::add_d of two p nodes", 0x46_8fc0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::arena::Arena;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// The system of the probe of the p nodes: a circle 1 with the point 2 on it (the coincident 10), and a line 4 with
    /// the point 5 on it (the coincident 12).
    fn system() -> (System<TestApp>, [Id<GNode>; 4], [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 2.0));
        app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        app.shapes.insert(4, Shape::Line([0.0, 5.0], [1.0, 0.0]));
        app.shapes.insert(5, Shape::Point([1.0, 5.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(12, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 4, 5].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d10 = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let d12 = s.add_d(AppPtr::from_addr(12), g[3], g[2]).expect("a coincident");
        let _ = s.app.take_log();
        (s, g, [d10, d12])
    }

    #[test]
    fn a_circle_and_a_line_give_no_p_node_and_no_callback() {
        let (mut s, g, [d10, d12]) = system();
        assert!(!s.combination_ok_for_p_node(g[0], d10));
        assert!(!s.combination_ok_for_p_node(g[2], d12));
        assert_eq!(s.parameter_node(AppPtr::from_addr(20), g[0], d10), None);
        assert_eq!(s.parameter_node(AppPtr::from_addr(22), g[2], d12), None);
        // The point of a coincident has the alias of a point: also no p node.
        assert_eq!(s.parameter_node(AppPtr::from_addr(21), g[1], d10), None);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_ends_of_a_d_node_between_two_geometries_give_no_p_node() {
        let (mut s, _, [d10, d12]) = system();
        assert_eq!(s.parameter_node_at_end(AppPtr::from_addr(23), d10, 0), None);
        assert_eq!(s.parameter_node_at_end(AppPtr::from_addr(24), d12, 1), None);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_null_p_node_gives_no_equal_parameter_d_node() {
        let (mut s, _, _) = system();
        let before = s.d_nodes.len();
        let mut arena = Arena::new();
        let p = arena.insert(PNode {
            app: AppPtr::from_addr(20),
        });
        assert_eq!(s.add_dp(AppPtr::from_addr(30), None, None), None);
        assert_eq!(s.add_dp(AppPtr::from_addr(30), Some(p), None), None);
        assert_eq!(s.add_dp(AppPtr::from_addr(30), None, Some(p)), None);
        assert_eq!(s.d_nodes.len(), before);
        assert!(s.app.take_log().is_empty());
    }

    /// The system of `e2_equal_parameter`: the ellipse 1, the point 2 on it (the coincident 10 with the help parameter
    /// 0.2 at the end of the ellipse), and the point 3 on it (the coincident 11 with the help parameter 1.1).
    fn ellipse_system() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.shapes.insert(3, Shape::Point([-0.5, 2.1]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        app.help_parameters.borrow_mut().insert((11, 1), 1.1);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d10 = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let d11 = s.add_d(AppPtr::from_addr(11), g[2], g[0]).expect("a coincident");
        let _ = s.app.take_log();
        (s, g, [d10, d11])
    }

    #[test]
    fn the_combination_of_an_ellipse_needs_a_help_object_at_its_end() {
        // Measured with gdb at 0x8578f3 in e2_p_node_term and e2_equal_parameter: the result 1 for each p node.
        let (mut s, g, [d10, d11]) = ellipse_system();
        assert!(s.combination_ok_for_p_node(g[0], d10) && s.combination_ok_for_p_node(g[0], d11));
        // The point has the alias of a point. With no help object at the end of the ellipse, the result is 0.
        assert!(!s.combination_ok_for_p_node(g[1], d10));
        s.d_nodes[d11].data.help_points[1] = false;
        s.d_nodes[d11].data.parameters[1] = None;
        assert!(!s.combination_ok_for_p_node(g[0], d11));
        // A help object at the end of the point only does not count for the ellipse.
        let end = s.d_nodes[d10].data.parameters[1];
        s.d_nodes[d11].data.parameters[0] = end;
        s.d_nodes[d11].data.help_points[0] = true;
        assert!(!s.combination_ok_for_p_node(g[0], d11));
        // A type with an effective type other than 0 gives 0: slot 245 is null.
        s.d_nodes[d10].data.kind = crate::model::kinds::ConstraintKind::PARALLEL;
        assert!(!s.combination_ok_for_p_node(g[0], d10));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    #[should_panic(expected = "the p node constructor of parameter_node (0x856ec0)")]
    fn the_p_node_of_an_ellipse_stops_at_the_constructor() {
        let (mut s, g, [d10, _]) = ellipse_system();
        let _ = s.parameter_node(AppPtr::from_addr(20), g[0], d10);
    }

    #[test]
    #[should_panic(expected = "find_bond_on_family")]
    fn a_geometry_that_is_not_of_the_d_node_stops() {
        let (mut s, g, [d10, _]) = system();
        let _ = s.parameter_node(AppPtr::from_addr(20), g[2], d10);
    }

    #[test]
    #[should_panic(expected = "DCM2_idimension_system::add_d of two p nodes (0x468fc0)")]
    fn two_p_nodes_stop_at_the_equal_parameter_d_node() {
        let (mut s, _, _) = system();
        let mut arena = Arena::new();
        let p1 = arena.insert(PNode {
            app: AppPtr::from_addr(20),
        });
        let p2 = arena.insert(PNode {
            app: AppPtr::from_addr(21),
        });
        let _ = s.add_dp(AppPtr::from_addr(30), Some(p1), Some(p2));
    }
}
