//! The accessors of the public nodes: the application pointers (`DCM_application_*_pointer` and
//! `DCM_change_*_pointer`) and the evaluation types (`DCM_last_evaluation_type*`).
//!
//! Each accessor reads or writes one field of a node, as the method of `DCM2_idimension_system` does. An accessor sends
//! no callback. The accessors of a p node read the fields of `super::p_node`.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::EvaluationType;

use super::System;
use super::e_node::ENode;
use super::nodes::{DNode, GNode, RNode};
use super::p_node::PNode;
use crate::model::arena::Id;

/// The bit of the g node flag word +488 that `last_evaluation_type(DCM2_g_node *)` (0x696fd0) reads after a partially
/// incremental evaluation: `(+488 >> 2) & 2`.
const G_INCREMENTAL: u32 = 0x8;

/// The bit of the d node flag word +296 that `last_evaluation_type(DCM2_d_node *)` (0x697050) reads after a partially
/// incremental evaluation: `(+296 >> 8) & 2`.
const D_INCREMENTAL: u32 = 0x200;

/// Stop with the name, the address, and the task of a part that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The result of the four `last_evaluation_type` methods of a node (0x696fd0, 0x697050, 0x6970d0, 0x697150): 4
/// (`DCM_NOT_EVAL`) for a node that is not computed. Else the evaluation type of the system, with these changes: 1
/// (partially incremental) gives 2 if `incremental` is true and 0 if it is false, and a value of 5 or more gives 4.
fn node_evaluation_type(last: EvaluationType, not_computed: bool, incremental: impl FnOnce() -> bool) -> i32 {
    if not_computed {
        return EvaluationType::NotEval as i32;
    }
    match last as i32 {
        0 => 0,
        1 => {
            if incremental() {
                2
            } else {
                0
            }
        }
        value @ 2..=4 => value,
        _ => EvaluationType::NotEval as i32,
    }
}

/// `DCM2_g_node::not_computed` (0x5f5da0) and `DCM2_v_node::not_computed` (0xb86440): the public status and the two
/// previous public statuses are 0.
const fn not_computed(status: i32, previous: [i32; 2]) -> bool {
    status == 0 && previous[0] == 0 && previous[1] == 0
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::application_pointer(DCM2_g_node *)` (0x6940a0), then
    /// `DCM2_idimension_system::application_pointer` (0x278d80): `DCM2_g_node::my_app_ptr`, the application pointer of
    /// the geometry (+208, its +40). Slot 55 (`system(false)`) is false for each g node of the application, thus the
    /// port has no path to the null result. A variable (`DCM2_variable_g_node`, 0x278ed0) does the same. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is stale. The original reads the node with no check.
    #[must_use]
    pub fn application_pointer_g(&self, g: Id<GNode>) -> AppPtr {
        self.geometry(g).app
    }

    /// `DCM2_idimension_system::application_pointer(DCM2_d_node *)` (0x278db0): the application pointer of the frustum
    /// data (+112, its +24). The slot `pgm_high_level_d_node` and slot 129 (`system(false)`) are false for each d node
    /// of the application. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is stale.
    #[must_use]
    pub fn application_pointer_d(&self, d: Id<DNode>) -> AppPtr {
        self.d_nodes[d].app
    }

    /// `DCM2_idimension_system::application_pointer(DCM2_r_node *)` (0x278e30): the application pointer of the frustum
    /// data (+112, its +24). O(1).
    ///
    /// # Panics
    ///
    /// If `r` is stale.
    #[must_use]
    pub fn application_pointer_r(&self, r: Id<RNode>) -> AppPtr {
        self.r_nodes[r].app
    }

    /// `DCM2_idimension_system::application_pointer(DCM2_e_node *)` (0x278e80): the application pointer of the
    /// equation (+264, its +32). O(1).
    ///
    /// # Panics
    ///
    /// If `e` is stale.
    #[must_use]
    pub fn application_pointer_e(&self, e: Id<ENode>) -> AppPtr {
        self.e_nodes[e].app()
    }

    /// `DCM2_idimension_system::application_pointer(DCM2_p_node *)` (0x278f00): the pointer +192 if bit 0 of +184 is
    /// set, else null. O(1).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn application_pointer_p(&self, p: Id<PNode>) -> AppPtr {
        let node = &self.p_nodes.nodes[p];
        if node.flags & super::p_node::APPLICATION != 0 {
            node.app
        } else {
            AppPtr::NULL
        }
    }

    /// `DCM2_idim_sys_manager::change_app_pointer(DCM2_g_node *, void *, false)` (0x693a40): the new application
    /// pointer of the g node, then of each part child in sequence. `DCM2_g_node::set_app_frustum_pointer` writes the
    /// pointer +40 of the geometry. The g node of the application has no import bit (+492 bit 0) and no PGM, thus the
    /// two other blocks of the method do nothing. The variable of `DCM_change_v_pointer` (0x631510) writes the same
    /// field. O(n) in the part children.
    ///
    /// # Panics
    ///
    /// If `g` is stale.
    pub fn change_pointer_g(&mut self, g: Id<GNode>, app: AppPtr) {
        self.geometry_mut(g).app = app;
        for child in self.g_nodes[g].part_children.clone() {
            self.geometry_mut(child).app = app;
        }
    }

    /// `DCM2_idimension_system::change_app_pointer(DCM2_d_node *)` (0x6314f0): slot 45 of the d node writes the
    /// pointer of the frustum data. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is stale.
    pub fn change_pointer_d(&mut self, d: Id<DNode>, app: AppPtr) {
        self.d_nodes[d].app = app;
    }

    /// `DCM2_idimension_system::change_app_pointer(DCM2_r_node *)` (0x631500): slot 45 of the r node. O(1).
    ///
    /// # Panics
    ///
    /// If `r` is stale.
    pub fn change_pointer_r(&mut self, r: Id<RNode>, app: AppPtr) {
        self.r_nodes[r].app = app;
    }

    /// `DCM2_idimension_system::change_app_pointer(DCM2_e_node *)` (0x631520): slot 45 of the e node writes the
    /// pointer of the equation. O(1).
    ///
    /// # Panics
    ///
    /// If `e` is stale.
    pub fn change_pointer_e(&mut self, e: Id<ENode>, app: AppPtr) {
        self.e_nodes[e].equation.app = app;
    }

    /// `DCM2_idimension_system::change_app_pointer(DCM2_p_node *)` (0x631530): `DCM2_p_node::set_frustum_pointer`
    /// (0x853e60) writes +192, and a pointer that is not null clears bit 6 of +184. O(1).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    pub fn change_pointer_p(&mut self, p: Id<PNode>, app: AppPtr) {
        let node = &mut self.p_nodes.nodes[p];
        node.app = app;
        if !app.is_null() {
            node.flags &= !super::p_node::NO_APPLICATION;
        }
    }

    /// `DCM2_idim_sys_manager::last_evaluation_type()` (0x696fc0): the result of the last evaluation (manager +1124).
    /// O(1).
    #[must_use]
    pub fn last_evaluation_type(&self) -> EvaluationType {
        self.last_result
    }

    /// `DCM2_idim_sys_manager::last_evaluation_type(DCM2_g_node *)` (0x696fd0): 4 (`DCM_NOT_EVAL`) for a node that is
    /// not computed. Else the evaluation type of the system, with these changes: 1 (partially incremental) gives 2 if
    /// bit 3 of the flag word +488 is set and 0 if it is clear, and a value of 5 or more gives 4. The node is computed
    /// if one of its public statuses (+496, +500, +504) is not 0. A variable (`DCM_last_evaluation_type_v`, 0x3b6e20)
    /// calls the same method. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is stale.
    #[must_use]
    pub fn last_evaluation_type_g(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        node_evaluation_type(
            self.last_result,
            not_computed(node.status, node.previous_status),
            || node.flags & G_INCREMENTAL != 0,
        )
    }

    /// `DCM2_idim_sys_manager::last_evaluation_type(DCM2_d_node *)` (0x697050): the steps of
    /// [`Self::last_evaluation_type_g`], with bit 9 of the flag word +296. The node is computed if one of its public
    /// statuses (+216, +220, +224) is not 0. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is stale.
    #[must_use]
    pub fn last_evaluation_type_d(&self, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        node_evaluation_type(
            self.last_result,
            not_computed(node.status, node.previous_status),
            || node.flags & D_INCREMENTAL != 0,
        )
    }

    /// `DCM2_idim_sys_manager::last_evaluation_type(DCM2_r_node *)` (0x6970d0): the same steps as for a d node, with the
    /// flag word +296 of the r node. O(1).
    ///
    /// # Panics
    ///
    /// If `r` is stale, or if the last evaluation is partially incremental: the port keeps no flag word +296 for an r
    /// node (task X.1, part q).
    #[must_use]
    pub fn last_evaluation_type_r(&self, r: Id<RNode>) -> i32 {
        let node = &self.r_nodes[r];
        node_evaluation_type(
            self.last_result,
            not_computed(node.status, node.previous_status),
            || {
                not_ported(
                    "the flag bit 9 of +296 of an r node in last_evaluation_type",
                    0x69_70d0,
                    "X.1 (part q)",
                )
            },
        )
    }

    /// `DCM2_idim_sys_manager::last_evaluation_type(DCM2_e_node *)` (0x697150): the same steps as for a d node, with bit
    /// 0 of the word +272 of the e node. O(1).
    ///
    /// # Panics
    ///
    /// If `e` is stale, or if the last evaluation is partially incremental: the port keeps no word +272 for an e node
    /// (task X.1, part q).
    #[must_use]
    pub fn last_evaluation_type_e(&self, e: Id<ENode>) -> i32 {
        let node = &self.e_nodes[e];
        node_evaluation_type(
            self.last_result,
            not_computed(node.status, node.previous_status),
            || {
                not_ported(
                    "the bit 0 of +272 of an e node in last_evaluation_type",
                    0x69_7150,
                    "X.1 (part q)",
                )
            },
        )
    }

    /// `DCM2_idim_sys_manager::last_evaluation_type(DCM2_p_node *)` (0x6971d0): 4 (`DCM_NOT_EVAL`) for a node that is
    /// not computed (`DCM2_p_node::not_computed`, 0x854380: the qword +256 and the dword +252 are 0). Else the
    /// evaluation type of the system: 1 gives bit 1 of +184 (thus 0 or 2), and a value of 5 or more gives 4. O(1).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn last_evaluation_type_p(&self, p: Id<PNode>) -> i32 {
        let node = &self.p_nodes.nodes[p];
        if not_computed(node.status, node.previous_status) {
            return EvaluationType::NotEval as i32;
        }
        match self.last_result as i32 {
            1 => i32::try_from(node.flags & super::p_node::INCREMENTAL).unwrap_or(0),
            result @ (0 | 2..=4) => result,
            _ => EvaluationType::NotEval as i32,
        }
    }

    /// `dimension_system::last_evaluation_type(p_node *)` (0x3b7160), the method of `DCM_last_evaluation_type_p`
    /// (0x39ae70) for a p node that is not null. O(1).
    ///
    /// The call at 0x3b7258 goes to `DCM2_idim_sys_manager::last_evaluation_type(DCM2_t_node *)` (0xaf85a0), not to the
    /// p node method (0x6971d0, [`Self::last_evaluation_type_p`]). That function reads the p node as a g node:
    /// `DCM2_g_node::not_computed` (0x5f5da0) reads the statuses +496, +500, and +504, and the incremental bit is bit 3 of
    /// +488. A p node has 0x108 bytes, thus these reads are outside the p node, and the result depends on the heap of
    /// the original. In the API models of the seeds 1551, 2367, and 3793 (size 30), the original gives 4 for a p node
    /// with the public status 10 (in 1551 the call at 0x3b7258 does not reach 0x6971d0, measured with `gdb`), and the
    /// p node method gives 2 or 0.
    ///
    /// # Panics
    ///
    /// Always: the port has no model of the memory after a p node (task B.2, part p).
    #[must_use]
    pub fn last_evaluation_type_p_api(&self, p: Id<PNode>) -> i32 {
        let _ = &self.p_nodes.nodes[p];
        panic!(
            "DCM_last_evaluation_type_p (0x3b7160) reads a p node through the t node method (0xaf85a0), outside the \
             p node: the result depends on the heap of the original (task B.2, part p)"
        )
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Make a system with two points and a distance between them.
    fn system() -> (System<TestApp>, Id<GNode>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        (s, g1, d)
    }

    #[test]
    fn the_pointers_change_and_come_back() {
        let (mut s, g, d) = system();
        s.app.take_log();
        assert_eq!(s.application_pointer_g(g), AppPtr::from_addr(1));
        assert_eq!(s.application_pointer_d(d), AppPtr::from_addr(3));
        s.change_pointer_g(g, AppPtr::from_addr(9));
        s.change_pointer_d(d, AppPtr::from_addr(8));
        assert_eq!(s.application_pointer_g(g), AppPtr::from_addr(9));
        assert_eq!(s.application_pointer_d(d), AppPtr::from_addr(8));
        assert!(s.app.take_log().is_empty());
    }

    /// Make a system with a circle, a radius on it, and an equation.
    fn system_with_r_and_e() -> (System<TestApp>, Id<RNode>, Id<ENode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.dimensions.insert(2, (DType::Radius, 2.0));
        app.equations.insert(3, (0, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(2), c).expect("a radius");
        let e = s.add_e(AppPtr::from_addr(3)).expect("an equation");
        s.app.take_log();
        (s, r, e)
    }

    /// Make a system with the ellipse 1, the point 2 on it (the coincident 10), and the p node 20 of the coincident.
    fn system_and_p_node() -> (System<TestApp>, Id<PNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d).expect("a p node");
        s.app.take_log();
        (s, p)
    }

    #[test]
    fn the_pointers_of_an_r_node_and_an_e_node_change() {
        let (mut s, r, e) = system_with_r_and_e();
        assert_eq!(s.application_pointer_r(r), AppPtr::from_addr(2));
        assert_eq!(s.application_pointer_e(e), AppPtr::from_addr(3));
        s.change_pointer_r(r, AppPtr::from_addr(7));
        s.change_pointer_e(e, AppPtr::from_addr(8));
        assert_eq!(s.application_pointer_r(r), AppPtr::from_addr(7));
        assert_eq!(s.application_pointer_e(e), AppPtr::from_addr(8));
        assert_eq!(s.last_evaluation_type_r(r), 4);
        assert_eq!(s.last_evaluation_type_e(e), 4);
        s.last_result = EvaluationType::FullyIncrementalEval;
        s.r_nodes[r].status = 11;
        s.e_nodes[e].previous_status[0] = 11;
        assert_eq!(s.last_evaluation_type_r(r), 2);
        assert_eq!(s.last_evaluation_type_e(e), 2);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    #[should_panic(expected = "0x6970d0")]
    fn a_partially_incremental_type_of_an_r_node_stops() {
        let (mut s, r, _) = system_with_r_and_e();
        s.r_nodes[r].status = 11;
        s.last_result = EvaluationType::PartiallyIncrementalEval;
        let _ = s.last_evaluation_type_r(r);
    }

    #[test]
    #[should_panic(expected = "0x697150")]
    fn a_partially_incremental_type_of_an_e_node_stops() {
        let (mut s, _, e) = system_with_r_and_e();
        s.e_nodes[e].status = 11;
        s.last_result = EvaluationType::PartiallyIncrementalEval;
        let _ = s.last_evaluation_type_e(e);
    }

    #[test]
    fn the_pointer_of_a_p_node_needs_the_application_bit() {
        let (mut s, p) = system_and_p_node();
        assert_eq!(s.application_pointer_p(p), AppPtr::from_addr(20));
        s.change_pointer_p(p, AppPtr::from_addr(21));
        assert_eq!(s.application_pointer_p(p), AppPtr::from_addr(21));
        s.p_nodes.nodes[p].flags &= !crate::system::p_node::APPLICATION;
        assert_eq!(s.application_pointer_p(p), AppPtr::NULL);
        s.p_nodes.nodes[p].flags |= crate::system::p_node::NO_APPLICATION;
        s.change_pointer_p(p, AppPtr::from_addr(22));
        assert_eq!(s.p_nodes.nodes[p].flags & crate::system::p_node::NO_APPLICATION, 0);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_evaluation_type_of_a_p_node_reads_its_statuses_and_its_bit() {
        let (mut s, p) = system_and_p_node();
        s.last_result = EvaluationType::FullyIncrementalEval;
        assert_eq!(s.last_evaluation_type_p(p), 4);
        s.p_nodes.nodes[p].status = 11;
        assert_eq!(s.last_evaluation_type_p(p), 2);
        s.last_result = EvaluationType::PartiallyIncrementalEval;
        assert_eq!(s.last_evaluation_type_p(p), 0);
        s.p_nodes.nodes[p].flags |= crate::system::p_node::INCREMENTAL;
        assert_eq!(s.last_evaluation_type_p(p), 2);
        // The types 2 thru 4 stay (0x6971d0: `result - 2 >= 3` gives 4).
        s.last_result = EvaluationType::EvalAborted;
        assert_eq!(s.last_evaluation_type_p(p), 3);
    }

    #[test]
    fn a_node_that_is_not_computed_gives_not_eval() {
        let (mut s, g, d) = system();
        s.last_result = EvaluationType::FullEval;
        assert_eq!(s.last_evaluation_type(), EvaluationType::FullEval);
        assert_eq!(s.last_evaluation_type_g(g), 4);
        s.g_nodes[g].status = 11;
        assert_eq!(s.last_evaluation_type_g(g), 0);
        s.last_result = EvaluationType::PartiallyIncrementalEval;
        assert_eq!(s.last_evaluation_type_g(g), 0);
        s.g_nodes[g].flags |= G_INCREMENTAL;
        assert_eq!(s.last_evaluation_type_g(g), 2);
        s.d_nodes[d].previous_status[1] = 1;
        assert_eq!(s.last_evaluation_type_d(d), 0);
        s.last_result = EvaluationType::EvalAborted;
        assert_eq!(s.last_evaluation_type_d(d), 3);
    }
}
