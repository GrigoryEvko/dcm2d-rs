//! The accessors of the public nodes: the application pointers (`DCM_application_*_pointer` and
//! `DCM_change_*_pointer`) and the evaluation types (`DCM_last_evaluation_type*`).
//!
//! Each accessor reads or writes one field of a node, as the method of `DCM2_idimension_system` does. An accessor sends
//! no callback. The port makes no p node (task B.2), thus each accessor of a p node stops with a named panic.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::EvaluationType;

use super::System;
use super::e_node::ENode;
use super::nodes::{DNode, GNode, RNode};
use super::p_node::PNode;
use crate::model::arena::Id;

/// The task of the p nodes: the port makes no p node.
const P_NODES: &str = "B.2 (the p nodes on curves, after the ellipses of the core, task B.3)";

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
    /// set, else null.
    ///
    /// # Panics
    ///
    /// Always: the port makes no p node (task B.2).
    #[must_use]
    pub fn application_pointer_p(&self, p: Id<PNode>) -> AppPtr {
        let _ = p;
        not_ported("DCM_application_p_pointer", 0x39_b0a0, P_NODES)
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

    /// `DCM2_idimension_system::change_app_pointer(DCM2_p_node *)` (0x631530): `DCM2_p_node::set_frustum_pointer`.
    ///
    /// # Panics
    ///
    /// Always: the port makes no p node (task B.2).
    pub fn change_pointer_p(&mut self, p: Id<PNode>, app: AppPtr) {
        let _ = (p, app);
        not_ported("DCM_change_p_pointer", 0x39_afd0, P_NODES)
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

    /// `DCM2_idim_sys_manager::last_evaluation_type(DCM2_p_node *)` (0x6971d0).
    ///
    /// # Panics
    ///
    /// Always: the port makes no p node (task B.2).
    #[must_use]
    pub fn last_evaluation_type_p(&self, p: Id<PNode>) -> i32 {
        let _ = p;
        not_ported("DCM_last_evaluation_type_p", 0x39_ae70, P_NODES)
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
