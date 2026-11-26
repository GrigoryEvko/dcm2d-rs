//! The entries of the equation and variable subsystem: variables (v nodes), p nodes, and equations (e nodes).
//!
//! The notes give the subsystem in section 47. An entry that the port does not support stops with a panic that names
//! the C function, its address, and the task that ports it.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::e_node::ENode;
use super::nodes::{DNode, GNode, RNode};
use crate::model::arena::Id;

/// Stop at an entry of the equation subsystem that has no port.
#[cold]
#[track_caller]
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) of the equations and variables comes with task {task}")
}

/// The task of the p nodes: the parameter of the contact point of a dimension (notes section 47).
const P_NODES: &str = "B.2 (p nodes)";
/// The task of the variables and of the linear equations.
const EQUATIONS: &str = "B.2 (part a)";

impl<F: Application> System<F> {
    /// `DCM_add_v(ds, av)` (0x39a800): a free variable, `DCM2_idimension_system::add_v(void *)` (0x62cb10).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn add_v(&mut self, av: AppPtr) -> Id<GNode> {
        let _ = av;
        not_ported("DCM_add_v", 0x39_a800, EQUATIONS)
    }

    /// `DCM_add_vd(ds, av, d)` (0x39a810): the variable of the dimension `d`,
    /// `DCM2_idimension_system::add_v(void *, DCM2_v_node *, bool *)` (0x62cb90).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn add_vd(&mut self, av: AppPtr, d: Id<DNode>) -> Id<GNode> {
        let _ = (av, d);
        not_ported("DCM_add_vd", 0x39_a810, EQUATIONS)
    }

    /// `DCM_add_vr(ds, av, r)` (0x39a820): the variable of the dimension `r` on one geometry,
    /// `DCM2_idimension_system::add_v(void *, DCM2_v_node *, bool *)` (0x62cb90).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables of an r node (task B.2).
    pub fn add_vr(&mut self, av: AppPtr, r: Id<RNode>) -> Id<GNode> {
        let _ = (av, r);
        not_ported("DCM_add_vr", 0x39_a820, EQUATIONS)
    }

    /// `DCM_add_e(ds, ae)` (0x39a830): an equation, `DCM2_idimension_system::add_e(void *, bool)` (0x62cc90).
    ///
    /// # Panics
    ///
    /// Always: the port has no equations yet (task B.2).
    pub fn add_e(&mut self, ae: AppPtr) -> Option<Id<ENode>> {
        let _ = ae;
        not_ported("DCM_add_e", 0x39_a830, EQUATIONS)
    }

    /// `DCM_add_v_to_e(ds, ac, e, v)` (0x39a860): add the variable `v` to the equation `e` with the coefficient
    /// pointer `ac`, `DCM2_idimension_system::add_g_to_e` (0x62cf30).
    ///
    /// # Panics
    ///
    /// Always: the port has no equations yet (task B.2).
    pub fn add_v_to_e(&mut self, ac: AppPtr, e: Id<ENode>, v: Id<GNode>) -> i32 {
        let _ = (ac, e, v);
        not_ported("DCM_add_v_to_e", 0x39_a860, EQUATIONS)
    }

    /// `DCM_add_g_to_e(ds, ac, e, g)` (0x39a880): add the geometry `g` to the equation `e`,
    /// `DCM2_idimension_system::add_g_to_e` (0x62cf30).
    ///
    /// # Panics
    ///
    /// Always: the port has no equations yet (task B.2).
    pub fn add_g_to_e(&mut self, ac: AppPtr, e: Id<ENode>, g: Id<GNode>) -> i32 {
        let _ = (ac, e, g);
        not_ported("DCM_add_g_to_e", 0x39_a880, EQUATIONS)
    }

    /// `DCM_erase_e(ds, e)` (0x39a950): `DCM2_idim_sys_manager::erase(DCM2_e_node *)` (0x6920c0).
    ///
    /// # Panics
    ///
    /// Always: the port has no equations yet (task B.2).
    pub fn erase_e(&mut self, e: Id<ENode>) {
        let _ = e;
        not_ported("DCM_erase_e", 0x39_a950, EQUATIONS)
    }

    /// `DCM_erase_v(ds, v)` (0x39a940): `DCM2_idim_sys_manager::erase(DCM2_g_node *)` (0x691ca0) of a variable.
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn erase_v(&mut self, v: Id<GNode>) {
        let _ = v;
        not_ported("DCM_erase_v", 0x39_a940, EQUATIONS)
    }

    /// `DCM_status_e(ds, e)` (0x39aa60): the status +216 of the e node (0x692840, then 0x6314b0).
    ///
    /// # Panics
    ///
    /// Always: the port has no equations yet (task B.2).
    pub fn status_e(&mut self, e: Id<ENode>) -> i32 {
        let _ = e;
        not_ported("DCM_status_e", 0x39_aa60, EQUATIONS)
    }

    /// `DCM_status_v(ds, v)` (0x39aa50): the status +496 of the variable (0x692910, then 0x6314c0).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn status_v(&mut self, v: Id<GNode>) -> i32 {
        let _ = v;
        not_ported("DCM_status_v", 0x39_aa50, EQUATIONS)
    }

    /// `DCM_value(ds, v)` (0x39aae0): the value of a variable (0x692ae0, 0x632380, `enquire_value` 0xb7dca0).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn variable_value(&mut self, v: Id<GNode>) -> f64 {
        let _ = v;
        not_ported("DCM_value", 0x39_aae0, EQUATIONS)
    }

    /// `DCM_add_p_to_e(ds, ac, e, p)` (0x39a890): add a p node to the equation `e`,
    /// `DCM2_idimension_system::add_p_to_e` (0x62d260). The port has no p node, thus the entry takes no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn add_p_to_e(&mut self, ac: AppPtr, e: Id<ENode>) -> i32 {
        let _ = (ac, e);
        not_ported("DCM_add_p_to_e", 0x39_a890, P_NODES)
    }

    /// `DCM_erase_p(ds, p)` (0x39a960): the erase of a p node (0x6921e0). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn erase_p(&mut self) {
        not_ported("DCM_erase_p", 0x39_a960, P_NODES)
    }

    /// `DCM_status_p(ds, p)` (0x39aa70): the status +256 of a p node (0x692990, then 0x854d10). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn status_p(&mut self) -> i32 {
        not_ported("DCM_status_p", 0x39_aa70, P_NODES)
    }

    /// `DCM_fix_p(ds, p)` (0x39ab70): `DCM2_idimension_system::fix(DCM2_p_node *)` (0x854840). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn fix_p(&mut self) {
        not_ported("DCM_fix_p", 0x39_ab70, P_NODES)
    }

    /// `DCM_add_dp(ds, ad, p1, p2)` (0x39a7e0): a d node between two p nodes, `dimension_system::add_d(void *, p_node
    /// *, p_node *)` (0x39fc50). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn add_dp(&mut self, ad: AppPtr) -> Option<Id<DNode>> {
        let _ = ad;
        not_ported("DCM_add_dp", 0x39_a7e0, P_NODES)
    }

    /// `DCM_parameter_node(ds, ap, g, d)` (0x39ab40): the p node of the dimension `d` on the geometry `g`,
    /// `DCM2_idimension_system::parameter_node` (0x8577a0). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn parameter_node(&mut self, ap: AppPtr, g: Id<GNode>, d: Id<DNode>) -> ! {
        let _ = (ap, g, d);
        not_ported("DCM_parameter_node", 0x39_ab40, P_NODES)
    }

    /// `DCM_parameter_node_at_end(ds, ap, d, end)` (0x39ab50): the p node of an end of the dimension `d`,
    /// `DCM2_idimension_system::parameter_node` (0x857c60). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn parameter_node_at_end(&mut self, ap: AppPtr, d: Id<DNode>, end: i32) -> ! {
        let _ = (ap, d, end);
        not_ported("DCM_parameter_node_at_end", 0x39_ab50, P_NODES)
    }
}
