//! The entries of the equation and variable subsystem: variables (v nodes), p nodes, and equations (e nodes).
//!
//! The port has no equations yet (task B.2). Each entry stops with a panic that names the C function and its address.
//! The notes give the subsystem in section 47.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode, RNode};
use crate::model::arena::Id;

/// Stop at an entry of the equation subsystem that has no port.
#[cold]
#[track_caller]
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the equations and variables comes with task B.2")
}

impl<F: Application> System<F> {
    /// `DCM_add_v(ds, av)` (0x39a800): a free variable, `DCM2_idimension_system::add_v(void *)` (0x62cb10).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn add_v(&mut self, av: AppPtr) -> ! {
        let _ = av;
        not_ported("DCM_add_v", 0x39_a800)
    }

    /// `DCM_add_vd(ds, av, d)` (0x39a810): the variable of the dimension `d`,
    /// `DCM2_idimension_system::add_v(void *, DCM2_v_node *, bool *)` (0x62cb90).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn add_vd(&mut self, av: AppPtr, d: Id<DNode>) -> ! {
        let _ = (av, d);
        not_ported("DCM_add_vd", 0x39_a810)
    }

    /// `DCM_add_vr(ds, av, r)` (0x39a820): the variable of the dimension `r` on one geometry,
    /// `DCM2_idimension_system::add_v(void *, DCM2_v_node *, bool *)` (0x62cb90).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables yet (task B.2).
    pub fn add_vr(&mut self, av: AppPtr, r: Id<RNode>) -> ! {
        let _ = (av, r);
        not_ported("DCM_add_vr", 0x39_a820)
    }

    /// `DCM_add_e(ds, ae)` (0x39a830): an equation, `DCM2_idimension_system::add_e(void *, bool)` (0x62cc90).
    ///
    /// # Panics
    ///
    /// Always: the port has no equations yet (task B.2).
    pub fn add_e(&mut self, ae: AppPtr) -> ! {
        let _ = ae;
        not_ported("DCM_add_e", 0x39_a830)
    }

    /// `DCM_parameter_node(ds, ap, g, d)` (0x39ab40): the p node of the dimension `d` on the geometry `g`,
    /// `DCM2_idimension_system::parameter_node` (0x8577a0).
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes yet (task B.2).
    pub fn parameter_node(&mut self, ap: AppPtr, g: Id<GNode>, d: Id<DNode>) -> ! {
        let _ = (ap, g, d);
        not_ported("DCM_parameter_node", 0x39_ab40)
    }

    /// `DCM_parameter_node_at_end(ds, ap, d, end)` (0x39ab50): the p node of an end of the dimension `d`,
    /// `DCM2_idimension_system::parameter_node` (0x857c60).
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes yet (task B.2).
    pub fn parameter_node_at_end(&mut self, ap: AppPtr, d: Id<DNode>, end: i32) -> ! {
        let _ = (ap, d, end);
        not_ported("DCM_parameter_node_at_end", 0x39_ab50)
    }
}
