//! The entries of the splines and of the help parameters: `DCM_add_spline_g`, `DCM_help_parameter`,
//! `DCM_help_parameters`, and `DCM_spline_evaluator`.
//!
//! The port has no splines and no help parameters yet (task B.3). Each entry stops with a panic that names the C
//! function and its address. The notes give the subsystem in section 123. An ellipse enters through `add_g`, and the
//! port stops later, at its first use of an ellipse.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode, RNode};
use crate::model::arena::Id;

/// A dimension node that the help parameter functions accept: a d node, or an r node, which COMSOL passes as a
/// `d_node *` (`CGParameter::getParVal`, BCH 0x803e0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum HelpDimension {
    /// A d node from `DCM_add_d`, `DCM_add_d3`, or `DCM_add_d4`
    D(Id<DNode>),
    /// An r node from `DCM_add_r`
    R(Id<RNode>),
}

/// Stop at an entry of the curve subsystem that has no port.
#[cold]
#[track_caller]
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the ellipses, splines, and help parameters comes with task B.3")
}

impl<F: Application> System<F> {
    /// `DCM_add_g(ds, ap)` of an ellipse (`dimension_system::add_g`, 0x39ca60), after `g_identify` gives 3: the
    /// `DCM2_ellipse` (constructor
    /// 0x43e210) reads `ellipse_center`, `ellipse_direction`, `ellipse_major_radius`, and `ellipse_minor_radius`
    /// (`update_system_geometry`, 0x43f320).
    ///
    /// # Panics
    ///
    /// Always: the port has no ellipses yet (task B.3).
    pub(crate) fn add_ellipse_g(&mut self, ap: AppPtr) -> ! {
        let _ = ap;
        not_ported("DCM_add_g of an ellipse", 0x39_ca60)
    }

    /// `DCM_add_spline_g(ds, ap, data, status)` (0x39a6c0): a B-spline from a `DCM_bs_data`,
    /// `DCM2_idim_sys_manager::add_spline_g` (0x68c7b0) and `DCM2_idimension_system::add_spline_g` (0x99f8d0).
    ///
    /// # Panics
    ///
    /// Always: the port has no splines yet (task B.3).
    pub fn add_spline_g(&mut self, ap: AppPtr) -> ! {
        let _ = ap;
        not_ported("DCM_add_spline_g", 0x39_a6c0)
    }

    /// `DCM_help_parameter(ds, g, d)` (0x39ab00): the help parameter of `d` on `g`, slot 197 of the d node
    /// (`DCM2_d_node::enquire_help_parameter`, 0x3fefd0).
    ///
    /// # Panics
    ///
    /// Always: the port has no help parameters yet (task B.3).
    pub fn help_parameter(&mut self, g: Id<GNode>, d: HelpDimension) -> ! {
        let _ = (g, d);
        not_ported("DCM_help_parameter", 0x39_ab00)
    }

    /// `DCM_help_parameters(ds, d, values)` (0x39ab10): the two help parameters of `d`,
    /// `DCM2_d_node::enquire_help_parameters` (0x4076f0).
    ///
    /// # Panics
    ///
    /// Always: the port has no help parameters yet (task B.3).
    pub fn help_parameters(&mut self, d: HelpDimension) -> ! {
        let _ = d;
        not_ported("DCM_help_parameters", 0x39_ab10)
    }

    /// `DCM_spline_evaluator(ds, g, t, n, side, values)` (0x39a730): the point and the first `n` derivatives of the
    /// spline `g` at the parameter `t`, `DCM2_idimension_system::spline_evaluator` (0x98ba80).
    ///
    /// # Panics
    ///
    /// Always: the port has no splines yet (task B.3).
    pub fn spline_evaluator(&mut self, g: Id<GNode>, t: f64, n: i32, side: i32) -> ! {
        let _ = (g, t, n, side);
        not_ported("DCM_spline_evaluator", 0x39_a730)
    }
}
