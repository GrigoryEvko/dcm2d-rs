//! The entries of the splines and of the help parameters: `DCM_add_spline_g`, `DCM_help_parameter`,
//! `DCM_help_parameters`, and `DCM_spline_evaluator`.
//!
//! The port has no splines yet (task B.3). Each spline entry stops with a panic that names the C function and its
//! address. The notes give the subsystem in section 123. An ellipse enters through `add_g` (refer to
//! [`super::ellipse`]).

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

    /// `DCM_help_parameter(ds, g, d)` (0x39ab00): the help parameter of `d` on `g`. The manager (0x692b30) calls slot
    /// 197 of the d node (`DCM2_d_node::enquire_help_parameter`, refer to [`Self::enquire_help_parameter`]). Then the
    /// C++ method converts the value with `DCM2_internal_to_external_parameter_conversion` (0x6992e0), which changes
    /// it only with a PGM: the port has no PGM. O(1).
    ///
    /// # Panics
    ///
    /// For an r node (a CURVE_LENGTH, task B.3), and for an end with no help parameter.
    pub fn help_parameter(&mut self, g: Id<GNode>, d: HelpDimension) -> f64 {
        match d {
            HelpDimension::D(d) => self.enquire_help_parameter(d, g),
            HelpDimension::R(_) => not_ported("DCM_help_parameter of an r node", 0x39_ab00),
        }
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
