//! The entries of the help parameters: `DCM_help_parameter` and `DCM_help_parameters`.
//!
//! The spline entries `DCM_add_spline_g` and `DCM_spline_evaluator` are in [`super::spline`]. The notes give the
//! subsystem in section 123. An ellipse enters through `add_g` (refer to [`super::ellipse`]).

use dcm_frustum::app::Application;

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

/// The help parameter of an end with no help object for a defined implementation of
/// `DCM2_dimension_data::dimension_parameter` (0x384810), which sets its local to 0.0 before slot 15. The value is the
/// convention of the original for a help object with no parameter: slot 4 of a help vector (0x619b50) gives 0.0. The
/// original returns its unset local (an undefined behaviour), thus the comparison of the generated models with this
/// path has the rows of `dcm_oracle::known::ORIGINAL_UB`.
pub const DEFINED_HELP_PARAMETER: f64 = 0.0;

/// Stop at an entry of the curve subsystem that has no port.
#[cold]
#[track_caller]
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the ellipses, splines, and help parameters comes with task B.3")
}

impl<F: Application> System<F> {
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

    /// `DCM_help_parameters(ds, d, values)` (0x39ab10): the result and the two help parameters of `d`. O(1).
    ///
    /// `dimension_system::help_parameters` (0x3a5500) calls `DCM2_d_node::enquire_help_parameters` (0x4076f0) through
    /// the manager (0x692b90). That function takes the dimension data of the node (slot 40, also for an r node) and
    /// writes `dimension_parameter(true)` (0x384810), then `dimension_parameter(false)`. Each one is slot 15 of the data
    /// (`DCM2_dimension_data::help_parameter`, 0x37fdf0) on the dim end +32 (true, the end 0 of the port) or +40
    /// (false, the end 1). The result is slot 6 of the data (`single_geometry`): 0 for `DCM2_dimension_data`
    /// (0x3124f0), and 1 for `DCM2_single_geometry_dimension_data` (0x388eb0), whose slot 15 (0x37fbe0) also gives
    /// slot 4 of the help object when the byte +146 is clear.
    ///
    /// A dim end with a help object gives `DCM2_dim_end::help_parameter` (0x389800), thus
    /// `frustum_dimension_parameter` (0x386340). The manager globals byte +146 is set only while the journal or the
    /// transmit file is written, thus the value is slot 4 of the help object (`parameter(true)`) with no callback: the
    /// parameter of a help parameter (0x61b340), and 0.0 for a help vector (0x619b50). The PGM conversion
    /// (`DCM2_internal_to_external_parameter_conversion`, 0x6992e0) does not change the values: the method writes the
    /// values that it read before the conversion back.
    ///
    /// A missing dim end (0x37fdf0) or a dim end with no help object (0x389800) makes slot 15 return 0 with no write
    /// into the local `[rsp+8]` of `dimension_parameter`, and the original then returns that unset stack value: an
    /// undefined behaviour (measured with `gdb`: often the stack-protector canary, which changes at each run). That
    /// value is `None` here, and [`DEFINED_HELP_PARAMETER`] is the value of a defined implementation.
    #[must_use]
    pub fn help_parameters(&self, d: HelpDimension) -> (i32, [Option<f64>; 2]) {
        let v = match d {
            HelpDimension::D(d) => super::nodes::VNode::D(d),
            HelpDimension::R(r) => super::nodes::VNode::R(r),
        };
        let data = self.data(v);
        let state = self.globals.apply_state;
        let value = |i: usize| match (&data.parameters[i], &data.vectors[i]) {
            (Some(end), _) => Some(end.help.parameter(state, true)),
            (None, Some(_)) => Some(0.0),
            (None, None) => None,
        };
        (i32::from(data.single_geometry), [value(0), value(1)])
    }

    /// [`Self::help_parameters`] with [`DEFINED_HELP_PARAMETER`] for an end with no help object, where the original
    /// returns its unset local (`DCM2_dimension_data::dimension_parameter`, 0x384810). O(1).
    #[must_use]
    pub fn defined_help_parameters(&self, d: HelpDimension) -> (i32, [f64; 2]) {
        let (result, values) = self.help_parameters(d);
        (result, values.map(|v| v.unwrap_or(DEFINED_HELP_PARAMETER)))
    }
}
