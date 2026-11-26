//! The jobs of the 122 callbacks, and the codes of the output callbacks.
//!
//! The library calls the callbacks of one group at the same step of its work. The group of a
//! callback comes from its internal callers in the Linux build 78.3.0 (measured, unless a
//! group says "interpretation"). The test of this module makes sure that each field of
//! [`crate::FIELDS`] is in one group only.

/// The job of a callback. The documentation of each member tells when the library calls it.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Group {
    /// The library reads the type and the position of one geometry.
    ///
    /// `DCM2_idimension_system::add_g` calls `g_identify` through `DCM2_frustum_geometry_type`
    /// (0x5b3810). `DCM2_geometry::point_value`, `DCM2_geometry::circle_centre`,
    /// `DCM2_geometry::circle_radius`, and the `update_cached_value` methods read the position.
    /// No member has a default.
    GeometryRead,
    /// The library asks how it can move or change one geometry: zero radius, inversion,
    /// transform bias, scaling centre and direction, relative and copy transforms, start size.
    /// Each member except `size_start_value` has a default. The library asks
    /// `size_start_value_fn_registered` (0x540e40) before it calls `size_start_value`.
    GeometryProperty,
    /// The library reads one dimension: its type, its value, its help points, and its
    /// parameters. `add_d` and `add_r` call `DCM2_frustum_dimension_type` (0x383700).
    /// `DCM2_dimension_data::value` and `update_cache` call `dimension_value`.
    DimensionRead,
    /// The library asks which of the possible solutions the application wants: alignments,
    /// half spaces, rigidity, and the zero diamond. Each member has a default. The call checker
    /// decorator (`DCM2_frustum_call_checker`, 0x553170) examines most of these calls.
    Resolution,
    /// The library reads the multipliers and the start values of a pattern.
    Pattern,
    /// The library evaluates a parametric curve and its extensions, and asks the application
    /// to regenerate the curve. The members are necessary only if the model has a parametric
    /// curve (interpretation).
    Parametric,
    /// The library reads the side and the distance of an offset curve.
    Offset,
    /// The library reads the start value of a variable, and evaluates an equation or an
    /// inequality.
    VariableEquation,
    /// The library tells the application the new position or shape of a geometry.
    ///
    /// `DCM2_idimension_system::output_all_transforms` (0x634db0) calls `transform` and
    /// `set_radius` through `DCM2_gm_apply_transform` (0x5c1e40), after each evaluation.
    GeometryOutput,
    /// The library tells the application a new value of a dimension, a variable, a winding
    /// angle, or a pattern, after an evaluation.
    ValueOutput,
    /// The library tells the application a new status, after an evaluation.
    ///
    /// `DCM2_idimension_system::App_outputter::execute` (0x634fe0) gives the order. Refer to
    /// [`crate::app::StatusOutput`].
    StatusOutput,
    /// The automatic dimension, the automatic constraint, and the deduction functions ask for
    /// weights and send their results through these callbacks.
    /// `DCM2_autocon_output_equiv_class` calls `automatic_class`.
    Automatic,
    /// Abort tests, the erase notice, the task runner, and the debug messages.
    ///
    /// `DCM2_user_abort` (0x55b210, 295 callers in the solver) calls `abort_dcm`.
    Control,
}

/// The group of each field of [`crate::FIELDS`], by field name.
///
/// The order of this table is the order of the groups, not the order of the C table.
pub static MEMBERS: [(&str, Group); 122] = [
    ("g_identify", Group::GeometryRead),
    ("point_point", Group::GeometryRead),
    ("line_point", Group::GeometryRead),
    ("line_direction", Group::GeometryRead),
    ("circle_center", Group::GeometryRead),
    ("circle_radius", Group::GeometryRead),
    ("ellipse_center", Group::GeometryRead),
    ("ellipse_direction", Group::GeometryRead),
    ("ellipse_major_radius", Group::GeometryRead),
    ("ellipse_minor_radius", Group::GeometryRead),
    ("circle_allow_zero_radius", Group::GeometryProperty),
    ("circle_allow_inversion", Group::GeometryProperty),
    ("g_transform_bias", Group::GeometryProperty),
    ("v_transform_bias", Group::GeometryProperty),
    ("scaling_centre", Group::GeometryProperty),
    ("scale_direction", Group::GeometryProperty),
    ("relative_transform_transform", Group::GeometryProperty),
    ("copy_transform", Group::GeometryProperty),
    ("size_start_value", Group::GeometryProperty),
    ("dimension_type", Group::DimensionRead),
    ("equal_value_dimension_type", Group::DimensionRead),
    ("dimension_value", Group::DimensionRead),
    ("dimension_point", Group::DimensionRead),
    ("equal_distance_dimension_point", Group::DimensionRead),
    ("directed_distance", Group::DimensionRead),
    ("dimension_parameter", Group::DimensionRead),
    ("dimension_parameters", Group::DimensionRead),
    ("equal_distance_dimension_parameter", Group::DimensionRead),
    ("ellipse_dimension_parameter", Group::DimensionRead),
    ("winding_angle_start_value", Group::DimensionRead),
    ("dd_alignment", Group::Resolution),
    ("resolve_zero_diamond", Group::Resolution),
    ("equal_derivative_alignment", Group::Resolution),
    ("tangent_alignment", Group::Resolution),
    ("normal_alignment", Group::Resolution),
    ("dimension_alignment", Group::Resolution),
    ("symmetry_alignment", Group::Resolution),
    ("circular_pattern_alignment", Group::Resolution),
    ("dimension_rigid", Group::Resolution),
    ("dimension_half_space", Group::Resolution),
    ("equal_distance_half_space", Group::Resolution),
    ("pattern_multiplier", Group::Pattern),
    ("pattern_2d_multipliers", Group::Pattern),
    ("pattern_start_value", Group::Pattern),
    ("pattern_2d_start_value", Group::Pattern),
    ("parametric_limits", Group::Parametric),
    ("parametric_period", Group::Parametric),
    ("parametric_direction", Group::Parametric),
    ("parametric_evaluator", Group::Parametric),
    ("parametric_n_discons", Group::Parametric),
    ("parametric_discon_data", Group::Parametric),
    ("p_node_discon_side", Group::Parametric),
    ("parametric_extension_data", Group::Parametric),
    ("parametric_extension_parameters", Group::Parametric),
    ("parametric_extension_evaluator", Group::Parametric),
    ("parametric_regenerate", Group::Parametric),
    ("parametric_undo_regenerate", Group::Parametric),
    ("offset_orientation", Group::Offset),
    ("offset_distance", Group::Offset),
    ("variable_start_value", Group::VariableEquation),
    ("variable_dist_start_sign", Group::VariableEquation),
    ("variable_angle_value", Group::VariableEquation),
    ("equation_type", Group::VariableEquation),
    ("equation_constant_value", Group::VariableEquation),
    ("equation_coefficient_value", Group::VariableEquation),
    ("equation_residual", Group::VariableEquation),
    ("equation_derivative_value", Group::VariableEquation),
    ("equation_p_node_derivative_value", Group::VariableEquation),
    ("inequality_minimum", Group::VariableEquation),
    ("inequality_maximum", Group::VariableEquation),
    ("transform", Group::GeometryOutput),
    ("scale_transform", Group::GeometryOutput),
    ("bi_scale_transform", Group::GeometryOutput),
    ("update_copy_transform", Group::GeometryOutput),
    ("set_radius", Group::GeometryOutput),
    ("set_major_radius", Group::GeometryOutput),
    ("set_minor_radius", Group::GeometryOutput),
    ("size_transform", Group::GeometryOutput),
    ("spline_update", Group::GeometryOutput),
    ("spline_changed", Group::GeometryOutput),
    ("conic_update", Group::GeometryOutput),
    ("conic_changed", Group::GeometryOutput),
    ("update_offset_data", Group::GeometryOutput),
    ("dimension_point_update", Group::ValueOutput),
    ("equal_distance_dimension_point_update", Group::ValueOutput),
    ("dimension_parameter_update", Group::ValueOutput),
    ("dimension_parameters_update", Group::ValueOutput),
    ("equal_distance_dimension_parameter_update", Group::ValueOutput),
    ("variable_new_value", Group::ValueOutput),
    ("winding_angle_new_value", Group::ValueOutput),
    ("pattern_value_update", Group::ValueOutput),
    ("pattern_2d_value_update", Group::ValueOutput),
    ("g_status", Group::StatusOutput),
    ("new_underdefined_status", Group::StatusOutput),
    ("v_status", Group::StatusOutput),
    ("p_status", Group::StatusOutput),
    ("d_status", Group::StatusOutput),
    ("e_status", Group::StatusOutput),
    ("d_satisfied_status", Group::StatusOutput),
    ("r_satisfied_status", Group::StatusOutput),
    ("e_satisfied_status", Group::StatusOutput),
    ("circle_inverted", Group::StatusOutput),
    ("circle_just_inverted", Group::StatusOutput),
    ("spline_status", Group::StatusOutput),
    ("autodim_weight", Group::Automatic),
    ("autodim_dir_weight", Group::Automatic),
    ("automatic_dimension", Group::Automatic),
    ("automatic_dir_dimension", Group::Automatic),
    ("autocon_weight", Group::Automatic),
    ("autocon_weight3", Group::Automatic),
    ("automatic_class", Group::Automatic),
    ("automatic_constraint", Group::Automatic),
    ("automatic_constraint3", Group::Automatic),
    ("deduced_class", Group::Automatic),
    ("deduced_constraint", Group::Automatic),
    ("deduced_constraint4", Group::Automatic),
    ("abort_dcm", Group::Control),
    ("abort", Group::Control),
    ("erased_node", Group::Control),
    ("run_multiple_tasks", Group::Control),
    ("integration_debug_message", Group::Control),
    ("debug_message", Group::Control),
];

/// Return the group of a field, or `None` if no field has this name.
///
/// The search is linear: O(n) in the 122 members.
#[must_use]
pub fn group_of(name: &str) -> Option<Group> {
    MEMBERS.iter().find(|(n, _)| *n == name).map(|(_, g)| *g)
}

/// The output callbacks that the output blocker can stop, in the order of their codes.
///
/// The index of a name is its code in the internal enum `DCM2_frustum_output_call`. Each method
/// of `DCM2_frustum_output_blocker` (0x55c250 thru 0x55cc40) asks `block_call` with its code. If
/// the answer is true, the method does not call the application. The blocker does not keep the
/// call for later. `size_transform`, `spline_update`, `conic_update`, and `update_offset_data`
/// have no code, thus the blocker never stops them.
pub static OUTPUT_CALLS: [&str; 30] = [
    "bi_scale_transform",
    "scale_transform",
    "transform",
    "update_copy_transform",
    "dimension_point_update",
    "spline_changed",
    "spline_status",
    "conic_changed",
    "dimension_parameter_update",
    "dimension_parameters_update",
    "equal_distance_dimension_point_update",
    "equal_distance_dimension_parameter_update",
    "variable_new_value",
    "new_underdefined_status",
    "g_status",
    "v_status",
    "d_status",
    "e_status",
    "p_status",
    "d_satisfied_status",
    "r_satisfied_status",
    "e_satisfied_status",
    "circle_inverted",
    "circle_just_inverted",
    "winding_angle_new_value",
    "pattern_value_update",
    "pattern_2d_value_update",
    "set_radius",
    "set_major_radius",
    "set_minor_radius",
];

/// The rule of the output blocker that decides which codes of [`OUTPUT_CALLS`] it stops.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum BlockMode {
    /// Stop the three satisfied-status calls, codes 19 thru 21.
    /// Source: `DCM2_block_satisfied_op_calls::block_call` (0x55bed0).
    Satisfied,
    /// Stop all calls except the three radius outputs, codes 0 thru 26.
    /// Source: `DCM2_block_non_essential_op_calls::block_call` (0x55bee0).
    NonEssential,
}

impl BlockMode {
    /// Return true if the blocker stops the output call with this code.
    #[must_use]
    pub const fn blocks(self, code: u8) -> bool {
        match self {
            Self::Satisfied => code >= 19 && code <= 21,
            Self::NonEssential => code <= 26,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::FIELDS;

    #[test]
    fn each_field_has_one_group() {
        for field in &FIELDS {
            let n = MEMBERS.iter().filter(|(name, _)| *name == field.name).count();
            assert_eq!(n, 1, "field {}", field.name);
        }
        assert_eq!(MEMBERS.len(), FIELDS.len());
    }

    #[test]
    fn output_calls_are_output_fields() {
        for name in OUTPUT_CALLS {
            let group = group_of(name).unwrap_or_else(|| panic!("no field {name}"));
            assert!(
                matches!(group, Group::GeometryOutput | Group::ValueOutput | Group::StatusOutput),
                "{name} is in {group:?}"
            );
        }
    }

    #[test]
    fn block_modes_agree_with_the_codes() {
        let satisfied: Vec<_> = (0..30u8)
            .filter(|&c| BlockMode::Satisfied.blocks(c))
            .map(|c| OUTPUT_CALLS[usize::from(c)])
            .collect();
        assert_eq!(
            satisfied,
            ["d_satisfied_status", "r_satisfied_status", "e_satisfied_status"]
        );
        assert!(!BlockMode::NonEssential.blocks(27));
        assert!(BlockMode::NonEssential.blocks(26));
    }
}
