//! The d node slots that SYMMETRIC (9), EQUAL_DISTANCE (13), MIDPOINT (14), and NORMAL (18) override (task B.4).
//!
//! The port calls the functions of the base class `DCM2_d_node` by their names. The original calls them through the
//! vtable of the d node. The four types have their own vtables: SYMMETRIC 0xdbb430 (`DCM2_symmetric_d_node`),
//! MIDPOINT 0xdf3170 (`DCM2_midpoint_d_node`), EQUAL_DISTANCE 0xdc0668 (`DCM2_equal_distance_d_node`, the vptr
//! that `add_d`, 0x465250, writes), and NORMAL 0xdf9000 (`DCM2_normal_d_node`, the vptr of the constructor 0x73ea00).
//! [`OVERRIDES`] gives each slot of the primary vtable (slots 0 to 331) that differs from the base vtable 0xdb7590,
//! measured in the relocations of `.data.rel.ro` (the NORMAL with `gdb`). The destructors (slots 0 and 1) and the
//! export functions are not in the table. The NORMAL has no rows for the slots that the port has: 42 and 43 (the
//! output status), 107 (`satisfied`), 189 (`reset_for_compute`), and 207 (`normal_constraint`). Refer to
//! [`super::normal`].
//!
//! A ported function of the base class that a stage calls on one of these d nodes calls `stop_at_override` first.
//! Thus a d node of the three types does not silently run the code of the base class.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::DNode;
use crate::model::arena::Id;

/// One overridden slot: the slot, the constraint type, the name of the function, and its address.
pub type Override = (u16, i32, &'static str, u32);

/// The slots of the primary vtable that the three types override, by slot. Each row gives the slot, the type, the
/// function, and its address.
pub const OVERRIDES: &[Override] = &[
    (21, 9, "DCM2_symmetric_d_node::erase", 0x41_5110),
    (21, 13, "DCM2_equal_dimension_d_node::erase", 0x46_5530),
    (21, 14, "DCM2_midpoint_d_node::erase", 0x6e_48c0),
    (21, 18, "DCM2_normal_d_node::erase", 0x74_03f0),
    (37, 9, "DCM2_symmetric_d_node::clean_up", 0x41_4e50),
    (37, 13, "DCM2_equal_dimension_d_node::clean_up", 0x46_5510),
    (37, 14, "DCM2_midpoint_d_node::clean_up", 0x6e_3640),
    (37, 18, "DCM2_normal_d_node::clean_up", 0x74_03c0),
    (42, 9, "DCM2_symmetric_d_node::compute_output_status", 0x40_1890),
    (42, 13, "DCM2_equal_dimension_d_node::compute_output_status", 0x46_5970),
    (42, 14, "DCM2_midpoint_d_node::compute_output_status", 0x6e_36b0),
    (45, 13, "DCM2_equal_dimension_d_node::set_frustum_pointer", 0x46_5940),
    (51, 13, "DCM2_equal_dimension_d_node::initialise", 0x46_55e0),
    (52, 9, "DCM2_symmetric_d_node::activate", 0x40_03a0),
    (60, 9, "DCM2_symmetric_d_node::set_root_number", 0x40_1a30),
    (72, 9, "DCM2_symmetric_d_node::originating", 0x40_2730),
    (77, 13, "DCM2_equal_dimension_d_node::equal_size", 0x2a_2dd0),
    (89, 9, "DCM2_symmetric_d_node::prepare_for_resolve", 0x41_3700),
    (89, 13, "DCM2_equal_distance_d_node::prepare_for_resolve", 0x46_64b0),
    (89, 14, "DCM2_midpoint_d_node::prepare_for_resolve", 0x6e_4560),
    (89, 18, "DCM2_normal_d_node::prepare_for_resolve", 0x74_3750),
    (92, 18, "DCM2_normal_d_node::measured_value", 0x74_05a0),
    (107, 9, "DCM2_symmetric_d_node::satisfied", 0x40_1960),
    (107, 13, "DCM2_equal_dimension_d_node::satisfied", 0x46_2f00),
    (113, 9, "DCM2_symmetric_d_node::identical_dimension", 0x40_0350),
    (
        115,
        13,
        "DCM2_equal_dimension_d_node::initialise_help_point_transforms",
        0x46_5740,
    ),
    (133, 9, "DCM2_symmetric_d_node::construct_and_store", 0x53_ea70),
    (133, 13, "the slot 133 of DCM2_equal_distance_d_node", 0x53_eb90),
    (133, 14, "the slot 133 of DCM2_midpoint_d_node", 0x53_ee30),
    (133, 18, "DCM2_normal_d_node::construct_and_store", 0x53_e950),
    (146, 9, "DCM2_symmetric_d_node::application_between_rigid", 0x6f_a020),
    (146, 13, "the slot 146 of DCM2_equal_distance_d_node", 0x6f_a240),
    (146, 14, "the slot 146 of DCM2_midpoint_d_node", 0x6f_9ea0),
    (153, 18, "DCM2_normal_d_node::calculate_enquired_help_point", 0x74_0700),
    (154, 13, "DCM2_equal_dimension_d_node::update_globals", 0x46_54b0),
    (159, 9, "DCM2_symmetric_d_node::originating_d", 0x40_1380),
    (172, 14, "DCM2_midpoint_d_node::third_node", 0x6f_05f0),
    (173, 13, "DCM2_equal_dimension_d_node::fourth_node", 0x61_f250),
    (174, 9, "DCM2_symmetric_d_node::third_gnode", 0x41_6e30),
    (174, 13, "DCM2_equal_dimension_d_node::third_gnode", 0x36_2ae0),
    (174, 14, "DCM2_midpoint_d_node::third_gnode", 0x6f_0600),
    (175, 14, "DCM2_midpoint_d_node::midpoint", 0x6e_35c0),
    (176, 13, "DCM2_equal_dimension_d_node::eq_dist_gn3", 0x2a_2db0),
    (177, 13, "the slot 177 of DCM2_equal_dimension_d_node", 0x2a_2dc0),
    (183, 9, "DCM2_symmetric_d_node::pp_alignment_satisfied", 0x85_bd40),
    (184, 9, "the slot 184 of DCM2_symmetric_d_node", 0x85_bfd0),
    (189, 13, "DCM2_equal_dimension_d_node::reset_for_compute", 0x46_58e0),
    (190, 13, "DCM2_equal_dimension_d_node::output_help_points", 0x46_19c0),
    (191, 13, "DCM2_equal_dimension_d_node::reset_done_output", 0x46_5950),
    (194, 13, "DCM2_equal_dimension_d_node::update_help_points", 0x46_1cf0),
    (194, 18, "DCM2_normal_d_node::update_help_points", 0x74_0450),
    (195, 18, "DCM2_normal_d_node::update_help_data", 0x74_04e0),
    (
        198,
        18,
        "DCM2_normal_d_node::enquire_computed_help_parameter",
        0x73_ee40,
    ),
    (208, 18, "DCM2_normal_d_node::normal_d_node", 0x74_3eb0),
    (226, 9, "DCM2_symmetric_d_node::symmetric_d_node", 0x41_6e50),
    (227, 14, "DCM2_midpoint_d_node::midpoint_d_node", 0x6f_05d0),
    (228, 13, "DCM2_equal_distance_d_node::equal_distance_d_node", 0x36_2b30),
    (229, 13, "the slot 229 of DCM2_equal_distance_d_node", 0x36_2b40),
    (259, 13, "DCM2_equal_distance_d_node::model_satisfied", 0x6f_c300),
    (280, 9, "DCM2_symmetric_d_node::rigid_star_node", 0x40_1860),
    (284, 9, "DCM2_symmetric_d_node::null_star_pointer", 0x41_6e40),
    (284, 14, "DCM2_midpoint_d_node::null_star_pointer", 0x6f_05e0),
    (285, 9, "DCM2_symmetric_d_node::construction_star_node", 0x3f_e3c0),
    (285, 14, "DCM2_midpoint_d_node::midpt_star", 0x6e_35d0),
    (287, 9, "DCM2_symmetric_d_node::symmetry_axis", 0x26_9320),
    (288, 9, "DCM2_symmetric_d_node::symmetry_star", 0x2a_2d70),
    (297, 14, "DCM2_midpoint_d_node::midpt_star", 0x6e_35d0),
    (306, 9, "DCM2_symmetric_d_node::replace_ref", 0x40_3370),
    (306, 13, "DCM2_equal_dimension_d_node::replace_ref", 0x46_59e0),
    (306, 14, "DCM2_midpoint_d_node::replace_ref", 0x6e_3660),
    (307, 9, "DCM2_symmetric_d_node::get_g", 0x28_9e40),
    (307, 13, "the slot 307 of DCM2_equal_dimension_d_node", 0x28_97b0),
    (307, 14, "the slot 307 of DCM2_midpoint_d_node", 0x28_9b40),
    (
        318,
        13,
        "DCM2_equal_dimension_d_node::inappropriate_half_space_update",
        0x46_1a00,
    ),
    (319, 13, "DCM2_equal_dimension_d_node::half_space_3", 0x36_2af0),
    (320, 13, "the slot 320 of DCM2_equal_dimension_d_node", 0x36_2b00),
    (
        321,
        13,
        "DCM2_equal_dimension_d_node::get_half_space_for_xmt",
        0x46_5760,
    ),
    (
        322,
        13,
        "DCM2_equal_distance_d_node::set_unspecified_chiralities",
        0x46_1d50,
    ),
    (326, 14, "DCM2_midpoint_d_node::load_into_bond", 0x68_2fc0),
];

/// Return the override of a slot for a constraint type, or `None` if the type uses the base function. O(k) in the
/// rows of [`OVERRIDES`].
#[must_use]
pub fn override_of(slot: u16, kind: i32) -> Option<&'static Override> {
    OVERRIDES.iter().find(|&&(s, t, ..)| s == slot && t == kind)
}

impl<F: Application> System<F> {
    /// The stop of a ported function of the base class `DCM2_d_node` (slot `slot`) for a d node of a type that
    /// overrides the slot. O(k) in the rows of [`OVERRIDES`].
    ///
    /// # Panics
    ///
    /// If the type of `d` overrides `slot`. The message gives the function of the override and its address.
    ///
    /// A star d node of a midpoint (`DCM2_midstar_d_node`, the types 47 and 48) uses the table
    /// [`super::star::MIDSTAR_D_OVERRIDES`].
    pub(crate) fn stop_at_override(&self, d: Id<DNode>, slot: u16) {
        let kind = self.d_nodes[d].kind.0;
        if let Some(&(_, _, name, address)) = override_of(slot, kind) {
            panic!("{name} ({address:#x}, slot {slot} of the type {kind}) comes with task B.4");
        }
        if matches!(kind, 47 | 48) && self.star_of_d(d).is_some() {
            let row = super::star::MIDSTAR_D_OVERRIDES.iter().find(|o| o.0 == slot);
            if let Some(&(_, name, address)) = row {
                panic!("{name} ({address:#x}, slot {slot} of a star d node of the type {kind}) comes with task B.4");
            }
        }
        self.stop_at_symmetry_star_override(d, slot);
        self.stop_at_patterned_override(d, slot);
        self.stop_at_pattern_star_override(d, slot);
        self.stop_at_patterned_2d_override(d, slot);
        self.stop_at_equal_relative_transform_override(d, slot);
        self.stop_at_equal_parameter_override(d, slot);
        self.stop_at_directed_override(d, slot);
    }

    /// The stop of [`Self::stop_at_override`] for a star d node of a symmetry star (the types 40 and 41), with the
    /// table [`super::rigid_star::SYMMETRY_D_OVERRIDES`]. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If the class `DCM2_symmetry_d_node` overrides `slot`.
    fn stop_at_symmetry_star_override(&self, d: Id<DNode>, slot: u16) {
        let kind = self.d_nodes[d].kind.0;
        if matches!(kind, 40 | 41) && self.symmetry_star_of_d(d).is_some() {
            let row = super::rigid_star::SYMMETRY_D_OVERRIDES.iter().find(|o| o.0 == slot);
            if let Some(&(_, name, address)) = row {
                panic!(
                    "{name} ({address:#x}, slot {slot} of a symmetry star d node of the type {kind}) comes with task B.4"
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_has_one_row_for_each_slot_and_type() {
        for (i, a) in OVERRIDES.iter().enumerate() {
            assert!(matches!(a.1, 9 | 13 | 14 | 18), "row {i} has the type {}", a.1);
            assert!(a.0 < 332, "row {i} is outside the primary vtable");
            assert!(
                !OVERRIDES[i + 1..].iter().any(|b| b.0 == a.0 && b.1 == a.1),
                "row {i} has a second row"
            );
        }
        assert!(OVERRIDES.windows(2).all(|w| w[0].0 <= w[1].0), "the rows go by slot");
    }

    #[test]
    fn the_midpoint_has_its_own_loader_and_the_symmetry_its_own_root_number() {
        assert_eq!(override_of(326, 14).map(|o| o.3), Some(0x68_2fc0));
        assert_eq!(override_of(60, 9).map(|o| o.3), Some(0x40_1a30));
        assert_eq!(override_of(60, 14), None, "MIDPOINT uses the base set_root_number");
        assert_eq!(override_of(52, 13), None, "EQUAL_DISTANCE uses the base activate");
    }
}
