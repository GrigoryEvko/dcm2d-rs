//! The help slots of the interface that change a help point: 127 and 128 `set_help_parameter`, and 130
//! `update_edge_help_points`.

use dcm_frustum::app::Application;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, GNode};

/// The geometry types with a help point in the dimension data: the mask 0x3C107C of
/// `DCM2_dimension_data::enquire_help_point(geometry)` (slot 16, 0x382d00).
const HELP_POINT_TYPES: u32 = 0x003C_107C;

/// The internal status `OVER_DEF` (3): `update_edge_help_points` passes a d node with this status or a lower one.
const OVER_DEF: i32 = 3;

impl<F: Application> System<F> {
    /// Slot 127 `set_help_parameter(d, g, t)` (0x811a00). The status is 0 for a help parameter and 2 for a help
    /// vector. O(1).
    ///
    /// Slot 320 of `d` gives its dimension data, and slot 16 of the data (`enquire_help_point(geometry)`, 0x382d00)
    /// the help object of the end whose geometry is the geometry of `g` (`matches_fp`, end 0 first), for a geometry
    /// type of the mask 0x3C107C. Slot 10 of the help object (`am_i_a_parameter`, 0x61d390) is true only for a help
    /// parameter: then slot 8 (`new_parameter(t)`, 0x61b500) and `DCM2_frustum_wrapper::dimension_parameter_update(t,
    /// data, geometry, globals)` (0x55f830). The wrapper first calls `DCM2_internal_to_external_parameter_conversion`
    /// (0x5c8be0), which acts only for a geometry with a PGM frustum pointer (+48), and with a value discarded. Then
    /// the frustum function `dimension_parameter_update(t, d, g)` with the application pointers of the data (+24) and
    /// of the geometry. The value is `t` as the profile manager gives it.
    ///
    /// # Panics
    ///
    /// For an end with no help object (the original calls a slot of a null pointer), for a geometry with a PGM frustum
    /// pointer (slot 90 of the profile manager), and for a d node of the PGM frustum (the flag 0x20 of the data, slot 78
    /// of the profile manager).
    pub fn pgm_set_help_parameter_on(&mut self, d: Id<DNode>, g: Id<GNode>, t: f64) -> u8 {
        let geometry = self.g_nodes[g].geometry;
        let in_mask = u32::try_from(self.geometry(g).kind.0)
            .ok()
            .filter(|&k| k <= 21)
            .is_some_and(|k| HELP_POINT_TYPES >> k & 1 != 0);
        let ends = self.d_ends(d);
        let end = if in_mask {
            ends.iter()
                .position(|&e| self.matches_fp(self.g_nodes[e].geometry, geometry))
        } else {
            None
        };
        let Some(i) = end.filter(|&i| self.d_nodes[d].data.help_points[i]) else {
            not_ported(
                "set_help_parameter of an end with no help object (the original calls a slot of a null pointer)",
                0x81_1a00,
            );
        };
        if self.d_nodes[d].data.parameters[i].is_none() {
            return 2;
        }
        self.new_help_parameter(d, i, t);
        if !self.geometry(g).pgm.pointer.is_null() {
            not_ported(
                "DCM2_internal_to_external_parameter_conversion of a geometry with a PGM frustum pointer (slot 90 of \
                 the profile manager)",
                0x5c_8be0,
            );
        }
        if self.d_nodes[d].data.flags & flags::VALUE_ARGUMENT != 0 {
            not_ported(
                "dimension_parameter_update of a d node of the PGM frustum (slot 78 of the profile manager)",
                0x55_f830,
            );
        }
        let (ad, ag) = (self.d_nodes[d].app, self.geometry(g).app);
        self.send_frustum_reads();
        self.app.dimension_parameter_update(t, ad, ag);
        0
    }

    /// Slot 128 `set_help_parameter(d, end, t)` (0x811ac0): the help object of the end 0 for `end` = 0, else of the
    /// end 1 (`DCM2_dimension_data::enquire_help_point(bool)`, 0x386720). A help parameter gets `new_parameter(t)`
    /// (slot 8) and the status 0, and a help vector gives the status 2. No frustum call. O(1).
    ///
    /// # Panics
    ///
    /// For an end with no help object (the original calls a slot of a null pointer).
    pub fn pgm_set_help_parameter_of_end(&mut self, d: Id<DNode>, end: i32, t: f64) -> u8 {
        let i = usize::from(end != 0);
        if !self.d_nodes[d].data.help_points[i] {
            not_ported(
                "set_help_parameter of an end with no help object (the original calls a slot of a null pointer)",
                0x81_1ac0,
            );
        }
        if self.d_nodes[d].data.parameters[i].is_none() {
            return 2;
        }
        self.new_help_parameter(d, i, t);
        0
    }

    /// `DCM2_help_parameter::new_parameter(t)` (slot 8, 0x61b500) of the help parameter of the end `i` of `d`: the
    /// base parameter gets `t` in the parametric limits of the geometry of the end (slot 66 of the geometry +64 of the
    /// help object, which is the geometry of the end g node). O(1).
    fn new_help_parameter(&mut self, d: Id<DNode>, i: usize, t: f64) {
        let curve = self.d_ends(d)[i];
        let limits = self.curve_limits(curve);
        let tol = self.globals.resolutions.relative;
        if let Some(end) = self.d_nodes[d].data.parameters[i].as_mut() {
            end.help.new_parameter(t, limits, tol);
        }
    }

    /// Slot 130 `update_edge_help_points(g)` (0x811bd0): `DCM2_idim_sys_manager::update_edge_help_points` (0x826ee0)
    /// calls `DCM2_idimension_system::update_edge_help_points(g)` (0x826c00) on the partition of `g`. The result is 1
    /// (the slot gives the result of the manager), and 0 for a null node. O(b) in the bonds of `g`.
    ///
    /// The position p of the point `g` (slot 50 of the geometry, `value(true)`) in the state of its g2 globals. Then
    /// each bond of `g` from the head: a d node that is not a system d node (slot 129, `system(false)`), of the type 6
    /// (`COINCIDENT`), with an internal status more than 3 (`OVER_DEF`, unsigned), not "not consistent" (6 thru 9),
    /// not 10, and not 16, and whose other end is an alias parametric (`an_alias_parametric`). The help point of the
    /// end of the other bond (`DCM2_d_node::enquire_help_point(h)`, 0x407620: the end 0 if the other bond is the first
    /// bond of `d`) gives q (slot 3, `vector(true)`). With L ≤ |p − q| (L the linear resolution), the original moves
    /// the help point with `DCM2_gm_turning_point`.
    ///
    /// # Panics
    ///
    /// For a help point that is L or more away from the point (`DCM2_gm_turning_point` and slot 28 of the help object
    /// have no port), and for a help object that is not a help parameter.
    pub fn pgm_update_edge_help_points(&mut self, g: Option<Id<GNode>>) -> u8 {
        let Some(g) = g else {
            return 0;
        };
        let p = self.partition_of(g);
        self.use_g2(p);
        let view = self.bond_globals().view;
        let point = self.bond_geometry(g).value(&view);
        let linear = self.globals.resolutions.linear;
        let k = status_slot(self.globals.apply_state.0);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if self.d_system(d) || self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let status = self.d_nodes[d].s_status[k];
            let passed =
                (status as u32) <= OVER_DEF as u32 || (6..=9).contains(&status) || status == 10 || status == 16;
            if passed {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if !self.an_alias_parametric(other) {
                continue;
            }
            let i = usize::from(self.d_nodes[d].bonds[0] != pair);
            let data = &self.d_nodes[d].data;
            if !data.help_points[i] {
                continue;
            }
            let Some(end) = data.parameters[i] else {
                not_ported(
                    "update_edge_help_points with a help vector on an alias parametric",
                    0x82_6c00,
                );
            };
            let curve = self.bond_geometry(other);
            let q = crate::construct::spline_root::help_parameter_point(&curve, &end.help, &view);
            let distance = (point - q).length().abs();
            if linear <= distance {
                not_ported(
                    "update_edge_help_points of a help point away from its point (DCM2_gm_turning_point and slot 28 \
                     of the help object)",
                    0x82_6c00,
                );
            }
        }
        1
    }
}
