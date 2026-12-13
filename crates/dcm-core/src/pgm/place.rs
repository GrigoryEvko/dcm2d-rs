//! The walks that put the geometries and the help objects of a partition into the positions of their entries of the
//! positions caches of the PGM ([`super::positions`]), and back.
//!
//! # The original
//!
//! `DCM2_idimension_system` has three pairs of walks:
//!
//! - `place_help_points_in_initial_positions` (0x81f2c0) and `place_geometries_in_initial_positions` (0x821b80)
//! - `place_help_points_in_previous_positions` (0x81f4b0) and `place_geometries_in_previous_positions` (0x821f50)
//! - `place_help_points_in_current_positions` (0x81f6a0) and `place_geometries_in_current_positions` (0x822320)
//!
//! The initial and the previous walks first keep the current position of each object in its entry (slot 5 of the
//! entry, `store_current_*_position`), then put the object into the initial or the previous position of the entry
//! (slot 6 or slot 7). The current walk puts each object back into the kept position (slot 8). An object with no
//! entry, or a walk with no positions caches, does not change.
//!
//! `DCM2_idim_sys_manager::cache_drag_positions` (0x8227e0) uses the initial or the previous walk on each partition
//! before it makes the drag positions cache, and the current walk after it. `set_bond_chiralities_to_initial_positions`
//! (0x822540) uses the initial and the current walk around the root numbers of the partition.
//!
//! # The port
//!
//! The positions caches are [`super::Pgm::positions`]: the walks read and write the entries there, and the entry
//! functions are in [`super::positions`] (`store_current_entry`, `place_initial_entry`, `place_previous_entry`, and
//! `place_current_entry`). Each walk gives `true`: the original combines the results of its steps, and each step
//! (`DCM2_d_node_list::place_help_points_in_*`, `DCM2_g_node_list::place_geometries_in_*` with the slots 322 thru 324
//! of each g node, and `update_copy_geometry_transforms_from_originals`) returns 1.

use dcm_frustum::app::Application;

use super::positions::HelpPosition;
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::model::transform::Transform2d;
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The type bits of the nodes that are not geometries (0xA703800): the slots 322 thru 324 of such a g node do
/// nothing.
const NOT_GEOMETRY: u32 = 0x0A70_3800;

/// The positions of the entries that a walk puts the objects into.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Place {
    /// The initial position: slot 6 of the entry, after slot 5
    Initial,
    /// The previous position (the value of the store): slot 7 of the entry, after slot 5
    Previous,
    /// The kept current position: slot 8 of the entry
    Current,
}

impl<F: Application> System<F> {
    /// `place_help_points_in_*_positions()` (0x81f2c0, 0x81f4b0, 0x81f6a0) of the partition `p`: the help object of
    /// each end of each d node of the dimension list (+104), then of the system dimension list (+144), from the head.
    /// The list +136 of the original has no node in the port. O(d) in the d nodes.
    ///
    /// `DCM2_d_node_list::place_help_points_in_*` (0x81f240, 0x81f430, 0x81f620) gives the two ends (+32, then +40)
    /// of the dimension data (slot 320) of each d node to `DCM2_dim_end::place_help_points_in_*` (0x80d5b0, 0x80d6f0,
    /// 0x80d830). An end with a help object (+24) that has no `DCM2_flag` yet gets the flag, goes onto a stack, and
    /// calls the function of the help object ([`Self::place_help_point`]). At the end the walk clears the flags. Each
    /// help object of the port belongs to one end of one d node, thus the flag does not change the walk.
    pub(crate) fn place_help_points(&mut self, p: Id<Partition>, place: Place) {
        let q = &self.partitions[p];
        let nodes: Vec<Id<DNode>> = [q.dimensions, q.system_dimensions]
            .into_iter()
            .flat_map(|list| nodes_of(&self.d_nodes, &self.d_lists, list))
            .collect();
        for d in nodes {
            for end in 0..2 {
                self.place_help_point(d, end, place);
            }
        }
    }

    /// `DCM2_help_point::place_help_point_in_*_position(hpc)` (0x61c490, 0x61c4d0, 0x61c510) of the help object at
    /// the end `end` of the d node `d`. With no help point positions cache or no entry (+40), nothing changes. O(1).
    ///
    /// The initial and the previous walk first call slot 5 of the entry (`store_current_help_point_position`): a
    /// help parameter (0x618960) keeps `parameter(true)` (slot 4) in the present apply state (+64), a help vector
    /// (0x6186b0) keeps `vector(true)` (slot 3) (+88). Then slot 6, 7, or 8 of the entry puts the help object into the
    /// initial (+48, +56), the previous (+56, +72), or the kept current position (+64, +88) of the entry:
    /// `initialise_value_param` (slot 40, 0x61d400) or `new_vector` (slot 7) writes the base, `initialise` (slot 22)
    /// writes 0 into the five slots and the reset state 3, and `set_reset_state(2)` (slot 45) follows.
    fn place_help_point(&mut self, d: Id<DNode>, end: usize, place: Place) {
        let Some(caches) = self.pgm.positions.as_ref() else {
            return;
        };
        let data = &self.d_nodes[d].data;
        let link = match (&data.parameters[end], &data.vectors[end]) {
            (Some(e), _) => e.help.cache,
            (None, Some(e)) => e.cache,
            (None, None) => None,
        };
        let Some(n) = link.map(|n| n as usize).filter(|&n| n < caches.help.len()) else {
            return;
        };
        let state = self.globals.apply_state;
        let Some(caches) = self.pgm.positions.as_mut() else {
            return;
        };
        let entry = &mut caches.help[n];
        let data = &mut self.d_nodes[d].data;
        match (
            &mut entry.position,
            data.parameters[end].as_mut(),
            data.vectors[end].as_mut(),
        ) {
            (
                HelpPosition::Parameter {
                    initial,
                    previous,
                    current,
                    ..
                },
                Some(e),
                _,
            ) => {
                if place != Place::Current {
                    *current = e.help.parameter(state, true);
                }
                e.help.base = match place {
                    Place::Initial => *initial,
                    Place::Previous => *previous,
                    Place::Current => *current,
                };
                e.help.initialise();
                e.help.reset_state = 2;
            }
            (
                HelpPosition::Vector {
                    initial,
                    previous,
                    current,
                    ..
                },
                None,
                Some(e),
            ) => {
                if place != Place::Current {
                    *current = e.vector(state, true);
                }
                e.new_vector(match place {
                    Place::Initial => *initial,
                    Place::Previous => *previous,
                    Place::Current => *current,
                });
                e.initialise_help();
                e.reset_state = 2;
            }
            _ => unreachable!("an entry keeps the kind of its help object"),
        }
    }

    /// `place_geometries_in_*_positions()` (0x821b80, 0x821f50, 0x822320) of the partition `p`. O(n) in the g nodes,
    /// plus the regenerates.
    ///
    /// 1. The list walk ([`Self::place_geometries_of_list`]) on the resolved (+72), the unknown (+56), the
    ///    unresolved (+80), the level-1 (+64), and the unresolvable list (+88): first on the originals (`true`), then
    ///    on the other nodes (`false`) of each list.
    /// 2. The initial and the previous walk: `update_copy_geometry_transforms_from_originals(false)` (0x8209f0) on
    ///    the resolved, the unknown, and the unresolved list ([`Self::update_copies_from_originals`]), then slot 23 of
    ///    the profile manager with `false` (initial) or `true` (previous). The current walk: slot 24 of the profile
    ///    manager.
    /// 3. `DCM2_g_node_list::regenerate_parametrics(global data, 0)` on the five lists, in the sequence of step 1.
    ///    The initial and the previous walk set the manager globals byte +373 during the regenerates. Only the
    ///    regenerate of a parametric curve that the PGM controls (`DCM2_frustum_wrapper::parametric_regenerate`,
    ///    0x55ede0) and the dependee solver of `apply_shape_change` (0x5dee00) read the byte, and neither occurs in
    ///    the port (refer to `gm_apply_parametric_shape_change`).
    pub(crate) fn place_geometries(&mut self, p: Id<Partition>, place: Place) {
        let q = &self.partitions[p];
        let lists: Vec<Id<NodeList<GNode>>> = [
            Some(q.resolved),
            Some(q.unknown),
            Some(q.unresolved),
            q.plan.level_1_list,
            q.plan.unresolvable,
        ]
        .into_iter()
        .flatten()
        .collect();
        let copies = [q.resolved, q.unknown, q.unresolved];
        for &list in &lists {
            self.place_geometries_of_list(list, true, place);
            self.place_geometries_of_list(list, false, place);
        }
        let manager = self.pgm.shared_manager();
        if place == Place::Current {
            if let Some(manager) = manager {
                manager.current_positions_placed();
            }
        } else {
            for list in copies {
                self.update_copies_from_originals(list);
            }
            if let Some(manager) = manager {
                manager.positions_placed(place == Place::Previous);
            }
        }
        for list in lists {
            self.regenerate_parametrics(list, 0);
        }
    }

    /// `DCM2_g_node_list::place_geometries_in_*_positions(originals)` (0x821a40, 0x821e10, 0x8221e0) of the list
    /// `list`, from the head. O(n) in the nodes, the members of the sets, and the nodes of the dependee solvers.
    ///
    /// Each node first gives the member list of a set (slot 26) and then the g node list (+16) of its dependee solver
    /// (+368) to the same walk. Then a node that is a regenerated parametric (`a_regenerated_parametric(false)`) and
    /// not a spline or a conic (the types 5 and 6) does not act. With `originals`, only a node that is its own
    /// original (slot 62) acts, else only a node that is not ([`Self::place_geometry`]).
    fn place_geometries_of_list(&mut self, list: Id<NodeList<GNode>>, originals: bool, place: Place) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.place_geometries_of_list(members, originals, place);
            }
            if let Some(id) = self.g_nodes[g].dependee_solver {
                self.place_geometries_of_list(self.dependee_solvers[id].nodes, originals, place);
            }
            let kind = self.geometry(g).kind.0;
            if !(5..=6).contains(&kind) && self.a_regenerated_parametric(g, false) {
                continue;
            }
            if (self.split_original(g) == g) == originals {
                self.place_geometry(g, place);
            }
        }
    }

    /// `DCM2_g_node::place_geometry_in_*_position()` (slot 322 0x823f00, slot 323 0x823f80, slot 324 0x824000) of the
    /// g node `g`. O(1), and O(n) in the control points of a spline.
    ///
    /// A node with a type bit of 0xA703800 does not act. Else, with the geometry positions cache (manager globals
    /// +352) and an entry of the geometry (+384), the initial and the previous walk call slot 5 of the entry
    /// (`store_current_geometry_position(mg, g2)`, which returns 1) and then slot 6 (`place_geometry_in_initial_position(
    /// null, false)`) or slot 7. The current walk calls slot 8. The geometry slots 46 thru 48 of the original are the
    /// base functions, except for a `DCM2_variable`, and the variable g node (`DCM2_variable_g_node`, 0x8250d0) acts
    /// only with the entry of its variable (+144), which the port does not make (refer to `cache_geometry_position`).
    fn place_geometry(&mut self, g: Id<GNode>, place: Place) {
        let geometry = self.geometry(g);
        if geometry.type_bit & NOT_GEOMETRY != 0 || self.pgm.positions.is_none() {
            return;
        }
        let Some(n) = geometry.position_cache else {
            return;
        };
        match place {
            Place::Initial => {
                self.store_current_entry(g, n);
                self.place_initial_entry(g, n);
            }
            Place::Previous => {
                self.store_current_entry(g, n);
                self.place_previous_entry(g, n);
            }
            Place::Current => {
                self.place_current_entry(g, n);
            }
        }
    }

    /// `DCM2_g_node_list::update_copy_geometry_transforms_from_originals(false)` (0x8209f0) of the list `list`, from
    /// the head: the member list of a set (slot 26) and the list of the dependee solver (+368, its +16) first, then
    /// each node with no type bit of 0xA703800 gets `update_type_class_data_after_pgm` (0xb39810, empty) and, if its
    /// geometry is a copy (slot 177 is another geometry), slot 45 of the geometry
    /// (`DCM2_copy_geometry::update_copy_geometry_transforms_from_original`, 0x825960): one transform T, with the
    /// identity at first, gets the slot 0 of the original and goes into the slot 0 of the copy, then the same with the
    /// slots 1 and 2 (`DCM2_geometry::transform` and `set_transform`, which copy with `operator=`). O(n) in the nodes.
    fn update_copies_from_originals(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.update_copies_from_originals(members);
            }
            if let Some(id) = self.g_nodes[g].dependee_solver {
                self.update_copies_from_originals(self.dependee_solvers[id].nodes);
            }
            let geometry = self.geometry(g);
            if geometry.type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            let Some(original) = geometry.original else {
                continue;
            };
            let copy = self.g_nodes[g].geometry;
            if original == copy {
                continue;
            }
            let mut t = Transform2d::IDENTITY;
            for k in 0..3 {
                t.copy_from(&self.geometries[original].slots.slots[k]);
                self.geometries[copy].slots.slots[k].copy_from(&t);
            }
        }
    }
}
