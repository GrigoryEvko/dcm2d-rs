//! The rule `DCM2_prune_rigid_radii(unknown_list)` (0xa19930, decompiled line 1578 of `prune_overconstrained`, after
//! `DCM2_prune_identical`) with its static walk `prr_recurse` (0x9fe520).
//!
//! A group of circles that EQUAL_RADIUS d nodes join has one radius. If the rigid RADIUS r nodes and the fixed
//! circles of the group all give the same radius, the rule prunes the redundant r nodes: all of them if the group has
//! a fixed circle, else all but the first.
//!
//! Measured with `gdb` in the `matrix` seed 4401 (task C.1qk): the rule prunes the rigid RADIUS 77 of the circle 22
//! (`DCM2_r_node::prune(14)` from 0xa19ab6) in each `prune_overconstrained`. With no body for the rule, the third
//! loop of `DCM2_prune_rigid_dimensions` read the RADIUS in `solve_rigid_radius`, and the status of the RADIUS was 3
//! in place of 8.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{GNode, RNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The state of one walk of `prr_recurse` (0x9fe520): the arguments a2, a4 thru a7 of the static.
#[derive(Debug, Default)]
struct RadiusGroup {
    /// The rigid RADIUS r nodes of the group (a2), in the sequence of the pushes
    stack: Vec<Id<RNode>>,
    /// The group has a radius (a4)
    have: bool,
    /// Two radii of the group differ, or the group has a RADIUS that is not rigid (a5)
    inconsistent: bool,
    /// The radius of the group (a6)
    value: f64,
    /// The group has a fixed circle (a7)
    fixed: bool,
}

impl<F: Application> System<F> {
    /// `DCM2_prune_rigid_radii(unknown_list)` (0xa19930) on the unknown list of `p`. O(n + b) for the nodes and the
    /// bonds of the walks.
    ///
    /// One flag F (a `DCM2_auto_reset_flag`) serves the whole rule. Each circle (the types 2 and 12) of the unknown
    /// list, from the head, gets a new group ([`RadiusGroup`]) and `prr_recurse` ([`Self::prr_recurse`]). A group
    /// with a radius and with no inconsistency prunes the r nodes of its stack with slot 58 (`prune(14)`,
    /// [`Self::prune_r_node`]): from the index i = count − 2 (count − 1 with a fixed circle) of the stack, read from
    /// its top, down to the index 0. Thus each r node goes, in the sequence of the pushes, except the first r node of
    /// a group with no fixed circle.
    ///
    /// The original also counts a stack budget of the system (+2672, 1152 for each level of the walk). The graphs of
    /// the port are too small to use it up, and the port does not count it.
    pub(crate) fn prune_rigid_radii(&mut self, p: Id<Partition>) {
        let mut flagged = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !matches!(
                self.geometry(g).kind,
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            ) {
                continue;
            }
            let mut group = RadiusGroup::default();
            self.prr_recurse(g, &mut flagged, &mut group);
            if !group.have || group.inconsistent {
                continue;
            }
            let keep = usize::from(!group.fixed);
            for &r in group.stack.iter().skip(keep) {
                self.prune_r_node(r);
            }
        }
    }

    /// The static `prr_recurse(g, stack, F, have, inconsistent, value, fixed)` (0x9fe520). O(n + b) in the nodes and
    /// the bonds of the walk.
    ///
    /// A node with the flag F does nothing. Else `g` and its identicals get F (`set_flag_on_identicals`). With L the
    /// linear resolution (the manager globals +88), and each compare `|x − value| > L` (a NaN does not count):
    ///
    /// 1. A fixed set node S of `g` (`DCM2_g_node::fixed_set(null, null)`) sets `fixed`. The radius r of S (slot 54
    ///    with `true`) becomes the value of the group if the group has none, else a difference sets `inconsistent`.
    /// 2. Each active RADIUS r node of `g` (`store_all_active_r(3)`, from the top) with no variable (+128): a rigid r
    ///    node (+232 bit 0) goes onto the stack, and its value (slot 95) becomes the value of the group, or a
    ///    difference sets `inconsistent`. An r node that is not rigid sets `inconsistent`.
    /// 3. The other node of each active EQUAL_RADIUS bond of `g` (`store_all_active(12)`, from the top): the same
    ///    walk.
    fn prr_recurse(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, group: &mut RadiusGroup) {
        if flagged.contains(&g) {
            return;
        }
        self.flag_active_identicals(g, flagged);
        let linear = self.globals.resolutions.linear;
        if let Some(set) = self.fixed_set_node(g, None) {
            group.fixed = true;
            let view = self.bond_globals().view;
            let radius = self.bond_geometry(set).radius(&view);
            group.note(radius, linear);
        }
        for r in self.store_all_active_r(g, ConstraintKind::RADIUS).into_iter().rev() {
            if self.r_nodes[r].variable.is_some() {
                continue;
            }
            if !self.r_nodes[r].rigid {
                group.inconsistent = true;
                continue;
            }
            group.stack.push(r);
            group.note(self.r_solved_value(r), linear);
        }
        for h in self.active_stack(g, ConstraintKind::EQUAL_RADIUS) {
            self.prr_recurse(self.other_node(h), flagged, group);
        }
    }
}

impl RadiusGroup {
    /// A radius `x` of the group: the value of the group if it has none, else `|x − value| > linear` sets
    /// `inconsistent` (an inconsistency stays). O(1).
    fn note(&mut self, x: f64, linear: f64) {
        if !self.have {
            self.have = true;
            self.value = x;
        } else if !self.inconsistent && (x - self.value).abs() > linear {
            self.inconsistent = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::RadiusGroup;

    #[test]
    fn the_first_radius_is_the_value_and_a_difference_more_than_the_resolution_is_inconsistent() {
        let mut group = RadiusGroup::default();
        group.note(1.6770509831248426, 1.0e-8);
        // The two RADIUS values of the `matrix` seed 4401 (the circles 22 and 9) differ by one ULP.
        group.note(1.6770509831248424, 1.0e-8);
        assert!(group.have && !group.inconsistent);
        group.note(1.7, 1.0e-8);
        assert!(group.inconsistent);
        group.note(f64::NAN, 1.0e-8);
        assert!(group.inconsistent, "an inconsistency stays");
    }

    #[test]
    fn a_nan_difference_does_not_count() {
        let mut group = RadiusGroup::default();
        group.note(1.0, 1.0e-8);
        group.note(f64::NAN, 1.0e-8);
        assert!(!group.inconsistent);
    }
}
