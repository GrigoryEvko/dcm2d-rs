//! The relative transform passes of `prune_overconstrained` (0x644410, task B.4, part x).
//!
//! # The measured path (`gdb` in `p4_relative_transform`)
//!
//! In the prune of the first solve, the passes give these results. No pass changes the count of `unknown_list` (9),
//! `resolved_list` (2), `dimension_list` (4), or `system_dimension_list` (6).
//!
//! - `DCM2_imply_constraints_from_fixed_rt_nodes` (0x94f4b0) makes no call: the relative transform node is not fixed.
//! - `DCM2_constraints_implied_by_pin` (0x84ea50) gives `false`. Its parts `DCM2_self_pattern_triangles`,
//!   `DCM2_concentric_pins`, `DCM2_tangent_pins`, `DCM2_spline_cp_ip_pin`, `DCM2_conic_cp_pin`, `DCM2_ert_diamonds`,
//!   and two `imply_simple_constraints` give `false`.
//! - `DCM2_ert_diamonds` (0x951a40) reads the options 1038100 and 10510, thus the byte +16 of the manager globals is
//!   0. Then `DCM2_rt_diamond_searcher::find_diamonds` (0x951510) runs one time for the relative transform node. Its
//!   loop examines the two stars of `unknown_list` with the type classes (`DCM2_rigid_star_node::g_comp`,
//!   `DCM2_type_class::includes_contradiction`, `find_diamonds_from`), and it gives `false`.
//! - `DCM2_mark_unresolvable_relative_transforms` (0x6b3180) examines the two stars of `unknown_list`. Their gact
//!   nodes are points, thus the function goes to the next node.
//! - `DCM2_rt_spider` (0xa1c360) flags the two stars of the six star d nodes of `system_dimension_list` and finds no
//!   COINCIDENT on their goth nodes.
//! - `DCM2_prune_constraints_from_fixed_rt_nodes` (0x9503f0) reads the two options and finds no fixed relative
//!   transform node.
//!
//! In the prune after the solve, the four lists are empty, and only 0x94f4b0 and 0x84ea50 run.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The key of option 1038100 (`FX2D_BEHAVIOUR`)
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default)
const EQUIVALENCE_PROCESSING: i32 = 10_510;
/// The type bits of the point, the line, the circle, the ellipse, and the fixed-radius circle
const PLAIN_GEOMETRY: u32 = 0x40F;
/// The bit 1 of the d node flags (+296) that `DCM2_rt_spider` tests
const D_FLAG_2: u32 = 2;
/// The status 14 of a pruned d node
const PRUNED: i32 = 14;

impl<F: Application> System<F> {
    /// `true` if the relative transform node `g` is fixed: the type 26 and +140 = 0 (the test of 0x94f4b0 and
    /// 0x9503f0). O(1).
    fn fixed_relative_transform(&self, g: Id<GNode>) -> bool {
        self.geometry(g).kind == GeometryKind::RELATIVE_TRANSFORM && self.g_nodes[g].fixed.0 == 0
    }

    /// `DCM2_imply_constraints_from_fixed_rt_nodes(sys, d_fixed_ert)` (0x94f4b0). O(n) in `unknown_list`.
    ///
    /// With the count +164 of the global data (the relative transforms) not 0, each fixed relative transform node of
    /// `unknown_list` gets `fixed_rt_implications` (0x94de60) and the constraints that it implies. Each other node goes
    /// to the next node. The result is not used.
    ///
    /// # Panics
    ///
    /// For a fixed relative transform node: `fixed_rt_implications` comes with task B.4.
    pub fn imply_constraints_from_fixed_rt_nodes(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.relative_transforms == 0 {
            return;
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            assert!(
                !self.fixed_relative_transform(g),
                "fixed_rt_implications of DCM2_imply_constraints_from_fixed_rt_nodes (0x94f4b0) comes with task B.4"
            );
        }
    }

    /// The common gate of `DCM2_ert_diamonds` (0x951a40) and `DCM2_prune_constraints_from_fixed_rt_nodes`
    /// (0x9503f0): the count +164 is not 0, `unknown_list` is not empty, and the byte +16 of the manager globals,
    /// option 1038100, or option 10510 above 0 is set. The port keeps no byte +16 (it is 0 in the measured models).
    /// O(1).
    #[must_use]
    pub fn relative_transform_type_classes(&self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        if partition.global_data.relative_transforms == 0 || self.g_lists[partition.unknown].is_empty() {
            return false;
        }
        let options = &self.globals.options;
        options.flag(X2D_BEHAVIOUR) || options.get(EQUIVALENCE_PROCESSING) > 0
    }

    /// `DCM2_constraints_implied_by_pin(global, unknown, dims, sys_dims, d_fixed_ne)` (0x84ea50): a rule of the
    /// prune. The result is `false`. O(n) in `unknown_list`.
    ///
    /// The function returns `false` if the counts +80 (PATTERNED) and +168 (EQUAL_RELATIVE_TRANSFORM) of the global
    /// data are 0. Else it stacks the pattern nodes (the types 16 and 17) of `unknown_list` and calls
    /// `DCM2_self_pattern_triangles`, `DCM2_concentric_pins`, `DCM2_tangent_pins`, `DCM2_spline_cp_ip_pin`, and
    /// `DCM2_conic_cp_pin`. Then [`Self::ert_diamonds`], and `imply_simple_constraints` on `dimension_list`, on
    /// `system_dimension_list`, and with the byte +19 also on "d_fixed_ne".
    ///
    /// The port has [`Self::ert_diamonds`], and for a partition with an EQUAL_RELATIVE_TRANSFORM (+168 not 0) the
    /// loops of `imply_simple_constraints` on `dimension_list` and on `system_dimension_list`
    /// ([`Self::imply_simple_constraints`], 0x84ec7b thru 0x84ecd0). The other parts are not ported (silent passes for
    /// a partition with only PATTERNED d nodes). They give `false` in the measured models, which have no pattern node,
    /// circle, spline, or conic.
    ///
    /// # Panics
    ///
    /// Where [`Self::ert_diamonds`] and [`Self::imply_simple_constraints`] panic, and with an EQUAL_RELATIVE_TRANSFORM
    /// and the manager globals byte +19: `imply_simple_constraints` on "d_fixed_ne" comes with task B.4.
    pub fn constraints_implied_by_pin(&self, p: Id<Partition>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.patterned + data.type_30 == 0 {
            return false;
        }
        let diamonds = self.ert_diamonds(p);
        if self.partitions[p].global_data.type_30 == 0 {
            return diamonds;
        }
        let partition = &self.partitions[p];
        let first = self.imply_simple_constraints(partition.dimensions);
        let second = self.imply_simple_constraints(partition.system_dimensions);
        assert!(
            !self.globals.use_best_code,
            "imply_simple_constraints of DCM2_constraints_implied_by_pin (0x84ea50) on d_fixed_ne with the byte +19 \
             comes with task B.4"
        );
        first || diamonds || second
    }

    /// `DCM2_ert_diamonds(unknown, sys_dims, count)` (0x951a40). O(n) in `unknown_list`.
    ///
    /// After the gate of [`Self::relative_transform_type_classes`], each relative transform node of `unknown_list`
    /// (slot 152) gets a `DCM2_rt_diamond_searcher` and `find_diamonds` (0x951510, [`Self::find_diamonds`]). The
    /// result is the OR of the results.
    ///
    /// # Panics
    ///
    /// Where [`Self::find_diamonds`] panics.
    pub fn ert_diamonds(&self, p: Id<Partition>) -> bool {
        if !self.relative_transform_type_classes(p) {
            return false;
        }
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.g_nodes[g].relative_transform.is_some() {
                result |= self.find_diamonds(p, g);
            }
        }
        result
    }

    /// `DCM2_mark_unresolvable_relative_transforms(unknown_list)` (0x6b3180). O(n) in `unknown_list`.
    ///
    /// With a node in the list and the count +164 of its global data not 0, each equal relative transform star of
    /// the list (slot 153) with a gact node of the type 0 or 1, or more than 6 and not 12, goes to the next node. The
    /// other types compare the gact node and the goth node (`DCM2_t_make_identical`) and can write the status 2 into
    /// the star and its three star d nodes.
    ///
    /// # Panics
    ///
    /// For a gact node of the types 2 to 6 or 12: task B.4.
    pub fn mark_unresolvable_relative_transforms(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.relative_transforms == 0 {
            return;
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let Some(star) = self.ert_star_node(g) else {
                continue;
            };
            let kind = self.geometry(self.gact_node(star)).kind.0 as u32;
            assert!(
                !matches!(kind, 2..=6 | 12),
                "the gact node of the type {kind} in DCM2_mark_unresolvable_relative_transforms (0x6b3180) comes with \
                 task B.4"
            );
        }
    }

    /// Slot 153 of a g node (`equal_relative_transform_star`): the node if it is an equal relative transform star,
    /// else `None` (the base function). O(1).
    fn ert_star_node(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g]
            .star
            .as_ref()
            .filter(|data| data.kind == crate::system::star::StarKind::EqualRelativeTransform)
            .map(|_| g)
    }

    /// `DCM2_rt_spider(system_dimension_list)` (0xa1c360). O(d·b).
    ///
    /// With a d node in the list and the count +168 (the type 30) of its global data not 0: for each star d node of
    /// an equal relative transform star (slot 216) with a status that is not 14, the star (slot 130 of the g node of
    /// the second bond) gets the flag F one time. Its goth node, if it has a type bit of 0x40F, gives its active
    /// COINCIDENT bonds. A COINCIDENT to a node X with a type bit of 0x40F, with no bit 2 of +296, and with an active
    /// bond, gives the active bonds of the type 64 of X. An ert d node of such a bond, whose star has a goth node with
    /// the identity class of X (more than 0), and with the same relative transform node (`same_ert_g_as`), makes the
    /// COINCIDENT the status 14 if the two gact nodes are coincident (`coincident_to`).
    ///
    /// # Panics
    ///
    /// At `same_ert_g_as` (0x94bc30) and `coincident_to`: task B.4.
    pub fn rt_spider(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.type_30 == 0 {
            return;
        }
        let mut flag_f: HashSet<Id<GNode>> = HashSet::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            if self.ert_star_of_d(d).is_none() || self.d_status(d) == PRUNED {
                continue;
            }
            let star = self.star_of_d(d).expect("an ert d node has its star");
            if !flag_f.insert(star) {
                continue;
            }
            let goth = self.goth_node(star);
            if self.geometry(goth).type_bit & PLAIN_GEOMETRY == 0 {
                continue;
            }
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(goth, ConstraintKind::COINCIDENT, None, &mut coincidents);
            for &h in coincidents.iter().rev() {
                let x = self.other_node(h);
                let c = self.bonds[h].d_node;
                if self.geometry(x).type_bit & PLAIN_GEOMETRY == 0
                    || self.d_nodes[c].flags & D_FLAG_2 != 0
                    || self.d_nodes[c].bonds.iter().all(|&b| self.bonds[b].passive)
                {
                    continue;
                }
                let mut ends = Vec::new();
                self.store_active_bonds_of_kind(x, ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END, None, &mut ends);
                for &e in ends.iter().rev() {
                    let other = self.bonds[e].d_node;
                    let Some(other_star) = self.ert_star_of_d(other) else {
                        continue;
                    };
                    let class = self.g_nodes[self.goth_node(other_star)].identity_class;
                    assert!(
                        class <= 0 || class != self.g_nodes[x].identity_class,
                        "same_ert_g_as (0x94bc30) and coincident_to in DCM2_rt_spider (0xa1c360) come with task B.4"
                    );
                }
            }
        }
    }

    /// `DCM2_prune_constraints_from_fixed_rt_nodes(sys)` (0x9503f0): a rule of the prune. The result is `false`. O(n)
    /// in `unknown_list`.
    ///
    /// After the gate of [`Self::relative_transform_type_classes`], each fixed relative transform node of
    /// `unknown_list` examines the type classes of its stars. Each other node goes to the next node.
    ///
    /// # Panics
    ///
    /// For a fixed relative transform node: the type classes come with task B.4.
    pub fn prune_constraints_from_fixed_rt_nodes(&self, p: Id<Partition>) -> bool {
        if !self.relative_transform_type_classes(p) {
            return false;
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            assert!(
                !self.fixed_relative_transform(g),
                "DCM2_prune_constraints_from_fixed_rt_nodes (0x9503f0) with a fixed relative transform node comes with \
                 task B.4"
            );
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use crate::system::pre_resolve_general::prg::tests::scenario;

    /// The model of `p4_relative_transform` after the pre-resolve, at the prune of the first solve.
    fn pruned() -> crate::system::pre_resolve_general::prg::tests::Model {
        let mut model = scenario();
        let main = model.0.main;
        model.0.initialise_nodes(main, false);
        model.0.pre_resolve(main);
        model
    }

    #[test]
    fn the_passes_of_a_free_relative_transform_node_make_no_change() {
        let (s, g, node, _) = pruned();
        let main = s.main;
        s.imply_constraints_from_fixed_rt_nodes(main);
        assert!(!s.prune_constraints_from_fixed_rt_nodes(main));
        s.mark_unresolvable_relative_transforms(main);
        s.rt_spider(main);
        assert_ne!(s.g_nodes[node].fixed.0, 0, "the node is free");
        assert!(s.g_nodes[g[0]].fixed.0 <= 1, "the point 1 is fixed");
    }

    #[test]
    fn the_pin_rule_with_the_classes_gives_false() {
        let (mut s, ..) = pruned();
        let main = s.main;
        assert!(!s.constraints_implied_by_pin(main), "no class: no diamond");
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        assert!(
            !s.constraints_implied_by_pin(main),
            "two turns of find_diamonds and no pin ladder"
        );
    }

    #[test]
    #[should_panic(expected = "find_diamonds (0x951510) reads the type classes")]
    fn the_pin_rule_stops_at_the_diamonds_if_the_classes_are_not_complete() {
        let (mut s, ..) = pruned();
        let main = s.main;
        s.mark_type_classes_unported(main, 0, "a case of the test");
        let _ = s.constraints_implied_by_pin(main);
    }

    #[test]
    fn the_pin_rule_and_the_diamonds_need_the_options_and_the_counts() {
        let (mut s, ..) = pruned();
        let main = s.main;
        let _ = s.globals.options.set_key(super::EQUIVALENCE_PROCESSING, 0, || false);
        assert!(!s.ert_diamonds(main), "no type classes");
        s.partitions[main].global_data.type_30 = 0;
        assert!(!s.constraints_implied_by_pin(main), "no PATTERNED and no type 30");
        s.rt_spider(main);
    }

    #[test]
    #[should_panic(expected = "imply_simple_constraints of DCM2_constraints_implied_by_pin (0x84ea50) on d_fixed_ne")]
    fn the_pin_rule_with_closed_options_stops_at_the_simple_constraints_of_the_byte_19() {
        let (mut s, ..) = pruned();
        let _ = s.globals.options.set_key(super::EQUIVALENCE_PROCESSING, 0, || false);
        assert!(!s.ert_diamonds(s.main));
        s.globals.use_best_code = true;
        let _ = s.constraints_implied_by_pin(s.main);
    }

    #[test]
    #[should_panic(expected = "the gact node of the type 2 in DCM2_mark_unresolvable_relative_transforms (0x6b3180)")]
    fn a_star_of_circles_stops_in_the_mark_of_the_unresolvable_relative_transforms() {
        let (mut s, g, _, _) = pruned();
        s.geometry_mut(g[0]).kind = crate::model::kinds::GeometryKind(2);
        s.mark_unresolvable_relative_transforms(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_prune_constraints_from_fixed_rt_nodes (0x9503f0) with a fixed")]
    fn a_fixed_relative_transform_node_stops_in_the_prune_from_the_fixed_nodes() {
        let (mut s, _, node, _) = pruned();
        s.g_nodes[node].fixed = crate::system::nodes::FixedState(0);
        let _ = s.prune_constraints_from_fixed_rt_nodes(s.main);
    }

    #[test]
    #[should_panic(expected = "0x94f4b0")]
    fn a_fixed_relative_transform_node_stops_at_its_implications() {
        let (mut s, _, node, _) = pruned();
        s.g_nodes[node].fixed = crate::system::nodes::FixedState(0);
        s.imply_constraints_from_fixed_rt_nodes(s.main);
    }
}
