//! `DCM2_pin_implies_identical(system)` (0x84ffe0, decompiled line 867 of `prune_overconstrained`, 0x644410): an
//! IDENTICAL of the partners of two pins of one hub with the same multiplier, and of the partner of a pin of a closed
//! circular pattern.
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lz): the result is `true`
//! in 118 scenarios. The make of `id_from_equal_mult` (0x84fe23) runs in 13 scenarios, the make of the pin loop
//! (0x85034f) in none, and `DCM2_closed_pattern_loop_processor::process_rnodes_and_loops` (0x7d6510) of
//! `DCM2_determine_closed_circular_patterns` (0x7d68a0) in 260.
//!
//! `DCM2_determine_closed_circular_patterns` has no port and no guard (open, task C.1lz). For each node of the
//! unknown list with a circular pattern node (slot 138), without the byte +536, with a status other than 2, and with
//! the count +540 at 0 or less, it calls the processor. The processor can write the count (`set_closed_circular`,
//! 0x79fb80), collapse the pattern (`DCM2_pattern_node::collapse`), give the status 2 to nodes, make a pattern loop not
//! resolvable, and collapse the pattern bonds of a loop. Measured with `callgrind` on the `matrix` scenarios:
//! `set_closed_circular` runs in 34 of them, `collapse_pattern_bonds_from` (0x7d63fd) in 89, and `set_not_resolvable`
//! (0x7d63cb) in 41. A guard on the entry test of the processor stops the recorded scenario `p4_circular_pattern`
//! (step 14), where the processor does not act, thus the guard needs the loop search of `find_loops` (0x7d5760). The
//! port writes no count +540, thus the pin loop (`pin_identicals`) makes no d node.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::ert_star::ERT_END;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The type 42: a star d node of a pattern star.
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// The type bits of the nodes of the walks (0x40F): the point, the line, the circle, the ellipse, and the type 10.
const PINNED_TYPE_BITS: u32 = 0x40F;
/// The type bits of a set geometry (0x4000380): a node with a member list (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;

impl<F: Application> System<F> {
    /// `DCM2_pin_implies_identical(system)` (0x84ffe0) of the partition `p`. The result is `true` if the rule makes a
    /// d node. O(n · b²) for n nodes with b pins each.
    ///
    /// The rule returns `false` if the PATTERNED count (global data +80) plus the count +168 is 0, or if the unknown
    /// list (+56) is empty. The flag is an auto reset flag on the nodes.
    ///
    /// 1. Each node of the unknown list with the type bits 0x40F and no flag gets the flag with its identicals
    ///    (`set_flag_on_identicals`) and `id_from_equal_mult` ([`Self::id_from_equal_mult`]).
    /// 2. If the set count (+116) is more than 0, each set of the unknown list (the type bits 0x4000380) with a member
    ///    list (slot 26) gets step 1 on its members.
    /// 3. `DCM2_determine_closed_circular_patterns` (0x7d68a0): no port (refer to the module doc).
    /// 4. The pin loop ([`Self::pin_identicals`]).
    ///
    /// The results are joined with OR.
    ///
    /// # Panics
    ///
    /// As [`Self::id_from_equal_mult`] and [`Self::pin_identicals`].
    pub(crate) fn pin_implies_identical(&mut self, p: Id<Partition>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.patterned.wrapping_add(data.type_30) == 0 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        if nodes.is_empty() {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut flag = HashSet::new();
        let mut result = false;
        for &g in &nodes {
            result |= self.id_from_equal_mult_of_unflagged(p, g, &mut flag);
        }
        if self.partitions[p].global_data.sets > 0 {
            for &g in &nodes {
                if self.geometry(g).type_bit & SET_TYPE_BITS == 0 {
                    continue;
                }
                let Some(members) = self.g_nodes[g].app_set.as_ref().map(|set| set.members) else {
                    continue;
                };
                for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    result |= self.id_from_equal_mult_of_unflagged(p, m, &mut flag);
                }
            }
        }
        result |= self.pin_identicals(p, list);
        result
    }

    /// Step 1 of [`Self::pin_implies_identical`] for the node `g`: the flag with its identicals and
    /// [`Self::id_from_equal_mult`] for a node with the type bits 0x40F and no flag. O(n + b²).
    fn id_from_equal_mult_of_unflagged(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        flag: &mut HashSet<Id<GNode>>,
    ) -> bool {
        if flag.contains(&g) || self.geometry(g).type_bit & PINNED_TYPE_BITS == 0 {
            return false;
        }
        self.flag_identicals(g, flag);
        self.id_from_equal_mult(p, g, flag)
    }

    /// `id_from_equal_mult(g, D, flag)` (0x84f9f0, static) with the system dimension list D of `p`. The result is
    /// `true` if the function makes an IDENTICAL. O(b² + n) for the b pins of `g`, plus the recursion.
    ///
    /// 1. The stack of `store_all_active(42, EQUAL_RELATIVE_TRANSFORM_END)` (0x5eaf30) of `g`: the pins of the pattern
    ///    stars and of the equal relative transform stars. With one pin or none, the result is `false`.
    /// 2. Each pin i gets the key (r, i): r is slot 368 of the hub of its d node (`relative_multiplier(m, 0)`) and m
    ///    slot 294 of its d node (`pin_multiplier(g, partner)`). `D3U_heapsort` with `mul_index_order_fn` orders the
    ///    keys by r, then by i.
    /// 3. For each key k from the first, with a pin A that is not passive (+52): the hub H and the partner PA of A.
    ///    Each key after k with the same r and a pin B that is not passive, with the hub H, gives the partner PB. If
    ///    the identity class of PB (+144) is 0 or less or not the class of PA, `allowed_implication(PA, PB)` is
    ///    `true`, and PA or PB is not fixed (+140), then slot 367 of H (`equal_multipliers(mA, mB, false)`) with the
    ///    two multipliers of slot 294 decides the act:
    ///    - `make_constraint(PA, IDENTICAL, PB, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0), and slot 58
    ///      of the d node of B with the status 15 (`DCM2_star_d_node::prune`, the prune of its star).
    ///    - If PA or PB has the flag (read before the make), the other one gets it too, and `id_from_equal_mult(PA)`
    ///      follows.
    ///    - The result becomes `true`, and the walk continues with the next key after B.
    ///
    /// # Panics
    ///
    /// For the constraint loop (`collect_constraint_loops(2)`, with `add_auto_paths`): task C.1lz. As
    /// [`Self::make_identical`] and [`Self::prune_star_d_with`].
    fn id_from_equal_mult(&mut self, p: Id<Partition>, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>) -> bool {
        let mut pins = Vec::new();
        self.store_active_bonds_of_kinds(g, (PATTERN_STAR_D, ERT_END), None, &mut pins);
        if pins.len() <= 1 {
            return false;
        }
        let hub_of = |s: &Self, h: Id<Bond>| {
            s.pin_hub_of_d(s.bonds[h].d_node)
                .expect("the pin of id_from_equal_mult (0x84f9f0) has a hub (slot 289)")
        };
        let partner_of = |s: &Self, h: Id<Bond>| {
            s.pin_partner(h)
                .expect("the pin of id_from_equal_mult (0x84f9f0) has a star partner")
        };
        let multiplier_of = |s: &Self, h: Id<Bond>| {
            let partner = partner_of(s, h);
            s.pin_multiplier(s.bonds[h].d_node, s.bonds[h].g_node, partner)
        };
        let mut keys: Vec<(i32, usize)> = pins
            .iter()
            .enumerate()
            .map(|(i, &h)| (self.relative_multiplier(hub_of(self, h), multiplier_of(self, h), 0), i))
            .collect();
        keys.sort_unstable();
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for k in 0..keys.len() - 1 {
            let a = pins[keys[k].1];
            if self.bonds[a].passive {
                continue;
            }
            let hub = hub_of(self, a);
            let pa = partner_of(self, a);
            for key in &keys[k + 1..] {
                if key.0 != keys[k].0 {
                    break;
                }
                let b = pins[key.1];
                if self.bonds[b].passive || hub_of(self, b) != hub {
                    continue;
                }
                let pb = partner_of(self, b);
                let class = self.g_nodes[pb].identity_class;
                let fixed = self.g_nodes[pa].fixed.0 == 0 && self.g_nodes[pb].fixed.0 == 0;
                if (class > 0 && class == self.g_nodes[pa].identity_class) || !self.allowed_implication(pa, pb) || fixed
                {
                    continue;
                }
                let (ma, mb) = (multiplier_of(self, a), multiplier_of(self, b));
                if !self.equal_multipliers(hub, ma, mb) {
                    continue;
                }
                assert!(
                    !self.collect_constraint_loops(self.partition_of(g), 2),
                    "the constraint loop of id_from_equal_mult (0x84f9f0, add_auto_paths) comes with task C.1lz"
                );
                let (fa, fb) = (flag.contains(&pa), flag.contains(&pb));
                self.make_identical(p, pa, pb, list);
                let d = self.bonds[b].d_node;
                self.prune_star_d_with(d, NodeStatus::Redundant);
                if fa != fb {
                    flag.insert(pa);
                    flag.insert(pb);
                }
                if fa || fb {
                    self.id_from_equal_mult(p, pa, flag);
                }
                result = true;
            }
        }
        result
    }

    /// Slot 368 of a hub (`relative_multiplier(a, b)`): `a − b`, and for a circular pattern node with the count +540
    /// not 0 (`DCM2_circular_pattern_node::relative_multiplier`, 0x79db20), that value in the range of the count.
    /// The linear pattern node (0x7a5530) and the relative transform node (0x94d3e0) give `a − b`. O(1) for the count
    /// 0, else O(|a − b| / count).
    fn relative_multiplier(&self, hub: Id<GNode>, a: i32, b: i32) -> i32 {
        let v = a.wrapping_sub(b);
        if self.geometry(hub).kind != GeometryKind::CIRCULAR_PATTERN {
            return v;
        }
        let count = self.g_nodes[hub].pattern.as_ref().map_or(0, |data| data.int_540);
        if count == 0 {
            return v;
        }
        let mut r = v;
        while r < 0 {
            r = r.wrapping_add(count);
        }
        r % count
    }

    /// The pin loop of `DCM2_pin_implies_identical` (0x84ffe0, decompiled lines 133 thru 201) on the unknown list of
    /// `p` with the system dimension list D. The result is `true` if the loop makes a d node. O(n · b) for n nodes
    /// with b pins each.
    ///
    /// For each node g of the unknown list with the type bits 0x40F, each pin of the stack of `store_all_active(42)`
    /// (from the first push) gives the partner P (`star_partner`). If the identity class of g (+144) is 0 or less or
    /// not the class of P, `allowed_implication(g, P)` is `true`, the pattern node of the pin (`DCM2_h_node::pattern_node`)
    /// is a circular pattern with the count +540 n more than 0, and n divides slot 293 of the d node of the pin
    /// (`pattern_multiplier(g of the pin, P)`), the loop makes the IDENTICAL `make_constraint(g, IDENTICAL, P, D, null,
    /// null, NOT_SPECIFIED, false, true)` (0x5f12d0).
    ///
    /// The original writes the count +540 in `DCM2_determine_closed_circular_patterns`, which has no port. Thus the
    /// count is 0 in the port, and the loop makes no d node.
    ///
    /// # Panics
    ///
    /// For the constraint loop (`collect_constraint_loops(2)`, "pin_implies_identical"): task C.1lz. As
    /// [`Self::make_identical`].
    fn pin_identicals(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>) -> bool {
        let mut result = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).type_bit & PINNED_TYPE_BITS == 0 {
                continue;
            }
            let mut pins = Vec::new();
            self.store_active_bonds_of_kind(g, PATTERN_STAR_D, None, &mut pins);
            for h in pins {
                let Some(partner) = self.pin_partner(h) else {
                    continue;
                };
                let class = self.g_nodes[g].identity_class;
                if (class > 0 && class == self.g_nodes[partner].identity_class) || !self.allowed_implication(g, partner)
                {
                    continue;
                }
                let Some(pattern) = self.bond_pattern_node(h) else {
                    continue;
                };
                if self.geometry(pattern).kind != GeometryKind::CIRCULAR_PATTERN {
                    continue;
                }
                let n = self.g_nodes[pattern].pattern.as_ref().map_or(0, |data| data.int_540);
                if n <= 0 {
                    continue;
                }
                let m = self.pin_multiplier(self.bonds[h].d_node, self.bonds[h].g_node, partner);
                if m % n != 0 {
                    continue;
                }
                self.make_identical(p, g, partner, list);
                assert!(
                    !self.collect_constraint_loops(self.partition_of(g), 2),
                    "the constraint loop of DCM2_pin_implies_identical (0x84ffe0) comes with task C.1lz"
                );
                result = true;
            }
        }
        result
    }
}
