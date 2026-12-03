//! `DCM2_transfer_patt_dist_to_val` (0x7fc970) and the `DCM2_int_patt_val_r_node` that it makes (constructor
//! 0x7aa0d0, vtable 0xe02f58).
//!
//! The rule runs at the decompiled line 2136 of `prune_overconstrained` (0x644410), and the caller does not read its
//! result. It replaces a DISTANCE between two copies of one point of a linear pattern by a PATTERN_VALUE r node of
//! the pattern node: the DISTANCE gets the status 14 (`PRUNED`), and the r node holds the DISTANCE (+256) and the
//! number of pattern steps between the two copies (+264). Thus the solve sees the DISTANCE as a value of the pattern.
//!
//! Measured with `gdb` in the CAD seed 4452 (size 30): the rule finds the DISTANCE d19 (creation number 10) between
//! the point 1 and the copy 11 of the point 4 (multiplier 3 of the PATTERNED d12). `DCM2_g_node::patterned` gives
//! −3, and the product −3 × 0.7997 is less than 0, thus the multiplier becomes 3. The r node gets the value 2.4 of
//! the DISTANCE, `collect_constraint_loops(1)` is false, and the walk of the constructor finds no entry.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::super::nodes::{DNode, GNode, RNode};
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The internal type 42: a star d node of a pattern star (a pin of a pattern copy).
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// The bit 1 of d node +296: a d node between two fixed geometries, with its own slot 58.
const D_BETWEEN_FIXED: u32 = 2;
/// The public status `D_OVER_DEFINED` of `set_output_status`.
const D_OVER_DEFINED: i32 = 3;

/// The slots of `DCM2_int_patt_val_r_node` (vtable 0xe02f58) that replace a slot of `DCM2_r_node` (0xe0fa80) and
/// that the port does not have: (slot, name, address). Read with `gdb` in the loaded library. The port has slot 43
/// (`int_patt_val_set_output_status`), slot 51 (in `transfer_patt_dist_to_val`), slot 95 and slot 158
/// (`int_patt_val_value`). Slot 21 (`erase`, 0x7a6340) clears +272 and +128, which are null for
/// each r node of the rule, and then calls the base `DCM2_r_node::erase`. The destructors (slots 0 and 1) are not in
/// the table.
pub const INT_PATT_VAL_R_OVERRIDES: [(u16, &str, u32); 6] = [
    (74, "DCM2_int_patt_val_r_node::original_vn", 0x7a_e760),
    (117, "DCM2_int_patt_val_r_node::set_dimension_value", 0x7a_5be0),
    (149, "DCM2_int_patt_val_r_node::export_dependencies", 0x92_c790),
    (150, "DCM2_int_patt_val_r_node::export_class", 0x92_c990),
    (151, "DCM2_int_patt_val_r_node::export_name", 0x7a_e770),
    (171, "DCM2_int_patt_val_r_node::int_patt_val_r_node", 0x7a_e750),
];

/// The fields of a `DCM2_int_patt_val_r_node`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IntPattVal {
    /// The original v node (+256): the pruned DISTANCE
    pub original: Id<DNode>,
    /// The number of pattern steps between the two ends of the original (+264), with the sign of the pattern value
    pub multiplier: i32,
    /// The factor +280. The constructor writes 1, and the execute of an f node of the original changes its sign.
    pub factor: i32,
    /// The f node +272 (refer to the module `chirality`): the f node constructor writes it. The constructor of the r
    /// node writes null.
    pub flip: Option<Id<crate::system::chirality::FNode>>,
}

impl IntPattVal {
    /// The divisor of the values of the original: `(double)(+280 · +264)`, the product of two integers. O(1).
    #[must_use]
    pub fn divisor(&self) -> f64 {
        f64::from(self.factor.wrapping_mul(self.multiplier))
    }
}

impl<F: Application> System<F> {
    /// `DCM2_transfer_patt_dist_to_val(unknown_list, system_radius_list, patterned_count)` (0x7fc970). The result is
    /// `true` if the rule makes an r node. O(p·(k·b + w)) for p pattern nodes with k pins, b DISTANCE bonds at the ends
    /// of each pin, and the walk w of `DCM2_g_node::patterned`.
    ///
    /// 1. With the PATTERNED count (global data +80) 0, the result is `false`.
    /// 2. Each node of `unknown_list` from the head with `linear_pattern_node` (slot 137) not null and the qword +544
    ///    null goes onto a stack. The loop takes the nodes from the top: the sequence is opposite to the list.
    /// 3. For a pattern node P: `store_all_active(42)` (0x5ea880) of P gives the pins, which the loop reads from the
    ///    top. `DCM2_pattern_node::rigid_value` (0x7a06f0) reads only the rigid r nodes of P, and its value is not
    ///    used.
    /// 4. For a pin with the two copies A (`star_orig_gact`, slot 282) and B (`star_orig_goth`, slot 283), A must be
    ///    a point (the geometry type +24 is 0). Then `store_all_active(0)` of A and then of B go onto one stack, which
    ///    the loop reads from the top: the DISTANCE bonds of B, then those of A, each from the last push.
    /// 5. A DISTANCE D of a bond h, from the g node X of h to the g node Y of its pair, must not be an internal equal
    ///    distance and must have no variable (+128). It must have two active bonds, or `within_set` (slot 263), or the
    ///    bit 1 of +296, or `in_parallel_with_dependence(false)`. And it must not be rigid (+232 bit 0).
    /// 6. `DCM2_g_node::patterned(X, Y, P, &m, null, stars, false)` (0x7c0470). If it is true: slot 58 of D with 14,
    ///    then m becomes −m if `0 > m · pattern_value(P)` (`comisd` with `jbe`, thus no change for a NaN). The value
    ///    is slot 95 of D. `DCM2_dimension(27, value, +232 bit 0)` and the r node of the constructor go to the head of
    ///    the system radius list ([`Self::new_int_patt_val_r_node`]). Then slot 51 of the r node
    ///    (`DCM2_int_patt_val_r_node::initialise(false, true, false)`, 0x7a6cd0). With `collect_constraint_loops(1)`,
    ///    the original makes a `DCM2_constraint_loop` ("transfer_patt_dist_to_val"). The rule then goes to the next
    ///    pattern node, and its result is `true`.
    ///
    /// # Panics
    ///
    /// For a constraint loop (`collect_constraint_loops(1)` true), for a DISTANCE between two fixed geometries (bit 1
    /// of +296, its own slot 58), and as [`Self::new_int_patt_val_r_node`]: task C.1gk.
    pub(crate) fn transfer_patt_dist_to_val(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.patterned == 0 {
            return false;
        }
        let patterns: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| self.geometry(g).kind == GeometryKind::LINEAR_PATTERN)
            .filter(|&g| self.g_nodes[g].pattern.as_ref().is_none_or(|data| data.word_544 == 0))
            .collect();
        let mut made = false;
        for &pattern in patterns.iter().rev() {
            made |= self.transfer_of_pattern(p, pattern).is_some();
        }
        made
    }

    /// The steps 3 to 6 of [`Self::transfer_patt_dist_to_val`] for the pattern node `pattern`: the new r node, or
    /// `None`. O(k·b + w).
    fn transfer_of_pattern(&mut self, p: Id<Partition>, pattern: Id<GNode>) -> Option<Id<RNode>> {
        for pin in self.active_stack(pattern, PATTERN_STAR_D) {
            let star = self
                .pattern_star_of_d(self.bonds[pin].d_node)
                .expect("a bond of the type 42 is a bond of a star d node of a pattern star");
            let (a, b) = (self.gact_node(star), self.goth_node(star));
            if self.geometry(a).kind != GeometryKind::POINT {
                continue;
            }
            let mut distances = self.active_stack(b, ConstraintKind::DISTANCE);
            distances.extend(self.active_stack(a, ConstraintKind::DISTANCE));
            for h in distances {
                let d = self.bonds[h].d_node;
                if !self.transferable_distance(d) {
                    continue;
                }
                let (x, y) = (self.bonds[h].g_node, self.other_node(h));
                let Some(m) = self.ladder_patterned(x, y, pattern) else {
                    continue;
                };
                assert!(
                    self.d_nodes[d].flags & D_BETWEEN_FIXED == 0,
                    "slot 58 of a DISTANCE between two fixed geometries in DCM2_transfer_patt_dist_to_val (0x7fc970) \
                     comes with task C.1gk"
                );
                let _ = self.prune_d_node(d, NodeStatus::Pruned);
                let product = f64::from(m) * self.pattern_value(pattern, true);
                let multiplier = if 0.0 > product { m.wrapping_neg() } else { m };
                let r = self.new_int_patt_val_r_node(p, pattern, d, multiplier);
                assert!(
                    !self.collect_constraint_loops(p, 1),
                    "the constraint loop of DCM2_transfer_patt_dist_to_val (0x7fc970) comes with task C.1gk"
                );
                return Some(r);
            }
        }
        None
    }

    /// The tests of the step 5 of [`Self::transfer_patt_dist_to_val`] for the DISTANCE `d`. O(1), plus
    /// `in_parallel_with_dependence`.
    fn transferable_distance(&self, d: Id<DNode>) -> bool {
        if self.an_internal_equal_distance(d) || self.dimension_has_variable(d) {
            return false;
        }
        let node = &self.d_nodes[d];
        let first = node.bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair (+64)");
        let active = !self.bonds[first].passive && !self.bonds[pair].passive;
        let used =
            active || self.within_set(d) || node.flags & D_BETWEEN_FIXED != 0 || self.in_parallel_with_dependence(d);
        used && !node.rigid
    }

    /// `new DCM2_dimension(27, v, rigidity)` and `DCM2_int_patt_val_r_node(dimension, pattern, d, list, m)`
    /// (0x7aa0d0), then `make_readout` (empty) and slot 51. O(1), plus the type classes.
    ///
    /// 1. The `DCM2_r_node` constructor (0x9401d0) with the type of the dimension (27) puts the r node at the head of
    ///    the system radius list (+152), with the next creation number, and its radius bond at the head of the list
    ///    +176 of `pattern`. v is slot 95 of `d`, and the rigidity is bit 0 of its +232.
    /// 2. +264 = m, +256 = `d`, +272 = null, +280 = 1. `d` has no variable (+128), thus no cf node.
    /// 3. `DCM2_r_node::initialise(false, true, false)` (0x943780): [`Self::initialise_r_node`] and
    ///    `update_type_classes(true)` ([`Self::update_type_classes_of_r`]).
    /// 4. The walk of the constructor: slot 65 of `d` (`actual_d_node`) gives `d`. In the f node list (+208) of the
    ///    partition of `d` (slot 28), the first f node of `d` from the head gets the r node at +64 (refer to the
    ///    module `chirality`).
    /// 5. Slot 51 (0x7a6cd0): step 3 again, then bit 0 of the flag word +228 of `d` goes to the r node. Only
    ///    `DCM2_directed_d_node::initialise` (0x414ae0) sets that bit, thus it is clear.
    ///
    /// # Panics
    ///
    /// As [`Self::update_type_classes_of_r`].
    fn new_int_patt_val_r_node(&mut self, p: Id<Partition>, pattern: Id<GNode>, d: Id<DNode>, m: i32) -> Id<RNode> {
        let value = self.solved_value(d);
        let rigidity = i32::from(self.d_nodes[d].rigid);
        let list = self.system_radius_list(p);
        let r = self.insert_r_node(list, AppPtr::NULL, pattern, ConstraintKind::PATTERN_VALUE, Some(value));
        let node = &mut self.r_nodes[r];
        node.data.rigidity = rigidity;
        node.int_patt_val = Some(IntPattVal {
            original: d,
            multiplier: m,
            factor: 1,
            flip: None,
        });
        self.initialise_r_node(r);
        self.update_type_classes_of_r(p, r);
        // Step 4: the first f node of `d` gets the r node at +64. The r node keeps null at +272.
        // Slot 28 of `d` is `p`: the rule walks the unknown list of `p`.
        if let Some(&f) = self.partitions[p].flips.iter().find(|&&f| self.f_nodes[f].d == d) {
            self.f_nodes[f].r = Some(r);
        }
        self.initialise_r_node(r);
        self.update_type_classes_of_r(p, r);
        r
    }

    /// `DCM2_r_node::update_type_classes(true)` (0x942d20) of the r node `r` on the g node G of its radius bond. O(1),
    /// plus the internal freedom.
    ///
    /// If G has a type class (`DCM2_g_node::type_class`, 0xb39120) and `modify_type_classes` is true, the internal
    /// freedom of G for the type of `r` (`DCM2_g_node::internal_freedom`, 0x6608c0) gets `r`
    /// ([`Self::add_r_node_to_internal_freedom`]). With no such internal freedom, `verify_equal_intf_node` of G
    /// ([`Self::verify_equal_intf_node`]) makes one.
    ///
    /// # Panics
    ///
    /// For an error of the internal freedom functions: task C.1gk.
    fn update_type_classes_of_r(&mut self, p: Id<Partition>, r: Id<RNode>) {
        let g = self.r_nodes[r].g_node;
        if self.node_type_class(g).is_none() || !self.modify_type_classes(p) {
            return;
        }
        let tt = self.active_tt(p);
        let kind = self.r_nodes[r].kind.0;
        let result = match self.internal_freedom_of(g, kind, tt) {
            Some(f) => self.add_r_node_to_internal_freedom(f, r),
            None => self.verify_equal_intf_node(p, g, kind, tt).map(|_| ()),
        };
        if let Err(reason) = result {
            panic!("DCM2_r_node::update_type_classes (0x942d20) comes with task C.1gk: {reason}");
        }
    }

    /// Slot 95 (`solved_value`, 0x7a5c10) and slot 158 (`effective_value`, 0x7a6650) of a `DCM2_int_patt_val_r_node`:
    /// the value of the original d node divided by `(double)(+280 · +264)`. Slot 95 reads slot 95 of the original,
    /// and slot 158 reads `DCM2_dimension_data::value` of its data (slot 67 of a d node, 0xb85430, gives null).
    /// `None` for each other r node. O(1).
    #[must_use]
    pub(crate) fn int_patt_val_value(&self, r: Id<RNode>, solved: bool) -> Option<f64> {
        let ipv = self.r_nodes[r].int_patt_val?;
        let original = if solved {
            self.solved_value(ipv.original)
        } else {
            self.d_nodes[ipv.original].data.value()
        };
        Some(original / ipv.divisor())
    }

    /// Slot 43 of a `DCM2_int_patt_val_r_node` (`set_output_status(s, flagged)`, 0x7a93f0). The result is `false` for
    /// each other r node, which then gets the base slot. O(1).
    ///
    /// 1. Slot 43 of the original (+256) with `s` ([`Self::set_d_output_status`]).
    /// 2. The base `DCM2_v_node::set_output_status` (0xb854d0): +216 becomes the worse of +216 and `s`.
    /// 3. For the type 27, an original DISTANCE (the type 0), and `s` equal to `D_OVER_DEFINED` (3): slot 68 with 3
    ///    ([`Self::set_output_status`]) of the g node of the first bond of `orig_dn` (slot 65, the original itself),
    ///    then of the g node of its pair bond.
    pub(crate) fn int_patt_val_set_output_status(&mut self, r: Id<RNode>, s: i32) -> bool {
        let Some(ipv) = self.r_nodes[r].int_patt_val else {
            return false;
        };
        self.set_d_output_status(ipv.original, s);
        let node = &mut self.r_nodes[r];
        node.status = super::super::statuses::worse_d_node_status(node.status, s);
        if self.r_nodes[r].kind == ConstraintKind::PATTERN_VALUE
            && self.d_nodes[ipv.original].kind == ConstraintKind::DISTANCE
            && s == D_OVER_DEFINED
        {
            let first = self.d_nodes[ipv.original].bonds[0];
            let pair = self.bonds[first].pair.expect("a bond of a d node has a pair (+64)");
            for h in [first, pair] {
                self.set_output_status(self.bonds[h].g_node, D_OVER_DEFINED);
            }
        }
        true
    }
}
