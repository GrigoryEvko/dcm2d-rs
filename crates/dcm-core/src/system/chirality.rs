//! The change of the side of a dimension: `DCM_change_chirality(ds, d, g)` (0x39aee0) and `DCM_change_chirality_ex(ds,
//! d, g1, g2)` (0x39aef0).
//!
//! The path of the original: `dimension_system::change_chirality(d, g1, g2)` (0x3b0e00) calls
//! `DCM2_idim_sys_manager::change_chirality` (0x694a20), which calls `DCM2_idimension_system::change_chirality`
//! (0x632520) on the partition of `d` (slot 224 of `d`). `DCM_change_chirality` gives null for `g2`.
//!
//! The partition function makes a `DCM2_f_node` (0x50 bytes, constructor 0x500df0, vtable 0xdcf5a0) at the head of
//! the f node list (+208) of the partition. The next solve executes it: `process_chirality_changes` (0x637f90) calls
//! `process_flips` (0x81dbc0), and then erases each f node. The f node lists move with the nodes of the partitions:
//! `move_nodes` (0x63c0d0), `move_partitioned` (0x63c190, with the number of the d node of each f node), and the
//! reset with its first argument (0x641bd0) erases them.
//!
//! The `DCM2_equal_f_node` of an EQUAL_DISTANCE (the type 13, 0x68 bytes, constructor 0x5011b0) comes with task T.4.

use dcm_frustum::app::Application;
use dcm_types::enums::ChiralityStatus;

use super::nodes::{DNode, GNode, RNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::numeric::cache::a_dimension;

/// The types of `d` that the chirality of a circle `g1` permits: the bits that are clear in 0xFFFFF7FFFFFFFF3E for a
/// type of 43 or less (the types 0, 6, 7, and 43).
const CIRCLE_TYPES: u64 = !0xFFFF_F7FF_FFFF_FF3E;

/// The type of a `DCM2_equal_dimension_d_node`: EQUAL_DISTANCE.
const EQUAL_DISTANCE: i32 = 13;

/// The internal statuses (`DCM2_s_node::status`) for which `possible` (0x500cd0) gives `false` with no g node: the
/// bits of 49207 (0xC037), thus the statuses 0, 1, 2, 4, 5, 14, and 15.
const NOT_FLIPPABLE_STATUSES: u64 = 0xC037;

/// The bit 0x2000 of the d node flag word +296 (the byte +297, bit 5): `possible` (0x500cd0) gives `false` for a d
/// node with it.
const NO_FLIP: u32 = 0x2000;

/// A `DCM2_f_node`: one change of chirality that the next solve executes. Each field gives its offset.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FNode {
    /// The d node (+56)
    pub d: Id<DNode>,
    /// The `DCM2_int_patt_val_r_node` of `d` (+64), or `None`. The f node constructor writes the first r node of the
    /// system radius list (+152) whose original is `d`, and the constructor of such an r node (0x7aa0d0) writes itself
    /// into the first f node of `d`.
    pub r: Option<Id<RNode>>,
    /// The circle of the change (+72), or `None`
    pub g: Option<Id<GNode>>,
    /// The byte +52: `mark_second_order_flip_nodes` (0x6348d0) of a PGM compute sets it. The port has no PGM, thus
    /// it stays `false`.
    pub second_order: bool,
}

/// Return `true` for a circle or a fixed-radius circle (the types 2 and 12).
fn is_circle(kind: GeometryKind) -> bool {
    kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::change_chirality(d, g1, g2)` (0x694a20). A null `d` gives `DCM_CHIRALITY_UNKNOWN` with
    /// no other step. Each g node becomes its replacement in the partition of `d` (`find_replacement`, 0x688960).
    /// O(c) in the part children of each g node.
    ///
    /// # Panics
    ///
    /// For the panics of `Self::change_partition_chirality`.
    pub fn change_chirality(
        &mut self,
        d: Option<Id<DNode>>,
        g1: Option<Id<GNode>>,
        g2: Option<Id<GNode>>,
    ) -> ChiralityStatus {
        let Some(d) = d else {
            return ChiralityStatus::Unknown;
        };
        let p = self.partition_of_d(d);
        let r1 = g1.map(|g| self.find_replacement(g, p));
        let r2 = g2.map(|g| self.find_replacement(g, p));
        self.change_partition_chirality(p, d, r1, r2)
    }

    /// `find_replacement(g, p)` (0x688960): the part parent of `g` (slot 316) if it is in the partition `p`, else the
    /// first part child of that parent in `p`, else `g`. O(c) in the part children.
    fn find_replacement(&self, g: Id<GNode>, p: Id<Partition>) -> Id<GNode> {
        let parent = self.g_nodes[g].part_parent.unwrap_or(g);
        if self.partition_of(parent) == p {
            return parent;
        }
        self.g_nodes[parent]
            .part_children
            .iter()
            .copied()
            .find(|&child| self.partition_of(child) == p)
            .unwrap_or(g)
    }

    /// `DCM2_idimension_system::change_chirality(d, g1, g2)` (0x632520) on the partition `p` of `d`. O(r) in the
    /// system radius list, plus the callbacks of the half spaces.
    ///
    /// 1. Slot 318 (`inappropriate_half_space_update`, 0x400160): the cached half spaces of the data
    ///    (`inappropriate_update_cached_half_spaces`). For a d node between two different geometries, it asks the same
    ///    half spaces as `update_cached_half_spaces` (0x3850e0): refer to `Self::read_half_spaces`.
    /// 2. Slot 317 (`update_roots_from_half_space`, 0x3fe890): `DCM2_dynamic_root_update` if a half space is not 0.
    /// 3. A half space that is not 0 gives `DCM_CHIRALITY_NO_CHANGE`.
    /// 4. With `g2`: only a `DCM2_equal_dimension_d_node` (slot 228) with a valid pair of `g1` and `g2` continues.
    ///    With `g1` only: `g1` must be a circle and the type of `d` 0, 6, 7, or 43. With no g node: the type of `d`
    ///    must be 0 or 43. Each other case gives `DCM_CHIRALITY_NO_CHANGE`.
    /// 5. A new f node of `d` and `g1` ([`Self::new_f_node`]). With `e_status` 0 the result is
    ///    `DCM_CHIRALITY_UNKNOWN`. Else slot 26 of the f node (`possible`, [`Self::f_possible`]) gives
    ///    `DCM_CHIRALITY_CHANGE` or `DCM_CHIRALITY_NO_CHANGE`.
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE d node (slot 228, `pair_number` and `valid_pair` of `DCM2_equal_dimension_d_node`, and
    /// the `DCM2_equal_f_node`, task T.4). For the panics of `Self::d_dynamic_root_update` and [`Self::f_possible`].
    fn change_partition_chirality(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        g1: Option<Id<GNode>>,
        g2: Option<Id<GNode>>,
    ) -> ChiralityStatus {
        self.read_half_spaces(d, self.d_nodes[d].app);
        if self.d_nodes[d].data.half_spaces != [0, 0] {
            self.d_dynamic_root_update(d);
        }
        let kind = self.d_nodes[d].kind.0;
        assert!(
            kind != EQUAL_DISTANCE,
            "the equal dimension d node (slot 228, pair_number and valid_pair) of \
             DCM2_idimension_system::change_chirality (0x632520) comes with task T.4"
        );
        if self.d_nodes[d].data.half_spaces != [0, 0] {
            return ChiralityStatus::NoChange;
        }
        let permitted = match (g1, g2) {
            // Only an equal dimension d node has a valid pair (slot 228 of a `DCM2_d_node` gives null).
            (_, Some(_)) => false,
            (Some(g1), None) => {
                is_circle(self.geometry(g1).kind)
                    && u32::try_from(kind).is_ok_and(|t| t <= 43 && CIRCLE_TYPES >> t & 1 != 0)
            }
            (None, None) => matches!(kind, 0 | 43),
        };
        if !permitted {
            return ChiralityStatus::NoChange;
        }
        let f = self.new_f_node(p, d, g1);
        if self.partitions[p].e_status == 0 {
            return ChiralityStatus::Unknown;
        }
        if self.f_possible(f) {
            ChiralityStatus::Change
        } else {
            ChiralityStatus::NoChange
        }
    }

    /// The constructor `DCM2_f_node(d, g, list)` (0x500df0) with the f node list (+208) of `p`: the new node goes to
    /// the head of the list. The walk of the system radius list (+152) of `p` from the head finds the first r node
    /// whose slot 171 (`int_patt_val_r_node`) is not null and whose original (`orig_dn`, 0x7aa200) is `d`. That r node
    /// goes to +64 of the f node, and the f node to +272 of the r node. O(r) in the system radius list.
    fn new_f_node(&mut self, p: Id<Partition>, d: Id<DNode>, g: Option<Id<GNode>>) -> Id<FNode> {
        let r = self.partitions[p].system_radii.and_then(|list| {
            crate::model::list::nodes_of(&self.r_nodes, &self.r_lists, list)
                .into_iter()
                .find(|&r| self.r_nodes[r].int_patt_val.is_some_and(|ipv| ipv.original == d))
        });
        let f = self.f_nodes.insert(FNode {
            d,
            r,
            g,
            second_order: false,
        });
        if let Some(r) = r
            && let Some(ipv) = &mut self.r_nodes[r].int_patt_val
        {
            ipv.flip = Some(f);
        }
        self.partitions[p].flips.insert(0, f);
        f
    }

    /// Slot 21 of each f node of the f node list (+208) of `p`, from the head, until the list is empty:
    /// `DCM2_idimension_system::erase_flips` (0x634890). The destructor (0x500c60) writes null into +272 of the r node
    /// of the f node (+64). O(n) in the list.
    pub fn erase_flips(&mut self, p: Id<Partition>) {
        for f in std::mem::take(&mut self.partitions[p].flips) {
            let node = self.f_nodes.remove(f).expect("an f node of a list is in the arena");
            if let Some(ipv) = node
                .r
                .and_then(|r| self.r_nodes.get_mut(r))
                .and_then(|r| r.int_patt_val.as_mut())
            {
                ipv.flip = None;
            }
        }
    }

    /// `DCM2_f_node::possible()` (slot 26, 0x500cd0). O(n) in the g nodes for the test of the variable.
    ///
    /// 1. An f node with an r node (+64) gives `true`.
    /// 2. The bit 0x2000 of the d node flag word +296 gives `false`. The two ends of `d` have no partial resolve node
    ///    (`my_partial_resolve_node`, +464, null in the port), thus the test continues.
    /// 3. With a g node (+72): `DCM2_d_node::circle_root_flippable(g)` (0x405bc0). A d node of the type 2 gives
    ///    `false`. Else `g` must be an end or a reference end (+256, +264) of `d` and a circle, and the internal status
    ///    of `d` (`DCM2_s_node::status`) more than 5.
    /// 4. With no g node: the internal status of `d` (the stored status +84 for the status 1) must not be one of
    ///    [`NOT_FLIPPABLE_STATUSES`]. `d` must be a dimension (`DCM2_v_node::a_dimension`), not an angle (slot 204,
    ///    `angle(false)`), and have no variable (+128). Then a type other than 0, or the dd alignment 0 (`dd_alignment`,
    ///    0x40e8d0, the dimension data +56), gives `true`. Else the directed type of `d` (`directed_distance`,
    ///    0x408630) must not be 1 or 3.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_directed_distance`].
    pub(crate) fn f_possible(&self, f: Id<FNode>) -> bool {
        let FNode { d, r, g, .. } = self.f_nodes[f];
        if r.is_some() {
            return true;
        }
        let node = &self.d_nodes[d];
        if node.flags & NO_FLIP != 0 {
            return false;
        }
        if let Some(g) = g {
            return self.circle_root_flippable(d, g);
        }
        let mut status = self.d_status(d);
        if status == 1 {
            status = node.stored_status[0];
        }
        if u32::try_from(status).is_ok_and(|s| s <= 15 && NOT_FLIPPABLE_STATUSES >> s & 1 != 0) {
            return false;
        }
        if !a_dimension(node.kind) || self.slot_204_angle(d) || self.dimension_has_variable(d) {
            return false;
        }
        if node.kind.0 != 0 || node.data.dd_alignment_state == 0 {
            return true;
        }
        self.d_directed_distance(d).0 & !2 != 1
    }

    /// `DCM2_d_node::circle_root_flippable(g)` (0x405bc0). O(1).
    fn circle_root_flippable(&self, d: Id<DNode>, g: Id<GNode>) -> bool {
        if self.d_nodes[d].kind.0 == 2 {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let ends = [self.bonds[h1].g_node, self.bonds[h2].g_node];
        let in_d = ends.contains(&g) || self.reference_ends(d).contains(&g);
        in_d && is_circle(self.geometry(g).kind) && self.d_status(d) > 5
    }

    /// `DCM2_idimension_system::process_flips()` (0x81dbc0) on the partition `p`: slot 27 of each f node of the list
    /// (+208), from the head (`DCM2_f_node::execute`, 0x501010: `possible`, then `DCM2_d_node::change_chirality`,
    /// `reset_circle_roots`, and the sign of the factor of the r node). O(n) in the list.
    ///
    /// The function makes a `DCM2_apply_transforms` of the state 11 if the apply state of the g2 globals is 0, and
    /// its destructor restores the state. The PGM test of each node (the manager globals byte +33, the object +344
    /// with more than one item, and `is_pgm_d_node`, 0x8156e0) needs the object +344, which the port does not have.
    /// The test of the factorisable chirality (`DCM2_dm_factorisable_chirality`, 0x38d890) applies only to a second
    /// order f node (+52), which only a PGM compute makes.
    ///
    /// # Panics
    ///
    /// For a directed distance (`DCM2_d_node::change_chirality`, 0x405ca0), and for a node in a resolved set or a
    /// symmetric pair that is not its own computing object (`reset_circle_roots`, 0x500ed0): task T.4. For the
    /// panics of the root update and of the roots.
    pub fn process_flips(&mut self, p: Id<Partition>) {
        if self.partitions[p].flips.is_empty() {
            return;
        }
        self.use_g2(p);
        let saved = self.globals.apply_state;
        if saved.0 == 0 {
            self.globals.apply_state = crate::model::view::ApplyState(11);
        }
        for f in self.partitions[p].flips.clone() {
            debug_assert!(
                !self.f_nodes[f].second_order,
                "a second order f node needs a PGM compute"
            );
            self.execute_f_node(f);
        }
        self.use_g2(p);
        self.globals.apply_state = saved;
    }

    /// `DCM2_f_node::execute()` (slot 27, 0x501010). If `possible` ([`Self::f_possible`]) gives `true`:
    /// `DCM2_d_node::change_chirality(g)` ([`Self::d_change_chirality`]), `reset_circle_roots` (0x500ed0,
    /// [`Self::reset_circle_roots`]), and the factor (+280) of the r node (+64) changes its sign. The original writes
    /// the factor also after the erase of that r node (a write to released memory). The port then writes nothing.
    ///
    /// # Panics
    ///
    /// For the panics of the three functions.
    fn execute_f_node(&mut self, f: Id<FNode>) {
        if !self.f_possible(f) {
            return;
        }
        let FNode { d, r, g, .. } = self.f_nodes[f];
        self.d_change_chirality(d, g);
        self.reset_circle_roots(d);
        if let Some(ipv) = r
            .and_then(|r| self.r_nodes.get_mut(r))
            .and_then(|r| r.int_patt_val.as_mut())
        {
            ipv.factor = ipv.factor.wrapping_neg();
        }
    }

    /// `DCM2_d_node::change_chirality(g)` (0x405ca0). O(1) plus the root update.
    ///
    /// With no directed type (`directed_distance`, 0x408630, gives 0), one bit of the flag word of the dimension data
    /// (+120) changes, then `DCM2_dynamic_root_update(d)`:
    ///
    /// - With a circle `g` (the types 2 and 12) at the first end (the g node of the bond +120): 0x4000.
    /// - With a circle `g` at the second end only: 0x8000.
    /// - Else: 0x2000.
    ///
    /// # Panics
    ///
    /// For a directed type that is not 0: the change of the internal d nodes of the directed distance (slot 80 of the
    /// last d node of the chain +272, and its +320 and +328) comes with task T.4. For the panics of
    /// [`Self::d_directed_distance`] and `Self::d_dynamic_root_update`.
    fn d_change_chirality(&mut self, d: Id<DNode>, g: Option<Id<GNode>>) {
        assert!(
            self.d_directed_distance(d).0 == 0,
            "DCM2_d_node::change_chirality (0x405ca0) of a directed distance comes with task T.4"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        let (first, second) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let bit = match g {
            Some(g) if is_circle(self.geometry(g).kind) && g == first => 0x4000,
            Some(g) if is_circle(self.geometry(g).kind) && g == second => 0x8000,
            _ => 0x2000,
        };
        self.d_nodes[d].data.flags ^= bit;
        self.d_dynamic_root_update(d);
    }

    /// `DCM2_f_node::reset_circle_roots(d)` (0x500ed0). O(b) in the bonds, plus the roots.
    ///
    /// The g node G is the g node of the first bond of `d` (+120), or of the second bond if the first bond is
    /// passive (+52). With two passive bonds, nothing changes. A G of the computing object type 3 (slot 58, a numeric
    /// node) gives no change. A circle G (the types 2 and 12) with more than two active bonds (+168, its +16) gets
    /// `DCM2_g_node::calculate_roots(null, 0, 0, false)` (0x902f60) with the root writes of the g2 globals (+138) off.
    ///
    /// # Panics
    ///
    /// For a G of the computing object type 5 or 6 (a resolved set or a symmetric pair, its object +304 and the
    /// dword +536 of that object): task T.4. For the panics of `Self::calculate_roots`.
    fn reset_circle_roots(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let h = if self.bonds[h1].passive {
            if self.bonds[h2].passive {
                return;
            }
            h2
        } else {
            h1
        };
        let g = self.bonds[h].g_node;
        match self.lc_computing_object_type(g) {
            kind @ (5 | 6) => {
                let object = self.g_nodes[g].computing_object;
                let supports = match object {
                    Some(o) if kind == 5 && self.g_nodes[o].set.is_some() => self.set_support_h_nodes(o),
                    Some(o) if kind == 6 && self.g_nodes[o].symmetric_pair.is_some() => self.pair_support_h_nodes(o),
                    _ => panic!(
                        "reset_circle_roots (0x500ed0) of a node whose resolved set or symmetric pair is not its own \
                         computing object (+304) comes with task T.4"
                    ),
                };
                if let Some(o) = object
                    && supports.len() == 3
                {
                    self.object_calculate_roots(o, kind, &supports);
                    return;
                }
            }
            3 => return,
            _ => {}
        }
        if self.g_nodes[g].bond_counts.0[0] <= 2 || !is_circle(self.geometry(g).kind) {
            return;
        }
        let writes = std::mem::replace(&mut self.globals.root_writes, false);
        self.calculate_roots(g, 0);
        self.globals.root_writes = writes;
    }

    /// The step of [`Self::reset_circle_roots`] for a resolved set or a symmetric pair `o` (the computing object type
    /// `kind`) with three supports (+528, the count +536): `DCM2_g_node::calculate_roots(null, 0, 0, false)`
    /// (0x902f60) of `o` with the root writes of the g2 globals (+138) off. The apply state does not change. A negative
    /// root keeps the root of `o` (`DCM2_allowed_roots` 0). O(1) plus the root function.
    ///
    /// # Panics
    ///
    /// For the panics of the root functions of the set or the pair.
    fn object_calculate_roots(&mut self, o: Id<GNode>, kind: i32, supports: &[Id<super::nodes::Bond>]) {
        let writes = std::mem::replace(&mut self.globals.root_writes, false);
        let root = if kind == 5 {
            self.set_find_root_number_keep(o, supports, None)
        } else {
            self.pair_find_root_number(o, supports, None, crate::model::view::ViewModelMode(0))
        };
        if root >= 0 {
            self.g_nodes[o].root_number = root;
        }
        self.globals.root_writes = writes;
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{ChiralityStatus, DType};

    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with a DISTANCE between two points, and the d node.
    fn distance() -> (System<TestApp>, crate::model::arena::Id<crate::system::nodes::DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(9, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        (s, d)
    }

    #[test]
    fn an_unsolved_partition_keeps_the_f_node_and_gives_unknown() {
        let (mut s, d) = distance();
        let main = s.main;
        assert_eq!(s.change_chirality(Some(d), None, None), ChiralityStatus::Unknown);
        assert_eq!(s.change_chirality(Some(d), None, None), ChiralityStatus::Unknown);
        let flips = s.partitions[main].flips.clone();
        assert_eq!(flips.len(), 2);
        assert!(flips.iter().all(|&f| s.f_nodes[f].d == d && s.f_nodes[f].g.is_none()));
        // The reset with its first argument erases the f nodes, and the arena keeps none of them.
        s.reset_with(main, true, false, true, false);
        assert!(s.partitions[main].flips.is_empty());
        assert!(flips.iter().all(|&f| s.f_nodes.get(f).is_none()));
    }

    #[test]
    fn the_solve_executes_and_erases_the_f_nodes() {
        let (mut s, d) = distance();
        let main = s.main;
        assert_eq!(s.change_chirality(Some(d), None, None), ChiralityStatus::Unknown);
        // The d node has the internal status 16 (UNKNOWN), thus `possible` gives `true`, and the execute toggles 0x2000
        // of the dimension data.
        let before = s.d_nodes[d].data.flags;
        assert!(s.process_chirality_changes(main));
        assert_eq!((s.d_nodes[d].data.flags ^ before) & 0x2000, 0x2000);
        assert!(s.partitions[main].flips.is_empty());
    }

    #[test]
    fn move_nodes_moves_the_f_nodes_to_the_tail() {
        let (mut s, d) = distance();
        let main = s.main;
        s.change_chirality(Some(d), None, None);
        let other = s.new_partition();
        let f = s.partitions[main].flips[0];
        s.move_nodes(main, other);
        assert!(s.partitions[main].flips.is_empty());
        assert_eq!(s.partitions[other].flips, [f]);
        assert!(!s.is_empty_partition(other));
    }
}
