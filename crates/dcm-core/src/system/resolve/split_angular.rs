//! The split of a line in the node resolve (task G.7, part c): `split_angular` (0x902220), the split child
//! `DCM2_angular_g_node` (0x228 bytes, constructor 0x35f0d0, vtable 0xdae2c0), and the slots of the child that the
//! COMSOL scenarios read.
//!
//! The resolve of a line with the resolvable code 1 (0x90f66c) splits the line. The child takes the angle bonds of the
//! line (the PARALLEL bonds of the measured path), and a new PARALLEL joins the line and the child. Thus the line
//! resolves its position first, and the child resolves the direction later.
//!
//! The overrides of the class (measured with `gdb`: each slot of the vtable at 0xdae2c0 that is not the slot of the base
//! vtable at 0xe0cb18):
//!
//! | Slot | Function | Port |
//! |---|---|---|
//! | 0, 1 | the destructors (0x35cba0, 0x35cbb0) | the erase of the child |
//! | 55 | `system` (0x35c7b0, also of `DCM2_radius_g_node`): 1 | [`System::system_node`] |
//! | 57 | `non_application_node` (0x35c7c0): 1 | slot 55 in `list_of_g_nodes` |
//! | 59 | `position_only_partner` (0x35c7e0): the parent | [`System::position_only_partner`] |
//! | 61 | `resolve_partner(c)` (0x35c7f0): the parent for the component 1 | [`System::resolve_partner`] |
//! | 62, 63 | `original` (0x35c7d0): slot 62 of the parent | [`System::split_original`] |
//! | 68 | `set_output_status` (0x35d7d0) | [`System::angular_set_output_status`] |
//! | 104 | `check_solved_status` (0xb4f120) | [`System::check_solved_status`] |
//! | 113 | `angle_only` (0x35c7c0): 1 | [`System::angular_update_internal_geometry`] |
//! | 203 | `process_unresolved` (0x35ce40) | [`System::process_unresolved_angular_children`] |
//! | 357, 358, 361, 362, 363 | the export functions (0x592fb0, 0x593070, 0x592250, 0x5975a0, 0x3610d0) | no export of the internal nodes in the port |
//!
//! The function 0x35c7c0 gives 1. The linker uses it for slot 57 and slot 113.
//!
//! The removal of the child is the removal of a radius child: refer to `erase_split_child` in `resolve/split.rs`.
//!
//! Measured with `gdb` in `x2_comsol_model3` (one split), `x2_comsol_model2` (five splits), and `x2_comsol_model1` (six
//! splits): each split comes from 0x90f671 on the line with the lock direction. The line has three active bonds: the
//! PARALLEL of the lock to the internal line, the PARALLEL to the second line, and a COINCIDENT to the second line.
//! The two PARALLEL bonds go to the child, the COINCIDENT stays. No star bond occurs, thus no constraint loop. The three
//! scenarios do not call `split_position` (0x9029b0), slot 61, or slot 203.

use dcm_frustum::app::Application;

use super::{S_INDEX_SET, not_in_slice};
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::options::keys;
use crate::system::e_node::ENode;
use crate::system::failure::rig::geometries_parallel;
use crate::system::nodes::{Bond, DNode, GNode, Geometry, VNode};
use crate::system::p_node::PNode;
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The constraint type 73 that `split_angular` moves to the child with the angles.
const TYPE_73: i32 = 73;
/// The constraint type 42 that the parallel line test of `DCM2_g_node::compute` (0x8fdd60) accepts.
const TYPE_42: i32 = 42;
/// The internal status 3 that the parallel line test of `DCM2_g_node::compute` writes.
const STATUS_3: i32 = 3;
/// Bit 3 of the under-defined bit set (+508) that `check_solved_status` (0xb4f120) reads.
const UNDER_DEFINED_BIT_3: i32 = 8;

/// `DCM2_g_node_util::already_computed(g)` (0x603bc0) for the internal status `status` of g (`DCM2_s_node::status`):
/// `DCM2_not_consistent` (0x7310c0, the status minus 6 is 3 or less as an unsigned value), the status 10, or the
/// status minus 12 is 1 or less as an unsigned value. Thus the statuses 6 thru 10, 12, and 13. O(1).
fn already_computed(status: i32) -> bool {
    let at_most = |base: i32, limit: u32| u32::try_from(status.wrapping_sub(base)).is_ok_and(|x| x <= limit);
    at_most(6, 3) || status == 10 || at_most(12, 1)
}

/// The data of a `DCM2_angular_g_node` at +536 and +544. The parent (+528) is [`GNode::original`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AngularData {
    /// The bond at the head of the bond list of the parent after the moves of `split_angular` (+536). The
    /// constructor writes null.
    pub bond: Option<Id<Bond>>,
    /// The PARALLEL between the parent and the child (+544). The constructor writes null.
    pub parallel: Option<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// The constructor of `DCM2_angular_g_node(parent, U)` (0x35f0d0, 0x228 bytes): a split child of the line
    /// `parent` at the head of the list `unknown`. Return the child. O(m) in the members of the direction classes.
    ///
    /// 1. The g node constructor (0x5e4ee0) with a7 = 1, as for a radius child: a `DCM2_copy_geometry` around the
    ///    geometry of the parent, with the next creation number of the manager +36. The last argument is 1 only for
    ///    a spline or a conic.
    /// 2. +528 = `parent`, +536 and +544 = null, then `DCM2_g_node::initialise` (0x5fa9b0).
    /// 3. The parallel class (+148) of the parent. The identity class (+144) gets the counter +2508 of the partition
    ///    after its increment.
    /// 4. If the parent has a direction class in the active tt: the type nodes ([`Self::add_angular_type_nodes`]).
    /// 5. The depth (+272) of the parent. With the manager globals byte +19 the heap key (+264), else
    ///    `set_s_index(parent +256)` (0x901f30): a copy of the s index data, and the mask 0x20000000 of +488.
    ///
    /// Measured in `x2_comsol_model3`: the freedoms (+136) 2, the fixed state (+140) 2, the identity class 8 (the
    /// parent has 5), the parallel class 1, +488 = 0x20000000, and the creation number 10.
    ///
    /// No state in the port: `set_graph_depth` (the port does not keep +448), `store_in_cache` (no positions cache), and
    /// `verify_g_type_class_data` (the type nodes of the port are a map).
    ///
    /// # Panics
    ///
    /// For a spline or a conic: the node data of the child (`DCM2_spline_g_node_data`, `DCM2_conic_g_node_data`) comes
    /// with task B.3.
    pub(crate) fn new_angular_g_node(
        &mut self,
        p: Id<Partition>,
        parent: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        if matches!(self.geometry(parent).kind.0, 5 | 6) {
            not_in_slice("the spline or conic node data of DCM2_angular_g_node", 0x35_f0d0, "B.3");
        }
        let id = self.g_nodes[parent].geometry;
        let copy = Geometry::copy_of(&self.geometries[id], id);
        let bonds = self.bond_lists.insert(NodeList::new());
        let child = self.insert_g_node(copy, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, child, Some(unknown), None);
        self.set_creation_number(child);
        self.g_nodes[child].original = Some(parent);
        self.g_nodes[child].angular = Some(Box::default());
        self.initialise_g_node(p, child);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        let identity = plan.identity_count;
        let parallel_class = self.g_nodes[parent].classes[0];
        self.g_nodes[child].classes[0] = parallel_class;
        self.g_nodes[child].identity_class = identity;
        self.add_angular_type_nodes(p, parent, child);
        let best_code = self.globals.use_best_code;
        let (depth, heap_key, s_index, case) = {
            let node = &self.g_nodes[parent];
            (node.depth, node.heap_key, node.s_index, node.s_index_case)
        };
        let node = &mut self.g_nodes[child];
        node.depth = depth;
        if best_code {
            node.heap_key = heap_key;
        } else {
            node.s_index = s_index;
            node.s_index_case = case;
            node.flags |= S_INDEX_SET;
        }
        child
    }

    /// The type nodes of the constructor 0x35f0d0 (decompiled lines 76 thru 102). O(m) in the members of the
    /// classes.
    ///
    /// If `direction_class()` (0xb37320) of the parent in the active tt is not null, for the tt 0 and 1: a
    /// `DCM2_type_node` (0xb32440, [`Self::new_type_node`]) of the child in `direction_class(tt)` of the parent, if it
    /// is not null.
    ///
    /// Measured in the three COMSOL scenarios: the direction class of the parent is not null.
    ///
    /// No state in the port: the `DCM2_direction_alignment_node` (0x72 bytes) of the child in the direction alignment
    /// class of the parent. The port has no direction alignment class: the make of the classes of a line marks the
    /// types tables (`make_new_direction_alignment_class`), thus each checked reader of the classes panics.
    ///
    /// The type nodes are a part of the make of the classes, thus the reads do not check the tables
    /// (`type_class_unchecked`). A checked reader of the classes then finds the child in the class.
    ///
    /// # Panics
    ///
    /// As [`Self::new_type_node`].
    fn add_angular_type_nodes(&mut self, p: Id<Partition>, parent: Id<GNode>, child: Id<GNode>) {
        let tt = self.active_tt(p);
        if self
            .type_classes
            .type_class_unchecked(parent, GComp::DIRECTION, tt)
            .is_none()
        {
            return;
        }
        for tt in [0, 1] {
            if let Some(class) = self.type_classes.type_class_unchecked(parent, GComp::DIRECTION, tt) {
                self.new_type_node(class, child, "an angular child");
            }
        }
    }

    /// `DCM2_g_node::split_angular(U, D)` (0x902220): make a split child of the line `g` in `unknown`, move the angle
    /// bonds to it, and join the two with a PARALLEL in the system dimension list (+144) of `p`. Return the child.
    /// O(b) in the bonds of `g`.
    ///
    /// 1. The child (the constructor 0x35f0d0, `new_angular_g_node`).
    /// 2. The loop reads the active count n of the bond list one time, at its start. It walks the first n bonds from
    ///    the head, and reads the next bond before the move. A bond whose d node is an angle (slot 204,
    ///    `angle(false)`, `slot_204_angle`: also a star d node of a rigid star with the component 2) or of the
    ///    type 73 goes to the child ([`Self::move_bond_to_g_node`]). Measured with `gdb` in the seed 5070 (COMSOL):
    ///    the third split moves the AXIS_SYMMETRY bond of a star with the component 2 to the child. A bond of the star
    ///    types 40, 41, 42, and 64 with 2 rows (slot 64, `n_constraints`) gets slot 269 of its d node
    ///    (`prune_non_angle_component`, 0x9cb690, [`Self::prune_rigid_star_non_angle_component`]), then goes to the
    ///    child. The type 41 keeps the star of its d node (slot 288) before slot 269. A star bond with other rows
    ///    stays.
    /// 3. The last bond of the type 40 selects `split_symmetry_end` (a new SYMMETRIC d node of `g`, its star partner,
    ///    and the axis, with no angle component). Else the last bond of the type 41 selects `split_symmetry_axis` (a
    ///    new SYMMETRIC d node of the two ends of the star about `g`, with no angle component). Else the types 42
    ///    (`make_pattern_constraint`) and 64 (`make_constraint` of the type 30) have their own branches.
    /// 4. +536 = the head of the bond list of `g` after the moves.
    /// 5. `make_constraint(g, child, PARALLEL, D, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` (0x5f0ff0) goes to +544, as
    ///    in `lock_direction`: `make_constraint`, then slot 258 of its initialise (`set_alignment`).
    ///    The bit 0x200 of the v node flag word +228 has no state in the port, because only the constraint loops read
    ///    it.
    ///
    /// Measured in `x2_comsol_model3`: the lock PARALLEL and the PARALLEL to the second line go to the child, +536 is
    /// the COINCIDENT, and the new PARALLEL has the creation number 15, dd +72 = 0, and the dimension data flags
    /// 0x22000000.
    ///
    /// # Panics
    ///
    /// For a bond of the star types 42 and 64 with 2 rows: the pattern branch (`make_pattern_constraint`) and the
    /// equal relative transform branch (`make_constraint` of the type 30) come with task B.4. Also for the panics of
    /// [`Self::prepare_symmetric_for_resolve`] for the new SYMMETRIC d node, and for the component 2 of its star
    /// (`prune_whole`).
    pub fn split_angular(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let child = self.new_angular_g_node(p, g, unknown);
        let list = self.partitions[p].system_dimensions;
        let n = self.g_nodes[g].bond_counts.0[0];
        let mut next = self.bond_lists[self.g_nodes[g].bonds].head();
        // v61 (the last bond of the type 40) and v63 (the symmetry star of the last bond of the type 41).
        let mut symmetry_bond = None;
        let mut axis_star = None;
        for _ in 0..n.max(0) {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind.0;
            if self.slot_204_angle(d) || kind == TYPE_73 {
                self.move_bond_to_g_node(h, child);
                continue;
            }
            if !matches!(kind, 40 | 41 | 42 | 64) || self.d_rows(d) != 2 {
                continue;
            }
            match (kind, self.symmetry_star_of_d(d)) {
                (40, Some(star)) => {
                    self.prune_rigid_star_non_angle_component(star);
                    self.move_bond_to_g_node(h, child);
                    symmetry_bond = Some(h);
                }
                (41, Some(star)) => {
                    axis_star = Some(star);
                    self.prune_rigid_star_non_angle_component(star);
                    self.move_bond_to_g_node(h, child);
                }
                _ => not_in_slice(
                    &format!("split_angular of a bond of the star type {kind}"),
                    0x90_2220,
                    "B.4",
                ),
            }
        }
        if let Some(h) = symmetry_bond {
            self.split_symmetry_end(g, h, list);
        } else if let Some(star) = axis_star {
            self.split_symmetry_axis(g, star, list);
        }
        let head = self.bond_lists[self.g_nodes[g].bonds].head();
        let d = self.make_constraint(g, child, ConstraintKind::PARALLEL, list);
        self.set_alignment(d);
        let data = self.g_nodes[child]
            .angular
            .as_deref_mut()
            .expect("the child of split_angular is an angular node");
        data.bond = head;
        data.parallel = Some(d);
        child
    }

    /// The type 40 branch of `split_angular` (0x902220, decompiled lines 284 thru 317): the line `g` is an end of a
    /// symmetry star, and the bond `h` of a star d node of that star went to the angular child. O(1) plus the star.
    ///
    /// 1. The axis is slot 287 of the star d node (`DCM2_d_node::symmetry_axis`, 0x287d00, which gives slot 281,
    ///    `star_third_node`). The partner is `DCM2_h_node::star_partner(h)` (0x61dd70): the star partner of the g node
    ///    of the list of `h`, which is the child after the move.
    /// 2. `make_constraint(g, partner, SYMMETRIC, D, axis, ...)` (0x5f0ff0, [`Self::make_symmetric_constraint`]).
    /// 3. `prune_angle_component` (0x931c70) of the star of the new d node (slot 288, `symmetry_star`): the new star
    ///    keeps the position of `g`, and the old star keeps the direction of the child.
    /// 4. If `collect_constraint_loops(0)` (0x316130) of the partition of `g` is true, a `DCM2_constraint_loop` of the
    ///    type 3 with the new d node and the third star d node (+544) of the old star, and `loop_complete`
    ///    ([`Self::split_symmetry_loop`]).
    ///
    /// # Panics
    ///
    /// As [`Self::make_symmetric_constraint`], and for the component 2 of the new star (`prune_whole`).
    fn split_symmetry_end(&mut self, g: Id<GNode>, h: Id<Bond>, list: Id<NodeList<DNode>>) {
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        let axis = self.star_third_node(star);
        let partner = self
            .star_partner_of(star, self.bonds[h].g_node)
            .expect("an end of a symmetry star has a partner (DCM2_h_node::star_partner)");
        let d = self.make_symmetric_constraint(g, partner, axis, list);
        let new = self.d_nodes[d]
            .star
            .expect("the activate of a SYMMETRIC d node makes its star");
        self.prune_rigid_star_angle_component(new);
        self.split_symmetry_loop(g, d, star);
    }

    /// The `DCM2_constraint_loop` of the type 3 (0x3163b0) of the two symmetry branches of `split_angular`
    /// (0x902220): if `collect_constraint_loops(0)` of the partition of `g` (slot 28) is true, `add` of the new
    /// SYMMETRIC d node `d` and of the third star d node (+544) of the old star `star`, then `loop_complete`. The port
    /// keeps the two d nodes in [`crate::system::plan::PlanState::symmetry_star_loops`]. O(1).
    ///
    /// Measured with `gdb` in `cad_4552_30` (the first `old_algorithm`): the loop of the type 3 with the new
    /// SYMMETRIC d node (the internal status 15) and the third star d node of the old star.
    fn split_symmetry_loop(&mut self, g: Id<GNode>, d: Id<DNode>, star: Id<GNode>) {
        let p = self.partition_of(g);
        if self.collect_constraint_loops(p, 0) {
            let third = self.star_d_nodes(star)[2];
            self.partitions[p].plan.symmetry_star_loops.push(vec![d, third]);
        }
    }

    /// The type 41 branch of `split_angular` (0x902220, decompiled lines 182 thru 216): the line `g` is the axis of the
    /// symmetry star `star`, and the bond of the third star d node went to the angular child. O(1) plus the star.
    ///
    /// 1. `make_constraint(gact, goth, SYMMETRIC, D, g, ...)` (0x5f0ff0, [`Self::make_symmetric_constraint`]), with
    ///    `gact_node` and `goth_node` of `star`.
    /// 2. `prune_angle_component` (0x931c70) of the star of the new d node.
    /// 3. `erase_equal_radii` (0x40e330) of the new d node: two circles lose the EQUAL_RADIUS of its prepare.
    /// 4. The constraint loop of the type 3 with the new d node and the third star d node (+544) of `star`
    ///    ([`Self::split_symmetry_loop`]).
    ///
    /// # Panics
    ///
    /// As [`Self::make_symmetric_constraint`], and for the component 2 of the new star (`prune_whole`).
    fn split_symmetry_axis(&mut self, g: Id<GNode>, star: Id<GNode>, list: Id<NodeList<DNode>>) {
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let d = self.make_symmetric_constraint(gact, goth, g, list);
        let new = self.d_nodes[d]
            .star
            .expect("the activate of a SYMMETRIC d node makes its star");
        self.prune_rigid_star_angle_component(new);
        self.erase_symmetric_equal_radii(d);
        self.split_symmetry_loop(g, d, star);
    }

    /// `DCM2_g_node::position_only_partner()` (slot 59): the parent for an angular child (0x35c7e0) and for a position
    /// child (0x35c840). The base function (0x5e53b0), also of a radius child, gives slot 59 of the parent for a child
    /// of the split (`DCM2_split_child_data::position_only_partner`, 0x9aee50), else null. O(d) in the depth of the
    /// children.
    #[must_use]
    pub fn position_only_partner(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        if self.g_nodes[g].angular.is_some() || self.g_nodes[g].position.is_some() {
            return self.g_nodes[g].original;
        }
        let &parent = self.split_nodes.parent.get(&g)?;
        self.position_only_partner(parent)
    }

    /// `DCM2_angular_g_node::set_output_status(s)` (slot 68, 0x35d7d0). O(b) in the bonds of the child.
    ///
    /// 1. Slot 68 of the parent with `s` ([`Self::set_output_status`]).
    /// 2. With option 10200 (`FUSE_WORST_PARTIAL_STATUS`, `use_worst_partial_status` 0x68b9c0): v8 is the g node at the
    ///    other end of the bond +536. The loop reads the bonds of the child from the head, also the passive bonds. The
    ///    first bond whose d node is a system d node (slot 129, `system(false)`) and whose other end has the original
    ///    (slot 62) v8 stops the loop. Then slot 43 of the d node of the bond +536 gets the public status (+216) of the
    ///    d node of that bond ([`Self::set_d_output_status`]).
    ///
    /// Measured in the three COMSOL scenarios: option 10200 is on, and no bond stops the loop. The bonds of the child
    /// are the new PARALLEL to the parent, the PARALLEL to the second line (not a system d node), and the lock
    /// PARALLEL to the internal line.
    ///
    /// # Panics
    ///
    /// If the node is not an angular child, or if the bond +536 is null (the original reads it with no test).
    pub fn angular_set_output_status(&mut self, g: Id<GNode>, s: i32) {
        let parent = self.g_nodes[g].original.expect("an angular child has a parent");
        self.set_output_status(parent, s);
        if !self.globals.options.flag(keys::USE_WORST_PARTIAL_STATUS) {
            return;
        }
        let data = self.g_nodes[g]
            .angular
            .as_deref()
            .copied()
            .expect("angular_set_output_status (0x35d7d0) of a node that is not an angular child");
        let h = data
            .bond
            .expect("the bond +536 of an angular child in set_output_status (0x35d7d0)");
        let (target, v8) = (self.bonds[h].d_node, self.other_node(h));
        for b in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[b].d_node;
            if self.d_system(d) && self.split_original(self.other_node(b)) == v8 {
                let status = self.d_nodes[d].status;
                self.set_d_output_status(target, status);
                return;
            }
        }
    }

    /// `check_solved_status()` (slot 104) of a node of the resolved list in `set_solved_statuses` (0xb4ca80, at
    /// 0xb4cdb7). The base slot is a debug label with no state. O(1).
    ///
    /// `DCM2_angular_g_node::check_solved_status` (0xb4f120) reads bit 3 of the under-defined bit set (+508). Only with
    /// that bit does the result of `DCM2_ud_wd::local_total_constraints` have an effect: for the result 1,
    /// `make_under_defined(this, 16)`, `check_support_statuses`, and `check_solved_status` of the p nodes of each bond.
    ///
    /// Measured in `x2_comsol_model3`: +508 is 0x10, and `local_total_constraints` gives 1. Measured with `gdb` in
    /// `x2_comsol_polygon`: each of the nine calls (the aborts 1093 thru 5407) is for the child cn 23, with +508 =
    /// 0x10 and the result 1 of `local_total_constraints`. The bit 3 in the port at step 538 (abort 2920) came from
    /// the jiggle of the lines that are parallel to a split child of a fixed line (refer to `par_or_perp.rs`).
    ///
    /// The original calls `local_total_constraints` (0xb4a190) also without bit 3. That function only reads, thus the
    /// port calls it only with bit 3. Measured with `gdb` (a census of the return sites) in the 16 smallest generated
    /// COMSOL models that stopped at bit 3: 24 calls give 0 (22 times) or 1 (2 times), and `make_under_defined` does not
    /// occur.
    ///
    /// With bit 3 and the result 1: `make_under_defined(this, 16)` (0x60b8a0, [`Self::make_under_defined`]), then
    /// `check_support_statuses` (0xb4f090: `DCM2_ud_wd::verify_support_statuses` with new flagged nodes), then
    /// `find_pnodes` of the d node of each bond of the list +168 from the head, and `DCM2_p_node::check_solved_status`
    /// of the first and the second p node. Measured with `gdb` in `cad_18385_30`: refer to the commit of this port.
    ///
    /// # Panics
    ///
    /// For the panics of `local_total_constraints`: a cf node, a directed distance, an internal equal dimension or
    /// distance, a star or p node d node, the types 15 and 24, and `c_l_topology_ok`. Also for the panics of the
    /// support statuses.
    pub fn check_solved_status(&mut self, g: Id<GNode>) {
        let node = &self.g_nodes[g];
        if node.angular.is_none() || node.underdefined & UNDER_DEFINED_BIT_3 == 0 {
            return;
        }
        if self.local_total_constraints(g) != 1 {
            return;
        }
        self.make_under_defined(g, 16);
        self.ud_wd_verify_support_statuses(g, &mut std::collections::BTreeSet::new());
        self.check_p_node_statuses_of_g_node(g);
    }

    /// `DCM2_ud_wd::local_total_constraints(stack)` (0xb4a190) of the ud wd object of `g`: the sum of
    /// [`Self::freedoms_removed`] of the bonds of `g` and its identicals. O(n·b) in the identicals and their bonds.
    ///
    /// 1. `DCM2_g_node_util::stack_identicals(g, stack, null, true, false, false, true)` (0x60b6c0, 0x606310,
    ///    [`Self::ud_wd_identicals`]): `g`, the nodes of its identity bonds that are not passive at the two ends, and
    ///    its split children, depth first. The sum does not depend on the sequence. Measured with `gdb` in the CAD
    ///    model of seed 15957 (`evaluate` 10): a split line with two passive bonds counts the PERPENDICULAR of its
    ///    split child, which has an active bond.
    /// 2. For each identical I: its bonds from the head, up to the first passive bond. A d node with the internal
    ///    status 14 or 15, slot 82 (`renormalised`), slot 109 (`a_scaling_bond`, the base gives 0), or
    ///    [`Self::ud_wd_ignore_bond`] gives nothing. Each other d node adds `freedoms_removed(I, d)`. Slot 82 is
    ///    0x3fe240 (the result 0) in the vtables of `DCM2_d_node` and `DCM2_directed_d_node`, and it is 0x3fe3a0 (the
    ///    result 1) in the vtable of `DCM2_renormalise_d_node` (read in the relocations). The renormalised bonds of a
    ///    split child are active after `set_failing_statuses_post_evaluate`, thus this test has an effect.
    /// 3. The radius bonds of I (+176), up to the first passive bond: an r node with the status 14 or 15 gives
    ///    nothing. Each other r node adds 1, or with a variable (`variable_g`) 1 only if the variable has the status 12.
    /// 4. The cf list of I (+344): each e node with no status 14 or 15 adds [`Self::e_freedoms_removed`]. Slot 82,
    ///    slot 109, and `ignore_bond` give `false` for an e node.
    ///
    /// The original also pushes each node with a result more than 0 onto `stack`, which no caller reads.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub(crate) fn local_total_constraints(&self, g: Id<GNode>) -> i32 {
        let mut identicals = Vec::new();
        self.ud_wd_identicals(g, &mut std::collections::BTreeSet::new(), &mut identicals);
        let mut total = 0;
        for x in identicals {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                if self.bonds[h].passive {
                    break;
                }
                let d = self.bonds[h].d_node;
                if matches!(self.d_status(d), 14 | 15)
                    || self.split_nodes.renormalised.contains_key(&d)
                    || self.ud_wd_ignore_bond(d)
                {
                    continue;
                }
                total += self.freedoms_removed(x, d);
            }
            if let Some(list) = self.g_nodes[x].radius_bonds {
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                    if self.radius_bonds[h].passive {
                        break;
                    }
                    let r = self.radius_bonds[h].r_node;
                    let state = self.globals.apply_state.0;
                    if matches!(
                        self.r_nodes[r].s_status[crate::system::edit::status_slot(state)],
                        14 | 15
                    ) {
                        continue;
                    }
                    let variable = self.v_variable_g(VNode::R(r));
                    total += i32::from(variable.is_none_or(|v| self.s_status(v) == 12));
                }
            }
            for e in self.cf_e_nodes(x) {
                if !matches!(
                    self.e_nodes[e].s_status[crate::system::edit::status_slot(self.globals.apply_state.0)],
                    14 | 15
                ) {
                    total += self.e_freedoms_removed(x, e);
                }
            }
        }
        total
    }

    /// The e nodes of the cf nodes of the cf list (+344) of `g`: one entry for each term of an equation on `g` (a
    /// geometry term has one cf node for each freedom). The port keeps the terms in the e nodes, thus the sequence is
    /// that of the e node arena. O(e·t).
    pub(crate) fn cf_e_nodes(&self, g: Id<GNode>) -> Vec<Id<ENode>> {
        self.e_nodes
            .iter()
            .flat_map(|(e, node)| node.terms.iter().filter(move |t| t.variable == g).map(move |_| e))
            .collect()
    }

    /// `DCM2_ud_wd::freedoms_removed(g, e)` (0xb49020) of an e node (slot 3, `a_d_node`, is `false`): 0 if a term of
    /// the stack +240 is on a node N (slot 309 `variable_g` of N, or N) that does not have the identity class of `g`
    /// while `g` does not have the status 12. The p node stack +248 of the port is empty. Else 1. O(t).
    pub(crate) fn e_freedoms_removed(&self, g: Id<GNode>, e: Id<ENode>) -> i32 {
        let class = self.g_nodes[g].identity_class;
        let rejected = self.e_nodes[e].terms.iter().any(|t| {
            let c = self.g_nodes[t.variable].identity_class;
            (c <= 0 || c != class) && self.s_status(g) != 12
        });
        i32::from(!rejected)
    }

    /// `DCM2_ud_wd::ignore_bond(d, prev)` (0xb4a7f0 and its part 0xb475b0) of a d node with no status 14 or 15:
    /// `true` for an identity d node (bit 0 of +296), for two passive bonds (the base slot 106, `passive`), for two
    /// ends of one identity class (+144, more than 0), and for a DISTANCE with `replaced_by` (the d node +272) that is
    /// not the d node. An internal equal dimension (an equal handler at +288) gives `true` if it is the d node of the
    /// defining hes node of its equal size (`DCM2_equal_size::defining`), and `false` with no defining hes node. O(1).
    pub(crate) fn ud_wd_ignore_bond(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        if node.flags & 1 != 0 || (self.bonds[h1].passive && self.bonds[h2].passive) {
            return true;
        }
        let class = self.g_nodes[self.bonds[h1].g_node].identity_class;
        if class > 0 && class == self.g_nodes[self.bonds[h2].g_node].identity_class {
            return true;
        }
        // `DCM2_d_node::replaced_by` (0x4082c0) follows the chain +272: only the original DISTANCE of a directed
        // distance has a directed d node there, thus only it is replaced.
        if node.kind.0 == 0
            && matches!(
                node.directed_class,
                Some(crate::system::directed::DirectedClass::Original { .. })
            )
        {
            return true;
        }
        if self.an_internal_equal_dimension(d) {
            let size = self
                .equal_size_of_d(d)
                .expect("an internal equal dimension has the equal size of its handler");
            return self.equal_size_defining(size) == Some(d);
        }
        false
    }

    /// `DCM2_ud_wd::freedoms_removed(g, d)` (0xb49020) of a d node of a bond of `g`: the rows (+248, slot 64
    /// `n_constraints`) if the d node removes freedoms of `g`, else 0. O(1).
    ///
    /// The other end E is the node of the second bond, or of the first bond if E has the identity class (+144, more
    /// than 0) of `g`.
    ///
    /// - A dimension (`a_dimension`, the types 0, 1, 3, 8, 10, 11, and others): an internal equal distance needs a known
    ///   size ([`Self::internal_equal_distance_known`]), else 0. For each other d node, an internal d node of an equal
    ///   derivative (`an_internal_equal_derivative`, 0x40b710, for example a `DERIV1_DIR`) gives 0, and a variable with
    ///   a status other than 12 gives 0. Then E with the status 12 gives the rows, else 0. Measured with `gdb` in the
    ///   wide session 3712 (`re_evaluate` 5): the two `DERIV1_DIR` d nodes of an ellipse give 0, thus
    ///   `local_total_constraints` gives 4 for its 5 freedoms, and the ellipse stays under defined.
    /// - A PARALLEL or a PERPENDICULAR: with bit 13 of the under-defined bits of E (+508), bits 15 or 18, or no bit
    ///   of 0x230000, give 0. Without bit 13, bit 3 gives 0. Then E with the status 11, 12, or 13 gives the rows.
    /// - The type 12: bit 0 of +508 of E gives 0. Then as for a PARALLEL.
    /// - The star types (decompiled lines 178 thru 214 and 269 thru 295), with A, O, and Z the slots 282
    ///   (`star_orig_gact`), 283 (`star_orig_goth`), and 281 (`star_third_node`, also slot 287 `symmetry_axis`) of the
    ///   star d node: the rows if the two nodes of the type have the status 12, else 0. The type 40 reads O (or A if O
    ///   has the identity class of `g`) and Z, the type 47 reads A (or O if A has the class of `g`) and Z, and the
    ///   types 41 and 48 read A and O.
    /// - The type 46 (PARAMETER_VALUE): the number of p nodes of the d node that remove a freedom
    ///   ([`Self::parameter_value_freedoms_removed`]) if E has the status 12, else 0.
    /// - The types 15 and 24: the value v is 0 if `g` is the dependee (`DCM2_d_node::dependee`, 0x7952b0), 1 for a
    ///   line `g` and a spline E (the type 5), else the freedoms of `g` (+136). E with the status 12 gives v, else 0.
    /// - The other types: E with the status 12 gives the rows. Else a type that is not CONCENTRIC gives 0. A
    ///   CONCENTRIC of a circle `g` and a point E: the COINCIDENT bonds of E (from the top) to lines with the status 12
    ///   give 1 if one of the lines has `c_l_topology_ok` ([`Self::c_l_topology_ok`]), else 0.
    ///
    /// # Panics
    ///
    /// At the stops.
    pub(crate) fn freedoms_removed(&self, g: Id<GNode>, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        let rows = node.rows;
        let kind = node.kind.0;
        let [h1, h2] = node.bonds;
        let class = self.g_nodes[g].identity_class;
        let mut e = self.bonds[h2].g_node;
        if self.g_nodes[e].identity_class > 0 && self.g_nodes[e].identity_class == class {
            e = self.bonds[h1].g_node;
        }
        let status = self.s_status(e);
        if crate::numeric::cache::a_dimension(node.kind) {
            if self.an_internal_equal_distance(d) {
                if !self.internal_equal_distance_known(d) {
                    return 0;
                }
            } else if self.an_internal_equal_derivative(d)
                || self.v_variable_g(VNode::D(d)).is_some_and(|v| self.s_status(v) != 12)
            {
                return 0;
            }
            return if status == 12 { rows } else { 0 };
        }
        let solved = |rows: i32| if (11..=13).contains(&status) { rows } else { 0 };
        let bits = self.g_nodes[e].underdefined;
        match kind {
            4 | 5 => {
                let rejected = if bits & 0x2000 != 0 {
                    bits & 0x4_8000 != 0 || bits & 0x23_0000 == 0
                } else {
                    bits & 8 != 0
                };
                if rejected { 0 } else { solved(rows) }
            }
            12 => {
                if bits & 1 != 0 {
                    0
                } else {
                    solved(rows)
                }
            }
            40 | 41 | 47 | 48 => {
                let star = self
                    .star_of_d(d)
                    .expect("a d node of a star type has its star (slot 279)");
                let (gact, goth, third) = (self.gact_node(star), self.goth_node(star), self.star_third_node(star));
                let same = |x: Id<GNode>| {
                    let c = self.g_nodes[x].identity_class;
                    c > 0 && c == class
                };
                let (a, b) = match kind {
                    40 => (if same(goth) { gact } else { goth }, third),
                    47 => (if same(gact) { goth } else { gact }, third),
                    _ => (gact, goth),
                };
                if self.s_status(a) == 12 && self.s_status(b) == 12 {
                    rows
                } else {
                    0
                }
            }
            46 => {
                let removed = self.parameter_value_freedoms_removed(g, d);
                if removed != 0 && status == 12 { removed } else { 0 }
            }
            15 | 24 => {
                if status != 12 {
                    return 0;
                }
                if self.d_dependee(d) == Some(g) {
                    0
                } else if self.geometry(g).kind == GeometryKind::LINE && self.geometry(e).kind.0 == 5 {
                    1
                } else {
                    i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX)
                }
            }
            _ if status == 12 => rows,
            _ if kind != ConstraintKind::CONCENTRIC.0 => 0,
            _ => {
                let circle = matches!(self.geometry(g).kind.0, 2 | 12);
                if !circle || self.geometry(e).kind != GeometryKind::POINT {
                    return 0;
                }
                let mut stack = Vec::new();
                self.store_active_bonds_of_kind(e, ConstraintKind::COINCIDENT, None, &mut stack);
                let found = stack
                    .iter()
                    .rev()
                    .map(|&h| self.other_node(h))
                    .filter(|&l| self.geometry(l).kind == GeometryKind::LINE)
                    .any(|l| self.s_status(l) == 12 && self.c_l_topology_ok(l, g));
                i32::from(found)
            }
        }
    }

    /// The p node part of `DCM2_ud_wd::freedoms_removed` (0xb49020, the decompiled lines 215 thru 268) for the
    /// PARAMETER_VALUE `d` on `g`: the number of the p nodes of `DCM2_d_node::find_pnodes` (0x8564b0) that remove a
    /// freedom. O(n) in the p nodes of the two g nodes.
    ///
    /// A p node P does not remove a freedom if it is null or its internal status is not 12. Then, if the side of P
    /// (`DCM2_p_node::discon_side`, 0x8543a0) is 2, P does not remove a freedom if the parametric of P has a
    /// discontinuity of the type 2 at the parameter of P (`DCM2_geometry::is_discon`, 0x774ae0, [`Self::is_discon`]).
    /// Last, an internal equal parameter value (`an_internal_equal_parameter_value`, 0x40caa0) does not remove a
    /// freedom if the parametric of P has the identity class (+144, more than 0) of `g`.
    ///
    /// Measured with `gdb` in the CAD seeds 7843 and 26243: `find_pnodes` gives 1, and the walk calls no
    /// `discon_side`. Thus the result is 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::is_discon`].
    fn parameter_value_freedoms_removed(&self, g: Id<GNode>, d: Id<DNode>) -> i32 {
        let class = self.g_nodes[g].identity_class;
        let internal = self.d_nodes[d].kind.0 == 46 && self.an_internal_equal_dimension(d);
        let removes = |p: Option<Id<PNode>>| {
            let Some(p) = p else {
                return false;
            };
            if self.p_s_status(p) != 12 {
                return false;
            }
            if self.p_node_discon_side(p) == 2
                && self.is_discon(self.parametric(p), "DCM2_ud_wd::freedoms_removed (0xb49020)") == Some(2)
            {
                return false;
            }
            let c = self.g_nodes[self.parametric(p)].identity_class;
            !(internal && c > 0 && c == class)
        };
        let [p1, p2] = self.find_pnodes(d);
        i32::from(removes(p1)) + i32::from(removes(p2))
    }

    /// The internal equal distance part of `DCM2_ud_wd::freedoms_removed` (0xb49020, the decompiled lines 297 thru
    /// 340): `true` if the size of the internal equal distance `d` is known. O(b) in the bonds of one end.
    ///
    /// Slot 273 (`equal_scalar`) of `d` gives its equal size S. With the byte +560 of S (a size of the application),
    /// the result is `true` if S has the status 12. Else the defining hes node of S (`DCM2_equal_size::defining`)
    /// gives the d node X with the ends N1 and N2. No defining hes node gives `false`. N1 and N2 with the status 12
    /// give `true`. Else an active bond of N1, from the head, with a DISTANCE that is not an internal equal distance,
    /// is not renormalised (slot 82), has N2 as its other end, and has no variable or a variable with the status 12,
    /// gives `true`.
    fn internal_equal_distance_known(&self, d: Id<DNode>) -> bool {
        let size = self
            .equal_size_of_d(d)
            .expect("an internal equal distance has the equal size of its handler");
        if self.equal_size(size).scalar_size {
            return self.s_status(size) == 12;
        }
        let Some(x) = self.equal_size_defining(size) else {
            return false;
        };
        let [h1, h2] = self.d_nodes[x].bonds;
        let (n1, n2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if self.s_status(n1) == 12 && self.s_status(n2) == 12 {
            return true;
        }
        self.active_bonds(n1).into_iter().any(|h| {
            let e = self.bonds[h].d_node;
            self.d_nodes[e].kind == ConstraintKind::DISTANCE
                && !self.an_internal_equal_distance(e)
                && !self.split_nodes.renormalised.contains_key(&e)
                && self.other_node(h) == n2
                && self.v_variable_g(VNode::D(e)).is_none_or(|v| self.s_status(v) == 12)
        })
    }

    /// `DCM2_ud_wd::c_l_topology_ok(line, circle)` (0xb48de0): the first two points with the status 12 of the
    /// COINCIDENT bonds of the circle (`store_all_active`, from the top). With two points, the result is `true` if
    /// they are not symmetric about the line (`DCM2_geometries_symmetric` with L and A of the line). With fewer, the
    /// result is `false`. O(b) in the bonds of the circle.
    ///
    /// # Panics
    ///
    /// For a symmetry test of a curve that the port does not have.
    fn c_l_topology_ok(&self, line: Id<GNode>, circle: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(circle, ConstraintKind::COINCIDENT, None, &mut stack);
        let points: Vec<Id<GNode>> = stack
            .iter()
            .rev()
            .map(|&h| self.other_node(h))
            .filter(|&p| self.geometry(p).kind == GeometryKind::POINT && self.s_status(p) == 12)
            .take(2)
            .collect();
        let [p1, p2] = points[..] else {
            return false;
        };
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let (a, b, axis) = (self.bond_geometry(p1), self.bond_geometry(p2), self.bond_geometry(line));
        let symmetric = crate::system::symmetric::geometries_symmetric(&a, &b, &axis, r.linear, r.angular, &view)
            .unwrap_or_else(|| panic!("DCM2_geometries_symmetric (0x5c9eb0) of c_l_topology_ok comes with task K.3"));
        !symmetric
    }

    /// `process_unresolved(status(g))` (slot 203) of each angular child g of `unresolved_list`, from the head
    /// (`reset_for_compute`, 0x638420). The base slot (0x5e7040) of the other nodes writes the status again with
    /// slot 29, with no change. O(n·b) in the nodes of the list and their bonds.
    pub fn process_unresolved_angular_children(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.g_nodes[g].angular.is_some() {
                let status = self.s_status(g);
                self.angular_process_unresolved(g, status);
            }
        }
    }

    /// `DCM2_angular_g_node::process_unresolved(s)` (slot 203, 0x35ce40) of the angular child `g`. O(b) in the bonds of
    /// `g`.
    ///
    /// 1. Nothing occurs without the bond +536 (h), or if the partner L of h (h +64, then +8, then +24) is not a
    ///    line.
    /// 2. The walk of the active bonds of `g` from the head looks for a PARALLEL (the type 4) whose partner has the
    ///    original (slot 62, [`Self::split_original`]) of L. If no bond agrees, nothing occurs unless the status of L
    ///    is `s`.
    /// 3. Nothing occurs if the d node of h has a variable (+128), or if `DCM2_geometries_parallel(g, L, L, A)`
    ///    (0x5c00e0) gives `true`.
    /// 4. Else slot 203 of the parent (+528) with `s`, slot 30 (`set_worse_status`) of the d node of h with `s`, and
    ///    slot 30 of the PARALLEL +544 with 10.
    ///
    /// Measured with `gdb` in the CAD seed 12513: the walk finds the PARALLEL, and `DCM2_geometries_parallel` gives
    /// 1. Thus nothing changes.
    ///
    /// # Panics
    ///
    /// Without the PARALLEL +544 at the step 4.
    fn angular_process_unresolved(&mut self, g: Id<GNode>, status: i32) {
        let Some(h) = self.g_nodes[g].angular.as_ref().and_then(|a| a.bond) else {
            return;
        };
        let line = self.other_node(h);
        if self.geometry(line).kind != GeometryKind::LINE {
            return;
        }
        let original = self.split_original(line);
        let found = self.active_bonds(g).into_iter().any(|x| {
            self.split_original(self.other_node(x)) == original
                && self.d_nodes[self.bonds[x].d_node].kind == ConstraintKind::PARALLEL
        });
        if !found && self.s_status(line) != status {
            return;
        }
        let d = self.bonds[h].d_node;
        if self.v_variable_g(VNode::D(d)).is_some() {
            return;
        }
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        if geometries_parallel(&self.bond_geometry(g), &self.bond_geometry(line), angular, &view) {
            return;
        }
        let parent = self.g_nodes[g]
            .original
            .expect("an angular child has its parent at +528");
        if self.g_nodes[parent].angular.is_some() {
            self.angular_process_unresolved(parent, status);
        } else {
            self.set_node_status(parent, status);
        }
        self.set_worse_d_status(d, status);
        let parallel = self.g_nodes[g]
            .angular
            .as_ref()
            .and_then(|a| a.parallel)
            .expect("an angular child with a bond has the PARALLEL +544");
        self.set_worse_d_status(parallel, 10);
    }

    /// `DCM2_g_node::update_internal_geometry()` (g node slot 204, the base 0x5edfd0) of an angular child, from
    /// `output_all_transforms` (0x634db0). O(1).
    ///
    /// 1. Slot 113 (`angle_only`, 0x35c7c0) gives 1, thus `DCM2_geometry::update_transforms` (0x5bc0b0): the five
    ///    transform slots (+56 thru +335) of the copy geometry get the slots of its original (slot 177, the copy +392),
    ///    the geometry of the parent. The rigid concatenation (+336) does not change.
    /// 2. The copy geometry has no frustum bits (+32 = 0), thus slot 48 (`parent`, 0x269a90) follows. It gives null.
    /// 3. Slot 42 of the copy (`update_system_geometry`, 0x5b0460) has no body.
    ///
    /// Measured with `gdb` in `x2_comsol_model3`: each output calls `update_transforms` on the copy geometry of the
    /// child.
    ///
    /// # Panics
    ///
    /// If the geometry of the child is not a copy.
    pub fn angular_update_internal_geometry(&mut self, g: Id<GNode>) {
        let original = self
            .geometry(g)
            .original
            .expect("the geometry of an angular child is a DCM2_copy_geometry");
        let slots = self.geometries[original].slots.slots;
        self.geometry_mut(g).slots.slots = slots;
    }

    /// `DCM2_d_node::line_line_distance()` (0x405f50): the effective type (slot 155) is 0 (DISTANCE), and the two ends
    /// are lines. O(1).
    #[must_use]
    pub fn line_line_distance(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let line = |h: Id<Bond>| self.geometry(self.bonds[h].g_node).kind == GeometryKind::LINE;
        self.d_effective_type(d) == ConstraintKind::DISTANCE && line(h1) && line(h2)
    }

    /// The test of two parallel lines in `DCM2_g_node::compute` (0x8fdd60, decompiled lines 187 thru 270) of a free
    /// node. The result is `Some(true)` if the compute stops with a success, else `None`: the compute continues. O(1).
    ///
    /// 1. The node is a line with two active bonds. One bond is a PARALLEL (the first if the two are). The other d node
    ///    v46 is a line distance ([`Self::line_line_distance`]) or of the type 42 (a pattern star d node).
    /// 2. The partner P: for a line distance, the other end of the distance, which must be a line. For the type 42,
    ///    slot 277 of v46 with the node (`star_partner`, the partner of the node in the star), which must not be null.
    /// 3. The other end v48 of the PARALLEL is a line, and slot 59 of v48 ([`Self::position_only_partner`]) is the
    ///    node: v48 is the angular child of the node.
    /// 4. A line distance: if the geometry of P and the geometry of v48 are not parallel (`DCM2_geometries_parallel`,
    ///    with the angular resolution of the manager globals +96), the status 3 (slot 30) for the node, v46, P, and
    ///    the PARALLEL, in this sequence. The compute stops. Else the compute continues.
    /// 5. The type 42: if v48 is not computed (`DCM2_g_node_util::already_computed`, 0x603bc0: the internal status
    ///    is 6 thru 10, 12, or 13), the status 3 for the node, P, the PARALLEL, and the three star d nodes of the star
    ///    of v46 (slot 291, +528, +536, +544), in this sequence. The compute stops. Else the compute continues.
    ///
    /// After the status 3 of step 4 or step 5, an incremental compute (the byte +2 of the arguments) calls
    /// `invalidate_incremental` (0x659c40) of the partition of the node (`LABEL_79`).
    ///
    /// Measured with `gdb` in `x2_comsol_model3`: the line of the split gets to step 4 (0x8fe7bf) in each compute.
    pub fn parallel_line_pair_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> Option<bool> {
        if self.geometry(g).kind != GeometryKind::LINE || self.g_nodes[g].bond_counts.0[0] != 2 {
            return None;
        }
        let h1 = self.bond_lists[self.g_nodes[g].bonds].head()?;
        let h2 = self.bonds[h1].links.next()?;
        let parallel = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::PARALLEL;
        let (h_other, h_parallel) = if parallel(h1) {
            (h2, h1)
        } else if parallel(h2) {
            (h1, h2)
        } else {
            return None;
        };
        let (v46, v67) = (self.bonds[h_other].d_node, self.bonds[h_parallel].d_node);
        let distance = self.line_line_distance(v46);
        let star = if distance {
            None
        } else if self.d_nodes[v46].kind.0 == TYPE_42 {
            Some(
                self.pattern_star_of_d(v46)
                    .expect("a d node of the type 42 is a star d node of a pattern star"),
            )
        } else {
            return None;
        };
        let partner = match star {
            None => {
                let partner = self.other_node(h_other);
                if self.geometry(partner).kind != GeometryKind::LINE {
                    return None;
                }
                partner
            }
            Some(star) => self.star_partner_of(star, g)?,
        };
        let v48 = self.other_node(h_parallel);
        if self.geometry(v48).kind != GeometryKind::LINE || self.position_only_partner(v48) != Some(g) {
            return None;
        }
        if let Some(star) = star {
            if already_computed(self.s_status(v48)) {
                return None;
            }
            self.set_worse_g_status(g, STATUS_3);
            self.set_worse_g_status(partner, STATUS_3);
            self.set_worse_d_status(v67, STATUS_3);
            for d in self.star_d_nodes(star) {
                self.set_worse_d_status(d, STATUS_3);
            }
        } else {
            let view = self.bond_globals().view;
            let angular = self.globals.resolutions.angular;
            if geometries_parallel(&self.bond_geometry(partner), &self.bond_geometry(v48), angular, &view) {
                return None;
            }
            self.set_worse_g_status(g, STATUS_3);
            self.set_worse_d_status(v46, STATUS_3);
            self.set_worse_g_status(partner, STATUS_3);
            self.set_worse_d_status(v67, STATUS_3);
        }
        if args.incremental {
            // `invalidate_incremental` (0x659c40) of the system of the node (slot 28): the incremental status (+2816)
            // becomes 4.
            let p = self.partition_of(g);
            self.partitions[p].incremental_status = 4;
        }
        Some(true)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::STATUS_3;
    use crate::compute::ComputeArgs;
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::options::keys;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of `x2_comsol_model3` in part: the lines 2 and 13, a PARALLEL (16) and a COINCIDENT (15) between
    /// them.
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend([
            (2, Shape::Line([0.1, -0.05], [1.6, 0.35])),
            (13, Shape::Line([0.1, -0.05], [1.0, 0.0])),
        ]);
        app.dimensions.insert(15, (DType::Coincident, 0.0));
        app.dimensions.insert(16, (DType::Parallel, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("the line 2");
        let g13 = s.add_g(AppPtr::from_addr(13)).expect("the line 13");
        s.add_d(AppPtr::from_addr(15), g13, g2).expect("a coincident");
        s.add_d(AppPtr::from_addr(16), g2, g13).expect("a parallel");
        s
    }

    /// The application pointers of the d nodes on the bond list of `g`, from the head.
    fn apps(s: &System<TestApp>, g: crate::model::arena::Id<crate::system::nodes::GNode>) -> Vec<usize> {
        nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
            .collect()
    }

    #[test]
    fn split_angular_moves_the_parallel_and_joins_the_child() {
        let mut s = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let line = s
            .g_nodes
            .iter()
            .map(|(g, _)| g)
            .find(|&g| s.geometry(g).app == AppPtr::from_addr(13))
            .expect("the line 13");
        let counter = s.globals.geometry_counter;
        let identity = s.partitions[main].plan.identity_count;
        let child = s.split_angular(main, line, unknown);
        // The child is at the head of U, with a copy geometry, the next creation number, and the parent at +528.
        assert_eq!(s.g_lists[unknown].head(), Some(child));
        assert_eq!(s.g_nodes[child].original, Some(line));
        assert_eq!(s.geometry(child).original, Some(s.g_nodes[line].geometry));
        assert_eq!(s.geometry(child).creation_number, counter + 1);
        assert_eq!(s.g_nodes[child].identity_class, identity + 1);
        assert_ne!(s.g_nodes[child].flags & super::S_INDEX_SET, 0);
        // The child holds the new PARALLEL and the PARALLEL 16. The line keeps the COINCIDENT 15.
        assert_eq!(apps(&s, child), [0, 16]);
        assert_eq!(apps(&s, line), [0, 15]);
        let data = *s.g_nodes[child].angular.as_deref().expect("the angular data");
        let d = data.parallel.expect("the PARALLEL +544");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PARALLEL);
        assert_eq!(s.d_lists[s.partitions[main].system_dimensions].head(), Some(d));
        // Measured in `x2_comsol_model3`: dd +72 = 0, and the flags of the dimension data (+120) are 0x22000000. The
        // constructor 0x383d00 writes the bit 0x20000000 (`NOT_NEGATIVE`, LABEL_13), as `DimensionData::new` does.
        assert_eq!(s.d_nodes[d].data.alignments[0], 0);
        assert_eq!(s.d_nodes[d].data.flags, 0x2200_0000);
        let coincident = data.bond.expect("the bond +536");
        assert_eq!(s.d_nodes[s.bonds[coincident].d_node].app.addr(), 15);
        // The slots of the child.
        assert_eq!(s.position_only_partner(child), Some(line));
        assert_eq!(s.position_only_partner(line), None);
        assert_eq!(s.split_original(child), line);
        assert!(s.system_node(child));
        assert!(s.line_line_distance(s.bonds[coincident].d_node));
        assert!(!s.line_line_distance(d));
    }

    /// The system with the line 13 split: the system, the line, and the child.
    fn split() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut s = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let line = nodes_of(&s.g_nodes, &s.g_lists, unknown)[0];
        let child = s.split_angular(main, line, unknown);
        (s, line, child)
    }

    #[test]
    fn the_internal_geometry_of_the_child_gets_the_transforms_of_the_parent() {
        let (mut s, line, child) = split();
        let id = s.g_nodes[line].geometry;
        s.geometries[id].slots.slots[3].tx = 0.25;
        s.geometries[id].slots.slots[4].c = -1.0;
        assert_ne!(s.geometry(child).slots.slots, s.geometry(line).slots.slots);
        s.update_internal_geometry(child);
        assert_eq!(s.geometry(child).slots.slots, s.geometry(line).slots.slots);
        assert_eq!(s.geometry(child).cached, None);
    }

    #[test]
    fn the_cache_refresh_of_the_child_reads_nothing() {
        let (mut s, _, child) = split();
        s.app.take_log();
        let before = s.geometry(child).cached;
        s.read_geometry(child, true);
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.geometry(child).cached, before);
    }

    #[test]
    fn the_output_status_of_the_child_goes_to_the_parent() {
        let (mut s, line, child) = split();
        s.set_output_status(child, 11);
        assert_eq!((s.g_nodes[line].status, s.g_nodes[child].status), (11, 0));
        // With option 10200, no bond of the child has a system d node to the line 2: the d node +536 does not change.
        s.globals.options.set_key(keys::USE_WORST_PARTIAL_STATUS, 1, || false);
        let target = s.bonds[s.g_nodes[child].angular.as_deref().and_then(|a| a.bond).expect("+536")].d_node;
        let before = s.d_nodes[target].status;
        s.set_output_status(child, 11);
        assert_eq!(s.d_nodes[target].status, before);
    }

    #[test]
    fn check_solved_status_reads_bit_3_of_the_under_defined_bits() {
        let (mut s, line, child) = split();
        s.g_nodes[child].underdefined = 0x10;
        s.check_solved_status(child);
        s.g_nodes[line].underdefined = -1;
        s.check_solved_status(line);
    }

    #[test]
    fn check_solved_status_with_bit_3_counts_the_constraints_of_the_child() {
        let (mut s, _, child) = split();
        s.g_nodes[child].underdefined = 8;
        assert_eq!(s.local_total_constraints(child), 0, "no end of a bond is solved");
        let ids: Vec<Id<GNode>> = s.g_nodes.iter().map(|(g, _)| g).collect();
        for g in ids {
            s.g_nodes[g].s_status = [12; 3];
            s.g_nodes[g].underdefined = 0;
        }
        s.g_nodes[child].underdefined = 8;
        let total = s.local_total_constraints(child);
        assert_eq!(
            total, 2,
            "a row for each of the two PARALLEL bonds of the child to a solved end"
        );
        s.check_solved_status(child);
        assert_eq!(
            s.g_nodes[child].underdefined, 8,
            "only the result 1 makes the child under defined"
        );
    }

    #[test]
    fn the_unresolved_pass_of_a_child_that_is_not_parallel_to_its_partner_writes_the_status_into_the_parent() {
        let (mut s, line, child) = split();
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let d_statuses = |s: &System<TestApp>| s.d_nodes.iter().map(|(_, x)| x.s_status).collect::<Vec<_>>();
        let before = d_statuses(&s);
        let status = s.s_status(child);
        assert_ne!(s.g_nodes[line].s_status[k], status);
        s.process_unresolved_angular_children(s.partitions[s.main].unknown);
        assert_eq!(s.g_nodes[line].s_status[k], status, "slot 203 of the parent");
        assert_eq!(
            d_statuses(&s),
            before,
            "set_worse_status writes only a worse (lower) status"
        );
    }

    #[test]
    fn the_parallel_line_test_writes_the_status_3_for_lines_that_are_not_parallel() {
        let (mut s, line, child) = split();
        let args = ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        let d = s.g_nodes[child]
            .angular
            .as_deref()
            .and_then(|a| a.parallel)
            .expect("+544");
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        // A compute starts with the status 11 (resolved). Slot 30 (`set_worse_status`) writes 3 only over a status
        // that is more than 3.
        s.set_node_status(line, 11);
        s.d_nodes[d].s_status[k] = 11;
        // The line 2 is the other end of the COINCIDENT, and the child is the other end of the PARALLEL. The
        // directions (1.6, 0.35) and (1, 0) are not parallel.
        assert_eq!(s.parallel_line_pair_compute(line, &args), Some(true));
        assert_eq!(s.s_status(line), STATUS_3);
        assert_eq!(s.d_nodes[d].s_status[k], STATUS_3);
        // A status of 3 or less does not change.
        s.d_nodes[d].s_status[k] = 1;
        assert_eq!(s.parallel_line_pair_compute(line, &args), Some(true));
        assert_eq!(s.d_nodes[d].s_status[k], 1);
        // The two active bonds of the child are PARALLEL bonds. No bond is a line distance, thus no test.
        assert_eq!(s.parallel_line_pair_compute(child, &args), None);
    }

    /// The lines 1 and 2, the axis line 3 (the x axis), and a SYMMETRIC d node of the three with its star.
    fn symmetric_lines() -> (System<TestApp>, [Id<GNode>; 3], Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 1.0], [1.0, 1.5])),
            (2, Shape::Line([0.0, -1.0], [1.0, -1.5])),
            (3, Shape::Line([0.0, 0.0], [1.0, 0.0])),
        ]);
        app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a symmetry");
        s.prepare_symmetric_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star of the symmetry");
        (s, g, star)
    }

    /// The SYMMETRIC d node at the head of the system dimension list, its three ends, and the component and the rows
    /// of its star.
    fn new_symmetry(s: &System<TestApp>) -> ([Id<GNode>; 3], i32, [i32; 3]) {
        let list = s.partitions[s.main].system_dimensions;
        let d = nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .find(|&d| s.d_nodes[d].kind == ConstraintKind::SYMMETRIC)
            .expect("the new SYMMETRIC d node");
        let [h1, h2] = s.d_nodes[d].bonds;
        assert!(
            s.bonds[h1].passive && s.bonds[h2].passive,
            "the prepare passifies the d node"
        );
        let ends = [
            s.bonds[h1].g_node,
            s.bonds[h2].g_node,
            s.d_nodes[d].extra[0].expect("the axis"),
        ];
        let star = s.d_nodes[d].star.expect("the activate makes the star");
        let component = s.g_nodes[star].rigid_star.expect("a rigid star").component;
        (ends, component, s.star_d_nodes(star).map(|x| s.d_nodes[x].rows))
    }

    /// The type 40 branch, as `gdb` measured in the seed 5070 (COMSOL): the old star keeps the angle (the
    /// component 2, 1 row) on the child, and the new star of the line, its partner, and the axis keeps the centre.
    #[test]
    fn the_split_of_a_symmetric_line_keeps_the_angle_on_the_child() {
        let (mut s, g, star) = symmetric_lines();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let child = s.split_angular(main, g[0], unknown);
        let rigid = s.g_nodes[star].rigid_star.expect("a rigid star");
        assert_eq!(rigid.component, 2);
        assert_eq!(s.star_d_nodes(star).map(|x| s.d_nodes[x].rows), [1; 3]);
        assert_eq!(s.gact_node(star), child, "the bond of the type 40 went to the child");
        assert_eq!(new_symmetry(&s), ([g[0], g[1], g[2]], 1, [1; 3]));
        // The new PARALLEL is the head of the child, then the star bond.
        let kinds: Vec<i32> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[child].bonds)
            .into_iter()
            .map(|h| s.d_nodes[s.bonds[h].d_node].kind.0)
            .collect();
        assert_eq!(kinds, [4, 40]);
    }

    /// The type 41 branch, as `gdb` measured in the seed 8887 (CAD): the new SYMMETRIC d node has the ends of the old
    /// star and the parent line as the axis.
    #[test]
    fn the_split_of_an_axis_makes_a_symmetry_about_the_parent() {
        let (mut s, g, star) = symmetric_lines();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let child = s.split_angular(main, g[2], unknown);
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(2));
        assert_eq!(s.star_third_node(star), child);
        assert_eq!(new_symmetry(&s), ([g[0], g[1], g[2]], 1, [1; 3]));
    }

    /// The star tests of `resolve_level` after the split of an axis: the old star keeps the angle (the component 2),
    /// and the new star keeps the centre (the component 1).
    #[test]
    fn the_star_tests_of_resolve_level_read_the_components() {
        let (mut s, g, old) = symmetric_lines();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let child = s.split_angular(main, g[2], unknown);
        let list = s.partitions[main].system_dimensions;
        let new = nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .find_map(|d| (s.d_nodes[d].kind == ConstraintKind::SYMMETRIC).then(|| s.d_nodes[d].star))
            .flatten()
            .expect("the new star");
        let [o1, ..] = s.star_d_nodes(old);
        let [n1, n2, _] = s.star_d_nodes(new);
        // Two SYMMETRY d nodes with no angle component give the level 0. A d node of the old star has the angle.
        assert!(s.line_star_level(n1, n2));
        assert!(!s.line_star_level(o1, n1));
        // The old star has no centre: the negative of the parallel class of its axis, which is the child.
        assert_eq!(s.star_axis_class(n1), 0);
        assert_eq!(s.star_axis_class(o1), s.g_nodes[child].classes[0].wrapping_neg());
        // A slot 204 angle: the star d node of the component 2 on a line.
        assert!(s.slot_204_angle(o1));
        assert!(!s.slot_204_angle(n1));
    }

    /// A star bond with a row count other than 2 stays on the line, with no new d node.
    #[test]
    fn a_star_bond_with_one_row_stays() {
        let (mut s, g, star) = symmetric_lines();
        for d in s.star_d_nodes(star) {
            s.d_nodes[d].rows = 1;
        }
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let child = s.split_angular(main, g[0], unknown);
        assert_eq!(s.gact_node(star), g[0]);
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(3));
        assert_eq!(s.g_nodes[child].bond_counts.0[0], 1, "only the new PARALLEL");
    }

    #[test]
    fn the_reset_removes_the_angular_child_and_puts_the_parallel_back() {
        let mut s = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let line = nodes_of(&s.g_nodes, &s.g_lists, unknown)[0];
        assert_eq!(s.geometry(line).app, AppPtr::from_addr(13));
        let child = s.split_angular(main, line, unknown);
        let geometries = s.geometries.len();
        s.partitions[main].e_status = 1;
        s.reset(main, false);
        assert!(!s.g_nodes.contains(child));
        assert_eq!(s.geometries.len(), geometries - 1);
        assert!(s.d_lists[s.partitions[main].system_dimensions].is_empty());
        // The bond 16 goes back to the head of the line.
        assert_eq!(apps(&s, line), [16, 15]);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown).len(), 2);
    }
}
