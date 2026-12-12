//! The drag mode 2 of a last chance: `DCM2_last_chance_subdiag::change_drag_configuration` (0x66d1a0) and its
//! callees `order_fl_dragged` (0x66af30), `add_drag_partner` (0x66b6b0), `change_drag_partner_bond` (0x66c490),
//! `reactivate_passive_inequalities` (0x66b550), and the four `remove_md_config_*` functions (0x66b1a0 thru
//! 0x66b440). Also the steps of the destructor (0x676cf0) that remove the new nodes.
//!
//! `execute` (0x67c830) writes the drag mode 2 when a collect adds nothing, a node is dragged (`fl_dragged`), and
//! `last_chance_solve_drag` (option 10080) has the value 2. Then each collect calls `change_drag_configuration` and
//! not `add_supports`. The function gives a dragged node a minimum-distance configuration: a new point and a minimum
//! d node (a DISTANCE 0.0) between the new point and the node. Thus the solve moves the node only as near to the drag
//! target as the constraints let it.
//!
//! # The path of the generated CAD models (measured with `gdb`)
//!
//! The census of the 15 smallest models of the stop (the seeds 12361, 398, 13759, 4089, 1562, 7460, 4702, 147, 4420,
//! 8725, 13618, 880, 10915, 5445, and 10749): each `execute` of the drag mode 2 has one dragged node, thus one call of
//! `change_drag_configuration` with the step 1. `order_fl_dragged` gives the same node. Then:
//!
//! 1. A dragged point with no partner: `add_drag_partner` makes the configuration 1 (a new fixed point at the drag
//!    target, and the minimum d node to the point). The point goes from the fixed stack to the member stack.
//! 2. The point partner of a dragged ellipse (the seeds 12361 and 13618): `change_drag_partner_bond` makes the
//!    configuration 3 (a new point at the centre of the ellipse with a CONCENTRIC, and the minimum d node between the
//!    partner and the new point).
//!
//! Then the collect adds one member and one v record, and `compute` gives 1 (the code 3 of `execute`) or 0 (the seeds
//! 13759, 147, 5445, and 10749). No model calls a `remove_md_config_*` function, because that needs two dragged
//! nodes.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::LastChance;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::numeric::subdiagram::VRecord;
use crate::system::drag_partner::{D_PARTNER_BIT_20, G_DRAG_PARTNER};
use crate::system::drag_plan::MdConfig;
use crate::system::drag_radius::{DRAG_RADIUS, G_DRAG_RADIUS};
use crate::system::nodes::{Bond, DNode, FixedState, GNode, Geometry, VNode};
use crate::system::{Partition, System};

/// The configuration 1 (+40 of the object): a point to a new point
const MD_POINT_TO_NEW_POINT: i32 = 1;
/// The configuration 2: a point to an existing point
const MD_POINT_TO_EXISTING_POINT: i32 = 2;
/// The configuration 3: a line or an ellipse
const MD_LINE: i32 = 3;
/// The configuration 4: a circle
pub(super) const MD_CIRCLE: i32 = 4;
/// The constraint type 12 (EQUAL_RADIUS) that the walk of `add_drag_partner` reads
const EQUAL_RADIUS: i32 = 12;
/// The internal status 13 that `add_drag_partner` gives to the second new point of a circle (slot 29)
const UNDER_DEFINED: i32 = 13;

impl<F: Application> System<F> {
    /// `DCM2_auto_reset_flag::examine(&g, i)` (0x330ad0) on `fl_dragged`: the node i from the top of the stack of
    /// the flag, or `None` for an index that is negative or not less than the count. O(1).
    fn lc_examine_dragged(lc: &LastChance, i: i32) -> Option<Id<GNode>> {
        let i = usize::try_from(i).ok()?;
        let n = lc.dragged.len();
        (i < n).then(|| lc.dragged[n - 1 - i])
    }

    /// `DCM2_last_chance_subdiag::change_drag_configuration(arg)` (0x66d1a0). The result is `false` if the
    /// configuration of the next dragged node does not occur. O(n + b) in the dragged nodes and the bonds of the node.
    ///
    /// With the step 1 (the collect argument +64, [`LastChance::drag_step`]), `order_fl_dragged` puts the dragged
    /// nodes in the sequence of the drag arrays of the partition, and the node is the item `count − 1` from the top
    /// of `fl_dragged`. With a larger step s, the node is the item `count − s`, and the configuration of the item
    /// `count − s + 1` goes first:
    ///
    /// - The configuration 3: `remove_md_config_line` (0x66b1a0).
    /// - The configuration 4: the four bonds of the minimum d node and of the constraint become passive (the code of
    ///   `remove_md_config_circle`, 0x66b390).
    /// - The configuration 1: the two bonds of the minimum d node become passive (the code of
    ///   `remove_md_config_point_to_new_point`, 0x66b400).
    /// - The configuration 2: `remove_md_config_point_to_existing_point` (0x66b440).
    /// - Each other value, and a node with no drag data or no configuration, give `false`.
    ///
    /// Then a drag partner (bit 21 of +488) gets `change_drag_partner_bond`, and each other node `add_drag_partner`.
    /// The byte `added` of the collect argument becomes 1, also for the result `false`.
    ///
    /// A defect of the original: `DCM2_auto_reset_flag::examine` (0x330ad0) does not write the local `v14` (`[rsp+8]`)
    /// for an index outside `fl_dragged`, and the function then reads it with no test. With no node written in this
    /// call (the step 1 with no dragged node after `order_fl_dragged`, a step more than the count plus 1, or a step
    /// that is not more than 0), the local holds no node. There is no node to change, thus the port gives `false`
    /// with no change (the byte `added` stays). An index outside the list after a node of this call (the step 2 with
    /// one dragged node) reads that node, which is defined.
    ///
    /// # Panics
    ///
    /// Where the callees panic.
    pub(super) fn lc_change_drag_configuration(&mut self, p: Id<Partition>, lc: &mut LastChance) -> bool {
        let step = lc.drag_step;
        let count = |lc: &LastChance| i32::try_from(lc.dragged.len()).expect("the count of fl_dragged fits an i32");
        let (index, previous) = if step == 1 {
            self.lc_order_fl_dragged(p, lc);
            (count(lc) - 1, None)
        } else if step < 1 {
            (count(lc) - step, None)
        } else {
            let index = count(lc) - step;
            let Some(previous) = Self::lc_examine_dragged(lc, index + 1) else {
                return false;
            };
            let Some(md) = self.g_nodes[previous].drag.and_then(|data| data.md_config) else {
                return false;
            };
            match md.kind {
                MD_LINE => self.lc_remove_md_config_line(lc, previous),
                MD_CIRCLE => self.lc_remove_md_config_circle(previous),
                MD_POINT_TO_NEW_POINT => self.lc_remove_md_config_point_to_new_point(previous),
                MD_POINT_TO_EXISTING_POINT => self.lc_remove_md_config_point_to_existing_point(lc, previous),
                _ => return false,
            }
            (index, Some(previous))
        };
        // With no node at the index, `examine` does not write the local, which keeps the node of the last step.
        let Some(g) = Self::lc_examine_dragged(lc, index).or(previous) else {
            return false;
        };
        let result = if self.g_nodes[g].flags & G_DRAG_PARTNER != 0 {
            self.lc_change_drag_partner_bond(lc, g)
        } else {
            self.lc_add_drag_partner(p, lc, g)
        };
        lc.added = true;
        result
    }

    /// `order_fl_dragged(fl_dragged, nodes, count, types)` (0x66af30) with the drag arrays of the partition (+2552
    /// thru +2568). O(n·f) in the nodes of the arrays and the flagged nodes.
    ///
    /// For each node of the arrays from the index 0: the node itself for the drag type 2 with bit 22 of +488 (a
    /// radius drag), else its drag partner, or the node with no partner. A result with the flag goes onto a local
    /// stack. Then the flag is empty (`DCM2_auto_reset_flag::empty`), and the nodes of the local stack get the flag
    /// again from its top. Thus the top of `fl_dragged` is the first such node of the arrays. A node that is two
    /// times on the local stack gets the flag two times, and the stack of the flag holds it two times.
    fn lc_order_fl_dragged(&self, p: Id<Partition>, lc: &mut LastChance) {
        let arrays = &self.partitions[p].drag_arrays;
        let mut local = Vec::new();
        for (&g, &kind) in arrays.nodes.iter().zip(&arrays.types) {
            let node = if kind == DRAG_RADIUS && self.g_nodes[g].flags & G_DRAG_RADIUS != 0 {
                g
            } else {
                self.drag_partner(g).unwrap_or(g)
            };
            if lc.dragged.contains(&node) {
                local.push(node);
            }
        }
        lc.dragged.clear();
        lc.dragged.extend(local.into_iter().rev());
    }

    /// The removal of the v node `v` from the stack +5800 of the last chance ([`LastChance::dimensions`]): the
    /// search goes from the top, and the items above the first match move down by one. A v node that is not on the
    /// stack does not change it. O(v) in the stack.
    fn lc_remove_dimension(lc: &mut LastChance, v: VNode) {
        if let Some(at) = lc.dimensions.iter().rposition(|&r| r == VRecord::V(v)) {
            lc.dimensions.remove(at);
        }
    }

    /// The two bonds of `d` become passive (`DCM2_h_node::passify` of the first bond +120, then of its other bond
    /// +64). O(1).
    fn lc_passify_both(&mut self, d: Id<DNode>) {
        let [first, second] = self.d_nodes[d].bonds;
        self.passify_bond(first);
        self.passify_bond(second);
    }

    /// `DCM2_last_chance_subdiag::remove_md_config_line(g)` (0x66b1a0): for the configuration 3 with a minimum d node
    /// (+24) and a constraint (+32), each of the two d nodes in this sequence gets its two bonds passive, loses the
    /// flag +17416, and leaves the stack +5800. O(v) in the stack.
    fn lc_remove_md_config_line(&mut self, lc: &mut LastChance, g: Id<GNode>) {
        let Some(md) = self.g_nodes[g].drag.and_then(|data| data.md_config) else {
            return;
        };
        let (MD_LINE, Some(minimum), Some(constraint)) = (md.kind, md.minimum, md.constraint) else {
            return;
        };
        for d in [minimum, constraint] {
            self.lc_passify_both(d);
            lc.flagged_d.retain(|&f| f != d);
            Self::lc_remove_dimension(lc, VNode::D(d));
        }
    }

    /// `DCM2_last_chance_subdiag::remove_md_config_circle(g)` (0x66b390): for the configuration 4, the two bonds of
    /// the minimum d node (+24) and then the two bonds of the constraint (+32) become passive. O(1).
    ///
    /// # Panics
    ///
    /// For a configuration 4 with no minimum d node or no constraint: the original reads through a null pointer.
    fn lc_remove_md_config_circle(&mut self, g: Id<GNode>) {
        let Some(md) = self.g_nodes[g].drag.and_then(|data| data.md_config) else {
            return;
        };
        if md.kind != MD_CIRCLE {
            return;
        }
        let both = md.minimum.zip(md.constraint);
        let (minimum, constraint) = both.expect("the configuration 4 (0x66b390) has its two d nodes");
        self.lc_passify_both(minimum);
        self.lc_passify_both(constraint);
    }

    /// `DCM2_last_chance_subdiag::remove_md_config_point_to_new_point(g)` (0x66b400): for the configuration 1, the
    /// two bonds of the minimum d node (+24) become passive. O(1).
    ///
    /// # Panics
    ///
    /// For a configuration 1 with no minimum d node: the original reads through a null pointer.
    fn lc_remove_md_config_point_to_new_point(&mut self, g: Id<GNode>) {
        let Some(md) = self.g_nodes[g].drag.and_then(|data| data.md_config) else {
            return;
        };
        if md.kind != MD_POINT_TO_NEW_POINT {
            return;
        }
        let minimum = md
            .minimum
            .expect("the configuration 1 (0x66b400) has its minimum d node");
        self.lc_passify_both(minimum);
    }

    /// `DCM2_last_chance_subdiag::remove_md_config_point_to_existing_point(g)` (0x66b440): for the configuration 2,
    /// the minimum d node (+24) loses the flag +17416 if it has it, leaves the stack +5800, and gets its two bonds
    /// passive. O(v) in the stack.
    ///
    /// # Panics
    ///
    /// For a configuration 2 with no minimum d node: the original reads through a null pointer.
    fn lc_remove_md_config_point_to_existing_point(&mut self, lc: &mut LastChance, g: Id<GNode>) {
        let Some(md) = self.g_nodes[g].drag.and_then(|data| data.md_config) else {
            return;
        };
        if md.kind != MD_POINT_TO_EXISTING_POINT {
            return;
        }
        let minimum = md
            .minimum
            .expect("the configuration 2 (0x66b440) has its minimum d node");
        lc.flagged_d.retain(|&f| f != minimum);
        Self::lc_remove_dimension(lc, VNode::D(minimum));
        self.lc_passify_both(minimum);
    }

    /// `DCM2_last_chance_subdiag::reactivate_passive_inequalities(g)` (0x66b550). O(b + s) in the bonds of `g` and
    /// the stack +17384.
    ///
    /// Each passive bond of `g` from the head whose d node depends on an inequality (bit 0 of +228,
    /// [`crate::system::nodes::DNode::depends_on_inequality`]) goes onto the stack +17384 ([`LastChance::to_passify`]).
    /// Then each bond of the stack from the top becomes active (`DCM2_h_node::activate`).
    ///
    /// Measured with `gdb` in the ineq session 1201 (the second drag): the two DISTANCE d nodes of the variables of
    /// the inequalities at the dragged point become active here, and the destructor makes them passive again, the
    /// newest first. That order gives the bond list of the point that the transmit file shows.
    fn lc_reactivate_passive_inequalities(&mut self, lc: &mut LastChance, g: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.bonds[h].passive && self.d_nodes[self.bonds[h].d_node].depends_on_inequality {
                lc.to_passify.push(h);
            }
        }
        for &h in lc.to_passify.iter().rev() {
            self.activate_bond(h);
        }
    }

    /// The new configuration object of `add_drag_partner` and `change_drag_partner_bond`: 48 bytes of zero at +72 of
    /// the drag data of `g`. O(1).
    ///
    /// # Panics
    ///
    /// If `g` has no drag data: the original writes through a null pointer.
    fn lc_new_md_config(&mut self, g: Id<GNode>, md: MdConfig) {
        let data = self.g_nodes[g]
            .drag
            .as_mut()
            .expect("the configuration of the drag mode 2 (0x66b6b0, 0x66c490) needs the drag data of the node");
        data.md_config = Some(md);
    }

    /// The configuration of `g` (+72 of the drag data) after `update`. O(1).
    ///
    /// # Panics
    ///
    /// If `g` has no configuration.
    fn lc_update_md_config(&mut self, g: Id<GNode>, update: impl FnOnce(&mut MdConfig)) {
        let md = self.g_nodes[g]
            .drag
            .as_mut()
            .and_then(|data| data.md_config.as_mut())
            .expect("the node has the configuration of the drag mode 2");
        update(md);
    }

    /// The delete of the configuration of `g` (+72 of the drag data becomes null). O(1).
    fn lc_delete_md_config(&mut self, g: Id<GNode>) {
        if let Some(data) = &mut self.g_nodes[g].drag {
            data.md_config = None;
        }
    }

    /// A new point of the drag mode 2: `DCM2_point(position)` (0x5c9b60) and the g node constructor (0x5e4ee0, with
    /// a6 set) at the head of the resolved list (+72) of the partition, then `DCM2_g_node::initialise` (0x5fa9b0), the
    /// identity class (+144) +2508 + 1, and the concentric class (+152) +2512 + 1. With `fix`, slot 86
    /// (`DCM2_g_node::fix`, 0x5f74f0) comes before the classes: slot 55 of the internal point gives 1, thus `fix`
    /// only writes the fixed state 0. The point goes onto the stack +13160 ([`LastChance::new_g`]). O(1).
    fn lc_new_point(&mut self, p: Id<Partition>, lc: &mut LastChance, position: Vec2, fix: bool) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::POINT, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Point { position });
        let bonds = self.bond_lists.insert(NodeList::new());
        let point = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, point, Some(resolved), None);
        self.set_creation_number(point);
        self.initialise_g_node(p, point);
        if fix {
            self.set_fixed_state(point, FixedState::FIXED, 0);
        }
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        let identity = plan.identity_count;
        plan.class_counts.0 += 1;
        let concentric = plan.class_counts.0;
        self.g_nodes[point].identity_class = identity;
        self.g_nodes[point].classes[1] = concentric;
        lc.new_g.push(point);
        point
    }

    /// `DCM2_g_node::make_constraint(kind, g2, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on `g1` with the
    /// system dimension list D (+144): 0x5f0ff0 with a5 set ([`Self::make_constraint`]), whose initialise writes the
    /// alignment (slot 258) and the bond items of the type classes (slot 210). Then the class step of the type: a
    /// CONCENTRIC gives the concentric class (+152) of `g1` to each node of the ring of `g2` with the class of `g2`.
    /// A COINCIDENT has no class step. The first bond becomes passive, and the d node goes onto the stack +14216
    /// ([`LastChance::new_d`]). O(n) in the ring of `g2`, plus the type classes.
    ///
    /// # Panics
    ///
    /// For a type other than a CONCENTRIC or a COINCIDENT (the class steps of the other types are not measured).
    fn lc_new_constraint(
        &mut self,
        lc: &mut LastChance,
        g1: Id<GNode>,
        kind: ConstraintKind,
        g2: Id<GNode>,
    ) -> Id<DNode> {
        assert!(
            matches!(kind, ConstraintKind::CONCENTRIC | ConstraintKind::COINCIDENT),
            "the constraint of the type {} of the drag mode 2 (0x5f12d0) is not measured",
            kind.0
        );
        let p = self.partition_of(g1);
        let list = self.partitions[p].system_dimensions;
        let d = self.make_constraint(g1, g2, kind, list);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
        if kind == ConstraintKind::CONCENTRIC {
            self.replace_class_on_ring(g2, 1, self.g_nodes[g1].classes[1]);
        }
        self.passify_bond(self.d_nodes[d].bonds[0]);
        lc.new_d.push(d);
        d
    }

    /// The minimum d node of the drag mode 2: `DCM2_minimum_d_node(DCM2_dimension(DISTANCE, 0.0, NON_RIGID), g1, g2,
    /// D)` (0x6f2640) at the head of the system dimension list D (+144), then `just_constructed` and slot 51
    /// (`initialise(0, 1, 0)`, with slot 210 of the type classes). The `DCM2_dimension` is the internal source of the
    /// dimension data (value 0.0), thus `just_constructed` does not set the magnitude flag. The first bond (of `g1`)
    /// becomes passive, and the d node goes onto the stack +14216 ([`LastChance::new_d`]). O(1), plus the type
    /// classes.
    fn lc_new_minimum(&mut self, lc: &mut LastChance, g1: Id<GNode>, g2: Id<GNode>) -> Id<DNode> {
        let p = self.partition_of(g1);
        let list = self.partitions[p].system_dimensions;
        let d = self.make_unpruned_constraint(g1, g2, ConstraintKind::DISTANCE, list);
        let data = &mut self.d_nodes[d].data;
        data.internal_source = Some(0.0);
        data.flags &= !crate::model::dimension::flags::MAGNITUDE;
        self.minimum_d_nodes.insert(d);
        self.update_type_classes_of_new_d(p, d);
        self.passify_bond(self.d_nodes[d].bonds[0]);
        lc.new_d.push(d);
        d
    }

    /// The raw centre and radius of a circle: geometry slots 53 and 54 with `false` (no transform). O(1).
    ///
    /// # Panics
    ///
    /// If the geometry of `g` is not a circle.
    fn lc_raw_circle(&self, g: Id<GNode>) -> (Vec2, f64) {
        match self.geometry(g).cached {
            Some(GeometryValue::Circle { centre, radius }) => (centre, radius),
            other => panic!("circle_centre (slot 53) of a geometry that is not a circle: {other:?}"),
        }
    }

    /// `DCM2_last_chance_subdiag::add_drag_partner(g)` (0x66b6b0) for a dragged node `g` that is not a drag partner.
    /// The result is `false` if the node gets no configuration. O(f + b) in the fixed stack and the bonds of `g`.
    ///
    /// 1. A new configuration object at +72 of the drag data, with `g` at +8. If `g` is on the fixed stack (+4744),
    ///    it leaves the stack (the search goes from the top) and goes onto the top of the member stack (+3688).
    /// 2. [`Self::lc_reactivate_passive_inequalities`]. The unit vector u = (1.0, 0.0), `normalised`.
    /// 3. A circle (the types 2 and 12) with bit 22 of +488 (a radius drag) needs a radius bond: the head of its list
    ///    (+176), or else the head of the list of the second end of the d node of its first bond, if that d node is
    ///    an EQUAL_RADIUS (12). The original never leaves the loop of that walk if the first bond gives no radius
    ///    bond. With no bond, the configuration goes and the result is `false`. Else the configuration 4, and the
    ///    position is the centre (slot 53 with `false`) plus u times the value of the r node of the radius bond
    ///    (slot 95).
    /// 4. A circle with no radius drag, and each other type that is not a point, give `false`. The configuration
    ///    stays.
    /// 5. A point gets the configuration 1, and the position is the drag position (+56 of the drag data).
    /// 6. The new fixed point at the position (+0 of the configuration, [`Self::lc_new_point`]).
    /// 7. A circle: the second new point at the centre plus u times the radius (slots 53 and 54 with `false`), with
    ///    the status 13 (slot 29) and no fix (+16). A COINCIDENT of the second point and the circle
    ///    ([`Self::lc_new_constraint`], +32). The radius bond becomes passive (`DCM2_hr_node::passify`) and goes onto
    ///    the stack +16328. Its r node loses the flag +17416, leaves the stack +5800, and gets bit 5 of +228.
    /// 8. The minimum d node (+24, [`Self::lc_new_minimum`]) between the new fixed point and the second point of a
    ///    circle, or `g` itself. The result is `true`.
    ///
    /// # Panics
    ///
    /// If `g` has no drag data, and for the walk of a radius drag that never ends.
    fn lc_add_drag_partner(&mut self, p: Id<Partition>, lc: &mut LastChance, g: Id<GNode>) -> bool {
        self.lc_new_md_config(
            g,
            MdConfig {
                second: Some(g),
                ..MdConfig::default()
            },
        );
        if let Some(at) = lc.fixed.iter().rposition(|&f| f == g) {
            lc.fixed.remove(at);
            lc.members.push(g);
        }
        self.lc_reactivate_passive_inequalities(lc, g);
        let unit = Vec2::new(1.0, 0.0).normalised();
        let kind = self.geometry(g).kind;
        let circle = kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE;
        let (position, radius_bond) = if circle {
            if self.g_nodes[g].flags & G_DRAG_RADIUS == 0 {
                return false;
            }
            let Some(hr) = self.lc_drag_radius_bond(g) else {
                self.lc_delete_md_config(g);
                return false;
            };
            self.lc_update_md_config(g, |md| md.kind = MD_CIRCLE);
            let value = self.r_solved_value(self.radius_bonds[hr].r_node);
            let (centre, _) = self.lc_raw_circle(g);
            (centre + unit * value, Some(hr))
        } else {
            if kind != GeometryKind::POINT {
                return false;
            }
            self.lc_update_md_config(g, |md| md.kind = MD_POINT_TO_NEW_POINT);
            let data = self.g_nodes[g].drag.expect("the configuration needs the drag data");
            (data.position, None)
        };
        let point = self.lc_new_point(p, lc, position, true);
        self.lc_update_md_config(g, |md| md.first = Some(point));
        let other = if let Some(hr) = radius_bond {
            let (centre, radius) = self.lc_raw_circle(g);
            let second = self.lc_new_point(p, lc, centre + unit * radius, false);
            self.set_node_status(second, UNDER_DEFINED);
            self.lc_update_md_config(g, |md| md.third = Some(second));
            let constraint = self.lc_new_constraint(lc, second, ConstraintKind::COINCIDENT, g);
            self.lc_update_md_config(g, |md| md.constraint = Some(constraint));
            self.passify_radius_bond(hr);
            lc.radius_to_activate.push(hr);
            let r = self.radius_bonds[hr].r_node;
            lc.flagged_r.retain(|&f| f != r);
            Self::lc_remove_dimension(lc, VNode::R(r));
            self.no_satisfied_check.insert(VNode::R(r));
            second
        } else {
            g
        };
        let minimum = self.lc_new_minimum(lc, point, other);
        self.lc_update_md_config(g, |md| md.minimum = Some(minimum));
        true
    }

    /// The radius bond of step 3 of `add_drag_partner` (0x66b6b0, the decompiled lines 223 thru 267): the head of
    /// the radius bonds of `g` (+176, `node_count` is not 0). Else the first bond of `g` (+168): its d node of the
    /// type 12 (EQUAL_RADIUS) gives the head of the radius bonds of the g node of its second bond (+120, then +64).
    /// `None` with no bond. O(1).
    ///
    /// # Panics
    ///
    /// If the first bond gives no radius bond: the loop of the original (0x66b8d0 thru 0x66b94f) reads the same bond
    /// again and never ends.
    fn lc_drag_radius_bond(&self, g: Id<GNode>) -> Option<Id<crate::system::nodes::RadiusBond>> {
        let head = |x: Id<GNode>| {
            self.g_nodes[x]
                .radius_bonds
                .and_then(|list| self.radius_bond_lists[list].head())
        };
        if let Some(hr) = head(g) {
            return Some(hr);
        }
        let first = self.bond_lists[self.g_nodes[g].bonds].head()?;
        let d = self.bonds[first].d_node;
        let found = if self.d_nodes[d].kind.0 == EQUAL_RADIUS {
            head(self.bonds[self.d_nodes[d].bonds[1]].g_node)
        } else {
            None
        };
        assert!(
            found.is_some(),
            "the walk of add_drag_partner (0x66b8d0) for a radius drag with no radius bond never ends"
        );
        found
    }

    /// The bond of `change_drag_partner_bond` (0x66c490, the decompiled lines 144 thru 166): the first bond from the
    /// head of `g`, then of each split child of `g` (`DCM2_g_node::child(i)`, 0x9b2eb0, from the index 0), whose d
    /// node has bit 20 of +296 (the partner constraint of `make_drag_partner`). With no such bond, the head bond of
    /// the last node of the walk, or `None` if that node has no bond. O(b) in the bonds of the family.
    fn lc_partner_bond(&self, g: Id<GNode>) -> Option<Id<Bond>> {
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        let mut last_head = None;
        for node in std::iter::once(g).chain(children) {
            let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[node].bonds);
            last_head = bonds.first().copied();
            if let Some(&h) = bonds
                .iter()
                .find(|&&h| self.d_nodes[self.bonds[h].d_node].flags & D_PARTNER_BIT_20 != 0)
            {
                return Some(h);
            }
        }
        last_head
    }

    /// `DCM2_last_chance_subdiag::change_drag_partner_bond(g)` (0x66c490) for a drag partner `g`. The result is
    /// `false` if the partner gets no configuration. O(v + b) in the stack +5800 and the bonds of `g`.
    ///
    /// 1. A new configuration object at +72 of the drag data, with `g` at +0. The bond B ([`Self::lc_partner_bond`]).
    ///    No bond gives `false`, and the configuration stays.
    /// 2. The d node C of B must be a CONCENTRIC or a COINCIDENT (`(type & ~4) == 2`). Its other end E (the g node of
    ///    the other bond of B) goes to +8.
    /// 3. A point E: the configuration 2, and the minimum d node joins `g` to E.
    /// 4. A line or an ellipse E (`(type & ~2) == 1`): the configuration 3. The position is `DCM2_gm_near_point`
    ///    for a COINCIDENT, and the centre of E (geometry slot 55 with `false`) for a CONCENTRIC. A new point at the
    ///    position with no fix (+16), and a constraint of the type of C between the new point and E (+32). The
    ///    minimum d node joins `g` to the new point.
    /// 5. Each other type of E, and each other type of C, give `false`: the configuration goes.
    /// 6. The minimum d node (+24). Each active bond of C (the first bond, then the second) becomes passive and goes
    ///    onto the stack +15272. C gets bit 5 of +228.
    /// 7. If C has the flag +17416: C loses it, and the minimum d node gets it. In the configuration 3, the constraint
    ///    and the new point also get it.
    /// 8. C leaves the stack +5800 (the search goes from the top), and the minimum d node goes onto its top. With C
    ///    not on the stack, the result is `true` at once. In the configuration 3, the new point goes onto the member
    ///    stack (+3688) and the constraint onto the stack +5800. The result is `true`.
    ///
    /// # Panics
    ///
    /// If `g` has no drag data, for a CONCENTRIC to a line (geometry slot 55 of a line), and where
    /// `DCM2_gm_near_point` (0x5ccef0) panics.
    fn lc_change_drag_partner_bond(&mut self, lc: &mut LastChance, g: Id<GNode>) -> bool {
        self.lc_new_md_config(
            g,
            MdConfig {
                first: Some(g),
                ..MdConfig::default()
            },
        );
        let Some(bond) = self.lc_partner_bond(g) else {
            return false;
        };
        let c = self.bonds[bond].d_node;
        let kind = self.d_nodes[c].kind;
        if kind.0 & !4 != 2 {
            self.lc_delete_md_config(g);
            return false;
        }
        let e = self.other_node(bond);
        self.lc_update_md_config(g, |md| md.second = Some(e));
        let e_kind = self.geometry(e).kind.0;
        let (target, constraint) = if e_kind == 0 {
            self.lc_update_md_config(g, |md| md.kind = MD_POINT_TO_EXISTING_POINT);
            (e, None)
        } else if e_kind & !2 == 1 {
            self.lc_update_md_config(g, |md| md.kind = MD_LINE);
            let position = if kind == ConstraintKind::COINCIDENT {
                self.lc_partner_near_point(g, e)
            } else {
                assert!(
                    e_kind == GeometryKind::ELLIPSE.0,
                    "geometry slot 55 of a line in change_drag_partner_bond (0x66c490) is not measured"
                );
                let view = self.bond_globals().view;
                self.bond_geometry(e).ellipse_centre(&view, false)
            };
            let p = self.partition_of(g);
            let point = self.lc_new_point(p, lc, position, false);
            self.lc_update_md_config(g, |md| md.third = Some(point));
            let constraint = self.lc_new_constraint(lc, point, kind, e);
            self.lc_update_md_config(g, |md| md.constraint = Some(constraint));
            (point, Some(constraint))
        } else {
            self.lc_delete_md_config(g);
            return false;
        };
        let minimum = self.lc_new_minimum(lc, g, target);
        self.lc_update_md_config(g, |md| md.minimum = Some(minimum));
        for h in self.d_nodes[c].bonds {
            if !self.bonds[h].passive {
                self.passify_bond(h);
                lc.to_activate.push(h);
            }
        }
        self.no_satisfied_check.insert(VNode::D(c));
        if lc.flagged_d.contains(&c) {
            lc.flagged_d.retain(|&f| f != c);
            lc.flagged_d.push(minimum);
            if let Some(constraint) = constraint {
                lc.flagged_d.push(constraint);
                lc.flagged_g.push(target);
            }
        }
        let Some(at) = lc.dimensions.iter().rposition(|&r| r == VRecord::V(VNode::D(c))) else {
            return true;
        };
        lc.dimensions.remove(at);
        lc.dimensions.push(VRecord::V(VNode::D(minimum)));
        if let Some(constraint) = constraint {
            lc.members.push(target);
            lc.dimensions.push(VRecord::V(VNode::D(constraint)));
        }
        true
    }

    /// The position of a COINCIDENT in step 4 of `change_drag_partner_bond` (0x66c490, the decompiled lines 189
    /// thru 206): the apply state of the g2 globals becomes 0, then `DCM2_gm_near_point(&q, (0, 0), geometry of g,
    /// geometry of e, &failed)` (0x5ccef0) gives the near point on `e`, then the apply state goes back. With `failed`,
    /// the position is slot 50 (`value(true)`) of the geometry of `g` in the state that is back. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of `gm_near_point`.
    fn lc_partner_near_point(&mut self, g: Id<GNode>, e: Id<GNode>) -> Vec2 {
        let saved = self.globals.apply_state;
        self.globals.apply_state = crate::model::view::ApplyState(0);
        let globals = self.bond_globals();
        let (point, _, failed) = crate::measure::dimension_points::gm_near_point(
            &self.bond_geometry(g),
            &self.bond_geometry(e),
            &globals.view,
            globals.linear,
        );
        self.globals.apply_state = saved;
        if failed {
            let view = self.bond_globals().view;
            self.bond_geometry(g).value(&view)
        } else {
            point
        }
    }

    /// The steps of the destructor of the last chance (0x676cf0) for the drag mode 2, in this sequence: each d node
    /// of the stack +14216 from the top deletes the configurations of the drag data of its two ends and goes (slot 21,
    /// [`Self::erase_between_fixed`]); each point of the stack +13160 from the top goes (slot 21,
    /// [`Self::erase_drag_partner`]); the bonds of the stack +15272 become active, the bonds of the stack +17384
    /// passive, and the radius bonds of the stack +16328 active, each from the top. O(n) in the g nodes for each
    /// erased point.
    pub(super) fn lc_destroy_drag(&mut self, lc: &mut LastChance) {
        while let Some(d) = lc.new_d.pop() {
            for h in self.d_nodes[d].bonds {
                let end = self.bonds[h].g_node;
                self.lc_delete_md_config(end);
            }
            self.erase_between_fixed(d);
        }
        while let Some(g) = lc.new_g.pop() {
            self.erase_drag_partner(g);
        }
        while let Some(h) = lc.to_activate.pop() {
            self.activate_bond(h);
        }
        while let Some(h) = lc.to_passify.pop() {
            self.passify_bond(h);
        }
        while let Some(h) = lc.radius_to_activate.pop() {
            self.activate_radius_bond(h);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::drag_plan::DragArrays;
    use crate::system::test_app::{Shape, TestApp};

    /// A fixed point a at (0, 0) and a dragged point c at (1, 1) with a DISTANCE from a. The drag position of c is
    /// (2, 3), and the drag arrays of the partition hold c with the drag type 1.
    fn dragged_point() -> (System<TestApp>, Id<GNode>, Id<GNode>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 1.0]));
        s.app.dimensions.insert(3, (DType::Distance, 2.0));
        let a = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), a, c).expect("a DISTANCE");
        s.fix(a);
        s.init_drag(c, 1);
        s.set_drag_status(c, 3);
        if let Some(data) = &mut s.g_nodes[c].drag {
            data.position = Vec2::new(2.0, 3.0);
        }
        let p = s.partition_of(c);
        s.partitions[p].drag_arrays = DragArrays {
            nodes: vec![c],
            types: vec![1],
            ..DragArrays::default()
        };
        (s, a, c, d)
    }

    /// The step 1 of a dragged point: the configuration 1, a fixed point at the drag position at the head of the
    /// resolved list, and a minimum d node whose bond of the new point is passive. The point goes from the fixed
    /// stack to the member stack. The destructor removes the two new nodes and the configuration.
    #[test]
    fn the_step_1_of_a_dragged_point_makes_a_new_point_and_the_destructor_removes_it() {
        let (mut s, a, c, d) = dragged_point();
        let p = s.partition_of(c);
        let mut lc = LastChance::new(c);
        lc.members.push(a);
        lc.fixed.push(c);
        lc.dragged.push(c);
        lc.dimensions.push(VRecord::V(VNode::D(d)));
        lc.drag_step = 1;
        assert!(s.lc_change_drag_configuration(p, &mut lc));
        assert!(lc.added);
        assert_eq!(
            (lc.members.as_slice(), lc.fixed.as_slice()),
            ([a, c].as_slice(), [].as_slice())
        );
        let md = s.g_nodes[c]
            .drag
            .and_then(|data| data.md_config)
            .expect("the configuration");
        let point = md.first.expect("the new point");
        assert_eq!((md.kind, md.second, md.third, md.constraint), (1, Some(c), None, None));
        assert_eq!(s.g_lists[s.partitions[p].resolved].head(), Some(point));
        assert_eq!(s.g_nodes[point].fixed, FixedState::FIXED);
        assert_eq!(
            s.geometry(point).cached,
            Some(GeometryValue::Point {
                position: Vec2::new(2.0, 3.0)
            })
        );
        let minimum = md.minimum.expect("the minimum d node");
        assert!(s.is_a_minimum(minimum));
        let [h1, h2] = s.d_nodes[minimum].bonds;
        assert_eq!((s.bonds[h1].g_node, s.bonds[h2].g_node), (point, c));
        assert!(s.bonds[h1].passive && !s.bonds[h2].passive);
        assert_eq!(
            (lc.new_g.as_slice(), lc.new_d.as_slice()),
            ([point].as_slice(), [minimum].as_slice())
        );
        let count = s.g_nodes[c].bond_counts;
        s.lc_destroy_drag(&mut lc);
        assert!(!s.g_nodes.contains(point) && !s.d_nodes.contains(minimum));
        assert_eq!(s.g_nodes[c].drag.and_then(|data| data.md_config), None);
        assert_eq!(s.g_nodes[c].bond_counts.0[1], count.0[1] - 1);
        assert!(lc.new_g.is_empty() && lc.new_d.is_empty());
    }

    /// The step 2 removes the configuration 1 of the last node: the two bonds of its minimum d node become passive.
    /// With one dragged node, the index of the next node is −1, thus the node of the last step gets a new
    /// configuration.
    #[test]
    fn the_step_2_passifies_the_minimum_d_node_of_the_last_step() {
        let (mut s, _, c, _) = dragged_point();
        let p = s.partition_of(c);
        let mut lc = LastChance::new(c);
        lc.dragged.push(c);
        lc.drag_step = 1;
        assert!(s.lc_change_drag_configuration(p, &mut lc));
        let first = s.g_nodes[c]
            .drag
            .and_then(|data| data.md_config)
            .and_then(|md| md.minimum);
        let first = first.expect("the minimum d node of the step 1");
        lc.drag_step = 2;
        assert!(s.lc_change_drag_configuration(p, &mut lc));
        assert!(s.d_nodes[first].bonds.iter().all(|&h| s.bonds[h].passive));
        assert_eq!((lc.new_g.len(), lc.new_d.len()), (2, 2));
        s.lc_destroy_drag(&mut lc);
        assert!(!s.d_nodes.contains(first));
    }

    /// `order_fl_dragged` keeps the nodes of the drag arrays with the flag, and replaces a node by its drag partner.
    /// The first such node of the arrays is the top of the flag.
    #[test]
    fn order_fl_dragged_follows_the_drag_arrays() {
        let (mut s, a, c, _) = dragged_point();
        let p = s.partition_of(c);
        s.init_drag(a, 1);
        s.partitions[p].drag_arrays.nodes = vec![c, a];
        s.partitions[p].drag_arrays.types = vec![1, 1];
        let mut lc = LastChance::new(c);
        lc.dragged = vec![a, c];
        s.lc_order_fl_dragged(p, &mut lc);
        assert_eq!(lc.dragged, [a, c]);
        lc.dragged = vec![c];
        s.lc_order_fl_dragged(p, &mut lc);
        assert_eq!(lc.dragged, [c]);
    }

    /// With no node written in the call (the step 1 with no dragged node, or the step 0), the original reads an
    /// unwritten local. There is no node to change: the result is `false`, and nothing changes.
    #[test]
    fn a_step_with_no_dragged_node_changes_nothing() {
        let (mut s, _, c, _) = dragged_point();
        let p = s.partition_of(c);
        let counts = s.g_nodes[c].bond_counts;
        let mut lc = LastChance::new(c);
        lc.drag_step = 1;
        assert!(!s.lc_change_drag_configuration(p, &mut lc));
        assert!(lc.dragged.is_empty() && !lc.added && lc.new_g.is_empty() && lc.new_d.is_empty());
        lc.drag_step = 0;
        lc.dragged.push(c);
        assert!(!s.lc_change_drag_configuration(p, &mut lc));
        assert!(!lc.added && lc.new_g.is_empty() && lc.new_d.is_empty());
        assert_eq!(s.g_nodes[c].bond_counts, counts);
    }
}
