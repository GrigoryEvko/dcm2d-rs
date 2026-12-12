//! The depths of the minimum move mode (`DCM_MINIMUM_MOVE_SOLVE`, the mode 0, task K.5): the mode 0 part of
//! `set_depths` (0x63a110, notes section 103.5), `DCM2_g_node::set_depth` (slot 109, 0x431690),
//! `DCM2_rigid_collection` (0x9312b0 and 0x930e60), and `set_depth_numbers_from_driving` (0x639300).
//!
//! A depth (g node +272) is the count of the bonds from the nearest listed node, and the key (+264) is the measured
//! distance from the geometry of that listed node. The level-1 heap of the mode 0 reads the two (refer to
//! [`crate::resolve::level1`]).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::satisfied::CURVE_LENGTH_MEASURE;
use super::{Partition, System};
use crate::construct::ellipse::{
    ellipse_near_projected_point, ellipse_parameter_line, ellipse_projected_point_of, help_parameter_point,
};
use crate::construct::ellipse_near::{ellipse_circle_near_point, ellipses_near_point};
use crate::measure::allowed::DISTANCE_MASK;
use crate::measure::dimension_points::HelpVector;
use crate::measure::residual::dm_measured_value;
use crate::model::ConstraintKind;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::view::{ViewModelMode, view_state};

/// The nesting limit of `set_depth`: the recursion budget +2672 starts at 400000, and each level takes 120 (notes
/// section 119.5). Thus the call at the nesting level 3334 stops.
const BUDGET_LEVELS: u32 = 3334;

/// The drag status of a node that is not dragged (`DCM2_g_node::drag_status` gives 0).
const NOT_DRAGGED: i32 = 0;

/// The lines of a `DCM2_rigid_collection` (the stack at +1032): the lines that a dragged point is coincident with, and
/// that have an angle to a fixed geometry. The order is the read order of `best_depth_index`: the last push first.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RigidCollection {
    /// The lines, in the read order
    pub lines: Vec<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// The part of `set_depths(n, list)` (0x63a110) for the modes 0, 4, and 5. The result is `false` after an abort.
    /// O(n) in the nodes of the partition for each listed node.
    ///
    /// 1. With the drag state 3 or 5: `DCM2_temp_view_model_mode(0)`, with the flag "global data +0 (the fixed count)
    ///    is not 0, or the manager globals byte +19". For each listed node x, after an abort test: in the mode 0,
    ///    `x.set_depth(1, x, DCM2_rigid_collection(x))`. Then a new `DCM2_depth_root_seed` of x in the list +2640.
    /// 2. With no drag and n > 0 in the mode 0: `list[i].set_depth(n + i + 1, list[i], null)`, each after an abort
    ///    test. Then the depth of `list[i]` becomes i + 1.
    /// 3. An abort test: an abort gives `false`.
    /// 4. In the modes 4 and 5: [`Self::collect_depth_seeds`]. Else, if k (n, or for the drag states 4 and 7 the seed
    ///    count) is 0 and the manager byte +56 is set: [`Self::set_depth_numbers_from_driving`].
    /// 5. The result is the negation of a last abort test.
    ///
    /// The drag states 4 and 7 (a move) take the nodes of the model changes (+2664) in place of the listed nodes. In
    /// the modes 4 and 5 no `set_depth` runs: the depths come from `set_depths_for_localised_solving` (refer to
    /// [`super::depth_propagation`]). With the drag states 3 and 5 in these modes, the seed of a listed offset node
    /// (slot 12 of its node data, `offset_node`) is its offset base (slot 13). The `DCM2_rigid_collection` of each
    /// listed node only flags lines in these modes, thus the port does not make it.
    pub fn set_minimum_move_depths(&mut self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        let mode = self.partitions[p].mode;
        let localised = matches!(mode, 4 | 5);
        let state = self.partitions[p].last_command;
        let mut k = list.len();
        if matches!(state, 4 | 7) {
            // A move (the decompiled lines 97 thru 186): each node of the model changes, after an abort test with no
            // reset, gets `set_depth(i + 1, node, null)` in the mode 0, and a `DCM2_depth_root_seed` in the list +2640
            // (not kept). Then in the mode 0, each node gets the depth n + 1, n + 11 (a point or a line), n + 21 (a
            // circle), or n + 31 (the bit set 0x7BFEFF8 of the types), with n the node count of the unknown list.
            let nodes = self.partitions[p]
                .model_changes
                .as_ref()
                .map(|c| c.nodes.clone())
                .unwrap_or_default();
            k = nodes.len();
            for (i, &x) in (1..).zip(&nodes) {
                if self.user_abort(false) {
                    break;
                }
                if !localised {
                    self.set_depth(x, i, Some(x), None, 0);
                }
                self.add_depth_seed(p, super::depth_propagation::DepthSeed::Node(x));
            }
            if localised {
                return self.end_of_set_depths(p, true, k);
            }
            let n = i32::try_from(nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown).len())
                .expect("the node count fits in an int");
            for &x in &nodes {
                let kind = self.geometry(x).kind.0;
                let bit = u32::try_from(kind).ok().filter(|&t| t <= 26).map(|t| 1_u32 << t);
                self.g_nodes[x].depth = match bit {
                    Some(b) if b & 0x7BF_EFF8 != 0 => n + 31,
                    Some(b) if b & 3 != 0 => n + 11,
                    Some(b) if b & 0x1004 != 0 => n + 21,
                    _ => n + 1,
                };
            }
        } else if ((state - 3) & !2) == 0 {
            let old = self.globals.apply_state;
            if self.partitions[p].global_data.fixed != 0 || self.globals.use_best_code {
                self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
            }
            for &x in list {
                if self.user_abort(false) {
                    break;
                }
                let x = if localised {
                    self.g_nodes[x].offset_parent.unwrap_or(x)
                } else {
                    let rc = self.rigid_collection(x);
                    self.set_depth(x, 1, Some(x), Some(&rc), 0);
                    x
                };
                self.add_depth_seed(p, super::depth_propagation::DepthSeed::Node(x));
            }
            self.globals.apply_state = old;
        } else if !localised {
            let n = i32::try_from(k).expect("the count of the listed nodes is an int");
            for (i, &x) in (1..).zip(list) {
                if self.user_abort(false) {
                    break;
                }
                self.set_depth(x, n + i, Some(x), None, 0);
            }
            for (i, &x) in (1..).zip(list) {
                self.g_nodes[x].depth = i;
            }
        }
        self.end_of_set_depths(p, localised, k)
    }

    /// The steps 3 thru 5 of [`Self::set_minimum_move_depths`]: an abort test, then `collect_depth_seeds` for a
    /// localised mode or `set_depth_numbers_from_driving` for the count `k` 0, then the last abort test. O(n), plus
    /// the calls.
    fn end_of_set_depths(&mut self, p: Id<Partition>, localised: bool, k: usize) -> bool {
        if self.user_abort(false) {
            return false;
        }
        // The manager byte +56 ([`System::depths_from_driving`]) is 1 outside a solve with listed nodes (measured 1 in
        // the drags of `c8_point_line_distance`, `c8_rectangle`, `c8_polygon`, and `c8_angle_lines`).
        if localised {
            self.collect_depth_seeds(p);
        } else if k == 0 && self.depths_from_driving {
            self.set_depth_numbers_from_driving(p);
        }
        !self.user_abort(false)
    }

    /// `DCM2_g_node::set_depth(d, origin, rc)` (slot 109, 0x431690) of a plain g node. The result is `true` if the node
    /// takes the depth. `level` is the nesting level of the call. O(n + b) in the nodes and the bonds that the walk
    /// reaches.
    ///
    /// 1. A fixed node (+140 is 0) that is not the origin, or a node with a depth that is not more than `d`, gives
    ///    `false`.
    /// 2. The depth (+272) becomes `d`, and a null origin becomes the node. The key (+264) is 0.0. But for a node that
    ///    is not the origin, if the two type bits have a bit of 0xF047F, the key is `DCM2_dm_measured_value(0, origin,
    ///    node)`, and with `rc` the result of `best_depth_index`.
    /// 3. For each bond of the list +168 from the head (also the passive bonds), after an abort test: an abort ends
    ///    the walk with `true`. A non-rigid bond does nothing. Else d' is `d`, or `d + 1` if the d node is not an
    ///    equivalence. Slot 175 of the d node gives the midpoint (only the type 14), which gets d'. Else the variable of
    ///    the d node (+128), if it has one, gets `d` with a null rigid collection ([`Self::variable_set_depth`]), and
    ///    the graph node of the other bond (`DCM2_h_node::graph_node`, 0x61db60: the set of a set member,
    ///    [`Self::graph_node`]) gets d'.
    /// 4. Each radius bond (+176): the circle of the r node gets `d + 1`, then the variable of the r node (+128), if
    ///    it has one, gets `d + 1` with the same rigid collection.
    /// 5. The set of the node (`my_set`) gets `d`. A dragged node gets `set_profile_depths` (0x42e870), which acts only
    ///    if the global data has an EQUAL_DISTANCE (+60).
    ///
    /// # Panics
    ///
    /// At the recursion budget (+2672), for a resolved set, and for a dragged node in a partition with an EQUAL_DISTANCE (task K.5). Also for the panics of
    /// [`Self::variable_set_depth`].
    pub fn set_depth(
        &mut self,
        g: Id<GNode>,
        d: i32,
        origin: Option<Id<GNode>>,
        rc: Option<&RigidCollection>,
        level: u32,
    ) -> bool {
        if self.is_variable_g(g) {
            return self.variable_set_depth(g, d, origin, rc, level);
        }
        if self.g_nodes[g].app_set.is_some() {
            return self.set_node_set_depth(g, d, origin, rc, level);
        }
        self.g_set_depth(g, d, origin, rc, level)
    }

    /// `DCM2_set_g_node::set_depth(d, origin, rc)` (slot 109, 0x95cbd0) of the set g node `set`. The result is `true`
    /// if the set takes the depth. O(m) in the members, and the walk below them.
    ///
    /// 1. A fixed set (+140 is 0) gives `false`.
    /// 2. With no depth (+272 is −1), or with a depth more than `d` when the set is not the origin: the depth becomes
    ///    `d`, the key (+264) 0.0, and a null origin becomes the set. Then each member of the member list (slot 26,
    ///    `glist`) from the head gets `d` with the same origin and rigid collection (slot 109). The result is `true`.
    /// 3. Else `false`.
    ///
    /// The function does not use the recursion budget +2672, thus the members get the same nesting level.
    ///
    /// Measured with `gdb` in the generated wide model of seed 4046 (the first drag): the dragged line has a passive
    /// type 19 bond to a spline of an internal rigid set. The set gets the depth 2 through the graph node of the
    /// bond, and its five members (the four control points and the spline) get the depth 2 from the set.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::set_depth`] of the members.
    pub fn set_node_set_depth(
        &mut self,
        set: Id<GNode>,
        d: i32,
        origin: Option<Id<GNode>>,
        rc: Option<&RigidCollection>,
        level: u32,
    ) -> bool {
        let node = &self.g_nodes[set];
        if node.fixed == FixedState::FIXED {
            return false;
        }
        let own = node.depth;
        if !(own == -1 || (d < own && origin != Some(set))) {
            return false;
        }
        let node = &mut self.g_nodes[set];
        (node.depth, node.heap_key) = (d, 0.0);
        let origin = origin.unwrap_or(set);
        let members = node
            .app_set
            .as_ref()
            .map(|data| data.members)
            .expect("a set g node has its member list");
        for member in nodes_of(&self.g_nodes, &self.g_lists, members) {
            self.set_depth(member, d, Some(origin), rc, level);
        }
        true
    }

    /// `DCM2_variable_g_node::set_depth(d, origin, rc)` (slot 109, 0xb7fb60). The result is the result of the base
    /// function. O(t) in the terms, and the walk below them.
    ///
    /// 1. The base `DCM2_g_node::set_depth` ([`Self::g_set_depth`]). A variable has no bond, no radius bond, and no
    ///    set.
    /// 2. With the result `true`: the depth (+272) becomes `d` and the key (+264) 0.0. Then for each cf node of the
    ///    list +344 from the head: an e node (slot 4) gives `d + 1` to the g node of each term of its stack (+240)
    ///    that is not this cf node, from the head. The port walks the active cf nodes and then the passive ones in the
    ///    order of [`Self::public_cf_list`]: the original moves a passive cf node to the tail of the list.
    /// 3. Then the d node of the cf node (+528, `variable_v`): its two ends (the g node of its first bond +120, then of
    ///    the pair +64) get `d + 1`. The variable of a chain has only the cf node of its d node. An r node (slot 7,
    ///    `an_r_node`) gives `d + 1` to the geometry of its actual r node (slot 67, the r node itself).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::g_set_depth`].
    pub fn variable_set_depth(
        &mut self,
        v: Id<GNode>,
        d: i32,
        origin: Option<Id<GNode>>,
        rc: Option<&RigidCollection>,
        level: u32,
    ) -> bool {
        if !self.g_set_depth(v, d, origin, rc, level) {
            return false;
        }
        let node = &mut self.g_nodes[v];
        (node.depth, node.heap_key) = (d, 0.0);
        let (equations, dimension) = if self.is_public_variable(v) {
            let equations: Vec<_> = self
                .public_cf_list(v)
                .into_iter()
                .filter_map(|(cf, _)| match cf {
                    super::variable_solve::Cf::Equation(e) => Some(e),
                    super::variable_solve::Cf::Dimension(_) | super::variable_solve::Cf::Radius(_) => None,
                })
                .collect();
            (equations, self.public_variable(v).dimension)
        } else {
            let chain = self.g_nodes[v].variable.as_ref();
            (Vec::new(), chain.map(|chain| super::nodes::VNode::D(chain.d_node)))
        };
        for e in equations {
            for index in 0..self.e_nodes[e].terms.len() {
                let other = self.e_nodes[e].terms[index].variable;
                if other != v {
                    self.set_depth(other, d + 1, origin, rc, level + 1);
                }
            }
        }
        match dimension {
            Some(super::nodes::VNode::D(dn)) => {
                let [h1, h2] = self.d_nodes[dn].bonds;
                for h in [h1, h2] {
                    let end = self.bonds[h].g_node;
                    self.set_depth(end, d + 1, origin, rc, level + 1);
                }
            }
            Some(super::nodes::VNode::R(r)) => {
                // The g node of the list of the radius bond (`*(*(r +120) +8) +24`, 0xb7fb60), not the node +240.
                let end = self.radius_bond_owner(r);
                self.set_depth(end, d + 1, origin, rc, level + 1);
            }
            None => {}
        }
        true
    }

    /// The base `DCM2_g_node::set_depth(d, origin, rc)` (slot 109, 0x431690) of [`Self::set_depth`]. O(n + b).
    ///
    /// # Panics
    ///
    /// As [`Self::set_depth`].
    pub fn g_set_depth(
        &mut self,
        g: Id<GNode>,
        d: i32,
        origin: Option<Id<GNode>>,
        rc: Option<&RigidCollection>,
        level: u32,
    ) -> bool {
        if origin != Some(g) && self.g_nodes[g].fixed == FixedState::FIXED {
            return false;
        }
        let own = self.g_nodes[g].depth;
        if !(own == -1 || d < own) {
            return false;
        }
        assert!(
            level < BUDGET_LEVELS,
            "the stop of set_depth (0x431690) at the recursion budget +2672 comes with task K.5"
        );
        let node = &self.g_nodes[g];
        assert!(
            node.set.is_none(),
            "set_depth of DCM2_set_g_node (0x95cbd0) comes with task K.5"
        );
        let origin = origin.unwrap_or(g);
        self.g_nodes[g].depth = d;
        let measured = g != origin
            && self.geometry(g).type_bit & DISTANCE_MASK != 0
            && self.geometry(origin).type_bit & DISTANCE_MASK != 0;
        if measured {
            let m = self.depth_distance(origin, g);
            self.set_measured_depth_key(g, m, rc);
        } else {
            self.g_nodes[g].heap_key = 0.0;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        for h in bonds {
            if self.user_abort(false) {
                return true;
            }
            let dn = self.bonds[h].d_node;
            if self.non_rigid_bond(dn) {
                continue;
            }
            let next = if self.equivalence(dn) { d } else { d + 1 };
            let node = &self.d_nodes[dn];
            if node.kind == ConstraintKind::MIDPOINT {
                // Slot 175 (`DCM2_midpoint_d_node::midpoint`) reads +320, which is `extra[0]` of the port.
                let midpoint = node.extra[0].expect("a MIDPOINT d node has its third point (+320)");
                self.set_depth(midpoint, next, Some(origin), rc, level + 1);
                continue;
            }
            // A d node with a variable (+128): the variable gets `d` with a null rigid collection, before the partner
            // (the decompiled lines 112 thru 120).
            if let Some(v) = self.v_variable_g(super::nodes::VNode::D(dn)) {
                self.set_depth(v, d, Some(origin), None, level + 1);
            }
            let other = self.graph_node(self.partner(h));
            self.set_depth(other, next, Some(origin), rc, level + 1);
            // `DCM2_g_node::parameter_node(h)` (0x854f50) of the partner and the pair bond: a p node P with terms (the
            // list +136) walks the e nodes of the terms (decompiled lines 130 thru 180). For each term from the head,
            // each other p node Q of the stack +248 of its e node gives `set_depth(next)` to the end of the d node of
            // its bond (+112) that is not the curve of Q (`DCM2_p_node::parametric`).
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if let Some(p) = self.parameter_node_of_bond(other, pair) {
                let equations: Vec<_> = self.p_nodes.nodes[p].terms.iter().map(|t| t.equation).collect();
                for e in equations {
                    let others = self.p_nodes.e_terms.get(&e).cloned().unwrap_or_default();
                    for q in others.into_iter().filter(|&q| q != p) {
                        let dq = self.bonds[self.p_nodes.nodes[q].bond].d_node;
                        let [b1, b2] = self.d_nodes[dq].bonds;
                        let (g1, g2) = (self.bonds[b1].g_node, self.bonds[b2].g_node);
                        let target = if g1 == self.parametric(q) { g2 } else { g1 };
                        self.set_depth(target, next, Some(origin), rc, level + 1);
                    }
                }
            }
        }
        if let Some(list) = self.g_nodes[g].radius_bonds {
            for hr in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                // The decompiled line 203: the owner of the radius bond (+120) of the r node, that is the list +24 of
                // the bond, not the g node +240 of the r node. The owner is this node, thus the call gives `false`.
                let r = self.radius_bonds[hr].r_node;
                let owner = self.radius_bonds[self.r_nodes[r].bond].g_node;
                self.set_depth(owner, d + 1, Some(origin), rc, level + 1);
                // The decompiled lines 209 thru 216: the variable of the r node (`DCM2_v_node::variable_g`) gets
                // `d + 1` with the same rigid collection.
                if let Some(v) = self.v_variable_g(super::nodes::VNode::R(r)) {
                    self.set_depth(v, d + 1, Some(origin), rc, level + 1);
                }
            }
        }
        if let Some(set) = self.my_set(g) {
            self.set_depth(set, d, Some(origin), rc, level + 1);
        }
        if self.drag_status(g) != NOT_DRAGGED {
            self.set_profile_depths(g, level);
        }
        true
    }

    /// `set_profile_depths(g)` (0x42e870), from [`Self::g_set_depth`] of a dragged node. O(b·h) in the bonds and the
    /// hes nodes of the walk, plus the calls of `set_depth`.
    ///
    /// The function acts only if the global data has an EQUAL_DISTANCE (+60, [`Self::partition_has_equal_distance`]).
    /// A dragged line gets [`Self::set_profile_depths_from_line`] with the depth 1. A dragged point reads the stack of
    /// its active COINCIDENT bonds (`store_all_active(6)`) from index 0 (the last push), and each line at the other end
    /// gets `set_profile_depths_from_line` with the depth 2. The other geometry types do nothing.
    ///
    /// Measured with `gdb` (11 seeds of the CAD profile, for example `cad_2546_30`): always a point.
    fn set_profile_depths(&mut self, g: Id<GNode>, level: u32) {
        if !self.partition_has_equal_distance(self.partition_of(g)) {
            return;
        }
        match self.geometry(g).kind {
            GeometryKind::LINE => self.set_profile_depths_from_line(g, 1, level),
            GeometryKind::POINT => {
                for h in self.active_coincident_bonds(g) {
                    let other = self.partner(h);
                    if self.geometry(other).kind == GeometryKind::LINE {
                        self.set_profile_depths_from_line(other, 2, level);
                    }
                }
            }
            _ => {}
        }
    }

    /// `set_profile_depths_from_line(line, d)` (0x42e330). O(b·h) in the internal equal distances of the line and
    /// the hes nodes of their equal sizes, plus the calls of `set_depth`.
    ///
    /// The stack of `store_all_active_equal_dist` of the line is read from index 0 (the last push). For each bond h
    /// whose other end is a line L with a fixed set (`fixed_set`, [`Self::fixed_set_node`]):
    ///
    /// 1. A new flag (`DCM2_flag` of the controller at manager globals +140) and the equal size E of the d node of h
    ///    (slot 77, [`Self::equal_size_of_d`]).
    /// 2. For each of the first n hes nodes of E (n is the active count +16 of the hes list +528), with A the end of
    ///    the first bond (+120) of its d node and B the end of the pair: an A with no flag gets the flag on its
    ///    identicals (`set_flag_on_identicals`, 0x5efc50) and `set_depth(d, null, null)` (slot 109). Then a B with no
    ///    flag gets the same.
    /// 3. For each of the same n hes nodes: [`Self::set_point_depths`] of A, then of B, with the flag.
    /// 4. The flags go (`reset_flag_on_identicals` of each node of the stack of flagged nodes).
    ///
    /// Measured with `gdb` (7 seeds of the CAD profile): `fixed_set` gave null for each bond, thus the steps 1 thru 4
    /// did not run.
    ///
    /// # Panics
    ///
    /// For an internal equal distance with no equal size (slot 77 gives null, and the original reads +528 of null).
    fn set_profile_depths_from_line(&mut self, line: Id<GNode>, d: i32, level: u32) {
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(line, None, &mut stack);
        stack.reverse();
        for h in stack {
            let dn = self.bonds[h].d_node;
            let other = self.partner(h);
            if self.geometry(other).kind != GeometryKind::LINE || self.fixed_set_node(other, None).is_none() {
                continue;
            }
            let size = self
                .equal_size_of_d(dn)
                .expect("an internal equal distance has its equal size (slot 77)");
            let es = self.equal_size(size);
            let hes: Vec<Id<DNode>> = es.hes.iter().take(es.active).copied().collect();
            let mut flagged = HashSet::new();
            let ends = |s: &Self, x: Id<DNode>| {
                let h1 = s.d_nodes[x].bonds[0];
                let h2 = s.bonds[h1].pair.expect("a bond of a d node has a pair");
                (s.bonds[h1].g_node, s.bonds[h2].g_node)
            };
            for &x in &hes {
                let (a, b) = ends(self, x);
                for end in [a, b] {
                    if !flagged.contains(&end) {
                        self.flag_identical_lines(end, &mut flagged);
                        self.set_depth(end, d, None, None, level + 1);
                    }
                }
            }
            for &x in &hes {
                let (a, b) = ends(self, x);
                self.set_point_depths(a, &flagged, level);
                self.set_point_depths(b, &flagged, level);
            }
        }
    }

    /// `set_point_depths(g, flag)` (0x42dea0). O(b²) in the COINCIDENT bonds of `g` and of its points, plus the calls
    /// of `set_depth`.
    ///
    /// Only for a line `g` with the flag. For each bond of the stack of its active COINCIDENT bonds
    /// (`store_all_active(6)`, from index 0) to a point P: the first bond of the stack of the active COINCIDENT bonds
    /// of P (from index 0) to a line M with the flag, with an identity class (+144) of `g` that is 0 or less or not
    /// the class of M, and with the depths (+272) of `g` and M not both negative. Then m is the depth of M if it is
    /// less than the depth of `g` or the depth of `g` is negative, else the depth of `g`. If m − 1 is 0 or more and
    /// less than the depth of P, P gets `set_depth(m − 1, null, null)` (slot 109). The compares are signed.
    fn set_point_depths(&mut self, g: Id<GNode>, flagged: &HashSet<Id<GNode>>, level: u32) {
        if !flagged.contains(&g) || self.geometry(g).kind != GeometryKind::LINE {
            return;
        }
        for h in self.active_coincident_bonds(g) {
            let point = self.partner(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let class = self.g_nodes[g].identity_class;
            let found = self.active_coincident_bonds(point).into_iter().find_map(|k| {
                let m = self.partner(k);
                let (own, other) = (self.g_nodes[g].depth, self.g_nodes[m].depth);
                let candidate = self.geometry(m).kind == GeometryKind::LINE
                    && flagged.contains(&m)
                    && (class <= 0 || class != self.g_nodes[m].identity_class)
                    && (own & other) >= 0;
                candidate.then_some((own, other))
            });
            let Some((own, other)) = found else {
                continue;
            };
            let m = if other < own || own < 0 { other } else { own };
            let next = m.wrapping_sub(1);
            if next < self.g_nodes[point].depth && next >= 0 {
                self.set_depth(point, next, None, None, level + 1);
            }
        }
    }

    /// The key +264 of `g` after the measure `m` of `set_depth` (0x431690, the decompiled lines 80 and 82): m, or the
    /// key of the node if the measure fails with no write (`None`, the `failed` flag of `DCM2_gm_near_point` with an
    /// ellipse). The key keeps the value of the last `set_depth`, defined state of the node that `initialise`
    /// (0x5fa9b0) and the constructor set to 0. Then [`Self::best_depth_index`] of `rc`, if there is one. O(1), or as
    /// [`Self::best_depth_index`].
    fn set_measured_depth_key(&mut self, g: Id<GNode>, m: Option<f64>, rc: Option<&RigidCollection>) {
        let key = m.unwrap_or(self.g_nodes[g].heap_key);
        self.g_nodes[g].heap_key = rc.map_or(key, |rc| self.best_depth_index(rc, g, key));
    }

    /// The key of a node: `DCM2_dm_measured_value(0, &m, origin, node)` (0x38aaa0) in the present view. A false result
    /// of two lines that are not parallel writes 0.0. A circle measures from its centre (slot 169, `value(true)`), as a
    /// point does. A spline end uses `System::spline_measured_distance` of the module `spline_measure`, and an ellipse
    /// end [`Self::ellipse_depth_distance`]. `None` if the measure fails with no write of m (the `failed` flag of
    /// `DCM2_gm_near_point` with an ellipse). O(1), and O(k) for the projection onto an ellipse.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, a circle, an ellipse, or a spline (task K.5), and for the panics of
    /// [`Self::ellipse_depth_distance`].
    pub(crate) fn depth_distance(&self, origin: Id<GNode>, g: Id<GNode>) -> Option<f64> {
        if let Some(m) = self.curve_depth_distance(origin, g) {
            return Some(m);
        }
        if [origin, g]
            .iter()
            .any(|&x| self.geometry(x).kind == GeometryKind::SPLINE)
        {
            return Some(self.spline_measured_distance(origin, g));
        }
        if [origin, g]
            .iter()
            .any(|&x| self.geometry(x).kind == GeometryKind::ELLIPSE)
        {
            return self.ellipse_depth_distance(origin, g);
        }
        let value = |g: Id<GNode>| -> GeometryValue {
            let kind = self.geometry(g).kind;
            if kind == GeometryKind::CIRCLE {
                let view = self.bond_globals().view;
                let circle = self.bond_geometry(g);
                return GeometryValue::Circle {
                    centre: circle.value(&view),
                    radius: circle.radius(&view),
                };
            }
            assert!(
                kind == GeometryKind::POINT || kind == GeometryKind::LINE,
                "the depth key (set_depth, 0x431690) of the geometry type {} comes with task K.5",
                kind.0
            );
            self.quiet_view_value(g)
        };
        let angular = self.globals.resolutions.angular;
        self.measured_value_reads(ConstraintKind::DISTANCE, origin, g);
        Some(dm_measured_value(ConstraintKind::DISTANCE, &value(origin), &value(g), angular).unwrap_or(0.0))
    }

    /// The paths of `DCM2_dm_measured_value(DISTANCE, &m, origin, g)` (0x38aaa0) for an offset curve (the type bits
    /// 0xF0000) and for the types 4 to 6 (a parametric curve, a spline, and a conic). `None` for each other pair, and
    /// for a pair of the aliases (0, 0), (1, 0), and (0, 1), which the function measures before these paths. O(1),
    /// plus the evaluator of a parametric curve.
    ///
    /// 1. With an offset curve: if slot 114 (`offset_base`: the base curve +392 of an offset curve, else the geometry
    ///    itself) gives the same geometry for the two ends, m = |d(origin) − d(g)|, with d slot 129
    ///    (`offset_distance(true)`, 0.0 for a geometry that is not an offset curve).
    /// 2. Else (`LABEL_18`), in a `DCM2_disable_parametric_extensions` of each end: m = |value(g) − value(origin)|,
    ///    with value slot 169 (`value(true)`), g first. The value of an offset curve is the value of its base curve
    ///    (`DCM2_orig_offset_curve::value`, 0x5d7a80). A spline keeps the path of `System::spline_measured_distance`
    ///    of the module `spline_measure`, which reads the same values.
    ///
    /// # Panics
    ///
    /// For an offset curve whose base is not an ellipse (the value of its base, task B.3), and for the panics of the
    /// values.
    fn curve_depth_distance(&self, origin: Id<GNode>, g: Id<GNode>) -> Option<f64> {
        let kinds = [origin, g].map(|x| self.geometry(x).kind);
        let aliases = kinds.map(|k| k.class_alias().0);
        if matches!(aliases, [0, 0] | [1, 0] | [0, 1])
            || aliases.iter().any(|&a| matches!(a, 10 | 16 | 17))
            || kinds.contains(&GeometryKind::SPLINE)
        {
            return None;
        }
        let offset = |k: GeometryKind| k.type_bit() & 0xF_0000 != 0;
        let parametric = |k: GeometryKind| matches!(k.0, 4..=6);
        if !kinds.iter().any(|&k| offset(k) || parametric(k)) {
            return None;
        }
        let view = self.bond_globals().view;
        if kinds.iter().any(|&k| offset(k)) {
            let base = |x: Id<GNode>| {
                self.geometry(x)
                    .offset
                    .as_deref()
                    .map_or(self.g_nodes[x].geometry, |o| o.base)
            };
            if base(origin) == base(g) {
                let distance = |x: Id<GNode>| {
                    if offset(self.geometry(x).kind) {
                        self.bond_geometry(x).offset_distance(&view, true)
                    } else {
                        0.0
                    }
                };
                return Some((distance(origin) - distance(g)).abs());
            }
        }
        let value = |x: Id<GNode>| {
            let geometry = self.bond_geometry(x);
            if !offset(geometry.kind) {
                return geometry.value(&view);
            }
            assert!(
                geometry.kind == GeometryKind::OFFSET_ELLIPSE,
                "the value (slot 169) of the offset curve of the type {} in the depth key (set_depth, 0x431690) comes \
                 with task B.3",
                geometry.kind.0
            );
            geometry.offset_base().value(&view)
        };
        let b = value(g);
        Some((b - value(origin)).length())
    }

    /// `DCM2_dm_measured_value(DISTANCE, &m, origin, g)` (0x38aaa0) with an ellipse. O(k) in the iterations of the
    /// projection.
    ///
    /// The alias (slot 3) of an ellipse is 3, and an ellipse has no offset type bit (0xF0000) and is not of the types 4
    /// to 6. Thus the function calls `DCM2_gm_near_point(&q, g, origin, &failed)` (0x5ccef0). With a point `origin`,
    /// the case 0 gives p = `value(true)` of the point and q = `DCM2_gm_projected_point(p, g, null)` (0x5c4bb0), that
    /// is `DCM2_ellipse_projected_point` (0x445500, [`ellipse_projected_point_of`]), with `failed` false. The result is
    /// m = |q − p| (`D3U_vec2::length`).
    ///
    /// With a line `origin`, the case 1 calls `line_near_point` (0x5cdba0), which calls `DCM2_gm_near_point` again with
    /// the line first. Its case 3 makes the help points of the two geometries (`DCM2_help_point(g, false)`, 0x61c740)
    /// and calls `DCM2_ellipse_near_point(ellipse, line, …)` (0x446980). Its case 1:
    ///
    /// 1. d = `line_direction(true, true)` (slot 52), then b = `line_base_point(true)` (slot 51).
    /// 2. t = `DCM2_ellipse_estimate_line(ellipse, b, d)` (0x443560), that is [`ellipse_parameter_line`] for an
    ///    ellipse with no extension.
    /// 3. The help parameter of the ellipse gets `new_parameter(t)` (slot 8), and the help vector of the line gets
    ///    `DCM2_gm_projected_point` of P (the vector of the help parameter, slot 3 with `true`) onto the line.
    ///
    /// The result is 1, thus m = |q − P| with q the vector of the help vector (slot 3 with `true`).
    ///
    /// An ellipse `origin` with a point `g` takes [`Self::point_ellipse_origin_distance`]. An ellipse `origin` with a
    /// line `g` takes the case 3 of `DCM2_gm_near_point` directly, which the line `origin` reaches through
    /// `line_near_point`: the same steps with the two ends in the other sequence. m is the length of the opposite
    /// vector, which has the same bits. A circle and an ellipse, and two ellipses, take
    /// [`Self::curve_ellipse_distance`].
    ///
    /// # Panics
    ///
    /// For an `origin` that is not a point, a line, a circle, or an ellipse, and for a `g` that is not an ellipse
    /// (task K.5).
    fn ellipse_depth_distance(&self, origin: Id<GNode>, g: Id<GNode>) -> Option<f64> {
        let (origin_kind, kind) = (self.geometry(origin).kind, self.geometry(g).kind);
        if origin_kind == GeometryKind::ELLIPSE && kind == GeometryKind::POINT {
            return self.point_ellipse_origin_distance(origin, g);
        }
        let circle = |k: GeometryKind| matches!(k, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
        let curve = |k: GeometryKind| circle(k) || k == GeometryKind::ELLIPSE;
        if curve(origin_kind) && curve(kind) {
            return self.curve_ellipse_distance(origin, g);
        }
        let (origin, g, origin_kind, kind) = if origin_kind == GeometryKind::ELLIPSE && kind == GeometryKind::LINE {
            (g, origin, kind, origin_kind)
        } else {
            (origin, g, origin_kind, kind)
        };
        assert!(
            matches!(origin_kind, GeometryKind::POINT | GeometryKind::LINE) && kind == GeometryKind::ELLIPSE,
            "the depth key (set_depth, 0x431690) of the origin type {} and the geometry type {} with an ellipse \
             (DCM2_gm_near_point, 0x5ccef0) comes with task K.5",
            origin_kind.0,
            kind.0
        );
        let globals = self.bond_globals();
        let ctx = &globals.view;
        let (start, ellipse) = (self.bond_geometry(origin), self.bond_geometry(g));
        if origin_kind == GeometryKind::POINT {
            let p = start.value(ctx);
            let (q, _) = ellipse_projected_point_of(p, &ellipse, &globals);
            return Some((q - p).length());
        }
        let d = start.line_direction(ctx, true, true);
        let base = start.line_base_point(ctx);
        let t = ellipse_parameter_line(base, d, &ellipse, ctx);
        let mut help = HelpParameter::new(false);
        help.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
        let on_ellipse = help_parameter_point(&ellipse, &help, ctx);
        let mut vector = HelpVector::default();
        vector.new_vector(super::compute::ln_projected_point(on_ellipse, &start, ctx));
        Some((vector.vector(ctx.state, true) - on_ellipse).length())
    }

    /// `DCM2_dm_measured_value(DISTANCE, &m, origin, g)` (0x38aaa0) of a circle and an ellipse, or of two ellipses.
    /// O(k) in the iterations of the projections or of the solve.
    ///
    /// `DCM2_gm_near_point(&q, &p, g, origin, &failed)` (0x5ccef0) of a circle `origin` calls `circle_near_point`
    /// (0x5cdca0), which calls `DCM2_gm_near_point` again with the ellipse `g` as the third argument. Thus each pair
    /// takes the case 3: the help points of the two geometries, and `DCM2_ellipse_near_point(e, x, he, hx, null)`
    /// (0x446980) with the ellipse e first, or with the ellipse `origin` first for two ellipses.
    /// [`ellipse_circle_near_point`] is its case 2, and [`ellipses_near_point`] its case 3. The result 0 sets
    /// `failed`: `DCM2_dm_measured_value` gives `false` and does not write m, thus `None`. Else m = |p − q|, with the
    /// vectors of the two help points (slot 3 with `true`). The two sequences give opposite vectors with the same
    /// length bits.
    ///
    /// # Panics
    ///
    /// For the panics of [`ellipse_circle_near_point`] and [`ellipses_near_point`].
    fn curve_ellipse_distance(&self, origin: Id<GNode>, g: Id<GNode>) -> Option<f64> {
        let globals = self.bond_globals();
        let ctx = &globals.view;
        let (a, b) = (self.bond_geometry(origin), self.bond_geometry(g));
        let mut he = HelpParameter::new(false);
        if a.kind == GeometryKind::ELLIPSE && b.kind == GeometryKind::ELLIPSE {
            let mut hg = HelpParameter::new(false);
            if ellipses_near_point(&a, &b, &mut he, &mut hg, &globals) == 0 {
                return None;
            }
            return Some((help_parameter_point(&b, &hg, ctx) - help_parameter_point(&a, &he, ctx)).length());
        }
        let (ellipse, circle) = if a.kind == GeometryKind::ELLIPSE {
            (a, b)
        } else {
            (b, a)
        };
        let mut hc = HelpVector::default();
        if ellipse_circle_near_point(&ellipse, &circle, &mut he, &mut hc, &globals) == 0 {
            return None;
        }
        Some((hc.vector(ctx.state, true) - help_parameter_point(&ellipse, &he, ctx)).length())
    }

    /// `DCM2_dm_measured_value(DISTANCE, &m, origin, g)` (0x38aaa0) with an ellipse `origin` and a point `g`. O(k)
    /// in the iterations of the projection.
    ///
    /// `DCM2_gm_near_point(&q, &p, g, origin, &failed)` (0x5ccef0) takes its case 3 (the type of `origin`): the help
    /// points of the ellipse and of the point (`DCM2_help_point(x, false)`, 0x61c740), then
    /// `DCM2_ellipse_near_point(ellipse, point, …)` (0x446980). Its case 0 reads p = `value(true)` of the point, and
    /// [`ellipse_near_projected_point`] gives t and the status. A status that is not 0 gives the help parameter of the
    /// ellipse `new_parameter(t)` (slot 8) and the help vector of the point `new_vector(p)` (slot 7). Then m = |p′ −
    /// q|, with p′ the vector of the help vector and q the vector of the help parameter (slot 3 with `true`).
    ///
    /// The status 0 sets `failed`: `DCM2_dm_measured_value` gives `false` and does not write m, thus `None`, and
    /// `set_depth` keeps the key of the node.
    fn point_ellipse_origin_distance(&self, origin: Id<GNode>, g: Id<GNode>) -> Option<f64> {
        let globals = self.bond_globals();
        let ctx = &globals.view;
        let (ellipse, point) = (self.bond_geometry(origin), self.bond_geometry(g));
        let p = point.value(ctx);
        let (t, status) = ellipse_near_projected_point(p, &ellipse, &globals);
        if status == 0 {
            return None;
        }
        let mut help = HelpParameter::new(false);
        help.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
        let q = help_parameter_point(&ellipse, &help, ctx);
        let mut vector = HelpVector::default();
        vector.new_vector(p);
        Some((vector.vector(ctx.state, true) - q).length())
    }

    /// `DCM2_d_node::equivalence()` (0x405fd0). O(1).
    ///
    /// The type t of the geometry of the first bond selects the test. For a point, a line, or a circle (0, 1, 2, and
    /// 12): a PARALLEL (4) and a CONCENTRIC (2) give `true`, a COINCIDENT (6) gives bit 0 of +296, and each other type
    /// gives `false`. For t of 3 thru 6 and 18 thru 21: bit 2 of +296. Each other t gives `false`.
    #[must_use]
    pub fn equivalence(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let t = self.geometry(self.bonds[node.bonds[0]].g_node).kind.0;
        match t {
            0..=2 | 12 => match node.kind.0 {
                4 | 2 => true,
                6 => node.flags & 1 != 0,
                _ => false,
            },
            3..=6 | 18..=21 => node.flags & 4 != 0,
            _ => false,
        }
    }

    /// `DCM2_d_node::non_rigid_bond()` (0x40b3b0) with the manager globals byte +19 clear. O(1).
    ///
    /// An internal d node of an equal derivative (slot 6 of the handler +288, [`Self::an_internal_equal_derivative`])
    /// tests its type: the types 49 and 53 give `true` if the bit 5 of +296 is clear, the types 51, 52, and 54 give
    /// `true`, and each other type gives `false`. Each other d node gives `true` for the types 12, 25, 44, 45, and 75.
    ///
    /// Measured with `gdb` in the wide model 14850: the d node of the type 49 between a line and the equal size of an
    /// EQUAL_DIRECTION on a spline gives 0 in `DCM2_two_point_data::d_hit` (0x26a8b0), thus the walk of a split
    /// marker does not go to the line.
    ///
    /// With the manager globals byte +19 ("use best code", the localised modes), the loop of
    /// `correct_non_rigid_bond` (0x40b500) takes the place of these tests: an internal d node of an equal derivative
    /// gives `DCM2_equal_derivative_handler::correct_non_rigid_bond` (0x470210), `true` for the types 51 and 52 of its
    /// d node (the d node of its hes node, slot 65 `actual_d_node`). Else the types 12, 17, and the bits of
    /// 0x10D040F7E3010001 from the type 20 (20, 36, 44, 45, 49 thru 54, 56 thru 59, 66, 72, 74, 75, and 80) give `true`.
    /// A PARAMETER_VALUE (46) continues with the d node of the bond (+112) of the p node of its first bond
    /// (`DCM2_g_node::parameter_node`). Each other type gives `false`.
    ///
    /// # Panics
    ///
    /// For a PARAMETER_VALUE with no p node on its first bond (the original reads null).
    pub(crate) fn non_rigid_bond(&self, d: Id<DNode>) -> bool {
        if self.globals.use_best_code {
            return self.correct_non_rigid_bond(d);
        }
        let node = &self.d_nodes[d];
        let kind = node.kind.0;
        if self.an_internal_equal_derivative(d) {
            return match kind {
                49 | 53 => (node.flags >> 5) & 1 == 0,
                51 | 52 | 54 => true,
                _ => false,
            };
        }
        (12..=75).contains(&kind) && (0x8000_0003_0000_2001_u64 >> (kind - 12)) & 1 != 0
    }

    /// The loop of `DCM2_d_node::correct_non_rigid_bond()` (0x40b500, also inline in 0x40b3b0): refer to
    /// [`Self::non_rigid_bond`]. O(k) in the chain of the PARAMETER_VALUE d nodes.
    fn correct_non_rigid_bond(&self, d: Id<DNode>) -> bool {
        let mut d = d;
        loop {
            let kind = self.d_nodes[d].kind.0;
            if self.an_internal_equal_derivative(d) {
                return matches!(kind, 51 | 52);
            }
            if !(0..=80).contains(&kind) {
                return false;
            }
            if kind <= 19 {
                return kind == 12 || kind == 17;
            }
            if (0x10D0_40F7_E301_0001_u64 >> (kind - 20)) & 1 != 0 {
                return true;
            }
            if kind != 46 {
                return false;
            }
            let h = self.d_nodes[d].bonds[0];
            let p = self
                .parameter_node_of_bond(self.bonds[h].g_node, h)
                .expect("a PARAMETER_VALUE in correct_non_rigid_bond (0x40b500) has a p node on its first bond");
            d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
        }
    }

    /// `true` if the dimension list or the system dimension list of the partition has an EQUAL_DISTANCE (the count at
    /// global data +60 is not 0). O(n) in the d nodes.
    fn partition_has_equal_distance(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        [q.dimensions, q.system_dimensions].into_iter().any(|l| {
            nodes_of(&self.d_nodes, &self.d_lists, l)
                .into_iter()
                .any(|d| self.d_nodes[d].kind == ConstraintKind::EQUAL_DISTANCE)
        })
    }

    /// The constructor `DCM2_rigid_collection(g)` (0x9312b0). O(b) in the bonds of `g` and its identicals.
    ///
    /// Only for a point: `store_all_active(6)` gives the active COINCIDENT bonds of the point. For each one, in the
    /// read order of the stack, the node at the other end goes into the collection if it is a line with no flag, and
    /// if `angle_to_fixed` gives a node. Then `set_flag_on_identicals` flags the line and its identicals.
    #[must_use]
    pub fn rigid_collection(&self, g: Id<GNode>) -> RigidCollection {
        let mut lines = Vec::new();
        if self.geometry(g).kind != GeometryKind::POINT {
            return RigidCollection { lines };
        }
        let mut flagged = HashSet::new();
        for h in self.active_coincident_bonds(g) {
            let line = self.partner(h);
            if self.geometry(line).kind != GeometryKind::LINE || flagged.contains(&line) {
                continue;
            }
            if self.angle_to_fixed(line).is_some() {
                lines.insert(0, line);
                self.flag_identical_lines(line, &mut flagged);
            }
        }
        RigidCollection { lines }
    }

    /// The stack of `DCM2_g_node::store_all_active(6, stack, null)` (0x5ea880), in its read order (the last push
    /// first). O(b) in the bonds of `g` and its identicals.
    fn active_coincident_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.reverse();
        stack
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, h, false)` (0x5efc50): flag the node, and through each identity
    /// d node (bit 0 of +296) of its active bonds (the first n of the list +168, with n the active count +16), the node
    /// at the other end with no flag in the same way. O(n + b).
    fn flag_identical_lines(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>) {
        if !flagged.insert(g) {
            return;
        }
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & 1 != 0 {
                self.flag_identical_lines(self.partner(h), flagged);
            }
        }
    }

    /// `DCM2_rigid_collection::best_depth_index(g, m)` (0x930e60): for a point or a circle (the types 0, 2, and 12),
    /// the minimum (`minsd`) of `m` and the distance to each line of the collection that `g` is tangent
    /// ([`Self::tangent_to`]) or coincident to. A measure with the result `false` and no write is left out. O(c·b) in
    /// the lines and the bonds of `g`.
    #[must_use]
    pub fn best_depth_index(&self, rc: &RigidCollection, g: Id<GNode>, m: f64) -> f64 {
        let kind = self.geometry(g).kind.0;
        if !matches!(kind, 0 | 2 | 12) {
            return m;
        }
        let mut best = m;
        for &line in &rc.lines {
            if (self.tangent_to(g, line) || self.coincident_to(g, line))
                && let Some(distance) = self.depth_distance(line, g)
            {
                best = super::prepare::minsd(distance, best);
            }
        }
        best
    }

    /// `DCM2_g_node::tangent_to(g, null, null)` (0x5f2d20): `true` if an active TANGENT bond of `a` goes to a node of
    /// the identity class of `g`. Refer to [`Self::tangent_bond_to`]. O(b) in the bonds of `a` and its identicals.
    #[must_use]
    pub fn tangent_to(&self, a: Id<GNode>, g: Id<GNode>) -> bool {
        self.tangent_bond_to(a, g).is_some()
    }

    /// `DCM2_g_node::tangent_to(g, &h, null)` (0x5f2d20) of `a`: the first active TANGENT bond of `a`
    /// (`store_all_active(7)`, from the top of the stack) to a node with an identity class (+144) more than 0 that is
    /// the class of `g`, or `None`. O(b) in the bonds of `a` and its identicals.
    #[must_use]
    pub fn tangent_bond_to(&self, a: Id<GNode>, g: Id<GNode>) -> Option<Id<super::nodes::Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a, ConstraintKind::TANGENT, None, &mut bonds);
        let class = self.g_nodes[g].identity_class;
        bonds.into_iter().rev().find(|&h| {
            let other = self.g_nodes[self.partner(h)].identity_class;
            other > 0 && other == class
        })
    }

    /// `DCM2_idimension_system::set_depth_numbers_from_driving()` (0x639300): the seeds of the constraints that the
    /// solve must change (notes section 119.4). O(n·b) in the constraints and the bonds of their ends, plus the calls
    /// of `set_depth` and `satisfied`.
    ///
    /// Each seed gets `set_depth(1, itself, null)` (slot 109). The steps:
    ///
    /// 1. A new flag (`DCM2_flag` of the controller at manager globals +140). Each f node of the list +208 gets the
    ///    flag on its object +56: the d node of a change of chirality (refer to the module `chirality`).
    /// 2. Each d node of the dimension list (+104) from the head: a d node with no flag that slot 107 gives
    ///    satisfied (`satisfied(1, 0, false)`, [`Self::d_node_satisfied_option`]) goes to the next one. Else
    ///    `driving_d_node_seeds`: the ends of the d node, and for a dimension the far ends of the other dimensions of
    ///    one end.
    /// 3. The f nodes lose the flag.
    /// 4. Each r node of the radius list (+160) from the head with no variable (+128): if it is not satisfied (slot
    ///    107 with the option 1), the owner of its radius bond (+120) is a seed. The loop reads the head of the list
    ///    again after each node. Slot 107 of a CURVE_LENGTH r node compares its value with the local m that the last
    ///    call of slot 107 in this loop left ([`Self::r_node_satisfied_with_residue`]). A seed between two calls can
    ///    change m: refer to `seed_writes_residue`.
    /// 5. Each e node of the equation list (+184) from the head: if it is not satisfied ([`Self::e_node_satisfied`]),
    ///    the variable of each term of its stack (+240, from index 0) is a seed.
    ///
    /// Measured with `gdb` (`cad_16866_30`, `cad_6236_30`, `cad_15026_30`): each d node (DISTANCE, CONCENTRIC) was
    /// satisfied.
    ///
    /// # Panics
    ///
    /// For the panics of slot 107 and of `set_depth`.
    pub fn set_depth_numbers_from_driving(&mut self, p: Id<Partition>) {
        let flagged: Vec<Id<DNode>> = self.partitions[p].flips.iter().map(|&f| self.f_nodes[f].d).collect();
        let list = self.partitions[p].dimensions;
        let mut next = self.d_lists[list].head();
        while let Some(d) = next {
            if flagged.contains(&d) || !self.d_node_satisfied_option(d, 1) {
                self.driving_d_node_seeds(p, d);
            }
            next = self.d_nodes[d]
                .links
                .next()
                .filter(|&x| Some(x) != self.d_lists[list].head());
        }
        if let Some(list) = self.partitions[p].radii {
            let mut next = self.r_lists[list].head();
            let mut residue = CURVE_LENGTH_MEASURE;
            while let Some(r) = next {
                let variable = self.v_variable_g(super::nodes::VNode::R(r)).is_some();
                if !variable && !self.r_node_satisfied_with_residue(r, &mut residue) {
                    let owner = self.radius_bonds[self.r_nodes[r].bond].g_node;
                    if self.seed_writes_residue(owner) {
                        residue = CURVE_LENGTH_MEASURE;
                    }
                    self.set_depth(owner, 1, Some(owner), None, 0);
                }
                next = self.r_nodes[r]
                    .links
                    .next()
                    .filter(|&x| Some(x) != self.r_lists[list].head());
            }
        }
        if let Some(list) = self.partitions[p].equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                if self.e_node_satisfied(e) {
                    continue;
                }
                for index in 0..self.e_nodes[e].terms.len() {
                    let v = self.e_nodes[e].terms[index].variable;
                    self.set_depth(v, 1, Some(v), None, 0);
                }
            }
        }
    }

    /// Return `true` if the seed `set_depth(1, g, null)` of the r node loop of
    /// [`Self::set_depth_numbers_from_driving`] writes into the local m of slot 107 (caller rsp − 0x48). O(1).
    ///
    /// Slot 107 of an r node (`DCM2_r_node::satisfied`, 0x93fc50) has m at its `[rsp+8]`, and the seed call starts
    /// from the same caller frame:
    ///
    /// - `DCM2_g_node::set_depth` (0x431690) writes the int 0x2738 (the option 10040 of its bond walk, 0x43179f) to its
    ///   `[rsp+0x4C]`, the high half of m. It does so only if the node takes the depth (the depth is −1 or more than
    ///   1) and its bond list (+168) is not empty. Then m is a subnormal `double`.
    /// - `DCM2_set_g_node::set_depth` (0x95cbd0) has a frame of 8 bytes. Each call from it pushes its return address
    ///   onto m. It calls only if the set is not fixed and takes the depth (here only with the depth −1, because the
    ///   set is the origin). Then m is a code address, also a subnormal `double`.
    ///
    /// The port takes a subnormal m as 0.0 (refer to [`super::satisfied::CURVE_LENGTH_MEASURE`]). Measured with `gdb`
    /// at 0x93fdbe in the `re_evaluate_mode` of the wide model of the seed 17077: in this loop, the MINOR_RADIUS 0.5 and
    /// then the MAJOR_RADIUS 0.9 leave m = 0.9 for the CURVE_LENGTH 0.9 of a spline, which thus is satisfied.
    fn seed_writes_residue(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        if node.app_set.is_some() {
            return node.fixed != FixedState::FIXED && node.depth == -1;
        }
        let takes = node.depth == -1 || node.depth > 1;
        takes && self.bond_lists[node.bonds].head().is_some()
    }

    /// The seeds of a d node that is not satisfied in [`Self::set_depth_numbers_from_driving`] (0x639300, LABEL_40).
    /// O(b) in the bonds of one end.
    ///
    /// A star d node (slot 324, [`Self::star_of_d`]) acts only if it is the third star d node (+544) of its star. With
    /// the counts n1, n2, and n3 of the active bonds (+16 of the list +168, 0 for a fixed node) of gact, goth, and the
    /// end of the third star d node: gact is a seed if max(n2, n3) ≤ n1, goth if max(n1, n3) ≤ n2, and the third end if
    /// max(n1, n2) ≤ n3. A node that cannot move (slot 94, [`Self::unmovable`]) is not a seed.
    ///
    /// Each other d node with the ends A (the first bond +120) and B (the pair): A is a seed if B cannot move or A has
    /// no more active bonds than B, and A can move. Then B in the same way.
    ///
    /// Then a dimension (`a_dimension`, 0xb86360): E is B, or A for a fixed B (+140 is 0). Each bond of E from the
    /// head (also the passive bonds) with a dimension d node other than `d` in the dimension list (+104) gives a seed:
    /// the node at the other end of the bond.
    fn driving_d_node_seeds(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let active = |s: &Self, g: Id<GNode>| -> i32 {
            if s.g_nodes[g].fixed == FixedState::FIXED {
                0
            } else {
                s.g_nodes[g].bond_counts.0[0]
            }
        };
        if let Some(star) = self.star_of_d(d) {
            if self.star_data_of(star).d_nodes[2] == Some(d) {
                let ends = [self.gact_node(star), self.goth_node(star), self.star_end(star, 2)];
                let [n1, n2, n3] = ends.map(|g| active(self, g));
                let seeds = [n2.max(n3) <= n1, n1.max(n3) <= n2, n1.max(n2) <= n3];
                for (g, seed) in ends.into_iter().zip(seeds) {
                    if seed && !self.unmovable(g) {
                        self.set_depth(g, 1, Some(g), None, 0);
                    }
                }
            }
        } else {
            let [h1, h2] = self.d_nodes[d].bonds;
            let (a, b) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let raw = |s: &Self, g: Id<GNode>| s.g_nodes[g].bond_counts.0[0];
            if (self.unmovable(b) || raw(self, a) <= raw(self, b)) && !self.unmovable(a) {
                self.set_depth(a, 1, Some(a), None, 0);
            }
            if (self.unmovable(a) || raw(self, b) <= raw(self, a)) && !self.unmovable(b) {
                self.set_depth(b, 1, Some(b), None, 0);
            }
        }
        if !crate::numeric::cache::a_dimension(self.d_nodes[d].kind) {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let mut end = self.bonds[h2].g_node;
        if self.g_nodes[end].fixed == FixedState::FIXED {
            end = self.bonds[h1].g_node;
        }
        let list = self.partitions[p].dimensions;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[end].bonds) {
            let other_d = self.bonds[h].d_node;
            if other_d == d
                || !crate::numeric::cache::a_dimension(self.d_nodes[other_d].kind)
                || self.d_nodes[other_d].links.list_field() != Some(list)
            {
                continue;
            }
            let far = self.partner(h);
            self.set_depth(far, 1, Some(far), None, 0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// Make a system with the shapes and the dimensions `(app, type, value, g1, g2)`. The geometry `i` has the
    /// application pointer `i + 1`. The geometries in `fixed` are fixed.
    fn model(
        shapes: &[Shape],
        dims: &[(usize, DType, f64, usize, usize)],
        fixed: &[usize],
    ) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().enumerate().map(|(i, &s)| (i + 1, s)));
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, _, g1, g2) in dims {
            s.add_d(AppPtr::from_addr(a), g[g1], g[g2]).expect("a dimension");
        }
        for &i in fixed {
            s.fix(g[i]);
        }
        (s, g)
    }

    /// The model of `c8_point_line_distance` after its first solve: the fixed point 0 at (0, 0), the point 1 at (4, 0)
    /// on the line 2 through (0, 0), and the point 3 at (2, 2) at the distance 2 from the line.
    fn point_line_distance() -> (System<TestApp>, Vec<Id<GNode>>) {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Point([4.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([2.0, 2.0]),
        ];
        let dims = [
            (10, DType::Coincident, 0.0, 0, 2),
            (11, DType::Coincident, 0.0, 1, 2),
            (12, DType::Distance, 4.0, 0, 1),
            (13, DType::Distance, 2.0, 3, 2),
        ];
        model(&shapes, &dims, &[0])
    }

    #[test]
    fn set_depth_gives_the_bond_counts_and_the_distances_from_the_dragged_point() {
        let (mut s, g) = point_line_distance();
        let rc = s.rigid_collection(g[3]);
        assert!(rc.lines.is_empty());
        assert!(s.set_depth(g[3], 1, Some(g[3]), Some(&rc), 0));
        let depths: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].depth).collect();
        // The fixed point gets no depth. The values are the measured values of the original (+272 and +264).
        assert_eq!(depths, [-1, 3, 2, 1]);
        assert_eq!(s.g_nodes[g[2]].heap_key.to_bits(), 2.0_f64.to_bits());
        assert_eq!(
            s.g_nodes[g[1]].heap_key.to_bits(),
            2.828_427_124_746_190_3_f64.to_bits()
        );
        assert_eq!(s.g_nodes[g[3]].heap_key.to_bits(), 0.0_f64.to_bits());
        // A depth only decreases: the same depth again gives `false`.
        assert!(!s.set_depth(g[1], 3, Some(g[3]), None, 0));
        assert!(s.set_depth(g[1], 2, Some(g[3]), None, 0));
        assert_eq!(s.g_nodes[g[1]].depth, 2);
    }

    /// The point 1 is at the distance 1 from the point 0, and the points 1 and 2 are the members of an internal rigid
    /// set. The bond of the point 0 goes to the graph node of the point 1 (the set), and the set gives its depth to
    /// each member. The point 2 has no bond, thus only the set gives it a depth.
    #[test]
    fn set_depth_goes_through_a_set_to_each_member() {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Point([1.0, 0.0]),
            Shape::Point([2.0, 0.0]),
        ];
        let (mut s, g) = model(&shapes, &[(10, DType::Distance, 1.0, 0, 1)], &[]);
        let p = s.partition_of(g[0]);
        let unknown = s.partitions[p].unknown;
        let set = s.new_internal_set(unknown);
        s.add_to_set(g[1], set);
        s.add_to_set(g[2], set);
        assert_eq!(s.graph_node(g[1]), set);
        assert!(s.set_depth(g[0], 1, Some(g[0]), None, 0));
        let depths: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].depth).collect();
        assert_eq!(depths, [1, 2, 2]);
        assert_eq!(s.g_nodes[set].depth, 2);
        assert_eq!(s.g_nodes[set].heap_key.to_bits(), 0.0_f64.to_bits());
        // The set has a depth that is not more than 2, thus a second walk changes nothing.
        assert!(!s.set_node_set_depth(set, 2, Some(g[0]), None, 0));
        // A fixed set takes no depth.
        s.g_nodes[set].fixed = FixedState::FIXED;
        s.g_nodes[set].depth = -1;
        assert!(!s.set_node_set_depth(set, 1, Some(g[0]), None, 0));
        assert_eq!(s.g_nodes[set].depth, -1);
    }

    #[test]
    fn set_depth_gives_the_variable_of_a_radius_the_next_depth() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Point([3.0, 0.0]));
        app.dimensions.insert(10, (DType::Radius, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=2)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let r = s.add_r(AppPtr::from_addr(10), g[0]).expect("a radius");
        // The point has no bond to the circle. It stands in for the variable (+128) of the r node, which the walk
        // of the radius bonds reaches.
        s.r_nodes[r].variable = Some(g[1]);
        assert!(s.set_depth(g[0], 1, Some(g[0]), None, 0));
        assert_eq!((s.g_nodes[g[0]].depth, s.g_nodes[g[1]].depth), (1, 2));
    }

    #[test]
    fn the_mode_0_without_a_drag_gives_the_listed_nodes_their_list_positions() {
        let (mut s, g) = point_line_distance();
        let p = s.partition_of(g[1]);
        s.partitions[p].mode = 0;
        s.partitions[p].last_command = 0;
        assert!(s.set_depths(p, &[g[3], g[1]]));
        let depths: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].depth).collect();
        // The line gets 4 from the first listed node (n + 1 = 3, then one bond), and the list positions replace the
        // depths 3 and 4 of the listed nodes.
        assert_eq!(depths, [-1, 2, 4, 1]);
    }

    #[test]
    fn equivalence_is_true_for_a_parallel_and_false_for_a_point_on_a_line() {
        let shapes = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Point([2.0, 1.0]),
        ];
        let dims = [(10, DType::Parallel, 0.0, 0, 1), (11, DType::Coincident, 0.0, 2, 1)];
        let (mut s, g) = model(&shapes, &dims, &[0]);
        // `prune_identity` (0x632cd0) gives each geometry its own identity class before `set_depths`.
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        let d: Vec<Id<DNode>> = s.d_nodes.iter().map(|(id, _)| id).collect();
        let kind_of = |k: i32| *d.iter().find(|&&x| s.d_nodes[x].kind.0 == k).expect("the d node");
        assert!(s.equivalence(kind_of(4)));
        assert!(!s.equivalence(kind_of(6)));
        // The point is on the line 1, which a PARALLEL joins to the fixed line 0. Thus the collection has the line 1,
        // and the distance from that line is 0.0, less than the key 5.0.
        let rc = s.rigid_collection(g[2]);
        assert_eq!(rc.lines, [g[1]]);
        assert_eq!(s.best_depth_index(&rc, g[2], 5.0).to_bits(), 0.0_f64.to_bits());
        assert!(s.rigid_collection(g[1]).lines.is_empty());
    }

    #[test]
    fn the_drag_gives_the_dragged_node_the_depth_1_and_keeps_the_state() {
        let (mut s, g) = point_line_distance();
        let p = s.partition_of(g[1]);
        s.partitions[p].mode = 0;
        s.partitions[p].last_command = 5;
        let state = s.globals.apply_state;
        assert!(s.set_depths(p, &[g[3]]));
        let depths: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].depth).collect();
        assert_eq!(depths, [-1, 3, 2, 1]);
        assert_eq!(
            s.g_nodes[g[1]].heap_key.to_bits(),
            2.828_427_124_746_190_3_f64.to_bits()
        );
        // The temporary view model mode of the drag ends with the old state.
        assert_eq!(s.globals.apply_state, state);
    }

    #[test]
    fn set_depth_numbers_from_driving_gives_no_seed_in_a_partition_with_no_constraint() {
        let (mut s, g) = model(&[Shape::Point([1.0, 2.0])], &[], &[]);
        let p = s.partition_of(g[0]);
        s.set_depth_numbers_from_driving(p);
        assert_eq!(s.g_nodes[g[0]].depth, -1);
    }

    #[test]
    fn partition_has_equal_distance_finds_the_equal_distance() {
        let (s, g) = point_line_distance();
        assert!(!s.partition_has_equal_distance(s.partition_of(g[0])));
        let (s, g, _, _) =
            crate::system::equal_distance::tests::model([[0.0, 0.0], [4.0, 0.0], [0.0, 1.0], [4.0, 1.0]], &[0]);
        assert!(s.partition_has_equal_distance(s.partition_of(g[0])));
    }

    #[test]
    fn set_depth_numbers_from_driving_gives_no_seed_if_each_constraint_is_satisfied() {
        let (mut s, g) = point_line_distance();
        let p = s.partition_of(g[1]);
        s.set_depth_numbers_from_driving(p);
        assert!(g.iter().all(|&x| s.g_nodes[x].depth == -1));
    }

    #[test]
    fn an_unsatisfied_distance_seeds_the_end_with_fewer_active_bonds() {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Point([4.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([2.0, 2.0]),
        ];
        let dims = [
            (10, DType::Coincident, 0.0, 0, 2),
            (11, DType::Coincident, 0.0, 1, 2),
            (12, DType::Distance, 4.0, 0, 1),
            (13, DType::Distance, 3.0, 3, 2),
        ];
        let (mut s, g) = model(&shapes, &dims, &[0]);
        let p = s.partition_of(g[1]);
        s.set_depth_numbers_from_driving(p);
        // The point 3 has one active bond and the line three: the point is the seed, and the walk of `set_depth`
        // from it gives the other depths. The line has no other dimension, thus no far end is a seed.
        let depths: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].depth).collect();
        assert_eq!(depths, [-1, 3, 2, 1]);
    }

    /// The circle 1 at (2, 3) with the radius 1 is tangent to the line 0 through (0, 0) with the direction (1, 0).
    #[test]
    fn a_circle_tangent_to_a_line_of_the_collection_gets_the_distance_of_its_centre() {
        let (mut s, g) = model(
            &[Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Circle([2.0, 3.0], 1.0)],
            &[(3, DType::Tangent, 0.0, 0, 1)],
            &[],
        );
        let rc = RigidCollection { lines: vec![g[0]] };
        // With the identity classes 0, `tangent_to` is false and the key does not change.
        assert!(!s.tangent_to(g[1], g[0]));
        assert_eq!(s.best_depth_index(&rc, g[1], 5.0), 5.0);
        s.g_nodes[g[0]].identity_class = 2;
        assert!(s.tangent_to(g[1], g[0]) && !s.tangent_to(g[0], g[1]));
        // The key is the distance of the centre from the line (3), and a smaller key stays.
        assert_eq!(s.best_depth_index(&rc, g[1], 5.0), 3.0);
        assert_eq!(s.best_depth_index(&rc, g[1], 2.0), 2.0);
        assert_eq!(s.depth_distance(g[1], g[0]), Some(3.0));
    }

    /// A measure that fails with no write (`DCM2_dm_measured_value`, 0x38aaa0, after the `failed` flag of
    /// `DCM2_gm_near_point`) keeps the key +264 of the node, and a measure replaces it. The rigid collection then
    /// takes the smaller distance to its tangent line in each case.
    #[test]
    fn a_failed_depth_measure_keeps_the_key_of_the_node() {
        let (mut s, g) = model(
            &[Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Circle([2.0, 3.0], 1.0)],
            &[(3, DType::Tangent, 0.0, 0, 1)],
            &[],
        );
        s.g_nodes[g[1]].heap_key = 7.5;
        s.set_measured_depth_key(g[1], None, None);
        assert_eq!(s.g_nodes[g[1]].heap_key, 7.5);
        s.set_measured_depth_key(g[1], Some(4.0), None);
        assert_eq!(s.g_nodes[g[1]].heap_key, 4.0);
        s.g_nodes[g[0]].identity_class = 2;
        let rc = RigidCollection { lines: vec![g[0]] };
        s.set_measured_depth_key(g[1], None, Some(&rc));
        assert_eq!(s.g_nodes[g[1]].heap_key, 3.0);
    }

    /// The point 1 is on the line 0 and on the line 2. `set_point_depths` of a flagged line gives the point the
    /// smaller depth of the two lines minus 1, if that is less than the depth of the point.
    #[test]
    fn set_point_depths_gives_a_point_on_flagged_lines_a_smaller_depth() {
        let (mut s, g) = model(
            &[
                Shape::Line([0.0, 0.0], [1.0, 0.0]),
                Shape::Point([2.0, 0.0]),
                Shape::Line([2.0, 0.0], [0.0, 1.0]),
            ],
            &[(4, DType::Coincident, 0.0, 1, 0), (5, DType::Coincident, 0.0, 1, 2)],
            &[],
        );
        for (x, depth) in [(0, 3), (1, 5), (2, 4)] {
            s.g_nodes[g[x]].depth = depth;
        }
        // A line with no flag does nothing.
        s.set_point_depths(g[0], &HashSet::new(), 0);
        assert_eq!(s.g_nodes[g[1]].depth, 5);
        // The first COINCIDENT of the point in the read order (the last push) goes to the line 2 (depth 4). The depth
        // of the line 0 (3) is less, thus m = 3 and the point gets 2.
        let flagged: HashSet<_> = [g[0], g[2]].into_iter().collect();
        s.set_point_depths(g[0], &flagged, 0);
        assert_eq!(s.g_nodes[g[1]].depth, 2);
        // A depth that is not less does not change.
        s.set_point_depths(g[2], &flagged, 0);
        assert_eq!(s.g_nodes[g[1]].depth, 2);
    }
}
