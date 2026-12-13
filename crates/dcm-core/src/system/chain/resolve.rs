//! The resolve of a chain g node: the resolvable test (slot 165, 0x2d8ec0), the level (slot 178, 0x2d73c0), the s
//! index (slot 182, 0x2d71c0), and the resolve (slot 174, 0x2d9940).
//!
//! A member of a set asks its set (`DCM2_g_node::my_set`, `graph_node`) in the resolvable test, in `has_resolvable`,
//! in `should_be_computed`, and in the resolve of the ends. The slice has no drag of a chain end. The functions panic
//! with a name for a drag.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::ChainData;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Links, NodeList, move_to_list};
use crate::resolve::s_index::SIndex;
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The status 11 (`RESOLVED`) of a node.
const RESOLVED: i32 = 11;
/// Bit 3 of the flag word +492: `global_fixed_state` (0x5e6490) gives 2 with it.
const GLOBALLY_FREE: u32 = 8;

impl<F: Application> System<F> {
    /// The chain data of a chain g node.
    ///
    /// # Panics
    ///
    /// If `chain` is not a chain g node.
    #[must_use]
    pub fn chain_data(&self, chain: Id<GNode>) -> &ChainData {
        self.g_nodes[chain]
            .chain
            .as_deref()
            .expect("a chain g node has chain data")
    }

    /// `DCM2_g_node::global_fixed_state()` (0x5e6490): 2 if bit 3 of +492 is set, else the fixed state (+140). O(1).
    ///
    /// For a member of a set (`my_set`, slots 80 and 56 of the list), the result depends on the fixed state s of the
    /// set: a fixed member gives 0, and a free member gives s. A frozen member gives 0 if bit 31 of its flag word
    /// +488 is set, else 1 if s is not 2, else 2.
    pub(crate) fn global_fixed_state(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        let own = if node.flags_492 & GLOBALLY_FREE != 0 {
            2
        } else {
            node.fixed.0
        };
        let Some(set) = self.my_set(g) else {
            return own;
        };
        let set_state = self.g_nodes[set].fixed.0;
        match node.fixed.0 {
            1 if node.flags & 0x8000_0000 != 0 => 0,
            1 if set_state != 2 => 1,
            1 | 2 => set_state,
            other => 2 * i32::from(other != 0),
        }
    }

    /// `DCM2_g_node::being_dragged_directly(g, 0)` for the chain functions. O(1).
    fn chain_end_dragged(&self, g: Id<GNode>) -> bool {
        self.being_dragged_directly(g, false)
    }

    /// The static `freedoms_removed(end, neighbour)` (0x2d69c0): the sum of `n_constraints` (slot 64, the rows +248)
    /// of the d nodes of the active bonds of `end` (`store_all_active`, from the top) whose other node is not
    /// `neighbour`. O(b).
    fn chain_freedoms_removed(&self, end: Id<GNode>, neighbour: Id<GNode>) -> i32 {
        let mut bonds = Vec::new();
        self.store_active_bonds(end, None, &mut bonds);
        bonds
            .into_iter()
            .rev()
            .filter(|&h| self.other_node(h) != neighbour)
            .map(|h| self.d_rows(self.bonds[h].d_node))
            .sum()
    }

    /// The test of an end in `resolvable` and `mark_resolved`: the global fixed state is 2, the end is not dragged,
    /// and it has exactly one active bond (+168, its +16). O(1).
    fn free_chain_end(&self, end: Id<GNode>) -> bool {
        self.global_fixed_state(end) == 2 && !self.chain_end_dragged(end) && self.g_nodes[end].bond_counts.0[0] == 1
    }

    /// `DCM2_chain_g_node::resolvable(alt, stack, want, stack)` (slot 165, 0x2d8ec0). The result is 4 or 0. O(n·b) in
    /// the members and their bonds.
    ///
    /// 1. Each active bond of each inner member (`store_all_active`) must go to a node with an identity class (+144)
    ///    more than 0 that is the class of the member before or after. Then an identical of the member
    ///    (`push_identicals`, 0x5ef0b0) in a set (`my_set`) gives 0.
    /// 2. If one end is a free end (free, not dragged, with one active bond), the result is 4.
    /// 3. Else the result is 0 if a different bond of an end goes to a node that is resolvable (`has_resolvable`),
    ///    or if an end has a chain of a larger depth that is not resolved (`unresolved_chain`).
    /// 4. The drag tests, if not both ends are dragged directly: a first end with no drag partner that is dragged
    ///    gives 4 if the last end is not fixed (+140) and `freedoms_removed` (0x2d69c0) of the last end (without
    ///    the member before it) is 1 or less, else 0. Else a last end with no drag partner that is dragged gives 0 if
    ///    the same count of the first end is more than 1 or the first end is fixed. Else 4.
    pub fn chain_resolvable(&mut self, chain: Id<GNode>) -> i32 {
        let members = self.chain_data(chain).members.clone();
        let n = members.len();
        if n == 0 {
            return 4;
        }
        for i in 1..n.saturating_sub(1) {
            let mut bonds = Vec::new();
            self.store_active_bonds(members[i], None, &mut bonds);
            let (before, after) = (
                self.g_nodes[members[i - 1]].identity_class,
                self.g_nodes[members[i + 1]].identity_class,
            );
            for h in bonds.into_iter().rev() {
                let class = self.g_nodes[self.other_node(h)].identity_class;
                if class <= 0 || (before != class && class != after) {
                    return 0;
                }
            }
            // `DCM2_g_node::push_identicals` (0x5ef0b0) of the member: an identical in a set (`my_set`) gives 0.
            let mut identicals = std::collections::HashSet::new();
            self.push_identicals(members[i], &mut identicals);
            if identicals.iter().any(|&x| self.my_set(x).is_some()) {
                return 0;
            }
        }
        let (first, last) = (members[0], members[n - 1]);
        if self.free_chain_end(first) || self.free_chain_end(last) {
            return 4;
        }
        if self.chain_has_resolvable(first, members[1]) || self.chain_has_resolvable(last, members[n - 2]) {
            return 0;
        }
        if self.unresolved_chain(first, chain) || self.unresolved_chain(last, chain) {
            return 0;
        }
        // `drag_partner` and `being_dragged_directly` of the two ends (decompiled lines 130 to 148).
        let (p1, p2) = (self.drag_partner(first), self.drag_partner(last));
        let (d1, d2) = (self.chain_end_dragged(first), self.chain_end_dragged(last));
        if !(d1 && d2) {
            if p1.is_none() && d1 {
                return if self.chain_freedoms_removed(last, members[n - 2]) <= 1 {
                    4 * i32::from(self.g_nodes[last].fixed.0 != 0)
                } else {
                    0
                };
            }
            if p2.is_none()
                && d2
                && (self.chain_freedoms_removed(first, members[1]) > 1 || self.g_nodes[first].fixed.0 == 0)
            {
                return 0;
            }
        }
        4
    }

    /// `has_resolvable(end, neighbour)` (0x2d65e0): `true` if an active bond of `end` (`store_all_active`, from the
    /// top of the stack) goes to a node other than `neighbour` that is resolvable (slot 165 gives 4). A set member
    /// asks its set. O(b) resolvable tests.
    pub(super) fn chain_has_resolvable(&mut self, end: Id<GNode>, neighbour: Id<GNode>) -> bool {
        let mut bonds = Vec::new();
        self.store_active_bonds(end, None, &mut bonds);
        while let Some(h) = bonds.pop() {
            let other = self.other_node(h);
            // A member of a set asks its set (`my_set`).
            if other != neighbour && self.resolvable_code(self.my_set(other).unwrap_or(other)) == 4 {
                return true;
            }
        }
        false
    }

    /// `unresolved_chain(end, chain)` (0x2d6720): `true` if a different chain of `end`, or of a point at the other
    /// end of an active DISTANCE bond with no variable (d +128), is not resolved and has a depth more than the depth
    /// of `chain`. O(b·c) in the bonds and the chains.
    pub(super) fn unresolved_chain(&self, end: Id<GNode>, chain: Id<GNode>) -> bool {
        let depth = self.g_nodes[chain].depth;
        // `DCM2_s_node::status` is the internal status of the state, which `set_status(11)` writes.
        let deeper = |s: &Self, c: Id<GNode>| c != chain && s.g_status(c) != RESOLVED && depth < s.g_nodes[c].depth;
        if self.g_nodes[end].chains.iter().any(|&c| deeper(self, c)) {
            return true;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(end, ConstraintKind::DISTANCE, None, &mut bonds);
        bonds.into_iter().rev().any(|h| {
            let other = self.other_node(h);
            self.geometry(other).kind == GeometryKind::POINT
                && self.g_nodes[other].chains.iter().any(|&c| deeper(self, c))
        })
    }

    /// `DCM2_chain_g_node::mark_resolved(alt, want, prune)` (slot 178, 0x2d73c0): the level. With no member, 4.
    /// Else 4 if the first or the last end is a free end (free, not dragged, with one active bond), else 2. The
    /// level is 0 if the resolvable test gives 0. O(n·b), as [`Self::chain_resolvable`].
    pub fn chain_mark_resolved(&mut self, chain: Id<GNode>) -> i32 {
        let members = &self.chain_data(chain).members;
        let Some((&first, &last)) = members.first().zip(members.last()) else {
            return 4;
        };
        let level = if self.free_chain_end(first) || self.free_chain_end(last) {
            4
        } else {
            2
        };
        if self.chain_resolvable(chain) != 0 { level } else { 0 }
    }

    /// `DCM2_chain_g_node::calculate_s_index()` (slot 182, 0x2d71c0): `define_from_single_double` of the sum of the
    /// absolute values of the d nodes of the chain, from the first d node. O(n).
    #[must_use]
    pub fn chain_s_index(&self, chain: Id<GNode>) -> SIndex {
        let mut sum = 0.0;
        for &d in &self.chain_data(chain).d_nodes {
            sum += self.d_nodes[d].data.value().abs();
        }
        let mut s = SIndex {
            value: 0.0,
            case: self.g_nodes[chain].s_index_case,
        };
        s.define_from_single_double(sum);
        s
    }

    /// `DCM2_chain_g_node::resolve(R, U, D)` (slot 174, 0x2d9940). The result is `true` if the chain resolves. R is
    /// the resolved list, U is `unknown`, and D is `system_dimension_list` (+144). O(n·b) in the members.
    ///
    /// 1. The resolvable test must give 4. The chain gets the root number 0 and `resolve_common` (0x902ef0): the
    ///    head of R, the next sequence number (+2524), and the status 11.
    /// 2. [`Self::resolve_chain_members`]: the inner members resolve.
    /// 3. `should_be_computed(first, last)` (0x2d6ad0), and if it is `false`, `should_be_computed(last, first)`.
    /// 4. [`Self::make_chain_d_node`]: the internal d node between the ends.
    /// 5. [`Self::resolve_chain_variable`]: the `DCM2_variable_g_node` of the internal d node.
    /// 6. [`Self::resolve_chain_end`] on the first end, then on the last end.
    /// 7. `make_passive` (0x4077b0) of the internal d node.
    pub fn chain_resolve(&mut self, p: Id<Partition>, chain: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        if self.chain_resolvable(chain) != 4 {
            return false;
        }
        self.g_nodes[chain].root_number = 0;
        self.chain_resolve_common(p, chain);
        let members = self.chain_data(chain).members.clone();
        let Some((&first, &last)) = members.first().zip(members.last()) else {
            return true;
        };
        self.resolve_chain_members(p, chain, unknown);
        let first_computed = self.should_be_computed(first, last);
        let last_computed = !first_computed && self.should_be_computed(last, first);
        let d = self.make_chain_d_node(p, chain);
        self.resolve_chain_variable(p, chain, d, unknown);
        self.resolve_chain_end(p, chain, 0, first_computed, unknown);
        self.resolve_chain_end(p, chain, 1, last_computed, unknown);
        self.make_passive(d);
        true
    }

    /// The variable g node of `resolve` (0x2d9940, decompiled lines 145 to 180). O(b) in the bonds of the ends.
    ///
    /// 1. [`Self::new_variable_g_node`] for `d` at the head of the resolved list R (the constructor gets R), and
    ///    +568 of the chain. Then [`Self::variable_initialise_value`] again.
    /// 2. The identity class (+144) of the variable is the counter +2508 of the partition after its increment.
    /// 3. Slot 174 of the variable ([`Self::variable_resolve`]), then the root −1, the chain as its computing
    ///    object, and the masks 0x6000 of +488.
    pub fn resolve_chain_variable(
        &mut self,
        p: Id<Partition>,
        chain: Id<GNode>,
        d: Id<DNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let resolved = self.partitions[p].resolved;
        let v = self.new_variable_g_node(d, resolved);
        self.chain_data_mut(chain).variable = Some(v);
        self.variable_initialise_value(v);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        self.g_nodes[v].identity_class = plan.identity_count;
        self.variable_resolve(p, v, unknown);
        let node = &mut self.g_nodes[v];
        node.root_number = -1;
        node.computing_object = Some(chain);
        node.flags |= super::CHAIN_END | super::CHAIN_INNER;
        v
    }

    /// One end of `resolve` (0x2d9940, decompiled lines 181 to 225): `index` 0 is the first end (+552), and 1 is the
    /// last end (+556). O(b) in the bonds of the end.
    ///
    /// If the chain must compute the end: the root number of the chain becomes
    /// [`Self::computed_end_on_line_root`] r. Slot 174 of the graph node of the end (the set of a member). The root
    /// of the end goes to the chain if r is more than 0, else 0 goes there. Then the end gets the root −1 and the
    /// chain as its computing object. Else the graph node of the end goes to the head of U (slot 20,
    /// `move_to_list(U, null)`, also for a resolved node).
    pub fn resolve_chain_end(
        &mut self,
        p: Id<Partition>,
        chain: Id<GNode>,
        index: usize,
        computed: bool,
        unknown: Id<NodeList<GNode>>,
    ) {
        let data = self.chain_data(chain);
        let (end, other) = if index == 0 {
            (data.members[0], data.members[data.members.len() - 1])
        } else {
            (data.members[data.members.len() - 1], data.members[0])
        };
        // Slot 20 and slot 174 act on the graph node of the end (`DCM2_g_node::graph_node`, 0x5e52e0): the set of a
        // member.
        let graph = self.graph_node(end);
        if !computed {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, graph, Some(unknown), None);
            return;
        }
        let r = self.computed_end_on_line_root(end, other);
        self.g_nodes[chain].root_number = r;
        self.resolve_node(p, graph, unknown);
        let root = if r > 0 { self.g_nodes[end].root_number } else { 0 };
        self.chain_data_mut(chain).end_roots[index] = root;
        let node = &mut self.g_nodes[end];
        node.root_number = -1;
        node.computing_object = Some(chain);
    }

    /// `computed_end_on_line_root(a1, a2)` (0x2d6da0): 1 or 2 if the end `a1` is on one line that is also coincident
    /// to the other end `a2`, else 0. O(b²) in the COINCIDENT bonds of the two ends.
    ///
    /// The active COINCIDENT bonds of `a1` (`store_all_active`), from the top of the stack: the node at the other end
    /// of a bond goes on a second stack if `a2` is coincident to it (`coincident_to`, 0x5f2150). With exactly one node
    /// on that stack, d is the direction of the line (geometry slot 52 with `true, true`) and u is the unit vector
    /// from `a2` to `a1`. The result is 2 if u·d ≤ 0.0 (`comisd` with `setbe` at 0x2d6fdc, thus a NaN gives 2),
    /// else 1.
    pub fn computed_end_on_line_root(&self, a1: Id<GNode>, a2: Id<GNode>) -> i32 {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut bonds);
        let lines: Vec<Id<GNode>> = bonds
            .into_iter()
            .rev()
            .map(|h| self.other_node(h))
            .filter(|&g| self.coincident_to(a2, g))
            .collect();
        let [line] = lines[..] else {
            return 0;
        };
        let view = self.bond_globals().view;
        let p2 = self.bond_geometry(a2).value(&view);
        let p1 = self.bond_geometry(a1).value(&view);
        let u = (p1 - p2).normalised();
        let d = self.slot_52_direction(line, true, true);
        i32::from(crate::branch::jbe(u.dot(d), 0.0)) + 1
    }

    /// Geometry slot 52 (`line_direction(transformed, normalise)`) of the geometry of `g`. O(1).
    ///
    /// A line uses `DCM2_line::line_direction` (0x5b9fc0, [`crate::construct::geometry::BondGeometry::line_direction`]).
    /// Each other class with a cache has the base `DCM2_geometry::line_direction` (0x5b99e0): the result is the answer
    /// of `DCM_line_direction` for the application pointer of the geometry (an internal geometry, slot 6, gives the
    /// zero vector). With `transformed` and a state other than 0, the rotation of the present state turns it
    /// (`apply_tr_rotation_to`), and with `normalise`, `D3U_normalise` follows.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 7691: `computed_end_on_line_root` of a chain end that is
    /// coincident with a circle calls `DCM_line_direction` for the circle.
    ///
    /// # Panics
    ///
    /// For a geometry of the program frustum (a geometry with no application pointer that is not internal).
    pub(crate) fn slot_52_direction(&self, g: Id<GNode>, transformed: bool, normalise: bool) -> d3u::geom::Vec2 {
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        if geometry.kind == GeometryKind::LINE {
            return geometry.line_direction(&view, transformed, normalise);
        }
        let own = self.geometry(g);
        let raw = if own.internal {
            d3u::geom::Vec2::ZERO
        } else {
            assert!(
                !own.app.is_null(),
                "DCM2_geometry::line_direction (0x5b99e0) of a geometry of the program frustum is not in the slice"
            );
            let [x, y] = self.app.line_direction(own.app);
            d3u::geom::Vec2::new(x, y)
        };
        let d = if transformed && view.state.0 != 0 {
            geometry.apply_rotation_to(raw, &view)
        } else {
            raw
        };
        if normalise { d.normalised() } else { d }
    }

    /// `DCM2_g_node::coincident_to(g, null, null)` (0x5f2150): `true` if an active COINCIDENT bond of `a`
    /// (`store_all_active`) goes to a node with an identity class (+144) more than 0 that is the class of `g`. O(b).
    pub(crate) fn coincident_to(&self, a: Id<GNode>, g: Id<GNode>) -> bool {
        self.coincident_d_node(a, g).is_some()
    }

    /// `DCM2_g_node::coincident_to(g, &d, null)` (0x5f2150): the d node of the first bond of [`Self::coincident_to`]
    /// from the top of the stack, which the original writes into `d`, or `None`. O(b).
    pub(crate) fn coincident_d_node(&self, a: Id<GNode>, g: Id<GNode>) -> Option<Id<DNode>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a, ConstraintKind::COINCIDENT, None, &mut bonds);
        let class = self.g_nodes[g].identity_class;
        let h = bonds.into_iter().rev().find(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0 && other == class
        })?;
        Some(self.bonds[h].d_node)
    }

    /// `DCM2_d_node::make_passive()` (0x4077b0): the first bond (+120) becomes passive, then its pair (+64). O(1).
    pub fn make_passive(&mut self, d: Id<DNode>) {
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        self.passify_bond(h1);
        self.passify_bond(h2);
    }

    /// The chain data of a chain g node for a change.
    ///
    /// # Panics
    ///
    /// If `chain` is not a chain g node.
    pub fn chain_data_mut(&mut self, chain: Id<GNode>) -> &mut ChainData {
        self.g_nodes[chain]
            .chain
            .as_deref_mut()
            .expect("a chain g node has chain data")
    }

    /// The loop of the inner members of `resolve` (0x2d9940, decompiled lines 26 to 51): each identical of each inner
    /// member resolves (slot 174, the result does not count). Then it gets the root number −1 and the chain as its
    /// computing object. O(n) resolves.
    pub fn resolve_chain_members(&mut self, p: Id<Partition>, chain: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        let members = self.chain_data(chain).members.clone();
        for &m in members.iter().take(members.len().saturating_sub(1)).skip(1) {
            for x in self.stack_identicals(m).into_iter().rev() {
                self.resolve_node(p, x, unknown);
                self.g_nodes[x].root_number = -1;
                self.g_nodes[x].computing_object = Some(chain);
            }
        }
    }

    /// `should_be_computed(a1, a2)` (0x2d6ad0): `true` if the chain must compute the end `a1`. O(b) for the
    /// resolvable tests.
    ///
    /// The graph node of `a1` (the set of a member) must be resolvable (slot 165 gives 4), and `a1` must be free (+140
    /// is 2). With no active bond, the result is `true`.
    /// If `a2` has no active bond and is resolvable and free, the result is `false`. Else `a1` must have one active
    /// bond, with the d node d. If `a2` has one active bond or less and is resolvable and free, then: a DISTANCE d (+236
    /// is 0) for which slot 122 (`is_a_minimum`) gives `true` makes the result `true`. Else the result is `false` if
    /// the partner of `a2` is not dragged (`being_dragged_directly(false)`). Else the result is `true` if d has one
    /// row (+248).
    pub(crate) fn should_be_computed(&mut self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let free = |s: &mut Self, g: Id<GNode>| s.resolvable_code(g) == 4 && s.g_nodes[g].fixed.0 == 2;
        // The first test asks the graph node of `a1` (`DCM2_g_node::graph_node`, 0x5e52e0): the set of a member.
        let graph = self.graph_node(a1);
        if self.resolvable_code(graph) != 4 || self.g_nodes[a1].fixed.0 != 2 {
            return false;
        }
        if self.g_nodes[a1].bond_counts.0[0] == 0 {
            return true;
        }
        if self.g_nodes[a2].bond_counts.0[0] == 0 && free(self, a2) {
            return false;
        }
        if self.g_nodes[a1].bond_counts.0[0] != 1 {
            return false;
        }
        let head = self.bond_lists[self.g_nodes[a1].bonds]
            .head()
            .expect("a node with an active bond has a bond");
        let d = self.bonds[head].d_node;
        if self.g_nodes[a2].bond_counts.0[0] <= 1 && free(self, a2) {
            if self.d_nodes[d].kind == ConstraintKind::DISTANCE && self.is_a_minimum(d) {
                return true;
            }
            let partner = self.bond_lists[self.g_nodes[a2].bonds]
                .head()
                .map(|h| self.other_node(h));
            if !partner.is_some_and(|g| self.chain_end_dragged(g)) {
                return false;
            }
        }
        self.d_nodes[d].rows == 1
    }

    /// The internal d node of `resolve` (0x2d9940, decompiled lines 65 to 82): a `DCM2_dimension` of the type 0
    /// (DISTANCE) with the length between the two ends and `DCM_DIMENSION_NON_RIGID`, and its d node between the
    /// first and the last end in `system_dimension_list` (+144). Then `just_constructed` and slot 51
    /// (`initialise(false, true, false)`). O(1).
    ///
    /// The length is `D3U_vec2::length` of the position of the first end minus the position of the last end (slot
    /// 169 with `true`, in the present apply-transforms state).
    pub fn make_chain_d_node(&mut self, p: Id<Partition>, chain: Id<GNode>) -> Id<DNode> {
        let data = self.chain_data(chain);
        let (first, last) = (data.members[0], data.members[data.members.len() - 1]);
        let view = self.bond_globals().view;
        let a = self.bond_geometry(first).value(&view);
        let b = self.bond_geometry(last).value(&view);
        let length = (a - b).length();
        let list = self.partitions[p].system_dimensions;
        let d = self.new_chain_d_node(list, first, last, length);
        self.initialise_d_node(d);
        self.g_nodes[chain]
            .chain
            .as_mut()
            .expect("a chain g node has chain data")
            .d_node = Some(d);
        d
    }

    /// `DCM2_d_node(dimension, g1, g2, D, DISTANCE, null, 0, null, null)` (0x405980) with a non-rigid
    /// `DCM2_dimension` of the value `length` and no application pointer, and then `just_constructed`. The d node
    /// goes to the head of `list`, and its two bonds are active. The creation number is the next number of the
    /// counter of the d nodes. O(1).
    fn new_chain_d_node(&mut self, list: Id<NodeList<DNode>>, g1: Id<GNode>, g2: Id<GNode>, length: f64) -> Id<DNode> {
        let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
        let data = DimensionData::new(ConstraintKind::DISTANCE, false, length, 0, None, Some(kinds));
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        let d = self.d_nodes.next_id();
        let h1 = self.new_bond(d, g1);
        let h2 = self.new_bond(d, g2);
        self.bonds[h1].pair = Some(h2);
        self.bonds[h2].pair = Some(h1);
        let inserted = self.d_nodes.insert(DNode {
            links: Links::default(),
            app: AppPtr::NULL,
            data,
            bonds: [h1, h2],
            kind: ConstraintKind::DISTANCE,
            rows: 0,
            creation_number,
            s_status: [16; 3],
            help_point_class: 0,
            properties: -1,
            flags: 0,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            number: 0,
            walk: false,
            circle_roots: [0, 0],
            changed: crate::system::changes::NO_CHANGE,
            unusable: false,
            depends_on_inequality: false,
            stored_status: [16; 2],
            no_status: false,
            extra: [None, None],
            internal: None,
            star: None,
            equal: None,
            directed_class: None,
            normal: None,
            equal_derivative: None,
            t_d: None,
            app_equal_t: None,
            ted: None,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        self.take_handle(crate::system::delete::d_handle(d));
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        self.just_constructed(d);
        d
    }
}
