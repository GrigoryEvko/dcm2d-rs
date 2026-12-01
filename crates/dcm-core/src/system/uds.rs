//! The singular under-defined statuses: `DCM2_uds_check_under_defined_status` (0xb44c00), which
//! `set_solved_statuses` (0xb4ca80) calls for each node of the resolved list with option 10250 (`FIDENTIFY_UDS`) on.
//!
//! An under-defined node N (or the members of its set) can have a group of constraints that removes as many freedoms
//! as the group has: the constraints are singular. Then N, its split children, and the nodes that the group joins get
//! the bits 0x80 and 0x100 of the under-defined bit set (+508): bit 0x80 for N, its children, and the nodes of the
//! identity class of N, and 0x180 for the other nodes of the component.
//!
//! Measured with `gdb` in 40 wide models with the option on: the computing object types of the nodes that pass the
//! first tests are 0 (7013), 3 (541), 5 (107), and 1 (3). In 200 wide models, 9 models also have the types 6 and 7.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use super::resolve::internal_freedoms;
use super::ud_wd::Constraint;
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The type bits of the nodes that are not a geometry (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The internal status `WELL_DEF`.
const WELL_DEF: i32 = 12;
/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;
/// The bit 0x80 of the under-defined bit set (+508): a node of a singular group.
const SINGULAR: i32 = 0x80;
/// The bits 0x180 of the under-defined bit set (+508): a node that a singular group joins.
const SINGULAR_COMPONENT: i32 = 0x180;

impl<F: Application> System<F> {
    /// `DCM2_uds_check_under_defined_status(g, flag)` (0xb44c00). `flagged` holds the nodes with the flag of the
    /// `DCM2_auto_reset_flag` of `set_solved_statuses`: the walk of that function gives one flag to all its calls.
    /// O(n·b·s) in the nodes of the group, their bonds, and the stack of the constraints.
    ///
    /// 1. A flagged node, a node with a type bit of 0xA703800, a fixed or frozen node (+140 is 0 or 1), a node with
    ///    an internal status other than 13, a node that is regenerated anywhere (slot 126), and a node with a bit of
    ///    0x180 in +508 do not change.
    /// 2. The group of the computing object type (slot 58, [`Self::singular_group`]). Each node of the group gets the
    ///    flag.
    /// 3. The stack of the constraints, for each node G of the group from the top: the d nodes of the active bonds
    ///    (+168, up to the first passive bond) whose other bond is passive, then the r nodes of the active radius
    ///    bonds (+176, up to the first passive radius bond), then the e nodes of the cf list (+344). A constraint
    ///    needs no slot 82 (`renormalised`), no status 14 or 15, no [`Self::ignore_bond_uds`] for a d node, a result
    ///    of `DCM2_ud_wd::freedoms_removed` other than 0, and no [`Self::non_singular_equivalent_in_stack`].
    /// 4. With more than one constraint, the count C is the sum of the rows (slot 64) of each d node and 1 for each
    ///    other constraint, and F the freedoms of the group ([`Self::singular_group_freedoms`]).
    /// 5. If F is C, each node of the group from the top gets `mark_uds` ([`Self::mark_uds`]) and
    ///    `collect_comp_from_sing` ([`Self::collect_comp_from_sing`]). Then each node of the component with the
    ///    status 13 and the bit 0x80 clear gets 0x180, and each node of the identity class with the status 13 and
    ///    the bit 0x80 clear gets 0x80.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::singular_group`] and of `DCM2_ud_wd::freedoms_removed`.
    pub(super) fn uds_check_under_defined_status(&mut self, g: Id<GNode>, flagged: &mut BTreeSet<Id<GNode>>) {
        if flagged.contains(&g) || !self.uds_candidate(g) {
            return;
        }
        let kind = self.lc_computing_object_type(g);
        let object = self.g_nodes[g].computing_object;
        let group = self.singular_group(g, kind, object);
        for &x in group.iter().rev() {
            flagged.insert(x);
        }
        let mut constraints = Vec::new();
        for &x in group.iter().rev() {
            self.stack_singular_constraints(x, &mut constraints);
        }
        if i32::try_from(constraints.len()).unwrap_or(i32::MAX) <= 1 {
            return;
        }
        let count = constraints.iter().fold(0_i32, |sum, &c| match c {
            Constraint::D(d) => sum.wrapping_add(self.d_nodes[d].rows),
            Constraint::R(_) | Constraint::E(_) => sum.wrapping_add(1),
        });
        if self.singular_group_freedoms(g, kind, object, &group) != count {
            return;
        }
        let mut group = group;
        let mut walked = BTreeSet::new();
        let (mut component, mut class) = (Vec::new(), Vec::new());
        while let Some(x) = group.pop() {
            self.mark_uds(x);
            self.collect_comp_from_sing(x, x, &mut walked, &mut component, &mut class);
        }
        for (nodes, bits) in [(component, SINGULAR_COMPONENT), (class, SINGULAR)] {
            for x in nodes {
                if self.s_status(x) == UNDER_DEF && self.g_nodes[x].underdefined & SINGULAR == 0 {
                    self.g_nodes[x].underdefined |= bits;
                }
            }
        }
    }

    /// The group of `DCM2_uds_check_under_defined_status` (0xb44c00, the decompiled lines 241 thru 690) for the node
    /// `g` with the computing object type `kind` and the computing object `object` (+304). The result is the stack in
    /// its push sequence: the top is the last element. O(n + b) in the members and their bonds.
    ///
    /// - 0: `g`.
    /// - 5 (a member of a resolved set): with the set kind (+548) 0, 1, or 3, the g node of each support of the set
    ///   (the array +528) from the index 0, once each. Else `g`.
    /// - 6 (a member of a symmetric pair): the two ends of the symmetry star of the pair (+544, `gact_node` and
    ///   `goth_node`), then the axis (the end of the third star d node) if its status is 13.
    /// - 7 (a member of a ladder resolved set): for each external bond of the set (the array +544) from the index 0,
    ///   the members of `get_set_members` from the top of their stack ([`Self::get_set_members`] with the set bond
    ///   kind +532). Then for each support object (the array +552), the third node of the star of its ladder bond
    ///   (slot 281, `star_third_node`) if its status is 13, once each.
    /// - Each other type gives no node.
    ///
    /// # Panics
    ///
    /// If the computing object has no data of its type, and for a ladder set with a null support object (the original
    /// reads through the null pointer).
    fn singular_group(&self, g: Id<GNode>, kind: i32, object: Option<Id<GNode>>) -> Vec<Id<GNode>> {
        let mut group = Vec::new();
        match kind {
            0 => group.push(g),
            5 => {
                let data = self.set_data(object.expect("the computing object type 5 has a resolved set"));
                if data.kind > 1 && data.kind != 3 {
                    group.push(g);
                } else {
                    for &h in &data.supports {
                        let member = self.bonds[h].g_node;
                        if !group.contains(&member) {
                            group.push(member);
                        }
                    }
                }
            }
            6 => {
                let star = self.symmetric_pair_star(object);
                group.push(self.gact_node(star));
                group.push(self.goth_node(star));
                let axis = self.star_third_node(star);
                if self.s_status(axis) == UNDER_DEF {
                    group.push(axis);
                }
            }
            7 => {
                let data = self.ladder_set_of(object);
                for &h in &data.supports {
                    let mut members = Vec::new();
                    self.get_set_members(
                        self.bonds[h].g_node,
                        data.kind,
                        None,
                        &mut BTreeSet::new(),
                        &mut members,
                    );
                    group.extend(members.into_iter().rev());
                }
                let mut thirds = Vec::new();
                for third in self.ladder_set_thirds(object) {
                    if self.s_status(third) == UNDER_DEF && !thirds.contains(&third) {
                        thirds.push(third);
                        group.push(third);
                    }
                }
            }
            _ => {}
        }
        group
    }

    /// The freedoms F of the group of `DCM2_uds_check_under_defined_status` (0xb44c00, the decompiled lines 894 thru
    /// 1179), refer to [`Self::singular_group`] for the arguments. O(n + b) in the members and their bonds.
    ///
    /// - 0, and 5 with the set kind 1 or 3 (or more than 3): the freedoms of `g` (+136).
    /// - 5 with the set kind 0: the freedoms of the top of the group, plus for each other node of the group its
    ///   internal freedoms (`DCM2_g_node::internal_freedoms`) and 1 if it is angular (`an_angular_geometry(false)`).
    /// - 6: the freedoms of the first end of the star, plus the freedoms of the axis if its status is not 12.
    /// - 7: the start S is the g node of the first external bond. The set bond kind 1 or 3 gives the freedoms of S.
    ///   The kind 0 gives the sum of the kind 0 for the members of `get_set_members(S)` from the top. Each other kind
    ///   gives 0. Then the freedoms of each third node of the support objects with a status other than 12, once each.
    /// - Each other type: −1.
    fn singular_group_freedoms(&self, g: Id<GNode>, kind: i32, object: Option<Id<GNode>>, group: &[Id<GNode>]) -> i32 {
        let freedoms = |x: Id<GNode>| i32::try_from(self.g_nodes[x].freedoms).unwrap_or(i32::MAX);
        // The freedoms of the top of a stack, plus the internal freedoms and the angular bit of the other nodes.
        let set_sum = |stack: &[Id<GNode>]| {
            let (&top, rest) = stack.split_last().expect("the stack is not empty");
            rest.iter().fold(freedoms(top), |sum, &x| {
                sum.wrapping_add(internal_freedoms(self.geometry(x).kind))
                    .wrapping_add(i32::from(self.an_angular_geometry(x)))
            })
        };
        match kind {
            5 if self.set_data(object.expect("a resolved set")).kind == 0 && !group.is_empty() => set_sum(group),
            0 | 5 => freedoms(g),
            6 => {
                let star = self.symmetric_pair_star(object);
                let axis = self.star_third_node(star);
                let first = freedoms(self.gact_node(star));
                if self.s_status(axis) == WELL_DEF {
                    first
                } else {
                    first.wrapping_add(freedoms(axis))
                }
            }
            7 => {
                let data = self.ladder_set_of(object);
                let start = self.bonds[*data.supports.first().expect("a ladder set has external bonds")].g_node;
                let mut sum = match data.kind {
                    1 | 3 => freedoms(start),
                    0 => {
                        let mut members = Vec::new();
                        self.get_set_members(start, 0, None, &mut BTreeSet::new(), &mut members);
                        set_sum(&members)
                    }
                    _ => 0,
                };
                let mut thirds = Vec::new();
                for third in self.ladder_set_thirds(object) {
                    if self.s_status(third) != WELL_DEF && !thirds.contains(&third) {
                        thirds.push(third);
                        sum = sum.wrapping_add(freedoms(third));
                    }
                }
                sum
            }
            _ => -1,
        }
    }

    /// The symmetry star (+544) of the symmetric pair `object`. O(1).
    ///
    /// # Panics
    ///
    /// If `object` is not a symmetric pair.
    fn symmetric_pair_star(&self, object: Option<Id<GNode>>) -> Id<GNode> {
        object
            .and_then(|o| self.g_nodes[o].symmetric_pair.as_deref())
            .expect("the computing object type 6 has a symmetric pair")
            .star
    }

    /// The data of the ladder resolved set `object`. O(1).
    ///
    /// # Panics
    ///
    /// If `object` is not a ladder resolved set.
    fn ladder_set_of(&self, object: Option<Id<GNode>>) -> &super::sets::ladder_set::LadderSetData {
        object
            .and_then(|o| self.g_nodes[o].ladder_set.as_deref())
            .expect("the computing object type 7 has a ladder resolved set")
    }

    /// The third node (slot 281 of the d node, `star_third_node`) of the star of the ladder bond of each support
    /// object (the array +552) of the ladder resolved set `object`, from the index 0. O(s).
    ///
    /// # Panics
    ///
    /// For a null support object, and for a ladder bond whose d node is not a star d node.
    fn ladder_set_thirds(&self, object: Option<Id<GNode>>) -> Vec<Id<GNode>> {
        self.ladder_set_of(object)
            .links
            .iter()
            .map(|link| {
                let h = link
                    .expect(
                        "DCM2_uds_check_under_defined_status (0xb44c00) reads the ladder bond of each support object",
                    )
                    .h;
                let star = self
                    .star_of_d(self.bonds[h].d_node)
                    .expect("the ladder bond of a support object is on a star d node");
                self.star_third_node(star)
            })
            .collect()
    }

    /// `get_set_members(g, stack, kind, flag, from)` (0xb44690): the nodes that the resolvable set bonds of the kind
    /// `kind` join to `g`, in the push sequence. O(n + b) in the members and their bonds.
    ///
    /// A node with the flag stops. Else it gets the flag and goes onto the stack. Then for each bond of the full list
    /// (+168) from the head: a d node with two passive bonds, or the d node `from`, does not count. If
    /// `DCM2_d_node::resolvable_set_bond(d, kind, false)` is true, the walk goes to the other end with `from` = d.
    fn get_set_members(
        &self,
        g: Id<GNode>,
        kind: i32,
        from: Option<Id<DNode>>,
        flagged: &mut BTreeSet<Id<GNode>>,
        stack: &mut Vec<Id<GNode>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        stack.push(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let d = self.bonds[h].d_node;
            if (self.bonds[h].passive && self.bonds[pair].passive) || Some(d) == from {
                continue;
            }
            if self.resolvable_set_bond(d, kind, false) {
                self.get_set_members(self.bonds[pair].g_node, kind, Some(d), flagged, stack);
            }
        }
    }

    /// The first tests of `DCM2_uds_check_under_defined_status` (0xb44c00, the decompiled lines 207 thru 225): the
    /// node is a geometry that is free, under defined, not regenerated anywhere, and with no bit of 0x180 in +508.
    /// O(1), plus [`Self::regenerated_anywhere`].
    fn uds_candidate(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        self.geometry(g).type_bit & NOT_GEOMETRY == 0
            && !matches!(node.fixed.0, 0 | 1)
            && self.s_status(g) == UNDER_DEF
            && !self.regenerated_anywhere(g)
            && self.g_nodes[g].underdefined & SINGULAR_COMPONENT == 0
    }

    /// The three walks of the constraints of the group node `x` in `DCM2_uds_check_under_defined_status` (0xb44c00,
    /// the decompiled lines 719 thru 885), refer to step 3 of [`Self::uds_check_under_defined_status`]. The new
    /// constraints go onto the end of `stack`. O(b·s) in the bonds of `x` and the stack.
    fn stack_singular_constraints(&self, x: Id<GNode>, stack: &mut Vec<Constraint>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
            if self.bonds[h].passive {
                break;
            }
            let d = self.bonds[h].d_node;
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            if !self.d_directed(d)
                && !matches!(self.d_status(d), 14 | 15)
                && !self.ignore_bond_uds(x, d)
                && self.freedoms_removed(x, d) != 0
                && self.bonds[pair].passive
                && !self.non_singular_equivalent_in_stack(x, Constraint::D(d), stack)
            {
                stack.push(Constraint::D(d));
            }
        }
        if let Some(list) = self.g_nodes[x].radius_bonds {
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                if self.radius_bonds[h].passive {
                    break;
                }
                let r = self.radius_bonds[h].r_node;
                if !self.r_renormalised(r)
                    && !matches!(self.r_status(r), 14 | 15)
                    && self.r_freedoms_removed(r) != 0
                    && !self.non_singular_equivalent_in_stack(x, Constraint::R(r), stack)
                {
                    stack.push(Constraint::R(r));
                }
            }
        }
        for e in self.cf_e_nodes(x) {
            if !matches!(self.e_status(e), 14 | 15)
                && self.e_freedoms_removed(x, e) != 0
                && !self.non_singular_equivalent_in_stack(x, Constraint::E(e), stack)
            {
                stack.push(Constraint::E(e));
            }
        }
    }

    /// `ignore_bond_uds(g, d)` (0xb44300, the part after the test of slot 3): `true` if the d node `d` of a bond of
    /// `g` does not count in the singular group. O(1).
    ///
    /// A copy d node (slot 160, `original`, is not `d`) gives `true`. A member `g` of a resolved set (the computing
    /// object type 5) of the kind 0, 1, or 3 gives `true` if the two ends of `d` have the same computing object
    /// (+304). Else two ends on one node, and a DISTANCE that a directed d node replaces (`replaced_by`), give
    /// `true`. At last an internal equal dimension gives `true` if it is the d node of the defining hes node of its
    /// equal size, else the result is `false`.
    fn ignore_bond_uds(&self, g: Id<GNode>, d: Id<DNode>) -> bool {
        if self.d_original(d) != d {
            return true;
        }
        let node = &self.d_nodes[d];
        let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
        if let Some(object) = self.g_nodes[g].computing_object
            && self.g_nodes[g1].computing_object == self.g_nodes[g2].computing_object
            && self.lc_computing_object_type(object) == 5
            && matches!(self.set_data(object).kind, 0 | 1 | 3)
        {
            return true;
        }
        if g1 == g2
            || (node.kind.0 == 0
                && matches!(
                    node.directed_class,
                    Some(crate::system::directed::DirectedClass::Original { .. })
                ))
        {
            return true;
        }
        self.an_internal_equal_dimension(d)
            && self.equal_size_of_d(d).and_then(|size| self.equal_size_defining(size)) == Some(d)
    }

    /// `non_singular_equivalent_in_stack(g, v, stack)` (0xb43fc0): `true` if `v` is on the stack, or if a d node Y of
    /// the stack removes the same freedom of `g` as the d node `v`. The search goes from the top of the stack. O(s).
    ///
    /// Let G be the original of `g` (slot 62), c its identity class (+144), and O its computing object (+304). The
    /// far end of `v` is its first end if its second end has the class c (more than 0) or the computing object O
    /// (not null), else its second end. The far end of Y is its first end if its second end has the class c (more
    /// than 0) or the computing object O (not null). Else, if its first end has the class c (more than 0) or the
    /// computing object O (not null), its second end. Else Y does not count. Each end is the original of the node of
    /// the bond.
    ///
    /// Then two angles (slot 204 with `false`) give `true`. Else two far ends that are geometries, with one identity
    /// class (more than 0), give `true` if the two d nodes have the same type.
    fn non_singular_equivalent_in_stack(&self, g: Id<GNode>, v: Constraint, stack: &[Constraint]) -> bool {
        stack.iter().rev().any(|&y| {
            if y == v {
                return true;
            }
            let (Constraint::D(x), Constraint::D(y)) = (v, y) else {
                return false;
            };
            let original = self.split_original(g);
            let class = self.g_nodes[original].identity_class;
            let object = self.g_nodes[original].computing_object;
            let near = |e: Id<GNode>| {
                let node = &self.g_nodes[e];
                (node.identity_class > 0 && node.identity_class == class)
                    || (object.is_some() && node.computing_object == object)
            };
            let ends = |d: Id<DNode>| self.d_nodes[d].bonds.map(|h| self.split_original(self.bonds[h].g_node));
            let [x1, x2] = ends(x);
            let x_far = if near(x2) { x1 } else { x2 };
            let [y1, y2] = ends(y);
            let y_far = if near(y2) {
                y1
            } else if near(y1) {
                y2
            } else {
                return false;
            };
            if self.d_angle(x) && self.d_angle(y) {
                return true;
            }
            let geometry = |e: Id<GNode>| self.geometry(e).type_bit & NOT_GEOMETRY == 0;
            let far_class = self.g_nodes[x_far].identity_class;
            geometry(x_far)
                && geometry(y_far)
                && far_class > 0
                && far_class == self.g_nodes[y_far].identity_class
                && self.d_nodes[x].kind == self.d_nodes[y].kind
        })
    }

    /// `mark_uds(g)` (0xb44420): `g` with the status 13 gets the bit 0x80 of +508, and each split child (from the
    /// index 0) gets the same function. O(c) in the children.
    fn mark_uds(&mut self, g: Id<GNode>) {
        if self.s_status(g) == UNDER_DEF {
            self.g_nodes[g].underdefined |= SINGULAR;
        }
        for child in self.split_nodes.children.get(&g).cloned().unwrap_or_default() {
            self.mark_uds(child);
        }
    }

    /// `collect_comp_from_sing(g, component, class, flag, start)` (0xb44890): the walk of the component of `start`.
    /// O(n + b) in the nodes and the bonds of the component.
    ///
    /// A node with the flag stops. Else it gets the flag, and goes onto `class` if it has the identity class of
    /// `start` (more than 0), else onto `component`. Then for each bond of the full list (+168), from the head: a d
    /// node with two passive bonds or with the status 14 or 15 does not count. The walk goes to the other end if the
    /// bond is passive, if the other bond is active, or if the two ends have the same computing object (+304, not
    /// null). Thus an active bond whose other bond is passive (the other end resolved from this node) needs the same
    /// computing object (0xb44987 thru 0xb44b27). Then the walk goes to each split child, from the index 0.
    fn collect_comp_from_sing(
        &self,
        g: Id<GNode>,
        start: Id<GNode>,
        walked: &mut BTreeSet<Id<GNode>>,
        component: &mut Vec<Id<GNode>>,
        class: &mut Vec<Id<GNode>>,
    ) {
        if !walked.insert(g) {
            return;
        }
        let identity = self.g_nodes[g].identity_class;
        if identity > 0 && identity == self.g_nodes[start].identity_class {
            class.push(g);
        } else {
            component.push(g);
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let (passive, pair_passive) = (self.bonds[h].passive, self.bonds[pair].passive);
            if (passive && pair_passive) || matches!(self.d_status(self.bonds[h].d_node), 14 | 15) {
                continue;
            }
            let other = self.bonds[pair].g_node;
            let object = self.g_nodes[g].computing_object;
            if passive || !pair_passive || (object.is_some() && self.g_nodes[other].computing_object == object) {
                self.collect_comp_from_sing(other, start, walked, component, class);
            }
        }
        for child in self.split_nodes.children.get(&g).cloned().unwrap_or_default() {
            self.collect_comp_from_sing(child, start, walked, component, class);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The point B between the two well-defined points A and C, with a DISTANCE from each. The bond of each DISTANCE
    /// on B is active, and the bond on the other point is passive (the resolve of B used the two DISTANCEs). The
    /// identity classes are 1, 2, and 3.
    fn two_distances_to(freedoms: u32) -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        for (i, x) in [(1, 0.0), (2, 1.0), (3, 2.0)] {
            app.shapes.insert(i, Shape::Point([x, 0.0]));
        }
        app.dimensions.insert(10, (DType::Distance, 1.0));
        app.dimensions.insert(11, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"));
        let d1 = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let d2 = s.add_d(AppPtr::from_addr(11), g[2], g[1]).expect("a distance");
        for d in [d1, d2] {
            s.d_nodes[d].rows = 1;
            let first = s.d_nodes[d].bonds[0];
            s.passify_bond(first);
        }
        for (i, &x) in g.iter().enumerate() {
            let node = &mut s.g_nodes[x];
            node.identity_class = i32::try_from(i).expect("a small index") + 1;
            node.fixed = FixedState(2);
            node.underdefined = 0;
            node.s_status = if i == 1 { [UNDER_DEF; 3] } else { [WELL_DEF; 3] };
        }
        s.g_nodes[g[1]].freedoms = freedoms;
        (s, g)
    }

    #[test]
    fn two_constraints_that_remove_the_two_freedoms_mark_the_point_as_singular() {
        let (mut s, g) = two_distances_to(2);
        let mut flagged = BTreeSet::new();
        s.uds_check_under_defined_status(g[1], &mut flagged);
        assert_eq!(s.g_nodes[g[1]].underdefined, SINGULAR);
        assert_eq!(s.g_nodes[g[0]].underdefined, 0);
        assert_eq!(s.g_nodes[g[2]].underdefined, 0);
        assert!(flagged.contains(&g[1]));
    }

    #[test]
    fn a_point_with_more_freedoms_than_constraints_does_not_change() {
        let (mut s, g) = two_distances_to(3);
        s.uds_check_under_defined_status(g[1], &mut BTreeSet::new());
        assert_eq!(s.g_nodes[g[1]].underdefined, 0);
    }

    #[test]
    fn a_flagged_or_well_defined_node_does_not_change() {
        let (mut s, g) = two_distances_to(2);
        s.uds_check_under_defined_status(g[1], &mut BTreeSet::from([g[1]]));
        assert_eq!(s.g_nodes[g[1]].underdefined, 0);
        s.g_nodes[g[1]].s_status = [WELL_DEF; 3];
        s.uds_check_under_defined_status(g[1], &mut BTreeSet::new());
        assert_eq!(s.g_nodes[g[1]].underdefined, 0);
    }
}
