//! The merge of two equal size classes (task B.4): `DCM2_g_node::find_equal_size` (0x4646f0),
//! `DCM2_equal_dist::make_equal` (slot 368, 0x487b40), `DCM2_equal_dist::relative_measuring_definition` (0x487920),
//! `DCM2_equal_distance_handler::calculate_relative_measuring_definition` (0x46f820) with `equivalent_bond`
//! (0x46f6d0), the static `merge_equal_size_classes` (0x4822b0), and `DCM2_equal_dist::erase` (slot 21, 0x488f50).
//!
//! `make_eqd_and_merge` (0x465f10) of an EQUAL_DISTANCE and `DCM2_prune_equal_distance_case_2` (0x87e600) call
//! `make_equal` when two internal equal distances of two different equal sizes measure the same pair.
//!
//! # The measured path
//!
//! Measured with `gdb` on the original in the CAD models of the seeds 151, 425, 3034, 5858, 11048, 16465, and 20300
//! (each call): `find_equal_size` finds the equal size of an internal distance of an earlier EQUAL_DISTANCE on the
//! same pair, and slot 368 of that size is `make_equal` (0x487b40) with the classes 2 and 3.
//! `calculate_relative_measuring_definition` gives 1 or 2 for each pair of hes nodes, thus
//! `relative_measuring_definition` gives 0 with the sign 0 and no d node. Slot 149 (`external_equal_dist`, 0x277400)
//! of the argument gives null. Thus `make_equal` moves each hes node of the argument to the list +528 of the size,
//! and erases the argument (slot 21 is `DCM2_equal_dist::erase`, 0x488f50). The wide seeds 19930, 14547, 1508,
//! 18878, and 6166 take the same path from `DCM2_prune_equal_distance_case_2`.

use dcm_frustum::app::Application;

use super::System;
use super::equal_distance::EqualLink;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{move_to_list, nodes_of};

/// `DCM_HALF_SPACE_NOT_SPECIFIED`: the raw half space 0 of the dimension data (+92 and +96)
const HALF_SPACE_NOT_SPECIFIED: i32 = 0;

/// The result of `DCM2_equal_distance_handler::calculate_relative_measuring_definition` (0x46f820).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RelativeDefinition {
    /// The result code: 1 (no half space is possible), 2 or 3 (from `equivalent_bond`), or 4 thru 6
    pub code: i32,
    /// The relative state (the output `a2`): 0, 1, or 2
    pub state: i32,
    /// The sign (the output `a5`): 0, or ±1 from the half spaces
    pub sign: i32,
}

/// The stop of a path that the port does not have.
#[track_caller]
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} (0x{address:x}) of the merge of two equal size classes comes with task {task}")
}

impl<F: Application> System<F> {
    /// The two ends of the d node `d`: the g node of its first bond (+120) and of the pair of that bond (+64). O(1).
    fn merge_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// `DCM2_g_node::find_equal_size(g2, d, hs1, hs2, skip, &found)` (0x4646f0) of `g1`: the equal size of an
    /// internal equal distance of `g1` to `g2` that can take the place of `d`, with that d node. O(b) in the bonds of
    /// `g1`, plus the tests.
    ///
    /// The walk goes along the bond list of `g1` (+168) from the head, for the count of the list. A bond whose d node
    /// is not `d` and not `skip`, that is an internal equal distance (`an_internal_equal_distance`), and whose other
    /// end is `g2` gets these tests:
    ///
    /// 1. `DCM2_d_node_util::equal_dist_roots_match(x, d)` ([`Self::equal_dist_roots_match`]), always called first.
    /// 2. The half spaces: `hs2` is the half space of `g2` and `hs1` that of `g1`. If `g2` is not the end of the first
    ///    bond of x, the two change places. Then the half space +92 of x and the half space of the first end must
    ///    agree, and +96 and the half space of the second end must agree: a half space 0 on one side agrees with
    ///    each value.
    ///
    /// The first bond that passes gives slot 77 of its d node (the equal size) and the d node.
    ///
    /// # Panics
    ///
    /// As [`Self::equal_dist_roots_match`].
    pub(crate) fn find_equal_size(
        &self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        d: Id<DNode>,
        half: [i32; 2],
        skip: Id<DNode>,
    ) -> Option<(Id<GNode>, Id<DNode>)> {
        let [hs1, hs2] = half;
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds)
            .into_iter()
            .find_map(|h| {
                let x = self.bonds[h].d_node;
                if x == d || x == skip || !self.an_internal_equal_distance(x) || self.partner(h) != g2 {
                    return None;
                }
                let roots = self.equal_dist_roots_match(x, d);
                let (first, second) = if self.merge_ends(x)[0] == g2 {
                    (hs2, hs1)
                } else {
                    (hs1, hs2)
                };
                let [own_first, own_second] = self.d_nodes[x].data.half_spaces;
                let agree = |own: i32, other: i32| {
                    own == HALF_SPACE_NOT_SPECIFIED || other == HALF_SPACE_NOT_SPECIFIED || other == own
                };
                let size = self
                    .equal_size_of_d(x)
                    .expect("an internal equal distance has its equal size (slot 77)");
                (agree(own_first, first) && agree(own_second, second) && roots).then_some((size, x))
            })
    }

    /// `DCM2_equal_dist::make_equal(a1, a2, a3)` (slot 368, 0x487b40) of the equal size `this`: the merge of the
    /// equal size `a1` into `this`. The result is the new IDENTICAL d node of the external branch, else `None`.
    /// O(h²) in the hes nodes of the two sizes, plus the callees.
    ///
    /// 1. The same class (+544) gives `None` at once.
    /// 2. `relative_measuring_definition(this, a1)` ([`Self::relative_measuring_definition`], slot 270 of `a1` gives
    ///    `a1`) gives the relation R, the sign, and a d node. A sign and a d node that are not 0, with `a2` and `a3`,
    ///    go to the alignment step of the decompiled lines 63 to 153 (task B.4: it needs half spaces).
    /// 3. If `a1` is a size of the application (slot 149, `external_equal_dist`): the IDENTICAL of `this` and `a1`
    ///    (`make_constraint(8, a1, system_dimension_list, null, null, NOT_SPECIFIED, false, true)`, 0x5f12d0), `a1`
    ///    gets the class of `this`, and the equal size at the other end of each COINCIDENT (+236 is 6) of the bond
    ///    list of `a1` gets that class with [`Self::merge_equal_size_classes`]. Then the root of the new d node is
    ///    3 if R is 2, else 1 (`set_root(r, true, 0)`).
    /// 4. Else each hes node of the list +528 of `a1`, from the head: the EQUAL_DISTANCE of its d node (the handler
    ///    +24, slot 228) that has the equal size `a1` (+336) gets `this`. The hes node goes to the list of `this`
    ///    (`DCM2_ap_node::move_to_list`, 0x61e270): an active hes node goes to the head and adds 1 to the count, a
    ///    passive hes node goes to the tail. With R = 2, the handler gets `set_same_sign_as_size` (task B.4). Then
    ///    `a1` is erased ([`Self::erase_equal_dist`]).
    ///
    /// # Panics
    ///
    /// For the alignment step and `set_same_sign_as_size` (half spaces, task B.4), and as the callees.
    pub(crate) fn equal_dist_make_equal(
        &mut self,
        this: Id<GNode>,
        a1: Id<GNode>,
        a2: Option<Id<DNode>>,
        a3: Option<Id<DNode>>,
    ) -> Option<Id<DNode>> {
        if self.equal_size(this).class == self.equal_size(a1).class {
            return None;
        }
        assert!(
            self.is_equal_dist(a1),
            "slot 270 (equal_dist) of the argument of DCM2_equal_dist::make_equal (0x487b40) is null"
        );
        let (relation, sign, found) = self.relative_measuring_definition(this, a1);
        if sign != 0 && found.is_some() && a2.is_some() && a3.is_some() {
            not_in_slice(
                "the alignment step of DCM2_equal_dist::make_equal (set_one_hs_from_another, 0x47f8b0)",
                0x48_7b40,
                "B.4",
            );
        }
        if self.is_external_equal_dist(a1) {
            return Some(self.make_equal_external(this, a1, relation));
        }
        for x in self.equal_size(a1).hes.clone() {
            let origin = match self.d_nodes[x].equal {
                Some(EqualLink::Handler { origin, .. }) => origin,
                ref other => panic!("a hes node of a DCM2_equal_dist has an equal distance handler, not {other:?}"),
            };
            if let Some(EqualLink::Owner { size, .. }) = origin.and_then(|o| self.d_nodes[o].equal.as_mut())
                && *size == a1
            {
                *size = this;
            }
            self.move_hes_node(a1, this, x);
            if relation == 2 {
                not_in_slice(
                    "DCM2_equal_distance_handler::set_same_sign_as_size in DCM2_equal_dist::make_equal",
                    0x46_f6c0,
                    "B.4",
                );
            }
        }
        self.erase_equal_dist(a1);
        None
    }

    /// `DCM2_equal_size::make_equal(a1, a2, a3)` (0x480f80), the base slot 368, which `DCM2_equal_para` does not
    /// override: the merge of the equal size `a1` into `this`. The result is always null, and `a2` and `a3` are not
    /// read in the port (the hes nodes of the port are d nodes, whose slot 3, `a_d_node`, gives `true` with no read of
    /// the arguments). O(h²) in the hes nodes of the two sizes.
    ///
    /// 1. The same class (+544) gives the result at once.
    /// 2. Each hes node of the list +528 of `a1`, from the head: slot 65 (`actual_d_node`, 0x287640) gives its d node,
    ///    and `DCM2_d_node::original_d_node` (0x40b800) gives the d node of its handler +24 (the origin). An origin of
    ///    the types 13 or 67 whose equal size (+336) is `a1`, or of the type 17 (EQUAL_PARAMETER) whose equal size
    ///    (+344) is `a1`, gets `this`. Then the hes node goes to the list of `this` (`DCM2_ap_node::move_to_list`,
    ///    0x61e270, [`Self::move_hes_node`]).
    /// 3. Slot 21 of `a1` (`DCM2_equal_size::erase`, 0x488f00): the hes list is empty, thus the steps are those of
    ///    [`Self::erase_equal_dist`].
    ///
    /// # Panics
    ///
    /// As [`Self::erase_equal_dist`].
    pub(crate) fn equal_size_make_equal(&mut self, this: Id<GNode>, a1: Id<GNode>) {
        if self.equal_size(this).class == self.equal_size(a1).class {
            return;
        }
        for x in self.equal_size(a1).hes.clone() {
            let origin = match self.d_nodes[x].equal {
                Some(EqualLink::Derivative { origin, .. }) => Some(origin),
                Some(EqualLink::Handler { origin, .. } | EqualLink::Parameter { origin, .. }) => origin,
                _ => None,
            };
            if let Some(o) = origin {
                if let Some(EqualLink::Owner { size, .. }) = self.d_nodes[o].equal.as_mut()
                    && *size == a1
                {
                    *size = this;
                }
                if let Some(equal) = self.p_nodes.equal_parameters.get_mut(&o)
                    && equal.size == Some(a1)
                {
                    equal.size = Some(this);
                }
            }
            self.move_hes_node(a1, this, x);
        }
        self.erase_equal_dist(a1);
    }

    /// The external branch of [`Self::equal_dist_make_equal`] (decompiled lines 155 to 194): the IDENTICAL of `this`
    /// and the size of the application `a1`, the class merge, and the root of the new d node. O(n) in the nodes
    /// of the class walk.
    ///
    /// Slot 51 (`initialise`) of the new COINCIDENT activates it. Its slot 60 (`set_root_number`) calls no root
    /// function, because the two ends are equal sizes (refer to [`Self::set_root_number`]).
    fn make_equal_external(&mut self, this: Id<GNode>, a1: Id<GNode>, relation: i32) -> Id<DNode> {
        let p = self.partition_of(this);
        let list = self.partitions[p].system_dimensions;
        let d = self.make_identical(p, this, a1, list);
        let class = self.equal_size(this).class;
        self.equal_size_mut(a1).class = class;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a1].bonds) {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let other = self.partner(h);
            if self.g_nodes[other].equal_size.is_some() && self.equal_size(other).class != class {
                self.merge_equal_size_classes(other, class);
            }
        }
        let root = if relation == 2 { 3 } else { 1 };
        self.d_nodes[d].data.set_root(root, true, 0);
        d
    }

    /// `DCM2_ap_node::move_to_list(list)` (0x61e270) of the hes node of the d node `x` from the list +528 of `from`
    /// to the list of `to`: an active hes node goes to the head of the list of `to` and the active counts change, a
    /// passive hes node goes to the tail with its plan sequence (+68). The handler (+16) gets `to`. O(h).
    fn move_hes_node(&mut self, from: Id<GNode>, to: Id<GNode>, x: Id<DNode>) {
        let source = self.equal_size_mut(from);
        let k = source
            .hes
            .iter()
            .position(|&y| y == x)
            .expect("the hes node is in the list +528 of its equal size");
        source.hes.remove(k);
        let active = k < source.active;
        if active {
            source.active -= 1;
        }
        let sequence = source
            .hes_sequence
            .iter()
            .position(|&(y, _)| y == x)
            .map(|i| source.hes_sequence.remove(i));
        let target = self.equal_size_mut(to);
        if active {
            target.hes.insert(0, x);
            target.active += 1;
        } else {
            target.hes.push(x);
        }
        target.hes_sequence.extend(sequence);
        if let Some(
            EqualLink::Handler { size, .. } | EqualLink::Derivative { size, .. } | EqualLink::Parameter { size, .. },
        ) = self.d_nodes[x].equal.as_mut()
        {
            *size = to;
        }
    }

    /// `DCM2_equal_dist::erase()` (slot 21, 0x488f50) of the equal size `g` after [`Self::equal_dist_make_equal`]:
    /// the hes list is empty, thus no handler gets slot 21. Then `DCM2_g_node::erase` (0x5fb5b0) of an internal node:
    /// no `erasing` notice and no `erased_node`. The node leaves its list, and the erase frees the bond list, the
    /// radius bond list, the geometry, and the node. O(1).
    ///
    /// # Panics
    ///
    /// If the size has a hes node, a bond, or a radius bond: the erase of their d and r nodes is not measured.
    pub(crate) fn erase_equal_dist(&mut self, g: Id<GNode>) {
        assert!(
            self.equal_size(g).hes.is_empty(),
            "DCM2_equal_dist::erase (0x488f50) of an equal size with a hes node is not measured"
        );
        let list = self.g_nodes[g].bonds;
        let radius = self.g_nodes[g].radius_bonds;
        assert!(
            self.bond_lists[list].is_empty() && radius.is_none_or(|l| self.radius_bond_lists[l].is_empty()),
            "DCM2_g_node::erase (0x5fb5b0) of an equal size with a bond or a radius bond is not measured"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the equal size is in the arena");
        self.bond_lists.remove(list);
        if let Some(l) = radius {
            self.radius_bond_lists.remove(l);
        }
        self.geometries.remove(node.geometry);
    }

    /// The static `merge_equal_size_classes(es, class)` (0x4822b0): `es` gets the class (+544), then the walk of its
    /// bond list (+168) from the head: the equal size (slot 266) at the other end of each COINCIDENT (+236 is 6)
    /// with a different class gets the same merge. The original unrolls the recursion to the depth 9, with the same
    /// order. O(n + b) in the equal sizes and their bonds.
    pub(crate) fn merge_equal_size_classes(&mut self, es: Id<GNode>, class: i32) {
        self.equal_size_mut(es).class = class;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[es].bonds) {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let other = self.partner(h);
            if self.g_nodes[other].equal_size.is_some() && self.equal_size(other).class != class {
                self.merge_equal_size_classes(other, class);
            }
        }
    }

    /// `DCM2_equal_dist::relative_measuring_definition(a1, &sign, &d)` (0x487920) of the equal size `this`: the
    /// relation of the two sizes, the sign, and the d node. O(h²) in the hes nodes.
    ///
    /// With an empty hes list on one side, the result is 0. Else for each hes node of `this` and each hes node of `a1`
    /// (the two lists from the head, active and passive): [`Self::calculate_relative_measuring_definition`] with
    /// `true`, 0, and the sign. The codes 4 and 5 give their state at once, with the d node of `a1` (the sign output
    /// is not null). The first code 6 keeps its state. After the walk, two defining hes nodes
    /// ([`Self::equal_size_defining`]) with the code 6 give its state (no sign). Else the result is the kept state.
    ///
    /// # Panics
    ///
    /// As [`Self::calculate_relative_measuring_definition`] and [`Self::equal_size_defining`].
    pub(crate) fn relative_measuring_definition(
        &self,
        this: Id<GNode>,
        a1: Id<GNode>,
    ) -> (i32, i32, Option<Id<DNode>>) {
        let (own, other) = (&self.equal_size(this).hes, &self.equal_size(a1).hes);
        if own.is_empty() || other.is_empty() {
            return (0, 0, None);
        }
        let mut kept = 0;
        let mut sign = 0;
        for &x in own {
            for &y in other {
                let r = self.calculate_relative_measuring_definition(x, y, true, 0, true);
                sign = r.sign;
                if matches!(r.code, 4 | 5) {
                    return (r.state, sign, Some(y));
                }
                if kept == 0 && r.code == 6 {
                    kept = r.state;
                }
            }
        }
        if let (Some(x), Some(y)) = (self.equal_size_defining(this), self.equal_size_defining(a1)) {
            let r = self.calculate_relative_measuring_definition(x, y, true, 0, false);
            if r.code == 6 {
                return (r.state, sign, None);
            }
        }
        (kept, sign, None)
    }

    /// `DCM2_equal_distance_handler::equivalent_bond(a1)` (0x46f6d0) of the handler of the internal distance `d`.
    /// The result is 0 (the same order of the ends), 1 (the ends exchanged), 2 (the help points differ), or 3 (no
    /// equivalence). O(1) for the type classes.
    ///
    /// With (A, B) the ends of `d` and (C, D) the ends of `a1`: with no type class of A
    /// ([`Self::node_type_class`]), C = B and D = A give 1, C = A and D = B give 0, else 3. With a type class, the
    /// same tests use `same_type_class` (0x27d6f0: the same class, or the same node if one of the two has no
    /// class), and the test of 1 comes first. Then, if the help point class (+280) of `d` is more than 1 (unsigned)
    /// or differs from that of `a1`, two different help point counts, a count of 1 or less, or two different classes
    /// give 2.
    ///
    /// # Panics
    ///
    /// As [`Self::node_type_class`] and [`Self::n_help_points`].
    pub(crate) fn equivalent_bond(&self, d: Id<DNode>, a1: Id<DNode>) -> i32 {
        let [v4, v5] = self.merge_ends(d);
        let [v7, v8] = self.merge_ends(a1);
        let same = |a: Id<GNode>, b: Id<GNode>| match (self.node_type_class(a), self.node_type_class(b)) {
            (Some(x), Some(y)) => x == y,
            _ => a == b,
        };
        let order = if self.node_type_class(v4).is_none() {
            if v7 == v5 && v8 == v4 {
                1
            } else if v7 == v4 && v8 == v5 {
                0
            } else {
                return 3;
            }
        } else if same(v4, v8) && same(v5, v7) {
            1
        } else if same(v4, v7) && same(v5, v8) {
            0
        } else {
            return 3;
        };
        let class = self.d_nodes[d].help_point_class;
        let same_class = self.d_nodes[a1].help_point_class == class;
        let unsigned_class = u32::try_from(class).unwrap_or(u32::MAX);
        if unsigned_class > 1 || !same_class {
            let count = self.n_help_points(d);
            if count != self.n_help_points(a1) || count <= 1 || !same_class {
                return 2;
            }
        }
        order
    }

    /// `DCM2_equal_distance_handler::calculate_relative_measuring_definition(a1, &state, a3, a4, &sign)` (0x46f820)
    /// of the handler of the internal distance `d`. `want_sign` tells if the sign output is not null. O(1) for the
    /// type classes.
    ///
    /// 1. The state is 0, and the sign 0. [`Self::equivalent_bond`] gives 3 for its result 2, and 2 for its result 3.
    ///    The result 1 exchanges the two ends of `a1`.
    /// 2. The half space rules (`g_can_have_half_space`, 0x384d10, [`Self::half_space_rule`]) of the ends (A, B) of
    ///    `d` and of the ends of `a1`. If no pair of rules can give a half space, the result is 1.
    /// 3. The half spaces +92 and +96 of the two d nodes (+96 of `a1` and then +92 for the exchanged ends). With no
    ///    half space that can act (`LABEL_18` with the two flags clear), the result is 4 with the state 1, and the
    ///    sign comes from the half spaces of A or B, if there are some.
    ///
    /// # Panics
    ///
    /// For half spaces that act (the decompiled lines 287 to 538, `LABEL_20`, with `parallel_alignment_sign`,
    /// 0x3b9a30): task B.4. Also as [`Self::equivalent_bond`].
    pub(crate) fn calculate_relative_measuring_definition(
        &self,
        d: Id<DNode>,
        a1: Id<DNode>,
        a3: bool,
        a4: i32,
        want_sign: bool,
    ) -> RelativeDefinition {
        let mut sign = 0;
        let result = |code: i32, state: i32, sign: i32| RelativeDefinition { code, state, sign };
        let [v9, v69] = self.merge_ends(d);
        let [mut v11, mut v12] = self.merge_ends(a1);
        let swapped = match self.equivalent_bond(d, a1) {
            2 => return result(3, 0, sign),
            3 => return result(2, 0, sign),
            order => order == 1,
        };
        if swapped {
            std::mem::swap(&mut v11, &mut v12);
        }
        let help = |x: Id<DNode>, g: Id<GNode>| {
            let index = usize::from(self.merge_ends(x)[0] != g);
            self.d_nodes[x].data.help_points[index]
        };
        let (mut have, mut v71) = self.half_space_rule(self.d_nodes[d].kind.0, v9, v69, [help(d, v9), help(d, v69)]);
        let (mut v21, v23) = self.half_space_rule(self.d_nodes[a1].kind.0, v11, v12, [help(a1, v11), help(a1, v12)]);
        if !((v23 && v71) || (v21 && have)) {
            return result(1, 0, sign);
        }
        let [own92, own96] = self.d_nodes[d].data.half_spaces;
        let [other92, other96] = self.d_nodes[a1].data.half_spaces;
        let mut v89 = 0;
        if have {
            v89 = own92;
            have = v89 != 0;
        }
        let mut v92 = 0;
        if v71 {
            v92 = own96;
            v71 = v92 != 0;
        }
        let mut v30 = if v21 { other92 } else { 0 };
        let mut v32 = if v23 { other96 } else { 0 };
        // `true` when the code goes to `LABEL_64` (the sign test of B) with no test of `LABEL_18`.
        let mut to_64 = false;
        let mut v34 = false;
        if swapped {
            if v21 {
                v30 = other96;
                v21 = v30 != 0;
                v34 = v21 && have;
                if v23 {
                    v32 = other92;
                } else {
                    v32 = 0;
                    if v34 {
                        self.relative_definition_with_half_spaces();
                    }
                    v21 = v30 != 0;
                    to_64 = true;
                }
            } else {
                v30 = 0;
                if v23 {
                    v32 = other92;
                } else {
                    v21 = v23;
                    to_64 = true;
                }
            }
        } else {
            v21 = v30 != 0;
            v34 = v21 && have;
        }
        if !to_64 {
            let v26 = v32 != 0 && v71;
            if v26 || v34 {
                self.relative_definition_with_half_spaces();
            }
            if want_sign && have && v32 != 0 {
                sign = 2 * i32::from(v32 != v89) - 1;
                return result(4, 1, sign);
            }
        }
        if v21 && want_sign && v71 {
            sign = 2 * i32::from(v92 != v30) - 1;
        }
        let _ = (a3, a4);
        result(4, 1, sign)
    }

    /// `LABEL_20` of `calculate_relative_measuring_definition` (0x46f820): the relative definition of two internal
    /// distances whose half spaces act.
    ///
    /// # Panics
    ///
    /// Always: the path needs `parallel_alignment_sign` (0x3b9a30) and the half spaces of the internal distances
    /// (task B.4).
    fn relative_definition_with_half_spaces(&self) -> ! {
        not_in_slice(
            "the half spaces of calculate_relative_measuring_definition (LABEL_20, parallel_alignment_sign 0x3b9a30)",
            0x46_f820,
            "B.4",
        )
    }

    /// `DCM2_merge_equal_distance(system, a2)` (0x8b6a80, decompiled lines 1368 and 1501 of `prune_overconstrained`)
    /// of the partition `p`. The result is `true` if two equal sizes merge. O(n² · h²) for n nodes of the unknown list
    /// and h hes nodes of an equal size.
    ///
    /// The rule returns `false` if the EQUAL_DISTANCE count (global data +60) is 1 or less, or if the head of the
    /// unknown list (+56) has no type class (`DCM2_g_node::type_class`). Each node A of the unknown list, from the head
    /// to the node before the last, with an equal size (slot 270, `equal_dist`) whose type class has no flag F1:
    ///
    /// 1. The type class of A gets F1, and a new flag F2 starts.
    /// 2. Each node B after A, to the last, with an equal size whose type class has no flag F2, gives that class F2.
    ///    If the identity class (+144) of A is 0 or less or not the class of B, and `should_merge(A, B, a2, stack)`
    ///    ([`Self::should_merge`]) is `true`: slot 368 of A (`make_equal(B, null, null)`,
    ///    [`Self::equal_dist_make_equal`]) merges B into A, and each d node of the stack, from the top, gets slot 58
    ///    (`prune(14)`, [`Self::ed_prune`]). The result is `true`.
    ///
    /// The merge erases B, and the walk reads the next node before the call. The port walks a copy of the list and
    /// skips the erased nodes.
    ///
    /// Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lz): the result of
    /// the call of the line 1368 is `true` in 76 scenarios.
    ///
    /// # Panics
    ///
    /// For an equal size with no type class, and as [`Self::should_merge`], [`Self::equal_dist_make_equal`], and
    /// [`Self::ed_prune`].
    pub(crate) fn merge_equal_distance(&mut self, p: Id<super::Partition>, a2: bool) -> bool {
        if self.partitions[p].global_data.equal_distances <= 1 {
            return false;
        }
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let Some(&head) = nodes.first() else {
            return false;
        };
        if self.node_type_class(head).is_none() {
            return false;
        }
        let class_of = |s: &Self, g: Id<GNode>| {
            s.node_type_class(g)
                .expect("DCM2_merge_equal_distance (0x8b6a80) reads the type class of an equal size")
        };
        let mut first_flag = std::collections::HashSet::new();
        let mut result = false;
        for (i, &a) in nodes.iter().enumerate().take(nodes.len().saturating_sub(1)) {
            if !self.g_nodes.contains(a) || !self.is_equal_dist(a) || !first_flag.insert(class_of(self, a)) {
                continue;
            }
            let mut second_flag = std::collections::HashSet::new();
            for &b in &nodes[i + 1..] {
                if !self.g_nodes.contains(b) || !self.is_equal_dist(b) || !second_flag.insert(class_of(self, b)) {
                    continue;
                }
                let class = self.g_nodes[a].identity_class;
                if class > 0 && class == self.g_nodes[b].identity_class {
                    continue;
                }
                let mut stack = Vec::new();
                if self.should_merge(a, b, a2, Some(&mut stack)) {
                    let _ = self.equal_dist_make_equal(a, b, None, None);
                    for &d in stack.iter().rev() {
                        let _ = self.ed_prune(d);
                    }
                    result = true;
                }
            }
        }
        result
    }

    /// `DCM2_equal_dist::should_merge(a1, a2, stack)` (0x488440) of the equal size `this`. The result is `true` if
    /// the two sizes measure the same pairs. O(h²) for h hes nodes of each size.
    ///
    /// 1. `false` for the same node, for the same class (+544), for `causes_tc_contradiction(this, a1, IDENTICAL)`,
    ///    and for a type class of `this` or of `a1` with a contradiction (if `this` has a type class).
    /// 2. If the two sizes are unmovable (slot 94), `false` if their sizes (slot 377) differ by more than the linear
    ///    resolution.
    /// 3. For each hes node X of `a1` and each hes node Y of `this`, each list from its head:
    ///    `calculate_relative_measuring_definition(X, &state, a2, 0, null)` of the handler of Y
    ///    ([`Self::calculate_relative_measuring_definition`]). The codes 1, 4, and 6 push X onto the stack (if there
    ///    is one) and set the result `true`. The codes 2 and 5 go to the next pair. Each other code gives `false`.
    ///
    /// The two walks are the inline code of `DCM2_equal_size_util::get_next_hes_all` (0x488e20): they read each hes
    /// node, also a passive one (+52 is 1), and not only the active hes nodes of `get_next_hes` (0x488c80). Measured
    /// with `gdb` in the `matrix` seed 4307 (the first `re_evaluate`): `DCM2_merge_equal_distance` merges the equal size
    /// of two passive internal distances (the lines 1 and 4 to the point 8) into the size of the lines 1 and 4 to
    /// the circle 11 and the point 6.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals ([`Self::equal_size_util_counts`]), and as the callees.
    pub(crate) fn should_merge(
        &mut self,
        this: Id<GNode>,
        a1: Id<GNode>,
        a2: bool,
        mut stack: Option<&mut Vec<Id<DNode>>>,
    ) -> bool {
        if this == a1 || self.equal_size(this).class == self.equal_size(a1).class {
            return false;
        }
        let tt = self.active_tt(self.partition_of(this));
        if self.causes_identical_contradiction(this, a1, tt) {
            return false;
        }
        if let Some(c) = self.node_type_class(this) {
            let contradicted = |s: &Self, c: Option<Id<super::type_classes::TypeClass>>| {
                c.is_some_and(|c| s.type_classes.class(c).includes_contradiction())
            };
            if contradicted(self, Some(c)) || contradicted(self, self.node_type_class(a1)) {
                return false;
            }
        }
        if self.unmovable(this)
            && self.unmovable(a1)
            && (self.equal_scalar_size(this) - self.equal_scalar_size(a1)).abs() > self.globals.resolutions.linear
        {
            return false;
        }
        let _ = (self.equal_size_util_counts(this), self.equal_size_util_counts(a1));
        let (own, other) = (self.equal_size(this).hes.clone(), self.equal_size(a1).hes.clone());
        let mut result = false;
        for &x in &other {
            for &y in &own {
                let r = self.calculate_relative_measuring_definition(y, x, a2, 0, false);
                match r.code {
                    1 | 4 | 6 => {
                        if let Some(stack) = stack.as_deref_mut() {
                            stack.push(x);
                        }
                        result = true;
                    }
                    2 | 5 => {}
                    _ => return false,
                }
            }
        }
        result
    }

    /// The half spaces of the found d node `found` after the merge in `make_eqd_and_merge` (0x465f10, decompiled
    /// lines 119 to 150): a half space 0 of `found` takes the half space of the new d node `d` for the same end.
    /// The end of the first bond of `found` is `g1` or the other end. O(1).
    pub(crate) fn merge_half_spaces(&mut self, g1: Id<GNode>, d: Id<DNode>, found: Id<DNode>) {
        let first = self.merge_ends(found)[0];
        let [mut v20, mut v21] = self.d_nodes[found].data.half_spaces;
        let [new92, new96] = self.d_nodes[d].data.half_spaces;
        let same = first == g1;
        if v20 == 0 {
            v20 = if same { new92 } else { new96 };
        }
        if v21 == 0 {
            v21 = if same { new96 } else { new92 };
        }
        self.d_nodes[found].data.half_spaces = [v20, v21];
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::kinds::GeometryKind;
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 thru 6, the EQUAL_DISTANCE 11 of the pairs (1, 2) and (3, 4), and the EQUAL_DISTANCE 12 of the
    /// pairs (3, 4) and (5, 6). The result has the g nodes and the two EQUAL_DISTANCE d nodes.
    fn two_equal_distances() -> (System<TestApp>, Vec<Id<GNode>>, [Id<DNode>; 2]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let points = [[0.0, 0.0], [3.0, 1.0], [0.0, 5.0], [2.0, 5.5], [6.0, 0.0], [6.0, 3.0]];
        for (k, p) in points.iter().enumerate() {
            s.app.shapes.insert(k + 1, Shape::Point(*p));
        }
        let g: Vec<_> = (1..=6)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        s.app.dimensions.insert(11, (DType::EqualDistance, 0.0));
        s.app.dimensions.insert(12, (DType::EqualDistance, 0.0));
        let first = s
            .add_d4(AppPtr::from_addr(11), g[0], g[1], g[2], g[3])
            .expect("an equal distance");
        let second = s
            .add_d4(AppPtr::from_addr(12), g[2], g[3], g[4], g[5])
            .expect("an equal distance");
        (s, g, [first, second])
    }

    #[test]
    fn find_equal_size_finds_the_internal_distance_of_the_same_pair() {
        let (mut s, g, [first, second]) = two_equal_distances();
        s.prepare_equal_distance_for_resolve(first, false);
        let Some(EqualLink::Owner { size, internal: old }) = s.d_nodes[first].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        assert_eq!(
            s.find_equal_size(g[2], g[3], old[1], [0, 0], old[1]),
            None,
            "the d node itself is skipped"
        );
        s.prepare_equal_distance_for_resolve(second, false);
        let Some(EqualLink::Owner { internal: new, .. }) = s.d_nodes[second].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        assert_eq!(
            s.find_equal_size(g[2], g[3], new[0], [0, 0], new[0]),
            Some((size, old[1]))
        );
        assert_eq!(
            s.find_equal_size(g[3], g[2], new[0], [0, 0], new[0]),
            Some((size, old[1])),
            "the other end finds the same d node"
        );
        assert_eq!(
            s.find_equal_size(g[2], g[3], new[0], [1, 2], new[0]),
            Some((size, old[1])),
            "a half space 0 of the found d node agrees with each half space"
        );
        assert_eq!(s.find_equal_size(g[4], g[5], new[1], [0, 0], new[1]), None);
    }

    #[test]
    fn the_second_equal_distance_on_a_pair_merges_its_size_into_the_first_size() {
        let (mut s, _, [first, second]) = two_equal_distances();
        s.prepare_equal_distance_for_resolve(first, false);
        let Some(EqualLink::Owner { size, internal: old }) = s.d_nodes[first].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        let class = s.equal_size(size).class;
        let sizes_before = s.g_nodes.iter().filter(|(_, n)| n.equal_size.is_some()).count();
        s.prepare_equal_distance_for_resolve(second, false);
        let Some(EqualLink::Owner {
            size: merged,
            internal: new,
        }) = s.d_nodes[second].equal
        else {
            panic!("slot 89 gave the d node its equal size");
        };
        assert_eq!(
            merged, size,
            "the new size goes into the size of the first EQUAL_DISTANCE"
        );
        assert_eq!(s.equal_size(size).class, class);
        let sizes_after = s.g_nodes.iter().filter(|(_, n)| n.equal_size.is_some()).count();
        assert_eq!(sizes_after, sizes_before, "make_equal erases the new size");
        // The pruned new d node (3, 4) is passive at the tail. The new d node (5, 6) is the last active hes node
        // that went to the head.
        let es = s.equal_size(size);
        assert_eq!(es.hes, vec![new[1], old[1], old[0], new[0]]);
        assert_eq!(es.active, 3);
        for x in new {
            assert_eq!(s.equal_size_of_d(x), Some(size));
        }
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(
            s.d_nodes[new[0]].s_status[k], 14,
            "slot 58 prunes the new d node with the status 14"
        );
        assert_eq!(s.geometry(size).kind, GeometryKind::NUMBER);
    }

    #[test]
    fn merge_equal_size_classes_walks_the_coincidents_of_the_sizes() {
        let (mut s, _, _) = two_equal_distances();
        let p = s.main;
        let [a, b, c, d] = [7, 8, 9, 10].map(|class| s.new_equal_dist(p, class));
        let list = s.partitions[p].system_dimensions;
        let _ = s.construct_plain_d_node(a, b, ConstraintKind::COINCIDENT, list);
        let _ = s.construct_plain_d_node(c, b, ConstraintKind::COINCIDENT, list);
        let _ = s.construct_plain_d_node(c, d, ConstraintKind::DISTANCE, list);
        s.merge_equal_size_classes(a, 2);
        assert_eq!(
            [a, b, c, d].map(|x| s.equal_size(x).class),
            [2, 2, 2, 10],
            "the walk goes along the COINCIDENT d nodes in the two directions, and not along a DISTANCE"
        );
    }

    /// The COINCIDENT of two equal sizes gets no root: slot 60 (`set_root_number`) returns before the root function,
    /// which reads a geometry cache that an equal size does not have.
    #[test]
    fn the_coincident_of_two_equal_sizes_gets_no_root() {
        let (mut s, _, _) = two_equal_distances();
        let p = s.main;
        let [a, b] = [5, 6].map(|class| s.new_equal_dist(p, class));
        let list = s.partitions[p].system_dimensions;
        let d = s.make_unpruned_constraint(a, b, ConstraintKind::COINCIDENT, list);
        let roots = (s.d_nodes[d].data.root(0), s.d_nodes[d].data.root(1));
        s.set_root_number(d);
        assert_eq!((s.d_nodes[d].data.root(0), s.d_nodes[d].data.root(1)), roots);
    }

    #[test]
    fn make_equal_of_one_class_does_nothing() {
        let (mut s, _, _) = two_equal_distances();
        let p = s.main;
        let [a, b] = [4, 4].map(|class| s.new_equal_dist(p, class));
        assert_eq!(s.equal_dist_make_equal(a, b, None, None), None);
        assert!(s.g_nodes.contains(b), "the same class keeps the argument");
    }

    /// `should_merge` gives `false` for one node, for one class, and for two sizes with no active hes node.
    #[test]
    fn should_merge_needs_two_classes_and_a_pair_of_hes_nodes() {
        let (mut s, _, _) = two_equal_distances();
        let p = s.main;
        let [a, b, c] = [5, 6, 6].map(|class| s.new_equal_dist(p, class));
        let mut stack = Vec::new();
        assert!(!s.should_merge(a, a, false, Some(&mut stack)));
        assert!(!s.should_merge(b, c, false, Some(&mut stack)));
        assert!(!s.should_merge(a, b, false, Some(&mut stack)));
        assert!(stack.is_empty());
        assert!(
            !s.merge_equal_distance(p, false),
            "the EQUAL_DISTANCE count of a partition that is not prepared is 0"
        );
    }

    #[test]
    fn calculate_relative_measuring_definition_of_point_distances_gives_2_or_1() {
        let (mut s, _, [first, second]) = two_equal_distances();
        s.prepare_equal_distance_for_resolve(first, false);
        let Some(EqualLink::Owner { internal, .. }) = s.d_nodes[first].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        let r = s.calculate_relative_measuring_definition(internal[0], internal[1], true, 0, true);
        assert_eq!(
            r,
            RelativeDefinition {
                code: 2,
                state: 0,
                sign: 0
            },
            "two different pairs: no equivalent bond"
        );
        let r = s.calculate_relative_measuring_definition(internal[0], internal[0], true, 0, true);
        assert_eq!(
            r,
            RelativeDefinition {
                code: 1,
                state: 0,
                sign: 0
            },
            "two points can have no half space"
        );
        let _ = second;
    }
}
