//! `DCM2_subdiagram::sufficient_path` (0xac0020), `path_enforcing_equivalence` (0xabfe50), the walk of
//! `equivalence_path_between` (0xab3560 and its part 0xab2bc0), and the angle step of `remove_equivalence_with`
//! (0xac0da0) with `make_geometries_perpendicular` (0xac0680) (task N.3, part o).
//!
//! # The measurement (with `gdb`)
//!
//! In the mode 0 drags of `c8_rectangle` and `c8_polygon`, the owner of the angle component of the record has an
//! index of 0 or more. Thus `sufficient_path` calls `path_enforcing_equivalence` with the bond type 3, and each call
//! gives 1. The subdiagram bytes +362, +368, and +374 are 0.
//!
//! 1. `c8_rectangle`: the walk from the line 5 to the line 6 (and from 6 to 5) finds a direct bond. Then
//!    `make_geometries_perpendicular(member, a)` calls `DCM2_t_make_perpendicular(a1, a2, root, true, T)`
//!    (0xb1efc0) with the root 3 (6 onto 5) or 1 (5 onto 6).
//! 2. `c8_polygon`: the walk from the line 6 to the line 7 has no direct bond. It goes through the line 5 (the part
//!    0xab2bc0 from 5 to 7), and the same occurs from 7 to 6. The parallel step calls `DCM2_t_make_parallel` with the
//!    root 1, and the perpendicular step calls 0xb1efc0 with the root 1 or 3.

use dcm_frustum::app::Application;

use super::children::{Record, index_record};
use super::process::required;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{GNode, VNode};

/// The type bits of the geometries with a position (0xF847F, `value(true)`, slot 169).
const POSITION_TYPE_BITS: u32 = 0x000F_847F;

/// The type bits of a set (0x4000380): the walk does not go to a set for the bond types 0 to 2 and 4 to 6.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The bond type 4 of `equivalence_path_between`: an equal radius.
const RADIUS_BOND: i32 = 4;

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::sufficient_path(a1, a2, bond_type, record, c)` (0xac0020): `true` without "use best code" if
    /// the owner of the component `c` of `record` has an index (+64) less than 0. Else the result of
    /// `path_enforcing_equivalence(a1, a2, bond_type)` (0xabfe50). O(n + b) in the records and the bonds of the walk.
    ///
    /// `path_enforcing_equivalence` makes a new `DCM2_auto_reset_flag`. `a1` cannot have the new flag, thus the
    /// result is [`Self::equivalence_path_between`].
    #[must_use]
    pub fn sufficient_path(
        &self,
        s: &Subdiagram,
        a1: Id<GNode>,
        a2: Id<GNode>,
        bond_type: i32,
        record: Record,
        c: usize,
    ) -> bool {
        if !self.globals.use_best_code && s.record(record).owners[c] < 0 {
            return true;
        }
        self.equivalence_path_between(s, a1, a2, bond_type)
    }

    /// `DCM2_subdiagram::equivalence_path_between(from, to, bond_type, flag, null, false, true)` (0xab3560) with a new
    /// `DCM2_auto_reset_flag`: `true` if a walk along the bonds of the bit `bond_type` goes from `from` to `to`. Each
    /// caller of the port makes a new flag, thus `from` does not have it. O(n · b) in the records and the bonds.
    ///
    /// The flag clears at the end of the walk, thus the visited nodes are a local list. Refer to `path_walk`.
    #[must_use]
    pub fn equivalence_path_between(&self, s: &Subdiagram, from: Id<GNode>, to: Id<GNode>, bond_type: i32) -> bool {
        let mut flagged = Vec::new();
        self.path_walk(s, from, to, bond_type, &mut flagged)
    }

    /// The part 0xab2bc0 of `equivalence_path_between` with no stack, `a7` false, and `a8` true. The recursion also
    /// gives `a7` false. O(n · b) in the records and the bonds of the walk.
    ///
    /// `from` gets the flag (slot 144, `set_flag`). If `from` has a record (+296), each bond of its list (+168) whose
    /// d node has the bit `bond_type` in its property bits (+284) is a candidate. A set member at an end of a v record
    /// has the record of `init_numerics` with the index 0 ([`Subdiagram::set_members`]), thus it counts as a fixed
    /// neighbour. Measured with `gdb` in the `wide` model of the seed 911: the walk from the internal line of a dragged
    /// bi-scalable set finds the PARALLEL to the fixed translation-only line.
    ///
    /// 1. For a member `from` (+64 > 0), a passive bond (+52) needs an active pair, the bit 0 of the flags (+296) or
    ///    the type 2 (+236) of the d node, and a member at the other end. For a fixed neighbour `from`, the other end
    ///    must have a record.
    /// 2. The v record of the d node (slot 824) must be `required` and not `partially_occ`. In the diagnostic mode
    ///    (+177), a renormalised d node (slot 82, 0x3fe3a0) counts only if its partner is between rigid nodes (slot
    ///    147 of the partner). Measured with `gdb` in the COMSOL model of the seed 839 (step 144, the first
    ///    `resolvable`): the walk from the line 21 skips the renormalised PERPENDICULAR to the line 26 (vtable
    ///    0xdbbea0). The byte +368 is clear (measured). A d node with no v record counts only if slot 2096
    ///    (`internal_to_set`) is true. Measured
    ///    with `gdb` in `x2_comsol_pattern` (step 801, the aborts 2644 and 2651): the IDENTICAL c134 and the PARALLEL
    ///    c135 of the fixed line c45 have no v record, and slot 2096 gives 0.
    /// 3. A set at the other end does not count for the bond types 0 to 2 and 4 to 6.
    /// 4. The other end `to` gives `true`. Else the walk continues from the other end if that node does not have the
    ///    flag.
    ///
    /// After the bonds (LABEL_20), with the byte +362, a record with a parent (+60) walks to the node of its parent,
    /// and a record with no parent walks to the node of each child (the members from the index +64 whose +60 is that
    /// index). `to` gives `true`, and a node with no flag continues the walk. Then the bond type 4 with the byte +374
    /// clear gives the result of `radius_walk`. For the bond type 3, the offsets (`n_offsets`, +192) of `from` and
    /// `to` give nothing, because the port has no offset geometry. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For a d node with no v record that is internal to a set (slot 2096, task B.5).
    fn path_walk(
        &self,
        s: &Subdiagram,
        from: Id<GNode>,
        to: Id<GNode>,
        bond_type: i32,
        flagged: &mut Vec<Id<GNode>>,
    ) -> bool {
        flagged.push(from);
        let from_record = Self::numeric_record(s, from);
        if let Some(from_record) = from_record {
            let from_member = from_record.index > 0;
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[from].bonds) {
                let d = self.bonds[h].d_node;
                if (self.d_nodes[d].properties >> bond_type) & 1 == 0 {
                    continue;
                }
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let other = self.bonds[pair].g_node;
                let other_record = Self::numeric_record(s, other);
                if from_member {
                    let node = &self.d_nodes[d];
                    let other_member = other_record.is_some_and(|r| r.index > 0);
                    if self.bonds[h].passive
                        && (self.bonds[pair].passive || (node.flags & 1 == 0 && node.kind.0 != 2) || !other_member)
                    {
                        continue;
                    }
                } else if other_record.is_none() {
                    continue;
                }
                // Slot 103 gives the v record. With no record, slot 262 (`internal_to_set`, 0x404ad0) of the d node
                // decides (the call at 0xab2e76).
                let Some(v) = s.v.iter().find(|r| r.node == VNode::D(d)) else {
                    assert!(
                        !self.internal_to_set(d),
                        "a d node internal to a set with no v record in equivalence_path_between (0xab2bc0) comes with \
                         task B.5"
                    );
                    continue;
                };
                if !required(v) || v.partially_occ() {
                    continue;
                }
                // The diagnostic step (decompiled lines 312 to 348): in the diagnostic mode (+177), a renormalised d
                // node (slot 82) with a v record in `s` counts only if slot 147 (`between_rigid(false)`, 0x4008d0) of
                // its partner (slot 162, `renormalise_partner`, 0x3fe4f0: +312) is true. The search of the v array
                // finds the record of `d` itself.
                if s.diagnostic
                    && let Some(renormalised) = self.split_nodes.renormalised.get(&d)
                    && !self.d_between_rigid(renormalised.partner, false)
                {
                    continue;
                }
                let set = other_record.is_some_and(|r| self.geometry(r.node).type_bit & SET_TYPE_BITS != 0);
                if (bond_type & !4) <= 2 && set {
                    continue;
                }
                if other == to {
                    return true;
                }
                if !flagged.contains(&other) && self.path_walk(s, other, to, bond_type, flagged) {
                    return true;
                }
            }
        }
        // LABEL_20 with the byte +362: a child walks to its parent, and a record with no parent walks to its children
        // (the members from the index +64 with +60 equal to that index).
        if let Some(own) = from_record.filter(|_| s.children_collapsed) {
            let next: Vec<Id<GNode>> = if own.children != 0 {
                vec![s.record(index_record(own.children)).node]
            } else {
                let start = usize::try_from(own.index.max(0)).unwrap_or(0);
                s.g.iter()
                    .skip(start)
                    .filter(|r| r.children == own.index)
                    .map(|r| r.node)
                    .collect()
            };
            for node in next {
                if node == to {
                    return true;
                }
                if !flagged.contains(&node) && self.path_walk(s, node, to, bond_type, flagged) {
                    return true;
                }
            }
        }
        if bond_type == RADIUS_BOND && !s.params_374 {
            return self.radius_walk(s, from, to, flagged);
        }
        false
    }

    /// The radius walk of `equivalence_path_between` (0xab2bc0, decompiled lines 155 to 208): the bond type 4 with
    /// the byte +374 clear, after the bonds and the children. The node `from` does not need a record. O(r · h) in the
    /// radius bonds and the hren nodes, plus the walks.
    ///
    /// For each of the first n radius bonds of `from` (the list +176, n the active count +16), the r node
    /// (`DCM2_hr_node::radius_node`) gives its radius freedom (slot 163). A plain r node has none, and the walk goes
    /// to the next bond. For a radius freedom, the walk goes once around the ring of its hren list (+528), from the
    /// head. The owner of the radius bond of the r node of each hren node (`*(*(r +120) +8) +24`) counts only if it
    /// has a record (+296) and is not `from`. Then `to` gives `true`, and a node with no flag continues the walk with
    /// the bond type 4 and `a7` false. At the end of the radius bonds, the result is `false`.
    fn radius_walk(&self, s: &Subdiagram, from: Id<GNode>, to: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> bool {
        let Some(list) = self.g_nodes[from].radius_bonds else {
            return false;
        };
        let active = usize::try_from(self.g_nodes[from].radius_bond_counts.0[0]).unwrap_or(0);
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(active)
        {
            let Some(freedom) = self.r_radius_freedom(self.radius_bonds[h].r_node) else {
                continue;
            };
            let owners: Vec<Id<GNode>> = self
                .radius_freedom_data(freedom)
                .hren
                .iter()
                .map(|x| self.radius_bond_owner(x.r))
                .collect();
            for other in owners {
                if other == from || Self::numeric_record(s, other).is_none() {
                    continue;
                }
                if other == to || (!flagged.contains(&other) && self.path_walk(s, other, to, RADIUS_BOND, flagged)) {
                    return true;
                }
            }
        }
        false
    }

    /// The angle step of `remove_equivalence_with` (0xac0da0, decompiled lines 286 to 352) for the record `a` and the
    /// member `i`. The result is `true` if the loop continues with the next member. O(n + b) in the records and the
    /// bonds of the walk.
    ///
    /// [`Self::angle_equivalence`] gives the value or `None` (then `false`). With `measure`, the query gets the value
    /// ([`Self::add_to_query`]), and the result is `true`. Else the member becomes parallel
    /// ([`Self::make_geometries_parallel`]) or perpendicular ([`Self::make_geometries_perpendicular`]) to `a`. Its
    /// angle component gets the owner of the angle component of `a`, and +96 (parallel) or +104 (perpendicular) gets
    /// `a`. The result is `false`: the loop goes to the concentric step (LABEL_73).
    pub fn angle_branch(
        &mut self,
        s: &mut Subdiagram,
        a: Record,
        i: usize,
        measure: bool,
        query: &mut (bool, f64),
    ) -> bool {
        let Some(v) = self.angle_equivalence(s, a, i) else {
            return false;
        };
        if measure {
            Self::add_to_query(query, v);
            return true;
        }
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        let angle = |g: Id<GNode>| {
            usize::try_from(self.subdiagram_angle_component(s, g)).expect("an angular geometry has an angle component")
        };
        let (a_angle, member_angle) = (angle(a_node), angle(member));
        if self.same_parallel_class(member, a_node) {
            self.make_geometries_parallel(s, member, a_node);
            s.g[i].parallel_to = s.record(a).index;
        } else {
            self.make_geometries_perpendicular(s, member, a_node);
            s.g[i].perpendicular_to = s.record(a).index;
        }
        let owner = s.record(a).owners[a_angle];
        s.set_owner(Record::Member(i), member_angle, owner);
        false
    }

    /// `DCM2_subdiagram::make_geometries_perpendicular(a1, a2)` (0xac0680): `transform_for_make_perpendicular` gives T, and slot 38 (`apply_transform(T, false)`) moves the geometry of `a1`. O(b) in the bonds of the walk.
    pub fn make_geometries_perpendicular(&mut self, s: &mut Subdiagram, a1: Id<GNode>, a2: Id<GNode>) {
        let t = self.transform_for_make_perpendicular(s, a1, a2);
        self.gm_transform(a1, &t);
    }

    /// `DCM2_subdiagram::transform_for_make_perpendicular(a1, a2, T)` (0xac04b0) with T the identity: the rotation
    /// that makes `a1` perpendicular to `a2`. O(b) in the bonds of the walk.
    ///
    /// `DCM2_g_node::relative_alignment(a1, a2)` ([`Self::subdiagram_relative_alignment`]) 4 or 5 selects the variant
    /// 0xb1f0f0 with `alignment == 4`, which [`Self::quarter_turn_root`] gives as a root. Else `alignment_root`
    /// decides the variant of `DCM2_t_make_perpendicular`: with a root, the variant 0xb1efc0 with the flag `true`. If
    /// +178 is clear, it becomes 1 if the rotation is not the identity (`am_i_identity(E, Lg)`). The result is the
    /// rotation composed onto T (`apply(T, A, E, false)`).
    ///
    /// # Panics
    ///
    /// As [`Self::subdiagram_relative_alignment`].
    pub(super) fn transform_for_make_perpendicular(
        &self,
        s: &mut Subdiagram,
        a1: Id<GNode>,
        a2: Id<GNode>,
    ) -> Transform2d {
        let mut rotation = Transform2d::IDENTITY;
        let alignment = self.subdiagram_relative_alignment(a1, a2);
        let root = if Self::quarter_turn(alignment) {
            Some(Self::quarter_turn_root(alignment))
        } else {
            self.alignment_root(s, a1, a2)
        };
        self.t_make_perpendicular(a1, a2, root, &mut rotation);
        let r = self.globals.resolutions;
        if !s.modified {
            s.modified = !rotation.am_i_identity(r.relative, self.globals.linear_accuracy);
        }
        let mut t = Transform2d::IDENTITY;
        rotation.compose_onto(&mut t, r.angular, r.relative, false);
        t
    }

    /// `DCM2_t_make_perpendicular(a, b, T)` (0xb1ee80) for `root` `None`, and `DCM2_t_make_perpendicular(a, b, root,
    /// true, T)` (0xb1efc0) for a root: turn T after it so that the direction of `a` becomes perpendicular to the
    /// direction of `b`. O(1).
    ///
    /// d2 is the direction of `b` and d1 the direction of `a` (slot 172 with `(true, true)`). Without a root, d2 changes
    /// its sign if `d1 × d2 < 0` (`comisd 0.0, x` with `ja`: a NaN does not change the sign). With a root, d2 changes
    /// its sign if bit 1 of `root − 1` is set. The centre is the position of `a` (slot 169) for the type bits
    /// 0xF847F, else the origin. Then `then_rotate(centre, d1 · d2, d1 × d2, L, A, E)` (0xb199c0).
    pub fn t_make_perpendicular(&self, a: Id<GNode>, b: Id<GNode>, root: Option<i32>, t: &mut Transform2d) {
        let view = self.bond_globals().view;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let mut d2 = gb.direction(&view);
        let d1 = ga.direction(&view);
        let reverse = match root {
            None => d1.cross(d2) < 0.0,
            Some(root) => root.wrapping_sub(1) & 2 != 0,
        };
        if reverse {
            d2 = -d2;
        }
        let centre = if self.geometry(a).type_bit & POSITION_TYPE_BITS != 0 {
            ga.value(&view)
        } else {
            d3u::geom::Vec2::ZERO
        };
        let cross = d1.cross(d2);
        let dot = d1.dot(d2);
        let r = self.globals.resolutions;
        t.then_rotate_composed(centre, dot, cross, r.linear, r.angular, r.relative);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;
    use crate::system::nodes::DNode;
    use crate::system::test_app::TestApp;
    use d3u::geom::Vec2;

    /// The bond type 3 of `equivalence_path_between`: a direction.
    const DIRECTION_BOND: i32 = 3;

    /// The system, the subdiagram of the line 2 after `init_numerics`, the nodes l1, l2, p3, and p4, and the d nodes.
    type Model = (System<TestApp>, Subdiagram, [Id<GNode>; 4], Vec<Id<DNode>>);

    /// The subdiagram of the line 2 of `free_angle_lines`: the members l2 and p3, and the fixed neighbours l1 and p4.
    /// No d node has the bit 3 in its property bits.
    fn model() -> Model {
        let (mut s, g, d) = free_angle_lines();
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        for &x in &d {
            s.d_nodes[x].properties &= !(1 << DIRECTION_BOND);
        }
        (s, sub, g, d)
    }

    /// The direction (slot 172) of a geometry in the present view.
    fn direction(s: &System<TestApp>, g: Id<GNode>) -> Vec2 {
        let view = s.bond_globals().view;
        s.bond_geometry(g).direction(&view)
    }

    /// The d nodes 11 (l2 and p3) and 12 (p3 and l1) with the bit 3 give a walk from the member l2 to the fixed line
    /// 1 through the member p3, as the walk from the line 6 to the line 7 of `c8_polygon` goes through the line 5.
    /// With no bond of the bit, the walk gives `false` and does not panic.
    #[test]
    fn the_walk_goes_through_a_member_to_the_end() {
        let (mut s, sub, [l1, l2, p3, p4], d) = model();
        assert!(!s.equivalence_path_between(&sub, l2, l1, DIRECTION_BOND));
        s.d_nodes[d[1]].properties |= 1 << DIRECTION_BOND;
        s.d_nodes[d[2]].properties |= 1 << DIRECTION_BOND;
        let mut flagged = Vec::new();
        assert!(s.path_walk(&sub, l2, l1, DIRECTION_BOND, &mut flagged));
        assert_eq!(flagged, [l2, p3]);
        assert!(s.equivalence_path_between(&sub, l1, l2, DIRECTION_BOND));
        assert!(!s.equivalence_path_between(&sub, l2, p4, DIRECTION_BOND));
    }

    /// A d node with no v record (slot 2096 is false for two different geometries) does not stop the walk: the walk
    /// skips it, thus the path through the member p3 does not exist without the record of the d node 11.
    #[test]
    fn a_d_node_with_no_v_record_is_skipped() {
        let (mut s, mut sub, [l1, l2, p3, _], d) = model();
        s.d_nodes[d[1]].properties |= 1 << DIRECTION_BOND;
        s.d_nodes[d[2]].properties |= 1 << DIRECTION_BOND;
        sub.v.retain(|r| r.node != VNode::D(d[1]));
        let mut flagged = Vec::new();
        assert!(!s.path_walk(&sub, l2, l1, DIRECTION_BOND, &mut flagged));
        assert_eq!(flagged, [l2], "the walk does not get to p3");
        assert!(s.equivalence_path_between(&sub, p3, l1, DIRECTION_BOND));
    }

    /// The owner of the angle component of the fixed line 1 has an index less than 0, thus `sufficient_path` gives
    /// `true` with no walk. The owner of the member line 2 is the line itself, thus the walk decides.
    #[test]
    fn sufficient_path_needs_the_walk_only_for_an_owner_that_is_a_member() {
        let (s, sub, [l1, l2, ..], _) = model();
        let (Some(fixed), Some(member)) = (sub.record_of(l1), sub.record_of(l2)) else {
            panic!("l1 and l2 have records")
        };
        assert!(s.sufficient_path(&sub, l1, l2, DIRECTION_BOND, fixed, 1));
        assert!(!s.sufficient_path(&sub, l2, l1, DIRECTION_BOND, member, 1));
    }

    /// The two variants move the line 2 perpendicular to the line 1. The root 1 keeps the sign of d2 and the root 3
    /// changes it, thus the two results have opposite directions.
    #[test]
    fn t_make_perpendicular_turns_the_line_perpendicular_to_the_other_line() {
        let turned = |root: Option<i32>| {
            let (mut s, _, [l1, l2, ..], _) = model();
            let mut t = Transform2d::IDENTITY;
            s.t_make_perpendicular(l2, l1, root, &mut t);
            s.gm_transform(l2, &t);
            let (d1, d2) = (direction(&s, l1), direction(&s, l2));
            assert!(d1.dot(d2).abs() < 1.0e-12, "{root:?}: {d2:?}");
            d2
        };
        // d1 × d2 = (0.8, 0.6) × (1, 0) = −0.6: without a root, d2 changes its sign as with the root 3.
        assert!(turned(None).dot(turned(Some(3))) > 0.5);
        assert!(turned(Some(1)).dot(turned(Some(3))) < -0.5);
    }

    /// `make_geometries_perpendicular` sets +178 and moves the line 2. The angle step without `measure` then gives
    /// the angle component of the member the owner of the fixed line 1 and writes +104.
    #[test]
    fn the_angle_step_makes_the_member_perpendicular_and_gives_it_the_owner() {
        let (mut s, mut sub, [l1, l2, ..], d) = model();
        let (Some(Record::Fixed(j)), Some(Record::Member(i))) = (sub.record_of(l1), sub.record_of(l2)) else {
            panic!("l1 is a fixed neighbour and l2 is a member")
        };
        s.g_nodes[l1].classes[0] = 5;
        s.g_nodes[l2].classes[0] = -5;
        s.d_nodes[d[0]].properties |= 1 << DIRECTION_BOND;
        let mut query = (false, 0.0);
        assert!(!s.angle_branch(&mut sub, Record::Fixed(j), i, false, &mut query));
        assert_eq!(query, (false, 0.0));
        let index = sub.fixed[j].index;
        assert_eq!(sub.g[i].owners[1], index);
        assert!(!sub.g[i].owned[1]);
        assert_eq!((sub.g[i].perpendicular_to, sub.g[i].parallel_to), (index, 0));
        assert!(sub.modified);
        assert!(direction(&s, l1).dot(direction(&s, l2)).abs() < 1.0e-12);
    }
}
