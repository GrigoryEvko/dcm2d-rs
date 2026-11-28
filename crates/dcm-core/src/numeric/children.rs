//! `DCM2_subdiagram::remove_children()` (0xac7520) and `find_overdefined_angle_loops()` (0xac7170) for the slice
//! (task B.5, part d, with task K.5).
//!
//! # What `remove_children` does
//!
//! 1. With the byte +368 clear: each fixed neighbour and each member with the same original (g node slot 512,
//!    `split_original`, which calls slot 496, `original`, 0x5eef90) go to `collapse_children` (0xabffc0). Then each
//!    pair of members with the same original. A collapse makes the member a child of the other record
//!    (`DCM2_t_make_identical`, `add_child`, and +60 of the child).
//! 2. Each v record with a d node (slot 520) gets the duplicate test of the d nodes. Then each v record with an r node
//!    (slot 536) gets the duplicate test of the radii.
//! 3. `find_overdefined_angle_loops`.
//!
//! In the slice, the original of each node is the node itself, thus no two records have the same original and no
//! collapse occurs. Thus each record has no parent (+60 is 0), and `use_numericg` (0xab0670) gives the record of the
//! node itself. The port only does the tests of the steps 2 and 3, and it panics where the original marks a duplicate
//! (`DCM2_numeric_v::set_duplicate(true, i)`, 0x74e490).
//!
//! # The measurement of `k5_drag_line`
//!
//! The subdiagram of the dragged line has one member (the line), two fixed neighbours (the point 1 and the drag
//! partner), and three v records (the DISTANCE, the PARALLEL, and the COINCIDENT). `remove_children` calls no
//! `collapse_children` and no `set_duplicate(true, i)`. The three calls `set_duplicate(false, −1)` before it come from
//! the start of `process_for_resolve`.

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{FixedState, GNode, VNode};

/// The type bits that are not a geometry (0xA703800): `remove_children` does not collapse such a member.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The data of a d node that the duplicate test of `remove_children` reads: the type (+236), the flag word (+296),
/// and the two ends.
type DuplicateKey = (ConstraintKind, u32, [Id<GNode>; 2]);

/// A record of a subdiagram: a member (+56) or a fixed neighbour (+88), with its index.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Record {
    /// The member with the index
    Member(usize),
    /// The fixed neighbour with the index
    Fixed(usize),
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::use_numericg(g)` (0xab0670) in the slice: the record of `g`. With no parent (+60 is 0), the
    /// record is the record of `g` itself. O(n) in the records.
    ///
    /// # Panics
    ///
    /// If `g` has no record in the subdiagram: the original then reads the record of a different subdiagram at g node
    /// +296. Also if the record has children, which the slice does not have.
    #[must_use]
    pub fn use_numericg(&self, s: &Subdiagram, g: Id<GNode>) -> Record {
        let member = s.g.iter().position(|r| r.node == g).map(Record::Member);
        let fixed = || s.fixed.iter().position(|r| r.node == g).map(Record::Fixed);
        let record = member
            .or_else(fixed)
            .expect("use_numericg (0xab0670) of a node with no record of the subdiagram is not in the slice");
        let children = match record {
            Record::Member(i) => s.g[i].children,
            Record::Fixed(j) => s.fixed[j].children,
        };
        assert!(
            children == 0,
            "use_numericg (0xab0670) of a record with a parent (+60) is not in the slice"
        );
        record
    }

    /// The steps 2 and 3 of `DCM2_subdiagram::remove_children()` (0xac7520) for the slice. O(m²) in the v records.
    ///
    /// The duplicate test of the d nodes: a d node `a` with no duplicate mark, of the type 2 or 4 or with the bit 0 of
    /// +296, is a duplicate if its two ends have one record. A later d node `b` of the same type (+236) is a duplicate
    /// of `a` if `b` joins the same two records as `a`, in the same or the opposite sequence, through two different
    /// graph nodes. Without children, one record has one graph node, thus only the first test can find a duplicate.
    ///
    /// The duplicate test of the radii: a later r node on a circle (the types 2 and 12) with the same record is a
    /// duplicate if slot 656 of the two r nodes gives `true`.
    ///
    /// # Panics
    ///
    /// Where the original marks a duplicate (`set_duplicate`, 0x74e490), and for two r nodes on one circle (slot 656
    /// is not in the port). Also where [`Self::find_overdefined_angle_loops`] panics.
    pub fn remove_children(&self, s: &Subdiagram) {
        self.stop_at_collapse(s);
        let ends: Vec<Option<DuplicateKey>> =
            s.v.iter()
                .map(|r| match r.node {
                    VNode::D(d) => Some((self.d_nodes[d].kind, self.d_nodes[d].flags, self.d_ends(d))),
                    VNode::R(_) => None,
                })
                .collect();
        for (i, a) in ends.iter().enumerate() {
            let Some((kind, flags, [g1, g2])) = *a else { continue };
            if !matches!(kind.0, 2 | 4) && flags & 1 == 0 {
                continue;
            }
            let [r1, r2] = [g1, g2].map(|g| self.use_numericg(s, g));
            assert!(
                r1 != r2,
                "set_duplicate of a d node with its two ends in one record (remove_children, 0xac7520) is not in the \
                 slice"
            );
            for b in ends.iter().skip(i + 1).flatten() {
                let (other, _, [h1, h2]) = *b;
                if other != kind {
                    continue;
                }
                let [q1, q2] = [h1, h2].map(|g| self.use_numericg(s, g));
                let same = r1 == q1 && r2 == q2 && h1 != g1 && h2 != g2;
                let opposite = r2 == q1 && r1 == q2 && h1 != g2 && h2 != g1;
                assert!(
                    !same && !opposite,
                    "set_duplicate of two d nodes on one pair of records (remove_children, 0xac7520) is not in the \
                     slice"
                );
            }
        }
        let radii: Vec<Id<GNode>> =
            s.v.iter()
                .filter_map(|r| match r.node {
                    VNode::R(n) => Some(self.r_nodes[n].g_node),
                    VNode::D(_) => None,
                })
                .filter(|&g| matches!(self.geometry(g).kind.0, 2 | 12))
                .collect();
        for (i, &g) in radii.iter().enumerate() {
            assert!(
                !radii[i + 1..].contains(&g),
                "the duplicate test of two r nodes on one circle (remove_children, 0xac7520) is not in the slice"
            );
        }
        self.find_overdefined_angle_loops(s);
    }

    /// The step 1 of `remove_children` (0xac7520): stop by name where the original makes a child record. O(n·(n +
    /// f)) in the members and the fixed neighbours.
    ///
    /// For each fixed neighbour, and then for each pair of members, a member with none of the type bits 0xA703800
    /// whose slot 64 (`split_original`) is the original of the other record goes to `collapse_children` (0xabffc0).
    /// That function gives 0 only for a centre-only first node (slot 115) with a second node that is not centre only,
    /// or with "use best code" for a radius-only pair (slot 114). `centre_only` gives `false` in the port, thus each
    /// such pair collapses: `DCM2_t_make_identical`, the transform of the child, its parent at +60, the byte +362, the
    /// owners of its components, and `add_child`. Measured with `gdb` in `x2_comsol_polygon` (step 633, the last
    /// chances): the split children 68, 84, and 64 become children of the fixed point 12, and the record 85 a child
    /// of the record 66, thus n is 20 and not 40.
    ///
    /// # Panics
    ///
    /// For a pair that collapses: the child records (the parent +60 and the child list +32 of a record, and their
    /// readers in `use_numericg`, the walks, the rows, and the steps) come with task N.6 (part b).
    fn stop_at_collapse(&self, s: &Subdiagram) {
        let geometry = |g: Id<GNode>| self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0;
        let members: Vec<Id<GNode>> = s.g.iter().map(|r| r.node).collect();
        let collapse = s.fixed.iter().any(|f| {
            let original = self.split_original(f.node);
            members
                .iter()
                .any(|&g| geometry(g) && self.split_original(g) == original)
        }) || members.iter().enumerate().any(|(i, &a)| {
            geometry(a)
                && members[i + 1..]
                    .iter()
                    .any(|&b| geometry(b) && self.split_original(a) == self.split_original(b))
        });
        assert!(
            !collapse,
            "collapse_children (0xabffc0) of two records with one original in remove_children (0xac7520): the child \
             records come with task N.6 (part b)"
        );
    }

    /// `DCM2_subdiagram::find_overdefined_angle_loops()` (0xac7170) for the slice. O(n + m) in the records.
    ///
    /// For each fixed neighbour that is a line and is not frozen (+140 is not 1), `path_to_fixed` (0xaa5540) walks the
    /// PARALLEL and PERPENDICULAR d nodes (the types 4 and 5) of the v records. If the path has two nodes or more,
    /// the first later d node on the path with the type of an earlier d node on the path becomes its duplicate. The
    /// flags of the walk go at the end, thus a path with no two d nodes of one type changes nothing.
    ///
    /// # Panics
    ///
    /// For a fixed neighbour line that is not frozen, with two v records of the type 4 or two of the type 5:
    /// `path_to_fixed` (0xaa5540) is not in the port.
    pub fn find_overdefined_angle_loops(&self, s: &Subdiagram) {
        let fixed_line = s.fixed.iter().any(|r| {
            self.geometry(r.node).kind == GeometryKind::LINE && self.g_nodes[r.node].fixed != FixedState::FROZEN
        });
        if !fixed_line {
            return;
        }
        for kind in [ConstraintKind::PARALLEL, ConstraintKind::PERPENDICULAR] {
            let count =
                s.v.iter()
                    .filter(|r| matches!(r.node, VNode::D(d) if self.d_nodes[d].kind == kind))
                    .count();
            assert!(
                count < 2,
                "path_to_fixed (0xaa5540) of find_overdefined_angle_loops (0xac7170) with two d nodes of the type {} \
                 is not in the slice",
                kind.0
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::kinds::ConstraintKind;
    use crate::numeric::subdiagram::tests::free_angle_lines;
    use crate::system::nodes::DNode;
    use crate::system::test_app::TestApp;

    /// The system, the subdiagram, the four geometry nodes, and the d nodes of a test.
    type Model = (System<TestApp>, Subdiagram, [Id<GNode>; 4], Vec<Id<DNode>>);

    /// The model of `free_angle_lines` and the subdiagram of the line 2 with its members and fixed neighbours.
    fn subdiagram() -> Model {
        let (s, g, d) = free_angle_lines();
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        (s, sub, g, d)
    }

    #[test]
    fn use_numericg_gives_the_record_of_the_node_itself() {
        let (s, sub, [l1, l2, p3, p4], _) = subdiagram();
        for g in [l2, p3] {
            let Record::Member(i) = s.use_numericg(&sub, g) else {
                panic!("the node is a member")
            };
            assert_eq!(sub.g[i].node, g);
        }
        for g in [l1, p4] {
            let Record::Fixed(j) = s.use_numericg(&sub, g) else {
                panic!("the node is a fixed neighbour")
            };
            assert_eq!(sub.fixed[j].node, g);
        }
    }

    #[test]
    fn two_d_nodes_of_one_type_on_one_pair_are_not_duplicates_without_children() {
        let (mut s, sub, [l1, l2, ..], d) = subdiagram();
        // The coincident 11 moves to the line 1 and the line 2, and gets the type 2 of the test, as the angle 10. The
        // two d nodes join the same two records through the same graph nodes.
        for &x in &d[..2] {
            s.d_nodes[x].kind = ConstraintKind(2);
        }
        let [first, second] = s.d_nodes[d[1]].bonds;
        s.bonds[first].g_node = l1;
        s.bonds[second].g_node = l2;
        s.remove_children(&sub);
    }

    #[test]
    #[should_panic(expected = "two ends in one record")]
    fn a_d_node_with_its_two_ends_in_one_record_stops() {
        let (mut s, sub, [_, l2, ..], d) = subdiagram();
        let [first, second] = s.d_nodes[d[0]].bonds;
        s.bonds[first].g_node = l2;
        s.bonds[second].g_node = l2;
        s.d_nodes[d[0]].kind = ConstraintKind::PARALLEL;
        s.remove_children(&sub);
    }

    #[test]
    fn one_parallel_record_with_a_fixed_line_gives_no_loop() {
        let (mut s, sub, _, d) = subdiagram();
        s.d_nodes[d[0]].kind = ConstraintKind::PARALLEL;
        s.find_overdefined_angle_loops(&sub);
    }

    #[test]
    #[should_panic(expected = "0xaa5540")]
    fn two_parallel_records_with_a_fixed_line_stop() {
        let (mut s, sub, _, d) = subdiagram();
        for &x in &d[..2] {
            s.d_nodes[x].kind = ConstraintKind::PARALLEL;
        }
        s.find_overdefined_angle_loops(&sub);
    }

    #[test]
    fn a_frozen_fixed_line_gives_no_walk() {
        let (mut s, sub, [l1, ..], d) = subdiagram();
        for &x in &d[..2] {
            s.d_nodes[x].kind = ConstraintKind::PARALLEL;
        }
        s.g_nodes[l1].fixed = FixedState::FROZEN;
        s.find_overdefined_angle_loops(&sub);
    }
}
