//! The singular tangent rows of a COINCIDENT (task N.3, part n): `DCM2_subdiagram::check_singular_tangent_row`
//! (0x97a920) with `singular_tangent_row` (0x979c00), `find_singular_tangent_row` (0x9798a0), and the static
//! `collect_nodes` (0x9783b0).
//!
//! `d_node_diag_row` (0xac4b50, decompiled lines 63 to 98) and `d_node_overdef_row` (0xac5090) call
//! `check_singular_tangent_row` for a COINCIDENT with none of the bits 0 and 2 of +296. If the first end is a point,
//! the bond is the first bond (+120). If only the second end is a point, the bond is the other bond (+64). If no end
//! is a point, no call occurs.
//!
//! `gdb` on `c8_arc` (step 47) measured this path for the COINCIDENT of a point: `check_singular_tangent_row` (from
//! 0xac4da9) → `find_singular_tangent_row` → `collect_nodes`, which gives 0. `tangent_corresponds` (0x978040),
//! `active_line_point_coi` (0x97bd20), and `find_nodes_in_subdiagram` (0x976200) do not run. The byte "use best
//! code" (manager globals +19) is 0. In `c8_fillet` (step 56) `collect_nodes` continues into `tangent_corresponds`,
//! and `make_singular_tangent_row` (0x976c60) makes a row: the port stops there with a named panic (task N.3, part o).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{Bond, DNode, GNode};

/// The constraint type of a symmetry star d node (`DCM2_dimension_type` 40)
const SYMMETRY_STAR: ConstraintKind = ConstraintKind(40);

/// The constraint type of a pattern star d node (`DCM2_dimension_type` 42)
const PATTERN_STAR: ConstraintKind = ConstraintKind(42);

/// The bit 0x8000 of the flag word +488 of a g node, which `DCM2_d_node::ignore` (0x40b290) compares at the two ends
const G_FLAG_8000: u32 = 0x8000;

/// Stop with a named panic for a path of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// `DCM2_d_node::ignore()` (0x40b290): `true` if the bit 0x8000 of the flag word +488 is not the same at the two
    /// ends. Else, without the bit 1 of +296, `true` if the internal status is 4, 5, or 15. O(1).
    #[must_use]
    pub fn d_ignore(&self, d: Id<DNode>) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let bit = |h: Id<Bond>| self.g_nodes[self.bonds[h].g_node].flags & G_FLAG_8000 != 0;
        if bit(pair) != bit(first) {
            return true;
        }
        if self.d_nodes[d].flags & 2 != 0 {
            return false;
        }
        matches!(
            self.d_nodes[d].s_status[status_slot(self.globals.apply_state.0)],
            4 | 5 | 15
        )
    }

    /// `DCM2_g_node::store_all_bonds(type, stack, skip)` (0x5ecc80): push the bonds of `g` with the constraint type
    /// `kind` onto `stack`. O(b) in the bonds of `g` and of its identical nodes.
    ///
    /// For each bond h of `g` from the head, passive bonds also, with a d node that is not `skip`:
    ///
    /// 1. A d node that `ignore` ([`Self::d_ignore`]) accepts gives no push.
    /// 2. If the d node has the bit 0 of +296 (an identity) and one of its two bonds is active, the function recurses
    ///    into the other node of h, with the d node of h as `skip`.
    /// 3. Else h goes onto the stack if its type is `kind`, and if the identity class of `g` (+144) is 0 or less or
    ///    is not the class of the other node of h.
    ///
    /// The original reads the stack from the top, thus the caller reads `stack` from its end.
    ///
    /// # Panics
    ///
    /// For a bond with no other bond (+64).
    pub fn store_all_bonds_of_kind(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        skip: Option<Id<DNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if skip == Some(d) || self.d_ignore(d) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & 1 != 0 && !(self.bonds[h].passive && self.bonds[pair].passive) {
                self.store_all_bonds_of_kind(other, kind, Some(d), stack);
                continue;
            }
            let class = self.g_nodes[g].identity_class;
            if (class > 0 && self.g_nodes[other].identity_class == class) || self.d_nodes[d].kind != kind {
                continue;
            }
            stack.push(h);
        }
    }

    /// `DCM2_subdiagram::check_singular_tangent_row(h, first, flag, flag)` (0x97a920) for the bond `h` of a
    /// COINCIDENT at a point: the search gives no row. O(b²) in the bonds of the two ends.
    ///
    /// The function makes a new flag and calls `singular_tangent_row` (0x979c00), then clears the new flag of each
    /// d node on its stack. `singular_tangent_row` gives null if the d node has the new flag or the second flag of
    /// the caller. Else the d node gets the new flag, and `find_singular_tangent_row` (0x9798a0) runs. That function
    /// gives null if the d node has the second flag of the caller. The port does not test the flags. Interpretation,
    /// not read: `make_singular_tangent_row` (0x976c60) sets the second flag, and the port stops before it. `gdb` on
    /// `c8_fillet` measured the flags 0x2 and 0x4 of `d_node_diag_row`, and one call with no search after a row.
    ///
    /// Then [`Self::collect_coincident_nodes`] gives `false`, thus `find_singular_tangent_row` gives null. For a
    /// type other than 7 (a tangent), `singular_tangent_row` then examines the bonds of the types 40 (a symmetry
    /// star) and 42 (a pattern star) of the two ends (decompiled lines 95 to 405). With no such bond, the result is
    /// null.
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a COINCIDENT, for the panics of [`Self::collect_coincident_nodes`], and for a bond
    /// of the type 40 or 42 at an end (task N.3, part o).
    pub fn coincident_singular_tangent_row(&self, h: Id<Bond>) {
        let d = self.bonds[h].d_node;
        assert_eq!(
            self.d_nodes[d].kind,
            ConstraintKind::COINCIDENT,
            "check_singular_tangent_row (0x97a920) of a bond that is not of a COINCIDENT"
        );
        self.collect_coincident_nodes(h);
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        for g in [self.bonds[h].g_node, self.bonds[pair].g_node] {
            let mut stars = Vec::new();
            self.store_all_bonds_of_kind(g, SYMMETRY_STAR, None, &mut stars);
            self.store_all_bonds_of_kind(g, PATTERN_STAR, None, &mut stars);
            if !stars.is_empty() {
                not_ported(
                    "the symmetry and pattern stars of singular_tangent_row",
                    0x97_9c00,
                    "N.3 (part o)",
                );
            }
        }
    }

    /// `collect_nodes(data, subdiagram)` (0x9783b0) for the bond `h` of a COINCIDENT (the data +48): `false` for
    /// no singular tangent. O(b²) in the bonds of the two ends.
    ///
    /// g1 is the node of `h` and g2 is the other end. The function stores the COINCIDENT bonds of g1, and the
    /// TANGENT bonds of g2 and of its original (slot 62, [`Self::split_original`]) if it is different. Then:
    ///
    /// 1. For each COINCIDENT bond of g1 and each TANGENT bond: the far node of the COINCIDENT has an identity class
    ///    (+144) more than 0, which is the class of the far node of the TANGENT. The other bond of the TANGENT has
    ///    no +80 (the port has no such field), and the TANGENT does not have the bit 2 of +296. Then
    ///    `tangent_corresponds` (0x978040) runs.
    /// 2. For each active TANGENT bond whose far node is a line: `active_line_point_coi` (0x97bd20) runs.
    /// 3. For each DISTANCE bond of g2: an internal equal distance continues into more tests (decompiled lines 638
    ///    to 698).
    ///
    /// With no such case, the result is `false`.
    ///
    /// # Panics
    ///
    /// With the byte "use best code" (`DCM2_g_node::store_all_bonds_h_node_query` with the query 0xD991C0), and for
    /// each of the three cases (task N.3, part o).
    pub fn collect_coincident_nodes(&self, h: Id<Bond>) -> bool {
        if self.globals.use_best_code {
            not_ported(
                "store_all_bonds_h_node_query of collect_nodes",
                0x97_88f9,
                "N.3 (part o)",
            );
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (g1, g2) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let far = |x: Id<Bond>| {
            let other = self.bonds[x].pair.expect("a bond of a d node has the other bond (+64)");
            self.bonds[other].g_node
        };
        let mut coincidents = Vec::new();
        self.store_all_bonds_of_kind(g1, ConstraintKind::COINCIDENT, None, &mut coincidents);
        let mut tangents = Vec::new();
        self.store_all_bonds_of_kind(g2, ConstraintKind::TANGENT, None, &mut tangents);
        let original = self.split_original(g2);
        if original != g2 {
            self.store_all_bonds_of_kind(original, ConstraintKind::TANGENT, None, &mut tangents);
        }
        for &hc in coincidents.iter().rev() {
            let class = self.g_nodes[far(hc)].identity_class;
            if class <= 0 {
                continue;
            }
            for &ht in tangents.iter().rev() {
                if self.g_nodes[far(ht)].identity_class == class && self.d_nodes[self.bonds[ht].d_node].flags & 4 == 0 {
                    not_ported("tangent_corresponds of collect_nodes", 0x97_8040, "N.3 (part o)");
                }
            }
        }
        for &ht in tangents.iter().rev() {
            if !self.bonds[ht].passive && self.geometry(far(ht)).kind == GeometryKind::LINE {
                not_ported("active_line_point_coi of collect_nodes", 0x97_bd20, "N.3 (part o)");
            }
        }
        let mut distances = Vec::new();
        self.store_all_bonds_of_kind(g2, ConstraintKind::DISTANCE, None, &mut distances);
        for &hd in distances.iter().rev() {
            if self.an_internal_equal_distance(self.bonds[hd].d_node) {
                not_ported(
                    "the internal equal distance of collect_nodes",
                    0x97_8c73,
                    "N.3 (part o)",
                );
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A point 1 on a circle 2 (the COINCIDENT 10), and a line 3. `tangent` adds the TANGENT 11 of the circle and the
    /// line, and `on_line` adds the COINCIDENT 12 of the point and the line. The result gives the g nodes 1 to 3 and
    /// the d nodes in their order.
    fn point_on_circle(tangent: bool, on_line: bool) -> (System<TestApp>, [Id<GNode>; 3], Vec<Id<DNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([1.0, 1.0])),
            (2, Shape::Circle([0.0, 1.0], 1.0)),
            (3, Shape::Line([0.0, 0.0], [1.0, 0.0])),
        ]);
        let mut dims = vec![(10, DType::Coincident, 1, 2)];
        if tangent {
            dims.push((11, DType::Tangent, 2, 3));
        }
        if on_line {
            dims.push((12, DType::Coincident, 1, 3));
        }
        app.dimensions.extend(dims.iter().map(|&(a, t, _, _)| (a, (t, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = dims
            .iter()
            .map(|&(a, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        (s, [g[0], g[1], g[2]], d)
    }

    #[test]
    fn store_all_bonds_of_kind_takes_the_bonds_of_one_type() {
        let (s, [p, c, l], d) = point_on_circle(true, true);
        let mut stack = Vec::new();
        s.store_all_bonds_of_kind(p, ConstraintKind::COINCIDENT, None, &mut stack);
        let mut found: Vec<Id<DNode>> = stack.iter().map(|&h| s.bonds[h].d_node).collect();
        found.sort_unstable_by_key(|x| d.iter().position(|y| y == x));
        assert_eq!(found, [d[0], d[2]]);
        stack.clear();
        s.store_all_bonds_of_kind(c, ConstraintKind::TANGENT, None, &mut stack);
        assert_eq!(stack.len(), 1);
        assert_eq!(s.bonds[stack[0]].d_node, d[1]);
        // `skip` takes out one d node.
        stack.clear();
        s.store_all_bonds_of_kind(l, ConstraintKind::COINCIDENT, Some(d[2]), &mut stack);
        assert!(stack.is_empty());
    }

    #[test]
    fn ignore_compares_the_flag_8000_of_the_ends_and_the_status() {
        let (mut s, [p, ..], d) = point_on_circle(false, false);
        assert!(!s.d_ignore(d[0]));
        s.g_nodes[p].flags |= G_FLAG_8000;
        assert!(s.d_ignore(d[0]));
        s.g_nodes[p].flags &= !G_FLAG_8000;
        let slot = status_slot(s.globals.apply_state.0);
        s.d_nodes[d[0]].s_status[slot] = 15;
        assert!(s.d_ignore(d[0]));
        // The bit 1 of +296 keeps the d node.
        s.d_nodes[d[0]].flags |= 2;
        assert!(!s.d_ignore(d[0]));
        let mut stack = Vec::new();
        s.d_nodes[d[0]].flags &= !2;
        s.store_all_bonds_of_kind(p, ConstraintKind::COINCIDENT, None, &mut stack);
        assert!(stack.is_empty(), "an ignored d node gives no bond");
    }

    #[test]
    fn a_coincident_with_no_tangent_gives_no_singular_tangent_row() {
        let (s, [p, ..], d) = point_on_circle(false, false);
        let h = s.d_nodes[d[0]].bonds[0];
        assert_eq!(s.bonds[h].g_node, p);
        assert!(!s.collect_coincident_nodes(h));
        s.coincident_singular_tangent_row(h);
    }

    #[test]
    #[should_panic(expected = "active_line_point_coi of collect_nodes (0x97bd20)")]
    fn an_active_tangent_to_a_line_stops_at_active_line_point_coi() {
        let (s, _, d) = point_on_circle(true, false);
        s.coincident_singular_tangent_row(s.d_nodes[d[0]].bonds[0]);
    }

    #[test]
    #[should_panic(expected = "tangent_corresponds of collect_nodes (0x978040)")]
    fn a_fillet_corner_stops_at_tangent_corresponds() {
        let (mut s, [_, _, l], d) = point_on_circle(true, true);
        s.g_nodes[l].identity_class = 3;
        s.coincident_singular_tangent_row(s.d_nodes[d[0]].bonds[0]);
    }
}
