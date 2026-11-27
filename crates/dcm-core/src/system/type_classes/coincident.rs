//! The coincidence queries of the pos classes (notes 124.4, task B.5, part u): slot 47 `mutual_coincident`
//! (0xb3d080) with slot 52 `mark_coincidences` (0xb30cc0), `common_coincidence` (0xb3ce40), and slot 32
//! `coincident` (the walk at 0xb3d0f0).
//!
//! The caller `collect_nodes` (0x9783b0) of `numeric/singular_tangent.rs` has a model of this query that does not
//! read the classes. It changes to this query when the scenarios that it reaches have complete tables.

use dcm_frustum::app::Application;

use super::{ClassFlavour, GComp, TypeClass};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::Bond;

/// The constraint type COINCIDENT
const COINCIDENT: i32 = 6;

/// A `DCM2_tc_mutual_coincident` (0x18 bytes, constructor 0xb3a240): a class that is COINCIDENT to two classes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct MutualCoincident {
    /// +0: the common class
    pub class: Id<TypeClass>,
    /// +8: the bond of the first class (`this`) of its COINCIDENT to the common class, or `None` (slot 32 found no
    /// item)
    pub this_bond: Option<Id<Bond>>,
    /// +16: the bond of the second class (`other`) of its COINCIDENT to the common class
    pub other_bond: Id<Bond>,
}

impl<F: Application> System<F> {
    /// Slot 47: `DCM2_pos_type_class::mutual_coincident(other, c, stack, active_only)` (0xb3d080). The result is the
    /// stack of the original from its top: the classes of the kind `c` that are COINCIDENT to `this` and to `other`.
    /// The bool result of the original is "the result is not empty". O(b1 + b2 + k·b1) for b1 and b2 items and k
    /// entries.
    ///
    /// 1. The base slot 47 (0xb30200) of a class that is not a pos class gives nothing. The same class, or a class
    ///    of the kind `c`, gives nothing.
    /// 2. Slot 52 (`mark_coincidences`): the flagged set F gets each class of the kind `c` at the other end of a
    ///    COINCIDENT item of `this`, from the head. With `active_only`, the walk stops at the first passive item.
    /// 3. `common_coincidence(c, F, stack, active_only)` of `other`: each COINCIDENT item of `other` (with the same
    ///    stop) to a class P of F that is new in a local flagged set pushes the entry (P, null, the bond of the item)
    ///    on the top of the stack.
    /// 4. For each entry from the top: slot 32 (`coincident(P, active_only)`) of `this` writes +8: the bond of the
    ///    first item of `this` to P whose d node is a COINCIDENT, or null.
    ///
    /// # Panics
    ///
    /// If the tables of `this` are not complete
    /// ([`crate::system::type_classes::TypeClasses::assert_complete`]).
    #[must_use]
    pub fn mutual_coincident_classes(
        &self,
        this: Id<TypeClass>,
        other: Id<TypeClass>,
        c: GComp,
        active_only: bool,
    ) -> Vec<MutualCoincident> {
        let classes = &self.type_classes.classes;
        self.type_classes.assert_complete(
            classes[this].partition,
            classes[this].tt,
            "DCM2_pos_type_class::mutual_coincident (0xb3d080)",
        );
        if classes[this].flavour != ClassFlavour::Pos
            || this == other
            || classes[this].kind() == c
            || classes[other].kind() == c
        {
            return Vec::new();
        }
        let flagged = self.mark_coincidences(this, c, active_only);
        if flagged.is_empty() {
            return Vec::new();
        }
        let mut seen: Vec<Id<TypeClass>> = Vec::new();
        let mut stack: Vec<MutualCoincident> = Vec::new();
        for (class, bond) in self.coincident_items(other, active_only) {
            if seen.contains(&class) || !flagged.contains(&class) {
                continue;
            }
            seen.push(class);
            stack.push(MutualCoincident {
                class,
                this_bond: None,
                other_bond: bond,
            });
        }
        stack.reverse();
        for entry in &mut stack {
            entry.this_bond = self.coincident_bond(this, entry.class, active_only);
        }
        stack
    }

    /// Slot 52: `DCM2_pos_type_class::mark_coincidences(c, F, active_only)` (0xb30cc0): the classes of the kind `c`
    /// at the other end of the COINCIDENT items of `this`, in the sequence of their first push. O(b·k) for b items
    /// and k classes.
    #[must_use]
    pub(crate) fn mark_coincidences(&self, this: Id<TypeClass>, c: GComp, active_only: bool) -> Vec<Id<TypeClass>> {
        let mut flagged = Vec::new();
        for (class, _) in self.coincident_items(this, active_only) {
            if self.type_classes.classes[class].kind() == c && !flagged.contains(&class) {
                flagged.push(class);
            }
        }
        flagged
    }

    /// Slot 32: `DCM2_pos_type_class::coincident(P, active_only, null, &h)` (the walk at 0xb3d0f0 of 0xb3d080): the
    /// bond of the first item of `this` from the head to the class `p` whose d node is a COINCIDENT. With
    /// `active_only`, the walk stops at the first passive item. O(b) for b items.
    #[must_use]
    pub(crate) fn coincident_bond(&self, this: Id<TypeClass>, p: Id<TypeClass>, active_only: bool) -> Option<Id<Bond>> {
        self.coincident_items(this, active_only)
            .into_iter()
            .find(|&(class, _)| class == p)
            .map(|(_, bond)| bond)
    }

    /// The COINCIDENT items of `class` from the head: the class at the other end and the bond of the item (+64).
    /// With `active_only`, the walk stops at the first passive item. An item with an erased partner is not in the
    /// result. O(b) for b items.
    fn coincident_items(&self, class: Id<TypeClass>, active_only: bool) -> Vec<(Id<TypeClass>, Id<Bond>)> {
        let mut result = Vec::new();
        for &t in &self.type_classes.classes[class].items {
            let item = &self.type_classes.items[t];
            if active_only && item.passive {
                break;
            }
            if self.d_nodes[self.bonds[item.bond].d_node].kind.0 != COINCIDENT {
                continue;
            }
            let Some(partner) = item.partner.and_then(|x| self.type_classes.items.get(x)) else {
                continue;
            };
            result.push((partner.class, item.bond));
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::MutualCoincident;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::system::type_classes::GComp;
    use crate::system::type_classes::make::tests::with_classes;

    #[test]
    fn the_common_point_class_of_two_line_classes_gives_the_two_bonds() {
        let (mut s, g, node, _) = with_classes();
        let main = s.main;
        // Two line classes A (of the point 6) and B (of the relative transform node), and the point class P of the
        // point 7. The DISTANCE (1, 7) becomes a COINCIDENT of A and P, and a star d node a COINCIDENT of B and P.
        s.make_new_type_class(main, g[5], GComp::LINE, 0);
        s.make_new_type_class(main, node, GComp::LINE, 0);
        let a = s.type_classes.type_class(g[5], GComp::LINE, 0).expect("A");
        let b = s.type_classes.type_class(node, GComp::LINE, 0).expect("B");
        let p = s.type_classes.type_class(g[6], GComp::POSITION, 0).expect("P");
        let h = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[6]].bonds)[0];
        let first = s.bonds[h].d_node;
        let star_bond = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[2]].bonds)[0];
        let second = s.bonds[star_bond].d_node;
        let mut bonds = Vec::new();
        for (d, x) in [(first, a), (second, b)] {
            s.d_nodes[d].kind = ConstraintKind::COINCIDENT;
            let [h1, h2] = s.d_nodes[d].bonds;
            let u = s.insert_tc_item(x, h1, None);
            let v = s.insert_tc_item(p, h2, None);
            s.type_classes.items[u].partner = Some(v);
            s.type_classes.items[v].partner = Some(u);
            bonds.push(h1);
        }
        assert_eq!(s.mark_coincidences(a, GComp::POSITION, false), [p]);
        assert_eq!(s.coincident_bond(a, p, false), Some(bonds[0]));
        let entries = s.mutual_coincident_classes(a, b, GComp::POSITION, false);
        assert_eq!(
            entries,
            [MutualCoincident {
                class: p,
                this_bond: Some(bonds[0]),
                other_bond: bonds[1],
            }]
        );
        assert!(
            s.mutual_coincident_classes(a, a, GComp::POSITION, false).is_empty(),
            "the same class"
        );
        assert!(
            s.mutual_coincident_classes(p, b, GComp::POSITION, false).is_empty(),
            "a class of the kind c"
        );
        s.type_classes.items[s.type_classes.classes[a].items[0]].passive = true;
        assert!(
            s.mutual_coincident_classes(a, b, GComp::POSITION, true).is_empty(),
            "the passive item stops the walk"
        );
        // The model of `collect_nodes` gives the bonds at the common point: the pairs of the two bonds.
        assert_eq!(s.geometry(g[6]).kind, GeometryKind::POINT);
        let pair = |x| s.bonds[x].pair.expect("a pair bond");
        assert_eq!(pair(bonds[0]), s.d_nodes[first].bonds[1]);
        assert_eq!(pair(bonds[1]), s.d_nodes[second].bonds[1]);
    }
}
