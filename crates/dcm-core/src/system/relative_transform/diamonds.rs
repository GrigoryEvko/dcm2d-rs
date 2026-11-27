//! `DCM2_rt_diamond_searcher` (notes 124.6): the search of the diamonds of a relative transform node, and the filter
//! of `imply_simple_constraints` (0x84c9c0) that comes after it in `DCM2_constraints_implied_by_pin`.
//!
//! A diamond is a point coincident to a line in the class of the gact node of a star, and the same shape in the class
//! of the goth node. For each diamond, the original adds an EQUAL_RELATIVE_TRANSFORM (30) to the point and the line.
//! The port has the search up to `find_matching_g_node` (0x950a90), which it does not have. In
//! `p4_relative_transform` no bond of a point class is a COINCIDENT, thus the search does not get there (measured
//! with `gdb`, notes 124.7).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::{GComp, TcItem, TypeClass};
use crate::system::{Partition, System};

/// The constraint type COINCIDENT
const COINCIDENT: i32 = 6;

/// A `DCM2_flagged_type_classes` (vtable 0xd8a7f8): the classes in the order of their pushes, with their flag.
#[derive(Debug, Default)]
struct FlaggedClasses {
    /// The flagged classes
    flagged: HashSet<Id<TypeClass>>,
}

impl FlaggedClasses {
    /// `DCM2_flagged_nodes_base::push(c)`: `true` if `c` did not have the flag. O(1).
    fn push(&mut self, c: Id<TypeClass>) -> bool {
        self.flagged.insert(c)
    }

    /// `true` if `c` has the flag (the flag of the set at the class +32). O(1).
    fn contains(&self, c: Id<TypeClass>) -> bool {
        self.flagged.contains(&c)
    }
}

/// The two flagged sets of a `DCM2_rt_diamond_searcher` (+16 and +24).
#[derive(Debug, Default)]
struct Searcher {
    /// +16: the point and line classes of the gact nodes of the stars ("gact classes")
    gact: FlaggedClasses,
    /// +24: the point and line classes of the goth nodes of the stars ("goth classes")
    goth: FlaggedClasses,
}

impl<F: Application> System<F> {
    /// `DCM2_rt_diamond_searcher::find_diamonds()` (0x951510) for the relative transform node `node` of `p`. The result
    /// is always `false`: `find_diamonds_from` has one exit, with `xor eax, eax` (0x951011). O(b + s·b²) for b bonds
    /// of a class and s stars.
    ///
    /// 1. R is the class of `node` for the mask 0x8000 (slot 334). With no class, the result is `false`.
    /// 2. The stack S gets the active bonds (+52 = 0) of the g node of each type node of R, from the head of each
    ///    bond list. `flag_instanced_classes(S)` (0x950780) flags the classes of the ends of their stars.
    /// 3. S is last in, first out. For each bond of S: the star (`DCM2_ert_d_node::ert_star`), and if its gact node is
    ///    a point or a line, the classes t1 and t2 of gact and goth for the mask of the star
    ///    ([`Self::rigid_star_g_comp`]). If they have no contradiction, if they are different, and if t1 is new in the
    ///    flagged set F, `find_diamonds_from` (0x950eb0). The stack +32 of the new stars stays empty in the port, because
    ///    only a new constraint pushes to it.
    ///
    /// # Panics
    ///
    /// If the make of the classes is not complete ([`crate::system::type_classes::TypeClasses::assert_complete`]),
    /// for a star end with no class (the original reads the state of a null class), and at `find_matching_g_node`
    /// (0x950a90) of `find_diamonds_from`, which comes with task R.1.
    pub fn find_diamonds(&self, p: Id<Partition>, node: Id<GNode>) -> bool {
        let tt = self.active_tt(p);
        self.type_classes
            .assert_complete(p, tt, "DCM2_rt_diamond_searcher::find_diamonds (0x951510)");
        let Some(r) = self
            .type_classes
            .type_class_unchecked(node, GComp::RELATIVE_TRANSFORM, tt)
        else {
            return false;
        };
        let mut stack: Vec<Id<Bond>> = Vec::new();
        for &g in &self.type_classes.classes[r].members {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                if !self.bonds[h].passive {
                    stack.push(h);
                }
            }
        }
        let mut searcher = Searcher::default();
        self.flag_instanced_classes(&stack, tt, &mut searcher);
        let mut flagged = FlaggedClasses::default();
        while let Some(h) = stack.pop() {
            let star = self
                .ert_star_of_d(self.bonds[h].d_node)
                .expect("a bond of a relative transform node is on a star d node of an equal relative transform");
            let gact = self.gact_node(star);
            if !matches!(self.geometry(gact).kind.0, 0 | 1) {
                continue;
            }
            let c = self.rigid_star_g_comp(star);
            let ends = (
                self.type_classes.type_class_unchecked(gact, c, tt),
                self.type_classes.type_class_unchecked(self.goth_node(star), c, tt),
            );
            let (Some(t1), Some(t2)) = ends else {
                panic!("a star end with no type class in DCM2_rt_diamond_searcher::find_diamonds (0x951510)");
            };
            let classes = &self.type_classes.classes;
            if !classes[t1].includes_contradiction()
                && !classes[t2].includes_contradiction()
                && t1 != t2
                && flagged.push(t1)
            {
                let _ = self.find_diamonds_from(t1, &searcher, &flagged);
            }
        }
        false
    }

    /// `DCM2_rt_diamond_searcher::flag_instanced_classes(S)` (0x950780): for each bond of S from the top, the line
    /// class and the point class of the gact node of its star go into the set +16, and those of the goth node into
    /// the set +24 (`line_class` 0xb373e0 and `point_class` 0xb37380: the classes of the masks 1025 and 512). O(|S|).
    fn flag_instanced_classes(&self, stack: &[Id<Bond>], tt: u8, searcher: &mut Searcher) {
        for &h in stack.iter().rev() {
            let Some(star) = self.ert_star_of_d(self.bonds[h].d_node) else {
                continue;
            };
            for (g, set) in [
                (self.gact_node(star), &mut searcher.gact),
                (self.goth_node(star), &mut searcher.goth),
            ] {
                for comp in [GComp::LINE, GComp::POSITION] {
                    if let Some(c) = self.type_classes.type_class_unchecked(g, comp, tt) {
                        let _ = set.push(c);
                    }
                }
            }
        }
    }

    /// The class at the other end of the bond item `t` (+80 → +8 → +24), or `None` if the partner item is erased.
    /// O(1).
    fn other_class(&self, t: Id<TcItem>) -> Option<Id<TypeClass>> {
        let partner = self.type_classes.items[t].partner?;
        self.type_classes.items.get(partner).map(|x| x.class)
    }

    /// The d node of a bond item is passive: the two bonds have +52 = 1 (the inline `DCM2_d_node::passive`). O(1).
    fn passive_item(&self, t: Id<TcItem>) -> bool {
        let d = self.bonds[self.type_classes.items[t].bond].d_node;
        self.d_nodes[d].bonds.iter().all(|&b| self.bonds[b].passive)
    }

    /// `DCM2_rt_diamond_searcher::supported_case(t)` (0x9508d0): the d node of the item is not passive, it is a
    /// COINCIDENT, and the kinds of the classes at its two ends are 512 and 1025 in some order. O(1).
    fn supported_case(&self, t: Id<TcItem>) -> bool {
        if self.passive_item(t) {
            return false;
        }
        let item = &self.type_classes.items[t];
        if self.d_nodes[self.bonds[item.bond].d_node].kind.0 != COINCIDENT {
            return false;
        }
        let Some(other) = self.other_class(t) else {
            return false;
        };
        let classes = &self.type_classes.classes;
        point_and_line(classes[item.class].kind(), classes[other].kind())
    }

    /// `DCM2_rt_diamond_searcher::find_diamonds_from(t1, t2, F, star)` (0x950eb0) up to `find_matching_g_node`. The
    /// result is `false`. O(b²) in the bond lists.
    ///
    /// For each item t of the bond list of t1 from the head: the d node of t is not passive and is a COINCIDENT, the
    /// class L at the other end makes a point and a line with t1 and has no contradiction, and L has neither the flag
    /// of +16 nor the flag of F. Then for each item u of L that is not the other end of t: if `supported_case(u)`, and
    /// the class P at the other end of u has no contradiction, has the flag of +16, and has not the flag of F, the
    /// original counts the active bonds of L (`n_active_not_between_rigid`) and calls `find_matching_g_node`.
    ///
    /// # Panics
    ///
    /// At that call: `find_matching_g_node` (0x950a90) and the new EQUAL_RELATIVE_TRANSFORM come with task R.1.
    fn find_diamonds_from(&self, t1: Id<TypeClass>, searcher: &Searcher, flagged: &FlaggedClasses) -> bool {
        let classes = &self.type_classes.classes;
        for &t in &classes[t1].items {
            let d = self.bonds[self.type_classes.items[t].bond].d_node;
            if self.passive_item(t) || self.d_nodes[d].kind.0 != COINCIDENT {
                continue;
            }
            let Some(l) = self.other_class(t) else {
                continue;
            };
            if !point_and_line(classes[t1].kind(), classes[l].kind())
                || classes[l].includes_contradiction()
                || searcher.gact.contains(l)
                || flagged.contains(l)
            {
                continue;
            }
            let partner = self.type_classes.items[t].partner;
            for &u in &classes[l].items {
                if Some(u) == partner || !self.supported_case(u) {
                    continue;
                }
                let Some(other) = self.other_class(u) else {
                    continue;
                };
                assert!(
                    classes[other].includes_contradiction()
                        || !searcher.gact.contains(other)
                        || flagged.contains(other),
                    "find_matching_g_node (0x950a90) of DCM2_rt_diamond_searcher::find_diamonds_from (0x950eb0) and \
                     the new EQUAL_RELATIVE_TRANSFORM come with task R.1"
                );
            }
        }
        let _ = &searcher.goth;
        false
    }

    /// The loop of `imply_simple_constraints(list, flag, stack)` (0x84c9c0) up to `DCM2_pin_ladder::run`. The result
    /// is `false`. O(d) for d d nodes.
    ///
    /// For each d node of the list from the head: a d node with the new flag (none, because the flag is new), an
    /// identity d node (bit 0 of +296), and a d node with a passive first bond go to the next node. An internal equal
    /// distance between two points or lines, and a CONCENTRIC (2) or the types 4 thru 7, get the test of their two
    /// geometries: if their identity classes (+144) are not the same positive value, and if no geometry has a pin hub
    /// (slot 264, `DCM2_g_node::pin_hub` 0x2774e0, null for each g node class of the port), the original runs a
    /// `DCM2_pin_ladder`.
    ///
    /// # Panics
    ///
    /// At that point: `DCM2_pin_ladder::run` (0x84c9c0) comes with task B.4.
    pub fn imply_simple_constraints(&self, list: Id<NodeList<DNode>>) -> bool {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            let [h1, h2] = node.bonds;
            if node.flags & 1 != 0 || self.bonds[h1].passive {
                continue;
            }
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let candidate = if self.an_internal_equal_distance(d) {
                self.geometry(g1).kind.0 <= 1 && self.geometry(g2).kind.0 <= 1
            } else {
                matches!(node.kind.0, 2 | 4..=7)
            };
            if !candidate {
                continue;
            }
            let class = self.g_nodes[g1].identity_class;
            assert!(
                class > 0 && class == self.g_nodes[g2].identity_class,
                "DCM2_pin_ladder::run of imply_simple_constraints (0x84c9c0) comes with task B.4"
            );
        }
        false
    }
}

/// The kinds of two classes are 512 and 1025 in some order: a point class and a line class. O(1).
fn point_and_line(a: GComp, b: GComp) -> bool {
    let (lo, hi) = if a.0 > b.0 { (b.0, a.0) } else { (a.0, b.0) };
    lo == GComp::POSITION.0 && hi == GComp::LINE.0
}

#[cfg(test)]
mod tests {
    use crate::system::type_classes::GComp;
    use crate::system::type_classes::make::tests::with_classes;

    #[test]
    fn the_search_of_the_relative_transform_model_has_two_turns_and_gives_false() {
        let (s, g, node, _) = with_classes();
        let main = s.main;
        assert!(!s.find_diamonds(main, node));
        let bonds: Vec<_> = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[node].bonds);
        assert_eq!(bonds.len(), 3, "the three bonds of the type 65");
        assert_eq!(
            bonds.iter().filter(|&&h| !s.bonds[h].passive).count(),
            2,
            "two active bonds"
        );
        let p1 = s
            .type_classes
            .type_class(g[0], GComp::POSITION, 0)
            .expect("the point 1");
        assert!(!s.find_diamonds_from(p1, &super::Searcher::default(), &super::FlaggedClasses::default()));
        assert!(!s.imply_simple_constraints(s.partitions[main].dimensions));
        assert!(!s.imply_simple_constraints(s.partitions[main].system_dimensions));
    }

    #[test]
    #[should_panic(expected = "find_diamonds (0x951510) reads the type classes")]
    fn the_search_stops_if_the_classes_are_not_complete() {
        let (mut s, _, node, _) = with_classes();
        let main = s.main;
        s.mark_type_classes_unported(main, 0, "a case of the test");
        let _ = s.find_diamonds(main, node);
    }

    #[test]
    fn a_point_and_a_line_make_the_supported_kinds() {
        assert!(super::point_and_line(GComp::LINE, GComp::POSITION));
        assert!(super::point_and_line(GComp::POSITION, GComp::LINE));
        assert!(!super::point_and_line(GComp::POSITION, GComp::POSITION));
    }

    #[test]
    #[should_panic(expected = "DCM2_pin_ladder::run")]
    fn a_coincident_of_two_points_with_no_identity_stops_at_the_pin_ladder() {
        let (mut s, g, _, _) = with_classes();
        let main = s.main;
        let h = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[6]].bonds)[0];
        let d = s.bonds[h].d_node;
        s.d_nodes[d].kind = crate::model::kinds::ConstraintKind(6);
        let _ = s.imply_simple_constraints(s.partitions[main].dimensions);
    }
}
