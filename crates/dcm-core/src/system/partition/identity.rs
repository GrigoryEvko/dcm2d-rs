//! The identity classes of `DCM2_idimension_system::prune_identity` (0x632cd0) for the slice: the g node +144 that
//! `DCM2_find_bonds_between_rigid_supports` and the bond loader read for a circle.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The bit of +296 of a d node for an identity bond (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The bit of +296 of a d node that the identity walk reads as a separate case.
const D_FLAG_2: u32 = 2;
/// The constraint type 72 that is an identity bond also without the bit 1.
const IDENTITY_TYPE: i32 = 72;
/// The geometry types of `partition_identities` (0x48d7e0) that get the class −1 and no number (bit t of 0x180C000):
/// a vector (14), a star node (15), `NOT_GEOMETRY` (23), and a loop hub node (24).
const NO_CLASS_TYPES: u32 = 0x180_C000;
/// The geometry types of `partition_identities` (0x48d7e0) that get the next number with no walk, and whose members
/// (slot 26) get their numbers after them (bit t of 0x780): the four sets 7 thru 10.
const SET_TYPES: u32 = 0x780;
/// The geometry types more than 4 of `partition_identities` (0x48d7e0) that get the walk of `prune_identity_class`
/// (bit t of 0xE3F3860).
const WALK_TYPES: u32 = 0xE3F_3860;

/// The case of `DCM2_g_node::partition_identities(g, n, a2)` (0x48d7e0) for the geometry type of g.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum IdentityCase {
    /// The walk of `prune_identity_class`: the types 0 thru 3 and the types of [`WALK_TYPES`]
    Walk,
    /// The class n and the next number with no walk: the type 4 and the types of [`SET_TYPES`]
    Own,
    /// The class −1 and no number: the types of [`NO_CLASS_TYPES`]
    None,
    /// No change and no number: the type 22 and the types more than 27
    Skip,
}

/// The case of `partition_identities` (0x48d7e0) for the geometry type `t`. O(1).
const fn identity_case(t: i32) -> IdentityCase {
    if t < 0 || t > 27 {
        return IdentityCase::Skip;
    }
    if t < 4 {
        return IdentityCase::Walk;
    }
    if t == 4 {
        return IdentityCase::Own;
    }
    let bit = 1_u32 << t;
    if bit & WALK_TYPES != 0 {
        IdentityCase::Walk
    } else if bit & NO_CLASS_TYPES != 0 {
        IdentityCase::None
    } else if bit & SET_TYPES != 0 {
        IdentityCase::Own
    } else {
        IdentityCase::Skip
    }
}

impl<F: Application> System<F> {
    /// The class numbers of `prune_identity(main)` (0x632cd0) and `DCM2_g_node::partition_identities` (0x48d7e0)
    /// for the slice. O(n + bonds).
    ///
    /// The steps:
    ///
    /// 1. With an empty unknown list of main, the function stops.
    /// 2. `reset_identity_class` (0x724ff0) writes 0 into +144 of each node of the list. The pass for the fixed and
    ///    frozen nodes (the bool 1) runs only if the counts of the global data are more than 0, and the second reset
    ///    clears its classes. Its other effect, the prune of a cycle, is the stop of `assert_no_identity_cycle`.
    /// 3. Each node of the list, from the head: `partition_identities(g, n, false)` (0x48d7e0) with the case of its
    ///    type ([`identity_case`]). For the walk, a node with the class 0 gets the next number from 1, and
    ///    `prune_identity_class` (0x48d470) gives the same number to each node that an active identity bond connects:
    ///    the type 72, or the bit 1 of d +296. A set gets the next number with no walk, and a star node gets −1 and
    ///    no number. The parametric types 4 to 6 (`DCM2_partition_parametric_identities`) are not in the slice: the
    ///    port gives them the walk.
    /// 4. Each node of the resolved list of main gets the next number.
    ///
    /// # Panics
    ///
    /// For an active identity bond with the bit 2 of d +296: the second walk of `prune_identity_class` and
    /// `identity_unbreakable_class` (0x48ca40) are not ported (task K.3).
    pub(super) fn write_identity_classes(&mut self) {
        self.prune_identity(self.main);
    }

    /// `DCM2_idimension_system::prune_identity()` (0x632cd0) on the partition `p`, with the steps of
    /// [`Self::write_identity_classes`]. The result is the next class number after the resolved list, or 0 for an
    /// empty unknown list. `pre_process_constraints` writes it into +2508, which the slice does not read. O(n +
    /// bonds).
    ///
    /// # Panics
    ///
    /// As [`Self::write_identity_classes`].
    pub(crate) fn prune_identity(&mut self, p: Id<Partition>) -> i32 {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if nodes.is_empty() {
            return 0;
        }
        for &g in &nodes {
            self.g_nodes[g].identity_class = 0;
        }
        let mut next = 1;
        for &g in &nodes {
            let kind = self.geometry(g).kind.0;
            let case = if (4..=6).contains(&kind) {
                IdentityCase::Walk
            } else {
                identity_case(kind)
            };
            match case {
                IdentityCase::Walk => {
                    if self.g_nodes[g].identity_class != 0 {
                        continue;
                    }
                    self.fill_identity_class(g, next);
                    next += 1;
                }
                IdentityCase::Own => {
                    self.g_nodes[g].identity_class = next;
                    next += 1;
                }
                IdentityCase::None => self.g_nodes[g].identity_class = -1,
                IdentityCase::Skip => {}
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
            self.g_nodes[g].identity_class = next;
            next += 1;
        }
        next
    }

    /// The walk of `prune_identity_class(g, class, false, d)` (0x48d470): the node and each node that an active
    /// identity bond connects get the class. O(n + bonds) in the class.
    fn fill_identity_class(&mut self, start: Id<GNode>, class: i32) {
        let mut stack = vec![start];
        while let Some(g) = stack.pop() {
            if self.g_nodes[g].identity_class == class {
                continue;
            }
            self.g_nodes[g].identity_class = class;
            for h in self.active_bonds(g) {
                let d = &self.d_nodes[self.bonds[h].d_node];
                if d.kind.0 != IDENTITY_TYPE && d.flags & D_IDENTITY == 0 {
                    continue;
                }
                assert!(
                    d.flags & D_FLAG_2 == 0,
                    "an identity bond with the bit 2 of d +296 needs identity_unbreakable_class (0x48ca40): task K.3"
                );
                stack.push(self.other_node(h));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{IdentityCase, identity_case};
    use crate::model::kinds::GeometryKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn each_type_has_the_case_of_partition_identities() {
        for (t, case) in [
            (0, IdentityCase::Walk),
            (2, IdentityCase::Walk),
            (4, IdentityCase::Own),
            (7, IdentityCase::Own),
            (10, IdentityCase::Own),
            (12, IdentityCase::Walk),
            (14, IdentityCase::None),
            (15, IdentityCase::None),
            (17, IdentityCase::Walk),
            (22, IdentityCase::Skip),
            (24, IdentityCase::None),
            (28, IdentityCase::Skip),
            (-1, IdentityCase::Skip),
        ] {
            assert_eq!(identity_case(t), case, "the type {t}");
        }
    }

    #[test]
    fn the_star_of_a_pattern_gets_no_number_as_in_the_second_solve_of_the_record() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.25, 1.75]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        s.prepare_patterned_for_resolve(d, true);
        let main = s.main;
        let star = s.d_nodes[d].star.expect("the pattern star");
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        assert_eq!(unknown[0], star, "the star is at the head");
        assert_eq!(s.geometry(star).kind, GeometryKind::STAR_NODE);
        let next = s.prune_identity(main);
        let classes: Vec<i32> = unknown.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [-1, 1, 2, 3, 4], "the measured class 4 of the pattern node");
        assert_eq!(next, 5);
    }
}
