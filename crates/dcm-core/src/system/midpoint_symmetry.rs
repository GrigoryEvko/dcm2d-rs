//! `DCM2_replace_midpoints_with_symmetry` (0x6ef160): the rule of `prune_overconstrained` (0x644410, decompiled line
//! 1243) that can change the star of a MIDPOINT d node into a SYMMETRIC d node about a new axis line (task B.4).
//!
//! The rule walks the system dimension list (+144) from its head. For each MIDSTAR_CEN star d node (the type 48) that
//! is not passive, it asks `DCM2_midpt_star::leave_as_midpoint` (0x6eeaa0) of the star. Each star with the answer
//! `false` puts its MIDPOINT d node (star +552) onto a stack. After the walk, `DCM2_midpoint_d_node::replace_star`
//! (0x6e6610) runs on each d node of the stack, the last push first. The result is `true` (a start again of the
//! rules) if the stack was not empty. The first argument of the rule (the dimension list, +104) is not read.
//!
//! # The measures (with `gdb` on the original)
//!
//! - The six recorded scenarios with a MIDPOINT (`b4_midpoint_points`, `b4_midpoint_lines`, `b4_comsol`,
//!   `b4e_comsol_shared_end`, `j1_b4_journal`, and `x1_walks_midpoint`): 1, 1, 2, 2, 2, and 1 calls of
//!   `leave_as_midpoint`. In each call, the centre of the star has one active bond (its MIDSTAR_CEN), and the result
//!   is `true`. The rule gives `false`.
//! - The generated CAD models `cad_10230_30` and `cad_14865_30`: the centre has two active bonds in 3 and 6 calls.
//!   The second bond goes to a different star. `my_set` of the centre and of `gact_node` of the two stars is null,
//!   `circular_closed_patterned` is `false`, `being_dragged_directly` of the centre is `false` (`true` in one call of
//!   `cad_14865_30`, then `find_common_circle` is `false`), slot 165 (`resolvable`) of the centre gives 0, and
//!   `coincident_to(centre, line_through_points(gact, goth))` is `false`. Thus the result is `false`, and
//!   `replace_star` runs.
//!
//! # The path of `replace_star` (measured, no port)
//!
//! `get_midpt_axis` (0x6e5c30) makes a new line g node through the centre (the identity class from system +2508 and
//! the parallel class from +2512), a COINCIDENT of the new line and the centre, and a PERPENDICULAR of the line
//! through the two ends and the new line. Then `replace_star` makes the SYMMETRIC of the two ends about the new line
//! (`make_constraint` 0x5f0ff0 with the star component 3), and its activate makes the symmetry star. In the type
//! classes: two type nodes for the new line, the bond items of the three new d nodes, the rigid star items, the erase
//! of the two star items of the midpoint star, and `delete_type_nodes` of the midpoint star. Then
//! `DCM2_idimension_system::process_new_star` (0x4afde0) runs `DCM2_constrained_to_excited::process_new_star`
//! (0x4afc50), because option 10510 is 1: in `cad_14865_30`, the class of `gact_node` has the state 3, and
//! `class_now_defined` and `solve_from_fully_defining` run. Then the midpoint star and its three star d nodes go
//! (slot 21), and the MIDSTAR_CEN count (global data +92) decreases by 1. The MIDPOINT keeps the SYMMETRIC at +328 and
//! the COINCIDENT at +336, and the SYMMETRIC keeps the MIDPOINT at +344. After the start again, `split_angular` of the
//! new line makes the SYMMETRIC again. The port has none of these steps, thus `replace_star` stops by name.

use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

impl<F: Application> System<F> {
    /// `DCM2_replace_midpoints_with_symmetry(dimension_list, system_dimension_list)` (0x6ef160) on the partition `p`.
    /// The result is `true` if a star changes, which starts the rules again. O(d) in the d nodes of the system
    /// dimension list, plus the tests of each star.
    ///
    /// 1. Each d node of the system dimension list from its head, with the type 48 (`MIDSTAR_CEN`): the inline test of
    ///    `DCM2_d_node::passive` (slot 106) skips it if its first bond and the pair of that bond are passive (+52 is 1).
    /// 2. Slot 297 of the d node (`DCM2_d_node::midpt_star`, 0x3fe340) is slot 279 (`star_node`): the star g node of
    ///    its second bond ([`Self::star_of_d`]). A null star goes to the next d node.
    /// 3. If [`Self::leave_as_midpoint`] of the star is `false`, the MIDPOINT d node of the star (+552) goes onto the
    ///    stack.
    /// 4. [`Self::replace_star`] of each d node of the stack, the last push first.
    ///
    /// # Panics
    ///
    /// As [`Self::leave_as_midpoint`] and [`Self::replace_star`] (task B.4).
    pub(crate) fn replace_midpoints_with_symmetry(&mut self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].system_dimensions;
        let mut stack = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if self.d_nodes[d].kind != ConstraintKind::MIDSTAR_CEN {
                continue;
            }
            let h1 = self.d_nodes[d].bonds[0];
            let h2 = self.bonds[h1].pair.expect("a star d node has the other bond (+64)");
            if self.bonds[h1].passive && self.bonds[h2].passive {
                continue;
            }
            let Some(star) = self.star_of_d(d) else {
                continue;
            };
            if !self.leave_as_midpoint(star) {
                let origin = self.g_nodes[star]
                    .star
                    .as_ref()
                    .expect("a star g node has its data")
                    .origin;
                stack.push(origin);
            }
        }
        let changed = !stack.is_empty();
        while let Some(d) = stack.pop() {
            self.replace_star(d);
        }
        changed
    }

    /// `DCM2_midpt_star::leave_as_midpoint()` (0x6eeaa0) of the star `star`: `true` if the MIDPOINT d node keeps its
    /// star. O(n + b) in the identicals of the centre.
    ///
    /// The centre C is the g node of the first bond of the third star d node (star +544). The function first calls
    /// `DCM2_g_node::store_all_active(stack, null)` (0x5e85d0, [`Self::store_active_bonds`]) of C. With one bond on the
    /// stack (the dword compare at 0x6eeb08), the result is `true`. This is the measured path of each recorded
    /// scenario with a MIDPOINT.
    ///
    /// # Panics
    ///
    /// With a different count of active bonds: the tests after the count (`my_set`, the stars of the active bonds,
    /// `circular_closed_patterned`, the drag tests, `find_common_circle`, slot 165, and `mstar_check_resolvable`) come
    /// with task B.4. The two measured models with two bonds give `false` (refer to the module doc), and then
    /// [`Self::replace_star`] stops.
    fn leave_as_midpoint(&self, star: Id<GNode>) -> bool {
        let data = self.g_nodes[star].star.as_ref().expect("a star g node has its data");
        let centre_d = data.d_nodes[2].expect("a midpoint star has its third star d node (+544)");
        let centre = self.bonds[self.d_nodes[centre_d].bonds[0]].g_node;
        let mut active = Vec::new();
        self.store_active_bonds(centre, None, &mut active);
        assert!(
            active.len() == 1,
            "DCM2_midpt_star::leave_as_midpoint (0x6eeaa0) with {} active bonds on the centre of the star comes with \
             task B.4",
            active.len()
        );
        true
    }

    /// `DCM2_midpoint_d_node::replace_star()` (0x6e6610) of the MIDPOINT d node `d`: the change of its star into a
    /// SYMMETRIC d node about a new axis line. Refer to the module doc for the measured steps.
    ///
    /// # Panics
    ///
    /// Always: the function comes with task B.4.
    fn replace_star(&mut self, d: Id<DNode>) {
        panic!(
            "DCM2_midpoint_d_node::replace_star (0x6e6610) of the MIDPOINT d node cn {} in \
             DCM2_replace_midpoints_with_symmetry (0x6ef160) comes with task B.4",
            self.d_nodes[d].creation_number
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2, the point 3 (the centre), and the point 4, with a MIDPOINT d node of the points 1, 2, and 3
    /// and its star. The point 4 and the DISTANCE 11 to the centre are for a second active bond.
    fn midpoint_with_star() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, xy) in [(1, [0.0, 0.0]), (2, [4.0, 1.0]), (3, [2.0, 0.5]), (4, [3.0, 3.0])] {
            s.app.shapes.insert(a, Shape::Point(xy));
        }
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        s.app.dimensions.insert(11, (DType::Distance, 1.0));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        s.prepare_midpoint_for_resolve(d, true);
        (s, g, d)
    }

    #[test]
    fn a_centre_with_one_active_bond_keeps_the_midpoint_star() {
        let (mut s, _, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let star = s.d_nodes[d].star;
        assert!(!s.replace_midpoints_with_symmetry(p), "the rule changes nothing");
        assert_eq!(s.d_nodes[d].star, star);
    }

    #[test]
    fn a_passive_centre_star_d_node_is_not_asked() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let distance = s.add_d(AppPtr::from_addr(11), g[2], g[3]).expect("a distance");
        s.activate(distance);
        let star = s.d_nodes[d].star.expect("the star");
        let centre = s.g_nodes[star]
            .star
            .as_ref()
            .and_then(|x| x.d_nodes[2])
            .expect("the MIDSTAR_CEN");
        for h in s.d_nodes[centre].bonds {
            s.passify_bond(h);
        }
        assert!(!s.replace_midpoints_with_symmetry(p));
    }

    #[test]
    #[should_panic(expected = "DCM2_midpt_star::leave_as_midpoint (0x6eeaa0) with 2 active bonds")]
    fn a_centre_with_two_active_bonds_stops_by_name() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let distance = s.add_d(AppPtr::from_addr(11), g[2], g[3]).expect("a distance");
        s.activate(distance);
        let _ = s.replace_midpoints_with_symmetry(p);
    }
}
