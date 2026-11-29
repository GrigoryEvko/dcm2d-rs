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
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The constraint type 42: the bond of a pattern star (`store_all_active(42)` of `circular_closed_patterned`).
const PATTERN_STAR_BOND: i32 = 42;
/// The type bits of a set geometry (+28 of the geometry) that `leave_as_midpoint` tests at 0x6ef07d.
const SET_TYPE_BITS: u32 = 0x0400_0380;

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
    /// star. O(n + b) in the identicals of the centre, plus slot 165.
    ///
    /// The centre C is the g node of the first bond of the third star d node (star +544), A is `gact_node`, and O is
    /// `goth_node`.
    ///
    /// 1. `DCM2_g_node::store_all_active(stack, null)` (0x5e85d0, [`Self::store_active_bonds`]) of C. With one bond
    ///    on the stack (the dword compare at 0x6eeb08), the result is `true`. This is the measured path of each
    ///    recorded scenario with a MIDPOINT.
    /// 2. If `my_set` of C is null: the result is `false` if the star (slot 297) of the d node of an active bond has
    ///    a set for its two ends. `my_set` is null for each node of the port ([`Self::my_set`]), thus the walk
    ///    gives no result.
    /// 3. `false` if `circular_closed_patterned(O, A, null, null)` ([`Self::circular_closed_patterned`]).
    /// 4. If C, or `graph_node` of C, or a member of a set graph node (the type bits 0x4000380) is
    ///    `being_dragged_directly(false)`: `false` if `find_common_circle(null)` (0x6e5a70).
    /// 5. With R the set of C, or C: if slot 165 (`resolvable(null, stack, true, null)`) of R is not 0, the result is
    ///    the bias test (`LABEL_61`, [`Self::midpoint_bias_test`]).
    /// 6. Else `false` unless C, A, and O are points, `line_through_points(A, O, null, null, true)` gives a line L,
    ///    and `coincident_to(C, L, null, null)` is `true`. Then `mstar_check_resolvable` (0x6e50e0) decides, and
    ///    the result `true` goes to the bias test.
    ///
    /// The `false` of the steps 3 thru 6 is the dword of the result of `circular_closed_patterned`, which is 0.
    ///
    /// Measured with `gdb` in the CAD seeds 6956, 2999, and 12012: each call has two or more active bonds,
    /// `circular_closed_patterned` gives 0, C is not dragged, slot 165 gives a code that is not 0, and
    /// `resolving_bias` gives 1. Thus the result is `true`.
    ///
    /// # Panics
    ///
    /// For a drag of C (`find_common_circle`), a set graph node, and the path of `mstar_check_resolvable` (task
    /// B.4). As [`Self::circular_closed_patterned`] and slot 165.
    fn leave_as_midpoint(&mut self, star: Id<GNode>) -> bool {
        let data = self.g_nodes[star].star.as_ref().expect("a star g node has its data");
        let centre_d = data.d_nodes[2].expect("a midpoint star has its third star d node (+544)");
        let centre = self.bonds[self.d_nodes[centre_d].bonds[0]].g_node;
        let mut active = Vec::new();
        self.store_active_bonds(centre, None, &mut active);
        if active.len() == 1 {
            return true;
        }
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        if self.circular_closed_patterned(goth, gact) {
            return false;
        }
        let graph = self.my_set(centre).unwrap_or(centre);
        let dragged = self.being_dragged_directly(centre, false) || self.being_dragged_directly(graph, false);
        assert!(
            dragged || self.geometry(graph).type_bit & SET_TYPE_BITS == 0,
            "the members of a set graph node in DCM2_midpt_star::leave_as_midpoint (0x6ef07d) come with task B.4"
        );
        if dragged {
            panic!(
                "DCM2_midpt_star::find_common_circle (0x6e5a70) of leave_as_midpoint (0x6eeb9f) comes with task B.4"
            );
        }
        let resolved = self.my_set(centre).unwrap_or(centre);
        if self.resolvable(resolved, true, true).0 != 0 {
            return self.midpoint_bias_test(resolved, gact, goth);
        }
        let point = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::POINT;
        if !point(self, centre) || !point(self, gact) || !point(self, goth) {
            return false;
        }
        let Some(line) = self.line_through_points(gact, goth) else {
            return false;
        };
        if !self.coincident_to(centre, line) {
            return false;
        }
        panic!("mstar_check_resolvable (0x6e50e0) of DCM2_midpt_star::leave_as_midpoint (0x6eee49) comes with task B.4")
    }

    /// The bias test of `leave_as_midpoint` (`LABEL_61`, 0x6ef00d thru 0x6ef12d) for the node `r` and the ends `gact`
    /// and `goth` of the star. O(b) in the bonds of `gact`.
    ///
    /// The result is `true` unless `resolving_bias(null)` of `r` is 2 ([`Self::resolving_bias_kind`]) and
    /// `resolving_bias_compare` (0x6077c0, with the linear resolution) of `r` with `gact`, and then of `r` with
    /// `goth`, is negative. Then the result is `true` if `constrained_directly_to(DISTANCE, goth, false)` of `gact`
    /// finds no d node.
    fn midpoint_bias_test(&self, r: Id<GNode>, gact: Id<GNode>, goth: Id<GNode>) -> bool {
        if self.resolving_bias_kind(r) != 2 {
            return true;
        }
        let tol = self.globals.resolutions.linear;
        let worse = |g: Id<GNode>| self.bias_of(r).compare(&self.bias_of(g), tol) < 0;
        if !worse(gact) || !worse(goth) {
            return true;
        }
        self.constrained_directly_to(gact, ConstraintKind::DISTANCE, goth, false)
            .is_none()
    }

    /// `DCM2_g_node::circular_closed_patterned(a, null, null)` (0x7c0930) of `g`: the stack of the active bonds of the
    /// type 42 of `g` (`store_all_active(42)`), from the top. A bond whose pattern node (`DCM2_h_node::pattern_node`,
    /// [`Self::bond_pattern_node`]) is a circular pattern (17) with the integer +540 not 0 goes to
    /// `DCM2_g_node::patterned(a, P, null, null, null, false)`. The first `true` of that call gives `true`. Else
    /// `false`. O(n + b) in the identicals of `g`.
    ///
    /// # Panics
    ///
    /// For a bond to a circular pattern with +540 not 0: `DCM2_g_node::patterned` (0x7c0470) comes with task B.4.
    fn circular_closed_patterned(&self, g: Id<GNode>, a: Id<GNode>) -> bool {
        for h in self.active_stack(g, ConstraintKind(PATTERN_STAR_BOND)) {
            let Some(pattern) = self.bond_pattern_node(h) else {
                continue;
            };
            let count = self.g_nodes[pattern].pattern.as_ref().map_or(0, |x| x.int_540);
            if self.geometry(pattern).kind == GeometryKind::CIRCULAR_PATTERN && count != 0 {
                panic!(
                    "DCM2_g_node::patterned (0x7c0470) of the g node {a:?} in circular_closed_patterned (0x7c0930) \
                     comes with task B.4"
                );
            }
        }
        false
    }

    /// `DCM2_midpt_star::equivalent(b)` (0x6e5730) of the midpoint star `a`: the ends of the two stars are equivalent
    /// (`DCM2_g_node::equivalent`), in the same sequence or crossed. O(1).
    ///
    /// With A1 and O1 the ends of `a` (`gact_node` and `goth_node`), and A2 and O2 the ends of `b`: `false` unless A1
    /// is a line. Then `true` if E(A1, A2) and E(O1, O2), or E(A1, O2) and E(O1, A2).
    pub(crate) fn midpoint_stars_equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (a1, a2) = (self.gact_node(a), self.gact_node(b));
        if self.geometry(a1).kind != GeometryKind::LINE {
            return false;
        }
        let (o1, o2) = (self.goth_node(a), self.goth_node(b));
        (self.equivalent(a1, a2) && self.equivalent(o1, o2)) || (self.equivalent(a1, o2) && self.equivalent(o1, a2))
    }

    /// The support pair of `equivalent_supports` (0x924960, decompiled lines 86 thru 135) with a DISTANCE (the
    /// effective type 0) to `line` and a MIDSTAR_CEN (48) to the midpoint star `star`. O(b) in the COINCIDENT bonds
    /// of the ends of the star.
    ///
    /// 1. `false` unless `line` is a line.
    /// 2. If the first end A of the star is a line: `parallel(A, line)` and `parallel(O, line)` (0x48d0b0,
    ///    [`Self::g_parallel`]), with O the second end.
    /// 3. Else `false` unless A is a point. Then `true` if `line_through_points(A, O, null, null, true)` gives a line
    ///    L and `perpendicular(L, line)` (0x48d0d0) is `true`.
    pub(crate) fn line_equivalent_to_midpoint_star(&self, line: Id<GNode>, star: Id<GNode>) -> bool {
        if self.geometry(line).kind != GeometryKind::LINE {
            return false;
        }
        let (a, o) = (self.gact_node(star), self.goth_node(star));
        match self.geometry(a).kind {
            GeometryKind::LINE => self.g_parallel(a, line) && self.g_parallel(o, line),
            GeometryKind::POINT => self
                .line_through_points(a, o)
                .is_some_and(|l| self.perpendicular(l, line)),
            _ => false,
        }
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
    fn a_centre_with_two_active_bonds_and_a_resolvable_code_keeps_the_star() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let distance = s.add_d(AppPtr::from_addr(11), g[2], g[3]).expect("a distance");
        s.activate(distance);
        let star = s.d_nodes[d].star;
        assert_ne!(s.resolvable(g[2], true, true).0, 0, "slot 165 of the centre");
        assert!(!s.replace_midpoints_with_symmetry(p), "the bias test keeps the star");
        assert_eq!(s.d_nodes[d].star, star);
    }

    #[test]
    fn two_midpoint_stars_of_equivalent_lines_are_equivalent_in_each_sequence() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 3.0], [1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 2.0]));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        s.app.dimensions.insert(11, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d1 = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        let d2 = s.add_d3(AppPtr::from_addr(11), g[1], g[0], g[2]).expect("a midpoint");
        s.prepare_midpoint_for_resolve(d1, true);
        s.prepare_midpoint_for_resolve(d2, true);
        let (a, b) = (s.d_nodes[d1].star.unwrap(), s.d_nodes[d2].star.unwrap());
        assert!(s.midpoint_stars_equivalent(a, a));
        assert!(s.midpoint_stars_equivalent(a, b), "the crossed sequence");
        assert!(!s.line_equivalent_to_midpoint_star(a, a), "a star is not a line");
    }

    #[test]
    #[should_panic(expected = "DCM2_midpt_star::find_common_circle (0x6e5a70)")]
    fn a_dragged_centre_with_two_active_bonds_stops_at_find_common_circle() {
        let (mut s, g, d) = midpoint_with_star();
        let p = s.partition_of_d(d);
        let distance = s.add_d(AppPtr::from_addr(11), g[2], g[3]).expect("a distance");
        s.activate(distance);
        s.init_drag(g[2], 0);
        s.set_drag_status(g[2], 1);
        let _ = s.replace_midpoints_with_symmetry(p);
    }
}
