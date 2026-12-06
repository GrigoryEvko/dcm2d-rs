//! `DCM2_prune_imply_perpendiculars_from_circles_ellipses` (0x9e3690, decompiled lines 983 and 1683 of
//! `prune_overconstrained`) with its static `add_implied_perpendicular` (0x9d9440), and `update_parallel_class`
//! (0x5e2850) of `DCM2_g_node::make_constraint` (0x5f12d0).
//!
//! The rule finds a line L that is tangent to a circle C at a point P, and a second line M through P that also goes
//! through the centre of C. Then M is perpendicular to L, and the rule makes the PERPENDICULAR of L and M.
//!
//! Measured with `gdb` in `x2_comsol_model1`: in the tenth and in the eleventh `re_evaluate`, the second pass of the
//! rules (after the start again of `strip_zero_triangles`) makes one PERPENDICULAR between the line with the
//! identity class 9 (L) and the line with the identity class 7 (M), and the rule gives `true`. The third pass gives
//! `false`. The parallel class of M (7) becomes −9. The new d node has the flag word +296 equal to 0 and the property
//! bits +284 equal to 8.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The bit 0 of d +296: an identity.
const D_IDENTITY: u32 = 1;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_imply_perpendiculars_from_circles_ellipses(unknown_list, dimension_list, D, global data)`
    /// (0x9e3690) with D the system dimension list (`with_list`, decompiled line 983) or null (line 1683). The result
    /// is `true` if a PERPENDICULAR is new. O(d · b²) for d d nodes and b bonds of a node.
    ///
    /// 1. With a TANGENT count (global data +44) and a circle count (+12) of 0, the result is `false` if the ellipse
    ///    count (+16) is 0. Else the two loops do not occur.
    /// 2. With D and a circle count more than 0: each TANGENT d node of `dimension_list` with an active first bond,
    ///    from the head, gets [`Self::add_implied_perpendicular`]. Then the same for each TANGENT d node of D.
    /// 3. The walk of `unknown_list` with `set_flag_on_identicals`: each circle gets `add_implied_perpendicular4` to
    ///    `7` (0x9de5f0, 0x9e0ad0, 0x9dea90, and 0x9e2710), and each ellipse gets `add_implied_perpendicular8`
    ///    (0x9e1640).
    ///
    /// Not ported: the functions of step 3. They give 0 in each call of `x2_comsol_model1` (measured), and the
    /// weight table of the module `prune_rules` gives no hit of the graph functions in this rule outside
    /// `x2_comsol_model1`. Thus they stay skipped (the rule body policy of task B.5). At the line 1683 (with no D),
    /// only step 3 runs.
    pub(crate) fn prune_imply_perpendiculars(&mut self, p: Id<Partition>, with_list: bool) -> bool {
        let q = &self.partitions[p];
        let data = q.global_data;
        if data.tangents == 0 && data.circles == 0 {
            return false;
        }
        let (dimensions, system) = (q.dimensions, q.system_dimensions);
        let mut count = 0;
        if with_list && data.circles > 0 {
            for list in [dimensions, system] {
                for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                    let node = &self.d_nodes[d];
                    if node.kind == ConstraintKind::TANGENT && !self.bonds[node.bonds[0]].passive {
                        count += i32::from(self.add_implied_perpendicular(p, d, system));
                    }
                }
            }
        }
        count > 0
    }

    /// `add_implied_perpendicular(d, D)` (0x9d9440, static) for the TANGENT `d` of a line L and a circle C. The
    /// result is `true` if the function makes a PERPENDICULAR. O(b²) in the bonds of the nodes of the walks.
    ///
    /// The stacks of `store_all_active` are read from the top (the last push first).
    ///
    /// 1. The ends of `d` must be a line and a circle, in either order.
    /// 2. Each COINCIDENT of C to a point P that is not concentric with C (+152).
    /// 3. A COINCIDENT bond of P to a node with the identity class of L (P is on L). Then each other COINCIDENT bond
    ///    of P to a line M that is not parallel and not perpendicular to L (+148), with `allowed_implication(L, M)`.
    /// 4. The first path: if `implied_zero_radius(C)` is `false`, and M has a COINCIDENT to the identity class of the
    ///    centre of C (`concentric_point(true)`), the function makes the PERPENDICULAR.
    /// 5. The second path ([`Self::implied_perpendicular_by_tangent`]): a different route to the same make.
    ///
    /// The make is `make_constraint(L, PERPENDICULAR, M, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0, the
    /// pushes at 0x9d9b61 give the alignment 0): `make_constraint` (0x5f0ff0) with its slot 210, then
    /// `update_parallel_class(M, −class of L)`. The alignment is not specified, thus
    /// `DCM2_pp_alignment_handler::add_constraint` does not occur.
    ///
    /// # Panics
    ///
    /// For a new d node with the identity bit: that is not possible for a PERPENDICULAR.
    pub(crate) fn add_implied_perpendicular(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        list: Id<NodeList<DNode>>,
    ) -> bool {
        let [h0, h1] = self.d_nodes[d].bonds;
        let (a, b) = (self.bonds[h0].g_node, self.bonds[h1].g_node);
        let (ka, kb) = (self.geometry(a).kind, self.geometry(b).kind);
        let (line, circle) = if is_circle(ka) && kb == GeometryKind::LINE {
            (b, a)
        } else if is_circle(kb) && ka == GeometryKind::LINE {
            (a, b)
        } else {
            return false;
        };
        let Some(m) = self.implied_perpendicular_line(line, circle) else {
            return false;
        };
        let new = self.make_unpruned_constraint(line, m, ConstraintKind::PERPENDICULAR, list);
        self.update_type_classes_of_new_d(p, new);
        assert!(
            self.d_nodes[new].flags & D_IDENTITY == 0,
            "the identity bit of a PERPENDICULAR of make_constraint (0x5f0ff0) is not possible"
        );
        let class = self.g_nodes[line].classes[0];
        self.update_parallel_class(p, m, class.wrapping_neg());
        true
    }

    /// The steps 2 to 5 of [`Self::add_implied_perpendicular`]: the line M of the new PERPENDICULAR, or `None`.
    /// O(b²) in the bonds of the nodes of the walks.
    fn implied_perpendicular_line(&self, line: Id<GNode>, circle: Id<GNode>) -> Option<Id<GNode>> {
        let class_of = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same_class = |g: Id<GNode>, c: i32| c > 0 && class_of(g) == c;
        for b1 in self.active_stack(circle, ConstraintKind::COINCIDENT) {
            let point = self.other_node(b1);
            if self.geometry(point).kind != GeometryKind::POINT || self.concentric(point, circle) {
                continue;
            }
            let bonds = self.active_stack(point, ConstraintKind::COINCIDENT);
            for &on_line in &bonds {
                let c = class_of(self.other_node(on_line));
                if c <= 0 || c != class_of(line) {
                    continue;
                }
                for &b2 in &bonds {
                    let m = self.other_node(b2);
                    if b2 == on_line || self.geometry(m).kind != GeometryKind::LINE {
                        continue;
                    }
                    if self.g_parallel(m, line) || self.perpendicular(m, line) || !self.allowed_implication(line, m) {
                        continue;
                    }
                    if !self.implied_zero_radius(circle)
                        && self
                            .concentric_point(circle, true)
                            .is_some_and(|centre| self.coincident_to(m, centre))
                    {
                        return Some(m);
                    }
                    if self.implied_perpendicular_by_tangent(line, circle, point, m, &same_class) {
                        return Some(m);
                    }
                }
            }
        }
        None
    }

    /// The second path of `add_implied_perpendicular` (0x9d97c9 thru 0x9d9b61, decompiled lines 195 to 321) for the
    /// line L, the circle C, the point P, and the line M. The result is `true` for the make. O(b³) in the bonds of
    /// the nodes of the walks.
    ///
    /// 1. z = `implied_zero_radius(C)`.
    /// 2. Each COINCIDENT of M to a node Y that is not in the identity class of P. Each COINCIDENT of Y to a node Z
    ///    that is concentric with C. With z, a node Z with `implied_zero_radius` is skipped.
    /// 3. Each other COINCIDENT of Y to a node W that is parallel to L and not in the identity class of L: if a
    ///    TANGENT of Z goes to the identity class of W, the result is `true`.
    fn implied_perpendicular_by_tangent(
        &self,
        line: Id<GNode>,
        circle: Id<GNode>,
        point: Id<GNode>,
        m: Id<GNode>,
        same_class: &impl Fn(Id<GNode>, i32) -> bool,
    ) -> bool {
        let class_of = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let zero = self.implied_zero_radius(circle);
        for b3 in self.active_stack(m, ConstraintKind::COINCIDENT) {
            let y = self.other_node(b3);
            if same_class(y, class_of(point)) {
                continue;
            }
            let bonds = self.active_stack(y, ConstraintKind::COINCIDENT);
            for &b4 in &bonds {
                let z = self.other_node(b4);
                if !self.concentric(z, circle) || (zero && self.implied_zero_radius(z)) {
                    continue;
                }
                for &b5 in &bonds {
                    let w = self.other_node(b5);
                    if b5 == b4 || !self.g_parallel(w, line) || same_class(w, class_of(line)) {
                        continue;
                    }
                    let tangents = self.active_stack(z, ConstraintKind::TANGENT);
                    if tangents.iter().any(|&t| same_class(self.other_node(t), class_of(w))) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `store_all_active(kind)` (0x5ea880) of `g`, in the read order of the stack of the original: the last push
    /// first. O(n + b) in the identicals.
    pub(crate) fn active_stack(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<crate::system::nodes::Bond>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut stack);
        stack.reverse();
        stack
    }

    /// `update_parallel_class(g, class)` (0x5e2850, static). O(n) in the g nodes of the partition.
    ///
    /// 1. A node with the parallel class (+148) 0 gets `class`.
    /// 2. A node with the class `class` does not change.
    /// 3. Else each g node of the partition with the old class c gets `class`, and each node with −c gets −`class`.
    ///
    /// The original walks the g node list of the system (+8 of the object at g +8), with the children of each set
    /// (slot 26). Interpretation: the port walks the three g node lists of the partition (`unknown`, `resolved`,
    /// and `unresolved`). The original also reads slot 10 and slot 7 of the object at g +8 for a node in a part. The
    /// port has no part with its own walk here.
    ///
    /// A node whose slot 26 (`g_list`) gives a member list with a head gets its class first, and then each member
    /// from the head of the member list gets the same test. After the last member, the walk continues at the node
    /// after the set. The original keeps only one set of the walk (the decompiled variable `v6`), thus it has no
    /// correct walk of a set in a set. A relative transform node (the type 26) has the base slot 26
    /// (`DCM2_g_node::glist`, 0x5f0fd0), which gives null: it has no member walk.
    ///
    /// # Panics
    ///
    /// For a set of the types 7 thru 9 with no member list in the port (task B.5), and for a set in the member list
    /// of a set.
    pub(crate) fn update_parallel_class(&mut self, p: Id<Partition>, g: Id<GNode>, class: i32) {
        let old = self.g_nodes[g].classes[0];
        if old == 0 {
            self.g_nodes[g].classes[0] = class;
            return;
        }
        if old == class {
            return;
        }
        let q = &self.partitions[p];
        let lists = [q.unknown, q.resolved, q.unresolved];
        let mut nodes = Vec::new();
        for list in lists {
            for x in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let kind = self.geometry(x).kind.0;
                assert!(
                    !matches!(kind, 7..=9) || self.is_app_set(x),
                    "the walk of the children of a set with no member list (the geometry type {kind}) in \
                     update_parallel_class (0x5e2850) comes with task B.5"
                );
                nodes.push(x);
                if self.is_app_set(x) {
                    for m in self.set_members(x) {
                        assert!(
                            !self.is_app_set(m),
                            "the walk of a set in a set in update_parallel_class (0x5e2850) comes with task B.5"
                        );
                        nodes.push(m);
                    }
                }
            }
        }
        for x in nodes {
            let c = self.g_nodes[x].classes[0];
            if c == old {
                self.g_nodes[x].classes[0] = class;
            } else if c == old.wrapping_neg() {
                self.g_nodes[x].classes[0] = class.wrapping_neg();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The figure of `x2_comsol_model1`: the circle 1 (centre 5) is tangent (TANGENT 20) to the line 2 at the point
    /// 3, and the line 4 goes through the point 3 and the centre 5. The classes are the classes of
    /// `prune_equivalent`: the identity classes, the parallel classes 9 (line 2) and 7 (line 4), and the concentric
    /// class 6 of the circle and its centre.
    fn tangent_figure() -> (System<TestApp>, Id<DNode>, [Id<GNode>; 5]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 1.0], 1.0));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.shapes.insert(4, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        app.shapes.insert(5, Shape::Point([0.0, 1.0]));
        for (id, kind) in [
            (20, DType::Tangent),
            (21, DType::Coincident),
            (22, DType::Coincident),
            (23, DType::Coincident),
            (24, DType::Coincident),
            (25, DType::Concentric),
        ] {
            app.dimensions.insert(id, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4, 5].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let [circle, line, point, m, centre] = g;
        let tangent = s.add_d(AppPtr::from_addr(20), circle, line).expect("a tangent");
        for (id, a, b) in [
            (21, point, circle),
            (22, point, line),
            (23, point, m),
            (24, centre, m),
            (25, centre, circle),
        ] {
            s.add_d(AppPtr::from_addr(id), a, b).expect("a constraint");
        }
        for (x, identity, parallel, concentric) in [
            (circle, 10, 0, 6),
            (line, 9, 9, 0),
            (point, 3, 0, 3),
            (m, 7, 7, 0),
            (centre, 5, 0, 6),
        ] {
            s.g_nodes[x].identity_class = identity;
            s.g_nodes[x].classes[0] = parallel;
            s.g_nodes[x].classes[1] = concentric;
        }
        (s, tangent, g)
    }

    #[test]
    fn the_tangent_point_on_a_line_through_the_centre_gives_a_perpendicular() {
        let (mut s, tangent, [_, line, _, m, _]) = tangent_figure();
        let p = s.main;
        let system = s.partitions[p].system_dimensions;
        assert!(s.add_implied_perpendicular(p, tangent, system));
        let new = nodes_of(&s.d_nodes, &s.d_lists, system)[0];
        assert_eq!(s.d_nodes[new].kind, ConstraintKind::PERPENDICULAR);
        let ends = s.d_nodes[new].bonds.map(|h| s.bonds[h].g_node);
        assert_eq!(ends, [line, m]);
        assert_eq!(s.g_nodes[m].classes[0], -9, "the parallel class of M becomes −9");
        assert_eq!(s.d_nodes[new].flags, 0);
        assert_eq!(
            s.d_nodes[new].properties, 8,
            "the measured property bits of the new d node"
        );
    }

    #[test]
    fn the_rule_needs_a_tangent_or_a_circle_count_and_the_system_dimension_list() {
        let (mut s, _, _) = tangent_figure();
        let p = s.main;
        let system = s.partitions[p].system_dimensions;
        s.partitions[p].global_data.tangents = 0;
        s.partitions[p].global_data.circles = 0;
        assert!(!s.prune_imply_perpendiculars(p, true));
        s.partitions[p].global_data.tangents = 1;
        s.partitions[p].global_data.circles = 1;
        assert!(!s.prune_imply_perpendiculars(p, false), "the line 1683 has no list");
        assert!(nodes_of(&s.d_nodes, &s.d_lists, system).is_empty());
        assert!(s.prune_imply_perpendiculars(p, true));
        assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, system).len(), 1);
    }

    #[test]
    fn a_tangent_line_through_the_centre_gives_an_implied_zero_radius() {
        let (mut s, _, [circle, _, point, _, centre]) = tangent_figure();
        assert!(!s.implied_zero_radius(circle));
        s.g_nodes[point].identity_class = s.g_nodes[centre].identity_class;
        assert!(s.implied_zero_radius(circle));
    }

    #[test]
    fn a_line_that_is_perpendicular_already_gives_no_new_d_node() {
        let (mut s, tangent, [_, _, _, m, _]) = tangent_figure();
        s.g_nodes[m].classes[0] = -9;
        let p = s.main;
        let system = s.partitions[p].system_dimensions;
        assert!(!s.add_implied_perpendicular(p, tangent, system));
        assert!(nodes_of(&s.d_nodes, &s.d_lists, system).is_empty());
    }

    #[test]
    fn update_parallel_class_changes_the_class_and_its_negative_class() {
        let (mut s, _, [_, line, _, m, _]) = tangent_figure();
        let p = s.main;
        s.g_nodes[line].classes[0] = -7;
        s.update_parallel_class(p, m, 4);
        assert_eq!((s.g_nodes[m].classes[0], s.g_nodes[line].classes[0]), (4, -4));
    }

    /// The walk of `update_parallel_class` (0x5e2850) also goes through the member list of a set: the member line
    /// with the old class gets the new class, and the member line with the negative old class gets the negative new
    /// class.
    #[test]
    fn the_new_parallel_class_goes_to_the_members_of_a_set() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(dcm_types::enums::GType::Set));
        for id in 2..=4 {
            app.shapes.insert(id, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let [outside, member, opposite] = [2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        s.add_to_set(member, set);
        s.add_to_set(opposite, set);
        s.g_nodes[outside].classes[0] = 5;
        s.g_nodes[member].classes[0] = 5;
        s.g_nodes[opposite].classes[0] = -5;
        let p = s.main;
        s.update_parallel_class(p, outside, 8);
        assert_eq!([outside, member, opposite].map(|g| s.g_nodes[g].classes[0]), [8, 8, -8]);
    }
}
