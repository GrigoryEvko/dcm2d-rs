//! The simultaneous case of `analyse_node` in step 2 of `DCM2_prune_constrained_to_fixed`: `solve_simultaneous_case`
//! (0x4f2480), with `simple_not_resolvable` (0x4d8820), `fix_and_solve_identity` (0x4dab80), and
//! `prune_occ_point_case` (0x4cf400).
//!
//! A node that no single bond solves can be solved by its bonds together: a point on two fixed geometries (two
//! bonds, `DCM2_rigid_set_g_g_root` and `DCM2_rigid_set_g_g_compute`), or a circle through three fixed points (three
//! bonds, `DCM2_variable_circle_set_g_g_g_root`).

use super::bond_type;
use super::equivalences::Make;
use super::node::{BondResult, Prunes, SIMULTANEOUS_STOP};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use dcm_frustum::app::Application;

/// The internal status that `solve_simultaneous_case` writes into the equal size of a bond (slot 29 with 11)
const SIMULTANEOUS_STATUS: i32 = 11;

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::solve_simultaneous_case(g, bonds, identicals, used, P, A, C, solved)`
    /// (0x4f2480): solve `g` with the bonds that `analyse_bond` gave 6. The result is 1 (solved), 0 (nothing), or −1
    /// (the analysis of the node stops). O(b log b + n).
    ///
    /// 1. No bond gives 0. f is the freedoms of `g` (+136). A point or a line with a component gives 0. A circle with
    ///    its centre (the components 3) gives 0, and f decreases by 1 if the circle has no radius (the components 9).
    ///    An ellipse, a parametric curve, and an offset curve (the types 3 thru 6 and 18 thru 21) give 0.
    /// 2. More freedoms than bonds give 0. Fewer: all the bonds go into the stack R (in the opposite sequence),
    ///    `sort_bonds_in_importance(R)`, and the f bonds of the top of R go back. With f 0 or less the result is −1.
    /// 3. For the first three bonds from the top, b1, b2, b3: `simple_not_resolvable(b1, bk)` or
    ///    `simple_not_resolvable(b2, b3)` gives 0. The equal size of each d node (slot 77) gets the internal status 11
    ///    (slot 29) until the end, except an equal size of the identity class of an equal size before it.
    /// 4. f 2: T from `DCM2_rigid_set_g_g_root(b1, b2, false)` and `DCM2_rigid_set_g_g_compute(b1, b2, root, false,
    ///    false, T)` (no compute for the root −1). A point g with a point at b1 and `prune_occ_point_case(b1, b2)`
    ///    gives 0. f 3: `DCM2_variable_circle_set_g_g_g_root(g, b1, b2, b3, null, false, null)` (0x9474c0,
    ///    [`Self::variable_circle_set_g_g_g_root`]), and with a root that is not −1,
    ///    `DCM2_variable_circle_set_g_g_g_compute(g, b1, b2, b3, root, false, T, null)` (0x2fbad0,
    ///    [`Self::variable_circle_set_g_g_g_compute`]). The root −1 of a node that is not a circle (the types 2 and
    ///    12) is a failure. Each other f gives −1.
    /// 5. With a failure: −1. Else `transform_stack(identicals, T)`, `fix_and_solve_identity(g, X)`, each node of X,
    ///    from the top, that is not of the identity class of `g` goes onto `solved`, and each bond from the top gets
    ///    `mark_single_bond_used` and goes onto `used`. Each bond of R, from the top, goes to `analyse_bond`: 2, 3,
    ///    and 4 push the d node onto P, A, and C, and 5 writes 0 into the integer +48 of the identicals and gives −1.
    ///    The result is 1.
    ///
    /// # Panics
    ///
    /// At the entry of the numeric subdiagram of a circle whose three bonds give the root −1 (`collect_members` with
    /// the three bonds, `estimate_size`, and `compute(0, 1, 1, 1)`), which the port does not have: task K.3. Also
    /// where the root and the compute of the three bonds panic. A linear pattern node (the type 16) goes to
    /// [`Self::ctf_solve_linear_pattern_simultaneous`] after the test of the bond count.
    pub(super) fn ctf_solve_simultaneous_case(
        &mut self,
        g: Id<GNode>,
        bonds: &mut Vec<Id<Bond>>,
        identicals: &[Id<GNode>],
        used: &mut Vec<Id<DNode>>,
        prunes: &mut Prunes,
        solved: &mut Vec<Id<GNode>>,
    ) -> i32 {
        let n = i32::try_from(bonds.len()).unwrap_or(i32::MAX);
        if n <= 0 {
            return 0;
        }
        let number = self.g_nodes[g].number;
        let mut freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        match self.geometry(g).kind.0 {
            0 | 1 if number != 0 => return 0,
            2 => {
                freedoms = freedoms - 1 + i32::from(number & 9 == 0);
                if number & 3 != 0 {
                    return 0;
                }
            }
            3..=6 | 18..=21 => return 0,
            // Slot 135 of a linear pattern node (`pattern_node`) is the node itself.
            16 => return self.ctf_solve_linear_pattern_simultaneous(g, identicals, used, prunes),
            _ => {}
        }
        if freedoms > n {
            return 0;
        }
        let mut rest = Vec::new();
        if freedoms < n {
            while let Some(h) = bonds.pop() {
                rest.push(h);
            }
            self.ctf_sort_bonds_in_importance(&mut rest);
            if freedoms <= 0 {
                return SIMULTANEOUS_STOP;
            }
            for _ in 0..freedoms {
                let h = rest.pop().expect("the sorted stack has more bonds than the freedoms");
                bonds.push(h);
            }
        }
        // The equal sizes of the bonds (`v184`), and the internal status of each one that gets 11 (`v183`, with the
        // stacks of the statuses that go back at the end).
        let top = |bonds: &Vec<Id<Bond>>, i: usize| bonds[bonds.len() - 1 - i];
        let count = usize::try_from(freedoms.min(3)).unwrap_or(0);
        let mut sizes: Vec<Option<Id<GNode>>> = Vec::new();
        let mut statuses: Vec<(Id<GNode>, i32)> = Vec::new();
        for i in 0..count {
            let h = top(bonds, i);
            if i > 0
                && (self.ctf_simple_not_resolvable(top(bonds, 0), h)
                    || (i == 2 && self.ctf_simple_not_resolvable(top(bonds, 1), h)))
            {
                self.ctf_restore_sizes(&statuses);
                return 0;
            }
            let size = self.equal_size_of_d(self.bonds[h].d_node);
            sizes.push(size);
            let Some(e) = size else {
                continue;
            };
            let class = self.g_nodes[e].identity_class;
            let same = sizes[..i]
                .iter()
                .take(2)
                .flatten()
                .any(|&e0| class > 0 && class == self.g_nodes[e0].identity_class);
            if !same {
                statuses.push((e, self.s_status(e)));
                self.set_g_status(e, SIMULTANEOUS_STATUS);
            }
        }
        let construction: Vec<Id<Bond>> = (0..count).map(|i| top(bonds, i)).collect();
        let mut t = Transform2d::IDENTITY;
        let solved_t = match freedoms {
            2 => {
                let (h1, h2) = (top(bonds, 0), top(bonds, 1));
                // Decompiled lines 562 thru 720: with the byte "use best code", `s_index_ok` (0x4d8930) false gives 0
                // (`LABEL_128`). Else the root −1 gives a failure, and the compute follows with no test of
                // `prune_occ_point_case` (`LABEL_173`). A singular s index perturbs the two nodes first. A port of the
                // path with no perturbation (`s_index_ok` with its solver of two bonds) moved 1 api model to "agree"
                // (2386) and 2 to a difference (task C.1ln): in the api seeds 558 and 2003, `s_index_ok`, the roots,
                // and the results of the simultaneous cases are those of the original (measured with `gdb`), but the
                // refresh of the next `DCM_re_evaluate` reads the fixed geometries in a different order (the
                // point app#8 before the circle app#7 in 2003). Thus the path stays a stop.
                if self.globals.use_best_code {
                    not_ported(
                        "s_index_ok and the perturbation of the root of use_best_code in solve_simultaneous_case",
                        0x4f_33ae,
                    );
                }
                let root = self.rigid_set_g_g_root(h1, h2, false);
                let status = if root == -1 {
                    TStatus::Failed
                } else {
                    self.rigid_set_g_g_compute(h1, h2, root, false, false, &mut t)
                };
                let point = GeometryKind::POINT;
                if self.geometry(g).kind == point
                    && self.geometry(self.bonds[h1].g_node).kind == point
                    && self.ctf_prune_occ_point_case(h1, h2, &mut prunes.whole)
                {
                    self.ctf_restore_sizes(&statuses);
                    return 0;
                }
                status != TStatus::Failed
            }
            3 => {
                let h = [top(bonds, 0), top(bonds, 1), top(bonds, 2)];
                let root = self.variable_circle_set_g_g_g_root(g, h, false);
                if root == -1 {
                    if matches!(self.geometry(g).kind.0, 2 | 12) {
                        not_ported(
                            "the numeric subdiagram (collect_members of the three bonds, then compute) of a circle \
                             with no root in solve_simultaneous_case",
                            0x4f_3263,
                        );
                    }
                    false
                } else {
                    self.variable_circle_set_g_g_g_compute(g, h, root, false, &mut t) != TStatus::Failed
                }
            }
            _ => false,
        };
        // 0x4f2b9e: the statuses go back after the construction, and again at the end (0x4f2df3).
        self.ctf_restore_sizes(&statuses);
        if !solved_t {
            return self.ctf_simultaneous_failure(freedoms, &construction);
        }
        self.ctf_transform_stack(identicals, &t);
        let mut fixed = Vec::new();
        self.ctf_fix_and_solve_identity(g, &mut fixed);
        let class = self.g_nodes[g].identity_class;
        while let Some(x) = fixed.pop() {
            let c = self.g_nodes[x].identity_class;
            if !(c > 0 && c == class) {
                solved.push(x);
            }
        }
        while let Some(h) = bonds.pop() {
            let d = self.bonds[h].d_node;
            self.ctf_mark_used(d);
            used.push(d);
        }
        while let Some(h) = rest.pop() {
            match self.ctf_analyse_bond(h, identicals) {
                result @ (BondResult::Prune | BondResult::AngleComponent | BondResult::CentreComponent) => {
                    prunes.push(result, self.bonds[h].d_node);
                }
                BondResult::Inconsistent => {
                    for &x in identicals {
                        self.g_nodes[x].number = 0;
                    }
                    let result = self.ctf_simultaneous_failure(freedoms, &construction);
                    self.ctf_restore_sizes(&statuses);
                    return result;
                }
                BondResult::Nothing | BondResult::Solved | BondResult::Simultaneous => {}
            }
        }
        self.ctf_restore_sizes(&statuses);
        1
    }

    /// The internal statuses of the equal sizes go back (slot 29 with the status before the write), from the top of
    /// the stacks of the statuses. O(1).
    fn ctf_restore_sizes(&mut self, statuses: &[(Id<GNode>, i32)]) {
        for &(e, status) in statuses.iter().rev() {
            self.set_g_status(e, status);
        }
    }

    /// The end with the result −1 (`LABEL_112`, 0x4f2f89): `DCM2_dimension_data::reset_given(x)` (0x384c80) for the
    /// two geometries x of each bond of the construction, the own node (h +8 +24) first, then the other node (the pair
    /// h +64). A geometry with a type bit of 0xA703800 (+28) has no reset. The construction is the bonds
    /// `construction` from the top: two for f 2 (b1 and b2), three for f 3 (b1, b2, and b3). With no bond in the
    /// construction (each other f) the result is −1. O(1).
    fn ctf_simultaneous_failure(&mut self, freedoms: i32, construction: &[Id<Bond>]) -> i32 {
        if matches!(freedoms, 2 | 3) {
            for &h in construction {
                let d = self.bonds[h].d_node;
                for x in [self.bonds[h].g_node, self.other_node(h)] {
                    if self.geometry(x).type_bit & 0xA70_3800 == 0 {
                        self.reset_given(d, x);
                    }
                }
            }
        }
        SIMULTANEOUS_STOP
    }

    /// `DCM2_dimension_data::reset_given(x)` (0x384c80) of the data of `d`: bit 0 of the flag word +36 of the end
    /// (+32, then +40) whose geometry (+16) is the geometry of `x` (`matches_fp`) clears. An end with no help object
    /// is null in the original, and the test goes to the next end. O(1).
    fn reset_given(&mut self, d: Id<DNode>, x: Id<GNode>) {
        let geometry = self.g_nodes[x].geometry;
        for i in 0..2 {
            let data = &self.d_nodes[d].data;
            if data.parameters[i].is_none() && data.vectors[i].is_none() {
                continue;
            }
            let end = self.bonds[self.d_nodes[d].bonds[i]].g_node;
            if !self.matches_fp(self.g_nodes[end].geometry, geometry) {
                continue;
            }
            let data = &mut self.d_nodes[d].data;
            if let Some(end) = data.parameters[i].as_mut() {
                end.mask &= !1;
            } else if let Some(end) = data.vectors[i].as_mut() {
                end.mask &= !1;
            }
            return;
        }
    }

    /// `DCM2_constrained_to_fixed::simple_not_resolvable(h1, h2)` (0x4d8820): `true` if the two bonds of a point
    /// (the own node of `h1`) go to two equivalent points or two equivalent lines. Both d nodes must have the effective
    /// type DISTANCE (slot 155). Two points are equivalent with the same concentric class (`DCM2_g_node::equivalent`)
    /// or within the linear resolution (`geometrically_equivalent` with the position, slot 340). Two lines are
    /// equivalent with the same parallel class or with parallel directions (`DCM2_geometries_parallel(0, A)`). O(1).
    fn ctf_simple_not_resolvable(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let distance = |h: Id<Bond>| self.d_effective_type(self.bonds[h].d_node) == ConstraintKind::DISTANCE;
        if !distance(h1) || !distance(h2) {
            return false;
        }
        let (o1, o2) = (self.other_node(h1), self.other_node(h2));
        if self.geometry(self.bonds[h1].g_node).kind != GeometryKind::POINT {
            return false;
        }
        let (k1, k2) = (self.geometry(o1).kind, self.geometry(o2).kind);
        let view = self.bond_globals().view;
        let (a, b) = (self.bond_geometry(o1), self.bond_geometry(o2));
        match (k1, k2) {
            (GeometryKind::POINT, GeometryKind::POINT) => {
                // `DCM2_geometry::equivalent(o1, 512, o2, 512)` (0x5cab40): L > |p1 − p2|, a NaN gives `false`.
                self.equivalent(o1, o2) || self.bond_globals().linear > (a.value(&view) - b.value(&view)).length()
            }
            (GeometryKind::LINE, GeometryKind::LINE) => {
                let angular = self.bond_globals().angular;
                self.equivalent(o1, o2) || crate::system::failure::rig::geometries_parallel(&a, &b, angular, &view)
            }
            _ => false,
        }
    }

    /// `DCM2_constrained_to_fixed::fix_and_solve_identity(g, stack)` (0x4dab80): the equivalences of `g` after a
    /// solve. `solve_equivalences_matching` with the identity (the component 1), then for a concentric geometry the
    /// CONCENTRIC (2) and for an angular geometry the angle (4), each with `stack`, then for a circle or a fixed radius
    /// circle the equal radii (8), and for an ellipse the two equal ellipse radii (16 and 32). O(n + b).
    pub(super) fn ctf_fix_and_solve_identity(&mut self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        self.ctf_matching_one(g, bond_type::IDENTICAL, Make::Identical, 1, None);
        // `DCM2_g_node::a_concentric_geometry` (0x5913b0): the types 0, 2, 3, 12, and 17.
        if matches!(self.geometry(g).kind.0, 0 | 2 | 3 | 12 | 17) {
            self.ctf_matching_one(g, bond_type::CONCENTRIC, Make::Concentric, 2, Some(stack));
        }
        if self.an_angular_geometry(g) {
            self.ctf_matching_one(g, bond_type::ANGLED, Make::Angled, 4, Some(stack));
        }
        match self.geometry(g).kind.0 {
            2 | 12 => self.ctf_matching_one(g, bond_type::RADII, Make::RadiiEqual, 8, None),
            3 => {
                self.ctf_matching_one(g, bond_type::MAJOR_RADII, Make::MajorRadiiEqual, 16, None);
                self.ctf_matching_one(g, bond_type::MINOR_RADII, Make::MinorRadiiEqual, 32, None);
            }
            _ => {}
        }
    }

    /// `DCM2_constrained_to_fixed::prune_occ_point_case(h1, h2, prune)` (0x4cf400, the part after the point test of
    /// 0x4d8a40): two COINCIDENT bonds to two identical lines (`DCM2_geometry::identical(L, A, false)`) make the d node
    /// of `h1` redundant: it goes onto `prune`, and the result is `true`. O(1).
    fn ctf_prune_occ_point_case(&self, h1: Id<Bond>, h2: Id<Bond>, prune: &mut Vec<Id<DNode>>) -> bool {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let coincident = ConstraintKind::COINCIDENT;
        let (l1, l2) = (self.other_node(h1), self.other_node(h2));
        if self.d_nodes[d1].kind != coincident
            || self.d_nodes[d2].kind != coincident
            || self.geometry(l1).kind != GeometryKind::LINE
            || self.geometry(l2).kind != GeometryKind::LINE
        {
            return false;
        }
        let globals = self.bond_globals();
        let identical = crate::construct::identical::identical(
            &self.bond_geometry(l1),
            &self.bond_geometry(l2),
            globals.linear,
            globals.angular,
            false,
            &globals.view,
        );
        if identical {
            prune.push(d1);
        }
        identical
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The fixed points 1 at (0, 0), 2 at (4, 0), and 3 at (0, 2), and the free circle 4 at (1, 1) with the radius
    /// 0.5, with a COINCIDENT from each point to the circle. The circle through the three points has the centre
    /// (2, 1) and the radius √5. The result is the system, the circle, and the three bonds of the circle.
    fn circle_on_three_points() -> (System<TestApp>, Id<GNode>, Vec<Id<Bond>>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([4.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 2.0]));
        app.shapes.insert(4, Shape::Circle([1.0, 1.0], 0.5));
        for d in [10, 11, 12] {
            app.dimensions.insert(d, (DType::Coincident, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let circle = s.add_g(AppPtr::from_addr(4)).expect("a circle");
        let d_nodes: Vec<Id<DNode>> = [10, 11, 12]
            .iter()
            .zip(points)
            .map(|(&d, p)| s.add_d(AppPtr::from_addr(d), p, circle).expect("a coincident"))
            .collect();
        for p in points {
            s.fix(p);
        }
        s.partition();
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let bonds = d_nodes
            .iter()
            .map(|&d| {
                let [h1, h2] = s.d_nodes[d].bonds;
                if s.bonds[h1].g_node == circle { h1 } else { h2 }
            })
            .collect();
        (s, circle, bonds)
    }

    /// The three bonds of a free circle with three freedoms: `DCM2_variable_circle_set_g_g_g_root` and
    /// `DCM2_variable_circle_set_g_g_g_compute` move the circle through the three fixed points, and each d node is
    /// used.
    #[test]
    fn three_coincident_points_solve_a_circle() {
        let (mut s, circle, mut bonds) = circle_on_three_points();
        assert_eq!(s.g_nodes[circle].freedoms, 3);
        let (mut used, mut prunes, mut solved) = (Vec::new(), Prunes::default(), Vec::new());
        let result = s.ctf_solve_simultaneous_case(circle, &mut bonds, &[circle], &mut used, &mut prunes, &mut solved);
        assert_eq!(result, 1);
        assert_eq!(used.len(), 3);
        assert!(used.iter().all(|&d| s.d_nodes[d].number & 1 != 0));
        let view = s.bond_globals().view;
        let geometry = s.bond_geometry(circle);
        let centre = geometry.value(&view);
        assert!((centre - d3u::geom::Vec2::new(2.0, 1.0)).length() < 1e-9, "{centre:?}");
        assert!((geometry.radius(&view) - d3u::maths::sqrt(5.0)).abs() < 1e-9);
    }
}
