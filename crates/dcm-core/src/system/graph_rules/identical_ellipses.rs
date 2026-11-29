//! `DCM2_imply_identical_ellipses(unknown_list, system_dimension_list, global data)` (0xa36ab0, decompiled line 828
//! of `prune_overconstrained`) and its static `imply_identical_ellipses_one(e, list)` (0xa26a90): an IDENTICAL of two
//! ellipses with one centre and equal radii.
//!
//! The rule returns `false` at once if the ellipse count of the global data (+16) is 0. Each ellipse of the unknown
//! list, from the head, goes to `imply_identical_ellipses_one`, and the rule result is the OR of the results.
//!
//! A part 1 makes an IDENTICAL of an ellipse e and an ellipse f at the other end of a CONCENTRIC bond of e or of the
//! concentric point of e, if the two ellipses are parallel (or not perpendicular and TANGENT), and their major and
//! minor radii are equal. A part 2 reads the bonds that part 1 keeps, with two perpendicular lines through the
//! concentric point. The two parts make the IDENTICAL with `make_constraint` (0x5f12d0, [`System::make_identical`]).

use dcm_frustum::app::Application;

use super::{CircleLoopStep, IdenticalCircleLoop};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::nodes::{Bond, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The internal status 2 of a node (`DCM2_s_node::status`): the rule returns 0 at a partner with it.
const STATUS_2: i32 = 2;

/// The dimension type 10 (`MAJOR_RADIUS`) of `equal_internal_freedom`.
const MAJOR_RADIUS: i32 = 10;

/// The dimension type 11 (`MINOR_RADIUS`) of `equal_internal_freedom`.
const MINOR_RADIUS: i32 = 11;

/// The components 2 and 4 of `DCM2_constraint_loop::add_path` in part 1: the major and the minor radius.
const MAJOR: GComp = GComp(2);
/// The component 4 of `add_path`: the minor radius.
const MINOR: GComp = GComp(4);
/// The component 519 of `add_path` for the two ends of a TANGENT.
const TANGENT_PATH: GComp = GComp(519);

/// The two stacks of part 1 that part 2 reads.
struct PartOne {
    /// The result of part 1: `allowed_implication` (1) after a make, else 0
    acted: bool,
    /// The stack `src` of the bonds that part 1 keeps, in the push order. Part 2 reads it from the top.
    kept: Vec<Id<Bond>>,
}

impl<F: Application> System<F> {
    /// `DCM2_imply_identical_ellipses(unknown_list, system_dimension_list, global data)` (0xa36ab0). The result is
    /// `true` if a call of `imply_identical_ellipses_one` gives 1. O(n·b²) for n ellipses and b bonds of each one.
    ///
    /// The walk of the unknown list reads the head again after each call. A make does not change the unknown list,
    /// thus the port reads the list one time.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_identical_ellipses_one`].
    pub(crate) fn imply_identical_ellipses(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.ellipses == 0 {
            return false;
        }
        let nodes = crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut acted = false;
        for e in nodes {
            if self.geometry(e).kind == GeometryKind::ELLIPSE {
                acted |= self.imply_identical_ellipses_one(p, e);
            }
        }
        acted
    }

    /// The static `imply_identical_ellipses_one(e, list)` (0xa26a90) of the ellipse `e`. The result is `true` if the
    /// function makes an IDENTICAL and no partner has the status 2. O(b²) for b bonds of `e` and of its concentric
    /// point, plus the makes.
    ///
    /// 1. The ellipse count of the global data of `e` (g node +56, +16) is 1 or less, or `e` has the status 2: the
    ///    result is `false`.
    /// 2. `concentric_point(e, false)` (0x5ffc30) gives C. `store_all_active(C, CONCENTRIC)` (if C exists), then
    ///    `store_all_active(e, CONCENTRIC)` put the bonds on a stack. An empty stack gives `false`.
    /// 3. Part 1 ([`Self::identical_ellipses_part_one`]) reads the stack from the top.
    /// 4. Part 2 ([`Self::identical_ellipses_part_two`]) runs if part 1 keeps a bond and C exists.
    ///
    /// # Panics
    ///
    /// As the parts.
    fn imply_identical_ellipses_one(&mut self, p: Id<Partition>, e: Id<GNode>) -> bool {
        let q = self.partition_of(e);
        if self.partitions[q].global_data.ellipses <= 1 || self.s_status(e) == STATUS_2 {
            return false;
        }
        let centre = self.concentric_point(e, false);
        let mut stack = Vec::new();
        if let Some(c) = centre {
            self.store_active_bonds_of_kind(c, ConstraintKind::CONCENTRIC, None, &mut stack);
        }
        self.store_active_bonds_of_kind(e, ConstraintKind::CONCENTRIC, None, &mut stack);
        if stack.is_empty() {
            return false;
        }
        let Some(one) = self.identical_ellipses_part_one(p, e, &stack) else {
            return false;
        };
        let mut acted = one.acted;
        if let Some(c) = centre
            && !one.kept.is_empty()
        {
            acted |= self.identical_ellipses_part_two(p, e, c, &one.kept);
        }
        acted
    }

    /// Part 1 of `imply_identical_ellipses_one` (0xa26a90, decompiled lines 144 to 290) for the ellipse `e` and the
    /// stack of CONCENTRIC bonds `stack` (in the push order). The result is `None` if a partner has the status 2 (the
    /// function returns 0 at once, also after a make). O(b²) for b bonds, plus the makes.
    ///
    /// For each bond h from the top, with the partner f (the other end of h):
    ///
    /// 1. f with the status 2 gives `None`.
    /// 2. f is an ellipse, its identity class (+144) is 0 or less or not the class of `e`, and
    ///    `allowed_implication(e, f)` (0x5e6f50).
    /// 3. `parallel(f, e)` (0x48d0b0), or not `perpendicular(f, e)` (0x48d0d0) and `tangent_to(e, f, &T, null)`
    ///    (0x5f2d20) with the TANGENT bond T.
    /// 4. The radii are equal: with `use_type_classes`, `equal_internal_freedom(e, MAJOR_RADIUS, f)` and
    ///    `equal_internal_freedom(e, MINOR_RADIUS, f)` (0x6607f0). Else `equal_major_radius(e, f)` (0x48d2a0: the same
    ///    type and the class +156) and `equal_minor_radius(e, f)` (0x48d2d0: the class +160).
    /// 5. With equal radii: the IDENTICAL of `e` and f ([`Self::make_identical_ellipses`]) with the loop steps
    ///    `add_path(e, f, 2)`, `add_path(e, f, 4)`, `add_path(e, f, 512)`, `add_path(e, f, 1)` if `parallel(e, f)`,
    ///    and for T: `add(D of T)`, `add_path(e, end of T, 519)`, and `add_path(f, other end of T, 519)`.
    /// 6. Else h goes on the stack `src` for part 2.
    ///
    /// # Panics
    ///
    /// For types tables of the active tt that are not complete (with `use_type_classes`), and as
    /// [`Self::make_identical_ellipses`].
    fn identical_ellipses_part_one(&mut self, p: Id<Partition>, e: Id<GNode>, stack: &[Id<Bond>]) -> Option<PartOne> {
        let mut one = PartOne {
            acted: false,
            kept: Vec::new(),
        };
        for &h in stack.iter().rev() {
            let f = self.other_node(h);
            if self.s_status(f) == STATUS_2 {
                return None;
            }
            if self.geometry(f).kind != GeometryKind::ELLIPSE {
                continue;
            }
            let class = self.g_nodes[f].identity_class;
            if class > 0 && class == self.g_nodes[e].identity_class {
                continue;
            }
            if !self.allowed_implication(e, f) {
                continue;
            }
            let mut tangent = None;
            let aligned = self.g_parallel(f, e) || {
                if self.perpendicular(f, e) {
                    false
                } else {
                    tangent = self.ellipse_tangent_bond(e, f);
                    tangent.is_some()
                }
            };
            if !aligned {
                continue;
            }
            if !self.equal_ellipse_radii(p, e, f) {
                one.kept.push(h);
                continue;
            }
            let mut steps = vec![
                CircleLoopStep::Path(e, f, MAJOR),
                CircleLoopStep::Path(e, f, MINOR),
                CircleLoopStep::Path(e, f, GComp::POSITION),
            ];
            if self.g_parallel(e, f) {
                steps.push(CircleLoopStep::Path(e, f, GComp::DIRECTION));
            }
            if let Some(t) = tangent {
                steps.push(CircleLoopStep::Add(self.bonds[t].d_node));
                steps.push(CircleLoopStep::Path(e, self.bonds[t].g_node, TANGENT_PATH));
                steps.push(CircleLoopStep::Path(f, self.other_node(t), TANGENT_PATH));
            }
            self.make_identical_ellipses(p, e, f, e, steps);
            one.acted = true;
        }
        Some(one)
    }

    /// The radius test of part 1 (step 4 of [`Self::identical_ellipses_part_one`]). O(1).
    ///
    /// # Panics
    ///
    /// With `use_type_classes`, for types tables of the active tt that are not complete: task B.4.
    fn equal_ellipse_radii(&self, p: Id<Partition>, e: Id<GNode>, f: Id<GNode>) -> bool {
        if self.use_type_classes() {
            let tt = self.active_tt(p);
            let complete = self
                .type_classes
                .tables
                .iter()
                .all(|(&(_, t), tables)| t != tt || tables.unported.is_none());
            assert!(
                complete,
                "equal_internal_freedom (0x6607f0) of DCM2_imply_identical_ellipses (0xa36ab0) with types tables that \
                 are not complete comes with task B.4"
            );
            return self.equal_internal_freedom(e, MAJOR_RADIUS, f, tt)
                && self.equal_internal_freedom(e, MINOR_RADIUS, f, tt);
        }
        let major = self.geometry(e).kind == self.geometry(f).kind && {
            let c = self.g_nodes[e].classes[2];
            c != 0 && self.g_nodes[f].classes[2] == c
        };
        major && {
            let c = self.g_nodes[e].classes[3];
            c != 0 && self.g_nodes[f].classes[3] == c
        }
    }

    /// `DCM2_g_node::tangent_to(g, &h, null)` (0x5f2d20) of `a`: the first active TANGENT bond of `a`
    /// (`store_all_active(7)`) from the top of the stack that goes to a node with an identity class (+144) more than
    /// 0 that is the class of `g`, or `None`. O(b) in the bonds of `a` and its identicals.
    ///
    /// TODO(task B.4): the module `zero_diamonds` has the same private `tangent_bond`. Keep one of the two.
    fn ellipse_tangent_bond(&self, a: Id<GNode>, g: Id<GNode>) -> Option<Id<Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a, ConstraintKind::TANGENT, None, &mut bonds);
        let class = self.g_nodes[g].identity_class;
        bonds.into_iter().rev().find(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0 && other == class
        })
    }

    /// Part 2 of `imply_identical_ellipses_one` (0xa26a90, decompiled lines 291 to 383) for the ellipse `e`, its
    /// concentric point `c`, and the bonds `kept` of part 1 (in the push order). The result is `true` if the part
    /// makes an IDENTICAL. O(k²·n) for k COINCIDENT bonds of `c` and n kept bonds.
    ///
    /// `store_all_active(c, COINCIDENT)` puts the bonds on a stack. With more than one bond, for each pair of bonds
    /// (k1, k2) with k1 nearer to the top, and the partners L1 and L2:
    ///
    /// 1. L1 is a line, and `parallel(L1, e)` or `perpendicular(L1, e)`. `common_coincident_point(L1, e, c)`
    ///    (0x606a80) gives P1.
    /// 2. L2 is a line, `perpendicular(L2, L1)`, and `common_coincident_point(L2, e, c)` gives P2.
    /// 3. For each kept bond h from the top, with the partner f: `allowed_implication(e, f)`, `coincident_to(f, P1)`
    ///    and `coincident_to(f, P2)` (0x5f2150), the identity class of f is 0 or less or not the class of `e`, and
    ///    not `perpendicular(f, e)`.
    /// 4. The IDENTICAL of f and `e` (in this order) with the loop steps `add_path(e, f, 512)`, `add_path(e, f, 1)`
    ///    if `parallel(e, f)`, `add_path(e, L1, 1)`, `add(D of k1)`, `add(D of k2)`, `add_path(L1, L2, 1)`, and
    ///    `add(D of h)`.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical_ellipses`].
    fn identical_ellipses_part_two(&mut self, p: Id<Partition>, e: Id<GNode>, c: Id<GNode>, kept: &[Id<Bond>]) -> bool {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(c, ConstraintKind::COINCIDENT, None, &mut stack);
        stack.reverse();
        let mut acted = false;
        for (i, &k1) in stack.iter().enumerate() {
            let l1 = self.other_node(k1);
            if self.geometry(l1).kind != GeometryKind::LINE || !(self.g_parallel(l1, e) || self.perpendicular(l1, e)) {
                continue;
            }
            let Some(p1) = self.common_coincident_point_except(l1, e, c) else {
                continue;
            };
            for &k2 in &stack[i + 1..] {
                let l2 = self.other_node(k2);
                if self.geometry(l2).kind != GeometryKind::LINE || !self.perpendicular(l2, l1) {
                    continue;
                }
                let Some(p2) = self.common_coincident_point_except(l2, e, c) else {
                    continue;
                };
                for &h in kept.iter().rev() {
                    let f = self.other_node(h);
                    if !self.allowed_implication(e, f) || !self.coincident_to(f, p1) || !self.coincident_to(f, p2) {
                        continue;
                    }
                    let class = self.g_nodes[f].identity_class;
                    if (class > 0 && class == self.g_nodes[e].identity_class) || self.perpendicular(f, e) {
                        continue;
                    }
                    let mut steps = vec![CircleLoopStep::Path(e, f, GComp::POSITION)];
                    if self.g_parallel(e, f) {
                        steps.push(CircleLoopStep::Path(e, f, GComp::DIRECTION));
                    }
                    steps.extend([
                        CircleLoopStep::Path(e, l1, GComp::DIRECTION),
                        CircleLoopStep::Add(self.bonds[k1].d_node),
                        CircleLoopStep::Add(self.bonds[k2].d_node),
                        CircleLoopStep::Path(l1, l2, GComp::DIRECTION),
                        CircleLoopStep::Add(self.bonds[h].d_node),
                    ]);
                    self.make_identical_ellipses(p, f, e, e, steps);
                    acted = true;
                }
            }
        }
        acted
    }

    /// `DCM2_g_node_util::common_coincident_point(a1, a2, a3, null, null)` (0x606a80): the first point at the other
    /// end of a COINCIDENT bond of `a1` from the top, whose identity class is 0 or less or not the class of `a3`, that
    /// is coincident to `a2` ([`Self::coincident_to`]). `None` if `a2` has no active COINCIDENT bond. O(b²).
    fn common_coincident_point_except(&self, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>) -> Option<Id<GNode>> {
        let mut of_a2 = Vec::new();
        self.store_active_bonds_of_kind(a2, ConstraintKind::COINCIDENT, None, &mut of_a2);
        if of_a2.is_empty() {
            return None;
        }
        let mut of_a1 = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut of_a1);
        let excluded = self.g_nodes[a3].identity_class;
        of_a1.into_iter().rev().map(|h| self.other_node(h)).find(|&x| {
            let class = self.g_nodes[x].identity_class;
            self.geometry(x).kind == GeometryKind::POINT
                && !(class > 0 && class == excluded)
                && self.coincident_to(a2, x)
        })
    }

    /// The make of an IDENTICAL of the two parts: `collect_constraint_loops(2)` (0x316130) of the partition of
    /// `system` (slot 224 of `e`), then `make_constraint(g1, IDENTICAL, g2, D, null, null, NOT_SPECIFIED, false,
    /// true)` (0x5f12d0, [`Self::make_identical`]) with the system dimension list D of `p`. With the loop: the steps,
    /// `add_implied` (0x317e60), and `loop_complete` (0x316910). The loop goes into
    /// [`crate::system::plan::PlanState::identical_ellipse_loops`]. O(n + b) for the make.
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`]: two ellipses come with task B.4.
    fn make_identical_ellipses(
        &mut self,
        p: Id<Partition>,
        g1: Id<GNode>,
        g2: Id<GNode>,
        system: Id<GNode>,
        steps: Vec<CircleLoopStep>,
    ) {
        let looped = self
            .collect_constraint_loops(self.partition_of(system), 2)
            .then(|| self.add_path_steps(steps));
        let list = self.partitions[p].system_dimensions;
        let implied = self.make_identical(p, g1, g2, list);
        if let Some(steps) = looped {
            let record = IdenticalCircleLoop { steps, implied };
            self.partitions[p].plan.identical_ellipse_loops.push(record);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The ellipses 1 and 2 and the points 3 and 4 after `initialise_nodes`, with the CONCENTRIC d nodes `dims` (the
    /// indices of the two ends). Each node gets its own identity class, and the two ellipses get the parallel class
    /// 1 and the radius classes 5 and 6. Return the system and the g nodes.
    fn model(dims: &[(usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.shapes.insert(4, Shape::Point([0.0, 0.0]));
        for a in (10..).take(dims.len()) {
            app.dimensions.insert(a, (DType::Concentric, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for (a, &(i, j)) in (10..).zip(dims) {
            s.add_d(AppPtr::from_addr(a), g[i], g[j]).expect("a concentric");
        }
        let main = s.main;
        s.initialise_nodes(main, false);
        // Without option 1038100 and with option 10510 at 0, the radius test reads the classes +156 and +160, not the
        // type classes.
        for key in [crate::options::keys::X2D_BEHAVIOUR, 10_510] {
            let _ = s.globals.options.set_key(key, 0, || false);
        }
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        for &e in &g[..2] {
            s.g_nodes[e].classes = [1, 0, 5, 6];
        }
        (s, g)
    }

    /// Two ellipses with their own concentric points: the bonds go only to the points and to the ellipse itself (with
    /// its own identity class), thus the rule makes nothing. One ellipse in the count returns at once.
    #[test]
    fn two_ellipses_with_two_centres_give_no_identical() {
        let (mut s, _) = model(&[(2, 0), (3, 1)]);
        let main = s.main;
        let count = s.d_nodes.len();
        assert_eq!(s.partitions[main].global_data.ellipses, 2);
        assert!(!s.imply_identical_ellipses(main));
        s.partitions[main].global_data.ellipses = 0;
        assert!(!s.imply_identical_ellipses(main));
        assert_eq!(s.d_nodes.len(), count);
        assert!(s.partitions[main].plan.identical_ellipse_loops.is_empty());
    }

    /// Two ellipses with one concentric point, with equal radius classes and one parallel class: part 1 makes the
    /// IDENTICAL. The make of the d node of two ellipses stops at the root `DCM2_r_ellipse_ellipse` with its name.
    #[test]
    #[should_panic(expected = "DCM2_r_ellipse_ellipse (0x44e630) comes with task B.3")]
    fn two_parallel_ellipses_with_one_centre_and_equal_radii_get_an_identical() {
        let (mut s, _) = model(&[(2, 0), (2, 1)]);
        let main = s.main;
        assert!(!s.use_type_classes());
        let _ = s.imply_identical_ellipses(main);
    }

    /// The same model with different minor radius classes: part 1 keeps the bonds, and part 2 finds no line through
    /// the point. Without the parallel class and with no TANGENT, part 1 skips the bonds.
    #[test]
    fn ellipses_with_different_radii_or_no_alignment_give_no_identical() {
        let (mut s, g) = model(&[(2, 0), (2, 1)]);
        let main = s.main;
        s.g_nodes[g[1]].classes[3] = 7;
        let count = s.d_nodes.len();
        assert!(!s.imply_identical_ellipses(main));
        s.g_nodes[g[1]].classes = [0, 0, 5, 6];
        assert!(!s.imply_identical_ellipses(main));
        assert_eq!(s.d_nodes.len(), count);
    }

    /// With option 1038100 (the default), the radius test is `equal_internal_freedom`: the two ellipses have no equal
    /// internal freedom nodes, thus part 1 keeps the bonds and makes nothing.
    #[test]
    fn the_type_classes_give_the_radius_test_of_option_1038100() {
        let (mut s, _) = model(&[(2, 0), (2, 1)]);
        let main = s.main;
        let _ = s
            .globals
            .options
            .set_key(crate::options::keys::X2D_BEHAVIOUR, 1, || false);
        assert!(s.use_type_classes());
        let count = s.d_nodes.len();
        assert!(!s.imply_identical_ellipses(main));
        assert_eq!(s.d_nodes.len(), count);
    }
}
