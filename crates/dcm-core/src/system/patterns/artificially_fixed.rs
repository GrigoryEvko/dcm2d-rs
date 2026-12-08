//! The artificially fixed nodes of the 2D pattern nodes: `DCM2_artificially_fixed::do_fix` (0xb43ef0), `fix_g_nodes`
//! (0xb42a30), `unfix_and_resolve` (0xb41720), and `is_this_AF` (0xb41a50).
//!
//! Each partition (`DCM2_idimension_system`) has the object at +3216. Its stack of g nodes (+1024) is
//! [`crate::system::plan::PlanState::artificially_fixed`], and its stack of p nodes (+2080) is
//! [`crate::system::plan::PlanState::artificially_fixed_p_nodes`] (refer to `System::fix_p_nodes`).
//!
//! Measured with `gdb` in `x2_comsol_pattern` (the numbers cN are geometry creation numbers, and the abort count n is
//! the count of the `abort_dcm` callbacks from the start of the run):
//!
//! - Step 801: `do_fix` at n = 2601 in the mode 1. `resolved_list` has the 2D pattern node c31 with the references c28
//!   and c29 (free lines, depth −1, graph depth +448 −1, +456 −1.0, heap key 0.0) and null nodes +544 and +552. The
//!   two references come from `angle_to_fixed`, thus each one gets a new internal point (c48 and c49) with the
//!   identity classes 36 and 37 (+2508 was 35), a COINCIDENT to the reference (the d creation numbers 147 and 148, the
//!   flag word 0, slot 210 runs), and the fix with the reason 2 (bit 27 of +488 is set). The stack is c48, then c49
//!   from the top. The result is 1.
//! - `jiggle_stack` gives c48 the factor 0.1 and c49 the factor 0.2. The transform of c48 has the bits (offset 1,
//!   offset 2, c, s, tx, ty) 0x3f4685eba4a98edc, 0x3f42458e55fc07d3, 0x3fefffffff0aa448, 0x3f0f53ece1b4e80d,
//!   0x3f3cd6d19b06aed4, and 0x3f52edd05682f822.
//! - `unfix_and_resolve(true)` at n = 2655: c48 (status 1, `unresolved_list` not empty) goes free and to the head of
//!   `unknown_list`, then `resolve_more(false)`. At n = 2672 the same for c49, then `resolve_more(true)`. The two
//!   nodes leave the stack, which is empty at n = 2679.
//! - The same occurs at n = 3544, 5176, 7240, 10390, and 12480, each time with new internal points. Each other call
//!   of `fix_g_nodes` in the run gives 0.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{move_to_list, nodes_of};
use crate::system::jiggle::PerturbationGenerator;
use crate::system::nodes::{FixedState, GNode};
use crate::system::patterns::pattern_2d::Pattern2dData;
use crate::system::{Partition, System};

/// The reason 2 of `DCM2_g_node::set_fixed_state`: an artificial fix
const ARTIFICIAL: u32 = 2;

/// The status 11 of `DCM2_s_node::status`: resolved
const RESOLVED: i32 = 11;

/// The bit 0 of the d node flag word +296: an identity
const D_IDENTITY: u32 = 1;

/// The number of factors of `jiggle_stack`: the factor goes 0.1, 0.2, ..., 1.0, then 0.1 again
const JIGGLE_FACTORS: usize = 10;

/// The step of the factor of `jiggle_stack` (the double at 0xb883f0)
const JIGGLE_STEP: f64 = 0.1;

impl<F: Application> System<F> {
    /// `DCM2_artificially_fixed::do_fix()` (0xb43ef0) of the partition `p`: [`Self::fix_g_nodes`], then
    /// `fix_p_nodes` (0xb41320, [`Self::fix_p_nodes`]). The result of `fix_p_nodes` comes first if it is `true` (the
    /// `cmovnz` at 0xb43f0c). O(n + b), as the two functions.
    ///
    /// # Panics
    ///
    /// Where [`Self::fix_g_nodes`] and [`Self::fix_p_nodes`] panic.
    pub fn do_fix(&mut self, p: Id<Partition>) -> bool {
        let fixed = self.fix_g_nodes(p);
        self.fix_p_nodes(p) || fixed
    }

    /// `DCM2_artificially_fixed::fix_g_nodes()` (0xb42a30) of the partition `p`. The result is `true` if the function
    /// fixed a node. O(n + b) in the nodes of `resolved_list` and the bonds of the walk of `angle_to_fixed`.
    ///
    /// 1. The stack of the object becomes empty. An empty `resolved_list` gives `false`.
    /// 2. The first walk of `resolved_list` from the head: each reference (+528, then +536) of a 2D pattern node (slot
    ///    136) that is not fixed, not dragged directly, and has an angle to a fixed node (`angle_to_fixed`) gets the
    ///    first flag, with its identicals (`set_flag_on_identicals`, 0x5efc50, `flag_active_identicals` of the module
    ///    `chain`).
    /// 3. The second walk: each reference that is not fixed, not dragged directly, and has no second flag gets the
    ///    fix. With the first flag, it is `fix_by_internal_point` (a new fixed point with a COINCIDENT to the
    ///    reference). The reference gets the second flag, and the
    ///    fixed node goes on a local stack. Then the nodes +544 and +552 get the same fix if they are not null and
    ///    have no inequality r node.
    /// 4. The local stack goes on the stack of the object. Each node then has `my_set` null in the port, thus the
    ///    sets do not change. Then [`Self::jiggle_stack`].
    ///
    /// In a localising solving mode (`solving_mode_localising`), the second walk first takes the masters of each 2D
    /// pattern node ([`Self::pattern_2d_masters`], `get_all_masters`, 0x7aad60), from the top of their stack: a
    /// master that is not fixed (+140), not dragged directly, and has no second flag gets `set_fixed_state(FIXED,
    /// 2)` (no internal point), the second flag, and goes on a second local stack. That mode does not fix the nodes
    /// +544 and +552. At the end, the second local stack goes on the stack of the object after the references
    /// (decompiled lines 258 thru 335 and 616 thru 652). Thus the stack from the top is the masters in the sequence
    /// of their fix, then the references in the sequence of their fix.
    ///
    /// # Panics
    ///
    /// For the paths that no scenario measured: a reference that is dragged directly, a reference with no angle to a
    /// fixed node (its own fix), the nodes +544 and +552, and a master in a set (`update_contains_fixed`).
    pub fn fix_g_nodes(&mut self, p: Id<Partition>) -> bool {
        self.partitions[p].plan.artificially_fixed.clear();
        let resolved = self.partitions[p].resolved;
        let localising = self.solving_mode_localising(p);
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, resolved);
        if nodes.is_empty() {
            return false;
        }
        let patterns: Vec<(Id<GNode>, Pattern2dData)> = nodes
            .iter()
            .filter_map(|&g| self.g_nodes[g].pattern_2d.as_deref().map(|data| (g, *data)))
            .collect();
        let mut angle = HashSet::new();
        for (_, data) in &patterns {
            for r in data.references {
                if self.free_reference(r) && !angle.contains(&r) && self.angle_to_fixed(r).is_some() {
                    self.flag_active_identicals(r, &mut angle);
                }
            }
        }
        let mut done = HashSet::new();
        let mut fixed = Vec::new();
        let mut masters = Vec::new();
        for &(g, data) in &patterns {
            if localising {
                for m in self.pattern_2d_masters(g).into_iter().rev() {
                    if self.g_nodes[m].fixed == FixedState::FIXED
                        || self.being_dragged_directly(m, false)
                        || done.contains(&m)
                    {
                        continue;
                    }
                    self.set_fixed_state(m, FixedState::FIXED, ARTIFICIAL);
                    masters.push(m);
                    done.insert(m);
                }
            }
            for r in data.references {
                if !self.free_reference(r) || done.contains(&r) {
                    continue;
                }
                assert!(
                    angle.contains(&r),
                    "the fix of a reference of a 2D pattern with no angle to a fixed node in fix_g_nodes (0xb42a30) \
                     comes with task K.3"
                );
                fixed.push(self.fix_by_internal_point(p, r));
                done.insert(r);
            }
            assert!(
                localising || data.intermediates == [None, None],
                "the fix of the nodes +544 and +552 of a 2D pattern in fix_g_nodes (0xb42a30) comes with task K.3"
            );
        }
        assert!(
            masters.iter().all(|&m| self.my_set(m).is_none()),
            "update_contains_fixed of the set of a master of a 2D pattern in fix_g_nodes (0xb42a30) comes with task K.3"
        );
        masters.extend(fixed);
        let fixed = masters;
        self.jiggle_stack(&fixed);
        let result = !fixed.is_empty();
        self.partitions[p].plan.artificially_fixed = fixed;
        result
    }

    /// `DCM2_patt2d_g_node::get_all_masters(stack)` (0x7aad60) of the 2D pattern node `g`, in the sequence of the
    /// pushes. O(b) in the bonds of `g`.
    ///
    /// Each bond of the list +168 of `g` from the head, also a passive bond: if its d node is a star d node of a 2D
    /// pattern star (slot 215), `gact_node` of the star (the g node of the first bond of the first star d node) goes
    /// on the stack, if it has no flag of the walk.
    #[must_use]
    pub fn pattern_2d_masters(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut masters = Vec::new();
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let Some(star) = self.pattern_2d_star_of_d(self.bonds[h].d_node) else {
                continue;
            };
            let master = self.gact_node(star);
            if !masters.contains(&master) {
                masters.push(master);
            }
        }
        masters
    }

    /// The test of the two walks of `fix_g_nodes` (0xb42a30) for a reference `r`: it is not fixed (+140 is not 0).
    /// O(1).
    ///
    /// # Panics
    ///
    /// For a reference that is not fixed and is dragged directly (`being_dragged_directly(false)`): the walks skip it,
    /// which no scenario measured (task K.3).
    fn free_reference(&self, r: Id<GNode>) -> bool {
        if self.g_nodes[r].fixed == FixedState::FIXED {
            return false;
        }
        assert!(
            !self.being_dragged_directly(r, false),
            "a dragged reference of a 2D pattern in fix_g_nodes (0xb42a30) comes with task K.3"
        );
        true
    }

    /// The fix of the reference `r` with the first flag in `fix_g_nodes` (0xb42a30, the decompiled lines 351 thru 374
    /// and 476 thru 498). The result is the new point. O(b) in the bonds of the point, plus the type classes.
    ///
    /// 1. `DCM2_new_internal_point(r, depth of r, unknown_list)` ([`Self::new_internal_point`]): the point at the
    ///    head of `unknown_list`.
    /// 2. The point gets the identity class +2508 + 1 (+144) and the heap key of `r` (+264). `set_graph_depth` gives
    ///    the point the graph depth +448 of `r`, and +456 gets the double of `r`. The port keeps neither +448 nor +456:
    ///    they are −1 and −1.0 in each node of the port (measured for the references), and `add_depth` (0x35c020)
    ///    acts only for a graph depth more than 0.
    /// 3. `make_constraint(COINCIDENT, r, system_dimension_list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0)
    ///    on the point: the d node at the head of `system_dimension_list`, slot 210 of its initialise
    ///    ([`Self::update_type_classes_of_new_d`]). A point and a line have different classes, thus the d node has no
    ///    identity bit, and `prune_identity_class` does not run.
    /// 4. `set_fixed_state(FIXED, 2)`, which also sets bit 27 of +488.
    ///
    /// # Panics
    ///
    /// For a COINCIDENT with the identity bit (a reference that is a point): `prune_identity_class` comes with task
    /// K.3.
    fn fix_by_internal_point(&mut self, p: Id<Partition>, r: Id<GNode>) -> Id<GNode> {
        let unknown = self.partitions[p].unknown;
        let point = self.new_internal_point(r, self.g_nodes[r].depth, unknown);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        self.g_nodes[point].identity_class = plan.identity_count;
        self.g_nodes[point].heap_key = self.g_nodes[r].heap_key;
        let list = self.partitions[p].system_dimensions;
        let d = self.make_unpruned_constraint(point, r, ConstraintKind::COINCIDENT, list);
        self.update_type_classes_of_new_d(p, d);
        assert!(
            self.d_nodes[d].flags & D_IDENTITY == 0,
            "prune_identity_class of the COINCIDENT of an internal point of fix_g_nodes (0xb42a30) comes with task K.3"
        );
        self.set_fixed_state(point, FixedState::FIXED, ARTIFICIAL);
        point
    }

    /// `DCM2_g_node_util::jiggle_stack(stack, false)` (0x608740) on the stack of the object, from the top. O(n).
    ///
    /// For the node k (from 0), a `DCM2_perturbation_generator(mg, g2)` (0xb29fe0, the size 1.0 with the translation
    /// and the rotation) makes `make_transform4(geometry, ((k mod 10) + 1)·0.1)`. The two offsets go into the
    /// transform (`DCM2_transform_2d::then_offset_1` and `then_offset_2`, which add them for the identity scale). Then
    /// slot 236 (`transform_geometry(T, false)`) of the node.
    ///
    /// # Panics
    ///
    /// For a transform with a scale (task B.5).
    pub fn jiggle_stack(&mut self, stack: &[Id<GNode>]) {
        for (k, &g) in stack.iter().enumerate() {
            let step = u32::try_from(k % JIGGLE_FACTORS + 1).expect("a factor of 1 thru 10");
            let generator = PerturbationGenerator::with_size(&self.globals, 1.0);
            let (mut t, offset_1, offset_2) = generator.make_transform4(f64::from(step) * JIGGLE_STEP);
            assert!(
                t.scale.kind() == 0,
                "the offsets of a scaled transform in jiggle_stack (0x608740) come with task B.5"
            );
            t.offset_1 += offset_1;
            t.offset_2 += offset_2;
            self.transform_geometry(g, &t);
        }
    }

    /// `DCM2_artificially_fixed::unfix_and_resolve(last)` (0xb41720) of the partition `p`. The result is `false` if a
    /// `resolve_more` stops. O(n) in the stack, plus the resolves.
    ///
    /// First the stack of p nodes ([`Self::unfix_artificially_fixed_p_nodes`]): with a p node on it,
    /// `resolve_more(last` and the stack of g nodes is empty`)`. Then each node of the stack of g nodes, from the top,
    /// gets [`Self::release_artificially_fixed`] and then `resolve_more(last` and the node is the last one`)`. A
    /// release while `unresolved_list` (+80) is not empty counts. At the end, the counted nodes leave the top of the
    /// stack.
    ///
    /// # Panics
    ///
    /// For a release with an empty `unresolved_list`: the node stays on the stack for `is_this_AF`, which no scenario
    /// measured (task K.3).
    pub fn unfix_artificially_fixed(&mut self, p: Id<Partition>, last: bool) -> bool {
        let stack = self.partitions[p].plan.artificially_fixed.clone();
        if self.unfix_artificially_fixed_p_nodes(p) && !self.resolve_more(p, last && stack.is_empty()) {
            return false;
        }
        let mut counted = 0;
        for (i, &g) in stack.iter().enumerate() {
            let unresolved = self.partitions[p].unresolved;
            if !self.g_lists[unresolved].is_empty() {
                counted += 1;
            }
            self.release_artificially_fixed(p, g);
            if !self.resolve_more(p, last && i + 1 == stack.len()) {
                return false;
            }
        }
        assert!(
            counted == stack.len(),
            "an artificially fixed node that stays on the stack after unfix_and_resolve (0xb41720) comes with task K.3"
        );
        self.partitions[p].plan.artificially_fixed.drain(..counted);
        true
    }

    /// The release of one node `g` of the stack in `unfix_and_resolve` (0xb41720, the decompiled lines 98 thru 111).
    /// O(1).
    ///
    /// `set_fixed_state(FREE, 0)`, which keeps bit 27 of +488 (measured), then geometry slot 27
    /// (`reset_transform(false)`). If the status of the graph node (`DCM2_g_node::graph_node`: the set of a set
    /// member, or the node) is not 11, slot 20 moves the graph node to the head of `unknown_list`.
    ///
    /// # Panics
    ///
    /// For a member of a set: slot 94 (`unmovable`) of the set, `update_contains_fixed`, and slot 92 come with task
    /// C.1gm.
    pub fn release_artificially_fixed(&mut self, p: Id<Partition>, g: Id<GNode>) {
        self.set_fixed_state(g, FixedState::FREE, 0);
        self.reset_transform(g, false);
        let set = self.my_set(g);
        assert!(
            set.is_none(),
            "the set of an artificially fixed member in DCM2_artificially_fixed::unfix_and_resolve (0xb41720) comes \
             with task C.1gm"
        );
        if self.s_status(g) != RESOLVED {
            let unknown = self.partitions[p].unknown;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        }
    }

    /// `DCM2_artificially_fixed::is_this_AF(g)` (0xb41a50) of the partition `p`: `true` if `g` is on the stack. O(n).
    #[must_use]
    pub fn is_this_af(&self, p: Id<Partition>, g: Id<GNode>) -> bool {
        self.partitions[p].plan.artificially_fixed.contains(&g)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::{move_to_list, nodes_of};
    use crate::system::jiggle::PerturbationGenerator;
    use crate::system::nodes::{FixedState, GNode};
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// The lines 1 and 2 and the points 3 and 4 of `pattern_2d::tests::system`, the fixed line 5 with a PARALLEL to
    /// the line 1 and a PERPENDICULAR to the line 2, and the 2D pattern node of the lines 1 and 2 in `resolved_list`.
    /// Return the system, the partition, and the two references.
    fn resolved_pattern_2d() -> (System<TestApp>, Id<Partition>, [Id<GNode>; 2]) {
        let (mut s, g) = crate::system::patterns::pattern_2d::tests::system();
        s.app.shapes.insert(5, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.dimensions.insert(6, (DType::Parallel, 0.0));
        s.app.dimensions.insert(7, (DType::Perpendicular, 0.0));
        let fixed = s.add_g(AppPtr::from_addr(5)).expect("a line");
        s.add_d(AppPtr::from_addr(6), fixed, g[0]).expect("a PARALLEL");
        s.add_d(AppPtr::from_addr(7), fixed, g[1]).expect("a PERPENDICULAR");
        s.fix(fixed);
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        let p = s.main;
        let resolved = s.partitions[p].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, node, Some(resolved), None);
        (s, p, [g[0], g[1]])
    }

    #[test]
    fn each_reference_with_an_angle_to_a_fixed_line_gets_a_fixed_internal_point_with_a_coincident() {
        let (mut s, p, references) = resolved_pattern_2d();
        let classes = s.partitions[p].plan.identity_count;
        assert!(s.fix_g_nodes(p));
        let stack = s.partitions[p].plan.artificially_fixed.clone();
        assert_eq!(stack.len(), 2);
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        assert_eq!(
            &unknown[..2],
            &[stack[1], stack[0]],
            "each new point goes to the head of unknown_list"
        );
        let dimensions = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        for (i, (&point, r)) in stack.iter().zip(references).enumerate() {
            let geometry = s.geometry(point);
            assert_eq!(geometry.kind, GeometryKind::POINT);
            assert!(geometry.internal);
            assert_eq!(geometry.creation_number, 7 + i32::try_from(i).expect("an index"));
            let node = &s.g_nodes[point];
            assert_eq!(node.fixed, FixedState::FIXED);
            assert_eq!(node.flags & 0x0800_0000, 0x0800_0000, "bit 27 of +488");
            assert_eq!(node.identity_class, classes + 1 + i32::try_from(i).expect("an index"));
            assert!(s.is_this_af(p, point));
            let d = dimensions[1 - i];
            assert_eq!(s.d_nodes[d].kind, ConstraintKind::COINCIDENT);
            let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
            assert_eq!(ends, [point, r], "the point is the first end");
        }
        assert!(
            references.iter().all(|&r| s.g_nodes[r].fixed == FixedState::FREE),
            "the references stay free"
        );
    }

    #[test]
    fn jiggle_stack_gives_the_node_k_the_factor_k_plus_1_tenths() {
        let (mut s, p, _) = resolved_pattern_2d();
        assert!(s.fix_g_nodes(p));
        let stack = s.partitions[p].plan.artificially_fixed.clone();
        let k = s.globals.apply_state.slot();
        for (i, &point) in stack.iter().enumerate() {
            let generator = PerturbationGenerator::with_size(&s.globals, 1.0);
            let (mut t, o1, o2) = generator.make_transform4(f64::from(u8::try_from(i + 1).expect("1 or 2")) * 0.1);
            t.offset_1 += o1;
            t.offset_2 += o2;
            assert_eq!(s.geometry(point).slots.slots[k], t, "the transform of the point {i}");
        }
    }

    #[test]
    fn an_empty_resolved_list_empties_the_stack_and_gives_false() {
        let (mut s, p, _) = resolved_pattern_2d();
        let any = s.partitions[p].unknown;
        let point = nodes_of(&s.g_nodes, &s.g_lists, any)[0];
        s.partitions[p].plan.artificially_fixed.push(point);
        let resolved = s.partitions[p].resolved;
        for g in nodes_of(&s.g_nodes, &s.g_lists, resolved) {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(any), None);
        }
        assert!(!s.fix_g_nodes(p));
        assert!(s.partitions[p].plan.artificially_fixed.is_empty());
    }

    #[test]
    fn fixed_references_give_no_fix() {
        let (mut s, p, references) = resolved_pattern_2d();
        for r in references {
            s.fix(r);
        }
        assert!(!s.fix_g_nodes(p));
        assert!(s.partitions[p].plan.artificially_fixed.is_empty());
    }

    #[test]
    #[should_panic(expected = "the fix of a reference of a 2D pattern with no angle to a fixed node")]
    fn a_reference_with_no_angle_to_a_fixed_node_stops() {
        let (mut s, p, _) = resolved_pattern_2d();
        let line = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)
            .into_iter()
            .find(|&g| s.g_nodes[g].fixed == FixedState::FIXED)
            .expect("the fixed line");
        s.set_fixed_state(line, FixedState::FREE, 0);
        s.fix_g_nodes(p);
    }

    #[test]
    fn the_release_frees_the_node_keeps_bit_27_and_moves_it_to_the_head_of_unknown_list() {
        let (mut s, p, _) = resolved_pattern_2d();
        assert!(s.fix_g_nodes(p));
        let stack = s.partitions[p].plan.artificially_fixed.clone();
        let resolved = s.partitions[p].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, stack[0], Some(resolved), None);
        s.release_artificially_fixed(p, stack[0]);
        let node = &s.g_nodes[stack[0]];
        assert_eq!(node.fixed, FixedState::FREE);
        assert_eq!(node.flags & 0x0800_0000, 0x0800_0000, "bit 27 of +488 stays");
        let k = s.globals.apply_state.slot();
        assert_eq!(
            s.geometry(stack[0]).slots.slots[k],
            crate::model::transform::Transform2d::IDENTITY
        );
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        assert_eq!(unknown[0], stack[0]);
    }

    #[test]
    fn do_fix_gives_the_result_of_fix_g_nodes_with_no_p_node() {
        let (mut s, p, references) = resolved_pattern_2d();
        assert!(s.do_fix(p));
        assert_eq!(s.partitions[p].plan.artificially_fixed.len(), 2);
        let (mut s, p, _) = resolved_pattern_2d();
        for r in references {
            s.fix(r);
        }
        assert!(!s.do_fix(p));
    }

    #[test]
    fn each_release_with_a_node_in_unresolved_list_takes_the_node_off_the_stack() {
        let (mut s, p, _) = resolved_pattern_2d();
        assert!(s.fix_g_nodes(p));
        let stack = s.partitions[p].plan.artificially_fixed.clone();
        let unresolved = s.partitions[p].unresolved;
        let resolved = s.partitions[p].resolved;
        let pattern = nodes_of(&s.g_nodes, &s.g_lists, resolved)[0];
        move_to_list(&mut s.g_nodes, &mut s.g_lists, pattern, Some(unresolved), None);
        assert!(s.unfix_artificially_fixed(p, true));
        assert!(s.partitions[p].plan.artificially_fixed.is_empty());
        assert!(stack.iter().all(|&g| s.g_nodes[g].fixed == FixedState::FREE));
        assert!(stack.iter().all(|&g| !s.is_this_af(p, g)));
    }

    #[test]
    #[should_panic(expected = "an artificially fixed node that stays on the stack after unfix_and_resolve")]
    fn a_release_with_an_empty_unresolved_list_stops() {
        let (mut s, p, _) = resolved_pattern_2d();
        assert!(s.fix_g_nodes(p));
        let stack = s.partitions[p].plan.artificially_fixed.clone();
        s.partitions[p].plan.artificially_fixed.truncate(1);
        let resolved = s.partitions[p].resolved;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, stack[0], Some(resolved), None);
        s.unfix_artificially_fixed(p, true);
    }
}
