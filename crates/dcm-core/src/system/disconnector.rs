//! The disconnector s index of the localised modes: `DCM2_g_node::disconnector_s_index` (0x90ab70, task K.5).
//!
//! In a localised mode (4 or 5), `calculate_s_index` (0x90fa80) asks this function for a better s index of a node
//! whose supports come from two sides of the graph depths: some supports are deeper than the node, and the others
//! are not. The function moves the partners of the shallow supports onto the fixed members of their type classes,
//! and asks the geometry solver for a construction. A failed construction gives the value sin 2.5°.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, GNode};
use super::type_classes::{FcState, TypeClass};
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::TransformSlots;
use crate::numeric::identity::ParallelMode;

/// The kept transforms of `keep_transforms`: each g node, its slots, and its inversion flag word +376.
type KeptTransforms = Vec<(Id<GNode>, TransformSlots, u32)>;

/// The maximum count of the supports of `disconnector_s_index`.
const MAX_SUPPORTS: usize = 3;

/// The value of a disconnected node: sin 2.5° (the double 0x3fa64fba5c0e2b6d of 0x90ab70).
const DISCONNECTED: f64 = 0.043_577_871_373_829_08;

/// The class kind 8193 (0x2001) of the walk of the bond items in `disconnector_s_index`.
const WALKED_KIND: u32 = 8193;

/// The type bits of the geometries whose transform `save_transform` (slot 341 of the g node) keeps (0x58FC7FF).
const SAVED_TRANSFORM_TYPES: u32 = 0x058F_C7FF;

/// The d node types whose `DCM2_d_node::dependent()` (0x795270) gives the g node of the first bond: 15, 24, 55, and
/// 66 (the bits 0, 31, and 42 of 0x40080000001 from the type 24).
const DEPENDENT_TYPES: [i32; 4] = [15, 24, 55, 66];

/// The address of `DCM2_g_node::disconnector_s_index`.
const ADDRESS: u32 = 0x90_ab70;

/// A shallow support with a class of `disconnector_s_index`: the class (v80), the partner g node that moves (v79),
/// and the g node whose geometry it moves onto (v81).
struct Coincide {
    /// The type class of the partner bond of the support
    class: Id<TypeClass>,
    /// The g node of the partner bond (h +64, then +8 and +24)
    moved: Id<GNode>,
    /// The fixed member of the class, or the first member of a class of the kind 8193
    target: Id<GNode>,
}

impl<F: Application> System<F> {
    /// The depth test of `DCM2_g_node::disconnector_s_index(stack, solver, &v)` (0x90ab70) of `g`: the shallow supports
    /// of `stack` in the stack order, or `None` (the result 0). `stack` holds the supports from the top of the stack
    /// of `calculate_s_index`. O(n) in the supports.
    ///
    /// 1. Without the type classes (`use_type_classes`: the manager globals byte +16, option 1038100, or option
    ///    10510 more than 0), the result is `None`.
    /// 2. More than three supports, or no support, give `None`.
    /// 3. With D the depth of `g` (+272): a support whose other end has a depth more than D is deep. A support whose
    ///    other end has a depth less than D, or the depth 1, is shallow. A support with the depth D (not 1) is
    ///    neither, and gives `None`. There must be one deep and one shallow support or more.
    #[must_use]
    pub fn disconnector_shallow_supports(&self, g: Id<GNode>, stack: &[Id<Bond>]) -> Option<Vec<Id<Bond>>> {
        if !self.use_type_classes() || stack.is_empty() || stack.len() > MAX_SUPPORTS {
            return None;
        }
        let depth = self.g_nodes[g].depth;
        let mut deep = 0;
        let mut shallow = Vec::new();
        for &h in stack {
            let d = self.g_nodes[self.other_node(h)].depth;
            if d > depth {
                deep += 1;
            } else if d < depth || d == 1 {
                shallow.push(h);
            }
        }
        if deep == 0 || shallow.is_empty() || deep + shallow.len() != stack.len() {
            return None;
        }
        Some(shallow)
    }

    /// The step 1 of [`Self::disconnector_s_index`]: the targets of the shallow supports, and the count of the
    /// supports whose class counts as fixed. `None` for a support with no type class (the result 0). O(n) in the
    /// supports and the items of the classes.
    fn disconnector_targets(&self, shallow: &[Id<Bond>]) -> Option<(Vec<Coincide>, usize)> {
        let mut coincide = Vec::new();
        let mut fixed = 0;
        for &h in shallow {
            let pair = self.bond_pair(h);
            let moved = self.bonds[pair].g_node;
            let tt = self.active_tt(self.partition_of(moved));
            let class = self.bond_type_class(pair, tt)?;
            let c = self.type_classes.class(class);
            if matches!(c.state, FcState::Defined | FcState::Fixed | FcState::Frozen) {
                fixed += 1;
                if let Some(target) = self.class_fixed_member(class, None) {
                    coincide.push(Coincide { class, moved, target });
                }
                continue;
            }
            if c.kind().0 != WALKED_KIND || self.class_has_free_dependent_item(class) {
                continue;
            }
            // LABEL_20: the original calls `fixed_member` and ignores its result.
            fixed += 1;
            let target = *c
                .members
                .first()
                .expect("a type class of disconnector_s_index (0x90ab70) has a member (+72)");
            coincide.push(Coincide { class, moved, target });
        }
        Some((coincide, fixed))
    }

    /// The result of [`Self::disconnector_s_index`] when it needs no construction: `Some(v)` for a support with no
    /// class, or for no target or three targets with no `compute(T)` (the step 4). `None` if the steps need the
    /// solver. `apply` is the byte +1656 of the solver. The caller then needs no copy of the solver, which a spline
    /// geometry of a bond does not permit. O(n) as [`Self::disconnector_targets`].
    #[must_use]
    pub(crate) fn disconnector_without_solver(
        &self,
        g: Id<GNode>,
        shallow: &[Id<Bond>],
        apply: bool,
    ) -> Option<Option<f64>> {
        let Some((coincide, fixed)) = self.disconnector_targets(shallow) else {
            return Some(None);
        };
        if matches!(coincide.len(), 1 | 2) {
            return None;
        }
        let node = &self.g_nodes[g];
        if shallow.len() == fixed && self.a_variable_circle(g) {
            let code = node.resolvable_type;
            return Some((code == 4 || (code == 6 && node.set_bond_type == 1)).then_some(DISCONNECTED));
        }
        if node.depth == 1 && node.resolvable_type == 4 && apply {
            return None;
        }
        Some(None)
    }

    /// The steps of `DCM2_g_node::disconnector_s_index(stack, solver, &v)` (0x90ab70) after the depth test
    /// ([`Self::disconnector_shallow_supports`]): the new value v, or `None` (the result 0). `stack` holds the
    /// supports of the solver bonds in their order, `owners` the d nodes of the dimension data of the bonds, and
    /// `mapped` the index of the bond that `map_set_resolve_bond` gave copies of its two geometries. O(n) in the
    /// supports and the items of the classes, plus the constructions.
    ///
    /// 1. For each shallow support h: C is the type class of the partner bond (h +64, `DCM2_h_node::type_class`,
    ///    0x61ef70). No class gives `None`. A class with the state 2, 3, or 4 counts as fixed, and its first fixed
    ///    member (`fixed_member`, 0xb33e10) is the target of the partner g node. A different class of the kind 8193
    ///    whose bond items (+104, from the head) have no item with a dependent d node (`DCM2_d_node::dependent`,
    ///    0x795270) and a partner class (item +80) that is not fixed (state 3) also counts as fixed, with its first
    ///    member as the target. The other classes do not count.
    /// 2. With one target: if the type bits of the partner P have a bit of 0x58FC7FF, slot 341 (`save_transform`) of
    ///    P. P moves onto the geometry of its target (`DCM2_g_node::transform_to_coincide(geometry, c, root)`,
    ///    0x591c10, [`Self::make_geometry_equivalent`]) with the kind of C and the root `relative_alignment_root`
    ///    for a directed P. Then with the byte +1656 of the solver, `compute(T)` from the identity. Else the solver
    ///    gets a copy of the geometry of `g` (`set_geometry`) and `compute()`: a failure for a circle that is not
    ///    inverted runs `DCM2_invert_circle` (0x4614b0), and an inversion gives the bonds the roots
    ///    `circle_root(1)` and a second `compute()`. A second failure inverts the circle again. A failure gives
    ///    sin 2.5°. Slot 342 (`restore_transform`) of P follows the step of slot 341.
    /// 3. With two targets: `DCM2_save_transforms` of the two partners, the two moves, then the copy of the geometry
    ///    of `g` and `compute()` as in step 2. A failure gives sin 2.5°.
    /// 4. With no target or three: a variable circle (`a_variable_circle`) whose shallow supports all count as fixed
    ///    gives sin 2.5° for the code +288 4, or the code 6 with +292 1. Else a node of the depth 1 with the code 4
    ///    and the byte +1656 of the solver gives sin 2.5° if `compute(T)` from the identity fails.
    ///
    /// The partition byte +2537 tells that the move transforms are applied; else the original applies the necessary
    /// move transforms before the moves, which only a partition with t nodes has.
    ///
    /// The bonds of the original solver point to the geometries, thus a move changes the construction. A bond that
    /// `map_set_resolve_bond` (0x90f7b0) mapped holds two `DCM2_copy_geometry` objects, which read the cached value
    /// of the original with their own transforms: the move does not change them ([`Self::reload_partners`]).
    ///
    /// # Panics
    ///
    /// For a partition with t nodes, for the components of [`Self::make_geometry_equivalent`] that have no port, and
    /// for the errors of `relative_alignment_root` and `DCM2_save_transforms`.
    pub(crate) fn disconnector_s_index(
        &mut self,
        g: Id<GNode>,
        stack: &[Id<Bond>],
        shallow: &[Id<Bond>],
        owners: &[Id<super::nodes::DNode>],
        mapped: Option<usize>,
        solver: &mut GeometrySolver<'static>,
    ) -> Option<f64> {
        let (mut coincide, fixed) = self.disconnector_targets(shallow)?;
        let p = self.partition_of(g);
        let applied = self.partitions[p].move_transforms_applied;
        match coincide.len() {
            1 => {
                let Coincide { class, moved, target } = coincide.remove(0);
                let saved = (self.geometry(moved).type_bit & SAVED_TRANSFORM_TYPES != 0)
                    .then(|| self.keep_transforms(&[moved]));
                self.necessary_move_transforms(p, applied);
                if moved != target {
                    self.coincide_onto(class, moved, target);
                }
                self.reload_partners(solver, stack, mapped);
                let failed = if solver.apply {
                    let mut t = Transform2d::IDENTITY;
                    let status = self.disconnector_compute(solver, stack, &mut t, g);
                    status == TStatus::Failed
                } else {
                    self.compute_with_inversion(g, stack, owners, solver)
                };
                if let Some(saved) = saved {
                    self.give_back_transforms(&saved);
                }
                failed.then_some(DISCONNECTED)
            }
            2 => {
                let saved = self.keep_transforms(&[coincide[0].moved, coincide[1].moved]);
                self.necessary_move_transforms(p, applied);
                for c in &coincide {
                    if c.moved != c.target {
                        self.coincide_onto(c.class, c.moved, c.target);
                    }
                }
                self.reload_partners(solver, stack, mapped);
                let failed = self.compute_with_inversion(g, stack, owners, solver);
                self.give_back_transforms(&saved);
                failed.then_some(DISCONNECTED)
            }
            _ => {
                let node = &self.g_nodes[g];
                if shallow.len() == fixed && self.a_variable_circle(g) {
                    let code = node.resolvable_type;
                    return (code == 4 || (code == 6 && node.set_bond_type == 1)).then_some(DISCONNECTED);
                }
                if node.depth == 1 && node.resolvable_type == 4 && solver.apply {
                    let mut t = Transform2d::IDENTITY;
                    let status = self.disconnector_compute(solver, stack, &mut t, g);
                    return (status == TStatus::Failed).then_some(DISCONNECTED);
                }
                None
            }
        }
    }

    /// Slot 341 (`save_transform`) of each node of `nodes` (`DCM2_save_transforms`, 0x5f8a10, for two nodes):
    /// `DCM2_g_node_data::save_transform` (0x5de730) keeps the transform of the present state and the inversion, and
    /// slot 342 (`restore_transform`, 0x5df530) writes them back ([`Self::give_back_transforms`]). Between the two,
    /// only the move of `transform_to_coincide` changes the geometries, in the slot of the present state. Thus a copy
    /// of all the slots gives the same result in each apply state. O(n).
    ///
    /// # Panics
    ///
    /// For an offset curve (the types 18 thru 21) with the byte "use best code": the paths of the offset nodes of
    /// `save_trans` (0x5f88f0).
    fn keep_transforms(&self, nodes: &[Id<GNode>]) -> KeptTransforms {
        nodes
            .iter()
            .map(|&g| {
                let geometry = self.geometry(g);
                assert!(
                    !self.globals.use_best_code || !matches!(geometry.kind.0, 18..=21),
                    "the offset nodes of DCM2_save_transforms::save_trans (0x5f88f0) in disconnector_s_index \
                     (0x90ab70) come with task B.5"
                );
                (g, geometry.slots, geometry.inversion_376)
            })
            .collect()
    }

    /// Slot 342 (`restore_transform`) of the nodes of [`Self::keep_transforms`], the last node first. O(n).
    fn give_back_transforms(&mut self, kept: &KeptTransforms) {
        for &(g, slots, inversion) in kept.iter().rev() {
            let geometry = self.geometry_mut(g);
            geometry.slots = slots;
            geometry.inversion_376 = inversion;
        }
    }

    /// The walk of the bond items (+104, from the head) of the class `class` in `disconnector_s_index` (0x90ab70):
    /// `true` if an item has a dependent d node (`DCM2_d_node::dependent`, 0x795270: the d node types 15, 24, 55,
    /// and 66) and a partner item (+80) whose class is not fixed (state 3). O(k) in the items.
    ///
    /// # Panics
    ///
    /// For an item with no partner item: the original reads +80 with no test.
    fn class_has_free_dependent_item(&self, class: Id<TypeClass>) -> bool {
        self.type_classes.class(class).items.iter().any(|&t| {
            let item = &self.type_classes.items[t];
            let d = self.bonds[item.bond].d_node;
            if !DEPENDENT_TYPES.contains(&self.d_nodes[d].kind.0) {
                return false;
            }
            let partner = item
                .partner
                .expect("a bond item of disconnector_s_index (0x90ab70) has a partner item (+80)");
            let other = self.type_classes.items[partner].class;
            self.type_classes.class(other).state != FcState::Fixed
        })
    }

    /// `apply_necessary_move_transforms` (0x702060) and `reset_necessary_move_transforms` (0x7025b0) of the partition
    /// `p` in `disconnector_s_index`, if the byte +2537 is clear. The two functions act only in a move with model
    /// changes (refer to `necessary_move_transforms` of the module `t_nodes`). The port keeps the path with no t node
    /// as before (no move transform), and tests the gate for a partition with t nodes.
    ///
    /// # Panics
    ///
    /// For a partition with t nodes in a move with model changes.
    fn necessary_move_transforms(&self, p: Id<super::Partition>, applied: bool) {
        if !applied && self.use_t_nodes(p) {
            self.necessary_move_transforms_gate(p, "DCM2_g_node::disconnector_s_index", ADDRESS);
        }
    }

    /// `DCM2_g_node::transform_to_coincide(geometry, c, root)` (0x591c10) of `moved` onto the geometry of `target`,
    /// with the kind of the class `class` and the root `relative_alignment_root(moved, target)` (0x3b9850) for a
    /// directed `moved` (else 0). The component with the bit 0 and the root 0 does not move. The result of the
    /// original is not read. O(1).
    ///
    /// # Panics
    ///
    /// For the errors of `relative_alignment_root` and for the panics of [`Self::make_geometry_equivalent`].
    fn coincide_onto(&mut self, class: Id<TypeClass>, moved: Id<GNode>, target: Id<GNode>) {
        let comp = self.type_classes.class(class).kind().0;
        let root = if self.directed(moved) {
            let p = self.partition_of(moved);
            let tt = self.active_tt(p);
            self.relative_alignment_root(p, tt, moved, target)
                .unwrap_or_else(|e| panic!("{e}: relative_alignment_root of disconnector_s_index (0x90ab70)"))
        } else {
            0
        };
        if comp & 1 != 0 && root == 0 {
            return;
        }
        self.make_geometry_equivalent(moved, target, comp, root);
    }

    /// `DCM2_geometry::make_equivalent(other, c, root)` (0x5c7fe0) of the geometry of `g`: move it onto the geometry
    /// of `other` in the component `c`. O(1).
    ///
    /// - 512: `DCM2_gm_make_concentric` ([`Self::gm_make_concentric`]).
    /// - 1: `DCM2_gm_make_parallel(g, other, root)` (0x5c6800): `DCM2_t_make_parallel` with the root.
    /// - 4: `DCM2_gm_make_minor_radii_equal` of an ellipse; another type does not move.
    /// - 9, 520, and a component of the same type as the two geometries: `DCM2_gm_make_identical(g, other, root,
    ///   false)` (0x5c75b0), with the root for a line ([`Self::gm_make_identical_aligned`]).
    /// - 256 does not move.
    ///
    /// # Panics
    ///
    /// For the other components (2, 514, 519, 647, 4353, 4481, 8193, 8321, 16385, 16513) and for the panics of the
    /// moves.
    fn make_geometry_equivalent(&mut self, g: Id<GNode>, other: Id<GNode>, comp: u32, root: i32) {
        let kind = self.geometry(g).kind;
        match comp {
            512 => self.gm_make_concentric(g, other),
            1 => {
                let mut t = Transform2d::IDENTITY;
                self.t_make_parallel(g, other, ParallelMode::Root(root), &mut t);
                self.gm_transform(g, &t);
            }
            4 => {
                if kind == GeometryKind::ELLIPSE {
                    self.gm_make_ellipse_radii_equal(g, other, true);
                }
            }
            256 => {}
            2 | 514 | 519 | 647 | 4353 | 4481 | 8193 | 8321 | 16385 | 16513 => panic!(
                "DCM2_geometry::make_equivalent (0x5c7fe0) of the component {comp} in disconnector_s_index (0x90ab70) \
                 comes with task K.5"
            ),
            _ => {
                let identical = comp == 9 || comp == 520 || kind == self.geometry(other).kind;
                if !identical {
                    assert!(
                        !matches!(comp, 3 | 5..=8 | 10..=255 | 257..=511),
                        "DCM2_g_component::geometry_type of the component {comp} in make_equivalent (0x5c7fe0) comes \
                         with task K.5"
                    );
                    return;
                }
                if kind == GeometryKind::LINE {
                    self.gm_make_identical_aligned(g, other, root);
                } else {
                    self.gm_make_identical(g, other);
                }
            }
        }
    }

    /// The partners of the bonds of the solver after the moves: the original bonds point to the geometries of the
    /// partners, thus the construction reads the moved geometries. The port loads the partner of each support again
    /// (`load_geom_f`). The bond `mapped` keeps the copy of `map_set_resolve_bond`, which the move does not change.
    /// O(n) in the bonds.
    fn reload_partners(&self, solver: &mut GeometrySolver<'static>, stack: &[Id<Bond>], mapped: Option<usize>) {
        for (i, (b, &h)) in solver.bonds.iter_mut().zip(stack).enumerate() {
            if mapped == Some(i) {
                continue;
            }
            let partner = self.bond_geometry(self.other_node(h)).detached(
                "the partner of a bond of disconnector_s_index",
                ADDRESS,
                "B.3",
            );
            b.load_geom_f(partner);
        }
    }

    /// `compute(T)` of the solver with the answers of the frustum for `g` ([`Self::compute_answering`]), then the
    /// help parameters of the d nodes of the bonds, which the bonds of the original write through their pointers.
    /// O(1) plus the construction.
    fn disconnector_compute(
        &mut self,
        solver: &mut GeometrySolver<'static>,
        stack: &[Id<Bond>],
        t: &mut Transform2d,
        g: Id<GNode>,
    ) -> TStatus {
        let (status, cache) = self.compute_answering(solver, t, g);
        if let Some(word) = cache {
            self.geometry_mut(g).flags_372 = word;
        }
        for (b, &h) in solver.bonds.iter().zip(stack) {
            self.store_bond_help_parameters(h, b.dimension);
        }
        status
    }

    /// The solver gets a copy of the geometry of `g` (`set_geometry`, which clears the byte +1656), then `compute()`.
    /// A failure for a circle (the types 2 and 12) that is not inverted runs `DCM2_invert_circle(g, byte +1689)`
    /// (0x4614b0). An inversion gives each bond the root `circle_root(1)` of the d node of its support and the
    /// dimension data of its owner, then a second `compute()` with a new copy. A second failure inverts the circle
    /// again and gives the roots again. The result is `true` for a failure. O(1) plus the constructions.
    fn compute_with_inversion(
        &mut self,
        g: Id<GNode>,
        stack: &[Id<Bond>],
        owners: &[Id<super::nodes::DNode>],
        solver: &mut GeometrySolver<'static>,
    ) -> bool {
        let copy = |s: &Self| {
            SolverGeometry::Other(Box::new(s.bond_geometry(g).detached(
                "the copy of the geometry of disconnector_s_index",
                ADDRESS,
                "B.3",
            )))
        };
        solver.set_geometry(copy(self));
        solver.geometry_inversion = self.geometry(g).inversion_376;
        let mut t = Transform2d::IDENTITY;
        if self.disconnector_compute(solver, stack, &mut t, g) != TStatus::Failed {
            return false;
        }
        let circle = matches!(self.geometry(g).kind.0, 2 | 12);
        if !circle || self.geometry(g).inverted() || !self.invert_circle(g, solver.invert_through_infinity) {
            return true;
        }
        self.set_circle_roots(solver, stack, owners);
        solver.set_geometry(copy(self));
        solver.geometry_inversion = self.geometry(g).inversion_376;
        let mut t = Transform2d::IDENTITY;
        if self.disconnector_compute(solver, stack, &mut t, g) != TStatus::Failed {
            return false;
        }
        let _ = self.invert_circle(g, solver.invert_through_infinity);
        self.set_circle_roots(solver, stack, owners);
        true
    }

    /// The root `circle_root(1)` of the d node of each support at +44 of its bond, and the dimension data of the owner
    /// of the bond, which the inversion changed. O(n) in the bonds.
    fn set_circle_roots(
        &self,
        solver: &mut GeometrySolver<'static>,
        stack: &[Id<Bond>],
        owners: &[Id<super::nodes::DNode>],
    ) {
        for ((b, &h), &owner) in solver.bonds.iter_mut().zip(stack).zip(owners) {
            b.root_argument = self.d_nodes[self.bonds[h].d_node].circle_roots[1];
            b.dimension = Some(self.d_nodes[owner].data);
        }
    }
}
