//! The soft references of a move (task T.4): `process_soft_reference` (0x9800c0), `DCM2_soft_reference_data`,
//! `DCM2_body_freedom` (0x53f630 thru 0x53fb70), `DCM2_soft_reference` (0x980040), and
//! `position_soft_references` (0x980980).
//!
//! A moved node that can move gets a walk over its connected nodes (`large_all_connected` with a
//! `DCM2_soft_reference_data`). The walk stops at the unmovable nodes, and each one is a constraint of the body
//! freedom of the walk. If the body freedom is not fixed, the moved nodes of the walk are constraints too (with
//! their move transforms), and the partition keeps a soft reference. After the solve, `position_soft_references`
//! aligns the constraints of each soft reference with their positions (`DCM2_gm_align`), and a transform that is not
//! the identity moves the connected nodes (`DCM2_transform_all_data`).

use dcm_frustum::app::Application;

use super::move_evaluate::SHAPE_CHANGE;
use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;

/// `DCM2_body_freedom` (136 bytes, constructor 0x53f630): the rigid freedom of a group of nodes, from at most two
/// constraints.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyFreedom {
    /// The first constraint (+0), with its transform (+24, the offsets 0)
    pub first: Option<(Id<GNode>, Transform2d)>,
    /// The second constraint (+8), with its transform (+80, the offsets 0)
    pub second: Option<(Id<GNode>, Transform2d)>,
    /// The byte +17: no rigid freedom stays
    pub fixed: bool,
}

impl BodyFreedom {
    /// `DCM2_body_freedom::fixed()` (0x53fb40): a first constraint and the byte +17. O(1).
    #[must_use]
    pub const fn is_fixed(&self) -> bool {
        self.first.is_some() && self.fixed
    }

    /// `DCM2_body_freedom::references(g)` (0x53fb50): `g` is one of the two constraints. O(1).
    #[must_use]
    pub fn references(&self, g: Id<GNode>) -> bool {
        self.first.is_some_and(|(f, _)| f == g) || self.second.is_some_and(|(s, _)| s == g)
    }
}

/// A transform with its two offsets 0: the copy of the transforms of `DCM2_body_freedom`.
fn without_offsets(t: &Transform2d) -> Transform2d {
    Transform2d {
        offset_1: 0.0,
        offset_2: 0.0,
        ..*t
    }
}

/// `DCM2_soft_reference` (208 bytes, constructor 0x980040): a node of the soft reference list (+216).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoftReference {
    /// The moved node (+56): the start of the walks
    pub node: Id<GNode>,
    /// The copy of the body freedom of the walk (+64)
    pub freedom: BodyFreedom,
    /// The byte +200: the first call of `process_soft_reference` (the argument `a5`). `align` rotates with it.
    pub rotate: bool,
}

impl<F: Application> System<F> {
    /// `DCM2_body_freedom::add_constraint(g, T)` (0x53f910). O(1).
    ///
    /// A fixed body freedom does not change. The first constraint takes `g` and T (with no T for a regenerated
    /// parametric), and the body freedom is fixed if the rigid freedoms of the geometry (`DCM2_gm_rigid_body_freedoms`)
    /// are 3. A second constraint that is equivalent to the first (`DCM2_g_node::equivalent` for two resolved nodes,
    /// else `DCM2_geometries_equivalent`) does nothing. Else a point, a line, or a circle is the second constraint, and
    /// the body freedom is fixed. The types 3 thru 10 and 18 thru 21 fix the body freedom with no second constraint,
    /// and the type 26 only if it is unmovable. The other types do nothing.
    pub fn add_body_constraint(&self, bf: &mut BodyFreedom, g: Id<GNode>, t: Option<&Transform2d>) {
        if bf.fixed {
            return;
        }
        let Some((first, _)) = bf.first else {
            let transform = match t {
                Some(t) if !self.a_regenerated_parametric(g, false) => without_offsets(t),
                _ => Transform2d::IDENTITY,
            };
            bf.first = Some((g, transform));
            bf.fixed = super::balance::rigid_body_freedoms(self.geometry(g).kind.0) == 3;
            return;
        };
        let resolved = super::resolve::RESOLVED;
        let equivalent = if self.s_status(first) == resolved && self.s_status(g) == resolved {
            self.equivalent(first, g)
        } else {
            self.geometries_equivalent(first, g)
        };
        if equivalent {
            return;
        }
        match self.geometry(g).kind.0 {
            0 | 1 | 2 | 12 => {
                let transform = t.map_or(Transform2d::IDENTITY, without_offsets);
                bf.second = Some((g, transform));
                bf.fixed = true;
            }
            3..=10 | 18..=21 => bf.fixed = true,
            26 if self.unmovable(g) => bf.fixed = true,
            _ => {}
        }
    }

    /// `DCM2_body_freedom::update_move_transforms(changes)` (0x53fa60): each constraint that is a node of the model
    /// changes takes its move transform (with the offsets). O(n) in the moves.
    pub fn update_body_move_transforms(&self, bf: &mut BodyFreedom, changes: &super::move_evaluate::ModelChanges) {
        let find = |g: Id<GNode>| changes.nodes.iter().position(|&x| x == g);
        if let Some((g, t)) = &mut bf.first {
            if let Some(i) = find(*g) {
                *t = changes.transforms[i];
            }
        }
        if let Some((g, t)) = &mut bf.second {
            if let Some(i) = find(*g) {
                *t = changes.transforms[i];
            }
        }
    }

    /// `process_soft_reference(n, list, changes, soft_refs, a5)` (0x9800c0). O((n + b) log n) in the nodes and the
    /// bonds of the walks.
    ///
    /// 1. Each listed node with no flag of the walks, that can move (slot 94), with no cf list (+344: no term of an
    ///    equation), and with no set gets a walk ([`Self::soft_reference_walk`]) with the next number. The walk writes
    ///    the number into +48 of each plain geometry that it goes to.
    /// 2. If the body freedom of the walk is not fixed: `update_move_transforms`, then each listed node from the
    ///    present one with the same number (+48) is a constraint with its move transform (none for a shape change),
    ///    until the body freedom is fixed. Then a new soft reference with the body freedom and `a5` goes to the tail of
    ///    the list.
    /// 3. The flags of the walks go. Then each listed node with a number that is not 0 gets a walk of
    ///    `DCM2_reset_int_data`, which writes 0 into +48 of each node that it goes to (also through the fixed nodes
    ///    and the passive bonds).
    ///
    /// # Panics
    ///
    /// Where the walks panic.
    pub fn process_soft_reference(&mut self, p: Id<Partition>, list: &[Id<GNode>], a5: bool) {
        let changes = self.partitions[p].model_changes.clone();
        let mut marked = super::failure::FlaggedNodes::default();
        let mut number = 0;
        for (i, &g) in list.iter().enumerate() {
            if marked.contains(&g) || self.unmovable(g) || self.is_equation_term(g) {
                continue;
            }
            number += 1;
            let mut bf = BodyFreedom::default();
            self.soft_reference_walk(g, number, !a5, &mut bf, &mut marked);
            if bf.is_fixed() {
                continue;
            }
            if let Some(changes) = &changes {
                self.update_body_move_transforms(&mut bf, changes);
            }
            for (j, &x) in list.iter().enumerate().skip(i) {
                if self.g_nodes[x].number != number {
                    continue;
                }
                let t = changes
                    .as_ref()
                    .filter(|c| c.flags[j] != SHAPE_CHANGE)
                    .map(|c| c.transforms[j]);
                self.add_body_constraint(&mut bf, x, t.as_ref());
                if bf.is_fixed() {
                    break;
                }
            }
            self.partitions[p].soft_references.push(SoftReference {
                node: g,
                freedom: bf,
                rotate: a5,
            });
        }
        for &g in list {
            if self.g_nodes[g].number != 0 {
                self.reset_int_walk(g);
            }
        }
    }

    /// `true` if `g` has a cf list (+344): the geometry is a term of a non-linear equation, or `g` is a variable. O(e)
    /// in the e nodes.
    fn is_equation_term(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        node.public_variable.is_some()
            || node.variable.is_some()
            || self
                .e_nodes
                .iter()
                .any(|(_, e)| e.terms.iter().any(|term| term.variable == g))
    }

    /// `DCM2_idimension_system::position_soft_references(0, null, true)` (0x980980). The result is `true`. O(s·(n +
    /// b)) in the soft references and the walks.
    ///
    /// With soft references: [`Self::position_soft_reference`] on each, from the head. Then
    /// `DCM2_dynamic_root_update` on the dimension list, the system dimension list, and the auto-dimension list (none
    /// in the port), and `store_conic_and_spline_positions` (0x634480) in the apply state of the caller.
    ///
    /// # Panics
    ///
    /// For a conic of the partition (`DCM2_conic::store_computed`), and where the positioning panics.
    pub fn position_soft_references(&mut self, p: Id<Partition>) -> bool {
        let references = self.partitions[p].soft_references.clone();
        if references.is_empty() {
            return true;
        }
        for sr in &references {
            self.position_soft_reference(sr);
        }
        for list in [self.partitions[p].dimensions, self.partitions[p].system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.d_dynamic_root_update(d);
            }
        }
        self.store_conic_and_spline_positions(p);
        true
    }

    /// `DCM2_soft_reference::position()` (0x980780): T from `DCM2_body_freedom::align`, and with a T that is not the
    /// identity (`am_i_identity(E, the linear accuracy)`) a walk of `DCM2_transform_all_data(T, rotate)` from the node.
    /// O(n + b) in the walk.
    pub fn position_soft_reference(&mut self, sr: &SoftReference) {
        let t = self.body_align(&sr.freedom, sr.rotate);
        let epsilon = self.globals.resolutions.relative;
        if !t.am_i_identity(epsilon, self.globals.linear_accuracy) {
            self.transform_all_walk(sr.node, t, !sr.rotate);
        }
    }

    /// `DCM2_body_freedom::align(T, rotate)` (0x53fb70) from the identity. O(1).
    ///
    /// With no first constraint, T stays the identity. Else a copy of the first geometry gets the transform of the
    /// constraint in the slot of the state (`reset_transform_to_start`, then `set_transform_for_drag`). A second
    /// constraint gives a second copy, unless neither of the two is a point (the class alias 0). Then
    /// `DCM2_gm_align(T, first, copy, second, copy2, rotate)`. A first geometry that is a set (the types 7 to 10) goes
    /// to [`Self::gm_align_sets`] with its slots and the slots of the copy.
    fn body_align(&self, bf: &BodyFreedom, rotate: bool) -> Transform2d {
        let Some((first, t1)) = bf.first else {
            return Transform2d::IDENTITY;
        };
        let view = self.bond_globals().view;
        let k = view.state.slot();
        // A set (the types 7 to 10) has no cached value: `DCM2_gm_align` (0x5c7260) gives it to `any_sets` (0xb20930),
        // which reads only the transforms of the geometry and of its copy, and not the second pair.
        let first_type = self.geometry(first).kind;
        if matches!(first_type.0, 7..=10) {
            let slots = self.geometry(first).slots;
            let mut copy = slots;
            copy.slots[k] = t1;
            return self.gm_align_sets(first_type, &slots, &copy, rotate);
        }
        let copy_with = |g: Id<GNode>, t: Transform2d| {
            let mut copy = self.bond_geometry(g);
            copy.copy = true;
            copy.slots.slots[k] = t;
            copy
        };
        let first_kind = self.geometry(first).kind.class_alias().0;
        let pair = bf
            .second
            .filter(|&(second, _)| first_kind == 0 || self.geometry(second).kind.class_alias().0 == 0);
        let ga = self.bond_geometry(first);
        let gpa = copy_with(first, t1);
        let other = pair.map(|(second, t2)| (self.bond_geometry(second), copy_with(second, t2)));
        let (t, _) = self.gm_align_geometries(&ga, &gpa, other.as_ref().map(|(b, pb)| (b, pb)), rotate);
        t
    }
}
