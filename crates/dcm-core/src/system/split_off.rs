//! The split-off steps of `DCM2_split` (task B.5, part g): the decision of `split_off_two_point` (0x9c1cf0),
//! `DCM2_split_component::two_point_splittable` (0x9bf4f0), and the tests that it calls.
//!
//! # The split-off path of the original
//!
//! `split_connected_component` (0x9c2310) calls `split_off_two_point` on each component of the type 1 that is not the
//! head of the component list. The function first asks `two_point_splittable`. A `false` result merges the component
//! (`DCM2_split_component::merge`, 0x9b9770). A `true` result splits the two vertices of the separation pair: each
//! geometry node of the pair gets a split child, the edges of the component move to the children, two renormalised
//! d nodes join the two parents and the two children, and a `DCM2_two_point_marker` records the split. Then
//! `DCM2_split_reducible` (0x9c2ea0) tests each marker with `verify` (slot 369). A marker that fails the test goes
//! away with `unsplit_and_erase` (slot 371), which also undoes the split.

use std::collections::{BTreeMap, BTreeSet};

use dcm_frustum::app::Application;

use super::failure::rig::geometries_perpendicular;
use super::nodes::{Bond, DNode, FixedState, GNode, Geometry};
use super::split::{ComponentId, EdgeId, Split, SplitFlags, SplitKind, VertexId};
use super::split_one_point::OnePointMarker;
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_head, move_to_list, nodes_of};
use crate::system::type_classes::make::n_sub_classes;
use crate::system::type_classes::sub_class;

/// A `DCM2_two_point_marker` (0x240 bytes, constructor 0x9b2740): a g node of the type `NOT_GEOMETRY` in the
/// resolved list (split +128) that records one split of `split_off_two_point`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TwoPointMarker {
    /// The renormalised d node between the two children (+544, `split_d_node`, slot 377)
    pub split: Id<DNode>,
    /// The child of the first node of the pair, or the node if it is not split (+552)
    pub a: Id<GNode>,
    /// The child of the second node of the pair, or the node if it is not split (+560)
    pub b: Id<GNode>,
    /// The first node is split (+568)
    pub split_a: bool,
    /// The second node is split (+569)
    pub split_b: bool,
    /// The dword +532: the result of `translation_only` of the split object, or 2 for the line set object. The split
    /// of a rigid set gives its angle flag.
    pub kind: i32,
    /// The set (+536) of the split of a rigid set (`split_off_two_point`, 0x965a60), or `None` for a split of
    /// `DCM2_split`. Only the export reads it.
    pub set: Option<Id<GNode>>,
}

/// The data of a `DCM2_renormalise_d_node` (0x160 bytes, constructor 0x40e380).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Renormalised {
    /// The next d node of the ring of `add_two_point` (+312, `renormalise_partner`, slot 162). The constructor writes
    /// the d node.
    pub partner: Id<DNode>,
    /// The marker (+328)
    pub marker: Option<Id<GNode>>,
    /// The byte +320: the constructor (0x40e380) writes 1, and `free_subgraph` (slot 61, 0x3fe470) writes 0
    pub active: bool,
}

/// The split state of the nodes that the split-off steps make.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SplitNodes {
    /// The parent of each split child (`DCM2_split_child_data` +24)
    pub parent: BTreeMap<Id<GNode>, Id<GNode>>,
    /// The split children of each parent, the head first (`DCM2_split_parent_data` +16: `add_child`, 0x9ae2e0, puts
    /// the new child at the index 0)
    pub children: BTreeMap<Id<GNode>, Vec<Id<GNode>>>,
    /// The two-point markers
    pub markers: BTreeMap<Id<GNode>, TwoPointMarker>,
    /// The renormalised d nodes
    pub renormalised: BTreeMap<Id<DNode>, Renormalised>,
    /// The g nodes that `add_renormalised_bond` (0x6001a0) gives to the constructor of each renormalised d node
    /// (0x40e380): the references d +256 and +264 of its two bonds, which `DCM2_d_node::clean_up` (0x414c90) reads
    pub renormalised_ends: BTreeMap<Id<DNode>, [Id<GNode>; 2]>,
    /// The one-point markers (`split_one_point.rs`)
    pub one_point_markers: BTreeMap<Id<GNode>, OnePointMarker>,
    /// The instance markers of the relative transform nodes (`relative_transform/split.rs`)
    pub instance_markers: BTreeMap<Id<GNode>, super::relative_transform::split::InstanceMarker>,
    /// The original (+312) of each `DCM2_copy_d_node` (0x140 bytes, constructor 0x40d2d0) that `copy_bond` (0x9b52f0)
    /// makes. The vtable 0xdb8a70 overrides only slot 43 (`set_output_status`, 0x3fe390) and slot 160 (`original`,
    /// 0x3fe380). Refer to [`System::d_original`].
    pub copies: BTreeMap<Id<DNode>, Id<DNode>>,
    /// The split children with the positioned byte (+32 of `DCM2_split_child_data`): slot 186 of a marker sets it,
    /// and `reset_positioned` clears it (`split_marker.rs`)
    pub positioned: BTreeSet<Id<GNode>>,
    /// The reference (d +256 or +264) of each bond that `rearrange_between_fixed` (0x904700) moved to an identical
    /// node. `DCM2_h_node::move_to_g_node` does not change the reference, thus `DCM2_d_node::clean_up` (0x414c90) moves
    /// the bond back to it. `initial_g_node` reads this map first.
    pub moved_refs: BTreeMap<Id<Bond>, Id<GNode>>,
}

/// The state of one top-level call of `split_all_equivalent` (0x9c0cd0): the nodes of the path, which have the flag
/// of the call (g node +32), and the d nodes with the flag of `DCM2_d_node::second_visit` (0x405b00). The first visit
/// of a d node gives the flag, and the second visit removes it.
#[derive(Debug, Default)]
struct EquivalentWalk {
    /// The nodes of the path, from the root
    path: Vec<Id<GNode>>,
    /// The d nodes with the flag
    visited: BTreeSet<Id<DNode>>,
}

impl EquivalentWalk {
    /// `DCM2_d_node::second_visit(flag)` (0x405b00): toggle the flag of `d` (slot 16, `toggle_flag`). The result is
    /// `true` if `d` had the flag. O(log n).
    fn second_visit(&mut self, d: Id<DNode>) -> bool {
        if self.visited.remove(&d) {
            return true;
        }
        self.visited.insert(d);
        false
    }
}

/// The two sets of flagged nodes that `DCM2_split_reducible` (0x9c2ea0, decompiled lines 1812 to 1819) gives to
/// `verify` of the markers of the second object.
pub type VerifySets<'a> = Option<(&'a mut Vec<Id<GNode>>, &'a mut Vec<Id<GNode>>)>;

/// The bit 2 of the d node flag word +296: the d node is between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The bit 16 of the d node flag word +296 (bit 0 of the byte +298): a drag construction d node
/// (`DCM2_d_node::drag_construction`, slot 88).
const D_DRAG_CONSTRUCTION: u32 = 0x1_0000;
/// The bit 3 of the d node flag word +296: `add_required_parallels` (0x5fdd30) sets it on each new PARALLEL. The
/// reader is not known.
const D_REQUIRED_PARALLEL: u32 = 8;
/// The bit 0 of the d node flag word +296: an identity d node.
const D_IDENTITY: u32 = 1;
/// The type bits of the sets (types 7 thru 9 and 26) that `make_split_child` (0x9c06d0) reads at the geometry +28.
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The virtual bond type 3 of `virtual_bond_type` (0x9beff0): the pair is not splittable.
pub const NOT_SPLITTABLE_BOND: i32 = 3;
/// The virtual bond type 43 of `virtual_bond_type` (0x9beff0) for two points or circles of an object that permits
/// only translations.
pub const TRANSLATION_BOND: i32 = 43;

/// The result of the loops over the splines of `DCM2_split_component::splittable` (0x9beb50).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ParametricTest {
    /// The loops find no reason to keep the component
    Pass,
    /// A regenerated spline that the user drags directly: `splittable` gives `true` at once, and
    /// `one_point_splittable` continues with its other tests
    DraggedDirectly,
    /// The component is not splittable
    Reject,
}

/// Panic for a branch of the split-off steps that the scenarios of task B.5 do not take.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the split-off comes with task B.5")
}

impl Split {
    /// The walk of `two_point_splittable` (0x9bf4f0, decompiled lines 73 to 113) over the edges of the component `c`
    /// from the top: `true` if a real edge (no virtual partner, +88) with a type (+112) that is not 0 comes before the
    /// first real edge of the type 0. O(e) in the edges of `c`.
    #[must_use]
    pub fn typed_real_edge_first(&self, c: ComponentId) -> bool {
        let mut count = 0;
        for &e in self.components[c].edges.iter().rev() {
            let edge = &self.edges[e];
            if edge.partner.is_some() {
                continue;
            }
            if edge.kind == 0 {
                return false;
            }
            count += 1;
        }
        count != 0
    }

    /// The virtual partner edge (+88) of the top edge of the component `c` of the type 1, and the component of that
    /// partner (decompiled lines 42 to 49 of `two_point_splittable`, 0x9bf4f0). O(1).
    ///
    /// # Panics
    ///
    /// If the component has no edge or its top edge has no partner: the original reads a null pointer then.
    #[must_use]
    pub fn pair_partner(&self, c: ComponentId) -> (super::split::EdgeId, Option<ComponentId>) {
        let &top = self.components[c]
            .edges
            .last()
            .expect("a component of the type 1 has a top edge (two_point_splittable, 0x9bf4f0)");
        let partner = self.edges[top]
            .partner
            .expect("the top edge of a component of the type 1 is virtual (two_point_splittable, 0x9bf4f0)");
        (partner, self.edges[partner].component)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::resolve_singular_subsystems()` (0x637b50) of the partition of `g`
    /// ([`Self::resolve_singular_subsystems`]). O(1).
    fn split_resolve_singular(&self, g: Id<GNode>) -> bool {
        self.resolve_singular_subsystems(self.partition_of(g))
    }

    /// `DCM2_g_node::splitting_equivalent(b)` (0x48d310) of `a`. O(1).
    ///
    /// The two aliases (geometry slot 3) must be the same. Then a point, a circle, or a fixed radius circle compares the
    /// concentric class (+152), and a line or the type 3 compares the identity class (+144). A class of 0 (or less for
    /// the identity class) gives `false`. The types 4 to 10 and 18 to 21 give `a == b`. Each other type gives `false`.
    #[must_use]
    pub fn split_splitting_equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        if self.geometry(a).kind.class_alias() != self.geometry(b).kind.class_alias() {
            return false;
        }
        let (na, nb) = (&self.g_nodes[a], &self.g_nodes[b]);
        match self.geometry(a).kind.0 {
            0 | 2 | 12 => na.classes[1] != 0 && nb.classes[1] == na.classes[1],
            1 | 3 => na.identity_class > 0 && nb.identity_class == na.identity_class,
            4..=10 | 18..=21 => a == b,
            _ => false,
        }
    }

    /// `DCM2_g_node::a_pgm_loop_rim_node()` (0x5f56f0) in the split-off: refer to [`Self::a_pgm_loop_rim_node`].
    /// O(b).
    fn split_pgm_loop_rim_node(&self, g: Id<GNode>) -> bool {
        self.a_pgm_loop_rim_node(g)
    }

    /// `DCM2_g_node::has_drag_construction_equivalence(flags)` (0x9b1c80): a splitting equivalence from `g` that is a
    /// drag construction d node (bit 16 of +296), or the same result from a partner that gets the flag first. `visited`
    /// holds the nodes with the flag. O(n) in the class of `g`.
    fn split_drag_construction_equivalence(&self, g: Id<GNode>, visited: &mut Vec<Id<GNode>>) -> bool {
        for h in self.split_active_bonds(g) {
            let d = self.bonds[h].d_node;
            if !self.splitting_equivalence(d) {
                continue;
            }
            if self.d_nodes[d].flags & D_DRAG_CONSTRUCTION != 0 {
                return true;
            }
            let partner = self.bond_partner_g(h);
            if !visited.contains(&partner) {
                visited.push(partner);
                if self.split_drag_construction_equivalence(partner, visited) {
                    return true;
                }
            }
        }
        false
    }

    /// The geometry node of the other bond of `h` (`h +64`, then its list +24). O(1).
    pub(crate) fn bond_partner_g(&self, h: Id<Bond>) -> Id<GNode> {
        let pair = self.bonds[h]
            .pair
            .expect("a bond of a d node has the other bond of the d node (+64)");
        self.bonds[pair].g_node
    }

    /// `DCM2_g_node::never_splittable()` (0x9b30d0) in the slice. O(b) in the bonds of `g`.
    ///
    /// 1. An active bond (the count +16 of the list +168, from the head) whose d node has the bit 0 of the v node word
    ///    +228 (the d node depends on an inequality, `propagate_depends_on_inequality`, 0xb7f250) gives `true`. Then
    ///    the same test on the r node of each active radius bond (the list +176, `DCM2_hr_node::radius_node`).
    /// 2. The offset trees (slot 26, slot 12 of the node data, `n_offsets`): the port has no offset geometry.
    /// 3. `split_pgm_loop_rim_node` of `g`.
    /// 4. With `solving_for_foa` and `DCM2_foa_processor::regenerating(g)` (`foa_regenerating`), `false`.
    ///    Else a drag construction equivalence (`split_drag_construction_equivalence`) gives `true`. Else a point with
    ///    a constraint frame list (+344) can give `true`: the slice has no constraint frame.
    ///
    /// Found in the session 180 of the profile `ineq`: the line of an angle with an inequality variable is never
    /// splittable, thus `two_point_splittable` (0x9bf4f0) merges its component (measured with `gdb`: the original
    /// calls `splittable_with` and then no other test).
    #[must_use]
    pub fn split_never_splittable(&self, g: Id<GNode>) -> bool {
        let marked_bond = self
            .split_active_bonds(g)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].depends_on_inequality);
        if marked_bond || self.active_radius_bonds_depend_on_inequality(g) {
            return true;
        }
        if self.split_pgm_loop_rim_node(g) {
            return true;
        }
        if self.solving_for_foa(self.partition_of(g)) && self.foa_regenerating(g) {
            return false;
        }
        let mut visited = vec![g];
        self.split_drag_construction_equivalence(g, &mut visited)
    }

    /// The radius test of `never_splittable` (0x9b30d0): an active radius bond of `g` (the count +16 of the list +176,
    /// from the head) whose r node has the bit 0 of +228. O(k) in the radius bonds.
    fn active_radius_bonds_depend_on_inequality(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return false;
        };
        let mut h = self.radius_bond_lists[list].head();
        for _ in 0..node.radius_bond_counts.0[0] {
            let Some(current) = h else {
                break;
            };
            if self.r_nodes[self.radius_bonds[current].r_node].depends_on_inequality {
                return true;
            }
            h = self.radius_bonds[current].links.next();
        }
        false
    }

    /// `get_splitting_equivalent(flag, stack)` (0x5ed990): `g` and each node that a chain of active splitting
    /// equivalences connects to it, in the sequence of the pushes (a walk in depth first). The top of the stack of the
    /// original is the last item. O(n) in the class.
    #[must_use]
    pub fn split_equivalent_class(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut class = Vec::new();
        self.split_push_equivalent(g, &mut class);
        class
    }

    /// The recursion of [`Self::split_equivalent_class`]: push `g` if it has no flag, then walk its active bonds from
    /// the head. O(n) in the class.
    fn split_push_equivalent(&self, g: Id<GNode>, class: &mut Vec<Id<GNode>>) {
        if class.contains(&g) {
            return;
        }
        class.push(g);
        for h in self.split_active_bonds(g) {
            if self.splitting_equivalence(self.bonds[h].d_node) {
                self.split_push_equivalent(self.bond_partner_g(h), class);
            }
        }
    }

    /// `equivalent_to_unsplittable(g, all)` (0x9b0890): a node of the class of `g` (from the top of the stack) for
    /// which slot 325, `split_pgm_loop_rim_node`, or the splittable state of its drag data (+16) gives `true`.
    /// With `all`, the splittable states 1 and 2 give `true`, else only 2. O(n) in the class.
    ///
    /// Slot 325 of a g node in the slice: refer to [`Self::split_slot_325`].
    pub(super) fn split_equivalent_to_unsplittable(&self, g: Id<GNode>, all: bool) -> bool {
        self.split_equivalent_class(g).into_iter().rev().any(|x| {
            let state = self.g_nodes[x].drag.map_or(0, |d| d.splittable);
            self.split_slot_325(x) || self.split_pgm_loop_rim_node(x) || state == 2 || (all && state == 1)
        })
    }

    /// `DCM2_g_node::circular_loop_parametric(null)` (slot 325, 0x824080), which `equivalent_to_unsplittable`
    /// (0x9b0890) calls: `false` for each type that is not 4 (a parametric). O(1).
    ///
    /// # Panics
    ///
    /// For a parametric geometry (the pattern loop of the manager globals +344, task B.5).
    fn split_slot_325(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind.0 == 4 {
            not_ported("circular_loop_parametric of a parametric", 0x82_4080);
        }
        false
    }

    /// `DCM2_g_node::splittable_with(b, translation, a3)` (0x9b3420) of `a`. O(n) in the classes of the two nodes.
    ///
    /// The two nodes are not splittable if they are splitting equivalent or if one of them is never splittable. Without
    /// `resolve_singular_subsystems` (the singular mode, the modes 4 and 5), the geometry tests of the decompiled lines
    /// 36 to 81 follow (`split_geometries_splittable`). Then the types decide:
    ///
    /// - Two lines: with `translation` or two parallel lines (+148), `false`. Two lines with two fixed directions
    ///   ([`Self::g_fixed_direction`]) whose absolute cross product is less than 0.2 give `false`. Each other pair of
    ///   lines goes to `LABEL_13`. Measured with `gdb` in `gen_6502_30`: the fixed directions (1, 0) and
    ///   (0, 1) give |u × v| = 1, thus the result of `LABEL_13`, 1. In `gen_3425_30` the first line has no fixed
    ///   direction.
    /// - A line with a type that is more than 2 and not 12, or a point or circle with such a type: `false`.
    /// - Each other pair of a line, a point, or a circle (`LABEL_13`): `a3`, or no node of the two classes is
    ///   equivalent to an unsplittable node.
    ///
    /// # Panics
    ///
    /// Where `split_geometries_splittable` panics (a geometry with no cache, task B.6).
    #[must_use]
    pub fn split_splittable_with(&self, a: Id<GNode>, b: Id<GNode>, translation: bool, a3: bool) -> bool {
        if self.split_splitting_equivalent(a, b) || self.split_never_splittable(a) || self.split_never_splittable(b) {
            return false;
        }
        if !self.split_resolve_singular(a) && !self.split_geometries_splittable(a, b) {
            return false;
        }
        let label_13 = || {
            a3 || (!self.split_equivalent_to_unsplittable(a, true) && !self.split_equivalent_to_unsplittable(b, true))
        };
        let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        let other_ok = |t: i32| t <= 2 || t == 12;
        match ta {
            1 if tb == 1 => {
                if translation || self.g_parallel(a, b) {
                    return false;
                }
                // `comisd 0.2, |u × v|` with `jbe` (0x9b3659, `D3U_vec2::operator*` is the cross product): an
                // absolute cross product that is not less than 0.2, or a NaN, goes to `LABEL_13`. Else the `jmp` to
                // 0x9b3445 gives r12d, the result 0 of `never_splittable(b)`.
                if let Some(u) = self.g_fixed_direction(a)
                    && let Some(v) = self.g_fixed_direction(b)
                    && !jbe(0.2, u.cross(v).abs())
                {
                    return false;
                }
                label_13()
            }
            1 | 0 | 2 | 12 if other_ok(tb) => label_13(),
            _ => false,
        }
    }

    /// The geometry tests of `splittable_with` without `resolve_singular_subsystems` (0x9b3420, the decompiled lines 36
    /// to 81). The result is `false` if `splittable_with` gives `false` at once. O(1).
    ///
    /// The tests occur only if no geometry of the two has a type bit of 0xA703800. L and A are the linear and the
    /// angular resolution (manager globals +88 and +96):
    ///
    /// 1. Two geometries of one type that are not in one identity class (+144, more than 0): `false` if they are
    ///    identical (`DCM2_geometry::identical(a, b, L, A, false)`).
    /// 2. Two lines that are not in one parallel class (+148): `false` if `DCM2_geometries_parallel(a, b, L, A)`.
    /// 3. Two geometries with the alias 0 (slot 3: a point or a circle) that are not in one concentric class (+152):
    ///    `false` if `DCM2_geometries_concentric(a, b, L, A)`.
    ///
    /// A geometry with no cache (a part child) reads the application at each read of a line (the read log of
    /// [`crate::construct::geometry`]).
    fn split_geometries_splittable(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
        let (ga, gb) = (self.geometry(a), self.geometry(b));
        if ga.type_bit & NOT_GEOMETRY_BITS != 0 || gb.type_bit & NOT_GEOMETRY_BITS != 0 {
            return true;
        }
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        // The original reads the two geometries only in a test whose types apply. Thus a set (the type 10, with no
        // cached value) next to a point or a line is not read.
        let geometries = || (self.bond_geometry(a), self.bond_geometry(b));
        let class = self.g_nodes[a].identity_class;
        if ga.kind == gb.kind && (class <= 0 || class != self.g_nodes[b].identity_class) {
            let (x, y) = geometries();
            if crate::construct::identical::identical(&x, &y, r.linear, r.angular, false, &view) {
                return false;
            }
        }
        let line = GeometryKind::LINE;
        if ga.kind == line && gb.kind == line && !self.g_parallel(a, b) {
            let (x, y) = geometries();
            if super::failure::rig::geometries_parallel(&x, &y, r.angular, &view) {
                return false;
            }
        }
        let point = GeometryKind::POINT;
        if ga.kind.class_alias() == point && gb.kind.class_alias() == point && !self.concentric(a, b) {
            let (x, y) = geometries();
            return !super::failure::rig::geometries_concentric(&x, &y, r.linear, &view);
        }
        true
    }

    /// `DCM2_g_node::fixed_direction(&dir)` (0x5ed5a0) of `g`: the direction that an angular chain to a fixed node
    /// gives to the line `g`, or `None`. O(n + b) for [`Self::angle_to_fixed`].
    ///
    /// A node that is not a line, or with no fixed node of `angle_to_fixed(null, false)`, gives `None`. A fixed node
    /// that is parallel to `g` (+148) gives its direction (slot 172, `direction(true, true)`). A perpendicular fixed
    /// node (the sum of the two classes +148 is 0) gives its direction turned by −90° (y, −x). Else `None`.
    #[must_use]
    pub fn g_fixed_direction(&self, g: Id<GNode>) -> Option<d3u::geom::Vec2> {
        if self.geometry(g).kind != GeometryKind::LINE {
            return None;
        }
        let fixed = self.angle_to_fixed(g)?;
        let view = self.bond_globals().view;
        if self.g_parallel(g, fixed) {
            return Some(self.bond_geometry(fixed).direction(&view));
        }
        let class = self.g_nodes[g].classes[0];
        if class == 0 || self.g_nodes[fixed].classes[0].wrapping_add(class) != 0 {
            return None;
        }
        let d = self.bond_geometry(fixed).direction(&view);
        Some(d3u::geom::Vec2::new(d.y, -d.x))
    }

    /// `DCM2_split_component::splittable(global, translation, flag)` (0x9beb50) of the component `c`, with the global
    /// data of the partition `p`. O(e·b) in the edges of `c` and the bonds of their nodes.
    ///
    /// `split_parametric_test` gives the result: `Pass` and `DraggedDirectly` give `true`, `Reject` gives
    /// `false`.
    #[must_use]
    pub fn split_component_splittable(&self, s: &Split, c: ComponentId, p: Id<Partition>, translation: bool) -> bool {
        self.split_parametric_test(s, c, p, translation) != ParametricTest::Reject
    }

    /// The loops over the splines of `DCM2_split_component::splittable` (0x9beb50). `one_point_splittable` (0x9becd0)
    /// has an inline copy of the same loops. The global data is the global data of the partition `p`. Only the real
    /// edges of `c` (no virtual partner, +88) count, and each edge gives the node of its end +72. O(e·b).
    ///
    /// 1. With the count of the splines (global data +28) of 0, the result is `Pass`.
    /// 2. Without `translation`: a spline that `a_regenerated_parametric(false)` accepts and that has
    ///    [`Self::split_directional_conditions`] gives `Reject`. `use_t_nodes` is false in the port.
    /// 3. Then, with or without `translation`: for a node whose node data gives slot 53
    ///    (`a_locally_solved_spline`: a spline with the solving mode +44 of 1) and that `a_regenerated_parametric(false)`
    ///    accepts, a direct drag (`being_dragged_directly(false)`) with the bit 8 of +488 clear gives
    ///    `DraggedDirectly`. Else such a node gives `Reject` at the end of the loop. With no such node, the result is
    ///    `Pass`.
    ///
    /// # Panics
    ///
    /// Where [`Self::split_directional_conditions`] and `a_regenerated_parametric` panic.
    pub(crate) fn split_parametric_test(
        &self,
        s: &Split,
        c: ComponentId,
        p: Id<Partition>,
        translation: bool,
    ) -> ParametricTest {
        if self.partitions[p].global_data.splines == 0 {
            return ParametricTest::Pass;
        }
        let nodes: Vec<Id<GNode>> = s.components[c]
            .edges
            .iter()
            .map(|&e| &s.edges[e])
            .filter(|edge| edge.partner.is_none())
            .map(|edge| s.vertices[edge.from].g)
            .collect();
        if !translation {
            for &g in &nodes {
                if self.geometry(g).kind.0 != 5 || !self.a_regenerated_parametric(g, false) {
                    continue;
                }
                assert!(
                    !self.use_t_nodes(p),
                    "DCM2_split_component::splittable (0x9beb50) with t nodes comes with task B.5"
                );
                if self.split_directional_conditions(g) {
                    return ParametricTest::Reject;
                }
            }
        }
        let mut regenerated = false;
        for &g in &nodes {
            if !self.split_locally_solved_spline(g) || !self.a_regenerated_parametric(g, false) {
                continue;
            }
            if self.being_dragged_directly(g, false) && self.g_nodes[g].flags & 0x100 == 0 {
                return ParametricTest::DraggedDirectly;
            }
            regenerated = true;
        }
        if regenerated {
            ParametricTest::Reject
        } else {
            ParametricTest::Pass
        }
    }

    /// `DCM2_spline_g_node_data::directional_conditions()` (0x9956b0) of the spline `g`: `true` if one of its
    /// interpolation conditions (the list +344, in the sequence of the list) gives a direction. O(m) in the m
    /// conditions.
    ///
    /// A condition counts if the spline is an INTERP dependent (slot 52, the base function: the dependence +40 is 1),
    /// or if its duration (+136) is 1 or 3 (`always_duration`, 0x620cf0). The types 2 and 5 then give `true`. The
    /// type 3 gives `true` if the length of its vector (`DCM2_ic_node::vector`, 0x620000) is more than the relative
    /// tolerance (the manager globals +104). A spline with no condition gives `false`.
    ///
    /// A split child gives `DCM2_split_child_data::directional_conditions` (0x9af2c0): the original (slot 62) of its
    /// parent, if its node data is the node data of a spline (slot 58, `cast_spline_g_node_data`), else `false`.
    ///
    /// # Panics
    ///
    /// For a condition of the type 3 with a g node (+104): the vector then comes from the geometry (task B.5).
    #[must_use]
    pub fn split_directional_conditions(&self, g: Id<GNode>) -> bool {
        if let Some(&parent) = self.split_nodes.parent.get(&g) {
            let original = self.split_original(parent);
            return self.geometry(original).kind.0 == 5 && self.split_directional_conditions(original);
        }
        let spline = self.spline(g);
        let interp = spline.dependence == 1;
        for condition in &spline.conditions {
            if !interp && (condition.duration & !2) != 1 {
                continue;
            }
            match condition.kind {
                2 | 5 => return true,
                3 => {
                    if condition.g_node.is_some() {
                        not_ported("DCM2_ic_node::vector of a condition with a g node", 0x62_0000);
                    }
                    let [x, y] = condition.vector;
                    if d3u::geom::Vec2::new(x, y).length() > self.globals.resolutions.relative {
                        return true;
                    }
                }
                _ => {}
            }
        }
        false
    }

    /// Slot 53 of the node data of `g` (`a_locally_solved_spline`): `DCM2_spline_g_node_data` (0x987ee0) gives `true`
    /// for the solving mode +44 of 1. The base `DCM2_g_node_data` (0x3125c0), also the slot of a conic, gives `false`.
    /// O(1).
    ///
    /// The split child of a spline in a set has the solving mode of its parent (the copy constructor of the node data,
    /// 0x98bef0). `make_split_child(r, g_new)` (0x9c06d0) of a spline stops before it makes a child.
    #[must_use]
    pub fn split_locally_solved_spline(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind.0 != 5 {
            return false;
        }
        self.spline(g).solving_mode == 1
    }

    /// `DCM2_g_node::splittable_geometry(translation)` (0x9b2ed0). O(1).
    ///
    /// The types 0, 2, and 12 give `true`. The types 1, 3, and 10 (`LABEL_8`) give `false` with `translation`, and
    /// `true` without it, unless a direct drag has unresolved offsets (`unresolved_offsets`, also for the nodes of the
    /// list of slot 26). Each other type that is not 4 to 6 or 18 to 21 gives `false`.
    ///
    /// A spline or a conic (the types 5 and 6) with no offset node (slot 12 of the node data): a regenerated parametric
    /// (`a_regenerated_parametric(false)`) gives `false` with `solving_for_foa` (0x535d80, the g2 globals byte +104).
    /// Then:
    ///
    /// 1. A direct drag (`being_dragged_directly(false)`) of the drag type 1 gives `true`, because
    ///    `unresolved_offsets` gives `false`.
    /// 2. A locally solved spline ([`Self::split_locally_solved_spline`]) that `a_regenerated_parametric(false)`
    ///    accepts gives `false`.
    /// 3. Else `LABEL_8`: `false` with `translation`, and `true` without it.
    ///
    /// # Panics
    ///
    /// For the types 4 and 18 to 21 (task B.5), for a direct drag of a node with offsets (task C.1fb), and where
    /// `a_regenerated_parametric` (a conic) and [`Self::split_locally_solved_spline`] panic.
    #[must_use]
    pub fn split_splittable_geometry(&self, g: Id<GNode>, translation: bool) -> bool {
        match self.geometry(g).kind.0 {
            0 | 2 | 12 => true,
            1 | 3 | 10 => {
                assert!(
                    translation || self.g_nodes[g].offsets.is_empty() || !self.being_dragged_directly(g, false),
                    "unresolved_offsets of a dragged node in splittable_geometry (0x9b2ed0) comes with task C.1fb"
                );
                !translation
            }
            4 | 18 | 20 | 21 => not_ported("splittable_geometry of the types 4, 18, 20, and 21", 0x9b_2ed0),
            5 | 6 => {
                let regenerated = self.a_regenerated_parametric(g, false);
                if regenerated && self.solving_for_foa(self.partition_of(g)) {
                    return false;
                }
                let drag_type = self.g_nodes[g].drag.map_or(7, |d| d.kind);
                if self.being_dragged_directly(g, false) && drag_type == 1 {
                    return true;
                }
                if self.split_locally_solved_spline(g) && regenerated {
                    return false;
                }
                !translation
            }
            _ => false,
        }
    }

    /// The test of `virtual_bond_type` (0x9beff0, decompiled lines 50 to 72) on one end: the original node (slot 62)
    /// is frozen (+140 is 1) or unmovable (slot 94), and it is not of the type 27. O(1).
    ///
    /// # Panics
    ///
    /// For the type 13 (slot 335, task B.4).
    fn split_bond_end_fixed(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].fixed != FixedState::FROZEN && !self.unmovable(g) {
            return false;
        }
        match self.geometry(g).kind.0 {
            13 => panic!("slot 335 of the type 13 in virtual_bond_type (0x9beff0) comes with task B.4"),
            27 => false,
            _ => true,
        }
    }

    /// `DCM2_split_component::direct_type(a, b, &d)` (the part 0x9b50b0 of 0x9b9ca0, which `virtual_bond_type`
    /// calls after its own test of the split-off type +1116) of the component `c`. O(e) in the edges of `c`.
    ///
    /// The walk reads the edges of `c` from the top of the stack (+1088). Each real edge (no virtual partner, +88)
    /// with a bond (+56) writes the d node of the bond into `d`. The edge counts if the ends of its bond and of the
    /// other bond of the d node are splitting equivalent to `a` and `b`, in one sequence or in the other. The result is
    /// `Some(d)` if exactly one edge counts: `d` is then the d node of the last real edge with a bond, which is not
    /// always the edge that counts.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633) and in the generated models `gen_1961_30`,
    /// `gen_16455_30`, `cad_3128_30`, `cad_3976_30`, and `cad_17654_30`: one real edge that counts gives the result
    /// `true`, and two real edges that count (the DISTANCE cn 5 and the COINCIDENT cn 6 of `cad_3128_30`, or two
    /// DISTANCE d nodes between the same points in `cad_3976_30`) give `false`.
    #[must_use]
    pub fn split_direct_type(&self, s: &Split, c: ComponentId, a: Id<GNode>, b: Id<GNode>) -> Option<Id<DNode>> {
        let mut last = None;
        let mut count = 0;
        for &e in s.components[c].edges.iter().rev() {
            let edge = &s.edges[e];
            let Some(h) = edge.bond.filter(|_| edge.partner.is_none()) else {
                continue;
            };
            last = Some(self.bonds[h].d_node);
            let (g1, g2) = (self.bonds[h].g_node, self.bond_partner_g(h));
            let eq = |x: Id<GNode>, y: Id<GNode>| self.split_splitting_equivalent(x, y);
            if (eq(g1, a) && eq(g2, b)) || (eq(g1, b) && eq(g2, a)) {
                count += 1;
            }
        }
        if count == 1 { last } else { None }
    }

    /// `DCM2_split::virtual_bond_type(translation, c, other, a, b)` (0x9beff0): the type of the renormalised bond
    /// between `a` and `b`. O(b + e) in the bonds of `a` and the edges of the two components.
    ///
    /// 1. If the originals (slot 62) of the two ends are fixed (`split_bond_end_fixed`): with `translation` and two
    ///    points or circles (the types 0, 2, 12), 43. Else a bond of the original of `a` with the bit 2 of +296
    ///    (between fixed), with no `equivalence`, with a type that is not 12, with no third node (+304), and with the
    ///    original of `b` at its other end gives the type of its d node. The walk covers all bonds of the list.
    ///    Measured with `gdb` in the CAD model of the seed 13663: the split parents of a fixed point and a fixed line
    ///    are split children, and the between-fixed COINCIDENT of their originals gives 6.
    /// 2. Else (`LABEL_23`): with `translation` and two points or circles, 43.
    /// 3. `LABEL_28`: two lines give [`Self::split_two_lines_bond_type`]. For each other pair, `c` and then `other`, if
    ///    its split-off type
    ///    (+1116) is 0, gets [`Self::split_direct_type`]. The first d node that the calls find gives the result. If its
    ///    first bond and its second bond have ends that are splitting equivalent to `a` and `b`, a COINCIDENT gives 6,
    ///    except between a point and a circle (decompiled line 170). Each other type, and a d node with other ends,
    ///    gives 0.
    /// 4. With no d node, `position_only_partner` (slot 59) of `a`, then of `b`, gives 3 if it is not null. Else the
    ///    result is 0.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, 24 calls): `direct_type` of `other` finds the DISTANCE
    /// cn 99 between the points cn 2 and cn 3, thus the result is 0. In `gen_1961_30` and `gen_16455_30`, the
    /// COINCIDENT between a point and a line gives 6, also from `direct_type` of `c`. In `cad_3128_30` and
    /// `cad_3976_30`, `direct_type` of `c` finds no d node, slot 59 of the two ends is null, and the result is 0. In
    /// `gen_917_30` (the first two `DCM_re_evaluate` calls), slot 59 of the line `a` (cn 15, then the line cn 59) is
    /// not null, thus the result is 3 and slot 59 of `b` does not occur.
    ///
    /// # Panics
    ///
    /// Where [`Self::split_two_lines_bond_type`] panics.
    #[must_use]
    pub fn split_virtual_bond_type(
        &self,
        s: &Split,
        translation: bool,
        c: ComponentId,
        other: ComponentId,
        a: Id<GNode>,
        b: Id<GNode>,
    ) -> i32 {
        let round = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 0 | 2 | 12);
        // Slot 62 (`original`) of the two ends: the fixed test and the walk of the between-fixed bonds read the
        // originals, not the split parents.
        let (original_a, original_b) = (self.split_original(a), self.split_original(b));
        let fixed = self.split_bond_end_fixed(original_a) && self.split_bond_end_fixed(original_b);
        if fixed {
            if translation && round(a) && round(b) {
                return TRANSLATION_BOND;
            }
            let list = self.g_nodes[original_a].bonds;
            for h in nodes_of(&self.bonds, &self.bond_lists, list) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                if node.flags & D_BETWEEN_FIXED != 0
                    && !self.equivalence(d)
                    && node.kind.0 != 12
                    && node.extra[0].is_none()
                    && self.bond_partner_g(h) == original_b
                {
                    return node.kind.0;
                }
            }
        } else if translation && round(a) && round(b) {
            return TRANSLATION_BOND;
        }
        if self.geometry(a).kind == GeometryKind::LINE && self.geometry(b).kind == GeometryKind::LINE {
            return self.split_two_lines_bond_type(fixed, a, b);
        }
        let direct = [c, other]
            .into_iter()
            .filter(|&x| s.components[x].split_off == 0)
            .find_map(|x| self.split_direct_type(s, x, a, b));
        let Some(d) = direct else {
            if self.position_only_partner(a).is_some() || self.position_only_partner(b).is_some() {
                return NOT_SPLITTABLE_BOND;
            }
            return 0;
        };
        let (g1, g2) = self.split_d_ends(d);
        let eq = |x: Id<GNode>, y: Id<GNode>| self.split_splitting_equivalent(x, y);
        if !((eq(a, g1) && eq(b, g2)) || (eq(a, g2) && eq(b, g1))) {
            return 0;
        }
        if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
            return 0;
        }
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let circle = |t: i32| matches!(t, 2 | 12);
        if (circle(t1) && t2 == 0) || (t1 == 0 && circle(t2)) {
            return 0;
        }
        ConstraintKind::COINCIDENT.0
    }

    /// The two lines `a` and `b` of `virtual_bond_type` (0x9beff0, decompiled lines 177 thru 223): the type 1 (ANGLE),
    /// or 5 (PERPENDICULAR) for two perpendicular lines. `fixed` is `true` if the two ends are fixed
    /// (`split_bond_end_fixed`). O(k) in the classes of the direction table.
    ///
    /// 1. With `use_type_classes` (the manager globals byte +16, option 1038100, or option 10510 more than 0): a
    ///    class of the direction table (the types tables of the active tt of the global data of `a`, +272, then +16)
    ///    with the state 5 (`DCM2_types_table::includes_contradiction`, 0xb35ba0) gives 1.
    /// 2. With `fixed`: `DCM2_geometries_perpendicular` (0x5c0160) of the geometries of the originals (slot 62) of
    ///    `a` and `b`, with the angular resolution (+96 of the manager globals). Else the parallel classes
    ///    (`DCM2_g_node::perpendicular`, 0x48d0d0). Perpendicular lines give 5, and the other lines give 1.
    ///
    /// Measured with `gdb`, with `includes_contradiction` 0 if no other value is given:
    ///
    /// - `cad_5829_30` (the fourth `DCM_re_evaluate`): a free line and a fixed line, `DCM2_g_node::perpendicular`
    ///   gives 0, and the result is 1. Two fixed lines, `DCM2_geometries_perpendicular` gives 0, and the result is 1.
    /// - `cad_4965_30`: a fixed line and a free line, `DCM2_g_node::perpendicular` gives 1, and the result is 5.
    /// - `cad_1458_30`: a fixed line and a frozen line, `DCM2_geometries_perpendicular` gives 1, and the result is 5.
    /// - `cad_5180_30` (the sixth and the seventh `DCM_re_evaluate`): `includes_contradiction` gives 1, and the result
    ///   is 1 with no test of the perpendicular lines.
    ///
    /// # Panics
    ///
    /// Without `use_type_classes`, because no scenario measured that branch. Also if the types tables are not complete
    /// ([`TypeClasses::classes_of`]).
    ///
    /// [`TypeClasses::classes_of`]: super::type_classes::TypeClasses::classes_of
    #[must_use]
    pub fn split_two_lines_bond_type(&self, fixed: bool, a: Id<GNode>, b: Id<GNode>) -> i32 {
        if !self.use_type_classes() {
            not_ported("virtual_bond_type of two lines without use_type_classes", 0x9b_f41a);
        }
        let p = self.partition_of(a);
        let classes = &self.type_classes;
        let contradiction = classes
            .classes_of(p, self.active_tt(p), 0)
            .into_iter()
            .any(|c| classes.class(c).includes_contradiction());
        if contradiction {
            return ConstraintKind::ANGLE.0;
        }
        let perpendicular = if fixed {
            let view = self.bond_globals().view;
            let (ga, gb) = (
                self.bond_geometry(self.split_original(a)),
                self.bond_geometry(self.split_original(b)),
            );
            geometries_perpendicular(&ga, &gb, self.globals.resolutions.angular, &view)
        } else {
            self.perpendicular(a, b)
        };
        if perpendicular {
            ConstraintKind::PERPENDICULAR.0
        } else {
            ConstraintKind::ANGLE.0
        }
    }

    /// `DCM2_split_component::two_point_splittable(translation, flag)` (0x9bf4f0) of the component `c`. O(e + n) in
    /// the edges of the two components and the classes of the two nodes.
    ///
    /// A component of the type 2 gives `true`. Else the ends a (+72) and b (+80) of the virtual partner of the top
    /// edge, and the component of that partner (the other component), decide. The result is `false` if
    /// [`Self::split_splittable_with`] of a and b or [`Self::split_component_splittable`] gives `false`, or if a real
    /// edge of a type that is not 0 comes first in one of the two components ([`Split::typed_real_edge_first`]).
    /// Else the result is "the virtual bond type is not 3".
    ///
    /// # Panics
    ///
    /// For a component of the type 0, for the test of the fixed sets of two points with `translation` (decompiled
    /// lines 115 to 168, task B.5), and where the called functions panic.
    #[must_use]
    pub fn split_two_point_splittable(&self, s: &Split, c: ComponentId, translation: bool) -> bool {
        match s.components[c].kind {
            2 => return true,
            1 => {}
            _ => not_ported("two_point_splittable of a component of the type 0", 0x9b_f4f0),
        }
        let (partner, other) = s.pair_partner(c);
        let b = s.vertices[s.edges[partner].to].g;
        let a = s.vertices[s.edges[partner].from].g;
        // The global data of `splittable` is the global data of b (+56).
        let p = self.partition_of(b);
        if !self.split_splittable_with(a, b, translation, false)
            || !self.split_component_splittable(s, c, p, translation)
        {
            return false;
        }
        let other = other.expect("the virtual partner of the top edge is in a component (0x9bf4f0)");
        if s.typed_real_edge_first(c) || s.typed_real_edge_first(other) {
            return false;
        }
        let point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
        if translation && point(a) && point(b) && !self.split_fixed_sets_permit(s, c, a, b) {
            return false;
        }
        self.split_virtual_bond_type(s, translation, c, other, a, b) != NOT_SPLITTABLE_BOND
    }

    /// `DCM2_g_node::original()` (slot 62): the original of the parent of a split child
    /// (`DCM2_split_child_data::original`, 0x9aee10), else the node. Slot 62 of an angular child
    /// (`DCM2_angular_g_node::original`, 0x35c7d0), of a position child (`DCM2_position_g_node::original`, 0x35c820),
    /// and of a radius child (`DCM2_radius_g_node::original`, 0x35c8a0) is slot 62 of its parent (+528): the three
    /// functions have the same three instructions. O(d) in the depth of the children.
    ///
    /// Measured with `gdb` in `gen_15881_30` (COMSOL profile): the three radius children of one circle in a last
    /// chance subdiagram have one original, thus `remove_children` makes the second and the third children of the
    /// record of the first.
    #[must_use]
    pub fn split_original(&self, g: Id<GNode>) -> Id<GNode> {
        let node = &self.g_nodes[g];
        if let Some(parent) = node.original {
            return self.split_original(parent);
        }
        self.split_nodes
            .parent
            .get(&g)
            .map_or(g, |&parent| self.split_original(parent))
    }

    /// `fixed_node_in_set(g, from)` (0x9b7250): the first node with the fixed state 0 (+140) at the other end of an
    /// active splitting equivalence of `g`, other than the bond `from`, else the same search from that node with
    /// the other bond as `from`. The walk reads the active bonds from the head. O(n + b) in the class of `g`.
    #[must_use]
    pub fn fixed_node_in_set(&self, g: Id<GNode>, from: Option<Id<Bond>>) -> Option<Id<GNode>> {
        for h in self.split_active_bonds(g) {
            if Some(h) == from || !self.splitting_equivalence(self.bonds[h].d_node) {
                continue;
            }
            let pair = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            let partner = self.bonds[pair].g_node;
            if self.g_nodes[partner].fixed == FixedState::FIXED {
                return Some(partner);
            }
            if let Some(found) = self.fixed_node_in_set(partner, Some(pair)) {
                return Some(found);
            }
        }
        None
    }

    /// `DCM2_g_node::parallel(b)` (0x48d0b0) of `a`: the parallel class (+148) of `a` is not 0 and is the class of
    /// `b`. O(1).
    #[must_use]
    pub fn g_parallel(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.g_nodes[a].classes[0];
        c != 0 && self.g_nodes[b].classes[0] == c
    }

    /// The test of `two_point_splittable` (0x9bf4f0, decompiled lines 115 to 168) for two points with
    /// `translation`: `false` if the two points have fixed sets (`fixed_set`, slot 62 first) at a distance that is
    /// not less than the linear resolution, and a line at the end +72 of an edge of `c` has a fixed node of an angle
    /// (`angle_to_fixed`) that is not parallel and not perpendicular to it. O(e + n).
    fn split_fixed_sets_permit(&self, s: &Split, c: ComponentId, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (Some(fa), Some(fb)) = (
            self.fixed_set_node(self.split_original(a), None),
            self.fixed_set_node(self.split_original(b), None),
        ) else {
            return true;
        };
        let view = self.bond_globals().view;
        let (va, vb) = (self.bond_geometry(fa).value(&view), self.bond_geometry(fb).value(&view));
        let length = (va - vb).length();
        if !crate::branch::jbe(self.globals.resolutions.linear, length) {
            return true;
        }
        for &e in s.components[c].edges.iter().rev() {
            let g = s.vertices[s.edges[e].from].g;
            if self.geometry(g).kind != GeometryKind::LINE {
                continue;
            }
            if let Some(f) = self.angle_to_fixed(g)
                && !self.g_parallel(f, g)
                && !self.perpendicular(f, g)
            {
                return false;
            }
        }
        true
    }
}

impl<F: Application> System<F> {
    /// The walk of `split_connected_component` (0x9c2310, decompiled lines 130 thru 160) after `merge_components`:
    /// from the tail of the component list to the head, not the head, a component of the type 0 gets
    /// `split_off_one_point` and a component of the type 1 gets [`Self::split_off_two_point`]. The type is read when
    /// the walk gets to the component. The walk keeps the next component before each call, and reads the head again
    /// after the call, as the original does. O(c·(c + e + b)).
    ///
    /// # Panics
    ///
    /// Where [`Self::split_off_one_point`] and [`Self::split_off_two_point`] panic.
    pub fn split_off_components(&mut self, s: &mut Split, flags: &mut SplitFlags) {
        let Some(&head) = s.component_list.first() else {
            return;
        };
        let mut head = head;
        let mut next = s.previous_component(head);
        while next != head {
            let c = next;
            next = s.previous_component(c);
            let kind = s.components[c].kind;
            if !matches!(kind, 0 | 1) {
                continue;
            }
            let p = s.partition.expect("the split object has its partition (+112 to +152)");
            if kind == 0 {
                self.split_off_one_point(p, s, c, flags);
            } else {
                self.split_off_two_point(p, s, c, flags);
            }
            head = s.component_list[0];
        }
    }

    /// Slot 369 (`verify`) of a marker: [`Self::verify_one_point`] for a one-point marker, else
    /// [`Self::verify_two_point`]. O(n²).
    pub fn verify_marker(
        &mut self,
        p: Id<Partition>,
        marker: Id<GNode>,
        list: Option<Id<NodeList<GNode>>>,
        sets: VerifySets<'_>,
    ) -> bool {
        if self.split_nodes.one_point_markers.contains_key(&marker) {
            return self.verify_one_point(p, marker, list);
        }
        self.verify_two_point(p, marker, list, sets)
    }

    /// `DCM2_g_node::child(0)` (0x9b2eb0): the last split child of `g`, or `None`. O(1).
    #[must_use]
    pub fn split_child(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.split_nodes.children.get(&g).and_then(|c| c.first().copied())
    }

    /// `DCM2_g_node::make_split_child(r, g_new)` (0x9c06d0) of `g`: a new child at the head of `g_new`. Return the
    /// child. O(b) in the bonds and the radius bonds of the identical circles.
    ///
    /// 1. The class of the child. A spline (type 5) and a conic (type 6) get the node data of their class
    ///    (`DCM2_spline_g_node_data`, `DCM2_conic_g_node_data`). The spline child gets the copy of the spline data
    ///    of [`Self::split_spline_data`] (0x98bef0), and the conic child the copy of the conic data of
    ///    [`Self::split_conic_data`] (0x30a2c0). Each gets the split child data of a parent that is not a set
    ///    ([`Self::make_split_child_of_copy`]). Measured with `gdb` in the CAD model of the seed 6870: the resolve
    ///    of the parent moves the child back to the unknown list ([`Self::move_supports`]), the child resolves with
    ///    the code 24, and its compute regenerates it with the help data of its original. A node whose slot 304 (`rigid_copy_base`) is not null
    ///    gets a `DCM2_copy_g_node`: the port has no copy node, thus slot 304 gives null. A node whose node data slot 12
    ///    (an offset) is true gets the split child of its base curve and a `DCM2_offset_g_node_data`: the port has no
    ///    offset geometry, thus slot 12 gives `false`. A set (the type bits 0x4000380 of the geometry +28) gets a
    ///    `DCM2_set_g_node` ([`Self::make_set_split_child`]), and the radius steps do not occur. Each other node gets a
    ///    plain child ([`Self::make_plain_split_child`]).
    /// 2. A fixed radius circle (type 12): `set_type(FIXED_RADIUS_CIRCLE)` and `set_degrees_of_freedom` (0x591230)
    ///    of the child. The copy has the type of the parent already, thus the two calls write the same values again.
    /// 3. A circle (type 2) that is `centre_only` (slot 115, [`Self::centre_only`]) stops. Else, with no fixed radius
    ///    circle in its identicals ([`Self::fixed_radius_identical`]), `radius_freedom(g_new, r, RADIUS)` (0x600210,
    ///    [`Self::split_radius_freedom`]) of the parent. A radius freedom gives the child a renormalise r node in the
    ///    list `r` (the system radius list +152 of the split object).
    /// 4. An ellipse (type 3): the same for `MAJOR_RADIUS` and then for `MINOR_RADIUS`, with no test of slot 115.
    ///
    /// # Panics
    ///
    /// For a parent in a resolved set (task B.5), and where [`Self::make_set_split_child`] and
    /// [`Self::split_radius_freedom`] panic.
    fn make_split_child(&mut self, p: Id<Partition>, g: Id<GNode>, g_new: Id<NodeList<GNode>>) -> Id<GNode> {
        assert!(
            self.g_nodes[g].copy_of.is_none(),
            "make_split_child of a copy node (slot 306, DCM2_copy_g_node::rigid_copy_base, 0x31d4d0, and its \
             DCM2_copy_g_node child, 0x31d8e0) comes with task C.1kj"
        );
        let kind = self.geometry(g).kind;
        if matches!(kind.0, 5 | 6) {
            if self.g_nodes[g].set.is_some() {
                not_ported("DCM2_split_child_data of a parent in a set", 0x9a_e470);
            }
            let id = self.g_nodes[g].geometry;
            let mut copy = Geometry::copy_of(&self.geometries[id], id);
            if kind.0 == 5 {
                copy.spline = Some(self.split_spline_data(g));
            } else {
                copy.conic = Some(self.split_conic_data(g));
            }
            return self.make_split_child_of_copy(p, g, g_new, copy);
        }
        if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
            // The type 10 (and 7 thru 9) is not 2, 3, or 12: no radius step follows.
            return self.make_set_split_child(p, g, g_new);
        }
        if self.g_nodes[g].set.is_some() {
            not_ported("DCM2_split_child_data of a parent in a set", 0x9a_e470);
        }
        let child = self.make_plain_split_child(p, g, g_new);
        let radii: &[ConstraintKind] = match kind.0 {
            12 => {
                let freedoms = GeometryKind::FIXED_RADIUS_CIRCLE.freedoms();
                self.geometry_mut(child).kind = GeometryKind::FIXED_RADIUS_CIRCLE;
                self.geometry_mut(child).type_bit = GeometryKind::FIXED_RADIUS_CIRCLE.type_bit();
                self.g_nodes[child].freedoms = freedoms;
                &[]
            }
            2 if self.centre_only(g) || self.fixed_radius_identical(g, &mut Vec::new()) => &[],
            2 => &[ConstraintKind::RADIUS],
            3 => &[ConstraintKind::MAJOR_RADIUS, ConstraintKind::MINOR_RADIUS],
            _ => &[],
        };
        if !radii.is_empty() {
            let list = self.system_radius_list(p);
            for &radius in radii {
                if let Some(freedom) = self.split_radius_freedom(g, g_new, list, radius) {
                    self.new_renormalise_r_node(child, freedom, list);
                }
            }
        }
        child
    }

    /// `fixed_radius_identical(g, flags)` (0x9b5000): `true` if `g` or a node that a chain of identity d nodes (bit 0
    /// of +296) joins to it is a fixed radius circle (type 12). `flagged` holds the nodes with the flag. The walk
    /// reads the first n bonds from the head, with n the active count (+16) at the time of the read. O(n·b) in the
    /// nodes and the bonds of the chain.
    fn fixed_radius_identical(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> bool {
        if flagged.contains(&g) {
            return false;
        }
        flagged.push(g);
        if self.my_set(g).is_some() {
            return false;
        }
        if self.geometry(g).kind == GeometryKind::FIXED_RADIUS_CIRCLE {
            return true;
        }
        let mut next = self.bond_lists[self.g_nodes[g].bonds].head();
        let mut i = 0;
        while i < self.g_nodes[g].bond_counts.0[0] {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0
                && self.fixed_radius_identical(self.bond_partner_g(h), flagged)
            {
                return true;
            }
            i += 1;
        }
        false
    }

    /// The plain branch of `make_split_child` (0x9c06d0, decompiled lines 155 thru 202) and the split child data of
    /// a parent that is not a set (`DCM2_split_child_data`, 0x9ae470). Return the child. O(1).
    pub(super) fn make_plain_split_child(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        g_new: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let id = self.g_nodes[g].geometry;
        let copy = Geometry::copy_of(&self.geometries[id], id);
        self.make_split_child_of_copy(p, g, g_new, copy)
    }

    /// [`Self::make_plain_split_child`] with the copy geometry `copy` of `g`, which can hold the node data of the
    /// class of the child (the spline data of [`Self::split_spline_data`]). O(1).
    pub(super) fn make_split_child_of_copy(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        g_new: Id<NodeList<GNode>>,
        copy: Geometry,
    ) -> Id<GNode> {
        let bonds = self.bond_lists.insert(NodeList::new());
        let child = self.insert_g_node(copy, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, child, Some(g_new), None);
        self.set_creation_number(child);
        self.split_nodes.parent.insert(child, g);
        self.split_nodes.children.entry(g).or_default().insert(0, child);
        self.initialise_g_node(p, child);
        let parent = &self.g_nodes[g];
        let (identity, classes, bit_4, depth) = (
            parent.identity_class,
            parent.classes,
            parent.flags_492 & 4,
            parent.depth,
        );
        let (heap_key, s_index, case) = (parent.heap_key, parent.s_index, parent.s_index_case);
        let best_code = self.globals.use_best_code;
        let node = &mut self.g_nodes[child];
        node.identity_class = identity;
        node.classes = classes;
        node.flags_492 |= bit_4;
        node.depth = depth;
        if best_code {
            node.heap_key = heap_key;
        } else {
            // `DCM2_g_node::set_s_index(data)` (0x901f30) copies the s index data and sets the mask 0x20000000 of
            // +488. Thus `ensure_s_index_set` of the child keeps the copy of the parent (measured with `gdb` in the CAD
            // model of the seed 29736: the split child of the line app 8 keeps the value 0.0 of the case 2 of its
            // parent, and `resolvable_if_split` of the 7th `DCM2_split_reducible` finds it singular).
            node.s_index = s_index;
            node.s_index_case = case;
            node.flags |= super::resolve::S_INDEX_SET;
        }
        self.add_split_child_type_nodes(g, child);
        // `being_dragged_directly(false)` of the parent: `ensure_drag_data`, the drag status of the parent (4 becomes
        // 3), and the drag type (+0 of the drag data).
        if let Some(drag) = self.g_nodes[g].drag.filter(|d| d.status != 0) {
            let data = self.g_nodes[child].drag.get_or_insert(super::drag_plan::DragData::NEW);
            data.status = if drag.status == 4 { 3 } else { drag.status };
            data.kind = drag.kind;
        }
        child
    }

    /// The type nodes of `DCM2_split_child_data` (0x9ae470) for the parent `g` that is not a set (decompiled lines 73
    /// thru 94). O(s·m) in the sub classes of `g` and the members of their classes.
    ///
    /// For the tt 0, then 1, and for each sub class c of `g` (`n_sub_classes`, 0xb35f70, and `sub_class(i)`,
    /// 0xb35fa0, both of the type of `g`): if `type_class(c, tt)` (0xb39290) of `g` is not null, a `DCM2_type_node` of
    /// the child goes into that class ([`Self::new_type_node`]).
    ///
    /// Measured with `gdb` in the CAD model of the seed 18860 (size 30): `split_off_two_point` makes the split children
    /// cn 13 and cn 14 of two circles, and each gets two type nodes. The position class of each child is the class
    /// that `point_class` (0xb37380) gives to `common_line_for_pp_pp_translate`.
    ///
    /// After the type nodes of a tt: if `g` has a direction alignment node in the tt (`direction_alignment_node`,
    /// 0x3b9030), the child gets a `DCM2_direction_alignment_node` (0x3b8af0) at the tail of the same class, with the
    /// offset (+64) of the node of `g` ([`Self::add_direction_alignment_node`]). Measured with `gdb` in the CAD model
    /// of the seed 9259: in the last chance of the evaluate after the step 3600, the linear pattern and the split child
    /// of its parallel line give `relative_alignment` ALIGN (2) in `transform_for_make_parallel` (0xac01e0).
    ///
    /// # Panics
    ///
    /// For a sub class that [`sub_class`] does not give, if `g` has a type node in the tt (task B.5, part t), and as
    /// [`Self::new_type_node`].
    fn add_split_child_type_nodes(&mut self, g: Id<GNode>, child: Id<GNode>) {
        let kind = self.geometry(g).kind;
        for tt in [0, 1] {
            for i in 0..n_sub_classes(kind) {
                let Some(comp) = sub_class(kind, i) else {
                    assert!(
                        !self.type_classes.type_nodes.keys().any(|&(n, t, _)| n == g && t == tt),
                        "the sub class {i} of the type {} in DCM2_split_child_data (0x9ae470) comes with task B.5, \
                         part t",
                        kind.0
                    );
                    continue;
                };
                if let Some(class) = self.type_classes.type_class_unchecked(g, comp, tt) {
                    self.new_type_node(class, child, "a split child");
                }
            }
            if let Some((p, node)) = self.direction_alignment_node_of(g, tt) {
                self.add_direction_alignment_node(p, tt, node.class, child, node.offset);
            }
        }
    }

    /// `DCM2_split::split_all_equivalent(g, flag, null)` (0x9c0cd0): the split child of `g` and of each node that a
    /// chain of active splitting equivalences joins to `g`, with a copy of each such equivalence between the children.
    /// Return the child of `g`. O(n·b) in the nodes and the bonds of the class.
    ///
    /// 1. `g` gets the flag of the call (`set_flag`), then its split child ([`Self::make_split_child`]). The node data
    ///    of the slice has no offset (slot 96 of the node data +120 gives 0), thus no second node gets the flag.
    /// 2. The walk over the bonds ([`Self::split_equivalent_partners`]).
    /// 3. `g` loses the flag of the call (`reset_flag`). Then the child gets the flag of each flag object that `g`
    ///    has, and a copy of the flag word of `g` (`copy_flags`). The flag word of the port has only the flag of
    ///    `DCM2_split_reducible` ([`SplitFlags`]).
    ///
    /// Measured in `x2_comsol_polygon` (step 538, abort 2650): the split of the pair of the points cn 3 and cn 2 gives
    /// the child cn 27 of cn 2, then the child cn 28 of cn 11 with the copy cn 67 of the COINCIDENT cn 11, then the
    /// child cn 29 of cn 12 with the copy cn 68 of the COINCIDENT cn 12.
    ///
    /// # Panics
    ///
    /// If a d node keeps the flag of `second_visit` after the walk: each call of the original uses a new flag, but a
    /// flag that stays on a d node changes the next walk that gets the same bit. This occurs if a splitting
    /// equivalence has a passive bond at one end, and no scenario of the port has such an equivalence.
    pub(super) fn split_all_equivalent(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        g_new: Id<NodeList<GNode>>,
        flags: &mut SplitFlags,
    ) -> Id<GNode> {
        let child = self.make_split_child(p, g, g_new);
        let mut walk = EquivalentWalk::default();
        self.split_equivalent_partners(p, g, g_new, flags, &mut walk);
        if !walk.visited.is_empty() {
            not_ported(
                "split_all_equivalent with a d node that keeps the flag of second_visit",
                0x9c_0cd0,
            );
        }
        if flags.contains(g) {
            flags.push(child);
        }
        child
    }

    /// The walk of `split_all_equivalent` (0x9c0cd0, decompiled lines 68 to 122) over the active bonds of `g`, with
    /// the recursion `split_all_equivalent(partner, flag, h)`. O(n·b) in the nodes and the bonds of the class.
    ///
    /// The walk starts at the last active bond and goes to the head of the bond list (+24, the previous node). A bond
    /// whose d node is a splitting equivalence, gets no second visit ([`EquivalentWalk::second_visit`]), and has a
    /// partner with no flag of the call, gives these steps:
    ///
    /// 1. The split child of the partner ([`Self::make_split_child`]). The child gets the flag of each flag object
    ///    that the partner has, and a copy of the flag word of the partner.
    /// 2. [`Self::copy_bond`] of the d node between the children of the g nodes of its first bond and of its second
    ///    bond (`child(0)`, the last child of each one).
    /// 3. The walk of the partner, with a copy of the flag. The recursion makes no child for the partner and gives no
    ///    flag to the child at its end: step 1 did these.
    ///
    /// The walk on the partner meets the bond back to `g`, and the second visit of its d node removes the flag.
    ///
    /// # Panics
    ///
    /// For a partner that has the flag of the call (a cycle of splitting equivalences: no scenario of the port has
    /// one), and where [`Self::copy_bond`] panics.
    fn split_equivalent_partners(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        g_new: Id<NodeList<GNode>>,
        flags: &mut SplitFlags,
        walk: &mut EquivalentWalk,
    ) {
        walk.path.push(g);
        for h in self.split_active_bonds(g).into_iter().rev() {
            let d = self.bonds[h].d_node;
            if !self.splitting_equivalence(d) || walk.second_visit(d) {
                continue;
            }
            // `DCM2_h_node::graph_node` of the other bond: the set of a member.
            let partner = self.graph_node(self.bond_partner_g(h));
            if walk.path.contains(&partner) {
                not_ported("split_all_equivalent with a cycle of splitting equivalences", 0x9c_0cd0);
            }
            let child = self.make_split_child(p, partner, g_new);
            if flags.contains(partner) {
                flags.push(child);
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let [a, b] = [h1, h2].map(|x| {
                self.split_child(self.bonds[x].g_node)
                    .expect("each end of a splitting equivalence has a split child (split_all_equivalent, 0x9c0cd0)")
            });
            self.copy_bond(p, d, a, b);
            self.split_equivalent_partners(p, partner, g_new, flags, walk);
        }
        walk.path.pop();
    }

    /// `DCM2_d_node::original()` (slot 160): the original (+312) of a `DCM2_copy_d_node` (0x3fe380), else `d`
    /// (`DCM2_d_node::original`, 0x3fe250). O(log n).
    #[must_use]
    pub fn d_original(&self, d: Id<DNode>) -> Id<DNode> {
        self.split_nodes.copies.get(&d).copied().unwrap_or(d)
    }

    /// `DCM2_d_node::parallel_as_well(true)` (0x408770): [`Self::parallel_as_well`] (the search in the active bonds of
    /// the first end), then the same search in the active bonds of the second end, from the head, for a PARALLEL
    /// other than `d` to the first end. O(b) in the bonds of the two ends.
    fn split_parallel_as_well(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if !self.an_angular_geometry(g1) || !self.an_angular_geometry(g2) {
            return None;
        }
        self.parallel_as_well(d).or_else(|| {
            self.active_bonds(g2).into_iter().find_map(|h| {
                let other = self.bonds[h].d_node;
                (other != d && self.bond_partner_g(h) == g1 && self.d_nodes[other].kind == ConstraintKind::PARALLEL)
                    .then_some(other)
            })
        })
    }

    /// The reads of slot 125 of the copy `copy` in `copy_bond` (`DCM2_d_node::set_satisfied_and_exciting_caches`,
    /// 0x414b10). O(1).
    ///
    /// For a type that is not 46, `DCM2_v_node::set_satisfied_and_exciting_caches` clears the bits 2 and 4 of +232 and
    /// calls `satisfied_cached(false)` (slot 126). That calls slot 107 (`satisfied(1, 0, 0)`) in a temporary view
    /// model mode 5 or 6, and keeps the result in +232. Then slot 106, and slot 128 if slot 106 is false. The port
    /// keeps no cache. But slot 107 reads the geometry of a part child with no cache through the application, thus
    /// the port runs [`Self::d_node_satisfied_option`] with the option 1 for its reads, only if an end has no cache.
    ///
    /// Measured with `gdb` in `cad_11625_30` (step 174): the copy of an identity COINCIDENT between a part child of a
    /// fixed line and a line reads the direction (`DCM2_geometries_parallel`), then the base point
    /// (`DCM2_geometry::identical`) of the part child, after the reads of `set_circle_root` of the copy.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_node_satisfied_option`].
    fn copy_satisfied_cache_reads(&self, copy: Id<DNode>) {
        let node = &self.d_nodes[copy];
        if node.kind.0 == 46 {
            return;
        }
        if node
            .bonds
            .iter()
            .any(|&h| self.geometry(self.bonds[h].g_node).frustum_reads)
        {
            let _ = self.d_node_satisfied_option(copy, 1);
        }
    }

    /// `copy_bond(d, a, b, D)` (0x9b52f0): a copy of the splitting equivalence `d` between the split children `a` and
    /// `b`, at the head of the system dimension list (split +144) of `p`. Return the copy. O(b) in the bonds of the
    /// two ends of `d`.
    ///
    /// 1. The original o of `d` ([`Self::d_original`], slot 160). A system d node o (slot 129, `system(false)`)
    ///    gives a plain `DCM2_d_node` (0x138 bytes, the constructor 0x405980 with no dimension) of the type of o. Else
    ///    the copy is a `DCM2_copy_d_node` (0x40d2d0) of o: the port keeps o in [`SplitNodes::copies`]. The two
    ///    constructors make the bond of `a` first, then the bond of `b`, and the copy gets the next creation number.
    /// 2. Slot 39 (`just_constructed`) and slot 51 (`initialise(0, 1, 0)`) of the copy, as
    ///    [`Self::make_unpruned_constraint`] does.
    /// 3. If o is a drag construction (bit 16 of +296), `set_drag_construction` of the copy.
    /// 4. Slot 125 (`set_satisfied_and_exciting_caches`, 0x414b10) writes only the caches that the port does not keep,
    ///    but a part child with no cache sends its reads ([`Self::copy_satisfied_cache_reads`]).
    /// 5. If `collect_constraint_loops(0)` is true, a `DCM2_constraint_loop(system, "copy_bond")` with `d` and the
    ///    implied copy ([`super::plan::PlanState::copy_bond_loops`]).
    /// 6. A `DCM2_temp_view_model_mode(3, true)` for the steps 7 and 8.
    /// 7. `collection_of_partial_resolving_allowed` (0x798520) gives `false` (measured): no d node seed.
    /// 8. `parallel_as_well(o, true)` ([`Self::split_parallel_as_well`]). With no such PARALLEL, nothing more occurs.
    /// 9. Else (decompiled lines 104 thru 198), if `d` itself has no PARALLEL as well: the second end of `d` gets a
    ///    new flag, and `flood_equivalence_angles(flag, false, null)` (0x5edbc0) floods from the first end. A flood
    ///    that gets to a node with the flag (a chain of angles between the two ends) stops the function.
    /// 10. `collect_constraint_loops(2)`, then slot 253 of the copy (`add_implied_parallel(D, true, &out, false,
    ///     NOT_SPECIFIED, true)`, [`Self::add_implied_parallel_slot`]). A new PARALLEL gets the loop "copy_parallel"
    ///     with the PARALLEL of o if the loops of the kind 2 are permitted (the port keeps it with the loops of
    ///     `copy_bond`), and the bit 3 of +296 (the bit of `add_required_parallels`). `collection_of_partial_resolving_allowed`
    ///     gives `false`, thus no d node seed.
    ///
    /// Measured in `x2_comsol_polygon` (step 538, abort 2650): the COINCIDENT cn 11 and cn 12 between two points (the
    /// copies cn 67 and cn 68 with 2 rows, the property bits 7, and the flag word 0x101), the copy cn 68 of a copy
    /// (its original is cn 12), and the system COINCIDENT cn 62 between two lines (the plain d node cn 71 with 1 row,
    /// the property bits 5, and the flag word 0x101). `collect_constraint_loops(0)` is true each time.
    ///
    /// # Panics
    ///
    /// For an original with the drag construction bit (no scenario of the port measured it), and where
    /// [`Self::add_implied_parallel_slot`] panics.
    fn copy_bond(&mut self, p: Id<Partition>, d: Id<DNode>, a: Id<GNode>, b: Id<GNode>) -> Id<DNode> {
        let original = self.d_original(d);
        let kind = self.d_nodes[original].kind;
        let list = self.partitions[p].system_dimensions;
        let copy = self.make_unpruned_constraint(a, b, kind, list);
        if !self.d_system(original) {
            self.split_nodes.copies.insert(copy, original);
        }
        if self.d_nodes[original].flags & D_DRAG_CONSTRUCTION != 0 {
            not_ported("copy_bond of a drag construction", 0x9b_52f0);
        }
        self.copy_satisfied_cache_reads(copy);
        if self.collect_constraint_loops(p, 0) {
            self.partitions[p].plan.copy_bond_loops.push([d, copy]);
        }
        let Some(parallel) = self.split_parallel_as_well(original) else {
            return copy;
        };
        if self.split_parallel_as_well(d).is_none() {
            let (g1, g2) = self.split_d_ends(d);
            let mut flagged = vec![g2];
            let looped = flagged.contains(&g1) || {
                flagged.push(g1);
                self.flood_equivalence_angles_from(g1, &mut flagged, None)
            };
            if looped {
                return copy;
            }
        }
        let loops = self.collect_constraint_loops(p, 2);
        if let Some(implied) = self.add_implied_parallel_slot(copy, list, true, false, true) {
            if loops {
                self.partitions[p].plan.copy_bond_loops.push([parallel, implied]);
            }
            self.d_nodes[implied].flags |= D_REQUIRED_PARALLEL;
        }
        copy
    }

    /// `DCM2_split::replace_edge(e, a, b)` (0x9c00c0): the bond of the edge `e` at the end `a` or `b` moves to the
    /// split child of its g node (`DCM2_h_node::move_to_g_node`, refer to [`Self::move_bond_to_g_node`]). The bond of
    /// the edge (+56) stays the same bond. O(b) in the bonds of the two nodes.
    ///
    /// `replace_cf_nodes` (0x9bef60) moves no node: the port has no constraint frame. `replace_ref` writes the
    /// geometry into the help point object of the dimension data, which the port does not keep.
    ///
    /// A bond of the type 15 or 24 gets [`Self::split_dependent_bond`] before its move. After the two ends, each
    /// dependent spline gets [`Self::split_move_dependents`].
    ///
    /// # Panics
    ///
    /// Where the called functions panic.
    fn replace_edge(&mut self, s: &Split, e: EdgeId, a: Option<VertexId>, b: Option<VertexId>) {
        let Some(h) = s.edges[e].bond else {
            return;
        };
        let ends = [Some(s.edges[e].from), Some(s.edges[e].to)];
        let pair = self.bonds[h]
            .pair
            .expect("a bond of a d node has the other bond of the d node (+64)");
        let mut pending = Vec::new();
        for (end, bond) in ends.into_iter().zip([h, pair]) {
            if end != a && end != b {
                continue;
            }
            // A renormalised d node that is not an angle gets `split_marker` (0x40e530) and slot 377 of its marker
            // (`split_d_node() const`). The original ignores the result, thus the two calls have no effect.
            self.split_dependent_bond(bond, &mut pending);
            let g = self.bonds[bond].g_node;
            let child = self
                .split_child(g)
                .expect("the node of the end has a split child (replace_edge, 0x9c00c0)");
            self.move_bond_to_g_node(bond, child);
        }
        self.split_move_dependents(pending);
    }

    /// `DCM2_g_node::add_renormalised_bond(b, D, kind)` (0x6001a0) of `a`: a new `DCM2_renormalise_d_node` of the type
    /// `kind` between `a` and `b` at the head of the list `list`, with `just_constructed` (slot 39) and `initialise(0,
    /// 1, 0)` (slot 51). The two slots are the functions of `DCM2_d_node` (measured). The partner of the new d node is
    /// the d node. O(1).
    ///
    /// The constructor (0x40e380) writes the renormalised data (+312, +320) before slot 51. Thus the
    /// `DCM2_dynamic_root_update` of `activate` reads slot 170 of the new d node (measured with `gdb` in
    /// `x2_comsol_polygon` at abort 2650: 22 calls, each with a root write on the first bond of the d node).
    pub(super) fn add_renormalised_bond(
        &mut self,
        a: Id<GNode>,
        b: Id<GNode>,
        list: Id<NodeList<DNode>>,
        kind: i32,
    ) -> Id<DNode> {
        let d = self.construct_plain_d_node(a, b, ConstraintKind(kind), list);
        self.split_nodes.renormalised_ends.insert(d, [a, b]);
        self.split_nodes.renormalised.insert(
            d,
            Renormalised {
                partner: d,
                marker: None,
                active: true,
            },
        );
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        d
    }

    /// `DCM2_g_node::check_split_equivalents(g_new)` (0x5ff0b0) of a parent after the split. O(n·b) in the class of
    /// `g`.
    ///
    /// A point, a circle, and a fixed radius circle (the bits 0, 2, and 12 of 4101) get
    /// `check_identical_circle_radii` (0x5fca60, [`Self::check_identical_circle_radii`]), which acts only on the
    /// circles of the splitting equivalence class. A line gets [`Self::check_line_set_parallels`].
    ///
    /// # Panics
    ///
    /// Where [`Self::check_line_set_parallels`] panics.
    pub(super) fn check_split_equivalents(&mut self, g: Id<GNode>) {
        match self.geometry(g).kind.0 {
            0 | 2 | 12 => self.check_identical_circle_radii(g),
            1 => self.check_line_set_parallels(g, true),
            _ => {}
        }
    }

    /// `DCM2_g_node::check_line_set_parallels(list, a2)` (0x5fedd0) of a line `g`. O(n·b) in the class of `g`.
    ///
    /// Only a line (the type 1) goes on. If the splitting equivalence class of `g` (`get_splitting_equivalent`,
    /// [`Self::split_equivalent_class`]) has more than one node, the list D is the system dimension list (+144) of the
    /// partition of `g`, and:
    ///
    /// 1. With a2 = `false` (the call of `DCM2_split_child_data::unsplit`): the system PARALLEL d nodes of the class
    ///    ([`Self::collect_system_parallels`]) go, from the top of their stack. A d node with the bit 1 or the bit 21
    ///    of +296 (the mask 0x200002) stays. The erase is `DCM2_depth_root_seed_list::erasing`
    ///    ([`Self::erase_depth_seeds`]) and slot 21.
    /// 2. [`Self::add_required_parallels`] on `g` with D.
    /// 3. With a2 = `true` (the call of `check_split_equivalents` after a split), the same on the last child of `g`
    ///    (`child(0)`).
    ///
    /// Measured in `x2_comsol_polygon` (step 538, abort 2650): the line cn 22 in the class of the line cn 1.
    ///
    /// # Panics
    ///
    /// For the erase of an application d node (task B.5), and where [`Self::add_required_parallels`] panics.
    fn check_line_set_parallels(&mut self, g: Id<GNode>, a2: bool) {
        if self.geometry(g).kind != GeometryKind::LINE || self.split_equivalent_class(g).len() == 1 {
            return;
        }
        let p = self.partition_of(g);
        let list = self.partitions[p].system_dimensions;
        if !a2 {
            let mut parallels = Vec::new();
            self.collect_system_parallels(g, None, &mut parallels);
            for &d in parallels.iter().rev() {
                if self.d_nodes[d].flags & 0x20_0002 != 0 {
                    continue;
                }
                if !self.d_nodes[d].app.is_null() {
                    not_ported(
                        "the erase of an application d node in check_line_set_parallels",
                        0x5f_edd0,
                    );
                }
                self.erase_depth_seeds(p, d);
                self.split_nodes.copies.remove(&d);
                self.erase_between_fixed(d);
            }
        }
        self.add_required_parallels(p, g, list);
        if a2 {
            let child = self
                .split_child(g)
                .expect("a split line has its child (check_line_set_parallels, 0x5fedd0)");
            self.add_required_parallels(p, child, list);
        }
    }

    /// `collect_system_parallels(g, stack, exclude)` (0x5e0430): the system PARALLEL d nodes between the nodes of
    /// the identity class of `g`, through the splitting equivalences. The d nodes go to `out` in the push sequence,
    /// thus the top of the stack is the last item. O(n·b) in the nodes and the active bonds of the walk.
    ///
    /// For each active bond h of `g` (from the head) that is not `exclude`, with the other bond h2 of its d node: if
    /// the g node of h2 has the identity class of `g` (more than 0), then a system d node (slot 129) of the type
    /// PARALLEL whose first bond is h goes to `out`. Else a splitting equivalence continues the walk from the g node of
    /// h2, with h2 as the excluded bond. The walk has no flag: the bond to the previous node is the only exclusion.
    fn collect_system_parallels(&self, g: Id<GNode>, exclude: Option<Id<Bond>>, out: &mut Vec<Id<DNode>>) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            if Some(h) == exclude {
                continue;
            }
            let d = self.bonds[h].d_node;
            let [h1, h2] = self.d_nodes[d].bonds;
            let other = if h1 == h { h2 } else { h1 };
            let og = self.bonds[other].g_node;
            let c = self.g_nodes[og].identity_class;
            if c <= 0 || c != class {
                continue;
            }
            if self.d_system(d) && self.d_nodes[d].kind == ConstraintKind::PARALLEL && h1 == h {
                out.push(d);
            } else if self.splitting_equivalence(d) {
                self.collect_system_parallels(og, Some(other), out);
            }
        }
    }

    /// `add_required_parallels(g, D)` (0x5fdd30): a PARALLEL between two lines of the splitting equivalence class of
    /// `g` that no chain of angle d nodes joins. The new d nodes go to the head of `list`. O(n·b) in the class.
    ///
    /// 1. The class: `g`, then a walk in depth first over the active splitting equivalences from the head of each bond
    ///    list ([`Self::split_equivalent_class`]). The stack of the original holds the last node at its top (index
    ///    0). A class of one node stops the function.
    /// 2. A new flagged set gets the top node, and [`Self::flood_equivalence_angles_from`] floods the set from it.
    /// 3. For each node x below the top, from the index 1: if x has no flag of the set,
    ///    `make_constraint(x, y, PARALLEL, D, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` (0x5f0ff0) with the node y above
    ///    x in the stack ([`Self::make_constraint`]). The new PARALLEL gets the bit 3 of +296. Then x gets the flag,
    ///    and the flood starts from x.
    /// 4. For each new PARALLEL: `collection_of_partial_resolving_allowed` (0x798520) gives `false` (measured), thus no
    ///    d node seed. With the last command (+2800) 4 or 7, [`Self::required_parallel_move_root`] can change the circle
    ///    root first. Then the circle root comes from the pp alignment classes (+164) of the two ends, or of their split
    ///    parents (slot 48, `parent`). If the two classes are not 0 and are equal without the bits 0 and 1,
    ///    `set_circle_root(r, 1, 0)` (0x405b40, the calls at 0x5febde and 0x5fed14) writes r = 1 for equal bits 0 and
    ///    1, else r = 2.
    /// 5. With a new PARALLEL, `collect_constraint_loops(2)` gives `false` (measured), thus no loop
    ///    ("add_required_parallels") and no `collect_line_line_cois`.
    ///
    /// Measured in `x2_comsol_polygon` (step 538, abort 2650): the line cn 22 gives no PARALLEL, because the flood
    /// from cn 1 gets to cn 22. Its child cn 30 gives the PARALLEL cn 76 between cn 30 and cn 31 (the child of cn 1).
    /// The second split of cn 22 gives the PARALLEL cn 78 between cn 22 and cn 1.
    ///
    /// Measured with `gdb` in `cad_17969_30` (step 44 and later): the ends are split children with the class 0, and
    /// their parents have classes with different bits 0 and 1. Thus each new PARALLEL gets the root 2 (its roots +240
    /// and +244 were 2 before the call).
    ///
    /// # Panics
    ///
    /// For the steps that no scenario of the port measured: an end that is an angular child, and
    /// `collect_constraint_loops(2)` with a new PARALLEL. Also where [`Self::required_parallel_move_root`] panics.
    pub(crate) fn add_required_parallels(&mut self, p: Id<Partition>, g: Id<GNode>, list: Id<NodeList<DNode>>) {
        let mut stack = self.split_equivalent_class(g);
        if stack.len() == 1 {
            return;
        }
        stack.reverse();
        let mut flagged = vec![stack[0]];
        self.flood_equivalence_angles_from(stack[0], &mut flagged, None);
        let mut made = 0;
        for i in 1..stack.len() {
            let x = stack[i];
            if flagged.contains(&x) {
                continue;
            }
            let d = self.make_constraint(x, stack[i - 1], ConstraintKind::PARALLEL, list);
            self.d_nodes[d].flags |= D_REQUIRED_PARALLEL;
            if matches!(self.partitions[p].last_command, 4 | 7) {
                self.required_parallel_move_root(d);
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let classes = [h1, h2].map(|h| {
                let end = self.bonds[h].g_node;
                let parent = self.required_parallel_parent(end).unwrap_or(end);
                self.g_nodes[parent].pp_class
            });
            if classes[0] != 0 && classes[1] != 0 && classes[0] & !3 == classes[1] & !3 {
                let root = if classes[0] & 3 == classes[1] & 3 { 1 } else { 2 };
                self.set_circle_root_to(d, root, true, 0);
            }
            made += 1;
            flagged.push(x);
            self.flood_equivalence_angles_from(x, &mut flagged, None);
        }
        if made > 0 && self.collect_constraint_loops(p, 2) {
            not_ported("the constraint loop of add_required_parallels", 0x5f_dd30);
        }
    }

    /// Slot 48 (`parent`) of an end of a new PARALLEL in `add_required_parallels` (0x5fdd30): the split parent of
    /// `end`, or `None`. O(log n).
    ///
    /// # Panics
    ///
    /// For an angular child (its own slot 48 is not measured).
    fn required_parallel_parent(&self, end: Id<GNode>) -> Option<Id<GNode>> {
        if self.g_nodes[end].angular.is_some() {
            not_ported("slot 48 of an angular child in add_required_parallels", 0x5f_dd30);
        }
        self.split_nodes.parent.get(&end).copied()
    }

    /// The path of the last command 4 or 7 in `add_required_parallels` (0x5fdd30, 0x5fe0a5 thru 0x5fe6e0) for the new
    /// PARALLEL `d` with the ends e1 (the first bond, +120) and e2. O(n·b) in the nodes and bonds of the two angle
    /// paths.
    ///
    /// 1. P1 and P2 are the split parents of e1 and e2 (slot 48). If one is null, nothing changes.
    /// 2. F1 is P1 if P1 is fixed (+140 is 0), else the end of [`Self::angle_path_to_fixed`] from P1 with a new flag
    ///    and the path S1. F2 is the same for P2 with a second flag and the path S2. Nothing changes if a path finds no
    ///    fixed node, or if F2 is F1.
    /// 3. D1 and D2 are the solved directions of F1 and F2 ([`Self::solved_direction`]). A new
    ///    `DCM2_temp_move_transforms` gets F1, then F2 (`apply_to`, 0x6ff650). A `true` result gives the solved
    ///    direction again (M1 or M2), with the move transform. Else M1 is D1 and M2 is D2.
    /// 4. If one of the two `apply_to` calls gives `true`: four new lines (`DCM2_line`, 0x5c9c10) through the base
    ///    points of e1 and e2 (slot 51 with `true`, read in the moved view) with the directions D1, D2, M1, and M2.
    ///    If `DCM2_dm_line_line_root` (0x38ca10) of (D1, D2) and of (M1, M2) are different, `set_circle_root(r, 1, 0)`
    ///    writes r, the root of (M1, M2).
    /// 5. The destructor of the object takes the move transforms away.
    ///
    /// # Panics
    ///
    /// For an end that is an angular child, and where the reads of the geometries panic.
    fn required_parallel_move_root(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (Some(p1), Some(p2)) = (self.required_parallel_parent(e1), self.required_parallel_parent(e2)) else {
            return;
        };
        let mut s1 = Vec::new();
        let f1 = if self.g_nodes[p1].fixed == FixedState::FIXED {
            p1
        } else {
            match self.angle_path_to_fixed(p1, &mut Vec::new(), &mut s1) {
                Some(f) => f,
                None => return,
            }
        };
        let mut s2 = Vec::new();
        let f2 = if self.g_nodes[p2].fixed == FixedState::FIXED {
            p2
        } else {
            match self.angle_path_to_fixed(p2, &mut Vec::new(), &mut s2) {
                Some(f) => f,
                None => return,
            }
        };
        if f2 == f1 {
            return;
        }
        let d1 = self.solved_direction(f1, &s1);
        let d2 = self.solved_direction(f2, &s2);
        let mut temp = super::temp_move_transforms::TempMoveTransforms::new();
        let moved1 = self.temp_move_apply_to(&mut temp, [Some(f1), None, None, None]);
        let m1 = if moved1 { self.solved_direction(f1, &s1) } else { d1 };
        let moved2 = self.temp_move_apply_to(&mut temp, [Some(f2), None, None, None]);
        let m2 = if moved2 { self.solved_direction(f2, &s2) } else { d2 };
        if moved1 || moved2 {
            let view = self.bond_globals().view;
            let b1 = self.bond_geometry(e1).line_base_point(&view);
            let b2 = self.bond_geometry(e2).line_base_point(&view);
            let angular = self.globals.resolutions.angular;
            let root = |u: d3u::geom::Vec2, v: d3u::geom::Vec2| {
                let line = |point, direction| {
                    crate::construct::geometry::BondGeometry::new(
                        GeometryKind::LINE,
                        crate::model::geometry::GeometryValue::Line { point, direction },
                    )
                    .direction(&view)
                };
                crate::measure::roots::LineRoot::measure(line(b1, u), line(b2, v), angular)
            };
            let before = root(d1, d2);
            let after = root(m1, m2);
            if before != after {
                self.set_circle_root_to(d, after.0, true, 0);
            }
        }
        self.temp_move_release(temp);
    }

    /// `angle_path_to_fixed(g, flag, stack)` (0x5fdb40, the part for a node that is not fixed): a walk in depth
    /// first through PARALLEL (4) and PERPENDICULAR (5) d nodes from `g` to a fixed node (+140 is 0). The result is
    /// that fixed node, or `None`. O(n·b) in the nodes and bonds of the walk.
    ///
    /// `g` gets the flag (`flagged`). The walk reads all bonds of `g` from the head. A bond whose two bonds are passive
    /// (+52 is 1) goes to the next bond, as does a d node of another type and a partner with the flag. A fixed partner
    /// is the result. Else the walk continues from the partner, and a result that is not null is the result. The bond
    /// goes onto `path` after the walk from its partner, thus the bond at the fixed node is the first push.
    fn angle_path_to_fixed(
        &self,
        g: Id<GNode>,
        flagged: &mut Vec<Id<GNode>>,
        path: &mut Vec<Id<Bond>>,
    ) -> Option<Id<GNode>> {
        flagged.push(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            if self.bonds[h].passive && self.bonds[pair].passive {
                continue;
            }
            if !matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 4 | 5) {
                continue;
            }
            let partner = self.bonds[pair].g_node;
            if flagged.contains(&partner) {
                continue;
            }
            let fixed = if self.g_nodes[partner].fixed == FixedState::FIXED {
                Some(partner)
            } else {
                self.angle_path_to_fixed(partner, flagged, path)
            };
            if fixed.is_some() {
                path.push(h);
                return fixed;
            }
        }
        None
    }

    /// `solved_direction(g, stack)` (0x5e0660): the direction of the fixed node `g` (slot 172, `direction(true,
    /// true)`) through the d nodes of the bonds of `path`, from the last push. A PERPENDICULAR turns the direction
    /// (y, −x), and then the circle root 2 of the chirality 1 (+244) of each d node negates it. O(k) in the path.
    fn solved_direction(&self, g: Id<GNode>, path: &[Id<Bond>]) -> d3u::geom::Vec2 {
        let view = self.bond_globals().view;
        let mut v = self.bond_geometry(g).direction(&view);
        for &h in path.iter().rev() {
            let node = &self.d_nodes[self.bonds[h].d_node];
            if node.kind != ConstraintKind::PARALLEL {
                v = d3u::geom::Vec2::new(v.y, -v.x);
            }
            if node.circle_roots[1] == 2 {
                v = -v;
            }
        }
        v
    }

    /// `DCM2_g_node::flood_equivalence_angles(set, h)` (0x5e09f0, the part after the push of `g`): each node that a
    /// chain of PARALLEL (4) and PERPENDICULAR (5) d nodes joins to `g` gets the flag of the set `flagged`. O(n·b) in
    /// the nodes and the bonds of the flood.
    ///
    /// The walk reads all bonds of `g` from the head, other than the bond `from`. A passive bond (+52) of a d node with
    /// no bit 2 of +296 goes to the next bond. A d node with a type that is not 4 or 5 also goes. A partner with the
    /// flag gives the result `true` (a loop of angles), which `add_required_parallels` does not read. A partner with
    /// no flag gets it, and the flood continues from it with the other bond of the d node as `from`. A renormalised d
    /// node (slot 82) goes on only if slot 270 gives `true` ([`Self::renormalise_implies_perpendicular`]).
    ///
    /// # Panics
    ///
    /// Where [`Self::renormalise_implies_perpendicular`] panics.
    fn flood_equivalence_angles_from(
        &self,
        g: Id<GNode>,
        flagged: &mut Vec<Id<GNode>>,
        from: Option<Id<Bond>>,
    ) -> bool {
        let mut looped = false;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == from {
                continue;
            }
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_BETWEEN_FIXED == 0 && self.bonds[h].passive {
                continue;
            }
            if !matches!(self.d_nodes[d].kind.0, 4 | 5) {
                continue;
            }
            if self.split_nodes.renormalised.contains_key(&d) && !self.renormalise_implies_perpendicular(d) {
                continue;
            }
            let pair = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            let partner = self.bonds[pair].g_node;
            if flagged.contains(&partner) {
                looped = true;
                continue;
            }
            flagged.push(partner);
            looped |= self.flood_equivalence_angles_from(partner, flagged, Some(pair));
        }
        looped
    }

    /// `DCM2_split::split_off_two_point(c)` (0x9c1cf0) for the split object `s` of the partition `p`. O(e + b) in
    /// the edges of the component and the bonds of the two nodes.
    ///
    /// 1. [`Self::split_two_point_splittable`] with the result of slot 2 (`translation_only`: `false` for the object
    ///    1, `true` for the objects 2 and 3). A `false` result merges the component ([`Split::merge`]), and nothing
    ///    more occurs.
    /// 2. The top edge of `c` goes off the stack. Its virtual partner gives the two nodes a (+72) and b (+80) of the
    ///    pair. The other component is the component of the partner.
    /// 3. A node that [`Self::split_splittable_geometry`] permits gets its split child
    ///    (`split_all_equivalent`). A node with a fixed state that is not 0 first gets `fixed_node_in_set`
    ///    (task B.5).
    /// 4. [`Self::split_virtual_bond_type`] of the two parents gives the type of the two new d nodes.
    /// 5. Each remaining edge goes off the stack from the top and gets `replace_edge`.
    /// 6. The renormalised d node R1 joins the two parents. Its first bond becomes the bond of the virtual partner
    ///    edge. R2 joins the two children (or the nodes that are not split). `add_two_point` makes the ring R1, R2.
    /// 7. A [`TwoPointMarker`] goes to the head of the resolved list (+128) and to the top of the marker stack. The
    ///    line set object writes 2 into its dword +532. Then `check_split_equivalents` on each split node.
    ///
    /// # Panics
    ///
    /// Where the called functions panic.
    pub fn split_off_two_point(&mut self, p: Id<Partition>, s: &mut Split, c: ComponentId, flags: &mut SplitFlags) {
        let translation = s.kind != SplitKind::WithAngles;
        if !self.split_two_point_splittable(s, c, translation) {
            s.merge(c);
            return;
        }
        let top = s.components[c]
            .edges
            .pop()
            .expect("the component of a split has a top edge (split_off_two_point, 0x9c1cf0)");
        let partner = s.edges[top]
            .partner
            .expect("the top edge of a component of the type 1 is virtual (split_off_two_point, 0x9c1cf0)");
        let other = s.edges[partner]
            .component
            .expect("the virtual partner of the top edge is in a component (split_off_two_point, 0x9c1cf0)");
        let (va, vb) = (s.edges[partner].from, s.edges[partner].to);
        let (a, b) = (s.vertices[va].g, s.vertices[vb].g);
        let (split_a, split_b) = (
            self.split_splittable_geometry(a, translation),
            self.split_splittable_geometry(b, translation),
        );
        let g_new = s.g_new.expect("the split object has its list g_new (+88)");
        let split = |this: &mut Self, g: Id<GNode>, flags: &mut SplitFlags| {
            this.split_all_equivalent(p, g, g_new, flags);
            let parent = if this.g_nodes[g].fixed == FixedState::FIXED {
                g
            } else {
                this.fixed_node_in_set(g, None).unwrap_or(g)
            };
            let child = this.split_child(parent).expect("the split node has its child");
            (parent, child)
        };
        let ((parent_a, child_a), va) = if split_a {
            (split(self, a, flags), Some(va))
        } else {
            ((a, a), None)
        };
        let ((parent_b, child_b), vb) = if split_b {
            (split(self, b, flags), Some(vb))
        } else {
            ((b, b), None)
        };
        let kind = self.split_virtual_bond_type(s, translation, c, other, parent_a, parent_b);
        while let Some(e) = s.components[c].edges.pop() {
            self.replace_edge(s, e, va, vb);
        }
        let list = self.partitions[p].system_dimensions;
        let r1 = self.add_renormalised_bond(parent_a, parent_b, list, kind);
        s.edges[partner].bond = Some(self.d_nodes[r1].bonds[0]);
        let r2 = self.add_renormalised_bond(child_a, child_b, list, kind);
        // `DCM2_renormalise_d_node::add_two_point` (0x40e510): R2 takes the partner of R1, and R1 takes R2.
        let ring = self.split_nodes.renormalised[&r1].partner;
        if let Some(r) = self.split_nodes.renormalised.get_mut(&r2) {
            r.partner = ring;
        }
        if let Some(r) = self.split_nodes.renormalised.get_mut(&r1) {
            r.partner = r2;
        }
        let marker = self.new_two_point_marker(
            p,
            TwoPointMarker {
                split: r2,
                a: child_a,
                b: child_b,
                split_a,
                split_b,
                kind: if s.kind == SplitKind::LineSet {
                    2
                } else {
                    i32::from(translation)
                },
                set: None,
            },
        );
        s.markers.push(marker);
        if split_a {
            self.check_split_equivalents(a);
        }
        if split_b {
            self.check_split_equivalents(b);
        }
    }

    /// The constructor `DCM2_two_point_marker` (0x9b2740) and `DCM2_marker_g_node` (0x6af890): a g node of the type
    /// `NOT_GEOMETRY` at the head of the resolved list of `p`, with no creation number. R2 (+544) and its partner R1
    /// get the marker (+328). Return the marker. O(1).
    pub(super) fn new_two_point_marker(&mut self, p: Id<Partition>, data: TwoPointMarker) -> Id<GNode> {
        let marker = self.new_marker_g_node(p);
        self.split_nodes.markers.insert(marker, data);
        let r1 = self.split_nodes.renormalised[&data.split].partner;
        for d in [data.split, r1] {
            if let Some(r) = self.split_nodes.renormalised.get_mut(&d) {
                r.marker = Some(marker);
            }
        }
        marker
    }

    /// The constructor `DCM2_marker_g_node` (0x6af890) of a marker: a g node of the type `NOT_GEOMETRY` at the head of
    /// the resolved list of `p` (split +128, measured: the argument a5 of `DCM2_split_reducible`), with no creation
    /// number. O(1).
    pub(super) fn new_marker_g_node(&mut self, p: Id<Partition>) -> Id<GNode> {
        let geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, dcm_types::AppPtr::NULL, false);
        let bonds = self.bond_lists.insert(NodeList::new());
        let marker = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, marker, Some(resolved), None);
        marker
    }

    /// Slot 372 (`get_split_g_node(&d)`) of a marker. O(1).
    ///
    /// - `DCM2_one_point_marker::get_split_g_node` (0x9b0760): the child (+544) and no d node.
    /// - `DCM2_two_point_marker::get_split_g_node` (0x9b0a70): the child a (+552) if a is split, else the child b
    ///   (+560) if b is split, else `None`, and the renormalised d node R2 (+544).
    #[must_use]
    pub fn split_g_node(&self, marker: Id<GNode>) -> (Option<Id<GNode>>, Option<Id<DNode>>) {
        if let Some(m) = self.split_nodes.one_point_markers.get(&marker) {
            return (Some(m.child), None);
        }
        let m = self.split_nodes.markers[&marker];
        let g = if m.split_a { Some(m.a) } else { m.split_b.then_some(m.b) };
        (g, Some(m.split))
    }

    /// Slot 370 (`verify_double_bond`) of a marker. A one-point marker has the function of
    /// `DCM2_split_marker_g_node` (0x9b06f0), which gives 0 (measured in `c8_over_defined_rectangle`).
    /// `DCM2_two_point_marker::verify_double_bond()` (0x9b1570) gives 0 if R2 (+544) does not have 2 constraints
    /// (`n_constraints`, slot 64, reads +248). O(1).
    ///
    /// Measured: each call in `c8_polygon`, `c8_rectangle`, and `c8_over_defined_rectangle` has an R2 of the type 0
    /// with 1 row, or a one-point marker, and gives 0. The double bond branch, from the decompiled text only: c1 and
    /// c2 are the ends of R2, and p1 and p2 are the ends of R1. After `try_to_free_radius(c1)`, two active bonds of c1
    /// of the type 43 to c2 give 2 (R2 is one of them). Else the same count for p1 and p2. Else
    /// `resolvable_if_split(c1)` or `resolvable_if_split(p1)` gives 1, and else the result is 2 minus
    /// `DCM2_scale_or_affine(c1, p1)`. Then `reset_freed_radius(c1)`.
    ///
    /// # Panics
    ///
    /// For 2 constraints: the double bond branch needs `&mut self`, thus it is in
    /// [`Self::verify_double_bond_in`].
    #[must_use]
    pub fn verify_double_bond(&self, marker: Id<GNode>) -> i32 {
        if self.split_nodes.one_point_markers.contains_key(&marker) {
            return 0;
        }
        let r2 = self.split_nodes.markers[&marker].split;
        if self.d_nodes[r2].rows != 2 {
            return 0;
        }
        not_ported("verify_double_bond of a double bond", 0x9b_1570)
    }

    /// Slot 370 (`verify_double_bond`) of a marker of the partition `p`, with the double bond branch of
    /// `DCM2_two_point_marker::verify_double_bond()` (0x9b1570). O(n) for `mark_resolved`.
    ///
    /// A marker with no double bond gives the result of [`Self::verify_double_bond`]. For an R2 with 2 constraints:
    /// c1 and c2 are the ends of R2, and p1 and p2 are the ends of its partner R1 (slot 162).
    ///
    /// 1. `try_to_free_radius(c1)` (0x9b13f0, `split_free_radius`).
    /// 2. Two active bonds of c1 of the type 43 whose other end is the second end c2 of R2, from the head, give 2 (R2
    ///    is one of them). Else the same count for p1 and the second end p2 of R1.
    /// 3. Else `resolvable_if_split(c1)` or `resolvable_if_split(p1)` (0x903920, with an alt:
    ///    [`Self::mark_resolved_with_alt`]) gives 1.
    /// 4. Else the result is 2 minus `DCM2_scale_or_affine(c1, p1, null, null, null, null)`
    ///    (`scale_or_affine_searches` with the two starts).
    /// 5. `reset_freed_radius(c1)` (0x9b1270), after each result of the steps 2 thru 4.
    ///
    /// Measured in `x2_comsol_polygon` (step 538, abort 2651): the R2 cn 90 between cn 45 and cn 48, and the R2 cn 82
    /// between cn 39 and cn 40, of the type 43 with 2 rows. For each one, no count gives 2,
    /// `resolvable_if_split(c1)` gives `false`, and `resolvable_if_split(p1)` gives `true`, thus the result is 1.
    ///
    /// # Panics
    ///
    /// Where [`Self::mark_resolved_with_alt`] and the searches of `DCM2_scale_or_affine` panic.
    pub fn verify_double_bond_in(&mut self, p: Id<Partition>, marker: Id<GNode>) -> i32 {
        if self.split_nodes.one_point_markers.contains_key(&marker) {
            return 0;
        }
        let r2 = self.split_nodes.markers[&marker].split;
        if self.d_nodes[r2].rows != 2 {
            return 0;
        }
        let r1 = self.split_nodes.renormalised[&r2].partner;
        let (c1, c2) = self.split_d_ends(r2);
        let (p1, p2) = self.split_d_ends(r1);
        self.split_free_radius(c1, true);
        let two_translation_bonds = |this: &Self, a: Id<GNode>, b: Id<GNode>| {
            this.split_active_bonds(a)
                .into_iter()
                .filter(|&h| {
                    this.bond_partner_g(h) == b && this.d_nodes[this.bonds[h].d_node].kind.0 == TRANSLATION_BOND
                })
                .nth(1)
                .is_some()
        };
        let result = if two_translation_bonds(self, c1, c2) || two_translation_bonds(self, p1, p2) {
            2
        } else if self.resolvable_if_split(p, c1) || self.resolvable_if_split(p, p1) {
            1
        } else {
            2 - i32::from(self.scale_or_affine_searches(&[c1, p1], None))
        };
        self.split_free_radius(c1, false);
        result
    }

    /// The type that `DCM2_d_node::measured_value` (slot 92, 0x409f90) measures for the d node `d`: DISTANCE for a
    /// renormalised d node of the type 43, else the type of `d`. O(1).
    ///
    /// A renormalised d node has no own slot 92. Its type 43 is not 0 or 38, thus slot 92 calls `DCM2_dm_distance`
    /// (0x395570) with the circle root +244, as a DISTANCE does, also between two circles. Measured in `c8_rectangle`
    /// (step 85): the value of a type 43 between two points is the value of the DISTANCE between the same points
    /// (2.0017828312112855). The measure of a DISTANCE between two circles is the part of the caller.
    #[must_use]
    pub fn measured_kind(&self, d: Id<DNode>) -> ConstraintKind {
        let kind = self.d_nodes[d].kind;
        if kind.0 != TRANSLATION_BOND || !self.split_nodes.renormalised.contains_key(&d) {
            return kind;
        }
        ConstraintKind::DISTANCE
    }

    /// The two ends of the d node `d`: the g nodes of its first and second bond. O(1).
    pub(super) fn split_d_ends(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        (self.bonds[h1].g_node, self.bonds[h2].g_node)
    }

    /// `try_to_free_radius(g, flag)` (0x9b13f0) with `free`, and `reset_freed_radius(g, flag)` (0x9b1270) without it.
    /// O(n·b) in the nodes and the bonds of the class of `g`.
    ///
    /// The two functions have the same walk: `g` gets the flag of the call, then each of the first n radius bonds
    /// (+176, n the counter +16 at each read) whose r node is renormalised (slot 82) gets slot 164
    /// ([`Self::renormalise_set_preview_free_flags`]) or slot 165 ([`Self::renormalise_reset_preview_free_flags`]).
    /// Then each of the first n bonds from the head with a splitting equivalence, no second visit
    /// ([`EquivalentWalk::second_visit`]), and a partner with no flag of the call gives the walk of the partner. The
    /// flag of the call leaves `g` at the end, thus only the nodes of the path have it.
    ///
    /// # Panics
    ///
    /// For a d node that keeps the flag of `second_visit` after the walk (refer to [`Self::split_all_equivalent`]):
    /// task B.5.
    fn split_free_radius(&mut self, g: Id<GNode>, free: bool) {
        let mut walk = EquivalentWalk::default();
        self.split_free_radius_walk(g, free, &mut walk);
        if !walk.visited.is_empty() {
            not_ported(
                "try_to_free_radius with a d node that keeps the flag of second_visit",
                0x9b_13f0,
            );
        }
    }

    /// The recursion of [`Self::split_free_radius`]. O(n·b) in the class.
    fn split_free_radius_walk(&mut self, g: Id<GNode>, free: bool, walk: &mut EquivalentWalk) {
        walk.path.push(g);
        if let Some(list) = self.g_nodes[g].radius_bonds {
            let mut next = self.radius_bond_lists[list].head();
            let mut i = 0;
            while i < self.g_nodes[g].radius_bond_counts.0[0] {
                let Some(h) = next else { break };
                next = self.radius_bonds[h].links.next();
                let r = self.radius_bonds[h].r_node;
                if self.r_renormalised(r) {
                    if free {
                        self.renormalise_set_preview_free_flags(r);
                    } else {
                        self.renormalise_reset_preview_free_flags(r);
                    }
                }
                i += 1;
            }
        }
        let mut next = self.bond_lists[self.g_nodes[g].bonds].head();
        let mut i = 0;
        while i < self.g_nodes[g].bond_counts.0[0] {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            let d = self.bonds[h].d_node;
            let partner = self.bond_partner_g(h);
            if self.splitting_equivalence(d) && !walk.second_visit(d) && !walk.path.contains(&partner) {
                self.split_free_radius_walk(partner, free, walk);
            }
            i += 1;
        }
        walk.path.pop();
    }

    /// `DCM2_g_node::resolvable_if_split()` (0x903920). O(n) for `mark_resolved`.
    ///
    /// `worth_splitting` (slot 179, 0x8fed00) gives 1. The result is `false` if `mark_resolved(&alt, false, true)`
    /// (slot 178, with an alt: [`Self::mark_resolved_alt`]) gives 0, or if the resolvable type (+288) is 2. Then:
    ///
    /// 1. Without `resolve_singular_subsystems`: `ensure_s_index_set` of the alt, and `false` for a singular s index
    ///    of the alt (with the angular resolution, or 1e-8 with `solving_for_foa` of the system of the alt).
    /// 2. In the singular mode (the manager globals byte +251): `ensure_s_index_set` of the alt, and the result is
    ///    `true` only if the s index of the alt is not low.
    /// 3. Else the result is `true`.
    ///
    /// # Panics
    ///
    /// Where [`Self::mark_resolved_alt`] and the s index of the alt panic.
    fn resolvable_if_split(&mut self, p: Id<Partition>, g: Id<GNode>) -> bool {
        let (level, alt) = self.mark_resolved_alt(p, g, false, true);
        if level == 0 || self.g_nodes[g].resolvable_type == 2 {
            return false;
        }
        if !self.split_resolve_singular(g) {
            self.ensure_s_index_set(alt);
            let foa = self.solving_for_foa(self.partition_of(alt));
            if self.node_s_index(alt).singular(self.globals.resolutions.angular, foa) {
                return false;
            }
        }
        if self.globals.singular_mode {
            self.ensure_s_index_set(alt);
            return !self.node_s_index(alt).low();
        }
        true
    }

    /// `resolvable_at_split(g, other)` (0x9b17e0): `try_to_free_radius(g)` ([`Self::split_free_radius`]). Then
    /// `rigid_copy_base` (slot 304) gives null, thus the result is [`Self::resolvable_if_split`] of `g` or of
    /// `other`. The node data of the slice has no offset node (slot 12), thus no regenerated parametric test
    /// follows. Then `reset_freed_radius(g)`. O(n).
    pub(super) fn resolvable_at_split(&mut self, p: Id<Partition>, g: Id<GNode>, other: Id<GNode>) -> bool {
        self.split_free_radius(g, true);
        let result = self.resolvable_if_split(p, g) || self.resolvable_if_split(p, other);
        self.split_free_radius(g, false);
        result
    }

    /// The test of `DCM2_two_point_marker::verify` (0x9b2120, the decompiled lines 50 thru 68 and 164 thru 170) with
    /// `solving_for_foa`: two points p1 and p2 that are concentric (`DCM2_geometries_concentric` with the linear
    /// resolution), or two lines that are parallel (`DCM2_geometries_parallel` with the angular resolution). A point
    /// and a geometry of a different type give `false`. O(1).
    fn foa_split_parents_degenerate(&self, p1: Id<GNode>, p2: Id<GNode>) -> bool {
        use super::failure::rig::{geometries_concentric, geometries_parallel};
        let view = self.bond_globals().view;
        let (k1, k2) = (self.geometry(p1).kind.0, self.geometry(p2).kind.0);
        let (a, b) = (self.bond_geometry(p1), self.bond_geometry(p2));
        let resolutions = &self.globals.resolutions;
        if k1 == 0 && k2 == 0 {
            geometries_concentric(&a, &b, resolutions.linear, &view)
        } else {
            k1 == 1 && k2 == 1 && geometries_parallel(&a, &b, resolutions.angular, &view)
        }
    }

    /// `DCM2_two_point_marker::verify(list, sets)` (slot 369, 0x9b2120) of `marker`. O(n²) for the searches.
    ///
    /// R2 (+544) joins the children c1 and c2, and its partner R1 joins the parents p1 and p2. With `solving_for_foa`,
    /// two parents that `foa_split_parents_degenerate` accepts give `false`. Two lines at +552 and +560 give
    /// `true` (`LABEL_22`). Else:
    ///
    /// 1. If a is split and c1 is not p1: `resolvable_at_split(c1, p1)`. A `true` result gives `true` if b is not
    ///    split or if it is the second result. Else, if b is split and c2 is not p2: `resolvable_at_split(c2, p2)`.
    /// 2. With no `true` result (`LABEL_11`): `DCM2_scale_or_affine(c1, p1, c2, p2, sets)`. A `false` result gives
    ///    `false` if a split node (+552 or +560) is c1 or c2, else `true`, and the function returns at once.
    /// 3. `LABEL_22` with a list: [`Self::move_splitting_equivalent`] on c1 and p1 if a is split, then on c2 and p2 if
    ///    b is split. The result is `true`.
    ///
    /// The regenerated parametric tests give `false` in the slice.
    ///
    /// # Panics
    ///
    /// Where the called functions panic.
    pub fn verify_two_point(
        &mut self,
        p: Id<Partition>,
        marker: Id<GNode>,
        list: Option<Id<NodeList<GNode>>>,
        sets: VerifySets<'_>,
    ) -> bool {
        let m = self.split_nodes.markers[&marker];
        let r1 = self.split_nodes.renormalised[&m.split].partner;
        let (c1, c2) = self.split_d_ends(m.split);
        let (p1, p2) = self.split_d_ends(r1);
        if self.solving_for_foa(p) && self.foa_split_parents_degenerate(p1, p2) {
            return false;
        }
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !(line(m.a) && line(m.b)) {
            let mut found = None;
            if m.split_a && p1 != c1 {
                let first = self.resolvable_at_split(p, c1, p1);
                if !m.split_b || first || c2 == p2 {
                    found = Some(first);
                }
            } else if !m.split_b || c2 == p2 {
                found = Some(false);
            }
            let found = match found {
                Some(found) => found,
                None => self.resolvable_at_split(p, c2, p2),
            };
            if !found {
                self.split_free_radius(c1, true);
                self.split_free_radius(c2, true);
                let scalable = self.scale_or_affine([c1, p1, c2, p2], sets);
                self.split_free_radius(c1, false);
                self.split_free_radius(c2, false);
                if !scalable {
                    // The return of the decompiled lines 133 to 144: no move of the classes.
                    let hit = |x: Id<GNode>| x == c2 || x == c1;
                    let a_off = !m.split_a || hit(m.a);
                    return !(a_off && (!m.split_b || hit(m.b)));
                }
            }
        }
        // `LABEL_22`: with a list, the classes of the split side go to the list.
        if let Some(list) = list {
            if m.split_a {
                self.move_splitting_equivalent(c1, list);
                self.move_splitting_equivalent(p1, list);
            }
            if m.split_b {
                self.move_splitting_equivalent(c2, list);
                self.move_splitting_equivalent(p2, list);
            }
        }
        true
    }

    /// `DCM2_scale_or_affine(c1, p1, c2, p2, sets)` (0x95a4d0): a scalable search from each of the four nodes that no
    /// search found, then an affine search from each of the four nodes. Refer to
    /// [`Self::scale_or_affine_searches`]. O(n²).
    fn scale_or_affine(&self, starts: [Id<GNode>; 4], sets: VerifySets<'_>) -> bool {
        self.scale_or_affine_searches(&starts, sets.map(|(a5, a6)| [a5, a6]))
    }

    /// `DCM2_two_point_marker::unsplit_and_erase()` (slot 371, 0x9b0cc0): `DCM2_renormalise_d_node::unsplit`
    /// (0x40e540) on R2, then the erase of the marker (slot 21). O(b) in the bonds of the four nodes.
    ///
    /// `unsplit` finds the d node of the ring whose marker has it as `split_d_node`: R2. Then each child that is not
    /// its parent gets `DCM2_g_node::unsplit(parent)` (slot 253, `unsplit_child`), first the child of R2's
    /// first bond. Then R1 and R2 go (slot 21, `erase_between_fixed`).
    ///
    /// A one-point marker gets `unsplit_and_erase_one_point` (0x9b1de0).
    ///
    /// # Panics
    ///
    /// Where `unsplit_child` (0x9af9e0) panics.
    pub fn unsplit_and_erase(&mut self, marker: Id<GNode>) {
        if self.split_nodes.one_point_markers.contains_key(&marker) {
            self.unsplit_and_erase_one_point(marker);
            return;
        }
        let m = self.split_nodes.markers[&marker];
        let r2 = m.split;
        let r1 = self.split_nodes.renormalised[&r2].partner;
        let (c1, c2) = self.split_d_ends(r2);
        let (p1, p2) = self.split_d_ends(r1);
        for (child, parent) in [(c1, p1), (c2, p2)] {
            if child != parent {
                self.unsplit_child(child, parent);
            }
        }
        for d in [r1, r2] {
            self.split_nodes.renormalised.remove(&d);
            self.split_nodes.renormalised_ends.remove(&d);
            self.erase_between_fixed(d);
        }
        self.split_nodes.markers.remove(&marker);
        self.erase_plain_g_node(marker);
    }

    /// `DCM2_one_point_marker::unsplit_and_erase()` (slot 371, 0x9b1de0): the child c (+544) goes back into its
    /// parent (slot 48) with `DCM2_g_node::unsplit` (slot 253, [`Self::unsplit_child`]). Then the erase of the marker
    /// (slot 21). O(b) in the bonds of the two classes.
    ///
    /// The original also undoes the offset base of c (slot 13 of the node data +120) and erases the renormalised d
    /// node of the marker (+552, slot 162 and slot 21) if that base is not c. Slot 13 gives c in the port (refer to
    /// [`Self::split_off_one_point`]), thus the marker has no renormalised d node.
    fn unsplit_and_erase_one_point(&mut self, marker: Id<GNode>) {
        let child = self.split_nodes.one_point_markers[&marker].child;
        let parent = *self
            .split_nodes
            .parent
            .get(&child)
            .expect("the child of a one-point marker has its parent (slot 48)");
        self.unsplit_child(child, parent);
        self.split_nodes.one_point_markers.remove(&marker);
        self.erase_plain_g_node(marker);
    }

    /// `DCM2_split_child_data::unsplit(parent)` (0x9af9e0) of `child`: the nodes of the splitting equivalence class of
    /// the child go back into the nodes of the class of `parent`. O(n·b) in the nodes and the bonds of the two
    /// classes.
    ///
    /// A child that is `parent` does nothing, and the child of a set (the type bits 0x4000380) gets
    /// [`Self::unsplit_set`]. Each other child:
    ///
    /// 1. If `parent` is not the parent of the child (the split data +24), the original (slot 62) of the parent of
    ///    the child and the original of `parent` must be the same node, else nothing occurs. A later split can move
    ///    the bond of R1 from the parent to a child of the parent, thus R1 can give such a node (measured in
    ///    `x2_comsol_polygon`, step 538: the child cn 42 of cn 29 goes back into cn 45, a child of cn 29).
    /// 2. The child is free (+140 is 2), thus the fixed state of `parent` does not change.
    /// 3. The two classes (`get_splitting_equivalent`, [`Self::split_equivalent_class`]) are two stacks with the
    ///    last node at the top. The top node c of the class of the child and the top node of the class of `parent`
    ///    go off the stacks. [`Self::unsplit_partner`] gives the node p for c, and c goes back into p
    ///    ([`Self::unsplit_member`]). The walk stops when one stack is empty.
    /// 4. The flood of `flood_equivalence_angles(flag, false, null)` (0x5edbc0) from the last p, then the same flood
    ///    with `true`, which removes the flags. A loop of angles in the flood gives `check_line_set_parallels(p,
    ///    list, false)` ([`Self::check_line_set_parallels`]).
    ///
    /// # Panics
    ///
    /// For a frozen child (`set_fixed_state`), and where [`Self::unsplit_set`], [`Self::unsplit_member`], and
    /// [`Self::check_line_set_parallels`] panic: task B.5.
    pub(super) fn unsplit_child(&mut self, child: Id<GNode>, parent: Id<GNode>) {
        let direct = *self
            .split_nodes
            .parent
            .get(&child)
            .expect("a split child has its parent (DCM2_split_child_data +24)");
        if parent == child {
            return;
        }
        if self.geometry(child).type_bit & SET_TYPE_BITS != 0 {
            self.unsplit_set(child, parent);
            return;
        }
        if parent != direct && self.split_original(direct) != self.split_original(parent) {
            return;
        }
        if self.g_nodes[child].fixed == FixedState::FROZEN {
            not_ported("DCM2_split_child_data::unsplit of a frozen child", 0x9a_f9e0);
        }
        let mut children = self.split_equivalent_class(child);
        let mut parents = self.split_equivalent_class(parent);
        let mut last = parent;
        while let Some(c) = children.pop() {
            let Some(top) = parents.pop() else {
                break;
            };
            let p = self.unsplit_partner(c, top, &mut parents);
            self.unsplit_member(c, p);
            last = p;
        }
        if self.flood_equivalence_angles(last) {
            self.check_line_set_parallels(last, false);
        }
    }

    /// The node p of the class of the parent for the node c of the class of the child in
    /// `DCM2_split_child_data::unsplit` (0x9af9e0, decompiled lines 328 to 375). `top` is the node that the walk
    /// took off the top of `parents`. O(n) in the stack.
    ///
    /// If the original (slot 62) of `top` is the original of c, the result is `top`. Else `top` goes back on the
    /// stack, and the search goes down the stack from the top (the index 0 is `top`) to the first node with the
    /// original of c. That node stays on the stack. If no node has the original of c, the result is the bottom node
    /// of the stack.
    fn unsplit_partner(&self, c: Id<GNode>, top: Id<GNode>, parents: &mut Vec<Id<GNode>>) -> Id<GNode> {
        let original = self.split_original(c);
        if self.split_original(top) == original {
            return top;
        }
        parents.push(top);
        parents
            .iter()
            .rev()
            .copied()
            .find(|&p| self.split_original(p) == original)
            .unwrap_or(parents[0])
    }

    /// The step of `DCM2_split_child_data::unsplit` (0x9af9e0, decompiled lines 376 to 551) for one node c of the
    /// class of the child and its node p of the class of the parent. O(b) in the bonds of c and p.
    ///
    /// 1. The head of the bond list of p, if p has an active bond.
    /// 2. Each bond at the head of the list of c:
    ///    - An active bond of a splitting equivalence: the d node goes (`DCM2_depth_root_seed_list::erasing`,
    ///      [`Self::erase_depth_seeds`], then slot 21). Measured: the copies of `copy_bond`.
    ///    - A system PARALLEL with the bit 3 of +296 (`add_required_parallels`), no bit 12, not in the auto dimension
    ///      list (+2912, empty in the port), and ends of one identity class (+144, not 0): the d node goes in the same
    ///      way. It is a system d node of the system dimension list (+144).
    ///    - Each other bond moves to p (`DCM2_split::move_h_to_g_node`, 0x9bef00), and a reference (+256 or +264) of
    ///      the d node to c becomes p ([`Self::unsplit_reference`]).
    /// 3. The head of step 1 goes to the head again.
    /// 4. The r node of the head of the radius bonds (+176) of c, until the list is empty: a renormalised r node
    ///    (slot 82) gets slot 159 (`renormalise_r_node`, 0x944710, the node itself) and
    ///    [`Self::renormalise_remove_and_erase`]. The loop of the original reads the head again after each step, thus
    ///    an r node that is not renormalised stops it never.
    /// 5. c leaves the children of its parent. Each child of c (`child(k)` from the index 0) gets p as its parent
    ///    (`DCM2_split_child_data::set_parent`, 0x9b0670) and goes to the index 0 of the children of p
    ///    (`add_child`, 0x9ae2e0). A reference to c of the d node of each bond of the child becomes p
    ///    ([`Self::unsplit_child_reference`]). c has no active cf node. Then the erase (slot 21) of c.
    ///
    /// # Panics
    ///
    /// For a radius bond of c whose r node is not renormalised (the loop of the original does not stop), for the
    /// erase of an application d node, and for the dependents of a spline (the types 15 and 24): task B.5.
    fn unsplit_member(&mut self, c: Id<GNode>, p: Id<GNode>) {
        let head = if self.g_nodes[p].bond_counts.0[0] > 0 {
            self.bond_lists[self.g_nodes[p].bonds].head()
        } else {
            None
        };
        while let Some(h) = self.bond_lists[self.g_nodes[c].bonds].head() {
            let d = self.bonds[h].d_node;
            if (!self.bonds[h].passive && self.splitting_equivalence(d)) || self.split_required_parallel(d) {
                if !self.d_nodes[d].app.is_null() {
                    not_ported(
                        "the erase of an application d node in DCM2_split_child_data::unsplit",
                        0x9a_f9e0,
                    );
                }
                let partition = self.partition_of(p);
                self.erase_depth_seeds(partition, d);
                self.split_nodes.copies.remove(&d);
                self.erase_between_fixed(d);
                continue;
            }
            if matches!(self.d_nodes[d].kind.0, 15 | 24) {
                self.split_set_control_point(h);
            }
            self.move_bond_to_g_node(h, p);
            self.unsplit_reference(d, h, c, p);
        }
        if let Some(head) = head {
            move_to_head(&mut self.bonds, &mut self.bond_lists, head);
        }
        while let Some(list) = self.g_nodes[c].radius_bonds
            && let Some(h) = self.radius_bond_lists[list].head()
        {
            let r = self.radius_bonds[h].r_node;
            if !self.r_renormalised(r) {
                not_ported(
                    "DCM2_split_child_data::unsplit with a radius bond that is not renormalised",
                    0x9a_f9e0,
                );
            }
            self.renormalise_remove_and_erase(r);
        }
        if let Some(parent) = self.split_nodes.parent.remove(&c)
            && let Some(children) = self.split_nodes.children.get_mut(&parent)
        {
            children.retain(|&x| x != c);
        }
        for k in self.split_nodes.children.remove(&c).unwrap_or_default() {
            self.split_nodes.parent.insert(k, p);
            self.split_nodes.children.entry(p).or_default().insert(0, k);
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[k].bonds) {
                self.unsplit_child_reference(self.bonds[h].d_node, c, p);
            }
        }
        self.erase_plain_g_node(c);
    }

    /// The reference of the d node `d` after the move of its bond `h` from the child `c` to `p` in
    /// `DCM2_split_child_data::unsplit` (0x9af9e0, decompiled lines 439 to 446): if `h` is the first bond (+120) and
    /// the reference +256 is `c`, +256 becomes `p`. Else if `h` is the second bond and +264 is `c`, +264 becomes `p`.
    /// O(log n).
    ///
    /// The port keeps a reference only where [`Self::initial_g_node`] does not compute it from the parents: the
    /// moved bonds ([`SplitNodes::moved_refs`]) and the renormalised d nodes ([`SplitNodes::renormalised_ends`]).
    /// Measured in the CAD model 15088: the unsplit of a marker in `resolve_more` of `DCM_degree_of_singularity` erases
    /// a child that two renormalised d nodes of other markers have as their end. `DCM_underdefined_dof` then reads
    /// their references.
    fn unsplit_reference(&mut self, d: Id<DNode>, h: Id<Bond>, c: Id<GNode>, p: Id<GNode>) {
        let index = usize::from(self.d_nodes[d].bonds[0] != h);
        if self.stored_reference(d, index) == Some(c) {
            self.set_stored_reference(d, index, p);
        }
    }

    /// The step of `DCM2_split_child_data::unsplit` (0x9af9e0, decompiled lines 525 thru 543) for each bond of a
    /// child of the erased child `c`: if the reference +256 of its d node is `c`, +256 becomes `p`, else if +264 is
    /// `c`, +264 becomes `p`. Only a stored reference (refer to [`Self::unsplit_reference`]) can change. O(log n).
    fn unsplit_child_reference(&mut self, d: Id<DNode>, c: Id<GNode>, p: Id<GNode>) {
        if self.stored_reference(d, 0) == Some(c) {
            self.set_stored_reference(d, 0, p);
        } else if self.stored_reference(d, 1) == Some(c) {
            self.set_stored_reference(d, 1, p);
        }
    }

    /// The stored reference of the bond `index` (0 for +256, 1 for +264) of `d`, in the sequence of
    /// [`Self::initial_g_node`]: the reference of a moved bond, else the end of a renormalised d node. O(log n).
    fn stored_reference(&self, d: Id<DNode>, index: usize) -> Option<Id<GNode>> {
        let h = self.d_nodes[d].bonds[index];
        if let Some(&reference) = self.split_nodes.moved_refs.get(&h) {
            return Some(reference);
        }
        self.split_nodes.renormalised_ends.get(&d).map(|ends| ends[index])
    }

    /// Write `g` into the stored reference of the bond `index` of `d` (refer to [`Self::stored_reference`]). O(log n).
    fn set_stored_reference(&mut self, d: Id<DNode>, index: usize, g: Id<GNode>) {
        let h = self.d_nodes[d].bonds[index];
        if let Some(reference) = self.split_nodes.moved_refs.get_mut(&h) {
            *reference = g;
        } else if let Some(ends) = self.split_nodes.renormalised_ends.get_mut(&d) {
            ends[index] = g;
        }
    }

    /// The test of `DCM2_split_child_data::unsplit` (0x9af9e0, decompiled lines 400 to 416) for a d node that is not
    /// an active splitting equivalence: a PARALLEL that is a system d node (slot 129), not an auto constraint
    /// (`auto_constraint`, 0x409de0: the list +2912, which is empty in the port), with ends of one identity class
    /// (+144, more than 0), with no bit 12 and with the bit 3 of +296. O(1).
    fn split_required_parallel(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.kind != ConstraintKind::PARALLEL || !self.d_system(d) {
            return false;
        }
        let [h1, h2] = node.bonds;
        let class = self.g_nodes[self.bonds[h1].g_node].identity_class;
        class > 0
            && class == self.g_nodes[self.bonds[h2].g_node].identity_class
            && node.flags & 0x1000 == 0
            && node.flags & D_REQUIRED_PARALLEL != 0
    }

    /// `DCM2_g_node::flood_equivalence_angles(flag, false, null)` (0x5edbc0), then the same call with `true`, which
    /// removes the flags: the flood of [`Self::flood_equivalence_angles_from`] from `g`. The result is `true` if the
    /// flood gets to a node with the flag (a loop of angles). O(n·b) in the nodes and the bonds of the flood.
    fn flood_equivalence_angles(&self, g: Id<GNode>) -> bool {
        let mut flagged = vec![g];
        self.flood_equivalence_angles_from(g, &mut flagged, None)
    }

    /// `DCM2_renormalise_d_node::implies_perpendicular()` (slot 270, 0x416b00) of the renormalised d node `d`. O(n + b)
    /// in the nodes and the bonds of the walk.
    ///
    /// 1. Ends g1 and g2 that are not two lines, or a type that is not 5 (PERPENDICULAR), give `false`.
    /// 2. Two fixed lines (+140 is 0) that are not dragged directly (`being_dragged_directly(false)`) give `true`.
    /// 3. Else a `DCM2_find_perpendicular_data` with the second end of the partner of `d` (+312) as its target. g1
    ///    and g2 get the flag of the data, and the walk `all_connected(start, data, null, true, false)` starts from the
    ///    first end of the partner ([`Self::find_perpendicular_walk`]). The result is the byte +40: the walk got to
    ///    the target.
    ///
    /// # Panics
    ///
    /// Where [`Self::find_perpendicular_walk`] panics.
    fn renormalise_implies_perpendicular(&self, d: Id<DNode>) -> bool {
        let (g1, g2) = self.split_d_ends(d);
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !line(g1) || !line(g2) || self.d_nodes[d].kind != ConstraintKind::PERPENDICULAR {
            return false;
        }
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FIXED && !self.being_dragged_directly(g, false);
        if fixed(g1) && fixed(g2) {
            return true;
        }
        let partner = self.split_nodes.renormalised[&d].partner;
        let (start, target) = self.split_d_ends(partner);
        let mut walked = BTreeSet::from([g1, g2]);
        let mut found = false;
        self.find_perpendicular_walk(start, target, None, &mut walked, &mut found);
        found
    }

    /// The walk of `DCM2_g_node_util::all_connected` (0x60cc00, `DCM2_g_node_data::all_connected`, 0x5df9b0) with a
    /// `DCM2_find_perpendicular_data` (vtable 0xd8c398). `walked` holds the nodes with the flag of the data. O(n + b)
    /// in the nodes and the bonds of the walk.
    ///
    /// A node with the flag stops the walk. Else the node gets the flag and `g_hit` (0x26b850): the target sets
    /// `found` and stops, and each other node goes on (`my_set` is null in the port). Then:
    ///
    /// 1. `all_con_hn` (0x5df770): each bond from the head other than `arriving`. `d_hit` (0x26a1a0) needs a d node
    ///    with the bit 2 of +296 or two active bonds, that is not renormalised (slot 82), of the type 4 or 5. A hit
    ///    walks to the node of the other bond, with that bond as the arriving bond.
    /// 2. The children, the parent, the position-only partner, the computing object, the set, the renormalise r
    ///    nodes, and the cf nodes: the slots of the data give 0. The radius bonds have no variable and no equal size.
    ///    The offset list (+192) is null in the port.
    /// 3. Each bond of the list from the head with a renormalised d node: `renormalised_bond_hit` (0x26a1f0) of a
    ///    type 5 gives the end of the partner (slot 162) on the same side (the second end for the second bond), and
    ///    the walk goes to it with no arriving bond.
    ///
    /// # Panics
    ///
    /// For a curve length with its two ends on one node (task B.5). A d node internal to a set gives no `d_hit`
    /// ([`Self::all_con_hn_skips`]). A d node with a variable walks no more: slot 7 of the data gives 0.
    fn find_perpendicular_walk(
        &self,
        g: Id<GNode>,
        target: Id<GNode>,
        arriving: Option<Id<Bond>>,
        walked: &mut BTreeSet<Id<GNode>>,
        found: &mut bool,
    ) {
        if !walked.insert(g) {
            return;
        }
        if g == target {
            *found = true;
            return;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        for &h in &bonds {
            if Some(h) == arriving {
                continue;
            }
            let d = self.bonds[h].d_node;
            let variable = self.v_variable_g(super::nodes::VNode::D(d)).is_some();
            if self.all_con_hn_skips(g, d, variable) {
                continue;
            }
            // After `d_hit`, the cf node (+128) of a d node with a variable goes to slot 7 (+56) of the data, which a
            // `DCM2_find_perpendicular_data` does not override: `xor eax, eax` (0x269b00), thus no walk. Measured with
            // `gdb` in the `wide` session 7855. A d node with a variable also skips the equal size of an internal
            // equal dimension.
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let node = &self.d_nodes[d];
            let active = !self.bonds[h].passive && !self.bonds[pair].passive;
            let hit = (node.flags & D_BETWEEN_FIXED != 0 || active)
                && !self.split_nodes.renormalised.contains_key(&d)
                && matches!(node.kind.0, 4 | 5);
            if !hit {
                continue;
            }
            let partner = self.bonds[pair].g_node;
            if partner != g {
                self.find_perpendicular_walk(partner, target, Some(pair), walked, found);
            } else if node.kind.0 == 25 {
                not_ported(
                    "all_con_hn of a curve length on one node (DCM2_find_perpendicular_data)",
                    0x5d_f770,
                );
            }
        }
        for &h in &bonds {
            let d = self.bonds[h].d_node;
            let Some(r) = self.split_nodes.renormalised.get(&d) else {
                continue;
            };
            if self.d_nodes[d].kind != ConstraintKind::PERPENDICULAR {
                continue;
            }
            let (first, second) = self.split_d_ends(r.partner);
            let next = if self.d_nodes[d].bonds[1] == h { second } else { first };
            self.find_perpendicular_walk(next, target, None, walked, found);
        }
    }

    /// `DCM2_g_node::erase()` (slot 21, 0x5fb5b0) of a split child or a marker with no bond: the node leaves its
    /// list, its type nodes leave their classes ([`Self::remove_type_nodes`]), and the erase frees the bond list, the
    /// geometry (a copy, which does not touch the original), and the node. Slot 55 gives 1 for these nodes, thus no
    /// `erasing` notice and no `erased_node` callback occur. O(t·m) in the type nodes and their classes.
    ///
    /// # Panics
    ///
    /// If a bond is still on the node.
    pub(super) fn erase_plain_g_node(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a split child or a marker with a bond (0x5fb5b0) comes with task B.5"
        );
        self.remove_type_nodes(g);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the node is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
        self.split_nodes.positioned.remove(&g);
    }

    /// The members of the ring of the renormalised d node `d` (+312) whose byte +320 is set, from `start` until the
    /// walk comes back to `d`. O(r) in the ring.
    fn active_ring_members(&self, d: Id<DNode>, start: Id<DNode>) -> Vec<Id<DNode>> {
        let ring = &self.split_nodes.renormalised;
        let mut found = Vec::new();
        let mut x = start;
        loop {
            if ring[&x].active {
                found.push(x);
            }
            x = ring[&x].partner;
            if x == d {
                return found;
            }
        }
    }

    /// The member of `passify_transient_bonds` (slot 271, 0x401c40) and of `restore_subgraph` (slot 62, 0x402240) of
    /// the renormalised d node `d`: `d` if it is `defining` (slot 164, 0x3fe4e0 reads the byte +320), else its
    /// partner (+312, slot 162) if the partner is `defining`, else `None`. Then the slot 271 makes the two bonds of the
    /// member passive, and the slot 62 makes them active (slot 53, the base `make_active`). O(1).
    #[must_use]
    pub fn renormalised_transient_member(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        let ring = &self.split_nodes.renormalised;
        if ring[&d].active {
            return Some(d);
        }
        let partner = ring[&d].partner;
        ring[&partner].active.then_some(partner)
    }

    /// `DCM2_renormalise_d_node::free_subgraph()` (slot 61, 0x3fe470) of the renormalised d node `d`: the byte +320
    /// becomes 0. If exactly one other member of the ring has the byte +320, that member gets slot 58
    /// (`DCM2_d_node::prune(11)`, 0x4145f0): with no helper object (+288) and no t nodes, the status 11 and two
    /// passive bonds. O(r) in the ring.
    ///
    /// Measured with `gdb` in the step 538 of `x2_comsol_polygon` (the abort counts 2694, 2699, 2703, 2707, and 2712):
    /// each ring has two members, and the partner gets the prune.
    ///
    /// # Panics
    ///
    /// For the t nodes of the prune (task K.6c), and for a helper object (+288, task B.4).
    pub fn renormalised_free_subgraph(&mut self, d: Id<DNode>) {
        let partner = {
            let data = self
                .split_nodes
                .renormalised
                .get_mut(&d)
                .expect("the d node is a renormalised d node");
            data.active = false;
            data.partner
        };
        if partner == d {
            return;
        }
        let [x] = self.active_ring_members(d, partner)[..] else {
            return;
        };
        let p = self.partition_of_d(x);
        assert!(
            !self.use_t_nodes(p),
            "the t nodes of DCM2_d_node::prune (0x4145f0) from DCM2_renormalise_d_node::free_subgraph (0x3fe470) come \
             with task K.6c"
        );
        assert!(
            self.d_nodes[x].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a renormalised d node with a helper object (+288) comes with task B.4"
        );
        self.prune_without_t_nodes(x, crate::model::status::NodeStatus::Resolved);
    }

    /// `DCM2_renormalise_d_node::move_dependent(U)` (slot 63, 0x3fe920) of the renormalised d node `d`: if exactly one
    /// member of the ring (with `d`) has the byte +320, slot 177 (`move_now_resolvable_to_unknown_list`) of the graph
    /// node (`DCM2_h_node::graph_node`: the set of a member) of its first bond (+120) and then of its pair bond (+64),
    /// each if its status is not 11. O(r + b) in the ring and the bonds of the two g nodes.
    ///
    /// Measured with `gdb` in the step 538 of `x2_comsol_polygon`: at the abort count 2694, the move of the renormalised
    /// d node with the creation number 69 puts the points 26 and 29 into the unknown list. In the `wide` model of the
    /// seed 16158 (a split of a rigid set), the ends of the renormalised d node of the children are members, and the
    /// set goes to the unknown list: its next resolvable test gives 4.
    pub fn renormalised_move_dependent(&mut self, p: Id<Partition>, d: Id<DNode>, unknown: Id<NodeList<GNode>>) {
        let [x] = self.active_ring_members(d, d)[..] else {
            return;
        };
        let h1 = self.d_nodes[x].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        for h in [h1, h2] {
            let end = self.graph_node(self.bonds[h].g_node);
            if self.g_status(end) != super::resolve::RESOLVED {
                self.move_now_resolvable_to_unknown_list(p, end, unknown);
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{Split, SplitFlags, SplitKind};
    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::{NodeList, nodes_of};
    use crate::system::System;
    use crate::system::nodes::{Bond, DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A square of four points: the fixed corners 1 and 4, the free corners 2 and 3, and the distances 10 (1, 2), 11
    /// (2, 4), 12 (1, 3), and 13 (3, 4). The corners 1 and 4 are a separation pair. The result is the system after
    /// `prepare_for_resolve` and the four points.
    pub(crate) fn square() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([1.0, 0.0])),
            (3, Shape::Point([0.0, 1.0])),
            (4, Shape::Point([1.0, 1.0])),
        ]);
        let dims = [(10, 1, 2), (11, 2, 4), (12, 1, 3), (13, 3, 4)];
        app.dimensions
            .extend(dims.iter().map(|&(a, _, _)| (a, (DType::Distance, 1.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        (s, [g[0], g[1], g[2], g[3]])
    }

    /// The application pointer of the d node of each bond of `g`, from the head (0 for a system d node). O(n).
    fn bond_apps(s: &System<TestApp>, g: Id<GNode>) -> Vec<usize> {
        nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
            .collect()
    }

    /// The bond of the d node with the application pointer `app` on the node `g`. O(n).
    fn bond_of(s: &System<TestApp>, g: Id<GNode>, app: usize) -> Id<Bond> {
        nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .find(|&h| s.d_nodes[s.bonds[h].d_node].app.addr() == app)
            .expect("the bond of the dimension")
    }

    /// The split graph of the square for the object `kind`: the vertices 0 (corner 1), 1 (corner 4), 2 (corner 2),
    /// and 3 (corner 3). The component 0 (type 1) has the edges 1–2 and 2–4 and the virtual edge 1–4 on its top. The
    /// component 1 (type 2) has the edges 1–3 and 3–4 and the virtual partner. The component 1 is the head.
    fn square_split(s: &System<TestApp>, p: [Id<GNode>; 4], kind: SplitKind) -> Split {
        let mut split = Split::new(kind);
        for g in [p[0], p[3], p[1], p[2]] {
            split.new_vertex(g);
        }
        let edges = [(0, 2, p[0], 10), (2, 1, p[1], 11), (0, 3, p[0], 12), (3, 1, p[2], 13)];
        let e: Vec<_> = edges
            .iter()
            .map(|&(from, to, g, app)| split.new_edge(from, to, Some(bond_of(s, g, app))))
            .collect();
        let (v1, v2) = split.make_virtual_pair(0, 1, false);
        let c = split.new_component(1);
        let other = split.new_component(2);
        for (component, edge) in [(c, e[0]), (c, e[1]), (c, v1), (other, e[2]), (other, e[3]), (other, v2)] {
            split.add_edge(component, edge);
        }
        split
    }

    /// The square with the point 5 at the corner 1 and the COINCIDENT 14 between the corner 1 and the point 5, after
    /// `prepare_for_resolve`. The result is the system, the five points, and the COINCIDENT.
    fn coincident_square() -> (System<TestApp>, [Id<GNode>; 5], Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([1.0, 0.0])),
            (3, Shape::Point([0.0, 1.0])),
            (4, Shape::Point([1.0, 1.0])),
            (5, Shape::Point([0.0, 0.0])),
        ]);
        let dims = [
            (10, 1, 2, DType::Distance),
            (11, 2, 4, DType::Distance),
            (12, 1, 3, DType::Distance),
            (13, 3, 4, DType::Distance),
            (14, 1, 5, DType::Coincident),
        ];
        app.dimensions
            .extend(dims.iter().map(|&(a, _, _, kind)| (a, (kind, 1.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, g1, g2, _) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        let coincident = s.bonds[bond_of(&s, g[4], 14)].d_node;
        (s, [g[0], g[1], g[2], g[3], g[4]], coincident)
    }

    #[test]
    fn the_split_of_a_class_copies_each_splitting_equivalence_between_the_children() {
        let (mut s, p, coincident) = coincident_square();
        let main = s.main;
        assert!(s.splitting_equivalence(coincident));
        assert_eq!(s.split_equivalent_class(p[0]), [p[0], p[4]]);
        let g_new = s.g_lists.insert(NodeList::new());
        s.owner.insert(g_new, main);
        let (geometries, nodes) = (s.globals.geometry_counter, s.globals.node_counter);
        let mut flags = SplitFlags::default();
        flags.push(p[0]);
        flags.push(p[4]);
        let child = s.split_all_equivalent(main, p[0], g_new, &mut flags);
        // The child of the corner 1 comes first, then the child of the point 5 and the copy between the children.
        let other = s.split_child(p[4]).expect("the point 5 has a split child");
        assert_eq!(s.split_child(p[0]), Some(child));
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, g_new), [other, child]);
        assert_eq!(s.globals.geometry_counter, geometries + 2);
        assert_eq!(s.globals.node_counter, nodes + 1);
        // The flagged set gets the child of the partner in the walk, and the child of the root at the end.
        assert_eq!(flags.stack, [p[0], p[4], other, child]);
        let copy = s.bonds[nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[other].bonds)[0]].d_node;
        let [h1, h2] = s.d_nodes[copy].bonds;
        assert_eq!((s.bonds[h1].g_node, s.bonds[h2].g_node), (child, other));
        assert_eq!(s.d_nodes[copy].kind, ConstraintKind::COINCIDENT);
        // A COINCIDENT between two points has the property bits 7 (the bit 1 of `a_concentric_geometry`).
        assert_eq!((s.d_nodes[copy].rows, s.d_nodes[copy].properties), (2, 7));
        assert_eq!(s.d_nodes[coincident].properties, 7);
        assert_eq!(s.d_original(copy), coincident);
        assert_eq!(s.d_original(coincident), coincident);
        assert!(s.splitting_equivalence(copy));
        let looped = s.collect_constraint_loops(main, 0);
        let loops = &s.partitions[main].plan.copy_bond_loops;
        assert_eq!(loops.clone(), if looped { vec![[coincident, copy]] } else { vec![] });
        // The split of the child copies the copy: the new copy has the root as its original.
        let grandchild = s.split_all_equivalent(main, child, g_new, &mut flags);
        let next = s
            .split_child(other)
            .expect("the child of the point 5 has a split child");
        let second = s.bonds[nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[next].bonds)[0]].d_node;
        assert_eq!(s.split_original(grandchild), p[0]);
        assert_eq!(s.d_original(second), coincident);
        // Slot 43 of a copy (0x3fe390) gives the status to the original, and the copy does not change.
        let before = s.d_nodes[copy].status;
        s.set_d_output_status(copy, 1);
        let expected = crate::system::statuses::worse_d_node_status(0, 1);
        s.d_nodes[coincident].status = 0;
        s.set_d_output_status(copy, 1);
        assert_eq!(
            (s.d_nodes[coincident].status, s.d_nodes[copy].status),
            (expected, before)
        );
    }

    /// Three lines 1, 2, and 3 on the x axis with the application PARALLEL 10 between the lines 1 and 3, and the
    /// PARALLEL 11 between the lines 3 and 2 if `chain` is set, after `prepare_for_resolve`. Then a system COINCIDENT
    /// between the lines 1 and 2. The result is the system and the three lines.
    fn coincident_lines(chain: bool) -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (3, Shape::Line([0.0, 1.0], [1.0, 0.0])),
        ]);
        let dims: &[(usize, usize, usize)] = if chain {
            &[(10, 1, 3), (11, 3, 2)]
        } else {
            &[(10, 1, 3)]
        };
        app.dimensions
            .extend(dims.iter().map(|&(a, _, _)| (a, (DType::Parallel, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, g1, g2) in dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        let list = s.partitions[main].system_dimensions;
        let coincident = s.make_unpruned_constraint(g[0], g[1], ConstraintKind::COINCIDENT, list);
        assert!(s.splitting_equivalence(coincident));
        (s, [g[0], g[1], g[2]])
    }

    /// The d nodes of the type `kind` between the nodes `a` and `b`, in the bonds of `a` from the head. O(n).
    fn d_nodes_between(s: &System<TestApp>, a: Id<GNode>, b: Id<GNode>, kind: ConstraintKind) -> Vec<Id<DNode>> {
        nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[a].bonds)
            .into_iter()
            .filter(|&h| s.bond_partner_g(h) == b && s.d_nodes[s.bonds[h].d_node].kind == kind)
            .map(|h| s.bonds[h].d_node)
            .collect()
    }

    #[test]
    fn a_class_of_lines_with_no_chain_of_angles_gets_a_required_parallel() {
        let (mut s, l) = coincident_lines(false);
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        assert!(d_nodes_between(&s, l[0], l[1], ConstraintKind::PARALLEL).is_empty());
        let nodes = s.globals.node_counter;
        s.add_required_parallels(main, l[0], list);
        // The stack has the line 2 at its top: the line 1 gets the PARALLEL to the line 2.
        let parallel = d_nodes_between(&s, l[0], l[1], ConstraintKind::PARALLEL);
        assert_eq!(parallel.len(), 1);
        let d = parallel[0];
        let [h1, h2] = s.d_nodes[d].bonds;
        assert_eq!((s.bonds[h1].g_node, s.bonds[h2].g_node), (l[0], l[1]));
        assert_eq!(s.d_lists[list].head(), Some(d));
        assert_eq!(
            (s.d_nodes[d].flags, s.d_nodes[d].rows, s.d_nodes[d].properties),
            (8, 1, 8)
        );
        assert_eq!(s.globals.node_counter, nodes + 1);
        // The new PARALLEL joins the class, thus a second call makes no PARALLEL.
        s.add_required_parallels(main, l[1], list);
        assert_eq!(s.globals.node_counter, nodes + 1);
    }

    #[test]
    fn a_chain_of_parallels_through_a_third_line_gives_no_required_parallel() {
        let (mut s, l) = coincident_lines(true);
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        let nodes = s.globals.node_counter;
        let mut flagged = vec![l[1]];
        s.flood_equivalence_angles_from(l[1], &mut flagged, None);
        assert_eq!(flagged, [l[1], l[2], l[0]]);
        s.add_required_parallels(main, l[0], list);
        assert_eq!(s.globals.node_counter, nodes);
        assert!(d_nodes_between(&s, l[0], l[1], ConstraintKind::PARALLEL).is_empty());
        // The flood from the line 1 gets back to the line 1 through no loop: the result is `false`.
        assert!(!s.flood_equivalence_angles(l[0]));
        // A required PARALLEL is a system PARALLEL with the bit 3 of +296 between two lines of one identity class.
        let d = s.make_constraint(l[0], l[1], ConstraintKind::PARALLEL, list);
        assert!(!s.split_required_parallel(d));
        s.d_nodes[d].flags |= super::D_REQUIRED_PARALLEL;
        let class = s.g_nodes[l[0]].identity_class.max(1);
        s.g_nodes[l[0]].identity_class = class;
        s.g_nodes[l[1]].identity_class = class;
        assert!(s.split_required_parallel(d));
        // The new PARALLEL closes a loop of angles through the line 3.
        assert!(s.flood_equivalence_angles(l[0]));
    }

    #[test]
    fn check_line_set_parallels_after_an_unsplit_erases_the_system_parallels_of_the_class() {
        let (mut s, l) = coincident_lines(true);
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        let class = s.g_nodes[l[0]].identity_class.max(1);
        s.g_nodes[l[0]].identity_class = class;
        s.g_nodes[l[1]].identity_class = class;
        let kept = s.make_constraint(l[0], l[1], ConstraintKind::PARALLEL, list);
        s.d_nodes[kept].flags |= super::D_BETWEEN_FIXED;
        let erased = s.make_constraint(l[0], l[1], ConstraintKind::PARALLEL, list);
        let mut found = Vec::new();
        s.collect_system_parallels(l[0], None, &mut found);
        assert_eq!(found, [erased, kept], "the walk reads the bonds from the head");
        let nodes = s.globals.node_counter;
        s.check_line_set_parallels(l[0], false);
        assert!(!s.d_nodes.contains(erased));
        assert!(s.d_nodes.contains(kept), "the bit 1 of +296 keeps the d node");
        // The chain of parallels through the line 3 joins the class, thus no required PARALLEL.
        assert_eq!(s.globals.node_counter, nodes);
    }

    #[test]
    fn the_unsplit_of_a_class_erases_the_copies_and_the_children() {
        let (mut s, p, coincident) = coincident_square();
        let main = s.main;
        let before = p.map(|g| bond_apps(&s, g));
        let g_new = s.g_lists.insert(NodeList::new());
        s.owner.insert(g_new, main);
        let child = s.split_all_equivalent(main, p[0], g_new, &mut SplitFlags::default());
        let other = s.split_child(p[4]).expect("the point 5 has a split child");
        // The distance 10 of the corner 1 moves to the child, as `replace_edge` does.
        let h = bond_of(&s, p[0], 10);
        s.move_bond_to_g_node(h, child);
        assert!(s.split_nodes.copies.values().all(|&o| o == coincident));
        s.unsplit_child(child, p[0]);
        assert!(!s.g_nodes.contains(child) && !s.g_nodes.contains(other));
        assert!(s.split_nodes.copies.is_empty() && s.split_nodes.parent.is_empty());
        assert!(s.split_nodes.children.values().all(Vec::is_empty));
        assert!(nodes_of(&s.g_nodes, &s.g_lists, g_new).is_empty());
        // The distance 10 goes back to the corner 1, behind the old head of its list.
        let after = p.map(|g| bond_apps(&s, g));
        assert_eq!(after[1..], before[1..]);
        let mut sorted = [after[0].clone(), before[0].clone()];
        for apps in &mut sorted {
            apps.sort_unstable();
        }
        assert_eq!(sorted[0], sorted[1]);
        s.g_lists.remove(g_new);
    }

    #[test]
    fn the_unsplit_partner_is_the_first_node_with_the_original_from_the_top() {
        let (mut s, p) = square();
        // The corner 4 is a split child of the corner 2, thus its original is the corner 2.
        s.split_nodes.parent.insert(p[3], p[1]);
        // The top node has the original of c: it goes off the stack.
        let mut parents = vec![p[0], p[2]];
        assert_eq!(s.unsplit_partner(p[3], p[1], &mut parents), p[1]);
        assert_eq!(parents, [p[0], p[2]]);
        // The top node goes back on the stack, and the node with the original stays on the stack.
        let mut parents = vec![p[0], p[1], p[2]];
        let top = parents.pop().expect("a node");
        assert_eq!(s.unsplit_partner(p[3], top, &mut parents), p[1]);
        assert_eq!(parents, [p[0], p[1], p[2]]);
        // With no node of the original, the result is the bottom node of the stack.
        let mut parents = vec![p[0], p[2]];
        let top = parents.pop().expect("a node");
        assert_eq!(s.unsplit_partner(p[3], top, &mut parents), p[0]);
        assert_eq!(parents, [p[0], p[2]]);
        s.split_nodes.parent.clear();
    }

    #[test]
    fn the_alt_of_mark_resolved_is_the_head_of_the_set() {
        // The fixed points 1 and 2, the free point 3 at the DISTANCE 10 and 11 from them, and the free point 4 on the
        // point 3 (COINCIDENT 12). The head of the set of the points 3 and 4 is the point 3.
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([2.0, 0.0])),
            (3, Shape::Point([1.0, 1.0])),
            (4, Shape::Point([1.0, 1.0])),
        ]);
        let dims = [
            (10, 1, 3, DType::Distance),
            (11, 2, 3, DType::Distance),
            (12, 3, 4, DType::Coincident),
        ];
        app.dimensions
            .extend(dims.iter().map(|&(a, _, _, kind)| (a, (kind, 1.5))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, g1, g2, _) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        s.fix(g[1]);
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        // The point 3 is the head of its set: the code 6 with the point 3 in the alt.
        assert_eq!(s.resolvable_with(g[2], false, true, true).0, 6);
        assert_eq!(s.resolvable_with(g[2], false, true, true).2, g[2]);
        // The point 4 resolves on the COINCIDENT with the code 4, with the alt or without it.
        assert_eq!(s.resolvable(g[3], false, true).0, 4);
        assert_eq!(
            s.resolvable_with(g[3], false, true, true),
            (4, s.resolvable(g[3], false, true).1, g[3])
        );
        // With the node in the alt, the level is the level of `mark_resolved`.
        for x in [g[2], g[3]] {
            let level = s.mark_resolved_with_alt(main, x, false, true);
            let code = s.g_nodes[x].resolvable_type;
            assert_eq!(
                (level, code),
                (s.mark_resolved(main, x, false, true), s.g_nodes[x].resolvable_type)
            );
            assert!(level > 0 && code > 0);
        }
    }

    #[test]
    fn the_last_test_of_a_marker_moves_the_split_sides_to_the_list() {
        let (mut s, p) = square();
        let main = s.main;
        let (_, marker) = split_square(&mut s, p, SplitKind::WithAngles);
        let m = s.split_nodes.markers[&marker];
        // Two lines at +552 and +560 pass the test at once (`LABEL_22`).
        for g in [m.a, m.b] {
            s.geometry_mut(g).kind = GeometryKind::LINE;
        }
        let list = s.g_lists.insert(NodeList::new());
        s.owner.insert(list, main);
        assert!(s.verify_marker(main, marker, Some(list), None));
        // The child a and the corner 1 go first, then the child b and the corner 4: the corner 4 is the head.
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, list), [p[3], m.b, p[0], m.a]);
        for g in [m.a, m.b] {
            s.geometry_mut(g).kind = GeometryKind::POINT;
        }
    }

    #[test]
    fn the_double_bond_of_the_square_gives_2_with_no_resolvable_end_and_with_two_translation_bonds() {
        let (mut s, p) = square();
        let main = s.main;
        let (_, marker) = split_square(&mut s, p, SplitKind::WithoutAngles);
        let r2 = s.split_nodes.markers[&marker].split;
        assert_eq!((s.d_nodes[r2].kind.0, s.d_nodes[r2].rows), (super::TRANSLATION_BOND, 2));
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.verify_double_bond(marker)));
        let payload = stop.expect_err("the port stops");
        let message = payload.downcast_ref::<String>().cloned().unwrap_or_default();
        assert!(message.contains("verify_double_bond of a double bond"));
        // No end resolves, and the searches of `DCM2_scale_or_affine` from the two corners find no subdiagram: 2 − 0.
        let [h1, h2] = s.d_nodes[r2].bonds;
        let (c1, c2) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        let r1 = s.split_nodes.renormalised[&r2].partner;
        let p1 = s.bonds[s.d_nodes[r1].bonds[0]].g_node;
        assert!(!s.scale_or_affine_searches(&[c1, p1], None));
        assert_eq!(s.verify_double_bond_in(main, marker), 2);
        // A second bond of the type 43 between the children also gives the result 2, with no search.
        let list = s.partitions[main].system_dimensions;
        s.make_unpruned_constraint(c1, c2, ConstraintKind(super::TRANSLATION_BOND), list);
        assert_eq!(s.verify_double_bond_in(main, marker), 2);
    }

    #[test]
    fn splitting_equivalence_needs_one_alias_and_one_class() {
        let (mut s, p) = square();
        assert!(!s.split_splitting_equivalent(p[0], p[1]));
        s.g_nodes[p[0]].classes[1] = 7;
        s.g_nodes[p[1]].classes[1] = 7;
        assert!(s.split_splitting_equivalent(p[0], p[1]));
        assert!(!s.split_never_splittable(p[0]));
        assert_eq!(s.split_equivalent_class(p[0]), [p[0]]);
    }

    #[test]
    fn a_point_is_splittable_and_a_line_is_not_splittable_with_translation() {
        let (mut s, p) = square();
        assert!(s.split_splittable_geometry(p[0], true) && s.split_splittable_geometry(p[0], false));
        s.geometry_mut(p[1]).kind = GeometryKind::LINE;
        assert!(!s.split_splittable_geometry(p[1], true) && s.split_splittable_geometry(p[1], false));
        assert!(s.split_splittable_with(p[0], p[3], false, false));
        // Two lines with `translation`, or two parallel lines, are not splittable.
        s.geometry_mut(p[2]).kind = GeometryKind::LINE;
        assert!(!s.split_splittable_with(p[1], p[2], true, false));
        s.g_nodes[p[1]].classes[0] = 3;
        s.g_nodes[p[2]].classes[0] = 3;
        assert!(s.g_parallel(p[1], p[2]) && !s.split_splittable_with(p[1], p[2], false, false));
    }

    #[test]
    fn the_searches_from_the_fixed_corners_find_no_subdiagram() {
        let (s, p) = square();
        assert!(!s.scale_or_affine_searches(&[p[0], p[3]], None));
        // With the sets, the nodes of the failed walks that are not system nodes go into each set.
        let (mut a5, mut a6) = (Vec::new(), Vec::new());
        assert!(!s.scale_or_affine_searches(&[p[0], p[3]], Some([&mut a5, &mut a6])));
        assert_eq!((a5.len(), a6.len()), (4, 4));
    }

    #[test]
    fn the_seed_d_node_moves_its_two_bonds_to_the_heads() {
        let (mut s, p) = square();
        let h = bond_of(&s, p[3], 13);
        let d = s.bonds[h].d_node;
        s.split_bonds_to_head(Some(d));
        assert_eq!((bond_apps(&s, p[3])[0], bond_apps(&s, p[2])[0]), (13, 13));
        s.split_bonds_to_head(None);
        assert_eq!(bond_apps(&s, p[3])[0], 13);
    }

    #[test]
    fn the_fixed_pair_of_the_square_is_splittable_with_the_bond_type_0() {
        let (s, p) = square();
        let split = square_split(&s, p, SplitKind::WithAngles);
        assert!(!split.typed_real_edge_first(0) && !split.typed_real_edge_first(1));
        assert_eq!(split.pair_partner(0).1, Some(1));
        let main = s.main;
        assert!(s.split_component_splittable(&split, 0, main, false));
        assert_eq!(s.split_virtual_bond_type(&split, false, 0, 1, p[0], p[3]), 0);
        assert_eq!(
            s.split_virtual_bond_type(&split, true, 0, 1, p[0], p[3]),
            super::TRANSLATION_BOND
        );
        assert!(s.split_two_point_splittable(&split, 0, false));
        // The corners have no splitting equivalence. The fixed corners are their own fixed sets, and the component
        // has no line, thus the test of the fixed sets permits the split.
        assert_eq!(s.fixed_node_in_set(p[1], None), None);
        assert!(s.split_fixed_sets_permit(&split, 0, p[0], p[3]));
    }

    #[test]
    fn direct_type_gives_the_d_node_of_the_last_real_edge_if_one_edge_counts() {
        let (mut s, p) = square();
        let mut split = square_split(&s, p, SplitKind::WithAngles);
        // With no concentric class, no edge counts.
        for g in p {
            s.g_nodes[g].classes[1] = 0;
        }
        assert_eq!(s.split_direct_type(&split, 0, p[0], p[1]), None);
        for (i, class) in [5, 6, 7, 8].into_iter().enumerate() {
            s.g_nodes[p[i]].classes[1] = class;
        }
        let d = |s: &System<TestApp>, g: Id<GNode>, app: usize| s.bonds[bond_of(s, g, app)].d_node;
        let (d10, d11) = (d(&s, p[0], 10), d(&s, p[1], 11));
        // The walk goes from the top: the virtual edge, then the DISTANCE 11, then the DISTANCE 10. Thus the result is
        // the DISTANCE 10 also when only the DISTANCE 11 counts.
        assert_eq!(s.split_direct_type(&split, 0, p[1], p[0]), Some(d10));
        assert_eq!(s.split_direct_type(&split, 0, p[1], p[3]), Some(d10));
        assert_ne!(d10, d11);
        assert_eq!(s.split_direct_type(&split, 0, p[0], p[3]), None);
        // A component with the split-off type 0 gives its DISTANCE, thus the type 0.
        split.components[0].split_off = 0;
        assert_eq!(s.split_virtual_bond_type(&split, false, 0, 1, p[0], p[1]), 0);
        // A COINCIDENT gives 6.
        s.d_nodes[d10].kind = ConstraintKind::COINCIDENT;
        assert_eq!(s.split_virtual_bond_type(&split, false, 0, 1, p[0], p[1]), 6);
    }

    #[test]
    fn a_direct_d_node_with_other_ends_gives_the_bond_type_0() {
        let (mut s, p) = square();
        let mut split = square_split(&s, p, SplitKind::WithAngles);
        for (i, class) in [5, 6, 7, 8].into_iter().enumerate() {
            s.g_nodes[p[i]].classes[1] = class;
        }
        split.components[0].split_off = 0;
        assert_eq!(s.split_virtual_bond_type(&split, false, 0, 1, p[1], p[3]), 0);
    }

    /// The square after `split_off_components` of the object `kind`: the split, its marker, and the flags.
    pub(crate) fn split_square(s: &mut System<TestApp>, p: [Id<GNode>; 4], kind: SplitKind) -> (Split, Id<GNode>) {
        let main = s.main;
        let mut split = square_split(s, p, kind);
        split.partition = Some(main);
        let g_new = s.g_lists.insert(NodeList::new());
        s.owner.insert(g_new, main);
        split.g_new = Some(g_new);
        s.split_off_components(&mut split, &mut SplitFlags::default());
        let &marker = split.markers.last().expect("a marker");
        (split, marker)
    }

    /// Three lines: the line 1 along x, the line 2 along y, and the line 3 along x at y = 1.
    fn three_lines() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([0.0, 0.0], [0.0, 1.0])),
            (3, Shape::Line([0.0, 1.0], [1.0, 0.0])),
        ]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        (s, g)
    }

    #[test]
    fn two_lines_give_an_angle_or_a_perpendicular() {
        let (mut s, [l1, l2, l3]) = three_lines();
        let (angle, perpendicular) = (ConstraintKind::ANGLE.0, ConstraintKind::PERPENDICULAR.0);
        // Free lines read the parallel classes (+148): the class c and the class −c are perpendicular.
        assert_eq!(s.split_two_lines_bond_type(false, l1, l2), angle);
        s.g_nodes[l1].classes[0] = 3;
        s.g_nodes[l2].classes[0] = -3;
        assert_eq!(s.split_two_lines_bond_type(false, l1, l2), perpendicular);
        assert_eq!(s.split_two_lines_bond_type(false, l1, l3), angle);
        // Fixed lines read the directions of the geometries, not the classes.
        s.g_nodes[l2].classes[0] = 0;
        assert_eq!(s.split_two_lines_bond_type(true, l1, l2), perpendicular);
        assert_eq!(s.split_two_lines_bond_type(true, l1, l3), angle);
    }

    #[test]
    fn the_translation_bond_of_two_points_measures_as_a_distance() {
        let (mut s, p) = square();
        let (_, marker) = split_square(&mut s, p, SplitKind::WithoutAngles);
        let m = s.split_nodes.markers[&marker];
        let r1 = s.split_nodes.renormalised[&m.split].partner;
        assert_eq!(s.d_nodes[m.split].kind.0, super::TRANSLATION_BOND);
        assert_eq!(m.kind, 1);
        for d in [m.split, r1] {
            assert_eq!(s.measured_kind(d), crate::model::kinds::ConstraintKind::DISTANCE);
        }
        // A d node of the model keeps its type, and a type 43 between two circles also measures as a DISTANCE.
        let h = bond_of(&s, p[1], 10);
        let d = s.bonds[h].d_node;
        assert_eq!(s.measured_kind(d), s.d_nodes[d].kind);
        for g in [m.a, m.b] {
            s.geometry_mut(g).kind = GeometryKind::CIRCLE;
        }
        assert_eq!(s.measured_kind(m.split), ConstraintKind::DISTANCE);
    }

    /// The ring of the split of the square has R1 and R2. `free_subgraph` of R2 clears its byte +320 and prunes R1
    /// (the status 11 and two passive bonds). Then R1 is the only active member, and `move_dependent` of R2 moves the
    /// resolvable ends of R1 to the unknown list. With no active member, nothing moves.
    #[test]
    fn the_free_subgraph_of_a_renormalised_d_node_prunes_its_partner_and_moves_its_ends() {
        let (mut s, p) = square();
        let (_, marker) = split_square(&mut s, p, SplitKind::WithoutAngles);
        let m = s.split_nodes.markers[&marker];
        let (r2, main) = (m.split, s.main);
        let r1 = s.split_nodes.renormalised[&r2].partner;
        assert!(s.split_nodes.renormalised[&r1].active && s.split_nodes.renormalised[&r2].active);
        s.renormalised_free_subgraph(r2);
        assert!(!s.split_nodes.renormalised[&r2].active && s.split_nodes.renormalised[&r1].active);
        assert_eq!(s.d_status(r1), crate::model::status::NodeStatus::Resolved as i32);
        assert!(s.d_nodes[r1].bonds.iter().all(|&h| s.bonds[h].passive));
        let ends = s.d_nodes[r1].bonds.map(|h| s.bonds[h].g_node);
        let unknown = s.partitions[main].unknown;
        let parked = s.g_lists.insert(NodeList::new());
        for g in ends {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(parked), None);
        }
        assert_eq!(s.active_ring_members(r2, r2), vec![r1]);
        // The slots 62 and 271 of R2 act on R1, the defining member of the ring.
        assert_eq!(s.renormalised_transient_member(r2), Some(r1));
        assert_eq!(s.renormalised_transient_member(r1), Some(r1));
        s.restore_subgraph(r2);
        assert!(s.d_nodes[r1].bonds.iter().all(|&h| !s.bonds[h].passive));
        s.d_passify_transient_bonds(r2);
        assert!(s.d_nodes[r1].bonds.iter().all(|&h| s.bonds[h].passive));
        // The ends of the split square are not resolvable, thus slot 177 does not move them.
        let resolvable: Vec<_> = ends.into_iter().filter(|&g| s.resolvable_code(g) != 0).collect();
        s.renormalised_move_dependent(main, r2, unknown);
        let moved = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert!(ends.iter().all(|g| moved.contains(g) == resolvable.contains(g)));
        s.split_nodes.renormalised.get_mut(&r1).expect("R1").active = false;
        assert!(s.active_ring_members(r2, r2).is_empty());
        assert_eq!(s.renormalised_transient_member(r2), None);
        for g in ends {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(parked), None);
        }
        s.renormalised_move_dependent(main, r2, unknown);
        assert!(
            ends.iter()
                .all(|g| !nodes_of(&s.g_nodes, &s.g_lists, unknown).contains(g))
        );
    }

    #[test]
    fn the_split_of_the_square_and_its_undo_keep_the_bonds_and_count_the_new_nodes() {
        let (mut s, p) = square();
        let main = s.main;
        let before = p.map(|g| bond_apps(&s, g));
        let (geometries, nodes) = (s.globals.geometry_counter, s.globals.node_counter);
        let mut split = square_split(&s, p, SplitKind::WithAngles);
        split.partition = Some(main);
        let g_new = s.g_lists.insert(NodeList::new());
        s.owner.insert(g_new, main);
        split.g_new = Some(g_new);
        let mut flags = SplitFlags::default();
        flags.push(p[0]);
        let (partner, _) = split.pair_partner(0);
        // A dragged corner 1 with the drag status 4 and the drag type 1.
        let mut drag = super::super::drag_plan::DragData::NEW;
        (drag.status, drag.kind) = (4, 1);
        s.g_nodes[p[0]].drag = Some(drag);
        s.split_off_components(&mut split, &mut flags);
        // The two children have the next creation numbers, and the child of the corner 1 gets its flag.
        let [c1, c4] = [p[0], p[3]].map(|g| s.split_child(g).expect("a split child"));
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, g_new), [c4, c1]);
        assert_eq!(s.globals.geometry_counter, geometries + 2);
        assert!(flags.contains(c1) && !flags.contains(c4));
        // The child is a system node of the original corner. The drag status 4 of the parent becomes 3.
        assert!(s.split_original(c1) == p[0] && s.system_node(c1) && !s.system_node(p[0]));
        let child_drag = s.g_nodes[c1].drag.expect("the drag data of the child");
        assert_eq!((child_drag.status, child_drag.kind, s.g_nodes[c4].drag), (3, 1, None));
        // The edges 1–2 and 2–4 move their bonds at the pair to the children. R1 and R2 join the pairs.
        assert_eq!(bond_apps(&s, c1), [0, 10]);
        assert_eq!(bond_apps(&s, c4), [0, 11]);
        assert_eq!(bond_apps(&s, p[0])[0], 0);
        assert_eq!(s.globals.node_counter, nodes + 2);
        assert!(split.components[0].edges.is_empty());
        let &marker = split.markers.last().expect("a marker");
        let m = s.split_nodes.markers[&marker];
        assert_eq!((m.a, m.b, m.split_a, m.split_b, m.kind), (c1, c4, true, true, 0));
        let r1 = s.split_nodes.renormalised[&m.split].partner;
        assert_eq!(split.edges[partner].bond, Some(s.d_nodes[r1].bonds[0]));
        assert_eq!(s.split_nodes.renormalised[&r1].partner, m.split);
        assert_eq!(s.split_g_node(marker), (Some(c1), Some(m.split)));
        assert_eq!(s.verify_double_bond(marker), 0);
        // Two lines at +552 and +560 pass the test at once (`LABEL_22`). The false path of `verify` is the path of
        // `c8_over_defined` in the oracle.
        for g in [c1, c4] {
            s.geometry_mut(g).kind = GeometryKind::LINE;
        }
        assert!(s.verify_marker(main, marker, None, None));
        for g in [c1, c4] {
            s.geometry_mut(g).kind = GeometryKind::POINT;
        }
        // The undo puts each bond back. The old head of a parent goes to the head again.
        s.unsplit_and_erase(marker);
        assert!(!s.g_nodes.contains(c1) && !s.g_nodes.contains(c4) && !s.g_nodes.contains(marker));
        assert!(s.split_nodes.renormalised.is_empty() && s.split_nodes.markers.is_empty());
        assert_eq!(p.map(|g| bond_apps(&s, g)), before);
        assert_eq!(s.globals.node_counter, nodes + 2);
        s.g_lists.remove(g_new);
    }
}
