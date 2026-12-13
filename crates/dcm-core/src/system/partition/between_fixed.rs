//! The steps of `DCM2_between_fixed` after `add_identicals`: `add_simple_constraints` (0x263aa0), `add_equivalents`
//! (0x25d930), and `add_equivalents_to_sets` (0x2585d0). Two callers use them, each with its own object
//! ([`BetweenFixed`]):
//!
//! - `partition()` (notes section 120.2, step 8) on main, with the target list `system_dimension_list` (+144) of
//!   main and the byte +32 equal to 1.
//! - `prune_overconstrained` (0x644410) on the solved partition, with the temporary lists "d_fixed_eq" and
//!   "d_fixed_ne" and the byte +32 equal to 0.
//!
//! These steps make the between-fixed d nodes: a d node in the target list for each relation between two fixed
//! geometries. Each d node has bit 2 at +296, and a bond at the head of the bond list of each of its two g nodes. The
//! d nodes do not go into the origins of a g node, thus they get no partition number. But the flood fill of
//! `partition()` follows their bonds, thus their two g nodes go into one group.
//!
//! The port does each list operation of the original: `ph` is slot 20 or 160 with no position (an insert at the
//! head), and `bulk` is `DCM2_node_list::move_to_list` (0x730b20, the target becomes reverse(source) ++ target).
//! With no relation, the result is the fixed circles, then the fixed lines, then the fixed points, each group in the
//! order of main, then the other nodes (measured in `k3b_fixed_order`). A fixed ellipse or spline goes with the lines,
//! because `add_angular_constraints` keeps each angular geometry (measured in `cb_splines`).
//!
//! The slice: points, lines, and circles of the application, no drag, no set, and no t node (manager globals byte
//! +16 is 0). With the byte +32 equal to 0, the original also reads the sets and the t nodes, and
//! `add_point_curve_coincidents` and `add_symmetries` have more tests.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::measures::{ellipse_coincident_to_point, geometries_tangent, lines_intersect, point_on_curve};
use crate::branch::jbe;
use crate::construct::identical::identical;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::dimension::flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Links, NodeList, move_all, move_to_head, move_to_list, move_to_tail, nodes_of};
use crate::system::failure::rig::{geometries_concentric, geometries_parallel, geometries_perpendicular};
use crate::system::no_cache::LineRead;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::type_classes::{GComp, TypeClass};
use crate::system::{Partition, System};

/// The tangent types (`tangent_type`, the bits of the immediate 0x3C107E at 0x5c15d7): the types 1 to 6, 12, and 18
/// to 21.
const TANGENT_TYPES: u32 = 0x003C_107E;
/// The concentric types (`a_concentric_geometry`, the bits of 0x2100D): the types 0, 2, 3, 12, and 17.
const CONCENTRIC_TYPES: u32 = 0x0002_100D;
/// The flag word bit of a between-fixed d node (d +296 bit 1, the value 2).
const BETWEEN_FIXED: u32 = 2;
/// The flag word bit of an identity d node (d +296 bit 0): `set_identity`.
const IDENTITY: u32 = 1;
/// The set type bits (0x4000380): the sets of the types 7 thru 10, and the relative transform node (the type 26).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The point count and the line count from which `add_coincidents` uses the k-d tree (0x25af90).
const LARGE_MODEL: usize = 10_000;

/// The infos of a `DCM2_bounded_lines_checker` (its hash table of `DCM2_bounded_info`): for each line that `get_info`
/// read, its bounds (lo, hi), or `None` for a line with no bounds.
type BoundedInfo = std::collections::HashMap<Id<GNode>, Option<(f64, f64)>>;

/// Return `true` if the bit of the type `kind` is in `mask`.
fn has_type(mask: u32, kind: GeometryKind) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t < 32 && (mask >> t) & 1 != 0)
}

/// `DCM2_vec_2d::measured_alignment(globals, other)` (0xb80060) on `this`: the `DCM_alignment` of two directions.
/// `angular` is the angular resolution A (manager globals +96). O(1).
///
/// - If A > |`this` × `other`| (`comisd` with `jbe`): 2 (`ALIGN`), or 3 (`ANTI_ALIGN`) if `this` · `other` <= 0.0.
/// - Else, if A > |`this` · `other`|: 5 (`ANTICLOCKWISE`) if `this` × `other` >= 0.0, else 4 (`CLOCKWISE`).
/// - Else 0 (`NOT_SPECIFIED`).
///
/// The two signs come from `ucomisd` with `setbe`, thus a NaN gives 3 or 5.
pub(crate) fn measured_alignment(this: Vec2, angular: f64, other: Vec2) -> i32 {
    if !jbe(angular, this.cross(other).abs()) {
        return 2 + i32::from(jbe(this.dot(other), 0.0));
    }
    if jbe(angular, this.dot(other).abs()) {
        return 0;
    }
    4 + i32::from(jbe(0.0, this.cross(other)))
}

/// The fields of a `DCM2_between_fixed` object (constructor 0x257570) that the slice reads.
///
/// The byte +33 (the second argument of `add_equivalents`) acts only on a node that is not fixed, in
/// `add_concentrics`, `add_angular_constraints`, and `add_set_equal_radii`. The port calculates it from the fields
/// (refer to [`System::free_with_no_active_bond`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BetweenFixed {
    /// The dimension system (+24): main in `partition()`, the solved partition in `prune_overconstrained`
    pub(crate) system: Id<Partition>,
    /// The d node list (+40) of the new d nodes. Each add function writes it from its argument
    pub(crate) list: Id<NodeList<DNode>>,
    /// The byte +32: the second argument of the constructor. `partition()` gives 1, and `prune_overconstrained`
    /// gives 0
    pub(crate) in_partition: bool,
}

impl<F: Application> System<F> {
    /// Slot 20 or slot 160 with no position: put `g` at the head of `list`. O(1).
    pub(super) fn ph(&mut self, g: Id<GNode>, list: Id<NodeList<GNode>>) {
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(list), None);
    }

    /// `DCM2_node_list::move_to_list` (0x730b20): `target` becomes reverse(`source`) ++ `target`. O(n).
    fn bulk(&mut self, source: Id<NodeList<GNode>>, target: Id<NodeList<GNode>>) {
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            source,
            Some(target),
            |n, l, x, t| move_to_list(n, l, x, t, None),
        );
    }

    /// A temporary g node list of the original (a `DCM2_ds_g_node_list` on the stack).
    pub(super) fn temporary_list(&mut self) -> Id<NodeList<GNode>> {
        self.g_lists.insert(NodeList::new())
    }

    /// The destructor of a temporary list. The original lists are empty at their destructors.
    ///
    /// # Panics
    ///
    /// If the list holds a node.
    pub(super) fn drop_list(&mut self, list: Id<NodeList<GNode>>) {
        assert!(
            self.g_lists[list].is_empty(),
            "a temporary list of DCM2_between_fixed is not empty"
        );
        self.g_lists.remove(list);
    }

    /// The value of a geometry in the present view: the cached value, or the last answers of the application for a
    /// part child with no cache ([`System::read_value`]), with the transform of the present state. O(1).
    ///
    /// The measures of the original read with `transformed` true: slot 169 (`value(true)`) of a point, slots 51
    /// (`line_base_point(true)`) and 52 (`line_direction(true, true)`) of a line, and slots 53 and 54 of a circle. Thus
    /// a point and a base point get `apply_transform_to`, a direction gets `apply_tr_rotation_to`, and a radius gets
    /// offset 1. The direction stays not normalised here: the measures normalise it, as the reads with `normalise` do,
    /// thus the raw direction of a part child gives the same bits. The other types give the cached value.
    ///
    /// Measured with `gdb` in the CAD model of the seed 13887 (size 30): in a drag, `DCM2_geometries_coincident`
    /// (0x5c4ab0) of `add_point_curve_coincidents` reads a fixed line with no application pointer and the translation
    /// (0x3f4030df8d2ea62b, 0x3f5541169492b47c) in slot 0 (the apply state 1). The moved line does not go through the
    /// point, thus the original makes no coincident and calls no `valid_intersection_point`.
    ///
    /// This function records no read: each caller records the reads of the original for a part child
    /// ([`System::record_line_reads`]).
    ///
    /// # Panics
    ///
    /// If the geometry has no value: the cache refresh reads each geometry before `partition()`.
    fn value(&self, g: Id<GNode>) -> GeometryValue {
        let raw = self
            .read_value(g)
            .unwrap_or_else(|| panic!("a fixed geometry with no value in the between-fixed steps"));
        if !matches!(
            raw,
            GeometryValue::Point { .. } | GeometryValue::Line { .. } | GeometryValue::Circle { .. }
        ) {
            return raw;
        }
        let geometry = crate::construct::geometry::BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        };
        let view = self.bond_globals().view;
        match raw {
            GeometryValue::Point { .. } => GeometryValue::Point {
                position: geometry.value(&view),
            },
            GeometryValue::Line { .. } => GeometryValue::Line {
                point: geometry.line_base_point(&view),
                direction: geometry.line_direction(&view, true, false),
            },
            _ => GeometryValue::Circle {
                centre: geometry.value(&view),
                radius: geometry.radius(&view),
            },
        }
    }

    /// Make sure that the pair `(a, b)` of a measure with no port of its reads has no part child with no cache.
    ///
    /// # Panics
    ///
    /// If `a` or `b` is a part child: the reads of `function` (at `address`) are not ported (task K.3).
    fn assert_no_part_child(&self, pair: [Id<GNode>; 2], function: &str, address: u32) {
        assert!(
            !pair.iter().any(|&g| self.geometry(g).frustum_reads),
            "the reads of a part child with no cache in {function} ({address:#x}) of the between-fixed steps are not \
             ported: task K.3"
        );
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, null, false)` (0x5efc50): flag `g`, and through each identity d
    /// node (bit 0 at d +296) of its active bonds, flag the other g node in the same way. The walk reads only the
    /// first c bonds from the head, with c the active count (+16 of the bond list), and it goes also through free
    /// nodes. Only the membership of the flag changes the result, thus the sequence of the walk has no effect.
    /// O(nodes + bonds).
    ///
    /// Measured with `gdb` in the generated COMSOL model of the seed 13707 (the size 30): in `add_equivalents` of
    /// `partition()`, the two identical fixed points 13 and 27 both go to `add_concentrics`, because the walk does
    /// not read the passive bonds.
    pub(crate) fn flag_identicals(&self, g: Id<GNode>, flags: &mut HashSet<Id<GNode>>) {
        let mut stack = vec![g];
        while let Some(x) = stack.pop() {
            if !flags.insert(x) {
                continue;
            }
            for h in self.active_bonds(x) {
                if self.d_nodes[self.bonds[h].d_node].flags & IDENTITY == 0 {
                    continue;
                }
                if let Some(pair) = self.bonds[h].pair {
                    stack.push(self.bonds[pair].g_node);
                }
            }
        }
    }

    /// `DCM2_between_fixed::add_simple_constraints(D)` (0x263aa0) and `add_simple_constraints()` (0x263370): slot 21
    /// (erase) on the head of D until D is empty, then the coincidents and the tangents between the fixed geometries
    /// of the system. The list moves give the unknown list its order again. O(n) nodes, plus O(f²) pairs of fixed
    /// geometries.
    ///
    /// `add_symmetries` (0x25b6e0) returns at once if the byte +32 is 1, if the list has 1 node or less, if the
    /// count of the SYMMETRIC constraints (global data +52) is 0, or if the manager globals byte +19 ("use best
    /// code", `cmp byte ptr [rax+13h], 0` at 0x25b731) is 0. With the byte +19, `add_simple_constraints(D)` calls
    /// [`Self::add_between_all_fixed`] in place of `add_simple_constraints()`, thus the second function adds no
    /// symmetry.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::add_between_all_fixed`] (0x262bc0, the manager globals byte +19 "use best code" is
    /// set), and for a fixed geometry that is not a point, a line, or a circle.
    pub(crate) fn add_simple_constraints(&mut self, b: BetweenFixed) {
        self.erase_d_list(b.list);
        if self.globals.use_best_code {
            self.add_between_all_fixed(b);
            return;
        }
        let unknown = self.partitions[b.system].unknown;
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let [fixed, drag_fixed, temp] = self.sort_fixed_nodes(b, false);
        self.bulk(temp, unknown);
        let g_fixed = nodes_of(&self.g_nodes, &self.g_lists, fixed);
        if g_fixed.len() >= 2 {
            self.assert_between_fixed_kinds(&g_fixed);
            self.add_coincidents(b, &g_fixed);
            self.add_tangents(b, &g_fixed);
            // `add_symmetries` (0x25b6e0, the `cmp byte ptr [rax+13h], 0` at 0x25b731) returns at once without the
            // manager globals byte +19, which the assert above requires.
        }
        self.bulk(fixed, unknown);
        // "g_drag_fixed" gets the coincidents and the tangents (no symmetries), then goes to the unknown list.
        let g_drag_fixed = nodes_of(&self.g_nodes, &self.g_lists, drag_fixed);
        if g_drag_fixed.len() >= 2 {
            self.assert_between_fixed_kinds(&g_drag_fixed);
            self.add_coincidents(b, &g_drag_fixed);
            self.add_tangents(b, &g_drag_fixed);
        }
        self.bulk(drag_fixed, unknown);
        // With the byte +32 equal to 0 (decompiled lines 207 to 225): `add_set_coincidents` (0x25fb80) and
        // `add_set_tangents` (0x25ea60) of the member list of each set of the unknown list, from the head. The type 26
        // (a relative transform node) also has the set type bit: the port keeps no member list (slot 26) for it.
        if !b.in_partition {
            for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
                if self.is_app_set(g) {
                    let members = self.set_members_list(g);
                    self.add_set_coincidents(b, members);
                    self.add_set_tangents(members);
                }
            }
        }
        self.drop_list(fixed);
        self.drop_list(drag_fixed);
        self.drop_list(temp);
    }

    /// The sort of the unknown list of `add_simple_constraints()` (0x263370) and of `add_between_all_fixed` (0x262bc0):
    /// each node from the head of the unknown list goes to the head of "g_fixed", "g_drag_fixed", or "g_temp". The
    /// result is the three lists. With `number`, each node first gets its position (1, 2, ...) in its integer +48
    /// (`add_between_all_fixed`). O(n).
    ///
    /// A set g node (the type bits 0x4000380) goes to "g_temp" also if it is fixed. A dragged node goes to
    /// "g_drag_fixed" only with the drag status 1 and +140 equal to 0.
    fn sort_fixed_nodes(&mut self, b: BetweenFixed, number: bool) -> [Id<NodeList<GNode>>; 3] {
        let unknown = self.partitions[b.system].unknown;
        let (fixed, drag_fixed, temp) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        let t_nodes = self.use_t_nodes(b.system);
        let mut position = 0;
        while let Some(g) = self.g_lists[unknown].head() {
            if number {
                position += 1;
                self.g_nodes[g].number = position;
            }
            let held = self.g_nodes[g].fixed == FixedState::FIXED && self.geometry(g).type_bit & SET_TYPE_BITS == 0;
            let drag = self.drag_status(g);
            let target = if self.being_dragged_directly(g, true) {
                if drag == 1 && held { drag_fixed } else { temp }
            } else if t_nodes && matches!(drag, 7 | 8) {
                temp
            } else if held {
                fixed
            } else {
                temp
            };
            self.ph(g, target);
        }
        [fixed, drag_fixed, temp]
    }

    /// `DCM2_between_fixed::add_between_all_fixed()` (0x262bc0): the between-fixed d nodes with the manager globals
    /// byte +19 ("use best code") of the localised modes. O(n) nodes, plus O(f²) pairs of fixed geometries.
    ///
    /// 1. `reserve_ints`. The sort of the unknown list ([`Self::sort_fixed_nodes`]) also writes the position of each
    ///    node into its integer +48. "g_temp" goes back into the unknown list.
    /// 2. `move_fixed_in_sets_to_list(unknown, g_fixed, null)` ([`Self::move_fixed_in_sets_to_list`]): the fixed
    ///    members of the sets go to "g_fixed".
    /// 3. With two or more nodes in "g_fixed": `add_coincidents`, `add_coincident_line_to_centres`, `add_tangents`,
    ///    `add_symmetries`, and `add_equal_radii`. Then "g_fixed" goes back into the unknown list.
    /// 4. With two or more nodes in "g_drag_fixed": `add_coincidents` and `add_tangents`. Then "g_drag_fixed" goes back
    ///    into the unknown list.
    /// 5. `restore_set_members(unknown, unknown)` ([`Self::restore_set_members`]).
    /// 6. With the byte +32 equal to 0: `add_set_coincidents` and `add_set_tangents` of the member list of each free
    ///    set (+140 is not 0) of the unknown list, from the head.
    /// 7. The fixed splines of the unknown list: `add_spline_spline_coincidents` and `add_fixed_spline_coincidents`.
    /// 8. `reset_int` of the unknown list (also the members of the sets), and `release_ints`.
    ///
    /// # Panics
    ///
    /// Where [`Self::add_coincident_line_to_centres`] panics, for `add_symmetries` with SYMMETRIC constraints,
    /// for `add_equal_radii` with two or more fixed circles, for the fixed splines, for the panics of the steps of
    /// `add_simple_constraints()`, and for a relative transform node (task K.3).
    fn add_between_all_fixed(&mut self, b: BetweenFixed) {
        let unknown = self.partitions[b.system].unknown;
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let [fixed, drag_fixed, temp] = self.sort_fixed_nodes(b, true);
        self.bulk(temp, unknown);
        self.move_fixed_in_sets_to_list(unknown, fixed);
        let g_fixed = nodes_of(&self.g_nodes, &self.g_lists, fixed);
        if g_fixed.len() >= 2 {
            self.assert_between_fixed_kinds(&g_fixed);
            self.add_coincidents(b, &g_fixed);
            self.add_coincident_line_to_centres(b, fixed);
            self.add_tangents(b, &g_fixed);
            // `add_symmetries` (0x25b6e0) returns at once with the byte +32, with one node or less, or with no
            // SYMMETRIC constraint (global data +52).
            assert!(
                b.in_partition || self.partitions[b.system].global_data.symmetric == 0,
                "add_symmetries (0x25b6e0) of DCM2_between_fixed with use best code comes with task K.3"
            );
            let circles = g_fixed
                .iter()
                .filter(|&&g| matches!(self.geometry(g).kind.0, 2 | 12))
                .count();
            assert!(
                circles < 2,
                "add_equal_radii (0x25cb70) of two fixed circles in DCM2_between_fixed comes with task K.3"
            );
        }
        self.bulk(fixed, unknown);
        let g_drag_fixed = nodes_of(&self.g_nodes, &self.g_lists, drag_fixed);
        if g_drag_fixed.len() >= 2 {
            self.assert_between_fixed_kinds(&g_drag_fixed);
            self.add_coincidents(b, &g_drag_fixed);
            self.add_tangents(b, &g_drag_fixed);
        }
        self.bulk(drag_fixed, unknown);
        // `restore_set_members(unknown, unknown)` (0x257760): the members that `move_fixed_in_sets_to_list` moved go
        // back to their sets.
        self.restore_set_members(unknown, unknown);
        if !b.in_partition {
            for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
                if self.geometry(g).type_bit & SET_TYPE_BITS != 0 && self.g_nodes[g].fixed != FixedState::FIXED {
                    let members = self.set_glist(g);
                    self.add_set_coincidents(b, members);
                    let members = self.set_glist(g);
                    self.add_set_tangents(members);
                }
            }
        }
        // `DCM2_g_node_iter` walks the unknown list, and also the members of the sets.
        assert!(
            !self.all_list_nodes(unknown).iter().any(|&g| {
                self.geometry(g).kind == GeometryKind::SPLINE && self.g_nodes[g].fixed == FixedState::FIXED
            }),
            "add_fixed_spline_coincidents (0x2608c0) of DCM2_between_fixed with use best code comes with task K.3"
        );
        for g in self.all_list_nodes(unknown) {
            self.g_nodes[g].number = 0;
        }
        self.drop_list(fixed);
        self.drop_list(drag_fixed);
        self.drop_list(temp);
    }

    /// `DCM2_between_fixed::add_coincident_line_to_centres(L)` (0x25bfe0) on the list "g_fixed" `list`. O(n·c) in the
    /// nodes of `list` and the members of their classes, plus O(k·(p + l)) for k circle classes, p points, and l line
    /// classes.
    ///
    /// The function returns at once with the byte +32, or with no type classes (the manager globals byte +16, which
    /// is 0 in the port, or [`Self::use_type_classes`]). Then each node g of `list`, from the head, with a type class
    /// C (`DCM2_g_node::type_class`, 0xb39120) that has a fixed member (`DCM2_type_class::fixed_member(false, null,
    /// NOT_GEOMETRY)`, 0xb33e10: the first member with the global fixed state 0):
    ///
    /// 1. If C has no bond item (the list +104), a point g goes on. For another type, the point class P of g
    ///    (`DCM2_g_node::point_class`, 0xb37380) must have a bond item, or a member with a circular pattern class
    ///    that has no fixed member and an active bond to a pattern star with an active angle or centre. Else g goes on.
    /// 2. A point goes onto the stack of the points. The class C of a line goes onto the flagged line classes. The
    ///    class C of a circle (the types 2, 3, 12, and 17) goes onto the flagged circle classes if its point class
    ///    has no fixed member of the type 0. A flagged class goes onto its stack one time.
    ///
    /// Then each circle class from the top of its stack (`DCM2_flagged_nodes_base::pop`): the centre c of its fixed
    /// member (slot 169, `value(true)`). A point of the stack, from the top, with |c − p| less than the linear
    /// resolution (manager globals +88) stops the work for this class. Else each line class from the top: the ray of
    /// its fixed member (`DCM2_ray_2d(geometry, true)`, 0x567000: slot 169, then slot 172 `direction(true, true)`)
    /// goes through c if L > |(c − b) × d| (`DCM2_ray_2d::coincident_to_vec(c, 0.0)`, 0x5646c0). The first such line
    /// gives the circle a fixed concentric point, and each such line gets a COINCIDENT to that point.
    ///
    /// # Panics
    ///
    /// For a circle that gets a fixed concentric point: `make_fixed_concentric_point` (0x5f17c0) with
    /// `DCM2_g_node::fix` and `now_fixed` of the type classes comes with task K.3. For a member of the type 17 in the
    /// point class of a node (`circular_pattern_class`, 0xb378e0, of the type classes of the circular patterns, task
    /// K.3). If the types tables are not complete (refer to [`crate::system::type_classes::TypeClasses::type_class`]).
    fn add_coincident_line_to_centres(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        if b.in_partition || !self.use_type_classes() {
            return;
        }
        // The three stacks of the original, each with its top at the end.
        let mut points: Vec<Id<GNode>> = Vec::new();
        let mut circles: Vec<Id<TypeClass>> = Vec::new();
        let mut lines: Vec<Id<TypeClass>> = Vec::new();
        // The nodes are in a temporary list: the global data of the object (+8, the system +24) gives the active tt.
        let tt = self.active_tt(b.system);
        let type_class = |s: &Self, g: Id<GNode>| s.type_classes.type_class(g, GComp::of_kind(s.geometry(g).kind), tt);
        let point_class = |s: &Self, g: Id<GNode>| s.type_classes.type_class(g, GComp::POSITION, tt);
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let Some(class) = type_class(self, g) else {
                continue;
            };
            if self.class_fixed_member(class, None).is_none() {
                continue;
            }
            let kind = self.geometry(g).kind.0;
            if self.type_classes.class(class).items.is_empty() {
                if kind == 0 {
                    continue;
                }
                let Some(point_class) = point_class(self, g) else {
                    continue;
                };
                if self.type_classes.class(point_class).items.is_empty() && !self.circular_pattern_centre(point_class) {
                    continue;
                }
            }
            match kind {
                0 => points.push(g),
                1 => {
                    if !lines.contains(&class) {
                        lines.push(class);
                    }
                }
                2 | 3 | 12 | 17 => {
                    let point_class = point_class(self, g)
                        .expect("a circle in add_coincident_line_to_centres (0x25bfe0) has a point class");
                    if self
                        .class_fixed_member(point_class, Some(GeometryKind::POINT))
                        .is_none()
                        && !circles.contains(&class)
                    {
                        circles.push(class);
                    }
                }
                _ => {}
            }
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let at = |s: &Self, x: Id<GNode>| {
            crate::construct::geometry::BondGeometry {
                frustum: None,
                ..s.bond_geometry(x)
            }
            .value(&view)
        };
        while let Some(class) = circles.pop() {
            let circle = self
                .class_fixed_member(class, None)
                .expect("a flagged circle class has a fixed member");
            let centre = at(self, circle);
            if points.iter().rev().any(|&p| linear > (centre - at(self, p)).length()) {
                continue;
            }
            for &line_class in lines.iter().rev() {
                let line = self
                    .class_fixed_member(line_class, None)
                    .expect("a flagged line class has a fixed member");
                let geometry = crate::construct::geometry::BondGeometry {
                    frustum: None,
                    ..self.bond_geometry(line)
                };
                let (base, direction) = (
                    geometry.line_base_point(&view),
                    geometry.line_direction(&view, true, true),
                );
                self.record_line_reads(line, &[LineRead::Point, LineRead::Direction]);
                assert!(
                    linear <= (centre - base).cross(direction).abs(),
                    "make_fixed_concentric_point (0x5f17c0) of a fixed circle with a fixed line through its centre in \
                     add_coincident_line_to_centres (0x25bfe0): DCM2_g_node::fix and now_fixed of the type classes \
                     come with task K.3"
                );
            }
        }
    }

    /// `DCM2_type_class::fixed_member(false, null, kind)` (0xb33e10): the first member of the class (the list +72,
    /// from the head) with the global fixed state 0 ([`Self::global_fixed_state`]) and, for `Some(kind)`, the
    /// geometry type `kind`. `None` gives the original `NOT_GEOMETRY`. O(m) in the members.
    pub(crate) fn class_fixed_member(&self, class: Id<TypeClass>, kind: Option<GeometryKind>) -> Option<Id<GNode>> {
        self.type_classes
            .class(class)
            .members
            .iter()
            .copied()
            .find(|&m| self.global_fixed_state(m) == 0 && kind.is_none_or(|k| self.geometry(m).kind == k))
    }

    /// The walk of the point class `class` in `add_coincident_line_to_centres` (0x25bfe0, the decompiled lines after
    /// LABEL_45): `true` if a member has a circular pattern class (`DCM2_g_node::circular_pattern_class`, 0xb378e0)
    /// with no fixed member and an active bond to a pattern star with an active angle or centre. Only a circular
    /// pattern node (the type 17) has a circular pattern class. O(m) in the members.
    ///
    /// # Panics
    ///
    /// For a member of the type 17: the type classes of the circular patterns come with task K.3.
    fn circular_pattern_centre(&self, class: Id<TypeClass>) -> bool {
        for &m in &self.type_classes.class(class).members {
            assert!(
                self.geometry(m).kind != GeometryKind::CIRCULAR_PATTERN,
                "circular_pattern_class (0xb378e0) of a circular pattern in add_coincident_line_to_centres (0x25bfe0) \
                 comes with task K.3"
            );
        }
        false
    }

    /// Slot 26 (`glist`) of a set g node: its member list. O(1).
    ///
    /// # Panics
    ///
    /// For a relative transform node: the port keeps no member list of it (task K.3).
    fn set_glist(&self, g: Id<GNode>) -> Id<NodeList<GNode>> {
        assert!(
            self.is_app_set(g),
            "the member list of a relative transform node in add_between_all_fixed (0x262bc0) comes with task K.3"
        );
        self.set_members_list(g)
    }

    /// The nodes of `list` from its head, each set followed by the nodes of its member list (recursively): the walk of
    /// `DCM2_g_node_list::reset_int` (0x725570). O(n).
    fn all_list_nodes(&self, list: Id<NodeList<GNode>>) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            out.push(g);
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                out.extend(self.all_list_nodes(self.set_glist(g)));
            }
        }
        out
    }

    /// `DCM2_between_fixed::move_fixed_in_sets_to_list(list, fixed, null)` (0x2575b0). O(n + m) in the nodes and the
    /// members.
    ///
    /// Each set of `list` (the type bits 0x4000380), from the head: each member, from the head of the member list,
    /// goes to the head of a list. A fixed member (+140 is 0), and a free member of a fixed set that is not dragged
    /// directly (`being_dragged_directly(false)`), gets the negative integer +48 of the set and goes to `fixed`. Each
    /// other member goes to "gt". Then "gt" goes back into the member list (`DCM2_node_list::move_to_list`).
    fn move_fixed_in_sets_to_list(&mut self, list: Id<NodeList<GNode>>, fixed: Id<NodeList<GNode>>) {
        for set in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(set).type_bit & SET_TYPE_BITS != 0 {
                let _ = self.set_glist(set);
                self.take_fixed_set_members(set, fixed);
            }
        }
    }

    /// The first step of `add_set_coincidents` (0x25fb80) and `add_set_tangents` (0x25ea60) on the member list `list`
    /// of a set: the members go to "gext" or to "gtemp" from the head of `list` (slot 20, each to the head). A member
    /// with no really active bond (`no_really_active(false)`) or a frozen member (+140 is 1) goes to "gtemp". Then
    /// "gtemp" goes back into `list` (`DCM2_node_list::move_to_list`). Return "gext", or `None` for a list with less
    /// than two members (the functions then do nothing). O(m) in the members.
    fn split_set_members(&mut self, list: Id<NodeList<GNode>>) -> Option<Id<NodeList<GNode>>> {
        if nodes_of(&self.g_nodes, &self.g_lists, list).len() < 2 {
            return None;
        }
        let (ext, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let target = if self.no_really_active(g) || self.g_nodes[g].fixed == FixedState::FROZEN {
                temp
            } else {
                ext
            };
            self.ph(g, target);
        }
        self.bulk(temp, list);
        self.drop_list(temp);
        Some(ext)
    }

    /// `DCM2_between_fixed::add_set_coincidents(L)` (0x25fb80) on the member list L of a set. O(m²) in the members.
    ///
    /// After [`Self::split_set_members`], each member g of "gext" from its head gets two walks: the members of L
    /// (the members with no really active bond) and then the members of "gext" after g. A pair of a point and a
    /// geometry of the types 1 thru 3 or 12 (in the first walk), or 1 thru 6 or 12 (in the second walk), goes to
    /// `make_coi` (0x25fa40). At the end "gext" goes to the head of L (`DCM2_node_list::move_to_list`), thus L holds
    /// the members of "gext" and then the other members, each group in the sequence of L before the function.
    ///
    /// With `use_type_classes`, the two flags are `DCM2_local_type_class_cacher` objects: `hit` and `cache` read the
    /// local type class of the full component of a member (`DCM2_g_node::local_type_class`, refer to the module
    /// `type_classes/local.rs`). The first cacher holds the classes of the members of "gext" that the walk saw, and a
    /// member with a class there gets no walk. The second cacher, new for each g, holds the classes of the partners
    /// of g: a partner whose class is in one of the two cachers gets no test. Two members share a local class only
    /// after a merge of `add_concentrics` or `add_angular_constraints` (refer to
    /// [`Self::between_fixed_local_classes`]).
    ///
    /// # Panics
    ///
    /// Where [`Self::set_member_make_coi`] panics.
    fn add_set_coincidents(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        let Some(ext) = self.split_set_members(list) else {
            return;
        };
        // The list "gext" has the dimension system of the object (+24): slot 28 (`idim_sys`) of its nodes reads it.
        self.owner.insert(ext, b.system);
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind.0;
        let pair = |a: i32, b: i32, upper: i32| {
            let curve = |t: i32| (1..=upper).contains(&t) || t == 12;
            (a == 0 && curve(b)) || (b == 0 && curve(a))
        };
        let outer = nodes_of(&self.g_nodes, &self.g_lists, ext);
        let others = nodes_of(&self.g_nodes, &self.g_lists, list);
        // Without the type classes, the flags are on the nodes, and each walk sees a node one time: no hit.
        let cachers = self.use_type_classes();
        let mut outer_cache = HashSet::new();
        for (i, &g) in outer.iter().enumerate() {
            if cachers {
                if self.local_cacher_hit(&outer_cache, g) {
                    continue;
                }
                self.local_cacher_cache(&mut outer_cache, g);
            }
            let mut inner_cache = HashSet::new();
            for (&h, upper) in others
                .iter()
                .map(|h| (h, 3))
                .chain(outer[i + 1..].iter().map(|h| (h, 6)))
            {
                if cachers {
                    if self.local_cacher_hit(&outer_cache, h) || self.local_cacher_hit(&inner_cache, h) {
                        continue;
                    }
                    self.local_cacher_cache(&mut inner_cache, h);
                }
                if pair(kind(self, g), kind(self, h), upper) {
                    self.set_member_make_coi(b, g, h);
                }
            }
        }
        self.bulk(ext, list);
        self.owner.remove(&ext);
        self.drop_list(ext);
    }

    /// `DCM2_between_fixed::make_coi(a1, a2)` (0x25fa40) of a pair of members of a set: a point and a curve. O(b) in
    /// the COINCIDENT bonds of the curve, plus the evaluation of a spline.
    ///
    /// - A curve of the types 4 thru 6: `make_para_point_coi(curve, point)` (0x25f690). An existing COINCIDENT of
    ///   the pair ([`Self::bf_coincident`]) with a fixed parameter (`DCM2_h_node::has_fixed_parameter`, 0x859d90) of
    ///   its bond on the curve gives no bond. Else, with parametric limits (slot 66), the point at the lower limit and
    ///   then at the upper limit (slot 61, the side 2) are compared with the point (slot 50): a distance less than
    ///   the linear resolution gives the parameter t of the limit, and [`Self::make_para_point_bond`].
    /// - An ellipse: `make_ellipse_point_coi(curve, point)` (0x25f8f0). The same test of an existing COINCIDENT, with
    ///   the fixed parameter of its pair bond. Then a point on the ellipse (`DCM2_ellipse_coincident_to_point`,
    ///   0x445eb0) makes a bond with help points.
    /// - The other curves: `existing_bond(a1, a2, COINCIDENT)` ([`Self::bf_existing_bond`]) and
    ///   `DCM2_geometries_coincident` (0x5c4ab0). A point that is not on the curve gives no bond, thus the port does no
    ///   test of an existing bond for it. With no existing bond, `make_constraint(a1, a2, COINCIDENT, +40, null,
    ///   true, ...)` (0x5f0ff0, [`Self::make_constraint`]) and the bit 1 of +296 of the new d node.
    ///
    /// # Panics
    ///
    /// For an ellipse that gets a bond: the ellipse bond with help points comes with task C.1gm. Also where
    /// [`Self::make_para_point_bond`] and [`Self::make_constraint`] panic.
    fn set_member_make_coi(&mut self, b: BetweenFixed, a1: Id<GNode>, a2: Id<GNode>) {
        let (curve, point) = if self.geometry(a1).kind.0 == 0 {
            (a2, a1)
        } else {
            (a1, a2)
        };
        let GeometryValue::Point { position } = self.value(point) else {
            unreachable!("a pair of make_coi has a point")
        };
        let globals = self.bond_globals();
        let linear = globals.linear;
        let kind = self.geometry(curve).kind.0;
        let made = match kind {
            4..=6 => {
                self.make_para_point_coi(b, curve, point);
                return;
            }
            3 => {
                if self
                    .bf_coincident(curve, point)
                    .is_some_and(|h| self.bonds[h].pair.is_some_and(|pair| self.has_fixed_parameter(pair)))
                {
                    return;
                }
                ellipse_coincident_to_point(position, &self.bond_geometry(curve), linear, &globals)
            }
            _ => point_on_curve(position, self.value(curve), linear),
        };
        if !made {
            return;
        }
        assert!(
            kind != 3,
            "DCM2_between_fixed::make_coi (0x25fa40) of a point on an ellipse in the members of a set \
             (add_set_coincidents, 0x25fb80): the ellipse bond with help points comes with task C.1gm"
        );
        // `existing_bond` reads only the type classes, thus the port asks it after `DCM2_geometries_coincident`.
        if self.bf_existing_bond(b, a1, a2, ConstraintKind::COINCIDENT) {
            return;
        }
        let d = self.make_constraint(a1, a2, ConstraintKind::COINCIDENT, b.list);
        self.d_nodes[d].flags |= BETWEEN_FIXED;
    }

    /// `DCM2_between_fixed::existing_bond(a1, a2, kind)` (0x25a760). O(b) in the items of the type class of `a1`.
    ///
    /// 1. With no type classes ([`Self::use_type_classes`]), or with the byte +32 (`in_partition`), the result is
    ///    `false`.
    /// 2. `DCM2_type_class::constrained(T2, kind, true, false, true)` (0xb34370) of the type class T1 of `a1`, with the
    ///    type class T2 of `a2` (`DCM2_g_node::type_class`, 0xb39120): no bond gives `false`.
    /// 3. With two fixed nodes (+140 is 0) and a d node D of the bond between fixed geometries (bit 1 of +296), the
    ///    result is `true`. Else the result is `true` only if `a1` and `a2` have one set S (`my_set`) and S is the set
    ///    of D (`DCM2_d_node::inside_set`, 0x40b1b0).
    ///
    /// # Panics
    ///
    /// For a node with no type class: the original reads the null class.
    fn bf_existing_bond(&self, b: BetweenFixed, a1: Id<GNode>, a2: Id<GNode>, kind: ConstraintKind) -> bool {
        if !self.use_type_classes() || b.in_partition {
            return false;
        }
        let class = |g: Id<GNode>| {
            self.node_type_class(g)
                .unwrap_or_else(|| panic!("existing_bond (0x25a760) reads the null type class of a node"))
        };
        let Some(h) = self.type_class_constrained(class(a1), class(a2), kind.0, true, false, true) else {
            return false;
        };
        let d = self.bonds[h].d_node;
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FIXED;
        if fixed(a1) && fixed(a2) && self.d_nodes[d].flags & BETWEEN_FIXED != 0 {
            return true;
        }
        let set = self.my_set(a1);
        set.is_some() && set == self.my_set(a2) && set == self.d_inside_set(d)
    }

    /// `DCM2_between_fixed::make_para_point_coi(curve, point)` (0x25f690) of the fixed point `point` on the fixed
    /// parametric curve `curve`. The result (`true` for a curve with limits that makes or finds no bond) is not read
    /// by the callers. O(b) in the COINCIDENT bonds of the curve, plus the evaluation of the curve.
    ///
    /// 1. An existing COINCIDENT of the pair ([`Self::bf_coincident`]) with a fixed parameter of its bond on the curve
    ///    (`DCM2_h_node::has_fixed_parameter`, 0x859d90) gives no bond.
    /// 2. The position P of the point (slot 400 with `true`), then the limits of the curve (slot 66): no limits give
    ///    no bond.
    /// 3. The points of the curve at the lower limit, then at the upper limit (slot 61 with `transformed` and the side
    ///    2): the original evaluates the two before the compare. If L > |A − P| at the lower limit, its parameter, else
    ///    if L > |B − P| at the upper limit, its parameter, goes to [`Self::make_para_point_bond`]. Else no bond.
    fn make_para_point_coi(&mut self, b: BetweenFixed, curve: Id<GNode>, point: Id<GNode>) {
        if self
            .bf_coincident(curve, point)
            .is_some_and(|h| self.has_fixed_parameter(h))
        {
            return;
        }
        let GeometryValue::Point { position } = self.value(point) else {
            unreachable!("make_para_point_coi (0x25f690) has a point")
        };
        let globals = self.bond_globals();
        let geometry = self.bond_geometry(curve);
        let limits = geometry.spline_limits();
        if !limits.limited {
            return;
        }
        let at = |t: f64| {
            crate::construct::spline_root::curve_point(
                &geometry,
                &globals.view,
                t,
                crate::construct::spline_root::PN_DEFAULT,
            )
        };
        let (low, high) = (at(limits.lo), at(limits.hi));
        let t = if globals.linear > (low - position).length() {
            limits.lo
        } else if globals.linear > (high - position).length() {
            limits.hi
        } else {
            return;
        };
        self.make_para_point_bond(b, curve, point, position, t);
    }

    /// `DCM2_between_fixed::duplicate_external_coi_on_para(curve, point)` (0x2619c0): `true` if the walk made a copy of
    /// a COINCIDENT of `point` to a curve of the identity class of `curve`. O(b) in the bonds of the point.
    ///
    /// With the byte +32 (in the partition), the result is `false`. Else each bond of the point (all the bonds of the
    /// list +168, from the head) that is passive (+52 is not 0), has a COINCIDENT d node with no bit 1 of +296 (not
    /// between fixed), and whose pair is on a node of the identity class of `curve` (+144, more than 0) is a
    /// candidate if `has_fixed_parameter` of the pair and slot 107 of the d node (`satisfied(true, false, false)`)
    /// are `true`. Each candidate gets `duplicate_bond_with_parameters` (0x2617d0) and the `make_fixed_parameter` of
    /// its copy, and the result is `true`.
    ///
    /// # Panics
    ///
    /// For a candidate pair with a fixed parameter: the satisfied test and the copy of the bond have no port (task
    /// C.1ml).
    fn duplicate_external_coi_on_para(&self, b: BetweenFixed, curve: Id<GNode>, point: Id<GNode>) -> bool {
        if b.in_partition {
            return false;
        }
        let class = self.g_nodes[curve].identity_class;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[point].bonds) {
            let d = self.bonds[h].d_node;
            if !self.bonds[h].passive
                || self.d_nodes[d].kind != ConstraintKind::COINCIDENT
                || self.d_nodes[d].flags & BETWEEN_FIXED != 0
            {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.g_nodes[self.bonds[pair].g_node].identity_class;
            if other > 0 && other == class && self.has_fixed_parameter(pair) {
                crate::system::t_nodes::t_node_stop(
                    "the satisfied test and duplicate_bond_with_parameters (0x2617d0) of \
                     DCM2_between_fixed::duplicate_external_coi_on_para",
                    0x26_19c0,
                );
            }
        }
        false
    }

    /// `DCM2_between_fixed::point_para_coi_possible(point, curve)` (0x25ae90): `true` if a TANGENT of `curve`
    /// (`store_all_active(7)`, read from the top) goes to a node that is not fixed (+140 is not 0) and is coincident
    /// to `point` (`DCM2_g_node::coincident_to`). O(b) in the bonds of the curve and of the point.
    fn point_para_coi_possible(&self, point: Id<GNode>, curve: Id<GNode>) -> bool {
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(curve, ConstraintKind::TANGENT, None, &mut tangents);
        tangents.iter().rev().any(|&h| {
            let other = self.other_node(h);
            self.g_nodes[other].fixed != FixedState::FIXED && self.coincident_to(point, other)
        })
    }

    /// The bond of `make_para_point_coi` (0x25f690) at the parameter `t` of the curve `curve`, and
    /// `make_bond_with_help_points(curve, point, h1, h2, COINCIDENT, a6)` (0x25f4d0) with `a6` = not `in_partition`.
    /// O(n) in the p nodes of the two geometries.
    ///
    /// 1. A `DCM2_help_point_dimension` of the type 6: the help point 1 on the curve gets `new_parameter(t)` (slot 8),
    ///    and the help point 2 on the point gets `new_vector(position)`. Then `new_value` of each help point with
    ///    itself (slot 6) and `reset_transform(false)`: the transforms of a new help point are 0, thus these two do
    ///    not change it.
    /// 2. The d node constructor (0x405980) with the dimension, at the head of the list D (+40), `just_constructed`,
    ///    slot 51 (`initialise(0, true, false)`, with slot 210 `update_type_classes(true, true)`), and the bit 1 (the
    ///    value 2) of +296.
    /// 3. With `a6`: the first bond, then its pair, if its g node is an alias parametric (slot 3 gives 3):
    ///    `make_fixed_parameter(end 0)` (0x85a5a0), and with no t nodes, the d node of the parameter bond (+120) of
    ///    the p node gets the bit 1 of +296.
    ///
    /// `make_para_point_coi` calls `use_t_nodes` before the make, and does not use the result.
    ///
    /// # Panics
    ///
    /// If the p node has no parameter bond: the original then stops (`BUG`). Also for the panics of
    /// [`Self::make_fixed_t_parameter`].
    fn make_para_point_bond(&mut self, b: BetweenFixed, curve: Id<GNode>, point: Id<GNode>, position: Vec2, t: f64) {
        let limits = self.bond_geometry(curve).spline_limits();
        let tol = self.globals.resolutions.relative;
        let mut help = crate::model::help_parameter::HelpParameter::new(false);
        help.new_parameter(t, limits, tol);
        let kind = self.geometry(point).kind;
        let mut source = crate::model::help_vector::VectorEnd::new(kind).expect("a point has a help vector");
        source.new_vector(position);
        let d = self.construct_plain_d_node(curve, point, ConstraintKind::COINCIDENT, b.list);
        self.just_constructed(d);
        let data = &mut self.d_nodes[d].data;
        let mut end = crate::model::help_parameter::ParameterEnd::new(false);
        end.help = help;
        // The d node constructor gives the end of the point no help object (measured with `gdb` in the wide model
        // 6973: the end +40 of the data has a null +24 after the constructor, and `DCM2_dim_end::jiggle_help_points`
        // does not increment the jiggle factor for it). Thus only the end of the curve has a help point.
        data.help_points = [true, false];
        data.parameters[0] = Some(end);
        data.help_point_source[0] = Some(help);
        data.vector_source[1] = Some(source);
        self.initialise_new_d_node(d);
        self.update_type_classes_of_new_d(b.system, d);
        self.d_nodes[d].flags |= BETWEEN_FIXED;
        if b.in_partition {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        for h in [h1, h2] {
            let g = self.bonds[h].g_node;
            if !self.alias_is_parametric(g) {
                continue;
            }
            if self.use_t_nodes(b.system) {
                // With t nodes, the t node of the bond and no bit of a parameter bond.
                self.make_fixed_t_parameter(h, 0);
                continue;
            }
            let p = self.make_fixed_parameter(h, 0);
            let Some(parameter) = self.p_nodes.nodes[p].parameter_bond else {
                panic!(
                    "the p node of make_bond_with_help_points (0x25f4d0) has no parameter bond: the original stops (BUG)"
                )
            };
            let pd = self.bonds[parameter].d_node;
            self.d_nodes[pd].flags |= BETWEEN_FIXED;
        }
    }

    /// `DCM2_between_fixed::coincident(a1, a2, &h)` (0x25bdb0): the first active COINCIDENT bond h of `a1`, from the
    /// top of the stack of `store_all_active(6)`, whose other node is in the identity class (+144, more than 0) of
    /// `a2`. If `a1` and `a2` are in one set, the two nodes of the bond must also be in the sets of `a1` and `a2`. Else
    /// the fixed states (+140) of `a1` and of the node of h, and of `a2` and of the other node, must be both 0 or both
    /// not 0. O(b) in the bonds of `a1`.
    fn bf_coincident(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<crate::system::nodes::Bond>> {
        let set = self.my_set(a1);
        let same_set = set.is_some() && set == self.my_set(a2);
        let fixed = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FIXED;
        self.active_stack(a1, ConstraintKind::COINCIDENT)
            .into_iter()
            .find(|&h| {
                let other = self.other_node(h);
                let class = self.g_nodes[other].identity_class;
                if class <= 0 || self.g_nodes[a2].identity_class != class {
                    return false;
                }
                let own = self.bonds[h].g_node;
                if same_set {
                    self.my_set(own) == set && self.my_set(other) == self.my_set(a2)
                } else {
                    fixed(a1) == fixed(own) && fixed(a2) == fixed(other)
                }
            })
    }

    /// `DCM2_between_fixed::add_set_tangents(L)` (0x25ea60) on the member list L of a set. O(m²) in the members.
    ///
    /// After [`Self::split_set_members`], each member g of "gext" from its head that is not a line gets a walk of L
    /// with `DCM2_can_be_simple_tangent` (the types 1 thru 3 and 12, not two lines), and each member g a walk of the
    /// members of "gext" after g with `DCM2_can_be_simple_tangent` or `DCM2_can_be_tangent` (the tangent types of
    /// 0x3C107E, not two lines). At the end "gext" goes to the head of L. The flags are as in
    /// [`Self::add_set_coincidents`].
    ///
    /// # Panics
    ///
    /// For a pair of tangent types: `DCM2_geometries_tangent`, `tangent_at_end`, and the d nodes of the function come
    /// with task C.1gm.
    fn add_set_tangents(&mut self, list: Id<NodeList<GNode>>) {
        let Some(ext) = self.split_set_members(list) else {
            return;
        };
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind;
        let simple = |a: GeometryKind, b: GeometryKind| {
            let t = |k: GeometryKind| matches!(k.0, 1..=3 | 12);
            t(a) && t(b) && (a.0 != 1 || b.0 != 1)
        };
        let any = |a: GeometryKind, b: GeometryKind| {
            has_type(TANGENT_TYPES, a) && has_type(TANGENT_TYPES, b) && (a.0 != 1 || b.0 != 1)
        };
        let outer = nodes_of(&self.g_nodes, &self.g_lists, ext);
        let others = nodes_of(&self.g_nodes, &self.g_lists, list);
        for (i, &g) in outer.iter().enumerate() {
            let a = kind(self, g);
            let first = a != GeometryKind::LINE && others.iter().any(|&h| simple(a, kind(self, h)));
            let second = outer[i + 1..].iter().any(|&h| any(a, kind(self, h)));
            assert!(
                !first && !second,
                "the tangents of the members of a set in add_set_tangents (0x25ea60) come with task C.1gm"
            );
        }
        self.bulk(ext, list);
        self.drop_list(ext);
    }

    /// The geometry types of a list of fixed geometries for which the port has the between-fixed constraints. One
    /// fixed geometry gives no pair, thus the callers test only a list of two or more. O(n).
    ///
    /// A fixed variable (the type 13, for example the rho variable of a rigid conic) goes into no group of
    /// `add_coincidents` (0x262540), and `add_tangents` (0x261000) skips it: `DCM2_tangent_geometry_type` and
    /// `DCM2_can_be_tangent` give `false` for it, and the flag FA is only for the types 1 thru 3 and 12.
    ///
    /// A fixed t node (the type 27, refer to [`crate::system::t_nodes`]) is the same: no group of `add_coincidents`
    /// takes the type 27, the tangent types (0x3C107E) do not include it, `add_coincident_line_to_centres` (0x25bfe0)
    /// acts only on the types 0, 1, 2, 3, 12, and 17, and `add_equal_radii` (0x25cb70) only on circles.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, a circle, an ellipse, a spline, a conic, a parametric curve, a
    /// variable, or a t node (task K.3).
    fn assert_between_fixed_kinds(&self, list: &[Id<GNode>]) {
        for &g in list {
            let kind = self.geometry(g).kind;
            assert!(
                matches!(
                    kind,
                    GeometryKind::POINT
                        | GeometryKind::LINE
                        | GeometryKind::CIRCLE
                        | GeometryKind::ELLIPSE
                        | GeometryKind::SPLINE
                        | GeometryKind::CONIC
                        | GeometryKind::PARAMETRIC
                        | GeometryKind::NUMBER
                        | GeometryKind::T_NODE
                ),
                "the between-fixed constraints of a fixed geometry of type {} are not ported: task K.3",
                kind.0
            );
        }
    }

    /// `DCM2_between_fixed::add_coincidents` (0x262540): a coincident (type 6) for each fixed point on a fixed line,
    /// then on a fixed geometry of the types 2, 3, or 12 (decompiled line 169), then on a fixed geometry of the types 4
    /// thru 6 (line 211, a spline is 5). The other types go into no group. `g_fixed` is the list "g_fixed" from its
    /// head. O(p·c).
    ///
    /// # Panics
    ///
    /// For the large model (more than 10000 points and more than 10000 lines, `add_fast_point_line_coincidents`).
    fn add_coincidents(&mut self, b: BetweenFixed, g_fixed: &[Id<GNode>]) {
        let of = |kinds: &[i32]| -> Vec<Id<GNode>> {
            g_fixed
                .iter()
                .copied()
                .filter(|&g| kinds.contains(&self.geometry(g).kind.0))
                .collect()
        };
        let (points, lines, circles, others) = (of(&[0]), of(&[1]), of(&[2, 3, 12]), of(&[4, 5, 6]));
        if points.is_empty() {
            return;
        }
        assert!(
            points.len() <= LARGE_MODEL || lines.len() <= LARGE_MODEL,
            "add_fast_point_line_coincidents (0x25af90) is not ported: task K.3"
        );
        self.add_point_curve_coincidents(b, &points, &lines);
        self.add_point_curve_coincidents(b, &points, &circles);
        self.add_point_curve_coincidents(b, &points, &others);
    }

    /// `DCM2_between_fixed::add_point_curve_coincidents(P, X)` (0x261c70): for each point p, then for each curve c,
    /// in the order of "g_fixed", a coincident (p, c) if p is on c (`DCM2_geometries_coincident`, 0x5c4ab0) and
    /// `valid_intersection_point(p, c)` is true. O(p·c·bonds).
    ///
    /// The flagged sets of the original (decompiled lines 107 thru 142 and line 300) skip the identicals of each
    /// point and of each curve with a coincident:
    ///
    /// - The flag of the points: `push(p)` gives `false` for a point that is an identical of an earlier point, and
    ///   the original skips it. Else `DCM2_g_node::stack_identicals(stack, null, 0)` (0x5fc540, then
    ///   `DCM2_g_node_util::stack_identicals` 0x606310 with a5 to a8 false) puts p and each node that active identity
    ///   bonds (bit 0 at d +296) connect to p into the stack, and each node of the stack into the flag.
    /// - The flag of the curves, new for each point: after a coincident, `push_identicals` (0x5ef0b0) of the curve
    ///   flags the curve and its identicals through the active bonds. A flagged curve gets no test.
    ///
    /// Only the membership of the two flags changes the result, thus the port uses
    /// [`Self::flag_active_identicals`] for the two walks.
    ///
    /// The gate of decompiled lines 132 to 147 and 261 to 277: with the byte +32 equal to 1, each pair gets the
    /// test. Else the gate is open if a node of the stack of p has a bond that is not between fixed
    /// (`no_really_active`), and a closed gate skips each curve with only between-fixed bonds. A coincident opens
    /// the gate for the next curves of p (line 301).
    ///
    /// # Panics
    ///
    /// With t nodes, for a point on an ellipse: the original makes a bond with help points there (the decompiled lines
    /// 305 thru 340, task C.1ml). For the panics of [`Self::parametric_pair`].
    fn add_point_curve_coincidents(&mut self, b: BetweenFixed, points: &[Id<GNode>], curves: &[Id<GNode>]) {
        if curves.is_empty() {
            return;
        }
        // With a curve of the types 4 thru 6 in X (decompiled lines 72 thru 104), each pair takes the parametric branch
        // (refer to `parametric_pair`).
        let parametric = curves.iter().any(|&c| matches!(self.geometry(c).kind.0, 4..=6));
        let linear = self.globals.resolutions.linear;
        let mut flagged_points = HashSet::new();
        for &p in points {
            if flagged_points.contains(&p) {
                continue;
            }
            let mut identicals = HashSet::new();
            self.flag_active_identicals(p, &mut identicals);
            let GeometryValue::Point { position } = self.value(p) else {
                unreachable!("the list of the points holds a point")
            };
            let mut open = b.in_partition || identicals.iter().any(|&x| !self.no_really_active(x));
            flagged_points.extend(identicals);
            let mut flagged_curves = HashSet::new();
            for &c in curves {
                if flagged_curves.contains(&c) {
                    continue;
                }
                if parametric {
                    self.parametric_pair(b, p, c, open);
                    continue;
                }
                if !open && self.no_really_active(c) {
                    continue;
                }
                // `DCM2_gm_distance_to_point` (0x5c2ec0) reads the direction of a line, then its base point.
                self.record_line_reads(c, &[LineRead::Direction, LineRead::Point]);
                let on = if self.geometry(c).kind == GeometryKind::ELLIPSE {
                    self.assert_no_part_child([p, c], "DCM2_ellipse_coincident_to_point", 0x445eb0);
                    let globals = self.bond_globals();
                    let on = ellipse_coincident_to_point(position, &self.bond_geometry(c), linear, &globals);
                    if on && self.use_t_nodes(b.system) {
                        crate::system::t_nodes::t_node_stop(
                            "the bond with help points of a fixed point on a fixed ellipse (DCM2_ellipse_projected_point \
                             and make_bond_with_help_points, 0x25f4d0) of add_point_curve_coincidents",
                            0x26_1c70,
                        );
                    }
                    on
                } else {
                    point_on_curve(position, self.value(c), linear)
                };
                if on && self.valid_intersection_point(p, position, c) {
                    self.make_between_fixed(b, p, c, ConstraintKind::COINCIDENT);
                    self.flag_active_identicals(c, &mut flagged_curves);
                    open = true;
                }
            }
        }
    }

    /// The parametric branch of `add_point_curve_coincidents` (0x261c70, the decompiled lines 170 thru 255) for the
    /// point `p` and the curve `c` of a list X with a curve of the types 4 thru 6, with the gate `open`. O(b) in the
    /// bonds of the two nodes, plus the evaluation of the curve.
    ///
    /// 1. `duplicate_external_coi_on_para(c, p)` ([`Self::duplicate_external_coi_on_para`]): `true` ends the pair.
    /// 2. A closed gate and `no_really_active(c)` end the pair.
    /// 3. With `use_t_nodes`: `make_para_point_coi(c, p)` ([`Self::make_para_point_coi`]), whose result is not read.
    /// 4. If `point_para_coi_possible(p, c)` ([`Self::point_para_coi_possible`]) is `true`, the original makes the
    ///    help points of the dimensions of the point on the curve (`DCM2_gm_generate_dimensions(p, c, 5)`) and a
    ///    COINCIDENT with help points at the first one within the linear resolution that has no existing bond. Else
    ///    the pair ends with no change of the gate and of the flags.
    ///
    /// Measured with `gdb` in the `feat` session of the seed 1939 (with t nodes): two pairs with
    /// `duplicate_external_coi_on_para`, `make_para_point_coi`, and `point_para_coi_possible`, and no
    /// `make_bond_with_help_points`.
    ///
    /// # Panics
    ///
    /// At step 4 with `point_para_coi_possible`: `DCM2_gm_generate_dimensions` and the bond with help points have no
    /// port here (task C.1ml). For the panics of [`Self::duplicate_external_coi_on_para`] and
    /// [`Self::make_para_point_coi`].
    fn parametric_pair(&mut self, b: BetweenFixed, p: Id<GNode>, c: Id<GNode>, open: bool) {
        if self.duplicate_external_coi_on_para(b, c, p) || (!open && self.no_really_active(c)) {
            return;
        }
        if self.use_t_nodes(b.system) {
            self.make_para_point_coi(b, c, p);
        }
        if self.point_para_coi_possible(p, c) {
            crate::system::t_nodes::t_node_stop(
                "DCM2_gm_generate_dimensions and make_bond_with_help_points of a possible point on a parametric curve \
                 in DCM2_between_fixed::add_point_curve_coincidents",
                0x26_1c70,
            );
        }
    }

    /// `DCM2_g_node_util::valid_intersection_point(p, c, null)` (0x604500): `true` if c is not a line. For a line,
    /// `false` if an active coincident of p (type 6, also a between-fixed one) has a fixed line o that intersects c
    /// more than L from p. Parallel lines do not intersect. O(bonds).
    ///
    /// The coincidents come from `store_all_active(6, stack, null)` ([`Self::active_stack`]), and the loop reads them
    /// from the top of the stack. The original skips a line o in the identity class of c (g +144 more than 0, which
    /// `prune_identity` writes). For each other line o, `DCM2_lines_intersect(c, o)` (0x5caa30) makes the ray of c,
    /// then the ray of o: each ray reads the base point (slot 169, `value`), then the direction (slot 172). A part
    /// child records these reads.
    fn valid_intersection_point(&self, p: Id<GNode>, position: Vec2, c: Id<GNode>) -> bool {
        if self.geometry(c).kind != GeometryKind::LINE {
            return true;
        }
        let GeometryValue::Line { point, direction } = self.value(c) else {
            unreachable!("a line has the value of a line")
        };
        let r = &self.globals.resolutions;
        let class = self.g_nodes[c].identity_class;
        for h in self.active_stack(p, ConstraintKind::COINCIDENT) {
            let o = self.other_node(h);
            if self.geometry(o).kind != GeometryKind::LINE
                || self.g_nodes[o].fixed != FixedState::FIXED
                || (class > 0 && self.g_nodes[o].identity_class == class)
            {
                continue;
            }
            let GeometryValue::Line { point: q, direction: e } = self.value(o) else {
                unreachable!("a line has the value of a line")
            };
            self.record_line_reads(c, &[LineRead::Point, LineRead::Direction]);
            self.record_line_reads(o, &[LineRead::Point, LineRead::Direction]);
            if let Some(x) = lines_intersect(point, direction, q, e, r.angular)
                && (x - position).length() > r.linear
            {
                return false;
            }
        }
        true
    }

    /// `DCM2_g_node::no_really_active(g, false)` (0x5e44b0): `true` if g has no active bond, or if each active bond
    /// has a between-fixed d node. The function reads only the first c bonds from the head, with c the active count
    /// (+16 of the bond list, decompiled lines 16 to 19 and 36 to 43). Thus a passive bond has no effect. O(bonds).
    pub(crate) fn no_really_active(&self, g: Id<GNode>) -> bool {
        self.active_bonds(g)
            .into_iter()
            .all(|h| self.d_nodes[self.bonds[h].d_node].flags & BETWEEN_FIXED != 0)
    }

    /// `DCM2_between_fixed::add_tangents` (0x261000): a tangent (type 7) for each pair (i, j) of fixed curves, j after
    /// i in "g_fixed", that `DCM2_geometries_tangent` (0x5cd530) accepts. Two lines are never a pair, and two curves
    /// that have only between-fixed bonds are not a pair (the flag FA). The last node is never i. O(f²).
    ///
    /// The byte +32 (decompiled line 209) acts only on a pair that `DCM2_can_be_simple_tangent` refuses, and the
    /// lines, the circles, and the ellipses are simple tangents. With `use_t_nodes` (refer to
    /// [`crate::system::t_nodes`]), a pair with an ellipse takes the path of a pair that is not simple: thus
    /// `partition()` (the byte +32 is 1) makes no tangent between a fixed ellipse and a fixed line. A j in the identity
    /// class of i (g +144 more than 0) gets no test. Each other pair gets [`geometries_tangent`], which records the
    /// reads of a part child.
    ///
    /// Measured with `gdb` in the feat session of the seed 3005 (with t nodes): in `partition()`, `add_tangents` calls
    /// `DCM2_geometries_tangent` for each pair of a line and a circle, and for no pair with an ellipse. Thus the fixed
    /// line 43, which touches the fixed ellipse 57, stays in the system of its relative transform.
    ///
    /// # Panics
    ///
    /// For a pair that is not a simple tangent (for example a spline, a tangent type of the mask 0x3C107E of
    /// `DCM2_tangent_geometry_type`, 0x5c15d0) with the type classes and the byte +32 equal to 0: the tangents at a
    /// point (decompiled lines 159 to 204) come with task B.3. Also where [`geometries_tangent`] panics.
    fn add_tangents(&mut self, b: BetweenFixed, g_fixed: &[Id<GNode>]) {
        let kind = |s: &Self, g: Id<GNode>| s.geometry(g).kind;
        let (mut n, mut lines) = (0, 0);
        let mut run = false;
        for &g in g_fixed {
            if has_type(TANGENT_TYPES, kind(self, g)) {
                n += 1;
                lines += i32::from(kind(self, g) == GeometryKind::LINE);
                if n != 1 && n > lines {
                    run = true;
                    break;
                }
            }
        }
        if !run {
            return;
        }
        // Decompiled line 42: the flag FA is only for the types 1 thru 3 and 12.
        let alone: HashSet<_> = g_fixed
            .iter()
            .copied()
            .filter(|&g| matches!(kind(self, g).0, 1..=3 | 12) && self.no_really_active(g))
            .collect();
        let linear = self.globals.resolutions.linear;
        let mut done = HashSet::new();
        for (index, &i) in g_fixed.iter().enumerate().take(g_fixed.len().saturating_sub(1)) {
            if done.contains(&i) || !has_type(TANGENT_TYPES, kind(self, i)) {
                continue;
            }
            self.flag_identicals(i, &mut done);
            let mut partners = HashSet::new();
            for &j in &g_fixed[index + 1..] {
                // Decompiled line 87: j in the identity class of i (g +144 more than 0) gets no test.
                let class = self.g_nodes[i].identity_class;
                let same_class = class > 0 && self.g_nodes[j].identity_class == class;
                let both_curves = has_type(TANGENT_TYPES, kind(self, j))
                    && !(kind(self, i) == GeometryKind::LINE && kind(self, j) == GeometryKind::LINE);
                if same_class || partners.contains(&j) || !both_curves || (alone.contains(&i) && alone.contains(&j)) {
                    continue;
                }
                // Decompiled lines 96 thru 106: with `use_t_nodes`, a pair with an ellipse goes to the type class
                // path, as a pair that `DCM2_can_be_simple_tangent` (0x5c15f0, the types 1 thru 3 and 12, and not two
                // lines) refuses. The byte +16 sends both to line 156, and else the options of line 107 decide: the
                // same test as `use_type_classes`.
                let simple_type = |k: GeometryKind| matches!(k.0, 1..=3 | 12);
                let t_ellipse = self.use_t_nodes(b.system)
                    && (kind(self, i) == GeometryKind::ELLIPSE || kind(self, j) == GeometryKind::ELLIPSE);
                if t_ellipse || !(simple_type(kind(self, i)) && simple_type(kind(self, j))) {
                    // Lines 107 to 121 (`use_type_classes`, options 1038100 and 10510), then line 156 (the byte +32).
                    if !self.use_type_classes() || b.in_partition {
                        continue;
                    }
                    panic!(
                        "the tangents at a point (slot 376 of the type class and make_tangent_at_point, 0x260bb0) of \
                         DCM2_between_fixed::add_tangents (0x261000) for the types {} and {} come with task B.3",
                        kind(self, i).0,
                        kind(self, j).0
                    );
                }
                let globals = self.bond_globals();
                if geometries_tangent(&self.bond_geometry(i), &self.bond_geometry(j), linear, &globals) {
                    // `set_circle_root` of the new TANGENT reads a part child in `measured_circle_root` (refer to
                    // `circle_root::turning_point`).
                    self.make_between_fixed(b, i, j, ConstraintKind::TANGENT);
                    self.flag_identicals(j, &mut partners);
                }
            }
        }
    }

    /// `DCM2_between_fixed::add_equivalents(D, a2)` (0x25d930): the concentrics and the parallels between the fixed
    /// geometries of the system, with the list moves that put the fixed circles first, then the lines, then the
    /// points. The new d nodes go into D. O(n) nodes, plus O(f²) pairs.
    ///
    /// The nodes of an identity class after the first one ("gfil", the test at 0x25de1a) get no test. They come
    /// after the other fixed nodes. `a2` goes into the byte +33: refer to [`Self::keep_free_nodes`].
    ///
    /// A set g node that is not dragged goes to the list "g_sets" (decompiled line 466). After the first loop, each
    /// set of "g_sets", from the head, gives its members (from the head of the member list): a fixed member (+140 is
    /// 0) gets the number minus the number of the set and goes to "g_fixed". A free member of a free set goes to "gt",
    /// which goes back into the member list. After the steps of "g_fixed", `restore_set_members(g_fixed, g_sets)`
    /// (0x257760) puts the members back into their sets. With the byte +32 equal to 0, each free set then gets
    /// `add_angular_constraints` and `add_concentrics` of its member list. At the end "g_fixed", "g_sets", and
    /// "g_drag_fixed" go to the head of the unknown list.
    ///
    /// # Panics
    ///
    /// For a member of a fixed set that is not fixed (the drag tests of the decompiled lines 489 thru 506): task C.1gm.
    /// A dragged set uses [`Self::dragged_set_equivalents_list`].
    pub(crate) fn add_equivalents(&mut self, b: BetweenFixed) {
        let unknown = self.partitions[b.system].unknown;
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let (fixed, temp, gfil) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        let (drag_fixed, trans_only, sets) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        let mut counter = 1;
        while let Some(g) = self.g_lists[unknown].head() {
            self.g_nodes[g].number = counter;
            counter += 1;
            let target = if !self.is_app_set(g) {
                self.equivalents_list(g, [fixed, drag_fixed, trans_only, temp])
            } else if self.being_dragged_directly(g, true) {
                self.dragged_set_equivalents_list(b, g, sets, temp)
            } else {
                sets
            };
            self.ph(g, target);
        }
        self.bulk(temp, unknown);
        for set in nodes_of(&self.g_nodes, &self.g_lists, sets) {
            self.take_fixed_members_for_equivalents(set, fixed, trans_only);
        }
        let mut flagged = HashSet::new();
        while let Some(g) = self.g_lists[fixed].head() {
            let target = if flagged.contains(&g) { gfil } else { temp };
            self.ph(g, target);
            self.flag_identicals(g, &mut flagged);
        }
        self.bulk(temp, fixed);
        self.add_concentrics(b, fixed);
        self.bulk(trans_only, fixed);
        self.add_angular_constraints(b, fixed);
        self.add_angular_constraints(b, drag_fixed);
        self.add_concentrics(b, drag_fixed);
        self.bulk(gfil, fixed);
        self.restore_set_members(fixed, sets);
        if !b.in_partition {
            for set in nodes_of(&self.g_nodes, &self.g_lists, sets) {
                if self.g_nodes[set].fixed != FixedState::FIXED {
                    let members = self.set_members_list(set);
                    self.add_angular_constraints(b, members);
                    self.add_concentrics(b, members);
                }
            }
        }
        self.bulk(fixed, unknown);
        self.bulk(sets, unknown);
        self.bulk(drag_fixed, unknown);
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.g_nodes[g].number = 0;
        }
        for list in [fixed, temp, gfil, drag_fixed, trans_only, sets] {
            self.drop_list(list);
        }
    }

    /// The loop of the members of the set `set` in `add_equivalents` (0x25d930, decompiled lines 466 thru 520). O(m).
    ///
    /// Each member goes from the head of the member list:
    ///
    /// 1. A fixed member (+140 is 0) gets the number −n of the set (+48), and goes to "g_fixed" (`LABEL_49`).
    /// 2. A free member of a free set goes to "gt" (`LABEL_48`).
    /// 3. A free member of a fixed set: if the set is not dragged directly (`being_dragged_directly(false)`), as step 1.
    ///    A dragged set with the drag type 1 (a translation) gives the number −n and "g_trans_only_fixed". A dragged
    ///    set with another drag type gives "gt".
    ///
    /// Then the members of "gt" go back to the member list.
    ///
    /// # Panics
    ///
    /// For a free member of a fixed set (the step 3): the path is ported, but a later step gives a difference in the
    /// matrix session 4481 (task C.1gm).
    fn take_fixed_members_for_equivalents(
        &mut self,
        set: Id<GNode>,
        fixed: Id<NodeList<GNode>>,
        trans_only: Id<NodeList<GNode>>,
    ) {
        let members = self.set_members_list(set);
        let gt = self.temporary_list();
        let number = self.g_nodes[set].number;
        let set_fixed = self.g_nodes[set].fixed == FixedState::FIXED;
        let dragged = set_fixed && self.being_dragged_directly(set, false);
        let translation = dragged && self.g_nodes[set].drag.map_or(7, |d| d.kind) == 1;
        while let Some(m) = self.g_lists[members].head() {
            // Measured in the matrix session 4481: with the steps 3 the walk goes on, and the first difference is a
            // read in `prune_ellipse_rigid_distances` (0xa2aa60). Slot 107 of a line-line DISTANCE passes two help
            // points to `DCM2_dm_distance` (0x395570), which calls `DCM2_dm_best_dimension_points` (0x390540) after
            // `DCM2_m_1d`: the original reads the base point of the line 11 there, and the port reads its direction.
            // The other 74 sessions of this stop go to later stops, and none agrees.
            assert!(
                self.g_nodes[m].fixed == FixedState::FIXED || !set_fixed,
                "a free member of a fixed set in DCM2_between_fixed::add_equivalents (0x25d930): the port gives a \
                 difference in the help points of the satisfied test of a line-line DISTANCE (0x390540), task C.1gm"
            );
            let target = if self.g_nodes[m].fixed == FixedState::FIXED || (set_fixed && !dragged) {
                fixed
            } else if translation {
                trans_only
            } else {
                self.ph(m, gt);
                continue;
            };
            self.g_nodes[m].number = number.wrapping_neg();
            self.ph(m, target);
        }
        self.bulk(gt, members);
        self.drop_list(gt);
    }

    /// `true` for the first test of `add_concentrics` and `add_angular_constraints` (0x25d4a0 lines 29 to 36, 0x259ec0
    /// lines 128 to 158): a node with no active bond that is free (+140 is not 0) goes to "g_done" with no test, if
    /// the manager globals byte +19 and the byte +33 (the argument `a2` of `add_equivalents`, the argument of
    /// `prune_overconstrained` in the prune, and 0 in `partition()`) are 0. O(1).
    fn keep_free_nodes(&self, b: BetweenFixed, g: Id<GNode>) -> bool {
        !self.globals.use_best_code && self.free_with_no_active_bond(b, g)
    }

    /// The part of [`Self::keep_free_nodes`] that `add_set_equal_radii` (0x257fa0, the loop at 0x258043) tests with no
    /// read of the manager globals byte +19: the node has no active bond (+16 of the bond list +168), is free (+140 is
    /// not 0), and the byte +33 is 0. O(1).
    fn free_with_no_active_bond(&self, b: BetweenFixed, g: Id<GNode>) -> bool {
        let byte_33 = !b.in_partition && self.partitions[b.system].autocon_prune;
        self.g_nodes[g].bond_counts.0[0] == 0 && self.g_nodes[g].fixed != FixedState::FIXED && !byte_33
    }

    /// The list of the first loop of `add_equivalents` (0x25d930, decompiled lines 313 thru 460) for the node `g`:
    /// one of `[g_fixed, g_drag_fixed, g_trans_only_fixed, g_temp]`. O(1).
    ///
    /// - A node that `being_dragged_directly(true)` does not accept goes to "g_fixed" if +140 is 0 and its drag status
    ///   is not 8, else to "g_temp".
    /// - A dragged node with +140 not 0 goes to "g_temp". With the drag status 1, it goes to "g_drag_fixed". Else an
    ///   angular geometry (`an_angular_geometry(false)`) with the drag type 1 (translation) goes to
    ///   "g_trans_only_fixed", and each other node goes to "g_temp".
    ///
    /// A set g node uses [`Self::dragged_set_equivalents_list`] or "g_sets" in [`Self::add_equivalents`].
    fn equivalents_list(
        &self,
        g: Id<GNode>,
        [fixed, drag_fixed, trans_only, temp]: [Id<NodeList<GNode>>; 4],
    ) -> Id<NodeList<GNode>> {
        let held = self.g_nodes[g].fixed == FixedState::FIXED;
        let status = self.drag_status(g);
        if !self.being_dragged_directly(g, true) {
            return if held && status != 8 { fixed } else { temp };
        }
        if !held {
            temp
        } else if status == 1 {
            drag_fixed
        } else if self.an_angular_geometry(g) && self.g_nodes[g].drag.map_or(7, |d| d.kind) == 1 {
            trans_only
        } else {
            temp
        }
    }

    /// The list of the first loop of `add_equivalents` (0x25d930, decompiled lines 313 thru 460) for a set g node `g`
    /// that `being_dragged_directly(true)` accepts: "g_sets" or "g_temp". O(f²) in the members.
    ///
    /// 1. A fixed set (+140 is 0) with the drag type 1 goes to "g_sets" (LABEL_57).
    /// 2. Each other fixed set goes to "g_temp". The test of `an_angular_geometry(false)` before (decompiled line 375)
    ///    sends only the drag type 1 to "g_trans_only_fixed", and step 1 took that type.
    /// 3. With the byte +32 equal to 1, a free set goes to "g_temp".
    /// 4. Else (decompiled lines 384 thru 430) the members go onto a stack from the head of the member list. Then
    ///    `add_angular_constraints` and `add_concentrics` of the member list, and each member from the top of the
    ///    stack goes to the head of its list (`DCM2_node::move_to_head`): the member list gets its order back. The set
    ///    goes to "g_sets".
    fn dragged_set_equivalents_list(
        &mut self,
        b: BetweenFixed,
        g: Id<GNode>,
        sets: Id<NodeList<GNode>>,
        temp: Id<NodeList<GNode>>,
    ) -> Id<NodeList<GNode>> {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return if self.g_nodes[g].drag.map_or(7, |d| d.kind) == 1 {
                sets
            } else {
                temp
            };
        }
        if b.in_partition {
            return temp;
        }
        let stack = self.set_members(g);
        let members = self.set_members_list(g);
        self.add_angular_constraints(b, members);
        self.add_concentrics(b, members);
        for &m in stack.iter().rev() {
            move_to_head(&mut self.g_nodes, &mut self.g_lists, m);
        }
        sets
    }

    /// `DCM2_between_fixed::add_concentrics(L)` (0x25d4a0): the lines go to "g_done", the circles stay in L, and the
    /// points go to "g_points" in the order of L. Then the points with the circles, and the circles with the circles
    /// (0x25ce40). At the end L is [the lines] ++ [the points and the circles with their partners]. O(f²).
    ///
    /// The first test of the loop (decompiled lines 29 to 36, [`Self::keep_free_nodes`]) moves a node that is not
    /// fixed and has no active bond to "g_done". It acts on the member list of a set.
    fn add_concentrics(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        if nodes.len() < 2 {
            return;
        }
        let set = self.my_set(nodes[0]);
        let (done, temp, points) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let kind = self.geometry(g).kind;
            if self.keep_free_nodes(b, g) || !has_type(CONCENTRIC_TYPES, kind) {
                self.ph(g, done);
            } else if kind != GeometryKind::POINT {
                self.ph(g, temp);
            } else {
                self.ph(g, points);
                move_to_tail(&mut self.g_nodes, &mut self.g_lists, g);
            }
        }
        self.bulk(temp, list);
        self.pair_concentrics(b, points, list, done, set);
        self.pair_concentrics(b, list, list, done, set);
        self.bulk(done, list);
        for l in [done, temp, points] {
            self.drop_list(l);
        }
    }

    /// `DCM2_between_fixed::add_concentrics(A1, A2, A3, set)` (0x25ce40): each g of A1 goes to A3, then each h of A2
    /// that is concentric with g (`DCM2_geometries_concentric`, 0x5c0580) gets a concentric (type 2) and goes to A3
    /// just after g. The other nodes of A2 keep their order. O(|A1|·|A2|), plus the reads of the identity finder.
    ///
    /// The steps of the original:
    ///
    /// 1. The identity finder of A1 (`initialise(A1, null)`, [`Self::identity_finder`]) and a new flag.
    /// 2. The head g of A1. A point (type 0) with the flag goes to A3 with no test. A point with no flag gets
    ///    `stack_identical(g, false, stack, true)` ([`Self::stack_identical`]), and each node of the stack gets the
    ///    flag. The other types get no flag test.
    /// 3. g goes to A3. Then each head h of A2: if the global fixed state of g or h is 1 (frozen, with no original set),
    ///    or if g and h are fixed and `set` is not null, or if `DCM2_geometry::identical(g, h, L, A, false)`
    ///    (0x5c35e0), h goes to A3 with no d node. Else, if g and h are concentric, h gets the d node and goes to A3.
    ///    Else h goes to "g_temp", which then goes back to A2.
    ///
    /// With A2 the member list of a set (`set`), the concentric pair then gets `add_to_local_type_classes(g, h, A2,
    /// 512)` (0x257860, [`Self::between_fixed_local_classes`]). An identical pair of `add_identicals` has an identity d node, thus
    /// `add_equivalents` puts the second node into "gfil": the flag and the test `identical` act only on a pair that
    /// `add_identicals` did not join.
    ///
    /// # Panics
    ///
    /// Where [`Self::identity_finder`], [`crate::construct::identical::identical`], and the value of a geometry
    /// ([`crate::construct::geometry::BondGeometry::value`]) panic.
    fn pair_concentrics(
        &mut self,
        b: BetweenFixed,
        a1: Id<NodeList<GNode>>,
        a2: Id<NodeList<GNode>>,
        a3: Id<NodeList<GNode>>,
        set: Option<Id<GNode>>,
    ) {
        let tmp = self.temporary_list();
        let finder = self.identity_finder(&nodes_of(&self.g_nodes, &self.g_lists, a1));
        let mut flagged = HashSet::new();
        while let Some(g) = self.g_lists[a1].head() {
            if self.geometry(g).kind == GeometryKind::POINT {
                if flagged.contains(&g) {
                    self.ph(g, a3);
                    continue;
                }
                flagged.extend(self.stack_identical(&finder, g));
            }
            self.ph(g, a3);
            while let Some(h) = self.g_lists[a2].head() {
                let globals = self.bond_globals();
                let (linear, angular) = (globals.linear, globals.angular);
                let frozen = self.global_fixed_state(h) == 1 || self.global_fixed_state(g) == 1;
                let fixed_in_set = self.g_nodes[h].fixed == FixedState::FIXED
                    && self.g_nodes[g].fixed == FixedState::FIXED
                    && set.is_some();
                let (gg, hg) = (self.bond_geometry(g), self.bond_geometry(h));
                if frozen || fixed_in_set || identical(&gg, &hg, linear, angular, false, &globals.view) {
                    self.ph(h, a3);
                } else if geometries_concentric(&gg, &hg, linear, &globals.view) {
                    self.make_between_fixed(b, g, h, ConstraintKind::CONCENTRIC);
                    self.ph(h, a3);
                    if let Some(s) = set {
                        self.between_fixed_local_classes(b.in_partition, g, h, s, GComp::POSITION);
                    }
                } else {
                    self.ph(h, tmp);
                }
            }
            self.bulk(tmp, a2);
        }
        self.drop_list(tmp);
    }

    /// `DCM2_between_fixed::add_angular_constraints(L)` (0x259ec0): the angular geometries stay in L, and the other
    /// nodes go to "g_done". For each angular geometry g, a parallel (type 4) with each parallel h, and a
    /// perpendicular (type 5) with the first perpendicular h, if g has no perpendicular yet. A parallel partner comes
    /// just after g. At the end L is [the other nodes] ++ [the angular geometries]. O(f²).
    ///
    /// The test of the angular geometries is `DCM2_g_node::an_angular_geometry(false)` (0x5913e0, the call at
    /// 0x25a2c5): a line, and also an ellipse or a spline ([`Self::an_angular_geometry`]). Measured in `cb_splines`
    /// with gdb: L is [the spline, the point] at the call, and the unknown list of main is [the spline, the point, the
    /// free point] at the next step (`add_equivalents_to_sets`). Thus the refresh reads the spline first.
    ///
    /// The first loop moves a node that is not fixed and has no active bond to "g_done" ([`Self::keep_free_nodes`],
    /// decompiled lines 128 to 158). Before the tests of a pair (g, h), h goes to "g_done" with no test if the global
    /// fixed state of g or of h is 1 (frozen), if g and h are fixed and L is the member list of a set S (`my_set` of
    /// the head of L), or if g is a line with an identity class (+144 more than 0) that h shares, with S (decompiled
    /// lines 168 to 189). In the member list of a set, a PARALLEL pair then gets `add_to_local_type_classes(g, h, L,
    /// 1)` (0x257860, [`Self::between_fixed_local_classes`]), and a PERPENDICULAR pair `add_local_perpendicular`
    /// (0x257aa0, [`Self::between_fixed_local_perpendicular`]).
    ///
    /// If S is a uni- or bi-scalable set (slot 117), a perpendicular pair gets the PERPENDICULAR only if the scale
    /// direction of S is parallel to g or to h (decompiled lines 218 to 227).
    ///
    /// # Panics
    ///
    /// For a part child with no cache that is not a line ([`System::record_line_reads`]), and where
    /// [`crate::construct::geometry::BondGeometry::direction`] panics.
    fn add_angular_constraints(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        if nodes.len() < 2 {
            return;
        }
        let set = self.my_set(nodes[0]);
        // v47: slot 117 (`any_kind_of_anisotropically_scalable_set`) of the set of the head of L.
        let anisotropic = set.filter(|&s| self.is_app_set(s) && self.app_set_data(s).kind.anisotropic());
        let angular = self.globals.resolutions.angular;
        let (done, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let target = if self.keep_free_nodes(b, g) || !self.an_angular_geometry(g) {
                done
            } else {
                temp
            };
            self.ph(g, target);
        }
        self.bulk(temp, list);
        // The original reads the directions only in `DCM2_geometries_parallel` (0x5c00e0) of a pair. Slot 172
        // (`direction(true, true)`) of an ellipse is slot 56 with `(true, true)`, and of a spline slot 65.
        let direction = |s: &Self, g: Id<GNode>| match s.value(g) {
            GeometryValue::Line { direction, .. } => direction.normalised(),
            _ => s.bond_geometry(g).direction(&s.bond_globals().view),
        };
        let mut perpendicular_done = HashSet::new();
        while let Some(g) = self.g_lists[list].head() {
            self.ph(g, done);
            let mut ok = !perpendicular_done.contains(&g);
            let mut u = None;
            while let Some(h) = self.g_lists[list].head() {
                let frozen = self.global_fixed_state(h) == 1 || self.global_fixed_state(g) == 1;
                let held = |s: &Self, x: Id<GNode>| s.g_nodes[x].fixed == FixedState::FIXED;
                let fixed_in_set = held(self, h) && held(self, g) && set.is_some();
                let class = self.g_nodes[g].identity_class;
                let same_line = class > 0
                    && self.g_nodes[h].identity_class == class
                    && self.geometry(g).kind == GeometryKind::LINE
                    && set.is_some();
                if frozen || fixed_in_set || same_line {
                    self.ph(h, done);
                    continue;
                }
                let v = direction(self, h);
                let u = *u.get_or_insert_with(|| direction(self, g));
                // `DCM2_geometries_parallel(g, h)` and `DCM2_geometries_perpendicular(g, h)` (0x5c00e0 and 0x5c0160)
                // read the direction of h, then the direction of g.
                let reads = |s: &Self| {
                    s.record_line_reads(h, &[LineRead::Direction]);
                    s.record_line_reads(g, &[LineRead::Direction]);
                };
                reads(self);
                if angular > u.cross(v).abs() {
                    self.make_between_fixed(b, g, h, ConstraintKind::PARALLEL);
                    self.ph(h, done);
                    if let Some(s) = set {
                        self.between_fixed_local_classes(b.in_partition, g, h, s, GComp::DIRECTION);
                    }
                } else if ok
                    && {
                        reads(self);
                        angular > u.dot(v).abs()
                    }
                    && anisotropic.is_none_or(|s| {
                        // A perpendicular pair of an anisotropically scalable set needs the scale direction (slot 172 of
                        // the set geometry with `(false, true)`) parallel to g or to h: `DCM2_parallel` (0x5c0030) reads
                        // the direction of g, then of h. Else h goes to the temporary list, and v46 stays `true`.
                        let scale = self.aniso_set_direction(s, true);
                        self.record_line_reads(g, &[LineRead::Direction]);
                        angular > scale.cross(u).abs() || {
                            self.record_line_reads(h, &[LineRead::Direction]);
                            angular > scale.cross(v).abs()
                        }
                    })
                {
                    self.make_between_fixed(b, g, h, ConstraintKind::PERPENDICULAR);
                    perpendicular_done.insert(g);
                    perpendicular_done.insert(h);
                    if let Some(s) = set {
                        self.between_fixed_local_perpendicular(b.in_partition, g, h, s);
                    }
                    self.ph(h, temp);
                    ok = false;
                } else {
                    self.ph(h, temp);
                }
            }
            self.bulk(temp, list);
        }
        self.bulk(done, list);
        self.drop_list(done);
        self.drop_list(temp);
    }

    /// `DCM2_between_fixed::add_equivalents_to_sets(D)` (0x2585d0). O(n·s) in the nodes and the sets.
    ///
    /// Each node of the unknown list, from the head, gets a number from 1 (the integer +48). A set g node (the type bits
    /// 0x4000380) goes to the list "g_sets", after each of its members, from the head of the member list, gets the
    /// number minus the number of the set and goes to "g_fixed_and_sets". Each other fixed node goes to
    /// "g_fixed_and_sets", and each free node to "g_temp", which goes back into the unknown list. Then
    /// `add_set_equal_radii` (0x257fa0) on "g_fixed_and_sets". Then each member goes back to the head of the member list
    /// of its set (the number 0 again), and the other nodes keep their sequence. At the end, "g_fixed_and_sets" and then
    /// "g_sets" go to the head of the unknown list. Thus the sets come first.
    ///
    /// With no set, the list moves of `add_set_equal_radii` put the fixed circles after the other fixed nodes of the
    /// reversed list, thus the circles come first after the sets.
    ///
    /// # Panics
    ///
    /// As `add_set_equal_radii`, and if no set of "g_sets" has the number of a member: the original walks the
    /// circular list with no end.
    pub(crate) fn add_equivalents_to_sets(&mut self, b: BetweenFixed) {
        let unknown = self.partitions[b.system].unknown;
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let (sets, fixed, temp) = (self.temporary_list(), self.temporary_list(), self.temporary_list());
        let mut counter = 1;
        while let Some(g) = self.g_lists[unknown].head() {
            self.g_nodes[g].number = counter;
            counter += 1;
            if self.is_app_set(g) {
                let members = self.set_members_list(g);
                while let Some(m) = self.g_lists[members].head() {
                    self.g_nodes[m].number = self.g_nodes[g].number.wrapping_neg();
                    self.ph(m, fixed);
                }
                self.ph(g, sets);
                continue;
            }
            let target = if self.g_nodes[g].fixed == FixedState::FIXED {
                fixed
            } else {
                temp
            };
            self.ph(g, target);
        }
        self.bulk(temp, unknown);
        self.add_set_equal_radii(b, fixed);
        while let Some(g) = self.g_lists[fixed].head() {
            let number = self.g_nodes[g].number;
            if number > 0 {
                self.ph(g, temp);
                continue;
            }
            let set = nodes_of(&self.g_nodes, &self.g_lists, sets)
                .into_iter()
                .find(|&s| self.g_nodes[s].number.wrapping_add(number) == 0)
                .expect("add_equivalents_to_sets (0x2585d0) finds the set of each member");
            let members = self.set_members_list(set);
            self.ph(g, members);
            self.g_nodes[g].number = 0;
        }
        self.bulk(temp, fixed);
        self.bulk(fixed, unknown);
        self.bulk(sets, unknown);
        self.drop_list(sets);
        self.drop_list(fixed);
        self.drop_list(temp);
        // `DCM2_g_node_list::reset_int` of the unknown list before `release_ints` (the decompiled line 286).
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.g_nodes[g].number = 0;
        }
    }

    /// `DCM2_between_fixed::add_set_equal_radii(L)` (0x257fa0) with no node of L in the member list of a set: L becomes
    /// [the other nodes] ++ [the circles]. O(f²) moves.
    ///
    /// In the first loop, a free node with no active bond ([`Self::free_with_no_active_bond`]: the members of a set
    /// that [`Self::add_equivalents_to_sets`] puts into L) goes to "g_done" with no type test. Each other circle
    /// (`a_radius_geometry`, 0x591440: the type 2) goes to "g_temp", and each other node to "g_done".
    ///
    /// # Panics
    ///
    /// If `my_set` of a node of L is not null: the tests of the free members, `DCM2_equal_radii`, and the
    /// EQUAL_RADIUS d nodes of the function come with task C.1ev.
    fn add_set_equal_radii(&mut self, b: BetweenFixed, list: Id<NodeList<GNode>>) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        if nodes.len() < 2 {
            return;
        }
        assert!(
            nodes.iter().all(|&g| self.my_set(g).is_none()),
            "add_set_equal_radii (0x257fa0) of the members of a set comes with task C.1ev"
        );
        let (done, temp) = (self.temporary_list(), self.temporary_list());
        while let Some(g) = self.g_lists[list].head() {
            let target = if !self.free_with_no_active_bond(b, g) && self.geometry(g).kind == GeometryKind::CIRCLE {
                temp
            } else {
                done
            };
            self.ph(g, target);
        }
        self.bulk(temp, list);
        while let Some(g) = self.g_lists[list].head() {
            self.ph(g, done);
            // `my_set` of the two circles is null: the pair goes to "g_done" with no test.
            while let Some(h) = self.g_lists[list].head() {
                self.ph(h, done);
            }
            self.bulk(temp, list);
        }
        self.bulk(done, list);
        self.drop_list(done);
        self.drop_list(temp);
    }
}

/// The life of a between-fixed d node.
impl<F: Application> System<F> {
    /// `DCM2_between_fixed::make_bond` (0x258c20) and `DCM2_g_node::make_constraint` (0x5f0ff0, or 0x6003f0 for the
    /// types 4 and 5): a d node of the type `kind` between the fixed geometries `g1` and `g2`. O(1).
    ///
    /// The d node constructor (0x405980) puts the node at the head of the list D (+40 of the object), and takes the
    /// next creation number of the counter at manager +40, as an application d node does. Each bond goes to the head
    /// of the bond list of its g node, and adds 1 to the two counters of the list.
    ///
    /// `make_constraint` then calls slot 39 (`just_constructed`, 0x412f50), which writes the property bits (+284).
    /// With bit 1 of them (a CONCENTRIC), the two g nodes get one concentric class in `prune_equivalent`.
    ///
    /// Then `initialise(0, true, false)` (slot 51, 0x414740). The flag word +296 starts at 0. It gets the bits 0x1
    /// and 0x100 of `set_identity` and of the types 0, 2, and 43. Slot 52 (`activate`) writes the rows (+248) and
    /// the status `UNRESOLVED`. It also calls `count_dimension` on the global data of the partition of D. Then the
    /// caller sets bit 2 (the value 2) of +296. Slot 258 (`set_alignment`) acts only on the types 4, 5, 7, and 9,
    /// and a tangent with no application pointer does not change.
    ///
    /// No callback occurs: the application pointer is null, thus `DCM2_encode_help_points` asks nothing. The node
    /// does not go into the origins of the g nodes (`add_application_d_node`).
    ///
    /// For the types 4 and 5 (PARALLEL and PERPENDICULAR), `make_bond` first reads slot 172 (`direction(true,
    /// true)`) of g2 and then of g1. [`measured_alignment`] of the direction of g1 with the direction of g2 goes into
    /// dd +72 ([`Self::make_aligned_constraint`]). Then slot 258 writes the alignment logicals of dd +72.
    ///
    /// `initialise` calls slot 210 (`update_type_classes(true, true)`, [`Self::update_type_classes_of_new_d`]). In
    /// `prune_overconstrained`, `modify_type_classes` is true (measured in `c8_fillet`: the PERPENDICULAR of the two
    /// fixed lines gets two bond items and the perpendicular links). The port calls it after the make of the d node:
    /// the steps between them do not change what slot 210 reads.
    pub(super) fn make_between_fixed(
        &mut self,
        b: BetweenFixed,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        let d = if matches!(kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR) {
            let view = self.bond_globals().view;
            let v9 = self.bond_geometry(g2).direction(&view);
            let v8 = self.bond_geometry(g1).direction(&view);
            let alignment = measured_alignment(v8, self.globals.resolutions.angular, v9);
            self.make_aligned_constraint(g1, g2, kind, b.list, alignment)
        } else {
            self.make_constraint(g1, g2, kind, b.list)
        };
        self.update_type_classes_of_new_d(b.system, d);
        self.d_nodes[d].flags |= BETWEEN_FIXED;
        d
    }

    /// `DCM2_g_node::make_constraint(g2, kind, D, null, a5, null, true, NOT_SPECIFIED, a9, false)` (0x5f0ff0) on
    /// `g1` for a plain d node with no application pointer: the d node of the type `kind` between `g1` and `g2`, at
    /// the head of the list `list`. Refer to [`Self::make_between_fixed`] for the steps. O(1).
    ///
    /// The flag word +296 gets the bits of `initialise` (0x414740). `shares_offset_tree` (0x76a180) is false,
    /// because slot 12 of the plain node data (`offset_node`, 0x2813e0) gives null for the two nodes, thus bit 2 (the
    /// value 4) stays clear. a5 is set, thus [`Self::prune_new_identity`] follows.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_new_identity`] (task K.3).
    pub(crate) fn make_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.make_unpruned_constraint(g1, g2, kind, list);
        self.prune_new_identity(g1, g2, d);
        d
    }

    /// `DCM2_g_node::make_constraint` (0x5f0ff0) with a5 false, as `make_drag_partner` (0x432c20) calls it: the steps
    /// of [`Self::make_constraint`] without `prune_identity_class`. O(1).
    pub(crate) fn make_unpruned_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.construct_plain_d_node(g1, g2, kind, list);
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        d
    }

    /// The step of `make_constraint` (0x5f0ff0) after slot 51 with a5 set: `prune_identity_class(g1, class of g2,
    /// false, d)` (0x48d470) if bit 0 of d +296 is set. O(1).
    ///
    /// Only a COINCIDENT between two geometries of one class sets bit 0 (`set_identity`). A CONCENTRIC between two
    /// points is such a d node, because `just_constructed` changes it to a COINCIDENT. With a d node (a3), the
    /// function returns at its start if the class of g2 (+144) is the class of g1. Refer to
    /// [`Self::prune_identity_class_of_new`] for the other steps.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_identity_class_of_new`] (task K.3).
    pub(crate) fn prune_new_identity(&mut self, g1: Id<GNode>, g2: Id<GNode>, d: Id<DNode>) {
        if self.d_nodes[d].flags & IDENTITY == 0 {
            return;
        }
        let class = self.g_nodes[g2].identity_class;
        self.prune_identity_class_of_new(g1, class, d);
    }

    /// `DCM2_g_node::make_constraint(g2, kind, D, alignment, a5)` (0x6003f0) on `g1` with a5 true: the d node of the
    /// type `kind` between `g1` and `g2` with the `DCM_alignment` `alignment`, at the head of the list `list`. O(1).
    ///
    /// The steps: the d node constructor (0x405980), then dd +72 gets the alignment, then slot 39
    /// (`just_constructed`) and slot 51 (`initialise(0, a5, 0)`). Slot 258 of the initialise
    /// ([`Self::set_alignment`]) writes the logicals of the alignment for the types 4 and 5. The pp counter (global
    /// data +172) does not change between two fixed geometries, because slot 276 gives 1 or 3.
    ///
    /// The function has no call of `DCM2_pp_alignment_handler::add_constraint`, as 0x5f0ff0 has. The initialise calls
    /// `process_new_constraint` (0x85d640, [`Self::pp_process_new_constraint`]) if the partition +2544 holds a handler
    /// of a running prune. That function does nothing while the byte +0 of the handler is 0: `prune_overconstrained`
    /// sets it in `alignment_specified_stage` (0x85cca0), after the between-fixed steps (measured in `c8_fillet`).
    pub(crate) fn make_aligned_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
        alignment: i32,
    ) -> Id<DNode> {
        let d = self.construct_plain_d_node(g1, g2, kind, list);
        self.d_nodes[d].data.alignments[0] = alignment;
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.set_alignment(d);
        self.pp_process_new_constraint(d);
        d
    }

    /// The flag word +296 and slot 52 (`activate`) of `DCM2_d_node::initialise(0, true, false)` (0x414740) for a new
    /// d node with no application pointer. O(1).
    pub(crate) fn initialise_new_d_node(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let kinds = (
            self.geometry(self.bonds[h1].g_node).kind,
            self.geometry(self.bonds[h2].g_node).kind,
        );
        let class = |kind: GeometryKind| if kind.0 == 12 { 2 } else { kind.0 };
        let lines = kinds.0 == GeometryKind::LINE && kinds.1 == GeometryKind::LINE;
        self.d_nodes[d].flags = match self.d_nodes[d].kind.0 {
            6 if class(kinds.0) == class(kinds.1) => 0x101,
            2 | 43 => 0x100,
            0 if lines => 0x100,
            _ => 0,
        };
        self.activate(d);
    }

    /// The d node constructor (0x405980) with no dimension and no application pointer: the d node of the type `kind`
    /// between `g1` and `g2`, with its two bonds, at the head of the list `list`. O(1).
    pub(crate) fn construct_plain_d_node(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        self.construct_internal_d_node(g1, g2, kind, list, None)
    }

    /// The d node constructor (0x405980) with no application pointer and the internal `DCM2_dimension` of the value
    /// `source` (`None` for a null dimension): the d node of the type `kind` between `g1` and `g2`, with its two
    /// bonds, at the head of the list `list`. O(1).
    pub(crate) fn construct_internal_d_node(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
        list: Id<NodeList<DNode>>,
        source: Option<f64>,
    ) -> Id<DNode> {
        let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
        let data = DimensionData::new(kind, false, source.unwrap_or(0.0), 0, source, Some(kinds));
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        let d = self.d_nodes.next_id();
        let h1 = self.new_bond(d, g1);
        let h2 = self.new_bond(d, g2);
        self.bonds[h1].pair = Some(h2);
        self.bonds[h2].pair = Some(h1);
        let inserted = self.d_nodes.insert(DNode {
            links: Links::default(),
            app: AppPtr::NULL,
            data,
            bonds: [h1, h2],
            kind,
            rows: 0,
            creation_number,
            s_status: [16; 3],
            help_point_class: 0,
            properties: -1,
            flags: 0,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            number: 0,
            walk: false,
            circle_roots: [0, 0],
            changed: super::super::changes::NO_CHANGE,
            unusable: false,
            depends_on_inequality: false,
            stored_status: [16; 2],
            no_status: false,
            extra: [None, None],
            internal: None,
            star: None,
            equal: None,
            directed_class: None,
            normal: None,
            equal_derivative: None,
            t_d: None,
            app_equal_t: None,
            ted: None,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        self.take_handle(crate::system::delete::d_handle(d));
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        d
    }

    /// `DCM2_d_node::erase` (slot 21, 0x414e70) of a between-fixed d node. O(bonds of the two g nodes).
    ///
    /// The node is a system node, thus no `erased_node` callback occurs. A PARAMETER_VALUE d node first releases its
    /// p node (`release_parameter_value_p_node`, `system/p_node.rs`). The bond of g2 goes first, then the bond of
    /// g1 (`DCM2_h_node::erase`, 0x61e200): the p node of the bond (+88) gets slot 21 (`erase_p_node`), the t node
    /// (+80) has no port, and each bond subtracts 1 from the count of all bonds (+20) of its list, and
    /// an active bond (h +52 = 0, 0x61e253) also from the active count (+16). Then the bond leaves the list, and the
    /// d node leaves its list. The counter of the creation numbers does not change.
    pub(crate) fn erase_between_fixed(&mut self, d: Id<DNode>) {
        let _ = self.release_parameter_value_p_node(d);
        // `erase_from_v_node_erase` (0xb7fa60) of the variable of a system d node (the internal angle d node of an
        // arc length) takes path 2: the cf node +128 goes, and the variable stays.
        if let Some(v) = self.dimension_variables.remove(&d) {
            self.public_variable_mut(v).dimension = None;
        }
        self.erase_hes_node_of(d);
        let [h1, h2] = self.d_nodes[d].bonds;
        for h in [h2, h1] {
            // Slot 21 of the p node of the bond (h +88). Measured with gdb in the reset of b3_comsol_spline: the
            // second bond of each implied COINCIDENT of a clamped spline end erases its p node.
            if let Some(&p) = self.p_nodes.by_bond.get(&h) {
                self.erase_p_node(p);
            }
            let g = self.bonds[h].g_node;
            let passive = self.bonds[h].passive;
            let counts = &mut self.g_nodes[g].bond_counts.0;
            if !passive {
                counts[0] -= 1;
            }
            counts[1] -= 1;
            move_to_list(&mut self.bonds, &mut self.bond_lists, h, None, None);
            self.bonds.remove(h);
        }
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, None, None);
        self.d_nodes.remove(d);
    }

    /// Slot 21 on the head of a list of between-fixed d nodes until the list is empty: the start of
    /// `add_identicals(D)` (0x259530) and of `add_simple_constraints(D)` (0x263aa0). O(d).
    pub(crate) fn erase_d_list(&mut self, list: Id<NodeList<DNode>>) {
        while let Some(d) = self.d_lists[list].head() {
            self.erase_between_fixed(d);
        }
    }

    /// [`Self::erase_d_list`] on `system_dimension_list` (+144) of a partition: the erase loop of `clean_up_nodes`
    /// (0x640850, decompiled lines 53 to 61), also in step 17 of `partition()`. O(d).
    pub(crate) fn erase_system_dimensions(&mut self, p: Id<Partition>) {
        self.erase_d_list(self.partitions[p].system_dimensions);
    }

    /// A temporary d node list of a partition (`DCM2_temp_d_node_list`, for example "d_fixed_eq"). The owner of the
    /// list is the partition, thus `count_dimension` of a new d node writes the global data of the partition. O(1).
    pub(crate) fn temporary_d_list(&mut self, p: Id<Partition>) -> Id<NodeList<DNode>> {
        let list = self.d_lists.insert(NodeList::new());
        self.d_owner.insert(list, p);
        list
    }

    /// The destructor of a temporary d node list. The lists of `prune_overconstrained` are empty at their
    /// destructors.
    ///
    /// # Panics
    ///
    /// If the list holds a node.
    pub(crate) fn drop_d_list(&mut self, list: Id<NodeList<DNode>>) {
        assert!(
            self.d_lists[list].is_empty(),
            "a temporary d node list of prune_overconstrained is not empty"
        );
        self.d_owner.remove(&list);
        self.d_lists.remove(list);
    }

    /// `DCM2_node_list::move_to_list(S, T)` (0x730b20) for two d node lists: T becomes reverse(S) ++ T. O(n).
    pub(crate) fn bulk_d(&mut self, source: Id<NodeList<DNode>>, target: Id<NodeList<DNode>>) {
        move_all(
            &mut self.d_nodes,
            &mut self.d_lists,
            source,
            Some(target),
            |n, l, x, t| move_to_list(n, l, x, t, None),
        );
    }

    /// `DCM2_d_node_list::make_passive()` (0x72e150): `DCM2_d_node::make_passive` (0x4077b0) on each d node from the
    /// head, which passifies the bond +120 and then its pair bond (+64). O(d).
    pub(crate) fn make_passive_d_list(&mut self, list: Id<NodeList<DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let h1 = self.d_nodes[d].bonds[0];
            let h2 = self.bonds[h1]
                .pair
                .expect("a bond of a between-fixed d node has a pair");
            self.passify_bond(h1);
            self.passify_bond(h2);
        }
    }

    /// Step 10 of `partition()` (0x6ac5a0, lines 650 thru 779): the between-fixed d nodes outside a bounded line.
    /// The walk tests each d node of +144 from the head with an active first bond, and then erases the found nodes,
    /// the last found first. One `DCM2_bounded_lines_checker` serves the walk. O(d·bonds).
    ///
    /// - A coincident (type 6) of a point and a line: `outside_bounded_pl(point, line)` (0x2b8f10) is `false` for a
    ///   line with no bounds.
    /// - A parallel or a perpendicular (types 4 and 5) of two lines, and an identity coincident of a line:
    ///   `outside_bounded_ll` (0x2b8c00). Thus a parallel between two different fixed lines always goes.
    ///
    /// A line with bounds (0x2b85a0: the line has coincidents of the application with fixed points that give two
    /// different end points) keeps only the d nodes in its bounds ([`Self::outside_bounded_at`]).
    pub(super) fn erase_outside_bounded_lines(&mut self) {
        let list = self.partitions[self.main].system_dimensions;
        let mut checked = BoundedInfo::new();
        let mut found = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            // The walk skips a d node with a passive first bond (h +52 of d +120).
            if self.bonds[node.bonds[0]].passive {
                continue;
            }
            let [g1, g2] = node.bonds.map(|h| self.bonds[h].g_node);
            let kinds = [g1, g2].map(|g| self.geometry(g).kind);
            let (point, line) = (GeometryKind::POINT, GeometryKind::LINE);
            let outside = match (node.kind, kinds) {
                (ConstraintKind::COINCIDENT, [p, l]) if p == point && l == line => {
                    self.outside_bounded_pl(&mut checked, g1, g2)
                }
                (ConstraintKind::COINCIDENT, [l, p]) if l == line && p == point => {
                    self.outside_bounded_pl(&mut checked, g2, g1)
                }
                // An identity COINCIDENT (bit 0 of d +296) of a line gets the test of two lines.
                (ConstraintKind::COINCIDENT, [l, _]) if l == line && node.flags & IDENTITY != 0 => {
                    self.outside_bounded_ll(&mut checked, g1, g2)
                }
                (ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR, [l1, l2]) if l1 == line && l2 == line => {
                    self.outside_bounded_ll(&mut checked, g1, g2)
                }
                _ => false,
            };
            if outside {
                found.push(d);
            }
        }
        while let Some(d) = found.pop() {
            self.erase_between_fixed(d);
        }
    }

    /// The base point and the unit direction of the line `l` in the present view: slot 51 (`line_base_point(true)`)
    /// and slot 52 (`line_direction(true, true)`), with no record of the reads. O(1).
    fn line_ray(&self, l: Id<GNode>) -> (Vec2, Vec2) {
        let GeometryValue::Line { point, direction } = self.value(l) else {
            unreachable!("the bounded lines checker reads only lines")
        };
        (point, direction.normalised())
    }

    /// `DCM2_bounded_lines_checker::outside_bounded_pl(p, l)` (0x2b8f10) of the point g node `p`, and
    /// `outside_bounded_pl(v, l)` (0x2b8b30) of a vector: [`Self::outside_bounded_at`] with the position of `p` (slot
    /// 50 with `true`, the first read of 0x2b8f10). O(bonds).
    fn outside_bounded_pl(&self, checked: &mut BoundedInfo, p: Id<GNode>, l: Id<GNode>) -> bool {
        let GeometryValue::Point { position } = self.value(p) else {
            unreachable!("the first g node of outside_bounded_pl (0x2b8f10) is a point")
        };
        self.outside_bounded_at(checked, position, l)
    }

    /// `DCM2_bounded_lines_checker::outside_bounded_pl(v, l)` (0x2b8b30): `get_info(l)` ([`Self::bounded_info`]).
    /// A line with no bounds gives `false`. Else the direction d and the base point b of the line (slots 52 and 51, in
    /// this sequence) give t = (v − b) % d, and the result is `true` if lo − L > t or t > L + hi (`comisd` with `ja`,
    /// thus a NaN gives `false`), with the bounds lo and hi of the info and L the linear resolution of the manager
    /// globals of the line (+64, then +88). O(bonds).
    fn outside_bounded_at(&self, checked: &mut BoundedInfo, v: Vec2, l: Id<GNode>) -> bool {
        let Some((lo, hi)) = self.bounded_info(checked, l) else {
            return false;
        };
        self.record_line_reads(l, &[LineRead::Direction, LineRead::Point]);
        let (b, d) = self.line_ray(l);
        let t = (v - b).dot(d);
        let linear = self.globals.resolutions.linear;
        lo - linear > t || t > linear + hi
    }

    /// `DCM2_bounded_lines_checker::outside_bounded_ll(l1, l2)` (0x2b8c00). O(bonds).
    ///
    /// The function reads the base point and the direction of `l1`, then of `l2` (slots 51 and 52 with `(true,
    /// true)`). With k = d1 × d2:
    ///
    /// - If the lines intersect (`A <= |k|`), the intersection is x = o2 + (((o2 − o1) × d1) / k)·d2, and the result is
    ///   `outside_bounded_pl(x, l1)` ([`Self::outside_bounded_at`]), or else `outside_bounded_pl(x, l2)`.
    /// - Else, if `|(o2 − o1) × d1| > L`, the result is `true`.
    /// - Else the lines are collinear: `get_info(l1)`, then `get_info(l2)`. A line with no bounds gives `false`. With
    ///   the bounds (lo1, hi1) and (lo2, hi2), s = (o2 + lo2·d2 − o1) % d1 and e = (o2 + hi2·d2 − o1) % d1, and the
    ///   result is `true` if s − L > hi1 or lo1 > L + e.
    fn outside_bounded_ll(&self, checked: &mut BoundedInfo, l1: Id<GNode>, l2: Id<GNode>) -> bool {
        let r = self.globals.resolutions;
        self.record_line_reads(l1, &[LineRead::Point, LineRead::Direction]);
        self.record_line_reads(l2, &[LineRead::Point, LineRead::Direction]);
        let ((o1, d1), (o2, d2)) = (self.line_ray(l1), self.line_ray(l2));
        let k = d1.cross(d2);
        if r.angular <= k.abs() {
            let x = o2 + d2 * ((o2 - o1).cross(d1) / k);
            return self.outside_bounded_at(checked, x, l1) || self.outside_bounded_at(checked, x, l2);
        }
        if (o2 - o1).cross(d1).abs() > r.linear {
            return true;
        }
        let Some((lo1, hi1)) = self.bounded_info(checked, l1) else {
            return false;
        };
        let Some((lo2, hi2)) = self.bounded_info(checked, l2) else {
            return false;
        };
        let s = (o2 + d2 * lo2 - o1).dot(d1);
        let e = (o2 + d2 * hi2 - o1).dot(d1);
        s - r.linear > hi1 || lo1 > r.linear + e
    }

    /// `DCM2_bounded_lines_checker::get_info(l)` (0x2b88c0): the bounds (lo, hi) of the line `l`, or `None` for a
    /// line with no bounds. O(bonds).
    ///
    /// The first call for a line makes its info with `get_bounding_points` (0x2b85a0): each bond from the head (also a
    /// passive bond), with an application COINCIDENT and a fixed point P at the other end ([`Self::bonding_point`]),
    /// reads the position of P (slot 50), then the direction d and the base point b of the line (slots 52 and 51), and
    /// t = (P − b) % d. The first such P is the minimum point and the maximum point. A later t that is not `t <= max`
    /// (`comisd` with `jbe`, thus a NaN takes the branch `<=`) makes P the maximum point. Else a t with `min <= t`
    /// false makes P the minimum point. The line has bounds if the minimum point and the maximum point are two
    /// different nodes: then lo is the t of the minimum and hi the t of the maximum. The checker keeps the info, thus
    /// the next calls read nothing.
    fn bounded_info(&self, checked: &mut BoundedInfo, l: Id<GNode>) -> Option<(f64, f64)> {
        if let Some(&info) = checked.get(&l) {
            return info;
        }
        let mut min: Option<(Id<GNode>, f64)> = None;
        let mut max: Option<(Id<GNode>, f64)> = None;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[l].bonds) {
            let Some(p) = self.bonding_point(h) else {
                continue;
            };
            let GeometryValue::Point { position } = self.value(p) else {
                unreachable!("a bonding point is a point")
            };
            self.record_line_reads(l, &[LineRead::Direction, LineRead::Point]);
            let (b, d) = self.line_ray(l);
            let t = (position - b).dot(d);
            match (min, max) {
                (Some((_, lo)), Some((_, hi))) => {
                    if !jbe(t, hi) {
                        max = Some((p, t));
                    } else if !jbe(lo, t) {
                        min = Some((p, t));
                    }
                }
                _ => {
                    min = Some((p, t));
                    max = Some((p, t));
                }
            }
        }
        let info = match (min, max) {
            (Some((a, lo)), Some((b, hi))) if a != b => Some((lo, hi)),
            _ => None,
        };
        checked.insert(l, info);
        info
    }

    /// The fixed point at the other end of the bond `h` of a line, if the d node of `h` is a COINCIDENT of the
    /// application: the test of `get_bounding_points` (0x2b85a0). O(1).
    fn bonding_point(&self, h: Id<Bond>) -> Option<Id<GNode>> {
        let d = &self.d_nodes[self.bonds[h].d_node];
        if d.kind != ConstraintKind::COINCIDENT || d.flags & BETWEEN_FIXED != 0 {
            return None;
        }
        let o = self.bonds[self.bonds[h].pair?].g_node;
        let node = &self.g_nodes[o];
        (node.fixed == FixedState::FIXED && self.geometries[node.geometry].kind == GeometryKind::POINT).then_some(o)
    }

    /// `DCM2_g_node::rearrange_between_fixed()` (0x904700): `passify_all_active` (0x904990) calls it for a fixed or
    /// frozen node `g` with more than one active bond. O(b) in the active bonds of `g`.
    ///
    /// The first active bond from the head with an identity d node (bit 0 of +296) gives the target: the node at the
    /// other end of that bond, and the root r (`circle_root(1)`, +244) of that d node. Then each active bond from the
    /// head (the active count of the start) whose d node has none of the bits 0xE0 of +296 and whose other end is not
    /// the target does these steps:
    ///
    /// 1. The dimension data of the d node (slot 40, +120) loses the bits 0xC0 (`ALIGNMENT_SPECIFIED` and
    ///    `ALIGNMENT_LOCKED`).
    /// 2. The bond moves to the target (`DCM2_h_node::move_to_g_node`, [`Self::move_bond_to_g_node`]): an active bond
    ///    goes to the head of the bond list of the target. The reference of the bond (d +256 or +264) does not
    ///    change, thus `DCM2_d_node::clean_up` moves the bond back. Measured with `gdb` in the CAD model of the seed
    ///    19122 (size 30): after the erase of the step 285, the fill of `partition()` from the ellipse 5 finds its
    ///    CONCENTRIC on the fixed point 4 again, not on the identical fixed point 1.
    /// 3. With r = 2, a PARALLEL or an identity d node gets the root 3 − r' (r' its own root, +244) and dd +72 = 2
    ///    plus 1 for the pp alignment 2. A PERPENDICULAR gets the root 4 − r' and dd +72 = 5 for the pp alignment 4,
    ///    else 4. The roots go through `set_circle_root(r, byte +138, 0)` (0x405b40). A d node of a different type
    ///    gets `set_circle_root()` (0x407160) for each r.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern` (step 801, the abort 2662, and the same at the aborts 3605, 5237,
    /// 7301, 10549, and 12639): the fixed line c45 has the active bonds PERPENDICULAR c138 (to c46), PARALLEL c135 (to
    /// c47), and IDENTICAL c134 (a COINCIDENT with +296 = 0x103 and r = 1, to c47). Only c138 moves, to the head of the
    /// list of c47, and its data +120 goes from 0x220000d0 to 0x22000010.
    ///
    /// With no identity bond, the function calls `rearrange_bf_equivalences` (0x903e20,
    /// [`Self::rearrange_bf_equivalences`]) and does no other step.
    ///
    /// # Panics
    ///
    /// For the path that no scenario measured: a d node with a bit of 0xE0 (task K.3). Also where
    /// [`Self::rearrange_bf_equivalences`] panics.
    pub(crate) fn rearrange_between_fixed(&mut self, g: Id<GNode>) {
        let active = self.active_bonds(g);
        let Some(&identity) = active
            .iter()
            .find(|&&h| self.d_nodes[self.bonds[h].d_node].flags & IDENTITY != 0)
        else {
            self.rearrange_bf_equivalences(g);
            return;
        };
        let target = self.partner(identity);
        let root = self.d_nodes[self.bonds[identity].d_node].circle_roots[1];
        for h in active {
            let d = self.bonds[h].d_node;
            assert!(
                self.d_nodes[d].flags & 0xE0 == 0,
                "a d node with a bit of 0xE0 at +296 in rearrange_between_fixed (0x904700) comes with task K.3"
            );
            if self.partner(h) == target {
                continue;
            }
            self.d_nodes[d].data.flags &= !(ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED);
            let reference = self.initial_g_node(h);
            self.split_nodes.moved_refs.entry(h).or_insert(reference);
            self.move_bond_to_g_node(h, target);
            let node = &self.d_nodes[d];
            let identity = node.flags & IDENTITY != 0;
            let kind = node.kind;
            let (moved_root, alignment) = (node.circle_roots[1], node.data.pp_alignment());
            let writes = self.globals.root_writes;
            if kind != ConstraintKind::PARALLEL && !identity {
                if kind != ConstraintKind::PERPENDICULAR {
                    self.set_circle_root(d);
                } else if root == 2 {
                    // 0x904917: the root 4 − r with the byte +138 and the chirality 0, then dd +72.
                    self.set_circle_root_to(d, 4 - moved_root, writes, 0);
                    self.d_nodes[d].data.alignments[0] = if alignment == 4 { 5 } else { 4 };
                }
            } else if root == 2 {
                // 0x90486f: the root 3 − r with the byte +138 and the chirality 0, then dd +72.
                self.set_circle_root_to(d, 3 - moved_root, writes, 0);
                self.d_nodes[d].data.alignments[0] = i32::from(alignment == 2) + 2;
            }
        }
    }

    /// `DCM2_g_node::rearrange_bf_equivalences()` (0x903e20): `rearrange_between_fixed` (0x904700) calls it for a
    /// fixed or frozen node `g` with more than one active bond and no identity bond. The between-fixed d nodes of
    /// one equivalence sub class of `g` go to the partner of the first of them. O(b) in the active bonds of `g`.
    ///
    /// 1. The first loop reads the active bonds of `g` from the head. A bond to a fixed partner (+140 is 0) with an
    ///    equivalence (`equivalence_constraining(d, true)`, 0x27b420) goes into the slot of its sub class
    ///    (`index_of_equiv_sub_class`, 0xb367c0) if the slot is empty. A second bond of a sub class sets the flag of
    ///    the second loop. With no flag, the function returns (0x903f93). Other bonds have no effect.
    /// 2. The second loop reads the active bonds again, and it also ignores a bond to a partner that is not fixed or
    ///    with no equivalence. F is the partner of the bond in the slot, and P is the partner of the bond h. If P is F
    ///    (`graph_node` gives the node itself, because the port has no set), nothing occurs. Else the PARALLEL (F, P)
    ///    if `DCM2_geometries_parallel(F, P)` (0x5c00e0) is true, or the PERPENDICULAR (F, P) if
    ///    `DCM2_geometries_perpendicular(F, P)` (0x5c0160) is true. Then h goes onto a stack. Two geometries that are
    ///    not parallel and not perpendicular give no make, and h does not go onto the stack (0x9043c1).
    /// 3. The stack gives the bonds back, the last bond first. Slot 21 (`DCM2_d_node::erase`, 0x414e70) erases the d
    ///    node of a bond if it is a system node (slot 129, `system(false)`). Else `DCM2_d_node::make_passive`
    ///    (0x9041db) makes it passive.
    ///
    /// The make is `make_constraint(F, P, kind, system_dimension_list, null, 1, null, 1, NOT_SPECIFIED, 3, 0)`
    /// (0x5f0ff0, the calls at 0x90423a and 0x9043f6), then bit 2 (the value 2) of +296. Then `set_circle_root(r,
    /// byte, 0)` (0x405b40) with r = `DCM2_g_node_util::alignment_root` (0x6094b0) of a stack of two bonds: the pair
    /// bond of h at the top, then the bond in the slot. The byte is the byte +138 of the globals that the geometry of
    /// `g` points to (+8), measured 1. The port reads `root_writes` of the globals (interpretation: the two pointers
    /// give the same globals).
    ///
    /// The slot 51 of the make (`DCM2_d_node::initialise(0, 1, 0)`, 0x414740) does slot 52 (`activate`), slot 258
    /// (`set_alignment`), `process_new_constraint` (no action: the new d node does not count as alignment specified),
    /// and slot 210 (`update_type_classes(true, true)`). The alignment is `NOT_SPECIFIED`, thus `make_constraint` does
    /// not call `DCM2_pp_alignment_handler::add_constraint`. The erase also erases the bond items of the type classes:
    /// the `DCM2_h_type_class_data` (+72) of the two bonds is not null in the measure.
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (one call, at the abort count n = 7158): `g` is the fixed internal
    /// line of the geometry creation number 71. Its active bonds are the PARALLEL c404 (to the line 72, roots 1) and
    /// the PERPENDICULAR c403 (to the line 70, roots 3). The two bonds have the equivalence 1 and the sub class 0. The
    /// lines 72 and 70 are perpendicular: the PERPENDICULAR c415 (72, 70) goes to the head of +144 with the root 1.
    /// Then c403 goes. Also measured in the generated models that stopped at this function (13 seeds of the profile
    /// `cad` and 136 seeds of `comsol`, 700 calls): each `g` is a line with two active bonds (680 calls) or three
    /// (20 calls) to fixed lines, and each bond has the equivalence 1 and the sub class 0. The 720 makes are 87
    /// PARALLELs and 633 PERPENDICULARs, with the alignment root 1 (682 makes) or 3 (38 makes). Each d node of the
    /// stack is a system node. No other call occurs in the function: no prune, no `prune_identity_class`, no other
    /// `make_constraint`, and no `process_new_constraint`. The `DCM2_h_type_class_data` (+72) of the two bonds of
    /// each new d node is null after the make (472 makes read), thus slot 210 made no bond data in the measure.
    ///
    /// The sub classes: a slot for each of the `n_equiv_sub_classes` (0xb36bb0) sub classes of `g`, and the sub class
    /// of each bond comes from [`equiv_sub_class`]. An equivalence other than 1 (the decompiled lines 297 to 347) makes
    /// the d node of the bond's type (+236) if `DCM2_geometry::equivalent(P, c, F, c)` (0x5cab40,
    /// [`Self::geometrically_equivalent`]) is true, with bit 2 of +296 and with no circle root. Measured with `gdb`
    /// in `cad_4930_30` (the profile `cad`, `passify_all_active` of `DCM2_g_node::resolve`): three calls for a
    /// circle, each with one bond of the equivalence 512 (`index_of_equiv_sub_class` gives the sub class 0), thus no
    /// second loop.
    ///
    /// # Panics
    ///
    /// For the paths that no measure has (task K.3): a geometry type or an equivalence that [`equiv_sub_class`] does
    /// not have, a new d node that counts as alignment specified (`process_new_constraint`, 0x85d640), and a system
    /// d node of the stack that is not between fixed. Also for the panics of [`Self::geometrically_equivalent`].
    pub(crate) fn rearrange_bf_equivalences(&mut self, g: Id<GNode>) {
        let kind = self.geometry(g).kind;
        let active = self.active_bonds(g);
        // The first loop: the first bond of each sub class goes into its slot.
        let mut slots: [Option<Id<Bond>>; 4] = [None; 4];
        let mut second = false;
        for &h in &active {
            let Some(c) = self.bf_equivalence(h) else {
                continue;
            };
            let slot = &mut slots[equiv_sub_class(kind, c)];
            if slot.is_some() {
                second = true;
            } else {
                *slot = Some(h);
            }
        }
        if !second {
            return;
        }
        let p = self.partition_of(g);
        let list = self.partitions[p].system_dimensions;
        let mut stack = Vec::new();
        for &h in &active {
            let Some(c) = self.bf_equivalence(h) else {
                continue;
            };
            let first = slots[equiv_sub_class(kind, c)].expect("the first loop fills the slot of each sub class");
            let target = self.partner(first);
            let other = self.partner(h);
            if other == target {
                continue;
            }
            let made = if c == GComp::DIRECTION {
                let view = self.bond_globals().view;
                let angular = self.globals.resolutions.angular;
                let (gf, gp) = (self.bond_geometry(target), self.bond_geometry(other));
                if geometries_parallel(&gf, &gp, angular, &view) {
                    ConstraintKind::PARALLEL
                } else if geometries_perpendicular(&gf, &gp, angular, &view) {
                    ConstraintKind::PERPENDICULAR
                } else {
                    // The jump to the label 23 at 0x9043c1: no make, and the bond stays.
                    continue;
                }
            } else if self.geometrically_equivalent(other, c, target) {
                self.d_nodes[self.bonds[h].d_node].kind
            } else {
                continue;
            };
            let d = self.make_constraint(target, other, made, list);
            self.set_alignment(d);
            assert!(
                !self.count_as_alignment_specified(d),
                "process_new_constraint (0x85d640) of a d node of rearrange_bf_equivalences (0x903e20) comes with task \
                 K.3"
            );
            self.update_type_classes_of_new_d(p, d);
            self.d_nodes[d].flags |= BETWEEN_FIXED;
            if c == GComp::DIRECTION {
                let pair = self.bonds[h].pair.expect("a bond of a between-fixed d node has a pair");
                let root = self.alignment_root_of(&[first, pair]);
                let writes = self.globals.root_writes;
                self.set_circle_root_to(d, root, writes, 0);
            }
            stack.push(h);
        }
        while let Some(h) = stack.pop() {
            let d = self.bonds[h].d_node;
            if !self.d_system(d) {
                // `DCM2_d_node::make_passive` (0x9041db).
                self.make_passive(d);
                continue;
            }
            assert!(
                self.d_nodes[d].flags & BETWEEN_FIXED != 0,
                "slot 21 of a system d node that is not between fixed in rearrange_bf_equivalences (0x903e20) comes \
                 with task K.3"
            );
            let [first_bond, second_bond] = self.d_nodes[d].bonds;
            for x in [second_bond, first_bond] {
                self.erase_bond_items(x);
            }
            self.erase_between_fixed(d);
        }
    }

    /// The test of a bond in the two loops of [`Self::rearrange_bf_equivalences`] (0x903e20, decompiled lines 98 to
    /// 127 and 145 to 156): the equivalence `equivalence_constraining(d, true)` (0x27b420) of the d node if the
    /// partner is fixed (+140 is 0). A partner that is not fixed (0x903f46) or a d node with no equivalence (0x903f5a)
    /// gives `None`: the loops go to the next bond. The function reads the partner first. O(1).
    fn bf_equivalence(&self, h: Id<Bond>) -> Option<GComp> {
        let other = self.partner(h);
        if self.g_nodes[other].fixed != FixedState::FIXED {
            return None;
        }
        self.equivalence_constraining(self.bonds[h].d_node, true)
    }
}

/// `DCM2_g_node::index_of_equiv_sub_class(c)` (0xb367c0) of a geometry of the type `kind`: a point has the sub class
/// 0 (the component 512), a line the sub classes 0 (1) and 1 (1024), a circle (the types 2 and 12) the sub classes 0
/// (512) and 1 (2), and an ellipse (3) the sub classes 0 (1), 1 (512), 2 (2), and 3 (4). `n_equiv_sub_classes`
/// (0xb36bb0) gives 1 for a point, 2 for a line or a circle, and 4 for an ellipse. O(1).
///
/// The types 4, 5 (a spline), and 6 have 2 sub classes (`CSWTCH_1357` at 0xbaa300), whose components are
/// `DCM2_g_node::sub_class(0)` (1) and `sub_class(1)` (8193, 16385, and 4353).
///
/// # Panics
///
/// For the other types and for a component that is not in a sub class of the type (the original gives −1, and the
/// caller indexes the array with it): task K.3.
fn equiv_sub_class(kind: GeometryKind, c: GComp) -> usize {
    match (kind.0, c.0) {
        (0, 512) | (1 | 3 | 4..=6, 1) | (2 | 12, 512) => 0,
        (1, 1024) | (2 | 12, 2) | (3, 512) | (4, 8193) | (5, 16385) | (6, 4353) => 1,
        (3, 2) => 2,
        (3, 4) => 3,
        _ => panic!(
            "index_of_equiv_sub_class (0xb367c0) of the type {} and the equivalence {} in rearrange_bf_equivalences \
             (0x903e20) comes with task K.3",
            kind.0, c.0
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::dimension::flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
    use crate::model::status::NodeStatus;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn measured_alignment_gives_the_side_of_two_directions() {
        let (x, y) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let a = 1.0e-5;
        assert_eq!(measured_alignment(x, a, x), 2);
        assert_eq!(measured_alignment(x, a, -x), 3);
        assert_eq!(measured_alignment(x, a, y), 5);
        assert_eq!(measured_alignment(y, a, x), 4);
        assert_eq!(measured_alignment(x, a, Vec2::new(0.6, 0.8)), 0);
        // A NaN fails the two `comisd` tests and gives 0. A NaN resolution also gives 0.
        assert_eq!(measured_alignment(x, a, Vec2::new(f64::NAN, 1.0)), 0);
        assert_eq!(measured_alignment(x, f64::NAN, y), 0);
    }

    /// `no_really_active` (0x5e44b0) reads only the active bonds: a passive bond of a d node that is not between fixed
    /// has no effect. The measure of `p4_pattern_2d` with `gdb` sees an empty "d_fixed_ne" for the fixed point and
    /// the two fixed lines, which have only passive bonds after the pre-resolve of the 2D pattern.
    #[test]
    fn no_really_active_reads_only_the_active_bonds() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let l = s.add_g(AppPtr::from_addr(2)).expect("a line");
        assert!(s.no_really_active(p), "no bond");
        let list = s.partitions[s.main].system_dimensions;
        let d = s.make_constraint(p, l, ConstraintKind::COINCIDENT, list);
        s.activate(d);
        assert!(!s.no_really_active(p), "an active bond that is not between fixed");
        s.make_passive(d);
        assert!(s.no_really_active(p), "a passive bond has no effect");
        assert!(s.no_really_active(l));
        s.activate(d);
        s.d_nodes[d].flags |= BETWEEN_FIXED;
        let active = s.active_bonds(p).len();
        assert!(
            s.no_really_active(p),
            "an active bond between fixed (active bonds: {active})"
        );
    }

    /// The fixed line 2 and the part child of the fixed line 1 in the unknown list of main, with no line 1.
    fn part_child_and_line(line_1: Shape, line_2: Shape) -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, line_1);
        app.shapes.insert(2, line_2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [l1, l2] = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        s.fix(l1);
        s.fix(l2);
        let bonds = s.bond_lists.insert(NodeList::new());
        let copy = s.insert_g_node(crate::system::nodes::Geometry::part_copy_of(s.geometry(l1)), bonds);
        s.g_nodes[copy].part_parent = Some(l1);
        s.g_nodes[copy].fixed = FixedState::FIXED;
        let unknown = s.partitions[s.main].unknown;
        move_to_list(&mut s.g_nodes, &mut s.g_lists, l1, None, None);
        move_to_list(&mut s.g_nodes, &mut s.g_lists, copy, Some(unknown), None);
        s.app.take_log();
        (s, copy, l2)
    }

    /// The reads of a part child in `add_angular_constraints` (0x259ec0), as `gdb` measures them in the generated
    /// model of the seed 89 (the profile `cad`): `DCM2_geometries_parallel`, `DCM2_geometries_perpendicular`,
    /// `make_bond`, and `set_circle_root` read the direction of the part child one time each.
    #[test]
    fn the_angular_constraints_of_a_part_child_read_its_direction_four_times() {
        let (mut s, copy, l2) =
            part_child_and_line(Shape::Line([0.0, 0.0], [2.0, 0.0]), Shape::Line([4.0, 0.0], [0.0, 1.0]));
        let b = BetweenFixed {
            system: s.main,
            list: s.temporary_d_list(s.main),
            in_partition: false,
        };
        s.add_equivalents(b);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), ["line_direction(1)"; 4]);
        let d = s.d_lists[b.list].head().expect("the perpendicular");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PERPENDICULAR);
        assert_eq!(s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node), [l2, copy]);
        s.erase_d_list(b.list);
        s.drop_d_list(b.list);
    }

    /// Step 10 of `partition()` reads the two lines of a between-fixed PARALLEL (`outside_bounded_ll`, 0x2b8c00): the
    /// base point and the direction of each line. Then the parallel goes.
    #[test]
    fn the_bounds_test_of_a_parallel_reads_the_part_child() {
        let (mut s, copy, l2) =
            part_child_and_line(Shape::Line([0.0, 0.0], [2.0, 0.0]), Shape::Line([0.0, 3.0], [1.0, 0.0]));
        let list = s.partitions[s.main].system_dimensions;
        let b = BetweenFixed {
            system: s.main,
            list,
            in_partition: true,
        };
        let d = s.make_between_fixed(b, copy, l2, ConstraintKind::PARALLEL);
        s.send_frustum_reads();
        s.app.take_log();
        s.erase_outside_bounded_lines();
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), ["line_point(1)", "line_direction(1)"]);
        assert!(!s.d_nodes.contains(d), "the parallel of two different lines goes");
    }

    #[test]
    fn a_between_fixed_perpendicular_of_the_prune_gets_the_measured_alignment() {
        // The lines of `c8_fillet`: the measure gives 5 for the line 1 with the line 2, and 4 in the prune order.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([4.0, 0.0], [0.0, 1.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=2)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"))
            .collect();
        s.fix(g[0]);
        s.fix(g[1]);
        let b = BetweenFixed {
            system: s.main,
            list: s.temporary_d_list(s.main),
            in_partition: false,
        };
        let d = s.make_between_fixed(b, g[1], g[0], ConstraintKind::PERPENDICULAR);
        let node = &s.d_nodes[d];
        assert_eq!(node.data.pp_alignment(), 4);
        assert_eq!(node.flags, BETWEEN_FIXED);
        let logicals = node.data.flags & (MEASURED_SIDE | ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED);
        assert_eq!(logicals, ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED);
        assert_eq!(s.partitions[s.main].global_data.alignments.pp, 0);
        let e = s.make_between_fixed(b, g[0], g[1], ConstraintKind::PERPENDICULAR);
        assert_eq!(s.d_nodes[e].data.pp_alignment(), 5);
        assert_ne!(s.d_nodes[e].data.flags & MEASURED_SIDE, 0);
        s.erase_d_list(b.list);
        s.drop_d_list(b.list);
    }

    #[test]
    fn a_fixed_point_gets_a_coincident_with_a_fixed_line_and_not_with_a_fixed_spline() {
        use crate::system::spline::SplineInput;
        use crate::system::spline::bits::{CP_VECTORS, KNOT_VECTOR};
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let l = s.add_g(AppPtr::from_addr(2)).expect("a line");
        // The spline of `b3_spline_point` starts at the point, but the original compares L with 999.0 for a spline.
        let knots = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
        let vectors = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]];
        let data = SplineInput {
            mask: 0x5c7,
            given: KNOT_VECTOR | CP_VECTORS,
            degree: 2,
            cp_n: 4,
            knots: &knots,
            cp_vectors: &vectors,
            ..SplineInput::default()
        };
        let c = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        for g in [p, l, c] {
            s.fix(g);
        }
        let b = BetweenFixed {
            system: s.main,
            list: s.temporary_d_list(s.main),
            in_partition: true,
        };
        s.add_simple_constraints(b);
        // The line and the spline have only between-fixed bonds after the coincident, thus they get no tangent test.
        let made = nodes_of(&s.d_nodes, &s.d_lists, b.list);
        assert_eq!(made.len(), 1);
        let d = &s.d_nodes[made[0]];
        let ends = [s.bonds[d.bonds[0]].g_node, s.bonds[d.bonds[1]].g_node];
        assert_eq!(
            (d.kind, d.flags & BETWEEN_FIXED),
            (ConstraintKind::COINCIDENT, BETWEEN_FIXED)
        );
        assert!(ends.contains(&p) && ends.contains(&l));
        s.erase_d_list(b.list);
        s.drop_d_list(b.list);
    }

    /// The seed 13887 (`cad`, size 30): a fixed line through a fixed point, with a translation in slot 0. In the apply
    /// state 1 the moved line does not go through the point, thus no coincident occurs. In the state 0 the transform
    /// has no effect.
    #[test]
    fn the_coincident_test_reads_the_line_in_the_present_view() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [-0.632, 0.775]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let l = s.add_g(AppPtr::from_addr(2)).expect("a line");
        for g in [p, l] {
            s.fix(g);
        }
        let slot = &mut s.geometry_mut(l).slots.slots[0];
        slot.tx = f64::from_bits(0x3f40_30df_8d2e_a62b);
        slot.ty = f64::from_bits(0x3f55_4116_9492_b47c);
        let made = |s: &mut System<TestApp>, state: i32| {
            s.globals.apply_state = crate::model::view::ApplyState(state);
            let b = BetweenFixed {
                system: s.main,
                list: s.temporary_d_list(s.main),
                in_partition: true,
            };
            s.add_simple_constraints(b);
            let n = nodes_of(&s.d_nodes, &s.d_lists, b.list).len();
            s.erase_d_list(b.list);
            s.drop_d_list(b.list);
            n
        };
        assert_eq!(made(&mut s, 1), 0, "the moved line");
        assert_eq!(made(&mut s, 0), 1, "the cached line");
    }

    /// Two points with the identity classes `a` and `b`, and the system dimension list of the main partition.
    fn two_points(a: i32, b: i32) -> (System<TestApp>, [Id<GNode>; 2], Id<NodeList<DNode>>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.g_nodes[g[0]].identity_class = a;
        s.g_nodes[g[1]].identity_class = b;
        let list = s.partitions[s.main].system_dimensions;
        (s, g, list)
    }

    #[test]
    fn a_concentric_of_two_points_in_one_class_needs_no_prune() {
        let (mut s, g, list) = two_points(3, 3);
        let d = s.make_constraint(g[0], g[1], ConstraintKind::CONCENTRIC, list);
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::COINCIDENT);
        assert_eq!(s.d_nodes[d].flags, 0x101);
        assert_eq!(s.g_nodes[g[0]].identity_class, 3);
    }

    #[test]
    fn a_coincident_of_two_classes_gives_the_class_of_g2_to_the_identicals_of_g1() {
        let (mut s, g, list) = two_points(1, 2);
        // A third point 3 of the class 1, identical to the point 1.
        s.app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        let third = s.add_g(AppPtr::from_addr(3)).expect("a point");
        s.g_nodes[third].identity_class = 1;
        let identity = s.make_unpruned_constraint(g[0], third, ConstraintKind::COINCIDENT, list);
        assert_eq!(s.d_nodes[identity].flags, 0x101);
        let d = s.make_constraint(g[0], g[1], ConstraintKind::COINCIDENT, list);
        assert_eq!(s.d_nodes[d].flags, 0x101);
        let classes = [g[0], g[1], third].map(|x| s.g_nodes[x].identity_class);
        assert_eq!(
            classes,
            [2, 2, 2],
            "prune_identity_class (0x48d470) recurses into the identity of the point 3"
        );
    }

    #[test]
    fn an_identity_to_a_node_of_the_new_class_gets_the_prune() {
        let (mut s, g, list) = two_points(1, 2);
        s.app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        let third = s.add_g(AppPtr::from_addr(3)).expect("a point");
        s.g_nodes[third].identity_class = 2;
        let identity = s.make_unpruned_constraint(g[0], third, ConstraintKind::COINCIDENT, list);
        let d = s.make_constraint(g[0], g[1], ConstraintKind::COINCIDENT, list);
        // The walk from the point 1 with the class 2 finds the point 3 with the class 2: slot 58 (`prune(14)`) of the
        // identity of the points 1 and 3.
        assert_eq!(s.d_status(identity), NodeStatus::Pruned as i32);
        assert!(s.d_nodes[identity].bonds.iter().all(|&h| s.bonds[h].passive));
        assert!(s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive));
        assert_eq!([g[0], g[1], third].map(|x| s.g_nodes[x].identity_class), [2, 2, 2]);
    }

    #[test]
    fn the_constraint_without_the_prune_keeps_the_two_classes() {
        let (mut s, g, list) = two_points(1, 2);
        let d = s.make_unpruned_constraint(g[0], g[1], ConstraintKind::COINCIDENT, list);
        assert_eq!(s.d_nodes[d].flags, 0x101);
        assert_eq!(s.g_nodes[g[0]].identity_class, 1);
        // A DISTANCE does not set bit 0, thus the prune step does not run.
        let e = s.make_constraint(g[0], g[1], ConstraintKind::DISTANCE, list);
        assert_eq!(s.d_nodes[e].flags & IDENTITY, 0);
    }

    /// The model of the abort 2662 of `x2_comsol_pattern`: the fixed line 1 with a PERPENDICULAR to the line 2, and a
    /// PARALLEL and an identity COINCIDENT (root 1) to the line 3. Return the system, the three lines, and the three d
    /// nodes (the PERPENDICULAR, the PARALLEL, and the identity).
    fn fixed_line_with_an_identical() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        s.fix(g[0]);
        let list = s.partitions[s.main].system_dimensions;
        let identity = s.make_unpruned_constraint(g[0], g[2], ConstraintKind::COINCIDENT, list);
        s.d_nodes[identity].circle_roots = [1, 1];
        let parallel = s.make_unpruned_constraint(g[0], g[2], ConstraintKind::PARALLEL, list);
        let perpendicular = s.make_unpruned_constraint(g[0], g[1], ConstraintKind::PERPENDICULAR, list);
        s.d_nodes[perpendicular].data.flags |= ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED | MEASURED_SIDE;
        (s, g, [perpendicular, parallel, identity])
    }

    #[test]
    fn only_the_bond_to_a_node_that_is_not_the_identical_moves_to_the_identical() {
        let (mut s, [l1, l2, l3], [perpendicular, parallel, identity]) = fixed_line_with_an_identical();
        assert_eq!(s.g_nodes[l1].bond_counts.0, [3, 3]);
        assert_eq!(s.g_nodes[l3].bond_counts.0, [2, 2]);
        s.rearrange_between_fixed(l1);
        let h = s.d_nodes[perpendicular].bonds[0];
        assert_eq!(s.bonds[h].g_node, l3);
        assert_eq!(s.partner(h), l2);
        assert_eq!(
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[l3].bonds)[0],
            h,
            "the head of the list of l3"
        );
        assert_eq!(s.g_nodes[l1].bond_counts.0, [2, 2]);
        assert_eq!(s.g_nodes[l3].bond_counts.0, [3, 3]);
        let flags = s.d_nodes[perpendicular].data.flags;
        assert_eq!(flags & (ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED), 0);
        assert_eq!(flags & MEASURED_SIDE, MEASURED_SIDE, "the bit 0x10 stays");
        for d in [parallel, identity] {
            assert_eq!(s.bonds[s.d_nodes[d].bonds[0]].g_node, l1, "a bond to l3 stays");
        }
    }

    /// With no identity bond, `rearrange_between_fixed` goes to `rearrange_bf_equivalences`. The lines 2 and 3 of the
    /// model are free, thus the two loops ignore their bonds, and the function returns at 0x903f93.
    #[test]
    fn a_fixed_line_with_no_identity_bond_and_free_partners_has_no_change() {
        let (mut s, [l1, ..], [.., identity]) = fixed_line_with_an_identical();
        s.d_nodes[identity].flags &= !IDENTITY;
        let before = s.active_bonds(l1);
        let count = s.d_nodes.len();
        s.rearrange_between_fixed(l1);
        assert_eq!(s.active_bonds(l1), before);
        assert_eq!(s.d_nodes.len(), count);
    }

    /// A bond to a free line between two bonds to fixed lines: the two loops ignore it, and the PARALLEL of the other
    /// two partners replaces the second bond to a fixed line.
    #[test]
    fn a_bond_to_a_free_partner_is_ignored() {
        // Three classes: the line 4 is not fixed.
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [1.0, 0.0], [0.0, 1.0]], &[1, 1, 1]);
        assert_ne!(s.g_nodes[l[3]].fixed, FixedState::FIXED);
        let second = s.make_between_fixed(b, l[0], l[2], ConstraintKind::PARALLEL);
        let free = s.make_between_fixed(b, l[0], l[3], ConstraintKind::PERPENDICULAR);
        let first = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        s.rearrange_between_fixed(l[0]);
        assert!(!s.d_nodes.contains(second));
        assert!(s.d_nodes.contains(free) && s.d_nodes.contains(first));
        let made = nodes_of(&s.d_nodes, &s.d_lists, b.list)[0];
        assert_eq!(s.d_nodes[made].kind, ConstraintKind::PARALLEL);
        assert_eq!(s.d_nodes[made].bonds.map(|h| s.bonds[h].g_node), [l[1], l[2]]);
    }

    /// The fixed line 1 (the `g` of the rearrange) and the fixed lines of `directions`, with the parallel classes
    /// (+148) of `classes` for the line 1 and the other lines. Return the system, the lines, and the between-fixed
    /// object of the system dimension list of main.
    fn fixed_lines(directions: &[[f64; 2]], classes: &[i32]) -> (System<TestApp>, Vec<Id<GNode>>, BetweenFixed) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        for (i, &d) in directions.iter().enumerate() {
            let y = f64::from(u32::try_from(i).expect("a small index")) + 1.0;
            app.shapes.insert(i + 2, Shape::Line([0.0, y], d));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let lines: Vec<_> = (1..=directions.len() + 1)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"))
            .collect();
        for (&g, &class) in lines.iter().zip(classes) {
            s.fix(g);
            s.g_nodes[g].classes[0] = class;
        }
        let b = BetweenFixed {
            system: s.main,
            list: s.partitions[s.main].system_dimensions,
            in_partition: true,
        };
        (s, lines, b)
    }

    /// The model of the call of `x2_comsol_mirror` (the abort 7158): the line 1 has the PARALLEL c404 to the line 2
    /// (at the head, roots 1) and the PERPENDICULAR c403 to the line 3 (roots 3, its first bond on the line 3). The
    /// new PERPENDICULAR (2, 3) gets the root 1, and c403 goes.
    #[test]
    fn the_perpendicular_of_the_mirror_goes_to_the_partner_of_the_parallel() {
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [0.0, 1.0]], &[1, 1, -1]);
        let perpendicular = s.make_between_fixed(b, l[2], l[0], ConstraintKind::PERPENDICULAR);
        s.d_nodes[perpendicular].circle_roots = [3, 3];
        let parallel = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        s.d_nodes[parallel].circle_roots = [1, 1];
        let counter = s.globals.node_counter;
        s.rearrange_between_fixed(l[0]);
        assert!(!s.d_nodes.contains(perpendicular), "the stack erases c403");
        let made = nodes_of(&s.d_nodes, &s.d_lists, b.list);
        assert_eq!(made.len(), 2, "c415 and c404 are in +144");
        let node = &s.d_nodes[made[0]];
        assert_eq!(node.kind, ConstraintKind::PERPENDICULAR);
        assert_eq!(node.bonds.map(|h| s.bonds[h].g_node), [l[1], l[2]]);
        assert_eq!(node.flags, BETWEEN_FIXED);
        assert_eq!(node.circle_roots, [1, 1]);
        assert_eq!(node.data.pp_alignment(), 0);
        assert_eq!(node.creation_number, counter.wrapping_add(1));
        assert_eq!(made[1], parallel);
        let counts = l.iter().map(|&g| s.g_nodes[g].bond_counts.0).collect::<Vec<_>>();
        assert_eq!(counts, [[1, 1], [2, 2], [1, 1]]);
    }

    /// The model of the seed 1801 of the profile `comsol`: the PERPENDICULAR at the head has its first bond on the
    /// line 1 and the root 1. The alignment root reads the bond of the slot and the pair bond of the PARALLEL, thus
    /// the new PERPENDICULAR gets the root 3.
    #[test]
    fn the_first_bond_of_the_slot_gives_the_root_3() {
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [0.0, 1.0]], &[1, 1, -1]);
        let parallel = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        s.d_nodes[parallel].circle_roots = [1, 1];
        let perpendicular = s.make_between_fixed(b, l[0], l[2], ConstraintKind::PERPENDICULAR);
        s.d_nodes[perpendicular].circle_roots = [1, 1];
        s.rearrange_between_fixed(l[0]);
        assert!(!s.d_nodes.contains(parallel), "the stack erases the PARALLEL");
        let made = nodes_of(&s.d_nodes, &s.d_lists, b.list)[0];
        let node = &s.d_nodes[made];
        assert_eq!(node.kind, ConstraintKind::PERPENDICULAR);
        assert_eq!(node.bonds.map(|h| s.bonds[h].g_node), [l[2], l[1]]);
        assert_eq!(node.circle_roots, [3, 3]);
    }

    /// The model of the seed 249 of the profile `comsol`: two PARALLELs and a PERPENDICULAR at the line 1. The second
    /// loop makes the PARALLEL (2, 3) and then the PERPENDICULAR (2, 4), and the stack erases the two d nodes.
    #[test]
    fn three_bonds_give_a_parallel_and_a_perpendicular() {
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0]], &[1, 1, 1, -1]);
        let perpendicular = s.make_between_fixed(b, l[3], l[0], ConstraintKind::PERPENDICULAR);
        let second = s.make_between_fixed(b, l[0], l[2], ConstraintKind::PARALLEL);
        let first = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        for (d, roots) in [(perpendicular, [3, 3]), (second, [1, 1]), (first, [1, 1])] {
            s.d_nodes[d].circle_roots = roots;
        }
        let counter = s.globals.node_counter;
        s.rearrange_between_fixed(l[0]);
        assert!(!s.d_nodes.contains(second) && !s.d_nodes.contains(perpendicular));
        let made = nodes_of(&s.d_nodes, &s.d_lists, b.list);
        let summary: Vec<_> = made[..2]
            .iter()
            .map(|&d| {
                let node = &s.d_nodes[d];
                (node.kind, node.bonds.map(|h| s.bonds[h].g_node), node.creation_number)
            })
            .collect();
        assert_eq!(
            summary,
            [
                (ConstraintKind::PERPENDICULAR, [l[1], l[3]], counter.wrapping_add(2)),
                (ConstraintKind::PARALLEL, [l[1], l[2]], counter.wrapping_add(1)),
            ]
        );
        assert_eq!(made[2], first);
        assert_eq!(s.g_nodes[l[0]].bond_counts.0, [1, 1]);
    }

    /// Two partners with an angle of 45 degrees: no make, and the two d nodes stay.
    #[test]
    fn two_partners_with_a_different_angle_have_no_make() {
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [1.0, 1.0]], &[1, 1, 1]);
        let second = s.make_between_fixed(b, l[0], l[2], ConstraintKind::PARALLEL);
        let first = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        let count = s.d_nodes.len();
        s.rearrange_between_fixed(l[0]);
        assert_eq!(s.d_nodes.len(), count);
        assert!(s.d_nodes.contains(second) && s.d_nodes.contains(first));
    }

    /// A d node of the stack that is not a system node becomes passive (0x9041db).
    #[test]
    fn an_application_d_node_of_the_stack_becomes_passive() {
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [1.0, 0.0]], &[1, 1, 1]);
        let dimensions = s.partitions[s.main].dimensions;
        let application = s.make_constraint(l[0], l[2], ConstraintKind::PARALLEL, dimensions);
        s.activate(application);
        s.d_nodes[application].flags |= BETWEEN_FIXED;
        let _ = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        let h = s.d_nodes[application].bonds[0];
        assert!(s.active_bonds(l[0]).contains(&h));
        s.rearrange_between_fixed(l[0]);
        assert!(s.d_nodes.contains(application));
        assert!(!s.active_bonds(l[0]).contains(&h));
    }

    /// A point has one sub class (512). With no second bond in it, the function returns with no change.
    #[test]
    fn a_point_with_one_bond_in_its_sub_class_changes_nothing() {
        let (mut s, [p, _], _) = two_points(1, 2);
        let count = s.d_nodes.len();
        s.rearrange_bf_equivalences(p);
        assert_eq!(s.d_nodes.len(), count);
    }

    /// A COINCIDENT of two lines has the equivalence 1024 (the offset), which is the sub class 1 of a line, and the
    /// PARALLEL is in the sub class 0. Each sub class has one bond, thus the function returns with no change.
    #[test]
    fn the_offset_equivalence_has_its_own_sub_class() {
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [1.0, 0.0]], &[1, 1, 1]);
        let coincident = s.make_between_fixed(b, l[0], l[2], ConstraintKind::COINCIDENT);
        s.d_nodes[coincident].flags &= !IDENTITY;
        let _ = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        let count = s.d_nodes.len();
        s.rearrange_bf_equivalences(l[0]);
        assert_eq!(s.d_nodes.len(), count);
    }

    /// An ellipse has the four sub classes 1, 512, 2, and 4 (`index_of_equiv_sub_class`, 0xb367c0). A spline has the
    /// two sub classes 1 and 16385, and a component of no sub class stops (task K.3).
    #[test]
    fn an_ellipse_has_four_sub_classes() {
        let classes: Vec<_> = [1, 512, 2, 4]
            .into_iter()
            .map(|c| equiv_sub_class(GeometryKind::ELLIPSE, GComp(c)))
            .collect();
        assert_eq!(classes, [0, 1, 2, 3]);
        assert_eq!(equiv_sub_class(GeometryKind(5), GComp(1)), 0);
        assert_eq!(equiv_sub_class(GeometryKind(5), GComp(16385)), 1);
        let stop = std::panic::catch_unwind(|| equiv_sub_class(GeometryKind(5), GComp(2)));
        assert!(stop.is_err());
    }

    /// A DISTANCE has no equivalence (0x903f5a): the loops ignore it, thus the sub class has one bond and the
    /// function returns.
    #[test]
    fn a_bond_with_no_equivalence_is_ignored() {
        let (mut s, l, b) = fixed_lines(&[[1.0, 0.0], [1.0, 0.0]], &[1, 1, 1]);
        let distance = s.make_between_fixed(b, l[0], l[2], ConstraintKind::DISTANCE);
        let parallel = s.make_between_fixed(b, l[0], l[1], ConstraintKind::PARALLEL);
        let count = s.d_nodes.len();
        s.rearrange_between_fixed(l[0]);
        assert_eq!(s.d_nodes.len(), count);
        assert!(s.d_nodes.contains(distance) && s.d_nodes.contains(parallel));
    }

    /// With the root 2 of the identity bond, the moved PERPENDICULAR gets the root 4 − r and the alignment 4 (0x904917).
    #[test]
    fn the_root_2_turns_the_root_of_a_moved_perpendicular() {
        let (mut s, [l1, ..], [perpendicular, _, identity]) = fixed_line_with_an_identical();
        s.d_nodes[identity].circle_roots = [2, 2];
        s.d_nodes[perpendicular].circle_roots = [1, 1];
        s.d_nodes[perpendicular].data.alignments[0] = 2;
        s.globals.root_writes = true;
        s.rearrange_between_fixed(l1);
        assert_eq!(s.d_nodes[perpendicular].circle_roots, [3, 3]);
        assert_eq!(s.d_nodes[perpendicular].data.alignments[0], 4);
    }
}
