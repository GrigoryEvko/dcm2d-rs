//! The equivalence propagation of `DCM2_constrained_to_fixed`: `solve_equivalences` (0x4ef4e0),
//! `solve_equivalences_matching` (0x4e03a0 for a list, 0x4da750 for one node), `solve_equiv_match` (0x4da120 and
//! 0x4d9910), and the `make_*` functions that move a geometry onto its equivalent.
//!
//! `solve_equiv_match(g, type, make, comp)` walks the bonds of the bond type from `g`. Each free partner that is not
//! visited moves onto `g` (`make`), gets the component, and continues the walk. Each d node of a walk that gives a
//! result gets the used mark. The visited flag of the original is one `DCM2_flag` for each call of
//! `solve_equivalences_matching`: here a set of the nodes.

use std::collections::HashSet;

use super::{bond_type, comp, not_ported};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::transform::Transform2d;
use crate::numeric::identity::ParallelMode;
use crate::system::System;
use crate::system::nodes::{DNode, FixedState, GNode};
use dcm_frustum::app::Application;

/// The type bits of the set nodes (`0x4000380`): the scalable sets and the sets
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The type bits of the geometries that `appropriate_g_type` (0x4d1f40) rejects for each bond type (`0xA703800`)
const NOT_EQUIVALENT_TYPE_BITS: u32 = 0xA70_3800;

/// The type bits of the geometries with a position (`0xF847F`): the centre of the rotation of `make_perpendicular`
const POSITION_TYPE_BITS: u32 = 0xF_847F;

/// The manager globals byte +235: the constructor (0x5a6ba0) writes 1 (the byte 3 of `xmmword_B98680` at +232, the
/// store at 0x5a6c61), and no writer of the byte is known. Measured: 1 in the analyses of the seeds 1737 (the profile
/// `comsol`) and 14004 (the profile `cad`).
pub(super) const RIGID_DIMENSIONS: bool = true;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`)
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;
/// Bit 1 of the flag word +296 of a d node: a d node between fixed geometries
const D_BETWEEN_FIXED: u32 = 2;

/// The function that moves a free geometry onto its equivalent: the member function pointer of
/// `solve_equivalences_matching`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Make {
    /// `make_identical` (0x4cee60): `DCM2_gm_make_identical`
    Identical,
    /// `make_concentric` (0x4cead0): `DCM2_gm_make_concentric`
    Concentric,
    /// `make_angled` (0x4d4d50): `DCM2_gm_make_parallel` or `DCM2_gm_make_perpendicular`
    Angled,
    /// `make_radii_equal` (0x4cec00)
    RadiiEqual,
    /// `make_major_radii_equal` (0x4ce9a0)
    MajorRadiiEqual,
    /// `make_minor_radii_equal` (0x4ced30)
    MinorRadiiEqual,
}

/// The six calls of `solve_equivalences(list, a2)` (0x4ef4e0): the bond type, the make function, and the component.
pub(super) const EQUIVALENCES: [(u32, Make, i32); 6] = [
    (bond_type::IDENTICAL, Make::Identical, comp::ALL),
    (bond_type::CONCENTRIC, Make::Concentric, comp::CENTRE),
    (bond_type::ANGLED, Make::Angled, comp::DIRECTION),
    (bond_type::RADII, Make::RadiiEqual, comp::RADIUS),
    (bond_type::MAJOR_RADII, Make::MajorRadiiEqual, comp::MAJOR),
    (bond_type::MINOR_RADII, Make::MinorRadiiEqual, comp::MINOR),
];

impl<F: Application> System<F> {
    /// `solve_equivalences(list, a2)` (0x4ef4e0): `solve_equivalences_matching` of the list for each bond type, then
    /// `solve_parameter_values(list)` (0x4ef410). The constructor gives the unknown list, and `analyse_set` the member
    /// list of a set. O(n · b).
    ///
    /// # Panics
    ///
    /// For the path that comes with task K.3: `solve_parameter_values` of a fixed t node.
    pub(super) fn ctf_solve_equivalences(&mut self, list: Id<NodeList<GNode>>, a2: bool) {
        for (kind, make, component) in EQUIVALENCES {
            self.ctf_matching_list(list, kind, make, component, a2);
        }
        // `solve_parameter_values(list)` (0x4ef410): a fixed node with slot 279 (`t_node`) or slot 287
        // (`t_value_g_node`) gets the values of its parameters. Only `DCM2_t_node` and `DCM2_t_value_g_node` have their
        // own slots, and the base slots (`DCM2_g_node::t_node`, 0x2775c0, and `t_value_g_node`, 0x270bf0) give null:
        // measured for points, lines, and circles in the generated models, for an ellipse in
        // `b3_point_ellipse_distance`, for the fixed nodes of `e2_p_node_term` (no call at 0x4ef450), and for the fixed
        // rho variable of a rigid conic in the `api` session of the seed 688. One flagged set serves all the nodes of
        // the list.
        let mut flagged = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let geometry = self.geometry(g);
            let parameter = geometry.kind == GeometryKind::T_NODE || self.t_value_g_node(g).is_some();
            if self.g_nodes[g].fixed == FixedState::FIXED && parameter && flagged.insert(g) {
                self.ctf_solve_parameter_values(g, &mut flagged, 129);
            }
        }
    }

    /// `solve_parameter_values(g, flagged, a4)` (0x4d4f90, the part of 0x4d5410) of the fixed t node or t value `g`, or
    /// of a node of the walk. O(b) in the bonds of the walk.
    ///
    /// 1. The integer +48 of `g` gets the bits `a4` ([`Self::ctf_set_int`]).
    /// 2. Each of the active bonds of `g` (the first +16 bonds of the list +168, from the head) with a d node of the
    ///    type 72 (EQUAL_T): if the node O at the other end is free (`DCM2_g_node::free`), `transforming(O)`
    ///    ([`Self::ctf_transforming`], which keeps the transforms of the scalar freedom of O), then slot 337 of O
    ///    (`set_scalar_value`) with slot 336 of `g` (`scalar_value`). Slot 337 of a t value
    ///    (`DCM2_scalar_value_g_node::set_scalar_value`, 0x9529c0) is slot 377 (`set_value`,
    ///    [`Self::scalar_value_set_value`]). Then, if O is not flagged yet, the same walk from O.
    ///
    /// Measured with `gdb` in the feat session of the seed 1: 208 calls of the walk, 80 calls of the slot 337 of a t
    /// value, and none of a t node.
    ///
    /// # Panics
    ///
    /// For a free t node at the other end of an EQUAL_T (task C.1ml): slot 337 of a t node
    /// (`DCM2_t_node::set_scalar_value`, 0xafda70) is slot 371 (`DCM2_t_node::set_value`), which writes the scalar
    /// freedom and calls slot 373 (`set_other_value`, 0xafe940) on the help object of the dim end of the node.
    fn ctf_solve_parameter_values(&mut self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, a4: i32) {
        self.ctf_set_int(g, self.g_nodes[g].number | a4);
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::EQUAL_T {
                continue;
            }
            let other = self.other_node(h);
            // `DCM2_g_node::free` (0x5e5510): +140 more than 1, unsigned.
            if self.g_nodes[other].fixed.0 > 1 {
                if self.t_value_g_node(other).is_none() {
                    crate::system::t_nodes::t_node_stop(
                        "set_scalar_value of a free t node (DCM2_t_node::set_value and set_other_value of its help \
                         object) at an EQUAL_T in DCM2_constrained_to_fixed::solve_parameter_values",
                        0x4d_4f90,
                    );
                }
                self.ctf_transforming(other);
                // Slot 336 (`scalar_value`) of `g`: slot 382 of a t node, slot 380 of a t value.
                let value = if self.g_nodes[g].t_node.is_some() {
                    self.t_value(g)
                } else {
                    self.scalar_value_of(g)
                };
                self.scalar_value_set_value(other, value);
            }
            if flagged.insert(other) {
                self.ctf_solve_parameter_values(other, flagged, a4);
            }
        }
    }

    /// `solve_equivalences_matching(list, type, make, comp, a5)` (0x4e03a0): from each node of the list that is fixed,
    /// that is in a fixed set (`my_set`), or each node with `a5`, `solve_equiv_match`. One visited set serves all the
    /// nodes. O(n · b).
    fn ctf_matching_list(&mut self, list: Id<NodeList<GNode>>, kind: u32, make: Make, component: i32, a5: bool) {
        let mut visited = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                // `LABEL_22` (0x4e0440): each member, from the head of the member list, that is fixed or is in a fixed
                // set, that the drag does not move directly while it is unmovable, and that the bond type can move.
                let set_fixed = self.g_nodes[g].fixed == FixedState::FIXED;
                for m in self.set_members(g) {
                    let fixed = self.g_nodes[m].fixed == FixedState::FIXED || set_fixed;
                    if fixed
                        && self.geometry(m).type_bit & SET_TYPE_BITS == 0
                        && !(self.unmovable(m) && self.being_dragged_directly(m, false))
                        && self.ctf_appropriate_g_type(m, kind)
                    {
                        self.ctf_equiv_match(m, kind, make, component, &mut visited, None, None);
                    }
                }
                continue;
            }
            if self.unmovable(g) && self.being_dragged_directly(g, false) {
                continue;
            }
            let fixed_set = self
                .my_set(g)
                .is_some_and(|set| self.g_nodes[set].fixed == FixedState::FIXED);
            if self.ctf_appropriate_g_type(g, kind) && (a5 || self.g_nodes[g].fixed == FixedState::FIXED || fixed_set) {
                self.ctf_equiv_match(g, kind, make, component, &mut visited, None, None);
            }
        }
    }

    /// `solve_equivalences_matching(g, type, make, comp, null, null)` (0x4da750) for one node: `solve_equiv_match`
    /// from `g` with a new visited set. A set node, an unmovable node that the drag moves directly, and a node that the
    /// bond type cannot move (`appropriate_g_type`) do nothing. Each node of the walk that gets the component goes onto
    /// `stack` (if any). O(b) in the bonds of the walk.
    pub(super) fn ctf_matching_one(
        &mut self,
        g: Id<GNode>,
        kind: u32,
        make: Make,
        component: i32,
        stack: Option<&mut Vec<Id<GNode>>>,
    ) {
        if self.geometry(g).type_bit & SET_TYPE_BITS != 0
            || (self.unmovable(g) && self.being_dragged_directly(g, false))
        {
            return;
        }
        if self.ctf_appropriate_g_type(g, kind) {
            self.ctf_equiv_match(g, kind, make, component, &mut HashSet::new(), stack, None);
        }
    }

    /// `DCM2_t_make_concentric(g, source, T)` (0xb1f370): T moves `g` by `c2 − c1`, with c1 and c2 the positions (slot
    /// 169 with `true`, in this sequence) of `g` and `source` in the present view. O(1).
    pub(crate) fn ctf_t_make_concentric(&self, g: Id<GNode>, source: Id<GNode>) -> Transform2d {
        let view = self.bond_globals().view;
        let c1 = self.bond_geometry(g).value(&view);
        let c2 = self.bond_geometry(source).value(&view);
        let mut t = Transform2d::IDENTITY;
        t.then_translate(c2 - c1);
        t
    }

    /// `solve_equiv_match(g, type, make, comp, flag, visited, stack, d)` (0x4da120, and 0x4d9910 with the same body):
    /// the walk of the bonds of the bond type from `g`. The result is 1 if a node of the walk gets the component.
    /// O(b) in the bonds of the walk.
    ///
    /// 1. A visited node gives 0. Else it becomes visited.
    /// 2. A node in a free set S (`my_set`, +140 is not 0) whose slot 233 (`single_active_node`,
    ///    [`Self::single_active_node`]) gives `false` is "in a set with several active nodes". Such a node that is
    ///    free gets no component: with no `d`, or with a `d` with the bit 1 of +296, it goes to the walk of its bonds
    ///    with the result 0, else the result is 0 with no walk.
    /// 3. Else, if its integer +48 has the component, the result is 0. Else the result is 1, the node goes on `stack`
    ///    (if there is one), and its integer gets the component. A node in a set that is not "in a set with several
    ///    active nodes" also gives the component to the integer +48 of its set.
    /// 3. Each of the active bonds, from the head, except the bond of `d`: an ANGLE carries the bond type 3 only if it
    ///    is rigid (with the manager globals byte +235) or has the property bit 3. In each other case, the d node
    ///    carries the bond types of its property bits (+284). A directed `g` and a PARALLEL or a PERPENDICULAR need
    ///    `alignment_specified(g, partner, d is not a PERPENDICULAR)`. A partner that is not visited and is free
    ///    moves onto `g` (`make`), and the walk continues from it. A partner in a free set whose slot 233 gives
    ///    `false` does not move. A walk with a result marks its d node.
    #[allow(clippy::too_many_arguments)]
    fn ctf_equiv_match(
        &mut self,
        g: Id<GNode>,
        kind: u32,
        make: Make,
        component: i32,
        visited: &mut HashSet<Id<GNode>>,
        mut stack: Option<&mut Vec<Id<GNode>>>,
        d: Option<Id<DNode>>,
    ) -> bool {
        if !visited.insert(g) {
            return false;
        }
        let set = self.my_set(g);
        let several = set.is_some_and(|s| self.g_nodes[s].fixed != FixedState::FIXED && !self.single_active_node(s));
        let mut result = false;
        if several && self.g_nodes[g].fixed != FixedState::FIXED {
            if d.is_some_and(|e| self.d_nodes[e].flags & D_BETWEEN_FIXED == 0) {
                return false;
            }
        } else {
            let number = self.g_nodes[g].number;
            result = number & component == 0;
            if result && let Some(stack) = stack.as_deref_mut() {
                stack.push(g);
            }
            self.ctf_set_int(g, number | component);
            if let Some(s) = set
                && !several
            {
                self.ctf_set_int(s, self.g_nodes[s].number | component);
            }
        }
        for h in self.active_bonds(g) {
            let e = self.bonds[h].d_node;
            if Some(e) == d {
                continue;
            }
            let node = &self.d_nodes[e];
            // 0x4da2b3 and 0x4da2bc: only an ANGLE with the bond type 3 takes the rigid test. Each other case goes to
            // the test of the property bit (0x4da288).
            let carries = if node.kind == ConstraintKind::ANGLE && kind == bond_type::ANGLED {
                (RIGID_DIMENSIONS && node.rigid) || node.properties & 8 != 0
            } else {
                (node.properties >> kind) & 1 != 0
            };
            if !carries {
                continue;
            }
            let partner = self.other_node(h);
            let angular = matches!(node.kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR);
            if self.directed(g)
                && angular
                && !self.ctf_alignment_specified(g, partner, node.kind != ConstraintKind::PERPENDICULAR)
            {
                continue;
            }
            if visited.contains(&partner) {
                continue;
            }
            let movable_in_set = self
                .my_set(partner)
                .is_none_or(|s| self.g_nodes[s].fixed == FixedState::FIXED || self.single_active_node(s));
            if movable_in_set && self.g_nodes[partner].fixed != FixedState::FIXED {
                if self.g_nodes[partner].equal_size.is_some() {
                    not_ported("DCM2_equal_scalar::set_size in solve_equiv_match", 0x4d_a4c5);
                }
                self.ctf_make(make, h, partner, g);
            }
            if self.ctf_equiv_match(partner, kind, make, component, visited, stack.as_deref_mut(), Some(e)) {
                result = true;
                self.ctf_mark_used(e);
            }
        }
        result
    }

    /// `appropriate_g_type(g, type)` (0x4d1f40, and the parts 0x4cdab0 and 0x4ccd20): `true` if the bond type can
    /// move the geometry of `g`. O(1).
    ///
    /// A set node, and an unmovable node that the drag moves directly, give `false`. A t node (the type 27) or a node
    /// with a t value g node (slot 287) gives `true` only for the bond type 7. An equal size node gives `true` only for
    /// the identity. Else the type bits 0xA703800 give `false`, and the bond type selects: 0 and the identity give
    /// `true`, a CONCENTRIC needs a point, a circle, or an ellipse, the bond type 3 needs an angular geometry, the
    /// equal radii need a circle, and the two equal ellipse radii need an ellipse.
    pub(super) fn ctf_appropriate_g_type(&self, g: Id<GNode>, kind: u32) -> bool {
        let geometry = self.geometry(g);
        if geometry.type_bit & SET_TYPE_BITS != 0 || (self.unmovable(g) && self.being_dragged_directly(g, false)) {
            return false;
        }
        // A t node (the type 27), or a node with a t value g node (slot 287, none in the port), takes only the bond type
        // 7, which no call of the port gives.
        if geometry.kind == GeometryKind::T_NODE {
            return kind == bond_type::T_VALUE;
        }
        if self.g_nodes[g].equal_size.is_some() {
            return kind == bond_type::IDENTICAL;
        }
        if geometry.type_bit & NOT_EQUIVALENT_TYPE_BITS != 0 {
            return false;
        }
        let t = geometry.kind;
        match kind {
            0 | bond_type::IDENTICAL => true,
            bond_type::CONCENTRIC => {
                t == GeometryKind::POINT || t == GeometryKind::CIRCLE || t == GeometryKind::ELLIPSE
            }
            bond_type::ANGLED => self.an_angular_geometry(g),
            bond_type::RADII => t == GeometryKind::CIRCLE,
            bond_type::MAJOR_RADII | bond_type::MINOR_RADII => t == GeometryKind::ELLIPSE,
            _ => false,
        }
    }

    /// `alignment_specified(g1, g2, perpendicular)` (0x4d9830): `true` if the alignment of the two directions is
    /// known. O(1).
    ///
    /// The same node, or a relative alignment that is not 0, gives `true`. Else the partition object +3280 or the
    /// option 1038100 gives `false`. Else the result is `true` if the two geometries are not perpendicular (or not
    /// parallel), with the manager resolutions +88 and +96.
    ///
    /// # Panics
    ///
    /// For the partition object +3280 and for the option 1038100 (task K.3).
    pub(super) fn ctf_alignment_specified(&self, g1: Id<GNode>, g2: Id<GNode>, perpendicular: bool) -> bool {
        if g1 == g2 {
            return true;
        }
        let p = self.partition_of(g1);
        let tt = u8::try_from(self.partitions[p].global_data.types_table).unwrap_or(0);
        if self
            .relative_alignment(p, tt, g1, g2)
            .unwrap_or_else(|e| panic!("relative_alignment of alignment_specified (0x4d9830): {e}"))
            != 0
        {
            return true;
        }
        if self.globals.options.flag(X2D_BEHAVIOUR) {
            not_ported("alignment_specified with the option 1038100", 0x4d_98a4);
        }
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let (a, b) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let aligned = if perpendicular {
            crate::system::failure::rig::geometries_perpendicular(&a, &b, angular, &view)
        } else {
            crate::system::failure::rig::geometries_parallel(&a, &b, angular, &view)
        };
        !aligned
    }

    /// The make functions of the walk (the member function pointer `make(h, g, source)`): move the free geometry of
    /// `g` onto the geometry of `source`, after `transforming` (0x4d4c20, and its inline copies in `make_identical`
    /// and `make_concentric`: [`Self::ctf_transforming`]). O(f) in the flagged nodes.
    ///
    /// # Panics
    ///
    /// For the equal ellipse radii: task K.3. Also for the panics of [`Self::make_radii_equal`]
    /// and of [`Self::ctf_transforming`].
    fn ctf_make(&mut self, make: Make, h: Id<crate::system::nodes::Bond>, g: Id<GNode>, source: Id<GNode>) {
        self.ctf_transforming(g);
        match make {
            Make::Identical => self.gm_make_identical(g, source),
            Make::Concentric => {
                // `DCM2_gm_make_concentric(g, source)` (0x5c6d10): `DCM2_t_make_concentric`, then geometry slot 38
                // applies T.
                let t = self.ctf_t_make_concentric(g, source);
                self.gm_transform(g, &t);
            }
            Make::Angled => {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                let root = node.circle_roots[1];
                let mut t = Transform2d::IDENTITY;
                if node.kind == ConstraintKind::PARALLEL || node.flags & D_IDENTITY != 0 {
                    self.t_make_parallel(g, source, ParallelMode::Root(root), &mut t);
                } else if node.kind == ConstraintKind::PERPENDICULAR {
                    let first = node.bonds[0];
                    self.ctf_t_make_perpendicular(g, source, root, h != first, &mut t);
                } else if self.d_an_angle(d) {
                    self.ctf_t_make_angle(h, g, source, &mut t);
                } else {
                    return;
                }
                self.gm_transform(g, &t);
            }
            // `make_radii_equal` (0x4cec00): `DCM2_gm_make_radii_equal(g, source)` (0x5c6e10).
            Make::RadiiEqual => self.make_radii_equal(g, source),
            Make::MajorRadiiEqual => not_ported("make_major_radii_equal", 0x4c_e9a0),
            Make::MinorRadiiEqual => not_ported("make_minor_radii_equal", 0x4c_ed30),
        }
    }

    /// The angle case of `make_angled(h, g, source)` (0x4d4d50, after the test of slot 105, `an_angle`): the d node D
    /// of the bond `h` of `source` gives the transform T of `g`. O(1).
    ///
    /// The bond data `DCM2_bond_data(g, source, e, root, v)` (0x2bb550) has the dimension end e of the pair of `h`
    /// (the bond of `g`), the root `circle_root(1)` of D, and the value v of the dimension data of D
    /// (`DCM2_dimension_data::value`). Then `DCM2_t_l_l_a(bond, T, c)` (0xb23330) with the centre c = slot 169 of
    /// the geometry of `g` (`value(true)`).
    fn ctf_t_make_angle(
        &self,
        h: Id<crate::system::nodes::Bond>,
        g: Id<GNode>,
        source: Id<GNode>,
        t: &mut Transform2d,
    ) {
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let globals = self.bond_globals();
        let moving = self.bond_geometry(g);
        let centre = moving.value(&globals.view);
        let b = crate::construct::bond::BondData::with_root(
            Some(moving),
            Some(self.bond_geometry(source)),
            Some(node.data),
            pair == node.bonds[0],
            node.circle_roots[1],
            node.data.value(),
            globals,
        );
        let _ = crate::construct::points_lines::t_l_l_a(&b, t, Some(centre));
    }

    /// `DCM2_t_make_perpendicular(a, b, root, a4, T)` (0xb1efc0): turn T after it so that the direction of `a`
    /// becomes perpendicular to the direction of `b`. O(1).
    ///
    /// d2 is the direction of `b` and d1 the direction of `a` (slot 172 with `(true, true)`, in this order). d2
    /// changes its sign if bit 1 of `root − 1` is the same as `a4`. The centre is the position of `a` (slot 169) for
    /// the type bits 0xF847F, else the origin. Then `then_rotate(centre, d1 · d2, d1 × d2, L, A, E)` (0xb199c0), as
    /// in [`System::t_make_perpendicular`].
    pub(super) fn ctf_t_make_perpendicular(
        &self,
        a: Id<GNode>,
        b: Id<GNode>,
        root: i32,
        a4: bool,
        t: &mut Transform2d,
    ) {
        let view = self.bond_globals().view;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let mut d2 = gb.direction(&view);
        let d1 = ga.direction(&view);
        if (root.wrapping_sub(1) & 2 != 0) == a4 {
            d2 = -d2;
        }
        let centre = if self.geometry(a).type_bit & POSITION_TYPE_BITS != 0 {
            ga.value(&view)
        } else {
            d3u::geom::Vec2::ZERO
        };
        let cross = d1.cross(d2);
        let dot = d1.dot(d2);
        let r = self.globals.resolutions;
        t.then_rotate_composed(centre, dot, cross, r.linear, r.angular, r.relative);
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn a_fixed_t_node_gives_its_value_to_the_free_t_value_and_the_destructor_restores_it() {
        // The ellipse 1 with the points 2 and 3 on it (the help parameters 0.2 and 1.1), the t nodes of the two
        // COINCIDENT bonds, and one t value of the two (`make_equal_t_value`).
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        s.app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        s.app.shapes.insert(3, Shape::Point([1.4, 1.8]));
        for (d, value) in [(11, 0.2), (12, 1.1)] {
            s.app.dimensions.insert(d, (DType::Coincident, 0.0));
            s.app.help_parameters.borrow_mut().insert((d, 1), value);
        }
        let g = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        s.globals.backdoor.create_t_nodes = true;
        let points = [2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a point"));
        let [t1, t2] = [(11, points[0], 21, 0.2), (12, points[1], 22, 1.1)].map(|(ad, point, pn, value)| {
            let d = s.add_d(AppPtr::from_addr(ad), point, g).expect("a coincident");
            let t = s.t_parameter_node(AppPtr::from_addr(pn), g, d).expect("a t node");
            s.g_nodes[t].t_node.as_deref_mut().expect("a t node").start = value;
            t
        });
        let _ = s.make_equal_t_value(t1, t2, None);
        let v = s.my_t_value(t1).expect("a t value");
        s.g_nodes[t1].fixed = FixedState::FIXED;
        s.g_nodes[t2].fixed = FixedState::FIXED;
        s.globals.apply_state = ApplyState(1);
        let before = s.value_node(v).expect("a t value").transforms;
        s.ctf_saved.push(Vec::new());
        let mut flagged = HashSet::from([t1]);
        s.ctf_solve_parameter_values(t1, &mut flagged, 129);
        // The walk sets the value from t1 (0.2), then walks from the value to t2, and from t2 sets it again (1.1):
        // `DCM2_scalar_freedom::set_value` writes the transform 1.1 − start.
        let start = s.value_node(v).expect("a t value").start;
        assert_eq!(s.scalar_value_of(v).to_bits(), (start + (1.1 - start)).to_bits());
        assert_eq!(s.g_nodes[v].number & 129, 129);
        assert_eq!(
            s.ctf_saved.last().map(Vec::len),
            Some(1),
            "transforming keeps the value once"
        );
        let saved = s.ctf_saved.pop().expect("the frame of the analysis");
        for x in saved.iter().rev() {
            if let Some(transforms) = x.scalar {
                s.restore_scalar_transforms(x.g, transforms);
            }
        }
        assert_eq!(s.value_node(v).expect("a t value").transforms, before);
    }
}
