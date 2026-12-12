//! The offset curves: `DCM_add_offset_g` and `DCM_query_offset_distance`, the geometry of an offset curve
//! (`DCM2_orig_offset_curve` and its subclasses), and the links between an offset node and its parent.
//!
//! The application gives an offset curve of a curve with `DCM_add_offset_g(ds, ap, parent)`. The partition of the
//! parent makes a g node of the offset type for the type of the parent (`DCM2_idimension_system::add_offset_g`,
//! 0x76a2d0):
//!
//! | Type of the parent | Type of the offset | Geometry class |
//! | --- | --- | --- |
//! | 3 (ellipse), 19 | 19 (`OFFSET_ELLIPSE`) | `DCM2_offset_ellipse` (vtable 0xdab4a0) |
//! | 4 (parametric), 18 | 18 (`OFFSET_PARAMETRIC`) | `DCM2_offset_parametric` |
//! | 5 (spline), 21 | 21 (`OFFSET_SPLINE`) | `DCM2_offset_spline` |
//! | 6 (conic), 20 | 20 (`OFFSET_CONIC`) | `DCM2_offset_conic` |
//!
//! The port makes the four classes at the add. Their update at the add (`update_specific`, 0x5d95b0 for an ellipse,
//! 0x5d8160 for a parametric curve and a spline, 0x5d9cb0 for a conic) has the same steps: the callback
//! `offset_orientation`, then the extensions and the bounds, which call no callback. The evaluators of the bond
//! geometries of the offsets of a parametric curve, a spline, and a conic have no port.
//!
//! The geometry keeps the base curve (+392, `offset_base`, the first curve of the chain that is not an offset), the
//! parent (+400, `offset_parent`), the side (+408), the signed distance (+416), and the application distance (+424).
//! The sides `DCM_OFFSET_LEFT` (0) and `DCM_OFFSET_INSIDE` (2) give a negative distance. The offset node gets a
//! `DCM2_offset_g_node_data` (vtable 0xdf9c78) with the parent g node at +32, and the parent gets the offset node in its
//! `DCM2_offset_ref_list` (+192).
//!
//! The PGM frustum (`DCM2_geometry_freedom::pgm_frustum`) is off in the port: each wrapper of `DCM2_frustum_wrapper`
//! calls the application.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::ffi;

use super::System;
use super::nodes::{GNode, Geometry};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};

/// The key of option 10000 (`FCACHEING`).
const CACHEING: i32 = 10000;

/// The type bits of the four offset types (18 thru 21): the test `type_bit & 0xF0000` of
/// `get_value_from_app_or_pgm` (0x5d7130).
pub const OFFSET_TYPES: u32 = 0x000F_0000;

/// The data of an offset curve: the fields +392 thru +456 of `DCM2_orig_offset_curve`.
///
/// The extensions (+432, +440) and the bounds handler (+448) of the class have no port: an offset of an ellipse has no
/// extension, and the bounds handler (`new_bound_handler`, 0x5d7250) reads the base curve only. Thus no callback comes
/// from them.
#[derive(Clone, Debug)]
pub struct OffsetGeometry {
    /// The base curve (+392): slot 114 (`offset_base`) of the parent, that is the parent itself (0x5da4c0), or the
    /// base of a parent that is an offset curve (0x5d6d00)
    pub base: Id<Geometry>,
    /// The parent curve (+400, `offset_parent` 0x5d6c30)
    pub parent: Id<Geometry>,
    /// The side (+408, `offset_side` 0x5d6cc0): the last answer of `offset_orientation`
    pub side: i32,
    /// The signed distance from the parent (+416). `offset_distance` (slot 129, 0x5d7940) reads it.
    pub distance: f64,
    /// The application distance (+424, `application_offset_distance` 0x32eb40): the distance of the last read from
    /// the application
    pub app_distance: f64,
}

/// `DCM2_get_offset_side(geometry, d)` (0x5dac50): the public side of the signed distance `d` of an offset of the type
/// `kind`, with the linear resolution `tol`.
///
/// - 19 (an offset of an ellipse): `OUTSIDE` (3) if `-tol <= d`, else `INSIDE` (2).
/// - 18, 20, and 21: `RIGHT` (1) if `-tol <= d`, else `LEFT` (0).
/// - Each other type: −1.
///
/// The test is `setbe` after `comisd` (or `ucomisd`) of `-tol` with `d`: a NaN gives the first side. O(1).
#[must_use]
pub fn offset_side(kind: GeometryKind, tol: f64, d: f64) -> i32 {
    let first = crate::branch::jbe(-tol, d);
    match kind {
        GeometryKind::OFFSET_ELLIPSE => i32::from(first) + 2,
        GeometryKind::OFFSET_PARAMETRIC | GeometryKind::OFFSET_CONIC | GeometryKind::OFFSET_SPLINE => i32::from(first),
        _ => -1,
    }
}

/// The sign of an application distance for the side `side`: the sides 0 (`LEFT`) and 2 (`INSIDE`) negate it. The test
/// is `(side & 0xFFFFFFFD) == 0` of `get_value_from_app_or_pgm` (0x5d7130). O(1).
#[must_use]
pub const fn negated_side(side: i32) -> bool {
    side & !2 == 0
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::add_offset_g(ap, parent)` (0x68c5b0): add an offset curve of the curve `parent`. The
    /// result is `None` if the type of the parent has no offset.
    ///
    /// `allowed_to_add_g` (slot 6) is true in the port. The partition of the parent (slot 28) adds the node
    /// (`DCM2_idimension_system::add_offset_g`, 0x76a2d0). Then the manager deletes the two checkers, and the base
    /// `new_g_node` (slot 29) does nothing. O(n) in the nodes of the partition, for the reset.
    pub fn add_offset_g(&mut self, ap: AppPtr, parent: Id<GNode>) -> Option<Id<GNode>> {
        let p = self.partition_of(parent);
        let node = self.add_offset_to_partition(p, ap, parent);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        node
    }

    /// `DCM2_idimension_system::add_offset_g(ap, parent)` (0x76a2d0): the part of [`Self::add_offset_g`] in the
    /// partition `p`.
    ///
    /// 1. The type of the offset comes from the type of the parent (refer to the table of [`super::offset`]). Another
    ///    type gives `None`.
    /// 2. The g node constructor (0x5e4ee0) puts a new node in the list of the unknown nodes (+56).
    ///    `make_geometry_data` (0x5e4750) makes the geometry of the type 19 in its place: a `DCM2_geometry` with the
    ///    vtable 0xdab4a0 and the fields +392 thru +456 at 0. Then the creation number and the freedoms (1).
    /// 3. A `DCM2_offset_g_node_data` with the parent at +32 replaces the node data. Slot 118 of the new geometry
    ///    (`set_offset_g_data(parent)`, 0x5d6bf0) writes +400 and +392, and `DCM2_g_node::add_offset` (0x76a210) puts
    ///    the new node in the offset list of the parent.
    /// 4. Slot 175 of the new geometry (`update_cached_value(true)`): [`Self::read_offset`], the callbacks
    ///    `offset_orientation` and `offset_distance`.
    /// 5. `reset(0, 0, 1, 0)`. The positioner (manager globals +400) is null in the port.
    ///
    /// O(n) in the nodes of the partition, for the reset.
    fn add_offset_to_partition(&mut self, p: Id<super::Partition>, ap: AppPtr, parent: Id<GNode>) -> Option<Id<GNode>> {
        let kind = match self.geometry(parent).kind {
            GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => GeometryKind::OFFSET_ELLIPSE,
            GeometryKind::PARAMETRIC | GeometryKind::OFFSET_PARAMETRIC => GeometryKind::OFFSET_PARAMETRIC,
            GeometryKind::SPLINE | GeometryKind::OFFSET_SPLINE => GeometryKind::OFFSET_SPLINE,
            GeometryKind::CONIC | GeometryKind::OFFSET_CONIC => GeometryKind::OFFSET_CONIC,
            _ => return None,
        };
        let caching = self.globals.options.flag(CACHEING);
        let parent_geometry = self.g_nodes[parent].geometry;
        let base = self.geometries[parent_geometry]
            .offset
            .as_ref()
            .map_or(parent_geometry, |offset| offset.base);
        let mut geometry = Geometry::new(kind, ap, caching);
        geometry.offset = Some(Box::new(OffsetGeometry {
            base,
            parent: parent_geometry,
            side: 0,
            distance: 0.0,
            app_distance: 0.0,
        }));
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        self.g_nodes[node].offset_parent = Some(parent);
        self.g_nodes[parent].offsets.push(node);
        self.read_offset(node);
        self.reset(p, true);
        Some(node)
    }

    /// Return the offset data of the geometry of `g`.
    ///
    /// # Panics
    ///
    /// If `g` is not an offset curve.
    #[must_use]
    pub fn offset_geometry(&self, g: Id<GNode>) -> &OffsetGeometry {
        self.geometry(g)
            .offset
            .as_deref()
            .expect("the g node is an offset curve")
    }

    /// Slot 175 of an offset curve: `DCM2_orig_offset_curve::update_cached_value(all)` (0x5d8020). Only an application
    /// geometry reads (the frustum bits +32 & 7).
    ///
    /// 1. Slot 231 (`DCM2_offset_ellipse::update_specific`, 0x5d95b0): the side (+408) gets `offset_orientation(offset,
    ///    parent)`. The update of the extensions and of the bounds calls no callback (refer to [`OffsetGeometry`]).
    /// 2. The inline `get_value_from_app_or_pgm` (0x5d7130): d gets `offset_distance(offset, parent)`, negated for the
    ///    sides 0 and 2. The application frustum gives the flag "found" = 1, thus the value is `0.0 + d` for a parent
    ///    that is not an offset curve, or `application_offset_distance` (slot 131) of the parent `+ d`. The value goes
    ///    into +424 and +416.
    ///
    /// O(1).
    pub(crate) fn read_offset(&mut self, node: Id<GNode>) {
        let id = self.g_nodes[node].geometry;
        if self.geometries[id].internal {
            return;
        }
        let ag = self.geometries[id].app;
        let parent = self.offset_geometry(node).parent;
        let parent_ag = self.geometries[parent].app;
        let side = self.app.offset_orientation(ag, parent_ag).0;
        self.geometries[id]
            .offset
            .as_mut()
            .expect("the g node is an offset curve")
            .side = side;
        let d = self.app.offset_distance(ag, parent_ag);
        let d = if negated_side(side) { -d } else { d };
        let parent_geometry = &self.geometries[parent];
        let value = if parent_geometry.type_bit & OFFSET_TYPES == 0 {
            d + 0.0
        } else {
            // Slot 131 of an offset parent (`application_offset_distance`, 0x32eb40): its +424.
            let parent_distance = parent_geometry
                .offset
                .as_ref()
                .expect("a geometry of an offset type is an offset curve")
                .app_distance;
            parent_distance + d
        };
        let offset = self.geometries[id]
            .offset
            .as_mut()
            .expect("the g node is an offset curve");
        offset.app_distance = value;
        offset.distance = value;
    }

    /// The root of the offset tree of `g`: slot 13 of the node data (`offset_base`). An offset node gives the root of its
    /// parent (0x769730), and each other node gives itself. O(k) in the depth of the tree.
    #[must_use]
    pub fn offset_root(&self, g: Id<GNode>) -> Id<GNode> {
        let mut node = g;
        while let Some(parent) = self.g_nodes[node].offset_parent {
            node = parent;
        }
        node
    }

    /// `DCM2_g_node::shares_offset_tree(other)` (0x76a180): `true` for two different nodes, one of them an offset node
    /// (slot 12 of the node data, `offset_node`), with the same root ([`Self::offset_root`]). O(k) in the depth.
    #[must_use]
    pub fn shares_offset_tree(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        if a == b {
            return false;
        }
        if self.g_nodes[a].offset_parent.is_none() && self.g_nodes[b].offset_parent.is_none() {
            return false;
        }
        self.offset_root(a) == self.offset_root(b)
    }

    /// Slot 67 of the node data of an offset node, the first step of its erase: `DCM2_offset_g_node_data::
    /// on_erase_g_node` (0x76adb0). The offset leaves the offset list (+192) of its parent (+32 of the node data),
    /// as `DCM2_g_node::remove_offset` (0x76ad40) does. Another node does nothing. O(k) in the offsets of the parent.
    pub(crate) fn offset_on_erase_g_node(&mut self, g: Id<GNode>) {
        if let Some(parent) = self.g_nodes[g].offset_parent {
            super::erase::remove_first(&mut self.g_nodes[parent].offsets, &g);
        }
    }

    /// The head of the offset list (+192) of `g`: the newest offset, because the list puts a new offset at its head
    /// (refer to [`Self::offset_tree`]). O(1).
    #[must_use]
    pub(crate) fn newest_offset(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g].offsets.last().copied()
    }

    /// `DCM2_g_node::unresolved_offsets(null)` (0x76a510): `true` if an offset of the tree of `g` has an internal status
    /// other than 11 (`RESOLVED`). The port has no set, thus the test of the set of the offset does not occur. O(n) in
    /// the tree.
    #[must_use]
    pub fn unresolved_offsets(&self, g: Id<GNode>) -> bool {
        self.offset_tree(g).into_iter().any(|o| self.s_status(o) != 11)
    }

    /// Slot 4 of the node data of an offset node: `DCM2_offset_g_node_data::resolvable(alt, stack, want, null)`
    /// (0x769760). The result is the code and the active bonds of the util. O(b) in the bonds.
    ///
    /// The internal status 2 gives 0. A fixed or frozen node (+140 ≤ 1) gives 4 if `n_constraints(true)` (slot 199) is
    /// 0 or less, else 0. Else the util (`stack_active`, `not_resolvable`) and the walk of the active bonds of the bond
    /// list (+168) from its head (the active count +16, not the passive bonds at the tail): a d node with the status 2, an angle (slot 204), the types 15, 24, and 46, or an effective type other than
    /// 0 gives 0. A bond with the bit 2 of +296 (to a node of the tree) counts as a tree bond, and each other bond as an
    /// other bond. A second tree bond gives 0. A second other bond, or one bond of each kind, goes to
    /// `resolvable_within_set(null, stack, util)` ([`Self::resolvable_within_set`] with no alt, the set kind 4), whose
    /// code is the result. The code 6 gives the supports of the set (`enquire_bonds`). One tree bond or no bond gives
    /// 4. One other bond, to the partner P, gives 4 if the offset curve has no parameter limits (slot 66,
    /// [`Self::offset_curve_has_limits`]: an offset of an ellipse, 0x43c250). With the limits, a bond of the base of
    /// the tree (the active bonds from the head) whose d node has the effective type 0 and whose partner is in the
    /// tree of P (the same `offset_base`) gives 4, else the result is `resolvable_within_set`. Measured with `gdb` in
    /// the matrix model of the seed 2397: the offset spline (type 21, creation number 23) with one TANGENT has the
    /// resolve level 0 in the first `empty_unknown_list`, and the port gave 3 before.
    ///
    /// # Panics
    ///
    /// For a d node of the type 66 (task C.1ew), and for the panics of [`Self::resolvable_within_set`].
    pub(crate) fn offset_resolvable(
        &mut self,
        g: Id<GNode>,
        with_stack: bool,
    ) -> (i32, Vec<Id<crate::system::nodes::Bond>>) {
        if self.g_status(g) == 2 {
            return (0, Vec::new());
        }
        if self.g_nodes[g].fixed.0 <= super::nodes::FixedState::FROZEN.0 {
            let code = if self.n_constraints(g, true) <= 0 { 4 } else { 0 };
            return (code, Vec::new());
        }
        let mut u = self.resolving_util(g);
        if self.util_not_resolvable(&u) {
            return (0, Vec::new());
        }
        let (mut tree, mut other) = (false, false);
        let mut within_set = false;
        let mut partner = None;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind;
            if self.d_status(d) == 2 || self.d_angle(d) || matches!(kind.0, 15 | 24 | 46) {
                return (0, Vec::new());
            }
            assert!(
                kind.0 != 66,
                "DCM2_offset_g_node_data::resolvable (0x769760) of a d node of the type 66 has no port (task C.1ew)"
            );
            if crate::measure::residual::effective_type(kind) != crate::model::kinds::ConstraintKind::DISTANCE {
                return (0, Vec::new());
            }
            if self.d_nodes[d].flags & 4 != 0 {
                if tree {
                    return (0, Vec::new());
                }
                tree = true;
            } else {
                // v9: the g node of the pair bond (h +64, its list +8, the owner +24).
                partner = Some(self.other_node(h));
                if other {
                    within_set = true;
                    break;
                }
                other = true;
            }
            if tree && other {
                within_set = true;
                break;
            }
        }
        if !within_set && let Some(partner) = partner.filter(|_| self.offset_curve_has_limits(g)) {
            // The end of the walk with one other bond and the limits of slot 66 (the decompiled lines 121 thru 144):
            // a bond of the base of the tree, from the head of its list (the active count), whose d node has the
            // effective type 0 and whose partner has the base of the tree of `partner`, gives 4. Else the result is
            // `resolvable_within_set`.
            let base = self.offset_root(g);
            let partner_base = self.offset_root(partner);
            let found = self.active_bonds(base).into_iter().any(|k| {
                let kind = self.d_nodes[self.bonds[k].d_node].kind;
                crate::measure::residual::effective_type(kind) == crate::model::kinds::ConstraintKind::DISTANCE
                    && self.offset_root(self.other_node(k)) == partner_base
            });
            within_set = !found;
        }
        if !within_set {
            return (4, u.bonds);
        }
        let bonds = u.bonds.clone();
        let code = self.resolvable_within_set(g, &mut u, with_stack);
        if code == 6 {
            // `enquire_bonds` (0x922e40) pushes the bonds of the util from its top.
            return (code, u.bonds.iter().rev().copied().collect());
        }
        (code, bonds)
    }

    /// The result of slot 66 (`parametric_limits`) of the geometry of the offset curve `g`: `true` if the curve has
    /// parameter limits. The offset curve asks the base of its tree: an ellipse has none (0x43c250), a spline has them
    /// unless it is periodic, and a conic has them (0 and 1). O(1).
    ///
    /// # Panics
    ///
    /// For the base type 4 (a parametric curve of the application): the limits of slot 66 with its extensions are
    /// not measured here (task C.1ow).
    fn offset_curve_has_limits(&self, g: Id<GNode>) -> bool {
        let base = self.offset_root(g);
        match self.geometry(base).kind {
            GeometryKind::ELLIPSE => false,
            GeometryKind::SPLINE => !self.spline(base).periodic,
            GeometryKind::CONIC => true,
            kind => panic!(
                "slot 66 of an offset curve with the base type {} in DCM2_offset_g_node_data::resolvable (0x769760) \
                 comes with task C.1ow",
                kind.0
            ),
        }
    }

    /// The offset nodes of the tree of `node`, in the sequence of `gather_offset_tree(stack, true, true)` (0x76aa90)
    /// and its stack: the walk pushes the subtree of each offset of the list +192 from its head, then the node, and
    /// `update_cache_for_tree` pops the node first and skips it. The list puts a new offset at its head (the
    /// constructor `DCM2_node`, 0x730330), thus the pops give a pre-order walk with the offsets of each node in the
    /// sequence of their adds. The copies (+200) are not in the port. O(n) in the tree.
    #[must_use]
    pub fn offset_tree(&self, node: Id<GNode>) -> Vec<Id<GNode>> {
        let mut tree = Vec::new();
        let mut stack: Vec<Id<GNode>> = self.g_nodes[node].offsets.iter().rev().copied().collect();
        while let Some(g) = stack.pop() {
            tree.push(g);
            stack.extend(self.g_nodes[g].offsets.iter().rev().copied());
        }
        tree
    }

    /// The offset nodes and the copy nodes of the tree of `node`, in the sequence of the pops of
    /// `gather_offset_tree(stack, true, true)` (0x76aa90): the walk pushes the subtree of each offset of the list +192
    /// from its head, then the subtree of each copy of the list +200 from its head, then the node. The node pops first
    /// and is not in the result. Thus the copies of a node come before its offsets, each list in the sequence of its
    /// adds. O(n) in the tree.
    #[must_use]
    pub fn offset_and_copy_tree(&self, node: Id<GNode>) -> Vec<Id<GNode>> {
        fn push<F: Application>(s: &System<F>, n: Id<GNode>, out: &mut Vec<Id<GNode>>) {
            for &o in s.g_nodes[n].offsets.iter().rev() {
                push(s, o, out);
            }
            for &c in s.g_nodes[n].copies.iter().rev() {
                push(s, c, out);
            }
            out.push(n);
        }
        let mut pushes = Vec::new();
        push(self, node, &mut pushes);
        pushes.pop();
        pushes.reverse();
        pushes
    }

    /// `DCM2_g_node::update_cache_for_tree(all, true, true, opts)` (0x5e3fd0), the end of `update_cache` (0x5e41e0) for a
    /// node with offsets or copies: slot 175 (`update_cached_value(all)`) of the geometry of each node of
    /// [`Self::offset_and_copy_tree`]. With `all` and the bit 2 of `opts`, each node also gets the update of its
    /// resolving bias. The cache optimiser does not see these reads. O(n) in the tree.
    pub(crate) fn update_offset_tree_cache(&mut self, node: Id<GNode>, all: bool, opts: u32) {
        for g in self.offset_and_copy_tree(node) {
            self.read_geometry(g, all);
            if all && opts & 2 == 2 {
                self.update_resolving_bias(g);
            }
        }
    }

    /// The case 19 of `DCM2_gm_box(geometry, box, true)` (0x5bf330): five points of the offset curve `g`. O(1).
    ///
    /// Slot 66 (`DCM2_offset_curve::parametric_limits`, 0x5d7e90) gives the limits of the base ellipse with no extension
    /// (0x43c250): hi = 2π and lo = 0. Slot 67 (0x76f230) and the two parameter maps of `DCM2_geometry` (0x2745a0,
    /// 0x2745b0) change nothing. The step is (hi − lo)·0.25, and the loop starts at lo and adds the step after each
    /// point. Each point is slot 61 with `true` and the side 2 ([`crate::construct::geometry::BondGeometry::offset_evaluator`]).
    pub(crate) fn box_offset(&self, g: Id<GNode>, b: &mut super::prepare::Box2) {
        let (curve, ctx) = (self.bond_geometry(g), self.bond_globals().view);
        let (hi, lo) = (core::f64::consts::TAU, 0.0);
        let step = (hi - lo) * 0.25;
        let mut t = lo;
        for _ in 0..5 {
            b.add(curve.offset_evaluator(&ctx, t, true, false).point);
            t += step;
        }
    }

    /// The cases 18, 20, and 21 of `DCM2_gm_box` (0x5bf330) for an offset of a parametric curve, a conic, or a spline:
    /// five points of the curve. O(p²) in the degree of a spline base, and one callback for each point of a parametric
    /// base.
    ///
    /// Slot 66 gives the limits (hi, lo) of the base with its extensions off
    /// ([`crate::construct::geometry::BondGeometry::spline_limits`]), and the offset curve has no extension. Slot 67
    /// (`loop_gnode_exterior_parametric_limits`, 0x76f230) acts only for the type 4, and the slots 225 and 226 of an
    /// offset curve are the base functions (0x2745a0 and 0x2745b0), which give their argument. With d = (hi − lo)/4, the
    /// box gets Q of slot 61 (Q only, `true`, the side 2) at lo, lo + d, and so on, five times.
    pub(crate) fn box_offset_curve(&self, g: Id<GNode>, b: &mut super::prepare::Box2) {
        let (curve, ctx) = (self.bond_geometry(g), self.bond_globals().view);
        let limits = curve.spline_limits();
        let step = (limits.hi - limits.lo) * 0.25;
        let mut t = limits.lo;
        for _ in 0..5 {
            b.add(
                curve
                    .offset_curve_evaluator(&ctx, t, true, crate::construct::spline_root::PN_DEFAULT, false)
                    .point,
            );
            t += step;
        }
    }

    /// `DCM2_g_node::has_zero_transform()` (slot 206, 0x5ee5d0): `true` for a geometry whose transform of the present
    /// state is the identity with no offset (`am_i_offset_identity(E, Lg)`). A node that is not a geometry gives
    /// `false`. O(1).
    #[must_use]
    pub fn has_zero_transform(&self, g: Id<GNode>) -> bool {
        let geometry = self.geometry(g);
        if geometry.is_not_geometry() {
            return false;
        }
        let r = &self.globals.resolutions;
        let t = geometry.slots.read(self.globals.apply_state, r.angular, r.relative);
        t.am_i_offset_identity(r.relative, self.globals.linear_accuracy)
    }

    /// `DCM2_g_node::transformed_during_compute()` (0x5ee0e0): `true` if the node, or a node that it moves with,
    /// has a transform. A node with a transform (slot 206 false) gives `true`. Else the walk of 0x5ee350 follows the
    /// part children: one of them with a transform gives `true`. Each node takes part in the walk one time (the flag of
    /// the walk). O(n) in the part children.
    ///
    /// # Panics
    ///
    /// For a bond of the types 15 and 24 of which the node is the dependent geometry: the walk of 0x5ee350 follows it
    /// (task C.1ew).
    #[must_use]
    pub fn transformed_during_compute(&self, g: Id<GNode>) -> bool {
        let mut seen = std::collections::HashSet::new();
        self.transformed_walk(g, &mut seen)
    }

    /// One node of the walk of [`Self::transformed_during_compute`].
    fn transformed_walk(&self, g: Id<GNode>, seen: &mut std::collections::HashSet<Id<GNode>>) -> bool {
        if !seen.insert(g) {
            return false;
        }
        if !self.has_zero_transform(g) {
            return true;
        }
        for h in crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            assert!(
                !matches!(kind, 15 | 24),
                "transformed_during_compute (0x5ee350) of a node with a d node of the type {kind} has no port (task \
                 C.1ew)"
            );
        }
        let children = self.g_nodes[g].part_children.clone();
        children.into_iter().any(|child| self.transformed_walk(child, seen))
    }

    /// The offset part of `DCM2_g_node_data::apply_transform` (0x5deb90) for the node `node` that sends its own
    /// transform: the walk `gather_offset_tree(node, stack, true, false)` gives the node and its offset tree. If the tree
    /// has more than one node, the flag `moved` is [`Self::transformed_during_compute`] of `node`. Each offset of the
    /// tree for which slot 55 is false and that has the application frustum gets `DCM2_gm_apply_transform(g, moved,
    /// false)` (0x5c1e40), which calls slot 126 of the offset curve ([`Self::output_offset_data`]). O(n) in the tree.
    pub(crate) fn output_offset_tree(&self, node: Id<GNode>) {
        let tree = self.offset_tree(node);
        if tree.is_empty() {
            return;
        }
        let moved = self.transformed_during_compute(node);
        for g in tree {
            if !self.geometry(g).internal {
                self.output_offset_data(g, moved);
            }
        }
    }

    /// Slot 126 of an offset curve: `DCM2_orig_offset_curve::output_offset_data(moved, false)` (0x5d7bb0). O(1).
    ///
    /// The flags start at 4 if `moved` is set. v is the offset 1 of the transform of the present state of the offset
    /// curve. A parent that is an offset curve (the parent +400 is not the base +392) gives the flag 4 if the offset 1
    /// of its own transform is not 0 to Lg (`am_i_zero_offset_1`), and v becomes v minus that offset 1. Then if |v| ≥
    /// ε₁₀ (the manager globals +104), the flag 2 goes in. With a flag, slot 232 sends the data
    /// ([`Self::output_offset_specific`]).
    pub(crate) fn output_offset_data(&self, g: Id<GNode>, moved: bool) {
        let mut flags = if moved { 4 } else { 0 };
        let r = &self.globals.resolutions;
        let state = self.globals.apply_state;
        let offset = self.offset_geometry(g);
        let mut v = self.geometry(g).slots.read(state, r.angular, r.relative).offset_1;
        if offset.parent != offset.base {
            let t = self.geometries[offset.parent].slots.read(state, r.angular, r.relative);
            if !t.am_i_zero_offset_1(self.globals.linear_accuracy) {
                flags = 4;
            }
            v -= t.offset_1;
        }
        if crate::branch::jbe(r.relative, v.abs()) {
            flags |= 2;
        } else if flags == 0 {
            return;
        }
        self.output_offset_specific(g, flags);
    }

    /// The distance of the parent geometry of the offset curve `g` with slot 129: the distance of an offset parent
    /// (with `transformed`), or 0.0 (0x5d6d30). O(1).
    fn parent_offset_distance(&self, g: Id<GNode>, transformed: bool) -> f64 {
        self.g_nodes[g]
            .offset_parent
            .filter(|&parent| self.geometry(parent).offset.is_some())
            .map_or(0.0, |parent| self.offset_distance(parent, transformed))
    }

    /// Slot 232 of an offset ellipse: `DCM2_offset_ellipse::output_specific(flags, false)` (0x5d9680): the callback
    /// `update_offset_data`. An internal geometry sends nothing. O(1).
    ///
    /// d₀ is the distance of the offset less the distance of the parent (slot 129 with `true`) in the apply state 0
    /// (`DCM2_apply_transforms(0, g2, true)`, which gives the distances +416 with no transform), and d the same in the
    /// present state. With −L (the manager globals +88),
    /// the flag 1 goes in if the sign changes: −L > d₀ and d ≥ −L, or d₀ ≥ −L and −L > d (each compare with its
    /// branch of the original, thus a NaN gives no flag). The side is `OUTSIDE` (3) if −L ≤ d (`setbe`, thus also for a
    /// NaN), else `INSIDE` (2). The callback gets |d|.
    pub(crate) fn output_offset_specific(&self, g: Id<GNode>, flags: i32) {
        if self.geometry(g).internal {
            return;
        }
        let d0 = self.offset_distance(g, false) - self.parent_offset_distance(g, false);
        let d = self.offset_distance(g, true) - self.parent_offset_distance(g, true);
        let l = -self.globals.resolutions.linear;
        let mut n = flags;
        let flip = (!crate::branch::jbe(l, d0) && !crate::branch::jb(d, l))
            || (!crate::branch::jb(d0, l) && !crate::branch::jbe(l, d));
        if flip {
            n |= 1;
        }
        let side = ffi::DCM_offset_side(i32::from(crate::branch::jbe(l, d)) + 2);
        let parent = self.offset_geometry(g).parent;
        let (ag, parent_ag) = (self.geometry(g).app, self.geometries[parent].app);
        self.app.update_offset_data(ag, parent_ag, side, d.abs(), n);
    }

    /// `DCM2_offset_g_node_data::store_offset_distance()` (0x769b40), slot 205 of an offset node: unless slot 55 is
    /// true (an internal geometry), the distance +416 gets slot 129 with `true` (`set_foffset_distance`, 0x5d6cd0, slot
    /// 216). Each other node does nothing. O(1).
    pub(crate) fn store_offset_distance(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].offset_parent.is_none() || self.geometry(g).internal {
            return;
        }
        let d = self.offset_distance(g, true);
        if let Some(offset) = self.geometry_mut(g).offset.as_mut() {
            offset.distance = d;
        }
    }

    /// Slot 129 of an offset curve: `DCM2_orig_offset_curve::offset_distance(transformed)` (0x5d7940). The manager
    /// globals byte +146 is 0, thus the value is +416. With `transformed` and an apply-transforms state that is not 0,
    /// `apply_tr_offset_1_to` (0x5b86d0) adds the offset 1 of the selected transform if it is not 0.0. O(1).
    #[must_use]
    pub fn offset_distance(&self, g: Id<GNode>, transformed: bool) -> f64 {
        let distance = self.offset_geometry(g).distance;
        if transformed {
            self.transformed_radius(g, distance)
        } else {
            distance
        }
    }

    /// Slot 129 (`offset_distance(true)`) of the geometry of the node `g`: [`Self::offset_distance`] of an offset
    /// curve, or 0.0 for each other geometry (`DCM2_geometry::offset_distance`, 0x5d6d30). O(1).
    #[must_use]
    pub fn slot_offset_distance(&self, g: Id<GNode>) -> f64 {
        if self.geometry(g).offset.is_some() {
            self.offset_distance(g, true)
        } else {
            0.0
        }
    }

    /// `DCM2_g_node::offset_root_num_wrt(other)` (0x76a4c0): the root of `g` with respect to `other` in one offset
    /// tree, 2 if slot 129 of `other` is more than slot 129 of `g` (`comisd` with `seta`, thus a NaN gives 1), else 1.
    /// O(1).
    #[must_use]
    pub fn offset_root_num_wrt(&self, g: Id<GNode>, other: Id<GNode>) -> i32 {
        let own = self.slot_offset_distance(g);
        i32::from(self.slot_offset_distance(other) > own) + 1
    }

    /// `DCM2_d_node::measure_offset_dimension(&m)` (0x409e80): the measured value of a d node between two nodes of one
    /// offset tree (the bit 2 of d +296). The result is `true` and m. O(1).
    ///
    /// With g1 and g2 the nodes of the first bond (+120) and of its pair: m = |d2 − d1|, with d1 and d2 slot 129
    /// (`true`) of the two geometries, read in this order. m becomes −m if the root 1 of the dimension data (slot 40)
    /// is not `offset_root_num_wrt(g2, g1)`. Then m becomes −m again if `DCM2_dm_factorisable_chirality(g1, g2)`
    /// (0x38d890) is `false` (two points) and the data has the bit 0 of the byte +122
    /// ([`NEGATE_POINT_DISTANCE`](crate::model::dimension::flags::NEGATE_POINT_DISTANCE)).
    #[must_use]
    pub fn measure_offset_dimension(&self, d: Id<super::nodes::DNode>) -> (bool, f64) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let d1 = self.slot_offset_distance(g1);
        let d2 = self.slot_offset_distance(g2);
        let mut m = (d2 - d1).abs();
        let data = &self.d_nodes[d].data;
        if data.root(1) != self.offset_root_num_wrt(g2, g1) {
            m = -m;
        }
        let points = self.geometry(g1).kind == GeometryKind::POINT && self.geometry(g2).kind == GeometryKind::POINT;
        if points && data.flags & crate::model::dimension::flags::NEGATE_POINT_DISTANCE != 0 {
            m = -m;
        }
        (true, m)
    }

    /// `DCM2_idim_sys_manager::query_offset_distance(g, side, transformed)` (0x6922c0): the absolute distance of the
    /// offset curve `g` and its public side. `dimension_system::query_offset_distance` (0x3a33d0) gives `transformed` =
    /// (manager globals byte +369 != 1), and only `inform_dcm_of_pgm_change_output` of the PGM writes that byte, thus
    /// the value is `true`.
    ///
    /// The distance is slot 129 (`offset_distance(transformed)`), the side is `DCM2_get_offset_side` ([`offset_side`])
    /// of that distance, and the result is the `fabs` of the distance (`andpd` with the mask 0xb872c0). For a geometry
    /// that is not an offset curve, slot 129 gives 0.0 (0x5d6d30) and the side is −1. O(1).
    pub fn query_offset_distance(&self, g: Id<GNode>) -> (f64, ffi::DCM_offset_side) {
        let geometry = self.geometry(g);
        let distance = if geometry.offset.is_some() {
            self.offset_distance(g, true)
        } else {
            0.0
        };
        let side = offset_side(geometry.kind, self.globals.resolutions.linear, distance);
        (distance.abs(), ffi::DCM_offset_side(side))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_side_of_an_offset_ellipse_is_outside_for_a_distance_of_zero_or_more() {
        let tol = 1.0e-8;
        assert_eq!(offset_side(GeometryKind::OFFSET_ELLIPSE, tol, 0.5), 3);
        assert_eq!(offset_side(GeometryKind::OFFSET_ELLIPSE, tol, -0.5e-8), 3);
        assert_eq!(offset_side(GeometryKind::OFFSET_ELLIPSE, tol, -0.5), 2);
        assert_eq!(offset_side(GeometryKind::OFFSET_ELLIPSE, tol, f64::NAN), 3);
    }

    #[test]
    fn the_other_offsets_give_right_or_left_and_a_curve_gives_minus_one() {
        let tol = 1.0e-8;
        assert_eq!(offset_side(GeometryKind::OFFSET_SPLINE, tol, 0.5), 1);
        assert_eq!(offset_side(GeometryKind::OFFSET_CONIC, tol, -0.5), 0);
        assert_eq!(offset_side(GeometryKind::OFFSET_PARAMETRIC, tol, 0.0), 1);
        assert_eq!(offset_side(GeometryKind::ELLIPSE, tol, 0.5), -1);
    }

    #[test]
    fn the_left_and_inside_sides_negate_the_distance() {
        assert!(negated_side(0));
        assert!(!negated_side(1));
        assert!(negated_side(2));
        assert!(!negated_side(3));
    }
}
