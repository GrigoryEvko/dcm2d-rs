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
//! The port has the offset of an ellipse. The other three classes stop by name.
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
    ///
    /// # Panics
    ///
    /// For the offset of a parametric curve, a spline, or a conic: the port has only `DCM2_offset_ellipse`.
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
            GeometryKind::PARAMETRIC | GeometryKind::OFFSET_PARAMETRIC => {
                panic!("DCM2_offset_parametric (0x5d9f00), the offset of a parametric curve, has no port (task C.1ew)")
            }
            GeometryKind::SPLINE | GeometryKind::OFFSET_SPLINE => {
                panic!("DCM2_offset_spline (0x5da220), the offset of a spline, has no port (task C.1ew)")
            }
            GeometryKind::CONIC | GeometryKind::OFFSET_CONIC => {
                panic!("DCM2_offset_conic (0x5d99b0), the offset of a conic, has no port (task C.1ew)")
            }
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

    /// `DCM2_g_node::update_cache_for_tree(all, true, true, opts)` (0x5e3fd0), the end of `update_cache` (0x5e41e0) for a
    /// node with offsets: slot 175 (`update_cached_value(all)`) of the geometry of each offset of [`Self::offset_tree`].
    /// With `all` and the bit 2 of `opts`, each offset also gets the update of its resolving bias. The cache optimiser
    /// does not see these reads. O(n) in the tree.
    pub(crate) fn update_offset_tree_cache(&mut self, node: Id<GNode>, all: bool, opts: u32) {
        for g in self.offset_tree(node) {
            self.read_geometry(g, all);
            if all && opts & 2 == 2 {
                self.update_resolving_bias(g);
            }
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
