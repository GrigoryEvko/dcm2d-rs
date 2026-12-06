//! The copy of a curve: `DCM_add_copy_g` (0x39a6b0), the copy node `DCM2_copy_g_node` (0x218 bytes, vtable 0xda8150),
//! and its geometry `DCM2_copy_parametric` (0x260 bytes, constructor 0x5d3760, vtable 0xdde850).
//!
//! Only a parametric curve (4), a spline (5), a conic (6), or a node with an offset node data can have a copy. A copy
//! of a copy is not possible: slot 304 (`a_copy_g_node`) of the copy node gives `true`, and the add gives null.
//!
//! # The model of the port
//!
//! The copy node is a g node of the type 4 with [`GNode::copy_of`] (+528). Its original keeps it in
//! [`GNode::copies`] (the list +200). The geometry of the copy is a [`Geometry`] of the type 4: its
//! `DCM2_parametric` part is [`Geometry::parametric`], and the fields of the copy are [`CopyParametric`] in
//! [`Geometry::copy_parametric`]. The copy keeps no curve. A bond reads it through the bond geometry of its original
//! (refer to [`crate::construct::copy_parametric`]): each slot of `DCM2_copy_parametric` that reads a point, a
//! derivative, a value, or a direction reads the original and then applies the copy transform (slot 125). The slots
//! of the limits, the period, the discontinuities, and the accuracy give the values of the original.
//!
//! # The path of the add (measured)
//!
//! - In the record of `p4_copy`, `DCM_add_copy_g` of the point 1 and of the circle 3 gave null and made no callback.
//! - A probe on the original (not a scenario) with `gdb` on 0x68c6b0 and 0x31d970: the copy of an ellipse (type 3) and
//!   the copy of a line (type 1) went to the partition function, gave null, and made no callback.
//! - A probe on the original with a spline (type 5) and the profile of COMSOL: the add calls
//!   `copy_transform(copy, original)` one time, with the application pointers of the copy and of the original. Each
//!   solve calls it again in the cache update. A fixed spline, its copy, and a fixed point coincident with the copy
//!   gave `update_copy_transform(copy, original, M)` with M the full new transform from the original to the copy
//!   (the translation (2.259921049894873, -0.20629947401590054) after the start (2, 0)). Then `transform` of the copy
//!   came with the change only (the translation (0.25992104989487297, -0.20629947401590054)).
//! - `gdb` on the original with a fixed spline, its copy (the translation (1, 0)), and a point on the spline: the add
//!   calls `update_cached_value` (slot 175) of the copy, which reads `copy_transform`, then
//!   `initialise_coordinate_system` (0x5d3900) and `new_bound_handler` with slots 73 and 66 of the copy. Each
//!   `re_evaluate` reads the copy through `update_cache_for_tree` of the original, boxes it (`DCM2_gm_box`, slot 66 and
//!   five evaluations), makes its RESOLVING_DEPENDENCE (`process_copy_g_nodes`), and calls `output_copy_transforms`.
//!
//! The manager function (0x68c6b0) deletes the re-evaluate checker and the dynamic checker also for a null result
//! (reading).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{GNode, Geometry};
use crate::construct::copy_parametric::{CopyOriginals, CopyRef};
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::help_parameter::ParametricLimits;
use crate::model::kinds::GeometryKind;
use crate::model::list::move_to_list;
use crate::model::parametric::BoundHandler;
use crate::model::transform::Transform2d;

/// The result of `DCM_query_copy_transform` for a g node that is not a copy: the base slot 125 gives 0.
const NO_COPY_TRANSFORM: i32 = 128;

/// The result of `DCM_query_copy_transform` for a copy with a transform of the application that is not rigid: slot
/// 125 gives 1, and the partition function writes no matrix.
const NOT_RIGID_COPY_TRANSFORM: i32 = 64;

/// The key of option 10000 (`CACHEING`): the point, the line, and the circle keep a cached value.
const CACHEING: i32 = 10_000;

/// The fields of a `DCM2_copy_parametric` after its `DCM2_parametric` part (+504 thru +600).
///
/// The pointer +504 to the geometry of the original is the geometry of [`GNode::copy_of`] of the copy node: the
/// constructor of the node writes the two together (slot 120, `set_copy_g_data`, 0x5d2180).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CopyParametric {
    /// The transform from the original to the copy that the application gives (+512): `copy_transform` through
    /// `DCM2_transform_2d::set_transform` (0xb17670)
    pub transform: Transform2d,
    /// The position of the frame of the copy (+568): slot 169 of the original with `false`, moved by
    /// [`Self::transform`]
    pub position: Vec2,
    /// The direction of the frame of the copy (+584): slot 172 of the original with `(false, true)`, turned by
    /// [`Self::transform`]
    pub direction: Vec2,
    /// The byte +600: `set_transform` found that the matrix of the application is not a rotation and a translation.
    /// Then slot 125 gives [`Self::transform`] with the result 1
    pub not_rigid: bool,
}

impl Default for CopyParametric {
    /// The constructor `DCM2_copy_parametric(void*, g2, manager)` (0x5d3760): the identity transform, the position
    /// (0, 0), the direction (1, 0), and the byte +600 clear.
    fn default() -> Self {
        Self {
            transform: Transform2d::IDENTITY,
            position: Vec2::ZERO,
            direction: Vec2::new(1.0, 0.0),
            not_rigid: false,
        }
    }
}

impl<F: Application> CopyOriginals for System<F> {
    fn original_geometry(&self, g: Id<GNode>) -> BondGeometry<'_> {
        self.bond_geometry(g)
    }
}

impl<F: Application> System<F> {
    /// `DCM_add_copy_g(ds, ap, g)` (0x39a6b0): a copy of the geometry `g`. The manager function
    /// `DCM2_idim_sys_manager::add_copy_g` (0x68c6b0) calls the partition function
    /// `DCM2_idimension_system::add_copy_g` (0x31d970) of the partition of `g` (slot 28), then deletes the two checkers,
    /// also for a null result.
    ///
    /// Slot 6 (`allowed_to_add_g`) and slot 29 (`new_g_node`) of the manager are the base functions. A null `g` is not
    /// possible in the port. O(n) in the nodes of the partition, for the reset.
    ///
    /// # Panics
    ///
    /// For the panics of the cache update of the copy (`update_copy_cache`).
    pub fn add_copy_g(&mut self, ap: AppPtr, g: Id<GNode>) -> Option<Id<GNode>> {
        let node = self.add_copy_g_to_partition(ap, g);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        node
    }

    /// The partition function `DCM2_idimension_system::add_copy_g(ap, g)` (0x31d970). O(n) in the nodes of the
    /// partition, for the reset.
    ///
    /// 1. A copy node `g` (slot 304, `a_copy_g_node`) gives null. A node with no offset node data (slot 12 of the node
    ///    data, `offset_node`) gives null unless its type is 4, 5, or 6. Then there is no reset and no callback.
    /// 2. The g node constructor (0x5e4ee0) with the type 4 and the flag a9 makes a `DCM2_copy_parametric` (0x5d3760)
    ///    in `make_geometry_data` (0x5e4750), which also writes the creation number. The node goes into the unknown
    ///    list (+56) of the partition.
    /// 3. The node gets the vtable of `DCM2_copy_g_node` and the original at +528. Slot 120 of the geometry
    ///    (`set_copy_g_data`) writes the geometry of the original at +504, and `DCM2_g_node::add_copy` (0x31d820)
    ///    puts the copy into the list +200 of the original.
    /// 4. Slot 175 of the geometry (`update_cached_value(true)`): [`Self::update_copy_cache`].
    /// 5. Slot 320 (`cache_geometry_position`) of the copy has no effect with no positions cache (manager globals
    ///    +352 is null).
    /// 6. `reset(0, 0, 1, 0)`, then slot 154 (`add_application_g_node`) of the copy with the original and of the
    ///    original with the copy.
    fn add_copy_g_to_partition(&mut self, ap: AppPtr, g: Id<GNode>) -> Option<Id<GNode>> {
        self.assert_no_positions_cache("slot 320 (cache_geometry_position) of add_copy_g");
        if self.g_nodes[g].copy_of.is_some() {
            return None;
        }
        let kind = self.geometry(g).kind;
        let curve = matches!(
            kind,
            GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
        );
        if self.g_nodes[g].offset_parent.is_none() && !curve {
            return None;
        }
        let p = self.partition_of(g);
        let caching = self.globals.options.flag(CACHEING);
        let relative = self.globals.resolutions.relative;
        let mut geometry = Geometry::new(GeometryKind::PARAMETRIC, ap, caching);
        geometry.parametric = Some(Box::new(super::parametric::ParametricGeometry::new(relative)));
        geometry.copy_parametric = Some(Box::default());
        let bonds = self.bond_lists.insert(crate::model::list::NodeList::new());
        let copy = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, copy, Some(unknown), None);
        self.set_creation_number(copy);
        self.g_nodes[copy].copy_of = Some(g);
        self.g_nodes[g].copies.push(copy);
        self.update_copy_cache(copy, true);
        self.reset(p, true);
        self.add_application_g_node(copy, g);
        self.add_application_g_node(g, copy);
        Some(copy)
    }

    /// The copy data of the geometry of `g`.
    ///
    /// # Panics
    ///
    /// If `g` is not a copy node.
    #[must_use]
    pub fn copy_data(&self, g: Id<GNode>) -> &CopyParametric {
        self.geometry(g)
            .copy_parametric
            .as_deref()
            .expect("the geometry of a copy node is a DCM2_copy_parametric")
    }

    /// The copy data of the geometry of `g`, to change it.
    ///
    /// # Panics
    ///
    /// If `g` is not a copy node.
    fn copy_data_mut(&mut self, g: Id<GNode>) -> &mut CopyParametric {
        self.geometry_mut(g)
            .copy_parametric
            .as_deref_mut()
            .expect("the geometry of a copy node is a DCM2_copy_parametric")
    }

    /// The original of the copy node `g` (+528, slot 302 `copy_parent`).
    ///
    /// # Panics
    ///
    /// If `g` is not a copy node.
    #[must_use]
    pub fn copy_original(&self, g: Id<GNode>) -> Id<GNode> {
        self.g_nodes[g].copy_of.expect("a copy node has its original (+528)")
    }

    /// The copy reference of the bond geometry of the copy node `g`, or `None` for a node that is not a copy. O(1).
    pub(crate) fn copy_ref(&self, g: Id<GNode>) -> Option<CopyRef<'_>> {
        let data = self.geometry(g).copy_parametric.as_deref()?;
        Some(CopyRef {
            data,
            original: self.copy_original(g),
            source: self,
            linear: self.globals.resolutions.linear,
        })
    }

    /// Slot 175, `DCM2_copy_parametric::update_cached_value(all)` (0x5d39e0), of the copy node `g`. O(1), plus the reads
    /// of the original.
    ///
    /// An internal copy (no frustum bit) only gets `initialise_coordinate_system` (0x5d3900). Else:
    ///
    /// 1. `DCM2_frustum_wrapper::copy_transform` (0x55ff90) with the application pointers of the copy and of the
    ///    original (`copy_parent`, slot 122) calls `copy_transform`.
    /// 2. The byte +600 becomes 0, and `set_transform(M, A, E)` (0xb17670) writes the transform +512. A matrix that is
    ///    not a rotation and a translation to A sets the byte +600 again.
    /// 3. `initialise_coordinate_system` ([`BondGeometry::copy_frame`]) writes the position +568 and the direction
    ///    +584.
    /// 4. Slot 200 (`update_bounds`): [`Self::copy_update_bounds`].
    ///
    /// The argument `all` has no effect.
    ///
    /// # Panics
    ///
    /// For the panics of the reads of the original, and for an original with discontinuities
    /// ([`Self::copy_update_bounds`]).
    pub(crate) fn update_copy_cache(&mut self, g: Id<GNode>, all: bool) {
        let _ = all;
        let geometry = self.geometry(g);
        if !geometry.internal {
            let ag = geometry.app;
            let original = self.copy_original(g);
            let original_ag = self.geometry(original).app;
            let m = self.app.copy_transform(ag, original_ag);
            let (angular, relative) = (self.globals.resolutions.angular, self.globals.resolutions.relative);
            let data = self.copy_data_mut(g);
            data.not_rigid = !data
                .transform
                .set_transform(Some(&m), angular, relative, None, None, None);
        }
        self.initialise_copy_frame(g);
        if !self.geometry(g).internal {
            self.copy_update_bounds(g);
        }
    }

    /// `DCM2_copy_parametric::initialise_coordinate_system` (0x5d3900) of the copy node `g`: the position +568 and
    /// the direction +584 of [`BondGeometry::copy_frame`]. O(1), plus the reads of the original.
    fn initialise_copy_frame(&mut self, g: Id<GNode>) {
        let transform = self.copy_data(g).transform;
        let ctx = self.bond_globals().view;
        let (position, direction) = self.bond_geometry(g).copy_frame(&ctx, &transform);
        let data = self.copy_data_mut(g);
        data.position = position;
        data.direction = direction;
    }

    /// Slot 66 (`parametric_limits`) and slot 73 (`parametric_n_discons`) of the original of the copy node `g`, as
    /// `DCM2_copy_parametric::parametric_limits` (0x5d2150) and `parametric_n_discons` (0x5d2440) give them. O(1).
    ///
    /// A spline and a conic (0x307ae0) have no discontinuity, and a parametric curve gives the count of its map.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::curve_limits`], and for a conic (its limits are 1 and 0 in the port with no
    /// extension, but the copy of a conic comes with task C.1kj).
    #[must_use]
    pub fn copy_curve_limits(&self, g: Id<GNode>) -> (ParametricLimits, usize) {
        let original = self.copy_original(g);
        let geometry = self.geometry(original);
        assert!(
            geometry.kind != GeometryKind::CONIC,
            "the limits of the copy of a conic (DCM2_copy_parametric::parametric_limits, 0x5d2150) come with task C.1kj"
        );
        let n = geometry.parametric.as_deref().map_or(0, |c| c.n_discons());
        (self.curve_limits(original), n)
    }

    /// Slot 200 of the copy node `g`: `DCM2_parametric::update_bounds` (0x772670) of the `DCM2_parametric` part of the
    /// copy, with slots 66 and 73 of the copy, which give the values of the original ([`Self::copy_curve_limits`]).
    /// O(1).
    ///
    /// The handlers +456 and +464 stay if `BH_same_topology` is true: a `DCM2_para_limits` for a curve with limits
    /// and no discontinuity, a `DCM2_period_limits` for a curve with no limits and no discontinuity. Else
    /// `new_bound_handler` (0x772110) makes new ones. Then `BH_limits` writes the two limits of slot 66 into +408 and
    /// +416, and slot 196 resets the cache.
    ///
    /// # Panics
    ///
    /// For an original with discontinuities: the `DCM2_gen_bound_handler` of a copy comes with task C.1kj.
    pub(crate) fn copy_update_bounds(&mut self, g: Id<GNode>) {
        let (limits, n) = self.copy_curve_limits(g);
        assert!(
            n == 0,
            "the DCM2_gen_bound_handler of the copy of a curve with discontinuities (DCM2_parametric::update_bounds, \
             0x772670) comes with task C.1kj"
        );
        let handler = if limits.limited {
            BoundHandler::Limits
        } else {
            BoundHandler::Period
        };
        let curve = self.parametric_curve_mut(g);
        curve.handler = Some(handler);
        curve.stored.hi = limits.hi;
        curve.stored.lo = limits.lo;
        curve.cache.get_mut().reset();
    }

    /// `DCM2_idimension_system::process_copy_g_nodes(unknown_list)` (0x632ad0), step 23 of the pre-process of the
    /// partition `p`. O(n) in the nodes of the list and of the member lists.
    ///
    /// For each node of the list from the head: a node that is not a copy (slot 304) runs the function on its member
    /// list (slot 26), if it has one. A copy node gets:
    ///
    /// 1. `make_constraint(RESOLVING_DEPENDENCE, original, system dimension list +144, null, null, NOT_SPECIFIED, false,
    ///    true)` (0x5f12d0), which is `make_constraint` (0x5f0ff0) with the prune of a new identity: the d node of the
    ///    type 66 between the copy and its original (slot 302).
    /// 2. If slot 125 of the geometry (`copy_transform(T, true)`) gives 1, slot 29 (`set_status(2, false)`).
    /// 3. If `rigid_copy_geometry` (0x608940) is true and slot 307 (`make_copy_base_rigid`) is false, slot 29 with the
    ///    status 2 of the copy and of its copy base (slot 303).
    ///
    /// # Panics
    ///
    /// For a fixed or frozen copy and a copy in a set (`make_copy_base_rigid`, 0x31dd10, comes with task C.1kj), and
    /// for the panics of the reads of the original.
    pub(crate) fn process_copy_g_nodes(&mut self, p: Id<super::Partition>) {
        let unknown = self.partitions[p].unknown;
        self.process_copy_g_nodes_of(p, unknown);
    }

    /// [`Self::process_copy_g_nodes`] on the list `list`.
    fn process_copy_g_nodes_of(&mut self, p: Id<super::Partition>, list: Id<crate::model::list::NodeList<GNode>>) {
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            let Some(original) = self.g_nodes[g].copy_of else {
                if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|set| set.members) {
                    self.process_copy_g_nodes_of(p, members);
                }
                continue;
            };
            let dimensions = self.partitions[p].system_dimensions;
            let _ = self.make_constraint(
                g,
                original,
                crate::model::kinds::ConstraintKind::RESOLVING_DEPENDENCE,
                dimensions,
            );
            let ctx = self.bond_globals().view;
            if self.bond_geometry(g).copy_transform(&ctx, true).0 == 1 {
                self.set_g_status(g, 2);
            }
            let rigid_copy_geometry = self.g_nodes[g].fixed.0 <= 1 || self.my_set(g).is_some();
            assert!(
                !rigid_copy_geometry,
                "DCM2_copy_g_node::make_copy_base_rigid (0x31dd10) of a fixed copy or a copy in a set comes with task \
                 C.1kj"
            );
        }
    }

    /// `DCM_query_copy_transform(ds, g, mat)` (0x39a9e0): the C++ method (0x3a35f0), the manager (0x692310), and the
    /// partition function `DCM2_idimension_system::query_copy_transform` (0x31d620). Return the result and the
    /// transform that the function writes into `mat`. O(1), plus the reads of the original.
    ///
    /// The partition function asks slot 125 of the geometry (`copy_transform(T, true)`) for the transform from the
    /// original to the copy. The base `DCM2_geometry::copy_transform` (0x5d3ce0) gives 0, and the result 0 gives 128
    /// with no write. The slot result 1 (a transform of the application that is not rigid) gives 64 with no write. The
    /// result 2 gives the flags of `DCM2_transform_2d::output(m, L, A, E, Lg)` (0xb16d80) with no value pointer, and
    /// the matrix.
    ///
    /// The manager reads the partition of `g` with no null test, thus the C function stops the process for a null g
    /// node. The partition function gives 128 for a null g node, but no path gets there.
    ///
    /// # Panics
    ///
    /// For the panics of the reads of the original.
    #[must_use]
    pub fn query_copy_transform(&self, g: Id<GNode>) -> (i32, Option<[[f64; 3]; 3]>) {
        if self.geometry(g).copy_parametric.is_none() {
            return (NO_COPY_TRANSFORM, None);
        }
        let ctx = self.bond_globals().view;
        let (result, t) = self.bond_geometry(g).copy_transform(&ctx, true);
        if result == 1 {
            return (NOT_RIGID_COPY_TRANSFORM, None);
        }
        let tol_r = self.globals.resolutions.relative;
        let (flags, _) = t.output_values(tol_r, self.globals.linear_accuracy, [false; 4]);
        let (matrix, ..) = t.output(tol_r, self.globals.linear_accuracy);
        (flags, Some(matrix))
    }

    /// `DCM2_g_node_list::output_copy_transforms` (0x9b30c0) for one node: slot 305 (`output_copy_transform`) of
    /// the copy node `g`, `DCM2_copy_g_node::output_copy_transform` (0x31d350). The base slot of each other node does
    /// nothing. O(1), plus the reads of the original.
    ///
    /// Slot 55 (`system_node(false)`) of a copy node is false. With the application frustum bit (+32 bit 0), slot 124
    /// of the geometry (`DCM2_copy_parametric::output_copy_transform(false)`, 0x5d3370) runs, and with the program
    /// frustum bit (bit 1) it runs with `true`. The port has no program frustum.
    ///
    /// `output_copy_transform(b)`: T is slot 125 (`copy_transform(T, true)`), and I is the inverse of the transform
    /// +512 with the tolerance E (`set_inverse`). I becomes T ∘ I (`DCM2_transform_2d::apply(I, A, E, false)` of T,
    /// with I first): the change of the copy from the transform of the application. If that change is not the identity
    /// to E and Lg (`am_i_identity`), `update_copy_transform(copy, original, T)` goes to the application with the full
    /// transform T.
    ///
    /// # Panics
    ///
    /// For the panics of the reads of the original.
    pub(crate) fn output_copy_transform(&self, g: Id<GNode>) {
        let geometry = self.geometry(g);
        if geometry.copy_parametric.is_none() || geometry.internal {
            return;
        }
        let ctx = self.bond_globals().view;
        let (_, t) = self.bond_geometry(g).copy_transform(&ctx, true);
        let data = self.copy_data(g);
        let (angular, relative) = (self.globals.resolutions.angular, self.globals.resolutions.relative);
        let mut change = Transform2d::IDENTITY;
        let _ = change.set_inverse(&data.transform, relative);
        t.compose_onto(&mut change, angular, relative, false);
        if !change.am_i_identity(relative, self.globals.linear_accuracy) {
            let original = self.geometry(self.copy_original(g)).app;
            let (matrix, ..) = t.output(relative, self.globals.linear_accuracy);
            self.app.update_copy_transform(geometry.app, original, &matrix);
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    use super::GNode;
    use crate::construct::parametric::POINT_ONLY;
    use crate::construct::spline_root::PN_DEFAULT;
    use crate::model::kinds::GeometryKind;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the point 1, the line 2, the circle 3, and the ellipse 4.
    fn system() -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(3, Shape::Circle([5.0, 5.0], 1.0));
        s.app.shapes.insert(4, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0));
        s
    }

    #[test]
    fn a_copy_of_a_point_a_line_a_circle_or_an_ellipse_is_null_with_no_callback() {
        let mut s = system();
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let _ = s.app.take_log();
        let nodes = s.g_nodes.iter().count();
        for (i, &node) in g.iter().enumerate() {
            assert_eq!(s.add_copy_g(AppPtr::from_addr(10 + i), node), None);
        }
        assert!(s.app.take_log().is_empty(), "no callback");
        assert_eq!(s.g_nodes.iter().count(), nodes, "no new g node");
    }

    /// The spline 8 of the api seed 2127 (degree 2, the knots 0, 0, 0, 0.5, 1, 1, 1) and its copy 7 with the
    /// translation (1, 0) of the application.
    fn spline_and_copy(
        matrix: [[f64; 3]; 3],
    ) -> (
        System<TestApp>,
        crate::model::arena::Id<GNode>,
        crate::model::arena::Id<GNode>,
    ) {
        let mut s = system();
        s.app.copy_transforms.insert(7, matrix);
        let knots = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
        let vectors = [[95.0, -22.0], [96.0, -20.0], [98.0, -20.0], [99.0, -22.0]];
        let data = crate::system::spline::SplineInput {
            mask: 0x5c7,
            given: crate::system::spline::bits::KNOT_VECTOR | crate::system::spline::bits::CP_VECTORS,
            rigidity: 3,
            degree: 2,
            cp_n: 4,
            knots: &knots,
            cp_vectors: &vectors,
            ..Default::default()
        };
        let spline = s.add_spline_g(AppPtr::from_addr(8), &data).node.expect("a spline");
        let _ = s.app.take_log();
        let copy = s.add_copy_g(AppPtr::from_addr(7), spline).expect("a copy of a spline");
        (s, spline, copy)
    }

    const SHIFT: [[f64; 3]; 3] = [[1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    #[test]
    fn the_add_reads_the_copy_transform_and_the_frame_of_the_original() {
        let (s, spline, copy) = spline_and_copy(SHIFT);
        assert_eq!(s.app.take_log(), ["copy_transform(7, 8)"]);
        assert_eq!(s.g_nodes[copy].copy_of, Some(spline));
        assert_eq!(s.g_nodes[spline].copies, [copy]);
        assert_eq!(s.geometry(copy).kind, GeometryKind::PARAMETRIC);
        // Measured with gdb (api seed 2127, after `initialise_coordinate_system`, 0x5d3900): +568 is
        // (0x4058000000000000, 0xc036000000000000), +584 is (1, 0), and +600 is 0.
        let data = *s.copy_data(copy);
        assert_eq!(data.position, Vec2::new(96.0, -22.0));
        assert_eq!(data.direction, Vec2::new(1.0, 0.0));
        assert!(!data.not_rigid);
        assert_eq!((data.transform.tx, data.transform.ty), (1.0, 0.0));
    }

    #[test]
    fn the_evaluator_of_a_copy_moves_the_points_of_the_original() {
        let (s, _, copy) = spline_and_copy(SHIFT);
        let view = s.bond_globals().view;
        let curve = s.bond_geometry(copy);
        // Measured with gdb (`DCM2_copy_parametric::parametric_evaluator`, 0x5d2c50, in the box of the first
        // `re_evaluate`): t = 0 gives (0x4058000000000000, 0xc036000000000000), t = 0.25 gives (0x4058400000000000,
        // 0xc034800000000000), and t = 0.5 gives (0x4058800000000000, 0xc034000000000000).
        for (t, x, y) in [
            (0.0, 0x4058_0000_0000_0000_u64, 0xc036_0000_0000_0000_u64),
            (0.25, 0x4058_4000_0000_0000, 0xc034_8000_0000_0000),
            (0.5, 0x4058_8000_0000_0000, 0xc034_0000_0000_0000),
        ] {
            let p = curve
                .parametric_app_evaluator(&view, t, true, PN_DEFAULT, POINT_ONLY)
                .point;
            assert_eq!((p.x.to_bits(), p.y.to_bits()), (x, y), "t = {t}");
        }
        // The derivative gets only the rotation of the copy transform, which is the identity here.
        let original = s
            .bond_geometry(s.copy_original(copy))
            .spline_evaluator(&view, 0.25, true, PN_DEFAULT);
        let d = curve
            .parametric_app_evaluator(&view, 0.25, true, PN_DEFAULT, crate::construct::parametric::ALL_THREE)
            .first;
        assert_eq!(d, original.first);
        assert_eq!(
            curve.spline_limits(),
            s.bond_geometry(s.copy_original(copy)).spline_limits()
        );
    }

    #[test]
    fn the_query_gives_the_transform_from_the_original_to_the_copy() {
        let (s, _, copy) = spline_and_copy(SHIFT);
        // The original gives the flags 1 and [1, 0, 1; −0, 1, 0; 0, 0, 1] after the first `re_evaluate` of the api seed
        // 2127.
        let (flags, matrix) = s.query_copy_transform(copy);
        assert_eq!(flags, 1);
        let m = matrix.expect("a rigid copy writes the matrix");
        assert_eq!(m[0], [1.0, 0.0, 1.0]);
        assert_eq!(m[1][0].to_bits(), (-0.0_f64).to_bits());
        assert_eq!(m[1][1..], [1.0, 0.0]);
    }

    #[test]
    fn a_copy_transform_with_a_reflection_is_not_rigid() {
        // `set_transform` (0xb17670) tests only the form of a rotation: an isotropic scale passes, a reflection fails.
        let scale = [[2.0, 0.0, 1.0], [0.0, 2.0, 0.0], [0.0, 0.0, 1.0]];
        let (s, _, copy) = spline_and_copy(scale);
        assert!(!s.copy_data(copy).not_rigid);
        let reflection = [[1.0, 0.0, 1.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]];
        let (s, _, copy) = spline_and_copy(reflection);
        assert!(s.copy_data(copy).not_rigid);
        assert_eq!(s.query_copy_transform(copy), (64, None));
    }

    #[test]
    fn a_copy_of_a_copy_is_null_and_the_erase_of_a_copy_leaves_the_list_of_its_original() {
        let (mut s, spline, copy) = spline_and_copy(SHIFT);
        assert_eq!(s.add_copy_g(AppPtr::from_addr(20), copy), None);
        s.erase_g(copy);
        assert!(s.g_nodes[spline].copies.is_empty());
        assert!(s.g_nodes[spline].app_g_nodes.is_empty());
    }

    #[test]
    fn a_g_node_that_is_not_a_copy_has_no_copy_transform() {
        let mut s = system();
        for a in 1..=4 {
            let g = s.add_g(AppPtr::from_addr(a)).expect("a geometry");
            assert_eq!(s.query_copy_transform(g), (128, None));
        }
    }
}
