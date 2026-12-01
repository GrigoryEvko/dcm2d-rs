//! The copy of a geometry (task B.4, part s): `DCM_add_copy_g` (0x39a6b0).
//!
//! A copy node is a `DCM2_copy_g_node` (0x218 bytes, vtable 0xda8150) with the original g node at +528. Only a
//! parametric curve (4), a spline (5), a conic (6), or a node with an offset node data can have a copy. The port has
//! no such geometry (task B.3), thus each add of the port gives null, as the original does for a point, a line, a
//! circle, and an ellipse.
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
//!
//! The manager function (0x68c6b0) deletes the re-evaluate checker and the dynamic checker also for a null result
//! (reading).

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;

impl<F: Application> System<F> {
    /// `DCM_add_copy_g(ds, ap, g)` (0x39a6b0): a copy of the geometry `g`. The manager function
    /// `DCM2_idim_sys_manager::add_copy_g` (0x68c6b0) calls the partition function
    /// `DCM2_idimension_system::add_copy_g` (0x31d970) of the partition of `g` (slot 28), then deletes the two checkers,
    /// also for a null result.
    ///
    /// Slot 6 (`allowed_to_add_g`) and slot 29 (`new_g_node`) of the manager are the base functions. A null `g` is not
    /// possible in the port. O(1).
    ///
    /// # Panics
    ///
    /// For a parametric curve, a spline, or a conic: the copy node of such a curve comes with task B.3.
    pub fn add_copy_g(&mut self, ap: AppPtr, g: Id<GNode>) -> Option<Id<GNode>> {
        let node = self.add_copy_g_to_partition(ap, g);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        node
    }

    /// The guard of the partition function `DCM2_idimension_system::add_copy_g(ap, g)` (0x31d970). O(1).
    ///
    /// The function gives null if slot 304 of `g` (`a_copy_g_node`) gives `true`. The port has no copy node, thus the
    /// base slot (`false`) is applicable. Then the function gives null if the node data of `g` (+120) is not an offset
    /// node data (slot 12, the base `DCM2_g_node_data::offset_node`) and the type of the geometry is not 4, 5, or 6.
    /// The port has no offset node data. Thus a point, a line, a circle, and an ellipse (the type 3) give null, with
    /// no reset and no callback.
    ///
    /// # Panics
    ///
    /// For the types 4, 5, and 6: the original makes a `DCM2_copy_g_node` (0x218 bytes, the type 4 to the g node
    /// constructor 0x5e4ee0), and the curves come with task B.3.
    fn add_copy_g_to_partition(&mut self, ap: AppPtr, g: Id<GNode>) -> Option<Id<GNode>> {
        let _ = ap;
        let kind = self.geometry(g).kind;
        let curve = matches!(
            kind,
            GeometryKind::PARAMETRIC | GeometryKind::SPLINE | GeometryKind::CONIC
        );
        if !curve {
            return None;
        }
        panic!(
            "DCM2_idimension_system::add_copy_g (0x31d970) of a curve of the type {kind:?} makes a DCM2_copy_g_node: \
             the curves come with task B.3"
        )
    }

    /// `DCM_query_copy_transform(ds, g, mat)` (0x39a9e0): the C++ method (0x3a35f0), the manager (0x692310), and the
    /// partition function `DCM2_idimension_system::query_copy_transform` (0x31d620). Return the result and the
    /// transform that the function writes into `mat`. O(1).
    ///
    /// The partition function asks slot 125 of the geometry (`copy_transform(T, true)`, +1000) for the transform from
    /// the original to the copy. Only `DCM2_copy_parametric` (0x5d21c0) has its own slot. The base
    /// `DCM2_geometry::copy_transform` (0x5d3ce0) gives 0, and the result 0 gives 128 with no write. The slot result 1
    /// gives 64, and the other results give the flags of `DCM2_transform_2d::output` (0xb18690). The port makes no copy
    /// node (refer to [`Self::add_copy_g`]), thus each g node gives 128.
    ///
    /// The manager reads the partition of `g` with no null test, thus the C function stops the process for a null g
    /// node. The partition function gives 128 for a null g node, but no path gets there.
    #[must_use]
    pub fn query_copy_transform(&self, g: Id<GNode>) -> (i32, Option<[[f64; 3]; 3]>) {
        let _ = self.geometry(g);
        (NO_COPY_TRANSFORM, None)
    }
}

/// The result of `DCM_query_copy_transform` for a g node that is not a copy: the base slot 125 gives 0.
const NO_COPY_TRANSFORM: i32 = 128;

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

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

    #[test]
    fn a_g_node_that_is_not_a_copy_has_no_copy_transform() {
        let mut s = system();
        for a in 1..=4 {
            let g = s.add_g(AppPtr::from_addr(a)).expect("a geometry");
            assert_eq!(s.query_copy_transform(g), (128, None));
        }
    }
}
