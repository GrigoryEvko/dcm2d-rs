//! `DCM2_idimension_system::order_dcm()` (0x635cc0) on the node model (notes section 103.1).
//!
//! The order runs in the apply-transforms state 0. In that state each geometry read gives the cached value with no
//! transform (`DCM2_point::value(true)` and the other reads apply a transform only for a state other than 0).
//!
//! A part child has no cache (0x5b4110): each read of its line in a criterion calls the application, thus the
//! criterion records the read in the read log of the thread ([`super::no_cache`]).

use std::collections::HashMap;

use d3u::geom::Vec2;

use dcm_frustum::app::Application;

use super::System;
use super::no_cache::LineRead;
use super::nodes::{DNode, GNode, Geometry};
use super::variables::variable_g_value_of;
use crate::construct::geometry::{BondGeometry, FrustumRead, ViewContext, record_frustum_read};
use crate::construct::parametric::{ParametricCallbacks, ParametricRef};
use crate::manager::Resolutions;
use crate::model::arena::{Arena, Id};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_head, nodes_of};
use crate::model::view::ApplyState;
use crate::resolve::order::{OrderNodes, d_node_criterion, g_node_criterion, order_fn, sort_in_order_dcm};

/// The member count of each set g node (`node_count` of its member list).
type SetCounts = HashMap<Id<GNode>, i32>;

/// The type bits of the four set types (`0x4000380`).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The facts of the g nodes for the order criterion, in the apply-transforms state 0: the g nodes, their
/// geometries, the member counts of the sets, and the reader of the parametric curves of the application (`None`
/// only in the tests with no such curve).
struct Facts<'a>(
    &'a Arena<GNode>,
    &'a Arena<Geometry>,
    &'a SetCounts,
    Option<&'a CurveReader<'a>>,
);

/// The application and the globals that slot 169 of a parametric curve of the application reads in a criterion.
struct CurveReader<'a> {
    /// The application, which gives the point of the curve
    app: &'a dyn ParametricCallbacks,
    /// Lg, the linear accuracy of the g2 globals (+88)
    accuracy: f64,
    /// The view of the apply-transforms state 0
    view: ViewContext,
}

impl CurveReader<'_> {
    /// `DCM2_parametric::value(true)` (slot 169, 0x76d280) of a parametric curve of the application: the point of
    /// slot 61 at the limit of slot 66 (refer to [`BondGeometry::value`]). The state 0 applies no transform. One
    /// callback `parametric_evaluator` at most, if the cache of the curve does not give the point.
    ///
    /// # Panics
    ///
    /// For a copy of a parametric curve (`DCM2_copy_parametric::value`, 0x5d2600): task CB.P.
    fn position(&self, geometry: &Geometry) -> Vec2 {
        // A `DCM2_copy_parametric` (`DCM_add_copy_g`) has its own `DCM2_parametric` part, but its slot 169 reads the
        // curve of its original (measured in the `api` seed 2445: the copy 73 reads the curve 86).
        assert!(
            geometry.original.is_none() && geometry.copy_parametric.is_none(),
            "the position (slot 169) of a copy of a parametric curve in the order of a set comes with task CB.P"
        );
        let curve = geometry
            .parametric
            .as_deref()
            .expect("a geometry with a parametric value has its curve");
        let bond = BondGeometry {
            kind: geometry.kind,
            value: GeometryValue::Parametric,
            slots: geometry.slots,
            copy: false,
            frustum: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: Some(ParametricRef {
                curve,
                app: geometry.app,
                callbacks: self.app,
                accuracy: self.accuracy,
            }),
            copy_parametric: None,
            identity: None,
        };
        bond.value(&self.view)
    }
}

impl Facts<'_> {
    /// Return the geometry of a node. O(1).
    fn geometry(&self, n: Id<GNode>) -> &Geometry {
        &self.1[self.0[n].geometry]
    }

    /// Return the value that the criterion reads for a node: the cached value, or for a part child with no cache
    /// (0x5b4110) the last answers of the application for the pointer of its parent ([`System::read_value`]).
    ///
    /// # Panics
    ///
    /// If the node has no value: the criterion reads a value only for a geometry with a position.
    fn cached(&self, n: Id<GNode>) -> GeometryValue {
        let g = &self.0[n];
        let value = if self.1[g.geometry].frustum_reads {
            super::no_cache::no_cache_answers_of(self.0, self.1, n)
        } else {
            super::cached_value_of(self.1, g.geometry)
        };
        value.unwrap_or_else(|| {
            panic!(
                "a read of a geometry of the type {} with no value in order_dcm (0x635cc0)",
                self.1[g.geometry].kind.0
            )
        })
    }

    /// Record one read of a part child with no cache in the read log (`DCM_line_point` or `DCM_line_direction`).
    /// A geometry with a cache records nothing. O(1).
    ///
    /// # Panics
    ///
    /// If a part child is not a line: the copy of a split node is a line.
    fn record(&self, n: Id<GNode>, read: LineRead) {
        let geometry = self.geometry(n);
        if !geometry.frustum_reads {
            return;
        }
        let GeometryValue::Line { point, direction } = self.cached(n) else {
            panic!(
                "a read of the geometry type {} with no cache (0x5b4110) in order_dcm (0x635cc0) is not ported: task K.3",
                geometry.kind.0
            );
        };
        record_frustum_read(match read {
            LineRead::Point => FrustumRead::LinePoint(geometry.app, point),
            LineRead::Direction => FrustumRead::LineDirection(geometry.app, direction),
        });
    }
}

impl OrderNodes<Id<GNode>> for Facts<'_> {
    fn fixed_state(&self, n: &Id<GNode>) -> i32 {
        self.0[*n].fixed.0
    }
    fn geometry_kind(&self, n: &Id<GNode>) -> GeometryKind {
        self.geometry(*n).kind
    }
    fn type_bit(&self, n: &Id<GNode>) -> u32 {
        self.geometry(*n).type_bit
    }
    fn bond_count(&self, n: &Id<GNode>) -> i32 {
        self.0[*n].bond_counts.0[1]
    }
    fn second_bond_count(&self, n: &Id<GNode>) -> Option<i32> {
        // The list at +176 holds the radius bonds of the r nodes. `verify_hr_list` makes it at the first r node.
        let g = &self.0[*n];
        g.radius_bonds.map(|_| g.radius_bond_counts.0[1])
    }
    fn variable_value(&self, n: &Id<GNode>) -> Option<f64> {
        // `order_dcm` runs in the apply-transforms state 0, thus the value is the start value (+56). Measured with
        // `gdb` in the first `order_dcm` of `e2_comsol`: the criterion of the free variable 5 and of the variable 4 of
        // the distance reads 2.0 and 5.0 (0x5f4bef and 0x5f4c0a).
        variable_g_value_of(&self.0[*n], ApplyState(0))
    }
    fn set_member_count(&self, n: &Id<GNode>) -> i32 {
        *self.2.get(n).expect("the member count of a set g node")
    }
    fn set_mean_position(&self, n: &Id<GNode>) -> Vec2 {
        // Slot 228 (`set_gnode`) of a set g node gives the node itself. +584 is the last `average_value`.
        self.0[*n].app_set.as_ref().expect("the mean of a set g node").mean
    }
    fn line_direction(&self, n: &Id<GNode>) -> Vec2 {
        self.record(*n, LineRead::Direction);
        match self.cached(*n) {
            // `DCM2_line::line_direction(true, true)` (0x5b9fc0): the state 0 applies no rotation, then
            // `D3U_normalise` runs again on the cached direction. A part child (`DCM2_geometry::line_direction`,
            // 0x5b99e0) normalises the raw answer of `DCM_line_direction`.
            GeometryValue::Line { direction, .. } => direction.normalised(),
            other => unreachable!("line_direction of {other:?}"),
        }
    }
    fn line_point(&self, n: &Id<GNode>) -> Vec2 {
        // `line_base_point(true)` (slot 51): a part child (0x5b71c0) calls `DCM_line_point`.
        self.record(*n, LineRead::Point);
        match self.cached(*n) {
            GeometryValue::Line { point, .. } => point,
            other => unreachable!("line_point of {other:?}"),
        }
    }
    fn pattern_values(&self, _: &Id<GNode>) -> (f64, f64) {
        unreachable!("no pattern reaches the order of the slice: task B.4")
    }
    fn pattern_member_directions(&self, _: &Id<GNode>) -> (Vec2, Vec2) {
        unreachable!("no pattern reaches the order of the slice: task B.4")
    }
    fn position(&self, n: &Id<GNode>) -> Vec2 {
        // A pattern geometry has no cache. Slot 169 of a circular pattern is `pattern_centre(true)` (0x5b77e0): the
        // centre (+408), with no transform in the state 0. A linear pattern takes the default case, (0.0, 0.0).
        let geometry = self.geometry(*n);
        if let Some(pattern) = geometry.pattern {
            return if geometry.kind == GeometryKind::CIRCULAR_PATTERN {
                pattern.axis
            } else {
                Vec2::ZERO
            };
        }
        match self.cached(*n) {
            GeometryValue::Point { position } => position,
            GeometryValue::Line { point, .. } => point,
            GeometryValue::Circle { centre, .. } => centre,
            GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. } => {
                unreachable!("a cached pattern value (task B.4)")
            }
            // `DCM2_ellipse::value(true)` (0x43eb00): the centre, with no transform in the state 0.
            GeometryValue::Ellipse { centre, .. } => centre,
            // `DCM2_spline::value(true)` (slot 169 of the vtable 0xdaad28, 0x5dd270): the start point of the curve,
            // with no transform in the state 0.
            GeometryValue::Spline => {
                let spline = self
                    .geometry(*n)
                    .spline
                    .as_deref()
                    .expect("a spline geometry has its curve");
                super::spline_measure::spline_start(&spline.curve)
            }
            // `DCM2_conic::value(true)` (slot 169, 0x306080): the point of the curve at 0.5, with no transform in the
            // state 0.
            GeometryValue::Conic => {
                let conic = self
                    .geometry(*n)
                    .conic
                    .as_deref()
                    .expect("a conic geometry has its curve");
                conic.active().curve.evaluate(0.5).1
            }
            GeometryValue::Parametric => self
                .3
                .expect("the order of a parametric curve has the reader of the application")
                .position(self.geometry(*n)),
            GeometryValue::RelativeTransform { .. } => {
                panic!("the position of a relative transform in the order of a set comes with task B.4")
            }
        }
    }
    fn relative_translation(&self, _: &Id<GNode>) -> Vec2 {
        unreachable!("no relative transform reaches the order of the slice: task B.4")
    }
    fn radius(&self, n: &Id<GNode>) -> f64 {
        match self.cached(*n) {
            GeometryValue::Circle { radius, .. } => radius,
            other => unreachable!("radius of {other:?}"),
        }
    }
    fn ellipse_radii(&self, n: &Id<GNode>) -> (f64, f64) {
        // Slots 57 and 58 with `true` (0x43ef80, 0x43f0a0): the cached radii in the state 0.
        match self.cached(*n) {
            GeometryValue::Ellipse {
                major_radius,
                minor_radius,
                ..
            } => (major_radius, minor_radius),
            other => unreachable!("ellipse_radii of {other:?}"),
        }
    }
    fn ellipse_direction(&self, n: &Id<GNode>) -> Vec2 {
        // Slot 56 with `(true, true)` (0x43eca0): the state 0 applies no rotation, then `D3U_normalise`.
        match self.cached(*n) {
            GeometryValue::Ellipse { direction, .. } => direction.normalised(),
            other => unreachable!("ellipse_direction of {other:?}"),
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::order_dcm()` (0x635cc0) for a partition: the unknown list, the dimension list, then
    /// the radius list, sorted by their criteria in the apply-transforms state 0. Manager globals byte +246 is 0,
    /// thus the criteria decide and the creation numbers break the ties. O(n log n) criteria.
    ///
    /// The sort of the unknown list first calls slot 25 of each g node (`sort_lists_in_order_dcm`, 0x5f52f0): each
    /// passive bond becomes active again, and the bond lists get their order. Slot 25 of a d node and of an r node is
    /// the empty `DCM2_node::sort_lists_in_order_dcm` (0x287450).
    ///
    /// The criterion of two r nodes (`DCM2_r_node::dcm_order_criterion_calc`, 0x93de70) is the criterion of their
    /// geometry nodes (the list +24 of the radius bond at +120).
    ///
    /// Before the sorts, each set g node of the unknown list gets `average_value(false)` (0x960bd0), which the set
    /// criterion reads.
    pub fn order_dcm(&mut self, p: Id<super::Partition>) {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let (r, cn_only) = (self.globals.resolutions, false);
        let unknown = self.partitions[p].unknown;
        // Manager globals byte +246 is 0: each set of the unknown list gets `average_value(false)` (0x960bd0) first.
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                self.set_average_value(g, true);
            }
        }
        self.sort_g_list_in_order_dcm(unknown, r, cn_only);
        let counts = self.set_member_counts();
        let dimensions = self.partitions[p].dimensions;
        let view = self.bond_globals().view;
        let reader = CurveReader {
            app: &self.app,
            accuracy: self.globals.linear_accuracy,
            view,
        };
        let (g_nodes, geometries, bonds) = (&self.g_nodes, &self.geometries, &self.bonds);
        let ends = |d: &DNode| (bonds[d.bonds[0]].g_node, bonds[d.bonds[1]].g_node);
        sort_in_order_dcm(
            &mut self.d_nodes,
            &mut self.d_lists,
            dimensions,
            |_, _| {},
            |nodes, a, b| {
                let (da, db) = (&nodes[a], &nodes[b]);
                let crit = || {
                    let ((a1, a2), (b1, b2)) = (ends(da), ends(db));
                    d_node_criterion((da.kind.0, db.kind.0), (&a1, &b1), (&a2, &b2), |x, y| {
                        g_node_criterion(
                            &Facts(g_nodes, geometries, &counts, Some(&reader)),
                            x,
                            y,
                            r.linear,
                            r.angular,
                        )
                    })
                };
                order_fn(cn_only, crit, da.creation_number, db.creation_number)
            },
        );
        if let Some(radii) = self.partitions[p].radii {
            let (g_nodes, geometries) = (&self.g_nodes, &self.geometries);
            sort_in_order_dcm(
                &mut self.r_nodes,
                &mut self.r_lists,
                radii,
                |_, _| {},
                |nodes, a, b| {
                    let (ra, rb) = (&nodes[a], &nodes[b]);
                    let facts = Facts(g_nodes, geometries, &counts, Some(&reader));
                    let crit = || g_node_criterion(&facts, &ra.g_node, &rb.g_node, r.linear, r.angular);
                    order_fn(cn_only, crit, ra.creation_number, rb.creation_number)
                },
            );
        }
        self.globals.apply_state = saved;
    }

    /// The member counts of the set g nodes (`node_count` of the list of slot 26), for [`Facts`]. The list of a
    /// passive repository (the module `passive_in_set`) is not slot 26. O(s + m) in the sets and their members.
    fn set_member_counts(&self) -> SetCounts {
        self.set_lists
            .iter()
            .filter(|&(&list, &set)| self.set_members_list(set) == list)
            .map(|(&list, &set)| {
                let count = nodes_of(&self.g_nodes, &self.g_lists, list).len();
                (set, i32::try_from(count).expect("the member count fits in an int"))
            })
            .collect()
    }

    /// `DCM2_node_list::sort_in_order_dcm` (0x730e20) on a g list: slot 25 of each node from the head
    /// ([`Self::sort_lists_in_order_dcm`]), then the heap sort with the criteria. A list of one node keeps its order.
    /// The sorts of the bond lists do not change the criteria of the g nodes, thus this loop before the heap gives the
    /// same result as the loop of the original. O(n log n) criteria.
    fn sort_g_list_in_order_dcm(&mut self, list: Id<NodeList<GNode>>, r: Resolutions, cn_only: bool) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.sort_lists_in_order_dcm(g, r, cn_only);
        }
        let counts = self.set_member_counts();
        let view = self.bond_globals().view;
        let reader = CurveReader {
            app: &self.app,
            accuracy: self.globals.linear_accuracy,
            view,
        };
        let geometries = &self.geometries;
        sort_in_order_dcm(
            &mut self.g_nodes,
            &mut self.g_lists,
            list,
            |_, _| {},
            |nodes, a, b| {
                let facts = Facts(nodes, geometries, &counts, Some(&reader));
                let crit = || g_node_criterion(&facts, &a, &b, r.linear, r.angular);
                order_fn(
                    cn_only,
                    crit,
                    facts.geometry(a).creation_number,
                    facts.geometry(b).creation_number,
                )
            },
        );
    }

    /// `DCM2_g_node::sort_lists_in_order_dcm()` (slot 25, 0x5f52f0): the sort of the two bond lists of a g node. O(n
    /// log n) criteria in the bonds.
    ///
    /// `DCM2_ap_node_list::sort_in_order_dcm` (0x72f9c0) runs on the bond list (+168), then on the list of the radius
    /// bonds (+176) if it is not null. It calls `activate_all`, then `DCM2_node_list::sort_in_order_dcm` with the
    /// order of the ap nodes:
    ///
    /// - The criterion (`DCM2_ap_node::dcm_order_criterion_calc`, 0x61d990) is the criterion of the two nodes at
    ///   +56: the d node of a bond, or the r node of a radius bond.
    /// - The creation number (`DCM2_ap_node::creation_number`, 0x61d9f0) is the creation number of that node.
    ///
    /// `activate_all` takes the bonds from the tail to the head. `passify_unusable_radii` (0x62ec60) makes radius
    /// bonds passive, thus `activate_all` also acts on the list +176 ([`Self::activate_radius_bond`]).
    ///
    /// A set node (a type bit of 0x4000380) first sorts its member list (slot 26) with
    /// [`Self::sort_g_list_in_order_dcm`].
    fn sort_lists_in_order_dcm(&mut self, g: Id<GNode>, r: Resolutions, cn_only: bool) {
        if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
            let members = self.set_members_list(g);
            self.sort_g_list_in_order_dcm(members, r, cn_only);
        }
        self.activate_all(g);
        let list = self.g_nodes[g].bonds;
        let counts = self.set_member_counts();
        let view = self.bond_globals().view;
        let reader = CurveReader {
            app: &self.app,
            accuracy: self.globals.linear_accuracy,
            view,
        };
        let (g_nodes, geometries, d_nodes) = (&self.g_nodes, &self.geometries, &self.d_nodes);
        sort_in_order_dcm(
            &mut self.bonds,
            &mut self.bond_lists,
            list,
            |_, _| {},
            |bonds, a, b| {
                let (da, db) = (&d_nodes[bonds[a].d_node], &d_nodes[bonds[b].d_node]);
                let ends = |d: &DNode| (bonds[d.bonds[0]].g_node, bonds[d.bonds[1]].g_node);
                let crit = || {
                    let ((a1, a2), (b1, b2)) = (ends(da), ends(db));
                    d_node_criterion((da.kind.0, db.kind.0), (&a1, &b1), (&a2, &b2), |x, y| {
                        g_node_criterion(
                            &Facts(g_nodes, geometries, &counts, Some(&reader)),
                            x,
                            y,
                            r.linear,
                            r.angular,
                        )
                    })
                };
                order_fn(cn_only, crit, da.creation_number, db.creation_number)
            },
        );
        if let Some(list) = self.g_nodes[g].radius_bonds {
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .rev()
            {
                self.activate_radius_bond(h);
            }
            let reader = CurveReader {
                app: &self.app,
                accuracy: self.globals.linear_accuracy,
                view,
            };
            let (g_nodes, geometries, r_nodes) = (&self.g_nodes, &self.geometries, &self.r_nodes);
            sort_in_order_dcm(
                &mut self.radius_bonds,
                &mut self.radius_bond_lists,
                list,
                |_, _| {},
                |bonds, a, b| {
                    let (ra, rb) = (&r_nodes[bonds[a].r_node], &r_nodes[bonds[b].r_node]);
                    let facts = Facts(g_nodes, geometries, &counts, Some(&reader));
                    let crit = || g_node_criterion(&facts, &ra.g_node, &rb.g_node, r.linear, r.angular);
                    order_fn(cn_only, crit, ra.creation_number, rb.creation_number)
                },
            );
        }
    }

    /// `DCM2_ap_node_list::activate_all()` (0x72f810) on the bond list (+168) of a g node. O(n) in the bonds.
    ///
    /// The function pushes the bonds on a stack from the head to the tail, then takes them from the stack. Thus it
    /// activates the bonds from the tail to the head. `DCM2_ap_node::activate` (0x61dab0) acts only on a passive bond:
    /// the bond goes to the head of its list, gets the active state, and the active count (+16) increases by 1.
    fn activate_all(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g].bonds;
        for h in nodes_of(&self.bonds, &self.bond_lists, list).into_iter().rev() {
            if self.bonds[h].passive {
                move_to_head(&mut self.bonds, &mut self.bond_lists, h);
                self.bonds[h].passive = false;
                self.g_nodes[g].bond_counts.0[0] += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A parametric curve of the application that logs each evaluation and gives the point (2t, t + 1).
    #[derive(Default)]
    struct LoggedCurve(std::cell::RefCell<Vec<(usize, f64)>>);

    impl ParametricCallbacks for LoggedCurve {
        fn parametric_evaluator(
            &self,
            g: AppPtr,
            t: f64,
            requested: crate::construct::parametric::Wanted,
        ) -> dcm_frustum::app::CurveValues {
            assert_eq!(requested, crate::construct::parametric::POINT_ONLY);
            self.0.borrow_mut().push((g.addr(), t));
            [[2.0 * t, t + 1.0], [0.0; 2], [0.0; 2]]
        }

        fn parametric_discon_data(
            &self,
            _: AppPtr,
            _: i32,
            _: bool,
            _: crate::construct::parametric::Wanted,
        ) -> dcm_frustum::app::CurveValues {
            unreachable!("the curve has no discontinuity")
        }
    }

    /// Slot 169 of a parametric curve in a criterion (`DCM2_parametric::value(true)`, 0x76d280): one evaluation of
    /// the application at the limit lo of slot 66, with no transform in the state 0. The cache of the curve is off,
    /// thus each read asks the application again.
    #[test]
    fn the_position_of_a_parametric_curve_asks_the_application_at_its_limit() {
        let mut geometry = Geometry::new(GeometryKind::PARAMETRIC, AppPtr::from_addr(7), true);
        let mut curve = crate::system::parametric::ParametricGeometry::new(1.0e-10);
        curve.stored.hi = 3.0;
        curve.stored.lo = 0.5;
        geometry.parametric = Some(Box::new(curve));
        let app = LoggedCurve::default();
        let view = System::new(TestApp::default(), 1.0e-8, 1000.0).bond_globals().view;
        let reader = CurveReader {
            app: &app,
            accuracy: 1.0e-10,
            view,
        };
        assert_eq!(reader.position(&geometry), Vec2::new(1.0, 1.5));
        assert_eq!(reader.position(&geometry), Vec2::new(1.0, 1.5));
        assert_eq!(*app.0.borrow(), [(7, 0.5), (7, 0.5)]);
    }

    /// The two passive radius bonds of an ellipse become active before the sort, from the tail to the head. The sort
    /// then puts the newest r node at the head, as `DCM_erase_g` of the ellipse reads it in `cad_22871_30`.
    #[test]
    fn the_sort_activates_the_passive_radius_bonds() {
        use dcm_types::enums::DType;
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([1.0, 0.5], [3.0, 4.0], 3.0, 1.5));
        app.dimensions.insert(11, (DType::MajorRadius, 3.0));
        app.dimensions.insert(12, (DType::MinorRadius, 1.5));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let r = [11, 12].map(|a| s.add_r(AppPtr::from_addr(a), e).expect("a radius"));
        let list = s.g_nodes[e].radius_bonds.expect("the radius bonds");
        for h in nodes_of(&s.radius_bonds, &s.radius_bond_lists, list) {
            s.passify_radius_bond(h);
        }
        let active = s.g_nodes[e].radius_bond_counts.0[0];
        let r_of = |s: &System<TestApp>| -> Vec<_> {
            nodes_of(&s.radius_bonds, &s.radius_bond_lists, list)
                .into_iter()
                .map(|h| s.radius_bonds[h].r_node)
                .collect()
        };
        let main = s.main;
        s.order_dcm(main);
        assert_eq!(r_of(&s), [r[1], r[0]]);
        for h in nodes_of(&s.radius_bonds, &s.radius_bond_lists, list) {
            assert!(!s.radius_bonds[h].passive);
        }
        assert_eq!(s.g_nodes[e].radius_bond_counts.0[0], active + 2);
    }

    #[test]
    fn order_dcm_puts_the_larger_x_first_and_keeps_the_state() {
        let mut app = TestApp::default();
        for (a, x) in [(1, 2.0), (2, 0.0), (3, 1.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for a in 1..=3 {
            s.add_g(AppPtr::from_addr(a)).expect("a point");
        }
        s.globals.apply_state = ApplyState(1);
        let main = s.main;
        s.order_dcm(main);
        let unknown = s.partitions[main].unknown;
        let xs: Vec<f64> = nodes_of(&s.g_nodes, &s.g_lists, unknown)
            .into_iter()
            .map(|g| match s.geometry(g).cached {
                Some(GeometryValue::Point { position }) => position.x,
                _ => f64::NAN,
            })
            .collect();
        assert_eq!(xs, [2.0, 1.0, 0.0]);
        assert_eq!(s.globals.apply_state, ApplyState(1));
    }

    /// The criterion of a part child and a line with a cache: `line_direction` of the two lines, then `line_base_point`
    /// of the two lines (0x5f49b0). Only the part child calls the application. Measured with `gdb` in the generated
    /// model of the seed 89 (the profile `cad`): each criterion of the first `order_dcm` reads the part child one time.
    #[test]
    fn the_criterion_of_a_part_child_reads_its_line_through_the_application() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 1.0], [2.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 3.0], [1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [line, other] = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        let bonds = s.bond_lists.insert(crate::model::list::NodeList::new());
        let copy = s.insert_g_node(Geometry::part_copy_of(s.geometry(line)), bonds);
        s.g_nodes[copy].part_parent = Some(line);
        s.app.take_log();
        let counts = SetCounts::new();
        let facts = Facts(&s.g_nodes, &s.geometries, &counts, None);
        // The two unit directions are (1, 0). Then q × d is −1 for the copy and −3 for the line 2: the line 2 first.
        assert_eq!(g_node_criterion(&facts, &copy, &other, 1.0e-8, 1.0e-10), -1);
        assert_eq!(g_node_criterion(&facts, &line, &other, 1.0e-8, 1.0e-10), -1);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), ["line_direction(1)", "line_point(1)"]);
    }

    #[test]
    fn order_dcm_activates_the_passive_bonds_and_sorts_each_bond_list() {
        let mut app = TestApp::default();
        for (a, x) in [(1, 0.0), (2, 1.0), (3, -2.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        for a in [11, 12] {
            app.dimensions.insert(a, (dcm_types::enums::DType::Distance, 1.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [p1, p2, p3] = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let d11 = s.add_d(AppPtr::from_addr(11), p1, p2).expect("a distance");
        let d12 = s.add_d(AppPtr::from_addr(12), p3, p2).expect("a distance");
        let d_nodes = |s: &System<TestApp>, g: Id<GNode>| -> Vec<Id<DNode>> {
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
                .into_iter()
                .map(|h| s.bonds[h].d_node)
                .collect()
        };
        assert_eq!(d_nodes(&s, p2), [d12, d11]);
        // The resolve of a partner makes the bond passive: it goes to the tail, and the active count decreases.
        let (h1, h2) = (s.d_nodes[d11].bonds[0], s.d_nodes[d12].bonds[1]);
        s.passify_bond(h1);
        s.passify_bond(h2);
        assert_eq!(
            (s.g_nodes[p1].bond_counts.0, s.g_nodes[p2].bond_counts.0),
            ([0, 1], [1, 2])
        );
        let main = s.main;
        s.order_dcm(main);
        assert_eq!(
            (s.g_nodes[p1].bond_counts.0, s.g_nodes[p2].bond_counts.0),
            ([1, 1], [2, 2])
        );
        assert!(!s.bonds[h1].passive && !s.bonds[h2].passive);
        // The first g nodes of the two distances decide: the point 1 (x = 0) comes before the point 3 (x = −2).
        assert_eq!(d_nodes(&s, p2), [d11, d12]);
    }

    #[test]
    fn a_variable_with_the_larger_value_comes_first_and_after_the_geometry() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.variables.borrow_mut().extend([(4, 5.0), (5, 2.0)]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let v4 = s.add_free_variable(AppPtr::from_addr(4));
        let v5 = s.add_free_variable(AppPtr::from_addr(5));
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        // Each free variable goes into a new partition. `partition()` puts the nodes of one component into one list,
        // and the head insertion gives the newest node first.
        for v in [v4, v5] {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, v, Some(unknown), None);
        }
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown), [v5, v4, p]);
        let counts = SetCounts::new();
        let facts = Facts(&s.g_nodes, &s.geometries, &counts, None);
        assert_eq!(facts.variable_value(&v5), Some(2.0));
        assert_eq!(facts.variable_value(&p), None);
        // The creation numbers alone give the larger number (the variable 5) first.
        s.order_dcm(main);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown), [p, v4, v5]);
    }

    /// A system with the circles 1, 2, and 3 and the radius dimensions 11 to 14.
    fn circles(centres: [f64; 3]) -> System<TestApp> {
        let mut app = TestApp::default();
        for (a, x) in (1..=3).zip(centres) {
            app.shapes.insert(a, Shape::Circle([x, 0.0], 1.0));
        }
        for a in 11..=14 {
            app.dimensions.insert(a, (dcm_types::enums::DType::Radius, 1.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for a in 1..=3 {
            s.add_g(AppPtr::from_addr(a)).expect("a circle");
        }
        s
    }

    /// Return the application pointers of the geometry nodes of a list, from the head.
    fn pointers(s: &System<TestApp>, nodes: &[Id<GNode>]) -> Vec<usize> {
        nodes.iter().map(|&g| s.geometry(g).app.addr()).collect()
    }

    #[test]
    fn a_circle_with_fewer_radius_bonds_comes_first() {
        let mut s = circles([0.0; 3]);
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let ids = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert_eq!(pointers(&s, &ids), [3, 2, 1]);
        let (c3, c2) = (ids[0], ids[1]);
        s.add_r(AppPtr::from_addr(11), c3).expect("a radius");
        s.add_r(AppPtr::from_addr(12), c3).expect("a radius");
        s.add_r(AppPtr::from_addr(13), c2).expect("a radius");
        s.order_dcm(main);
        assert_eq!(pointers(&s, &nodes_of(&s.g_nodes, &s.g_lists, unknown)), [1, 2, 3]);
    }

    #[test]
    fn the_radius_list_follows_the_order_of_its_circles() {
        let mut s = circles([5.0, 0.0, 9.0]);
        let main = s.main;
        let ids = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        let (c2, c1) = (ids[1], ids[2]);
        let r1 = s.add_r(AppPtr::from_addr(11), c1).expect("a radius");
        let r2 = s.add_r(AppPtr::from_addr(12), c2).expect("a radius");
        let radii = s.partitions[main].radii.expect("a radius list");
        assert_eq!(nodes_of(&s.r_nodes, &s.r_lists, radii), [r2, r1]);
        // The circle 1 at x = 5 has the larger x, thus its r node goes to the head, as the larger point does.
        s.order_dcm(main);
        assert_eq!(nodes_of(&s.r_nodes, &s.r_lists, radii), [r1, r2]);
    }
}
