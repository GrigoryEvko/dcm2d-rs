//! The writes of the loader of a bond, and the slots 156 and 170 of a `DCM2_renormalise_d_node` (task B.4, part r).
//!
//! `DCM2_d_node::load_into_bond(b, h, null, with_value)` (d node slot 326, 0x682450) calls these d node slots that
//! write the system:
//!
//! - Slot 156 (`effective_value`, the first call of the loader, only with a value) of a d node with an equal distance
//!   handler (+288): `DCM2_equal_distance_handler::effective_value` (0x46edb0) writes the value of the dimension data
//!   ([`System::equal_distance_effective_value`]).
//! - Slot 170 (`compute_dimension_data`, after the constructor of the bond data, only with a value) of a renormalised
//!   d node: `DCM2_renormalise_d_node::compute_dimension_data` (0x401180) calls `DCM2_g_g_root` on the first bond of
//!   the active member of the ring, which writes the roots of its dimension data ([`System::compute_dimension_data`]).
//!
//! The port's loader borrows the system, and the bond data borrows the geometries of the system. Thus the port divides
//! the loader into two calls:
//!
//! 1. [`System::load_into_bond_writes`] (`&mut`): slot 156 with its writes, then the writes of slot 170. The result is
//!    a [`LoaderWrites`]: the result of slot 156, the own dimension data before the writes of slot 170, and the data of
//!    slot 170 after its writes.
//! 2. [`System::load_written_into_bond`] (`&self`): the other steps of the loader, with that result.
//!
//! [`System::load_into_bond`] is the two calls with no writes. It stops for a d node whose loader writes.
//!
//! The limits of the division:
//!
//! - The original writes the roots of slot 170 after the constructor of the bond data, and the port writes them
//!   before. The constructor reads the own dimension data (the type and the flags), the circle roots (+240, +244), and
//!   the geometries. The port gives it the own data before the writes ([`LoaderWrites`]), and `DCM2_rigid_set_g_root`
//!   writes only the dimension data. Thus the constructor reads the same values.
//! - A caller that loads two bonds does the writes of the two bonds first, then the two loads. The original loads the
//!   first bond before the writes of the second bond. The load stops if the data of slot 170 changed after its writes.
//! - The original reads each geometry with no cache (a part child) through the application. The port does the reads
//!   of slot 156 before the reads of the constructor, as the original does. The writes stop for an end with no cache of
//!   a d node whose loader writes, because the reads of two loads come in another order.

use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::{Bond, DNode, GNode};
use crate::construct::bond::effective_type;
use crate::construct::geometry::BondGeometry;
use crate::measure::residual::{EffectiveValue, d_node_effective_value, dm_measured_value};
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The result of the writes of the loader of one bond ([`System::load_into_bond_writes`]), which
/// [`System::load_written_into_bond`] reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoaderWrites {
    /// The bond of the writes
    pub(crate) bond: Id<Bond>,
    /// The argument `with_value` of the loader
    pub(crate) with_value: bool,
    /// The result and the value of slot 156, with a value. `None` without a value, and for a d node with its own
    /// loader (slot 326), which calls its own slot 156.
    pub(crate) effective: Option<(bool, f64)>,
    /// The own dimension data of the d node (slot 40) before the writes of slot 170, which the constructor of the bond
    /// data reads (the dimension end +8)
    pub(crate) own: DimensionData,
    /// The d node whose dimension data slot 170 gives, with a value
    pub(crate) owner: Id<DNode>,
    /// The dimension data of `owner` after the writes, which goes to +16 of the bond data with a value
    pub(crate) data: DimensionData,
}

/// The choice of `DCM2_renormalise_d_node::compute_dimension_data` (slot 170, 0x401180, 0x401181 thru 0x4011ba): the
/// d node whose dimension data the slot gives, and the bond whose roots `DCM2_g_g_root` writes first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DataChoice {
    /// The d node of the data: the d node if its byte +320 is set, else its partner (+312) if the byte +320 of the
    /// partner is set
    owner: Id<DNode>,
    /// The first bond (+120) of `owner`, whose roots `DCM2_g_g_root` writes (bit 2 of +296 of the d node is clear)
    root_bond: Id<Bond>,
}

impl<F: Application> System<F> {
    /// Return `true` if d node slot 326 of `d` is not the base loader (0x682450): a MIDPOINT and the star d nodes
    /// have their own loaders, which [`Self::load_written_into_bond`] calls. O(log n) in the stars.
    pub(crate) fn has_own_loader(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d].kind == crate::model::kinds::ConstraintKind::MIDPOINT
            || (matches!(self.d_nodes[d].kind.0, 47 | 48) && self.star_of_d(d).is_some())
            || self.symmetry_star_of_d(d).is_some()
            || self.pattern_star_of_d(d).is_some()
            || self.pattern_2d_star_of_d(d).is_some()
            || self.ert_star_of_d(d).is_some()
    }

    /// Return `true` if the base loader (0x682450) of `d` with a value writes the system: a renormalised d node
    /// (slot 170) or a d node with an equal distance handler (slot 156). O(log n) in the renormalised d nodes.
    #[must_use]
    pub fn loader_writes(&self, d: Id<DNode>) -> bool {
        !self.has_own_loader(d)
            && (self.split_nodes.renormalised.contains_key(&d) || self.an_internal_equal_dimension(d))
    }

    /// The choice of slot 170 of a renormalised d node `d` ([`DataChoice`]), or `None` for a d node that is not
    /// renormalised. O(log n) in the renormalised d nodes.
    ///
    /// # Panics
    ///
    /// If the byte +320 of the d node and of its partner are 0 (0x401198 to 0x40119a: the data of the d node with no
    /// root write), and for bit 2 of +296 (0x4011b3: no root write). No scenario gives them (measured with `gdb` in
    /// `x2_comsol_polygon`: 650 calls with the bits +296 0 and 0x100, and one active member of each ring).
    fn renormalised_data_choice(&self, d: Id<DNode>) -> Option<DataChoice> {
        let ring = &self.split_nodes.renormalised;
        let r = ring.get(&d)?;
        let owner = if r.active {
            d
        } else if ring.get(&r.partner).is_some_and(|p| p.active) {
            r.partner
        } else {
            panic!(
                "DCM2_renormalise_d_node::compute_dimension_data (0x401180) of a d node whose ring has no active member \
                 at 0x40119a comes with task B.4"
            );
        };
        assert!(
            self.d_nodes[d].flags & 4 == 0,
            "DCM2_renormalise_d_node::compute_dimension_data (0x401180) with bit 2 of +296 (0x4011ba) comes with task \
             B.4"
        );
        Some(DataChoice {
            owner,
            root_bond: self.d_nodes[owner].bonds[0],
        })
    }

    /// The d node whose dimension data d node slot 170 of `d` gives, with no write: `d` itself, or the active member of
    /// the ring of a renormalised d node. O(log n) in the renormalised d nodes.
    ///
    /// # Panics
    ///
    /// As [`Self::compute_dimension_data`].
    #[must_use]
    pub fn dimension_data_owner(&self, d: Id<DNode>) -> Id<DNode> {
        self.renormalised_data_choice(d).map_or(d, |c| c.owner)
    }

    /// D node slot 170 (`compute_dimension_data`) of `d`: the d node whose dimension data the slot gives. O(log n) in
    /// the renormalised d nodes, plus the root function.
    ///
    /// The base slot (0x3fe270) gives slot 40 of the d node, thus `d`. The slot of a `DCM2_renormalise_d_node`
    /// (0x401180) gives the d node if its byte +320 ([`Renormalised::active`](super::super::split_off::Renormalised))
    /// is set, else its partner (+312) if the partner has the byte. Then, if bit 2 of +296 of `d` is clear,
    /// `DCM2_g_g_root(h, false, null)` ([`Self::g_g_root`]) on the first bond (+120) of that d node writes its roots.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (650 calls): 22 calls from `DCM2_dynamic_root_update` in `activate`
    /// after the constructors (abort 2650, the partner is the d node), and calls from `DCM2_dynamic_root_update`
    /// (`reset_for_compute` and the compute) and from `load_into_bond` (`calculate_s_index` and
    /// `DCM2_rigid_set_g_compute`). Each root function gives 0, and the roots (+100, +104) and the flags (+120) of the
    /// data do not change.
    ///
    /// # Panics
    ///
    /// If no member of the ring has the byte +320 (0x40119a), and for bit 2 of +296 (0x4011ba). No scenario gives
    /// them.
    pub fn compute_dimension_data(&mut self, d: Id<DNode>) -> Id<DNode> {
        let Some(choice) = self.renormalised_data_choice(d) else {
            return d;
        };
        self.g_g_root(choice.root_bond);
        choice.owner
    }

    /// `DCM2_renormalise_d_node::effective_value(&t, &v, null, null)` (d node slot 156, 0x403ae0) of the renormalised
    /// d node `d`: the result and the value. O(log n) in the renormalised d nodes.
    ///
    /// The byte +344 (`use_own_value`, slot 313) is 0: the constructor (0x40e4d8) writes it, and the port has no
    /// `set_use_own_value` (0x416e70). Thus the slot does not give the own value (+336, −1.0 from the constructor).
    /// The slot selects the d node of the measure (0x403b80 to 0x403b9b): the partner (+312) if the partner has the
    /// byte +320, else the d node if it has the byte +320. The type is the effective type of the own data (slot 155,
    /// slot 40). The value is `DCM2_dm_measured_value` (0x38aaa0) between the geometries of the first bond (+120) of
    /// that d node and of its pair bond. A measure that fails gives `false` and 0.0.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon`: the DISTANCE cn 69 (+320 = 1, partner 70 with +320 = 1) gives
    /// `true` and 0x40002dd2dc67f097 at abort 2686, and cn 65 (+320 = 0) gives 0x3ff7fa4cb547228f at abort 2795.
    ///
    /// # Panics
    ///
    /// If no member of the two has the byte +320 (0x403c08: the result 0 and no value), and for an end that is not a
    /// point, a line, or a circle (`view_value`, task N.3).
    #[must_use]
    pub fn renormalised_effective_value(&self, d: Id<DNode>) -> (bool, f64) {
        let written = self.renormalised_effective_written(d).unwrap_or_else(|| {
            panic!(
                "DCM2_renormalise_d_node::effective_value (0x403ae0) of a d node whose ring has no active member \
                 (0x403c08) comes with task B.4"
            )
        });
        (written.valid, written.value)
    }

    /// The writes of `DCM2_renormalise_d_node::effective_value(&t, &v, null, null)` (d node slot 156, 0x403ae0) of
    /// the renormalised d node `d`, as [`Self::renormalised_effective_value`]: the type (the effective type of the
    /// own data), the value, and the result. `None` if no member of the two has the byte +320: then the original
    /// writes no type and no value, and the result is 0 (0x403c08). O(log n) in the renormalised d nodes.
    ///
    /// # Panics
    ///
    /// For an end that is not a point, a line, or a circle (`view_value`, task N.3).
    #[must_use]
    pub fn renormalised_effective_written(&self, d: Id<DNode>) -> Option<EffectiveValue> {
        let ring = &self.split_nodes.renormalised;
        let r = ring[&d];
        let partner_active = ring.get(&r.partner).is_some_and(|p| p.active);
        let measured = match (r.active, partner_active) {
            (_, true) => r.partner,
            (true, false) => d,
            (false, false) => return None,
        };
        let kind = effective_type(self.d_nodes[d].data.kind);
        let [h1, h2] = self.d_nodes[measured].bonds;
        let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        // The reads of a part child are the reads of `DCM2_dm_measured_value`: the values give no more reads.
        self.measured_value_reads(kind, e1, e2);
        let g1 = self.quiet_view_value(e1);
        let g2 = self.quiet_view_value(e2);
        // A failed measure writes 0.0 (the two lines of a type that is not ANGLE).
        let m = dm_measured_value(kind, &g1, &g2, self.globals.resolutions.angular);
        Some(EffectiveValue {
            kind,
            value: m.unwrap_or(0.0),
            valid: m.is_some(),
        })
    }

    /// Record the reads of a part child (or of a copy of a part child) in `DCM2_dm_measured_value(kind, g1, g2)`
    /// (0x38aaa0), in the sequence of the original. A measure of two geometries with a cache records nothing. O(1).
    ///
    /// The branches follow the aliases (slot 3) of the two geometries:
    ///
    /// - A point (or a circle) and a line: slot 52 (`line_direction`), then slot 51 (`line_base_point`) of the line.
    /// - Two lines and the type ANGLE: slot 172 (`direction`) of g1, then of g2.
    /// - Two lines and a different type: slot 172 of g1, then of g2. If |d1 × d2| is not more than the angular
    ///   resolution A (globals +96 of g1), slot 51 of g2 and then of g1.
    ///
    /// # Panics
    ///
    /// For a part child in a different branch (the parametric types, and `DCM2_gm_near_point`), whose reads are not
    /// measured (task K.3).
    fn measured_value_reads(&self, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>) {
        use super::super::no_cache::LineRead::{Direction, Point};
        if !self.geometry(g1).frustum_reads && !self.geometry(g2).frustum_reads {
            return;
        }
        let (a1, a2) = (
            self.geometry(g1).kind.class_alias(),
            self.geometry(g2).kind.class_alias(),
        );
        match (a1, a2) {
            (GeometryKind::POINT, GeometryKind::LINE) => self.record_line_reads(g2, &[Direction, Point]),
            (GeometryKind::LINE, GeometryKind::POINT) => self.record_line_reads(g1, &[Direction, Point]),
            (GeometryKind::LINE, GeometryKind::LINE) => {
                self.record_line_reads(g1, &[Direction]);
                self.record_line_reads(g2, &[Direction]);
                if kind == ConstraintKind::ANGLE {
                    return;
                }
                let view = self.bond_globals().view;
                let direction = |g| {
                    let b = BondGeometry {
                        frustum: None,
                        ..self.bond_geometry(g)
                    };
                    b.direction(&view)
                };
                // `D3U_vec2::operator*` is the cross product.
                let cross = direction(g1).cross(direction(g2));
                // `fabs(c) > A` is false also for a NaN: `jbe` gives the reads.
                if crate::branch::jbe(cross.abs(), self.globals.resolutions.angular) {
                    self.record_line_reads(g2, &[Point]);
                    self.record_line_reads(g1, &[Point]);
                }
            }
            (a1, a2) => panic!(
                "the reads of DCM2_dm_measured_value (0x38aaa0) of a geometry with no cache and the aliases {} and {} \
                 are not measured: task K.3",
                a1.0, a2.0
            ),
        }
    }

    /// D node slot 156 of `d` with no write: `DCM2_d_node::effective_value` (0x403810, `DCM2_dm_effective_value` of
    /// the data and the circle root +244 of the d node) or the slot of a renormalised d node
    /// ([`Self::renormalised_effective_value`]). O(log n) in the renormalised d nodes.
    ///
    /// # Panics
    ///
    /// For a d node with an equal distance handler (+288), whose slot 156 writes the data: refer to
    /// [`Self::load_into_bond_writes`].
    #[must_use]
    pub fn d_effective_value(&self, d: Id<DNode>) -> (bool, f64) {
        if self.split_nodes.renormalised.contains_key(&d) {
            return self.renormalised_effective_value(d);
        }
        assert!(
            !self.an_internal_equal_dimension(d),
            "slot 156 of a d node with an equal distance handler (0x46edb0) writes the dimension data: the caller must \
             use load_into_bond_writes (task B.4, part r)"
        );
        let node = &self.d_nodes[d];
        let (e1, e2) = (self.bonds[node.bonds[0]].g_node, self.bonds[node.bonds[1]].g_node);
        let ev = d_node_effective_value(
            &node.data,
            CircleRoot(node.circle_roots[1]),
            &self.value_in_view(e1),
            &self.value_in_view(e2),
            self.bond_globals().linear,
        );
        (ev.valid, ev.value)
    }

    /// D node slot 156 (`effective_value(&t, &v, null, null)`) of `d` with its writes: the result and the value.
    /// [`Self::equal_distance_effective_value`] (0x46edb0) for a d node with an equal distance handler (+288) that is
    /// not renormalised, else [`Self::d_effective_value`]. O(log n) in the renormalised d nodes, plus the handler.
    ///
    /// # Panics
    ///
    /// For a d node with its own loader (`has_own_loader`: a MIDPOINT or a star d node), whose slot 156 the
    /// port does not have (task B.4), and for the panics of the two slots.
    pub fn d_effective_value_writes(&mut self, d: Id<DNode>) -> (bool, f64) {
        assert!(
            !self.has_own_loader(d),
            "d node slot 156 (effective_value) of a MIDPOINT or of a star d node comes with task B.4"
        );
        if self.an_internal_equal_dimension(d) && !self.split_nodes.renormalised.contains_key(&d) {
            self.equal_distance_effective_value(d)
        } else {
            self.d_effective_value(d)
        }
    }

    /// The result of the loader of `h` with no write: slot 156 with no write ([`Self::d_effective_value`]) and the own
    /// data for +16. O(log n) in the renormalised d nodes.
    ///
    /// # Panics
    ///
    /// With a value, for a d node whose loader writes ([`Self::loader_writes`]).
    pub(crate) fn loader_reads(&self, h: Id<Bond>, with_value: bool) -> LoaderWrites {
        let d = self.bonds[h].d_node;
        assert!(
            !with_value || !self.loader_writes(d),
            "the loader (0x682450) of a renormalised d node (slot 170, 0x401180) or of a d node with an equal distance \
             handler (slot 156, 0x46edb0) writes the system: the caller must use load_into_bond_writes (task B.4, part \
             r)"
        );
        let own = self.d_nodes[d].data;
        let effective = (with_value && !self.has_own_loader(d)).then(|| self.d_effective_value(d));
        LoaderWrites {
            bond: h,
            with_value,
            effective,
            own,
            owner: d,
            data: own,
        }
    }

    /// The writes of `DCM2_d_node::load_into_bond(b, h, null, with_value)` (0x682450) of the bond `h`, in the order of
    /// the original. The result goes to [`Self::load_written_into_bond`]. O(log n) in the renormalised d nodes, plus
    /// the root function.
    ///
    /// Without a value, and for a d node with its own loader, there is no write. With a value:
    ///
    /// 1. Slot 156: [`Self::equal_distance_effective_value`] for a d node with an equal distance handler (+288), else
    ///    [`Self::d_effective_value`].
    /// 2. The own dimension data goes to the result for the constructor of the bond data.
    /// 3. Slot 170: [`Self::compute_dimension_data`]. The data of its d node goes to the result.
    ///
    /// Refer to the module doc for the limits.
    ///
    /// # Panics
    ///
    /// For an end with no cache (a part child) of a d node with an equal distance handler that is not renormalised
    /// (task K.3), and for the panics of the
    /// slots.
    pub fn load_into_bond_writes(&mut self, h: Id<Bond>, with_value: bool) -> LoaderWrites {
        let d = self.bonds[h].d_node;
        if !with_value || !self.loader_writes(d) {
            return self.loader_reads(h, with_value);
        }
        // Slot 156 of a renormalised d node records the reads of a part child (`measured_value_reads`). The reads of
        // the equal distance handler are not measured.
        let no_cache = (self.d_nodes[d].bonds.iter()).any(|&x| self.geometry(self.bonds[x].g_node).frustum_reads);
        assert!(
            self.split_nodes.renormalised.contains_key(&d) || !no_cache,
            "the writes of the loader (0x682450) of a d node with an end with no cache (0x5b4110) come with task K.3"
        );
        let effective = self.d_effective_value_writes(d);
        let own = self.d_nodes[d].data;
        let owner = self.compute_dimension_data(d);
        LoaderWrites {
            bond: h,
            with_value,
            effective: Some(effective),
            own,
            owner,
            data: self.d_nodes[owner].data,
        }
    }

    /// Return the result of [`Self::load_into_bond_writes`] for `h`, after a check that it is the result of the writes
    /// of `h` with the same `with_value`, and that the data of slot 170 did not change after the writes. O(1).
    ///
    /// # Panics
    ///
    /// If the result is of a different bond or of a different `with_value`, or if a write changed the data of slot
    /// 170 between the writes and the load (for example the writes of a second bond: refer to the module doc).
    pub(crate) fn checked_loader_writes(&self, h: Id<Bond>, with_value: bool, w: &LoaderWrites) -> LoaderWrites {
        assert!(
            w.bond == h && w.with_value == with_value,
            "the loader writes of the bond {:?} (with_value {}) go to the load of the bond {h:?} (with_value \
             {with_value})",
            w.bond,
            w.with_value
        );
        assert!(
            self.d_nodes[w.owner].data == w.data,
            "a write changed the dimension data of slot 170 of the bond {h:?} between the writes and the load of the \
             bond: the order of the loads of the original is not kept (task B.4, part r)"
        );
        *w
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::NodeList;
    use crate::system::nodes::Geometry;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A system with the lines 1 and 2, the point 3, and the part child of the line 1 (no cache).
    fn lines_and_part_child(d2: [f64; 2]) -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], d2));
        app.shapes.insert(3, Shape::Point([2.0, 3.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let bonds = s.bond_lists.insert(NodeList::new());
        let child = s.insert_g_node(Geometry::part_copy_of(s.geometry(g[0])), bonds);
        s.g_nodes[child].part_parent = Some(g[0]);
        s.g_nodes[g[0]].part_children.push(child);
        s.app.take_log();
        (s, [child, g[1], g[2]])
    }

    #[test]
    fn the_measured_value_reads_of_a_part_child_follow_the_branches() {
        let (mut s, [child, line, point]) = lines_and_part_child([1.0, 0.0]);
        let (p, d) = ("line_point(1)", "line_direction(1)");
        // A point and a line: the direction, then the base point of the line.
        s.measured_value_reads(ConstraintKind::DISTANCE, point, child);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d, p]);
        // Two parallel lines: the two directions, then the base points of g2 and of g1.
        s.measured_value_reads(ConstraintKind::DISTANCE, child, line);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d, p]);
        // An angle reads only the directions.
        s.measured_value_reads(ConstraintKind::ANGLE, line, child);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), [d]);
        // Two lines with no cache at a geometry with a cache: nothing.
        s.measured_value_reads(ConstraintKind::DISTANCE, line, point);
        s.send_frustum_reads();
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn two_lines_that_are_not_parallel_read_no_base_point() {
        let (mut s, [child, line, _]) = lines_and_part_child([0.0, 1.0]);
        s.measured_value_reads(ConstraintKind::DISTANCE, child, line);
        s.send_frustum_reads();
        assert_eq!(s.app.take_log(), ["line_direction(1)"]);
    }
}
