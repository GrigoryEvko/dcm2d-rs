//! The bonds of the star d nodes of a MIDPOINT (task B.4, part d): the loader and the effective value.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::construct::bond::BondData;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// `DCM2_gm_distance_to_point(p, g)` (0x5c2ec0) for a point and a line in the present view. O(1).
///
/// - A point: `v = q − p` with q from slot 50 `point_value(true)`, then `sqrt(v % v)`.
/// - A line: `|(p − b) × u|` with b from slot 51 `line_base_point(true)` and u from slot 52 `line_direction(true,
///   true)`.
///
/// # Panics
///
/// For a geometry that is not a point or a line (the circles and the curves are not on the path of a midpoint).
#[must_use]
pub fn gm_distance_to_point(p: Vec2, g: &BondGeometry, ctx: &ViewContext) -> f64 {
    match g.kind {
        GeometryKind::POINT => {
            let v = g.value(ctx) - p;
            d3u::maths::sqrt(v.dot(v))
        }
        GeometryKind::LINE => {
            let u = g.line_direction(ctx, true, true);
            let b = g.line_base_point(ctx);
            (p - b).cross(u).abs()
        }
        kind => panic!("DCM2_gm_distance_to_point (0x5c2ec0) of the type {kind} for a midpoint comes with task B.4"),
    }
}

impl<F: Application> System<F> {
    /// The star g node of a star d node.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node.
    fn star_of_star_d(&self, d: Id<DNode>) -> Id<GNode> {
        self.star_of_d(d)
            .expect("a star d node has its star at its second bond")
    }

    /// `DCM2_midstar_d_node::midstar_dimension_data()` (slots 298 and 301, 0x6e35e0): slot 40 of the MIDPOINT d node
    /// that made the star (+552 of the star), that is its dimension data. O(1).
    #[must_use]
    pub fn midstar_dimension_data(&self, d: Id<DNode>) -> DimensionData {
        let star = self.star_of_star_d(d);
        let origin = self.g_nodes[star].star.as_ref().expect("the star has its data").origin;
        self.d_nodes[origin].data
    }

    /// `DCM2_midstar_d_node::effective_value(&type, &value, null, null)` (slot 156, 0x6e44c0). The result is the type
    /// and the value. The original also returns `true`. O(1).
    ///
    /// The type is the type of the d node. `MIDSTAR_CEN` gives 0.0. `MIDSTAR_END` gives the distance from the centre
    /// (slot 50 `point_value(true)` of the geometry of slot 281, `star_third_node`) to the other end (slot 277,
    /// `star_partner` of the end of the first bond): [`gm_distance_to_point`].
    #[must_use]
    pub fn midstar_effective_value(&self, d: Id<DNode>) -> (ConstraintKind, f64) {
        let kind = self.d_nodes[d].kind;
        if kind == ConstraintKind::MIDSTAR_CEN {
            return (kind, 0.0);
        }
        let star = self.star_of_star_d(d);
        let own = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let other = self
            .star_partner_of(star, own)
            .expect("the end of a MIDSTAR_END d node is an end of its star");
        let view = self.bond_globals().view;
        let centre = self.bond_geometry(self.star_third_node(star)).value(&view);
        (kind, gm_distance_to_point(centre, &self.bond_geometry(other), &view))
    }

    /// `DCM2_midstar_d_node::load_into_bond(b, h, g, with_value)` (slot 326, 0x682ed0). The result is the bond and
    /// `true`. O(1).
    ///
    /// First `DCM2_star_d_node::load_into_bond` (0x682c30):
    ///
    /// 1. With `with_value` (the type is not 40): slot 156 ([`Self::midstar_effective_value`]) gives the value v.
    /// 2. For the centre d node (its end is the end of the third star d node, +544): the bond `DCM2_bond_data(g3,
    ///    gact, goth, dd)` (0x2bc3c0). For an end d node: the bond `(end, the other end, g3, dd)`, then +40 becomes
    ///    `gact == end`. dd is [`Self::midstar_dimension_data`]. The constructor writes +40 = 1 and the value 0.0.
    /// 3. +124 = `n_constraints`, +121 = slot 304 and +122 = slot 303 (both `prune_angle_component`, 0x3fe240, which
    ///    gives 0), +241 = 0, +92 = the type, and +64 = v (0.0 without `with_value`). Slot 132 of a midpoint star
    ///    (`symmetry_star`) is null, thus +242 does not change.
    ///
    /// Then, with `with_value`: +88 = 1, and +64 = +72 = the distance from the centre (slot 169 `value(true)`) to the
    /// partner (+8) ([`gm_distance_to_point`]). +16 = slot 40, the data of the star d node. Without `with_value`:
    /// +16 = slot 40, and `set_root` with root 1 of dd. Last, +129 = 1 and +264 = dd.
    pub(crate) fn load_midstar_into_bond(&self, h: Id<Bond>, with_value: bool) -> (BondData<'_>, bool) {
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind;
        let value = if with_value {
            self.midstar_effective_value(d).1
        } else {
            0.0
        };
        let star = self.star_of_star_d(d);
        let own = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let centre = self.star_third_node(star);
        let gact = self.gact_node(star);
        let dd = self.midstar_dimension_data(d);
        let globals = self.bond_globals();
        let geometry = |g: Id<GNode>| Some(self.bond_geometry(g));
        let mut b = if centre == own {
            BondData::new(
                geometry(centre),
                geometry(gact),
                Some(dd),
                true,
                0.0,
                geometry(self.goth_node(star)),
                globals,
            )
        } else {
            let other = self
                .star_partner_of(star, own)
                .expect("the end of a MIDSTAR_END d node is an end of its star");
            let mut b = BondData::new(
                geometry(own),
                geometry(other),
                Some(dd),
                true,
                0.0,
                geometry(centre),
                globals,
            );
            b.order = gact == own;
            b
        };
        b.n_constraints = self.d_rows(d);
        b.distance_part = false;
        b.angle_part = false;
        b.offset_offset = false;
        b.kind = kind;
        b.value = value;
        b.dimension = Some(self.d_nodes[d].data);
        if with_value {
            let view = globals.view;
            let at = self.bond_geometry(centre).value(&view);
            let distance = gm_distance_to_point(at, b.fixed(), &view);
            b.value_valid = true;
            b.value = distance;
            b.effective_value = distance;
        } else {
            b.set_root(dd.root(1));
        }
        b.to_centre = true;
        b.midstar_dimension = Some(dd);
        (b, true)
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::midpoint;
    use super::*;

    #[test]
    fn the_distance_to_a_point_and_to_a_line() {
        use crate::model::geometry::GeometryValue;
        let ctx = ViewContext {
            state: crate::model::view::ApplyState(0),
            angular: 1.0e-10,
            epsilon: 1.0e-10,
            renorm: false,
        };
        let point = BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(3.0, 4.0),
            },
        );
        let line = BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(1.0, 0.0),
                direction: Vec2::new(2.0, 0.0),
            },
        );
        assert_eq!(gm_distance_to_point(Vec2::ZERO, &point, &ctx), 5.0);
        assert_eq!(gm_distance_to_point(Vec2::new(3.0, -2.0), &line, &ctx), 2.0);
    }

    #[test]
    fn the_end_bond_has_the_distance_from_the_centre_to_the_other_end() {
        let (mut s, g, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let ds = s.g_nodes[star].star.as_ref().expect("the star has its data").d_nodes;
        let d2 = ds[1].expect("three star d nodes");
        let (b, ok) = s.load_midstar_into_bond(s.d_nodes[d2].bonds[0], true);
        assert!(ok);
        // The centre (1, 2) and the other end (0, 0).
        assert_eq!(b.value, d3u::maths::sqrt(5.0));
        assert_eq!(b.effective_value, b.value);
        assert_eq!(s.midstar_effective_value(d2).1, b.value);
        assert!(!b.order, "gact is g1, not the end g2");
        let (fixed, third) = (b.fixed.expect("a partner"), b.third.expect("a third end"));
        assert_eq!(
            (fixed.value, third.value),
            (s.bond_geometry(g[0]).value, s.bond_geometry(g[2]).value)
        );
        assert_eq!(b.midstar_dimension, Some(s.d_nodes[d].data));
    }

    #[test]
    fn the_centre_bond_has_the_two_ends_and_no_value() {
        let (mut s, g, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let d3 = s.g_nodes[star].star.as_ref().expect("the star has its data").d_nodes[2].expect("three");
        let (b, _) = s.load_midstar_into_bond(s.d_nodes[d3].bonds[0], false);
        assert_eq!(b.kind, crate::model::kinds::ConstraintKind::MIDSTAR_CEN);
        assert_eq!(b.value, 0.0);
        assert!(b.order && b.to_centre);
        let (fixed, third) = (b.fixed.expect("a partner"), b.third.expect("a third end"));
        assert_eq!(
            (fixed.value, third.value),
            (s.bond_geometry(g[0]).value, s.bond_geometry(g[1]).value)
        );
    }
}
