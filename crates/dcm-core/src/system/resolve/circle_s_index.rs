//! The circle node of the s index (task G.7, part g): the loader `DCM2_d_node::load_into_bond(b, h, c, with_value)`
//! (d node slot 326, 0x682450) with the node c of the bond, and the d node value `DCM2_d_node::solved_value`
//! (d node slot 95, 0x400f60). `DCM2_g_node::calculate_s_index` (0x90fa80) gives the node of the bond as c.

use dcm_frustum::app::Application;

use super::is_circle;
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The bit of d node +296 with which the sign of the value follows the root of chirality 1.
const ROOT_SIGN: u32 = 4;

impl<F: Application> System<F> {
    /// The value of a d node: `DCM2_d_node::solved_value()` (d node slot 95, 0x400f60). O(1).
    ///
    /// The original reads these items before the dimension data. Each item has the value of the base class for a d
    /// node of the port:
    ///
    /// - The pointer +288 is null.
    /// - Slot 82 (`prune_angle_component`, 0x3fe240) gives `false`.
    /// - The variable g node (+128) is null.
    /// - Slot 254 (`an_interp_d_node`, 0x2878c0) gives `false`.
    ///
    /// Thus the value is `DCM2_dimension_data::value` of the dimension data (slot 40): 0.0 for a constraint with no
    /// value. With the bit 4 of +296, the value changes its sign (`xorpd` with the mask at 0xb872a0) if the root of
    /// chirality 1 of the dimension data (`DCM2_dimension_data::root(1)`) is not 1.
    #[must_use]
    pub fn solved_value(&self, d: Id<DNode>) -> f64 {
        // An internal distance has its handler at +288: slot 2 of the handler (0x46ed70) gives the size.
        if self.an_internal_equal_distance(d) {
            return self.equal_distance_handler_size(d);
        }
        let node = &self.d_nodes[d];
        let value = node.data.value();
        if node.flags & ROOT_SIGN == 0 || node.data.root(1) == 1 {
            value
        } else {
            -value
        }
    }

    /// Load a bond into the bond data with the node of the bond: `DCM2_d_node::load_into_bond(b, h, c, with_value)`
    /// (d node slot 326, 0x682450), with c the g node of `h`. The result is the bond data and the result of
    /// `effective_value`. O(1).
    ///
    /// For a node that is not a circle, the bond is the bond of [`Self::load_into_bond`] with a null node. For a
    /// circle (the types 2 and 12, decompiled lines 199 to 226), the code also writes these values:
    ///
    /// 1. +129 is 1. But if the identity class of c (+144) is more than 0 and is the class of the node of `h`, +129
    ///    is `DCM2_h_node::to_circle_centre(h)` (0x61dce0). Here c is the node of `h`, thus only `+144 > 0` decides.
    /// 2. With `with_value`: +88 is the result of `effective_value`, +72 is +64, and +80 is [`Self::solved_value`].
    ///    If +129 is 0, +64 is also +80.
    ///
    /// The circle path does not go through the ellipse test of the null node, but c is the node of `h`. Thus the
    /// geometry that moves is the circle c, and the result of [`Self::load_into_bond`] is the same.
    ///
    /// # Panics
    ///
    /// As [`Self::load_into_bond`], and as [`Self::to_circle_centre`] for a star type of a circle (task B.4).
    #[must_use]
    pub fn load_into_bond_of_node(&self, h: Id<Bond>, with_value: bool) -> (BondData<'_>, bool) {
        self.load_into_bond_with_node(h, self.bonds[h].g_node, with_value)
    }

    /// Load a bond into the bond data with the node `c`: `DCM2_d_node::load_into_bond(b, h, c, with_value)` (d node
    /// slot 326, 0x682450). The geometry that moves is the geometry of the node of `h`, also if that node is not
    /// `c`. O(1).
    ///
    /// For a node `c` that is not a circle, the bond is the bond of [`Self::load_into_bond`]. For a circle `c`, +129
    /// is 1, but if the identity class of `c` (+144) is more than 0 and is the class of the node of `h`, +129 is
    /// `DCM2_h_node::to_circle_centre(h)` (0x61dce0). With `with_value`, the values of
    /// [`Self::load_into_bond_of_node`] follow.
    ///
    /// `DCM2_variable_circle_set_g_g_g_root` (0x9474c0) gives the circle as `c`. Measured with `gdb` in
    /// `x2_comsol_model1` (step 762): the bond of the centre point with a COINCIDENT to a line gets +129 = 1, and the
    /// two bonds of the circle get 0.
    ///
    /// # Panics
    ///
    /// As [`Self::load_into_bond_of_node`].
    #[must_use]
    pub fn load_into_bond_with_node(&self, h: Id<Bond>, c: Id<GNode>, with_value: bool) -> (BondData<'_>, bool) {
        let (mut b, ok) = self.load_into_bond(h, with_value);
        if !is_circle(self.geometry(c).kind) {
            return (b, ok);
        }
        let class = self.g_nodes[c].identity_class;
        let own = self.bonds[h].g_node;
        b.to_centre = !(class > 0 && self.g_nodes[own].identity_class == class) || self.to_circle_centre(h);
        if with_value {
            b.value_valid = ok;
            b.effective_value = b.value;
            b.solved_value = self.solved_value(self.bonds[h].d_node);
            if !b.to_centre {
                b.value = b.solved_value;
            }
        }
        (b, ok)
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::construct::bond::BondData;
    use crate::model::arena::Id;
    use crate::model::geometry::GeometryValue;
    use crate::resolve::s_index::SIndexCase;
    use crate::system::System;
    use crate::system::nodes::{Bond, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// Add a geometry node with its cached value.
    fn add(s: &mut System<TestApp>, app: usize, shape: Shape) -> Id<GNode> {
        s.app.shapes.insert(app, shape);
        let g = s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node");
        s.geometry_mut(g).cached = Some(match shape {
            Shape::Point(p) => GeometryValue::Point {
                position: Vec2::new(p[0], p[1]),
            },
            Shape::Line(p, d) => GeometryValue::Line {
                point: Vec2::new(p[0], p[1]),
                direction: Vec2::new(d[0], d[1]),
            },
            Shape::Circle(c, r) => GeometryValue::Circle {
                centre: Vec2::new(c[0], c[1]),
                radius: r,
            },
            Shape::Ellipse(..) => unreachable!("the circle tests add no ellipse"),
        });
        g
    }

    /// A circle with a CONCENTRIC bond to a point and a TANGENT bond to a line. The result is the system, the circle,
    /// and the bonds of the circle in the order of the two constraints.
    fn circle() -> (System<TestApp>, Id<GNode>, [Id<Bond>; 2]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let c = add(&mut s, 1, Shape::Circle([1.0, 2.0], 1.5));
        let p = add(&mut s, 2, Shape::Point([1.0, 2.0]));
        let l = add(&mut s, 3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let mut bonds = Vec::new();
        for (app, other, kind) in [(10, p, DType::Concentric), (11, l, DType::Tangent)] {
            s.app.dimensions.insert(app, (kind, 0.0));
            let d = s.add_d(AppPtr::from_addr(app), c, other).expect("add_d gives a node");
            s.d_nodes[d].rows = 1;
            let h = s.d_nodes[d].bonds[0];
            assert_eq!(s.bonds[h].g_node, c);
            bonds.push(h);
        }
        (s, c, [bonds[0], bonds[1]])
    }

    #[test]
    fn the_solved_value_follows_the_root_with_the_bit_4() {
        let (mut s, _, [_, h]) = circle();
        let d = s.bonds[h].d_node;
        assert_eq!(s.solved_value(d).to_bits(), 0.0_f64.to_bits());
        s.app.dimensions.insert(12, (DType::Distance, 2.5));
        let (q, l) = (s.bonds[h].g_node, s.other_node(h));
        let d = s.add_d(AppPtr::from_addr(12), q, l).expect("add_d gives a node");
        assert_eq!(s.solved_value(d), 2.5);
        s.d_nodes[d].flags |= 4;
        s.d_nodes[d].data.roots[1] = 2;
        assert_eq!(s.solved_value(d), -2.5);
        s.d_nodes[d].data.roots[1] = 1;
        assert_eq!(s.solved_value(d), 2.5);
    }

    #[test]
    fn a_circle_node_writes_the_byte_to_the_centre_and_the_values() {
        let (mut s, c, [concentric, tangent]) = circle();
        // With no identity class, +129 is 1 and the value stays.
        let (b, ok) = s.load_into_bond_of_node(tangent, true);
        assert!(ok && b.to_centre && b.value_valid);
        assert_eq!(b.effective_value.to_bits(), b.value.to_bits());
        assert_eq!(b.solved_value.to_bits(), 0.0_f64.to_bits());
        // With a class, the TANGENT bond is not to the centre, thus +64 becomes the solved value.
        s.g_nodes[c].identity_class = 1;
        let (b, _) = s.load_into_bond_of_node(tangent, true);
        assert!(!b.to_centre);
        assert_eq!(b.value.to_bits(), b.solved_value.to_bits());
        let (b, _) = s.load_into_bond_of_node(concentric, true);
        assert!(b.to_centre);
        // Without the value, only +129 changes. The constructor of the bond data writes 1 to +129.
        let (b, _) = s.load_into_bond_of_node(tangent, false);
        let (plain, _) = s.load_into_bond(tangent, false);
        assert!(!b.to_centre && plain.to_centre);
        assert_eq!(BondData { to_centre: true, ..b }, plain);
    }

    /// The circle of [`circle`] with its two bonds active, the CONCENTRIC bond with two rows, and the partners at
    /// (1, 0.5) and on a line with the direction (0.6, 0.8).
    fn circle_in_the_heap() -> (System<TestApp>, Id<GNode>) {
        let (mut s, c, [concentric, tangent]) = circle();
        let d = s.bonds[concentric].d_node;
        s.d_nodes[d].rows = 2;
        let (p, l) = (s.other_node(concentric), s.other_node(tangent));
        s.geometry_mut(p).cached = Some(GeometryValue::Point {
            position: Vec2::new(1.0, 0.5),
        });
        s.geometry_mut(l).cached = Some(GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction: Vec2::new(0.6, 0.8),
        });
        s.g_nodes[c].bond_counts.0[0] = 2;
        s.g_nodes[c].identity_class = 1;
        (s, c)
    }

    #[test]
    fn a_variable_circle_gives_its_geometry_to_the_solver() {
        // The CONCENTRIC is to the centre and the two bonds have 3 rows: `s_index_from_two_non_rigid` gives the case
        // 3 with 1.0, as measured in `c8_radius_drag`.
        let (s, c) = circle_in_the_heap();
        assert!(s.a_variable_circle(c));
        let index = s.calculate_s_index(c);
        assert_eq!(index.case, SIndexCase::VALUE);
        assert_eq!(index.value.to_bits(), 1.0_f64.to_bits());
    }

    #[test]
    fn a_circle_that_is_not_variable_keeps_the_rigid_solver() {
        let (mut s, c) = circle_in_the_heap();
        s.g_nodes[c].freedoms = 2;
        assert!(!s.a_variable_circle(c));
        // The singular vectors are (0, 1) from the point to the centre, and (0.8, −0.6) normal to the line.
        let index = s.calculate_s_index(c);
        assert_eq!(index.case, SIndexCase::VALUE);
        assert_eq!(index.value.to_bits(), 0.8_f64.to_bits());
    }

    #[test]
    fn a_node_that_is_not_a_circle_gives_the_bond_of_the_null_node() {
        let (s, _, [concentric, _]) = circle();
        let pair = s.bonds[concentric].pair.expect("a bond of a d node has a pair");
        let (b, ok) = s.load_into_bond_of_node(pair, true);
        let (plain, plain_ok) = s.load_into_bond(pair, true);
        assert_eq!((b, ok), (plain, plain_ok));
    }
}
