//! The circle node of the s index (task G.7, part g): the loader `DCM2_d_node::load_into_bond(b, h, c, with_value)`
//! (d node slot 326, 0x682450) with the node c of the bond, and the d node value `DCM2_d_node::solved_value`
//! (d node slot 95, 0x400f60). `DCM2_g_node::calculate_s_index` (0x90fa80) gives the node of the bond as c.

use dcm_frustum::app::Application;

use super::{is_circle, not_in_slice};
use crate::construct::bond::BondData;
#[cfg(doc)]
use crate::construct::dispatch::ZeroRadius;
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::resolve::s_index::{SIndex, SIndexCase};
use crate::system::System;
use crate::system::compute::LoaderWrites;
use crate::system::local_subdiagram::new_local_subdiagram_of_kind;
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
    /// - Slot 82 (`prune_angle_component`, 0x3fe240) gives `false`. Slot 82 of a `DCM2_renormalise_d_node`
    ///   (`renormalised`, 0x3fe3a0) gives `true`: the value is then the value of slot 156 (`effective_value`,
    ///   [`Self::renormalised_effective_value`]). Measured with `gdb` in the CAD model of the seed 675: two
    ///   renormalised ANGLEs of the system dimension list give their measure 1.5848799026177567 in `find_angles`.
    /// - The variable g node (+128, [`Self::v_variable_g`]): with a variable, the value is the value of the variable
    ///   (`DCM2_variable_g_node::value`, 0xb7d720) if slot 204 (`angle(false)`, 0x3fe120: the types 1, 4, 5, and 63)
    ///   is true or the type is 25, 31, or 46 (the clear bits of 0xFFFFBFFF7DFFFFFF). Else it is
    ///   `DCM2_variable_g_node::distance_value` (0xb7d740): the value of the variable, negated if the start sign of
    ///   the variable is 1. The other tests of `distance_value` (the cf node +528, `variable_v` is a d node, slot 105
    ///   `an_angle` is false, and the type mask) are true for the d node of a variable.
    /// - Slot 254 (`an_interp_d_node`, 0x2878c0) gives `false`.
    ///
    /// Thus a d node with no variable has the value `DCM2_dimension_data::value` of the dimension data (slot 40): 0.0
    /// for a constraint with no value. With the bit 4 of +296, the value changes its sign (`xorpd` with the mask at
    /// 0xb872a0) if the root of chirality 1 of the dimension data (`DCM2_dimension_data::root(1)`) is not 1.
    ///
    /// The dimension data of a d node with a variable can have a different value: `undo_evaluation` sends the
    /// `variable_new_value` of the variable, but does not write the dimension data. Found in the CAD model of the
    /// seed 12358 (size 30): after `DCM_UNDO_TO_PREVIOUS`, `degree_of_singularity` finds the two DISTANCE d nodes of
    /// the variables 58 and 59 satisfied with the values of the variables.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::renormalised_effective_value`].
    #[must_use]
    pub fn solved_value(&self, d: Id<DNode>) -> f64 {
        // An internal distance has its handler at +288: slot 2 of the handler (0x46ed70) gives the size.
        if self.an_internal_equal_distance(d) {
            return self.equal_distance_handler_size(d);
        }
        let node = &self.d_nodes[d];
        let value = if self.split_nodes.renormalised.contains_key(&d) {
            self.renormalised_effective_value(d).1
        } else if let Some(v) = self.v_variable_g(crate::system::nodes::VNode::D(d)) {
            let value = crate::system::variables::variable_g_value_of(&self.g_nodes[v], self.globals.apply_state)
                .expect("the variable g node (+128) of a d node has a value");
            let plain = matches!(node.kind.0, 1 | 4 | 5 | 63 | 25 | 31 | 46);
            let g = &self.g_nodes[v];
            let start_sign = match (&g.public_variable, &g.variable) {
                (Some(public), _) => public.start_sign,
                (None, Some(chain)) => chain.start_sign,
                (None, None) => 0,
            };
            if !plain && start_sign == 1 { -value } else { value }
        } else {
            node.data.value()
        };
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
        let w = self.loader_reads(h, with_value);
        self.load_written_into_bond_with_node(h, c, with_value, &w)
    }

    /// [`Self::load_into_bond_with_node`] after the writes of the loader ([`Self::load_into_bond_writes`]), with
    /// their result `w`: the steps of [`Self::load_written_into_bond`], then the values of a circle node. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::load_written_into_bond`] and [`Self::load_into_bond_of_node`].
    #[must_use]
    pub fn load_written_into_bond_with_node(
        &self,
        h: Id<Bond>,
        c: Id<GNode>,
        with_value: bool,
        w: &LoaderWrites,
    ) -> (BondData<'_>, bool) {
        let (mut b, ok) = self.load_written_into_bond(h, with_value, w);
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

    /// The case 3 of the bond count in `DCM2_g_node::calculate_s_index` (decompiled lines 665 to 775). `h` gives
    /// the bonds from the top of the stack (`*src[1]`, `src[1][1]`, and `src[1][2]`). O(1) plus the s index.
    ///
    /// 1. A node of the type 3 (an ellipse) gives the case 4 (2.0).
    /// 2. The three loads `load_into_bond(b, h, g, true)` (d node slot 326, 0x682450) with the node `g`
    ///    ([`Self::load_into_bond_with_node`]). The code does not load the geometries again (refer to the case 2).
    ///    As in the case 2, the port does the writes of the three loaders first ([`Self::load_into_bond_writes`]: a
    ///    renormalised d node or an internal equal distance), then the three loads.
    /// 3. With the correct s indices: `add_support_relationships` of the three pairs (task K.5).
    /// 4. The solver of the three bonds ([`GeometrySolver::from_three`]) with the geometry of `g` (+208,
    ///    [`GeometrySolver::set_geometry`]), and [`GeometrySolver::s_index`] with `true`. The s index runs first on a
    ///    copy with [`ZeroRadius::Ask`], as in [`Self::variable_circle_set_g_g_g_root`]. The dimension data of the
    ///    bonds then go back to the d nodes ([`Self::store_bond_roots`]): the root of the three bonds can write a
    ///    root (`DCM2_r_cp_pp_l`).
    /// 5. The case 4 stays the case 4, with the value 2.0 of the constructor. The case 1 goes to the local
    ///    subdiagram of `g`. Each other case stays: without the correct s indices, `a_localised_solving_mode` is
    ///    `false`, thus `disconnector_s_index` does not run.
    ///
    /// The case 1 of the original (decompiled lines 727 to 745): `DCM2_local_subdiagram(system, g, +292, false,
    /// false)` (0x6839b0, [`new_local_subdiagram_of_kind`]) and `mark_resolved(&v, false)` (0x683c90,
    /// [`Self::local_mark_resolved`]) with v = 0.0. If the result is 1, v with `set_case_from_value` is the result.
    /// Else the result is `define_from_single_double(0.0)`, the case 3 with 0.0.
    ///
    /// Measured with `gdb` (0x58d7e3, 0x910044, 0x910b33, and 0x910b56): the bonds of `x2_comsol_model1` (step 762)
    /// are the centre with a COINCIDENT to a line (+129 = 1), the circle with a COINCIDENT to a point, and the circle
    /// with a TANGENT to a line. The s index of the solver is the case 1. The set bond type of the circle is 0. The
    /// local subdiagram has 2 members (the centre and the circle), 4 v records, 3 fixed neighbours, n = 3, and
    /// m = 3. `mark_resolved` gives 1 and 0x3fc822161b75eddd. The seven calls of `x2_comsol_circles` also give the
    /// case 1.
    ///
    /// # Panics
    ///
    /// For the correct s indices (task K.5), and as the functions of the steps.
    pub(crate) fn three_bond_s_index(&mut self, g: Id<GNode>, h: [Id<Bond>; 3]) -> SIndex {
        if self.geometry(g).kind == GeometryKind::ELLIPSE {
            return SIndex::new(SIndexCase::LARGE);
        }
        let writes = h.map(|x| self.load_into_bond_writes(x, true));
        let bonds = [0, 1, 2].map(|i| self.load_written_into_bond_with_node(h[i], g, true, &writes[i]).0);
        if self.globals.correct_s_indices_required {
            not_in_slice(
                "add_support_relationships of the s index of three bonds",
                0x90_ff89,
                "K.5",
            );
        }
        let [b0, b1, b2] = bonds;
        let mut solver = GeometrySolver::from_three(b0, b1, b2);
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        // The root of the s index asks the frustum (`allow_zero_radius` of the circle) only in one path of
        // `DCM2_r_cp_pp_l`: a first run on a copy tells if it needs the answer (refer to `ZeroRadius`).
        let s = self.run_asking_zero_radius(&mut solver, |i| self.bonds[h[i]].g_node, |x| x.s_index(true));
        // The bonds hold the dimension data of the d nodes: the root that `DCM2_r_cp_pp_l` writes goes back.
        let data = [0, 1, 2].map(|i| solver.bonds[i].dimension);
        for (x, d) in h.into_iter().zip(data) {
            self.store_bond_roots(x, d);
        }
        match s.case {
            SIndexCase::LARGE => SIndex::new(SIndexCase::LARGE),
            SIndexCase::NO_VALUE => {
                self.note_subdiagram();
                let mut sub =
                    new_local_subdiagram_of_kind(g, self.g_nodes[g].set_bond_type).with_simplex(self.simplex());
                let mut estimate = 0.0;
                let mut index = s;
                if self.local_mark_resolved(&mut sub, &mut estimate, false) == 1 {
                    index.value = estimate;
                    index.set_case_from_value();
                } else {
                    index.define_from_single_double(0.0);
                }
                index
            }
            _ => s,
        }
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
    use crate::model::kinds::GeometryKind;
    use crate::resolve::s_index::{SIndex, SIndexCase};
    use crate::system::System;
    use crate::system::local_subdiagram::new_local_subdiagram_of_kind;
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
            Shape::Ellipse(..) | Shape::Set(_) | Shape::Size(_) => {
                unreachable!("the circle tests add no ellipse, no set, and no size")
            }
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
        let (mut s, c) = circle_in_the_heap();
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

    /// A value from its bits.
    fn bits(x: u64) -> f64 {
        f64::from_bits(x)
    }

    /// The centre of the arc of `x2_comsol_model1`
    const CENTRE: [u64; 2] = [0x3ffc_f222_ef72_ddfa, 0x3ff0_ddf5_2fda_7577];
    /// The point on the arc of `x2_comsol_model1`
    const POINT: [u64; 2] = [0x3ffe_9ce4_ec1a_203e, 0x3ffa_5238_a6cd_fde4];
    /// The direction of the line through the centre of the arc of `x2_comsol_model1`
    const CENTRE_LINE: [u64; 2] = [0x3fc6_3a1a_7e0b_738c, 0x3fef_838b_8c81_1c18];

    /// The tangent line of `x2_comsol_model1`: its base point and its direction.
    fn model1_tangent() -> ([f64; 2], [f64; 2]) {
        ([2.0, 0.0], [bits(0x3fd8_d5ed_070e_f27b), bits(0x3fed_7e09_7861_bff4)])
    }

    /// The arc of `x2_comsol_model1` (step 762), with the values of the `gdb` measure of `DCM2_r_cp_pl_l`: the circle
    /// 1, its centre point 2 in the identity class of the circle, the line 3 through the centre, the tangent line 4
    /// (its base point and its direction), and the point 5 on the circle. The result is the system, the circle, and
    /// the bonds in the order of the s index: the centre to the line 3, the circle to the point 5, and the circle to
    /// the line 4.
    fn arc(tangent: ([f64; 2], [f64; 2])) -> (System<TestApp>, Id<GNode>, [Id<Bond>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let (c, p, v) = (CENTRE.map(bits), POINT.map(bits), CENTRE_LINE.map(bits));
        let circle = add(&mut s, 1, Shape::Circle(c, bits(0x3fe3_3333_3333_3333)));
        let centre = add(&mut s, 2, Shape::Point(c));
        let line = add(&mut s, 3, Shape::Line(c, v));
        let tangent = add(&mut s, 4, Shape::Line(tangent.0, tangent.1));
        let point = add(&mut s, 5, Shape::Point(p));
        let mut bond = |app: usize, kind: DType, x: Id<GNode>, y: Id<GNode>| {
            s.app.dimensions.insert(app, (kind, 0.0));
            let d = s.add_d(AppPtr::from_addr(app), x, y).expect("add_d gives a node");
            s.d_nodes[d].rows = 1;
            s.d_nodes[d].bonds[0]
        };
        let h = [
            bond(10, DType::Coincident, centre, line),
            bond(11, DType::Coincident, circle, point),
            bond(12, DType::Tangent, circle, tangent),
        ];
        s.g_nodes[circle].identity_class = 1;
        s.g_nodes[centre].identity_class = 1;
        (s, circle, h)
    }

    /// The text of the panic of `f`.
    fn panic_text(f: impl FnOnce()) -> String {
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f));
        *stop.expect_err("a panic").downcast::<String>().expect("a text")
    }

    #[test]
    fn the_three_bonds_of_the_arc_go_to_the_local_subdiagram() {
        // The tangent line of `x2_comsol_model1`: the root of the code 21981 is not −1, and |u2 · u3| > A gives the
        // case 1 of `s_cp_pp_l`.
        let (mut s, c, h) = arc(model1_tangent());
        let loaded = h.map(|x| s.load_into_bond_with_node(x, c, true).0);
        let rows = loaded.map(|b| (b.kind.0, b.to_centre, b.moving_kind.0));
        // The rows of the `gdb` measure at 0x58d7e3 (+92, +129, and +140).
        assert_eq!(rows, [(6, true, 0), (6, false, 2), (7, false, 2)]);
        // The CONCENTRIC of the circle and its centre, as in `x2_comsol_model1`. Without the concentric classes it is
        // not a set bond of the kind 0, thus the rows of the circle (4) are more than the limit 3 of the kind 0. The
        // walk fails, the subdiagram has no member, and the result is the case 3 with 0.0.
        let centre = s.bonds[h[0]].g_node;
        s.app.dimensions.insert(13, (DType::Concentric, 0.0));
        let concentric = s.add_d(AppPtr::from_addr(13), c, centre).expect("add_d gives a node");
        s.d_nodes[concentric].rows = 2;
        let index = s.three_bond_s_index(c, h);
        assert_eq!((index.case, index.value.to_bits()), (SIndexCase::VALUE, 0));
        // With the concentric classes, the walk goes through the CONCENTRIC to the centre.
        s.g_nodes[c].classes[1] = 1;
        s.g_nodes[centre].classes[1] = 1;
        let mut sub = new_local_subdiagram_of_kind(c, s.g_nodes[c].set_bond_type);
        assert_eq!(sub.local_kind, Some(0));
        let mut estimate = 0.0;
        assert_eq!(s.local_mark_resolved(&mut sub, &mut estimate, false), 1);
        let shape = (sub.n, sub.m, sub.side, sub.g.len(), sub.v.len(), sub.fixed.len());
        assert_eq!(shape, (3, 3, 3, 2, 4, 3));
        assert_eq!((sub.g[0].node, sub.g[1].node), (centre, c));
        // The rank test restores the geometries, thus the case 1 of the solver gives the same estimate again.
        let index = s.three_bond_s_index(c, h);
        assert_eq!(index.value.to_bits(), estimate.to_bits());
        let mut expected = SIndex::new(SIndexCase::NO_VALUE);
        expected.value = estimate;
        expected.set_case_from_value();
        assert_eq!(index, expected);
    }

    #[test]
    fn a_bond_of_a_different_node_keeps_its_geometry_that_moves() {
        let (mut s, c, [centre, point, _]) = arc(model1_tangent());
        let p = s.bonds[centre].g_node;
        assert_ne!(p, c);
        // The bond of the centre point with the circle as c: the point moves, and with the identity class of the
        // circle the code reads `to_circle_centre`, which is `true` for a node that is not a circle.
        let (b, ok) = s.load_into_bond_with_node(centre, c, true);
        let (plain, plain_ok) = s.load_into_bond(centre, true);
        assert_eq!(ok, plain_ok);
        assert_eq!(b.moving, plain.moving);
        assert_eq!(b.moving_kind, GeometryKind::POINT);
        assert!(b.to_centre && b.value_valid == ok);
        assert_eq!(b.solved_value.to_bits(), 0.0_f64.to_bits());
        // A point in a different identity class: +129 is 1 without `to_circle_centre`.
        s.g_nodes[p].identity_class = 2;
        assert!(s.load_into_bond_with_node(centre, c, false).0.to_centre);
        // The bond of the circle to the point 5 with the circle class: `to_circle_centre` of a COINCIDENT is `false`.
        assert!(!s.load_into_bond_with_node(point, c, true).0.to_centre);
        // The centre point as c (not a circle): the bond of the null node.
        assert_eq!(
            s.load_into_bond_with_node(point, p, true),
            s.load_into_bond(point, true)
        );
    }

    #[test]
    fn the_three_bonds_with_a_renormalised_d_node_use_the_writes_of_the_loader() {
        // The TANGENT becomes a renormalised d node in a ring of one: its loader writes the system (slot 170), thus
        // the load with no writes stops.
        let (mut s, c, h) = arc(model1_tangent());
        let d = s.bonds[h[2]].d_node;
        let ring = crate::system::split_off::Renormalised {
            partner: d,
            marker: None,
            active: true,
        };
        s.split_nodes.renormalised.insert(d, ring);
        assert!(s.loader_writes(d));
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _ = s.load_into_bond_with_node(h[2], c, true);
        }));
        let text = *stop.expect_err("a panic").downcast::<&str>().expect("a text");
        assert!(text.contains("the caller must use load_into_bond_writes"), "{text}");
        // The s index does the writes first. Slot 156 of the renormalised d node gives the measure of its ends, not the
        // value 0 of its data, thus the value is not the value of the plain TANGENT.
        let index = s.three_bond_s_index(c, h);
        assert_eq!(index.case, SIndexCase::VALUE);
        let (mut plain, _, _) = arc(model1_tangent());
        assert_ne!(index, plain.three_bond_s_index(c, h));
    }

    #[test]
    fn a_root_of_minus_one_gives_the_case_0() {
        // A tangent line through the point, perpendicular to the line of the centre: u2 · u3 = 0 and k = 0, thus
        // L > |k| gives the root −1 (refer to `two_perpendicular_lines_through_the_point_give_minus_one` of
        // `construct::circle_three`), and the s index is the case 0. With the geometry of the bond 0 (a point), the
        // solver gives the case 1 with no root.
        let v = CENTRE_LINE.map(bits);
        let (mut s, c, h) = arc((POINT.map(bits), [v[1], -v[0]]));
        let index = s.three_bond_s_index(c, h);
        assert_eq!(index, SIndex::new(SIndexCase::NOT_RESOLVABLE));
        assert_eq!(index.value.to_bits(), (-1.0_f64).to_bits());
    }

    #[test]
    fn an_ellipse_with_three_bonds_gives_the_case_4() {
        let (mut s, c, h) = arc(model1_tangent());
        s.geometry_mut(c).kind = GeometryKind::ELLIPSE;
        assert_eq!(s.three_bond_s_index(c, h), SIndex::new(SIndexCase::LARGE));
    }

    #[test]
    fn the_correct_s_indices_of_three_bonds_stop() {
        let (mut s, c, h) = arc(model1_tangent());
        s.globals.correct_s_indices_required = true;
        let text = panic_text(|| {
            let _ = s.three_bond_s_index(c, h);
        });
        assert!(
            text.contains("add_support_relationships") && text.contains("K.5"),
            "{text}"
        );
    }

    /// The codes 22, 23, 28, and 29 give `define_from_single_double` of the value of the s index data of the node, which
    /// the local subdiagram of `determine_resolve_level` writes. The bonds do not count.
    #[test]
    fn the_code_23_gives_the_s_index_of_the_node() {
        let (mut s, c, _) = circle();
        s.g_nodes[c].resolvable_type = 23;
        s.g_nodes[c].s_index = bits(0x3fd8_7221_91a0_2d5f);
        let index = s.calculate_s_index(c);
        assert_eq!(
            (index.case, index.value.to_bits()),
            (SIndexCase::VALUE, 0x3fd8_7221_91a0_2d5f)
        );
        s.g_nodes[c].resolvable_type = 22;
        s.g_nodes[c].s_index = -0.5;
        assert_eq!(s.calculate_s_index(c).case, SIndexCase::NOT_RESOLVABLE);
        s.g_nodes[c].s_index = 1.75;
        let large = SIndex {
            value: 1.75,
            case: SIndexCase::LARGE,
        };
        assert_eq!(s.calculate_s_index(c), large);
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
