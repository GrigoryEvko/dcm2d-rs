//! The s index of a symmetric pair: `DCM2_g_node::calculate_symmetric_pair_s_index()` (0x91d3f0), the codes 8 and 9
//! of `calculate_s_index` (0x90fa80).

use dcm_frustum::app::Application;

use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::{GComp, TypeClass};

/// The d node type `COINCIDENT` (6) of `DCM2_type_class::constrained`
const COINCIDENT: i32 = 6;
/// The d node type `TANGENT` (7) of `DCM2_type_class::constrained`
const TANGENT: i32 = 7;
/// The d node type `SYMMETRY` (40): the star d node of a symmetry star
const SYMMETRY: i32 = 40;

impl<F: Application> System<F> {
    /// `DCM2_g_node::calculate_symmetric_pair_s_index()` (0x91d3f0): the s index value of the codes 8 and 9. O(b) in
    /// the active bonds of the two ends, and O(m·b) for the type classes.
    ///
    /// The stack of [`Self::get_symmetric_pair_bonds`] with `a3` = (+288 ≠ 9) and `a4` = `false`, and the last type
    /// 40 d node D of the active bonds of `g`:
    ///
    /// - Two bonds: `symmetric_pair_two_bond_s_index` (the decompiled lines 69 thru 240). A partner (the other node)
    ///   with the type bits 0xA703800 gives 0.0. The copies of the two partners go through `DCM2_gm_reflect` about
    ///   the axis of D if the own node of the bond is not `g`. With the correct s indices, the type classes can give
    ///   2.0. Else the value of `DCM2_singular_index` (or `DCM2_singular_index_ud` for a variable circle) of the two
    ///   bonds from `g` to the copies.
    /// - Three bonds: the local subdiagram of `g` (constructor 0x6839b0 with the set bond type 1, a4 = 1, and a5 = 0,
    ///   thus the walk goes through the symmetric pairs: [`Self::collect_local_data_with_pairs`]) and its
    ///   `mark_resolved(&s, 0)` ([`Self::local_mark_resolved`]). A result other than 1 gives 0.0, else the estimate,
    ///   which starts at 0.0.
    /// - Each other count: 2.0.
    ///
    /// Measured in the 196 generated COMSOL models (size 30) that stopped here before this port: each first call has
    /// two bonds, a point (174 models) or a line (22 models) `g`, and no correct s indices. Measured with `gdb` (the
    /// result of 0x91d3f0 in `xmm0`): the seed 894 gives 0x3fec1b277a9887bd and 0x3fec1b277a9887be, the seed 1839
    /// gives 0x3fe72addfcb287db and two times 0x3fe72addfcb287da, and the seed 16389 gives 0x3fe1883f25d14ca2 and
    /// 0x3fe1883f25d14c9e. The port gives the same bits.
    ///
    /// # Panics
    ///
    /// For three bonds: the panics of the walk and of the rank test. For two bonds: if D is null, for a partner that `DCM2_t_make_symmetric` does not
    /// have (for example a circle, `DCM2_t_make_radii_equal`, task B.4), for the type classes of a make that stopped,
    /// for `offset_constrained` (task B.5), and for the panics of the s index functions.
    pub fn calculate_symmetric_pair_s_index(&mut self, g: Id<GNode>) -> f64 {
        let a3 = self.g_nodes[g].resolvable_type != 9;
        let (stack, d40) = self.get_symmetric_pair_bonds(g, a3, false);
        match stack[..] {
            // The original pops the top (v7) first, then the second bond (v1).
            [h1, h7] => self.symmetric_pair_two_bond_s_index(g, h7, h1, d40),
            [_, _, _] => {
                self.note_subdiagram();
                let mut s =
                    crate::system::local_subdiagram::new_local_subdiagram_of_kind(g, 1).with_simplex(self.simplex());
                s.local_symmetric_pairs = true;
                let mut estimate = 0.0;
                if self.local_mark_resolved(&mut s, &mut estimate, false) == 1 {
                    estimate
                } else {
                    0.0
                }
            }
            _ => 2.0,
        }
    }

    /// The two bonds of [`Self::calculate_symmetric_pair_s_index`] (decompiled lines 69 thru 240): `h7` is the top of
    /// the stack and `h1` the second bond. O(1) plus the type classes.
    ///
    /// 1. A partner of `h7` or of `h1` (the other node) whose geometry has the type bits 0xA703800 gives 0.0.
    /// 2. The copies (`DCM2_copy_geometry`) C7 and C1 of the two partners. With A the axis of D (slot 287), a copy
    ///    goes through `DCM2_gm_reflect(C, A)` (0x5c88a0) if the own node of its bond is not `g`.
    /// 3. With the correct s indices (the globals of A, byte +8): the type classes can give 2.0
    ///    ([`Self::symmetric_pair_constrained_classes`]).
    /// 4. B1 = `DCM2_bond_data(g, C7, dim_end(h7), circle_root(1) of h7, 0.0)` (0x2bc600) and B2 = the same with C1
    ///    and `h1`. The value is the value of `DCM2_singular_index_ud` (0x96dfc0) for a variable circle `g`, else of
    ///    `DCM2_singular_index` (0x96d5d0).
    ///
    /// # Panics
    ///
    /// If D is null (the original reads through it), for the panics of `DCM2_t_make_symmetric` (for example a circle
    /// partner, `DCM2_t_make_radii_equal`, task B.4), of the type classes, and of the s index functions.
    fn symmetric_pair_two_bond_s_index(&self, g: Id<GNode>, h7: Id<Bond>, h1: Id<Bond>, d40: Option<Id<DNode>>) -> f64 {
        let (o7, o1) = (self.other_node(h7), self.other_node(h1));
        if self.geometry(o7).is_not_geometry() || self.geometry(o1).is_not_geometry() {
            return 0.0;
        }
        let d40 = d40.expect("calculate_symmetric_pair_s_index (0x91d3f0) reads the type 40 d node of the stack");
        let mut c7 = BondGeometry {
            copy: true,
            ..self.bond_geometry(o7)
        };
        let mut c1 = BondGeometry {
            copy: true,
            ..self.bond_geometry(o1)
        };
        let axis = self
            .symmetry_axis(d40)
            .expect("slot 287 of a type 40 d node gives the axis of its symmetry star");
        let axis_geometry = self.bond_geometry(axis);
        if self.bonds[h7].g_node != g {
            self.gm_reflect_geometry(&mut c7, &axis_geometry);
        }
        if self.bonds[h1].g_node != g {
            self.gm_reflect_geometry(&mut c1, &axis_geometry);
        }
        if self.globals.correct_s_indices_required && self.symmetric_pair_constrained_classes(h7, h1, axis) {
            return 2.0;
        }
        let b1 = self.symmetric_pair_s_index_bond(g, h7, c7);
        let b2 = self.symmetric_pair_s_index_bond(g, h1, c1);
        let index = if self.a_variable_circle(g) {
            crate::construct::non_rigid::singular_index_ud(&b1, &b2)
        } else {
            crate::construct::s_index::singular_index(&b1, &b2)
        };
        index.value
    }

    /// `DCM2_bond_data(g, partner, dim_end(h), circle_root(1) of the d node of h, 0.0)` (0x2bc600) of step 4 of
    /// [`Self::symmetric_pair_two_bond_s_index`]. O(1).
    fn symmetric_pair_s_index_bond<'a>(&'a self, g: Id<GNode>, h: Id<Bond>, partner: BondGeometry<'a>) -> BondData<'a> {
        let d = &self.d_nodes[self.bonds[h].d_node];
        BondData::with_root(
            Some(self.bond_geometry(g)),
            Some(partner),
            Some(d.data),
            d.bonds[0] == h,
            d.circle_roots[1],
            0.0,
            self.bond_globals(),
        )
    }

    /// `DCM2_gm_reflect(a1, a2)` (0x5c88a0): a copy C of `geometry`, then `DCM2_t_make_symmetric(geometry, C, axis,
    /// 1, &T)` with T the identity, and slot 38 of `geometry` applies T. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::t_make_symmetric_geometry`].
    pub(super) fn gm_reflect_geometry(&self, geometry: &mut BondGeometry<'_>, axis: &BondGeometry<'_>) {
        let view = self.bond_globals().view;
        let copy = *geometry;
        let mut t = Transform2d::IDENTITY;
        self.t_make_symmetric_geometry(geometry, &copy, axis, 1, &mut t);
        geometry.apply_transform(&t, &view);
    }

    /// Step 3 of [`Self::symmetric_pair_two_bond_s_index`] (decompiled lines 99 thru 203): `true` for the result 2.0.
    /// O(m·b) in the members of the classes and their bonds.
    ///
    /// The own nodes N7 and N1 and the partners P7 and P1 of `h7` and `h1`. Each d node must have the type 6 or 7.
    /// T7 and T1 are the type classes of the pair bonds of `h7` and `h1` (`DCM2_h_node::type_class`, 0x61ef70), and
    /// L is the line class of the axis A (`line_class`, 0xb373e0). With L: S7 = `symmetric_to(T7, L)` and S1 =
    /// `symmetric_to(T1, L)` ([`Self::type_class_symmetric_to`]). Then with K = the type of N7:
    ///
    /// - K is a line or a circle (1 or 2): P7 must be a point and P1 a line, or P7 a point and N1 a circle (2 or 12),
    ///   or P1 a point and P7 a line, or P1 a point and K a circle. Then the type 6 (`COINCIDENT`).
    /// - K is a point (0), and P7 and P1 are not two lines: (P7, P1) is (a line, a circle or an ellipse), (a circle or
    ///   an ellipse, a line), or two circles. With `solving_for_foa` (the system of the node v32, which is N7), an
    ///   ellipse gives `false`. Then the type 7 (`TANGENT`).
    /// - Each other K gives `false`.
    ///
    /// The result is `constrained(T7, T1, type)`, or `constrained(S7, T1, type)` with S7, or `constrained(S1, T7,
    /// type)` with S1 (`DCM2_type_class::constrained(.., false, false, true)`, [`Self::constrained_by`]).
    ///
    /// # Panics
    ///
    /// For the reads of the type classes of a make that stopped, and for the stop of `constrained_by`
    /// (`offset_constrained`, task B.5).
    fn symmetric_pair_constrained_classes(&self, h7: Id<Bond>, h1: Id<Bond>, axis: Id<GNode>) -> bool {
        let kind = |g: Id<GNode>| self.geometry(g).kind.0;
        let d_type = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind.0;
        if !matches!(d_type(h7), 6 | 7) || !matches!(d_type(h1), 6 | 7) {
            return false;
        }
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has a pair (h +64)");
        let (n7, p7, n1, p1) = (
            self.bonds[h7].g_node,
            self.other_node(h7),
            self.bonds[h1].g_node,
            self.other_node(h1),
        );
        let class_of_bond = |h: Id<Bond>| {
            let tt = self.active_tt(self.partition_of(self.bonds[h].g_node));
            self.bond_type_class(h, tt)
        };
        let Some(t7) = class_of_bond(pair(h7)) else {
            return false;
        };
        let Some(t1) = class_of_bond(pair(h1)) else {
            return false;
        };
        let (s7, s1) = match self.node_class(axis, GComp::LINE) {
            Some(l) => (self.type_class_symmetric_to(t7, l), self.type_class_symmetric_to(t1, l)),
            None => (None, None),
        };
        let k = kind(n7);
        let d_kind = match k {
            0 => {
                let (a, b) = (kind(p7), kind(p1));
                if a == 1 && b == 1 {
                    return false;
                }
                // With `solving_for_foa`, an ellipse (the type 3) gives `false`.
                if (a == 3 || b == 3) && self.solving_for_foa(self.partition_of(n7)) {
                    return false;
                }
                let curve = |t: i32| matches!(t, 2 | 3 | 12);
                let circle = |t: i32| matches!(t, 2 | 12);
                let fits = if a == 1 {
                    curve(b)
                } else if b == 1 {
                    curve(a)
                } else {
                    circle(a) && circle(b)
                };
                if !fits {
                    return false;
                }
                TANGENT
            }
            1 | 2 => {
                let (a, b) = (kind(p7), kind(p1));
                let first = a == 0 && (b == 1 || matches!(kind(n1), 2 | 12));
                let second = b == 0 && (a == 1 || k == 2);
                if !first && !second {
                    return false;
                }
                COINCIDENT
            }
            _ => return false,
        };
        let constrained = |a: Id<TypeClass>, b: Id<TypeClass>| match self.constrained_by(a, b, d_kind) {
            Ok(found) => found.is_some(),
            Err(reason) => panic!("{reason} in calculate_symmetric_pair_s_index (0x91d3f0)"),
        };
        constrained(t7, t1) || s7.is_some_and(|s| constrained(s, t1)) || s1.is_some_and(|s| constrained(s, t7))
    }

    /// `DCM2_type_class::symmetric_to(a1)` (0xb33930) of the class `this`. O(m·b) in the members and their bonds.
    ///
    /// The members of `this` from the head, and for each member M its bonds (+168, active or passive) from the head:
    /// the first d node D of the type 40 (`SYMMETRY`) whose axis (slot 287) has the line class `a1` (`line_class`,
    /// 0xb373e0). The result is the type class of the kind of `this` (+8, +44) of the star partner of M (slot 277 of
    /// D), in the active types table of the partition of the partner (slot 334, `type_class(comp)`). With no such D,
    /// the result is `None`.
    fn type_class_symmetric_to(&self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Option<Id<TypeClass>> {
        let class = self.type_classes.class(this);
        let comp = class.kind();
        for &m in &class.members {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[m].bonds) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].kind.0 != SYMMETRY {
                    continue;
                }
                let axis = self.symmetry_axis(d)?;
                if self.node_class(axis, GComp::LINE) != Some(a1) {
                    continue;
                }
                let star = self.star_of_d(d)?;
                let partner = self.star_partner_of(star, m)?;
                return self.node_class(partner, comp);
            }
        }
        None
    }
}
