//! A point with three bonds in the resolve stage (task B.4, part s): the code 27 of `resolvable` (0x90a110,
//! `two_equal_d_plus_one_resolvable`) and the path k = 3 of `resolve_level` for a point (0x91489b).
//!
//! Measured with `gdb` in `x2_comsol_mirror` (from step 960): the point cn 16 has a COINCIDENT (cn 105) to the line
//! cn 5 and the two internal distances of an EQUAL_DISTANCE to the points cn 4 and cn 6. The util of `resolvable`
//! has D = 3 and V = 2, `two_equal_d_plus_one_resolvable` gives `true` in each of its 13 calls, and the code is 27.
//! `point_4ed_supports_ok` (0x924730) has no call. In the six calls of the path k = 3, `two_equal_d_plus_one`
//! gives a = the third bond (an internal distance), b = the second bond, and c = the COINCIDENT 105.
//! `line_through_points(cn 6, cn 4)` gives the line cn 5, which is not perpendicular to the line cn 5. The levels
//! of P3 are 2, 2, 1, 1, 1, and 1.

use dcm_frustum::app::Application;

use super::{End, ResolvingUtil, not_in_slice};
use crate::construct::bond::BondData;
use crate::construct::midstar::make_midstar_axis;
use crate::construct::s_index::singular_index;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The three bonds of `two_equal_d_plus_one` (0x924580): the first and the last bond with an internal equal
/// dimension, and the last bond without one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct EqualPlusOne {
    /// The first bond with an internal equal dimension (the out argument `a`)
    pub first: Option<Id<Bond>>,
    /// The last of the other bonds with an internal equal dimension (the out argument `b`)
    pub second: Option<Id<Bond>>,
    /// The last bond without an internal equal dimension (the out argument `c`)
    pub other: Option<Id<Bond>>,
}

impl<F: Application> System<F> {
    /// The walk of `two_equal_d_plus_one` (0x924580) and of `two_equal_d_plus_one_resolvable` (0x9243a0) over the
    /// three items of a util stack, from the index 0 of the array of the original. O(1).
    ///
    /// The array of a `DCM2_resolving_util` grows down, thus its index 0 is the top of the stack. A bond whose d node
    /// is an internal equal dimension (`an_internal_equal_dimension`, d +288) goes to `first` if `first` is empty,
    /// and else to `second`. Each other bond goes to `other`.
    pub(crate) fn split_equal_plus_one(&self, array: [Id<Bond>; 3]) -> EqualPlusOne {
        let mut out = EqualPlusOne::default();
        for h in array {
            if !self.an_internal_equal_dimension(self.bonds[h].d_node) {
                out.other = Some(h);
            } else if out.first.is_none() {
                out.first = Some(h);
            } else {
                out.second = Some(h);
            }
        }
        out
    }

    /// `DCM2_resolving_util::two_equal_d_plus_one_resolvable()` (0x9243a0): `true` if the three bonds of the util `u`
    /// are two internal distances of one equal size to two different points, and a third bond to a point, a line, or
    /// a circle, and the equal size can resolve. O(h + b) in the hes nodes and the bonds of the equal size.
    ///
    /// The tests, in the order of the original:
    ///
    /// 1. The util has exactly three bonds. [`Self::split_equal_plus_one`] finds `first`, `second`, and `other`.
    /// 2. The class numbers (`class_number`, 0x40b820) of the d nodes of `first` and `second` are equal.
    /// 3. The partners of `first` and `second` are two different points. The partner of `other` has the geometry
    ///    type 0, 1, 2, or 12.
    /// 4. Slot 77 of the d node of `first` gives the equal size e. Then `DCM2_equal_size_util(e)` (0x486770) counts
    ///    2 active hes nodes (+1064), no active radius bond (+1068), and all nodes free (+1076). e has no active bond
    ///    (+16 of the list +168).
    ///
    /// Measured: each call in `x2_comsol_mirror` gives `true`. The results `false` come from reading only.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals (the stack of `DCM2_equal_size_util`, task B.4).
    pub(super) fn two_equal_d_plus_one_resolvable(&self, u: &ResolvingUtil) -> bool {
        let [h3, h2, h1] = u.bonds[..] else {
            return false;
        };
        let split = self.split_equal_plus_one([h1, h2, h3]);
        let (Some(a), Some(b), Some(c)) = (split.first, split.second, split.other) else {
            return false;
        };
        let (da, db) = (self.bonds[a].d_node, self.bonds[b].d_node);
        if self.class_number(da) != self.class_number(db) {
            return false;
        }
        let (ga, gb) = (self.other_node(a), self.other_node(b));
        if ga == gb {
            return false;
        }
        let t = self.geometry(self.other_node(c)).kind.0;
        if self.geometry(ga).kind != GeometryKind::POINT
            || self.geometry(gb).kind != GeometryKind::POINT
            || (t != 12 && !(0..=2).contains(&t))
        {
            return false;
        }
        let Some(size) = self.equal_size_of_d(da) else {
            return false;
        };
        let counts = self.equal_size_util_counts(size);
        counts.active_hes == 2 && counts.active_radius == 0 && self.g_nodes[size].bond_counts.0[0] == 0 && counts.free
    }

    /// The counts of `DCM2_equal_size_util(e)` (0x486770) that `two_equal_d_plus_one_resolvable` reads, for the equal
    /// size `size` with no identicals. O(b) in the bonds of `size`.
    ///
    /// The constructor stacks e and its identicals (`stack_all_identicals`). For each node: +1064 adds the active
    /// count (+16) of the hes list (+528), +1068 adds the active count of the radius bond list (+176), and +1076 is 0
    /// if the node is not free (`DCM2_g_node::free`, 0x5e5510: +140 more than 1).
    ///
    /// # Panics
    ///
    /// For an equal size with identicals: task B.4.
    fn equal_size_util_counts(&self, size: Id<GNode>) -> EqualSizeCounts {
        let identical = self
            .active_bonds(size)
            .iter()
            .any(|&h| self.d_nodes[self.bonds[h].d_node].flags & super::D_IDENTITY != 0);
        if identical {
            not_in_slice(
                "DCM2_equal_size_util of an equal size with identicals",
                0x48_6770,
                "B.4",
            );
        }
        let node = &self.g_nodes[size];
        let active_radius = if node.radius_bonds.is_some() {
            node.radius_bond_counts.0[0]
        } else {
            0
        };
        EqualSizeCounts {
            active_hes: self.equal_size(size).active,
            active_radius,
            // `free` compares +140 as an unsigned value: a negative state is free.
            free: !(0..=1).contains(&node.fixed.0),
        }
    }

    /// `DCM2_g_node::line_through_points(q, null, null, true)` (0x5f18d0) of the point `p`: the line of an active
    /// COINCIDENT of `p` whose identity class (+144, more than 0) is the class of the partner of an active
    /// COINCIDENT of `q`. O(m·n) in the COINCIDENT bonds of the two points.
    ///
    /// The two stacks come from `store_all_active(6)` (0x5ea880). The walk reads each stack from its top.
    pub(crate) fn line_through_points(&self, p: Id<GNode>, q: Id<GNode>) -> Option<Id<GNode>> {
        let first = self.active_stack(p, ConstraintKind::COINCIDENT);
        let second = self.active_stack(q, ConstraintKind::COINCIDENT);
        first.iter().map(|&h| self.other_node(h)).find(|&line| {
            let class = self.g_nodes[line].identity_class;
            self.geometry(line).kind == GeometryKind::LINE
                && !second.is_empty()
                && class > 0
                && second
                    .iter()
                    .any(|&k| self.g_nodes[self.other_node(k)].identity_class == class)
        })
    }

    /// The path k = 3 of `resolve_level` (0x91489b thru 0x914a4b, notes section 114.5) for the point `g` with the
    /// ends `e` of the stack, from the top. O(n) in the bonds of the partners.
    ///
    /// 1. `DCM2_resolving_util(h1, h2, h3)` (0x9229c0) puts h3, h2, and h1 at the indices 0, 1, and 2.
    ///    `two_equal_d_plus_one` gives a, b, and c ([`Self::split_equal_plus_one`]). The caller does not read its
    ///    result.
    /// 2. l = `line_through_points(g of a, g of b)`. If the partner of c is a line, l is not null, and l is
    ///    perpendicular to the partner of c (`perpendicular`, 0x48d0d0): 0.
    /// 3. P3: without `want`, 1. Else 2 if slot 165 (`resolvable(null, null, true, null)`) of p1, then p2, then p3
    ///    is not 0. Else 1 plus slot 151 (`an_equal_relative_transform_star`) of p3, after the slot 151 tests of p1
    ///    and p2. The base function of slot 151 counts as `false`.
    ///
    /// # Panics
    ///
    /// If a, b, or c is null (the original reads a null pointer), and for slot 151 of a partner that is not a plain
    /// geometry node (task K.5).
    pub(super) fn point_three_level(&mut self, g: Id<GNode>, e: [End; 3], want: bool) -> i32 {
        let h = e.map(|x| self.stack_bond(x));
        let split = self.split_equal_plus_one([h[2], h[1], h[0]]);
        let (Some(a), Some(b), Some(c)) = (split.first, split.second, split.other) else {
            panic!(
                "resolve_level (0x9148fc) of the point {g:?} reads a null bond of two_equal_d_plus_one (0x924580): \
                 the stack has not two internal equal dimensions and one other bond"
            );
        };
        let line = self.line_through_points(self.other_node(a), self.other_node(b));
        let third = self.other_node(c);
        if let Some(line) = line
            && self.geometry(third).kind == GeometryKind::LINE
            && self.perpendicular(line, third)
        {
            return 0;
        }
        if !want {
            return 1;
        }
        let partners = e.map(|x| x.other);
        if partners.iter().any(|&p| self.resolvable_code(p) != 0) {
            return 2;
        }
        for p in partners {
            let node = &self.g_nodes[p];
            let plain = node.star.is_none()
                && node.chain.is_none()
                && node.pattern.is_none()
                && node.equal_size.is_none()
                && node.variable.is_none()
                && !self.is_public_variable(p);
            if !plain {
                not_in_slice(
                    "slot 151 (an_equal_relative_transform_star) of a node that is not a plain g node in resolve_level",
                    0x91_49f5,
                    "K.5",
                );
            }
        }
        1
    }

    /// `DCM2_g_node::calculate_2_equal_d_plus_1_s_index()` (0x908790): the s index value of the code 27 of the point
    /// `g`. O(b) in the bonds of `g`.
    ///
    /// 1. `get_active_bonds` gives the stack. `DCM2_resolving_util(stack)` (0x9227f0) copies it in the opposite
    ///    sequence, thus its index k is the item k of [`Self::get_active_bonds`]. `two_equal_d_plus_one` gives a, b,
    ///    and c (`split_equal_plus_one`).
    /// 2. The axis is `DCM2_make_midstar_axis(g of a, g of b, 1)` (0x71f9d0): the perpendicular bisector of the two
    ///    points.
    /// 3. The first bond is `DCM2_bond_data(geometry of g, axis)` (0x2bc600). The second bond is the load of c
    ///    (`load_into_bond(b, c, null, true)`, d node slot 326).
    /// 4. The result is the value of `DCM2_singular_index` (0x96d5d0) of the two bonds.
    ///
    /// Measured in `x2_comsol_mirror` (n = 3787 and 4574): a and b are the internal distances cn 190 and 189 (cn 242
    /// and 241), c is the COINCIDENT cn 105, and the value is 0x3ff0000000000001.
    ///
    /// # Panics
    ///
    /// If `g` has not three active bonds of the shape of the code 27 (the original reads a null pointer), and for
    /// the panics of [`Self::load_into_bond`] and [`crate::construct::s_index::singular_index`].
    #[must_use]
    pub fn two_equal_d_plus_one_s_index(&self, g: Id<GNode>) -> f64 {
        let active = self.get_active_bonds(g);
        let split = match active[..] {
            [x0, x1, x2] => self.split_equal_plus_one([x0, x1, x2]),
            _ => EqualPlusOne::default(),
        };
        let (Some(a), Some(b), Some(c)) = (split.first, split.second, split.other) else {
            panic!(
                "calculate_2_equal_d_plus_1_s_index (0x908790) of {g:?} reads a null bond: the node has not two \
                 internal equal dimensions and one other bond in its {} active bonds",
                active.len()
            );
        };
        let globals = self.bond_globals();
        let axis = make_midstar_axis(
            &self.bond_geometry(self.other_node(a)),
            &self.bond_geometry(self.other_node(b)),
            1,
            &globals.view,
        );
        let first = BondData::new(Some(self.bond_geometry(g)), Some(axis), None, true, 0.0, None, globals);
        let (second, _) = self.load_into_bond(c, true);
        singular_index(&first, &second).value
    }
}

/// The counts of `DCM2_equal_size_util` (0x486770) that the port reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct EqualSizeCounts {
    /// The sum of the active hes nodes (+1064)
    active_hes: usize,
    /// The sum of the active radius bonds (+1068)
    active_radius: i32,
    /// All nodes are free (+1076)
    free: bool,
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::super::End;
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The shape of the midpoint of `x2_comsol_mirror`: the point m (1) at the origin with a COINCIDENT to the line
    /// k (5), the points p (2) and q (3) with COINCIDENT bonds to the line l (4), and the EQUAL_DISTANCE 10 of the
    /// pairs (m, p) and (m, q). With `same`, k is l. The result is the system, the nodes [m, p, q, l, k], and the
    /// COINCIDENT of m.
    fn midpoint(same: bool) -> (System<TestApp>, [Id<GNode>; 5], Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([-1.0, 2.0]));
        s.app.shapes.insert(3, Shape::Point([1.0, 2.0]));
        s.app.shapes.insert(4, Shape::Line([0.0, 2.0], [1.0, 0.0]));
        s.app.shapes.insert(5, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let [m, p, q, l, k] = [1, 2, 3, 4, 5].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let k = if same { l } else { k };
        let coincident = |s: &mut System<TestApp>, ad: usize, a: Id<GNode>, b: Id<GNode>| {
            s.app.dimensions.insert(ad, (DType::Coincident, 0.0));
            s.add_d(AppPtr::from_addr(ad), a, b).expect("a COINCIDENT")
        };
        let own = coincident(&mut s, 11, m, k);
        coincident(&mut s, 12, p, l);
        coincident(&mut s, 13, q, l);
        s.app.dimensions.insert(10, (DType::EqualDistance, 0.0));
        s.add_d4(AppPtr::from_addr(10), m, p, m, q).expect("an equal distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        (s, [m, p, q, l, k], own)
    }

    /// The two internal distances of the equal size are the bonds a and b, and the COINCIDENT is c, in each sequence.
    #[test]
    fn the_split_finds_two_internal_distances_and_one_other_bond() {
        let (s, [m, ..], own) = midpoint(false);
        let active = s.active_bonds(m);
        assert_eq!(active.len(), 3, "the COINCIDENT and the two internal distances");
        let c = active
            .iter()
            .copied()
            .find(|&h| s.bonds[h].d_node == own)
            .expect("the COINCIDENT");
        let equal: Vec<_> = active.iter().copied().filter(|&h| h != c).collect();
        let split = s.split_equal_plus_one([equal[0], c, equal[1]]);
        assert_eq!(
            (split.first, split.second, split.other),
            (Some(equal[0]), Some(equal[1]), Some(c))
        );
        let split = s.split_equal_plus_one([c, equal[1], equal[0]]);
        assert_eq!(
            (split.first, split.second, split.other),
            (Some(equal[1]), Some(equal[0]), Some(c))
        );
    }

    /// The util of the point m has D = 3 and V = 2, and the test is `true`. With two bonds only, it is `false`.
    #[test]
    fn two_internal_distances_and_a_coincident_give_the_code_27() {
        let (s, [m, ..], _) = midpoint(false);
        let mut u = s.resolving_util(m);
        assert_eq!((u.d, u.v), (3, 2));
        assert!(s.two_equal_d_plus_one_resolvable(&u));
        u.bonds.pop();
        assert!(!s.two_equal_d_plus_one_resolvable(&u));
    }

    /// A fixed equal size is not free (+140 is 0), thus the test is `false`.
    #[test]
    fn a_fixed_equal_size_does_not_give_the_code_27() {
        let (mut s, [m, ..], _) = midpoint(false);
        let u = s.resolving_util(m);
        let h = u
            .bonds
            .iter()
            .copied()
            .find(|&h| s.an_internal_equal_dimension(s.bonds[h].d_node))
            .expect("an internal distance");
        let size = s.equal_size_of_d(s.bonds[h].d_node).expect("its equal size");
        s.g_nodes[size].fixed = crate::system::nodes::FixedState(0);
        assert!(!s.two_equal_d_plus_one_resolvable(&u));
    }

    /// The line l through p and q needs an identity class more than 0.
    #[test]
    fn the_line_through_two_points_needs_an_identity_class() {
        let (mut s, [_, p, q, l, k], _) = midpoint(false);
        assert_eq!(s.line_through_points(p, q), None);
        s.g_nodes[l].identity_class = 3;
        s.g_nodes[k].identity_class = 4;
        assert_eq!(s.line_through_points(p, q), Some(l));
    }

    /// The ends of the stack of m in the measured sequence: the COINCIDENT first, then the internal distances.
    fn ends(s: &System<TestApp>, m: Id<GNode>, own: Id<DNode>) -> [End; 3] {
        let mut active = s.active_bonds(m);
        active.sort_by_key(|&h| s.bonds[h].d_node != own);
        let e: Vec<End> = active
            .iter()
            .map(|&h| End {
                d: s.bonds[h].d_node,
                other: s.other_node(h),
            })
            .collect();
        [e[0], e[1], e[2]]
    }

    /// A line through p and q that is perpendicular to the line of m gives the level 0. Without `want`, the other
    /// shape gives 1.
    #[test]
    fn a_perpendicular_line_through_the_two_points_gives_the_level_0() {
        let (mut s, [m, _, _, l, k], own) = midpoint(false);
        let e = ends(&s, m, own);
        s.g_nodes[l].identity_class = 3;
        assert_eq!(s.point_three_level(m, e, false), 1);
        s.g_nodes[l].classes[0] = 2;
        s.g_nodes[k].classes[0] = -2;
        assert_eq!(s.point_three_level(m, e, false), 0);
        assert_eq!(s.point_three_level(m, e, true), 0);
    }

    /// The s index of m on the line y = 0, with the axis x = 0 of p and q, is the s index of two perpendicular lines.
    #[test]
    fn the_s_index_of_the_code_27_uses_the_axis_of_the_two_points() {
        let (s, [m, ..], _) = midpoint(false);
        let value = s.two_equal_d_plus_one_s_index(m);
        assert_eq!(value.to_bits(), 1.0_f64.to_bits(), "the value {value}");
    }
}
