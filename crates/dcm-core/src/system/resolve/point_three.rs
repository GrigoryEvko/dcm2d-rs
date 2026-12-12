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

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::{End, ResolvingUtil, not_in_slice};
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::construct::midstar::make_midstar_axis;
use crate::construct::points_lines::two_bonds::{r_2d, t_2d};
use crate::construct::points_lines::{r_p_l, r_p_p, t_p_l, t_p_p};
use crate::construct::s_index::singular_index;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};

/// The parts of the two bonds of `DCM2_2_equal_d_plus_1_bond_data` (0x613f80) before the bond constructors.
#[derive(Clone, Copy, Debug)]
struct EqualPlusOneParts {
    /// The point of the three bonds (the node of a)
    g: Id<GNode>,
    /// The midstar axis of the partners of a and b, or `None` for the one bond of two partners nearer than the
    /// linear resolution (0x614258)
    axis: Option<BondGeometry<'static>>,
    /// The bond without an internal equal dimension (c)
    c: Id<Bond>,
}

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
    pub(crate) fn two_equal_d_plus_one_resolvable(&self, u: &ResolvingUtil) -> bool {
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

    /// `DCM2_midpoint_misc::ed_pairs(h1, h2, h3, h4, &a, &b, &c, &d)` (0x6ecdf0): the four bonds as two pairs (a, b)
    /// and (c, d), each pair of one equal distance class (`class_number`, 0x40b820). O(1).
    ///
    /// Each d node must be an internal equal dimension. a is h1. The partner b of h1 is the first of h2, h3, and h4
    /// with the class of h1. The other two keep their sequence as c and d, and they must have one class. Else `None`.
    fn ed_pairs(&self, h: [Id<Bond>; 4]) -> Option<[Id<Bond>; 4]> {
        if !h
            .iter()
            .all(|&x| self.an_internal_equal_dimension(self.bonds[x].d_node))
        {
            return None;
        }
        let class = |x: Id<Bond>| self.class_number(self.bonds[x].d_node);
        let [h1, h2, h3, h4] = h;
        let c1 = class(h1);
        let pairs = if c1 == class(h2) {
            [h1, h2, h3, h4]
        } else if c1 == class(h3) {
            [h1, h3, h2, h4]
        } else if c1 == class(h4) {
            [h1, h4, h2, h3]
        } else {
            return None;
        };
        (class(pairs[2]) == class(pairs[3])).then_some(pairs)
    }

    /// `DCM2_resolving_util::point_4ed_supports_ok()` (0x924730): `true` if the four bonds of the util `u` are two
    /// pairs of internal distances of two different equal distances, each with two active hes nodes, to partners
    /// that are not equivalent in pairs. O(h + b) in the hes nodes and the bonds of the two equal sizes.
    ///
    /// 1. The util has four bonds. [`Self::ed_pairs`] of the array (index 0 is the top of the stack) gives the pairs
    ///    (a, b) and (c, d). Else `false`.
    /// 2. The class numbers of the d nodes of a and c are different.
    /// 3. `DCM2_equal_size_util` (0x486770) of the equal size (slot 77) of the d node of a, then of c, counts 2 active
    ///    hes nodes (+1064).
    /// 4. With A, B, C, and D the partners: `false` if the type of A is not the type of B, if the type of C is not the
    ///    type of D, or if A is equivalent to C and B to D (`DCM2_g_node::equivalent`). Else, if A is equivalent to D,
    ///    the result is that B is not equivalent to C. Else `true`.
    ///
    /// # Panics
    ///
    /// For an internal distance with no equal size, and for an equal size with identicals (the stack of
    /// `DCM2_equal_size_util`, task B.4).
    pub(crate) fn point_4ed_supports_ok(&self, u: &ResolvingUtil) -> bool {
        let [h4, h3, h2, h1] = u.bonds[..] else {
            return false;
        };
        let Some([a, b, c, d]) = self.ed_pairs([h1, h2, h3, h4]) else {
            return false;
        };
        let (da, dc) = (self.bonds[a].d_node, self.bonds[c].d_node);
        if self.class_number(da) == self.class_number(dc) {
            return false;
        }
        let hes = |x| {
            let size = self
                .equal_size_of_d(x)
                .expect("an internal equal dimension of point_4ed_supports_ok (0x924730) has its equal size");
            self.equal_size_util_counts(size).active_hes
        };
        if hes(da) != 2 || hes(dc) != 2 {
            return false;
        }
        let [pa, pb, pc, pd] = [a, b, c, d].map(|x| self.other_node(x));
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        if kind(pb) != kind(pa) || kind(pd) != kind(pc) || (self.equivalent(pa, pc) && self.equivalent(pb, pd)) {
            return false;
        }
        if self.equivalent(pa, pd) {
            return !self.equivalent(pb, pc);
        }
        true
    }

    /// `DCM2_resolving_util::two_equal_d_plus_one_set_resolvable()` (0x9246e0): `false` if the g node of a bond of
    /// the util `u` (h +8 → +24) is not a point (the raw type at geometry +24), else
    /// [`Self::two_equal_d_plus_one_resolvable`]. O(n) in the bonds, plus the callee.
    ///
    /// The original walks the array from the index 0 (the top of the stack) and stops at the first bond that is not
    /// on a point. The test has no other effect, thus the sequence of the walk does not change the result.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::two_equal_d_plus_one_resolvable`].
    pub(crate) fn two_equal_d_plus_one_set_resolvable(&self, u: &ResolvingUtil) -> bool {
        let all_points = u
            .bonds
            .iter()
            .rev()
            .all(|&h| self.geometry(self.bonds[h].g_node).kind == GeometryKind::POINT);
        all_points && self.two_equal_d_plus_one_resolvable(u)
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
    pub(crate) fn equal_size_util_counts(&self, size: Id<GNode>) -> EqualSizeCounts {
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
        self.line_through_points_bonds(p, q).map(|(line, _, _)| line)
    }

    /// `DCM2_g_node::line_through_points(q, &a2, &a3, true)` (0x5f18d0) of the point `p`: the line of
    /// [`Self::line_through_points`], with the bond of `p` to the line (written into `a2`) and the first bond of `q`,
    /// from the top of its stack, to a node of the class of the line (written into `a3`). O(m·n) in the COINCIDENT
    /// bonds of the two points.
    pub(crate) fn line_through_points_bonds(
        &self,
        p: Id<GNode>,
        q: Id<GNode>,
    ) -> Option<(
        Id<GNode>,
        Id<crate::system::nodes::Bond>,
        Id<crate::system::nodes::Bond>,
    )> {
        let first = self.active_stack(p, ConstraintKind::COINCIDENT);
        let second = self.active_stack(q, ConstraintKind::COINCIDENT);
        first.iter().find_map(|&h| {
            let line = self.other_node(h);
            let class = self.g_nodes[line].identity_class;
            if self.geometry(line).kind != GeometryKind::LINE || class <= 0 {
                return None;
            }
            let k = second
                .iter()
                .find(|&&k| self.g_nodes[self.other_node(k)].identity_class == class)?;
            Some((line, h, *k))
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
        self.three_partners_level(e, want)
    }

    /// The step 3 of the path k = 3 of `resolve_level` (0x91497f thru 0x914a4b) for the ends `e`: refer to
    /// [`Self::point_three_level`]. The path k = 3 of an ellipse (0x915d00) goes directly to this step. O(1).
    ///
    /// # Panics
    ///
    /// For slot 151 of a partner that is not a plain geometry node (task K.5).
    pub(super) fn three_partners_level(&mut self, e: [End; 3], want: bool) -> i32 {
        if !want {
            return 1;
        }
        // Decompiled lines 1496 thru 1524: slot 165 and slot 151 read the graph nodes of the partners (the set of a
        // member).
        let partners = e.map(|x| self.graph_node(x.other));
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
    ///    (`load_into_bond(b, c, null, true)`, d node slot 326): the writes of the loader
    ///    ([`Self::load_into_bond_writes`]: a renormalised d node or an internal equal distance), then the load.
    /// 4. The result is the value of `DCM2_singular_index` (0x96d5d0) of the two bonds.
    ///
    /// Measured in `x2_comsol_mirror` (n = 3787 and 4574): a and b are the internal distances cn 190 and 189 (cn 242
    /// and 241), c is the COINCIDENT cn 105, and the value is 0x3ff0000000000001.
    ///
    /// # Panics
    ///
    /// If `g` has not three active bonds of the shape of the code 27 (the original reads a null pointer), and for
    /// the panics of [`Self::load_into_bond_writes`], [`Self::load_written_into_bond`], and
    /// [`crate::construct::s_index::singular_index`].
    pub fn two_equal_d_plus_one_s_index(&mut self, g: Id<GNode>) -> f64 {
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
        // The constructor of the first bond reads and writes nothing in the system, thus the writes of the loader of c
        // can come before it.
        let writes = self.load_into_bond_writes(c, true);
        let first = BondData::new(Some(self.bond_geometry(g)), Some(axis), None, true, 0.0, None, globals);
        let (second, _) = self.load_written_into_bond(c, true, &writes);
        singular_index(&first, &second).value
    }

    /// `DCM2_resolving_util::two_equal_d_plus_one(&a, &b, &c)` (0x924580) of a util with the three bonds `array`,
    /// from the index 0. The result is the split ([`Self::split_equal_plus_one`]) if the original gives 1: a, b, and
    /// c are not null, the class numbers (`class_number`, 0x40b820) of the d nodes of a and b are equal, the partners
    /// of a and b are two different points, and the partner of c has the geometry type 0, 1, 2, or 12. O(1).
    pub(crate) fn two_equal_d_plus_one(&self, array: [Id<Bond>; 3]) -> Option<EqualPlusOne> {
        let split = self.split_equal_plus_one(array);
        let (a, b, c) = (split.first?, split.second?, split.other?);
        if self.class_number(self.bonds[a].d_node) != self.class_number(self.bonds[b].d_node) {
            return None;
        }
        let (pa, pb) = (self.other_node(a), self.other_node(b));
        if pa == pb {
            return None;
        }
        let points = self.geometry(pa).kind == GeometryKind::POINT && self.geometry(pb).kind == GeometryKind::POINT;
        let t = self.geometry(self.other_node(c)).kind.0;
        (points && (t == 12 || (0..=2).contains(&t))).then_some(split)
    }

    /// The root of a node with three support bonds: `DCM2_g_g_g_g_root(h1, h2, h3, ok)` (0x614640), with the flag
    /// `keep` of the caller as `ok`. O(1) plus the root function.
    ///
    /// The type of the node g of `h1` selects the function: an ellipse (3) `DCM2_ellipse_set_g_g_g_root`
    /// ([`Self::ellipse_set_g_g_g_root_keep`]), a point (0) [`Self::two_equal_d_plus_one_root`], a variable circle
    /// (`a_variable_circle`) `DCM2_variable_circle_set_g_g_g_root(g, h1, h2, h3, null, true, ok)`
    /// (`variable_circle_set_g_g_g_root_keep` of `resolve/unresolvable_circle.rs`), and each other node −1.
    ///
    /// # Panics
    ///
    /// As the root functions.
    pub fn g_g_g_g_root_keep(&mut self, h: [Id<Bond>; 3], keep: Option<&mut bool>) -> i32 {
        let g = self.bonds[h[0]].g_node;
        let kind = self.geometry(g).kind;
        if kind == GeometryKind::ELLIPSE {
            return self.ellipse_set_g_g_g_root_keep(g, h, keep);
        }
        if kind == GeometryKind::POINT {
            return self.two_equal_d_plus_one_root(h, keep);
        }
        if self.a_variable_circle(g) {
            return self.variable_circle_set_g_g_g_root_keep(g, h, true, keep);
        }
        -1
    }

    /// `DCM2_2_equal_d_plus_1_root(h1, h2, h3, ok, g2, mg)` (0x614450): the root of a point with two internal
    /// distances of one equal size and a third bond. O(1) plus `DCM2_r_2d`.
    ///
    /// `DCM2_2_equal_d_plus_1_bond_data(h1, h2, h3, &line, &b1, &b2, false)` (0x613f80) makes the two bonds:
    ///
    /// 1. `DCM2_resolving_util(h1, h2, h3)` puts h3, h2, and h1 at the indices 0, 1, and 2. Then
    ///    `two_equal_d_plus_one` (0x924580) gives a, b, and c. A result 0 gives the root 0.
    /// 2. With A and B the positions of the partners of a and b (geometry slot 50, `point_value(true)`): if the
    ///    linear resolution is more than |A − B| (`comisd` with `ja` at 0x6140db), the function makes one bond only.
    /// 3. Else b1 is `DCM2_bond_data_for_2ed_hs` (0x904c90): the bond of the geometry of the point to the midstar
    ///    axis of the two partners (`DCM2_make_midstar_axis(A, B, 1)`). b2 is `DCM2_bond_data(g, f, data, first,
    ///    value, null)` (0x2bbcb0) of c: g is the geometry of the end of c, f the geometry of its partner, data the
    ///    dimension data of its d node (slot 40), first is `true` if c is the first bond of the d node (+120), and the
    ///    value is `circle_root(1)` (+244) of the d node.
    ///
    /// The root is `DCM2_r_2d(b1, b2, false, ok)` (0xb24020, [`r_2d`]). The dimension data of b2 goes back to the d
    /// node of c. For the one bond of step 2 (`two_equal_d_plus_one_one_bond`), the root is
    /// `DCM2_r_p_l(b, null)` if the alias of its partner (`gm_alias_f`) is not 0, else `DCM2_r_p_p(b)` (0x614504),
    /// and the dimension data of b goes back to the d node of c.
    ///
    /// # Measured (`gdb` in `x2_comsol_mirror`, n = 5367)
    ///
    /// The point cn 16 (the code 27) has the support bonds of the internal distances cn 294 and cn 293 and of the
    /// COINCIDENT cn 105. `DCM2_g_g_g_g_root` gives 1.
    ///
    /// # Panics
    ///
    /// For a result 0 of `two_equal_d_plus_one`: task G.7. Also where [`r_2d`] and `DCM2_r_p_p` panic.
    pub fn two_equal_d_plus_one_root(&mut self, h: [Id<Bond>; 3], keep: Option<&mut bool>) -> i32 {
        let parts = self.two_equal_d_plus_one_parts(h, "DCM2_2_equal_d_plus_1_root (0x614450)");
        let d = self.bonds[parts.c].d_node;
        let (root, data) = if parts.axis.is_none() {
            let mut b = self.two_equal_d_plus_one_one_bond(&parts);
            let root = if b.gm_alias_f().0 != 0 {
                r_p_l(&mut b, None)
            } else {
                r_p_p(&mut b)
            };
            (root, b.dimension)
        } else {
            let value = f64::from(self.d_nodes[d].circle_roots[1]);
            let (mut b1, mut b2) = self.two_equal_d_plus_one_bonds(&parts, value);
            (r_2d(&mut b1, &mut b2, false, keep), b2.dimension)
        };
        if let Some(data) = data {
            self.d_nodes[d].data = data;
        }
        root
    }

    /// The steps of `DCM2_2_equal_d_plus_1_bond_data(h1, h2, h3, &line, &b1, &b2, flag)` (0x613f80) before its
    /// two bonds, for the support bonds `h` of a point. `caller` names the caller in the panics. O(1).
    ///
    /// 1. `DCM2_resolving_util(h1, h2, h3)` puts h3, h2, and h1 at the indices 0, 1, and 2. Then
    ///    `two_equal_d_plus_one` (0x924580) gives a, b, and c.
    /// 2. With A and B the positions of the partners of a and b (geometry slot 50, `point_value(true)`): if the
    ///    linear resolution is more than |A − B| (`comisd` with `ja` at 0x6140db), the function makes one bond only.
    /// 3. Else the axis is `DCM2_make_midstar_axis(A, B, 1)` (in `DCM2_bond_data_for_2ed_hs`, 0x904c90).
    ///
    /// The partners of a and b are points (`two_equal_d_plus_one` tests it), thus the type tests of the original
    /// (+24 of the two geometries) do not select the two bonds.
    ///
    /// # Panics
    ///
    /// For a result 0 of `two_equal_d_plus_one` (the caller gives 0): task G.7.
    fn two_equal_d_plus_one_parts(&self, h: [Id<Bond>; 3], caller: &str) -> EqualPlusOneParts {
        let Some(split) = self.two_equal_d_plus_one([h[2], h[1], h[0]]) else {
            panic!(
                "{caller} of bonds that are not two internal distances and a third bond (the result 0) comes with task \
                 G.7"
            );
        };
        let (Some(a), Some(b), Some(c)) = (split.first, split.second, split.other) else {
            unreachable!("two_equal_d_plus_one gives three bonds")
        };
        let (pa, pb) = (self.other_node(a), self.other_node(b));
        let difference = self.slot_50_point(pa) - self.slot_50_point(pb);
        let globals = self.bond_globals();
        let near = globals.linear > difference.length();
        EqualPlusOneParts {
            g: self.bonds[a].g_node,
            axis: (!near)
                .then(|| make_midstar_axis(&self.bond_geometry(pa), &self.bond_geometry(pb), 1, &globals.view)),
            c,
        }
    }

    /// The one bond of `DCM2_2_equal_d_plus_1_bond_data` (0x614258 thru 0x614384) for two partners nearer than the
    /// linear resolution: `DCM2_bond_data(g, f, data, first, 0.0, null)` (0x2bbcb0) with g the geometry of the
    /// point (the node of a), f the geometry of the partner of c, data the dimension data of the d node of c (slot
    /// 40), and first `true` if c is the first bond of that d node (+120). The second bond is null. O(1).
    fn two_equal_d_plus_one_one_bond(&self, parts: &EqualPlusOneParts) -> BondData<'_> {
        let c = parts.c;
        let d = self.bonds[c].d_node;
        BondData::new(
            Some(self.bond_geometry(parts.g)),
            Some(self.bond_geometry(self.other_node(c))),
            Some(self.d_nodes[d].data),
            self.d_nodes[d].bonds[0] == c,
            0.0,
            None,
            self.bond_globals(),
        )
    }

    /// The two bonds of `DCM2_2_equal_d_plus_1_bond_data` (0x613f80) with the value `value` of the second bond.
    /// O(1).
    ///
    /// b1 is `DCM2_bond_data(geometry of the point, axis)` (0x2bc600, in `DCM2_bond_data_for_2ed_hs`). b2 is
    /// `DCM2_bond_data(g, f, data, first, value, null)` (0x2bbcb0) of c: g is the geometry of the end of c, f the
    /// geometry of its partner, data the dimension data of its d node (slot 40), and first is `true` if c is the
    /// first bond of the d node (+120).
    ///
    /// # Panics
    ///
    /// For the parts of the one bond (no axis).
    fn two_equal_d_plus_one_bonds(&self, parts: &EqualPlusOneParts, value: f64) -> (BondData<'_>, BondData<'_>) {
        let globals = self.bond_globals();
        let c = parts.c;
        let d = self.bonds[c].d_node;
        let b1 = BondData::new(
            Some(self.bond_geometry(parts.g)),
            Some(parts.axis.expect("the two bonds have the midstar axis")),
            None,
            true,
            0.0,
            None,
            globals,
        );
        let b2 = BondData::new(
            Some(self.bond_geometry(self.bonds[c].g_node)),
            Some(self.bond_geometry(self.other_node(c))),
            Some(self.d_nodes[d].data),
            self.d_nodes[d].bonds[0] == c,
            value,
            None,
            globals,
        );
        (b1, b2)
    }

    /// The compute of a node with three positioning bonds: `DCM2_g_g_g_g_compute(h1, h2, h3, prop)` (0x561610).
    /// O(1) plus the construction.
    ///
    /// The geometry type of the node of `h1` selects the function: an ellipse (3) `DCM2_ellipse_set_g_g_g_compute`,
    /// a point (0) [`Self::two_equal_d_plus_one_compute`], a variable circle (2 or 12)
    /// `DCM2_variable_circle_set_g_g_g_compute`, and each other type 0. The transform T starts as the identity, the
    /// root is the root number of the node, and a result that is not 0 applies T to the geometry
    /// (`DCM2_gm_transform`, 0x561731).
    ///
    /// Measured with `gdb` in `x2_comsol_mirror` (n = 5453): refer to [`Self::two_equal_d_plus_one_compute`].
    ///
    /// # Panics
    ///
    /// As [`Self::ellipse_set_g_g_g_compute`] and [`Self::variable_circle_set_g_g_g_compute`] (with the node of
    /// `h1`, `prop`, and no star set).
    pub fn g_g_g_g_compute(&mut self, h: [Id<Bond>; 3], prop: bool) -> TStatus {
        let n = self.bonds[h[0]].g_node;
        let kind = self.geometry(n).kind.0;
        if !matches!(kind, 0 | 2 | 3 | 12) {
            return TStatus::Failed;
        }
        let root = self.g_nodes[n].root_number;
        let mut t = Transform2d::IDENTITY;
        let r = match kind {
            0 => self.two_equal_d_plus_one_compute(h, root, &mut t),
            3 => self.ellipse_set_g_g_g_compute(n, h, root, &mut t),
            _ => self.variable_circle_set_g_g_g_compute(n, h, root, prop, &mut t),
        };
        if r != TStatus::Failed {
            self.gm_transform(n, &t);
        }
        r
    }

    /// `DCM2_2_equal_d_plus_1_compute(h1, h2, h3, root, T, g2, mg)` (0x2f99e0): the transform of a point with two
    /// internal distances of one equal size and a third bond. O(1) plus `DCM2_t_2d`.
    ///
    /// `DCM2_2_equal_d_plus_1_bond_data(h1, h2, h3, &line, &b1, &b2, true)` (0x613f80) makes the two bonds as in
    /// [`Self::two_equal_d_plus_one_root`], but the value of b2 is the value of slot 156 (`effective_value`, 0x614383)
    /// of the d node of c, with its writes ([`Self::d_effective_value_writes`]). A result `false` of slot 156 gives 0.
    /// The result is `DCM2_t_2d(b1, b2, root, T, false, false, 0.0)` (0xb259b0, [`t_2d`]). For the one bond, the
    /// value of slot 156 goes to the value of the bond (+64) after its constructor, and the result is
    /// `DCM2_t_p_l(b, T)` or `DCM2_t_p_p(b, T)` (the alias of the partner selects, as in the root).
    ///
    /// # Measured (`gdb` in `x2_comsol_mirror`, n = 5453)
    ///
    /// The point cn 16 with the root 1 has the support bonds of the internal distances cn 294 and cn 293 and of the
    /// COINCIDENT cn 105. Slot 156 of cn 105 gives 1 and the value 0.0 (0x0). `DCM2_t_2d` gives 2 and the translation
    /// (tx, ty) = (0xbfc45487a3a8dc60, 0x3f45eded9d599a00), with c = 1.0 and s = 0.0. The next three calls (n = 5552,
    /// 6259, and 6362) give 2 and (0xbfc47ae147ae1478, 0x0), (0x3f50b7a9e02fac00, 0x3f4661f25d975a00), and (0x0, 0x0).
    /// The port gives the same bits.
    ///
    /// # Panics
    ///
    /// For a result `false` of slot 156 (0x614420, task G.7), and where [`t_2d`] panics.
    ///
    /// A result 0 of `two_equal_d_plus_one` makes `DCM2_2_equal_d_plus_1_bond_data` give 0 (0x614065), thus the
    /// result is 0 ([`TStatus::Failed`]) with no bond.
    pub fn two_equal_d_plus_one_compute(&mut self, h: [Id<Bond>; 3], root: i32, t: &mut Transform2d) -> TStatus {
        if self.two_equal_d_plus_one([h[2], h[1], h[0]]).is_none() {
            return TStatus::Failed;
        }
        let parts = self.two_equal_d_plus_one_parts(h, "DCM2_2_equal_d_plus_1_compute (0x2f99e0)");
        let (valid, value) = self.d_effective_value_writes(self.bonds[parts.c].d_node);
        assert!(
            valid,
            "a result false of slot 156 in DCM2_2_equal_d_plus_1_bond_data (0x614420) of DCM2_2_equal_d_plus_1_compute \
             (the result 0) comes with task G.7"
        );
        if parts.axis.is_none() {
            // The constructor gets the value 0.0 (thus the sign test of the value gives `positive`), and the value of
            // slot 156 goes to +64 after it.
            let mut b = self.two_equal_d_plus_one_one_bond(&parts);
            b.value = value;
            return if b.gm_alias_f().0 != 0 {
                t_p_l(&b, t)
            } else {
                t_p_p(&b, t)
            };
        }
        let (mut b1, mut b2) = self.two_equal_d_plus_one_bonds(&parts, value);
        t_2d(&mut b1, &mut b2, root, t, false, None)
    }

    /// The position of the point `g` in the present apply-transforms state: geometry slot 50
    /// (`point_value(true)`). O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, or with no value.
    fn slot_50_point(&self, g: Id<GNode>) -> Vec2 {
        match self.read_value(g) {
            Some(GeometryValue::Point { position }) => self.transformed_position(g, position),
            other => panic!("slot 50 (point_value) of {g:?} with the value {other:?} needs a point"),
        }
    }
}

/// The counts of `DCM2_equal_size_util` (0x486770) that the port reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct EqualSizeCounts {
    /// The sum of the active hes nodes (+1064)
    pub(crate) active_hes: usize,
    /// The sum of the active radius bonds (+1068)
    pub(crate) active_radius: i32,
    /// All nodes are free (+1076)
    pub(crate) free: bool,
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

    /// The compute moves the point m onto the intersection of the axis of p and q (x = 0) and the line k (y = 0).
    /// `DCM2_g_g_g_g_compute` applies the same translation to the geometry of m.
    #[test]
    fn the_compute_of_the_code_27_moves_the_point_to_the_axis_on_its_line() {
        use d3u::geom::Vec2;

        use crate::model::geometry::GeometryValue;
        use crate::model::status::TStatus;
        use crate::model::transform::Transform2d;
        use crate::model::view::ApplyState;

        let (mut s, [m, ..], _) = midpoint(false);
        s.globals.apply_state = ApplyState(12);
        s.geometry_mut(m).cached = Some(GeometryValue::Point {
            position: Vec2::new(0.5, 0.25),
        });
        let active = s.active_bonds(m);
        let h = [active[0], active[1], active[2]];
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.two_equal_d_plus_one_compute(h, 1, &mut t), TStatus::Exact);
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, -0.5, -0.25));
        assert_eq!(s.g_g_g_g_compute(h, false), TStatus::Exact);
        assert_eq!(s.slot_50_point(m), Vec2::new(0.0, 0.0));
    }

    /// Three bonds with no two internal distances of one equal size give the result 0 of the compute, with no change
    /// of the transform.
    #[test]
    fn the_compute_of_bonds_with_no_two_internal_distances_fails() {
        use crate::model::status::TStatus;
        use crate::model::transform::Transform2d;

        let (mut s, [m, ..], own) = midpoint(false);
        let c = s
            .active_bonds(m)
            .into_iter()
            .find(|&h| s.bonds[h].d_node == own)
            .expect("the COINCIDENT");
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.two_equal_d_plus_one_compute([c, c, c], 1, &mut t), TStatus::Failed);
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 0.0, 0.0));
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

    /// The set test (0x9246e0) gives the result of the util test if each bond is on a point. A bond on a line in the
    /// util gives `false` before the util test.
    #[test]
    fn the_set_test_needs_each_bond_on_a_point() {
        let (s, [m, _, _, l, _], _) = midpoint(false);
        let mut u = s.resolving_util(m);
        assert!(s.two_equal_d_plus_one_set_resolvable(&u));
        let on_line = s.active_bonds(l)[0];
        u.bonds[0] = on_line;
        assert!(!s.two_equal_d_plus_one_set_resolvable(&u));
        assert!(!s.two_equal_d_plus_one_set_resolvable(&crate::system::resolve::ResolvingUtil::default()));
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

    /// `two_equal_d_plus_one` needs two point partners of the internal distances.
    #[test]
    fn two_equal_d_plus_one_needs_two_point_partners() {
        let (mut s, [m, p, ..], own) = midpoint(false);
        let active = s.active_bonds(m);
        let array = [active[0], active[1], active[2]];
        let split = s
            .two_equal_d_plus_one(array)
            .expect("two internal distances and a COINCIDENT");
        assert_eq!(split.other.map(|h| s.bonds[h].d_node), Some(own));
        s.geometry_mut(p).kind = crate::model::kinds::GeometryKind::LINE;
        assert_eq!(s.two_equal_d_plus_one(array), None);
    }

    /// The root of m with the axis x = 0 of p and q and the COINCIDENT to the line y = 0 is the root of
    /// `DCM2_r_2d`, in each sequence of the three support bonds.
    #[test]
    fn the_root_of_three_support_bonds_of_the_code_27_is_the_root_of_the_axis_and_the_third_bond() {
        let (mut s, [m, ..], _) = midpoint(false);
        let active = s.active_bonds(m);
        let root = s.g_g_g_g_root_keep([active[0], active[1], active[2]], None);
        assert_eq!(root, 1);
        let mut keep = true;
        assert_eq!(
            s.g_g_g_g_root_keep([active[2], active[0], active[1]], Some(&mut keep)),
            1
        );
    }

    /// The two internal distances of m resolve their equal size: the array +536 gets the two hes nodes, and the
    /// status becomes 11. A second call does not change it.
    #[test]
    fn two_coupled_internal_distances_resolve_their_equal_size() {
        let (mut s, [m, ..], own) = midpoint(false);
        let stack = s.active_bonds(m);
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let h = stack
            .iter()
            .copied()
            .find(|&h| s.bonds[h].d_node != own)
            .expect("an internal distance");
        let size = s.equal_size_of_d(s.bonds[h].d_node).expect("its equal size");
        s.resolve_coupled_equal_distances_in(main, &stack, unknown);
        assert_eq!(s.s_status(size), super::super::RESOLVED);
        assert_eq!(s.equal_size(size).defining.as_ref().map(Vec::len), Some(2));
        let sequence = s.g_nodes[size].sequence;
        s.resolve_coupled_equal_distances_in(main, &stack, unknown);
        assert_eq!(s.g_nodes[size].sequence, sequence);
    }

    /// One internal distance in the stack does not resolve the equal size.
    #[test]
    fn one_internal_distance_does_not_resolve_its_equal_size() {
        let (mut s, [m, ..], own) = midpoint(false);
        let stack: Vec<_> = s
            .active_bonds(m)
            .into_iter()
            .filter(|&h| s.bonds[h].d_node != own)
            .take(1)
            .collect();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let size = s.equal_size_of_d(s.bonds[stack[0]].d_node).expect("its equal size");
        s.resolve_coupled_equal_distances_in(main, &stack, unknown);
        assert_ne!(s.s_status(size), super::super::RESOLVED);
        assert_eq!(s.equal_size(size).defining, None);
    }

    /// The s index of m on the line y = 0, with the axis x = 0 of p and q, is the s index of two perpendicular lines.
    #[test]
    fn the_s_index_of_the_code_27_uses_the_axis_of_the_two_points() {
        let (mut s, [m, ..], _) = midpoint(false);
        let value = s.two_equal_d_plus_one_s_index(m);
        assert_eq!(value.to_bits(), 1.0_f64.to_bits(), "the value {value}");
    }
}
