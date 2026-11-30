//! The common line of two point distances: `common_line_for_pp_pp_translate` (0x946750, task G.7).
//!
//! `DCM2_rigid_set_g_g_root` (0x946e30) and `DCM2_rigid_set_g_g_compute` (0x2fad50) call the function for two
//! bonds of the effective type 0 (DISTANCE). A result that is not null goes to the third end (+48) of the two bonds.
//! Then `r_pp_pp_translate` and `t_pp_pp_translate` use the direction of that line.

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::enums::AllowCircleInversion;

use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};
use crate::system::type_classes::{GComp, TypeClass};

/// The bit 0 of the d node flags (+296): an identity d node.
const D_IDENTITY: u32 = 1;

impl<F: Application> System<F> {
    /// The entry tests of `common_line_for_pp_pp_translate` (0x946750), which call nothing: `true` if the function
    /// continues past them. O(1).
    ///
    /// 1. The type of `p1` (+208 → +24) is not 12 or 2 (a circle): `false` (0x9467e2).
    /// 2. The type of `p2` is not 12 or 2: `false` (0x94680a).
    /// 3. The type of `g1` is not 0 (a point): `false` (0x946826).
    /// 4. The identity class (+144) of `g2` is 0 or less, or the identity class of `g1` is a different class: `false`
    ///    (decompiled lines 92 thru 96).
    ///
    /// Measured with `gdb` in `x2_comsol_circles`: the six calls with two circle partners (two from the root, four
    /// from the compute) have `g1 == g2`, a line, thus the result is `false` at step 3.
    pub(in crate::system) fn common_line_entry(
        &self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        p1: Id<GNode>,
        p2: Id<GNode>,
    ) -> bool {
        let circle = |g: Id<GNode>| {
            let kind = self.geometry(g).kind;
            kind == GeometryKind::FIXED_RADIUS_CIRCLE || kind == GeometryKind::CIRCLE
        };
        if !circle(p1) || !circle(p2) || self.geometry(g1).kind != GeometryKind::POINT {
            return false;
        }
        let class = self.g_nodes[g2].identity_class;
        class > 0 && self.g_nodes[g1].identity_class == class
    }

    /// `common_line_for_pp_pp_translate(g1, g2, p1, p2)` (0x946750): the line node whose geometry becomes the third
    /// end of two distance bonds, or `None` (null). `g1` and `g2` are the nodes of the two bonds, and `p1` and `p2`
    /// are their partners. O(c·b) in the classes and the bond items of the type class search.
    ///
    /// 1. [`Self::common_line_entry`] gives `false`: `None`.
    /// 2. [`Self::can_be_inverted`] of `p1`, then of `p2` (the second call only if the first gives `false`): `true`
    ///    gives `None`.
    /// 3. With `use_type_classes` (the manager globals byte +16, option 1038100, or option 10510 more than 0), and a
    ///    point class (`DCM2_g_node::point_class`, 0xb37380) for `p1` and for `p2`: the same class gives `None`. Else
    ///    slot 47 of the class of `p1` (`mutual_coincident(class of p2, 1025, stack, false)`) gives the line classes
    ///    that are COINCIDENT to the two centres. The first entry from the top of the stack whose class has the kind
    ///    1025 (the class +8 → +44) gives the node of the first type node of that class (+80 → +56). No such entry
    ///    gives `None`.
    /// 4. Else (LABEL_26) the concentric walk ([`Self::common_line_by_concentric_walk`]).
    ///
    /// # Panics
    ///
    /// For a node with no partition (`point_class`), and where [`Self::can_be_inverted`], `mutual_coincident`, and
    /// the concentric walk panic.
    pub(in crate::system) fn common_line_for_pp_pp_translate(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        p1: Id<GNode>,
        p2: Id<GNode>,
    ) -> Option<Id<GNode>> {
        if !self.common_line_entry(g1, g2, p1, p2) {
            return None;
        }
        if self.can_be_inverted(p1) || self.can_be_inverted(p2) {
            return None;
        }
        let classes = if self.use_type_classes() {
            let class = |g| self.node_class(g, GComp::POSITION);
            class(p1).and_then(|c1| class(p2).map(|c2| (c1, c2)))
        } else {
            None
        };
        let Some((c1, c2)) = classes else {
            return self.common_line_by_concentric_walk(p1, p2);
        };
        if c1 == c2 {
            return None;
        }
        let entries = self.mutual_coincident_classes(c1, c2, GComp::LINE, false);
        let class = entries
            .iter()
            .map(|e| e.class)
            .find(|&c| self.type_classes.classes[c].kind() == GComp::LINE)?;
        let members = &self.type_classes.classes[class].members;
        Some(
            *members
                .first()
                .expect("a line class of mutual_coincident has a type node (+80)"),
        )
    }

    /// The concentric walk of `common_line_for_pp_pp_translate` (0x946750, LABEL_26): the line through the centres of
    /// the two circles `p1` and `p2`. O(n·b) in the nodes and bonds of the walk.
    ///
    /// 1. c1 and c2 are `concentric_point(p1, false)` and `concentric_point(p2, false)` ([`Self::concentric_point`]).
    ///    A null c1 or c2 gives `None`.
    /// 2. S1 = `store_all_bonds(c1, COINCIDENT, stack, null)` ([`Self::store_all_bonds_of_kind`]), and S2 =
    ///    `DCM2_g_node_util::stack_concentric(c2, false, stack)` ([`Self::stack_concentric`]).
    /// 3. For each bond of S1 from the top whose other node L is a line: the first point of S2 from the top that is
    ///    `all_coincident_to(L)` ([`Self::all_coincident_to`]) adds `stack_identicals` of `original(L)` (slot 62,
    ///    [`Self::stack_identicals_of_family`]) to the stack S3.
    /// 4. The result is the node of S3 with the smallest creation number (slot 22), with the first such node from
    ///    the top for equal numbers. The search starts from the creation counter of the manager (slot 28 of the node
    ///    of the first bond, then +2696 → +36) plus 1. An empty S3 gives `None`.
    ///
    /// The original returns the geometry (+208) of the node. The port returns the node.
    ///
    /// # Panics
    ///
    /// For a node in S3 whose creation number has no port (slot 310), and if no node of S3 has a creation number less
    /// than the start (the original reads a null node).
    fn common_line_by_concentric_walk(&self, p1: Id<GNode>, p2: Id<GNode>) -> Option<Id<GNode>> {
        let c1 = self.concentric_point(p1, false)?;
        let c2 = self.concentric_point(p2, false)?;
        let mut bonds = Vec::new();
        self.store_all_bonds_of_kind(c1, ConstraintKind::COINCIDENT, None, &mut bonds);
        let concentric = self.stack_concentric(c2);
        let mut lines = Vec::new();
        for &h in bonds.iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let on_line = concentric
                .iter()
                .rev()
                .any(|&n| self.geometry(n).kind == GeometryKind::POINT && self.all_coincident_to(n, line));
            if on_line {
                let original = self.split_original(line);
                lines.extend(self.stack_identicals_of_family(original));
            }
        }
        if lines.is_empty() {
            return None;
        }
        let mut best = None;
        let mut least = self.globals.geometry_counter.wrapping_add(1);
        for &n in lines.iter().rev() {
            let number = self.creation_number(n).unwrap_or_else(|e| panic!("{e}"));
            if number < least {
                best = Some(n);
                least = number;
            }
        }
        Some(best.expect("a node of the common line walk has a creation number less than the counter plus 1"))
    }

    /// `DCM2_g_node_util::stack_concentric(g, false, stack)` (0x60b630) with the static `stack_concentric` (0x602eb0):
    /// the nodes that a chain of `CONCENTRIC` bonds connects to `g`, in the push sequence (`g` is at the bottom). O(n·b)
    /// in the nodes and bonds of the walk.
    ///
    /// Each step flags its node and the identicals of the node (`set_flag_on_identicals(F, null, null, false)`,
    /// [`Self::ctf_set_flag_on_identicals`]), and pushes the node. Then the `CONCENTRIC` bonds of the node
    /// (`store_all_bonds(2)` into a shared stack, passive bonds also) are popped one at a time from the top: the
    /// other node of each bond gets the same step if it has no flag at the pop.
    pub(in crate::system) fn stack_concentric(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flag = HashSet::new();
        let mut out = Vec::new();
        self.stack_concentric_step(g, &mut flag, &mut out);
        out
    }

    /// One step of [`Self::stack_concentric`]. O(n·b).
    fn stack_concentric_step(&self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>, out: &mut Vec<Id<GNode>>) {
        self.ctf_set_flag_on_identicals(g, None, false, flag);
        out.push(g);
        let mut bonds = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::CONCENTRIC, None, &mut bonds);
        while let Some(h) = bonds.pop() {
            let other = self.other_node(h);
            if !flag.contains(&other) {
                self.stack_concentric_step(other, flag, out);
            }
        }
    }

    /// `DCM2_g_node_util::stack_identicals(g, F, stack, null, true, true, false, true)` (0x606310) with a new flag F:
    /// `g`, then depth first each node that an identity bond (bit 0 of d +296) of the bond list (+168) connects, all
    /// bonds from the head (passive bonds also), then each split child (`DCM2_g_node::child(i)` from the index 0). A
    /// node with the flag is not pushed again. The result is in the push sequence. O(n + b) in the family.
    fn stack_identicals_of_family(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut flag = HashSet::new();
        let mut out = Vec::new();
        self.stack_identicals_of_family_step(g, &mut flag, &mut out);
        out
    }

    /// One step of [`Self::stack_identicals_of_family`]. O(n + b).
    fn stack_identicals_of_family_step(&self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>, out: &mut Vec<Id<GNode>>) {
        out.push(g);
        flag.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.other_node(h);
            if !flag.contains(&other) {
                self.stack_identicals_of_family_step(other, flag, out);
            }
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            if child != g && !flag.contains(&child) {
                self.stack_identicals_of_family_step(child, flag, out);
            }
        }
    }

    /// The common line step of `DCM2_rigid_set_g_g_root` (0x946e30) and `DCM2_rigid_set_g_g_compute` (0x2fad50) for
    /// the bonds `h` with their bond data `b`, after [`Self::common_line_entry`] gave `true`. O(c·b), as
    /// [`Self::common_line_for_pp_pp_translate`].
    ///
    /// If `common_line_for_pp_pp_translate` gives a line, the geometry of the line (+208 of the node) goes to the
    /// third end (+48) of the two bonds. Then `DCM2_r_pp_pp_translate` and `DCM2_t_pp_pp_translate` read its
    /// direction. The bonds must borrow no spline ([`BondData::detached`]), because `can_be_inverted` can write the
    /// cache of a geometry while the bonds stay. `function` and `address` name the caller in the stop of a spline.
    ///
    /// # Panics
    ///
    /// As [`Self::common_line_for_pp_pp_translate`].
    pub(in crate::system) fn load_common_line(
        &mut self,
        h: [Id<Bond>; 2],
        mut b: [BondData<'static>; 2],
        function: &str,
        address: u32,
    ) -> [BondData<'static>; 2] {
        let [g1, g2] = h.map(|x| self.bonds[x].g_node);
        let [p1, p2] = h.map(|x| self.partner(x));
        if let Some(line) = self.common_line_for_pp_pp_translate(g1, g2, p1, p2) {
            let third = self.bond_geometry(line).detached(function, address, "B.3");
            for x in &mut b {
                x.third = Some(third);
            }
        }
        b
    }

    /// `DCM2_g_node::point_class()` (0xb37380) for `GComp::POSITION`, and `line_class()` (0xb373e0) for
    /// `GComp::LINE`: the class of the kind `comp` of the type node of `g` (+440) in the active types table of its
    /// partition (+56 → +216), or `None`. O(1) for a class.
    ///
    /// # Panics
    ///
    /// For a node that is not in the list of a partition, and where `TypeClasses::type_class` panics.
    pub(in crate::system) fn node_class(&self, g: Id<GNode>, comp: GComp) -> Option<Id<TypeClass>> {
        let tt = self.active_tt(self.partition_of(g));
        self.type_classes.type_class(g, comp, tt)
    }

    /// `DCM2_geometry::can_be_inverted()` (0x5bbb40) of the geometry of `g`: `true` if the circle can become
    /// inverted. The function writes the cache of the answer into the flag word +372 (refer to
    /// [`Self::can_be_inverted_with`]). O(1), plus one callback at most.
    pub(in crate::system) fn can_be_inverted(&mut self, g: Id<GNode>) -> bool {
        let (answer, word) = self.can_be_inverted_with(g, self.geometry(g).flags_372);
        if let Some(word) = word {
            self.geometry_mut(g).flags_372 = word;
        }
        answer
    }
}

/// `DCM2_geometry::cache_allow_circle_inversion(a)` (0x5bb9e0): the flag word +372 after the cache of the answer `a`.
/// The answer 3 (`DEFAULT`) becomes `option`, the typed value of option 10130. O(1).
///
/// - 0 (`ON`): the bits 1 and 2 are set, and bit 3 is clear.
/// - 2 (`OFF_STRICT`): the bits 1 and 3 are set, and bit 2 is clear.
/// - Each other value (`OFF`): bit 1 is set, and the bits 2 and 3 are clear.
pub(super) const fn cached_inversion(word: u32, answer: i32, option: i32) -> u32 {
    let answer = if answer == AllowCircleInversion::Default as i32 {
        option
    } else {
        answer
    };
    if answer == AllowCircleInversion::On as i32 {
        (word | 6) & !8
    } else if answer == AllowCircleInversion::OffStrict as i32 {
        (word & !0xE) | 0xA
    } else {
        ((word & !6) | 2) & !8
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::super::answers::{INVERSION_ALLOWED, INVERSION_CACHED};
    use super::cached_inversion;
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;
    use dcm_types::enums::Option as DcmOption;

    /// A system with the nodes of `shapes`, in this order.
    fn nodes(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let mut ids = Vec::new();
        for (app, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(app, shape);
            ids.push(s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node"));
        }
        (s, ids)
    }

    #[test]
    fn a_line_with_two_circle_partners_has_no_common_line() {
        let (mut s, g) = nodes(&[
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([3.0, 0.0], 1.0),
        ]);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
    }

    #[test]
    fn a_point_with_a_partner_that_is_not_a_circle_has_no_common_line() {
        let (mut s, g) = nodes(&[
            Shape::Point([0.0, 1.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([3.0, 0.0]),
        ]);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[2], g[1]), None);
    }

    #[test]
    fn two_points_of_different_identity_classes_have_no_common_line() {
        let (mut s, g) = nodes(&[
            Shape::Point([0.0, 1.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([3.0, 0.0], 1.0),
            Shape::Point([0.0, 2.0]),
        ]);
        // The class 0 of the second point gives null, and so does a different class of the first point.
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
        s.g_nodes[g[3]].identity_class = 2;
        s.g_nodes[g[0]].identity_class = 1;
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[3], g[1], g[2]), None);
    }

    /// A point in the identity class 1 with two circle partners.
    fn point_and_circles() -> (System<TestApp>, Vec<Id<GNode>>) {
        let (mut s, g) = nodes(&[
            Shape::Point([0.0, 1.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([3.0, 0.0], 1.0),
        ]);
        s.g_nodes[g[0]].identity_class = 1;
        (s, g)
    }

    #[test]
    fn the_cache_of_the_inversion_answer_sets_the_bits_of_the_answer() {
        // ON, OFF, OFF_STRICT, and DEFAULT with the option OFF, from a word with the bits 0 and 3.
        assert_eq!(cached_inversion(9, 0, 1), 7);
        assert_eq!(cached_inversion(9 | 4, 1, 1), 3);
        assert_eq!(cached_inversion(9 | 4, 2, 1), 11);
        assert_eq!(cached_inversion(9, 3, 1), 3);
        assert_eq!(cached_inversion(9, 3, 0), 7);
    }

    #[test]
    fn an_application_circle_caches_the_answer_of_the_application() {
        let (mut s, g) = point_and_circles();
        // The test application gives DEFAULT, and the option 10130 is OFF by default.
        assert!(!s.can_be_inverted(g[1]));
        assert_eq!(s.geometry(g[1]).flags_372 & 0xE, INVERSION_CACHED);
        // With the cache, the answer comes from the bits: the option has no effect.
        assert!(s.globals.options.set_public(DcmOption::AllowCircleInversionOn));
        assert!(!s.can_be_inverted(g[1]));
        assert!(!s.can_be_inverted(g[0]), "a point is not a circle");
    }

    #[test]
    fn a_circle_that_can_be_inverted_gives_no_common_line() {
        let (mut s, g) = point_and_circles();
        assert!(s.globals.options.set_public(DcmOption::AllowCircleInversionOn));
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
        assert_eq!(s.geometry(g[1]).flags_372 & 0xE, INVERSION_CACHED | INVERSION_ALLOWED);
        assert_eq!(s.geometry(g[2]).flags_372 & 0xE, 0, "the second partner is not asked");
    }

    #[test]
    fn circles_with_no_concentric_point_have_no_common_line_without_type_classes() {
        let (mut s, g) = point_and_circles();
        s.globals.options.set_key(10510, 0, || false);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
    }

    /// The point, the two circles, their two centres with a `CONCENTRIC` each, and the line through the two centres
    /// with a `COINCIDENT` to each, with no type classes. Each node gets its own identity class, from 1. The result is
    /// the system and the point, the two circles, the two centres, and the line.
    fn centres_on_a_line() -> (System<TestApp>, Vec<Id<GNode>>) {
        let (mut s, g) = nodes(&[
            Shape::Point([0.0, 1.0]),
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([3.0, 0.0], 1.0),
            Shape::Point([0.0, 0.0]),
            Shape::Point([3.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
        ]);
        for (app, kind, x, y) in [
            (10, DType::Concentric, g[1], g[3]),
            (11, DType::Concentric, g[2], g[4]),
            (12, DType::Coincident, g[5], g[3]),
            (13, DType::Coincident, g[5], g[4]),
        ] {
            s.app.dimensions.insert(app, (kind, 0.0));
            s.add_d(AppPtr::from_addr(app), x, y).expect("add_d gives a node");
        }
        for (class, &node) in (1..).zip(&g) {
            s.g_nodes[node].identity_class = class;
        }
        s.globals.options.set_key(10510, 0, || false);
        (s, g)
    }

    #[test]
    fn the_concentric_walk_gives_the_line_through_the_two_centres() {
        let (mut s, g) = centres_on_a_line();
        assert_eq!(s.stack_concentric(g[4]), vec![g[4], g[2]]);
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), Some(g[5]));
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[2], g[1]), Some(g[5]));
    }

    #[test]
    fn the_concentric_walk_needs_a_line_on_the_two_centres() {
        let (mut s, g) = centres_on_a_line();
        // With the identity class 0, the second centre is not coincident to the class of the line.
        s.g_nodes[g[5]].identity_class = 0;
        assert_eq!(s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]), None);
    }
}
