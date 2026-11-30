//! The common line of two point distances: `common_line_for_pp_pp_translate` (0x946750, task G.7).
//!
//! `DCM2_rigid_set_g_g_root` (0x946e30) and `DCM2_rigid_set_g_g_compute` (0x2fad50) call the function for two
//! bonds of the effective type 0 (DISTANCE). A result that is not null goes to the third end (+48) of the two bonds.
//! Then `r_pp_pp_translate` and `t_pp_pp_translate` use the direction of that line.

use dcm_frustum::app::Application;
use dcm_types::enums::AllowCircleInversion;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::GNode;
use crate::system::type_classes::{GComp, TypeClass};

/// The option "allow circle inversion" (`FALLOW_CIRCLE_INVERSION`): its typed value is a
/// `DCM_allow_circle_inversion` (0 on, 1 off, 2 off strict).
const ALLOW_CIRCLE_INVERSION: i32 = 10130;

/// Bit 1 of the flag word +372 of a geometry: the answer of `circle_allow_inversion` is in the cache.
const INVERSION_CACHED: u32 = 2;
/// Bit 2 of the flag word +372: the cached answer lets the circle become inverted.
const INVERSION_ALLOWED: u32 = 4;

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
    /// 4. Else (LABEL_26) the walk of `concentric_point`, `store_all_bonds`, `stack_concentric`,
    ///    `all_coincident_to`, and `stack_identicals`.
    ///
    /// # Panics
    ///
    /// For the walk of step 4 (task G.7), for a node with no partition (`point_class`), and where
    /// [`Self::can_be_inverted`] and `mutual_coincident` panic.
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
            not_ported(
                "the concentric walk (LABEL_26) of common_line_for_pp_pp_translate with no point class",
                0x94_6750,
                "G.7",
            );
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
    /// inverted. O(1), plus one callback at most.
    ///
    /// 1. A type that is not 12 or 2 gives `false`. Slot 60 (`allow_circle_inversion`) is the base function in each
    ///    class.
    /// 2. With bit 1 of +372 (a cached answer), the result is bit 2 of +372.
    /// 3. Else a geometry that is not internal (slot 6) asks the application (`DCM2_frustum_wrapper::
    ///    circle_allow_inversion`, 0x55d780: no PGM pointer +48, thus the frustum slot 18 with the application pointer
    ///    +40). `cache_allow_circle_inversion` (0x5bb9e0) writes the answer into +372, and the result is bit 2.
    /// 4. An internal geometry gives `true` if option 10130 is 0 (on), and it writes no cache.
    pub(in crate::system) fn can_be_inverted(&mut self, g: Id<GNode>) -> bool {
        let geometry = self.geometry(g);
        if !matches!(geometry.kind.0, 2 | 12) {
            return false;
        }
        if geometry.flags_372 & INVERSION_CACHED != 0 {
            return geometry.flags_372 & INVERSION_ALLOWED != 0;
        }
        if self.geometry_internal(g) {
            return self.globals.options.get(ALLOW_CIRCLE_INVERSION) == AllowCircleInversion::On as i32;
        }
        let answer = self.app.circle_allow_inversion(geometry.app).0;
        let option = self.globals.options.get(ALLOW_CIRCLE_INVERSION);
        let geometry = self.geometry_mut(g);
        geometry.flags_372 = cached_inversion(geometry.flags_372, answer, option);
        geometry.flags_372 & INVERSION_ALLOWED != 0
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

    use super::{INVERSION_ALLOWED, INVERSION_CACHED, cached_inversion};
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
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
    #[should_panic(expected = "the concentric walk (LABEL_26) of common_line_for_pp_pp_translate with no point class")]
    fn no_type_classes_stop_at_the_concentric_walk() {
        let (mut s, g) = point_and_circles();
        s.globals.options.set_key(10510, 0, || false);
        let _ = s.common_line_for_pp_pp_translate(g[0], g[0], g[1], g[2]);
    }
}
