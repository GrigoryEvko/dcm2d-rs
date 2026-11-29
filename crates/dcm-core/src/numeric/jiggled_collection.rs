//! `DCubed_dcm2_num_solv_helpers::DCM2_jiggled_collection` (constructor 0x760f30, destructor 0x760b50): the
//! jiggle of the drag partners and the frozen neighbours of a subdiagram before the trial solve of
//! `solve_constraints(check, rank, count)` (0x766e70), and the reset after it (task N.3, part q).
//!
//! # The measured calls of `c8_over_defined` (`gdb`)
//!
//! The scenario makes four collections. The two of step 33 (the over-defined `re_evaluate`, with 2 members and 2
//! fixed neighbours) jiggle no node. Each of the two of step 70 (the drag, with 1 member and 3 fixed neighbours)
//! jiggles one node: the drag partner of the member, a point with no application node, the fixed state 0, and the
//! identity class 6. The counter is 1, thus the factor is 0.1. `solve_equivalences` makes no change in the jiggle and
//! in the destructor. The destructor resets the node (slot 241) and calls `solve_equivalences` again. The second
//! list of the destructor (slot 312) is empty.
//!
//! The bits of the jiggle transform and the jiggle of a frozen neighbour are from reading only.
//!
//! # The census of `solve_equivalences` (task NS.3, `gdb`)
//!
//! In 35 CAD models of the profile `cad` (for example the seeds 6471, 3251, 11022, and 233), the sequence of the
//! calls of `solve_equivalences` and of the `DCM2_gm_make_*` functions in them agrees with the port up to the first
//! stop of the port: `DCM2_gm_make_identical` of circles and lines, `DCM2_gm_make_concentric` of points and circles,
//! and four `DCM2_gm_make_parallel` of lines in the seed 233. No model of the census calls `DCM2_gm_make_perpendicular`
//! or one of the radius functions, thus these paths are from reading only.

use dcm_frustum::app::Application;

use super::equivalence::a_concentric_type;
use super::subdiagram::{NumericG, Subdiagram};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::jiggle::PerturbationGenerator;
use crate::system::nodes::{FixedState, GNode};

/// The factor of the counter in `jiggle` (the double at 0xb883f0)
const COUNTER_FACTOR: f64 = 0.1;

/// The counter wraps to 1 when it gets to this value (`cmp eax, 0Bh` at 0x760cf0)
const COUNTER_LIMIT: i32 = 11;

/// `DCM2_numeric_g::comp(c)` (0x74d390): the column (+16) of the component `c`, or of the component 0 if `c` is not
/// a component (less than 0, or not less than the count +48). O(1).
///
/// # Panics
///
/// For a record with no component: the original reads the null array.
fn column(r: &NumericG, c: i32) -> i32 {
    let k = usize::try_from(c).ok().filter(|&k| k < r.columns.len()).unwrap_or(0);
    r.columns[k]
}

/// The data of a `DCM2_jiggled_collection` that the port keeps: the counter and the jiggled nodes.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct JiggledCollection {
    /// The counter (+24). The constructor writes 1, and each jiggle increments it, with a wrap from 10 to 1.
    pub counter: i32,
    /// The stack of the jiggled g nodes (+1056 thru +1080). The last item is the last jiggled node.
    pub jiggled: Vec<Id<GNode>>,
}

impl JiggledCollection {
    /// The start of the constructor (0x760f30): the counter 1 and no jiggled node.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            counter: 1,
            jiggled: Vec::new(),
        }
    }

    /// The next counter after a jiggle: `counter + 1`, or 1 if that value is 11 or more (0x760ced thru 0x760cf6).
    #[must_use]
    pub const fn next_counter(counter: i32) -> i32 {
        let next = counter + 1;
        if next >= COUNTER_LIMIT { 1 } else { next }
    }
}

impl Default for JiggledCollection {
    fn default() -> Self {
        Self::new()
    }
}

impl<F: Application> System<F> {
    /// `DCM2_jiggled_collection::jiggle(g)` (0x760c40). O(n) in the records for [`Self::solve_equivalences`].
    ///
    /// 1. `DCM2_perturbation_generator(mg, g2)` (0xb29fe0): the translation and the rotation, the mode 0, and the
    ///    size 1.0 ([`PerturbationGenerator::with_size`]).
    /// 2. `make_transform3(geometry, counter · 0.1)` gives T (`cvtsi2sd`, then `mulsd`).
    /// 3. Slot 236 of `g` (`transform_geometry(T, false)`, 0x591660) applies T.
    /// 4. [`Self::solve_equivalences`] of `g`.
    /// 5. `g` goes onto the stack of the collection, and the counter gets [`JiggledCollection::next_counter`].
    pub fn jiggle(&mut self, s: &Subdiagram, collection: &mut JiggledCollection, g: Id<GNode>) {
        let generator = PerturbationGenerator::with_size(&self.globals, 1.0);
        let t = generator.make_transform3(f64::from(collection.counter) * COUNTER_FACTOR);
        self.transform_geometry(g, &t);
        self.solve_equivalences(s, g);
        collection.jiggled.push(g);
        collection.counter = JiggledCollection::next_counter(collection.counter);
    }

    /// The destructor `~DCM2_jiggled_collection()` (0x760b50): each jiggled node, from the last to the first, gets
    /// slot 241 (`reset_geometry_transform(false)`, 0x591810) and [`Self::solve_equivalences`]. O(j·n) in the
    /// jiggled nodes and the records.
    ///
    /// Slot 241 does nothing for a node with a type bit of 0xA703800. Else it is `DCM2_geometry::reset_transform(false)`
    /// (geometry slot 27, [`Self::reset_transform`]). The second list of the destructor (slot 312 of the directed d
    /// nodes, +2120) is empty, because the constructor of the port adds no d node to it.
    pub fn reset_jiggled_collection(&mut self, s: &Subdiagram, collection: &mut JiggledCollection) {
        while let Some(g) = collection.jiggled.pop() {
            if !self.geometry(g).is_not_geometry() {
                self.reset_transform(g, false);
            }
            self.solve_equivalences(s, g);
        }
    }

    /// `DCM2_subdiagram::solve_equivalences(g)` (0x760700): move each record that is equivalent to `g` with the same
    /// columns onto `g`. O(n·k) in the records and their components.
    ///
    /// The records are the members, and also the fixed neighbours if `g` is frozen (+140 = 1). A record of `g` itself
    /// or of a node with a type bit of 0xA703800 does not change. For each other record h:
    ///
    /// 1. If `g` and h have the same identity class (+144, more than 0) and each component of `g` has the column of
    ///    the same component of h, `DCM2_gm_make_identical(h, g)` ([`Self::gm_make_identical`]). Then the next
    ///    record.
    /// 2. If `g` is a concentric geometry (the types 0, 2, 3, 12, and 17), h has its concentric class (+152), and
    ///    the components 0 and 1 have the same columns: `DCM2_gm_make_concentric(h, g)` ([`Self::make_concentric`]).
    /// 3. If h has an angle component (`angle_component` ≥ 0) and `g` is an angular geometry: with the parallel class
    ///    of `g` (`DCM2_g_node::parallel`) and the same column of the two angle components,
    ///    `DCM2_gm_make_parallel(h, g)`. Else, with the perpendicular classes and the same angle columns,
    ///    `DCM2_gm_make_perpendicular(h, g)`.
    /// 4. A circle `g` (the types 2 and 12) with the equal radius class of h (`equal_radius(h, false)`) and the same
    ///    column of the component 2: `DCM2_gm_make_radii_equal(h, g)`. An ellipse `g` (type 3): the same steps for
    ///    the major radius (`equal_major_radius`, component 3) and the minor radius (`equal_minor_radius`, component
    ///    4).
    ///
    /// The columns are `DCM2_numeric_g::comp(c)` (0x74d390): the column of the component `c`, or of the component 0
    /// for a number that is not a component.
    ///
    /// # Panics
    ///
    /// If `g` has no record, if a record has no component, and for the panics of the geometry functions.
    pub fn solve_equivalences(&mut self, s: &Subdiagram, g: Id<GNode>) {
        let record = |x: Id<GNode>| -> &NumericG {
            s.g.iter()
                .chain(&s.fixed)
                .find(|r| r.node == x)
                .expect("each node of solve_equivalences (0x760700) has a record")
        };
        let own = record(g).clone();
        let kind = self.geometry(g).kind.0;
        let own_angle = self.subdiagram_angle_component(s, g);
        let count = if self.g_nodes[g].fixed == FixedState::FROZEN {
            s.g.len() + s.fixed.len()
        } else {
            s.g.len()
        };
        let others: Vec<Id<GNode>> = s.g.iter().chain(&s.fixed).take(count).map(|r| r.node).collect();
        for h in others {
            if h == g || self.geometry(h).is_not_geometry() {
                continue;
            }
            let theirs = record(h).clone();
            let same = |c: i32, d: i32| column(&own, c) == column(&theirs, d);
            let class = self.g_nodes[g].identity_class;
            let n = i32::try_from(own.columns.len()).unwrap_or(i32::MAX);
            if class > 0 && class == self.g_nodes[h].identity_class && (0..n).all(|c| same(c, c)) {
                self.gm_make_identical(h, g);
                continue;
            }
            if a_concentric_type(kind) && self.concentric(g, h) && same(0, 0) && same(1, 1) {
                self.make_concentric(h, g);
            }
            let angle = self.subdiagram_angle_component(s, h);
            if angle >= 0 && self.an_angular_geometry(g) {
                if self.same_parallel_class(g, h) && same(own_angle, angle) {
                    self.gm_make_parallel(h, g);
                } else if self.perpendicular_classes(g, h) && same(own_angle, angle) {
                    self.gm_make_perpendicular(h, g);
                }
            }
            match kind {
                2 | 12 if self.equal_radius_classes(g, h) && same(2, 2) => self.make_radii_equal(h, g),
                3 => {
                    if self.equal_major_radius(g, h) && same(3, 3) {
                        self.gm_make_ellipse_radii_equal(h, g, false);
                    }
                    if self.equal_minor_radius(g, h) && same(4, 4) {
                        self.gm_make_ellipse_radii_equal(h, g, true);
                    }
                }
                _ => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The subdiagram of the line 2 of the free angle lines after `process_for_resolve`: the members are the line 2
    /// and the point 3, and the fixed neighbours are the line 1 and the point 4.
    fn processed() -> (System<crate::system::test_app::TestApp>, Subdiagram) {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        (s, sub)
    }

    #[test]
    fn the_counter_wraps_from_10_to_1() {
        let mut counter = JiggledCollection::new().counter;
        let mut seen = vec![counter];
        for _ in 0..11 {
            counter = JiggledCollection::next_counter(counter);
            seen.push(counter);
        }
        assert_eq!(seen, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 1, 2]);
        assert_eq!(JiggledCollection::default(), JiggledCollection::new());
    }

    /// The jiggle moves the fixed point 4 by the transform of the factor 0.1 and increments the counter. The reset
    /// of the destructor gives back the start position.
    #[test]
    fn the_jiggle_of_a_point_and_its_reset() {
        let (mut s, sub) = processed();
        let p4 = sub
            .fixed
            .iter()
            .map(|r| r.node)
            .find(|&g| s.geometry(g).kind.0 == 0)
            .expect("the fixed point 4");
        let view = s.bond_globals().view;
        let before = s.bond_geometry(p4).value(&view);
        let mut collection = JiggledCollection::new();
        s.jiggle(&sub, &mut collection, p4);
        assert_eq!(collection.counter, 2);
        assert_eq!(collection.jiggled, [p4]);
        let expected = PerturbationGenerator::with_size(&s.globals, 1.0)
            .make_transform3(0.1)
            .apply_with_tolerance(before, view.epsilon);
        let view = s.bond_globals().view;
        let jiggled = s.bond_geometry(p4).value(&view);
        assert_ne!(jiggled, before);
        assert_eq!(jiggled, expected);
        s.reset_jiggled_collection(&sub, &mut collection);
        assert!(collection.jiggled.is_empty());
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(p4).value(&view), before);
    }

    /// A member point with the identity class and the columns of the jiggled point moves onto it
    /// (`DCM2_gm_make_identical`). A different column stops the move.
    #[test]
    fn an_identical_member_follows_the_jiggled_point() {
        let (mut s, mut sub) = processed();
        let p4 = sub
            .fixed
            .iter()
            .map(|r| r.node)
            .find(|&g| s.geometry(g).kind.0 == 0)
            .expect("the fixed point 4");
        let i3 = sub
            .g
            .iter()
            .position(|r| s.geometry(r.node).kind.0 == 0)
            .expect("the member point 3");
        let p3 = sub.g[i3].node;
        let columns = sub.fixed.iter().find(|r| r.node == p4).expect("p4").columns.clone();
        sub.g[i3].columns.clone_from(&columns);
        s.g_nodes[p3].identity_class = 5;
        s.g_nodes[p4].identity_class = 5;
        let view = s.bond_globals().view;
        let start = s.bond_geometry(p3).value(&view);
        let mut collection = JiggledCollection::new();
        s.jiggle(&sub, &mut collection, p4);
        let view = s.bond_globals().view;
        let gap = s.bond_geometry(p3).value(&view) - s.bond_geometry(p4).value(&view);
        assert!(gap.length() < 1.0e-12);
        assert_ne!(s.bond_geometry(p3).value(&view), start);
        // A different column: the member does not move.
        sub.g[i3].columns[1] -= 7;
        let moved = s.bond_geometry(p3).value(&view);
        s.jiggle(&sub, &mut collection, p4);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(p3).value(&view), moved);
        assert_eq!(collection.counter, 3);
    }

    /// The collection jiggles a frozen fixed neighbour (+140 = 1), and not a fixed neighbour with the fixed state 0.
    /// The reset gives back the start position.
    #[test]
    fn the_collection_jiggles_a_frozen_neighbour() {
        let (mut s, sub) = processed();
        let p4 = sub
            .fixed
            .iter()
            .map(|r| r.node)
            .find(|&g| s.geometry(g).kind.0 == 0)
            .expect("the fixed point 4");
        assert_eq!(s.g_nodes[p4].fixed, FixedState::FIXED);
        assert_eq!(s.jiggled_collection(&sub), JiggledCollection::new());
        s.g_nodes[p4].fixed = FixedState::FROZEN;
        let view = s.bond_globals().view;
        let before = s.bond_geometry(p4).value(&view);
        let mut collection = s.jiggled_collection(&sub);
        assert_eq!(
            (collection.jiggled.as_slice(), collection.counter),
            ([p4].as_slice(), 2)
        );
        let view = s.bond_globals().view;
        assert_ne!(s.bond_geometry(p4).value(&view), before);
        s.reset_jiggled_collection(&sub, &mut collection);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(p4).value(&view), before);
    }

    /// A member line with the parallel class and the angle column of the jiggled line turns parallel to it
    /// (`DCM2_gm_make_parallel`). With the perpendicular class, it turns perpendicular. Without the same angle column,
    /// it does not move.
    #[test]
    fn a_parallel_or_perpendicular_member_follows_the_jiggled_line() {
        let (mut s, mut sub) = processed();
        let l1 = sub
            .fixed
            .iter()
            .map(|r| r.node)
            .find(|&g| s.geometry(g).kind.0 == 1)
            .expect("the fixed line 1");
        let i2 = sub
            .g
            .iter()
            .position(|r| s.geometry(r.node).kind.0 == 1)
            .expect("the member line 2");
        let l2 = sub.g[i2].node;
        let a1 = usize::try_from(s.subdiagram_angle_component(&sub, l1)).expect("an angle component");
        let a2 = usize::try_from(s.subdiagram_angle_component(&sub, l2)).expect("an angle component");
        let fixed_column = sub.fixed.iter().find(|r| r.node == l1).expect("l1").columns[a1];
        let direction = |s: &System<crate::system::test_app::TestApp>, g: Id<GNode>| {
            let view = s.bond_globals().view;
            s.bond_geometry(g).direction(&view)
        };
        // Another angle column: no move.
        s.g_nodes[l1].classes[0] = 3;
        s.g_nodes[l2].classes[0] = 3;
        let start = direction(&s, l2);
        let mut collection = JiggledCollection::new();
        s.jiggle(&sub, &mut collection, l1);
        assert_eq!(direction(&s, l2), start);
        // The same angle column: parallel.
        sub.g[i2].columns[a2] = fixed_column;
        s.jiggle(&sub, &mut collection, l1);
        assert!(direction(&s, l1).cross(direction(&s, l2)).abs() < 1.0e-12);
        // The perpendicular classes: perpendicular.
        s.g_nodes[l2].classes[0] = -3;
        s.jiggle(&sub, &mut collection, l1);
        assert!(direction(&s, l1).dot(direction(&s, l2)).abs() < 1.0e-12);
        s.reset_jiggled_collection(&sub, &mut collection);
        assert!(collection.jiggled.is_empty());
    }
}
