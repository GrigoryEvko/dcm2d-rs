//! The equivalences of a subdiagram (`DCM2_subdiagram::remove_equivalences`, 0xac21a0): a component of a record that
//! a concentric constraint makes equal to a component of a different record gets that record as its owner
//! (`ng_comp`, +24).
//!
//! # The measured path of `o4_tangent_circles` (task N.3, with `gdb`)
//!
//! In each of the three calls of `process_for_resolve`, the original does these calls in this sequence:
//!
//! 1. `remove_equivalence_with(line 1, 0, a3, a4)` and `remove_equivalence_with(point 4, 0, a3, a4)`, each one with
//!    `DCM2_equivalences_sorter::add(j, false, 0.0)`. `sort` does not sort.
//! 2. `remove_fixed_equivalence_with(line 1, 1)`: `a_concentric_geometry(point 4)` and `concentric(point 4, line 1)`.
//!    Then `remove_fixed_equivalence_with(point 4, 2)`.
//! 3. `remove_equivalence_with(line 1, 0, null, null)`: `a_concentric_geometry(circle 2)` and `concentric(circle 2,
//!    line 1)`.
//! 4. `remove_equivalence_with(point 4, 0, null, null)`: `concentric(circle 2, point 4)` is true, then
//!    `equivalence_path_between(point 4, circle 2, 1)` and `DCM2_gm_make_concentric(circle 2, point 4)`.
//!
//! `can_make_identical` and `concentric_set_solved` do not run.

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;

use super::children::{Record, index_record};
use super::components::owner_component;
use super::identity::ParallelMode;
use super::subdiagram::{NumericG, Subdiagram};
use crate::branch;
use crate::measure::roots::lines_relation;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::failure::rig::geometries_parallel;
use crate::system::nodes::{FixedState, GNode, VNode};

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The types of `DCM2_g_node::a_concentric_geometry` (0x5913b0): the bits of 0x2100D, that is 0, 2, 3, 12, and 17.
const CONCENTRIC_TYPES: u32 = 0x2_100D;

/// The bond type 1 of `equivalence_path_between`: a concentric bond.
const CONCENTRIC_BOND: i32 = 1;

/// The bond type 3 of `equivalence_path_between`: a parallel or a perpendicular bond.
const DIRECTION_BOND: i32 = 3;

/// The bond type 4 of `equivalence_path_between`: an equal radius.
const RADIUS_BOND: i32 = 4;

/// The bond type 5 of `equivalence_path_between`: an equal major radius.
const MAJOR_RADIUS_BOND: i32 = 5;

/// The bond type 6 of `equivalence_path_between`: an equal minor radius.
const MINOR_RADIUS_BOND: i32 = 6;

/// The factor of Lg in the tail of `check_accuracy` (0xaade90): the double at 0xb883e0.
const TOLERANCE_FACTOR: f64 = 10.0;

/// The factor of τ in the tail of `check_accuracy` (0xaade90): the double at 0xb8fa10.
const ACCURACY_FACTOR: f64 = 5.0;

/// The dword +384 of a subdiagram: the constructor (0xabd7d0) writes −1, and no function of the port writes it.
const SUBDIAGRAM_384: i32 = -1;

/// The component of `ng_comp(c)` (0x74d390): `c` if it is a component of the record, else the component 0. O(1).
fn ng_comp(r: &NumericG, c: usize) -> usize {
    if c < r.owners.len() { c } else { 0 }
}

/// `*ng_comp(r, c) == r`: the record owns the component of `ng_comp(c)`. O(1).
///
/// # Panics
///
/// For a record with no component: the original reads the null array.
fn comp_owned(r: &NumericG, c: usize) -> bool {
    r.owned[ng_comp(r, c)]
}

/// `*ng_comp(r, c)`: the owner of the component of `ng_comp(c)`, as its index (+64). O(1).
///
/// # Panics
///
/// For a record with no component.
fn comp_owner(r: &NumericG, c: usize) -> i32 {
    r.owners[ng_comp(r, c)]
}

/// `*ng_comp(r, c) = owner` for the record `r` of `s`. O(1).
fn set_comp_owner(s: &mut Subdiagram, r: Record, c: usize, owner: i32) {
    let c = ng_comp(s.record(r), c);
    s.set_owner(r, c, owner);
}

/// The factor of the tolerance of `concentric_set_solved` (0xaadad0): the double at 0xba80f0.
const CONCENTRIC_SET_FACTOR: f64 = 2.25;

/// The state 1 of the record +56 (`concentric_set_solved`, 0xaadad0): the concentric set is solved.
const CONCENTRIC_SET_SOLVED: i32 = 1;

/// The state 2 of the record +56 (`concentric_set_solved`, 0xaadad0): the concentric set is not solved.
const CONCENTRIC_SET_NOT_SOLVED: i32 = 2;

/// An item of the array of `DCM2_equivalences_sorter` (16 bytes): the index of the fixed neighbour (+0), the flag
/// (+4), and the value (+8) of `remove_equivalence_with` with a query.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SorterItem {
    /// The index of the fixed neighbour (+0)
    pub index: i32,
    /// The flag (+4): the query found an angle, and the absolute value of the angle is less than A
    pub flag: bool,
    /// The value of the query (+8)
    pub value: f64,
}

/// `DCM2_equivalences_sorter` (+464 of the subdiagram): the order in which `remove_equivalences` (0xac21a0) takes the
/// fixed neighbours. The count (+0) is the length of the array (+8), and the sort byte (+24) tells if `sort` sorted
/// the array. The pointer to the subdiagram (+16) gives only the size of the array.
///
/// The sort path, measured with `gdb` in the CAD models of the seeds 474, 510, 1060, 1205, and 1389 (task NS.5): in
/// 12 calls of `sort` with the sort byte 1, the items before and after the sort (the index, the flag, and the bits of
/// the value) agree with the port. Each call has one item with the cross product −5.98e-5 of a jiggled line (for
/// example 0xbf0f53ece1b52000 in the seed 474) and no flagged item, thus the order stays the order of the indices.
/// The order of the flagged items is from reading only.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct EquivalencesSorter {
    /// The array (+8), or `None` before the first `re_initialise`
    pub items: Option<Vec<SorterItem>>,
    /// The sort byte (+24): an item has an absolute value more than E
    pub sort: bool,
}

impl EquivalencesSorter {
    /// `DCM2_equivalences_sorter()` (0x493e60): the count 0, no array, and the sort byte clear.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: None,
            sort: false,
        }
    }

    /// The count (+0): the number of items since the last `re_initialise`. O(1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.as_ref().map_or(0, Vec::len)
    }

    /// `re_initialise()` (0x493eb0): a new array for `fixed` items (the count +80 of the subdiagram), the count 0,
    /// and the sort byte clear. O(1).
    pub fn re_initialise(&mut self, fixed: usize) {
        self.items = Some(Vec::with_capacity(fixed));
        self.sort = false;
    }

    /// `add(index, flag, value, globals)` (0x493ef0). O(1).
    ///
    /// The flag clears if |value| ≥ `angular` (the manager globals +96, `comisd` with `jnb`, thus a NaN keeps the
    /// flag). The sort byte becomes 1 if |value| > `relative` (+104, `comisd` with `jbe` to the end, thus a NaN does
    /// not set it).
    ///
    /// # Panics
    ///
    /// Before the first `re_initialise`: the original writes through the null array.
    pub fn add(&mut self, index: i32, flag: bool, value: f64, angular: f64, relative: f64) {
        let abs = value.abs();
        let items = self
            .items
            .as_mut()
            .expect("DCM2_equivalences_sorter::add (0x493ef0) after re_initialise");
        items.push(SorterItem {
            index,
            flag: flag && branch::jb(abs, angular),
            value,
        });
        if abs > relative {
            self.sort = true;
        }
    }

    /// `sort()` (0x493f40): with the sort byte, `D3U_heapsort` of the array with `equiv_sorter_order_fn`
    /// ([`sorter_order`]). O(n log n).
    pub fn sort(&mut self) {
        if let (true, Some(items)) = (self.sort, self.items.as_mut()) {
            d3u::sort::heapsort(items, sorter_order);
        }
    }

    /// `ordered_index(i)` (0x493f70): the index of the item `i` if the array exists and the sort byte is set, else
    /// `i`. O(1).
    ///
    /// # Panics
    ///
    /// For an `i` that is not less than the count of a sorted array: the original reads past the items.
    #[must_use]
    pub fn ordered_index(&self, i: usize) -> usize {
        match (&self.items, self.sort) {
            (Some(items), true) => usize::try_from(items[i].index).expect("an item has the index of a fixed neighbour"),
            _ => i,
        }
    }
}

/// `equiv_sorter_order_fn(a, b)` (0x493e00): the flagged items come first, in the increasing sequence of |value|,
/// then the other items in the increasing sequence of their index. The result is never 0. O(1).
///
/// For two flagged items, `comisd |b|, |a|` with `sbb` gives 1 if |b| < |a| or a NaN, else −1. For two other items,
/// the result is 1 if the index of `a` is more than the index of `b` (signed), else −1.
#[must_use]
pub fn sorter_order(a: &SorterItem, b: &SorterItem) -> i32 {
    match (a.flag, b.flag) {
        (true, true) => {
            if branch::jb(b.value.abs(), a.value.abs()) {
                1
            } else {
                -1
            }
        }
        (true, false) => -1,
        (false, true) => 1,
        (false, false) => 2 * i32::from(a.index > b.index) - 1,
    }
}

impl Record {
    /// The record with the index +64 of a record: `i + 1` for the member `i`, and `!j` for the fixed neighbour `j`.
    /// `None` for 0. O(1).
    #[must_use]
    pub fn of_index(index: i32) -> Option<Self> {
        match index {
            0 => None,
            i if i > 0 => usize::try_from(i - 1).ok().map(Self::Member),
            i => usize::try_from(!i).ok().map(Self::Fixed),
        }
    }
}

impl Subdiagram {
    /// The record of a reference. O(1).
    ///
    /// # Panics
    ///
    /// If the index is not in its array.
    #[must_use]
    pub fn record(&self, r: Record) -> &NumericG {
        match r {
            Record::Member(i) => &self.g[i],
            Record::Fixed(j) => &self.fixed[j],
            Record::SetMember(k) => &self.set_members[k],
        }
    }

    /// The record of a reference, to change. O(1).
    ///
    /// # Panics
    ///
    /// If the index is not in its array.
    pub fn record_mut(&mut self, r: Record) -> &mut NumericG {
        match r {
            Record::Member(i) => &mut self.g[i],
            Record::Fixed(j) => &mut self.fixed[j],
            Record::SetMember(k) => &mut self.set_members[k],
        }
    }

    /// The record of a g node: the g node +296, which `init_numeric_g` (0xab7f00) writes. `None` for a node that is
    /// not a member and not a fixed neighbour. O(n) in the records.
    #[must_use]
    pub fn record_of(&self, g: Id<GNode>) -> Option<Record> {
        if let Some(i) = self.g.iter().position(|r| r.node == g) {
            return Some(Record::Member(i));
        }
        self.fixed.iter().position(|r| r.node == g).map(Record::Fixed)
    }

    /// `*ng_comp(r, c) = owner`: the component `c` of the record `r` gets the owner with the index `owner` (+64).
    /// O(1).
    pub fn set_owner(&mut self, r: Record, c: usize, owner: i32) {
        let record = self.record_mut(r);
        record.owners[c] = owner;
        record.owned[c] = owner == record.index;
    }
}

/// `DCM2_g_node::a_concentric_geometry()` (0x5913b0) for a type: the types 0, 2, 3, 12, and 17. O(1).
#[must_use]
pub fn a_concentric_type(kind: i32) -> bool {
    u32::try_from(kind).is_ok_and(|t| t <= 17 && (CONCENTRIC_TYPES >> t) & 1 != 0)
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::concentric(other)` (0x48d0f0): the concentric class (+152) of `a` is not 0, and `b` has the same
    /// class. O(1).
    pub(super) fn concentric_classes(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].classes[1];
        class != 0 && self.g_nodes[b].classes[1] == class
    }

    /// `DCM2_g_node::perpendicular(other)` (0x48d0d0): the parallel class (+148) of `a` is not 0, and the sum of the
    /// two classes is 0. O(1).
    pub(crate) fn perpendicular_classes(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].classes[0];
        class != 0 && self.g_nodes[b].classes[0].wrapping_add(class) == 0
    }

    /// `DCM2_g_node::equal_radius(other, false)` (0x48d110): two circle types (2 or 12, or the same type), and the
    /// equal radius class (+156) of `a` is not 0 and equal to the class of `b`. O(1).
    pub(crate) fn equal_radius_classes(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
        let circle = |t: i32| matches!(t, 2 | 12);
        if !(ta == tb || (circle(ta) && circle(tb))) {
            return false;
        }
        let class = self.g_nodes[a].classes[2];
        class != 0 && self.g_nodes[b].classes[2] == class
    }

    /// The point or the centre of a geometry: geometry slot 169 (`value(true)`). O(1).
    ///
    /// # Panics
    ///
    /// For a line, and for the panics of [`Self::numeric_geometry`].
    fn centre_value(&self, g: Id<GNode>) -> Vec2 {
        match self.numeric_geometry(&NumericG::new(g)).value {
            GeometryValue::Point { position } => position,
            GeometryValue::Circle { centre, .. } => centre,
            // Slot 169 of an ellipse (`DCM2_ellipse::value`, 0x43eb00) is `ellipse_centre(true)` (0x43ea70).
            GeometryValue::Ellipse { centre, .. } => centre,
            value => panic!("value(true) of {value:?} (DCM2_t_make_concentric, 0xb1f370) is not in the slice"),
        }
    }

    /// `DCM2_subdiagram::concentric_set_solved(a)` (0xaadad0): `true` if each record of the concentric class of the
    /// record `a` has its centre near the centre of `a`. O(n) in the records.
    ///
    /// The tolerance is `sqrt(Lg · L / E) · 2.25`, with Lg the linear accuracy (g2 globals +88), L the linear
    /// resolution (manager globals +88), and E the relative tolerance (+104). The loop goes from the last fixed
    /// neighbour to the first, then through the members. A record is in the set if `DCM2_g_node::concentric(record,
    /// a)` is true. The record `a` is in its own set.
    ///
    /// 1. The first record of the set gives the result of an earlier call (+56): 1 gives `true`, and 2 gives `false`.
    /// 2. For each record of the set: if the length of the difference of the two centres (slot 169, `value(true)`) is
    ///    more than the tolerance (`ja`), the first record gets 2, and the result is `false`.
    /// 3. Else the first record gets 1, and the result is `true`. With no record in the set, the result is also
    ///    `true`.
    ///
    /// # Panics
    ///
    /// For a record of the set that is not a point and not a circle (slot 169 of a line).
    pub fn concentric_set_solved(&self, s: &mut Subdiagram, a: Record) -> bool {
        let res = &self.globals.resolutions;
        let tolerance = maths::sqrt(self.globals.linear_accuracy * res.linear / res.relative) * CONCENTRIC_SET_FACTOR;
        let a_node = s.record(a).node;
        let centre = self.centre_value(a_node);
        let order: Vec<Record> = (0..s.fixed.len())
            .rev()
            .map(Record::Fixed)
            .chain((0..s.g.len()).map(Record::Member))
            .collect();
        let mut first = None;
        for r in order {
            let node = s.record(r).node;
            if !self.concentric_classes(node, a_node) {
                continue;
            }
            let first_record = match first {
                Some(f) => f,
                None => match s.record(r).concentric_set {
                    CONCENTRIC_SET_SOLVED => return true,
                    CONCENTRIC_SET_NOT_SOLVED => return false,
                    _ => *first.insert(r),
                },
            };
            if (self.centre_value(node) - centre).length() > tolerance {
                s.record_mut(first_record).concentric_set = CONCENTRIC_SET_NOT_SOLVED;
                return false;
            }
        }
        if let Some(f) = first {
            s.record_mut(f).concentric_set = CONCENTRIC_SET_SOLVED;
        }
        true
    }

    /// `DCM2_gm_make_concentric(a1, a2)` (0x5c6d10) with `DCM2_t_make_concentric` (0xb1f370): `g` moves by
    /// `c2 − c1`, with c1 and c2 the centres (slot 169) of `g` and `to`. Geometry slot 38 applies the transform. O(1).
    pub fn make_concentric(&mut self, g: Id<GNode>, to: Id<GNode>) {
        let c1 = self.centre_value(g);
        let c2 = self.centre_value(to);
        let mut t = Transform2d::IDENTITY;
        t.then_translate(c2 - c1);
        self.gm_transform(g, &t);
    }

    /// The sort of the equivalences in `process_for_resolve` (0xac7e40), before `remove_equivalences`. O(n²) in the
    /// records.
    ///
    /// The steps of `order_equivalences` (0xac2110), which `process_for_resolve` has inline: `re_initialise`
    /// (0x493eb0) of the sorter of the subdiagram ([`Subdiagram::sorter`]), then for each fixed neighbour `j`,
    /// `remove_equivalence_with(j, 0, a3, a4)` gives a flag and a value, and `add(j, flag, value)` (0x493ef0) stores
    /// them. Then `sort` (0x493f40). Refer to [`EquivalencesSorter`].
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::remove_equivalence_with`].
    pub fn sort_equivalences(&mut self, s: &mut Subdiagram) {
        let r = self.globals.resolutions;
        s.sorter.re_initialise(s.fixed.len());
        for j in 0..s.fixed.len() {
            let (flag, value) = self.remove_equivalence_with(s, Record::Fixed(j), 0, true);
            let index = i32::try_from(j).expect("a fixed neighbour index fits in a dword");
            s.sorter.add(index, flag, value, r.angular, r.relative);
        }
        s.sorter.sort();
    }

    /// `DCM2_subdiagram::remove_equivalences()` (0xac21a0). O(n² + n·b) in the records and the bonds.
    ///
    /// 1. `remove_fixed_equivalence_with(j, j + 1)` for each fixed neighbour.
    /// 2. `remove_equivalence_with(k, 0, null, null)` for each fixed neighbour `j`: k is
    ///    `EquivalencesSorter::ordered_index(j)` if `j` is less than the count of the sorter, else `j`. The sorter
    ///    keeps the order of the last [`Self::sort_equivalences`] of the subdiagram.
    /// 3. With two members or more: `remove_equivalence_with(i, i + 1, null, null)` for each member `i` (except the
    ///    last) with no active dependees (`g_has_active_dependees` of the subdiagram, [`Self::g_has_active_dependees`])
    ///    and with freedoms ([`Self::subdiagram_n_freedoms`]).
    /// 4. `process_fixed_radius_circles` runs only with "use best code" (manager globals +19).
    /// 5. Each bond of each member gets `DCM2_dynamic_root_update` (0x439b20, through `DCM2_h_node_list::apply`).
    ///
    /// # Panics
    ///
    /// For "use best code", and for the panics of the steps.
    pub fn remove_equivalences(&mut self, s: &mut Subdiagram) {
        for j in 0..s.fixed.len() {
            self.remove_fixed_equivalence_with(s, j, j + 1);
        }
        for j in 0..s.fixed.len() {
            let k = if s.sorter.count() <= j {
                j
            } else {
                s.sorter.ordered_index(j)
            };
            let _ = self.remove_equivalence_with(s, Record::Fixed(k), 0, false);
        }
        if s.g.len() > 1 {
            for i in 0..s.g.len() - 1 {
                let g = s.g[i].node;
                if !self.g_has_active_dependees(s, g) && self.subdiagram_n_freedoms(s, g) != 0 {
                    let _ = self.remove_equivalence_with(s, Record::Member(i), i + 1, false);
                }
            }
        }
        if self.globals.use_best_code {
            self.process_fixed_radius_circles(s);
        }
        let members: Vec<Id<GNode>> = s.g.iter().map(|r| r.node).collect();
        for g in members {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                self.d_dynamic_root_update(self.bonds[h].d_node);
            }
        }
    }

    /// `DCM2_subdiagram::process_fixed_radius_circles()` (0xaae5b0 with its part 0xaa3ef0), the "use best code" step
    /// of `remove_equivalences`. O(n²) in the members.
    ///
    /// For each member F with the type 12 (a fixed radius circle), with O the owner of its radius (`ng_comp(F, 2)`):
    ///
    /// 1. If F owns its radius, the radius of F gets the fixed type 4.
    /// 2. Else with r the radius of F with no transform (slot 54 with `false`): if the radius of O has no fixed type,
    ///    each member C of the type 2 whose radius has the owner O gets `then_offset_1(r − R)` (`DCM2_geometry::
    ///    then_offset_1`), with R the radius of C in the present view (slot 54 with `true`), and the fixed type 4 on
    ///    its radius. Then the radius of F gets the fixed type 4.
    /// 3. Else F gets `then_offset_1(r − R)` with its own radius R in the present view, and no fixed type.
    pub fn process_fixed_radius_circles(&mut self, s: &mut Subdiagram) {
        const RADIUS: usize = 2;
        const FIXED_RADIUS: i32 = 4;
        let view = self.bond_globals().view;
        for f in 0..s.g.len() {
            let g = s.g[f].node;
            if self.geometry(g).kind != GeometryKind::FIXED_RADIUS_CIRCLE {
                continue;
            }
            if s.g[f].owned[RADIUS] {
                super::freedoms::set_fixed(&mut s.g[f], 2, FIXED_RADIUS);
                continue;
            }
            let owner = s.g[f].owners[RADIUS];
            let GeometryValue::Circle { radius, .. } = self.bond_geometry(g).value else {
                panic!("a fixed radius circle has the value of a circle");
            };
            if super::scaling::fixed_type(s.record(index_record(owner)), RADIUS) == 0 {
                for c in 0..s.g.len() {
                    let circle = s.g[c].node;
                    if self.geometry(circle).kind != GeometryKind::CIRCLE || s.g[c].owners[RADIUS] != owner {
                        continue;
                    }
                    let present = self.bond_geometry(circle).radius(&view);
                    self.then_offset_1(circle, radius - present);
                    super::freedoms::set_fixed(&mut s.g[c], 2, FIXED_RADIUS);
                }
                super::freedoms::set_fixed(&mut s.g[f], 2, FIXED_RADIUS);
            } else {
                let present = self.bond_geometry(g).radius(&view);
                self.then_offset_1(g, radius - present);
            }
        }
    }

    /// `DCM2_subdiagram::set_anti_coi(record)` (0xaae7f0) for the member `i`. O(1).
    ///
    /// The function acts only for a line (type 1) whose component 0 has a member record (+64 ≥ 0) as its owner. Then
    /// `DCM2_dm_lines_root(line, owner)` (0x38cb40, [`lines_relation`] of the directions, slot 172 with `(true, true)`,
    /// with the angular resolution A) gives the byte +120 of the numeric geometry: the byte of the owner record, or
    /// its opposite for the root 2 (anti-aligned). A child record of a line gets its parent as the owner of its
    /// component 0 (`remove_children`, 0xac7520).
    ///
    /// With "use best code" (the manager globals byte +19), `DCM2_g_node::relative_alignment(line, owner)` (0x3b9700)
    /// of the type classes of the active tt comes first: the value 2 (aligned) gives the byte of the owner, and 3
    /// (anti-aligned) its opposite. The original calls `DCM2_dm_lines_root` in each case, but only the other values
    /// read its result.
    ///
    /// # Panics
    ///
    /// For the errors of `relative_alignment` (a direction alignment table that the port does not have).
    pub fn set_anti_coi(&self, s: &mut Subdiagram, i: usize) {
        const ALIGNED: i32 = 2;
        const ANTI_ALIGNED: i32 = 3;
        let r = &s.g[i];
        if self.geometry(r.node).kind.0 != 1 || r.owned[0] || r.owners[0] < 0 {
            return;
        }
        let owner = s.record(index_record(r.owners[0]));
        let alignment = if self.globals.use_best_code {
            let p = self.idim_sys(r.node);
            self.relative_alignment(p, self.active_tt(p), r.node, owner.node)
                .unwrap_or_else(|e| panic!("{e}: set_anti_coi (0xaae7f0)"))
        } else {
            0
        };
        let opposite = match alignment {
            ALIGNED => false,
            ANTI_ALIGNED => true,
            _ => {
                let view = self.bond_globals().view;
                let d1 = self.bond_geometry(r.node).direction(&view);
                let d2 = self.bond_geometry(owner.node).direction(&view);
                lines_relation(d1, d2, self.globals.resolutions.angular) == 2
            }
        };
        let reversed = owner.reversed != opposite;
        s.g[i].reversed = reversed;
    }

    /// `DCM2_subdiagram::find_dof(record, c)` (0xaa3b90): a component with a different owner gets the column (+16) and
    /// the fixed type (+40) of the related component of the owner. O(1).
    ///
    /// [`owner_component`] gives the related component: the angle, scale, and offset components of the owner for
    /// those components of the record, else the same number. `comp` (0x74d390) of a number that is not a component
    /// gives the component 0, and `fixed_type` (0x74d3d0) gives 0. In `p4_linear_pattern_numeric` (measured with
    /// `gdb`), the angle component 1 of the linear pattern gets the column −4 and the fixed type 1 of its line.
    ///
    /// # Panics
    ///
    /// For the panics of [`owner_component`].
    pub fn find_dof(&self, s: &mut Subdiagram, i: usize, c: usize) {
        self.find_dof_of(s, Record::Member(i), c);
    }

    /// `find_dof(record, c)` (0xaa3b90) for a member or a fixed neighbour: refer to [`Self::find_dof`]. The fixed
    /// loop of `process_for_resolve` (0xac7e40) calls it for a component of a fixed neighbour that has a different
    /// owner. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::find_dof`].
    pub fn find_dof_of(&self, s: &mut Subdiagram, record: Record, c: usize) {
        let r = s.record(record);
        if r.owned[c] {
            return;
        }
        let owner = Record::of_index(r.owners[c]).expect("an owner is a record");
        let (node, owner_node) = (r.node, s.record(owner).node);
        let (kind, other) = (self.geometry(node).kind, self.geometry(owner_node).kind);
        let angles = (
            self.subdiagram_angle_component(s, node),
            self.subdiagram_angle_component(s, owner_node),
        );
        let (v, angle_reversed) = owner_component(kind, other, i32::try_from(c).unwrap_or(i32::MAX), angles);
        if angle_reversed {
            // The byte +52 of the record and of each record of its list +32 (the records with the record as their
            // parent, +60: `add_child`, 0x74da50).
            let index = s.record(record).index;
            s.record_mut(record).angle_reversed = true;
            for child in s.g.iter_mut().chain(s.fixed.iter_mut()) {
                if index != 0 && child.children == index {
                    child.angle_reversed = true;
                }
            }
        }
        let o = s.record(owner);
        assert!(
            !o.columns.is_empty(),
            "find_dof (0xaa3b90) with an owner that has no component reads the array +16 of the owner"
        );
        let k = usize::try_from(v).ok().filter(|&k| k < o.columns.len());
        let (column, fixed) = (o.columns[k.unwrap_or(0)], k.map_or(0, |k| o.fixed[k]));
        let r = s.record_mut(record);
        r.columns[c] = column;
        r.fixed[c] = fixed;
    }

    /// `DCM2_subdiagram::between_fixed_path_ok(a, b, bond_type)` (0xaae270): `true` if the equivalence of two fixed
    /// neighbours can use their fixed positions. O(b) in the active bonds of `a`.
    ///
    /// Outside the diagnostic mode (+177), or if no node is frozen (+140 = 1), the result is `true`. Else an active
    /// bond of `a` (the active count +16 of the list +168, from the head) must join `a` to `b` with a d node that is
    /// not a system d node (slot 129, `system(false)`) and that has the bit `bond_type` in its property bits (+284).
    pub fn between_fixed_path_ok(&self, s: &Subdiagram, a: Id<GNode>, b: Id<GNode>, bond_type: i32) -> bool {
        let frozen = |g: Id<GNode>| self.g_nodes[g].fixed == FixedState::FROZEN;
        if !s.diagnostic || !(frozen(a) || frozen(b)) {
            return true;
        }
        let active = usize::try_from(self.g_nodes[a].bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a].bonds)
            .into_iter()
            .take(active)
            .any(|h| {
                let d = self.bonds[h].d_node;
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                !self.d_system(d) && (self.d_nodes[d].properties >> bond_type) & 1 != 0 && self.bonds[pair].g_node == b
            })
    }

    /// `DCM2_subdiagram::check_accuracy(a, b, type)` (0xaade90) for the types 4 (parallel) and 5 (perpendicular).
    /// O(1).
    ///
    /// The test runs only if the two nodes are fixed (+140 = 0). Two geometries that are parallel
    /// (`DCM2_geometries_parallel`, 0x5c00e0) or perpendicular (`DCM2_geometries_perpendicular`, 0x5c0160: E > |d1 ·
    /// d2|) with the linear accuracy and E (10ε) give nothing more. The directions are slot 172 with `(true, true)`.
    ///
    /// Else the tail (0xaadf2c): τ = `sqrt(Lg · L / E)` (Lg the g2 globals +88, L and E the manager globals +88 and
    /// +104), then the directions d2 of `b` and d1 of `a`, in this order. If 10·Lg ≤ (τ · 5.0) · |d1 · d2|
    /// (`comisd` with `ja` to the end, thus a NaN continues), `store_all_active(a, DISTANCE)` (0x5ea880,
    /// `store_active_bonds_of_kind`) gives the bonds, and a bond whose d node has a v record in `s` sets the
    /// byte +360 ([`Subdiagram::inaccurate`]). `DCM2_subdiagram::contains` also accepts a v record of a d node with an
    /// internal equal derivative, which the port does not make (refer to
    /// [`Self::all_active_in_subdiagram`]). O(b · v) in the bonds and the v records.
    pub fn check_accuracy(&self, s: &mut Subdiagram, a: Id<GNode>, b: Id<GNode>, kind: i32) {
        if self.g_nodes[a].fixed != FixedState::FIXED || self.g_nodes[b].fixed != FixedState::FIXED {
            return;
        }
        let view = self.bond_globals().view;
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let res = self.globals.resolutions;
        let ok = match kind {
            4 => geometries_parallel(&ga, &gb, res.relative, &view),
            5 => {
                let (db, da) = (gb.direction(&view), ga.direction(&view));
                !branch::jbe(res.relative, da.dot(db).abs())
            }
            _ => return,
        };
        if ok {
            return;
        }
        let lg = self.globals.linear_accuracy;
        let tolerance = maths::sqrt(lg * res.linear / res.relative);
        let (db, da) = (gb.direction(&view), ga.direction(&view));
        // `D3U_vec2::operator*` (0xb5f1a0) is the cross product.
        if !branch::jbe(TOLERANCE_FACTOR * lg, tolerance * ACCURACY_FACTOR * da.cross(db).abs()) {
            return;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a, ConstraintKind::DISTANCE, None, &mut bonds);
        if bonds
            .iter()
            .any(|&h| s.v.iter().any(|r| r.node == VNode::D(self.bonds[h].d_node)))
        {
            s.inaccurate = true;
        }
    }

    /// `DCM2_subdiagram::remove_fixed_equivalence_with(record, start)` (0xabf460) for the slice: the fixed neighbour
    /// `j` against each fixed neighbour from `start`. O(n) in the fixed neighbours.
    ///
    /// A fixed neighbour `k` with no owned component, or that is not a geometry, gives nothing. For the others, `b`
    /// is the node of `k` and `a` the node of `j`:
    ///
    /// 1. The identity: the identity class (+144) of `a` is more than 0, `b` has it, and
    ///    [`Self::between_fixed_path_ok`] of (a, b, 2). Each component of `b` below the count of `a` gets the owner of
    ///    the component of `a`. Then the next `k`.
    /// 2. The angle: `b` is angular (`an_angular_geometry(true)`) and owns its angle component. If `b` is parallel to
    ///    `a` (+148) and `between_fixed_path_ok(b, a, 3)`, [`Self::check_accuracy`] with 4. Else if the two are
    ///    perpendicular and `between_fixed_path_ok(b, a, 3)`, `check_accuracy` with 5. Then the angle component of `b`
    ///    gets the owner of the angle component of `a`.
    /// 3. The centre: a concentric geometry `b` that owns the component 0, with the concentric class of `a` and
    ///    `between_fixed_path_ok(b, a, 1)`: the components 0 and 1 of `b` get the owners of `a`.
    /// 4. The radius: two circles (type 2) with one equal radius class, the component 2 owned, and
    ///    `between_fixed_path_ok(b, a, 4)`: the component 2 of `b` gets the owner of `a`.
    /// 5. Two ellipses: `equal_major_radius(a, b)` with the component 3 owned and `between_fixed_path_ok(b, a, 5)`,
    ///    then `equal_minor_radius(a, b)` with the component 4 and the bond type 6. Each gives the component the owner
    ///    of `a`.
    /// 6. A set `b` with an angular `a` and the angle component of `b` owned walks the member list of the set (slot
    ///    26, LABEL_24): the first member with active bonds that is angular and parallel or perpendicular to `a` gives
    ///    the angle component of `b` the owner of the angle component of `a` (the wide model 15823).
    ///
    /// The offset data (slot 96) of each node of the slice is the base, which gives `false`.
    ///
    /// A fixed neighbour `j` that is not a geometry goes to `remove_fixed_no_geometry_equivalence_with` (0xabf240), and
    /// a set `j` (the type bits 0x4000380) goes to [`Self::remove_fixed_set_equivalence_with`].
    ///
    /// # Panics
    ///
    /// For an equal size of one identity class at `j` (`equal_equal_scalar`).
    pub fn remove_fixed_equivalence_with(&mut self, s: &mut Subdiagram, j: usize, start: usize) {
        let a = s.fixed[j].node;
        let bits = self.geometry(a).type_bit;
        if bits & NOT_GEOMETRY_BITS != 0 {
            self.remove_fixed_no_geometry_equivalence_with(s, j, start);
            return;
        }
        if bits & SET_TYPE_BITS != 0 {
            self.remove_fixed_set_equivalence_with(s, j, start);
            return;
        }
        let a_angle = self.subdiagram_angle_component(s, a);
        for k in start..s.fixed.len() {
            let b = s.fixed[k].node;
            if self.geometry(b).type_bit & NOT_GEOMETRY_BITS != 0 || !s.fixed[k].owned.iter().any(|&o| o) {
                continue;
            }
            let class = self.g_nodes[a].identity_class;
            if class > 0 && self.g_nodes[b].identity_class == class && self.between_fixed_path_ok(s, a, b, 2) {
                let n = s.fixed[j].owners.len().min(s.fixed[k].owners.len());
                for c in 0..n {
                    let owner = s.fixed[j].owners[c];
                    s.set_owner(Record::Fixed(k), c, owner);
                }
                continue;
            }
            let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
            // `an_angular_geometry(true)` (0x5913e0): a regenerated parametric is not angular. An offset curve took the
            // test of slot 12 (`offset_node`) before.
            let angular =
                self.an_angular_geometry(b) && !((4..=6).contains(&tb) && self.a_regenerated_parametric(b, false));
            let b_angle = usize::try_from(self.subdiagram_angle_component(s, b)).ok();
            if let Some(c) = b_angle.filter(|&c| c < s.fixed[k].owned.len() && s.fixed[k].owned[c])
                && angular
            {
                let kind = if self.same_parallel_class(b, a) && self.between_fixed_path_ok(s, b, a, 3) {
                    Some(4)
                } else if self.perpendicular_classes(b, a) && self.between_fixed_path_ok(s, b, a, 3) {
                    Some(5)
                } else {
                    None
                };
                if let Some(kind) = kind {
                    self.check_accuracy(s, b, a, kind);
                    let owner = s.fixed[j].owners[usize::try_from(a_angle).expect("a has an angle component")];
                    s.set_owner(Record::Fixed(k), c, owner);
                }
            }
            if a_concentric_type(tb)
                && s.fixed[k].owned[0]
                && self.concentric_classes(b, a)
                && self.between_fixed_path_ok(s, b, a, 1)
            {
                let owners = [s.fixed[j].owners[0], s.fixed[j].owners[1]];
                s.set_owner(Record::Fixed(k), 0, owners[0]);
                s.set_owner(Record::Fixed(k), 1, owners[1]);
            }
            if ta == 2
                && tb == 2
                && self.equal_radius_classes(a, b)
                && s.fixed[k].owned[2]
                && self.between_fixed_path_ok(s, b, a, 4)
            {
                let owner = s.fixed[j].owners[2];
                s.set_owner(Record::Fixed(k), 2, owner);
            }
            // The decompiled lines 183 to 213: two ellipses with an equal major (minor) radius class.
            if ta == 3 && tb == 3 {
                for (c, bond_type, minor) in [(3, MAJOR_RADIUS_BOND, false), (4, MINOR_RADIUS_BOND, true)] {
                    let equal = if minor {
                        self.equal_minor_radius(a, b)
                    } else {
                        self.equal_major_radius(a, b)
                    };
                    if equal && comp_owned(&s.fixed[k], c) && self.between_fixed_path_ok(s, b, a, bond_type) {
                        let owner = comp_owner(&s.fixed[j], c);
                        set_comp_owner(s, Record::Fixed(k), c, owner);
                    }
                }
            }
            // LABEL_24: a set `b` walks its member list (slot 26).
            // The first member N with active bonds (the count +16 of the list +168) that is angular and parallel or
            // perpendicular to `a` gives the angle component of `b` the owner of the angle component of `a`.
            if self.geometry(b).type_bit & SET_TYPE_BITS != 0 && self.an_angular_geometry(a) {
                let c = usize::try_from(self.subdiagram_angle_component(s, b)).unwrap_or(usize::MAX);
                let moves = comp_owned(&s.fixed[k], c)
                    && self.set_members(b).into_iter().any(|n| {
                        self.g_nodes[n].bond_counts.0[0] != 0
                            && self.an_angular_geometry(n)
                            && (self.same_parallel_class(n, a) || self.perpendicular_classes(n, a))
                    });
                if moves {
                    let owner = comp_owner(&s.fixed[j], usize::try_from(a_angle).unwrap_or(usize::MAX));
                    set_comp_owner(s, Record::Fixed(k), c, owner);
                }
            }
        }
    }

    /// `DCM2_subdiagram::remove_fixed_set_equivalence_with(record, start)` (0xab6d20) of the set `a` of the fixed
    /// neighbour `j`. O(m·f·n) in the members of `a`, the fixed neighbours from `start`, and the members of a set
    /// neighbour.
    ///
    /// The owner O is `*ng_comp(j, c)` with c the angle component of `a` ([`Self::subdiagram_angle_component`], 2 for
    /// a set). For each member M of `a` (the member list, slot 26, from the head) that is angular
    /// (`an_angular_geometry(false)`), each fixed neighbour `k` from `start` with the node `b` and the angle component
    /// e of `b` (−1 gives the component 0, as `ng_comp` does):
    ///
    /// - A set `b` (the type bits 0x4000380) that owns e: the first member N of `b` with active bonds (the count +16
    ///   of the list +168) that is angular and parallel (`parallel(M, N)`, +148) or perpendicular
    ///   (`perpendicular(M, N)`) to M gives the component e of `k` the owner O.
    /// - Else, if `b` is angular, owns e, and `parallel(M, b)` or `perpendicular(b, M)`, the component e of `k` gets
    ///   the owner O.
    ///
    /// The function does not test the type bits 0xA703800 of `b`, and it reads the owner O again for each change.
    pub fn remove_fixed_set_equivalence_with(&self, s: &mut Subdiagram, j: usize, start: usize) {
        let a = s.fixed[j].node;
        let component = |c: i32| usize::try_from(c).unwrap_or(usize::MAX);
        let c = component(self.subdiagram_angle_component(s, a));
        for m in self.set_members(a) {
            if !self.an_angular_geometry(m) {
                continue;
            }
            for k in start..s.fixed.len() {
                let b = s.fixed[k].node;
                let e = component(self.subdiagram_angle_component(s, b));
                let moves = if self.geometry(b).type_bit & SET_TYPE_BITS != 0 {
                    comp_owned(&s.fixed[k], e)
                        && self.set_members(b).into_iter().any(|n| {
                            self.g_nodes[n].bond_counts.0[0] != 0
                                && self.an_angular_geometry(n)
                                && (self.same_parallel_class(m, n) || self.perpendicular_classes(m, n))
                        })
                } else {
                    self.an_angular_geometry(b)
                        && comp_owned(&s.fixed[k], e)
                        && (self.same_parallel_class(m, b) || self.perpendicular_classes(b, m))
                };
                if moves {
                    let owner = comp_owner(&s.fixed[j], c);
                    set_comp_owner(s, Record::Fixed(k), e, owner);
                }
            }
        }
    }

    /// `DCM2_subdiagram::remove_fixed_no_geometry_equivalence_with(record, start)` (0xabf240) of the fixed neighbour
    /// `j`. O(n) in the records.
    ///
    /// 1. A node with an equal scalar (slot 269, an equal size) goes to
    ///    [`Self::remove_fixed_equal_scalar_equivalence_with`].
    /// 2. Else slot 279 (`t_node`) gives the t node. With a t node that is not frozen (+140 ≠ 1), the fixed
    ///    neighbours from `start` and then the members with a number class of the t node get the owner of the
    ///    component 0 of `j`, and a member gets the value of the t node.
    ///
    /// The `gdb` census of the CAD models of the seeds 501, 507, 571, 1128, 1788, 2443, 3055, and 3429 (in each call
    /// of the function): the node is a `DCM2_variable_g_node` (the vtable 0xde12c8, the type 13, the type bits 0x800).
    /// Its slot 269 is `DCM2_g_node::equal_scalar` (0x277520) and its slot 279 is `DCM2_g_node::t_node` (0x2775c0):
    /// the two base functions give null. Thus nothing changes. In the CAD seeds 28776 and 30574, the node is a rigid
    /// star (the type 15, the type bits 0x2000, the vtable 0xe0ee28), and its slot 279 is also 0x2775c0.
    ///
    /// Slot 279 never gives a node in the port. In the 139 vtables of the binary that have a slot 279 (read with
    /// `gdb`), only four g node classes give the node (0xb04990): `DCM2_t_node`, `DCM2_llt_node`, `DCM2_ic_t_node`,
    /// and `DCM2_t_of_p_node`. The port makes no node of these classes. The other overrides are d node functions
    /// (`star_node`, 0x269300 and 0x9cad20).
    fn remove_fixed_no_geometry_equivalence_with(&self, s: &Subdiagram, j: usize, start: usize) {
        let a = s.fixed[j].node;
        if self.g_nodes[a].equal_size.is_some() {
            self.remove_fixed_equal_scalar_equivalence_with(s, j, start);
        }
        // Slot 279 (`t_node`) gives null, because the port makes no t node: the loops of the t node do not run.
    }

    /// `DCM2_subdiagram::remove_fixed_equal_scalar_equivalence_with(record, start)` (0xabf000) of the equal size of
    /// the fixed neighbour `j`. O(n) in the records.
    ///
    /// With the component 0 of `j` owned: each fixed neighbour from `start` with an equal scalar (slot 268), then
    /// each member with an equal scalar and the component 0 owned, goes to `equal_equal_scalar` with `j`. Only a
    /// `true` changes the record: a fixed neighbour with |size(j) − sign · size| not more than the tolerance (slot
    /// 378) of `j`, and each member, get the owner of `j` for the component 0, the record +80, and the byte +120. A
    /// member also gets the size `sign · size(j)`.
    ///
    /// # Panics
    ///
    /// Where [`Self::equal_equal_scalar`] panics: it gives `true` only after its named stop.
    fn remove_fixed_equal_scalar_equivalence_with(&self, s: &Subdiagram, j: usize, start: usize) {
        let ra = &s.fixed[j];
        if !comp_owned(ra, 0) {
            return;
        }
        for k in start..s.fixed.len() {
            if self.g_nodes[s.fixed[k].node].equal_size.is_some() {
                self.equal_equal_scalar(ra.node, s.fixed[k].node);
            }
        }
        for r in &s.g {
            if self.g_nodes[r.node].equal_size.is_some() && comp_owned(r, 0) {
                self.equal_equal_scalar(ra.node, r.node);
            }
        }
    }

    /// `DCM2_subdiagram::remove_equivalence_with(record, start, a3, a4)` (0xac0da0) for the slice: the record `a`
    /// against each member from `start`. With `measure` (a3 and a4 not null), the result is the pair (a4, a3), and
    /// nothing changes. O(n) in the members, plus the path search.
    ///
    /// For each member `i` that is a geometry and has an owned component:
    ///
    /// 1. Without `measure`, the identity branch ([`Self::identity_test`] and [`Self::identity_branch`]) makes the
    ///    member identical to `a`.
    /// 2. Two angular geometries with the angle component of the member owned ask the parallel and the
    ///    perpendicular classes ([`Self::angle_equivalence`]). With `measure`, a4 becomes `true`, and a3 gets the
    ///    value with the largest absolute value. Without `measure`, [`Self::angle_branch`] runs.
    /// 3. With `measure`, nothing more. Else (LABEL_73): a concentric geometry with the component 0 owned and the
    ///    same concentric class (+152) asks `equivalence_path_between(a, member, 1)`. With one member or with
    ///    [`Self::concentric_set_solved`], a path makes the member concentric ([`Self::make_concentric`]), sets +178,
    ///    and gives the components 0 and 1 the owners of `a`. The member record +88 gets `a`.
    /// 4. LABEL_74: the radius steps of two circles and of an ellipse, then the set step (refer to
    ///    `equal_radius_step`).
    ///
    /// The g node +120 is the base `DCM2_g_node_data`: slot 96 (`offset_node`) gives false, and slot 104 gives the g
    /// node (+8 of the data). The byte +368 is clear. The geometry functions of the steps (`DCM2_gm_make_identical`,
    /// `DCM2_gm_make_concentric`, and the radii) take the geometry of [`Self::equivalence_geometry`] of the two
    /// records. A child record owns no component, thus the loop skips it as a member.
    ///
    /// # Panics
    ///
    /// For each step that asks a function that the port does not have: `remove_set_equivalence_with`, the member list
    /// of a set member, and "use best code".
    pub fn remove_equivalence_with(
        &mut self,
        s: &mut Subdiagram,
        a: Record,
        start: usize,
        measure: bool,
    ) -> (bool, f64) {
        let a_node = s.record(a).node;
        let bits = self.geometry(a_node).type_bit;
        if bits & NOT_GEOMETRY_BITS != 0 {
            // `remove_no_geometry_equivalence_with` (0xabfc60) of a public variable: slot 269 (`equal_scalar`,
            // 0x277520) and slot 279 (`t_node`, 0x2775c0) of the vtable 0xde12c8 are the base functions, which give
            // null (read with `gdb`). Thus nothing changes. Slot 269 of an equal size (`DCM2_equal_dist`, vtable
            // 0xdc6670) is `DCM2_equal_scalar::equal_scalar` (0x489d20), which gives the node. Slot 279 of each g
            // node of the port gives null (refer to `remove_fixed_no_geometry_equivalence_with`).
            if !measure && self.g_nodes[a_node].equal_size.is_some() {
                self.remove_equal_scalar_equivalence_with(s, a, start);
            }
            return (false, 0.0);
        }
        if bits & SET_TYPE_BITS != 0 {
            // The set test comes after the reset of the query, and before the test of `measure`.
            self.remove_set_equivalence_with(s, a, start);
            return (false, 0.0);
        }
        let mut query = (false, 0.0);
        for i in start..s.g.len() {
            let member = s.g[i].node;
            if self.geometry(member).type_bit & NOT_GEOMETRY_BITS != 0 || !s.g[i].owned.iter().any(|&o| o) {
                continue;
            }
            if !measure && self.identity_test(s, a, i) {
                self.identity_branch(s, a, i);
                continue;
            }
            if self.angle_branch(s, a, i, measure, &mut query) {
                continue;
            }
            if measure {
                continue;
            }
            self.concentric_step(s, a, i);
            self.equal_radius_step(s, a, i);
        }
        query
    }

    /// `DCM2_subdiagram::remove_set_equivalence_with(record, start)` (0xac0780) of the set record `a`. O(k · n · m · b)
    /// for k members of the set, n members of the subdiagram, m members of their sets, and b bonds of the walks.
    ///
    /// For each angular member x of the set `a` (`an_angular_geometry(false)`, the member list from the head), each
    /// member `i` of the subdiagram from `start` gets a component c: 2 for the types of the mask 0x4080788, 1 for the
    /// mask 0x10002, and for the mask 0x340070 2 if it has no active dependees (`g_has_active_dependees`), else −1.
    /// Each other type gets −1. [`comp_owned`] maps −1 to the component 0. The member must own the component c.
    ///
    /// 1. A member that is a geometry: with an angular geometry (`an_angular_geometry(true)`) and no active
    ///    dependees, if x and the member have one parallel class and `equivalence_path_between(x, member, 3)` finds a
    ///    path, `make_geometries_parallel(member, x)` and the record +96 gets `a`. Else the same with the
    ///    perpendicular classes, `make_geometries_perpendicular(member, x)`, and +104.
    /// 2. A member that is a set: the first member y of its set (from the head) with a bond (the count +16 of its
    ///    list +168) and an angular geometry, for which the parallel or the perpendicular step of 1 with y in place of
    ///    the member finds a path, gives T = `transform_for_make_parallel(y, x)` (or `_perpendicular`). The set gets
    ///    slot 236 (`transform_geometry(T, false)`).
    ///
    /// After a step, the component c of the member gets the owner of the component of `a` (2 for the types of the
    /// mask 0x4080788, 1 for the mask 0x10002, `angle_component` for 0x340070, else −1), and the next member comes.
    fn remove_set_equivalence_with(&mut self, s: &mut Subdiagram, a: Record, start: usize) {
        let a_node = s.record(a).node;
        let a_angle = self.equivalence_angle_component(s, a_node);
        for x in self.set_members(a_node) {
            if !self.an_angular_geometry(x) {
                continue;
            }
            for i in start..s.g.len() {
                let member = s.g[i].node;
                let kind = self.geometry(member).kind.0;
                let bit = |mask: u64| u32::try_from(kind).is_ok_and(|k| k <= 26 && (mask >> k) & 1 != 0);
                let c = if bit(0x408_0788) {
                    2
                } else if bit(0x34_0070) {
                    if self.g_has_active_dependees(s, member) {
                        usize::MAX
                    } else {
                        2
                    }
                } else if bit(0x1_0002) {
                    1
                } else {
                    usize::MAX
                };
                if self.geometry(member).type_bit & SET_TYPE_BITS != 0 {
                    self.set_record_angle_step(s, a, i, x, c, a_angle);
                } else if self.an_angular_geometry(member)
                    && !self.a_regenerated_parametric(member, false)
                    && !self.g_has_active_dependees(s, member)
                    && comp_owned(&s.g[i], c)
                {
                    if self.same_parallel_class(x, member)
                        && self.equivalence_path_between(s, x, member, DIRECTION_BOND)
                    {
                        self.make_geometries_parallel(s, member, x);
                        s.g[i].parallel_to = s.record(a).index;
                    } else if self.perpendicular_classes(member, x)
                        && self.equivalence_path_between(s, x, member, DIRECTION_BOND)
                    {
                        self.make_geometries_perpendicular(s, member, x);
                        s.g[i].perpendicular_to = s.record(a).index;
                    } else {
                        continue;
                    }
                    let owner = comp_owner(s.record(a), a_angle);
                    set_comp_owner(s, Record::Member(i), c, owner);
                }
            }
        }
    }

    /// The step of `remove_set_equivalence_with` (0xac0780, LABEL_25) for the member `i` that is a set: the member x
    /// of the set record `a`, the component `c` of the member, and the component `a_angle` of `a`. O(m · b).
    fn set_record_angle_step(
        &mut self,
        s: &mut Subdiagram,
        a: Record,
        i: usize,
        x: Id<GNode>,
        c: usize,
        a_angle: usize,
    ) {
        if !comp_owned(&s.g[i], c) {
            return;
        }
        let set = s.g[i].node;
        for y in self.set_members(set) {
            if self.g_nodes[y].bond_counts.0[0] == 0 || !self.an_angular_geometry(y) {
                continue;
            }
            let t = if self.same_parallel_class(x, y) && self.equivalence_path_between(s, x, y, DIRECTION_BOND) {
                let t = self.transform_for_make_parallel(s, y, x);
                s.g[i].parallel_to = s.record(a).index;
                t
            } else if self.perpendicular_classes(x, y) && self.equivalence_path_between(s, x, y, DIRECTION_BOND) {
                let t = self.transform_for_make_perpendicular(s, y, x);
                s.g[i].perpendicular_to = s.record(a).index;
                t
            } else {
                continue;
            };
            let owner = comp_owner(s.record(a), a_angle);
            set_comp_owner(s, Record::Member(i), c, owner);
            self.transform_geometry(set, &t);
            return;
        }
    }

    /// The geometry of a record for the geometry functions of `remove_equivalence_with` (0xac0da0, decompiled lines
    /// 93 to 112 and 144 to 163): the node of the parent record (+60), if the record has a parent and its node is
    /// not unmovable (slot 94 with null) and not in a set (`my_set`). Else the node of the record. O(1).
    #[must_use]
    pub fn equivalence_geometry(&self, s: &Subdiagram, r: Record) -> Id<GNode> {
        let record = s.record(r);
        if record.children == 0 || self.unmovable(record.node) || self.my_set(record.node).is_some() {
            return record.node;
        }
        s.record(index_record(record.children)).node
    }

    /// `DCM2_subdiagram::remove_equal_scalar_equivalence_with(record, start)` (0xabfb20) of the equal size of the
    /// record `a`. O(n) in the members.
    ///
    /// With the component 0 of `a` owned, each member from `start` whose slot 268 (`equal_scalar`) is not null (an
    /// equal size) and whose component 0 is owned goes to `equal_equal_scalar` with `a`. Only a `true` changes the
    /// member: its component 0 gets the owner of `a`, its size becomes `sign · size(a)`, its record +80 gets `a`, and
    /// the byte +120 of its numeric geometry gets `sign == −1`.
    ///
    /// # Panics
    ///
    /// Where [`Self::equal_equal_scalar`] panics.
    fn remove_equal_scalar_equivalence_with(&self, s: &Subdiagram, a: Record, start: usize) {
        let ra = s.record(a);
        if !ra.owned.first().copied().unwrap_or(false) {
            return;
        }
        for i in start..s.g.len() {
            let member = s.g[i].node;
            if self.g_nodes[member].equal_size.is_none() || !s.g[i].owned.first().copied().unwrap_or(false) {
                continue;
            }
            self.equal_equal_scalar(ra.node, member);
        }
    }

    /// `DCM2_subdiagram::equal_equal_scalar(a, b, &sign)` (0xabee50): `false` if the identity class (+144) of `a` is
    /// 0 or less, or is not the class of `b`. O(1).
    ///
    /// In the last chance of `x2_comsol_polygon` (step 633), the two equal sizes of the records have the identity
    /// classes 4 and 3 in the port, thus the result is `false`.
    ///
    /// # Panics
    ///
    /// For two equal sizes of one identity class: the walk `equivalence_path_between(a, b, 2, flag, stack, false,
    /// false)` (0xab3560) with a stack of the d nodes, and the sign from the roots of their dimension data, come with
    /// task N.3.
    fn equal_equal_scalar(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].identity_class;
        if class <= 0 || class != self.g_nodes[b].identity_class {
            return false;
        }
        panic!("the path of two equal sizes of one identity class in equal_equal_scalar (0xabee50) comes with task N.3")
    }

    /// LABEL_73 of `remove_equivalence_with` (0xac0da0): the member `i` gets the centre of the record `a`. O(b) in
    /// the bonds of `a`.
    fn concentric_step(&mut self, s: &mut Subdiagram, a: Record, i: usize) {
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        if !(a_concentric_type(self.geometry(member).kind.0)
            && s.g[i].owned[0]
            && self.concentric_classes(member, a_node))
        {
            return;
        }
        // Without "use best code" (manager globals +19), a circle and a fixed radius circle do not become concentric.
        let (ta, tm) = (self.geometry(a_node).kind.0, self.geometry(member).kind.0);
        if !self.globals.use_best_code && ((ta == 2 && tm == 12) || (ta == 12 && tm == 2)) {
            return;
        }
        if !self.equivalence_path_between(s, a_node, member, CONCENTRIC_BOND) {
            return;
        }
        if s.g.len() != 1 && !self.concentric_set_solved(s, a) {
            return;
        }
        let (to, moved) = (
            self.equivalence_geometry(s, a),
            self.equivalence_geometry(s, Record::Member(i)),
        );
        self.make_concentric(moved, to);
        s.modified = true;
        let owners = [s.record(a).owners[0], s.record(a).owners[1]];
        s.set_owner(Record::Member(i), 0, owners[0]);
        s.set_owner(Record::Member(i), 1, owners[1]);
        s.g[i].concentric_to = s.record(a).index;
    }

    /// LABEL_74 thru LABEL_77 of `remove_equivalence_with` (0xac0da0, decompiled lines 395 to 619): the radius steps
    /// and the set step for the record `a` and the member `i`. O(b) in the bonds of the walks.
    ///
    /// The owner tests use `ng_comp` (0x74d390), which gives the component 0 for a number that is not a component
    /// ([`comp_owned`]).
    ///
    /// 1. Two circles (type 2): if the member owns its component 2, `DCM2_g_node::equal_radius(a, member, false)`
    ///    ([`Self::equal_radius_classes`]) is true, and the subdiagram dword +384 is −1 (the constructor writes −1,
    ///    and the port has no writer), `path_enforcing_equivalence(a, member, 4)` (0xabfe50: a new flag, thus
    ///    [`Self::equivalence_path_between`]) decides. A path makes the radius of the member the radius of `a`
    ///    ([`Self::make_radii_equal`] of the geometries of [`Self::equivalence_geometry`]), sets +178, gives the
    ///    component 2 the owner of `a`, and writes `a` into the record +112.
    /// 2. An ellipse `a` (type 3): `equal_major_radius` (0x48d2a0, [`Self::equal_major_radius`]) with the component
    ///    3 owned, then `equal_minor_radius` (0x48d2d0, [`Self::equal_minor_radius`]) with the component 4 owned.
    ///    Each asks `equivalence_path_between` with the bond type 5 or 6, and a path makes the radius of the member
    ///    the radius of `a` (`equivalence_ellipse_radii`).
    /// 3. LABEL_77: a member that is a set (the type bits 0x4000380), with an angular `a` and the angle component of
    ///    the member owned, walks the member list of the set (slot 26, [`Self::set_member_angle_step`]).
    ///
    /// `gdb` measured the CAD seed 12402: `equal_major_radius` of an ellipse `a` and a point member gives false, and
    /// so does `equal_minor_radius`. No member is a set. In the CAD seed 7881, the two calls of
    /// `path_enforcing_equivalence` find a direct bond, and `DCM2_gm_make_radii_equal` follows each one.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equivalence_path_between`], [`Self::make_radii_equal`], the ellipse radii (a scale of
    /// a kind other than 0), and the walk of step 3 ([`Self::set_member_angle_step`]).
    fn equal_radius_step(&mut self, s: &mut Subdiagram, a: Record, i: usize) {
        let (a_node, member) = (s.record(a).node, s.g[i].node);
        let (ta, tm) = (self.geometry(a_node).kind.0, self.geometry(member).kind.0);
        if ta == 2
            && tm == 2
            && comp_owned(&s.g[i], 2)
            && self.equal_radius_classes(a_node, member)
            && SUBDIAGRAM_384 == -1
            && self.equivalence_path_between(s, a_node, member, RADIUS_BOND)
        {
            let (to, moved) = (
                self.equivalence_geometry(s, a),
                self.equivalence_geometry(s, Record::Member(i)),
            );
            self.make_radii_equal(moved, to);
            s.modified = true;
            let owner = comp_owner(s.record(a), 2);
            set_comp_owner(s, Record::Member(i), 2, owner);
            s.g[i].radius_to = s.record(a).index;
        }
        if ta == 3 {
            if self.equal_major_radius(a_node, member)
                && comp_owned(&s.g[i], 3)
                && self.equivalence_path_between(s, a_node, member, MAJOR_RADIUS_BOND)
            {
                self.equivalence_ellipse_radii(s, a, i, false);
            }
            if self.equal_minor_radius(a_node, member)
                && comp_owned(&s.g[i], 4)
                && self.equivalence_path_between(s, a_node, member, MINOR_RADIUS_BOND)
            {
                self.equivalence_ellipse_radii(s, a, i, true);
            }
        }
        if self.geometry(member).type_bit & SET_TYPE_BITS == 0 || !self.an_angular_geometry(a_node) {
            return;
        }
        let angle = self.equivalence_angle_component(s, member);
        if !comp_owned(&s.g[i], angle) {
            return;
        }
        self.set_member_angle_step(s, a, i, angle);
    }

    /// The walk of the member list (slot 26) of the set of the member `i` in `remove_equivalence_with` (0xac0da0,
    /// decompiled lines 520 thru 619) for the angular record `a`, after the radius steps. `angle` is the angle
    /// component of the set (v53). O(m · b) in the members and the bonds of the walks.
    ///
    /// For each member x of the set, from the head, with a bond (the count +16 of its list +168) and an angular
    /// geometry:
    ///
    /// 1. If x and `a` have one parallel class (`DCM2_g_node::parallel`), the direction of x is fixed relative to the
    ///    set ([`Self::direction_fixed_relative_to_set`]), and `equivalence_path_between(x, a, 3)` finds a path:
    ///    T = `transform_for_make_parallel(x, a)`, and the record +96 gets `a`.
    /// 2. Else, with the perpendicular classes (`DCM2_g_node::perpendicular`), the same test, and a path:
    ///    T = `transform_for_make_perpendicular(x, a)`, and the record +104 gets `a`.
    /// 3. Else the next member.
    ///
    /// After the step 1 or 2, the angle component of the set gets the owner of the angle component of `a`, slot 236
    /// of the set (`transform_geometry(T, false)`, [`Self::transform_geometry`]) moves the set and its members, and
    /// the walk ends (LABEL_91, then LABEL_32).
    fn set_member_angle_step(&mut self, s: &mut Subdiagram, a: Record, i: usize, angle: usize) {
        let (a_node, set) = (s.record(a).node, s.g[i].node);
        let a_angle = self.equivalence_angle_component(s, a_node);
        for x in self.set_members(set) {
            if self.g_nodes[x].bond_counts.0[0] == 0 || !self.an_angular_geometry(x) {
                continue;
            }
            let fixed = self.direction_fixed_relative_to_set(set, x);
            let parallel = self.same_parallel_class(x, a_node)
                && fixed
                && self.equivalence_path_between(s, x, a_node, DIRECTION_BOND);
            let t = if parallel {
                let t = self.transform_for_make_parallel(s, x, a_node);
                s.g[i].parallel_to = s.record(a).index;
                t
            } else if self.perpendicular_classes(x, a_node)
                && fixed
                && self.equivalence_path_between(s, x, a_node, DIRECTION_BOND)
            {
                let t = self.transform_for_make_perpendicular(s, x, a_node);
                s.g[i].perpendicular_to = s.record(a).index;
                t
            } else {
                continue;
            };
            let owner = comp_owner(s.record(a), a_angle);
            set_comp_owner(s, Record::Member(i), angle, owner);
            self.transform_geometry(set, &t);
            return;
        }
    }

    /// The path step of an equal major radius (`minor` false, decompiled lines 451 to 458) or of an equal minor radius
    /// (`minor` true, lines 490 to 497) of `remove_equivalence_with`: the radius of the member `i` becomes the radius
    /// of the record `a`, +178 is set, the component 3 (or 4) gets the owner of `a`, and the record +112 (or +120)
    /// gets `a`. O(1).
    ///
    /// `DCM2_gm_make_major_radii_equal(g, to)` (0x5c6f50) with `DCM2_t_make_major_radii_equal` (0xb1f290): the identity
    /// transform gets the offset 1 `a(to) − a(g)` (slot 57 with `true`, in this sequence), and slot 38 applies it.
    /// `DCM2_gm_make_minor_radii_equal` (0x5c7050, 0xb1f300) gives the offset 2 `b(to) − b(g)` with slot 58
    /// (`then_offset_2` of the identity adds the value). The geometries are those of [`Self::equivalence_geometry`].
    fn equivalence_ellipse_radii(&mut self, s: &mut Subdiagram, a: Record, i: usize, minor: bool) {
        let (to, moved) = (
            self.equivalence_geometry(s, a),
            self.equivalence_geometry(s, Record::Member(i)),
        );
        self.gm_make_ellipse_radii_equal(moved, to, minor);
        s.modified = true;
        let c = if minor { 4 } else { 3 };
        let owner = comp_owner(s.record(a), c);
        set_comp_owner(s, Record::Member(i), c, owner);
        let index = s.record(a).index;
        if minor {
            s.g[i].minor_radius_to = index;
        } else {
            s.g[i].radius_to = index;
        }
    }

    /// `DCM2_gm_make_major_radii_equal(g, to)` (0x5c6f50, `minor` false) or `DCM2_gm_make_minor_radii_equal(g, to)`
    /// (0x5c7050, `minor` true): the major (minor) radius of `g` becomes the radius of `to`. The identity transform
    /// gets the offset 1 (offset 2) `r(to) − r(g)` (slot 57 or 58 with `true`, `to` first), and slot 38 applies it to
    /// `g`. O(1).
    pub(crate) fn gm_make_ellipse_radii_equal(&mut self, g: Id<GNode>, to: Id<GNode>, minor: bool) {
        let view = self.bond_globals().view;
        let radius = |x: Id<GNode>| {
            let geometry = self.bond_geometry(x);
            if minor {
                geometry.ellipse_minor_radius(&view, true)
            } else {
                geometry.ellipse_major_radius(&view, true)
            }
        };
        let r2 = radius(to);
        let r1 = radius(g);
        let mut t = Transform2d::IDENTITY;
        if minor {
            t.offset_2 += r2 - r1;
        } else {
            t.offset_1 += r2 - r1;
        }
        self.gm_transform(g, &t);
    }

    /// `DCM2_gm_make_parallel(g, to)` (0x5c6900): `DCM2_t_make_parallel(g, to, T)` (0xb1ead0, the nearest variant)
    /// from the identity, then slot 38 applies T to `g`. O(1).
    pub(crate) fn gm_make_parallel(&mut self, g: Id<GNode>, to: Id<GNode>) {
        let mut t = Transform2d::IDENTITY;
        self.t_make_parallel(g, to, ParallelMode::Nearest, &mut t);
        self.gm_transform(g, &t);
    }

    /// `DCM2_gm_make_perpendicular(g, to)` (0x5c6b10): `DCM2_t_make_perpendicular(g, to, T)` (0xb1ee80, no root) from
    /// the identity, then slot 38 applies T to `g`. O(1).
    pub(crate) fn gm_make_perpendicular(&mut self, g: Id<GNode>, to: Id<GNode>) {
        let mut t = Transform2d::IDENTITY;
        self.t_make_perpendicular(g, to, None, &mut t);
        self.gm_transform(g, &t);
    }

    /// The angle component of a member in `remove_equivalence_with` (0xac0da0, decompiled lines 264 to 279): 2 for
    /// the types of the mask 0x4080788, `angle_component` (0xab3be0, [`Self::subdiagram_angle_component`]) for the
    /// mask 0x340070, 1 for the mask 0x10002, and −1 for the other types and for a type more than 26 (an unsigned
    /// compare). [`comp_owned`] maps −1 to the component 0. O(n).
    fn equivalence_angle_component(&self, s: &Subdiagram, g: Id<GNode>) -> usize {
        let kind = self.geometry(g).kind.0;
        let bit = |mask: u64| u32::try_from(kind).is_ok_and(|k| k <= 26 && (mask >> k) & 1 != 0);
        let c = if bit(0x408_0788) {
            2
        } else if bit(0x34_0070) {
            self.subdiagram_angle_component(s, g)
        } else if bit(0x1_0002) {
            1
        } else {
            -1
        };
        usize::try_from(c).unwrap_or(usize::MAX)
    }

    /// `DCM2_g_node::equal_major_radius(other)` (0x48d2a0): the two geometries have the same type, and the equal
    /// radius class (+156) of `a` is not 0 and is the class of `b`. O(1).
    pub(crate) fn equal_major_radius(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].classes[2];
        self.geometry(a).kind == self.geometry(b).kind && class != 0 && self.g_nodes[b].classes[2] == class
    }

    /// `DCM2_g_node::equal_minor_radius(other)` (0x48d2d0): the class +160 of `a` is not 0 and is the class of `b`.
    /// The function does not compare the types. O(1).
    pub(crate) fn equal_minor_radius(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[a].classes[3];
        class != 0 && self.g_nodes[b].classes[3] == class
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::{free_angle_lines, tangent_circles};
    use crate::system::nodes::VNode;

    /// The resolutions of the sorter tests: A = 0.1 and E = 0.001.
    const SORT_A: f64 = 0.1;
    /// The relative tolerance E of the sorter tests
    const SORT_E: f64 = 0.001;

    /// The flagged items come first by |value|, then the other items by index. The value 0.5 (not less than A)
    /// clears its flag, and a value more than E sets the sort byte.
    #[test]
    fn the_sorter_puts_the_flagged_items_first_by_their_absolute_value() {
        let mut sorter = EquivalencesSorter::new();
        sorter.re_initialise(5);
        for (j, flag, value) in [
            (0, false, 0.0),
            (1, true, -0.05),
            (2, true, 0.01),
            (3, true, 0.5),
            (4, false, 0.0),
        ] {
            sorter.add(j, flag, value, SORT_A, SORT_E);
        }
        assert!(sorter.sort);
        assert!(!sorter.items.as_ref().is_some_and(|items| items[3].flag));
        sorter.sort();
        let order: Vec<usize> = (0..sorter.count()).map(|i| sorter.ordered_index(i)).collect();
        assert_eq!(order, [2, 1, 0, 3, 4]);
    }

    /// With no value more than E, the sorter keeps the sequence. A NaN keeps its flag and does not set the sort byte
    /// (`comisd` with `jnb` and `jbe`).
    #[test]
    fn the_sorter_without_the_sort_byte_gives_the_index() {
        let mut sorter = EquivalencesSorter::new();
        assert_eq!(sorter.ordered_index(3), 3);
        sorter.re_initialise(2);
        sorter.add(0, true, f64::NAN, SORT_A, SORT_E);
        sorter.add(1, true, 0.0005, SORT_A, SORT_E);
        assert!(!sorter.sort);
        assert!(sorter.items.as_ref().is_some_and(|items| items[0].flag));
        sorter.sort();
        assert_eq!((sorter.ordered_index(0), sorter.ordered_index(1)), (0, 1));
    }

    /// The compare function never gives 0, and a NaN value is after each other flagged value.
    #[test]
    fn the_compare_function_of_the_sorter() {
        let item = |index: i32, flag: bool, value: f64| SorterItem { index, flag, value };
        assert_eq!(sorter_order(&item(0, true, 2.0), &item(1, true, -1.0)), 1);
        assert_eq!(sorter_order(&item(0, true, 1.0), &item(1, true, 1.0)), -1);
        assert_eq!(sorter_order(&item(0, true, f64::NAN), &item(1, true, 1.0)), 1);
        assert_eq!(sorter_order(&item(5, false, 0.0), &item(5, false, 0.0)), -1);
        assert_eq!(sorter_order(&item(6, false, 0.0), &item(5, false, 0.0)), 1);
        assert_eq!(sorter_order(&item(6, false, 0.0), &item(5, true, 0.0)), 1);
        assert_eq!(sorter_order(&item(6, true, 0.0), &item(5, false, 0.0)), -1);
    }

    #[test]
    fn a_record_index_gives_the_member_or_the_fixed_neighbour() {
        assert_eq!(Record::of_index(0), None);
        assert_eq!(Record::of_index(1), Some(Record::Member(0)));
        assert_eq!(Record::of_index(3), Some(Record::Member(2)));
        assert_eq!(Record::of_index(-1), Some(Record::Fixed(0)));
        assert_eq!(Record::of_index(-2), Some(Record::Fixed(1)));
    }

    #[test]
    fn the_concentric_types_are_the_point_the_circles_the_ellipse_and_17() {
        let types: Vec<i32> = (-1..30).filter(|&t| a_concentric_type(t)).collect();
        assert_eq!(types, [0, 2, 3, 12, 17]);
    }

    /// The subdiagram of the circle 2 alone, with the fixed line 1 and the fixed point 4, as in `seek_numerical` of
    /// `o4_tangent_circles`: the concentric 15 moves the circle 2 onto the point 4, and the centre components of the
    /// circle get the owner of the point 4.
    #[test]
    fn the_concentric_point_gives_the_centre_of_the_circle() {
        let (mut s, [l1, c2, _, p4], d, [r11, _]) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        sub.g.retain(|r| r.node == c2);
        sub.v
            .retain(|r| matches!(r.node, VNode::D(x) if x == d[0] || x == d[3]) || r.node == VNode::R(r11));
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        assert_eq!(sub.fixed.iter().map(|r| r.node).collect::<Vec<_>>(), [l1, p4]);
        s.geometry_mut(c2).cached = Some(GeometryValue::Circle {
            centre: Vec2::new(0.0, 1.2),
            radius: 1.0,
        });
        assert!(s.equivalence_path_between(&sub, p4, c2, CONCENTRIC_BOND));
        // The fixture has no partition, thus no concentric class: nothing changes.
        let before = sub.clone();
        s.remove_equivalences(&mut sub);
        assert_eq!(sub, before);
        // `prune` gives the circle 2 and the point 4 one concentric class (+152).
        s.g_nodes[c2].classes[1] = 5;
        s.g_nodes[p4].classes[1] = 5;
        s.remove_equivalences(&mut sub);
        assert_eq!(sub.g[0].owners, [-2, -2, 1]);
        assert_eq!(sub.g[0].owned, [false, false, true]);
        assert_eq!(sub.g[0].concentric_to, -2);
        assert!(sub.modified);
        assert_eq!(s.centre_value(c2), Vec2::new(0.0, 1.0));
        assert!(sub.fixed.iter().all(|r| r.owned.iter().all(|&o| o)));
    }

    /// The concentric set of the circle 2 and the point 4: the tolerance is `sqrt(Lg · L / E) · 2.25`. The first
    /// record of the set in the order of the loop is the last fixed neighbour, the point 4. It keeps the result.
    #[test]
    fn concentric_set_solved_compares_the_centres_and_keeps_the_result() {
        let (mut s, [l1, c2, _, p4], d, [r11, _]) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        sub.g.retain(|r| r.node == c2);
        sub.v
            .retain(|r| matches!(r.node, VNode::D(x) if x == d[0] || x == d[3]) || r.node == VNode::R(r11));
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        assert_eq!(sub.fixed.iter().map(|r| r.node).collect::<Vec<_>>(), [l1, p4]);
        // With no concentric class, the set is empty, and the result is `true` with no state.
        assert!(s.concentric_set_solved(&mut sub, Record::Member(0)));
        assert!(sub.g.iter().chain(&sub.fixed).all(|r| r.concentric_set == 0));
        s.g_nodes[c2].classes[1] = 5;
        s.g_nodes[p4].classes[1] = 5;
        let res = s.globals.resolutions;
        let tolerance = maths::sqrt(s.globals.linear_accuracy * res.linear / res.relative) * CONCENTRIC_SET_FACTOR;
        let p = s.centre_value(p4);
        let circle = |s: &mut System<_>, y: f64| {
            s.geometry_mut(c2).cached = Some(GeometryValue::Circle {
                centre: Vec2::new(p.x, p.y + y),
                radius: 1.0,
            });
        };
        circle(&mut s, 0.5 * tolerance);
        assert!(s.concentric_set_solved(&mut sub, Record::Member(0)));
        assert_eq!(
            (sub.fixed[1].concentric_set, sub.g[0].concentric_set),
            (CONCENTRIC_SET_SOLVED, 0)
        );
        // The second call gives the state of the point 4 and does not read the centres.
        circle(&mut s, 2.0 * tolerance);
        assert!(s.concentric_set_solved(&mut sub, Record::Member(0)));
        sub.fixed[1].concentric_set = 0;
        assert!(!s.concentric_set_solved(&mut sub, Record::Fixed(1)));
        assert_eq!(sub.fixed[1].concentric_set, CONCENTRIC_SET_NOT_SOLVED);
        assert!(!s.concentric_set_solved(&mut sub, Record::Member(0)));
    }

    /// Without a frozen node, or outside the diagnostic mode, the path is good. With a frozen node, an active bond
    /// of the first node to the second node with the bond type in the property bits makes the path good.
    #[test]
    fn between_fixed_path_ok_needs_a_bond_only_for_a_frozen_node() {
        let (mut s, [l1, l2, _, p4], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        assert!(s.between_fixed_path_ok(&sub, l1, p4, 3));
        sub.diagnostic = true;
        assert!(s.between_fixed_path_ok(&sub, l1, p4, 3));
        s.g_nodes[l1].fixed = FixedState::FROZEN;
        let angle = d
            .iter()
            .copied()
            .find(|&x| s.d_nodes[x].kind.0 == 1)
            .expect("the angle 10");
        s.d_nodes[angle].properties = 1 << 3;
        assert!(!s.between_fixed_path_ok(&sub, l1, l2, 2));
        assert!(s.between_fixed_path_ok(&sub, l1, l2, 3));
        assert!(!s.between_fixed_path_ok(&sub, l1, p4, 3));
    }

    /// Two fixed lines that are perpendicular need no more test. Two fixed lines at a different angle go to the tail
    /// of `check_accuracy`, and a subdiagram with no v record keeps the byte +360 clear. A node that is not fixed
    /// gives nothing.
    #[test]
    fn check_accuracy_of_two_fixed_perpendicular_lines() {
        let (mut s, [l1, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l1, false);
        s.check_accuracy(&mut sub, l1, l2, 5);
        s.g_nodes[l2].fixed = FixedState::FIXED;
        s.check_accuracy(&mut sub, l1, l2, 5);
        assert!(!sub.inaccurate);
        s.geometry_mut(l2).cached = Some(GeometryValue::Line {
            point: Vec2::new(1.0, 1.0),
            direction: Vec2::new(0.0, 1.0),
        });
        s.check_accuracy(&mut sub, l1, l2, 5);
        s.check_accuracy(&mut sub, l1, l2, 6);
        s.check_accuracy(&mut sub, l1, l2, 4);
        assert!(!sub.inaccurate);
    }

    /// A component of a fixed neighbour with a different owner gets the column and the fixed type of the owner.
    #[test]
    fn find_dof_of_a_fixed_neighbour_copies_the_owner() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        let point = sub
            .fixed
            .iter()
            .position(|r| s.geometry(r.node).kind.0 == 0)
            .expect("the fixed point 4");
        let member = sub
            .g
            .iter()
            .position(|r| s.geometry(r.node).kind.0 == 0)
            .expect("the point 3");
        sub.g[member].columns = vec![5, 6];
        sub.g[member].fixed = vec![0, 3];
        let owner = sub.g[member].index;
        sub.set_owner(Record::Fixed(point), 1, owner);
        s.find_dof_of(&mut sub, Record::Fixed(point), 0);
        s.find_dof_of(&mut sub, Record::Fixed(point), 1);
        assert_eq!(sub.fixed[point].columns[1], 6);
        assert_eq!(sub.fixed[point].fixed[1], 3);
        assert_eq!(sub.fixed[point].columns[0], sub.fixed[point].index);
    }

    /// The free angle lines have no equivalence: the records keep their owners.
    #[test]
    fn the_free_angle_lines_keep_their_owners() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        let before = sub.clone();
        s.remove_equivalences(&mut sub);
        assert_eq!(sub, before);
    }

    /// The class tests: the perpendicular classes have the sum 0, and the equal radius classes are equal.
    #[test]
    fn the_perpendicular_and_the_equal_radius_classes() {
        let (mut s, [l1, c2, c3, p4], _, _) = tangent_circles();
        assert!(!s.perpendicular_classes(l1, p4) && !s.equal_radius_classes(c2, c3));
        s.g_nodes[l1].classes[0] = 4;
        s.g_nodes[p4].classes[0] = -4;
        s.g_nodes[c2].classes[2] = 6;
        s.g_nodes[c3].classes[2] = 6;
        s.g_nodes[p4].classes[2] = 6;
        assert!(s.perpendicular_classes(l1, p4) && s.equal_radius_classes(c2, c3));
        assert!(!s.equal_radius_classes(c2, p4));
    }

    /// `set_anti_coi` of a line whose component 0 has a member owner copies the byte +120 of the owner, or its opposite
    /// for an anti-aligned owner. `find_dof` copies the column and the fixed type of the owner.
    #[test]
    fn set_anti_coi_of_a_line_and_find_dof() {
        let (sub_s, [_, l2, p3, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub_s.collect_members(&mut sub);
        sub_s.estimate_size(&mut sub);
        sub_s.init_numerics(&mut sub);
        let line = sub.g.iter().position(|r| r.node == l2).expect("the line 2");
        let point = sub.g.iter().position(|r| r.node == p3).expect("the point 3");
        sub_s.set_anti_coi(&mut sub, line);
        assert!(!sub.g[line].reversed);
        sub.g[point].columns = vec![7, 8];
        sub.g[point].fixed = vec![2, 3];
        let owner = sub.g[point].index;
        let mut copy = sub.clone();
        copy.g.push(copy.g[point].clone());
        let last = copy.g.len() - 1;
        copy.set_owner(Record::Member(last), 1, owner);
        sub_s.find_dof(&mut copy, last, 1);
        assert_eq!((copy.g[last].columns[1], copy.g[last].fixed[1]), (8, 3));
        // The line 2 against itself as the owner: the root 1 keeps the byte of the owner.
        let own = sub.g[line].index;
        sub.set_owner(Record::Member(line), 0, own);
        sub.g[line].owned[0] = false;
        sub.g[line].reversed = true;
        sub_s.set_anti_coi(&mut sub, line);
        assert!(sub.g[line].reversed);
        // The point 3 as the owner: its direction (0, 0) gives the root 1, thus the byte of the point.
        sub.set_owner(Record::Member(line), 0, owner);
        sub_s.set_anti_coi(&mut sub, line);
        assert!(!sub.g[line].reversed);
    }

    /// `make_concentric` moves the circle 3 onto the centre of the circle 2.
    #[test]
    fn make_concentric_moves_the_centre() {
        let (mut s, [_, c2, c3, _], _, _) = tangent_circles();
        s.make_concentric(c3, c2);
        assert_eq!(s.centre_value(c3), s.centre_value(c2));
    }
}
