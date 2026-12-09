//! The start value of a circular pattern node: `DCM2_circular_pattern_node::initialise_value` (slot 373, 0x7a3fe0),
//! `check_for_bad_user_value` (slot 371, 0x79e5e0), and their parts.
//!
//! The parts that `p4_circular_pattern` runs are measured with `gdb`: `determine_sense` with and without a step,
//! `mark_offsets`, `value_from_unit_multiplier` with the result 0, `lowest_residual_value` with one value, and
//! `cpattern_value_from_p`. The other branches come from the decompiled text and the disassembly (reading only).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch::{jb, jbe};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode, RNode};
use crate::system::pattern_star::PATTERN_STAR_D;

/// 2π: the double at 0xB88090
const TWO_PI: f64 = std::f64::consts::TAU;
/// π: the double that `cpattern_value_from_p` multiplies with the winding root
const PI: f64 = std::f64::consts::PI;
/// The bit 0x40 of the flag word (+120) of the dimension data: `determine_sense` reads it on the PATTERNED d node
const ALIGNMENT_SPECIFIED: u32 = crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
/// The maximum number of values that `lowest_residual_value` (0x7a1cc0) tries
const MAX_TRIES: usize = 10;
/// The types of an r node with a signed value in `DCM2_r_node::solved_value` (0x93eec0): bit t − 27 of this mask
const SIGNED_R_TYPES: u64 = 0x1_4001_E000_1007;

/// `DCM2_map_into_range(x, lo, hi)` (0x5c9470): x moved into the range [lo, hi) by multiples of hi − lo. O(1) plus
/// the correction loops, which run at most a few times after the `floor` step.
///
/// The disassembly gives the steps:
///
/// 1. `lo == hi` (`ucomisd`, a NaN is not equal) gives x.
/// 2. If lo > hi, the two bounds change places.
/// 3. y = ((x − lo) − floor((x − lo) / w)·w) + lo, with w = hi − lo (`roundsd` with the mode 9, floor).
/// 4. If y ≥ hi: y −= w while y ≥ hi. Then y += w while lo > y.
#[must_use]
pub fn map_into_range(x: f64, lo: f64, hi: f64) -> f64 {
    if lo == hi {
        return x;
    }
    let (lo, hi) = if lo > hi { (hi, lo) } else { (lo, hi) };
    let d = x - lo;
    let w = hi - lo;
    let mut y = (d - (d / w).floor() * w) + lo;
    if !jb(y, hi) {
        loop {
            y -= w;
            if jb(y, hi) {
                break;
            }
        }
    }
    while lo > y {
        y += w;
    }
    y
}

/// The arguments of [`cpattern_value_from_p`] that do not come from the bond.
#[derive(Clone, Copy, Debug)]
pub struct CircularValueArgs {
    /// L: the linear resolution (manager globals +88, the geometry +16)
    pub linear: f64,
    /// E: the relative resolution (manager globals +104)
    pub relative: f64,
    /// The sense of the pattern geometry (slot 96, `pattern_sense`, the integer +424)
    pub sense: i32,
    /// The divisor: −m, with m the multiplier of the bond
    pub divisor: i32,
    /// The winding root of the PATTERNED dimension data (slot 24, `pattern_winding_root`, +152)
    pub winding: i32,
    /// `pattern_sense() < 0` of `determine_value_from_bond`: the angle goes the other way
    pub flip: bool,
}

/// `cpattern_value_from_p(M, F, c, pattern, −m, winding, &value, flip)` (0x7b5580): the step of a circular pattern from
/// the positions M (`gm_value`) and F (`gm_value_f`) around the centre c. `None` is the result 0. O(1).
///
/// 1. With x = M − c and v = F − c: `None` if L > |x| or L > |v|.
/// 2. a = `atan2(x.y, x.x)`, or 0 if E > |x.y| and E > |x.x|. 2π is added to a negative angle. b is the same for v.
/// 3. t = `map_into_range(b − a, 0, 2π)`.
/// 4. Without `flip`: r = (2w·π + t) / (−m), negated for a negative sense. With `flip`: r = (2w·π +
///    `map_into_range(2π − t, 0, 2π)`) / (−m), with no test of the sense.
/// 5. The value is `map_into_range(r, 0, 2π)`.
///
/// Measured with `gdb` in `p4_circular_pattern`: M = (2, 0), F = (0.25, 1.75), c = (0, 0), −m = 2, and the winding 0
/// give t = 0x3ff6dcc57bb565fd and the value 0x3fe6dcc57bb565fd.
#[must_use]
pub fn cpattern_value_from_p(m: Vec2, f: Vec2, c: Vec2, args: &CircularValueArgs) -> Option<f64> {
    let x = m - c;
    let v = f - c;
    if args.linear > x.length() || args.linear > v.length() {
        return None;
    }
    let angle = |p: Vec2| {
        if args.relative > p.y.abs() && args.relative > p.x.abs() {
            return 0.0;
        }
        let a = d3u::maths::atan2(p.y, p.x);
        if 0.0 > a { a + TWO_PI } else { a }
    };
    let a = angle(x);
    let b = angle(v);
    let t = map_into_range(b - a, 0.0, TWO_PI);
    let winding = f64::from(args.winding.wrapping_mul(2));
    let divisor = f64::from(args.divisor);
    let r = if args.flip {
        (winding * PI + map_into_range(TWO_PI - t, 0.0, TWO_PI)) / divisor
    } else {
        let r = (winding * PI + t) / divisor;
        if args.sense < 0 { -r } else { r }
    };
    Some(map_into_range(r, 0.0, TWO_PI))
}

/// `cpattern_angle_from_p(p1, p2, c, &a, mg)` (0x7b53d0): the angle from p1 to p2 around the centre c. `None` is the
/// result 0. O(1).
///
/// 1. With x = p1 − c and v = p2 − c: `None` if L > |x| or L > |v|.
/// 2. a1 = `atan2(x.y, x.x)`, or 0 if E > |x.y| and E > |x.x|. 2π is added to a negative angle. a2 is the same for v
///    (the test is E ≤ |v.y| or E ≤ |v.x|).
/// 3. The angle is `map_into_range(a2 − a1, 0, 2π)`.
#[must_use]
pub fn cpattern_angle_from_p(p1: Vec2, p2: Vec2, c: Vec2, linear: f64, relative: f64) -> Option<f64> {
    let x = p1 - c;
    let v = p2 - c;
    if linear > x.length() || linear > v.length() {
        return None;
    }
    let a1 = if relative > x.y.abs() && relative > x.x.abs() {
        0.0
    } else {
        let a = d3u::maths::atan2(x.y, x.x);
        if a < 0.0 { a + TWO_PI } else { a }
    };
    let a2 = if relative <= v.y.abs() || relative <= v.x.abs() {
        let a = d3u::maths::atan2(v.y, v.x);
        if a < 0.0 { a + TWO_PI } else { a }
    } else {
        0.0
    };
    Some(map_into_range(a2 - a1, 0.0, TWO_PI))
}

/// `cpattern_angle_from_dir(g1, g2, root, &a)` (0x7b5040, static) with the directions d1 and d2 (slot 172 of the two
/// geometries) and E of the second geometry (manager globals +104). The result of the original is always 1. O(1).
///
/// u is d1 if `root & !2` is 1, else −d1. With the cross product x = u × d2 and the dot product y = u·d2, the angle is
/// `atan2(x, y)` if E ≤ |x| or E ≤ |y|, with 2π added to a negative angle, else 0.
#[must_use]
pub fn cpattern_angle_from_dir(d1: Vec2, d2: Vec2, root: i32, relative: f64) -> f64 {
    let u = if root & !2 == 1 { d1 } else { -d1 };
    let dot = u.dot(d2);
    let cross = u.cross(d2);
    if relative <= cross.abs() || relative <= dot.abs() {
        let a = d3u::maths::atan2(cross, dot);
        if a < 0.0 { a + TWO_PI } else { a }
    } else {
        0.0
    }
}

/// `cpattern_value_from_dir(M, F, root, winding, −m, pattern, &value, flip)` (0x7b5190): the step of a circular
/// pattern from the directions of the geometry M that moves (+0) and of the partner F (+8). The result of the
/// original is always 1. O(1).
///
/// 1. u = slot 172 of M (`direction(true, true)`), negated if `root & !2` is not 1, and v = slot 172 of F.
/// 2. a = `atan2(u × v, u % v)`, or 0 if E > |u × v| and E > |u % v|, for the relative resolution E (the globals of F,
///    +104). 2π is added to a negative angle.
/// 3. Without `flip`: r = (2w·π + a) / (−m), negated for a negative sense. With `flip`: r = (2w·π +
///    `map_into_range(2π − a, 0, 2π)`) / (−m), with no test of the sense.
/// 4. The value is `map_into_range(r, 0, 2π)`.
#[must_use]
pub fn cpattern_value_from_dir(m: Vec2, f: Vec2, root: i32, args: &CircularValueArgs) -> f64 {
    let u = if root & !2 == 1 { m } else { -m };
    let dot = u.dot(f);
    let cross = u.cross(f);
    let a = if args.relative > cross.abs() && args.relative > dot.abs() {
        0.0
    } else {
        let a = d3u::maths::atan2(cross, dot);
        if a < 0.0 { a + TWO_PI } else { a }
    };
    let winding = f64::from(args.winding.wrapping_mul(2));
    let divisor = f64::from(args.divisor);
    let r = if args.flip {
        (winding * PI + map_into_range(TWO_PI - a, 0.0, TWO_PI)) / divisor
    } else {
        let r = (winding * PI + a) / divisor;
        if args.sense < 0 { -r } else { r }
    };
    map_into_range(r, 0.0, TWO_PI)
}

/// The inlined selection of `lowest_residual_value` (0x7a1cc0, the code from 0x7a1e9f to 0x7a2034 and its end at
/// 0x7a254e), a quickselect in the manner of `std::nth_element`: the values of the `DCM2_dn_vector` move with their d
/// nodes, so that the first `keep` entries are the smallest. The sequence in the first `keep` entries and after them
/// is the sequence of the original, not an increasing sequence. O(n) on average, or O(n²) at worst.
///
/// Two entries sort as in a quicksort with the median of three: each pass on the range [lo, hi] with the first entry
/// f = lo + 1 swaps f with the entry ((f + hi + 1) >> 1) − 1, then puts the median of lo, f, and hi at f (the three
/// compares are `ja`). Each entry less than the pivot (`ja`) stays left of it, and each entry more than the pivot
/// (`ja`) goes right of it. With the pivot at k: if k + 1 is not less than `keep`, hi becomes k − 1. If k is not less
/// than `keep`, the same lo sorts again. Else the next range starts at the stop i of the left scan (lo = i). A range of
/// two entries gets one compare and swap. One entry, or none, does not sort.
pub fn partial_sort_values<T: Copy>(a: &mut [(f64, T)], keep: usize) {
    let n = a.len();
    if n <= 1 {
        return;
    }
    let keep = isize::try_from(keep).unwrap_or(isize::MAX);
    let at = |k: isize| usize::try_from(k).expect("an index of the sort is not negative");
    let swap_if_more = |a: &mut [(f64, T)], x: isize, y: isize| {
        if a[at(x)].0 > a[at(y)].0 {
            a.swap(at(x), at(y));
        }
    };
    let mut hi = isize::try_from(n).expect("a small vector") - 1;
    if n == 2 {
        swap_if_more(a, 0, 1);
        return;
    }
    let mut lo: isize = 0;
    let mut first: isize = 1;
    loop {
        let mid = ((first + hi + 1) >> 1) - 1;
        a.swap(at(first), at(mid));
        swap_if_more(a, lo, hi);
        swap_if_more(a, first, hi);
        swap_if_more(a, lo, first);
        let pivot = a[at(first)];
        let mut j = hi;
        let mut i = first + 1;
        let k = loop {
            if pivot.0 > a[at(i)].0 {
                i += 1;
                continue;
            }
            loop {
                j -= 1;
                // `comisd` with `ja` continues the scan (0x7a2013): a NaN stops it.
                if jbe(a[at(j)].0, pivot.0) {
                    break;
                }
            }
            if j < i {
                break j;
            }
            a.swap(at(i), at(j));
            i += 1;
        };
        a[at(first)] = a[at(k)];
        a[at(k)] = pivot;
        if keep <= k + 1 {
            hi = k - 1;
        }
        if keep <= k {
            first = lo + 1;
            if hi <= first {
                if hi == first {
                    swap_if_more(a, lo, hi);
                }
                return;
            }
            continue;
        }
        first = i + 1;
        if first < hi {
            lo = i;
            continue;
        }
        if hi == first {
            swap_if_more(a, i, hi);
        }
        return;
    }
}

impl<F: Application> System<F> {
    /// `DCM2_circular_pattern_node::initialise_value()` (slot 373, 0x7a3fe0). O(b) in the bonds, plus
    /// [`Self::lowest_residual_value`].
    ///
    /// 1. A value of the application (slot 105) gives no change.
    /// 2. With the byte +536: `then_offset_1(0 − pattern_value(true))`, then [`Self::set_pattern_star_roots`].
    /// 3. [`Self::reset_winding_root_numbers`] and [`Self::determine_sense`].
    /// 4. A closed pattern (+540 = n, not 0): the value becomes ±2π / n (−2π if a step r node exists and the sense
    ///    is negative), then `reset_transform(false)` and the roots.
    /// 5. Else, with no bond the function stops. The value of the state becomes 0. If a step r node exists, a
    ///    negative sense can change. Then [`Self::value_from_unit_multiplier`], or [`Self::lowest_residual_value`] if
    ///    it gives `false`.
    /// 6. v = `pattern_value(true)`, moved by a multiple of 2π to the nearest of the solved value of the step r node.
    ///    If |v| > A (the angular resolution) and the identity class (+144) is not 0, the geometry +432 becomes 2π / v.
    /// 7. `reset_transform(false)` (slot 27), slot 211 with v, and the roots.
    ///
    /// Measured with `gdb` in `p4_circular_pattern`: the first solve gives +392 = 0x3fe6dcc57bb565fd and +432 =
    /// 0x402196c0fedb2387, the second solve π/4 and 8.0.
    pub(crate) fn circular_pattern_initialise_value(&mut self, g: Id<GNode>) {
        let data = self.geometry(g).pattern.expect("a pattern geometry");
        if data.app_supplies {
            return;
        }
        if self.g_nodes[g].pattern.as_ref().is_some_and(|node| node.byte_536) {
            let delta = 0.0 - self.pattern_value(g, true);
            self.then_offset_1(g, delta);
            self.set_pattern_star_roots(g);
            return;
        }
        self.reset_winding_root_numbers(g);
        self.determine_sense(g);
        let closed = self.g_nodes[g].pattern.as_ref().map_or(0, |node| node.int_540);
        if closed != 0 {
            let mut step = TWO_PI;
            if self.free_pattern_step(g).is_some() && self.sense_determined_negative(g) {
                if self.circular_sense(g) == -1 {
                    self.init_sense(g, 1, true);
                }
                step = -TWO_PI;
            }
            self.initialise_pattern_value(g, step / f64::from(closed));
            self.reset_transform(g, false);
            self.set_pattern_star_roots(g);
            return;
        }
        if self.bond_lists[self.g_nodes[g].bonds].head().is_none() {
            return;
        }
        let delta = 0.0 - self.pattern_value(g, true);
        self.then_offset_1(g, delta);
        if self.free_pattern_step(g).is_some() && self.sense_determined_negative(g) && self.circular_sense(g) == 1 {
            self.init_sense(g, -1, true);
        }
        if !self.value_from_unit_multiplier(g) {
            self.lowest_residual_value(g);
        }
        if self.free_pattern_step(g).is_some() && self.sense_determined_negative(g) && self.circular_sense(g) == -1 {
            self.init_sense(g, 1, true);
            let a = self.pattern_value(g, true);
            let b = self.pattern_value(g, true);
            self.then_offset_1(g, -a - b);
        }
        let mut value = self.pattern_value(g, true);
        if let Some(r) = self.free_pattern_step(g) {
            let solved = self.r_solved_value(r);
            value = value - d3u::maths::round((value - solved) / TWO_PI) * TWO_PI;
        }
        if value.abs() > self.globals.resolutions.angular && self.g_nodes[g].identity_class != 0 {
            self.circular_data_mut(g).qword_432 = (TWO_PI / value).to_bits();
        }
        self.reset_transform(g, false);
        self.initialise_pattern_value(g, value);
        self.set_pattern_star_roots(g);
    }

    /// `DCM2_circular_pattern_node::check_for_bad_user_value()` (slot 371, 0x79e5e0): nothing if the application does
    /// not supply the value. O(1) in that case.
    ///
    /// # Panics
    ///
    /// For a value of the application: `DCM2_pattern_g_and_ds::common_value` is not read (task B.4).
    pub(crate) fn circular_check_for_bad_user_value(&self, g: Id<GNode>) {
        let supplies = self.geometry(g).pattern.is_some_and(|data| data.app_supplies);
        assert!(
            !supplies,
            "check_for_bad_user_value (0x79e5e0) of a value of the application needs \
             DCM2_pattern_g_and_ds::common_value: task B.4"
        );
    }

    /// The loop of `initialise_value` (0x7a3fe0) and `lowest_residual_value` (0x7a1cc0) on the active bonds (+16) of
    /// `g`: slot 60 (`set_root_number(0)`, [`Self::set_pattern_star_root_number`]) of each d node of the type 42. O(b).
    pub(crate) fn set_pattern_star_roots(&mut self, g: Id<GNode>) {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == PATTERN_STAR_D {
                self.set_pattern_star_root_number(d);
            }
        }
    }

    /// `DCM2_circular_pattern_node::reset_winding_root_numbers()` (0x7a1c20): for each d node of the type 42 of the
    /// active bonds (+16), slot 25 of the PATTERNED dimension data (`set_pattern_winding_root(0)`, 0x37f560). O(b).
    pub(crate) fn reset_winding_root_numbers(&mut self, g: Id<GNode>) {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let origin = self
                .pattern_star_origin(d)
                .expect("a pattern d node has its PATTERNED d node");
            if let Some(data) = self.patterned.get_mut(&origin) {
                data.winding_root = 0;
            }
        }
    }

    /// `DCM2_circular_pattern_node::calculate_and_set_winding_root(star)` (0x7a26d0) of the circular pattern node `g`
    /// and the pattern star `star`: the number of whole turns between the angle of the pattern and the measured angle
    /// of the two ends of the star. The result is the success of the measure. O(1).
    ///
    /// 1. The active components of the star (`active_angle`, `active_centre`), the alias type (slot 3) of the first
    ///    end (`gact_node`), and the root w = `root(1)` of the dimension data of the PATTERNED d node of the star
    ///    (+560).
    /// 2. c is the value (slot 169 with `true`) of the node of the first bond of the third star d node (+544): the
    ///    centre of the pattern.
    /// 3. `DCM2_cpattern_measure_angle(first end, second end, c, w, &a, alias, centre, angle)` (0x7b6af0,
    ///    [`Self::cpattern_measure_angle`]).
    /// 4. With a measured angle a: s = −1 for a negative sense of the pattern node of step 2 (slot 96), else 1, and m
    ///    the multiplier of the first star d node (+528, slot 293 `pattern_multiplier(gact, goth)`, 0x7be5b0). q =
    ///    (v·(s·m) − a)/2π, with v the value of `g` (slot 86, `pattern_value(true)`). If L ≤ |q| (manager globals +88),
    ///    k = ⌊q⌋ (`roundsd` with the mode 9, then `cvttsd2si`), and the root is k + 1 if A > |(q − k) − 1| (manager
    ///    globals +96), else k. Each other case gives the root 0.
    /// 5. The PATTERNED dimension data gets the root (slot 4 of the data, the integer +152).
    ///
    /// The reads of the geometries go through the bond geometries, thus a geometry with no cache logs its reads.
    pub(crate) fn calculate_and_set_winding_root(&mut self, g: Id<GNode>, star: Id<GNode>) -> bool {
        let rigid = self.g_nodes[star]
            .rigid_star
            .expect("a pattern star is a rigid star node (+552)");
        let (angle, centre) = (rigid.active_angle(), rigid.active_centre());
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let alias = self.geometry(gact).kind.class_alias();
        let origin = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .origin;
        let root = self.d_nodes[origin].data.root(1);
        let [d1, _, d3] = self.star_d_nodes(star);
        let pattern = self.bonds[self.d_nodes[d3].bonds[0]].g_node;
        let view = self.bond_globals().view;
        let c = self.bond_geometry(pattern).value(&view);
        let measured = self.cpattern_measure_angle(gact, goth, c, root, alias, centre, angle);
        let mut winding = 0;
        if let Some(a) = measured {
            let sign = if self.circular_sense(pattern) < 0 { -1 } else { 1 };
            let d1_origin = self.pattern_star_origin(d1).unwrap_or(origin);
            let m = self.signed_pattern_multiplier(d1_origin, gact, goth);
            let scaled = f64::from(sign) * f64::from(m);
            let q = (self.pattern_value(g, true) * scaled - a) / TWO_PI;
            let r = self.globals.resolutions;
            if r.linear <= q.abs() {
                #[allow(clippy::cast_possible_truncation)]
                let k = q.floor() as i32;
                winding = k + i32::from(r.angular > ((q - f64::from(k)) - 1.0).abs());
            }
        }
        if let Some(data) = self.patterned.get_mut(&origin) {
            data.winding_root = winding;
        }
        measured.is_some()
    }

    /// `DCM2_cpattern_measure_angle(g1, g2, c, root, &a, alias, centre, angle)` (0x7b6af0) of the two ends `g1` and `g2`
    /// of a pattern star. The result is the angle a, or `None` for the result 0. O(1).
    ///
    /// - The alias 1 (a line): [`cpattern_angle_from_dir`] of the directions (slot 172) of `g1`, then of `g2`.
    /// - The alias 3 (an ellipse class): with `centre`, [`cpattern_angle_from_p`] of the values (slot 169 with `true`)
    ///   of `g1` and `g2` around c, with the value of `g2` read first. A failure with `angle` gives the angle of the
    ///   directions.
    /// - The alias 0 (a point class): `cpattern_angle_from_p` of the values, the value of `g2` read first.
    /// - Each other alias gives `None`.
    #[allow(clippy::too_many_arguments)]
    fn cpattern_measure_angle(
        &self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        c: Vec2,
        root: i32,
        alias: GeometryKind,
        centre: bool,
        angle: bool,
    ) -> Option<f64> {
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let from_dir = || {
            let u = b1.direction(&view);
            let v = b2.direction(&view);
            Some(cpattern_angle_from_dir(u, v, root, r.relative))
        };
        let from_p = || {
            let q = b2.value(&view);
            let p = b1.value(&view);
            cpattern_angle_from_p(p, q, c, r.linear, r.relative)
        };
        match alias {
            GeometryKind::LINE => from_dir(),
            GeometryKind::ELLIPSE => {
                let measured = if centre { from_p() } else { None };
                if measured.is_none() && angle {
                    from_dir()
                } else {
                    measured
                }
            }
            GeometryKind::POINT => from_p(),
            _ => None,
        }
    }

    /// The first active radius bond (g node +176, hr +52 = 0) of `g` whose r node is not a system r node (r node slot
    /// 129, [`Self::r_node_system`] with `false`): the step of the pattern. The loop is in `determine_sense` and four
    /// times in `initialise_value`. O(k) in the radius bonds.
    fn free_pattern_step(&self, g: Id<GNode>) -> Option<Id<RNode>> {
        let node = &self.g_nodes[g];
        let list = node.radius_bonds?;
        let active = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(active)
            .map(|hr| self.radius_bonds[hr].r_node)
            .find(|&r| !self.r_node_system(r))
    }

    /// `DCM2_r_node::system(false)` (r node slot 129, 0x93de20): `true` if the list of the r node is not the radius
    /// list (+160) of its partition and not the list +168, which the port does not have. The port compares the list
    /// with the radius list of each partition, thus an r node of a system radius list (+152) gives `true`. O(p) in
    /// the partitions.
    ///
    /// # Panics
    ///
    /// For an r node in no list: the original reads the list of a null pointer.
    #[must_use]
    pub(crate) fn r_node_system(&self, r: Id<RNode>) -> bool {
        let list = self.r_nodes[r]
            .links
            .list()
            .unwrap_or_else(|| panic!("DCM2_r_node::system (0x93de20) of the r node {r:?} in no list"));
        // An r node of a system radius list (+152) is in no radius list of a partition.
        !self.partitions.iter().any(|(_, p)| p.radii == Some(list))
    }

    /// `DCM2_r_node::solved_value()` (r node slot 95, 0x93eec0): with a variable (+128, `DCM_add_vr`), the value of
    /// the variable in the present state (`DCM2_variable_g_node::value`, 0xb7d720). Else the value of its dimension
    /// data. Then `fabs` for a type t whose bit t − 27 of 0x14001E0001007 is clear. A `DCM2_int_patt_val_r_node` has
    /// its own slot 95 ([`Self::int_patt_val_value`]). O(1).
    #[must_use]
    pub(crate) fn r_solved_value(&self, r: Id<RNode>) -> f64 {
        if let Some(value) = self.int_patt_val_value(r, true) {
            return value;
        }
        self.stop_at_directed_r_override(r, 95);
        let node = &self.r_nodes[r];
        let value = match node.variable {
            Some(v) => self.variable_g_value_in(v, self.globals.apply_state),
            None => node.data.value(),
        };
        let signed = u32::try_from(node.kind.0 - 27).is_ok_and(|bit| bit <= 0x30 && SIGNED_R_TYPES >> bit & 1 != 0);
        if signed { value } else { value.abs() }
    }

    /// The circular pattern geometry of `g`, to write. O(1).
    fn circular_data_mut(&mut self, g: Id<GNode>) -> &mut crate::system::patterns::PatternGeometry {
        self.geometry_mut(g)
            .pattern
            .as_mut()
            .expect("a circular pattern geometry")
    }

    /// `DCM2_circular_pattern::pattern_sense()` (slot 96, 0x5b08c0): the integer +424. O(1).
    #[must_use]
    pub(crate) fn circular_sense(&self, g: Id<GNode>) -> i32 {
        self.geometry(g).pattern.map_or(1, |data| data.int_424)
    }

    /// `DCM2_circular_pattern::sense_determined()` (slot 102, 0x5d1a40): the byte +428, which `init_sense` sets.
    /// `false` for a geometry with no pattern data. O(1).
    #[must_use]
    pub(super) fn sense_determined(&self, g: Id<GNode>) -> bool {
        self.geometry(g).pattern.is_some_and(|data| data.word_428 & 0xFF != 0)
    }

    /// `DCM2_circular_pattern::sense_determined_negative()` (slot 103, 0x5d1a50): the byte +429. O(1).
    #[must_use]
    pub(crate) fn sense_determined_negative(&self, g: Id<GNode>) -> bool {
        self.geometry(g).pattern.is_some_and(|data| data.word_428 >> 8 != 0)
    }

    /// `DCM2_circular_pattern::init_sense(s, keep)` (0x5be600): +424 = s and the byte +428 = 1. Without `keep`, the byte
    /// +429 becomes `s < 0`. O(1).
    pub(crate) fn init_sense(&mut self, g: Id<GNode>, sense: i32, keep: bool) {
        let data = self.circular_data_mut(g);
        data.int_424 = sense;
        data.word_428 |= 1;
        if !keep {
            data.word_428 = (data.word_428 & 0xFF) | (u16::from(sense < 0) << 8);
        }
    }

    /// `DCM2_circular_pattern_node::determine_sense()` (0x7a3b60). O(b) plus the walk of [`Self::mark_offsets`].
    ///
    /// 1. v31 is `true` if no bond (all bonds, +20) has a pattern star whose PATTERNED dimension data has the flag
    ///    0x40 (+120).
    /// 2. An identity class (+144) of 0 gives no change.
    /// 3. With +540 = 0: a step r node ([`Self::free_pattern_step`]) or a value of the application gives
    ///    `init_sense(1, false)`. With +540 = 1 or 2: `init_sense(1, false)`.
    /// 4. Else, for each bond (all bonds) that is not passive with a passive pair, with a d node of the type 42 whose
    ///    `star_orig_gact` (slot 282) has no flag: [`Self::mark_offsets`] from that node with the offset 0. More than
    ///    two nodes give `pattern_sense_general`, and two nodes with +540 not 0 give `pattern_sense_from_two`. A
    ///    sense that is not 0 goes to `init_sense(sense, false)`, and the loop stops.
    /// 5. With no sense and +540 not 0: `pattern_sense_closed_circular`.
    /// 6. `reset_int` (0x725570) on the list of the node (+8) and on the resolved list (+72) of its system.
    ///
    /// Measured with `gdb` in `p4_circular_pattern`: the first solve gives `init_sense(1, 0)` from the step. The
    /// second solve calls `mark_offsets` for the points 2 and 3 (the offsets 0 and 2) and gives no sense.
    ///
    /// # Panics
    ///
    /// As [`Self::pattern_sense_closed_circular`].
    pub(crate) fn determine_sense(&mut self, g: Id<GNode>) {
        let all = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let aligned = all.iter().any(|&h| {
            let d = self.bonds[h].d_node;
            self.pattern_star_of_d(d).is_some()
                && self
                    .pattern_star_origin(d)
                    .is_some_and(|origin| self.d_nodes[origin].data.flags & ALIGNMENT_SPECIFIED != 0)
        });
        if self.g_nodes[g].identity_class == 0 {
            return;
        }
        let closed = self.g_nodes[g].pattern.as_ref().map_or(0, |node| node.int_540);
        let supplies = self.geometry(g).pattern.is_some_and(|data| data.app_supplies);
        if (closed == 0 && (self.free_pattern_step(g).is_some() || supplies)) || matches!(closed, 1 | 2) {
            self.init_sense(g, 1, false);
            return;
        }
        let mut flagged = HashSet::new();
        let mut found = false;
        for h in all {
            let bond = &self.bonds[h];
            if bond.passive && bond.pair.is_some_and(|pair| self.bonds[pair].passive) {
                continue;
            }
            let d = bond.d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let star = self
                .pattern_star_of_d(d)
                .expect("a d node of the type 42 has a pattern star");
            let start = self.gact_node(star);
            if flagged.contains(&start) {
                continue;
            }
            let mut stack = Vec::new();
            self.mark_offsets(g, start, &mut stack, &mut flagged, 0, !aligned);
            let sense = if stack.len() > 2 {
                self.pattern_sense_general(g, &stack)
            } else if stack.len() == 2 && closed != 0 {
                self.pattern_sense_from_two(g, &stack)
            } else {
                0
            };
            if sense != 0 {
                self.init_sense(g, sense, false);
                found = true;
                break;
            }
        }
        if !found && closed != 0 {
            let sense = self.pattern_sense_closed_circular(g);
            if sense != 0 {
                self.init_sense(g, sense, false);
            }
        }
        if let Some(list) = self.g_nodes[g].links.list() {
            self.reset_int(list);
        }
        let resolved = self.partitions[self.partition_of(g)].resolved;
        self.reset_int(resolved);
    }

    /// The vectors from the centre c of the circular pattern `g` (`pattern_centre(true)`, slot 95) to the positions of
    /// `nodes` (slot 169 with `true`). If the first node is a line, each position is the projection of c onto its node
    /// (`DCM2_gm_projected_point`). O(k) for k nodes.
    fn sense_vectors(&self, g: Id<GNode>, nodes: &[Id<GNode>]) -> (Vec<Vec2>, Vec<Vec2>) {
        let globals = self.bond_globals();
        let centre = self.pattern_centre(g);
        let line = self.geometry(nodes[0]).kind == GeometryKind::LINE;
        let positions: Vec<Vec2> = nodes
            .iter()
            .map(|&x| {
                let geometry = self.bond_geometry(x);
                if line {
                    crate::measure::dimension_points::gm_projected_point(centre, &geometry, &globals).0
                } else {
                    geometry.value(&globals.view)
                }
            })
            .collect();
        let radii = positions.iter().map(|&p| p - centre).collect();
        (positions, radii)
    }

    /// `DCM2_circular_pattern_node::pattern_sense_from_two(S)` (0x7a1530) for the stack S of [`Self::mark_offsets`]
    /// with two nodes: the sense 1 or −1, or 0. O(1).
    ///
    /// N1 is the top of S and N2 the node below it, with the offsets o1 and o2 (+48). k = `relative_multiplier(o2,
    /// o1)` (slot 368: o2 − o1 in the range of the count n, +540). k = 0, or k = n / 2 for an even n, gives 0. The
    /// vectors r1 and r2 of [`Self::sense_vectors`]: L > |r1|, L > |r2|, or L > |p1 − p2| (L the linear resolution)
    /// gives 0, and A > |unit(r1) − unit(r2)| (A the angular resolution) gives 0. Else t = `atan2(r2 × r1, r2 · r1)`
    /// in [0, 2π), and the sense is 1 if (2k ≥ n) differs from (t ≥ π), else −1.
    fn pattern_sense_from_two(&self, g: Id<GNode>, stack: &[Id<GNode>]) -> i32 {
        let n = stack.len();
        let (first, second) = (stack[n - 1], stack[n - 2]);
        let count = self.g_nodes[g].pattern.as_ref().map_or(0, |node| node.int_540);
        let mut k = self.g_nodes[second].number.wrapping_sub(self.g_nodes[first].number);
        if count != 0 {
            while k < 0 {
                k = k.wrapping_add(count);
            }
            k %= count;
            if k == 0 || (count & 1 == 0 && count / 2 == k) {
                return 0;
            }
        } else if k == 0 {
            return 0;
        }
        let (positions, radii) = self.sense_vectors(g, &[first, second]);
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        if linear > radii[0].length() || linear > radii[1].length() || linear > (positions[0] - positions[1]).length() {
            return 0;
        }
        if angular > (radii[0].normalised() - radii[1].normalised()).length() {
            return 0;
        }
        let mut t = d3u::maths::atan2(radii[1].cross(radii[0]), radii[1].dot(radii[0]));
        if t < 0.0 {
            t += TWO_PI;
        }
        if (k.wrapping_mul(2) >= count) != (t >= PI) {
            1
        } else {
            -1
        }
    }

    /// `DCM2_circular_pattern_node::pattern_sense_general(S)` (0x7a0d80) for the stack S of [`Self::mark_offsets`]
    /// with more than two nodes: the sense 1 or −1, or 0. O(k log k) for k nodes.
    ///
    /// 1. `D3U_heapsort` with `sort_stack_order_fn` (0x7c1180) orders the nodes of S (from its top) by their offsets
    ///    (+48), the largest first. The first node and each node with an offset less than the offset of the node
    ///    before it go onto a new stack T: T from its top has the offsets in increasing sequence, each one time.
    /// 2. With two nodes or less on T, the sense is 0.
    /// 3. With three nodes, N1, N2, N3 are T[0], T[1], T[2]. Else j is the index from 3 whose step T[j] − T[j−1] is
    ///    the last step less than the smallest step before it (the first compare is with T[2] − T[0]), and N1, N2, N3
    ///    are T[j − 2], T[j − 1], T[j].
    /// 4. The vectors r1, r2, r3 of [`Self::sense_vectors`]. L > |ri| gives 0. If |p1 − p2| and |p1 − p3| are both
    ///    less than L, or |unit(r1) − unit(r2)| and |unit(r1) − unit(r3)| are both less than A, the sense is 0.
    /// 5. t2 = `atan2(r1 × r2, r1 · r2)` and t3 = `atan2(r1 × r3, r1 · r3)`, each in [0, 2π). The sense is 1 if
    ///    t3 > t2, else −1.
    fn pattern_sense_general(&self, g: Id<GNode>, stack: &[Id<GNode>]) -> i32 {
        let number = |x: Id<GNode>| self.g_nodes[x].number;
        let mut sorted: Vec<Id<GNode>> = stack.iter().rev().copied().collect();
        d3u::sort::heapsort(&mut sorted, |a, b| match number(*a).cmp(&number(*b)) {
            std::cmp::Ordering::Less => 1,
            std::cmp::Ordering::Equal => 0,
            std::cmp::Ordering::Greater => -1,
        });
        // The pushes of the new stack: the first node, then each node with a smaller offset than the node before.
        let mut pushes = vec![sorted[0]];
        for pair in sorted.windows(2) {
            if number(pair[0]) > number(pair[1]) {
                pushes.push(pair[1]);
            }
        }
        let t: Vec<Id<GNode>> = pushes.into_iter().rev().collect();
        let n = t.len();
        if n <= 2 {
            return 0;
        }
        let (mut best, mut step) = (2, number(t[2]).wrapping_sub(number(t[0])));
        for j in 3..n {
            let gap = number(t[j]).wrapping_sub(number(t[j - 1]));
            if step > gap {
                best = j;
                step = gap;
            }
        }
        let nodes = [t[best - 2], t[best - 1], t[best]];
        let (positions, radii) = self.sense_vectors(g, &nodes);
        let (linear, angular) = (self.globals.resolutions.linear, self.globals.resolutions.angular);
        if radii.iter().any(|r| linear > r.length()) {
            return 0;
        }
        let apart = |a: Vec2, b: Vec2, tolerance: f64| jbe(tolerance, (a - b).length());
        if !apart(positions[0], positions[1], linear) && !apart(positions[0], positions[2], linear) {
            return 0;
        }
        let units: Vec<Vec2> = radii.iter().map(|r| r.normalised()).collect();
        if !apart(units[0], units[1], angular) && !apart(units[0], units[2], angular) {
            return 0;
        }
        let angle = |r: Vec2| {
            let t = d3u::maths::atan2(radii[0].cross(r), radii[0].dot(r));
            if t < 0.0 { t + TWO_PI } else { t }
        };
        if angle(radii[2]) > angle(radii[1]) { 1 } else { -1 }
    }

    /// `DCM2_circular_pattern_node::pattern_sense_closed_circular()` (0x7a1850) of the closed circular pattern `g`
    /// with the count n (+540): the sense 1 or −1, or 0. O(b) in the bonds.
    ///
    /// The geometry +432 becomes n (a double), s is the sense of the pattern (slot 96), and the step is 2π / n. For
    /// each active bond (+16) with a d node of the type 42 whose star gact (slot 282) is a line, with the PATTERNED
    /// dimension data D of the star (slot 300) and its root r of chirality 1, four values come from
    /// `determine_value_from_bond`, each as |v − step| moved into [−π, π] with one step of 2π:
    ///
    /// 1. e0 with `init_sense(−1, false)`, and e1 with `init_sense(1, false)`.
    /// 2. e2 and e3 the same, with the root `circular_pattern_flipped_root(r)` (the table {0, 2, 1, 4, 3} at
    ///    0xba24c0) on D (`set_root(.., g2 globals byte +138, 1)`) for the read, and the root r again after it.
    ///
    /// After each read, `init_sense(s, false)`. With A the angular resolution, a = min(e0, e2) and b = min(e1, e3)
    /// (`fmin`): b − A > a counts for c4, else a − A > b counts for c5. A > a counts for c1, and A > b for c2. The
    /// sense is −1 if c1 > c2, 1 if c1 < c2, else −1 if c4 > c5, 1 if c4 < c5, else 0.
    ///
    /// # Panics
    ///
    /// For a pattern star d node with no PATTERNED d node.
    fn pattern_sense_closed_circular(&mut self, g: Id<GNode>) -> i32 {
        /// `circular_pattern_flipped_root(int)::root_data` (0xba24c0)
        const FLIPPED_ROOT: [i32; 5] = [0, 2, 1, 4, 3];
        let count = self.g_nodes[g].pattern.as_ref().map_or(0, |node| node.int_540);
        let n = f64::from(count);
        self.circular_data_mut(g).qword_432 = n.to_bits();
        let step = TWO_PI / n;
        let sense = self.circular_sense(g);
        let tolerance = self.globals.resolutions.angular;
        let apply = self.globals.root_writes;
        let (mut c1, mut c2, mut c4, mut c5) = (0, 0, 0, 0);
        // The value of the last read: `determine_value_from_bond` writes it only on some paths.
        let mut value = 0.0;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D
                || self.geometry(self.star_orig_gact(d)).kind != GeometryKind::LINE
            {
                continue;
            }
            let origin = self
                .pattern_star_origin(d)
                .expect("pattern_sense_closed_circular (0x7a1850): a pattern star has its PATTERNED d node");
            let root = self.d_nodes[origin].data.root(1);
            let mut errors = [0.0; 4];
            for (k, error) in errors.iter_mut().enumerate() {
                let flipped = k >= 2;
                self.init_sense(g, if k % 2 == 0 { -1 } else { 1 }, false);
                if flipped {
                    let index = usize::try_from(root).expect("a root of a PATTERNED d node is 0 thru 4");
                    self.d_nodes[origin].data.set_root(FLIPPED_ROOT[index], apply, 1);
                }
                self.determine_value_from_bond(d, g, &mut value);
                let mut e = value - step;
                if e >= -PI {
                    if e > PI {
                        e -= TWO_PI;
                    }
                } else {
                    e += TWO_PI;
                }
                *error = e.abs();
                if flipped {
                    self.d_nodes[origin].data.set_root(root, apply, 1);
                }
                self.init_sense(g, sense, false);
            }
            let b = errors[1].min(errors[3]);
            let a = errors[0].min(errors[2]);
            if jbe(b - tolerance, a) {
                c5 += i32::from(a - tolerance > b);
            } else {
                c4 += 1;
            }
            c1 += i32::from(tolerance > a);
            c2 += i32::from(tolerance > b);
        }
        match c1.cmp(&c2) {
            std::cmp::Ordering::Greater => -1,
            std::cmp::Ordering::Less => 1,
            std::cmp::Ordering::Equal => match c4.cmp(&c5) {
                std::cmp::Ordering::Greater => -1,
                std::cmp::Ordering::Less => 1,
                std::cmp::Ordering::Equal => 0,
            },
        }
    }

    /// `DCM2_g_node_list::reset_int()` (0x725570): the integer +48 ([`GNode::number`]) of each node of the list
    /// becomes 0. No node of the port has a member list. O(n).
    pub(crate) fn reset_int(&mut self, list: Id<crate::model::list::NodeList<GNode>>) {
        for x in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.g_nodes[x].number = 0;
        }
    }

    /// `DCM2_circular_pattern_node::mark_offsets(g, stack, flag, shared, offset, active)` (0x7a0a60). O(n + b) in the
    /// nodes that the pattern stars connect.
    ///
    /// For a node `x` with no flag: `set_flag_on_identicals` flags it, the stack gets it, and its integer +48 becomes
    /// the offset, reduced into [−n, n] for +540 = n not 0. Then each bond of the type 42 of
    /// [`Self::collect_pattern_bonds`], from the last to the first (the order of `DCM2_shared_h_node_stack::examine`),
    /// whose pattern node (slot 290) is `g` gives the same function on the star partner with the offset plus the
    /// multiplier (slot 293) from `x` to the partner.
    ///
    /// The recursion budget of the system (+2672, 80 for each level) is not ported: a pattern has few levels.
    fn mark_offsets(
        &mut self,
        g: Id<GNode>,
        x: Id<GNode>,
        stack: &mut Vec<Id<GNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        offset: i32,
        active: bool,
    ) {
        if flagged.contains(&x) {
            return;
        }
        self.flag_active_identicals(x, flagged);
        stack.push(x);
        let n = self.g_nodes[g].pattern.as_ref().map_or(0, |node| node.int_540);
        let mut reduced = offset;
        if n != 0 {
            if n < offset {
                loop {
                    reduced -= n;
                    if n >= reduced {
                        break;
                    }
                }
            }
            while reduced < -n {
                reduced += n;
            }
        }
        self.g_nodes[x].number = reduced;
        for h in self.collect_pattern_bonds(x, active).into_iter().rev() {
            let d = self.bonds[h].d_node;
            let Some(origin) = self.pattern_star_origin(d) else {
                continue;
            };
            if self.patterned_d(origin).map(|data| data.pattern) != Some(g) {
                continue;
            }
            let star = self.pattern_star_of_d(d).expect("a pattern d node has its star");
            let mine = self.bonds[h].g_node;
            let partner = self
                .star_partner_of(star, mine)
                .unwrap_or_else(|| panic!("mark_offsets (0x7a0a60) of a bond with no star partner: {h:?}"));
            let m = self.signed_pattern_multiplier(origin, mine, partner);
            self.mark_offsets(g, partner, stack, flagged, offset.wrapping_add(m), active);
        }
    }

    /// `collect_pattern_bonds(x, shared, active)` (0x79f420) with `collect_pattern_bonds_f` (0x79f1e0): the bonds of
    /// the type 42 of `x` and of each node that an identity d node (bit 0 of d +296) connects, in the order of the
    /// pushes. O(n + b) in the identicals.
    ///
    /// The bonds of a node are its active bonds (+16) with `active`, else all bonds. A bond of an identity d node
    /// gives the walk on its other node first. A bond of the type 42 is pushed if the identity class of the node is
    /// not more than 0, or if it differs from the class of the node at the other end of the bond.
    fn collect_pattern_bonds(&self, x: Id<GNode>, active: bool) -> Vec<Id<Bond>> {
        let mut out = Vec::new();
        let mut flagged = HashSet::new();
        self.collect_pattern_bonds_f(x, active, &mut flagged, &mut out);
        out
    }

    /// `collect_pattern_bonds_f` (0x79f1e0) for one node: refer to [`Self::collect_pattern_bonds`]. O(n + b).
    fn collect_pattern_bonds_f(
        &self,
        x: Id<GNode>,
        active: bool,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        if !flagged.insert(x) {
            return;
        }
        let bonds = if active {
            self.active_bonds(x)
        } else {
            nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds)
        };
        for h in bonds {
            let d = &self.d_nodes[self.bonds[h].d_node];
            if d.flags & 1 != 0 {
                self.collect_pattern_bonds_f(self.other_node(h), active, flagged, out);
                continue;
            }
            if d.kind != PATTERN_STAR_D {
                continue;
            }
            let class = self.g_nodes[x].identity_class;
            if class <= 0 || class != self.g_nodes[self.other_node(h)].identity_class {
                out.push(h);
            }
        }
    }

    /// `value_from_unit_multiplier(node)` (0x79fac0). The result is `true` if the value of the state changed. O(b)
    /// in the bonds, plus [`Self::test_unit`].
    ///
    /// Each bond (all bonds) with a d node of the type 42 goes on a stack. Then a d node whose two ends are lines is
    /// used only if no value was found before. The cached multiplier (slot 23, +144) must be −1 or 1. Then
    /// `determine_value_from_bond` writes the value. With values: [`Self::test_unit`] decides if the value (or, for two
    /// lines, the value or the value − π) moves the state with `then_offset_1`.
    ///
    /// An end (`gact_node`, then `goth_node`) that is a point, a circle, or a fixed radius circle, and that is
    /// equivalent to the reference of the pattern (slot 369), skips the d node:
    /// `DCM2_g_node::geometrically_equivalent(end, 512, reference)` (slot 340, 0x27dc70) ([`Self::equivalent_position`]).
    ///
    /// Measured with `gdb` in `p4_circular_pattern`: the multiplier 2 gives `false`. The other branches are from
    /// reading only.
    pub(crate) fn value_from_unit_multiplier(&mut self, g: Id<GNode>) -> bool {
        let mut value = 0.0;
        let mut two_lines = false;
        let mut found = false;
        let mut stack = Vec::new();
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            stack.push(d);
            let star = self
                .pattern_star_of_d(d)
                .expect("a d node of the type 42 has a pattern star");
            let ends = [self.gact_node(star), self.goth_node(star)].map(|x| self.geometry(x).kind);
            let lines = ends == [GeometryKind::LINE; 2];
            if lines && found {
                continue;
            }
            let origin = self.pattern_star_origin(d).expect("a pattern star has its origin");
            let m = self.patterned_d(origin).map_or(0, |data| data.multiplier);
            if m != 1 && m != -1 {
                continue;
            }
            let reference = self.pattern_reference(g);
            let end_nodes = [self.gact_node(star), self.goth_node(star)];
            if end_nodes
                .into_iter()
                .any(|x| matches!(self.geometry(x).kind.0, 0 | 2 | 12) && self.equivalent_position(x, reference))
            {
                continue;
            }
            let ok = self.determine_value_from_bond(d, g, &mut value);
            if ok {
                two_lines = lines;
                found = true;
            }
        }
        if !found {
            return false;
        }
        if two_lines {
            let first = value;
            let (ok_1, all_1) = self.test_unit(first, &stack, g);
            let shifted = value - PI;
            let second = if 0.0 > shifted { shifted + TWO_PI } else { shifted };
            let (ok_2, _) = self.test_unit(second, &stack, g);
            let best = if ok_2 >= ok_1 { ok_2 } else { ok_1 };
            if best.wrapping_mul(2) <= all_1 {
                return false;
            }
            let target = if ok_2 <= ok_1 { first } else { second };
            let delta = target - self.pattern_value(g, true);
            self.then_offset_1(g, delta);
            return true;
        }
        let (ok, all) = self.test_unit(value, &stack, g);
        if ok.wrapping_mul(2) <= all {
            return false;
        }
        let delta = value - self.pattern_value(g, true);
        self.then_offset_1(g, delta);
        true
    }

    /// `test_unit(value, stack, node, &ok, &all)` (0x79ee30): the d nodes of the stack (from the newest) that agree
    /// with `value`. The result is (ok, all). O(k) in the stack. Reading only.
    ///
    /// Two points at a distance less than L from the centre of the reference are not counted. Each d node with a
    /// value w from `determine_value_from_bond` counts in `all`. With m the cached multiplier, it counts in `ok` if
    /// |sin(value·m − m·w)| < A and cos > 0 (`sincos`), or for two lines if |sin(value·m − m·w)| < A.
    fn test_unit(&self, value: f64, stack: &[Id<DNode>], g: Id<GNode>) -> (i32, i32) {
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let (mut ok, mut all) = (0, 0);
        for &d in stack.iter().rev() {
            let star = self
                .pattern_star_of_d(d)
                .expect("a d node of the type 42 has a pattern star");
            let (a, b) = (self.gact_node(star), self.goth_node(star));
            let kinds = (self.geometry(a).kind, self.geometry(b).kind);
            let lines = kinds.0 == GeometryKind::LINE && kinds.1 == GeometryKind::LINE;
            if kinds == (GeometryKind::POINT, GeometryKind::POINT) {
                let reference = self.g_nodes[g].pattern.as_ref().expect("a pattern node").reference;
                let c = self.bond_geometry(reference).value(&view);
                let near = |x: Id<GNode>| r.linear > (self.bond_geometry(x).value(&view) - c).length();
                if near(a) || near(b) {
                    continue;
                }
            }
            let mut w = 0.0;
            if !self.determine_value_from_bond(d, g, &mut w) {
                continue;
            }
            let origin = self.pattern_star_origin(d).expect("a pattern star has its origin");
            let m = f64::from(self.patterned_d(origin).map_or(0, |data| data.multiplier));
            all += 1;
            let angle = value * m - m * w;
            let agree = if lines {
                r.angular > d3u::maths::sin(angle).abs()
            } else {
                let (s, c) = d3u::maths::sincos(angle);
                r.angular > s.abs() && c > 0.0
            };
            ok += i32::from(agree);
        }
        (ok, all)
    }

    /// `lowest_residual_value(node)` (0x7a1cc0). O(k·b) in the values and the bonds.
    ///
    /// 1. The values of `determine_value_from_bond` of the bonds of the type 42 (all bonds), with |v| not less than
    ///    A, and 2π added to a negative value, with their d nodes.
    /// 2. The two arrays go by value: the inlined selection of the ten smallest values
    ///    ([`partial_sort_values`]).
    /// 3. For each of the first ten values: the value of the state becomes 0, then the value of the d node, and the
    ///    roots and the winding roots are set again. The sum of |w − v| over the values w of the other bonds and the
    ///    count of the differences less than L decide. A count more than 1 wins over a smaller count, and with the
    ///    same count the smaller value wins (`minsd`). With a count of 0 or 1, the smaller sum wins. A star whose
    ///    first end (slot 282) is a line or an ellipse gets a second try after the root of its PATTERNED dimension data
    ///    becomes `circular_pattern_flipped_root` of its root (chirality 1). The flipped root stays.
    /// 4. The best value moves the state with `then_offset_1`.
    ///
    /// Measured with `gdb` in `p4_circular_pattern`: one value, three calls of `cpattern_value_from_p`.
    pub(crate) fn lowest_residual_value(&mut self, g: Id<GNode>) {
        let r = self.globals.resolutions;
        let mut found = Vec::new();
        let mut v114 = 0.0;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == PATTERN_STAR_D
                && self.determine_value_from_bond(d, g, &mut v114)
                && jbe(r.angular, v114.abs())
            {
                found.push((if 0.0 > v114 { v114 + TWO_PI } else { v114 }, d));
            }
        }
        if found.is_empty() {
            return;
        }
        partial_sort_values(&mut found, MAX_TRIES);
        let mut best_count = 0;
        let mut best: Option<(Id<DNode>, f64)> = None;
        let mut best_sum = 1.0e30;
        for &(_, d) in found.iter().take(MAX_TRIES) {
            let star = self
                .pattern_star_of_d(d)
                .expect("a d node of the type 42 has a pattern star");
            let first = self.geometry(self.gact_node(star)).kind;
            // A line or an ellipse at the first end gets a second try with the flipped root of the PATTERNED dimension
            // data (slot 300), which stays after the try.
            let tries = if first == GeometryKind::LINE || first == GeometryKind::ELLIPSE {
                2
            } else {
                1
            };
            for attempt in 0..tries {
                if attempt == 1 {
                    /// `circular_pattern_flipped_root(int)::root_data` (0xba24c0)
                    const FLIPPED_ROOT: [i32; 5] = [0, 2, 1, 4, 3];
                    let origin = self
                        .pattern_star_origin(d)
                        .expect("lowest_residual_value (0x7a1cc0): a pattern star has its PATTERNED d node");
                    let root = self.d_nodes[origin].data.root(1);
                    let index = usize::try_from(root).expect("a root of a PATTERNED d node is 0 thru 4");
                    let apply = self.globals.root_writes;
                    self.d_nodes[origin].data.set_root(FLIPPED_ROOT[index], apply, 1);
                }
                let delta = 0.0 - self.pattern_value(g, true);
                self.then_offset_1(g, delta);
                let mut v113 = 0.0;
                if !self.determine_value_from_bond(d, g, &mut v113) || r.angular > v113.abs() {
                    continue;
                }
                if 0.0 > v113 {
                    v113 += TWO_PI;
                }
                let v106 = v113;
                let delta = v106 - self.pattern_value(g, true);
                self.then_offset_1(g, delta);
                self.set_pattern_star_roots(g);
                self.reset_winding_root_numbers(g);
                let (mut count, mut sum, mut any) = (0, 0.0, false);
                for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                    let d2 = self.bonds[h].d_node;
                    if self.d_nodes[d2].kind != PATTERN_STAR_D
                        || !self.determine_value_from_bond(d2, g, &mut v114)
                        || jb(v114.abs(), r.angular)
                    {
                        continue;
                    }
                    let w = if 0.0 > v114 { v114 + TWO_PI } else { v114 };
                    any = true;
                    let residual = (w - v113).abs();
                    sum += residual;
                    count += i32::from(r.linear > residual);
                }
                if !any {
                    continue;
                }
                if count <= 1 {
                    if best_count <= 1 && best_sum > sum {
                        best_sum = sum;
                        best = Some((d, v106));
                    }
                } else if best_count < count {
                    best_count = count;
                    best = Some((d, v106));
                } else if best_count == count {
                    let (best_d, best_value) = best.expect("a count more than 1 has a best value");
                    let d_new = if best_value > v106 { d } else { best_d };
                    best = Some((d_new, if v106 < best_value { v106 } else { best_value }));
                }
            }
        }
        if let Some((_, value)) = best {
            let delta = value - self.pattern_value(g, true);
            self.then_offset_1(g, delta);
        }
    }

    /// `determine_value_from_bond(d, pattern, &value)` (0x79e260) of the star d node `d` on the pattern node `g`, with
    /// the out argument of the original. The result is `true` for a value. O(1).
    ///
    /// The bond comes from the first star d node of the star with its first bond (refer to
    /// [`Self::pattern_value_from_bond`]). A linear pattern gives [`super::lpattern_value`]. A circular pattern gives
    /// [`Self::cpattern_value`] with `pattern_sense() < 0`.
    pub(crate) fn determine_value_from_bond(&self, d: Id<DNode>, g: Id<GNode>, value: &mut f64) -> bool {
        let star = self
            .pattern_star_of_d(d)
            .unwrap_or_else(|| panic!("determine_value_from_bond (0x79e260) of the d node {d:?} with no pattern star"));
        let first = self.star_d_nodes(star)[0];
        let (b, _) = self.load_into_bond(self.d_nodes[first].bonds[0], false);
        if self.geometry(g).kind == GeometryKind::LINEAR_PATTERN {
            return super::lpattern_value(&b).is_some_and(|v| {
                *value = v;
                true
            });
        }
        let origin = self.pattern_star_origin(d).expect("a pattern star has its origin");
        let winding = self.patterned_d(origin).map_or(0, |data| data.winding_root);
        let flip = self.circular_sense(g) < 0;
        self.cpattern_value(&b, g, winding, flip, value)
    }

    /// `DCM2_g_node::geometrically_equivalent(a, 512, b)` (0x27dc70) of two nodes with a position: the component 512
    /// goes to `DCM2_geometry::equivalent` (0x5cab40), which gives L > |p − q| for the positions p and q of the two
    /// geometries (slot 169, `value(true)`) and the linear resolution L. O(1).
    fn equivalent_position(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let (p, q) = (self.bond_geometry(a).value(&view), self.bond_geometry(b).value(&view));
        self.globals.resolutions.linear > (p - q).length()
    }

    /// `DCM2_cpattern_value(bond, &value, flip)` (0x7b6890) for a bond whose third geometry is the circular pattern
    /// node `g`. The result is `true` for a value. O(1).
    ///
    /// m is the multiplier of the bond (slot 22). m = 0 gives `false`. With the alias +144 of the bond: 0 gives
    /// [`cpattern_value_from_p`] with `gm_value`, `gm_value_f`, the centre (slot 95), −m, and the winding root (slot
    /// 24). If it gives no value, `value` becomes `pattern_value(true)` and the result is `false`. The alias 3 tries
    /// `cpattern_value_from_p` with the centre component (+121) first. The alias 1, and the angle component (+122) of
    /// the alias 3 after it, give [`cpattern_value_from_dir`] with the root of the bond: root 1 of the dimension data,
    /// or the local root (+56) with no data, and 1 for a root 0.
    fn cpattern_value(&self, b: &BondData, g: Id<GNode>, winding: i32, flip: bool, value: &mut f64) -> bool {
        let m = b.pattern_multiplier;
        if m == 0 {
            return false;
        }
        let r = self.globals.resolutions;
        let args = CircularValueArgs {
            linear: r.linear,
            relative: r.relative,
            sense: self.circular_sense(g),
            divisor: m.wrapping_neg(),
            winding,
            flip,
        };
        let centre = self.pattern_centre(g);
        let root = match b.kept_root() {
            0 => 1,
            root => root,
        };
        let view = b.globals.view;
        let from_dir = |value: &mut f64| {
            *value = cpattern_value_from_dir(b.moving().direction(&view), b.fixed().direction(&view), root, &args);
            true
        };
        match b.moving_alias.0 {
            1 => from_dir(value),
            3 => {
                if b.distance_part
                    && let Some(v) = cpattern_value_from_p(b.gm_value(), b.gm_value_f(), centre, &args)
                {
                    *value = v;
                    return true;
                }
                b.angle_part && from_dir(value)
            }
            0 => {
                if let Some(v) = cpattern_value_from_p(b.gm_value(), b.gm_value_f(), centre, &args) {
                    *value = v;
                    true
                } else {
                    *value = self.pattern_value(g, true);
                    false
                }
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{
        CircularValueArgs, TWO_PI, cpattern_angle_from_dir, cpattern_angle_from_p, cpattern_value_from_p,
        map_into_range,
    };
    use crate::model::arena::Id;
    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// `cpattern_angle_from_dir` (0x7b5040) of `calculate_and_set_winding_root` (0x7a26d0), measured with `gdb` in the
    /// `matrix` session of the seed 1962: the root 0 negates the direction of the line with no cache (the callback
    /// (0.866775111074011, −0.4986992147804486), normalised), and the second line has the cached direction
    /// (0xbfebb67ae8584caf, 0xbfdffffffffffff0). The angle is 0x3ff0bb2bebf9611a in the two calls.
    #[test]
    fn the_angle_of_two_directions_agrees_with_the_original() {
        let d1 = Vec2::new(0.866775111074011, -0.4986992147804486).normalised();
        let d2 = Vec2::new(
            f64::from_bits(0xbfeb_b67a_e858_4caf),
            f64::from_bits(0xbfdf_ffff_ffff_fff0),
        )
        .normalised();
        let a = cpattern_angle_from_dir(d1, d2, 0, 1.0e-10);
        assert_eq!(a.to_bits(), 0x3ff0_bb2b_ebf9_611a);
        // The root 1 (and 3) keeps the first direction: the angle differs by π.
        let b = cpattern_angle_from_dir(d1, d2, 3, 1.0e-10);
        assert!((map_into_range(b - a, 0.0, TWO_PI) - std::f64::consts::PI).abs() < 1.0e-12);
        // Two equal directions give 0.
        assert_eq!(cpattern_angle_from_dir(d2, d2, 1, 1.0e-10), 0.0);
    }

    /// `cpattern_angle_from_p` (0x7b53d0): the quarter turn from (1, 0) to (0, 1) around the origin, the turn of a
    /// negative difference into [0, 2π), and a point at the centre.
    #[test]
    fn the_angle_of_two_points_around_a_centre() {
        let c = Vec2::ZERO;
        let quarter = cpattern_angle_from_p(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), c, 1.0e-8, 1.0e-10);
        assert_eq!(quarter, Some(std::f64::consts::FRAC_PI_2));
        let back =
            cpattern_angle_from_p(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0), c, 1.0e-8, 1.0e-10).expect("an angle");
        assert!((back - 3.0 * std::f64::consts::FRAC_PI_2).abs() < 1.0e-15);
        assert_eq!(cpattern_angle_from_p(c, Vec2::new(1.0, 0.0), c, 1.0e-8, 1.0e-10), None);
    }

    /// The model of `p4_circular_pattern` with the point 3 at `p3` and the multiplier `m`: the fixed centre 1 at the
    /// origin, the point 2 at (2, 0), the circular pattern 10 of the point 1, and the PATTERNED dimension 20, prepared
    /// for the resolve. With `step`, the step r node 21 (π/4). The state is 1, and the identity classes are written.
    /// Return the system, the g nodes (1, 2, 3, pattern), and the d node.
    fn model(p3: [f64; 2], m: i32, step: bool) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point(p3));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app
            .dimensions
            .insert(21, (DType::PatternValue, std::f64::consts::FRAC_PI_4));
        s.app.multipliers.insert(20, m);
        let mut g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        g.push(pattern);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        if step {
            s.add_r(AppPtr::from_addr(21), pattern).expect("the step");
        }
        let main = s.main;
        s.initialise_g_node(main, pattern);
        s.prepare_patterned_for_resolve(d, true);
        s.prune_identity(main);
        s.globals.apply_state = ApplyState(1);
        (s, g, d)
    }

    #[test]
    fn the_partial_sort_puts_the_smallest_values_first() {
        let mut ran = d3u::random::Ran::new(7);
        for n in 0..40_usize {
            for keep in [1, 3, 10, 40] {
                let values: Vec<(f64, usize)> = (0..n).map(|k| (ran.next_f64(), k)).collect();
                let mut sorted = values.clone();
                super::partial_sort_values(&mut sorted, keep);
                let mut all = values.clone();
                all.sort_by(|x, y| x.0.total_cmp(&y.0));
                let m = keep.min(n);
                // The selection is an nth element: the first m entries are the m smallest, in no defined sequence.
                let mut first = sorted[..m].to_vec();
                first.sort_by(|x, y| x.0.total_cmp(&y.0));
                assert_eq!(first, all[..m], "n {n}, keep {keep}");
                let mut rest: Vec<usize> = sorted.iter().map(|x| x.1).collect();
                rest.sort_unstable();
                assert_eq!(rest, (0..n).collect::<Vec<_>>());
            }
        }
    }

    #[test]
    fn the_start_value_with_a_step_is_the_measured_value_of_the_first_solve() {
        let (mut s, g, _) = model([0.25, 1.75], 2, true);
        let r = s
            .free_pattern_step(g[3])
            .expect("the step r node is not a system r node");
        assert!(!s.r_node_system(r));
        assert_eq!(
            s.r_solved_value(r),
            std::f64::consts::FRAC_PI_4,
            "the type 27 keeps its sign"
        );
        assert!(!s.value_from_unit_multiplier(g[3]), "the multiplier 2, measured");
        let main = s.main;
        s.initialise_after_constraints(main);
        let data = s.geometry(g[3]).pattern.expect("the pattern data");
        assert_eq!(data.value.to_bits(), 0x3fe6_dcc5_7bb5_65fd, "measured");
        assert_eq!(data.qword_432, 0x4021_96c0_fedb_2387, "2 pi / v, measured");
        assert_eq!((data.int_424, data.word_428), (1, 1), "init_sense(1, false), measured");
        assert_eq!(
            s.pattern_value(g[3], true).to_bits(),
            data.value.to_bits(),
            "no offset after the reset"
        );
    }

    #[test]
    fn the_start_value_without_a_step_comes_from_the_points_and_gives_no_sense() {
        let (mut s, g, _) = model([1.1102230246251565e-16, 2.0], 2, false);
        assert_ne!(s.g_nodes[g[3]].identity_class, 0, "the class enables determine_sense");
        let main = s.main;
        s.initialise_after_constraints(main);
        let data = s.geometry(g[3]).pattern.expect("the pattern data");
        assert_eq!(data.value.to_bits(), 0x3fe9_21fb_5444_2d18, "pi/4, measured");
        assert_eq!(data.qword_432, 0x4020_0000_0000_0000, "8.0, measured");
        assert_eq!(data.word_428, 0, "no init_sense, measured");
        assert!(g.iter().all(|&x| s.g_nodes[x].number == 0), "reset_int");
    }

    #[test]
    fn mark_offsets_gives_each_point_its_offset_through_the_pattern_star() {
        let (mut s, g, d) = model([0.0, 2.0], 2, false);
        let star = s.d_nodes[d].star.expect("the pattern star");
        assert_eq!(s.gact_node(star), g[1]);
        let mut stack = Vec::new();
        let mut flagged = HashSet::new();
        s.mark_offsets(g[3], g[1], &mut stack, &mut flagged, 0, true);
        assert_eq!(stack, [g[1], g[2]], "the points 2 and 3, measured");
        assert_eq!(
            (s.g_nodes[g[1]].number, s.g_nodes[g[2]].number),
            (0, 2),
            "the offsets 0 and 2, measured"
        );
        s.patterned.get_mut(&d).expect("the PATTERNED data").winding_root = 3;
        s.reset_winding_root_numbers(g[3]);
        assert_eq!(s.patterned_d(d).map(|data| data.winding_root), Some(0));
    }

    #[test]
    fn test_unit_counts_the_values_that_agree_with_the_multiplier() {
        let (s, g, d) = model([0.0, 2.0], 2, false);
        let star = s.d_nodes[d].star.expect("the pattern star");
        let stack = [s.star_d_nodes(star)[0]];
        let quarter = std::f64::consts::FRAC_PI_4;
        assert_eq!(s.test_unit(quarter, &stack, g[3]), (1, 1), "sin 0 and cos 1");
        let turned = quarter + std::f64::consts::FRAC_PI_2;
        assert_eq!(s.test_unit(turned, &stack, g[3]), (0, 1), "a negative cosine");
        let (s, g, d) = model([0.0, 0.0], 2, false);
        let star = s.d_nodes[d].star.expect("the pattern star");
        let stack = [s.star_d_nodes(star)[0]];
        assert_eq!(s.test_unit(quarter, &stack, g[3]), (0, 0), "a point at the centre");
    }

    #[test]
    fn init_sense_keeps_the_negative_byte_only_with_keep() {
        let (mut s, g, _) = model([0.0, 2.0], 2, false);
        s.init_sense(g[3], -1, false);
        assert_eq!(s.geometry(g[3]).pattern.map(|data| data.word_428), Some(0x101));
        assert!(s.sense_determined_negative(g[3]));
        s.init_sense(g[3], 1, true);
        assert_eq!(s.circular_sense(g[3]), 1);
        assert!(s.sense_determined_negative(g[3]), "keep does not write +429");
    }

    #[test]
    fn a_unit_multiplier_skips_an_end_at_the_reference() {
        // The end 3 is at the position of the reference 1, thus `geometrically_equivalent(end, 512, reference)`
        // skips the only d node, and no value changes.
        let (mut s, g, _) = model([0.0, 0.0], 1, false);
        let before = s.pattern_value(g[3], true);
        assert!(!s.value_from_unit_multiplier(g[3]));
        assert_eq!(s.pattern_value(g[3], true).to_bits(), before.to_bits());
        // The ends 2 and 3 away from the reference give a value from the bond.
        let (mut s, g, _) = model([0.0, 2.0], 1, false);
        assert!(s.value_from_unit_multiplier(g[3]));
    }

    #[test]
    #[should_panic(expected = "check_for_bad_user_value (0x79e5e0) of a value of the application")]
    fn a_value_of_the_application_stops_the_check_of_the_value() {
        let (mut s, g, _) = model([0.0, 2.0], 2, false);
        s.geometry_mut(g[3])
            .pattern
            .as_mut()
            .expect("the pattern data")
            .app_supplies = true;
        s.circular_check_for_bad_user_value(g[3]);
    }

    /// The arguments of the first solve of `p4_circular_pattern`, measured with `gdb`.
    fn args() -> CircularValueArgs {
        CircularValueArgs {
            linear: 1.0e-8,
            relative: 10.0 * f64::EPSILON,
            sense: 1,
            divisor: 2,
            winding: 0,
            flip: false,
        }
    }

    #[test]
    fn the_map_into_a_range_moves_by_multiples_of_its_width() {
        assert_eq!(map_into_range(7.0, 0.0, TWO_PI), 7.0 - TWO_PI);
        assert_eq!(map_into_range(-1.0, 0.0, TWO_PI), -1.0 + TWO_PI);
        assert_eq!(map_into_range(1.0, TWO_PI, 0.0), 1.0, "the bounds change places");
        assert_eq!(map_into_range(3.0, 2.0, 2.0), 3.0, "an empty range gives x");
        assert_eq!(
            map_into_range(TWO_PI, 0.0, TWO_PI),
            0.0,
            "the upper bound is not in the range"
        );
    }

    #[test]
    fn the_step_from_two_points_is_the_measured_value_of_the_two_solves() {
        let c = Vec2::new(0.0, 0.0);
        let m = Vec2::new(2.0, 0.0);
        let first = cpattern_value_from_p(m, Vec2::new(0.25, 1.75), c, &args());
        assert_eq!(first.map(f64::to_bits), Some(0x3fe6_dcc5_7bb5_65fd));
        let second = cpattern_value_from_p(m, Vec2::new(1.1102230246251565e-16, 2.0), c, &args());
        assert_eq!(second.map(f64::to_bits), Some(0x3fe9_21fb_5444_2d18), "pi/4");
    }

    #[test]
    fn a_point_at_the_centre_gives_no_step_and_the_flip_turns_the_other_way() {
        let c = Vec2::new(0.0, 0.0);
        assert_eq!(cpattern_value_from_p(c, Vec2::new(1.0, 0.0), c, &args()), None);
        let flip = CircularValueArgs { flip: true, ..args() };
        let v = cpattern_value_from_p(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), c, &flip).expect("a value");
        assert_eq!(v, (3.0 * std::f64::consts::FRAC_PI_2) / 2.0);
        let negative = CircularValueArgs { sense: -1, ..args() };
        let v = cpattern_value_from_p(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), c, &negative).expect("a value");
        assert_eq!(v, map_into_range(-(std::f64::consts::FRAC_PI_2 / 2.0), 0.0, TWO_PI));
    }
}
