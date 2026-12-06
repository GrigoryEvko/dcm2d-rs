//! The dynamic root update of a d node (task G.7, parts d and e): `DCM2_dynamic_root_update` (0x439b20) for points,
//! lines, and circles, with `DCM2_d_node::compute_half_space` (0x40e970), `flip_line_roots` (0x4047e0),
//! `flip_circle_root` (0x402100), and the swapped centres (`DCM2_centres_have_swapped`, 0x43a820).
//!
//! The test `dynamic_root` of `dcm-oracle` compares the update of the two libraries on the d nodes of five circle
//! scenarios, with a matrix of circle roots, dimension roots, and flags.
//!
//! The callers in the port:
//!
//! - `DCM2_dynamic_root_update_non_regenerated` (0x43a6f0) on the d lists: `jiggle_nodes` (0x64cda0) in the
//!   pre-jiggle mode, and `reset_for_compute` (0x638420) outside the states 12 and 13.
//! - `DCM2_g_node::dynamic_root_update` (slot 80, 0x5f6330) after each successful node compute.
//! - The rigid sets with the dimension flag 0x1000 (0x2fa020 and 0x2fad50), and `reset_chirality` (0x405e60).
//!
//! The gates of the branches that the port does not have:
//!
//! - The blend flags of a d node (+300): only the profile code writes them, and `DCM2_directed_d_node::construct`
//!   (0x413c20) and `construct_fixed_al_tan` (0x45fe70) copy them. The port has none of these, thus the word is 0,
//!   and the code goes to 0x439f60.
//! - With the blend flags 0, `replaced_by` (0x4082c0) does not run. An end with bit 2 of geometry +376
//!   (`DCM2_geometry::inverted`, 0x6637f0, [`super::nodes::Geometry::inversion_376`]) goes to the branch with
//!   `min_dist_bond` and `inverted_through_infinity` (`System::inverted_root_update`).
//! - The auto-dimension list (partition +2912): it holds the candidate of the auto-dimension
//!   (`DCM2_autodim_applier::add_dimension`, 0x2a8870), a plain d node.

use dcm_frustum::app::Application;
use dcm_types::enums::HalfSpace;

use super::circle_root::write_unless_locked;
use super::compute::NOT_GEOMETRY_BITS;
use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::branch;
use crate::construct::bond::{BondData, BondGlobals, RADIUS_TYPE_BITS};
use crate::construct::geometry::BondGeometry;
use crate::construct::points_lines::{r_l_p, r_p_l};
use crate::measure::dimension_points::{dm_measurable_dimension, dm_measure_dimension};
use crate::measure::roots::{CircleRoot, pair_half_spaces};
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;

/// The dimension flags that `DCM2_dynamic_root_update` clears: 0x10000 ([`flags::NEGATE_POINT_DISTANCE`]), 0x20000,
/// and 0x40000 (the circle root flips of g1 and g2).
const CLEARED_FLAGS: u32 = 0x7_0000;
/// The dimension flag of a root flip with the two geometries (0x2000).
const FLIP_BOTH: u32 = 0x2000;
/// The dimension flag of a circle root flip at g1 (0x4000).
const FLIP_FIRST: u32 = 0x4000;
/// The dimension flag of a circle root flip at g2 (0x8000).
const FLIP_SECOND: u32 = 0x8000;
/// The d node type `DIRECTED_DISTANCE`.
const DIRECTED_DISTANCE: i32 = 43;

/// Return the raw value of a half space: 0 `NOT_SPECIFIED`, 1 `LEFT`, 2 `RIGHT`.
fn raw(h: HalfSpace) -> i32 {
    match h {
        HalfSpace::Left => 1,
        HalfSpace::Right => 2,
        _ => 0,
    }
}

/// Return `true` for a circle or a fixed-radius circle (the types 2 and 12).
fn is_circle(kind: GeometryKind) -> bool {
    kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE
}

/// Return the flip of one end of `compute_half_space` (0x40e970 to 0x40eb2e): `stored` is the half space of the
/// dimension data, and `computed` the half space of the roots. O(1).
///
/// The result is `(differ, same)`. It is `(false, true)` if one of the two values is 0. Else, with the flag
/// [`flags::NOT_NEGATIVE`], `differ` is `computed != stored`. Without the flag, `differ` is `computed == stored`.
fn end_flip(stored: i32, computed: i32, not_negative: bool) -> (bool, bool) {
    if stored == 0 || computed == 0 {
        (false, true)
    } else if not_negative {
        (computed != stored, computed == stored)
    } else {
        (computed == stored, computed != stored)
    }
}

/// The state of the output arms of `compute_half_space` (0x40e970): the three outputs, and the two values that the
/// fixed pair reads (`v23` and `v25` of the decompiled text, d1 and d2 at the start).
struct HalfSpaceArms {
    /// The three outputs: the flag 0x2000, the flip at g1, and the flip at g2
    out: [bool; 3],
    /// The values of the fixed pair for the first and the second end
    fixed: [bool; 2],
}

impl HalfSpaceArms {
    /// `LABEL_30`: the flag 0x2000, and the two values of the fixed pair become `true`.
    fn both(&mut self) {
        self.out[0] = true;
        self.fixed = [true, true];
    }

    /// `LABEL_98` (the flip at g2) and `LABEL_99` (the flip at g1, `second` false): the output `1 + second`, and
    /// the fixed pair keeps only the other end.
    fn one(&mut self, second: bool) {
        self.out[1 + usize::from(second)] = true;
        self.fixed = [!second, second];
    }
}

/// Return the three outputs of `DCM2_d_node::compute_half_space` (0x40e970), after the call of
/// `DCM2_dm_half_spaces`. O(1).
///
/// `stored` is dd +92 and +96, and `computed` the outputs of `DCM2_dm_half_spaces`. The first output goes to the flag
/// 0x2000, the second to the flip at g1, and the third to the flip at g2. s1 and s2 tell if the stored values are not
/// 0, and (d1, x1) and (d2, x2) are the `(differ, same)` values of [`end_flip`]. The arms (0x40eb40 to 0x40ee6f):
///
/// | Types | Outputs |
/// |---|---|
/// | line, line | (false, s1 ? d1 : d2, s2 ? d2 : d1) |
/// | line, point, curve, or ellipse | (d1, false, false) |
/// | point, curve, or ellipse with a line | (d2, false, false) |
/// | point with a curve, an ellipse, or a circle | (d2, false, false) |
/// | curve or ellipse with a point, circle with a point | (d1, false, false) |
/// | curve, circle | (d1, false, s2 ? x2 ⊕ x1 : false) |
/// | circle, curve | (d2, s1 ? x2 ⊕ x1 : false, false) |
/// | circle, circle | (false, s1 ? d1 : d2, s2 ? d2 : d1), and (true, false, false) if the two flips are set |
/// | line, circle; circle, line; ellipse, circle; circle, ellipse | the decision lists of the code |
///
/// The other pairs give no output. With `fixed_pair` (the same offset base, 0x40eb85), the first output becomes the
/// OR of the two values of the fixed pair. They start as d1 and d2, and the arms with two outputs change them.
fn half_space_flips(
    stored: [i32; 2],
    computed: (HalfSpace, HalfSpace),
    not_negative: bool,
    kinds: (GeometryKind, GeometryKind),
    fixed_pair: bool,
) -> [bool; 3] {
    use crate::measure::roots::HalfSpaceClass as K;
    let (d1, x1) = end_flip(stored[0], raw(computed.0), not_negative);
    let (d2, x2) = end_flip(stored[1], raw(computed.1), not_negative);
    let (s1, s2) = (stored[0] != 0, stored[1] != 0);
    let mut a = HalfSpaceArms {
        out: [false; 3],
        fixed: [d1, d2],
    };
    match (K::of(kinds.0), K::of(kinds.1)) {
        (Some(K::Line), Some(K::Line)) => {
            a.out[1] = if s1 { d1 } else { d2 };
            a.out[2] = if s2 { d2 } else { d1 };
        }
        (Some(K::Line), Some(K::Point | K::Curve | K::Ellipse))
        | (Some(K::Curve | K::Ellipse | K::Circle), Some(K::Point)) => a.out[0] = d1,
        (Some(K::Point), Some(K::Line | K::Curve | K::Ellipse | K::Circle))
        | (Some(K::Curve | K::Ellipse), Some(K::Line)) => a.out[0] = d2,
        (Some(K::Line), Some(K::Circle)) => {
            // 0x40ec5a: the line first.
            if (!s1 && d2) || (d1 && !s2) {
                a.both();
            } else if d1 && x2 {
                a.out = [true, false, true];
                a.fixed = [true, false];
            } else if !x1 {
                if d2 && d1 {
                    a.both();
                }
            } else if d2 {
                a.one(true);
            }
        }
        (Some(K::Circle), Some(K::Line)) => {
            if (!s1 && d2) || (d1 && !s2) {
                a.both();
            } else if d2 && x1 {
                a.out = [true, true, false];
                a.fixed = [false, true];
            } else if x2 && d1 {
                a.one(false);
            } else if d2 && d1 {
                a.both();
            }
        }
        (Some(K::Curve), Some(K::Circle)) => {
            a.out[0] = d1;
            a.out[2] = s2 && (x2 ^ x1);
        }
        (Some(K::Circle), Some(K::Curve)) => {
            a.out[0] = d2;
            a.out[1] = s1 && (x2 ^ x1);
        }
        (Some(K::Circle), Some(K::Circle)) => {
            a.out[1] = if s1 { d1 } else { d2 };
            a.out[2] = if s2 { d2 } else { d1 };
            if a.out[1] && a.out[2] {
                a.out = [true, false, false];
            }
        }
        (Some(K::Ellipse), Some(K::Circle)) => {
            if !s1 || !s2 {
                a.out[0] = !x2 || !x1;
            } else if !x1 && !x2 {
                a.both();
            } else if d2 && x1 {
                a.one(true);
            } else if d1 && x2 {
                a.out = [true, false, true];
                a.fixed = [true, false];
            }
        }
        (Some(K::Circle), Some(K::Ellipse)) => {
            if !s1 || !s2 {
                a.out[0] = !x2 || !x1;
            } else if !x1 && !x2 {
                a.both();
            } else if d1 && x2 {
                a.one(false);
            } else if d2 && x1 {
                a.out = [true, true, false];
                a.fixed = [false, true];
            }
        }
        _ => {}
    }
    if fixed_pair {
        a.out[0] = a.fixed[0] | a.fixed[1];
    }
    a.out
}

/// Return the line root after a flip of its alignment, or `None` if `flip_line_roots` (0x4047e0) does not change it.
/// O(1).
///
/// With a = (r − 1) & 2 and b = r − a, the code continues only if b is 1 or 2. The new root is a − b + 3. Thus 1 and 2
/// exchange, and 3 and 4 exchange.
fn flipped_line_root(root: i32) -> Option<i32> {
    let a = root.wrapping_sub(1) & 2;
    let b = root.wrapping_sub(a);
    (b.wrapping_sub(1) as u32 <= 1).then(|| a.wrapping_sub(b).wrapping_add(3))
}

/// `DCM2_gm_has_two_sides(g)` (0x5c83c0): for the types 0 to 6, every type except the point. For the types 7 and
/// more, only 18 to 21. O(1).
fn has_two_sides(kind: GeometryKind) -> bool {
    let t = kind.0 as u32;
    if t > 6 { t.wrapping_sub(18) <= 3 } else { t != 0 }
}

/// Return `true` if `DCM2_centres_have_swapped(g1, g2, dd, root)` (0x43a820) gets to its call of
/// `DCM2_dimension_root_changed` (0x38d540). Else the function returns `false` before that call. O(1).
///
/// The dimension type must be 0 or 7. Then one end must be a circle, and the other end must have two sides
/// ([`has_two_sides`]): first g1 as the circle, then g2.
fn centres_reach_root_changed(dimension_kind: i32, t1: GeometryKind, t2: GeometryKind) -> bool {
    if dimension_kind != 0 && dimension_kind != 7 {
        return false;
    }
    circle_with_two_sides(t1, t2)
}

/// The pair test of `DCM2_centres_have_swapped` (0x43a820) and `DCM2_adjust_roots_for_swapped_centres` (0x43a8e0):
/// g1 is a circle and g2 has two sides, or g2 is a circle and g1 has two sides. O(1).
fn circle_with_two_sides(t1: GeometryKind, t2: GeometryKind) -> bool {
    (is_circle(t1) && has_two_sides(t2)) || (is_circle(t2) && has_two_sides(t1))
}

/// The root function that `DCM2_dimension_root_changed` (0x38d540) calls for a pair of types.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ChangedRoot {
    /// `DCM2_r_pa_pa` (0x7914b0)
    CurveCurve,
    /// `DCM2_r_pa_p` (0x789d00)
    CurvePoint,
    /// `DCM2_r_pa_l` (0x78b080)
    CurveLine,
    /// `DCM2_r_p_pa` (0x7892f0)
    PointCurve,
    /// `DCM2_r_p_l` (0xb220a0)
    PointLine,
    /// `DCM2_r_l_pa` (0x78a6e0)
    LineCurve,
    /// `DCM2_r_l_p` (0xb230b0)
    LinePoint,
}

/// Return the root function of `DCM2_dimension_root_changed` (0x38d540, 0x38d5db to 0x38d805) for the types of g1
/// and g2, or `None` for no call. O(1).
///
/// A point and a circle (the mask 0x1005: 0, 2, and 12) have the class "p". The class "pa" of g1 is the mask
/// 0x340078 (3 to 6, 18, 20, and 21). The class "pa" of g2 is the mask 0x340070 (without the ellipse 3), but after a
/// "p" end it is 3 to 6, 18, 20, and 21. Each compare is unsigned, thus a negative type gives `None`.
fn changed_root_function(t1: GeometryKind, t2: GeometryKind) -> Option<ChangedRoot> {
    use ChangedRoot as R;
    let (t1, t2) = (t1.0 as u32, t2.0 as u32);
    let in_mask = |t: u32, mask: u32| t <= 21 && (mask >> t) & 1 != 0;
    if in_mask(t1, 0x34_0078) {
        if in_mask(t2, 0x34_0070) {
            Some(R::CurveCurve)
        } else if in_mask(t2, 0x1005) {
            Some(R::CurvePoint)
        } else {
            (t2 == 1).then_some(R::CurveLine)
        }
    } else if in_mask(t1, 0x1005) {
        match t2 {
            1 => Some(R::PointLine),
            3..=6 | 18 | 20 | 21 => Some(R::PointCurve),
            _ => None,
        }
    } else if t1 == 1 {
        if in_mask(t2, 0x34_0070) {
            Some(R::LineCurve)
        } else {
            in_mask(t2, 0x1005).then_some(R::LinePoint)
        }
    } else {
        None
    }
}

/// `DCM2_dimension_root_changed(g1, g2, dd, chirality)` (0x38d540): return `true` if the root of the present
/// configuration is not `dd.root(chirality)`. O(1).
///
/// 1. The dimension type 6 gives `false`.
/// 2. For a tangent (7) with a circle end (g1 if it is a circle, else g2) and `L > |r|`: if
///    [`dm_measurable_dimension`] is true for the type 7 and `L > |m|` with m = [`dm_measure_dimension`], the result
///    is `false`. Each compare is `comisd` with `jbe`, thus a NaN continues to step 3.
/// 3. A bond `DCM2_bond_data(g1, g2, dd +32, 0.0)` (0x2bb7c0) gets a copy of the dimension data. The end at dd +32
///    is the first end, and the root argument is 0.
/// 4. The root function of `changed_root_function` writes the measured root into the copy. `DCM2_r_p_l` can also
///    set its flag, and then the result is `false`.
/// 5. The result is `dd.root(chirality) ≠ root(1)` of the copy.
///
/// The original changes the dimension data itself, and `DCM2_preserve_base_root_information` (0x2b6f20 and
/// 0x2b6fd0) writes back the two roots and the flags 0x10, 0x10000, 0x20000, and 0x40000. The root functions change
/// only these values, and the restore obeys the same lock and byte +138 as the writes. Thus the copy gives the same
/// result. `DCM2_parametric_disable_cache` (`disable_parametric_cache`) turns the evaluation cache of a parametric
/// curve of the application off around the root function, and has no effect for the other types. A point and a curve
/// take `DCM2_r_p_pa` or `DCM2_r_pa_p` ([`crate::construct::ellipse::r_p_pa`] and
/// [`crate::construct::ellipse::r_pa_p`]).
///
/// # Panics
///
/// For the panics of [`dm_measurable_dimension`] and [`dm_measure_dimension`] in step 2, and for a root function
/// of a curve with a curve or a line (task B.3). `DCM2_r_p_l` and `DCM2_r_l_p` also stop when the centre of the circle is nearer than A
/// to the line (`|c| < A`): that branch reads the dimension point of a dimension end (task G.7).
#[must_use]
pub fn dimension_root_changed(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    chirality: i32,
    globals: BondGlobals,
) -> bool {
    let kind = data.kind.0;
    if kind == 6 {
        return false;
    }
    if kind == 7 && (g1.type_bit() | g2.type_bit()) & RADIUS_TYPE_BITS != 0 {
        let circle = if g1.type_bit() & RADIUS_TYPE_BITS != 0 { g1 } else { g2 };
        if !branch::jbe(globals.linear, circle.radius(&globals.view).abs())
            && dm_measurable_dimension(g1, g2, 7)
            && !branch::jbe(globals.linear, dm_measure_dimension(g1, g2, 7, &globals).abs())
        {
            return false;
        }
    }
    let stored = data.root(chirality);
    let disabled = [g1, g2].map(disable_parametric_cache);
    let mut bond = BondData::with_root(Some(*g1), Some(*g2), Some(*data), true, 0, 0.0, globals);
    let mut flag = false;
    match changed_root_function(g1.kind, g2.kind) {
        Some(ChangedRoot::PointLine) => {
            r_p_l(&mut bond, Some(&mut flag));
        }
        Some(ChangedRoot::LinePoint) => {
            r_l_p(&mut bond);
        }
        Some(ChangedRoot::PointCurve) => {
            let _ = crate::construct::ellipse::r_p_pa(&mut bond);
        }
        Some(ChangedRoot::CurvePoint) => {
            let _ = crate::construct::ellipse::r_pa_p(&mut bond);
        }
        Some(curve) => panic!("{curve:?} of DCM2_dimension_root_changed (0x38d540) comes with task B.3"),
        None => {}
    }
    for (g, was_disabled) in [g1, g2].into_iter().zip(disabled) {
        if was_disabled && let Some(curve) = g.parametric {
            curve.curve.cache.borrow_mut().set_enabled(true);
        }
    }
    if flag {
        return false;
    }
    stored != bond.kept_root()
}

/// `DCM2_parametric_disable_cache(g)` (0x7730b0): slot 177 of `g` gives the geometry, and a parametric curve of the
/// application (the type 4) whose evaluation cache is on (slot 193, `param_cache_cacheing_enabled`, 0x76d370) turns
/// the cache off (slot 197, 0x76de40, which also resets it). The result is `true` if the cache was turned off: the
/// destructor (0x773100) then turns it on again (slot 198, 0x76de20), with no other change. O(1).
fn disable_parametric_cache(g: &BondGeometry) -> bool {
    let Some(curve) = g.parametric.filter(|_| g.kind == GeometryKind::PARAMETRIC) else {
        return false;
    };
    let mut cache = curve.curve.cache.borrow_mut();
    if !cache.enabled {
        return false;
    }
    cache.set_enabled(false);
    true
}

/// `DCM2_dimension_data::root_changed_due_to_loop_parametric_edge_reversal()` (dd slot 30, 0x81fd80): the XOR of
/// the answers of the two dimension ends (0x80d990). An end without a help parameter (+24), or with a geometry that
/// is not a PGM loop parametric, gives `false`. The port has no help parameter, thus the result is `false`.
pub(crate) const LOOP_PARAMETRIC_REVERSAL: bool = false;

/// `DCM2_centres_have_swapped(g1, g2, dd, root)` (0x43a820). O(1) plus [`dimension_root_changed`].
///
/// The result is `false` unless `centres_reach_root_changed` is true. Then it is
/// `dimension_root_changed(g1, g2, dd, 1)` and not dd slot 30 (`LOOP_PARAMETRIC_REVERSAL`). The root argument is
/// not read.
#[must_use]
pub fn centres_have_swapped(g1: &BondGeometry, g2: &BondGeometry, data: &DimensionData, globals: BondGlobals) -> bool {
    centres_reach_root_changed(data.kind.0, g1.kind, g2.kind)
        && dimension_root_changed(g1, g2, data, 1, globals)
        && !LOOP_PARAMETRIC_REVERSAL
}

/// `DCM2_adjust_roots_for_swapped_centres(g1, g2, dd, root, bool)` (0x43a8e0): return the circle root after a swap of
/// the centres. O(1).
///
/// A minimum-distance root does not change, and the pair must pass `circle_with_two_sides`. Then, for the
/// dimension types 0 and 7, a root with the side 1 or 3 ([`CircleRoot::side`], `& ~2 == 1`) and with no ambiguity
/// of component 2 becomes `flip(root, 3)`. At the same time, the root 1 of the dimension data becomes 3 − root 1
/// with `apply` (the byte g2 globals +138). The original does not read the last argument.
pub fn adjust_roots_for_swapped_centres(
    t1: GeometryKind,
    t2: GeometryKind,
    data: &mut DimensionData,
    root: CircleRoot,
    apply: bool,
) -> CircleRoot {
    if root.is_minimum_distance() || !circle_with_two_sides(t1, t2) {
        return root;
    }
    let kind = data.kind.0;
    let side = root.side(is_circle(t1), is_circle(t2));
    if (kind == 7 || kind == 0) && side & !2 == 1 && !root.is_ambiguous(2) {
        let flipped = root.flip(3);
        data.set_root(3i32.wrapping_sub(data.root(1)), apply, 1);
        return flipped;
    }
    root
}

impl<F: Application> System<F> {
    /// Return the g nodes of the two ends of a d node: the g node of bond +120 and of its pair (+64).
    fn ends(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        (self.bonds[h1].g_node, self.bonds[h2].g_node)
    }

    /// `DCM2_dynamic_root_update(d)` (0x439b20) for points and lines. O(1) plus the flips.
    ///
    /// It does nothing if one geometry has a type bit of 0xA703800. Else, in this sequence:
    ///
    /// 1. `set_circle_root(circle_root(0), byte, 1)` and `set_root(root(0), byte, 1)`: the copy of the roots 0 to the
    ///    roots 1. The byte is g2 globals +138 ([`super::Globals::root_writes`]), and the root lock applies.
    /// 2. The flags 0x70000 go. The old flags 0x1000, 0x2000, 0x4000, 0x8000, and 0x200000 stay set, and the steps
    ///    that follow read their old values.
    /// 3. For the types 0 and 43, unless `circle_root(1)` has the bits 0x60 and the ends are not concentric:
    ///    [`Self::compute_half_space`]. For the type 0 and two lines, [`Self::flip_line_roots`] gets the second and
    ///    the third output. Else the outputs go into the flags 0x2000, 0x4000, and 0x8000 of step 2.
    /// 4. The gates of the module doc send the code to 0x439ce6: 0x4000 flips the circle root at g1, and 0x8000 at g2
    ///    ([`Self::flip_circle_root`]).
    /// 5. 0x2000 toggles the dimension flag 0x10000. With a circle end, the circle root flips its three signs, and
    ///    then the sign of an end that is not a circle. Else, unless the two ends are points
    ///    (`DCM2_dm_factorisable_chirality`, 0x38d890), the root 1 becomes 3 − root 1.
    /// 6. `DCM2_centres_have_swapped` (0x43a820) and `DCM2_adjust_roots_for_swapped_centres` (0x43a8e0): refer to
    ///    `Self::swap_centres`.
    /// 7. The old flag 0x1000 makes the root 1 3 − root 1.
    ///
    /// # Panics
    ///
    /// The dimension data of steps 1, 2, and 7 is the data of slot 170 (0x439b3a, [`Self::compute_dimension_data`]):
    /// for a renormalised d node, the data of the active member of its ring, after the root write of the slot. The
    /// other steps read slot 40, the own data of `d` (the `+140h` calls of the helpers 0x40e970, 0x4047e0, and
    /// 0x402100).
    ///
    /// # Panics
    ///
    /// For the panics of [`dimension_root_changed`], for the old
    /// flag 0x200000 (a PGM loop parametric, which the port does not have), and for the panics of
    /// [`Self::compute_dimension_data`].
    pub fn d_dynamic_root_update(&mut self, d: Id<DNode>) {
        let owner = self.compute_dimension_data(d);
        let (g1, g2) = self.ends(d);
        let (geometry1, geometry2) = (self.geometry(g1), self.geometry(g2));
        if (geometry1.type_bit | geometry2.type_bit) & NOT_GEOMETRY_BITS != 0 {
            return;
        }
        let (t1, t2) = (geometry1.kind, geometry2.kind);
        let inverted = (geometry1.inverted(), geometry2.inverted());
        let apply = self.globals.root_writes;
        let node = &mut self.d_nodes[d];
        let locked = node.data.root_locked();
        let circle0 = node.circle_roots[0];
        if apply {
            write_unless_locked(locked, &mut node.circle_roots[1], circle0);
        }
        let data = &mut self.d_nodes[owner].data;
        let root0 = data.root(0);
        data.set_root(root0, apply, 1);
        let old = data.flags;
        data.flags = old & !CLEARED_FLAGS;
        let mut flip_both = old & FLIP_BOTH != 0;
        let mut flip_first = old & FLIP_FIRST != 0;
        let mut flip_second = old & FLIP_SECOND != 0;
        let node = &self.d_nodes[d];
        let kind = node.kind.0;
        let half_space_type = kind == DIRECTED_DISTANCE || kind == 0;
        if half_space_type && (node.circle_roots[1] & 0x60 != 0x60 || self.concentric(g1, g2)) {
            let [first, second, third] = self.compute_half_space(d);
            // `DCM2_v_node::a_dimension` (0xb86360) is true for the type 0 (0x439ede to 0x43a2df).
            if kind == 0 && t1 == GeometryKind::LINE && t2 == GeometryKind::LINE {
                self.flip_line_roots(d, second, third);
            } else {
                flip_first |= second;
                flip_both |= first;
                flip_second |= third;
            }
        }
        // The blend flags are 0, thus 0x439ca0 goes to 0x439f60. There an inverted end (0x439c66 and 0x439c70) goes to
        // 0x439f71 (`LABEL_40` of the decompiled text).
        if inverted.0 || inverted.1 {
            self.inverted_root_update(d, (g1, g2), circle0, inverted);
        }
        if flip_first {
            self.flip_circle_root(d, Some(g1));
        }
        if flip_second {
            self.flip_circle_root(d, Some(g2));
        }
        if flip_both {
            self.d_nodes[d].data.flags ^= flags::NEGATE_POINT_DISTANCE;
            // 0x439d9c to 0x439dba, 0x43a1f0, and 0x43a290: each arm with a circle flips the three signs (a null g
            // node), then the sign of the end that is not a circle.
            match (is_circle(t1), is_circle(t2)) {
                (true, true) => self.flip_circle_root(d, None),
                (true, false) => {
                    self.flip_circle_root(d, None);
                    self.flip_circle_root(d, Some(g2));
                }
                (false, true) => {
                    self.flip_circle_root(d, None);
                    self.flip_circle_root(d, Some(g1));
                }
                (false, false) => {
                    if t1 != GeometryKind::POINT || t2 != GeometryKind::POINT {
                        let data = &mut self.d_nodes[d].data;
                        data.set_root(3i32.wrapping_sub(data.root(1)), apply, 1);
                    }
                }
            }
        }
        self.swap_centres(d, (g1, g2));
        if old & flags::RADIUS_INVERTS_ALIGNMENT != 0 {
            let data = &mut self.d_nodes[owner].data;
            data.set_root(3i32.wrapping_sub(data.root(1)), apply, 1);
        }
        assert!(
            old & flags::PGM_LOOP == 0,
            "find_current_loop_parametric_root (0x81fd30) of a PGM loop is not in the slice"
        );
    }

    /// The branch of `DCM2_dynamic_root_update` (0x439b20) for an inverted end, with the blend flags 0 (0x439f60 thru
    /// 0x43a0da, `LABEL_39` thru `LABEL_43` of the decompiled text). `circle0` is `circle_root(0)` at the start of the
    /// update, and `inverted` gives `DCM2_geometry::inverted` (0x6637f0) of g1 and of g2. O(1).
    ///
    /// 1. For the types 0, 6, and 7 (`LABEL_70`, 0x43a238): if the d node is a minimum-distance bond
    ///    (`DCM2_d_node::min_dist_bond`, 0x4077a0: `circle_root(1)` with bit 6 clear), `circle_root(1)` becomes
    ///    `circle0`, with the three signs of `circle0` in the form with the bit 0x40 if `circle0` is a
    ///    minimum-distance root (`DCM2_dm_build_circle_root(1, …)`). The write has the root lock and the byte g2
    ///    globals +138.
    /// 2. An inverted g1 and a d node that is not a minimum-distance bond: slot 186 (`flip_circle_root(g1)`). Then, if
    ///    g1 is inverted through infinity (bit 3 of +376), the bond of g2 is active, g2 has no two sides
    ///    (`DCM2_gm_has_two_sides`, 0x5c83c0), and g2 has one active bond: `set_circle_root(int)` (0x405c60, the root
    ///    lock only) with `DCM2_dm_flip_circle_root(circle_root(1), 3)`.
    /// 3. The same for an inverted g2, with g1 and g2 in the opposite roles.
    ///
    /// The flags of the half spaces and of the swapped centres follow in the caller (0x439ce6).
    fn inverted_root_update(
        &mut self,
        d: Id<DNode>,
        (g1, g2): (Id<GNode>, Id<GNode>),
        circle0: i32,
        inverted: (bool, bool),
    ) {
        let min_dist_bond = |s: &Self| CircleRoot(s.d_nodes[d].circle_roots[1]).is_minimum_distance();
        if matches!(self.d_nodes[d].kind.0, 0 | 6 | 7) && min_dist_bond(self) {
            let root = CircleRoot(circle0);
            let root = if root.is_minimum_distance() {
                let [s1, s2, s3] = root.signs();
                CircleRoot::build(true, s1, s2, s3)
            } else {
                root
            };
            if self.globals.root_writes {
                let node = &mut self.d_nodes[d];
                write_unless_locked(node.data.root_locked(), &mut node.circle_roots[1], root.0);
            }
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        for (on, end, other, other_bond) in [(inverted.0, g1, g2, h2), (inverted.1, g2, g1, h1)] {
            if !on || min_dist_bond(self) {
                continue;
            }
            self.flip_circle_root(d, Some(end));
            let single = !self.bonds[other_bond].passive
                && !has_two_sides(self.geometry(other).kind)
                && self.g_nodes[other].bond_counts.0[0] == 1;
            if self.geometry(end).inverted_through_infinity() && single {
                let node = &mut self.d_nodes[d];
                let root = CircleRoot(node.circle_roots[1]).flip(3).0;
                write_unless_locked(node.data.root_locked(), &mut node.circle_roots[1], root);
            }
        }
    }

    /// The step of the rigid sets after `compute(T)` (0x2fa020 and 0x2fad50, `and dh, 0EFh`): if the dimension flag
    /// 0x1000 is set, it goes, then [`Self::d_dynamic_root_update`] runs. Thus the update does not flip the root 1 for
    /// that flag. O(1) plus the update.
    pub(crate) fn root_update_after_flag_0x1000(&mut self, d: Id<DNode>) {
        let data = &mut self.d_nodes[d].data;
        if data.flags & flags::RADIUS_INVERTS_ALIGNMENT != 0 {
            data.flags &= !flags::RADIUS_INVERTS_ALIGNMENT;
            self.d_dynamic_root_update(d);
        }
    }

    /// `DCM2_g_node::concentric(other)` (0x48d0f0): the concentric class (+152) is not 0 and is the same. O(1).
    pub(crate) fn concentric(&self, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        let class = self.g_nodes[g1].classes[1];
        class != 0 && self.g_nodes[g2].classes[1] == class
    }

    /// Return the three outputs of `DCM2_d_node::compute_half_space(&a, &b, &c)` (0x40e970). O(1).
    ///
    /// The outputs stay `false` if dd +92 and +96 are 0, or if `DCM2_dm_half_spaces` (0x2b61f0) gives `false`. That
    /// function gets dd `root(0)`, `circle_root(0)`, the two types, and `fixed_pair`. `fixed_pair` compares the offset
    /// bases of the two ends (`DCM2_g_node_data::offset_base`, the node data +8). The node data of a plain node holds
    /// its own node, thus `fixed_pair` is `g1 == g2`. Then `half_space_flips` gives the outputs.
    #[must_use]
    pub fn compute_half_space(&self, d: Id<DNode>) -> [bool; 3] {
        let node = &self.d_nodes[d];
        let stored = node.data.half_spaces;
        if stored[0] | stored[1] == 0 {
            return [false; 3];
        }
        let (g1, g2) = self.ends(d);
        let kinds = (self.geometry(g1).kind, self.geometry(g2).kind);
        let fixed_pair = g1 == g2;
        let Some(computed) = pair_half_spaces(
            node.data.root(0),
            node.circle_roots[0],
            kinds.0,
            kinds.1,
            (true, true),
            fixed_pair,
        ) else {
            return [false; 3];
        };
        let not_negative = node.data.flags & flags::NOT_NEGATIVE != 0;
        half_space_flips(stored, computed, not_negative, kinds, fixed_pair)
    }

    /// `DCM2_d_node::flip_line_roots(a, b)` (slot 187, 0x4047e0). O(1).
    ///
    /// It acts only if `circle_root(1)` is a line root 1 to 4, dd `root(0)` is 1 or 2, and `a` or `b` is set. The byte
    /// g2 globals +138 permits each write:
    ///
    /// - `b` only: the two circle roots get the flipped line root (`flipped_line_root`). The root lock applies to
    ///   +244.
    /// - `a` only: the same write, then dd `set_root(3 − root(0), byte, 0)`.
    /// - `a` and `b`: only dd `set_root(3 − root(0), byte, 0)`.
    pub fn flip_line_roots(&mut self, d: Id<DNode>, a: bool, b: bool) {
        let apply = self.globals.root_writes;
        let node = &mut self.d_nodes[d];
        let Some(flipped) = flipped_line_root(node.circle_roots[1]) else {
            return;
        };
        let root0 = node.data.root(0);
        if root0.wrapping_sub(1) as u32 > 1 || (!a && !b) {
            return;
        }
        if apply && !(a && b) {
            node.circle_roots[0] = flipped;
            write_unless_locked(node.data.root_locked(), &mut node.circle_roots[1], flipped);
        }
        if a {
            node.data.set_root(3i32.wrapping_sub(root0), apply, 0);
        }
    }

    /// The swapped centres step of `DCM2_dynamic_root_update` (0x439e10 to 0x439e3f, and 0x43a190). O(1).
    ///
    /// If [`centres_have_swapped`] gives `true` for the geometries of the ends, the dimension data, and
    /// `circle_root(1)`, then [`adjust_roots_for_swapped_centres`] gets `circle_root(1)`. A different result goes to
    /// `set_circle_root(root, byte, 1)` (0x405b40): with the byte g2 globals +138, +244 gets it with the lock rule.
    fn swap_centres(&mut self, d: Id<DNode>, (g1, g2): (Id<GNode>, Id<GNode>)) {
        let globals = self.bond_globals();
        let (geometry1, geometry2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        if !centres_have_swapped(&geometry1, &geometry2, &self.d_nodes[d].data, globals) {
            return;
        }
        let (kind1, kind2) = (geometry1.kind, geometry2.kind);
        let apply = self.globals.root_writes;
        let node = &mut self.d_nodes[d];
        let root = CircleRoot(node.circle_roots[1]);
        let adjusted = adjust_roots_for_swapped_centres(kind1, kind2, &mut node.data, root, apply);
        if apply && adjusted != root {
            write_unless_locked(node.data.root_locked(), &mut node.circle_roots[1], adjusted.0);
        }
    }

    /// `DCM2_d_node::flip_circle_root(g)` (slot 186, 0x402100). O(1).
    ///
    /// For the g node of the first end, the dimension flag 0x20000 toggles and k is 1. For the g node of the second
    /// end, 0x40000 toggles and k is 2. Else k is 0. Then `circle_root(1)` becomes `DCM2_dm_flip_circle_root(root, k)`
    /// ([`CircleRoot::flip`]), with the root lock.
    ///
    /// `None` is the null g node of the arms with a circle of `DCM2_dynamic_root_update`. The original also compares
    /// `g` with d node +256 and +264. The constructors (0x405390 and 0x405980) write the g nodes of the two ends there,
    /// and only `replace_ref` (0x403150) changes them. Thus they are not null, and a null g node gives k = 0. The port
    /// does not keep +256 and +264: refer to `reference_ends`.
    pub fn flip_circle_root(&mut self, d: Id<DNode>, g: Option<Id<GNode>>) {
        let [g1, g2] = self.reference_ends(d);
        let node = &mut self.d_nodes[d];
        let k = if g == Some(g1) {
            node.data.flags ^= 0x2_0000;
            1
        } else if g == Some(g2) {
            node.data.flags ^= 0x4_0000;
            2
        } else {
            0
        };
        let root = CircleRoot(node.circle_roots[1]).flip(k).0;
        write_unless_locked(node.data.root_locked(), &mut node.circle_roots[1], root);
    }

    /// `DCM2_d_node::update_roots_from_half_space()` (slot 317, 0x3fe890): [`Self::d_dynamic_root_update`] if dd +92
    /// or dd +96 is not 0. O(1) plus the update.
    pub fn update_roots_from_half_space(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].data.half_spaces;
        if h1 | h2 != 0 {
            self.d_dynamic_root_update(d);
        }
    }

    /// `DCM2_dynamic_root_update_non_regenerated(d)` (0x43a6f0): [`Self::d_dynamic_root_update`] if no end is a
    /// regenerated parametric ([`Self::a_regenerated_parametric`] with `false`, the first end, then the second end).
    /// O(b) in the bonds of the two ends, plus the update.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::a_regenerated_parametric`].
    pub fn dynamic_root_update_non_regenerated(&mut self, d: Id<DNode>) {
        let (g1, g2) = self.ends(d);
        if self.a_regenerated_parametric(g1, false) || self.a_regenerated_parametric(g2, false) {
            return;
        }
        self.d_dynamic_root_update(d);
    }

    /// `DCM2_d_node_list::apply(list, DCM2_dynamic_root_update_non_regenerated)` on the dimension list (+104), the
    /// system dimension list (+144), and the auto-dimension list (+2912), each from its head. O(n) d nodes.
    ///
    /// `jiggle_nodes` (0x64cda0) calls it in the pre-jiggle mode after the jiggle of the resolved and the unresolved
    /// list. Option 17703 = 0 (`FDCM_OPKEY_STATUSES_MODE`, partition +2786) selects that mode: the variant
    /// `g7_two_points_statuses_mode` gets to this function, and the variants with only option 10200 or only option
    /// 10440 do not. `reset_for_compute` (0x638420) also calls it outside the states 12 and 13. The auto-dimension
    /// list holds the candidate of the auto-dimension.
    pub fn dynamic_root_update_lists(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.dimensions, q.system_dimensions, q.auto_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.dynamic_root_update_non_regenerated(d);
            }
        }
    }

    /// `DCM2_g_node::dynamic_root_update()` (slot 80, 0x5f6330): for a geometry with no type bit of 0xA703800 and a
    /// root number of 0 or more, [`Self::d_dynamic_root_update`] on the d node of each bond of +168, from the head.
    /// `DCM2_h_node_list::apply` (0x72f9f0) includes the passive bonds. O(n) bonds.
    ///
    /// Slot 80 of a resolved set is [`Self::set_dynamic_root_update`] (0x9119f0).
    pub fn g_dynamic_root_update(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].set.is_some() {
            self.set_dynamic_root_update(g);
            return;
        }
        if self.g_nodes[g].equal_size.is_some() {
            self.equal_dist_dynamic_root_update(g);
            return;
        }
        let node = &self.g_nodes[g];
        if self.geometries[node.geometry].type_bit & NOT_GEOMETRY_BITS != 0 || node.root_number < 0 {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds) {
            let d = self.bonds[h].d_node;
            self.d_dynamic_root_update(d);
        }
    }
}

#[cfg(test)]
mod tests;
