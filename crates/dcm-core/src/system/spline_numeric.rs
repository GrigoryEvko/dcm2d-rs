//! The parameter scale of a spline record of a numeric subdiagram: `DCM2_subdiagram::set_parameter_scale(g, ng,
//! flag)` (0xaad050), which the case 5 of `init_numeric_g` (0xab7f00) calls (task B.3).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::branch::jbe;
use crate::construct::spline_root::PN_DEFAULT;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::prepare::{Box2, maxsd, minsd};

/// The type bits of `DCM2_d_node::help_point_available(h)` (0x407650) that give `false` at once.
const NO_HELP_POINT_BITS: u32 = 0x0A70_3800;

/// The factor of the size S in the test of the box of the help points: the double at 0xba0be0.
const BOX_FACTOR: f64 = 0.05;

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::set_parameter_scale(g, ng, flag)` (0xaad050) for the spline `g`: the parameter scale (+48 of
    /// the numeric geometry). `flagged` holds the d nodes of the v records of the subdiagram (the flag of
    /// `init_numerics`, 0xacc330), and `size` is S (+240). O(b p²) for b bonds and the degree p.
    ///
    /// Slot 66 (`DCM2_spline::parametric_limits`, 0x5dbfe0) gives the limits [lo, hi] and the result "limited". For a
    /// limited spline, the loop goes on the bonds of `g` (`stack_all_bonds`), or of its parent (slot 48) for a split
    /// child. The parent also gives the geometry of the points. A bond whose d node has the flag and a
    /// help point at the end of the bond (`DCM2_d_node::help_point_available(h)`, 0x407650) gives its help parameter t
    /// (`enquire_help_parameter`, then slot 227 `snapped_parameter`, which gives t for a spline):
    ///
    /// 1. The clamped value v is lo if lo > t (`comisd` with `ja`), else `minsd(hi, t)`.
    /// 2. The first v is the minimum and the maximum. A next v that is less than the minimum is the new minimum, else
    ///    the maximum becomes `maxsd(v, max)`.
    /// 3. The point of slot 61 at v (`true`, the side 2) goes into a box.
    ///
    /// With two values or more and a box with a maximum side more than 0.05 S (`jbe`), the range of the parameters
    /// gets a margin of max − min: hi becomes max + (max − min) if hi is more than that, and lo becomes min − (max −
    /// min) if that is more than lo. The result is S·10 if hi − lo is not more than E (manager globals +104, `jbe`,
    /// thus also for a NaN), else S/(hi − lo).
    ///
    /// A spline with no limits (a periodic spline) has no loop: hi is the period (slot 71, hi − lo) plus lo.
    ///
    /// # Panics
    ///
    /// For the panics of the evaluator: task B.3.
    ///
    /// A parametric curve of the application (the type 4, `DCM2_parametric`) takes the same steps with its limits (slot
    /// 66, [`crate::system::parametric::ParametricGeometry::limits`]), the snapped parameter of its discontinuity map
    /// (slot 227), and its evaluator (slot 61, the point only). With no limits, hi is the period (slot 71) plus lo.
    #[must_use]
    pub fn spline_parameter_scale(&self, g: Id<GNode>, flagged: &[Id<DNode>], size: f64) -> f64 {
        let parametric = self.geometry(g).kind == crate::model::kinds::GeometryKind::PARAMETRIC;
        let limits = if parametric {
            self.parametric_curve(g).limits()
        } else {
            self.spline(g).limits
        };
        if !limits.limited {
            // Slot 568 (`parametric_period`) plus the second output of slot 66. The period of a spline is +432
            // (`DCM2_spline::parametric_period`, 0x32ebd0): hi − lo of `update_dcm_spline_geometry` (0x5db6f0).
            let period = if parametric {
                self.parametric_curve(g).period
            } else {
                limits.hi - limits.lo
            };
            let range = (period + limits.lo) - limits.lo;
            return if jbe(range, self.globals.resolutions.relative) {
                size * 10.0
            } else {
                size / range
            };
        }
        // Slot 48 (`parent`): the loop reads the bonds and the geometry of the parent of a split child.
        let base = self.split_parent(g).unwrap_or(g);
        // With the byte +376 of the subdiagram (`use_t_nodes` of the partition of its members), the bonds come from
        // `store_all_bonds(stack, null)` (0x5ecab0) in place of `stack_all_bonds` (0x5e8490). The walk reads the stack
        // from the top: the bond list from the head for `stack_all_bonds`, and the reverse of the pushes of
        // `store_all_bonds`, whose bonds can be on the identical nodes of the curve.
        let bonds: Vec<_> = if self.use_t_nodes(self.partition_of(base)) {
            let mut stack = Vec::new();
            self.store_all_bonds_of_node(base, None, &mut stack);
            stack.into_iter().rev().collect()
        } else {
            nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[base].bonds)
        };
        let (mut lo, mut hi) = (limits.lo, limits.hi);
        let geometry = self.bond_geometry(base);
        let view = self.bond_globals().view;
        let evaluate = |t: f64| {
            if parametric {
                let wanted = crate::construct::parametric::POINT_ONLY;
                geometry
                    .parametric_app_evaluator(&view, t, true, PN_DEFAULT, wanted)
                    .point
            } else {
                geometry.spline_evaluator(&view, t, true, PN_DEFAULT).point
            }
        };
        let snapped = |t: f64| {
            if parametric {
                self.parametric_curve(base).discontinuities.snapped_parameter(t)
            } else {
                t
            }
        };
        let mut count = 0;
        let (mut min, mut max) = (0.0, 0.0);
        let mut bounds = Box2::UNSET;
        for h in bonds {
            let d = self.bonds[h].d_node;
            if !flagged.contains(&d) || !self.d_help_point_available(d, h) {
                continue;
            }
            // `DCM2_d_node::enquire_help_parameter(d, h)`: the end of the bond `h`.
            let t = snapped(self.enquire_help_parameter(d, self.bonds[h].g_node));
            let v = if lo > t { lo } else { minsd(hi, t) };
            count += 1;
            if count == 1 {
                (min, max) = (v, v);
            } else if min > v {
                min = v;
            } else {
                max = maxsd(v, max);
            }
            bounds.add(evaluate(v));
        }
        if count > 1 && bounds.max_side() > BOX_FACTOR * size {
            let spread = max - min;
            let (upper, lower) = (max + spread, min - spread);
            if hi > upper {
                hi = upper;
            }
            if lower > lo {
                lo = lower;
            }
        }
        let range = hi - lo;
        if jbe(range, self.globals.resolutions.relative) {
            size * 10.0
        } else {
            size / range
        }
    }

    /// `DCM2_g_node::active_dependees()` (0x795e50): for the types 4 to 6 (`type − 4 ≤ 2`, unsigned), `true` if an
    /// active bond of `g` (the first +16 bonds of the list +168) belongs to a d node of the type 15 (OFFSET) or 24
    /// (DEPENDENCE) whose first bond (+120) is on `g`. Each other type gives `false`. O(b) for b bonds.
    #[must_use]
    pub fn active_dependees(&self, g: Id<GNode>) -> bool {
        if !(4..=6).contains(&self.geometry(g).kind.0) {
            return false;
        }
        self.active_bonds(g).into_iter().any(|h| {
            let node = &self.d_nodes[self.bonds[h].d_node];
            matches!(node.kind.0, 15 | 24) && self.bonds[node.bonds[0]].g_node == g
        })
    }

    /// `DCM2_d_node::help_point_available(h)` (0x407650): `false` for a geometry of the bond `h` with a type bit of
    /// 0xA703800, else `true` if the end of `h` has a help object (end 0 for the bond +120). O(1).
    pub(crate) fn d_help_point_available(&self, d: Id<DNode>, h: Id<super::nodes::Bond>) -> bool {
        let g = self.bonds[h].g_node;
        if self.geometry(g).type_bit & NO_HELP_POINT_BITS != 0 {
            return false;
        }
        let node = &self.d_nodes[d];
        let end = usize::from(node.bonds[0] != h);
        node.data.help_points[end]
    }
}
