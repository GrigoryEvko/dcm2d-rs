//! `DCM2_affine_search::possible(out)` (0x959530): the test of an affine search after the walk, with `common_line`
//! (0x9591f0) and `dimension_direction` (0x9593e0).
//!
//! # The key of the switch
//!
//! The records +88 thru +104 hold the n d nodes that are not angles (the count +128), and the records +112 and +120
//! hold the angles (the count +132). For each record i, `possible` writes the two ends g1 and g2 of the bond +120
//! (v103 and v105), the sum s of the aliases (slot 3 of the geometry: 0 for a point and a circle, 1 for a line) of
//! the two ends, and the line of the two ends (v107: g1 if g1 is a line, else g2). The key is the sum of:
//!
//! - 16 times the count of the angle records that are not null
//! - With no record: 32. With one record: s0 + 512 (no case). With two records: s0 + 4·s1.
//!
//! A key with no case gives −1. A key of a case that gives no −1 is the result, and `out` gets 0 (or 1 for the
//! cases 17 and 20 with a common line of the class of the line).
//!
//! # The views
//!
//! The function makes a `DCM2_temp_view_model_mode(0, true)`: with the reference 1, the constructor changes nothing,
//! thus the geometry reads use the present view.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::{COINCIDENT, Search, not_in_slice};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{DNode, GNode};

/// The constraint type PERPENDICULAR (5).
const PERPENDICULAR: i32 = 5;
/// The constraint type ANGLE (1).
const ANGLE: i32 = 1;

/// `D3U_vec2::operator/=(l)` (0xb5f150): the two components divided by `l` (`divpd`). O(1).
fn divided(v: Vec2, l: f64) -> Vec2 {
    Vec2::new(v.x / l, v.y / l)
}

/// The ends of the records of `possible`.
struct Records {
    /// The first ends g1 of the bond +120 of the two records (v103, v104)
    first: [Option<Id<GNode>>; 2],
    /// The second ends g2 (v105, v106)
    second: [Option<Id<GNode>>; 2],
    /// The line of each record (v107, v108): g1 if g1 is a line, else g2
    line: [Option<Id<GNode>>; 2],
    /// The ends of the first angle record (v12, v13)
    angle: [Option<Id<GNode>>; 2],
    /// The ends of the second angle record (v83, v84)
    other_angle: [Option<Id<GNode>>; 2],
}

impl<F: Application> System<F> {
    /// `DCM2_affine_search::possible(out)` (0x959530) after [`Search::affine_candidate`]: the result is not −1. O(b²)
    /// in the active bonds of the ends of the records and of their common lines.
    ///
    /// Measured in `c8_rectangle` (step 85): the affine search from a split child records two renormalised d nodes
    /// of the type 43 (the counts 2, 1, and 0), and `possible` gives −1.
    ///
    /// # Panics
    ///
    /// Where [`Self::affine_possible_key`] panics.
    pub(super) fn affine_possible(&self, search: &Search) -> bool {
        self.affine_possible_key(search).is_some()
    }

    /// The result of `possible` and the value of `out`, or `None` for −1. O(b²).
    ///
    /// 1. For each record that is not an angle: a d node that is not scalable (`DCM2_d_node::scalable`,
    ///    [`Self::d_scalable`]) or that has conflicting bonds (slot 249, [`Self::conflicting_bonds`]) gives −1.
    /// 2. The key (refer to the module documentation) selects the case.
    ///
    /// # Panics
    ///
    /// For an end of the case 2 or 8 that is not a point or a line, and where [`Self::d_scalable`] and [`Self::conflicting_bonds`] panic.
    pub(super) fn affine_possible_key(&self, search: &Search) -> Option<(i32, i32)> {
        let n = search.affine_counts[0];
        let mut r = Records {
            first: [None; 2],
            second: [None; 2],
            line: [None; 2],
            angle: [None; 2],
            other_angle: [None; 2],
        };
        let mut sums = [0; 2];
        for i in 0..usize::try_from(n).unwrap_or(0) {
            let d = search.affine_records[i].expect("a recorded d node of the affine search");
            let [g1, g2] = self.first_bond_ends(d);
            if let Some(slot) = r.first.get_mut(i) {
                *slot = Some(g1);
                r.second[i] = Some(g2);
            }
            if !self.d_scalable(d) || self.conflicting_bonds(d) {
                return None;
            }
            let alias = |g: Id<GNode>| self.geometry(g).kind.class_alias().0;
            if let Some(slot) = sums.get_mut(i) {
                *slot = alias(g1) + alias(g2);
            }
            if let Some(slot) = r.line.get_mut(i) {
                *slot = Some(if self.geometry(g1).kind == GeometryKind::LINE {
                    g1
                } else {
                    g2
                });
            }
        }
        let angles = usize::try_from(search.affine_counts[1]).unwrap_or(0);
        let records: Vec<Id<DNode>> = search.affine_angles.iter().take(angles).flatten().copied().collect();
        let ends = |d: Id<DNode>| self.first_bond_ends(d).map(Some);
        let [a0, a1] = [0, 1].map(|i| search.affine_angles.get(i).copied().flatten().filter(|_| i < angles));
        if let Some(a) = a0 {
            r.angle = ends(a);
        }
        if let Some(a) = a1 {
            r.other_angle = ends(a);
        }
        let base = match n {
            0 if records.is_empty() => return None,
            0 => 32,
            1 => sums[0] + 512,
            _ => sums[0] + 4 * sums[1],
        };
        let key = base + 16 * i32::try_from(records.len()).unwrap_or(0);
        self.affine_possible_case(key, search, &r).map(|out| (key, out))
    }

    /// The switch of `possible` on `key`: the value of `out` (0 or 1), or `None` for −1. O(b²).
    ///
    /// # Panics
    ///
    /// As [`Self::affine_possible_key`].
    fn affine_possible_case(&self, key: i32, search: &Search, r: &Records) -> Option<i32> {
        let g = |x: Option<Id<GNode>>| x.expect("an end of a record of possible");
        let par = |a: Option<Id<GNode>>, b: Option<Id<GNode>>| self.g_parallel(g(a), g(b));
        let perp = |a: Option<Id<GNode>>, b: Option<Id<GNode>>| self.g_perpendicular(g(a), g(b));
        let cl = |a: Option<Id<GNode>>, b: Option<Id<GNode>>| self.common_line(g(a), g(b));
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let fail = |test: bool| (!test).then_some(0);
        let [v103, v104] = r.first;
        let [v105, v106] = r.second;
        let [v107, v108] = r.line;
        let [v12, v13] = r.angle;
        let [v83, v84] = r.other_angle;
        match key {
            0 => self.affine_possible_label_55(r),
            1 | 4 => {
                let k = usize::from(key == 1);
                let line = cl(r.first[k], r.second[k]);
                if line.is_some_and(|l| self.g_perpendicular(l, g(r.line[usize::from(key != 1)]))) {
                    return None;
                }
                if self.resolve_singular_subsystems(self.partition_of(g(r.first[k]))) {
                    return Some(0);
                }
                self.affine_possible_case_1_4(r, k)
            }
            2 | 8 => {
                let k = usize::from(key == 2);
                let line = cl(r.first[k], r.second[k]);
                if line.is_some_and(|l| self.g_perpendicular(l, g(r.line[usize::from(key != 2)]))) {
                    return None;
                }
                let a = self.dimension_direction(g(v103), g(v105));
                let b = self.dimension_direction(g(v104), g(v106));
                // `DCM2_vec_2d::parallel` (0xb7fe90): `comisd` A, |a × b| with `setnbe`.
                fail(self.globals.resolutions.angular > a.cross(b).abs())
            }
            5 | 6 | 9 => fail(par(v107, v108)),
            10 => fail(par(v103, v104)),
            16 => {
                if self.affine_possible_case_16(r) {
                    return None;
                }
                self.affine_possible_label_55(r)
            }
            17 | 20 => {
                let k = usize::from(key == 17);
                let line = cl(r.first[k], r.second[k]);
                let v28 = g(r.line[usize::from(key != 17)]);
                if self.g_parallel(v28, g(v12)) {
                    return line.map_or(Some(0), |l| fail(self.g_parallel(l, g(v13))));
                }
                if !self.g_parallel(v28, g(v13)) {
                    let joined = line.is_some_and(|l| class(l) > 0 && class(l) == class(v28));
                    return joined.then_some(1);
                }
                line.map_or(Some(0), |l| fail(self.g_parallel(l, g(v12))))
            }
            18 | 24 => {
                let v24 = g(r.first[usize::from(key != 18)]);
                if !self.g_parallel(v24, g(v12)) && !self.g_parallel(v24, g(v13)) {
                    return None;
                }
                let k = usize::from(key == 18);
                let Some(line) = cl(r.first[k], r.second[k]) else {
                    return Some(0);
                };
                if !self.g_perpendicular(line, v24) && !self.g_parallel(line, g(v12)) {
                    return fail(self.g_parallel(line, g(v13)));
                }
                None
            }
            21 => {
                let aligned = (par(v107, v12) && par(v108, v13)) || (par(v107, v13) && par(v108, v12));
                if !aligned {
                    return None;
                }
                fail(par(v107, v108))
            }
            25 | 26 => {
                let v53 = if key == 25 { v107 } else { v103 };
                let first = par(v53, v12) && par(v104, v13);
                let second = par(v53, v13) && par(v104, v12);
                (first || second).then_some(0)
            }
            48 => fail(par(v12, v13)),
            64 => {
                let [k0, k1] = [0, 1].map(|i| {
                    self.d_nodes[search.affine_angles[i].expect("the two angle records of the key 64")]
                        .kind
                        .0
                });
                if (k0 != PERPENDICULAR && k1 != PERPENDICULAR)
                    || (par(v12, v83) && par(v13, v84))
                    || (perp(v12, v83) && perp(v13, v84))
                    || (k0 == ANGLE && (perp(v12, v13) || par(v12, v13)))
                {
                    return None;
                }
                if k1 != ANGLE {
                    return Some(0);
                }
                if perp(v83, v84) {
                    return None;
                }
                fail(par(v83, v84))
            }
            _ => None,
        }
    }

    /// The loop of the case 16 (decompiled lines 408 to 482): `true` for −1. O(b²).
    ///
    /// For each first end a of the first record (g1, then g2), and for each end b of the second record (g1, then
    /// g2), with c the other end of the second record: if a and b have different identity classes (or a class of 0
    /// or less), the common line L of a and b, if it exists, is tested. The nodes are c and the other end of each
    /// active COINCIDENT of the common line of the second record (v91, `store_all_active(6)`). A node of a class that
    /// is not the class of b, whose common line with a is perpendicular to L, gives −1.
    fn affine_possible_case_16(&self, r: &Records) -> bool {
        let g = |x: Option<Id<GNode>>| x.expect("an end of a record of possible");
        let second = [g(r.first[1]), g(r.second[1])];
        let v91 = self.common_line(second[0], second[1]);
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        for a in [g(r.first[0]), g(r.second[0])] {
            for (j, &b) in second.iter().enumerate() {
                if class(a) > 0 && class(a) == class(b) {
                    continue;
                }
                let Some(line) = self.common_line(a, b) else {
                    continue;
                };
                let mut nodes = vec![second[1 - j]];
                if let Some(v91) = v91 {
                    let mut stack = Vec::new();
                    self.store_active_bonds_of_kind(v91, ConstraintKind::COINCIDENT, None, &mut stack);
                    nodes.extend(stack.iter().map(|&h| self.other_node(h)));
                }
                let hit = nodes.into_iter().any(|c| {
                    (class(c) <= 0 || class(b) != class(c))
                        && self.common_line(a, c).is_some_and(|m| self.g_perpendicular(line, m))
                });
                if hit {
                    return true;
                }
            }
        }
        false
    }

    /// `LABEL_55` of `possible` for the cases 0 and 16: the value of `out` (0), or `None` for −1. O(b²).
    ///
    /// 1. With the identity classes c of v103 (more than 0), v104, v105, and v106: c(v103) = c(v104) with c(v105) =
    ///    c(v106) more than 0 gives −1. A class c(v105) more than 0 that is c(v104), with c(v103) = c(v106) or with
    ///    c(v104) = c(v106), also gives −1.
    /// 2. Two common lines (of v103 and v105, and of v104 and v106) that are parallel give −1.
    /// 3. `resolve_singular_subsystems` (0x637b50, [`Self::resolve_singular_subsystems`]) of the partition of v103
    ///    gives 0 (`LABEL_31`). Else a = v103 − v105 and b = v104 − v106 (the values, slot 169). A length of a less
    ///    than the linear resolution L gives −1 (the original tests the length of a two times). Then a and b are
    ///    divided by their lengths, and the angular resolution A more than |a × b| gives −1. Else 0.
    fn affine_possible_label_55(&self, r: &Records) -> Option<i32> {
        let g = |x: Option<Id<GNode>>| x.expect("an end of a record of possible");
        let (v82, v88, v86, v89) = (g(r.first[0]), g(r.first[1]), g(r.second[0]), g(r.second[1]));
        let class = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let (c82, c88, c89, c86) = (class(v82), class(v88), class(v89), class(v86));
        if c82 > 0 {
            let label_133 = if c82 == c88 {
                if c86 > 0 && c86 == c89 {
                    return None;
                }
                c86 > 0 && c88 == c89
            } else {
                c82 == c89 && c86 > 0
            };
            if label_133 && c86 == c88 {
                return None;
            }
        }
        if let (Some(l1), Some(l2)) = (self.common_line(v82, v86), self.common_line(v88, v89))
            && self.g_parallel(l1, l2)
        {
            return None;
        }
        if self.resolve_singular_subsystems(self.partition_of(v82)) {
            return Some(0);
        }
        // The resolutions of the g2 globals of v82 (+64): the port has one set of resolutions.
        let res = &self.globals.resolutions;
        let a = self.possible_position(v82) - self.possible_position(v86);
        let b = self.possible_position(v88) - self.possible_position(v89);
        let la = a.length();
        if res.linear > la {
            return None;
        }
        let lb = b.length();
        // The original tests the length of the first vector two times (0x959d1a), not the length of the second.
        if res.linear > la {
            return None;
        }
        let (a, b) = (divided(a, la), divided(b, lb));
        // `comisd` A, |a × b| with `jbe` (0x959d5b): a NaN gives 0.
        crate::branch::jbe(res.angular, a.cross(b).abs()).then_some(0)
    }

    /// The geometry test of the cases 1 and 4 of `possible` without `resolve_singular_subsystems` (0x959530, the
    /// decompiled lines 250 thru 283). `k` is the record with the sum of aliases 0. O(1).
    ///
    /// 1. u is the value (slot 169) of the first end of the record `k` minus the value of its second end. A length
    ///    of u less than the linear resolution L of the manager globals gives −1. Else u becomes u / |u|.
    /// 2. The tolerance is the angular resolution A, or 1e-8 with `solving_for_foa` of the system of the line.
    /// 3. The line of the other record (its first end if that is a line, else its second end) gives its direction d
    ///    (slot 172 with `(true, true)`). The result is 0 if A is not more than |d % u| (`comisd` with `jbe`, thus a
    ///    NaN gives 0). Else −1.
    fn affine_possible_case_1_4(&self, r: &Records, k: usize) -> Option<i32> {
        let g = |x: Option<Id<GNode>>| x.expect("an end of a record of possible");
        let res = &self.globals.resolutions;
        let u = self.possible_position(g(r.first[k])) - self.possible_position(g(r.second[k]));
        let length = u.length();
        if res.linear > length {
            return None;
        }
        let u = divided(u, length);
        let other = g(r.first[1 - k]);
        let line = if self.geometry(other).kind == GeometryKind::LINE {
            other
        } else {
            g(r.second[1 - k])
        };
        let view = self.bond_globals().view;
        let d = self.bond_geometry(line).line_direction(&view, true, true);
        let tolerance = if self.solving_for_foa(self.partition_of(line)) {
            1.0e-8
        } else {
            res.angular
        };
        crate::branch::jbe(tolerance, d.dot(u).abs()).then_some(0)
    }

    /// The value of the geometry of `g` (slot 169, `value(true)`) in the present view. O(1).
    fn possible_position(&self, g: Id<GNode>) -> Vec2 {
        let view = self.bond_globals().view;
        self.bond_geometry(g).value(&view)
    }

    /// `common_line(a1, a2)` (0x9591f0): the first line L, from the top of the stack of `store_all_active(a1)`
    /// (0x5e85d0), with an active COINCIDENT to `a1`, such that an active COINCIDENT of L (from the top of its
    /// stack) goes to a node of the identity class (+144, more than 0) of `a2`. O(b²) in the active bonds.
    pub(crate) fn common_line(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<GNode>> {
        let class = self.g_nodes[a2].identity_class;
        let coincident = |h| self.d_nodes[self.bonds[h].d_node].kind.0 == COINCIDENT;
        let mut stack = Vec::new();
        self.store_active_bonds(a1, None, &mut stack);
        stack.iter().rev().filter(|&&h| coincident(h)).find_map(|&h| {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                return None;
            }
            let mut inner = Vec::new();
            self.store_active_bonds(line, None, &mut inner);
            inner
                .iter()
                .rev()
                .any(|&k| {
                    let joined = self.g_nodes[self.other_node(k)].identity_class;
                    coincident(k) && joined > 0 && joined == class
                })
                .then_some(line)
        })
    }

    /// `DCM2_g_node::perpendicular(b)` (0x48d0d0) of `a`: the parallel class (+148) of `a` is not 0, and the sum of
    /// the two classes is 0. O(1).
    #[must_use]
    pub fn g_perpendicular(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.g_nodes[a].classes[0];
        c != 0 && self.g_nodes[b].classes[0].wrapping_add(c) == 0
    }

    /// `dimension_direction(a2, a3)` (0x9593e0) with the geometries of `a` and `b`. O(1).
    ///
    /// - A point `a`: `D3U_vec2::normalised` (0xb5f7f0) of the position of `a` minus the position of `b` (slot 169).
    /// - A line `a`: (d.y, −d.x) with d the direction of `a` (slot 172 with `(true, true)`).
    /// - Each other type: (0, 0).
    ///
    /// # Panics
    ///
    /// For a point `a` with an end `b` that is not a point (task N.3).
    fn dimension_direction(&self, a: Id<GNode>, b: Id<GNode>) -> Vec2 {
        match self.geometry(a).kind {
            GeometryKind::POINT => {
                let position = |x: Id<GNode>| match self.view_value(x) {
                    GeometryValue::Point { position } => position,
                    _ => not_in_slice(
                        "the position of a geometry that is not a point in dimension_direction",
                        0x95_93e0,
                        "N.3",
                    ),
                };
                if self.geometry(b).kind != GeometryKind::POINT {
                    not_in_slice(
                        "the position of a geometry that is not a point in dimension_direction",
                        0x95_93e0,
                        "N.3",
                    );
                }
                let (pa, pb) = (position(a), position(b));
                Vec2::new(pa.x - pb.x, pa.y - pb.y).normalised()
            }
            GeometryKind::LINE => match self.view_value(a) {
                GeometryValue::Line { direction, .. } => Vec2::new(direction.y, -direction.x),
                _ => unreachable!("the view value of a line is a line"),
            },
            _ => Vec2::new(0.0, 0.0),
        }
    }
}
