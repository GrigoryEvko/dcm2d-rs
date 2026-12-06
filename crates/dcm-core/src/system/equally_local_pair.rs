//! The equally local pairs of the localised solving modes (4 and 5): the resolvable test of a pair of two geometries
//! with the same depth (`DCM2_g_node::equally_local_pair_resolvable`, 0x47b590), its test of the resolve
//! (`equally_local_pair_resolve_possible`, 0x47aec0), and the s index of the code 5 (`equally_local_pair_s_index`,
//! 0x47c1f0).
//!
//! # The pair
//!
//! Two geometries are equally local (`DCM2_g_node::equally_local`, 0x47a670) if they have the same depth (+272, more
//! than 0) and their heap keys (+264) differ by not more than the linear resolution. In a localised mode,
//! `DCM2_g_node_data::resolvable` (0x90a110) asks `equally_local_pair_resolvable` at three points: a point or a line
//! of the code 4 (`LABEL_107`), a circle with a code of `circle_resolvable_type`, and an ellipse with a code of
//! `ellipse_resolvable`. A result `true` gives the code 5: the two geometries resolve together as a
//! `DCM2_equally_local_pair` (`equally_local_pair_resolve`, 0x47a2d0).
//!
//! Measured with `gdb` in the api seed 525 (size 30): the original asks the test 60 times, for points, lines, circles,
//! and one ellipse. One point gets `true`, and `equally_local_pair_resolve` follows.

use dcm_frustum::app::Application;

use super::System;
use super::local_subdiagram::LocalData;
use super::nodes::{Bond, DNode, GNode};
use super::resolve::{angular_freedoms, internal_freedoms};
use crate::construct::dispatch::GeometrySolver;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;

/// The constraint type 46 (`PARAMETER_VALUE`): a bond of this type makes the pair not resolvable.
const PARAMETER_VALUE: i32 = 46;
/// The star d node types of a midpoint star: 47 (`MIDSTAR_END`) and 48 (`MIDSTAR_CEN`).
const MIDSTAR_END: i32 = 47;
/// The star d node type 48 (`MIDSTAR_CEN`): the d node of the centre of a midpoint star.
const MIDSTAR_CEN: i32 = 48;
/// The computing object type of a resolved set (slot 58 of `DCM2_resolved_set`, 0x9136c0).
const RESOLVED_SET_OBJECT: i32 = 5;
/// The bit 0 of the flag word (+296) of a d node.
const D_FLAG_0: u32 = 1;
/// The maximum number of bonds of the geometry solver of `equally_local_pair_resolve_possible` (five bond data
/// blocks of 328 bytes).
const SOLVER_BONDS: usize = 5;

/// Panic for a path of the original that the port does not have.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// Bit 0 of the byte +472 of a g node: the node is a `DCM2_equally_local_pair`. The port makes no such node (the
    /// code 5 of `DCM2_g_node::resolve` stops), thus the result is `false`. O(1).
    #[must_use]
    pub(crate) const fn is_equally_local_pair(&self, _g: Id<GNode>) -> bool {
        false
    }

    /// `DCM2_g_node::equally_local(other, same_type)` (0x47a670): neither node is an equally local pair, the two
    /// nodes have the same geometry type if `same_type`, the depths (+272) are the same and more than 0, and the heap
    /// keys (+264) differ by not more than the linear resolution (`comisd` with `setbe`: a NaN gives `true`). O(1).
    #[must_use]
    pub(crate) fn equally_local(&self, g: Id<GNode>, other: Id<GNode>, same_type: bool) -> bool {
        if self.is_equally_local_pair(g) || self.is_equally_local_pair(other) {
            return false;
        }
        if same_type && self.geometry(g).kind != self.geometry(other).kind {
            return false;
        }
        let (a, b) = (&self.g_nodes[g], &self.g_nodes[other]);
        a.depth == b.depth
            && a.depth > 0
            && crate::branch::jbe((a.heap_key - b.heap_key).abs(), self.globals.resolutions.linear)
    }

    /// `DCM2_g_node::connected_equally_local_node(true)` (0x47a060): the first node, in the sequence of the active
    /// bonds of `g` from the head, that is equally local to `g` with the same type. For each bond, the partner comes
    /// first. Then a `MIDSTAR_END` star d node gives the star partner of `g` (slot 277), and a `MIDSTAR_CEN` star d node
    /// gives the two ends of the star (`gact_node`, then `goth_node`). O(b) in the bonds.
    #[must_use]
    pub(crate) fn connected_equally_local_node(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        for h in self.active_bonds(g) {
            let partner = self.other_node(h);
            if self.equally_local(g, partner, true) {
                return Some(partner);
            }
            let d = self.bonds[h].d_node;
            let Some(star) = self.star_of_d(d) else {
                continue;
            };
            let candidates = match self.d_nodes[d].kind.0 {
                MIDSTAR_END => vec![
                    self.star_partner_of(star, g)
                        .expect("slot 277 of a MIDSTAR_END star d node gives the partner of its end"),
                ],
                MIDSTAR_CEN => vec![self.gact_node(star), self.goth_node(star)],
                _ => Vec::new(),
            };
            if let Some(&found) = candidates.iter().find(|&&x| self.equally_local(g, x, true)) {
                return Some(found);
            }
        }
        None
    }

    /// `DCM2_star_d_node::other_two_bonds(&a, &b)` (0x9cc0a0) of the star d node `d`: if the end of `d` is the third
    /// node of the star (+544), the first two star d nodes of the star (+528, +536). Else the star d node of the
    /// partner end (`DCM2_star_node::partner_bond`) and the third star d node. The sequence agrees with
    /// [`Self::star_other_two_nodes`]. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node.
    #[must_use]
    pub(crate) fn star_other_two_bonds(&self, d: Id<DNode>) -> (Id<DNode>, Id<DNode>) {
        let star = self.star_of_d(d).expect("other_two_bonds (0x9cc0a0) of a star d node");
        let [d1, d2, d3] = self.star_d_nodes(star);
        let own = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        if own == self.star_third_node(star) {
            return (d1, d2);
        }
        let partner = if d == d1 { d2 } else { d1 };
        (partner, d3)
    }

    /// `DCM2_d_node::n_internal_freedom_constraints()` (0x40d210): 1 for an `EQUAL_RADIUS` (12) and for the types 44
    /// and 45. A COINCIDENT (6) with the bit 0 of +296 gives 1 if its first end (d +120) is a circle (the types 2 and
    /// 12), 2 for an ellipse, and else 0. Each other d node gives 0. O(1).
    #[must_use]
    pub(crate) fn n_internal_freedom_constraints(&self, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        match node.kind.0 {
            12 | 44 | 45 => 1,
            6 if node.flags & D_FLAG_0 != 0 => match self.geometry(self.bonds[node.bonds[0]].g_node).kind.0 {
                2 | 12 => 1,
                3 => 2,
                _ => 0,
            },
            _ => 0,
        }
    }

    /// `DCM2_d_node::general_equivalence()` (0x406c80): the d node makes its two geometries equivalent. O(1).
    ///
    /// - The types 2, 4, 5, 12, 40, 43, 44, 45, and 65 give `true` (the mask 0x2000039000000103 of the types 4 thru
    ///   65, and the type 2).
    /// - A DISTANCE (0) between two lines gives `true`.
    /// - The type 1 gives slot 75 (`fixed_value`, [`Self::d_fixed_value`]).
    /// - A COINCIDENT (6) gives the bit 0 of +296.
    /// - The type 42 gives `true` if the other end (h +64) is not of the geometry types 16 and 17.
    /// - Each other d node gives `false`.
    #[must_use]
    pub(crate) fn general_equivalence(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let end = |k: usize| self.geometry(self.bonds[node.bonds[k]].g_node).kind;
        match node.kind.0 {
            0 => end(0) == GeometryKind::LINE && end(1) == GeometryKind::LINE,
            1 => self.d_fixed_value(d),
            2 | 4 | 5 | 12 | 40 | 43..=45 | 65 => true,
            6 => node.flags & D_FLAG_0 != 0,
            42 => !matches!(end(1).0, 16 | 17),
            _ => false,
        }
    }

    /// `DCM2_g_node::resolvable_dangling(null, null)` (0x9052a0): 0 outside a localised mode (the modes 4 and 5).
    /// In a localised mode, the active bonds without a general equivalence ([`Self::general_equivalence`]) go onto a
    /// stack. With no general equivalence bond, the stack holds all the bonds, and the result is 0. O(b) in the
    /// bonds.
    ///
    /// # Panics
    ///
    /// In a localised mode, for an active bond with a general equivalence: `collect_dangling` (0x905140) and slot 165
    /// with the loaded stack come with task K.5.
    pub(crate) fn resolvable_dangling_code(&self, g: Id<GNode>) -> i32 {
        if !matches!(self.partitions[self.partition_of(g)].mode, 4 | 5) {
            return 0;
        }
        if self
            .active_bonds(g)
            .into_iter()
            .any(|h| self.general_equivalence(self.bonds[h].d_node))
        {
            not_in_slice(
                "DCM2_g_node::collect_dangling of a general equivalence in resolvable_dangling",
                0x90_52a0,
                "K.5",
            );
        }
        0
    }

    /// `DCM2_g_node::equally_local_pair_resolvable(stack)` (0x47b590): `true` if `g` and one equally local partner
    /// can resolve together (the code 5 of `resolvable`). `stack` is the stack of `resolvable` (the top is the last
    /// item). O(b) in the bonds of the two nodes, plus `resolve_level` and the test of the resolve.
    ///
    /// 1. Only a point, a line, a circle (the types 2 and 12), or an ellipse with no chains (+248).
    /// 2. The stack from its top, without the `EQUAL_RADIUS` (12) bonds and the `PARAMETER_VALUE` (46) bonds that are
    ///    not internal equal parameter values or variables (the filter of `process_active_bond_stack`), goes onto a new
    ///    stack. `resolve_level(new, false)` (0x9141f0) of 0 gives `false`.
    /// 3. The stack from its top: a `PARAMETER_VALUE` gives `false`. A star d node must be a midpoint star d node (the
    ///    types 47 and 48) and come before the partner: its partner is the first of the other two nodes of the star
    ///    that is equally local to `g` (no type test), and the bond of the star d node of that node is excluded from
    ///    the counts of step 6. A plain bond needs an equally local partner of the same type. A line with a parallel
    ///    partner, a point, and the first partner of the other types give the partner P. A second point partner, a
    ///    second parallel partner that is not P, and a concentric circle partner give `false`. The first two bonds
    ///    with a partner are b1 and b2 (b2 is the last one).
    /// 4. No b1, a P that is not free (+140 ≤ 1), a P in a set, or `g` and P both with the computing object type 5,
    ///    give `false`.
    /// 5. R(P) (slot 165 with `want`) must be 4 or 1. For an ellipse, R(P) must be 23 or 4, and
    ///    `resolvable_dangling` of P must be 0.
    /// 6. With F the sum of the freedoms (+136), A the sum of the angular freedoms (slot 83), I the sum of the internal
    ///    freedoms, and the start values of C (the rows) and J (the internal freedom constraints) the sum of
    ///    `n_internal_constraints` (slot 200): each active bond of `g`, then each active bond of P that does not go
    ///    to `g` and is not excluded, adds its rows to C, its internal freedom constraints to J, and 1 to the angles
    ///    N for an angle (slot 105). A `PARAMETER_VALUE`, I < J, F < C, or N > A gives `false`.
    /// 7. C ≥ F gives `false`. Else the result is `equally_local_pair_resolve_possible(null, b1, b2)`.
    ///
    /// # Panics
    ///
    /// For the panics of `resolve_level`, slot 165, `resolvable_dangling`, and the test of the resolve.
    pub(crate) fn equally_local_pair_resolvable(&mut self, g: Id<GNode>, stack: &[Id<Bond>]) -> bool {
        let kind = self.geometry(g).kind.0;
        if !(matches!(kind, 0..=3 | 12)) || !self.g_nodes[g].chains.is_empty() {
            return false;
        }
        let p = self.partition_of(g);
        let mut filtered: Vec<Id<Bond>> = stack.iter().rev().copied().collect();
        self.process_active_bond_stack(&mut filtered);
        if self.node_resolve_level(p, g, &filtered, false) == 0 {
            return false;
        }
        let mut partner: Option<Id<GNode>> = None;
        let mut b1: Option<Id<Bond>> = None;
        let mut b2: Option<Id<Bond>> = None;
        let mut excluded: Option<Id<Bond>> = None;
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            let t = self.d_nodes[d].kind.0;
            if t == PARAMETER_VALUE {
                return false;
            }
            let other = if self.star_of_d(d).is_some() {
                if !matches!(t, MIDSTAR_END | MIDSTAR_CEN) || partner.is_some() {
                    return false;
                }
                let (a, b) = self.star_other_two_nodes(d);
                let (da, db) = self.star_other_two_bonds(d);
                if self.equally_local(g, a, false) {
                    excluded = Some(self.d_nodes[da].bonds[0]);
                    a
                } else if self.equally_local(g, b, false) {
                    excluded = Some(self.d_nodes[db].bonds[0]);
                    b
                } else {
                    continue;
                }
            } else {
                let other = self.other_node(h);
                if !self.equally_local(g, other, true) {
                    continue;
                }
                other
            };
            match kind {
                1 if self.g_nodes[g].classes[0] != 0
                    && self.g_nodes[other].classes[0] == self.g_nodes[g].classes[0] =>
                {
                    // `DCM2_g_node::parallel` (0x48d0b0): the parallel class (+148) is not 0 and is the same.
                    match partner {
                        None => partner = Some(other),
                        Some(q) if q != other => return false,
                        Some(_) => {}
                    }
                }
                0 => {
                    if partner.is_some() {
                        return false;
                    }
                    partner = Some(other);
                }
                2 | 12 if self.concentric(g, other) => return false,
                _ => {
                    if partner.is_none() {
                        partner = Some(other);
                    }
                }
            }
            if b1.is_some() {
                b2 = Some(h);
            } else {
                b1 = Some(h);
            }
        }
        let Some(b1) = b1 else {
            return false;
        };
        let q = partner.expect("a bond with a partner gives the partner");
        let free = |x: Id<GNode>| !(0..=1).contains(&self.g_nodes[x].fixed.0);
        if !free(q)
            || self.my_set(q).is_some()
            || (self.lc_computing_object_type(g) == RESOLVED_SET_OBJECT
                && self.lc_computing_object_type(q) == RESOLVED_SET_OBJECT)
        {
            return false;
        }
        let code = self.resolvable_code(q);
        if kind == 3 {
            if self.resolvable_dangling_code(q) != 0 || !matches!(code, 23 | 4) {
                return false;
            }
        } else if !matches!(code, 4 | 1) {
            return false;
        }
        if !self.equally_local_pair_counts_fit(g, q, excluded) {
            return false;
        }
        self.equally_local_pair_resolve_possible(g, None, Some(b1), b2).0
    }

    /// Step 6 and step 7 of [`Self::equally_local_pair_resolvable`] (0x47b9a7 thru 0x47bf57): `true` if the counts
    /// of `g` and its partner `q` permit the pair. `excluded` is the bond of the star d node of `q`. O(b).
    fn equally_local_pair_counts_fit(&self, g: Id<GNode>, q: Id<GNode>, excluded: Option<Id<Bond>>) -> bool {
        let freedoms = |x: Id<GNode>| i32::try_from(self.g_nodes[x].freedoms).unwrap_or(-1);
        let f = freedoms(q).wrapping_add(freedoms(g));
        let a = angular_freedoms(self.geometry(g).kind) + angular_freedoms(self.geometry(q).kind);
        let i = internal_freedoms(self.geometry(g).kind) + internal_freedoms(self.geometry(q).kind);
        let mut c = self.n_internal_constraints(g) + self.n_internal_constraints(q);
        let mut j = c;
        let mut n = 0;
        let mut add = |d: Id<DNode>| -> bool {
            if self.d_nodes[d].kind.0 == PARAMETER_VALUE {
                return false;
            }
            c += self.d_rows(d);
            j += self.n_internal_freedom_constraints(d);
            n += i32::from(self.d_an_angle(d));
            !(i < j || f < c || n > a)
        };
        for h in self.active_bonds(g) {
            if !add(self.bonds[h].d_node) {
                return false;
            }
        }
        for h in self.active_bonds(q) {
            if self.other_node(h) != g && Some(h) != excluded && !add(self.bonds[h].d_node) {
                return false;
            }
        }
        c < f
    }

    /// `DCM2_g_node::equally_local_pair_resolve_possible(&estimate, a2, a3)` (0x47aec0). The result is the test, and
    /// the estimate if the test wrote it. O(b) in the bonds of the two nodes, plus the root or the rank test.
    ///
    /// 1. No connected equally local node Q ([`Self::connected_equally_local_node`]) gives `false`.
    /// 2. A local data with the members `g` and Q (`count_g`). Each active bond of `g`, from the head: a star d node
    ///    puts its other two nodes (without Q) onto the fixed neighbours and the star onto the members. A bond to Q
    ///    only goes onto the v nodes. Each other bond puts its partner onto the fixed neighbours, adds its rows to C,
    ///    and gets the next index k: the bonds 0 and 1 are kept (k0, k1), and the bonds 0 thru 4 load into the bond
    ///    data k of the solver (slot 326 with `g`, no value). Then the d node goes onto the v nodes. The active bonds
    ///    of Q that are not star bonds and do not go to `g` do the same with Q, with the partner first and the d node
    ///    second.
    /// 3. The list [a2, a3, k0, k1] (the null items are not in the list): an internal equal dimension of a bond in the
    ///    list, whose equal size has the same identity class (+144, more than 0) as the equal sizes of n − 1 later
    ///    bonds of the list (n > 1), gives `false` if n is the count of the active hes nodes of its equal size
    ///    (`DCM2_equal_size_util`, +1064).
    /// 4. An ellipse, a star bond, a variable circle with C > 2, a circle with min(k, 2) < C, or k > 5 go to step 6.
    /// 5. For k = 2, `add_support_relationships(k0, k1)`. The root of the solver (with the bytes +1656 and +1657 set)
    ///    below 0 goes to step 6. Else the s index of the solver (`s_index(true)`) is the estimate, and the result is
    ///    `true` if the angular resolution is not more than the estimate.
    /// 6. The local subdiagram of the local data (0x684190) and its `mark_resolved(&estimate, false)`: the result is
    ///    `true` for the state 1.
    ///
    /// # Panics
    ///
    /// For an error of `add_support_relationships`, and for the panics of the root, the s index, and the rank test.
    pub(crate) fn equally_local_pair_resolve_possible(
        &mut self,
        g: Id<GNode>,
        estimate: Option<f64>,
        a2: Option<Id<Bond>>,
        a3: Option<Id<Bond>>,
    ) -> (bool, Option<f64>) {
        let Some(q) = self.connected_equally_local_node(g) else {
            return (false, estimate);
        };
        let mut data = LocalData::default();
        self.local_count_g(&mut data, g);
        self.local_count_g(&mut data, q);
        let mut star_seen = false;
        let mut rows = 0;
        let mut count = 0_usize;
        let mut kept: Vec<Id<Bond>> = Vec::new();
        let mut loads: Vec<(Id<Bond>, Id<GNode>)> = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            if let Some(star) = self.star_of_d(d) {
                let (a, b) = self.star_other_two_nodes(d);
                if a == q {
                    data.push_fixed(b);
                } else {
                    data.push_fixed(a);
                    if q != b {
                        data.push_fixed(b);
                    }
                }
                self.local_count_g(&mut data, star);
                star_seen = true;
            } else if other != q {
                if kept.len() < 2 {
                    kept.push(h);
                }
                if loads.len() < SOLVER_BONDS {
                    loads.push((h, g));
                }
                data.push_fixed(other);
                rows += self.d_rows(d);
                count += 1;
            }
            self.local_count_d(&mut data, d);
        }
        for h in self.active_bonds(q) {
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            if self.star_of_d(d).is_some() || other == g {
                continue;
            }
            if kept.len() < 2 {
                kept.push(h);
            }
            if loads.len() < SOLVER_BONDS {
                loads.push((h, q));
            }
            count += 1;
            data.push_fixed(other);
            self.local_count_d(&mut data, d);
            rows += self.d_rows(d);
        }
        let list: Vec<Id<Bond>> = [a2, a3].into_iter().flatten().chain(kept.iter().copied()).collect();
        if self.equal_dimensions_fill_their_sizes(&list) {
            return (false, estimate);
        }
        let kind = self.geometry(g).kind;
        let variable_circle = self.a_variable_circle(g);
        let circle = matches!(kind.0, 2 | 12);
        let local = kind == GeometryKind::ELLIPSE
            || star_seen
            || (rows > 2 && variable_circle)
            || (circle && i32::try_from(count.min(2)).unwrap_or(2) < rows)
            || count > SOLVER_BONDS;
        if !local && let Some((value, roots)) = self.equally_local_pair_solver(&loads, &kept) {
            for (h, dimension) in roots {
                self.store_bond_roots(h, dimension);
            }
            if let Some(value) = value {
                return (crate::branch::jbe(self.globals.resolutions.angular, value), Some(value));
            }
        }
        let mut written = estimate.unwrap_or(0.0);
        let state = self.local_mark_resolved_with_data(g, &data, estimate.is_some().then_some(&mut written));
        (state == 1, estimate.map(|_| written))
    }

    /// Step 3 of [`Self::equally_local_pair_resolve_possible`] (the loop at 0x47b285): `true` if an internal equal
    /// dimension of the list fills its equal size with the later bonds of the list. O(n²) in the list (at most four
    /// bonds).
    ///
    /// # Panics
    ///
    /// For the panic of `DCM2_equal_size_util` of an equal size with identicals (task B.4).
    fn equal_dimensions_fill_their_sizes(&self, list: &[Id<Bond>]) -> bool {
        for (i, &h) in list.iter().enumerate() {
            let d = self.bonds[h].d_node;
            if !self.an_internal_equal_dimension(d) {
                continue;
            }
            let size = self
                .equal_size_of_d(d)
                .expect("an internal equal dimension has its equal size (slot 77)");
            let class = self.g_nodes[size].identity_class;
            let later = list[i + 1..]
                .iter()
                .filter_map(|&x| self.equal_size_of_d(self.bonds[x].d_node))
                .filter(|&s| {
                    let c = self.g_nodes[s].identity_class;
                    c > 0 && c == class
                })
                .count();
            let n = i32::try_from(later).unwrap_or(i32::MAX) + 1;
            if i + 1 < list.len() && n != 1 && i32::try_from(self.equal_size_util_counts(size).active_hes) == Ok(n) {
                return true;
            }
        }
        false
    }

    /// Step 5 of [`Self::equally_local_pair_resolve_possible`]: the solver of the loaded bonds (`DCM2_geometry_solver(5,
    /// null)`, 0x58a880: the bytes +1656 and +1657 set, and the internal freedoms 0). The result is `None` for a root
    /// below 0, else the s index value (`None` if the root is below 0) and the dimension data that the root wrote, for
    /// each bond. O(b).
    ///
    /// # Panics
    ///
    /// For an error of `add_support_relationships`, and for the panics of the root and of the s index.
    #[allow(clippy::type_complexity)]
    fn equally_local_pair_solver(
        &self,
        loads: &[(Id<Bond>, Id<GNode>)],
        kept: &[Id<Bond>],
    ) -> Option<(
        Option<f64>,
        Vec<(Id<Bond>, Option<crate::model::dimension::DimensionData>)>,
    )> {
        let relationship = if let [k0, k1] = *kept
            && loads.len() == 2
        {
            self.add_support_relationships(k0, k1).unwrap_or_else(|reason| {
                panic!("{reason}: add_support_relationships (0x904cf0) of equally_local_pair_resolve_possible comes with task K.5")
            })
        } else {
            None
        };
        let mut bonds: Vec<_> = loads
            .iter()
            .map(|&(h, node)| self.load_into_bond_with_node(h, node, false).0)
            .collect();
        if let (Some((kind, value)), [k0, k1]) = (relationship, kept) {
            let [x0, x1] =
                [*k0, *k1].map(|h| u32::try_from(self.other_node(h).slot()).expect("a slot fits in 32 bits"));
            bonds[0].support_key = Some(x0);
            bonds[1].support_key = Some(x1);
            bonds[0].add_support_relationship(x1, kind, value.unwrap_or(0.0));
            bonds[1].add_support_relationship(x0, kind, value.unwrap_or(0.0));
        }
        let mut solver = GeometrySolver {
            apply: true,
            translate_only: true,
            internal_freedoms: 0,
            ..GeometrySolver::new(bonds)
        };
        let root = solver.root();
        let roots = loads
            .iter()
            .zip(&solver.bonds)
            .map(|(&(h, _), b)| (h, b.dimension))
            .collect();
        if root < 0 {
            return Some((None, roots));
        }
        Some((Some(solver.s_index(true).value), roots))
    }

    /// `DCM2_local_data::count_g(g)` (0x684a30): push `g` onto the members, and a new member adds its freedoms (+136)
    /// to the dword +20. O(n).
    fn local_count_g(&self, data: &mut LocalData, g: Id<GNode>) {
        if data.push_member(g) {
            data.freedoms += i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        }
    }

    /// `DCM2_local_data::count_v(d)` (0x684ad0) of a d node. O(n).
    fn local_count_d(&self, data: &mut LocalData, d: Id<DNode>) {
        let _ = self.count_v(data, super::local_subdiagram::LocalV::V(super::nodes::VNode::D(d)));
    }

    /// `DCM2_g_node::equally_local_pair_s_index()` (0x47c1f0): −1.0 with no connected equally local node. Else the
    /// estimate of `equally_local_pair_resolve_possible(&estimate, null, null)`, which starts at 0.0. O(b), plus the
    /// test of the resolve.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equally_local_pair_resolve_possible`].
    pub(crate) fn equally_local_pair_s_index(&mut self, g: Id<GNode>) -> f64 {
        if self.connected_equally_local_node(g).is_none() {
            return -1.0;
        }
        self.equally_local_pair_resolve_possible(g, Some(0.0), None, None)
            .1
            .unwrap_or(0.0)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Two points 1 and 2, a line 3, and a DISTANCE 4 between the two points.
    fn model() -> (System<TestApp>, [Id<GNode>; 3], Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.5]));
        app.shapes.insert(3, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.dimensions.insert(4, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let d = s.add_d(AppPtr::from_addr(4), g[0], g[1]).expect("a distance");
        (s, g, d)
    }

    /// From reading `equally_local` (0x47a670): the same depth more than 0, keys within the linear resolution, and
    /// the same type if the caller asks for it.
    #[test]
    fn equally_local_nodes_have_one_depth_and_near_keys() {
        let (mut s, [p, q, l], _) = model();
        for (g, key) in [(p, 0.5), (q, 0.5 + 1.0e-9), (l, 0.5)] {
            s.g_nodes[g].depth = 2;
            s.g_nodes[g].heap_key = key;
        }
        assert!(s.equally_local(p, q, true));
        assert!(!s.equally_local(p, l, true));
        assert!(s.equally_local(p, l, false));
        s.g_nodes[q].heap_key = 0.6;
        assert!(!s.equally_local(p, q, true));
        s.g_nodes[q].heap_key = f64::NAN;
        assert!(s.equally_local(p, q, true), "a NaN key takes the branch of setbe");
        for g in [p, q] {
            s.g_nodes[g].depth = 0;
        }
        assert!(!s.equally_local(p, q, true));
    }

    /// The connected node of a point is its DISTANCE partner if the two points are equally local.
    #[test]
    fn the_connected_node_is_the_equally_local_partner() {
        let (mut s, [p, q, _], d) = model();
        assert_eq!(s.connected_equally_local_node(p), None);
        for g in [p, q] {
            s.g_nodes[g].depth = 1;
            s.g_nodes[g].heap_key = 0.25;
        }
        assert_eq!(s.connected_equally_local_node(p), Some(q));
        assert_eq!(s.n_internal_freedom_constraints(d), 0);
        assert!(
            !s.general_equivalence(d),
            "a DISTANCE between two points is no equivalence"
        );
    }
}
