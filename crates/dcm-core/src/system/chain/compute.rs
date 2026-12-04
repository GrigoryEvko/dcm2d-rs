//! The compute of a chain g node: `DCM2_chain_g_node::compute(DCM2_compute_args *)` (slot 185, 0x2d7810).
//!
//! The chain compute writes the length between the two ends into the internal d node, computes each end that the
//! chain computes, and then moves the inner members onto circles: each inner member gets a translation. Each
//! floating-point operation follows the disassembly (0x2d7810 thru 0x2d8e9f). `fmax` and `fmin` of the decompiled
//! text are `maxsd` and `minsd`, which give the second operand for a NaN.

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;

use crate::branch::{jb, jbe};
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use crate::system::prepare::{maxsd, minsd};

/// The status 11 (`RESOLVED`) of a node.
const RESOLVED: i32 = 11;

/// The sum and the minimum reach of some d nodes of a chain (the loops at 0x2d78c8 and 0x2d7920). O(n).
///
/// The sum is Σ|v|, as `|v| + sum`. The maximum is `maxsd(|v|, max)` from 0.0. The minimum reach is
/// `maxsd(0.0, (max + max) − sum)`: the shortest distance that the d nodes can span.
fn sum_and_reach(values: &[f64]) -> (f64, f64) {
    let (mut sum, mut max) = (0.0, 0.0);
    for v in values {
        let a = v.abs();
        max = maxsd(a, max);
        sum += a;
    }
    (sum, maxsd(0.0, (max + max) - sum))
}

/// The translation that puts the member at `current` onto the circle of the radius `r` around `anchor`, at the
/// distance |d| from the next member at `next` (0x2d8476 thru 0x2d8e1a). `None` gives no translation. O(1).
///
/// `l` is the linear resolution, `d` the signed value of the d node between the two members, and `v114` the
/// distance from the anchor to the next member.
///
/// 1. With x = |r − |d||: if x − L > v114, no translation. If x + L > v114, the circles touch inside: the new
///    position is anchor + (s·u)·r, with u the unit vector from the anchor to the next member, and s = 1 if
///    |d| < r (`cmpnltsd`, thus a NaN gives −1), else −1.
/// 2. Else, if v114 > L + (|d| + r), no translation. If v114 > (|d| + r) − L, the circles touch outside: the new
///    position is anchor + u·r.
/// 3. Else the two circles intersect. The foot f is anchor + (a·(next − anchor))/v114, with a = ((r·r − d·d) +
///    v114·v114)/(v114 + v114), and h = √(r·r − a·a). The two candidates are f ± h·n, and the code selects the
///    nearer to `current` (`comisd` with `jb`, thus a NaN selects the second candidate).
fn placement(anchor: Vec2, next: Vec2, current: Vec2, r: f64, d: f64, l: f64) -> Option<Vec2> {
    let absd = d.abs();
    let v114 = (anchor - next).length();
    let x = (r - absd).abs();
    if x - l > v114 {
        return None;
    }
    let direction = if x + l > v114 {
        let s = if absd < r { 1.0 } else { -1.0 };
        (next - anchor).normalised() * s
    } else {
        let reach = absd + r;
        if v114 > l + reach {
            return None;
        }
        if !jbe(v114, reach - l) {
            (next - anchor).normalised()
        } else {
            let rr = r * r;
            let a = ((rr - d * d) + v114 * v114) / (v114 + v114);
            let h = maths::sqrt(rr - a * a);
            let w = (next - anchor) * a;
            let foot = anchor + Vec2::new(w.x / v114, w.y / v114);
            let hy = ((next.y - anchor.y) * h) / v114;
            let hx = ((next.x - anchor.x) * h) / v114;
            let first = Vec2::new(foot.x + hy, foot.y - hx);
            let second = Vec2::new(foot.x - hy, hx + foot.y);
            let near = (first - current).length();
            return Some(if jb((second - current).length(), near) {
                second - current
            } else {
                first - current
            });
        }
    };
    Some((anchor + direction * r) - current)
}

impl<F: Application> System<F> {
    /// The position of a member: slot 169 of its geometry (`value(true)`) in the present state. O(1).
    fn chain_position(&self, g: Id<GNode>) -> Vec2 {
        self.bond_geometry(g).value(&self.bond_globals().view)
    }

    /// The values of the d nodes `range` of a chain: `DCM2_dimension_data::value` of each. O(n).
    fn chain_values(&self, d_nodes: &[Id<DNode>]) -> Vec<f64> {
        d_nodes.iter().map(|&d| self.d_nodes[d].data.value()).collect()
    }

    /// `DCM2_g_node::stack_all_identicals(stack)` (0x5fc4c0, [`Self::prg_stack_all_identicals`]) of a member in the
    /// chain compute: the member and its identicals, in the sequence of the pops. O(k·b).
    ///
    /// The walk also goes through the passive identity bonds, and the resolve of the chain makes the bonds of its
    /// members passive. Thus a test of the active bonds only does not find the identicals. The two loops of the
    /// compute take the items from the top of the stack, thus the last push first and the member last.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 4849: the stack of the second member has its identical
    /// at the top and the member at the bottom.
    fn chain_all_identicals(&self, m: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = self.prg_stack_all_identicals(m);
        stack.reverse();
        stack
    }

    /// `DCM2_g_node::graph_node()` (0x5e52e0) of an identical in the chain compute: slots 10 and 7 of the list of the
    /// node (+8) give the set that owns the list, else the node. The port has no set lists ([`Self::my_set`]). O(1).
    ///
    /// Measured with `gdb` in the generated CAD model of seed 4849: the member and its identical are in the same list.
    fn chain_graph_node(&self, x: Id<GNode>) -> Id<GNode> {
        self.my_set(x).unwrap_or(x)
    }

    /// `DCM2_chain_g_node::compute(args)` (slot 185, 0x2d7810). The result is `true` for a success. O(n²) in the
    /// members: the search for the anchor sums the d nodes for each member.
    ///
    /// 1. A chain that is not `RESOLVED`, with the root −1, or with no member gives `true`.
    /// 2. The length ℓ between the ends (`chain_end_length`) goes into the internal d node and into the variable
    ///    (slot 369).
    /// 3. Each end with a root (+552, +556) that is 0 or more: `make_active` of the internal d node, the root of the
    ///    end, slot 185 of the end with zero arguments, `make_passive`, and the root −1. A failure gives `false`.
    /// 4. If |ℓ − |last − first|| > L, the result is `false`. A chain of two members or less gives `true`.
    /// 5. Each inner member and its identicals get a zero translation: pos(member) − pos(identical).
    /// 6. `chain_anchor` gives the anchor k. From the member n − 2 down to k + 1, each member gets the translation
    ///    of `placement` and `restore_graph` (slot 186).
    /// 7. The result is `true` if each d node agrees with the distance of its members to L (`comisd` with `setnb`).
    ///
    /// In an incremental pass (the byte 2 of the arguments), the variable gets [`Self::mark_incremental_linked`]
    /// after step 2. After step 7, the chain gets [`Self::mark_incremental`] and each member
    /// [`Self::mark_incremental_linked`]. The returns of steps 3 and 4 come before this mark.
    ///
    /// # Panics
    ///
    /// For the panics of the helpers.
    pub fn chain_compute(&mut self, chain: Id<GNode>, args: &ComputeArgs) -> bool {
        if self.s_status(chain) != RESOLVED || self.g_nodes[chain].root_number == -1 {
            return true;
        }
        let data = self.chain_data(chain).clone();
        let n = data.members.len();
        if n == 0 {
            return true;
        }
        let (first, last) = (data.members[0], data.members[n - 1]);
        let length = self.chain_end_length(chain);
        let d = data.d_node.expect("a resolved chain has an internal d node");
        self.d_nodes[d].data.set_value(length);
        let v = data.variable.expect("a resolved chain has a variable g node");
        self.variable_set_value(v, length);
        if args.incremental {
            self.mark_incremental_linked(v);
        }
        for (index, end) in [(0, first), (1, last)] {
            let root = data.end_roots[index];
            if root >= 0 && !self.compute_chain_end(d, end, root) {
                return false;
            }
        }
        let (p_first, p_last) = (self.chain_position(first), self.chain_position(last));
        if (length - (p_last - p_first).length()).abs() > self.globals.resolutions.linear {
            return false;
        }
        if n <= 2 {
            return true;
        }
        for &m in &data.members[1..n - 1] {
            let p = self.chain_position(m);
            for x in self.chain_all_identicals(m) {
                let mut t = Transform2d::IDENTITY;
                t.set_translation(p - self.chain_position(x));
                self.transform_geometry(self.chain_graph_node(x), &t);
            }
        }
        let k = self.chain_anchor(&data.members, &data.d_nodes, p_last);
        self.place_chain_members(&data.members, &data.d_nodes, k);
        let agree = self.chain_lengths_agree(&data.members, &data.d_nodes);
        if args.incremental {
            self.mark_incremental(chain);
            for &m in &data.members {
                self.mark_incremental_linked(m);
            }
        }
        agree
    }

    /// The static `mark_incremental_linked(g)` (0x2d74c0): [`Self::mark_incremental`] of `g`, then the same
    /// function on the node of the other bond (+64) of each passive bond (+52 is not 0) of `g` (all the bond list
    /// +168, from the head) whose other bond is active (+52 is not 1). O(n + b) in the nodes and the bonds of the
    /// walk. The original has no flag for the nodes of the walk: a node can get the function more than one time.
    pub fn mark_incremental_linked(&mut self, g: Id<GNode>) {
        self.mark_incremental(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if !self.bonds[h].passive {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            if !self.bonds[pair].passive {
                self.mark_incremental_linked(self.bonds[pair].g_node);
            }
        }
    }

    /// `DCM2_chain_g_node::recompute_chain(normal, incremental)` (0x2d9330), which `lc_compute_flagged` (0x671790)
    /// calls for a chain. The result is the result of the compute. O(n²) in the members, as [`Self::chain_compute`].
    ///
    /// 1. `make_passive` (0x4077b0) of the internal d node (+560).
    /// 2. The two end roots (the qword +552) become −1 for the compute, thus the compute computes no end.
    /// 3. Slot 185 ([`Self::chain_compute`]) with the bytes (`normal`, 0, `incremental`, 0).
    /// 4. The end roots get their values again.
    ///
    /// # Panics
    ///
    /// If the chain has no internal d node, and where [`Self::chain_compute`] panics.
    pub fn recompute_chain(&mut self, chain: Id<GNode>, normal: bool, incremental: bool) -> bool {
        let d = self
            .chain_data(chain)
            .d_node
            .expect("DCM2_chain_g_node::recompute_chain (0x2d9330) reads the internal d node (+560)");
        self.make_passive(d);
        let roots = std::mem::replace(&mut self.chain_data_mut(chain).end_roots, [-1, -1]);
        let args = ComputeArgs {
            normal_pass: normal,
            transform_propagation: false,
            incremental,
            status_only: false,
        };
        let computed = self.chain_compute(chain, &args);
        self.chain_data_mut(chain).end_roots = roots;
        computed
    }

    /// The length ℓ between the two ends of a chain (0x2d7810 thru 0x2d7c72). O(n) in the d nodes.
    ///
    /// 1. S is the sum of the d nodes, and R their minimum reach ([`sum_and_reach`]). With one member or less, the
    ///    two are 0.0.
    /// 2. ℓ₀ = |last − first|, with the position of the drag partner of an end with a root of 0 or more.
    /// 3. If an end has a root of 0 or more and the root of the chain is more than 0: the first bond of that end (the
    ///    first end if its root is 0 or more) to a line gives the direction of the line d (slot 52 with `true,
    ///    true`), with d·(−1.0) for the root 2. u is the unit vector from the other end to that end. If u·d < 0.0
    ///    (`cmpltsd`), ℓ₀ becomes −ℓ₀.
    /// 4. In the states 2, 5, 6, 7, 8, 9, 12, and 13 (`CSWTCH_172` at 0xb89a00, then 7 to 9), with an end with a
    ///    root of 0 or more: m = √((L·Lg)/E) and S becomes S − m. Else m is 0.0.
    /// 5. ℓ = `maxsd(minsd(ℓ₀, S), m + R)`.
    fn chain_end_length(&self, chain: Id<GNode>) -> f64 {
        let data = self.chain_data(chain);
        let n = data.members.len();
        let (mut sum, reach) = if n <= 1 {
            (0.0, 0.0)
        } else {
            sum_and_reach(&self.chain_values(&data.d_nodes[..n - 1]))
        };
        let (first, last) = (data.members[0], data.members[n - 1]);
        let [root_first, root_last] = data.end_roots;
        let position = |s: &Self, end: Id<GNode>, root: i32| match s.drag_partner(end) {
            Some(partner) if root >= 0 => s.chain_position(partner),
            _ => s.chain_position(end),
        };
        let (p_first, p_last) = (position(self, first, root_first), position(self, last, root_last));
        let mut l0 = (p_last - p_first).length();
        if (root_first >= 0 || root_last >= 0) && self.g_nodes[chain].root_number > 0 {
            let (end, u) = if root_first >= 0 {
                (first, (p_first - p_last).normalised())
            } else {
                (last, (p_last - p_first).normalised())
            };
            let count = usize::try_from(self.g_nodes[end].bond_counts.0[0]).unwrap_or(0);
            let line = self
                .active_bonds(end)
                .into_iter()
                .take(count)
                .map(|h| self.other_node(h))
                .find(|&g| self.geometry(g).kind == GeometryKind::LINE);
            if let Some(line) = line {
                let view = self.bond_globals().view;
                let mut dir = self.bond_geometry(line).line_direction(&view, true, true);
                if self.g_nodes[chain].root_number == 2 {
                    dir = dir * -1.0;
                }
                if u.dot(dir) < 0.0 {
                    l0 = -l0;
                }
            }
        }
        let state = self.globals.apply_state;
        let mut m = 0.0;
        if (state.slot() == 2 || matches!(state.0, 7..=9)) && (root_first >= 0 || root_last >= 0) {
            let r = &self.globals.resolutions;
            m = maths::sqrt((r.linear * self.globals.linear_accuracy) / r.relative);
            sum -= m;
        }
        maxsd(minsd(l0, sum), m + reach)
    }

    /// Compute one end of a chain with its root (0x2d8868 and 0x2d8b98): `make_active` (slot 53, 0x3ff160) of the
    /// internal d node, the root of the end, slot 185 of the end with zero arguments, `make_passive` (0x4077b0), and
    /// the root −1. The result is the result of slot 185. O(b) in the bonds of the end.
    fn compute_chain_end(&mut self, d: Id<DNode>, end: Id<GNode>, root: i32) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        self.activate_bond(h1);
        self.activate_bond(h2);
        self.g_nodes[end].root_number = root;
        let args = ComputeArgs {
            normal_pass: false,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        let ok = self.g_node_compute(end, &args);
        self.make_passive(d);
        self.g_nodes[end].root_number = -1;
        ok
    }

    /// The anchor of the placement (0x2d7e9a thru 0x2d81dd): the member k from which the members k + 1 to n − 2 move.
    /// O(n²) in the members.
    ///
    /// 1. From j = n − 3 down to 1: if ||m_j − m_{j−1}| − |d_{j−1}|| > L (`ucomisd` with `cmova`), k becomes j − 1.
    ///    k starts at n − 3. Thus k is the last j − 1 that fails, which is the smallest one.
    /// 2. From k down to 1: the sum S and the minimum reach R of the d nodes k to n − 2, and the distance t from m_k
    ///    to the last end at `p_last`. If S > t and t ≥ R, m_k is the anchor. Else k decreases. At 0, the anchor is
    ///    the first member.
    fn chain_anchor(&self, members: &[Id<GNode>], d_nodes: &[Id<DNode>], p_last: Vec2) -> usize {
        let n = members.len();
        let l = self.globals.resolutions.linear;
        let mut k = n - 3;
        for j in (1..=n - 3).rev() {
            let len = (self.chain_position(members[j]) - self.chain_position(members[j - 1])).length();
            let dj = self.d_nodes[d_nodes[j - 1]].data.value();
            if (len - dj.abs()).abs() > l {
                k = j - 1;
            }
        }
        while k > 0 {
            let t = (p_last - self.chain_position(members[k])).length();
            let (sum, reach) = sum_and_reach(&self.chain_values(&d_nodes[k..n - 1]));
            if sum > t && t >= reach {
                return k;
            }
            k -= 1;
        }
        0
    }

    /// The placement loop (0x2d8270 thru 0x2d8740): from the member i = n − 2 down to k + 1, with the anchor m_k. O(n²).
    ///
    /// The distances from the anchor: t1 to m_{i+1} and t0 to m_i. S and R are the sum and the minimum reach of the
    /// d nodes k to i − 1, and d is the d node i. The radius is r = `maxsd(minsd(t0, minsd(S, t1 + |d|)), x)`, with
    /// x = |t1 − |d|| if R < 0.0 (`comisd` with `ja`), else `maxsd(R, |t1 − |d||)`. Here R is (max + max) − sum,
    /// before the `maxsd` with 0.0. Each identical of m_i gets the translation of [`placement`] (or the identity),
    /// slot 236, and `restore_graph` (slot 186).
    fn place_chain_members(&mut self, members: &[Id<GNode>], d_nodes: &[Id<DNode>], k: usize) {
        let n = members.len();
        let anchor = self.chain_position(members[k]);
        let l = self.globals.resolutions.linear;
        for i in (k + 1..=n - 2).rev() {
            let next = self.chain_position(members[i + 1]);
            let current = self.chain_position(members[i]);
            let t1 = (next - anchor).length();
            let t0 = (current - anchor).length();
            let values = self.chain_values(&d_nodes[k..i]);
            let d = self.d_nodes[d_nodes[i]].data.value();
            let absd = d.abs();
            let sum = values.iter().fold(0.0, |s, v| v.abs() + s);
            let bound = minsd(sum, t1 + absd);
            let (mut max, mut total) = (0.0, 0.0);
            for v in &values {
                max = maxsd(v.abs(), max);
                total += v.abs();
            }
            let short = (max + max) - total;
            let gap = (t1 - absd).abs();
            let low = if 0.0 > short { gap } else { maxsd(short, gap) };
            let r = maxsd(minsd(t0, bound), low);
            let mut t = Transform2d::IDENTITY;
            if let Some(v) = placement(anchor, next, current, r, d, l) {
                t.set_translation(v);
            }
            for x in self.chain_all_identicals(members[i]) {
                self.transform_geometry(self.chain_graph_node(x), &t);
                self.restore_graph(x);
            }
        }
    }

    /// The test at the end of the compute (0x2d8738 thru 0x2d87f4): from the d node n − 2 down to 0, L ≥ ||m_{j+1}
    /// − m_j| − |d_j|| (`comisd` with `setnb`, thus a NaN gives `false`). The loop reads each length also after a
    /// failure. O(n).
    fn chain_lengths_agree(&self, members: &[Id<GNode>], d_nodes: &[Id<DNode>]) -> bool {
        let l = self.globals.resolutions.linear;
        let mut ok = true;
        for j in (0..members.len() - 1).rev() {
            let len = (self.chain_position(members[j + 1]) - self.chain_position(members[j])).length();
            let dj = self.d_nodes[d_nodes[j]].data.value();
            if ok {
                ok = l >= (len - dj.abs()).abs();
            }
        }
        ok
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The points 1, 2, and 3 with the DISTANCE bonds 1–2 and 2–3. The walk goes from a passive bond to its active
    /// other bond only.
    #[test]
    fn mark_incremental_linked_goes_from_a_passive_bond_to_an_active_other_bond() {
        use crate::system::drag_compute::G_INCREMENTAL;
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;

        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, x) in [(1, 0.0), (2, 1.0), (3, 2.0)] {
            s.app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let distance = |s: &mut System<TestApp>, ad: usize, a: Id<GNode>, b: Id<GNode>| {
            s.app.dimensions.insert(ad, (DType::Distance, 1.0));
            s.add_d(AppPtr::from_addr(ad), a, b).expect("a DISTANCE")
        };
        let d12 = distance(&mut s, 11, g[0], g[1]);
        let d23 = distance(&mut s, 12, g[1], g[2]);
        let bond = |s: &System<TestApp>, d: Id<DNode>, at: Id<GNode>| {
            s.d_nodes[d]
                .bonds
                .into_iter()
                .find(|&h| s.bonds[h].g_node == at)
                .expect("a bond of the d node on the node")
        };
        let marked = |s: &System<TestApp>| g.map(|x| s.g_nodes[x].flags & G_INCREMENTAL != 0);
        // The bond of d12 on the point 1 is passive, and its other bond on the point 2 is active. The bond of d23 on
        // the point 2 is active, thus the walk stops at the point 2.
        let h1 = bond(&s, d12, g[0]);
        s.bonds[h1].passive = true;
        s.mark_incremental_linked(g[0]);
        assert_eq!(marked(&s), [true, true, false]);
        // With the bond of d23 on the point 2 passive, the walk also gets to the point 3.
        let h2 = bond(&s, d23, g[1]);
        s.bonds[h2].passive = true;
        s.mark_incremental_linked(g[0]);
        assert_eq!(marked(&s), [true, true, true]);
    }

    /// The sum and the minimum reach of three d nodes, and of one long d node.
    #[test]
    fn the_sum_and_the_reach_of_the_d_nodes() {
        assert_eq!(sum_and_reach(&[2.0, -2.0, 2.0]), (6.0, 0.0));
        assert_eq!(sum_and_reach(&[1.0, 5.0]), (6.0, 4.0));
        assert_eq!(sum_and_reach(&[]), (0.0, 0.0));
    }

    /// The intersection of two circles selects the candidate near the present position. A next member that is too
    /// far gives no translation. Two circles that touch outside give the point on the line to the next member.
    #[test]
    fn the_placement_of_a_member() {
        let anchor = Vec2::new(0.0, 0.0);
        let next = Vec2::new(2.0, 0.0);
        let root_2 = maths::sqrt(2.0);
        let v = placement(anchor, next, Vec2::new(1.0, 0.5), root_2, root_2, 1e-8).expect("a translation");
        let p = Vec2::new(1.0, 0.5) + v;
        assert!((p.x - 1.0).abs() < 1e-12 && (p.y - 1.0).abs() < 1e-12, "{p:?}");
        assert_eq!(placement(anchor, Vec2::new(10.0, 0.0), anchor, 1.0, 1.0, 1e-8), None);
        let v = placement(anchor, next, Vec2::new(0.5, 0.5), 1.0, 1.0, 1e-8).expect("a translation");
        assert_eq!(Vec2::new(0.5, 0.5) + v, Vec2::new(1.0, 0.0));
    }
}
