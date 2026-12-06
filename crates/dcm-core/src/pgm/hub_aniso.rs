//! The anisotropic resolve of a loop hub: `DCM2_pgm_loop_hub_g_node::anisotropically_resolvable` (0x835320), its
//! edge chains (`DCM2_pgm_edge_chain`), and the dependee solvers of the chains
//! (`initialise_anisotropic_dependee_solver_for_chain`, 0x833510).
//!
//! # The original
//!
//! An edge chain is a pair of edges (+0 the first, +8 the last) of the internal edges of the hub, and the chain goes
//! from the first edge along the links +56 to the last. Each edge has a lazy flag word at +0 for the walks.
//!
//! The test fills three chain vectors:
//!
//! - +624: for an open loop, the computing chain at the start and the one at the end of the loop.
//! - +616: each chain of computing edges that can scale along one direction
//!   (`determine_anisotropic_edge_chain_from_edge`, 0x82c2e0).
//! - +608: each chain of computing edges (`determine_edge_chain_for_anisotropic_compute_from_edge`, 0x82c5f0). The
//!   compute (`anisotropic_compute`, 0x8409b0) scales these chains.
//!
//! The result is `true` (the case 3) if +616 or +624 holds a chain. Then `resolvable` (0x83fe10) initialises the
//! solver +672 and one dependee solver for each chain of +608 (the array +632).
//!
//! # The port
//!
//! A chain is a pair of indices into the internal edges. The flag words of the edges are sets of indices. The byte
//! +72 of an edge (`scales_anisotropically`) is 0 for each edge that the port has: `store_hub_gnode_data` stops for
//! a regenerated parametric curve that is not a spline, which is the only edge that gets a value.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::loops::Edge;
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::nodes::GNode;

/// An edge chain: the indices of its first and its last internal edge.
pub type EdgeChain = (usize, usize);

/// The g node `g` of an edge that the original reads with no null test.
///
/// # Panics
///
/// For `None`: the original reads a null g node.
fn need(g: Option<Id<GNode>>, function: &str, address: u32) -> Id<GNode> {
    g.unwrap_or_else(|| {
        not_ported(
            &format!("{function} of an edge with no start or end point (the original reads a null g node)"),
            address,
        )
    })
}

impl<F: Application> System<F> {
    /// `DCM2_pgm_loop_hub_g_node::anisotropically_resolvable(F)` (0x835320) of the hub `hub`, with F the flag of the
    /// computing g nodes (`computing`). O(e·b) in the edges and the bonds of the chain solvers.
    ///
    /// 1. The solvers of the array +632 go, the three chain vectors become empty, and the case is 0. No edge gives
    ///    `false`.
    /// 2. An open loop (+392 of the loop node is 0): the first edge, if its start is computing, gives a chain of +624:
    ///    with a computing curve, the edge and the next edges while their starts and curves are computing (to the
    ///    first edge with an end that is not computing); with a fixed line, the edge only. The last edge, if a walk
    ///    did not flag it and its end is computing, gives the same chain backward.
    /// 3. The edges of the chains of +624 get a flag. Each other edge gives a chain of +616 if
    ///    [`Self::anisotropic_edge_chain_from_edge`] finds one.
    /// 4. With no chain in +616 and +624, `false`. Else each edge with no flag of a new walk gives a chain of +608
    ///    ([`Self::compute_edge_chain_from_edge`]), the case is 3, and the result is `true`.
    pub(super) fn anisotropically_resolvable(&mut self, hub: Id<GNode>, computing: &HashSet<Id<GNode>>) -> bool {
        const NAME: &str = "anisotropically_resolvable";
        let old = std::mem::take(&mut self.hub_data_mut(hub).chain_solvers);
        for solver in old {
            self.drop_dependee_solver(solver);
        }
        {
            let data = self.hub_data_mut(hub);
            data.compute_chains.clear();
            data.scale_chains.clear();
            data.end_chains.clear();
            data.case = 0;
        }
        let edges = self.hub_data(hub).internal_edges.clone();
        let n = edges.len();
        if n == 0 {
            return false;
        }
        let f = |g: Option<Id<GNode>>| computing.contains(&need(g, NAME, 0x83_5320));
        let mut end_chains: Vec<EdgeChain> = Vec::new();
        let closed = self.pgm.nodes[self.hub_data(hub).loop_node].closed;
        if !closed {
            let mut flag: HashSet<usize> = HashSet::new();
            flag.insert(0);
            let first = &edges[0];
            if f(first.start) {
                let curve = need(first.curve, NAME, 0x83_5320);
                if computing.contains(&curve) {
                    let mut last = 0;
                    if f(first.end) {
                        let mut next = self.hub_edge_next(hub, 0);
                        while let Some(j) = next {
                            if !flag.insert(j) || !f(edges[j].start) || !f(edges[j].curve) {
                                break;
                            }
                            last = j;
                            if !f(edges[j].end) {
                                break;
                            }
                            next = self.hub_edge_next(hub, j);
                        }
                    }
                    end_chains.push((0, last));
                } else if self.geometry(curve).kind == GeometryKind::LINE {
                    end_chains.push((0, 0));
                }
            }
            let l = n - 1;
            if flag.insert(l) && f(edges[l].end) {
                let curve = need(edges[l].curve, NAME, 0x83_5320);
                let start = if computing.contains(&curve) {
                    let mut start = l;
                    if f(edges[l].start) {
                        let mut prev = self.hub_edge_prev(hub, l);
                        while let Some(j) = prev {
                            if !flag.insert(j) || !f(edges[j].end) || !f(edges[j].curve) {
                                break;
                            }
                            start = j;
                            if !f(edges[j].start) {
                                break;
                            }
                            prev = self.hub_edge_prev(hub, j);
                        }
                    }
                    Some(start)
                } else {
                    (self.geometry(curve).kind == GeometryKind::LINE).then_some(l)
                };
                if let Some(start) = start {
                    end_chains.push((start, l));
                }
            }
        }
        let mut flag: HashSet<usize> = HashSet::new();
        for &chain in &end_chains {
            flag.extend(self.chain_edges(hub, chain));
        }
        let mut scale_chains: Vec<EdgeChain> = Vec::new();
        for i in 0..n {
            if !flag.contains(&i)
                && let Some(chain) = self.anisotropic_edge_chain_from_edge(hub, &edges, i, &mut flag, computing)
            {
                scale_chains.push(chain);
            }
        }
        let found = !end_chains.is_empty() || !scale_chains.is_empty();
        {
            let data = self.hub_data_mut(hub);
            data.end_chains = end_chains;
            data.scale_chains = scale_chains;
        }
        if !found {
            return false;
        }
        let mut flag: HashSet<usize> = HashSet::new();
        let mut compute_chains: Vec<EdgeChain> = Vec::new();
        for i in 0..n {
            if !flag.contains(&i)
                && let Some(chain) = self.compute_edge_chain_from_edge(hub, &edges, i, &mut flag, computing)
            {
                compute_chains.push(chain);
            }
        }
        let data = self.hub_data_mut(hub);
        data.compute_chains = compute_chains;
        data.case = 3;
        true
    }

    /// The edges of the chain `chain` (`DCM2_pgm_edge_chain::set_edge_flag`, 0x829c80): from the first edge along the
    /// links to the last. O(e).
    pub(super) fn chain_edges(&self, hub: Id<GNode>, chain: EdgeChain) -> Vec<usize> {
        let (first, last) = chain;
        let mut out = vec![first];
        let mut i = first;
        while i != last {
            match self.hub_edge_next(hub, i) {
                Some(j) => {
                    out.push(j);
                    i = j;
                }
                None => break,
            }
        }
        out
    }

    /// `DCM2_pgm_loop_hub_g_node::determine_anisotropic_edge_chain_from_edge(edge, &chain, E, F)` (0x82c2e0) of the
    /// edge `i`: the edge gets the flag E. With a computing curve, the chain goes backward while the start is
    /// computing (each edge before with a computing end and curve, to an edge with a fixed start) and forward while the
    /// end is computing. Each walk stops at an edge with E. A chain of two or more edges is the result. One edge is
    /// the result for the curve types 2, 3, 4, 6, and 12. O(e).
    ///
    /// # Panics
    ///
    /// For a spline: the test of its control points (slots 51 and 141 of its node data) has no port.
    fn anisotropic_edge_chain_from_edge(
        &self,
        hub: Id<GNode>,
        edges: &[Edge],
        i: usize,
        flag: &mut HashSet<usize>,
        computing: &HashSet<Id<GNode>>,
    ) -> Option<EdgeChain> {
        const NAME: &str = "determine_anisotropic_edge_chain_from_edge";
        let f = |g: Option<Id<GNode>>| computing.contains(&need(g, NAME, 0x82_c2e0));
        flag.insert(i);
        if !f(edges[i].curve) {
            return None;
        }
        let (mut first, mut last) = (i, i);
        if f(edges[i].start) {
            let mut prev = self.hub_edge_prev(hub, i);
            while let Some(j) = prev {
                if !flag.insert(j) || !f(edges[j].end) || !f(edges[j].curve) {
                    break;
                }
                first = j;
                if !f(edges[j].start) {
                    break;
                }
                prev = self.hub_edge_prev(hub, j);
            }
        }
        if f(edges[i].end) {
            let mut next = self.hub_edge_next(hub, i);
            while let Some(j) = next {
                if !flag.insert(j) || !f(edges[j].start) || !f(edges[j].curve) {
                    break;
                }
                last = j;
                if !f(edges[j].end) {
                    break;
                }
                next = self.hub_edge_next(hub, j);
            }
        }
        if first != last {
            return Some((first, last));
        }
        let curve = need(edges[first].curve, NAME, 0x82_c2e0);
        match self.geometry(curve).kind.0 {
            2..=4 | 6 | 12 => Some((first, first)),
            5 => not_ported(
                "the control point test of a spline edge in determine_anisotropic_edge_chain_from_edge",
                0x82_c2e0,
            ),
            _ => None,
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::determine_edge_chain_for_anisotropic_compute_from_edge(edge, &chain, E, F)`
    /// (0x82c5f0) of the edge `i`: the edge gets the flag E. With a computing curve, the chain goes backward while the
    /// start is computing and forward while the end is computing, as in [`Self::anisotropic_edge_chain_from_edge`],
    /// and each chain is the result. O(e).
    fn compute_edge_chain_from_edge(
        &self,
        hub: Id<GNode>,
        edges: &[Edge],
        i: usize,
        flag: &mut HashSet<usize>,
        computing: &HashSet<Id<GNode>>,
    ) -> Option<EdgeChain> {
        const NAME: &str = "determine_edge_chain_for_anisotropic_compute_from_edge";
        let f = |g: Option<Id<GNode>>| computing.contains(&need(g, NAME, 0x82_c5f0));
        flag.insert(i);
        if !f(edges[i].curve) {
            return None;
        }
        let (mut first, mut last) = (i, i);
        if f(edges[i].start) {
            let mut prev = self.hub_edge_prev(hub, i);
            while let Some(j) = prev {
                if !flag.insert(j) || !f(edges[j].end) || !f(edges[j].curve) {
                    break;
                }
                first = j;
                if !f(edges[j].start) {
                    break;
                }
                prev = self.hub_edge_prev(hub, j);
            }
        }
        if f(edges[i].end) {
            let mut next = self.hub_edge_next(hub, i);
            while let Some(j) = next {
                if !flag.insert(j) || !f(edges[j].start) || !f(edges[j].curve) {
                    break;
                }
                last = j;
                if !f(edges[j].end) {
                    break;
                }
                next = self.hub_edge_next(hub, j);
            }
        }
        Some((first, last))
    }

    /// `DCM2_pgm_loop_hub_g_node::initialise_anisotropic_dependee_solver_for_chain(chain, F)` (0x833510): a new
    /// dependee solver with `initialise(supporting, computing)`. A `true` result appends it to the array +632, else
    /// it goes again. O(n log n) in the copies.
    ///
    /// The supporting stack holds the start of the first edge and the end of the last edge (one time each). For an
    /// open loop, the start of the first edge of the loop goes only if it is not computing, and the same for the end
    /// of the last edge of the loop. The computing stack holds the start, the curve, and the end of each edge of the
    /// chain, one time each and not the supporting nodes.
    pub(super) fn initialise_chain_dependee_solver(
        &mut self,
        hub: Id<GNode>,
        chain: EdgeChain,
        computing: &HashSet<Id<GNode>>,
    ) -> bool {
        const NAME: &str = "initialise_anisotropic_dependee_solver_for_chain";
        let (first, last) = chain;
        let edges = self.hub_data(hub).internal_edges.clone();
        let n = edges.len();
        let closed = self.pgm.nodes[self.hub_data(hub).loop_node].closed;
        let start = need(edges[first].start, NAME, 0x83_3510);
        let end = need(edges[last].end, NAME, 0x83_3510);
        let mut flag: HashSet<Id<GNode>> = HashSet::new();
        let mut supporting = Vec::new();
        if closed || first != 0 || !computing.contains(&start) {
            flag.insert(start);
            supporting.push(start);
        }
        if !flag.contains(&end) && (closed || last != n - 1 || !computing.contains(&end)) {
            flag.insert(end);
            supporting.push(end);
        }
        let mut chain_nodes = Vec::new();
        for i in self.chain_edges(hub, chain) {
            let e = edges[i];
            for g in [e.start, e.curve, e.end].into_iter().flatten() {
                if flag.insert(g) {
                    chain_nodes.push(g);
                }
            }
        }
        let id = self.new_dependee_solver(hub);
        let result = self.dependee_solver_initialise_stacks(id, &supporting, &chain_nodes);
        if result {
            self.hub_data_mut(hub).chain_solvers.push(id);
        } else {
            self.drop_dependee_solver(id);
        }
        result
    }
}
