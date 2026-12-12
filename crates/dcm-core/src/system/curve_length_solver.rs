//! `DCM2_curve_length_solver` (0x68 bytes, constructor 0x323b20) of a possibly scalable curve length solve object, and
//! its `DCM2_curve_length_dependee` objects (0x278 bytes, constructor 0x328870): the path of `initialise` (0x32a070)
//! that `DCM2_curve_length_solve_object::resolvable` (0x2f5470) and `resolve` (0x2f38f0) take (task C.1ph).
//!
//! The solver keeps the conditions of the dependee data of the curve (`DCM2_cl_dependee_data`, 0x35a880): for a
//! spline, one condition for each interpolation condition, with the bond of its DEPENDENCE (+152), its type (+64),
//! and its parameter (+72). `depg` of a condition is the g node at the other end of the bond. The first and the last
//! conditions of a type 0 or 1 (+80 and +84) must differ.
//!
//! `initialise_dependees` (0x328d20) makes one dependee for each group of conditions whose g nodes connect through
//! identity bonds, COINCIDENT bonds of a point and a line, and renormalised DISTANCE bonds of two points. Each dependee
//! then analyses its graph (`analyse_graph`, 0x328390): the fixed or dragged members, the external bonds, the
//! positional constraint, and the independence of the members.
//!
//! The solve of the dependees (`DCM2_curve_length_solver::solve`, 0x328160) is a named stop in `compute` (0x2f3b80).
//! The original keeps the dependee data at +376 of the curve until the next `initialise` of the g node. The port makes
//! the conditions again for each solver, from the same interpolation conditions.
//!
//! Measured with `gdb` in the feat session of the seed 3505 (each `resolvable` and `resolve`): `initialise` gives 4,
//! with four dependees of one point each, the first condition 0 and the last condition 3 (the dependees 0 and 3). The
//! dependee 0 has a fixed point and the byte +256, and the dependees 0 and 3 have the bytes +568 and +569.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;

/// The type bits of the sets (0x4000380): the set types 7 thru 9 and the type 26.
const SET_BITS: u32 = 0x0400_0380;

/// The status 11 (resolved) of an s node.
const RESOLVED: i32 = 11;

/// One condition of a `DCM2_cl_dependee_data` (24 bytes): the bond (+0), the type (+8), and the parameter (+16).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DependeeCondition {
    /// The bond on the curve of the DEPENDENCE of the condition, or `None`
    pub bond: Option<Id<Bond>>,
    /// The type of the interpolation condition (`DCM_bs_itype`)
    pub kind: i32,
    /// The parameter of the condition on the curve
    pub parameter: f64,
}

/// A `DCM2_curve_length_dependee`: the data that `analyse_graph` (0x328390) gives. The names give the offsets.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Dependee {
    /// The bonds of the h node vector (+48): the stack of `initialise_dependees` from its top
    pub bonds: Vec<Id<Bond>>,
    /// The indexes of the conditions of the dependee (+288, the count +284)
    pub conditions: Vec<usize>,
    /// The parameters of the conditions (+424)
    pub parameters: Vec<f64>,
    /// The start g node (+240)
    pub start: Option<Id<GNode>>,
    /// The end g node (+248)
    pub end: Option<Id<GNode>>,
    /// The byte +256: the analysis cannot use the dependee
    pub unusable: bool,
    /// The byte +257: `collect_fixed_or_dragged` writes 0
    pub byte_257: bool,
    /// The fixed or dragged point (+264)
    pub fixed_point: Option<Id<GNode>>,
    /// The fixed or dragged line (+272)
    pub fixed_line: Option<Id<GNode>>,
    /// The byte +280: one condition with one or two external constraints
    pub byte_280: bool,
    /// The byte +568: the first condition of a type 0 or 1 is the first or the last condition of the solver
    pub first_end: bool,
    /// The byte +569: the last condition of a type 0 or 1 is the first or the last condition of the solver
    pub last_end: bool,
    /// The byte +570: the result of `analyse_independence`, or the byte +256
    pub independent: bool,
}

/// A `DCM2_curve_length_solver` after `initialise_dependees` (0x328d20).
#[derive(Clone, Debug, PartialEq)]
pub struct CurveLengthSolver {
    /// The first condition of a type 0 or 1 (+80)
    pub first: usize,
    /// The last condition of a type 0 or 1 (+84)
    pub last: usize,
    /// The dependee of the first condition (+88), or `None`
    pub first_dependee: Option<usize>,
    /// The dependee of the last condition (+92), or `None`
    pub last_dependee: Option<usize>,
    /// The dependees (+48, the count +40)
    pub dependees: Vec<Dependee>,
}

/// The flags of an auto reset flag of the original: one set for the g nodes and one for the d nodes.
#[derive(Default)]
struct Flag {
    /// The g nodes with the flag
    g: HashSet<Id<GNode>>,
    /// The d nodes with the flag
    d: HashSet<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// Return `true` if the geometry type of `g` is a point or a line: the unsigned compare `type <= 1`. O(1).
    fn point_or_line(&self, g: Id<GNode>) -> bool {
        matches!(self.geometry(g).kind, GeometryKind::POINT | GeometryKind::LINE)
    }

    /// Return `true` if `g` has a set type bit (0x4000380). O(1).
    fn set_type(&self, g: Id<GNode>) -> bool {
        self.geometry(g).type_bit & SET_BITS != 0
    }

    /// The members of the set `g` from the head of the list, if slot 228 (`set_gnode`) of `g` gives `g`: a set of the
    /// application. Else `None`. O(m).
    fn set_gnode_members(&self, g: Id<GNode>) -> Option<Vec<Id<GNode>>> {
        self.is_app_set(g).then(|| self.set_members(g))
    }

    /// The pair of the bond `h`. O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no pair.
    fn pair_bond(&self, h: Id<Bond>) -> Id<Bond> {
        self.bonds[h].pair.expect("each bond of a d node has a pair (+64)")
    }

    /// `DCM2_d_node::dependent` (0x795270): the g node of the first bond of `d`. O(1).
    fn first_bond_node(&self, d: Id<DNode>) -> Id<GNode> {
        self.bonds[self.d_nodes[d].bonds[0]].g_node
    }

    /// The conditions of `DCM2_g_node::dependee_data()` (0x35ad00, `DCM2_cl_dependee_data::initialise`, 0x35a880) of
    /// the curve `curve`: for a spline, one condition for each interpolation condition of the list, in the sequence
    /// of the list. O(n) in the conditions.
    ///
    /// # Panics
    ///
    /// For a parametric curve of the application (the DEPENDENCE bonds and the COINCIDENT parameters of the type 4,
    /// sorted with `dependee_sort_fn`): task C.1nd.
    fn cl_dependee_conditions(&self, curve: Id<GNode>) -> Vec<DependeeCondition> {
        match self.geometry(curve).kind {
            GeometryKind::SPLINE => self
                .spline(curve)
                .conditions
                .iter()
                .map(|c| DependeeCondition {
                    bond: c.dependence,
                    kind: c.kind,
                    parameter: c.parameter,
                })
                .collect(),
            kind => panic!(
                "DCM2_cl_dependee_data::initialise (0x35a880) of the curve type {} comes with task C.1nd",
                kind.0
            ),
        }
    }

    /// `DCM2_cl_dependee_data::depg(i)` (0x35ac90): the g node at the other end of the bond of the condition, or
    /// `None` for a condition with no bond. O(1).
    fn cl_depg(&self, c: &DependeeCondition) -> Option<Id<GNode>> {
        c.bond.map(|h| self.other_node(h))
    }

    /// `DCM2_curve_length_solver::initialise()` (0x32a070) of a new solver of the curve length d node `d`: the code
    /// and the solver. O(n·(g + b)) in the conditions, the g nodes, and the bonds.
    ///
    /// `initialise_dependees` ([`Self::cl_initialise_dependees`]) with no result gives the code 0. Else, with no
    /// dependee, the code is 1. Else, from the bytes of the dependees: a byte +257 gives 2, a dependee with no byte
    /// +256 gives 4, or 3 if a dependee has the byte +280, and else the code is 1. The three arrays of the solver
    /// (+56, +64, and +72) are zero, and the port does not keep them.
    pub(crate) fn cl_solver_initialise(&self, d: Id<DNode>) -> (i32, Option<CurveLengthSolver>) {
        let Some(solver) = self.cl_initialise_dependees(d) else {
            return (0, None);
        };
        if solver.dependees.is_empty() {
            return (1, Some(solver));
        }
        let usable = solver.dependees.iter().any(|x| !x.unusable);
        let byte_280 = solver.dependees.iter().any(|x| x.byte_280);
        let byte_257 = solver.dependees.iter().any(|x| x.byte_257);
        let code = if byte_257 {
            2
        } else if usable {
            4 - i32::from(byte_280)
        } else {
            1
        };
        (code, Some(solver))
    }

    /// `DCM2_curve_length_solver::initialise_dependees()` (0x328d20) of a solver of the curve length d node `d`: the
    /// solver, or `None` for the result `false`. O(n·(g + b)) in the conditions, the g nodes, and the bonds.
    ///
    /// 1. A spline with a dependence (+40 of the node data) other than 1 gives `false`. The conditions of the dependee
    ///    data must have a first condition f and a last condition l of a type 0 or 1, with f < l.
    /// 2. The flag A goes on the g node of each condition that a dependee takes. For each condition c that is not of
    ///    the type 6, with a g node G with no flag A: the walk from slot 62 of G (`original`) puts the flag C on each
    ///    node that it reaches and the flag B on its graph node. Each active bond (the count +16) of a node goes on
    ///    when its d node has the identity bit (bit 0 of +296), or is a COINCIDENT of a point and a line, or is a
    ///    renormalised (slot 82) DISTANCE of two points. Such a bond to a node with no flag C pushes the bond and its
    ///    pair onto the bond stack, and the node onto the walk stack. An identity bond of a point to a node in another
    ///    set stops if a member of that set (with another identity class) has a d node of the type 15 or 24 whose
    ///    dependent is not the curve. Slot 228 of the graph node (the set) gets the flag C and pushes its members with
    ///    no flag C. The walk takes the top of the walk stack next.
    /// 3. The conditions from c: each g node with no flag A, at c or with the flag B on its graph node, pushes the pair
    ///    of the bond of the condition, gets the flag A, and its index goes into the list. The g node of f or of l
    ///    with the identity class of this node pushes the first bond (+120) of `d` or its pair and gets the flag A. A
    ///    flag A on it already ends the walk, and the result becomes `false`.
    /// 4. A bond stack that is not empty makes a dependee ([`Self::cl_dependee`]).
    /// 5. The result is `true` if the g nodes of f and of l have the flag A, and no walk ended in step 3.
    ///
    /// # Panics
    ///
    /// For a condition f or l with no bond, and for the panics of [`Self::cl_dependee_conditions`].
    fn cl_initialise_dependees(&self, d: Id<DNode>) -> Option<CurveLengthSolver> {
        let curve = self.first_bond_node(d);
        if self.geometry(curve).kind == GeometryKind::SPLINE && self.spline(curve).dependence != 1 {
            return None;
        }
        let conditions = self.cl_dependee_conditions(curve);
        let n = conditions.len();
        let low = |i: usize| u32::try_from(conditions[i].kind).is_ok_and(|k| k <= 1);
        let first = (0..n).find(|&i| low(i))?;
        let last = (0..n).rev().find(|&i| low(i)).unwrap_or(first);
        if first >= last {
            return None;
        }
        let depg = |i: usize| {
            self.cl_depg(&conditions[i])
                .expect("depg of the first and the last condition of the curve length solver")
        };
        let (first_g, last_g) = (depg(first), depg(last));
        let h1 = self.d_nodes[d].bonds[0];
        let mut solver = CurveLengthSolver {
            first,
            last,
            first_dependee: None,
            last_dependee: None,
            dependees: Vec::new(),
        };
        let mut flag_a: HashSet<Id<GNode>> = HashSet::new();
        let mut complete = true;
        for c in 0..n {
            if conditions[c].kind == 6 {
                continue;
            }
            let Some(g0) = self.cl_depg(&conditions[c]) else {
                continue;
            };
            if flag_a.contains(&g0) {
                continue;
            }
            let mut flag_b: HashSet<Id<GNode>> = HashSet::new();
            let mut stack: Vec<Id<Bond>> = Vec::new();
            self.cl_connected_walk(curve, self.split_original(g0), &mut flag_b, &mut stack);
            let mut indexes = Vec::new();
            for (c3, condition) in conditions.iter().enumerate().skip(c) {
                let Some(g) = self.cl_depg(condition) else {
                    continue;
                };
                if flag_a.contains(&g) || !(c3 == c || flag_b.contains(&self.graph_node(g))) {
                    continue;
                }
                let bond = condition.bond.expect("a condition with a g node has a bond");
                stack.push(self.pair_bond(bond));
                flag_a.insert(g);
                indexes.push(c3);
                if c3 == first {
                    solver.first_dependee = Some(solver.dependees.len());
                }
                if c3 == last {
                    solver.last_dependee = Some(solver.dependees.len());
                }
                let class = self.g_nodes[g].identity_class;
                let same = |x: Id<GNode>| {
                    x != g && self.g_nodes[x].identity_class > 0 && self.g_nodes[x].identity_class == class
                };
                if same(first_g) {
                    if flag_a.contains(&first_g) {
                        complete = false;
                        break;
                    }
                    stack.push(h1);
                    flag_a.insert(first_g);
                }
                if same(last_g) {
                    if flag_a.contains(&last_g) {
                        complete = false;
                        break;
                    }
                    stack.push(self.pair_bond(h1));
                    flag_a.insert(last_g);
                }
            }
            if !stack.is_empty() {
                let dependee = self.cl_dependee(d, &conditions, &stack, &indexes, first, last);
                solver.dependees.push(dependee);
            }
        }
        (flag_a.contains(&first_g) && complete && flag_a.contains(&last_g)).then_some(solver)
    }

    /// The walk of step 2 of [`Self::cl_initialise_dependees`] from the node `start` (`original` of the g node of the
    /// condition). `flag_b` gets the graph nodes, and `stack` the bonds in push order. O(g + b) in the nodes and the
    /// bonds that the walk reaches.
    fn cl_connected_walk(
        &self,
        curve: Id<GNode>,
        start: Id<GNode>,
        flag_b: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        let mut flag_c: HashSet<Id<GNode>> = HashSet::new();
        // The walk stack of the original grows downward: the next node is the newest push.
        let mut walk: Vec<Id<GNode>> = Vec::new();
        let mut v = start;
        loop {
            if flag_c.insert(v) {
                let graph = self.graph_node(v);
                flag_b.insert(graph);
                for h in self.active_bonds(v) {
                    let other = self.other_node(h);
                    if self.cl_walk_bond(curve, h) && !flag_c.contains(&other) {
                        stack.push(h);
                        stack.push(self.pair_bond(h));
                        walk.push(other);
                    }
                }
                if let Some(members) = self.set_gnode_members(graph)
                    && flag_c.insert(graph)
                {
                    walk.extend(members.into_iter().filter(|m| !flag_c.contains(m)));
                }
            }
            match walk.pop() {
                Some(next) => v = next,
                None => break,
            }
        }
    }

    /// Return `true` if the walk of [`Self::cl_connected_walk`] goes on through the bond `h` (the decompiled lines 321
    /// thru 357 and 464 thru 508 of 0x328d20). O(m·b) in the members of a set and their bonds.
    fn cl_walk_bond(&self, curve: Id<GNode>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let here = self.bonds[h].g_node;
        let other = self.other_node(h);
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        if self.d_nodes[d].flags & 1 != 0 {
            if kind(here) != GeometryKind::POINT {
                return true;
            }
            let (a, b) = (self.graph_node(here), self.graph_node(other));
            if a == b {
                return true;
            }
            let Some(members) = self.set_gnode_members(b) else {
                return true;
            };
            let class = self.g_nodes[here].identity_class;
            let dk = self.d_nodes[d].kind.0;
            for m in members {
                let mc = self.g_nodes[m].identity_class;
                if mc > 0 && mc == class {
                    continue;
                }
                // The loop of the original reads the d node of `h` for each bond of the member.
                if !self.active_bonds(m).is_empty() && matches!(dk, 15 | 24) && self.first_bond_node(d) != curve {
                    return false;
                }
            }
            return true;
        }
        match self.d_nodes[d].kind.0 {
            6 => matches!(
                (kind(here), kind(other)),
                (GeometryKind::POINT, GeometryKind::LINE) | (GeometryKind::LINE, GeometryKind::POINT)
            ),
            0 => self.d_renormalised(d) && kind(here) == GeometryKind::POINT && kind(other) == GeometryKind::POINT,
            _ => false,
        }
    }

    /// The constructor of `DCM2_curve_length_dependee(d, stack, count, indexes, first, last, …)` (0x328870), with its
    /// `initialise(first, last)` (0x328700). O(c + (g + b)·b) in the conditions, the nodes, and the bonds.
    ///
    /// The bonds (+48) are the stack from its top. Then `set_start_and_end_gnodes` (0x3213c0), the bytes +568 and +569,
    /// the parameters of the conditions (+424), and `analyse_graph` ([`Self::cl_analyse_graph`]).
    fn cl_dependee(
        &self,
        d: Id<DNode>,
        conditions: &[DependeeCondition],
        stack: &[Id<Bond>],
        indexes: &[usize],
        first: usize,
        last: usize,
    ) -> Dependee {
        let mut x = Dependee {
            bonds: stack.iter().rev().copied().collect(),
            conditions: indexes.to_vec(),
            ..Dependee::default()
        };
        let depg = |i: usize| {
            self.cl_depg(&conditions[i])
                .expect("a condition of a dependee has a g node")
        };
        let kind = |g: Id<GNode>| self.geometry(g).kind;
        // `set_start_and_end_gnodes`: a point comes before a line.
        for &i in indexes {
            let g = depg(i);
            match x.start {
                None => x.start = Some(g),
                Some(s) if kind(s) == GeometryKind::LINE && kind(g) == GeometryKind::POINT => x.start = Some(g),
                Some(_) => {}
            }
        }
        let start = x.start;
        for &i in indexes.iter().rev() {
            let g = depg(i);
            let class = self.g_nodes[g].identity_class;
            if let Some(s) = start
                && class > 0
                && class == self.g_nodes[s].identity_class
            {
                continue;
            }
            match x.end {
                None => x.end = Some(g),
                Some(e) if kind(e) == GeometryKind::LINE && kind(g) == GeometryKind::POINT => x.end = Some(g),
                Some(_) => {}
            }
        }
        if x.end.is_none() {
            x.end = x.start;
        }
        let low = |i: usize| u32::try_from(conditions[i].kind).is_ok_and(|k| k <= 1);
        if let Some(&i) = indexes.iter().find(|&&i| low(i)) {
            x.first_end = i == first || i == last;
        }
        if let Some(&i) = indexes.iter().rev().find(|&&i| low(i)) {
            x.last_end = i == first || i == last;
        }
        x.parameters = indexes.iter().map(|&i| conditions[i].parameter).collect();
        self.cl_analyse_graph(d, &mut x);
        x
    }

    /// `DCM2_curve_length_dependee::analyse_graph()` (0x328390). O((g + b)·b) in the nodes and the bonds.
    ///
    /// 1. `collect_members` (0x321010): the graph node of each point or line of the bonds (+48), once, with the flag X.
    /// 2. `collect_fixed_or_dragged` (0x31fb00) of the members from the top: [`Self::cl_fixed_or_dragged`].
    /// 3. The fixed or dragged nodes from the top: a second one, or one that is not a point and not a line on a start
    ///    that is not a point, makes the byte +256. A point goes to +264, a line to +272.
    /// 4. The external bonds of each member from the top (of each member of a set):
    ///    `collect_external_bonds_on_gnode` (0x328170) with the flag X.
    /// 5. `analyse_external_bonds`, `analyse_positional_constraint`, and, with no byte +256, `analyse_independence`
    ///    of the members. The byte +570 is the byte +256, or the result of the independence.
    fn cl_analyse_graph(&self, d: Id<DNode>, x: &mut Dependee) {
        let curve = self.first_bond_node(d);
        let mut flag = Flag::default();
        let mut members: Vec<Id<GNode>> = Vec::new();
        for &h in &x.bonds {
            let g = self.bonds[h].g_node;
            if !self.point_or_line(g) {
                continue;
            }
            let graph = self.graph_node(g);
            if flag.g.insert(graph) {
                members.push(graph);
            }
        }
        let fixed = self.cl_fixed_or_dragged(&members, x);
        for &g in fixed.iter().rev() {
            if x.unusable {
                break;
            }
            if x.fixed_point.is_some() || x.fixed_line.is_some() {
                x.unusable = true;
                continue;
            }
            let start_not_point = x.start.is_some_and(|s| self.geometry(s).kind != GeometryKind::POINT);
            match self.geometry(g).kind {
                GeometryKind::POINT => x.fixed_point = Some(g),
                GeometryKind::LINE if start_not_point => x.fixed_line = Some(g),
                _ => x.unusable = true,
            }
        }
        let mut external: Vec<Id<Bond>> = Vec::new();
        for &m in members.iter().rev() {
            if self.set_type(m) {
                for member in self.set_members(m) {
                    self.cl_collect_external_bonds(curve, member, &mut external, &mut flag);
                }
            } else {
                self.cl_collect_external_bonds(curve, m, &mut external, &mut flag);
            }
        }
        self.cl_analyse_external_bonds(curve, &external, x);
        self.cl_analyse_positional_constraint(x);
        x.independent = x.unusable || self.cl_analyse_independence(curve, &members);
    }

    /// `DCM2_curve_length_dependee::collect_fixed_or_dragged(members, out)` (0x31fb00): the byte +257 becomes 0, and
    /// each member from the top goes onto the result in push order. O(m) in the members of the sets.
    ///
    /// A set (the type bits 0x4000380) goes on if it is fixed (+140 is 0) or dragged directly, and then each member of
    /// its list that is not resolved (status 11) and is fixed or dragged directly. Another node goes on if it is fixed
    /// or dragged directly.
    fn cl_fixed_or_dragged(&self, members: &[Id<GNode>], x: &mut Dependee) -> Vec<Id<GNode>> {
        x.byte_257 = false;
        let held = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0 || self.being_dragged_directly(g, false);
        let mut out = Vec::new();
        for &g in members.iter().rev() {
            if self.set_type(g) {
                if held(g) {
                    out.push(g);
                }
                for m in self.set_members(g) {
                    if self.s_status(m) != RESOLVED && held(m) {
                        out.push(m);
                    }
                }
            } else if held(g) {
                out.push(g);
            }
        }
        out
    }

    /// `DCM2_curve_length_dependee::collect_external_bonds_on_gnode(g, stack, flag)` (0x328170): each active bond of
    /// `g` whose d node has no flag, whose other node is not the curve, and whose other graph node has no flag, goes
    /// onto the stack, and its d node gets the flag. O(b) in the bonds of `g`.
    fn cl_collect_external_bonds(&self, curve: Id<GNode>, g: Id<GNode>, stack: &mut Vec<Id<Bond>>, flag: &mut Flag) {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if flag.d.contains(&d) {
                continue;
            }
            let other = self.other_node(h);
            if other == curve || flag.g.contains(&self.graph_node(other)) {
                continue;
            }
            stack.push(h);
            flag.d.insert(d);
        }
    }

    /// `count_external_bonds(g, curve, from, …)` (0x31f460): the constraints of the active bonds of `g` other than
    /// `from` and the bonds to the curve. O(b) in the bonds that the walk reaches.
    ///
    /// A member of a set gives 3. A bond to a fixed or dragged node gives 3, and so does a d node of the type 15 or
    /// 24 whose dependent is not the curve (the others count nothing). A bond with the identity bit counts the bonds of
    /// its other node (from its pair). Each other d node: a minimum (slot 122) or a CURVE_LENGTH gives 3, else its rows
    /// count, and a sum of more than 2 is the result.
    fn cl_count_external_bonds(&self, g: Id<GNode>, curve: Id<GNode>, from: Id<Bond>) -> i32 {
        if self.my_set(g).is_some() {
            return 3;
        }
        let mut sum = 0;
        for h in self.active_bonds(g) {
            if h == from {
                continue;
            }
            let d = self.bonds[h].d_node;
            let other = self.other_node(h);
            if other == curve {
                continue;
            }
            if self.g_nodes[other].fixed.0 == 0 || self.being_dragged_directly(other, false) {
                return 3;
            }
            let kind = self.d_nodes[d].kind.0;
            if matches!(kind, 15 | 24) {
                if self.first_bond_node(d) != curve {
                    return 3;
                }
                continue;
            }
            if self.d_nodes[d].flags & 1 == 0 {
                if self.is_a_minimum(d) || kind == 25 {
                    return 3;
                }
                sum += self.d_nodes[d].rows;
                if sum > 2 {
                    return sum;
                }
            } else {
                sum += self.cl_count_external_bonds(other, curve, self.pair_bond(h));
            }
        }
        sum
    }

    /// `DCM2_curve_length_dependee::analyse_external_bonds(stack)` (0x320150) with the external bonds `external` in
    /// push order (the walks take them from the top). O(b) in the bonds.
    ///
    /// 1. With no byte +256 and no fixed point (+264): the freedoms r = 3 less the constraints of the external bonds
    ///    on points and lines (the rows of the d node, or [`Self::cl_count_external_bonds`] of an identity bond), from
    ///    the top, while r > 0. Else r = 0.
    /// 2. The bonds from the top, up to the byte +256: a point with the identity class of the fixed point (or the
    ///    first point) becomes the fixed point (with no fixed line), a line with the class of the fixed line (or the
    ///    first line) becomes the fixed line (with no fixed point), and each other node makes the byte +256.
    /// 3. One condition: with a fixed point, a start point makes the byte +256, and so does a fixed line with a start
    ///    line. Then r of 1 or 2 makes the byte +280 and clears the fixed point and the byte +256. With no fixed
    ///    point, a fixed line with a start line makes the byte +256.
    /// 4. More conditions: a fixed point with r of 1 or 2 makes the byte +280 and clears the fixed point and the byte
    ///    +256.
    fn cl_analyse_external_bonds(&self, curve: Id<GNode>, external: &[Id<Bond>], x: &mut Dependee) {
        let from_top: Vec<Id<Bond>> = external.iter().rev().copied().collect();
        let mut r = 0;
        if !x.unusable && x.fixed_point.is_none() {
            r = 3;
            for &h in &from_top {
                let g = self.bonds[h].g_node;
                if self.point_or_line(g) {
                    let d = self.bonds[h].d_node;
                    if self.d_nodes[d].flags & 1 != 0 {
                        let pair = self.pair_bond(h);
                        r -= self.cl_count_external_bonds(self.bonds[pair].g_node, curve, pair);
                    } else {
                        r -= self.d_nodes[d].rows;
                    }
                }
                if r <= 0 {
                    break;
                }
            }
        }
        for &h in &from_top {
            if x.unusable {
                break;
            }
            let g = self.bonds[h].g_node;
            let class = self.g_nodes[g].identity_class;
            let same = |y: Option<Id<GNode>>| {
                y.is_none_or(|y| self.g_nodes[y].identity_class > 0 && self.g_nodes[y].identity_class == class)
            };
            match self.geometry(g).kind {
                GeometryKind::POINT if same(x.fixed_point) && x.fixed_line.is_none() => x.fixed_point = Some(g),
                GeometryKind::LINE if x.fixed_point.is_none() && same(x.fixed_line) => x.fixed_line = Some(g),
                _ => x.unusable = true,
            }
        }
        let clear = |x: &mut Dependee| {
            x.byte_280 = true;
            x.fixed_point = None;
            x.unusable = false;
        };
        let start = x.start.map(|s| self.geometry(s).kind);
        if x.conditions.len() == 1 {
            if x.fixed_point.is_some() {
                if start == Some(GeometryKind::POINT) || (x.fixed_line.is_some() && start == Some(GeometryKind::LINE)) {
                    x.unusable = true;
                }
                if matches!(r, 1 | 2) {
                    clear(x);
                }
                return;
            }
            if x.fixed_line.is_some() && start == Some(GeometryKind::LINE) {
                x.unusable = true;
            }
            return;
        }
        if x.fixed_point.is_some() && matches!(r, 1 | 2) {
            clear(x);
        }
    }

    /// `DCM2_curve_length_dependee::analyse_positional_constraint()` (0x320460): with a fixed point P (+264) and no
    /// byte +256, the start S (+240) and the end E (+248) can make the byte +256. O(1).
    ///
    /// With c(x) the identity class (+144) of x, "same" for c(x) > 0 and c(x) = c(P):
    ///
    /// - A start point: with c(S) ≤ 0, an end line, or the byte +568, makes the byte. With c(S) > 0: c(E) = c(S) makes
    ///   the byte, an end line makes it unless S is the same as P, and with S not the same as P the byte +568 makes it.
    ///   Then an end point that is not the same as P makes the byte unless the byte +568 is set.
    /// - A start line: an end point or line makes the byte.
    /// - Another start: an end line makes the byte unless S is the same as P, else the end point test above.
    fn cl_analyse_positional_constraint(&self, x: &mut Dependee) {
        let Some(p) = x.fixed_point else {
            return;
        };
        if x.unusable {
            return;
        }
        let (Some(s), Some(e)) = (x.start, x.end) else {
            return;
        };
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let kind = |g: Id<GNode>| self.geometry(g).kind.0;
        let same_as_p = |g: Id<GNode>| class(g) > 0 && class(g) == class(p);
        let (ts, te) = (kind(s), kind(e));
        // The decompiled label 11: an end point that is not the same as P, with no byte +568.
        let end_point_test = |x: &Dependee| te == 0 && !same_as_p(e) && !x.first_end;
        let bad = match ts {
            0 => {
                let cs = class(s);
                if cs <= 0 {
                    te == 1 || x.first_end || end_point_test(x)
                } else if class(e) == cs {
                    true
                } else if te == 1 {
                    cs != class(p)
                } else if cs == class(p) {
                    end_point_test(x)
                } else {
                    x.first_end || end_point_test(x)
                }
            }
            1 => te <= 1,
            _ => {
                if te == 1 {
                    !same_as_p(s)
                } else {
                    end_point_test(x)
                }
            }
        };
        if bad {
            x.unusable = true;
        }
    }

    /// `DCM2_curve_length_dependee::analyse_independence(members)` (0x3275c0): `true` if no member from the top (each
    /// member of a set) with no flag of the walk gives `false` in [`Self::cl_independence_on_gnode`]. O(g + b) in the
    /// nodes and the bonds that the walk reaches.
    fn cl_analyse_independence(&self, curve: Id<GNode>, members: &[Id<GNode>]) -> bool {
        let mut flag: HashSet<Id<GNode>> = HashSet::new();
        for &m in members.iter().rev() {
            let nodes = if self.set_type(m) { self.set_members(m) } else { vec![m] };
            for g in nodes {
                if !flag.contains(&g) && !self.cl_independence_on_gnode(curve, g, &mut flag) {
                    return false;
                }
            }
        }
        true
    }

    /// `DCM2_curve_length_dependee::analyse_independence_on_gnode(g, flag)` (the part 0x31f610): `g` gets the flag.
    /// Each bond of `g` (also the passive bonds): a bond whose pair is also passive is skipped. A d node of the type 24
    /// or 15 must have the curve as its dependent, else the result is `false`. An identity bond (bit 0 of +296) to a
    /// node with no flag walks on from that node. The result is `true` at the end of the list. O(g + b) in the nodes
    /// and the bonds that the walk reaches.
    fn cl_independence_on_gnode(&self, curve: Id<GNode>, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>) -> bool {
        flag.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.bonds[h].passive && self.bonds[self.pair_bond(h)].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            if matches!(self.d_nodes[d].kind.0, 15 | 24) {
                if self.first_bond_node(d) != curve {
                    return false;
                }
                continue;
            }
            if self.d_nodes[d].flags & 1 != 0 {
                let other = self.other_node(h);
                if !flag.contains(&other) && !self.cl_independence_on_gnode(curve, other, flag) {
                    return false;
                }
            }
        }
        true
    }
}
