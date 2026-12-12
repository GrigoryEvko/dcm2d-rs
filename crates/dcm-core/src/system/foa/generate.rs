//! `DCM2_foa_processor::generate` (0x538d50) and the generation of the FOA data of each node: `DCM2_g_node_data::
//! generate_foa_data` (0x5330f0), `DCM2_foa_g_data::generate` (0x52b230), and the constraint data of the d nodes
//! (`DCM2_foa_d_node_data`).
//!
//! The functions follow the original in the order of their calls. A class or a branch that the port does not have
//! stops with a named stop (`not_ported`) that gives the name and the address of the function of the original.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::super::nodes::{Bond, DNode, GNode, RNode, VNode};
use super::super::{Partition, System};
use super::linear::{add_at, set_at};
use super::model::{
    CData, CDataKind, CNode, DataKind, FIXED, FoaData, FoaProcessor, FreedomKind, FreedomNode, INDEPENDENT,
};
use super::not_ported;
use super::parameters::FoaEnd;
use crate::measure::derivative::{DerivativeContext, DerivativeRow, GeometryDerivatives, NumericGeometry};
use crate::measure::parametric::ParametricDerivatives;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Links, NodeList, move_to_list, nodes_of};

/// The set type bits of a geometry (+28).
const SET_BITS: u32 = 0x400_0380;

/// The offset type bits of a geometry (+28).
const OFFSET_TYPE_BITS: u32 = 0xF_0000;

/// The geometry types of `init_for_foa` (0x74eeb0) whose reference point is slot 1352 (`value(true)`).
const VALUE_REFERENCE_TYPES: u32 = 0xF_847F;

/// The bit 29 of the g node flag word +488 (byte +491, bit 0x20): the s index of the node is set, and
/// `generate_foa_data` asks `singular_but_computable`.
const S_INDEX_SET: u32 = super::super::resolve::S_INDEX_SET;

/// The constraint type COINCIDENT.
const COINCIDENT: i32 = 6;

/// The geometry types of the table `CSWTCH.1056` (0xb99810) of `DCM2_can_be_coincident`: 0 thru 6, 12, and 18 thru 21.
const COINCIDENT_TYPES: u32 = 0x3C_107F;

/// `DCM2_can_be_coincident(a, b)` (0x5c1680): the two types are at most 21 and in the table, and they are the same,
/// or one of them is a point (0). O(1).
#[must_use]
pub fn can_be_coincident(a: i32, b: i32) -> bool {
    let listed = |t: i32| u32::try_from(t).is_ok_and(|t| t <= 21 && (COINCIDENT_TYPES >> t) & 1 != 0);
    listed(a) && listed(b) && (a == b || a == 0 || b == 0)
}

impl<F: Application> System<F> {
    /// The processor of `create_first_order_representation` (0x539430) for the active partition: the size S is the
    /// largest side of the model box (g2 globals +16) if the box is set, else L/A (manager globals +88 and +96). The
    /// scales are S/(2π) (1.0 if that is less than 10ε, `cmpltsd` and `blendvpd`), (0.01·S)·S, S·((0.01·S)·S), S,
    /// and S. O(1).
    pub(super) fn foa_processor(&self) -> FoaProcessor {
        let r = &self.globals.resolutions;
        let size = if self.globals.model_box.set {
            self.globals.model_box.max_side()
        } else {
            r.linear / r.angular
        };
        let first = size / core::f64::consts::TAU;
        let first = if first < r.relative { 1.0 } else { first };
        let second = (0.01 * size) * size;
        FoaProcessor::new(size, [first, second, size * second, size, size])
    }

    /// `DCM2_foa_processor::generate(&errors)` (0x538d50) of the partition `p`. The result is `None` for a user
    /// abort, else `Some(errors)`: `true` if a node pushed an error. O(n) in the nodes, plus each generation.
    ///
    /// 1. `solving_for_foa` (the byte +104) and `correct_s_indices_required`. `passify_transient_bonds` of the
    ///    resolved list.
    /// 2. Each node of the resolved list from the head: its FOA data (slot 318, [`Self::foa_generate_node`]) and slot
    ///    214 (`activate_transient_bonds`) of the node. The first error stops the walk. Else `DCM2_user_abort` with the
    ///    option 10040: an abort activates the bonds of the list, clears the byte +104, and gives `None`.
    /// 3. With no error, `DCM2_p_node::generate_foa_data` (0x534c60) of each p node of each node that has no FOA
    ///    data.
    /// 4. The error stack becomes empty. `correct_list` of the fixed, the independent, the dependent, the local
    ///    support, and the system support lists, and `activate_transient_bonds` of the resolved list.
    /// 5. With no error, the byte +3106: an unsatisfied v node (`stack_unsatisfied`) that no independent system
    ///    variable covers.
    /// 6. The byte +104 and `correct_s_indices_required` again.
    pub(super) fn foa_generate(&mut self, p: Id<Partition>, pr: &mut FoaProcessor) -> Option<bool> {
        self.set_solving_for_foa(true);
        let resolved = self.partitions[p].resolved;
        pr.unsatisfied_not_covered = false;
        pr.step = 0;
        pr.generation_cost = 0.0;
        pr.largest_generation = 0;
        self.passify_transient_bonds_of_list(resolved);
        let mut errors = 0;
        let mut node = self.g_lists[resolved].head();
        while let Some(g) = node {
            self.foa_generate_node(g, pr);
            self.activate_transient_bonds_of_node(g);
            errors = pr.errors.len();
            if errors > 0 {
                break;
            }
            if self.user_abort(false) {
                self.activate_transient_bonds_of_list(resolved);
                self.globals.solving_for_foa = false;
                return None;
            }
            let next = self.g_nodes[g].links.next();
            node = next.filter(|&n| Some(n) != self.g_lists[resolved].head());
        }
        if errors == 0 {
            for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                for p in self.p_nodes_of_g(g) {
                    if !pr.p_data.contains_key(&p) {
                        self.foa_p_node_generate(pr, p);
                    }
                }
            }
        }
        pr.errors.clear();
        let named = pr.named;
        for list in [
            named.fixed,
            named.independent,
            named.dependent,
            named.local_supports,
            named.system_supports,
        ] {
            pr.correct_list(list);
        }
        self.activate_transient_bonds_of_list(resolved);
        if errors == 0 {
            self.foa_unsatisfied_cover(p, pr);
        }
        // The generating objects (+392) go. Their destructors free only their arrays and their constraint data, and
        // the freedoms stay in their lists.
        pr.generating.clear();
        self.set_solving_for_foa(true);
        Some(errors > 0)
    }

    /// The step 5 of [`Self::foa_generate`]: `stack_unsatisfied` (0x535da0) of the dimension, the system dimension, the
    /// radius, the system radius, the e node, and the system e node lists of `p`, then the v node (slot 26) of each
    /// independent freedom that is a system variable (slot 30) goes into a flagged set. A stacked v node that is not in
    /// the set gives the byte +3106. O(n) in the v nodes and the freedoms.
    ///
    /// `stack_unsatisfied` takes a v node that is active in the compute (slot 131) with the kept result "not
    /// satisfied" (the bits 2 and 1 of +232). The port keeps that result for the d nodes only
    /// ([`System::satisfied_cache`]), thus an r node or an e node is never stacked here.
    fn foa_unsatisfied_cover(&self, p: Id<Partition>, pr: &mut FoaProcessor) {
        let partition = &self.partitions[p];
        let mut stack: Vec<CNode> = Vec::new();
        for list in [partition.dimensions, partition.system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                if self.foa_active_in_compute(d) && self.satisfied_cache.get(&d) == Some(&false) {
                    stack.push(CNode::D(d));
                }
            }
        }
        let mut covered = HashSet::new();
        for f in pr.list_nodes(pr.named.independent) {
            if let FreedomKind::Constraint { v, .. } = pr.freedoms[f].kind
                && self.foa_constraint_a_system_variable(pr, f)
            {
                covered.insert(v);
                if let CNode::D(d) = v
                    && self.star_of_d(d).is_some()
                {
                    not_ported(
                        "DCM2_star_d_node::other_two_bonds of a system variable in the FOA",
                        0x53_8d50,
                    );
                }
            }
        }
        if stack.iter().any(|v| !covered.contains(v)) {
            pr.unsatisfied_not_covered = true;
        }
    }

    /// `DCM2_d_node::active_in_compute()` (slot 131, 0x40…): the two bonds of the d node are not both passive (+52).
    /// O(1).
    fn foa_active_in_compute(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        !(self.bonds[h1].passive && self.bonds[h2].passive)
    }

    /// `DCM2_foa_constraint_freedom_node::a_system_variable()` (0x535420): the internal preference (+172), else slot
    /// 144 of the v node (`exciting(true)`), else the byte +3107 of the processor is clear, else the byte +3105 is
    /// clear. The two bytes are clear in the analysis of the test (the constructor writes 0 into +3104 thru +3107,
    /// and only `set_unsatisfied_variable_is_fixable` writes +3107), thus the result is `true`. O(1).
    pub(super) fn foa_constraint_a_system_variable(&self, pr: &FoaProcessor, f: Id<FreedomNode>) -> bool {
        matches!(pr.freedoms[f].kind, FreedomKind::Constraint { .. })
    }

    /// Slot 318 (`generate_foa_data`) of the g node `g`. A plain g node calls slot 11 of its node data
    /// (`DCM2_g_node_data::generate_foa_data`, 0x5330f0, [`Self::foa_g_node_data_generate`]). O(1) plus the
    /// generation.
    fn foa_generate_node(&mut self, g: Id<GNode>, pr: &mut FoaProcessor) {
        let node = &self.g_nodes[g];
        // `DCM2_star_node::generate_foa_data` (0x534220) writes a null data, and
        // `DCM2_radius_freedom::generate_foa_data` (0x5343b0) is empty: the two nodes have no FOA data.
        if node.star.is_some() || node.radius_freedom.is_some() {
            return;
        }
        if node.set.is_some() {
            self.foa_resolved_set_generate(g, pr);
            return;
        }
        if node.app_set.is_some() {
            self.foa_set_generate(g, pr);
            return;
        }
        if node.variable.is_some() || node.public_variable.is_some() || node.rho_variable.is_some() {
            self.foa_variable_generate(g, pr);
            return;
        }
        if node.subdiagram.is_some() {
            self.foa_numerical_generate(g, pr);
            return;
        }
        let class = if node.equal_size.is_some() {
            Some(("DCM2_equal_size::generate_foa_data", 0x53_4230))
        } else if node.symmetric_pair.is_some() {
            Some(("DCM2_symmetric_pair::generate_foa_data", 0x53_47d0))
        } else if node.affine.is_some() {
            Some(("DCM2_affine_g_node::generate_foa_data", 0x53_4520))
        } else if node.pattern_2d.is_some() {
            Some(("DCM2_patt2d_g_node::generate_foa_data", 0x53_4d50))
        } else if self.split_nodes.markers.contains_key(&g) {
            Some(("DCM2_one_point_marker::generate_foa_data of a split marker", 0x53_4940))
        } else {
            None
        };
        if let Some((what, address)) = class {
            not_ported(what, address);
        }
        self.foa_g_node_data_generate(g, pr);
    }

    /// `DCM2_g_node_data::generate_foa_data(processor)` (0x5330f0) of the g node `g`, by its computing object type
    /// (slot 58, [`System::lc_computing_object_type`]). O(1) plus the generation.
    ///
    /// - 0, 1, 2, 5, 7: with active bonds (+16 of the bond list), the existing data or a new one. With no bond and
    ///   radius bonds, a `DCM2_foa_no_constraints_data` and its generation, then a `DCM2_foa_g_node_if_data`.
    /// - 3: a `DCM2_foa_g_node_data` with no generation, if the node is not regenerating.
    /// - 6: a `DCM2_foa_no_constraints_data` and its generation.
    /// - 8, 9, 10, 14: the error 4, then the existing data or a new one.
    /// - 11: a `DCM2_foa_no_constraints_data` and its generation, and a `DCM2_foa_g_node_if_data` with radius bonds.
    /// - Each other type: the existing data or a new one ([`Self::foa_existing_or_new`]).
    fn foa_g_node_data_generate(&mut self, g: Id<GNode>, pr: &mut FoaProcessor) {
        let bonds = self.active_bonds(g).len();
        let radius_bonds = self.foa_active_radius_bonds(g).len();
        match self.lc_computing_object_type(g) {
            0 | 1 | 2 | 5 | 7 if bonds == 0 && radius_bonds > 0 => {
                let data = self.foa_new_data(pr, g, DataKind::NoConstraints);
                self.foa_data_generate(pr, data);
                self.foa_generate_if_data(pr, g);
            }
            3 => {
                if !self.foa_regenerating(g) {
                    self.foa_new_data(pr, g, DataKind::GNode);
                }
            }
            6 => {
                let data = self.foa_new_data(pr, g, DataKind::NoConstraints);
                self.foa_data_generate(pr, data);
            }
            8 | 9 | 10 | 14 => {
                pr.push_error(4);
                self.foa_existing_or_new(g, pr);
            }
            11 => {
                let data = self.foa_new_data(pr, g, DataKind::NoConstraints);
                self.foa_data_generate(pr, data);
                if radius_bonds > 0 {
                    self.foa_generate_if_data(pr, g);
                }
            }
            _ => self.foa_existing_or_new(g, pr),
        }
    }

    /// The `DCM2_foa_g_node_if_data` of the g node `g` (LABEL_19 of 0x5330f0): the data (not at +408 of the node),
    /// its generation, and `register_generating_object` (0x536320), which pushes it onto the stack +392 of the
    /// processor. O(1) plus the generation.
    fn foa_generate_if_data(&mut self, pr: &mut FoaProcessor, g: Id<GNode>) {
        let data = self.foa_make_data(pr, g, DataKind::GNodeIf);
        self.foa_data_generate(pr, data);
        pr.generating.push(data);
    }

    /// The default of [`Self::foa_g_node_data_generate`]: slot 26 (`generate`) of the existing data of `g`, else a new
    /// data: a regenerating node, a node in a set, and a singular node have their own classes. Each other node gets a
    /// `DCM2_foa_g_node_data` and its generation. O(1) plus the generation.
    fn foa_existing_or_new(&mut self, g: Id<GNode>, pr: &mut FoaProcessor) {
        if let Some(&data) = pr.g_data.get(&g) {
            self.foa_data_generate(pr, data);
            return;
        }
        if self.foa_regenerating(g) {
            self.foa_regenerating_generate(g, pr);
            return;
        }
        // Slot 10 of the list of the node (`set_g_list`): the walk of the resolved list gives no node of a member list.
        // The original asks `singular_but_computable` before the count of the bonds. The function has no side effect
        // (but its `puts`), thus the port asks the count first.
        if self.g_nodes[g].flags & S_INDEX_SET != 0
            && self.active_bonds(g).len() == 2
            && self.foa_singular_but_computable(g)
        {
            not_ported("DCM2_foa_singular_g_data of a singular but computable node", 0x53_30f0);
        }
        let data = self.foa_new_data(pr, g, DataKind::GNode);
        self.foa_data_generate(pr, data);
    }

    /// `DCM2_g_node::singular_but_computable()` (0x901f70): with the s index data of the node (+256), a singular index
    /// (`DCM2_s_index_data::singular` with `solving_for_foa`) of a fixed-radius circle with two active bonds, or of a
    /// circle with three, and the case 5 of a line with two active bonds, ask the fixed sets and the identities of the
    /// drag of the other ends. Each other node gives `false`. The function has no side effect but a `puts` of its
    /// own. O(1).
    pub(crate) fn foa_singular_but_computable(&self, g: Id<GNode>) -> bool {
        let s = self.node_s_index(g);
        let kind = self.geometry(g).kind.0;
        let bonds = self.active_bonds(g).len();
        if s.case.0 == 5 && kind == 1 && bonds == 2 {
            not_ported(
                "identical_to_being_dragged_complete of singular_but_computable",
                0x90_1f70,
            );
        }
        let foa = self.solving_for_foa(self.partition_of(g));
        let singular = s.singular(self.globals.resolutions.angular, foa);
        if singular && ((kind == 12 && bonds == 2) || (matches!(kind, 2 | 12) && bonds == 3)) {
            not_ported(
                "fixed_set and identical_to_being_dragged_complete of singular_but_computable",
                0x90_1f70,
            );
        }
        false
    }

    /// The constructor of a `DCM2_foa_g_node_data` (0x520600) for `g`, and the pointer +408 of the node. A node with a
    /// set type bit gets its FOA centre (slot 228 of the set, slot 372 `foa_centre`). O(1).
    pub(super) fn foa_new_data(&mut self, pr: &mut FoaProcessor, g: Id<GNode>, kind: DataKind) -> Id<FoaData> {
        let data = self.foa_make_data(pr, g, kind);
        pr.g_data.insert(g, data);
        data
    }

    /// The constructor of a `DCM2_foa_g_node_data` (0x520600) for `g`, with no pointer +408. O(1).
    pub(super) fn foa_make_data(&self, pr: &mut FoaProcessor, g: Id<GNode>, kind: DataKind) -> Id<FoaData> {
        let mut data = FoaData::new(kind, g);
        if self.geometry(g).type_bit & SET_BITS != 0 {
            data.centre = Some(self.foa_set_centre(g));
        }
        pr.data.insert(data)
    }

    /// `DCM2_foa_g_data::generate()` (0x52b230) of the data `data`. O(n³) in the freedoms of the node and its
    /// supports.
    ///
    /// 1. The creation step of the processor increases. `initialise` (slot 7): `false` pushes the error 2.
    /// 2. Each freedom gets the step and its order (+124, +128) if they are 0, and the generation index is −1.
    /// 3. A fixed node (slot 21) fixes each freedom. Else `process_constraints` (slot 8) and `collect_supports` (slot
    ///    12) give the rows m. With no row, or with no freedom of the status 2, the freedoms go back to their lists.
    /// 4. The local supports get their step and order, each freedom of the status 2 its column, and each freedom goes
    ///    to the solving list. A1 (m × n) and A2 (m × s) get the derivatives (slot 13). A node with more than 96
    ///    freedoms more than its rows pushes the error 2.
    /// 5. With m > n, and always for the subdiagram data, `ensure_non_singular` removes the dependent rows
    ///    ([`Self::foa_ensure_non_singular`]).
    /// 6. m > n or m = −1: the error 0, or with no support, each freedom is fixed. m = n: with no support, each
    ///    freedom is fixed. Else the inverse of A1 times A2·D gives the dependence on the system supports
    ///    (`record_dependence_data`), or the error 1. m < n: the generalised freedoms, then the same with the
    ///    reformed matrices, or the error 1.
    /// 7. The supports and the freedoms go back to the lists of their statuses, and the byte +144 is cleared.
    ///
    /// After the step 3 with rows, slot 15 (`clean_up`) ends each path ([`Self::foa_clean_up`]).
    pub(super) fn foa_data_generate(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        pr.step += 1;
        let step = pr.step;
        if !self.foa_initialise(pr, data) {
            pr.push_error(2);
            return;
        }
        pr.data[data].step = step;
        for (i, f) in pr.data[data].current().to_vec().into_iter().enumerate() {
            let node = &mut pr.freedoms[f];
            if node.step == 0 {
                node.step = step;
            }
            if node.order == 0 {
                node.order = i32::try_from(i + 1).unwrap_or(i32::MAX);
            }
        }
        pr.data[data].generation_index = -1.0;
        if self.foa_fixed(pr, data) {
            for f in pr.data[data].current().to_vec() {
                pr.freedoms[f].status = FIXED;
            }
            for f in pr.data[data].current().to_vec() {
                pr.restore_list(f);
            }
            return;
        }
        match pr.data[data].kind {
            DataKind::GNode | DataKind::GNodeIf => self.foa_g_node_process_constraints(pr, data),
            DataKind::Variable => self.foa_variable_process_constraints(pr, data),
            // `DCM2_foa_no_constraints_data::process_constraints` (0x535210) and the empty slot 8 (0x519dc0) of the
            // in-set, the indirect, and the source data.
            DataKind::NoConstraints
            | DataKind::PNode
            | DataKind::InSet
            | DataKind::SubsequentFix
            | DataKind::SubsequentCompute
            | DataKind::ResolvedSet
            | DataKind::Regenerating
            | DataKind::Source
            | DataKind::Numerical => {}
        }
        let mut m = self.foa_collect_supports(pr, data);
        if m == 0 {
            for f in pr.data[data].current().to_vec() {
                pr.restore_list(f);
            }
            self.foa_clean_up(pr, data);
            return;
        }
        let mut order = pr.data[data].n_freedoms() + 10;
        let data_step = pr.data[data].step;
        for s in pr.list_nodes(pr.named.local_supports) {
            let node = &mut pr.freedoms[s];
            if node.step == 0 {
                node.step = data_step;
            }
            if node.order == 0 {
                order += 1;
                node.order = order;
            }
        }
        let solving = pr.named.solving;
        let mut n = 0;
        for f in pr.data[data].current().to_vec() {
            if pr.freedoms[f].status == INDEPENDENT {
                pr.freedoms[f].column = n;
                n += 1;
            }
            pr.move_freedom(f, solving);
        }
        if n == 0 {
            for f in pr.data[data].current().to_vec() {
                pr.restore_list(f);
            }
            self.foa_clean_up(pr, data);
            return;
        }
        let supports = pr.list_nodes(pr.named.local_supports);
        let s = i32::try_from(supports.len()).unwrap_or(i32::MAX);
        for (i, &f) in supports.iter().enumerate() {
            pr.freedoms[f].column = i32::try_from(i).unwrap_or(i32::MAX);
        }
        let mut a1 = Matrix::zeros(usize::try_from(m).unwrap_or(0), usize::try_from(n).unwrap_or(0));
        let mut a2 = Matrix::zeros(usize::try_from(m).unwrap_or(0), supports.len());
        if n - m > 96 {
            pr.push_error(2);
            for f in pr.data[data].current().to_vec() {
                pr.restore_list(f);
            }
            self.foa_clean_up(pr, data);
            return;
        }
        self.foa_populate_derivative_matrices(pr, data, &mut a1, &mut a2);
        let cube = f64::from(n);
        pr.generation_cost += cube * cube * cube;
        if pr.largest_generation < n {
            pr.largest_generation = n;
        }
        // Slot 0 (`call_ensure_non_singular(m, n)`): `m > n` (0x515440), and always `true` for the subdiagram data
        // (0x51a2e0). A changed row count goes to slot 16 (`removed_rows`): the processor count +408 adds the removed
        // rows of the subdiagram data (0x51a2f0), and the base function (0x519f10) is empty.
        let numerical = pr.data[data].kind == DataKind::Numerical;
        if numerical || m > n {
            let kept = self.foa_ensure_non_singular(pr, &mut a1, &mut a2);
            if kept != m {
                if numerical {
                    pr.count_408 += m - kept;
                }
                m = kept;
            }
        }
        let rows = usize::try_from(m).unwrap_or(0);
        if m > n || m == -1 || m == n {
            let over = m > n || m == -1;
            if s == 0 {
                self.foa_fix_all(pr, data);
            } else if over {
                pr.push_error(0);
            } else {
                let t = Self::foa_count_system_supports(pr);
                let mut d = Matrix::zeros(supports.len(), usize::try_from(t).unwrap_or(0));
                Self::foa_populate_dependence_matrix(pr, &mut d);
                let b = super::linear::product(&a2, &d);
                match self.foa_invert_and_multiply(&a1, &b) {
                    Some(inverse) => {
                        if self.foa_meaningful(pr, data) {
                            pr.data[data].generation_index = inverse.smallest;
                        }
                        self.foa_record_dependence_data(pr, data, &inverse.product);
                    }
                    None => pr.push_error(1),
                }
            }
        } else {
            match self.foa_generalise_freedoms(pr, data, &mut a1, false) {
                None => pr.push_error(1),
                Some(k) => {
                    let t = Self::foa_count_system_supports(pr);
                    let support_columns = k + t;
                    let columns = k + s;
                    let mut a1_new = Matrix::zeros(rows, usize::try_from(n - k).unwrap_or(0));
                    let mut a2_new = Matrix::zeros(rows, usize::try_from(columns).unwrap_or(0));
                    Self::foa_reform_a_matrices(pr, data, &mut a1_new, &mut a2_new, &a1, &a2);
                    let mut d = Matrix::zeros(
                        usize::try_from(columns).unwrap_or(0),
                        usize::try_from(support_columns).unwrap_or(0),
                    );
                    Self::foa_populate_dependence_matrix(pr, &mut d);
                    let b = super::linear::product(&a2_new, &d);
                    match self.foa_invert_and_multiply(&a1_new, &b) {
                        Some(inverse) => {
                            if self.foa_meaningful(pr, data) {
                                pr.data[data].generation_index = inverse.smallest;
                            }
                            self.foa_record_dependence_data(pr, data, &inverse.product);
                        }
                        None => pr.push_error(1),
                    }
                }
            }
        }
        self.foa_generation_tail(pr, data);
        self.foa_clean_up(pr, data);
    }

    /// Slot 15 (`clean_up`) of a FOA data at the end of `generate` (0x52b230), after a generation with rows: empty
    /// (0x519dc0) for each class but the subdiagram data ([`Self::foa_subdiagram_clean_up`]). O(1) plus the clean-up.
    fn foa_clean_up(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        if pr.data[data].kind == DataKind::Numerical {
            self.foa_subdiagram_clean_up(pr, data);
        }
    }

    /// The branch of [`Self::foa_data_generate`] for a node with no support: `mark_dependent_on_fixed()` (0x51ff50),
    /// then each freedom becomes fixed and goes to the fixed list. O(n).
    fn foa_fix_all(&self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        for f in pr.data[data].current().to_vec() {
            if pr.freedoms[f].status != FIXED {
                pr.mark_dependent_on_fixed(f);
            }
        }
        for f in pr.data[data].current().to_vec() {
            pr.freedoms[f].status = FIXED;
        }
        let fixed = pr.named.fixed;
        for f in pr.data[data].current().to_vec() {
            pr.move_freedom(f, fixed);
        }
    }

    /// The end of a generation (LABEL_118 of 0x52b230): each node of the local supports, the system supports, and the
    /// solving list gets the column 0 and goes to the list of its status. Each freedom gets the column 0 and goes to
    /// its list. Then the byte +144 is cleared, and each freedom of the first form goes to its list. O(n).
    fn foa_generation_tail(&self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        for list in [pr.named.local_supports, pr.named.system_supports, pr.named.solving] {
            while let Some(head) = pr.head(list) {
                pr.freedoms[head].column = 0;
                pr.restore_list(head);
                assert!(
                    pr.head(list) != Some(head),
                    "restore_list (0x536d90) of a freedom with an unknown status: the original loops forever here"
                );
            }
        }
        for f in pr.data[data].current().to_vec() {
            pr.freedoms[f].column = 0;
        }
        for f in pr.data[data].current().to_vec() {
            pr.restore_list(f);
        }
        pr.data[data].generalised = false;
        for f in pr.data[data].freedoms.clone() {
            pr.restore_list(f);
        }
    }

    /// `DCM2_foa_g_node_data::initialise()` (0x51ebb0) with `DCM2_foa_g_data::initialise()` (0x51b8f0): n = `n_dof`
    /// freedoms of the g node in the independent list, each with the component and the kind i. Then the positional
    /// freedoms (component and kind i), the angular freedom (the component 1 for most types, 2 for a circle, kind 2),
    /// and the internal freedoms (the component k + c and the kind k + t by the type). A fixed-radius circle with no
    /// bit 2 of +492 has its internal freedom fixed. The result is `true`. O(n).
    pub(super) fn foa_initialise(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) -> bool {
        let g = pr.data[data].g;
        match pr.data[data].kind {
            DataKind::GNodeIf => return self.foa_if_initialise(pr, data),
            DataKind::SubsequentFix => return self.foa_subsequent_fix_initialise(pr, data),
            DataKind::SubsequentCompute | DataKind::ResolvedSet => return self.foa_indirect_initialise(pr, data),
            DataKind::Variable => return Self::foa_variable_initialise(pr, data),
            DataKind::Regenerating => return self.foa_regenerating_initialise(pr, data),
            DataKind::Numerical => return self.foa_subdiagram_initialise(pr, data),
            _ => {}
        }
        let n = self.foa_n_dof(g);
        let independent = pr.named.independent;
        let mut freedoms = Vec::with_capacity(usize::try_from(n).unwrap_or(0));
        for _ in 0..n {
            freedoms.push(pr.new_freedom(FreedomKind::Plain(g), independent));
        }
        for (i, &f) in freedoms.iter().enumerate() {
            let i = i32::try_from(i).unwrap_or(i32::MAX);
            pr.freedoms[f].component = i;
            pr.freedoms[f].dof_kind = i;
        }
        pr.data[data].freedoms = freedoms.clone();
        let positional = self.foa_n_positional_dof(g);
        let mut next = 0;
        for i in 0..positional {
            let f = freedoms[usize::try_from(i).unwrap_or(0)];
            pr.freedoms[f].component = i;
            pr.freedoms[f].dof_kind = i;
            next = i + 1;
        }
        let kind = self.geometry(g).kind.0;
        let angle_component = match kind {
            16 => 1,
            19 => {
                let f = freedoms[5];
                pr.freedoms[f].component = 5;
                2
            }
            _ => i32::from(kind != 1) + 1,
        };
        if self.foa_n_angular_dof(g) > 0 {
            let f = freedoms[usize::try_from(next).unwrap_or(0)];
            pr.freedoms[f].component = angle_component;
            pr.freedoms[f].dof_kind = 2;
            next += 1;
        }
        let (component_base, kind_base) = match kind {
            3 => (3, 4),
            5 | 6 if self.foa_scalable_curve(g) => (3, 3),
            7 | 8 | 9 | 19 => (3, 3),
            16 | 26 => (0, 4),
            18 | 20 | 21 => not_ported(
                "DCM2_foa_processor::regenerating_offset in the FOA initialise",
                0x53_78f0,
            ),
            _ => (2, 4),
        };
        let fixed = pr.named.fixed;
        for k in 0..self.foa_n_internal_dof(g) {
            let f = freedoms[usize::try_from(next + k).unwrap_or(0)];
            pr.freedoms[f].component = k + component_base;
            pr.freedoms[f].dof_kind = kind_base + k;
            if kind == 12 && self.g_nodes[g].flags_492 & 4 == 0 {
                pr.freedoms[f].status = FIXED;
                pr.move_freedom(f, fixed);
            }
        }
        if pr.data[data].constraints.is_none() {
            pr.data[data].constraints = Some(pr.c_lists.insert(NodeList::new()));
        }
        true
    }

    /// `DCM2_foa_g_node_if_data::initialise()` (0x51df60): the freedoms are the internal freedoms
    /// (`an_internal_freedom`) of the present freedoms of the data of the g node (+408), in their order, and the data
    /// gets its constraint list. The result is `true`. O(n).
    ///
    /// The original writes the count `n_internal_dof` (slot 25) of the data of the node into +96 and fills the array
    /// with the internal freedoms. The two counts are equal for each geometry type of the analysis.
    ///
    /// # Panics
    ///
    /// If the g node has no FOA data, or if the two counts differ (the original reads entries that it never wrote).
    fn foa_if_initialise(&self, pr: &mut FoaProcessor, data: Id<FoaData>) -> bool {
        let g = pr.data[data].g;
        let own = *pr.g_data.get(&g).expect("the g node of an if data has its FOA data");
        let freedoms: Vec<_> = pr.data[own]
            .current()
            .iter()
            .copied()
            .filter(|&f| self.foa_an_internal_freedom(pr, f))
            .collect();
        assert_eq!(
            i32::try_from(freedoms.len()).unwrap_or(i32::MAX),
            self.foa_n_internal_dof(g),
            "DCM2_foa_g_node_if_data::initialise (0x51df60) reads the freedoms that it does not write"
        );
        pr.data[data].freedoms = freedoms;
        if pr.data[data].constraints.is_none() {
            pr.data[data].constraints = Some(pr.c_lists.insert(NodeList::new()));
        }
        true
    }

    /// `DCM2_foa_freedom_node::an_internal_freedom()` (0x537e70): a freedom of a g node (+72) whose component (+80)
    /// is internal for the type of the geometry: 2 for the types 2 and 17, 3 or 4 for an ellipse (3), 3 for the type
    /// 7 and for a scalable spline or conic (5, 6), 0 for the type 16, each component for the types 18 to 21, and 0 to
    /// 2 for the type 26. O(1).
    pub(super) fn foa_an_internal_freedom(&self, pr: &FoaProcessor, f: Id<FreedomNode>) -> bool {
        let FreedomKind::Plain(g) = pr.freedoms[f].kind else {
            return false;
        };
        let component = pr.freedoms[f].component;
        match self.geometry(g).kind.0 {
            2 | 17 => component == 2,
            3 => (3..=4).contains(&component),
            5 | 6 => self.foa_scalable_curve(g) && component == 3,
            7 => component == 3,
            16 => component == 0,
            18..=21 => true,
            26 => u32::try_from(component).is_ok_and(|c| c <= 2),
            _ => false,
        }
    }

    /// `DCM2_foa_g_node_data::n_dof()` (0x519f30): the positional, the angular, and the internal freedoms. O(1).
    pub(super) fn foa_n_dof(&self, g: Id<GNode>) -> i32 {
        self.foa_n_positional_dof(g) + self.foa_n_angular_dof(g) + self.foa_n_internal_dof(g)
    }

    /// `n_positional_dof()` (0x51c080): 0 for a radius-only or an angle-only node (slots 114 and 113), else the
    /// freedoms (+136) less the angular freedoms and the internal freedoms of the type. O(1).
    pub(super) fn foa_n_positional_dof(&self, g: Id<GNode>) -> i32 {
        if self.radius_only(g) || self.angle_only(g) {
            return 0;
        }
        if self.g_nodes[g].offset_parent.is_some() {
            not_ported("n_positional_dof of an offset node in the FOA", 0x51_c080);
        }
        let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        freedoms - self.foa_n_angular_dof(g) - super::super::resolve::internal_freedoms(self.geometry(g).kind)
    }

    /// `n_angular_dof()` (0x51bc20): 0 for a centre-only or a radius-only node (slots 115 and 114), 1 for a set type
    /// bit or an offset node, else `an_angular_geometry(false)`. O(1).
    pub(super) fn foa_n_angular_dof(&self, g: Id<GNode>) -> i32 {
        if self.centre_only(g) || self.radius_only(g) {
            return 0;
        }
        if self.geometry(g).type_bit & SET_BITS != 0 || self.g_nodes[g].offset_parent.is_some() {
            return 1;
        }
        i32::from(self.an_angular_geometry(g))
    }

    /// `n_internal_dof()` (0x51bd90): 0 for a centre-only or an angle-only node, 1 for a scalable spline or conic and
    /// for a fixed-radius circle (type 12), else the internal freedoms of the type (of the offset base plus 1 for an
    /// offset node). O(1).
    pub(super) fn foa_n_internal_dof(&self, g: Id<GNode>) -> i32 {
        if self.centre_only(g) || self.angle_only(g) {
            return 0;
        }
        let kind = self.geometry(g).kind;
        if matches!(kind.0, 5 | 6) && self.foa_scalable_curve(g) {
            return 1;
        }
        if kind.0 == 12 {
            return 1;
        }
        if self.g_nodes[g].offset_parent.is_some() {
            not_ported("n_internal_dof of an offset node in the FOA", 0x51_bd90);
        }
        super::super::resolve::internal_freedoms(kind)
    }

    /// Slot 26 of the node data (`scalable`) of a spline or a conic: `DCM2_spline_g_node_data::scalable` (0x628610) and
    /// `DCM2_conic_g_node_data::scalable` (0x312670), the rigidity (+36) is 1. O(1).
    fn foa_scalable_curve(&self, g: Id<GNode>) -> bool {
        match self.geometry(g).kind.0 {
            5 => self.spline(g).rigidity == 1,
            6 => self.conic(g).rigidity == 1,
            _ => false,
        }
    }

    /// `DCM2_foa_g_data::fixed()` (0x51b000): no bit 2 of +492, `unmovable` (slot 94), and the drag status 7 or not
    /// dragged directly. O(b).
    fn foa_fixed(&self, pr: &FoaProcessor, data: Id<FoaData>) -> bool {
        let g = pr.data[data].g;
        match pr.data[data].kind {
            // `DCM2_foa_in_set_g_node_data::fixed` (0x51c3c0): the set of the member is fixed (+140 is 0).
            DataKind::InSet => {
                let set = self.my_set(g).expect("an in-set data has the set of its member");
                return self.g_nodes[set].fixed == super::super::nodes::FixedState::FIXED;
            }
            // `DCM2_foa_subsequent_fix_data::fixed` (0x5321b0), and the null g node of the subdiagram data.
            DataKind::SubsequentFix | DataKind::Numerical => return false,
            _ => {}
        }
        if self.g_nodes[g].flags_492 & 4 != 0 || !self.unmovable(g) {
            return false;
        }
        self.drag_status(g) == 7 || !self.being_dragged_directly(g, false)
    }

    /// `DCM2_foa_g_node_data::process_constraints()` (0x5258e0): [`Self::foa_process_constraints`], then for a line
    /// with constraints the FOA centre (the intersection with the other line of a coincident when a kind 4 d node is a
    /// system variable), then `process_auxiliary_freedoms(null)` (slot 10). O(b).
    fn foa_g_node_process_constraints(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        self.foa_process_constraints(pr, data);
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let records = nodes_of(&pr.c_data, &pr.c_lists, list);
        if records.is_empty() {
            return;
        }
        let g = pr.data[data].g;
        if self.geometry(g).kind.0 == 1 {
            let (mut other_line, mut system_variable) = (false, false);
            for c in records {
                if pr.c_data[c].kind != CDataKind::DNode {
                    break;
                }
                let apply = pr.c_data[c]
                    .apply
                    .expect("the data of a d node of the node has its bond (BUG)");
                let pair = self.bonds[apply].pair.expect("a bond of a d node has a pair");
                if self.geometry(self.bonds[pair].g_node).kind.0 != 1 {
                    break;
                }
                let CNode::D(d) = pr.c_data[c].v else { break };
                match self.d_nodes[d].kind.0 {
                    4 => {
                        if self.foa_system_variable(CNode::D(d)) {
                            system_variable = true;
                        }
                    }
                    COINCIDENT => other_line = true,
                    _ => {}
                }
            }
            if system_variable && other_line {
                not_ported("DCM2_ray_2d::intersects of the FOA centre of a line", 0x52_58e0);
            }
        }
        self.foa_process_auxiliary_freedoms(pr, data, None);
    }

    /// `DCM2_foa_g_data::process_constraints()` (0x520cf0): `allocate_foa_data` (slot 132) of the d node of each
    /// active bond that is not within a set and not of the type 46, `coupled_equal_distances`, then
    /// `rearrange_special_cases` (slot 11) and `process_internal_constraints` (slot 9, the byte +169 is set). O(b).
    fn foa_process_constraints(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        let g = pr.data[data].g;
        let bonds = self.active_bonds(g);
        // The byte +168: 0 only for an if data.
        let with_bonds = pr.data[data].kind != DataKind::GNodeIf;
        for &h in bonds.iter().filter(|_| with_bonds) {
            let d = self.bonds[h].d_node;
            if !self.within_set(d) && self.d_nodes[d].kind.0 != 46 {
                self.foa_allocate_d_data(pr, d, data, Some(h));
            }
        }
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        if with_bonds
            && pr.c_lists[list].head().is_some()
            && bonds.iter().any(|&h| self.d_nodes[self.bonds[h].d_node].kind.0 == 46)
        {
            not_ported(
                "slot 46 (allocate) of the t star data of a PARAMETER_VALUE d node in the FOA",
                0x52_0cf0,
            );
        }
        if self.foa_coupled_equal_distances(&bonds) {
            not_ported(
                "DCM2_foa_g_data::process_coupled_equal_distances of the coupled equal distances of a node",
                0x52_0700,
            );
        }
        self.foa_rearrange_special_cases(pr, data);
        self.foa_process_internal_constraints(pr, data);
    }

    /// Slot 175 of a g node (`DCM2_g_node::coupled_equal_distances()`, 0x903390) with its active bonds `bonds`: the
    /// bonds whose d nodes are internal equal distances go onto a stack. With more than one,
    /// `coupled_equal_distances(stack)` (0x9032c0) gives `true` if two of them have the same equal size (slot 274,
    /// `equal_dist`). O(b²) in the bonds.
    fn foa_coupled_equal_distances(&self, bonds: &[Id<Bond>]) -> bool {
        let sizes: Vec<_> = bonds
            .iter()
            .map(|&h| self.bonds[h].d_node)
            .filter(|&d| self.an_internal_equal_distance(d))
            .map(|d| self.equal_size_of_d(d))
            .collect();
        if sizes.len() <= 1 {
            return false;
        }
        sizes
            .iter()
            .enumerate()
            .any(|(i, &e)| e.is_some() && sizes[i + 1..].contains(&e))
    }

    /// `DCM2_d_node::allocate_foa_data(data, bond)` (0x53e1b0): a `DCM2_foa_d_node_data` of `d` for the g node of the
    /// bond, unless the d node is a minimum, a drag construction (bit 16 of +296), or a scaling bond, or a coincident
    /// of a zero radius (`zero_radius_coincident`). With no bond (the early constraints of a
    /// `DCM2_foa_subsequent_compute_data`), the data has no bond of its g node (+104). O(1).
    pub(super) fn foa_allocate_d_data(
        &mut self,
        pr: &mut FoaProcessor,
        d: Id<DNode>,
        data: Id<FoaData>,
        h: Option<Id<Bond>>,
    ) {
        if self.an_internal_equal_dimension(d) && self.equal_para_pnode(d).is_some() {
            not_ported("DCM2_equal_parameter_handler::allocate_foa_data", 0x53_e1b0);
        }
        let g = h.map(|h| self.bonds[h].g_node);
        if self.is_a_minimum(d) || self.d_nodes[d].flags & 0x1_0000 != 0 {
            return;
        }
        let kind = self.d_nodes[d].kind.0;
        if kind == 46 {
            not_ported("DCM2_foa_t_star_d_node_data of a PARAMETER_VALUE d node", 0x53_e1b0);
        }
        if self.d_nodes[d].flags & 4 != 0 {
            not_ported("DCM2_foa_d_node_data of an offset d node (bit 2 of +296)", 0x53_e1b0);
        }
        if kind == 72 {
            not_ported("DCM2_foa_equal_t_d_node_data", 0x53_e1b0);
        }
        if self.foa_zero_radius_coincident(d) {
            return;
        }
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let rows = self.d_nodes[d].rows;
        let [h1, h2] = self.d_nodes[d].bonds;
        let apply = if Some(self.bonds[h1].g_node) == g {
            Some(h1)
        } else if Some(self.bonds[h2].g_node) == g {
            Some(h2)
        } else {
            None
        };
        let c = pr.c_data.insert(CData {
            links: Links::default(),
            kind: CDataKind::DNode,
            v: CNode::D(d),
            variable: false,
            variable_freedoms: None,
            rows,
            apply,
            n_unfixed: 0,
            unfixed: [0, 0],
            auxiliary: [None, None],
            parameters: [0, 0],
        });
        move_to_list(&mut pr.c_data, &mut pr.c_lists, c, Some(list), None);
        pr.d_data.insert(d, c);
        self.foa_d_data_initialise(pr, c);
    }

    /// `DCM2_foa_data::zero_radius_coincident(d)` (0x520340): a COINCIDENT of a circle (types 2 and 12) whose radius
    /// (slot 54) is less than L in absolute value, with a point as its second end. O(1).
    fn foa_zero_radius_coincident(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind.0 != COINCIDENT {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let circle = matches!(self.geometry(g1).kind.0, 2 | 12);
        if !circle {
            return false;
        }
        let radius = match self.view_value(g1) {
            GeometryValue::Circle { radius, .. } => radius,
            _ => not_ported(
                "slot 54 of a circle with no circle value in zero_radius_coincident",
                0x52_0340,
            ),
        };
        self.globals.resolutions.linear > radius.abs() && self.geometry(g2).kind.0 == 0
    }

    /// `DCM2_foa_d_node_data::initialise()` (0x5039b0): the parameters of the two ends (`DCM2_d_node::n_parameters`)
    /// for a d node that is not an angle, has no non-rigid bond, is not of the type 2, and has no bit 2 of +296.
    /// O(1).
    fn foa_d_data_initialise(&mut self, pr: &mut FoaProcessor, c: Id<CData>) {
        let CNode::D(d) = pr.c_data[c].v else {
            not_ported("DCM2_foa_d_node_data of an r node", 0x50_39b0);
        };
        if self.d_an_angle(d) || self.non_rigid_bond(d) || self.d_nodes[d].kind.0 == 2 || self.d_nodes[d].flags & 4 != 0
        {
            return;
        }
        let parameters = self.foa_n_parameters(d);
        self.foa_d_data_parameters(pr, c, d, parameters);
    }

    /// `DCM2_d_node::n_parameters(&a, &b)` (0x409ba0): for the types of the mask 0x10027800C1 with no bit 0 of +296, the
    /// alias parametric flags of the offset bases of the two ends, if the bases differ. O(1).
    fn foa_n_parameters(&self, d: Id<DNode>) -> [i32; 2] {
        let kind = self.d_nodes[d].kind.0;
        let in_mask = u32::try_from(kind).is_ok_and(|k| k <= 0x24 && (0x10_0278_00C1_u64 >> k) & 1 != 0);
        if !in_mask || self.d_nodes[d].flags & 1 != 0 {
            return [0, 0];
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (b1, b2) = (
            self.offset_base(self.bonds[h1].g_node),
            self.offset_base(self.bonds[h2].g_node),
        );
        let (a, b) = (self.an_alias_parametric(b1), self.an_alias_parametric(b2));
        if (a || b) && b1 != b2 {
            [i32::from(a), i32::from(b)]
        } else {
            [0, 0]
        }
    }

    /// `DCM2_foa_g_data::rearrange_special_cases()` (0x530d60): the tangent and the incident records of the constraint
    /// list (slots 38 and 39) go onto two stacks. More than one incident record, or both kinds, or more than one
    /// tangent record, give the singular tangent rearrangements. One incident record that is the only record gives
    /// `replace_unsatisfied_identity`. O(n).
    pub(super) fn foa_rearrange_special_cases(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let records = nodes_of(&pr.c_data, &pr.c_lists, list);
        if records.is_empty() {
            return;
        }
        let mut tangents = 0;
        let mut incident = Vec::new();
        for &c in &records {
            if self.foa_tangent(pr, c) {
                tangents += 1;
            } else if self.foa_incidence(pr, c) {
                incident.push(c);
            }
        }
        let incidences = incident.len();
        // `rearrange_g_gtang_singular_tangent` (0x5303d0) and `rearrange_gtang_g_singular_tangent` (0x530610) take a
        // pair only if the identity class (+144) of the node is more than 0. Else they give 0 and change nothing.
        let classed = self.g_nodes[pr.data[data].g].identity_class > 0;
        if incidences > 1 && classed && self.foa_g_gtang_pair(pr, &incident) {
            not_ported(
                "DCM2_foa_g_gtang_singular_tangent of rearrange_g_gtang_singular_tangent",
                0x53_03d0,
            );
        }
        if tangents > 0 && incidences > 0 && classed {
            not_ported(
                "DCM2_foa_g_data::rearrange_gtang_g_singular_tangent of a node with an identity class",
                0x53_0610,
            );
        }
        if tangents > 1 {
            not_ported("DCM2_foa_g_data::rearrange_triple_tan_singular_tangent", 0x53_0840);
        }
        if incidences == 1 && records.len() == 1 {
            self.foa_replace_unsatisfied_identity(pr, data);
        }
    }

    /// The pair test of `DCM2_foa_g_data::rearrange_g_gtang_singular_tangent(stack)` (0x5303d0) on the incidence
    /// records `incident` (in the order of the constraint list) of a node with an identity class: `true` if the
    /// original makes a `DCM2_foa_g_gtang_singular_tangent`. O(r²·b) in the records and the bonds.
    ///
    /// The stack grows downward, thus the walk reads the last record first. For each pair (A, B) of the walk, with
    /// the other ends P of A and Q of B (the pairs of the bonds +104): a TANGENT bond of P (`store_all_bonds`) whose
    /// other node has the identity class of Q (more than 0, `constrained_at_compute_time`) makes the data. Else the
    /// data needs two ends that are not alias parametrics, not points, not two lines, and not ellipses, whose
    /// geometries are tangent (`DCM2_geometries_tangent` with L).
    ///
    /// # Panics
    ///
    /// For two ends in one set: `constrained_at_compute_time` then measures them (`DCM2_geometries_tangent`), and the
    /// port does not record those reads.
    fn foa_g_gtang_pair(&self, pr: &FoaProcessor, incident: &[Id<CData>]) -> bool {
        let other = |c: Id<CData>| {
            let apply = pr.c_data[c]
                .apply
                .expect("an incidence record has the bond of its node (+104)");
            let pair = self.bonds[apply].pair.expect("a bond of a d node has a pair");
            self.bonds[pair].g_node
        };
        let walk: Vec<Id<GNode>> = incident.iter().rev().map(|&c| other(c)).collect();
        let globals = self.bond_globals();
        let linear = self.globals.resolutions.linear;
        for (i, &p) in walk.iter().enumerate() {
            for &q in &walk[i + 1..] {
                let class = self.g_nodes[q].identity_class;
                let mut bonds = Vec::new();
                self.store_all_bonds_of_kind(p, ConstraintKind::TANGENT, None, &mut bonds);
                let tangent = bonds.iter().any(|&h| {
                    let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                    let c = self.g_nodes[self.bonds[pair].g_node].identity_class;
                    c > 0 && c == class
                });
                if tangent {
                    return true;
                }
                if self.my_set(p).is_some() && self.my_set(p) == self.my_set(q) {
                    not_ported(
                        "constrained_at_compute_time of two ends in one set in rearrange_g_gtang_singular_tangent",
                        0x51_b210,
                    );
                }
                let (kp, kq) = (self.geometry(p).kind.0, self.geometry(q).kind.0);
                if self.an_alias_parametric(p) || self.an_alias_parametric(q) || kp == 0 || kq == 0 {
                    continue;
                }
                if kp == 1 && kq == 1 {
                    continue;
                }
                let near = crate::system::partition::measures::geometries_tangent(
                    &self.bond_geometry(p),
                    &self.bond_geometry(q),
                    linear,
                    &globals,
                );
                if near && kp != 3 && kq != 3 {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_foa_d_node_data::tangent()` (slot 38, 0x502080): the d node has the type 7 (TANGENT). O(1).
    fn foa_tangent(&self, pr: &FoaProcessor, c: Id<CData>) -> bool {
        matches!(pr.c_data[c].v, CNode::D(d) if self.d_nodes[d].kind.0 == 7)
    }

    /// `DCM2_foa_d_node_data::incidence()` (slot 39, 0x5038f0): a COINCIDENT that is not renormalised (slot 82), or a
    /// renormalised one whose end types can be coincident (`DCM2_can_be_coincident` of the first and the second end).
    /// O(1).
    fn foa_incidence(&self, pr: &FoaProcessor, c: Id<CData>) -> bool {
        let CNode::D(d) = pr.c_data[c].v else { return false };
        if self.d_nodes[d].kind.0 != COINCIDENT {
            return false;
        }
        if !self.d_renormalised(d) {
            return true;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        can_be_coincident(
            self.geometry(self.bonds[h1].g_node).kind.0,
            self.geometry(self.bonds[h2].g_node).kind.0,
        )
    }

    /// `DCM2_foa_g_data::replace_unsatisfied_identity()` (0x530b00): for a point whose only record is a d node with
    /// the bit 0 of +296 and a system variable, the search of a coincident partner in the point class, which replaces
    /// the record with a `DCM2_foa_unsatisfied_identity_data`. O(n).
    fn foa_replace_unsatisfied_identity(&mut self, pr: &FoaProcessor, data: Id<FoaData>) {
        let g = pr.data[data].g;
        if self.geometry(g).kind.0 != 0 {
            return;
        }
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let Some(c) = pr.c_lists[list].head() else { return };
        let CNode::D(d) = pr.c_data[c].v else { return };
        if self.d_nodes[d].flags & 1 == 0 {
            return;
        }
        if !self.foa_system_variable(CNode::D(d)) {
            return;
        }
        not_ported(
            "the point class search of DCM2_foa_g_data::replace_unsatisfied_identity",
            0x53_0b00,
        );
    }

    /// The first n radius bonds of `g` (the list +176 from the head, n the active count +16). O(r).
    fn foa_active_radius_bonds(&self, g: Id<GNode>) -> Vec<Id<super::super::nodes::RadiusBond>> {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return Vec::new();
        };
        let count = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(count)
            .collect()
    }

    /// `DCM2_foa_g_data::process_internal_constraints()` (0x51ba00): the r node of each active radius bond of the node.
    /// An r node with a variable (+128), a system variable, or a radius freedom with no fixed value gets its FOA data
    /// (slot 132, `allocate_foa_data`). Each other r node fixes the freedom of its internal component
    /// (`internal_freedom_component`). O(r·n).
    fn foa_process_internal_constraints(&self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        let g = pr.data[data].g;
        for h in self.foa_active_radius_bonds(g) {
            let r = self.radius_bonds[h].r_node;
            if self.r_radius_freedom(r).is_some() {
                not_ported(
                    "DCM2_radius_freedom::fixed_value in process_internal_constraints",
                    0x51_ba00,
                );
            }
            if self.r_nodes[r].variable.is_some() || self.foa_system_variable(CNode::R(r)) {
                self.foa_allocate_r_data(pr, r, data);
                continue;
            }
            let component = i32::try_from(self.internal_freedom_component(r)).unwrap_or(i32::MAX);
            // The original keeps the last freedom of the walk if no freedom has the component: the first freedom of
            // the walk with the component, else the r node +128 (null here, thus a crash). The port stops there.
            let f = pr.data[data]
                .freedom_of_component(component, &pr.freedoms)
                .expect("a freedom of the node has the internal component of the r node");
            pr.freedoms[f].status = FIXED;
        }
    }

    /// Slot 132 of an r node (`allocate_foa_data(data, null)`) for the FOA data `data`: a `DCM2_foa_r_node_data`
    /// (vtable 0xDD19A0, 0x68 bytes, one row) at the head of the constraint list, and the pointer +192 of the r node.
    /// `DCM2_r_node::allocate_foa_data` (0x53e440) makes no data for a drag construction (slot 88, the bit 1 of
    /// +248). The directed and the pattern value r nodes have the same function. `DCM2_renormalise_r_node`
    /// (0x53e500) has no drag test, but its radius freedom stops before. The `initialise` of the data (0x501ef0) is
    /// empty. O(1).
    pub(super) fn foa_allocate_r_data(&self, pr: &mut FoaProcessor, r: Id<RNode>, data: Id<FoaData>) {
        if self.r_nodes[r].lock.is_some() {
            not_ported(
                "DCM2_lock_r_node::allocate_foa_data (DCM2_foa_lock_r_node_data)",
                0x53_e4c0,
            );
        }
        if self.r_nodes[r].renormalise.is_some() {
            not_ported("DCM2_renormalise_r_node::allocate_foa_data of the FOA", 0x53_e500);
        }
        if self.r_nodes[r].drag_construction {
            return;
        }
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let c = pr.c_data.insert(CData {
            links: Links::default(),
            kind: CDataKind::RNode,
            v: CNode::R(r),
            variable: false,
            variable_freedoms: None,
            rows: 1,
            apply: None,
            n_unfixed: 0,
            unfixed: [0, 0],
            auxiliary: [None, None],
            parameters: [0, 0],
        });
        move_to_list(&mut pr.c_data, &mut pr.c_lists, c, Some(list), None);
        pr.r_data.insert(r, c);
    }

    /// The freedom of the internal component of the r node `r` (`internal_freedom_component`) in the FOA data of
    /// its g node (the g node of the list of its radius bond), or `None` if that node has no data yet. O(n).
    fn foa_r_internal_freedom(&self, pr: &FoaProcessor, r: Id<RNode>) -> Option<Id<FreedomNode>> {
        let g = self.radius_bonds[self.r_nodes[r].bond].g_node;
        let data = *pr.g_data.get(&g)?;
        let component = i32::try_from(self.internal_freedom_component(r)).unwrap_or(i32::MAX);
        Some(
            pr.data[data]
                .freedom_of_component(component, &pr.freedoms)
                .expect("freedom_node_of_ngp (0x51f300) finds the internal component of the r node"),
        )
    }

    /// The freedom 0 of the FOA data of the variable of the v node `v` (`DCM2_foa_data::freedom_node(0)`), or
    /// `None` for a v node with no variable.
    ///
    /// # Panics
    ///
    /// If the variable has no FOA data: the original reads a null pointer there.
    fn foa_variable_freedom(&self, pr: &FoaProcessor, v: VNode) -> Option<Id<FreedomNode>> {
        let g = self.v_variable_g(v)?;
        let data = *pr.g_data.get(&g).expect("the variable of a v node has its FOA data");
        Some(pr.data[data].current()[0])
    }

    /// `DCM2_foa_r_node_data::collect_supports(list, data, check)` (0x506020) of the record `c` of the r node `r`:
    /// the freedom of the internal component, then the freedom 0 of the variable (+128), go onto a stack, and
    /// `collect_excluded_unfixed` moves them into `list`. The freedom of the radius freedom (slot 163) stops before
    /// ([`Self::foa_process_internal_constraints`]). Without `check`, a system variable sets the byte +80 and gets its
    /// constraint freedom (`allocate_variable_freedom`). O(n).
    ///
    /// # Panics
    ///
    /// If the g node of the r node has no FOA data: the original reads a null pointer there.
    fn foa_r_collect_supports(
        &self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        r: Id<RNode>,
        list: Id<NodeList<FreedomNode>>,
        (data, check): (Option<Id<FoaData>>, bool),
    ) {
        let mut stack = Vec::new();
        stack.push(
            self.foa_r_internal_freedom(pr, r)
                .expect("the g node of an r node has its FOA data"),
        );
        if let Some(f) = self.foa_variable_freedom(pr, VNode::R(r)) {
            stack.push(f);
        }
        Self::foa_collect_excluded_unfixed(pr, list, &stack, data);
        if !check && self.foa_system_variable(CNode::R(r)) {
            pr.c_data[c].variable = true;
            self.foa_allocate_variable_freedom(pr, c, list);
        }
    }

    /// `DCM2_foa_r_node_data::write_derivatives(A1, data, A2, list, row)` (0x5053d0) of the record `c` of the r node
    /// `r`. Each freedom that is not fixed adds its term in the row `row` at its column (+112): in A2 if the freedom
    /// is in `list` (the local supports), else in A1. The freedom of the internal component adds −1.0 to A2 or 1.0
    /// to A1. The freedom 0 of the variable and, with the byte +80, the constraint freedom add 1.0 to A2 or −1.0 to
    /// A1. O(n).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn foa_r_write_derivatives(
        &self,
        pr: &FoaProcessor,
        c: Id<CData>,
        r: Id<RNode>,
        a1: &mut Matrix,
        a2: &mut Matrix,
        row: i32,
    ) {
        let list = pr.named.local_supports;
        let mut add = |f: Id<FreedomNode>, sign: f64| {
            let node = &pr.freedoms[f];
            if node.status == FIXED {
                return;
            }
            if pr.list_of(f) == Some(list) {
                add_at(a2, row, node.column, -sign);
            } else {
                add_at(a1, row, node.column, sign);
            }
        };
        if let Some(f) = self.foa_r_internal_freedom(pr, r) {
            add(f, 1.0);
        }
        if let Some(f) = self.foa_variable_freedom(pr, VNode::R(r)) {
            add(f, -1.0);
        }
        if pr.c_data[c].variable {
            let f = pr.c_data[c]
                .variable_freedoms
                .as_ref()
                .and_then(|x| x.first().copied())
                .expect("a record with the byte +80 has its constraint freedom");
            add(f, -1.0);
        }
    }

    /// `DCM2_foa_g_data::process_auxiliary_freedoms(null)` (0x51a7b0): the auxiliary freedoms of the unfixed
    /// parameters (slot 41) of the records, after the freedoms of the data, and `set_auxiliary_data` (slot 42) of each
    /// record. O(n).
    pub(super) fn foa_process_auxiliary_freedoms(
        &mut self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        mut stack: Option<&mut Vec<Id<FreedomNode>>>,
    ) {
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let records = nodes_of(&pr.c_data, &pr.c_lists, list);
        let total: i32 = records.iter().map(|&c| pr.c_data[c].n_unfixed).sum();
        pr.data[data].n_auxiliary = total;
        if total == 0 {
            return;
        }
        let independent = pr.named.independent;
        let mut auxiliary = Vec::new();
        for _ in 0..total {
            let f = pr.new_freedom(FreedomKind::Auxiliary { end: -1, d: None }, independent);
            auxiliary.push(f);
            if let Some(stack) = stack.as_deref_mut() {
                stack.push(f);
            }
        }
        pr.data[data].auxiliary = auxiliary.clone();
        pr.data[data].freedoms.extend(auxiliary.iter().copied());
        let mut k = 0;
        for c in records {
            let start = usize::try_from(k).unwrap_or(0);
            // `DCM2_foa_c_data::set_auxiliary_data` (0x50f600) of an r node data and of an e node data is empty, and
            // they have no unfixed parameter (0x50f5f0).
            let CNode::D(d) = pr.c_data[c].v else { continue };
            if pr.c_data[c].n_unfixed != 0 {
                let mut offset = start;
                if pr.c_data[c].unfixed[0] > 0 {
                    let f = auxiliary[offset];
                    pr.c_data[c].auxiliary[0] = Some(f);
                    pr.freedoms[f].kind = FreedomKind::Auxiliary { end: 0, d: Some(d) };
                    offset += 1;
                }
                if pr.c_data[c].unfixed[1] > 0 {
                    let f = auxiliary[offset];
                    pr.c_data[c].auxiliary[1] = Some(f);
                    pr.freedoms[f].kind = FreedomKind::Auxiliary { end: 1, d: Some(d) };
                }
            }
            k += pr.c_data[c].n_unfixed;
        }
    }

    /// `DCM2_foa_data::collect_supports()` (0x519df0): slot 31 (`collect_supports(local supports, data, false)`) of
    /// each record, and the sum of their rows (+96). O(n) plus the records.
    fn foa_collect_supports(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) -> i32 {
        match pr.data[data].kind {
            DataKind::InSet => return self.foa_in_set_collect_supports(pr, data),
            DataKind::SubsequentFix => return Self::foa_subsequent_fix_collect_supports(pr, data),
            DataKind::SubsequentCompute => return Self::foa_indirect_collect_supports(pr, data),
            DataKind::ResolvedSet => return self.foa_resolved_collect_supports(pr, data),
            // Slot 12 of the regenerating data is 0x519f20, which gives 0.
            DataKind::Regenerating => return 0,
            DataKind::Numerical => return self.foa_subdiagram_collect_supports(pr, data),
            _ => {}
        }
        let Some(list) = pr.data[data].constraints else {
            return 0;
        };
        let supports = pr.named.local_supports;
        let mut rows = 0;
        for c in nodes_of(&pr.c_data, &pr.c_lists, list) {
            self.foa_c_collect_supports(pr, c, supports, Some(data), false);
            rows += pr.c_data[c].rows;
        }
        rows
    }

    /// Slot 31 of a constraint data (`collect_supports(list, data, check)`): [`Self::foa_d_collect_supports`],
    /// [`Self::foa_r_collect_supports`], or [`Self::foa_e_collect_supports`]. With `check`, a system variable gets no
    /// constraint freedom. O(n).
    pub(super) fn foa_c_collect_supports(
        &mut self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        list: Id<NodeList<FreedomNode>>,
        data: Option<Id<FoaData>>,
        check: bool,
    ) {
        match pr.c_data[c].v {
            CNode::D(_) => self.foa_d_collect_supports(pr, c, list, (data, check)),
            CNode::R(r) => self.foa_r_collect_supports(pr, c, r, list, (data, check)),
            CNode::E(e) => self.foa_e_collect_supports(pr, c, e, list, (data, check)),
        }
    }

    /// `DCM2_foa_d_node_data::collect_supports(list, data, check)` (0x50d570): the unfixed freedoms of the two bonds
    /// (`DCM2_h_node::stack_unfixed_freedoms`) go into `list` (`collect_excluded_unfixed`), then
    /// `collect_extra_supports` (slot 55). O(n).
    fn foa_d_collect_supports(
        &mut self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        list: Id<NodeList<FreedomNode>>,
        (data, check): (Option<Id<FoaData>>, bool),
    ) {
        let CNode::D(d) = pr.c_data[c].v else {
            not_ported(
                "collect_supports of a constraint data that is not a d node data",
                0x50_d570,
            );
        };
        let mut stack = Vec::new();
        for h in self.d_nodes[d].bonds {
            self.foa_stack_unfixed_freedoms(pr, h, &mut stack);
        }
        Self::foa_collect_excluded_unfixed(pr, list, &stack, data);
        self.foa_collect_extra_supports(pr, c, list, (data, check));
    }

    /// `DCM2_foa_freedom_node_list::collect_excluded_unfixed(stack, data)` (0x53a2e0): each freedom of the stack, from
    /// the last push, that is not a freedom of `data`, is not fixed, and is not in `list`, goes to the tail of `list`.
    /// O(s·n).
    pub(super) fn foa_collect_excluded_unfixed(
        pr: &mut FoaProcessor,
        list: Id<NodeList<FreedomNode>>,
        stack: &[Id<FreedomNode>],
        data: Option<Id<FoaData>>,
    ) {
        let excluded: HashSet<Id<FreedomNode>> = data
            .map(|x| pr.data[x].current().iter().copied().collect())
            .unwrap_or_default();
        for &f in stack.iter().rev() {
            if !excluded.contains(&f) && pr.freedoms[f].status != FIXED && pr.list_of(f) != Some(list) {
                pr.move_freedom(f, list);
                pr.freedom_to_tail(f);
            }
        }
    }

    /// `DCM2_h_node::stack_unfixed_freedoms(stack)` (0x50cc10) of the bond `h`: the freedoms of the g node of the bond
    /// that the d node of the bond constrains, by the d node type and the geometry type, if they are not fixed. O(n).
    ///
    /// A regenerating g node (`DCM2_foa_processor::regenerating`) whose d node is not an interpolation d node (slot
    /// 255, `interp_d_node`: the port makes no `DCM2_interp_d_node`) gives each freedom of its data that is not fixed,
    /// then for an offset node (slot 12 of the node data) each freedom of the data of its offset base that is not
    /// auxiliary and not fixed.
    fn foa_stack_unfixed_freedoms(&self, pr: &FoaProcessor, h: Id<Bond>, stack: &mut Vec<Id<FreedomNode>>) {
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind.0;
        let gtype = self.geometry(g).kind.0;
        let radius_partner = self.foa_radius_only_partner(g);
        let position_partner = self.position_only_partner(g).is_some();
        let data = pr.g_data.get(&g).copied();
        if self.foa_regenerating(g) {
            let own = data.expect("the regenerating g node of a support has its FOA data");
            stack.extend(
                pr.data[own]
                    .current()
                    .iter()
                    .copied()
                    .filter(|&f| pr.freedoms[f].status != FIXED),
            );
            if self.g_nodes[g].offset_parent.is_some() {
                let base = self.offset_base(g);
                let own = *pr.g_data.get(&base).expect("the offset base has its FOA data");
                let current = pr.data[own].current();
                let count = current
                    .len()
                    .saturating_sub(usize::try_from(pr.data[own].n_auxiliary).unwrap_or(0));
                stack.extend(
                    current[..count]
                        .iter()
                        .copied()
                        .filter(|&f| pr.freedoms[f].status != FIXED),
                );
            }
            return;
        }
        let mut push = |component: i32| {
            let data = data.expect("the g node of a support has its FOA data");
            let f = pr.data[data]
                .freedom_of_component(component, &pr.freedoms)
                .expect("freedom_node_of_ngp (0x51f300) finds the component");
            if pr.freedoms[f].status != FIXED {
                stack.push(f);
            }
        };
        match kind {
            0 | 6 | 7 | 15 | 55 | 76 | 77 => {
                let no_radius = !radius_partner;
                match gtype {
                    0 | 12 | 16 => {
                        push(0);
                        push(1);
                    }
                    1 => {
                        if !position_partner {
                            push(0);
                        }
                        push(1);
                    }
                    2 => {
                        push(0);
                        push(1);
                        if no_radius && !self.to_circle_centre(h) {
                            push(2);
                        }
                    }
                    3 => {
                        if !position_partner {
                            push(0);
                            push(1);
                        }
                        push(2);
                        if no_radius {
                            push(3);
                            push(4);
                        }
                    }
                    4 | 5 | 6 | 10 | 17 | 26 => {
                        push(0);
                        push(1);
                        push(2);
                    }
                    7 | 25 => {
                        push(0);
                        push(1);
                        push(2);
                        push(3);
                    }
                    11 | 13 => push(0),
                    14 | 27 | 18 | 19 | 20 | 21 => {
                        not_ported(
                            "stack_unfixed_freedoms of all the freedoms of the geometry type",
                            0x50_cc10,
                        );
                    }
                    _ => {}
                }
            }
            1 | 4 | 5 | 67 => match gtype {
                1 | 16 => push(1),
                3..=6 | 18..=21 => push(2),
                _ => {}
            },
            2 | 43 => {
                if u32::try_from(gtype).is_ok_and(|t| t <= 17 && (0x2_100D_u32 >> t) & 1 != 0) {
                    push(0);
                    push(1);
                }
            }
            12 => {
                if gtype != 12 {
                    push(2);
                }
            }
            17 | 71 | 72 => push(0),
            44 => push(3),
            45 => push(4),
            49 => match gtype {
                3 => {
                    push(2);
                    push(3);
                    push(4);
                }
                1 => push(1),
                2 => {
                    push(0);
                    push(1);
                }
                4..=6 => push(2),
                _ => {}
            },
            40 | 41 | 42 | 47 | 48 | 62 | 64 | 65 => {
                // Slot 304 (`rigid_copy_base`) of a copy node selects the switch of the types 0 and 6. Slot 303
                // (`copy_parent`, 0x31d7d0) gives a node pointer, whose low byte is never 1, thus v15 is set: no
                // angle of a line and no component 2 of an ellipse.
                if self.g_nodes[g].copy_of.is_some() {
                    not_ported("stack_unfixed_freedoms of a copy node for the d node type", 0x50_cc10);
                }
                let radius = kind == 62;
                match gtype {
                    0 | 12 | 16 => {
                        push(0);
                        push(1);
                    }
                    2 => {
                        push(0);
                        push(1);
                        if radius && !self.to_circle_centre(h) {
                            push(2);
                        }
                    }
                    3 => {
                        if radius {
                            push(3);
                            push(4);
                        }
                    }
                    4 | 5 | 6 | 10 | 17 | 26 => {
                        push(0);
                        push(1);
                        push(2);
                    }
                    7 | 25 => {
                        push(0);
                        push(1);
                        push(2);
                        push(3);
                    }
                    11 | 13 => push(0),
                    14 | 18..=21 | 27 => {
                        not_ported(
                            "stack_unfixed_freedoms of all the freedoms of the geometry type for the d node type",
                            0x50_cc10,
                        );
                    }
                    _ => {}
                }
            }
            73..=75 => {
                let geometry_bits = self.geometry(g).type_bit & 0xF_047F != 0;
                match (kind, gtype) {
                    (75, 2 | 12) => push(2),
                    (75, 1) => {}
                    _ if !geometry_bits => push(0),
                    (73 | 74, 1) => push(1),
                    _ => not_ported(
                        "stack_unfixed_freedoms of the freedoms of the data for the d node types 73 thru 75",
                        0x50_cc10,
                    ),
                }
            }
            _ => {}
        }
    }

    /// Slot 60 of a g node (`radius_only_partner`, 0x…): the port has no radius-only partner of a split, thus `false`
    /// for a node that is not a split radius child. O(1).
    fn foa_radius_only_partner(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].radius_child() {
            not_ported(
                "DCM2_g_node::radius_only_partner of a radius child in the FOA",
                0x50_cc10,
            );
        }
        false
    }

    /// `DCM2_foa_d_node_data::collect_extra_supports(list, data, check)` (0x505a20): the freedom 0 of the variable of
    /// the d node (+128), of an equal size, and of the p nodes of the parameters, then `collect_excluded_unfixed`.
    /// Without `check`, a system variable sets the byte +80 and gets its constraint freedoms
    /// (`allocate_variable_freedom`). O(n).
    fn foa_collect_extra_supports(
        &mut self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        list: Id<NodeList<FreedomNode>>,
        (data, check): (Option<Id<FoaData>>, bool),
    ) {
        let CNode::D(d) = pr.c_data[c].v else { return };
        let mut stack = Vec::new();
        if let Some(v) = self.v_variable_g(VNode::D(d)) {
            let vd = *pr.g_data.get(&v).expect("the variable of a d node has its FOA data");
            let f = pr.data[vd].current()[0];
            if pr.freedoms[f].status != FIXED {
                stack.push(f);
            }
        }
        if self.d_nodes[d].equal.is_some() && self.foa_d_equal_size(d) {
            not_ported("DCM2_d_node::equal_size of a d node in the FOA", 0x40_1e80);
        }
        stack.extend(self.foa_p_node_supports(pr, c, d));
        Self::foa_collect_excluded_unfixed(pr, list, &stack, data);
        if !check && self.foa_system_variable(CNode::D(d)) {
            pr.c_data[c].variable = true;
            self.foa_allocate_variable_freedom(pr, c, list);
        }
    }

    /// `DCM2_d_node::equal_size()` (slot 77, 0x401e80): the equal size of the hes node of the handler (+288). The
    /// port asks only whether the d node has a handler with a hes node.
    pub(super) fn foa_d_equal_size(&self, d: Id<DNode>) -> bool {
        matches!(
            self.d_nodes[d].equal,
            Some(super::super::equal_distance::EqualLink::Handler { .. })
        )
    }

    /// `DCM2_foa_c_data::allocate_variable_freedom(list, null)` (0x505820): a constraint freedom in `list` for each
    /// constraint (slot 64) of the v node. The freedoms of an earlier call go first. O(n).
    pub(super) fn foa_allocate_variable_freedom(
        &self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        list: Id<NodeList<FreedomNode>>,
    ) {
        if pr.c_data[c].variable_freedoms.is_some() {
            not_ported(
                "the erase of the earlier variable freedoms of allocate_variable_freedom",
                0x50_5820,
            );
        }
        let v = pr.c_data[c].v;
        // Slot 62 of the v node (`n_constraints`): `DCM2_r_node::n_constraints` (0x93dd30) and the e node give 1. The
        // lock and the renormalise r nodes have no data here.
        let count = match v {
            CNode::D(d) => self.d_nodes[d].rows,
            CNode::R(_) | CNode::E(_) => 1,
        };
        let mut freedoms = Vec::new();
        for index in 0..count {
            freedoms.push(pr.new_freedom(
                FreedomKind::Constraint {
                    v,
                    index,
                    internal_preference: false,
                },
                list,
            ));
        }
        pr.c_data[c].variable_freedoms = Some(freedoms);
    }

    /// `DCM2_foa_processor::system_variable(v)` (0x537400): `false` for a v node with a variable. With the kept result
    /// "not satisfied", a COINCIDENT of two lines that are not parallel goes on, and each other such d node gives
    /// `true`. Then a d node gives `true` if it has no equal size, is not rigid, has no fixed value, is not directed,
    /// and is not of the type 66. A system d node of a partition with the last command 4 goes to that test at once.
    /// O(1).
    pub(super) fn foa_system_variable(&self, v: CNode) -> bool {
        if v.v_node().is_some_and(|v| self.v_variable_g(v).is_some()) {
            return false;
        }
        let d = match v {
            CNode::D(d) => d,
            // An r node: with the kept result "not satisfied", slot 65 (`actual_d_node`) is null, thus `true`. Else
            // slot 69 (`actual_r_node`) is the r node, and the result is that it is not rigid (+232 bit 0). The port
            // keeps no satisfied result of an r node, thus only the second test applies.
            CNode::R(r) => return !self.r_nodes[r].rigid,
            // An e node has no variable, and slot 69 gives the e node itself: the same two tests as an r node, with the
            // rigid flag of `set_rigid_flag(i_am_rigid())` ([`System::e_i_am_rigid`]).
            CNode::E(e) => return !self.e_i_am_rigid(e),
        };
        let p = self.partition_of_d(d);
        let direct = self.d_system(d) && self.partitions[p].last_command == 4;
        if !direct && self.satisfied_cache.get(&d) == Some(&false) {
            if self.d_nodes[d].kind.0 == 12 {
                not_ported("system_variable of an unsatisfied d node of the type 12", 0x53_7400);
            }
            if self.d_nodes[d].kind.0 != COINCIDENT {
                return true;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            if self.geometry(g1).kind.0 != 1 || self.geometry(g2).kind.0 != 1 {
                return true;
            }
            not_ported(
                "DCM2_vec_2d::parallel of an unsatisfied COINCIDENT of two lines in system_variable",
                0x53_7400,
            );
        }
        // Slot 74 (`original_vn`) gives slot 160 (`renormalise_d_node`), which is the d node itself for each class of
        // d node. Slot 75 (`fixed_value`) has its own function for a renormalised d node ([`System::d_fixed_value`]).
        if self.d_fixed_value(d) {
            return false;
        }
        // Slot 82 is `renormalised` (`true` only for a renormalised d node), not `directed`: the two base functions are
        // one code (they give 0), thus the symbol of the slot in the vtable of a plain d node is `directed`.
        !self.foa_d_equal_size(d) && !self.d_nodes[d].rigid && !self.d_renormalised(d) && self.d_nodes[d].kind.0 != 66
    }

    /// `DCM2_foa_data::populate_derivative_matrices(A1, A2)` (0x519e70): slot 33 (`write_derivatives`) of each record
    /// with its first row. O(n·m).
    pub(super) fn foa_populate_derivative_matrices(
        &mut self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
    ) {
        match pr.data[data].kind {
            DataKind::InSet => return self.foa_in_set_populate(pr, data, a1, a2),
            DataKind::SubsequentFix => return self.foa_subsequent_fix_populate(pr, data, a1, a2),
            DataKind::SubsequentCompute | DataKind::ResolvedSet => {
                return self.foa_indirect_populate(pr, data, a1, a2);
            }
            DataKind::Variable => return self.foa_variable_populate(pr, data, a1, a2),
            DataKind::Numerical => return self.foa_subdiagram_populate(pr, data, a1, a2),
            _ => {}
        }
        let Some(list) = pr.data[data].constraints else { return };
        let mut row = 0;
        for c in nodes_of(&pr.c_data, &pr.c_lists, list) {
            match pr.c_data[c].v {
                CNode::D(_) => self.foa_write_derivatives(pr, c, data, a1, a2, row),
                CNode::R(r) => self.foa_r_write_derivatives(pr, c, r, a1, a2, row),
                CNode::E(e) => self.foa_e_write_derivatives(pr, c, e, a1, a2, row),
            }
            row += pr.c_data[c].rows;
        }
    }

    /// The numeric geometry of the g node `g` for the derivatives of a d node: `DCM2_numeric_geometry(geometry, L, A)`
    /// (0x74f4d0) and `init_for_foa(scales, centre)` (0x74eeb0). The reference point is the FOA centre of the data of
    /// `g` if it is valid, (0, 0) for the types 7 thru 10, and `value(true)` (slot 169) for the types of the mask
    /// 0xF847F. The angle scale is the first derivative scale. O(1).
    pub(super) fn foa_numeric_geometry(&self, pr: &FoaProcessor, g: Id<GNode>) -> FoaEnd {
        let kind = self.geometry(g).kind;
        if !matches!(kind.0, 0..=6 | 12) {
            not_ported(
                &format!(
                    "DCM2_foa_d_node_data::write_derivatives with an end of the type {} (not a point, a line, a \
                     circle, or a curve)",
                    kind.0
                ),
                0x50_aec0,
            );
        }
        // The constructor of the numeric geometry reads no value: the derivatives read the geometry. The port takes the
        // value with no read log, and records the reads of a geometry with no cache where the original reads.
        // A spline, a conic, and a parametric curve keep no value in the numeric geometry: the parametric functions
        // read their curve data.
        let value = match kind.0 {
            // An ellipse keeps its value in its cache: the slots 55 thru 58 with `true` read no callback.
            3 => self.node_present_value(g),
            4 => GeometryValue::Parametric,
            5 => GeometryValue::Spline,
            6 => GeometryValue::Conic,
            _ => self.quiet_view_value(g),
        };
        let data = *pr.g_data.get(&g).expect("the end of a d node has its FOA data");
        let reference = self.foa_reference(g, pr.data[data].centre, &value);
        let geometry = NumericGeometry {
            value,
            fixed_radius: kind == GeometryKind::FIXED_RADIUS_CIRCLE,
            reference,
            angle_scale: pr.scales[0],
            reversed: false,
        };
        let r = &self.globals.resolutions;
        let end = if matches!(kind.0, 4..=6) {
            // `zero_derivatives` (0x74f260) of a parametric curve: the step limit π/8·S of the angle component 2. The
            // analysis reads only the derivatives.
            let mut step_limits = [r.linear / r.angular; crate::measure::derivative::COMPONENTS];
            step_limits[2] = core::f64::consts::FRAC_PI_8 * geometry.angle_scale;
            GeometryDerivatives {
                values: [0.0; crate::measure::derivative::COMPONENTS],
                step_limits,
            }
        } else {
            crate::measure::derivative::zero_derivatives(&geometry, r.linear, r.angular)
        };
        let derivatives = ParametricDerivatives {
            end,
            parameter: 0.0,
            parameter_limit: r.linear / r.angular,
        };
        FoaEnd {
            g,
            geometry,
            derivatives,
        }
    }

    /// The reference point of `init_for_foa(scales, centre)` (0x74eeb0) for the g node `g` with the value `value`:
    /// the centre if it is valid, (0, 0) for the types 7 thru 10, and `value(true)` (slot 169) for the types of the
    /// mask 0xF847F. O(1).
    pub(super) fn foa_reference(&self, g: Id<GNode>, centre: Option<Vec2>, value: &GeometryValue) -> Vec2 {
        let kind = self.geometry(g).kind;
        match centre {
            Some(centre) => centre,
            None if (7..=10).contains(&kind.0) => Vec2::new(0.0, 0.0),
            None if u32::try_from(kind.0).is_ok_and(|t| t < 32 && (VALUE_REFERENCE_TYPES >> t) & 1 != 0) => {
                match *value {
                    GeometryValue::Point { position } => position,
                    GeometryValue::Line { point, .. } => {
                        // `DCM2_line::value(true)` (slot 169): `line_base_point`.
                        self.record_line_reads(g, &[crate::system::no_cache::LineRead::Point]);
                        point
                    }
                    GeometryValue::Circle { centre, .. } => centre,
                    // `value(true)` of a curve: the centre of an ellipse (0x43eb00), the start of a spline (0x5dd270),
                    // the point at 0.5 of a conic (0x306080), and the point at the lower limit of a parametric curve
                    // (0x76d280). The curves have a cache, thus no read sends a callback.
                    _ => self.bond_geometry(g).value(&self.bond_globals().view),
                }
            }
            None => Vec2::new(0.0, 0.0),
        }
    }

    /// `DCM2_foa_d_node_data::write_derivatives(A1, data, A2, list, row)` (0x50aec0): for each constraint k of the d
    /// node, the derivatives (slot 53) of the two ends. A1 adds the derivative of each freedom of `data` that is not
    /// fixed at (row + k, +112), and A2 gets the negated derivative of each support of `list` at (row + k, +112). Then
    /// `write_extra_derivatives` (slot 26). O(k·(n + s)).
    pub(super) fn foa_write_derivatives(
        &mut self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
        row: i32,
    ) {
        let CNode::D(d) = pr.c_data[c].v else {
            not_ported(
                "write_derivatives of a constraint data that is not a d node data",
                0x50_aec0,
            );
        };
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let mut n1 = self.foa_numeric_geometry(pr, g1);
        let mut n2 = self.foa_numeric_geometry(pr, g2);
        let rows = self.d_nodes[d].rows;
        let list = pr.named.local_supports;
        let parameters = pr.c_data[c].parameters;
        for k in 0..rows {
            if parameters == [0, 0] {
                let [d1, d2] = self.foa_d_derivatives(d, [g1, g2], [&n1.geometry, &n2.geometry], k, pr.scales[0]);
                n1.derivatives.end = d1;
                n2.derivatives.end = d2;
            } else {
                let [d1, d2] = self.foa_parametric_derivatives(pr, d, [&n1, &n2]);
                n1.derivatives = d1;
                n2.derivatives = d2;
            }
            let r = row + k;
            for f in pr.data[data].current().to_vec() {
                if pr.freedoms[f].status == FIXED {
                    continue;
                }
                if let Some(value) = self.foa_end_derivative(pr, f, d, [&n1, &n2]) {
                    add_at(a1, r, pr.freedoms[f].column, value);
                }
            }
            for s in pr.list_nodes(list) {
                if let Some(value) = self.foa_end_derivative(pr, s, d, [&n1, &n2]) {
                    set_at(a2, r, pr.freedoms[s].column, -value);
                }
            }
            self.foa_write_extra_derivatives(pr, c, data, a1, a2, r, k);
        }
        // The rows of the parameter equations: with t nodes in the global data (+148, +152) the unfixed parameters
        // (+116, +120) decide, else the parameters (+144, +148).
        let p = self.partition_of_d(d);
        let written = if self.partitions[p].global_data.t_nodes > 0 {
            pr.c_data[c].unfixed
        } else {
            parameters
        };
        let mut r = row + rows;
        for (end, &count) in written.iter().enumerate() {
            if count > 0 {
                self.foa_write_parameter_eqn_derivatives(pr, (c, d), data, a1, a2, [&mut n1, &mut n2], end == 1, r);
                r += 1;
            }
        }
        if self.foa_regenerating(g1) || self.foa_regenerating(g2) {
            self.foa_write_regenerating_derivatives(pr, c, data, a1, a2, row);
        }
    }

    /// `DCM2_foa_d_node_data::derivatives(ng1, ng2, k)` (0x502540) of a d node with no parameter:
    /// `DCM2_derivatives::dm_derivatives` (0x3f48e0) with the data of the d node (slot 40, +112), the circle root of
    /// the chirality 1, the component k, no shared angle freedoms, `concentric`, and `an_internal_equal_distance`. The
    /// g2 byte +104 is `solving_for_foa`, which is set during the analysis. The angle scale is the first derivative
    /// scale of the processor (the derivatives object +80 refers to the scales +32). O(1).
    fn foa_d_derivatives(
        &self,
        d: Id<DNode>,
        ends: [Id<GNode>; 2],
        numeric: [&NumericGeometry; 2],
        k: i32,
        angle_scale: f64,
    ) -> [GeometryDerivatives; 2] {
        let node = &self.d_nodes[d];
        let row = DerivativeRow {
            kind: node.data.kind,
            data_root: node.data.roots[1],
            circle_root: CircleRoot(node.circle_roots[1]),
            component: k,
            shared_line_angle_freedoms: false,
            concentric: self.concentric(ends[0], ends[1]),
            internal_equal_distance: self.an_internal_equal_distance(d),
        };
        let r = &self.globals.resolutions;
        let ctx = DerivativeContext {
            linear: r.linear,
            angular: r.angular,
            zero: r.relative,
            angle_scale,
            g2_byte_104: self.globals.solving_for_foa,
        };
        self.dm_derivatives_reads(row.kind, ends, false, ctx.g2_byte_104);
        let curve = |first: bool| self.foa_curve_end(d, ends, numeric, first);
        crate::measure::derivative::dm_derivatives_with_curve(numeric[0], numeric[1], &row, &ctx, None, curve)
    }

    /// The help-parameter data of the ellipse end of the d node `d` for `dm_derivatives` (0x3f48e0) in the analysis:
    /// P(t) and P′(t) at the help parameter t of the end ([`System::curve_end_point`]), and
    /// `DCM2_numeric_geometry::radii_derivatives(t, …)` (0x74efc0) of the numeric geometry of `init_for_foa`
    /// (0x74eeb0). `first` selects g1 as the curve. O(k) in the iterations of the projection.
    ///
    /// `init_for_foa` writes the parameter scale +48 = 1/(2π) for a circle and an ellipse (the types 2 and 3). The
    /// constructor (0x74f4d0) writes 1.0 for the other types.
    ///
    /// # Panics
    ///
    /// For an offset geometry: `DCM2_numeric_geometry::offset_derivatives` (0x74efd0) has no port in the analysis.
    fn foa_curve_end(
        &self,
        d: Id<DNode>,
        ends: [Id<GNode>; 2],
        numeric: [&NumericGeometry; 2],
        first: bool,
    ) -> crate::measure::derivative::CurveEnd {
        let index = usize::from(!first);
        let g = ends[index];
        let geometry = self.geometry(g);
        if geometry.type_bit & OFFSET_TYPE_BITS != 0 {
            not_ported(
                "offset_derivatives of an offset curve end in dm_derivatives of the FOA",
                0x74_efd0,
            );
        }
        let at = self.curve_end_point(d, ends, first);
        let kind = geometry.kind.0;
        let end = crate::measure::parametric::ParametricEnd {
            kind,
            value: numeric[index].value,
            base: self.node_base_value(g),
            reference: numeric[index].reference,
            angle_scale: numeric[index].angle_scale,
            parameter_scale: if matches!(kind, 2 | 3) {
                f64::from_bits(0x3FC4_5F30_6DC9_C883)
            } else {
                1.0
            },
            accuracy: self.bond_globals().accuracy,
            offset: false,
            reversed: numeric[index].reversed,
            range: self.numeric_parameter_range(g),
        };
        crate::measure::derivative::CurveEnd {
            at,
            radii: crate::measure::parametric::radii_derivatives(&end, at.parameter),
        }
    }

    /// `DCM2_foa_c_data::write_extra_derivatives` (0x502320) with the equal size part of
    /// `DCM2_foa_d_node_data::write_extra_derivatives` (0x502420): the freedom 0 of the variable of the v node adds 1.0
    /// to A1 (a freedom of `data`) or −1.0 to A2 (a support of the list) in the row `row`, and with the byte +80 the
    /// constraint freedom k writes 1.0 into A2. O(n).
    #[allow(clippy::too_many_arguments)]
    fn foa_write_extra_derivatives(
        &self,
        pr: &FoaProcessor,
        c: Id<CData>,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
        row: i32,
        k: i32,
    ) {
        let v = pr.c_data[c].v;
        let list = pr.named.local_supports;
        if let Some(g) = v.v_node().and_then(|v| self.v_variable_g(v)) {
            let vd = *pr.g_data.get(&g).expect("the variable of a d node has its FOA data");
            let f = pr.data[vd].current()[0];
            if pr.data[data].has(f) {
                add_at(a1, row, pr.freedoms[f].column, 1.0);
            } else if pr.list_of(f) == Some(list) {
                add_at(a2, row, pr.freedoms[f].column, -1.0);
            }
        }
        if pr.c_data[c].variable
            && let Some(freedoms) = &pr.c_data[c].variable_freedoms
            && let Some(&f) = freedoms.get(usize::try_from(k).unwrap_or(usize::MAX))
        {
            set_at(a2, row, pr.freedoms[f].column, 1.0);
        }
        if let CNode::D(d) = v
            && self.d_nodes[d].equal.is_some()
            && self.foa_d_equal_size(d)
        {
            not_ported(
                "the equal size of DCM2_foa_d_node_data::write_extra_derivatives",
                0x50_2420,
            );
        }
    }

    /// `DCM2_foa_c_data::an_angle()` (0x50a690): a d node (slot 3) whose actual d node is an angle (slot 105). O(1).
    fn foa_c_an_angle(&self, pr: &FoaProcessor, c: Id<CData>) -> bool {
        matches!(pr.c_data[c].v, CNode::D(d) if self.d_an_angle(d))
    }

    /// `DCM2_foa_c_data::a_distance()` (0x50a6d0): a d node whose effective type (slot 155,
    /// `DCM2_dm_effective_type` of its data) is 0. O(1).
    fn foa_c_a_distance(&self, pr: &FoaProcessor, c: Id<CData>) -> bool {
        matches!(pr.c_data[c].v, CNode::D(d)
            if crate::measure::residual::effective_type(self.d_nodes[d].data.kind).0 == 0)
    }

    /// The static `common_coi_point(a, b)` (0x51a500): a point that a COINCIDENT joins to `a` and to `b`, in the bonds
    /// of each node from the head up to the first passive bond. O(b).
    fn foa_common_coi_point(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let points = |g: Id<GNode>| -> Vec<Id<GNode>> {
            let mut out = Vec::new();
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                if self.bonds[h].passive {
                    break;
                }
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let other = self.bonds[pair].g_node;
                if self.geometry(other).kind.0 == 0 && self.d_nodes[self.bonds[h].d_node].kind.0 == COINCIDENT {
                    out.push(other);
                }
            }
            out
        };
        let first = points(a);
        points(b).into_iter().any(|x| first.contains(&x))
    }

    /// `DCM2_foa_data::meaningful_generation_index()` (0x51b450) of the data `data`, behind the test of
    /// `DCM2_g_node::marker()` (slot 49) of the node: no marker, and the index has a meaning. One record gives
    /// `false`, three or more give `true`, and two records give the tests of their types. O(n).
    fn foa_meaningful(&self, pr: &FoaProcessor, data: Id<FoaData>) -> bool {
        // The subdiagram data has no g node (slot 5 gives null): `meaningful_generation_index` (0x51b8a0) gives 1.
        if pr.data[data].kind == DataKind::Numerical {
            return true;
        }
        let g = pr.data[data].g;
        if self.split_nodes.markers.contains_key(&g) {
            return false;
        }
        let Some(list) = pr.data[data].constraints else {
            return true;
        };
        let records = nodes_of(&pr.c_data, &pr.c_lists, list);
        match records.len() {
            1 => false,
            2 => {
                let ends = |c: Id<CData>| {
                    let apply = pr.c_data[c].apply?;
                    let pair = self.bonds[apply].pair?;
                    Some((self.bonds[apply].g_node, self.bonds[pair].g_node))
                };
                let (Some((own1, other1)), Some((own2, other2))) = (ends(records[0]), ends(records[1])) else {
                    return true;
                };
                let kind = |x: Id<GNode>| self.geometry(x).kind.0;
                let (c1, c2) = (records[0], records[1]);
                let circle = |x: Id<GNode>| matches!(kind(x), 2 | 12);
                match kind(own1) {
                    0 => !(kind(own2) == 0 && kind(other1) == 1) || kind(other2) != 1,
                    1 if kind(own2) == 1 => {
                        let (angle1, angle2) = (self.foa_c_an_angle(pr, c1), self.foa_c_an_angle(pr, c2));
                        let (distance1, distance2) = (self.foa_c_a_distance(pr, c1), self.foa_c_a_distance(pr, c2));
                        if (angle1 && distance2) || (angle2 && distance1) {
                            false
                        } else if kind(other1) == 0 && kind(other2) == 0 && self.foa_incidence(pr, c1) {
                            !self.foa_incidence(pr, c2)
                        } else {
                            true
                        }
                    }
                    2 | 12 if circle(own2) && self.foa_tangent(pr, c1) && self.foa_tangent(pr, c2) => {
                        if (circle(other1) && kind(other2) == 1) || (circle(other2) && kind(other1) == 1) {
                            !self.foa_common_coi_point(other1, other2)
                        } else {
                            true
                        }
                    }
                    _ => true,
                }
            }
            _ => true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn can_be_coincident_follows_the_table_of_the_original() {
        // The table at 0xb99810: 1 for the types 0 thru 6, 12, and 18 thru 21.
        let listed: Vec<i32> = (0..=22).filter(|&t| can_be_coincident(t, t)).collect();
        assert_eq!(listed, [0, 1, 2, 3, 4, 5, 6, 12, 18, 19, 20, 21]);
        assert!(can_be_coincident(0, 5) && can_be_coincident(12, 0));
        assert!(!can_be_coincident(1, 2) && !can_be_coincident(0, 7) && !can_be_coincident(-1, 0));
    }
}
