//! The FOA data of a numerical g node: `DCM2_numerical_g_node::generate_foa_data` (0x534810) and the
//! `DCM2_foa_numerical_g_node_data` (vtable 0xD919F0), a `DCM2_foa_subdiagram_data`.
//!
//! The data takes the freedoms of the members of the subdiagram of the node (+528), and the rows of the subdiagram
//! give its derivative matrices:
//!
//! 1. `initialise` (0x524c80) gives the subdiagram the derivative scales of the processor, initialises the data of
//!    each member, and processes the subdiagram for the analysis (`DCM2_subdiagram::process_for_foa`, 0x53ad80, refer
//!    to `foa_process_for_foa`). Each unknown of the subdiagram then has the freedom of its member
//!    component, or the auxiliary freedom of its help parameter, and each member freedom depends on the freedom of
//!    the record that owns its component (`create_collapsed_freedom_dependence`, 0x524360).
//! 2. `collect_supports` (0x51e0a0) gives the freedoms of the fixed neighbours the next unknowns, and the system
//!    variables of the rows their constraint freedoms. The rows are the rows of the subdiagram (+152).
//! 3. `populate_derivative_matrices` (0x52e320) writes the derivatives of the subdiagram (`DCM2_subdiagram::
//!    derivatives`, 0xabd360) into A1, the negated derivatives of the fixed neighbours into A2, and 1.0 for each
//!    constraint freedom.
//! 4. `clean_up` (0x5253d0) tidies the subdiagram up, generates the members of the sets, and gives each regenerating
//!    member with no data its data.
//!
//! The original keeps the subdiagram in the node and refers to it from the data (+176). The port takes the subdiagram
//! from the node for the generation ([`FoaProcessor::subdiagram`]) and gives it back after, with the derivative scales
//! of the constructor (the destructor 0x51d6f0 writes them back at the end of the analysis, and no reader of the
//! subdiagram comes between).

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::super::System;
use super::super::nodes::{Bond, GNode, VNode};
use super::linear::set_at;
use super::model::{
    CNode, DEPENDENT, DataKind, FIXED, FoaData, FoaProcessor, FreedomKind, FreedomNode, INDEPENDENT, NumericalData,
};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::list::NodeList;
use crate::numeric::children::{Record, index_record};
use crate::numeric::parametric_row::SubdiagramParameter;
use crate::numeric::process::{UNCONSTRAINED, required};
use crate::numeric::scales::DerivativeScales;
use crate::numeric::scaling::fixed_type;
use crate::numeric::subdiagram::{Subdiagram, VRecord};

/// The set type bits of a geometry (+28).
const SET_BITS: u32 = 0x400_0380;

/// The geometry type of a pattern star: `initialise` (0x524c80) gives it no data.
const PATTERN_STAR: i32 = 15;

/// The angle scale of a new entry of the angle array of `process_for_foa` (the constant `x` of 0x53ad80).
const NEW_ANGLE_SCALE: f64 = 1.0;

impl<F: Application> System<F> {
    /// `DCM2_numerical_g_node::generate_foa_data(processor)` (0x534810) of the numerical g node `g`: a new
    /// `DCM2_foa_numerical_g_node_data` (the constructor 0x522c30) at +408, and its generation. O(1) plus the
    /// generation.
    ///
    /// The constructor keeps a copy of the derivative scales of the subdiagram (+208), and writes no g node (+160)
    /// and no FOA centre.
    ///
    /// # Panics
    ///
    /// If `g` has no subdiagram.
    pub(super) fn foa_numerical_generate(&mut self, g: Id<GNode>, pr: &mut FoaProcessor) {
        let s = self.g_nodes[g]
            .subdiagram
            .take()
            .expect("a numerical g node holds its subdiagram");
        let saved_scales = s.scales;
        let data = pr.data.insert(FoaData::new(DataKind::Numerical, g));
        pr.g_data.insert(g, data);
        pr.numerical.insert(
            data,
            NumericalData {
                saved_scales,
                ..NumericalData::default()
            },
        );
        pr.subdiagram = Some(s);
        self.foa_data_generate(pr, data);
        let mut s = pr
            .subdiagram
            .take()
            .expect("the subdiagram stays in the processor during the generation");
        s.scales = saved_scales;
        self.g_nodes[g].subdiagram = Some(s);
    }

    /// The subdiagram of the generation of the data of a numerical g node.
    ///
    /// # Panics
    ///
    /// Outside the generation of such a data.
    fn foa_take_subdiagram(pr: &mut FoaProcessor) -> Box<Subdiagram> {
        pr.subdiagram
            .take()
            .expect("the subdiagram of the numerical g node is in the processor during its generation")
    }

    /// `DCM2_g_node_data::offset_node()` (slot 12 of the node data): the g node is an offset node. O(1).
    fn foa_offset_node(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].offset_parent.is_some()
    }

    /// The member test of `initialise` (0x524c80) and `clean_up` (0x5253d0): an offset node, or a node of a type
    /// other than 15 (a pattern star) that is not regenerating. O(b).
    fn foa_member_with_data(&self, g: Id<GNode>) -> bool {
        self.foa_offset_node(g) || (self.geometry(g).kind.0 != PATTERN_STAR && !self.foa_regenerating(g))
    }

    /// `DCM2_foa_subdiagram_data::initialise()` (0x524c80) of the data `data`. The result is `true`. O(n + m) in the
    /// records and the rows, plus `process_for_foa`.
    ///
    /// 1. The subdiagram gets the derivative scales of the processor (`set_derivative_scales`), and the data its
    ///    constraint list.
    /// 2. Slot 7 (`initialise`) of the data of each member with data ([`Self::foa_member_with_data`]).
    /// 3. `add_renormalised_partner_for_foa`, the regenerating fixed neighbours, `verify_equal_size_supports`, and
    ///    `move_has_move_transforms` change nothing in the port (refer to their stops).
    /// 4. [`Self::foa_process_for_foa`] with a stack for the auxiliary freedoms, whose result is not read.
    /// 5. The auxiliary freedoms of the stack, from its top: the data holds them all (+128, +136), the freedoms of the
    ///    status 1 also at +188 and +192, and those of the status 2 at the end of the freedoms (+104). The freedoms
    ///    are n (+148) less the freedoms of the status 1.
    /// 6. Each member with data gets `create_collapsed_freedom_dependence`. Then each freedom of its data with the
    ///    status 2 becomes fixed if its component has a fixed type, else it goes to the index of the column of its
    ///    component, if that index has no freedom, and gets that column (+112).
    ///
    /// # Panics
    ///
    /// For a member that is an offset node, for a member with no data, and for the stops of the steps.
    pub(super) fn foa_subdiagram_initialise(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) -> bool {
        let mut s = Self::foa_take_subdiagram(pr);
        s.scales = DerivativeScales {
            set: true,
            scales: pr.scales,
        };
        if pr.data[data].constraints.is_none() {
            pr.data[data].constraints = Some(pr.c_lists.insert(NodeList::new()));
        }
        for i in 0..s.g.len() {
            let g = s.g[i].node;
            if self.foa_offset_node(g) {
                not_ported(
                    "DCM2_foa_subdiagram_data::initialise of a member that is an offset node",
                    0x52_4c80,
                );
            }
            if self.foa_member_with_data(g) {
                let own = *pr.g_data.get(&g).expect("a member of the subdiagram has its FOA data");
                // Slot 7 of the data of the member: its result is not read.
                let _ = self.foa_initialise(pr, own);
            }
        }
        self.foa_add_renormalised_partner(&s);
        for r in &s.fixed {
            if self.foa_regenerating(r.node) {
                not_ported(
                    "replace_fixed and move_regenerateds_for_foa of a regenerating fixed neighbour in \
                     DCM2_foa_subdiagram_data::initialise",
                    0x52_4c80,
                );
            }
        }
        self.foa_verify_equal_size_supports(&s);
        self.foa_move_has_move_transforms(&s);
        let mut stack = Vec::new();
        let _ = self.foa_process_for_foa(&mut s, pr, data, &mut stack);
        let mut slots = Self::foa_take_auxiliary_stack(pr, data, &s, &stack);
        for i in 0..s.g.len() {
            let g = s.g[i].node;
            if !self.foa_member_with_data(g) {
                continue;
            }
            let own = *pr.g_data.get(&g).expect("a member of the subdiagram has its FOA data");
            self.foa_create_collapsed_freedom_dependence(pr, data, &s, i);
            for f in pr.data[own].current().to_vec() {
                if pr.freedoms[f].status != INDEPENDENT {
                    continue;
                }
                let c = usize::try_from(pr.freedoms[f].component).expect("a member freedom has its component");
                let r = &s.g[i];
                if fixed_type(r, c) != 0 {
                    pr.freedoms[f].status = FIXED;
                    let fixed = pr.named.fixed;
                    pr.move_freedom(f, fixed);
                } else {
                    let column = r.columns[c];
                    let index = usize::try_from(column).expect("a free member component has an unknown");
                    let slot = slots
                        .get_mut(index)
                        .expect("the unknown of a member component has its index in the freedoms of the data");
                    if slot.is_none() {
                        *slot = Some(f);
                    }
                    pr.freedoms[f].column = column;
                }
            }
        }
        // `generate` reads the status of each freedom of the array: the original reads a null pointer for an index
        // with no freedom.
        pr.data[data].freedoms = slots
            .into_iter()
            .map(|f| f.expect("each unknown of the subdiagram has a freedom of the data (the original reads null)"))
            .collect();
        pr.subdiagram = Some(s);
        true
    }

    /// The step 5 of [`Self::foa_subdiagram_initialise`]: the auxiliary freedoms of the stack of `process_for_foa`.
    /// The result is the freedoms of the data (+104): n − k entries (k the auxiliary freedoms of the status 1), with
    /// the auxiliary freedoms of the status 2 at the end, and no freedom at the other entries. O(n + a).
    fn foa_take_auxiliary_stack(
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        s: &Subdiagram,
        stack: &[Id<FreedomNode>],
    ) -> Vec<Option<Id<FreedomNode>>> {
        // The stack grows downward: the walk from its top reads the last push first.
        let top_first: Vec<_> = stack.iter().rev().copied().collect();
        let dependent = top_first
            .iter()
            .filter(|&&f| pr.freedoms[f].status == DEPENDENT)
            .count();
        let count = usize::try_from(s.n).unwrap_or(0).saturating_sub(dependent);
        let mut slots: Vec<Option<Id<FreedomNode>>> = vec![None; count];
        let mut independent = 0;
        let mut dependent_auxiliary = Vec::new();
        for &f in &top_first {
            match pr.freedoms[f].status {
                DEPENDENT => dependent_auxiliary.push(f),
                INDEPENDENT => {
                    independent += 1;
                    let index = count
                        .checked_sub(independent)
                        .expect("the auxiliary freedoms of the status 2 fit into the freedoms of the data");
                    slots[index] = Some(f);
                }
                _ => {}
            }
        }
        pr.data[data].n_auxiliary = i32::try_from(top_first.len()).unwrap_or(i32::MAX);
        pr.data[data].auxiliary = top_first;
        pr.numerical
            .get_mut(&data)
            .expect("the subdiagram data has its fields")
            .dependent_auxiliary = dependent_auxiliary;
        slots
    }

    /// `DCM2_subdiagram::add_renormalised_partner_for_foa()` (0x53c070): the members and the fixed neighbours get a
    /// flag. A d record (slot 24) with a renormalise partner (slot 162) that is within a set (slot 263), whose set
    /// (`inside_set`) is not of the type 10, and that the subdiagram does not hold (`contains`), pushes the g nodes
    /// of the two bonds of the partner that have no flag, and `add_nodes_to_f_array` makes them fixed neighbours.
    /// O(m) in the v records.
    ///
    /// # Panics
    ///
    /// If a node would become a fixed neighbour: `add_nodes_to_f_array` has no port in the analysis.
    fn foa_add_renormalised_partner(&self, s: &Subdiagram) {
        for v in &s.v {
            let VNode::D(d) = v.node else { continue };
            let Some(r) = self.split_nodes.renormalised.get(&d) else {
                continue;
            };
            let partner = r.partner;
            if !self.within_set(d) {
                continue;
            }
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if self.geometry(self.graph_node(first)).kind.0 == 10 || s.v.iter().any(|x| x.node == VNode::D(partner)) {
                continue;
            }
            let held = |g: Id<GNode>| s.g.iter().chain(&s.fixed).any(|r| r.node == g);
            if self.d_ends(partner).into_iter().any(|g| !held(g)) {
                not_ported(
                    "add_nodes_to_f_array of the renormalise partner of add_renormalised_partner_for_foa",
                    0x53_c070,
                );
            }
        }
    }

    /// `DCM2_subdiagram::verify_equal_size_supports()` (0x53bd50): the members and the fixed neighbours that are
    /// equal sizes (slot 267) get a flag. The equal size (slot 77) of a d record with no flag goes onto a stack, and
    /// `add_nodes_to_f_array` makes it a fixed neighbour. O(m) in the v records.
    ///
    /// # Panics
    ///
    /// If an equal size would become a fixed neighbour: `add_nodes_to_f_array` has no port in the analysis.
    fn foa_verify_equal_size_supports(&self, s: &Subdiagram) {
        let held = |g: Id<GNode>| {
            s.g.iter()
                .chain(&s.fixed)
                .any(|r| r.node == g && self.g_nodes[g].equal_size.is_some())
        };
        for v in &s.v {
            let VNode::D(d) = v.node else { continue };
            if let Some(e) = self.equal_size_of_d(d)
                && !held(e)
            {
                not_ported(
                    "add_nodes_to_f_array of the equal size of a d record in verify_equal_size_supports",
                    0x53_bd50,
                );
            }
        }
    }

    /// `DCM2_subdiagram::move_has_move_transforms(processor)` (0x53cb80): each member of each member set (the set
    /// type bits) with the bit 2 of +492 that is not regenerating leaves its set (`remove_from_set`), gets a
    /// `DCM2_foa_no_constraints_data` and its generation, and goes to the members (`add_nodes_to_g_array`). O(m) in
    /// the members of the sets.
    ///
    /// # Panics
    ///
    /// If such a member exists: the function has no port in the analysis.
    fn foa_move_has_move_transforms(&self, s: &Subdiagram) {
        for r in &s.g {
            if self.geometry(r.node).type_bit & SET_BITS == 0 {
                continue;
            }
            for m in self.set_members(r.node) {
                if self.g_nodes[m].flags_492 & 4 != 0 && !self.foa_regenerating(m) {
                    not_ported(
                        "DCM2_subdiagram::move_has_move_transforms of a set member with a move transform",
                        0x53_cb80,
                    );
                }
            }
        }
    }

    /// `fix_spline_freedoms(true)` (0xaaf280) and `solve_spline_freedoms` (0xaaf3c0) of `process_for_foa`: with
    /// splines in the global data (+28), the interpolation conditions (slot 54) of each spline member. O(n).
    ///
    /// # Panics
    ///
    /// For a spline member with an interpolation condition: the two bodies (0xaa6200 and 0xaa5310) have no port.
    fn foa_assert_no_spline_conditions(&self, s: &Subdiagram) {
        let p = self.subdiagram_partition(s);
        if self.partitions[p].global_data.splines == 0 {
            return;
        }
        for r in &s.g {
            if self.geometry(r.node).kind.0 == 5 && !self.spline(r.node).conditions.is_empty() {
                not_ported(
                    "fix_spline_freedoms and solve_spline_freedoms of a spline member with interpolation conditions",
                    0xaa_6200,
                );
            }
        }
    }

    /// `DCM2_subdiagram::mark_omitted_renormalised_bonds(all)` (0x53abf0): each v record (with `all`, else each
    /// required one) of a d node (slot 24) that is not a duplicate (+48), whose renormalise partner (slot 162) has no
    /// v record (slot 103), whose two d nodes are not in a non-rigid set (`inside_set`, slot 111), and whose partner
    /// is not between rigid nodes (slot 147): each row of the record gets the status 3 with `all`, else 0. O(m²) in
    /// the v records.
    fn foa_mark_omitted_renormalised_bonds(&self, s: &mut Subdiagram, all: bool) {
        let in_non_rigid_set = |d| {
            self.within_set(d)
                && matches!(
                    self.geometry(self.graph_node(self.bonds[self.d_nodes[d].bonds[0]].g_node))
                        .kind
                        .0,
                    7..=9
                )
        };
        for j in 0..s.v.len() {
            if !all && !required(&s.v[j]) {
                continue;
            }
            let VNode::D(d) = s.v[j].node else { continue };
            if s.v[j].duplicate {
                continue;
            }
            let Some(r) = self.split_nodes.renormalised.get(&d) else {
                continue;
            };
            let partner = r.partner;
            if s.v.iter().any(|x| x.node == VNode::D(partner)) {
                continue;
            }
            if in_non_rigid_set(d) || in_non_rigid_set(partner) || self.d_between_rigid(partner, false) {
                continue;
            }
            // `DCM2_numeric_v::set_all_nv_status`.
            let status = if all { 3 } else { 0 };
            s.v[j].statuses.fill(status);
        }
    }

    /// `DCM2_subdiagram::fixed_freedoms(g)` (0xab7e50) of a fixed neighbour: the freedoms of its geometry
    /// (`DCM2_gm_degrees_of_freedom`), one more for a fixed-radius circle with "use best code". O(1).
    ///
    /// # Panics
    ///
    /// For an offset node and for a copy node (the freedoms of the base and the internal copy freedoms).
    fn foa_fixed_freedoms(&self, g: Id<GNode>) -> usize {
        let kind = self.geometry(g).kind;
        let mut k = kind.freedoms();
        if self.globals.use_best_code && kind.0 == 12 {
            k += 1;
        } else if self.foa_offset_node(g) {
            not_ported(
                "fixed_freedoms of an offset fixed neighbour in process_for_foa",
                0xab_7e50,
            );
        }
        if self.g_nodes[g].copy_of.is_some() {
            not_ported("fixed_freedoms of a copy fixed neighbour in process_for_foa", 0xab_7e50);
        }
        usize::try_from(k).unwrap_or(0)
    }

    /// The freedoms of a member in `process_for_foa`: `n_freedoms` (0xab7560), or 3 for a copy node (slot 304). O(b).
    fn foa_member_freedoms(&self, s: &Subdiagram, g: Id<GNode>) -> usize {
        if self.g_nodes[g].copy_of.is_some() {
            3
        } else {
            self.subdiagram_n_freedoms(s, g)
        }
    }

    /// `DCM2_subdiagram::is_angular_component(g, c)` (0xab3ce0): the angle component (`angle_component`), the
    /// component 3 of a set of the types 7 thru 9 or of a spline in such a set, or the component 4 of a bi-scalable
    /// set (type 9). O(1).
    fn foa_is_angular_component(&self, s: &Subdiagram, g: Id<GNode>, c: i32) -> bool {
        if c == self.subdiagram_angle_component(s, g) {
            return true;
        }
        let kind = self.geometry(g).kind.0;
        let scalable = |x: Id<GNode>| matches!(self.geometry(x).kind.0, 7..=9);
        let third = (7..=9).contains(&kind) || (kind == 5 && self.my_set(g).is_some_and(scalable));
        if third && c == 3 {
            return true;
        }
        c == 5 * i32::from(kind == 9) - 1
    }

    /// `DCM2_subdiagram::process_for_foa(stack, list, data)` (0x53ad80) of the subdiagram `s` of the data `data`. The
    /// result is 1 if the rows and the unknowns are consistent. O(n + m) in the records and the rows.
    ///
    /// 1. The word +368 gets 1 ([`Subdiagram::foa`]), and the bytes +374 and +448 get 0.
    ///    `store_transform_substitutions`, `init_numerics` (slot 0), n = m = 0, `fix_spline_freedoms(true)`,
    ///    [`Self::foa_mark_omitted_renormalised_bonds`], `remove_equivalences`, `prune_equivalences`,
    ///    `solve_symmetries`, `align_children`, `solve_spline_freedoms`, and `initialise_rigid_centres`. +156 gets m.
    /// 2. Each component of a fixed neighbour (`fixed_freedoms`) that the record owns gets the next negative column,
    ///    each other component `find_dof`.
    /// 3. Each member that is a copy node has 3 components. An angle-only member fixes (the type 3) each component
    ///    but its angle, a radius-only member each component but 2, a centre-only member each component that is not
    ///    a position.
    /// 4. Each member gets `set_anti_coi`. A component with a fixed type gets the next negative column, a negative
    ///    column or a different owner `find_dof` (a different owner also the angle scale). A constrained component
    ///    (`component_constrained`) gets the next unknown, with the angle scale for an angular component. Else a
    ///    component with no freedom of the data of the member gets the next negative column and the fixed type 3, and
    ///    a component with a freedom the next unknown.
    /// 5. The rows ([`Self::make_rows`] with the byte +368), and `allocate_foa_data(data, null)` (slot 132) of the
    ///    d node of each row of the list +304.
    /// 6. `verify_row_numbers`, the angle scales of the members, `find_row_parameters`, and `allocate_row_variables`
    ///    of the list +304 with `stack` and the independent freedoms of the processor, then of the list +320 with
    ///    none. +164 gets max(m, n), and `initialise_variables`.
    ///
    /// # Panics
    ///
    /// For an offset member, a copy member (`assign_copy_freedoms`), a row of the list +320 with a help parameter,
    /// and the stops of the steps.
    pub(crate) fn foa_process_for_foa(
        &mut self,
        s: &mut Subdiagram,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        stack: &mut Vec<Id<FreedomNode>>,
    ) -> bool {
        s.foa = true;
        s.params_374 = false;
        s.fixed_hp_pass = false;
        self.store_transform_substitutions(s);
        self.init_numerics(s);
        s.n = 0;
        s.m = 0;
        self.foa_assert_no_spline_conditions(s);
        self.foa_mark_omitted_renormalised_bonds(s, false);
        self.remove_equivalences(s);
        let _ = self.prune_equivalences(s);
        self.solve_symmetries(s);
        self.align_children(s);
        self.initialise_rigid_centres(s);
        s.m_156 = s.m;
        let mut angle_scales = vec![NEW_ANGLE_SCALE; 6 * s.g.len()];
        let mut next_fixed = -1_i32;
        for j in 0..s.fixed.len() {
            let k = self.foa_fixed_freedoms(s.fixed[j].node);
            for c in 0..k {
                let owned = *s.fixed[j]
                    .owned
                    .get(c)
                    .expect("ng_comp (0x74d3b0) reads a component of the record");
                if owned {
                    s.fixed[j].columns[c] = next_fixed;
                    next_fixed -= 1;
                } else {
                    self.find_dof_of(s, Record::Fixed(j), c);
                }
            }
        }
        for i in 0..s.g.len() {
            let g = s.g[i].node;
            let k = self.foa_member_freedoms(s, g);
            let kind = self.geometry(g).kind;
            let all = (0..k).map(|c| i32::try_from(c).unwrap_or(i32::MAX));
            let fixed: Vec<i32> = if self.angle_only(g) {
                let angle = self.subdiagram_angle_component(s, g);
                all.filter(|&c| c != angle).collect()
            } else {
                Vec::new()
            };
            for c in fixed {
                crate::numeric::freedoms::set_fixed(&mut s.g[i], c, UNCONSTRAINED);
            }
            if self.radius_only(g) {
                for c in (0..k).map(|c| i32::try_from(c).unwrap_or(i32::MAX)).filter(|&c| c != 2) {
                    crate::numeric::freedoms::set_fixed(&mut s.g[i], c, UNCONSTRAINED);
                }
            }
            if self.centre_only(g) {
                for c in (0..k).map(|c| i32::try_from(c).unwrap_or(i32::MAX)) {
                    if !crate::numeric::components::is_a_position_component(kind, c) {
                        crate::numeric::freedoms::set_fixed(&mut s.g[i], c, UNCONSTRAINED);
                    }
                }
            }
        }
        for i in 0..s.g.len() {
            self.set_anti_coi(s, i);
            let g = s.g[i].node;
            if self.foa_offset_node(g) {
                not_ported("process_for_foa of an offset member", 0x53_ad80);
            }
            for c in 0..self.foa_member_freedoms(s, g) {
                let component = i32::try_from(c).unwrap_or(i32::MAX);
                if fixed_type(&s.g[i], c) != 0 {
                    s.g[i].columns[c] = next_fixed;
                    next_fixed -= 1;
                    continue;
                }
                if s.g[i].columns[c] < 0 {
                    self.find_dof(s, i, c);
                    continue;
                }
                if !s.g[i].owned[c] {
                    self.find_dof_with_angle_scale(s, i, c, &mut angle_scales);
                    continue;
                }
                let column = s.n;
                if self.component_constrained(s, g, component) {
                    if self.foa_is_angular_component(s, g, component) {
                        angle_scales[usize::try_from(column).unwrap_or(0)] = s.g[i].angle_scale;
                    }
                } else {
                    let own = *pr.g_data.get(&g).expect("a member of the subdiagram has its FOA data");
                    if pr.data[own].freedom_of_component(component, &pr.freedoms).is_none() {
                        s.g[i].columns[c] = next_fixed;
                        next_fixed -= 1;
                        crate::numeric::freedoms::set_fixed(&mut s.g[i], component, UNCONSTRAINED);
                        continue;
                    }
                }
                s.n = column + 1;
                s.g[i].columns[c] = column;
            }
        }
        for d in self.make_rows(s, false) {
            self.foa_allocate_d_data(pr, d, data, None);
        }
        if s.g.iter().any(|r| self.g_nodes[r.node].copy_of.is_some()) {
            not_ported("assign_copy_freedoms of a copy member in process_for_foa", 0xab_7dc0);
        }
        self.copy_angle_scales(s, &angle_scales);
        self.parameter_get_parameters(s);
        self.singular_get_parameters(s);
        self.foa_allocate_row_variables(s, pr, stack);
        let variable_parameters = s.variable_rows.iter().any(|row| {
            matches!(row, crate::numeric::row_lists::VariableRow::Matrix(r)
                if r.parametric.is_some() || r.equal_derivative.is_some() || r.curve_length.is_some())
        });
        if variable_parameters {
            not_ported(
                "allocate_row_variables of a help parameter of a row of the list +320 in process_for_foa",
                0x53_ad80,
            );
        }
        s.side = s.m.max(s.n);
        self.initialise_variables(s);
        true
    }

    /// `DCM2_subdiagram::allocate_row_variables(list +304, stack, list)` (0xaad940) of `process_for_foa`: slot 34
    /// (`allocate_variables(n, stack, list)`) of each row from the head of the list, and n (+148) adds the result. A
    /// parametric row and an equal derivative row give their help parameters to
    /// [`Self::foa_allocate_parameter_variable`]. O(m).
    ///
    /// # Panics
    ///
    /// For a curve length row: `DCM2_curve_length_row::allocate_variables` (0x6d99b0) with a stack has no port.
    fn foa_allocate_row_variables(&self, s: &mut Subdiagram, pr: &mut FoaProcessor, stack: &mut Vec<Id<FreedomNode>>) {
        let p = self.subdiagram_partition(s);
        let mut n = s.n;
        for index in (0..s.rows.len()).rev() {
            if s.rows[index].curve_length.is_some() {
                not_ported(
                    "DCM2_curve_length_row::allocate_variables with the stack of process_for_foa",
                    0x6d_99b0,
                );
            }
            let mut parameters: Vec<SubdiagramParameter> = Vec::new();
            if let Some(row) = s.rows[index].parametric.as_deref() {
                parameters.extend(row.parameters.iter().copied());
            }
            if let Some(e) = s.rows[index].equal_derivative.as_deref() {
                parameters.push(e.parameter);
            }
            for (k, mut parameter) in parameters.into_iter().enumerate() {
                n += i32::from(self.foa_allocate_parameter_variable(p, pr, &mut parameter, n, stack));
                if let Some(row) = s.rows[index].parametric.as_deref_mut() {
                    row.parameters[k] = parameter;
                } else if let Some(e) = s.rows[index].equal_derivative.as_deref_mut() {
                    e.parameter = parameter;
                }
            }
        }
        s.n = n;
    }

    /// `DCM2_subdiagram_parameter::allocate_variable(c, stack, list)` (0xacf770) with a stack: an alias parametric
    /// help parameter gets the column `c`, then `create_aux` ([`Self::foa_create_aux`]). The result is `true` if the
    /// parameter takes the unknown c. O(1).
    ///
    /// # Panics
    ///
    /// For a t node of the bond (+80) and for a `create_aux` that gives `true` (the column −2 and the new write
    /// permission object): the t nodes come with task C.1ml.
    fn foa_allocate_parameter_variable(
        &self,
        p: Id<super::super::Partition>,
        pr: &mut FoaProcessor,
        parameter: &mut SubdiagramParameter,
        c: i32,
        stack: &mut Vec<Id<FreedomNode>>,
    ) -> bool {
        if !parameter.alias {
            return false;
        }
        if self.bonds[parameter.bond].t_node.is_some() {
            not_ported(
                "DCM2_subdiagram_parameter::allocate_variable of a bond with a t node in the FOA",
                0xac_f770,
            );
        }
        parameter.numeric.column = c;
        if self.foa_create_aux(p, pr, parameter.bond, stack) {
            not_ported(
                "DCM2_subdiagram_parameter::allocate_variable with an auxiliary freedom of a fixed p node",
                0xac_f770,
            );
        }
        true
    }

    /// The static `create_aux(h, stack, list)` (0xaceb20) without t nodes: the p node of the end of the bond `h`
    /// (`DCM2_h_node::parameter_node`). With no p node, a new auxiliary freedom of the end in the independent list
    /// goes onto the stack, and the constraint data of the d node (+192) gets it (slot 44,
    /// `set_auxiliary_freedom_node`). The result is then `false`. A p node that is not fixed (+248 is not 0) gives
    /// `false`. O(b).
    ///
    /// # Panics
    ///
    /// With t nodes (task C.1ml), for a fixed p node (the freedom of its data with the action 3), and for a d node
    /// with no constraint data (the original reads a null pointer).
    fn foa_create_aux(
        &self,
        p: Id<super::super::Partition>,
        pr: &mut FoaProcessor,
        h: Id<Bond>,
        stack: &mut Vec<Id<FreedomNode>>,
    ) -> bool {
        if self.use_t_nodes(p) {
            not_ported("create_aux with t nodes in the FOA (task C.1ml)", 0xac_eb20);
        }
        let d = self.bonds[h].d_node;
        let g = self.bonds[h].g_node;
        if let Some(pn) = self.existing_p_node(g, d) {
            if self.p_nodes.nodes[pn].fixed == super::super::nodes::FixedState::FIXED {
                not_ported("create_aux of a fixed p node in the FOA", 0xac_eb20);
            }
            return false;
        }
        let first = self.d_nodes[d].bonds[0] == h;
        let independent = pr.named.independent;
        let f = pr.new_freedom(
            FreedomKind::Auxiliary {
                end: i32::from(!first),
                d: Some(d),
            },
            independent,
        );
        stack.push(f);
        let c = *pr
            .d_data
            .get(&d)
            .expect("create_aux reads the constraint data of the d node (+192), which is not null here");
        pr.c_data[c].auxiliary[usize::from(!first)] = Some(f);
        false
    }

    /// Slot 22 (`n_dof`) of a FOA data: the freedoms of the g node of a `DCM2_foa_g_node_data` and of its subclasses
    /// (0x519f30), 1 for a variable (0x51a030), the freedoms of the data for a regenerating data (0x519da0), and 0
    /// for the classes with the base slot (0x519f20). O(1).
    fn foa_slot_n_dof(&self, pr: &FoaProcessor, data: Id<FoaData>) -> usize {
        let g = pr.data[data].g;
        let n = match pr.data[data].kind {
            DataKind::GNode | DataKind::NoConstraints | DataKind::GNodeIf | DataKind::InSet => self.foa_n_dof(g),
            DataKind::Variable => 1,
            DataKind::Regenerating => pr.data[data].n_freedoms(),
            DataKind::ResolvedSet | DataKind::Numerical => 0,
            DataKind::PNode | DataKind::SubsequentFix | DataKind::SubsequentCompute | DataKind::Source => not_ported(
                "slot 22 (n_dof) of a FOA data of this class in the subdiagram data",
                0x51_e0a0,
            ),
        };
        usize::try_from(n).unwrap_or(0)
    }

    /// Slot 23 (`n_positional_dof`) of a FOA data: [`Self::foa_n_positional_dof`] of the g node of a
    /// `DCM2_foa_g_node_data` and of its subclasses (0x51c080), and 0 for a regenerating data and the classes with
    /// the base slot (0x519f20). O(1).
    ///
    /// # Panics
    ///
    /// For a variable (0x51c580) and the classes that have no reader here.
    fn foa_slot_n_positional_dof(&self, pr: &FoaProcessor, data: Id<FoaData>) -> usize {
        let g = pr.data[data].g;
        let n = match pr.data[data].kind {
            DataKind::GNode | DataKind::NoConstraints | DataKind::GNodeIf | DataKind::InSet => {
                self.foa_n_positional_dof(g)
            }
            DataKind::Regenerating | DataKind::ResolvedSet | DataKind::Numerical => 0,
            _ => not_ported(
                "slot 23 (n_positional_dof) of a FOA data of this class in create_collapsed_freedom_dependence",
                0x52_4360,
            ),
        };
        usize::try_from(n).unwrap_or(0)
    }

    /// The first row number (the array +56) of the matrix row (+8) of the v record of `v`, or `None` with no row.
    /// The last row that attaches to a record is its row (`set_matrix_row`). An e record has the number of its
    /// equation row. O(m).
    fn foa_record_row_number(s: &Subdiagram, v: CNode) -> Option<i32> {
        match v {
            CNode::E(e) => {
                let k = s.equations.iter().position(|&x| x == e)?;
                s.nl_rows.get(k).copied()
            }
            CNode::D(_) | CNode::R(_) => {
                let node = v.v_node()?;
                let j = s.v.iter().position(|r| r.node == node)?;
                if let Some(row) = s.rows.iter().rev().find(|row| row.attaches(j)) {
                    return row.numbers.first().copied();
                }
                s.variable_rows.iter().rev().find_map(|row| match row {
                    crate::numeric::row_lists::VariableRow::Matrix(r) if r.attaches(j) => r.numbers.first().copied(),
                    _ => None,
                })
            }
        }
    }

    /// `DCM2_foa_subdiagram_data::collect_supports()` (0x51e0a0) of the data `data`. The result is the rows m (+152).
    /// O(n + m) in the records and the rows.
    ///
    /// 1. Each freedom of the data of each fixed neighbour (slot 22, `n_dof`) that is not fixed goes to the local
    ///    supports, and the component of the same index of the record gets the next unknown after n and the fixed
    ///    type 0. +184 counts them.
    /// 2. Each component of each member whose owner is a fixed neighbour (+64 < 0) gets the column and the fixed type
    ///    of the owner (of its angle component for the angle component).
    /// 3. Each required v record with a matrix row (+8) whose first status is 3, that is not a minimum or a drag
    ///    construction, and that is a system variable, gets a constraint freedom in the local supports for each
    ///    constraint (slot 64). The data holds them from the last (+112, +120).
    /// 4. The auxiliary freedoms of the status 1 (+188) go to the local supports.
    ///
    /// The `regenerating_but_fixed` of each fixed neighbour and the `system_variable` of a record with no row have no
    /// side effect.
    pub(super) fn foa_subdiagram_collect_supports(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) -> i32 {
        let mut s = Self::foa_take_subdiagram(pr);
        let supports = pr.named.local_supports;
        let mut next = s.n;
        let mut count = 0;
        for j in 0..s.fixed.len() {
            let g = s.fixed[j].node;
            let Some(&own) = pr.g_data.get(&g) else {
                continue;
            };
            for k in 0..self.foa_slot_n_dof(pr, own) {
                let f = pr.data[own].current()[k];
                if pr.freedoms[f].status == FIXED {
                    continue;
                }
                pr.move_freedom(f, supports);
                s.fixed[j].columns[k] = next;
                crate::numeric::freedoms::set_fixed(&mut s.fixed[j], i32::try_from(k).unwrap_or(i32::MAX), 0);
                next += 1;
                count += 1;
            }
        }
        pr.numerical
            .get_mut(&data)
            .expect("the subdiagram data has its fields")
            .fixed_supports = count;
        for i in 0..s.g.len() {
            let g = s.g[i].node;
            for c in 0..s.g[i].columns.len() {
                let owner = s.g[i].owners[c];
                if owner >= 0 {
                    continue;
                }
                let owner = s.record(index_record(owner)).clone();
                let angle = self.subdiagram_angle_component(&s, g);
                let from = if i32::try_from(c).ok() == Some(angle) {
                    usize::try_from(self.subdiagram_angle_component(&s, owner.node)).unwrap_or(usize::MAX)
                } else {
                    c
                };
                s.g[i].columns[c] = owner.columns.get(from).copied().unwrap_or(owner.columns[0]);
                let fixed = fixed_type(&owner, from);
                crate::numeric::freedoms::set_fixed(&mut s.g[i], i32::try_from(c).unwrap_or(i32::MAX), fixed);
            }
        }
        let mut stack = Vec::new();
        for record in s.v_array() {
            let v = match record {
                VRecord::V(v) => {
                    let j = s.v.iter().position(|r| r.node == v).expect("a record of the v array");
                    if !required(&s.v[j]) || Self::foa_record_row_number(&s, CNode::from(v)).is_none() {
                        continue;
                    }
                    if s.v[j].statuses.first() != Some(&3) {
                        continue;
                    }
                    let skip = match v {
                        VNode::D(d) => self.is_a_minimum(d) || self.d_nodes[d].flags & 0x1_0000 != 0,
                        VNode::R(r) => self.r_nodes[r].drag_construction,
                    };
                    if skip {
                        continue;
                    }
                    CNode::from(v)
                }
                VRecord::E(e) => {
                    // An e record is required (one row with the status 3). Its row is in the list +304, in the list
                    // +320, or in the inequality list +328. With no list (the diagnostic mode) it has no row.
                    let k = s
                        .equations
                        .iter()
                        .position(|&x| x == e)
                        .expect("an e record of the v array");
                    let in_main = s.nl_rows.get(k).is_some_and(|&r| r >= 0);
                    let elsewhere = self.e_nodes[e].class.inequality()
                        || s.variable_rows.iter().any(|row| {
                            matches!(row, crate::numeric::row_lists::VariableRow::Equation { record, .. }
                                if *record == k)
                        });
                    if !in_main && !elsewhere {
                        continue;
                    }
                    if !in_main && self.foa_system_variable(CNode::E(e)) {
                        not_ported(
                            "the constraint freedom of an e record with a row out of the list +304 in \
                             DCM2_foa_subdiagram_data::collect_supports",
                            0x51_e0a0,
                        );
                    }
                    CNode::E(e)
                }
            };
            if !self.foa_system_variable(v) {
                continue;
            }
            let constraints = match v {
                CNode::D(d) => self.d_nodes[d].rows,
                CNode::R(_) | CNode::E(_) => 1,
            };
            for index in 0..constraints {
                stack.push(pr.new_freedom(
                    FreedomKind::Constraint {
                        v,
                        index,
                        internal_preference: false,
                    },
                    supports,
                ));
            }
        }
        if !stack.is_empty() {
            stack.reverse();
            pr.data[data].indirect_supports = stack;
        }
        let dependent = pr.numerical[&data].dependent_auxiliary.clone();
        for f in dependent {
            pr.move_freedom(f, supports);
        }
        let m = s.m;
        pr.subdiagram = Some(s);
        m
    }

    /// `DCM2_foa_subdiagram_data::populate_derivative_matrices(A1, A2)` (0x52e320) of the data `data`. O(m·n) plus
    /// the derivatives of the rows.
    ///
    /// With freedoms of the fixed neighbours (+184), n (+148) adds them for the call, +164 gets max(n, m), and
    /// `DCM2_subdiagram::derivatives` writes J (the rows of A1, the columns of A1 and A2): A1 gets the first columns
    /// (`copy_submatrix`), and each freedom of a fixed neighbour that is not fixed writes the negated column of its
    /// component of J into its column (+112) of A2. Else the derivatives go into A1 at once. Then each constraint
    /// freedom (+112, +120) writes 1.0 into A2 at the first row number of the row of its v node (slot 26, slot 103).
    ///
    /// # Panics
    ///
    /// For a constraint freedom of a v record with no row number in the list +304 (the original writes out of A2).
    pub(super) fn foa_subdiagram_populate(
        &mut self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
    ) {
        let mut s = Self::foa_take_subdiagram(pr);
        let extra = pr.numerical[&data].fixed_supports;
        if extra == 0 {
            let mut limits = vec![0.0; usize::try_from(s.side).unwrap_or(0)];
            self.subdiagram_derivatives(&s, a1, &mut limits);
        } else {
            let n = s.n;
            s.n = n + extra;
            s.side = s.n.max(s.m);
            let mut limits = vec![0.0; usize::try_from(s.side).unwrap_or(0)];
            let mut j = Matrix::zeros(a1.rows(), a2.cols() + a1.cols());
            self.subdiagram_derivatives(&s, &mut j, &mut limits);
            *a1 = super::linear::submatrix(&j, a1.rows(), a1.cols());
            for r in 0..a1.rows() {
                let row = i32::try_from(r).unwrap_or(i32::MAX);
                for k in 0..s.fixed.len() {
                    let Some(&own) = pr.g_data.get(&s.fixed[k].node) else {
                        continue;
                    };
                    for c in 0..self.foa_slot_n_dof(pr, own) {
                        let f = pr.data[own].current()[c];
                        if pr.freedoms[f].status == FIXED {
                            continue;
                        }
                        let value = super::linear::get_at(&j, row, s.fixed[k].columns[c]);
                        set_at(a2, row, pr.freedoms[f].column, -value);
                    }
                }
            }
            s.n = n;
        }
        for f in pr.data[data].indirect_supports.clone() {
            let FreedomKind::Constraint { v, .. } = pr.freedoms[f].kind else {
                unreachable!("the system variables of the subdiagram data are constraint freedoms")
            };
            let row = Self::foa_record_row_number(&s, v)
                .filter(|&r| r >= 0)
                .unwrap_or_else(|| {
                    not_ported(
                        "the constraint freedom of a v record with no row of the list +304 in \
                         DCM2_foa_subdiagram_data::populate_derivative_matrices",
                        0x52_e320,
                    )
                });
            set_at(a2, row, pr.freedoms[f].column, 1.0);
        }
        pr.subdiagram = Some(s);
    }

    /// `DCM2_foa_subdiagram_data::clean_up()` (slot 15, 0x5253d0) of the data `data`. O(n) plus the generations.
    ///
    /// 1. `DCM2_subdiagram::tidy_up` (0x75bd90): the rows go, the records of the set members go, the fixed help
    ///    points go (`reset_flags`), and the byte +368 becomes 0. `clear_transform_substitutions` has no substitution.
    /// 2. Each member with the set type bits generates its members (`DCM2_set_g_node::generate_members`).
    /// 3. Each member: an offset node that is not regenerating, with its base in a set, gets the dependence of its
    ///    freedoms on the freedoms of its base. Else a regenerating member with no data gets a
    ///    `DCM2_foa_regenerating_g_node_data` and its generation.
    /// 4. `mark_omitted_renormalised_bonds(true)`.
    ///
    /// # Panics
    ///
    /// For an offset member with its base in a set.
    pub(super) fn foa_subdiagram_clean_up(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        let _ = data;
        let mut s = Self::foa_take_subdiagram(pr);
        self.delete_rows(&mut s);
        s.set_members.clear();
        self.tidy_up_fixed_hp(&mut s);
        s.numerics = false;
        s.foa = false;
        let members: Vec<_> = s.g.iter().map(|r| r.node).collect();
        pr.subdiagram = Some(s);
        for &g in &members {
            if self.geometry(g).type_bit & SET_BITS != 0 {
                self.foa_set_generate_members(g, pr);
            }
        }
        for &g in &members {
            if self.foa_offset_node(g) && !self.foa_regenerating(g) && self.my_set(self.offset_base(g)).is_some() {
                not_ported(
                    "the dependence of an offset member on its base in a set in DCM2_foa_subdiagram_data::clean_up",
                    0x52_53d0,
                );
            }
            if pr.g_data.contains_key(&g) || !self.foa_regenerating(g) {
                continue;
            }
            self.foa_regenerating_generate(g, pr);
        }
        let mut s = Self::foa_take_subdiagram(pr);
        self.foa_mark_omitted_renormalised_bonds(&mut s, true);
        pr.subdiagram = Some(s);
    }

    /// `DCM2_foa_subdiagram_data::record_numerical_dependence(a, b, c)` (0x524290): `a` takes the status of `b`. A
    /// dependent `b` makes `a` depend on each dependee of `b` with c times its coefficient, an independent `b` makes
    /// `a` depend on `b` with c, and a fixed `b` fixes `a`. Each record has no look into the hash table. Then `a` goes
    /// to the list of its status (`restore_list`). O(r) in the records of `b`.
    ///
    /// # Panics
    ///
    /// If `a` or `b` is null (the original reads the null pointer), or for a dependent `b` with no dependent list.
    fn foa_record_numerical_dependence(
        &self,
        pr: &mut FoaProcessor,
        a: Option<Id<FreedomNode>>,
        b: Option<Id<FreedomNode>>,
        c: f64,
    ) {
        let b = b.expect("record_numerical_dependence (0x524290) reads the status of the freedom b");
        let a = a.expect("record_numerical_dependence (0x524290) writes the status of the freedom a");
        let angular = self.globals.resolutions.angular;
        match pr.freedoms[b].status {
            DEPENDENT => {
                pr.freedoms[a].status = DEPENDENT;
                let records = pr
                    .dependent_records_of(b)
                    .expect("the original reads the dependent list (+96) of a dependent freedom");
                for r in records {
                    let x = pr.dependee_freedom(r);
                    let k = pr.dependent_records[r].coefficient;
                    pr.record_dependence(a, x, c * k, false, angular);
                }
            }
            INDEPENDENT => {
                pr.freedoms[a].status = DEPENDENT;
                pr.record_dependence(a, b, c, false, angular);
            }
            FIXED => pr.freedoms[a].status = FIXED,
            _ => {}
        }
        pr.restore_list(a);
    }

    /// The first freedom of the present freedoms of `data` with the kind `kind` (+84), or `None`. O(n).
    fn foa_freedom_of_kind(pr: &FoaProcessor, data: Id<FoaData>, kind: i32) -> Option<Id<FreedomNode>> {
        pr.data[data]
            .current()
            .iter()
            .copied()
            .find(|&f| pr.freedoms[f].dof_kind == kind)
    }

    /// `DCM2_foa_subdiagram_data::create_collapsed_freedom_dependence(record)` (0x524360) of the member `i`: the
    /// freedoms of the member depend on the freedoms of the records that own its components. O(n²) in the freedoms.
    ///
    /// 1. A child record (+60): each freedom of the data of the parent (slot 22) makes the freedom of the member with
    ///    the same kind (+84) depend on it with 1.0. Nothing else.
    /// 2. A record concentric to an other record (+88): the positional freedoms (slot 23) of the member depend on
    ///    those of the other record with 1.0, and their kinds get a flag.
    /// 3. A record parallel (+96) or else perpendicular (+104) to an other record: the angular freedom (the kind 2)
    ///    depends on that of the other record with −1.0 for the byte +52, else 1.0. The kind 2 gets a flag.
    /// 4. The radius (+112, the kind 4) and the minor radius (+120, the kind 5) of an other record, in the same way.
    /// 5. A record identical to an other record (+80): each freedom (slot 22) of a kind with no flag depends on the
    ///    freedom of the same index of the other record with 1.0. For a line, the angle (the index 1) only with a
    ///    path that enforces the equivalence (`path_enforcing_equivalence`, the bond type 3), and the index 0 with
    ///    −1.0 for a reversed numeric geometry (+120).
    ///
    /// # Panics
    ///
    /// For an offset member, and for a related record with no data (the original reads a null pointer).
    fn foa_create_collapsed_freedom_dependence(
        &self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        s: &Subdiagram,
        i: usize,
    ) {
        let _ = data;
        let r = &s.g[i];
        let g = r.node;
        let own = *pr.g_data.get(&g).expect("a member of the subdiagram has its FOA data");
        if self.foa_offset_node(g) {
            not_ported("create_collapsed_freedom_dependence of an offset member", 0x52_4360);
        }
        let data_of = |pr: &FoaProcessor, index: i32| {
            let other = s.record(index_record(index)).node;
            *pr.g_data
                .get(&other)
                .expect("create_collapsed_freedom_dependence reads the FOA data of the related record")
        };
        if r.children != 0 {
            let parent = data_of(pr, r.children);
            for k in 0..self.foa_slot_n_dof(pr, parent) {
                let fp = pr.data[parent].current()[k];
                let kind = pr.freedoms[fp].dof_kind;
                if let Some(f) = Self::foa_freedom_of_kind(pr, own, kind) {
                    self.foa_record_numerical_dependence(pr, Some(f), Some(fp), 1.0);
                }
            }
            return;
        }
        let mut flags = [false; 6];
        let flag = |flags: &mut [bool; 6], kind: i32| {
            if let Some(x) = usize::try_from(kind).ok().and_then(|k| flags.get_mut(k)) {
                *x = true;
            }
        };
        if r.concentric_to != 0 {
            let other = data_of(pr, r.concentric_to);
            for k in 0..self.foa_slot_n_positional_dof(pr, own) {
                let f = pr.data[own].current()[k];
                flag(&mut flags, pr.freedoms[f].dof_kind);
                let x = pr.data[other].current()[k];
                self.foa_record_numerical_dependence(pr, Some(f), Some(x), 1.0);
            }
        }
        let sign = if r.angle_reversed { -1.0 } else { 1.0 };
        if r.parallel_to != 0 {
            let other = data_of(pr, r.parallel_to);
            flag(&mut flags, 2);
            let f = Self::foa_freedom_of_kind(pr, own, 2);
            let x = Self::foa_freedom_of_kind(pr, other, 2);
            self.foa_record_numerical_dependence(pr, f, x, sign);
        } else if r.perpendicular_to != 0 {
            let other = data_of(pr, r.perpendicular_to);
            flag(&mut flags, 2);
            let x = Self::foa_freedom_of_kind(pr, other, 2);
            // With no freedom of the kind 2, the original takes the null record +96 as the freedom.
            let f = Self::foa_freedom_of_kind(pr, own, 2);
            self.foa_record_numerical_dependence(pr, f, x, sign);
        }
        for (index, kind) in [(r.radius_to, 4), (r.minor_radius_to, 5)] {
            if index == 0 {
                continue;
            }
            let other = data_of(pr, index);
            flag(&mut flags, kind);
            let x = Self::foa_freedom_of_kind(pr, other, kind);
            let f = Self::foa_freedom_of_kind(pr, own, kind);
            self.foa_record_numerical_dependence(pr, f, x, 1.0);
        }
        if r.identical != 0 {
            let other_record = s.record(index_record(r.identical)).node;
            let other = data_of(pr, r.identical);
            let line = self.geometry(g).kind.0 == 1;
            for k in 0..self.foa_slot_n_dof(pr, own) {
                let f = pr.data[own].current()[k];
                let kind = pr.freedoms[f].dof_kind;
                // The original reads 6 bytes of flags: a kind outside them reads the stack.
                if usize::try_from(kind)
                    .ok()
                    .and_then(|x| flags.get(x))
                    .copied()
                    .unwrap_or(false)
                {
                    continue;
                }
                let x = pr.data[other].current()[k];
                if line && k == 1 {
                    // `path_enforcing_equivalence` (0xabfe50) makes a new flag: `equivalence_path_between`.
                    if !self.equivalence_path_between(s, other_record, g, 3) {
                        continue;
                    }
                } else if line && r.reversed && k == 0 {
                    let x0 = pr.data[other].current()[0];
                    self.foa_record_numerical_dependence(pr, Some(f), Some(x0), -1.0);
                    continue;
                }
                self.foa_record_numerical_dependence(pr, Some(f), Some(x), 1.0);
            }
        }
    }
}
