//! The FOA data of a set and of its members: `DCM2_set_g_node::generate_foa_data` (0x533c20), the members
//! (`DCM2_foa_in_set_g_node_data`), and the two indirect classes (`DCM2_foa_indirect`) of a set:
//! `DCM2_foa_subsequent_fix_data` and `DCM2_foa_subsequent_compute_data`.
//!
//! A set has a `DCM2_foa_g_node_data` with the FOA centre of the set. Each member then gets a
//! `DCM2_foa_in_set_g_node_data`, whose freedoms depend on the freedoms of the set (`DCM2_derivatives::
//! foa_in_set_derivatives`, 0x5170b0). A fixed member gets a `DCM2_foa_subsequent_fix_data`, which fixes the freedoms
//! that the freedoms of the member depend on. The single bond of a set that its compute solves
//! (`single_bond_compute_case`) gets a `DCM2_foa_subsequent_compute_data`.
//!
//! An indirect data has a source data (+176, a plain `DCM2_foa_data`) with the freedoms whose dependence it writes,
//! and its own freedoms are the freedoms that the source freedoms depend on (`create_freedom_nodes`, 0x526300).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::super::System;
use super::super::nodes::{GNode, VNode};
use super::linear::{get_at, identity, product, set_at, sum};
use super::model::{DEPENDENT, DataKind, FIXED, FoaData, FoaProcessor, FreedomKind, FreedomNode, INDEPENDENT};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};

/// The rows of the matrix of the set derivatives of `foa_in_set_derivatives` (0x5170b0).
const SET_ROWS: usize = 5;
/// The columns of the matrix of the set derivatives: the translation, the rotation, and one scale.
const SET_COLUMNS: usize = 4;

/// The values of one numeric geometry that `foa_in_set_derivatives` (0x5170b0) reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InSetEnd {
    /// The geometry type (+24 of the geometry)
    pub kind: i32,
    /// The reference point (+8)
    pub reference: Vec2,
    /// The angle scale (+40)
    pub angle_scale: f64,
}

/// `DCM2_derivatives::foa_in_set_derivatives(A1, member, M, set)` (0x5170b0): the derivatives of the freedoms of a
/// member (`a1`, the columns of its freedoms) and of the freedoms of its set (`m`, 5 × 4: the components 0 and 1
/// translate, 2 rotates, and 3 scales) for the rows of the member. d is the reference of the member less the reference
/// of the set, and s the angle scale of the set. O(1).
///
/// `direction` is the direction of a line member (slot 52 with `(true, true)`), and `e1` the scale direction of a set
/// of the type 8 (`get_set_e1(true)`). The original writes no value for the other member types. Each write replaces
/// the element.
///
/// # Panics
///
/// If a write is outside `a1` or `m`: the original writes out of its matrix there.
pub fn in_set_derivatives(
    a1: &mut Matrix,
    member: &InSetEnd,
    m: &mut Matrix,
    set: &InSetEnd,
    direction: Vec2,
    e1: Vec2,
) {
    let d = member.reference - set.reference;
    let s = set.angle_scale;
    let ratio = member.angle_scale / s;
    let rows = i32::try_from(a1.rows()).unwrap_or(i32::MAX);
    match member.kind {
        0 => {
            set_at(a1, 1, 1, 1.0);
            set_at(a1, 0, 0, 1.0);
            set_at(m, 1, 1, 1.0);
            set_at(m, 0, 0, 1.0);
            set_at(m, 0, 2, d.y / s);
            set_at(m, 1, 2, -d.x / s);
            match set.kind {
                7 => {
                    set_at(m, 0, 3, d.x);
                    set_at(m, 1, 3, d.y);
                }
                8 => {
                    let k = d.dot(e1);
                    set_at(m, 0, 3, k * e1.x);
                    set_at(m, 1, 3, k * e1.y);
                }
                _ => {}
            }
        }
        1 => {
            let n = Vec2::new(direction.y, -direction.x);
            set_at(a1, 0, 0, 1.0);
            set_at(m, 0, 0, -n.x);
            set_at(m, 0, 1, -n.y);
            set_at(m, 0, 2, (-d).dot(direction) / s);
            match set.kind {
                7 => set_at(m, 0, 3, d.dot(n)),
                8 => {
                    let k = d.dot(e1);
                    set_at(m, 0, 3, Vec2::new(k * e1.x, k * e1.y).dot(n));
                }
                _ => {}
            }
            set_at(a1, 1, 1, 1.0);
            set_at(m, 1, 2, -ratio);
        }
        4 | 5 | 6 | 18 | 20 | 21 => {
            set_at(a1, 2, 2, 1.0);
            set_at(a1, 1, 1, 1.0);
            set_at(a1, 0, 0, 1.0);
            set_at(m, 2, 2, 1.0);
            set_at(m, 1, 1, 1.0);
            set_at(m, 0, 0, 1.0);
            set_at(m, 0, 2, d.y * ratio);
            set_at(m, 1, 2, -d.x * ratio);
            if rows > 3 {
                set_at(a1, 3, 3, 1.0);
            }
            if matches!(set.kind, 7 | 8) {
                set_at(m, 3, 3, 1.0);
            }
        }
        2 | 12 => {
            set_at(a1, 1, 1, 1.0);
            set_at(a1, 0, 0, 1.0);
            set_at(m, 1, 1, 1.0);
            set_at(m, 0, 0, 1.0);
            set_at(m, 0, 2, d.y / s);
            set_at(m, 1, 2, -d.x / s);
            if member.kind == 2 {
                set_at(a1, 2, 2, 1.0);
            }
            if set.kind == 7 {
                set_at(m, 2, 3, 1.0);
                set_at(m, 0, 3, d.x);
                set_at(m, 1, 3, d.y);
            }
        }
        3 => {
            set_at(a1, 2, 2, 1.0);
            set_at(a1, 1, 1, 1.0);
            set_at(a1, 0, 0, 1.0);
            set_at(m, 2, 2, 1.0);
            set_at(m, 1, 1, 1.0);
            set_at(m, 0, 0, 1.0);
            set_at(m, 0, 2, d.y * ratio);
            set_at(m, 1, 2, -d.x * ratio);
            set_at(a1, 3, 3, 1.0);
            set_at(a1, 4, 4, 1.0);
            if set.kind == 7 {
                set_at(m, 3, 3, 1.0);
                set_at(m, 4, 3, 1.0);
            }
        }
        _ => {}
    }
}

impl<F: Application> System<F> {
    /// Slot 372 (`foa_centre`) of a set: `DCM2_set_g_node::foa_centre()` (0x960e30) for a rigid set (the type 10), and
    /// `DCM2_non_rigid_set::foa_centre()` (0x73ac90) for the scalable sets (the types 7 thru 9). O(m).
    ///
    /// 1. The position (slot 169, `value(true)`) of `fixed_centre_gnode` (0x960da0).
    /// 2. A non-rigid set: the position of its centre g node (the centre of the application +672, else the deduced
    ///    centre +680, [`System::centre_g_node`]).
    /// 3. The mean of the positions of the members (the sum from the head of the member list, divided by the count),
    ///    or (0, 0) for a set with no member.
    ///
    /// `fixed_centre_gnode` walks the local type classes of the component 512 of the set (+616). The port keeps no
    /// local type class of a set (refer to `activate_g_node` in the balance), thus the walk gives no node. Measured
    /// with `gdb` in the api session of the seed 1745: the bi-scalable set takes the position of its deduced centre,
    /// a member of the set.
    pub(crate) fn foa_set_centre(&self, set: Id<GNode>) -> Vec2 {
        let view = self.bond_globals().view;
        if self.geometry(set).kind.0 != 10
            && let Some(centre) = self.centre_g_node(set)
        {
            return self.bond_geometry(centre).value(&view);
        }
        let members = self.set_members(set);
        let mut centre = Vec2::new(0.0, 0.0);
        if members.is_empty() {
            return centre;
        }
        for &m in &members {
            centre = centre + self.bond_geometry(m).value(&view);
        }
        let n = f64::from(u32::try_from(members.len()).unwrap_or(u32::MAX));
        Vec2::new(centre.x / n, centre.y / n)
    }

    /// `DCM2_set_g_node::generate_foa_data(processor)` (0x533c20): a `DCM2_foa_g_node_data` of the set (+408), then
    /// `generate_simple` (0x533b10). With the computing object type (slot 58) 0:
    ///
    /// 1. The generation of the data of the set (slot 26).
    /// 2. `generate_members` (0x533680, [`Self::foa_set_generate_members`]).
    /// 3. With a bond of `single_bond_compute_case` (0x95ffa0) whose member has no bit 2 of +492: a
    ///    `DCM2_foa_subsequent_compute_data` of the member with the d node of the bond, its generation, and
    ///    `register_generating_object`.
    ///
    /// O(m) in the members, plus each generation.
    ///
    /// The bi-scalable set (the type 9) and the rigid set (10) have this function.
    ///
    /// # Panics
    ///
    /// For a scalable set (the type 7) and a uni-scalable set (8): `DCM2_scalable_set_g_node::generate_foa_data`
    /// (0x533d80) and `DCM2_uni_scalable_set_g_node::generate_foa_data` (0x534010), with their
    /// `DCM2_foa_non_rigid_set_data` and `generate_from_bonds`, have no port.
    pub(super) fn foa_set_generate(&mut self, set: Id<GNode>, pr: &mut FoaProcessor) {
        match self.geometry(set).kind.0 {
            7 => not_ported("DCM2_scalable_set_g_node::generate_foa_data", 0x53_3d80),
            8 => not_ported("DCM2_uni_scalable_set_g_node::generate_foa_data", 0x53_4010),
            _ => {}
        }
        let data = self.foa_new_data(pr, set, DataKind::GNode);
        if self.lc_computing_object_type(set) != 0 {
            return;
        }
        self.foa_data_generate(pr, data);
        self.foa_set_generate_members(set, pr);
        let Some(h) = self.single_bond_compute_case(set) else {
            return;
        };
        let member = self.bonds[h].g_node;
        if self.g_nodes[member].flags_492 & 4 != 0 {
            return;
        }
        let mut compute = FoaData::new(DataKind::SubsequentCompute, member);
        compute.v_nodes = vec![VNode::D(self.bonds[h].d_node)];
        let compute = pr.data.insert(compute);
        self.foa_data_generate(pr, compute);
        pr.generating.push(compute);
    }

    /// `DCM2_set_g_node::generate_members(processor)` (0x533680): each member of the set, from the head of the member
    /// list, that is not regenerating (`DCM2_foa_processor::regenerating`) gets its data (+408) and its generation: a
    /// `DCM2_foa_g_node_data` for a member with the bit 2 of +492 and no split parent (slot 48), else a
    /// `DCM2_foa_in_set_g_node_data`. A member that is fixed (+140 is 0), has a freedom that is not fixed, and has no
    /// bit 2 of +492 then gets a `DCM2_foa_subsequent_fix_data`, its generation, and `register_generating_object`.
    /// Then each node of the dependence trees of the regenerating members ([`Self::foa_push_dependence_tree`]) gets a
    /// `DCM2_foa_regenerating_g_node_data` and its generation. O(m·b) in the members and the bonds, plus each
    /// generation.
    pub(super) fn foa_set_generate_members(&mut self, set: Id<GNode>, pr: &mut FoaProcessor) {
        let members = self.set_members(set);
        for &m in &members {
            if self.foa_regenerating(m) {
                continue;
            }
            let kind = if self.g_nodes[m].flags_492 & 4 != 0 && self.split_parent(m).is_none() {
                DataKind::GNode
            } else {
                DataKind::InSet
            };
            let data = self.foa_new_data(pr, m, kind);
            self.foa_data_generate(pr, data);
            if self.g_nodes[m].fixed == super::super::nodes::FixedState::FIXED
                && !pr.all_freedoms_fixed(data)
                && self.g_nodes[m].flags_492 & 4 == 0
            {
                let fix = pr.data.insert(FoaData::new(DataKind::SubsequentFix, m));
                self.foa_data_generate(pr, fix);
                pr.generating.push(fix);
            }
        }
        let mut tree = Vec::new();
        let mut flagged = HashSet::new();
        for &m in &members {
            if self.foa_regenerating(m) {
                self.foa_push_dependence_tree(m, &mut flagged, &mut tree);
            }
        }
        for g in tree {
            self.foa_regenerating_generate(g, pr);
        }
    }

    /// The static `push_dependence_tree(g, flagged)` (0x533010): with `g` not flagged, each bond of `g` (the list +168
    /// from the head) whose d node has the type 15 or 24 and has `g` as its dependee gives the tree of the dependent
    /// of the d node first, then `g` goes into the flagged nodes. `generate_members` (0x533680) copies the flagged
    /// nodes onto a stack from the last, thus it takes them in the order of their pushes. O(n·b).
    fn foa_push_dependence_tree(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, tree: &mut Vec<Id<GNode>>) {
        if flagged.contains(&g) {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if matches!(self.d_nodes[d].kind.0, 15 | 24)
                && self.d_dependee(d) == Some(g)
                && let Some(dependent) = self.d_dependent(d)
            {
                self.foa_push_dependence_tree(dependent, flagged, tree);
            }
        }
        if flagged.insert(g) {
            tree.push(g);
        }
    }

    /// `DCM2_foa_in_set_g_node_data::collect_supports()` (0x51c400): each freedom of the data of the set (+408 of
    /// `my_set`) that is not fixed goes to the tail of the local supports (`collect_all_unfixed`, 0x5383d0), if it is
    /// not there. The rows are the positional, the angular, and the internal freedoms of the member, less 1 for a
    /// fixed-radius circle. O(n).
    pub(super) fn foa_in_set_collect_supports(&self, pr: &mut FoaProcessor, data: Id<FoaData>) -> i32 {
        let g = pr.data[data].g;
        let set = self.my_set(g).expect("an in-set data has the set of its member");
        let list = pr.named.local_supports;
        if let Some(&own) = pr.g_data.get(&set) {
            for f in pr.data[own].current().to_vec() {
                if pr.freedoms[f].status != FIXED && pr.list_of(f) != Some(list) {
                    pr.move_freedom(f, list);
                    pr.freedom_to_tail(f);
                }
            }
        }
        let rows = self.foa_n_positional_dof(g) + self.foa_n_angular_dof(g) + self.foa_n_internal_dof(g);
        rows - i32::from(self.geometry(g).kind.0 == 12)
    }

    /// `DCM2_foa_in_set_g_node_data::populate_derivative_matrices(A1, A2)` (0x52d340): the numeric geometries of the
    /// member and of its set (`init_for_foa` with the FOA centres of their data), [`in_set_derivatives`] into A1 and a
    /// matrix M (5 × 4), then for each row i of A2 each local support of the set (+72) gets M(i, component +80) at
    /// (i, +112). O(m·s).
    ///
    /// # Panics
    ///
    /// If the set has no FOA data (the original reads a null pointer), or for a support of a component more than 4
    /// (the original reads out of the buffer of M).
    pub(super) fn foa_in_set_populate(&self, pr: &FoaProcessor, data: Id<FoaData>, a1: &mut Matrix, a2: &mut Matrix) {
        let g = pr.data[data].g;
        let set = self.my_set(g).expect("an in-set data has the set of its member");
        let own = *pr.g_data.get(&set).expect("the set of an in-set data has its FOA data");
        let end = self.foa_numeric_geometry(pr, g);
        let member = InSetEnd {
            kind: self.geometry(g).kind.0,
            reference: end.geometry.reference,
            angle_scale: end.geometry.angle_scale,
        };
        let set_end = InSetEnd {
            kind: self.geometry(set).kind.0,
            // `init_for_foa` (0x74eeb0): the valid FOA centre, else (0, 0) for the set types 7 thru 10.
            reference: pr.data[own].centre.unwrap_or(Vec2::new(0.0, 0.0)),
            angle_scale: pr.scales[0],
        };
        let view = self.bond_globals().view;
        let direction = if member.kind == 1 {
            self.bond_geometry(g).line_direction(&view, true, true)
        } else {
            Vec2::new(0.0, 0.0)
        };
        let e1 = if member.kind == 0 || member.kind == 1 {
            if set_end.kind == 8 {
                self.aniso_set_direction_turned(set)
            } else {
                Vec2::new(0.0, 0.0)
            }
        } else {
            Vec2::new(0.0, 0.0)
        };
        // The matrix M of the original (5 × 4, 20 values) keeps its values in the inline buffer of 25 values (+24),
        // and the constructor writes 0 into the first 20 only. The second scale freedom of a bi-scalable set (the
        // type 9, the component 4) reads M(i, 4), the values 20 thru 24 of the buffer, which nothing writes: a defect
        // of the original, which reads stack memory there (measured with `gdb` in the api session of the seed 1745:
        // the bits of stack addresses, for example 0x00007ffff531bcbf). The column is one column past the size of M.
        // `foa_in_set_derivatives` writes no scale value for the type 9 (its first scale column 3 also stays 0 from
        // the constructor), thus a matrix of the correct size gives 0.0 for the column 4 too. The port gives 0.0.
        let mut m = Matrix::zeros(SET_ROWS, SET_COLUMNS + 1);
        in_set_derivatives(a1, &member, &mut m, &set_end, direction, e1);
        let rows = i32::try_from(a2.rows()).unwrap_or(i32::MAX);
        let supports = pr.list_nodes(pr.named.local_supports);
        for i in 0..rows {
            for &f in &supports {
                if pr.freedoms[f].kind == FreedomKind::Plain(set) {
                    let value = get_at(&m, i, pr.freedoms[f].component);
                    set_at(a2, i, pr.freedoms[f].column, value);
                }
            }
        }
    }

    /// `DCM2_foa_indirect::create_freedom_nodes(stack)` (0x526300) of the indirect data `data`: from the last push of
    /// `stack`, a dependent freedom gives each freedom that it depends on (its dependent records from the head), and an
    /// independent freedom gives itself, once each. A system variable (slot 30) goes to the supports (+120), and each
    /// other freedom to the freedoms (+104), each array from the last given freedom. A fixed freedom gives nothing.
    /// O(n) in the freedoms and their records.
    ///
    /// `ignore_dependence_on_directions` (slot 27, 0x532190) gives `false` for the two indirect classes, thus no
    /// freedom is left out for `a_direction`.
    ///
    /// # Panics
    ///
    /// For a dependent freedom with no dependent list: the original reads a null pointer.
    fn foa_create_freedom_nodes(&self, pr: &mut FoaProcessor, data: Id<FoaData>, mut stack: Vec<Id<FreedomNode>>) {
        let mut flagged = HashSet::new();
        let (mut freedoms, mut supports) = (Vec::new(), Vec::new());
        let ignore = self.foa_ignore_directions(pr, data);
        while let Some(f) = stack.pop() {
            let dependent = pr.freedoms[f].status == DEPENDENT;
            let given: Vec<Id<FreedomNode>> = match pr.freedoms[f].status {
                DEPENDENT => pr
                    .dependent_records_of(f)
                    .expect("a dependent freedom has its dependent list (+96)")
                    .into_iter()
                    .map(|r| pr.dependee_freedom(r))
                    .collect(),
                INDEPENDENT => vec![f],
                _ => Vec::new(),
            };
            for x in given {
                if flagged.insert(x) {
                    if self.foa_constraint_a_system_variable(pr, x) {
                        supports.push(x);
                    } else if !(dependent && ignore && self.foa_a_direction(pr, x)) {
                        freedoms.push(x);
                    }
                }
            }
        }
        freedoms.reverse();
        supports.reverse();
        pr.data[data].freedoms = freedoms;
        pr.data[data].indirect_supports = supports;
    }

    /// The source data (+176) of the indirect data `data` with the freedoms `freedoms`: `operator new(0xA0)` with the
    /// vtable 0xD90358 (`DCM2_foa_data`). O(1).
    fn foa_new_source(pr: &mut FoaProcessor, data: Id<FoaData>, freedoms: Vec<Id<FreedomNode>>) -> Id<FoaData> {
        let mut source = FoaData::new(DataKind::Source, pr.data[data].g);
        source.freedoms = freedoms;
        let source = pr.data.insert(source);
        pr.data[data].source = Some(source);
        source
    }

    /// `DCM2_foa_subsequent_fix_data::initialise()` (0x526a90): the freedoms of the data of the member (+408) that are
    /// not fixed go onto a stack. The source data gets them from the last push, then
    /// [`Self::foa_create_freedom_nodes`] takes the stack. The result is `true`. O(n).
    ///
    /// # Panics
    ///
    /// If the member has no FOA data: the original reads a null pointer.
    pub(super) fn foa_subsequent_fix_initialise(&self, pr: &mut FoaProcessor, data: Id<FoaData>) -> bool {
        let g = pr.data[data].g;
        let own = *pr
            .g_data
            .get(&g)
            .expect("the member of a subsequent fix data has its FOA data");
        let stack: Vec<_> = pr.data[own]
            .current()
            .iter()
            .copied()
            .filter(|&f| pr.freedoms[f].status != FIXED)
            .collect();
        let mut source = stack.clone();
        source.reverse();
        Self::foa_new_source(pr, data, source);
        self.foa_create_freedom_nodes(pr, data, stack);
        true
    }

    /// `DCM2_foa_subsequent_fix_data::collect_supports()` (0x51cda0): each support (+120) goes to the local supports
    /// (slot 20). The rows are the freedoms of the source data. O(n).
    pub(super) fn foa_subsequent_fix_collect_supports(pr: &mut FoaProcessor, data: Id<FoaData>) -> i32 {
        let list = pr.named.local_supports;
        for f in pr.data[data].indirect_supports.clone() {
            pr.move_freedom(f, list);
        }
        let source = pr.data[data].source.expect("an indirect data has its source data");
        pr.data[source].n_freedoms()
    }

    /// The matrices of the dependence of the source freedoms of the indirect data `data`, k rows (one for each source
    /// freedom) and the columns `cols1` and `cols2`: a dependent source freedom i writes the coefficient c of each of
    /// its records into (i, +112 of the freedom X that it depends on) of the first matrix, or −c into the second
    /// matrix if X is a system variable. With `ignore`, a dependence on a direction (`a_direction`) writes nothing. An
    /// independent source freedom writes 1.0 at (i, its +112) of the first matrix. O(n) in the freedoms and their
    /// records.
    ///
    /// # Panics
    ///
    /// For a dependent source freedom with no dependent list: the original reads a null pointer.
    fn foa_source_dependence(
        &self,
        pr: &FoaProcessor,
        data: Id<FoaData>,
        (cols1, cols2): (usize, usize),
        ignore: bool,
    ) -> (Matrix, Matrix) {
        let source = pr.data[data].source.expect("an indirect data has its source data");
        let freedoms = pr.data[source].current().to_vec();
        let mut first = Matrix::zeros(freedoms.len(), cols1);
        let mut second = Matrix::zeros(freedoms.len(), cols2);
        for (i, &f) in freedoms.iter().enumerate() {
            let i = i32::try_from(i).unwrap_or(i32::MAX);
            match pr.freedoms[f].status {
                DEPENDENT => {
                    let records = pr
                        .dependent_records_of(f)
                        .expect("a dependent source freedom has its dependent list (+96)");
                    for r in records {
                        let x = pr.dependee_freedom(r);
                        let c = pr.dependent_records[r].coefficient;
                        if self.foa_constraint_a_system_variable(pr, x) {
                            set_at(&mut second, i, pr.freedoms[x].column, -c);
                        } else if !(ignore && self.foa_a_direction(pr, x)) {
                            set_at(&mut first, i, pr.freedoms[x].column, c);
                        }
                    }
                }
                INDEPENDENT => set_at(&mut first, i, pr.freedoms[f].column, 1.0),
                _ => {}
            }
        }
        (first, second)
    }

    /// `DCM2_foa_subsequent_fix_data::populate_derivative_matrices(A1, A2)` (0x52d050): the two matrices of
    /// [`Self::foa_source_dependence`] with the columns of A1 and A2, each times the identity of the side k. O(k²·n).
    pub(super) fn foa_subsequent_fix_populate(
        &self,
        pr: &FoaProcessor,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
    ) {
        let (first, second) = self.foa_source_dependence(pr, data, (a1.cols(), a2.cols()), false);
        let unit = identity(first.rows());
        *a1 = product(&unit, &first);
        *a2 = product(&unit, &second);
    }

    /// `DCM2_foa_indirect::initialise()` (0x526dd0) of a subsequent compute data or of a resolved set data. O(n) in the
    /// freedoms.
    ///
    /// 1. The constraint list, then `early_process_constraints` (slot 28). A subsequent compute data (0x51a190): slot
    ///    132 (`allocate_foa_data` with no bond) of each v node (+184). A resolved set data:
    ///    [`Self::foa_resolved_early_constraints`].
    /// 2. `collect_freedoms` (slot 29) into the solving list. A subsequent compute data (`DCM2_foa_indirect`,
    ///    0x519f70): slot 31 (`collect_supports(solving list, null, false)`) of each record. A resolved set data:
    ///    [`Self::foa_resolved_collect_freedoms`].
    /// 3. Each head of the solving list goes onto a stack, and onto the source stack if it is not a system variable,
    ///    then to the list of its status (`restore_list`).
    /// 4. The source data gets the source stack from its last push, [`Self::foa_create_freedom_nodes`] takes the
    ///    stack, and the source data shares the constraint list.
    /// 5. `process_auxiliary_freedoms` (slot 10) with a stack, and `append_auxiliaries` of the source data, from the
    ///    last push. The result is `true`.
    ///
    /// # Panics
    ///
    /// If a freedom of the solving list has an unknown status: the original loops forever there.
    pub(super) fn foa_indirect_initialise(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) -> bool {
        if pr.data[data].constraints.is_none() {
            pr.data[data].constraints = Some(pr.c_lists.insert(NodeList::new()));
        }
        let resolved = pr.data[data].kind == DataKind::ResolvedSet;
        if resolved {
            self.foa_resolved_early_constraints(pr, data);
        }
        for v in pr.data[data].v_nodes.clone() {
            match v {
                VNode::D(d) => self.foa_allocate_d_data(pr, d, data, None),
                VNode::R(_) => not_ported(
                    "slot 132 of an r node in early_process_constraints of DCM2_foa_subsequent_compute_data",
                    0x51_a190,
                ),
            }
        }
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let solving = pr.named.solving;
        if resolved {
            self.foa_resolved_collect_freedoms(pr, data, solving);
        } else {
            for c in nodes_of(&pr.c_data, &pr.c_lists, list) {
                self.foa_c_collect_supports(pr, c, solving, None, false);
            }
        }
        let (mut stack, mut source) = (Vec::new(), Vec::new());
        while let Some(f) = pr.head(solving) {
            if !self.foa_constraint_a_system_variable(pr, f) {
                source.push(f);
            }
            stack.push(f);
            pr.restore_list(f);
            assert!(
                pr.head(solving) != Some(f),
                "restore_list (0x536d90) of a freedom with an unknown status: the original loops forever here"
            );
        }
        source.reverse();
        let source = Self::foa_new_source(pr, data, source);
        self.foa_create_freedom_nodes(pr, data, stack);
        pr.data[source].constraints = pr.data[data].constraints;
        let mut auxiliary = Vec::new();
        self.foa_process_auxiliary_freedoms(pr, data, Some(&mut auxiliary));
        auxiliary.reverse();
        pr.data[source].freedoms.extend(auxiliary);
        true
    }

    /// `DCM2_foa_indirect::collect_supports()` (0x519fc0): the rows of the records of the constraint list, and each
    /// support (+120) goes to the local supports (slot 20). O(n).
    pub(super) fn foa_indirect_collect_supports(pr: &mut FoaProcessor, data: Id<FoaData>) -> i32 {
        let rows = pr.data[data].constraints.map_or(0, |list| {
            nodes_of(&pr.c_data, &pr.c_lists, list)
                .iter()
                .map(|&c| pr.c_data[c].rows)
                .sum()
        });
        let list = pr.named.local_supports;
        for f in pr.data[data].indirect_supports.clone() {
            pr.move_freedom(f, list);
        }
        rows
    }

    /// `DCM2_foa_indirect::populate_derivative_matrices(A1, A2)` (0x52cc50): the source freedoms get their indices as
    /// their columns (+112), and slot 13 of the source data (the derivatives of the constraints,
    /// [`Self::foa_populate_derivative_matrices`]) writes B1 (the rows of A1 × the source freedoms) and B2 (the size
    /// of A2). Then the freedoms of the data get their indices as their columns, and with the two matrices T1 and T2
    /// of [`Self::foa_source_dependence`], A1 = B1·T1 and A2 = B1·T2 + B2. O(m·k·n).
    pub(super) fn foa_indirect_populate(
        &mut self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
    ) {
        let source = pr.data[data].source.expect("an indirect data has its source data");
        let number = |pr: &mut FoaProcessor, x: Id<FoaData>| {
            for (i, f) in pr.data[x].current().to_vec().into_iter().enumerate() {
                pr.freedoms[f].column = i32::try_from(i).unwrap_or(i32::MAX);
            }
        };
        number(pr, source);
        let mut b1 = Matrix::zeros(a1.rows(), pr.data[source].current().len());
        let mut b2 = Matrix::zeros(a2.rows(), a2.cols());
        self.foa_populate_derivative_matrices(pr, source, &mut b1, &mut b2);
        number(pr, data);
        let ignore = self.foa_ignore_directions(pr, data);
        let (t1, t2) = self.foa_source_dependence(pr, data, (a1.cols(), a2.cols()), ignore);
        *a1 = product(&b1, &t1);
        *a2 = sum(&product(&b1, &t2), &b2);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The angle scale of the api session of the seed 1745, measured with `gdb` at the entry of
    /// `foa_in_set_derivatives` (0x5170b0).
    const SCALE: u64 = 0x4030_131c_36a1_3837;

    /// The bi-scalable set of the seed 1745: the type 9, its centre (95, 8.5) the deduced centre.
    fn set_end() -> InSetEnd {
        InSetEnd {
            kind: 9,
            reference: Vec2::new(95.0, 8.5),
            angle_scale: f64::from_bits(SCALE),
        }
    }

    /// The point member at `reference` of the set of [`set_end`].
    fn point(reference: Vec2) -> InSetEnd {
        InSetEnd {
            kind: 0,
            reference,
            angle_scale: f64::from_bits(SCALE),
        }
    }

    /// The rows of the matrices of one point member: A1 and the first two rows of the column 2 of M.
    fn point_rows(member: &InSetEnd) -> (Matrix, [u64; 2]) {
        let mut a1 = Matrix::zeros(2, 2);
        let mut m = Matrix::zeros(SET_ROWS, SET_COLUMNS + 1);
        in_set_derivatives(
            &mut a1,
            member,
            &mut m,
            &set_end(),
            Vec2::new(0.0, 0.0),
            Vec2::new(0.0, 0.0),
        );
        let column = [get_at(&m, 0, 2).to_bits(), get_at(&m, 1, 2).to_bits()];
        (a1, column)
    }

    #[test]
    fn the_point_members_of_a_bi_scalable_set_have_the_rotation_of_the_original() {
        // The three members of the seed 1745, measured with `gdb`: the original dependence matrices of the three in-set
        // data have these values in their rotation column (the inverse of A1 is the identity).
        let (a1, first) = point_rows(&point(Vec2::new(95.0, 8.5)));
        assert_eq!(a1.to_row_major(), vec![1.0, 0.0, 0.0, 1.0]);
        assert_eq!(first, [0, (-0.0f64).to_bits()]);
        let (_, second) = point_rows(&point(Vec2::new(95.0, f64::from_bits(0x4026_ffff_ffff_ffff))));
        assert_eq!(second, [0x3fc7_e377_c227_745a, (-0.0f64).to_bits()]);
        let (_, third) = point_rows(&point(Vec2::new(101.0, f64::from_bits(0x4020_ffff_ffff_ffff))));
        assert_eq!(third, [0xbc9f_d9f5_02df_45d3, 0xbfd7_e377_c227_745e]);
    }

    /// The two scale columns (3 and 4) of a bi-scalable set stay 0.0. The original reads the column 4 past the end
    /// of its matrix, and the port gives the value of a matrix of the correct size.
    #[test]
    fn the_scale_columns_of_a_bi_scalable_set_are_0() {
        let mut a1 = Matrix::zeros(2, 2);
        let mut m = Matrix::zeros(SET_ROWS, SET_COLUMNS + 1);
        let member = point(Vec2::new(101.0, 9.0));
        in_set_derivatives(
            &mut a1,
            &member,
            &mut m,
            &set_end(),
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 0.0),
        );
        for i in 0..5 {
            assert_eq!((get_at(&m, i, 3), get_at(&m, i, 4)), (0.0, 0.0), "the row {i}");
        }
    }

    #[test]
    fn a_line_member_of_a_scalable_set_has_the_scale_of_its_normal() {
        // The type 7 adds the scale column (d % n), and the second row of a line has −L_m/L in the rotation column.
        let set = InSetEnd {
            kind: 7,
            reference: Vec2::new(1.0, 2.0),
            angle_scale: 4.0,
        };
        let line = InSetEnd {
            kind: 1,
            reference: Vec2::new(3.0, 5.0),
            angle_scale: 2.0,
        };
        let mut a1 = Matrix::zeros(2, 2);
        let mut m = Matrix::zeros(SET_ROWS, SET_COLUMNS + 1);
        in_set_derivatives(&mut a1, &line, &mut m, &set, Vec2::new(0.6, 0.8), Vec2::new(0.0, 0.0));
        let n = Vec2::new(0.8, -0.6);
        let d = Vec2::new(2.0, 3.0);
        assert_eq!(get_at(&m, 0, 0), -n.x);
        assert_eq!(get_at(&m, 0, 1), -n.y);
        assert_eq!(get_at(&m, 0, 2), (-d).dot(Vec2::new(0.6, 0.8)) / 4.0);
        assert_eq!(get_at(&m, 0, 3), d.dot(n));
        assert_eq!(get_at(&m, 1, 2), -0.5);
        assert_eq!(a1.to_row_major(), vec![1.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn the_sum_and_the_identity_of_the_indirect_matrices() {
        let a = Matrix::from_row_major(2, 2, &[1.0, 2.0, 3.0, 4.0]);
        let b = Matrix::from_row_major(2, 2, &[0.5, -2.0, 0.0, 1.0]);
        assert_eq!(sum(&a, &b).to_row_major(), vec![1.5, 0.0, 3.0, 5.0]);
        assert_eq!(product(&identity(2), &a).to_row_major(), a.to_row_major());
    }
}
