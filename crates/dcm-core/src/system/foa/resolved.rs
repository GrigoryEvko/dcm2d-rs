//! The FOA data of a resolved set: `DCM2_resolved_set::generate_foa_data` (0x5335e0) and
//! `DCM2_foa_resolved_set_data` (vtable 0xD90C30), a `DCM2_foa_indirect` with the slots of
//! `DCM2_foa_resolved_set_base`.
//!
//! The constraints of the data are the supports of the set (the bonds +528). Its source freedoms are the freedoms of
//! the g nodes of these bonds, and the freedoms of each node whose freedom depends on one of them
//! (`collect_freedoms`, 0x527ad0). Its own freedoms are the freedoms that the source freedoms depend on
//! (`create_freedom_nodes`). A set that only translates (+542) leaves out the dependence on a direction.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::GNode;
use super::model::{DEPENDENT, DataKind, FIXED, FoaData, FoaProcessor, FreedomKind, FreedomNode, INDEPENDENT};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};

impl<F: Application> System<F> {
    /// `DCM2_resolved_set::generate_foa_data(processor)` (0x5335e0): a `DCM2_foa_resolved_set_data` of the set (+408,
    /// the set at +184 of the data), and its generation. O(1) plus the generation.
    pub(super) fn foa_resolved_set_generate(&mut self, set: Id<GNode>, pr: &mut FoaProcessor) {
        let data = pr.data.insert(FoaData::new(DataKind::ResolvedSet, set));
        pr.g_data.insert(set, data);
        self.foa_data_generate(pr, data);
    }

    /// `DCM2_foa_resolved_set_data::rigid_set()` (slot 30, 0x51a120): the set type (+544) is 1. O(1).
    fn foa_resolved_rigid_set(&self, set: Id<GNode>) -> bool {
        self.set_data(set).set_type == 1
    }

    /// `DCM2_foa_resolved_set_base::ignore_dependence_on_directions()` (slot 27, 0x5321a0) of the data `data`: slot 31
    /// (`translation_only`, 0x51a140, the byte +542 of the set) for a resolved set data, and `false` for the other
    /// indirect classes (0x532190). O(1).
    pub(super) fn foa_ignore_directions(&self, pr: &FoaProcessor, data: Id<FoaData>) -> bool {
        pr.data[data].kind == DataKind::ResolvedSet && self.set_data(pr.data[data].g).kind_2
    }

    /// `DCM2_foa_freedom_node::a_direction()` (0x537e10): a freedom of a g node (+72) whose component (+80) is the
    /// direction of its type: 1 for a line (1), 2 for the types 3 thru 10 and 26. O(1).
    pub(super) fn foa_a_direction(&self, pr: &FoaProcessor, f: Id<FreedomNode>) -> bool {
        let FreedomKind::Plain(g) = pr.freedoms[f].kind else {
            return false;
        };
        let component = pr.freedoms[f].component;
        match self.geometry(g).kind.0 {
            1 => component == 1,
            3..=10 | 26 => component == 2,
            _ => false,
        }
    }

    /// `DCM2_foa_resolved_set_base::early_process_constraints()` (slot 28, 0x51a070): slot 132
    /// (`allocate_foa_data(data, bond)`) of the d node of each support of the set (slots 17 and 18: the array +528
    /// from index 0), then `rearrange_singular_tangents` (slot 32, 0x51a150, `true`) gives `rearrange_special_cases`
    /// (slot 11). O(n) in the supports.
    pub(super) fn foa_resolved_early_constraints(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        let set = pr.data[data].g;
        for h in self.set_data(set).supports.clone() {
            let d = self.bonds[h].d_node;
            self.foa_allocate_d_data(pr, d, data, Some(h));
        }
        self.foa_rearrange_special_cases(pr, data);
    }

    /// `DCM2_foa_resolved_set_base::flag_dependees(f, flagged)` (0x5210d0 and 0x51c7f0) for the freedom `f`: a dependent
    /// freedom flags each freedom of its dependent records (from the head) that is not a system variable and not a
    /// direction to leave out. An independent freedom that is not a system variable flags itself. O(n) in the records.
    ///
    /// # Panics
    ///
    /// For a dependent freedom with no dependent list: the original reads a null pointer.
    fn foa_flag_dependees(
        &self,
        pr: &FoaProcessor,
        data: Id<FoaData>,
        f: Id<FreedomNode>,
        flagged: &mut HashSet<Id<FreedomNode>>,
    ) {
        match pr.freedoms[f].status {
            DEPENDENT => {
                let ignore = self.foa_ignore_directions(pr, data);
                let records = pr
                    .dependent_records_of(f)
                    .expect("a dependent freedom has its dependent list (+96)");
                for r in records {
                    let x = pr.dependee_freedom(r);
                    let left_out = ignore && self.foa_a_direction(pr, x);
                    if !(self.foa_constraint_a_system_variable(pr, x) || left_out) {
                        flagged.insert(x);
                    }
                }
            }
            INDEPENDENT => {
                if !self.foa_constraint_a_system_variable(pr, f) {
                    flagged.insert(f);
                }
            }
            _ => {}
        }
    }

    /// The move of the freedom `f` to `list` in `collect_freedoms`, then [`Self::foa_flag_dependees`]. O(n) in the
    /// records.
    fn foa_collect_and_flag(
        &self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        f: Id<FreedomNode>,
        list: Id<NodeList<FreedomNode>>,
        flagged: &mut HashSet<Id<FreedomNode>>,
    ) {
        pr.move_freedom(f, list);
        self.foa_flag_dependees(pr, data, f, flagged);
    }

    /// `DCM2_foa_resolved_set_base::collect_freedoms(list)` (slot 29, 0x527ad0) of the data `data` into the solving
    /// list `list`. O(r·n²) in the records and the freedoms.
    ///
    /// 1. `process_coupled_equal_distances` (0x520700).
    /// 2. For each record with a bond of its g node (slot 47, `h_apply`): each freedom of the data of that g node that
    ///    is not auxiliary (slot 36), is not an internal freedom of a rigid set (slot 30), and is not fixed goes to
    ///    `list` and is flagged ([`Self::foa_flag_dependees`]).
    /// 3. A temporary data with the freedoms of `list` (from the tail, the stack of the original from its top) and a
    ///    temporary list T. For each record: slot 31 (`collect_supports(T, temporary data, true)`). The walk of T from
    ///    its head finds a dependent freedom that depends on a flagged freedom: each freedom of the data of its g node
    ///    that is not in `list` and not fixed goes to `list` and is flagged. If that moves a freedom, each freedom of
    ///    T goes to the list of its status (`restore_list`), and the step 3 starts again. Else the walk goes on, and
    ///    at its end each freedom of T goes to the list of its status.
    ///
    /// # Panics
    ///
    /// For a support with an equal size: `process_coupled_equal_distances` has no port in the analysis.
    pub(super) fn foa_resolved_collect_freedoms(
        &mut self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        list: Id<NodeList<FreedomNode>>,
    ) {
        let set = pr.data[data].g;
        if self
            .set_data(set)
            .supports
            .iter()
            .any(|&h| self.foa_d_equal_size(self.bonds[h].d_node))
        {
            not_ported(
                "DCM2_foa_g_data::process_coupled_equal_distances of a resolved set with an equal size",
                0x52_0700,
            );
        }
        let mut flagged = HashSet::new();
        let constraints = pr.data[data].constraints.expect("the data has its constraint list");
        let rigid = self.foa_resolved_rigid_set(set);
        for c in nodes_of(&pr.c_data, &pr.c_lists, constraints) {
            let Some(h) = pr.c_data[c].apply else { continue };
            let g = self.bonds[h].g_node;
            let own = *pr.g_data.get(&g).expect("the g node of a support has its FOA data");
            for f in pr.data[own].current().to_vec() {
                let auxiliary = matches!(pr.freedoms[f].kind, FreedomKind::Auxiliary { .. });
                let internal = rigid && self.foa_an_internal_freedom(pr, f);
                if !(auxiliary || internal) && pr.freedoms[f].status != FIXED {
                    self.foa_collect_and_flag(pr, data, f, list, &mut flagged);
                }
            }
        }
        'restart: loop {
            let mut present = pr.list_nodes(list);
            present.reverse();
            let mut temporary = FoaData::new(DataKind::Source, set);
            temporary.freedoms = present;
            let temporary = pr.data.insert(temporary);
            let others = pr.lists.insert(NodeList::new());
            for c in nodes_of(&pr.c_data, &pr.c_lists, constraints) {
                self.foa_c_collect_supports(pr, c, others, Some(temporary), true);
                let mut moved = false;
                for t in pr.list_nodes(others) {
                    if pr.freedoms[t].status != DEPENDENT {
                        continue;
                    }
                    let depends = pr
                        .dependent_records_of(t)
                        .expect("a dependent freedom has its dependent list (+96)")
                        .into_iter()
                        .any(|r| flagged.contains(&pr.dependee_freedom(r)));
                    if !depends {
                        continue;
                    }
                    let FreedomKind::Plain(g) = pr.freedoms[t].kind else {
                        not_ported(
                            "foa_data of a freedom with no g node in collect_freedoms of a resolved set",
                            0x52_7ad0,
                        );
                    };
                    let own = *pr
                        .g_data
                        .get(&g)
                        .expect("the g node of a dependent freedom has its FOA data");
                    for f in pr.data[own].current().to_vec() {
                        if pr.list_of(f) != Some(list) && pr.freedoms[f].status != FIXED {
                            self.foa_collect_and_flag(pr, data, f, list, &mut flagged);
                            moved = true;
                        }
                    }
                    if moved {
                        break;
                    }
                }
                while let Some(head) = pr.head(others) {
                    pr.restore_list(head);
                    assert!(
                        pr.head(others) != Some(head),
                        "restore_list (0x536d90) of a freedom with an unknown status: the original loops forever here"
                    );
                }
                if moved {
                    continue 'restart;
                }
            }
            break;
        }
    }

    /// `DCM2_foa_resolved_set_base::collect_supports()` (0x51cec0): the source freedoms go to the local supports (slot
    /// 20), slot 31 (`collect_supports(local supports, data, false)`) of each record, the source freedoms go to the
    /// lists of their statuses, and each support (+120) goes to the local supports. The rows are the rows of the
    /// records. O(n) plus the records.
    pub(super) fn foa_resolved_collect_supports(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) -> i32 {
        let local = pr.named.local_supports;
        let source = pr.data[data].source.expect("an indirect data has its source data");
        let freedoms = pr.data[source].current().to_vec();
        for &f in &freedoms {
            pr.move_freedom(f, local);
        }
        let constraints = pr.data[data].constraints.expect("the data has its constraint list");
        for c in nodes_of(&pr.c_data, &pr.c_lists, constraints) {
            self.foa_c_collect_supports(pr, c, local, Some(data), false);
        }
        for &f in &freedoms {
            pr.restore_list(f);
        }
        let rows = nodes_of(&pr.c_data, &pr.c_lists, constraints)
            .iter()
            .map(|&c| pr.c_data[c].rows)
            .sum();
        for f in pr.data[data].indirect_supports.clone() {
            pr.move_freedom(f, local);
        }
        rows
    }
}
