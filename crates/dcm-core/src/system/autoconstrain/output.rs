//! The outputs of the class types: `DCM2_idimension_system::output_equivalence_classes` (0x2990f0),
//! `DCM2_auto_equivalence_class::sort` (0x299000), and `DCM2_autocon_output_equiv_class` (0x298ee0).

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::DType;
use dcm_types::{AppPtr, ffi};

use super::super::System;
use super::super::nodes::GNode;
use super::AUTOCON_MAX_CONSTRAINTS;
use super::frame::AutoconRun;
use crate::model::arena::Id;

/// The key of option 10320 (`FVER_AUTOCON_EQUIV_CLASS`).
const AUTOCON_EQUIV_CLASS: i32 = 10320;

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::output_equivalence_classes(T, L, A)` (0x2990f0). O(n²) in the nodes of the classes.
    ///
    /// 1. No d node in the auto-dimension list (+2912) gives nothing.
    /// 2. `autocon_evaluate(true)` (its result has no effect) and `re_initialise`. The two g nodes of each d node of the
    ///    list get the number 0 (+48).
    /// 3. Each head of the list: its first g node, then its second g node, with the number 0, get the number 1 and go
    ///    onto a stack. Then the d node goes (slot 21).
    /// 4. The classes: each node of the stack from the top with the number 1 and an equivalence class of T other than
    ///    0 starts a class, and each later node with the number 1 and the same class joins it. Each member gets the
    ///    number 0.
    /// 5. The order list: the stack +3072 from the bottom, or the third list (+2984).
    /// 6. Each class with two members or more gets `DCM2_auto_equivalence_class::sort` with the order list. Then with
    ///    option 10320 not 1 or option 10100 at 1: `DCM2_autocon_output_equiv_class`. Else `output_segments` (0x290600)
    ///    with the linear and the angular tolerance of the call.
    pub(super) fn output_equivalence_classes(&mut self, run: &mut AutoconRun, t: i32, tolerances: [f64; 2]) {
        let p = run.p;
        let list = self.partitions[p].auto_dimensions;
        if self.d_lists[list].head().is_none() {
            return;
        }
        self.autocon_evaluate(p, true);
        self.re_initialise_partition(p);
        for d in self.autocon_list_nodes(p) {
            for g in self.d_end_nodes(d) {
                self.g_nodes[g].number = 0;
            }
        }
        let mut stack: Vec<Id<GNode>> = Vec::new();
        while let Some(d) = self.d_lists[list].head() {
            for g in self.d_end_nodes(d) {
                if self.g_nodes[g].number == 0 {
                    self.g_nodes[g].number = 1;
                    stack.push(g);
                }
            }
            self.erase_d_node(d);
        }
        let walk: Vec<Id<GNode>> = stack.iter().rev().copied().collect();
        let mut classes: Vec<Vec<Id<GNode>>> = Vec::new();
        for (i, &g) in walk.iter().enumerate() {
            if self.g_nodes[g].number == 0 {
                continue;
            }
            let class = self.autocon_class(g, t);
            if class == 0 {
                continue;
            }
            self.g_nodes[g].number = 0;
            let mut members = vec![g];
            for &h in &walk[i + 1..] {
                if self.g_nodes[h].number != 0 && self.autocon_class(g, t) == self.autocon_class(h, t) {
                    self.g_nodes[h].number = 0;
                    members.push(h);
                }
            }
            classes.push(members);
        }
        let order: Vec<Id<GNode>> = match &run.first {
            Some(first) if !first.is_empty() => first.clone(),
            _ => run.lists[2].clone(),
        };
        let direct = self.globals.options.get(AUTOCON_EQUIV_CLASS) != 1
            || self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1;
        for members in &mut classes {
            if members.len() <= 1 {
                continue;
            }
            sort_class(members, &order);
            if direct {
                self.autocon_output_class(t, members);
            } else {
                self.output_segments(p, t, members, tolerances);
            }
        }
    }

    /// `DCM2_autocon_output_equiv_class(n, members, globals, T)` (0x298ee0): the application pointers of the members,
    /// IDENTICAL as COINCIDENT, and the callback `automatic_class(T, n, members, pointers)`. O(n).
    pub(super) fn autocon_output_class(&mut self, t: i32, members: &[Id<GNode>]) {
        let t = if t == 8 { 6 } else { t };
        let d_type = DType::try_from(ffi::DCM_d_type(t)).expect("a class has a public type");
        let apps: Vec<AppPtr> = members.iter().map(|&g| self.geometry(g).app).collect();
        let nodes: Vec<_> = members
            .iter()
            .map(|&g| super::super::delete::g_node_handle(g))
            .collect();
        self.send_frustum_reads();
        self.app.automatic_class(d_type, &nodes, &apps);
    }
}

/// `DCM2_auto_equivalence_class::sort(list, n)` (0x299000): count − 1 passes over the neighbours (a, b) of the class:
/// each node has the score n − its position in the list (0.0 if it is not in the list), and a higher score of b puts b
/// first. An empty list (a null array) gives no change. O(m²) passes, O(n) for each score.
fn sort_class(members: &mut [Id<GNode>], order: &[Id<GNode>]) {
    if order.is_empty() {
        return;
    }
    let n = f64::from(i32::try_from(order.len()).unwrap_or(i32::MAX));
    let score = |g: Id<GNode>| {
        let mut value = n;
        for &x in order {
            if x == g {
                return value;
            }
            value -= 1.0;
        }
        0.0
    };
    for _ in 1..members.len() {
        for j in 0..members.len() - 1 {
            let (a, b) = (members[j], members[j + 1]);
            if score(b) > score(a) {
                members.swap(j, j + 1);
            }
        }
    }
}
