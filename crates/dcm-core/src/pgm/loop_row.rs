//! The numeric row of a PGM loop dimension: `DCM2_pgm_loop_dimension_row` (0x70 bytes, vtable 0xdf2220, constructor
//! 0x6ddd20).
//!
//! # The original
//!
//! A loop hub that no resolve can compute (refer to [`super::hub`]) is a member of a subdiagram.
//! `process_members` (0xaa7a30) sets the byte +365 of the subdiagram if the loop of the hub constrains an offset
//! (`constrains_offset`, 0x8385b0). Then `process_for_resolve` (0xac7e40) and `process_for_compute` (0xac8e20) make
//! one `DCM2_pgm_loop_dimension_row` for each member hub, after the rows of the v records and
//! `recalculate_scales`. `process_for_compute` makes no row for a centroid hub with a spoke whose v record has the
//! status 0 (`representative_nv_status`, 0x74e380).
//!
//! The class is a subclass of `DCM2_dimension_row` with a null d node (+72): slot 656 (`my_dnode`) gives null. The
//! row has one row number (two for a centroid: slot 369 of the hub, `n_rows`) and no v record. Its fields:
//!
//! - +80: the hub.
//! - +88: the step of a linear component of the numerical derivative, S·(10·A), with the size S of the subdiagram
//!   (+240) and the angular resolution A (manager globals +96).
//! - +96: the step of an angle component, 10·A.
//! - +104: a `DCM2_identical_geometries_cache` (0x30 bytes): the unique rim g nodes in groups of identical records.
//!
//! The slots of the row that are not the base slots of `DCM2_matrix_row` (read in the vtable 0xdf2220):
//!
//! | Slot | Function | Address | Port |
//! |---|---|---|---|
//! | 280 | `write_derivative` | 0x718620 | [`System::loop_write_derivative`] |
//! | 288 | `write_2nd_derivatives` | 0x704cb0 | no entry, the failure flag |
//! | 304 | `write_residual` | 0x71e720 | [`System::loop_write_residual`] |
//! | 384 | `solved` | 0x6d4830 | [`System::loop_row_solved`] |
//! | 408, 368, 640 | `set_overdefined`, `variables_at_compute_success`, ... | 0x6cf370 | one `retn` |
//! | 416 | `type` | 0x6cf0e0 | 50 |
//! | 440 | `omit_from_solve_overconstrained` | 0x6d6080 | 1 (the d node is null) |
//! | 448 | `omit_from_solve_constraints` | 0x6e32f0 | not `is_centroid` |
//! | 568 | `affected_by_regeneration` | 0x6e3310 | 0 |
//! | 584 | `possible_occ_row` | 0x6d01b0 | `is_centroid` and not the argument |
//! | 600 | `mark_occ_row` | 0x6d9530 | nothing for a hub that is not a centroid |
//! | 632 | `solve_constraints_row` | 0x6e32e0 | `is_centroid` |
//!
//! # The port
//!
//! A row is a [`crate::numeric::process::MatrixRow`] with [`LoopRow`] in its field `loop_row`. The row has no v
//! record: its field `v` is `usize::MAX`, and its field `d` is the v node of the first v record, which no slot of
//! the row reads.

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::loops::Edge;
use super::not_ported;
use crate::measure::derivative::{COMPONENTS, zero_derivatives};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::numeric::process::MatrixRow;
use crate::numeric::subdiagram::Subdiagram;
use crate::system::System;
use crate::system::nodes::GNode;

/// The type of the row (slot 416, 0x6cf0e0).
pub const LOOP_ROW_TYPE: i32 = 50;

/// The fields of a `DCM2_pgm_loop_dimension_row` after its `DCM2_matrix_row` part.
#[derive(Clone, PartialEq, Debug)]
pub struct LoopRow {
    /// The hub (+80)
    pub hub: Id<GNode>,
    /// The step of a linear component (+88): S·(10·A)
    pub step: f64,
    /// The step of an angle component (+96): 10·A
    pub angle_step: f64,
    /// The groups of the identical geometries cache (+104, the vectors at +8 of the cache), in sequence. Each group
    /// starts with its first g node
    pub identicals: Vec<Vec<Id<GNode>>>,
}

impl LoopRow {
    /// `DCM2_identical_geometries_cache::get_vector_of_gnode` (0x6ddf40) with `n_identicals` (0x6de2a0) and
    /// `get_identical_gnode` (0x6de310): the group of `g`, or `g` alone if no group has it. O(n) in the rim g nodes.
    #[must_use]
    pub fn identicals_of(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        self.identicals
            .iter()
            .find(|group| group.contains(&g))
            .cloned()
            .unwrap_or_else(|| vec![g])
    }
}

impl<F: Application> System<F> {
    /// `DCM2_pgm_loop_hub_g_node::constrains_offset()` (0x8385b0) of the hub `hub`: the byte +394 of its loop node
    /// (the third flag of slot 18 of the interface). O(1).
    #[must_use]
    pub fn hub_constrains_offset(&self, hub: Id<GNode>) -> bool {
        self.pgm.nodes[self.hub_data(hub).loop_node].flag_394
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_trimmed_current_value_from_pgm(k)` (0x8383a0), and the same call inside
    /// 0x8382a0 and 0x8393d0: slot 96 of the profile manager with the application pointer of the loop node (+312) and
    /// the component `k`. The original sets the byte +552 of the hub around the call, and no path of the port reads
    /// it. O(1) in the port.
    ///
    /// # Panics
    ///
    /// With no profile manager (the original reads a null pointer).
    pub(crate) fn trimmed_loop_value(&self, hub: Id<GNode>, k: i32) -> f64 {
        let app = self.pgm.nodes[self.hub_data(hub).loop_node].app;
        match self.pgm.manager() {
            Some(manager) => manager.trimmed_loop_value(app, k),
            None => not_ported(
                "calculate_trimmed_current_value_from_pgm with no profile manager (the original reads a null pointer)",
                0x83_83a0,
            ),
        }
    }

    /// Slot 370 of the hub `hub` (`is_centroid`: 0x841350 gives 0, and 0x841380 of a `DCM2_pgm_centroid_hub_g_node`
    /// gives 1). O(1).
    #[must_use]
    pub(crate) fn hub_is_centroid(&self, hub: Id<GNode>) -> bool {
        self.hub_data(hub).centroid
    }

    /// The loop rows of `process_for_resolve` (0xac7e40, `compute` is `false`) and of `process_for_compute`
    /// (0xac8e20, `compute` is `true`): one `DCM2_pgm_loop_dimension_row` (0x6ddd20) for each member hub (slot 147,
    /// `cast_pgm_loop_hub_g_node`, is not null), from the record 0. The row gets the next row numbers from m, and m
    /// increases by the count of its rows. O(n·e) in the members and the rim g nodes.
    ///
    /// The original first tests the count of the loop hubs of the global data (+120). A member hub counts in it, thus
    /// the test changes nothing.
    ///
    /// # Panics
    ///
    /// For a centroid hub (slot 148, `cast_pgm_centroid_hub_g_node`, the spoke test of `process_for_compute` and the
    /// two rows), for a subdiagram with no v record or with no size, and for the stops of
    /// [`Self::identical_geometries_cache`].
    pub(crate) fn make_loop_rows(&mut self, s: &mut Subdiagram, compute: bool) {
        let _ = compute;
        let hubs: Vec<Id<GNode>> =
            s.g.iter()
                .map(|r| r.node)
                .filter(|&g| self.geometry(g).kind == GeometryKind::PGM_LOOP_HUB_NODE)
                .collect();
        for hub in hubs {
            if self.hub_data(hub).centroid {
                not_ported(
                    "the DCM2_pgm_loop_dimension_row of a centroid hub (the spoke test of process_for_compute, \
                     mark_occ_row 0x6d9530, and the two rows)",
                    0x6d_dd20,
                );
            }
            let node =
                s.v.first()
                    .unwrap_or_else(|| {
                        not_ported(
                            "a DCM2_pgm_loop_dimension_row in a subdiagram with no v record",
                            0x6d_dd20,
                        )
                    })
                    .node;
            let size = s
                .size
                .unwrap_or_else(|| not_ported("a DCM2_pgm_loop_dimension_row before estimate_size", 0x6d_dd20))
                .size;
            let angle_step = 10.0 * self.globals.resolutions.angular;
            let lr = LoopRow {
                hub,
                step: size * angle_step,
                angle_step,
                identicals: self.identical_geometries_cache(s, hub),
            };
            let mut row = MatrixRow::without_record(usize::MAX, node, 1, s.m);
            row.loop_row = Some(Box::new(lr));
            s.m += row.n_active_rows();
            s.rows.push(row);
        }
    }

    /// `DCM2_identical_geometries_cache::initialise_identicals_vectors()` (0x6dd730) and `initialise_hash_table()`
    /// (0x6ddac0) for the hub `hub`. O(n²) in the unique rim g nodes.
    ///
    /// The unique rim g nodes (`stack_unique_rim_gnodes`, 0x836160) are read from the top of the stack. Each node with
    /// no flag gets the flag and starts a new group. If the node has a record (+296), each later node with no flag
    /// and with a record joins the group (and gets the flag) if its identity class (+144) is more than 0 and is the
    /// class of the first node, and its record has the same count of components (+48) and the same owner
    /// (`ng_comp`, +24) for each component.
    fn identical_geometries_cache(&self, s: &Subdiagram, hub: Id<GNode>) -> Vec<Vec<Id<GNode>>> {
        let nodes: Vec<Id<GNode>> = self.unique_rim_gnodes(hub).into_iter().rev().collect();
        let record = |g: Id<GNode>| Self::numeric_record(s, g);
        let mut flagged = vec![false; nodes.len()];
        let mut groups = Vec::new();
        for i in 0..nodes.len() {
            if flagged[i] {
                continue;
            }
            flagged[i] = true;
            let g = nodes[i];
            let mut group = vec![g];
            if let Some(first) = record(g) {
                let class = self.g_nodes[g].identity_class;
                for k in i + 1..nodes.len() {
                    let other = nodes[k];
                    let Some(r) = record(other) else {
                        continue;
                    };
                    let same = !flagged[k]
                        && self.g_nodes[other].identity_class > 0
                        && self.g_nodes[other].identity_class == class
                        && r.owners.len() == first.owners.len()
                        && r.owners == first.owners;
                    if same {
                        flagged[k] = true;
                        group.push(other);
                    }
                }
            }
            groups.push(group);
        }
        groups
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_current_value_with_dependee_solve(k)` (0x8381c0) of the hub `hub`, or
    /// `calculate_current_value_with_dependee_solve_and_trim(k)` (0x8382a0) for a loop that constrains an offset
    /// (`constrains_offset`, 0x8385b0): the present value of the component `k` of the loop. O(e + n·b) in the edges
    /// and the copies of the solver.
    ///
    /// With a dependee solver (+368), `compute_dependees` moves its copies first, and `reset(true)` follows. The
    /// original does not compute the solver if the field +2864 of the partition is not null or if the byte +373 of
    /// the manager globals is set. `compute_dependees` sets +2864, and `reset`, `isotropic_compute`, and the other
    /// computes of a hub clear it again before they return. The byte +373 is set only in
    /// `place_geometries_in_initial_positions` (0x821b80) and `place_geometries_in_previous_positions` (0x821f50),
    /// around their regenerates. Thus the two are clear in a solve. The value of an offset loop is the answer of slot
    /// 96 of the profile manager ([`Self::trimmed_loop_value`]). Else it is the slot 368 of the hub
    /// (`calculate_current_value(2, k, null)`): the sum over the external edges (+568). An area writes the average
    /// position of the rim into +536.
    ///
    /// # Panics
    ///
    /// For the stops of the dependee solver.
    fn loop_current_value(&mut self, hub: Id<GNode>, k: i32) -> f64 {
        let solver = self.g_nodes[hub].dependee_solver;
        if let Some(id) = solver {
            let _ = self.compute_dependees(id);
        }
        let value = if self.hub_constrains_offset(hub) {
            self.trimmed_loop_value(hub, k)
        } else {
            let (value, average) = self.current_value_of_edges(hub, true);
            if let Some(average) = average {
                self.hub_data_mut(hub).average = average;
            }
            value
        };
        if let Some(id) = solver {
            self.ds_reset(id);
        }
        value
    }

    /// The regenerate of the regenerated parametric internal curves at the start of `write_residual_at_component`
    /// (0x71e600). O(e).
    ///
    /// # Panics
    ///
    /// For a regenerated parametric internal curve (`regenerate_during_compute(true, false)`).
    fn loop_residual_regenerate(&self, hub: Id<GNode>) {
        let curves: Vec<Id<GNode>> = self
            .hub_data(hub)
            .internal_edges
            .iter()
            .filter_map(|e| e.curve)
            .collect();
        if curves.iter().any(|&c| self.a_regenerated_parametric(c, false)) {
            not_ported(
                "regenerate_during_compute of a regenerated parametric curve in \
                 DCM2_pgm_loop_dimension_row::write_residual_at_component",
                0x71_e600,
            );
        }
    }

    /// The residual of `write_residual_at_component` (0x71e600) with the present value `value` of the loop. O(1).
    fn loop_residual(&self, s: &Subdiagram, hub: Id<GNode>, value: f64) -> f64 {
        let r = value - self.loop_target(hub);
        if self.hub_is_area(hub) {
            r / subdiagram_size(s)
        } else {
            r
        }
    }

    /// [`Self::loop_write_residual`] in the residuals of a subdiagram (`DCM2_subdiagram::residuals`, 0x75e3e0), with
    /// the compute of the dependee solver of the hub. O(e + n·b) for each component.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::loop_write_residual`] and of the dependee solver.
    pub fn loop_write_residual_with_solver(&mut self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let hub = row.loop_row.as_deref().expect("a loop row has its fields").hub;
        for (k, &number) in (0_i32..).zip(&row.numbers) {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            self.loop_residual_regenerate(hub);
            let value = self.loop_current_value(hub, k);
            r[number] = self.loop_residual(s, hub, value);
        }
    }

    /// `DCM2_pgm_loop_dimension_row::write_residual(r)` (slot 304, 0x71e720) with `write_residual_at_component`
    /// (0x71e600): for each row number of 0 or more, `r[number] = v − t`, with v the present value of the loop
    /// (`calculate_current_value_with_dependee_solve(k)`, the slot 368 of the hub with the external edges) and t
    /// the value of the loop (`dimension_value_for_pgm`, 0x8383d0). An area divides the residual by the size S of
    /// the subdiagram (+240). O(e) for each component.
    ///
    /// The residuals of a subdiagram compute the dependee solver of the hub with
    /// [`Self::loop_write_residual_with_solver`]. This function is for the other callers of slot 304, which do not
    /// change the system.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric internal curve (`regenerate_during_compute`), and for a hub
    /// with a dependee solver.
    pub fn loop_write_residual(&self, s: &Subdiagram, row: &MatrixRow, r: &mut [f64]) {
        let hub = row.loop_row.as_deref().expect("a loop row has its fields").hub;
        for (k, &number) in (0_i32..).zip(&row.numbers) {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            self.loop_residual_regenerate(hub);
            if self.g_nodes[hub].dependee_solver.is_some() {
                not_ported(
                    "the residual of a DCM2_pgm_loop_dimension_row with the dependee solver of its hub outside \
                     DCM2_subdiagram::residuals",
                    0x71_e600,
                );
            }
            let value = if self.hub_constrains_offset(hub) {
                self.trimmed_loop_value(hub, k)
            } else {
                self.current_value_of_edges(hub, true).0
            };
            r[number] = self.loop_residual(s, hub, value);
        }
    }

    /// `DCM2_pgm_loop_dimension_row::solved(r, tol1, tol2)` (slot 384, 0x6d4830): a length gives `tol1 > |r[n]|`
    /// with the first row number n, an area `tol1·S > |r[n]|` with the size S of the subdiagram (+240). O(1).
    ///
    /// # Panics
    ///
    /// For a centroid (the two rows): the row of a centroid hub stops at its constructor.
    #[must_use]
    pub fn loop_row_solved(&self, s: &Subdiagram, row: &MatrixRow, r: &[f64], tol1: f64) -> bool {
        let lr = row.loop_row.as_deref().expect("a loop row has its fields");
        let first = usize::try_from(row.numbers[0]).expect("a solved loop row has its first row number");
        if self.hub_is_length(lr.hub) {
            return tol1 > r[first].abs();
        }
        if self.hub_is_area(lr.hub) {
            return tol1 * subdiagram_size(s) > r[first].abs();
        }
        not_ported("DCM2_pgm_loop_dimension_row::solved of a centroid", 0x6d_4830)
    }

    /// `DCM2_pgm_loop_dimension_row::write_derivative(J, limits)` (slot 280, 0x718620) with
    /// `write_derivative_at_component` (0x7171d0) for each row number of 0 or more. O(e·n·e) for each component: a
    /// numerical derivative of each free rim component, with a value of the loop for each.
    ///
    /// 1. A hub with an active variable (`get_active_variable`, 0x83a120) writes the derivative −1 (−1/S for an
    ///    area) of the variable first. The port has no variable of a loop: refer to the panics.
    /// 2. v = the present value of the loop (`calculate_current_value_with_dependee_solve`, the external edges).
    /// 3. A centroid point (slot 371, `get_centroid_point`) comes first. The row of a centroid stops at its
    ///    constructor.
    /// 4. For each internal edge from the first: the start point, the curve, and the end point, each one time
    ///    (the flag of a written node and of its identical nodes). The end point is not written if it is the start
    ///    point of the next edge. The set of a rim g node in a set (`my_set(false)`) goes onto the stack of the sets
    ///    if it has no flag of its own, and the node gets no derivative of its own. A regenerated parametric curve or
    ///    a point of an adjoining regenerated parametric (`find_adjoining_dependent_parametrics`, 0x708bd0) takes a
    ///    different path: refer to the panics. Each other node gets `write_derivative(position, ...)` (0x716980): a
    ///    numerical derivative, or the derivative of a point on one or two lines.
    /// 5. Each set of the stack, from the top: `write_derivative_for_rim_set` (0x716ca0), the numerical derivative of
    ///    each free component of the set with the store and the place of the positions of the set and its members.
    ///
    /// # Panics
    ///
    /// For an active variable, a regenerated parametric (`stack_all_dependees` and `write_derivative_numerical` with
    /// the regenerate), the stops of the entries of the members of a rim set, and for the stops of the value of the
    /// loop.
    pub fn loop_write_derivative(&mut self, s: &Subdiagram, row: &MatrixRow, j: &mut Matrix, limits: &mut [f64]) {
        let lr = row.loop_row.as_deref().expect("a loop row has its fields");
        let hub = lr.hub;
        let first = usize::try_from(row.numbers[0]).unwrap_or(usize::MAX);
        for (component, &number) in (0_i32..).zip(&row.numbers) {
            let Ok(number) = usize::try_from(number) else {
                continue;
            };
            let _ = self.loop_target(hub);
            let value = self.loop_current_value(hub, component);
            let mut x = LoopDerivative {
                lr,
                value,
                number,
                component,
                first,
                fresh: true,
                j: &mut *j,
                limits: &mut *limits,
            };
            let edges = self.hub_data(hub).internal_edges.clone();
            let external = self.hub_data(hub).external_edges.clone();
            let mut done: Vec<Id<GNode>> = Vec::new();
            let mut sets: Vec<Id<GNode>> = Vec::new();
            for (i, e) in edges.iter().enumerate() {
                if let Some(start) = e.start
                    && !done.contains(&start)
                {
                    if let Some(set) = self.my_set(start) {
                        if !sets.contains(&set) {
                            sets.push(set);
                        }
                    } else {
                        let prev = self.hub_edge_prev(hub, i).map(|k| edges[k]);
                        self.loop_rim_stops(e, prev.as_ref());
                        let moved = external[i].start;
                        self.loop_write_position_derivative(s, &mut x, start, moved, Some((i, true)));
                    }
                    done.extend(lr.identicals_of(start));
                }
                let curve = e
                    .curve
                    .unwrap_or_else(|| not_ported("an internal edge with no curve", 0x71_71d0));
                if let Some(set) = self.my_set(curve) {
                    // The flag of the curve follows only the first push of its set (`LABEL_21`).
                    if !sets.contains(&set) {
                        sets.push(set);
                        done.extend(lr.identicals_of(curve));
                    }
                } else if !done.contains(&curve) {
                    if self.a_regenerated_parametric(curve, false) {
                        not_ported(
                            "the derivative of a regenerated parametric rim curve (stack_all_dependees and \
                             write_derivative_numerical) in write_derivative_at_component",
                            0x71_71d0,
                        );
                    }
                    let moved = external[i].curve;
                    self.loop_write_position_derivative(s, &mut x, curve, moved, None);
                    done.extend(lr.identicals_of(curve));
                }
                if let Some(end) = e.end {
                    let next = self.hub_edge_next(hub, i).map(|k| edges[k]);
                    if next.is_none_or(|n| n.start != Some(end)) && !done.contains(&end) {
                        if let Some(set) = self.my_set(end) {
                            if !sets.contains(&set) {
                                sets.push(set);
                            }
                        } else {
                            self.loop_rim_stops(e, next.as_ref());
                            let moved = external[i].end;
                            self.loop_write_position_derivative(s, &mut x, end, moved, Some((i, false)));
                        }
                        done.extend(lr.identicals_of(end));
                    }
                }
            }
            for &set in sets.iter().rev() {
                self.loop_write_derivative_for_rim_set(s, &mut x, set);
            }
        }
    }

    /// `DCM2_pgm_loop_dimension_row::write_derivative_for_rim_set(set, v, ...)` (0x716ca0) of a set of the rim nodes:
    /// the numerical derivative of the free components of the set. O(k·(m + n·e)) for k components and m members.
    ///
    /// 1. A set with no record (+296) writes nothing.
    /// 2. The set entry and the entry of each member (+384, from the head of the member list) keep the current
    ///    position ([`Self::store_current_geometry_position`]). The set always has its entry (the call has no test).
    /// 3. Each free component c (`fixed_type` is 0) gets the increment h: the step of the row (+88) for c ≤ 1, the
    ///    angle step (+96) for c = 2, and 1e−5 for the others. `DCM2_g_node::canonical_modify` of the set with the
    ///    increments (h at c, 0 at the others, [`Self::canonical_modify`]), then the value v(c) of the loop
    ///    (`calculate_current_value_with_dependee_solve`), then each entry puts its geometry back
    ///    ([`Self::place_geometry_in_current_position`], the set first). The reference point of the record (+8) also
    ///    goes back: the port does not change it in `canonical_modify`.
    /// 4. The derivatives are zero (`zero_derivatives` with L and A, [`Self::set_zero_derivatives`]), and each free component gets (v(c) − v) / h, or
    ///    (v(c) − v) / (h·S) for an area with the size S of the subdiagram (+240). There is no test of a small change.
    /// 5. The flag of the caller clears, and `write_derivative_terms` writes the derivatives.
    ///
    /// An open difference (task C.1pv), measured with `gdb` in the pgm seed 3838 (the first `DCM_re_evaluate`, the
    /// loop of a rigid spline set): v = 7.3431667876376308 and v(0), v(1) have the same bits in the two libraries,
    /// but v(2) after the turn of h = 1e−10 is 7.3431667877513469 in the original and 7.343166787751356 in the port
    /// (about 10 ulp). The derivative (v(2) − v)/h of the row 7, column 5, is thus 1.1371614760946611 in the original
    /// and 1.1372502939366311 in the port. The Newton steps then converge to other last bits, and the help parameter of
    /// app#34 on the spline app#31 gets `dimension_parameter_update(0.1674935075584534)` only in the original. The
    /// references of the records (136.25, −2.5), the steps, the residuals, and the other entries of J agree. The cause
    /// is in the turn of the set (`set_canonical_modify`, 0x963640, and the transform of the members) or in the value
    /// of the loop after the turn.
    fn loop_write_derivative_for_rim_set(&mut self, s: &Subdiagram, x: &mut LoopDerivative<'_>, set: Id<GNode>) {
        let Some(r) = Self::numeric_record(s, set).cloned() else {
            return;
        };
        let lr = x.lr;
        let mut saved = vec![self.store_current_geometry_position(set, true)];
        for m in self.set_members(set) {
            if self.geometry(m).position_cache.is_some() {
                saved.push(self.store_current_geometry_position(m, false));
            }
        }
        let k = self.subdiagram_n_freedoms(s, set);
        let mut increments = [0.0; COMPONENTS];
        let mut steps = [0.0; COMPONENTS];
        let mut values = [0.0; COMPONENTS];
        for c in 0..k {
            if crate::numeric::scaling::fixed_type(&r, c) != 0 {
                continue;
            }
            let h = match c {
                0 | 1 => lr.step,
                2 => lr.angle_step,
                _ => 1e-5,
            };
            increments[c] = h;
            steps[c] = h;
            self.canonical_modify(&r, &increments);
            values[c] = self.loop_current_value(lr.hub, x.component);
            for p in &saved {
                self.place_geometry_in_current_position(p);
            }
            increments[c] = 0.0;
        }
        let mut derivatives = self.set_zero_derivatives(&r);
        let area = self.hub_is_area(lr.hub);
        for c in 0..k {
            if crate::numeric::scaling::fixed_type(&r, c) != 0 {
                continue;
            }
            let d = values[c] - x.value;
            derivatives.values[c] = if area {
                d / (steps[c] * subdiagram_size(s))
            } else {
                d / steps[c]
            };
        }
        x.fresh = false;
        self.write_derivative_terms(s, &r, x.number, &derivatives, x.j, x.limits);
    }

    /// The stops of a rim point of `write_derivative_at_component` (0x7171d0) that is not in a set: a point next to a
    /// regenerated parametric curve of its edge or of the adjoining edge (`find_adjoining_dependent_parametrics`,
    /// 0x708bd0, with `is_dependee`). O(1).
    fn loop_rim_stops(&self, edge: &Edge, adjoining: Option<&Edge>) {
        let regenerated = |c: Option<Id<GNode>>| c.is_some_and(|c| self.a_regenerated_parametric(c, false));
        if regenerated(edge.curve) || regenerated(adjoining.and_then(|a| a.curve)) {
            not_ported(
                "find_adjoining_dependent_parametrics with a regenerated parametric curve (is_dependee and \
                 write_derivative_numerical with the regenerate)",
                0x70_8bd0,
            );
        }
    }

    /// `DCM2_pgm_loop_dimension_row::write_derivative(position, internal edge, external edge, ...)` (0x716980) of the
    /// rim g node `g` of an internal edge. O(n·e).
    ///
    /// A node with no record (+296), or with no free component (`fixed_type`), writes nothing. Else the list of
    /// `determine_moved_dependee_geometries` (0x839750) of the node `moved` of the external edge
    /// ([`Self::moved_dependee_geometries`]). An offset loop or a centroid gives the numerical derivative at once.
    /// An empty list writes nothing. A point `g` that is not in the list, with one line in the list or with two lines,
    /// gets [`Self::loop_point_derivative`]. Each other node gets the numerical derivative
    /// ([`Self::loop_write_derivative_numerical`]). `position` is the edge and `true` for a start point, `false` for
    /// an end point, or `None` for a curve.
    fn loop_write_position_derivative(
        &mut self,
        s: &Subdiagram,
        x: &mut LoopDerivative<'_>,
        g: Id<GNode>,
        moved: Option<Id<GNode>>,
        position: Option<(usize, bool)>,
    ) {
        let hub = x.lr.hub;
        let Some(r) = Self::numeric_record(s, g) else {
            return;
        };
        let k = self.subdiagram_n_freedoms(s, g);
        if (0..k).all(|c| crate::numeric::scaling::fixed_type(r, c) != 0) {
            return;
        }
        let list = self.moved_dependee_geometries(hub, moved);
        if self.hub_constrains_offset(hub) || self.hub_is_centroid(hub) {
            self.loop_write_derivative_numerical(s, x, g);
            return;
        }
        if list.is_empty() {
            return;
        }
        let line = |n: Id<GNode>| self.geometry(n).kind == GeometryKind::LINE;
        if self.geometry(g).kind == GeometryKind::POINT
            && !list.contains(&g)
            && let (Some((edge, start)), Some(moved)) = (position, moved)
        {
            if list.len() == 1 && line(list[0]) {
                self.loop_point_derivative(s, x, g, moved, start, edge, false);
                return;
            }
            if list.len() == 2 && line(list[0]) && line(list[1]) {
                self.loop_point_derivative(s, x, g, moved, start, edge, true);
                return;
            }
        }
        self.loop_write_derivative_numerical(s, x, g);
    }

    /// `DCM2_pgm_loop_hub_g_node::determine_moved_dependee_geometries(g, list)` (0x839750) of the hub `hub`. O(n·b) in
    /// the nodes and the bonds of the walk.
    ///
    /// A hub with no dependee solver (+368) gives `g` alone. Else `DCM2_dependee_solver::
    /// determine_moved_dependee_geometries` (0x356860): a null `g` and a line give an empty list. Each other `g` gets
    /// a flag, and goes into the list if its bond list has an active bond (+16). Then
    /// `store_affected_gnodes_recursive` (0x350830) from the bond list of `g`: for each bond from the head whose pair
    /// (+64) is active (+52 is 0), the g node of the pair, if it has no flag, gets the flag, goes into the list, and
    /// its bond list follows at once.
    fn moved_dependee_geometries(&self, hub: Id<GNode>, g: Option<Id<GNode>>) -> Vec<Id<GNode>> {
        if self.g_nodes[hub].dependee_solver.is_none() {
            return g.into_iter().collect();
        }
        let Some(g) = g else {
            return Vec::new();
        };
        if self.geometry(g).kind == GeometryKind::LINE {
            return Vec::new();
        }
        let mut flagged = vec![g];
        let mut list = Vec::new();
        if self.g_nodes[g].bond_counts.0[0] != 0 {
            list.push(g);
        }
        self.store_affected_gnodes(g, &mut flagged, &mut list);
        list
    }

    /// `store_affected_gnodes_recursive(bonds, flag, list)` (0x350830) from the bond list of `g`. O(n·b).
    fn store_affected_gnodes(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>, list: &mut Vec<Id<GNode>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let Some(pair) = self.bonds[h].pair else {
                continue;
            };
            if self.bonds[pair].passive {
                continue;
            }
            let other = self.bonds[pair].g_node;
            if flagged.contains(&other) {
                continue;
            }
            flagged.push(other);
            list.push(other);
            self.store_affected_gnodes(other, flagged, list);
        }
    }

    /// `DCM2_pgm_loop_dimension_row::write_derivative_numerical(g, ng, geometry, null, null, k, v, ...)` (0x716080) of
    /// the rim g node `g` with the present value v of the loop. O(k·(i + e)) in the components, the identical nodes,
    /// and the edges.
    ///
    /// 1. For each free component c of the k components (`n_freedoms`): the step h is +96 for the angle component
    ///    (`angle_component`) and +88 for the others. `canonical_modify` of each identical node of `g` (from the
    ///    identical geometries cache) with h at c and 0 at the other components. The value v_c of the loop. Then
    ///    `canonical_modify` with −h, and the step at c becomes 0 again.
    /// 2. `zero_derivatives(L, A)` of the numeric geometry. For each free component: d = v_c − v. The tolerance is
    ///    10ε (manager globals +104), times max(|v|, |v_c|) if that is 1 or more. If the tolerance is not more than
    ///    |d|, the derivative is d / h (d / (h·S) for an area, with the size S of the subdiagram).
    /// 3. `write_derivative_terms` with the row number of the component. The derivatives of a set member become the
    ///    derivatives of its set there.
    ///
    /// # Panics
    ///
    /// For an offset curve (`write_derivative_numerical_for_base_curve`, 0x716690), for an identical node of the type
    /// 3 or 5 (the canonical modify of the original moves the reference point +8 of its record), and for the stops of
    /// the value of the loop.
    fn loop_write_derivative_numerical(&mut self, s: &Subdiagram, x: &mut LoopDerivative<'_>, g: Id<GNode>) {
        let (lr, value) = (x.lr, x.value);
        x.fresh = false;
        if self.geometry(g).kind.0 > 6 {
            not_ported(
                "DCM2_pgm_loop_dimension_row::write_derivative_numerical_for_base_curve of an offset curve",
                0x71_6690,
            );
        }
        let r = Self::numeric_record(s, g).expect("the node has a record").clone();
        let identicals = lr.identicals_of(g);
        let records: Vec<_> = identicals
            .iter()
            .map(|&i| {
                Self::numeric_record(s, i)
                    .expect("an identical node has a record")
                    .clone()
            })
            .collect();
        if records
            .iter()
            .any(|record| matches!(self.geometry(record.node).kind.0, 3 | 5))
        {
            not_ported(
                "the canonical modify of an ellipse or a spline in write_derivative_numerical (the reference point \
                 +8 of the record moves)",
                0x71_6080,
            );
        }
        let k = self.subdiagram_n_freedoms(s, g);
        let angle = self.subdiagram_angle_component(s, g);
        let mut increments = [0.0; COMPONENTS];
        let mut steps = [0.0; COMPONENTS];
        let mut values = [0.0; COMPONENTS];
        for c in 0..k {
            if crate::numeric::scaling::fixed_type(&r, c) != 0 {
                continue;
            }
            let h = if usize::try_from(angle).ok() == Some(c) {
                lr.angle_step
            } else {
                lr.step
            };
            increments[c] = h;
            steps[c] = h;
            for record in &records {
                self.canonical_modify(record, &increments);
            }
            values[c] = self.loop_current_value(lr.hub, x.component);
            increments[c] = -increments[c];
            for record in &records {
                self.canonical_modify(record, &increments);
            }
            increments[c] = 0.0;
        }
        let res = self.globals.resolutions;
        let mut derivatives = zero_derivatives(&self.numeric_geometry(&r), res.linear, res.angular);
        let area = self.hub_is_area(lr.hub);
        for c in 0..k {
            if crate::numeric::scaling::fixed_type(&r, c) != 0 {
                continue;
            }
            let vc = values[c];
            let largest = value.abs().max(vc.abs());
            let tolerance = if largest >= 1.0 {
                res.relative * largest
            } else {
                res.relative
            };
            if tolerance <= (vc - value).abs() {
                let d = vc - value;
                derivatives.values[c] = if area {
                    d / (steps[c] * subdiagram_size(s))
                } else {
                    d / steps[c]
                };
            }
        }
        self.write_derivative_terms(s, &r, x.number, &derivatives, x.j, x.limits);
    }

    /// `DCM2_pgm_loop_dimension_row::write_derivative_point_to_one_line` (0x715dc0) and
    /// `write_derivative_point_to_two_lines` (0x715940) of the point `g` of an internal edge, with the point `moved`
    /// of the external edge. O(n·b) for the solve of the dependees, else O(1).
    ///
    /// 1. If a numerical derivative ran since the last solve (the flag of the caller is clear),
    ///    `solve_dependees_in_dependee_solver` (0x8396a0, `compute_dependees`) and
    ///    `tidy_up_dependees_in_dependee_solver` (0x839700, `reset(true)`) of the hub, and the flag is set again.
    /// 2. P is the position of `moved` (slot 50, `value(true)`). The external edges give the other points: for one
    ///    line, A is the end point of the edge of a start point, and the start point of the edge of an end point. For
    ///    two lines, a start point has A, the start point of the edge before it, and B, the end point of its edge. An
    ///    end point has A, the start point of its edge, and B, the end point of the next edge.
    /// 3. `zero_derivatives(L, A)` of the numeric geometry of `g`.
    /// 4. A length: for each free component c of the two: (P_c − A_c)/|P − A| (1.0 if |P − A| is less than the
    ///    linear accuracy Lg of the g2 globals), plus the same term for B with two lines.
    /// 5. An area with two lines: d = B − A, negated if the rim is not anticlockwise (the byte +393 of the loop). The
    ///    component 0 gets 0.5·d.y / S, and the component 1 gets −0.5·d.x / S, with the size S of the subdiagram. An
    ///    area with one line keeps the derivatives 0.
    /// 6. `write_derivative_terms` with the first row number of the row.
    #[allow(clippy::too_many_arguments)]
    fn loop_point_derivative(
        &mut self,
        s: &Subdiagram,
        x: &mut LoopDerivative<'_>,
        g: Id<GNode>,
        moved: Id<GNode>,
        start: bool,
        edge: usize,
        two: bool,
    ) {
        const NAME: &str = "write_derivative_point_to_lines";
        let hub = x.lr.hub;
        if !x.fresh {
            if let Some(id) = self.g_nodes[hub].dependee_solver {
                let _ = self.compute_dependees(id);
                self.ds_reset(id);
            }
            x.fresh = true;
        }
        let r = Self::numeric_record(s, g).expect("the node has a record").clone();
        let view = self.bond_globals().view;
        let position = |s: &Self, p: Option<Id<GNode>>| {
            let p = p.unwrap_or_else(|| not_ported("a missing point of an external edge", 0x71_5940));
            s.bond_geometry(p).value(&view)
        };
        let p = position(self, Some(moved));
        let external = self.hub_data(hub).external_edges.clone();
        let this = &external[edge];
        let (a, b) = if two {
            if start {
                let prev = self
                    .hub_edge_prev(hub, edge)
                    .unwrap_or_else(|| not_ported(NAME, 0x71_5940));
                (position(self, external[prev].start), position(self, this.end))
            } else {
                let next = self
                    .hub_edge_next(hub, edge)
                    .unwrap_or_else(|| not_ported(NAME, 0x71_5940));
                (position(self, this.start), position(self, external[next].end))
            }
        } else if start {
            (position(self, this.end), d3u::geom::Vec2::ZERO)
        } else {
            (position(self, this.start), d3u::geom::Vec2::ZERO)
        };
        let res = self.globals.resolutions;
        let mut derivatives = zero_derivatives(&self.numeric_geometry(&r), res.linear, res.angular);
        let free = |c: usize| crate::numeric::scaling::fixed_type(&r, c) == 0;
        if self.hub_is_length(hub) {
            let lg = self.globals.linear_accuracy;
            let term = |q: d3u::geom::Vec2, length: f64, c: usize| {
                if lg <= length {
                    if c == 0 {
                        (p.x - q.x) / length
                    } else {
                        (p.y - q.y) / length
                    }
                } else {
                    1.0
                }
            };
            let la = (p - a).length();
            let lb = if two { (p - b).length() } else { 0.0 };
            for c in 0..2 {
                if !free(c) {
                    continue;
                }
                derivatives.values[c] = if two {
                    term(a, la, c) + term(b, lb, c)
                } else {
                    term(a, la, c)
                };
            }
        } else if two {
            let mut d = b - a;
            if !self.pgm.nodes[self.hub_data(hub).loop_node].flag_393 {
                d = -d;
            }
            let size = subdiagram_size(s);
            if free(0) {
                derivatives.values[0] = 0.5 * d.y / size;
            }
            if free(1) {
                derivatives.values[1] = -0.5 * d.x / size;
            }
        }
        self.write_derivative_terms(s, &r, x.first, &derivatives, x.j, x.limits);
    }
}

/// The state of `write_derivative_at_component` (0x7171d0) for one component of a loop row.
struct LoopDerivative<'a> {
    /// The fields of the row
    lr: &'a LoopRow,
    /// The present value of the loop (the start of the function)
    value: f64,
    /// The row number of the component
    number: usize,
    /// The component (the argument of `write_derivative_at_component`)
    component: i32,
    /// The first row number of the row (+56)
    first: usize,
    /// The flag of the caller (`v131`): 1 at the start, 0 after a numerical derivative, and 1 again after the solve
    /// of the dependees of a point derivative
    fresh: bool,
    /// The matrix J
    j: &'a mut Matrix,
    /// The step limits of the columns
    limits: &'a mut [f64],
}

/// The size S of the subdiagram (+240). O(1).
///
/// # Panics
///
/// Before the first `estimate_size`.
fn subdiagram_size(s: &Subdiagram) -> f64 {
    s.size.expect("a subdiagram with a loop row has its size").size
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pgm::hub::tests::loop_system;
    use crate::system::nodes::VNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The loop row of the hub of the loop `h` in `s`, with one row number 0 and the first spoke as its v node.
    fn row_of(s: &System<TestApp>, h: Id<super::super::loops::HighLevelD>) -> (Id<GNode>, MatrixRow) {
        let hub = s.pgm.nodes[h].hub.expect("the loop has its hub");
        let spokes = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].system_dimensions);
        let mut row = MatrixRow::without_record(usize::MAX, VNode::D(spokes[0]), 1, 0);
        row.loop_row = Some(Box::new(LoopRow {
            hub,
            step: 1.0e-3,
            angle_step: 1.0e-5,
            identicals: Vec::new(),
        }));
        (hub, row)
    }

    #[test]
    fn the_residual_of_a_circle_is_its_length_minus_the_value() {
        let (mut s, _, h) = loop_system(&[Shape::Circle([0.0, 0.0], 2.0)], &[], (None, 0, None));
        s.process_pgm_loop_dimensions();
        let (hub, row) = row_of(&s, h);
        s.store_hub_gnode_data(hub);
        let sub = Subdiagram::new(hub, false);
        // A circle with no start point is the full circle: 2π·r, and the value of the loop is 10.
        let expected = 2.0 * std::f64::consts::TAU - 10.0;
        let mut r = [0.0];
        s.loop_write_residual(&sub, &row, &mut r);
        assert_eq!(r[0].to_bits(), expected.to_bits());
        let mut r = [0.0];
        s.loop_write_residual_with_solver(&sub, &row, &mut r);
        assert_eq!(r[0].to_bits(), expected.to_bits());
        // A length is solved with tol1 > |r|.
        assert!(s.loop_row_solved(&sub, &row, &r, 3.0));
        assert!(!s.loop_row_solved(&sub, &row, &r, 1.0e-9));
        assert!(!s.hub_constrains_offset(hub) && !s.hub_is_centroid(hub));
    }

    #[test]
    fn the_residual_of_a_line_computes_the_dependee_solver_first() {
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([3.0, 0.0]),
        ];
        let (mut s, g, h) = loop_system(&shapes, &[(0, 1), (1, 2)], (Some(0), 1, Some(2)));
        s.process_pgm_loop_dimensions();
        let (hub, row) = row_of(&s, h);
        assert!(s.g_nodes[hub].dependee_solver.is_some());
        s.store_hub_gnode_data(hub);
        let sub = Subdiagram::new(hub, false);
        // The external edge has the copies of the solver, which `compute_dependees` puts onto the originals: the
        // length is 3, and the value of the loop is 10.
        let mut r = [0.0];
        s.loop_write_residual_with_solver(&sub, &row, &mut r);
        assert_eq!(r[0], -7.0);
        // With no records, the identical geometries cache has each unique rim node alone, from the top of the stack.
        let groups = s.identical_geometries_cache(&sub, hub);
        assert_eq!(groups, vec![vec![g[2]], vec![g[1]], vec![g[0]]]);
        // A line copy moves no dependee, and a hub with a solver walks the active bonds of the copy.
        let external = s.hub_data(hub).external_edges[0];
        assert!(s.moved_dependee_geometries(hub, external.curve).is_empty());
        assert!(s.moved_dependee_geometries(hub, None).is_empty());
    }
}
