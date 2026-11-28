//! The analysis of `DCM2_prune_constrained_to_fixed(unknown_list, D, system_dimension_list, a4)` (0x4fc030, decompiled
//! line 2026 of `prune_overconstrained`): the object `DCM2_constrained_to_fixed` (constructor 0x4ef610, destructor
//! 0x4d3c00). The caller does not read the result of the rule.
//!
//! With a fixed g node (the global data +0 is not 0), the rule makes the object on the unknown list, calls
//! `prune_redundant_constraints(null)` (0x4fa190), and deletes the object. The object finds the free geometries that
//! the fixed geometries define through their constraints, and it moves each such geometry to its defined position:
//!
//! 1. The constructor writes 0 into the integer +48 of each d node of the dimension list (+104) and of the system
//!    dimension list (+144). Then `solve_equivalences(unknown_list, false)` (0x4ef4e0) propagates the components
//!    of the fixed nodes through the equivalence bonds (the submodule `equivalences`).
//! 2. `prune_redundant_constraints` analyses the free nodes, from the fixed nodes outward.
//! 3. The destructor calls `reset_geometries` (0x4d3950): the integer +48 of each g node of the unknown list becomes
//!    0, each free geometry goes back to its position (`DCM2_g_node::reset_transform`, 0x5917c0), and each d node of
//!    the dimension list with an integer +48 that is not 0 calls slot 17 of its dimension data
//!    (`reset_help_points(false, false)`, 0x37fe20). For a d node with a help object, that call reads the help
//!    point (`update_hp_cache`, 0x386960), thus the callback `dimension_point` of the application.
//!
//! The analysis uses the integer +48 of the nodes ([`super::nodes::GNode::number`] and
//! [`super::nodes::DNode::number`]), as the original does: on a g node it holds the fixed components (`comp`), and on
//! a d node the used marks (bit 0: `mark_single_bond_used`, 0x4d4180).
//!
//! Measured with `gdb` on the original in the 14 COMSOL models of the generator (size 30) that differed at a
//! `dimension_point` callback (the seeds 348, 454, 771, 1737, 2111, 3969, 4881, 4922, 8290, 9140, 16236, 17037,
//! 17703, and 18807): the reads come from the destructor, called at 0x4fc15e. In seed 1737 the reads are the d
//! nodes 14, 16, and 10, in the sequence of the dimension list.
//!
//! ## What the port has
//!
//! The port has the steps 1 and 3. The marks of step 1 were compared with the original (`gdb` at the return of the
//! constructor) in 2344 models: the 55 generated models that differ, the 229 recorded scenarios, the 560 CAD models and
//! 1500 COMSOL models of the generator that agree. They agree in 2335 models. The other 9 are CAD models that differ
//! before the rule. The compare used a build before three changes: `make_concentric` reads the centres in the present
//! view, and the stops of `solve_parameter_values` and `solve_pattern_centres` became narrower. In the 31 CAD models
//! and the 2 recorded scenarios that stopped in the constructor of that build, only the calls before the stop were
//! compared. Without "use best code" (the manager globals byte +19) and t nodes, the flagged node lists +80 and +1176
//! stay empty, thus the destructor regenerates no node. No measured model sets the byte (the branch at 0x4d3965).
//!
//! ## The view of the reads and the writes
//!
//! A make function writes its transform into slot S(state) (geometry slot 38), and a read in the present view
//! (`value(true)`, slot 169) applies the transform of the state. Measured with `gdb` at the entry of the rule in 114
//! generated models (the 14 seeds, 60 COMSOL and 40 CAD models that agree): each of the 428 calls of the original runs
//! in the state 1, thus each read sees slot 0, which each write changes. The port gives the same state in each of its
//! calls. It has the same calls in the 100 agreeing models, and fewer calls in 7 of the seeds, which differ before the
//! later calls. In seed 1737, `make_identical` moves the point 25 onto the fixed point 33 (slot 0 gets the
//! translation (0.00654, −0.01563)), and `DCM2_t_make_concentric` of the next walk gives the translation 0: its read
//! sees the new position. After the constructor, slot 0 of the three moved points has the same bits in the port. In
//! the state 0, `DCM2_point::value(true)` (0x5b7a20) reads the cached value with no transform, and so does the port
//! (only read, not measured: no analysis runs in the state 0).
//!
//! ## Step 2 (task K.3, open)
//!
//! The port skips step 2, as it skipped the full body before (refer to the row of 0x4fc030 in the weight table of
//! `prune_rules`). Thus each d node that step 2 marks does not read its help point in the port, and the prune of step
//! 2 does not occur: these are the open differences of task K.3.
//!
//! The measured paths, with `callgrind` (the instructions of the library in the calls of 0x4fc030) on 3051 runs of the
//! original: the 14 seeds, 2579 generated models that agree (all 579 of the profile `cad`, and the first 2000 of the
//! profile `comsol`, the seeds 0 thru 4723), and the 229 recorded scenarios (458 runs, with the query runs). Step 2
//! executes 4911 instructions of 47 functions of `DCM2_constrained_to_fixed` and `DCM2_concentric_set_pruner` that have
//! no port: 3337 in the seeds, 3284 in the agreeing models, and 4622 in the recorded scenarios. This union is a lower
//! bound: it does not have the other 6491 agreeing models of the profile `comsol` and the models that stop at
//! `constrained_to_fixed_reads`. The largest are `analyse_node` (0x4f60c0, 537), `solve_simultaneous_case` (0x4f2480,
//! 372), `prune_redundant_constraints` (352), `analyse_coincident` (0x4e6da0, 272), `sort_bonds_l_pp` (0x4d1610, 228),
//! `stack_nodes_to_analyse` (0x4f54b0, 221), and `analyse_symmetry` (0x4ddc00, 191, not in the seeds). Their callees
//! outside the class come in addition, for example `DCM2_t_c_cp_1d`, `DCM2_t_1d_1a`, `DCM2_rigid_set_g_g_compute`,
//! `DCM2_d_node::satisfied`, the repeated constraint prunes, and the heap of `sort_bonds_in_importance`. The recorded
//! scenarios also reach the pattern and set analyses (`analyse_pattern`, `analyse_set`, `jiggle_scalable_set`).
//!
//! In the agreeing models step 2 has no effect on the callback log. Measured with `gdb` at the entry of
//! `reset_geometries` in 979 agreeing models (the 579 of the profile `cad` and 400 of the profile `comsol`): no d node
//! with a help object has a mark, and no d node is pruned. Step 2 moves geometries in 403 of these models and marks d
//! nodes with no help object in 410, but the destructor puts all of them back. With `callgrind`, no agreeing model calls
//! `DCM2_constrained_to_fixed::prune` (0x4d8be0), `prune_without_t_nodes`, or `DCM2_h_node::passify` in the rule. The
//! seeds mark a d node with a help object (all 14) and prune a COINCIDENT of two fixed geometries (12 of them, not 9140
//! and 17703): `satisfied_with_parameter_constraints` (0x4d1cf0), then `prune` and `prune_without_t_nodes` (20 prunes,
//! all in step 2). The recorded scenario `cb_autodim` prunes in its calls 6, 8, 18, and 22 of the rule. The port makes 4
//! calls, then stops at `DCM_add_autodimension_mask`.
//!
//! ## The part after the destructor
//!
//! After the destructor (0x4fc15e), the rule has a second part with no port: an analysis of each set node (the lists
//! "g_pre_resolved", "g_done", and "g_ignore", if the global data has a set or a scalable set at +104 thru +116), then
//! `fixed_occ_case_2` thru `fixed_occ_case_21` (0x4cbf40 thru 0x4f4320) on each node. With the body of 0x4fc030, it
//! executes 3082 instructions of 16 functions in the measured runs. Measured with `callgrind` (the agreeing models) and
//! `gdb` (the 14 seeds): it calls no function that changes the graph (the prunes, the d node constructors,
//! `make_constraint`, `passify`, `activate`, and `move_to_list`). The recorded set and spline scenarios call `passify`,
//! `activate`, and `move_to_list` in it in the first call of the rule (`b3_spline_point` and `cb_splines`: 2, 2, and 8;
//! the `cb_*scalable_set*` and `cb_equal_derivative_alignment*` scenarios: `move_to_list` only). The port stops before
//! its first call of the rule in these 8 scenarios (at a spline, a set, or an equal derivative). The fixed occ cases
//! also read the geometries (`DCM2_gm_distance_to_point`) and the parameter values (`DCM2_p_node::parameter_value`).
//! For a part child such a read is a callback that the port does not send (not measured).

mod analysis;
mod equivalences;

use super::nodes::{DNode, FixedState, GNode, VNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use dcm_frustum::app::Application;

/// The fixed components of a g node in the analysis (`DCM2_fixed_component`): the bits of the integer +48.
pub(crate) mod comp {
    /// All the components (the bond type `IDENTICAL`)
    pub const ALL: i32 = 1;
    /// The position of a point, or the centre of a circle or an ellipse (the bond type `CONCENTRIC`)
    pub const CENTRE: i32 = 2;
    /// The direction (the bond type `ANGLED`)
    pub const DIRECTION: i32 = 4;
    /// The radius of a circle (the bond type `RADII`)
    pub const RADIUS: i32 = 8;
    /// The major radius of an ellipse
    pub const MAJOR: i32 = 16;
    /// The minor radius of an ellipse
    pub const MINOR: i32 = 32;
}

/// The bond types of the analysis (`bond_type`): the bit of the property word +284 of a d node that carries each
/// equivalence.
pub(crate) mod bond_type {
    /// A CONCENTRIC: the centres are the same
    pub const CONCENTRIC: u32 = 1;
    /// An identity: the two geometries are the same
    pub const IDENTICAL: u32 = 2;
    /// A PARALLEL, a PERPENDICULAR, or a rigid ANGLE: the directions are related
    pub const ANGLED: u32 = 3;
    /// An EQUAL_RADIUS
    pub const RADII: u32 = 4;
    /// An EQUAL_MAJOR_RADIUS
    pub const MAJOR_RADII: u32 = 5;
    /// An EQUAL_MINOR_RADIUS
    pub const MINOR_RADII: u32 = 6;
}

/// The state of one analysis: the fields of `DCM2_constrained_to_fixed` that the port reads.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Ctf {
    /// The partition (+32)
    pub p: Id<Partition>,
    /// The unknown list (+40)
    pub unknown: Id<NodeList<GNode>>,
    /// The d lists whose integers +48 the constructor and the destructor write 0 into: the dimension list (+104),
    /// the system dimension list (+144), and the lists "d_fixed_eq" and "d_fixed_ne" of `prune_overconstrained`.
    /// The original also resets the lists of the partition array +2368 (the count +2376): measured in seed 1737,
    /// three lists on the stack of `prune_overconstrained`, all empty. Interpretation, not measured: two of them are
    /// "d_fixed_eq" and "d_fixed_ne". The third list is not identified, and the port does not reset it.
    pub d_lists: [Id<NodeList<DNode>>; 4],
}

/// The switch of step 2 (`prune_redundant_constraints`, the module `analysis`): `false` until the port of step 2
/// gives the marks of the original at the entry of `reset_geometries` in the measured models, and stops by name in
/// no agreeing model. With `false`, the solve skips step 2, as it did before the port of its first part.
const STEP_2: bool = false;

/// Stop the port at a path of the analysis that no measured scenario reaches.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of DCM2_constrained_to_fixed comes with task K.3")
}

impl<F: Application> System<F> {
    /// The analysis of `DCM2_prune_constrained_to_fixed` (0x4fc030) for the unknown list of `p`, with `between` the
    /// lists "d_fixed_eq" and "d_fixed_ne" of the prune. O(n · b) for n nodes and b bonds.
    ///
    /// # Panics
    ///
    /// For "use best code" (the manager globals byte +19, which changes `transforming` and `reset_geometries`), and for
    /// each path of the analysis that no measured scenario reaches (task K.3).
    pub(crate) fn prune_constrained_to_fixed(&mut self, p: Id<Partition>, between: [Id<NodeList<DNode>>; 2]) {
        if self.partitions[p].global_data.fixed == 0 {
            return;
        }
        if self.globals.use_best_code {
            not_ported(
                "the flagged nodes of use_best_code in DCM2_constrained_to_fixed",
                0x4d_3965,
            );
        }
        let partition = &self.partitions[p];
        let ctf = Ctf {
            p,
            unknown: partition.unknown,
            d_lists: [
                partition.dimensions,
                partition.system_dimensions,
                between[0],
                between[1],
            ],
        };
        self.ctf_construct(&ctf);
        if STEP_2 {
            self.ctf_prune_redundant_constraints(&ctf);
        }
        self.ctf_destruct(&ctf);
    }

    /// The constructor `DCM2_constrained_to_fixed(unknown_list, system, a4)` (0x4ef610) after its fields. O(n · b).
    ///
    /// `reset_int` (0x72dc50) writes 0 into the integer +48 of each d node of the dimension list (+104), of the system
    /// dimension list (+144), and of the lists of the partition array +2368. Then `solve_equivalences(list, false)`
    /// (0x4ef4e0), `solve_pattern_centres` (0x4deff0), and `mark_effectively_fixed_parametrics` (0x4e0750).
    fn ctf_construct(&mut self, ctf: &Ctf) {
        self.ctf_reset_d_lists(ctf);
        self.ctf_solve_equivalences(ctf, false);
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown);
        // `solve_pattern_centres`: only a circular pattern node (the type 17) with a closed pattern (+540 of its pattern
        // node, slot 138, is not 0) has a body. Measured in `p4_circular_pattern`: +540 is 0 (the `jz` at 0x4df09e).
        if nodes.iter().any(|&g| {
            self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN
                && self.g_nodes[g].pattern.as_ref().map_or(0, |node| node.int_540) != 0
        }) {
            not_ported("solve_pattern_centres of a circular pattern", 0x4d_f085);
        }
        // `mark_effectively_fixed_parametrics` returns at once with no parametric curve (the global data +20).
        if self.partitions[ctf.p].global_data.parametrics != 0 {
            not_ported("mark_effectively_fixed_parametrics", 0x4e_07a8);
        }
    }

    /// The destructor `~DCM2_constrained_to_fixed` (0x4d3c00) without "use best code": `reset_geometries` (0x4d3950),
    /// then `reset_int(0)` on the d lists. The flagged nodes (+80) are empty. O(n + d).
    ///
    /// `reset_geometries` walks the unknown list from the head. The integer +48 of each g node and of each r node of
    /// its radius bonds becomes 0. A free node (+140 is not 0) goes back to its position:
    /// `DCM2_g_node::reset_transform` (0x5917c0). The original does not reach the set members (the type bits
    /// 0x4000380). Then the d nodes of the dimension list, from the head: each node with an integer +48 that is not 0
    /// calls slot 17 of its dimension data (`reset_help_points(false, false)`, 0x37fe20) on its two ends, and its
    /// integer becomes 0.
    fn ctf_destruct(&mut self, ctf: &Ctf) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown) {
            self.g_nodes[g].number = 0;
            if let Some(list) = self.g_nodes[g].radius_bonds {
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                    let r = self.radius_bonds[h].r_node;
                    self.r_nodes[r].number = 0;
                }
            }
            if self.g_nodes[g].fixed != FixedState::FIXED {
                self.reset_transform(g, false);
            }
            if self.geometry(g).type_bit & 0x400_0380 != 0 {
                not_ported("reset_geometries of a set node", 0x4d_3a32);
            }
        }
        let [dimensions, system, ..] = ctf.d_lists;
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            self.d_nodes[d].number = 0;
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            if self.d_nodes[d].number != 0 {
                for end in 0..2 {
                    self.reset_end_help_points(VNode::D(d), end, false, false);
                }
                self.d_nodes[d].number = 0;
            }
        }
        self.ctf_reset_d_lists(ctf);
    }

    /// `reset_int` (0x72dc50) of the d lists of the analysis ([`Ctf::d_lists`]): the integer +48 of each node becomes
    /// 0. O(d).
    fn ctf_reset_d_lists(&mut self, ctf: &Ctf) {
        for list in ctf.d_lists {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.d_nodes[d].number = 0;
            }
        }
    }

    /// `DCM2_constrained_to_fixed::mark_single_bond_used(v, null)` (0x4d4180) for a d node: bit 0 of its integer
    /// +48. The object has no occ stacks (+48 is null). O(1).
    pub(super) fn ctf_mark_used(&mut self, d: Id<DNode>) {
        self.d_nodes[d].number |= 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The fixed point 1 at (1, 2), the free point 2 at (5, −3), and their COINCIDENT 10, after `partition()`: the
    /// partition with the two points, the two g nodes, and the d node. The COINCIDENT gets the identity flag (bit 0 of
    /// +296) and the property bits of the bond types 1 and 2, as for the COINCIDENT of two points in a prune (the d
    /// nodes 28, 32, and 34 of the generated model of seed 1737). The apply state is 1, as in each analysis that `gdb`
    /// measured (428 calls in 114 generated models of the two profiles, the original and the port).
    pub(super) fn coincident_points() -> (System<TestApp>, Ctf, [Id<GNode>; 2], Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        app.shapes.insert(2, Shape::Point([5.0, -3.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let a = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let b = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), a, b).expect("a coincident");
        s.fix(a);
        s.partition();
        let p = s
            .partition_list
            .iter()
            .copied()
            .find(|&p| nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown).contains(&b))
            .expect("a partition with the free point");
        s.d_nodes[d].flags |= 1;
        s.d_nodes[d].properties |= (1 << bond_type::CONCENTRIC) | (1 << bond_type::IDENTICAL);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let partition = &s.partitions[p];
        let ctf = Ctf {
            p,
            unknown: partition.unknown,
            d_lists: [
                partition.dimensions,
                partition.system_dimensions,
                partition.dimensions,
                partition.dimensions,
            ],
        };
        (s, ctf, [a, b], d)
    }

    /// The transform slot of the apply-transforms state of the system of the geometry of `g`.
    fn slot(s: &System<TestApp>, g: Id<GNode>) -> crate::model::transform::Transform2d {
        s.geometry(g).slots.slots[s.globals.apply_state.slot()]
    }

    /// The position of the geometry of `g` in the present view (slot 169, `value(true)`).
    fn position(s: &System<TestApp>, g: Id<GNode>) -> d3u::geom::Vec2 {
        s.bond_geometry(g).value(&s.bond_globals().view)
    }

    #[test]
    fn the_constructor_moves_the_identical_free_point_and_marks_the_coincident() {
        let (mut s, ctf, [a, b], d) = coincident_points();
        s.ctf_construct(&ctf);
        assert_eq!(s.g_nodes[a].number, comp::ALL | comp::CENTRE);
        assert_eq!(s.g_nodes[b].number, comp::ALL | comp::CENTRE);
        assert_eq!(s.d_nodes[d].number, 1, "mark_single_bond_used");
        // Measured in seed 1737 (the point 25 on the fixed point 33): `make_identical` writes the move into slot 0,
        // and the read of `make_concentric` after it sees the new position, thus its translation is 0.
        assert_eq!(slot(&s, b).translation(), d3u::geom::Vec2::new(-4.0, 5.0));
        assert_eq!(position(&s, b), d3u::geom::Vec2::new(1.0, 2.0));
        assert_eq!(
            slot(&s, a),
            crate::model::transform::Transform2d::IDENTITY,
            "the fixed point does not move"
        );
    }

    #[test]
    fn the_state_0_reads_the_cached_value_with_no_transform() {
        // `DCM2_point::value(true)` (0x5b7a20) applies the transform only if the state (g2 globals +0) is not 0.
        // Thus in the state 0 the second walk reads the position before the move, and moves the point a second
        // time. No measured analysis runs in the state 0.
        let (mut s, ctf, [_, b], _) = coincident_points();
        s.globals.apply_state = crate::model::view::ApplyState(0);
        s.ctf_construct(&ctf);
        assert_eq!(slot(&s, b).translation(), d3u::geom::Vec2::new(-8.0, 10.0));
        assert_eq!(position(&s, b), d3u::geom::Vec2::new(5.0, -3.0));
    }

    #[test]
    fn the_destructor_writes_0_and_moves_the_free_point_back() {
        let (mut s, ctf, [a, b], d) = coincident_points();
        let before = slot(&s, b);
        s.ctf_construct(&ctf);
        s.ctf_destruct(&ctf);
        assert_eq!(
            (s.g_nodes[a].number, s.g_nodes[b].number, s.d_nodes[d].number),
            (0, 0, 0)
        );
        assert_eq!(slot(&s, b), before);
        assert!(
            !s.app.take_log().iter().any(|e| e.starts_with("dimension_point")),
            "a COINCIDENT of two points has no help point"
        );
    }
}
