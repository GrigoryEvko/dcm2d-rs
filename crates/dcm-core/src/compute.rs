//! The compute stage: the execution of the plan that the resolve stage makes.
//!
//! The plan is an ordered list of nodes. `DCM2_idimension_system::do_the_compute` (0x64aff0) walks
//! the resolved list from its start to its end. Before each node, it does a check for a user abort.
//! If a node fails, the walk continues, but the partition records that the compute is not complete.
//!
//! Each node of the plan is a `DCM2_g_node`. The original computes it with the virtual function
//! `DCM2_g_node::compute(DCM2_compute_args*)`, slot 185 of the vtable. These 36 classes override it.
//! The groups are an interpretation from the class names.
//!
//! - Rigid sets: `DCM2_g_node` (0x8fdd60), `DCM2_resolved_set` (0x913370), `DCM2_set_g_node` (0x963ca0),
//!   `DCM2_spline_resolved_set` (0x9c6220), `DCM2_equal_t_resolved_set` (0xb0fe50),
//!   `DCM2_ladder_resolved_set` (0xae5290).
//! - Stars: `DCM2_star_node` (0x9ccd40), `DCM2_patt2d_star` (0x7a5bc0), `DCM2_t_node` (0xb02fc0).
//! - Patterns and symmetry: `DCM2_pattern_node` (0x79def0), `DCM2_patt2d_g_node` (0x7a9080),
//!   `DCM2_symmetric_pair` (0xae4080), `DCM2_equally_local_pair` (0x47f340).
//! - Scalable and affine sets: `DCM2_scalable_g_node` (0x360a60), `DCM2_scalable_set_g_node` (0x737a20),
//!   `DCM2_ani_scalable_set_g_node` (0x275f70), `DCM2_affine_g_node` (0x360d00).
//! - Numeric solves: `DCM2_numerical_g_node` (0x35ed80), which calls `DCM2_subdiagram::compute`,
//!   `DCM2_part_od_sub_g_node` (0x35e0f0), `DCM2_partial_resolve_node` (0x7974f0).
//!   Refer to [`crate::numeric`].
//! - Values and scalar freedoms: `DCM2_variable_g_node` (0xb7ea90), `DCM2_scalar_value_g_node` (0x953420),
//!   `DCM2_vec_2d_value_g_node` (0xb81b00), `DCM2_radius_freedom` (0x93f820), `DCM2_arc_height` (0x2831e0),
//!   `DCM2_curve_length_solve_object` (0x2f3b80).
//! - Equal relations: `DCM2_equal_der` (0x481f30), `DCM2_equal_scalar` (0x4826d0),
//!   `DCM2_equal_para` (0x488070), `DCM2_equal_dist_chain_g_node` (0x4732d0).
//! - Other nodes: `DCM2_chain_g_node` (0x2d7810), `DCM2_instance_marker` (0x6554c0),
//!   `DCM2_split_marker_g_node` (0x9b0740), `DCM2_min_dist_ineqs` (0x6f2130),
//!   `DCM2_pgm_loop_hub_g_node` (0x840fb0), `DCM2_relative_transform_node` (0x94b8c0).
//!
//! Measured with `jq` on `dcu2d_functions.json`: the demangled names that contain
//! `::compute(DCM2_compute_args`.

/// The arguments that `DCM2_idimension_system::compute_node` (0x64adb0) gives to a node.
///
/// The original packs four bytes in `DCM2_compute_args`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ComputeArgs {
    /// Byte 0: true in the normal pass, false in the jiggled pass.
    pub normal_pass: bool,
    /// Byte 1: the result of `DCM2_g_node_util::use_transform_propagation` for the node.
    pub transform_propagation: bool,
    /// Byte 2: an incremental evaluation. It comes from the second argument of `compute_resolved`.
    pub incremental: bool,
    /// Byte 3: the node gives only a status, and writes no status and no transform. `compute_node` writes 0.
    pub status_only: bool,
}

/// A node of the plan.
pub trait PlanNode {
    /// Compute the node: `DCM2_g_node::compute(DCM2_compute_args*)`, vtable slot 185.
    /// Return `true` if the node is solved.
    fn compute(&mut self, args: &ComputeArgs) -> bool;

    /// Return `true` if a numeric solve can try again after a failed compute.
    ///
    /// `DCM2_g_node::last_chance_allowed`, vtable slot 223. Only `DCM2_resolved_set` and
    /// `DCM2_pgm_loop_hub_g_node` override it (measured with `dcu2d_classes.json`).
    fn last_chance_allowed(&self) -> bool;
}

/// The result of the compute of one node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NodeOutcome {
    /// The node computed itself.
    Computed,
    /// The node failed, but the last-chance solve found a solution.
    /// The original calls `DCM2_idimension_system::try_last_chance`, which uses `DCM2_last_chance_subdiag`.
    LastChance,
    /// The node and the last-chance solve failed.
    ///
    /// In the normal pass, the original then calls `set_uncomputed_statuses` (slot 71).
    /// In the jiggled pass, it sets the status value 8 (slot 29).
    /// In the two passes, it then calls `rigid_scalable_conic_status_correction` (slot 105).
    Failed,
}

/// Compute one node with the procedure of `DCM2_idimension_system::compute_node` (0x64adb0).
///
/// The function `last_chance` is the numeric solve that the original tries after a failure.
/// It runs only if [`PlanNode::last_chance_allowed`] is `true`.
/// The original also treats the node as failed if bit 19 of a flag word of the node is set. The meaning of that bit is not known.
pub fn compute_node<N, F>(node: &mut N, args: &ComputeArgs, last_chance: F) -> NodeOutcome
where
    N: PlanNode + ?Sized,
    F: FnOnce(&mut N) -> bool,
{
    if node.compute(args) {
        NodeOutcome::Computed
    } else if node.last_chance_allowed() && last_chance(node) {
        NodeOutcome::LastChance
    } else {
        NodeOutcome::Failed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Node {
        solves: bool,
        allows_last_chance: bool,
    }

    impl PlanNode for Node {
        fn compute(&mut self, _: &ComputeArgs) -> bool {
            self.solves
        }
        fn last_chance_allowed(&self) -> bool {
            self.allows_last_chance
        }
    }

    const ARGS: ComputeArgs = ComputeArgs {
        normal_pass: true,
        transform_propagation: false,
        incremental: false,
        status_only: false,
    };

    #[test]
    fn last_chance_runs_only_after_a_failure_and_with_permission() {
        let mut solved = Node {
            solves: true,
            allows_last_chance: true,
        };
        let out = compute_node(&mut solved, &ARGS, |_| panic!("not necessary"));
        assert_eq!(out, NodeOutcome::Computed);

        let mut refused = Node {
            solves: false,
            allows_last_chance: false,
        };
        let out = compute_node(&mut refused, &ARGS, |_| panic!("not permitted"));
        assert_eq!(out, NodeOutcome::Failed);

        let mut rescued = Node {
            solves: false,
            allows_last_chance: true,
        };
        assert_eq!(compute_node(&mut rescued, &ARGS, |_| true), NodeOutcome::LastChance);
        assert_eq!(compute_node(&mut rescued, &ARGS, |_| false), NodeOutcome::Failed);
    }
}
