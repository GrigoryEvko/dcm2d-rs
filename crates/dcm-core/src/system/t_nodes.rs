//! The t nodes (task C.1ml): the parameter of a bond on a parametric curve as a scalar g node.
//!
//! # What a t node is in the original
//!
//! Without t nodes, the parameter of a point on a parametric curve (an ellipse, a spline, a parametric curve, or a
//! conic) is a p node (`DCM2_p_node`, refer to [`super::p_node`]): an object of the bond, outside the graph. With t
//! nodes, the parameter is a g node of the type 27 (`T_NODE`) with a `DCM2_scalar_freedom` geometry (+208), which
//! holds the value t. Then the parameter takes part in the graph: the partition, the prune rules, the resolve, the
//! compute, and the numeric solve see it as one more geometry with one freedom.
//!
//! The classes (0x268 bytes or more, all with the g node base):
//!
//! - `DCM2_t_node` (vtable 0xe288f0): the t node of a bond (+528, the `DCM2_h_node` on the curve, whose +80 holds
//!   the t node). `+536` is the t star, `+544` the "value is set" byte, `+560` a counter, `+568` the start value
//!   (−1.0 from the constructor), and `+600` the bond of a `DCM2_t_d_node` on the t node.
//! - `DCM2_llt_node` (vtable 0xe29508): a long-lived t node with no bond. The g node of the curve keeps a list of its
//!   long-lived t nodes (+400, `verify_llt_on_g_list`). `DCM2_make_t_curve_length_d_node` (0xaf2340) makes two of
//!   them for a CURVE_LENGTH, and `DCM2_make_t_equal_derivative_d_node` (0xaf4fc0, 0xaf5140) for the equal
//!   derivatives.
//! - `DCM2_ic_t_node`: the t node of an interpolation condition of a spline (`DCM2_ic_node::process_t_interp_g_coi`,
//!   0x620fa0).
//! - `DCM2_t_of_p_node`: the t node of an application p node (`DCM2_g_node::process_p_nodes`, 0xb13480, and the
//!   static `make_t_node`, 0xaf6d10).
//!
//! The constructors write the g node type 27 and leave the node out of the counts. `DCM2_t_node::initialise`
//! (0xb02580) and `DCM2_t_node::activate` (0xafefb0) add one to the global data count +148 (a fixed t node, +140 not 0)
//! or +152 (a free t node). `DCM2_t_node::erase` (0xb02470) takes it away again. A t node with a bond gets a t star
//! in `activate` (`construct_t_star`, 0xafed40): one `DCM2_t_star` (a `DCM2_star_node`, vtable 0xdd81f8, with the bond
//! at +552) and three `DCM2_t_star_d_node` (a `DCM2_star_d_node` of the type `T_VALUE`, vtable 0xe2c678), one on the
//! curve (slot 377 of the t node), one on the other g node of the bond (slot 372, `other_g_node`), and one on the t
//! node. Thus the bond of the curve and the point becomes a star of three nodes, as a MIDPOINT does in
//! [`super::star`].
//!
//! A `DCM2_t_d_node` (vtable 0xe23848) is a d node with its two bonds on two t nodes, the curve at +312, and a third
//! bond on the curve at +304 (a `DCM2_hx_node` in the list +432 of the curve). The CURVE_LENGTH of a curve with t
//! nodes is a `DCM2_t_d_node` (vtable 0xe22dc0) between its two long-lived t nodes.
//!
//! # When the original uses t nodes
//!
//! `DCM2_idimension_system::use_t_nodes()` (0xaf7ca0) is true if the manager globals byte +16 is set or if the global
//! data has a t node (the counts +148 and +152). Only two writers set the byte: the backdoor `DCM2_set_use_t_nodes(ds,
//! 1)` (0x2b2ea0, `set_create_t_nodes`, 0x5a6800), and `consider_t_nodes` (0xaf7ba0) of `initialise_nodes` with option
//! 1038100 or the object +3280 and a model of `model_supported_for_foa` (0x535ae0). The second writer also sets the
//! byte +17, and `switch_off_temp_t_nodes` (0xaf7c60) of `tidy_up` clears the two bytes again.
//!
//! The byte has two kinds of readers. The first kind is the gate of the type classes,
//! `DCM2_manager_globals::use_type_classes` (0x62fa30 with its inline callers): the byte, option 1038100, or option
//! 10510 above 0 ([`System::use_type_classes`]). The second kind reads `use_t_nodes` and selects the t node path: a t
//! node in the place of a p node (`DCM2_h_node::make_fixed_parameter`, 0x85a5a0), the t node forms of `add_d`, the
//! t node rules of `prune_overconstrained`, and the t node branches of the resolve and of the numeric solve.
//!
//! # How the port fits them
//!
//! A t node is a [`super::nodes::GNode`] with the type 27, as the original has it: the same arena, the same lists,
//! and the same bonds. The data of the subclasses (+528 and after) goes into one optional field of the g node, as the
//! hub of a PGM loop dimension and the star nodes do. The t star is a star g node of [`super::star`] with its own
//! kind, and the t star d nodes and the `DCM2_t_d_node` are d nodes with an optional field of their class data. Thus
//! each walk of the port that knows the g nodes, the d nodes, and the bonds also walks the t nodes, and no second
//! graph exists.
//!
//! # What the port has
//!
//! The byte +16 has its two kinds of readers: [`System::use_t_nodes`] and [`System::use_type_classes`]. The port
//! makes no t node yet. Each function of the original that makes a t node, or that acts only on t nodes, is a named
//! stop with its name and address (`t_node_stop` and `System::stop_with_t_nodes`), at the first point where the path of the original changes. Thus
//! the readers of `use_t_nodes` whose t node branch needs an existing t node stay correct: the system has no t node.

use dcm_frustum::app::Application;

use super::{Partition, System};
use crate::model::arena::Id;

/// The task of the t nodes, for the texts of the named stops.
pub const TASK: &str = "C.1ml";

/// Stop with the name and the address of a function of the original that makes or reads t nodes, which the port does
/// not have yet.
///
/// # Panics
///
/// Always.
#[track_caller]
pub(crate) fn t_node_stop(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) with t nodes has no port (task {TASK})")
}

impl<F: Application> System<F> {
    /// The manager globals byte +16 (`set_create_t_nodes`, 0x5a6800): the backdoor `DCM2_set_use_t_nodes(ds, 1)`
    /// sets it. O(1).
    #[must_use]
    pub const fn create_t_nodes(&self) -> bool {
        self.globals.backdoor.create_t_nodes
    }

    /// `DCM2_idimension_system::use_t_nodes()` (0xaf7ca0) of the partition `p`: the manager globals byte +16, or a sum
    /// of the two t node counts of the global data (+148 and +152) that is more than 0. O(1).
    #[must_use]
    pub fn use_t_nodes(&self, p: Id<Partition>) -> bool {
        self.create_t_nodes() || self.partitions[p].global_data.t_nodes > 0
    }

    /// Stop if the partition `p` uses t nodes: the t node path of the function `what` (at `address`) has no port.
    ///
    /// # Panics
    ///
    /// If [`Self::use_t_nodes`] is true for `p`.
    #[track_caller]
    pub(crate) fn stop_with_t_nodes(&self, p: Id<Partition>, what: &str, address: u32) {
        if self.use_t_nodes(p) {
            t_node_stop(what, address);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// The system with the point 1 in one partition, and the id of that partition.
    fn system_with_partition() -> (System<TestApp>, Id<Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let p = s.partition_of(g);
        (s, p)
    }

    #[test]
    fn the_byte_or_a_t_node_count_gives_use_t_nodes() {
        let (mut s, p) = system_with_partition();
        assert!(!s.use_t_nodes(p));
        s.globals.backdoor.create_t_nodes = true;
        assert!(s.use_t_nodes(p));
        s.globals.backdoor.create_t_nodes = false;
        s.partitions[p].global_data.t_nodes = 1;
        assert!(s.use_t_nodes(p));
    }

    #[test]
    fn the_stop_names_the_function_and_the_address() {
        let (mut s, p) = system_with_partition();
        s.stop_with_t_nodes(p, "nothing", 0x1);
        s.globals.backdoor.create_t_nodes = true;
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.stop_with_t_nodes(p, "DCM2_example", 0xabc);
        }))
        .expect_err("a stop");
        let text = stop.downcast_ref::<String>().expect("a text");
        assert_eq!(text, "DCM2_example (0xabc) with t nodes has no port (task C.1ml)");
    }
}
