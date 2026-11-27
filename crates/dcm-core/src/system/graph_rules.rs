//! The rules of `DCM2_idimension_system::prune_overconstrained` (0x644410) that change the graph in the recorded
//! COMSOL scenarios (task B.5, part z).
//!
//! The module `prune_rules` gives the measured weight of each rule and the measured paths of the rules that act. Each
//! submodule ports one rule, as far as the recorded scenarios need it. A path of a rule that no scenario takes stops
//! with a named panic.
//!
//! - `parameter_bonds`: the prune of a d node with a fixed parameter (`DCM2_d_node::prune_fixed_parameter_bonds`,
//!   0x4077d0, and `prune_without_equal_parameter`, 0x407e00).
//! - `spline_controls`: `DCM2_imply_spline_control_constraints` (0x9ab940, decompiled lines 1061 and 1801).
//! - `implied_perpendiculars`: `DCM2_prune_imply_perpendiculars_from_circles_ellipses` (0x9e3690, decompiled lines
//!   983 and 1683).

mod implied_perpendiculars;
mod parameter_bonds;
mod spline_controls;
