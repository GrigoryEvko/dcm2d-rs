//! The angle path of `DCM2_zero_diamonds::analyse_diamond` (0x378ce0, decompiled lines 607 thru 1295) for two lines
//! that are not parallel and not perpendicular (task G.7):
//!
//! - `get_angle_path` (0x362c20): the walk of `DCM2_find_path` (0x26f4a0) with the vtable of
//!   `DCM2_find_implied_angle` (0xd8c1e0) from the line `a5` to a node that is parallel or perpendicular to `a7`.
//! - `DCM2_total_rigid_angle_calculator` (0x26f510): the sum of the angles of a rigid path.
//! - `recurse_angular_pattern_bonds` (0x3758b0), `line_fixed_by_points` (0x3633d0), and
//!   `DCM2_g_node_util::angle_to_effectively_fixed` (0x60d8a0).
//!
//! The slots of the vtable 0xd8c1e0 (read from the data tables): `g_hit` and `d_hit` of `DCM2_find_path` (0x26b3b0,
//! 0x26b240), `exit_function` (slot 20, 0x26c030), `match(g)` (slot 24, 0x26b450), `match(h)` (slot 25, 0x26a120),
//! and `end_of_path_update` (slot 26, 0x26cb00). The base `r_hit` (0x269af0) gives `true` for an active radius bond.
//! The slots 7, 8, and 10 thru 17 (0x269b00 and 0x269b10) give 0, thus the walk does not go to a variable, a child, a
//! parent, the partner of slot 59, a computing object, a renormalised bond or radius, or an equal size of a hes node.
//! The slots 6, 9, 18, and 19 (0x269ae0) give 1, but the port has no set of `my_set`, no offset node (+192), and no
//! constraint frame (+344). `abort` (slot 21) and `extraordinary_propagation` (slot 2) are the base functions.
//!
//! Measured with `gdb` (a census of the calls inside `analyse_diamond`) in 14 generated COMSOL models of the 1306 that
//! stopped at `get_angle_path` (`fuzz --profile comsol --size 30`): 57 diamonds, 53 calls of `get_angle_path`, each
//! with the result 0. Then `recurse_angular_pattern_bonds` gives 0, `line_fixed_by_points` gives 0, and
//! `angle_to_effectively_fixed` gives 0 (53 times) or 1 (14 times). In 300 of the 1306 models, 18 have a call of
//! `get_angle_path` with the result 1, and `total_rigid_angle` never gives 1.

use std::collections::HashSet;
use std::f64::consts::{FRAC_PI_2, PI};

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;

use super::zero_diamond_analysis::DiamondState;
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// `DCM_ZD_DEFAULT`: the library decides
const ZD_DEFAULT: i32 = 0;
/// `DCM_ZD_LINES`: the two lines become one line
const ZD_LINES: i32 = 1;
/// The d node type 42: a bond of an angular pattern star, which `recurse_angular_pattern_bonds` reads
const PATTERN_BOND: ConstraintKind = ConstraintKind(42);
/// The bond type 3 of `DCM2_g_node::store_active_along` (bit 3 of the d node +284) in the star loop of the angle path
const ALONG_BOND_TYPE: u32 = 3;
/// The fixed state 1 (+140): `angle_to_effectively_fixed_fl` takes it as a fixed direction
const FIXED_STATE_1: i32 = 1;

/// Panic with the name and the address of a function of this module that is not ported.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task G.7")
}

/// `DCM2_total_rigid_angle_calculator` (constructor 0x26f510, 1088 bytes) of `analyse_diamond`.
#[derive(Debug)]
pub(super) struct AngleCalculator {
    /// The stack +1024 with the bonds of the path. `end_of_path_update` pushes the path from its top, thus the first
    /// bond of the path is at the top (the end of the vector).
    stack: Vec<Id<Bond>>,
    /// The start line `a5` (+1056)
    start: Id<GNode>,
    /// The other line `a7` (+1064)
    other: Id<GNode>,
    /// The node at the end of the path (+1072)
    end: Option<Id<GNode>>,
    /// The byte +1080: the walk loaded the path
    loaded: bool,
}

impl AngleCalculator {
    /// The constructor (0x26f510): an empty stack, no end, and the two lines.
    const fn new(start: Id<GNode>, other: Id<GNode>) -> Self {
        Self {
            stack: Vec::new(),
            start,
            other,
            end: None,
            loaded: false,
        }
    }
}

/// The result of the walk of the symmetry bonds along the line `a5` ([`System::symmetry_bonds_along`])
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Along {
    /// No bond gives a result: the steps continue at `LABEL_261` with `inserted` as it is
    None,
    /// `LABEL_389`: `inserted` becomes 1, and the steps continue at `LABEL_261`
    Inserted,
    /// `LABEL_461`: a path of `DCM2_find_implied_angle` to an end of a symmetry bond. The steps end with `v215` true
    /// and the type `DCM_ZD_DEFAULT`.
    Path {
        /// The byte +57 of the walk (a bond of the path has a variable), which goes into `v219`
        variable: bool,
    },
}

/// The state of one walk of `DCM2_find_path` (constructor 0x26f4a0) with the vtable of `DCM2_find_implied_angle`
/// (0xd8c1e0). Each field gives its offset in the object.
struct FindPath<'a> {
    /// The node +32: the path ends at a node that is parallel or perpendicular to it
    target: Id<GNode>,
    /// The byte +40 (`a3` of the constructor): the path ends only at `target`. The two callers give `false`.
    at_target: bool,
    /// The byte +41 (`a5` of the constructor): `g_hit` stops at a node that is dragged directly
    not_dragged: bool,
    /// The path stack +48: the bonds from the start, with the last push at the end
    stack: &'a mut Vec<Id<Bond>>,
    /// The byte +56: the walk found the end of the path
    found: bool,
    /// The byte +57: a bond of the path has a variable (d node +128)
    variable: bool,
    /// The calculator +64 of `DCM2_find_implied_angle`, or `None`
    calculator: Option<&'a mut AngleCalculator>,
    /// The g nodes with the flag of the walk (+8)
    flagged: HashSet<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_zero_diamonds::get_angle_path(a1, a2, stack, a4, calculator)` (0x362c20): the walk of
    /// `DCM2_find_path(a2, flag, false, stack, true)` with the vtable of `DCM2_find_implied_angle` and the
    /// calculator, from `a1` (`DCM2_g_node_util::all_connected(a1, data, null, true, true)`, 0x60cc00). The result is
    /// the byte +56 (the walk found the path) and the byte +57 (a bond of the path has a variable), which the original
    /// writes into `a4` only with the result `true`. O(n + b) in the nodes and the bonds of the walk.
    ///
    /// # Panics
    ///
    /// Refer to [`Self::find_path_next`].
    pub(super) fn get_angle_path(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        stack: &mut Vec<Id<Bond>>,
        calculator: Option<&mut AngleCalculator>,
    ) -> (bool, bool) {
        let mut walk = FindPath {
            target: a2,
            at_target: false,
            not_dragged: true,
            stack,
            found: false,
            variable: false,
            calculator,
            flagged: HashSet::new(),
        };
        self.find_path_next(&mut walk, a1, None);
        (walk.found, walk.variable)
    }

    /// The walk of `impose_symmetry_zero_diamond` (0xa57cd0, decompiled lines 199 thru 213): `DCM2_find_path(target,
    /// flag, false, null, false)` with the vtable of `DCM2_find_implied_angle` and no calculator, from `from`
    /// (`DCM2_g_node_util::all_connected(from, data, null, true, true)`, 0x60cc00). The result is the byte +56: the walk
    /// found a node parallel or perpendicular to `target`. O(n + b) in the nodes and the bonds of the walk.
    ///
    /// The path stack is null, thus `d_hit` and `exit_function` push and pop nothing, and the byte +41 is 0, thus
    /// `g_hit` goes through a node that is dragged directly. The stack does not change the result, thus the port walks
    /// with a stack of its own.
    ///
    /// # Panics
    ///
    /// Refer to [`Self::find_path_next`].
    pub(super) fn implied_angle_path(&self, from: Id<GNode>, target: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        let mut walk = FindPath {
            target,
            at_target: false,
            not_dragged: false,
            stack: &mut stack,
            found: false,
            variable: false,
            calculator: None,
            flagged: HashSet::new(),
        };
        self.find_path_next(&mut walk, from, None);
        walk.found
    }

    /// `DCM2_depth_first_recursive_search::next(g, arriving)` (0x26b490) of the find path walk: slot 36
    /// (`all_connected`) of `g`, which is `DCM2_g_node_data::all_connected` (0x5df9b0) for a plain node. A pattern
    /// node and a part child take the same walk: slot 36 of `DCM2_linear_pattern_node` (0xdfe518), of
    /// `DCM2_circular_pattern_node` (0xdff0e0), and of `DCM2_part_g_node` (0xdfb5d0) is `DCM2_g_node::all_connected`
    /// (0x2834a0, slot 2 of the node data +120), and no node data class of a pattern overrides it (read from the
    /// relocations and the constructors). The walk reads no geometry. The stack
    /// budget of the system (+2672) does not become negative for the graphs of the port, thus `large_all_connected`
    /// does not occur (as in the walk of the last chance). O(n + b) for the walk below the node.
    ///
    /// `all_connected` of the node:
    ///
    /// 1. A node with the flag of the walk gets `exit_function` and nothing more. Else the node gets the flag.
    /// 2. `g_hit` ([`Self::find_path_g_hit`]). With `true`, `all_con_hn` ([`Self::find_path_bonds`]). The other
    ///    steps give no next node (refer to the module documentation). `all_con_hr` calls `r_hit` for each radius
    ///    bond, but the r nodes of the port have no variable and no equal size.
    /// 3. `exit_function` (slot 20, 0x26c030): if the walk did not find the path, a node with an arriving bond pops
    ///    the top of the path stack.
    ///
    /// # Panics
    ///
    /// For a node of a class that is not a plain node (a resolved set, an equal size, a star, and the others), and
    /// for the panics of [`Self::find_path_bonds`].
    fn find_path_next(&self, w: &mut FindPath<'_>, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        let node = &self.g_nodes[g];
        let other_class = node.set.is_some()
            || node.equal_size.is_some()
            || node.subdiagram.is_some()
            || node.part_od.is_some()
            || node.variable.is_some()
            || node.public_variable.is_some()
            || node.star.is_some()
            || node.rigid_star.is_some()
            || node.symmetric_pair.is_some()
            || node.ladder_set.is_some()
            || node.chain.is_some()
            || node.original.is_some()
            || node.pattern_2d.is_some()
            || self.is_split_marker(g);
        if other_class {
            not_ported(
                "the walk of DCM2_find_implied_angle (get_angle_path) through a node that is not a plain g node",
                0x60_cc00,
            );
        }
        if w.flagged.insert(g) && self.find_path_g_hit(w, g) {
            self.find_path_bonds(w, g, arriving);
        }
        if !w.found && arriving.is_some() {
            w.stack.pop();
        }
    }

    /// `DCM2_find_path::g_hit(g)` (0x26b3b0). The result `true` lets the walk go through the bonds of `g`. O(1).
    ///
    /// 1. With the byte +41, a node that is dragged directly (`being_dragged_directly(false)`) gives `false`.
    /// 2. The end test: `g` is the target with the byte +40, else `DCM2_find_implied_angle::match(g)` (slot 24,
    ///    0x26b450): `g` is parallel or perpendicular to the target (the parallel class +148).
    /// 3. With no end, the result is `true` if the walk did not find the path. At the end, `end_of_path_update`
    ///    ([`Self::find_path_end`]), the byte +56 becomes 1, and the result is `false`.
    fn find_path_g_hit(&self, w: &mut FindPath<'_>, g: Id<GNode>) -> bool {
        if w.not_dragged && self.being_dragged_directly(g, false) {
            return false;
        }
        let end = if w.at_target {
            w.target == g
        } else {
            self.g_parallel(g, w.target) || self.perpendicular(g, w.target)
        };
        if !end {
            return !w.found;
        }
        Self::find_path_end(w, g);
        w.found = true;
        false
    }

    /// `DCM2_find_implied_angle::end_of_path_update(g)` (0x26cb00): with a calculator, its end node (+1072) becomes
    /// `g`, each bond of the path stack from its top goes onto the stack of the calculator, and the byte +1080
    /// becomes 1. O(p) in the bonds of the path.
    fn find_path_end(w: &mut FindPath<'_>, g: Id<GNode>) {
        if let Some(c) = w.calculator.as_deref_mut() {
            c.end = Some(g);
            c.stack.extend(w.stack.iter().rev().copied());
            c.loaded = true;
        }
    }

    /// `DCM2_g_node_data::all_con_hn(search, arriving)` (0x5df770) of the find path walk: each bond of the list +168
    /// from the head, except the arriving bond. O(b) in the bonds, plus the walk below each neighbour.
    ///
    /// A bond of [`Self::all_con_hn_skips`] (a d node inside a set, slot 262) is skipped. `d_hit`
    /// ([`Self::find_path_d_hit`]) decides if the walk goes to the node of the other bond, with the other bond as the
    /// arriving bond. A d node with a variable gets `v_hit` (slot 7), which gives 0.
    ///
    /// # Panics
    ///
    /// For a bond of a node to itself (`d_hit` pushes it with no pop), and an internal equal dimension (the walk goes
    /// to its equal size with the hes node as the arriving node).
    fn find_path_bonds(&self, w: &mut FindPath<'_>, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == arriving {
                continue;
            }
            let d = self.bonds[h].d_node;
            let variable = self.dimension_has_variable(d);
            let equal = self.an_internal_equal_dimension(d);
            if self.all_con_hn_skips(g, d, variable) {
                continue;
            }
            if !self.find_path_d_hit(w, h) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if other == g {
                not_ported(
                    "all_con_hn of a bond of a node to itself in the walk of get_angle_path",
                    0x5d_f770,
                );
            }
            self.find_path_next(w, other, Some(pair));
            if !variable && equal {
                not_ported(
                    "all_con_hn of an internal equal dimension (the equal size) in the walk of get_angle_path",
                    0x5d_f770,
                );
            }
        }
    }

    /// `DCM2_find_path::d_hit(h)` (0x26b240). The result `true` lets the walk go to the other node of the bond. O(1)
    /// (and O(n) in the g nodes for the variable test).
    ///
    /// The result is `false` after the find, for a passive bond (+52 is 1), for a renormalised d node (slot 82), and
    /// if `DCM2_find_implied_angle::match(h)` is `false` ([`Self::implied_angle_match`]). Else the bond goes onto the
    /// path stack, and a d node with a variable (+128) sets the byte +57.
    fn find_path_d_hit(&self, w: &mut FindPath<'_>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        if w.found || self.bonds[h].passive || self.d_directed(d) || !self.implied_angle_match(d) {
            return false;
        }
        w.stack.push(h);
        if self.dimension_has_variable(d) {
            w.variable = true;
        }
        true
    }

    /// `DCM2_find_implied_angle::match(h)` (0x26a120) for the d node `d` of the bond: slot 204 (`angle(false)`) is
    /// `true`, and the d node is rigid (bit 0 of +232) or has no variable. A d node with a variable (+128) and no
    /// rigid bit gives `true` if the variable g node (+8, then +24; slot 309, `DCM2_variable_g_node::variable_g`,
    /// 0x287b90, gives the node itself) has more than one active cf node (the count +16 of the cf list +344,
    /// [`Self::n_active_cf`]). O(n) in the g nodes.
    ///
    /// # Panics
    ///
    /// For the variable of a chain (not a public variable): the cf list of such a variable is not measured.
    fn implied_angle_match(&self, d: Id<DNode>) -> bool {
        if !self.slot_204_angle(d) {
            return false;
        }
        if self.d_nodes[d].rigid {
            return true;
        }
        let Some(v) = self.variable_of_dimension(d) else {
            return true;
        };
        if !self.is_public_variable(v) {
            not_ported(
                "slot 309 of the chain variable of an angle in DCM2_find_implied_angle::match",
                0x26_a120,
            );
        }
        self.n_active_cf(v) > 1
    }

    /// `DCM2_total_rigid_angle_calculator::total_rigid_angle(&x)` (0x270570): `calculate(&x)` (0x2701c0) if the walk
    /// loaded the path, else `None`. The result is x with the result `true` of `calculate`. O(p) in the bonds of the
    /// path.
    ///
    /// `calculate`: with an empty stack, the result is `false`. Else `find_start_of_path` of the d node of the top
    /// bond gives the first node ([`Self::rigid_path_start`]). Then each bond from the top, once (a
    /// `DCM2_flagged_nodes` of the bonds), goes from the present node c to the other node of its d node (the g nodes
    /// +256 and +264 of the bonds 0 and 1): x becomes `angle_value(d)·s + x` with s = 1 from the bond 0 and s = −1
    /// from the bond 1. A bond with no end at c but an end in the same rigid set as c (`my_set(true)`) also adds the
    /// measured angle of c to that end. A bond with neither stops with `false`. Last, `check_end_of_path(c)` adds its
    /// angle, and its result `false` gives `false`.
    pub(super) fn total_rigid_angle(&self, c: &AngleCalculator) -> Option<f64> {
        if !c.loaded {
            return None;
        }
        let &top = c.stack.last()?;
        let mut current = self.rigid_path_start(c, self.bonds[top].d_node)?;
        let mut x = 0.0;
        let mut ok = true;
        let mut flagged = HashSet::new();
        for &h in c.stack.iter().rev() {
            if !flagged.insert(h) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let [b0, b1] = self.d_nodes[d].bonds;
            let (g1, g2) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
            let (sign, offset) = if g1 == current {
                current = g2;
                (1.0, None)
            } else if g2 == current {
                current = g1;
                (-1.0, None)
            } else if self.same_rigid_set(g1, current) {
                let angle = self.measured_angle(current, g1);
                current = g2;
                (1.0, Some(angle))
            } else if self.same_rigid_set(g2, current) {
                let angle = self.measured_angle(current, g2);
                current = g1;
                (-1.0, Some(angle))
            } else {
                ok = false;
                break;
            };
            x += self.rigid_angle_value(d) * sign;
            if let Some(angle) = offset {
                x += angle;
            }
        }
        let (end_ok, end) = self.check_end_of_path(c, current);
        x += end;
        (ok && end_ok).then_some(x)
    }

    /// `DCM2_total_rigid_angle_calculator::same_rigid_set(a1, a2)` (0x270590): the two nodes have the same set of
    /// `my_set(true)`, and it is not null. `my_set` gives `None` in the port. O(1).
    fn same_rigid_set(&self, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        self.my_set(a1) == self.my_set(a2) && self.my_set(a1).is_some()
    }

    /// The first node of `find_start_of_path(d, &start, &other)` (0x26fbd0), or `None` for the result `false`. O(1).
    ///
    /// With g1 and g2 the nodes of the bonds 0 and 1 of `d`: the start line `a5` if it is g1 or g2, else `a7` if it
    /// is g1 or g2, else `a5` if g1 or g2 is in the same rigid set as `a5`, else `a7` in the same way.
    fn rigid_path_start(&self, c: &AngleCalculator, d: Id<DNode>) -> Option<Id<GNode>> {
        let [b0, b1] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        if c.start == g2 || c.start == g1 {
            return Some(c.start);
        }
        if c.other == g1 || c.other == g2 {
            return Some(c.other);
        }
        if self.same_rigid_set(g1, c.start) || self.same_rigid_set(g2, c.start) {
            return Some(c.start);
        }
        (self.same_rigid_set(g1, c.other) || self.same_rigid_set(g2, c.other)).then_some(c.other)
    }

    /// `DCM2_total_rigid_angle_calculator::angle_value(d)` (0x26fae0). O(1).
    ///
    /// A PARALLEL gives π for the alignment 3 (ANTI_ALIGN), else 0. A PERPENDICULAR gives −π/2 for the alignment 4
    /// (CLOCKWISE), else π/2. The alignment is the pp alignment of the dimension data, or for 0 and 1 the nearest
    /// alignment of the nodes of the two bonds. An ANGLE gives the value of its dimension data. The other types give
    /// 0.
    fn rigid_angle_value(&self, d: Id<DNode>) -> f64 {
        let [b0, b1] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        let data = &self.d_nodes[d].data;
        match self.d_nodes[d].kind {
            ConstraintKind::PARALLEL => {
                let mut alignment = data.pp_alignment();
                if matches!(alignment, 0 | 1) {
                    alignment = self.nearest_parallel_alignment(g1, g2);
                }
                f64::from(u8::from(alignment == 3)) * PI
            }
            ConstraintKind::PERPENDICULAR => {
                let mut alignment = data.pp_alignment();
                if matches!(alignment, 0 | 1) {
                    alignment = self.nearest_perpendicular_alignment(g1, g2);
                }
                if alignment == 4 { -FRAC_PI_2 } else { FRAC_PI_2 }
            }
            ConstraintKind::ANGLE => data.value(),
            _ => 0.0,
        }
    }

    /// `DCM2_total_rigid_angle_calculator::check_end_of_path(g, &x)` (0x26fe20): the result and x. O(1).
    ///
    /// A node `g` parallel to `a7` gives π for the relative alignment 3 (or the nearest alignment for 0 and 1), and a
    /// node perpendicular to `a7` gives −π/2 for the alignment 4, else π/2, with `true`. Else the end node of the
    /// path must be another node in the same rigid set as `g`: then x is `0 + measured_angle(g, end)`, plus the angle
    /// of the end to `a7` in the same way (0 for an end that is neither parallel nor perpendicular).
    fn check_end_of_path(&self, c: &AngleCalculator, g: Id<GNode>) -> (bool, f64) {
        if self.g_parallel(g, c.other) {
            return (true, self.parallel_end_angle(g, c.other));
        }
        if self.perpendicular(g, c.other) {
            return (true, self.perpendicular_end_angle(g, c.other));
        }
        let end = c.end.expect("the calculator has the end node of the loaded path");
        if g == end || !self.same_rigid_set(g, end) {
            return (false, 0.0);
        }
        let x = 0.0 + self.measured_angle(g, end);
        let angle = if self.g_parallel(end, c.other) {
            self.parallel_end_angle(end, c.other)
        } else if self.perpendicular(end, c.other) {
            self.perpendicular_end_angle(end, c.other)
        } else {
            0.0
        };
        (true, angle + x)
    }

    /// The angle of two parallel nodes in `check_end_of_path`: π for the relative alignment 3, with the nearest
    /// parallel alignment for 0 and 1, else 0. O(1).
    fn parallel_end_angle(&self, a: Id<GNode>, b: Id<GNode>) -> f64 {
        let mut alignment = self.angle_path_relative_alignment(a, b);
        if matches!(alignment, 0 | 1) {
            alignment = self.nearest_parallel_alignment(a, b);
        }
        f64::from(u8::from(alignment == 3)) * PI
    }

    /// The angle of two perpendicular nodes in `check_end_of_path`: −π/2 for the relative alignment 4, with the
    /// nearest perpendicular alignment for 0 and 1, else π/2. O(1).
    fn perpendicular_end_angle(&self, a: Id<GNode>, b: Id<GNode>) -> f64 {
        let mut alignment = self.angle_path_relative_alignment(a, b);
        if matches!(alignment, 0 | 1) {
            alignment = self.nearest_perpendicular_alignment(a, b);
        }
        if alignment == 4 { -FRAC_PI_2 } else { FRAC_PI_2 }
    }

    /// `DCM2_g_node::relative_alignment(b)` (0x3b9700) of `a` in the active types table of its partition. O(1).
    ///
    /// # Panics
    ///
    /// For an alignment table with a case that the port does not have.
    fn angle_path_relative_alignment(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let p = self.partition_of(a);
        let tt = self.active_tt(p);
        self.relative_alignment(p, tt, a, b)
            .unwrap_or_else(|e| panic!("the total rigid angle calculator (0x26fe20) stops at {e}"))
    }

    /// `DCM2_g_node::nearest_parallel_alignment(b)` (0x27c4a0) of `a`: 3 (ANTI_ALIGN) if the scalar product of the
    /// directions (slot 172 with `(true, true)`) is less than 0, else 2. O(1).
    fn nearest_parallel_alignment(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let view = self.bond_globals().view;
        let db = self.bond_geometry(b).direction(&view);
        let da = self.bond_geometry(a).direction(&view);
        i32::from(da.dot(db) < 0.0) + 2
    }

    /// `DCM2_g_node::nearest_perpendicular_alignment(b)` (0x27c520) of `a`: 5 if the cross product of the directions
    /// (slot 172 with `(true, true)`) is not less than 0, else 4 (CLOCKWISE). O(1).
    fn nearest_perpendicular_alignment(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let view = self.bond_globals().view;
        let db = self.bond_geometry(b).direction(&view);
        let da = self.bond_geometry(a).direction(&view);
        i32::from(da.cross(db) >= 0.0) + 4
    }

    /// `DCM2_geometry::measured_angle(b, &x)` (0x5c0d80) of the geometries of `a` and `b`: `atan2(da × db, da · db)`
    /// with the directions of slot 172 (`(true, true)`). O(1).
    pub(crate) fn measured_angle(&self, a: Id<GNode>, b: Id<GNode>) -> f64 {
        let view = self.bond_globals().view;
        let da = self.bond_geometry(a).direction(&view);
        let db = self.bond_geometry(b).direction(&view);
        maths::atan2(da.cross(db), da.dot(db))
    }

    /// The angle path of `analyse_diamond` (decompiled lines 607 thru 1290) for the lines `a5` and `a7`, which are not
    /// parallel and not perpendicular, with `v206` false. The steps write the state of `LABEL_175`; the caller then
    /// makes `v211` the value of `v206`, and `v206` the value of `v215`. O(b²) in the bonds of the four nodes, plus
    /// the walks.
    ///
    /// 1. `get_angle_path(a5, a7, stack, &v219, calculator)` gives `v215`. With a path: the type is
    ///    `DCM_ZD_DEFAULT`, and an empty stack ends the steps. Else the bonds from the top: the type becomes the d node
    ///    type of each, and an ANGLE with no rigid bit ends the steps with `v207` false and `v206` true. Else
    ///    `total_rigid_angle` gives `v215`: with an angle x where `|remainder(x, π)|` is not less than the angular
    ///    resolution A (`comisd` with `ja`, thus a NaN also), the type is `DCM_ZD_LINES` and the steps end with
    ///    `v207` false and `v206` true. Else `inserted` is 1. With no path, `inserted` is 0.
    /// 2. `recurse_angular_pattern_bonds(a5, a7, flag, stack, 1)` ([`Self::recurse_angular_pattern_bonds`]).
    /// 3. The AXIS_SYMMETRY bonds of `a5` ([`Self::axis_symmetry_to_line`]): the result `true` sets `inserted` to 1.
    ///    Else the bonds of `store_active_along(3)` of `a5` of the types 40 and 41 ([`Self::symmetry_bonds_along`]):
    ///    [`Along::Inserted`] sets `inserted` to 1, and [`Along::Path`] ends the steps with `v219` the byte +57 of the
    ///    walk, `v215` true, and the type `DCM_ZD_DEFAULT`.
    /// 4. With the fixed sets of `a6` and `a8`: the lines of `angle_to_fixed` of `a5` and of `a7`, each parallel or
    ///    perpendicular to its line, that do not agree (`DCM2_geometries_parallel` for the same relation, else
    ///    `DCM2_geometries_perpendicular`) end the steps with `v206` false and `v215` true.
    /// 5. `line_fixed_by_points` of `a5` and of `a7` ([`Self::line_fixed_by_points`]). Two lines each fixed by two
    ///    points, with directions u and w where |u × w| is not less than A, end the steps if one of the two points of
    ///    `a7` is at a distance from the line of `a5` that is not less than the linear resolution L.
    /// 6. Without a DISTANCE (`v209`): a line `a5` fixed by points with `a7` fixed (+140 is 0), and not both points
    ///    coincident to `a7`, end the steps with `v215` true. Then the same for `a7` and `a5`.
    /// 7. `angle_to_effectively_fixed` of `a5` and of `a7`: two results 1 with directions u and w where |u × w| is
    ///    more than the larger of the two tolerances (`maxsd`) end the steps with `v215` true. A result 2 ends the
    ///    steps with `v206` false and `v215` true. Else the cases of `LABEL_289` follow
    ///    ([`Self::zero_diamond_misc_cases`]).
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    pub(super) fn analyse_diamond_angle(&self, st: &mut DiamondState, [a5, a6, a7, a8]: [Id<GNode>; 4]) {
        let mut calculator = AngleCalculator::new(a5, a7);
        let (found, variable) = self.get_angle_path(a5, a7, &mut st.angle_stack, Some(&mut calculator));
        if found {
            st.v219 = variable;
        }
        st.v215 = found;
        st.inserted = 0;
        if found {
            st.v48 = ZD_DEFAULT;
            if st.angle_stack.is_empty() {
                return;
            }
            for &h in st.angle_stack.iter().rev() {
                let d = &self.d_nodes[self.bonds[h].d_node];
                st.v48 = d.kind.0;
                if d.kind == ConstraintKind::ANGLE && !d.rigid {
                    st.v207 = false;
                    st.v206 = st.v215;
                    return;
                }
            }
            let angle = self.total_rigid_angle(&calculator);
            st.v215 = angle.is_some();
            let angular = self.globals.resolutions.angular;
            if let Some(x) = angle
                && jbe(angular, maths::remainder(x, PI).abs())
            {
                st.v207 = false;
                st.v48 = ZD_LINES;
                st.v206 = st.v215;
                return;
            }
            st.inserted = 1;
        }
        let mut flagged = HashSet::new();
        let mut pattern = Vec::new();
        st.v215 = self.recurse_angular_pattern_bonds(a5, a7, &mut flagged, &mut pattern, 1);
        if self.axis_symmetry_to_line(a5, a7) {
            st.inserted = 1;
        } else {
            match self.symmetry_bonds_along(&mut st.angle_stack, a5, a7) {
                Along::None => {}
                Along::Inserted => st.inserted = 1,
                Along::Path { variable } => {
                    st.v219 = variable;
                    st.v48 = ZD_DEFAULT;
                    st.v215 = true;
                    return;
                }
            }
        }
        if self.fixed_end_lines_disagree([a5, a6, a7, a8]) {
            st.v206 = false;
            st.v48 = ZD_DEFAULT;
            st.v215 = true;
            return;
        }
        self.analyse_diamond_fixed_lines(st, [a5, a6, a7, a8]);
    }

    /// Step 3 of [`Self::analyse_diamond_angle`] (decompiled lines 739 thru 744 and 991 thru 1035): `true` if an
    /// AXIS_SYMMETRY star of the line `a5` has the same ends as a SYMMETRY star whose axis is in the identity class of
    /// `a7`. O(b²) in the bonds of `a5` and of the ends.
    ///
    /// The walk takes the AXIS_SYMMETRY bonds of `a5` (`store_all_active(41)`) from the top. For the star S of each
    /// (slot 279) with the ends G (`gact_node`) and O (`goth_node`), the walk takes the SYMMETRY bonds of G
    /// (`store_all_active(40)`) from the top. For the star T of each, with the identity classes (+144) t of its axis
    /// (`star_third_node`), a of its gact, o of its goth, g of G, and p of O, the result is `true` if t is more than 0
    /// and the identity class of `a7`, a and o are more than 0, and:
    ///
    /// - a = g and o = p (`LABEL_317`), or
    /// - a ≠ g, o = g, and a = p (`LABEL_315`).
    ///
    /// With the result `true`, the original sets `inserted` to 1 and goes to `LABEL_261`, after the walk of
    /// `store_active_along(3)`.
    ///
    /// Measured with `gdb` (the sites 0x37a1bf and 0x37ac4d) in the CAD seeds 10976 and 9399 and the COMSOL seeds
    /// 12348 and 9949 (size 30): 14 AXIS_SYMMETRY bonds, and no SYMMETRY star with the ends of the AXIS_SYMMETRY star.
    ///
    /// # Panics
    ///
    /// For an AXIS_SYMMETRY bond with no star: the original calls `gact_node` of a null pointer. For a SYMMETRY bond
    /// with no star, the original stops with `BUG()`.
    fn axis_symmetry_to_line(&self, a5: Id<GNode>, a7: Id<GNode>) -> bool {
        let mut axis = Vec::new();
        self.store_active_bonds_of_kind(a5, ConstraintKind::AXIS_SYMMETRY, None, &mut axis);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let star = |h: Id<Bond>| {
            self.star_of_d(self.bonds[h].d_node)
                .expect("a symmetry bond of the angle path of analyse_diamond (0x378ce0) has a star")
        };
        for &h in axis.iter().rev() {
            let s = star(h);
            let (gact, goth) = (self.gact_node(s), self.goth_node(s));
            let mut symmetry = Vec::new();
            self.store_active_bonds_of_kind(gact, ConstraintKind::SYMMETRY, None, &mut symmetry);
            for &k in symmetry.iter().rev() {
                let t = star(k);
                let line = class(self.star_third_node(t));
                if line <= 0 || line != class(a7) {
                    continue;
                }
                let (a, o) = (class(self.gact_node(t)), class(self.goth_node(t)));
                let (g, p) = (class(gact), class(goth));
                if a <= 0 {
                    continue;
                }
                // With a = g, `LABEL_315` (o = g and a = p) gives o = p, thus the test of o = p is sufficient.
                let found = o > 0 && if a == g { o == p } else { g == o && a == p };
                if found {
                    return true;
                }
            }
        }
        false
    }

    /// The walk of `store_active_along(3)` of the line `a5` in step 3 of [`Self::analyse_diamond_angle`] (decompiled
    /// lines 745 thru 990), from the top. O(b·(n + b)) in the bonds of `a5` and the walks of the paths.
    ///
    /// A bond of a type that is not 40 or 41 goes to the next bond. For a bond h of the type 40 or 41, with L the g
    /// node of h, [`Self::symmetry_bond_relation`] gives the two ends E1 and E2 and the relation of `LABEL_389`:
    ///
    /// 1. The relation gives [`Along::Inserted`] (`inserted` is 1, then `LABEL_261`).
    /// 2. Else (`LABEL_244`), if E1 is equivalent to `a7` (`DCM2_g_node::equivalent`), X is E2. Else if E2 is
    ///    equivalent to `a7`, X is E1. Else the walk goes to the next bond.
    /// 3. h goes onto the angle stack. If `a5` is not in the identity class (+144, more than 0) of X:
    ///    `DCM2_find_path(X, flag, false, stack, false)` with the vtable of `DCM2_find_implied_angle` and no calculator
    ///    walks from `a5` (`all_connected(a5, data, null, true, true)`). A path gives [`Along::Path`] with the byte
    ///    +57 of the walk (`LABEL_461`). Then the same walk from `a7`, if `a7` is not in the identity class of X.
    /// 4. With no path, the top of the angle stack goes off the stack.
    ///
    /// Measured with `gdb` (the sites 0x37a3c1, 0x37a4a6, 0x37ac4d, and 0x37ba0d) in the CAD seeds 10976, 3606, and
    /// 9399 and the COMSOL seeds 12348, 1342, and 9949 (size 30): 16 bonds of the types 40 and 41, each with no
    /// relation and no end equivalent to `a7`. The paths of `LABEL_389` and `LABEL_461` are not measured.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::symmetry_bond_relation`] and of the walk ([`Self::find_path_next`]).
    fn symmetry_bonds_along(&self, stack: &mut Vec<Id<Bond>>, a5: Id<GNode>, a7: Id<GNode>) -> Along {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for h in self.store_active_along(a5, ALONG_BOND_TYPE, false).into_iter().rev() {
            let Some((e1, e2, inserted)) = self.symmetry_bond_relation(h, a5, a7) else {
                continue;
            };
            if inserted {
                return Along::Inserted;
            }
            let x = if self.equivalent(e1, a7) {
                e2
            } else if self.equivalent(e2, a7) {
                e1
            } else {
                continue;
            };
            stack.push(h);
            for start in [a5, a7] {
                let c = class(start);
                if c > 0 && c == class(x) {
                    continue;
                }
                let mut walk = FindPath {
                    target: x,
                    at_target: false,
                    not_dragged: false,
                    stack,
                    found: false,
                    variable: false,
                    calculator: None,
                    flagged: HashSet::new(),
                };
                self.find_path_next(&mut walk, start, None);
                if walk.found {
                    return Along::Path {
                        variable: walk.variable,
                    };
                }
            }
            stack.pop();
        }
        Along::None
    }

    /// The tests of a bond h of the type 40 or 41 in [`Self::symmetry_bonds_along`] with the lines `a5` and `a7`: the
    /// two ends E1 and E2 of `LABEL_244`, and `true` for the relation of `LABEL_389`. `None` for each other type.
    /// O(1).
    ///
    /// With L the g node of h, S the star of the d node of h (slot 279), and "related" for parallel or perpendicular
    /// (`DCM2_g_node::parallel` and `perpendicular`, the parallel classes +148):
    ///
    /// - A SYMMETRY (40): E1 is the star partner P of h (`DCM2_h_node::star_partner`) and E2 the axis X (slot 287).
    ///   If `a7` is related to P: X must be related to the gact or the goth of S (slots 282 and 283), and the result
    ///   is `a5` parallel to L and `a7` to P, or the two perpendicular. Else `a7` and P must each be related to X,
    ///   and the result is `a5` parallel to L and `a7` to X, or the two perpendicular.
    /// - An AXIS_SYMMETRY (41): E1 is the gact G and E2 the goth O of S. The first of O, G that is related to L
    ///   (in the sequence O parallel, O perpendicular, G parallel, G perpendicular) gives the relation R. The result
    ///   is `true` if `a7` is parallel to the other end and `a5` has the relation R to L, or if `a7` is perpendicular
    ///   to the other end and `a5` has the other relation to L.
    ///
    /// # Panics
    ///
    /// For a bond of the type 40 or 41 with no star: the original calls the slots of a star d node.
    fn symmetry_bond_relation(
        &self,
        h: Id<Bond>,
        a5: Id<GNode>,
        a7: Id<GNode>,
    ) -> Option<(Id<GNode>, Id<GNode>, bool)> {
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind;
        if kind != ConstraintKind::SYMMETRY && kind != ConstraintKind::AXIS_SYMMETRY {
            return None;
        }
        let star = self
            .star_of_d(d)
            .expect("a symmetry bond of store_active_along in analyse_diamond (0x378ce0) has a star");
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let par = |a: Id<GNode>, b: Id<GNode>| self.g_parallel(a, b);
        let perp = |a: Id<GNode>, b: Id<GNode>| self.perpendicular(a, b);
        let related = |a: Id<GNode>, b: Id<GNode>| par(a, b) || perp(a, b);
        let l = self.bonds[h].g_node;
        if kind == ConstraintKind::SYMMETRY {
            let p = self.star_partner(h);
            let x = self.star_third_node(star);
            let inserted = if related(a7, p) {
                (related(x, gact) || related(x, goth)) && ((par(a5, l) && par(a7, p)) || (perp(a5, l) && perp(a7, p)))
            } else {
                related(a7, x) && related(x, p) && ((par(a5, l) && par(a7, x)) || (perp(a5, l) && perp(a7, x)))
            };
            return Some((p, x, inserted));
        }
        // R is parallel (`true`) or perpendicular (`false`).
        let (end, parallel) = if par(goth, l) {
            (gact, true)
        } else if perp(goth, l) {
            (gact, false)
        } else if par(gact, l) {
            (goth, true)
        } else if perp(gact, l) {
            (goth, false)
        } else {
            return Some((gact, goth, false));
        };
        let a5_relation = |parallel: bool| if parallel { par(a5, l) } else { perp(a5, l) };
        let inserted = (par(a7, end) && a5_relation(parallel)) || (perp(a7, end) && a5_relation(!parallel));
        Some((gact, goth, inserted))
    }

    /// Step 4 of [`Self::analyse_diamond_angle`] (decompiled lines 1037 thru 1074): `true` if the fixed lines of the
    /// two lines do not agree. O(n + b) in the walks of `angle_to_fixed`.
    fn fixed_end_lines_disagree(&self, [a5, a6, a7, a8]: [Id<GNode>; 4]) -> bool {
        if self.fixed_set_node(a6, None).is_none() || self.fixed_set_node(a8, None).is_none() {
            return false;
        }
        let Some(f5) = self.angle_to_fixed(a5) else {
            return false;
        };
        let parallel5 = self.g_parallel(f5, a5);
        if !parallel5 && !self.perpendicular(f5, a5) {
            return false;
        }
        let Some(f7) = self.angle_to_fixed(a7) else {
            return false;
        };
        let parallel7 = self.g_parallel(f7, a7);
        if !parallel7 && !self.perpendicular(f7, a7) {
            return false;
        }
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let (g5, g7) = (self.bond_geometry(f5), self.bond_geometry(f7));
        let agree = if parallel5 == parallel7 {
            crate::system::failure::rig::geometries_parallel(&g5, &g7, angular, &view)
        } else {
            crate::system::failure::rig::geometries_perpendicular(&g5, &g7, angular, &view)
        };
        !agree
    }

    /// The steps 5 thru 7 of [`Self::analyse_diamond_angle`] (decompiled lines 1075 thru 1290). O(b²) in the bonds of
    /// the lines, plus the callees.
    fn analyse_diamond_fixed_lines(&self, st: &mut DiamondState, [a5, a6, a7, a8]: [Id<GNode>; 4]) {
        let r = self.globals.resolutions;
        let fixed5 = self.line_fixed_by_points(a5);
        let fixed7 = self.line_fixed_by_points(a7);
        st.v215 = fixed5.is_some() && fixed7.is_some();
        if let (Some((p1, p2, _, _)), Some((p3, p4, _, _))) = (fixed5, fixed7) {
            let u = (p1 - p2).normalised();
            let w = (p3 - p4).normalised();
            if jbe(r.angular, u.cross(w).abs()) {
                let s3 = (p3 - p1).cross(u);
                let s4 = (p4 - p1).cross(u);
                if jbe(r.linear, s3.abs()) || jbe(r.linear, s4.abs()) {
                    st.v48 = ZD_DEFAULT;
                    return;
                }
            }
        }
        st.v215 = st.no_distance && fixed5.is_some();
        if let Some((_, _, n1, n2)) = fixed5
            && st.no_distance
        {
            st.v48 = self.g_nodes[a7].fixed.0;
            if st.v48 == ZD_DEFAULT && !(self.coincident_to(n1, a7) && self.coincident_to(n2, a7)) {
                return;
            }
        }
        st.v215 = st.no_distance && fixed7.is_some();
        if let Some((_, _, n1, n2)) = fixed7
            && st.no_distance
        {
            st.v48 = self.g_nodes[a5].fixed.0;
            if st.v48 == ZD_DEFAULT && !(self.coincident_to(n1, a5) && self.coincident_to(n2, a5)) {
                return;
            }
        }
        let first = self.angle_to_effectively_fixed(a5);
        let second = first.and_then(|_| self.angle_to_effectively_fixed(a7));
        if let (Some((k5, u, t5)), Some((k7, w, t7))) = (first, second) {
            if k7 == 1 && k5 == 1 {
                let tolerance = if t5 > t7 { t5 } else { t7 };
                if u.cross(w).abs() > tolerance {
                    st.v215 = true;
                    st.v48 = ZD_DEFAULT;
                    return;
                }
            } else {
                st.v215 = k7 == 2 || k5 == 2;
                if st.v215 {
                    st.v206 = false;
                    st.v48 = ZD_DEFAULT;
                    return;
                }
            }
        }
        self.zero_diamond_misc_cases(st, [a5, a6, a7, a8]);
    }

    /// `recurse_angular_pattern_bonds(a1, a2, flag, stack, depth)` (0x3758b0, static). The result is `true` if a path
    /// of angular pattern bonds goes from `a1` to the identity class of `a2`. O(b) in the bonds of `a1`.
    ///
    /// A node with the flag gives `false`. Else it gets the flag, and the result is `false` if `a1` has no active bond
    /// of the type 42 (`store_all_active(42)`).
    ///
    /// # Panics
    ///
    /// For a bond of the type 42: `star_partner`, `pattern_node`, and slot 93 of the pattern geometry (the bonds of an
    /// angular pattern star) come with task G.7.
    fn recurse_angular_pattern_bonds(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<Bond>>,
        depth: i32,
    ) -> bool {
        let _ = (a2, stack, depth);
        if !flagged.insert(a1) {
            return false;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a1, PATTERN_BOND, None, &mut bonds);
        if bonds.is_empty() {
            return false;
        }
        not_ported(
            "the angular pattern bonds (the type 42) of recurse_angular_pattern_bonds",
            0x37_58b0,
        )
    }

    /// `line_fixed_by_points(a1, &p, &q, &m, &n)` (0x3633d0, static): `Some((p, q, m, n))` if two fixed points (the
    /// type 0 with +140 equal to 0) at the other ends of the COINCIDENT bonds of `a1` (`store_all_active(6)`, from the
    /// top) are at a distance more than the linear resolution L (`comisd` with `jbe`, thus a NaN gives the result).
    /// p is the value (slot 50) of the first fixed point m, and q the value of the second fixed point n. Each later
    /// fixed point at a distance not more than L is compared with m again. O(b) in the bonds.
    pub(super) fn line_fixed_by_points(&self, a1: Id<GNode>) -> Option<(Vec2, Vec2, Id<GNode>, Id<GNode>)> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut bonds);
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let mut first: Option<(Vec2, Id<GNode>)> = None;
        for &h in bonds.iter().rev() {
            let g = self.other_node(h);
            if self.geometry(g).kind != GeometryKind::POINT || self.g_nodes[g].fixed.0 != 0 {
                continue;
            }
            let value = self.bond_geometry(g).value(&view);
            let Some((p, m)) = first else {
                first = Some((value, g));
                continue;
            };
            if !jbe((p - value).length(), linear) {
                return Some((p, value, m, g));
            }
        }
        None
    }

    /// `DCM2_g_node_util::angle_to_effectively_fixed(g, &u, &t)` (0x60d8a0) with a new flag and
    /// `angle_to_effectively_fixed_fl(g, flag, &u, &t, false)` (0x60d580): `Some((k, u, t))` with the result k (1 or
    /// 2), the direction u, and the tolerance t, or `None` for the result 0. O(n + b) in the nodes and the bonds of the
    /// walk.
    pub(super) fn angle_to_effectively_fixed(&self, g: Id<GNode>) -> Option<(i32, Vec2, f64)> {
        let mut flagged = HashSet::new();
        self.angle_to_effectively_fixed_fl(g, &mut flagged, false)
    }

    /// `angle_to_effectively_fixed_fl(g, flag, &u, &t, a5)` (0x60d580, static). The stack budget of the system
    /// (+2672) does not become negative for the graphs of the port. O(n + b) in the nodes and the bonds of the walk.
    ///
    /// 1. `g` gets the flag. A fixed state 0 or 1 (+140 of `graph_node`) gives the direction of `g` (slot 172), the
    ///    angular resolution, and `a5 + 1`.
    /// 2. `effectively_fixed_by_coi_points` ([`Self::effectively_fixed_by_coi_points`]) gives `a5 + 1`.
    /// 3. Each active bond of `g` from the head: an ANGLE with no variable to a node with no flag, whose value is
    ///    constrained, gives the result of the walk to the other node with `a5` true. An identity d node, a PARALLEL,
    ///    a PERPENDICULAR, or another d node with slot 204 (`angle(false)`) to a node with no flag gives the result of
    ///    the walk with `a5`; for a PERPENDICULAR, u becomes `(u.y, −u.x)`.
    /// 4. Else the result is 0.
    fn angle_to_effectively_fixed_fl(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        a5: bool,
    ) -> Option<(i32, Vec2, f64)> {
        flagged.insert(g);
        let k = i32::from(a5) + 1;
        let graph = self.my_set(g).unwrap_or(g);
        let fixed = self.g_nodes[graph].fixed.0;
        if fixed == 0 || fixed == FIXED_STATE_1 {
            let view = self.bond_globals().view;
            let u = self.bond_geometry(g).direction(&view);
            return Some((k, u, self.globals.resolutions.angular));
        }
        if let Some((u, t)) = self.effectively_fixed_by_coi_points(g) {
            return Some((k, u, t));
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind;
            let other = self.other_node(h);
            let identity = self.d_nodes[d].flags & 1 != 0;
            let pp = kind == ConstraintKind::PARALLEL || kind == ConstraintKind::PERPENDICULAR;
            if !identity && !pp && kind == ConstraintKind::ANGLE {
                if self.dimension_has_variable(d) || flagged.contains(&other) {
                    continue;
                }
                if let Some(result) = self.angle_value_walk(d, other, flagged) {
                    return Some(result);
                }
                continue;
            }
            if !identity && !pp && !self.slot_204_angle(d) {
                continue;
            }
            if flagged.contains(&other) {
                continue;
            }
            if kind == ConstraintKind::ANGLE {
                if let Some(result) = self.angle_value_walk(d, other, flagged) {
                    return Some(result);
                }
                continue;
            }
            if let Some((k, u, t)) = self.angle_to_effectively_fixed_fl(other, flagged, a5) {
                let u = if kind == ConstraintKind::PERPENDICULAR {
                    Vec2::new(u.y, -u.x)
                } else {
                    u
                };
                return Some((k, u, t));
            }
        }
        None
    }

    /// `LABEL_25` of `angle_to_effectively_fixed_fl`: an ANGLE whose value is constrained
    /// (`DCM2_d_node_util::dimension_value_is_constrained`, 0x418bc0, `true` with no variable) gives the walk to the
    /// other node with `a5` true. O(n + b) in the walk.
    ///
    /// # Panics
    ///
    /// For an ANGLE with a variable: `n_active_cf` of the variable.
    fn angle_value_walk(
        &self,
        d: Id<DNode>,
        other: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
    ) -> Option<(i32, Vec2, f64)> {
        if self.dimension_has_variable(d) {
            not_ported(
                "DCM2_d_node_util::dimension_value_is_constrained of an angle with a variable",
                0x41_8bc0,
            );
        }
        self.angle_to_effectively_fixed_fl(other, flagged, true)
    }

    /// `effectively_fixed_by_coi_points(g, &u, &t)` (0x602660, static): for a line with two or more active
    /// COINCIDENT bonds (`store_all_active(6)`), the first two points from the top with fixed sets (`fixed_set`) that
    /// are not identical (+144), at a distance l more than the linear resolution L: u is the unit vector from the
    /// second to the first, and t is L/l. Each later fixed set is compared with the first. O(b) in the bonds.
    fn effectively_fixed_by_coi_points(&self, g: Id<GNode>) -> Option<(Vec2, f64)> {
        if self.geometry(g).kind != GeometryKind::LINE {
            return None;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        if bonds.len() <= 1 {
            return None;
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let mut first: Option<Id<GNode>> = None;
        for &h in bonds.iter().rev() {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            let Some(set) = self.fixed_set_node(point, None) else {
                continue;
            };
            let Some(f) = first else {
                first = Some(set);
                continue;
            };
            let class = self.g_nodes[f].identity_class;
            if class > 0 && class == self.g_nodes[set].identity_class {
                continue;
            }
            let v = self.bond_geometry(f).value(&view) - self.bond_geometry(set).value(&view);
            let length = v.length();
            if length > linear {
                return Some((v.normalised(), linear / length));
            }
        }
        None
    }
}
