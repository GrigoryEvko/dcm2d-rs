//! The pre-process of the splines: `DCM2_idimension_system::process_spline_g_nodes` (0x9a3d80), step 16 of
//! `pre_process_constraints` (notes section 123).
//!
//! For each spline of the unknown list, `DCM2_spline_g_node_data::process_spline` (0x9a07a0) makes the internal d
//! nodes of the spline in the system dimension list (+144 of the partition):
//!
//! - One `DCM_DEPENDENCE` (15) between the spline and each control g node. The first bond (+120) is on the spline,
//!   thus the spline is the dependent and the control point is the dependee (`DCM2_d_node::dependent`, 0x795270).
//!   The control point info (node data +320, 24 bytes each) keeps the first bond at +8. Then `control_point(i)`
//!   (0x987ec0) gives the g node of the other bond.
//! - One COINCIDENT with a fixed help parameter at each clamped end (`add_implied_control_point_cois`, 0x9a0450).
//!
//! A spline with the dependence `INTERP` makes no DEPENDENCE of a control point. Each `G_COI` condition gets a
//! DEPENDENCE between the spline and its point, and a COINCIDENT with the help parameter of the condition, fixed at an
//! end of the spline (`process_interp_dependent`, 0x627ab0). Then the fast spline solver (refer to
//! [`super::spline_fast`]).
//!
//! `gdb` measured the system dimension list of `b3_comsol_spline` after the first `process_spline_g_nodes`, from the
//! head: PARAMETER_VALUE (46, creation 9), COINCIDENT (6, creation 8, flags +296 = 0x30), PARAMETER_VALUE (7),
//! COINCIDENT (6), then the four DEPENDENCE nodes with the creation numbers 5, 4, 3, and 2 (rows 1, +296 = 0, and the
//! bit 0x200 of +228). The DEPENDENCE of the creation number 2 goes to the control point 1. The fast spline solver
//! (+384) stays null.

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::spline_fast::FastSplineSolver;
use super::spline_interp::{COI, G_COI};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::help_parameter::{HelpParameter, ParameterEnd};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};

/// `DCM_BS_DEPENDENCE_INTERP`: slot 52 (`an_interp_dependent_spline`, 0x987ed0) gives `true` for it.
const INTERP: i32 = 1;

/// The type bits of a set geometry (0x4000380): `process_splines` walks the members of such a node (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The `DCM_bs_rigidity` value of a rigid spline.
const RIGID: i32 = 0;

/// The d node types of `DCM2_d_node::dependent` and `dependee` (0x795270, 0x7952b0): 15, and 24 plus the bits of
/// 0x40080000001 (24, 55, and 66).
const fn dependence_type(kind: ConstraintKind) -> bool {
    matches!(kind.0, 15 | 24 | 55 | 66)
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::process_spline_g_nodes()` (0x9a3d80) on the partition `p`. O(s n) for s splines with
    /// n control points, plus the bonds of the control points.
    ///
    /// With the spline count of the global data (+28) at 0, the result is `false`. Else `process_splines(unknown,
    /// unknown, system dimension list)`, `debug_plot` (no effect), and `process_splines_wrt_sets(unknown, system
    /// dimension list)`, and the result is `true`. The last commands 4 and 7 (+2800) also call
    /// [`Self::apply_spline_shape_changes`] on the unknown list before (with `true`) and after (with `false`).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::apply_spline_shape_changes`], [`Self::process_spline`], and
    /// [`Self::process_splines_wrt_sets`].
    pub(crate) fn process_spline_g_nodes(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.splines == 0 {
            return false;
        }
        let (unknown, system) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let shape_changes = matches!(self.partitions[p].last_command, 4 | 7);
        if shape_changes {
            self.apply_spline_shape_changes(unknown);
        }
        self.process_splines(unknown, unknown, system);
        self.process_splines_wrt_sets(unknown);
        if shape_changes {
            self.apply_spline_shape_changes(unknown);
        }
        true
    }

    /// `apply_spline_shape_changes(list, a2)` (0x9898f0) of the list `list`, from the head. O(n) in the nodes.
    ///
    /// Slot 64 of the node data of each spline is `DCM2_spline_g_node_data::change_shape` (0x988f60). It acts only
    /// with a shape changer (+392): with `a2`, `apply_shape_change` of a changer whose byte +8 is set, and without
    /// `a2`, a changer with the byte +8 clear sets it and calls slot 134 of its spline with 0. Only
    /// `initialise_shape_changer` (0x997f70) makes a shape changer, and the port does not call it (task B.3): the
    /// node data +392 is null, and the function changes nothing. A node that is not a spline walks its member list
    /// (slot 26) with the same `a2`: a set walks its members, and the base slot 26 of each other node gives null.
    ///
    /// Measured with `gdb` in the CAD model of the seed 15411: the two calls of the `move_and_evaluate` (with `a2` 1
    /// and then 0) see one spline with the changer +392 null, and `initialise_shape_changer` has no hit.
    ///
    /// # Panics
    ///
    /// For a relative transform node: the port keeps no member list of it (task B.5).
    fn apply_spline_shape_changes(&self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let geometry = self.geometry(g);
            if geometry.kind == GeometryKind::SPLINE {
                continue;
            }
            if self.is_app_set(g) {
                self.apply_spline_shape_changes(self.set_members_list(g));
                continue;
            }
            assert!(
                geometry.type_bit & SET_TYPE_BITS == 0,
                "the members of a relative transform node in apply_spline_shape_changes (0x9898f0) come with task B.5"
            );
        }
    }

    /// `process_splines(a1, a2, D)` (0x9a1a30): [`Self::process_spline`] on each spline of the list `a1`, from the
    /// head, with the list `a2` and the d node list `d`. A node with a set type bit (0x4000380) walks its member list
    /// (slot 26, `glist`) with the same `a2` and `d`: a set walks its members, from the head. O(s n) for s splines
    /// with n control points.
    ///
    /// # Panics
    ///
    /// For a relative transform node: the port keeps no member list of it (task B.5).
    fn process_splines(&mut self, a1: Id<NodeList<GNode>>, a2: Id<NodeList<GNode>>, d: Id<NodeList<DNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, a1) {
            let geometry = self.geometry(g);
            if geometry.kind == GeometryKind::SPLINE {
                self.process_spline(g, a2, d);
            } else if self.is_app_set(g) {
                self.process_splines(self.set_members_list(g), a2, d);
            } else {
                assert!(
                    geometry.type_bit & SET_TYPE_BITS == 0,
                    "the members of a relative transform node in process_splines (0x9a1a30) come with task B.5"
                );
            }
        }
    }

    /// `DCM2_spline_g_node_data::control_point(i)` (0x987ec0) of the spline `g`: the g node of the other bond of the
    /// bond at +8 of the control point info `i`, else the g node at +0. O(1).
    ///
    /// # Panics
    ///
    /// For a bond that is not in the arena: `clean_up_nodes` erased its DEPENDENCE, and the original first writes null
    /// into the infos with `null_system_pointers` (0x9899e0, task B.3).
    #[must_use]
    pub fn control_point(&self, g: Id<GNode>, i: usize) -> Option<Id<GNode>> {
        let spline = self.spline(g);
        match spline.control_bonds.get(i).copied().flatten() {
            Some(h) => {
                let bond = self.bonds.get(h).unwrap_or_else(|| {
                    panic!(
                        "control_point (0x987ec0) of a spline with an erased DEPENDENCE: null_system_pointers \
                         (0x9899e0) comes with task B.3"
                    )
                });
                let pair = bond.pair.expect("a bond of a d node has a pair");
                Some(self.bonds[pair].g_node)
            }
            None => spline.control_nodes[i],
        }
    }

    /// `DCM2_spline_g_node_data::null_system_pointers()` (0x9899e0) of the spline `g`. O(n) in the control points.
    ///
    /// Each control point info (+320, 24 bytes each) loses its bond (+8). Then [`Self::control_point`] gives the g node
    /// at +0. That g node becomes its original (slot 62) if the original is not a system node (slot 55), else null.
    ///
    /// `gdb` measured one call in each reset of `b3_comsol_spline` (the abort counts 334 and 694), from
    /// `clean_up_nodes` (the return address 0x640ac7), with 4 control points and the bond of the info 0 not null.
    /// The port calls it in the clean up of the g node, after the erase of the system dimension list. The arm of a
    /// system control point is from reading only.
    pub(crate) fn spline_null_system_pointers(&mut self, g: Id<GNode>) {
        let n = self.spline(g).control_nodes.len();
        for i in 0..n {
            if let Some(bond) = self.spline_mut(g).control_bonds.get_mut(i) {
                *bond = None;
            }
            let Some(cp) = self.control_point(g, i) else {
                continue;
            };
            // An internal control point of `process_spline` is a system node: the clean up of the list erased it
            // before this call in the port, and the original writes null for it.
            if !self.g_nodes.contains(cp) {
                self.spline_mut(g).control_nodes[i] = None;
                continue;
            }
            let original = self.split_original(cp);
            let keep = !self.system_node(original);
            self.spline_mut(g).control_nodes[i] = keep.then_some(original);
        }
    }

    /// `DCM2_spline_g_node_data::process_spline(a1, D)` (0x9a07a0) of the spline `g`. O(n²) in the n control points
    /// (the search for a repeated control point), plus the bonds of the control points and the conditions.
    ///
    /// The steps for a spline with the dependence `CP`, not in a rigid set, and with no t node:
    ///
    /// 1. The fast spline solver of the last call (+384) is deleted.
    /// 2. With the mask bit `CP_G_NODES`: each control g node that has no DEPENDENCE gets one, in the sequence of the
    ///    array (refer to [`Self::make_control_point_dependence`]). A repeated control g node gets the bond of its
    ///    first info. A `DCM2_flag` marks the nodes during the loop.
    /// 3. The loop over the control points stops at the first null control point for the control point type 0, and for
    ///    the type 1 after the index 0. Else a null control point gets a new internal point g node (refer to
    ///    [`Self::new_internal_control_point`]). A spline with control vectors has only null control points.
    /// 4. `internal_refresh(true)` (refer to [`Self::spline_internal_refresh`]), then
    ///    [`Self::add_implied_control_point_cois`]. With `use_t_nodes`, the two steps come in the other sequence, and
    ///    the implied COINCIDENT constraints get t nodes ([`Self::make_fixed_bond_parameter`]).
    /// 5. The steps of the label 11: refer to [`Self::process_spline_conditions`]. For the dependence `CP`,
    ///    `spline_attributes_ok` (0x9abd00) is false (slot 52, `an_interp_dependent_spline`), thus +384 stays null
    ///    (measured in `b3_comsol_spline`).
    ///
    /// A spline with the dependence `INTERP` (slot 52 is the base function, +40 is 1) that is not in a rigid set goes
    /// from step 1 directly to step 5: no DEPENDENCE of a control point, no refresh, and no implied COINCIDENT.
    /// `gdb` measured each `process_spline` of `x2_comsol_spline` (twelve calls, eight of them on the
    /// `InterpolationCurve`): the `INTERP` calls take this path.
    ///
    /// A periodic spline: with no `CP_N`, step 3 runs on the first n − p control points and the last p repeat the
    /// first p ([`Self::wrap_periodic_control_points`]). With `CP_N` and the control point type 2, step 3 runs on all
    /// n control points, then [`Self::merge_periodic_control_points`].
    ///
    /// # Panics
    ///
    /// For a periodic spline with the control point type 0 or 1 (task K.3), and for the stops of the called functions
    /// (task B.3). The port has no rigid set, thus the arm of a spline in a rigid set does not occur.
    fn process_spline(&mut self, g: Id<GNode>, a1: Id<NodeList<GNode>>, d: Id<NodeList<DNode>>) {
        let p = self.partition_of(g);
        let spline = self.spline(g);
        let (mask, dependence, limited) = (spline.mask, spline.dependence, spline.limits.limited);
        self.spline_mut(g).fast_solver = None;
        let cp_type = self.control_point_type(g);
        if dependence == INTERP {
            self.process_spline_conditions(g, cp_type, d);
            return;
        }
        // TODO(task K.3): the matrix session 3026 (a rigid periodic spline with control vectors, near two part children
        // of fixed lines with no cache) passes this function, and then the port reads the lines in the prune rules
        // (`equal_dist_sensible_value`) where the original reads them in `mark_unresolvable_equal_distances` and in
        // `initialise_type_classes`. Until that read sequence has a port, the control point types 0 and 1 of a
        // periodic spline stop here.
        assert!(
            limited || cp_type == 2,
            "process_spline (0x9a07a0) of a periodic spline with the control point type {cp_type} (a rigid or fixed \
             spline): the reads of the lines with no cache in the pre-process that follows come with task K.3"
        );
        if mask & super::spline::bits::CP_G_NODES != 0 {
            self.make_dependence_bonds(g, d);
        }
        // v124 (0x9a083c): a rigid or fixed spline with no control g nodes fixes or freezes its internal control points.
        let rigid = self.spline(g).rigidity == RIGID;
        let fixed = self.g_nodes[g].fixed;
        let fix_points = (rigid || fixed == FixedState::FIXED) && mask & super::spline::bits::CP_G_NODES == 0;
        let all = self.spline(g).control_nodes.len();
        let degree = self.spline(g).curve.degree;
        // v134 and v120 (0x9a0e00): a periodic spline with no `CP_N` makes the first n − p control points, and the
        // last p repeat the first p ([`Self::wrap_periodic_control_points`]).
        let wrap = !limited && mask & super::spline::bits::CP_N == 0;
        let n = if wrap {
            assert!(
                all > degree,
                "process_spline (0x9a07a0) of a periodic spline with no more control points than its degree reads \
                 the control point infos out of their bounds"
            );
            all - degree
        } else {
            all
        };
        for i in 0..n {
            if self.control_point(g, i).is_some() {
                continue;
            }
            // The loop stops at the first null control point for the type 0, and for the type 1 after the index 0.
            if cp_type == 0 || (cp_type == 1 && i > 0) {
                break;
            }
            self.new_internal_control_point(g, i, a1, d, fix_points.then_some(fixed));
        }
        if wrap {
            self.wrap_periodic_control_points(g, n, degree);
        } else if !limited && cp_type == 2 {
            self.merge_periodic_control_points(g, degree);
        }
        // With `use_t_nodes` (the decompiled lines 519 and 789, LABEL_79), the implied COINCIDENT constraints come
        // before `internal_refresh`.
        if self.use_t_nodes(p) {
            self.add_implied_control_point_cois(g, d);
            self.spline_internal_refresh(g);
        } else {
            self.spline_internal_refresh(g);
            self.add_implied_control_point_cois(g, d);
        }
        self.process_spline_conditions(g, cp_type, d);
    }

    /// `LABEL_47` of `process_spline` (0x9a07a0, the decompiled lines 439 thru 520) of a periodic spline `g` with no
    /// `CP_N`: the control point info `n + j` gets the g node of the info `j` (through its bond, as
    /// [`Self::control_point`] reads it) and the bond of the info `j`, for j in 0 thru `degree` − 1. O(p) in the
    /// degree.
    fn wrap_periodic_control_points(&mut self, g: Id<GNode>, n: usize, degree: usize) {
        for j in 0..degree {
            let node = self.control_point(g, j);
            let spline = self.spline_mut(g);
            let bond = spline.control_bonds[j];
            spline.control_nodes[n + j] = node;
            spline.control_bonds[n + j] = bond;
        }
    }

    /// `LABEL_81` of `process_spline` (0x9a07a0, the decompiled lines 641 thru 770) of a periodic spline `g` with the
    /// control point type 2: the last control points that repeat the first ones. O(p²) in the degree p.
    ///
    /// Only a mask with `CP_N` and `CP_VECTORS` (0x500) and p > 0 acts. For q = p down to 1, with s = n − q: the
    /// control points j and j + s for j in 0 thru q − 1 must be two different g nodes that are not null, with
    /// positions (slot 50 of the geometry) whose distance is not more than L (manager globals +88, `comisd` with
    /// `ja`, thus a NaN passes). The first q that passes acts, for k in 0 thru q − 1, on a = the control point k and
    /// b = the control point k + s: if the identity class (+144) of a is 0 or less, or not the class of b, then
    ///
    /// - with a and b system nodes (slot 55), b is erased (slot 21), and the info k + s gets a and the bond of the
    ///   info k;
    /// - else an IDENTICAL of a and b (`DCM2_g_node::make_constraint`, with the bit 0x200 of +228).
    ///
    /// # Panics
    ///
    /// For the IDENTICAL of a control point that is not a system node: `make_constraint(a, IDENTICAL, b, D, null,
    /// null, NOT_SPECIFIED, 0, 1)` comes with task C.1ot.
    fn merge_periodic_control_points(&mut self, g: Id<GNode>, degree: usize) {
        use super::spline::bits::{CP_N, CP_VECTORS};
        let spline = self.spline(g);
        if spline.mask & (CP_N | CP_VECTORS) != CP_N | CP_VECTORS || degree == 0 {
            return;
        }
        let n = spline.control_nodes.len();
        let linear = self.globals.resolutions.linear;
        for q in (1..=degree).rev() {
            let shift = n - q;
            let repeats = (0..q).all(|j| {
                let (Some(a), Some(b)) = (self.control_point(g, j), self.control_point(g, j + shift)) else {
                    return false;
                };
                if a == b {
                    return false;
                }
                let (pa, pb) = (self.control_point_position(a), self.control_point_position(b));
                let distance = d3u::geom::Vec2::new(pa[0] - pb[0], pa[1] - pb[1]).length();
                crate::branch::jbe(distance, linear)
            });
            if !repeats {
                continue;
            }
            for k in 0..q {
                let a = self.control_point(g, k).expect("a repeated control point is not null");
                let b = self
                    .control_point(g, k + shift)
                    .expect("a repeated control point is not null");
                let class = self.g_nodes[a].identity_class;
                if class > 0 && class == self.g_nodes[b].identity_class {
                    continue;
                }
                assert!(
                    self.system_node(a) && self.system_node(b),
                    "the IDENTICAL of the repeated control points of a periodic spline in process_spline (0x9a07a0) \
                     comes with task C.1ot"
                );
                self.erase_g_node(b);
                let spline = self.spline_mut(g);
                let bond = spline.control_bonds[k];
                spline.control_nodes[k + shift] = Some(a);
                spline.control_bonds[k + shift] = bond;
            }
            return;
        }
    }

    /// The steps of the label 11 of `process_spline` (0x9a07a0) of the spline `g` with the control point type
    /// `cp_type`, in the list `d`. O(m + b) in the m conditions and the b bonds of `g`.
    ///
    /// 1. [`Self::add_internal_interpolation_conditions`].
    /// 2. If the spline has a condition list (+344) and `cp_type` is not 0: `DCM2_ic_node_list::process(null)`
    ///    (0x628580), refer to [`Self::process_interp_conditions`].
    /// 3. `order_interpolation_conditions` (0x98c950): [`super::spline_interp::interpolation_order`] into +360.
    /// 4. [`Self::create_cp_dependence_bonds`], [`Self::create_parametric_dependence_bonds`], and
    ///    [`Self::create_fast_spline_solver`].
    fn process_spline_conditions(&mut self, g: Id<GNode>, cp_type: i32, d: Id<NodeList<DNode>>) {
        self.add_internal_interpolation_conditions(g);
        if !self.spline(g).conditions.is_empty() && cp_type != 0 {
            self.process_interp_conditions(g, d);
        }
        let order = super::spline_interp::interpolation_order(&self.spline(g).conditions);
        self.spline_mut(g).condition_order = order;
        self.create_cp_dependence_bonds(g);
        self.create_parametric_dependence_bonds(g);
        self.create_fast_spline_solver(g);
    }

    /// `DCM2_spline_g_node_data::add_internal_interpolation_conditions()` (0x99fbe0) of the spline `g`. O(m²) in the m
    /// conditions (each group walks to its end).
    ///
    /// Only the dependence `INTERP` acts. From each condition that starts a group, the group holds the conditions that
    /// follow in the list with a parameter t where |t − t0| is not more than (10 tol) (|t0| + 1), with t0 the parameter
    /// of the first condition and `tol` the relative resolution (manager globals +104). The compare is `comisd` with
    /// `ja`, thus a NaN goes into the group. A group with an odd sum of freedoms ([`super::spline_interp::n_dof`])
    /// gets an internal condition (`CURVATURE`, `DERIV1_DIR`, or `DERIV1_LEN`, with the duration `REFRESH_ONLY`).
    /// Then the array +352 holds the conditions in the sequence of the list: the port keeps the conditions in that
    /// sequence.
    ///
    /// `gdb` measured the eight calls of `x2_comsol_spline`: four `G_COI` conditions (two freedoms each) at four
    /// parameters give no internal condition.
    ///
    /// # Panics
    ///
    /// For a group with an odd number of freedoms: the internal condition comes with task B.3.
    fn add_internal_interpolation_conditions(&self, g: Id<GNode>) {
        let spline = self.spline(g);
        if spline.dependence != INTERP {
            return;
        }
        let conditions = &spline.conditions;
        let tol = self.globals.resolutions.relative;
        let mut start = 0;
        while start < conditions.len() {
            let t0 = conditions[start].parameter;
            let limit = 10.0 * tol * (t0.abs() + 1.0);
            let end = (start + 1..conditions.len())
                .find(|&i| !crate::branch::jbe((conditions[i].parameter - t0).abs(), limit))
                .unwrap_or(conditions.len());
            let freedoms: i32 = conditions[start..end]
                .iter()
                .map(|c| super::spline_interp::n_dof(c.kind))
                .sum();
            assert!(
                freedoms % 2 == 0,
                "the internal condition of add_internal_interpolation_conditions (0x99fbe0) at the parameter {t0} \
                 comes with task B.3"
            );
            start = end;
        }
    }

    /// `DCM2_ic_node_list::process(null)` (0x628580) of the conditions of the spline `g`, in the sequence of the list:
    /// each condition gets the byte +217 = 0, then [`Self::process_interp_dependent`] if slot 52 of its spline
    /// (`an_interp_dependent_spline`) gives `true`, else `process_cp_dependent` (0x6274f0). O(m) in the m conditions,
    /// plus the bonds of `g` for each condition.
    ///
    /// # Panics
    ///
    /// For a spline with the dependence `CP`: `process_cp_dependent` comes with task B.3.
    fn process_interp_conditions(&mut self, g: Id<GNode>, d: Id<NodeList<DNode>>) {
        assert!(
            self.spline(g).dependence == INTERP,
            "process_cp_dependent (0x6274f0) of the conditions of a spline with the dependence CP comes with task B.3"
        );
        for i in 0..self.spline(g).conditions.len() {
            self.process_interp_dependent(g, i, d);
        }
    }

    /// `DCM2_ic_node::process_interp_dependent()` (0x627ab0) of the condition `i` of the spline `g`, with the system
    /// dimension list `d`, for a `G_COI` condition with the duration `ALWAYS` or 3 and no t node. O(b) in the bonds of
    /// `g`. A `COI` condition (the case 0) goes to [`Self::process_interp_coi`].
    ///
    /// 1. `make_var_interp_d_node` (0x622080) returns at once, because the two v nodes (+112, +120) are null: the add
    ///    of the port stops for an interpolation v node.
    /// 2. The g node of the condition (+104) is the point. The spline and the point are in no set, thus
    ///    `DCM2_g_node::make_constraint(point, DEPENDENCE, D, null, false, null, true, NOT_SPECIFIED, 3, false)`
    ///    (0x5f0ff0, [`Self::make_unpruned_constraint`]): the spline is the dependent. Its first bond goes to +152.
    /// 3. The end test: the spline has limits (slot 66) and the parameter t is less than lo + a, or more than hi − a,
    ///    with the parametric accuracy a (slot 187). The two compares are `comisd` with `jbe` and `setnbe`, thus a
    ///    NaN gives no end.
    /// 4. `coincident_to(point)` (0x5f2150) of the spline is false: a `DCM2_help_point_dimension` of the type 6 with a
    ///    `DCM2_help_parameter(spline, t)` (0x61ca10, the base t with no map to the limits), the COINCIDENT d node of
    ///    the spline and the point at the head of `D`, `just_constructed`, slot 51 (`initialise(0, true, false)`), and
    ///    the bit 0x200 of +228 (refer to [`Self::make_help_coincident`]). Its first bond goes to +176.
    /// 5. At an end, `DCM2_h_node::make_fixed_parameter(0, false, false)` (0x85a5a0) on that bond
    ///    ([`Self::make_fixed_parameter`]). With `use_t_nodes`, `process_t_interp_g_coi` (0x620fa0,
    ///    [`Self::process_t_interp_g_coi`]) in the place of this step: an ic t node on the bond. Then `n_variables`
    ///    (0x621cf0) of a `G_COI` condition is 0, thus no `make_variable_r_nodes`.
    ///
    /// `gdb` measured the 32 calls of `x2_comsol_spline`: each condition gives the DEPENDENCE (15) and the COINCIDENT
    /// (6), and the two end conditions (the parameters 0.0 and 1.0) give the PARAMETER_VALUE (46) of the fixed
    /// parameter. `coincident_to` is false in each call.
    ///
    /// # Panics
    ///
    /// For a condition that is not `G_COI` or `COI` (a line or a variable), for another duration (an
    /// internal point on the spline), and for a point that is already coincident to the spline (`fixed_parameter_at`
    /// and `has_defined_parameter`), task B.3. Also for the panics of [`Self::process_t_interp_g_coi`].
    fn process_interp_dependent(&mut self, g: Id<GNode>, i: usize, d: Id<NodeList<DNode>>) {
        let c = self.spline(g).conditions[i];
        if c.kind == COI {
            self.process_interp_coi(g, i, d);
            return;
        }
        assert!(
            c.kind == G_COI,
            "process_interp_dependent (0x627ab0) of a condition of the type {} comes with task B.3",
            c.kind
        );
        assert!(
            matches!(c.duration, 1 | 3),
            "process_interp_dependent (0x627ab0) of a G_COI condition with the duration {} (a point on the spline) \
             comes with task B.3",
            c.duration
        );
        let point = c.g_node.expect("check_data gives a g node for each G_COI condition");
        let dependence = self.make_unpruned_constraint(g, point, ConstraintKind::DEPENDENCE, d);
        let bond = self.d_nodes[dependence].bonds[0];
        self.spline_mut(g).conditions[i].dependence = Some(bond);
        let t = c.parameter;
        let limits = self.spline(g).limits;
        let accuracy = limits.accuracy(self.globals.resolutions.relative);
        let at_end = limits.limited
            && (!crate::branch::jbe(limits.lo + accuracy, t) || !crate::branch::jbe(t, limits.hi - accuracy));
        assert!(
            !self.coincident_to(g, point),
            "process_interp_dependent (0x627ab0) of a point that is coincident to its spline comes with task B.3"
        );
        let mut help = HelpParameter::new(false);
        help.base = t;
        let node = self.make_help_coincident(g, point, help, d);
        let h = self.d_nodes[node].bonds[0];
        self.spline_mut(g).conditions[i].coincidence = Some(h);
        if self.use_t_nodes(self.partition_of(g)) {
            self.process_t_interp_g_coi(g, i, h);
            return;
        }
        if at_end {
            self.make_fixed_parameter(h, 0);
        }
    }

    /// The case 0 (`COI`) of `DCM2_ic_node::process_interp_dependent()` (0x627ab0, decompiled lines 90 thru 196) for
    /// the condition `i` of the spline `g`, with the system dimension list `d`. O(1).
    ///
    /// 1. The position is the vector of the condition (+80): a `COI` condition has no g node (+104).
    /// 2. A new `DCM2_point` at the position, and its g node of the type 0 (the constructor 0x5e4ee0 with `a6` = 1) at
    ///    the head of the unknown list (+56): internal, with the next creation number. The identity class (+144) is
    ///    −1. `store_in_cache` has no positions cache in the port.
    /// 3. The duration `ALWAYS` (1) gives slot 86 (`DCM2_g_node::fix`, 0x5f74f0): slot 55 of an internal node gives 1,
    ///    thus only the fixed state 0. The duration `ALWAYS_NON_RIGID` (3) gives slot 91 (`freeze(false)`, 0x5e6240):
    ///    the free node becomes frozen. The durations `REFRESH_ONLY` (0) and `CREATION_ONLY` (2) leave the point free.
    /// 4. `make_constraint(g, point, DEPENDENCE, D, null, false, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0,
    ///    [`Self::make_unpruned_constraint`]): its first bond goes to +152. The bit 0x200 of +228 is not in the port.
    /// 5. With `use_t_nodes` and the duration 1 or 3: `DCM2_ic_node::make_coincident(point)` (0x626e00), the
    ///    COINCIDENT of the spline and the point with a help parameter at t ([`Self::make_help_coincident`]), and the
    ///    end of the function.
    /// 6. Else a spline with no limits (slot 66), or a parameter between lo + a and hi − a (the parametric accuracy
    ///    a, slot 187), ends the function. At an end, only the duration `CREATION_ONLY` acts: the IDENTICAL of the
    ///    point and a point on the spline with a fixed parameter at t.
    ///
    /// # Panics
    ///
    /// For a `COI` condition with a g node, and for the duration `CREATION_ONLY` at an end of the spline (task B.3).
    fn process_interp_coi(&mut self, g: Id<GNode>, i: usize, d: Id<NodeList<DNode>>) {
        let c = self.spline(g).conditions[i];
        assert!(
            c.g_node.is_none(),
            "process_interp_dependent (0x627ab0) of a COI condition with a g node comes with task B.3"
        );
        let p = self.partition_of(g);
        let position = d3u::geom::Vec2::new(c.vector[0], c.vector[1]);
        let mut geometry = super::nodes::Geometry::new(GeometryKind::POINT, dcm_types::AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(crate::model::geometry::GeometryValue::Point { position });
        let bonds = self.bond_lists.insert(NodeList::new());
        let point = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        crate::model::list::move_to_list(&mut self.g_nodes, &mut self.g_lists, point, Some(unknown), None);
        self.set_creation_number(point);
        self.g_nodes[point].identity_class = -1;
        match c.duration {
            1 => self.set_fixed_state(point, FixedState::FIXED, 0),
            3 => self.set_fixed_state(point, FixedState::FROZEN, 0),
            _ => {}
        }
        let dependence = self.make_unpruned_constraint(g, point, ConstraintKind::DEPENDENCE, d);
        let bond = self.d_nodes[dependence].bonds[0];
        self.spline_mut(g).conditions[i].dependence = Some(bond);
        let t = c.parameter;
        let limits = self.spline(g).limits;
        if self.use_t_nodes(p) && c.duration & !2 == 1 {
            // `DCM2_ic_node::make_coincident(point)` (0x626e00): a `DCM2_help_point(spline, 0)` with
            // `new_parameter(t)` (0x61b500) in a `DCM2_help_point_dimension` of the type 6, the COINCIDENT of the spline
            // and the point at the head of the system dimension list (+144), `just_constructed`, and slot 51
            // (`initialise(0, 1, 0)`).
            let mut help = HelpParameter::new(false);
            help.new_parameter(t, limits, self.globals.resolutions.relative);
            self.make_help_coincident(g, point, help, d);
            return;
        }
        let accuracy = limits.accuracy(self.globals.resolutions.relative);
        let inside = crate::branch::jbe(limits.lo + accuracy, t) && crate::branch::jbe(t, limits.hi - accuracy);
        assert!(
            !limits.limited || inside || c.duration != 2,
            "the IDENTICAL of a COI condition with the duration CREATION_ONLY at an end of the spline in \
             process_interp_dependent (0x627ab0) comes with task B.3"
        );
    }

    /// `DCM2_spline_g_node_data::create_cp_dependence_bonds(D)` (0x99ff70) of the spline `g`. O(n + b) in the n control
    /// points and the b bonds of `g`.
    ///
    /// Only the dependence `INTERP` acts. The flag of the function is set if a COINCIDENT bond of `g` goes to a spline
    /// with the dependence `CP` (the types 40 and 42 read `star_partner`). Then each control point that is not null,
    /// and each null control point with the flag, gets a `DCM2_cp_dependence_d_node` (0x31e8d0), with a new internal
    /// point for a null control point. A periodic spline has n − (order − 1) such control points.
    ///
    /// `gdb` measured the eight calls of the `InterpolationCurve` of `x2_comsol_spline`: no
    /// `DCM2_cp_dependence_d_node`.
    ///
    /// # Panics
    ///
    /// For a bond of the type 40 or 42 (`star_partner`), and for a control point that gets a
    /// `DCM2_cp_dependence_d_node` (task B.3).
    fn create_cp_dependence_bonds(&self, g: Id<GNode>) {
        if self.spline(g).dependence != INTERP {
            return;
        }
        let mut coincident_cp_spline = false;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            assert!(
                !matches!(kind.0, 40 | 42),
                "star_partner of the type {} in create_cp_dependence_bonds (0x99ff70) comes with task B.3",
                kind.0
            );
            if kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let other = self.other_node(h);
            if self.geometry(other).kind == GeometryKind::SPLINE && self.spline(other).dependence != INTERP {
                coincident_cp_spline = true;
                break;
            }
        }
        for j in 0..self.spline(g).control_nodes.len() {
            let cp = self.control_point(g, j);
            assert!(
                cp.is_none() && !coincident_cp_spline,
                "the DCM2_cp_dependence_d_node (0x31e8d0) of the control point {j} in create_cp_dependence_bonds \
                 (0x99ff70) comes with task B.3"
            );
        }
    }

    /// `DCM2_spline_g_node_data::create_fast_spline_solver()` (0x98f360) of the spline `g`. O(m) in the m conditions.
    ///
    /// The solver of the last call (+384) is deleted. `spline_attributes_ok` (0x9abd00) is true for the dependence
    /// `INTERP` (slot 52) with `splines_450` false, limits (slot 70), no rational curve (slot 139, `spline_rational`),
    /// and no control point with the freedom `FIXED` (`control_point_freedom`, 0x990d90, gives `FREE` for the
    /// dependence `INTERP`). Then the solver and [`FastSplineSolver::initialise`] with the order of the spline (slot
    /// 140) and the number of control points (+328).
    fn create_fast_spline_solver(&mut self, g: Id<GNode>) {
        let tol = self.globals.resolutions.relative;
        let spline = self.spline_mut(g);
        spline.fast_solver = None;
        let attributes_ok = spline.dependence == INTERP
            && !super::spline_interp::SPLINES_450
            && spline.limits.limited
            && !spline.curve.rational;
        if attributes_ok {
            let (order, n) = (spline.curve.degree + 1, spline.control_nodes.len());
            spline.fast_solver = FastSplineSolver::initialise(&spline.conditions, order, n, tol);
        }
    }

    /// `DCM2_spline_g_node_data::clean_up()` (0x988910) of the spline `g`, which `DCM2_g_node::clean_up` (0x5fb440)
    /// calls as slot 43 of the node data. O(m) in the m conditions.
    ///
    /// The array +360 goes. The internal conditions (the byte +218) are erased: the port makes none. The array +352
    /// gets the remaining conditions again. Then `DCM2_ic_node::clean_up` (0x622410) of each condition writes null into
    /// +144 thru +199, thus the DEPENDENCE (+152) and the COINCIDENT (+176) of the condition go. A list with no
    /// condition is deleted. The fast solver (+384) stays.
    ///
    /// `gdb` measured each call of `x2_comsol_spline`: `clean_up_nodes` (0x640ac0) calls `null_system_pointers` and then
    /// this function on each spline of the partition, from a `reset` of `erase_node` or of `merge`.
    pub(crate) fn spline_clean_up(&mut self, g: Id<GNode>) {
        let spline = self.spline_mut(g);
        spline.condition_order.clear();
        for c in &mut spline.conditions {
            c.dependence = None;
            c.coincidence = None;
            c.t_node = None;
        }
    }

    /// The loop of the mask bit `CP_G_NODES` in `process_spline` (0x9a07a0): a DEPENDENCE between the spline `g` and
    /// each control g node, in the list `d`. O(n²) in the n control points.
    ///
    /// For a control g node with the flag of the loop (a repeated node), the bond (+8) of the first info with the same
    /// node goes into the info. Else [`Self::make_control_point_dependence`], its first bond goes into the info, and
    /// the node gets the flag. At the end, the flags are reset.
    fn make_dependence_bonds(&mut self, g: Id<GNode>, d: Id<NodeList<DNode>>) {
        let n = self.spline(g).control_nodes.len();
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        for i in 0..n {
            let Some(cp) = self.control_point(g, i) else {
                continue;
            };
            let bond = if flagged.contains(&cp) {
                (0..i)
                    .find(|&j| self.control_point(g, j) == Some(cp))
                    .and_then(|j| self.spline(g).control_bonds[j])
            } else {
                flagged.push(cp);
                Some(self.make_control_point_dependence(g, cp, d))
            };
            self.spline_mut(g).control_bonds[i] = bond;
        }
    }

    /// The DEPENDENCE of a control point in `process_spline` (0x9a07a0): the result is its first bond, on the spline
    /// `g`. O(1).
    ///
    /// The steps: the d node constructor (0x405980) with no dimension, the bonds on `g` and `cp` at the head of `d`,
    /// then `just_constructed` (0x412f50) and slot 51 (`initialise(0, true, false)`). The original then sets the bit
    /// 0x200 of the flag word +228, which only the constraint loops read. A spline in a set also gets slot 58
    /// (`set_status(14)`): the port has no set.
    fn make_control_point_dependence(&mut self, g: Id<GNode>, cp: Id<GNode>, d: Id<NodeList<DNode>>) -> Id<Bond> {
        let node = self.make_unpruned_constraint(g, cp, ConstraintKind::DEPENDENCE, d);
        self.d_nodes[node].bonds[0]
    }

    /// The internal control point `i` of the spline `g` in `process_spline` (0x9a07a0, from 0x9a0e5a): a control point
    /// info with no g node gets a new internal point and its DEPENDENCE. O(1).
    ///
    /// 1. P is slot 142 of the spline (`spline_control_point(i, false, false)`): (w x, w y) / w if w > 0, else (0, 0),
    ///    with no transform.
    /// 2. A `DCM2_point` at P, and its g node of the type 0 (0x5e4ee0, internal) at the head of `list`: the point gets
    ///    the next creation number, then slot 194 (`initialise`). The identity class (+144) is the partition counter
    ///    +2508 after its increment.
    /// 3. A DEPENDENCE between the spline and the point at the head of `d` (the d node constructor, `just_constructed`,
    ///    and slot 51 `initialise(0, true, false)`). The bit 0x200 of +228 is for the constraint loops only.
    /// 4. The info gets the first bond of the DEPENDENCE (+8). With `fix` (a rigid or fixed spline with no control g
    ///    nodes), the fixed state 0 of the spline gives slot 86 (`fix`) and the state 1 gives slot 91 (`freeze(true)`)
    ///    of the point: the short paths of a system node write the state and call slot 93. Then the info gets the
    ///    point (+0).
    /// 5. `DCM2_geometry::store_in_cache` (0x8251c0) of the point, which needs no positions cache of the PGM.
    ///
    /// # Panics
    ///
    /// For a spline in a set (the prune of the DEPENDENCE and `add_to_set`, task B.3), and with the positions caches
    /// of the PGM.
    fn new_internal_control_point(
        &mut self,
        g: Id<GNode>,
        i: usize,
        list: Id<NodeList<GNode>>,
        d: Id<NodeList<DNode>>,
        fix: Option<FixedState>,
    ) {
        use crate::model::geometry::GeometryValue;
        use crate::model::list::move_to_list;
        use crate::system::nodes::Geometry;
        assert!(
            self.my_set(g).is_none(),
            "the internal control point of process_spline (0x9a07a0) of a spline in a set comes with task B.3"
        );
        let [wx, wy, w] = self.spline(g).curve.points[i];
        let position = if w > 0.0 {
            d3u::geom::Vec2::new(wx / w, wy / w)
        } else {
            d3u::geom::Vec2::ZERO
        };
        let mut geometry = Geometry::new(GeometryKind::POINT, dcm_types::AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Point { position });
        let bonds = self.bond_lists.insert(NodeList::new());
        let cp = self.insert_g_node(geometry, bonds);
        self.set_creation_number(cp);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, cp, Some(list), None);
        let p = self.partition_of(g);
        self.initialise_g_node(p, cp);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        self.g_nodes[cp].identity_class = plan.identity_count;
        let node = self.make_unpruned_constraint(g, cp, ConstraintKind::DEPENDENCE, d);
        let bond = self.d_nodes[node].bonds[0];
        let n = self.spline(g).control_nodes.len();
        let bonds = &mut self.spline_mut(g).control_bonds;
        if bonds.len() < n {
            bonds.resize(n, None);
        }
        bonds[i] = Some(bond);
        match fix {
            Some(FixedState::FIXED) => self.set_fixed_state(cp, FixedState::FIXED, 0),
            Some(FixedState::FROZEN) => self.set_fixed_state(cp, FixedState::FROZEN, 1),
            _ => {}
        }
        self.spline_mut(g).control_nodes[i] = Some(cp);
        self.assert_no_positions_cache("DCM2_geometry::store_in_cache (0x8251c0) of an internal control point");
    }

    /// `DCM2_spline_g_node_data::control_point_type()` (0x98c390) of the spline `g`: 2 if the spline has a free
    /// control point, else 1 if a COINCIDENT bond goes to a spline, else 0. O(n + b) for n control points and b
    /// bonds.
    ///
    /// 1. A spline that is not rigid (`+36` is not 0) and not in a rigid set gives 2 if it is not fixed (+140).
    /// 2. The interpolation conditions (+344) can give 2: the port stops for a spline with conditions.
    /// 3. With the mask bit `CP_G_NODES`, a control point that is not null gives 2.
    /// 4. Each active bond of the spline (the count +16 from the head): a COINCIDENT to a spline that is not rigid and
    ///    not fixed gives 2, and to each other spline the result 1. A bond of the star types 40, 42, 62, 64, 73, 75,
    ///    76, 77, and 80 whose star partner (`DCM2_h_node::star_partner`) is a spline gives 2.
    ///
    /// # Panics
    ///
    /// For a star bond with no star g node, and for a rigid or fixed spline with interpolation conditions (step 2,
    /// task B.3).
    #[must_use]
    pub(crate) fn control_point_type(&self, g: Id<GNode>) -> i32 {
        let spline = self.spline(g);
        if spline.rigidity != RIGID && self.g_nodes[g].fixed != FixedState::FIXED {
            return 2;
        }
        assert!(
            spline.conditions.is_empty(),
            "the interpolation conditions of a rigid or fixed spline in control_point_type (0x98c390) come with task B.3"
        );
        if spline.mask & super::spline::bits::CP_G_NODES != 0
            && (0..spline.control_nodes.len()).any(|i| self.control_point(g, i).is_some())
        {
            return 2;
        }
        let mut result = 0;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind;
            if kind == ConstraintKind::COINCIDENT {
                let other = self.other_node(h);
                if self.geometry(other).kind == GeometryKind::SPLINE {
                    if self.spline(other).rigidity != RIGID && self.g_nodes[other].fixed != FixedState::FIXED {
                        return 2;
                    }
                    result = 1;
                }
            } else {
                // `v17 − 40` as an unsigned value (0x98c4f6): a type less than 40 is not a star type.
                let star = u32::try_from(kind.0)
                    .ok()
                    .and_then(|k| k.checked_sub(40))
                    .is_some_and(|v| {
                        v <= 0x28 && ((1_u64 << v) & 0x13A_0000_0000 != 0 || (1_u64 << v) & 0x140_0005 != 0)
                    });
                if !star {
                    continue;
                }
                // `DCM2_h_node::star_partner` of the bond: a spline partner gives 2.
                let partner = self
                    .star_of_d(d)
                    .and_then(|s| self.star_partner_of(s, g))
                    .unwrap_or_else(|| {
                        panic!(
                            "star_partner of the type {} with no star in control_point_type (0x98c390) comes with \
                             task B.3",
                            kind.0
                        )
                    });
                if self.geometry(partner).kind == GeometryKind::SPLINE {
                    return 2;
                }
            }
        }
        result
    }

    /// `DCM2_spline_g_node_data::add_implied_control_point_cois(D)` (0x9a0450) of the spline `g`. O(p) in the order
    /// p, plus the bonds of the two end control points.
    ///
    /// A spline with limits (slot 70) has a clamped end if the first `p` knots (or the last `p` knots) agree. Then
    /// the first (or the last) control point is on the curve at that knot, and `make_coincident` (0x9a0300) adds the
    /// COINCIDENT, unless the control point is already coincident to the spline (`coincident_to`). Refer to
    /// [`Self::implied_first_coincidence`] and [`Self::implied_last_coincidence`].
    ///
    /// # Panics
    ///
    /// For a clamped end: [`Self::make_implied_coincident`] stops.
    fn add_implied_control_point_cois(&mut self, g: Id<GNode>, d: Id<NodeList<DNode>>) {
        if !self.spline(g).limits.limited {
            return;
        }
        if let Some((cp, t)) = self.implied_first_coincidence(g) {
            self.make_implied_coincident(g, cp, t, d);
        }
        if let Some((cp, t)) = self.implied_last_coincidence(g) {
            self.make_implied_coincident(g, cp, t, d);
        }
    }

    /// The tolerance of a knot `k` in `add_implied_control_point_cois` (0x9a0450): `maxsd(tol, |k| tol)` with the
    /// relative resolution `tol` (manager globals +104). O(1).
    fn knot_tolerance(&self, k: f64) -> f64 {
        let tol = self.globals.resolutions.relative;
        let scaled = k.abs() * tol;
        if tol > scaled { tol } else { scaled }
    }

    /// The first end of `add_implied_control_point_cois` (0x9a0450): the control point 0 and the knot 0, if the knots
    /// 1 thru p − 1 are in the tolerance of the knot 0 (`comisd` with `setbe`, thus a NaN agrees). O(p) in the order p.
    fn implied_first_coincidence(&self, g: Id<GNode>) -> Option<(Id<GNode>, f64)> {
        let cp = self.control_point(g, 0)?;
        if self.coincident_to(cp, g) {
            return None;
        }
        let curve = &self.spline(g).curve;
        let order = curve.degree + 1;
        let t = curve.knots[0];
        let tol = self.knot_tolerance(t);
        let clamped = (1..order).all(|i| crate::branch::jbe((t - curve.knots[i]).abs(), tol));
        clamped.then_some((cp, t))
    }

    /// The last end of `add_implied_control_point_cois` (0x9a0450): the control point n − 1 and the knot n, if the
    /// knots n thru n + p − 1 are in the tolerance of the knot n (`ucomisd` with `cmova`, thus a NaN agrees). O(p) in
    /// the order p.
    fn implied_last_coincidence(&self, g: Id<GNode>) -> Option<(Id<GNode>, f64)> {
        let n = self.spline(g).curve.points.len();
        let cp = self.control_point(g, n.checked_sub(1)?)?;
        if self.coincident_to(cp, g) {
            return None;
        }
        let curve = &self.spline(g).curve;
        let order = curve.degree + 1;
        let t = curve.knots[n];
        let tol = self.knot_tolerance(t);
        let clamped = (n..n + order).all(|i| crate::branch::jbe((t - curve.knots[i]).abs(), tol));
        clamped.then_some((cp, t))
    }

    /// `make_coincident(g, cp, t, D)` (0x9a0300): the COINCIDENT between the spline `g` and the control point `cp`,
    /// with the help parameter `t` on the spline.
    ///
    /// The original makes a `DCM2_help_point_dimension` of the type 6 with a `DCM2_help_point` on the spline
    /// (`new_parameter(t)`), the d node (0x405980) at the head of `D` with this dimension, `just_constructed`, slot 51
    /// (`initialise(0, true, false)`), and the bit 0x200 of +228. Then `DCM2_h_node::make_fixed_parameter(0, false,
    /// false)` (0x85a5a0) on the first bond: with no t node, `make_parameter_node` (0x857540) makes a p node with a
    /// PARAMETER_VALUE (46) d node, then `DCM2_p_node::fix`, `initialise_before_preprocess`, and
    /// `set_parametric_end(0)`. `gdb` measured the two calls of `b3_comsol_spline`: (point 1, 0.0) and (point 4,
    /// 1.0).
    ///
    /// The port makes the d node with no dimension (`construct_plain_d_node`) and `just_constructed`. Then the end of
    /// the spline (the first bond) gets the help point of the dimension: `ParameterEnd::new(false)` with
    /// `new_parameter(t)` in the parametric limits of the spline. Then slot 51 (`initialise_new_d_node`). The port has
    /// no internal help point dimension. With the help point before `just_constructed`, its `update_hp_cache` asks
    /// the application for the parameter with a null dimension pointer, which the original does not do. The port
    /// keeps no bit 0x200 of +228 (only the constraint loops read it). The fixed parameter is
    /// [`Self::make_fixed_bond_parameter`]: a t node with t nodes. With t nodes, a d node inside a set gets the bit 1
    /// of +296. O(n) in the p nodes of `g`.
    ///
    /// `gdb` measured the sequence of the two calls in `b3_comsol_spline`: `DCM2_r_pa_p` (0x789d00, from slot 51,
    /// `activate`, `set_root_number`, and `DCM2_rigid_set_g_root`), then `DCM2_p_node::fix`, then
    /// `make_parameter_bond`.
    ///
    /// In slot 51, `DCM2_r_pa_p` of the spline ([`crate::construct::spline_root`]) gives the root 1 at the two ends
    /// (measured).
    ///
    /// # Panics
    ///
    /// For the panics of the root of a spline in slot 51 (task B.3).
    fn make_implied_coincident(&mut self, g: Id<GNode>, cp: Id<GNode>, t: f64, d: Id<NodeList<DNode>>) {
        let limits = self.spline(g).limits;
        let tol = self.globals.resolutions.relative;
        let mut help = HelpParameter::new(false);
        help.new_parameter(t, limits, tol);
        let node = self.make_help_coincident(g, cp, help, d);
        let h = self.d_nodes[node].bonds[0];
        self.make_fixed_bond_parameter(h, 0);
        // `inside_set` (0x40b1b0: slot 263, then the member list of the set), then the bit 1 of +296 with
        // `use_t_nodes`.
        if self.within_set(node) && self.use_t_nodes(self.partition_of_d(node)) {
            self.d_nodes[node].flags |= 2;
        }
    }

    /// The COINCIDENT d node of the spline `g` and the point `cp` with an internal help point dimension that holds
    /// the help parameter `help` on the spline, at the head of the list `d`: the steps that `make_coincident`
    /// (0x9a0300) and `process_interp_dependent` (0x627ab0) share. O(1).
    ///
    /// The port makes the d node with no dimension (`construct_plain_d_node`) and `just_constructed`. Then the end of
    /// the spline (the first bond) gets the help parameter, and the source of the help point (the dimension +136)
    /// gets the same help parameter. Then slot 51 (`initialise_new_d_node`). Refer to
    /// [`Self::make_implied_coincident`] for the sequence.
    pub(crate) fn make_help_coincident(
        &mut self,
        g: Id<GNode>,
        cp: Id<GNode>,
        help: HelpParameter,
        d: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let node = self.construct_plain_d_node(g, cp, ConstraintKind::COINCIDENT, d);
        self.just_constructed(node);
        let data = &mut self.d_nodes[node].data;
        let mut end = ParameterEnd::new(false);
        end.help = help;
        data.help_point_source[0] = Some(help);
        data.parameters[0] = Some(end);
        data.help_points[0] = true;
        self.initialise_new_d_node(node);
        node
    }

    /// The internal path of `DCM2_dimension_data::update_hp_cache(end, a2)` (0x386960, decompiled lines 45 to 53) for
    /// the help parameter end `i` of `v`: a `DCM2_help_point_dimension` at the data +136 with a help point on the
    /// geometry of the end. Return `true` if the source has such a help point. O(1).
    ///
    /// Slot 20 (`dimension_point(null, g)`, 0x380800) gives `true` if the geometry of the end is a geometry of the
    /// source. Then with `a2` false, slot 20 (`dimension_point(help, g)`) calls `new_value` (slot 6 of the help
    /// parameter, 0x619c00): the base parameter (+120) of the end gets `parameter(true)` (slot 4) of the help point of
    /// the source. `store_in_cache` has no effect in the port. The source of the implied COINCIDENT of a clamped
    /// spline end ([`Self::make_implied_coincident`]) holds the help point of `new_parameter(t)`.
    ///
    /// With `a2` true, slot 21 (`set_dimension_point(help, g)`, the virtual thunk 0x3825d0 of 0x3808b0) calls slot 28
    /// of the help point of the source with the help point of the end: `DCM2_help_parameter::set_value(help)`
    /// (0x61aac0) is `set_value(parameter(true))` of the end ([`HelpParameter::set_value`]). The end does not change.
    ///
    /// `gdb` measured the first `re_evaluate` of `x2_comsol_spline`: `reset_locked_help` (0x389b40) calls this path 5
    /// times for each locked end, each time with `a2` false. The ends are the spline ends of the two implied COINCIDENT
    /// nodes of the CubicBezier, then of two such nodes of the second spline (interpretation from the addresses: the
    /// `InterpolationCurve`). The state 4 of `update_parametric_help_data` of the `InterpolationCurve` calls it with
    /// `a2` true for the two COINCIDENT nodes of the interior conditions (the help parameters are not locked): slot 28
    /// is 0x61aac0, the source keeps its base and the slots 0.0, and +72 goes from 3 to 2. The output of the d node
    /// (`DCM2_dimension_data::output`, 0x380020) also calls slot 21 for each end with a help object
    /// (`System::output_help_points`).
    pub(crate) fn help_point_source_update(&mut self, v: super::nodes::VNode, i: usize, a2: bool) -> bool {
        let state = self.globals.apply_state;
        let data = self.data_mut(v);
        let Some(source) = data.help_point_source[i].as_mut() else {
            return false;
        };
        let end = data.parameters[i]
            .as_mut()
            .expect("a help point of the source is on an end with a help parameter");
        if a2 {
            source.set_value(state, end.help.parameter(state, true));
        } else {
            end.help.base = source.parameter(state, true);
        }
        true
    }

    /// `DCM2_spline_g_node_data::create_parametric_dependence_bonds(D)` (0x98c6e0) of the spline `g`: each g node that
    /// depends on the spline (`stack_all_dependents`, 0x6074c0) gets a DEPENDENCE to each dependee of the spline that
    /// is not yet one of its dependees. O(b) in the bonds of the spline.
    ///
    /// # Panics
    ///
    /// If a g node depends on the spline: a DEPENDENCE bond (the types 15, 24, 43, and 66) with the spline as the
    /// dependee (the g node of the second bond). The walk and the new d nodes come with task B.3.
    fn create_parametric_dependence_bonds(&self, g: Id<GNode>) {
        let dependent = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let d = &self.d_nodes[self.bonds[h].d_node];
                dependence_type(d.kind) && self.bonds[d.bonds[0]].g_node != g
            });
        assert!(
            !dependent,
            "create_parametric_dependence_bonds (0x98c6e0) of a spline with a dependent comes with task B.3"
        );
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::test_app::{Shape, TestApp};
    use d3u::geom::Vec2;

    /// The cubic knots of `b3_comsol_spline`: the two ends are clamped.
    const CLAMPED: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    /// Uniform cubic knots: no end is clamped.
    const UNIFORM: [f64; 8] = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0];

    /// The model of `b3_comsol_spline` with the given knots, in its partition with the spline count 1. Return the
    /// system, the partition, the spline, and the four points.
    fn comsol(knots: &[f64]) -> (System<TestApp>, Id<Partition>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]].iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        s.fix(points[0]);
        s.fix(points[3]);
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 3,
            cp_n: 4,
            knots,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        assert!(s.partition());
        let p = s.partition_of(g);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        s.app.take_log();
        (s, p, g, points)
    }

    #[test]
    fn each_control_point_gets_a_dependence_on_the_spline() {
        let (mut s, p, g, points) = comsol(&UNIFORM);
        assert!(s.process_spline_g_nodes(p));
        assert!(s.app.take_log().is_empty());
        let list = s.partitions[p].system_dimensions;
        let d = nodes_of(&s.d_nodes, &s.d_lists, list);
        assert_eq!(d.len(), 4);
        // The head of the list is the last new node, and the creation numbers follow the control points.
        let numbers: Vec<_> = d.iter().map(|&x| s.d_nodes[x].creation_number).collect();
        let first = numbers[3];
        assert_eq!(numbers, [first + 3, first + 2, first + 1, first]);
        for (&x, &point) in d.iter().rev().zip(&points) {
            let node = &s.d_nodes[x];
            assert_eq!(node.kind, ConstraintKind::DEPENDENCE);
            assert_eq!((node.rows, node.flags, node.properties), (1, 0, 0));
            assert_eq!(s.bonds[node.bonds[0]].g_node, g, "the spline is the dependent");
            assert_eq!(
                s.bonds[node.bonds[1]].g_node, point,
                "the control point is the dependee"
            );
        }
        for (i, &point) in points.iter().enumerate() {
            assert_eq!(s.control_point(g, i), Some(point));
            assert!(s.spline(g).control_bonds[i].is_some());
        }
        assert_eq!(s.control_point_type(g), 2);
        // The base `satisfied` (0x40f150) gives true for a DEPENDENCE with no measure.
        for &x in &d {
            assert_eq!(
                s.d_satisfied_measure(x),
                crate::system::satisfied::SatisfiedMeasure::Measured
            );
            assert!(s.d_node_satisfied(x));
        }
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_repeated_control_point_shares_the_bond_of_its_first_info() {
        let (mut s, p, g, points) = comsol(&UNIFORM);
        s.spline_mut(g).control_nodes[2] = Some(points[0]);
        let list = s.partitions[p].system_dimensions;
        s.make_dependence_bonds(g, list);
        assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, list).len(), 3);
        let bonds = &s.spline(g).control_bonds;
        assert_eq!(bonds[2], bonds[0]);
        assert_eq!(s.control_point(g, 2), Some(points[0]));
    }

    #[test]
    fn the_clamped_ends_give_the_first_and_the_last_knot() {
        let (s, _, g, points) = comsol(&CLAMPED);
        assert_eq!(s.implied_first_coincidence(g), Some((points[0], 0.0)));
        assert_eq!(s.implied_last_coincidence(g), Some((points[3], 1.0)));
        let (s, _, g, _) = comsol(&UNIFORM);
        assert_eq!(s.implied_first_coincidence(g), None);
        assert_eq!(s.implied_last_coincidence(g), None);
    }

    #[test]
    fn a_knot_in_the_tolerance_clamps_an_end() {
        let (s, _, g, points) = comsol(&[0.0, 0.0, 0.0, 1.0e-16, 1.0, 1.0, 1.0, 1.0]);
        let tol = s.globals.resolutions.relative;
        assert_eq!(s.knot_tolerance(0.0), tol);
        assert_eq!(s.knot_tolerance(-1.0e9), 1.0e9 * tol);
        assert_eq!(s.implied_first_coincidence(g), Some((points[0], 0.0)));
        let (s, _, g, _) = comsol(&[0.0, 0.0, 0.0, 1.0e-12, 1.0, 1.0, 1.0, 1.0]);
        assert_eq!(s.implied_first_coincidence(g), None);
    }

    #[test]
    fn the_refresh_writes_the_control_points_into_the_curve() {
        let (mut s, p, g, _) = comsol(&UNIFORM);
        s.spline_mut(g).curve.points[1] = [9.0, 9.0, 1.0];
        assert!(s.process_spline_g_nodes(p));
        assert_eq!(s.spline(g).curve.points[1], [1.0, 2.0, 1.0]);
    }

    #[test]
    fn the_fixed_parameter_of_a_spline_coincident_gives_a_p_node_and_a_parameter_value() {
        // The steps of `make_implied_coincident` without slot 51, which stops in `DCM2_r_pa_p` of a spline.
        let (mut s, p, g, points) = comsol(&CLAMPED);
        let list = s.partitions[p].system_dimensions;
        let node = s.construct_plain_d_node(g, points[0], ConstraintKind::COINCIDENT, list);
        s.just_constructed(node);
        let limits = s.spline(g).limits;
        let mut end = crate::model::help_parameter::ParameterEnd::new(false);
        end.help.new_parameter(0.0, limits, s.globals.resolutions.relative);
        s.d_nodes[node].data.parameters[0] = Some(end);
        s.d_nodes[node].data.help_points[0] = true;
        let h = s.d_nodes[node].bonds[0];
        let pn = s.make_fixed_parameter(h, 0);
        assert_eq!(s.parametric(pn), g);
        assert_eq!(s.p_nodes.nodes[pn].fixed, crate::system::nodes::FixedState::FIXED);
        assert_eq!(s.d_nodes[node].flags & 0x30, 0x30);
        let heads: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .take(2)
            .map(|d| (s.d_nodes[d].kind.0, s.d_nodes[d].creation_number))
            .collect();
        let n = s.d_nodes[node].creation_number;
        assert_eq!(heads, vec![(46, n + 1), (6, n)]);
    }

    /// A fixed p node of a spline COINCIDENT at the start of the clamped spline, as in the test above. Return the
    /// system, the spline, the d node, and the p node.
    fn spline_p_node() -> (
        System<TestApp>,
        Id<GNode>,
        Id<crate::system::nodes::DNode>,
        Id<crate::system::p_node::PNode>,
    ) {
        let (mut s, p, g, points) = comsol(&CLAMPED);
        let list = s.partitions[p].system_dimensions;
        let node = s.construct_plain_d_node(g, points[0], ConstraintKind::COINCIDENT, list);
        s.just_constructed(node);
        let limits = s.spline(g).limits;
        let mut end = crate::model::help_parameter::ParameterEnd::new(false);
        end.help.new_parameter(0.0, limits, s.globals.resolutions.relative);
        s.d_nodes[node].data.parameters[0] = Some(end);
        s.d_nodes[node].data.help_points[0] = true;
        let h = s.d_nodes[node].bonds[0];
        let pn = s.make_fixed_parameter(h, 0);
        (s, g, node, pn)
    }

    #[test]
    fn the_p_node_of_a_spline_gets_the_status_12_if_its_parameter_does_not_move() {
        let (mut s, g, node, pn) = spline_p_node();
        s.globals.apply_state = crate::model::view::ApplyState(4);
        assert_eq!(s.find_pnodes(node), [Some(pn), None]);
        s.set_p_node_solved_status(g, false);
        assert_eq!(
            s.p_nodes.nodes[pn].s_status,
            [12, 16, 16],
            "the slot of the state 4 is slot 0"
        );
        s.check_p_node_solved_statuses(&[g]);
        // The jiggled parameter (slot 2 of the state 5) moves by more than the tolerance: the status 13.
        let end = s.d_nodes[node].data.parameters[0].as_mut().expect("the end");
        end.help.slots[2] = 1.0e-3;
        s.set_p_node_solved_status(g, false);
        assert_eq!(s.p_nodes.nodes[pn].s_status[0], 13);
        // A movement that is less than the tolerance (at least the parametric accuracy) gives 12 again.
        let end = s.d_nodes[node].data.parameters[0].as_mut().expect("the end");
        end.help.slots[2] = 1.0e-17;
        s.set_p_node_solved_status(g, false);
        assert_eq!(s.p_nodes.nodes[pn].s_status[0], 12);
        // A node with no p node list does not change.
        s.set_p_node_solved_status(node_of_point(&s, node), false);
        assert_eq!(s.p_nodes.nodes[pn].s_status[0], 12);
    }

    /// The g node of the second bond of `d`: the point of the COINCIDENT.
    fn node_of_point(s: &System<TestApp>, d: Id<crate::system::nodes::DNode>) -> Id<GNode> {
        s.bonds[s.d_nodes[d].bonds[1]].g_node
    }

    #[test]
    fn the_check_of_an_under_defined_p_node_reads_the_statuses_of_the_two_ends() {
        let (mut s, g, node, pn) = spline_p_node();
        s.d_nodes[node].data.parameters[0].as_mut().expect("the end").help.slots[2] = 1.0e-3;
        s.set_p_node_solved_status(g, false);
        assert_eq!(s.p_nodes.nodes[pn].s_status[0], 13);
        let ends = s.d_nodes[node].bonds.map(|h| s.bonds[h].g_node);
        // Two free ends with the status 13 and no other p node of an equal parameter: no change.
        for &x in &ends {
            s.g_nodes[x].s_status[0] = 13;
            s.g_nodes[x].fixed = crate::system::nodes::FixedState::FREE;
        }
        s.check_p_node_solved_statuses(&[g]);
        assert_eq!(s.p_nodes.nodes[pn].s_status[0], 13);
    }

    #[test]
    fn the_output_status_of_a_free_p_node_comes_from_its_d_node() {
        use crate::system::nodes::FixedState;
        let (mut s, g, node, pn) = spline_p_node();
        s.p_nodes.nodes[pn].status = 5;
        s.g_set_p_node_statuses(g);
        assert_eq!(s.p_nodes.nodes[pn].status, 5, "a fixed p node does not change");
        s.p_nodes.nodes[pn].fixed = FixedState::FREE;
        s.p_nodes.nodes[pn].s_status[0] = 12;
        s.d_nodes[node].s_status[0] = 11;
        s.g_set_p_node_statuses(g);
        assert_eq!(s.p_nodes.nodes[pn].status, 10, "the measured row");
        // An unknown d node status (17) does not change the p node.
        s.d_nodes[node].s_status[0] = 17;
        s.g_set_p_node_statuses(g);
        assert_eq!(s.p_nodes.nodes[pn].status, 10);
        // The output: no callback without the application bit, and none for an old status (+260 for `sel`, +252
        // else) that is the status.
        let _ = s.app.take_log();
        s.p_nodes.nodes[pn].previous_status = [1, 10];
        s.p_node_list_output_status(g, false);
        assert!(s.app.take_log().is_empty(), "no application bit");
        s.p_nodes.nodes[pn].flags |= crate::system::p_node::APPLICATION;
        s.p_node_list_output_status(g, true);
        assert!(s.app.take_log().is_empty(), "+260 is the status");
    }

    #[test]
    fn the_rows_of_set_p_node_statuses_follow_the_switch_of_the_original() {
        let (mut s, g, node, pn) = spline_p_node();
        s.p_nodes.nodes[pn].fixed = crate::system::nodes::FixedState::FREE;
        for (d_status, status) in [(0, 4), (2, 3), (6, 6), (7, 7), (9, 8), (10, 9), (15, 0)] {
            s.d_nodes[node].s_status[0] = d_status;
            s.g_set_p_node_statuses(g);
            assert_eq!(s.p_nodes.nodes[pn].status, status, "the d node status {d_status}");
        }
    }

    #[test]
    fn a_frozen_p_node_gets_the_status_2_for_a_solved_d_node() {
        let (mut s, g, node, pn) = spline_p_node();
        s.p_nodes.nodes[pn].fixed = crate::system::nodes::FixedState::FROZEN;
        s.d_nodes[node].s_status[0] = 13;
        s.g_set_p_node_statuses(g);
        assert_eq!(s.p_nodes.nodes[pn].status, 2);
    }

    /// An application p node sends `p_status` with the old status of the index of `sel` (+252 for `false`).
    #[test]
    fn the_p_status_callback_of_an_application_p_node() {
        let (mut s, g, _, pn) = spline_p_node();
        s.p_nodes.nodes[pn].flags |= crate::system::p_node::APPLICATION;
        s.p_nodes.nodes[pn].app = AppPtr::from_addr(20);
        s.p_nodes.nodes[pn].previous_status = [1, 2];
        s.p_nodes.nodes[pn].status = 10;
        let _ = s.app.take_log();
        s.p_node_list_output_status(g, false);
        assert_eq!(s.app.take_log(), vec!["p_status(1, 10, 20)".to_owned()]);
        // The same status sends nothing.
        s.p_nodes.nodes[pn].previous_status = [10, 2];
        s.p_node_list_output_status(g, false);
        assert!(s.app.take_log().is_empty());
    }

    /// The box flag scales the tolerance by L / (10 Lg), and the two equal help parameters do not differ.
    #[test]
    fn the_box_flag_of_values_differ_scales_the_tolerance() {
        let (s, _, _, pn) = spline_p_node();
        assert!(!s.p_node_values_differ(pn, true, crate::model::view::ApplyState(5)));
    }

    #[test]
    fn the_clamped_spline_of_comsol_gets_two_coincidents_with_the_root_1() {
        // Measured with gdb: DCM2_r_pa_p gives the root 1 at the two ends, and the list holds from the head the types
        // 46, 6, 46, and 6 with the creation numbers 9, 8, 7, and 6, then the four DEPENDENCE nodes.
        let (mut s, p, g, points) = comsol(&CLAMPED);
        assert!(s.process_spline_g_nodes(p));
        assert!(s.app.take_log().is_empty());
        let list = s.partitions[p].system_dimensions;
        let d = nodes_of(&s.d_nodes, &s.d_lists, list);
        let heads: Vec<_> = d
            .iter()
            .map(|&x| (s.d_nodes[x].kind.0, s.d_nodes[x].creation_number))
            .collect();
        let n = heads[3].1;
        assert_eq!(&heads[..4], &[(46, n + 3), (6, n + 2), (46, n + 1), (6, n)]);
        assert!(heads[4..].iter().all(|&(kind, _)| kind == 15));
        for (&x, (end, point)) in [d[3], d[1]].iter().zip([(0.0, points[0]), (1.0, points[3])]) {
            let node = &s.d_nodes[x];
            assert_eq!(s.bonds[node.bonds[1]].g_node, point);
            assert_eq!(s.bonds[node.bonds[0]].g_node, g);
            assert_eq!(node.data.roots, [1, 1]);
            assert_eq!(node.flags & 0x30, 0x30);
            let help = node.data.parameters[0].expect("a help parameter on the spline").help;
            assert_eq!(help.parameter(s.globals.apply_state, true).to_bits(), f64::to_bits(end));
        }
    }

    #[test]
    fn the_reset_of_a_locked_end_copies_the_help_point_of_the_source_and_sets_bit_0() {
        use crate::system::nodes::VNode;
        let (mut s, p, _, _) = comsol(&CLAMPED);
        assert!(s.process_spline_g_nodes(p));
        let list = s.partitions[p].system_dimensions;
        let last = nodes_of(&s.d_nodes, &s.d_lists, list)[1];
        let data = &mut s.d_nodes[last].data;
        let source = data.help_point_source[0].expect("the source holds the help point of the spline end");
        assert_eq!(source.base.to_bits(), 1.0_f64.to_bits());
        assert_eq!(data.help_point_source[1], None);
        let end = data.parameters[0].as_mut().expect("a help parameter on the spline");
        assert!(end.help.locked());
        assert_eq!(end.mask & 1, 0);
        end.help.base = 0.5;
        s.reset_all_locked_help(VNode::D(last));
        let end = s.d_nodes[last].data.parameters[0].expect("a help parameter on the spline");
        assert_eq!(end.help.base.to_bits(), 1.0_f64.to_bits());
        assert_eq!(end.mask & 1, 1);
        assert!(s.app.take_log().is_empty(), "the internal path calls no callback");
        // An end with no help point in the source takes the other path.
        assert!(!s.help_point_source_update(VNode::D(last), 1, false));
    }

    #[test]
    fn the_store_into_a_help_point_source_sets_the_value_of_the_source_from_the_end() {
        // `set_dimension_point` (0x3808b0) and `DCM2_help_parameter::set_value(help)` (0x61aac0): the slot of the
        // state of the source gets the parameter of the end, and the end does not change.
        use crate::system::nodes::VNode;
        let (mut s, p, _, _) = comsol(&CLAMPED);
        assert!(s.process_spline_g_nodes(p));
        let list = s.partitions[p].system_dimensions;
        let last = nodes_of(&s.d_nodes, &s.d_lists, list)[1];
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let state = s.globals.apply_state;
        let end = s.d_nodes[last].data.parameters[0]
            .as_mut()
            .expect("a help parameter on the spline");
        end.help.base = 0.5;
        let before = *end;
        assert!(s.help_point_source_update(VNode::D(last), 0, true));
        let data = &s.d_nodes[last].data;
        let source = data.help_point_source[0].expect("the source holds the help point of the spline end");
        assert_eq!(source.base.to_bits(), 1.0_f64.to_bits());
        assert_eq!(source.parameter(state, true).to_bits(), 0.5_f64.to_bits());
        assert_eq!(source.reset_state, 2);
        assert_eq!(data.parameters[0], Some(before));
    }

    #[test]
    fn a_partition_with_no_spline_count_does_nothing() {
        let (mut s, p, _, _) = comsol(&CLAMPED);
        s.partitions[p].global_data.splines = 0;
        assert!(!s.process_spline_g_nodes(p));
        let list = s.partitions[p].system_dimensions;
        assert!(nodes_of(&s.d_nodes, &s.d_lists, list).is_empty());
    }

    #[test]
    fn the_clean_up_loops_put_the_members_at_the_position_of_the_set_in_their_sequence() {
        let (mut s, p, g, _) = comsol(&UNIFORM);
        s.fix(g);
        assert!(s.process_spline_g_nodes(p));
        let unknown = s.partitions[p].unknown;
        let before = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        let set = before[0];
        let members = s.set_members(set);
        s.clean_up_g_lists(unknown);
        let after = nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert!(!s.g_nodes.contains(set));
        // The set is the head of the unknown list: its members take its position, in the sequence of the member
        // list, and the other nodes keep their sequence after them.
        assert_eq!(after[..members.len()], members[..]);
        let rest: Vec<_> = before[1..].iter().copied().filter(|&x| s.g_nodes.contains(x)).collect();
        assert_eq!(after[members.len()..], rest[..]);
    }

    #[test]
    fn the_node_mover_of_a_set_member_moves_the_set() {
        use crate::model::list::NodeList;
        use crate::system::check_d_node::NodeMover;
        let (mut s, p, g, _) = comsol(&UNIFORM);
        s.fix(g);
        assert!(s.process_spline_g_nodes(p));
        let unknown = s.partitions[p].unknown;
        let set = nodes_of(&s.g_nodes, &s.g_lists, unknown)[0];
        let members = s.set_members(set);
        let member = members[1];
        let target = s.g_lists.insert(NodeList::new());
        let mut mover = NodeMover::new(member, target);
        s.mover_move(&mut mover);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, target), vec![set]);
        assert_eq!(s.set_members(set), members);
        s.mover_move_back(&mut mover);
        assert!(nodes_of(&s.g_nodes, &s.g_lists, target).is_empty());
        assert!(nodes_of(&s.g_nodes, &s.g_lists, unknown).contains(&set));
        assert_eq!(s.set_members(set), members);
    }

    #[test]
    fn a_fixed_spline_goes_into_an_internal_rigid_set_with_its_control_points() {
        let (mut s, p, g, points) = comsol(&UNIFORM);
        s.fix(g);
        s.app.take_log();
        assert!(s.process_spline_g_nodes(p));
        assert_eq!(s.app.take_log(), Vec::<String>::new());
        let unknown = s.partitions[p].unknown;
        let set = nodes_of(&s.g_nodes, &s.g_lists, unknown)[0];
        assert!(s.is_app_set(set) && s.system_node(set) && s.app_set_data(set).byte_608);
        // `add_to_set` puts each node at the head of the member list: the spline first, then the control points.
        let mut expected = points.clone();
        expected.reverse();
        expected.push(g);
        assert_eq!(s.set_members(set), expected);
        assert_eq!(s.app_set_data(set).fixed_members, 3);
        // Each DEPENDENCE has its two ends in the set, with no frozen node: the state 0 gives the status 14.
        let list = s.partitions[p].system_dimensions;
        for d in nodes_of(&s.d_nodes, &s.d_lists, list) {
            assert_eq!(s.d_status(d), 14);
            assert_eq!(s.d_nodes[d].flags & 2, 2);
            assert!(s.bonds[s.d_nodes[d].bonds[0]].passive);
        }
        // The clean up puts each member, from the head of the member list, at the head of the list of the set. The
        // loops of `clean_up_nodes` then reverse the sequence again.
        s.clean_up_set(set);
        assert!(!s.g_nodes.contains(set));
        expected.reverse();
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown)[..5], expected[..]);
        assert_eq!(s.my_set(g), None);
    }

    /// A spline of the type `rigidity` with four control vectors in its partition with the spline count 1.
    fn vectors(rigidity: i32) -> (System<TestApp>, Id<Partition>, Id<GNode>) {
        let vectors = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]];
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let data = SplineInput {
            mask: 0x5c7,
            given: KNOT_VECTOR | crate::system::spline::bits::CP_VECTORS,
            rigidity,
            degree: 3,
            cp_n: 4,
            knots: &CLAMPED,
            cp_vectors: &vectors,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        assert!(s.partition());
        let p = s.partition_of(g);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        (s, p, g)
    }

    #[test]
    fn a_fixed_rigid_spline_with_control_vectors_makes_a_set_of_one_member() {
        let (mut s, p, g) = vectors(0);
        s.fix(g);
        assert_eq!(s.control_point_type(g), 0);
        assert!(s.process_spline_g_nodes(p));
        let set = s.my_set(g).expect("the internal set of the spline");
        assert_eq!(s.set_members(set), [g]);
        assert!(nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions).is_empty());
    }

    #[test]
    fn a_free_flexible_spline_with_control_vectors_gets_internal_points() {
        let (mut s, p, g) = vectors(3);
        assert!(s.process_spline_g_nodes(p));
        let n = s.spline(g).control_nodes.len();
        for i in 0..n {
            let cp = s.control_point(g, i).expect("an internal control point");
            assert!(s.geometry_internal(cp));
            assert_eq!(s.g_nodes[cp].fixed, FixedState::FREE);
            let [wx, wy, w] = s.spline(g).curve.points[i];
            assert_eq!(
                s.cached_value(cp),
                Some(GeometryValue::Point {
                    position: Vec2::new(wx / w, wy / w)
                })
            );
            assert!(s.spline(g).control_bonds[i].is_some());
        }
    }

    #[test]
    fn the_shape_changes_of_a_drag_change_nothing_with_no_shape_changer() {
        let (mut s, p, _, _) = comsol(&UNIFORM);
        s.partitions[p].last_command = 4;
        assert!(s.process_spline_g_nodes(p));
        assert!(s.app.take_log().iter().all(|line| !line.starts_with("spline_update")));
    }
}
