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
//! `gdb` measured the system dimension list of `b3_comsol_spline` after the first `process_spline_g_nodes`, from the
//! head: PARAMETER_VALUE (46, creation 9), COINCIDENT (6, creation 8, flags +296 = 0x30), PARAMETER_VALUE (7),
//! COINCIDENT (6), then the four DEPENDENCE nodes with the creation numbers 5, 4, 3, and 2 (rows 1, +296 = 0, and the
//! bit 0x200 of +228). The DEPENDENCE of the creation number 2 goes to the control point 1. The fast spline solver
//! (+384) stays null.

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};

/// The type bits of a set geometry (0x4000380): `process_splines` walks the members of such a node (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The `DCM_bs_rigidity` values of a rigid spline and of a uni-scalable spline.
const RIGID: i32 = 0;
/// `DCM_BS_RIGIDITY_UNI_SCALABLE`
const UNI_SCALABLE: i32 = 2;

/// The d node types of `DCM2_d_node::dependent` and `dependee` (0x795270, 0x7952b0): 15, and 24 plus the bits of
/// 0x40080000001 (24, 55, and 66).
const fn dependence_type(kind: ConstraintKind) -> bool {
    matches!(kind.0, 15 | 24 | 55 | 66)
}

/// The four stacks of `process_splines_wrt_sets` (0x9a3270): the rigidity of `process_spline_and_set_stack`
/// (0x9a1ad0) for each stack.
const STACKS: [&str; 4] = ["RIGID", "SCALABLE", "UNI_SCALABLE", "BI_SCALABLE"];

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::process_spline_g_nodes()` (0x9a3d80) on the partition `p`. O(s n) for s splines with
    /// n control points, plus the bonds of the control points.
    ///
    /// With the spline count of the global data (+28) at 0, the result is `false`. Else `process_splines(unknown,
    /// unknown, system dimension list)`, `debug_plot` (no effect), and `process_splines_wrt_sets(unknown, system
    /// dimension list)`, and the result is `true`. The last commands 4 and 7 (+2800) also call
    /// `apply_spline_shape_changes` (0x9898f0) before and after.
    ///
    /// # Panics
    ///
    /// For the last commands 4 and 7 (`apply_spline_shape_changes`, task B.3), and for the stops of
    /// [`Self::process_spline`] and [`Self::process_splines_wrt_sets`].
    pub(crate) fn process_spline_g_nodes(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.splines == 0 {
            return false;
        }
        assert!(
            !matches!(self.partitions[p].last_command, 4 | 7),
            "apply_spline_shape_changes (0x9898f0) in process_spline_g_nodes (0x9a3d80) comes with task B.3"
        );
        let (unknown, system) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        self.process_splines(unknown, unknown, system);
        self.process_splines_wrt_sets(unknown, system);
        true
    }

    /// `process_splines(a1, a2, D)` (0x9a1a30): [`Self::process_spline`] on each spline of the list `a1`, from the
    /// head, with the list `a2` and the d node list `d`. A node with a set type bit (0x4000380) walks its member list
    /// (slot 26). O(s n) for s splines with n control points.
    ///
    /// # Panics
    ///
    /// For a set node: the port has no member list (task B.5).
    fn process_splines(&mut self, a1: Id<NodeList<GNode>>, a2: Id<NodeList<GNode>>, d: Id<NodeList<DNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, a1) {
            let geometry = self.geometry(g);
            if geometry.kind == GeometryKind::SPLINE {
                self.process_spline(g, a2, d);
            } else {
                assert!(
                    geometry.type_bit & SET_TYPE_BITS == 0,
                    "the members of a set in process_splines (0x9a1a30) come with task B.5"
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
            let original = self.split_original(cp);
            let keep = !self.system_node(original);
            self.spline_mut(g).control_nodes[i] = keep.then_some(original);
        }
    }

    /// `DCM2_spline_g_node_data::process_spline(a1, D)` (0x9a07a0) of the spline `g`. O(n²) in the n control points
    /// (the search for a repeated control point), plus the bonds of the control points.
    ///
    /// The steps for a spline with the dependence `CP`, not in a rigid set, and with no t node:
    ///
    /// 1. The fast spline solver of the last call (+384) is deleted. The port never makes one.
    /// 2. With the mask bit `CP_G_NODES`: each control g node that has no DEPENDENCE gets one, in the sequence of the
    ///    array (refer to [`Self::make_control_point_dependence`]). A repeated control g node gets the bond of its
    ///    first info. A `DCM2_flag` marks the nodes during the loop.
    /// 3. The loop over the control points stops at the first null control point for the control point type 0, and for
    ///    the type 1 after the index 0. Else a null control point gets a new internal point g node (task B.3). A spline
    ///    with control vectors has only null control points.
    /// 4. `internal_refresh(true)` (refer to [`Self::internal_refresh_spline`]), then
    ///    [`Self::add_implied_control_point_cois`].
    /// 5. `add_internal_interpolation_conditions` (0x99fbe0) and `order_interpolation_conditions` (0x98c950) act only
    ///    on the interpolation conditions (+344): the port stops for the dependence `INTERP` and for a spline with
    ///    conditions. `create_cp_dependence_bonds`
    ///    (0x99ff70) returns for the dependence `CP`. Then [`Self::create_parametric_dependence_bonds`] and
    ///    `create_fast_spline_solver` (0x98f360): `spline_attributes_ok` (0x9abd00) is false for the dependence `CP`
    ///    (slot 52, `an_interp_dependent_spline`), thus +384 stays null (measured in `b3_comsol_spline`). For the
    ///    dependence `INTERP`, +384 is not null: `gdb` measured a fast solver on the `InterpolationCurve` of
    ///    `x2_comsol_spline` in `apply_shape_change` (0x99b250).
    ///
    /// # Panics
    ///
    /// For the dependence `INTERP`, for a spline in a rigid set or with t nodes, for a periodic spline, for a null
    /// control point, and for the stops of the called functions (task B.3).
    fn process_spline(&mut self, g: Id<GNode>, _a1: Id<NodeList<GNode>>, d: Id<NodeList<DNode>>) {
        let p = self.partition_of(g);
        let spline = self.spline(g);
        let (mask, dependence, limited) = (spline.mask, spline.dependence, spline.limits.limited);
        let cp_type = self.control_point_type(g);
        assert!(
            dependence != 1,
            "process_spline (0x9a07a0) of a spline with the dependence INTERP comes with task B.3"
        );
        assert!(
            spline.conditions.is_empty(),
            "add_internal_interpolation_conditions (0x99fbe0) in process_spline (0x9a07a0) comes with task B.3"
        );
        assert!(
            !self.use_t_nodes(p),
            "process_spline (0x9a07a0) with t nodes comes with task B.3"
        );
        assert!(
            limited,
            "process_spline (0x9a07a0) of a periodic spline comes with task B.3"
        );
        if mask & super::spline::bits::CP_G_NODES != 0 {
            self.make_dependence_bonds(g, d);
        }
        let n = self.spline(g).control_nodes.len();
        for i in 0..n {
            if self.control_point(g, i).is_some() {
                continue;
            }
            // The loop stops at the first null control point for the type 0, and for the type 1 after the index 0.
            if cp_type == 0 || (cp_type == 1 && i > 0) {
                break;
            }
            panic!(
                "the internal control point {i} of process_spline (0x9a07a0) with the control point type {cp_type} \
                 comes with task B.3"
            );
        }
        self.internal_refresh_spline(g);
        self.add_implied_control_point_cois(g, d);
        self.create_parametric_dependence_bonds(g);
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

    /// `DCM2_spline_g_node_data::control_point_type()` (0x98c390) of the spline `g`: 2 if the spline has a free
    /// control point, else 1 if a COINCIDENT bond goes to a spline, else 0. O(n + b) for n control points and b
    /// bonds.
    ///
    /// 1. A spline that is not rigid (`+36` is not 0) and not in a rigid set gives 2 if it is not fixed (+140).
    /// 2. The interpolation conditions (+344) can give 2: the port stops for a spline with conditions.
    /// 3. With the mask bit `CP_G_NODES`, a control point that is not null gives 2.
    /// 4. Each bond of the spline: a COINCIDENT to a spline that is not rigid and not fixed gives 2, and to each other
    ///    spline the result 1. The star types 40, 42, 62, 64, 73, 75, 76, 77, and 80 to a spline give 2.
    ///
    /// # Panics
    ///
    /// For a bond of a star type of step 4 (`star_partner`, task B.3), and for a rigid or fixed spline with
    /// interpolation conditions (step 2, task B.3).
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
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if kind == ConstraintKind::COINCIDENT {
                let other = self.other_node(h);
                if self.geometry(other).kind == GeometryKind::SPLINE {
                    if self.spline(other).rigidity != RIGID && self.g_nodes[other].fixed != FixedState::FIXED {
                        return 2;
                    }
                    result = 1;
                }
            } else {
                let star = kind.0.checked_sub(40).is_some_and(|v| {
                    v <= 0x28 && ((1_u64 << v) & 0x13A_0000_0000 != 0 || (1_u64 << v) & 0x140_0005 != 0)
                });
                assert!(
                    !star,
                    "star_partner of the type {} in control_point_type (0x98c390) comes with task B.3",
                    kind.0
                );
            }
        }
        result
    }

    /// `DCM2_spline_g_node_data::internal_refresh(true)` (0x98f410) of the spline `g`: each control point that is not
    /// null writes its value (slot 169, `value(true)`) into the curve with `spline_update_control_point` (slot 145).
    /// O(n) in the control points.
    ///
    /// The dependence `INTERP` takes a different path (`set_from_previous`, then slot 21). A spline in a scalable set
    /// reads the child of each control point in the set (`find_child_in_given_set`): the port has no set.
    fn internal_refresh_spline(&mut self, g: Id<GNode>) {
        let view = self.bond_globals().view;
        for i in 0..self.spline(g).control_nodes.len() {
            if let Some(cp) = self.control_point(g, i) {
                let v = self.bond_geometry(cp).value(&view);
                self.spline_update_control_point(g, i, [v.x, v.y]);
            }
        }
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
    /// [`Self::make_fixed_parameter`]. The test of `inside_set` that follows changes nothing, because the port has no
    /// set. O(n) in the p nodes of `g`.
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
        let node = self.construct_plain_d_node(g, cp, ConstraintKind::COINCIDENT, d);
        self.just_constructed(node);
        let limits = self.spline(g).limits;
        let tol = self.globals.resolutions.relative;
        let data = &mut self.d_nodes[node].data;
        let mut end = crate::model::help_parameter::ParameterEnd::new(false);
        end.help.new_parameter(t, limits, tol);
        data.help_point_source[0] = Some(end.help);
        data.parameters[0] = Some(end);
        data.help_points[0] = true;
        self.initialise_new_d_node(node);
        let h = self.d_nodes[node].bonds[0];
        self.make_fixed_parameter(h, 0);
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
    /// `gdb` measured the first `re_evaluate` of `x2_comsol_spline`: `reset_locked_help` (0x389b40) calls this path 5
    /// times for each locked end, each time with `a2` false. The ends are the spline ends of the two implied COINCIDENT
    /// nodes of the CubicBezier, then of two such nodes of the second spline (interpretation from the addresses: the
    /// `InterpolationCurve`).
    ///
    /// # Panics
    ///
    /// For `a2` true: `set_dimension_point` (slot 21, 0x3808b0) calls slot 28 of the help point of the source (task
    /// B.3).
    pub(crate) fn help_point_source_update(&mut self, v: super::nodes::VNode, i: usize, a2: bool) -> bool {
        let state = self.globals.apply_state;
        let data = self.data_mut(v);
        let Some(source) = data.help_point_source[i] else {
            return false;
        };
        assert!(
            !a2,
            "set_dimension_point (0x3808b0) of a help point dimension in update_hp_cache (0x386960) comes with task B.3"
        );
        let end = data.parameters[i]
            .as_mut()
            .expect("a help point of the source is on an end with a help parameter");
        end.help.base = source.parameter(state, true);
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

    /// `process_splines_wrt_sets(list, D)` (0x9a3270): put each spline of `list` into one of four stacks, then
    /// `process_spline_and_set_stack` (0x9a1ad0) on each stack. O(s) in the splines.
    ///
    /// A spline in a set goes into the stack of the type of the set. A spline with no set goes into the stack
    /// `RIGID` if it is rigid, fixed (+140 is 0), or with fixed offsets (the port has no offset list, +192), or with
    /// the bit 3 of +492. Else a `SCALABLE`, `UNI_SCALABLE`, or `BI_SCALABLE` spline goes into its stack. A `FLEXIBLE`
    /// spline goes into no stack. An empty stack returns at once.
    ///
    /// # Panics
    ///
    /// For a stack that is not empty: `process_spline_and_set_stack` comes with task B.3.
    fn process_splines_wrt_sets(&self, list: Id<NodeList<GNode>>, _d: Id<NodeList<DNode>>) {
        let mut stacks = [0_usize; 4];
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).kind != GeometryKind::SPLINE {
                continue;
            }
            let rigidity = self.spline(g).rigidity;
            let node = &self.g_nodes[g];
            let stack = if rigidity == RIGID || node.fixed == FixedState::FIXED || node.flags_492 & 8 != 0 {
                Some(0)
            } else {
                match rigidity {
                    1 => Some(1),
                    UNI_SCALABLE => Some(2),
                    4 => Some(3),
                    _ => None,
                }
            };
            if let Some(k) = stack {
                stacks[k] += 1;
            }
        }
        for (count, name) in stacks.iter().zip(STACKS) {
            assert!(
                *count == 0,
                "process_spline_and_set_stack (0x9a1ad0) with the rigidity {name} comes with task B.3"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::test_app::{Shape, TestApp};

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
    #[should_panic(expected = "DCM2_p_node::check_solved_status of an under-defined p node (0xb4b560)")]
    fn the_check_of_an_under_defined_p_node_stops() {
        let (mut s, g, node, pn) = spline_p_node();
        s.d_nodes[node].data.parameters[0].as_mut().expect("the end").help.slots[2] = 1.0e-3;
        s.set_p_node_solved_status(g, false);
        assert_eq!(s.p_nodes.nodes[pn].s_status[0], 13);
        s.check_p_node_solved_statuses(&[g]);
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
    #[should_panic(expected = "set_p_node_statuses with the d node status 0 and the fixed state 2")]
    fn a_row_of_set_p_node_statuses_that_no_scenario_reaches_stops() {
        let (mut s, g, node, pn) = spline_p_node();
        s.p_nodes.nodes[pn].fixed = crate::system::nodes::FixedState::FREE;
        s.d_nodes[node].s_status[0] = 0;
        s.g_set_p_node_statuses(g);
    }

    #[test]
    #[should_panic(expected = "set_p_node_statuses with the d node status 13 and the fixed state 1")]
    fn a_frozen_p_node_in_set_p_node_statuses_stops() {
        let (mut s, g, node, pn) = spline_p_node();
        s.p_nodes.nodes[pn].fixed = crate::system::nodes::FixedState::FROZEN;
        s.d_nodes[node].s_status[0] = 13;
        s.g_set_p_node_statuses(g);
    }

    #[test]
    #[should_panic(expected = "the p_status callback of DCM2_p_node_list::output_status")]
    fn the_p_status_callback_of_an_application_p_node_stops() {
        let (mut s, g, _, pn) = spline_p_node();
        s.p_nodes.nodes[pn].flags |= crate::system::p_node::APPLICATION;
        s.p_nodes.nodes[pn].app = AppPtr::from_addr(20);
        s.p_nodes.nodes[pn].previous_status = [1, 2];
        s.p_node_list_output_status(g, false);
    }

    #[test]
    #[should_panic(expected = "the scale L / (10 Lg) of the tolerance of DCM2_p_node::values_differ")]
    fn the_box_flag_of_values_differ_stops() {
        let (s, _, _, pn) = spline_p_node();
        let _ = s.p_node_values_differ(pn, true, crate::model::view::ApplyState(5));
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
    #[should_panic(expected = "set_dimension_point (0x3808b0)")]
    fn the_store_into_a_help_point_source_stops() {
        use crate::system::nodes::VNode;
        let (mut s, p, _, _) = comsol(&CLAMPED);
        assert!(s.process_spline_g_nodes(p));
        let list = s.partitions[p].system_dimensions;
        let last = nodes_of(&s.d_nodes, &s.d_lists, list)[1];
        s.help_point_source_update(VNode::D(last), 0, true);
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
    #[should_panic(expected = "process_spline_and_set_stack (0x9a1ad0) with the rigidity RIGID")]
    fn a_fixed_spline_goes_into_the_rigid_stack() {
        let (mut s, p, g, _) = comsol(&UNIFORM);
        s.fix(g);
        s.process_spline_g_nodes(p);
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
    #[should_panic(expected = "process_spline_and_set_stack (0x9a1ad0) with the rigidity RIGID")]
    fn a_fixed_rigid_spline_with_control_vectors_makes_no_node() {
        let (mut s, p, g) = vectors(0);
        s.fix(g);
        assert_eq!(s.control_point_type(g), 0);
        s.process_spline_g_nodes(p);
    }

    #[test]
    #[should_panic(
        expected = "the internal control point 0 of process_spline (0x9a07a0) with the control point type 2"
    )]
    fn a_free_flexible_spline_with_control_vectors_needs_internal_points() {
        let (mut s, p, _) = vectors(3);
        s.process_spline_g_nodes(p);
    }

    #[test]
    #[should_panic(expected = "apply_spline_shape_changes (0x9898f0)")]
    fn the_shape_changes_of_a_drag_stop() {
        let (mut s, p, _, _) = comsol(&UNIFORM);
        s.partitions[p].last_command = 4;
        s.process_spline_g_nodes(p);
    }
}
