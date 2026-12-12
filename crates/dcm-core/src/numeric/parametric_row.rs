//! `DCM2_parametric_row` (vtable 0xdeb0a0, constructor 0x6e02d0): the row of a d node with an end on a parametric
//! geometry, and its help parameters `DCM2_subdiagram_parameter` (vtable 0xd99d70, constructor 0xacf030) with their
//! `DCM2_numeric_parameter` (0x70 bytes, constructor 0x74f680).
//!
//! The row has one dimension row (the measure at the contact points of the two help parameters) and one more row for
//! each help parameter that `allocate_parameter_row` (0xacf5b0) accepts. Each help parameter of an alias parametric
//! end (an ellipse) is an unknown of the subdiagram (`allocate_variable`, 0xacf770), with the column after the
//! unknowns of the members.
//!
//! # The measured path (`gdb` in the generated CAD model of seed 11949)
//!
//! The COINCIDENT 5 of the point 4 and the ellipse 2 goes through `special_parametric_row`, which gives 0, to the
//! constructor. Each of the four `resolvable` calls of the run then calls, in this order:
//!
//! 1. `make_subdiagram_parameters`: two `DCM2_subdiagram_parameter`s, two `allocate_parameter_row`s, and
//!    `initialise_parameters` of the first one, with two `set_value`s. Then `process_fixed_end_tangent`.
//! 2. `verify_row_numbers` (from `DCM2_subdiagram::verify_row_numbers`) and `type` (slot 52, 11).
//! 3. `allocate_variables` with one `allocate_variable` (the ellipse end).
//! 4. `n_numeric_parameters` and `numeric_parameter` (`DCM2_subdiagram_state_cache::save_parameters`).
//! 5. `correct_jiggle_sign` and `update_variables` (`jiggle_and_restart` and `modify_geometries`).
//! 6. `write_derivative` (`matrix_rank`), with `dm_parametric_derivatives`, `write_parameter_derivative`, and
//!    `write_2nd_parameter_row_derivatives` with `parametric_derivative`.
//! 7. `reset_variables` (the end of `resolvable`) and the destructor.
//!
//! The other seeds of that class (12361, 6196, 869, 7326, 13618, 1914) also call `write_residual`,
//! `dm_parametric_residual`, `solved`, `check_step`, and `post_iteration_check`, and some the second derivatives of
//! `minimise` (`dm_parametric_2nd_derivatives`).

use dcm_frustum::app::Application;

use super::children::Record;
use super::process::MatrixRow;
use super::subdiagram::Subdiagram;
use crate::construct::ellipse_near::dimension_point_without_help;
use crate::construct::spline_root::PN_DEFAULT;
use crate::model::arena::Id;
use crate::model::help_parameter::ParametricLimits;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::spline::BsCurve;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The type of a parametric row: slot 52 (`DCM2_parametric_row::type`, 0x6cee90) gives 11.
pub const PARAMETRIC_ROW_TYPE: i32 = 11;

/// The number of rows that the base constructor `DCM2_matrix_row(v, first, list, flags, 3)` (0x6da2b0) gives to the
/// v record (`set_nrows(3)`).
const BASE_ROWS: usize = 3;

/// The fixed status 1 of a numeric parameter (`DCM2_num_par_fixed`, +52): the parameter is fixed.
pub const PARAMETER_FIXED: i32 = 1;

/// The fixed status 2 of a numeric parameter (+52): the parameter is fixed during the solve.
pub const PARAMETER_FIXED_DURING_SOLVE: i32 = 2;

/// The discontinuity side 2 (`DCM_pn_discon_side`): no side.
pub const NO_DISCON_SIDE: i32 = 2;

/// A `DCM2_numeric_parameter` (0x70 bytes): the value of a help parameter in a numeric solve.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct NumericParameter {
    /// The value (+8): `set_value` (0x74f6f0) writes it
    pub value: f64,
    /// The byte +16: `DCM2_dimension_data::unmapped(g)` (0x384bd0) of the end
    pub unmapped: bool,
    /// The discontinuity side (+20): slot 10 of the dimension data, `pn_discon_side(g)` (0x382930)
    pub side: i32,
    /// The byte +24: the parameter is locked at a discontinuity (`set_locked_dcon`, 0x74fa20)
    pub locked: bool,
    /// The byte +48 (`allow_fixed`, 0x74f750): `DCM2_mr_util::allow_parameter_to_be_fixed` (0x71f750)
    pub allow_fixed: bool,
    /// The fixed status (+52, `DCM2_num_par_fixed`): 0 free, 1 fixed ([`PARAMETER_FIXED`]), 2 fixed during the solve
    pub fixed: i32,
    /// The column of the unknown (+88): −1 with no unknown, −2 for an auxiliary freedom
    pub column: i32,
    /// The dword +92: the limit (1 for the lower, 2 for the upper) of a parameter that is fixed during the solve
    /// (`post_iteration_check`, 0xacf8f0, writes it, and `update_variables`, 0xace960, reads it)
    pub limit: i32,
}

impl NumericParameter {
    /// `DCM2_numeric_parameter(g, fixed, allow_fixed, unmapped, side)` (0x74f680): the value 0.0, the column −1, and
    /// the fixed status 1 if `fixed`, else 0. O(1).
    #[must_use]
    pub const fn new(fixed: bool, allow_fixed: bool, unmapped: bool, side: i32) -> Self {
        Self {
            value: 0.0,
            unmapped,
            side,
            locked: false,
            allow_fixed,
            fixed: if fixed { PARAMETER_FIXED } else { 0 },
            column: -1,
            limit: 0,
        }
    }

    /// `DCM2_numeric_parameter::fixed_or_fixed_during_solve()` (0x74f710): the status is 1 or 2. O(1).
    #[must_use]
    pub const fn fixed_or_fixed_during_solve(&self) -> bool {
        matches!(self.fixed, PARAMETER_FIXED | PARAMETER_FIXED_DURING_SOLVE)
    }
}

/// A `DCM2_subdiagram_parameter` (0x58 bytes): a help parameter of a parametric row.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SubdiagramParameter {
    /// The bond (+32): the h node of the end
    pub bond: Id<Bond>,
    /// The g node of the end (+40)
    pub g: Id<GNode>,
    /// The record of the end (+24, `DCM2_subdiagram::numeric_geom`)
    pub record: Record,
    /// The end of the dimension data of the d node (+56): 0 for the first bond of the d node (+120), 1 for its pair
    pub end: usize,
    /// The byte +72: `DCM2_g_node::an_alias_parametric` of the end
    pub alias: bool,
    /// The byte +73: a temporary t node (`DCM2_subdiagram::temporary_t_node`). The port has no t node.
    pub temporary_t: bool,
    /// The numeric parameter (+80)
    pub numeric: NumericParameter,
}

impl SubdiagramParameter {
    /// `DCM2_subdiagram_parameter::allocate_parameter_row()` (0xacf5b0). Without `use_t_nodes` (`t_nodes`): the fixed
    /// status of the numeric parameter is not 1. With it: the byte +72 (the end is an alias parametric), because the
    /// port has no t node at +48 and no t node at the bond (+80, refer to `make_subdiagram_parameter`). O(1).
    #[must_use]
    pub const fn allocate_parameter_row(&self, t_nodes: bool) -> bool {
        if t_nodes {
            return self.alias;
        }
        self.numeric.fixed != PARAMETER_FIXED
    }

    /// `DCM2_subdiagram_parameter::write_row()` (0xacf650): slot 2 of the object +64, which is
    /// `DCM2_evaluation_row_write_permissions::is_row_writable` (0xace4c0): the byte +73, or with no t node (+48) a
    /// fixed status other than 1. O(1).
    #[must_use]
    pub const fn write_row(&self) -> bool {
        self.temporary_t || self.numeric.fixed != PARAMETER_FIXED
    }
}

/// A `DCM2_parametric_row` (vtable 0xdeb0a0): the fields after the `DCM2_dimension_row` (+72 is the d node).
#[derive(Clone, PartialEq, Debug)]
pub struct ParametricRow {
    /// The d node (+72)
    pub d: Id<DNode>,
    /// The two help parameters: the first (+80) of the first bond of the d node, the second (+88) of its pair
    pub parameters: [SubdiagramParameter; 2],
    /// The byte +96: `process_fixed_end_tangent` (0x6ded60) found a valid fixed end tangent
    pub fixed_end_tangent: bool,
    /// The byte +97: `verify_row_numbers` (0x6d6430) fixed the second parameter
    pub byte_97: bool,
    /// The byte +98: `DCM2_subdiagram::zero_curvature_line_tangent` (0xac5db0)
    pub zero_curvature: bool,
    /// The number of rows (+64)
    pub count: usize,
}

impl ParametricRow {
    /// `DCM2_parametric_row::n_numeric_parameters()` (0x6cf9f0): one for each help parameter (+80 and +88 are not
    /// null). O(1).
    #[must_use]
    pub const fn n_numeric_parameters(&self) -> usize {
        2
    }
}

/// The alias of a geometry type (slot 3 of the geometry): 3 for a parametric geometry, and 0 for a circle (refer to
/// `an_alias_parametric`). O(1).
const fn alias_kind(kind: GeometryKind) -> i32 {
    match kind.0 {
        2 | 12 => 0,
        4..=6 | 18..=21 => 3,
        other => other,
    }
}

/// `DCM2_dim_end::pn_discon_side()` (0x389700) of the flag word +36 of a dimension end: with the bit 0x10, 1 if the
/// bit 0x20 is clear and 0 if it is set. Else 2. O(1).
#[must_use]
pub const fn end_discon_side(mask: u32) -> i32 {
    if mask & 0x10 == 0 {
        NO_DISCON_SIDE
    } else if mask & 0x20 == 0 {
        1
    } else {
        0
    }
}

/// The numeric parameter of the help parameter `i` (0 or 1) of the parametric row `index` of `s`. O(1).
///
/// # Panics
///
/// If the row is not a parametric row.
fn row_numeric(s: &mut Subdiagram, index: usize, i: usize) -> &mut NumericParameter {
    &mut s.rows[index]
        .parametric
        .as_deref_mut()
        .expect("a parametric row")
        .parameters[i]
        .numeric
}

/// The number of discontinuities of a spline (+1232, `DCM2_spline::update_dcm_spline_geometry`, 0x5db6f0, with
/// `DCM2_bs2_basis_funcs::knot_multiplicity(p, 3)`, 0x2c2d30): the distinct inner knots (strictly between the knots p
/// and n − p − 1) with a multiplicity of the degree p or more. An open spline adds no discontinuity at its start. O(k)
/// in the knots.
#[must_use]
pub fn spline_discontinuity_count(curve: &BsCurve) -> usize {
    let p = curve.degree;
    let knots = &curve.knots;
    if knots.len() < 2 * p + 2 {
        return 0;
    }
    let (lo, hi) = (knots[p], knots[knots.len() - p - 1]);
    let inner: Vec<f64> = knots.iter().copied().filter(|&k| k > lo && hi > k).collect();
    inner
        .chunk_by(|a, b| a == b)
        .filter(|run| run.len() >= p.max(1))
        .count()
}

impl<F: Application> System<F> {
    /// `true` if slot 73 (`parametric_n_discons`, the count +1232) of the spline `g` is not 0: an inner discontinuity
    /// ([`spline_discontinuity_count`]), or the start knot of a periodic spline
    /// ([`crate::system::spline_enquiry::periodic_start_discontinuity`]). O(k) in the knots.
    #[must_use]
    pub fn spline_has_discontinuity(&self, g: Id<GNode>) -> bool {
        let spline = self.spline(g);
        spline_discontinuity_count(&spline.curve) != 0
            || (spline.periodic
                && crate::system::spline_enquiry::periodic_start_discontinuity(
                    &spline.curve,
                    self.globals.resolutions.relative,
                ))
    }

    /// `DCM2_subdiagram::special_parametric_row(first, d, list, &row)` (0x458080): the special rows of a d node with a
    /// parametric end. The result is `true` if one of them made a row. O(1) for the types of the port.
    ///
    /// The four tests, in this order: `possible_common_dependee_tangent_row` (0xac63b0), `possible_end_tangent_row`
    /// (0x457bb0), `possible_fixed_sing_tang_row` (0xac3c30), and `possible_cp_parametric_row` (0xabe3c0). Each test
    /// starts with its gates, which give 0 with no side effect (the out row becomes null):
    ///
    /// - `possible_common_dependee_tangent_row`: a TANGENT (type 7) with the bit 0x20 of +296 and two ends of the types
    ///   4 to 6.
    /// - `possible_end_tangent_row`: no t nodes, the bytes +368 and +448 clear, a TANGENT, and an alias parametric
    ///   end. Then slot 66 (`parametric_limits`) of the alias ends must give limits. An ellipse has no limits. Refer
    ///   to [`Self::possible_end_tangent_row`].
    /// - `possible_fixed_sing_tang_row`: the byte +448 clear, a TANGENT without the bit 0x20, no fixed parameter of the
    ///   two bonds, no t node, an end of the types 4 to 6, and an other end with a fixed set (refer to
    ///   `fixed_sing_tang_gates`).
    /// - `possible_cp_parametric_row`: the byte +376 clear, a TANGENT without the bit 0x20, and a first end of the types
    ///   4 to 6.
    ///
    /// The byte +368 is [`Subdiagram::foa`], the byte +376 is `use_t_nodes` ([`Self::subdiagram_t_nodes`]), and the
    /// byte +448 is [`Subdiagram::fixed_hp_pass`].
    ///
    /// Measured with `gdb` in the generated CAD model of seed 11949: the four tests run and give 0 for the COINCIDENT
    /// of a point and an ellipse.
    ///
    /// # Panics
    ///
    /// At the body of a test after its gates (task N.3), and for the panics of [`Self::possible_end_tangent_row`].
    pub fn special_parametric_row(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.kind != ConstraintKind::TANGENT {
            return false;
        }
        let [g1, g2] = self.d_ends(d);
        let regenerated = |g: Id<GNode>| (4..=6).contains(&self.geometry(g).kind.0);
        assert!(
            node.flags & 0x20 == 0 || !(regenerated(g1) && regenerated(g2)),
            "the body of possible_common_dependee_tangent_row (0xac63b0) comes with task N.3"
        );
        // `possible_end_tangent_row` stops before it can give `true` (a `DCM2_end_tangent_row`).
        if self.possible_end_tangent_row(s, d) {
            return true;
        }
        // With the byte +448, `possible_fixed_sing_tang_row` gives 0 at its gate, and `possible_cp_parametric_row`
        // follows.
        assert!(
            !self.fixed_sing_tang_gates(s, d),
            "the body of possible_fixed_sing_tang_row (0xac3c30) comes with task N.3"
        );
        // `possible_cp_parametric_row` gives 0 at once with the byte +376 (t nodes).
        assert!(
            !s.fixed_hp_pass || node.flags & 0x20 != 0 || !regenerated(g1) || self.subdiagram_t_nodes(s),
            "the body of possible_cp_parametric_row (0xabe3c0) in the fixed help-point pass comes with task N.3"
        );
        false
    }

    /// The gates of `DCM2_subdiagram::possible_fixed_sing_tang_row(first, d, list, row)` (0xac3c30) for the TANGENT `d`:
    /// `true` if the body of the function runs. O(1) plus the walk of the fixed set.
    ///
    /// 1. The byte +448 ([`Subdiagram::fixed_hp_pass`]) and the bit 0x20 of +296 give `false`.
    /// 2. A fixed parameter of the first bond (+120) or of its pair (`DCM2_h_node::has_fixed_parameter`) gives
    ///    `false`. The t nodes of the two bonds (+80) are null in the port.
    /// 3. C is the end of the first bond if its type is 4, 5, or 6, else the end of the pair, which then must have one
    ///    of these types. The other end O must be a circle (2 or 12), a line, or an ellipse, and it must have a fixed set
    ///    (`fixed_set(null, null)`).
    fn fixed_sing_tang_gates(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if s.fixed_hp_pass || node.flags & 0x20 != 0 {
            return false;
        }
        let [h1, h2] = node.bonds;
        if self.has_fixed_parameter(h1) || self.has_fixed_parameter(h2) {
            return false;
        }
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let regenerated = |g: Id<GNode>| (4..=6).contains(&self.geometry(g).kind.0);
        let other = if regenerated(g1) {
            g2
        } else if regenerated(g2) {
            g1
        } else {
            return false;
        };
        matches!(self.geometry(other).kind.0, 1..=3 | 12) && self.fixed_set_node(other, None).is_some()
    }

    /// `DCM2_parametric_row::DCM2_parametric_row(first, d, list)` (0x6e02d0) without the row numbers: the fields of the
    /// row. O(1).
    ///
    /// 1. The base `DCM2_dimension_row` calls `regenerate_if_necessary` (0x6df180) for the two ends. `make_rows`
    ///    calls it before this function (refer to [`Self::regenerate_if_necessary`]).
    /// 2. +96 and +97 become 0, +64 becomes 1, and +98 gets `zero_curvature_line_tangent` (0xac5db0).
    /// 3. `make_subdiagram_parameters` (0x6dac50): a help parameter for the first bond (+120) and one for its pair
    ///    ([`Self::make_subdiagram_parameter`]), each with the other as its partner (+16). Without +98, +64 gets one
    ///    more row for each help parameter whose `allocate_parameter_row` is `true`. Then slot 6 of the first help
    ///    parameter ([`Self::initialise_parameters`]).
    /// 4. `process_fixed_end_tangent` (0x6ded60) acts only for a TANGENT with the bit 0x10 of +296 (refer to
    ///    [`Self::process_fixed_end_tangent`]).
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn make_parametric_row(&self, s: &Subdiagram, d: Id<DNode>) -> ParametricRow {
        let zero_curvature = self.zero_curvature_line_tangent(s, d);
        let [h1, h2] = self.d_nodes[d].bonds;
        let mut parameters = [
            self.make_subdiagram_parameter(s, h1, 0, zero_curvature),
            self.make_subdiagram_parameter(s, h2, 1, zero_curvature),
        ];
        let mut count = 1;
        if !zero_curvature {
            let t_nodes = self.subdiagram_t_nodes(s);
            count += parameters.iter().filter(|p| p.allocate_parameter_row(t_nodes)).count();
        }
        self.initialise_parameters(s, d, &mut parameters);
        self.process_fixed_end_tangent(d, &parameters);
        ParametricRow {
            d,
            parameters,
            fixed_end_tangent: false,
            byte_97: false,
            zero_curvature,
            count,
        }
    }

    /// `DCM2_parametric_row::process_fixed_end_tangent()` (0x6ded60) of the row of `d`: the byte +96 and the count
    /// +64 do not change in the port. O(1).
    ///
    /// The function acts only for a TANGENT with the bit 0x10 of +296 (a p node at a bond). Then, if a p node of the
    /// two bonds (+88 of each bond) has a fixed set (`DCM2_p_node_util::fixed_set(p, true, false)`, 0x856a90) and not
    /// both help parameters allow a fix (`allow_fixed`), `valid_fixed_end_tangent(g1, g2)` (0x6de980) and then
    /// `valid_fixed_end_tangent(g2, g1)` decide. A valid end tangent sets +96 and decreases +64 by 1.
    ///
    /// The decision is: with no fix of the first help parameter, `valid(g1, g2)`, then (if the second parameter does
    /// not allow a fix) `valid(g2, g1)`. With a fix of the first parameter, only `valid(g2, g1)`.
    /// `valid_fixed_end_tangent` gives `true` only after its body, which stops. Thus the byte +96 and the count +64 do
    /// not change.
    ///
    /// # Panics
    ///
    /// For the panics of `valid_fixed_end_tangent`.
    pub fn process_fixed_end_tangent(&self, d: Id<DNode>, parameters: &[SubdiagramParameter; 2]) {
        let node = &self.d_nodes[d];
        if node.kind != ConstraintKind::TANGENT || node.flags & 0x10 == 0 {
            return;
        }
        let [h1, h2] = node.bonds;
        let fixed = |h: Id<Bond>| self.p_nodes.by_bond.get(&h).and_then(|&p| self.fixed_set_with(p, true));
        let (f1, f2) = (fixed(h1), fixed(h2));
        if f1.is_none() && f2.is_none() {
            return;
        }
        let (a1, a2) = (parameters[0].numeric.allow_fixed, parameters[1].numeric.allow_fixed);
        if a1 && a2 {
            return;
        }
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let valid = if a1 {
            self.valid_fixed_end_tangent(d, g2, g1)
        } else {
            self.valid_fixed_end_tangent(d, g1, g2) || (!a2 && self.valid_fixed_end_tangent(d, g2, g1))
        };
        assert!(
            !valid,
            "a valid fixed end tangent changes +96 and +64 of the parametric row"
        );
    }

    /// `DCM2_parametric_row::valid_fixed_end_tangent(a1, a2)` (0x6de980) of the row of the TANGENT `d`: `false` at its
    /// gates. O(1) plus the walks of the fixed sets.
    ///
    /// 1. A fixed `a1` (+140 is 0) gives `false`.
    /// 2. `a2` must have a fixed set F (`fixed_set(null, null)`) that is not dragged directly
    ///    (`being_dragged_directly(false)`).
    /// 3. `a1` must have the type 4, 5, or 6, and `a2` must be a line, a circle (2 or 12), or an ellipse.
    /// 4. The p node of `a1` for `d` (`DCM2_g_node::parameter_node(d)`) must have a fixed set
    ///    (`DCM2_p_node_util::fixed_set(p, true, false)`).
    ///
    /// # Panics
    ///
    /// After the gates: the walk of the COINCIDENT bonds of `a1` with the flags of the subdiagram comes with task N.3
    /// (part p).
    fn valid_fixed_end_tangent(&self, d: Id<DNode>, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        if self.g_nodes[a1].fixed == crate::system::nodes::FixedState::FIXED {
            return false;
        }
        let Some(f) = self.fixed_set_node(a2, None) else {
            return false;
        };
        if self.being_dragged_directly(f, false) {
            return false;
        }
        if !(4..=6).contains(&self.geometry(a1).kind.0) || !matches!(self.geometry(a2).kind.0, 1..=3 | 12) {
            return false;
        }
        let fixed = self.existing_p_node(a1, d).and_then(|p| self.fixed_set_with(p, true));
        assert!(
            fixed.is_none(),
            "the body of valid_fixed_end_tangent (0x6de980) in process_fixed_end_tangent (0x6ded60) comes with task \
             N.3 (part p)"
        );
        false
    }

    /// `DCM2_subdiagram_parameter(h, ng, zero_curvature, subdiagram)` (0xacf030) for the bond `h` of the end `end` of
    /// its d node. O(1).
    ///
    /// 1. +72 gets `an_alias_parametric` of the g node of the bond.
    /// 2. With no t node (+80 of the bond; a bond with a t node is a named stop), `allow` is
    ///    `DCM2_mr_util::allow_parameter_to_be_fixed(h, subdiagram)` (0x71f750,
    ///    [`Self::allow_parameter_to_be_fixed`]). The parameter is fixed if `allow` and `zero_curvature`, or if the
    ///    end is not an alias parametric.
    /// 3. The numeric parameter gets `DCM2_dimension_data::unmapped(g)` (0x384bd0) and slot 10 of the data
    ///    (`pn_discon_side(g)`, 0x382930) of the end.
    ///
    /// # Panics
    ///
    /// For the dimension data of a renormalised d node, for a bond with a t node, and for the panics of
    /// [`Self::allow_parameter_to_be_fixed`].
    pub fn make_subdiagram_parameter(
        &self,
        s: &Subdiagram,
        h: Id<Bond>,
        end: usize,
        zero_curvature: bool,
    ) -> SubdiagramParameter {
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        assert!(
            !self.split_nodes.renormalised.contains_key(&d),
            "slot 170 (dimension_data) of a renormalised d node in DCM2_subdiagram_parameter (0xacf030) comes with task B.5"
        );
        assert!(
            self.bonds[h].t_node.is_none(),
            "the t node of the bond (start_of_numerical_solve and temporary_t_node) in DCM2_subdiagram_parameter \
             (0xacf030) comes with task {}",
            crate::system::value_nodes::TASK
        );
        let alias = self.an_alias_parametric(g);
        let allow_fixed = self.allow_parameter_to_be_fixed(s, h);
        let fixed = !alias || (allow_fixed && zero_curvature);
        let data = &self.d_nodes[d].data;
        let help = data.parameters[end];
        let unmapped = help.is_some_and(|e| e.help.unmapped);
        let side = help.map_or(NO_DISCON_SIDE, |e| end_discon_side(e.mask));
        SubdiagramParameter {
            bond: h,
            g,
            record: self.numeric_geom_record(s, g),
            end,
            alias,
            temporary_t: false,
            numeric: NumericParameter::new(fixed, allow_fixed, unmapped, side),
        }
    }

    /// `DCM2_subdiagram_parameter::initialise_parameters()` (0xace5b0) of the first help parameter: the values of the
    /// two numeric parameters. O(1).
    ///
    /// `DCM2_dim_end::dm_init_parameter_values(end, ng1, ng2, &t1, &t2, true)` (0x3ece30) with the end of the first
    /// bond, the records of the two ends, and the present values (0.0 after the constructors). For each end whose
    /// record has the alias 3 (the first end, then the other end), `dm_parametric_dimension_point` (0x38bd40) gives
    /// the value: with a help object (+24 of the end), `snapped_parameter` (slot 227, no effect for an ellipse and a
    /// spline) of slot 4 of the help object (`parameter(true)`). With no t node, the two values then go to
    /// `set_value`.
    ///
    /// # Panics
    ///
    /// For an alias end with no help parameter (`dm_get_parameters` and `DCM2_ellipse_near_point`, task N.3), and for
    /// an alias parametric other than an ellipse, a spline, a parametric curve, or a conic (`snapped_parameter`).
    pub fn initialise_parameters(&self, s: &Subdiagram, d: Id<DNode>, parameters: &mut [SubdiagramParameter; 2]) {
        let _ = s;
        for p in parameters.iter_mut() {
            self.initialise_parameter_value(d, p);
        }
    }

    /// The step of `DCM2_dim_end::dm_init_parameter_values` (0x3ece30) for one help parameter `p` of the d node `d`:
    /// if the record of `p` has the alias 3, `dm_parametric_dimension_point` (0x38bd40) gives the value, refer to
    /// [`Self::initialise_parameters`]. Else the value does not change. O(1).
    ///
    /// # Panics
    ///
    /// For an alias end with no help parameter (`dm_get_parameters` and `DCM2_ellipse_near_point`, task N.3), and for
    /// an alias parametric other than an ellipse, a spline, a parametric curve, or a conic (`snapped_parameter`).
    pub fn initialise_parameter_value(&self, d: Id<DNode>, p: &mut SubdiagramParameter) {
        if let Some(value) = self.help_parameter_value(d, p.g, p.end) {
            p.numeric.value = value;
        }
    }

    /// The value of [`Self::initialise_parameter_value`] for the end `end` (0 or 1) of the d node `d` with the g node
    /// `g`: `None` if the geometry of `g` does not have the alias 3. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::initialise_parameter_value`].
    pub(crate) fn help_parameter_value(&self, d: Id<DNode>, g: Id<GNode>, end: usize) -> Option<f64> {
        if alias_kind(self.geometry(g).kind) != 3 {
            return None;
        }
        // Slot 227 is `DCM2_discontinuity_map::snapped_parameter` (0x3c1210): the map of an ellipse and of a spline
        // has no discontinuity, thus the value does not change (refer to `Nr1Geometry::snapped_parameter`). A conic
        // has no discontinuity (`DCM2_conic::parametric_n_discons`, 0x307ae0, gives 0), thus
        // `construct_internal_discontinuities` (0x3c05b0) leaves the byte +48 of its map clear, and the value does not
        // change either. A parametric curve of the application snaps the value with its map.
        let kind = self.geometry(g).kind;
        assert!(
            matches!(
                kind,
                GeometryKind::ELLIPSE | GeometryKind::SPLINE | GeometryKind::PARAMETRIC | GeometryKind::CONIC
            ),
            "snapped_parameter (slot 227) of a parametric geometry other than an ellipse, a spline, a parametric \
             curve, or a conic in dm_parametric_dimension_point (0x38bd40) comes with task N.3"
        );
        let Some(e) = self.d_nodes[d].data.parameters[end] else {
            return Some(self.dimension_point_without_help(d, g, end));
        };
        let value = e.help.parameter(self.globals.apply_state, true);
        Some(if kind == GeometryKind::PARAMETRIC {
            self.parametric_curve(g).discontinuities.snapped_parameter(value)
        } else {
            value
        })
    }

    /// `DCM2_dim_end::dm_parametric_dimension_point(&t, g, other)` (0x395140) of the end `end` (with the g node `g`)
    /// of the d node `d` with no help object (+24): [`dimension_point_without_help`] of the geometry of `g` and the
    /// geometry of the other end. The caller does not read the result of the function. O(k) in the iterations of the
    /// projection.
    ///
    /// # Panics
    ///
    /// For the panics of [`dimension_point_without_help`].
    fn dimension_point_without_help(&self, d: Id<DNode>, g: Id<GNode>, end: usize) -> f64 {
        let ends = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let other = ends[1 - end];
        let globals = self.bond_globals();
        let state = self.globals.apply_state;
        dimension_point_without_help(&self.bond_geometry(g), &self.bond_geometry(other), &globals, state)
    }

    /// The row of a `DCM2_parametric_row` in the v record `j`, with the first row number `first`: the end of the
    /// constructor (0x6e02d0). O(k).
    ///
    /// The base constructor (0x6da2b0) calls `set_nrows(3)` of the record. Then each row i < +64 with the status 2 or
    /// 3 gets `first + i`, and the other rows get −1. Thus a row number can skip a number: `verify_row_numbers`
    /// ([`Self::parametric_verify_row_numbers`]) closes the gaps.
    pub fn parametric_matrix_row(s: &mut Subdiagram, j: usize, row: ParametricRow, first: i32) -> MatrixRow {
        s.v[j].set_nrows(BASE_ROWS);
        let mut matrix = MatrixRow::of_record(j, &s.v[j], first);
        matrix.numbers = (0..row.count)
            .map(|i| {
                let i32_i = i32::try_from(i).unwrap_or(i32::MAX);
                if matches!(s.v[j].statuses[i], 2 | 3) {
                    first + i32_i
                } else {
                    -1
                }
            })
            .collect();
        matrix.parametric = Some(Box::new(row));
        matrix
    }

    /// `DCM2_parametric_row::verify_row_numbers(flag, first)` (slot 33, 0x6d6430) for a d node without the flag: the
    /// active rows get the numbers from `first` in their order, and the result is the count of the active rows. O(k).
    ///
    /// `DCM2_subdiagram::verify_row_numbers` (0xaad650) makes a new flag and gives it to slot 32 of each row, which
    /// is the empty 0x6cf0f0 for each row class of the port. Thus no d node has the flag, and the path of the flag
    /// (the help parameters that `set_fixed_parameter` fixes) does not run.
    pub fn parametric_verify_row_numbers(row: &mut MatrixRow, first: i32) -> i32 {
        let mut next = first;
        for number in &mut row.numbers {
            if *number >= 0 {
                *number = next;
                next += 1;
            }
        }
        next - first
    }

    /// `DCM2_subdiagram::allocate_row_variables(list, null, null)` (the loop of `process_for_resolve`, 0xac7e40,
    /// decompiled lines 620 to 633): slot 34 (`allocate_variables(n, null, null)`) of each row from the head of the
    /// list +304, and n (+148) adds the result. Only a parametric row and an equal derivative row give a result other
    /// than 0. O(m).
    pub fn allocate_row_variables(s: &mut Subdiagram) {
        let mut n = s.n;
        for row in s.rows.iter_mut().rev() {
            if let Some(p) = row.parametric.as_deref_mut() {
                n += Self::parametric_allocate_variables(p, n);
            }
            // `DCM2_equal_derivative_row::allocate_variables` (0x6d02b0): the help parameter with the byte +72.
            if let Some(e) = row.equal_derivative.as_deref_mut() {
                n += i32::from(Self::allocate_parameter_variable(&mut e.parameter, n));
            }
            if let Some(c) = row.curve_length.as_deref_mut() {
                n += Self::curve_length_allocate_variables(c, n);
            }
        }
        s.n = n;
    }

    /// The limits of the geometry of a help parameter: slot 66 (`parametric_limits`) and slot 69
    /// (`DCM2_parametric::effective_limits`, 0x770590) of an ellipse or a spline. O(k) in the knots of a spline.
    ///
    /// The two slots give the same limits for the two types:
    ///
    /// - An ellipse (`DCM2_ellipse::parametric_limits`, 0x43c250) writes 2π and 0.0 and gives `false`.
    /// - A spline (`DCM2_spline::parametric_limits`, 0x5dbfe0) with no extension (+472 and +480 are null for an
    ///   application spline) gives +408 (the upper limit), +416 (the lower limit), and the byte +424 (not periodic).
    /// - Slot 69 calls slot 66. The discontinuity map (+448) of the two types has the byte +48 clear (only
    ///   `construct_internal_discontinuities`, 0x3c05b0, sets it, and `refresh`, 0x3c07b0, does not call it for an
    ///   ellipse or a spline), thus slot 69 gives the result of slot 66 with no change of the limits.
    ///
    /// The same map makes the slots 225 thru 227 (`mapped_parameter`, `unmapped_parameter`, and `snapped_parameter`)
    /// the identity. `DCM2_geometry::is_discon` (0x774ae0) gives `false`: the two types have no extension (the slots
    /// 108 and 109), and slot 73 (`parametric_n_discons`) gives 0 for an ellipse and +1232 for a spline. The spline
    /// count is the number of inner knots with a multiplicity of the degree or more
    /// (`DCM2_spline::update_dcm_spline_geometry`, 0x5db6f0), which this function asserts is 0.
    ///
    /// # Panics
    ///
    /// For a geometry other than an ellipse or a spline, and for a spline with a discontinuity (the discontinuity
    /// data of slot 74 in `is_discon`), both task N.3.
    #[must_use]
    pub fn help_parameter_limits(&self, g: Id<GNode>, reader: &str) -> ParametricLimits {
        match self.geometry(g).kind {
            GeometryKind::ELLIPSE => ParametricLimits::ELLIPSE,
            GeometryKind::SPLINE => {
                let spline = self.spline(g);
                assert!(
                    !self.spline_has_discontinuity(g),
                    "DCM2_geometry::is_discon (0x774ae0) of a spline with a discontinuity in {reader} comes with task \
                     N.3"
                );
                spline.limits
            }
            other => panic!(
                "{reader} of a help parameter on the geometry type {} comes with task N.3",
                other.0
            ),
        }
    }

    /// `DCM2_geometry::is_discon(t, null, &type)` (0x774ae0) of an ellipse, a conic, or a spline: the type of the discontinuity
    /// at the parameter t, or `None` if t is not at a discontinuity. O(k) in the knots of a spline.
    ///
    /// The function first compares t with the parameters of the two extensions (slots 108 and 109), then searches
    /// the discontinuities of slot 74 (their count is slot 73). Neither type has an extension, and an ellipse has no
    /// discontinuity, refer to [`Self::help_parameter_limits`]. A spline with no discontinuity thus also gives
    /// `None`, before the first read of t.
    ///
    /// # Panics
    ///
    /// For a geometry other than an ellipse or a spline, and for a spline with a discontinuity, both task N.3.
    #[must_use]
    pub fn is_discon(&self, g: Id<GNode>, reader: &str) -> Option<i32> {
        match self.geometry(g).kind {
            // A conic has no discontinuity (`DCM2_conic::parametric_n_discons`, 0x307ae0, gives 0), and the port makes
            // no extension of a conic (the fields +472 and +480 of `DCM2_parametric` are null).
            GeometryKind::ELLIPSE | GeometryKind::CONIC => None,
            GeometryKind::SPLINE => {
                assert!(
                    !self.spline_has_discontinuity(g),
                    "DCM2_geometry::is_discon (0x774ae0) of a spline with a discontinuity in {reader} comes with task \
                     N.3"
                );
                None
            }
            other => panic!(
                "DCM2_geometry::is_discon (0x774ae0) of the geometry type {} in {reader} comes with task N.3",
                other.0
            ),
        }
    }

    /// `DCM2_g_misc::zero_curvature(g, t)` (0x5d5a70) of an ellipse or a spline: `|P″(t)| ≤ 10·L`, with P″ of slot 61
    /// (`true` and the side 2) and L the linear accuracy of the g2 globals (+88). The evaluator of a spline clamps t
    /// to its limits. O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For a geometry other than an ellipse or a spline (task N.3), and for the panics of the spline evaluator.
    #[must_use]
    pub fn zero_curvature(&self, g: Id<GNode>, t: f64) -> bool {
        let globals = self.bond_globals();
        let view = globals.view;
        let geometry = self.bond_geometry(g);
        let second = match geometry.kind {
            GeometryKind::ELLIPSE => geometry.slot_61_ellipse(&view, t, true, globals.accuracy).second,
            GeometryKind::SPLINE => geometry.spline_evaluator(&view, t, true, PN_DEFAULT).second,
            other => panic!(
                "DCM2_g_misc::zero_curvature (0x5d5a70) of the geometry type {} comes with task N.3",
                other.0
            ),
        };
        second.length() <= 10.0 * self.globals.linear_accuracy
    }

    /// `DCM2_parametric_row::correct_jiggle_sign(v)` (slot 47, 0x6d0e00): `DCM2_subdiagram_parameter::
    /// correct_jiggle_sign(v)` (0xad0340) of the first, then of the second help parameter. O(1).
    ///
    /// For a parameter that is not fixed (+52 is not 1) with a column c ≥ 0, with t the value, S the parameter scale
    /// (+48 of the record), x = v\[c\] / S, and u = t + x (the slots 225 and 226 are the identity, refer to
    /// [`Self::help_parameter_limits`]):
    ///
    /// 1. With limits (slot 66, hi and lo), u > hi or lo > u (`comisd` with `ja`, thus a NaN is in the limits) uses
    ///    w = t − x.
    /// 2. Else, with the side 2 or no discontinuity at t (`DCM2_geometry::is_discon`, 0x774ae0, which gives `false`
    ///    for an ellipse and a spline), v\[c\] becomes (u − t)·S, unless the curvature is zero at u
    ///    ([`Self::zero_curvature`]) and not at w = t − x, with w in the limits (`jnb` for lo and `jb` for hi, thus a
    ///    NaN w uses u). Then v\[c\] becomes (w − t)·S.
    /// 3. With a discontinuity and a side 0 or 1, w = t + |x| (side 0) or t − |x| (side 1).
    ///
    /// Measured with `gdb` in the generated CAD model of seed 7987 (a point on a spline): the column 8 with t =
    /// 0x3FE182C352B30FEE and S = 1.2025179122289484 changes v from 0xBF72082BECF669B0 to 0xBF72082BECF669BF, and
    /// `update_variables` then gives t = 0x3FE164C5D02AA3BD. The port gives the same bits.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`] and [`Self::zero_curvature`].
    pub fn parametric_correct_jiggle_sign(&self, s: &Subdiagram, row: &ParametricRow, v: &mut [f64]) {
        for p in &row.parameters {
            self.parameter_correct_jiggle_sign(s, p, v);
        }
    }

    /// `DCM2_subdiagram_parameter::correct_jiggle_sign(v)` (0xad0340) of one help parameter: refer to
    /// [`Self::parametric_correct_jiggle_sign`]. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`] and [`Self::zero_curvature`].
    pub fn parameter_correct_jiggle_sign(&self, s: &Subdiagram, p: &SubdiagramParameter, v: &mut [f64]) {
        let Ok(c) = usize::try_from(p.numeric.column) else {
            return;
        };
        if p.numeric.fixed == PARAMETER_FIXED {
            return;
        }
        let record = s.record(p.record);
        let g = record.node;
        let limits = self.help_parameter_limits(g, "correct_jiggle_sign (0xad0340)");
        let scale = record.parameter_scale;
        let t = p.numeric.value;
        let x = v[c] / scale;
        let u = t + x;
        let w = if limits.limited && (u > limits.hi || limits.lo > u) {
            t - x
        } else if self.zero_curvature(g, u) {
            let w = t - x;
            let outside = limits.limited && (crate::branch::jb(w, limits.lo) || crate::branch::jb(limits.hi, w));
            if outside || self.zero_curvature(g, w) { u } else { w }
        } else {
            u
        };
        v[c] = (w - t) * scale;
    }

    /// `DCM2_parametric_row::update_variables(v)` (slot 44, 0x6cf300): slot 9 of the first, then of the second help
    /// parameter, `DCM2_subdiagram_parameter::update_variables(v)` (0xace960). O(1).
    ///
    /// For a help parameter with the byte +72 (an alias parametric end):
    ///
    /// 1. If the parameter is not fixed (`fixed_or_fixed_during_solve`), not locked (+24), and has a column c ≥ 0,
    ///    the value becomes v\[c\] / S + t, with S the parameter scale (+48 of the record).
    /// 2. With the limits hi and lo of slot 69 (`effective_limits`, [`Self::help_parameter_limits`]; an ellipse has
    ///    none): a parameter that is fixed during the solve (+52 is 2) gets the value lo for the limit 1 (+92) and
    ///    hi for the limit 2, with no change of t. Then t > hi gives t = hi, else lo > t gives t = lo (`comisd` with
    ///    `ja`, thus a NaN stays), and the value gets t.
    /// 3. With no t node, `DCM2_dm_set_help_parameter(g, data, t, null)` (0x38c9b0): if the data has a help point at
    ///    the end of g (`help_point_available`, 0x386220), `DCM2_dim_end::set_help_parameter(t, null)` (0x389860) of
    ///    that end. An end that is not locked (+28 and +32 of the help parameter are not 1) gets `set_value(t)` (slot
    ///    30), the bit 0 of +36, and the status 2 (+32).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`].
    pub fn parametric_update_variables(&mut self, s: &mut Subdiagram, index: usize, v: &[f64]) {
        for i in 0..2 {
            let mut p = s.rows[index]
                .parametric
                .as_deref()
                .expect("a parametric row")
                .parameters[i];
            self.parameter_update_variables(s, &mut p, v);
            row_numeric(s, index, i).value = p.numeric.value;
        }
    }

    /// `DCM2_subdiagram_parameter::update_variables(v)` (0xace960) of the help parameter `p`, which is a copy of the
    /// help parameter of a row of `s`: refer to [`Self::parametric_update_variables`]. Only the value of the numeric
    /// parameter of `p` changes. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`].
    pub fn parameter_update_variables(&mut self, s: &Subdiagram, p: &mut SubdiagramParameter, v: &[f64]) {
        if !p.alias {
            return;
        }
        let record = s.record(p.record);
        let g = record.node;
        let limits = self.help_parameter_limits(g, "update_variables (0xace960)");
        let mut t = p.numeric.value;
        if !p.numeric.fixed_or_fixed_during_solve()
            && !p.numeric.locked
            && let Ok(c) = usize::try_from(p.numeric.column)
        {
            t += v[c] / record.parameter_scale;
            p.numeric.value = t;
        }
        if limits.limited {
            let n = &mut p.numeric;
            if n.fixed == PARAMETER_FIXED_DURING_SOLVE {
                match n.limit {
                    1 => n.value = limits.lo,
                    2 => n.value = limits.hi,
                    _ => {}
                }
            }
            if t > limits.hi {
                t = limits.hi;
                n.value = t;
            } else if limits.lo > t {
                t = limits.lo;
                n.value = t;
            }
        }
        let d = self.bonds[p.bond].d_node;
        let kind = self.g_kind(g);
        let data = &self.d_nodes[d].data;
        if crate::measure::dimension_points::help_point_available(data, kind) && data.help_points[p.end] {
            self.dim_end_set_help_parameter(d, p.end, t);
        }
    }

    /// `DCM2_parametric_row::relax_variables()` (slot 45, 0x6cf2f0) of the parametric row `index` of `s`: slot 8 of
    /// the first help parameter (+80), `DCM2_subdiagram_parameter::relax_variables()` (0xace690). O(k) in the
    /// iterations of the relax.
    ///
    /// The second help parameter (+88) is the partner (+16) of the first. If one of the two numeric parameters is
    /// fixed (+52 is 1) or locked (+24), slot 1 ([`Self::parameter_relax_parameter`]) of the first help parameter
    /// runs, and if it gives `false`, slot 1 of the second. Measured with `gdb` in the API seed 441: the
    /// autodimension DISTANCE between an ellipse and a point gets the relaxed help parameter 0x3ff3d483d1afa2b6 of
    /// the ellipse after the pre-solve, before `matrix_rank` of `resolvable` (0xaca400).
    ///
    /// With no fixed and no locked parameter: `DCM2_dm_relax_parameters(&t0, &t1, g, partner, data, null)` (0x393080,
    /// [`crate::construct::curve_pair::dm_relax_parameters`]) with the geometries of the records of the two help
    /// parameters and the dimension data of the d node (+56). A success gives `set_value` of t0 and t1 to the two
    /// numeric parameters, then `DCM2_dm_set_help_parameter(g, data, t, null)` (0x38c9b0) of the two geometries.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_relax_parameter`] and of `DCM2_dm_relax_parameters`.
    pub fn parametric_relax_variables(&mut self, s: &mut Subdiagram, index: usize) {
        let parameters = s.rows[index]
            .parametric
            .as_deref()
            .expect("a parametric row")
            .parameters;
        let held = |p: &SubdiagramParameter| p.numeric.fixed == PARAMETER_FIXED || p.numeric.locked;
        if parameters.iter().any(held) {
            if !self.parameter_relax_parameter(s, index, 0) {
                let _ = self.parameter_relax_parameter(s, index, 1);
            }
            return;
        }
        // `DCM2_dm_relax_parameters(&t0, &t1, g, partner, data, null)` reads end 0 (+32) of the data with the geometry
        // of the first help parameter and end 1 (+40) with the geometry of the partner.
        let [p, partner] = parameters;
        let g = s.record(p.record).node;
        let other = s.record(partner.record).node;
        let d = self.bonds[p.bond].d_node;
        let globals = self.bond_globals();
        let (ok, t0, t1) = crate::construct::curve_pair::dm_relax_parameters(
            &self.d_nodes[d].data,
            &self.bond_geometry(g),
            &self.bond_geometry(other),
            &globals,
        );
        if !ok {
            return;
        }
        row_numeric(s, index, 0).value = t0;
        row_numeric(s, index, 1).value = t1;
        for (q, node, t) in [(p, g, t0), (partner, other, t1)] {
            let kind = self.g_kind(node);
            let dq = self.bonds[q.bond].d_node;
            let data = &self.d_nodes[dq].data;
            if crate::measure::dimension_points::help_point_available(data, kind) && data.help_points[q.end] {
                self.dim_end_set_help_parameter(dq, q.end, t);
            }
        }
    }

    /// `DCM2_subdiagram_parameter::relax_parameter()` (slot 1, 0xace780) of the help parameter `k` (0 or 1) of the
    /// parametric row `index` of `s`. The result is the success of the relax. O(k) in the iterations of the relax.
    ///
    /// 1. A numeric parameter that is fixed (+52 is 1) or locked (+24) gives `false`.
    /// 2. `DCM2_dim_end::dm_relax_parameter(&t, g, other, null)` (0x392270): `DCM2_dm_relax_parameter` (0x391ac0,
    ///    [`dm_relax_parameter`](crate::construct::ellipse::dm_relax_parameter)) of the end of the bond (+32), with g
    ///    the geometry of the record (slot 0, `**(+24)`) and `other` the geometry of the record of the partner (+16).
    /// 3. With success: `set_value(t)` of the numeric parameter, and `DCM2_dm_set_help_parameter(g, data, t, null)`
    ///    (0x38c9b0) with the dimension data of the d node (+56): the end with a help point of g gets t.
    ///
    /// # Panics
    ///
    /// For the panics of `DCM2_dm_relax_parameter`.
    pub fn parameter_relax_parameter(&mut self, s: &mut Subdiagram, index: usize, k: usize) -> bool {
        let parameters = s.rows[index]
            .parametric
            .as_deref()
            .expect("a parametric row")
            .parameters;
        let p = parameters[k];
        if p.numeric.fixed == PARAMETER_FIXED || p.numeric.locked {
            return false;
        }
        let g = s.record(p.record).node;
        let other = s.record(parameters[1 - k].record).node;
        let d = self.bonds[p.bond].d_node;
        let globals = self.bond_globals();
        let (ok, t) = crate::construct::ellipse::dm_relax_parameter(
            &self.d_nodes[d].data,
            p.end == 0,
            &self.bond_geometry(g),
            &self.bond_geometry(other),
            &globals,
        );
        if !ok {
            return false;
        }
        row_numeric(s, index, k).value = t;
        let kind = self.g_kind(g);
        let data = &self.d_nodes[d].data;
        if crate::measure::dimension_points::help_point_available(data, kind) && data.help_points[p.end] {
            self.dim_end_set_help_parameter(d, p.end, t);
        }
        true
    }

    /// `DCM2_parametric_row::variables_at_compute_success()` (slot 49, 0x6cf810): slot 10 of the first, then of the
    /// second help parameter, `DCM2_subdiagram_parameter::variables_at_compute_success()` (0xace840). O(1).
    ///
    /// A help parameter with the alias byte (+72) and no t node (+48, which the port does not have) gives its value
    /// (+8 of the numeric parameter +80) to `DCM2_dm_set_help_parameter(g, data, t, null)` (0x38c9b0). Thus the help
    /// parameter of the dimension gets the value after the last `post_iteration_check`, which maps the value of an
    /// ellipse into the period. Measured with `gdb` in the CAD model of the seed 23227: at the end of the first numeric
    /// solve, `compute_succeeded` (0x75e170) calls `set_value(0x3E619426B0000000)` (slot 30) after the last
    /// `update_variables` wrote `0x401921FB5676B1EE` (2π plus the same value). The next last chance reads the mapped
    /// value.
    pub fn parametric_variables_at_compute_success(&mut self, s: &Subdiagram, row: &ParametricRow) {
        for p in &row.parameters {
            if !p.alias {
                continue;
            }
            let kind = self.g_kind(s.record(p.record).node);
            let d = self.bonds[p.bond].d_node;
            let data = &self.d_nodes[d].data;
            if crate::measure::dimension_points::help_point_available(data, kind) && data.help_points[p.end] {
                self.dim_end_set_help_parameter(d, p.end, p.numeric.value);
            }
        }
    }

    /// `DCM2_dim_end::set_help_parameter(t, null)` (0x389860) of the end `end` of the data of `d`: an end with a help
    /// object that is not locked (+28 and +32 of the help parameter are not 1) gets `set_value(t)` (slot 30), the bit
    /// 0 of +36, and the status 2 (+32). An end with no help object does not change. O(1).
    pub fn dim_end_set_help_parameter(&mut self, d: Id<DNode>, end: usize, t: f64) {
        let state = self.globals.apply_state;
        let Some(e) = self.d_nodes[d].data.parameters[end].as_mut() else {
            return;
        };
        if e.help.dword_28 == 1 || e.help.dword_32 == 1 {
            return;
        }
        e.help.set_value(state, t);
        e.mask |= 1;
        e.status = 2;
    }

    /// `DCM2_parametric_row::reset_variables()` (slot 50, 0x6cf830): slot 11 of the first, then of the second help
    /// parameter, `DCM2_subdiagram_parameter::reset_variables()` (0xace8d0). O(1).
    ///
    /// For a parameter that is not fixed (+52 is not 1) with a help point of the data at the end of its geometry
    /// (`help_point_available`): `DCM2_dimension_data::reset_transform(g, true)` (0x387120). The end with a help
    /// object that is not locked (+28 and +32 are not 1) gets slot 24 of the help object,
    /// `DCM2_help_parameter::reset_transform(true)` (0x61a9d0).
    pub fn parametric_reset_variables(&mut self, s: &Subdiagram, row: &ParametricRow) {
        for p in &row.parameters {
            self.parameter_reset_variables(s, p);
        }
    }

    /// `DCM2_subdiagram_parameter::reset_variables()` (0xace8d0) of one help parameter: refer to
    /// [`Self::parametric_reset_variables`]. O(1).
    ///
    /// # Panics
    ///
    /// For a help vector at the end of the help parameter.
    pub fn parameter_reset_variables(&mut self, s: &Subdiagram, p: &SubdiagramParameter) {
        if p.numeric.fixed == PARAMETER_FIXED {
            return;
        }
        let state = self.globals.apply_state;
        let undone = self.globals.prepare_undone;
        let g = s.record(p.record).node;
        let kind = self.g_kind(g);
        let d = self.bonds[p.bond].d_node;
        let data = &mut self.d_nodes[d].data;
        if !crate::measure::dimension_points::help_point_available(data, kind) || !data.help_points[p.end] {
            return;
        }
        let Some(end) = data.parameters[p.end].as_mut() else {
            panic!("DCM2_dimension_data::reset_transform (0x387120) of a help vector of a parametric row")
        };
        if end.help.dword_28 != 1 && end.help.dword_32 != 1 {
            end.help.reset_transform(state, true, undone);
        }
    }

    /// `DCM2_parametric_row::solved(r, tol1, tol2)` (slot 48, 0x6cf5a0). O(1).
    ///
    /// Each test is `comisd |r|, tol` with `ja` (or `setbe` for the third row), thus a NaN residual is solved.
    ///
    /// 1. Row 0 (if active): |r| must not be more than `tol1`.
    /// 2. If an end of the d node is a line (type 1), `tol1` becomes `tol2`. With +64 ≤ 1 the row is solved.
    /// 3. Row 1 (if active): |r| must not be more than `tol1`. With +64 = 2 the row is solved.
    /// 4. Row 2 (if active): |r| must not be more than `tol2`.
    #[must_use]
    pub fn parametric_row_solved(&self, row: &MatrixRow, p: &ParametricRow, r: &[f64], tol1: f64, tol2: f64) -> bool {
        let within =
            |number: i32, tol: f64| usize::try_from(number).map_or(true, |k| crate::branch::jbe(r[k].abs(), tol));
        if !within(row.numbers[0], tol1) {
            return false;
        }
        let [g1, g2] = self.d_ends(p.d);
        let line = self.g_kind(g1) == GeometryKind::LINE || self.g_kind(g2) == GeometryKind::LINE;
        let tol1 = if line { tol2 } else { tol1 };
        if p.count <= 1 {
            return true;
        }
        if !within(row.numbers[1], tol1) {
            return false;
        }
        p.count == 2 || within(row.numbers[2], tol2)
    }

    /// `DCM2_parametric_row::check_step(δ)` (slot 344, 0x6d0ac0): `minsd` of `DCM2_subdiagram_parameter::
    /// check_step(δ)` (0xad0180) of the first and of the second help parameter. O(1).
    ///
    /// A help parameter with no column, with the fixed status 1 or 2, or that is locked (+24) gives 2.0. Else (with
    /// no t node, +48), with t the value and S the parameter scale:
    ///
    /// 1. `peg_step(δ)` ([`Self::peg_step`]) can change δ\[c\].
    /// 2. `DCM2_parameter_bounds(g, parameter)` (0x794790) and `step_factor(x, globals)` (0x7949a0) with x = δ\[c\]/S
    ///    give the factor f ([`super::parameter_bounds::step_factor`] with the handler of
    ///    [`Self::help_parameter_bounds`]).
    /// 3. Without `allow_fixed` and with 1.0 ≥ f (`comisd` with `jnb`, thus a NaN f does not test), slot 69 of the
    ///    geometry (the limits hi and lo, [`Self::help_parameter_limits`]) with limits gives u = x·f + t. If the
    ///    parameter accuracy a (slot 187) is more than |u − hi| or |u − lo| (`comisd` with `ja`), f becomes 2.0.
    /// 4. A locked parameter (+24) sets the byte +364 of the subdiagram. Only a discontinuity locks a parameter, and
    ///    the port has none, thus the port does not write the byte.
    ///
    /// The result is the factor of the instructions at 0xad024f (measured with `gdb` in the generated CAD model of
    /// seed 16055, which gives 2.0 for each call of its first solve).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`] and [`Self::help_parameter_bounds`].
    #[must_use]
    pub fn parametric_check_step(&self, s: &Subdiagram, row: &ParametricRow, delta: &mut [f64]) -> f64 {
        let relative = self.globals.resolutions.relative;
        let [first, second] = row.parameters.map(|p| {
            if p.numeric.column < 0 || p.numeric.fixed_or_fixed_during_solve() || p.numeric.locked {
                return super::parameter_bounds::NO_LIMIT;
            }
            let record = s.record(p.record);
            let g = record.node;
            let limits = self.help_parameter_limits(g, "check_step (0xad0180)");
            self.peg_step(s, &p, limits, delta);
            let c = usize::try_from(p.numeric.column).expect("a column");
            let x = delta[c] / record.parameter_scale;
            let t = p.numeric.value;
            let bounds = self.help_parameter_bounds(g);
            let factor = super::parameter_bounds::step_factor(t, x, bounds, relative);
            // No handler gives the factor 2.0, which does not test the limits. A curve with no limits has a
            // `DCM2_period_limits`, and slot 69 gives no limits: no test either.
            let Some(super::parameter_bounds::ParameterHandler::Limits(bounds)) = bounds else {
                return factor;
            };
            if p.numeric.allow_fixed || crate::branch::jb(1.0, factor) || !limits.limited {
                return factor;
            }
            let u = x * factor + t;
            if bounds.accuracy > (u - limits.hi).abs() || bounds.accuracy > (u - limits.lo).abs() {
                super::parameter_bounds::NO_LIMIT
            } else {
                factor
            }
        });
        // `minsd xmm1, xmm0` with the first factor in xmm1.
        if first < second { first } else { second }
    }

    /// The bound handler of the geometry of a help parameter (slot 199, `bounds_handler`), or `None` for no handler.
    /// O(k) in the knots of a spline.
    ///
    /// An ellipse has no handler (measured in task N.3). A spline with limits has a `DCM2_para_limits` with its
    /// limits (+408 and +416) and its parameter accuracy (+440, [`ParametricLimits::accuracy`]). A periodic spline has
    /// a `DCM2_period_limits` with the same two values and its period (+432, hi − lo).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`].
    #[must_use]
    pub fn help_parameter_bounds(&self, g: Id<GNode>) -> Option<super::parameter_bounds::ParameterHandler> {
        use super::parameter_bounds::{ParaLimits, ParameterHandler};
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return None;
        }
        let limits = self.help_parameter_limits(g, "DCM2_parameter_bounds (0x794790)");
        if !limits.limited {
            return Some(ParameterHandler::Period(
                crate::system::period_limits::PeriodLimits::new(limits.hi, limits.lo, limits.hi - limits.lo),
            ));
        }
        Some(ParameterHandler::Limits(ParaLimits {
            hi: limits.hi,
            lo: limits.lo,
            accuracy: limits.accuracy(self.globals.resolutions.relative),
        }))
    }

    /// `DCM2_subdiagram_parameter::peg_step(δ)` (0xad0060) of a help parameter with a column c ≥ 0, with the limits
    /// `limits` of slot 69 (refer to [`Self::help_parameter_limits`]). O(1).
    ///
    /// With no limits, nothing changes. Else, with x = δ\[c\]/S, A the angular resolution (manager globals +96), ε the
    /// relative resolution (+104), t the value, and u = x + t:
    ///
    /// 1. |x| > A (`comisd` with `ja`) gives no change.
    /// 2. If lo > u (`jbe` not taken) and (|lo| + 1)·ε > |t − lo|, δ\[c\] becomes (lo − t)·S.
    /// 3. Else, if u > hi and (|hi| + 1)·ε > |t − hi|, δ\[c\] becomes (hi − t)·S.
    ///
    /// Thus a step pegs only a parameter at a limit, to that limit. A NaN gives no change.
    pub fn peg_step(&self, s: &Subdiagram, p: &SubdiagramParameter, limits: ParametricLimits, delta: &mut [f64]) {
        let Ok(c) = usize::try_from(p.numeric.column) else {
            return;
        };
        if !limits.limited {
            return;
        }
        let r = &self.globals.resolutions;
        let scale = s.record(p.record).parameter_scale;
        let x = delta[c] / scale;
        if x.abs() > r.angular {
            return;
        }
        let t = p.numeric.value;
        let u = x + t;
        let at = |bound: f64| (bound.abs() + 1.0) * r.relative > (t - bound).abs();
        let bound = if limits.lo > u && at(limits.lo) {
            limits.lo
        } else if u > limits.hi && at(limits.hi) {
            limits.hi
        } else {
            return;
        };
        delta[c] = (bound - t) * scale;
    }

    /// `DCM2_parametric_row::post_iteration_check(δ, flag)` (slot 328, 0x6d03f0): `DCM2_subdiagram_parameter::
    /// post_iteration_check(δ, flag)` (0xacf8f0) of the first, then of the second help parameter of the row `index`.
    /// The result is the OR of the two results. O(1).
    ///
    /// A help parameter with the fixed status 1 or 2, or that is locked, gives 0. Else (with no t node), with the
    /// limits hi and lo of slot 69 ([`Self::help_parameter_limits`]):
    ///
    /// 1. With no limits (an ellipse, whose slot 66 writes 2π and 0.0), a parameter that is not unmapped (+16) gets
    ///    `map_to_period(t, 10ε, hi, lo)`, and the result is 0.
    /// 2. Else, with e = L/S (L the linear accuracy of the g2 globals +88, S the parameter scale) and t the value: if
    ///    t > hi − e (`ja`), the parameter goes to hi with `flag` or a step δ\[c\] > 0. Else, if lo + e > t (`jbe`
    ///    not taken), it goes to lo with `flag` or a step δ\[c\] < 0. With no `flag`, a parameter at hi with a step
    ///    δ\[c\] ≤ 0 (or a NaN) can also go to lo, if lo + e > t and 0 > δ\[c\]. Else the result is 0.
    /// 3. A parameter that goes to a limit gets the value of the limit and +92 = 1 (lo) or 2 (hi). The result is
    ///    `allow_fixed`, and a parameter that allows it gets the status 2 (`set_fixed_during_solve(true)`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`].
    pub fn parametric_post_iteration_check(&self, s: &mut Subdiagram, index: usize, delta: &[f64], flag: bool) -> bool {
        let zero = self.globals.resolutions.relative;
        let mut again = false;
        for i in 0..2 {
            let p = s.rows[index]
                .parametric
                .as_deref()
                .expect("a parametric row")
                .parameters[i];
            if p.numeric.fixed_or_fixed_during_solve() || p.numeric.locked {
                continue;
            }
            let record = s.record(p.record);
            let (g, scale) = (record.node, record.parameter_scale);
            let limits = self.help_parameter_limits(g, "post_iteration_check (0xacf8f0)");
            if !limits.limited {
                if !p.numeric.unmapped {
                    row_numeric(s, index, i).value =
                        crate::model::help_parameter::map_to_period(p.numeric.value, zero, limits.hi, limits.lo);
                }
                continue;
            }
            let e = self.globals.linear_accuracy / scale;
            let t = p.numeric.value;
            let step = || {
                let c = usize::try_from(p.numeric.column).expect("a help parameter with a step has a column");
                delta[c]
            };
            let lower = |step: f64| !crate::branch::jbe(e + limits.lo, t) && 0.0 > step;
            let target = if t > limits.hi - e {
                if flag {
                    Some((limits.hi, 2))
                } else {
                    let step = step();
                    if step > 0.0 {
                        Some((limits.hi, 2))
                    } else {
                        lower(step).then_some((limits.lo, 1))
                    }
                }
            } else if crate::branch::jbe(e + limits.lo, t) {
                None
            } else if flag {
                Some((limits.lo, 1))
            } else {
                lower(step()).then_some((limits.lo, 1))
            };
            let Some((value, limit)) = target else {
                continue;
            };
            let n = row_numeric(s, index, i);
            n.value = value;
            n.limit = limit;
            let allow = n.allow_fixed;
            if allow {
                n.fixed = PARAMETER_FIXED_DURING_SOLVE;
            }
            again |= allow;
        }
        again
    }

    /// `DCM2_parametric_row::hit_limit(δ)` (slot 336, 0x6d3b70): `DCM2_subdiagram_parameter::hit_limit(δ)`
    /// (0xacfbf0) of the first help parameter of the row `index`, then of the second if the first gives `false`.
    /// O(1).
    ///
    /// A help parameter gives `false` if it has the fixed status 1 or 2, if it is locked (+24), if it has no column
    /// (+88 less than 0), if it is at a limit (+92 not 0), or if slot 69 gives no limits
    /// ([`Self::help_parameter_limits`]). Else, with e = L/S (as in [`Self::parametric_post_iteration_check`]) and
    /// t' = δ\[c\]/S + t, the result is `true` if t' > hi − e (`comisd` with `ja`), else if lo + e > t' (`setnbe`).
    /// A NaN gives `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_parameter_limits`].
    pub fn parametric_hit_limit(&self, s: &Subdiagram, index: usize, delta: &[f64]) -> bool {
        let row = s.rows[index].parametric.as_deref().expect("a parametric row");
        row.parameters.iter().any(|p| {
            let Ok(c) = usize::try_from(p.numeric.column) else {
                return false;
            };
            if p.numeric.fixed_or_fixed_during_solve() || p.numeric.locked || p.numeric.limit != 0 {
                return false;
            }
            let record = s.record(p.record);
            let limits = self.help_parameter_limits(record.node, "hit_limit (0xacfbf0)");
            if !limits.limited {
                return false;
            }
            parameter_hits_limit(
                p.numeric.value,
                delta[c],
                record.parameter_scale,
                self.globals.linear_accuracy,
                limits.lo,
                limits.hi,
            )
        })
    }

    /// `DCM2_parametric_row::check_parameters(flag)` (slot 480, 0x6d0470): `in_arc` (0xacfb40) of the first help
    /// parameter, then of the second if the first gives `true`. O(1).
    ///
    /// `in_arc` calls `DCM2_mr_util::check_para` (0x71ec40), which gives 1 if the end of the partner parameter is not
    /// a geometry (none of the type bits 0xF047F) or if the parameter is not locked (+24).
    ///
    /// # Panics
    ///
    /// For a locked help parameter with a partner geometry (the sides of the discontinuity, task N.3).
    #[must_use]
    pub fn parametric_check_parameters(&self, row: &ParametricRow) -> bool {
        for (i, p) in row.parameters.iter().enumerate() {
            let partner = row.parameters[1 - i].g;
            assert!(
                !p.numeric.locked || self.geometry(partner).type_bit & 0xF_047F == 0,
                "check_para (0x71ec40) of a locked help parameter comes with task N.3"
            );
        }
        true
    }

    /// `DCM2_parametric_row::unfix_parameters()` (slot 512, 0x6d05e0): `unfix_parameter` (0xacfcd0) of the first and
    /// of the second help parameter. A parameter with the fixed status 2 gets the status 0 (`set_unfixed`) and gives
    /// 1. The result is the OR of the two results. O(1).
    pub fn parametric_unfix_parameters(row: &mut ParametricRow) -> bool {
        let mut unfixed = false;
        for p in &mut row.parameters {
            if p.numeric.fixed == PARAMETER_FIXED_DURING_SOLVE {
                p.numeric.fixed = 0;
                unfixed = true;
            }
        }
        unfixed
    }

    /// The type of a g node (+24 of its geometry). O(1).
    fn g_kind(&self, g: Id<GNode>) -> GeometryKind {
        self.geometry(g).kind
    }

    /// `DCM2_parametric_row::allocate_variables(first, null, null)` (slot 34, 0x6d0220): `allocate_variable` of each
    /// help parameter with the byte +72, the second with the next column if the first gave one. The result is the
    /// number of new unknowns. O(1).
    ///
    /// `DCM2_subdiagram_parameter::allocate_variable(c, null, null)` (0xacf770) without a t node (the port has none):
    /// an end that is not an alias parametric gives 0. Else a fixed status 1 gives 0, and the other parameters get the
    /// column c (+88) and give 1.
    fn parametric_allocate_variables(row: &mut ParametricRow, first: i32) -> i32 {
        let mut next = first;
        for p in &mut row.parameters {
            next += i32::from(Self::allocate_parameter_variable(p, next));
        }
        next - first
    }

    /// `DCM2_subdiagram_parameter::allocate_variable(c, null, null)` (0xacf770) without a t node: a help parameter
    /// that is an alias parametric end and is not fixed (the status 1) gets the column `c` and gives `true`. O(1).
    pub fn allocate_parameter_variable(p: &mut SubdiagramParameter, c: i32) -> bool {
        if !p.alias || p.numeric.fixed == PARAMETER_FIXED {
            return false;
        }
        p.numeric.column = c;
        true
    }
}

/// The test of `DCM2_subdiagram_parameter::hit_limit(δ)` (0xacfbf0, the instructions 0xacfc60 thru 0xacfca7) for a
/// help parameter with the value `t`, the step `delta` of its column, the scale `scale` (record +48), the linear
/// accuracy `linear` (g2 globals +88), and the limits `lo` and `hi` of slot 69. O(1).
///
/// With e = L/S and t' = δ/S + t: `true` if t' > hi − e (`comisd` with `ja`), else if e + lo > t' (`setnbe`). A NaN
/// gives `false`.
fn parameter_hits_limit(t: f64, delta: f64, scale: f64, linear: f64, lo: f64, hi: f64) -> bool {
    let e = linear / scale;
    let moved = delta / scale + t;
    moved > hi - e || e + lo > moved
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hit_limit_gives_the_results_of_the_original() {
        // Measured with `gdb` at 0xacfc60 and 0xacfc32 in the `pgm` seed 1921: L, S, δ[c], t, then the two values of
        // slot 69 (hi = 1, lo = 0), and the result byte.
        let bits = f64::from_bits;
        let (linear, scale) = (bits(0x3d88_8300_0000_0000), bits(0x4007_3333_3333_3340));
        let cases = [
            (0xbf85_c107_954e_4eb1, 0x3f5e_9d36_9853_af90, true),
            (0xbf75_59ad_2560_6f7c, 0x3ed7_d4b9_21b4_7f00, true),
            (0xbf7c_6b82_5d81_a05e, 0x3f66_9034_1dc7_6ec7, false),
            (0x3f7e_4171_de26_5a2f, 0x3fef_dac0_e4a5_f638, false),
        ];
        for (delta, t, expected) in cases {
            assert_eq!(
                parameter_hits_limit(bits(t), bits(delta), scale, linear, 0.0, 1.0),
                expected,
                "{delta:#x} {t:#x}"
            );
        }
        assert!(!parameter_hits_limit(f64::NAN, 0.0, scale, linear, 0.0, 1.0));
    }
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The free ellipse 1 and the fixed point 2 with the COINCIDENT 9 (the help parameter 0.5 on the ellipse): the
    /// subdiagram of the ellipse with its sizes.
    fn point_on_ellipse() -> (System<TestApp>, Subdiagram, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([2.0, 1.0], [0.6, 0.8], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([3.0, 3.0]));
        app.dimensions.insert(9, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((9, 1), 0.5);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.add_d(AppPtr::from_addr(9), p, e).expect("a coincident");
        s.fix(p);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let mut sub = Subdiagram::new(e, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        // `re_order_nodes` of an ellipse stops at `DCM2_gm_distance_to_point` (task N.3). The records keep the order
        // of the collection.
        (s, sub, [e, p])
    }

    /// The COINCIDENT of a point and an ellipse gets a parametric row with the dimension row and the row of the
    /// ellipse parameter. The point parameter is fixed, and the ellipse parameter gets the unknown after the members,
    /// with the value of the help parameter.
    #[test]
    fn a_point_on_an_ellipse_gets_a_parametric_row_and_one_more_unknown() {
        let (mut s, mut sub, [e, _]) = point_on_ellipse();
        assert!(s.process_for_resolve(&mut sub, false));
        let row = sub
            .rows
            .iter()
            .find(|r| r.parametric.is_some())
            .expect("a parametric row");
        let p = row.parametric.as_deref().expect("a parametric row");
        assert_eq!(p.count, 2);
        assert_eq!(row.numbers.len(), 2);
        assert_eq!(sub.v[row.v].statuses.len(), BASE_ROWS);
        let [first, second] = p.parameters;
        assert_eq!(
            (first.alias, first.numeric.fixed, first.numeric.column),
            (false, PARAMETER_FIXED, -1)
        );
        assert_eq!((second.alias, second.numeric.fixed), (true, 0));
        assert_eq!(second.numeric.column, sub.n - 1);
        assert_eq!(second.numeric.value, 0.5);
        assert_eq!(s.geometry(sub.record(second.record).node).kind, s.geometry(e).kind);
        assert!(first.numeric.allow_fixed && second.numeric.allow_fixed);
    }

    /// An ellipse has no discontinuity (`DCM2_geometry::is_discon`, 0x774ae0), and a point is not a parametric.
    #[test]
    fn an_ellipse_has_no_discontinuity() {
        let (s, _, [e, point]) = point_on_ellipse();
        assert_eq!(s.is_discon(e, "the test"), None);
        let other = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.is_discon(point, "the test")));
        assert!(other.is_err());
    }

    /// The jiggle sign of a help parameter on an ellipse with no zero curvature gives (u − t)·S, and
    /// `update_variables` adds v / S to the value and writes the help parameter of the data.
    #[test]
    fn the_jiggle_and_the_update_of_the_ellipse_parameter() {
        let (mut s, mut sub, _) = point_on_ellipse();
        assert!(s.process_for_resolve(&mut sub, false));
        let index = sub
            .rows
            .iter()
            .position(|r| r.parametric.is_some())
            .expect("a parametric row");
        let p = sub.rows[index].parametric.as_deref().expect("a parametric row").clone();
        let second = p.parameters[1];
        let c = usize::try_from(second.numeric.column).expect("a column");
        let scale = sub.record(second.record).parameter_scale;
        let mut v = vec![0.0; usize::try_from(sub.n).expect("n")];
        v[c] = 0.25;
        s.parametric_correct_jiggle_sign(&sub, &p, &mut v);
        let t = 0.5;
        assert_eq!(v[c].to_bits(), (((t + 0.25 / scale) - t) * scale).to_bits());
        s.parametric_update_variables(&mut sub, index, &v);
        let value = sub.rows[index]
            .parametric
            .as_deref()
            .expect("a parametric row")
            .parameters[1]
            .numeric
            .value;
        assert_eq!(value.to_bits(), (v[c] / scale + t).to_bits());
        let d = s.bonds[second.bond].d_node;
        let end = s.d_nodes[d].data.parameters[second.end].expect("the help parameter of the ellipse");
        assert_eq!(
            end.help.parameter(s.globals.apply_state, true).to_bits(),
            value.to_bits()
        );
        assert_eq!((end.status, end.mask & 1), (2, 1));
    }

    /// `solved` tests the first two rows with `tol1` and a third row with `tol2`. A NaN residual is solved.
    #[test]
    fn solved_tests_the_rows_with_the_two_tolerances() {
        let (mut s, mut sub, _) = point_on_ellipse();
        assert!(s.process_for_resolve(&mut sub, false));
        let row = sub
            .rows
            .iter()
            .find(|r| r.parametric.is_some())
            .expect("a parametric row")
            .clone();
        let p = row.parametric.as_deref().expect("a parametric row");
        let mut r = vec![0.0; 4];
        let [a, b] = [row.numbers[0], row.numbers[1]].map(|k| usize::try_from(k).expect("an active row"));
        r[a] = 0.5;
        assert!(s.parametric_row_solved(&row, p, &r, 1.0, 0.1));
        assert!(!s.parametric_row_solved(&row, p, &r, 0.4, 1.0));
        r[a] = f64::NAN;
        r[b] = 0.2;
        assert!(s.parametric_row_solved(&row, p, &r, 0.3, 0.1));
        assert!(!s.parametric_row_solved(&row, p, &r, 0.1, 0.3));
    }

    /// The slots of the Newton loop: `check_step` gives 2.0, `post_iteration_check` puts the value of the ellipse
    /// parameter into the period, `check_parameters` gives `true`, and `unfix_parameters` frees a parameter that is
    /// fixed during the solve.
    #[test]
    fn the_newton_slots_of_a_parametric_row() {
        let (mut s, mut sub, _) = point_on_ellipse();
        assert!(s.process_for_resolve(&mut sub, false));
        let index = sub
            .rows
            .iter()
            .position(|r| r.parametric.is_some())
            .expect("a parametric row");
        let p = sub.rows[index].parametric.as_deref().expect("a parametric row").clone();
        let mut delta = vec![0.25; usize::try_from(sub.n).expect("n")];
        assert_eq!(
            s.parametric_check_step(&sub, &p, &mut delta).to_bits(),
            2.0_f64.to_bits()
        );
        assert!(delta.iter().all(|&d| d == 0.25));
        assert!(s.parametric_check_parameters(&p));
        fn parameter(sub: &mut Subdiagram, index: usize) -> &mut NumericParameter {
            &mut sub.rows[index]
                .parametric
                .as_deref_mut()
                .expect("a parametric row")
                .parameters[1]
                .numeric
        }
        parameter(&mut sub, index).value = 7.0;
        assert!(!s.parametric_post_iteration_check(&mut sub, index, &delta, false));
        let zero = s.globals.resolutions.relative;
        let expected = crate::model::help_parameter::map_to_period(7.0, zero, core::f64::consts::TAU, 0.0);
        assert_eq!(parameter(&mut sub, index).value.to_bits(), expected.to_bits());
        parameter(&mut sub, index).fixed = PARAMETER_FIXED_DURING_SOLVE;
        let row = sub.rows[index].parametric.as_deref_mut().expect("a parametric row");
        assert!(System::<TestApp>::parametric_unfix_parameters(row));
        assert_eq!(row.parameters[1].numeric.fixed, 0);
    }

    /// The derivative row and the parameter row of a point on an ellipse: the derivatives of the point are the
    /// normal and the unit tangent of the ellipse at the help parameter, and the residuals are finite.
    #[test]
    fn the_jacobian_and_the_residuals_of_a_point_on_an_ellipse() {
        let (mut s, mut sub, _) = point_on_ellipse();
        assert!(s.process_for_resolve(&mut sub, false));
        let side = usize::try_from(sub.side).expect("a side");
        let mut j = dcm_matrix::Matrix::zeros(side, side);
        let mut limits = vec![0.0; usize::try_from(sub.n).expect("n")];
        let row = sub
            .rows
            .iter()
            .find(|r| r.parametric.is_some())
            .expect("a parametric row")
            .clone();
        s.parametric_write_derivative(&sub, &row, &mut j, &mut limits);
        let [a, b] = [row.numbers[0], row.numbers[1]].map(|k| usize::try_from(k).expect("an active row"));
        let p = row.parametric.as_deref().expect("a parametric row");
        let c = usize::try_from(p.parameters[1].numeric.column).expect("a column");
        assert!(j.get(a, c).expect("in J") != 0.0);
        assert!(j.get(b, c).expect("in J") != 0.0);
        let mut r = vec![f64::NAN; side];
        s.parametric_write_residual(&sub, &row, &mut r);
        assert!(r[a].is_finite() && r[b].is_finite());
    }

    /// The second derivatives of a point on an ellipse: for each component, H is symmetric and has the diagonal entry
    /// of the ellipse parameter. The component 3 writes nothing.
    #[test]
    fn the_second_derivatives_of_a_point_on_an_ellipse() {
        let (mut s, mut sub, _) = point_on_ellipse();
        assert!(s.process_for_resolve(&mut sub, false));
        let n = usize::try_from(sub.n).expect("n");
        let row = sub
            .rows
            .iter()
            .find(|r| r.parametric.is_some())
            .expect("a parametric row")
            .clone();
        let p = row.parametric.as_deref().expect("a parametric row");
        let c = usize::try_from(p.parameters[1].numeric.column).expect("a column");
        for k in 0..4 {
            let mut h = dcm_matrix::Matrix::zeros(n, n);
            let mut limits = vec![f64::MAX; n];
            s.parametric_write_2nd_derivatives(&sub, &row, k, &mut h, &mut limits);
            for i in 0..n {
                for j in 0..n {
                    assert_eq!(h.get(i, j).map(f64::to_bits), h.get(j, i).map(f64::to_bits));
                }
            }
            let diagonal = h.get(c, c).expect("in H");
            assert_eq!(diagonal != 0.0, k < 3, "the component {k}");
        }
    }

    /// `limit_dofs` of a free ellipse with one COINCIDENT: the angle and the two radii get the fixed type 2. With the
    /// angle and the two radii fixed before, nothing changes, and the result stays `true` (LABEL_61). With one more
    /// fixed centre component, the count reaches k and the result is `false`.
    #[test]
    fn limit_dofs_fixes_the_free_shape_of_an_ellipse() {
        let (s, mut sub, _) = point_on_ellipse();
        s.init_numerics(&mut sub);
        assert!(s.limit_dofs(&mut sub));
        assert_eq!(sub.g[0].fixed, [0, 0, 2, 2, 2]);
        sub.g[0].fixed = vec![0, 0, 1, 1, 1];
        assert!(s.limit_dofs(&mut sub));
        assert_eq!(sub.g[0].fixed, [0, 0, 1, 1, 1]);
        sub.v.push(sub.v[0].clone());
        assert!(!s.limit_dofs(&mut sub));
    }

    /// A clamped spline with simple inner knots has no discontinuity. An inner knot with the multiplicity of the
    /// degree is one discontinuity, and the end knots do not count.
    #[test]
    fn the_discontinuities_of_a_spline_are_its_inner_knots_of_full_multiplicity() {
        let curve = |degree: usize, knots: &[f64]| {
            let n = knots.len() - degree - 1;
            BsCurve::new(degree, knots.to_vec(), vec![[0.0, 0.0, 1.0]; n])
        };
        assert_eq!(
            spline_discontinuity_count(&curve(3, &[0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0])),
            0
        );
        assert_eq!(
            spline_discontinuity_count(&curve(2, &[0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0])),
            1
        );
        assert_eq!(
            spline_discontinuity_count(&curve(1, &[0.0, 0.0, 0.25, 0.5, 1.0, 1.0])),
            2
        );
    }

    /// The side of a dimension end follows the bits 0x10 and 0x20 of its flag word.
    #[test]
    fn the_discontinuity_side_of_an_end() {
        assert_eq!(end_discon_side(0), NO_DISCON_SIDE);
        assert_eq!(end_discon_side(0x10), 1);
        assert_eq!(end_discon_side(0x30), 0);
    }
}
