//! `DCM2_subdiagram::process_for_resolve(bool)` (0xac7e40): the unknowns and the matrix rows of a subdiagram.
//!
//! The function gives each component of each g record a column. A member component that a constraint constrains
//! gets the next unknown (0, 1, 2, and so on, in the order of the records). Each component of a fixed neighbour, and
//! each member component that no constraint constrains, gets the next negative column (−1, −2, and so on). Then each
//! v record that is required gets a matrix row, with the next row numbers.
//!
//! The slice has only points and lines, and only distances, angles, and coincidents. A path of the original for
//! other nodes stops with a named panic.
//!
//! # The measured records of `o4_tangent_circles` (task N.3, with `gdb`)
//!
//! The subdiagram has the member circle 2, the v records 10, 15, and 11, and the fixed neighbours line 1 and
//! point 4. The rows are in the order of the list at +304 (the last row first). The radius row has the vtable
//! 0xde9250, and a `DCM2_dimension_row` has the vtable 0xde8f90.
//!
//! | `anti_coi` (byte 6) | n, m, s, +168 | circle 2: columns, fixed types, owned | rows (row numbers) |
//! |---|---|---|---|
//! | 1 (the calls 1 and 2) | 1, 2, 2, 4 | −3 −4 0, 1 1 0, no no yes | radius (1), tangent 10 (0) |
//! | 0 (the call 3) | 3, 4, 4, 4 | 0 1 2, 0 0 0, no no yes | radius (3), concentric 15 (1 2), tangent 10 (0) |
//!
//! The line 1 has the columns −1 −2 and the angle scale 0.15915494309189535 (S/(2π) with S = 1). The point 4 has
//! the columns −3 −4. The angle scale of the circle and of the point is 1.0.
//!
//! The cause (measured with `gdb`, refer to `numeric/equivalence.rs`): in each call, `remove_equivalence_with(point
//! 4)` gives the centre components of the circle the owner (+24) of the point 4 and moves the circle onto the point.
//! With `anti_coi`, `find_dof` copies the columns and the fixed types of the point 4, and `allocate_equivalence_bond`
//! of `d_node_diag_row` gives the concentric 15 no row, because the two centres have one column. With `anti_coi`
//! clear, the member loop does not read the owner, and `d_node_overdef_row` makes two rows for the concentric.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::children::{Record, index_record};
use super::equal_derivative_row::EqualDerivativeRow;
use super::parameter_row::{ParameterRow, ParameterRowKind};
use super::parametric_row::{ParametricRow, SubdiagramParameter};
use super::row_lists::{ListOwner, RowList, VariableRow};
use super::singular_tangent_row::{SingularRowState, SingularTangentRow};
use super::subdiagram::{NumericG, NumericV, Subdiagram};
use crate::construct::spline_root::PN_DEFAULT;
use crate::measure::residual::effective_type;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::arc_length::closest_equivalent_angle;
use crate::system::equal_distance::EqualSizeKind;
use crate::system::no_cache::LineRead;
use crate::system::nodes::{Bond, DNode, GNode, VNode};
use crate::system::partition::measures::point_on_curve;
use crate::system::{Partition, System};

/// The fixed type 1 (`DCM2_sub_fixed_type`): `initialise` (0x74cfc0) gives it to each component of a fixed neighbour.
pub const FIXED_NEIGHBOUR: i32 = 1;

/// The fixed type 3: `process_for_resolve` gives it to a member component that no constraint constrains.
pub const UNCONSTRAINED: i32 = 3;

/// The fixed type 4: `process_for_resolve` gives it to each component of a record with the index 0.
pub const NO_INDEX: i32 = 4;

/// The type bits of a set (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The period of an ellipse: `DCM2_ellipse::parametric_period` (0x43c310)
const ELLIPSE_PERIOD: f64 = std::f64::consts::TAU;

/// The factor of the upper parametric limit in `initialise_rigid_centre` (0xaaf3e0): the double 0.69827 at 0xba80f8.
const RIGID_CENTRE_FACTOR: u64 = 0x3fe6_583a_53b8_e4b8;

/// The scales of `init_numerics` (0xacc330) that `init_numeric_g` reads.
#[derive(Clone, Copy, Debug)]
struct RecordScales {
    /// The centre of the box (+288)
    centre: Vec2,
    /// S/(2π) (+400)
    angle_scale: f64,
    /// 0.01·S² (+408): the curvature scale of `set_curvature_scale` (0xaad3f0) for an equal curvature
    curvature_scale: f64,
    /// 0.01·S³ (+416): the scale of `set_curvature_derivative_scale` (0xaad4c0) for an equal curvature derivative
    curvature_derivative_scale: f64,
    /// The size S (+240)
    size: f64,
    /// The last derivative scale (+432): S
    scale: f64,
}

/// The effective types that `component_constrained` (0xab5fc0) accepts at once (the mask 0x8005: 0, 2, and 15).
const CONSTRAINING_TYPES: u32 = 0x8005;

/// A matrix row of the row list at +304: in the slice, a `DCM2_dimension_row` (vtable 0xde8f90) that
/// `DCM2_subdiagram::d_node_row` makes for a d node, or a `DCM2_radius_row` (vtable 0xde9250, constructor 0x6da440)
/// for an r node.
#[derive(Clone, PartialEq, Debug)]
pub struct MatrixRow {
    /// The index of the v record of the row
    pub v: usize,
    /// The v node of the row: a d node for a dimension row, and an r node for a radius row
    pub d: VNode,
    /// The row number of each row (+56, the count at +64). −1 for a row that is not active.
    pub numbers: Vec<i32>,
    /// The fields of a `DCM2_pp_on_l_row` (vtable 0xdeab20), or `None` for the other classes
    pub pp_on_l: Option<super::pp_on_l::PpOnL>,
    /// The fields of a `DCM2_singular_tangent_row` (vtable 0xdea860), or `None` for the other rows. The row has no
    /// d node of its own (slot 656 gives null). `d` and `v` give the v record that the row attaches to.
    pub singular: Option<SingularTangentRow>,
    /// The star (+72) of a `DCM2_star_row`, or `None` for the other rows: a pattern star for a `DCM2_pattern_row`
    /// (vtable 0xdea2e0), a symmetry star for a `DCM2_symmetry_row` (vtable 0xdea020). The row has no d node of its own
    /// (slot 656 gives null). `d` gives the first star d node (+528 of the star), and `v` its v record. If +528 has no
    /// v record, `v` gives the first record of +536 and +544 (refer to `System::make_star_row`).
    pub pattern: Option<Id<GNode>>,
    /// The v records of the three star d nodes of a star row, or none for the other rows. The constructor of the
    /// star row (0x6da650) calls `set_matrix_row` (0x74e510) on each of these records, thus the matrix row (+8) of
    /// each record is the star row (refer to [`Self::attaches`]).
    pub star_records: Vec<usize>,
    /// The fields of a `DCM2_parametric_row` (vtable 0xdeb0a0), or `None` for the other rows. `d` is the d node of
    /// the row (slot 656 is the `my_dnode` of a dimension row).
    pub parametric: Option<Box<ParametricRow>>,
    /// The star of a `DCM2_midstar_row` (vtable 0xdee000), or `None` for the other rows. The row is a dimension row of
    /// its d node `d` with its own slots: refer to `numeric/midstar_row.rs`.
    pub midstar: Option<Id<GNode>>,
    /// The fields of a `DCM2_equal_derivative_row` (vtable 0xdf0680) and its subclasses, or `None` for the other rows.
    /// `d` is the internal d node of the row. Refer to `numeric/equal_derivative_row.rs`.
    pub equal_derivative: Option<Box<EqualDerivativeRow>>,
    /// The fields of a `DCM2_fixed_parameter_row` (vtable 0xded7c0) or a `DCM2_equal_parameter_row` (vtable 0xdeda80),
    /// or `None` for the other rows. `d` is the PARAMETER_VALUE d node of the row. Refer to `numeric/parameter_row.rs`.
    pub parameter: Option<Box<ParameterRow>>,
    /// The fields of a `DCM2_scale_row` (vtable 0xdeca00), or `None` for the other rows. The row has no v record:
    /// `v` is `usize::MAX`, and no slot of the row reads `d`. Refer to `numeric/scale_row.rs`.
    pub scale: Option<super::scale_row::ScaleRow>,
    /// The fields of a `DCM2_pgm_loop_dimension_row` (vtable 0xdf2220), or `None` for the other rows. The row has no
    /// v record: `v` is `usize::MAX`, and no slot of the row reads `d`. Refer to `pgm/loop_row.rs`.
    pub loop_row: Option<Box<crate::pgm::loop_row::LoopRow>>,
    /// The fields of a `DCM2_curve_length_row` (vtable 0xdf1c80), or `None` for the other rows. `d` is the curve
    /// length d node of the row. Refer to `numeric/curve_length_row.rs`.
    pub curve_length: Option<Box<super::curve_length_row::CurveLengthRow>>,
    /// The byte +69: the occurrence path of `solve_constraints` (0x765850, LABEL_149) sets it when it adds a row
    /// that the Newton loop removed, and `remove_overconstraining_equation` (0x765490) does not remove such a row.
    /// The constructor (0x6da2b0) writes the word +68 = 257, thus the byte is 1 (measured with `gdb`). The port
    /// writes `false`: the occurrence path of `solve_constraints` (0x766e70, decompiled line 457) clears the byte of
    /// each row before the first call of `remove_overconstraining_equation`, which is its only caller.
    pub occ: bool,
}

impl MatrixRow {
    /// `DCM2_matrix_row::DCM2_matrix_row(v, first, list, flags, k)` (0x6da2b0) with a v record: each row with the
    /// status 2 or 3 gets the next number from `first`. The other rows get −1. O(k).
    #[must_use]
    pub fn of_record(index: usize, v: &NumericV, first: i32) -> Self {
        let mut next = first;
        let numbers = v
            .statuses
            .iter()
            .map(|&status| {
                if matches!(status, 2 | 3) {
                    next += 1;
                    next - 1
                } else {
                    -1
                }
            })
            .collect();
        Self {
            v: index,
            d: v.node,
            numbers,
            pp_on_l: None,
            singular: None,
            pattern: None,
            star_records: Vec::new(),
            parametric: None,
            midstar: None,
            equal_derivative: None,
            parameter: None,
            scale: None,
            loop_row: None,
            curve_length: None,
            occ: false,
        }
    }

    /// `true` if the matrix row of the v record `i` (+8 of the record, which `set_matrix_row` writes) is this row:
    /// `i` is the record of the row, or a record of a star d node of a star row. O(1).
    #[must_use]
    pub fn attaches(&self, i: usize) -> bool {
        self.v == i || self.star_records.contains(&i)
    }

    /// `DCM2_matrix_row::DCM2_matrix_row(null, first, list, flags, k)` (0x6da2b0) with no v record: the k rows get
    /// the numbers `first` to `first + k − 1`, and no record gets `set_nrows`. `index` and `node` give the fields `v`
    /// and `d` of the port. O(k).
    #[must_use]
    pub fn without_record(index: usize, node: VNode, k: usize, first: i32) -> Self {
        let mut next = first;
        let numbers = (0..k)
            .map(|_| {
                next += 1;
                next - 1
            })
            .collect();
        Self {
            v: index,
            d: node,
            numbers,
            pp_on_l: None,
            singular: None,
            pattern: None,
            star_records: Vec::new(),
            parametric: None,
            midstar: None,
            equal_derivative: None,
            parameter: None,
            scale: None,
            loop_row: None,
            curve_length: None,
            occ: false,
        }
    }

    /// The d node of a dimension row. O(1).
    ///
    /// # Panics
    ///
    /// For a radius row, a singular tangent row, a pattern row, a parametric row, and a scale row. `reader` names the
    /// function of the original that reads the row, with its address.
    #[must_use]
    pub fn d_node(&self, reader: &str) -> Id<DNode> {
        assert!(
            self.scale.is_none(),
            "{reader} of a scale row (vtable 0xdeca00) is not in the slice"
        );
        assert!(
            self.loop_row.is_none(),
            "{reader} of a PGM loop dimension row (vtable 0xdf2220) has no port (task C.1mg)"
        );
        assert!(
            self.parametric.is_none(),
            "{reader} of a parametric row: the slot of DCM2_parametric_row (vtable 0xdeb0a0) comes with task N.3"
        );
        assert!(
            self.singular.is_none(),
            "{reader} of a singular tangent row (vtable 0xdea860) comes with task N.3 (part s)"
        );
        assert!(
            self.pattern.is_none(),
            "{reader} of a pattern row (vtable 0xdea2e0) comes with task B.4 (part u)"
        );
        match self.d {
            VNode::D(d) => d,
            VNode::R(_) => panic!("{reader} of a radius row (vtable 0xde9250) comes with task N.3"),
        }
    }

    /// The numeric parameters of the row: slot 216 (`n_numeric_parameters`) gives their count, and slot 224
    /// (`numeric_parameter(i)`) gives each. A parametric row has two (0x6cf9f0), an equal derivative row has one
    /// (0x6cfc10, 0x6cfa90), and the other rows have none (0x6cf9d0). O(1).
    #[must_use]
    pub fn numeric_parameters(&self) -> &[SubdiagramParameter] {
        if let Some(p) = &self.parametric {
            &p.parameters[..p.n_numeric_parameters()]
        } else if let Some(e) = &self.equal_derivative {
            core::slice::from_ref(&e.parameter)
        } else if let Some(c) = &self.curve_length {
            &c.parameters
        } else {
            &[]
        }
    }

    /// The identity of the numeric parameters of the row: the heap address of the box of the parametric row or of
    /// the equal derivative row, or `None` for a row with no numeric parameter. O(1).
    ///
    /// The original keeps a pointer to each numeric parameter (`save_parameters`, 0xaa0690). A box does not move when
    /// [`crate::numeric::subdiagram::Subdiagram::set_construction_order`] moves the rows, thus the address finds the
    /// same parameters after a new order of the rows.
    #[must_use]
    pub fn parameters_key(&self) -> Option<usize> {
        if let Some(p) = &self.parametric {
            Some(std::ptr::from_ref::<ParametricRow>(&**p).addr())
        } else if let Some(c) = &self.curve_length {
            Some(std::ptr::from_ref::<super::curve_length_row::CurveLengthRow>(&**c).addr())
        } else {
            self.equal_derivative
                .as_ref()
                .map(|e| std::ptr::from_ref::<EqualDerivativeRow>(&**e).addr())
        }
    }

    /// The numeric parameters of the row, refer to [`Self::numeric_parameters`]. O(1).
    pub fn numeric_parameters_mut(&mut self) -> &mut [SubdiagramParameter] {
        if let Some(p) = &mut self.parametric {
            let n = p.n_numeric_parameters();
            &mut p.parameters[..n]
        } else if let Some(e) = &mut self.equal_derivative {
            core::slice::from_mut(&mut e.parameter)
        } else if let Some(c) = &mut self.curve_length {
            &mut c.parameters
        } else {
            &mut []
        }
    }

    /// `DCM2_matrix_row::n_active_rows()`: the number of rows with a number of 0 or more. O(k).
    #[must_use]
    pub fn n_active_rows(&self) -> i32 {
        i32::try_from(self.numbers.iter().filter(|&&n| n >= 0).count()).unwrap_or(i32::MAX)
    }
}

/// `DCM2_numeric_v::required(false)` (0x74e4b0): the largest row status is 2 or 3. O(k) in the rows.
#[must_use]
pub fn required(v: &NumericV) -> bool {
    let largest = v.statuses.iter().copied().max().unwrap_or(0);
    largest != 0 && matches!(largest, 2 | 3)
}

/// `DCM2_numeric_g::angle_component()` (0x74d520) and `DCM2_subdiagram::angle_component` for a type: 2 for the mask
/// 0x4080788, 1 for the types 1 and 16, and −1 for the other types. O(1).
///
/// A parametric type (the mask 0x340070) asks the offset base of the node and the members of the subdiagram: use
/// [`System::subdiagram_angle_component`] for a node.
///
/// # Panics
///
/// For a parametric type.
#[must_use]
pub fn angle_component(kind: GeometryKind) -> i32 {
    let Some(bit) = u32::try_from(kind.0).ok().filter(|&k| k <= 26).map(|k| 1_u64 << k) else {
        return -1;
    };
    assert!(
        bit & 0x34_0070 == 0,
        "angle_component (0x74d520) of a parametric geometry is not in the slice"
    );
    if bit & 0x408_0788 != 0 {
        2
    } else if bit & 0x1_0002 != 0 {
        1
    } else {
        -1
    }
}

/// `DCM2_subdiagram::set_curvature_scale(g, ng)` (0xaad3f0) for a plain g node: the curvature scale (+56 of the
/// numeric geometry) becomes 1.0. O(1).
///
/// The original writes the scale +408 of the subdiagram only if slot 2192 (`equal_cur`) gives a curvature, or slot
/// 2264 (`scalar_value_g_node`) gives a node with the type 75 at +528. The two slots of a plain `DCM2_g_node`
/// (0x277570 and 0x277610) give null, and the slice has no other g node class.
pub fn set_curvature_scale(r: &mut NumericG) {
    r.curvature_scale = 1.0;
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::process_for_resolve(anti_coi)` (0xac7e40). The result is 1 if the rows and the unknowns are
    /// consistent (`verify_row_numbers`). O(n + m) in the records and the rows.
    ///
    /// 1. `init_numerics` (slot 0) initialises the records. n and m become 0.
    /// 2. `remove_children` makes the child records, and the rigid distances change nothing in the slice (refer to
    ///    [`Self::process_children`]). After `fix_scaling_freedom`, [`Self::sort_equivalences`] and
    ///    [`Self::remove_equivalences`] give the owners of the components. Then [`Self::solve_symmetries`] moves the
    ///    partners of the symmetry stars, and [`Self::align_children`] and `initialise_rigid_centres` follow.
    /// 3. Each component of a fixed neighbour gets the next negative column.
    /// 4. A component of a child record (+60) gets the column and the fixed type of the component of its parent, if
    ///    the parent has it. Each other member component that a constraint constrains gets the next unknown, else a
    ///    negative column. With `anti_coi`, `set_anti_coi` runs for each member, and a component of a different owner
    ///    gets the column and the fixed type of the owner ([`Self::find_dof`]).
    /// 5. Each required v record gets a matrix row (`d_node_overdef_row` with +374 set, else `d_node_diag_row`).
    /// 6. The angle scale of each member with an angle unknown comes from the angle array of step 4.
    /// 7. Slot 272 of each row ([`Self::allocate_row_variables`]): the help parameters of a parametric row get the
    ///    next unknowns. A free scaling freedom asks [`Self::scale_row_allowed`]. Then +156 gets m, +164 gets max(m,
    ///    n), and +168 gets the number of negative columns.
    ///
    /// # Panics
    ///
    /// For each path that the slice does not have: the scale row, and the panics of the steps.
    pub fn process_for_resolve(&mut self, s: &mut Subdiagram, anti_coi: bool) -> bool {
        self.init_numerics(s);
        s.n = 0;
        s.m = 0;
        self.process_children(s);
        self.fix_rigid_motions_for_resolve(s);
        let scaling_fixed = self.fix_scaling_freedom(s);
        self.sort_equivalences(s);
        self.remove_equivalences(s);
        self.solve_symmetries(s);
        self.align_children(s);
        self.initialise_rigid_centres(s);
        let mut angle_scales = vec![-1.0_f64; 6 * s.g.len()];
        let mut next_fixed = -1_i32;
        s.non_rigid = 0;
        for j in 0..s.fixed.len() {
            let k = self.geometry(s.fixed[j].node).kind.freedoms();
            for c in 0..usize::try_from(k).unwrap_or(0) {
                let r = &mut s.fixed[j];
                if r.index == 0 {
                    r.fixed[c] = NO_INDEX;
                    continue;
                }
                // A component with a different owner (`remove_fixed_equivalence_with`) gets the column of the owner.
                if !r.owned[c] {
                    self.find_dof_of(s, Record::Fixed(j), c);
                    continue;
                }
                r.columns[c] = next_fixed;
                next_fixed -= 1;
                // `non_rigid_component` (0x74d830) is false for a point and a line.
            }
        }
        for i in 0..s.g.len() {
            if anti_coi {
                self.set_anti_coi(s, i);
            }
            let g = s.g[i].node;
            let k = self.subdiagram_n_freedoms(s, g);
            for c in 0..k {
                let r = &mut s.g[i];
                if r.index == 0 {
                    r.fixed[c] = NO_INDEX;
                    continue;
                }
                // A child record (+60) gets the column and the fixed type of the component of its parent, if the
                // parent has the component (decompiled lines 295 to 303).
                let own_parent = r.children;
                if own_parent != 0 {
                    let parent = s.record(index_record(own_parent));
                    if parent.columns.len() > c {
                        let (column, fixed) = (parent.columns[c], parent.fixed[c]);
                        let r = &mut s.g[i];
                        r.columns[c] = column;
                        r.fixed[c] = fixed;
                        continue;
                    }
                }
                let r = &mut s.g[i];
                if r.fixed[c] != 0 {
                    r.columns[c] = next_fixed;
                    next_fixed -= 1;
                    continue;
                }
                let component = i32::try_from(c).unwrap_or(i32::MAX);
                if anti_coi && !r.owned[c] {
                    self.find_dof_with_angle_scale(s, i, c, &mut angle_scales);
                    continue;
                }
                if !self.component_constrained(s, g, component) {
                    let r = &mut s.g[i];
                    r.columns[c] = next_fixed;
                    next_fixed -= 1;
                    r.fixed[c] = UNCONSTRAINED;
                    continue;
                }
                let column = s.n;
                if self.subdiagram_angle_component(s, g) == component {
                    angle_scales[usize::try_from(column).unwrap_or(0)] = s.g[i].angle_scale;
                }
                s.n = column + 1;
                s.g[i].columns[c] = column;
            }
        }
        self.make_rows(s, false);
        self.copy_angle_scales(s, &angle_scales);
        // Slot 432 of each row gives 1 (`get_parameters` of a parameter row). Then slot 272 (`allocate_variables`) of
        // each row gives the help parameters their unknowns after the unknowns of the members. The slot 432 of a
        // parameter row and of a `DCM2_sing_tang_para_row` reads only the parametric rows, thus their order in the
        // walk does not change the result.
        self.parameter_get_parameters(s);
        self.singular_get_parameters(s);
        Self::allocate_row_variables(s);
        if !scaling_fixed && self.scale_row_allowed(s) {
            self.make_scale_row(s, "process_for_resolve", 0xac_8c8b);
        }
        s.m_156 = s.m;
        s.side = s.m.max(s.n);
        s.fixed_components = !next_fixed;
        true
    }

    /// `DCM2_subdiagram::process_for_compute(limited, out, pruned, translations)` (0xac8e20): the unknowns and the
    /// rows of a pass of `DCM2_subdiagram::compute`. The result is the pair (result, out flag). The out flag is the
    /// third `bool` of `solve_numerically`. O(n + m) in the records and the rows.
    ///
    /// The constructor of the subdiagram (0xabd7d0) writes 0 into the byte +381 and −1 into the dword +384, and the
    /// port has no writer of them. Thus the path with the byte +381 clear runs, and `restrict_pair_freedoms`
    /// (0x455fe0) and `constrain_pair_freedoms` (0x456250) return at once. The byte +376 is `use_t_nodes`, which is
    /// false in the port. The pointer +184 is null (measured).
    ///
    /// 1. `init_numerics` (slot 0), and n and m become 0. `remove_children` changes nothing (refer to
    ///    [`Self::process_children`]).
    /// 2. [`Self::fix_translational_freedom`] and [`Self::fix_rotational_freedom`] change nothing if the subdiagram
    ///    has fixed neighbours. Else they fix the rigid motions with the fixed type 2. [`Self::fix_scaling_freedom`]
    ///    gives the flag of the scale row. Then [`Self::remove_equivalences`] (with no new sort of the
    ///    equivalences), [`Self::prune_equivalences`], and [`Self::solve_symmetries`] (decompiled lines 189 thru
    ///    191). `remove_children` can move a split parent onto its child, and `solve_symmetries` then moves the
    ///    partner of a symmetry star back onto its symmetric position (measured with `gdb` in the CAD model of
    ///    seed 1322: `update_components` from 0xac8ef8 writes the slot 0 of the line app#40 again).
    /// 3. Each component of a fixed neighbour (`fixed_freedoms`, 0xab7e50) that the record owns gets the next negative
    ///    column. A component of a different owner gets the column of the owner ([`Self::find_dof_of`]).
    /// 4. Each member gets `set_anti_coi`. Each member component gets a column, as in
    ///    [`Self::process_for_resolve`]. A free component of a different owner gets `find_dof`, and with a member
    ///    owner also the angle scale ([`Self::find_dof_with_angle_scale`]). The angle array starts with 1.0 in each
    ///    of its 6 × (number of members) entries. In `c8_rectangle`, the angle of a line gets the column of the angle
    ///    of the parallel line (measured with `gdb`: n = 7). In `p4_linear_pattern_numeric`, the angle step of
    ///    `remove_equivalence_with` gives the angle component 1 of the linear pattern the owner line 1 (a fixed
    ///    neighbour), and `find_dof` gives it the column −4 and the fixed type 1 of the line. The offset component 0
    ///    of the pattern gets the unknown 0, and the point 3 gets the unknowns 1 and 2 (measured with `gdb`: n = 3,
    ///    m = 3, in the four calls of the two solves).
    /// 5. Each required v record gets a row (`d_node_compute_row`, 0xac5630). An e record gets its equation row in the
    ///    sequence of the v array (the decompiled lines 380 to 419), as in `process_for_resolve`: refer to
    ///    `make_equation_rows` of `system::local_subdiagram`. `recalculate_scales` (slot 680,
    ///    0x456710) of a `DCM2_dimension_row` does nothing, and of a `DCM2_equal_curvature_row` (0x6e35a0) calls
    ///    `set_scale_factor(false)`. The rows have the numbers 0 to m − 1
    ///    (`verify_row_numbers`). +156 gets m and +160 gets 0. No row has the type 45 (slot 416 gives 0).
    /// 6. +256 gets the largest absolute value of the dimensions ([`Self::largest_dimension_value`]).
    /// 7. [`Self::update_number_size`] (0xabd160) acts only for the last commands 4 and 7. The angle scale of each
    ///    member with an angle unknown comes from the angle array. Slot 432 of each row gives 1, and slot 272
    ///    ([`Self::allocate_row_variables`]) gives the unknowns of the help parameters of a parametric row.
    /// 8. The scale row is not necessary if the scaling freedom is fixed, if m ≥ n, or if
    ///    [`Self::scale_row_allowed`] gives `false`. Last, s = max(m, n), and
    ///    `initialise_variables` (0x75ee70) calls the vtable offset 2072 of each member, which is empty: 0x5e8270 for
    ///    the base `DCM2_g_node` and a pattern star, and `DCM2_pattern_node::initialise_variable` (0x79d990, one `ret`) for
    ///    a linear pattern (measured with `gdb` in the vtables of the loaded library). A variable g node measures its
    ///    value from its v node (refer to `initialise_variables`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::limit_dofs`], [`Self::prune_subdiagram_for_fixed_hp_pass`] (with `fixed_hp` and the
    /// byte +448), `translations`, a dimension with the bit 4 of +296, a scale row, and the panics of the steps. With
    /// the byte +448, the records of the fixed help points come first ([`Self::add_fixed_hp_records`]).
    pub fn process_for_compute(
        &mut self,
        p: Id<Partition>,
        s: &mut Subdiagram,
        limited: bool,
        fixed_hp: bool,
        translations: bool,
    ) -> (bool, bool) {
        // The start of `init_numerics` (0xacc330): the records of the fixed help points with the byte +448.
        self.add_fixed_hp_records(s);
        self.init_numerics(s);
        s.n = 0;
        s.m = 0;
        if fixed_hp && s.fixed_hp_pass {
            self.prune_subdiagram_for_fixed_hp_pass(s);
        }
        self.process_children(s);
        self.fix_translational_freedom(s, translations);
        let _ = self.fix_rotational_freedom(s);
        let scaling_fixed = self.fix_scaling_freedom(s);
        self.remove_equivalences(s);
        let _ = self.prune_equivalences(s);
        self.solve_symmetries(s);
        self.align_children(s);
        self.initialise_rigid_centres(s);
        let limit = limited && self.attempt_limited_dof_pass(s) && self.limit_dofs(s);
        let mut angle_scales = vec![1.0_f64; 6 * s.g.len()];
        let mut next_fixed = -1_i32;
        for j in 0..s.fixed.len() {
            let k = self.geometry(s.fixed[j].node).kind.freedoms();
            for c in 0..usize::try_from(k).unwrap_or(0) {
                if !s.fixed[j].owned[c] {
                    self.find_dof_of(s, Record::Fixed(j), c);
                    continue;
                }
                s.fixed[j].columns[c] = next_fixed;
                next_fixed -= 1;
            }
        }
        for i in 0..s.g.len() {
            let g = s.g[i].node;
            self.set_anti_coi(s, i);
            for c in 0..self.subdiagram_n_freedoms(s, g) {
                let r = &mut s.g[i];
                if r.fixed[c] != 0 {
                    r.columns[c] = next_fixed;
                    next_fixed -= 1;
                    continue;
                }
                // Decompiled lines 286 to 320: an owner that is a fixed neighbour (+64 < 0) gives `find_dof`. Then a
                // component of the stack "removed" of a last chance (`is_removed`, 0x676560) gets a fixed column and
                // the fixed type 4. Then a different member owner gives `find_dof` and the angle scale.
                if !r.owned[c] && r.owners[c] < 0 {
                    self.find_dof(s, i, c);
                    continue;
                }
                if s.removed_components
                    .as_ref()
                    .is_some_and(|removed| removed.is_removed(g, c))
                {
                    let r = &mut s.g[i];
                    r.columns[c] = next_fixed;
                    next_fixed -= 1;
                    // `DCM2_numeric_g::set_fixed` (0x74d4b0) writes nothing for a component outside the record.
                    if let Some(fixed) = r.fixed.get_mut(c) {
                        *fixed = 4;
                    }
                    continue;
                }
                let r = &mut s.g[i];
                if !r.owned[c] {
                    self.find_dof_with_angle_scale(s, i, c, &mut angle_scales);
                    continue;
                }
                let component = i32::try_from(c).unwrap_or(i32::MAX);
                if !self.component_constrained(s, g, component) {
                    let r = &mut s.g[i];
                    r.columns[c] = next_fixed;
                    next_fixed -= 1;
                    r.fixed[c] = UNCONSTRAINED;
                    continue;
                }
                let column = s.n;
                if self.subdiagram_angle_component(s, g) == component {
                    angle_scales[usize::try_from(column).unwrap_or(0)] = s.g[i].angle_scale;
                }
                s.n = column + 1;
                s.g[i].columns[c] = column;
            }
        }
        self.make_rows(s, true);
        s.m_156 = s.m;
        s.m_160 = 0;
        s.size_256 = self.largest_dimension_value(s);
        self.update_number_size(p, s);
        self.copy_angle_scales(s, &angle_scales);
        // Decompiled lines 736 thru 780: slot 432 of each row gives 1 (`get_parameters` of a parameter row), and slot
        // 272 (`allocate_variables`) of each row gives the help parameters of a parametric row their unknowns after the
        // unknowns of the members. The list +320 is empty. A `DCM2_sing_tang_para_row` also gets its help parameter.
        self.parameter_get_parameters(s);
        self.singular_get_parameters(s);
        Self::allocate_row_variables(s);
        if !scaling_fixed && s.m < s.n && self.scale_row_allowed(s) {
            // LABEL_188: the qword +152 gets (1, 1), thus m and +156 increase by 1.
            self.make_scale_row(s, "process_for_compute", 0xac_9f37);
            s.m_156 += 1;
        }
        s.side = s.m.max(s.n);
        self.initialise_variables(s);
        (true, limit)
    }

    /// `DCM2_subdiagram::initialise_variables()` (0x75ee70): the vtable offset 2072 (slot 259) of each member, from
    /// the record 0. The function is empty for each class except `DCM2_variable_g_node::initialise_variable`
    /// (0xb7def0), `DCM2_equal_dist::initialise_variable` (0x483d90, [`Self::equal_dist_initialise_variable`] with
    /// the component 0 of the record free), and `DCM2_equal_dir::initialise_variable` (0x481ef0,
    /// [`Self::equal_dir_initialise_variable`]). `solve_constraints` (0x765850) has an inline copy of the same loop
    /// after its accuracies. O(n) in the members.
    ///
    /// A variable with a v node (+528) gets the value v of its present state (`DCM2_variable::value(true)`), then
    /// `measure_value_from_vnode(&v, variable_v)` (0xb7d030): if the variable of the v node is the node itself, slot
    /// 94 of the v node with its cf node (+128) writes the measured value into v ([`Self::d_required_value`]). For an
    /// angle d node (slot 105) the measured value becomes `D3U_closest_equivalent_angle(v, c, R)`, with c the value of
    /// the present state and R the relative resolution (manager globals +104). Slot 368 (`preserve_winding`) gives 0
    /// (0x615c10), but 1 for the winding angle g node of an arc length (0x287c60): then v becomes
    /// `D3U_closest_equivalent_angle(v, c, A)` with the angular resolution A (+96). Then slot 369 (`set_value(v, 0,
    /// 0)`). A failed measure keeps the value of the present state. A free variable does not change.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 3065 (step 137): the first residual of the equation row
    /// reads the variable 27 with the measured value 0x3ff114175672ac61 of its DISTANCE 25, not the value
    /// 0x3ff121fc4bce0c34 of the last solve.
    ///
    /// # Panics
    ///
    /// For the variable g node of a chain (task K.6c). The variable of an r node measures its r node
    /// ([`Self::r_required_value`]).
    pub fn initialise_variables(&mut self, s: &Subdiagram) {
        let in_subdiagram = |d| s.v.iter().any(|v| v.node == VNode::D(d));
        let r_in_subdiagram = |x| s.v.iter().any(|v| v.node == VNode::R(x));
        for r in &s.g {
            let free = r.fixed.first().is_none_or(|&x| x == 0);
            self.initialise_variable(r.node, free, &in_subdiagram, &r_in_subdiagram);
        }
    }

    /// `DCM2_subdiagram::non_incremental_compute()` (0x75eec0), slot 78 of a numeric node
    /// (`DCM2_numerical_g_node::non_incremental_compute`, 0x35d650) in `compute_incremental_core` (0x65a900). O(n) in
    /// the members.
    ///
    /// For each member, from the record 0: a regenerated parametric (`a_regenerated_parametric(false)`) gets
    /// `regenerate_during_compute(true, false)`. Then slot 259 (`initialise_variable`) of slot 309 (`variable_g`: the
    /// node for a variable g node, else null) and of slot 266 (`equal_size`: the node for an equal size, else null).
    ///
    /// The subdiagram is not in a process: `reset_flags` (0xabb690) at the end of `resolvable` and of `tidy_up`
    /// cleared the record pointers of the g nodes (+296) and of the v nodes (+136). Thus each equal distance is free
    /// (`DCM2_equal_dist::initialise_variable`, 0x483d90, tests the pointer +296 first), and no d node has a v record
    /// (slot 103). An equal distance with hes nodes then gets the size 0.0 from `average_in_subdiagram` (0x483c80).
    /// Measured with `gdb` in the CAD model of the seed 1377 (the first drag): the equal distance of the DISTANCE
    /// between the points app#31 and app#19 gets +552 = 0.0 here, and the next `failing_constraints` (0x4359f0) finds
    /// that DISTANCE not satisfied (its slot 95 gives 0.0).
    ///
    /// # Panics
    ///
    /// For the variable g node of a chain (task K.6c), for the panics of the slot 259 of the equal sizes, and for the
    /// panics of `regenerate_during_compute`.
    pub fn subdiagram_non_incremental_compute(&mut self, s: &Subdiagram) {
        for r in &s.g {
            let v = r.node;
            if self.a_regenerated_parametric(v, false) {
                let _ = self.regenerate_during_compute(v, true, false);
            }
            if self.g_nodes[v].equal_size.is_some() || self.is_variable_g(v) {
                self.initialise_variable(v, true, &|_| false, &|_| false);
            }
        }
    }

    /// Slot 259 (`initialise_variable`) of the member `v`. `free` is the test of the record of `v` that an equal
    /// distance does, and `in_subdiagram` and `r_in_subdiagram` give the v records of the d nodes and of the r nodes
    /// (slot 103, `numeric_v`). The slot is empty for each class except the classes of this function. O(h) in the
    /// hes nodes of an equal size.
    ///
    /// # Panics
    ///
    /// For the variable g node of a chain (task K.6c), and for the panics of the slots of the equal sizes.
    pub(super) fn initialise_variable(
        &mut self,
        v: Id<GNode>,
        free: bool,
        in_subdiagram: &dyn Fn(Id<crate::system::nodes::DNode>) -> bool,
        r_in_subdiagram: &dyn Fn(Id<crate::system::nodes::RNode>) -> bool,
    ) {
        if self.g_nodes[v].equal_size.is_some() {
            match self.equal_size(v).kind {
                EqualSizeKind::Dist => self.equal_dist_initialise_variable(v, free, in_subdiagram),
                // A size of the application: `DCM2_external_equal_dist` (vtable 0xdce8e0) has its own slot 259,
                // which also reads the DISTANCE_SIZE_VALUE r nodes of the size.
                EqualSizeKind::External => {
                    self.external_equal_dist_initialise_variable(v, free, in_subdiagram, r_in_subdiagram);
                }
                EqualSizeKind::Dir => self.equal_dir_initialise_variable(v),
                EqualSizeKind::Cur => self.equal_cur_initialise_variable(v),
                EqualSizeKind::CurD => self.equal_cur_d_initialise_variable(v),
                EqualSizeKind::First | EqualSizeKind::Second => self.equal_der_initialise_variable(v),
                EqualSizeKind::Para => self.equal_para_initialise_variable(v, in_subdiagram),
            }
            return;
        }
        if !self.is_variable_g(v) {
            return;
        }
        assert!(
            self.is_public_variable(v),
            "initialise_variable (0xb7def0) of the variable g node of a chain comes with task K.6c"
        );
        if self.public_variable(v).dimension.is_none() {
            return;
        }
        let old = self.public_variable(v).value_in(self.globals.apply_state);
        let resolutions = self.globals.resolutions;
        let mut value = self.variable_measure(v).unwrap_or(old);
        // Slot 368 (`preserve_winding`) is 1 for the winding angle g node of an arc length (0x287c60).
        if self.arc_lengths.values().any(|a| a.angle_variable == Some(v)) {
            value = closest_equivalent_angle(value, old, resolutions.angular);
        }
        self.public_variable_set_value(v, value);
    }

    /// `DCM2_variable_g_node::measure(&v)` (0xb7cf50) and `measure_value_from_vnode(&v, variable_v)` (0xb7d030) of the
    /// public variable `v`: the value of its v node (+528), or `None` for a free variable or a failed measure. O(1).
    ///
    /// Slot 94 (`required_value`) of the v node with its cf node (+128) measures the value. For an angle d node (slot
    /// 105) the value becomes `D3U_closest_equivalent_angle(v, c, R)`, with c the value of the present state and R the
    /// relative resolution (manager globals +104). Slot 94 of an r node is `DCM2_v_node::required_value` (0xb85640).
    /// `add_radius_variable` makes no variable of an angle r node.
    pub fn variable_measure(&mut self, v: Id<GNode>) -> Option<f64> {
        let old = self.public_variable(v).value_in(self.globals.apply_state);
        let resolutions = self.globals.resolutions;
        match self.public_variable(v).dimension {
            None => None,
            Some(VNode::D(d)) => {
                let measured = self.d_required_value(d);
                if self.d_an_angle(d) {
                    measured.map(|x| closest_equivalent_angle(x, old, resolutions.relative))
                } else {
                    measured
                }
            }
            Some(VNode::R(r)) => self.r_required_value(r),
        }
    }

    /// `DCM2_subdiagram::update_number_size()` (0xabd160): for the last commands 4 and 7 of the partition (+2800), a
    /// subdiagram of parametric members can get a larger size S_o (+248). O(n + b) in the records and the bonds of
    /// the parametric members.
    ///
    /// 1. Each member goes to `box_geometry_except_lines` with the two counts: the boxed geometries and the
    ///    parametric geometries. The flagged d nodes are the d nodes of the v records, as in the other callers.
    /// 2. The step 3 occurs only if a member has none of the type bits 0xA703800, the first count is 0, and the
    ///    second count is more than 0, and the box is set (+32).
    /// 3. The origin goes into the box. With m its largest side, S_o becomes m if m > 2·S_o and (0.5·L)/A > m, with
    ///    the linear resolution L and the angular resolution A of the manager globals (+88 and +96). The two tests
    ///    are `comisd` with `jbe` (0xabd326 and 0xabd342), thus a NaN keeps S_o.
    ///
    /// # Panics
    ///
    /// Before `estimate_size`, and for the panics of `box_geometry_except_lines`.
    pub fn update_number_size(&self, p: Id<Partition>, s: &mut Subdiagram) {
        if !matches!(self.partitions[p].last_command, 4 | 7) {
            return;
        }
        let mut bbox = crate::system::prepare::Box2::UNSET;
        let (mut boxed, mut parametric) = (0, 0);
        let mut geometry = false;
        for r in &s.g {
            self.box_except_lines(s, r.node, &mut bbox, &mut boxed, Some(&mut parametric));
            if self.geometry(r.node).type_bit & NOT_GEOMETRY_BITS == 0 {
                geometry = true;
            }
        }
        if !geometry || boxed != 0 || parametric <= 0 || !bbox.set {
            return;
        }
        bbox.add(Vec2::new(0.0, 0.0));
        let side = bbox.max_side();
        let r = &self.globals.resolutions;
        let size = s.size.as_mut().expect("estimate_size runs before update_number_size");
        if !crate::branch::jbe(side, size.size_origin + size.size_origin)
            && !crate::branch::jbe((0.5 * r.linear) / r.angular, side)
        {
            size.size_origin = side;
        }
    }

    /// The angle scale step of `process_for_resolve` and `process_for_compute`: each member with an angle unknown
    /// (`DCM2_numeric_g::angle_component`, 0x74d520, and a column of 0 or more) gets the angle scale of that column
    /// from `angle_scales`. O(n) in the members.
    pub(crate) fn copy_angle_scales(&self, s: &mut Subdiagram, angle_scales: &[f64]) {
        let angles: Vec<i32> = s.g.iter().map(|r| self.subdiagram_angle_component(s, r.node)).collect();
        for (r, a) in s.g.iter_mut().zip(angles) {
            if let Some(c) = usize::try_from(a).ok().filter(|&c| c < r.columns.len())
                && let Ok(column) = usize::try_from(r.columns[c])
            {
                r.angle_scale = angle_scales[column];
            }
        }
    }

    /// `DCM2_subdiagram::limit_dofs(g)` (0xab3e10) for the single member g of `s` (`attempt_limited_dof_pass`): fix
    /// the freedoms of g that its constraints leave free, with the fixed type 2. The result is `true` if the
    /// function limited the freedoms. O(m) in the v records.
    ///
    /// With k the components of the record (+48):
    ///
    /// 1. A circle (type 2) with no radial constraint ([`Self::n_radial_constraints`]) and two constraints or less
    ///    (`n_constraints(true)`) gets the fixed component 2, and the result is `true`. The
    ///    types 8 and 9 with fewer constraints (`n_constraints(true)`) than k have their own cases. A geometry that is
    ///    not an alias parametric (`an_alias_parametric`) gives `false`. The cases of the types 8 and 9 read slot 200
    ///    (`n_internal_constraints`) and give `true`: a uni-scalable set fixes the component 3 with no internal
    ///    constraint, else the component 2. A bi-scalable set fixes the components 3 and 4 with no internal constraint,
    ///    the component 3 with one, else the component 2.
    /// 2. The count c starts with the fixed components from 2 to k − 1, and each component i of them marks f\[i\].
    ///    Each v record adds: an r node 1 (f\[3\] for the type 10, MAJOR_RADIUS, else f\[4\]), an angle d node 1
    ///    (f\[2\]), and each other d node its rows (+248). A d node with the bit 4 of +296 collects its ends.
    /// 3. With c ≥ k (no rigid copy and no other member), the result is `false`.
    /// 4. For k > 3: if c < k and f\[2\] is clear, the angle component gets the fixed type 2 and c increases by 1. If c
    ///    plus the number of the clear flags f\[3\] and f\[4\] is not more than k, each radius with a clear flag gets the
    ///    fixed type 2 (first the component 3) and the result is `true`. Else the result is `true` only if the angle
    ///    got the fixed type. This is the data flow of the decompiled lines 177 to 247 (the labels 39, 41, 60, and 61)
    ///    with the variables v31, v32, and v34 resolved.
    ///
    /// # Panics
    ///
    /// For a set with members (slot 200), for more than one member, for a d node with the bit 4 of +296 (the other
    /// members of the step 5), and for a record with k ≤ 3 (task N.3).
    pub fn limit_dofs(&self, s: &mut Subdiagram) -> bool {
        assert!(
            s.g.len() == 1,
            "limit_dofs (0xab3e10) of more than one member comes with task N.3"
        );
        let g = s.g[0].node;
        let kind = self.geometry(g).kind.0;
        if kind == 2 && self.n_radial_constraints(g) == 0 && self.n_constraints(g, true) <= 2 {
            // LABEL_57: the radius of the circle gets the fixed type 2.
            super::freedoms::set_fixed(&mut s.g[0], 2, 2);
            return true;
        }
        let k = s.g[0].columns.len();
        let constraints = usize::try_from(self.n_constraints(g, true)).unwrap_or(0);
        if constraints < k && matches!(kind, 8 | 9) {
            // Slot 200 (`n_internal_constraints`) selects the components. A uni-scalable set fixes its scale (3) with
            // no internal constraint, else its angle (2). A bi-scalable set fixes its two scales (3 and 4) with no
            // internal constraint, its first scale with one, else its angle.
            let components: &[i32] = match (kind, self.set_n_internal_constraints(g)) {
                (8, 0) | (9, 1) => &[3],
                (9, 0) => &[3, 4],
                _ => &[2],
            };
            for &c in components {
                super::freedoms::set_fixed(&mut s.g[0], c, 2);
            }
            return true;
        }
        if !self.an_alias_parametric(g) {
            return false;
        }
        assert!(
            k > 3,
            "limit_dofs (0xab3e10) of a record with {k} components comes with task N.3"
        );
        // The flags f[2..5] and the count c of the fixed components and of the constraints.
        let mut fixed = [false; 6];
        let mut count = 0_usize;
        for (c, flag) in fixed.iter_mut().enumerate().take(k).skip(2) {
            *flag = s.g[0].fixed[c] != 0;
            count += usize::from(*flag);
        }
        for v in &s.v {
            match v.node {
                VNode::R(n) => {
                    fixed[if self.r_nodes[n].kind.0 == 10 { 3 } else { 4 }] = true;
                    count += 1;
                }
                VNode::D(d) => {
                    let node = &self.d_nodes[d];
                    if matches!(node.kind.0, 1 | 4 | 5 | 63) {
                        fixed[2] = true;
                        count += 1;
                        continue;
                    }
                    count += usize::try_from(node.rows).unwrap_or(0);
                    assert!(
                        node.flags & 4 == 0,
                        "the bit 4 of +296 in limit_dofs (0xab3e10) comes with task N.3"
                    );
                }
            }
        }
        // No rigid copy (slot 304) and no other member: the limit is k.
        if count >= k {
            return false;
        }
        let angle_free = count < k && !fixed[2];
        let angle = self.subdiagram_angle_component(s, g);
        let record = &mut s.g[0];
        if angle_free {
            super::freedoms::set_fixed(record, angle, 2);
            count += 1;
        }
        // LABEL_39, LABEL_60, and LABEL_61: the free radii fit if c plus their number is not more than k.
        let free = usize::from(!fixed[3]) + usize::from(!fixed[4]);
        if count + free > k {
            // LABEL_41.
            return angle_free;
        }
        if !fixed[3] {
            super::freedoms::set_fixed(record, 3, 2);
        }
        if !fixed[4] {
            super::freedoms::set_fixed(record, 4, 2);
        }
        true
    }

    /// The loop of `process_for_compute` (0xac8e20) that writes +256: the largest absolute value of the dimensions
    /// of the v records. O(m).
    ///
    /// A v record counts if it is a d node (slot 24), a dimension (`a_dimension`), has no variable g node, and its
    /// dimension data (slot 320) has a value (bit 0 of +120). The value is `DCM2_d_node::value` (0x409e00), that is
    /// slot 95 (`solved_value`, [`Self::solved_value`]). A renormalised d node measures its value there, and a part
    /// child at an end records the reads of that measure (measured with `gdb` in the CAD model of the seed 722: after
    /// `set_anti_coi`, `DCM2_d_node::value` of a renormalised d node calls `DCM_line_direction` through
    /// `DCM2_dm_measured_value`). The fold is `maxsd(|v|, sum)` from 0.0 (0xac98c3). An r node record does not
    /// count: slot 24 and slot 32 of an r node are the base functions `DCM2_node::a_d_node` (0x277030) and
    /// `an_e_node`, which give false.
    ///
    /// The second loop (0xac98fe thru 0xac99b5) walks the e records (slot 32, `an_e_node`): for the actual e node
    /// (slot 69, `actual_e_node`) of a linear expression (slot 155, `linear_expression`), each term of the equation
    /// (the cf array +1032 of the equation data +240, from the index 0) whose `required_value` (slot 94, 0x45b8f0)
    /// succeeds adds `maxsd(|value|, sum)` (0xac99a0). The port keeps the e records in [`Subdiagram::equations`].
    /// Measured with `gdb` in the API model of the seed 4746: the equation of the variable of a distance gives 4.44,
    /// and the step limit of `derivatives` becomes 8.88.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::solved_value`].
    #[must_use]
    pub fn largest_dimension_value(&self, s: &Subdiagram) -> f64 {
        let mut largest = 0.0;
        for v in &s.v {
            let VNode::D(id) = v.node else { continue };
            let d = &self.d_nodes[id];
            // A d node with a variable (`variable_g`, the cf node +128) does not count.
            if !super::cache::a_dimension(d.kind) || self.v_variable_g(v.node).is_some() || !d.data.has_value() {
                continue;
            }
            largest = crate::system::prepare::maxsd(self.solved_value(id).abs(), largest);
        }
        for &e in &s.equations {
            if self.e_nodes[e].equation.kind == crate::system::e_node::EType::NON_LINEAR {
                continue;
            }
            let variables: Vec<_> = self.e_nodes[e].terms.iter().map(|term| term.variable).collect();
            for v in variables {
                if let Some(value) = self.linear_required_value(e, v) {
                    largest = crate::system::prepare::maxsd(value.abs(), largest);
                }
            }
        }
        largest
    }

    /// `DCM2_subdiagram::init_numerics()` (slot 0, 0xacc330) for the slice: initialise each record. O(n).
    ///
    /// Each member `i` gets `init_numeric_g(record, i)`, and each fixed neighbour `j` gets `init_numeric_g(record,
    /// !j)`. +192 becomes `true` if a member is a geometry. The g node +296 of a fixed neighbour holds no record of a
    /// different subdiagram in the slice. Each d node record is a d node that is not a loop spoke of a pattern. A
    /// minimum d node record (slot 976, `is_a_minimum`, 0xacca7d) sets +356.
    ///
    /// The first loop of the v records writes the status 0 into all the rows of an r record (vtable offset 56,
    /// `an_r_node`, is true) if the subdiagram is not a last chance (slot 14) and vtable offset 512 (`n_constraints`)
    /// or vtable offset 1352 (`allocate_matrix_row`, [`Self::r_allocate_matrix_row`]) of the r node gives 0. The two
    /// give 1 for a plain r node. A renormalise r node of a subdiagram that is not single gives 0 for
    /// `allocate_matrix_row` (measured with `gdb` in the CAD models of the seeds 16617 and 3960, and in the COMSOL
    /// model of the seed 839: the sixth `resolvable` of the step 144 has two renormalise r records with the status 0),
    /// thus the original makes no radius row for it. The g node of the radius bond of the r node has a record (+296),
    /// because it is a member. The last loop acts only if that g node is in a set.
    ///
    /// # Panics
    ///
    /// For a member of the type 10 whose fixed member (`fixed_gn`, +576) is a point or a line and is a fixed
    /// neighbour: `process_fixed_sets` (0xacbd60) then makes a `DCM2_fixed_set` (0xacbad0). For each other set member
    /// `process_fixed_sets` does nothing (measured with `gdb` in the wide model of the seed 10776: a rigid set member
    /// with no fixed neighbour makes no fixed set).
    pub fn init_numerics(&self, s: &mut Subdiagram) {
        assert!(
            s.g.iter().all(|r| self.geometry(r.node).kind.0 != 10
                || self.app_set_data(r.node).fixed_member.is_none_or(|f| {
                    !matches!(self.geometry(f).kind.0, 0 | 1) || !s.fixed.iter().any(|x| x.node == f)
                })),
            "process_fixed_sets (0xacbd60) of a set member is not in the slice"
        );
        // The loop of the v records (0xacc330, decompiled line 404) writes each record into +136 of its v node.
        s.numerics = true;
        // The first loop of the v records makes a record (g node +296) for each set member at an end. A record of an
        // earlier `init_numerics` stays until `reset_flags`.
        let first_new_member = s.set_members.len();
        for g in self.set_member_ends(s) {
            if !s.set_members.iter().any(|r| r.node == g) {
                s.set_members.push(NumericG::new(g));
            }
        }
        if s.v
            .iter()
            .any(|r| matches!(r.node, VNode::D(d) if self.is_a_minimum(d)))
        {
            s.minimum = true;
        }
        s.flag_192 = false;
        let size = s.size.expect("estimate_size runs before init_numerics");
        let scales = RecordScales {
            centre: size.centre,
            angle_scale: s.scales.scales[0],
            curvature_scale: s.scales.scales[1],
            curvature_derivative_scale: s.scales.scales[2],
            size: size.size,
            scale: s.scales.scales[4],
        };
        // The flag of the v records (the auto-reset flag of 0xacc330): `set_parameter_scale` reads it.
        let flagged: Vec<Id<DNode>> =
            s.v.iter()
                .filter_map(|r| match r.node {
                    VNode::D(d) => Some(d),
                    VNode::R(_) => None,
                })
                .collect();
        let freedoms: Vec<usize> = s.g.iter().map(|r| self.subdiagram_n_freedoms(s, r.node)).collect();
        for ((i, r), k) in s.g.iter_mut().enumerate().zip(freedoms) {
            self.init_numeric_g(r, k, i32::try_from(i).unwrap_or(i32::MAX), scales, &flagged);
            if self.geometry(r.node).type_bit & NOT_GEOMETRY_BITS == 0 {
                s.flag_192 = true;
            }
        }
        for (j, r) in s.fixed.iter_mut().enumerate() {
            let k = usize::try_from(self.geometry(r.node).kind.freedoms()).unwrap_or(0);
            let index = !i32::try_from(j).unwrap_or(i32::MAX);
            self.init_numeric_g(r, k, index, scales, &flagged);
        }
        // The last loop of the v records (decompiled lines 404 thru 455): `init_numeric_g(record, 0)` of each new
        // member record, then +64 becomes 0. The components keep the column 1 of `initialise(k, 0)`, which no reader
        // takes: `use_numericg` gives the record of the set for an index of 0.
        let freedoms: Vec<usize> = s.set_members[first_new_member..]
            .iter()
            .map(|r| self.subdiagram_n_freedoms(s, r.node))
            .collect();
        for (r, k) in s.set_members[first_new_member..].iter_mut().zip(freedoms) {
            self.init_numeric_g(r, k, 0, scales, &flagged);
            r.index = 0;
            r.owners.fill(0);
        }
        let para_scales: Vec<(bool, usize, f64)> = (s.g.iter().map(|r| (false, r.node)))
            .enumerate()
            .chain(s.fixed.iter().map(|r| (true, r.node)).enumerate())
            .filter(|&(_, (_, g))| self.is_equal_para(g))
            .filter_map(|(i, (fixed, g))| {
                self.equal_para_parameter_scale(s, g, &flagged, scales.size)
                    .map(|scale| (fixed, i, scale))
            })
            .collect();
        for (fixed, i, scale) in para_scales {
            let records = if fixed { &mut s.fixed } else { &mut s.g };
            records[i].parameter_scale = scale;
        }
        // The first loop of the v records (the decompiled lines 223 to 260): in a subdiagram that is not a last chance
        // (slot 14), an r record whose slot 64 or slot 169 gives 0 gets the status 0 in all its rows.
        if !s.last_chance {
            let no_row: Vec<bool> =
                s.v.iter()
                    .map(|v| match v.node {
                        VNode::R(r) if self.r_renormalised(r) => {
                            self.renormalise_n_constraints(r) == Some(0) || !self.r_allocate_matrix_row(r, s)
                        }
                        _ => false,
                    })
                    .collect();
            for (v, no_row) in s.v.iter_mut().zip(no_row) {
                if no_row {
                    v.statuses.fill(0);
                }
            }
        }
        // The loop of the v records (decompiled line 405) clears the duplicate mark of each record.
        for r in &mut s.v {
            r.set_duplicate(false, -1);
        }
        // Slot 0 of a last chance (`DCM2_last_chance_subdiag::init_numerics`, 0x677a50) calls this function first.
        if s.last_chance {
            self.lc_numeric_statuses(s);
        }
    }

    /// The set members at the ends of the v records of `s`, in the sequence of the first loop of `init_numerics`
    /// (0xacc330): the two ends of each d node record whose graph node (`DCM2_h_node::graph_node`) is a set (the type
    /// bits 0x4000380), and the g node of the radius bond of each r node record in a set (`my_set`). A member can
    /// occur more than one time. O(m) in the v records.
    fn set_member_ends(&self, s: &Subdiagram) -> Vec<Id<GNode>> {
        let in_set = |g: Id<GNode>| {
            self.my_set(g)
                .is_some_and(|set| self.geometry(set).type_bit & SET_TYPE_BITS != 0)
        };
        let mut ends = Vec::new();
        for v in &s.v {
            match v.node {
                VNode::D(d) => ends.extend(self.d_ends(d).into_iter().filter(|&g| in_set(g))),
                // The g node of the list of the radius bond (`*(*(r +120) +8) +24`), not the node +240.
                VNode::R(r) => ends.extend(Some(self.radius_bond_owner(r)).filter(|&g| in_set(g))),
            }
        }
        ends
    }

    /// Slot 169 of an r node (`allocate_matrix_row(subdiagram)`): `DCM2_r_node::allocate_matrix_row` (0x93de00, the
    /// class of each r node of the port but the renormalise r node) gives `true`. O(r) in the hren list.
    ///
    /// `DCM2_renormalise_r_node::allocate_matrix_row` (0x940ed0): with the manager globals byte +19 ("use best
    /// code"), `allocate_matrix_row_branch` (0x940ce0). Else a single subdiagram (+176) gives `true`. Else the circle
    /// of the radius bond (+120) in a scalable set (`in_scalable_set`) gives `true`, the circle in a set (`my_set`)
    /// gives `false`, and a circle of a hren node of the radius freedom in a set gives `true`. The port has no set,
    /// thus the result is `false`.
    ///
    /// # Panics
    ///
    /// For a renormalise r node with "use best code" (`allocate_matrix_row_branch`, task B.5).
    #[must_use]
    pub fn r_allocate_matrix_row(&self, r: Id<crate::system::nodes::RNode>, s: &Subdiagram) -> bool {
        if !self.r_renormalised(r) {
            return true;
        }
        assert!(
            !self.globals.use_best_code,
            "DCM2_renormalise_r_node::allocate_matrix_row_branch (0x940ce0) comes with task B.5"
        );
        s.single
    }

    /// `DCM2_subdiagram::init_numeric_g(record, index, flag)` (0xab7f00) with `DCM2_numeric_g::initialise(k, index)`
    /// (0x74cfc0). O(k).
    ///
    /// A record with the index `i` ≥ 0 gets +64 = `i + 1` and the fixed type 0. A negative index stays, with the
    /// fixed type 1. Each component gets +64 as its column, and the record owns it. A line and a linear pattern (types
    /// 1 and 16) get the centre as the reference point, and the angle scale. A point keeps the angle scale 1.0 of the
    /// constructor of `DCM2_numeric_geometry` (measured). A circle (the types 2 and 12) also keeps it, and gets
    /// [`set_curvature_scale`]. An ellipse (type 3) gets [`Self::init_numeric_ellipse`]. A spline (type 5) gets the
    /// parameter scale of [`Self::spline_parameter_scale`] with the d nodes `flagged` of the v records, the curvature
    /// scale, and the angle scale, and keeps the reference point (0, 0). A pattern star (type 15)
    /// goes to the default of the switch: it keeps (0, 0) and 1.0 (measured with `gdb` in
    /// `p4_linear_pattern_numeric`, refer to `numeric/pattern_rows.rs`). An anisotropically scalable set (the types 8
    /// and 9) gets the angle scale (+40) and the scale S (+80, [`NumericG::scale_scale`]). A scalable set (the type 7)
    /// gets the angle scale only. The byte +382 (`fix_components`) is clear in the slice.
    ///
    /// # Panics
    ///
    /// For a geometry other than a point, a line, a circle, an ellipse, a spline, a size, a scalar (13), a vector (14,
    /// the default of the switch), a pattern star, a linear pattern, or a set of the types 7 thru 9. Measured with `gdb` in the wide model 17773: the record of a fixed
    /// bi-scalable set with no member has the reference point (0, 0), +40 = S/(2π), +72 = 1.0, and +80 = S. The
    /// constructor of `DCM2_numeric_geometry` (0x74dca0) does not call `init_for_foa` for it.
    fn init_numeric_g(&self, r: &mut NumericG, k: usize, index: i32, scales: RecordScales, flagged: &[Id<DNode>]) {
        let RecordScales {
            centre, angle_scale, ..
        } = scales;
        let (index, fixed) = if index >= 0 {
            (index + 1, 0)
        } else {
            (index, FIXED_NEIGHBOUR)
        };
        r.index = index;
        r.children = 0;
        r.concentric_set = 0;
        r.columns = vec![index; k];
        r.owned = vec![true; k];
        r.owners = vec![index; k];
        r.concentric_to = 0;
        r.identical = 0;
        (r.parallel_to, r.perpendicular_to) = (0, 0);
        (r.radius_to, r.minor_radius_to) = (0, 0);
        r.fixed = vec![fixed; k];
        let kind = self.geometry(r.node).kind.0;
        if kind == 27 {
            // The case 0x1B (a t node): slot 279 (`t_node`) of the node is the node itself, and slot 377
            // (`parametric`) gives its curve. `set_parameter_scale` of the curve (LABEL_28) writes +48, then LABEL_9:
            // the reference point (0, 0) and the angle scale 1.0 of the constructor stay.
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.angle_scale = 1.0;
            let curve = self
                .t_parametric(r.node)
                .expect("init_numeric_g (0xab7f00) of a t node with a curve (slot 377)");
            r.parameter_scale = self.curve_parameter_scale(curve, flagged, scales.size);
            return;
        }
        assert!(
            matches!(kind, 0..=5 | 7..=16 | 24),
            "init_numeric_g (0xab7f00) of a geometry of the type {kind} is not in the slice"
        );
        assert!(
            self.g_nodes[r.node].value_node.is_none(),
            "init_numeric_g (0xab7f00) of a value g node (the case 0xD of DCM2_scalar_value_g_node) comes with task {}",
            crate::system::value_nodes::TASK
        );
        if matches!(kind, 7 | 10) {
            // The cases 7 and 10 (LABEL_8): the angle scale (+400 of the subdiagram) only.
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.angle_scale = angle_scale;
            return;
        }
        if matches!(kind, 14 | 24) {
            // The type 14 (`VECTOR`, the `DCM2_equal_der` of an equal derivative) and the type 24 (the hub of a PGM
            // loop dimension) have no case: the default of the switch (LABEL_9) keeps the reference point (0, 0) and
            // the angle scale 1.0 of the constructor.
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.angle_scale = 1.0;
            return;
        }
        if matches!(kind, 8 | 9) {
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.angle_scale = angle_scale;
            r.scale_scale = scales.scale;
            return;
        }
        if kind == 3 {
            self.init_numeric_ellipse(r, scales.size);
            return;
        }
        if matches!(kind, 4 | 5) {
            // The cases 4 and 5 (a parametric curve of the application and a spline): `set_parameter_scale`,
            // `set_curvature_scale`, and the angle scale (+400 of the subdiagram).
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.parameter_scale = self.spline_parameter_scale(r.node, flagged, scales.size);
            set_curvature_scale(r);
            r.angle_scale = angle_scale;
            return;
        }
        // The type 13 (a variable, the case 0xD): `find_associated_p_node` (0xaad550) gives null, because slot 78
        // (`var_para_d_node`) of a plain d node is the base function. An angle variable (slot 83,
        // `DCM2_variable_g_node::angular_freedoms` 0xb7c2b0, is 1 for the kind 1) gets the angle scale (+400 of the
        // subdiagram), also the winding angle g node of an arc length (its vtable 0xda0bf0 has the base slots 83 and
        // 311). Slot 311 (`a_rho_variable`) is the base function, which gives 0. A dimension variable of the type 46
        // (the kind 2) also goes to LABEL_9 with no change: its d node is not a var_para d node, and slot 83 gives 0
        // for a d node that is not an angle. For an equal size (`DCM2_equal_size`, vtable 0xdc4ea0, and `DCM2_equal_dist`, vtable
        // 0xdc6670), slot 310 (`variable_g`) and the slots 271 thru 275, 283, and 287 are the base functions, which
        // give 0. Thus the case goes to its end (LABEL_9) with no change. A size of the application (the type 11, the
        // same case 0xB, vtable 0xdce8e0) has the same base functions. A `DCM2_equal_dir` has the angle scale (refer to
        // the branch below). The variable of a chain (the same class, vtable 0xde12b8) has its cf node (+528), thus
        // slot 83 gives `an_angle` (slot 105) of its d node.
        let equal_size = self.g_nodes[r.node].equal_size.is_some();
        let chain_variable = self.g_nodes[r.node].variable.as_deref().map(|v| v.d_node);
        if let Some(p) = self.terms_variable_p_node(r.node, flagged) {
            // The variable of the terms of a p node (`make_terms_variable`): slot 310 (`variable_g`) is not null, and
            // `find_associated_p_node` (0xaad550) finds the p node. `set_parameter_scale` of its parametric g node
            // writes +48. Slot 83 (`angular_freedoms`, 0xb7c2b0) asks `an_angle` of the d node of the cf node +528, if
            // the variable has one. Slot 311 (`a_rho_variable`) is the base function. Then LABEL_9.
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.angle_scale = if chain_variable.is_some_and(|d| self.d_an_angle(d)) {
                angle_scale
            } else {
                1.0
            };
            r.parameter_scale = self.curve_parameter_scale(self.parametric(p), flagged, scales.size);
            return;
        }
        let angle_variable = kind == 13
            && !equal_size
            && match chain_variable {
                Some(d) => self.d_an_angle(d),
                None => self.is_public_variable(r.node) && self.public_variable(r.node).kind == 1,
            };
        assert!(
            kind != 13
                || equal_size
                || chain_variable.is_some()
                || (self.is_public_variable(r.node) && matches!(self.public_variable(r.node).kind, 0..=3)),
            "init_numeric_g (0xab7f00) of a variable of the type 46 comes with task N.3"
        );
        if matches!(kind, 1 | 16) {
            r.reference = centre;
            r.angle_scale = angle_scale;
        } else if equal_size
            && !matches!(
                self.equal_size(r.node).kind,
                EqualSizeKind::Dist | EqualSizeKind::External
            )
        {
            // Slot 273 (`equal_dir`) of a `DCM2_equal_dir` gives the node itself, thus LABEL_8 writes the angle scale
            // (+400) into +40. Slot 274 (`equal_cur`) of a `DCM2_equal_cur` goes to `set_curvature_scale` (0xaad3f0,
            // LABEL_13): the curvature scale +56 is 0.01·S² (+408) if `DCM2_equal_cur::is_curvature` is set, else 1.0,
            // and the angle scale keeps the 1.0 of the constructor. Slot 275 (`equal_cur_d`) of a `DCM2_equal_cur_d`
            // goes to `set_curvature_derivative_scale` (0xaad4c0, LABEL_34): +64 is 0.01·S³ (+416).
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.angle_scale = 1.0;
            match self.equal_size(r.node).kind {
                EqualSizeKind::Cur => {
                    r.curvature_scale = if self.equal_cur_is_curvature(r.node) {
                        scales.curvature_scale
                    } else {
                        1.0
                    };
                }
                EqualSizeKind::CurD => r.curvature_derivative_scale = scales.curvature_derivative_scale,
                // Slot 272 (`equal_para`) of a `DCM2_equal_para` gives the node itself, thus the case goes to
                // `set_parameter_scale` with the curve of `DCM2_equal_para::parametric(true)`, and the angle scale
                // keeps the 1.0 of the constructor. That curve needs the records of the subdiagram, thus
                // [`Self::init_numerics`] writes the parameter scale.
                EqualSizeKind::Para => {}
                _ => r.angle_scale = angle_scale,
            }
        } else {
            r.reference = Vec2 { x: 0.0, y: 0.0 };
            r.angle_scale = if angle_variable { angle_scale } else { 1.0 };
        }
        if matches!(kind, 2 | 12) {
            set_curvature_scale(r);
        }
    }

    /// The case 3 of `init_numeric_g` (0xab7f00, from 0xab7fe8) for an ellipse record `r`, with the size S (+240).
    /// O(1).
    ///
    /// 1. With a and b the radii of slot 57 and slot 58 (`true`) of the offset parent (slot 114) of the geometry,
    ///    which is the ellipse itself: the angle scale (+40) is (1/π)·`maxsd(L, maxsd(b, a))`, with L the linear
    ///    accuracy of the g2 globals (+88). `maxsd` takes the second operand for a NaN or for two equal values.
    /// 2. `set_parameter_scale` (0xaad050): slot 66 (`parametric_limits`, 0x43c250) of an ellipse with no extension
    ///    gives 0. Thus the range is the period (slot 71, 2π) plus the lower limit 0.0, minus 0.0. The parameter scale
    ///    (+48) is S·10 if the range is 10ε or less, else S/range.
    /// 3. `set_curvature_scale` ([`set_curvature_scale`]).
    ///
    /// The reference point stays (0, 0).
    ///
    /// Measured with `gdb` in the generated CAD model of seed 12361 (the first `mark_resolved`, 0x683c90): the
    /// ellipse with the radii 1.3 and 0.55 gets +40 = +48 = 0x3fda7bbef51feb11 (S = 2.6) and +56 = 1.0, and
    /// `set_parameter_scale` calls `parametric_limits` and then `parametric_period`. The four later records of the
    /// first `DCM_evaluate` get +40 = +48 = 0x3fd45f306dc9c883 (1/π). That needs the largest radius 1.0 and S = 2.0,
    /// which the cached radii do not give: the cause of these four values is open (task N.3).
    ///
    /// # Panics
    ///
    /// For a scale of the kind other than 0 (task B.3).
    fn init_numeric_ellipse(&self, r: &mut NumericG, size: f64) {
        let bond = self.bond_geometry(r.node);
        let view = self.bond_globals().view;
        let a = bond.ellipse_major_radius(&view, true);
        let b = bond.ellipse_minor_radius(&view, true);
        let larger = if b > a { b } else { a };
        let linear = self.globals.linear_accuracy;
        let largest = if linear > larger { linear } else { larger };
        r.reference = Vec2 { x: 0.0, y: 0.0 };
        r.angle_scale = std::f64::consts::FRAC_1_PI * largest;
        r.parameter_scale = self.ellipse_parameter_scale(size);
        set_curvature_scale(r);
    }

    /// `DCM2_subdiagram::set_parameter_scale(g, record, flag)` (0xaad050) of an ellipse with no extension, with the
    /// size S (+240): slot 66 (`parametric_limits`, 0x43c250) gives 0, thus the range is the period (slot 71, 2π) plus
    /// the lower limit 0.0, minus 0.0. The result is S·10 if the range is 10ε or less, else S/range. O(1).
    fn ellipse_parameter_scale(&self, size: f64) -> f64 {
        let lower = 0.0;
        let upper = ELLIPSE_PERIOD + lower;
        let range = upper - lower;
        if range <= self.globals.resolutions.relative {
            size * 10.0
        } else {
            size / range
        }
    }

    /// The parameter scale (+48) of the record of the equal parameter `g` in `s`: the last step of the case 0xD of
    /// `init_numeric_g` (0xab7f00). `DCM2_equal_para::parametric(true)` (0x485880, [`Self::equal_para_parametric`])
    /// gives the first curve of a hes node that has a record, and `set_parameter_scale` (0xaad050) of that curve gives
    /// the scale. With no such curve, the scale keeps the 1.0 of the constructor. O(h·n) in the hes nodes and the
    /// records.
    ///
    /// Measured with `gdb` in the wide session of the seed 1734 (a NORMAL of a line and an ellipse, with the
    /// MAJOR_RADIUS and the MINOR_RADIUS): `DCM2_equal_para::canonical_modify_ng` (0x481660) reads the scale
    /// `0x3FD150E92A1EB73D` (S/2π) at +48 of the record, the scale of the ellipse.
    ///
    /// # Panics
    ///
    /// For a curve that is not an ellipse or a spline (task B.3), and for the panics of
    /// [`Self::spline_parameter_scale`].
    fn equal_para_parameter_scale(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        flagged: &[Id<DNode>],
        size: f64,
    ) -> Option<f64> {
        let curve = self.equal_para_parametric(s, g)?;
        Some(self.curve_parameter_scale(curve, flagged, size))
    }

    /// `DCM2_subdiagram::set_parameter_scale(curve, record, flag)` (0xaad050) of an ellipse or a spline, with the size
    /// S (+240): [`Self::ellipse_parameter_scale`] or [`Self::spline_parameter_scale`]. O(k) in the knots of a spline.
    ///
    /// # Panics
    ///
    /// For a curve that is not an ellipse or a spline (task B.3), and for the panics of
    /// [`Self::spline_parameter_scale`].
    fn curve_parameter_scale(&self, curve: Id<GNode>, flagged: &[Id<DNode>], size: f64) -> f64 {
        match self.geometry(curve).kind {
            GeometryKind::ELLIPSE => self.ellipse_parameter_scale(size),
            GeometryKind::SPLINE | GeometryKind::PARAMETRIC => self.spline_parameter_scale(curve, flagged, size),
            kind => panic!(
                "set_parameter_scale (0xaad050) of a curve of the type {} comes with task B.3",
                kind.0
            ),
        }
    }

    /// `DCM2_subdiagram::find_associated_p_node(v)` (0xaad550) of the variable `v`: the p node of the first d node of
    /// the v records (`flagged`, in their sequence) that is a `DCM2_var_para_d_node` (slot 78) and whose p node has
    /// the variable `v` at +144. `None` for each other variable. O(n) in the v records.
    fn terms_variable_p_node(&self, v: Id<GNode>, flagged: &[Id<DNode>]) -> Option<Id<crate::system::p_node::PNode>> {
        flagged
            .iter()
            .filter_map(|&d| self.var_para_pnode(d))
            .find(|&p| self.p_nodes.nodes[p].variable == Some(v))
    }

    /// `DCM2_subdiagram::n_freedoms(g)` (0xab7560): the freedoms of the node (+136). O(b) in the bonds of a node of
    /// the types 4 to 6.
    ///
    /// 1. `g_has_active_dependees` ([`Self::g_has_active_dependees`]) gives 0: a regenerated parametric (the types 4
    ///    to 6, a spline for example) with an active DEPENDENCE or OFFSET bond has no freedoms of its own. Measured
    ///    with `gdb` in the generated CAD model of seed 7987: the record of the spline of `modify_geometries` has no
    ///    component.
    /// 2. Else +136. The offset data at +120 is the base (slot 96 is false), and the node is not a rigid copy (slot
    ///    2432, `rigid_copy_base`, 0x31d7c0, is 0).
    ///
    /// This function has no subdiagram: the steps of `g_has_active_dependees` after `active_dependees` give `true`
    /// only for a descendant of the original (`stack_children`) that has active dependees and is a member. With no
    /// such descendant the members do not change the result. [`Self::subdiagram_n_freedoms`] has the subdiagram.
    ///
    /// # Panics
    ///
    /// For a fixed-radius circle (type 12) with "use best code", which adds one freedom, and for a regenerated
    /// parametric with no active dependees and a descendant of its original (other than itself) with active dependees.
    #[must_use]
    pub fn n_freedoms(&self, g: Id<GNode>) -> usize {
        let kind = self.geometry(g).kind.0;
        if (4..=6).contains(&kind) {
            if self.active_dependees(g) {
                return 0;
            }
            assert!(
                !self
                    .stack_children(self.split_original(g))
                    .into_iter()
                    .any(|x| x != g && self.active_dependees(x)),
                "the split children of g_has_active_dependees (stack_children, 0x607c40) in n_freedoms (0xab7560) with \
                 no subdiagram are not in the slice"
            );
        }
        self.n_freedoms_after_dependees(g)
    }

    /// [`Self::n_freedoms`] with the subdiagram `s`: the full [`Self::g_has_active_dependees`]. O(b + n) in the bonds
    /// and the descendants.
    ///
    /// # Panics
    ///
    /// For a fixed-radius circle (type 12) with "use best code".
    #[must_use]
    pub fn subdiagram_n_freedoms(&self, s: &Subdiagram, g: Id<GNode>) -> usize {
        if self.g_has_active_dependees(s, g) {
            return 0;
        }
        self.n_freedoms_after_dependees(g)
    }

    /// The step 2 of [`Self::n_freedoms`]: +136. O(1).
    fn n_freedoms_after_dependees(&self, g: Id<GNode>) -> usize {
        let kind = self.geometry(g).kind.0;
        assert!(
            !(self.globals.use_best_code && kind == 12),
            "n_freedoms (0xab7560) of a fixed-radius circle with \"use best code\" is not in the slice"
        );
        usize::try_from(self.g_nodes[g].freedoms).unwrap_or(0)
    }

    /// `remove_children` (0xac7520) and `solve_rigid_distances_with` (0xab5420), two steps of `process_for_resolve`.
    /// The other steps between them (the equivalences, `solve_symmetries`, and `align_children`) have their own
    /// functions. O(n).
    ///
    /// `remove_children` makes the child records ([`Self::remove_children`]). The probe
    /// `the_original_process_for_resolve` of `dcm-oracle` measures a subdiagram with no split children: each
    /// component has its own record (`ng_comp`), and +60 is 0 in each record. `align_children` runs later
    /// ([`Self::align_children`]).
    ///
    /// A set record has no collapse: slot 64 (`split_original`) of a set is the set itself, thus no other record has
    /// the same original. The duplicate tests compare the records of `use_numericg`, which gives the record of its
    /// set to a member at an end.
    ///
    /// # Panics
    ///
    /// Where [`Self::remove_children`] panics. O(m²) in the v records.
    pub fn process_children(&mut self, s: &mut Subdiagram) {
        self.remove_children(s);
        // `solve_rigid_distances_with` (0xab5420): with +376 (t nodes) clear and in the diagnostic mode, each bond of a
        // fixed line from the head whose other bond (+64) does not have the passive state 1, whose d node has a v
        // record (slot 824), the type 0 (DISTANCE), and the rigid bit (bit 0 of +232), and whose other node is a line
        // (its own graph node) moves that line (`DCM2_t_l_l_d` and `update_components`). `gdb` measured six wide sessions
        // (17900, 6928, 7604, 18331, 1236, and 4062) with a DISTANCE of two lines in the diagnostic mode: the call of
        // `DCM2_t_l_l_d` at 0xab5578 does not occur.
        let t_nodes = self.subdiagram_t_nodes(s);
        for r in &s.fixed {
            if t_nodes || !s.diagnostic || self.geometry(r.node).kind.0 != 1 {
                continue;
            }
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[r.node].bonds) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                let moves = !self.bonds[pair].passive
                    && s.v.iter().any(|v| v.node == VNode::D(d))
                    && node.kind == ConstraintKind::DISTANCE
                    && node.rigid
                    && self.geometry(self.bonds[pair].g_node).kind.0 == 1;
                assert!(
                    !moves,
                    "solve_rigid_distances_with (0xab5420) of a rigid distance of two lines (DCM2_t_l_l_d and \
                     update_components) comes with task N.6"
                );
            }
        }
    }

    /// `DCM2_subdiagram::initialise_rigid_centres()` (0xab0710): the reference point (+8) of the numeric geometries
    /// that turn around a centre. O(n + m) in the records and the v records.
    ///
    /// 1. `initialise_rigid_centre(record, null)` (0xaaf3e0) of each member record: an ellipse (the type 3) gets its
    ///    centre (slot 55 with `true`) as the reference point. The other types of the port go to the default of the
    ///    switch, which changes nothing.
    /// 2. For each required v record (`DCM2_numeric_v::required(false)`) of a d node, from the first end to the second
    ///    end: an end whose record (`use_numericg`) is a set (the type bits 0x4000380) and whose own type is not 1 (a
    ///    line) gets `initialise_rigid_centre(member record, graph node)`. The graph node of the bond is the set, thus
    ///    the record of the member (g node +296) gets `average_value(true)` of the set as its reference point. A line
    ///    member keeps the box centre of `init_numeric_g`.
    /// 3. A member with an offset node (slot 96 of +120) gets the reference point of the record of its set. The port
    ///    has no offset node.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 11949: the record of the ellipse 2 has the reference
    /// (1.75, 2.45), the centre of the ellipse, at `dm_parametric_derivatives` (0x3e3cc0). The reference point is the
    /// centre of the turn of the angle component (`modify_geometries`).
    ///
    /// A spline (the type 5) and a parametric curve of the application (the type 4) get the point of
    /// `spline_rigid_centre`: the middle of P(lo) and P(0.69827 × hi), in a maximum distance of 5S from the box centre.
    ///
    /// A set (the cases 7 to 10) gets `DCM2_set_g_node::average_value(true)` (0x960bd0) of slot 228 (the set itself):
    /// the mean of the members with no projection of the lines, which the function also writes into +584. The byte
    /// +368 of the subdiagram ([`Subdiagram::foa`]) selects slot 372 (`foa_centre`) in place of the average. A set
    /// with no member gives (0, 0).
    ///
    /// # Panics
    ///
    /// For a member of the types 6, 18 to 21, and 26 (the evaluators of the other parametrics and the relative
    /// transform), and for an offset ellipse (type 19).
    pub fn initialise_rigid_centres(&mut self, s: &mut Subdiagram) {
        let view = self.bond_globals().view;
        // Only the parametric case reads the sizes (+240 and +288).
        let size = s.size.map(|z| (z.size, z.centre));
        let foa = s.foa;
        for r in &mut s.g {
            let kind = self.geometry(r.node).kind.0;
            assert!(
                !matches!(kind, 6 | 18..=21 | 26),
                "initialise_rigid_centre (0xaaf3e0) of the type {kind} comes with task N.3"
            );
            match kind {
                3 => r.reference = self.bond_geometry(r.node).ellipse_centre(&view, true),
                4 | 5 => {
                    let (size, centre) = size.expect("estimate_size runs before initialise_rigid_centres");
                    r.reference = self.spline_rigid_centre(r.node, size, centre);
                }
                7..=10 => r.reference = self.rigid_centre_of_set(r.node, foa),
                _ => {}
            }
        }
        // Step 2: the member records at the ends of the required d node records.
        let ends: Vec<Id<GNode>> =
            s.v.iter()
                .filter(|v| required(v))
                .filter_map(|v| match v.node {
                    VNode::D(d) => Some(self.d_ends(d)),
                    VNode::R(_) => None,
                })
                .flatten()
                .collect();
        for g in ends {
            let Some(set) = self.my_set(g) else {
                continue;
            };
            if self.geometry(g).kind == GeometryKind::LINE || s.record_of(set).is_none() {
                continue;
            }
            let reference = self.rigid_centre_of_set(set, s.foa);
            if let Some(r) = s.set_members.iter_mut().find(|r| r.node == g) {
                r.reference = reference;
            }
        }
    }

    /// The reference point of a set (the cases 7 thru 10 of `initialise_rigid_centre`, 0xaaf3e0): with the byte +368
    /// (`foa`), slot 372 (`foa_centre`) of slot 228 of the set, else `DCM2_set_g_node::average_value(true)`
    /// (0x960bd0). O(m) in the members.
    fn rigid_centre_of_set(&mut self, set: Id<GNode>, foa: bool) -> Vec2 {
        if foa {
            self.foa_set_centre(set)
        } else {
            self.set_average_value(set, false)
        }
    }

    /// The parametric case of `initialise_rigid_centre` (0xaaf3e0, from 0xaaf4a0) for a spline `g` with the size S
    /// (+240) and the box centre C (+288) of the subdiagram. O(p²) in the degree, for the two evaluations.
    ///
    /// 1. Slot 66 (`parametric_limits`) gives hi and lo. Slot 227 (`snapped_parameter`, the identity for a spline)
    ///    gives t = 0.69827 × hi (the double at 0xba80f8).
    /// 2. Slot 61 (`parametric_evaluator`, transformed, the side 2) gives P(lo) and P(t). The reference point is
    ///    0.5 × (P(lo) + P(t)).
    /// 3. If the distance from C to the point is more than 5S (`comisd` with `jbe`), the point moves to C plus 5S
    ///    along the normalised direction from C.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 11: S = 0x400d67581a2713ce, C = (0x400568e0b514183f,
    /// 0xbfaf5bc31a46f270), and the reference point (0x400bc48d448e10cf, 0x3fd0485d12cf89be) of the spline after
    /// the return of 0xaaf3e0. The port gives the same bits.
    fn spline_rigid_centre(&self, g: Id<GNode>, size: f64, centre: Vec2) -> Vec2 {
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let limits = geometry.spline_limits();
        let parametric = geometry.kind == GeometryKind::PARAMETRIC;
        let t = f64::from_bits(RIGID_CENTRE_FACTOR) * limits.hi;
        let evaluate = |t: f64| {
            if parametric {
                let wanted = crate::construct::parametric::POINT_ONLY;
                geometry
                    .parametric_app_evaluator(&view, t, true, PN_DEFAULT, wanted)
                    .point
            } else {
                geometry.spline_evaluator(&view, t, true, PN_DEFAULT).point
            }
        };
        let t = if parametric {
            self.parametric_curve(g).discontinuities.snapped_parameter(t)
        } else {
            t
        };
        let first = evaluate(limits.lo);
        let second = evaluate(t);
        let sum = first + second;
        let mut reference = Vec2::new(0.5 * sum.x, 0.5 * sum.y);
        let limit = 5.0 * size;
        if !crate::branch::jbe((reference - centre).length(), limit) {
            let unit = (reference - centre).normalised();
            reference = centre + Vec2::new(limit * unit.x, limit * unit.y);
        }
        reference
    }

    /// `DCM2_subdiagram::fix_scaling_freedom()` (0xab1670). The result is `true` if the scaling freedom is fixed,
    /// thus no scale row is necessary.
    ///
    /// A subdiagram with no geometry member (+192) gives `true`. +384 is −1. Slot 24 of the subdiagram
    /// (`removed_components`) is null for the base, and for a last chance it is the object of its `compute`
    /// (0x678490): a stack "removed" with an item gives `true` (`n_to_be_removed`, 0x676800, reads the count of that
    /// stack, +2096, in spite of its name). Without "use best code" (manager globals byte +19) and t nodes (+376), the
    /// result is `old_fix_scaling_freedom` (0xaaea60). With "use best code" or t nodes, it is
    /// `correct_fix_scaling_freedom` (0xab0e50, [`Self::correct_fix_scaling_freedom`]).
    ///
    /// # Panics
    ///
    /// For the panics of the two functions.
    pub fn fix_scaling_freedom(&mut self, s: &mut Subdiagram) -> bool {
        if !s.flag_192 {
            return true;
        }
        if s.removed_components
            .as_ref()
            .is_some_and(|stacks| !stacks.removed.is_empty())
        {
            return true;
        }
        if self.globals.use_best_code || self.subdiagram_t_nodes(s) {
            return self.correct_fix_scaling_freedom(s);
        }
        self.old_fix_scaling_freedom(s)
    }

    /// `DCM2_subdiagram::old_fix_scaling_freedom()` (0xaaea60). O(m) in the v records, and O(n²) in the members for
    /// [`Self::old_fix_scaling_members`].
    ///
    /// One fixed neighbour that is not scale invariant (`DCM2_g_node::scale_invariant`, the same test as
    /// `valid_scalable_subdiagram`) gives 1. Two fixed lines that are parallel (+148) with no common identity class
    /// (+144, more than 0) give 1. With two fixed neighbours of the types (0, 0), (0, 1), or (1, 0), the original asks
    /// `DCM2_geometries_coincident` (0x5c4ab0, decompiled lines 79 to 101) with L and A (manager globals +88 and +96)
    /// before it reads the v records. If they are not coincident, the result is 1: a point first returns at once, and
    /// a line first goes to LABEL_47 with a type that is not 1. Each other pair of types gives 1. Else the v records
    /// decide (LABEL_6, decompiled lines 118 to 185), in the sequence of the v array (+72), which also holds the e
    /// records ([`Subdiagram::v_array`]). An e record that is not scale invariant
    /// ([`Self::e_scale_invariant`]) gives 1, and else it makes v57 its angle equation test
    /// ([`Self::e_angle_equation`]). An r node record goes to [`Self::r_node_scaling_record`]. Each d
    /// node record with constraints (slot 64, +248) goes into the tests: a record with a variable that is not a member
    /// of the subdiagram gives 1, and a record that is not `scale_invariant` (0x401b60) gives 1. An internal equal
    /// distance whose equal size (slot 77) is not a member, and is not the set of a member, gives 1. v57 starts at 1 and
    /// becomes slot 105 (`an_angle`, [`Self::d_an_angle`]) of each record while it is 1. If v57 is 1, or with no
    /// member, the result is 1. Else the result is [`Self::old_fix_scaling_members`]. Three fixed neighbours or more
    /// (+80) give 1 at once. With no fixed neighbour, the original goes to LABEL_6 at once (measured in
    /// `k2_over_defined_point`: the distance 13 gives 1).
    ///
    /// The coincidence of two points is `DCM2_geometry::identical(p0, p1, L, A, false)` (0x5c35e0, case 0):
    /// `L > |p0 − p1|`. The coincidence of a point and a line is [`point_on_curve`].
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::old_fix_scaling_members`]. An internal equal distance whose equal size is a member
    /// goes on to the angle test (the `break` of the decompiled line 160).
    fn old_fix_scaling_freedom(&self, s: &mut Subdiagram) -> bool {
        match s.fixed.len() {
            0 => {}
            1 => {
                if !self.valid_scalable_subdiagram(s.fixed[0].node) {
                    return true;
                }
            }
            2 => {
                let (a, b) = (s.fixed[0].node, s.fixed[1].node);
                match (self.geometry(a).kind.0, self.geometry(b).kind.0) {
                    (0, 0 | 1) | (1, 0) => {
                        if !self.fixed_pair_coincident(&s.fixed[0], &s.fixed[1]) {
                            return true;
                        }
                    }
                    (1, 1) => {
                        let class = self.g_nodes[a].identity_class;
                        if self.g_parallel(a, b) && (class <= 0 || class != self.g_nodes[b].identity_class) {
                            return true;
                        }
                    }
                    _ => return true,
                }
            }
            _ => return true,
        }
        // LABEL_6: a subdiagram with no v record (+64, the d, r, and e records) gives 1.
        if s.v.is_empty() && s.equations.is_empty() {
            return true;
        }
        let mut all_angles = true;
        for record in s.v_array() {
            let node = match record {
                super::subdiagram::VRecord::V(node) => node,
                // An e record: slot 64 (`DCM2_e_node::n_constraints`, 0x270d10) gives 1, and an e node has no cf node
                // at +128. Slot 108 (`DCM2_e_node::scale_invariant`, 0x458d50) must be true, else the result is 1.
                // While v57 is 1, slot 4 (`an_e_node`) makes v57 slot 153 (`DCM2_e_node::angle_equation`, 0x458c70).
                super::subdiagram::VRecord::E(e) => {
                    if !self.e_scale_invariant(e) {
                        return true;
                    }
                    if all_angles {
                        all_angles = self.e_angle_equation(e);
                    }
                    continue;
                }
            };
            let d = match node {
                VNode::D(d) => d,
                VNode::R(n) => match self.r_node_scaling_record(s, n, all_angles) {
                    Some(angle) => {
                        all_angles = angle;
                        continue;
                    }
                    None => return true,
                },
            };
            if self.d_nodes[d].rows == 0 {
                continue;
            }
            // Decompiled lines 137 to 142: with a cf node (+128), the variable g node needs a record (+296) whose index
            // (+64) is not negative (`js` at 0xaaeb79), thus a member. A fixed neighbour or no record gives 1.
            if let Some(v) = self.v_variable_g(node)
                && s.record_of(v).is_none_or(|record| s.record(record).index < 0)
            {
                return true;
            }
            if !self.scale_invariant(d) {
                return true;
            }
            // Decompiled lines 145 to 164: the equal size (slot 77) of an internal equal distance must be a member, or
            // the set of a member. Else the result is 1 (the exit 0xaaede0, measured with `gdb` in `gen_13069_30`).
            if self.an_internal_equal_distance(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal distance has its equal size (slot 77)");
                let set = self.my_set(size);
                if !s.g.iter().any(|r| r.node == size || Some(r.node) == set) {
                    return true;
                }
            }
            if all_angles {
                all_angles = self.d_an_angle(d);
            }
        }
        if all_angles || s.g.is_empty() {
            return true;
        }
        self.old_fix_scaling_members(s)
    }

    /// `DCM2_geometries_coincident(g0, g1, L, A)` (0x5c4ab0) of two fixed neighbours of `old_fix_scaling_freedom`:
    /// two points, or a point and a line. The positions are slot 169 (`value(true)`) of each geometry. O(1).
    ///
    /// - Two points (the same type): `DCM2_geometry::identical(g0, g1, L, A, false)` (0x5c35e0, case 0) is
    ///   `L > |p0 − p1|`, with the difference `p0 − p1`.
    /// - A point and a line: the point goes first, and the result is [`point_on_curve`].
    ///
    /// A geometry with no cache (a part child) calls the application at each read, in the sequence of the original:
    /// `identical` reads g1, then g0 (decompiled lines 144 and 145 of 0x5c35e0). For a point and a line, the point
    /// (slot 169), then `DCM2_gm_distance_to_point` reads the direction (0x5c2ff8) and the base point (0x5c3012) of
    /// the line. Measured with `gdb` in the CAD model of the seed 12172.
    ///
    /// # Panics
    ///
    /// For two records that are not two points, or a point and a line.
    fn fixed_pair_coincident(&self, r0: &NumericG, r1: &NumericG) -> bool {
        let linear = self.globals.resolutions.linear;
        for g in [r0.node, r1.node] {
            if self.geometry(g).kind == GeometryKind::LINE {
                self.record_line_reads(g, &[LineRead::Direction, LineRead::Point]);
            }
        }
        match (self.numeric_geometry(r0).value, self.numeric_geometry(r1).value) {
            (GeometryValue::Point { position: p0 }, GeometryValue::Point { position: p1 }) => {
                linear > (p0 - p1).length()
            }
            (GeometryValue::Point { position }, line @ GeometryValue::Line { .. })
            | (line @ GeometryValue::Line { .. }, GeometryValue::Point { position }) => {
                point_on_curve(position, line, linear)
            }
            (a, b) => panic!("DCM2_geometries_coincident (0x5c4ab0) of {a:?} and {b:?} is not in the slice"),
        }
    }

    /// `DCM2_d_node::scale_invariant()` (0x401b60): refer to [`System::d_scale_invariant`]. O(n) in the g nodes.
    fn scale_invariant(&self, d: Id<DNode>) -> bool {
        self.d_scale_invariant(d)
    }

    /// `DCM2_subdiagram::component_constrained(g, c)` (0xab5db0): `true` if a constraint of a member with the same
    /// original (slot 496, `original`, 0x5eef90) constrains the component `c`. O(n·b) in the members and the bonds.
    ///
    /// A record that is not a geometry gives `true`. The byte +381 is clear. Each member with the identity class
    /// (+144) of `g` (a class above 0), or else with the original of `g` (slot 62, [`Self::split_original`]), goes to
    /// `component_constrained(record, c)` (0xab5fc0), from the record 0. Thus a split child gets the constraints of
    /// the members of its original (measured with `gdb` in `g1_zero_triangle_class_test`: the component 0 of the
    /// split child of the line 6 is an unknown). The node has no offsets.
    pub(crate) fn component_constrained(&self, s: &Subdiagram, g: Id<GNode>, c: i32) -> bool {
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 {
            return true;
        }
        let class = self.g_nodes[g].identity_class;
        s.g.iter().any(|r| {
            let same = (class > 0 && self.g_nodes[r.node].identity_class == class)
                || self.split_original(g) == self.split_original(r.node);
            same && (self.record_component_constrained(s, r.node, c) || self.active_term_component(r.node, c))
        })
    }

    /// `DCM2_subdiagram::component_constrained(record, c, flag)` (0xab5fc0). O(b) in the bonds.
    ///
    /// A set (the type bits 0x4000380) gives `true`. The angle component gives `true`. Path B: a pattern node for the
    /// component `offset_1_component` ([`Self::pattern_component_constrained`]), and an ellipse for its radii
    /// ([`Self::ellipse_component_constrained`]). For the other components, an active bond of the node with a d node of
    /// the effective type 0, 2, or 15 (the mask 0x8005) gives `true`, and the effective types from 40 go to
    /// [`Self::star_bond_component_constrained`]. A bond with an effective type of 16 thru 39 changes nothing. The node
    /// has no active constraint frame.
    fn record_component_constrained(&self, s: &Subdiagram, g: Id<GNode>, c: i32) -> bool {
        self.record_component_constrained_flagged(s, g, c, &mut Vec::new())
    }

    /// [`Self::record_component_constrained`] with the nodes that have the flag of the walk (`flagged`): the
    /// recursion of the ellipse radii gives the flag to each node that it visits. O(b) in the bonds of each node.
    fn record_component_constrained_flagged(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        c: i32,
        flagged: &mut Vec<Id<GNode>>,
    ) -> bool {
        let geometry = self.geometry(g);
        // A set (the type bits 0x4000380) gives `true` before the flag of the walk.
        if geometry.type_bit & SET_TYPE_BITS != 0 {
            return true;
        }
        flagged.push(g);
        if c == self.subdiagram_angle_component(s, g) {
            return true;
        }
        // Path B (decompiled lines 168 to 313): the component `offset_1_component`, or the component 4 of the types 3
        // and 9.
        if let Some(constrained) = self.circle_component_constrained(g, c) {
            return constrained;
        }
        if let Some(constrained) = self.pattern_component_constrained(g, c) {
            return constrained;
        }
        if geometry.kind.0 == 3 && matches!(c, 3 | 4) {
            return self.ellipse_component_constrained(s, g, c, flagged);
        }
        // The loop reads only the active bonds (the count +16 of the list +168). Measured with `gdb` in the CAD model
        // of the seed 1458 (step 45): the line 2 with an inactive COINCIDENT to a point gets the fixed type 3 for its
        // component 0.
        for h in self.active_bonds(g) {
            let kind = effective_type(self.d_nodes[self.bonds[h].d_node].kind).0;
            let kind = u32::try_from(kind).unwrap_or(u32::MAX);
            if kind >= 40 {
                if self.star_bond_component_constrained(g, self.bonds[h].d_node, c) {
                    return true;
                }
                continue;
            }
            // The effective types 16 thru 39 (for example the curve length, 25) are in neither test of the loop
            // (`<= 0xF` and `- 40 <= 0x29`): the bond does not constrain the component.
            if kind > 15 {
                continue;
            }
            if CONSTRAINING_TYPES & (1 << kind) != 0 {
                return true;
            }
        }
        false
    }

    /// Path B of `component_constrained(record, c, flag)` (0xab5fc0, decompiled lines 168 to 313) for a circle (type
    /// 2, or type 12 with "use best code") and its component `offset_1_component` (0xab44d0), the radius 2. The result
    /// is `None` for each other node and component. O(b + r) in the bonds and the r nodes of the node.
    ///
    /// 1. An active bond (the count +16 of the list +168, from the head) that is not to the centre
    ///    ([`Self::to_circle_centre`], 0x61dce0) gives `true`. Thus a CONCENTRIC does not constrain the radius.
    /// 2. An active radius bond (the count +16 of the list +176 is more than 0) gives `true`.
    /// 3. LABEL_91: the node has no active constraint frame (`n_active_cf`) in the port, thus the result is `false`.
    ///
    /// Measured with `gdb` in the CAD model of the seed 15301 (the first `minimise` of the step 44): the internal
    /// circle of the drag, with only a CONCENTRIC to the internal point, gets the column −5 and the fixed type 3 for
    /// its radius, thus n = 9.
    fn circle_component_constrained(&self, g: Id<GNode>, c: i32) -> Option<bool> {
        let kind = self.geometry(g).kind.0;
        if !matches!(kind, 2 | 12) || c != self.subdiagram_offset_1_component(g) {
            return None;
        }
        if self.active_bonds(g).into_iter().any(|h| !self.to_circle_centre(h)) {
            return Some(true);
        }
        let node = &self.g_nodes[g];
        Some(node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0)
    }

    /// Path B of `component_constrained(record, c, flag)` (0xab5fc0, decompiled lines 168 to 313) for an ellipse (type
    /// 3) and a radius component: 3 (the major radius) or 4 (the minor radius). O(b) in the active bonds, plus the
    /// recursion.
    ///
    /// For each active bond (the count +16 of the list +168, from the head) whose d node is not a CONCENTRIC (type 2)
    /// and not an angle (slot 204, `angle(false)`):
    ///
    /// 1. The types 40, 45 with the component 3, 44 with the component 4, and a COINCIDENT with
    ///    [`Self::point_on_other_ellipse_axis`] give nothing.
    /// 2. Else a d node that is not the equal radius of the component (44 for 3, 45 for 4) gives `true`.
    /// 3. Else the other end gives `true` if it has no record (+296), or if its record is not a member (+64 ≤ 0), or if
    ///    it has no flag and its record constrains the component (the recursion with the same flag).
    ///
    /// Then an active radius bond (the count +16 of the list +176) of an r node of the type 10 (the component 3) or 11
    /// (the component 4) gives `true`. The node has no active constraint frame, thus the result is `false`.
    fn ellipse_component_constrained(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        c: i32,
        flagged: &mut Vec<Id<GNode>>,
    ) -> bool {
        let equal_radius = if c == 3 { 44 } else { 45 };
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind.0;
            if kind == 2 || self.slot_204_angle(d) {
                continue;
            }
            let skip = kind == 40
                || (kind == 45 && c == 3)
                || (kind == 44 && c == 4)
                || (kind == 6 && self.point_on_other_ellipse_axis(h, c));
            if skip {
                continue;
            }
            if !matches!(c, 3 | 4) || kind != equal_radius {
                return true;
            }
            let other = self.other_node(h);
            let Some(record) = s.record_of(other) else {
                return true;
            };
            if s.record(record).index <= 0 {
                return true;
            }
            if !flagged.contains(&other) && self.record_component_constrained_flagged(s, other, c, flagged) {
                return true;
            }
        }
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return false;
        };
        let active = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        let radius_type = if c == 3 { 10 } else { 11 };
        matches!(c, 3 | 4)
            && nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(active)
                .any(|h| self.r_nodes[self.radius_bonds[h].r_node].kind.0 == radius_type)
    }

    /// The static `point_on_other_ellipse_axis(h, c)` (0xaa3780): `true` if the point at the other end of the bond
    /// `h` of an ellipse is on a line that is an axis of the ellipse, and the line has a point at the centre. O(b²) in
    /// the COINCIDENT bonds.
    ///
    /// For each COINCIDENT bond of the point (`store_all_bonds(6)`, 0x5ecc80) to a line: the line must be
    /// perpendicular (the component 3) or parallel (else) to the ellipse (the parallel classes +148). Then a
    /// COINCIDENT bond of the line to a point that is concentric to the ellipse (the class +152) gives `true`.
    fn point_on_other_ellipse_axis(&self, h: Id<Bond>, c: i32) -> bool {
        let ellipse = self.bonds[h].g_node;
        let point = self.other_node(h);
        let coincident = |g: Id<GNode>| {
            let mut stack = Vec::new();
            self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
            stack
        };
        coincident(point).into_iter().any(|b| {
            let line = self.other_node(b);
            if self.geometry(line).kind != GeometryKind::LINE {
                return false;
            }
            let axis = if c == 3 {
                self.perpendicular_classes(line, ellipse)
            } else {
                self.g_parallel(line, ellipse)
            };
            axis && coincident(line).into_iter().any(|b2| {
                let centre = self.other_node(b2);
                self.geometry(centre).kind == GeometryKind::POINT && self.concentric_classes(centre, ellipse)
            })
        })
    }

    /// The rows of `process_for_resolve` (0xac7e40): each v record that is `required` gets a row. O(m).
    ///
    /// A d node record (slot 24) is not an e node (slot 32), and no record is a duplicate (+48). With +374 set,
    /// `d_node_overdef_row` (0xac5090) makes the row, else `d_node_diag_row` (0xac4b50). The two give the number of
    /// rows k of a `DCM2_dimension_row`, or no row. For a COINCIDENT or a TANGENT, `check_singular_tangent_row` can
    /// make a singular tangent row in place of the dimension row ([`SingularRowState`]). That row gets the next row
    /// number with no `set_nrows`, and it attaches to its own v record ([`Self::singular_matrix_row`]). The second
    /// flag of the singular tangent rows stays for the full loop. An r node record (slot 56) that is not a hub node gets a
    /// `DCM2_radius_row` (0x6da440, vtable 0xde9250) with k = 1, unless its type (+236) is 61 (a scale factor row).
    /// The constructor of the matrix row (0x6da2b0) calls `set_nrows(k)` of the record. `recalculate_scales`
    /// (0x75a400) calls slot 680 of each row from the head of the list +304: `set_scale_factor(false)` of an equal
    /// curvature row (refer to `numeric/equal_curvature_row.rs`), and nothing for the other rows. The other steps
    /// after the rows change nothing in the slice: the flags of the rows, `verify_row_numbers`
    /// (0xaad650, the rows have the numbers 0 to m − 1 in their order), the dragged rows (type 45),
    /// `assign_offset_freedoms` (+358 is clear), and `assign_copy_freedoms` (no copy). Slot 272 of each row comes
    /// after the angle scales of `process_for_resolve`.
    ///
    /// A d node with an alias parametric end and the effective type DISTANCE gets a `DCM2_parametric_row`
    /// ([`Self::make_parametric_row`], [`Self::parametric_matrix_row`]). The first required star d node of a midpoint
    /// star gets a `DCM2_midstar_row` with one row (refer to `numeric/midstar_row.rs`), and the flag of its constructor
    /// skips the two other star d nodes ([`Self::pattern_row_flagged`]).
    ///
    /// With `compute`, the rows are those of `process_for_compute` (0xac8e20): [`Self::d_node_compute_row`] makes
    /// each row.
    ///
    /// A distance that [`Self::pp_on_l_candidate`] accepts goes to [`Self::pp_on_l_row`], which can make the row a
    /// `DCM2_pp_on_l_row` and write the root of the d node.
    ///
    /// Each row with a `DCM2_dimension_row` part (a dimension row, a minimum row, a parametric row, and a dependence
    /// row) regenerates the ends of its d node first ([`Self::regenerate_if_necessary`]). The sentinel of
    /// `process_for_resolve` (0xac7e40) and `process_for_compute` (0xac8e20) keeps the regenerated nodes of the call.
    /// The pattern rows are not in the slice of the regenerate: their ends are not regenerated parametrics.
    ///
    /// With the byte +368 ([`Subdiagram::foa`]), the rows are those of `process_for_foa` (0x53ad80), with the row
    /// tests of `process_for_resolve`: a minimum d node, a d node with the bit 16 of +296 (`drag_construction`), and
    /// an r node with the bit 1 of +248 get no row. Only a row of the list +304 adds its rows to m: a row of the list
    /// +320 does not, and an e record gets the rows of `process_for_compute`. No loop row follows. The result is the
    /// d node of each d record whose row went into the list +304, in the order of the records: `process_for_foa`
    /// calls `allocate_foa_data` (slot 132) of those d nodes. Without the byte the result is empty.
    ///
    /// # Panics
    ///
    /// For a scale factor row, and for the panics of the row tests and of the regenerate. With the byte +368, for a
    /// renormalised d node in a set (`DCM2_foa_renormalised_in_set_row`).
    pub(crate) fn make_rows(&mut self, s: &mut Subdiagram, compute: bool) -> Vec<Id<DNode>> {
        self.delete_rows(s);
        // Only the head of the list +336 (`min_row`, 0x6f2ef0) has a reader, thus the rows of an earlier pass go.
        s.min_rows.clear();
        let foa = s.foa;
        let mut foa_rows = Vec::new();
        // The d node of the record of the loop and the count of the rows of the list +304 before its row.
        let mut pending: Option<(usize, Id<DNode>)> = None;
        let mut state = SingularRowState::default();
        // The stack of the `DCM2_dimension_row_parametric_sentinel` of the process call (refer to
        // `regenerate_row_ends`).
        let mut regenerated = Vec::new();
        // The e records of a local subdiagram are in the v array with the d and r records.
        let mut next_equation = 0;
        for j in 0..s.v.len() {
            if let Some((before, d)) = pending.take()
                && s.rows.len() > before
            {
                foa_rows.push(d);
            }
            self.make_equation_rows(s, &mut next_equation, j, compute || foa);
            // A duplicate record (+48) gets no row: the r branch needs no mark, and the d branch then needs a d node
            // with no mark (0xac7e40, decompiled lines 437 and 439, and 0xac8e20, lines 458 and 489).
            if self.pattern_row_flagged(s, j) || !required(&s.v[j]) || s.v[j].duplicate {
                continue;
            }
            if foa && self.foa_skips_record(s, j) {
                continue;
            }
            if foa && let VNode::D(d) = s.v[j].node {
                pending = Some((s.rows.len(), d));
            }
            let list = self.subdiagram_list(s, ListOwner::V(s.v[j].node));
            if list.is_none() {
                // An r record with no list gets no row (`process_for_resolve`, 0xac7e40, decompiled line 467). A d
                // record with no list gets no row either, after the reads of `pp_on_l_row`.
                if let VNode::D(d) = s.v[j].node {
                    self.d_record_without_list(s, j, d, compute);
                }
                continue;
            }
            let minimum = list == Some(RowList::Minimum);
            if let VNode::D(d) = s.v[j].node
                && self.pattern_star_of_d(d).is_some()
            {
                let row = self.make_pattern_row(s, d);
                s.m += row.n_active_rows();
                s.rows.push(row);
                continue;
            }
            let k = match s.v[j].node {
                VNode::R(r) => {
                    assert!(
                        self.r_nodes[r].kind.0 != 61,
                        "DCM2_scale_factor_row (process_for_resolve, 0xac7e40) is not in the slice"
                    );
                    Some(1)
                }
                VNode::D(d) if compute => self.d_node_compute_row(s, d, &mut state),
                VNode::D(d) if s.params_374 => self.d_node_overdef_row(s, d, &mut state),
                VNode::D(d) => self.d_node_diag_row(s, d, &mut state),
            };
            if !matches!(list, Some(RowList::Main | RowList::Minimum)) {
                self.stop_at_special_row_out_of_main_list(&state, list);
            }
            if let Some(made) = state.made.take() {
                let row = self.singular_matrix_row(s, made, s.m);
                self.store_singular_iq(s, row.singular.as_ref().expect("a singular tangent row"));
                s.m += row.n_active_rows();
                s.rows.push(row);
                continue;
            }
            if let Some(star) = state.symmetry.take() {
                // The star row has no `DCM2_dimension_row` part, thus no regenerate.
                let row = self.make_star_row(s, star);
                s.m += row.n_active_rows();
                s.rows.push(row);
                continue;
            }
            if let Some(star) = state.midstar.take() {
                // The constructor (0x6e0a70): the base `DCM2_matrix_row` with the v record of the d node and one row,
                // then the regenerate of the two ends. The flag of the three star d nodes is
                // `pattern_row_flagged`.
                if let VNode::D(d) = s.v[j].node {
                    self.regenerate_row_ends(s, d, &mut regenerated);
                }
                s.v[j].set_nrows(1);
                let mut row = MatrixRow::of_record(j, &s.v[j], s.m);
                row.midstar = Some(star);
                s.m += row.n_active_rows();
                s.rows.push(row);
                continue;
            }
            if let Some(d) = state.equal_derivative.take() {
                // The constructors (0x6e0900, 0x6e0ed0): the base `DCM2_matrix_row` with the v record of the d node and
                // one row (two rows for the types 53 and 54, 0x6e0be0 and 0x6e0790), the regenerate of the two ends,
                // then the fields of the row. The constructor of a `DCM2_equal_curvature_row` then calls
                // `set_scale_factor(true)` (0x6dc5b0).
                self.regenerate_row_ends(s, d, &mut regenerated);
                s.v[j].set_nrows(if matches!(self.d_nodes[d].kind.0, 53 | 54) {
                    2
                } else {
                    1
                });
                let mut row = MatrixRow::of_record(j, &s.v[j], s.m);
                let e = self.make_equal_derivative_row(s, d);
                if e.row_type == super::equal_curvature_row::EQUAL_CURVATURE_ROW_TYPE {
                    let _ = self.equal_curvature_set_scale_factor(s, &e, true);
                }
                if e.row_type == super::equal_curvature_row::EQUAL_CURVATURE_DERIVATIVE_ROW_TYPE {
                    let _ = self.equal_curvature_derivative_set_scale_factor(s, &e, true);
                }
                row.equal_derivative = Some(Box::new(e));
                s.m += row.n_active_rows();
                s.rows.push(row);
                continue;
            }
            if let Some((d, kind)) = state.parameter.take() {
                // The constructors (0x6dfdb0, 0x6e1480): the base `DCM2_matrix_row` with the v record of the d node and
                // one row, the regenerate of the two ends, then the fields of the row.
                assert!(
                    !minimum,
                    "the parameter row of a minimum d node (d_node_row, 0xab1720) is not in the slice"
                );
                self.regenerate_row_ends(s, d, &mut regenerated);
                s.v[j].set_nrows(1);
                let mut row = MatrixRow::of_record(j, &s.v[j], s.m);
                row.parameter = Some(Box::new(self.make_parameter_row(d, kind)));
                s.m += row.n_active_rows();
                s.rows.push(row);
                continue;
            }
            if let Some(d) = state.curve_length.take() {
                // The constructor (0x6dff80): the base `DCM2_matrix_row` with the v record of the d node and one row,
                // the regenerate of the two ends, then the two numeric parameters.
                assert!(
                    !minimum,
                    "the curve length row of a minimum d node (d_node_row, 0xab1720) is not in the slice"
                );
                self.regenerate_row_ends(s, d, &mut regenerated);
                s.v[j].set_nrows(1);
                let mut row = MatrixRow::of_record(j, &s.v[j], s.m);
                row.curve_length = Some(Box::new(self.make_curve_length_row(s, d)));
                s.m += row.n_active_rows();
                s.rows.push(row);
                continue;
            }
            if let Some(row) = state.dependence.take() {
                // The base constructor (0x6da2b0) gives one row with the number −1 to the v record, and the row goes
                // into the list +344, not into +304. Thus m does not change. The fields of the row do not read the
                // geometries, thus the regenerate of its `DCM2_dimension_row` part can come after them.
                s.v[j].set_nrows(1);
                self.regenerate_row_ends(s, row.d, &mut regenerated);
                s.dependence_rows.push(row);
                continue;
            }
            if let Some(d) = state.parametric.take() {
                assert!(
                    !minimum,
                    "the parametric row of a minimum d node (d_node_row, 0xab1720) is not in the slice"
                );
                self.regenerate_row_ends(s, d, &mut regenerated);
                let parametric = self.make_parametric_row(s, d);
                // `DCM2_subdiagram::verify_row_numbers` (0xaad650) after the rows: refer to
                // `parametric_verify_row_numbers`. The rows of the port are in the order of their first numbers.
                let mut row = Self::parametric_matrix_row(s, j, parametric, s.m);
                let active = Self::parametric_verify_row_numbers(&mut row, s.m);
                s.m += active;
                s.rows.push(row);
                continue;
            }
            let Some(k) = k else { continue };
            if minimum {
                // `d_node_row` (0xab1720) returns the row of a minimum d node before `pp_on_l_row`. The row is not in
                // the list +304, thus `process_for_compute` (0xac8e20, decompiled line 504) does not add it to m.
                // `process_for_resolve` (0xac7e40, decompiled line 492) adds the rows of each list to m.
                assert!(
                    compute,
                    "the minimum row of process_for_resolve (0xac7e40) is not in the slice"
                );
                if let VNode::D(d) = s.v[j].node {
                    self.regenerate_row_ends(s, d, &mut regenerated);
                }
                s.v[j].set_nrows(k);
                let row = MatrixRow::of_record(j, &s.v[j], s.m);
                s.min_rows.push(row);
                continue;
            }
            // Case 0 of `d_node_row` (0xab1720): `pp_on_l_row` (0x85e260) before the row.
            let pp_on_l = match s.v[j].node {
                VNode::D(d) if self.pp_on_l_candidate(d) => self.pp_on_l_row(s, j),
                _ => None,
            };
            // With no list, `pp_on_l_row` writes the root of its d node and gives no row, and `d_node_row` makes no
            // `DCM2_dimension_row` (LABEL_16 needs the list). Thus the record gets no row and no `set_nrows`.
            let Some(list) = list else {
                continue;
            };
            // A `DCM2_pp_on_l_row` and a `DCM2_radius_row` have no `DCM2_dimension_row` part.
            if let (VNode::D(d), None) = (s.v[j].node, &pp_on_l) {
                self.regenerate_row_ends(s, d, &mut regenerated);
            }
            s.v[j].set_nrows(k);
            let mut row = MatrixRow::of_record(j, &s.v[j], s.m);
            row.pp_on_l = pp_on_l;
            if list == RowList::Variable {
                // `process_for_compute` (0xac8e20, decompiled line 504) and `process_for_foa` (0x53ad80, LABEL_109)
                // add only the rows of the list +304 to m. `process_for_resolve` (0xac7e40, decompiled line 492) adds
                // the row of each list.
                if !compute && !foa {
                    s.m += row.n_active_rows();
                }
                s.variable_rows.push(VariableRow::Matrix(Box::new(row)));
                continue;
            }
            s.m += row.n_active_rows();
            s.rows.push(row);
        }
        if let Some((before, d)) = pending.take()
            && s.rows.len() > before
        {
            foa_rows.push(d);
        }
        let end = s.v.len();
        self.make_equation_rows(s, &mut next_equation, end, compute || foa);
        // `DCM2_subdiagram::recalculate_scales` (0x75a400): slot 680 of each row of the list +304 from its head. Only
        // a `DCM2_equal_curvature_row` (0x6e35a0) and a `DCM2_equal_curvature_derivative_row` (0x6e35b0) act in the
        // port.
        for index in (0..s.rows.len()).rev() {
            let _ = self.equal_curvature_rows_recalculate_scales(s, index);
        }
        // `process_for_foa` makes no loop row.
        if !foa {
            self.make_loop_rows(s, compute);
        }
        // The constructor of a `DCM2_sing_tang_para_row` (0x6db000) can set the byte +178.
        if state.modified {
            s.modified = true;
        }
        // `DCM2_subdiagram::verify_row_numbers` (0xaad650): slot 256 (`pre_verify_row_numbers`) of each row, then
        // `initialise_dependencies` of each row of the list +344 from its head, after the numbers of the other rows.
        self.singular_pre_verify_row_numbers(s);
        for k in (0..s.dependence_rows.len()).rev() {
            self.initialise_dependencies(s, k);
        }
        foa_rows
    }

    /// The record tests of the row loop of `process_for_foa` (0x53ad80) before the row: `true` if the record `j`
    /// gets no row. A d node that is a minimum (slot 122, `is_a_minimum`) or a drag construction (slot 88, the bit 16
    /// of +296), and an r node that is a drag construction (slot 88, the bit 1 of +248), get no row. O(1).
    ///
    /// # Panics
    ///
    /// For a renormalised d node (slot 82) in a set (slot 263) whose partner (slot 162) is not between rigid nodes
    /// (slot 147) and whose first end is in a non-rigid set (slot 111): the original makes a
    /// `DCM2_foa_renormalised_in_set_row`, which the port does not have. The non-rigid sets are the scalable sets
    /// (the types 7 thru 9).
    fn foa_skips_record(&self, s: &Subdiagram, j: usize) -> bool {
        match s.v[j].node {
            VNode::R(r) => self.r_nodes[r].drag_construction,
            VNode::D(d) => {
                if self.is_a_minimum(d) || self.d_nodes[d].flags & 0x1_0000 != 0 {
                    return true;
                }
                if let Some(r) = self.split_nodes.renormalised.get(&d)
                    && self.within_set(d)
                    && !self.d_between_rigid(r.partner, false)
                {
                    let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                    assert!(
                        !matches!(self.geometry(self.graph_node(g)).kind.0, 7..=9),
                        "the DCM2_foa_renormalised_in_set_row of process_for_foa (0x53ad80) of a renormalised d node \
                         in a scalable set comes with task C.1nn"
                    );
                }
                false
            }
        }
    }

    /// The row of the d record `j` (the d node `d`) with no list (`DCM2_subdiagram::list`, 0xaaa6c0, gives null in
    /// the diagnostic mode for the d node of a simple inequality variable that is a member). O(b1 · b2) in the
    /// coincident bonds of the two ends.
    ///
    /// `d_node_diag_row` (0xac4b50) reads the list first. For a DISTANCE with no list, case 0 goes to LABEL_4: an
    /// alias parametric end without the bit 4 of +296 makes a parametric row with no list, else `d_node_row`
    /// (0xab1720). In `d_node_row`, two point ends and one constraint (`n_constraints`, +248) call `pp_on_l_row(d, k,
    /// null)` (0x85e260): in the diagnostic mode it finds the common line and writes the root of the d node
    /// ([`Self::pp_on_l_row`]), then the null list gives no row. Else an internal equal distance calls
    /// `offset_circle_row` with option 1000560. A d node of a different case gives null at LABEL_15. With no list,
    /// the dimension row of LABEL_16 does not occur, thus m does not change. An ANGLE goes from the default case of
    /// `d_node_diag_row` to LABEL_4 and then to case 1 of `d_node_row`, which gives null with no list.
    ///
    /// Measured with `gdb` in the ineq session 2047 (step 10, `re_evaluate`): `list` gives null for the DISTANCE 3 of
    /// the variable 4, `pp_on_l_row` gets the list null, and `d_node_diag_row` gives null.
    ///
    /// In `process_for_compute` (0xac8e20), `d_node_compute_row` (0xac5630) gives null at once with no list. In
    /// `d_node_overdef_row` (0xac5090, the byte +374), the types 0 and 1 go to `d_node_row` with no test of the alias
    /// parametric ends.
    ///
    /// # Panics
    ///
    /// For the paths that the measure does not reach: one record at the two ends, a type other than DISTANCE and
    /// ANGLE, a parametric row with no list, a minimum, and an internal equal distance.
    fn d_record_without_list(&mut self, s: &mut Subdiagram, j: usize, d: Id<DNode>, compute: bool) {
        if compute {
            // `d_node_compute_row` (0xac5630) reads the list first and gives null with no list.
            return;
        }
        let [g1, g2] = self.d_ends(d);
        assert!(
            s.record(self.use_numericg(s, g1)).node != s.record(self.use_numericg(s, g2)).node,
            "a d record with no list and one record at its two ends (d_node_diag_row, 0xac4b50) comes with task C.1le"
        );
        let node = &self.d_nodes[d];
        assert!(
            matches!(node.kind, ConstraintKind::DISTANCE | ConstraintKind::ANGLE),
            "the d record of the type {} with no list (d_node_diag_row, 0xac4b50) comes with task C.1le",
            node.kind.0
        );
        // `d_node_overdef_row` (0xac5090, the byte +374) goes with no list from the types 0 and 1 to `d_node_row` at
        // LABEL_20, with no test of the alias parametric ends.
        assert!(
            s.params_374
                || effective_type(node.kind) != ConstraintKind::DISTANCE
                || node.flags & 4 != 0
                || !(self.an_alias_parametric(g1) || self.an_alias_parametric(g2)),
            "the parametric row with no list of d_node_diag_row (0xac4b50) comes with task C.1le"
        );
        if node.kind == ConstraintKind::ANGLE {
            // The default case of `d_node_diag_row` goes to LABEL_4 and then to `d_node_row`, whose case 1 gives null
            // at once with no list.
            return;
        }
        assert!(
            !self.is_a_minimum(d),
            "the minimum d node with no list of d_node_row (0xab1720) comes with task C.1le"
        );
        let points = [g1, g2].iter().all(|&g| self.geometry(g).kind == GeometryKind::POINT);
        if points && node.rows == 1 {
            let _ = self.pp_on_l_row(s, j);
            return;
        }
        assert!(
            !self.an_internal_equal_distance(d),
            "offset_circle_row (d_node_row, 0xab1720) of an internal equal distance with no list comes with task \
             C.1le"
        );
    }

    /// `DCM2_subdiagram::d_node_diag_row(d, first, flag, flag)` (0xac4b50) for the slice: the number of rows of the
    /// row of `d`, or `None` for no row. O(b) in the bonds.
    ///
    /// - A concentric (case 2) that is not `confocal_not_concentric` (0x408500, an end of the type 6) goes to
    ///   [`Self::allocate_equivalence_bond`].
    /// - A tangent (case 7) with +376 (t nodes) clear: two set records with two alias parametric ends make a set
    ///   tangent row (not in the slice), and `angular_tangent_required` (0xaaad80) makes a
    ///   `DCM2_angular_tangent_row`. With +376 these two tests do not run. Else
    ///   [`Self::check_singular_tangent_row`], then `check_scalable_set_tangent_row` (0x97b860), and with no row
    ///   LABEL_4 makes a parametric row for an alias parametric end without the bit 4 of +296
    ///   ([`Self::parametric_or_special_row`]). Else `d_node_row`.
    /// - An equal radius (case 12) of two circles, and the types 44 and 45, give no row.
    /// - A PARALLEL (case 4) gets a row from [`Self::make_angle_constraint_row`].
    /// - A coincident (case 6) with the bit 0 or 2 of +296 goes to [`Self::allocate_equivalence_bond`].
    /// - The distance, the other coincidents, and the other types go through the tests of
    ///   [`Self::d_node_overdef_row`].
    ///
    /// A d record with no list goes to [`Self::d_record_without_list`] before this function.
    ///
    /// # Panics
    ///
    /// For PERPENDICULAR (`make_angle_constraint_row`), for the set and parametric rows, and for the panics of the
    /// steps.
    fn d_node_diag_row(&self, s: &Subdiagram, d: Id<DNode>, state: &mut SingularRowState) -> Option<usize> {
        let [g1, g2] = self.d_ends(d);
        let kind = self.d_nodes[d].kind.0;
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        match kind {
            // LABEL_4 then goes to `d_node_row`, which is not in the slice for the type 4.
            4 | 5 => {
                if self.make_angle_constraint_row(s, d) {
                    self.d_node_row(s, d, state)
                } else {
                    None
                }
            }
            6 if self.d_nodes[d].flags & 5 != 0 => self.allocate_equivalence_bond(s, d),
            2 => {
                assert!(
                    self.geometry(g1).kind.0 != 6 && self.geometry(g2).kind.0 != 6,
                    "confocal_not_concentric (d_node_diag_row, 0xac4b50) is not in the slice"
                );
                self.allocate_equivalence_bond(s, d)
            }
            7 => {
                // With the byte +376 (`use_t_nodes`) clear, the set and angular tests run. With it, the singular
                // tangent test follows at once.
                if !self.subdiagram_t_nodes(s) {
                    self.assert_no_set_tangent_row(s, d, "d_node_diag_row (0xac4b50)");
                    assert!(
                        !self.angular_tangent_required(d),
                        "the DCM2_angular_tangent_row of d_node_diag_row (0xac4b50) is not in the slice"
                    );
                }
                if self.check_singular_tangent_row(s, d, state) {
                    return Some(1);
                }
                self.check_scalable_set_tangent_row(s, self.d_nodes[d].bonds[0]);
                // LABEL_4: the effective type of a TANGENT is DISTANCE (slot 155 is 0). Without the bit 4 of +296, an
                // alias parametric end gets `special_parametric_row` (0x458080) or a `DCM2_parametric_row`.
                if self.d_nodes[d].flags & 4 == 0 && (self.an_alias_parametric(g1) || self.an_alias_parametric(g2)) {
                    return Some(self.parametric_or_special_row(s, d, state));
                }
                self.d_node_row(s, d, state)
            }
            12 if circle(g1) && circle(g2) => None,
            44 | 45 => None,
            _ => self.d_node_overdef_row(s, d, state),
        }
    }

    /// The first test of a TANGENT in `d_node_diag_row` (0xac4b50), `d_node_overdef_row` (0xac5090), and
    /// `d_node_compute_row` (0xac5630): the solve records (`use_numericg`, +128) of the two ends are sets (the type bits
    /// 0x4000380), and the two ends are alias parametrics. Then the original makes the row of `special_parametric_row`
    /// (0x458080) or a `DCM2_set_tangent_row` (0x80 bytes). O(1).
    ///
    /// # Panics
    ///
    /// If the test passes: the set tangent row is not in the slice. `caller` names the function in the panic.
    fn assert_no_set_tangent_row(&self, s: &Subdiagram, d: Id<DNode>, caller: &str) {
        let [g1, g2] = self.d_ends(d);
        let set = |g: Id<GNode>| self.geometry(s.record(self.use_numericg(s, g)).node).type_bit & SET_TYPE_BITS != 0;
        assert!(
            !(set(g1) && set(g2) && self.an_alias_parametric(g1) && self.an_alias_parametric(g2)),
            "the DCM2_set_tangent_row of {caller} is not in the slice"
        );
    }

    /// `DCM2_subdiagram::check_singular_tangent_row(h, first, flag, flag)` (0x97a920) for a tangent with its first
    /// bond (+120): [`Self::singular_tangent_check`]. O(b²) in the bonds of the ends.
    ///
    /// In `o4_tangent_circles` and `c8_fillet` the original gives null for each tangent (measured with `gdb`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::singular_tangent_check`].
    fn check_singular_tangent_row(&self, s: &Subdiagram, d: Id<DNode>, state: &mut SingularRowState) -> bool {
        self.singular_tangent_check(s, self.d_nodes[d].bonds[0], state)
    }

    /// `DCM2_subdiagram::d_node_row(d, first, flag, flag)` (0xab1720) for the slice: the number of rows of a
    /// `DCM2_dimension_row`, that is `n_constraints` (+248), or `None` for no row. O(1).
    ///
    /// If slot 976 (`is_a_minimum`) gives `true` and the d node has a row list, the row is a `DCM2_dimension_row`
    /// with `n_constraints` rows (decompiled lines 110 to 128), thus the count is the same. Else the bit 4 of +296 is
    /// clear. A distance (case 0) of two points with one constraint goes to `pp_on_l_row` (0x85e260): with a common
    /// line, the row is a `DCM2_pp_on_l_row` with one row, which `make_rows` makes with
    /// [`Self::pp_on_l_row`]. Else, and for the other distances (the internal equal distance test gives no row),
    /// the row is a dimension row with `n_constraints` rows. A tangent (case 7) without
    /// `angular_tangent_required` and the default case (the angle, the concentric, the parallel, the perpendicular)
    /// make a dimension row.
    ///
    /// An equal radius (case 12) without "use best code" (manager globals +19) goes to LABEL_15, a dimension row. With
    /// the byte, two circle records whose radius components (2) have the two fixed types give no row, and the other
    /// records give a dimension row. The types 30, 60, 64, 66, and 81 give no row. The types that the switch does not
    /// name (the default case, LABEL_15) make a dimension row.
    ///
    /// # Panics
    ///
    /// For the types of the switch with a row of a different class: the curve length (25), the pattern (42), the
    /// interpolation parameter row of the type 46, the types 49 to 59 that are not internal equal derivatives, the ERT
    /// (65), the t value (71), the equal t (72), and the ted rows (73 to 77, 80). The symmetries (40 and 41) give their
    /// star to `state` (refer to [`Self::make_star_row`]), the midstar d nodes (47 and 48) give their midpoint star
    /// (refer to `numeric/midstar_row.rs`), and a PARAMETER_VALUE (46) gives the class of its parameter row (refer to
    /// `numeric/parameter_row.rs`).
    fn d_node_row(&self, s: &Subdiagram, d: Id<DNode>, state: &mut SingularRowState) -> Option<usize> {
        let node = &self.d_nodes[d];
        let rows = usize::try_from(node.rows).unwrap_or(0);
        if self.is_a_minimum(d) {
            return Some(rows);
        }
        match node.kind.0 {
            30 | 60 | 64 | 66 | 81 => None,
            12 if self.globals.use_best_code => {
                let [g1, g2] = self.d_ends(d);
                let [r1, r2] = [g1, g2].map(|g| s.record(self.use_numericg(s, g)));
                let circle = |r: &NumericG| matches!(self.geometry(r.node).kind.0, 2 | 12);
                let fixed = |r: &NumericG| super::scaling::fixed_type(r, 2) != 0;
                (!(circle(r1) && circle(r2) && fixed(r1) && fixed(r2))).then_some(rows)
            }
            15 => {
                state.dependence = self.make_dependence_row(s, d);
                state.dependence.as_ref().map(|_| 1)
            }
            // Cases 40 and 41 (LABEL_66): with `n_constraints` and the row list +304, a `DCM2_symmetry_row(first,
            // symmetry_star(d), list, flag)` (0x6da8a0) with the star of slot 288.
            40 | 41 => {
                if rows == 0 {
                    return None;
                }
                let star = self.symmetry_star_of_d(d).unwrap_or_else(|| {
                    panic!(
                        "d_node_row (0xab1720) of the type {}: the d node {d:?} has no symmetry star",
                        node.kind.0
                    )
                });
                state.symmetry = Some(star);
                Some(rows)
            }
            // Cases 47 and 48 (LABEL_34): with the row list +304, a `DCM2_midstar_row(first, d, list, flag)` (0x6e0a70)
            // with one row. Refer to `numeric/midstar_row.rs`.
            47 | 48 => {
                let star = self.midstar_star_of_d(d).unwrap_or_else(|| {
                    panic!(
                        "d_node_row (0xab1720) of the type {}: the d node {d:?} has no midpoint star",
                        node.kind.0
                    )
                });
                state.midstar = Some(star);
                Some(1)
            }
            // Case 0x31 with `an_internal_equal_deriv1_dir`: a `DCM2_equal_direction_row(first, d, list)` (0x6e0900)
            // with one row, case 0x33 with `an_internal_equal_curvature`: a `DCM2_equal_curvature_row(first, d,
            // list)` (0x6e0ed0) with one row, and case 0x34 with `an_internal_equal_deriv_cur`: a
            // `DCM2_equal_curvature_derivative_row` (0x6e1120) with one row. `make_rows` calls the constructors,
            // refer to `numeric/equal_derivative_row.rs` and `numeric/equal_curvature_row.rs`.
            49 | 51 | 52 if self.an_internal_equal_derivative(d) => {
                state.equal_derivative = Some(d);
                Some(1)
            }
            // Cases 0x35 and 0x36 with `an_internal_equal_derivative`: a `DCM2_equal_first_derivative_row(first, d, list)`
            // (0x6e0be0) or a `DCM2_equal_second_derivative_row` (0x6e0790) with two rows. Refer to
            // `numeric/equal_vector_row.rs`.
            53 | 54 if self.an_internal_equal_derivative(d) => {
                state.equal_derivative = Some(d);
                Some(2)
            }
            // Case 0x2E: a d node that is not a `DCM2_var_para_d_node` (slot 78) asks `interp_parameter_bond` first.
            // Then an internal equal parameter value gets a `DCM2_equal_parameter_row(first, d, list)` (0x6e1480),
            // a `DCM2_var_para_d_node` a `DCM2_var_parameter_row(first, d, list)` (0x6dfcc0), and each other d node
            // a `DCM2_fixed_parameter_row(first, d, list)` (0x6dfdb0) if the byte +368 ([`Subdiagram::foa`]) is
            // clear. With the byte, that d node gets no row. Each row has one row. Refer to `numeric/parameter_row.rs`.
            46 => {
                let var_para = self.var_para_pnode(d).is_some();
                assert!(
                    var_para || !self.interp_parameter_bond(d),
                    "the DCM2_interp_parameter_row (0x6e0180) of d_node_row (0xab1720) comes with task N.3 (part p)"
                );
                let kind = if node.equal.is_some() {
                    ParameterRowKind::Equal
                } else if var_para {
                    ParameterRowKind::Var
                } else if s.foa {
                    return None;
                } else {
                    ParameterRowKind::Fixed
                };
                state.parameter = Some((d, kind));
                Some(1)
            }
            // Case 0x19 with no t node (slot 222 gives null) and the row list: a `DCM2_curve_length_row(first, d,
            // list)` (0x6dff80) with one row. Refer to `numeric/curve_length_row.rs`.
            25 => {
                state.curve_length = Some(d);
                Some(1)
            }
            42 | 49..=59 | 65 | 71..=77 | 80 => {
                panic!("d_node_row (0xab1720) of the type {} is not in the slice", node.kind.0)
            }
            _ => Some(rows),
        }
    }

    /// `DCM2_subdiagram::allocate_equivalence_bond(d, first)` (0xab0950) for the slice. O(1).
    ///
    /// 1. A set end (the type bits 0x4000380) makes a dimension row with `n_constraints` rows. The offset data (slot
    ///    96 of +120) of a plain g node gives false (the slot is `xor eax, eax`).
    /// 2. Two equal size nodes (slot 2128) whose components 0 have different columns make a
    ///    `DCM2_equal_size_identity_row` (vtable 0xdf65e0) with one row.
    /// 3. A record with no components gives no row.
    /// 4. If the components 0 of the two records have the same column, only two circles (the types 2 and 12, one of
    ///    them of the type 2) with the bit 1 of +296 can get a row: a `DCM2_equal_radius_row` (decompiled LABEL_45),
    ///    if a radius component (2) is free. Two records of 3 components with one radius column give no row.
    /// 5. Else the row is a dimension row with k rows: k is the first component c below `n_constraints` that the two
    ///    records have with the same column, or `n_constraints` (decompiled lines 162 to 182).
    ///
    /// # Panics
    ///
    /// For the `DCM2_equal_size_identity_row` and the `DCM2_equal_radius_row`.
    fn allocate_equivalence_bond(&self, s: &Subdiagram, d: Id<DNode>) -> Option<usize> {
        let [g1, g2] = self.d_ends(d);
        let [r1, r2] = [g1, g2].map(|g| s.record(self.use_numericg(s, g)));
        let n = usize::try_from(self.d_nodes[d].rows).unwrap_or(0);
        if (self.geometry(r1.node).type_bit | self.geometry(r2.node).type_bit) & SET_TYPE_BITS != 0 {
            return Some(n);
        }
        assert!(
            !(self.g_nodes[r1.node].equal_size.is_some()
                && self.g_nodes[r2.node].equal_size.is_some()
                && r1.columns.first() != r2.columns.first()),
            "the DCM2_equal_size_identity_row of allocate_equivalence_bond (0xab0950) is not in the slice"
        );
        let (Some(&c1), Some(&c2)) = (r1.columns.first(), r2.columns.first()) else {
            return None;
        };
        if c1 != c2 {
            let k = (0..n)
                .find(|&c| c < r1.columns.len() && c < r2.columns.len() && r1.columns[c] == r2.columns[c])
                .unwrap_or(n);
            return Some(k);
        }
        let (t1, t2) = (self.geometry(r1.node).kind.0, self.geometry(r2.node).kind.0);
        if !matches!(t1, 2 | 12) || !matches!(t2, 2 | 12) {
            return None;
        }
        if self.d_nodes[d].flags & 1 == 0 || (t1 != 2 && t2 != 2) {
            return None;
        }
        let fixed = |r: &NumericG| super::scaling::fixed_type(r, 2) != 0;
        let three = |r: &NumericG| r.columns.len() == 3;
        let equal_radius_row = if three(r1) && three(r2) {
            r1.columns[2] != r2.columns[2] && (!fixed(r1) || !fixed(r2))
        } else {
            (three(r1) && !fixed(r1)) || (three(r2) && !fixed(r2))
        };
        assert!(
            !equal_radius_row,
            "the DCM2_equal_radius_row of allocate_equivalence_bond (0xab0950) is not in the slice"
        );
        None
    }

    /// `DCM2_subdiagram::d_node_compute_row(d, first, flag, flag)` (0xac5630): the number of rows of the row of `d`,
    /// or `None` for no row. O(b²) in the bonds of the ends (the singular tangent test).
    ///
    /// The switch on the type (+236) of the d node:
    ///
    /// - 0, a distance: the bit 4 of +296 makes a `DCM2_offset_row`. Else [`Self::check_zero_pp_dist_row`], then
    ///   LABEL_10.
    /// - 2, a concentric: [`Self::allocate_equivalence_bond`], unless an end is a conic (`confocal_not_concentric`,
    ///   0x408500). Then LABEL_10.
    /// - 4 and 5, a PARALLEL and a PERPENDICULAR: a row only if [`Self::compute_angle_constraint_row`] gives `true`.
    ///   Then `d_node_row` (LABEL_28).
    /// - 6, a coincident: the bit values 1 and 4 of +296 make an equivalence bond. Else a point end goes to
    ///   `check_singular_tangent_row` with the bond of the point. Then LABEL_10.
    /// - 7, a tangent: two set records with two alias parametric ends make a set tangent row. Else
    ///   `angular_tangent_required` (0xaaad80) makes a `DCM2_angular_tangent_row`. Else
    ///   `check_singular_tangent_row` and `check_scalable_set_tangent_row` (0x97b860) with the first bond (+120). Then
    ///   LABEL_10.
    /// - 12, an equal radius: two circle records whose `offset_1_component` (0xab44d0) is the same component c give no
    ///   row if the two components c are fixed, or if they have the same column. Then LABEL_10.
    /// - 40, 41, and 71 go to `d_node_row`. 44 and 45 (the equal major and minor radii) of two ellipse records give no
    ///   row. 60 and 81 give no row. The other types go to LABEL_10.
    ///
    /// LABEL_10: a d node with the effective type DISTANCE (slot 155 is 0), without the bit 4 of +296, and with an
    /// alias parametric end gets `special_parametric_row` (0x458080) or a `DCM2_parametric_row`. Else `d_node_row`.
    ///
    /// LABEL_13 moves a row with `occ_row` (slot 59) to the occurrence rows (+312). `DCM2_dimension_row::occ_row`
    /// (0x6d2ed0) is true only if the largest status of the v record is 0, and the base slot (0x6cf240) gives false.
    /// `make_rows` makes rows only for `required` records (the largest status is 2 or 3), thus no row moves.
    ///
    /// # Panics
    ///
    /// For the rows of other classes: the offset row of a distance, the set tangent row, the angular tangent row, the
    /// scalable set tangent row, the normal row (18), the types 49 to 59 on an interpolation dependent spline, and the
    /// types 73 to 80 with their tests. Also for the panics of the steps.
    fn d_node_compute_row(&self, s: &Subdiagram, d: Id<DNode>, state: &mut SingularRowState) -> Option<usize> {
        let node = &self.d_nodes[d];
        let [g1, g2] = self.d_ends(d);
        let [r1, r2] = [g1, g2].map(|g| s.record(self.use_numericg(s, g)));
        let (t1, t2) = (self.geometry(r1.node).kind.0, self.geometry(r2.node).kind.0);
        match node.kind.0 {
            0 => {
                assert!(
                    node.flags & 4 == 0,
                    "the DCM2_offset_row of a DISTANCE with the bit value 4 of +296 (d_node_compute_row, 0xac5630) is \
                     not in the slice"
                );
                if let Some(k) = self.check_zero_pp_dist_row(s, d) {
                    return Some(k);
                }
            }
            2 => {
                let conic = |g: Id<GNode>| self.geometry(g).kind.0 == 6;
                if !(conic(g1) || conic(g2)) {
                    return self.allocate_equivalence_bond(s, d);
                }
            }
            4 | 5 => {
                return if self.compute_angle_constraint_row(s, d) {
                    self.d_node_row(s, d, state)
                } else {
                    None
                };
            }
            6 => {
                if node.flags & 5 != 0 {
                    return self.allocate_equivalence_bond(s, d);
                }
                let first = node.bonds[0];
                let h = if self.geometry(g1).kind == GeometryKind::POINT {
                    Some(first)
                } else if self.geometry(g2).kind == GeometryKind::POINT {
                    self.bonds[first].pair
                } else {
                    None
                };
                if let Some(h) = h
                    && self.singular_tangent_check(s, h, state)
                {
                    return Some(1);
                }
            }
            7 => {
                self.assert_no_set_tangent_row(s, d, "d_node_compute_row (0xac5630)");
                assert!(
                    !self.angular_tangent_required(d),
                    "the DCM2_angular_tangent_row of d_node_compute_row (0xac5630) is not in the slice"
                );
                if self.check_singular_tangent_row(s, d, state) {
                    return Some(1);
                }
                self.check_scalable_set_tangent_row(s, self.d_nodes[d].bonds[0]);
            }
            12 => {
                let circle = |t: i32| matches!(t, 2 | 12);
                if circle(t1) && circle(t2) {
                    let c = self.subdiagram_offset_1_component(r1.node);
                    if let Ok(k) = usize::try_from(c)
                        && c == self.subdiagram_offset_1_component(r2.node)
                    {
                        let fixed = |r: &NumericG| super::scaling::fixed_type(r, k) != 0;
                        if (fixed(r1) && fixed(r2)) || r1.columns.get(k) == r2.columns.get(k) {
                            return None;
                        }
                    }
                }
            }
            18 => panic!("the DCM2_normal_row of d_node_compute_row (0xac5630) is not in the slice"),
            40 | 41 | 71 => return self.d_node_row(s, d, state),
            44 | 45 if t1 == 3 && t2 == 3 => return None,
            // Slot 52 of the node data of g1 (`an_interp_dependent_spline`), then LABEL_10.
            49..=54 | 56..=59 => assert!(
                !self.interp_dependent(g1),
                "the slots 254 and 255 (the ic node) of the type {} on an interpolation dependent spline in \
                 d_node_compute_row (0xac5630) are not in the slice",
                node.kind.0
            ),
            60 | 81 => return None,
            73..=77 | 80 => panic!(
                "the ted star test of the type {} in d_node_compute_row (0xac5630) is not in the slice",
                node.kind.0
            ),
            _ => {}
        }
        // LABEL_10.
        let parametric = effective_type(node.kind) == ConstraintKind::DISTANCE
            && node.flags & 4 == 0
            && (self.an_alias_parametric(g1) || self.an_alias_parametric(g2));
        if parametric {
            return Some(self.parametric_or_special_row(s, d, state));
        }
        self.d_node_row(s, d, state)
    }

    /// `DCM2_subdiagram::angular_tangent_required(d)` (0xaaad80): `true` if the two ends of the tangent are
    /// regenerated parametrics (`a_regenerated_parametric(false)`) whose coincident points at a parameter have one
    /// identity class (+144, more than 0). O(1).
    ///
    /// `coincident_point_at_parameter` (0xaa3d00) starts with the t node of the bond (the h node +80) and gives null
    /// for a null t node. Only `DCM2_h_node::make_t_node` (0xafd100) writes +80, and the port makes no t node. Thus
    /// the result is `false`.
    ///
    /// # Panics
    ///
    /// For two regenerated parametric ends in a partition with t nodes (`use_t_nodes`): the t nodes are not in the
    /// slice.
    fn angular_tangent_required(&self, d: Id<DNode>) -> bool {
        let [g1, g2] = self.d_ends(d);
        let regenerated = self.a_regenerated_parametric(g1, false) && self.a_regenerated_parametric(g2, false);
        assert!(
            !regenerated || !self.use_t_nodes(self.partition_of(g1)),
            "coincident_point_at_parameter with t nodes (angular_tangent_required, 0xaaad80) is not in the slice"
        );
        false
    }

    /// The tests of `DCM2_subdiagram::check_scalable_set_tangent_row(h, first)` (0x97b860) before the row: with
    /// "use best code" (manager globals +19) no row. The g node of `h` (or of its pair, if the g node of `h` is not a
    /// circle) must be a circle whose solve g node (`solve_gnode`) is a scalable set (the type 7), and the other end
    /// must be a line. O(1).
    ///
    /// # Panics
    ///
    /// If the tests pass: the walk of the coincident points and the `DCM2_scalable_set_tangent_row` are not in the
    /// slice.
    fn check_scalable_set_tangent_row(&self, s: &Subdiagram, h: Id<crate::system::nodes::Bond>) {
        if self.globals.use_best_code {
            return;
        }
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let pair = |h: Id<crate::system::nodes::Bond>| self.bonds[h].pair.expect("a bond of a d node has a pair");
        let h = if circle(self.bonds[h].g_node) { h } else { pair(h) };
        let g = self.bonds[h].g_node;
        if !circle(g) {
            return;
        }
        // `solve_gnode` (0xab05b0) gives the record of the set of `g` (`my_set`) if the field +64 of the record of `g`
        // is 0. The port tests the two records.
        let scalable = |x: Id<GNode>| self.geometry(x).kind.0 == 7;
        if !scalable(s.record(self.use_numericg(s, g)).node) && !self.my_set(g).is_some_and(scalable) {
            return;
        }
        assert!(
            self.geometry(self.bonds[pair(h)].g_node).kind != GeometryKind::LINE,
            "check_scalable_set_tangent_row (0x97b860) of a scalable set and a line is not in the slice"
        );
    }

    /// `DCM2_subdiagram::offset_1_component(g)` (0xab44d0): 2 for the types 2 and 17, 3 for the types 3 and 7 to 9, 0
    /// for the type 16, 5 for the type 19, and −1 for the other types. The type 12 gives 2 only with "use best code"
    /// (manager globals +19). O(1).
    ///
    /// # Panics
    ///
    /// For the types 18, 20, and 21, which ask the offset base of the node and `g_has_active_dependees`.
    fn subdiagram_offset_1_component(&self, g: Id<GNode>) -> i32 {
        match self.geometry(g).kind.0 {
            2 | 17 => 2,
            3 | 7..=9 => 3,
            12 if self.globals.use_best_code => 2,
            16 => 0,
            19 => 5,
            18 | 20 | 21 => panic!(
                "offset_1_component (0xab44d0) of the type {} (the offset base) is not in the slice",
                self.geometry(g).kind.0
            ),
            _ => -1,
        }
    }

    /// `DCM2_subdiagram::make_angle_constraint_row(d, false)` (0xab38b0) for two points or lines: `true` if the d node
    /// needs a row. O(1).
    ///
    /// A record with no angle component gives `true`. Two angle components with the same column give `false` (the
    /// test `if (!a2) return 0` before LABEL_6). Two different columns give `true` if one has the fixed type 0
    /// (LABEL_21), else `false`. A point and a line are not anisotropically scalable sets (slot 936).
    fn compute_angle_constraint_row(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let [first, second] = self.d_ends(d);
        let (x, y) = (
            s.record(self.use_numericg(s, first)),
            s.record(self.use_numericg(s, second)),
        );
        let (a, b) = (
            self.subdiagram_angle_component(s, x.node),
            self.subdiagram_angle_component(s, y.node),
        );
        let (Ok(a), Ok(b)) = (usize::try_from(a), usize::try_from(b)) else {
            return true;
        };
        x.columns[a] != y.columns[b] && (x.fixed[a] == 0 || y.fixed[b] == 0)
    }

    /// `DCM2_subdiagram::d_node_overdef_row(d, first, flag, flag)` (0xac5090) for the slice: the number of rows of
    /// the row of `d` (`d_node_row`), or `None` for no row. O(1).
    ///
    /// A distance without the bit 4 of +296 goes to [`Self::check_zero_pp_dist_row`], then to `d_node_row` (the
    /// diagonal row of `d_node_diag_row`, 0xac4b50, has the same steps for a distance). So do an angle, a concentric,
    /// a parallel, a perpendicular, and the other types (LABEL_17), except the types 40, 41, and 71, which go directly to
    /// `d_node_row`. A coincident with a point end goes to
    /// [`Self::singular_tangent_check`] with the bond of the point (the first bond if the first end is a point).
    /// `d_node_diag_row` (0xac4b50, decompiled lines 63 to 98) has the same steps. A tangent with two set records and
    /// two alias parametric ends makes a set tangent row. Else LABEL_28: [`Self::check_singular_tangent_row`], then
    /// LABEL_17: a parametric row for an alias parametric end without the bit 4 of +296
    /// ([`Self::parametric_or_special_row`]), else `d_node_row`.
    ///
    /// # Panics
    ///
    /// For the bits 1 and 4 of +296, for the set tangent row, for the panics of [`Self::check_zero_pp_dist_row`] and
    /// `d_node_row`, and for a d node with one record at its two ends.
    fn d_node_overdef_row(&self, s: &Subdiagram, d: Id<DNode>, state: &mut SingularRowState) -> Option<usize> {
        let node = &self.d_nodes[d];
        let [g1, g2] = self.d_ends(d);
        // One record at the two ends asks slot 82 of the d node: the base function of a curve length d node (0x3fe240)
        // gives 0, thus its path continues.
        assert!(
            g1 != g2 || node.kind == ConstraintKind::CURVE_LENGTH,
            "a d node with one record at its two ends (d_node_overdef_row, 0xac5090) is not in the slice"
        );
        let kind = node.kind;
        let parametric = effective_type(kind) == ConstraintKind::DISTANCE
            && node.flags & 4 == 0
            && (self.an_alias_parametric(g1) || self.an_alias_parametric(g2));
        if kind.0 == 7 {
            // The set test, then LABEL_28. This function has no angular tangent test.
            self.assert_no_set_tangent_row(s, d, "d_node_overdef_row (0xac5090)");
            if self.check_singular_tangent_row(s, d, state) {
                return Some(1);
            }
            // LABEL_17 and LABEL_18: the effective type of a TANGENT is DISTANCE.
            if parametric {
                return Some(self.parametric_or_special_row(s, d, state));
            }
            return self.d_node_row(s, d, state);
        }
        // The types 40, 41, and 71 go to `d_node_row` with no test (decompiled lines 54 thru 64). The other types go
        // to LABEL_17.
        if matches!(kind.0, 40 | 41 | 71) {
            return self.d_node_row(s, d, state);
        }
        // The bit value 4 of +296 makes a `DCM2_offset_row` for a DISTANCE. For a COINCIDENT, the bit values 1 (an
        // identity) and 4 go to `d_node_row` with no singular tangent test (decompiled lines 154 thru 181), except
        // two ends with slot 266 (two equal sizes) whose components 0 have different columns: they make a
        // `DCM2_equal_size_identity_row`. The other types do not read the bits.
        assert!(
            !(kind == ConstraintKind::DISTANCE && node.flags & 4 != 0),
            "the DCM2_offset_row of a DISTANCE with the bit value 4 of +296 (d_node_overdef_row, 0xac5090) is not in \
             the slice"
        );
        assert!(
            !(kind == ConstraintKind::COINCIDENT
                && node.flags & 5 != 0
                && self.g_nodes[g1].equal_size.is_some()
                && self.g_nodes[g2].equal_size.is_some()),
            "the DCM2_equal_size_identity_row of a COINCIDENT of two equal sizes (d_node_overdef_row, 0xac5090) is not \
             in the slice"
        );
        if kind == ConstraintKind::DISTANCE
            && let Some(k) = self.check_zero_pp_dist_row(s, d)
        {
            return Some(k);
        }
        if kind == ConstraintKind::COINCIDENT && node.flags & 5 == 0 {
            let first = node.bonds[0];
            let h = if self.geometry(g1).kind == GeometryKind::POINT {
                Some(first)
            } else if self.geometry(g2).kind == GeometryKind::POINT {
                self.bonds[first].pair
            } else {
                None
            };
            if let Some(h) = h
                && self.singular_tangent_check(s, h, state)
            {
                return Some(1);
            }
        }
        // LABEL_18: a d node with the effective type DISTANCE (slot 155 is 0), without the bit 4 of +296, and with an
        // alias parametric end (an ellipse) gets `special_parametric_row` (0x458080) or a `DCM2_parametric_row`. The
        // other types (a CONCENTRIC of an ellipse) go to LABEL_20, `d_node_row`. Measured with `gdb` in the CAD model
        // of seed 12361: the COINCIDENT of a point and an ellipse goes from `d_node_diag_row` (0xac4b50) to
        // `special_parametric_row`, which gives 0 after `possible_cp_parametric_row` (0xabe3c0), and then to the
        // constructor of `DCM2_parametric_row` (0x6e02d0).
        if parametric {
            return Some(self.parametric_or_special_row(s, d, state));
        }
        self.d_node_row(s, d, state)
    }

    /// LABEL_18 of `d_node_overdef_row` (0xac5090) for a d node with an alias parametric end: the row of
    /// [`Self::special_parametric_row`], else a new `DCM2_parametric_row` of `d`, which `state` keeps for
    /// `make_rows`. The count of the rows (+64) comes from the constructor ([`Self::make_parametric_row`]), thus the
    /// result is 0 and `make_rows` reads the count of the row. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::special_parametric_row`].
    fn parametric_or_special_row(&self, s: &Subdiagram, d: Id<DNode>, state: &mut SingularRowState) -> usize {
        assert!(
            !self.special_parametric_row(s, d),
            "the rows of special_parametric_row (0x458080) come with task N.3"
        );
        state.parametric = Some(d);
        0
    }

    /// The two calls of `DCM2_dimension_row::regenerate_if_necessary` (0x6df180) in the constructor of a
    /// `DCM2_dimension_row` (0x6df420) of `d` and of each row class with that base: the g node of the first bond
    /// (+120), then the g node of its pair. `regenerated` is the stack of the
    /// `DCM2_dimension_row_parametric_sentinel` (0x6dc3e0) of `process_for_resolve` and `process_for_compute`, which
    /// the global data (+304) holds during the call. O(1), plus the regenerations.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::regenerate_if_necessary`].
    fn regenerate_row_ends(&mut self, s: &Subdiagram, d: Id<DNode>, regenerated: &mut Vec<Id<GNode>>) {
        for g in self.d_ends(d) {
            self.regenerate_if_necessary(s, g, regenerated);
        }
    }

    /// `DCM2_dimension_row::regenerate_if_necessary(g)` (0x6df180). O(n) in the regenerated nodes, plus the
    /// regenerations.
    ///
    /// The function acts only for a member (`contains(g, false, true)`) that is a regenerated parametric
    /// (`a_regenerated_parametric(g, false)`) with active dependees, and that is not on the stack `regenerated`.
    /// Then `safe_regenerate(g, true, flag, stack)` ([`Self::safe_regenerate`]) with a new `DCM2_auto_reset_flag` and
    /// a local stack. `safe_regenerate` pushes each node that gets the flag, thus the local stack holds the flagged
    /// nodes. Each of them, from the top of the local stack, goes onto the stack of its global data, which is
    /// `regenerated` in the port.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::safe_regenerate`].
    pub fn regenerate_if_necessary(&mut self, s: &Subdiagram, g: Id<GNode>, regenerated: &mut Vec<Id<GNode>>) {
        if !self.contains_member(s, g)
            || !self.a_regenerated_parametric(g, false)
            || !self.active_dependees(g)
            || regenerated.contains(&g)
        {
            return;
        }
        let mut flagged = Vec::new();
        let _ = self.safe_regenerate(s, g, true, &mut flagged);
        regenerated.extend(flagged.into_iter().rev());
    }

    /// `DCM2_d_node::system(false)` (slot 129, 0x3fe2b0): `true` if the list of the d node (+8) is not the dimension
    /// list (+104) and not the dormant dimension list (+112) of its partition. The port has no dormant dimension
    /// list. Thus a d node of the system dimension list (+144) is a system d node. O(1).
    pub(crate) fn d_system(&self, d: Id<DNode>) -> bool {
        let p = self.partition_of_d(d);
        self.d_nodes[d].links.list_field() != Some(self.partitions[p].dimensions)
    }

    /// `DCM2_subdiagram::check_zero_pp_dist_row(first, d, list)` (0xac48f0): a `DCM2_zero_pp_dist_row` for a zero
    /// distance between two points that two coincidents join to two circles of one identity class. `None` for no
    /// row. O(b1 · b2) in the bonds of the two ends.
    ///
    /// 1. A system d node ([`Self::d_system`]), an end that is not a point, or a value with `|v|` more than the
    ///    linear accuracy (g2 globals +88, `ja`) gives no row.
    /// 2. The v records of the subdiagram get a new flag.
    /// 3. For each bond of the first end, from the head: the other end is a circle (the types 2 and 12), and the d
    ///    node is a COINCIDENT with the flag. Then, for each bond of the second end: the other end has the identity
    ///    class (+144) of that circle (more than 0), and the d node is a COINCIDENT with the flag. The first such pair
    ///    makes the row.
    ///
    /// # Panics
    ///
    /// If the pair occurs: the `DCM2_zero_pp_dist_row` (0xac4ab8) is not in the slice.
    fn check_zero_pp_dist_row(&self, s: &Subdiagram, d: Id<DNode>) -> Option<usize> {
        if self.d_system(d) {
            return None;
        }
        let [g1, g2] = self.d_ends(d);
        if self.geometry(g1).kind != GeometryKind::POINT || self.geometry(g2).kind != GeometryKind::POINT {
            return None;
        }
        if self.d_nodes[d].data.value().abs() > self.globals.linear_accuracy {
            return None;
        }
        let flagged = |x: Id<DNode>| s.v.iter().any(|r| r.node == VNode::D(x));
        let coincident = |h: Id<crate::system::nodes::Bond>| {
            let x = self.bonds[h].d_node;
            self.d_nodes[x].kind == ConstraintKind::COINCIDENT && flagged(x)
        };
        let other = |h| self.bonds[self.bonds[h].pair.expect("a bond of a d node has a pair")].g_node;
        for h1 in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g1].bonds) {
            let circle = other(h1);
            if !matches!(self.geometry(circle).kind.0, 2 | 12) || !coincident(h1) {
                continue;
            }
            let class = self.g_nodes[circle].identity_class;
            let pair = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g2].bonds)
                .into_iter()
                .any(|h2| class > 0 && self.g_nodes[other(h2)].identity_class == class && coincident(h2));
            assert!(
                !pair,
                "DCM2_zero_pp_dist_row (check_zero_pp_dist_row, 0xac48f0) is not in the slice"
            );
        }
        None
    }

    /// Stop at a row of a class other than a `DCM2_dimension_row`, a `DCM2_pp_on_l_row`, or a `DCM2_radius_row` for a
    /// record whose list (`DCM2_subdiagram::list`, 0xaaa6c0) is the list +320 or no list. O(1).
    ///
    /// With no list, `d_node_row` (0xab1720) makes no row for most classes, but the parametric row (0x6e02d0) has a
    /// row in no list that `process_for_resolve` (0xac7e40) adds to m. A singular tangent row, a symmetry row, or a
    /// parameter row of a value dimension with a simple inequality variable is not in the slice.
    ///
    /// # Panics
    ///
    /// If `state` holds such a row.
    fn stop_at_special_row_out_of_main_list(&self, state: &SingularRowState, list: Option<RowList>) {
        let class = if state.made.is_some() {
            Some("singular tangent row")
        } else if state.symmetry.is_some() {
            Some("symmetry row")
        } else if state.midstar.is_some() {
            Some("midstar row")
        } else if state.equal_derivative.is_some() {
            Some("equal derivative row")
        } else if state.parameter.is_some() {
            Some("parameter row")
        } else if state.curve_length.is_some() {
            Some("curve length row")
        } else if state.dependence.is_some() {
            Some("dependence row")
        } else if state.parametric.is_some() {
            Some("parametric row")
        } else {
            None
        };
        if let Some(class) = class {
            let list = match list {
                Some(RowList::Variable) => "the list +320",
                _ => "no list",
            };
            panic!(
                "the {class} of a simple inequality variable with {list} (DCM2_subdiagram::list, 0xaaa6c0) is not in \
                 the slice"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// `limit_dofs` (0xab3e10) of a circle with no radial constraint and one COINCIDENT gives its radius the fixed type
    /// 2 (LABEL_57). With an EQUAL_RADIUS (a radial constraint), the circle is not an alias parametric: `false`.
    #[test]
    fn limit_dofs_fixes_the_radius_of_a_circle_with_no_radial_constraint() {
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(3, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), c, p).expect("a coincident");
        s.fix(p);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let record = || {
            let mut r = NumericG::new(c);
            r.columns = vec![0, 1, 2];
            r.fixed = vec![0; 3];
            r
        };
        let mut sub = Subdiagram::new(c, true);
        sub.g = vec![record()];
        assert_eq!((s.n_radial_constraints(c), s.n_constraints(c, true)), (0, 1));
        assert!(s.limit_dofs(&mut sub));
        assert_eq!(sub.g[0].fixed, [0, 0, 2]);
        s.d_nodes[d].kind = crate::model::kinds::ConstraintKind::EQUAL_RADIUS;
        sub.g = vec![record()];
        assert_eq!(s.n_radial_constraints(c), 1);
        assert!(!s.limit_dofs(&mut sub));
        assert_eq!(sub.g[0].fixed, [0, 0, 0]);
    }

    /// An ellipse record gets the angle scale (1/π)·max(L, a, b), the parameter scale S/(2π) of the period 2π, the
    /// curvature scale 1.0, and the reference (0, 0).
    #[test]
    fn init_numeric_g_gives_an_ellipse_its_angle_and_parameter_scales() {
        use crate::system::test_app::{Shape, TestApp};
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([2.0, 1.0], [0.6, 0.8], 3.0, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let e = s.add_g(dcm_types::AppPtr::from_addr(1)).expect("an ellipse");
        let mut r = NumericG::new(e);
        let scales = RecordScales {
            centre: Vec2::new(1.0, 1.0),
            angle_scale: 0.5,
            curvature_scale: 0.16,
            curvature_derivative_scale: 0.64,
            size: 4.0,
            scale: 4.0,
        };
        s.init_numeric_g(&mut r, 5, 0, scales, &[]);
        assert_eq!((r.index, r.columns.len(), r.reference), (1, 5, Vec2::ZERO));
        assert_eq!(r.angle_scale.to_bits(), (std::f64::consts::FRAC_1_PI * 3.0).to_bits());
        assert_eq!(r.parameter_scale.to_bits(), (4.0 / std::f64::consts::TAU).to_bits());
        assert_eq!(r.curvature_scale, 1.0);
    }

    /// The records of the linear pattern and of its star get the reference and the angle scale of the measured
    /// `process_for_resolve` of `p4_linear_pattern_numeric`: the centre of the box (1.625, 0.25) and S/(2π) for the
    /// pattern (as a line), and (0, 0) and 1.0 for the star (the default of the switch of 0xab7f00).
    #[test]
    fn init_numeric_g_gives_a_linear_pattern_the_centre_and_the_angle_scale() {
        let (mut s, g, d, _) = crate::numeric::pattern_rows::tests::linear_pattern();
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        let centre = Vec2::new(1.625, 0.25);
        let scale = f64::from_bits(0x3fe0_8d57_5933_f2ea);
        let mut pattern = NumericG::new(g[3]);
        let scales = RecordScales {
            centre,
            angle_scale: scale,
            curvature_scale: 0.01,
            curvature_derivative_scale: 0.01,
            size: 1.0,
            scale: 1.0,
        };
        s.init_numeric_g(&mut pattern, 2, 0, scales, &[]);
        assert_eq!(
            (pattern.index, pattern.reference, pattern.angle_scale.to_bits()),
            (1, centre, scale.to_bits())
        );
        assert_eq!(angle_component(s.geometry(g[3]).kind), 1);
        let mut record = NumericG::new(star);
        s.init_numeric_g(&mut record, 0, 1, scales, &[]);
        assert_eq!(
            (record.index, record.reference, record.angle_scale, record.columns.len()),
            (2, Vec2::new(0.0, 0.0), 1.0, 0)
        );
    }

    /// The fixed horizontal line 1, the fixed vertical line 2, and the free point 3 with a distance to each line.
    /// The subdiagram of the point 3 has the two lines as fixed neighbours, and its sizes and its order are ready.
    fn two_fixed_perpendicular_lines() -> (System<crate::system::test_app::TestApp>, Subdiagram, [Id<GNode>; 3]) {
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([0.0, 0.0], [0.0, 1.0])),
            (3, Shape::Point([1.0, 2.0])),
        ]);
        let dims = [(10, 3, 1), (11, 3, 2)];
        app.dimensions
            .extend(dims.iter().map(|&(a, _, _)| (a, (DType::Distance, 1.5))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for (a, g1, g2) in dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.fix(g[0]);
        s.fix(g[1]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let mut sub = Subdiagram::new(g[2], false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.re_order_nodes(&mut sub);
        (s, sub, [g[0], g[1], g[2]])
    }

    /// `remove_fixed_equivalence_with` (0xabf460) of two fixed perpendicular lines gives the angle component of the
    /// second fixed line the owner of the first line. Then the fixed loop of `process_for_resolve` gives that
    /// component the negative column of the owner (`find_dof`), and the other components get new columns.
    #[test]
    fn the_fixed_loop_gives_the_transferred_angle_the_column_of_its_owner() {
        let (mut s, mut sub, [l1, l2, _]) = two_fixed_perpendicular_lines();
        assert_eq!(sub.fixed.len(), 2);
        // With no perpendicular classes, each fixed line keeps its components.
        let (mut plain, mut copy, _) = two_fixed_perpendicular_lines();
        assert!(plain.process_for_resolve(&mut copy, false));
        let mut columns: Vec<i32> = copy.fixed.iter().flat_map(|r| r.columns.clone()).collect();
        columns.sort_unstable();
        assert_eq!(columns, [-4, -3, -2, -1]);
        // `prune` gives the two lines the parallel classes 3 and −3.
        s.g_nodes[l1].classes[0] = 3;
        s.g_nodes[l2].classes[0] = -3;
        assert!(s.process_for_resolve(&mut sub, false));
        let angle = usize::try_from(angle_component(GeometryKind::LINE)).expect("a line has an angle component");
        let (first, second) = (&sub.fixed[0], &sub.fixed[1]);
        assert!(first.owned.iter().all(|&o| o));
        assert!(!second.owned[angle]);
        assert_eq!(second.owners[angle], first.index);
        assert_eq!(second.columns[angle], first.columns[angle]);
        assert!(first.columns[angle] < 0);
        let mut columns: Vec<i32> = sub.fixed.iter().flat_map(|r| r.columns.clone()).collect();
        columns.sort_unstable();
        columns.dedup();
        assert_eq!(columns, [-3, -2, -1]);
    }

    /// The v loop of `init_numerics` accepts the r records 11 and 14. Each circle member gets three components, the
    /// curvature scale 1.0, and the angle scale 1.0 of the constructor.
    #[test]
    fn init_numerics_accepts_the_r_records_and_the_circles() {
        let (s, [l1, c2, c3, p4], _, _) = crate::numeric::subdiagram::tests::tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert_eq!(sub.v.iter().filter(|r| matches!(r.node, VNode::R(_))).count(), 2);
        s.init_numerics(&mut sub);
        let members: Vec<_> = sub
            .g
            .iter()
            .map(|r| (r.node, r.index, r.columns.clone(), [r.angle_scale, r.curvature_scale]))
            .collect();
        assert_eq!(members, [(c3, 1, vec![1; 3], [1.0; 2]), (c2, 2, vec![2; 3], [1.0; 2])]);
        let fixed: Vec<(Id<GNode>, i32)> = sub.fixed.iter().map(|r| (r.node, r.index)).collect();
        assert_eq!(fixed, [(l1, -1), (p4, -2)]);
    }

    /// The fixed line 1 and the fixed point 4 are not coincident, thus the scaling freedom is fixed without a test of
    /// the tangents. `remove_children` skips the r records 11 and 14, which are on two different circles.
    #[test]
    fn a_point_off_a_fixed_line_fixes_the_scaling_freedom() {
        let (mut s, [_, c2, c3, p4], _, [_, r14]) = crate::numeric::subdiagram::tests::tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.init_numerics(&mut sub);
        s.process_children(&mut sub);
        assert!(s.old_fix_scaling_freedom(&mut sub));
        s.r_nodes[r14].g_node = c2;
        // Two plain r nodes on one circle: slot 82 (`renormalised`) of a plain r node is false, thus no duplicate.
        let duplicate = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.process_children(&mut sub)));
        assert!(duplicate.is_ok());
        s.r_nodes[r14].g_node = c3;
        // The point 4 on the line 1 goes to the v records. The record of the radius r node 11 is not scale invariant
        // (`r_node_scaling_record`), thus the scaling freedom is fixed.
        s.geometry_mut(p4).cached = Some(GeometryValue::Point {
            position: Vec2 { x: 2.0, y: 0.0 },
        });
        assert!(s.old_fix_scaling_freedom(&mut sub));
    }

    /// A plain g node gets the curvature scale 1.0, also after a different value.
    #[test]
    fn the_curvature_scale_of_a_plain_circle_is_1() {
        let (_, [_, c2, ..], _, _) = crate::numeric::subdiagram::tests::tangent_circles();
        let mut r = NumericG::new(c2);
        r.curvature_scale = 7.0;
        set_curvature_scale(&mut r);
        assert_eq!(r.curvature_scale, 1.0);
    }

    #[test]
    fn a_record_is_required_if_its_largest_status_is_2_or_3() {
        let (_, _, d) = free_angle_lines();
        let mut v = NumericV::new(VNode::D(d[0]));
        assert!(required(&v));
        v.statuses = vec![1, 0];
        assert!(!required(&v));
        v.statuses = vec![0, 2];
        assert!(required(&v));
        v.statuses = vec![4];
        assert!(!required(&v));
    }

    #[test]
    fn a_row_numbers_only_the_rows_with_the_status_2_or_3() {
        let (_, _, d) = free_angle_lines();
        let mut v = NumericV::new(VNode::D(d[0]));
        v.statuses = vec![3, 1, 2];
        let row = MatrixRow::of_record(5, &v, 7);
        assert_eq!(row.numbers, [7, -1, 8]);
        assert_eq!(row.n_active_rows(), 2);
    }

    /// Three fixed neighbours or more fix the scaling freedom at once (the count +80 is not 0, 1, or 2).
    #[test]
    fn three_fixed_neighbours_fix_the_scaling_freedom() {
        let (s, [l1, l2, p3, p4], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.fixed = [p4, p3, l1].map(crate::numeric::subdiagram::NumericG::new).to_vec();
        assert!(s.old_fix_scaling_freedom(&mut sub));
    }

    /// The model of [`free_angle_lines`] and the subdiagram of the line 2.
    type Prepared = (
        System<crate::system::test_app::TestApp>,
        Subdiagram,
        [Id<GNode>; 4],
        Vec<Id<DNode>>,
    );

    /// The subdiagram of the line 2 after the steps of `resolvable` before `process_for_resolve`.
    fn prepared() -> Prepared {
        let (s, g, d) = free_angle_lines();
        let mut sub = Subdiagram::new(g[1], false);
        sub.diagnostic = true;
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.re_order_nodes(&mut sub);
        (s, sub, g, d)
    }

    /// The members get the unknowns 0 to 3, the fixed neighbours the columns −1 to −4, and the four d nodes the rows
    /// 0 to 3 (`tests/subdiagram_steps.rs` of `dcm-oracle` compares them with the original).
    #[test]
    fn process_for_resolve_numbers_the_free_angle_lines() {
        let (mut s, mut sub, [l1, l2, p3, p4], _) = prepared();
        assert!(s.process_for_resolve(&mut sub, false));
        let columns = |records: &[NumericG]| -> Vec<(Id<GNode>, Vec<i32>, i32)> {
            records.iter().map(|r| (r.node, r.columns.clone(), r.index)).collect()
        };
        assert_eq!(columns(&sub.g), [(p3, vec![0, 1], 1), (l2, vec![2, 3], 2)]);
        assert_eq!(columns(&sub.fixed), [(p4, vec![-1, -2], -1), (l1, vec![-3, -4], -2)]);
        assert!(sub.fixed.iter().all(|r| r.fixed == [FIXED_NEIGHBOUR; 2]));
        let numbers: Vec<Vec<i32>> = sub.rows.iter().map(|r| r.numbers.clone()).collect();
        assert_eq!(numbers, [[0], [1], [2], [3]]);
        assert_eq!(
            (sub.n, sub.m, sub.m_156, sub.side, sub.fixed_components, sub.non_rigid),
            (4, 4, 4, 4, 4, 0)
        );
        assert_eq!(sub.g[1].angle_scale, sub.scales.scales[0]);
        assert_eq!(sub.g[0].angle_scale, 1.0);
        assert!(sub.flag_192);
    }

    /// The distance 12 between the point 3 and the line 1 is an application d node, and not a system d node. With
    /// the value 0 it gets no zero distance row, because one end is a line.
    #[test]
    fn check_zero_pp_dist_row_gives_no_row_for_a_line_end() {
        let (mut s, sub, _, d) = prepared();
        assert!(!s.d_system(d[2]));
        s.d_nodes[d[2]].data.value = 0.0;
        assert_eq!(s.check_zero_pp_dist_row(&sub, d[2]), None);
    }

    /// `make_angle_constraint_row(d, false)` of the compute rows: a row only for two different angle columns with a
    /// free one. The angle 10 joins the fixed line 1 and the line 2.
    #[test]
    fn the_compute_angle_row_needs_two_columns_and_a_free_one() {
        let (mut s, mut sub, [l1, l2, ..], d) = prepared();
        sub.diagnostic = false;
        let main = s.main;
        let (processed, _) = s.process_for_compute(main, &mut sub, false, false, false);
        assert!(processed);
        assert!(s.compute_angle_constraint_row(&sub, d[0]));
        let angle = usize::try_from(angle_component(GeometryKind::LINE)).expect("a line has an angle component");
        let fixed = sub
            .fixed
            .iter()
            .position(|r| r.node == l1)
            .expect("the record of line 1");
        let member = sub.g.iter().position(|r| r.node == l2).expect("the record of line 2");
        sub.g[member].fixed[angle] = 1;
        assert!(!s.compute_angle_constraint_row(&sub, d[0]));
        sub.g[member].fixed[angle] = 0;
        sub.g[member].columns[angle] = sub.fixed[fixed].columns[angle];
        assert!(!s.compute_angle_constraint_row(&sub, d[0]));
    }

    /// A minimum d node gets the row list +304 in the diagnostic mode, and the list +336 out of it.
    #[test]
    fn a_minimum_row_goes_to_the_list_336_out_of_the_diagnostic_mode() {
        let (mut s, mut sub, _, d) = prepared();
        let list = |s: &System<_>, sub: &Subdiagram, d| s.subdiagram_list(sub, ListOwner::V(VNode::D(d)));
        assert_eq!(list(&s, &sub, d[2]), Some(RowList::Main));
        s.minimum_d_nodes.insert(d[2]);
        assert!(sub.diagnostic);
        assert_eq!(list(&s, &sub, d[2]), Some(RowList::Main));
        sub.diagnostic = false;
        assert_eq!(list(&s, &sub, d[3]), Some(RowList::Main));
        assert_eq!(list(&s, &sub, d[2]), Some(RowList::Minimum));
    }

    /// Two fixed points are coincident if their distance is less than L. A point and a line are coincident if the
    /// point is on the line. The order of the two records does not change the result.
    #[test]
    fn the_coincidence_of_two_fixed_neighbours() {
        let (mut s, _, [l1, l2, p3, p4], _) = prepared();
        let record = NumericG::new;
        assert!(!s.fixed_pair_coincident(&record(p3), &record(p4)));
        assert!(s.fixed_pair_coincident(&record(p4), &record(l1)));
        assert!(s.fixed_pair_coincident(&record(l1), &record(p4)));
        assert!(!s.fixed_pair_coincident(&record(p4), &record(l2)));
        let linear = s.globals.resolutions.linear;
        s.geometry_mut(p3).cached = Some(GeometryValue::Point {
            position: Vec2::new(0.5 * linear, 0.0),
        });
        assert!(s.fixed_pair_coincident(&record(p3), &record(p4)));
        s.geometry_mut(p3).cached = Some(GeometryValue::Point {
            position: Vec2::new(linear, 0.0),
        });
        assert!(!s.fixed_pair_coincident(&record(p3), &record(p4)));
    }

    /// A distance fixes the scaling freedom. The fixed point is on the fixed line, thus the v records decide. With no
    /// v record that has constraints, v57 stays 1, and the result is 1 with no member loop.
    #[test]
    fn the_distances_fix_the_scaling_freedom() {
        let (mut s, mut sub, _, d) = prepared();
        s.init_numerics(&mut sub);
        assert!(s.fix_scaling_freedom(&mut sub));
        for &x in &d {
            s.d_nodes[x].rows = 0;
        }
        assert!(s.fix_scaling_freedom(&mut sub));
    }

    /// The point 3 has a distance, and the line 2 a coincident (the effective type 0). A point with only an angle is
    /// not constrained, and the rotation of a line always is.
    #[test]
    fn a_component_is_constrained_by_a_distance_or_a_coincident() {
        let (mut s, sub, [_, l2, p3, _], d) = prepared();
        assert!(s.component_constrained(&sub, p3, 0));
        assert!(s.component_constrained(&sub, l2, 0));
        for &x in &d {
            s.d_nodes[x].kind = ConstraintKind::ANGLE;
        }
        assert!(!s.component_constrained(&sub, p3, 1));
        assert!(!s.component_constrained(&sub, l2, 0));
        assert!(s.component_constrained(&sub, l2, 1));
        assert_eq!(s.n_freedoms(p3), 2);
    }

    /// A d node with its two ends on one record is a duplicate in `remove_children`, and `init_numerics` clears the
    /// mark.
    #[test]
    fn a_d_node_on_one_record_is_a_duplicate() {
        let (mut s, mut sub, [_, l2, ..], d) = prepared();
        s.init_numerics(&mut sub);
        s.process_children(&mut sub);
        // The coincident 11 (the point 3 and the line 2, with the bit 0 of +296) moves to the line 2 at its two ends.
        let [first, second] = s.d_nodes[d[1]].bonds;
        s.bonds[first].g_node = l2;
        s.bonds[second].g_node = l2;
        s.d_nodes[d[1]].flags |= 1;
        let k = sub
            .v
            .iter()
            .position(|r| r.node == VNode::D(d[1]))
            .expect("the coincident 11");
        assert!(k + 1 < sub.v.len(), "the outer loop stops before the last record");
        s.process_children(&mut sub);
        assert!(sub.v[k].duplicate);
        assert_eq!(sub.v[k].duplicate_of, -1);
        s.init_numerics(&mut sub);
        assert!(!sub.v[k].duplicate);
    }

    /// A distance with the value 0 goes to `check_zero_pp_dist_row`. The distance 12 has a line end, thus it gets no
    /// zero distance row, and `d_node_row` gives its one row.
    #[test]
    fn a_zero_distance_to_a_line_gets_the_dimension_row() {
        let (mut s, sub, _, d) = prepared();
        let mut state = SingularRowState::default();
        assert_eq!(s.d_node_overdef_row(&sub, d[2], &mut state), Some(1));
        s.d_nodes[d[2]].data.value = 0.0;
        assert_eq!(s.d_node_overdef_row(&sub, d[2], &mut state), Some(1));
        assert!(state.made.is_none());
    }

    use crate::numeric::subdiagram::tests::circle_2_alone;

    /// `set_nrows` adds rows with the status 3 and removes rows after k. A record with the largest status 3 and a
    /// status of 2 or less is `partially_occ`. The d node of a radius row stops the port.
    #[test]
    fn set_nrows_partially_occ_and_the_d_node_of_a_radius_row() {
        let (_, _, d) = free_angle_lines();
        let mut v = NumericV::new(VNode::D(d[0]));
        v.set_nrows(3);
        assert_eq!(v.statuses, [3, 3, 3]);
        assert!(!v.partially_occ());
        v.statuses[1] = 2;
        assert!(v.partially_occ());
        v.set_nrows(1);
        assert_eq!(v.statuses, [3]);
        v.set_nrows(0);
        assert_eq!(v.statuses, [3]);
        assert!(!v.partially_occ());
        let row = MatrixRow::of_record(0, &v, 0);
        assert_eq!(row.d_node("the test"), d[0]);
        let (_, _, _, [r11, _]) = crate::numeric::subdiagram::tests::tangent_circles();
        let radius = MatrixRow::of_record(0, &NumericV::new(VNode::R(r11)), 0);
        assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| radius.d_node("the test"))).is_err());
    }

    /// The records and the rows of the table in the module text. With `anti_coi` and +374 clear (the calls 1 and
    /// 2), the centre of the circle takes the columns of the point 4, and the concentric 15 has no row. With +374 set
    /// and `anti_coi` clear (the call 3), the concentric has two rows.
    #[test]
    fn process_for_resolve_of_the_circle_2_gives_the_measured_rows() {
        let (mut s, mut sub, _) = circle_2_alone();
        assert!(s.process_for_resolve(&mut sub, true));
        let circle = &sub.g[0];
        assert_eq!(
            (circle.columns.clone(), circle.fixed.clone(), circle.owned.clone()),
            (vec![-3, -4, 0], vec![1, 1, 0], vec![false, false, true])
        );
        let rows: Vec<Vec<i32>> = sub.rows.iter().rev().map(|r| r.numbers.clone()).collect();
        assert_eq!(rows, [vec![1], vec![0]]);
        assert!(matches!(sub.rows[1].d, VNode::R(_)));
        assert_eq!((sub.n, sub.m, sub.side, sub.fixed_components), (1, 2, 2, 4));
        let (mut s, mut sub, _) = circle_2_alone();
        sub.params_374 = true;
        assert!(s.process_for_resolve(&mut sub, false));
        let circle = &sub.g[0];
        assert_eq!(
            (circle.columns.clone(), circle.fixed.clone(), circle.owned.clone()),
            (vec![0, 1, 2], vec![0; 3], vec![false, false, true])
        );
        let rows: Vec<Vec<i32>> = sub.rows.iter().rev().map(|r| r.numbers.clone()).collect();
        assert_eq!(rows, [vec![3], vec![1, 2], vec![0]]);
        assert_eq!((sub.n, sub.m, sub.side, sub.fixed_components), (3, 4, 4, 4));
    }

    #[test]
    fn the_angle_component_of_a_point_a_line_and_a_set() {
        assert_eq!(angle_component(GeometryKind(0)), -1);
        assert_eq!(angle_component(GeometryKind(1)), 1);
        assert_eq!(angle_component(GeometryKind(16)), 1);
        assert_eq!(angle_component(GeometryKind(7)), 2);
        assert_eq!(angle_component(GeometryKind(30)), -1);
    }

    /// With no fixed neighbour, the v records decide at once. The distance between the two free points has a
    /// constraint and is not scale invariant, thus the scaling freedom is fixed. Without the constraint, v57 stays 1,
    /// and the result is also 1.
    #[test]
    fn with_no_fixed_neighbour_the_v_records_fix_the_scaling_freedom() {
        let (mut s, g) = crate::numeric::order::tests::points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let mut sub = Subdiagram::new(g[0], false);
        s.collect_members(&mut sub);
        assert!(sub.fixed.is_empty() && sub.v.len() == 1);
        assert!(s.old_fix_scaling_freedom(&mut sub));
        let d = sub.v[0].d_node("the test");
        s.d_nodes[d].rows = 0;
        assert!(s.old_fix_scaling_freedom(&mut sub));
        // With no v record, LABEL_6 gives 1 at once.
        sub.v.clear();
        assert!(s.old_fix_scaling_freedom(&mut sub));
    }

    /// The subdiagram of the points 6 and 5 of `k2_over_defined_point` after `process_for_resolve(false)`, with +374
    /// set: n = 4, m = 1, s = 4, and no negative column (the values of the original, measured with `gdb`). Each
    /// member owns its two columns.
    #[test]
    fn process_for_resolve_with_no_fixed_neighbour() {
        let (mut s, g) = crate::numeric::order::tests::points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let mut sub = Subdiagram::new(g[0], false);
        sub.diagnostic = true;
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        s.re_order_nodes(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        let counts = [sub.n, sub.m, sub.m_156, sub.side, sub.fixed_components, sub.non_rigid];
        assert_eq!(counts, [4, 1, 1, 4, 0, 0]);
        assert!(sub.flag_192);
        for (r, (index, columns)) in sub.g.iter().zip([(1, [0, 1]), (2, [2, 3])]) {
            assert_eq!((r.index, r.columns.as_slice()), (index, columns.as_slice()));
            assert_eq!(
                (r.fixed.as_slice(), r.owned.as_slice()),
                ([0, 0].as_slice(), [true; 2].as_slice())
            );
        }
    }
}
