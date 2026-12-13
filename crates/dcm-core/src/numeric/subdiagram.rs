//! `DCM2_subdiagram` (0xE58 bytes, constructor 0xabd7d0) and the collection of its members
//! (`DCM2_subdiagram::collect_members`, slot 96, 0xabdff0).
//!
//! `collect_members` walks the graph from the seed with `DCM2_g_node_util::all_connected` (0x60cc00) and the visitor
//! `DCM2_subdiagram_data` (vtable 0xd8bc00). The visitor pushes each node onto one of four stacks. Each stack grows
//! down, and `collect_members` copies it from its top. Thus each array of the subdiagram is in the reverse order of the
//! visits.

use std::cell::Cell;
use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::scales::{DerivativeScales, SubdiagramSize, subdiagram_size};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::system::System;
use crate::system::e_node::ENode;
use crate::system::edit::status_slot;
use crate::system::local_subdiagram::LocalV;
use crate::system::no_cache::LineRead;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, VNode};
use crate::system::partition::measures::lines_intersect;
use crate::system::prepare::Box2;
use crate::system::set_node::SetKind;
use crate::system::variable_solve::Cf;

/// The value of [`Subdiagram::equation_row_after`] for an e record with no row in the list +304: `process_for_resolve`
/// (0xac7e40) makes no row for an inequality (slot 160), and `process_for_compute` (0xac8e20) puts its row into the
/// inequality list +328.
pub const NO_EQUATION_ROW: usize = usize::MAX;

/// The type bits that `estimate_size` (0xac2a30) tests: a member or a fixed neighbour with none of them sets +192.
const BOX_TYPE_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380): `box_geometry_except_lines` (0xabcff0) boxes the members of a set.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The `DCM2_removed_components` object (0x840 bytes, constructor 0x676430) of a last chance: two stacks of pairs of a
/// g node and a component. Each stack grows down, thus the index 0 of each `Vec` is the top (the most recent item).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RemovedComponents {
    /// The stack "to be removed" (+1024): the components that `post_iteration_check` (0x75d8a0) fixed. The original
    /// function `n_removed` (0x6767f0) gives its count (+1040).
    pub to_be_removed: Vec<(Id<GNode>, usize)>,
    /// The stack "removed" (+2080): the components that `process_for_compute` (0xac8e20) fixes. The original function
    /// `n_to_be_removed` (0x676800) gives `true` if its count (+2096) is more than 0.
    pub removed: Vec<(Id<GNode>, usize)>,
}

impl RemovedComponents {
    /// `DCM2_removed_components::add(g, c)` (0x6766c0): push the pair onto the stack "to be removed" if that stack does
    /// not hold it. The stack "removed" is not read. O(n) in the stack.
    pub fn add(&mut self, g: Id<GNode>, c: usize) {
        if !self.to_be_removed.contains(&(g, c)) {
            self.to_be_removed.insert(0, (g, c));
        }
    }

    /// `DCM2_removed_components::remove()` (0x6765a0): move the top of the stack "to be removed" onto the stack
    /// "removed". The result is `false` if the stack "to be removed" is empty. O(n) in the stacks.
    pub fn remove(&mut self) -> bool {
        if self.to_be_removed.is_empty() {
            return false;
        }
        let item = self.to_be_removed.remove(0);
        self.removed.insert(0, item);
        true
    }

    /// `DCM2_removed_components::is_removed(g, c)` (0x676560): `true` if the stack "removed" holds the pair. O(n) in the
    /// stack.
    #[must_use]
    pub fn is_removed(&self, g: Id<GNode>, c: usize) -> bool {
        self.removed.contains(&(g, c))
    }
}

/// The geometry types that `box_geometry_except_lines` (0xabcff0) gives to `DCM2_gm_box` (the mask 0xA100D: the
/// types 0, 2, 3, 12, 17, and 19).
const BOXED_TYPES: u64 = 0xA_100D;

/// The parametric geometry types of `box_geometry_except_lines` (the mask 0x340070).
const PARAMETRIC_TYPES: u64 = 0x34_0070;

/// The geometry type of a line.
const LINE: GeometryKind = GeometryKind(1);

/// Return `true` for a circle: the types 2 and 12.
const fn is_circle_type(kind: GeometryKind) -> bool {
    kind.0 == 2 || kind.0 == 12
}

/// The status of a node that is not in the solve (`DCM2_s_node::status`).
const STATUS_NONE: i32 = 0;

/// The status 11 of a node (`DCM2_s_node::status`): `g_hit` and `d_hit` (0x26c900) skip it.
const STATUS_11: i32 = 11;

/// The bit 2 of the flag word (+296) of a d node: `d_hit` (0x26c900) skips the d node.
const D_FLAG_NO_SUBDIAGRAM: u32 = 2;

/// The constraint type 25, a curve length: `v_hit` (0x26f0e0) has its own test.
const CURVE_LENGTH: i32 = 25;

/// The constraint type 46: `v_hit` (0x26f0e0) does not push such a d node.
const TYPE_46: i32 = 46;

/// `DCM2_numeric_g` (144 bytes): a g record of a subdiagram. The arrays at +56 (the members) and at +88 (the fixed
/// neighbours) hold these records.
///
/// `initialise(k, i)` (0x74cfc0) writes the fields after `node`. Each component of the record has a column (+16), an
/// owner (+24), and a fixed type (+40). The column of an unknown is 0 or more. The column of a fixed component is
/// −1 or less.
#[derive(Clone, PartialEq, Debug)]
pub struct NumericG {
    /// The g node (+128)
    pub node: Id<GNode>,
    /// The index (+64): `i + 1` for the member `i`, and `!j` for the fixed neighbour `j`. 0 if the record is not
    /// initialised.
    pub index: i32,
    /// The parent (+60): the index (+64) of the record that this record is a child of, or 0. `remove_children`
    /// (0xac7520) writes it, and `use_numericg` (0xab0670) follows it. The name of the field is older than this
    /// meaning: the field holds no count of children.
    pub children: i32,
    /// The column of each component (+16)
    pub columns: Vec<i32>,
    /// For each component, `true` if `ng_comp` (+24) is the record itself
    pub owned: Vec<bool>,
    /// The fixed type of each component (+40), a `DCM2_sub_fixed_type`
    pub fixed: Vec<i32>,
    /// The reference point of the numeric geometry (+136, its +8 and +16): a line turns around it
    pub reference: Vec2,
    /// The angle scale L of the numeric geometry (+136, its +40)
    pub angle_scale: f64,
    /// The byte +52: `modify_geometries` (0x761600) changes the sign of the increment of the angle component
    pub angle_reversed: bool,
    /// The byte +120 of the numeric geometry (+136): `modify_geometries` changes the sign of the increment of the
    /// component 0
    pub reversed: bool,
    /// The curvature scale of the numeric geometry (+136, its +56): `set_curvature_scale` (0xaad3f0) writes it for a
    /// circle. The constructor of `DCM2_numeric_geometry` (0x74dca0) writes the pair at +40 and +48 into +56 and +64.
    /// The port uses 1.0, the angle scale that the probes measure for a point.
    pub curvature_scale: f64,
    /// The curvature derivative scale of the numeric geometry (+136, its +64): `set_curvature_derivative_scale`
    /// (0xaad4c0) writes it for an equal curvature derivative size, and `set_scale_factor` (0x6dc9f0) of its rows
    /// changes it. The port uses 1.0 before the first write.
    pub curvature_derivative_scale: f64,
    /// The owner of each component (`ng_comp`, +24), as the index (+64) of the owner record. `initialise` (0x74cfc0)
    /// writes the index of the record itself. [`NumericG::owned`] is `true` where the two are equal.
    pub owners: Vec<i32>,
    /// The record +88: the record whose centre the centre of this record shares (`remove_equivalence_with`,
    /// 0xac0da0), as its index (+64). 0 for the null pointer.
    pub concentric_to: i32,
    /// The record +80: the record that this record is identical to (the identity branch of
    /// `remove_equivalence_with`, 0xac0da0), as its index (+64). 0 for the null pointer, which `initialise`
    /// (0x74cfc0) writes.
    pub identical: i32,
    /// The dword +56: the state of the concentric set of the record that `concentric_set_solved` (0xaadad0) writes.
    /// 0 is not known, 1 is solved, and 2 is not solved. `initialise` (0x74cfc0) writes 0 (the qword +56).
    pub concentric_set: i32,
    /// The record +96: the record that this record is parallel to (the angle step of `remove_equivalence_with`,
    /// 0xac0da0), as its index (+64). 0 for the null pointer, which `initialise` (0x74cfc0) writes.
    pub parallel_to: i32,
    /// The record +104: the record that this record is perpendicular to (the angle step of
    /// `remove_equivalence_with`, 0xac0da0), as its index (+64). 0 for the null pointer, which `initialise` writes.
    pub perpendicular_to: i32,
    /// The parameter scale of the numeric geometry (+136, its +48): `set_parameter_scale` (0xaad050) writes it for a
    /// parametric record (an ellipse). The constructor of `DCM2_numeric_geometry` (0x74dca0) writes 1.0.
    pub parameter_scale: f64,
    /// The record +112: the record whose radius (or major radius) this record shares (the radius steps of
    /// `remove_equivalence_with`, 0xac0da0), as its index (+64). 0 for the null pointer, which `initialise` writes.
    pub radius_to: i32,
    /// The record +120: the record whose minor radius this record shares (the minor radius step of
    /// `remove_equivalence_with`), as its index (+64). 0 for the null pointer, which `initialise` writes.
    pub minor_radius_to: i32,
    /// The double +80 of the numeric geometry (+136): `init_numeric_g` (0xab7f00) writes the scale S of the subdiagram
    /// (+432) there for an anisotropically scalable set (the types 8 and 9). The constructor of
    /// `DCM2_numeric_geometry` (0x74dca0) writes the pair at +72 and +80 with the same constant as +40.
    pub scale_scale: f64,
    /// The byte +68: `post_iteration_check` (0x75d8a0) sets it when `DCM2_invert_circle` inverts the circle of the
    /// record. Thus the bound test inverts the circle of a record one time at most. `initialise` (0x74cfc0) writes 0.
    pub inverted: bool,
    /// The step limits (+104) of the numeric geometry (+136) of the record that the last derivative function of a row
    /// wrote, or `None` before the first one. `DCM2_numeric_geometry::zero_derivatives(L, A)` (0x74f260) writes L/A
    /// and π/8·Lg, and the function can then write its own limit (2π·Lg for the angle of two lines in
    /// `dm_derivatives`). The constructor (0x74dca0) calls `init` (0x74f440), which zeroes the derivatives with the
    /// angle scale 1.0 at +40, before it writes the angle scale. A derivative function that does not zero the
    /// derivatives (`dm_derivatives_special`, 0x3f4240, and `fa_derivative`, 0x4c0100) reads these limits.
    pub last_step_limits: Cell<Option<[f64; crate::measure::derivative::COMPONENTS]>>,
}

impl NumericG {
    /// `DCM2_numeric_g::DCM2_numeric_g(g, subdiagram)` (0x74ce90): a record of the node with no components.
    #[must_use]
    pub const fn new(node: Id<GNode>) -> Self {
        Self {
            node,
            index: 0,
            children: 0,
            columns: Vec::new(),
            owned: Vec::new(),
            fixed: Vec::new(),
            reference: Vec2 { x: 0.0, y: 0.0 },
            angle_scale: 1.0,
            angle_reversed: false,
            reversed: false,
            curvature_scale: 1.0,
            curvature_derivative_scale: 1.0,
            owners: Vec::new(),
            concentric_to: 0,
            identical: 0,
            concentric_set: 0,
            parallel_to: 0,
            perpendicular_to: 0,
            parameter_scale: 1.0,
            radius_to: 0,
            minor_radius_to: 0,
            scale_scale: 1.0,
            inverted: false,
            last_step_limits: Cell::new(None),
        }
    }

    /// `DCM2_numeric_g::fixed_type(c)` (0x74d3d0): the fixed type of the component `c`, or 0 (free) for a component
    /// outside the record (the count +48). O(1).
    #[must_use]
    pub fn fixed_type(&self, c: usize) -> i32 {
        self.fixed.get(c).copied().unwrap_or(0)
    }

    /// `DCM2_numeric_g::comp(c)` (0x74d390): the column of the component `c`. A component outside the record (the
    /// count +48) gets the column of the component 0, because the original gives the start of the array. O(1).
    ///
    /// The loops of `check_step` (0x75deb0), the bound tests of `post_iteration_check` (0x75d8a0), and
    /// `jiggle_and_restart` (0x761b90) go to `n_freedoms` of the node, which can be more than the count of the record.
    /// Measured with `gdb` in the api seed 3829: `check_step` asks `variable_has_minimum` for such a component.
    ///
    /// # Panics
    ///
    /// For a record with no components: the original reads the null array.
    #[must_use]
    pub fn comp(&self, c: usize) -> i32 {
        match self.columns.get(c).or_else(|| self.columns.first()) {
            Some(&column) => column,
            None => panic!("DCM2_numeric_g::comp (0x74d390) of a record with no components reads a null array"),
        }
    }
}

/// A record of the v array (+72) of a subdiagram, in [`Subdiagram::v_array`]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum VRecord {
    /// A d or r record of [`Subdiagram::v`]
    V(VNode),
    /// An e record of [`Subdiagram::equations`]
    E(Id<crate::system::e_node::ENode>),
}

/// `DCM2_numeric_v` (88 bytes): a v record of a subdiagram, in the array at +72. `DCM2_numeric_v::set_v_node` writes
/// the v node, which is a d node or an r node.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct NumericV {
    /// The v node (+0)
    pub node: VNode,
    /// The status of each row (`DCM2_numeric_v_status`, the count at +16 and the vector at +24)
    pub statuses: Vec<i32>,
    /// The constraint correction (+56) that `DCM2_numeric_v::constraint_correction` (0x74e500) reads. The probes of
    /// `tests/subdiagram_steps.rs` measure 0 after `resolve_more` in the numeric scenarios. The mark of the mode 3
    /// of `remove_overconstraining_equation` writes it.
    pub constraint_correction: i32,
    /// The cached constraint correction (+60): [`Self::mark_occ_rows_as_broken`] writes it, and
    /// [`Subdiagram::restore_num_occ_statuses`] gives it back to +56
    pub cached_correction: i32,
    /// The common line (+80) that `DCM2_subdiagram::pp_on_l_row` (0x85e260) writes for a `DCM2_pp_on_l_row`, or
    /// `None`. A new record has no line.
    pub common_line: Option<Id<GNode>>,
    /// The `DCM2_singular_tangent_iq` (+64): the d nodes of the two COINCIDENTs and of the TANGENT of a singular
    /// tangent row, which `store_iq` (0x977510) writes in the diagnostic mode
    pub singular_iq: Option<[Id<DNode>; 3]>,
    /// The duplicate mark (the byte +48): `remove_children` (0xac7520), `find_overdefined_angle_loops` (0xac7170),
    /// and `prune_equivalences` (0xab2720) set it. A duplicate record gets no matrix row in `process_for_resolve`
    /// (0xac7e40) and `process_for_compute` (0xac8e20). `init_numerics` (0xacc330) clears it.
    pub duplicate: bool,
    /// The index (the dword +52) of the record that this record is a duplicate of, or −1. The constructor (0x74de20)
    /// writes −1. No reader of the dword is measured (`gdb` read watchpoints in the generated models 3388 and 12048).
    pub duplicate_of: i32,
}

impl NumericV {
    /// The status that `set_v_node` and `set_nrows` (0x74e590) give to each new row.
    pub const NEW_ROW: i32 = 3;

    /// `DCM2_numeric_v::set_v_node(node)` (0x74e1e0) on a new record: the record gets the node and one row with the
    /// status 3.
    #[must_use]
    pub fn new(node: VNode) -> Self {
        Self {
            node,
            statuses: vec![Self::NEW_ROW],
            constraint_correction: 0,
            cached_correction: 0,
            common_line: None,
            singular_iq: None,
            duplicate: false,
            duplicate_of: -1,
        }
    }

    /// `DCM2_numeric_v::set_duplicate(mark, of)` (0x74e490): the byte +48 gets `mark`, and the dword +52 gets `of`, or
    /// −1 if `mark` is `false`. O(1).
    pub const fn set_duplicate(&mut self, mark: bool, of: i32) {
        self.duplicate = mark;
        self.duplicate_of = if mark { of } else { -1 };
    }

    /// `DCM2_numeric_v::mark_occ_rows_as_broken()` (0x74e310): each row with the status 0 gets the status 2, the
    /// cached correction (+60) gets the correction (+56), and the correction becomes 0. O(k) in the rows.
    pub fn mark_occ_rows_as_broken(&mut self) {
        for status in &mut self.statuses {
            if *status == 0 {
                *status = 2;
            }
        }
        self.cached_correction = self.constraint_correction;
        self.constraint_correction = 0;
    }

    /// The d node of the record. O(1).
    ///
    /// # Panics
    ///
    /// For an r node record. `reader` names the function of the original that reads the record, with its address.
    #[must_use]
    pub fn d_node(&self, reader: &str) -> Id<DNode> {
        match self.node {
            VNode::D(d) => d,
            VNode::R(_) => panic!("{reader} of an r node record comes with task N.3"),
        }
    }

    /// `DCM2_numeric_v::set_nrows(k)` (0x74e590): for `k` > 0 and a different count, the record gets `k` rows. The
    /// new rows get the status 3, and the rows after `k` go. O(k).
    pub fn set_nrows(&mut self, k: usize) {
        if k > 0 && self.statuses.len() != k {
            self.statuses.resize(k, Self::NEW_ROW);
        }
    }

    /// `DCM2_numeric_v::partially_occ()` (0x74e410): the largest row status is 3, and a row has the status 2 or less.
    /// With one row, the status must be 3, thus the result is `false`. O(r) in the rows.
    #[must_use]
    pub fn partially_occ(&self) -> bool {
        let largest = self.statuses.iter().copied().max().unwrap_or(0);
        self.statuses.len() > 1 && largest == 3 && self.statuses.iter().any(|&s| s <= 2)
    }

    /// `DCM2_numeric_v::any_nv_status_equal(status)` (0x74e3d0): `true` if a row has the status. O(r) in the rows.
    #[must_use]
    pub fn any_status_equal(&self, status: i32) -> bool {
        self.statuses.contains(&status)
    }
}

/// `DCM2_subdiagram` (0xE58 bytes). Each field gives its offset. The fields are not in the order of their offsets.
#[derive(Clone, PartialEq, Debug)]
pub struct Subdiagram {
    /// The seed g node (+40)
    pub seed: Id<GNode>,
    /// The g records of the members (the count at +48, the array at +56)
    pub g: Vec<NumericG>,
    /// The v records (the count at +64, the array at +72)
    pub v: Vec<NumericV>,
    /// The g records of the unmovable neighbours (the count at +80, the array at +88)
    pub fixed: Vec<NumericG>,
    /// The renormalised d nodes (the count at +96, the array at +104 of 8-byte pointers)
    pub renormalised: Vec<Id<DNode>>,
    /// The flag of the constructor (+176): `seek_numerical` gives its argument `single`
    pub single: bool,
    /// The diagnostic mode (+177): `resolvable` (0xaca400) sets it at its start and clears it at its end.
    /// `diagnostic_mode` (0x2d9f70) reads it.
    pub diagnostic: bool,
    /// The byte +192: `estimate_size` sets it if a member or a fixed neighbour has none of the type bits 0xA703800
    pub flag_192: bool,
    /// The sizes of `estimate_size` (+240 to +296). `None` before the first `estimate_size`.
    pub size: Option<SubdiagramSize>,
    /// The derivative scales (+392)
    pub scales: DerivativeScales,
    /// The byte +357: `process_members` sets it, and `resolvable` clears it after `process_members`
    pub flag_357: bool,
    /// The byte +372: the subdiagram uses the simplex tracker of the inequality rows. The constructor sets it with the
    /// manager globals byte +388 ([`Self::with_simplex`]), and `resolvable` (0xaca400) and `compute` (0x762f50) set it
    /// if a v record is a linear inequality (`contains_linear_inequalities_in_v_array`, 0xab0190). No function clears
    /// it.
    pub linear_inequalities: bool,
    /// The byte +374: the byte 2 of the parameters of `resolvable`
    pub params_374: bool,
    /// The byte +375: the byte 0 of the parameters of `resolvable`
    pub params_375: bool,
    /// The byte +356: `not_resolvable` sets it for a v record with a minimum (slot 976, `is_a_minimum`)
    pub minimum: bool,
    /// The byte +144: `resolvable` sets it if a member is numerically singular (`DCM2_g_node::numerically_singular`)
    pub numerically_singular: bool,
    /// The state (+196): `resolvable` writes 0 before `move_help_points`, and gives the last value as its result
    pub state: i32,
    /// n, the number of unknowns (+148)
    pub n: i32,
    /// m, the number of equation rows (+152)
    pub m: i32,
    /// The copy of m at +156 that `process_for_resolve` writes at its end
    pub m_156: i32,
    /// s = max(m, n) (+164): the side of the Jacobian buffer
    pub side: i32,
    /// The number of fixed components (+168): each one has a negative column
    pub fixed_components: i32,
    /// The number of non-rigid fixed components (+172)
    pub non_rigid: i32,
    /// The matrix rows of the row list at +304, in the order of their construction. The list of the original puts
    /// each new row at its head, thus a walk of the list gives the reverse order.
    pub rows: Vec<super::process::MatrixRow>,
    /// The linear tolerance a_lin (+272)
    pub a_lin: f64,
    /// The angular tolerance a_ang (+280)
    pub a_ang: f64,
    /// The byte +366: `resolvable` sets it if `quick_resolvable` is true
    pub quick: bool,
    /// The byte +365 (`contains_offset_loop_constraints`, 0x75cd00): `process_members` (0xaa7a30) sets it for a
    /// member loop hub whose loop constrains an offset (`constrains_offset`, 0x8385b0: the byte +394 of the loop)
    pub offset_loops: bool,
    /// The byte +178: `modify_geometries` (0x761600) sets it
    pub modified: bool,
    /// The pointers +136 of the v nodes of the v records (`DCM2_v_node::numeric_v`, slot 103 of a d node) are set:
    /// `init_numerics` (0xacc330) writes them, and `reset_flags` (0xabb690, the end of `resolvable`, `tidy_up`,
    /// `tidy_up_for_abort`, and `minimise`) writes null. Thus an `estimate_size` before `init_numerics` reads no
    /// pointer (measured with `gdb`: the first `estimate_size` of a subdiagram finds a null pointer at a d node of
    /// its v records, a later `derivatives` of the same subdiagram finds the record).
    pub numerics: bool,
    /// The double +256: `derivatives` (0xabd360) uses `maxsd(S_o, +256)` for the step limit. The tail of
    /// `estimate_size` writes 0.0 there.
    pub size_256: f64,
    /// The byte +373: `full_pre_solve` (0x871240) sets it during `solve_constraints`
    pub flag_373: bool,
    /// The byte +383: `DCM2_singular_tangent_row::pre_iteration_check` (0x6d3570) sets it when a row changes to its
    /// safe equation. No function of the original clears it. `try_again_with_safe_equations` (0x75c480) reads it
    /// after a compute with the byte +373 clear and a result other than 2 and 3
    pub flag_383: std::cell::Cell<bool>,
    /// The byte +367: `process_for_resolve` (0xac8c8b) writes `true` if slot 58 of the seed
    /// (`computing_object_type`) gives 1, before the scale row. `process_for_compute` (0xac9f37) reads it.
    pub flag_367: bool,
    /// The byte +361: `calculate_if_internally_well_defined` (0xaa8810) sets it if the unknowns and the free
    /// components agree with the rows
    pub well_defined: bool,
    /// The dword +160: `process_for_compute` (0xac8e20) writes 0 there after the rows. Interpretation: the number of
    /// the linear inequality rows.
    pub m_160: i32,
    /// The byte +370: `DCM2_subdiagram::compute` (0x762f50) sets it after a result 2 if the byte +371 is clear.
    /// `DCM2_numerical_g_node::re_initialise` (0x35d700) clears it.
    pub flag_370: bool,
    /// The byte +371: `solve_numerically` (0x75fe60) writes the byte +44 of the state there if the dword +40 of the
    /// state is 0
    pub flag_371: bool,
    /// The byte +363: the pass setup of `compute` writes `f5 == 1` there. The constructor (0xabd7d0) writes 1: the
    /// 16 bytes of 0xba80e0 go to +360 (`movups` at 0xabd91c), and their byte 3 is 1.
    pub flag_363: bool,
    /// The byte +369: the pass setup of `compute` writes `f7 == 0` there. The constructor writes 1 (the byte 9 of
    /// 0xba80e0). The symmetry rows read it (measured with `gdb` in the CAD model of seed 17222: the pre-solve of
    /// `resolvable` gives the normalised residual of the equation 1).
    pub flag_369: bool,
    /// The byte +450: `solve_constraints(check, rank, count)` (0x766e70) writes `check` there, or with `check` the
    /// test that option 10330 is 2
    pub flag_450: bool,
    /// The dword +352: the state of `DCM2_subdiagram::well_defined` (0xaae150). The constructor writes 2 (not known).
    /// `well_defined` writes 0 (well defined) or 1 (not well defined), and gives the result of 0 for each later call.
    pub well_defined_state: i32,
    /// The row dependence (+200): `resolvable` (0xaca400) writes it after the outer solve, and `store_part_od_set`
    /// (0xaca180) marks its dependent rows. The constructor gives A = 0.0, which the port does not read.
    pub dependence: super::RowDependence,
    /// The v records of the e nodes. The original keeps them in the v array (+72) with the d and r records. The port
    /// keeps them here, and only a local subdiagram (`DCM2_local_subdiagram`, `crate::system::local_subdiagram`)
    /// has them.
    pub equations: Vec<Id<crate::system::e_node::ENode>>,
    /// The position of each e record of [`Self::equations`] in the v array (+72): the number of d and r records of
    /// [`Self::v`] before it. `process_for_resolve` (0xac7e40) makes the rows in the sequence of the v array.
    pub equation_slots: Vec<usize>,
    /// The row number of the equation row (`DCM2_equation_row` or `DCM2_nl_equation_row`) of each e record of
    /// [`Self::equations`], or −1 for a row that `omit_row` removed
    pub nl_rows: Vec<i32>,
    /// The position of the equation row of each e record in the row list +304: the number of rows of [`Self::rows`]
    /// that come before it in the order of the construction, or [`NO_EQUATION_ROW`] for an e record with no row in
    /// the list (an inequality)
    pub equation_row_after: Vec<usize>,
    /// `true` for a `DCM2_local_subdiagram`: its slot 104 is `local_subdiagram()` (0x683300), which gives 1 (measured
    /// with `gdb`), and not `contains_pp_symmetry` (0xaa34b0). Thus `fix_translational_freedom` (0xac6b40) returns at
    /// once.
    pub local: bool,
    /// The dimension system (+32), the first argument of the constructor. `seek_numerical` (0x648f90) gives its
    /// partition. `None` for a subdiagram of a different constructor: then the partition is the owner of the list of
    /// the seed (refer to [`crate::system::System::subdiagram_partition`]).
    pub partition: Option<Id<crate::system::Partition>>,
    /// The rows of the list +336 of the minimum rows, in the order of their construction. `d_node_row` (0xab1720)
    /// puts the `DCM2_dimension_row` of a minimum d node into this list out of the diagnostic mode. The list puts
    /// each new row at its head, thus `min_row` (0x6f2ef0) is the last row. These rows add nothing to m.
    pub min_rows: Vec<super::process::MatrixRow>,
    /// The byte +359: `minimise` (0x6f3730) writes the byte +245 of the manager globals there (the soft drag of
    /// `DCM2_set_force_min_dist_drag`), or slot 64 of a subdiagram class with a different function.
    /// With it, `second_derivatives` (0x6f2fb0) adds the second derivatives of the rows.
    pub flag_359: bool,
    /// The set bond type (+3680) of a `DCM2_local_subdiagram` of the constructor 0x6839b0, which gives the kind of
    /// the walk of `collect_members` (slot 96, 0x686440). `None` for the constructor 0x683910, which writes 3 for a
    /// line seed and 1 for each other seed, and for each other subdiagram.
    pub local_kind: Option<i32>,
    /// The byte +3678 of a `DCM2_local_subdiagram` of the constructor 0x6839b0 (its argument a4): the walk of
    /// `collect_members` goes through the symmetric pairs (`calculate_symmetric_pair_s_index`, 0x91d3f0).
    pub local_symmetric_pairs: bool,
    /// `true` for the subdiagram of a `DCM2_last_chance_subdiag` (vtable slots 0 thru 16 read with `gdb`): slot 14
    /// (`is_last_chance`, 0x67d270) gives 1. The class also replaces the slots 0 (`init_numerics`, 0x677a50), 3
    /// (`removed_components`), 4 (`update_last_chance_cost`), 6 (`lc_modify_transforms`, 0x679c70), 7 (`set_roots`,
    /// gives 1), 8 (`is_last_chance_with_created_min_dist`), 15 (`allowed_to_overwrite_status`, 0x66d400), and 16
    /// (`should_use_homotopy`, gives 0).
    pub last_chance: bool,
    /// The cost of a last chance (`DCM2_last_chance_subdiag` +26064): slot 4 (`update_last_chance_cost(k)`,
    /// 0x67d240) adds `k·n·m·m` (a 32-bit product), and `solve_numerically` (0x75fe60) gives k = 1. The base slot 4
    /// (0x687bd0) does nothing, thus the field stays 0 for each other subdiagram.
    pub last_chance_cost: i32,
    /// The `DCM2_removed_components` object (0x840 bytes) of a last chance (`DCM2_last_chance_subdiag` +26048, slot 3
    /// `removed_components`, 0x67d2a0). `compute` (0x678490) makes the object before `DCM2_subdiagram::compute` and
    /// deletes it after, thus `None` at each other time and for each other subdiagram. `post_iteration_check`
    /// (0x75d8a0) adds the components that it fixes. The loop of the removed components in a localised solving mode
    /// moves them to the stack "removed", which `process_for_compute` (0xac8e20) and `fix_scaling_freedom` (0xab1670)
    /// read.
    pub removed_components: Option<RemovedComponents>,
    /// The byte +378: the help-point residual of `DCM2_dimension_row::write_residual` (0x719da0) sets it if
    /// `DCM2_dm_residual_distance` gives the side flag `false`. `compute` (0x762f50) reads it. The residual reads the
    /// subdiagram only, thus the byte is a cell.
    pub flag_378: std::cell::Cell<bool>,
    /// The byte +362: `remove_children` (0xac7520) sets it when it makes a child record, and no step clears it.
    /// `equivalence_path_between` (0xab2bc0) walks the parents and the children of the records only with it.
    pub children_collapsed: bool,
    /// The dependence rows of the list +344 (`make_dependence_row`, 0xaaab70), in the order of their construction
    pub dependence_rows: Vec<super::dependence_row::DependenceRow>,
    /// The `DCM2_equivalences_sorter` (+464) of the fixed neighbours: `order_equivalences` (0xac2110) and
    /// `process_for_resolve` (0xac7e40) fill it, and `remove_equivalences` (0xac21a0) reads it. The constructor
    /// (0x493e60) gives no array.
    pub sorter: super::equivalence::EquivalencesSorter,
    /// The byte +360: the tail of `check_accuracy` (0xaade90) sets it for two fixed geometries that are not
    /// accurately parallel or perpendicular, if a DISTANCE of the first one has a v record. No function clears it.
    /// `compute_succeeded` (0x75e170) reads it.
    pub inaccurate: bool,
    /// The byte +145: `remove_overconstraining_equation` (0x765490) sets it when it removes one component of a row
    /// (the second choice of its walk). The occurrence path of `solve_constraints` (0x766e70) clears it.
    pub removed_occ_component: bool,
    /// The byte +377: the setup of each pass of `compute` (0x762f50) writes the byte +378 for the pass 9 (f8 = 1)
    /// and 0 for each other pass. The constructor (0xabd7d0) writes 0 with the qword at +377. No other function
    /// writes it, thus the value of the last pass stays for the next compute. With the byte set, the row of a
    /// help-point root takes the residual of a minimum-distance root (`write_residual`, 0x719da0), and
    /// `use_hp_for_deriv_and_residual` (0x709b90) gives `false`.
    pub flag_377: bool,
    /// The e record indices of the equation rows in the order of the construction of the list +304. The level pass
    /// of `solve_constraints(1, check_occs)` (0x765850) moves the rows, thus this order can differ from the order of
    /// [`Self::equations`]. An empty vector is the order of the e records.
    pub equation_order: Vec<usize>,
    /// The singular count (+2608): `start_point_singularity_analysis` (0x97ec20) writes it. The constructor writes 0.
    /// `update_degree_of_singularity` (0x97d050) adds it to the degree of the partition.
    pub singular_count: i32,
    /// The singular list (+3640 thru +3664, a stack that grows at its front): `start_point_singularity_analysis`
    /// pushes the dependent v nodes (d, r, and e nodes) of the second-order diagnostics onto it. The vector holds the
    /// list from its front. No function clears it.
    pub singular_list: Vec<VRecord>,
    /// The drag mode of a last chance (`DCM2_last_chance_subdiag` +26056). Slot 8
    /// (`is_last_chance_with_created_min_dist`, 0x67d280) gives `true` for the mode 2, and `minimise` (0x6f3730)
    /// writes that result to the byte +359. The base slot 8 is not called, thus the field stays 0 for each other
    /// subdiagram.
    pub last_chance_drag_mode: i32,
    /// `true` for a `DCM2_scalable_set_subdiagram` (vtable 0xe161f8, constructor 0x955180): its slot 16
    /// (`should_use_homotopy`, 0x9569f0) gives 0. Its slot 8 (`scaling_centre_fixed`, 0x9569d0) gives
    /// [`Self::scaling_centre_fixed`], and its slot 2 (`set_too_many_constraints`, 0x9569e0) sets
    /// [`Self::too_many_constraints`].
    pub scalable_set: bool,
    /// The byte +3672 of a `DCM2_scalable_set_subdiagram`: the constructor argument `a2`. `compute_set`
    /// (`DCM2_ani_scalable_set_g_node`, 0x275d00) gives `true` for the compute with the fixed scaling centre.
    pub scaling_centre_fixed: bool,
    /// The byte +3673 of a `DCM2_scalable_set_subdiagram`: 0 from the constructor, 1 after slot 2
    /// (`set_too_many_constraints`, 0x9569e0) in `abort_overconstrained_set_with_centre` (0x75c230).
    pub too_many_constraints: bool,
    /// The fixed help points (the count +112 and the array +120): `attempt_fixed_hp_pass` (0xacb220) makes them, and
    /// `tidy_up_after_fixed_hp_pass` (0x75a4c0) erases them. Refer to the module `fixed_hp`.
    pub fixed_hps: Vec<super::fixed_hp::FixedHp>,
    /// The byte +448: the setup of each pass of `compute` (0x762f50) and of the homotopy (0x760300) writes f1 = 0 of
    /// the pass, and `tidy_up` (0x75bd90) writes 0. With it, `init_numerics` adds the records of the fixed help
    /// points.
    pub fixed_hp_pass: bool,
    /// The records of the set members at the ends of the v records (the g node +296 of a member, not in the arrays
    /// +56 and +88). `init_numerics` (0xacc330) makes a record (`operator new(0x90)`) for each end of a d node record
    /// whose graph node is a set, and for the g node of the radius bond of an r node record in a set. The index (+64)
    /// of such a record is 0, thus `use_numericg` (0xab0670) gives the record of the set. The numeric geometry of
    /// the record (+136) holds the reference point and the scales of the member for its derivatives, which
    /// `convert_to_set_derivatives` (0x708ab0) changes into the derivatives of the set.
    pub set_members: Vec<NumericG>,
    /// The rows of the inequality list +328 (`DCM2_inequality_list`), in the order of their construction: the head
    /// of the list is the last row. `process_for_compute` (0xac8e20) makes them. Refer to
    /// [`super::inequality_row`].
    pub inequality_rows: Vec<super::inequality_row::InequalityRow>,
    /// The rows of the list +320 (the rows of the simple inequality variables), in the order of their entry: the head
    /// of the list is the last row. Refer to [`super::row_lists`].
    pub variable_rows: Vec<super::row_lists::VariableRow>,
    /// The byte +368: `DCM2_subdiagram::process_for_foa` (0x53ad80) of the first-order analysis writes 1 (the word
    /// +368 gets 1), and `tidy_up` (0x75bd90) writes 0. With it, the row loop is that of `process_for_foa`, the
    /// rigid centre of a set is its FOA centre, `possible_end_tangent_row` (0x457bb0) gives 0, and `d_node_row`
    /// (0xab1720) makes no `DCM2_fixed_parameter_row`.
    pub foa: bool,
}

impl Subdiagram {
    /// The index of the matrix row of the v record `i` (+8 of the record, refer to `MatrixRow::attaches`), or
    /// `None` if no row attaches to the record. O(m) in the rows.
    #[must_use]
    pub fn row_of_record(&self, i: usize) -> Option<usize> {
        self.rows.iter().position(|row| row.attaches(i))
    }

    /// The last step of the constructor `DCM2_subdiagram(system, seed, flag)` (0xabd7d0): with the manager globals
    /// byte +388 (`DCM2_toggle_simplex_for_inequalities`), +372 becomes 1. Each subclass constructor (the local, the
    /// last-chance, and the scalable set subdiagrams) calls the base constructor. The production callers of the port
    /// give the byte +388 of the system; the tests of a numeric function give `false`.
    #[must_use]
    pub const fn with_simplex(mut self, simplex: bool) -> Self {
        if simplex {
            self.linear_inequalities = true;
        }
        self
    }

    /// The subdiagram part of `DCM2_last_chance_subdiag(system, root)` (0x676810): `DCM2_subdiagram(system, root,
    /// false)` with the vtable of the last chance.
    #[must_use]
    pub const fn new_last_chance(root: Id<GNode>) -> Self {
        let mut s = Self::new(root, false);
        s.last_chance = true;
        s
    }

    /// `DCM2_subdiagram::DCM2_subdiagram(system, seed, flag)` (0xabd7d0): a subdiagram with no members. The constructor
    /// writes the seed at +40 and `flag` at +176.
    #[must_use]
    pub const fn new(seed: Id<GNode>, single: bool) -> Self {
        Self {
            seed,
            g: Vec::new(),
            v: Vec::new(),
            fixed: Vec::new(),
            renormalised: Vec::new(),
            single,
            diagnostic: false,
            flag_192: false,
            size: None,
            scales: DerivativeScales {
                set: false,
                scales: [0.0; 5],
            },
            flag_357: false,
            linear_inequalities: false,
            params_374: false,
            params_375: false,
            minimum: false,
            numerically_singular: false,
            state: 0,
            n: 0,
            m: 0,
            m_156: 0,
            side: 0,
            fixed_components: 0,
            non_rigid: 0,
            rows: Vec::new(),
            a_lin: 0.0,
            a_ang: 0.0,
            quick: false,
            offset_loops: false,
            modified: false,
            numerics: false,
            size_256: 0.0,
            flag_373: false,
            flag_383: std::cell::Cell::new(false),
            flag_367: false,
            well_defined: false,
            m_160: 0,
            flag_370: false,
            flag_371: false,
            flag_363: true,
            flag_369: true,
            flag_450: false,
            well_defined_state: 2,
            dependence: super::RowDependence::empty(0.0),
            equations: Vec::new(),
            equation_slots: Vec::new(),
            nl_rows: Vec::new(),
            equation_row_after: Vec::new(),
            local: false,
            partition: None,
            min_rows: Vec::new(),
            flag_359: false,
            local_kind: None,
            local_symmetric_pairs: false,
            last_chance: false,
            last_chance_cost: 0,
            removed_components: None,
            flag_378: std::cell::Cell::new(false),
            children_collapsed: false,
            dependence_rows: Vec::new(),
            sorter: super::equivalence::EquivalencesSorter::new(),
            inaccurate: false,
            removed_occ_component: false,
            flag_377: false,
            equation_order: Vec::new(),
            singular_count: 0,
            singular_list: Vec::new(),
            last_chance_drag_mode: 0,
            scalable_set: false,
            scaling_centre_fixed: false,
            too_many_constraints: false,
            fixed_hps: Vec::new(),
            fixed_hp_pass: false,
            set_members: Vec::new(),
            inequality_rows: Vec::new(),
            variable_rows: Vec::new(),
            foa: false,
        }
    }

    /// The v array (+72) in its sequence: the d and r records of [`Self::v`], and the e records of
    /// [`Self::equations`] at their positions ([`Self::equation_slots`]). O(m + e).
    #[must_use]
    pub fn v_array(&self) -> Vec<VRecord> {
        let mut out = Vec::with_capacity(self.v.len() + self.equations.len());
        let mut next = 0;
        for j in 0..=self.v.len() {
            while self.equation_slots.get(next).is_some_and(|&at| at <= j) {
                out.push(VRecord::E(self.equations[next]));
                next += 1;
            }
            if let Some(r) = self.v.get(j) {
                out.push(VRecord::V(r.node));
            }
        }
        out
    }

    /// `DCM2_subdiagram::restore_num_occ_statuses()` (0x761570): each row status 2 of each v record becomes 0. The
    /// result is `true` if a row changed. O(m) in the rows of the v records.
    ///
    /// A v record with a changed row gets `restore_cached_constraint_correction` (0x74e370): the qword +56 becomes
    /// the dword +60, the cached correction. Thus +56 gets the cached correction, and +60 becomes 0.
    pub fn restore_num_occ_statuses(&mut self) -> bool {
        let mut changed = false;
        for v in &mut self.v {
            let mut row_changed = false;
            for status in &mut v.statuses {
                if *status == 2 {
                    *status = 0;
                    row_changed = true;
                }
            }
            if row_changed {
                v.constraint_correction = v.cached_correction;
                v.cached_correction = 0;
                changed = true;
            }
        }
        changed
    }
}

/// The state of the walk of `collect_members`: the flag of `DCM2_subdiagram_data` (+8) on the g nodes, the flag of
/// the flagged nodes at +1096 on the v nodes, and the four stacks in the order of the pushes.
#[derive(Default)]
struct MemberWalk {
    /// The g nodes with the flag of the walk
    visited: HashSet<Id<GNode>>,
    /// The members (the stack at +40 of the visitor)
    members: Vec<Id<GNode>>,
    /// The v nodes and the e nodes (the flagged nodes at +1096)
    v: Vec<LocalV>,
    /// The flag of the flagged nodes at +1096
    v_flagged: HashSet<LocalV>,
    /// The e nodes with the flag of the walk (`DCM2_e_node::all_connected`, 0x458b10)
    e_visited: HashSet<Id<ENode>>,
    /// The unmovable neighbours (the stack at +2192)
    fixed: Vec<Id<GNode>>,
    /// The flag +176 of the subdiagram: the byte +32 of the data is its opposite, and `child_hit` (0x26b600) gives
    /// `false` with the flag
    single: bool,
    /// The renormalised d nodes (the flagged nodes at +3248)
    renormalised: Vec<Id<DNode>>,
    /// The flag of the flagged nodes at +3248
    renormalised_flagged: HashSet<Id<DNode>>,
}

impl MemberWalk {
    /// `DCM2_flagged_nodes_base::push(node)` (0x500660) on the flagged nodes at +1096: push the node only if it has
    /// no flag, then set the flag. O(1).
    fn push_v(&mut self, v: VNode) -> bool {
        self.push_flagged(LocalV::V(v))
    }

    /// `DCM2_flagged_nodes_base::push(node)` (0x500660) of a d, r, or e node: `true` if the node had no flag. O(1).
    fn push_flagged(&mut self, v: LocalV) -> bool {
        let new = self.v_flagged.insert(v);
        if new {
            self.v.push(v);
        }
        new
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::collect_members(null)` (slot 96, 0xabdff0): walk the graph from the seed, and fill the g
    /// records, the v records, the records of the unmovable neighbours, and the renormalised d nodes. Each array is in
    /// the reverse order of the pushes. O(n) in the nodes and bonds that the walk gets to.
    ///
    /// The visitor is `DCM2_subdiagram_data(flag != 1, global data)` (0x26ef40). The walk does not use
    /// `large_all_connected` (0x60cde0), which starts when the stack budget at +2672 of the system becomes negative.
    /// The slice has graphs that are too small for that.
    ///
    /// The variables of the d nodes, the e nodes of their cf lists, and the equal sizes of the internal equal
    /// distances are a part of the walk. An e node goes into the v array (`Subdiagram::equations`). Measured with `gdb`
    /// in the generated CAD model of seed 3118 (step 284): the first walk with a variable gives 15 members of the types
    /// (13, 0, 13, 13, 13, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1), the variable of the PATTERN_VALUE, the equal size of the
    /// EQUAL_DISTANCE, and two dimension variables among them, 22 v records, and no fixed neighbour. The port gives
    /// the same sequence of types and counts.
    ///
    /// Open (the recorded `matrix` seed 3235, task C.1qg): the rows of the first compute subdiagram come in another
    /// order in the port. `gdb` at the entry of `process_for_compute` (0xac8e20) of the original gives 51 v records
    /// (the count +64, the array +72 of 88-byte records, the d node at +0, its type at +236): 6, 41, 41, 6, 4, 6, 4,
    /// 4 (0xdc00580), 4 (0xdc003d0), 41, 0, 40, 0 (0xdc00830), 6 (0xdc00320), 40, 0 (0xdc00350), 40, 0, 0, 0
    /// (0xdc003b0), 0, 6 (0xdc00760), and 29 more, many of them star d nodes with no application pointer. The walk
    /// follows the bond lists, thus a different sequence of a bond list is the first suspect.
    ///
    /// # Panics
    ///
    /// At a node or a bond that is not in the slice: a lock r node, or a bond of a node to itself.
    pub fn collect_members(&self, s: &mut Subdiagram) {
        let mut walk = MemberWalk {
            single: s.single,
            ..MemberWalk::default()
        };
        self.member_next(&mut walk, s.seed, None);
        s.g = walk.members.iter().rev().map(|&node| NumericG::new(node)).collect();
        (s.v, s.equations, s.equation_slots) = (Vec::new(), Vec::new(), Vec::new());
        for v in walk.v.iter().rev() {
            match *v {
                LocalV::V(node) => s.v.push(NumericV::new(node)),
                LocalV::E(e) => {
                    s.equations.push(e);
                    s.equation_slots.push(s.v.len());
                }
            }
        }
        s.fixed = walk.fixed.iter().rev().map(|&node| NumericG::new(node)).collect();
        s.renormalised = walk.renormalised.iter().rev().copied().collect();
    }

    /// `DCM2_depth_first_recursive_search::next(g, ap)` (0x26b490) with `DCM2_g_node_data::all_connected` (0x5df9b0):
    /// visit a g node that the walk gets to through the bond `arriving`. O(n) for the walk below the node.
    ///
    /// A node with the flag of the walk stops at once (`exit_function`). Else the node gets the flag, and `g_hit`
    /// decides if the walk continues through its bonds. If not, `extraordinary_propagation` (0x26c550) applies only to
    /// an alias parametric node, which the slice does not have.
    ///
    /// After `all_con_hn`, `all_connected` reads the split children and the split parent. The data slots 13 and 14
    /// (`position_only_partner` and the computing object +304) are 0x269b00 (`false`) in `DCM2_subdiagram_data`.
    /// Slot 9 of the data (0x269ae0, `true`) gives the set of a member (`my_set(false)`). Then
    /// [`Self::member_radius_bonds`] (`all_con_hr`), the renormalised nodes ([`Self::member_renormalised`]), the
    /// offsets of the node, and its cf list.
    ///
    /// An offset node has its own slot 4 of the node data: `DCM2_offset_g_node_data::all_connected` (0x769c90) calls
    /// the generic function, and then, also for a node with the flag of the walk or with a `g_hit` of `false`, gives
    /// `next` to each offset of its offset list (+192, from the head, with no caller bond: data slot 18 is 0x269ae0,
    /// `true`), and last to its offset base (slot 13 of the node data, the root of the tree) with the caller bond.
    ///
    /// Measured with `gdb` in the `matrix` model of the seed 3682: the subdiagram of the internal rigid set of a rigid
    /// spline has the offset of the spline as a record, and `DCM2_subdiagram::move_to_list` (0xaaa000) moves the
    /// offset and then the set.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 10728 (the third `re_evaluate`): the subdiagram of the
    /// split child of the internal rigid set of a locked spline has the set child as one record of the type 10 with
    /// three components. The member children of the set child are not records.
    fn member_next(&self, walk: &mut MemberWalk, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        // Slot 36 (`all_connected`) of an equal size is `DCM2_equal_size::all_connected` (0x269950), also for a size of
        // the application (measured with `gdb` in the vtable of `DCM2_external_equal_dist`).
        if self.g_nodes[g].equal_size.is_some() {
            self.member_equal_size(walk, g, arriving);
            return;
        }
        if self.is_app_set(g) {
            self.member_set(walk, g);
            return;
        }
        self.member_next_generic(walk, g, arriving);
        if self.g_nodes[g].offset_parent.is_some() {
            self.member_offsets(walk, g);
            self.member_next(walk, self.offset_root(g), arriving);
        }
    }

    /// The loop of the offset list (+192) of `g` in `DCM2_g_node_data::all_connected` (0x5df9b0) and in
    /// `DCM2_offset_g_node_data::all_connected` (0x769c90): data slot 18 of `DCM2_subdiagram_data` (0x269ae0) gives
    /// `true`, thus each offset, from the head (the newest offset), gets `next` with no caller bond. O(k) in the
    /// offsets, plus the walk below each one.
    fn member_offsets(&self, walk: &mut MemberWalk, g: Id<GNode>) {
        for &o in self.g_nodes[g].offsets.iter().rev() {
            self.member_next(walk, o, None);
        }
    }

    /// `DCM2_g_node_data::all_connected` (0x5df9b0) with `DCM2_subdiagram_data`: refer to [`Self::member_next`].
    fn member_next_generic(&self, walk: &mut MemberWalk, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        if !walk.visited.insert(g) {
            return;
        }
        if let Some(d) = self.curve_length_solve_d_node(g) {
            // `DCM2_curve_length_solve_object::all_connected` (0x2694e0): the flag, then the curve with the caller
            // bond, with no hit.
            let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.member_next(walk, curve, arriving);
            return;
        }
        if !self.member_g_hit(walk, g) {
            return;
        }
        self.member_bonds(walk, g, arriving);
        // The split children (`DCM2_g_node::child(i)`, 0x9b2eb0, from the index 0) and the split parent (slot 48,
        // `parent`, 0x269a90). The data slots 11 and 10 are `child_hit` (0x26b600): the byte +32 of the data
        // (`single` is clear) and no set (`my_set(false)`) of the child, or of `g` for the parent. The walk of
        // `g1_zero_triangle_class_test` goes from the line 6 to its split child (measured with `gdb`).
        if !walk.single {
            let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
            for child in children {
                if self.my_set(child).is_none() {
                    self.member_next(walk, child, None);
                }
            }
            if let Some(parent) = self.split_parent(g)
                && self.my_set(g).is_none()
            {
                self.member_next(walk, parent, None);
            }
        }
        if let Some(set) = self.my_set(g) {
            self.member_next(walk, set, None);
        }
        self.member_radius_bonds(walk, g);
        self.member_renormalised(walk, g);
        self.member_offsets(walk, g);
        if self.is_variable_g(g) {
            self.member_cf_list(walk, g);
        } else {
            self.member_geometry_cf_list(walk, g);
        }
    }

    /// The cf list (+344) of the geometry `g` in `DCM2_g_node_data::all_connected` (0x5df9b0, the loop after LABEL_42):
    /// the g node terms (`DCM2_gcf_node`, one for each freedom) of the non-linear e nodes of `DCM_add_g_to_e`. For each
    /// active cf node, `v_hit` (slot 8) gives `true`, and the e node of the cf node goes to [`Self::member_e_node`].
    /// A passive cf node gives nothing. O(e·t) in the e nodes and their terms.
    ///
    /// Measured with `gdb` in the API model of seed 4190: after `DCM_erase_v` removed the variable term of the e node
    /// 44, the subdiagrams of `seek_numerical` (0x648f90) get the e node through the term of the circle, and each
    /// resolve has one row.
    ///
    /// # Panics
    ///
    /// If `g` has active terms in two e nodes: the sequence of their cf nodes is not measured (task N.3).
    fn member_geometry_cf_list(&self, walk: &mut MemberWalk, g: Id<GNode>) {
        let mut equations = self
            .e_nodes
            .iter()
            .filter(|(_, node)| node.terms.iter().any(|t| t.variable == g && !t.passive))
            .map(|(e, _)| e);
        let Some(e) = equations.next() else {
            return;
        };
        assert!(
            equations.next().is_none(),
            "the cf list of a geometry with the terms of two e nodes in collect_members (0xabdff0) comes with task N.3"
        );
        self.member_e_node(walk, e);
    }

    /// `DCM2_set_g_node::all_connected(search, caller)` (slot 36, 0x269640) with `DCM2_subdiagram_data`. O(m) in the
    /// members, plus the walk below each next node.
    ///
    /// 1. `DCM2_g_node::second_visit` (0x269380): a set with the flag of the walk stops. Else the set gets the flag,
    ///    and a result `false` of `g_hit` stops.
    /// 2. `set_members_hit` (slot 19, 0x26a6d0): the owner of the member list (the set) does not have the status 11.
    ///    Then each member, from the head of the member list, gets `next` with no caller bond.
    /// 3. The split children with `child_hit`, and the split parent with `parent_hit` (refer to
    ///    [`Self::member_next`]).
    ///
    /// The function does not read the bonds of the set, its radius bonds, or its cf list.
    fn member_set(&self, walk: &mut MemberWalk, set: Id<GNode>) {
        if !walk.visited.insert(set) || !self.member_g_hit(walk, set) {
            return;
        }
        if self.s_status(set) != STATUS_11 {
            for m in self.set_members(set) {
                self.member_next(walk, m, None);
            }
        }
        if walk.single {
            return;
        }
        let children = self.split_nodes.children.get(&set).cloned().unwrap_or_default();
        for child in children {
            if self.my_set(child).is_none() {
                self.member_next(walk, child, None);
            }
        }
        if let Some(parent) = self.split_parent(set)
            && self.my_set(set).is_none()
        {
            self.member_next(walk, parent, None);
        }
    }

    /// The renormalised steps of `DCM2_g_node_data::all_connected` (0x5df9b0) after `all_con_hr`, with
    /// `DCM2_subdiagram_data`. O(b + r·h) in the bonds, the radius bonds, and the hren lists, plus the walk below each
    /// next node.
    ///
    /// 1. For each bond of the list (+168) from the head, a renormalised d node (slot 82) asks `renormalised_bond_hit`
    ///    (slot 12, 0x26a5f0, [`Self::renormalised_bond_hit`]). A node that it gives gets `next` with no caller bond.
    /// 2. For each active radius bond (the count +16 of the list +176) from the head, slot 159 of the r node gives the
    ///    renormalise r node, or null for a different class. `renormalised_radius_hit` (slot 15, 0x26a070) gives the
    ///    byte +32 of the data (`single` is clear). With `true`, the g node of the radius bond (+120, +8, +24) of the r
    ///    node of the next hren node (+256, +16) gets `next` with no caller bond.
    ///
    /// Measured with `gdb` in the COMSOL model of the seed 839 (step 144, the sixth `resolvable`): the walk goes from
    /// the circle 82 of a split to the circle 78.
    fn member_renormalised(&self, walk: &mut MemberWalk, g: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if !self.split_nodes.renormalised.contains_key(&self.bonds[h].d_node) {
                continue;
            }
            if let Some(next) = self.renormalised_bond_hit(walk, h) {
                self.member_next(walk, next, None);
            }
        }
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return;
        };
        let active = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(active)
        {
            let r = self.radius_bonds[h].r_node;
            let Some(freedom) = self.r_radius_freedom(r) else {
                continue;
            };
            if walk.single {
                continue;
            }
            let hren = &self.radius_freedom_data(freedom).hren;
            let index = hren
                .iter()
                .position(|x| x.r == r)
                .expect("a renormalise r node has its hren node (+256)");
            let next = hren[(index + 1) % hren.len()].r;
            self.member_next(walk, self.radius_bond_owner(next), None);
        }
    }

    /// `DCM2_subdiagram_data::renormalised_bond_hit(h)` (slot 12, 0x26a5f0) of the bond `h` of a renormalised d node.
    /// O(1).
    ///
    /// A single walk (the byte +32 of the data is clear) gives null. Else with the partner p (slot 162) of the d node:
    /// if one of the two is renormalised in a set (`renormalised_in_set`, 0x408710), null. Else for the first bond of
    /// the d node (+120), the g node of the first bond of p, and for the second bond, the g node of the pair (+64) of
    /// the first bond of p.
    fn renormalised_bond_hit(&self, walk: &MemberWalk, h: Id<Bond>) -> Option<Id<GNode>> {
        if walk.single {
            return None;
        }
        let d = self.bonds[h].d_node;
        let partner = self.split_nodes.renormalised.get(&d).map_or(d, |r| r.partner);
        if self.renormalised_in_set(d) || self.renormalised_in_set(partner) {
            return None;
        }
        let first = self.d_nodes[partner].bonds[0];
        let target = if h == self.d_nodes[d].bonds[0] {
            first
        } else {
            self.bonds[first].pair.expect("a bond of a d node has a pair")
        };
        Some(self.bonds[target].g_node)
    }

    /// `DCM2_d_node::renormalised_in_set()` (0x408710): a renormalised d node (slot 82) whose two ends have the same
    /// set (`my_set(false)`). O(1).
    fn renormalised_in_set(&self, d: Id<DNode>) -> bool {
        if !self.split_nodes.renormalised.contains_key(&d) {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let set = self.my_set(self.bonds[h1].g_node);
        set.is_some() && set == self.my_set(self.bonds[h2].g_node)
    }

    /// The cf list (+344) of the variable `g` in `DCM2_g_node_data::all_connected` (0x5df9b0): for each cf node from
    /// the head, `DCM2_subdiagram_data::v_hit` (slot 8, 0x26f0e0), then `next(v_node)` (0x26d8b0) of the owner of the
    /// cf node (+56). O(t) in the cf nodes, plus the walk below each owner.
    ///
    /// `v_hit` gives 0 for a passive cf node (+52 = 1): the active cf nodes ([`Self::active_cfs`]) are the cf nodes
    /// before the passive ones. An e node goes to [`Self::member_e_node`]. A d node (`DCM2_d_node::all_connected`,
    /// 0x3fe1c0) gives `next` of the g node of its first bond (+120) and of its pair. Before that, if the status of
    /// `g` is not 11, `v_hit` pushes the d node onto the flagged nodes at +1096 if it has no flag there, its bonds are
    /// active, and the d node is internal to a set (slot 262) or its two ends are unmovable (slot 94), and its type is
    /// not 46. A new d node then gets `push_parameter_bonds` (0x26f050).
    ///
    /// The cf list of a public variable holds the terms (the newest first) and then the cf node of its d node. The
    /// variable of a chain has the cf node of its d node. The rho variable of a conic has the cf nodes of its e nodes.
    ///
    /// # Panics
    ///
    /// For a d node of the type 25 (the curve length, task B.3), and for `push_parameter_bonds` of a d node with a p node on a bond (task N.3).
    fn member_cf_list(&self, walk: &mut MemberWalk, g: Id<GNode>) {
        if self.g_nodes[g].rho_variable.is_some() {
            // The cf list of the rho variable of a conic holds only the cf nodes of the e nodes of the conic (the rho
            // equations), which [`Self::cf_list`] gives from the newest.
            for (owner, passive) in self.cf_list(g) {
                if let (crate::system::e_node::CfOwner::E(e), false) = (owner, passive) {
                    self.member_e_node(walk, e);
                }
            }
            return;
        }
        let cfs = match self.g_nodes[g].variable.as_ref() {
            Some(chain) if !self.is_public_variable(g) => vec![Cf::Dimension(chain.d_node)],
            _ => self.active_cfs(g),
        };
        for cf in cfs {
            match cf {
                Cf::Equation(e) => self.member_e_node(walk, e),
                Cf::Dimension(d) => {
                    if self.s_status(g) != STATUS_11 {
                        self.member_cf_d_hit(walk, d);
                    }
                    for h in self.d_nodes[d].bonds {
                        self.member_next(walk, self.bonds[h].g_node, None);
                    }
                }
                // `DCM2_r_node::all_connected` (0x93ddc0) gives `next` of the g node of the list of its radius bond
                // (`*(*(r +120) +8) +24`) with no caller bond.
                Cf::Radius(r) => {
                    if self.s_status(g) != STATUS_11 {
                        self.member_cf_r_hit(walk, r);
                    }
                    self.member_next(walk, self.radius_bond_owner(r), None);
                }
            }
        }
    }

    /// The r node branch of `DCM2_subdiagram_data::v_hit` (0x26f0e0) for the cf node of the r node `r` (slot 7,
    /// `an_r_node`, and slot 67, `actual_r_node`, the node itself): with an active radius bond (+120, its +52 is 0),
    /// slot 94 (`unmovable(null)`) of the geometry of the bond. An unmovable geometry pushes `r` onto the flagged
    /// nodes at +1096. The result of `v_hit` is `true`. O(1).
    fn member_cf_r_hit(&self, walk: &mut MemberWalk, r: Id<crate::system::nodes::RNode>) {
        let node = &self.r_nodes[r];
        if !self.radius_bonds[node.bond].passive && self.unmovable(node.g_node) {
            let _ = walk.push_v(VNode::R(r));
        }
    }

    /// The d node branch of `DCM2_subdiagram_data::v_hit` (0x26f0e0) for the cf node of the d node `d`: refer to
    /// [`Self::member_cf_list`]. The result of `v_hit` is `true` in each case of the port, thus the walk goes to the
    /// two ends of `d`. O(1).
    fn member_cf_d_hit(&self, walk: &mut MemberWalk, d: Id<DNode>) {
        if walk.v_flagged.contains(&LocalV::V(VNode::D(d))) {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.bonds[h1].passive || self.bonds[h2].passive {
            return;
        }
        let kind = self.d_nodes[d].kind.0;
        assert!(
            kind != CURVE_LENGTH,
            "the curve length of DCM2_subdiagram_data::v_hit (0x26f0e0) comes with task B.3"
        );
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let push = self.internal_to_set(d) || (self.unmovable(g1) && self.unmovable(g2));
        if push && kind != TYPE_46 && walk.push_v(VNode::D(d)) {
            assert!(
                !self.p_nodes.by_bond.contains_key(&h1) && !self.p_nodes.by_bond.contains_key(&h2),
                "push_parameter_bonds (0x26f050) of a d node with a p node comes with task N.3"
            );
        }
    }

    /// `DCM2_e_node::all_connected(search, null)` (0x458b10) with `DCM2_subdiagram_data`. O(t) in the terms of `e`,
    /// plus the walk below each term.
    ///
    /// An e node with the flag of the walk gives nothing. Else it gets the flag, and `e_hit` (0x26ac60) decides: the
    /// internal status 11 or 0 gives `false`, and else the e node goes onto the flagged nodes at +1096 (the e records),
    /// and the result is `true` if it had no flag there. With `true`, the g node of each term of the stack (+240),
    /// from the top, gets `next` with no caller bond: slot 309 (`variable_g`) of a variable gives the variable, and a
    /// geometry term gives its geometry.
    fn member_e_node(&self, walk: &mut MemberWalk, e: Id<ENode>) {
        if !walk.e_visited.insert(e) {
            return;
        }
        let status = self.e_nodes[e].s_status[status_slot(self.globals.apply_state.0)];
        if status == STATUS_11 || status == STATUS_NONE || !walk.push_flagged(LocalV::E(e)) {
            return;
        }
        let terms: Vec<Id<GNode>> = self.e_nodes[e].terms.iter().map(|t| t.variable).collect();
        for g in terms {
            self.member_next(walk, g, None);
        }
    }

    /// `DCM2_subdiagram_data::g_hit(g)` (0x26dd50). The result is `true` if the walk continues through the bonds of
    /// the node. O(r) in the radius bonds of the node.
    ///
    /// - A node with the status 0 or 11: `true`, and no push.
    /// - An unmovable node (slot 94): push it onto the stack of the fixed neighbours. The result is the byte +237 of
    ///   the object at +64 of the node. That object is the manager globals, thus the byte is the backdoor
    ///   `all_numerical` (`tests/subdiagram_steps.rs` of `dcm-oracle`). With the backdoor, the walk continues through
    ///   the fixed nodes.
    /// - Another node: push it onto the stack of the members if it is not a member of a set (`my_set(false)`, the
    ///   set is the record of the member). Then push the r node of each
    ///   active radius bond (the active count +16 of the list +176), from the head, onto the flagged nodes at +1096.
    ///   The result is `true`.
    ///
    /// A variable g node (slot 310) of a d node (`variable_v`) with `pseudo_fixed` (slot 104,
    /// [`Self::var_para_pseudo_fixed`]), slot 3 (`a_d_node`), and slot 78 (`var_para_d_node`) of its actual d node
    /// goes onto the stack of the fixed neighbours first, and the result is `true`. Slot 78 is `true` only for a
    /// `DCM2_var_para_d_node`. Each other variable that is not unmovable is a member.
    fn member_g_hit(&self, walk: &mut MemberWalk, g: Id<GNode>) -> bool {
        let status = self.s_status(g);
        if status == STATUS_11 || status == STATUS_NONE {
            return true;
        }
        let pseudo_fixed_variable = self.is_var_para_variable(g)
            && matches!(
                self.public_variable(g).dimension,
                Some(VNode::D(d)) if self.var_para_pseudo_fixed(d)
            );
        if pseudo_fixed_variable {
            // The stack of the fixed neighbours gets the node, and the result is slot 78 (`true`).
            walk.fixed.push(g);
            return true;
        }
        if self.unmovable(g) {
            walk.fixed.push(g);
            return self.globals.all_numerical;
        }
        if self.my_set(g).is_none() {
            walk.members.push(g);
        }
        let node = &self.g_nodes[g];
        if let Some(list) = node.radius_bonds {
            let active = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(active)
            {
                walk.push_v(VNode::R(self.radius_bonds[h].r_node));
            }
        }
        true
    }

    /// `DCM2_g_node_data::all_con_hr(search)` (0x5df600) with `DCM2_subdiagram_data`: the radius bonds of a member.
    /// The walk gets no next node and no push. O(r) in the radius bonds of the node.
    ///
    /// The loop goes through all the radius bonds of the list (+176), and slot 5 of the data gets each r node. That
    /// slot is the base `r_hit` (0x269af0): `true` for an active radius bond (+52 is 0). Then an r node with a
    /// variable (+128, `DCM_add_vr`) asks slot 7 (`variable_v_hit`, 0x269c90) with the cf node of the variable
    /// (`cf_of_variable_v`, +528): its passive dword (+52) is 0. With `true`, the variable gets `next` with no caller
    /// bond. Slot 77 of a plain r node is the base `equal_size` (0x287490). Each r node of the port is a plain
    /// `DCM2_r_node` (vtable 0xe0fa80) or a lock r node (the types 32 to 34, vtable 0xe11670). Measured with `gdb`: the
    /// slots 76 and 77 of the two vtables are the same base functions (0x287480 and 0x287490), and a lock has no
    /// variable. `x2_comsol_pattern` walks a LOCK_DIRECTION of a reference line of a 2D pattern here (step 801, the
    /// abort count 2643).
    fn member_radius_bonds(&self, walk: &mut MemberWalk, g: Id<GNode>) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
            if self.radius_bonds[h].passive {
                continue;
            }
            let r = self.radius_bonds[h].r_node;
            if let Some(v) = self.r_nodes[r].variable
                && !self.dimension_cf_passive(v)
            {
                self.member_next(walk, v, None);
            }
        }
    }

    /// `DCM2_g_node_data::all_con_hn(search, arriving)` (0x5df770): for each bond of the node from the head, except
    /// the arriving bond, ask `d_hit`. If it is true, visit the node of the other bond. O(b) for the b bonds, plus the
    /// walk below each neighbour.
    ///
    /// The slice skips these tests: the node is not in a scalable set, the d node is not an internal equal dimension,
    /// and its slot 262 (+2096) is false.
    ///
    /// After the visit of the other node, a d node with a variable (the cf node +128) asks `variable_v_hit` (slot 7,
    /// 0x269c90): the passive dword (+52) of the cf node is 0. Then the variable g node (slot 309 of the g node of the
    /// cf node) gets `next` with no caller bond.
    fn member_bonds(&self, walk: &mut MemberWalk, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == arriving || !self.member_d_hit(walk, h) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if other != g {
                self.member_next(walk, other, Some(pair));
            } else if self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH && !self.use_t_nodes(self.partition_of(g)) {
                // A d node with its two ends on the node gives no partner. Slot 305 (`solve_object`) of a curve length
                // d node with no t nodes gets `next` with a null caller bond.
                self.member_next(walk, self.curve_length_solve_object(d), None);
            }
            if let Some(v) = self.v_variable_g(VNode::D(d)) {
                if !self.dimension_cf_passive(v) {
                    self.member_next(walk, v, None);
                }
            } else if self.an_internal_equal_dimension(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal distance of an EQUAL_DISTANCE has its equal size (slot 77)");
                self.member_equal_size(walk, size, None);
            }
        }
    }

    /// `DCM2_equal_size::all_connected(search, caller)` (0x269950) with `DCM2_subdiagram_data`. The walk gets to an
    /// equal size from an internal equal dimension (LABEL_19 of `all_con_hn`: slot 77 gives the equal size, slot 76
    /// the hes node as the caller), or through `next` (slot 36 of the size, for a seed or a bond of the size, with
    /// the bond `arriving`). O(h + b + r) in the hes nodes, the bonds, and the radius bonds of the equal size, plus
    /// the walk below them.
    ///
    /// 1. `second_visit` (0x269860): an equal size with the flag of the walk stops (slot 22, `flag_equal_size`, is
    ///    the base function). Else it gets the flag. The hes caller goes to `hes_hit` (0x26a080), which calls `g_hit`
    ///    of the g node of the hes node, the equal size. Each other caller goes to `g_hit` of the size. With `false`,
    ///    the equal size gives nothing.
    /// 2. For each hes node of the list (+528) from the head, slot 17 (0x269ae0) gives `true`, also for a passive
    ///    hes node. The g nodes of the two bonds of its d node get `next` with no caller bond.
    /// 3. `all_con_hn` (with the caller, which is a bond only through `next`) and `all_con_hr` of the node data of
    ///    the equal size.
    ///
    /// Measured with `gdb` in the generated `wide` model 17538 (the `re_evaluate` after the freeze of the line 6): a
    /// walk of `seek_numerical` from the size of the application goes through its EQUAL to the point 4.
    fn member_equal_size(&self, walk: &mut MemberWalk, size: Id<GNode>, arriving: Option<Id<Bond>>) {
        if !walk.visited.insert(size) || !self.member_g_hit(walk, size) {
            return;
        }
        let hes = self.equal_size(size).hes.clone();
        for d in hes {
            for h in self.d_nodes[d].bonds {
                self.member_next(walk, self.bonds[h].g_node, None);
            }
        }
        self.member_bonds(walk, size, arriving);
        self.member_radius_bonds(walk, size);
    }

    /// `DCM2_subdiagram_data::d_hit(h)` (0x26c900). The result is `true` if the walk continues to the other node of
    /// the bond. O(1).
    ///
    /// The result is `false` for a passive bond or a passive pair, if the node of the bond has the status 0 or 11, if
    /// the d node has the bit 2 at +296, or if the node of the bond has the status 1 and the other node the status 11.
    /// Else, if the other node is unmovable, or has no flag of the walk, or if `h` is the first bond of the d node
    /// (+120): a renormalised d node (slot 82) goes onto the flagged nodes at +3248, and each other d node onto the
    /// flagged nodes at +1096, except a d node of the type 46 with a variable (+128) between two unmovable nodes. The
    /// result is then `true`. The test of slot 262 (`internal_to_set`) for a d node with no variable acts only for a
    /// set whose slot 111 is not the base `a_non_rigid_set`, thus not for a `DCM2_set_g_node`: in a scalable set, a d
    /// node that is not a scaling bond (slot 368, [`System::set_scaling_bond`]) gives `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`System::set_scaling_bond`].
    fn member_d_hit(&self, walk: &mut MemberWalk, h: Id<Bond>) -> bool {
        let bond = &self.bonds[h];
        let pair = bond.pair.expect("a bond of a d node has a pair");
        if bond.passive || self.bonds[pair].passive {
            return false;
        }
        let status = self.s_status(bond.g_node);
        if status == STATUS_11 || status == STATUS_NONE {
            return false;
        }
        let d = bond.d_node;
        if self.d_nodes[d].flags & D_FLAG_NO_SUBDIAGRAM != 0 {
            return false;
        }
        // Slot 262 (`internal_to_set`, 0x404ad0) of a d node with no variable: the two graph nodes are one set. Slot
        // 111 of a `DCM2_set_g_node` is the base `a_non_rigid_set` (0x270bb0), which the test skips. A scalable set
        // (slot 111 is `DCM2_non_rigid_set::a_non_rigid_set`, 0x2777e0) gives its slot 368 (`scaling_bond`) through
        // slot 228 (`set_gnode`, 0x2777c0, the set itself): a d node that is not a scaling bond stops the walk.
        let graph = self.graph_node(bond.g_node);
        if self.v_variable_g(VNode::D(d)).is_none()
            && self.d_nodes[d].kind.0 != 46
            && graph == self.graph_node(self.bonds[pair].g_node)
            && self.is_app_set(graph)
            && self.app_set_data(graph).kind != SetKind::Rigid
            && !self.set_scaling_bond(graph, d)
        {
            return false;
        }
        let other = self.bonds[pair].g_node;
        if status == 1 && self.s_status(other) == STATUS_11 {
            return false;
        }
        if self.unmovable(other) || !walk.visited.contains(&other) || h == self.d_nodes[d].bonds[0] {
            // Slot 82 (+656): a renormalised d node (0x3fe3a0 gives 1) goes to the flagged nodes at +3248, and no v
            // record. Measured with `gdb` in `g1_zero_triangle_class_test`: the two PERPENDICULARs of the line 6 and
            // its split child to the two internal lines give `true` in `d_hit` and have no v record.
            if self.split_nodes.renormalised.contains_key(&d) {
                if walk.renormalised_flagged.insert(d) {
                    walk.renormalised.push(d);
                }
                return true;
            }
            let variable = self.v_variable_g(VNode::D(d)).is_some();
            let both_unmovable = self.unmovable(bond.g_node) && self.unmovable(other);
            if !(both_unmovable && variable && self.d_nodes[d].kind.0 == 46) {
                walk.push_v(VNode::D(d));
            }
        }
        true
    }

    /// `DCM2_subdiagram::estimate_size()` (0xac2a30): the box of the members and of the fixed neighbours, the sizes
    /// ([`subdiagram_size`]), and the derivative scales. O(n) in the records.
    ///
    /// 1. The box starts unset, and +192 becomes `false`.
    /// 2. Each member that is not a line goes to `box_geometry_except_lines`. Each fixed neighbour also goes to it,
    ///    except a circle (types 2 and 12) in the diagnostic mode, which `box_something_to_do_with_circles`
    ///    (0xac2320) boxes. A record with none of the type bits 0xA703800 sets +192.
    /// 3. If +192 is set and the count of the boxed geometries is 1 or less, the lines and their intersections go
    ///    into the box. If +192 is clear, each record with slot 310 goes into the box.
    /// 4. The tail gives the sizes and the scales.
    ///
    /// `DCM2_temp_view_model_mode` changes the transform state only if the manager globals byte +19 ("use best code")
    /// is set. Without the byte, the box reads the positions in the state of the caller. With the byte, the mode is
    /// 0 (the state 11), or 7 (the state 0) for a last chance (slot 14, `is_last_chance`), and the old state comes
    /// back at the end. The manager globals bytes +28 and +31 are 0 in the port, thus the mode 6 and the state 7 do
    /// not occur.
    ///
    /// # Panics
    ///
    /// For a fixed circle in the diagnostic mode, and the panics of `box_geometry_except_lines`: a set and a
    /// parametric geometry.
    pub fn estimate_size_in_view_mode(&mut self, s: &mut Subdiagram) {
        if !self.globals.use_best_code {
            self.estimate_size(s);
            return;
        }
        // The mode 6 needs the manager globals byte +31, which is 0 in the port (refer to `move_to_set`).
        let mode = if s.last_chance { 7 } else { 0 };
        let old = self.globals.apply_state;
        self.globals.apply_state =
            crate::model::view::view_state(crate::model::view::ViewModelMode(mode), old, false, 0);
        self.estimate_size_in_state(s);
        self.globals.apply_state = old;
    }

    /// The body of [`Self::estimate_size_in_view_mode`] without "use best code": the box reads the positions in the
    /// transform state of the caller. O(n) in the records.
    ///
    /// # Panics
    ///
    /// With "use best code" (the caller must use [`Self::estimate_size_in_view_mode`]), and as
    /// [`Self::estimate_size_in_view_mode`].
    pub fn estimate_size(&self, s: &mut Subdiagram) {
        assert!(
            !self.globals.use_best_code,
            "estimate_size (0xac2a30) with \"use best code\" changes the view model mode: use \
             estimate_size_in_view_mode"
        );
        self.estimate_size_in_state(s);
    }

    /// The box, the sizes, and the scales of [`Self::estimate_size_in_view_mode`] in the present transform state.
    /// O(n) in the records.
    fn estimate_size_in_state(&self, s: &mut Subdiagram) {
        let mut bbox = Box2::UNSET;
        s.flag_192 = false;
        let mut boxed = 0;
        for r in &s.g {
            let geometry = self.geometry(r.node);
            if geometry.type_bit & BOX_TYPE_BITS == 0 {
                s.flag_192 = true;
            }
            if geometry.kind != LINE {
                self.box_except_lines(s, r.node, &mut bbox, &mut boxed, None);
            }
        }
        for r in &s.fixed {
            let geometry = self.geometry(r.node);
            if geometry.type_bit & BOX_TYPE_BITS == 0 {
                s.flag_192 = true;
            }
            if s.diagnostic && is_circle_type(geometry.kind) {
                continue;
            }
            self.box_except_lines(s, r.node, &mut bbox, &mut boxed, None);
        }
        self.box_fixed_circles(s, &mut bbox, &mut boxed);
        if !s.flag_192 {
            // The decompiled lines 115 to 129: each member, then each fixed neighbour, that is a variable g node (slot
            // 310, `variable_g`) goes to `DCM2_gm_box(geometry, box, true)` (0x5bf330). Its case 13 adds the point
            // (v, v) and then (−v, −v), with v = `DCM2_scalar_freedom::value(true)`. Then LABEL_30, with no line step.
            for r in s.g.iter().chain(&s.fixed) {
                if self.is_variable_g(r.node) {
                    let v = self.variable_g_value_in(r.node, self.globals.apply_state);
                    let point = Vec2::new(v, v);
                    bbox.add(point);
                    bbox.add(point * -1.0);
                }
            }
        } else if boxed <= 1 {
            self.box_lines_and_intersections(s, &mut bbox);
        }
        let r = &self.globals.resolutions;
        let size = subdiagram_size(r, self.globals.linear_accuracy, bbox);
        s.scales = DerivativeScales::of_size(size.size);
        s.size = Some(size);
    }

    /// `DCM2_subdiagram::box_something_to_do_with_circles(box, flagged, count)` (0xac2320): in the diagnostic mode, the
    /// fixed circles (the types 2 and 12) go into the box after the other records. O(n log n + c·b) in the fixed
    /// records, the circles, and their bonds.
    ///
    /// 1. The fixed circles go onto the front of a deque, thus the last fixed circle is first. Each one gives its
    ///    index and its radius (slot 54, `circle_radius(true)`). `D3U_sort2` ([`d3u::sort::sort2`], a heap sort that
    ///    is not stable) sorts the indices by the radii.
    /// 2. For each circle in the sequence of the sort, with S the largest side of the box and r the radius (read
    ///    again): S ≤ 0.0 or r ≤ 10.0·S (two `comisd` with `jbe`, 0xac2610 and 0xac2626) gives
    ///    `box_geometry_except_lines`. Else [`Self::box_large_circle`] adds the points of its bonds. With no point,
    ///    the circle goes to `box_geometry_except_lines`, else the count increases by 1.
    ///
    /// The test of the type bits (+192) of the fixed records is the same as in the caller. Measured with `gdb` in
    /// `x2_comsol_params` (step 130): the local subdiagram of the point 9 has the fixed circle 12 with the radius 0.3,
    /// and the box of the point 9 and the point 6.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::box_large_circle`].
    fn box_fixed_circles(&self, s: &Subdiagram, bbox: &mut Box2, boxed: &mut i32) {
        if !s.diagnostic {
            return;
        }
        let circles: Vec<Id<GNode>> = (s.fixed.iter().rev())
            .filter(|r| is_circle_type(self.geometry(r.node).kind))
            .map(|r| r.node)
            .collect();
        let radii: Vec<f64> = circles.iter().map(|&c| self.circle_radius(c, true)).collect();
        let mut order: Vec<i32> = (0..).take(circles.len()).collect();
        d3u::sort::sort2(&mut order, &radii);
        for i in order {
            let c = circles[usize::try_from(i).expect("D3U_sort2 keeps the indices")];
            let side = bbox.max_side();
            let radius = self.circle_radius(c, true);
            let normal = crate::branch::jbe(side, 0.0) || crate::branch::jbe(radius, 10.0 * side);
            if !normal && self.box_large_circle(s, c, bbox) {
                *boxed += 1;
            } else {
                self.box_except_lines(s, c, bbox, boxed, None);
            }
        }
    }

    /// The box of a large fixed circle in `box_something_to_do_with_circles` (0xac2630 thru 0xac2800). The result is
    /// `true` if the function added a point. O(b) in the bonds of `c`.
    ///
    /// Each bond h of `c` (the list +168, from the head) whose d node is flagged (a d node of a v record) and has the
    /// effective type 0 (slot 155):
    ///
    /// - `DCM2_dimension_data::dimension_vector(c)` (0x384700): the help point of the end of `c` goes into the box.
    /// - Else, with x the centre of `c` (slot 53) and P the partner of h: q1 = `DCM2_gm_projected_point(x, P)` and q2
    ///   = `DCM2_gm_projected_point(q1, c)`. If the two projections succeed, `DCM2_gm_turning_point(c, q2, P, q1)`
    ///   (0x5cf0e0) writes two new help points, and the vector of the first one (`vector(true)`) goes into the box.
    ///
    /// # Panics
    ///
    /// For the panics of `gm_projected_point` (an ellipse partner) and of the turning point (a partner that is not a
    /// point, a line, or a circle).
    fn box_large_circle(&self, s: &Subdiagram, c: Id<GNode>, bbox: &mut Box2) -> bool {
        use crate::measure::dimension_points::{HelpVector, gm_projected_point};
        let globals = self.bond_globals();
        let view = &globals.view;
        let mut added = false;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[c].bonds) {
            let d = self.bonds[h].d_node;
            let flagged = s.v.iter().any(|v| v.node == VNode::D(d));
            if !flagged || crate::measure::residual::effective_type(self.d_nodes[d].kind).0 != 0 {
                continue;
            }
            let ends = self.d_nodes[d].bonds.map(|x| self.bonds[x].g_node);
            if let Some(v) = self.dimension_vector(d, c, ends) {
                bbox.add(v);
                added = true;
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let (circle, partner) = (self.bond_geometry(c), self.bond_geometry(self.bonds[pair].g_node));
            let centre = circle.value(view);
            let (q1, failed) = gm_projected_point(centre, &partner, &globals);
            if failed {
                continue;
            }
            let (q2, failed) = gm_projected_point(q1, &circle, &globals);
            if failed {
                continue;
            }
            let (mut hc, mut hp) = (HelpVector::default(), HelpVector::default());
            hc.new_vector(q2);
            hp.new_vector(q1);
            let (mut out_c, mut out_p) = (HelpVector::default(), HelpVector::default());
            crate::measure::help_root::help_turning_point(
                &circle,
                &hc,
                &partner,
                &hp,
                &mut out_c,
                &mut out_p,
                view,
                globals.linear,
                globals.circle_help_points,
            );
            bbox.add(out_c.vector(view.state, true));
            added = true;
        }
        added
    }

    /// Step 3 of [`Self::estimate_size`] (0xac2a30, decompiled lines 84 thru 172) with +192 set and one boxed geometry
    /// or less. O(n) in the records.
    ///
    /// 1. Each line of the members, then each line of the fixed neighbours, goes into the box (`DCM2_gm_box`, the base
    ///    point of slot 51).
    /// 2. The records in the sequence fixed[n − 1], …, fixed[0], member[0], …, member[m − 1] make pairs of neighbours.
    ///    For each pair of two lines, the intersection (`DCM2_lines_intersect`) goes into the box.
    ///
    /// The port has `DCM2_lines_intersect` as [`lines_intersect`] (an interpretation of the original).
    fn box_lines_and_intersections(&self, s: &Subdiagram, bbox: &mut Box2) {
        let line = |g: Id<GNode>| self.geometry(g).kind == LINE;
        for r in s.g.iter().chain(&s.fixed) {
            if line(r.node) {
                self.box_node(r.node, bbox);
            }
        }
        let sequence: Vec<Id<GNode>> = s.fixed.iter().rev().chain(&s.g).map(|r| r.node).collect();
        let angular = self.globals.resolutions.angular;
        // The base point (slot 51) and the direction (slot 52) of a line in the state of the caller. The constructor
        // `DCM2_ray_2d(geometry, bool)` (0x567000) of `DCM2_lines_intersect` reads slot 169 and then slot 172: two
        // callbacks for a part child (measured with `gdb` in the CAD model of the seed 6551).
        let ray = |g: Id<GNode>| match self.read_value(g) {
            Some(GeometryValue::Line { point, direction }) => {
                self.record_line_reads(g, &[LineRead::Point, LineRead::Direction]);
                (self.transformed_position(g, point), self.line_direction(g, direction))
            }
            other => panic!("a line of estimate_size (0xac2a30) has the value {other:?}"),
        };
        for pair in sequence.windows(2) {
            if !line(pair[0]) || !line(pair[1]) {
                continue;
            }
            let ((qa, da), (qb, db)) = (ray(pair[0]), ray(pair[1]));
            if let Some(x) = lines_intersect(qa, da, qb, db, angular) {
                bbox.add(x);
            }
        }
    }

    /// `DCM2_subdiagram::process_members(null)` (0xaa7a30) for the slice. The result is the byte +357. O(n + m) in
    /// the records.
    ///
    /// 1. The function sets +357. With the constructor flag (+176), the loop of the v records stops at the first
    ///    record with slot 7 (`an_r_node`, 0xb85550) true and slot 82 of its r node (slot 67, `actual_r_node`) true.
    ///    That record clears +357. Slot 7 of a d node is false: `actual_r_node` of a d node (0xb85430) is null. Slot
    ///    82 of a plain `DCM2_r_node` (0x93dd40) gives 0, and each r node of the port is a plain r node. Thus no
    ///    record clears +357 (measured in `o4_tangent_circles`: the v records 10, 15, and 11 give +357 = 1).
    /// 2. A member of type 24 (the hub of a PGM loop dimension) whose loop constrains an offset
    ///    ([`System::hub_constrains_offset`]) sets +365 ([`Subdiagram::offset_loops`]). An equal size member (slot
    ///    267) that does not have the d nodes of all its active hes nodes in the subdiagram leaves the g records and
    ///    clears +357 ([`Self::remove_partial_equal_size_members`]).
    /// 3. With renormalised d nodes (+96), `process_renormalised` keeps some of them and makes v records of the others,
    ///    and +357 becomes 0.
    /// 4. Without the constructor flag, +357 becomes 1 again.
    #[must_use]
    pub fn process_members(&self, s: &mut Subdiagram) -> bool {
        let hub = |g| self.geometry(g).kind == crate::model::kinds::GeometryKind::PGM_LOOP_HUB_NODE;
        if s.g.iter().any(|r| hub(r.node) && self.hub_constrains_offset(r.node)) {
            s.offset_loops = true;
        }
        let mut flag_357 = !self.remove_partial_equal_size_members(s);
        if !s.renormalised.is_empty() {
            self.process_renormalised(s);
            flag_357 = false;
        }
        flag_357 || !s.single
    }

    /// The step 3 of `process_members` (0xaa7a30): the renormalised d nodes (+96) that stay, and the d nodes that
    /// become v records. O(r + m) in the renormalised d nodes and the v records.
    ///
    /// Each renormalised d node gets a flag. Then for each one, in the order of the array, with its partner p (slot
    /// 162, `renormalise_partner`):
    ///
    /// - If p has the flag, the d node stays, unless a node of the ends of the two d nodes is in a set (`my_set`).
    /// - Else the d node stays if the two ends of p are fixed (+140 is 0) and the constructor flag (+176) is clear.
    ///
    /// A d node that does not stay loses its flag (thus a later partner test sees no flag) and goes onto a stack. The
    /// array keeps the d nodes with the flag, in their order, and the v records get one new record for each d node of
    /// the stack, from the last push.
    fn process_renormalised(&self, s: &mut Subdiagram) {
        let mut flagged: HashSet<Id<DNode>> = s.renormalised.iter().copied().collect();
        let mut moved = Vec::new();
        for &d in &s.renormalised {
            let partner = self.split_nodes.renormalised.get(&d).map_or(d, |r| r.partner);
            let stays = if flagged.contains(&partner) {
                self.d_ends(d)
                    .into_iter()
                    .chain(self.d_ends(partner))
                    .all(|g| self.my_set(g).is_none())
            } else {
                let [a, b] = self.d_ends(partner);
                self.g_nodes[a].fixed == FixedState::FIXED && self.g_nodes[b].fixed == FixedState::FIXED && !s.single
            };
            if !stays {
                flagged.remove(&d);
                moved.push(d);
            }
        }
        s.renormalised.retain(|d| flagged.contains(d));
        s.v.extend(moved.iter().rev().map(|&d| NumericV::new(VNode::D(d))));
    }

    /// `DCM2_subdiagram::move_to_list(list)` (0xaaa000): each member, from the record 0, goes to the head of `list`
    /// (slot 160, `move_to_list(list, null)`). Then each fixed neighbour that is not unmovable (slot 94) goes to the
    /// head of `list`. The result is `true` if a node moved. O(n) in the records.
    pub fn subdiagram_move_to_list(&mut self, s: &Subdiagram, list: Id<NodeList<GNode>>) -> bool {
        let mut moved = false;
        for r in &s.g {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, r.node, Some(list), None);
            moved = true;
        }
        for r in &s.fixed {
            if !self.unmovable(r.node) {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, r.node, Some(list), None);
                moved = true;
            }
        }
        moved
    }

    /// `DCM2_subdiagram::box_geometry_except_lines(g, flagged, box, count, parametric)` (0xabcff0): a geometry of the
    /// types of [`BOXED_TYPES`] adds `DCM2_gm_box(geometry, box, true)` and increments the count. A parametric
    /// geometry ([`PARAMETRIC_TYPES`]) increments the second count (a5), if the caller gives one, and goes to
    /// [`Self::box_parametric`]. Only `update_number_size` (0xabd160) gives the second count. A line adds nothing.
    ///
    /// Slot 304 (`a_copy_g_node`) of a plain `DCM2_g_node` gives 0 (0x31d7c0), thus `box_copy_parametric` (0xaa8f00)
    /// runs only for a copy node, which stops by name (task C.1kj). The flagged d nodes of the callers are the d nodes of the v
    /// records (slot 65, `actual_d_node`, of each record with slot 3, `a_d_node`).
    ///
    /// A set (the type bits 0x4000380) first boxes each of its members (slot 26) with this function. The types of a set
    /// are not in the two masks, thus the set itself adds nothing.
    ///
    /// # Panics
    ///
    /// For a set in the solving mode 5 (`box_set_perpendicular_line_intersections`) and for the panics of
    /// [`Self::box_parametric`].
    pub(super) fn box_except_lines(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        bbox: &mut Box2,
        boxed: &mut i32,
        parametric: Option<&mut i32>,
    ) {
        let geometry = self.geometry(g);
        let mut parametric = parametric;
        if geometry.type_bit & SET_TYPE_BITS != 0 {
            for member in self.set_members(g) {
                self.box_except_lines(s, member, bbox, boxed, parametric.as_deref_mut());
            }
            assert!(
                self.partitions[self.subdiagram_partition(s)].mode != 5,
                "box_set_perpendicular_line_intersections (0xabcff0) of the solving mode 5 comes with task N.3"
            );
        }
        let Ok(kind) = u32::try_from(geometry.kind.0) else {
            return;
        };
        if kind > 21 {
            return;
        }
        let bit = 1_u64 << kind;
        if bit & PARAMETRIC_TYPES != 0 {
            if let Some(count) = parametric {
                *count += 1;
            }
            assert!(
                self.g_nodes[g].copy_of.is_none(),
                "DCM2_subdiagram::box_copy_parametric (0xaa8f00) of a copy node comes with task C.1kj"
            );
            self.box_parametric(s, g, bbox);
        } else if bit & BOXED_TYPES != 0 {
            *boxed += 1;
            self.box_node(g, bbox);
        }
    }

    /// `DCM2_subdiagram::box_parametric(g, flagged, box)` (0xaa9020): the help points of the bonds of a parametric
    /// geometry go into the box. O(b) in the bonds of `g`.
    ///
    /// For each bond h of `g` (the list +168, from the head), the dimension end of h (`DCM2_h_node::dim_end`,
    /// 0x61dc70: the end 0 if h is the first bond of its d node, else the end 1) must have a help object (+24):
    ///
    /// 1. If the d node of h has a numeric v record (slot 103, `numeric_v`: the pointer +136 of the v node, which is
    ///    set only between `init_numerics` and `reset_flags`, [`Subdiagram::numerics`]), slot 3 of the help object
    ///    (`vector(true)`) goes into the box. Measured with `gdb` in a hand-made session of an EQUAL_FIRST_DERIVATIVE
    ///    of a spline and an ellipse: `estimate_size` adds no help point of the internal d node of the spline, and
    ///    the box of `derivatives` (0xabd360) adds it.
    /// 2. Else, if the d node is flagged and the offset base of `g` (slot 13 of the node data +120, `offset_base`) is
    ///    not `g`, the point of the offset base at slot 4 of the help object (`parameter(true)`) goes into the box. The
    ///    flagged d nodes are the d nodes of the v records, thus the step 2 needs a d node of a v record outside the
    ///    numerics. The base of a node that is not an offset (`DCM2_g_node_data::offset_base`, 0x2813f0) is `g`, thus
    ///    only an offset node adds a point here: the point of the spline base (slot 61 with `true` and the side 2).
    ///
    /// The help parameter of a spline gives `DCM2_help_parameter::vector(true)` (0x61c2d0): the point of the spline
    /// ([`System::spline_point`]) at the parameter of `vector`, which in the apply states 6 and 9 does not subtract
    /// the parameter of slot 0 (`vector_parameter`). A help vector gives `DCM2_help_vector::vector(true)`.
    ///
    /// # Panics
    ///
    /// For a help parameter of a geometry that is not a spline (the evaluators of the types 4, 6, 18, 20, and 21, task
    /// B.3).
    fn box_parametric(&self, s: &Subdiagram, g: Id<GNode>, bbox: &mut Box2) {
        let state = self.globals.apply_state;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            let end = usize::from(node.bonds[0] != h);
            let (parameter, vector) = (&node.data.parameters[end], &node.data.vectors[end]);
            let flagged = s.v.iter().any(|v| v.node == VNode::D(d));
            if (parameter.is_none() && vector.is_none()) || !flagged {
                continue;
            }
            if !s.numerics {
                // The step 2: a flagged d node with no numeric v record on an offset node. The point of the base of
                // the offset tree at `parameter(true)` of the help object (slot 4) goes into the box (slot 61 of the
                // geometry of the base with `true` and the side 2).
                let base = self.offset_root(g);
                if base == g {
                    continue;
                }
                let Some(p) = parameter else {
                    panic!(
                        "slot 4 of a help vector of an offset node in box_parametric (0xaa9020) comes with task C.1ow"
                    )
                };
                assert!(
                    self.geometry(base).kind == GeometryKind::SPLINE,
                    "slot 61 of the base of the geometry type {} of an offset node in box_parametric (0xaa9020) comes \
                     with task B.3",
                    self.geometry(base).kind.0
                );
                bbox.add(self.spline_point(base, p.help.parameter(state, true)));
                continue;
            }
            let point = if let Some(p) = parameter {
                assert!(
                    self.geometry(g).kind == GeometryKind::SPLINE,
                    "DCM2_help_parameter::vector (0x61c2d0) of the geometry type {} in box_parametric (0xaa9020) comes \
                     with task B.3",
                    self.geometry(g).kind.0
                );
                self.spline_point(g, p.help.vector_parameter(state, true))
            } else if let Some(v) = vector {
                v.vector(state, true)
            } else {
                continue;
            };
            bbox.add(point);
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::system::nodes::RNode;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// A subdiagram of the point 1 at (0, 0) and the point 2 at (1, 0), with the fixed circle 3 of the radius `r` at
    /// (0.5, 0).
    fn points_and_fixed_circle(r: f64) -> (System<TestApp>, Subdiagram) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Circle([0.5, 0.0], r));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let p2 = s.add_g(AppPtr::from_addr(2)).expect("point 2");
        let c = s.add_g(AppPtr::from_addr(3)).expect("circle 3");
        s.fix(c);
        let mut sub = Subdiagram::new(p1, true);
        sub.g = vec![NumericG::new(p1), NumericG::new(p2)];
        sub.fixed = vec![NumericG::new(c)];
        (s, sub)
    }

    /// In the diagnostic mode, a fixed circle with a radius of not more than 10 times the side of the box goes into
    /// the box after the other records: the size is the same as out of the diagnostic mode.
    #[test]
    fn a_small_fixed_circle_of_the_diagnostic_mode_gets_the_normal_box() {
        let (s, mut sub) = points_and_fixed_circle(0.3);
        s.estimate_size(&mut sub);
        let normal = sub.size;
        sub.diagnostic = true;
        s.estimate_size(&mut sub);
        assert_eq!(sub.size, normal);
        assert!(normal.is_some());
    }

    /// With "use best code", the box reads the positions in the state of the view model mode 0, and the old state
    /// comes back. The geometries of the test have no transform, thus the size does not change.
    #[test]
    fn the_view_model_mode_of_the_best_code_keeps_the_state_of_the_caller() {
        let (mut s, mut sub) = points_and_fixed_circle(0.3);
        s.estimate_size(&mut sub);
        let normal = sub.size;
        s.globals.use_best_code = true;
        let state = s.globals.apply_state;
        s.estimate_size_in_view_mode(&mut sub);
        assert_eq!(s.globals.apply_state, state);
        assert_eq!(sub.size, normal);
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.estimate_size(&mut sub)));
        assert!(
            result.is_err(),
            "estimate_size needs the view model mode with the best code"
        );
    }

    /// A fixed circle with a radius of more than 10 times the side of the box and no flagged bond adds no point of a
    /// bond, thus it gets the normal box.
    #[test]
    fn a_large_fixed_circle_with_no_flagged_bond_gets_the_normal_box() {
        let (s, mut sub) = points_and_fixed_circle(100.0);
        s.estimate_size(&mut sub);
        let normal = sub.size;
        sub.diagnostic = true;
        s.estimate_size(&mut sub);
        assert_eq!(sub.size, normal);
    }

    /// Two fixed circles of the diagnostic mode go into the box in the sequence of their radii. The box adds points,
    /// thus the sequence does not change the size.
    #[test]
    fn two_fixed_circles_of_the_diagnostic_mode_get_their_boxes() {
        let (mut s, mut sub) = points_and_fixed_circle(0.3);
        s.app.shapes.insert(4, Shape::Circle([2.0, 0.0], 0.2));
        let c4 = s.add_g(AppPtr::from_addr(4)).expect("circle 4");
        s.fix(c4);
        sub.fixed.push(NumericG::new(c4));
        s.estimate_size(&mut sub);
        let normal = sub.size;
        sub.diagnostic = true;
        s.estimate_size(&mut sub);
        assert_eq!(sub.size, normal);
    }

    /// A free circle with a g node term in a non-linear equation, after the preparation: the walk of `collect_members`
    /// from the circle gets the e node through the cf list of the circle, and the equation row is a row of the list.
    #[test]
    fn the_walk_of_a_geometry_gets_the_e_node_of_its_term() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.equations.insert(9, (1, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("circle 1");
        let e = s.add_e(AppPtr::from_addr(9)).expect("a non-linear equation");
        assert_eq!(s.add_g_to_e(AppPtr::NULL, e, c), 1);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let mut sub = Subdiagram::new(c, false);
        s.collect_members(&mut sub);
        assert_eq!(sub.g.iter().map(|r| r.node).collect::<Vec<_>>(), [c]);
        assert_eq!(sub.equations, [e]);
        assert!(sub.row_list_empty(), "no row before process_for_resolve");
        sub.nl_rows.push(0);
        assert!(!sub.row_list_empty(), "an equation row is a row of the list +304");
    }

    /// The model of `n3_angle_lines_numerical_free` after the preparation, with the backdoor `all_numerical`: the fixed
    /// line 1, the line 2, the point 3, and the fixed point 4.
    pub(crate) fn free_angle_lines() -> (System<TestApp>, [Id<GNode>; 4], Vec<Id<DNode>>) {
        let (mut s, g, d) = free_angle_lines_without_backdoor();
        s.globals.all_numerical = true;
        (s, g, d)
    }

    /// The model of [`free_angle_lines`] without the backdoor.
    fn free_angle_lines_without_backdoor() -> (System<TestApp>, [Id<GNode>; 4], Vec<Id<DNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([1.0, 1.0], [0.8, 0.6])),
            (3, Shape::Point([1.0, 1.0])),
            (4, Shape::Point([0.0, 0.0])),
        ]);
        let dims = [
            (10, DType::Angle, 0.5, 1, 2),
            (11, DType::Coincident, 0.0, 3, 2),
            (12, DType::Distance, 2.0, 3, 1),
            (14, DType::Distance, 3.0, 4, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = dims
            .iter()
            .map(|&(a, _, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        (s, [g[0], g[1], g[2], g[3]], d)
    }

    #[test]
    fn the_members_of_the_free_angle_lines() {
        let (s, [l1, l2, p3, p4], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let g: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        let fixed: Vec<Id<GNode>> = sub.fixed.iter().map(|r| r.node).collect();
        let v: Vec<VNode> = sub.v.iter().map(|r| r.node).collect();
        // The free nodes are the members, and the fixed nodes are the neighbours. Each of the four d nodes occurs one
        // time.
        assert_eq!(g.len(), 2);
        assert!(g.contains(&l2) && g.contains(&p3));
        assert_eq!(fixed.len(), 2);
        assert!(fixed.contains(&l1) && fixed.contains(&p4));
        assert_eq!(v.len(), 4);
        assert!(d.iter().all(|&x| v.contains(&VNode::D(x))));
        // The seed is the first visit, thus it is the last member.
        assert_eq!(g[1], l2);
        assert!(sub.renormalised.is_empty());
    }

    /// The variable of the distance 12 (from the point 3 to the fixed line 1) is a member after the point 3, and its
    /// cf list gives the distance again, which has its flag.
    #[test]
    fn the_variable_of_a_distance_is_a_member() {
        let (mut s, [l1, l2, p3, p4], d) = free_angle_lines();
        let v = s.add_dimension_variable(AppPtr::from_addr(20), d[2]);
        s.g_nodes[v].s_status = s.g_nodes[p3].s_status;
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let g: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        assert_eq!(g, vec![v, p3, l2], "the pushes are l2, p3, and the variable");
        let fixed: Vec<Id<GNode>> = sub.fixed.iter().map(|r| r.node).collect();
        assert!(fixed.contains(&l1) && fixed.contains(&p4));
        assert_eq!(sub.v.len(), 4);
        assert!(sub.equations.is_empty());
    }

    /// The points 3 (1, 1) and 4 (0, 0) give the box. The lines add nothing.
    #[test]
    fn the_size_comes_from_the_points_of_the_members_and_the_neighbours() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.diagnostic = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        let size = sub.size.expect("the sizes");
        assert!(sub.flag_192);
        assert_eq!((size.size, size.size_origin, size.box_side), (1.0, 1.0, 1.0));
        assert_eq!((size.centre.x, size.centre.y), (0.5, 0.5));
        assert_eq!(sub.scales, DerivativeScales::of_size(1.0));
    }

    /// The line branch of `estimate_size`: the base points of the lines, and the intersection of two lines that are
    /// neighbours in the sequence of the records.
    #[test]
    fn the_box_of_the_lines_adds_the_intersection_of_neighbour_lines() {
        let (s, [l1, l2, _, p4], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        sub.g.retain(|r| r.node == l2);
        let record = |sub: &Subdiagram, g: Id<GNode>| {
            sub.fixed
                .iter()
                .find(|r| r.node == g)
                .cloned()
                .expect("a fixed neighbour")
        };
        let (r1, r4) = (record(&sub, l1), record(&sub, p4));
        // The sequence [l1, p4, l2]: no two lines are neighbours. The box holds (1, 1) of line 2 and (0, 0) of line 1.
        sub.fixed = vec![r4.clone(), r1.clone()];
        let mut bbox = Box2::UNSET;
        s.box_lines_and_intersections(&sub, &mut bbox);
        assert_eq!(bbox.max_side(), 1.0);
        // The sequence [p4, l1, l2]: line 1 (y = 0) and line 2 through (1, 1) with (0.8, 0.6) meet at x = −1/3.
        sub.fixed = vec![r1, r4];
        let mut bbox = Box2::UNSET;
        s.box_lines_and_intersections(&sub, &mut bbox);
        let x = lines_intersect(
            Vec2::new(0.0, 0.0),
            Vec2::new(1.0, 0.0),
            Vec2::new(1.0, 1.0),
            Vec2::new(0.8, 0.6),
            s.globals.resolutions.angular,
        )
        .expect("an intersection");
        assert!((x.x + 1.0 / 3.0).abs() < 1e-12 && x.y == 0.0);
        assert_eq!(bbox.max_side(), 1.0 - x.x);
    }

    /// The v records of a single subdiagram are d nodes, thus `process_members` sets +357.
    #[test]
    fn process_members_of_a_single_subdiagram_sets_357() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, true);
        s.collect_members(&mut sub);
        assert!(sub.single && !sub.v.is_empty());
        assert!(s.process_members(&mut sub));
    }

    #[test]
    fn two_fixed_neighbours_keep_the_order_and_process_members_sets_357() {
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let before = sub.clone();
        s.re_order_nodes(&mut sub);
        assert_eq!(sub, before);
        assert!(s.process_members(&mut sub));
    }

    /// Without the backdoor, `g_hit` of a fixed node is false: the walk stops at the fixed seed.
    #[test]
    fn without_the_backdoor_the_walk_stops_at_a_fixed_seed() {
        let (s, [l1, ..], _) = free_angle_lines_without_backdoor();
        let mut sub = Subdiagram::new(l1, false);
        s.collect_members(&mut sub);
        assert!(sub.g.is_empty() && sub.v.is_empty());
        assert_eq!(sub.fixed, [NumericG::new(l1)]);
    }

    /// Without the backdoor, the walk from the line 2 does not go through the fixed line 1.
    #[test]
    fn without_the_backdoor_the_v_records_have_the_order_of_the_member_walk() {
        let (s, [_, l2, p3, _], d) = free_angle_lines_without_backdoor();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let v: Vec<VNode> = sub.v.iter().map(|r| r.node).collect();
        // The pushes are 10, 11 (to the point 3), then 14 and 12 from the point 3.
        assert_eq!(v, [d[2], d[3], d[1], d[0]].map(VNode::D));
        assert_eq!(sub.g, [NumericG::new(p3), NumericG::new(l2)]);
    }

    #[test]
    fn the_walk_continues_through_a_fixed_seed() {
        let (s, [l1, l2, p3, p4], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l1, false);
        s.collect_members(&mut sub);
        // The seed is the first fixed visit, thus it is the last fixed record.
        assert_eq!(sub.fixed.len(), 2);
        assert_eq!(sub.fixed[1].node, l1);
        assert_eq!(sub.fixed[0].node, p4);
        let g: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        assert!(g.len() == 2 && g.contains(&l2) && g.contains(&p3));
        assert_eq!(sub.v.len(), 4);
    }

    /// The system, the four g nodes, the d nodes, and the r nodes of [`tangent_circles`].
    pub(crate) type TangentCircles = (System<TestApp>, [Id<GNode>; 4], Vec<Id<DNode>>, [Id<RNode>; 2]);

    /// The subdiagram of the circle 2 alone, as in the three calls of `seek_numerical` in `o4_tangent_circles`: the
    /// member circle 2, the v records 10, 15, and 11, and the fixed neighbours 1 and 4. The circle 2 and the point 4
    /// get one concentric class (+152), as `prune` gives them in a partition.
    pub(crate) fn circle_2_alone() -> (System<TestApp>, Subdiagram, Vec<Id<DNode>>) {
        let (mut s, [_, c2, _, p4], d, [r11, _]) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        sub.g.retain(|r| r.node == c2);
        sub.v
            .retain(|r| matches!(r.node, VNode::D(x) if x == d[0] || x == d[3]) || r.node == VNode::R(r11));
        sub.diagnostic = true;
        s.estimate_size(&mut sub);
        s.g_nodes[c2].classes[1] = 5;
        s.g_nodes[p4].classes[1] = 5;
        (s, sub, d)
    }

    /// The model of `o4_tangent_circles` after the preparation: the fixed line 1, the circles 2 and 3, and the fixed
    /// point 4. The tangents 10, 12, and 13, the radii 11 and 14, and the concentric 15. The result also gives the d
    /// nodes in the order 10, 12, 13, 15 and the r nodes 11 and 14.
    pub(crate) fn tangent_circles() -> TangentCircles {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Circle([0.0, 1.2], 1.0)),
            (3, Shape::Circle([3.0, 2.5], 2.0)),
            (4, Shape::Point([0.0, 1.0])),
        ]);
        let dims = [
            (10, DType::Tangent, 0.0, 2, 1),
            (12, DType::Tangent, 0.0, 3, 1),
            (13, DType::Tangent, 0.0, 2, 3),
            (15, DType::Concentric, 0.0, 4, 2),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        app.dimensions
            .extend([(11, (DType::Radius, 1.0)), (14, (DType::Radius, 2.0))]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = dims
            .iter()
            .map(|&(a, _, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        let r = [(11, 1), (14, 2)].map(|(a, i)| s.add_r(AppPtr::from_addr(a), g[i]).expect("a radius"));
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        (s, [g[0], g[1], g[2], g[3]], d, r)
    }

    /// `g_hit` of the seed pushes its radius 11 first, thus the radius is the last v record. After the preparation the
    /// circle 3 is also a member: it pushes its radius 14 before its bonds. The pushes are 11, 15, 10, 13, 14, and 12.
    #[test]
    fn a_member_pushes_the_r_nodes_of_its_active_radius_bonds() {
        let (s, [l1, c2, c3, p4], d, [r11, r14]) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        let g: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
        let v: Vec<VNode> = sub.v.iter().map(|r| r.node).collect();
        let fixed: Vec<Id<GNode>> = sub.fixed.iter().map(|r| r.node).collect();
        assert_eq!(g, [c3, c2]);
        let [d10, d12, d13, d15] = [d[0], d[1], d[2], d[3]].map(VNode::D);
        assert_eq!(v, [d12, VNode::R(r14), d13, d10, d15, VNode::R(r11)]);
        assert_eq!(fixed, [l1, p4]);
    }

    /// The members go to the head of the list from the record 0, thus the last member is the head. The unmovable
    /// fixed neighbours stay.
    #[test]
    fn move_to_list_moves_the_members_and_the_movable_neighbours() {
        let (mut s, [l1, l2, p3, p4], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let list = s.g_lists.insert(NodeList::new());
        assert!(s.subdiagram_move_to_list(&sub, list));
        let last = sub.g[1].node;
        let nodes = nodes_of(&s.g_nodes, &s.g_lists, list);
        assert_eq!(nodes[0], last);
        assert_eq!(nodes.len(), 2);
        assert!(nodes.contains(&l2) && nodes.contains(&p3));
        assert!(!nodes.contains(&l1) && !nodes.contains(&p4));
    }

    /// A subdiagram with only unmovable neighbours moves no node, and the result is `false`.
    #[test]
    fn move_to_list_of_only_fixed_neighbours_gives_false() {
        let (mut s, [l1, ..], _) = free_angle_lines_without_backdoor();
        let mut sub = Subdiagram::new(l1, false);
        s.collect_members(&mut sub);
        let list = s.g_lists.insert(NodeList::new());
        assert!(!s.subdiagram_move_to_list(&sub, list));
        assert!(s.g_lists[list].is_empty());
    }

    /// With the constructor flag, a plain r node record does not clear +357.
    #[test]
    fn process_members_of_a_single_subdiagram_with_an_r_record_sets_357() {
        let (s, [_, c2, ..], _, _) = tangent_circles();
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        assert!(sub.v.iter().any(|r| matches!(r.node, VNode::R(_))));
        assert!(s.process_members(&mut sub));
    }

    /// A passive radius bond is after the active count, and `g_hit` does not push its r node.
    #[test]
    fn a_passive_radius_bond_gives_no_v_record() {
        let (mut s, [_, c2, ..], _, [r11, _]) = tangent_circles();
        s.g_nodes[c2].radius_bond_counts.0[0] = 0;
        let mut sub = Subdiagram::new(c2, true);
        s.collect_members(&mut sub);
        assert!(!sub.v.iter().any(|r| r.node == VNode::R(r11)));
        assert_eq!(sub.v.len(), 5);
    }

    /// A lock r node has the slots 76 and 77 of a plain r node, thus the walk does not change.
    #[test]
    fn a_lock_r_node_gives_the_walk_of_a_plain_r_node() {
        let (mut s, [_, c2, ..], _, [r11, _]) = tangent_circles();
        let mut plain = Subdiagram::new(c2, true);
        s.collect_members(&mut plain);
        s.r_nodes[r11].kind = crate::model::kinds::ConstraintKind(32);
        let mut lock = Subdiagram::new(c2, true);
        s.collect_members(&mut lock);
        assert_eq!((lock.g, lock.v, lock.fixed), (plain.g, plain.v, plain.fixed));
    }

    #[test]
    fn d_node_gives_the_d_node_of_a_d_record() {
        let (_, _, d) = free_angle_lines();
        assert_eq!(NumericV::new(VNode::D(d[1])).d_node("the test"), d[1]);
    }

    #[test]
    #[should_panic(expected = "the reader of an r node record comes with task N.3")]
    fn d_node_stops_at_an_r_record() {
        let (_, _, _, r) = tangent_circles();
        let _ = NumericV::new(VNode::R(r[0])).d_node("the reader");
    }

    #[test]
    fn restore_num_occ_statuses_keeps_the_rows_with_no_status_2() {
        let (s, [_, l2, _, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        sub.v[0].statuses = vec![3, 0, 1];
        assert!(!sub.restore_num_occ_statuses());
        assert_eq!(sub.v[0].statuses, [3, 0, 1]);
    }

    #[test]
    fn mark_occ_rows_as_broken_and_restore_num_occ_statuses_give_back_the_correction() {
        let (s, [_, l2, _, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        sub.v[1].statuses = vec![0, 3, 0];
        sub.v[1].constraint_correction = 2;
        sub.v[1].mark_occ_rows_as_broken();
        assert_eq!(sub.v[1].statuses, [2, 3, 2]);
        assert_eq!((sub.v[1].constraint_correction, sub.v[1].cached_correction), (0, 2));
        assert!(sub.restore_num_occ_statuses());
        assert_eq!(sub.v[1].statuses, [0, 3, 0]);
        assert_eq!((sub.v[1].constraint_correction, sub.v[1].cached_correction), (2, 0));
    }
}
