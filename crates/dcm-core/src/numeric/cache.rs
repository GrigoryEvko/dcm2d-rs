//! `DCM2_subdiagram_state_cache` (0x68 bytes): a copy of the state of a subdiagram that a later step can restore.
//!
//! The trial path of `DCM2_subdiagram::resolvable` (0xaca400) makes one cache before the jiggle. The pre-solve
//! (`DCM2_subdiagram_pre_solve`, 0x86d7c0) makes a second cache after the jiggle, and `restore_from_cache` (0x86dac0)
//! restores it after `matrix_rank`. The replay of the trial path on the original (`the_original_trial_path` of
//! `dcm-oracle`) measures that restore: slot 0 of each member gets back the jiggled transform.

use dcm_frustum::app::Application;

use super::regeneration_cache::RegenerationCache;
use super::subdiagram::Subdiagram;
use crate::construct::geometry::BondGeometry;
use crate::measure::dimension_points::HelpVector;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::HelpParameter;
use crate::model::kinds::ConstraintKind;
use crate::model::transform::Transform2d;
use crate::model::view::{ApplyState, TransformSlots};
use crate::system::System;
use crate::system::nodes::{DNode, GNode, VNode};

/// The type bits that are not a geometry (0xA703800): `save_geometries` does not save such a member.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380): `save_geometries` saves the children of such a member.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The restoration detail 0 (`DCM2_subdiagram_state_cache::restoration_detail`): the restores of `compute`
/// (0x762f50). `restore_geometry` moves each member onto its copy (`DCM2_gm_make_identical`).
pub const RESTORE_DETAIL_0: i32 = 0;

/// The restoration detail 1 (`DCM2_subdiagram_state_cache::restoration_detail`): the restore of the pre-solve.
pub const RESTORE_DETAIL_1: i32 = 1;

/// The stop of a help point that the cache cannot copy (`save_help_points`, 0xaa05a0).
const HELP_POINT_STOP: &str =
    "save_help_points (0xaa05a0) of a help point that is not a help parameter or a help vector comes with task N.3";

/// The stop of the variable g node of a chain (`save_variable_values`, 0xaa08b0).
const VARIABLE_CHAIN_STOP: &str =
    "save_variable_values (0xaa08b0) of the variable g node of a chain comes with task N.3";

/// `DCM2_v_node::a_dimension()` (0xb86360): the constraint types 0, 1, 3, 8, 10, and 11, and the types 25 thru 81
/// of the mask 0x100000FBF04445D. O(1).
#[must_use]
pub fn a_dimension(kind: ConstraintKind) -> bool {
    match u32::try_from(kind.0) {
        Ok(k @ 0..=11) => (0xD0B_u64 >> k) & 1 != 0,
        Ok(k @ 25..=81) => (0x0100_000F_BF04_445D_u64 >> (k - 25)) & 1 != 0,
        _ => false,
    }
}

/// The copy of one help point in the help point cache (`DCM2_hp_cache::add`, 0x61cc40). Slot 9 of the help point
/// (`am_i_a_vector`) selects the class of the copy.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum HelpPointCopy {
    /// `DCM2_copy_help_parameter` (0x90 bytes, vtable 0xDE29A0): the base parameter (+120), the parameters of the five
    /// slots (+80), and the byte +128 (`unmapped`, slot 11) of the original
    Parameter(HelpParameter),
    /// `DCM2_copy_help_vector` (0xB0 bytes, vtable 0xDE2820): the base vector (+64) and the vectors of the five slots
    /// (+80) of the original
    Vector(HelpVector),
}

/// One entry of the help point cache (`DCM2_hp_cache`, +16 of the state cache): the d node, the end (0 for +32 of the
/// dimension data, 1 for +40), and the copy. The copy keeps the original at +136 (a parameter) or +168 (a vector).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HelpPointEntry {
    /// The d node of the v record
    pub d: Id<DNode>,
    /// The end: 0 for the help point of +32 of the dimension data, 1 for +40
    pub end: usize,
    /// The copy of the help point
    pub copy: HelpPointCopy,
}

/// A `DCM2_subdiagram_state_cache`.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct StateCache {
    /// The copy geometries (+0 is the count, +8 the array of `DCM2_copy_geometry`): the g node and its five transform
    /// slots at the save. `save_geometries` pushes the members onto a stack and then pops them, thus the order is the
    /// reverse of the member order.
    ///
    /// Interpretation: the port keeps the five slots as the transform of the copy (`DCM2_geometry::transform` of the
    /// copy in `restore_geometry`). The port has not read `store_in_cache` and slot 0 of the copy vtable. The replay
    /// on the original confirms this model only for slot 0 in the apply state of the trial path.
    pub geometries: Vec<(Id<GNode>, TransformSlots)>,
    /// The dimension values (+56 is the count, +64 the array): for each v record, the v node (a d node or an r node)
    /// and the value (+48 of the dimension data), or `None` for a record that is not a dimension
    pub dimension_values: Vec<Option<(VNode, f64)>>,
    /// The byte +88: the cache also holds the supports (`save_supports`)
    pub supports: bool,
    /// The help point cache (+16): a copy of each help point of each d node record, in the order of the v records,
    /// and for each record end 0 before end 1 (`save_help_points`, 0xaa05a0)
    pub help_points: Vec<HelpPointEntry>,
    /// The variable values (+72 is the count, +80 the array of 16-byte records): for each member that is a variable
    /// g node (slot 310), the node and `DCM2_variable::value(true)` (0xb7baa0) in the present state
    /// (`save_variable_values`, 0xaa08b0)
    pub variable_values: Vec<(Id<GNode>, f64)>,
    /// The numeric parameters (+24 is the count, +32 the array of 24-byte records): for each row from the head of the
    /// list +304 and each numeric parameter i of the row (slots 27 and 28), the identity of the parameters of the row
    /// ([`super::process::MatrixRow::parameters_key`]), i, and the value (`save_parameters`, 0xaa0690). The original
    /// keeps a pointer to each parameter, thus a new order of the rows does not change the restore.
    pub parameters: Vec<(usize, usize, f64)>,
    /// The copies of the supports (+92 is the count, +96 the array of `DCM2_copy_geometry`): with the byte +88, the
    /// fixed neighbours and their five transform slots in the reverse order of the records (`save_supports`,
    /// 0xaa0a10)
    pub support_geometries: Vec<(Id<GNode>, TransformSlots)>,
    /// The regeneration caches (+40 is the count, +48 the array of `DCM2_regeneration_cache`, 0x1D8 bytes): one for
    /// each spline member that is a regenerated parametric, in the reverse order of the records (`save_splines`,
    /// 0xaa0180). A cache keeps the curve only for an interpolation dependent.
    pub splines: Vec<RegenerationCache>,
}

/// The `DCM2_copy_geometry` of the cache for the geometry `geometry` of a node, with the five transform slots `slots`
/// of the save. O(1).
///
/// `save_geometries` (0xa9fc60) calls `DCM2_copy_geometry::reset_original_from_copy(copy, g)` (0x5bc470), which
/// writes `g` itself into the original (+392). The constructor (0x5bc4e0) and `reset_original` (0x5bc390) write slot
/// 177 of `g` (`copy_base`) there. Thus the copy of a split child is a copy of a `DCM2_copy_geometry`, and its line
/// direction (0x5bcd40) reads `line_direction(false, true)` of that copy: the cached direction after two calls of
/// `D3U_normalise`, not one. The port writes the cached direction after one `D3U_normalise` into the value, and
/// [`BondGeometry::line_direction`] of the copy adds the second call. A pattern is not restored through its copy.
/// A geometry with no cache (`frustum`) keeps the answer of the application in the value, because the read log
/// compares it with the next answer: there the port does one call (task K.3).
///
/// Measured with `gdb` in the COMSOL model 26703: the restore of a split child line before the second solve of a last
/// chance gives the rotation c = `3feffffffd23fb0c`, s = `3f1b0e4c93d8fffe` in `DCM2_gm_make_identical` (0x5c6c10), and
/// the copy with one call of `D3U_normalise` gives `…fb0d` and `…91000`.
fn cache_copy(geometry: BondGeometry<'_>, slots: TransformSlots) -> BondGeometry<'_> {
    let mut value = geometry.value;
    if geometry.copy
        && geometry.frustum.is_none()
        && let GeometryValue::Line { direction, .. } = &mut value
    {
        *direction = direction.normalised();
    }
    BondGeometry {
        slots,
        copy: true,
        value,
        ..geometry
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_state_cache(subdiagram, supports)` (0xaa1a90): `release_cache`, then `save_geometries`
    /// (0xa9fc60), `save_splines`, `save_help_points`, `save_parameters`, `save_dimension_values` (0xaa07c0),
    /// `save_variable_values`, and `save_supports` if `supports` is set. O(n + m).
    ///
    /// The other save steps keep nothing in the slice:
    ///
    /// - `save_splines` (0xaa0180) saves the spline members, and the slice has none.
    ///
    /// `save_parameters` (0xaa0690) saves the numeric parameters of each row from the head of the list +304. Slot 216
    /// of a `DCM2_dimension_row` is `n_numeric_parameters` (0x6cf9d0), which returns 0. A `DCM2_parametric_row` has two
    /// (0x6cf9f0), and slot 224 (`numeric_parameter(i)`, 0x6cfa80) gives the first for i = 0 and the second for the
    /// other values. A `DCM2_equal_derivative_row` has one (0x6cfc10 and 0x6cfa90). Refer to
    /// [`MatrixRow::numeric_parameters`](super::process::MatrixRow::numeric_parameters).
    ///
    /// Refer to [`Self::save_help_point_copies`] and [`Self::save_variable_values`] for the help points and the
    /// variables.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::save_help_point_copies`] and [`Self::save_variable_values`].
    #[must_use]
    pub fn state_cache(&self, s: &Subdiagram, supports: bool) -> StateCache {
        self.try_state_cache(s, supports)
            .unwrap_or_else(|stop| panic!("{stop}"))
    }

    /// [`Self::state_cache`] with the named stop of a save that the port does not have as the error, and not as a
    /// panic. O(n + m).
    ///
    /// `compute` (0x762f50) makes two caches at its start, and restores one only after a failed pass. Thus a compute
    /// that does not fail must not stop at a save that it never uses: the restore gives the stop.
    ///
    /// # Errors
    ///
    /// The text of the stop for a help point that is not a help parameter or a help vector, and for the variable g
    /// node of a chain.
    pub fn try_state_cache(&self, s: &Subdiagram, supports: bool) -> Result<StateCache, String> {
        let geometries = self.save_copies(&s.g, false);
        if let Some(stop) = self.help_point_copy_stop(s) {
            return Err(stop.into());
        }
        if s.g.iter().any(|r| self.g_nodes[r.node].variable.is_some()) {
            return Err(VARIABLE_CHAIN_STOP.into());
        }
        let help_points = self.save_help_point_copies(s);
        let dimension_values = self.save_dimension_values(s);
        let variable_values = self.save_variable_values(s);
        let mut parameters = Vec::new();
        for row in s.rows.iter().rev() {
            let Some(key) = row.parameters_key() else {
                continue;
            };
            for (i, parameter) in row.numeric_parameters().iter().enumerate() {
                parameters.push((key, i, parameter.numeric.value));
            }
        }
        let support_geometries = if supports {
            self.save_copies(&s.fixed, true)
        } else {
            Vec::new()
        };
        Ok(StateCache {
            geometries,
            dimension_values,
            supports,
            help_points,
            variable_values,
            parameters,
            support_geometries,
            splines: self.save_splines(s),
        })
    }

    /// The nodes of `DCM2_subdiagram_state_cache::save_splines(subdiagram)` (0xaa0180): each member with none of the
    /// type bits 0xA703800, of the type 5 (a spline), and a regenerated parametric (`a_regenerated_parametric(false)`)
    /// goes onto a stack, and the pops give the regeneration caches. Thus the order is the reverse of the record order.
    /// O(n·b) in the members and their bonds.
    ///
    /// Slot 26 of a spline g node gives null, thus the loop over the children of a set member does not run.
    fn save_splines(&self, s: &Subdiagram) -> Vec<RegenerationCache> {
        s.g.iter()
            .rev()
            .map(|r| r.node)
            .filter(|&g| {
                let geometry = self.geometry(g);
                geometry.type_bit & NOT_GEOMETRY_BITS == 0
                    && geometry.kind == crate::model::kinds::GeometryKind::SPLINE
                    && self.a_regenerated_parametric(g, false)
            })
            .map(|g| self.regeneration_cache(g))
            .collect()
    }

    /// The copies of `save_geometries` (0xa9fc60) for the members, or of `save_supports` (0xaa0a10) for the fixed
    /// neighbours: each record with none of the type bits 0xA703800 goes onto a stack, and the pops give the copies.
    /// Thus the order is the reverse of the record order. O(n) in the records and the members of their sets.
    ///
    /// After a record that is a set (the type bits 0x4000380), each member of the set (slot 26, from the head of the
    /// member list) with none of the type bits 0xA703800 also goes onto the stack. In `save_geometries`, a
    /// regenerated parametric member (`a_regenerated_parametric(false)`) does not go onto the stack. `save_supports`
    /// does not do this test (`members_of_supports`).
    fn save_copies(
        &self,
        records: &[super::subdiagram::NumericG],
        members_of_supports: bool,
    ) -> Vec<(Id<GNode>, TransformSlots)> {
        let mut stack = Vec::new();
        for r in records {
            let type_bit = self.geometry(r.node).type_bit;
            if type_bit & NOT_GEOMETRY_BITS != 0 {
                continue;
            }
            stack.push(r.node);
            if type_bit & SET_TYPE_BITS != 0 {
                for m in self.set_members(r.node) {
                    if self.geometry(m).type_bit & NOT_GEOMETRY_BITS == 0
                        && (members_of_supports || !self.a_regenerated_parametric(m, false))
                    {
                        stack.push(m);
                    }
                }
            }
        }
        stack.into_iter().rev().map(|g| (g, self.geometry(g).slots)).collect()
    }

    /// The stop of [`Self::save_help_point_copies`] for `s`, or `None` if each help point of a d node record is a
    /// help parameter or a help vector. O(m) in the v records.
    fn help_point_copy_stop(&self, s: &Subdiagram) -> Option<&'static str> {
        s.v.iter()
            .filter_map(|r| match r.node {
                VNode::D(d) => Some(&self.d_nodes[d].data),
                VNode::R(_) => None,
            })
            .any(|data| {
                (0..2).any(|end| data.help_points[end] && data.parameters[end].is_none() && data.vectors[end].is_none())
            })
            .then_some(HELP_POINT_STOP)
    }

    /// The old form of [`Self::save_help_point_copies`], for the callers that do not use the copies. O(m) in the v
    /// records.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::save_help_point_copies`].
    pub fn save_help_points(&self, s: &Subdiagram) {
        let _ = self.save_help_point_copies(s);
    }

    /// `DCM2_subdiagram_state_cache::save_help_points(subdiagram)` (0xaa05a0): for each v record that is a d node
    /// (slot 24), the help point of each end goes into the help point cache. O(m) in the v records.
    ///
    /// 1. Slot 24 of an r node is the base `DCM2_node::a_d_node` (0x277030), which is false. Thus the function skips
    ///    an r node record.
    /// 2. `DCM2_d_node::enquire_help_point(h)` (0x407620) of the first h node (d node +120) gives the help point of
    ///    +32 of the dimension data, and of the second h node (+64 of the first) the help point of +40
    ///    (`DCM2_dimension_data::enquire_help_point(bool)`, 0x386720). Thus end 0 comes before end 1.
    /// 3. `DCM2_hp_cache::add` (0x61cc40) ignores a null help point. Else slot 9 (`am_i_a_vector`) selects a copy of
    ///    the parameters or of the vectors of the original.
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130, the local subdiagram of the point 9): the six calls of
    /// `add` for the records d10, d44, and d47 get one help point, end 1 of d47. It is a help vector with the base
    /// (0, 0), zero vectors in the five slots, and +160 = 3, in the state 1.
    ///
    /// # Panics
    ///
    /// For an end that has a help point (`help_points`) but no help parameter and no help vector in the port.
    #[must_use]
    pub fn save_help_point_copies(&self, s: &Subdiagram) -> Vec<HelpPointEntry> {
        let mut entries = Vec::new();
        for r in &s.v {
            let VNode::D(d) = r.node else {
                continue;
            };
            let data = &self.d_nodes[d].data;
            for end in (0..2).filter(|&end| data.help_points[end]) {
                let copy = match (&data.parameters[end], &data.vectors[end]) {
                    (Some(p), _) => HelpPointCopy::Parameter(p.help),
                    (None, Some(v)) => HelpPointCopy::Vector(v.help),
                    (None, None) => panic!("{HELP_POINT_STOP}"),
                };
                entries.push(HelpPointEntry { d, end, copy });
            }
        }
        entries
    }

    /// `DCM2_subdiagram_state_cache::save_variable_values(subdiagram)` (0xaa08b0): for each member that is a variable
    /// g node (slot 310, `variable_g`, is not null), the node (slot 309) and `DCM2_variable::value(true)` (0xb7baa0).
    /// O(n) in the members.
    ///
    /// Slot 310 of a plain g node is `DCM2_g_node::variable_g` (0x60e5f0), which gives null. Slots 309 and 310 of a
    /// `DCM2_variable_g_node` (0x287b90 and 0x287ba0) give the node. The manager globals byte +146 is 0, thus
    /// `DCM2_variable::value` is `DCM2_scalar_freedom::value(true)` in the present state.
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130): the one store of the run (0xaa09c3) keeps the variable
    /// of the DISTANCE 47 with the value 0x3ffc95f1171c8358 in the state 1. That value is the start value (+56), and
    /// the five transforms are 0.
    ///
    /// # Panics
    ///
    /// For a member that is the variable g node of a chain: the port keeps one value for such a node (task N.3).
    #[must_use]
    pub fn save_variable_values(&self, s: &Subdiagram) -> Vec<(Id<GNode>, f64)> {
        let state = self.globals.apply_state;
        s.g.iter()
            .filter_map(|r| {
                assert!(self.g_nodes[r.node].variable.is_none(), "{VARIABLE_CHAIN_STOP}");
                self.g_nodes[r.node]
                    .public_variable
                    .as_deref()
                    .map(|v| (r.node, v.value_in(state)))
            })
            .collect()
    }

    /// `DCM2_subdiagram_state_cache::save_dimension_values(subdiagram)` (0xaa07c0): for each v record that is not an
    /// e node (slot 32) and is a dimension (`DCM2_v_node::a_dimension`, 0xb86360), the v node and the value (+48) of
    /// its dimension data (slot 320, `DCM2_v_node::dimension_data`, 0xb85480, which reads +112). The other records
    /// give `None`. O(m) in the v records.
    ///
    /// The function keeps an r node record: slot 32 of an r node is `an_e_node` (0xb85870), which is false, and the
    /// type 3 (a radius) is in the mask 0xD0B.
    #[must_use]
    pub fn save_dimension_values(&self, s: &Subdiagram) -> Vec<Option<(VNode, f64)>> {
        s.v.iter()
            .map(|r| {
                let kind = match r.node {
                    VNode::D(d) => self.d_nodes[d].kind,
                    VNode::R(n) => self.r_nodes[n].kind,
                };
                a_dimension(kind).then(|| (r.node, self.data(r.node).value))
            })
            .collect()
    }

    /// `DCM2_subdiagram_state_cache::restore_state_from_cache(subdiagram, g2, detail)` (0xaa15c0) with the detail 0
    /// or 1. O(n + m).
    ///
    /// 1. `restore_geometry` (0xaa0e60) of each copy. With the detail 1, and for a pattern (the types 16 and 17), the
    ///    transform of the copy in the present state goes into the slot of the present state
    ///    (`DCM2_geometry::set_transform(T, false)`, 0x5b5ce0, which copies T into that slot outside the states 4 and
    ///    5). With the detail 0, `DCM2_gm_make_identical(original, copy)` (0x5c6c10) moves the original onto the copy:
    ///    refer to [`Self::t_make_identical_to`]. The copy reads the values of the node with the saved transforms.
    /// 2. `DCM2_hp_cache::restore` (0x61cf40): refer to [`Self::restore_help_points`].
    /// 3. `DCM2_g_node::regenerate_during_compute(false, false)` (0x8fd980) of each member with active dependees
    ///    (`active_dependees`, only the types 4 to 6), in the order of the records. Then `restore` of each
    ///    regeneration cache ([`StateCache::splines`]), which changes nothing for a spline that is not an
    ///    interpolation dependent. Then `restore_parameters` (0xaa1170): for each row from the
    ///    head and each of its numeric parameters, each saved record of that row and that parameter gives
    ///    `set_value`. A locked parameter (+24) then gets `reset_locked_dcon` (0x74fd20).
    /// 4. `set_fvalue` of each saved dimension value. Then, for each saved variable value x,
    ///    `DCM2_scalar_freedom::set_value(x, is_rigid())` (0x59a410, slot 12 is `DCM2_variable::is_rigid`, 0xb7bb50).
    ///    Refer to [`crate::model::scalar_freedom::set_value`]: the write of the transforms is
    ///    [`crate::system::variables::PublicVariable::set_value_in`] in each state. `is_rigid` reads two values in
    ///    the states 1 and 2 and puts the state back, thus it changes nothing.
    /// 5. With the detail 1, [`Self::initialise_rigid_centres`] (0xab0710): the reference point of each ellipse
    ///    member becomes its restored centre.
    ///
    /// # Panics
    ///
    /// For a detail other than 0 and 1, for the panics of [`Self::t_make_identical_to`], for the panics of
    /// `regenerate_during_compute` and [`Self::restore_regeneration_cache`], for the supports, and for a locked
    /// numeric parameter (`reset_locked_dcon`, task N.3).
    pub fn restore_state_from_cache(&mut self, cache: &StateCache, s: &mut Subdiagram, detail: i32) {
        assert!(
            matches!(detail, RESTORE_DETAIL_0 | RESTORE_DETAIL_1),
            "restore_state_from_cache (0xaa15c0) with the detail {detail} is not in the slice"
        );
        let state = self.globals.apply_state;
        self.restore_copies(&cache.geometries, detail);
        self.restore_help_points(&cache.help_points);
        let members: Vec<Id<GNode>> = s.g.iter().map(|m| m.node).collect();
        for g in members {
            if self.active_dependees(g) {
                let _ = self.regenerate_during_compute(g, false, false);
            }
        }
        for spline in &cache.splines {
            let _ = self.restore_regeneration_cache(spline);
        }
        for &(key, i, value) in &cache.parameters {
            let row = s
                .rows
                .iter_mut()
                .find(|r| r.parameters_key() == Some(key))
                .expect("the row of a saved numeric parameter stays in the subdiagram until the restore");
            let parameter = &mut row.numeric_parameters_mut()[i].numeric;
            parameter.value = value;
            assert!(
                !parameter.locked,
                "reset_locked_dcon (0x74fd20) of restore_parameters (0xaa1170) comes with task N.3"
            );
        }
        for &(v, value) in cache.dimension_values.iter().flatten() {
            self.data_mut(v).value = value;
        }
        for &(v, value) in &cache.variable_values {
            self.public_variable_mut(v).set_value_in(state, value);
        }
        // `restore_support` (0xaa1360) of each support copy: the same steps as `restore_geometry`.
        self.restore_copies(&cache.support_geometries, detail);
        if detail == RESTORE_DETAIL_1 {
            self.initialise_rigid_centres(s);
        }
    }

    /// `restore_geometry` (0xaa0e60) or `restore_support` (0xaa1360) of each copy, in the order of the cache. O(k)
    /// in the copies.
    ///
    /// A pattern (the types 16 and 17) reads no transform of the original before `set_transform`, and the other
    /// types read it two times with no effect: with the detail 1 the two paths give the same slot. With the detail 0
    /// a geometry that is not a pattern moves onto its copy.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::t_make_identical_to`].
    fn restore_copies(&mut self, copies: &[(Id<GNode>, TransformSlots)], detail: i32) {
        let state = self.globals.apply_state;
        let r = self.globals.resolutions;
        for (g, slots) in copies {
            let pattern = matches!(self.geometry(*g).kind.0, 16 | 17);
            // The restore of a spline gives the same state as the original. Measured with `gdb` in `cad_16110_30`
            // (the last chance subdiagram of a FLEXIBLE spline and a point, the state 4): the five slots of the two
            // members and of their copies before and after the restore, the help parameter (base 0x3fd0000000000000,
            // the slots and the reset state 2), and each `spline_update_control_point` (0x5db0f0) of the run have the
            // same bits. The divergences after this restore came from the help parameters of the spline in the
            // computes of a compute in steps: refer to `regenerate_during_compute` and
            // `Partition::step_count`.
            if detail == RESTORE_DETAIL_0 && !pattern {
                // A set (the types 7 to 10) has no cached value: `DCM2_t_make_identical` reads only the transforms.
                if matches!(self.geometry(*g).kind.0, 7..=10) {
                    let t = self.t_make_identical_set(*g, slots);
                    self.gm_transform(*g, &t);
                    continue;
                }
                let t = {
                    let copy = cache_copy(self.bond_geometry(*g), *slots);
                    self.t_make_identical_to(*g, &copy)
                };
                self.gm_transform(*g, &t);
                continue;
            }
            let t = slots.read(state, r.angular, r.relative);
            self.geometry_set_transform(*g, &t);
        }
    }

    /// `DCM2_geometry::set_transform(T, false)` (0x5b5ce0) in the present apply state. O(1).
    ///
    /// In the state 4 (5), slot 0 (slot 2) becomes `T ∘ inverse(slot 1)` (`inverse` with 10ε, then
    /// `T.apply(inverse, A, 10ε, false)`), thus the read of the state gives T. In each other state, T goes into the
    /// slot of the state (`operator=`).
    pub fn geometry_set_transform(&mut self, g: Id<GNode>, t: &Transform2d) {
        let state = self.globals.apply_state;
        let r = self.globals.resolutions;
        let slots = &mut self.geometry_mut(g).slots.slots;
        let k = match state.0 {
            4 => 0,
            5 => 2,
            _ => {
                slots[ApplyState::slot(state)].copy_from(t);
                return;
            }
        };
        let mut v = slots[1].inverse(r.relative);
        t.compose_onto(&mut v, r.angular, r.relative, false);
        slots[k].copy_from(&v);
    }

    /// `DCM2_hp_cache::restore()` (0x61cf40): for each copy in the order of the cache, slot 34 of the copy
    /// (`original`) gives the help point, and slot 28 of that help point (`set_value(DCM2_help_point *)`) reads the
    /// copy. O(k) in the copies.
    ///
    /// - A help vector (0x61ab80): slot 3 of the copy (`DCM2_help_vector::vector(true)`, 0x61afc0) in the present
    ///   state, then [`crate::model::help_vector::VectorEnd::set_value`]. The slot of the state gets that vector
    ///   minus the base, and +160 becomes 2.
    /// - A help parameter (0x61aac0): slot 4 of the copy (`DCM2_help_parameter::parameter(true)`, 0x61b340), then
    ///   [`HelpParameter::set_value`]. +72 becomes 2.
    ///
    /// Thus the restore does not give back the reset state of the save, and the slot gets `(base + slot) − base`,
    /// which can be different in its bits from the saved slot.
    ///
    /// # Panics
    ///
    /// If the d node of a copy has no help point of the same class at the end.
    pub fn restore_help_points(&mut self, copies: &[HelpPointEntry]) {
        let state = self.globals.apply_state;
        for entry in copies {
            let data = &mut self.d_nodes[entry.d].data;
            match entry.copy {
                HelpPointCopy::Vector(copy) => data.vectors[entry.end]
                    .as_mut()
                    .expect("the original of a copy help vector")
                    .set_value(state, copy.vector(state, true)),
                HelpPointCopy::Parameter(copy) => data.parameters[entry.end]
                    .as_mut()
                    .expect("the original of a copy help parameter")
                    .help
                    .set_value(state, copy.parameter(state, true)),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::transform::Transform2d;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    #[test]
    fn the_dimension_types_of_a_dimension() {
        let dimensions: Vec<i32> = (0..90).filter(|&k| a_dimension(ConstraintKind(k))).collect();
        assert_eq!(&dimensions[..6], &[0, 1, 3, 8, 10, 11]);
        assert!(!a_dimension(ConstraintKind::COINCIDENT));
        assert!(a_dimension(ConstraintKind(25)) && !a_dimension(ConstraintKind(26)));
        assert!(a_dimension(ConstraintKind(81)) && !a_dimension(ConstraintKind(82)));
        assert!(!a_dimension(ConstraintKind(-1)));
    }

    /// The cache keeps the member transforms in the reverse member order and the dimension values. The restore
    /// writes them back.
    #[test]
    fn the_restore_gives_back_the_cached_state() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let cache = s.state_cache(&sub, false);
        let members: Vec<_> = sub.g.iter().rev().map(|r| r.node).collect();
        assert_eq!(cache.geometries.iter().map(|(g, _)| *g).collect::<Vec<_>>(), members);
        assert_eq!(cache.dimension_values.len(), sub.v.len());
        let mut moved = Transform2d::IDENTITY;
        moved.tx = 0.5;
        let k = s.globals.apply_state.slot();
        for &g in &members {
            s.geometry_mut(g).slots.slots[k] = moved;
        }
        let dimensions: Vec<_> = cache.dimension_values.iter().flatten().map(|(d, _)| *d).collect();
        for &d in &dimensions {
            s.data_mut(d).value += 1.0;
        }
        s.restore_state_from_cache(&cache, &mut sub, RESTORE_DETAIL_1);
        for (g, slots) in &cache.geometries {
            assert_eq!(s.geometry(*g).slots.slots[k], slots.slots[k]);
        }
        for &(d, value) in cache.dimension_values.iter().flatten() {
            assert_eq!(s.data(d).value.to_bits(), value.to_bits());
        }
    }

    /// The restore with the detail 0 moves the circle member onto its copy (`DCM2_gm_make_identical`): the moved
    /// centre and radius come back, and the slot keeps the composed transform.
    #[test]
    fn the_restore_with_the_detail_0_moves_the_member_onto_its_copy() {
        let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        let c2 = sub.g[0].node;
        let view = s.bond_globals().view;
        let (centre, radius) = {
            let g = s.bond_geometry(c2);
            (g.value(&view), g.radius(&view))
        };
        let cache = s.state_cache(&sub, false);
        let mut moved = Transform2d::IDENTITY;
        moved.tx = 0.5;
        moved.offset_1 = 0.25;
        s.gm_transform(c2, &moved);
        s.restore_state_from_cache(&cache, &mut sub, RESTORE_DETAIL_0);
        let g = s.bond_geometry(c2);
        assert!((g.value(&view) - centre).length() < 1.0e-12);
        assert!((g.radius(&view) - radius).abs() < 1.0e-12);
    }

    /// `set_transform` in the state 4 writes `T ∘ inverse(slot 1)` into slot 0, thus the read of the state gives T.
    #[test]
    fn set_transform_in_the_state_4_composes_with_slot_1() {
        let (mut s, sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        let c2 = sub.g[0].node;
        s.geometry_mut(c2).slots.slots[1].tx = 0.125;
        s.globals.apply_state = ApplyState(4);
        let mut t = Transform2d::IDENTITY;
        t.tx = 0.5;
        t.ty = -0.25;
        s.geometry_set_transform(c2, &t);
        let r = s.globals.resolutions;
        let read = s.geometry(c2).slots.read(ApplyState(4), r.angular, r.relative);
        assert_eq!((read.tx, read.ty), (0.5, -0.25));
        assert_eq!(s.geometry(c2).slots.slots[0].tx, 0.375);
    }

    /// The help point pass skips the r node record 11, and the value pass keeps it: the type 3 is a dimension. The
    /// three records of the call 2 of `o4_tangent_circles` are the tangent 10, the concentric 15, and the radius 11.
    /// The tangent (type 7) and the concentric (type 2) are not dimensions. The restore gives back the value of the
    /// radius.
    #[test]
    fn the_cache_keeps_the_value_of_an_r_record() {
        let (mut s, mut sub, d) = crate::numeric::subdiagram::tests::circle_2_alone();
        s.save_help_points(&sub);
        let values = s.save_dimension_values(&sub);
        let r11 = sub.v[2].node;
        assert!(matches!(r11, VNode::R(_)));
        assert_eq!(sub.v[0].node, VNode::D(d[0]));
        assert_eq!(values, vec![None, None, Some((r11, 1.0))]);
        let cache = s.state_cache(&sub, false);
        assert_eq!(cache.dimension_values, values);
        s.data_mut(r11).value = 1.5;
        s.restore_state_from_cache(&cache, &mut sub, RESTORE_DETAIL_1);
        assert_eq!(s.data(r11).value.to_bits(), 1.0_f64.to_bits());
    }

    /// The help point cache keeps a copy of the help vector of end 1 of the tangent 10. The restore writes the
    /// vector of the copy minus the base into the slot of the state, and +160 becomes 2.
    #[test]
    fn the_cache_keeps_a_help_vector_and_the_restore_writes_its_slot() {
        use crate::model::help_vector::VectorEnd;
        use d3u::geom::Vec2;
        let (mut s, mut sub, d) = crate::numeric::subdiagram::tests::circle_2_alone();
        let mut end = VectorEnd::new(crate::model::kinds::GeometryKind::CIRCLE).expect("a help vector");
        end.new_vector(Vec2::new(0.1, 0.2));
        s.d_nodes[d[0]].data.help_points[1] = true;
        s.d_nodes[d[0]].data.vectors[1] = Some(end);
        let state = ApplyState(2);
        s.globals.apply_state = state;
        let k = state.slot();
        s.d_nodes[d[0]].data.vectors[1].as_mut().expect("the end").help.slots[k] = Vec2::new(0.3, 0.7);
        let cache = s.state_cache(&sub, false);
        assert_eq!(cache.help_points.len(), 1);
        let entry = cache.help_points[0];
        assert_eq!((entry.d, entry.end), (d[0], 1));
        let HelpPointCopy::Vector(copy) = entry.copy else {
            panic!("a copy help vector")
        };
        let vector = s.d_nodes[d[0]].data.vectors[1].as_mut().expect("the end");
        vector.help.slots[k] = Vec2::ZERO;
        vector.reset_state = 3;
        s.restore_state_from_cache(&cache, &mut sub, RESTORE_DETAIL_1);
        let vector = s.d_nodes[d[0]].data.vectors[1].expect("the end");
        // (0.1 + 0.3) − 0.1 is not 0.3 in its bits: the restore does not copy the saved slot.
        assert_eq!(copy.vector(state, true), Vec2::new(0.1 + 0.3, 0.2 + 0.7));
        assert_eq!(vector.help.slots[k], Vec2::new(0.1 + 0.3 - 0.1, 0.2 + 0.7 - 0.2));
        assert_ne!(vector.help.slots[k].x.to_bits(), 0.3_f64.to_bits());
        assert_eq!(vector.reset_state, 2);
    }

    /// The cache keeps the value of a public variable member in the present state. The restore writes it back as
    /// the transform of the slot of the state.
    #[test]
    fn the_cache_keeps_the_value_of_a_variable_member() {
        let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        s.app.variables.borrow_mut().insert(99, 2.5);
        let v = s.add_free_variable(dcm_types::AppPtr::from_addr(99));
        sub.g.push(super::super::subdiagram::NumericG::new(v));
        s.globals.apply_state = ApplyState(2);
        s.public_variable_mut(v).transforms[2] = 0.25;
        let cache = s.state_cache(&sub, false);
        assert_eq!(cache.variable_values, vec![(v, 2.75)]);
        s.public_variable_mut(v).transforms[2] = 1.0;
        s.restore_state_from_cache(&cache, &mut sub, RESTORE_DETAIL_1);
        assert_eq!(s.public_variable(v).transforms[2], 0.25);
        assert_eq!(s.public_variable(v).value_in(ApplyState(2)), 2.75);
    }

    /// In the state 4, the restore of a variable member writes slot 0 as `x − start − t1` (`set_value(x, true)`,
    /// 0x59a410), thus the value of the state 4 is the saved value again.
    #[test]
    fn the_restore_in_the_state_4_writes_slot_0_of_a_variable() {
        let (mut s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        s.app.variables.borrow_mut().insert(99, 2.5);
        let v = s.add_free_variable(dcm_types::AppPtr::from_addr(99));
        sub.g.push(super::super::subdiagram::NumericG::new(v));
        s.globals.apply_state = ApplyState(4);
        s.public_variable_mut(v).transforms[0] = 0.5;
        s.public_variable_mut(v).transforms[1] = 0.125;
        let cache = s.state_cache(&sub, false);
        assert_eq!(cache.variable_values, vec![(v, 3.125)]);
        s.public_variable_mut(v).transforms[0] = -1.0;
        s.restore_state_from_cache(&cache, &mut sub, RESTORE_DETAIL_0);
        assert_eq!(s.public_variable(v).transforms[0], 0.5);
        assert_eq!(s.public_variable(v).transforms[1], 0.125);
        assert_eq!(s.public_variable(v).value_in(ApplyState(4)), 3.125);
    }
}
