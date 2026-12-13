//! The query slots of the interface that the generated sessions call as steps: 116
//! (`get_high_level_value_from_app`), 134 thru 136 (the d node queries), and 140 thru 145 (the g node queries).

use dcm_frustum::app::Application;

use super::interface::DArg;
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, FixedState, GNode};

/// Bit 11 of the flag word +296 of a d node: `DCM2_d_node::set_pgm_redundant_bond` (0x40b270) writes it
const PGM_REDUNDANT_BOND: u32 = 0x800;

/// `CSWTCH_282` (0xba3080): the internal status of the interface for the internal statuses 0 thru 16. The statuses 8
/// and 9 give 8, and each status after 9 gives the status minus one. A status that is more than 16 (unsigned) gives 15.
const PGM_STATUS: [i32; 17] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 8, 9, 10, 11, 12, 13, 14, 15];

/// Return the internal status of the interface (`CSWTCH_282`) of the internal status `status`. O(1).
fn pgm_status(status: i32) -> i32 {
    usize::try_from(status)
        .ok()
        .and_then(|i| PGM_STATUS.get(i))
        .copied()
        .unwrap_or(15)
}

/// `DCM2_is_interpolation_point(g, data, other)` (0x383c90) with the geometry type `g` of the curve, the constraint
/// type `kind` of the dimension data (+8), and the geometry type `other` of the other g node. O(1).
///
/// The types 18 thru 22, 36, and 43 give `true`. The types 0 and 7 give `true` unless the two geometries are lines. The
/// type 6 gives `true` if the curve is a point or the other g node is a point. Each other type gives `false`.
const fn is_interpolation_point(g: i32, kind: i32, other: i32) -> bool {
    if kind < 0 || kind > 0x2b {
        return false;
    }
    let bit = 1_u64 << kind;
    if bit & 0x810_007C_0000 != 0 {
        return true;
    }
    if bit & 0x81 != 0 {
        return !(g == 1 && other == 1);
    }
    if kind != 6 {
        return false;
    }
    g == 0 || other == 0
}

impl<F: Application> System<F> {
    /// The internal status of the d node argument `d` (`DCM2_s_node::status`): a d node of a partition in the apply
    /// state of the g2 globals of its partition, a high-level node in that of the main partition. O(1).
    fn d_arg_status(&self, d: DArg) -> i32 {
        match d {
            DArg::Loop(h) => self.high_level_status(h),
            DArg::D(d) => {
                let p = self.partition_of_d(d);
                self.d_nodes[d].s_status[status_slot(self.partition_g2(p).apply_state.0)]
            }
        }
    }

    /// Slot 116 `get_high_level_value_from_app(d, &value)` (0x811700) of the high-level node `h`:
    /// `update_cache_for_PGM(full)` (0x80e160) with `full` for the `e_status` (+2788) 0 of the main partition, then
    /// the value (+336). The status is 0. O(1).
    pub fn pgm_high_level_value(&mut self, h: Id<super::loops::HighLevelD>) -> f64 {
        let full = self.partitions[self.main].e_status == 0;
        self.update_cache_for_pgm(h, full);
        self.pgm.nodes[h].value
    }

    /// Slot 116 for a d node of a partition: slot 169 (`get_pgm_high_level_d_node`) gives null, and the original reads
    /// a null pointer.
    ///
    /// # Panics
    ///
    /// Always.
    pub fn pgm_high_level_value_of_d(&self) -> ! {
        not_ported(
            "get_high_level_value_from_app of a d node that is not a high-level node (a null pointer)",
            0x81_1700,
        )
    }

    /// Slot 134 `variable_dimension(d)` (0x80ebd0): `true` for a loop node (slot 121) with a variable g node (+400).
    /// O(1).
    #[must_use]
    pub fn pgm_variable_dimension(&self, d: Option<DArg>) -> bool {
        matches!(d, Some(DArg::Loop(h)) if self.pgm.nodes[h].variable.is_some())
    }

    /// Slot 135 `d_internal_status(d)` (0x811c50): `CSWTCH_282` of the internal status, or 15 for a null node. O(1).
    #[must_use]
    pub fn pgm_d_internal_status(&self, d: Option<DArg>) -> i32 {
        d.map_or(15, |d| pgm_status(self.d_arg_status(d)))
    }

    /// Slot 136 `d_has_good_solved_internal_status(d)` (0x811d30): `DCM2_v_node::good_solved_internal_status`
    /// (0xb86140), the internal status 11 thru 15 (an unsigned compare). `false` for a null node. O(1).
    #[must_use]
    pub fn pgm_d_good_solved(&self, d: Option<DArg>) -> bool {
        d.is_some_and(|d| (self.d_arg_status(d) as u32).wrapping_sub(11) <= 4)
    }

    /// The internal status of the g node `g` in the apply state of the g2 globals of its partition. O(1).
    fn g_arg_status(&self, g: Id<GNode>) -> i32 {
        let p = self.partition_of(g);
        self.g_nodes[g].s_status[status_slot(self.partition_g2(p).apply_state.0)]
    }

    /// Slot 140 `g_identify(g)` (0x811ee0, `DCM2_idim_sys_manager::g_identify` 0x817860): the geometry type (+24), or
    /// 4 for an offset node (slot 12 of the node data). 0 for a null node. O(1).
    #[must_use]
    pub fn pgm_g_identify(&self, g: Option<Id<GNode>>) -> i32 {
        let Some(g) = g else {
            return 0;
        };
        if self.g_nodes[g].offset_parent.is_some() {
            return 4;
        }
        self.geometry(g).kind.0
    }

    /// Slot 141 `g_external_status(g)` (0x80e930): the public status (+496), or 0 for a null node. O(1).
    #[must_use]
    pub fn pgm_g_external_status(&self, g: Option<Id<GNode>>) -> i32 {
        g.map_or(0, |g| self.g_nodes[g].status)
    }

    /// Slot 142 `g_internal_status(g)` (0x811cc0): `CSWTCH_282` of the internal status, or 15 for a null node. O(1).
    #[must_use]
    pub fn pgm_g_internal_status(&self, g: Option<Id<GNode>>) -> i32 {
        g.map_or(15, |g| pgm_status(self.g_arg_status(g)))
    }

    /// Slot 143 `g_has_good_solved_internal_status(g)` (0x811f50): `true` for a fixed node (+140 is 0), else
    /// `DCM2_g_node_util::good_solved_internal_status` (0x603c20), the internal status 11 thru 13. `false` for a null
    /// node. O(1).
    #[must_use]
    pub fn pgm_g_good_solved(&self, g: Option<Id<GNode>>) -> bool {
        g.is_some_and(|g| {
            self.g_nodes[g].fixed == FixedState::FIXED || (self.g_arg_status(g) as u32).wrapping_sub(11) <= 2
        })
    }

    /// Slot 144 `is_fixed(g)` (0x80e980): +140 is 0. `false` for a null node. O(1).
    #[must_use]
    pub fn pgm_is_fixed(&self, g: Option<Id<GNode>>) -> bool {
        g.is_some_and(|g| self.g_nodes[g].fixed == FixedState::FIXED)
    }

    /// Slot 153 `is_fixed(p)` (0x80e4e0) of a p node: its fixed state (+248) is 0. The step gives `false` for a null
    /// node with no call. O(1).
    #[must_use]
    pub fn pgm_p_is_fixed(&self, p: Id<crate::system::p_node::PNode>) -> bool {
        self.p_nodes.nodes[p].fixed == FixedState::FIXED
    }

    /// The bond of `d` for `g` in the slots 163 and 164 (0x8125b0, 0x813fc0): the first bond (+120) if `g` is the g
    /// node of its list or the first reference of `d` (+256, `initial_g_node`), else the second bond (+64 of
    /// the first) if `g` is the g node of its list or the second reference (+264). `None` for each other g node. O(1).
    fn bond_of_reference(&self, d: Id<DNode>, g: Id<GNode>) -> Option<Id<crate::system::nodes::Bond>> {
        let [h1, h2] = self.d_nodes[d].bonds;
        [h1, h2]
            .into_iter()
            .find(|&h| self.bonds[h].g_node == g || self.initial_g_node(h) == g)
    }

    /// Slot 164 `get_t_node(d, g, free, make)` (0x813fc0): the t node of the bond of `d` on `g` (+80). O(1).
    ///
    /// The bond is that of `bond_of_reference`. A bond with no t node, or no such bond, gives null with no `make`.
    ///
    /// # Panics
    ///
    /// For a bond with a t node: the tests of the original (with `free`, the bit 0 of +32 of the freedom of the t
    /// node, then slot 55 of the t node) have no port. With `make` (`DCM2_idim_sys_manager::t_parameter_node`,
    /// 0xaf7f50).
    pub fn pgm_get_t_node(&self, d: Id<DNode>, g: Id<GNode>, make: bool) -> Option<Id<GNode>> {
        if self
            .bond_of_reference(d, g)
            .and_then(|h| self.bonds[h].t_node)
            .is_some()
        {
            not_ported(
                "get_t_node of a bond with a t node (the freedom test and slot 55 of the t node)",
                0x81_3fc0,
            );
        }
        if make {
            not_ported(
                "get_t_node with make (DCM2_idim_sys_manager::t_parameter_node, 0xaf7f50)",
                0x81_3fc0,
            );
        }
        None
    }

    /// Slot 166 `has_interpolation_help_parameters(g, d, values)` (0x814e50): the two help parameters of `d` if `d`
    /// has one geometry `g` and `g` is an interpolation curve of it, else `None` (the result 0 with no write). O(1).
    ///
    /// The tests of slot 165 ([`Self::pgm_interpolation_help_parameter`]), with `get_g_of_d(d, 1)` that gives 1 and
    /// `DCM2_is_interpolation_point` of the geometry of `g` two times. Then `DCM2_idim_sys_manager::help_parameters(d,
    /// values)` (0x692b90) writes the two values ([`Self::defined_help_parameters`]). For an end with no help object,
    /// the original writes the unset local of `DCM2_dimension_data::dimension_parameter` (0x384810), and the port
    /// writes [`crate::system::curves::DEFINED_HELP_PARAMETER`].
    pub fn pgm_interpolation_help_parameters(&self, g: Id<GNode>, d: Id<DNode>) -> Option<[f64; 2]> {
        let kind = self.geometry(g).kind.0;
        if !(matches!(kind, 4 | 5) || (18..=21).contains(&kind)) {
            return None;
        }
        if !self.has_help_parameter_on(d, g) {
            return None;
        }
        if self.get_g_of_d(d, 1).count != 1 {
            return None;
        }
        if !is_interpolation_point(kind, self.d_nodes[d].data.kind.0, kind) {
            return None;
        }
        Some(
            self.defined_help_parameters(crate::system::curves::HelpDimension::D(d))
                .1,
        )
    }

    /// The test of the slots 165 and 166 on the dimension data of `d`: slot 16 (`enquire_help_point(geometry)`,
    /// 0x382d00) gives the help object of the first end whose geometry is that of `g` (`matches_fp`, end 0 first) and
    /// that has a help point, and its slot 19 is not null only for a help parameter. O(1).
    fn has_help_parameter_on(&self, d: Id<DNode>, g: Id<GNode>) -> bool {
        let geometry = self.g_nodes[g].geometry;
        let data = &self.d_nodes[d].data;
        self.d_ends(d)
            .iter()
            .position(|&e| self.matches_fp(self.g_nodes[e].geometry, geometry))
            .is_some_and(|end| data.help_points[end] && data.parameters[end].is_some())
    }

    /// Slot 163 `get_p_node(d, g, application, make)` (0x8125b0): the p node of the bond of `d` on `g`. O(1).
    ///
    /// The bond is that of `bond_of_reference`. The p node of the bond (+88) is the result if `application` is clear or the p node has the bit
    /// [`crate::system::p_node::APPLICATION`], and if `DCM2_p_node::system_for_PGM(false)` (0x8577a0's bit 3,
    /// [`crate::system::p_node::ASKED`]) is false. With `make`, the other cases call
    /// `DCM2_idim_sys_manager::parameter_node(null, g, d, true)` (0x692d20).
    ///
    /// # Panics
    ///
    /// For the paths with `make`: the system p node of `parameter_node(…, true)` (0x8577a0) has no port.
    pub fn pgm_get_p_node(
        &self,
        d: Id<DNode>,
        g: Id<GNode>,
        application: bool,
        make: bool,
    ) -> Option<Id<crate::system::p_node::PNode>> {
        use crate::system::p_node::{APPLICATION, ASKED};
        let make_node = || -> ! {
            not_ported(
                "get_p_node with make (DCM2_idim_sys_manager::parameter_node with a system p node)",
                0x81_25b0,
            )
        };
        let p = self
            .bond_of_reference(d, g)
            .and_then(|h| self.p_nodes.by_bond.get(&h).copied());
        if let Some(p) = p {
            let flags = self.p_nodes.nodes[p].flags;
            if !application || flags & APPLICATION != 0 {
                if flags & ASKED != 0 {
                    return Some(p);
                }
                if make {
                    make_node();
                }
                return None;
            }
        }
        if make {
            make_node();
        }
        None
    }

    /// Slot 165 `has_interpolation_help_parameter(g, d, &value)` (0x813bf0): the help parameter of `d` on `g` if `g`
    /// is an interpolation curve of `d`, else `None` (the result 0 with no write). O(1).
    ///
    /// The tests in sequence: `g` has a geometry and `d` has dimension data (slot 40); the geometry is
    /// `DCM2_is_application_parameterised` (0x5c8b70: the types 4, 5, and 18 thru 21); slot 16 of the data gives the
    /// help object of the end on the geometry, and its slot 19 the help parameter (a help vector gives null);
    /// `DCM2_idim_sys_manager::get_g_of_d(d, 2)` gives 2; and `DCM2_is_interpolation_point` (0x383c90) of the geometry,
    /// the data, and the geometry of the other g node. Then `DCM2_idim_sys_manager::help_parameter(g, d)` (0x692b30)
    /// gives the value.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::enquire_help_parameter`].
    pub fn pgm_interpolation_help_parameter(&mut self, g: Id<GNode>, d: Id<DNode>) -> Option<f64> {
        let kind = self.geometry(g).kind.0;
        if !(matches!(kind, 4 | 5) || (18..=21).contains(&kind)) {
            return None;
        }
        if !self.has_help_parameter_on(d, g) {
            return None;
        }
        let walk = self.get_g_of_d(d, 2);
        if walk.count != 2 {
            return None;
        }
        let node_of = |entry: &(usize, crate::system::queries::Walked, dcm_types::AppPtr)| match entry.1 {
            crate::system::queries::Walked::G(x) | crate::system::queries::Walked::V(x) => Some(x),
            _ => None,
        };
        let first = walk.written.first().and_then(node_of)?;
        let second = walk.written.get(1).and_then(node_of)?;
        let other = if second == g { first } else { second };
        let d_kind = self.d_nodes[d].data.kind.0;
        if !is_interpolation_point(kind, d_kind, self.geometry(other).kind.0) {
            return None;
        }
        Some(self.help_parameter(g, crate::system::curves::HelpDimension::D(d)))
    }

    /// Slot 17 `get_loop_d_value(app, &value)` (0x80f120, `DCM2_idim_sys_manager::get_loop_d_value` 0x68f4a0): the
    /// frustum function `dimension_value` of the pointer `app` (`DCM2_idimension_system::get_loop_d_value`, 0x829ce0,
    /// on the main partition), then the two checkers go. `None` (the status 2) for a null pointer, with the checkers
    /// gone too. O(1).
    pub fn pgm_loop_value_of_pointer(&mut self, app: dcm_types::AppPtr) -> Option<f64> {
        let value = (!app.is_null()).then(|| self.app.dimension_value(app));
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        value
    }

    /// Slot 117 `can_update_rigid_offset_value(d, type)` (0x813d40): `true` with the option 10430
    /// (`INCREMENTAL_RIGID_DIMENSION_UPDATE`). Else for the type 0 the `e_status` (+2788) of the partition of `d` is
    /// not 1, and for another type `do_full_update` (0x63a8f0) of that partition with the manager call of the type
    /// (`manager_call`, 0x689190). O(1).
    pub fn pgm_can_update_rigid_offset_value(&self, d: DArg, kind: i32) -> bool {
        if self.globals.options.get(10_430) != 0 {
            return true;
        }
        let p = match d {
            DArg::Loop(_) => self.main,
            DArg::D(d) => self.partition_of_d(d),
        };
        if kind == 0 {
            return self.partitions[p].e_status != 1;
        }
        self.do_full_update(p, super::interface::manager_call(kind))
    }

    /// Slot 137 `d_satisfied(d)` (0x811d90): slot 107 (`satisfied(0, 0, false)`) of `d`, or 0 for a null node. O(1),
    /// plus the measure.
    pub fn pgm_d_satisfied(&mut self, d: Option<DArg>) -> bool {
        match d {
            None => false,
            Some(DArg::Loop(h)) => self.loop_node_satisfied(h),
            Some(DArg::D(d)) => self.d_node_satisfied(d),
        }
    }

    /// Slot 195 `transform(&T, g)` (0x813220): the seven doubles of the `D3U_trans2` T of the application after the
    /// call, with T zero before it. O(1), plus the enquiry.
    ///
    /// `DCM2_idim_sys_manager::transform(g, M, &o1, &o2, &l1, null)` (0x692a40) is
    /// `DCM2_idimension_system::transform(true, g, …)` on the partition of `g` ([`System::enquire_transform`]). Then
    /// `set_transform(M, null, null, null)` (0xb5da20, the tolerance 1e-16) keeps the zero offsets and the zero scale of T, then `then_scale(l1)`,
    /// `then_offset_1(o1)`, and `then_offset_2(o2)`.
    ///
    /// # Panics
    ///
    /// For the panics of [`System::enquire_transform`].
    pub fn pgm_transform(&mut self, g: Id<GNode>) -> [f64; 7] {
        let enquiry = self.enquire_transform(g, [true, true, true, false]);
        let [o1, o2, l1, _] = enquiry.values;
        let mut t = d3u::geom::Trans2::from_mutable_matrix(&d3u::geom::Transform2(enquiry.matrix), 0.0, 0.0, 0.0);
        t.then_scale(l1);
        t.then_offset_1(o1);
        t.then_offset_2(o2);
        t.values()
    }

    /// Slot 146 `is_copy(g)` (0x80e4d0): slot 304 (`rigid_copy_base`) of `g`, which is 0 for each node that is not a
    /// copy node (0x31d7c0). O(1).
    ///
    /// # Panics
    ///
    /// For a copy node: `DCM2_copy_g_node::rigid_copy_base` (0x31d4d0) has no port.
    #[must_use]
    pub fn pgm_is_copy(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].copy_of.is_some() {
            not_ported("is_copy of a copy node (DCM2_copy_g_node::rigid_copy_base)", 0x31_d4d0);
        }
        false
    }

    /// Slot 147 `has_application_bonds_onto(g)` (0x812070): `false` for a null node. `true` for a node with the fixed
    /// state 0 or 1 (+140), or with a drag status (`being_dragged_directly(false)`, 0x42ecb0). Else `true` if a bond
    /// of `g` (+168, from the head) has a d node with no bit 11 of +296 (`pgm_redundant_bond`) whose dimension data has
    /// no bit 0x20 of +120. O(b) in the bonds.
    #[must_use]
    pub fn pgm_has_application_bonds_onto(&self, g: Option<Id<GNode>>) -> bool {
        let Some(g) = g else {
            return false;
        };
        if (self.g_nodes[g].fixed.0 as u32) <= 1 || self.drag_status(g) != 0 {
            return true;
        }
        crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let d = &self.d_nodes[self.bonds[h].d_node];
                d.flags & 0x800 == 0 && d.data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0
            })
    }

    /// Slot 149 `extended(g)` (0x813b50): for a geometry with none of the type bits 0xA703800, slot 108
    /// (`parametric_lower_extension`) or slot 109 (`parametric_upper_extension`) is not null. Only a parametric curve
    /// of the application keeps extensions in the port. `false` for a null node. O(1).
    #[must_use]
    pub fn pgm_extended(&self, g: Option<Id<GNode>>) -> bool {
        let Some(g) = g else {
            return false;
        };
        let geometry = self.geometry(g);
        if geometry.type_bit & 0x0A70_3800 != 0 {
            return false;
        }
        geometry
            .parametric
            .as_deref()
            .is_some_and(|p| p.lower.is_some() || p.upper.is_some())
    }

    /// Slot 150 `share_offset_tree(a, b)` (0x812120): `false` if a node is null or not a geometry (the type bits
    /// 0xA703800), else [`Self::shares_offset_tree`]. O(k) in the depth of the offset tree.
    #[must_use]
    pub fn pgm_share_offset_tree(&self, a: Option<Id<GNode>>, b: Option<Id<GNode>>) -> bool {
        let (Some(a), Some(b)) = (a, b) else {
            return false;
        };
        let geometry = |g: Id<GNode>| self.geometry(g).type_bit & 0x0A70_3800 == 0;
        geometry(a) && geometry(b) && self.shares_offset_tree(a, b)
    }

    /// Slot 139 `pgm_pointer(d)` (0x811e70, `DCM2_idim_sys_manager::pgm_pointer` 0x817500): the application pointer
    /// (+312) of a high-level node (slot 168), else null. O(1).
    #[must_use]
    pub fn pgm_d_pointer(&self, d: Option<DArg>) -> dcm_types::AppPtr {
        match d {
            Some(DArg::Loop(h)) => self.pgm.nodes[h].app,
            _ => dcm_types::AppPtr::NULL,
        }
    }

    /// `DCM2_idim_sys_manager::full_evaluation_required(stack, type)` (0x817a50) of slot 223 and of
    /// `on_pgm_compute_start`: `true` for the type 1. Else `false` for an empty stack, and if the last command (+2800)
    /// of each partition of the stack is 1, 2, or 6 for the types 2 and 3, 4 or 7 for the type 6, and 3 or 5 for the
    /// types 4 and 5. Each other type gives `true`. O(p).
    #[must_use]
    pub fn pgm_full_evaluation_required(&self, kind: i32) -> bool {
        if kind == 1 {
            return true;
        }
        let stack = self.stack_partitions();
        if stack.is_empty() {
            return false;
        }
        let all = |ok: &dyn Fn(i32) -> bool| stack.iter().all(|&p| ok(self.partitions[p].last_command));
        match kind {
            2 | 3 => !all(&|c| matches!(c, 1 | 2 | 6)),
            6 => !all(&|c| matches!(c, 4 | 7)),
            4 | 5 => !all(&|c| matches!(c, 3 | 5)),
            _ => true,
        }
    }

    /// The entry of the geometry of `g` in the geometry positions cache (manager globals +352), or `None` with no
    /// cache, for a node that is not a geometry (the type bits 0xA703800), or for a geometry with no entry (+384). O(1).
    fn solved_cache_entry(&self, g: Id<GNode>) -> Option<usize> {
        self.pgm.positions.as_ref()?;
        let geometry = self.geometry(g);
        if geometry.type_bit & 0x0A70_3800 != 0 {
            return None;
        }
        geometry.position_cache.and_then(|i| usize::try_from(i).ok())
    }

    /// Slot 107 `solved_cache(g)` (0x80ec40): the byte +48 (`solved`) of the entry of the geometry of `g` in the
    /// geometry positions cache, or `false` (refer to `solved_cache_entry`). O(1).
    #[must_use]
    pub fn pgm_solved_cache(&self, g: Id<GNode>) -> bool {
        self.solved_cache_entry(g)
            .and_then(|i| self.pgm.positions.as_ref()?.geometry.get(i))
            .is_some_and(|entry| entry.solved)
    }

    /// Slot 108 `set_solved_cache(g, solved)` (0x80ecc0): the byte +48 of the entry of the geometry of `g` gets
    /// `solved`. No change without an entry. O(1).
    pub fn pgm_set_solved_cache(&mut self, g: Id<GNode>, solved: bool) {
        let Some(i) = self.solved_cache_entry(g) else {
            return;
        };
        if let Some(entry) = self.pgm.positions.as_mut().and_then(|c| c.geometry.get_mut(i)) {
            entry.solved = solved;
        }
    }

    /// Slot 94 `needs_undo(mode, &out)` (0x8110d0, `DCM2_idim_sys_manager::needs_undo` 0x817940): `true` if a
    /// partition of the list, from the head, needs the undo of the mode ([`Self::needs_undo`]). The walk stops at the
    /// first. O(p).
    #[must_use]
    pub fn pgm_needs_undo(&self, mode: dcm_types::enums::UndoMode) -> bool {
        self.partition_list.iter().any(|&p| self.needs_undo(p, mode))
    }

    /// `DCM_status_d` of the high-level node `h` (`DCM2_idim_sys_manager::status(DCM2_d_node *)`, 0x6926a0): the
    /// public status +216 with the two conversions of the status version, as [`Self::status_d`]. O(1).
    #[must_use]
    pub fn status_high_level(&self, h: Id<super::loops::HighLevelD>) -> i32 {
        self.version_d_status(self.pgm.nodes[h].status)
    }

    /// The geometry reads of the slots 172 thru 176 (`point_point` 0x8128b0, `line_point` 0x812930, `line_direction`
    /// 0x8129b0, `circle_centre` 0x812a20, and `circle_radius` 0x812aa0), with the manager functions 0x816470 thru
    /// 0x816740: the substitute of `g` (`DCM2_idimension_system::find_substitute`, which reads the stack +2408, and
    /// the dependee solver +2864) gives the geometry, then slot 50, 51, 52 (`(true, true)`, normalised as a
    /// `D3U_dir2`), 53, or 54 with `true`. The two stacks of the substitutes exist only during the solve of a
    /// partition, thus the geometry is that of `g`. The result is the pair of coordinates (a radius in the first).
    /// O(1).
    ///
    /// The slots 177 thru 180 of an ellipse take the same steps (`ellipse_centre` 0x812b00, `ellipse_direction`
    /// 0x812b80, `ellipse_major_radius` 0x812bf0, and `ellipse_minor_radius` 0x812c50, with the manager functions
    /// `ellipse_centre`, `ellipse_direction`, `ellipse_major_radius`, and `ellipse_minor_radius`): slot 55, 56
    /// (`(true, true)`, normalised as a `D3U_dir2`), 57, or 58 of the geometry with `true`.
    ///
    /// # Panics
    ///
    /// In a compute of the PGM (the manager globals byte +370), where the substitutes can exist, and for the slots 177
    /// thru 180 of a geometry that is not an ellipse of its own (an offset ellipse and a copy have other slots).
    #[must_use]
    pub fn pgm_geometry_read(&self, index: usize, g: Id<GNode>) -> [f64; 2] {
        if self.pgm.in_compute {
            not_ported(
                "a geometry read of the interface in a compute of the PGM (find_substitute with the stack +2408)",
                0x81_6470,
            );
        }
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        if (177..=180).contains(&index)
            && (geometry.kind != GeometryKind::ELLIPSE || self.geometry(g).original.is_some())
        {
            not_ported(
                "an ellipse read of the interface (the slots 177 thru 180) of a geometry that is not an ellipse",
                0x81_2b00,
            );
        }
        let v = match index {
            172 | 175 => geometry.value(&view),
            173 => geometry.line_base_point(&view),
            174 => geometry.line_direction(&view, true, true).normalised(),
            177 => geometry.ellipse_centre(&view, true),
            178 => geometry.ellipse_direction(&view, true, true).normalised(),
            179 => return [geometry.ellipse_major_radius(&view, true), 0.0],
            180 => return [geometry.ellipse_minor_radius(&view, true), 0.0],
            _ => return [geometry.radius(&view), 0.0],
        };
        [v.x, v.y]
    }

    /// Slot 181 `parametric_limits(&hi, &lo, g)` (0x812cb0): `DCM2_idim_sys_manager::external_parameter_limits`
    /// (0x816b20) on the substitute of `g`, as [`Self::pgm_geometry_read`]: slot 66 of the geometry
    /// (`parametric_limits`), and if its result is `false`, slot 68 (`external_parameter_limits`). The result is the
    /// two limits (hi, lo) and the result byte of the slot. O(1).
    ///
    /// The interface disables the extensions of the geometry (`DCM2_disable_parametric_extensions`) if an extension
    /// (slots 108 and 109) has the byte +41. A geometry of the port has no extension, thus slot 66 gives the limits
    /// with no extension. An ellipse gives 2π and 0.0 with `false` (0x43c250), and slot 68 of an ellipse (0x43dd50)
    /// gives the same with `false`.
    ///
    /// # Panics
    ///
    /// For a null node and a node that is not a geometry (the result 0 with no output), in a compute of the PGM, and
    /// for slot 68 of a curve that is not an ellipse (the knots of a spline and slot 70).
    #[must_use]
    pub fn pgm_parametric_limits(&self, g: Option<Id<GNode>>) -> (f64, f64, u8) {
        let Some(g) = g.filter(|&g| !self.geometry(g).is_not_geometry()) else {
            not_ported(
                "parametric_limits of a null node or of a node that is not a geometry (no output)",
                0x81_2cb0,
            );
        };
        if self.pgm.in_compute {
            not_ported(
                "a geometry read of the interface in a compute of the PGM (find_substitute with the stack +2408)",
                0x81_6b20,
            );
        }
        let geometry = self.bond_geometry(g);
        if !matches!(
            geometry.kind,
            GeometryKind::ELLIPSE | GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC
        ) {
            not_ported(
                "parametric_limits of a geometry that is not an ellipse, a spline, a conic, or a parametric curve",
                0x81_6b20,
            );
        }
        let limits = geometry.spline_limits();
        if limits.limited {
            return (limits.hi, limits.lo, 1);
        }
        if geometry.kind != GeometryKind::ELLIPSE {
            not_ported(
                "external_parameter_limits (slot 68) of a curve with no limits that is not an ellipse",
                0x81_6b20,
            );
        }
        (limits.hi, limits.lo, 0)
    }

    /// Slot 182 `parametric_accuracy(g, &accuracy)` (0x80e9e0): `None` (the result 0 with no output) for a null node,
    /// a node that is not a geometry, and a geometry that is not a parametric curve of the application (the type 4).
    /// O(1).
    ///
    /// # Panics
    ///
    /// For a parametric curve of the application: slot 187 of the geometry (`parametric_accuracy`).
    #[must_use]
    pub fn pgm_parametric_accuracy(&self, g: Option<Id<GNode>>) -> Option<f64> {
        let g = g?;
        let geometry = self.geometry(g);
        if geometry.is_not_geometry() || geometry.kind != GeometryKind::PARAMETRIC {
            return None;
        }
        not_ported(
            "parametric_accuracy of a parametric curve of the application (slot 187 of the geometry)",
            0x80_e9e0,
        );
    }

    /// Slot 183 `parametric_is_periodic(g)` (0x80ea80): the opposite of slot 70 of the geometry (`has_limits`). O(1).
    ///
    /// An ellipse (0x43d9d0) has limits only with an extension, which a geometry of the port does not have, thus the
    /// result is 1. A spline, a conic, and a parametric curve (`DCM2_parametric::has_limits`, 0x7704f0) have limits
    /// with the byte +424 (the result of slot 66) or with an extension.
    ///
    /// # Panics
    ///
    /// For a null node (the original reads through it), and for a geometry that is not an ellipse, a spline, a conic,
    /// or a parametric curve.
    #[must_use]
    pub fn pgm_parametric_is_periodic(&self, g: Option<Id<GNode>>) -> u8 {
        let Some(g) = g.filter(|&g| !self.geometry(g).is_not_geometry()) else {
            not_ported(
                "parametric_is_periodic of a null node or of a node that is not a geometry",
                0x80_ea80,
            );
        };
        let geometry = self.bond_geometry(g);
        match geometry.kind {
            GeometryKind::ELLIPSE => 1,
            GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC => {
                u8::from(!geometry.spline_limits().limited)
            }
            _ => not_ported(
                "parametric_is_periodic of a geometry that is not an ellipse, a spline, a conic, or a parametric curve",
                0x80_ea80,
            ),
        }
    }

    /// Slot 184 `parametric_is_regenerated(g)` (0x812de0): `DCM2_g_node::a_regenerated_parametric(g, false)`. O(1).
    ///
    /// # Panics
    ///
    /// For a null node (the original reads through it).
    #[must_use]
    pub fn pgm_parametric_is_regenerated(&self, g: Option<Id<GNode>>) -> u8 {
        let Some(g) = g else {
            not_ported("parametric_is_regenerated of a null node", 0x81_2de0);
        };
        u8::from(self.a_regenerated_parametric(g, false))
    }

    /// Slot 185 `parametric_period(g)` (0x812e30): `DCM2_idim_sys_manager::parametric_period` (0x816c00), slot 71
    /// of the geometry of the substitute of `g` (refer to [`Self::pgm_geometry_read`]), or 0.0 for a null node. A
    /// conic gives 0.0 (`DCM2_conic::parametric_period`, 0x3056c0), and the other curves the period of
    /// `BondGeometry::parametric_period`. O(1).
    ///
    /// # Panics
    ///
    /// In a compute of the PGM, and for a geometry that is not an ellipse, a spline, a conic, or a parametric curve.
    #[must_use]
    pub fn pgm_parametric_period(&self, g: Option<Id<GNode>>) -> f64 {
        let Some(g) = g else {
            return 0.0;
        };
        if self.pgm.in_compute {
            not_ported(
                "a geometry read of the interface in a compute of the PGM (find_substitute with the stack +2408)",
                0x81_6c00,
            );
        }
        let geometry = self.bond_geometry(g);
        match geometry.kind {
            GeometryKind::CONIC => 0.0,
            GeometryKind::ELLIPSE | GeometryKind::SPLINE | GeometryKind::PARAMETRIC => geometry.parametric_period(),
            _ => not_ported(
                "parametric_period of a geometry that is not an ellipse, a spline, a conic, or a parametric curve",
                0x81_6c00,
            ),
        }
    }

    /// Slot 186 `parametric_direction(&d, g)` (0x812e90): `DCM2_idim_sys_manager::parametric_direction`, slot 65 of
    /// the geometry of the substitute of `g` (refer to [`Self::pgm_geometry_read`]) with `(true, true)`, as a
    /// `D3U_dir2` (0xb5b430). A null node gives the start value (1, 0). O(1), plus the evaluator of a spline.
    ///
    /// # Panics
    ///
    /// In a compute of the PGM, and for a geometry that is not a spline, a conic, or a parametric curve (slot 65 of
    /// an ellipse is `DCM2_parametric::parametric_direction`, 0x771b40, which the port has for no ellipse).
    #[must_use]
    pub fn pgm_parametric_direction(&self, g: Option<Id<GNode>>) -> [f64; 2] {
        let Some(g) = g else {
            return [1.0, 0.0];
        };
        if self.pgm.in_compute {
            not_ported(
                "a geometry read of the interface in a compute of the PGM (find_substitute with the stack +2408)",
                0x81_2e90,
            );
        }
        let geometry = self.bond_geometry(g);
        if !matches!(
            geometry.kind,
            GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC
        ) {
            not_ported(
                "parametric_direction of a geometry that is not a spline, a conic, or a parametric curve",
                0x81_2e90,
            );
        }
        let view = self.bond_globals().view;
        let d = geometry.direction(&view).normalised();
        [d.x, d.y]
    }

    /// Slot 98 `has_undo_for_dynamic_set(g, &set)` (0x811290): bit 0 of the flag word +372 of the geometry of `g`
    /// (`DCM2_geometry::flag(0)`, 0x5c8b90), which slot 75 (`set_undo_for_dynamic`) writes. The status is 0. O(1).
    ///
    /// # Panics
    ///
    /// For a node with a type bit of 0xA703800 (not a geometry): the original gives the status 1 and does not write
    /// the output.
    #[must_use]
    pub fn pgm_has_undo_for_dynamic_set(&self, g: Id<GNode>) -> bool {
        let geometry = self.geometry(g);
        if geometry.is_not_geometry() {
            not_ported(
                "has_undo_for_dynamic_set of a node that is not a geometry (the status 1)",
                0x81_1290,
            );
        }
        geometry.flags_372 & 1 != 0
    }

    /// Slot 99 `set_undo_for_dynamic(g, on, bonds)` (0x80e6e0): slot 75 of `g` with (`on`, `bonds`, true), as in
    /// the module `undo_dynamic`. The status is 0. O(m) in the members of a set and its split sets.
    ///
    /// # Panics
    ///
    /// For a node with a type bit of 0xA703800 (the status 1), and for `on` false with `bonds`: then the base function
    /// (0x5ee770) calls slot 114 (`set_undo_for_dynamic(false)`) of the d node of each bond of the node.
    pub fn pgm_set_undo_for_dynamic(&mut self, g: Id<GNode>, on: bool, bonds: bool) {
        if self.geometry(g).is_not_geometry() {
            not_ported(
                "set_undo_for_dynamic of a node that is not a geometry (the status 1)",
                0x80_e6e0,
            );
        }
        if !on && bonds {
            not_ported(
                "set_undo_for_dynamic(false, true) with the d nodes of the bonds (slot 114)",
                0x5e_e770,
            );
        }
        self.set_g_undo_for_dynamic_with(g, on, true);
    }

    /// Slot 24 `remove_application_bond(d)` (0x80f3f0): `DCM2_idim_sys_manager::remove_application_bond(d)`
    /// (0x8173c0). The d node of a system (slot 28) gets slot 29 (`set_status(15, false)`), bit 11 of +296
    /// (`set_pgm_redundant_bond(true)`), and `make_passive`. The status is 0. O(1).
    pub fn pgm_remove_application_bond(&mut self, d: Id<DNode>) {
        self.set_d_status(d, 15);
        self.d_nodes[d].flags |= PGM_REDUNDANT_BOND;
        self.make_passive(d);
    }

    /// Slot 25 `restore_application_bond(d)` (0x80f460): `DCM2_idim_sys_manager::restore_application_bond(d)`
    /// (0x817420). Slot 29 (`set_status(16, false)`), bit 11 of +296 clears (`set_pgm_redundant_bond(false)`), and
    /// slot 53 (`make_active`, 0x3ff160). The status is 0. O(1).
    pub fn pgm_restore_application_bond(&mut self, d: Id<DNode>) {
        self.set_d_status(d, 16);
        self.d_nodes[d].flags &= !PGM_REDUNDANT_BOND;
        self.make_active_internal(d);
    }

    /// Slot 126 `reset_inversion_flag(g)` (0x811990): a circle or a fixed radius circle (the types 2 and 12) gets
    /// `DCM2_geometry::set_current_inverted(false)` (0x663880): bit 2 of +376 clears if the type bit has a bit of
    /// 0x404. The status is 0. O(1).
    pub fn pgm_reset_inversion_flag(&mut self, g: Id<GNode>) {
        let geometry = self.geometry_mut(g);
        if matches!(geometry.kind.0, 2 | 12) && geometry.type_bit & 0x404 != 0 {
            geometry.inversion_376 &= !4;
        }
    }

    /// Slot 39 `vtk_frustum_mode()` (0x80efa0): the value of option 1038200 (`FVTK_FRUSTUM_MODE`). The slot returns
    /// the integer of the option, and its caller reads the low byte. O(1).
    #[must_use]
    pub fn pgm_vtk_frustum_mode(&self) -> i32 {
        self.globals.options.get(crate::options::keys::VTK_FRUSTUM_MODE)
    }

    /// Slot 40 `evaluation_for_x2d()` (0x80e480): `true` if the object +3280 of the main partition is not null. Only
    /// the X2D layer makes that object, and the partition object +3280 is null in the port, thus the result is
    /// `false`. O(1).
    #[must_use]
    pub const fn pgm_evaluation_for_x2d(&self) -> bool {
        false
    }

    /// Slot 105 `pgm_main_solving_loop_flag()` (0x80e4a0): the manager globals byte +371, which slot 106 writes
    /// ([`super::Pgm::main_solving_loop`]). O(1).
    #[must_use]
    pub const fn pgm_main_solving_loop_flag(&self) -> bool {
        self.pgm.main_solving_loop
    }

    /// Slot 210 `current_version_greater_than(major, minor, patch)` (0x813aa0): `true` if the behaviour version of the
    /// system (the version set +24 of the manager globals +72) is more than the given version, in the order of the
    /// major, the minor, and the patch value. O(1).
    #[must_use]
    pub fn pgm_current_version_greater_than(&self, major: i32, minor: i32, patch: i32) -> bool {
        self.behaviour_version() > [major, minor, patch]
    }

    /// Slot 158 `get_r_of_g(g, n, rs)` (0x812370): `DCM2_idim_sys_manager::get_r_of_g(g, 0, null, null)` (0x697990,
    /// [`Self::get_r_of_g`]) gives the count k. With k > 0, a second call writes the k r nodes, and the r nodes that
    /// are not locks (slot 153 `lock_r_node` is null) go into `rs`, at most `n`. The result is the count written. O(k).
    #[must_use]
    pub fn pgm_get_r_of_g(&self, g: Id<GNode>, n: i32) -> Vec<Id<crate::system::nodes::RNode>> {
        let count = self.get_r_of_g(g, 0).count;
        if count <= 0 || n <= 0 {
            return Vec::new();
        }
        let limit = usize::try_from(n).unwrap_or(0);
        self.get_r_of_g(g, count)
            .written
            .into_iter()
            .filter_map(|(_, node, _)| match node {
                crate::system::queries::Walked::R(r) if self.r_nodes[r].lock.is_none() => Some(r),
                _ => None,
            })
            .take(limit)
            .collect()
    }

    /// Slot 155 `get_solved_value(r)` (0x80e520): slot 95 of the r node (`DCM2_r_node::solved_value`,
    /// `r_solved_value`), or 0.0 for a null node. O(1).
    #[must_use]
    pub fn pgm_get_solved_value(&self, r: Option<Id<crate::system::nodes::RNode>>) -> f64 {
        r.map_or(0.0, |r| self.r_solved_value(r))
    }

    /// Slot 161 `is_onto(d, g, identicals)` (0x814180): `true` if one of the first four g nodes of slot 307 of `d`
    /// (`get_g(4, nodes, null)`, the walk of `get_g_of_d` with no part parent) is `g` or has the flag of the walk. The
    /// flag is on `g`, and with `identicals` also on each node of `DCM2_g_node::set_flag_on_identicals(g, flag, stack,
    /// null, false)` (0x5fc6f0): the walk over the active identity bonds, which is the set of
    /// `stack_identicals`. O(n + b) in the identicals.
    ///
    /// # Panics
    ///
    /// For the walks of slot 307 that the port does not have.
    #[must_use]
    pub fn pgm_is_onto(&self, d: Id<DNode>, g: Id<GNode>, identicals: bool) -> bool {
        let flagged = if identicals { self.stack_identicals(g) } else { vec![g] };
        self.d_node_g(d)
            .into_iter()
            .take(4)
            .any(|x| x == g || flagged.contains(&x))
    }

    /// Slot 167 `has_interpolation_help_point(g, d, point)` (0x8126b0): the help point of `d` on `g` if `g` is not a
    /// curve of the parameter types and the other g node of `d` is an interpolation curve of it. `None` gives the
    /// result 0 with no write, and `Some(None)` the result 1 with no write. O(1) plus the geometry reads.
    ///
    /// The tests in sequence: `g` has a geometry, `d` has dimension data (slot 40), the geometry is not
    /// `DCM2_is_application_parameterised` (0x5c8b70), `get_g_of_d(d, 2)` gives 2, and `DCM2_is_interpolation_point`
    /// (0x383c90) of the geometry of `g`, the data, and the geometry of the other g node. Then
    /// `DCM2_idim_sys_manager::help_point(g, d, point)` ([`Self::help_point`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::help_point`].
    pub fn pgm_interpolation_help_point(&mut self, g: Id<GNode>, d: Id<DNode>) -> Option<Option<[f64; 2]>> {
        let kind = self.geometry(g).kind.0;
        if matches!(kind, 4 | 5) || (18..=21).contains(&kind) {
            return None;
        }
        let walk = self.get_g_of_d(d, 2);
        if walk.count != 2 {
            return None;
        }
        let node_of = |entry: &(usize, crate::system::queries::Walked, dcm_types::AppPtr)| match entry.1 {
            crate::system::queries::Walked::G(x) | crate::system::queries::Walked::V(x) => Some(x),
            _ => None,
        };
        let first = walk.written.first().and_then(node_of)?;
        let second = walk.written.get(1).and_then(node_of)?;
        let other = if second == g { first } else { second };
        if !is_interpolation_point(kind, self.d_nodes[d].data.kind.0, self.geometry(other).kind.0) {
            return None;
        }
        Some(self.help_point(g, d).map(|v| [v.x, v.y]))
    }

    /// Slot 162 `is_onto(type, g)` (0x812480): `true` if a node of `DCM2_g_node::stack_all_identicals(g)` has a bond
    /// (+168, each bond) whose d node has the type word `kind` (+236). `false` for a null node. O(n·b) in the
    /// identical nodes and their bonds.
    #[must_use]
    pub fn pgm_is_onto_type(&self, kind: i32, g: Option<Id<GNode>>) -> bool {
        let Some(g) = g else {
            return false;
        };
        self.stack_all_identicals(g).into_iter().any(|x| {
            crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds)
                .into_iter()
                .any(|h| self.d_nodes[self.bonds[h].d_node].kind.0 == kind)
        })
    }

    /// Slot 194 `root_base_curve(g)` (0x8140f0): slot 13 of the node data (`offset_base`), the root of the offset
    /// tree of `g` ([`Self::offset_root`]), or `None` for a null node. O(k) in the depth of the tree.
    #[must_use]
    pub fn pgm_root_base_curve(&self, g: Option<Id<GNode>>) -> Option<Id<GNode>> {
        g.map(|g| self.offset_root(g))
    }

    /// Slot 145 `is_in_set(g)` (0x812010): `DCM2_g_node_util::find_child_in_any_set(g, null)` (0x604740) is not
    /// null: `g` or one of its split children (`DCM2_g_node::child(i)` from 0) is in a set (`my_set`). `false` for a
    /// null node. O(c) in the split children.
    #[must_use]
    pub fn pgm_is_in_set(&self, g: Option<Id<GNode>>) -> bool {
        let Some(g) = g else {
            return false;
        };
        if self.my_set(g).is_some() {
            return true;
        }
        self.split_nodes
            .children
            .get(&g)
            .is_some_and(|children| children.iter().any(|&c| self.my_set(c).is_some()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The slots 177 thru 180 of the pgm seed 2009 (the log entries 1031 thru 1038 of the original): the ellipse
    /// `ptr#4` in the state 0 gives its cached centre, its direction as a unit vector, and its two radii.
    #[test]
    fn the_ellipse_reads_give_the_cached_values_of_the_state_0() {
        use crate::system::test_app::Shape;
        let d = [
            f64::from_bits(0x3fb9_6331_6ea1_6aa8),
            f64::from_bits(0x3fef_d79e_23a8_e60e),
        ];
        let (a, b) = (
            f64::from_bits(0x3ffc_806f_a2e3_565a),
            f64::from_bits(0x3ff3_89f0_968e_1efb),
        );
        let shapes = [Shape::Ellipse([129.0, 0.5], d, a, b), Shape::Point([2.0, 0.0])];
        let (s, g, _) = crate::pgm::hub::tests::loop_system(&shapes, &[(0, 1)], (None, 0, None));
        assert_eq!(s.pgm_geometry_read(177, g[0]), [129.0, 0.5]);
        assert_eq!(s.pgm_geometry_read(178, g[0]), d);
        assert_eq!(s.pgm_geometry_read(179, g[0]), [a, 0.0]);
        assert_eq!(s.pgm_geometry_read(180, g[0]), [b, 0.0]);
    }

    /// The parametric slots of an ellipse with no extension: slot 181 gives 2π and 0.0 with the result 0
    /// (`DCM2_ellipse::parametric_limits`, 0x43c250, then `external_parameter_limits`, 0x43dd50), slot 182 gives no
    /// output, slot 183 gives 1 (no limits, 0x43d9d0), slot 184 gives 0, slot 185 gives 2π (0x43c310), and a null node
    /// gives 0.0 for slot 185 and the start value (1, 0) for slot 186.
    #[test]
    fn the_parametric_slots_of_an_ellipse_give_its_period_and_no_limits() {
        use crate::system::test_app::Shape;
        let shapes = [
            Shape::Ellipse([1.0, 2.0], [1.0, 0.0], 3.0, 2.0),
            Shape::Point([4.0, 2.0]),
        ];
        let (s, g, _) = crate::pgm::hub::tests::loop_system(&shapes, &[(0, 1)], (None, 0, None));
        let tau = core::f64::consts::TAU;
        assert_eq!(s.pgm_parametric_limits(Some(g[0])), (tau, 0.0, 0));
        assert_eq!(s.pgm_parametric_accuracy(Some(g[0])), None);
        assert_eq!(s.pgm_parametric_is_periodic(Some(g[0])), 1);
        assert_eq!(s.pgm_parametric_is_regenerated(Some(g[0])), 0);
        assert_eq!(s.pgm_parametric_period(Some(g[0])), tau);
        assert_eq!(s.pgm_parametric_period(None), 0.0);
        assert_eq!(s.pgm_parametric_direction(None), [1.0, 0.0]);
    }

    #[test]
    fn the_behaviour_version_is_greater_only_than_an_earlier_version() {
        let s = System::new(crate::system::test_app::TestApp::default(), 1.0e-8, 1000.0);
        assert!(s.pgm_current_version_greater_than(78, 2, 99));
        assert!(s.pgm_current_version_greater_than(77, 9, 9));
        assert!(!s.pgm_current_version_greater_than(78, 3, 0));
        assert!(!s.pgm_current_version_greater_than(78, 3, 1));
        assert!(!s.pgm_current_version_greater_than(79, 0, 0));
    }

    #[test]
    fn the_interface_status_maps_8_and_9_to_8_and_shifts_the_others() {
        assert_eq!(pgm_status(7), 7);
        assert_eq!(pgm_status(9), 8);
        assert_eq!(pgm_status(16), 15);
        assert_eq!(pgm_status(17), 15);
        assert_eq!(pgm_status(-1), 15);
    }
}
