//! `DCM2_subdiagram_state_cache` (0x68 bytes): a copy of the state of a subdiagram that a later step can restore.
//!
//! The trial path of `DCM2_subdiagram::resolvable` (0xaca400) makes one cache before the jiggle. The pre-solve
//! (`DCM2_subdiagram_pre_solve`, 0x86d7c0) makes a second cache after the jiggle, and `restore_from_cache` (0x86dac0)
//! restores it after `matrix_rank`. The replay of the trial path on the original (`the_original_trial_path` of
//! `dcm-oracle`) measures that restore: slot 0 of each member gets back the jiggled transform.

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::view::{ApplyState, TransformSlots};
use crate::system::System;
use crate::system::nodes::{GNode, VNode};

/// The type bits that are not a geometry (0xA703800): `save_geometries` does not save such a member.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380): `save_geometries` saves the children of such a member.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The restoration detail 1 (`DCM2_subdiagram_state_cache::restoration_detail`): the restore of the pre-solve.
pub const RESTORE_DETAIL_1: i32 = 1;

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
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_state_cache(subdiagram, supports)` (0xaa1a90): `release_cache`, then `save_geometries`
    /// (0xa9fc60), `save_splines`, `save_help_points`, `save_parameters`, `save_dimension_values` (0xaa07c0),
    /// `save_variable_values`, and `save_supports` if `supports` is set. O(n + m).
    ///
    /// The other save steps keep nothing in the slice:
    ///
    /// - `save_splines` (0xaa0180) saves the spline members, and the slice has none.
    /// - `save_help_points` (0xaa05a0) adds the help point of each end of each d node to the help point cache. The
    ///   d nodes of the slice have no help point.
    /// - `save_parameters` (0xaa0690) saves the numeric parameters of each row. Slot 216 of a `DCM2_dimension_row`
    ///   is `n_numeric_parameters` (0x6cf9d0), which returns 0.
    /// - `save_variable_values` (0xaa08b0) saves the members with a variable g node. Slot 2480 of a plain g node is
    ///   `variable_g` (0x60e5f0), which returns null.
    ///
    /// # Panics
    ///
    /// For a member that is a set, for a d node with a help point, and for `supports`. These are not in the slice.
    #[must_use]
    pub fn state_cache(&self, s: &Subdiagram, supports: bool) -> StateCache {
        assert!(!supports, "save_supports (0xaa0a10) is not in the slice");
        assert!(
            !s.g.iter().any(|r| self.is_public_variable(r.node)),
            "save_variable_values (0xaa08b0) of a variable member comes with task N.3"
        );
        let mut stack = Vec::new();
        for r in &s.g {
            let type_bit = self.geometry(r.node).type_bit;
            if type_bit & NOT_GEOMETRY_BITS != 0 {
                continue;
            }
            stack.push(r.node);
            assert!(
                type_bit & SET_TYPE_BITS == 0,
                "the children of a set in save_geometries (0xa9fc60) are not in the slice"
            );
        }
        let geometries = stack.into_iter().rev().map(|g| (g, self.geometry(g).slots)).collect();
        self.save_help_points(s);
        let dimension_values = self.save_dimension_values(s);
        StateCache {
            geometries,
            dimension_values,
            supports,
        }
    }

    /// `DCM2_subdiagram_state_cache::save_help_points(subdiagram)` (0xaa05a0): for each v record that is a d node
    /// (slot 24), the help point of each end goes into the help point cache. O(m) in the v records.
    ///
    /// Slot 24 of an r node is the base `DCM2_node::a_d_node` (0x277030), which is false. Thus the function skips an
    /// r node record. The d nodes of the slice have no help point, thus the cache stays empty.
    ///
    /// # Panics
    ///
    /// For a d node with a help point, which is not in the slice.
    pub fn save_help_points(&self, s: &Subdiagram) {
        assert!(
            s.v.iter().all(|r| match r.node {
                VNode::D(d) => self.d_nodes[d].data.help_points == [false; 2],
                VNode::R(_) => true,
            }),
            "save_help_points (0xaa05a0) of a help point is not in the slice"
        );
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

    /// `DCM2_subdiagram_state_cache::restore_state_from_cache(subdiagram, g2, detail)` (0xaa15c0) with the detail 1.
    /// O(n + m).
    ///
    /// 1. `restore_geometry` (0xaa0e60) of each copy: the transform of the copy in the present state goes into the
    ///    slot of the present state (`DCM2_geometry::set_transform(T, false)`, 0x5b5ce0, which copies T into that
    ///    slot outside the states 4 and 5).
    /// 2. `DCM2_hp_cache::restore`, `regenerate_during_compute` of each member with `active_dependees` (only the
    ///    types 4 to 6), the regeneration caches, and `restore_parameters`. They change nothing in the slice.
    /// 3. `set_fvalue` of each saved dimension value, then the variable values (none in the slice).
    /// 4. With the detail 1, `initialise_rigid_centres` (0xab0710), which changes nothing in the slice (refer to
    ///    [`Self::process_children`]).
    ///
    /// # Panics
    ///
    /// For a detail other than 1, for the apply states 4 and 5, for a member of the types 4 to 6, and for the
    /// supports.
    pub fn restore_state_from_cache(&mut self, cache: &StateCache, s: &Subdiagram, detail: i32) {
        assert_eq!(
            detail, RESTORE_DETAIL_1,
            "restore_state_from_cache (0xaa15c0) with the detail {detail} is not in the slice"
        );
        let state = self.globals.apply_state;
        assert!(
            !matches!(state.0, 4 | 5),
            "set_transform (0x5b5ce0) in the state {} is not in the slice",
            state.0
        );
        assert!(
            !s.g.iter().any(|r| self.is_public_variable(r.node)),
            "the restore of the variable values (restore_state_from_cache, 0xaa15c0) comes with task N.3"
        );
        let r = self.globals.resolutions;
        // A pattern (the types 16 and 17) reads no transform of the original before `set_transform`, and the other
        // types read it two times with no effect: the two paths of `restore_geometry` (0xaa0e60) give the same slot.
        for (g, slots) in &cache.geometries {
            let t = slots.read(state, r.angular, r.relative);
            let k = ApplyState::slot(state);
            self.geometry_mut(*g).slots.slots[k].copy_from(&t);
        }
        assert!(
            s.g.iter().all(|m| !(4..=6).contains(&self.geometry(m.node).kind.0)),
            "regenerate_during_compute (restore_state_from_cache, 0xaa15c0) is not in the slice"
        );
        for &(v, value) in cache.dimension_values.iter().flatten() {
            self.data_mut(v).value = value;
        }
        assert!(!cache.supports, "restore_support (0xaa15c0) is not in the slice");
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
        s.restore_state_from_cache(&cache, &sub, RESTORE_DETAIL_1);
        for (g, slots) in &cache.geometries {
            assert_eq!(s.geometry(*g).slots.slots[k], slots.slots[k]);
        }
        for &(d, value) in cache.dimension_values.iter().flatten() {
            assert_eq!(s.data(d).value.to_bits(), value.to_bits());
        }
    }

    /// The help point pass skips the r node record 11, and the value pass keeps it: the type 3 is a dimension. The
    /// three records of the call 2 of `o4_tangent_circles` are the tangent 10, the concentric 15, and the radius 11.
    /// The tangent (type 7) and the concentric (type 2) are not dimensions. The restore gives back the value of the
    /// radius.
    #[test]
    fn the_cache_keeps_the_value_of_an_r_record() {
        let (mut s, sub, d) = crate::numeric::subdiagram::tests::circle_2_alone();
        s.save_help_points(&sub);
        let values = s.save_dimension_values(&sub);
        let r11 = sub.v[2].node;
        assert!(matches!(r11, VNode::R(_)));
        assert_eq!(sub.v[0].node, VNode::D(d[0]));
        assert_eq!(values, vec![None, None, Some((r11, 1.0))]);
        let cache = s.state_cache(&sub, false);
        assert_eq!(cache.dimension_values, values);
        s.data_mut(r11).value = 1.5;
        s.restore_state_from_cache(&cache, &sub, RESTORE_DETAIL_1);
        assert_eq!(s.data(r11).value.to_bits(), 1.0_f64.to_bits());
    }
}
