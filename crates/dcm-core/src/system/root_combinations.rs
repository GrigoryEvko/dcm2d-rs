//! The roots of the support combinations of a g node with a support of an associated inequality (`DCM2_roots`,
//! `DCM2_support_h_nodes`), and the `DCM2_computer` loop that activates the supports of the inequalities.
//!
//! A support bond has an associated inequality if the variable of its d node is an inequality variable
//! (`DCM2_h_node::has_associated_inequality`, 0x61dcb0). Each such support gets a bit, and each subset of these
//! supports, together with the other supports, is one combination. `DCM2_roots` keeps one root for each
//! combination, and the current combination is the set of the active supports of the computer.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};
use crate::system::variable_solve::Cf;

/// The data of the combinations of `DCM2_roots` (+128 of a g node) that `calculate` (0x948440) writes for a node
/// with a support of an associated inequality.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct RootCombinations {
    /// The supports with an associated inequality, in the order of the supports: the support k has the bit 1 << k
    /// (the map of `DCM2_support_h_nodes`, +56)
    pub inequalities: Vec<Id<Bond>>,
    /// The combinations (`DCM2_support_h_nodes` +8): the combination m holds each support with no associated
    /// inequality and each inequality support whose bit is in m, in the order of the supports
    pub combinations: Vec<Vec<Id<Bond>>>,
    /// The root of each combination (the vector +16 of `DCM2_roots`)
    pub roots: Vec<i32>,
    /// The current combination (+40)
    pub current: usize,
}

impl RootCombinations {
    /// `DCM2_support_h_nodes::DCM2_support_h_nodes(g)` (0xad9300) with the supports `supports`: `find_inequalities`
    /// (0xad91c0) and `create_support_combinations` (0xad8d80). O(2^k · s) for k inequality supports.
    #[must_use]
    pub fn new(supports: &[Id<Bond>], inequality: impl Fn(Id<Bond>) -> bool) -> Self {
        let (inequalities, combinations) = support_combinations(supports, inequality);
        Self {
            inequalities,
            combinations,
            roots: vec![0],
            current: 0,
        }
    }

    /// `DCM2_support_h_nodes::index_for_inequality_combination(active)` (0xad8c10): refer to [`combination_index`].
    #[must_use]
    pub fn index_of(&self, active: &[Id<Bond>]) -> usize {
        combination_index(&self.inequalities, active)
    }
}

/// `find_inequalities` (0xad91c0) and `create_support_combinations` (0xad8d80): the supports for which `inequality`
/// is true, in their order, and the combinations for the masks 0 to 2^k − 1. O(2^k · s·k).
pub fn support_combinations<T: Copy + PartialEq>(
    supports: &[T],
    inequality: impl Fn(T) -> bool,
) -> (Vec<T>, Vec<Vec<T>>) {
    let inequalities: Vec<T> = supports.iter().copied().filter(|&h| inequality(h)).collect();
    let combinations = (0..1_usize << inequalities.len())
        .map(|mask| {
            supports
                .iter()
                .copied()
                .filter(|&h| {
                    inequalities
                        .iter()
                        .position(|&x| x == h)
                        .is_none_or(|k| mask & (1 << k) != 0)
                })
                .collect()
        })
        .collect();
    (inequalities, combinations)
}

/// `DCM2_support_h_nodes::index_for_inequality_combination(active)` (0xad8c10): the OR of the bits of the active
/// supports (`active_bit_for_inequality`, 0xad8900, gives 0 for a support with no bit). O(s·k).
#[must_use]
pub fn combination_index<T: Copy + PartialEq>(inequalities: &[T], active: &[T]) -> usize {
    active
        .iter()
        .filter_map(|&h| inequalities.iter().position(|&x| x == h))
        .fold(0, |index, k| index | (1 << k))
}

impl<F: Application> System<F> {
    /// `DCM2_roots::set_current(active)` (0x947dc0) of the g node `g`: with combinations, the current index becomes
    /// the index of the combination of the active supports, and the root of the node becomes the root of that
    /// combination. With no combination (the byte +48), nothing changes. O(s·k).
    ///
    /// The port keeps the root of the current combination in `root_number`. A root that a writer changed since the
    /// last switch is `set_root_number` (0x5e4440, `override_values`), which writes each combination.
    pub fn roots_set_current(&mut self, g: Id<GNode>, active: &[Id<Bond>]) {
        let root = self.g_nodes[g].root_number;
        let Some(data) = self.g_nodes[g].root_combinations.as_deref_mut() else {
            return;
        };
        if data.roots.get(data.current).is_some_and(|&r| r != root) {
            data.roots.fill(root);
        }
        data.current = data.index_of(active);
        let current = data.roots[data.current];
        self.g_nodes[g].root_number = current;
    }

    /// `DCM2_g_node::set_root_number(r)` (0x5e4440): `DCM2_roots::override_values(r)` (0x9480a0) writes r into the
    /// root of each combination. O(c).
    pub fn set_root_number_all(&mut self, g: Id<GNode>, root: i32) {
        let node = &mut self.g_nodes[g];
        node.root_number = root;
        if let Some(data) = node.root_combinations.as_deref_mut() {
            data.roots.fill(root);
        }
    }

    /// `DCM2_variable_g_node::computed_based_on_ineq()` (0xb7eed0): `true` if the variable has active cf nodes and
    /// each of them is an e node (slot 4) that is an inequality (slot 160). O(t).
    #[must_use]
    pub fn computed_based_on_ineq(&self, v: Id<GNode>) -> bool {
        let cfs = self.active_cfs(v);
        !cfs.is_empty()
            && cfs
                .iter()
                .all(|cf| matches!(cf, Cf::Equation(e) if self.e_nodes[*e].class.inequality()))
    }

    /// `DCM2_computer::support::update_value(a1, T)` (0x2fd9e0, read in the disassembly) of the support bond `h`.
    /// `set` is T for a resolved set (`a_resolved_set`, slot 120, is true), and `None` for each other node. The result
    /// is 0 (the support must become active), 1 (satisfied to the resolution), or 2 (satisfied). O(t).
    ///
    /// With the variable v of the d node of `h`: a passive cf node of the d node (+128) and a v that is not computed
    /// from its inequalities ([`Self::computed_based_on_ineq`]) give 0. Else the bounds of v
    /// ([`Self::variable_bounds_data`]) and the measure m of v (`DCM2_variable_g_node::measure`, 0xb7cf50): a minimum
    /// more than m (`comisd` with `jbe`) gives the value min, else `minsd(max, m)` for a maximum, else m. With an
    /// apply state that is not 7, 8, or 9, v gets the value (`set_value(value, 0, 0)`). With d = |value − m|, a d
    /// that is more than the angular resolution (an angle, `DCM2_d_node::angle(false)`) or the linear resolution
    /// gives 0. Else the result is 2 if `jbe(d, a)` with a the relative tolerance (an angle) or the linear accuracy of
    /// the g2 globals, else 1.
    ///
    /// # Panics
    ///
    /// For a measure that fails: the original reads a value that the measure does not write.
    pub fn computer_update_value(&mut self, h: Id<Bond>, set: Option<&Transform2d>) -> i32 {
        let d = self.bonds[h].d_node;
        let v = self.dimension_variables[&d];
        if self.public_variable(v).dimension_passive && !self.computed_based_on_ineq(v) {
            return 0;
        }
        let bounds = self.variable_bounds_data(v);
        // A resolved set (slot 120 is true): `take_snapshot_transform` (`DCM2_geometry::transform`, 0x5b4480) of the
        // geometry of the member of the support, `apply_transfrom` (geometry slot 38 with T, 0x2fde20), the measure,
        // and `restore_snapshot_transfrom` (`DCM2_geometry::set_transform(snapshot, false)`, 0x5b5ce0).
        let member = self.bonds[h].g_node;
        let snapshot = set.map(|t| {
            let snapshot = self.geometry_transform(member);
            self.gm_transform(member, t);
            snapshot
        });
        let measured = self.variable_measure(v);
        if let Some(snapshot) = snapshot {
            self.geometry_set_transform(member, &snapshot);
        }
        let measured =
            measured.expect("DCM2_variable_g_node::measure (0xb7cf50) in update_value (0x2fd9e0) gives a value");
        let value = match (bounds.minimum, bounds.maximum) {
            (Some(min), _) if !crate::branch::jbe(min, measured) => min,
            (_, Some(max)) => crate::branch::minsd(max, measured),
            _ => measured,
        };
        if !(7..=9).contains(&self.globals.apply_state.0) {
            self.public_variable_set_value(v, value);
        }
        let difference = (value - measured).abs();
        let r = &self.globals.resolutions;
        let angle = self.d_an_angle(d);
        let resolution = if angle { r.angular } else { r.linear };
        if !crate::branch::jbe(difference, resolution) {
            return 0;
        }
        let accuracy = if angle {
            r.relative
        } else {
            self.globals.linear_accuracy
        };
        if crate::branch::jbe(difference, accuracy) { 2 } else { 1 }
    }

    /// `DCM2_g_node::the_internal_compute_method(prop, null)` (0x8fdcb0) for a node with a support of an associated
    /// inequality: the `DCM2_computer` loop. O(i·(c + s)) for i passes of the loop.
    ///
    /// The computer (0x2fd710) takes the supports of slot 38. A support with no associated inequality is active. Each
    /// pass is `compute` (0x2fd490): `DCM2_roots::set_current` with the active supports, in the order of the supports
    /// ([`Self::roots_set_current`]), then `compute_root` (slot 40), whose result is the accuracy (+168). A failure
    /// ends the loop. Then `activate_unsatisfied_inequalities` (0x2fdcf0): each support that is not active, the last
    /// support first (the computer fills its array from its end), gets [`Self::computer_update_value`]. The result 0
    /// makes the support active, and 1 makes the accuracy 1. With no new active support, the loop ends.
    pub fn computer_loop(&mut self, g: Id<GNode>, supports: &[Id<Bond>], prop: bool) -> TStatus {
        self.computer_loop_with(g, supports, prop, None)
    }

    /// [`Self::computer_loop`] with the transform T of `the_internal_compute_method(prop, T)` (0x8fdcb0). With T (a
    /// resolved set, `DCM2_resolved_set::compute`, 0x913370), slot 40 is [`Self::set_compute_root`], which writes T,
    /// and [`Self::computer_update_value`] measures each variable with the member of its support moved by T. O(i·(c +
    /// s)) for i passes of the loop.
    ///
    /// Measured with `gdb` in the ineq model of the seed 1617 (the fifth `DCM_evaluate`): the resolved set of a
    /// support with an inequality variable calls `the_internal_compute_method` one time, and its slot 40 one time
    /// with the result 2.
    ///
    /// # Panics
    ///
    /// For a resolved set whose loop activates an inequality support: the original then resolves and computes the
    /// set again in the same evaluate (task C.1lu).
    pub fn computer_loop_with(
        &mut self,
        g: Id<GNode>,
        supports: &[Id<Bond>],
        prop: bool,
        mut set: Option<&mut Transform2d>,
    ) -> TStatus {
        let mut active: Vec<bool> = supports
            .iter()
            .map(|&h| !self.bond_has_associated_inequality(h))
            .collect();
        loop {
            let list: Vec<Id<Bond>> = supports
                .iter()
                .zip(&active)
                .filter_map(|(&h, &a)| a.then_some(h))
                .collect();
            self.roots_set_current(g, &list);
            let mut accuracy = match set.as_deref_mut() {
                Some(t) => self.set_compute_root(g, &list, prop, t),
                None => self.compute_root(g, &list, prop),
            };
            if accuracy == TStatus::Failed {
                return accuracy;
            }
            let mut activated = false;
            for i in (0..supports.len()).rev() {
                if active[i] {
                    continue;
                }
                match self.computer_update_value(supports[i], set.as_deref()) {
                    0 => {
                        active[i] = true;
                        activated = true;
                    }
                    1 => accuracy = TStatus::Resolution,
                    _ => {}
                }
            }
            if !activated {
                return accuracy;
            }
            // Measured with `gdb` in the ineq model of the seed 2075 (the step 107, a `DCM_evaluate`): after the second
            // pass of the loop of a resolved set, the original calls `DCM2_roots::calculate_for_all_combinations`
            // (0x948290) and `DCM2_resolved_set::compute` (0x913370) of the set again, two times. The port computes
            // the set one time.
            assert!(
                set.is_none(),
                "the new resolve and compute of a resolved set after the DCM2_computer loop activates an inequality \
                 support (the_internal_compute_method, 0x8fdcb0) comes with task C.1lu"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two inequality supports (the bits 1 and 2) between two other supports give four combinations, each in the
    /// order of the supports, and the index of the active supports is the OR of their bits.
    #[test]
    fn the_combinations_keep_the_order_of_the_supports() {
        let bonds = [10, 11, 12, 13];
        let (inequalities, combinations) = support_combinations(&bonds, |h| h == 11 || h == 13);
        assert_eq!(inequalities, vec![11, 13]);
        assert_eq!(
            combinations,
            vec![vec![10, 12], vec![10, 11, 12], vec![10, 12, 13], vec![10, 11, 12, 13]]
        );
        assert_eq!(combination_index(&inequalities, &[10, 13]), 2);
        assert_eq!(combination_index(&inequalities, &bonds), 3);
    }
}
