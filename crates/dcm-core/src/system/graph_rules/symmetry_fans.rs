//! `DCM2_prune_symmetry_fans` (0xa9ab80, decompiled line 1894 of `prune_overconstrained`) with its walk
//! `prune_sym_fan_int` (0xa928a0) (task B.4).
//!
//! A fan is a set of lines with symmetries between them: each symmetry maps a line to a line about a third line of
//! the fan. The rule gives each line of the fan a position on a number line, in the integer +48 of the g node and of
//! its identicals (`DCM2_g_node_util::set_int_on_identicals`, 0x6037a0). The start is the star of an AXIS_SYMMETRY
//! d node with a line gact: gact gets −1, the axis 1, and goth 3. A symmetry about the line at the position a maps the
//! position x to 2a − x. A symmetry that agrees with the positions is redundant, and gets slot 58 (`prune(14)`). The
//! first symmetry that does not agree gives the step of the fan, and its star loses its centre component (slot 267).

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::dimension::flags::ALIGNMENT_SPECIFIED;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The state of one walk of `prune_sym_fan_int` (0xa928a0): the arguments `a4` and `a5`
#[derive(Clone, Copy, Debug)]
struct FanState {
    /// The step of the fan (`a4`): −1 until the first symmetry that does not agree with the positions
    step: i32,
    /// A symmetry of the walk has no active centre component (`a5`): then the walk does not prune a centre component
    passive_centre: bool,
}

impl<F: Application> System<F> {
    /// `DCM2_prune_symmetry_fans(system_dimension_list)` (0xa9ab80) of the partition `p`. O(d·n²·b) for d d nodes of
    /// `system_dimension_list` and n lines of a fan with b bonds each.
    ///
    /// For each AXIS_SYMMETRY d node D (the type 41) of the list from the head, with an active first bond, whose star
    /// S (slot 279) has a line gact:
    ///
    /// 1. S gets a new flag, and goes onto the stack of the flagged stars.
    /// 2. The g stack gets gact, goth, and the axis (the end of the third star d node, +544), in this sequence. The
    ///    integers +48 of their identicals become −1, 3, and 1.
    /// 3. `prune_sym_fan_int(g stack, star stack, flag, &step, &passive)` with step −1 and passive = not slot 304 of
    ///    D (`active_centre_component`): [`Self::prune_sym_fan_int`].
    /// 4. The integers +48 of the identicals of each node of the g stack become 0
    ///    (`reset_int_on_identicals`, 0x603860), and the flags of the stars go.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_sym_fan_int`].
    pub(crate) fn prune_symmetry_fans(&mut self, p: Id<Partition>) {
        let list = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions);
        for d in list {
            if self.d_nodes[d].kind != ConstraintKind::AXIS_SYMMETRY || self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let star = self
                .star_of_d(d)
                .expect("slot 279 of an AXIS_SYMMETRY d node gives its star");
            let gact = self.gact_node(star);
            if self.geometry(gact).kind != GeometryKind::LINE {
                continue;
            }
            let goth = self.goth_node(star);
            let axis = self.star_third_node(star);
            let mut flagged = HashSet::from([star]);
            let mut stack = vec![gact, goth, axis];
            self.set_int_on_identicals(gact, -1);
            self.set_int_on_identicals(goth, 3);
            self.set_int_on_identicals(axis, 1);
            let mut state = FanState {
                step: -1,
                passive_centre: !self.active_centre_component(d),
            };
            self.prune_sym_fan_int(&mut stack, &mut flagged, &mut state);
            for &g in stack.iter().rev() {
                self.set_int_on_identicals(g, 0);
            }
        }
    }

    /// `DCM2_g_node_util::set_int_on_identicals(g, n)` (0x6037a0): the integer +48 of `g` and of each of its
    /// identicals (`DCM2_g_node::stack_identicals`) becomes `n`. With `n` = 0 it is `reset_int_on_identicals`
    /// (0x603860). O(n) in the identicals.
    pub(crate) fn set_int_on_identicals(&mut self, g: Id<GNode>, n: i32) {
        for x in self.stack_identicals(g) {
            self.g_nodes[x].number = n;
        }
    }

    /// The static `prune_sym_fan_int(g_stack, star_stack, flag, a4, a5)` (0xa928a0). `stack` is the g stack from its
    /// bottom (the top is the last item), and `flagged` the stars with the flag. O(n²·b) for each node that the walk
    /// adds, for n nodes of the stack.
    ///
    /// For each pair (A, X) of the stack, A and X from the top, X not A: the node B = `symmetric_to(A, X, false, &E,
    /// false, false)` with the d node E ([`Self::symmetric_to`]). A null B, a null E, or a star of E (slot 288) with
    /// the flag is ignored. Else:
    ///
    /// 1. The bit 0x40 (`ALIGNMENT_SPECIFIED`) of the data (slot 40) of the d node of the star (+560) is kept. If E has
    ///    no active centre component (slot 304), `a5` becomes 1. The star of E gets the flag.
    /// 2. With the integers a, x, and b of A, X, and B: if b = 2x − a, the symmetry agrees with the positions.
    /// 3. Else if b is 0, B goes onto the stack with the integer 2x − a on its identicals, and the walk starts again
    ///    on the new stack (the original calls itself and then returns).
    /// 4. Else if (x − a)·(b − x) is 0 or more, E is ignored. Else the step is s = |x − b| + |x − a|. If `a4` is not
    ///    −1, E agrees if `a4` = s, else E is ignored. If `a4` is −1, `a4` becomes s, and if `a5` is 0, slot 267 of E
    ///    (`DCM2_rigid_star_d_node::prune_centre_component`, 0x9cb710, [`Self::prune_rigid_star_centre_component`]).
    /// 5. A symmetry that agrees without the bit 0x40 of step 1 gets slot 58 (`prune(14)`).
    ///
    /// The integers are 32-bit, with the wrapping arithmetic of the original.
    ///
    /// # Panics
    ///
    /// At slot 58 of E: task B.4. Also for the panics of [`Self::symmetric_to`].
    fn prune_sym_fan_int(
        &mut self,
        stack: &mut Vec<Id<GNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        state: &mut FanState,
    ) {
        'walk: loop {
            let mut i = 0;
            while i < stack.len() {
                let mut j = 0;
                while j < stack.len() {
                    let a = stack[stack.len() - 1 - i];
                    let x = stack[stack.len() - 1 - j];
                    if j != i
                        && let Some(b) = self.fan_symmetry(a, x, flagged, state)
                    {
                        let (na, nx) = (self.g_nodes[a].number, self.g_nodes[x].number);
                        let nb = self.g_nodes[b.partner].number;
                        let image = nx.wrapping_mul(2).wrapping_sub(na);
                        if image == nb {
                            self.fan_symmetry_agrees(b);
                        } else if nb == 0 {
                            stack.push(b.partner);
                            self.set_int_on_identicals(b.partner, image);
                            continue 'walk;
                        } else if nx.wrapping_sub(na).wrapping_mul(nb.wrapping_sub(nx)) < 0 {
                            let step = nx
                                .wrapping_sub(nb)
                                .wrapping_abs()
                                .wrapping_add(nx.wrapping_sub(na).wrapping_abs());
                            if state.step != -1 {
                                if state.step == step {
                                    self.fan_symmetry_agrees(b);
                                }
                            } else {
                                state.step = step;
                                if !state.passive_centre {
                                    let star = self.star_of_d(b.d).expect("slot 267 of a star d node (slot 279)");
                                    self.prune_rigid_star_centre_component(star);
                                }
                            }
                        }
                    }
                    j += 1;
                }
                i += 1;
            }
            return;
        }
    }

    /// The first part of a pair (A, X) of [`Self::prune_sym_fan_int`] (0xa92910 thru 0xa929f4): the node B symmetric
    /// to `a` about `x`, with its d node E, and the bit 0x40 of the data of the d node of the star of E. A null B, a
    /// null E, or a star with the flag gives `None`. Else `a5` becomes 1 without an active centre component of E,
    /// and the star gets the flag. O(n + b) in the identicals of `a`.
    fn fan_symmetry(
        &self,
        a: Id<GNode>,
        x: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        state: &mut FanState,
    ) -> Option<FanSymmetry> {
        let (partner, d) = self.symmetric_to(a, x)?;
        let d = d?;
        let star = self
            .symmetry_star_of_d(d)
            .expect("slot 288 of a SYMMETRY d node gives its symmetry star");
        if flagged.contains(&star) {
            return None;
        }
        let origin = self.star_data_of(star).origin;
        let aligned = self.d_nodes[origin].data.flags & ALIGNMENT_SPECIFIED != 0;
        if !self.active_centre_component(d) {
            state.passive_centre = true;
        }
        flagged.insert(star);
        Some(FanSymmetry { partner, d, aligned })
    }

    /// The branch `LABEL_27` of [`Self::prune_sym_fan_int`] (0xa92ab0): a symmetry that agrees with the positions of
    /// the fan. Without the bit 0x40 its d node gets slot 58 (`prune(14)`). O(1).
    ///
    /// # Panics
    ///
    /// At slot 58: task B.4.
    fn fan_symmetry_agrees(&mut self, b: FanSymmetry) {
        assert!(
            b.aligned,
            "slot 58 (prune(14)) of the SYMMETRY d node {:?} in prune_sym_fan_int (0xa92ac9) comes with task B.4",
            b.d
        );
    }
}

/// The symmetry of a pair of [`System::prune_sym_fan_int`]
#[derive(Clone, Copy, Debug)]
struct FanSymmetry {
    /// The node B that is symmetric to A about X
    partner: Id<GNode>,
    /// The SYMMETRY d node E of the symmetry (the out argument of `symmetric_to`)
    d: Id<DNode>,
    /// The bit 0x40 of the data of the d node of the star of E (+560, slot 40, +120)
    aligned: bool,
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::list::move_to_list;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// Four lines through the origin at the angles −10°, 30°, 10°, and 50° (g1 thru g4), with the identity classes 1
    /// thru 4 and different parallel classes, and the SYMMETRIC constraints `pairs` (g1, g2, axis). The star d node
    /// of the axis of the first star (the type 41) goes to the head of the system dimension list. The result is the
    /// system, the g nodes, and the stars.
    fn fan(pairs: &[[usize; 3]]) -> (System<TestApp>, Vec<Id<GNode>>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        // The cosines and the sines of the four angles.
        let directions = [
            [0.984_807_753, -0.173_648_178],
            [0.866_025_404, 0.5],
            [0.984_807_753, 0.173_648_178],
            [0.642_787_610, 0.766_044_443],
        ];
        for (a, direction) in (1..).zip(directions) {
            s.app.shapes.insert(a, Shape::Line([0.0, 0.0], direction));
        }
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
            s.g_nodes[x].classes[0] = -class;
        }
        let mut stars = Vec::new();
        for (a, &[g1, g2, axis]) in (10..).zip(pairs) {
            s.app.dimensions.insert(a, (DType::Symmetric, 0.0));
            let d = s
                .add_d3(AppPtr::from_addr(a), g[g1], g[g2], g[axis])
                .expect("a SYMMETRIC");
            s.prepare_symmetric_for_resolve(d, true);
            let star = s.d_nodes[d].star.expect("the star");
            if stars.is_empty() {
                let d3 = s.star_d_nodes(star)[2];
                let list = s.partitions[s.partition_of(g[0])].system_dimensions;
                move_to_list(&mut s.d_nodes, &mut s.d_lists, d3, Some(list), None);
            }
            stars.push(star);
        }
        (s, g, stars)
    }

    #[test]
    fn the_first_step_of_a_fan_prunes_the_centre_component_of_its_star() {
        // In the walk of the first star, the positions are g1 −1, g3 1, and g2 3. The second star maps g3 about g2 to
        // g4 (the position 5). The third star maps g4 about g1 to g2: 2·(−1) − 5 is not 3, and g2 is on the side of
        // g4, thus the step is 10. The walks of the other stars meet the pruned star before their step, thus they
        // prune no other centre.
        let (mut s, g, stars) = fan(&[[0, 1, 2], [2, 3, 1], [1, 3, 0]]);
        let p = s.partition_of(g[0]);
        let centre = |s: &System<TestApp>, star| s.active_centre_component(s.star_d_nodes(star)[2]);
        assert!(stars.iter().all(|&star| centre(&s, star)));
        s.prune_symmetry_fans(p);
        let active = stars.iter().filter(|&&star| centre(&s, star)).count();
        assert_eq!(
            active, 2,
            "the first walk prunes one centre, and then each walk has a passive centre"
        );
        assert!(
            g.iter().all(|&x| s.g_nodes[x].number == 0),
            "the positions go at the end"
        );
    }

    #[test]
    fn a_fan_with_one_star_changes_nothing() {
        let (mut s, g, stars) = fan(&[[0, 1, 2]]);
        let p = s.partition_of(g[0]);
        s.prune_symmetry_fans(p);
        assert!(s.active_centre_component(s.star_d_nodes(stars[0])[2]));
    }
}
