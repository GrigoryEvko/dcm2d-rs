//! The simultaneous case of a linear pattern node in step 2 of `DCM2_prune_constrained_to_fixed`:
//! `solve_linear_pattern_simultaneous` (0x4e1690) with the class `DCM2_fixed_pattern_data` (`find_components`,
//! 0x4e1430, and `stack_pattern_recurse`, 0x4ce5c0, the clone of 0x4e1050), the analyses
//! `analyse_linear_pattern_pat_angle` (0x4df950) and `analyse_linear_pattern_pat_centre` (0x4d7fa0 for one bond and
//! 0x4dfee0 for two bonds), and the pattern transforms `DCM2_t_t_pp` (0x7b5ed0), `DCM2_t_t_ll` (0x7b93c0), and
//! `DCM2_t_t_ll_ll` (0x7b6290) with a temporary PATTERNED dimension data.
//!
//! A `DCM2_fixed_pattern_data` collects the paths of pattern star bonds between two fixed nodes of the pattern P
//! (each node with the centre, the components 3), through nodes that are not fixed. Each path gives one
//! `DCM2_fixed_pattern_bond`: the two fixed ends, the star d node of the last step, and the sum of the multipliers of
//! the steps. A pattern star d node that is used for the component of the data stops the walk.
//!
//! A stack of the original (`d3_stl::stack`) is a `Vec` with its top at the end, as in the module `analysis`.

use std::collections::HashSet;

use super::equivalences::Make;
use super::node::{BondResult, Prunes, SIMULTANEOUS_STOP};
use super::{bond_type, comp, not_ported};
use crate::construct::geometry::BondGeometry;
use crate::construct::identical::identical;
use crate::construct::midstar::lines_intersect;
use crate::measure::derivative::normalise;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::numeric::identity::ParallelMode;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use d3u::geom::Vec2;
use dcm_frustum::app::Application;

/// The component mask of a centre: all the components, or the centre
const CENTRE: i32 = 3;

/// The component mask of a direction: all the components, or the direction
const DIRECTION: i32 = 5;

/// The component mask of a full position: all the components, or the full position of a line (the component 64)
const POSITION: i32 = 0x41;

/// The component of the value of a pattern (bit 7 of the integer +48 of a pattern node)
const PATTERN_VALUE: i32 = 0x80;

/// The component mask of the value of a pattern: all the components, or the value
const VALUE: i32 = 0x81;

/// The used mark of the angle component of a star d node (bit 1 of +48)
const ANGLE_USED: i32 = 2;

/// The used mark of the centre component of a star d node (bit 2 of +48)
const CENTRE_USED: i32 = 4;

/// The levels of `stack_pattern_recurse` that the recursion budget of the system (+2672) permits: each level takes
/// 100 of the budget, which is 400000 at the entry of the measured prunes (refer to `prune_rules`)
const RECURSE_LEVELS: usize = 4000;

/// One `DCM2_fixed_pattern_bond` (32 bytes): a path of pattern star bonds between two fixed nodes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct FixedPatternBond {
    /// The fixed node at the start of the path (+0)
    pub(super) from: Id<GNode>,
    /// The fixed node at the end of the path (+8)
    pub(super) to: Id<GNode>,
    /// The star d node of the last step of the path, at the side of the node before `to` (+16)
    pub(super) d: Id<DNode>,
    /// The sum of the multipliers of the steps from `from` to `to` (+24)
    pub(super) multiplier: i32,
}

/// The component of a `DCM2_fixed_pattern_data`: the test +4144 that stops the walk at a used star d node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum PatternComponent {
    /// `is_angle_component_used` (0x4cbce0): the angle component is not active (slot 303) or used (bit 1 of +48)
    Angle,
    /// `is_centre_component_used` (0x4cbcb0): the centre component is not active (slot 304) or used (bit 2 of +48)
    Centre,
}

/// A temporary line `DCM2_line(point, direction)` (0x5c9c10) with identity transforms.
pub(super) fn temporary_line(point: Vec2, direction: Vec2) -> BondGeometry<'static> {
    BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction })
}

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::solve_linear_pattern_simultaneous(P, identicals, used, P', A, C)` (0x4e1690): the
    /// simultaneous case of the linear pattern node `pattern`. The result is 0, or −1 (the analysis of the node stops).
    /// The original never gives 1. O(n + b) for the walks, plus O(k²) for k open centre bonds.
    ///
    /// 1. The angle data (`find_components` with `is_angle_component_used`): each bond, from the top, goes to
    ///    `analyse_linear_pattern_pat_angle`. 1 pushes the d node onto `used`, 3 onto A, and 5 gives −1.
    /// 2. The centre data (`find_components` with `is_centre_component_used`, after the moves of step 1): each bond,
    ///    from the top, goes to `analyse_linear_pattern_pat_centre`. 1 pushes the d node onto `used`, 4 onto C, 5
    ///    gives −1, and each other result pushes the bond onto the stack S.
    /// 3. If all the components of the pattern are fixed, or S has one bond or none (`cmp edx, 1` with `jle`): 0.
    /// 4. The top bond B1 of S leaves S. Each other bond B, from the top, goes to the pair analysis (B1, B). If it
    ///    gives 1: the d nodes of B1 and B go onto `used`, the remaining bonds of S go onto the stack R one at a time
    ///    from the top, and each bond of R, from the top, goes to `analyse_linear_pattern_pat_centre` again (4 pushes
    ///    the d node onto C, 5 gives −1). Else B goes onto R. The result is 0.
    ///
    /// # Panics
    ///
    /// For the panics of the walks and of the analyses.
    pub(super) fn ctf_solve_linear_pattern_simultaneous(
        &mut self,
        pattern: Id<GNode>,
        identicals: &[Id<GNode>],
        used: &mut Vec<Id<DNode>>,
        prunes: &mut Prunes,
    ) -> i32 {
        let mut angles = self.ctf_find_components(pattern, PatternComponent::Angle);
        while let Some(b) = angles.pop() {
            match self.ctf_analyse_linear_pattern_pat_angle(pattern, identicals, &b) {
                BondResult::AngleComponent => prunes.angle.push(b.d),
                BondResult::Inconsistent => return SIMULTANEOUS_STOP,
                BondResult::Solved => used.push(b.d),
                _ => {}
            }
        }
        let mut centres = self.ctf_find_components(pattern, PatternComponent::Centre);
        let mut open = Vec::new();
        while let Some(b) = centres.pop() {
            match self.ctf_analyse_linear_pattern_pat_centre(pattern, identicals, &b) {
                BondResult::CentreComponent => prunes.centre.push(b.d),
                BondResult::Inconsistent => return SIMULTANEOUS_STOP,
                BondResult::Solved => used.push(b.d),
                _ => open.push(b),
            }
        }
        if self.ctf_all_components_fixed(pattern) || open.len() <= 1 {
            return 0;
        }
        let first = open.pop().expect("the stack S has two bonds or more");
        let mut rest = Vec::new();
        while let Some(b) = open.pop() {
            if self.ctf_analyse_linear_pattern_pat_centre_pair(pattern, identicals, &first, &b) != BondResult::Solved {
                rest.push(b);
                continue;
            }
            used.push(first.d);
            used.push(b.d);
            while let Some(x) = open.pop() {
                rest.push(x);
            }
            while let Some(x) = rest.pop() {
                match self.ctf_analyse_linear_pattern_pat_centre(pattern, identicals, &x) {
                    BondResult::CentreComponent => prunes.centre.push(x.d),
                    BondResult::Inconsistent => return SIMULTANEOUS_STOP,
                    _ => {}
                }
            }
            return 0;
        }
        0
    }

    /// `DCM2_fixed_pattern_data::find_components()` (0x4e1430) of the pattern node `pattern` for `component`: the
    /// fixed pattern bonds, with the top of the stack at the end. O(n + b) in the nodes of the pattern stars.
    ///
    /// Each active bond of `pattern` (the active count of the list +168, from the head) whose d node has a star (slot
    /// 279, `star_node`) gives gact (`DCM2_star_node::gact_node`) and then goth: each one with the centre
    /// (`centre_fixed`, 0x4cbd10: the components 3) starts `stack_pattern_recurse(end, flag, visited, 0, null, null)`.
    /// One `DCM2_flag` marks the visited nodes of all the walks, and the function clears it at the end.
    pub(super) fn ctf_find_components(&self, pattern: Id<GNode>, component: PatternComponent) -> Vec<FixedPatternBond> {
        let mut data = Vec::new();
        let mut visited = HashSet::new();
        for h in self.active_bonds(pattern) {
            let Some(star) = self.star_of_d(self.bonds[h].d_node) else {
                continue;
            };
            let gact = self.gact_node(star);
            if self.ctf_centre_fixed(gact) {
                self.ctf_stack_pattern_recurse(pattern, component, gact, (0, None, None), 0, &mut visited, &mut data);
            }
            let goth = self.goth_node(star);
            if self.ctf_centre_fixed(goth) {
                self.ctf_stack_pattern_recurse(pattern, component, goth, (0, None, None), 0, &mut visited, &mut data);
            }
        }
        data
    }

    /// `DCM2_fixed_pattern_data::stack_pattern_recurse(g, flag, visited, m, from, d)` (0x4ce5c0): the walk from `g`
    /// along the pattern star bonds of `pattern`. `path` is (m, from, d): the sum of the multipliers since the last
    /// fixed node, that node, and the star d node of the step to `g`. O(n + b) in the nodes of the pattern stars.
    ///
    /// 1. A visited node does nothing. The recursion budget of the system (+2672) decreases by 100: refer to the
    ///    panics. Then `g` is visited.
    /// 2. If `g` has the centre (`centre_fixed`): with a node `from`, the bond (from, g, d, m) goes onto the data.
    ///    Then `g` becomes `from`, and m becomes 0.
    /// 3. Each active bond h of `g` (from the head) with a d node e that is not `d`: if the pattern node of e (slot
    ///    290) is `pattern` and the component of e is not used, the walk continues from the star partner of h
    ///    (`DCM2_h_node::star_partner`) with the sum `multiplier(e) + m` (`DCM2_pattern_d_node::multiplier`, slot 220
    ///    of e) and the step e.
    ///
    /// # Panics
    ///
    /// At the end of the recursion budget (the sticky byte +2676), and for a PATTERNED d node of `pattern` in the
    /// active bonds (its slots 303 and 304 and its star partner are not read): task K.3.
    #[allow(clippy::too_many_arguments)]
    fn ctf_stack_pattern_recurse(
        &self,
        pattern: Id<GNode>,
        component: PatternComponent,
        g: Id<GNode>,
        path: (i32, Option<Id<GNode>>, Option<Id<DNode>>),
        depth: usize,
        visited: &mut HashSet<Id<GNode>>,
        data: &mut Vec<FixedPatternBond>,
    ) {
        if visited.contains(&g) {
            return;
        }
        if depth >= RECURSE_LEVELS {
            not_ported(
                "the end of the recursion budget (+2672) in DCM2_fixed_pattern_data::stack_pattern_recurse",
                0x4c_e624,
            );
        }
        visited.insert(g);
        let (mut multiplier, mut from, came) = path;
        if self.ctf_centre_fixed(g) {
            if let Some(f) = from {
                data.push(FixedPatternBond {
                    from: f,
                    to: g,
                    d: came.expect("a step of stack_pattern_recurse has its d node"),
                    multiplier,
                });
            }
            from = Some(g);
            multiplier = 0;
        }
        for h in self.active_bonds(g) {
            let e = self.bonds[h].d_node;
            if Some(e) == came {
                continue;
            }
            if self.patterned_d(e).is_some_and(|x| x.pattern == pattern) {
                not_ported(
                    "a PATTERNED d node of the pattern in DCM2_fixed_pattern_data::stack_pattern_recurse",
                    0x4c_e6e0,
                );
            }
            let Some(star) = self.pattern_star_of_d(e) else {
                continue;
            };
            if self.star_third_node(star) != pattern || self.ctf_pattern_component_used(component, e) {
                continue;
            }
            let partner = self
                .star_partner_of(star, self.bonds[h].g_node)
                .expect("stack_pattern_recurse (0x4ce5c0): an end of a pattern star has a star partner");
            let step = self.ctf_pattern_d_multiplier(e).wrapping_add(multiplier);
            self.ctf_stack_pattern_recurse(
                pattern,
                component,
                partner,
                (step, from, Some(e)),
                depth + 1,
                visited,
                data,
            );
        }
    }

    /// `centre_fixed(g)` (0x4cbd10): the integer +48 of `g` has the components 3. O(1).
    fn ctf_centre_fixed(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].number & CENTRE != 0
    }

    /// `is_angle_component_used(d)` (0x4cbce0) or `is_centre_component_used(d)` (0x4cbcb0) of a star d node of a
    /// rigid star. O(1).
    fn ctf_pattern_component_used(&self, component: PatternComponent, d: Id<DNode>) -> bool {
        let rigid = self.ctf_rigid_star_of(d);
        let number = self.d_nodes[d].number;
        match component {
            PatternComponent::Angle => !rigid.active_angle() || number & ANGLE_USED != 0,
            PatternComponent::Centre => !rigid.active_centre() || number & CENTRE_USED != 0,
        }
    }

    /// `DCM2_pattern_d_node::multiplier()` (0x7bec30) of the star d node `d` of a pattern star: the multiplier m of the
    /// data of the PATTERNED d node (slot 368 of the star, then slot 23 of its dimension data, the cached multiplier
    /// +144). The result is −m (`neg`) if the g node of the first bond of the PATTERNED d node is not the g node of the
    /// first bond of `d`. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    pub(super) fn ctf_pattern_d_multiplier(&self, d: Id<DNode>) -> i32 {
        let origin = self
            .pattern_star_origin(d)
            .expect("DCM2_pattern_d_node::multiplier (0x7bec30) of a star d node of a pattern star");
        let m = self.patterned_d(origin).map_or(0, |x| x.multiplier);
        let first = |x: Id<DNode>| self.bonds[self.d_nodes[x].bonds[0]].g_node;
        if first(origin) == first(d) { m } else { m.wrapping_neg() }
    }

    /// `analyse_linear_pattern_pat_angle(P, identicals, from, d, to, m)` (0x4df950): the angle of the pattern P from
    /// the fixed pattern bond `b`. O(n + b) for the walk of a move.
    ///
    /// 1. A line `from` (the type 1): 0 unless P has the value (the components 0x81), and `from` and `to` have the
    ///    direction (the components 5). Without the direction of P: the angle move with `DCM2_t_t_ll`. Else the test.
    /// 2. The types other than a point and a circle give 0. If `from` has the centre (the components 3): 6 if `to`
    ///    has no centre. Then without the direction of P: the angle move with `DCM2_t_t_pp`. Else the test. Without
    ///    the centre of `from`: 6 if `to` has the centre, else 0.
    ///
    /// The angle move: the transform T of the pattern transform with offset 1 written 0 after it. A failure gives 5.
    /// Else `transform_stack(identicals, T)`, the equivalences of P with the ANGLED and the component 4,
    /// `mark_angle_component_used(d)`, and 1. The test: 3 if `DCM2_geometries_angle_patterned(from, to, P, m, L, A,
    /// null)` (0 for m = 0), else 5.
    fn ctf_analyse_linear_pattern_pat_angle(
        &mut self,
        pattern: Id<GNode>,
        identicals: &[Id<GNode>],
        b: &FixedPatternBond,
    ) -> BondResult {
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let kind = u32::try_from(self.geometry(b.from).kind.0).unwrap_or(u32::MAX);
        if kind == 1 {
            let np = n(self, pattern);
            if np & VALUE == 0 || n(self, b.from) & DIRECTION == 0 || n(self, b.to) & DIRECTION == 0 {
                return BondResult::Nothing;
            }
            if np & DIRECTION == 0 {
                return self.ctf_pattern_angle_move(pattern, identicals, b, true);
            }
            return self.ctf_pattern_angle_result(pattern, b);
        }
        if kind & !2 != 0 {
            return BondResult::Nothing;
        }
        let to_centre = n(self, b.to) & CENTRE != 0;
        if n(self, b.from) & CENTRE == 0 {
            return if to_centre {
                BondResult::Simultaneous
            } else {
                BondResult::Nothing
            };
        }
        if !to_centre {
            return BondResult::Simultaneous;
        }
        if n(self, pattern) & DIRECTION == 0 {
            return self.ctf_pattern_angle_move(pattern, identicals, b, false);
        }
        self.ctf_pattern_angle_result(pattern, b)
    }

    /// The angle move of `analyse_linear_pattern_pat_angle`: refer to [`Self::ctf_analyse_linear_pattern_pat_angle`].
    /// `lines` selects `DCM2_t_t_ll`, else `DCM2_t_t_pp`. O(n + b) for the walk.
    fn ctf_pattern_angle_move(
        &mut self,
        pattern: Id<GNode>,
        identicals: &[Id<GNode>],
        b: &FixedPatternBond,
        lines: bool,
    ) -> BondResult {
        let mut t = Transform2d::IDENTITY;
        let ok = if lines {
            self.ctf_t_t_ll(pattern, b.from, b.to, b.multiplier, &mut t)
        } else {
            self.ctf_t_t_pp(pattern, b.from, b.to, b.multiplier, &mut t)
        };
        t.offset_1 = 0.0;
        if !ok {
            return BondResult::Inconsistent;
        }
        self.ctf_transform_stack(identicals, &t);
        self.ctf_matching_one(pattern, bond_type::ANGLED, Make::Angled, comp::DIRECTION, None);
        self.ctf_mark_angle_component_used(b.d);
        BondResult::Solved
    }

    /// 3 if `DCM2_geometries_angle_patterned(from, to, P, m, L, A, null)` (0x5c1bc0) is true, else 5. The function
    /// gives 0 for m = 0. O(1).
    fn ctf_pattern_angle_result(&self, pattern: Id<GNode>, b: &FixedPatternBond) -> BondResult {
        if b.multiplier != 0 && self.angle_patterned(b.from, b.to, pattern, b.multiplier, false) {
            BondResult::AngleComponent
        } else {
            BondResult::Inconsistent
        }
    }

    /// `analyse_linear_pattern_pat_centre(P, identicals, b)` (0x4d7fa0): the value of the pattern P from the fixed
    /// pattern bond `b`. O(n) for a move.
    ///
    /// 1. A line `from`: 0 unless P has the direction (the components 5), and `from` and `to` have the direction. If
    ///    `from` has no full position (the components 0x41): 6 if `to` has it, else 0. Then 6 if `to` has no full
    ///    position. Without the value of P (the components 0x81): the value move with `DCM2_t_t_ll`. Else the test.
    /// 2. The types other than a point and a circle give 0. If `from` has the centre: 6 if `to` has no centre. Then
    ///    without the value of P: the value move with `DCM2_t_t_pp`. Else the test. Without the centre of `from`: 6
    ///    if `to` has the centre, else 0.
    ///
    /// The value move: the transform T of the pattern transform with c = 1 and s = 0 written after it. A failure gives
    /// 5. Else `transform_stack(identicals, T)`, P gets the value (the component 0x80, with no occ stacks),
    /// `mark_centre_component_used(d)`, and 1. The test: `5 − DCM2_geometries_centre_patterned(from, to, P, m, L, A)`
    /// (0 for m = 0).
    fn ctf_analyse_linear_pattern_pat_centre(
        &mut self,
        pattern: Id<GNode>,
        identicals: &[Id<GNode>],
        b: &FixedPatternBond,
    ) -> BondResult {
        let n = |s: &Self, x: Id<GNode>| s.g_nodes[x].number;
        let kind = u32::try_from(self.geometry(b.from).kind.0).unwrap_or(u32::MAX);
        if kind == 1 {
            let np = n(self, pattern);
            if np & DIRECTION == 0 {
                return BondResult::Nothing;
            }
            let nf = n(self, b.from);
            if nf & DIRECTION == 0 || n(self, b.to) & DIRECTION == 0 {
                return BondResult::Nothing;
            }
            let to_position = n(self, b.to) & POSITION != 0;
            if nf & POSITION == 0 {
                return if to_position {
                    BondResult::Simultaneous
                } else {
                    BondResult::Nothing
                };
            }
            if !to_position {
                return BondResult::Simultaneous;
            }
            if np & VALUE == 0 {
                return self.ctf_pattern_value_move(pattern, identicals, b, true);
            }
            return self.ctf_pattern_centre_result(pattern, b);
        }
        if kind & !2 != 0 {
            return BondResult::Nothing;
        }
        let to_centre = n(self, b.to) & CENTRE != 0;
        if n(self, b.from) & CENTRE == 0 {
            return if to_centre {
                BondResult::Simultaneous
            } else {
                BondResult::Nothing
            };
        }
        if !to_centre {
            return BondResult::Simultaneous;
        }
        if n(self, pattern) & VALUE == 0 {
            return self.ctf_pattern_value_move(pattern, identicals, b, false);
        }
        self.ctf_pattern_centre_result(pattern, b)
    }

    /// The value move of `analyse_linear_pattern_pat_centre`: refer to [`Self::ctf_analyse_linear_pattern_pat_centre`].
    /// `lines` selects `DCM2_t_t_ll`, else `DCM2_t_t_pp`. O(n).
    fn ctf_pattern_value_move(
        &mut self,
        pattern: Id<GNode>,
        identicals: &[Id<GNode>],
        b: &FixedPatternBond,
        lines: bool,
    ) -> BondResult {
        let mut t = Transform2d::IDENTITY;
        let ok = if lines {
            self.ctf_t_t_ll(pattern, b.from, b.to, b.multiplier, &mut t)
        } else {
            self.ctf_t_t_pp(pattern, b.from, b.to, b.multiplier, &mut t)
        };
        t.c = 1.0;
        t.s = 0.0;
        if !ok {
            return BondResult::Inconsistent;
        }
        self.ctf_transform_stack(identicals, &t);
        self.ctf_set_int(pattern, self.g_nodes[pattern].number | PATTERN_VALUE);
        self.ctf_mark_centre_component_used(b.d);
        BondResult::Solved
    }

    /// `5 − DCM2_geometries_centre_patterned(from, to, P, m, L, A)` (0x5c1bf0): 4 if the centres are patterned, else
    /// 5. The function gives 0 for m = 0. O(1).
    fn ctf_pattern_centre_result(&self, pattern: Id<GNode>, b: &FixedPatternBond) -> BondResult {
        if b.multiplier != 0 && self.centre_patterned(b.from, b.to, pattern, b.multiplier) {
            BondResult::CentreComponent
        } else {
            BondResult::Inconsistent
        }
    }

    /// `analyse_linear_pattern_pat_centre(P, identicals, b1, b2)` (0x4dfee0): the angle and the value of the pattern
    /// P from two fixed pattern bonds of lines. O(n + b) for the walk.
    ///
    /// The ends `from` of the two bonds must be lines (the type 1) that are not parallel (`DCM2_g_node::parallel`,
    /// the parallel class +148), else the result is 0. Then T from `DCM2_t_t_ll_ll` of the two temporary bond data. A
    /// failure gives 5. Else `transform_stack(identicals, T)`, the equivalences of P with the ANGLED and the component
    /// 4, P gets the value (0x80), `mark_centre_component_used` of the two d nodes, and 1.
    fn ctf_analyse_linear_pattern_pat_centre_pair(
        &mut self,
        pattern: Id<GNode>,
        identicals: &[Id<GNode>],
        b1: &FixedPatternBond,
        b2: &FixedPatternBond,
    ) -> BondResult {
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        if !line(self, b1.from) || !line(self, b2.from) || self.g_parallel(b1.from, b2.from) {
            return BondResult::Nothing;
        }
        let mut t = Transform2d::IDENTITY;
        if !self.ctf_t_t_ll_ll(pattern, b1, b2, &mut t) {
            return BondResult::Inconsistent;
        }
        self.ctf_transform_stack(identicals, &t);
        self.ctf_matching_one(pattern, bond_type::ANGLED, Make::Angled, comp::DIRECTION, None);
        self.ctf_set_int(pattern, self.g_nodes[pattern].number | PATTERN_VALUE);
        self.ctf_mark_centre_component_used(b1.d);
        self.ctf_mark_centre_component_used(b2.d);
        BondResult::Solved
    }

    /// `DCM2_t_t_pp(bond, T)` (0x7b5ed0) with the bond data (P, a, b) and a temporary PATTERNED dimension data of a
    /// and b with the multiplier m: the turn and the value of the linear pattern P that put b at m steps from a. The
    /// result is `false` for the result 0, and `true` for 2. O(1).
    ///
    /// 1. m is slot 22 of the data with (a, b), thus m. m = 0 gives 0.
    /// 2. v = `pattern_value(true)`, u = the direction of P (`gm_direction`), and r = b − a with the positions
    ///    (`gm_value_f`, then slot 169 of b). The sign is +1 if 0 < v·m (`cmpnltsd` with `blendvpd`, thus −1 for a
    ///    NaN), else −1.
    /// 3. If |r| > Lg (the g2 globals +88 of P, `comisd` with `ja`): w = (r / |r|)·sign (`operator/=` and
    ///    `operator*=`), and T turns around the origin with the sine `w × u` and the cosine `w % u` (`then_rotate`
    ///    with L, A, and E).
    /// 4. Offset 1 of T becomes `(|r|·sign) / m − pattern_value(true)` (a write, not `then_offset_1`).
    fn ctf_t_t_pp(&self, pattern: Id<GNode>, a: Id<GNode>, b: Id<GNode>, m: i32, t: &mut Transform2d) -> bool {
        if m == 0 {
            return false;
        }
        let g = self.bond_globals();
        let view = g.view;
        let p = self.bond_geometry(pattern);
        let v = p.pattern_value(&view);
        let u = p.direction(&view);
        let pa = self.bond_geometry(a).value(&view);
        let pb = self.bond_geometry(b).value(&view);
        let r = pb - pa;
        let length = r.length();
        let mf = f64::from(m);
        let sign = if 0.0 < v * mf { 1.0 } else { -1.0 };
        if length > g.accuracy {
            let unit = Vec2::new(r.x / length, r.y / length);
            let w = Vec2::new(unit.x * sign, unit.y * sign);
            let cosine = w.dot(u);
            let sine = w.cross(u);
            t.then_rotate_composed(Vec2::ZERO, sine, cosine, g.linear, g.angular, g.epsilon);
        }
        t.offset_1 = (length * sign) / mf - p.pattern_value(&view);
        true
    }

    /// `DCM2_t_t_ll(bond, T)` (0x7b93c0) with the bond data (P, a, b) of two lines and a temporary PATTERNED dimension
    /// data with the multiplier m. The result is `false` for the result 0, and `true` for 2. O(1).
    ///
    /// 1. q = (a + b)·0.5 with the base points (slot 169 of b, then `gm_value_f`), and u = slot 94 of P
    ///    (`pattern_direction(true, true)`). m = 0 gives 0.
    /// 2. L1 = `DCM2_line(q, u)`. If L1 intersects a and then b (`DCM2_lines_intersect`) at p1 and p2: step 4.
    /// 3. Else if `DCM2_geometry::identical(a, b, Lg, E, false)`: 2, and T does not change. Else w =
    ///    `D3U_normalise(b − a)` (`gm_value_f`, then slot 169 of b), and `DCM2_t_make_parallel(P, DCM2_line(a, w), R)`
    ///    from the identity, then T becomes `R ∘ T` (`DCM2_transform_2d::apply` with A and E). u becomes w. If
    ///    `DCM2_line(q, w)` does not intersect a and then b: 0.
    /// 4. `then_offset_1(((p2 − p1) % u) / m − pattern_value(true))` with E, and 2.
    fn ctf_t_t_ll(&self, pattern: Id<GNode>, a: Id<GNode>, b: Id<GNode>, m: i32, t: &mut Transform2d) -> bool {
        let g = self.bond_globals();
        let view = g.view;
        let (ga, gb, p) = (
            self.bond_geometry(a),
            self.bond_geometry(b),
            self.bond_geometry(pattern),
        );
        let qb = gb.value(&view);
        let qa = ga.value(&view);
        let sum = qa + qb;
        let q = Vec2::new(sum.x * 0.5, sum.y * 0.5);
        let mut u = p.pattern_direction(&view, true, true);
        if m == 0 {
            return false;
        }
        let hits = |line: &BondGeometry| {
            lines_intersect(line, &ga, &view).and_then(|p1| lines_intersect(line, &gb, &view).map(|p2| (p1, p2)))
        };
        let (p1, p2) = match hits(&temporary_line(q, u)) {
            Some(points) => points,
            None => {
                if identical(&ga, &gb, g.accuracy, g.epsilon, false, &view) {
                    return true;
                }
                let base = ga.value(&view);
                let w = normalise(gb.value(&view) - base);
                let mut r = Transform2d::IDENTITY;
                self.t_make_parallel_to(pattern, &temporary_line(base, w), ParallelMode::Nearest, &mut r);
                r.compose_onto(t, g.angular, g.epsilon, false);
                u = w;
                match hits(&temporary_line(q, w)) {
                    Some(points) => points,
                    None => return false,
                }
            }
        };
        let s = (p2 - p1).dot(u);
        t.offset_1 += s / f64::from(m) - p.pattern_value(&view);
        true
    }

    /// `DCM2_t_t_ll_ll(bond1, bond2, T)` (0x7b6290) with the bond data (P, a1, b1) and (P, a2, b2) of the two fixed
    /// pattern bonds of lines: the turn and the value of the linear pattern P. The result is `false` for the result 0,
    /// and `true` for 2. O(1).
    ///
    /// 1. d1 and d2 are the directions of a1 and a2 (`gm_direction_f`). A > |d1 × d2| gives 0 (`comisd` with `ja`).
    ///    Then |d1 × e1| > A and |d2 × e2| > A give 0, with e1 and e2 the directions of b1 and b2 (slot 52 with
    ///    `(true, true)`).
    /// 2. The points: q1 and q2 of a1 and a2 (`gm_value_f`), r1 and r2 of b1 and b2 (slot 51). k1 and k2 are slot 22
    ///    of the data with (b, a), thus −m1 and −m2. A k of 0 gives 0.
    /// 3. x1 = (k2·(q1 − r1)) × d1 and x2 = (k1·(q2 − r2)) × d2, and u = slot 94 of P.
    /// 4. If Lg > |x1| (the g2 globals +88): Lg > |x2| gives 0. Else s = d1, and t = ((q2 − r2) × d2) / (k2·(s × d2)).
    ///    Else if not Lg > |x2| (`jbe`): s = `D3U_normalise(d1·(−x2 / x1) + d2)`, and t = ((q1 − r1) × d1) / (k1·(s ×
    ///    d1)). Else s = d2, and t = ((q1 − r1) × d1) / ((s × d1)·k1).
    /// 5. If 0 > s % u: s and t change their signs. T turns around q1 with the sine `s × u` and the cosine `s % u`
    ///    (`then_rotate` with L, A, and E), then `then_offset_1(t − pattern_value(true))` with E, and 2.
    fn ctf_t_t_ll_ll(
        &self,
        pattern: Id<GNode>,
        b1: &FixedPatternBond,
        b2: &FixedPatternBond,
        t: &mut Transform2d,
    ) -> bool {
        let g = self.bond_globals();
        let view = g.view;
        let (a1, a2) = (self.bond_geometry(b1.from), self.bond_geometry(b2.from));
        let (e1, e2) = (self.bond_geometry(b1.to), self.bond_geometry(b2.to));
        let d1 = a1.direction(&view);
        let d2 = a2.direction(&view);
        if g.angular > d1.cross(d2).abs() {
            return false;
        }
        if d1.cross(e1.line_direction(&view, true, true)).abs() > g.angular {
            return false;
        }
        if d2.cross(e2.line_direction(&view, true, true)).abs() > g.angular {
            return false;
        }
        let q1 = a1.value(&view);
        let r1 = e1.line_base_point(&view);
        let q2 = a2.value(&view);
        let r2 = e2.line_base_point(&view);
        let (k1, k2) = (b1.multiplier.wrapping_neg(), b2.multiplier.wrapping_neg());
        if k1 == 0 || k2 == 0 {
            return false;
        }
        let scale = |k: i32, v: Vec2| Vec2::new(f64::from(k) * v.x, f64::from(k) * v.y);
        let x1 = scale(k2, q1 - r1).cross(d1);
        let x2 = scale(k1, q2 - r2).cross(d2);
        let u = self.bond_geometry(pattern).pattern_direction(&view, true, true);
        let lg = g.accuracy;
        let (mut s, mut value) = if lg > x1.abs() {
            if lg > x2.abs() {
                return false;
            }
            (d1, (q2 - r2).cross(d2) / (f64::from(k2) * d1.cross(d2)))
        } else if crate::branch::jbe(lg, x2.abs()) {
            let f = -x2 / x1;
            let s = normalise(Vec2::new(f * d1.x, f * d1.y) + d2);
            (s, (q1 - r1).cross(d1) / (f64::from(k1) * s.cross(d1)))
        } else {
            (d2, (q1 - r1).cross(d1) / (d2.cross(d1) * f64::from(k1)))
        };
        if 0.0 > s.dot(u) {
            s = Vec2::new(-s.x, -s.y);
            value = -value;
        }
        t.then_rotate_composed(q1, s.cross(u), s.dot(u), g.linear, g.angular, g.epsilon);
        t.offset_1 += value - self.bond_geometry(pattern).pattern_value(&view);
        true
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The fixed line 1, the points 2 at (0, 0) and 3 at (3.25, 0.5), a linear pattern of the line, and the pattern
    /// star of a PATTERNED d node of the two points with the multiplier 2. The two points have the centre (the
    /// components 3), as after a fix of the analysis. The result has the system, the points, the pattern, and the
    /// star d nodes of the points.
    fn fixed_points_of_a_pattern() -> (System<TestApp>, [Id<GNode>; 3], [Id<DNode>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        s.prepare_patterned_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the PATTERNED d node has its star");
        s.globals.apply_state = crate::model::view::ApplyState(1);
        s.g_nodes[g[1]].number = comp::ALL | comp::CENTRE;
        s.g_nodes[g[2]].number = comp::ALL | comp::CENTRE;
        let ds = s.star_d_nodes(star);
        (s, [g[1], g[2], pattern], ds)
    }

    #[test]
    fn the_data_has_the_path_between_the_two_fixed_ends() {
        let (s, [a, b, pattern], ds) = fixed_points_of_a_pattern();
        let path = FixedPatternBond {
            from: a,
            to: b,
            d: ds[0],
            multiplier: 2,
        };
        assert_eq!(s.ctf_find_components(pattern, PatternComponent::Centre), [path]);
        assert_eq!(s.ctf_find_components(pattern, PatternComponent::Angle), [path]);
        assert_eq!(
            s.ctf_pattern_d_multiplier(ds[1]),
            -2,
            "the first bond of d2 is on the second end"
        );
    }

    #[test]
    fn a_used_component_or_a_free_end_gives_no_path() {
        let (mut s, [_, b, pattern], ds) = fixed_points_of_a_pattern();
        for d in ds {
            s.d_nodes[d].number |= CENTRE_USED;
        }
        assert!(s.ctf_find_components(pattern, PatternComponent::Centre).is_empty());
        assert_eq!(s.ctf_find_components(pattern, PatternComponent::Angle).len(), 1);
        s.g_nodes[b].number = 0;
        assert!(s.ctf_find_components(pattern, PatternComponent::Angle).is_empty());
    }

    #[test]
    fn t_t_pp_gives_the_value_and_the_turn_of_the_pattern() {
        let (s, [a, b, pattern], _) = fixed_points_of_a_pattern();
        let view = s.bond_globals().view;
        let v = s.bond_geometry(pattern).pattern_value(&view);
        let mut t = Transform2d::IDENTITY;
        assert!(s.ctf_t_t_pp(pattern, a, b, 2, &mut t));
        let r = Vec2::new(3.25, 0.5);
        let sign = if 0.0 < v * 2.0 { 1.0 } else { -1.0 };
        assert_eq!(t.offset_1, (r.length() * sign) / 2.0 - v);
        let turned = t.apply_with_tolerance(Vec2::new(1.0, 0.0), 1.0e-12);
        assert!(
            (turned.x * sign - r.x / r.length()).abs() < 1.0e-12
                && (turned.y * sign - r.y / r.length()).abs() < 1.0e-12,
            "the pattern direction turns onto the direction of b − a: {turned:?}"
        );
        assert!(!s.ctf_t_t_pp(pattern, a, b, 0, &mut t), "the multiplier 0");
    }
}
