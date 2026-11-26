//! The local subdiagram (`DCM2_local_subdiagram`, constructor 0x683910) of a geometry with the term of a non-linear
//! equation, the rank test of its resolve stage, and the finite difference of the derivative of a g node term
//! (`DCM2_cf_node::derivative_value`, 0x2d4eb0).
//!
//! The path of `e2_equation_g_node` (measured with `gdb`): `DCM2_g_node_data::resolvable` (0x90a110) of the circle
//! has an active cf node, thus `DCM2_local_subdiagram::resolvable` (0x687b10) gives the code 23. Then
//! `determine_resolve_level` (0x908a00) calls `DCM2_local_subdiagram::mark_resolved` (0x683c90), and
//! `DCM2_subdiagram::resolvable` (0xaca400) takes the trial path with n = 3, m = 1, and s = 3. The two
//! `matrix_rank` calls (0xacab1f and 0xacad32) each write the row of the equation with three finite differences
//! (`DCM2_nl_equation_row::write_derivative`, 0x70a700). The result is 0, thus the level is 0. After the variable
//! of the equation resolves, its resolve makes the three cf nodes of the circle passive, one at a time.

use d3u::maths;
use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::System;
use super::e_node::{ENode, EType};
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::list::nodes_of;
use crate::numeric::params::SubResolvabilityParameters;
use crate::numeric::subdiagram::{NumericG, Subdiagram};

/// `DCM2_sub_resolvability_parameters::build_for_single_subdiagram()` (0xabbb80): 0x1000100000100, the bytes 1, 4,
/// and 6 set.
const SINGLE_SUBDIAGRAM: [bool; 7] = [false, true, false, false, true, false, true];
/// The factor of the step test of `DCM2_cf_node::derivative_value` (`dbl_B883F0`)
const STEP_TEST: f64 = 0.1;
/// The number of components of the increments of `canonical_modify` (`MAX_COMPONENTS` of `numeric::jiggle`)
const COMPONENTS: usize = 6;

/// The counts of `DCM2_local_subdiagram::locate_subdiagram(&a1, &a2, &a3, &a4)` (0x6873a0)
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct LocateCounts {
    /// a1: the angular freedoms (slot 664) of the members
    pub angular: i32,
    /// a2: the other freedoms of the members (+136 minus the internal and the angular freedoms)
    pub other: i32,
    /// a3: the internal freedoms of the members (`DCM2_g_node::internal_freedoms`)
    pub internal: i32,
    /// a4: the members that are not a variable (slot 2480) and not an equal size node (slot 2136)
    pub plain: i32,
}

/// `DCM2_local_subdiagram::DCM2_local_subdiagram(system, g)` (0x683910): the base constructor with the flag 1 (+176),
/// and the vtable of the local subdiagram ([`Subdiagram::local`]). O(1).
#[must_use]
pub fn new_local_subdiagram(g: Id<GNode>) -> Subdiagram {
    let mut s = Subdiagram::new(g, true);
    s.local = true;
    s
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::n_active_cf()` (0x60e660): the active count (+16) of the cf list (+344) of `g`. O(e·t) in the e
    /// nodes and their terms, because the port finds the g node terms in the stacks of the e nodes.
    #[must_use]
    pub fn n_active_cf(&self, g: Id<GNode>) -> usize {
        if self.is_public_variable(g) {
            return self.active_cfs(g).len();
        }
        self.e_nodes
            .iter()
            .flat_map(|(_, e)| &e.terms)
            .filter(|t| t.variable == g && !t.passive)
            .count()
    }

    /// The e node of the g node terms in the cf list (+344) of the geometry `g`, or `None` if `g` has no g node term.
    /// O(e·t).
    ///
    /// # Panics
    ///
    /// If `g` is a term of more than one e node: the sequence of the cf list is not measured (task N.3).
    #[must_use]
    pub(crate) fn geometry_term_equation(&self, g: Id<GNode>) -> Option<Id<ENode>> {
        let mut found = self
            .e_nodes
            .iter()
            .filter(|(_, node)| node.terms.iter().any(|t| t.variable == g));
        let first = found.next().map(|(e, _)| e);
        assert!(
            found.next().is_none(),
            "the cf list of a geometry with the terms of two e nodes comes with task N.3"
        );
        first
    }

    /// The cf loop of `DCM2_subdiagram::component_constrained` (0xab5fc0, the decompiled lines 154 thru 163): `true` if
    /// an active cf node of `g` has the component `c` (+80). O(e·t).
    ///
    /// The path of the offset-1 component (the decompiled lines 168 thru 313) is not read. The measured n = 3 of the
    /// circle of `e2_equation_g_node` shows that the radius component is constrained too.
    #[must_use]
    pub(crate) fn active_term_component(&self, g: Id<GNode>, c: i32) -> bool {
        let Ok(c) = usize::try_from(c) else {
            return false;
        };
        self.e_nodes
            .iter()
            .flat_map(|(_, e)| &e.terms)
            .any(|t| t.variable == g && !t.passive && t.component == Some(c))
    }

    /// The collect of `DCM2_local_subdiagram::collect_members` (slot 96, 0x686440) for the measured shape: the seed
    /// is the only member, and the e nodes of its active cf nodes are the v records. O(e·t).
    ///
    /// The original walks with `DCM2_g_node::collect_local_subdiagram` (0x684c40). In `e2_equation_g_node` the walk
    /// gives one member (the circle) and one v record (the e node), and the free variable of the e node is not a
    /// member (measured with `gdb`).
    ///
    /// # Panics
    ///
    /// For a seed with a bond, for more than one e node, and for an e node with a term that is not the seed and not a
    /// public variable: the walk of 0x684c40 comes with task N.3.
    fn collect_local_members(&self, s: &mut Subdiagram) {
        let g = s.seed;
        assert!(
            self.g_nodes[g].fixed.0 > super::nodes::FixedState::FROZEN.0,
            "DCM2_g_node::collect_local_subdiagram (0x684c40) of a fixed or frozen seed comes with task N.3"
        );
        assert!(
            nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds).is_empty(),
            "DCM2_g_node::collect_local_subdiagram (0x684c40) of a seed with a bond comes with task N.3"
        );
        let mut equations: Vec<Id<ENode>> = Vec::new();
        for (e, node) in self.e_nodes.iter() {
            if node.terms.iter().any(|t| t.variable == g && !t.passive) && !equations.contains(&e) {
                equations.push(e);
            }
        }
        assert!(
            equations.len() == 1,
            "DCM2_g_node::collect_local_subdiagram (0x684c40) with {} e nodes comes with task N.3",
            equations.len()
        );
        let others_are_variables = self.e_nodes[equations[0]]
            .terms
            .iter()
            .all(|t| t.variable == g || self.is_public_variable(t.variable));
        assert!(
            others_are_variables,
            "DCM2_g_node::collect_local_subdiagram (0x684c40) of an e node with two geometries comes with task N.3"
        );
        s.g = vec![NumericG::new(g)];
        s.equations = equations;
    }

    /// `DCM2_local_subdiagram::locate_subdiagram(&a1, &a2, &a3, &a4)` (0x6873a0). The result is `None` for the result
    /// 0 of the original, else the counts. O(e·t).
    ///
    /// 1. Slot 96 (`collect_members`), then `process_members`. No member gives `None`.
    /// 2. Each member adds its freedoms to the counts (the byte +3676 is clear, thus no regeneration).
    /// 3. Each v record of a non-linear e node calls `remove_non_linear_equation` (0x684240). It changes the counts
    ///    only for a member that is a dimension variable (`variable_v`), and the members are not variables.
    ///
    /// # Panics
    ///
    /// For a member that is a variable or an equal size node, for an inequality e node (the bit 0 of +228), and for
    /// the panics of the collect.
    fn locate_subdiagram(&self, s: &mut Subdiagram) -> Option<LocateCounts> {
        self.collect_local_members(s);
        if s.g.is_empty() {
            return None;
        }
        let _ = self.process_members(s);
        let mut counts = LocateCounts::default();
        for r in &s.g {
            let g = r.node;
            assert!(
                !self.is_public_variable(g) && self.g_nodes[g].equal_size.is_none(),
                "a variable or an equal size member of locate_subdiagram (0x6873a0) comes with task N.3"
            );
            counts.plain += 1;
            let kind = self.geometry(g).kind;
            let angular = super::resolve::angular_freedoms(kind);
            let internal = super::resolve::internal_freedoms(kind);
            let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
            counts.angular += angular;
            counts.other += freedoms - (internal + angular);
            counts.internal += internal;
        }
        for &e in &s.equations {
            assert!(
                self.e_nodes[e].equation.kind == EType::NON_LINEAR,
                "a linear e node or an inequality of locate_subdiagram (0x6873a0) comes with task N.3"
            );
        }
        Some(counts)
    }

    /// `DCM2_local_subdiagram::resolvable()` (0x687b10): the code of the local subdiagram of `g`. O(e·t).
    ///
    /// With the counts of `locate_subdiagram` (0x6873a0): a1 < 0 gives 22 if the first member is a line (type 1), a2 is
    /// 0, and a4 is 1, else 0. Else, with v = a3, or `a3 | (a1 + a2 + a3)` if a2 < 0, the code is 23 if v is not
    /// negative, else 0.
    pub fn local_subdiagram_resolvable(&self, g: Id<GNode>) -> i32 {
        let mut s = new_local_subdiagram(g);
        let Some(c) = self.locate_subdiagram(&mut s) else {
            return 0;
        };
        if c.angular < 0 {
            let line = self.geometry(s.g[0].node).kind.0 == 1;
            return if line && c.other == 0 && c.plain == 1 { 22 } else { 0 };
        }
        let v = if c.other < 0 {
            c.internal | (c.angular + c.other + c.internal)
        } else {
            c.internal
        };
        if v < 0 { 0 } else { 23 }
    }

    /// The codes 22 and 23 of `DCM2_g_node::determine_resolve_level` (0x908a00, notes section 104.1) with
    /// `DCM2_local_subdiagram::mark_resolved(&s, code == 22)` (0x683c90). The result is the level. O(e·t) and the
    /// cost of the rank test.
    ///
    /// `mark_resolved` writes the byte +3673, builds the parameters of a single subdiagram, and calls
    /// `DCM2_subdiagram::resolvable(&s, params, true)`. The port does the collect of slot 96 itself, then calls
    /// [`Self::subdiagram_resolvable`] with `collect` false: the original clears the result of `process_members`
    /// (+357) after the collect. A result other than 1 is the level. The pruner gives `false` in the port.
    ///
    /// # Panics
    ///
    /// For an ellipse with more than five constraints, for the level 1 (the s index and the regeneration test of a
    /// member), and for the panics of the rank test.
    pub fn local_subdiagram_level(&mut self, g: Id<GNode>, code: i32) -> i32 {
        assert!(
            self.geometry(g).kind.0 != 3,
            "the ellipse of the local subdiagram of determine_resolve_level (0x908a00) comes with task N.3"
        );
        // The byte +3673 (`code == 22`) has no reader in the port.
        let _ = code;
        let mut s = new_local_subdiagram(g);
        self.collect_local_members(&mut s);
        let _ = self.process_members(&s);
        let mut params = SubResolvabilityParameters(SINGLE_SUBDIAGRAM);
        let mut estimate = 0.0;
        let level = self.subdiagram_resolvable(&mut s, &mut params, false, Some(&mut estimate));
        assert!(
            level != 1,
            "the level 1 of a local subdiagram (DCM2_local_subdiagram::mark_resolved, 0x683c90) comes with task N.3"
        );
        level
    }

    /// `DCM2_subdiagram::globally_overconstrained()` (0xab8530) for one member of the type 0 or 2. O(1).
    ///
    /// The member counts t, its free components 0 and 1 (the mask 0x43E17FD). The types 0 and 2 are in the mask
    /// 0x21005, thus the other count stays 0, and the count of the groups stays 1. The result is
    /// `n < m + (min(t, 3) − 1)`. In `e2_equation_g_node` the circle gives t = 2, thus 3 < 1 + 1 is false.
    ///
    /// # Panics
    ///
    /// For more than one member (the group number +152 of each member), for a member of a different type, and for a
    /// member of a set or with dependees.
    #[must_use]
    pub(crate) fn globally_overconstrained(&self, s: &Subdiagram) -> bool {
        let [r] = &s.g[..] else {
            panic!(
                "globally_overconstrained (0xab8530) with {} members comes with task N.3",
                s.g.len()
            )
        };
        let kind = self.geometry(r.node).kind.0;
        assert!(
            matches!(kind, 0 | 2) && self.geometry(r.node).type_bit & 0x0A70_3800 == 0,
            "globally_overconstrained (0xab8530) of the type {kind} comes with task N.3"
        );
        let translations = (0..2).filter(|&i| r.fixed.get(i).copied() == Some(0)).count();
        let translations = i32::try_from(translations).unwrap_or(i32::MAX);
        let count = translations.min(3) - 1;
        s.n < s.m + count
    }

    /// The `DCM2_nl_equation_row` part of `make_rows` in `process_for_resolve` (0xac7e40): each e record gets one row
    /// with the next row number. O(e).
    ///
    /// # Panics
    ///
    /// If the subdiagram has a d or r record and an e record: the sequence of the v array is not measured.
    pub(crate) fn make_nl_rows(&self, s: &mut Subdiagram) {
        s.nl_rows.clear();
        if s.equations.is_empty() {
            return;
        }
        assert!(
            s.v.is_empty(),
            "the rows of a subdiagram with d records and e records (process_for_resolve, 0xac7e40) come with task N.3"
        );
        for _ in &s.equations {
            s.nl_rows.push(s.m);
            s.m += 1;
        }
    }

    /// The derivatives of the rows of the e records (`DCM2_nl_equation_row::write_derivative`, 0x70a700), before the
    /// `matrix_rank` that reads them. O(t) finite differences. Refer to [`Subdiagram::nl_derivatives`].
    ///
    /// For each cf node of the stack (+240) of the e node, from the head: a g node with a record and the component c
    /// free (fixed type 0, and c less than the count +48) gets the column of c. The factor is 1.0 (a circle and a
    /// point have no angle component, and the e node is not a conic rho equation). A derivative that does not fail
    /// gives the entry `J[row][column] = factor·d + J`.
    ///
    /// # Panics
    ///
    /// For a variable term with a record (slot 320 and slot 2480), for an angle component, and for the p node terms
    /// (+256).
    pub(crate) fn prepare_nl_derivatives(&mut self, s: &mut Subdiagram) {
        if s.nl_rows.is_empty() {
            return;
        }
        let mut entries = Vec::new();
        for (index, &e) in s.equations.iter().enumerate() {
            let row = usize::try_from(s.nl_rows[index]).expect("an nl row has a row number");
            for t in 0..self.e_nodes[e].terms.len() {
                let term = self.e_nodes[e].terms[t];
                let Some(r) = s.g.iter().chain(&s.fixed).find(|r| r.node == term.variable) else {
                    continue;
                };
                let Some(c) = term.component else {
                    panic!("the variable term of DCM2_nl_equation_row::write_derivative (0x70a700) comes with task N.3")
                };
                if r.columns.len() <= c || r.fixed[c] != 0 {
                    continue;
                }
                let column = usize::try_from(r.columns[c]).expect("a free component has a column");
                let angle = crate::numeric::process::angle_component(self.geometry(r.node).kind);
                assert!(
                    usize::try_from(angle).ok() != Some(c),
                    "the angle component of DCM2_nl_equation_row::write_derivative (0x70a700) comes with task N.3"
                );
                if let Some(d) = self.gcf_derivative_value(e, term.variable, c) {
                    entries.push((row, column, 1.0, d));
                }
            }
        }
        s.nl_derivatives = Some(entries);
    }

    /// Write the derivatives of [`Self::prepare_nl_derivatives`] into J: `J = factor·d + J`. O(t).
    ///
    /// # Panics
    ///
    /// If the subdiagram has an nl row and no prepared derivatives: a `matrix_rank` outside the rank test of
    /// `resolvable` (0xaca400) comes with task N.3.
    pub(crate) fn write_nl_derivatives(&self, s: &Subdiagram, j: &mut Matrix) {
        if s.nl_rows.is_empty() {
            return;
        }
        let entries = s.nl_derivatives.as_ref().expect(
            "the derivatives of DCM2_nl_equation_row (0x70a700) outside the rank test of resolvable (0xaca400) come \
             with task N.3",
        );
        for &(row, column, factor, d) in entries {
            let x = j.get_mut(row, column).expect("the row and the column are in J");
            // The original adds `factor·d + J`. An addition of two values gives the same bits in the two orders.
            *x += factor * d;
        }
    }

    /// `DCM2_gcf_node::variable_value()` (slot 32, 0x2d4270): the component `c` of the geometry `g` in the present
    /// view. A point and a circle give x for 0 and y for 1 (slot 169, `value(true)`), and a circle gives its radius
    /// (slot 54, `circle_radius(true)`) for 2. O(1).
    ///
    /// # Panics
    ///
    /// For the other geometry types (a line, an ellipse, and a parametric), which come with task N.3.
    #[must_use]
    pub fn gcf_variable_value(&self, g: Id<GNode>, c: usize) -> f64 {
        let ng = self.numeric_geometry(&NumericG::new(g));
        match (ng.value, c) {
            (GeometryValue::Point { position: p } | GeometryValue::Circle { centre: p, .. }, 0) => p.x,
            (GeometryValue::Point { position: p } | GeometryValue::Circle { centre: p, .. }, 1) => p.y,
            (GeometryValue::Circle { .. }, 2) => self.circle_radius(g, true),
            _ => panic!("DCM2_gcf_node::variable_value (0x2d4270) of this geometry comes with task N.3"),
        }
    }

    /// `DCM2_gcf_node::step_in_variable(a)` (slot 33, 0x2d3fc0): `maxsd(s, x·s)` with s = √a and x the value of the
    /// component. A negative a calls the `sqrt` of the maths library. O(1).
    #[must_use]
    pub fn gcf_step_in_variable(&self, g: Id<GNode>, c: usize, a: f64) -> f64 {
        // `sqrtsd`, or the `sqrt` of the library for a < 0: the two give the same bits.
        let s = maths::sqrt(a);
        let product = self.gcf_variable_value(g, c) * s;
        // `maxsd xmm1, xmm0`: the second operand for a NaN or for two equal values.
        if s > product { s } else { product }
    }

    /// `DCM2_gcf_node::take_step_in_variable(h)` (slot 34, 0x2d4730). The result is `false` if the new radius of a
    /// circle is less than the linear resolution. O(1).
    ///
    /// The step is `DCM2_gm_canonical_modify` with the increment h on the component c and 0.0 on the other
    /// components. For the radius of a circle, the result is `L <= r + h` (L at manager globals +88).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point or a circle, which comes with task N.3.
    pub fn gcf_take_step(&mut self, g: Id<GNode>, c: usize, h: f64) -> bool {
        let kind = self.geometry(g).kind.0;
        assert!(
            matches!(kind, 0 | 2),
            "DCM2_gcf_node::take_step_in_variable (0x2d4730) of the type {kind} comes with task N.3"
        );
        let ok = if kind == 2 && c == 2 {
            // `comisd L, r + h` with `setbe` (0x2d487d): a NaN gives `true`.
            crate::branch::jbe(self.globals.resolutions.linear, self.circle_radius(g, true) + h)
        } else {
            true
        };
        let mut increments = [0.0; COMPONENTS];
        increments[c] = h;
        self.canonical_modify(&NumericG::new(g), &increments);
        ok
    }

    /// `DCM2_cf_node::derivative_value(&d)` (slot 30, 0x2d4eb0) of the g node term with the component `c` of the
    /// geometry `g` in the non-linear e node `e`: the finite difference of the residual. The result is the
    /// derivative, or `None` if the original gives 0. O(1) and four residual callbacks or less.
    ///
    /// With x0 the value of the component and h = `step_in_variable(10ε)` (manager globals +104):
    ///
    /// 1. Step +h. If the step and the residual r₊ succeed, the next step is −2h. Else a value change of more than
    ///    0.1·h gives −2h, and no change gives −h.
    /// 2. The second step, the residual r₋, and the step +h back. With r₊: d = 0.0 if `jb(|r₊ − r₋|, L)`, else
    ///    (r₊ − r₋)/(h + h). Without r₊: one more residual r gives (r − r₋)/h.
    /// 3. A failed second step or residual: a step back (+h, or −h·[the value changed]) and one more residual r give
    ///    (r₊ − r)/h if r₊ is known.
    pub fn gcf_derivative_value(&mut self, e: Id<ENode>, g: Id<GNode>, c: usize) -> Option<f64> {
        let x0 = self.gcf_variable_value(g, c);
        let h = self.gcf_step_in_variable(g, c, self.globals.resolutions.relative);
        let mut r_plus = 0.0;
        let mut plus_ok = false;
        let x1;
        let moved;
        let factor;
        let first = self.gcf_take_step(g, c, h);
        if first {
            let (ok, r) = self.e_residual(e);
            r_plus = r;
            plus_ok = ok;
        }
        if plus_ok {
            x1 = self.gcf_variable_value(g, c);
            moved = true;
            factor = -2.0;
        } else {
            x1 = self.gcf_variable_value(g, c);
            moved = (x1 - x0).abs() > h * STEP_TEST;
            factor = if moved { -2.0 } else { -1.0 };
        }
        if self.gcf_take_step(g, c, factor * h) {
            let (ok, r_minus) = self.e_residual(e);
            if ok {
                let _ = self.gcf_variable_value(g, c);
                let _ = self.gcf_take_step(g, c, h);
                if !plus_ok {
                    let (ok, r) = self.e_residual(e);
                    return ok.then(|| (r - r_minus) / h);
                }
                let difference = r_plus - r_minus;
                if crate::branch::jb(difference.abs(), self.globals.resolutions.linear) {
                    return Some(0.0);
                }
                return Some(difference / (h + h));
            }
        }
        let x2 = self.gcf_variable_value(g, c);
        let back = if (x2 - x1).abs() > h * STEP_TEST {
            h
        } else {
            // `neg r15d` and `cvtsi2sd`: no change gives +0.0, not −0.0.
            f64::from(-i32::from(moved)) * h
        };
        let _ = self.gcf_take_step(g, c, back);
        let (ok, r) = self.e_residual(e);
        (plus_ok && ok).then(|| (r_plus - r) / h)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of `e2_equation_g_node` without the distance: the circle 1 at (0, 0) with the radius 1, the free
    /// variable 2, and the non-linear equation 4 with the circle and the variable as terms.
    fn circle_term() -> (System<TestApp>, Id<GNode>, Id<GNode>, Id<ENode>) {
        let mut app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 0.5)]);
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.equations.insert(4, (1, 3.0));
        app.coefficients.insert(6, -2.0);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a non-linear equation");
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, c), 1);
        assert_eq!(s.add_term(AppPtr::from_addr(6), e, v), 1);
        let dcm_types::handles::AnyNode::V(handle) = crate::system::delete::v_handle(v) else {
            panic!("a variable has a v handle")
        };
        s.app.residual_terms.insert(4, vec![(handle, -2.0)]);
        let _ = s.app.take_log();
        (s, c, v, e)
    }

    #[test]
    fn the_circle_term_gives_the_measured_counts_and_the_code_23() {
        let (s, c, v, _) = circle_term();
        assert_eq!((s.n_active_cf(c), s.n_active_cf(v)), (3, 1));
        let mut sub = Subdiagram::new(c, true);
        let counts = s.locate_subdiagram(&mut sub).expect("a member");
        let measured = LocateCounts {
            angular: 0,
            other: 2,
            internal: 1,
            plain: 1,
        };
        assert_eq!((counts, sub.g.len(), sub.equations.len()), (measured, 1, 1));
        assert_eq!(s.local_subdiagram_resolvable(c), 23);
        assert!(s.active_term_component(c, 2) && !s.active_term_component(c, 3));
    }

    /// The solve of `e2_equation_g_node` without the distance: the rank test gives 12 residual callbacks before the
    /// first derivative callback, its row has the measured n, m, and s, and the Newton solve gives v = 1.5.
    #[test]
    fn the_solve_does_the_rank_test_of_the_circle_then_the_newton_solve() {
        let (mut s, c, v, e) = circle_term();
        assert_eq!(s.geometry_term_equation(c), Some(e));
        // The rank test alone: the members, the row, and the result 0 of the trial path.
        let mut sub = new_local_subdiagram(c);
        s.collect_local_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        assert_eq!((sub.n, sub.m, sub.side, sub.nl_rows.clone()), (3, 1, 3, vec![0]));
        assert!(!s.globally_overconstrained(&sub));
        s.prepare_nl_derivatives(&mut sub);
        let entries = sub.nl_derivatives.clone().expect("the prepared derivatives");
        let columns: Vec<usize> = entries.iter().map(|&(_, column, _, _)| column).collect();
        assert_eq!(columns, [0, 1, 2]);
        assert!(
            entries
                .iter()
                .all(|&(row, _, factor, d)| row == 0 && factor == 1.0 && d == 0.0)
        );
        let mut j = Matrix::zeros(3, 3);
        s.write_nl_derivatives(&sub, &mut j);
        assert_eq!(j.get(0, 2), Some(0.0));
        assert_eq!(s.local_subdiagram_level(c, 23), 0);
        let _ = s.app.take_log();
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let log = s.app.take_log();
        let first = log
            .iter()
            .position(|l| l.starts_with("equation_derivative_value"))
            .expect("a derivative callback");
        let residuals = log[..first]
            .iter()
            .filter(|l| l.starts_with("equation_residual"))
            .count();
        assert_eq!(residuals, 12, "{log:?}");
        assert_eq!(s.variable_value(v), 1.5);
        assert_eq!(s.partition_of(c), s.partition_of(v));
    }

    #[test]
    #[should_panic(expected = "of a fixed or frozen seed comes with task N.3")]
    fn the_collect_stops_at_a_fixed_seed() {
        let (mut s, c, _, _) = circle_term();
        s.fix(c);
        let mut sub = new_local_subdiagram(c);
        s.collect_local_members(&mut sub);
    }

    #[test]
    fn the_step_is_the_root_of_the_resolution_times_the_larger_value() {
        let (s, c, _, _) = circle_term();
        let relative = s.globals.resolutions.relative;
        let step = s.gcf_step_in_variable(c, 0, relative);
        assert_eq!(step, maths::sqrt(relative));
        // The radius 1 gives the product 1·s, which maxsd selects for two equal values.
        assert_eq!(s.gcf_step_in_variable(c, 2, relative), maths::sqrt(relative));
        assert_eq!(s.gcf_variable_value(c, 2), 1.0);
    }

    #[test]
    fn the_finite_difference_of_a_constant_residual_is_zero_and_the_steps_cancel() {
        let (mut s, c, _, e) = circle_term();
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let before = s.gcf_variable_value(c, 0);
        assert_eq!(s.gcf_derivative_value(e, c, 0), Some(0.0));
        let residuals = s
            .app
            .take_log()
            .iter()
            .filter(|l| l.starts_with("equation_residual"))
            .count();
        assert_eq!(residuals, 2);
        assert!((s.gcf_variable_value(c, 0) - before).abs() < 1.0e-12);
        // A radius step to less than the linear resolution fails.
        assert!(!s.gcf_take_step(c, 2, -2.0));
    }
}
