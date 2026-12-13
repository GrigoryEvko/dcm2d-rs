//! The shared tests of the rules of the equal t values (task C.1ml): the functions of `DCM2_t_node_occ_base` and the
//! tests of the t nodes and of their bonds that `DCM2_equal_t_occ` and `DCM2_imply_equal_t` call.
//!
//! The stacks of the original grow downward (refer to the rules of the project). Each function here that gives a
//! stack gives it in the sequence of the pushes: the top is the last item. A walk of the original from the top reads
//! the result with `.iter().rev()`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, GNode};
use crate::system::type_classes::equivalent::{Geo2d, GeoView};
use crate::system::type_classes::{FcState, GComp, TypeClass};

/// The type COINCIDENT of a d node (+236)
pub(super) const COINCIDENT: i32 = 6;
/// The type TANGENT of a d node (+236)
pub(super) const TANGENT: i32 = 7;
/// The bit 18 of the flags of a d node (+296), which each rule of the equal t values reads: a d node with the bit
/// does not count
pub(super) const D_BIT_18: u32 = 0x4_0000;
/// The status 11 of `DCM2_s_node::status` (0x5e45c0): an offset node with this status is not in its offset tree
const STATUS_11: i32 = 11;

/// A `DCM2_ray_2d` (the component 1025) with the base point `point` and the direction `direction`, which the ray
/// keeps as it is. O(1).
const fn ray_2d(point: Vec2, direction: Vec2) -> GeoView {
    GeoView {
        comp: GComp::LINE,
        geo: Geo2d::Ray { point, direction },
    }
}

impl<F: Application> System<F> {
    /// `DCM2_h_node::supports_t_node()` (0xafd9e0) of the bond `h`: the g node of the bond is an alias parametric
    /// (`an_alias_parametric`, 0x591380), and `DCM2_d_node::help_point_available(h)` (0x407650) is `true`: the end of
    /// the dimension data of `h` (+32 for the first bond of the d node, else +40) has a help object (+24). The mask
    /// test 0xA703800 of the second function is part of the first one. O(1).
    pub(crate) fn supports_t_node(&self, h: Id<Bond>) -> bool {
        let g = self.bonds[h].g_node;
        if !self.an_alias_parametric(g) {
            return false;
        }
        let d = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        self.d_nodes[d].data.help_points[end]
    }

    /// `DCM2_g_node::same_number_class(a1)` (0x27dc10) of the g nodes `a` and `b`: slot 334 (`type_class(0x40000)`,
    /// the scalar class) of the two nodes. With two classes the result is `true` for the same class, else for the same
    /// node. O(1).
    pub(crate) fn same_number_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        match (self.node_class(a, GComp::SCALAR), self.node_class(b, GComp::SCALAR)) {
            (Some(x), Some(y)) => x == y,
            _ => a == b,
        }
    }

    /// `DCM2_g_node::type_class()` (0xb39120) of the t node `t`: its scalar class. O(1).
    ///
    /// # Panics
    ///
    /// For a t node with no class: the original reads a null pointer.
    pub(super) fn t_class(&self, t: Id<GNode>) -> Id<TypeClass> {
        self.own_type_class(t)
            .expect("DCM2_g_node::type_class (0xb39120) of a t node gives its scalar class")
    }

    /// `DCM2_t_node::t_identical(a1)` (0xb00820) of the t nodes `a` and `b`: [`Self::same_number_class`], and the
    /// class of `a` does not include a contradiction (the state 5). O(1).
    pub(crate) fn t_identical(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        self.same_number_class(a, b) && !self.type_classes.class(self.t_class(a)).includes_contradiction()
    }

    /// `DCM2_t_node::can_make_equal_t_value(a1)` (0xaff090) of the t nodes `a` and `b`: a class with a contradiction
    /// gives `false`, else slot 36 (`can_be_merged`) of the class of `a` with the class of `b`
    /// (`DCM2_scalar_type_class::can_be_merged`, 0xb33100). O(b) for b items of the classes.
    ///
    /// # Panics
    ///
    /// For the errors of [`Self::can_be_merged`].
    pub(crate) fn can_make_equal_t_value(&mut self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (x, y) = (self.t_class(a), self.t_class(b));
        if self.type_classes.class(x).includes_contradiction() || self.type_classes.class(y).includes_contradiction() {
            return false;
        }
        self.can_be_merged(x, y)
            .unwrap_or_else(|e| panic!("DCM2_t_node::can_make_equal_t_value (0xaff090): {e}"))
    }

    /// `DCM2_g_node::gather_offset_tree(stack, a2, a3)` (0x76aa90) of the g node `g`, pushed onto `out` (the top is
    /// the last item). O(n) in the tree and the copies.
    ///
    /// 1. The trees of the offsets of `g` (the list +192, from the head).
    /// 2. With `a3`, the trees of the copies of `g` (the list +200, from the head, each with `a3` true). The port keeps
    ///    the copies in the sequence of their adds, and the original puts each new copy at the head (`add_copy`,
    ///    0x31d820), thus the walk reads them in reverse.
    /// 3. `g`, if `a2` is set, or `g` is not an offset node (slot 12 of the node data, `offset_node`), or its status
    ///    (`DCM2_s_node::status`) is not 11.
    pub(super) fn gather_offset_tree_full(&self, g: Id<GNode>, a2: bool, a3: bool, out: &mut Vec<Id<GNode>>) {
        for &o in &self.g_nodes[g].offsets {
            self.gather_offset_tree_full(o, a2, a3, out);
        }
        if a3 {
            for &c in self.g_nodes[g].copies.iter().rev() {
                self.gather_offset_tree_full(c, a2, true, out);
            }
        }
        if a2 || self.g_nodes[g].offset_parent.is_none() || self.s_status(g) != STATUS_11 {
            out.push(g);
        }
    }

    /// `DCM2_t_node_occ_base::stack_bonds_from_offset_tree(g, stack, a3)` (0xb04fd0): for each node of
    /// `gather_offset_tree(g, false, a3)` from the top, its active bonds (the first +16 bonds of the list +168, from
    /// the head) go onto the stack. The result is in the sequence of the pushes. O(n + b) in the tree and its bonds.
    pub(super) fn stack_bonds_from_offset_tree(&self, g: Id<GNode>, a3: bool) -> Vec<Id<Bond>> {
        let mut tree = Vec::new();
        self.gather_offset_tree_full(g, false, a3, &mut tree);
        tree.iter().rev().flat_map(|&x| self.active_bonds(x)).collect()
    }

    /// `DCM2_type_class::constrained(a1, kind, a3, a4, true)` (0xb34370) of the class `this`: the bond of the first
    /// item of `this` from the head whose other end (+80 → +8 → +24) is `a1` and whose d node has the type `kind`.
    /// O(b) for b items.
    ///
    /// With `a3`, an item whose d node is not active for the rules ([`Self::active_for_rules`]) does not count. With
    /// `a4`, a d node that is a dimension (`DCM2_v_node::a_dimension`) counts only with the bit 0 of +232. Each d node
    /// of the callers in this module is a COINCIDENT or a TANGENT with `a4` false.
    ///
    /// # Panics
    ///
    /// For a COINCIDENT item to `a1` in a class that is not a point class (the kind 512):
    /// `DCM2_type_class::offset_constrained` (0xb34830) has no port. For `a4` true.
    pub(super) fn class_constrained(
        &self,
        this: Id<TypeClass>,
        a1: Id<TypeClass>,
        kind: i32,
        a3: bool,
        a4: bool,
    ) -> Option<Id<Bond>> {
        assert!(
            !a4,
            "DCM2_type_class::constrained (0xb34370) with a4 (a_dimension) comes with task {}",
            super::TASK
        );
        let class = self.type_classes.class(this);
        for &t in &class.items {
            if self.other_end_class(t) != Some(a1) {
                continue;
            }
            let item = &self.type_classes.items[t];
            let d = self.bonds[item.bond].d_node;
            if a3 && !self.active_for_rules(d) {
                continue;
            }
            let d_type = self.d_nodes[d].kind.0;
            if d_type == COINCIDENT && class.kind() != GComp::POSITION {
                super::t_node_stop(
                    "DCM2_type_class::offset_constrained of DCM2_type_class::constrained in a rule of the equal t values",
                    0xb3_4830,
                );
            }
            if d_type == kind {
                return Some(item.bond);
            }
        }
        None
    }

    /// `DCM2_geometry::parametrics_identical(a1, a2)` (0x784560) of the geometries of the g nodes `a` and `b`: the same
    /// geometry gives `true`. O(1).
    ///
    /// # Panics
    ///
    /// For two different geometries: the compare of the limits and of 20 points of the two curves has no port.
    pub(super) fn parametrics_identical(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        if a != b {
            super::t_node_stop(
                "DCM2_geometry::parametrics_identical of two geometries in a rule of the equal t values",
                0x78_4560,
            );
        }
        true
    }

    /// `DCM2_t_node_occ_base::stack_identical_parametrics(g, stack)` (0xb051e0): each node of `stack_all_identicals(g)`
    /// (0x5fc4c0) from the top whose geometry is `parametrics_identical(…, geometry of g, true)` goes onto the stack.
    /// The result is in the sequence of the pushes. O(n) in the identicals.
    pub(super) fn stack_identical_parametrics(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        self.stack_all_identicals(g)
            .into_iter()
            .rev()
            .filter(|&x| self.parametrics_identical(x, g))
            .collect()
    }

    /// Slot 381 of a t node (`DCM2_t_node::discon_side`, 0xb01310). O(1).
    ///
    /// - A node whose value comes from its own bond (slot 375): `DCM2_dim_end::pn_discon_side` (0x389400) of the dim
    ///   end of that bond (2 with the bit 0x10 of the flag word +36 clear, else 1 with the bit 0x20 clear and 0 with it
    ///   set). A node with no dim end gives 2.
    /// - A node with the bond B of a t d node (+600): `DCM2_t_d_node::discon_side(first)` (0xaf3270) of the d node of
    ///   B (slot 237, `t_d_node`), with `first` true if B is its first bond (+120). That is slot 11 of its dimension
    ///   data (`DCM2_dimension_data::pn_discon_side(first)`, 0x37fff0): `pn_discon_side` of the dim end +32 for
    ///   `first`, else +40, which is the same function of the dim end of B. An end with no dim end gives 2.
    /// - Each other node gives 2.
    ///
    /// # Panics
    ///
    /// For a dim end with a help vector: the port does not keep its flag word +36.
    pub(super) fn t_discon_side(&self, t: Id<GNode>) -> i32 {
        let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
        if !data.value_from_h() && data.t_d_bond.is_none() {
            return 2;
        }
        let Some((d, end)) = self.t_dim_end(t) else {
            return 2;
        };
        let data = &self.d_nodes[d].data;
        let mask = match (&data.parameters[end], &data.vectors[end]) {
            (Some(e), _) => e.mask,
            (None, Some(_)) => super::t_node_stop(
                "the flag word +36 of a help vector end in DCM2_t_node::discon_side",
                0xb0_1310,
            ),
            (None, None) => return 2,
        };
        if mask & 0x10 == 0 {
            2
        } else {
            i32::from(mask & 0x20 == 0)
        }
    }

    /// `DCM2_t_node::parameter()` (0xaff2e0) of the t node `t`: the value (slot 382, `DCM2_t_node::value`, 0xafde80:
    /// the value of the scalar freedom in the present apply state) and the side of the `DCM2_parameter`. O(1).
    ///
    /// A node whose value comes from its own bond (slot 375) takes the side of `DCM2_parameter(dim_end)` (0x794d90):
    /// `pn_discon_side` of the dim end ([`Self::t_discon_side`]). Each other node takes slot 381 (`discon_side`), the
    /// same function. The bytes +12 and +13 of the parameter (the discontinuity is known) only change the side at a
    /// discontinuity, which `ensure_side` reads again from the geometry ([`Self::ensured_side`]).
    ///
    /// An ic t node reads the dim end of its bond for the side, and its slot 382 (`DCM2_ic_t_node::value`, 0xafe130)
    /// gives the parameter of its condition ([`Self::t_value`]).
    pub(super) fn t_parameter(&self, t: Id<GNode>) -> (f64, i32) {
        (self.t_value(t), self.t_discon_side(t))
    }

    /// Slot 382 of the t node `t` (`value`): `DCM2_t_node::value` (0xafde80), the value of the scalar freedom in the
    /// present apply state, or for an ic t node `DCM2_ic_t_node::value` (0xafe130), the parameter of its condition.
    /// O(1), or O(m) in the conditions of a spline.
    pub(crate) fn t_value(&self, t: Id<GNode>) -> f64 {
        if let Some(value) = self.ic_t_value(t) {
            return value;
        }
        let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
        crate::model::scalar_freedom::value(data.start, &data.transforms, self.globals.apply_state)
    }

    /// Slot 381 of the t node `t` (`discon_side`): [`Self::t_discon_side`], or 2 for an ic t node
    /// (`DCM2_ic_t_node::discon_side`, 0xafdcf0). O(1).
    pub(super) fn t_discon_side_slot(&self, t: Id<GNode>) -> i32 {
        let interp = self.g_nodes[t]
            .t_node
            .as_deref()
            .is_some_and(|data| data.kind == super::TNodeKind::Interp);
        if interp { 2 } else { self.t_discon_side(t) }
    }

    /// `DCM2_parameter::ensure_side(g)` (0x7950a0) of the parameter `t` with the side `side` on the curve `g`: at a
    /// discontinuity (`is_discon`), the side 2 becomes 0. O(k) in the knots of a spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::is_discon`].
    fn ensured_side(&self, g: Id<GNode>, side: i32) -> i32 {
        let discon = self.is_discon(g, "DCM2_parameter::ensure_side (0x7950a0)").is_some();
        if discon && side == 2 { 0 } else { side }
    }

    /// `DCM2_t_node::value_equal_to(a1)` (0xb007c0) of the t nodes `a` and `a1`: `parameters_within_resolution`
    /// (0x77ce30, [`Self::parameters_within_resolution`]) of the curve of `a` (slot 377) with the parameters of `a`
    /// and of `a1` ([`Self::t_parameter`]). O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameters_within_resolution`].
    pub(crate) fn t_value_equal_to(&self, a: Id<GNode>, a1: Id<GNode>) -> bool {
        let g = self.t_parametric(a).expect("a t node has its curve");
        let (p2, p1) = (self.t_parameter(a1), self.t_parameter(a));
        self.parameters_within_resolution(g, p1, p2)
    }

    /// `DCM2_t_node::value_equal_to(DCM2_parameter(2, x))` (0xb00850) of the t node `t`: `parameters_within_resolution`
    /// of the curve of `t` with the parameter of `t` first and (x, the side 2) second. O(p²) in the degree of a
    /// spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameters_within_resolution`].
    pub(crate) fn t_value_equal_to_value(&self, t: Id<GNode>, x: f64) -> bool {
        let g = self.t_parametric(t).expect("a t node has its curve");
        self.parameters_within_resolution(g, self.t_parameter(t), (x, 2))
    }

    /// `DCM2_geometry::parameters_within_resolution(p1, p2)` (0x77ce30) of the curve `g` with the two parameters (the
    /// value and the side of a `DCM2_parameter`). O(p²) in the degree of a spline.
    ///
    /// 1. With the limits hi and lo of the curve (slot 66) and its parametric accuracy a (slot 187): a parameter
    ///    less than lo − a or more than hi + a gives `false`, p1 first.
    /// 2. The sides of `ensure_side`, then the points P1, P2 and the derivatives D1, D2 of slot 61 (`transformed`) at
    ///    the two parameters. If |P1 − P2| is more than the linear resolution L (the globals +88), the result is
    ///    `false`.
    /// 3. A derivative is long if L ≤ |D| and E / A ≤ |D| (E and A are the globals +104 and +96, each compare is
    ///    `comisd` with `ja` to "short"). With two short derivatives, the result is |D1 − D2| ≤ L (`setbe`). Else
    ///    each long derivative becomes its unit vector, and a short one stays as it is.
    /// 4. The two rays of each parameter: at a discontinuity (the side 2 and `is_discon`), the tangent rays of the
    ///    sides 1 and 0 ([`Self::tangent_ray`]). Else two copies of the ray (P, D). The result is `true` if a ray of
    ///    the first parameter is `DCM2_geo_2d::coincident` (0x5660c0) with a ray of the second, in the sequence (1a,
    ///    2a), (1a, 2b), (1b, 2a), (1b, 2b). For two rays, `coincident` is `DCM2_ray_2d::identical` (0x567460,
    ///    slot 0 `identical_geo`, refer to [`GeoView::identical`](crate::system::type_classes::equivalent::GeoView)).
    ///
    /// # Panics
    ///
    /// For the panics of the evaluators and of [`Self::is_discon`].
    pub(crate) fn parameters_within_resolution(&self, g: Id<GNode>, p1: (f64, i32), p2: (f64, i32)) -> bool {
        let globals = self.bond_globals();
        let curve = self.bond_geometry(g);
        let (limits, accuracy) = crate::construct::derivative_points::curve_limits(&curve, &globals);
        if limits.limited {
            let (low, high) = (limits.lo - accuracy, accuracy + limits.hi);
            if low > p1.0 || p1.0 > high || low > p2.0 || p2.0 > high {
                return false;
            }
        }
        let (s1, s2) = (self.ensured_side(g, p1.1), self.ensured_side(g, p2.1));
        let view = globals.view;
        let (q1, d1) = crate::construct::spline_root::parametric_point(&curve, &view, p1.0, s1);
        let (q2, d2) = crate::construct::spline_root::parametric_point(&curve, &view, p2.0, s2);
        if (q1 - q2).length() > globals.linear {
            return false;
        }
        let long = |d: Vec2| {
            let length = d.length();
            jbe(globals.linear, length) && jbe(globals.epsilon / globals.angular, length)
        };
        let (r1, r2) = if long(d1) {
            (d1.normalised(), if long(d2) { d2.normalised() } else { d2 })
        } else if long(d2) {
            (d1, d2.normalised())
        } else {
            return jbe((d1 - d2).length(), globals.linear);
        };
        let rays = |t: f64, side: i32, point: Vec2, direction: Vec2| {
            let discon = side == 2
                && self
                    .is_discon(g, "DCM2_geometry::parameters_within_resolution (0x77ce30)")
                    .is_some();
            if discon {
                [1, 0].map(|s| self.tangent_ray(&curve, t, s))
            } else {
                [ray_2d(point, direction), ray_2d(point, direction)]
            }
        };
        let first = rays(p1.0, s1, q1, r1);
        let second = rays(p2.0, s2, q2, r2);
        let coincident = |x: &GeoView, y: &GeoView| {
            x.identical(y, globals.linear, globals.angular)
                .expect("DCM2_ray_2d::identical (0x567460) compares two rays")
        };
        coincident(&first[0], &second[0])
            || coincident(&first[0], &second[1])
            || coincident(&first[1], &second[0])
            || coincident(&first[1], &second[1])
    }

    /// `DCM2_geometry::tangent_ray(DCM2_parameter(side, t))` (0x5c9180) of the curve `curve`: the `DCM2_ray_2d` with
    /// the point P and the unit vector of the derivative D of slot 61 (`transformed`) at t with the side `side`. O(p²)
    /// in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the panics of the evaluators.
    fn tangent_ray(&self, curve: &crate::construct::geometry::BondGeometry, t: f64, side: i32) -> GeoView {
        let view = self.bond_globals().view;
        let (point, derivative) = crate::construct::spline_root::parametric_point(curve, &view, t, side);
        ray_2d(point, derivative.normalised())
    }

    /// `DCM2_t_node::ray()` (0xaff420) of the t node `t`: the point P and the unit vector of the derivative of slot 61
    /// (`(&P, &P′, null, null, true, s, false)`) of the curve of `t` (slot 377) at slot 382 (`value`) with the side
    /// s of slot 381 (`discon_side`), and `D3U_vec2::normalised` (0xb5f7f0) of P′. O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For a t node with no curve, and for the panics of the evaluators.
    pub(crate) fn t_ray(&self, t: Id<GNode>) -> (Vec2, Vec2) {
        let curve = self.t_parametric(t).expect("a t node has its curve");
        let view = self.bond_globals().view;
        let side = self.t_discon_side_slot(t);
        let (point, derivative) =
            crate::construct::spline_root::parametric_point(&self.bond_geometry(curve), &view, self.t_value(t), side);
        (point, derivative.normalised())
    }

    /// `DCM2_g_node::find_t_node(d)` (0xafd0a0) of the g node `g`: the t node (+80) of the bond of the d node `d` on
    /// `g`. O(1).
    ///
    /// The bond is the first bond (+120) if its g node is `g`, else the pair bond (+64) if its g node is `g`. Else the
    /// identity class (+144) of `g` selects: the first bond if its g node has that class (more than 0), else the pair
    /// bond if its g node has it, else the first bond.
    #[must_use]
    pub(crate) fn find_t_node(&self, g: Id<GNode>, d: Id<crate::system::nodes::DNode>) -> Option<Id<GNode>> {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        let (a, b) = (self.bonds[first].g_node, self.bonds[pair].g_node);
        let same_class = |x: Id<GNode>| {
            let c = self.g_nodes[x].identity_class;
            c > 0 && c == self.g_nodes[g].identity_class
        };
        let h = if g == a {
            first
        } else if g == b || (!same_class(a) && same_class(b)) {
            pair
        } else {
            first
        };
        self.bonds[h].t_node
    }

    /// `DCM2_h_node::on_discontinuity()` (0x85ab90) of the bond `h` with t nodes. O(k) in the knots of a spline.
    ///
    /// A bond with a t node (+80) whose discontinuity side (slot 381, [`Self::t_discon_side_slot`]) is not 2 gives
    /// `false`. Each other bond gives `DCM2_geometry::is_discon` (0x774ae0, [`Self::is_discon`]) of the curve of the
    /// bond at the parameter of the bond.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::t_discon_side`] and of [`Self::is_discon`].
    pub(super) fn on_discontinuity(&self, h: Id<Bond>) -> bool {
        if let Some(t) = self.bonds[h].t_node
            && self.t_discon_side_slot(t) != 2
        {
            return false;
        }
        self.is_discon(self.bonds[h].g_node, "DCM2_h_node::on_discontinuity (0x85ab90)")
            .is_some()
    }

    /// `DCM2_t_node_occ_base::equal_t_chirality_ok(a1, a2)` (0xb07ce0) of the bonds `a1` and `a2` on curves. O(1).
    ///
    /// The function sets the g2 globals status 11 (`DCM2_apply_transforms(11, .., 1)`) for its run. The object at the
    /// system +3280 is null in the port, thus the branch of `parameters_within_resolution` does not occur. With T1
    /// and T2 the types of the d nodes of `a1` and `a2` (+236):
    ///
    /// - Two COINCIDENT d nodes: `DCM2_st_same_coincident` (0xa8bb90) of the bond data (slot 326,
    ///   `load_into_bond(b, h, null, false)`) of the other bonds (+64) of `a1` and `a2`. Their partners (+8 of the
    ///   bond data) are the curves of `a1` and `a2`. The port has the case of an ellipse partner and of two locked
    ///   partner ends ([`Self::st_same_coincident_of_ellipse_in`] in the status 11).
    /// - A COINCIDENT and a TANGENT: `DCM2_st_same_point_tangent(coincident, tangent, true)` (0xa8c130) of the bond
    ///   data of `a1` and `a2`.
    /// - Two TANGENT d nodes: `DCM2_st_same_tangent_on_one` (0xa86910) for two different classes of the other bonds,
    ///   else `DCM2_st_same_tangent` (0xa8af00) with `line_coi_to_po_dependee` (0xb08190) of the two bonds.
    /// - Each other pair of types gives `false`.
    ///
    /// Measured with `gdb` in the `feat` seeds 1668, 4844, and 4940 (153 calls): each call has two COINCIDENT d nodes
    /// with points at the other ends of one ellipse, and the result 1.
    ///
    /// # Panics
    ///
    /// For the cases of `DCM2_st_same_coincident` with no ellipse partner and no two locked partner ends, and for the
    /// cases of a TANGENT (`DCM2_st_same_point_tangent` with `a3` set, `DCM2_st_same_tangent_on_one`, and
    /// `DCM2_st_same_tangent`), which have no port here.
    pub(super) fn equal_t_chirality_ok(&self, a1: Id<Bond>, a2: Id<Bond>) -> bool {
        let kind = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind.0;
        let pair = |h: Id<Bond>| self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        match (kind(a1), kind(a2)) {
            (COINCIDENT, COINCIDENT) => self
                .st_same_coincident_of_ellipse_in(pair(a1), pair(a2), crate::model::view::ApplyState(11))
                .unwrap_or_else(|| {
                    super::t_node_stop(
                        "DCM2_st_same_coincident with no ellipse partner of \
                         DCM2_t_node_occ_base::equal_t_chirality_ok (0xb07ce0)",
                        0xa8_bb90,
                    )
                }),
            (COINCIDENT, TANGENT) | (TANGENT, COINCIDENT) => super::t_node_stop(
                "DCM2_st_same_point_tangent with a3 set of DCM2_t_node_occ_base::equal_t_chirality_ok (0xb07ce0)",
                0xa8_c130,
            ),
            (TANGENT, TANGENT) => super::t_node_stop(
                "DCM2_st_same_tangent_on_one and DCM2_st_same_tangent of \
                 DCM2_t_node_occ_base::equal_t_chirality_ok (0xb07ce0)",
                0xa8_af00,
            ),
            _ => false,
        }
    }

    /// `DCM2_t_node_occ_base::excluded_case(a1, a2)` (0xb053c0) of the bonds `a1` and `a2`.
    ///
    /// # Panics
    ///
    /// Always: `DCM2_t_node::invalid_discontinuity` and `DCM2_g_misc::zero_curvature_section` have no port here.
    pub(super) fn excluded_case(&self, _a1: Id<Bond>, _a2: Id<Bond>) -> bool {
        super::t_node_stop(
            "DCM2_t_node_occ_base::excluded_case (invalid_discontinuity and zero_curvature_section)",
            0xb0_53c0,
        )
    }

    /// `DCM2_t_node_occ_base::coi_po_in_same_chirality(a1, a2, a3)` (0xb08000): a bond of the class of `a2`
    /// (`DCM2_h_node::type_class`, 0x61ef70) to the class `a1`. O(b) for b items of the class.
    ///
    /// 1. If the g node of `a2` is an alias parametric and `a2` supports a t node ([`Self::supports_t_node`]): the walk
    ///    of the items of the class from the head. An item whose d node is not active for the rules does not count.
    ///    A COINCIDENT item to `a1` whose bond B supports a t node gives B if `equal_t_chirality_ok(a2, B)` is `true`.
    ///    Before that test, if `a2` and B have t nodes (+80) in the same number class and `a3` is `false`, the result
    ///    is `None`. The end of the walk gives `None`.
    /// 2. Else slot 32 of the class (`coincident(a1, false, null, &h)`, [`Self::coincident_bond`]): the bond of the
    ///    first COINCIDENT item to `a1`, or `None`.
    ///
    /// # Panics
    ///
    /// For a bond `a2` with no type class (the original reads a null pointer), and for the panics of
    /// [`Self::equal_t_chirality_ok`].
    pub(super) fn coi_po_in_same_chirality(&self, a1: Id<TypeClass>, a2: Id<Bond>, a3: bool) -> Option<Id<Bond>> {
        let tt = self.active_tt(self.partition_of(self.bonds[a2].g_node));
        let class = self
            .bond_type_class(a2, tt)
            .expect("coi_po_in_same_chirality (0xb08000) of a bond with a type class");
        let t6 = self.bonds[a2].t_node;
        if !(self.an_alias_parametric(self.bonds[a2].g_node) && self.supports_t_node(a2)) {
            return self.coincident_bond(class, a1, false);
        }
        for &t in &self.type_classes.class(class).items {
            let item = &self.type_classes.items[t];
            let d = self.bonds[item.bond].d_node;
            if !self.active_for_rules(d) {
                continue;
            }
            if self.d_nodes[d].kind.0 != COINCIDENT || self.other_end_class(t) != Some(a1) {
                continue;
            }
            let b = item.bond;
            if !self.supports_t_node(b) {
                continue;
            }
            if let (Some(t6), Some(t14)) = (t6, self.bonds[b].t_node)
                && self.same_number_class(t14, t6)
                && !a3
            {
                return None;
            }
            if self.equal_t_chirality_ok(a2, b) {
                return Some(b);
            }
        }
        None
    }

    /// The state of the class of the t node `t` is not 3 (fixed): `DCM2_type_class::fc_state` (0xb32920). O(1).
    pub(super) fn t_class_not_fixed(&self, t: Id<GNode>) -> bool {
        self.type_classes.class(self.t_class(t)).state != FcState::Fixed
    }

    /// The bond of the partner of the bond item `t` (+80 → +64). O(1).
    ///
    /// # Panics
    ///
    /// For an item with no partner: the original reads a null pointer.
    pub(super) fn item_partner_bond(&self, t: Id<crate::system::type_classes::TcItem>) -> Id<Bond> {
        let partner = self.type_classes.items[t]
            .partner
            .expect("a bond item of a rule of the equal t values has its partner");
        self.type_classes.items[partner].bond
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{Bond, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The result of [`two_t_nodes`]
    type TwoTNodes = (System<TestApp>, [Id<Bond>; 2], [Id<GNode>; 2], [Id<Bond>; 2]);

    /// The ellipse 1 with the points 2 and 3, their COINCIDENT constraints 11 and 12 on the ellipse (the help
    /// parameters 0.2 and 1.1), the t nodes of the backdoor, and the t nodes of the bonds of the two constraints on the
    /// ellipse. The result has the system, the two bonds on the ellipse, the two t nodes, and the bonds on the points.
    fn two_t_nodes() -> TwoTNodes {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        s.app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        s.app.shapes.insert(3, Shape::Point([1.4, 1.8]));
        for (d, value) in [(11, 0.2), (12, 1.1)] {
            s.app.dimensions.insert(d, (DType::Coincident, 0.0));
            s.app.help_parameters.borrow_mut().insert((d, 1), value);
        }
        let g = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let points = [2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a point"));
        s.globals.backdoor.create_t_nodes = true;
        let d = [(11, points[0]), (12, points[1])]
            .map(|(ad, point)| s.add_d(AppPtr::from_addr(ad), point, g).expect("a coincident"));
        let on_curve = d.map(|d| {
            let [h1, h2] = s.d_nodes[d].bonds;
            if s.bonds[h1].g_node == g { h1 } else { h2 }
        });
        let t = [0, 1].map(|i| {
            s.t_parameter_node(AppPtr::from_addr(21 + i), g, d[i])
                .expect("a t node")
        });
        let on_points = on_curve.map(|h| s.bonds[h].pair.expect("a pair"));
        (s, on_curve, t, on_points)
    }

    #[test]
    fn only_the_bond_on_the_curve_with_a_help_parameter_supports_a_t_node() {
        let (s, on_curve, _, on_points) = two_t_nodes();
        assert!(on_curve.iter().all(|&h| s.supports_t_node(h)));
        assert!(on_points.iter().all(|&h| !s.supports_t_node(h)));
    }

    #[test]
    fn the_discontinuity_side_comes_from_the_bits_0x10_and_0x20_of_the_dim_end() {
        let (mut s, on_curve, [t, _], _) = two_t_nodes();
        assert_eq!(s.t_discon_side(t), 2);
        assert!(!s.on_discontinuity(on_curve[0]), "an ellipse has no discontinuity");
        let d = s.bonds[on_curve[0]].d_node;
        let end = usize::from(s.d_nodes[d].bonds[0] != on_curve[0]);
        let mask = |s: &mut System<TestApp>, m: u32| {
            s.d_nodes[d].data.parameters[end]
                .as_mut()
                .expect("a help parameter")
                .mask = m;
        };
        mask(&mut s, 0x10);
        assert_eq!(s.t_discon_side(t), 1);
        assert!(!s.on_discontinuity(on_curve[0]), "the side 1 is not on a discontinuity");
        mask(&mut s, 0x30);
        assert_eq!(s.t_discon_side(t), 0);
    }

    #[test]
    fn two_t_values_at_different_points_of_the_ellipse_are_not_equal() {
        let (mut s, _, [t1, t2], _) = two_t_nodes();
        for (t, value) in [(t1, 0.2), (t2, 1.1)] {
            s.g_nodes[t].t_node.as_deref_mut().expect("a t node").start = value;
        }
        assert!(!s.t_value_equal_to(t1, t2));
        assert!(!s.t_value_equal_to(t2, t1));
        assert!(s.t_value_equal_to(t1, t1), "one point with one tangent ray");
    }

    /// The rays of `parameters_within_resolution` (0x77ce30) with the values that `gdb` read in the `feat` session of
    /// the seed 489 (a conic at the parameter 0 with the side 2, six calls, each `true`): P = (141.05, 26.31) and
    /// D = (1.923, 1.458) for the two parameters. A unit vector of D gives two identical rays. A turned ray or a ray
    /// moved off its line is not identical.
    #[test]
    fn two_rays_of_the_seed_489_are_identical() {
        use super::ray_2d;
        use d3u::geom::Vec2;
        let (linear, angular) = (1.0e-8, 1.0e-11);
        let p = Vec2::new(141.05, 26.31);
        let d = Vec2::new(1.922_999_999_999_945, 1.457_999_999_999_998_4).normalised();
        let ray = ray_2d(p, d);
        assert_eq!(ray.identical(&ray_2d(p, d), linear, angular), Ok(true));
        assert_eq!(ray.identical(&ray_2d(p + d * 3.0, -d), linear, angular), Ok(true));
        assert_eq!(
            ray.identical(&ray_2d(p, Vec2::new(d.x, -d.y)), linear, angular),
            Ok(false)
        );
        let off = Vec2::new(-d.y, d.x) * 1.0e-6;
        assert_eq!(ray.identical(&ray_2d(p + off, d), linear, angular), Ok(false));
    }

    /// The case that `gdb` measured in the `feat` seeds 1668, 4844, and 4940 (153 calls, each with the result 1): two
    /// COINCIDENT d nodes from points to one ellipse, with free help points. `DCM2_st_same_coincident` of the bond
    /// data of the points gives 1 for the ellipse partner.
    #[test]
    fn two_points_on_one_ellipse_have_the_same_chirality() {
        let (s, on_curve, _, _) = two_t_nodes();
        assert!(s.equal_t_chirality_ok(on_curve[0], on_curve[1]));
        assert!(s.equal_t_chirality_ok(on_curve[1], on_curve[0]));
    }

    #[test]
    fn the_implications_without_t_nodes_change_nothing() {
        let (mut s, on_curve, _, _) = two_t_nodes();
        s.globals.backdoor.create_t_nodes = false;
        let p = s.partition_of(s.bonds[on_curve[0]].g_node);
        assert!(!s.make_t_node_implications(p, 1));
        assert!(!s.imply_more_from_t_nodes(p));
    }
}
