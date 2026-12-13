//! The star of an EQUAL_RELATIVE_TRANSFORM (30) d node (task B.4, part v).
//!
//! Slot 89 of an EQUAL_RELATIVE_TRANSFORM d node (`prepare_for_resolve`, 0x94c230) makes a star: one
//! `DCM2_rigid_star_node` (0x238 bytes) with the vtable 0xe13f70 (`DCM2_equal_relative_transform_star`) and three
//! `DCM2_rigid_star_d_node` objects (0x138 bytes) with the vtable 0xe14b38 (`DCM2_ert_d_node`). The first bonds of the
//! three star d nodes are on g1 and g2 (the type 64, `EQUAL_RELATIVE_TRANSFORM_END`) and on the relative transform node
//! (the type 65, `EQUAL_RELATIVE_TRANSFORM_CEN`). The second bonds are on the star g node.
//!
//! # The measure with `gdb` in `p4_relative_transform`
//!
//! Each of the three calls of slot 89 (one for each d node, from slot 52) gives, in this sequence: `DCM2_g_g_root`
//! (0x613cd0) and the star loader (0x682c30) of d1, then of d2, then of d3. Thus slot 60 of each star d node writes a
//! root with the loader of [`System::load_ert_star_into_bond`].
//!
//! # The slots of `DCM2_ert_d_node` that differ from `DCM2_rigid_star_d_node` (relocations of `.data.rel.ro`)
//!
//! 130 `application_partner` (0x94bd40), 132 `allocate_foa_data` (0x53e710), 151 (0x94d480), 156 `effective_value`
//! (0x94b900), 216 `ert_d_node` (0x94d470), 289 and 295 `pin_hub` (0x94b920), 294 `pin_multiplier` (0x94be60), 298 and
//! 302 `original_dimension_data` (0x94bce0), and 332 `g_comp_satisfied` (0x94c0a0). Thus slot 51 is
//! `DCM2_rigid_star_d_node::initialise` (0x9ccbf0), slot 60 is the base `set_root_number` (0x4013c0), and slot 326 is
//! `DCM2_star_d_node::load_into_bond` (0x682c30).

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, GNode, Geometry};
use super::rigid_star::RigidStarData;
use super::star::{StarData, StarKind};
use super::{Partition, System};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};

/// The type of the two star d nodes on the two geometries: `EQUAL_RELATIVE_TRANSFORM_END` (64).
pub const ERT_END: ConstraintKind = ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END;
/// The type of the star d node on the relative transform node: `EQUAL_RELATIVE_TRANSFORM_CEN` (65).
pub const ERT_CEN: ConstraintKind = ConstraintKind::EQUAL_RELATIVE_TRANSFORM_CEN;
/// `DCM2_star_component` 3: the centre and the angle are active.
const BOTH_COMPONENTS: i32 = 3;
/// The status `REDUNDANT` that slot 29 writes into the EQUAL_RELATIVE_TRANSFORM d node (0x94c230).
const REDUNDANT: i32 = 15;
/// The internal status with which the case 30 of `satisfied` (0x40f150) gives `true` (LABEL_20).
const STATUS_14: i32 = 14;
/// The geometry types of `DCM2_geometry::directed` (0x5c12c0): the bit of the type in 0x23D007A.
const DIRECTED_TYPES: u32 = 0x23D_007A;

impl<F: Application> System<F> {
    /// The case 65 of `DCM2_d_node::satisfied(1, 0, 0)` (slot 107, 0x40f150, decompiled lines 1829 to 1861): the star
    /// d node `d` on the relative transform node T of an equal relative transform star. O(1).
    ///
    /// A slot 122 (`is_a_minimum`) that gives `true` gives `true` first. A is the geometry of `star_orig_gact` (slot
    /// 282, the end of the first star d node), B the geometry of `star_orig_goth` (slot 283), and C the geometry of T.
    /// The root r is root 1 of the dimension data of the EQUAL_RELATIVE_TRANSFORM d node (slot 302,
    /// `ert_dimension_data`, 0x94bce0).
    ///
    /// 1. With the centre component (slot 304), slot 182 of C ([`Self::relative_transform_centre_satisfied`]) must be
    ///    `true`, else the result is `false`.
    /// 2. With no angle component (slot 303), the result is `true`. Else it is slot 183 of C with r
    ///    ([`Self::relative_transform_angle_satisfied`]).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of an equal relative transform star.
    #[must_use]
    pub fn ert_centre_satisfied(&self, d: Id<DNode>) -> bool {
        if self.is_a_minimum(d) {
            return true;
        }
        let star = self
            .ert_star_of_d(d)
            .expect("the case 65 of satisfied (0x40f150) needs an equal relative transform star");
        let origin = self
            .ert_star_origin(d)
            .expect("an equal relative transform star has its origin");
        let (a, b) = (self.gact_node(star), self.goth_node(star));
        let t = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let root = self.d_nodes[origin].data.root(1);
        let centre = self.active_centre_component(d);
        if centre && !self.relative_transform_centre_satisfied(t, a, b) {
            let _ = self.active_angle_component(d) && self.relative_transform_angle_satisfied(t, a, b, root);
            return false;
        }
        !self.active_angle_component(d) || self.relative_transform_angle_satisfied(t, a, b, root)
    }

    /// `DCM2_geometry::relative_transform(true)` (0x94a3d0, the constant propagation of 0x94a6a0) of the relative
    /// transform node `t`. O(1).
    ///
    /// R is the initial relative transform (+392, slot 185 `initial_relative_transform`, 0x94a1c0). In an
    /// apply-transforms state that is not 0, the transform of the geometry of `t` (`DCM2_geometry::transform`) goes
    /// onto R (`DCM2_transform_2d::apply(R, A, E, false)`, A and E the manager globals +96 and +104). Then
    /// `normalise_rotation` (0xb1a960) divides c and s by √(c·c + s·s).
    pub(super) fn relative_transform_of(&self, t: Id<GNode>) -> crate::model::transform::Transform2d {
        let mut r = self
            .geometry(t)
            .relative_transform
            .expect("the geometry of a relative transform node has its transform")
            .transform;
        let view = self.bond_globals().view;
        if view.state.0 != 0 {
            let own = self.geometry(t).slots.read(view.state, view.angular, view.epsilon);
            own.compose_onto(&mut r, view.angular, view.epsilon, false);
        }
        let n = d3u::maths::sqrt((r.c * r.c) + (r.s * r.s));
        r.c /= n;
        r.s /= n;
        r
    }

    /// The copy of the geometry of `a` with the relative transform of `t`: `DCM2_copy_geometry(a)`,
    /// `copy_transforms_from` (the transforms of `a`), and `DCM2_copy_geometry::apply_transform(R, false)` (0x5da760).
    pub(super) fn relative_transform_copy(
        &self,
        t: Id<GNode>,
        a: Id<GNode>,
    ) -> crate::construct::geometry::BondGeometry<'_> {
        let view = self.bond_globals().view;
        let r = self.relative_transform_of(t);
        let mut copy = crate::construct::geometry::BondGeometry {
            copy: true,
            ..self.bond_geometry(a)
        };
        copy.apply_transform(&r, &view);
        copy
    }

    /// `DCM2_relative_transform::relative_transform_centre_satisfied(A, B)` (slot 182, 0x94b730) of the relative
    /// transform node `t`. O(1).
    ///
    /// The copy of A with the relative transform R (`relative_transform_copy`). For a line A, m = |(p − q) × u|
    /// with p the base point of the copy (`line_base_point(true)`), q the base point of B (slot 51 with `true`), and u
    /// the direction of B (slot 52 with `(true, true)`). Else m = |p − q| with the values (slot 169 with `true`) of the
    /// copy and of B. The result is L > m, with L the linear resolution (manager globals +88).
    #[must_use]
    pub fn relative_transform_centre_satisfied(&self, t: Id<GNode>, a: Id<GNode>, b: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let copy = self.relative_transform_copy(t, a);
        let other = self.bond_geometry(b);
        let m = if self.geometry(a).kind == GeometryKind::LINE {
            let p = copy.line_base_point(&view);
            let q = other.line_base_point(&view);
            let u = other.line_direction(&view, true, true);
            (p - q).cross(u).abs()
        } else {
            (copy.value(&view) - other.value(&view)).length()
        };
        self.globals.resolutions.linear > m
    }

    /// `DCM2_relative_transform::relative_transform_angle_satisfied(A, B, root)` (slot 183, 0x94b5b0) of the relative
    /// transform node `t`. O(1).
    ///
    /// The result is `true` for an A whose alias (slot 3) is 0. Else u is the direction of the copy of A with the
    /// relative transform R (`DCM2_copy_geometry::direction(true, true)`), and v the direction of B (slot 172 with
    /// `(true, true)`), with the opposite sign for the root 2. The result is A > |u × v| if u · v > 0, else `false`,
    /// with A the angular resolution (manager globals +96).
    #[must_use]
    pub fn relative_transform_angle_satisfied(&self, t: Id<GNode>, a: Id<GNode>, b: Id<GNode>, root: i32) -> bool {
        if self.bond_geometry(a).alias().0 == 0 {
            return true;
        }
        let view = self.bond_globals().view;
        let copy = self.relative_transform_copy(t, a);
        let u = copy.direction(&view);
        let mut v = self.bond_geometry(b).direction(&view);
        if root == 2 {
            v = -v;
        }
        let cross = u.cross(v);
        u.dot(v) > 0.0 && self.globals.resolutions.angular > cross.abs()
    }

    /// The case 30 of `DCM2_d_node::satisfied(option, a2, a3)` (slot 107, 0x40f150, decompiled lines 1441 thru 1465 and
    /// LABEL_96) of the EQUAL_RELATIVE_TRANSFORM d node `d`. O(1).
    ///
    /// A is the geometry of the g node of the first bond (+120), B the geometry of the g node of its pair (+64), and C
    /// the geometry of the relative transform node (slot 295, +312). Slot 95 (`solved_value`) has no effect. The root
    /// r is root 1 of the dimension data (slot 302, `ert_dimension_data`, is the base function, thus slot 40). The
    /// result is slot 181 of C (`relative_transform_satisfied(A, B, r, true)`,
    /// [`Self::relative_transform_satisfied`]), but the internal status 14 of `d` gives `true` (LABEL_20).
    ///
    /// # Panics
    ///
    /// If `d` is not an EQUAL_RELATIVE_TRANSFORM d node, and for the panics of [`Self::relative_transform_satisfied`].
    #[must_use]
    pub fn equal_relative_transform_satisfied(&self, d: Id<DNode>) -> bool {
        let t = self
            .equal_relative_transform_d(d)
            .unwrap_or_else(|| panic!("the case 30 of satisfied (0x40f150) of the d node {d:?}, which is not type 30"))
            .node;
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let (a, b) = (self.bonds[first].g_node, self.bonds[pair].g_node);
        let root = self.d_nodes[d].data.root(1);
        let satisfied = self.relative_transform_satisfied(t, a, b, root, true);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.d_nodes[d].s_status[k] == STATUS_14 || satisfied
    }

    /// `DCM2_relative_transform::relative_transform_satisfied(A, B, root, a4)` (slot 181, 0x94ad00) of the relative
    /// transform node `t`. O(1).
    ///
    /// R is the relative transform of `t` (`relative_transform_of`: the initial transform, the transform of the
    /// geometry in a state that is not 0, and `normalise_rotation`). Slot 123 (`a_copy_parametric`) of A and of B is
    /// the base function, which gives `false`. Then the type of A selects the component c of
    /// `rt_satisfied_using_copy(A, B, R, c)` (0x94abb0, the private function `rt_satisfied_using_copy` of this
    /// module):
    ///
    /// - A point, a line, or an offset curve (the types 0, 1, and 18 thru 21): `DCM2_g_component(type)`.
    /// - A circle (the types 2 and 12): 514 with `a4`, else 512.
    /// - An ellipse (3): 519 with `a4`, else 513.
    /// - The other types that are not curves give `false`.
    ///
    /// The root goes only into the path of the parametric curves (LABEL_8).
    ///
    /// # Panics
    ///
    /// For a parametric curve, a spline, or a conic A (the types 4, 5, and 6, task B.3), and for the panics of
    /// `rt_satisfied_using_copy`: a component that is not 512 or the full component of the two types (task B.4), and
    /// the panics of `identical`.
    #[must_use]
    pub fn relative_transform_satisfied(&self, t: Id<GNode>, a: Id<GNode>, b: Id<GNode>, root: i32, a4: bool) -> bool {
        let r = self.relative_transform_of(t);
        let kind = self.geometry(a).kind;
        let component = match kind.0 {
            0 | 1 | 18..=21 => super::type_classes::GComp::of_kind(kind).0,
            2 | 12 => {
                if a4 {
                    514
                } else {
                    512
                }
            }
            3 => {
                if a4 {
                    519
                } else {
                    513
                }
            }
            4..=6 => panic!(
                "relative_transform_satisfied (0x94ad00) of the geometry type {} with the root {root} comes with task \
                 B.3",
                kind.0
            ),
            _ => return false,
        };
        self.rt_satisfied_using_copy(a, b, &r, component)
    }

    /// `rt_satisfied_using_copy(A, B, R, c)` (0x94abb0): a copy of A gets R (`DCM2_copy_geometry::apply_transform(R,
    /// false)`), and `DCM2_geometry::equivalent(copy, c, B, c)` (0x5cab40) compares it with B. For a directed copy
    /// (`DCM2_geometry::directed`, 0x5c12c0: the bit of the type in 0x23D007A), the result is also
    /// `DCM2_geometry::aligned(copy, B)` (0x5c12e0): u · v > 0, with u the direction of the copy and v the direction
    /// of B (slot 172 with `(true, true)`). The g2 state 0 becomes the state 11 (`DCM2_apply_transforms`) for the copy
    /// and the compare. O(1).
    ///
    /// `equivalent(copy, c, B, c)` with L and A the linear and the angular resolutions (manager globals +88 and +96):
    ///
    /// - The component 512: L > |p − q|, with p and q the values (slot 169 with `true`) of the copy and of B.
    /// - The full component of the two types (`DCM2_g_component(type)`): `DCM2_geometry::identical(copy, B, L, A,
    ///   false)`.
    ///
    /// # Panics
    ///
    /// For a different component (`DCM2_geometry::equivalent(c, B)`, 0x5c46d0, and `DCM2_geometries_equivalent`): task
    /// B.4. Also for the panics of `identical`.
    fn rt_satisfied_using_copy(
        &self,
        a: Id<GNode>,
        b: Id<GNode>,
        r: &crate::model::transform::Transform2d,
        component: u32,
    ) -> bool {
        let mut view = self.bond_globals().view;
        if view.state.0 == 0 {
            view.state = crate::model::view::ApplyState(11);
        }
        let mut copy = crate::construct::geometry::BondGeometry {
            copy: true,
            ..self.bond_geometry(a)
        };
        copy.apply_transform(r, &view);
        let other = self.bond_geometry(b);
        let res = self.globals.resolutions;
        let full = |kind: GeometryKind| super::type_classes::GComp::of_kind(kind).0 == component;
        let equivalent = if component == 512 {
            res.linear > (copy.value(&view) - other.value(&view)).length()
        } else {
            assert!(
                full(copy.kind) && full(other.kind),
                "DCM2_geometry::equivalent (0x5c46d0) of the component {component} and the geometry types {} and {} \
                 in rt_satisfied_using_copy (0x94abb0) comes with task B.4",
                copy.kind.0,
                other.kind.0
            );
            crate::construct::identical::identical(&copy, &other, res.linear, res.angular, false, &view)
        };
        let directed = u32::try_from(copy.kind.0).is_ok_and(|k| k <= 25 && (DIRECTED_TYPES >> k) & 1 != 0);
        if !(equivalent && directed) {
            return equivalent;
        }
        copy.direction(&view).dot(other.direction(&view)) > 0.0
    }

    /// Return the star g node of a star d node of an equal relative transform star (slot 153 of the star,
    /// `equal_relative_transform_star`, 0x94b8f0), or `None` for another d node. O(1).
    #[must_use]
    pub fn ert_star_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        let star = self.star_of_d(d)?;
        let kind = self.g_nodes[star].star.as_ref()?.kind;
        (kind == StarKind::EqualRelativeTransform).then_some(star)
    }

    /// The EQUAL_RELATIVE_TRANSFORM d node of a star d node of an equal relative transform star: slot 368 of the star
    /// (`originating`, 0x94d450), which is +560. `None` for another d node. O(1).
    #[must_use]
    pub fn ert_star_origin(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        let star = self.ert_star_of_d(d)?;
        self.g_nodes[star].star.as_ref().map(|data| data.origin)
    }

    /// Slot 89 of an EQUAL_RELATIVE_TRANSFORM d node: `DCM2_equal_relative_transform::prepare_for_resolve(a1, null,
    /// null)` (0x94c230). O(1).
    ///
    /// 1. The star: refer to `make_ert_star`. Slot 296 of this is `equal_relative_transform_star` (0x94b8e0), thus the
    ///    original calls `DCM2_g_node::initialise` (0x5fa9b0) of the star directly.
    /// 2. The three star d nodes `DCM2_rigid_star_d_node(type, g, star, system_dimension_list)` with the vtable
    ///    0xe14b38: the type 64 on g1 (the g node of the first bond), the type 64 on g2 (the g node of its pair), and
    ///    the type 65 on the relative transform node (slot 295, +312).
    /// 3. `set_star(d1, d2, d3)` (0x9ccec0), slot 39 (`just_constructed`) of d1, d2, and d3, then slot 51
    ///    (`DCM2_rigid_star_d_node::initialise(false, a1, false)`, 0x9ccbf0) of d1, d2, and d3: refer to
    ///    [`Self::initialise_ert_d_node`].
    /// 4. `collect_constraint_loops(0)` (0x316130). If it is true, the original makes a `DCM2_constraint_loop` with
    ///    this and adds d3 (`add` of a rigid star d node gives the third star d node). The port keeps the members in
    ///    [`super::plan::PlanState::symmetry_star_loops`], as for a PATTERNED d node.
    /// 5. The rows (+248) of d1, d2, and d3 become `DCM2_gm_rigid_body_freedoms` of the type of g1, or of g2 if that
    ///    is 0.
    /// 6. `DCM2_d_node::make_passive` (0x4077b0) of this, then slot 29 `set_status(REDUNDANT, 0)`.
    /// 7. A circle g1 (the types 2 and 12) gets an internal EQUAL_RADIUS (12) to g2 in +328, and an ellipse (3) gets
    ///    EQUAL_MAJOR_RADIUS and EQUAL_MINOR_RADIUS in +328 and +336, each with `make_constraint(.., 3, false)`. Then
    ///    `collect_constraint_loops(2)` adds them to the loop.
    /// 8. If the loop exists, `loop_complete` (0x316910).
    ///
    /// Different from the PATTERNED d node (0x7bda80), the function does not change the dimension flags and does not
    /// call `set_alignment`.
    ///
    /// # Panics
    ///
    /// If `d` is not an EQUAL_RELATIVE_TRANSFORM d node, and for a circle or an ellipse g1 (step 7, task B.4).
    pub fn prepare_equal_relative_transform_for_resolve(&mut self, d: Id<DNode>, a1: bool) {
        let star = self.make_ert_star(d);
        let ds = self.star_d_nodes(star);
        for x in ds {
            self.just_constructed(x);
        }
        for x in ds {
            self.initialise_ert_d_node(x, a1);
        }
        let p = self.partition_of_d(d);
        let looped = self.collect_constraint_loops(p, 0);
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let mut rows = super::balance::rigid_body_freedoms(self.geometry(g1).kind.0);
        if rows == 0 {
            rows = super::balance::rigid_body_freedoms(self.geometry(g2).kind.0);
        }
        for x in ds {
            self.d_nodes[x].rows = rows;
        }
        self.make_passive(d);
        self.set_d_status(d, REDUNDANT);
        assert!(
            !matches!(self.geometry(g1).kind.0, 2 | 3 | 12),
            "the equal radius constraints of equal_relative_transform::prepare_for_resolve (0x94c230) come with task B.4"
        );
        if looped {
            self.partitions[p].plan.symmetry_star_loops.push(vec![d, ds[2]]);
        }
    }

    /// The star of [`Self::prepare_equal_relative_transform_for_resolve`] and its three star d nodes. The result is the
    /// star g node. O(1).
    ///
    /// The constructor of `DCM2_rigid_star_node(unknown, global data, globals, 3)` (0x931860) calls the star
    /// constructor (0x9cce20) with the type 15 (`STAR_NODE`), which puts the node at the head of the unknown list. Then
    /// +552 = 3 (the component), +136 (the freedoms) = 0, and +144 (the identity class) = −1. Then +560 = this, the
    /// vtable 0xe13f70, and +320 of this = the star.
    fn make_ert_star(&mut self, d: Id<DNode>) -> Id<GNode> {
        let node = self
            .equal_relative_transform_d(d)
            .unwrap_or_else(|| panic!("prepare_for_resolve (0x94c230) of the d node {d:?}, which is not type 30"))
            .node;
        let p = self.partition_of_d(d);
        let mut geometry = Geometry::new(GeometryKind::STAR_NODE, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let star = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, star, Some(unknown), None);
        let g = &mut self.g_nodes[star];
        g.freedoms = 0;
        g.identity_class = -1;
        g.star = Some(Box::new(StarData {
            kind: StarKind::EqualRelativeTransform,
            d_nodes: [None; 3],
            origin: d,
            aligned: true,
        }));
        g.rigid_star = Some(RigidStarData {
            component: BOTH_COMPONENTS,
        });
        if let Some(data) = self.equal_relative_transforms.get_mut(&d) {
            data.star = Some(star);
        }
        self.initialise_g_node(p, star);
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let list = self.partitions[p].system_dimensions;
        let d1 = self.new_star_d_node(list, ERT_END, g1, star);
        let d2 = self.new_star_d_node(list, ERT_END, g2, star);
        let d3 = self.new_star_d_node(list, ERT_CEN, node, star);
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = [Some(d1), Some(d2), Some(d3)];
        star
    }

    /// `DCM2_rigid_star_d_node::initialise(false, a2, false)` (slot 51, 0x9ccbf0) of a star d node of an equal
    /// relative transform star. O(1).
    ///
    /// 1. `DCM2_star_d_node::initialise` (0x9cca40): refer to [`Self::initialise_star_d_node`]. Its activate calls
    ///    slot 60, the base `set_root_number` (0x4013c0) with its star branch: refer to
    ///    [`Self::set_ert_star_root_number`].
    /// 2. If the third node of the star (slot 281) is the g node of the first bond, the rows (+248) become slot 64
    ///    (`n_constraints`) of d1.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of an equal relative transform star.
    pub fn initialise_ert_d_node(&mut self, d: Id<DNode>, a2: bool) {
        self.initialise_star_d_node(d, a2);
        let star = self
            .ert_star_of_d(d)
            .expect("an ert d node has its equal relative transform star at its second bond");
        let [d1, _, d3] = self.star_d_nodes(star);
        let third = self.bonds[self.d_nodes[d3].bonds[0]].g_node;
        if third == self.bonds[self.d_nodes[d].bonds[0]].g_node {
            self.d_nodes[d].rows = self.d_nodes[d1].rows;
        }
    }

    /// The base `DCM2_d_node::set_root_number(0)` (slot 60, 0x4013c0) of a star d node of an equal relative transform
    /// star: refer to [`Self::set_star_branch_root_number`]. The types 64 and 65 are not in the skip mask of the
    /// function, and they are in the mask of `DCM2_g_g_root`, thus `DCM2_rigid_set_g_root` uses the star loader
    /// (0x682c30). The root function writes the data of the EQUAL_RELATIVE_TRANSFORM d node. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of an equal relative transform star.
    pub fn set_ert_star_root_number(&mut self, d: Id<DNode>) {
        let star = self
            .ert_star_of_d(d)
            .expect("the star branch of set_root_number (0x4013c0) needs an equal relative transform star");
        self.set_star_branch_root_number(d, star, 0);
    }

    /// `DCM2_star_d_node::load_into_bond(b, h, null, with_value)` (slot 326, 0x682c30) of a star d node of an equal
    /// relative transform star. The result is the bond data and `true`. O(1).
    ///
    /// The data of the bond is a copy of the data of the EQUAL_RELATIVE_TRANSFORM d node: slot 298
    /// (`DCM2_ert_d_node::original_dimension_data`, 0x94bce0) takes the star of the second bond, slot 369 of the star
    /// (`ext`), then the d node +560 and its slot 40. With T the third node (the relative transform node), A the first
    /// end (`gact_node`), and O the second end (`goth_node`):
    ///
    /// - The star d node of T: `DCM2_bond_data(T, A, O, data)`. The order (+40) is `true`.
    /// - The star d node of an end E: `DCM2_bond_data(E, partner(E), T, data)`, with slot 277 (`star_partner`) for
    ///   the partner. The order is `true` if E is A.
    ///
    /// Then the rows go to +124, slot 304 (`active_centre_component`) to +121, slot 303 (`active_angle_component`) to
    /// +122, 0 to +241, the type of the star d node to +92, and 0.0 to +64. Slot 132 of the star is the base
    /// `DCM2_g_node::symmetry_star`, thus +242 does not change. With `with_value`, slot 156
    /// (`DCM2_ert_d_node::effective_value`, 0x94b900) gives the type (+236), the value 0.0, and `true`. Thus the bond
    /// is the same as without `with_value`.
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a star d node of an equal relative transform star.
    #[must_use]
    pub fn load_ert_star_into_bond(&self, h: Id<Bond>, with_value: bool) -> (BondData<'_>, bool) {
        let _ = with_value;
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let star = self
            .ert_star_of_d(d)
            .expect("the star loader (0x682c30) of an ert d node needs an equal relative transform star");
        let origin = self
            .ert_star_origin(d)
            .expect("an equal relative transform star has its origin");
        let (first, second, third) = (self.gact_node(star), self.goth_node(star), self.star_third_node(star));
        let mine = self.bonds[node.bonds[0]].g_node;
        let data = self.d_nodes[origin].data;
        let globals = self.bond_globals();
        let geometry = |g: Id<GNode>| Some(self.bond_geometry(g));
        let mut b = if third == mine {
            BondData::new(
                geometry(third),
                geometry(first),
                Some(data),
                true,
                0.0,
                geometry(second),
                globals,
            )
        } else {
            let partner = self
                .star_partner_of(star, mine)
                .expect("an end of an equal relative transform star has a partner (slot 277)");
            let mut b = BondData::new(
                geometry(mine),
                geometry(partner),
                Some(data),
                true,
                0.0,
                geometry(third),
                globals,
            );
            b.order = first == mine;
            b
        };
        let rigid = self.g_nodes[star]
            .rigid_star
            .expect("an equal relative transform star is a rigid star");
        b.n_constraints = node.rows;
        b.distance_part = rigid.active_centre();
        b.angle_part = rigid.active_angle();
        b.offset_offset = false;
        b.kind = node.kind;
        b.value = 0.0;
        (b, true)
    }

    /// `true` if the original has the constraint loop of an equal relative transform star in the loop list of `p`
    /// (+256): an EQUAL_RELATIVE_TRANSFORM d node of the dimension list has its star, and `collect_constraint_loops(0)`
    /// is true (step 4 of [`Self::prepare_equal_relative_transform_for_resolve`]). O(d) in the d nodes.
    #[must_use]
    pub fn ert_star_loop(&self, p: Id<Partition>) -> bool {
        let list = self.partitions[p].dimensions;
        let star = nodes_of(&self.d_nodes, &self.d_lists, list).into_iter().any(|d| {
            self.equal_relative_transform_d(d)
                .is_some_and(|data| data.star.is_some())
        });
        star && self.collect_constraint_loops(p, 0)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{ERT_CEN, ERT_END};
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 and 2, the relative transform 10, and the EQUAL_RELATIVE_TRANSFORM d node 20. The
    /// result is the system, the two points, the relative transform node, and the d node.
    fn system() -> (
        System<TestApp>,
        [Id<GNode>; 2],
        Id<GNode>,
        Id<crate::system::nodes::DNode>,
    ) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([1.0, 2.0]));
        s.app
            .relative_transforms
            .insert(10, [[1.0, 0.0, 0.5], [0.0, 1.0, 1.5], [0.0, 0.0, 1.0]]);
        s.app.dimensions.insert(20, (DType::EqualRelativeTransform, 0.0));
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g1, g2, node).expect("a d node");
        (s, [g1, g2], node, d)
    }

    #[test]
    fn the_activate_makes_the_star_on_the_two_points_and_the_relative_transform_node() {
        let (mut s, [g1, g2], node, d) = system();
        s.activate(d);
        let star = s
            .equal_relative_transform_d(d)
            .and_then(|data| data.star)
            .expect("the star");
        s.activate(d);
        assert_eq!(
            s.equal_relative_transform_d(d).and_then(|data| data.star),
            Some(star),
            "a second activate keeps the star"
        );
        let ds = s.star_d_nodes(star);
        assert_eq!(ds.map(|x| s.bonds[s.d_nodes[x].bonds[0]].g_node), [g1, g2, node]);
        assert_eq!(ds.map(|x| s.d_nodes[x].kind), [ERT_END, ERT_END, ERT_CEN]);
        assert!(ds.iter().all(|&x| s.ert_star_of_d(x) == Some(star)));
        assert!(ds.iter().all(|&x| s.ert_star_origin(x) == Some(d)));
        assert_eq!(
            ds.map(|x| s.d_nodes[x].rows),
            [2, 2, 2],
            "the rigid freedoms of a point"
        );
        assert_eq!(s.d_nodes[d].status, 0, "the public status does not change");
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        assert_eq!(s.ert_star_of_d(d), None);
    }

    /// Slot 21 of the star (0x94b950) writes null into the star of the EQUAL_RELATIVE_TRANSFORM d node.
    #[test]
    fn the_erase_of_the_star_removes_it_from_its_d_node() {
        let (mut s, _, _, d) = system();
        s.activate(d);
        let star = s
            .equal_relative_transform_d(d)
            .and_then(|data| data.star)
            .expect("the star");
        let list = s.partitions[s.partition_of_d(d)].system_dimensions;
        s.erase_d_list(list);
        s.erase_star_g_node(star);
        assert_eq!(s.equal_relative_transform_d(d).and_then(|data| data.star), None);
        assert!(s.g_nodes.get(star).is_none());
    }

    /// The clean-up before a second solve erases the star (slot 37 of the d node, 0x94bb70, and slot 21 of the star,
    /// 0x94b950) and its star d nodes. The relative transform node loses its transient count, and the next activate
    /// makes a new star.
    #[test]
    fn the_clean_up_of_a_d_node_erases_its_star() {
        let (mut s, _, node, d) = system();
        s.activate(d);
        let star = s
            .equal_relative_transform_d(d)
            .and_then(|data| data.star)
            .expect("a star");
        if let Some(data) = s.g_nodes[node].relative_transform.as_deref_mut() {
            data.transient_count = 2;
        }
        let p = s.partition_of_d(d);
        s.clean_up_nodes(p);
        assert_eq!(s.equal_relative_transform_d(d).and_then(|data| data.star), None);
        assert!(!s.g_nodes.contains(star), "the star g node is erased");
        assert_eq!(
            s.g_nodes[node].relative_transform.as_deref().map(|r| r.transient_count),
            Some(0)
        );
        s.activate(d);
        assert!(s.equal_relative_transform_d(d).and_then(|data| data.star).is_some());
    }

    #[test]
    fn the_loop_needs_a_star_and_the_permission_of_collect_constraint_loops() {
        let (mut s, _, _, d) = system();
        let main = s.main;
        assert!(!s.ert_star_loop(main), "no star before the activate");
        s.activate(d);
        let looped = s.collect_constraint_loops(main, 0);
        assert_eq!(s.ert_star_loop(main), looped);
        // The loop holds the EQUAL_RELATIVE_TRANSFORM d node and the third star d node (the type 65).
        let star = s
            .equal_relative_transform_d(d)
            .and_then(|data| data.star)
            .expect("the activate makes the star");
        let d3 = s.star_d_nodes(star)[2];
        let loops = &s.partitions[main].plan.symmetry_star_loops;
        assert_eq!(loops.contains(&vec![d, d3]), looped);
    }

    #[test]
    fn the_loader_of_an_end_has_the_partner_and_the_third_node_and_the_type_of_the_star_d_node() {
        let (mut s, [g1, g2], node, d) = system();
        s.activate(d);
        let star = s
            .equal_relative_transform_d(d)
            .and_then(|data| data.star)
            .expect("the star");
        let [d1, d2, d3] = s.star_d_nodes(star);
        let (b1, ok) = s.load_ert_star_into_bond(s.d_nodes[d1].bonds[0], true);
        assert!(ok);
        let (b2, _) = s.load_ert_star_into_bond(s.d_nodes[d2].bonds[0], false);
        let (b3, _) = s.load_ert_star_into_bond(s.d_nodes[d3].bonds[0], false);
        assert_eq!((b1.kind, b2.kind, b3.kind), (ERT_END, ERT_END, ERT_CEN));
        assert!(b1.order && !b2.order && b3.order);
        assert_eq!((b1.n_constraints, b1.value), (2, 0.0));
        assert!(b1.distance_part && b1.angle_part);
        let _ = (g1, g2, node);
    }
}
