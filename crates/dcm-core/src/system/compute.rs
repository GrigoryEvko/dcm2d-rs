//! The compute walk of a partition and the compute of a node for points and lines (task S.2, notes sections 49 to
//! 56, 99, 102.5, and 105).
//!
//! `compute_resolved` walks `resolved_list` from its head. For each node, `compute_node` packs the arguments and
//! calls the node compute (`DCM2_g_node::compute`, slot 185). The node compute selects its supports, counts the
//! bonds that set the position, and moves the geometry with a construction of one or two bonds.
//!
//! The slice has these limits. Each limit has a stop that names the function and the task that ports it:
//!
//! - A circle node, a radius, and the circle constructions come with task G.7.
//! - The ellipses, the curves, and the offsets come with task B.3. The patterns and the stars come with task B.4.
//! - The slice has no inequality. Thus each support is active, and `DCM2_computer` computes one time.
//!
//! These steps of the original have no stop, because each one would stop each compute. They are open items:
//!
//! - The solve statistic 8 of a failed node (`DCM2_solve_statuses::private_increment`, task K.2).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::enums::HalfSpace;

pub use self::renormalised::LoaderWrites;
use super::drag_compute::G_INCREMENTAL;
use super::edit::status_slot;
use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::compute::ComputeArgs;
use crate::construct::bond::{BondData, BondGlobals, effective_type};
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::{ViewModelMode, view_state};

/// The node status `FIXED` (1).
const FIXED: i32 = 1;
/// The node status `NOT_CONSISTENT_UNKNOWN` (8): a failure in the jiggled pass.
const NOT_CONSISTENT_UNKNOWN: i32 = 8;
/// The node status `RESOLVED` (11): the plan has the node.
const RESOLVED: i32 = 11;
/// The node status `UNDER_DEF` (13): `restore_graph` writes it after a compute.
const UNDER_DEF: i32 = 13;
/// The key of option 17401 (`FCIRCLE_HELPPTS_55078`), which the turning point of two circles reads (0x5cea43).
pub(crate) const CIRCLE_HELP_POINTS: i32 = 17_401;

/// The type bits that are not a geometry (`DCM2_g_node::transform_geometry` and `dynamic_root_update` test them).
pub(super) const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// The type bits of `support_propagation_transform` that permit a propagation transform.
const PROPAGATION_TYPE_BITS: u32 = 0x000F_047F;
/// The mask of the positioning types over `type − 15` in `compute_root` (0x8fe870): the types 15
/// (`DEPENDENCE`), 24 (`SIMPLE_DEPENDENCE`), 46 (`PARAMETER_VALUE`), and 66 (`RESOLVING_DEPENDENCE`) are not in it.
const POSITIONING_MASK: u64 = 0xFFF7_FFFF_7FFF_FDFE;
/// The d node types that `DCM2_d_node::set_root_number` (0x4013c0) skips: bit `type − 25` for the types 25 thru 81
/// (the immediate 0x19D000FBF200001).
const ROOT_NUMBER_SKIPPED_TYPES: u64 = 0x019D_000F_BF20_0001;

/// Stop for a function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// Return the half space of a raw value: 1 is `LEFT` and 2 is `RIGHT`.
///
/// # Panics
///
/// For a value other than 0, 1, or 2. The original keeps the raw integer.
fn half_space(raw: i32) -> HalfSpace {
    match raw {
        0 => HalfSpace::NotSpecified,
        1 => HalfSpace::Left,
        2 => HalfSpace::Right,
        other => panic!("the half space {other} is not a value of DCM_half_space"),
    }
}

/// Project a point onto a line in a view: `DCM2_ln_projected_point(p, line)` (0x5c2d40).
///
/// With b the base point (slot 51 with `true`) and d the direction (slot 52 with `(true, true)`) of the line, and
/// n = (d.y, −d.x), the result is `p − ((p − b)·n)·n`. The products and the sums are in the order of the original.
pub(crate) fn ln_projected_point(p: Vec2, line: &BondGeometry, ctx: &ViewContext) -> Vec2 {
    let b = line.line_base_point(ctx);
    let d = line.line_direction(ctx, true, true);
    let n = Vec2::new(d.y, -d.x);
    let k = (p - b).dot(n);
    p - n * k
}

/// The half spaces of a distance between two lines, for the loader (0x682450, notes section 102.5).
///
/// `dot` and `cross` are `d1·d2` and `d1 × w`. The result is (+112, +116) of the bond. The control flow is that of
/// the decompiled text, with its goto labels. A NaN takes the branches of the decompiled text. The disassembly of
/// the NaN branches is an open item.
fn line_distance_half_spaces(dot: f64, cross: f64, angular: f64, linear: f64, cached: [i32; 2]) -> [i32; 2] {
    /// The goto labels of the decompiled text. `L46` is the end.
    #[derive(Clone, Copy)]
    enum Label {
        L37,
        L40,
        L44,
        L45,
        L46,
        L47,
        L53,
        L54,
    }
    const LEFT: i32 = 1;
    const RIGHT: i32 = 2;
    let (v45, mut v38) = (cached[0], cached[1]);
    // v8 starts as the type of the second line, which is 1 (LEFT).
    let mut v8 = LEFT;
    // v32 is s (the dot product or 1.0), v31 is c (the cross product or 1.0).
    let (v32, v31, mut label) = if angular > dot.abs() {
        if linear <= cross.abs() {
            (1.0, cross, Label::L37)
        } else {
            (1.0, 1.0, Label::L53)
        }
    } else if linear > cross.abs() {
        (dot, 1.0, if dot <= 0.0 { Label::L44 } else { Label::L53 })
    } else {
        (dot, cross, Label::L37)
    };
    loop {
        label = match label {
            Label::L37 if v32 < 0.0 => {
                if v31 < 0.0 {
                    (v38, v8) = (RIGHT, RIGHT);
                    Label::L46
                } else if v32 > 0.0 && v31 < 0.0 {
                    Label::L40
                } else {
                    Label::L54
                }
            }
            Label::L37 if v32 <= 0.0 => Label::L44,
            Label::L37 if v31 >= 0.0 => Label::L53,
            Label::L37 | Label::L40 => {
                v38 = RIGHT;
                Label::L46
            }
            Label::L44 if v32 >= 0.0 => Label::L45,
            Label::L44 => Label::L54,
            Label::L45 => {
                v8 = v45;
                if v32 <= 0.0 { Label::L46 } else { Label::L47 }
            }
            Label::L47 => {
                let v34 = if v31 <= 0.0 { v38 } else { LEFT };
                v8 = if v31 <= 0.0 { v45 } else { RIGHT };
                v38 = v34;
                Label::L46
            }
            Label::L53 if v32 >= 0.0 => Label::L47,
            Label::L53 => Label::L54,
            Label::L54 if v31 > 0.0 => {
                v38 = LEFT;
                Label::L46
            }
            Label::L54 => Label::L45,
            Label::L46 => return [v8, v38],
        };
    }
}

impl<F: Application> System<F> {
    /// The globals of a bond: the manager globals and the g2 globals of the geometry (`globals_seed`, 0x2beb30).
    ///
    /// The byte g2 +9 (`renorm`) is 0 after the constructor of the g2 globals (0x5a63d0). The byte g2 +138 permits
    /// the root writes. The slice keeps it in [`super::Globals::root_writes`]. The byte g2 +8 is
    /// [`super::Globals::correct_s_indices_required`].
    #[must_use]
    pub fn bond_globals(&self) -> BondGlobals {
        let r = &self.globals.resolutions;
        BondGlobals {
            linear: r.linear,
            angular: r.angular,
            epsilon: r.relative,
            accuracy: self.globals.linear_accuracy,
            best_code: self.globals.use_best_code,
            root_writes: self.globals.root_writes,
            view: ViewContext {
                state: self.globals.apply_state,
                angular: r.angular,
                epsilon: r.relative,
                renorm: false,
            },
            correct_s_indices: self.globals.correct_s_indices_required,
            minimize_help_parameter_change: self.globals.options.flag(10120),
            circle_help_points: self.globals.options.flag(CIRCLE_HELP_POINTS),
            prepare_undone: self.globals.prepare_undone,
        }
    }

    /// The geometry of a g node as a bond geometry: the type, the cached value, and the five slots. The geometry of a
    /// split child is a `DCM2_copy_geometry`: the value of its original and its own slots. The geometry of a part
    /// child has no cache: the value is the last answers of the application ([`Self::read_value`]), and each read
    /// goes into the read log. A copy of a part child also has no cache: it reads the answers of the parent of its
    /// original (refer to [`super::no_cache::no_cache_source_of`]). The geometry of a spline borrows the curve of the spline data of `g`, thus the system
    /// cannot change while the bond geometry lives.
    ///
    /// # Panics
    ///
    /// If the geometry has no cached value and no answers of the application.
    pub(crate) fn bond_geometry(&self, g: Id<GNode>) -> BondGeometry<'_> {
        let geometry = self.geometry(g);
        let identity = Some(self.g_nodes[g].geometry.slot());
        // A copy of an offset curve (a split child) reads the offset data of its original with its own slots.
        let offset = geometry
            .offset
            .as_deref()
            .or_else(|| geometry.original.and_then(|o| self.geometries[o].offset.as_deref()));
        if let Some(offset) = offset {
            return BondGeometry {
                identity,
                ..self.offset_bond_geometry(geometry, offset)
            };
        }
        // A pattern geometry has no cache: its value and its axis are the fields +392 and +408 of `DCM2_pattern`.
        let pattern = geometry.pattern.map(|data| GeometryValue::Pattern {
            axis: data.axis,
            value: data.value,
            sense: if geometry.kind == GeometryKind::CIRCULAR_PATTERN {
                data.int_424
            } else {
                1
            },
            app_supplies: data.app_supplies,
        });
        let pattern = pattern.or_else(|| geometry.pattern_2d.map(|data| self.pattern_2d_value(&data)));
        let pattern = pattern.or_else(|| {
            geometry
                .relative_transform
                .map(|data| GeometryValue::RelativeTransform {
                    transform: data.transform,
                })
        });
        let curve = self.base_curve_of(geometry);
        BondGeometry {
            kind: geometry.kind,
            value: pattern.unwrap_or_else(|| {
                self.read_value(g)
                    .expect("a geometry of the compute has a cached value (option 10000)")
            }),
            slots: geometry.slots,
            copy: geometry.original.is_some(),
            frustum: geometry.frustum_reads.then_some(geometry.app),
            spline: curve.spline,
            offset: None,
            conic: curve.conic,
            parametric: curve.parametric,
            copy_parametric: self.copy_ref(g),
            identity,
        }
    }

    /// The spline, the conic, or the parametric curve of the application that a bond geometry of `geometry` borrows
    /// from the system. O(1).
    fn base_curve_of<'a>(&'a self, geometry: &'a super::nodes::Geometry) -> crate::construct::offset::BaseCurve<'a> {
        crate::construct::offset::BaseCurve {
            spline: geometry
                .spline
                .as_deref()
                .map(|spline| crate::construct::spline_root::SplineRef {
                    curve: &spline.curve,
                    limits: spline.limits,
                    periodic: spline.periodic,
                    scalability: spline.scalability,
                    best_code: self.globals.use_best_code,
                    linear: self.globals.resolutions.linear,
                    accuracy: self.globals.linear_accuracy,
                }),
            conic: geometry
                .conic
                .as_deref()
                .map(|conic| crate::construct::geometry::ConicRef {
                    curve: &conic.active().curve,
                    accuracy: self.globals.linear_accuracy,
                    axis_direction: conic.active().axis_direction,
                    kind: conic.kind(),
                }),
            parametric: geometry
                .parametric
                .as_deref()
                .map(|curve| crate::construct::parametric::ParametricRef {
                    curve,
                    app: geometry.app,
                    callbacks: &self.app,
                    accuracy: self.globals.linear_accuracy,
                }),
        }
    }

    /// The bond geometry of an offset curve: the type and the slots of the offset, the value of the base curve (+392,
    /// the cached value of its root geometry), and the transforms of the base with the distance +416. O(k) in the copies
    /// of the base.
    ///
    /// # Panics
    ///
    /// If the base curve has no cached value, or if it is an offset curve of a type with no port.
    fn offset_bond_geometry(
        &self,
        geometry: &super::nodes::Geometry,
        offset: &super::offset::OffsetGeometry,
    ) -> BondGeometry<'_> {
        let base = &self.geometries[offset.base];
        BondGeometry {
            kind: geometry.kind,
            value: super::cached_value_of(&self.geometries, offset.base)
                .expect("the base curve of an offset curve has a cached value"),
            slots: geometry.slots,
            copy: geometry.original.is_some(),
            frustum: None,
            spline: None,
            offset: Some(crate::construct::offset::OffsetCurve {
                base_kind: base.kind,
                base_slots: base.slots,
                distance: offset.distance,
                parent_is_base: offset.parent == offset.base,
                best_code: self.globals.use_best_code,
                base_curve: self.base_curve_of(base),
            }),
            conic: None,
            parametric: None,
            copy_parametric: None,
            identity: None,
        }
    }

    /// The g node at the other end of a bond: h +64, then +8, then +24.
    pub(super) fn partner(&self, h: Id<Bond>) -> Id<GNode> {
        let pair = self.bonds[h]
            .pair
            .expect("a bond of a d node has the other bond of the d node (+64)");
        self.bonds[pair].g_node
    }

    /// The internal status of a g node in the present state: `DCM2_s_node::status` (0x9d6f90).
    #[must_use]
    pub fn s_status(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// The t status of a g node in the present state: `DCM2_g_node::t_status` (0x5f5480), the dword at
    /// +216 + 4·S(state).
    #[must_use]
    pub fn t_status(&self, g: Id<GNode>) -> TStatus {
        self.g_nodes[g].t_status[self.globals.apply_state.slot()]
    }

    /// Write the worse of the t status and `t` into the slot of the state: `DCM2_g_node::set_worst_t_status`
    /// (0x5f53a0).
    pub fn set_worst_t_status(&mut self, g: Id<GNode>, t: TStatus) {
        let k = self.globals.apply_state.slot();
        let node = &mut self.g_nodes[g];
        node.t_status[k] = node.t_status[k].worse(t);
    }

    /// `DCM2_g_node::restore_graph` (slot 186, 0x8fc810): a node with the status `RESOLVED` gets `UNDER_DEF`.
    ///
    /// Then [`Self::set_p_node_compute_statuses`] (0x8563d0) with `UNDER_DEF` and `false` writes the status of the
    /// parameter nodes of the bonds. `DCM2_g_node::compute` has an inline copy of these two steps.
    ///
    /// Slot 186 of a resolved set is [`Self::set_restore_graph`] (0x912040), of a set g node
    /// [`Self::set_node_restore_graph`] (0x95d000), and of a split marker
    /// [`Self::marker_restore_graph`] (0x9b1b00 and 0x9b19a0). Slot 186 of a variable g node is
    /// `DCM2_variable_g_node::restore_graph` (0xb7bd80): slot 214 (`activate_transient_bonds`, 0xb7d5d0), then the
    /// status 11 becomes 13 (`set_status(13, 0)`), with no p node status. Slot 186 of a partly over-defined node is
    /// [`Self::part_od_restore_graph`] (0x35d720), and of a scalable g node [`Self::scalable_restore_graph`]
    /// (0x35cde0). Slot 186 of a numeric node is [`Self::numerical_restore_graph`] (0x35e180), and of an equal size
    /// `DCM2_equal_size::restore_graph` (0x480320): the status 11 becomes 13 (slot 29), with no p node status.
    ///
    /// # Panics
    ///
    /// For the variable of a chain, whose slot 214 comes with task K.6c.
    pub fn restore_graph(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].subdiagram.is_some() {
            let s = *self.g_nodes[g]
                .subdiagram
                .take()
                .expect("a numeric node holds its subdiagram");
            self.numerical_restore_graph(g, &s);
            self.g_nodes[g].subdiagram = Some(Box::new(s));
            return;
        }
        if self.g_nodes[g].equal_size.is_some() {
            if self.s_status(g) == RESOLVED {
                self.set_g_status(g, UNDER_DEF);
            }
            return;
        }
        if self.is_variable_g(g) {
            if self.is_public_variable(g) {
                self.public_variable_activate_transient_bonds(g);
            } else if self.g_nodes[g].rho_variable.is_some() {
                // The cf list (+344) of the rho variable of a conic holds only the cf nodes of its rho e nodes, and
                // slot 214 activates only the bonds of a d node: it changes nothing.
            } else {
                self.chain_variable_activate_transient_bonds(g);
            }
            if self.s_status(g) == RESOLVED {
                self.set_g_status(g, UNDER_DEF);
            }
            return;
        }
        if self.g_nodes[g].set.is_some() {
            self.set_restore_graph(g);
            return;
        }
        if self.is_app_set(g) {
            self.set_node_restore_graph(g);
            return;
        }
        if self.is_split_marker(g) {
            self.marker_restore_graph(g);
            return;
        }
        if self.is_radius_freedom(g) {
            self.radius_freedom_restore_graph(g);
            return;
        }
        if self.g_nodes[g].symmetric_pair.is_some() {
            self.pair_restore_graph(g);
            return;
        }
        if self.g_nodes[g].equally_local_pair.is_some() {
            self.elp_restore_graph(g);
            return;
        }
        if self.g_nodes[g].ladder_set.is_some() {
            self.ladder_set_restore_graph(g);
            return;
        }
        if self.g_nodes[g].part_od.is_some() {
            self.part_od_restore_graph(g);
            return;
        }
        if self.g_nodes[g].scalable.is_some() {
            self.scalable_restore_graph(g);
            return;
        }
        if self.g_nodes[g].affine.is_some() {
            self.affine_restore_graph(g);
            return;
        }
        if self.s_status(g) == RESOLVED {
            self.set_g_status(g, UNDER_DEF);
            self.set_p_node_compute_statuses(g, UNDER_DEF, false);
        }
    }

    /// Slot 78 (`non_incremental_compute`) of a node in `compute_incremental_core` (0x65a900). The base function
    /// (0x2771d0) is empty. O(n) in the members of a numeric node.
    ///
    /// - A numeric node: `DCM2_numerical_g_node::non_incremental_compute` (0x35d650), that is
    ///   [`Self::subdiagram_non_incremental_compute`] of its subdiagram.
    /// - An equal size: `DCM2_equal_size::non_incremental_compute` (0x47f7c0) acts only for an array +536 with one hes
    ///   node: slot 53 of the d node (`make_active`: the two bonds become active).
    ///
    /// The slot 78 of a t node (0xb01690) and of a partial resolve node (0x7975e0) are not in the port, because the
    /// port has no such node (measured in the vtables of the loaded library: the other g node classes have the base).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::subdiagram_non_incremental_compute`].
    pub fn non_incremental_compute(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].subdiagram.is_some() {
            let s = *self.g_nodes[g]
                .subdiagram
                .take()
                .expect("a numeric node holds its subdiagram");
            self.subdiagram_non_incremental_compute(&s);
            self.g_nodes[g].subdiagram = Some(Box::new(s));
            return;
        }
        if self.g_nodes[g].equal_size.is_some()
            && let Some(&[d]) = self.equal_size(g).defining.as_deref()
        {
            // Slot 53 (`DCM2_d_node::make_active`, 0x3ff160, read with `gdb` in the vtables of the d nodes of
            // `wide_13324_30`) of the d node of the hes node.
            self.make_active_internal(d);
        }
    }

    /// Apply a transform to the geometry of a node: `DCM2_g_node::transform_geometry(T, false)` (slot 236,
    /// 0x591660). The code calls geometry slot 38 only if the type bit has no bit of 0xA703800. O(1), or O(m) for a
    /// set with m members.
    ///
    /// A rigid set g node has its own slot 236 (`DCM2_set_g_node::transform_geometry`, 0x963590): slot 236 of each
    /// member, from the head of the member list, then the base function on the set.
    ///
    /// The scalable set (`DCM2_scalable_set_g_node::transform_geometry`, 0x73bb40) and the uni- and bi-scalable sets
    /// (`DCM2_ani_scalable_set_g_node::transform_geometry`, 0x276050) have their own slot 236
    /// (`scalable_set_transform_geometry` in the module `set_transform`). A scalable set with no member has no
    /// freedom (`analyse_symmetries`), thus T becomes the identity. Measured in the `wide` model 9507: the drag of a
    /// frozen empty scalable set gives no `transform` callback.
    ///
    /// # Panics
    ///
    /// As `scalable_set_transform_geometry`: the geometry slot 39 of a type that is not a point or a line, and a
    /// regenerated parametric or an ellipse member (tasks K.5 and B.3).
    pub fn transform_geometry(&mut self, g: Id<GNode>, t: &Transform2d) {
        if let Some(kind) = self.g_nodes[g].app_set.as_deref().map(|d| d.kind) {
            if kind != super::set_node::SetKind::Rigid {
                self.scalable_set_transform_geometry(g, kind, t);
                return;
            }
            for m in self.set_members(g) {
                self.transform_geometry(m, t);
            }
        }
        self.base_transform_geometry(g, t);
    }

    /// `DCM2_g_node::transform_geometry(T, false)` (0x591660), the base function of slot 236: geometry slot 38 only if
    /// the type bit has no bit of 0xA703800. O(1).
    pub(crate) fn base_transform_geometry(&mut self, g: Id<GNode>, t: &Transform2d) {
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0 {
            self.gm_transform(g, t);
        }
    }

    /// Apply a transform to the geometry of a node with no type test: `DCM2_gm_transform(T, g)` (0x5bf310), that
    /// is geometry slot 38 `apply_transform(T, false)`. Slot S(state) becomes `T ∘ slot`.
    ///
    /// # Panics
    ///
    /// For a relative transform geometry: its slot 38 (0x94a8d0) comes with task B.4.
    pub fn gm_transform(&mut self, g: Id<GNode>, t: &Transform2d) {
        self.stop_at_relative_transform_geometry_slot(g, 38);
        let view = self.bond_globals().view;
        self.geometry_mut(g)
            .slots
            .apply(view.state, t, false, view.angular, view.epsilon, view.renorm);
    }

    /// Load a bond of a d node into the bond data: `DCM2_d_node::load_into_bond(b, h, null, with_value)` (d node
    /// slot 326, 0x682450, notes section 102.5).
    ///
    /// The result is the bond data and the result of `effective_value` (`true` without `with_value`). The bond
    /// holds a copy of the dimension data. A root function writes the copy, thus the caller writes it back with
    /// [`Self::store_bond_roots`].
    ///
    /// The loader of a renormalised d node and of a d node with an equal distance handler writes the system with a
    /// value. For these d nodes the caller uses [`Self::load_into_bond_writes`] and then
    /// [`Self::load_written_into_bond`] (refer to the module `compute::renormalised`).
    ///
    /// # Panics
    ///
    /// For a d node whose loader writes, with a value. Also as [`Self::load_written_into_bond`].
    pub fn load_into_bond(&self, h: Id<Bond>, with_value: bool) -> (BondData<'_>, bool) {
        let w = self.loader_reads(h, with_value);
        self.load_written_into_bond(h, with_value, &w)
    }

    /// The loader of a bond after its writes ([`Self::load_into_bond_writes`]): the steps of `load_into_bond`
    /// (0x682450) after slot 156, with the result `w` of the writes.
    ///
    /// The slice uses these values of the d node slots: slot 156 (`effective_value`) is the result in `w`,
    /// `is_a_minimum` (slot 122, 0x68275d) is [`Self::is_a_minimum`], and `directed_vector` (slot 157) is
    /// [`Self::d_directed_vector`]. The constructor of the bond data reads the own dimension data of `w` (the
    /// dimension end +8). With a value, +16 then gets the data of slot 170 (0x68264a, [`Self::compute_dimension_data`])
    /// from `w`: for a renormalised d node, the data of the active member of its ring.
    ///
    /// # Panics
    ///
    /// If the geometry that moves is an ellipse (task B.3), and for a half space that is not a value of the enum. Also
    /// if `w` is the result of the writes of a different bond or of a different `with_value`, or if a write changed
    /// the data of slot 170 after the writes (for example the writes of a second bond).
    pub fn load_written_into_bond(&self, h: Id<Bond>, with_value: bool, w: &LoaderWrites) -> (BondData<'_>, bool) {
        let g = self.bonds[h].g_node;
        let f = self.partner(h);
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind == ConstraintKind::MIDPOINT {
            return self.load_midpoint_into_bond(h);
        }
        if matches!(self.d_nodes[d].kind.0, 47 | 48) && self.star_of_d(d).is_some() {
            return self.load_midstar_into_bond(h, with_value);
        }
        if self.symmetry_star_of_d(d).is_some() {
            return self.load_symmetry_star_into_bond(h, with_value);
        }
        if self.pattern_star_of_d(d).is_some() {
            return self.load_pattern_star_into_bond(h, with_value);
        }
        if self.pattern_2d_star_of_d(d).is_some() {
            return self.load_pattern_2d_star_into_bond(h, with_value);
        }
        if self.ert_star_of_d(d).is_some() {
            return self.load_ert_star_into_bond(h, with_value);
        }
        self.stop_at_override(d, 326);
        let w = self.checked_loader_writes(h, with_value, w);
        let dn = &self.d_nodes[d];
        let globals = self.bond_globals();
        let (e1, e2) = (self.bonds[dn.bonds[0]].g_node, self.bonds[dn.bonds[1]].g_node);
        let (ok, v) = if with_value {
            w.effective
                .expect("the loader writes of a bond with a value hold the result of slot 156")
        } else {
            (true, 0.0)
        };
        let (gg, fg) = (self.bond_geometry(g), self.bond_geometry(f));
        let first_end = h == dn.bonds[0];
        let lines = self.geometry(e1).kind == GeometryKind::LINE && self.geometry(e2).kind == GeometryKind::LINE;
        // The constructor reads the own data (the dimension end +8) and slot 40 gives the half spaces: the own data
        // before the writes of slot 170.
        let own = w.own;
        let mut b = if lines && effective_type(own.kind) == ConstraintKind::DISTANCE {
            let view = globals.view;
            let d1 = gg.line_direction(&view, true, true);
            let d2 = fg.line_direction(&view, true, true);
            // The decompiled lines 93 thru 96: slot 408 (the base point) of the own geometry is read before the
            // base point of the far geometry. A part child calls the application at each read.
            let own_point = gg.line_base_point(&view);
            let w = fg.line_base_point(&view) - own_point;
            let dot = (d1.x * d2.x) + (d1.y * d2.y);
            let cross = d1.cross(w);
            let [h1, h2] = line_distance_half_spaces(dot, cross, globals.angular, globals.linear, own.half_spaces);
            BondData::with_half_spaces(
                Some(gg),
                Some(fg),
                Some(own),
                first_end,
                [half_space(h1), half_space(h2)],
                v,
                globals,
            )
        } else {
            BondData::with_root(Some(gg), Some(fg), Some(own), first_end, dn.circle_roots[1], v, globals)
        };
        b.n_constraints = dn.rows;
        b.minimum = self.is_a_minimum(d);
        b.kind = dn.kind;
        if gg.kind == GeometryKind::ELLIPSE {
            // 0x682450, decompiled lines 234 to 247: +129 is 1 for a CONCENTRIC, else slot 82 (0x3fe240, `false`).
            // With a value: +88 gets the result of `effective_value`, +72 gets +64, and +80 gets `solved_value`.
            self.stop_at_override(d, 82);
            assert!(
                !self.split_nodes.renormalised.contains_key(&d),
                "slot 82 of a renormalised d node (0x3fe3a0, the result 1) in the ellipse branch of load_into_bond \
                 (0x682450) comes with task B.3"
            );
            b.to_centre = dn.kind == ConstraintKind::CONCENTRIC;
            if with_value {
                b.value_valid = ok;
                b.effective_value = b.value;
                b.solved_value = self.solved_value(d);
            }
        }
        b.circle_root = dn.circle_roots[0];
        if with_value {
            // LABEL_19 (0x682644): +16 gets slot 170, the data of the active member of the ring of a renormalised d node.
            b.dimension = Some(w.data);
        }
        if with_value && dn.rows > 1 {
            b.directed = self.d_directed_vector(d, b.order);
        }
        b.offset_offset = dn.flags & 4 != 0;
        (b, ok)
    }

    /// `directed_vector(order)` (d node slot 157) of `d`, which `load_into_bond` writes into the bond data +96 with
    /// the order byte (+40). O(log n) in the renormalised d nodes.
    ///
    /// The d nodes of the slice give (0, 0). `DCM2_renormalise_d_node::directed_vector` (0x3ffcc0) reads the d node, or
    /// its partner (+312) if the byte +320 ([`Renormalised::active`](super::split_off::Renormalised::active)) is 0.
    /// The ends e1 (the bond +120) and e2 (its pair) give `DCM2_dm_measured_vector` (0x38b020): slot 169
    /// (`value(true)`) of the second geometry less slot 169 of the first. With `order` the result is e1 − e2, else
    /// e2 − e1.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 538, abort 2793): the renormalised DIRECTED_DISTANCE cn 89
    /// between the point cn 9 and cn 29 gives the bond of `DCM2_g_g_compute`.
    #[must_use]
    pub fn d_directed_vector(&self, d: Id<DNode>, order: bool) -> Vec2 {
        let Some(r) = self.split_nodes.renormalised.get(&d) else {
            return Vec2::ZERO;
        };
        let owner = if r.active { d } else { r.partner };
        let [h1, h2] = self.d_nodes[owner].bonds;
        let view = self.bond_globals().view;
        let value = |h: Id<Bond>| self.bond_geometry(self.bonds[h].g_node).value(&view);
        // `DCM2_dm_measured_vector(a1, a2)` reads slot 169 of a1, then of a2, and gives a2 − a1.
        if order {
            let p2 = value(h2);
            value(h1) - p2
        } else {
            let p1 = value(h1);
            value(h2) - p1
        }
    }

    /// Write the dimension data of a bond (its copy [`BondData::dimension`]) back to the d node of `h`, after a root
    /// function wrote the roots and the flags of the copy. `None` gives no change. The data of a star d node of a
    /// symmetry star is the data of the SYMMETRIC d node ([`Self::original_data_owner`]).
    ///
    /// The argument is the copy and not the bond, because a bond can borrow a spline curve of the system.
    pub fn store_bond_roots(&mut self, h: Id<Bond>, dimension: Option<DimensionData>) {
        if let Some(data) = dimension {
            let x = self.bonds[h].d_node;
            // Slot 298 of a pattern d node (0x7be140) gives the data of the PATTERNED d node.
            let d = self
                .pattern_star_origin(x)
                .or_else(|| self.ert_star_origin(x))
                .unwrap_or_else(|| self.original_data_owner(x));
            self.d_nodes[d].data = data;
        }
    }

    /// The root of a node with one support bond: `DCM2_g_g_root(h, b, ok)` (0x613cd0).
    ///
    /// A d node type outside the two masks (0x50F7 for the types 0 to 14, 0x42_8300_01BF for the types 40 to 78)
    /// gives the root 0. Without bit 2 of d node +296: [`Self::rigid_set_g_root`]. With it: a solver `(1, ok)`
    /// with +1656 = 0, the loader with no value, and `root()`. The flag `ok` is null.
    pub fn g_g_root(&mut self, h: Id<Bond>) -> i32 {
        self.g_g_root_keep(h, None)
    }

    /// The type test of `DCM2_g_g_root` (0x613cd0): the type of the d node `d` is in the mask 0x50F7 (the types 0 to
    /// 14) or in the mask 0x42_8300_01BF (the types 40 to 78). Each other type gives the root 0 with no root function.
    /// O(1).
    pub(crate) fn g_g_root_type(&self, d: Id<DNode>) -> bool {
        match u32::try_from(self.d_nodes[d].kind.0) {
            Ok(t @ 0..=14) => 0x50F7_u64 & (1 << t) != 0,
            Ok(t @ 40..=78) => 0x42_8300_01BF_u64 & (1 << (t - 40)) != 0,
            _ => false,
        }
    }

    /// [`Self::g_g_root`] with the flag `ok` of the caller (a `bool *`, solver +1648): a root construction can write
    /// `false` into it (for example `root_from_one` before `DCM2_r_p_pa`).
    pub fn g_g_root_keep(&mut self, h: Id<Bond>, ok: Option<&mut bool>) -> i32 {
        let d = self.bonds[h].d_node;
        if !self.g_g_root_type(d) {
            return 0;
        }
        if self.d_nodes[d].flags & 4 == 0 {
            return self.rigid_set_g_root_keep(h, ok);
        }
        let (b, _) = self.load_into_bond(h, false);
        let mut solver = GeometrySolver::new(vec![b]);
        solver.apply = false;
        let root = root_with_flag(&mut solver, ok);
        self.store_bond_roots(h, solver.bonds[0].dimension);
        root
    }

    /// Measure the root of a d node: `DCM2_d_node::set_root_number(0)` (slot 60, 0x4013c0). `activate(true)`
    /// (0x414b30) calls it after it clears the root lock. O(1).
    ///
    /// 1. A type 25 thru 81 with a bit in `ROOT_NUMBER_SKIPPED_TYPES` gives no change. A coincident (type 6) gives
    ///    no change if slot 267 (`equal_size`) of the two g nodes is not null. The slot gives null for a plain g node
    ///    (0x277500), and the g node itself for an equal size and for a size of the application
    ///    (`DCM2_equal_size::equal_size`, read with `gdb` in the vtables of `DCM2_equal_dist` and
    ///    `DCM2_external_equal_dist`). Measured with `gdb` in the `wide` model of the seed 16675: the IDENTICAL of
    ///    `DCM2_equal_dist::make_equal` between an equal size and a size of the application calls no root function.
    /// 2. `DCM2_temp_view_model_mode` with the mode 0 and the reference 0 sets the state 11, because the manager
    ///    globals byte +28 is 0. Its destructor sets the old state again.
    /// 3. `DCM2_g_g_root(h1, false, null)` ([`Self::g_g_root`]) on the first bond (d node +120). The root function
    ///    writes the two roots of the dimension data.
    /// 4. Slot 279 (`star_node`, 0x269300) gives null for a plain d node. Thus the root 1 of the dimension data goes
    ///    into the two roots: `set_root(root(1), g2 +138, 0)`.
    ///
    /// Slot 60 of SYMMETRIC is `DCM2_symmetric_d_node::set_root_number` (0x401a30): the port calls it with the
    /// reference 0. Slot 60 of a star d node of a midpoint (`DCM2_midstar_d_node::set_root_number`, 0x6f0650) does
    /// nothing. A star d node of a symmetry star uses this function with its star branch
    /// ([`Self::set_star_root_number`]).
    pub fn set_root_number(&mut self, d: Id<DNode>) {
        self.set_root_number_ref(d, 0);
    }

    /// Slot 60 of a d node with the position reference `reference`: [`Self::set_root_number`] for the reference 0.
    /// O(1).
    ///
    /// The base function (0x4013c0) gives `reference == 0` to `DCM2_temp_view_model_mode`. Thus only the reference 0
    /// sets the state 11, and a different reference keeps the apply state of the caller. The same is true for
    /// `DCM2_symmetric_d_node::set_root_number` (0x401a30) and for the star branch of the base function.
    /// `prune_overconstrained` (0x644410, decompiled line 955) gives the reference 1.
    ///
    /// # Panics
    ///
    /// For a star d node of a star kind that has no port (task B.4).
    pub fn set_root_number_ref(&mut self, d: Id<DNode>, reference: i32) {
        let star = self
            .symmetry_star_of_d(d)
            .or_else(|| self.pattern_star_of_d(d))
            .or_else(|| self.pattern_2d_star_of_d(d))
            .or_else(|| self.ert_star_of_d(d));
        if let Some(star) = star {
            self.set_star_branch_root_number(d, star, reference);
            return;
        }
        if let Some(star) = self.star_of_d(d) {
            let kind = self.g_nodes[star].star.as_ref().map(|data| data.kind);
            // A `DCM2_tcl_star_d_node` and a `DCM2_ted_star_d_node` have the base slot 60 (0x4013c0): the type 25
            // (CURVE_LENGTH) and the value types 73 thru 77 and 80 have their bits in `ROOT_NUMBER_SKIPPED_TYPES`,
            // thus the function returns before the star branch.
            let base_slot = matches!(
                kind,
                Some(super::star::StarKind::TCurveLength | super::star::StarKind::Ted)
            );
            let skipped = u32::try_from(self.d_nodes[d].kind.0 - 25)
                .is_ok_and(|bit| bit <= 56 && ROOT_NUMBER_SKIPPED_TYPES & (1 << bit) != 0);
            if base_slot && skipped {
                return;
            }
            // Slot 60 of `DCM2_midstar_d_node` (0x6f0650) and of `DCM2_t_star_d_node` (0xb2d4e0) does nothing.
            assert!(
                matches!(kind, Some(super::star::StarKind::Midpoint | super::star::StarKind::T)),
                "set_root_number (slot 60) of a star d node of the star kind {kind:?} has no port: task B.4"
            );
            return;
        }
        if self.d_nodes[d].kind == ConstraintKind::SYMMETRIC {
            self.set_symmetric_root_number(d, reference);
            return;
        }
        let kind = self.d_nodes[d].kind.0;
        let skipped = if kind == ConstraintKind::COINCIDENT.0 {
            // Slot 267 (`equal_size`) of the two g nodes: `DCM2_equal_size::equal_size` for an equal size and for a
            // size of the application (`DCM2_external_equal_dist`), else null (0x277500).
            self.d_nodes[d]
                .bonds
                .iter()
                .all(|&h| self.g_nodes[self.bonds[h].g_node].equal_size.is_some())
        } else {
            u32::try_from(kind - 25).is_ok_and(|bit| bit <= 56 && ROOT_NUMBER_SKIPPED_TYPES & (1 << bit) != 0)
        };
        if skipped {
            return;
        }
        let old = self.globals.apply_state;
        if reference == 0 {
            self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        }
        let h1 = self.d_nodes[d].bonds[0];
        self.g_g_root(h1);
        let root_writes = self.globals.root_writes;
        let data = &mut self.d_nodes[d].data;
        let root = data.root(1);
        data.set_root(root, root_writes, 0);
        self.globals.apply_state = old;
    }

    /// The star branch of the base `DCM2_d_node::set_root_number(reference)` (slot 60, 0x4013c0) for the star d node
    /// `d` of the star `star` (a symmetry star, a pattern star, a 2D pattern star, or an equal relative transform
    /// star). O(1).
    ///
    /// 1. The types 40 and 41 are not in the skip mask of the function.
    /// 2. `DCM2_temp_view_model_mode` with the mode 0: the state 11 for the reference 0. A different reference keeps
    ///    the apply state.
    /// 3. `DCM2_g_g_root(h1, false, null)` ([`Self::g_g_root`]): the star types are in its mask, thus
    ///    `DCM2_rigid_set_g_root` with the star loader (0x682c30).
    /// 4. Slot 279 (`star_node`) is not null: the data (slot 40) of each star d node (d1, d2, d3) gets
    ///    `set_root(root(1), g2 +138, 0)`.
    /// 5. Slot 138 (`circular_pattern_node`) of the g node of the first bond of d3 is null for a plain g node. A
    ///    circular pattern node gives itself, and then
    ///    `calculate_and_set_winding_root` (0x7a26d0, in the module `patterns::circular`) of the pattern star
    ///    (slot 134 of the star) runs, in the apply state of step 2. Measured with `gdb` in the `matrix` session of
    ///    the seed 1962: `cpattern_angle_from_dir` (0x7b5040) of two PATTERNED d nodes on a line with no cache reads
    ///    the direction of the line in `DCM2_patterned_d_node::prepare_for_resolve` (0x7bda80).
    pub fn set_star_branch_root_number(&mut self, d: Id<DNode>, star: Id<GNode>, reference: i32) {
        let old = self.globals.apply_state;
        if reference == 0 {
            self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        }
        let h1 = self.d_nodes[d].bonds[0];
        self.g_g_root(h1);
        let root_writes = self.globals.root_writes;
        let nodes = self.star_d_nodes(star);
        for x in nodes {
            let data = &mut self.d_nodes[x].data;
            let root = data.root(1);
            data.set_root(root, root_writes, 0);
        }
        let axis = self.bonds[self.d_nodes[nodes[2]].bonds[0]].g_node;
        if self.geometry(axis).kind == GeometryKind::CIRCULAR_PATTERN {
            self.calculate_and_set_winding_root(axis, star);
        }
        self.globals.apply_state = old;
    }

    /// The root of one bond as a rigid body: `DCM2_rigid_set_g_root(h, b, null, ok)` (0x944840). The solver
    /// `(1, ok)` (0x58a880) writes the word 257 at +1656, thus +1656 = 1 and +1657 = 1. Then the loader with no value
    /// and `root()`. The flag `ok` is null.
    pub fn rigid_set_g_root(&mut self, h: Id<Bond>) -> i32 {
        self.rigid_set_g_root_keep(h, None)
    }

    /// The dimension data that [`Self::rigid_set_g_root`] of the bond `h` writes back to its d node, with no change of
    /// the system: the root function works on the copies of the loader. O(1) plus the root.
    #[must_use]
    pub fn rigid_set_g_root_data(&self, h: Id<Bond>) -> Option<crate::model::dimension::DimensionData> {
        let (b, _) = self.load_into_bond(h, false);
        let mut solver = GeometrySolver::new(vec![b]);
        solver.apply = true;
        solver.translate_only = true;
        let _ = root_with_flag(&mut solver, None);
        solver.bonds[0].dimension
    }

    /// [`Self::rigid_set_g_root`] with the flag `ok` of the caller (refer to [`Self::g_g_root_keep`]).
    pub fn rigid_set_g_root_keep(&mut self, h: Id<Bond>, ok: Option<&mut bool>) -> i32 {
        let (b, _) = self.load_into_bond(h, false);
        let mut solver = GeometrySolver::new(vec![b]);
        solver.apply = true;
        solver.translate_only = true;
        let root = root_with_flag(&mut solver, ok);
        self.store_bond_roots(h, solver.bonds[0].dimension);
        root
    }

    /// The root of a node with two support bonds: `DCM2_g_g_g_root(h1, h2, b, ok)` (0x613dc0). O(n) in the bonds
    /// of the node, with the root function.
    ///
    /// `find_root_number` (0x907f40) gives b = !`a_variable_circle(n)`, with n the node of `h1`. Thus:
    ///
    /// 1. An ellipse: [`Self::ellipse_set_g_g_root_keep`].
    /// 2. A variable circle, and the rows (d node slot 64) of the two d nodes add to the freedoms of n (+136): −1 if
    ///    the partner of `h1` or of `h2` is not a geometry (a type bit of 0xA703800). Else the root 0. An ellipse
    ///    partner also clears the flag `ok`.
    /// 3. A variable circle: [`Self::variable_circle_set_g_g_root`].
    /// 4. Else [`Self::rigid_set_g_g_root`] with `tr` = false.
    ///
    /// # Panics
    ///
    /// For an ellipse partner in step 2 (task B.3), and as [`Self::ellipse_set_g_g_root_keep`].
    pub fn g_g_g_root(&mut self, h1: Id<Bond>, h2: Id<Bond>) -> i32 {
        self.g_g_g_root_keep(h1, h2, None)
    }

    /// [`Self::g_g_g_root`] with the flag `ok` of the caller (refer to [`Self::g_g_root_keep`]).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::g_g_g_root`].
    pub fn g_g_g_root_keep(&mut self, h1: Id<Bond>, h2: Id<Bond>, ok: Option<&mut bool>) -> i32 {
        let n = self.bonds[h1].g_node;
        if self.geometry(n).kind == GeometryKind::ELLIPSE {
            return self.ellipse_set_g_g_root_keep(n, h1, h2, ok);
        }
        if !self.a_variable_circle(n) {
            return self.rigid_set_g_g_root_keep(h1, h2, false, ok);
        }
        let rows = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].rows;
        if u32::try_from(rows(h1) + rows(h2)).ok() != Some(self.g_nodes[n].freedoms) {
            return self.variable_circle_set_g_g_root_keep(n, h1, h2, ok);
        }
        let (p1, p2) = (self.partner(h1), self.partner(h2));
        if self.geometry(p1).type_bit & NOT_GEOMETRY_BITS != 0 || self.geometry(p2).type_bit & NOT_GEOMETRY_BITS != 0 {
            return -1;
        }
        if self.geometry(p1).kind == GeometryKind::ELLIPSE || self.geometry(p2).kind == GeometryKind::ELLIPSE {
            not_ported("the ellipse partner of DCM2_g_g_g_root", 0x61_3dc0, "B.3");
        }
        0
    }

    /// The root of two bonds of a variable circle: `DCM2_variable_circle_set_g_g_root(g, h1, h2, null, ok)`
    /// (0x9470c0). O(1) plus the root function.
    ///
    /// 1. A solver of two bonds (the constructor `(2, ok)`, 0x58a880) gets the geometry of `g` (+208,
    ///    [`GeometrySolver::set_geometry`]). Thus the byte +1656 is 0 and +1657 is 1.
    /// 2. Each bond comes from the loader with the node `g` and no value ([`Self::load_into_bond_with_node`]). The
    ///    star set is null, thus the copies of the geometries are not used.
    /// 3. A bond whose pair (+64) has a t node (+80) can get the count of constraints 2 (0x947340 and 0x947350). The
    ///    port has no t node, thus the counts stay.
    /// 4. The root of the solver ([`GeometrySolver::root`]): for a circle,
    ///    [`GeometrySolver::variable_circle_root_from_two_non_rigid`]. The copies of the dimension data go back to
    ///    the d nodes.
    ///
    /// Measured with `gdb` in `x2_comsol_circles` (three calls from `DCM2_g_g_g_root`): no star set, no t node at the
    /// two pairs, +1656 = 0, +1657 = 1, one row in each bond, and the root 1.
    ///
    /// # Panics
    ///
    /// As the loader and the root function.
    pub fn variable_circle_set_g_g_root(&mut self, g: Id<GNode>, h1: Id<Bond>, h2: Id<Bond>) -> i32 {
        self.variable_circle_set_g_g_root_keep(g, h1, h2, None)
    }

    /// [`Self::variable_circle_set_g_g_root`] with the flag `ok` of the caller (refer to [`Self::g_g_root_keep`]).
    ///
    /// # Panics
    ///
    /// As [`Self::variable_circle_set_g_g_root`].
    pub fn variable_circle_set_g_g_root_keep(
        &mut self,
        g: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        ok: Option<&mut bool>,
    ) -> i32 {
        let (b1, _) = self.load_into_bond_with_node(h1, g, false);
        let (b2, _) = self.load_into_bond_with_node(h2, g, false);
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.apply = true;
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        let root = root_with_flag(&mut solver, ok);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_roots(h1, data1);
        self.store_bond_roots(h2, data2);
        root
    }

    /// The root of two bonds of an ellipse `g` (the node of `h1`): `DCM2_ellipse_set_g_g_root(h1, h2, ok)`
    /// (0x944910). O(1).
    ///
    /// The solver `(2, ok)` (0x58a880) gets the geometry of `g` ([`GeometrySolver::set_geometry`]), thus the byte
    /// +1656 is 0 and +1657 is 1. Each bond comes from the loader (d node slot 326) with no node and no value. Then
    /// the root of the solver (`ellipse_root_from_two`, 0x58ca90). That root writes no dimension data, but the port
    /// writes the copies back to the d nodes, as for the other roots.
    ///
    /// # Panics
    ///
    /// As the loader.
    pub fn ellipse_set_g_g_root_keep(
        &mut self,
        g: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        ok: Option<&mut bool>,
    ) -> i32 {
        let (b1, _) = self.load_into_bond(h1, false);
        let (b2, _) = self.load_into_bond(h2, false);
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.apply = true;
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        let root = root_with_flag(&mut solver, ok);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_roots(h1, data1);
        self.store_bond_roots(h2, data2);
        root
    }

    /// The root of three bonds of an ellipse `g`: `DCM2_ellipse_set_g_g_g_root(g, h1, h2, h3, ok)` (0x9449b0). O(1).
    ///
    /// As [`Self::ellipse_set_g_g_root_keep`] with the solver `(3, ok)` and three bonds: the root of the solver is
    /// `ellipse_root_from_three` (0x58daf0).
    ///
    /// # Panics
    ///
    /// As the loader.
    pub fn ellipse_set_g_g_g_root_keep(&mut self, g: Id<GNode>, h: [Id<Bond>; 3], ok: Option<&mut bool>) -> i32 {
        let bonds = h.map(|x| self.load_into_bond(x, false).0);
        let mut solver = GeometrySolver::new(bonds.into());
        solver.apply = true;
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        let root = root_with_flag(&mut solver, ok);
        let data = [0, 1, 2].map(|i| solver.bonds[i].dimension);
        for (x, data) in h.into_iter().zip(data) {
            self.store_bond_roots(x, data);
        }
        root
    }

    /// Move an ellipse `g` with three bonds: `DCM2_ellipse_set_g_g_g_compute(g, h1, h2, h3, root, prop, T, null)`
    /// (0x2fb8f0). The construction writes T, and the caller applies it. `prop` has no effect. O(1) plus the
    /// construction.
    ///
    /// 1. The solver `(3, geometry of g)` (the internal freedoms 3) gets the root `root`, and a copy of the geometry
    ///    of `g` (`DCM2_copy_geometry`).
    /// 2. `load_hnodes_into_geometry_solver` (0x2f87a0): each bond comes from the loader (d node slot 326) with the
    ///    node `g` and the value, and gets the copy (`load_geom(copy, false)`). A loader that gives `false` gives
    ///    `Failed`. The port does the writes of the three loaders first ([`Self::load_into_bond_writes`]), as
    ///    [`Self::variable_circle_set_g_g_g_compute`] does. The status of the values is the worse `value_t_status`
    ///    (slot 96): `Exact` for a d node with no value node.
    /// 3. The dword +224 of bond 0 (m) gets `ellipse_three_distance_mode` if the three bonds have the classes
    ///    0, 1, and 4.
    /// 4. The result is the worse of `compute(T)` (`ellipse_compute_from_three`) and the status of step 2.
    ///
    /// # Panics
    ///
    /// For an m that is not 0 (`DCM2_t_e_conp_1dx_1a`, 0x44f740, task B.3), and as the loader and the construction.
    pub fn ellipse_set_g_g_g_compute(
        &mut self,
        g: Id<GNode>,
        h: [Id<Bond>; 3],
        root: i32,
        t: &mut Transform2d,
    ) -> TStatus {
        let writes = h.map(|x| self.load_into_bond_writes(x, true));
        let mut bonds = Vec::with_capacity(3);
        for (x, w) in h.into_iter().zip(&writes) {
            let (mut b, ok) = self.load_written_into_bond_with_node(x, g, true, w);
            if !ok {
                return TStatus::Failed;
            }
            let copy = BondGeometry {
                copy: true,
                ..self.bond_geometry(g)
            };
            b.load_geom(copy, false);
            bonds.push(b);
        }
        let st = TStatus::Exact.worse(TStatus::Exact).worse(TStatus::Exact);
        let classes = [0, 1, 2].map(|i| bonds[i].classify_type());
        let partner = |class: i32| classes.iter().position(|&c| c == class).map(|i| self.partner(h[i]));
        if let (Some(angle), Some(distance), Some(concentric)) = (partner(1), partner(0), partner(4)) {
            assert!(
                self.ellipse_three_distance_mode(g, angle, distance, concentric) == 0,
                "DCM2_t_e_conp_1dx_1a (0x44f740) of the dword +224 of ellipse_compute_from_three comes with task B.3"
            );
        }
        let mut solver = GeometrySolver::new(bonds);
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        solver.root = root;
        let r = solver.compute(t);
        let data = [0, 1, 2].map(|i| solver.bonds[i].dimension);
        drop(solver);
        for (x, data) in h.into_iter().zip(data) {
            self.store_bond_help_parameters(x, data);
        }
        r.worse(st)
    }

    /// The dword +224 (m) of `load_hnodes_into_geometry_solver` (0x2f87a0) for an ellipse `g` with three bonds: the
    /// partners of the angle bond (the class 1), of the DISTANCE bond (0), and of the CONCENTRIC bond (4). O(n + b)
    /// in the resolvable sets of `constrained_to`.
    ///
    /// 1. A DISTANCE partner that is not an alias point (`a_alias_point`): a line gives 2 if it is `parallel` to `g`
    ///    (the parallel class +148), else 1 if it is `perpendicular`, else 0. Other types give 0.
    /// 2. Else, with an angle partner that is not a line: 0.
    /// 3. A point DISTANCE partner: the angle partner must be `constrained_to(concentric, true)` by a COINCIDENT
    ///    (the type 6 at +236), and `constrained_to(distance, true)` by a COINCIDENT. A circle (2 or 12): the same,
    ///    with the `concentric_point(distance, false)` of the circle in the second test. Else 0. Each other type
    ///    has no test.
    /// 4. Then 1 if the angle partner is `parallel` to `g`, else 2 if it is `perpendicular`, else 0.
    fn ellipse_three_distance_mode(
        &self,
        g: Id<GNode>,
        angle: Id<GNode>,
        distance: Id<GNode>,
        concentric: Id<GNode>,
    ) -> i32 {
        let parallel = |a: Id<GNode>| {
            let c = self.g_nodes[a].classes[0];
            c != 0 && self.g_nodes[g].classes[0] == c
        };
        let coincident = |a: Id<GNode>, b: Option<Id<GNode>>| {
            b.and_then(|b| self.constrained_to(a, b))
                .is_some_and(|d| self.d_nodes[d].kind == ConstraintKind::COINCIDENT)
        };
        if !self.a_alias_point(distance) {
            if self.geometry(distance).kind != GeometryKind::LINE {
                return 0;
            }
            return if parallel(distance) {
                2
            } else {
                i32::from(self.perpendicular(distance, g))
            };
        }
        if self.geometry(angle).kind != GeometryKind::LINE {
            return 0;
        }
        let tested = match self.geometry(distance).kind.0 {
            0 => Some(Some(distance)),
            2 | 12 => Some(self.concentric_point(distance, false)),
            _ => None,
        };
        if let Some(second) = tested
            && !(coincident(angle, Some(concentric)) && coincident(angle, second))
        {
            return 0;
        }
        if parallel(angle) {
            1
        } else {
            2 * i32::from(self.perpendicular(angle, g))
        }
    }

    /// Move an ellipse `g` with two bonds: `DCM2_ellipse_set_g_g_compute(g, h1, h2, root, prop, T, null)`
    /// (0x2fb4f0). The construction writes T, and the caller applies it. O(n) in the bonds of the node, plus the
    /// construction.
    ///
    /// 1. The solver `(2, null)` gets the geometry of `g` ([`GeometrySolver::set_geometry`]: +1656 = 0, +1657 = 1),
    ///    and the root `root` (+1644).
    /// 2. Each bond comes from the loader (d node slot 326) with no node and the value. A loader that gives `false`
    ///    gives `Failed` (0): the second loader runs only after a first `true`.
    /// 3. Each bond gets a copy of its geometry that moves (`DCM2_copy_geometry`, then `load_geom(copy, false)`).
    /// 4. The status of the values is the worse `value_t_status` (d node slot 96) of the two d nodes: `Exact` for a d
    ///    node with no value node, as in [`Self::variable_circle_set_g_g_compute`].
    /// 5. With `prop` and two partners with a type bit of 0xF047F: P is the propagation transform
    ///    ([`Self::set_propagation_transform`]). P goes onto T (`DCM2_transform_2d::apply(T, A, E, false)`), and P
    ///    moves the two copies (`DCM2_gm_transform`).
    /// 6. A bond with the effective type 0 (DISTANCE) and a line partner gets the dword +224: 2 if the partner and
    ///    the ellipse are `parallel` (the parallel class), 1 if they are `perpendicular`, else 0. Only
    ///    `DCM2_t_e_conp_1d` and `DCM2_t_e_conp_1dx` of `ellipse_compute_from_two` read it, and the port does not
    ///    have them, thus the port does not keep it.
    /// 7. The result is the worse of `compute(T)` and the status of the step 4.
    ///
    /// The bonds of the original point to the dimension data of their d nodes, thus a construction (for example
    /// `DCM2_dm_set_help_parameter` of `t_e_p_scale`) writes the help parameters of the d nodes directly. The port
    /// writes the help parameters of the two copies back (`store_bond_help_parameters`). Measured in the CAD model of the
    /// seed 8150 (index 121 of the log): `t_e_p_scale` writes the help parameter of the d node `app#5`, and the
    /// output sends `dimension_parameter_update(0.19087201623462813)` (`0x3FC86E7E85B982F4`), as the original does.
    ///
    /// # Panics
    ///
    /// For "use best code" (the manager globals byte +19) in the copies, and as the loader and the construction.
    pub fn ellipse_set_g_g_compute(
        &mut self,
        g: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        root: i32,
        prop: bool,
        t: &mut Transform2d,
    ) -> TStatus {
        let (b1, ok) = self.load_into_bond(h1, true);
        if !ok {
            return TStatus::Failed;
        }
        let (b2, ok) = self.load_into_bond(h2, true);
        if !ok {
            return TStatus::Failed;
        }
        let (mut b1, mut b2) = (b1, b2);
        assert!(
            !self.globals.use_best_code,
            "the copies of DCM2_ellipse_set_g_g_compute (0x2fb4f0) with use best code are not ported"
        );
        for b in [&mut b1, &mut b2] {
            let copy = BondGeometry {
                copy: true,
                ..b.moving.expect("a loaded bond has the geometry of its node")
            };
            b.load_geom(copy, false);
        }
        let st = TStatus::Exact.worse(TStatus::Exact);
        let positioned =
            |s: &Self, h: Id<Bond>| s.geometry(s.partner(h)).type_bit & crate::measure::allowed::DISTANCE_MASK != 0;
        if prop && positioned(self, h1) && positioned(self, h2) {
            let mut p = Transform2d::IDENTITY;
            self.set_propagation_transform(&mut p, h1, h2);
            let view = *b1.view();
            p.compose_onto(t, view.angular, view.epsilon, false);
            for b in [&mut b1, &mut b2] {
                if let Some(m) = b.moving.as_mut() {
                    m.apply_transform(&p, &view);
                }
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        solver.root = root;
        let r = solver.compute(t);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        drop(solver);
        self.store_bond_help_parameters(h1, data1);
        self.store_bond_help_parameters(h2, data2);
        r.worse(st)
    }

    /// The root of two bonds as a rigid body: `DCM2_rigid_set_g_g_root(h1, h2, tr, null, ok)` (0x946e30).
    ///
    /// The solver `(2, ok)` gives +1656 = 1, and +1657 = `tr`. The two loaders take no value. With no star set, the
    /// copies of the geometry are not used. If the effective types of the two d nodes (slot 155) are 0 (DISTANCE),
    /// `common_line_for_pp_pp_translate` (0x946750) can give a line for the third end (+48) of the two bonds.
    ///
    /// # Panics
    ///
    /// For a point with two circle partners (`common_line_for_pp_pp_translate`, task G.7).
    pub fn rigid_set_g_g_root(&mut self, h1: Id<Bond>, h2: Id<Bond>, tr: bool) -> i32 {
        self.rigid_set_g_g_root_keep(h1, h2, tr, None)
    }

    /// [`Self::rigid_set_g_g_root`] with the flag `ok` of the caller (refer to [`Self::g_g_root_keep`]).
    ///
    /// # Panics
    ///
    /// For the stop of [`Self::rigid_set_g_g_root`].
    pub fn rigid_set_g_g_root_keep(&mut self, h1: Id<Bond>, h2: Id<Bond>, tr: bool, ok: Option<&mut bool>) -> i32 {
        let (mut b1, _) = self.load_into_bond(h1, false);
        let (mut b2, _) = self.load_into_bond(h2, false);
        let distance = |h: Id<Bond>| self.d_effective_type(self.bonds[h].d_node) == ConstraintKind::DISTANCE;
        if distance(h1) && distance(h2) {
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let (p1, p2) = (self.partner(h1), self.partner(h2));
            if self.common_line_entry(g1, g2, p1, p2) {
                let (function, address) = ("DCM2_rigid_set_g_g_root", 0x94_6e30);
                let b = [b1, b2].map(|b| b.detached(function, address, "B.3"));
                [b1, b2] = self.load_common_line([h1, h2], b, function, address);
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.apply = true;
        solver.translate_only = tr;
        let root = root_with_flag(&mut solver, ok);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_roots(h1, data1);
        self.store_bond_roots(h2, data2);
        root
    }

    /// The bonds that support a node: `DCM2_g_node::support_h_nodes` (slot 38, 0x9081f0). O(n) bonds.
    ///
    /// The result is empty if `n_constraints(true)` (slot 199, 0x5e73f0) is 0. Else it is the first n bonds of the
    /// bond list (+168) from the head, with n the count +16 of the list. `n_constraints(true)` adds the rows of
    /// those bonds whose d node has no bit 2 in +296, and `n_internal_constraints` (slot 200), which is 0 for a
    /// node with no radius node.
    #[must_use]
    pub fn support_h_nodes(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let node = &self.g_nodes[g];
        let count = usize::try_from(node.bond_counts.0[0]).unwrap_or(0);
        let bonds: Vec<Id<Bond>> = nodes_of(&self.bonds, &self.bond_lists, node.bonds)
            .into_iter()
            .take(count)
            .collect();
        let rows: i32 = bonds
            .iter()
            .map(|&h| &self.d_nodes[self.bonds[h].d_node])
            .filter(|d| d.flags & 2 == 0)
            .map(|d| d.rows)
            .sum();
        if rows == 0 { Vec::new() } else { bonds }
    }

    /// The propagation transform of a bond: `support_propagation_transform(h, T, k)` (0x2f8f10). The result is the
    /// bool of the original: `true` means that `p` holds a transform to apply. The function can write `p` also when
    /// the result is `false`. O(n) bonds of the node (step 7).
    ///
    /// L, E, and Lg are the manager globals +88 and +104 and the g2 globals +88. The steps, from the disassembly:
    ///
    /// 1. An angle (`DCM2_d_node::angle(false)`, slot 204: the types 1, 4, 5, and 63): `false`.
    /// 2. A partner that is a midstar node (slot 112): `midpoint_propagation_transform` (0x2f8ad0, with the bond data
    ///    of the d node: [`Self::midpoint_centre_transform`] for the centre, [`Self::midpoint_end_transform`] for an
    ///    end), and `true`.
    /// 3. A partner with no type bit of 0xF047F (for example a star node that is not a midstar node): `true`, and `p`
    ///    does not change.
    /// 4. If `a_regenerated_parametric(false)` of the offset base of the partner is `true` (a spline that its control
    ///    points define): `false`, and `p` does not change. Measured with `gdb` in the CAD model 15840: the point on
    ///    the spline does not move before `DCM2_t_pp_ppa` relaxes its parameter.
    /// 5. `transform_for_propagation_onto` writes `p`. If `p` is the identity to E and Lg (`am_i_identity`):
    ///    `false`.
    /// 6. An ellipse partner with `k` = 2 and radii nearer than L (`comisd` with `ja`): a `p` that is not
    ///    translation-only to E ([`Transform2d::am_i_translation_only`]) becomes the translation of `p`.
    /// 7. A point with a line partner: the correction of a COINCIDENT bond (`point_on_line_correction`, 0x2f9320 thru
    ///    0x2f94cb). It moves the point along the line by 10·L when the transform does not move its projection. For a
    ///    partner with the computing object type 1 and a translation along the line, `p` becomes the identity and the
    ///    result is `false`.
    /// 8. The symmetric axis: [`Self::symmetric_axis_propagation`] keeps only the part of the translation along the
    ///    axis of a symmetry of the node whose star partner is identical to the partner.
    /// 9. The two offsets of `p` become 0.0, and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the ellipse case of `apply_rigid_transform` (task B.3) and the directed identity of a partner of the type 8
    /// or 9 (task B.5) in `transform_for_propagation_onto`, and as [`Self::midpoint_centre_transform`].
    pub fn support_propagation_transform(&self, h: Id<Bond>, p: &mut Transform2d, k: i32) -> bool {
        let d = &self.d_nodes[self.bonds[h].d_node];
        if matches!(d.kind.0, 1 | 4 | 5 | 63) {
            return false;
        }
        let partner = self.partner(h);
        let me = self.bonds[h].g_node;
        // A midstar node (slot 112) is a star node, which has a type bit of 0xA703800. The port does not read slot 112
        // of a geometry, for example a split marker (refer to `a_midstar_node`).
        if self.geometry(partner).type_bit & NOT_GEOMETRY_BITS != 0 && self.a_midstar_node(partner) {
            self.midstar_support_transform(h, partner, p);
            return true;
        }
        if self.geometry(partner).type_bit & PROPAGATION_TYPE_BITS == 0 {
            return true;
        }
        // 0x2f8fca: the offset base of the partner (slot 13 of its node data, 0x2f8fa9) that is a regenerated
        // parametric gives `false`, and `p` does not change.
        if self.a_regenerated_parametric(self.offset_base(partner), false) {
            return false;
        }
        self.transform_for_propagation_onto(partner, me, p);
        if p.am_i_identity(self.globals.resolutions.relative, self.globals.linear_accuracy) {
            return false;
        }
        if self.geometry(partner).kind == GeometryKind::ELLIPSE && k == 2 {
            // 0x2f9284: an ellipse with radii nearer than L keeps only the translation of a transform that is not
            // translation-only to E (`am_i_translation_only`, 0xb1a420).
            let major = self.ellipse_major_radius(partner, true);
            let minor = self.ellipse_minor_radius(partner, true);
            if self.globals.resolutions.linear > (major - minor).abs()
                && !p.am_i_translation_only(self.globals.resolutions.relative)
            {
                p.set_translation(p.translation());
            }
        }
        if self.geometry(me).kind == GeometryKind::POINT
            && self.geometry(partner).kind == GeometryKind::LINE
            && self.point_on_line_correction(h, p)
        {
            return false;
        }
        self.symmetric_axis_propagation(me, partner, p);
        p.offset_1 = 0.0;
        p.offset_2 = 0.0;
        true
    }

    /// The midstar branch of `support_propagation_transform` (0x2f8f10) for the bond `h` of `me` to the midpoint star
    /// `star`: slot 326 of the d node of `h` (`load_into_bond(B, h, null, false)`, 0x682c30) loads the bond data B,
    /// then `midpoint_propagation_transform` (0x2f8ad0) writes `p`. O(1).
    ///
    /// - The third star d node (the type 48) has the bond data (centre, gact, goth): with the transforms T1 of gact and
    ///   T2 of goth onto `me` ([`Self::transform_for_propagation_onto`]), [`Self::midpoint_centre_transform`].
    /// - An end has the bond data (end, other end, centre): with the transforms M of the centre and O of the other end
    ///   onto `me`, [`Self::midpoint_end_transform`].
    ///
    /// # Panics
    ///
    /// As [`Self::transform_for_propagation_onto`].
    fn midstar_support_transform(&self, h: Id<Bond>, star: Id<GNode>, p: &mut Transform2d) {
        let me = self.bonds[h].g_node;
        let (mut a, mut b) = (Transform2d::IDENTITY, Transform2d::IDENTITY);
        if self.d_nodes[self.bonds[h].d_node].kind.0 == 48 {
            self.transform_for_propagation_onto(self.gact_node(star), me, &mut a);
            self.transform_for_propagation_onto(self.goth_node(star), me, &mut b);
            self.midpoint_centre_transform(&a, &b, p);
        } else {
            let other = self
                .star_partner_of(star, me)
                .expect("an end of a midpoint star has a partner (slot 277)");
            self.transform_for_propagation_onto(self.star_third_node(star), me, &mut a);
            self.transform_for_propagation_onto(other, me, &mut b);
            self.midpoint_end_transform(&a, &b, p);
        }
    }

    /// The correction of a propagation transform for a point and a line partner, in `support_propagation_transform`
    /// (0x2f9320 thru 0x2f94cb). It moves the point along the line when the transform does not move its projection.
    ///
    /// `computing_object_type` (slot 58, 0x5e5380) of the partner reads +304, which is null for a plain node. Only the
    /// type 1 (the members of a scalable g node, 0x361120) runs the test of a translation along the line (0x2f94e8,
    /// `cmp eax, 1` at 0x2f9336): if L > |t × d| (`D3U_vec2::operator*`, 0xb5f1a0, is the cross product), with t the
    /// translation of `p` and d the direction of the line (slot 52 with `(true, true)`), `p` becomes the identity and
    /// the result is `true`: `support_propagation_transform` then gives `false`. Each other type (also the 5 of a
    /// resolved set) continues as the type 0 does. The correction runs for a COINCIDENT bond (type 6), when the node
    /// has one bond (+168, its +16), in the states 2, 5, 6, 12, 13 (`CSWTCH_270` at 0xb89e60), and 7 to 9:
    ///
    /// 1. In the state 0 (`DCM2_apply_transforms`): `a` = the projection of the point onto the line
    ///    (`DCM2_gm_projected_point`, which calls [`ln_projected_point`] for a line).
    /// 2. In the present state: `b` = the projection of `p.apply(point, E)` onto the line.
    /// 3. If L > |a − b| (`comisd` with `jbe` at 0x2f9464): `p.then_translate((10.0·L)·d)`, with d the direction of
    ///    the line (slot 52 with `(true, true)`).
    ///
    /// The equal distance chains (0x474ee0) also give the type 1, and the port does not make them.
    fn point_on_line_correction(&self, h: Id<Bond>, p: &mut Transform2d) -> bool {
        let partner = self.partner(h);
        if self.lc_computing_object_type(partner) == 1 {
            let view = self.bond_globals().view;
            let d = self.bond_geometry(partner).line_direction(&view, true, true);
            // `comisd` with `jbe` at 0x2f9536: a NaN continues as the type 0.
            if !crate::branch::jbe(self.globals.resolutions.linear, p.translation().cross(d).abs()) {
                p.set_identity();
                return true;
            }
        }
        let state = self.globals.apply_state;
        let me = self.bonds[h].g_node;
        let coincident = self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT;
        let one_bond = self.g_nodes[me].bond_counts.0[0] == 1;
        let in_states = state.slot() == 2 || matches!(state.0, 7..=9);
        if !(coincident && one_bond && in_states) {
            return false;
        }
        let view = self.bond_globals().view;
        let zero = ViewContext {
            state: crate::model::view::ApplyState(0),
            ..view
        };
        let (point, line) = (self.bond_geometry(me), self.bond_geometry(self.partner(h)));
        let a = ln_projected_point(point.value(&zero), &line, &zero);
        let moved = p.apply_with_tolerance(point.value(&view), view.epsilon);
        let b = ln_projected_point(moved, &line, &view);
        let l = self.globals.resolutions.linear;
        if !crate::branch::jbe(l, (a - b).length()) {
            let d = line.line_direction(&view, true, true);
            p.then_translate(d * (10.0 * l));
        }
        false
    }

    /// The transform of a partner for the propagation onto a geometry: `DCM2_geometry::transform_for_propagation_onto`
    /// (0x5bca70), with `this` the geometry of `partner` and `a1` the geometry of `me`. The function writes `p`.
    ///
    /// The manager globals byte +33 (the PGM path) is 0 in the slice. v is the slot S(state). For the states 4, 5, 8,
    /// and 13 (0x2130), when bit 0 of the byte +372 of `me` is clear and the g2 globals byte +136
    /// ([`super::Globals::prepare_undone`]) is clear:
    ///
    /// 1. `apply_rigid_transform(partner, me, partner +344, me +344)` (0x5bc7c0) gives `false` if `me` has no +344.
    ///    Then `p` becomes the identity. Else, it gives `true`, and `p` becomes a copy of +344 of `me`. Only the
    ///    ellipse test can give `false` in that case.
    /// 2. `p` becomes `slot 1 ∘ p`, then `slot v ∘ p`, with the slots of the partner.
    ///
    /// In the other states, with a set bit 0 of +372, and with the byte +136 set, `p` becomes a copy of slot v of the
    /// partner. Measured with `gdb` in the api model 390: in the `DCM_old_re_evaluate_sr` after a solve, the point
    /// #19 on the ellipse #8 gets the average of the slots 0 of its two partners, thus the rotation of the ellipse
    /// over 2, and the read of the state 4 (slot 0 ∘ slot 1) of the point stays the identity.
    ///
    /// # Panics
    ///
    /// For the ellipse test of `apply_rigid_transform` (task B.3), and for the directed identity of a partner of the
    /// type 8 or 9 (task B.5).
    pub(crate) fn transform_for_propagation_onto(&self, partner: Id<GNode>, me: Id<GNode>, p: &mut Transform2d) {
        let state = self.globals.apply_state;
        let pg = self.geometry(partner);
        let mg = self.geometry(me);
        let slot = pg.slots.slots[state.slot()];
        if !state.composes_with_slot_1() || mg.flags_372 & 1 != 0 || self.globals.prepare_undone {
            p.copy_from(&slot);
            return;
        }
        match (mg.slots.rigid_copy, pg.slots.rigid_copy) {
            (Some(rigid), Some(own))
                if pg.kind == GeometryKind::ELLIPSE
                    && mg.kind == GeometryKind::LINE
                    && !self.ellipse_rigid_transform_applies(partner, me, &own, &rigid) =>
            {
                p.set_identity();
            }
            (Some(rigid), _) => p.copy_from(&rigid),
            (None, _) if matches!(pg.kind.0, 8 | 9) => not_ported(
                "the directed identity of transform_for_propagation_onto",
                0x5b_ca70,
                "B.5",
            ),
            (None, _) => p.set_identity(),
        }
        let (a, e) = (self.globals.resolutions.angular, self.globals.resolutions.relative);
        pg.slots.slots[1].compose_onto(p, a, e, false);
        slot.compose_onto(p, a, e, false);
    }

    /// The ellipse case of `apply_rigid_transform(ellipse, line, T₁, T₂)` (0x5bc7c0): an ellipse `partner` with its
    /// rigid transform T₁ (+344) and a line `me` with its rigid transform T₂. `false` if the line moved with the
    /// scale of the ellipse, else `true`. O(1).
    ///
    /// 1. T₁ must change only its offsets and its scale: `am_i_offset_and_scale_only(E, L)`
    ///    ([`Transform2d::am_i_offset_and_scale_only`], with E at manager globals +104 and L the linear accuracy of
    ///    the g2 globals +88), and its scale must be the identity to E (slot 136 of the scale). Else the result is
    ///    `true`.
    /// 2. A copy of the ellipse (`DCM2_copy_geometry`) gets T₁, and a copy of the line gets T₂ (`apply_transform` with
    ///    `false`).
    /// 3. If the major radius of the ellipse (slot 57 with `true`) is not more than E, the result is `true`.
    /// 4. a′ is the major radius of the copy (`DCM2_copy_geometry::ellipse_major_radius(true)`, 0x43f9d0): the
    ///    cached radius of the ellipse, with the offset 1 of the copy for a state other than 0. a is slot 57 of the
    ///    ellipse, c its centre (slot 55), d the direction of the line (slot 52 with `true`, `true`), and q its base
    ///    point (slot 51). m = (q − c) × d. q′ is the cached base point of the line, with the transform of the copy for
    ///    a state other than 0, and m′ = (q′ − c) × d.
    /// 5. The result is `false` if |m′| > E and A > |a′/a − m′/m| (A at manager globals +96), else `true`.
    ///
    /// The line reads its direction, its base point, and the base point of the copy, in this order. Measured with
    /// `gdb` in the `wide` session 3046: T₁ and T₂ are the same translation (0, 0x3FA3EB56D4D4B600), thus step 1
    /// gives `true` (L is 4.3e-14).
    ///
    /// # Panics
    ///
    /// For the panics of the ellipse reads (a scale of a kind other than 0).
    fn ellipse_rigid_transform_applies(
        &self,
        partner: Id<GNode>,
        me: Id<GNode>,
        own: &Transform2d,
        rigid: &Transform2d,
    ) -> bool {
        let res = self.globals.resolutions;
        let tol_r = res.relative;
        if !own.am_i_offset_and_scale_only(tol_r, self.globals.linear_accuracy) {
            return true;
        }
        let view = self.bond_globals().view;
        let ellipse = self.bond_geometry(partner);
        let line = self.bond_geometry(me);
        let mut ellipse_copy = ellipse;
        ellipse_copy.copy = true;
        ellipse_copy.apply_transform(own, &view);
        let mut line_copy = line;
        line_copy.copy = true;
        line_copy.apply_transform(rigid, &view);
        let major = ellipse.ellipse_major_radius(&view, true);
        if major <= tol_r || major.is_nan() {
            return true;
        }
        let cached = ellipse_copy.ellipse_major_radius(&view, false);
        let copied = if view.state.0 != 0 {
            ellipse_copy.apply_offset_1_to(cached, &view)
        } else {
            cached
        };
        let centre = ellipse.ellipse_centre(&view, true);
        let d = line.line_direction(&view, true, true);
        let m = (line.line_base_point(&view) - centre).cross(d);
        let moved = (line_copy.line_base_point(&view) - centre).cross(d);
        !(moved.abs() > tol_r && res.angular > (copied / major - moved / m).abs())
    }

    /// `DCM2_g_node::perpendicular(a, b)` (0x48d0d0): `true` if the parallel class (+148) of `a` is not 0 and the sum
    /// of the two parallel classes is 0. O(1).
    ///
    /// `partition_parallels` (0x490130) in `prune_equivalent` writes the parallel classes. A line that is
    /// perpendicular to a line of the class c gets the class −c.
    pub(crate) fn perpendicular(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.g_nodes[a].classes[0];
        c != 0 && self.g_nodes[b].classes[0].wrapping_add(c) == 0
    }

    /// The propagation transform of two bonds: `set_propagation_transform(P, h1, h2)` (0x2f9580). The function
    /// writes `p`. O(n) bonds of the node (two calls of `support_propagation_transform`).
    ///
    /// 1. T1 and T2 start as the identity. r1 and r2 are the results of `support_propagation_transform(h, T, 2)`
    ///    for h1 and h2, in this order.
    /// 2. If the two partners are lines and `perpendicular`: the code writes `T1 ∘ T2` into T2 (0x2f9796), then `p`
    ///    becomes a copy of T1 (0x2f96b4). Thus the composition has no effect, and the code ignores r1 and r2.
    /// 3. Else: r1 only gives a copy of T1, r2 only a copy of T2, and both give `set_average(T1, T2, L, A, E, Lg)`.
    ///    With neither, `p` does not change.
    pub fn set_propagation_transform(&self, p: &mut Transform2d, h1: Id<Bond>, h2: Id<Bond>) {
        let mut t1 = Transform2d::IDENTITY;
        let mut t2 = Transform2d::IDENTITY;
        let r1 = self.support_propagation_transform(h1, &mut t1, 2);
        let r2 = self.support_propagation_transform(h2, &mut t2, 2);
        let (q1, q2) = (self.partner(h1), self.partner(h2));
        let r = self.globals.resolutions;
        let lines = self.geometry(q1).kind == GeometryKind::LINE && self.geometry(q2).kind == GeometryKind::LINE;
        if lines && self.perpendicular(q1, q2) {
            t1.compose_onto(&mut t2, r.angular, r.relative, false);
            p.copy_from(&t1);
            return;
        }
        match (r1, r2) {
            (true, false) => p.copy_from(&t1),
            (false, true) => p.copy_from(&t2),
            (true, true) => p.set_average(&t1, &t2, r.linear, r.relative, self.globals.linear_accuracy),
            (false, false) => {}
        }
    }

    /// The copy of the geometry that moves in a rigid compute: the constructor `DCM2_copy_geometry(g)` (0x5bc650).
    /// The result is a copy ([`BondGeometry::copy`]). The copy of a part child reads the child, thus it keeps
    /// [`BondGeometry::frustum`].
    ///
    /// The constructor copies the five transform slots of `g` (`DCM2_geometry::base_copy`, 0x5b1800). When the
    /// manager globals byte +19 ("use best code") is 0, `copy_transforms_from` then copies the slots of slot 114 of
    /// `g` (the original of a copy, else `g`), thus the same slots. With "use best code", the slots of `g` stay. The
    /// copy is a different object: the pointer compare of `DCM2_bond_data::identical_geom` (0x2bdd60) is `false`
    /// for it, thus it has no identity. Measured with `gdb` in the jiggled compute of the api seed 2627
    /// (`DCM_evaluate_partitions` with `DCM_LOCALISED_SOLVE`): `t_pp_pl_translate` reads the jiggled position of
    /// the point that moves, and its translation takes the point back onto its constraints.
    ///
    /// # Panics
    ///
    /// With "use best code", for an offset curve (the type bits 0xF0000): `set_original` (0x5bc2f0) makes a second
    /// copy of the original at +400, and the constructor sets identity slots that keep their offset 1 (task B.3).
    fn rigid_copy<'a>(&self, g: BondGeometry<'a>) -> BondGeometry<'a> {
        if !self.globals.use_best_code {
            return BondGeometry { copy: true, ..g };
        }
        assert!(
            g.kind.type_bit() & 0x000F_0000 == 0,
            "the copy of an offset curve with use best code (DCM2_copy_geometry, 0x5bc650, the second copy of \
             set_original) comes with task B.3"
        );
        BondGeometry {
            copy: true,
            identity: None,
            ..g
        }
    }

    /// Move a node with one bond as a rigid body: `DCM2_rigid_set_g_compute(h, root, prop, b4, T, null)`
    /// (0x2fa020, notes section 105.3). The construction writes T, and the caller applies it.
    ///
    /// The steps of the slice: load the bond, `value_t_status` (d node slot 96, 2 for a d node with no value node),
    /// the copy of the geometry, the propagation transform for a bond of one row, `compute(T)`, and the flag 0x1000.
    /// The original does not use `root`.
    ///
    /// # Panics
    ///
    /// For the patterns (type 81, task B.4). A bond of the type 48 to a midpoint star uses
    /// [`Self::midpoint_propagation_transform`], and the bond of an end uses [`Self::midpoint_end_transform`].
    pub fn rigid_set_g_compute(
        &mut self,
        h: Id<Bond>,
        root: i32,
        prop: bool,
        b4: bool,
        t: &mut Transform2d,
    ) -> TStatus {
        let _ = root;
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind.0 == 81 {
            return self.centroid_rigid_set_g_compute(h, t);
        }
        let w = self.load_into_bond_writes(h, true);
        let (mut b, ok) = self.load_written_into_bond(h, true, &w);
        if !ok {
            return TStatus::Failed;
        }
        let st = TStatus::Exact;
        let partner = self.partner(h);
        // Slot 112 (`a_midstar_node`) is true only for the star of a midpoint (0x5991f0).
        let midstar = self.g_nodes[partner]
            .star
            .as_ref()
            .is_some_and(|s| s.kind == super::star::StarKind::Midpoint);
        if let Some(g) = b.moving {
            // A partner of type 15 keeps the geometry, unless it is a midstar node.
            if self.geometry(partner).kind.0 != 15 || midstar {
                let copy = self.rigid_copy(g);
                b.load_geom(copy, false);
            }
        }
        if self.d_nodes[d].rows <= 1 && prop && !b4 && midstar {
            let mut p = Transform2d::IDENTITY;
            if b.kind.0 == 48 {
                self.midpoint_propagation_transform(partner, &mut p);
            } else {
                // The end form (0x2fa97a): a is the copy of the end (+0), b the centre (+48), and c the other end
                // (+8). The copy has bit 0 of the byte +372, thus the two transforms are copies of slot S(state).
                let slot = self.globals.apply_state.slot();
                let me = self.bonds[h].g_node;
                let other = self
                    .star_partner_of(partner, me)
                    .expect("an end of a midpoint star has a partner (slot 277)");
                let m = self.geometry(self.star_third_node(partner)).slots.slots[slot];
                let o = self.geometry(other).slots.slots[slot];
                self.midpoint_end_transform(&m, &o, &mut p);
            }
            let view = *b.view();
            if let Some(g) = b.moving.as_mut() {
                g.apply_transform(&p, &view);
            }
            p.compose_onto(t, view.angular, view.epsilon, false);
        } else if self.d_nodes[d].rows <= 1 && prop && !b4 && self.geometry(partner).type_bit & NOT_GEOMETRY_BITS == 0 {
            // A partner that is not a geometry and not a midpoint star (slot 112 gives `false`, decompiled line 222)
            // goes to LABEL_71: no propagation transform. The star partner of a SYMMETRY bond with 1 row after
            // `split_angular` of an end line (the seed 5070, COMSOL) takes this path.
            // The equal parameter form occurs only for a node that is not a point, with bit 0x40 of d node +296 and a
            // partner of the alias 3. Its loop finds a bond with `an_internal_equal_parameter_value` (0x40caa0): a d node
            // with a helper object (+288) and the type 46. A d node of the slice has no helper object, thus the loop
            // finds no bond, and the code continues with `support_propagation_transform`.
            let mut p = Transform2d::IDENTITY;
            if self.support_propagation_transform(h, &mut p, 1) {
                let view = *b.view();
                if let Some(g) = b.moving.as_mut() {
                    g.apply_transform(&p, &view);
                }
                p.compose_onto(t, view.angular, view.epsilon, false);
            }
        }
        let n = self.bonds[h].g_node;
        if self.geometry(n).kind == GeometryKind::LINEAR_PATTERN && self.d_nodes[d].kind == ConstraintKind::PARALLEL {
            Self::load_pattern_position_and_direction(&mut b);
        }
        let mut solver = GeometrySolver::new(vec![b]);
        // The solver `(1, null)` (0x58a880) writes the word 257 at +1656, and the function then writes `b4` into
        // +1657 (0x2fa065): the translation-only forms run only with `b4`. Measured with `gdb` in `wide_78_30`: the
        // TANGENT support of a NORMAL on an ellipse goes to `DCM2_t_l_pa` (0x78a1a0), not to `DCM2_t_l_pa_translate`.
        solver.translate_only = b4;
        let r = solver.compute(t);
        self.store_bond_help_parameters(h, solver.bonds[0].dimension);
        self.root_update_after_flag_0x1000(d);
        r.worse(st)
    }

    /// The step of `DCM2_rigid_set_g_compute` (0x2fa020) at LABEL_17 (0x2fa988 thru 0x2faa56) for a linear pattern
    /// (geometry type 16) with a PARALLEL d node (type 4). O(1).
    ///
    /// 1. p is the transform of the present state of the geometry that moves (`DCM2_geometry::transform`), applied
    ///    to (0, 0) with no tolerance (`DCM2_transform_2d::apply(DCM2_vec_2d *)`, 0xb18e00).
    /// 2. d is slot 172 of that geometry with `(true, true)`. For the copy, `DCM2_copy_geometry::direction`
    ///    (0x5bcff0).
    /// 3. `load_gm_direction(d)` and `load_gm_value(p, geometry of the node)`. Thus the bond has no geometry that
    ///    moves, and the construction (`DCM2_t_l_l_a` through `DCM2_t_l_pa_a`) reads the stored p and d.
    ///
    /// # Panics
    ///
    /// If the bond has no geometry that moves. The original reads a null pointer there.
    fn load_pattern_position_and_direction(b: &mut BondData<'_>) {
        let view = *b.view();
        let g = b.moving();
        let p = g.transform(&view).apply(Vec2::ZERO);
        let d = g.direction(&view);
        b.load_gm_direction(d);
        b.load_gm_value(p);
    }

    /// Move a node with two bonds as a rigid body: `DCM2_rigid_set_g_g_compute(h1, h2, root, prop, tr, T, null,
    /// again)` (0x2fad50, notes section 105.3).
    ///
    /// The solver gets the root at +1644 and `tr` at +1657. The propagation transform moves T and the two copies
    /// of the geometry. For two bonds of the effective type 0 (DISTANCE) with two partners (+8),
    /// `common_line_for_pp_pp_translate` (0x946750) can give a line for the third end (+48) of the two bonds. The
    /// π-flip guard acts only if partition +3280 is set, which the slice does not set.
    ///
    /// The port does the writes of the two loaders first ([`Self::load_into_bond_writes`], measured with `gdb` at
    /// 0x2fae16 and 0x2fae3f: the internal equal distances of `x2_comsol_mirror` and `x2_comsol_polygon`), then the
    /// two loads. The geometries that move become copies (`rigid_copy`): with "use best code" (the manager
    /// globals byte +19) the copies do not get the transforms of the geometries (`copy_transforms_from` of slot 114).
    ///
    /// # Panics
    ///
    /// For a point with two circle partners (task G.7), and if the first load fails after the writes of a second
    /// loader that writes: the original does not load the second bond then (task B.4, part r).
    pub fn rigid_set_g_g_compute(
        &mut self,
        h1: Id<Bond>,
        h2: Id<Bond>,
        root: i32,
        prop: bool,
        tr: bool,
        t: &mut Transform2d,
    ) -> TStatus {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let w1 = self.load_into_bond_writes(h1, true);
        let w2 = self.load_into_bond_writes(h2, true);
        let (mut b1, ok1) = self.load_written_into_bond(h1, true, &w1);
        if !ok1 {
            assert!(
                !self.loader_writes(d2),
                "the writes of the second loader of DCM2_rigid_set_g_g_compute (0x2fad50) before a failed first load \
                 come with task B.4 (part r)"
            );
            return TStatus::Failed;
        }
        let (mut b2, ok2) = self.load_written_into_bond(h2, true, &w2);
        if !ok2 {
            return TStatus::Failed;
        }
        let st = TStatus::Exact.worse(TStatus::Exact);
        for b in [&mut b1, &mut b2] {
            let g = b.moving.expect("a loaded bond has the geometry of its node");
            b.load_geom(self.rigid_copy(g), false);
        }
        let (p1, p2) = (self.partner(h1), self.partner(h2));
        let pk = |n: Id<GNode>| self.geometry(n).kind;
        let midstar = self.d_nodes[d1].kind.0 == 47 || self.d_nodes[d2].kind.0 == 47;
        if ((pk(p1).0 != 15 && pk(p2).0 != 15) || midstar) && !tr && prop {
            let mut p = Transform2d::IDENTITY;
            self.set_propagation_transform(&mut p, h1, h2);
            let view = *b1.view();
            p.compose_onto(t, view.angular, view.epsilon, false);
            for b in [&mut b1, &mut b2] {
                if let Some(g) = b.moving.as_mut() {
                    g.apply_transform(&p, &view);
                }
            }
        }
        if b1.effective_type() == ConstraintKind::DISTANCE
            && b2.effective_type() == ConstraintKind::DISTANCE
            && b1.fixed.is_some()
            && b2.fixed.is_some()
        {
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            if self.common_line_entry(g1, g2, p1, p2) {
                let (function, address) = ("DCM2_rigid_set_g_g_compute", 0x2f_ad50);
                let b = [b1, b2].map(|b| b.detached(function, address, "B.3"));
                [b1, b2] = self.load_common_line([h1, h2], b, function, address);
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.root = root;
        solver.translate_only = tr;
        let r = solver.compute(t);
        // The bonds of the original point to the dimension data of the d nodes (+16). Thus the help parameters that a
        // construction writes (`DCM2_dm_set_help_parameter` in `DCM2_t_pp_ppa`) go to the d nodes.
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_help_parameters(h1, data1);
        self.store_bond_help_parameters(h2, data2);
        for d in [d1, d2] {
            self.root_update_after_flag_0x1000(d);
        }
        r.worse(st)
    }

    /// The compute of one bond: `DCM2_g_g_compute(h, prop, b)` (0x5613d0, notes section 105.3).
    ///
    /// 1. With bit 0 of d node +296 (a coincidence of two points or two lines): the geometry solver
    ///    `(1, geometry)` loads the bond and runs `compute()`. The geometry of the solver is the geometry of the
    ///    node, thus a construction that writes the geometry writes the node. The solver gets the inversion words
    ///    (+376) of the node and of its partner, and the node gets the first word back
    ///    ([`GeometrySolver::circle_inversions`], which `DCM2_c_circle_circle` changes).
    /// 2. An offset node (slot 12 of the node data) uses the solver too. A plain node is not one.
    /// 3. Else the rigid path: no propagation for `DIRECTED_DISTANCE` (43) and `CONCENTRIC` (2), then
    ///    `DCM2_rigid_set_g_compute`, and slot 236 applies T on a success.
    pub fn g_g_compute(&mut self, h: Id<Bond>, prop: bool, b: bool) -> TStatus {
        let _ = b;
        let d = self.bonds[h].d_node;
        let n = self.bonds[h].g_node;
        if self.d_nodes[d].flags & 1 != 0 {
            return self.g_g_compute_with_solver(h, None);
        }
        if self.g_nodes[n].offset_parent.is_some() {
            // Slot 12 of `DCM2_offset_g_node_data` is not the base `offset_node` (0x2813e0) and gives `true`. The
            // solver gets the root number of the node (+1644).
            let root = self.g_nodes[n].root_number;
            return self.g_g_compute_with_solver(h, Some(root));
        }
        let kind = self.d_nodes[d].kind;
        let prop = prop && kind != ConstraintKind::DIRECTED_DISTANCE && kind != ConstraintKind::CONCENTRIC;
        let mut t = Transform2d::IDENTITY;
        let root = self.g_nodes[n].root_number;
        let r = self.rigid_set_g_compute(h, root, prop, false, &mut t);
        if r != TStatus::Failed {
            self.transform_geometry(n, &t);
        }
        r
    }

    /// The solver paths of `DCM2_g_g_compute` (0x5613d0): the geometry solver `(1, geometry)` loads the bond (slot 326
    /// of the d node with `(solver, h, 0, 1)`) and runs `compute()`. The geometry of the solver is the geometry of the
    /// node, thus a construction that writes the geometry writes the node. `root` is the root number that the offset
    /// path writes to +1644. O(1), plus the construction.
    ///
    /// The solver gets the inversion words (+376) of the node and of its partner, and the node gets the first word back
    /// ([`GeometrySolver::circle_inversions`], which `DCM2_c_circle_circle` changes). The help parameters of the bond
    /// go back to the d node.
    fn g_g_compute_with_solver(&mut self, h: Id<Bond>, root: Option<i32>) -> TStatus {
        let n = self.bonds[h].g_node;
        // The original ignores the result of the loader in this path.
        let w = self.load_into_bond_writes(h, true);
        let (bond, _) = self.load_written_into_bond(h, true, &w);
        let mut solver = GeometrySolver::new(vec![bond]);
        solver.geometry = SolverGeometry::Moving;
        if let Some(root) = root {
            solver.root = root;
        }
        let partner = self.partner(h);
        solver.circle_inversions = Some([n, partner].map(|g| self.geometry(g).inversion_376));
        let r = solver.compute_geometry();
        let (slots, dimension) = (solver.bonds[0].moving.map(|g| g.slots), solver.bonds[0].dimension);
        let word = solver.circle_inversions.map(|[word, _]| word);
        if let Some(slots) = slots {
            self.geometry_mut(n).slots = slots;
        }
        if let Some(word) = word {
            self.geometry_mut(n).inversion_376 = word;
        }
        self.store_bond_help_parameters(h, dimension);
        r
    }

    /// The compute of two bonds: `DCM2_g_g_g_compute(h1, h2, prop, b)` (0x5619a0). O(n) in the bonds of the node,
    /// with the construction.
    ///
    /// `compute_root` gives b = !`a_variable_circle(n)`, with n the node of `h1`:
    ///
    /// 1. An ellipse: [`Self::ellipse_set_g_g_compute`] with the root number of n. A result that is not `Failed`
    ///    gives `DCM2_gm_transform(T, geometry)`. A `Failed` result is the result.
    /// 2. A variable circle, and the rows of the two d nodes add to the freedoms of n (+136): the average
    ///    propagation transform (with `prop`), then `var_circ_compute` of the CONCENTRIC bond
    ///    (the function `variable_circle_g_g_g_compute` of `compute/variable_circle.rs`). This step applies no
    ///    transform after it.
    /// 3. With b, or for a node that is not a variable circle:
    ///    `DCM2_rigid_set_g_g_compute(h1, h2, root_number, prop, false, T, null, false)`.
    /// 4. Else [`Self::variable_circle_set_g_g_compute`]`(n, h1, h2, root_number, prop, T)`. A failure with a curve
    ///    partner (the type 3) goes to the subdiagram (0x561bd4), and a failure with no curve partner gives `Failed`.
    ///
    /// After a success of the steps 3 and 4, `DCM2_gm_transform(T, geometry)`.
    ///
    /// # Panics
    ///
    /// As [`Self::ellipse_set_g_g_compute`], for the subdiagram of the step 4 (task B.3), as
    /// [`Self::variable_circle_set_g_g_compute`], and in the step 2 for the root flips of `var_circ_compute`
    /// (task G.7) and the branches of `DCM2_t_c_cp_1d` that the port does not have.
    pub fn g_g_g_compute(&mut self, h1: Id<Bond>, h2: Id<Bond>, prop: bool, b: bool) -> TStatus {
        let n = self.bonds[h1].g_node;
        if self.geometry(n).kind == GeometryKind::ELLIPSE {
            let mut t = Transform2d::IDENTITY;
            let root = self.g_nodes[n].root_number;
            let r = self.ellipse_set_g_g_compute(n, h1, h2, root, prop, &mut t);
            if r != TStatus::Failed {
                self.gm_transform(n, &t);
            }
            return r;
        }
        let variable = self.a_variable_circle(n);
        let rows = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].rows;
        if variable && u32::try_from(rows(h1) + rows(h2)).ok() == Some(self.g_nodes[n].freedoms) {
            return self.variable_circle_g_g_g_compute(n, h1, h2, prop);
        }
        if !b && variable {
            let mut t = Transform2d::IDENTITY;
            let root = self.g_nodes[n].root_number;
            let r = self.variable_circle_set_g_g_compute(n, h1, h2, root, prop, &mut t);
            if r == TStatus::Failed {
                let curve = |h: Id<Bond>| self.geometry(self.partner(h)).kind == GeometryKind(3);
                if curve(h1) || curve(h2) {
                    not_ported(
                        "the subdiagram of a failed variable circle compute with a curve partner",
                        0x56_1bd4,
                        "B.3",
                    );
                }
                // 0x561dd7: the original gives 0 and does not move the circle. Measured in the CAD seed 11836: the
                // status 0 of `DCM2_t_c_pl` (a v32 that is not a valid radius).
                return TStatus::Failed;
            }
            self.gm_transform(n, &t);
            return r;
        }
        let mut t = Transform2d::IDENTITY;
        let root = self.g_nodes[n].root_number;
        let r = self.rigid_set_g_g_compute(h1, h2, root, prop, false, &mut t);
        if r != TStatus::Failed {
            self.gm_transform(n, &t);
        }
        r
    }

    /// The compute of a node from its active supports: `DCM2_g_node::compute_root(supports, prop, T)` (slot 40,
    /// 0x8fe870, notes section 53). O(n) supports.
    ///
    /// Each support with no bit 1 in d node +296 adds the t status of its partner to the status of the supports.
    /// A support of a positioning type goes to the list of the dispatch. A fifth one gives 0 with no
    /// `adjust_compute`. The dispatch counts are 1 (`DCM2_g_g_compute`) and 2 (`DCM2_g_g_g_compute`). The result is
    /// the worse of the dispatch and the status of the supports. Three positioning bonds go to `DCM2_g_g_g_g_compute`
    /// ([`Self::g_g_g_g_compute`]).
    ///
    /// `adjust_compute` (0x266750) moves a node to a pattern centre. A plain node has no pattern.
    ///
    /// An EQUAL_RADIUS (12) support is not a positioning support: `equal_radius_support` sets the radius,
    /// and its status goes into the worse status of the radii (v9).
    ///
    /// With no positioning support, a regenerated parametric ([`Self::a_regenerated_parametric`] with `false`) gives
    /// `Exact` if `regenerate_during_compute(true, false)` (0x8fd980, refer to [`super::spline_shape`]) is `true`,
    /// else `Failed`.
    ///
    /// # Panics
    ///
    /// For the radius types 44, 45, and 75 (task B.3), the type 71 (task B.3), for four positioning bonds
    /// (`DCM2_5g_compute`, 0x561800, task G.7), and where [`Self::g_g_g_g_compute`] panics.
    pub fn compute_root(&mut self, g: Id<GNode>, supports: &[Id<Bond>], prop: bool) -> TStatus {
        let not_variable_circle = !self.a_variable_circle(g);
        let mut partners = TStatus::Exact;
        // v9 of the decompiled text: the worse status of the radius supports.
        let mut radii = TStatus::Exact;
        let mut positioning: Vec<Id<Bond>> = Vec::with_capacity(4);
        for &h in supports {
            let d = &self.d_nodes[self.bonds[h].d_node];
            if d.flags & 2 != 0 {
                continue;
            }
            let kind = d.kind.0;
            match kind {
                12 => {
                    let partner = self.partner(h);
                    radii = self.equal_radius_support(g, partner).worse(radii);
                    partners = partners.worse(self.t_status(partner));
                    continue;
                }
                44 | 45 | 75 => not_ported("the radius types of compute_root", 0x8f_e870, "B.3"),
                71 => not_ported("compute_from_t_value of compute_root", 0x8f_e870, "B.3"),
                _ => {}
            }
            // An unsigned compare of `type − 15` with 0x33, then a bit test of the mask.
            let index = kind.wrapping_sub(15) as u32;
            let excluded = index <= 0x33 && (POSITIONING_MASK >> index) & 1 == 0;
            if !excluded {
                if positioning.len() > 3 {
                    return TStatus::Failed;
                }
                positioning.push(h);
            }
            partners = partners.worse(self.t_status(self.partner(h)));
        }
        let supports_status = partners.worse(radii);
        if positioning.len() > 2 && self.g_nodes[g].resolvable_type == 31 {
            return TStatus::Failed;
        }
        let r = match positioning[..] {
            // LABEL_36: a regenerated parametric gives 2 × `regenerate_during_compute(true, false)`.
            [] if self.a_regenerated_parametric(g, false) => {
                if self.regenerate_during_compute(g, true, false) {
                    TStatus::Exact
                } else {
                    TStatus::Failed
                }
            }
            [] => TStatus::Exact,
            [h] => self.g_g_compute(h, prop, not_variable_circle),
            [h1, h2] => self.g_g_g_compute(h1, h2, prop, not_variable_circle),
            [h1, h2, h3] => self.g_g_g_g_compute([h1, h2, h3], prop),
            _ => not_ported("DCM2_5g_compute", 0x56_1800, "G.7"),
        };
        r.worse(supports_status)
    }

    /// `DCM2_g_node::the_internal_compute_method(prop, null)` (0x8fdcb0): the `DCM2_computer` loop.
    ///
    /// The computer takes the supports of slot 38 in their order. A support with no associated inequality
    /// ([`Self::bond_has_associated_inequality`]) is active. With no such support, the loop calls `compute_root` one
    /// time, and `activate_unsatisfied_inequalities` finds no inactive support. Else [`Self::computer_loop`].
    /// Measured with `gdb` in the ineq session 3161: the loop measures the DISTANCE variable at its minimum, and its
    /// `update_value` (0x2fd9e0) writes the bound into the variable after the jiggled compute.
    pub fn the_internal_compute_method(&mut self, g: Id<GNode>, prop: bool) -> TStatus {
        let supports = self.support_h_nodes(g);
        if supports.iter().any(|&h| self.bond_has_associated_inequality(h)) {
            return self.computer_loop(g, &supports, prop);
        }
        self.roots_set_current(g, &supports);
        self.compute_root(g, &supports, prop)
    }

    /// The compute of a plain node: `DCM2_g_node::compute(DCM2_compute_args *)` (slot 185, 0x8fdd60, notes section
    /// 105.1). The result is `true` for a success.
    ///
    /// Slot 185 of a chain g node is `DCM2_chain_g_node::compute` (0x2d7810, `chain_compute`), and of a variable g
    /// node `DCM2_variable_g_node::compute` (0xb7ea90, `variable_compute`).
    ///
    /// The steps of the slice:
    ///
    /// 1. If the byte +3 of the arguments (`status_only`) is 0: `restore_subgraphs` (slot 187,
    ///    [`Self::restore_subgraphs`]). Only an internal equal distance can change a bond there.
    /// 2. A node that is not `RESOLVED`, or with the root −1, gives `true`.
    /// 3. A fixed or frozen node (+140 ≤ 1) that is not a regenerated parametric ([`Self::a_regenerated_parametric`]
    ///    with `false`) does not move. With "use best code", `restore_graph` runs first. A fixed or frozen
    ///    regenerated parametric continues to the compute (0x8fde9a). `gdb` measured the CAD model of the seed 33567:
    ///    the `re_evaluate` after `DCM_freeze` of the original of a split spline calls `regenerate_during_compute`
    ///    of the frozen original, then of its split child.
    /// 4. The test of two parallel lines needs `position_only_partner` (slot 59) of the partner to be this node:
    ///    refer to [`Self::parallel_line_pair_compute`].
    /// 5. `apply_internal` (slot 188) gives 2 for a point or a line. A circle takes the value of its radius node
    ///    (`apply_circle_internal`), and an ellipse the values of its radius nodes (`apply_ellipse_internals`). Then
    ///    the `DCM2_computer` loop.
    /// 6. `unacceptable_geometry_solution` (slot 76) needs conic node data. The result is the worse status.
    /// 7. Status only: the result with no write. A failure: the solve status 8 (module `solve_statuses`) and the
    ///    scaling bonds (the counts of the global data +104 thru +112 are 0 in the slice). Then `set_worst_t_status`.
    /// 8. A success: `restore_graph`. The type-17 pass needs the global data +80, which is 0 in the slice.
    ///
    /// # Panics
    ///
    /// For the open paths of a circle and an ellipse (task G.7), and for the incremental marks of the types 4 to 6
    /// (task K.5).
    pub fn g_node_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        // Slot 185 of a hub is `DCM2_pgm_loop_hub_g_node::compute` (0x840fb0).
        if self.g_nodes[g].pgm_hub.is_some() {
            return self.hub_compute(g);
        }
        if self.g_nodes[g].chain.is_some() {
            return self.chain_compute(g, args);
        }
        if self.curve_length_solve_d_node(g).is_some() {
            // Slot 185 of a curve length solve object (0x2f3b80).
            return self.curve_length_solve_compute(g, args);
        }
        if self.g_nodes[g].variable.is_some() {
            return self.variable_compute(g);
        }
        if self.is_public_variable(g) {
            return self.public_variable_compute(g, args);
        }
        // Slot 185 of an equal size is `DCM2_equal_scalar::compute` (0x4826d0), and of a `DCM2_equal_para`
        // `DCM2_equal_para::compute` (0x488070).
        if let Some(es) = self.g_nodes[g].equal_size.as_deref()
            && es.kind == super::equal_distance::EqualSizeKind::Para
        {
            return self.equal_para_compute(g, args);
        }
        if self.g_nodes[g].equal_size.is_some() {
            return self.equal_scalar_compute(g, args);
        }
        // Slot 185 of a `DCM2_resolved_set` is its own compute (0x913370).
        if self.g_nodes[g].set.is_some() {
            return self.resolved_set_compute(g, args);
        }
        // Slot 185 of a set g node of the application (0x963ca0, 0x737a20, 0x275f70).
        if self.is_app_set(g) {
            return self.set_compute(g, args);
        }
        // Slot 185 of a `DCM2_d_scalable_g_node` is `DCM2_scalable_g_node::compute` (0x360a60).
        if self.g_nodes[g].scalable.is_some() {
            return self.scalable_compute(g, args);
        }
        // Slot 185 of a `DCM2_affine_g_node` is its own compute (0x360d00).
        if self.g_nodes[g].affine.is_some() {
            return self.affine_compute(g, args);
        }
        // Slot 185 of a 2D pattern node (0x7a9080) and of a 2D pattern star (0x7a5bc0).
        if let Some(done) = self.pattern_2d_compute(g, args) {
            return done;
        }
        // Slot 185 of a relative transform node (`DCM2_relative_transform_node::compute`, 0x94b8c0) gives 1 and changes
        // nothing.
        if self.g_nodes[g].relative_transform.is_some() {
            return true;
        }
        // Slot 185 of a star g node is `DCM2_star_node::compute` (0x9ccd40).
        if self.g_nodes[g].star.is_some() {
            return self.star_compute(g);
        }
        // Slot 185 of a `DCM2_symmetric_pair` is its own compute (0xae4080).
        if self.g_nodes[g].symmetric_pair.is_some() {
            return self.symmetric_pair_compute(g, args);
        }
        // Slot 185 of a `DCM2_equally_local_pair` is its own compute (0x47f340).
        if self.g_nodes[g].equally_local_pair.is_some() {
            return self.equally_local_pair_compute(g, args);
        }
        // Slot 185 of a `DCM2_ladder_resolved_set` is its own compute (0xae5290).
        if self.g_nodes[g].ladder_set.is_some() {
            return self.ladder_set_compute(g, args);
        }
        // Slot 185 of a pattern node is `DCM2_pattern_node::compute` (0x79def0).
        if self.g_nodes[g].pattern.is_some() {
            return self.pattern_node_compute(g, args);
        }
        // Slot 185 of a split marker is `DCM2_split_marker_g_node::compute` (0x9b0740).
        if self.is_split_marker(g) {
            return self.split_marker_compute(g, args);
        }
        // Slot 185 of an instance marker is `DCM2_instance_marker::compute` (0x6554c0).
        if self.is_instance_marker(g) {
            return self.instance_marker_compute(g, args);
        }
        // Slot 185 of a radius freedom is `DCM2_radius_freedom::compute` (0x93f820).
        if self.is_radius_freedom(g) {
            return self.radius_freedom_compute(g);
        }
        if !args.status_only {
            self.restore_subgraphs(g);
        }
        if self.s_status(g) != RESOLVED || self.g_nodes[g].root_number == -1 {
            return true;
        }
        let before = self.geometry_transform(g);
        if self.g_nodes[g].fixed.0 as u32 <= 1 && !self.a_regenerated_parametric(g, false) {
            if self.globals.use_best_code {
                self.restore_graph(g);
            }
            return true;
        }
        if let Some(done) = self.parallel_line_pair_compute(g, args) {
            return done;
        }
        let s0 = match self.geometry(g).kind {
            GeometryKind::CIRCLE => self.apply_circle_internal(g),
            GeometryKind::ELLIPSE => self.apply_ellipse_internals(g),
            _ => TStatus::Exact,
        };
        let t = self
            .the_internal_compute_method(g, args.transform_propagation)
            .worse(s0);
        if args.status_only {
            return t != TStatus::Failed;
        }
        // The solve status 8 of the g2 globals of the node (+56, its +256): a failure in the apply states 2, 5 to 9,
        // 12, and 13 (`CSWTCH_180` at 0xba4070, and the states 7 to 9). The g2 globals of the node are the active g2
        // globals.
        if t == TStatus::Failed && matches!(self.globals.apply_state.0, 2 | 5..=9 | 12 | 13) {
            self.statuses_of(self.g2_owner)
                .increment(super::solve_statuses::Stat::JigComputeFails, 1);
        }
        self.set_worst_t_status(g, t);
        if t == TStatus::Failed {
            return false;
        }
        self.restore_graph(g);
        if args.incremental {
            self.compute_incremental_mark(g, &before);
        }
        true
    }

    /// The transform of the geometry of a node in the present state: `DCM2_geometry::transform` (0x5b4480).
    pub(crate) fn geometry_transform(&self, g: Id<GNode>) -> Transform2d {
        let r = &self.globals.resolutions;
        self.geometry(g)
            .slots
            .read(self.globals.apply_state, r.angular, r.relative)
    }

    /// The incremental marks of `DCM2_g_node::compute` (0x8fdd60, the decompiled lines 343 thru 448) after a
    /// successful compute with the incremental argument. O(b) in the bonds of the node, plus the conditions of the
    /// splines of a point.
    ///
    /// 1. The types 4 to 6: slot 28 (`idim_sys`) gives the partition, and `DCM2_idimension_system::
    ///    invalidate_incremental` (0x659c40) writes 4 into its incremental status (+2816).
    /// 2. A point (the type 0): `store_all_active(COINCIDENT)` (0x5ea880, [`Self::store_active_bonds_of_kind`]) puts
    ///    the active COINCIDENT bonds, also of the identicals, onto a stack. Each
    ///    bond to a spline (the type 5) gives slot 58 of the node data of the spline, then slot 60
    ///    ([`Self::is_an_interpolation_point`]) with the point. A result of `true` gives
    ///    [`Self::mark_interpolation_points_incremental`] of the spline.
    /// 3. The node gets [`Self::mark_incremental`] unless the transforms before and after the compute are the
    ///    identity with offsets (`am_i_offset_identity` with E and the incremental accuracy, g2 globals +96) and the
    ///    geometry is not internal (slot 55, `system(false)`). In that case, the walk of the bond count (+16 of the
    ///    list +168) from the head: a bond of the type 15 or 24 with the other g node as the dependee of its d node
    ///    (`DCM2_d_node::dependee`, 0x7952b0), and the bit 0 of +488 of that dependee, marks the node.
    ///
    /// `gdb` measured `b3_comsol_spline` (the step 30) and the CAD model of the seed 100: `invalidate_incremental` of
    /// the spline (+2816 goes from 0 to 4), then `mark_incremental` of the spline, and no
    /// `mark_interpolation_points_incremental` (0x990530).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::is_an_interpolation_point`] and [`Self::mark_incremental`].
    fn compute_incremental_mark(&mut self, g: Id<GNode>, before: &Transform2d) {
        let kind = self.geometry(g).kind.0;
        if (4..=6).contains(&kind) {
            let p = self.partition_of(g);
            self.partitions[p].incremental_status = 4;
        } else if kind == 0 {
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
            for h in coincidents {
                let partner = self.other_node(h);
                if self.geometry(partner).kind == GeometryKind::SPLINE && self.is_an_interpolation_point(partner, g) {
                    self.mark_interpolation_points_incremental(partner);
                }
            }
        }
        let after = self.geometry_transform(g);
        let (epsilon, accuracy) = (self.globals.resolutions.relative, self.globals.incremental_accuracy);
        let still = after.am_i_offset_identity(epsilon, accuracy)
            && before.am_i_offset_identity(epsilon, accuracy)
            && !self.geometry(g).internal;
        if !still {
            self.mark_incremental(g);
            return;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let marked_dependee = bonds.iter().any(|&h| {
            let node = &self.d_nodes[self.bonds[h].d_node];
            if !matches!(node.kind.0, 15 | 24) {
                return false;
            }
            let other = self.other_node(h);
            other == self.other_node(node.bonds[0]) && self.g_nodes[other].flags & G_INCREMENTAL != 0
        });
        if marked_dependee {
            self.mark_incremental(g);
        }
    }

    /// `DCM2_g_node_util::use_transform_propagation(node)` (0x608d30): `propagate_transforms` of the partition, not
    /// dragged, and no bit 5 in +488.
    ///
    /// `propagate_transforms` (0x638720) is true for the modes 1 to 3 when the manager globals byte +241 is 0. The
    /// slice never sets that byte. `being_dragged_directly(false)` (0x42ecb0) is true for a drag status that is not 0.
    #[must_use]
    pub fn use_transform_propagation(&self, p: Id<Partition>, g: Id<GNode>) -> bool {
        let propagate = matches!(self.partitions[p].mode, 1..=3);
        propagate && self.drag_status(g) == 0 && self.g_nodes[g].flags & 0x20 == 0
    }

    /// `DCM2_idimension_system::try_last_chance(node, normal, prop, incremental)` (0x64ab50, notes section 59.1).
    ///
    /// The gates, from the disassembly (0x64ab61 thru 0x64ac79). Each gate that fails gives `false`:
    ///
    /// 1. The byte +2721 is set. The constructor writes 1.
    /// 2. Manager slot 21 (`configuring_state`) is the base function, thus the manager is not configuring. A manager
    ///    that is configuring goes to the last chance with no other gate. The port has only the base manager.
    /// 3. The last command (+2800) is not 8 or 9.
    /// 4. Option 10030 (`FSOLVE_NON_ALGEBRAIC`) is on.
    /// 5. `unresolved_list` (+80) is empty.
    /// 6. For the last commands 3 and 5 (a drag): option 10080 (`last_chance_solve_drag`). For the other commands: a
    ///    pass that is not normal, or option 10070 (`last_chance_solve_eval`).
    ///
    /// When all the gates pass, a `DCM2_last_chance_subdiag` runs `execute(normal, prop, incremental, true)`
    /// ([`Self::last_chance_execute`]). The code 0 gives `true`, the code 2 gives `true` and clears +2721, and the
    /// code 3 gives `false` and clears +2721. After the code 1, a set byte gives `false`, and else a second
    /// subdiagram runs `execute(…, false)`. A code that is not 0 from it clears +2721, and only the code 3 gives
    /// `false`.
    fn try_last_chance(&mut self, p: Id<Partition>, g: Id<GNode>, flags: [bool; 3]) -> bool {
        /// `FRESOLVE_NOT_CONSISTENT_EVAL`
        const SOLVE_EVAL: i32 = 10070;
        /// `FRESOLVE_NOT_CONSISTENT_DRAG`
        const SOLVE_DRAG: i32 = 10080;
        let [normal, prop, incremental] = flags;
        let partition = &self.partitions[p];
        let options = &self.globals.options;
        if !partition.walked
            || matches!(partition.last_command, 8 | 9)
            || !options.flag(crate::options::keys::SOLVE_NON_ALGEBRAIC)
            || !self.g_lists[partition.unresolved].is_empty()
        {
            return false;
        }
        let solve = if matches!(partition.last_command, 3 | 5) {
            options.flag(SOLVE_DRAG)
        } else {
            !normal || options.flag(SOLVE_EVAL)
        };
        if !solve {
            return false;
        }
        let mut result = crate::numeric::last_chance::LcReturn::default();
        self.last_chance_execute(p, g, [normal, prop, incremental, true], &mut result);
        match result.code {
            0 => return true,
            3 => {
                self.partitions[p].walked = false;
                return false;
            }
            2 => {
                self.partitions[p].walked = false;
                return true;
            }
            _ => {}
        }
        if result.stop {
            return false;
        }
        self.last_chance_execute(p, g, [normal, prop, incremental, false], &mut result);
        if result.code != 0 {
            self.partitions[p].walked = false;
            return result.code != 3;
        }
        true
    }

    /// Compute one node of the walk: `DCM2_idimension_system::compute_node(node, normal, incremental, status_only)`
    /// (0x64adb0).
    ///
    /// The arguments are byte 0 `normal`, byte 1 `use_transform_propagation`, byte 2 `incremental`, and byte 3 0.
    /// After the compute, bit 2 of +488 becomes set if the status before the compute is not 1 and the state is
    /// 2, 5, 6, 7, 8, 9, 12, or 13 (`CSWTCH_2262` at 0xb9ad68, the same bytes as `CSWTCH_1670`). Bit 6 becomes
    /// clear. Bit 19 makes the node fail.
    ///
    /// A success calls slot 80 and then the abort test: an abort makes the result `false`. A failure tries the last
    /// chance (with an abort test first) when bit 20 of +488 is clear. Then a status-only call writes `UNDER_DEF`,
    /// the jiggled pass writes `NOT_CONSISTENT_UNKNOWN`, and the normal pass calls `set_uncomputed_statuses` with the
    /// partition byte +2786 (the decompiled line 92). `rigid_scalable_conic_status_correction` (slot 105, 0x283440) of a plain node
    /// has no body.
    pub fn compute_node(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        normal: bool,
        incremental: bool,
        status_only: bool,
    ) -> bool {
        let args = ComputeArgs {
            normal_pass: normal,
            transform_propagation: self.use_transform_propagation(p, g),
            incremental,
            status_only: false,
        };
        let before = self.s_status(g);
        // Slot 1 of the node: `DCM2_numerical_g_node::compute` (0x35ed80) for a numeric node, and
        // `DCM2_part_od_sub_g_node::compute` (0x35e0f0) for a partly over-defined node.
        let ok = if self.g_nodes[g].subdiagram.is_some() {
            self.numerical_g_node_compute(p, g, &args)
        } else if self.g_nodes[g].part_od.is_some() {
            self.part_od_compute(g, &args)
        } else {
            self.g_node_compute(g, &args)
        };
        let state = self.globals.apply_state;
        let mut flags = self.g_nodes[g].flags;
        if before != FIXED && (state.slot() == 2 || matches!(state.0, 7..=9)) {
            flags |= 4;
        }
        self.g_nodes[g].flags = flags & !0x40;
        let mut success = ok && flags & 0x8_0000 == 0;
        if !success && flags & 0x10_0000 == 0 {
            if self.user_abort(false) {
                return false;
            }
            success = self.try_last_chance(p, g, [normal, args.transform_propagation, incremental]);
        }
        if success {
            self.g_dynamic_root_update(g);
            return !self.user_abort(false);
        }
        if status_only {
            self.set_g_status(g, UNDER_DEF);
        } else if normal {
            let last = self.partitions[p].jiggle_mode;
            self.set_uncomputed_statuses(g, last);
        } else {
            self.set_g_status(g, NOT_CONSISTENT_UNKNOWN);
        }
        false
    }

    /// The walk: `DCM2_idimension_system::do_the_compute(jiggled, incremental)` (0x64aff0). O(n) nodes.
    ///
    /// The walk starts at the head of `resolved_list` and follows the next pointers until it is at the head again.
    /// Before each node, it does the abort test. A node that fails makes +2813 0, and the walk continues. A node
    /// that succeeds gets the flag of a `DCM2_auto_reset_flag` (+3112, [`Partition::computed`]), which the destructor
    /// clears at the end. `computed_already` (0x603ad0) reads it in the last chance. At the end, +2721 becomes 1,
    /// also after an abort.
    ///
    /// First, `passify_transient_bonds` on the resolved list ([`Self::passify_transient_bonds_of_list`]). At the end,
    /// also after an abort, `store_conic_and_spline_positions_list` on the three g lists if the global data has a
    /// spline or a conic ([`Self::store_conic_and_spline_positions`], measured in the CAD model of the seed 11172).
    fn do_the_compute(&mut self, p: Id<Partition>, jiggled: bool, incremental: bool) -> bool {
        let list = self.partitions[p].resolved;
        self.partitions[p].computed = Some(std::collections::BTreeSet::new());
        self.passify_transient_bonds_of_list(list);
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        let mut complete = true;
        for g in nodes {
            if self.user_abort(false) {
                complete = false;
                break;
            }
            if self.compute_node(p, g, !jiggled, incremental, false) {
                self.mark_computed(p, g, true);
            } else {
                self.partitions[p].compute_complete = false;
            }
        }
        self.partitions[p].walked = true;
        self.store_conic_and_spline_positions(p);
        self.partitions[p].computed = None;
        complete
    }

    /// The flag of the computed nodes (+3112 of the partition, [`Partition::computed`]) on `g` (`set` is `true`) or
    /// off `g`. Out of the walks that make the flag, the original reads null; the port then does nothing. O(log n).
    pub(crate) fn mark_computed(&mut self, p: Id<Partition>, g: Id<GNode>, set: bool) {
        if let Some(computed) = self.partitions[p].computed.as_mut() {
            if set {
                computed.insert(g);
            } else {
                computed.remove(&g);
            }
        }
    }

    /// Reset the geometry of a node for a compute: `DCM2_g_node::reset_geometry_for_compute` (0x5918a0).
    ///
    /// The t status of the state becomes 2. For a geometry with no type bit of 0xA703800, geometry slot 29
    /// (`DCM2_geometry::reset_for_compute`, 0x5b4eb0, [`crate::model::view::TransformSlots::reset_for_compute`])
    /// runs, then `apply_pgm_pre_transform`. That function changes a geometry only with a PGM pre transform, and the
    /// slice has none.
    ///
    /// In the state 4, slot 1 becomes the inverse of slot 0. Thus the read of the state 4 (slot 0 ∘ slot 1) starts
    /// at the identity, and slot 0 keeps the transform of the last solve. In the states 5, 6, 8, 9, 12, and 13, the
    /// slot of the state becomes a copy of slot 0. Thus the jiggled pass starts from the solved transform.
    ///
    /// A variable g node (a public variable or the variable of a chain) has its own slot 243, and the winding angle g
    /// node of an arc length adds a step to it ([`Self::arc_length_angle_reset_for_compute`]). An equal size (slot
    /// 243, 0x4800a0) resets the transforms of its scalar freedom
    /// ([`crate::model::scalar_freedom::reset_for_compute`]), then its t status becomes 2.
    ///
    /// The directed identity of a uni- or a bi-scalable set asks for the scale direction
    /// ([`Self::aniso_set_direction`]) only at the point where the original calls the slot 77 or 78.
    pub(crate) fn reset_geometry_for_compute(&mut self, g: Id<GNode>) {
        if self.is_variable_g(g) {
            self.variable_g_reset_for_compute(g);
            self.arc_length_angle_reset_for_compute(g);
            return;
        }
        let state = self.globals.apply_state;
        let k = state.slot();
        let r = self.globals.resolutions;
        let undone = self.globals.prepare_undone;
        let node = &mut self.g_nodes[g];
        if let Some(size) = node.equal_size.as_deref_mut() {
            // Slot 243 of an equal size (`DCM2_equal_scalar::reset_geometry_for_compute`, 0x4800a0): slot 29 of its
            // scalar freedom (0x599f50), then the t status 2.
            let undo = size.undo_for_dynamic;
            crate::model::scalar_freedom::reset_for_compute(&mut size.transforms, state, undo, undone);
        }
        node.t_status[k] = TStatus::Exact;
        let id = node.geometry;
        let geometry = &self.geometries[id];
        if geometry.type_bit & NOT_GEOMETRY_BITS != 0 {
            return;
        }
        let held = geometry.flags_372 & 1 != 0;
        let anisotropic = matches!(geometry.kind.0, 8 | 9);
        let mut slots = geometry.slots;
        let mut direction = || anisotropic.then(|| self.aniso_set_direction(g, true));
        slots.reset_for_compute(state, held, undone, r.angular, r.relative, &mut direction);
        self.geometries[id].slots = slots;
    }

    /// Reset a partition before a compute pass: `DCM2_idimension_system::reset_for_compute(a1)` (0x638420). O(n)
    /// nodes. The result is always `true`.
    ///
    /// The steps of the slice, in sequence:
    ///
    /// 0. With a spline or a conic in the global data (the qword +28): `update_rigid_splines_and_conics` (0x636150) on
    ///    the three g lists (refer to `system::spline_reset`).
    /// 1. `DCM2_g_node_list::reset_status` on `resolved_list`: each node and each member of a set gets the status
    ///    `RESOLVED`. `set_member_statuses` (slot 96, 0x283430) of a plain node has no body. Measured with `gdb` in
    ///    the `wide` model of the seed 98: the incremental compute of an internal rigid set gives its members 11 here,
    ///    and `restore_graph` of the set then gives them 13.
    /// 2. [`Self::reset_d_statuses`] on the dimension list. `DCM2_d_node::reset_for_compute(a1)` (0x3fe9c0) then
    ///    writes the same d status again, and calls slot 17 (`reset_help_points(false, a1)`) and slot 20
    ///    (`reset_all_locked_help`) of the dimension data. These two have no effect with no help point. A d node with
    ///    a help object goes to `reset_dimension_help_points` (`system/ellipse.rs`). The original then calls
    ///    `DCM2_d_node_list::reset_for_compute` on the list +2912 (no d node in the port) and on
    ///    `system_dimension_list` (+144): each d node gets [`Self::reset_d_status`] and the help points. Then
    ///    `DCM2_r_node_list::reset_status` (0x72ed60) on the radius list (+160), the list +2920, and the system radius
    ///    list (+152) ([`Self::reset_r_statuses`]): a failure status of an r node becomes 11, and its output status
    ///    (+216) becomes 0. Measured with `gdb` in the CAD seed 10220: the output status 9 of a radius becomes 0 there,
    ///    and the next evaluation sends `d_status(9, 11)`. Then `DCM2_e_node_list::reset_status` on the e lists.
    /// 3. `reset_geometry_for_compute` and `reset_positioned` on `resolved_list`, then on `unresolved_list`. The
    ///    PGM path needs the manager globals byte +33, which is 0 in the slice. `reset_positioned`
    ///    ([`Self::reset_positioned`]) clears the positioned byte of a split child. Then, with a spline or a conic in
    ///    the global data, `reset_splines_and_conics_in_list(list, true)` (0x62e690) on the three g lists
    ///    (`reset_all_splines_and_conics`, 0x636100).
    /// 4. Outside the states 12 and 13 (0x638466): with a parametric curve in the global data (+20),
    ///    [`Self::regenerate_parametrics`] with the update type 0 on the unknown list, the resolved list, and the
    ///    unresolved list. Then [`Self::dynamic_root_update_lists`]. Before it, `reset_inversion_flag_to_inter` runs
    ///    on the three g lists. It changes only a circle, and the port keeps no inversion bit (refer to the module doc
    ///    of `dynamic_root`).
    /// 5. `process_unresolved` (slot 203) writes the status of each node of `unresolved_list` again, with no change.
    ///    An angular child has its own slot 203 ([`Self::process_unresolved_angular_children`]).
    /// 6. `passify_transient_bonds` on `resolved_list` ([`Self::passify_transient_bonds_of_list`]).
    ///
    /// The snapping has no node in the slice.
    pub fn reset_for_compute(&mut self, p: Id<Partition>, a1: bool) -> bool {
        let resolved = self.partitions[p].resolved;
        let unresolved = self.partitions[p].unresolved;
        self.update_rigid_splines_and_conics(p);
        // The list walk (0x72a3c0) also walks the member list of a set, after the set. Slot 96 of a set
        // (`set_member_statuses(11)`, 0x95c830) gives its members the same status first.
        for g in self.g_list_tree(resolved) {
            self.set_g_status(g, RESOLVED);
        }
        // Slot 189 of EQUAL_DISTANCE (0x4658e0) is not the base `reset_for_compute`.
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            if self.d_nodes[d].kind.0 == 13 {
                self.equal_distance_reset_for_compute(d);
            } else if self.is_normal_d(d) {
                // Slot 189 of a NORMAL (0x7422a0) calls the base function first.
                self.reset_dimension_help_points(p, d, a1);
                self.normal_reset_for_compute(d);
            } else {
                self.stop_at_override(d, 189);
                self.reset_dimension_help_points(p, d, a1);
            }
        }
        self.reset_d_statuses(p);
        // `DCM2_d_node_list::reset_for_compute` on the auto-dimension list (+2912) and on `system_dimension_list`
        // (+144): `DCM2_v_node::reset_status`, then the help points. The candidate of the auto-dimension is a plain
        // d node.
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].auto_dimensions) {
            self.stop_at_override(d, 189);
            self.reset_d_status(d);
            self.reset_dimension_help_points(p, d, a1);
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            // Slot 189 of a directed d node (0x3feaa0) calls the base first, then tests its p nodes. Slot 189 of an
            // EQUAL_DISTANCE (0x4658e0, the d node of an instance marker in `split_off_two_point`) calls the base
            // first, then slot 17 of its two dimension data.
            let equal_distance = self.d_nodes[d].kind.0 == 13;
            if !self.d_is_directed(d) && !equal_distance {
                self.stop_at_override(d, 189);
            }
            self.reset_d_status(d);
            self.reset_dimension_help_points(p, d, a1);
            if equal_distance {
                self.equal_distance_reset_for_compute(d);
            }
            if self.d_is_directed(d) {
                self.check_directed_reset_for_compute(d);
            }
        }
        // `DCM2_r_node_list::reset_status` (0x72ed60) on the radius list (+160), the list +2920 (no r node in the
        // port), and the system radius list (+152).
        self.reset_r_statuses(p);
        self.reset_e_statuses(p);
        // The two list walks (0x728670, 0x727e10) also walk the member list of a set, after the set.
        for list in [resolved, unresolved] {
            for g in self.g_list_tree(list) {
                self.reset_geometry_for_compute(g);
                self.reset_positioned(g);
            }
        }
        self.reset_all_splines_and_conics(p);
        if !matches!(self.globals.apply_state.0, 12 | 13) {
            if self.partitions[p].global_data.parametrics != 0 {
                let q = &self.partitions[p];
                for list in [q.unknown, q.resolved, q.unresolved] {
                    self.regenerate_parametrics(list, 0);
                }
            }
            self.dynamic_root_update_lists(p);
        }
        self.process_unresolved_angular_children(unresolved);
        self.passify_transient_bonds_of_list(resolved);
        true
    }

    /// Compute the plan of a partition: `DCM2_idimension_system::compute_resolved(jiggled, incremental, steps_off)`
    /// (0x64c890, notes section 49). The result is `false` after an abort.
    ///
    /// With `jiggled`, the event observers get event 0 first: the dof calculator of the partition clears its caches.
    /// The byte +2813 becomes 1. An empty `resolved_list` gives `true` with no abort test. Else the code stores
    /// the statuses and the hub data, runs `do_the_compute`, and does the abort test at the end. The slice has no
    /// PGM object, thus the steps of that object and the text "Jiggled compute failure" do not occur.
    ///
    /// The step handlers: the `DCM2_step_handler_janitor` gives slot 6 (`initialise_for_compute`) of the angle handler
    /// (+2768) and then of the distance handler (+2760) first, and slot 4 (`tidy_up`) of the two in the same order at
    /// the end, also for an empty `resolved_list`. With an angle handler that `is_needed` (slot 2: it has a stepper)
    /// and `steps_off` false, `compute_in_steps(true, …)` (0x64c620) replaces `do_the_compute`, with a
    /// `DCM2_status_cache` of the partition. Refer to `system/compute/steps.rs`. After a compute that is not complete
    /// (+2813 = 0), a distance handler that `is_needed` gets `reset_during_steps`, the read of the status cache, +2813
    /// = 1, and `compute_in_steps(false, …)` (the module `distance_steps`).
    ///
    /// # Panics
    ///
    /// For the panics of the angle steps and of the distance steps.
    pub fn compute_resolved(&mut self, p: Id<Partition>, jiggled: bool, incremental: bool, steps_off: bool) -> bool {
        let mut angle = self.partitions[p].angle_handler.take();
        let mut distance = self.partitions[p].distance_handler.take();
        if let Some(h) = angle.as_mut() {
            self.angle_handler_initialise_for_compute(h);
        }
        if let Some(h) = distance.as_mut() {
            self.distance_handler_initialise_for_compute(h);
        }
        // Event 0 of the event observers (+3096): the dof calculator (`DCM2_dof_calculator::notify`, 0x41d080) is
        // the only observer of the port.
        if jiggled && let Some(calculator) = self.partitions[p].dof_calculator.as_mut() {
            calculator.clear();
        }
        let result = self.compute_resolved_with(p, angle.as_mut(), distance.as_mut(), jiggled, incremental, steps_off);
        if let Some(h) = angle.as_mut() {
            self.angle_handler_tidy_up(h);
        }
        if let Some(h) = distance.as_mut() {
            self.distance_handler_tidy_up(h);
        }
        self.partitions[p].angle_handler = angle;
        self.partitions[p].distance_handler = distance;
        result
    }

    /// The steps of `compute_resolved` (0x64c890) between the constructor and the destructor of the janitor, with the
    /// angle handler `angle` and the distance handler `distance` of the partition.
    fn compute_resolved_with(
        &mut self,
        p: Id<Partition>,
        angle: Option<&mut steps::AngleStepHandler>,
        distance: Option<&mut distance_steps::DistanceStepHandlers>,
        jiggled: bool,
        incremental: bool,
        steps_off: bool,
    ) -> bool {
        self.partitions[p].compute_complete = true;
        let list = self.partitions[p].resolved;
        if self.g_lists[list].is_empty() {
            return true;
        }
        // `DCM2_status_cache::store` only reads the system, thus the port stores it only for the steps.
        let distance = distance.filter(|h| h.is_needed());
        let angle = angle.filter(|_| !steps_off);
        let cache = (angle.is_some() || distance.is_some()).then(|| self.store_status_cache(p));
        self.store_hub_gnode_data_of(p);
        match (angle, cache.as_ref()) {
            (Some(h), Some(cache)) => {
                self.compute_in_steps(p, &mut steps::StepHandler::Angle(h), cache, jiggled, incremental);
            }
            _ => {
                self.do_the_compute(p, jiggled, incremental);
            }
        }
        if !self.partitions[p].compute_complete
            && let (Some(h), Some(cache)) = (distance, cache.as_ref())
        {
            self.reset_during_steps(p);
            self.read_status_cache(cache);
            self.partitions[p].compute_complete = true;
            self.compute_in_steps(p, &mut steps::StepHandler::Distance(h), cache, jiggled, incremental);
        }
        !self.user_abort(false)
    }
}

/// Run `root()` of a solver with the flag `ok` of the caller at +1648: the solver starts with the value of the flag,
/// and the flag gets the value of the solver after the root. With no flag, the solver has a null pointer. O(1) plus the
/// root.
fn root_with_flag(solver: &mut GeometrySolver, ok: Option<&mut bool>) -> i32 {
    solver.flag = ok.as_deref().copied();
    let root = solver.root();
    if let (Some(ok), Some(value)) = (ok, solver.flag) {
        *ok = value;
    }
    root
}

mod answers;
mod circles;
mod common_line;
pub mod distance_steps;
mod equal_radius;
pub mod local_pair;
mod renormalised;
pub mod steps;
#[cfg(test)]
mod tests;
mod variable_circle;
