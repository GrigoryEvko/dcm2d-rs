//! `DCM2_effectively_fixed` (0x4caba0 thru 0x4cbb70): the points and the lines of a partition whose position or
//! direction the fixed geometries give (task B.5).
//!
//! The object is at the partition +2680 (`DCM2_idimension_system`). `prune_overconstrained` (0x644410) deletes the
//! object of the last prune and makes a new one (decompiled lines 434 thru 444), then calls
//! [`System::effectively_fixed_process`] in each pass of its rules (line 787). The object stays after the prune, and
//! the rules and the resolve read its fixed infos with `DCM2_idimension_system::fixed_info` (0x63ca60,
//! [`System::fixed_info`]).
//!
//! A fixed info (`DCM2_fixed_info`, 24 bytes) has the node (+0), a private geometry (+8: a new `DCM2_point` or
//! `DCM2_line` with the value of the node), and three bytes: the position is known (+16), the direction is known
//! (+17), and the known values do not agree (+18). `DCM2_fixed_info::update_freedom` (0x4ca4a0, [`update_freedom`])
//! moves the private geometry onto a geometry that a fixed geometry gives.
//!
//! # The reads of a part child
//!
//! A part child has no cache, thus each read of its base point or of its direction calls the application. The class
//! reads the geometry of a part child with its application pointer ([`BondGeometry::frustum`]): each read of the
//! tests and of the moves goes into the read log, in the order of the computation. A part child is read in two cases:
//!
//! - The make of its fixed info reads its base point, then its direction (`line_base_point` and `line_direction`,
//!   0x4ca565 and 0x4ca58f). This make occurs in each of the three steps.
//! - In `process_identities`, the geometry G of the updates is the geometry of a fixed node. The tests and the makes
//!   of `DCM2_fixed_info::update_freedom` read G: `DCM2_geometry::identical` (0x4ca69c) reads the direction of G
//!   (`DCM2_geometries_parallel`), then the direction and the base point (`DCM2_gm_distance_to_point`).
//!   `inconsistent_geometric_angle_with` (0x4ca5e9) reads the direction. `DCM2_gm_make_identical` (0x4ca620) reads
//!   the direction (`DCM2_t_make_parallel`), then the base point and the direction (`DCM2_ln_projected_point`). In
//!   `process_angles` and `process_line_positions`, G is the private geometry of an info or a temporary line, which
//!   have a cache.
//!
//! The probe (`tests/part_reads.rs` of `dcm-oracle`) measures a part child with no identicals: the first round reads 5
//! values and the second round reads 4 values. The fixed infos stay in the object from one call of `process` to the
//! next call in the same prune, also after a start again of the rules. Measured with `gdb` in the generated model of
//! the seed 15920 (the profile `cad`): four prunes have a second call of `process`, and each second call reads only
//! the second round (0x4ca69c and 0x4ca5e9). In the seed 555, the second call also updates an identical of the part
//! child that has only the angle from `process_angles` of the first call: `inconsistent_geometric_angle_with` reads the
//! direction, then `DCM2_gm_make_identical` reads the direction, the base point, and the direction.

use std::collections::{HashMap, HashSet};

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::compute::ln_projected_point;
use super::failure::rig;
use super::nodes::GNode;
use super::{Partition, System};
use crate::branch::jbe;
use crate::construct::bond::{BondGlobals, POSITION_TYPE_BITS};
use crate::construct::geometry::BondGeometry;
use crate::construct::pattern_star::{ParallelRoot, make_parallel};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::transform::Transform2d;

/// The bit of d node +296 for an identity: a COINCIDENT between two geometries of the same type.
const D_IDENTITY: u32 = 1;

/// One `DCM2_fixed_info` (24 bytes, the constructor 0x4ca380).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct FixedInfo {
    /// The node (+0)
    pub node: Id<GNode>,
    /// The private geometry (+8): `None` until the first [`update_freedom`]
    pub geometry: Option<BondGeometry<'static>>,
    /// The position is known (+16)
    pub position: bool,
    /// The direction is known (+17)
    pub angle: bool,
    /// The known values do not agree with a fixed geometry (+18)
    pub inconsistent: bool,
}

impl FixedInfo {
    /// `DCM2_fixed_info(g)` (0x4ca380): no geometry and the three bytes 0.
    #[must_use]
    pub const fn new(node: Id<GNode>) -> Self {
        Self {
            node,
            geometry: None,
            position: false,
            angle: false,
            inconsistent: false,
        }
    }

    /// `DCM2_fixed_info::fixed` (0x4ca3c0) for a node of the type `kind`: the byte +16 for a concentric geometry
    /// (`DCM2_g_node::a_concentric_geometry`, 0x5913b0), else the bytes +16 and +17. O(1).
    #[must_use]
    pub const fn fixed(&self, kind: GeometryKind) -> bool {
        if a_concentric_geometry(kind) {
            self.position
        } else {
            self.position && self.angle
        }
    }

    /// The private geometry (+8).
    ///
    /// # Panics
    ///
    /// Before the first [`update_freedom`]: the original reads a null pointer.
    #[must_use]
    pub fn geometry(&self) -> &BondGeometry<'static> {
        self.geometry
            .as_ref()
            .expect("DCM2_fixed_info::update_freedom (0x4ca4a0) makes the geometry of a fixed info")
    }
}

/// The object `DCM2_effectively_fixed` (48 bytes, the constructor 0x4caba0): the fixed infos in the sequence of their
/// creation (the vector +16 thru +32) and the hash table (+40) from a node to its info.
///
/// The destructor (0x4ca720) frees the infos in the sequence of the vector. The port has no destructor, because the
/// free of an info sends no callback.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EffectivelyFixed {
    /// The fixed infos, in the sequence of their creation
    infos: Vec<FixedInfo>,
    /// The index in [`Self::infos`] of the info of each node
    index: HashMap<Id<GNode>, usize>,
}

impl EffectivelyFixed {
    /// `DCM2_effectively_fixed::fixed_info(g)` (0x4ca830): the info of `g`, or `None`. O(1).
    #[must_use]
    pub fn fixed_info(&self, g: Id<GNode>) -> Option<&FixedInfo> {
        self.index.get(&g).map(|&i| &self.infos[i])
    }

    /// The fixed infos in the sequence of their creation.
    #[must_use]
    pub fn infos(&self) -> &[FixedInfo] {
        &self.infos
    }

    /// The index of the info of `g`. A node with no info gets a new info at the end of the vector, as
    /// `DCM2_effectively_fixed::update_freedom` (0x4ca870) does. O(1) amortized.
    fn info_index(&mut self, g: Id<GNode>) -> usize {
        if let Some(&i) = self.index.get(&g) {
            return i;
        }
        self.infos.push(FixedInfo::new(g));
        let i = self.infos.len() - 1;
        self.index.insert(g, i);
        i
    }
}

/// `DCM2_g_node::a_concentric_geometry` (0x5913b0): bit `kind` of 0x2100D for a type of 17 or less (the point, the
/// circle, the ellipse, and the types 8 and 13). O(1).
#[must_use]
pub const fn a_concentric_geometry(kind: GeometryKind) -> bool {
    kind.0 >= 0 && kind.0 <= 17 && (0x2_100D_u32 >> kind.0) & 1 != 0
}

/// `DCM2_geometry::directed` (0x5c12c0): bit `kind` of 0x23D007A for a type of 25 or less (for example the line).
/// O(1).
#[must_use]
pub const fn directed(kind: GeometryKind) -> bool {
    kind.0 >= 0 && kind.0 <= 25 && (0x23D_007A_u32 >> kind.0) & 1 != 0
}

/// A new `DCM2_line(point, direction, g2, manager)` (0x5c9c10) with identity transforms. The constructor keeps the
/// direction as it is (`set_fbase_point` 0x5bd500 keeps the point).
fn new_line(point: Vec2, direction: Vec2) -> BondGeometry<'static> {
    BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point, direction })
}

/// A new `DCM2_point(position, g2, manager)` (0x5bd080) with identity transforms.
fn new_point(position: Vec2) -> BondGeometry<'static> {
    BondGeometry::new(GeometryKind::POINT, GeometryValue::Point { position })
}

/// `DCM2_geometries_coincident(g1, g2, L, A)` (0x5c4ab0) of two geometries. O(1).
///
/// Two geometries of the same type give `DCM2_geometry::identical(g1, g2, L, A, false)`. Else the geometry of the
/// smaller type must be a point (else `false`): L is more than its distance to the other geometry
/// (`DCM2_gm_distance_to_point` for a line, a circle, and the type 12, `comisd` with `ja`). An ellipse gives
/// `DCM2_ellipse_coincident_to_point(p, E, L)` (0x445eb0,
/// [`super::partition::measures::ellipse_coincident_to_point`]). An offset ellipse (the type 19) gives the distance
/// `DCM2_offset_ellipse_distance_to_point` (0x5dab00). The other types give the distance 999. `globals` are the
/// globals of the geometries, for the projection onto an ellipse.
///
/// # Panics
///
/// For the panics of the projection onto an ellipse.
#[must_use]
pub fn geometries_coincident(
    g1: &BondGeometry,
    g2: &BondGeometry,
    linear: f64,
    angular: f64,
    globals: &BondGlobals,
) -> bool {
    let ctx = &globals.view;
    if g1.kind == g2.kind {
        return rig::identical(g1, g2, linear, angular, ctx);
    }
    let (point, other) = if g1.kind.0 > g2.kind.0 { (g2, g1) } else { (g1, g2) };
    if point.kind != GeometryKind::POINT {
        return false;
    }
    let p = point.value(ctx);
    let distance = match other.kind.0 {
        1 | 2 | 12 => crate::measure::geometries::gm_distance_to_point(p, other, ctx),
        3 => return super::partition::measures::ellipse_coincident_to_point(p, other, linear, globals),
        19 => crate::construct::ellipse::offset_ellipse_distance_to_point(p, other, globals),
        _ => 999.0,
    };
    linear > distance
}

/// `DCM2_t_make_identical(a, b, T, false)` (0xb20bb0) from the identity: T moves `a` onto `b`. O(1).
///
/// - A point: the translation `value(b) − value(a)` (slot 169, `a` first).
/// - A line: `DCM2_t_make_parallel(a, b, T)` (0xb1ead0), then the translation `q − p`, with p the base point of `a`
///   (slot 51, read two times) and q the projection of p onto `b` (`DCM2_ln_projected_point`, 0x5c2d40).
///
/// # Panics
///
/// For the other types: the class makes only points and lines.
fn t_make_identical(a: &BondGeometry, b: &BondGeometry, g: &BondGlobals) -> Transform2d {
    let view = g.view;
    let mut t = Transform2d::IDENTITY;
    match a.kind {
        GeometryKind::POINT => {
            let p = a.value(&view);
            t.then_translate(b.value(&view) - p);
        }
        GeometryKind::LINE => {
            make_parallel(a, b, ParallelRoot::Nearest, &mut t, g);
            let p = a.line_base_point(&view);
            let base = a.line_base_point(&view);
            t.then_translate(ln_projected_point(base, b, &view) - p);
        }
        kind => panic!("DCM2_t_make_identical (0xb20bb0) of the type {kind} in DCM2_effectively_fixed"),
    }
    t
}

/// `DCM2_t_make_perpendicular(a, b, T)` (0xb1ee80) from the identity: T turns `a` perpendicular to `b`. O(1).
///
/// d2 is the direction of `b` and d1 the direction of `a` (slot 172 with `(true, true)`, in this sequence). d2 changes
/// its sign if `d1 × d2 < 0` (`comisd` with `ja`: a NaN keeps the sign). The centre is the position of `a` (slot 169)
/// for the type bits 0xF847F, else the origin. Then `then_rotate(centre, d1 · d2, d1 × d2, L, A, E)` (0xb199c0).
fn t_make_perpendicular(a: &BondGeometry, b: &BondGeometry, g: &BondGlobals) -> Transform2d {
    let view = g.view;
    let mut d2 = b.direction(&view);
    let d1 = a.direction(&view);
    if d1.cross(d2) < 0.0 {
        d2 = -d2;
    }
    let centre = if a.type_bit() & POSITION_TYPE_BITS != 0 {
        a.value(&view)
    } else {
        Vec2::ZERO
    };
    let cross = d1.cross(d2);
    let dot = d1.dot(d2);
    let mut t = Transform2d::IDENTITY;
    t.then_rotate_composed(centre, dot, cross, g.linear, g.angular, g.epsilon);
    t
}

/// `DCM2_gm_make_identical(a, b)` (0x5c6c10), `DCM2_gm_make_parallel(a, b)` (0x5c6900),
/// `DCM2_gm_make_perpendicular(a, b)` (0x5c6b10), and `DCM2_gm_make_concentric(a, b)` (0x5c6d10): the transform of
/// the `DCM2_t_make_*` function from the identity, then slot 38 (`apply_transform(T, false)`) of `a`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Make {
    /// `DCM2_gm_make_identical`
    Identical,
    /// `DCM2_gm_make_parallel`
    Parallel,
    /// `DCM2_gm_make_perpendicular`
    Perpendicular,
    /// `DCM2_gm_make_concentric`: the translation `value(b) − value(a)` (`DCM2_t_make_concentric`, 0xb1f370, `a`
    /// first)
    Concentric,
}

/// Apply the move `make` of `a` onto `b` ([`Make`]). O(1).
fn gm_make(make: Make, a: &mut BondGeometry, b: &BondGeometry, g: &BondGlobals) {
    let view = g.view;
    let t = match make {
        Make::Identical => t_make_identical(a, b, g),
        Make::Parallel => {
            let mut t = Transform2d::IDENTITY;
            make_parallel(a, b, ParallelRoot::Nearest, &mut t, g);
            t
        }
        Make::Perpendicular => t_make_perpendicular(a, b, g),
        Make::Concentric => {
            let c1 = a.value(&view);
            let c2 = b.value(&view);
            let mut t = Transform2d::IDENTITY;
            t.then_translate(c2 - c1);
            t
        }
    };
    a.apply_transform(&t, &view);
}

/// `DCM2_fixed_info::inconsistent_geometric_angle_with(a1, a2)` (0x4ca3e0): with the byte +17 and two directed
/// geometries, `true` if the private geometry and `a1` are not perpendicular (`a2`) or not parallel
/// (`DCM2_geometries_perpendicular` 0x5c0160 and `DCM2_geometries_parallel` 0x5c00e0, with the angular resolution of
/// the node). O(1).
fn inconsistent_geometric_angle_with(info: &FixedInfo, a1: &BondGeometry, a2: bool, g: &BondGlobals) -> bool {
    if !info.angle {
        return false;
    }
    let own = info.geometry();
    if !directed(own.kind) || !directed(a1.kind) {
        return false;
    }
    if a2 {
        !rig::geometries_perpendicular(own, a1, g.angular, &g.view)
    } else {
        !rig::geometries_parallel(own, a1, g.angular, &g.view)
    }
}

/// `DCM2_fixed_info::update_freedom(a1, a2, a3, a4, a5)` (0x4ca4a0): move the private geometry of `info` onto `a1`.
/// The result is `true` if a byte or the geometry changes. O(1).
///
/// `a2` gives the position of `a1`, `a3` gives its direction, `a4` gives the direction perpendicular to `a1`, and `a5`
/// tells that `a1` comes from an inconsistent info. `make` gives the first private geometry: a `DCM2_point` with slot
/// 50 of the node, or a `DCM2_line` with slots 51 and 52 (`(true, true)`) of the node. The constructor writes 0 to
/// its dword +32.
///
/// 1. With the byte +18 the result is `false`. `a5` writes +18 (`LABEL_9`).
/// 2. Without `a2`: without `a3` the result is `false`, else step 4.
/// 3. With `a2` and +16: a private geometry that is not coincident with `a1` (`DCM2_geometries_coincident` with L
///    and A of the node) writes +18. Without `a3` the result is `false`, else step 4. With `a2`, no +16, and no `a3`:
///    `DCM2_gm_make_concentric` and +16 (`LABEL_7`).
/// 4. (`LABEL_14`) `inconsistent_geometric_angle_with(a1, a4)` writes +18. Else with `a2`:
///    `DCM2_gm_make_identical` and the bytes +16 and +17, but nothing if the two bytes are set. Without `a2`:
///    `DCM2_gm_make_perpendicular` (`a4`) or `DCM2_gm_make_parallel` and +17, but nothing if +17 is set.
///
/// A geometry with no cache (a part child) records each read in the read log, in the order of these steps: refer to
/// the module documentation.
#[allow(clippy::fn_params_excessive_bools)]
pub fn update_freedom(
    info: &mut FixedInfo,
    a1: &BondGeometry,
    [a2, a3, a4, a5]: [bool; 4],
    g: &BondGlobals,
    make: impl FnOnce() -> BondGeometry<'static>,
) -> bool {
    if info.geometry.is_none() {
        info.geometry = Some(make());
    }
    if info.inconsistent {
        return false;
    }
    if a5 {
        info.inconsistent = true;
        return true;
    }
    if a2 {
        if info.position {
            if !geometries_coincident(info.geometry(), a1, g.linear, g.angular, g) {
                info.inconsistent = true;
                return true;
            }
            if !a3 {
                return false;
            }
        } else if !a3 {
            let own = info.geometry.as_mut().expect("the geometry exists");
            gm_make(Make::Concentric, own, a1, g);
            info.position = true;
            return true;
        }
    } else if !a3 {
        return false;
    }
    if inconsistent_geometric_angle_with(info, a1, a4, g) {
        info.inconsistent = true;
        return true;
    }
    let own = info.geometry.as_mut().expect("the geometry exists");
    if a2 {
        if info.position && info.angle {
            return false;
        }
        gm_make(Make::Identical, own, a1, g);
        info.position = true;
        info.angle = true;
        return true;
    }
    if info.angle {
        return false;
    }
    gm_make(if a4 { Make::Perpendicular } else { Make::Parallel }, own, a1, g);
    info.angle = true;
    true
}

impl<F: Application> System<F> {
    /// The new object of `prune_overconstrained` (0x644410, decompiled lines 434 thru 444): delete the object of the
    /// last prune of `p` (+2680), and make an empty one. O(n) in the infos of the last object.
    pub fn new_effectively_fixed(&mut self, p: Id<Partition>) {
        self.partitions[p].effectively_fixed = Some(EffectivelyFixed::default());
    }

    /// `DCM2_idimension_system::fixed_info(g)` (0x63ca60) of the partition of `g` (`DCM2_g_node::idim_sys`): the info
    /// of `g` in the object +2680, or `None` with no object or no info. O(1).
    #[must_use]
    pub fn fixed_info(&self, g: Id<GNode>) -> Option<FixedInfo> {
        let p = self.partition_of(g);
        self.partitions[p].effectively_fixed.as_ref()?.fixed_info(g).copied()
    }

    /// `DCM2_fixed_info::fixed` (0x4ca3c0) of `info`, with the type of its node. O(1).
    #[must_use]
    pub fn fixed_info_fixed(&self, info: &FixedInfo) -> bool {
        info.fixed(self.geometry(info.node).kind)
    }

    /// `DCM2_g_node::inconsistent_effectively_fixed` (0x5e59d0): the byte +18 of the info of `g` if the info is
    /// fixed ([`Self::fixed_info_fixed`]), else `false`. O(1).
    #[must_use]
    pub fn inconsistent_effectively_fixed(&self, g: Id<GNode>) -> bool {
        self.fixed_info(g)
            .is_some_and(|info| self.fixed_info_fixed(&info) && info.inconsistent)
    }

    /// `DCM2_effectively_fixed::process(unknown_list)` (0x4cbb00) of the object of `p`. The result is `true` if a step
    /// gives an update after the first round. The caller (`prune_overconstrained`, line 787) ignores it. O(k · (n +
    /// b)) for k rounds, n nodes, and b bonds.
    ///
    /// Each round calls `process_identities`. If it gives an update, `process_angles` and `process_line_positions`
    /// follow, and the next round starts. Else `process_angles`: with an update, `process_line_positions` follows and
    /// the next round starts. Else `process_line_positions`: with an update the next round starts, else the loop
    /// stops.
    ///
    /// The object keeps the infos of the earlier calls of the same prune. The reads of a part child go into the read
    /// log (refer to the module documentation).
    ///
    /// # Panics
    ///
    /// With no object (the prune makes it first), and for the panics of the steps.
    pub fn effectively_fixed_process(&mut self, p: Id<Partition>) -> bool {
        let mut again = false;
        loop {
            let updated = if self.process_identities(p) {
                self.process_angles(p);
                self.process_line_positions(p);
                true
            } else if self.process_angles(p) {
                self.process_line_positions(p);
                true
            } else {
                self.process_line_positions(p)
            };
            if !updated {
                return again;
            }
            again = true;
        }
    }

    /// The geometry of the node `g` for a read of the class: slot 26 (+208) in the present view. A part child with
    /// no cache keeps its application pointer, thus each read of its value goes into the read log. O(1).
    fn ef_node_geometry(&self, g: Id<GNode>) -> BondGeometry<'static> {
        self.bond_geometry(g)
            .detached("DCM2_effectively_fixed", 0x4c_bb00, "B.5")
    }

    /// `DCM2_effectively_fixed::update_freedom(g, a2, a3, a4, a5, a6)` (0x4ca870): the info of `g` (a new info if `g`
    /// has none), then `DCM2_fixed_info::update_freedom(a2, a3, a4, a5, a6)` ([`update_freedom`]). O(1).
    fn ef_update_freedom(&mut self, p: Id<Partition>, g: Id<GNode>, a2: &BondGeometry, flags: [bool; 4]) -> bool {
        let ef = self.ef_mut(p);
        let i = ef.info_index(g);
        let mut info = ef.infos[i];
        let globals = self.bond_globals();
        let view = globals.view;
        let result = update_freedom(&mut info, a2, flags, &globals, || {
            // A part child reads its base point, then its direction (0x4ca565 and 0x4ca58f).
            let node = self.ef_node_geometry(g);
            if node.kind == GeometryKind::POINT {
                new_point(node.value(&view))
            } else {
                let base = node.line_base_point(&view);
                new_line(base, node.line_direction(&view, true, true))
            }
        });
        self.ef_mut(p).infos[i] = info;
        result
    }

    /// The object of `p`. O(1).
    ///
    /// # Panics
    ///
    /// With no object: `prune_overconstrained` makes it before the first call.
    fn ef_mut(&mut self, p: Id<Partition>) -> &mut EffectivelyFixed {
        self.partitions[p]
            .effectively_fixed
            .as_mut()
            .expect("prune_overconstrained (0x644410) makes the DCM2_effectively_fixed object first")
    }

    /// The info of `g` in the object of `p`, or `None`. O(1).
    fn ef_info(&self, p: Id<Partition>, g: Id<GNode>) -> Option<FixedInfo> {
        self.partitions[p].effectively_fixed.as_ref()?.fixed_info(g).copied()
    }

    /// `DCM2_effectively_fixed::process_identities(unknown_list)` (0x4cb400): the identicals of each fixed point or
    /// line get its position and its direction. The result is `true` if an info changes. O(n + b) in the nodes and
    /// the identity bonds.
    ///
    /// The walk of the unknown list from the head (`DCM2_g_node_iter`: the members of a set follow the set, refer to
    /// [`Self::g_list_tree`]), with a new flag. Each point or line (the type 1 or less) with no
    /// flag gives a geometry G and a byte i:
    ///
    /// - A fixed node (+140 is 0), or a node whose `graph_node` is fixed: its own geometry, and i false. A part child
    ///   reads G through the application.
    /// - Else the info of the node: for a concentric geometry it must have +16, else +16 and +17. G is the private
    ///   geometry of the info, and i its byte +18. A node with no such info gives nothing.
    ///
    /// Then `DCM2_g_node::stack_identicals` (0x5fc540, [`Self::stack_identicals`]) of the node, and for each node
    /// of the stack from the top: the flag, and `update_freedom(node, G, true, true, false, i)`.
    fn process_identities(&mut self, p: Id<Partition>) -> bool {
        let mut flagged = HashSet::new();
        let mut result = false;
        // `DCM2_g_node_iter` (`first` 0x5f9960, `next` 0x5f9970) walks the members of each set (slot 26) after the set.
        for g in self.g_list_tree(self.partitions[p].unknown) {
            let kind = self.geometry(g).kind;
            if !matches!(kind.0, 0 | 1) || flagged.contains(&g) {
                continue;
            }
            let graph = self.my_set(g).unwrap_or(g);
            let (geometry, inconsistent) = if self.g_nodes[g].fixed.0 == 0 || self.g_nodes[graph].fixed.0 == 0 {
                (self.ef_node_geometry(g), false)
            } else {
                let Some(info) = self.ef_info(p, g) else {
                    continue;
                };
                if !info.fixed(kind) {
                    continue;
                }
                (*info.geometry(), info.inconsistent)
            };
            for x in self.stack_identicals(g).into_iter().rev() {
                flagged.insert(x);
                if self.ef_update_freedom(p, x, &geometry, [true, true, false, inconsistent]) {
                    result = true;
                }
            }
        }
        result
    }

    /// `DCM2_effectively_fixed::process_angles(unknown_list)` (0x4cb8c0): the lines that an identity, a PARALLEL, or
    /// a PERPENDICULAR connects to a line with a known direction get that direction. The result is `true` if an info
    /// changes. O(n + b).
    ///
    /// The walk of the unknown list from the head with the members of each set (`DCM2_g_node_iter`), with a new flag.
    /// A line L with no flag and with an info with +17
    /// gives the stack of `stack_angled(L)` ([`Self::stack_angled`]). Each line X of the stack from the top gets
    /// `update_freedom(X, G, false, true, perpendicular(X, L), i)`, with G the private geometry of the info of L and i
    /// its byte +18 (the original reads the two of them for each X, 0x4cb9a0).
    fn process_angles(&mut self, p: Id<Partition>) -> bool {
        let mut flagged = HashSet::new();
        let mut result = false;
        for g in self.g_list_tree(self.partitions[p].unknown) {
            if self.geometry(g).kind != GeometryKind::LINE || flagged.contains(&g) {
                continue;
            }
            if !self.ef_info(p, g).is_some_and(|info| info.angle) {
                continue;
            }
            let mut stack = Vec::new();
            self.stack_angled(g, &mut flagged, &mut stack);
            for x in stack.into_iter().rev() {
                let info = self.ef_info(p, g).expect("the info of the line exists");
                let perpendicular = self.perpendicular(x, g);
                let flags = [false, true, perpendicular, info.inconsistent];
                if self.ef_update_freedom(p, x, info.geometry(), flags) {
                    result = true;
                }
            }
        }
        result
    }

    /// `stack_angled(g, flag, stack)` (0x4cb6f0, static): a node with the flag does nothing. Else `g` gets the flag
    /// and goes onto the stack. Then each of the active bonds of `g` from the head (the count +16 of the list +168) to
    /// a line, with an identity d node (bit 0 of +296), a PARALLEL, or a PERPENDICULAR (the types 4 and 5), gives
    /// `stack_angled` of that line (a walk in preorder). The stack is in its push sequence. O(n + b).
    fn stack_angled(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        if !flagged.insert(g) {
            return;
        }
        stack.push(g);
        for h in self.active_bonds(g) {
            let other = self.other_node(h);
            if self.geometry(other).kind != GeometryKind::LINE {
                continue;
            }
            let d = &self.d_nodes[self.bonds[h].d_node];
            let angled = d.flags & D_IDENTITY != 0
                || d.kind == ConstraintKind::PARALLEL
                || d.kind == ConstraintKind::PERPENDICULAR;
            if angled {
                self.stack_angled(other, flagged, stack);
            }
        }
    }

    /// `DCM2_effectively_fixed::process_line_positions(unknown_list)` (0x4cac10): the lines through a point with a
    /// known position get the position, and the direction of two such points. The result is `true` if an info
    /// changes. O(n · b²).
    ///
    /// The walk of the unknown list from the head with the members of each set (`DCM2_g_node_iter`), with a new flag.
    /// A point P with no flag gets the flag on it and its
    /// identicals (`set_flag_on_identicals`, 0x5efc50). P must have an info I with +16. Then each bond of
    /// `store_all_active(COINCIDENT)` of P from the top ([`Self::active_stack`]), to a line L
    /// ([`Self::line_position`]).
    fn process_line_positions(&mut self, p: Id<Partition>) -> bool {
        let mut flagged = HashSet::new();
        let mut result = false;
        for point in self.g_list_tree(self.partitions[p].unknown) {
            if self.geometry(point).kind != GeometryKind::POINT || flagged.contains(&point) {
                continue;
            }
            self.flag_active_identicals(point, &mut flagged);
            if !self.ef_info(p, point).is_some_and(|info| info.position) {
                continue;
            }
            for h in self.active_stack(point, ConstraintKind::COINCIDENT) {
                let line = self.other_node(h);
                if self.geometry(line).kind == GeometryKind::LINE && self.line_position(p, point, line) {
                    result = true;
                }
            }
        }
        result
    }

    /// One line L of [`Self::process_line_positions`] for the point P with the info I. The result is `true` if an
    /// info changes. O(b²) in the bonds of L. The original reads I again for each use.
    ///
    /// - L has an info J with +17: if J has +18, `update_freedom(P, G(I), true, false, false, true)`. Else a new
    ///   `DCM2_line` through slot 50 of G(I) with slot 52 (`(true, true)`) of G(J), and `update_freedom(L, line, true,
    ///   false, false, +18 of I)`.
    /// - Else each bond of `store_all_active(COINCIDENT)` of L from the top, to a point Q whose identity class (+144) is
    ///   0 or less or is not the class of P, with an info K with +16: p is slot 50 of G(I) and q of G(K). If `L ≤
    ///   |p − q|` (`comisd` with `ja` to the skip: a NaN does not skip), a new `DCM2_line` through p with the direction
    ///   `D3U_normalise(q − p)`, and `update_freedom(L, line, true, true, false, +18 of K or +18 of I)`. L is the
    ///   linear resolution of P (+64, +88).
    fn line_position(&mut self, p: Id<Partition>, point: Id<GNode>, line: Id<GNode>) -> bool {
        let view = self.bond_globals().view;
        let info = |s: &Self, g: Id<GNode>| s.ef_info(p, g).expect("the info exists");
        if let Some(j) = self.ef_info(p, line).filter(|j| j.angle) {
            let i = info(self, point);
            if j.inconsistent {
                return self.ef_update_freedom(p, point, i.geometry(), [true, false, false, true]);
            }
            let direction = j.geometry().line_direction(&view, true, true);
            let through = new_line(i.geometry().value(&view), direction);
            return self.ef_update_freedom(p, line, &through, [true, false, false, i.inconsistent]);
        }
        let mut result = false;
        let class = self.g_nodes[point].identity_class;
        for h in self.active_stack(line, ConstraintKind::COINCIDENT) {
            let other = self.other_node(h);
            if self.geometry(other).kind != GeometryKind::POINT {
                continue;
            }
            let other_class = self.g_nodes[other].identity_class;
            if other_class > 0 && other_class == class {
                continue;
            }
            let Some(k) = self.ef_info(p, other).filter(|k| k.position) else {
                continue;
            };
            let i = info(self, point);
            let pv = i.geometry().value(&view);
            let qv = k.geometry().value(&view);
            if !jbe(self.globals.resolutions.linear, (pv - qv).length()) {
                continue;
            }
            let through = new_line(pv, (qv - pv).normalised());
            let inconsistent = k.inconsistent || i.inconsistent;
            if self.ef_update_freedom(p, line, &through, [true, true, false, inconsistent]) {
                result = true;
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::geometry::ViewContext;
    use crate::model::arena::Arena;
    use crate::model::view::ApplyState;

    /// The globals of a bond with the resolutions of the COMSOL options and the apply state 1.
    fn globals() -> BondGlobals {
        BondGlobals {
            linear: 1.0e-8,
            angular: 1.0e-11,
            epsilon: 10.0 * f64::EPSILON,
            accuracy: 1.0e-8,
            best_code: false,
            root_writes: true,
            view: ViewContext {
                state: ApplyState(1),
                angular: 1.0e-11,
                epsilon: 10.0 * f64::EPSILON,
                renorm: false,
            },
            correct_s_indices: false,
            minimize_help_parameter_change: false,
            circle_help_points: true,
            prepare_undone: false,
        }
    }

    /// The identifier of a node that no arena holds: the tests read only the bytes of the info.
    fn node() -> Id<GNode> {
        Arena::<GNode>::new().next_id()
    }

    /// The base point and the direction of the private line of `info`.
    fn line_of(info: &FixedInfo, g: &BondGlobals) -> (Vec2, Vec2) {
        let own = info.geometry();
        (own.line_base_point(&g.view), own.direction(&g.view))
    }

    #[test]
    fn the_type_bits_give_the_concentric_and_the_directed_types() {
        assert!(a_concentric_geometry(GeometryKind::POINT) && !a_concentric_geometry(GeometryKind::LINE));
        assert!(a_concentric_geometry(GeometryKind::CIRCLE) && !a_concentric_geometry(GeometryKind(18)));
        assert!(directed(GeometryKind::LINE) && !directed(GeometryKind::POINT) && !directed(GeometryKind(26)));
    }

    #[test]
    fn a_fixed_line_gives_the_position_and_the_direction_one_time() {
        let g = globals();
        let mut info = FixedInfo::new(node());
        let fixed = new_line(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0));
        let make = || new_line(Vec2::new(2.0, 3.0), Vec2::new(0.0, 1.0));
        assert!(update_freedom(&mut info, &fixed, [true, true, false, false], &g, make));
        assert!(info.position && info.angle && !info.inconsistent);
        let (base, direction) = line_of(&info, &g);
        assert!((base.y - 1.0).abs() < 1.0e-12 && direction.cross(Vec2::new(1.0, 0.0)).abs() < 1.0e-12);
        assert!(!update_freedom(&mut info, &fixed, [true, true, false, false], &g, make));
        assert!(info.fixed(GeometryKind::LINE));
    }

    #[test]
    fn a_position_that_does_not_agree_makes_the_info_inconsistent() {
        let g = globals();
        let mut info = FixedInfo::new(node());
        let make = || new_point(Vec2::new(5.0, 5.0));
        assert!(update_freedom(
            &mut info,
            &new_point(Vec2::new(1.0, 2.0)),
            [true, false, false, false],
            &g,
            make
        ));
        assert!(info.position && !info.angle && info.fixed(GeometryKind::POINT));
        assert_eq!(info.geometry().value(&g.view), Vec2::new(1.0, 2.0));
        assert!(update_freedom(
            &mut info,
            &new_point(Vec2::new(1.0, 3.0)),
            [true, false, false, false],
            &g,
            make
        ));
        assert!(info.inconsistent);
        assert!(!update_freedom(
            &mut info,
            &new_point(Vec2::new(1.0, 2.0)),
            [true, true, false, true],
            &g,
            make
        ));
    }

    #[test]
    fn a_direction_turns_the_line_parallel_or_perpendicular() {
        let g = globals();
        let reference = new_line(Vec2::ZERO, Vec2::new(1.0, 0.0));
        let make = || new_line(Vec2::new(0.0, 4.0), Vec2::new(1.0, 1.0).normalised());
        let mut parallel = FixedInfo::new(node());
        assert!(update_freedom(
            &mut parallel,
            &reference,
            [false, true, false, false],
            &g,
            make
        ));
        let (base, direction) = line_of(&parallel, &g);
        assert!(parallel.angle && !parallel.position && direction.cross(Vec2::new(1.0, 0.0)).abs() < 1.0e-12);
        assert!((base - Vec2::new(0.0, 4.0)).length() < 1.0e-12);
        let mut perpendicular = FixedInfo::new(node());
        assert!(update_freedom(
            &mut perpendicular,
            &reference,
            [false, true, true, false],
            &g,
            make
        ));
        let (_, direction) = line_of(&perpendicular, &g);
        assert!(direction.dot(Vec2::new(1.0, 0.0)).abs() < 1.0e-12);
        // A known direction that is not perpendicular makes the info inconsistent.
        assert!(update_freedom(
            &mut parallel,
            &reference,
            [false, true, true, false],
            &g,
            make
        ));
        assert!(parallel.inconsistent);
    }

    #[test]
    fn no_position_and_no_direction_change_nothing() {
        let g = globals();
        let mut info = FixedInfo::new(node());
        let make = || new_point(Vec2::ZERO);
        assert!(!update_freedom(
            &mut info,
            &new_point(Vec2::ZERO),
            [false, false, false, false],
            &g,
            make
        ));
        assert!(info.geometry.is_some() && !info.position && !info.angle);
    }

    #[test]
    fn a_point_is_coincident_with_a_line_through_it() {
        let g = globals();
        let point = new_point(Vec2::new(3.0, 0.0));
        let line = new_line(Vec2::ZERO, Vec2::new(2.0, 0.0));
        assert!(geometries_coincident(&point, &line, g.linear, g.angular, &g));
        assert!(geometries_coincident(&line, &point, g.linear, g.angular, &g));
        let off = new_point(Vec2::new(3.0, 1.0));
        assert!(!geometries_coincident(&off, &line, g.linear, g.angular, &g));
    }

    /// `DCM2_geometries_coincident` of a point and an ellipse goes to `DCM2_ellipse_coincident_to_point`: a point on
    /// the ellipse coincides, a point off it does not, in the two orders.
    #[test]
    fn a_point_is_coincident_with_an_ellipse_through_it() {
        let g = globals();
        let ellipse = BondGeometry::new(
            GeometryKind::ELLIPSE,
            GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 2.0),
                direction: Vec2::new(0.0, 1.0),
                major_radius: 3.0,
                minor_radius: 1.0,
            },
        );
        let on = new_point(Vec2::new(1.0, 5.0));
        assert!(geometries_coincident(&on, &ellipse, g.linear, g.angular, &g));
        assert!(geometries_coincident(&ellipse, &on, g.linear, g.angular, &g));
        let off = new_point(Vec2::new(1.5, 5.0));
        assert!(!geometries_coincident(&off, &ellipse, g.linear, g.angular, &g));
    }
}
