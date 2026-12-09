//! The set g nodes of the application (task C.1ev): `DCM2_set_g_node` (0x298 bytes, constructor 0x95edc0, vtable
//! 0xe164a0) and its subclasses `DCM2_scalable_set_g_node` (0x2b8 bytes, 0x735570), `DCM2_uni_scalable_set_g_node`
//! (0x2b8 bytes, 0x738090), and `DCM2_bi_scalable_set_g_node` (0x2b8 bytes, the `DCM2_non_rigid_set` constructor
//! 0x732bd0 with the vtable 0xda2238).
//!
//! The partition `add_g` (0x650250) makes one of these nodes for the types 7 thru 10, in the unknown list of the
//! partition. Unlike a plain geometry, the add does not initialise or resolve the node, and it does not change the
//! balance of the partition.
//!
//! The geometry of a set (`make_geometry_data`, 0x5e4750) is a plain `DCM2_geometry` with no cache when option 10000
//! is off. With the option, the types 7 and 10 get a `DCM2_scalable_set` or a `DCM2_set`, which have the base
//! refresh (slot 175, 0x5b0630, no callback), and the types 8 and 9 get a `DCM2_uni_scalable_set` or a
//! `DCM2_bi_scalable_set` with the direction (0, 1) at +392, which refresh the direction from the application.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::measure::dimension_points::gm_projected_point;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;

use super::jiggle::{Jiggler, PerturbationGenerator};
use super::nodes::{FixedState, GNode, Geometry};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};

/// The key of option 10000 (`FCACHEING`).
const CACHEING: i32 = 10000;

/// The kind of a set g node: the class that the partition `add_g` (0x650250) makes for its type.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SetKind {
    /// `DCM_SCALABLE_SET` (7): a `DCM2_scalable_set_g_node`
    Scalable,
    /// `DCM_UNI_SCALABLE_SET` (8): a `DCM2_uni_scalable_set_g_node`
    UniScalable,
    /// `DCM_BI_SCALABLE_SET` (9): a `DCM2_bi_scalable_set_g_node`
    BiScalable,
    /// `DCM_SET` (10): a `DCM2_set_g_node`
    Rigid,
}

impl SetKind {
    /// Return the kind of a set type, or `None` for a type that is not a set (7 thru 10).
    #[must_use]
    pub const fn of(kind: GeometryKind) -> Option<Self> {
        match kind.0 {
            7 => Some(Self::Scalable),
            8 => Some(Self::UniScalable),
            9 => Some(Self::BiScalable),
            10 => Some(Self::Rigid),
            _ => None,
        }
    }

    /// `true` for the anisotropically scalable sets (8 and 9): slot 117 (`any_kind_of_anisotropically_scalable_set`).
    #[must_use]
    pub const fn anisotropic(self) -> bool {
        matches!(self, Self::UniScalable | Self::BiScalable)
    }
}

/// The data of a set g node, +528 thru +695.
#[derive(Clone, Debug, PartialEq)]
pub struct SetNodeData {
    /// The class of the node
    pub kind: SetKind,
    /// The member list: the set g list (+536, a `DCM2_set_g_node_list` with the name "set_glist", slot 26 of the
    /// node). [`System::set_lists`] gives the set of the list.
    pub members: Id<NodeList<GNode>>,
    /// The byte +608: the argument a6 of the constructor (`false` in `add_g`)
    pub byte_608: bool,
    /// The mean position +584: `init_common` writes (0, 0), and each `average_value` (0x960bd0) writes its result
    pub mean: Vec2,
    /// The unmovable status +528: 0 (not known), 1 (unmovable), or 2 (movable). `init_common` and `initialise`
    /// (0x961d80) write 0, and `update_unmovable_status` (slot 92, 0x95e470) writes 1 or 2.
    pub unmovable: i32,
    /// The count of the fixed members (+568): `initialise_after_constraints` (0x95e5e0) writes it
    pub fixed_members: i32,
    /// The count of the frozen members (+572): `initialise_after_constraints` (0x95e5e0) writes it
    pub frozen_members: i32,
    /// The fixed member (+576) if the set has exactly one, else `None`: `initialise_after_constraints` (0x95e5e0)
    /// writes it
    pub fixed_member: Option<Id<GNode>>,
    /// The code of the last scaling centre (+688) of a scalable set (`DCM2_non_rigid_set`): 0 the origin, 1 the
    /// default, 2 a specified geometry. The constructor (0x732bd0) writes 1, and `update_scaling_centre_cache`
    /// (slot 47, 0x7311b0) writes the result of `get_scaling_centre`. A `DCM2_set_g_node` does not use it.
    pub scaling_centre: i32,
    /// The pointer that the application gave with the code 2 (+672), else null. The original keeps it as a
    /// `DCM2_g_node *`.
    pub scaling_centre_geometry: AppPtr,
    /// The deduced scaling centre (+680) of a `DCM2_non_rigid_set`: the constructor (0x732bd0) and
    /// `DCM2_non_rigid_set::clean_up` (0x73ac70) write null, and only `deduce_scaling_centre` (0x734a70, from
    /// `process_non_rigid_sets` in `pre_process_constraints`) writes a member. Thus a member that comes after the
    /// pre-process, for example the internal point of a set drag, does not become the centre.
    pub deduced_centre: Option<Id<GNode>>,
    /// The cached scale direction (+392 of the geometry) of a `DCM2_uni_scalable_set` (0x274140) or a
    /// `DCM2_bi_scalable_set`: the geometry of a uni- or a bi-scalable set when option 10000 is on. The constructors
    /// write (0, 1), and the cache refresh (slot 175) writes the answer of the application. `None` for each other set
    /// geometry, which has no cache.
    pub direction: Option<Vec2>,
    /// The application members (+552, the count +560): `add_application_g_node` (0x95bfc0) adds a node that is not
    /// in the array at its end, and `remove_application_g_node` (0x95c180) removes it and keeps the sequence.
    pub app_members: Vec<Id<GNode>>,
    /// The repository of the passive members (+656): `move_passive_set_members` (0x960b20) writes it, and
    /// `restore_passive_set_members` (0x960b90) deletes it. Refer to the module `passive_in_set`.
    pub passive: Option<Box<super::passive_in_set::PassiveRepository>>,
}

/// The freedoms of a set: `DCM2_set_utils::dof_description` (16 bytes). The sum of the first three values is the
/// count of the freedoms.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct DofDescription {
    /// The translations (+0)
    pub translations: i32,
    /// The rotations (+4)
    pub rotations: i32,
    /// The scales (+8)
    pub scales: i32,
    /// The dword +12
    pub word_12: i32,
}

impl DofDescription {
    /// The sum of the three freedom counts. O(1).
    #[must_use]
    pub const fn total(self) -> i32 {
        self.translations.wrapping_add(self.rotations).wrapping_add(self.scales)
    }
}

impl<F: Application> System<F> {
    /// The branch of the partition `add_g(ag, false)` (0x650250) for a set type (7 thru 10): the constructor of the
    /// class, then `DCM2_g_node::update_cache(true, true, true, 0)` (0x5e41e0). O(1).
    ///
    /// The types 8 and 9 give no node if the application has no `scale_direction` (slot 127 of the frustum,
    /// `using_default_scaling_direction` 0x540e50). The node goes to the head of the unknown list of the partition
    /// `p` (the list +56, the argument of the constructor). The add does not write the byte +2428 (the balance).
    ///
    /// With option 10000, the types 8 and 9 have a cached direction, thus the refresh asks the application
    /// (`DCM_scale_direction`, refer to [`Self::read_set_direction`]).
    pub(crate) fn add_set_g_node(&mut self, p: Id<Partition>, ag: AppPtr, kind: SetKind) -> Option<Id<GNode>> {
        if kind.anisotropic() && self.app.registered_function("scale_direction") == 0 {
            return None;
        }
        let caching = self.globals.options.flag(CACHEING);
        let geometry_kind = GeometryKind(match kind {
            SetKind::Scalable => 7,
            SetKind::UniScalable => 8,
            SetKind::BiScalable => 9,
            SetKind::Rigid => 10,
        });
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(Geometry::new(geometry_kind, ag, caching), bonds);
        // `init_common` (0x95ec80): the member list "set_glist".
        let members = self.g_lists.insert(NodeList::new());
        self.set_lists.insert(members, node);
        self.g_nodes[node].app_set = Some(Box::new(SetNodeData {
            kind,
            members,
            byte_608: false,
            mean: Vec2::ZERO,
            unmovable: 0,
            fixed_members: 0,
            frozen_members: 0,
            fixed_member: None,
            scaling_centre: 1,
            scaling_centre_geometry: AppPtr::NULL,
            deduced_centre: None,
            direction: (caching && kind.anisotropic()).then_some(Vec2::new(0.0, 1.0)),
            app_members: Vec::new(),
            passive: None,
        }));
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        self.update_g_cache(node, true, 0);
        Some(node)
    }

    /// `true` if `g` is a set g node of the application (a `DCM2_set_g_node` or a subclass). O(1).
    #[must_use]
    pub fn is_app_set(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].app_set.is_some()
    }

    /// Slot 26 of a set g node (`DCM2_set_g_node::g_list`): the member list (+536). O(1).
    ///
    /// # Panics
    ///
    /// If `set` is not a set g node.
    #[must_use]
    pub fn set_members_list(&self, set: Id<GNode>) -> Id<NodeList<GNode>> {
        self.g_nodes[set]
            .app_set
            .as_ref()
            .expect("slot 26 (the member list) of a set g node")
            .members
    }

    /// The members of a set, from the head of its member list. O(m).
    #[must_use]
    pub fn set_members(&self, set: Id<GNode>) -> Vec<Id<GNode>> {
        nodes_of(&self.g_nodes, &self.g_lists, self.set_members_list(set))
    }

    /// Slot 175 of the geometry of a uni- or a bi-scalable set with a cache (`DCM2_uni_scalable_set::
    /// update_cached_value` 0x274040, `DCM2_bi_scalable_set::update_cached_value` 0x273ba0). A set with no cached
    /// direction ([`SetNodeData::direction`]) does nothing. O(1).
    ///
    /// An application geometry (slot 6 is the base `internal`, and +32 is not 0) goes to `external_aniso_scal_set_dir
    /// (false, byte +26 != 1)` (0x5bb850): the callback `DCM_scale_direction` (frustum slot 16 through
    /// `DCM2_frustum_wrapper::scale_direction`, 0x55f6d0), no rotation, then `D3U_vec2::normalise` because the manager
    /// globals byte +26 is 0. The result goes into +392.
    pub(crate) fn read_set_direction(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].app_set.as_deref().is_none_or(|d| d.direction.is_none()) {
            return;
        }
        let ag = self.geometry(g).app;
        let (_, raw) = self.app.scale_direction(ag);
        let direction = Vec2::new(raw[0], raw[1]).normalised();
        self.app_set_data_mut(g).direction = Some(direction);
    }

    /// The scale direction of a uni- or a bi-scalable set with no rotation: slot 77 (`uni_scalable_set_direction(false,
    /// normalise)`, type 8) or slot 78 (`bi_scalable_set_direction1(false, normalise)`, type 9) of its geometry. O(1).
    ///
    /// - With a cache ([`SetNodeData::direction`], `DCM2_uni_scalable_set` 0x273e70 and `DCM2_bi_scalable_set`
    ///   0x272fb0): the manager globals byte +146 is 0, thus the result is the cached direction (+392), with no
    ///   normalise.
    /// - With no cache (`DCM2_geometry::uni_scalable_set_direction` 0x274660 and `bi_scalable_set_direction1`
    ///   0x274680): `external_aniso_scal_set_dir(false, normalise)` (0x5bb850), which asks the application
    ///   (`DCM_scale_direction`) at each call.
    pub(crate) fn aniso_set_direction(&self, g: Id<GNode>, normalise: bool) -> Vec2 {
        if let Some(direction) = self.g_nodes[g].app_set.as_deref().and_then(|d| d.direction) {
            return direction;
        }
        let (_, raw) = self.app.scale_direction(self.geometry(g).app);
        let direction = Vec2::new(raw[0], raw[1]);
        if normalise { direction.normalised() } else { direction }
    }

    /// The scale direction of a uni- or a bi-scalable set in the present view: slot 77 or slot 78 of its geometry with
    /// `(true, true)`. O(1).
    ///
    /// The direction of [`Self::aniso_set_direction`] turns by the rotation (c, s) of the transform of the geometry
    /// (`DCM2_geometry::transform`) when the apply state is not 0: x' = c·x + s·y and y' = c·y − s·x.
    ///
    /// - With a cache: the cached direction turns (the packed sums `(s·y) + (c·x)` and `(c·y) + (−s·x)`), with no
    ///   normalise.
    /// - With no cache (`external_aniso_scal_set_dir(true, true)`, 0x5bb850): the direction of the application turns
    ///   only if (c, s) is not exactly (1, 0) (`apply_tr_rotation_to`, 0x5b98a0), then `D3U_vec2::normalise`.
    pub(crate) fn aniso_set_direction_turned(&self, g: Id<GNode>) -> Vec2 {
        let view = self.bond_globals().view;
        let turn = view.state.0 != 0;
        let transform = || self.geometry(g).slots.read(view.state, view.angular, view.epsilon);
        if let Some(d) = self.g_nodes[g].app_set.as_deref().and_then(|d| d.direction) {
            if !turn {
                return d;
            }
            let t = transform();
            return Vec2::new((t.s * d.y) + (t.c * d.x), (t.c * d.y) + ((-t.s) * d.x));
        }
        let (_, raw) = self.app.scale_direction(self.geometry(g).app);
        let mut d = Vec2::new(raw[0], raw[1]);
        if turn {
            let t = transform();
            if t.c != 1.0 || t.s != 0.0 {
                d = Vec2::new((t.c * d.x) + (d.y * t.s), ((-t.s) * d.x) + (d.y * t.c));
            }
        }
        d.normalised()
    }

    /// Slot 47 of a g node (`update_scaling_centre_cache`) in the refresh of the scaling centres
    /// (`DCM2_g_node_list::update_scaling_centre_cache`, 0x725da0). O(1).
    ///
    /// - A scalable set (`DCM2_non_rigid_set::update_scaling_centre_cache`, 0x7311b0): `get_scaling_centre` (0x560ed0)
    ///   asks the application (`DCM_scaling_centre`). +688 gets the code, and +672 the pointer for the code 2, else
    ///   null.
    /// - A `DCM2_set_g_node` (0x95bfb0): nothing.
    /// - Each other node (`DCM2_g_node::update_scaling_centre_cache`, 0x2835a0): slot 38 of its node data. Only the
    ///   data of a scalable spline (0x989660, [`Self::update_spline_scaling_centre_cache`]) and of a conic (0x3085c0)
    ///   act, and the port stops at the add of a scalable conic.
    ///
    /// `get_scaling_centre` gives 0 with no callback if slot 55 (`system(false)`) of the node is `true`, which an
    /// application node is not.
    pub(crate) fn update_scaling_centre_cache(&mut self, g: Id<GNode>) {
        let Some(data) = self.g_nodes[g].app_set.as_deref() else {
            if self.geometry(g).spline.is_some() {
                self.update_spline_scaling_centre_cache(g);
            }
            return;
        };
        if data.kind == SetKind::Rigid {
            return;
        }
        let ag = self.geometry(g).app;
        let (code, centre) = self.app.scaling_centre(ag);
        let code = code.0;
        let data = self.app_set_data_mut(g);
        data.scaling_centre = code;
        data.scaling_centre_geometry = if code == 2 { centre } else { AppPtr::NULL };
    }

    /// The cases 7 thru 10 of `DCM2_underdef_g_status_calc::calculate()` (0xb60640): the under-defined bits of a set
    /// from the transforms of its geometry. `d` and `a` are the distance and the angle thresholds (+40 and +48 of the
    /// calc). O(1).
    ///
    /// T' is the transform of the geometry in the state `at` (the identity for the state 0), and T the transform in the
    /// present state (the identity for the state 0, but the types 8 and 9 read the transform again with no test). The
    /// rotation of a transform is `atan2(s, c)`, or 0 if the relative resolution E is more than |s| and |c|
    /// (`DCM2_transform_2d::rotation`, 0xb1a6d0). The bits are 24 if |rot(T') − rot(T)| ≤ a is false, else 16 if the
    /// length of the difference of the translations is more than d. Then:
    ///
    /// - A scalable set (7): 64 more if the isotropic factors (slot 26 of the scale, 1.0 with no scale object) differ
    ///   by more than a.
    /// - A uni- or a bi-scalable set (8, 9): 64 more if the λ1 (slot 28) differ by more than a, and for the type 9,
    ///   0x100000 more if the λ2 (slot 29) differ by more than a.
    pub(crate) fn set_underdefined_calculate(&self, g: Id<GNode>, d: f64, a: f64, at: ApplyState) -> i32 {
        let kind = self.geometry(g).kind.0;
        let r = self.globals.resolutions;
        let read = |state: ApplyState, always: bool| {
            if state.0 != 0 || always {
                self.geometry(g).slots.read(state, r.angular, r.relative)
            } else {
                Transform2d::IDENTITY
            }
        };
        let rotation = |t: &Transform2d| {
            if r.relative > t.s.abs() && r.relative > t.c.abs() {
                0.0
            } else {
                d3u::maths::atan2(t.s, t.c)
            }
        };
        let anisotropic = matches!(kind, 8 | 9);
        let jiggled = read(at, false);
        let solved = read(self.globals.apply_state, anisotropic);
        let mut bits = if (rotation(&jiggled) - rotation(&solved)).abs() <= a {
            let moved = Vec2::new(jiggled.tx - solved.tx, jiggled.ty - solved.ty);
            16 * i32::from(moved.length() > d)
        } else {
            24
        };
        let factor = |t: &Transform2d| {
            if t.scale.kind() == 0 {
                (1.0, 1.0)
            } else if anisotropic {
                (t.scale.lambda1(), t.scale.lambda2())
            } else {
                (t.scale.iso_scale(), 1.0)
            }
        };
        if matches!(kind, 7..=9) {
            let (f1, f0) = (factor(&jiggled), factor(&solved));
            if (f1.0 - f0.0).abs() > a {
                bits += 64;
            }
            if kind == 9 && (f1.1 - f0.1).abs() > a {
                bits += 0x10_0000;
            }
        }
        bits
    }

    /// `DCM2_set_g_node::set_solved_status(f, at)` (slot 102, 0xb4ba20). O(m) in the members.
    ///
    /// The set geometry is a geometry (no type bit of 0xA703800), thus slot 103 (the base
    /// `calculate_underdefined_statuses(f, at, false, false, false)`) gives the bits c, the internal status becomes 13
    /// if c is more than 0, else 12, and +508 gets c. Then slot 102 of each member, from the head of the member list.
    pub(crate) fn set_set_solved_status(&mut self, g: Id<GNode>, f: bool, at: ApplyState) {
        let c = self.calculate_underdefined_statuses(g, f, at, false, false);
        self.set_g_status(g, if c <= 0 { 12 } else { 13 });
        self.g_nodes[g].underdefined = c;
        for m in self.set_members(g) {
            self.set_solved_status(m, f, at);
        }
    }

    /// Slot 244 of a set g node (`jiggle(jiggler, size, rotate)`). The result is `true` if the set moved. O(m) in the
    /// members.
    ///
    /// - A scalable, a uni-, or a bi-scalable set (`DCM2_non_rigid_set::jiggle`, 0x7345c0): no move if the global
    ///   fixed state is not 2, or if the free freedoms of slot 88 (`fixed_freedoms`, the base 0x733160 with `true`,
    ///   [`Self::non_rigid_set_freedoms`]) are 0. A set with no member has no freedom (`analyse_symmetries`), thus it
    ///   does not move.
    /// - A rigid set (`DCM2_set_g_node::jiggle`, 0x9638c0): no move if the set is unmovable (slot 94). Else the
    ///   perturbation generator of `size` and `rotate` makes `make_transform1((0, 0), factor)` with the factor of the
    ///   jiggler, and the jiggler counts one more. With no fixed member (slot 87), slot 236 (`transform_geometry`,
    ///   0x963590) applies the transform to each member and then to the set geometry (slot 38).
    ///
    /// # Panics
    ///
    /// For a rigid set with a fixed member (the transform from the fixed member, 0x963a6a): task C.1ev. Also as
    /// [`Self::transform_geometry`].
    pub(crate) fn jiggle_set(&mut self, g: Id<GNode>, jiggler: &mut Jiggler, size: f64, rotate: bool) -> bool {
        let data = self.app_set_data(g);
        if data.kind != SetKind::Rigid {
            return self.non_rigid_set_jiggle(g, data.kind, jiggler, size);
        }
        if self.set_unmovable(g) {
            return false;
        }
        let generator = PerturbationGenerator::new(&self.globals, size, rotate);
        let t = generator.make_transform1(Vec2::ZERO, jiggler.factor());
        jiggler.inc_jiggle_factor();
        assert!(
            self.app_set_data(g).fixed_members <= 0,
            "the jiggle of a rigid set with a fixed member (DCM2_set_g_node::jiggle, 0x963a6a) comes with task C.1ev"
        );
        for m in self.set_members(g) {
            if !self.geometry(m).is_not_geometry() {
                self.apply_transform(m, &t);
            }
        }
        self.apply_transform(g, &t);
        true
    }

    /// `DCM2_non_rigid_set::jiggle(jiggler, size, rotate)` (0x7345c0) of a scalable, a uni-, or a bi-scalable set `g`
    /// of the kind `kind`. The argument `rotate` has no effect. The result is `true` if the set moved. O(m + l² + p)
    /// for the freedoms, and O(m) for the move.
    ///
    /// 1. No move if the global fixed state is not 2, or if the free freedoms of slot 88 (`fixed_freedoms`, the base
    ///    0x733160 with `true`, [`Self::non_rigid_set_freedoms`]) are 0.
    /// 2. The second call of `fixed_freedoms` gives the free description R and the fixed description F. Three flags
    ///    go to slot 374 (`make_appropriate_jiggle`): a = R.translations > 0 or the code (+12) of R is 5, b =
    ///    R.rotations > 0, and c = R.scales > 0. The disassembly (0x7346ae thru 0x734723, and 0x73138a thru 0x73139c)
    ///    gives c to the byte +16 of the perturbation generator (the translation), b to the byte +17 (the rotation),
    ///    and a to its scale type (+24).
    /// 3. Slot 374: `DCM2_scalable_set_g_node::make_appropriate_jiggle` (0x731350) makes `make_transform1((0, 0),
    ///    factor)` with the scale type a. `DCM2_ani_scalable_set_g_node::make_appropriate_jiggle` (0x275400) has the
    ///    scale type 2·a and the scale direction e (slot 77 or 78 with `(true, true)`): `make_uni_aniso_transform((0,
    ///    0), factor, e)` for the type 8, else `make_bi_aniso_transform`. The size of the generator is `size`.
    /// 4. With F.scales = 1, R.scales = 1, and a fixed line member (`fixed_axis`, 0x734390, direction a): the
    ///    translation of T loses its part across the line, `then_translate(−((t % n)·n))` with n = (a.y, −a.x).
    /// 5. With a or b, no c, and a fixed member (`fixed_centre`, 0x7344b0, position C): T gets the translation C − S(R
    ///    C), with the rotation R of T (`(s·C.y) + (c·C.x)` and `(c·C.y) + (−s·C.x)`, packed) and its scale S (slot
    ///    24 of the scale).
    /// 6. `inc_jiggle_factor`, then slot 236 (`transform_geometry(T, false)`, [`Self::transform_geometry`]).
    fn non_rigid_set_jiggle(&mut self, g: Id<GNode>, kind: SetKind, jiggler: &mut Jiggler, size: f64) -> bool {
        if self.global_fixed_state(g) != 2 {
            return false;
        }
        let (free, _, _) = self.non_rigid_set_freedoms(g, true);
        if free.total() == 0 {
            return false;
        }
        let (r, f, _) = self.non_rigid_set_freedoms(g, true);
        let a = r.translations > 0 || r.word_12 == 5;
        let b = r.rotations > 0;
        let c = r.scales > 0;
        let factor = jiggler.factor();
        let scale_type = i32::from(a) * if kind == SetKind::Scalable { 1 } else { 2 };
        let mut generator = PerturbationGenerator::with_flags(&self.globals, c, b, scale_type);
        generator.size = size;
        let mut t = match kind {
            SetKind::Scalable => generator.make_transform1(Vec2::ZERO, factor),
            SetKind::UniScalable => {
                let e = self.aniso_set_direction_turned(g);
                generator.make_uni_aniso_transform(Vec2::ZERO, factor, e)
            }
            SetKind::BiScalable => {
                let e = self.aniso_set_direction_turned(g);
                generator.make_bi_aniso_transform(Vec2::ZERO, factor, e)
            }
            SetKind::Rigid => unreachable!("a rigid set has its own jiggle"),
        };
        if f.scales == 1
            && r.scales == 1
            && let Some(axis) = self.set_fixed_axis(g)
        {
            let n = Vec2::new(axis.y, -axis.x);
            let across = t.translation().dot(n);
            t.then_translate(-(n * across));
        }
        if (a || b)
            && !c
            && let Some(centre) = self.set_fixed_centre(g)
        {
            let x = (centre.y * t.s) + (centre.x * t.c);
            let y = (centre.y * t.c) + (centre.x * (-t.s));
            let (x, y) = t.scale.apply(x, y);
            t.then_translate(centre - Vec2::new(x, y));
        }
        jiggler.inc_jiggle_factor();
        self.transform_geometry(g, &t);
        true
    }

    /// The nodes of a g list and, after each set g node, the nodes of its member list, in the same sequence: the walk
    /// of `DCM2_g_node_list::initialise` (0x7258c0), `activate` (0x725e00), and `initialise_after_constraints`
    /// (0x726c70). Each of these functions calls the slot of a node, then walks the list of slot 26 of the node if it
    /// has one. O(n) in the nodes and the members.
    #[must_use]
    pub fn g_list_tree(&self, list: Id<NodeList<GNode>>) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            out.push(g);
            if let Some(data) = &self.g_nodes[g].app_set {
                out.extend(self.g_list_tree(data.members));
            }
        }
        out
    }

    /// `DCM2_set_g_node::initialise_after_constraints()` (slot 197, 0x95e5e0). O(m) in the members.
    ///
    /// The counts +568 and +572 get the fixed and the frozen members (the fixed state +140 is 0 or 1), and +576 the
    /// last fixed member, or null if the set has more than one. Then slot 92 (`update_unmovable_status`, 0x95e470):
    /// [`Self::update_set_unmovable_status`].
    pub(crate) fn set_initialise_after_constraints(&mut self, set: Id<GNode>) {
        let (mut fixed, mut frozen, mut last) = (0, 0, None);
        for m in self.set_members(set) {
            match self.g_nodes[m].fixed.0 {
                0 => {
                    fixed += 1;
                    last = Some(m);
                }
                1 => frozen += 1,
                _ => {}
            }
        }
        if fixed > 1 {
            last = None;
        }
        let data = self.app_set_data_mut(set);
        (data.fixed_members, data.frozen_members, data.fixed_member) = (fixed, frozen, last);
        self.update_set_unmovable_status(set);
    }

    /// `DCM2_set_g_node::update_unmovable_status()` (slot 92, 0x95e470): +528 gets 2 minus slot 367
    /// (`calculate_unmoveable_status`, [`Self::calculate_set_unmovable`]). O(m) in the members.
    pub(crate) fn update_set_unmovable_status(&mut self, set: Id<GNode>) {
        let unmovable = self.calculate_set_unmovable(set);
        self.app_set_data_mut(set).unmovable = 2 - i32::from(unmovable);
    }

    /// Slot 93 of a g node (`update_unmovable_status(state)`) after a change of its fixed state. O(m) in the members.
    ///
    /// - A set g node (0x95c630): slot 92 ([`Self::update_set_unmovable_status`]) if the state is 0 and +528 is not
    ///   1, or if the state is 2 and +528 is not 2.
    /// - Each other node (0x5e60a0): slot 93 of its set (`my_set`) with the same state, if it is a member.
    pub(crate) fn update_unmovable_status_for(&mut self, g: Id<GNode>, state: FixedState) {
        let Some(data) = self.g_nodes[g].app_set.as_deref() else {
            if let Some(set) = self.my_set(g) {
                self.update_unmovable_status_for(set, state);
            }
            return;
        };
        let current = data.unmovable;
        if (state == FixedState::FIXED && current != 1) || (state == FixedState::FREE && current != 2) {
            self.update_set_unmovable_status(g);
        }
    }

    /// Slot 94 of a set g node (`unmovable(null)`). O(m) in the members.
    ///
    /// - `DCM2_set_g_node::unmovable` (0x95e530), also of a scalable set: `true` if +528 is 1, `false` if it is 2, and
    ///   slot 367 (`calculate_set_unmovable`) if it is 0.
    /// - `DCM2_ani_scalable_set_g_node::unmovable` (0x274b10): the test of the slot 367 of the class, with no read of
    ///   +528.
    #[must_use]
    pub fn set_unmovable(&self, set: Id<GNode>) -> bool {
        let data = self.app_set_data(set);
        if data.kind.anisotropic() || data.unmovable == 0 {
            return self.calculate_set_unmovable(set);
        }
        data.unmovable == 1
    }

    /// Slot 367 of a set g node (`calculate_unmoveable_status`): `true` if the set cannot move. O(m) in the members.
    ///
    /// - `DCM2_set_g_node` (0x95d6b0): `true` if the global fixed state is not 2. Else `false` if the set has no
    ///   fixed member (slot 87, `contains_fixed` 0x95bfa0, +568 > 0), and else the fixed freedoms of
    ///   `analyse_fixed_dofs(true)` are 3.
    /// - `DCM2_scalable_set_g_node` (0x731cf0): the same, with 4 fixed freedoms.
    /// - `DCM2_ani_scalable_set_g_node` (0x274b50): slot 88 (`fixed_freedoms(&free, true)`) gives a count that is
    ///   not 0 and no free freedom ([`Self::non_rigid_set_fixed_freedoms`]).
    ///
    /// The fixed freedoms of `DCM2_set_g_node` are the dwords +4 and +8 of the description (`sar rax, 20h` and `add
    /// eax, edx` at 0x95d707), and those of the scalable set are the dwords +0, +4, and +8.
    fn calculate_set_unmovable(&self, set: Id<GNode>) -> bool {
        let data = self.app_set_data(set);
        if data.kind.anisotropic() {
            let (count, free) = self.non_rigid_set_fixed_freedoms(set, true);
            return count != 0 && free == 0;
        }
        if self.global_fixed_state(set) != 2 {
            return true;
        }
        if data.fixed_members <= 0 {
            return false;
        }
        let fixed = self.analyse_fixed_dofs(set, true);
        if data.kind == SetKind::Rigid {
            fixed.rotations.wrapping_add(fixed.scales) == 3
        } else {
            fixed.total() == 4
        }
    }

    /// Slot 88 of a set g node (`fixed_freedoms(&free, a2)`): the pair (free, result). O(m) in the members, plus the
    /// radius bonds for `fixing_by_lock`.
    ///
    /// - A rigid set (`DCM2_set_g_node::fixed_freedoms`, 0x95d0c0): a fixed set (unless `a2` is false and a lock fixes
    ///   it) and a frozen set give (0, 3). Each other set with no member gives (3, 0). A set with members gives the
    ///   result r = the dwords +4 and +8 of `analyse_fixed_dofs(a2)`, and the free count 3 − r.
    /// - A scalable, a uni-, or a bi-scalable set: [`Self::non_rigid_set_fixed_freedoms`] gives (0, 0) with no member.
    pub(crate) fn set_fixed_freedoms(&self, g: Id<GNode>, a2: bool) -> (i32, i32) {
        if self.app_set_data(g).kind != SetKind::Rigid {
            let (count, free) = self.non_rigid_set_fixed_freedoms(g, a2);
            return (free, count);
        }
        let fixed = match self.g_nodes[g].fixed {
            FixedState::FIXED => a2 || !self.fixing_by_lock(g),
            FixedState::FROZEN => true,
            _ => false,
        };
        if fixed {
            return (0, 3);
        }
        if self.set_members(g).is_empty() {
            return (3, 0);
        }
        let dofs = self.analyse_fixed_dofs(g, a2);
        let count = dofs.rotations.wrapping_add(dofs.scales);
        (3_i32.wrapping_sub(count), count)
    }

    /// Slot 200 of a set g node (`n_internal_constraints`, 0x966d20, 0x732130, and the anisotropic version): the
    /// internal constraints of the members and the bonds between them. The rows of the radius bonds of the set itself
    /// do not count. A set with no member gives 0. O(m · b) in the members and their bonds.
    ///
    /// For a rigid set (0x966d20), each member from the head adds its slot 200. Then each of its active bonds, from the
    /// head, whose d node has a variable (+128) or is an internal equal first derivative direction
    /// (`an_internal_equal_deriv1_dir`: a handler +288 and the type 49), has no bit 1 of +296, is within the set
    /// (slot 263, `within_set`), and is not on a curve length (`on_curve_length`, 0x406210) adds 1, one time
    /// for each d node (a `DCM2_auto_reset_flag`).
    ///
    /// A scalable set (0x732130) and a uni- or bi-scalable set (0x275520) first add the slot 200 of each member. Then
    /// each active bond of each member, from the head, adds 1 one time for each d node with the same tests, but
    /// without the test of a variable or of an internal equal first derivative direction: the constraints between the
    /// members of a scalable set are internal constraints.
    #[must_use]
    pub fn set_n_internal_constraints(&self, g: Id<GNode>) -> i32 {
        let members = self.set_members(g);
        if members.is_empty() {
            return 0;
        }
        let rigid = self.app_set_data(g).kind == SetKind::Rigid;
        let mut n = 0;
        let mut flagged = std::collections::HashSet::new();
        for m in members {
            n += self.n_internal_constraints(m);
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                let variable = self.v_variable_g(super::nodes::VNode::D(d)).is_some();
                let deriv1_dir = node.equal.is_some() && node.kind.0 == 49;
                if (!rigid || variable || deriv1_dir)
                    && node.flags & 2 == 0
                    && self.within_set(d)
                    && !self.on_curve_length(d)
                    && flagged.insert(d)
                {
                    n += 1;
                }
            }
        }
        n
    }

    /// `DCM2_d_node::on_curve_length()` (0x406210): a PARAMETER_VALUE (46) whose p node (`DCM2_g_node::parameter_node`
    /// of its first end) has a bond of a d node of the type 25. O(n) in the p nodes of the first end.
    pub(crate) fn on_curve_length(&self, d: Id<super::nodes::DNode>) -> bool {
        self.d_nodes[d].kind.0 == 46
            && self
                .parameter_node_of_value(d)
                .is_some_and(|pn| self.d_nodes[self.bonds[self.p_nodes.nodes[pn].bond].d_node].kind.0 == 25)
    }

    /// `DCM2_non_rigid_set::fixed_freedoms(&free, a2)` (slot 88, 0x732ad0): the fixed freedoms of a scalable, a uni-,
    /// or a bi-scalable set, and the free freedoms, as (count, free). O(m + l² + p) in the members.
    fn non_rigid_set_fixed_freedoms(&self, set: Id<GNode>, a2: bool) -> (i32, i32) {
        let (free, _, count) = self.non_rigid_set_freedoms(set, a2);
        (count, free.total())
    }

    /// `DCM2_non_rigid_set::fixed_freedoms(&free, &fixed, a2)` (0x733160, and the same steps in 0x732ad0): the free
    /// description, the fixed description, and the result. O(m + l² + p) in the members.
    ///
    /// 1. The free description is `analyse_symmetries` ([`Self::analyse_symmetries`]), and the fixed description is
    ///    {0, 0, 0, 1}. With no freedom, the result is 0.
    /// 2. A fixed set (+140 is 0) with `a2`, or with no lock that fixes it, gives the result of the freedom count, and
    ///    the free description becomes {0, 0, 0, 1}.
    /// 3. Else the fixed description is `analyse_fixed_dofs(a2)` ([`Self::analyse_fixed_dofs`]). The free description
    ///    loses it (`dof_description::operator-=`, 0x968eb0, the dwords +0 to +8), and the result is its count.
    pub(crate) fn non_rigid_set_freedoms(&self, set: Id<GNode>, a2: bool) -> (DofDescription, DofDescription, i32) {
        let none = DofDescription {
            translations: 0,
            rotations: 0,
            scales: 0,
            word_12: 1,
        };
        let mut free = self.analyse_symmetries(set);
        let total = free.total();
        if total == 0 {
            return (free, none, 0);
        }
        if self.g_nodes[set].fixed == FixedState::FIXED && (a2 || !self.fixing_by_lock(set)) {
            return (none, none, total);
        }
        let fixed = self.analyse_fixed_dofs(set, a2);
        free.translations = free.translations.wrapping_sub(fixed.translations);
        free.rotations = free.rotations.wrapping_sub(fixed.rotations);
        free.scales = free.scales.wrapping_sub(fixed.scales);
        (free, fixed, fixed.total())
    }

    /// `DCM2_set_g_node::single_active_node()` (slot 233, 0x95c6e0): `true` if the set has exactly one active member.
    /// O(m) in the members, plus their bonds.
    ///
    /// From the head of the member list, a fixed member (+140 is 0) of a free set, or a member with a really active
    /// bond (`no_really_active(false)` gives `false`), is active. The walk stops at the second active member. The
    /// state +648 caches the result while a `DCM2_single_active_state_cache` is on (the states 2 and 3). The port
    /// computes the result at each call: the members and their bonds do not change while the cache is on.
    #[must_use]
    pub fn single_active_node(&self, set: Id<GNode>) -> bool {
        let free_set = self.g_nodes[set].fixed != FixedState::FIXED;
        let mut active = 0;
        for m in self.set_members(set) {
            let fixed = self.g_nodes[m].fixed == FixedState::FIXED && free_set;
            if fixed || !self.no_really_active(m) {
                active += 1;
                if active == 2 {
                    return false;
                }
            }
        }
        active == 1
    }

    /// The data of a set g node.
    ///
    /// # Panics
    ///
    /// If `set` is not a set g node.
    #[must_use]
    pub fn app_set_data(&self, set: Id<GNode>) -> &SetNodeData {
        self.g_nodes[set].app_set.as_deref().expect("the data of a set g node")
    }

    /// The data of a set g node, to change it.
    ///
    /// # Panics
    ///
    /// If `set` is not a set g node.
    pub fn app_set_data_mut(&mut self, set: Id<GNode>) -> &mut SetNodeData {
        self.g_nodes[set]
            .app_set
            .as_deref_mut()
            .expect("the data of a set g node")
    }

    /// Slot 77 of a set g node, `DCM2_set_g_node::set_t_statuses(status)` (0x732050): each member that is not fixed
    /// (+140 is not 0), from the head of the member list, then the set itself, gets the worst t status `status`
    /// (`set_worst_t_status`). O(m) in the members.
    pub(crate) fn set_t_statuses(&mut self, set: Id<GNode>, status: crate::model::status::TStatus) {
        for m in self.set_members(set) {
            if self.g_nodes[m].fixed.0 != 0 {
                self.set_worst_t_status(m, status);
            }
        }
        self.set_worst_t_status(set, status);
    }

    /// `DCM2_set_g_node::average_value(flag)` (0x960bd0) with `flag` = `!project_lines`: the mean of the positions of
    /// the members, which the function also writes into +584 ([`SetNodeData::mean`]). O(m) in the members.
    ///
    /// The position of a member is slot 169 of its geometry (`value(true)`). With `project_lines` (the flag
    /// `false`), the position of a line is the projection of (0, 0) onto the line (`DCM2_gm_projected_point`). The
    /// sum goes from the head of the member list, then `D3U_vec2::operator/=` divides each component by the count. A
    /// set with no member gives (0, 0).
    pub(crate) fn set_average_value(&mut self, set: Id<GNode>, project_lines: bool) -> Vec2 {
        let members = self.set_members(set);
        let mut sum = Vec2::ZERO;
        if !members.is_empty() {
            let globals = self.bond_globals();
            for &m in &members {
                let geometry = self.bond_geometry(m);
                let mut value = geometry.value(&globals.view);
                if project_lines && geometry.kind == GeometryKind::LINE {
                    value = gm_projected_point(Vec2::ZERO, &geometry, &globals).0;
                }
                sum = sum + value;
            }
            #[expect(
                clippy::cast_precision_loss,
                reason = "the original converts the int count to a double"
            )]
            let count = members.len() as f64;
            sum = Vec2::new(sum.x / count, sum.y / count);
        }
        if let Some(data) = self.g_nodes[set].app_set.as_mut() {
            data.mean = sum;
        }
        sum
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::GType;

    use super::SetKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn a_set_goes_to_the_unknown_list_with_no_read_and_no_member() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::Set));
        app.shapes.insert(2, Shape::Set(GType::ScalableSet));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let rigid = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let scalable = s.add_g(AppPtr::from_addr(2)).expect("a scalable set");
        assert_eq!(s.app.take_log(), ["g_identify(1)", "g_identify(2)"]);
        let unknown = s.partitions[s.main].unknown;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown), [scalable, rigid]);
        assert_eq!(s.app_set_data(rigid).kind, SetKind::Rigid);
        assert_eq!(s.app_set_data(scalable).kind, SetKind::Scalable);
        assert!(s.set_members(rigid).is_empty());
        // A set gets a creation number, as a geometry.
        assert_eq!(s.geometry(rigid).creation_number, 1);
    }

    #[test]
    fn a_uni_scalable_set_needs_the_scale_direction_of_the_application() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::UniScalableSet));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        // The test application registers no `scale_direction`: `using_default_scaling_direction` is true.
        assert!(s.add_g(AppPtr::from_addr(1)).is_none());
    }

    #[test]
    fn the_unmovable_status_of_an_empty_set_follows_its_fixed_state() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::Set));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        s.set_initialise_after_constraints(set);
        assert_eq!(s.app_set_data(set).unmovable, 2);
        assert!(!s.unmovable(set));
        s.set_fixed_state(set, FixedState::FIXED, 1);
        assert_eq!(s.app_set_data(set).unmovable, 1);
        assert!(s.unmovable(set));
        assert_eq!(s.set_average_value(set, true), d3u::geom::Vec2::ZERO);
    }

    /// A set of the type `kind` (app 1) with the points 2 and 3 as members and the DISTANCE 10 between them. Return
    /// the system and the set.
    fn set_with_a_distance(kind: GType) -> (System<TestApp>, crate::model::arena::Id<crate::system::nodes::GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(kind));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (dcm_types::enums::DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let p = [2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.add_d(AppPtr::from_addr(10), p[0], p[1]).expect("a dimension");
        s.add_to_set(p[0], set);
        s.add_to_set(p[1], set);
        (s, set)
    }

    #[test]
    fn the_distance_between_the_members_is_internal_only_in_a_scalable_set() {
        let (s, set) = set_with_a_distance(GType::ScalableSet);
        // The d node counts one time, although it is on the active bonds of the two members.
        assert_eq!(s.set_n_internal_constraints(set), 1);
        let (s, set) = set_with_a_distance(GType::Set);
        // A rigid set counts only a d node with a variable or an internal equal first derivative direction.
        assert_eq!(s.set_n_internal_constraints(set), 0);
    }
}
