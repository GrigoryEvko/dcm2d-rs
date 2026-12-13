//! The merges of the type classes (notes 124.8, task B.5, part u): `DCM2_type_class::include` (slot 35), the
//! perpendicular links of the direction classes (slots 29 and 31), `detect_contradicted_directions`, and the passive
//! state of the bond items.
//!
//! A `Vec` keeps the order of a circular list from its head. A walk of the original with a count and the next
//! pointers (`tidy_perpendiculars`, `add_perpendicular`) uses [`next_in`], because an include can put items before
//! the head of the list that the walk reads.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::equivalent::full_component;
use super::internal_freedom::ConstrainedValue;
use super::{ClassFlavour, FcState, GComp, TcItem, TypeClass};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::system::no_cache::LineRead;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;

/// The constraint type PERPENDICULAR
const PERPENDICULAR: i32 = 5;
/// The constraint type ANGLE
const ANGLE: i32 = 1;
/// The constraint type DISTANCE.
const DISTANCE: i32 = 0;
/// The constraint type COINCIDENT
const COINCIDENT: i32 = 6;
/// The type bits of `DCM2_g_node::creation_number` (0x5e5290) that select slot 310 of the g node
const NOT_PLAIN_CREATION: u32 = 0x0A70_3800;
/// The maximum count of nodes of the insertion sort of `order_list` (0xb3a420): 0x118 bytes of pointers
const INSERTION_SORT_LIMIT: usize = 35;

/// The item after `t` in the circular list `items` (the next pointer +16), or `None` if `t` is not in the list.
/// O(b) for b items.
fn next_in(items: &[Id<TcItem>], t: Id<TcItem>) -> Option<Id<TcItem>> {
    let i = items.iter().position(|&x| x == t)?;
    Some(items[(i + 1) % items.len()])
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::merge_type_classes(c, g2, tt)` (0x27d660, then 0x27aa10). O(m + b) for m members and b items.
    ///
    /// With [`Self::modify_type_classes`], and two different classes of `g1` and `g2` for `c`: the class with more
    /// type nodes includes the other with slot 35 (`include_type_class`). For the same count, the class of
    /// `g2` includes the class of `g1`. The original reads a null type node if one class is missing: the port does
    /// nothing in that case. A case of the include that the port does not have marks the tables. Before a change of
    /// the classes (for example two pos classes: `can_be_merged` of 0xb3c230), the classes stay as they are.
    pub fn merge_type_classes(&mut self, p: Id<Partition>, g1: Id<GNode>, c: GComp, g2: Id<GNode>, tt: u8) {
        if !self.modify_type_classes(p) {
            return;
        }
        let t1 = self.type_classes.type_class_unchecked(g1, c, tt);
        let t2 = self.type_classes.type_class_unchecked(g2, c, tt);
        let (Some(t1), Some(t2)) = (t1, t2) else {
            return;
        };
        if t1 == t2 {
            return;
        }
        let classes = &self.type_classes.classes;
        let result = if classes[t1].members.len() > classes[t2].members.len() {
            self.include_type_class(t1, t2)
        } else {
            self.include_type_class(t2, t1)
        };
        if let Err(reason) = result {
            self.mark_type_classes_unported(p, tt, reason);
        }
    }

    /// Slot 35 (`include`) of `this` with `a1`: `DCM2_dir_type_class::include` (0xb3ae10) is
    /// [`Self::include_base`], then slot 31 ([`Self::tidy_perpendiculars_of_class`]) if the table has the byte +52.
    /// `DCM2_pos_type_class::include` (0xb3ae50) is [`Self::include_base`]. O(m + b) for m members and b items.
    ///
    /// # Errors
    ///
    /// The name of the first case that the port does not have. The classes can then be in the middle of the change:
    /// the caller writes the name into the tables, and the readers stop at it.
    pub(crate) fn include_type_class(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<(), String> {
        if this == a1 {
            return Ok(());
        }
        self.include_base(this, a1)?;
        if self.type_classes.classes[this].flavour == ClassFlavour::Dir && self.perpendiculars_tidied(this) {
            self.tidy_perpendiculars_of_class(this)?;
        }
        Ok(())
    }

    /// `DCM2_type_class::include(a1)` (0xb3abe0). O(m + b) for m members and b items.
    ///
    /// 1. Slot 36 (`can_be_merged(a1)`, [`Self::can_be_merged`]) runs first. The disassembly sends `a1` in `rsi`
    ///    (0xb3ac00).
    /// 2. Each type node of `a1`, from its head, goes to the head of the list of `this` (slot 20,
    ///    `DCM2_node::move_to_list(list, null)` 0x730010).
    /// 3. Each bond item of `a1`, from its head, goes to `this` (`DCM2_ap_node::move_to_list`, 0x61e270): an active
    ///    item goes to the head, and a passive item to the tail.
    /// 4. `DCM2_constrained_freedom::merge` (0x305220, [`Self::merge_constrained_geometry`]). A change to the state 5
    ///    sets the byte +12 of the types tables.
    /// 5. [`Self::order_list`].
    /// 6. If slot 36 gave `true`: a state that is not 5 and slot 43 (`satisfied(true)`, [`Self::satisfied`]) `false`
    ///    give `overdefine`. If slot 36 gave `false`: `overdefine` ([`Self::overdefine_class`]).
    ///
    /// The class `a1` stays in its table with no type node and no item, until `erase_empty_classes` or a tidy.
    ///
    /// # Errors
    ///
    /// As [`Self::include_type_class`].
    pub(crate) fn include_base(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<(), String> {
        if this == a1 {
            return Ok(());
        }
        let mergeable = self.can_be_merged(this, a1)?;
        self.merge_states(this, a1)?;
        let (tt, index) = {
            let c = &self.type_classes.classes[this];
            (c.tt, c.index)
        };
        let members = std::mem::take(&mut self.type_classes.classes[a1].members);
        for g in members {
            self.type_classes.classes[this].members.insert(0, g);
            self.type_classes.type_nodes.insert((g, tt, index), this);
        }
        let items = std::mem::take(&mut self.type_classes.classes[a1].items);
        self.type_classes.classes[a1].active_items = 0;
        for t in items {
            self.type_classes.items[t].class = this;
            let passive = self.type_classes.items[t].passive;
            let c = &mut self.type_classes.classes[this];
            if passive {
                c.items.push(t);
            } else {
                c.items.insert(0, t);
                c.active_items += 1;
            }
        }
        let before = self.type_classes.classes[this].state;
        self.merge_constrained_geometry(this, a1)?;
        self.note_contradiction(this, before);
        self.order_list(this)?;
        let state = self.type_classes.classes[this].state;
        if !mergeable || (state != FcState::Contradicted && !self.satisfied(this)?) {
            self.overdefine_class(this);
        }
        Ok(())
    }

    /// `DCM2_constrained_freedom::overdefine()` (0x3021f0) of the class: the state becomes 5, and a change sets the
    /// byte +12 of the types tables. O(1).
    pub(crate) fn overdefine_class(&mut self, class: Id<TypeClass>) {
        let before = self.type_classes.classes[class].state;
        self.type_classes.classes[class].state = FcState::Contradicted;
        self.note_contradiction(class, before);
    }

    /// The byte +12 of the types tables of `class` becomes 1 if the state of the class changed from `before` to 5
    /// (the debug text "Contradicted state" of 0xb3abe0). O(1).
    fn note_contradiction(&mut self, class: Id<TypeClass>, before: FcState) {
        let c = &self.type_classes.classes[class];
        if c.state == FcState::Contradicted && before != FcState::Contradicted {
            let key = (c.partition, c.tt);
            self.type_classes.tables.entry(key).or_default().contradicted = true;
        }
    }

    /// `DCM2_constrained_geometry::merge(a1)` (0x303020) of the freedoms of the two classes. O(1).
    ///
    /// 1. The states (3, 3) compare the first copies of the two geometries ([`Self::copies_identical`]): the same
    ///    geometry keeps the state, and a different geometry gives the state 5.
    /// 2. The states 2 and 3 with a different state of `a1`, and the state 4, merge the states (`DCM2_merge_fcs`).
    /// 3. The states 0, 1, and 5 merge the states, and a result of 2 thru 4 copies the freedom of `a1` (its geometry).
    ///
    /// # Errors
    ///
    /// As [`Self::merge_states`]. Then the classes do not change.
    pub(crate) fn merge_constrained_geometry(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<(), String> {
        if self.type_classes.classes[this].flavour == ClassFlavour::Vector {
            self.merge_vector_classes(this, a1);
            return Ok(());
        }
        self.merge_states(this, a1)?;
        let (a, b) = (
            self.type_classes.classes[this].state,
            self.type_classes.classes[a1].state,
        );
        if (a, b) == (FcState::Fixed, FcState::Fixed) {
            if !self.copies_identical(this, a1)? {
                self.type_classes.classes[this].state = FcState::Contradicted;
            }
            return Ok(());
        }
        let merged = a.merge(b);
        let copy = matches!(a, FcState::Free | FcState::PartiallyDefined | FcState::Contradicted)
            && matches!(merged, FcState::Defined | FcState::Fixed | FcState::Frozen);
        let (geometry, solved, value) = {
            let c = &self.type_classes.classes[a1];
            (c.constrained_geometry, c.solved.clone(), c.scalar_value)
        };
        let c = &mut self.type_classes.classes[this];
        c.state = merged;
        if copy {
            c.constrained_geometry = geometry;
            c.solved = solved;
            c.scalar_value = value;
        }
        Ok(())
    }

    /// The check of the states of [`Self::merge_constrained_geometry`] before the include changes the classes. O(1).
    ///
    /// # Errors
    ///
    /// For the states (3, 3), as [`Self::copies_identical`].
    ///
    /// # Panics
    ///
    /// For the states (2, 2): refer to [`Self::freedoms_can_be_merged`].
    pub(crate) fn merge_states(&self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<(), String> {
        // `DCM2_constrained_vector::merge` (0x305020) of a vector class has each case.
        if self.type_classes.classes[this].flavour == ClassFlavour::Vector {
            return Ok(());
        }
        let states = (
            self.type_classes.classes[this].state,
            self.type_classes.classes[a1].state,
        );
        match states {
            (FcState::Defined, FcState::Defined) => panic!("{TWO_DEFINED_CLASSES}"),
            (FcState::Fixed, FcState::Fixed) => self.copies_identical(this, a1).map(|_| ()),
            _ => Ok(()),
        }
    }

    /// `DCM2_constrained_freedom::can_be_merged(a1)` (0x304c00) of the geometry freedoms of two classes:
    /// `DCM2_constrained_geometry::can_be_merged(a1)` (0x3033e0). O(1).
    ///
    /// The states (3, 3) compare the first copies of the two geometries at +72 ([`Self::copies_identical`]). The
    /// states (2, 2) compare the three copies at +72, +88, and +104, with a stop at the first difference. The other
    /// states give `true` if the merge of the states (`DCM2_merge_fcs`) is not 5. The `DCM2_apply_transforms` of the
    /// function (the status 1) changes no value that the port reads.
    ///
    /// # Errors
    ///
    /// For the states (3, 3), as [`Self::copies_identical`].
    ///
    /// # Panics
    ///
    /// For the states (2, 2): the port does not write the state 2 (only `DCM2_merge_fcs` of a state 2 gives it), thus
    /// no scenario reaches the compare of the three copies.
    pub(crate) fn freedoms_can_be_merged(&self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        let (a, b) = (
            self.type_classes.classes[this].state,
            self.type_classes.classes[a1].state,
        );
        match (a, b) {
            (FcState::Defined, FcState::Defined) => panic!("{TWO_DEFINED_CLASSES}"),
            (FcState::Fixed, FcState::Fixed) => self.copies_identical(this, a1),
            _ => Ok(a.merge(b) != FcState::Contradicted),
        }
    }

    /// `DCM2_geo_2d::identical(mg, other)` (0x56a5a0, then 0x569d50) of the first copies (+72) of the constrained
    /// geometries of two fixed classes. O(1).
    ///
    /// The copies of two classes of different kinds (slot 4, `g_comp`) are not identical. The kind of the class
    /// selects the compare. A direction class (1) holds a `DCM2_dir_2d` (vtable 0xd92c00): with u and v the
    /// directions of the copies ([`Self::copy_direction`]), the result is `A > |u × normalise(v)|`
    /// (`DCM2_vec_2d::parallel`, 0xb7fe90, `comisd` with `setnbe`), and A is the angular resolution (manager globals
    /// +96). The `DCM2_dir_2d` constructor of v normalises it again (`D3U_vec2::normalise`, 0xb5f710).
    ///
    /// Measured with `gdb` at 0x3033e0 and 0x303491: in `x2_comsol_mirror` (the solves 7 thru 11), in
    /// `x2_comsol_circles` (26 calls), and in 55 generated models (290 calls, the seeds that stopped at this compare),
    /// each copy of a direction class is (1.0, 0.0) and the result is 1. The g2 globals status is 1 at each call.
    ///
    /// A position class (512) holds a `DCM2_pos_2d` (vtable 0xd92e48) of slot 1352 of the geometry
    /// ([`Self::copy_position`]): the result is `L > length(p − q)` for the positions p of `this` and q of `a1`, and L
    /// is the linear resolution (manager globals +88).
    ///
    /// The other classes (for example the `DCM2_ray_2d` of 1025, the `DCM2_cir_2d` of 514, and the `DCM2_ell_2d` of
    /// 519) compare the views of [`Self::class_copy`] with [`super::equivalent::GeoView::identical`].
    ///
    /// # Errors
    ///
    /// [`IDENTICAL_GEOMETRIES_MARK`] for a view or a compare that the port does not have (for example a rational
    /// spline of 16385, or a part child). The make of the type classes marks the tables for it.
    ///
    /// # Panics
    ///
    /// For the reasons of [`Self::copy_direction`] and [`Self::copy_position`].
    pub(crate) fn copies_identical(&self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        let classes = &self.type_classes.classes;
        if let (Some(u), Some(v)) = (classes[this].scalar_value, classes[a1].scalar_value) {
            return Ok(self.scalar_values_identical(this, u[0], v[0]));
        }
        let kind = classes[this].kind();
        if classes[a1].kind() != kind {
            return Ok(false);
        }
        let r = &self.globals.resolutions;
        match kind {
            GComp::DIRECTION => {
                let u = self.copy_direction(this);
                let v = self.copy_direction(a1).normalised();
                Ok(r.angular > u.cross(v).abs())
            }
            GComp::POSITION => {
                let p = self.copy_position(this);
                let q = self.copy_position(a1);
                Ok(r.linear > (p - q).length())
            }
            _ => {
                let views = self.class_copy(this).and_then(|u| Ok((u, self.class_copy(a1)?)));
                views
                    .and_then(|(u, v)| u.identical(&v, r.linear, r.angular))
                    .map_err(|_| IDENTICAL_GEOMETRIES_MARK.to_owned())
            }
        }
    }

    /// The compare of the states (3, 3) of the constrained values of two scalar classes with the first values `u` of
    /// `this` and `v` of `a1`: `DCM2_constrained_value::can_be_merged` (0x303e80) and `merge` (0x304250). O(1).
    ///
    /// The result is `T > |u − v|` (`comisd` with `jbe`, thus a NaN differs). T is the tolerance (+56) of `this`: the
    /// angular resolution (manager globals +96) for the scalar type 1, else the linear resolution (+88). The byte
    /// +104 is 0, because slot 279 (`DCM2_g_node::t_node`, 0x2775d0) of a variable g node gives null. Thus no
    /// `DCM2_map_into_range` occurs. The bytes +96 are 0 in the two values.
    pub(crate) fn scalar_values_identical(&self, this: Id<TypeClass>, u: f64, v: f64) -> bool {
        let scalar = match self.type_classes.classes[this].flavour {
            ClassFlavour::Scalar(scalar) => scalar,
            ClassFlavour::Dir | ClassFlavour::Pos | ClassFlavour::Vector => 0,
        };
        let r = &self.globals.resolutions;
        let fixed = |x: f64| ConstrainedValue::fixed(x, scalar, -1, r.linear, r.angular);
        fixed(u).can_be_merged(&fixed(v))
    }

    /// The g node of the constrained geometry of a fixed class, in the apply state 1 of the copy of the
    /// `DCM2_constrained_geometry` constructor (0x302ca0). O(1).
    ///
    /// # Panics
    ///
    /// For a class with no constrained geometry, for a class with a solved copy (the reads of the copy of
    /// `DCM2_constrained_to_excited::define_from`, 0x4ad2c0, for a direction or a position class, task B.4), and for
    /// an apply state that is not 1 (the copy in a status above 1 uses the transform of that status).
    fn copy_geometry(&self, class: Id<TypeClass>) -> Id<GNode> {
        let c = &self.type_classes.classes[class];
        assert!(
            c.solved.is_none(),
            "the direction or the position of the solved copy of DCM2_constrained_to_excited::define_from (0x4ad2c0) \
             comes with task B.4"
        );
        let g = c
            .constrained_geometry
            .expect("a fixed class has the geometry of its set_fixed_excitation");
        assert!(
            self.globals.apply_state.0 == 1,
            "the copy of DCM2_constrained_geometry (0x302ca0) in the apply state {} is not measured (task B.5, part u)",
            self.globals.apply_state.0
        );
        g
    }

    /// The position of the first copy (+72) of the constrained geometry of a position class: the `DCM2_pos_2d` of
    /// `DCM2_geo_2d::make_from` (0x56b4c0, the component 512), with slot 1352 of the geometry in the status 1: the
    /// position of a point, or the centre of a circle or an ellipse ([`Self::transformed_position`]). The assumption
    /// of [`Self::copy_direction`] applies. O(1).
    ///
    /// # Panics
    ///
    /// For the reasons of `copy_geometry`, and for a geometry that is not a point, a circle, or an ellipse with a
    /// value.
    fn copy_position(&self, class: Id<TypeClass>) -> Vec2 {
        let g = self.copy_geometry(class);
        match self.read_value(g) {
            Some(
                GeometryValue::Point { position: p }
                | GeometryValue::Circle { centre: p, .. }
                | GeometryValue::Ellipse { centre: p, .. },
            ) => self.transformed_position(g, p),
            _ => panic!(
                "slot 1352 of the geometry type {} in DCM2_geo_2d::make_from (0x56b4c0) of a position class is not \
                 measured (task B.5, part u)",
                self.geometry(g).kind.0
            ),
        }
    }

    /// The direction of the first copy (+72) of the constrained geometry of `class`: the `DCM2_dir_2d` of
    /// `DCM2_geo_2d::make_from` (0x56b4c0, the component 1) in the `DCM2_constrained_geometry` constructor (0x302ca0).
    /// O(1).
    ///
    /// The constructor copies the geometry of the g node (`DCM2_copy_geometry`), and with the g2 globals status 0 or 1
    /// it reads the copy in the status 1. Slot 172 (`direction(true, true)`, [`Self::line_direction`]) gives the
    /// direction, and the `DCM2_dir_2d` constructor (0x566340) normalises it again (`D3U_vec2::normalise`, 0xb5f710).
    ///
    /// The original keeps the value of the time of `set_fixed_excitation`. The port reads the geometry of the g node
    /// again, with no callback (the original reads the copy). Assumption: the geometry of a fixed class does not move
    /// between the make of the classes and the merge, because the two occur in one `prune_overconstrained`.
    ///
    /// # Panics
    ///
    /// For the reasons of `copy_geometry`, for a geometry that is not a line, an ellipse, or a spline with a value,
    /// and for the panics of `spline_direction`.
    pub(super) fn copy_direction(&self, class: Id<TypeClass>) -> Vec2 {
        let g = self.copy_geometry(class);
        match self.read_value(g) {
            // `DCM2_ellipse::direction` (slot 172, then slot 56 `ellipse_direction`) turns and normalises the major
            // direction (+552) as the line does.
            Some(GeometryValue::Line { direction, .. } | GeometryValue::Ellipse { direction, .. }) => {
                self.line_direction(g, direction).normalised()
            }
            // Slot 172 of the copy of a spline (`DCM2_copy_geometry::direction`, 0x5bcff0): slot 65 of the spline
            // with (false, true), the rotation of the copy in the status 1, and `D3U_vec2::normalise`. The copy has
            // the transform slots of the g node (`base_copy`, 0x5b1800).
            Some(GeometryValue::Spline) => {
                let copy = crate::construct::geometry::BondGeometry {
                    copy: true,
                    ..self.bond_geometry(g)
                };
                copy.spline_direction(&self.bond_globals().view, true, true)
                    .normalised()
            }
            _ => panic!(
                "slot 172 of the geometry type {} in DCM2_geo_2d::make_from (0x56b4c0) of a direction class is not \
                 measured (task B.5, part u)",
                self.geometry(g).kind.0
            ),
        }
    }

    /// Slot 36 (`can_be_merged(a1)`) of `this`. O(b) for b items.
    ///
    /// `DCM2_dir_type_class::can_be_merged` (0xb3bec0):
    ///
    /// 1. The same class gives `true`. A kind that is not 1 gives `false`.
    /// 2. `trust_drag_excitations` (0x27f220) is `true`, because the object at the system +3280 is null in the port.
    ///    Thus the merge of the freedoms ([`Self::freedoms_can_be_merged`]) and `between_fixed_consistent`
    ///    ([`Self::between_fixed_consistent`]) must be `true`.
    /// 3. A PERPENDICULAR between the two classes (`constrained(a1, 5, false, false, true)`,
    ///    [`Self::constrained_by`]) or an ANGLE (`non_rigidly_constrained(a1, 1, true)`,
    ///    [`Self::non_rigidly_constrained`]) gives `false`.
    /// 4. `common_set` (0xb3b510) is null: a set marks the tables in the make.
    /// 5. If `this` is fixed (the state 3), the walk of the active items of `a1` from the head (up to the first item
    ///    with +52 equal to 1, a passive item). An item of an ANGLE d node with slot 145 `true`
    ///    ([`Self::non_rigid_value`]) whose partner (+80 → +8 → +24) is in a fixed class gives `false`. An item of a
    ///    rigid ANGLE (slot 145 `false`) and each other item do not stop the walk. Then the same
    ///    walk of the items of `this` if `a1` is fixed (0xb3c008 thru 0xb3c12c). The result is `true`.
    ///
    /// Measured with `gdb` in `cad_2088_30` and in the generated models of the seeds 19053 (the profile `cad`, four
    /// calls with a fixed `a1`) and 19491 (the profile `comsol`, one call): slot 145 of each ANGLE d node is
    /// `DCM2_d_node::non_rigid_value` (0x400ac0) and gives 1. Each partner class has the state 0, thus the result is
    /// `true` and the include calls `satisfied` ([`Self::satisfied`]), which reads the direction of the fixed line.
    ///
    /// # Errors
    ///
    /// For the errors of `DCM2_pos_type_class::can_be_merged` (0xb3c230) and of
    /// `DCM2_scalar_type_class::can_be_merged` (0xb33100, `scalar_can_be_merged`). For an ANGLE item of step 5 with
    /// slot 145 `true` and no partner (the original reads a null pointer). For the errors of the steps.
    pub(crate) fn can_be_merged(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        if this == a1 {
            return Ok(true);
        }
        let classes = &self.type_classes.classes;
        if let ClassFlavour::Scalar(own) = classes[this].flavour {
            return self.scalar_can_be_merged(this, own, a1);
        }
        if classes[this].flavour == ClassFlavour::Vector {
            return self.vector_can_be_merged(this, a1);
        }
        if classes[this].flavour != ClassFlavour::Dir {
            return self.pos_can_be_merged(this, a1);
        }
        if classes[a1].kind() != GComp::DIRECTION || classes[this].kind() != GComp::DIRECTION {
            return Ok(false);
        }
        if !self.freedoms_can_be_merged(this, a1)?
            || !self.between_fixed_consistent(this, a1)?
            || self.constrained_by(this, a1, PERPENDICULAR)?.is_some()
            || self.non_rigidly_constrained(this, a1, ANGLE)?.is_some()
        {
            return Ok(false);
        }
        let classes = &self.type_classes.classes;
        for (fixed, other) in [(this, a1), (a1, this)] {
            if classes[fixed].state != FcState::Fixed {
                continue;
            }
            for &t in &classes[other].items {
                if self.type_classes.items[t].passive {
                    break;
                }
                let d = self.bonds[self.type_classes.items[t].bond].d_node;
                if self.d_nodes[d].kind.0 != ANGLE {
                    continue;
                }
                if !self.non_rigid_value(d) {
                    continue;
                }
                let Some(partner) = self.other_end_class(t) else {
                    return Err(
                        "an ANGLE item with no partner in DCM2_dir_type_class::can_be_merged (0xb3bec0) (task B.5, \
                         part u)"
                            .to_owned(),
                    );
                };
                if classes[partner].state == FcState::Fixed {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// `DCM2_scalar_type_class::can_be_merged(a1)` (0xb33100) of the scalar class `this` with the scalar type `own`
    /// (+120). O(b) for b items, as [`Self::between_fixed_consistent`].
    ///
    /// 1. A class `a1` whose component (+8, then +44) is not the scalar 0x40000, or whose scalar type (slot 27) is not
    ///    `own`, gives `false`. The caller gives `true` for the same class. The scalar type of a class that is not a
    ///    scalar class is 0 (the base slot). In the `wide` seed 34, `a1` is a pos class of the mask 0x40000 (the class
    ///    of an equal size).
    /// 2. Then the base `DCM2_type_class::can_be_merged` (0xb33060): the two components are the same, and
    ///    `trust_drag_excitations` (0x27f220) is `true` (the object at the system +3280 is null in the port). Thus the
    ///    merge of the freedoms ([`Self::freedoms_can_be_merged`]) and `between_fixed_consistent`
    ///    ([`Self::between_fixed_consistent`]) give the result.
    ///
    /// # Errors
    ///
    /// For the errors of the two steps.
    fn scalar_can_be_merged(&mut self, this: Id<TypeClass>, own: i32, a1: Id<TypeClass>) -> Result<bool, String> {
        let other = &self.type_classes.classes[a1];
        // Slot 27 (`scalar_type`) of a class that is not a scalar class is the base `DCM2_type_class::scalar_type`
        // (0xb3db20), which gives 0.
        let scalar = match other.flavour {
            ClassFlavour::Scalar(scalar) => scalar,
            ClassFlavour::Dir | ClassFlavour::Pos | ClassFlavour::Vector => 0,
        };
        if other.kind() != GComp::SCALAR || scalar != own {
            return Ok(false);
        }
        if !self.freedoms_can_be_merged(this, a1)? {
            return Ok(false);
        }
        self.between_fixed_consistent(this, a1)
    }

    /// `DCM2_pos_type_class::can_be_merged(a1)` (0xb3c230), slot 36 of a pos class. O(b) for b items.
    ///
    /// 1. The same class gives `true`. Two different kinds (the mask of the table +44) give `false`.
    /// 2. `trust_drag_excitations` is `true` (refer to [`Self::can_be_merged`]), thus the merge of the freedoms
    ///    ([`Self::freedoms_can_be_merged`]) and [`Self::between_fixed_consistent`] must be `true`.
    /// 3. If the tt of the table (+24) is not 2: `DCM2_type_class::type_class(1)` (0xb340a0) of the two classes, the
    ///    direction class of the first member of each class for a mask with the direction bit. With a direction
    ///    class of `this`, slot 36 of the two direction classes must be `true`.
    /// 4. For the masks 512 and 1025: `non_rigidly_constrained(a1, DISTANCE, true)` ([`Self::non_rigidly_constrained`])
    ///    gives `false`.
    /// 5. `common_set` (0xb3b510) is null: a set marks the tables in the make. The result is `true`.
    ///
    /// # Errors
    ///
    /// For the errors of the steps, and for a direction class of `this` with no direction class of `a1` (slot 36 of
    /// the direction class with a null argument).
    pub(crate) fn pos_can_be_merged(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        let classes = &self.type_classes.classes;
        if this == a1 {
            return Ok(true);
        }
        let kind = classes[this].kind();
        if classes[a1].kind() != kind {
            return Ok(false);
        }
        if !self.freedoms_can_be_merged(this, a1)? || !self.between_fixed_consistent(this, a1)? {
            return Ok(false);
        }
        let classes = &self.type_classes.classes;
        if classes[this].tt != 2 {
            let direction = |c: Id<TypeClass>| {
                let class = &classes[c];
                if !kind.has_sub_component(GComp::DIRECTION) {
                    return None;
                }
                let &first = class.members.first()?;
                self.type_classes
                    .type_class_unchecked(first, GComp::DIRECTION, class.tt)
            };
            if let Some(d1) = direction(this) {
                let d2 = direction(a1).ok_or_else(|| {
                    "slot 36 of a direction class with a null argument in DCM2_pos_type_class::can_be_merged (0xb3c230) \
                     (task B.5, part u)"
                        .to_owned()
                })?;
                if !self.can_be_merged(d1, d2)? {
                    return Ok(false);
                }
            }
        }
        if (kind == GComp::POSITION || kind == GComp::LINE)
            && self.non_rigidly_constrained(this, a1, DISTANCE)?.is_some()
        {
            return Ok(false);
        }
        Ok(true)
    }

    /// `DCM2_type_class::between_fixed_consistent(a1)` (0xb32ac0). O(b) for b items of the class that is not fixed.
    ///
    /// Two fixed classes (the state 3), or two classes that are not fixed, give `true`. Else F is the fixed class and
    /// C the other class. The original sets the status 1 of the g2 globals for the walk (`DCM2_apply_transforms`): the
    /// port is in that state already ([`Self::save_transforms`] makes sure of it). The walk takes each bond item of C
    /// from the head, also the passive items:
    ///
    /// 1. An item whose other end is in F, or in a class that is not fixed, goes to the next item. Else F2 is the
    ///    class of the other end.
    /// 2. A d node with a star (slot 279, `star_node`): T3 is the type class of the first bond (+120) of the third star
    ///    d node (+544) of the star (`DCM2_h_node::type_class`, [`Self::bond_type_class`]). With no T3, or a T3 that is
    ///    not fixed, the item goes to the next item. For a fixed T3, refer to the errors. Measured with `gdb` at
    ///    0xb32ba9 in the CAD models of the seeds 406, 1707, and 6035 (size 30): each of the 15 calls has a T3 with the
    ///    state 0.
    /// 3. A d node with a variable (`variable_g`, the v node +128) or an equal size (slot 77) goes to the next item.
    /// 4. Slot 144 (`exciting(true)`, [`Self::exciting_for_merge`]) `true` gives `false`.
    /// 5. `DCM2_save_transforms` (0x5f8a10, [`Self::save_transforms`]) of the g node g1 of the item and the g node g2
    ///    of its pair.
    /// 6. g1 moves onto the copy of F and g2 onto the copy of F2, then slot 107 of the d node: refer to
    ///    [`Self::move_onto_fixed_classes`]. The destructor of the save restores the transforms
    ///    ([`Self::restore_transforms`]). A d node that is not satisfied gives `false`. Else the item goes to the next
    ///    item.
    ///
    /// In the 498 generated CAD models that stopped at the move (the seeds 0 thru 19999 of the size 30), C is a free
    /// point class with a COINCIDENT item to a fixed line in a fixed line class F2 (1025), and F is a point class
    /// (512). The root of the line is 1 in 115 of the first 120 models. Measured with `gdb` at the call of geometry
    /// slot 38 (0x5c0b63) and at the result of `DCM2_geo_2d::identical` (0x5c0bb5) in the seed 23 (`cad`): the point
    /// (0x3ff6666666666667, 0x3fa999999999999a) moves by the translation (0xbff6666666666667, 0xbfa999999999999a) onto
    /// (0, 0), the line onto itself with the root 1 gives the identity (c = 1.0, the other values +0.0), and each compare
    /// gives 1. The port gives the same bits.
    ///
    /// Measured with `gdb` in `x2_comsol_model2` and `x2_comsol_polygon`: a free line class with a COINCIDENT item to a
    /// fixed point class. The two lines are in different direction alignment classes, thus the root is 0. In two other
    /// COMSOL scenarios, a free direction class with a PERPENDICULAR item to a fixed direction class takes the same
    /// path. Each call gives `true`. In the seeds 1737 (`comsol`) and 7189 (`cad`) of the generator, a non-rigid
    /// DISTANCE item to a fixed class gives `false` at step 4.
    ///
    /// # Errors
    ///
    /// For the star path of step 2 with a fixed T3 (slots 341 and 342 of the g node of the third bond, and slot 332,
    /// `g_comp_satisfied`, of the star d node), for an item with no partner, and for the errors of [`Self::save_transforms`] and of
    /// [`Self::move_onto_fixed_classes`]. These last errors start with [`MAKE_EQUIVALENT_MARK`], thus the make of the
    /// type classes marks the tables for them.
    pub(crate) fn between_fixed_consistent(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        let classes = &self.type_classes.classes;
        let fixed = |c: Id<TypeClass>| classes[c].state == FcState::Fixed;
        let (free, fixed_class) = match (fixed(this), fixed(a1)) {
            (true, false) => (a1, this),
            (false, true) => (this, a1),
            _ => return Ok(true),
        };
        let items = classes[free].items.clone();
        for t in items {
            let other = self.other_end_class(t).ok_or_else(|| {
                "a bond item with no partner in DCM2_type_class::between_fixed_consistent (0xb32ac0) (task B.5, part u)"
                    .to_owned()
            })?;
            let classes = &self.type_classes.classes;
            if other == fixed_class || classes[other].state != FcState::Fixed {
                continue;
            }
            let bond = self.type_classes.items[t].bond;
            let d = self.bonds[bond].d_node;
            if let Some(star) = self.star_of_d(d) {
                let third = self.star_data_of(star).d_nodes[2].ok_or_else(|| {
                    "a star with no third star d node (+544) in DCM2_type_class::between_fixed_consistent (0xb32ac0) \
                     (task B.5, part u)"
                        .to_owned()
                })?;
                let h3 = self.d_nodes[third].bonds[0];
                let tt = self.type_classes.classes[free].tt;
                let t3 = self.bond_type_class(h3, tt);
                if t3.is_none_or(|c| self.type_classes.classes[c].state != FcState::Fixed) {
                    continue;
                }
                return Err(
                    "the star path (slot 279) of DCM2_type_class::between_fixed_consistent (0xb32ac0) with a fixed \
                     class of the third bond (slots 341 and 342 of its g node, and g_comp_satisfied, slot 332 of the \
                     star d node) (task B.5, part u)"
                        .to_owned(),
                );
            }
            if self.dimension_has_variable(d) || self.equal_size_of_d(d).is_some() {
                continue;
            }
            if self.exciting_for_merge(d) {
                return Ok(false);
            }
            let g1 = self.bonds[bond].g_node;
            let pair = self.bonds[bond].pair.ok_or_else(|| {
                "a bond with no pair in DCM2_type_class::between_fixed_consistent (0xb32ac0) (task B.5, part u)"
                    .to_owned()
            })?;
            let g2 = self.bonds[pair].g_node;
            let mark = |e: String| format!("{MAKE_EQUIVALENT_MARK}: {e}");
            let saved = self.save_transforms(g1, g2).map_err(mark)?;
            let moved = self.move_onto_fixed_classes(d, [g1, g2], [fixed_class, other]);
            self.restore_transforms(&saved);
            if !moved.map_err(mark)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The steps 6 and 7 of [`Self::between_fixed_consistent`] for the d node `d` of an item, with the g node g1 of
    /// the item, the g node g2 of its pair, the fixed class F, and the fixed class F2 of g2. O(1) plus the callees.
    ///
    /// 1. `transform_to_coincide(g1, copy of F, kind of F, root)` ([`Self::node_transform_to_coincide`]), with the root
    ///    `relative_alignment_root(g1, G)` ([`Self::relative_alignment_root`]) if g1 is directed, else 0. G is the g
    ///    node of the constrained freedom of F (slot 5, then +48).
    /// 2. With the result `true`, the same for g2 and F2.
    /// 3. With the result `true`, slot 107 of the d node (`satisfied(0, 0, false)`, [`Self::d_node_satisfied`]) in
    ///    the moved view.
    ///
    /// The result is `false` only for a d node that is not satisfied at step 3. The caller restores the transforms.
    ///
    /// # Errors
    ///
    /// For the errors of the callees.
    fn move_onto_fixed_classes(
        &mut self,
        d: Id<crate::system::nodes::DNode>,
        nodes: [Id<GNode>; 2],
        fixed: [Id<TypeClass>; 2],
    ) -> Result<bool, String> {
        for (g, class) in nodes.into_iter().zip(fixed) {
            let c = &self.type_classes.classes[class];
            let (partition, tt, kind, geometry) = (c.partition, c.tt, c.kind(), c.constrained_geometry);
            let root = if self.directed(g) {
                let geometry = geometry.ok_or_else(|| {
                    "a fixed class with no constrained geometry in DCM2_type_class::between_fixed_consistent \
                     (0xb32ac0) (task B.5, part u)"
                        .to_owned()
                })?;
                self.relative_alignment_root(partition, tt, g, geometry)?
            } else {
                0
            };
            if kind.0 & GComp::DIRECTION.0 != 0 && root == 0 {
                return Ok(true);
            }
            let copy = self.class_copy(class)?;
            if !self.node_transform_to_coincide(g, &copy, kind, root)? {
                return Ok(true);
            }
        }
        Ok(self.d_node_satisfied(d))
    }

    /// Slot 144 (`exciting(true)`) of a plain d node in [`Self::between_fixed_consistent`]: `DCM2_d_node::exciting`
    /// (0x402650). O(n) in the g nodes (the variable test).
    ///
    /// A variable (+128) gives `false`. Slot 168 (`a_high_level_pgm_d_node`, 0x2875b0) gives 0: only the PGM d node
    /// (0x80e380) overrides it, and the port has none. Then slot 145 ([`Self::non_rigid_value`], 0x400ac0) `true`
    /// gives `true`. With `a1` true, each other case gives `false`.
    ///
    /// Measured with `gdb` at the two calls of slot 144 (0xb32c0b and 0xb32e71) in the generated models of the seeds
    /// 1737 (the profile `comsol`, one call) and 7189 (the profile `cad`, 15 calls): for a non-rigid DISTANCE with no
    /// variable and no helper object (+288), the slots 144, 145, and 168 are 0x402650, 0x400ac0, and 0x2875b0, and the
    /// result is 1. For a COINCIDENT, the same slots give 0.
    #[must_use]
    pub(crate) fn exciting_for_merge(&self, d: Id<crate::system::nodes::DNode>) -> bool {
        !self.dimension_has_variable(d) && self.non_rigid_value(d)
    }

    /// `DCM2_type_class::constrained(a1, kind, false, false, true)` (0xb34370): the bond of the first item of `this`
    /// from the head whose other end is in `a1` and whose d node has the type `kind`, or `None`. O(b) for b items.
    ///
    /// # Errors
    ///
    /// For a COINCIDENT item to `a1` in a class that is not a point class, with an `a1` that is not a point class:
    /// `offset_constrained` (0xb34830) with its offset nodes is not ported.
    pub(crate) fn constrained_by(
        &self,
        this: Id<TypeClass>,
        a1: Id<TypeClass>,
        kind: i32,
    ) -> Result<Option<Id<Bond>>, String> {
        let class = &self.type_classes.classes[this];
        for &t in &class.items {
            if self.other_end_class(t) != Some(a1) {
                continue;
            }
            let d_type = self.item_d_type(t);
            // `offset_constrained(item, a1, ..)` (0xb34830) gives null at once if the class of the partner of the
            // item (here `a1`) has the mask 512.
            if d_type == COINCIDENT
                && class.kind() != GComp::POSITION
                && self.type_classes.classes[a1].kind() != GComp::POSITION
            {
                return Err("DCM2_type_class::offset_constrained (0xb34830) (task B.5, part u)".to_owned());
            }
            if d_type == kind {
                return Ok(Some(self.type_classes.items[t].bond));
            }
        }
        Ok(None)
    }

    /// `DCM2_type_class::non_rigidly_constrained(a1, kind, true)` (0xb34dc0): the walk of the active items of `this`
    /// from the head (up to the first passive item) for an item to `a1` with a d node of the type `kind`. O(b·n) for
    /// b items and n g nodes (the variable test of slot 145).
    ///
    /// For such an item, slot 77 (`equal_size`, [`Self::equal_size_of_d`]) of the d node selects the step:
    ///
    /// - With no equal size, slot 145 ([`Self::non_rigid_value`]) `true` gives the bond of the item, and `false` goes
    ///   to the next item.
    /// - With an equal size and `a3` true: the walk of the active hes nodes of the equal size from the head
    ///   (`DCM2_equal_size_util::get_next_hes`, 0x488c80). The hes node of the d node (slot 76) goes to the next hes
    ///   node. For each other hes node, its d node (`DCM2_hes_node::dimension_node`, 0x486490) gives its first bond
    ///   (+120) and the pair of that bond. If the two bonds have a type class (`DCM2_h_node::type_class`, 0x61ef70,
    ///   [`Self::bond_type_class`]) and `non_rigidly_constrained(kind, false)` of the two classes gives a bond, the
    ///   result is the bond of the item. Else the walk goes to the next item.
    /// - With an equal size and `a3` false: the walk goes to the next item.
    ///
    /// The result is `None` after the last active item.
    ///
    /// Measured with `gdb` (a census of the return sites of `analyse_diamond`, 0x378ce0) in 12 generated COMSOL models
    /// of the seeds 290 thru 16445: a DISTANCE item to the other class with no equal size and slot 145 `true` occurs in
    /// slot 36 of two pos classes (the points of a zero diamond, and two lines), and slot 36 gives 0 each time. Thus
    /// the bond of the item is the result, as the reading tells. The item with slot 145 `false` is not measured.
    ///
    /// The walk of the hes nodes is measured with `gdb` (the sites 0xb34e86, 0xb34ec4, 0xb34f0c, and 0xb34f38) in the
    /// CAD seeds 16299, 465, and 930 and the COMSOL seeds 1300 and 1087 (size 30): 11 walks, each with one other hes
    /// node. The recursion gives a bond in the COMSOL seed 1300, and no bond in the 10 other walks.
    ///
    /// # Errors
    ///
    /// For an equal size with identicals: the util collects the hes nodes of the identicals too
    /// (`stack_all_identicals`), which the port does not have.
    pub(crate) fn non_rigidly_constrained(
        &self,
        this: Id<TypeClass>,
        a1: Id<TypeClass>,
        kind: i32,
    ) -> Result<Option<Id<Bond>>, String> {
        self.non_rigidly_constrained_by(this, a1, kind, true)
    }

    /// [`Self::non_rigidly_constrained`] with the argument `a3` (the walk of the hes nodes). O(b·h) for b items and
    /// h hes nodes, plus the recursion.
    fn non_rigidly_constrained_by(
        &self,
        this: Id<TypeClass>,
        a1: Id<TypeClass>,
        kind: i32,
        hes: bool,
    ) -> Result<Option<Id<Bond>>, String> {
        for &t in &self.type_classes.classes[this].items {
            if self.type_classes.items[t].passive {
                break;
            }
            if self.other_end_class(t) != Some(a1) || self.item_d_type(t) != kind {
                continue;
            }
            let h = self.type_classes.items[t].bond;
            let d = self.bonds[h].d_node;
            let Some(size) = self.equal_size_of_d(d) else {
                if self.non_rigid_value(d) {
                    return Ok(Some(h));
                }
                continue;
            };
            if hes && self.hes_non_rigidly_constrained(size, d, kind)? {
                return Ok(Some(h));
            }
        }
        Ok(None)
    }

    /// The walk of the hes nodes of [`Self::non_rigidly_constrained`] for the equal size `size` of the d node `d`:
    /// `true` if the two type classes of the bonds of an other active hes node give a bond with `a3` false. O(h·b).
    ///
    /// # Errors
    ///
    /// For an equal size with identicals (`DCM2_equal_size_util`, 0x486770, with `stack_all_identicals`).
    fn hes_non_rigidly_constrained(&self, size: Id<GNode>, d: Id<DNode>, kind: i32) -> Result<bool, String> {
        let identical = self
            .active_bonds(size)
            .iter()
            .any(|&h| self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0);
        if identical {
            return Err("DCM2_equal_size_util (0x486770) of an equal size with identicals in \
                 DCM2_type_class::non_rigidly_constrained (0xb34dc0) (task B.5, part u)"
                .to_owned());
        }
        let es = self.equal_size(size);
        for &other in &es.hes[..es.active] {
            if other == d {
                continue;
            }
            let [h1, h2] = self.d_nodes[other].bonds;
            let class = |h: Id<Bond>| {
                let tt = self.active_tt(self.partition_of(self.bonds[h].g_node));
                self.bond_type_class(h, tt)
            };
            let (Some(c1), Some(c2)) = (class(h1), class(h2)) else {
                continue;
            };
            if self.non_rigidly_constrained_by(c1, c2, kind, false)?.is_some() {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Slot 43 (`satisfied(true)`) of a class: `DCM2_dir_type_class::satisfied` (0xb30e40). O(m) for m members.
    ///
    /// A class with one member or less gives `true`. Then the walk of the members from the head: a member that is
    /// not unmovable (slot 94, [`Self::unmovable`]) gives `true`. Each unmovable member reads its direction (slot 172,
    /// `direction(true, true)`, a callback for a part child with no cache). The first direction is the reference, and
    /// a next direction that is not parallel to it (`DCM2_vec_2d::parallel`, 0xb7fe90: `A > |a × b|` with `setnbe`)
    /// gives `false`. Thus `order_list` puts the unmovable members first. A pos class: refer to
    /// [`Self::pos_satisfied`].
    ///
    /// # Errors
    ///
    /// For an unmovable member with the last command 4 or 7 of its partition (`DCM2_temp_move_transforms::apply_to`,
    /// 0x6ff650, if the byte +2537 is 0), for an unmovable member that is not a line or an ellipse, and for the errors
    /// of [`Self::pos_satisfied`].
    ///
    /// `DCM2_scalar_type_class::satisfied(a1)` (0xb31680) gives `true` for `a1` `true` before it reads a member. Only
    /// `a1` `false` compares the values (slot 336) of the members with the value of the head member.
    pub(crate) fn satisfied(&self, class: Id<TypeClass>) -> Result<bool, String> {
        let c = &self.type_classes.classes[class];
        if let ClassFlavour::Scalar(_) = c.flavour {
            return Ok(true);
        }
        if c.flavour == ClassFlavour::Vector {
            return Ok(self.vector_satisfied(class, true));
        }
        if c.flavour != ClassFlavour::Dir {
            return self.pos_satisfied(class);
        }
        if c.members.len() <= 1 {
            return Ok(true);
        }
        let angular = self.globals.resolutions.angular;
        let mut reference = None;
        for &g in &c.members {
            if !self.unmovable(g) {
                return Ok(true);
            }
            if self.temp_move_transform_applies(c.partition, g) {
                return Err(
                    "DCM2_temp_move_transforms::apply_to (0x6ff650) of DCM2_dir_type_class::satisfied (0xb30e40) of a \
                     node with a move transform (task B.5, part u)"
                        .to_owned(),
                );
            }
            // `DCM2_ellipse::direction` (slot 172, then slot 56 `ellipse_direction`) turns and normalises the major
            // direction (+552) as the line does. An ellipse with a cache sends no callback. Slot 172 of a spline
            // (`DCM2_parametric::direction`, 0x76d2e0) is slot 65 with (true, true).
            let d = match self.read_value(g) {
                Some(GeometryValue::Line { direction, .. } | GeometryValue::Ellipse { direction, .. }) => {
                    self.record_line_reads(g, &[LineRead::Direction]);
                    self.line_direction(g, direction)
                }
                Some(GeometryValue::Spline) => {
                    self.bond_geometry(g)
                        .spline_direction(&self.bond_globals().view, true, true)
                }
                _ => {
                    return Err(format!(
                        "slot 172 of the geometry type {} in DCM2_dir_type_class::satisfied (0xb30e40) (task B.5, part \
                         u)",
                        self.geometry(g).kind.0
                    ));
                }
            };
            match reference {
                None => reference = Some(d),
                Some(r) if !jbe(angular, r.cross(d).abs()) => {}
                Some(_) => return Ok(false),
            }
        }
        Ok(true)
    }

    /// `DCM2_pos_type_class::satisfied(true)` (0xb31960), slot 43 of a pos class. O(m) for m members.
    ///
    /// A class with one member or less gives `true`. Else the walk of the members from the head reads only the fixed
    /// members (`global_fixed_state` 0, 0x5e6490), because `a1` is `true`. The first fixed member gives the geometry
    /// to compare. Each next fixed member compares its geometry with that one (`DCM2_geometry::equivalent`), and a
    /// difference gives `false`. Thus a class with one fixed member or less gives `true`.
    ///
    /// Measured with `gdb` in `x2_comsol_model2`: each call gives 1 with no compare and no `apply_to`.
    ///
    /// # Errors
    ///
    /// For a fixed member with the last command 4 or 7 of its partition (`DCM2_temp_move_transforms::apply_to`,
    /// 0x6ff650, if the byte +2537 is 0), and for the errors of `equivalent_positions` (`DCM2_geometry::equivalent`
    /// of a second fixed member).
    pub(crate) fn pos_satisfied(&self, class: Id<TypeClass>) -> Result<bool, String> {
        let c = &self.type_classes.classes[class];
        if c.members.len() <= 1 {
            return Ok(true);
        }
        let mut first = None;
        for &g in &c.members {
            if self.global_fixed_state(g) != 0 {
                continue;
            }
            if self.temp_move_transform_applies(c.partition, g) {
                return Err(
                    "DCM2_temp_move_transforms::apply_to (0x6ff650) of DCM2_pos_type_class::satisfied (0xb31960) of a \
                     node with a move transform (task B.5, part u)"
                        .to_owned(),
                );
            }
            let Some(reference) = first else {
                first = Some(g);
                continue;
            };
            if !self.equivalent_positions(c.kind(), reference, g)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// `DCM2_geometry::equivalent(c, other, c)` (0x5cab40) of the geometries of two fixed members of a pos class of
    /// the kind `c`: `this` is the first fixed member. O(1).
    ///
    /// For the kind 512, slot 1352 (`value(true)`) gives the positions p of `this` and q of `other`, and the result
    /// is `L > length(p − q)` with the linear resolution L (manager globals +88).
    ///
    /// For a kind that is not 1, 512, or 1024 (`LABEL_5`): if the kind is the full component of the two geometry types
    /// (`DCM2_g_component(type)`, [`full_component`]), the result is `DCM2_geometry::identical(this, other, L, A,
    /// false)` ([`crate::construct::identical::identical`]), with A the angular resolution (+96). For example two
    /// lines of a line class (1025) or two circles of a circle class (514). A part child with no cache calls the
    /// application at each read of `identical`: the bond geometry records the reads (measured with `gdb` in the CAD
    /// model of the seed 17186, size 30, after `make_identical` of two part children).
    ///
    /// # Errors
    ///
    /// For the other kinds (the direction of 1, the ray of 1024, the other paths of `LABEL_5`), and for a geometry
    /// with no cache (the position reads of a part child are not measured) or with no position.
    ///
    /// # Panics
    ///
    /// As [`crate::construct::identical::identical`].
    fn equivalent_positions(&self, c: GComp, this: Id<GNode>, other: Id<GNode>) -> Result<bool, String> {
        let unported = || {
            format!(
                "DCM2_geometry::equivalent (0x5cab40) of the component {} and the geometry types {} and {} in \
                 DCM2_pos_type_class::satisfied (0xb31960) (task B.5, part u)",
                c.0,
                self.geometry(this).kind.0,
                self.geometry(other).kind.0
            )
        };
        let full = |g: Id<GNode>| full_component(self.geometry(g).kind);
        if c != GComp::POSITION && c != GComp::DIRECTION && c.0 != 1024 && full(this) == c && full(other) == c {
            let r = &self.globals.resolutions;
            let view = self.bond_globals().view;
            let (g1, g2) = (self.bond_geometry(this), self.bond_geometry(other));
            return Ok(crate::construct::identical::identical(
                &g1, &g2, r.linear, r.angular, false, &view,
            ));
        }
        if c != GComp::POSITION || self.geometry(this).frustum_reads || self.geometry(other).frustum_reads {
            return Err(unported());
        }
        let position = |g: Id<GNode>| match self.read_value(g) {
            Some(
                GeometryValue::Point { position: p }
                | GeometryValue::Circle { centre: p, .. }
                | GeometryValue::Ellipse { centre: p, .. },
            ) => Some(self.transformed_position(g, p)),
            _ => None,
        };
        let (Some(p), Some(q)) = (position(this), position(other)) else {
            return Err(unported());
        };
        Ok(self.globals.resolutions.linear > (p - q).length())
    }

    /// `DCM2_type_class::order_list()` (0xb3a420): the unmovable members (slot 94) go to the head, with the lowest
    /// creation number (slot 22, [`Self::creation_number`]) first. O(m²) for m members.
    ///
    /// The original sorts the unmovable members by their creation numbers from the highest (an insertion sort that
    /// keeps the sequence of equal numbers), then moves each one to the head in that sequence. The original calls
    /// slot 94 with a flagged set, and the port uses [`Self::unmovable`] (the null set): for a member that is not a
    /// set, the two give the same result.
    ///
    /// # Errors
    ///
    /// For more than 35 unmovable members (the original uses a quick sort with random pivots), and where
    /// [`Self::creation_number`] gives an error.
    pub(crate) fn order_list(&mut self, class: Id<TypeClass>) -> Result<(), String> {
        let fixed: Vec<Id<GNode>> = self.type_classes.classes[class]
            .members
            .iter()
            .copied()
            .filter(|&g| self.unmovable(g))
            .collect();
        if fixed.is_empty() {
            return Ok(());
        }
        if fixed.len() > INSERTION_SORT_LIMIT {
            return Err("the quick sort of DCM2_type_class::order_list (0xb3a420) (task B.5, part u)".to_owned());
        }
        let mut keyed = Vec::with_capacity(fixed.len());
        for g in fixed {
            keyed.push((self.creation_number(g)?, g));
        }
        for i in 1..keyed.len() {
            let mut j = i;
            while j > 0 && keyed[j].0 > keyed[j - 1].0 {
                keyed.swap(j, j - 1);
                j -= 1;
            }
        }
        let members = &mut self.type_classes.classes[class].members;
        for (_, g) in keyed {
            members.retain(|&x| x != g);
            members.insert(0, g);
        }
        Ok(())
    }

    /// Slot 22 of a g node: `DCM2_g_node::creation_number()` (0x5e5290), the creation number of the geometry. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry with a type bit of 0xA703800: slot 310 of the g node is not ported.
    pub(crate) fn creation_number(&self, g: Id<GNode>) -> Result<i32, String> {
        let geometry = self.geometry(g);
        // Slot 310 (`variable_g`) of a t node (`DCM2_t_node`, `DCM2_llt_node`, and `DCM2_ic_t_node`) and of a value g
        // node (`DCM2_t_value_g_node`, `DCM2_scalar_value_g_node`) is the base function (0x60e5f0), which gives null:
        // the creation number is 0 (measured on the vtables with `gdb`, task C.1pr).
        if self.g_nodes[g].t_node.is_some() || self.g_nodes[g].value_node.is_some() {
            return Ok(0);
        }
        if geometry.type_bit & NOT_PLAIN_CREATION != 0 {
            return Err("slot 310 of DCM2_g_node::creation_number (0x5e5290) (task B.5, part u)".to_owned());
        }
        Ok(geometry.creation_number)
    }

    /// Slot 29 (`add_perpendicular(a1)`) of `this`. O(b·(m + b)) for b items and m members.
    ///
    /// The base function (0x281410) of a pos class does nothing. `DCM2_dir_type_class::add_perpendicular`
    /// (0xb3b000): the same class gets `overdefine` if its state is not 5. Else, only if the table has the byte +52
    /// and the state of `this` is not 5: for the first n items of `a1` (n is the active count, which the walk reads
    /// again), an item of a PERPENDICULAR to a class C that is not `this` and has not the state 5 gives
    /// `include(C)` if `can_be_merged(C)`, then slot 31 of `this` if the byte is set. Then slot 31 of `a1`. In the
    /// make of the classes, the byte is 0, thus the function does nothing.
    ///
    /// # Errors
    ///
    /// As [`Self::include_type_class`].
    pub(crate) fn add_perpendicular(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<(), String> {
        if self.type_classes.classes[this].flavour != ClassFlavour::Dir {
            return Ok(());
        }
        if this == a1 {
            if self.type_classes.classes[this].state != FcState::Contradicted {
                self.overdefine_class(this);
            }
            return Ok(());
        }
        if !self.perpendiculars_tidied(this) || self.type_classes.classes[this].state == FcState::Contradicted {
            return Ok(());
        }
        let mut current = self.type_classes.classes[a1].items.first().copied();
        let mut i = 0;
        while let Some(t) = current {
            if i >= self.type_classes.classes[a1].active_items {
                break;
            }
            if self.item_d_type(t) == PERPENDICULAR {
                let other = self
                    .other_end_class(t)
                    .expect("the partner of an active item is not erased");
                assert!(other != a1, "a PERPENDICULAR from a direction class to itself");
                if other != this
                    && self.type_classes.classes[other].state != FcState::Contradicted
                    && self.can_be_merged(this, other)?
                {
                    self.include_type_class(this, other)?;
                }
            }
            i += 1;
            current = next_in(&self.type_classes.classes[a1].items, t);
        }
        self.tidy_perpendiculars_of_class(a1)
    }

    /// Slot 31 (`tidy_perpendiculars`) of a class. O(b·(m + b)) for b items and m members.
    ///
    /// The base function (0xb3db50) of a pos class does nothing. `DCM2_dir_type_class::tidy_perpendiculars`
    /// (0xb3ae70), if the state is not 5: for the first n items of `this` (n is the active count, which the walk
    /// reads again), an item of a PERPENDICULAR to a class P that has not the state 5 makes `this` and P
    /// perpendicular (+120 of each one). Then for the first k items of P (k is the active count of P), an item of a
    /// PERPENDICULAR to a class C that is not `this` gives, if `can_be_merged(C)`, the include of C (the base include,
    /// then slot 31 of `this` if the table has the byte +52) and the erase of C (slot 21).
    ///
    /// # Errors
    ///
    /// As [`Self::include_type_class`].
    pub(crate) fn tidy_perpendiculars_of_class(&mut self, this: Id<TypeClass>) -> Result<(), String> {
        if self.type_classes.classes[this].flavour != ClassFlavour::Dir
            || self.type_classes.classes[this].state == FcState::Contradicted
        {
            return Ok(());
        }
        let mut current = self.type_classes.classes[this].items.first().copied();
        let mut i = 0;
        while let Some(t) = current {
            if i >= self.type_classes.classes[this].active_items {
                break;
            }
            if self.item_d_type(t) == PERPENDICULAR {
                let p = self
                    .other_end_class(t)
                    .expect("the partner of an active item is not erased");
                if self.type_classes.classes[p].state != FcState::Contradicted {
                    self.type_classes.classes[this].perpendicular = Some(p);
                    self.type_classes.classes[p].perpendicular = Some(this);
                    self.merge_perpendiculars_of(this, p)?;
                }
            }
            i += 1;
            current = next_in(&self.type_classes.classes[this].items, t);
        }
        Ok(())
    }

    /// The inner walk of [`Self::tidy_perpendiculars_of_class`] on the items of the perpendicular class `p`. O(b·(m +
    /// b)) for b items and m members.
    fn merge_perpendiculars_of(&mut self, this: Id<TypeClass>, p: Id<TypeClass>) -> Result<(), String> {
        let mut current = self.type_classes.classes[p].items.first().copied();
        let mut k = 0;
        while let Some(u) = current {
            if k >= self.type_classes.classes[p].active_items {
                break;
            }
            if self.item_d_type(u) == PERPENDICULAR {
                let c = self
                    .other_end_class(u)
                    .expect("the partner of an active item is not erased");
                assert!(c != p, "a PERPENDICULAR from a direction class to itself");
                if c != this && self.can_be_merged(this, c)? {
                    self.include_base(this, c)?;
                    if self.perpendiculars_tidied(this) {
                        self.tidy_perpendiculars_of_class(this)?;
                    }
                    self.erase_type_class(c);
                }
            }
            k += 1;
            current = next_in(&self.type_classes.classes[p].items, u);
        }
        Ok(())
    }

    /// `DCM2_types_table::tidy_perpendiculars()` (0xb35b00) on the table 0 of `p` and `tt`: the erase of each class
    /// with no type node (slot 21), then slot 31 of each class from the head ([`Self::tidy_perpendiculars_of_class`]),
    /// then the byte +52 of the table becomes 1. O(k·b·(m + b)) for k classes, b items, and m members.
    ///
    /// # Errors
    ///
    /// As [`Self::include_type_class`]. The walk stops at the error.
    pub(crate) fn tidy_perpendiculars_of_table(&mut self, p: Id<Partition>, tt: u8) -> Result<(), String> {
        for class in self.type_classes.classes_of_unchecked(p, tt, 0) {
            if self.type_classes.classes[class].members.is_empty() {
                self.erase_type_class(class);
            }
        }
        for class in self.type_classes.classes_of_unchecked(p, tt, 0) {
            if self.type_classes.classes.contains(class) {
                self.tidy_perpendiculars_of_class(class)?;
            }
        }
        self.type_classes
            .tables
            .entry((p, tt))
            .or_default()
            .perpendiculars_tidied = true;
        Ok(())
    }

    /// `DCM2_types_table::detect_contradicted_directions()` (0x27f0f0) on the table 0 of `p` and `tt`: each fixed
    /// class (the state 3) from the head, with a type node and with no contradiction, gets a new flagged set with
    /// the class and `propagate_angles` ([`Self::propagate_angles`]). O(k·b) for k classes and b items.
    ///
    /// # Errors
    ///
    /// Where [`Self::propagate_angles`] gives an error. The walk stops at the error.
    pub(crate) fn detect_contradicted_directions(&mut self, p: Id<Partition>, tt: u8) -> Result<(), String> {
        for class in self.type_classes.classes_of_unchecked(p, tt, 0) {
            let c = &self.type_classes.classes[class];
            if c.state != FcState::Fixed || c.members.is_empty() || c.includes_contradiction() {
                continue;
            }
            let mut flagged = vec![class];
            let _ = self.propagate_angles(class, &mut flagged, None)?;
        }
        Ok(())
    }

    /// `DCM2_type_class::propagate_angles(F, d)` (0x27af20, the part after the push). O(b) for b items, for each
    /// class of the walk.
    ///
    /// For each item of `this` from the head, up to the first passive item: an item of a d node that is not `d`, of
    /// the type ANGLE or PERPENDICULAR, to a class C without the flag of `flagged`. A class C that is not fixed gets the
    /// flag and the recursion (a `false` result goes to the next item). Then slot 145 of the d node (the call at
    /// 0x27afe9, [`Self::non_rigid_value`]): `true` gives `force_contradicted` of `this`. The result is then `true`.
    ///
    /// Measured with `gdb` in the generated model of the seed 2591 (the profile `comsol`): slot 145 is 0x400ac0 for a
    /// PERPENDICULAR (the result 0) and for two non-rigid ANGLEs (the result 1), and `force_contradicted` runs two
    /// times. The port takes the same path two times in that model.
    ///
    /// # Errors
    ///
    /// For a rigid ANGLE (slot 145 `false`): no generated model reaches it. Where the recursion gives an error.
    pub(crate) fn propagate_angles(
        &mut self,
        this: Id<TypeClass>,
        flagged: &mut Vec<Id<TypeClass>>,
        d: Option<Id<crate::system::nodes::DNode>>,
    ) -> Result<bool, String> {
        let mut result = false;
        let items = self.type_classes.classes[this].items.clone();
        for t in items {
            if self.type_classes.items[t].passive {
                return Ok(result);
            }
            let item_d = self.bonds[self.type_classes.items[t].bond].d_node;
            let kind = self.d_nodes[item_d].kind.0;
            let Some(other) = self.other_end_class(t) else {
                continue;
            };
            if Some(item_d) == d || kind & !4 != 1 || flagged.contains(&other) {
                continue;
            }
            if self.type_classes.classes[other].state != FcState::Fixed {
                flagged.push(other);
                if !self.propagate_angles(other, flagged, Some(item_d))? {
                    continue;
                }
            }
            // `force_contradicted` (0xb32a30) for a non-rigid value. The result is 1 in the two cases (0x27aff6).
            let non_rigid = self.non_rigid_value(item_d);
            if kind == ANGLE && !non_rigid {
                return Err(
                    "slot 145 (0x400ac0) false for an ANGLE in DCM2_type_class::propagate_angles (0x27af20) is not \
                     measured (task B.5, part u)"
                        .to_owned(),
                );
            }
            if non_rigid {
                self.overdefine_class(this);
            }
            result = true;
        }
        Ok(result)
    }

    /// Slot 145 of a d node: `DCM2_d_node::non_rigid_value()` (0x400ac0). O(n) in the g nodes (the variable test).
    ///
    /// A d node with a helper object (+288, the equal distance handler of an internal distance) gives `false`. Else
    /// the result is `true` only for a dimension (`DCM2_v_node::a_dimension`, 0xb86360) with no variable (+128) and
    /// no rigid bit (+232 bit 0). Thus a PERPENDICULAR gives `false`, and a non-rigid ANGLE gives `true`.
    ///
    /// The other implementations of slot 145 are for the e nodes, the r nodes, and the v nodes (0x45beb0, 0x287d30,
    /// 0xb866e0). Read with `gdb` on the file: slot 145 (the vtable offset 0x488) of each of the 50 vtables of the d
    /// node classes is 0x400ac0. Measured with `gdb` in `cad_2088_30`: the slot 145 of each ANGLE d node in
    /// `DCM2_dir_type_class::can_be_merged` is 0x400ac0, and it gives 1.
    pub(crate) fn non_rigid_value(&self, d: Id<crate::system::nodes::DNode>) -> bool {
        if self.an_internal_equal_dimension(d) {
            return false;
        }
        crate::numeric::cache::a_dimension(self.d_nodes[d].kind)
            && !self.dimension_has_variable(d)
            && !self.d_nodes[d].rigid
    }

    /// The byte +52 of the table of `class`: `DCM2_types_table::tidy_perpendiculars` (0xb35b00) wrote 1 into the table
    /// 0. The other tables keep 0. O(1).
    fn perpendiculars_tidied(&self, class: Id<TypeClass>) -> bool {
        let c = &self.type_classes.classes[class];
        c.index == 0
            && self
                .type_classes
                .tables
                .get(&(c.partition, c.tt))
                .is_some_and(|t| t.perpendiculars_tidied)
    }

    /// The class at the other end of the bond item `t` (+80 → +8 → +24), or `None` if the partner is erased. O(1).
    pub(crate) fn other_end_class(&self, t: Id<TcItem>) -> Option<Id<TypeClass>> {
        let partner = self.type_classes.items[t].partner?;
        self.type_classes.items.get(partner).map(|x| x.class)
    }

    /// The type (+236) of the d node of the bond item `t` (+64 → +56). O(1).
    pub(super) fn item_d_type(&self, t: Id<TcItem>) -> i32 {
        self.d_nodes[self.bonds[self.type_classes.items[t].bond].d_node].kind.0
    }

    /// The part of `DCM2_h_node::passify()` (0x61db80) for the type classes: the bond item of the active tt of its
    /// class (`tc_h_node()`, 0x61e920: the g node +56 → +216) becomes passive and goes to the tail, if it is active
    /// (`DCM2_ap_node::passify`, 0x61da80). The original does this before the passify of the bond, also for a
    /// passive bond. O(b) for b items of the class.
    pub(crate) fn passify_tc_item_of_bond(&mut self, h: Id<Bond>) {
        if let Some(t) = self.active_tc_item(h) {
            self.passify_tc_item(t);
        }
    }

    /// The part of `DCM2_h_node::activate()` (0x61dbf0) for the type classes: a passive bond item of the active tt
    /// goes to the head of its list and becomes active (`DCM2_ap_node::activate`, 0x61dab0). O(b) for b items.
    pub(crate) fn activate_tc_item_of_bond(&mut self, h: Id<Bond>) {
        let Some(t) = self.active_tc_item(h) else {
            return;
        };
        if !self.type_classes.items[t].passive {
            return;
        }
        self.type_classes.items[t].passive = false;
        let c = &mut self.type_classes.classes[self.type_classes.items[t].class];
        c.items.retain(|&x| x != t);
        c.items.insert(0, t);
        c.active_items += 1;
    }

    /// The bond item of `h` for the active tt of the partition of its class, or `None`. O(1).
    fn active_tc_item(&self, h: Id<Bond>) -> Option<Id<TcItem>> {
        (0..3).find_map(|tt| {
            let t = *self.type_classes.bond_items.get(&(h, tt))?;
            let class = self.type_classes.items.get(t)?.class;
            let p = self.type_classes.classes.get(class)?.partition;
            (self.active_tt(p) == tt).then_some(t)
        })
    }
}

/// The mark of the types tables for the states (3, 3) of two classes that are not direction classes
/// ([`System::copies_identical`]: `DCM2_geo_2d::identical` of a `DCM2_pos_2d` or a `DCM2_ray_2d`).
pub(crate) const IDENTICAL_GEOMETRIES_MARK: &str =
    "DCM2_geo_2d::identical of DCM2_constrained_geometry::can_be_merged (0x3033e0) (task B.5, part u)";

/// The start of each error of the move of [`System::between_fixed_consistent`] onto the fixed classes
/// (`DCM2_geometry::make_equivalent` and its views). The make of the type classes marks the tables for it.
pub(crate) const MAKE_EQUIVALENT_MARK: &str =
    "DCM2_geometry::make_equivalent of DCM2_g_node::transform_to_coincide (0x591c80)";

/// The stop of [`System::freedoms_can_be_merged`] and [`System::merge_states`] for two classes with the state 2
const TWO_DEFINED_CLASSES: &str = "DCM2_constrained_geometry::can_be_merged (0x3033e0) and merge (0x303020) of two \
                                   defined classes (the three copies) come with task B.5, part u";

#[cfg(test)]
mod tests {
    use super::super::{ClassFlavour, FcState, GComp, TypeClass};
    use d3u::geom::Vec2;

    use super::{IDENTICAL_GEOMETRIES_MARK, next_in};
    use crate::model::arena::Id;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::TestApp;
    use crate::system::type_classes::make::tests::with_classes;

    /// The model of [`with_dir_classes`]: the system, the points, the three direction classes, and the DISTANCE
    type DirModel = (System<TestApp>, Vec<Id<GNode>>, [Id<TypeClass>; 3], Id<DNode>);

    /// The model of `p4_relative_transform` with the classes, and three free direction classes: A of the point 7,
    /// B of the relative transform node, and C of the point 6. The fourth value is the DISTANCE (1, 7).
    fn with_dir_classes() -> DirModel {
        let (mut s, g, node, _) = with_classes();
        let main = s.main;
        let mut classes = Vec::new();
        for x in [g[6], node, g[5]] {
            s.make_new_type_class(main, x, GComp::DIRECTION, 0);
            classes.push(
                s.type_classes
                    .type_class(x, GComp::DIRECTION, 0)
                    .expect("a direction class"),
            );
        }
        let h = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[6]].bonds)[0];
        let distance = s.bonds[h].d_node;
        (s, g, [classes[0], classes[1], classes[2]], distance)
    }

    /// Make `d` a PERPENDICULAR, and give it a pair of bond items in the classes `a` and `b`.
    fn perpendicular(s: &mut System<TestApp>, d: Id<DNode>, a: Id<TypeClass>, b: Id<TypeClass>) {
        s.d_nodes[d].kind = ConstraintKind(5);
        let [h1, h2] = s.d_nodes[d].bonds;
        let x = s.insert_tc_item(a, h1, None);
        let y = s.insert_tc_item(b, h2, None);
        s.type_classes.items[x].partner = Some(y);
        s.type_classes.items[y].partner = Some(x);
        s.type_classes.bond_items.insert((h1, 0), x);
        s.type_classes.bond_items.insert((h2, 0), y);
    }

    #[test]
    fn an_include_moves_the_members_to_the_head_and_leaves_an_empty_class() {
        let (mut s, g, [a, b, c], _) = with_dir_classes();
        assert_eq!(s.type_classes.class(a).flavour, ClassFlavour::Dir);
        assert_eq!(s.can_be_merged(a, c), Ok(true));
        assert_eq!(s.include_type_class(a, c), Ok(()));
        let tc = &s.type_classes;
        assert_eq!(tc.class(a).members, [g[5], g[6]]);
        assert_eq!(tc.type_class(g[5], GComp::DIRECTION, 0), Some(a));
        assert!(tc.class(c).members.is_empty(), "the class stays in its table");
        assert_eq!(tc.classes_of(s.main, 0, 0), [a, b, c]);
        assert_eq!(tc.class(a).state, FcState::Free);
        assert!(!tc.tables_of(s.main, 0).contradicted);
    }

    #[test]
    fn a_perpendicular_stops_the_merge_and_the_include_overdefines() {
        let (mut s, _, [a, b, _], d) = with_dir_classes();
        perpendicular(&mut s, d, a, b);
        let [h1, _] = s.d_nodes[d].bonds;
        assert_eq!(s.constrained_by(a, b, 5), Ok(Some(h1)));
        assert_eq!(s.constrained_by(a, b, 1), Ok(None));
        assert_eq!(s.non_rigidly_constrained(a, b, 1), Ok(None));
        assert_eq!(s.can_be_merged(a, b), Ok(false));
        assert_eq!(s.include_base(a, b), Ok(()));
        let tc = &s.type_classes;
        assert_eq!(tc.class(a).state, FcState::Contradicted);
        assert!(tc.tables_of(s.main, 0).contradicted);
        assert_eq!(tc.class(a).items.len(), 2, "the two items of the PERPENDICULAR");
        assert_eq!(tc.class(a).active_items, 2);
        assert!(tc.class(b).items.is_empty());
        assert!(tc.class(a).includes_contradiction());
    }

    #[test]
    fn a_non_rigid_angle_between_the_classes_stops_the_merge() {
        let (mut s, _, [a, b, c], d) = with_dir_classes();
        perpendicular(&mut s, d, a, b);
        s.d_nodes[d].kind = ConstraintKind(1);
        let [h1, _] = s.d_nodes[d].bonds;
        assert!(s.non_rigid_value(d), "slot 145 of an ANGLE with no variable");
        assert_eq!(s.non_rigidly_constrained(a, b, 1), Ok(Some(h1)), "the ANGLE to B");
        assert_eq!(s.can_be_merged(a, b), Ok(false));
        assert_eq!(s.non_rigidly_constrained(a, c, 1), Ok(None), "no item to C");
        assert_eq!(s.non_rigidly_constrained(a, b, 0), Ok(None), "not a DISTANCE");
        s.passify_tc_item(s.type_classes.bond_items[&(h1, 0)]);
        assert_eq!(
            s.non_rigidly_constrained(a, b, 1),
            Ok(None),
            "the walk stops at a passive item"
        );
    }

    #[test]
    fn slot_145_is_true_only_for_a_non_rigid_dimension_with_no_variable() {
        let (mut s, _, _, d) = with_dir_classes();
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::DISTANCE);
        assert!(s.non_rigid_value(d));
        s.d_nodes[d].rigid = true;
        assert!(!s.non_rigid_value(d), "a rigid DISTANCE");
        s.d_nodes[d].rigid = false;
        s.d_nodes[d].kind = ConstraintKind::PERPENDICULAR;
        assert!(!s.non_rigid_value(d), "a PERPENDICULAR is not a dimension");
    }

    /// A fixed class with a non-rigid ANGLE item of the other class to a free class: the walk of step 5 of
    /// `can_be_merged` (0xb3bec0) goes to the next item, as `gdb` measured in the generated model of the seed 19053.
    #[test]
    fn a_fixed_class_and_an_angle_to_a_free_class_can_be_merged() {
        let (mut s, _, [a, b, c], d) = with_dir_classes();
        perpendicular(&mut s, d, a, b);
        s.d_nodes[d].kind = ConstraintKind(1);
        s.type_classes.classes[c].state = FcState::Fixed;
        assert!(s.non_rigid_value(d));
        assert_eq!(s.can_be_merged(c, a), Ok(true));
        assert_eq!(s.can_be_merged(a, c), Ok(true));
        // Slot 145 of a rigid ANGLE is `false`, thus step 5 does not read its partner.
        s.d_nodes[d].rigid = true;
        assert!(!s.non_rigid_value(d));
        assert_eq!(s.can_be_merged(c, a), Ok(true), "a rigid ANGLE");
        s.d_nodes[d].rigid = false;
        // With B fixed, the walk of `between_fixed_consistent` (0xb32ac0) reads slot 144 of the ANGLE before step 5:
        // the ANGLE is exciting, thus A cannot go into C.
        s.type_classes.classes[b].state = FcState::Fixed;
        assert_eq!(
            s.between_fixed_consistent(c, a),
            Ok(false),
            "slot 144 of the ANGLE to B"
        );
        assert_eq!(s.can_be_merged(c, a), Ok(false));
    }

    #[test]
    fn the_tidy_links_the_perpendicular_classes_and_merges_the_parallel_class() {
        let (mut s, g, [a, b, c], d) = with_dir_classes();
        perpendicular(&mut s, d, a, b);
        let other = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[2]].bonds)[0];
        let d2 = s.bonds[other].d_node;
        perpendicular(&mut s, d2, b, c);
        assert_eq!(s.tidy_perpendiculars_of_class(a), Ok(()));
        let tc = &s.type_classes;
        assert_eq!(tc.class(a).perpendicular, Some(b));
        assert_eq!(tc.class(b).perpendicular, Some(a));
        assert_eq!(
            tc.class(a).members,
            [g[5], g[6]],
            "C is perpendicular to B, thus parallel to A"
        );
        assert!(!tc.classes.contains(c), "the include erases C");
        assert_eq!(tc.class(a).items.len(), 2);
    }

    #[test]
    fn the_tidy_of_the_table_erases_the_empty_classes_and_sets_the_byte() {
        let (mut s, g, [a, b, c], d) = with_dir_classes();
        perpendicular(&mut s, d, a, b);
        s.type_classes.classes[c].members.clear();
        s.type_classes.type_nodes.remove(&(g[5], 0, 0));
        assert_eq!(s.tidy_perpendiculars_of_table(s.main, 0), Ok(()));
        let tc = &s.type_classes;
        assert_eq!(tc.classes_of(s.main, 0, 0), [a, b]);
        assert!(tc.tables_of(s.main, 0).perpendiculars_tidied);
        assert_eq!(tc.class(b).perpendicular, Some(a));
    }

    #[test]
    fn add_perpendicular_acts_only_after_the_tidy() {
        let (mut s, g, [a, b, c], d) = with_dir_classes();
        perpendicular(&mut s, d, b, c);
        assert!(
            s.type_classes.tables_of(s.main, 0).perpendiculars_tidied,
            "the make sets the byte at its end"
        );
        s.type_classes
            .tables
            .entry((s.main, 0))
            .or_default()
            .perpendiculars_tidied = false;
        assert_eq!(s.add_perpendicular(a, b), Ok(()));
        assert_eq!(s.type_classes.class(a).members, [g[6]], "the byte +52 is 0 in the make");
        s.type_classes
            .tables
            .entry((s.main, 0))
            .or_default()
            .perpendiculars_tidied = true;
        assert_eq!(s.add_perpendicular(a, b), Ok(()));
        let tc = &s.type_classes;
        assert_eq!(tc.class(a).members, [g[5], g[6]], "C is perpendicular to B");
        assert_eq!(tc.class(b).perpendicular, Some(a), "slot 31 of B");
        assert_eq!(s.add_perpendicular(a, a), Ok(()));
        assert_eq!(s.type_classes.class(a).state, FcState::Contradicted);
    }

    #[test]
    fn the_order_puts_the_unmovable_members_first_by_their_creation_numbers() {
        let (mut s, g, [a, ..], _) = with_dir_classes();
        s.type_classes.classes[a].members = vec![g[6], g[1], g[0]];
        let (n0, n1) = (s.creation_number(g[0]), s.creation_number(g[1]));
        assert_eq!(n0, Ok(s.geometry(g[0]).creation_number));
        assert!(n0 < n1, "the point 1 comes first");
        assert_eq!(s.order_list(a), Ok(()));
        assert_eq!(s.type_classes.class(a).members, [g[0], g[1], g[6]]);
        assert!(s.unmovable(g[0]) && !s.unmovable(g[6]));
    }

    #[test]
    fn the_satisfied_test_of_a_dir_class_compares_the_unmovable_directions() {
        let (mut s, g, [a, ..], _) = with_dir_classes();
        assert_eq!(s.satisfied(a), Ok(true), "one member");
        s.type_classes.classes[a].members = vec![g[6], g[0]];
        assert_eq!(s.satisfied(a), Ok(true), "a movable first member");
        s.type_classes.classes[a].members = vec![g[0], g[6]];
        let error = s.satisfied(a).expect_err("an unmovable point");
        assert!(error.contains("DCM2_dir_type_class::satisfied (0xb30e40)"), "{error}");
        for (x, direction) in [(g[0], Vec2::new(1.0, 0.0)), (g[1], Vec2::new(-2.0, 0.0))] {
            let geometry = s.geometry_mut(x);
            geometry.kind = GeometryKind::LINE;
            geometry.cached = Some(GeometryValue::Line {
                point: Vec2::new(0.0, 0.0),
                direction,
            });
        }
        assert!(s.unmovable(g[0]) && s.unmovable(g[1]));
        assert_eq!(s.satisfied(a), Ok(true), "an unmovable line, then a movable member");
        s.type_classes.classes[a].members = vec![g[0], g[1], g[6]];
        assert_eq!(s.satisfied(a), Ok(true), "two parallel lines");
        s.geometry_mut(g[1]).cached = Some(GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction: Vec2::new(1.0, 1.0),
        });
        assert_eq!(s.satisfied(a), Ok(false), "two lines that are not parallel");
    }

    /// Make the class `c` fixed, with the constrained geometry `g`.
    fn fix(s: &mut System<TestApp>, c: Id<TypeClass>, g: Id<GNode>) {
        s.type_classes.classes[c].state = FcState::Fixed;
        s.type_classes.classes[c].constrained_geometry = Some(g);
    }

    #[test]
    fn one_fixed_class_walks_the_items_of_the_other_class() {
        let (mut s, g, [a, b, c], d) = with_dir_classes();
        assert_eq!(s.between_fixed_consistent(a, b), Ok(true), "two free classes");
        fix(&mut s, a, g[3]);
        assert_eq!(s.between_fixed_consistent(a, b), Ok(true), "B has no item");
        perpendicular(&mut s, d, b, c);
        assert_eq!(s.between_fixed_consistent(a, b), Ok(true), "C is not fixed");
        fix(&mut s, c, g[5]);
        // The item of B goes to the fixed class C. Its g node is a point, thus the root is 0, and the kind 1 of A stops
        // `transform_to_coincide` at once.
        assert_eq!(s.between_fixed_consistent(a, b), Ok(true));
        assert_eq!(s.between_fixed_consistent(b, a), Ok(true), "the same walk");
        s.type_classes.classes[a].index = 1;
        let slots = |s: &System<TestApp>| g.iter().map(|&x| s.geometry(x).slots).collect::<Vec<_>>();
        let before = slots(&s);
        // The kind 512 of A moves the point of the item onto the point of A. The kind 1 of C with the root 0 stops the
        // second move at once. Thus the item goes to the next item, and the save restores the transforms.
        assert_eq!(s.between_fixed_consistent(a, b), Ok(true), "the kind 512 of A");
        assert_eq!(slots(&s), before, "the transforms after the walk");
        s.type_classes.classes[a].index = 0;
        s.d_nodes[d].kind = ConstraintKind(0);
        assert_eq!(
            s.between_fixed_consistent(a, b),
            Ok(false),
            "a non-rigid DISTANCE is exciting (slot 144)"
        );
        assert_eq!(
            s.between_fixed_consistent(c, b),
            Ok(true),
            "the item of B goes to the fixed argument C"
        );
    }

    #[test]
    fn the_walk_reads_the_direction_alignment_of_a_line() {
        let (mut s, g, [a, b, c], d) = with_dir_classes();
        let main = s.main;
        perpendicular(&mut s, d, b, c);
        fix(&mut s, a, g[3]);
        fix(&mut s, c, g[5]);
        let line = s.bonds[s.d_nodes[d].bonds[0]].g_node;
        s.geometry_mut(line).kind = GeometryKind::LINE;
        s.make_new_direction_alignment_class(main, line, 0);
        s.make_new_direction_alignment_class(main, g[3], 0);
        assert_eq!(s.relative_alignment_root(main, 0, line, g[3]), Ok(0));
        assert_eq!(s.between_fixed_consistent(a, b), Ok(true), "two alignment classes");
        let numbers = [line, g[3]].map(|x| s.alignment_node(main, 0, x).expect("a node").class);
        assert!(s.include_alignment_class(main, 0, numbers[0], numbers[1], 0));
        assert_eq!(s.relative_alignment_root(main, 0, line, g[3]), Ok(1), "ALIGN");
        for (x, direction) in [(line, Vec2::new(1.0, 0.0)), (g[3], Vec2::new(0.0, 1.0))] {
            let geometry = s.geometry_mut(x);
            geometry.kind = GeometryKind::LINE;
            geometry.cached = Some(GeometryValue::Line {
                point: Vec2::new(0.0, 0.0),
                direction,
            });
        }
        let before = s.geometry(line).slots;
        // The root 1 turns the line onto the direction of A (`make_equivalent`). The other end is a point, thus the
        // kind 1 of C with the root 0 stops the second move at once, and the item goes to the next item.
        assert_eq!(s.between_fixed_consistent(a, b), Ok(true), "the root 1");
        assert_eq!(s.geometry(line).slots, before, "the save restores the transforms");
        let copy = s.class_copy(a).expect("the copy of A");
        assert_eq!(s.make_equivalent(line, &copy, GComp::DIRECTION, 1), Ok(true));
        let turned = s.bond_geometry(line).line_direction(&s.bond_globals().view, true, true);
        assert!(turned.cross(Vec2::new(0.0, 1.0)).abs() < 1.0e-15, "{turned:?}");
    }

    #[test]
    fn exciting_is_true_only_for_a_non_rigid_dimension() {
        let (mut s, _, _, d) = with_dir_classes();
        s.d_nodes[d].kind = ConstraintKind(5);
        assert!(!s.exciting_for_merge(d));
        s.d_nodes[d].kind = ConstraintKind(6);
        assert!(!s.exciting_for_merge(d));
        s.d_nodes[d].kind = ConstraintKind(0);
        assert!(
            s.exciting_for_merge(d),
            "a non-rigid DISTANCE, as gdb measured in the seed 1737"
        );
        s.d_nodes[d].rigid = true;
        assert!(!s.exciting_for_merge(d), "a rigid DISTANCE");
    }

    #[test]
    fn the_satisfied_test_of_a_pos_class_compares_only_the_fixed_members() {
        let (mut s, g, ..) = with_classes();
        let main = s.main;
        let point = s
            .type_classes
            .type_class(g[0], GComp::POSITION, 0)
            .expect("the point 1");
        assert_eq!((s.global_fixed_state(g[0]), s.global_fixed_state(g[1])), (0, 0));
        assert_ne!(s.global_fixed_state(g[6]), 0);
        assert_eq!(s.satisfied(point), Ok(true), "one member");
        s.type_classes.classes[point].members = vec![g[6], g[0]];
        assert_eq!(s.satisfied(point), Ok(true), "one fixed member");
        s.type_classes.classes[point].members = vec![g[6], g[0], g[1]];
        let positions = [g[0], g[1]].map(|x| s.cached_value(x));
        let expected = match positions {
            [
                Some(GeometryValue::Point { position: p }),
                Some(GeometryValue::Point { position: q }),
            ] => s.globals.resolutions.linear > (p - q).length(),
            other => panic!("the fixed points have a cache: {other:?}"),
        };
        assert_eq!(s.satisfied(point), Ok(expected), "two fixed members");
        s.geometry_mut(g[1]).cached = s.cached_value(g[0]);
        assert_eq!(s.satisfied(point), Ok(true), "two fixed members at one position");
        s.geometry_mut(g[1]).frustum_reads = true;
        let error = s.satisfied(point).expect_err("a part child");
        assert!(error.contains("DCM2_geometry::equivalent"), "{error}");
        s.geometry_mut(g[1]).frustum_reads = false;
        s.type_classes.classes[point].members = vec![g[6], g[0]];
        s.partitions[main].last_command = 7;
        // With no move transform on the fixed members, `apply_to` does nothing.
        assert_eq!(
            s.satisfied(point),
            Ok(true),
            "the last command 7 with no move transform"
        );
        s.g_nodes[g[6]].flags |= crate::system::move_evaluate::G_MOVE_TRANSFORM;
        s.g_nodes[g[0]].flags |= crate::system::move_evaluate::G_MOVE_TRANSFORM;
        let error = s.satisfied(point).expect_err("the last command 7");
        assert!(error.contains("apply_to"), "{error}");
        s.partitions[main].move_transforms_applied = true;
        assert_eq!(s.satisfied(point), Ok(true), "the byte +2537");
    }

    #[test]
    fn the_merge_of_the_freedoms_copies_a_fixed_geometry() {
        let (mut s, g, [a, b, _], _) = with_dir_classes();
        s.type_classes.classes[b].state = FcState::Fixed;
        s.type_classes.classes[b].constrained_geometry = Some(g[0]);
        assert_eq!(s.merge_constrained_geometry(a, b), Ok(()));
        let c = s.type_classes.class(a);
        assert_eq!((c.state, c.constrained_geometry), (FcState::Fixed, Some(g[0])));
        s.type_classes.classes[a].state = FcState::Free;
        assert_eq!(s.freedoms_can_be_merged(a, b), Ok(true));
        s.type_classes.classes[a].state = FcState::Defined;
        assert_eq!(s.freedoms_can_be_merged(a, b), Ok(false));
        s.type_classes.classes[a].state = FcState::Frozen;
        s.type_classes.classes[b].state = FcState::Frozen;
        assert_eq!(s.freedoms_can_be_merged(a, b), Ok(false));
    }

    /// Make `class` a fixed class whose constrained geometry is `g`, a line with the direction `direction`.
    fn fixed_line(s: &mut System<TestApp>, class: Id<TypeClass>, g: Id<GNode>, direction: Vec2) {
        let geometry = s.geometry_mut(g);
        geometry.kind = GeometryKind::LINE;
        geometry.cached = Some(GeometryValue::Line {
            point: Vec2::new(0.0, 0.0),
            direction,
        });
        fix(s, class, g);
    }

    #[test]
    fn two_fixed_parallel_direction_classes_can_be_merged_and_keep_the_state() {
        let (mut s, g, [a, b, c], _) = with_dir_classes();
        s.globals.apply_state = ApplyState(1);
        fixed_line(&mut s, a, g[0], Vec2::new(1.0, 0.0));
        fixed_line(&mut s, b, g[1], Vec2::new(-2.0, 0.0));
        assert_eq!(s.freedoms_can_be_merged(a, b), Ok(true), "the measured case");
        assert_eq!(s.merge_constrained_geometry(a, b), Ok(()));
        let class = s.type_classes.class(a);
        assert_eq!((class.state, class.constrained_geometry), (FcState::Fixed, Some(g[0])));
        fix(&mut s, c, g[2]);
        s.type_classes.classes[c].index = 1;
        assert_eq!(s.freedoms_can_be_merged(a, c), Ok(false), "two kinds are not identical");
        s.type_classes.classes[a].index = 3;
        s.type_classes.classes[c].index = 3;
        assert_eq!(
            s.freedoms_can_be_merged(a, c),
            Err(IDENTICAL_GEOMETRIES_MARK.to_owned()),
            "two circle classes"
        );
        assert!(s.merge_states(a, c).is_err());
    }

    #[test]
    fn two_fixed_direction_classes_that_are_not_parallel_are_not_identical() {
        let (mut s, g, [a, b, _], _) = with_dir_classes();
        s.globals.apply_state = ApplyState(1);
        fixed_line(&mut s, a, g[0], Vec2::new(1.0, 0.0));
        fixed_line(&mut s, b, g[1], Vec2::new(1.0, 1.0));
        assert_eq!(s.freedoms_can_be_merged(a, b), Ok(false));
        assert_eq!(s.merge_constrained_geometry(a, b), Ok(()));
        assert_eq!(s.type_classes.class_unchecked(a).state, FcState::Contradicted);
    }

    #[test]
    fn the_copies_of_two_fixed_position_classes_compare_their_distance() {
        let (mut s, g, [a, b, _], _) = with_dir_classes();
        s.globals.apply_state = ApplyState(1);
        let linear = s.globals.resolutions.linear;
        for (class, x, offset) in [(a, 3, 0.0), (b, 4, linear / 2.0)] {
            s.geometry_mut(g[x]).cached = Some(GeometryValue::Point {
                position: Vec2::new(1.0 + offset, 2.0),
            });
            s.type_classes.classes[class].index = 1;
            fix(&mut s, class, g[x]);
        }
        assert_eq!(
            s.freedoms_can_be_merged(a, b),
            Ok(true),
            "the distance is less than the resolution"
        );
        s.geometry_mut(g[4]).cached = Some(GeometryValue::Point {
            position: Vec2::new(1.0 + 2.0 * linear, 2.0),
        });
        assert_eq!(
            s.freedoms_can_be_merged(a, b),
            Ok(false),
            "the distance is two times the resolution"
        );
    }

    #[test]
    fn make_equivalent_of_a_part_child_reads_its_ray_before_and_after_the_move() {
        use crate::construct::geometry::{FrustumRead, take_frustum_reads};
        let (mut s, g, [a, b, _], _) = with_dir_classes();
        s.globals.apply_state = ApplyState(1);
        fixed_line(&mut s, a, g[0], Vec2::new(1.0, 0.0));
        fixed_line(&mut s, b, g[1], Vec2::new(1.0, 0.0));
        s.type_classes.classes[a].index = 2;
        let copy = s.class_copy(a).expect("the copy of A");
        assert_eq!(copy.comp, GComp::LINE);
        let (point, direction) = (Vec2::new(0.0, 3.0), Vec2::new(2.0, 0.0));
        let app = s.geometry(g[1]).app;
        s.geometry_mut(g[1]).frustum_reads = true;
        s.geometry_mut(g[1]).answers = Some(GeometryValue::Line { point, direction });
        let _ = take_frustum_reads();
        assert_eq!(s.make_equivalent(g[1], &copy, GComp::LINE, 1), Ok(true));
        let (p, d) = (
            FrustumRead::LinePoint(app, point),
            FrustumRead::LineDirection(app, direction),
        );
        assert_eq!(take_frustum_reads(), [p, d, p, d], "the view before and after the move");
    }

    #[test]
    fn the_copies_of_two_fixed_line_classes_compare_their_rays() {
        let (mut s, g, [a, b, _], _) = with_dir_classes();
        s.globals.apply_state = ApplyState(1);
        fixed_line(&mut s, a, g[0], Vec2::new(1.0, 0.0));
        fixed_line(&mut s, b, g[1], Vec2::new(-2.0, 0.0));
        s.type_classes.classes[a].index = 2;
        s.type_classes.classes[b].index = 2;
        assert_eq!(s.type_classes.class(a).kind(), GComp::LINE);
        assert_eq!(s.copies_identical(a, b), Ok(true), "one line");
        s.geometry_mut(g[1]).cached = Some(GeometryValue::Line {
            point: Vec2::new(0.0, 1.0),
            direction: Vec2::new(-2.0, 0.0),
        });
        assert_eq!(s.copies_identical(a, b), Ok(false), "two parallel lines");
        let answer = GeometryValue::Line {
            point: Vec2::new(0.0, 2.0),
            direction: Vec2::new(-2.0, 0.0),
        };
        s.geometry_mut(g[1]).frustum_reads = true;
        s.geometry_mut(g[1]).answers = Some(answer);
        let _ = crate::construct::geometry::take_frustum_reads();
        assert_eq!(s.copies_identical(a, b), Ok(false), "the answers of a part child");
        assert!(
            crate::construct::geometry::take_frustum_reads().is_empty(),
            "the copy of a part child sends no callback"
        );
        s.geometry_mut(g[1]).answers = Some(GeometryValue::Line {
            point: Vec2::new(3.0, 0.0),
            direction: Vec2::new(-2.0, 0.0),
        });
        assert_eq!(s.copies_identical(a, b), Ok(true), "a part child on the line");
    }

    #[test]
    #[should_panic(expected = "in the apply state 0 is not measured")]
    fn the_copy_of_a_direction_needs_the_apply_state_1() {
        let (mut s, g, [a, b, _], _) = with_dir_classes();
        s.globals.apply_state = ApplyState(0);
        fixed_line(&mut s, a, g[0], Vec2::new(1.0, 0.0));
        fixed_line(&mut s, b, g[1], Vec2::new(1.0, 0.0));
        let _ = s.freedoms_can_be_merged(a, b);
    }

    #[test]
    #[should_panic(expected = "of two defined classes (the three copies)")]
    fn two_defined_classes_stop() {
        let (mut s, _, [a, b, _], _) = with_dir_classes();
        s.type_classes.classes[a].state = FcState::Defined;
        s.type_classes.classes[b].state = FcState::Defined;
        let _ = s.freedoms_can_be_merged(a, b);
    }

    #[test]
    fn the_detect_of_two_fixed_perpendicular_classes_keeps_their_states() {
        let (mut s, g, [a, b, _], d) = with_dir_classes();
        let main = s.main;
        s.make_new_type_class(main, g[0], GComp::DIRECTION, 0);
        let f = s
            .type_classes
            .type_class(g[0], GComp::DIRECTION, 0)
            .expect("the point 1");
        assert_eq!(s.type_classes.class(f).state, FcState::Fixed);
        perpendicular(&mut s, d, f, a);
        let mut flagged = vec![f];
        assert_eq!(
            s.propagate_angles(f, &mut flagged, None),
            Ok(false),
            "A is free and has no other item"
        );
        assert_eq!(flagged, [f, a]);
        s.type_classes.classes[a].state = FcState::Fixed;
        let mut flagged = vec![f];
        assert_eq!(
            s.propagate_angles(f, &mut flagged, None),
            Ok(true),
            "a PERPENDICULAR has no non-rigid value"
        );
        assert_eq!(s.detect_contradicted_directions(main, 0), Ok(()));
        assert_eq!(s.type_classes.class(f).state, FcState::Fixed);
        assert!(!s.non_rigid_value(d), "a PERPENDICULAR is not a dimension");
        s.d_nodes[d].kind = ConstraintKind(1);
        s.d_nodes[d].rigid = true;
        assert!(!s.non_rigid_value(d), "a rigid ANGLE");
        let error = s.detect_contradicted_directions(main, 0).expect_err("a rigid ANGLE");
        assert!(error.contains("0x27af20"), "{error}");
        assert_eq!(s.type_classes.class(a).state, FcState::Fixed);
        s.d_nodes[d].rigid = false;
        assert!(s.non_rigid_value(d), "an ANGLE");
        // The table 0 has A before F: A becomes contradicted, and the walk of F then flags A, whose only item is the
        // ANGLE of the recursion.
        assert_eq!(s.type_classes.classes_of(main, 0, 0)[0], a);
        assert_eq!(s.detect_contradicted_directions(main, 0), Ok(()));
        assert_eq!(s.type_classes.class(a).state, FcState::Contradicted);
        assert_eq!(s.type_classes.class(f).state, FcState::Fixed);
        assert!(s.type_classes.tables_unchecked(main, 0).contradicted);
        assert_eq!(s.type_classes.class(b).state, FcState::Free);
    }

    #[test]
    fn the_passify_and_the_activate_of_a_bond_move_its_item() {
        let (mut s, g, ..) = with_classes();
        let h = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[0]].bonds)
            .into_iter()
            .find(|&x| s.type_classes.bond_items.contains_key(&(x, 0)))
            .expect("the bond of the DISTANCE at the point 1");
        let t = s.type_classes.bond_items[&(h, 0)];
        let class = s.type_classes.item(t).expect("an item").class;
        assert_eq!(
            s.type_classes.class(class).items,
            [s.type_classes.class(class).items[0], t]
        );
        s.passify_bond(h);
        let c = s.type_classes.class(class);
        assert!(s.type_classes.items[t].passive && s.bonds[h].passive);
        assert_eq!((c.items.last(), c.active_items), (Some(&t), 1));
        s.activate_bond(h);
        let c = s.type_classes.class(class);
        assert_eq!((c.items.first(), c.active_items), (Some(&t), 2));
        assert!(!s.type_classes.items[t].passive && !s.bonds[h].passive);
    }

    #[test]
    fn the_merge_of_two_classes_with_one_member_keeps_the_class_of_the_second_node() {
        let (mut s, g, [a, _, c], _) = with_dir_classes();
        s.merge_type_classes(s.main, g[6], GComp::DIRECTION, g[5], 0);
        assert_eq!(s.type_classes.class(c).members, [g[6], g[5]]);
        assert!(s.type_classes.class(a).members.is_empty());
        let point1 = s
            .type_classes
            .type_class(g[0], GComp::POSITION, 0)
            .expect("the point 1");
        let items = s.type_classes.class(point1).items.clone();
        assert_eq!(items.len(), 2);
        assert_eq!(next_in(&items, items[0]), Some(items[1]));
        assert_eq!(next_in(&items, items[1]), Some(items[0]), "the list is circular");
        assert_eq!(next_in(&items[..1], items[1]), None);
    }
}
