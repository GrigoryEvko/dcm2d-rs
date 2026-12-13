//! The classes of the vector value g nodes (the geometry type 14, task N02): `DCM2_vec_2d_type_class` and its
//! constrained freedom `DCM2_constrained_vector`.
//!
//! The equal first and second derivatives with t nodes make a vector value g node (`DCM2_vec_2d_value_g_node`, refer
//! to [`crate::system::value_nodes`]). Its type class data (`DCM2_vec_2d_type_class_data`, vtable 0xd96278, made by
//! `verify_g_type_class_data` 0x615aa0) has one sub class, the 2D vector 0x80000 (the table of the index 18). The
//! class is a [`TypeClass`] with the flavour [`ClassFlavour::Vector`]. Its constrained freedom keeps the state in
//! [`TypeClass::state`] and the three vectors in [`TypeClass::vector_value`]. [`ConstrainedVector`] is the freedom as
//! a value, for the merge and the compare of two freedoms.
//!
//! The vector classes have no bond item: slot 210 of the d nodes of the equal derivatives is empty (0xaf74e0).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::{ClassFlavour, FcState, GComp, TypeClass};
use crate::model::arena::Id;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// A `DCM2_constrained_vector` (0x70 bytes, vtable 0xd8d418): the constrained freedom of a vector class.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ConstrainedVector {
    /// The state (+32)
    pub state: FcState,
    /// The tolerance (+56): the linear resolution (manager globals +88)
    pub tolerance: f64,
    /// The three vectors (+64, +80, +96)
    pub vectors: [Vec2; 3],
}

impl ConstrainedVector {
    /// `DCM2_constrained_vector(global_data, globals)` (0x304780): the state 0 and the vectors (0, 0). O(1).
    #[must_use]
    pub const fn new(linear: f64) -> Self {
        Self {
            state: FcState::Free,
            tolerance: linear,
            vectors: [Vec2::ZERO; 3],
        }
    }

    /// `DCM2_constrained_vector(global_data, globals, v, g, fixed_state)` (0x304920): the vector `v` three times. The
    /// fixed state 0 gives the state 3, the fixed state 1 the state 4, and each other fixed state the state 0. O(1).
    #[must_use]
    pub const fn of_vector(v: Vec2, fixed_state: i32, linear: f64) -> Self {
        let state = match fixed_state {
            0 => FcState::Fixed,
            1 => FcState::Frozen,
            _ => FcState::Free,
        };
        Self {
            state,
            tolerance: linear,
            vectors: [v; 3],
        }
    }

    /// `true` if the vector `i` of `self` and of `a1` differ: `length(self − a1)` is more than the tolerance (+56)
    /// of `self` (`comisd` with `ja`, thus a NaN does not differ). O(1).
    fn differs(&self, a1: &Self, i: usize) -> bool {
        (self.vectors[i] - a1.vectors[i]).length() > self.tolerance
    }

    /// `DCM2_constrained_vector::merge(a1)` (0x305020). O(1).
    ///
    /// 1. The states (2, 2): a difference of one of the three vectors gives the state 5. The states (3, 3): a
    ///    difference of the first vector gives the state 5. Each other pair of states with a merge
    ///    (`DCM2_merge_fcs`) of 5 gives the state 5. These cases end the function.
    /// 2. The states 2 thru 4 then merge the states. Thus the states (2, 2) with no difference give 5.
    /// 3. The states 0, 1, and 5 merge the states, and a result of 2 thru 4 copies `a1` (slot 2,
    ///    `DCM2_constrained_vector::copy`: the state, the g node, the vectors, and the tolerance).
    pub fn merge(&mut self, a1: &Self) {
        use FcState::{Defined, Fixed, Frozen};
        let contradicted = match (self.state, a1.state) {
            (Defined, Defined) => (0..3).any(|i| self.differs(a1, i)),
            (Fixed, Fixed) => self.differs(a1, 0),
            (a, b) => a.merge(b) == FcState::Contradicted,
        };
        if contradicted {
            self.state = FcState::Contradicted;
            return;
        }
        let merged = self.state.merge(a1.state);
        if matches!(self.state, Defined | Fixed | Frozen) {
            self.state = merged;
            return;
        }
        self.state = merged;
        if matches!(merged, Defined | Fixed | Frozen) {
            *self = *a1;
        }
    }

    /// `DCM2_constrained_vector::can_be_merged(a1)` (0x304af0). O(1).
    ///
    /// The states (2, 2) compare the three vectors, the states (3, 3) the first vector (`comisd` with `setbe`, thus
    /// a NaN gives `true`). Each other pair gives `true` if `DCM2_merge_fcs` does not give 5.
    #[must_use]
    pub fn can_be_merged(&self, a1: &Self) -> bool {
        match (self.state, a1.state) {
            (FcState::Defined, FcState::Defined) => !(0..3).any(|i| self.differs(a1, i)),
            (FcState::Fixed, FcState::Fixed) => !self.differs(a1, 0),
            (a, b) => a.merge(b) != FcState::Contradicted,
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_vec_2d_type_class_data::make_new_type_class(c)` (0x614c20, slot 4 of the type class data of a vector
    /// value g node), with the class constructor (0xb3a0f0) and the type node constructor (0xb32440). O(1).
    ///
    /// `equivalence_table(c)` gives the table of the index 18 for 0x80000. The `DCM2_vec_2d_type_class` gets a
    /// `DCM2_constrained_vector` with the state 0 (0x304780). The class goes to the tail of the table of `c` and
    /// takes the next number of the table, as in [`Self::make_new_type_class`]. Then the type node puts itself into
    /// the record of `g`, and `effective_fixed_state(g)` selects slot 44 (`set_fixed_excitation`) for 0, slot 45
    /// (`set_frozen_excitation`) for 1, and the tail of the type node list for 2: the class has one member, thus the
    /// tail does not change the list.
    ///
    /// # Panics
    ///
    /// For a mask with no types table.
    pub fn make_new_vector_type_class(&mut self, p: Id<Partition>, g: Id<GNode>, comp: GComp, tt: u8) {
        let index = comp.index().expect("each sub class has a types table");
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        tables.last_numbers[index] += 1;
        let number = tables.last_numbers[index];
        let class = self.type_classes.classes.insert(TypeClass {
            flavour: ClassFlavour::Vector,
            partition: p,
            tt,
            index,
            number,
            members: vec![g],
            items: Vec::new(),
            active_items: 0,
            state: FcState::Free,
            constrained_geometry: None,
            solved: None,
            scalar_value: None,
            vector_value: None,
            perpendicular: None,
        });
        self.type_classes.tables.entry((p, tt)).or_default().classes[index].push(class);
        self.type_classes.type_nodes.insert((g, tt, index), class);
        if let state @ (0 | 1) = self.effective_fixed_state(g) {
            self.set_vector_excitation(class, g, state);
        }
    }

    /// The constrained freedom of the vector class `class`. O(1).
    ///
    /// # Panics
    ///
    /// For a class that is not a vector class: slot 9 (`constrained_vector`) of its freedom gives null.
    pub(crate) fn constrained_vector(&self, class: Id<TypeClass>) -> ConstrainedVector {
        let c = &self.type_classes.classes[class];
        assert!(
            c.flavour == ClassFlavour::Vector,
            "DCM2_constrained_freedom::constrained_vector (slot 9) of a class that is not a DCM2_vec_2d_type_class \
             reads a null pointer"
        );
        let base = ConstrainedVector::new(self.globals.resolutions.linear);
        ConstrainedVector {
            state: c.state,
            vectors: c.vector_value.unwrap_or(base.vectors),
            ..base
        }
    }

    /// Write the freedom `v` into the vector class `class`: the state and the three vectors. O(1).
    fn store_constrained_vector(&mut self, class: Id<TypeClass>, v: &ConstrainedVector) {
        let c = &mut self.type_classes.classes[class];
        c.state = v.state;
        c.vector_value = Some(v.vectors);
    }

    /// `DCM2_vec_2d_type_class::set_fixed_excitation(g)` (0xb3d8b0) for `fixed_state` 0, and
    /// `set_frozen_excitation(g)` (0xb3d990) for `fixed_state` 1. O(1).
    ///
    /// Slot 338 of `g` (`DCM2_vec_2d_value_g_node::vec_2d_value`, 0xb80b30, [`Self::vector_value_of`]) gives the
    /// vector of a `DCM2_constrained_vector` (0x304920) with the state 3 or 4. `DCM2_constrained_freedom::merge`
    /// (0x305220) merges it into the freedom of the class ([`ConstrainedVector::merge`]). A change to the state 5
    /// sets the byte +12 of the types tables (the debug text "Contradicted state").
    pub fn set_vector_excitation(&mut self, class: Id<TypeClass>, g: Id<GNode>, fixed_state: i32) {
        let value = self.vector_value_of(g);
        let excitation = ConstrainedVector::of_vector(value, fixed_state, self.globals.resolutions.linear);
        let mut own = self.constrained_vector(class);
        let before = own.state;
        own.merge(&excitation);
        self.store_constrained_vector(class, &own);
        let c = &self.type_classes.classes[class];
        if c.state == FcState::Contradicted && before != FcState::Contradicted {
            let key = (c.partition, c.tt);
            self.type_classes.tables.entry(key).or_default().contradicted = true;
        }
    }

    /// `DCM2_constrained_freedom::merge(a1)` (0x305220) of two vector classes: `DCM2_constrained_vector::merge`
    /// (0x305020, [`ConstrainedVector::merge`]) of the freedom of `this` with the freedom of `a1`. O(1).
    ///
    /// # Panics
    ///
    /// If one class is not a vector class (refer to [`Self::constrained_vector`]).
    pub(crate) fn merge_vector_classes(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) {
        let mut own = self.constrained_vector(this);
        let other = self.constrained_vector(a1);
        own.merge(&other);
        self.store_constrained_vector(this, &own);
    }

    /// `DCM2_vec_2d_type_class::can_be_merged(a1)` (0xb33190), slot 36 of a vector class. O(b) for b items, as
    /// [`Self::between_fixed_consistent`].
    ///
    /// 1. The same class gives `true`. A class `a1` or `this` whose mask (+8 → +44) is not 0x80000 gives `false`.
    /// 2. `trust_drag_excitations` (0x27f220) is `true` (the object at the system +3280 is null in the port), thus the
    ///    shortcut for the states 1 and 2 does not apply. The merge of the freedoms
    ///    (`DCM2_constrained_freedom::can_be_merged`, 0x304c00, then [`ConstrainedVector::can_be_merged`]) and
    ///    [`Self::between_fixed_consistent`] give the result.
    ///
    /// # Errors
    ///
    /// For the errors of [`Self::between_fixed_consistent`].
    pub(crate) fn vector_can_be_merged(&mut self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        if this == a1 {
            return Ok(true);
        }
        let classes = &self.type_classes.classes;
        if classes[a1].kind() != GComp::VECTOR || classes[this].kind() != GComp::VECTOR {
            return Ok(false);
        }
        if !self
            .constrained_vector(this)
            .can_be_merged(&self.constrained_vector(a1))
        {
            return Ok(false);
        }
        self.between_fixed_consistent(this, a1)
    }

    /// `DCM2_vec_2d_type_class::satisfied(a1)` (0xb31590), slot 43 of a vector class. O(m) for m members.
    ///
    /// `a1` `true` or a class with no type node gives `true` before a read. Else the walk of the members from the
    /// head: the vector of the head member (slot 338, [`Self::vector_value_of`]) is the reference, and a next
    /// member whose vector differs from it (`length(reference − v)` more than the linear resolution, manager globals
    /// +88, `comisd` with `ja`) gives `false`. The end of the walk gives `true`.
    #[must_use]
    pub(crate) fn vector_satisfied(&self, class: Id<TypeClass>, a1: bool) -> bool {
        let members = &self.type_classes.classes[class].members;
        let Some((&head, rest)) = members.split_first() else {
            return true;
        };
        if a1 {
            return true;
        }
        let reference = self.vector_value_of(head);
        let linear = self.globals.resolutions.linear;
        !rest
            .iter()
            .any(|&g| (reference - self.vector_value_of(g)).length() > linear)
    }

    /// `DCM2_vec_2d_type_class::fixed_solution_is_identical_to(g)` (0xb3da70). O(1).
    ///
    /// The start vector of the vector freedom of `g` (`DCM2_vec_2d_freedom::value(false)`, 0x59ac40, the vector
    /// +56) makes a fixed `DCM2_constrained_vector` (0x304920 with the fixed state 0). The result is
    /// `can_be_merged` of the freedom of the class with it ([`ConstrainedVector::can_be_merged`]).
    ///
    /// # Panics
    ///
    /// If `g` is not a value g node, or if `class` is not a vector class.
    #[must_use]
    pub fn vector_fixed_solution_is_identical_to(&self, class: Id<TypeClass>, g: Id<GNode>) -> bool {
        let start = self
            .value_node(g)
            .expect("fixed_solution_is_identical_to (0xb3da70) reads the vector freedom of a value g node")
            .vector
            .start_vector();
        let fixed = ConstrainedVector::of_vector(start, 0, self.globals.resolutions.linear);
        self.constrained_vector(class).can_be_merged(&fixed)
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::ConstrainedVector;
    use crate::system::type_classes::FcState;

    const L: f64 = 1e-8;

    fn with(state: FcState, v: [Vec2; 3]) -> ConstrainedVector {
        ConstrainedVector {
            state,
            tolerance: L,
            vectors: v,
        }
    }

    #[test]
    fn the_constructor_maps_the_fixed_state_to_the_freedom_state() {
        let v = Vec2::new(0.25, -1.5);
        assert_eq!(ConstrainedVector::of_vector(v, 0, L).state, FcState::Fixed);
        assert_eq!(ConstrainedVector::of_vector(v, 1, L).state, FcState::Frozen);
        assert_eq!(ConstrainedVector::of_vector(v, 2, L).state, FcState::Free);
        assert_eq!(ConstrainedVector::of_vector(v, 0, L).vectors, [v; 3]);
        assert_eq!(ConstrainedVector::new(L).vectors, [Vec2::ZERO; 3]);
    }

    #[test]
    fn a_free_class_copies_the_fixed_excitation() {
        let v = Vec2::new(3.0, 4.0);
        let mut own = ConstrainedVector::new(L);
        own.merge(&ConstrainedVector::of_vector(v, 0, L));
        assert_eq!(own.state, FcState::Fixed);
        assert_eq!(own.vectors, [v; 3]);
        let mut frozen = ConstrainedVector::new(L);
        frozen.merge(&ConstrainedVector::of_vector(v, 1, L));
        assert_eq!(frozen.state, FcState::Frozen);
    }

    #[test]
    fn two_fixed_vectors_compare_the_first_vector_with_the_tolerance() {
        let a = Vec2::new(1.0, 0.0);
        let near = Vec2::new(1.0 + 0.5 * L, 0.0);
        let far = Vec2::new(1.0 + 2.0 * L, 0.0);
        let mut x = with(FcState::Fixed, [a; 3]);
        x.merge(&with(FcState::Fixed, [near; 3]));
        assert_eq!(x.state, FcState::Fixed, "the merge keeps its own vectors");
        assert_eq!(x.vectors, [a; 3]);
        let mut y = with(FcState::Fixed, [a; 3]);
        y.merge(&with(FcState::Fixed, [far; 3]));
        assert_eq!(y.state, FcState::Contradicted);
        assert!(with(FcState::Fixed, [a; 3]).can_be_merged(&with(FcState::Fixed, [near; 3])));
        assert!(!with(FcState::Fixed, [a; 3]).can_be_merged(&with(FcState::Fixed, [far; 3])));
        // `comisd` with `ja` in the merge and `setbe` in `can_be_merged`: a NaN length is no difference.
        let nan = Vec2::new(f64::NAN, 0.0);
        let mut z = with(FcState::Fixed, [a; 3]);
        z.merge(&with(FcState::Fixed, [nan; 3]));
        assert_eq!(z.state, FcState::Fixed);
        assert!(with(FcState::Fixed, [a; 3]).can_be_merged(&with(FcState::Fixed, [nan; 3])));
    }

    #[test]
    fn two_defined_vectors_give_the_state_5_after_the_compare() {
        let a = Vec2::new(0.0, 1.0);
        let mut x = with(FcState::Defined, [a; 3]);
        x.merge(&with(FcState::Defined, [a; 3]));
        assert_eq!(x.state, FcState::Contradicted, "DCM2_merge_fcs(2, 2) is 5");
        assert!(with(FcState::Defined, [a; 3]).can_be_merged(&with(FcState::Defined, [a; 3])));
        let b = Vec2::new(0.0, 2.0);
        assert!(!with(FcState::Defined, [a; 3]).can_be_merged(&with(FcState::Defined, [a, a, b])));
    }

    #[test]
    fn a_fixed_and_a_frozen_vector_contradict() {
        let a = Vec2::new(0.0, 1.0);
        let mut x = with(FcState::Fixed, [a; 3]);
        x.merge(&with(FcState::Frozen, [a; 3]));
        assert_eq!(x.state, FcState::Contradicted);
        assert!(!with(FcState::Fixed, [a; 3]).can_be_merged(&with(FcState::Frozen, [a; 3])));
        let mut free = with(FcState::Free, [Vec2::ZERO; 3]);
        free.merge(&with(FcState::PartiallyDefined, [a; 3]));
        assert_eq!(free.state, FcState::PartiallyDefined);
        assert_eq!(free.vectors, [Vec2::ZERO; 3], "the state 1 does not copy");
    }
}
