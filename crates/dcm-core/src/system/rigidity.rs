//! The rigidity analyser of the application: `DCM2_set_analyse_rigidity` (0x2b2a20) and the collections of
//! `DCM2_rigidity_analyser_dcm` (0x271070 thru 0x272310) (task C.1fm).
//!
//! The first `DCM2_set_analyse_rigidity` of a manager makes `DCM2_rigidity_analyser_internal` (0x20 bytes, constructor
//! 0x271d50) at manager +2480: +0 the `DCM2_rigidity_analyser_dcm` (8 bytes that hold the internal), +8 the application
//! object, +16 the list of the collections, +24 the manager. Each later call gives null. The application adds
//! collections (`DCM2_g_node_collection`, 0x78 bytes): +32 the tag of the application, +40 a stack of g nodes (the
//! newest on top), +48 the status, +56 a transform, and +112 the byte "destroying".
//!
//! The destructor of a collection (0x271810) calls slot 2 of the application object with the collection and its tag,
//! if the collection is in the list. `erase_collection` (0x2718b0) and the erase of a g node of a collection
//! (`DCM2_rigidity_analyser_internal::action_on_g_node_erase`, 0x271940, at the end of `DCM2_g_node::erase` 0x5fb5b0)
//! destroy collections. The destructor of the internal at the delete of the manager removes the collections from the
//! list first, thus they get no call of slot 2.
//!
//! The port keeps the memory of the objects that the application sees ([`RigidityObjects`]): their addresses are the
//! pointers of the C interface, and they go with the system. The C layer gives the function that calls slot 2.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::transform::Transform2d;

/// The function of the C layer that calls slot 2 of the application object: the address of the object, the address
/// of the collection, and its tag.
pub type CollectionGone = fn(app: usize, collection: usize, tag: usize);

/// The memory of the objects of the analyser that the application sees.
#[derive(Debug)]
pub struct RigidityObjects {
    /// The 32 bytes of `DCM2_rigidity_analyser_internal`
    pub internal: Box<[usize; 4]>,
    /// The 8 bytes of `DCM2_rigidity_analyser_dcm`: the address of the internal
    pub dcm: Box<[usize; 1]>,
}

/// One `DCM2_g_node_collection`.
#[derive(Debug)]
pub struct Collection {
    /// The memory of the object (0x78 bytes): its address is the pointer of the C interface. The port does not read
    /// the words.
    pub object: Box<[usize; 15]>,
    /// The tag of the application (+32)
    pub tag: usize,
    /// The stack of the g nodes (+40), from the bottom to the top
    pub nodes: Vec<Id<GNode>>,
    /// The status (+48): 0 from `add_collection`, 1 after a solve with no geometry, and 2 thru 4 from the analysis
    pub status: i32,
}

impl Collection {
    /// Return the address of the object.
    #[must_use]
    pub fn address(&self) -> usize {
        core::ptr::from_ref::<[usize; 15]>(&*self.object).addr()
    }
}

/// The rigidity analyser of a manager (+2480).
#[derive(Debug)]
pub struct RigidityAnalyser {
    /// The objects of the application
    pub objects: RigidityObjects,
    /// The address of the application object (`DCM2_rigidity_analyser_app`, internal +8)
    pub app: usize,
    /// The collections in the sequence of the list (internal +16)
    pub collections: Vec<Collection>,
    /// The call of slot 2 of the application object
    pub gone: CollectionGone,
}

/// The result of `enquire_transform`: the status and, for the statuses 0 thru 4, the matrix and the scale.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnquiredTransform {
    /// The status of the collection (+48)
    pub status: i32,
    /// The 3×3 matrix and the first scale factor, or `None` for a status of 5 or more (the original writes nothing)
    pub output: Option<([[f64; 3]; 3], f64)>,
}

impl<F: Application> System<F> {
    /// `DCM2_set_analyse_rigidity(g, app)` (0x2b2a20) for a g node of this system and an application object that is
    /// not null: with no analyser, make it (refer to the module documentation) and give the address of its
    /// `DCM2_rigidity_analyser_dcm`. With an analyser, give `None` (the null of the original). `manager` is the word that
    /// the C layer keeps at internal +24. O(1).
    pub fn set_analyse_rigidity(&mut self, app: usize, manager: usize, gone: CollectionGone) -> Option<usize> {
        if self.rigidity.is_some() {
            return None;
        }
        let mut internal = Box::new([0, app, 0, manager]);
        let dcm = Box::new([core::ptr::from_mut::<[usize; 4]>(&mut *internal).addr()]);
        internal[0] = core::ptr::from_ref::<[usize; 1]>(&*dcm).addr();
        let address = internal[0];
        self.rigidity = Some(RigidityAnalyser {
            objects: RigidityObjects { internal, dcm },
            app,
            collections: Vec::new(),
            gone,
        });
        Some(address)
    }

    /// Return the analyser.
    ///
    /// # Panics
    ///
    /// If the system has no analyser: only its `DCM2_rigidity_analyser_dcm` gives the address of the system.
    fn analyser(&mut self) -> &mut RigidityAnalyser {
        self.rigidity
            .as_mut()
            .expect("a method of DCM2_rigidity_analyser_dcm needs the analyser of its manager")
    }

    /// Return the index of the collection at `address` in the list.
    ///
    /// # Panics
    ///
    /// If no collection of the list has the address: the original reads the memory of the pointer with no check.
    fn collection_index(&mut self, address: usize) -> usize {
        self.analyser()
            .collections
            .iter()
            .position(|c| c.address() == address)
            .expect("the pointer is not a collection of the rigidity analyser of the system")
    }

    /// `DCM2_rigidity_analyser_dcm::add_collection(tag)` (0x271070): a new collection with the status 0, an empty
    /// stack, and the identity transform, at the tail of the list. The result is its address. O(1).
    pub fn add_rigidity_collection(&mut self, tag: usize) -> usize {
        let collection = Collection {
            object: Box::new([0; 15]),
            tag,
            nodes: Vec::new(),
            status: 0,
        };
        let address = collection.address();
        self.analyser().collections.push(collection);
        address
    }

    /// `DCM2_rigidity_analyser_dcm::add_to_collection(g, c)` (0x271200) for a g node and a collection that are not
    /// null: push `g` onto the stack, also if it is there. O(1).
    pub fn add_to_rigidity_collection(&mut self, g: Id<GNode>, collection: usize) {
        let index = self.collection_index(collection);
        self.analyser().collections[index].nodes.push(g);
    }

    /// `DCM2_rigidity_analyser_dcm::remove_from_collection(g, c)` (0x272310) for a g node and a collection that are not
    /// null: `DCM2_g_node_collection::remove_g` (0x272000) removes the first `g` from the top, and the other nodes keep
    /// their sequence. A node that is not on the stack changes nothing. O(n).
    pub fn remove_from_rigidity_collection(&mut self, g: Id<GNode>, collection: usize) {
        let index = self.collection_index(collection);
        let nodes = &mut self.analyser().collections[index].nodes;
        if let Some(position) = nodes.iter().rposition(|&node| node == g) {
            nodes.remove(position);
        }
    }

    /// Remove the collection with the index `index` from the list, and call slot 2 of the application object: the
    /// destructor of a collection in the list (0x271810). O(c).
    fn destroy_collection(&mut self, index: usize) {
        let analyser = self.analyser();
        let collection = analyser.collections.remove(index);
        (analyser.gone)(analyser.app, collection.address(), collection.tag);
    }

    /// `DCM2_rigidity_analyser_dcm::erase_collection(c)` (0x2718b0) for a collection that is not null: unlink it, call
    /// slot 2 of the application object, and delete it. The byte "destroying" (+112) is set only during the
    /// destructor, thus a collection of the list always goes. O(c).
    pub fn erase_rigidity_collection(&mut self, collection: usize) {
        let index = self.collection_index(collection);
        self.destroy_collection(index);
    }

    /// `DCM2_rigidity_analyser_dcm::enquire_transform(c, m, &s)` (0x271340) for a collection that is not null. The
    /// statuses 0 thru 2 give the identity transform, and the statuses 3 and 4 give the transform of the collection
    /// (+56), through `DCM2_transform_2d::output` (0xb16d80): the matrix and the first scale factor. The flags of the
    /// output are not kept, thus the tolerances of the call (the manager globals +88 thru +104 and the linear accuracy
    /// of the main partition) change nothing. O(c).
    ///
    /// # Panics
    ///
    /// For the status 3 or 4: only the analysis of a solve gives them, which has no port (refer to
    /// `determine_rigidities` of this module).
    pub fn enquire_rigidity_transform(&mut self, collection: usize) -> EnquiredTransform {
        let index = self.collection_index(collection);
        let status = self.analyser().collections[index].status;
        let output = match status {
            ..=2 => {
                let (matrix, _, _, _, scale, _) = Transform2d::IDENTITY.output(0.0, 0.0);
                Some((matrix, scale))
            }
            3 | 4 => panic!(
                "DCM2_rigidity_analyser_dcm::enquire_transform (0x271340): the transform of a rigid collection comes \
                 from the scalably rigid analyser, which has no port (task C.1fm)"
            ),
            _ => None,
        };
        EnquiredTransform { status, output }
    }

    /// `DCM2_rigidity_analyser_internal::action_on_g_node_erase(g)` (0x271940) at the end of the erase of a g node:
    /// the collections whose stack holds `g` go on a stack in the sequence of the list, then each one from the top
    /// (thus in the reverse sequence) is unlinked, gets the call of slot 2, and goes. O(c·n).
    pub(crate) fn rigidity_on_erase_g(&mut self, g: Id<GNode>) {
        let Some(analyser) = self.rigidity.as_ref() else {
            return;
        };
        let found: Vec<usize> = (analyser.collections.iter())
            .filter(|c| c.nodes.contains(&g))
            .map(Collection::address)
            .collect();
        for address in found.into_iter().rev() {
            let index = self.collection_index(address);
            self.destroy_collection(index);
        }
    }

    /// `DCM2_rigidity_analyser_internal::determine_rigidities` (0x272a90) at the end of `output_data` (0x69ad10): for
    /// each collection of the list, `get_geometry_stack` (0x2723c0) collects the geometries of its g nodes. An empty
    /// stack gives the status 1. O(c).
    ///
    /// # Panics
    ///
    /// For a collection with a g node: the geometry stack (0x2723c0) and the scalably rigid analyser
    /// (`DCM2_scalably_rigid_geometry_analyser`, 0x612a90) have no port (task C.1fm).
    pub(crate) fn determine_rigidities(&mut self) {
        let Some(analyser) = self.rigidity.as_mut() else {
            return;
        };
        for collection in &mut analyser.collections {
            assert!(
                collection.nodes.is_empty(),
                "DCM2_rigidity_analyser_internal::determine_rigidities (0x272a90): the geometry stack (0x2723c0) and \
                 the scalably rigid analyser (0x612a90) of a collection with g nodes have no port (task C.1fm)"
            );
            collection.status = 1;
        }
    }
}
