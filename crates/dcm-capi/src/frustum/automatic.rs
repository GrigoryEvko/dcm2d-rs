//! The callbacks of auto-constrain, auto-dimension, and deduce for the C interface (tasks CB.A1 to CB.A12).
//!
//! Each method calls the field of the registered table with the C pointer of each g node and the application pointers.
//! A weight field with no function gives 0.0, as its default of the original does. A field with no default and no
//! function sends "unregistered frustum function" and stops, as [`CApp::required`] does for the other fields. Thus no
//! method returns [`Unregistered`].

use core::ffi::{c_int, c_void};

use dcm_frustum::automatic::{Automatic, Unregistered, Vector};
use dcm_types::AppPtr;
use dcm_types::enums::DType;
use dcm_types::ffi;
use dcm_types::handles::{AnyNode, GNode};

use super::CApp;
use crate::fatal;

/// Two values of a help point or a direction in a buffer of the call, as the method of `DCM2_application_frustum`
/// copies them into a local buffer (for example `automatic_constraint`, 0x54bdf0). The C pointer is null for `None`.
struct Buffer([f64; 2], bool);

impl Buffer {
    /// Make the buffer of a vector.
    fn new(vector: Vector) -> Self {
        Self(vector.unwrap_or_default(), vector.is_some())
    }

    /// Return the C pointer of the buffer, or null for no vector.
    fn pointer(&mut self) -> *mut f64 {
        if self.1 {
            self.0.as_mut_ptr()
        } else {
            core::ptr::null_mut()
        }
    }
}

impl CApp {
    /// Return the C pointer of a g node that `DCM_add_g` gave, or null for `None`. O(1).
    fn g_pointer(&self, node: Option<GNode>) -> *mut c_void {
        let Some(node) = node else {
            return core::ptr::null_mut();
        };
        let address = self.handles.borrow().address(AnyNode::G(node));
        let address = address.unwrap_or_else(|| {
            fatal(
                "the callbacks of the automatic group",
                &format!("the core gave the g node {node:?}, which has no C pointer"),
            )
        });
        // The application compares the pointer with the result of `DCM_add_g` and does not read through it.
        core::ptr::without_provenance_mut(address)
    }

    /// Return the C pointers of `N` g nodes.
    fn g_pointers<const N: usize>(&self, nodes: [Option<GNode>; N]) -> [*mut c_void; N] {
        nodes.map(|node| self.g_pointer(node))
    }

    /// Call the function of a class field with the type, the number of geometries, and the two arrays. O(n) in the
    /// geometries.
    fn class(
        &self,
        field: Option<unsafe extern "C" fn(ffi::DCM_d_type, c_int, *mut *mut c_void, *mut *mut c_void)>,
        name: &core::ffi::CStr,
        d_type: DType,
        nodes: &[GNode],
        apps: &[AppPtr],
    ) {
        let f = self.required(field, name);
        let mut nodes: Vec<*mut c_void> = nodes.iter().map(|&node| self.g_pointer(Some(node))).collect();
        let mut apps: Vec<*mut c_void> = apps.iter().map(|app| app.as_raw()).collect();
        let n = c_int::try_from(nodes.len().min(apps.len())).unwrap_or_else(|_| {
            fatal(
                &name.to_string_lossy(),
                "the class has more geometries than a C int can count",
            )
        });
        // SAFETY: the application registered `f` with the C signature of the field. Each array holds `n` pointers and
        // stays allocated during the call.
        unsafe { f(d_type.into(), n, nodes.as_mut_ptr(), apps.as_mut_ptr()) };
    }
}

impl Automatic for CApp {
    fn autodim_weight(
        &self,
        d_type: DType,
        value: f64,
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        let Some(f) = self.table.autodim_weight else {
            return 0.0;
        };
        let [mut p1, mut p2] = points.map(Buffer::new);
        // SAFETY: the application registered `f` with the C signature of the field. Each help point is null or two
        // values that stay allocated during the call.
        unsafe {
            f(
                d_type.into(),
                value,
                apps[0].as_raw(),
                apps[1].as_raw(),
                p1.pointer(),
                p2.pointer(),
                values[0],
                values[1],
            )
        }
    }

    fn autodim_dir_weight(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        apps: [AppPtr; 2],
        direction: Vector,
        line: AppPtr,
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        let Some(f) = self.table.autodim_dir_weight else {
            return 0.0;
        };
        let mut direction = Buffer::new(direction);
        let [mut p1, mut p2] = points.map(Buffer::new);
        // SAFETY: as for `autodim_weight`, with the direction as a third buffer.
        unsafe {
            f(
                kind,
                value,
                apps[0].as_raw(),
                apps[1].as_raw(),
                direction.pointer(),
                line.as_raw(),
                p1.pointer(),
                p2.pointer(),
                values[0],
                values[1],
            )
        }
    }

    fn automatic_dimension(
        &self,
        d_type: DType,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let f = self.required(self.table.automatic_dimension, c"DCM_automatic_dimension");
        let [g1, g2] = self.g_pointers(nodes);
        let [mut p1, mut p2] = points.map(Buffer::new);
        // SAFETY: the application registered `f` with the C signature of the field. Each help point is null or two
        // values that stay allocated during the call.
        unsafe {
            f(
                d_type.into(),
                value,
                g1,
                g2,
                apps[0].as_raw(),
                apps[1].as_raw(),
                p1.pointer(),
                p2.pointer(),
                values[0],
                values[1],
            );
        }
        Ok(())
    }

    fn automatic_dir_dimension(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        direction: Vector,
        line: (Option<GNode>, AppPtr),
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let f = self.required(self.table.automatic_dir_dimension, c"DCM_automatic_dir_dimension");
        let [g1, g2] = self.g_pointers(nodes);
        let line_node = self.g_pointer(line.0);
        let mut direction = Buffer::new(direction);
        let [mut p1, mut p2] = points.map(Buffer::new);
        // SAFETY: as for `automatic_dimension`, with the direction as a third buffer.
        unsafe {
            f(
                kind,
                value,
                g1,
                g2,
                apps[0].as_raw(),
                apps[1].as_raw(),
                direction.pointer(),
                line_node,
                line.1.as_raw(),
                p1.pointer(),
                p2.pointer(),
                values[0],
                values[1],
            );
        }
        Ok(())
    }

    fn autocon_weight(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        let Some(f) = self.table.autocon_weight else {
            return 0.0;
        };
        let [g1, g2] = self.g_pointers(nodes);
        let [mut p1, mut p2] = points.map(Buffer::new);
        // SAFETY: the application registered `f` with the C signature of the field. Each help point is null or two
        // values that stay allocated during the call.
        unsafe {
            f(
                d_type.into(),
                g1,
                g2,
                apps[0].as_raw(),
                apps[1].as_raw(),
                p1.pointer(),
                p2.pointer(),
                values[0],
                values[1],
            )
        }
    }

    fn autocon_weight3(&self, d_type: DType, nodes: [Option<GNode>; 3], apps: [AppPtr; 3]) -> f64 {
        let Some(f) = self.table.autocon_weight3 else {
            return 0.0;
        };
        let [g1, g2, g3] = self.g_pointers(nodes);
        let [a1, a2, a3] = apps.map(AppPtr::as_raw);
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(d_type.into(), g1, g2, g3, a1, a2, a3) }
    }

    fn automatic_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        self.class(self.table.automatic_class, c"DCM_automatic_class", d_type, nodes, apps);
        Ok(())
    }

    fn automatic_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let f = self.required(self.table.automatic_constraint, c"DCM_automatic_constraint");
        let [g1, g2] = self.g_pointers(nodes);
        let [mut p1, mut p2] = points.map(Buffer::new);
        // SAFETY: as for `autocon_weight`.
        unsafe {
            f(
                d_type.into(),
                g1,
                g2,
                apps[0].as_raw(),
                apps[1].as_raw(),
                p1.pointer(),
                p2.pointer(),
                values[0],
                values[1],
            );
        }
        Ok(())
    }

    fn automatic_constraint3(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
    ) -> Result<(), Unregistered> {
        let f = self.required(self.table.automatic_constraint3, c"DCM_automatic_constraint3");
        let [g1, g2, g3] = self.g_pointers(nodes);
        let [a1, a2, a3] = apps.map(AppPtr::as_raw);
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(d_type.into(), g1, g2, g3, a1, a2, a3) };
        Ok(())
    }

    fn deduced_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        self.class(self.table.deduced_class, c"DCM_deduced_class", d_type, nodes, apps);
        Ok(())
    }

    fn deduced_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let f = self.required(self.table.deduced_constraint, c"DCM_deduced_constraint");
        let [g1, g2, g3] = self.g_pointers(nodes);
        let [a1, a2, a3] = apps.map(AppPtr::as_raw);
        let [mut p1, mut p2] = points.map(Buffer::new);
        // SAFETY: the application registered `f` with the C signature of the field. Each help point is null or two
        // values that stay allocated during the call.
        unsafe {
            f(
                d_type.into(),
                g1,
                g2,
                g3,
                a1,
                a2,
                a3,
                p1.pointer(),
                p2.pointer(),
                values[0],
                values[1],
            )
        };
        Ok(())
    }

    fn deduced_constraint4(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 4],
        apps: [AppPtr; 4],
    ) -> Result<(), Unregistered> {
        let f = self.required(self.table.deduced_constraint4, c"DCM_deduced_constraint4");
        let [g1, g2, g3, g4] = self.g_pointers(nodes);
        let [a1, a2, a3, a4] = apps.map(AppPtr::as_raw);
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(d_type.into(), g1, g2, g3, g4, a1, a2, a3, a4) };
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use dcm_frustum::app::Control;
    use dcm_types::ffi::DCM_frustum_functions;

    std::thread_local! {
        /// The arguments of the last call of a test callback: the type, the count, and the pointers.
        static LAST: core::cell::RefCell<Vec<usize>> = const { core::cell::RefCell::new(Vec::new()) };
    }

    /// Record the arguments of a class callback.
    unsafe extern "C" fn record_class(d: ffi::DCM_d_type, n: c_int, nodes: *mut *mut c_void, apps: *mut *mut c_void) {
        let count = usize::try_from(n).expect("a count of 0 or more");
        // SAFETY: the adapter gives two arrays of `n` pointers.
        let (nodes, apps) = unsafe {
            (
                core::slice::from_raw_parts(nodes, count),
                core::slice::from_raw_parts(apps, count),
            )
        };
        let mut words = vec![usize::try_from(d.0).expect("a type of 0 or more"), count];
        words.extend(nodes.iter().chain(apps).map(|pointer| pointer.addr()));
        LAST.with(|last| *last.borrow_mut() = words);
    }

    /// A weight callback that gives the address of the first application pointer, and records its help points.
    unsafe extern "C" fn weight(
        _: ffi::DCM_d_type,
        _: *mut c_void,
        _: *mut c_void,
        app: *mut c_void,
        _: *mut c_void,
        point1: *mut f64,
        point2: *mut f64,
        _: f64,
        _: f64,
    ) -> f64 {
        // SAFETY: the adapter gives null or a buffer of two values for each help point.
        let x = if point1.is_null() {
            -1.0
        } else {
            unsafe { point1.read() }
        };
        LAST.with(|last| *last.borrow_mut() = vec![usize::from(point2.is_null()), x.to_bits() as usize]);
        f64::from(u32::try_from(app.addr()).expect("a small address"))
    }

    #[test]
    fn the_registered_functions_get_the_c_pointers_and_the_weights_give_the_answers() {
        let mut app = CApp::default();
        let id = dcm_core::model::arena::Arena::<dcm_core::system::nodes::GNode>::new().next_id();
        let AnyNode::G(g) = dcm_core::system::delete::g_handle(id) else {
            unreachable!("the handle of a g node is a g handle")
        };
        assert_eq!(
            app.autocon_weight(DType::Coincident, [None; 2], [AppPtr::NULL; 2], [None; 2], [0.0; 2])
                .to_bits(),
            0
        );
        app.register(DCM_frustum_functions {
            automatic_class: Some(record_class),
            autocon_weight: Some(weight),
            ..DCM_frustum_functions::default()
        });
        assert_ne!(app.registered_function("automatic_class"), 0);
        assert_eq!(app.registered_function("deduced_class"), 0);
        let pointer = app.pointer(crate::handles::NodeId::G(id));
        let apps = [AppPtr::from_addr(40)];
        assert_eq!(app.automatic_class(DType::Parallel, &[g], &apps), Ok(()));
        LAST.with(|last| assert_eq!(*last.borrow(), [4, 1, pointer.addr(), 40]));
        let answer = app.autocon_weight(
            DType::Coincident,
            [Some(g), None],
            [AppPtr::from_addr(24), AppPtr::NULL],
            [Some([2.5, 0.0]), None],
            [0.0; 2],
        );
        assert_eq!(answer.to_bits(), 24.0_f64.to_bits());
        LAST.with(|last| assert_eq!(*last.borrow(), [1, 2.5_f64.to_bits() as usize]));
    }

    std::thread_local! {
        /// The words of each call of a recording callback, in sequence.
        static CALLS: core::cell::RefCell<Vec<Vec<u64>>> = const { core::cell::RefCell::new(Vec::new()) };
    }

    /// Record the words of one call.
    fn push(words: Vec<u64>) {
        CALLS.with(|calls| calls.borrow_mut().push(words));
    }

    /// The word of a pointer.
    fn ptr(pointer: *mut c_void) -> u64 {
        pointer.addr() as u64
    }

    /// The word of a type or a count.
    fn int(value: c_int) -> u64 {
        u64::try_from(value).expect("a value of 0 or more")
    }

    /// The word of the first value of a help point, or `u64::MAX` for a null pointer.
    ///
    /// # Safety
    ///
    /// `values` must be null or point to two readable values.
    unsafe fn first(values: *mut f64) -> u64 {
        if values.is_null() {
            u64::MAX
        } else {
            // SAFETY: the caller guarantees two readable values.
            unsafe { values.read() }.to_bits()
        }
    }

    unsafe extern "C" fn rec_autodim_weight(
        d: ffi::DCM_d_type,
        value: f64,
        a1: *mut c_void,
        a2: *mut c_void,
        p1: *mut f64,
        p2: *mut f64,
        v2: f64,
        v3: f64,
    ) -> f64 {
        // SAFETY: the adapter gives null or two values for each help point.
        let points = unsafe { [first(p1), first(p2)] };
        push(vec![
            int(d.0),
            value.to_bits(),
            ptr(a1),
            ptr(a2),
            points[0],
            points[1],
            v2.to_bits(),
            v3.to_bits(),
        ]);
        9.0
    }

    unsafe extern "C" fn rec_autodim_dir_weight(
        kind: ffi::DCM_directed_type,
        value: f64,
        a1: *mut c_void,
        a2: *mut c_void,
        direction: *mut f64,
        line: *mut c_void,
        p1: *mut f64,
        p2: *mut f64,
        v2: f64,
        v3: f64,
    ) -> f64 {
        // SAFETY: the adapter gives null or two values for each vector.
        let vectors = unsafe { [first(direction), first(p1), first(p2)] };
        push(vec![
            int(kind.0),
            value.to_bits(),
            ptr(a1),
            ptr(a2),
            vectors[0],
            ptr(line),
            vectors[1],
            vectors[2],
            v2.to_bits(),
            v3.to_bits(),
        ]);
        10.0
    }

    unsafe extern "C" fn rec_automatic_dimension(
        d: ffi::DCM_d_type,
        value: f64,
        g1: *mut c_void,
        g2: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        p1: *mut f64,
        p2: *mut f64,
        v2: f64,
        v3: f64,
    ) {
        // SAFETY: the adapter gives null or two values for each help point.
        let points = unsafe { [first(p1), first(p2)] };
        push(vec![
            int(d.0),
            value.to_bits(),
            ptr(g1),
            ptr(g2),
            ptr(a1),
            ptr(a2),
            points[0],
            points[1],
            v2.to_bits(),
            v3.to_bits(),
        ]);
    }

    unsafe extern "C" fn rec_automatic_dir_dimension(
        kind: ffi::DCM_directed_type,
        value: f64,
        g1: *mut c_void,
        g2: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        direction: *mut f64,
        line_g: *mut c_void,
        line_a: *mut c_void,
        p1: *mut f64,
        p2: *mut f64,
        v2: f64,
        v3: f64,
    ) {
        // SAFETY: the adapter gives null or two values for each vector.
        let vectors = unsafe { [first(direction), first(p1), first(p2)] };
        push(vec![
            int(kind.0),
            value.to_bits(),
            ptr(g1),
            ptr(g2),
            ptr(a1),
            ptr(a2),
            vectors[0],
            ptr(line_g),
            ptr(line_a),
            vectors[1],
            vectors[2],
            v2.to_bits(),
            v3.to_bits(),
        ]);
    }

    /// The recording callback of `autocon_weight` and `automatic_constraint`: the same arguments.
    unsafe fn rec_constraint(
        d: ffi::DCM_d_type,
        pointers: [*mut c_void; 4],
        p1: *mut f64,
        p2: *mut f64,
        v1: f64,
        v2: f64,
    ) {
        let mut words = vec![int(d.0)];
        words.extend(pointers.map(ptr));
        // SAFETY: the caller gives null or two values for each help point.
        words.extend(unsafe { [first(p1), first(p2)] });
        words.extend([v1.to_bits(), v2.to_bits()]);
        push(words);
    }

    unsafe extern "C" fn rec_autocon_weight(
        d: ffi::DCM_d_type,
        g1: *mut c_void,
        g2: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        p1: *mut f64,
        p2: *mut f64,
        v1: f64,
        v2: f64,
    ) -> f64 {
        // SAFETY: the adapter gives null or two values for each help point.
        unsafe { rec_constraint(d, [g1, g2, a1, a2], p1, p2, v1, v2) };
        11.0
    }

    unsafe extern "C" fn rec_automatic_constraint(
        d: ffi::DCM_d_type,
        g1: *mut c_void,
        g2: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        p1: *mut f64,
        p2: *mut f64,
        v1: f64,
        v2: f64,
    ) {
        // SAFETY: the adapter gives null or two values for each help point.
        unsafe { rec_constraint(d, [g1, g2, a1, a2], p1, p2, v1, v2) };
    }

    unsafe extern "C" fn rec_autocon_weight3(
        d: ffi::DCM_d_type,
        g1: *mut c_void,
        g2: *mut c_void,
        g3: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        a3: *mut c_void,
    ) -> f64 {
        push(
            [int(d.0)]
                .into_iter()
                .chain([g1, g2, g3, a1, a2, a3].map(ptr))
                .collect(),
        );
        12.0
    }

    unsafe extern "C" fn rec_automatic_constraint3(
        d: ffi::DCM_d_type,
        g1: *mut c_void,
        g2: *mut c_void,
        g3: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        a3: *mut c_void,
    ) {
        push(
            [int(d.0)]
                .into_iter()
                .chain([g1, g2, g3, a1, a2, a3].map(ptr))
                .collect(),
        );
    }

    unsafe extern "C" fn rec_deduced_class(
        d: ffi::DCM_d_type,
        n: c_int,
        nodes: *mut *mut c_void,
        apps: *mut *mut c_void,
    ) {
        let count = usize::try_from(n).expect("a count of 0 or more");
        // SAFETY: the adapter gives two arrays of `n` pointers.
        let (nodes, apps) = unsafe {
            (
                core::slice::from_raw_parts(nodes, count),
                core::slice::from_raw_parts(apps, count),
            )
        };
        let mut words = vec![int(d.0), int(n)];
        words.extend(nodes.iter().chain(apps).map(|&pointer| ptr(pointer)));
        push(words);
    }

    unsafe extern "C" fn rec_deduced_constraint(
        d: ffi::DCM_d_type,
        g1: *mut c_void,
        g2: *mut c_void,
        g3: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        a3: *mut c_void,
        p1: *mut f64,
        p2: *mut f64,
        v1: f64,
        v2: f64,
    ) {
        let mut words = vec![int(d.0)];
        words.extend([g1, g2, g3, a1, a2, a3].map(ptr));
        // SAFETY: the adapter gives null or two values for each help point.
        words.extend(unsafe { [first(p1), first(p2)] });
        words.extend([v1.to_bits(), v2.to_bits()]);
        push(words);
    }

    unsafe extern "C" fn rec_deduced_constraint4(
        d: ffi::DCM_d_type,
        g1: *mut c_void,
        g2: *mut c_void,
        g3: *mut c_void,
        g4: *mut c_void,
        a1: *mut c_void,
        a2: *mut c_void,
        a3: *mut c_void,
        a4: *mut c_void,
    ) {
        push(
            [int(d.0)]
                .into_iter()
                .chain([g1, g2, g3, g4, a1, a2, a3, a4].map(ptr))
                .collect(),
        );
    }

    /// Each method gives each argument to the C callback at its position of the signature of the field. Each argument
    /// has a different value, and the one g node goes to a different position in each call.
    #[test]
    fn each_method_gives_the_arguments_in_the_c_sequence() {
        let mut app = CApp::default();
        app.register(DCM_frustum_functions {
            autodim_weight: Some(rec_autodim_weight),
            autodim_dir_weight: Some(rec_autodim_dir_weight),
            automatic_dimension: Some(rec_automatic_dimension),
            automatic_dir_dimension: Some(rec_automatic_dir_dimension),
            autocon_weight: Some(rec_autocon_weight),
            autocon_weight3: Some(rec_autocon_weight3),
            automatic_constraint: Some(rec_automatic_constraint),
            automatic_constraint3: Some(rec_automatic_constraint3),
            deduced_class: Some(rec_deduced_class),
            deduced_constraint: Some(rec_deduced_constraint),
            deduced_constraint4: Some(rec_deduced_constraint4),
            ..DCM_frustum_functions::default()
        });
        let id = dcm_core::model::arena::Arena::<dcm_core::system::nodes::GNode>::new().next_id();
        let AnyNode::G(g) = dcm_core::system::delete::g_handle(id) else {
            unreachable!("the handle of a g node is a g handle")
        };
        let gp = ptr(app.pointer(crate::handles::NodeId::G(id)));
        let a = |k: usize| AppPtr::from_addr(8 * k);
        let n = AppPtr::NULL;
        let b = |x: f64| x.to_bits();
        let (p, q, dir, none) = (Some([1.5, 0.0]), Some([3.0, 0.0]), Some([-3.0, 0.0]), u64::MAX);
        let (dir2, dir3) = (ffi::DCM_directed_type(2), ffi::DCM_directed_type(3));
        let weights = [
            app.autodim_weight(DType::Distance, 5.0, [a(1), a(2)], [p, None], [0.25, 0.5]),
            app.autodim_dir_weight(dir2, 4.0, [a(3), a(2)], dir, a(4), [None, q], [0.0, 1.0]),
            app.autocon_weight(
                DType::Coincident,
                [None, Some(g)],
                [a(1), a(2)],
                [Some([2.5, 0.0]), None],
                [0.75, 0.0],
            ),
            app.autocon_weight3(DType::Symmetric, [None, Some(g), None], [a(3), a(4), a(1)]),
        ];
        assert_eq!(weights.map(f64::to_bits), [9.0, 10.0, 11.0, 12.0].map(f64::to_bits));
        let answers = [
            app.automatic_dimension(DType::Radius, 1.5, [Some(g), None], [a(1), n], [None; 2], [0.0, 2.0]),
            app.automatic_dir_dimension(
                dir3,
                4.0,
                [None, Some(g)],
                [a(2), a(3)],
                dir,
                (Some(g), a(4)),
                [p, q],
                [0.125, 0.0],
            ),
            app.automatic_constraint(DType::Tangent, [Some(g), None], [a(1), a(4)], [None, q], [0.0, 6.0]),
            app.automatic_constraint3(DType::Symmetric, [None, None, Some(g)], [a(3), a(4), a(1)]),
            app.deduced_class(DType::Parallel, &[g], &[a(5)]),
            app.deduced_constraint(
                DType::Symmetric,
                [Some(g), None, None],
                [a(2), a(3), a(1)],
                [p, None],
                [7.0, 0.0],
            ),
            app.deduced_constraint4(
                DType::EqualDistance,
                [None, Some(g), None, None],
                [a(1), a(2), a(3), a(4)],
            ),
        ];
        assert_eq!(answers, [Ok(()); 7]);
        let expected: [Vec<u64>; 11] = [
            vec![0, b(5.0), 8, 16, b(1.5), none, b(0.25), b(0.5)],
            vec![2, b(4.0), 24, 16, b(-3.0), 32, none, b(3.0), b(0.0), b(1.0)],
            vec![6, 0, gp, 8, 16, b(2.5), none, b(0.75), b(0.0)],
            vec![9, 0, gp, 0, 24, 32, 8],
            vec![3, b(1.5), gp, 0, 8, 0, none, none, b(0.0), b(2.0)],
            vec![
                3,
                b(4.0),
                0,
                gp,
                16,
                24,
                b(-3.0),
                gp,
                32,
                b(1.5),
                b(3.0),
                b(0.125),
                b(0.0),
            ],
            vec![7, gp, 0, 8, 32, none, b(3.0), b(0.0), b(6.0)],
            vec![9, 0, 0, gp, 24, 32, 8],
            vec![4, 1, gp, 40],
            vec![9, gp, 0, 0, 16, 24, 8, b(1.5), none, b(7.0), b(0.0)],
            vec![13, 0, gp, 0, 0, 8, 16, 24, 32],
        ];
        CALLS.with(|calls| assert_eq!(*calls.borrow(), expected));
    }
}
