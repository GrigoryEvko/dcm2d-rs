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
}
