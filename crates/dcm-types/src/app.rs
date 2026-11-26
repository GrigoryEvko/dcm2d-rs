//! The application pointer: the value that the application gives for each object.

use core::ffi::c_void;

/// An application pointer: the value that identifies an object of the application.
///
/// The library gives the value back to the application and writes it to the journal with
/// `%p` (`operator<<(D3U_journal&, void const*)`, 0xb6c5d0). The library does not read the
/// memory at the pointer (interpretation: no frustum method reads it).
///
/// The Rust interface (`dcm`) and the callbacks (`dcm-frustum`) use this one type, thus it is
/// in the lowest crate.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct AppPtr(usize);

impl AppPtr {
    /// The null application pointer. The journal writes it as `NULL`.
    pub const NULL: Self = Self(0);

    /// Make an application pointer from a C pointer.
    #[must_use]
    pub fn from_raw(ptr: *mut c_void) -> Self {
        Self(ptr.expose_provenance())
    }

    /// Return the C pointer of this application pointer.
    #[must_use]
    pub fn as_raw(self) -> *mut c_void {
        core::ptr::with_exposed_provenance_mut(self.0)
    }

    /// Return true if this is the null pointer.
    #[must_use]
    pub const fn is_null(self) -> bool {
        self.0 == 0
    }

    /// Make an application pointer from an address. A Rust application can use any unique number, because
    /// the library does not read the memory at the pointer.
    #[must_use]
    pub const fn from_addr(addr: usize) -> Self {
        Self(addr)
    }

    /// Return the address of this application pointer.
    #[must_use]
    pub const fn addr(self) -> usize {
        self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn raw_pointer_comes_back_unchanged() {
        let mut value = 7_u8;
        let raw = (&raw mut value).cast::<c_void>();
        assert_eq!(AppPtr::from_raw(raw).as_raw(), raw);
        assert!(AppPtr::NULL.is_null());
        assert!(!AppPtr::from_raw(raw).is_null());
    }
}
