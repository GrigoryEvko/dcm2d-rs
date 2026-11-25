//! Load the original library for differential tests.
//!
//! This crate is for tests only. No crate of the library depends on it. It opens the original
//! `libdcu2d.so` with `dlopen` and finds its functions by name. The types of
//! [`dcm_types::ffi`] give the signatures.
//!
//! The original library needs the Intel runtime libraries (`libimf`, `libsvml`, `libirng`, and
//! `libintlc`). COMSOL has them in `lib/glnxa64`. Put that directory into `LD_LIBRARY_PATH`.

use std::ffi::{CStr, CString, c_char, c_int, c_void};
use std::fmt;
use std::os::unix::ffi::OsStrExt;
use std::path::Path;
use std::ptr::NonNull;

const RTLD_NOW: c_int = 2;
const RTLD_LOCAL: c_int = 0;

unsafe extern "C" {
    fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
    fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    fn dlclose(handle: *mut c_void) -> c_int;
    fn dlerror() -> *mut c_char;
}

/// An error of the dynamic loader.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Error(String);

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

/// Return the last message of the dynamic loader, with a context.
fn last_error(context: &str) -> Error {
    // SAFETY: dlerror returns null or a pointer to a zero-terminated text of the loader.
    let message = unsafe { dlerror() };
    let detail = if message.is_null() {
        "no message from the loader".to_owned()
    } else {
        // SAFETY: the pointer is not null, and the loader keeps the text until the next call.
        unsafe { CStr::from_ptr(message) }.to_string_lossy().into_owned()
    };
    Error(format!("{context}: {detail}"))
}

/// An open shared library. The drop closes it.
#[derive(Debug)]
pub struct Library {
    handle: NonNull<c_void>,
}

impl Library {
    /// Open a shared library. This runs the static constructors of the library.
    ///
    /// # Errors
    ///
    /// If the path has a zero byte, or if the loader cannot open the file or one of its dependencies.
    pub fn open(path: &Path) -> Result<Self, Error> {
        let name = CString::new(path.as_os_str().as_bytes())
            .map_err(|_| Error(format!("the path {} has a zero byte", path.display())))?;
        // SAFETY: the name is a valid zero-terminated text, and the flags are valid.
        let handle = unsafe { dlopen(name.as_ptr(), RTLD_NOW | RTLD_LOCAL) };
        NonNull::new(handle)
            .map(|handle| Self { handle })
            .ok_or_else(|| last_error(&format!("cannot open {}", path.display())))
    }

    /// Return the address of an exported symbol.
    ///
    /// # Errors
    ///
    /// If the library does not export the symbol.
    pub fn symbol(&self, name: &CStr) -> Result<NonNull<c_void>, Error> {
        // SAFETY: the handle is open, and the name is a valid zero-terminated text.
        let address = unsafe { dlsym(self.handle.as_ptr(), name.as_ptr()) };
        NonNull::new(address).ok_or_else(|| last_error(&format!("cannot find {}", name.to_string_lossy())))
    }
}

impl Drop for Library {
    fn drop(&mut self) {
        // SAFETY: the handle is open, and no other value owns it.
        unsafe { dlclose(self.handle.as_ptr()) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_file_gives_an_error() {
        let error = Library::open(Path::new("/nonexistent/libdcu2d.so")).unwrap_err();
        assert!(error.to_string().contains("cannot open"), "{error}");
    }
}
