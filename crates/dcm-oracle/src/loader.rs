//! Open shared libraries, and open the original library one time in a process.
//!
//! The original library has global state, for example the variable `DCM_application_pointer`. Thus
//! this module opens it only one time, and it never closes it. [`acquire`] gives one test at a time
//! access to it.

use std::ffi::{CStr, CString, c_char, c_int, c_void};
use std::fmt;
use std::io::Write as _;
use std::ops::Deref;
use std::os::unix::ffi::OsStrExt;
use std::path::{Path, PathBuf};
use std::ptr::NonNull;
use std::sync::{Mutex, MutexGuard, OnceLock, PoisonError};

use crate::api::DcmApi;
use crate::elf;

/// The `dlopen` flag that binds all symbols before `dlopen` returns.
const RTLD_NOW: c_int = 0x2;
/// The `dlopen` flag that keeps the symbols of the library out of the global scope.
const RTLD_LOCAL: c_int = 0x0;
/// The `dlopen` flag that puts the symbols of the library into the global scope.
const RTLD_GLOBAL: c_int = 0x100;
/// The `dlopen` flag that puts the scope of the library before the global scope.
const RTLD_DEEPBIND: c_int = 0x8;

/// The environment variable that gives the path of the original `libdcu2d.so`.
pub const LIBRARY_VARIABLE: &str = "DCM_ORACLE_LIB";
/// The environment variable that gives the directory of the Intel runtime libraries.
pub const RUNTIME_VARIABLE: &str = "DCM_ORACLE_RUNTIME";
/// The environment variable that selects the [`MathsBinding`]: `libm` (the default) or `libimf`.
pub const MATHS_VARIABLE: &str = "DCM_ORACLE_MATHS";
/// The path of the original library if [`LIBRARY_VARIABLE`] is not set.
pub const DEFAULT_LIBRARY: &str = "/home/grigory/ai_research/reversing/dcu2d/linux-78.3.0/input/libdcu2d.so";
/// The directory of the Intel runtime libraries if [`RUNTIME_VARIABLE`] is not set.
pub const DEFAULT_RUNTIME: &str = "/home/grigory/comsol/comsol64/multiphysics/lib/glnxa64";
/// The Intel runtime libraries that the original library uses, in the sequence of the load.
///
/// The loader opens each one by its full path with `RTLD_GLOBAL`. Then the `NEEDED` entries of the
/// original library find them, and `LD_LIBRARY_PATH` is not necessary.
pub const RUNTIME_LIBRARIES: [&str; 4] = ["libintlc.so.5", "libirng.so", "libimf.so", "libsvml.so"];

unsafe extern "C" {
    /// Open a shared library.
    fn dlopen(filename: *const c_char, flag: c_int) -> *mut c_void;
    /// Find an exported symbol of an open library.
    fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    /// Close a shared library.
    fn dlclose(handle: *mut c_void) -> c_int;
    /// Give the text of the last loader error.
    fn dlerror() -> *mut c_char;
    /// Find the loaded file that contains an address.
    fn dladdr(address: *const c_void, info: *mut DlInfo) -> c_int;
}

/// The C structure `Dl_info` of `dladdr`.
#[repr(C)]
struct DlInfo {
    /// The path of the file that contains the address
    dli_fname: *const c_char,
    /// The load address of that file
    dli_fbase: *mut c_void,
    /// The name of the nearest symbol, or null
    dli_sname: *const c_char,
    /// The address of the nearest symbol, or null
    dli_saddr: *mut c_void,
}

/// An error of the oracle: a loader error, a file error, or an incorrect scenario.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Error(
    /// The text: what is incorrect and what to do
    String,
);

impl Error {
    /// Make an error from a text that tells what is incorrect and what to do.
    #[must_use]
    pub fn new(text: impl Into<String>) -> Self {
        Self(text.into())
    }
}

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
    /// The handle of `dlopen`
    handle: NonNull<c_void>,
}

// SAFETY: the handle of `dlopen` is a process-wide token. `dlsym` and `dlclose` are thread-safe.
unsafe impl Send for Library {}
// SAFETY: the methods only read the handle, and the loader functions are thread-safe.
unsafe impl Sync for Library {}

impl Library {
    /// Open a shared library with `RTLD_NOW | RTLD_LOCAL`. This runs the static constructors of the library.
    ///
    /// # Errors
    ///
    /// If the path has a zero byte, or if the loader cannot open the file or one of its dependencies.
    pub fn open(path: &Path) -> Result<Self, Error> {
        Self::open_with_flags(path, RTLD_NOW | RTLD_LOCAL)
    }

    /// Open a shared library with the `dlopen` flags `flags`.
    fn open_with_flags(path: &Path, flags: c_int) -> Result<Self, Error> {
        let name = CString::new(path.as_os_str().as_bytes())
            .map_err(|_| Error(format!("the path {} has a zero byte", path.display())))?;
        // SAFETY: the name is a zero-terminated text, and the flags are known `dlopen` flags.
        let handle = unsafe { dlopen(name.as_ptr(), flags) };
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
        // SAFETY: the handle is open, and the name is a zero-terminated text.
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

/// The file that contains an address, and the load address of that file, from `dladdr`.
///
/// # Errors
///
/// If no loaded file contains the address.
pub fn file_of(address: usize) -> Result<(PathBuf, usize), Error> {
    let mut info = DlInfo {
        dli_fname: std::ptr::null(),
        dli_fbase: std::ptr::null_mut(),
        dli_sname: std::ptr::null(),
        dli_saddr: std::ptr::null_mut(),
    };
    // SAFETY: `info` is a `Dl_info` that dladdr can write. dladdr compares the address value with the
    // loaded segments, and it does not read memory at the address.
    let found = unsafe { dladdr(std::ptr::without_provenance(address), &raw mut info) };
    if found == 0 || info.dli_fname.is_null() {
        return Err(Error(format!("no loaded file contains the address {address:#x}")));
    }
    // SAFETY: dladdr gives a zero-terminated name that stays in memory while the file is loaded.
    let name = unsafe { CStr::from_ptr(info.dli_fname) };
    let path = PathBuf::from(std::ffi::OsStr::from_bytes(name.to_bytes()));
    Ok((path, info.dli_fbase as usize))
}

/// The source of the maths functions (`atan2`, `sin`, `sincos`, and the others) of the original library.
///
/// The original library imports these functions with no symbol version. Its `NEEDED` list has
/// `libimf.so` before `libm.so.6`. A usual `dlopen` looks in the global scope of the process first.
/// Thus the provider depends on the program: a Rust program that uses a maths function has
/// `libm.so.6` in its global scope, and a program that uses none does not (the linker uses
/// `--as-needed`). Measured with `LD_DEBUG=bindings`: the test program of `tests/record.rs` binds
/// `atan2` to `libm.so.6`, and the example program `play` binds it to `libimf.so`.
///
/// Each binding gives the same provider in each program. The loader makes sure that all maths
/// imports come from the selected file, and the log header names it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MathsBinding {
    /// glibc `libm.so.6`, the library of the `f64` methods of Rust. The loader opens `libm.so.6` with
    /// `RTLD_GLOBAL` before the Intel libraries, then the original with `RTLD_NOW | RTLD_LOCAL`.
    Libm,
    /// Intel `libimf.so`. The loader opens the original with `RTLD_NOW | RTLD_LOCAL | RTLD_DEEPBIND`, thus
    /// the `NEEDED` sequence of the original applies.
    Libimf,
}

impl MathsBinding {
    /// The `dlopen` flags of the original library for this binding.
    const fn flags(self) -> c_int {
        match self {
            Self::Libm => RTLD_NOW | RTLD_LOCAL,
            Self::Libimf => RTLD_NOW | RTLD_LOCAL | RTLD_DEEPBIND,
        }
    }

    /// The file name that must give each maths function.
    #[must_use]
    pub const fn provider(self) -> &'static str {
        match self {
            Self::Libm => "libm.so.6",
            Self::Libimf => "libimf.so",
        }
    }
}

/// The paths of the original library and its runtime libraries.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Paths {
    /// The path of `libdcu2d.so`
    pub library: PathBuf,
    /// The directory that contains [`RUNTIME_LIBRARIES`]
    pub runtime: PathBuf,
    /// The source of the maths functions
    pub maths: MathsBinding,
}

impl Paths {
    /// Read the paths from [`LIBRARY_VARIABLE`], [`RUNTIME_VARIABLE`], and [`MATHS_VARIABLE`], with the defaults.
    ///
    /// # Errors
    ///
    /// If [`MATHS_VARIABLE`] has a value other than `libm` or `libimf`.
    pub fn from_environment() -> Result<Self, Error> {
        let library = std::env::var_os(LIBRARY_VARIABLE).map_or_else(|| PathBuf::from(DEFAULT_LIBRARY), PathBuf::from);
        let runtime = std::env::var_os(RUNTIME_VARIABLE).map_or_else(|| PathBuf::from(DEFAULT_RUNTIME), PathBuf::from);
        let maths = match std::env::var(MATHS_VARIABLE).as_deref() {
            Err(_) | Ok("" | "libm") => MathsBinding::Libm,
            Ok("libimf") => MathsBinding::Libimf,
            Ok(other) => {
                return Err(Error(format!(
                    "{MATHS_VARIABLE} has the value {other:?}. Set it to \"libm\" or \"libimf\", or remove it"
                )));
            }
        };
        Ok(Self {
            library,
            runtime,
            maths,
        })
    }

    /// Return the first file that is missing: the library or one of the runtime libraries.
    #[must_use]
    pub fn first_missing(&self) -> Option<PathBuf> {
        std::iter::once(self.library.clone())
            .chain(RUNTIME_LIBRARIES.iter().map(|name| self.runtime.join(name)))
            .find(|path| !path.is_file())
    }
}

/// The original library, open with its runtime libraries, and its table of C functions.
pub struct Original {
    /// The open `libdcu2d.so`
    library: Library,
    /// The libraries that the loader opened before the original. They stay open with it
    _runtime: Vec<Library>,
    /// The paths that the loader used
    paths: Paths,
    /// The C functions of the original
    api: DcmApi,
    /// The load address of the original
    base: usize,
    /// The file that gives each maths import
    maths: Vec<(String, String)>,
}

impl fmt::Debug for Original {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Original")
            .field("paths", &self.paths)
            .field("base", &format_args!("{:#x}", self.base))
            .field("maths", &self.maths)
            .finish_non_exhaustive()
    }
}

/// The maths functions that the original library imports (notes, section 2.4).
pub const MATHS_IMPORTS: [&str; 11] = [
    "sin", "cos", "sincos", "atan", "atan2", "acos", "asin", "tan", "pow", "log", "sqrt",
];

impl Original {
    /// Open the runtime libraries, then the original library, and find its C functions.
    fn load(paths: Paths) -> Result<Self, Error> {
        let mut runtime = Vec::new();
        if paths.maths == MathsBinding::Libm {
            runtime.push(Library::open_with_flags(
                Path::new("libm.so.6"),
                RTLD_NOW | RTLD_GLOBAL,
            )?);
        }
        for name in RUNTIME_LIBRARIES {
            runtime.push(Library::open_with_flags(
                &paths.runtime.join(name),
                RTLD_NOW | RTLD_GLOBAL,
            )?);
        }
        let library = Library::open_with_flags(&paths.library, paths.maths.flags())?;
        let api = DcmApi::load(&library)?;
        let anchor = library.symbol(c"DCM_add_g")?;
        let (_, base) = file_of(anchor.as_ptr().addr())?;
        let maths = elf::got_slots(&paths.library, &MATHS_IMPORTS)?
            .into_iter()
            .map(|(name, offset)| {
                let offset = usize::try_from(offset)
                    .map_err(|_| Error(format!("the GOT offset {offset:#x} of {name} is not an address")))?;
                let slot = base.wrapping_add(offset) as *const *const c_void;
                // SAFETY: `offset` is the GOT slot of a dynamic relocation of this file. RTLD_NOW filled
                // all slots before dlopen returned, and the file stays loaded.
                let target = unsafe { slot.read() };
                let provider = file_of(target.addr()).map_or_else(
                    |_| format!("{target:p}"),
                    |(path, _)| {
                        path.file_name()
                            .map_or_else(String::new, |n| n.to_string_lossy().into_owned())
                    },
                );
                Ok((name, provider))
            })
            .collect::<Result<Vec<_>, Error>>()?;
        let expected = paths.maths.provider();
        if let Some((name, file)) = maths.iter().find(|(_, file)| file != expected) {
            return Err(Error(format!(
                "the original gets {name} from {file}, but {MATHS_VARIABLE} selects {expected}. Report this \
                 binding problem, or select the other value"
            )));
        }
        Ok(Self {
            library,
            _runtime: runtime,
            paths,
            api,
            base,
            maths,
        })
    }

    /// The table of the C functions of the original library.
    #[must_use]
    pub const fn api(&self) -> &DcmApi {
        &self.api
    }

    /// The open original library.
    #[must_use]
    pub const fn library(&self) -> &Library {
        &self.library
    }

    /// The paths that the loader used.
    #[must_use]
    pub const fn paths(&self) -> &Paths {
        &self.paths
    }

    /// The load address of the original library: `dli_fbase` of `dladdr` on `DCM_add_g`.
    #[must_use]
    pub const fn base(&self) -> usize {
        self.base
    }

    /// The file that gives each maths function to the original library, in the sequence of [`MATHS_IMPORTS`].
    ///
    /// The values come from the GOT slots of the loaded library. An import with no slot is not in the list.
    #[must_use]
    pub fn maths_providers(&self) -> &[(String, String)] {
        &self.maths
    }

    /// A short text that identifies the library and the source of its maths functions, for a log header.
    #[must_use]
    pub fn label(&self) -> String {
        format!(
            "original libdcu2d.so 78.3.0, maths from {}",
            self.paths.maths.provider()
        )
    }
}

/// The original library of the process, after the first [`acquire`].
static ORIGINAL: OnceLock<Result<Original, Error>> = OnceLock::new();
/// The lock that gives one test at a time access to the original.
static ACCESS: Mutex<()> = Mutex::new(());

/// Exclusive access to the original library. The drop releases the access.
pub struct Oracle {
    /// The original library
    original: &'static Original,
    /// The lock, which the drop releases
    _access: MutexGuard<'static, ()>,
}

impl Deref for Oracle {
    type Target = Original;
    fn deref(&self) -> &Original {
        self.original
    }
}

/// Get exclusive access to the original library. Open it at the first call.
///
/// If a file is missing, the function writes the cause to the standard error stream, without the
/// capture of the test harness, and returns `Ok(None)`. Then the test must stop with no error.
///
/// # Errors
///
/// If the files are there but the loader cannot open them, or if the library does not export a function
/// of [`DcmApi`].
pub fn acquire() -> Result<Option<Oracle>, Error> {
    let access = ACCESS.lock().unwrap_or_else(PoisonError::into_inner);
    let paths = Paths::from_environment()?;
    if let Some(missing) = paths.first_missing() {
        let _ = writeln!(
            std::io::stderr(),
            "dcm-oracle: the test stops with no error, because {} is missing. Set {LIBRARY_VARIABLE} to the \
             path of libdcu2d.so and {RUNTIME_VARIABLE} to the directory of the Intel runtime libraries.",
            missing.display()
        );
        return Ok(None);
    }
    let original = ORIGINAL
        .get_or_init(|| Original::load(paths))
        .as_ref()
        .map_err(Clone::clone)?;
    Ok(Some(Oracle {
        original,
        _access: access,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_file_gives_an_error() {
        let error = Library::open(Path::new("/nonexistent/libdcu2d.so")).unwrap_err();
        assert!(error.to_string().contains("cannot open"), "{error}");
    }

    #[test]
    fn first_missing_finds_the_library() {
        let paths = Paths {
            library: PathBuf::from("/nonexistent/libdcu2d.so"),
            runtime: PathBuf::from("/nonexistent"),
            maths: MathsBinding::Libm,
        };
        assert_eq!(paths.first_missing(), Some(PathBuf::from("/nonexistent/libdcu2d.so")));
    }

    #[test]
    fn file_of_finds_the_c_library() {
        let (path, base) = file_of((dlsym as *const ()).addr()).unwrap();
        assert!(path.to_string_lossy().contains("libc"), "{}", path.display());
        assert_ne!(base, 0);
    }
}
