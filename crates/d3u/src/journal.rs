//! The journal writer of the original: `D3U_journaller`, `D3U_journal_file`, `D3U_line_wrapper`, and `D3U_journal`
//! (unit `uu_journal`, 0xb6a750 thru 0xb6ee20, notes section 125).
//!
//! A [`Journaller`] holds the line counter and the open journal file of one system. Each API call and each frustum call
//! makes a [`Call`]: the call takes a line number, also when no file is open, and it writes two lines with
//! [`Call::line`]. A line is a sequence of tokens with one space between two tokens. [`Line`] gives the token writers.
//! The line wrapper breaks a line that is longer than 119 characters with ` \`.
//!
//! The text formats of `printf` (`%.17g`, `%f`) come from the C library, thus the bytes agree with the original.

use std::fmt::Write as _;
use std::io::{self, Write};
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};
use std::time::Instant;

/// The width of the line wrapper (wrapper +8, `D3U_journal_file`, 0xb6c160).
pub const WIDTH: usize = 120;

/// The clock of the call times (`D3U_perf_time`).
pub trait Clock: Send {
    /// Return a time in seconds.
    fn now(&self) -> f64;
}

/// The clock of the process: the seconds since its first use.
#[derive(Debug, Default)]
pub struct SteadyClock {
    /// The time of the first use
    start: OnceLock<Instant>,
}

impl Clock for SteadyClock {
    fn now(&self) -> f64 {
        self.start.get_or_init(Instant::now).elapsed().as_secs_f64()
    }
}

/// A clock with one time, for tests: each call takes 0 seconds.
#[derive(Clone, Copy, Debug)]
pub struct FixedClock(pub f64);

impl Clock for FixedClock {
    fn now(&self) -> f64 {
        self.0
    }
}

/// Format one `double` with a C format of one conversion, for example `%.17g`.
fn c_format(format: &core::ffi::CStr, value: f64) -> String {
    unsafe extern "C" {
        /// The C function `snprintf`.
        fn snprintf(buffer: *mut core::ffi::c_char, size: usize, format: *const core::ffi::c_char, ...) -> i32;
    }
    let mut buffer = [0_u8; 64];
    // SAFETY: the buffer has 64 bytes, and `snprintf` writes 64 bytes or less with the zero at the end. The caller
    // gives a format with one `double` conversion, and the argument is one `double`.
    let length = unsafe { snprintf(buffer.as_mut_ptr().cast(), buffer.len(), format.as_ptr(), value) };
    let length = usize::try_from(length).unwrap_or(0).min(buffer.len() - 1);
    String::from_utf8_lossy(&buffer[..length]).into_owned()
}

/// Return the text of a `double` in the journal: `%.17g` (`operator<<(D3U_journal&, double)`, 0xb6ceb0).
#[must_use]
pub fn double_text(value: f64) -> String {
    c_format(c"%.17g", value)
}

/// Return the text of a `double` in a transmit file: `%.16g` (`DCM2_debug_xmit::write_entry(char const*, double)`,
/// 0x338d20).
#[must_use]
pub fn xmit_double_text(value: f64) -> String {
    c_format(c"%.16g", value)
}

/// Return the C text `%+.16g` of a `double`: the constant of an equation in the expression of the debug transmit file
/// (`DCM2_debug_xmit::get_expression`, 0x342060).
#[must_use]
pub fn xmit_signed_double_text(value: f64) -> String {
    c_format(c"%+.16g", value)
}

/// Return the C text `%g` of a `double`, as the warning of `jou_init` (0x39b620) writes it.
#[must_use]
pub fn g_text(value: f64) -> String {
    c_format(c"%g", value)
}

/// The line wrapper: `D3U_line_wrapper::write` (0xb6b3e0). It keeps the bytes of one line until the line end, and it
/// breaks a line that does not fit into [`WIDTH`] bytes with the line end.
#[derive(Debug)]
pub struct LineWrapper {
    /// The bytes of the current line (wrapper +16 and +24)
    buffer: Vec<u8>,
    /// Flush the file after each line (wrapper +32)
    flush: bool,
}

impl LineWrapper {
    /// Make an empty wrapper.
    #[must_use]
    pub fn new(flush: bool) -> Self {
        Self {
            buffer: Vec::with_capacity(WIDTH),
            flush,
        }
    }

    /// Add bytes to the line. When the buffer is full and more bytes come, write the buffer up to the last space at
    /// index 117 or less (but not less than 60), then `\` and a line end, and keep the remaining bytes. If no space is
    /// in that range, the break is after index 117. O(n) in the bytes.
    ///
    /// # Errors
    ///
    /// If the file write fails.
    pub fn write(&mut self, out: &mut dyn Write, mut bytes: &[u8]) -> io::Result<()> {
        while !bytes.is_empty() {
            let room = WIDTH - self.buffer.len();
            if room >= bytes.len() {
                self.buffer.extend_from_slice(bytes);
                return Ok(());
            }
            self.buffer.extend_from_slice(&bytes[..room]);
            bytes = &bytes[room..];
            let low = WIDTH / 2;
            let high = WIDTH - 3;
            let cut = (low..=high).rev().find(|&k| self.buffer[k] == b' ').unwrap_or(high);
            out.write_all(&self.buffer[..=cut])?;
            out.write_all(b"\\\n")?;
            self.buffer.drain(..=cut);
        }
        Ok(())
    }

    /// Write the kept bytes to the file, and flush the file if the flush flag is set (the end of `jendl`, 0xb6d290).
    ///
    /// # Errors
    ///
    /// If the file write fails.
    pub fn end_line(&mut self, out: &mut dyn Write) -> io::Result<()> {
        if self.buffer.is_empty() {
            return Ok(());
        }
        out.write_all(&self.buffer)?;
        self.buffer.clear();
        if self.flush { out.flush() } else { Ok(()) }
    }
}

/// The names of the transmit sections of a journal (`D3U_xmit_in_jou`) in the order of their values, with the index
/// of the counter of each name and `true` if the section increments that counter first: `D3U_journal_file::write_xmit`
/// (0xb6bb60). A start section increments its counter, and its end section writes the same number.
const XMIT_SECTIONS: [(&str, usize, bool); 30] = [
    ("start_eval", 0, true),
    ("end_eval", 0, false),
    ("start_re_eval", 1, true),
    ("end_re_eval", 1, false),
    ("start_move_eval", 2, true),
    ("end_move_eval", 2, false),
    ("start_dyn_eval", 3, true),
    ("end_dyn_eval", 3, false),
    ("start_journal", 4, true),
    ("start_auto_con", 5, true),
    ("end_auto_con", 5, false),
    ("start_auto_dim", 6, true),
    ("end_auto_dim", 6, false),
    ("start_pgm_create_offset", 7, true),
    ("end_pgm_create_offset", 7, false),
    ("start_pgm_edge_approx", 8, true),
    ("end_pgm_edge_approx", 8, false),
    ("start_pgm_loop_from_subloop", 9, true),
    ("end_pgm_loop_from_subloop", 9, false),
    ("start_pgm_create_enclosing_loop", 10, true),
    ("end_pgm_create_enclosing_loop", 10, false),
    ("start_configure", 11, true),
    ("end_configure", 11, false),
    ("end_configure_transforms_on", 11, false),
    ("start_configure_update", 12, true),
    ("end_configure_update", 12, false),
    ("CCI_underdefined_start", 13, true),
    ("CCI_underdefined_end", 13, false),
    ("CCI_solvable_start", 14, true),
    ("CCI_solvable_end", 14, false),
];

/// The counters of the transmit sections (`eval_num`, `re_eval_num`, and the others): the static variables of
/// `D3U_journal_file::write_xmit` (0xb6bb60). They are global to the process, thus they continue across the systems
/// and across the journal files of the process. The null journal file does not change them.
static XMIT_NUMBERS: Mutex<[i32; 15]> = Mutex::new([0; 15]);

/// Return the name and the number of the transmit section `kind` (`D3U_xmit_in_jou`), and increment the counter of a
/// start section first. A value with no name gives an empty name and the number 0 (the `default` case).
fn xmit_section_number(kind: i32) -> (&'static str, i32) {
    let Some(&(name, counter, start)) = usize::try_from(kind).ok().and_then(|k| XMIT_SECTIONS.get(k)) else {
        return ("", 0);
    };
    let mut numbers = XMIT_NUMBERS.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    if start {
        numbers[counter] = numbers[counter].wrapping_add(1);
    }
    (name, numbers[counter])
}

/// One open journal file: `D3U_journal_file` (0xb6c160).
pub struct JournalFile {
    /// The file, or a sink for the null journal file of an empty name (`D3U_null_journal_file`, 0xd9c350)
    out: Box<dyn Write + Send>,
    /// The null journal file: its writers write nothing, and its transmit sections do not change the counters
    null: bool,
    /// The line wrapper (jfile +24)
    wrapper: LineWrapper,
    /// The depth of nested calls (jfile +8)
    depth: i32,
    /// A token gets a space before it (jfile +12)
    space: bool,
    /// The current task (the thread keys +112 and +116 of the jfile): the index and the address of the task set of
    /// a `run_single_task`, which each line start writes as `[ %tasks : index ]`
    task: Option<(usize, i32)>,
    /// The task before the current task (the thread keys +120 and +124), which the end of the task restores
    saved_task: Option<(usize, i32)>,
}

impl core::fmt::Debug for JournalFile {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("JournalFile")
            .field("depth", &self.depth)
            .field("space", &self.space)
            .finish_non_exhaustive()
    }
}

impl JournalFile {
    /// Make a journal file that writes to `out`.
    #[must_use]
    pub fn new(out: Box<dyn Write + Send>, flush: bool) -> Self {
        Self {
            out,
            null: false,
            wrapper: LineWrapper::new(flush),
            depth: 0,
            space: false,
            task: None,
            saved_task: None,
        }
    }

    /// `D3U_journal_file::set_current_task(index, tasks)` (0xb6c370): a task set that is not null becomes the current
    /// task, and the task before it is kept. `None` gives the kept task back. O(1).
    pub fn set_current_task(&mut self, task: Option<(usize, i32)>) {
        if task.is_some() {
            self.saved_task = self.task;
            self.task = task;
        } else {
            self.task = self.saved_task.take();
        }
    }

    /// Make the null journal file of an empty name (`D3U_null_journal_file`, 0xd9c350): it writes nothing.
    #[must_use]
    pub fn null() -> Self {
        Self {
            null: true,
            ..Self::new(Box::new(io::sink()), false)
        }
    }

    /// Write a transmit section: `D3U_journal_file::write_xmit(kind, text)` (0xb6bb60). The line
    /// `\n#XMIT START name_n\n` goes through the wrapper, then the wrapper writes its bytes. The text goes directly
    /// to the file (the `fwrite` of each block of 120 bytes, with no wrapper). Then `#XMIT END\n\n` goes through the
    /// wrapper, and the wrapper writes its bytes. The null journal file (`D3U_null_journal_file::write_xmit`, 0xb6b2c0)
    /// writes nothing and does not change the counters. O(n) in the bytes of the text.
    pub fn write_xmit(&mut self, kind: i32, text: &[u8]) {
        if self.null {
            return;
        }
        let (name, number) = xmit_section_number(kind);
        self.raw(format!("\n#XMIT START {name}_{number}\n").as_bytes());
        let _ = self.wrapper.end_line(&mut *self.out);
        let _ = self.out.write_all(text);
        self.raw(b"#XMIT END\n\n");
        let _ = self.wrapper.end_line(&mut *self.out);
    }

    /// Write raw text directly to the file, with no wrapper: `D3U_journaller::write_string` (0xb6b1a0) is one `fwrite`
    /// of the text, then a flush if the flush flag is set. Thus a text of more than one line is not broken. A write
    /// error stops the journal text, as a failed `fwrite` of the original does, and the library continues.
    pub fn write_string(&mut self, text: &str) {
        let _ = self.out.write_all(text.as_bytes());
        if self.wrapper.flush {
            let _ = self.out.flush();
        }
    }

    /// Write a comment line with the indent of the depth: `D3U_journal_file::write_comment` (0xb6ba30). The indent,
    /// `# `, the text, and the line end go through the wrapper, then the wrapper writes its bytes.
    pub fn write_comment(&mut self, text: &str) {
        let line = format!("{}# {text}\n", indent(self.depth));
        self.raw(line.as_bytes());
        let _ = self.wrapper.end_line(&mut *self.out);
    }

    /// Write one byte sequence through the wrapper.
    fn raw(&mut self, bytes: &[u8]) {
        let _ = self.wrapper.write(&mut *self.out, bytes);
    }
}

/// Return the indent of a depth (`begin_entry`, 0xb6c670): none for 0 and 1, then 4 spaces for each level, with a
/// maximum of 16.
#[must_use]
pub const fn indent(depth: i32) -> &'static str {
    match depth {
        i32::MIN..=1 => "",
        2 => "    ",
        3 => "        ",
        4 => "            ",
        _ => "                ",
    }
}

/// The state of a journaller that the mutex holds.
struct State {
    /// The open journal file
    file: Option<JournalFile>,
    /// The names of the files that this journaller opened before (journaller +48): an open appends to them
    opened: Vec<String>,
    /// The clock of the times
    clock: Box<dyn Clock>,
    /// The frustum calls write lines (globals +144: not `DCM_JOU_OPT_FRU_OFF`)
    frustum: bool,
    /// The name of the open file
    name: String,
    /// The journal options and the count of `set_jou_opts` (manager +2208 and +2212, 0x6949e0)
    options: (u32, i32),
    /// The first call that took a line number with no known rule, before a file was open
    guessed: Option<String>,
}

/// The state of a journaller: the parts that a call with no open file reads with no lock, and the mutex.
///
/// A call with no open file reads only the atomics (the fast path). Thus a callback of an application that never opens
/// a journal takes no lock and makes no clone of the journaller.
struct Shared {
    /// The last line number (journaller +44). The first number is 0
    line: AtomicI32,
    /// The mutex holds a file. Only [`Journaller::open`] and [`Journaller::close`] change it, with the lock
    open: AtomicBool,
    /// The mutex holds a guess: thus each subsequent guess has no effect
    guessed: AtomicBool,
    /// The other parts. Each line holds the lock while it writes, as `begin_entry` and `jendl` hold the mutex jfile +32
    state: Mutex<State>,
}

/// The journaller of one system: `D3U_journaller` (globals +0 of the manager). A clone refers to the same journaller.
#[derive(Clone)]
pub struct Journaller {
    /// The state
    shared: Arc<Shared>,
}

impl core::fmt::Debug for Journaller {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let state = self.lock();
        f.debug_struct("Journaller")
            .field("line", &self.last_line())
            .field("file", &state.file)
            .finish_non_exhaustive()
    }
}

impl Default for Journaller {
    fn default() -> Self {
        Self::new(Box::new(SteadyClock::default()))
    }
}

impl Journaller {
    /// Make a journaller with no file, with the clock `clock`. The line counter starts at -1, thus the first call
    /// gets the number 0 (measured: the registration after the construction gets 0).
    #[must_use]
    pub fn new(clock: Box<dyn Clock>) -> Self {
        Self {
            shared: Arc::new(Shared {
                line: AtomicI32::new(-1),
                open: AtomicBool::new(false),
                guessed: AtomicBool::new(false),
                state: Mutex::new(State {
                    file: None,
                    opened: Vec::new(),
                    clock,
                    frustum: true,
                    name: String::new(),
                    options: (0, 0),
                    guessed: None,
                }),
            }),
        }
    }

    /// Tell the journaller that the call `name` took a line number with no known rule (a call with no port of its
    /// lines). If no file is open, keep the first such name: refer to [`Self::guessed`]. After the first guess, and
    /// while a file is open, the function takes no lock.
    pub fn guess(&self, name: &str) {
        if self.shared.guessed.load(Ordering::Relaxed) || self.is_open() {
            return;
        }
        let mut state = self.lock();
        if state.file.is_none() && state.guessed.is_none() {
            state.guessed = Some(name.to_owned());
            self.shared.guessed.store(true, Ordering::Relaxed);
        }
    }

    /// Return the first call that took a line number with no known rule while no file was open. A journal that opens
    /// after such a call can have incorrect line numbers.
    #[must_use]
    pub fn guessed(&self) -> Option<String> {
        self.lock().guessed.clone()
    }

    /// Keep the journal options and the count: `set_jou_opts` (0x6949e0).
    pub fn set_options(&self, options: u32, n: i32) {
        self.lock().options = (options, n);
    }

    /// Return the journal options and the count of the last [`Self::set_options`].
    #[must_use]
    pub fn options(&self) -> (u32, i32) {
        self.lock().options
    }

    /// Return the name of the open file, or `None` if no file is open.
    #[must_use]
    pub fn open_name(&self) -> Option<String> {
        let state = self.lock();
        state.file.as_ref().map(|_| state.name.clone())
    }

    /// Return an address that identifies this journaller. It stays the same for the life of the journaller.
    #[must_use]
    pub fn address(&self) -> usize {
        Arc::as_ptr(&self.shared).addr()
    }

    /// Tell if the frustum calls write lines: the byte globals +144 of the open (`open_journal_file`, 0x698840).
    pub fn set_frustum(&self, on: bool) {
        self.lock().frustum = on;
    }

    /// Start a frustum call: as [`Self::call`] with no system, but the call writes lines only if the frustum calls
    /// write lines. With no open file, the function takes no lock.
    pub fn frustum_call(&self, name: &'static str) -> Call {
        let mut call = self.call(name, 0);
        if call.journaller.is_some() {
            let mut state = self.lock();
            if !state.frustum {
                if let Some(file) = state.file.as_mut() {
                    file.depth -= 1;
                }
                call.journaller = None;
            }
        }
        call
    }

    /// Lock the state. A panic during a line leaves the state usable.
    fn lock(&self) -> MutexGuard<'_, State> {
        self.shared
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// Increment the line counter and return the new number: `D3U_journaller::next_line` (0xb6aff0). O(1), with no
    /// lock. The original does `mov`, `add`, `mov` with no `lock` prefix, thus two threads can get the same number. The
    /// relaxed load and store give the same instructions.
    pub fn next_line(&self) -> i32 {
        let line = self.shared.line.load(Ordering::Relaxed) + 1;
        self.shared.line.store(line, Ordering::Relaxed);
        line
    }

    /// Return the last line number: `D3U_journaller::last_line` (0xb6afe0).
    #[must_use]
    pub fn last_line(&self) -> i32 {
        self.shared.line.load(Ordering::Relaxed)
    }

    /// Return `true` if a journal file is open. The function takes no lock.
    #[must_use]
    pub fn is_open(&self) -> bool {
        self.shared.open.load(Ordering::Acquire)
    }

    /// Return `true` if this journaller opened the file `name` before.
    #[must_use]
    pub fn opened_before(&self, name: &str) -> bool {
        self.lock().opened.iter().any(|known| known == name)
    }

    /// Use `file` as the open journal file, and keep `name` in the list of opened names. A file that is open closes
    /// first (`start_journalling`, 0xb6aaf0).
    pub fn open(&self, name: &str, file: JournalFile) {
        let mut state = self.lock();
        if !state.opened.iter().any(|known| known == name) {
            state.opened.push(name.to_owned());
        }
        name.clone_into(&mut state.name);
        state.file = Some(file);
        self.shared.open.store(true, Ordering::Release);
    }

    /// Close the journal file (`D3U_journaller::close_journal_file`, 0xb6a940). A journal with no file does nothing.
    pub fn close(&self) {
        let file = {
            let mut state = self.lock();
            self.shared.open.store(false, Ordering::Release);
            state.file.take()
        };
        if let Some(mut file) = file {
            let _ = file.wrapper.end_line(&mut *file.out);
            let _ = file.out.flush();
        }
    }

    /// Forget the journal: `D3U_journaller::wipe_memory` (0xb6b000) of the backdoor `DCM2_reset_journalling`. If a file
    /// is open or the list of the opened names is not empty, the function closes the file with no end lines, and
    /// clears the name and the list. Thus a subsequent open of a known name starts a new file. The line counter does
    /// not change.
    pub fn wipe_memory(&self) {
        let file = {
            let mut state = self.lock();
            if !self.is_open() && state.opened.is_empty() {
                return;
            }
            self.shared.open.store(false, Ordering::Release);
            state.opened.clear();
            state.name.clear();
            state.file.take()
        };
        if let Some(mut file) = file {
            let _ = file.wrapper.end_line(&mut *file.out);
            let _ = file.out.flush();
        }
    }

    /// Run `work` on the open file, if a file is open.
    pub fn with_file(&self, work: impl FnOnce(&mut JournalFile)) {
        if let Some(file) = self.lock().file.as_mut() {
            work(file);
        }
    }

    /// Start a call: take a line number, and increment the depth if a file is open. `system` is the address of the
    /// system object, or 0 for a frustum call (no `->` in the line). With no open file, the function takes no lock and
    /// makes no clone of the journaller.
    pub fn call(&self, name: &'static str, system: usize) -> Call {
        let mut call = Call {
            journaller: None,
            name,
            system,
            line: 0,
            start: None,
        };
        if !self.is_open() {
            call.line = self.next_line();
            return call;
        }
        let mut state = self.lock();
        call.line = self.next_line();
        if let Some(file) = state.file.as_mut() {
            file.depth += 1;
            call.journaller = Some(self.clone());
        }
        call
    }
}

/// One call in the journal: `D3U_journal` (the object of one wrapper call). The drop decrements the depth.
pub struct Call {
    /// The journaller, if a file was open at the start of the call. A call with no file holds no journaller
    journaller: Option<Journaller>,
    /// The entry name (+8)
    name: &'static str,
    /// The address of the system, or 0 (+16)
    system: usize,
    /// The line number (+24)
    line: i32,
    /// The time of the first line end (+32 and +40)
    start: Option<f64>,
}

impl core::fmt::Debug for Call {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Call")
            .field("name", &self.name)
            .field("line", &self.line)
            .finish_non_exhaustive()
    }
}

impl Call {
    /// Return the line number of the call.
    #[must_use]
    pub const fn number(&self) -> i32 {
        self.line
    }

    /// Return `true` if the call writes lines: a file was open at its start and is open at this time.
    #[must_use]
    pub fn writes(&self) -> bool {
        self.journaller.as_ref().is_some_and(Journaller::is_open)
    }

    /// Write one line of the call: the start of the entry, the tokens of `write`, and the end (`jendl`, 0xb6d290).
    /// The first line has no time. The second line gives the time since the end of the first line. If no file is open,
    /// the function does nothing and does not call `write`.
    pub fn line(&mut self, write: impl FnOnce(&mut Line<'_>)) {
        let Some(journaller) = &self.journaller else { return };
        let mut state = journaller.lock();
        let now = state.clock.now();
        let Some(file) = state.file.as_mut() else { return };
        let mut line = Line {
            file,
            started: false,
            returned: false,
            name: self.name,
            system: self.system,
            number: self.line,
        };
        write(&mut line);
        if !line.returned {
            line.token(")");
        }
        match self.start.take() {
            None => self.start = Some(now),
            Some(start) => {
                line.token(&c_format(c"(%f)", now - start));
            }
        }
        line.file.space = false;
        line.file.raw(b"\n");
        let file = line.file;
        let _ = file.wrapper.end_line(&mut *file.out);
    }

    /// Write a comment line with the indent of the depth, if a file is open.
    pub fn comment(&self, text: &str) {
        if let Some(journaller) = &self.journaller {
            journaller.with_file(|file| file.write_comment(text));
        }
    }
}

impl Drop for Call {
    fn drop(&mut self) {
        if let Some(journaller) = &self.journaller {
            journaller.with_file(|file| file.depth -= 1);
        }
    }
}

/// The tokens of one line. The first token starts the entry (`begin_entry`, 0xb6c670): the indent, the line number,
/// the system pointer and `->` for an API call, the name, and `(`.
pub struct Line<'a> {
    /// The open file
    file: &'a mut JournalFile,
    /// `begin_entry` ran (state 3)
    started: bool,
    /// `returning` ran (state 4)
    returned: bool,
    /// The entry name
    name: &'static str,
    /// The system pointer, or 0
    system: usize,
    /// The line number
    number: i32,
}

impl core::fmt::Debug for Line<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Line").field("name", &self.name).finish_non_exhaustive()
    }
}

impl Line<'_> {
    /// Write the start of the entry. During a task ([`JournalFile::set_current_task`]), the tag `[ %tasks : index ]`
    /// comes before the name.
    fn begin(&mut self) {
        self.started = true;
        let depth = self.file.depth;
        self.file.space = false;
        self.file.raw(indent(depth).as_bytes());
        self.file.space = false;
        let number = self.number.to_string();
        self.file.raw(number.as_bytes());
        self.file.space = true;
        if self.system != 0 {
            let pointer = format!("%{:#x}", self.system);
            self.token(&pointer);
            self.token("->");
        }
        if let Some((tasks, index)) = self.file.task {
            self.token("[").pointer(tasks).token(":").int(index).token("]");
        }
        let name = self.name;
        self.token(name);
        self.token("(");
    }

    /// Write one token with a space before it: `D3U_journal::write` (0xb6c8f0).
    pub fn token(&mut self, text: &str) -> &mut Self {
        if !self.started {
            self.begin();
        }
        if self.file.space {
            self.file.raw(b" ");
        }
        self.file.space = true;
        self.file.raw(text.as_bytes());
        self
    }

    /// Write a pointer: `%%%p`, or `NULL` for 0 (0xb6c5d0).
    pub fn pointer(&mut self, address: usize) -> &mut Self {
        if address == 0 {
            return self.token("NULL");
        }
        let text = format!("%{address:#x}");
        self.token(&text)
    }

    /// Write an `int`: `%d` (0xb6cc90).
    pub fn int(&mut self, value: i32) -> &mut Self {
        self.token(&value.to_string())
    }

    /// Write an `unsigned int`: `%u` (0xb6cda0).
    pub fn uint(&mut self, value: u32) -> &mut Self {
        self.token(&value.to_string())
    }

    /// Write a `double`: `%.17g` (0xb6ceb0).
    pub fn double(&mut self, value: f64) -> &mut Self {
        self.token(&double_text(value))
    }

    /// Write a Boolean: `TRUE`, `FALSE`, or `%d` for a different value (`DCU_boolean`, 0xb6d8d0).
    pub fn boolean(&mut self, value: i32) -> &mut Self {
        match value {
            0 => self.token("FALSE"),
            1 => self.token("TRUE"),
            _ => self.int(value),
        }
    }

    /// Write an enum value: its text, or the two tokens `ERROR->` and `%d` for a value with no text (`enum_error`,
    /// 0xb6e580).
    pub fn enumeration(&mut self, text: Option<&str>, value: i32) -> &mut Self {
        match text {
            Some(text) => self.token(text),
            None => self.token("ERROR->").int(value),
        }
    }

    /// Write a quoted text, or `NULL` for no text (`quote`, 0xb6d870). The text has a maximum of 2048 bytes. The bytes
    /// `"`, `'`, `?`, and `\` get a `\` before them.
    ///
    /// # Panics
    ///
    /// For a control byte 7 thru 13: the escape of these bytes has no port (task B.7).
    pub fn quoted(&mut self, text: Option<&[u8]>) -> &mut Self {
        let Some(text) = text else { return self.token("NULL") };
        let mut out = String::from("\"");
        for &byte in text.iter().take(2048).take_while(|&&byte| byte != 0) {
            match byte {
                b'"' | b'\'' | b'?' | b'\\' => {
                    out.push('\\');
                    out.push(char::from(byte));
                }
                7..=13 => panic!("quote (0xb6d870): the escape of the control byte {byte} has no port (task B.7)"),
                _ => {
                    let _ = write!(out, "{}", char::from(byte));
                }
            }
        }
        out.push('"');
        self.token(&out)
    }

    /// Write `) :` and go to the result: `returning` (0xb6d1a0). The end of the line then writes no `)`.
    pub fn returning(&mut self) -> &mut Self {
        self.token(") :");
        self.returned = true;
        self
    }

    /// Write an output vector: `&(`, the values, and `)` (`vector2`, 0xb6d990, and `vector3`, `vector6`).
    pub fn vector(&mut self, values: &[f64]) -> &mut Self {
        self.token("&(");
        for &value in values {
            self.double(value);
        }
        self.token(")")
    }

    /// Write a 3×3 transform: `[ [ a b c ] [ d e f ] [ g h i ] ]` (`transform2`, 0xb6df50).
    pub fn transform(&mut self, matrix: &[[f64; 3]; 3]) -> &mut Self {
        self.token("[");
        for row in matrix {
            self.token("[");
            for &value in row {
                self.double(value);
            }
            self.token("]");
        }
        self.token("]")
    }

    /// Write the contents of an output pointer: `&` and the text of the value, as one token (`contents`).
    pub fn contents(&mut self, text: &str) -> &mut Self {
        self.token(&format!("&{text}"))
    }

    /// Write the contents of an output `double`: `&` and `%.17g`.
    pub fn contents_double(&mut self, value: f64) -> &mut Self {
        self.contents(&double_text(value))
    }

    /// Write the contents of an output enum: `&` and its text. A value with no text has no port (task B.7).
    ///
    /// # Panics
    ///
    /// For a value with no text: the form of `contents` for `enum_error` is not known.
    pub fn contents_enum(&mut self, text: Option<&str>, value: i32) -> &mut Self {
        let Some(text) = text else {
            panic!("contents: the output enum value {value} has no text, and its form has no port (task B.7)")
        };
        self.contents(text)
    }

    /// Write a set of bits: `[`, the names of the set bits with `|` between them, and `]`. `names` gives the name of
    /// one bit (the `D3U_jarray` writers and `journal_options`, 0x669820). O(32).
    ///
    /// # Panics
    ///
    /// For a set bit with no name (task B.7).
    pub fn bits(&mut self, value: u32, names: fn(i32) -> Option<&'static str>) -> &mut Self {
        self.token("[");
        let mut first = true;
        for bit in (0..32).map(|shift| 1_u32 << shift).filter(|bit| value & bit != 0) {
            let name = i32::try_from(bit)
                .ok()
                .and_then(names)
                .unwrap_or_else(|| panic!("the bit {bit:#x} of a journal bit set has no name (task B.7)"));
            if !first {
                self.token("|");
            }
            first = false;
            self.token(name);
        }
        self.token("]")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A file in memory that a test can read.
    #[derive(Clone, Default)]
    struct Memory(Arc<Mutex<Vec<u8>>>);

    impl Write for Memory {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(bytes);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl Memory {
        fn text(&self) -> String {
            String::from_utf8(self.0.lock().unwrap().clone()).unwrap()
        }
    }

    /// Return an open journaller with a fixed clock and its memory file.
    fn open() -> (Journaller, Memory) {
        let journaller = Journaller::new(Box::new(FixedClock(1.0)));
        let memory = Memory::default();
        journaller.open("a.jou", JournalFile::new(Box::new(memory.clone()), true));
        (journaller, memory)
    }

    #[test]
    fn the_doubles_agree_with_the_measured_lines() {
        assert_eq!(double_text(1000.0 - 1e-13), "999.99999999999989");
        assert_eq!(double_text(-0.0), "-0");
        assert_eq!(double_text(0.2), "0.20000000000000001");
        assert_eq!(double_text(1e-8), "1e-08");
        assert_eq!(double_text(2.5), "2.5");
        assert_eq!(xmit_double_text(1e-8 / (1e-8 / 1000.0)), "999.9999999999999");
        assert_eq!(xmit_double_text(3.759_674_775_249_769), "3.759674775249769");
        assert_eq!(xmit_double_text(0.0), "0");
        assert_eq!(xmit_signed_double_text(-0.71), "-0.71");
        assert_eq!(xmit_signed_double_text(0.5), "+0.5");
        assert_eq!(xmit_signed_double_text(0.0), "+0");
        assert_eq!(xmit_signed_double_text(-0.0), "-0");
    }

    #[test]
    fn a_call_writes_two_lines_with_the_depth_indent() {
        let (journaller, memory) = open();
        let system = 0x5555_5570_66a0;
        let mut api = journaller.call("DCM_add_g", system);
        api.line(|l| {
            l.pointer(0xdc0_0010);
        });
        {
            let mut frustum = journaller.call("DCM_g_identify", 0);
            frustum.line(|l| {
                l.pointer(0xdc0_0010);
            });
            frustum.comment("No function registered - using default.");
            frustum.line(|l| {
                l.pointer(0xdc0_0010).returning().token("DCM_POINT");
            });
        }
        api.line(|l| {
            l.pointer(0xdc0_0010).returning().pointer(0x5555_5572_9fe0);
        });
        drop(api);
        let mut delete = journaller.call("DCM_delete_dimension_system", system);
        delete.line(|_| {});
        assert_eq!(
            memory.text(),
            "0 %0x5555557066a0 -> DCM_add_g ( %0xdc00010 )\n    \
             1 DCM_g_identify ( %0xdc00010 )\n    \
             # No function registered - using default.\n    \
             1 DCM_g_identify ( %0xdc00010 ) : DCM_POINT (0.000000)\n\
             0 %0x5555557066a0 -> DCM_add_g ( %0xdc00010 ) : %0x555555729fe0 (0.000000)\n\
             2 %0x5555557066a0 -> DCM_delete_dimension_system ( )\n"
        );
    }

    #[test]
    fn a_long_line_breaks_at_the_last_space_with_a_backslash() {
        let (journaller, memory) = open();
        for _ in 0..42 {
            journaller.next_line();
        }
        let mut call = journaller.call("DCM_add_d3", 0x5555_5570_66a0);
        call.line(|l| {
            l.pointer(0xdc0_00b0)
                .pointer(0x5555_5572_9fe0)
                .pointer(0x5555_5572_a730)
                .pointer(0x5555_5572_c310)
                .returning()
                .pointer(0x5555_5572_fed0)
                .token("(0.000008)");
        });
        let text = memory.text();
        assert_eq!(
            text,
            "42 %0x5555557066a0 -> DCM_add_d3 ( %0xdc000b0 %0x555555729fe0 %0x55555572a730 %0x55555572c310 ) : \
             %0x55555572fed0 \\\n(0.000008)\n"
        );
        assert!(text.lines().all(|line| line.len() <= 119));
    }

    #[test]
    fn a_line_with_no_space_breaks_after_index_117() {
        let mut wrapper = LineWrapper::new(false);
        let mut out = Vec::new();
        wrapper.write(&mut out, &[b'x'; 130]).unwrap();
        wrapper.end_line(&mut out).unwrap();
        assert_eq!(out.len(), 118 + 2 + 12);
        assert_eq!(&out[118..120], b"\\\n");
    }

    #[test]
    fn the_values_have_the_texts_of_the_original() {
        let (journaller, memory) = open();
        let mut call = journaller.call("DCM_x", 0);
        call.line(|l| {
            l.pointer(0)
                .boolean(1)
                .boolean(0)
                .boolean(7)
                .enumeration(None, 99)
                .quoted(Some(b"a\"b?c"))
                .quoted(None)
                .uint(3_000_000_000);
        });
        assert_eq!(
            memory.text(),
            "0 DCM_x ( NULL TRUE FALSE 7 ERROR-> 99 \"a\\\"b\\?c\" NULL 3000000000 )\n"
        );
    }

    #[test]
    fn the_output_values_agree_with_the_measured_lines() {
        let (journaller, memory) = open();
        let mut call = journaller.call("DCM_y", 0);
        let names = |bit| match bit {
            16 => Some("DCM_POSITION_UNDERDEFINED"),
            1 => Some("DCM_RADIUS_UNDERDEFINED"),
            _ => None,
        };
        call.line(|l| {
            l.vector(&[3.5, -2.0])
                .transform(&[[1.0, 0.0, 0.2], [-0.0, 1.0, 1.5], [0.0, 0.0, 1.0]])
                .contents("14")
                .contents_double(0.0)
                .bits(0, names)
                .bits(17, names);
        });
        assert_eq!(
            memory.text(),
            "0 DCM_y ( &( 3.5 -2 ) [ [ 1 0 0.20000000000000001 ] [ -0 1 1.5 ] [ 0 0 1 ] ] &14 &0 [ ] \
             [ DCM_RADIUS_UNDERDEFINED | \\\nDCM_POSITION_UNDERDEFINED ] )\n"
        );
    }

    #[test]
    fn a_frustum_call_with_the_frustum_off_writes_nothing_but_takes_a_number() {
        let (journaller, memory) = open();
        journaller.set_frustum(false);
        let mut call = journaller.frustum_call("DCM_g_identify");
        call.line(|_| panic!("the frustum lines are off"));
        drop(call);
        assert_eq!(journaller.last_line(), 0);
        let mut api = journaller.call("DCM_fix", 0x10);
        api.line(|_| {});
        assert_eq!(memory.text(), "1 %0x10 -> DCM_fix ( )\n");
        assert_ne!(journaller.address(), 0);
    }

    #[test]
    fn a_guess_counts_only_before_the_open() {
        let journaller = Journaller::new(Box::new(FixedClock(0.0)));
        assert_eq!(journaller.guessed(), None);
        let (open, _) = open();
        open.guess("DCM_x");
        assert_eq!(
            open.guessed(),
            None,
            "a guess with an open file has no effect on the line numbers of the file"
        );
        journaller.guess("DCM_y");
        journaller.guess("DCM_z");
        assert_eq!(journaller.guessed().as_deref(), Some("DCM_y"));
    }

    #[test]
    fn a_journal_with_no_file_counts_the_lines_and_writes_nothing() {
        let journaller = Journaller::new(Box::new(FixedClock(0.0)));
        let mut call = journaller.call("DCM_x", 1);
        call.line(|_| panic!("no file is open"));
        assert!(!call.writes());
        drop(call);
        assert_eq!(journaller.next_line(), 1);
        assert_eq!(journaller.last_line(), 1);
        assert!(!journaller.is_open());
        journaller.close();
    }

    #[test]
    fn a_call_with_no_file_holds_no_clone_of_the_journaller() {
        let journaller = Journaller::new(Box::new(FixedClock(0.0)));
        let call = journaller.frustum_call("DCM_point_point");
        assert_eq!(Arc::strong_count(&journaller.shared), 1, "the fast path makes no clone");
        assert_eq!(call.number(), 0);
        drop(call);
        let memory = Memory::default();
        journaller.open("a.jou", JournalFile::new(Box::new(memory.clone()), true));
        let mut call = journaller.call("DCM_fix", 0x10);
        assert_eq!(
            Arc::strong_count(&journaller.shared),
            2,
            "a call with a file holds the journaller"
        );
        call.line(|_| {});
        drop(call);
        journaller.close();
        assert!(!journaller.is_open());
        let mut call = journaller.call("DCM_fix", 0x10);
        call.line(|_| panic!("the file is closed"));
        assert_eq!(call.number(), 2);
        assert_eq!(memory.text(), "1 %0x10 -> DCM_fix ( )\n");
    }

    /// Measure the time of the journal work of one callback with no open file: the work of `one_pointer` and of
    /// `unported` in the frustum adapter of `dcm-core`. Run it in release mode with
    /// `cargo test --release -p d3u -- --ignored --nocapture the_cost`.
    #[test]
    #[ignore = "a measurement of the time, not a test of a result"]
    fn the_cost_of_a_callback_with_no_file() {
        const N: i32 = 10_000_000;
        let journaller = Journaller::new(Box::new(FixedClock(0.0)));
        let start = std::time::Instant::now();
        for _ in 0..N {
            let mut call = std::hint::black_box(journaller.frustum_call("DCM_point_point"));
            assert!(!call.writes());
            call.line(|l| {
                l.pointer(1);
            });
            call.line(|l| {
                l.pointer(1).returning();
            });
            drop(call);
            let call = std::hint::black_box(journaller.frustum_call("DCM_v_status"));
            assert!(!call.writes());
            journaller.guess("DCM_v_status");
        }
        let nanoseconds = start.elapsed().as_secs_f64() * 1e9 / f64::from(2 * N);
        assert_eq!(journaller.last_line(), 2 * N - 1);
        println!("the journal work of one callback with no file: {nanoseconds:.2} ns");
    }
}
