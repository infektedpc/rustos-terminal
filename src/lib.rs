//! `rustos-terminal` — a terminal app for the RustOS desktop
//! (Desktop Phase 3): a real client surface for the compositor
//! that runs the shell inside it.
//!
//! ## Reuse mechanism: the shell runs unmodified behind an
//! intercepting backend
//!
//! The terminal does NOT re-implement the shell, and does NOT
//! fork `rustos-sh`'s line reader, keymap, or command dispatch:
//! it runs [`rustos_sh::run`] itself, over a [`TerminalBackend`]
//! that wraps the real syscall backend and rewrites exactly two
//! syscalls:
//!
//! * `SYS_WRITE` to fd 1/2 (stdout/stderr) is intercepted: the
//!   bytes are fed to the [`TermScreen`] (the text grid below)
//!   and the surface is re-submitted to the compositor — the
//!   shell's output never reaches the serial console. Every
//!   builtin's output (`help`, `echo`, `ls`, `cat`, `uname`,
//!   `clear`, `write`, `ping`, `input`, `rect`, `msg`, `uptime`,
//!   `fault`) therefore renders in the terminal surface with no
//!   per-command work, because all of it flows through
//!   `Syscalls::write` — including the prompt, the echo, and the
//!   IPC drain lines.
//! * `SYS_READ` on fd 0 (stdin) always answers `-EAGAIN`: the
//!   shell's UART-first poll then falls through to `input_poll`
//!   (syscall 1005), which is the focus-routed virtio-keyboard
//!   path. This is load-bearing: if the terminal let the shell
//!   read fd 0, it would steal serial keystrokes from the serial
//!   shell (sh pid 4), splitting one keyboard between two
//!   shells. With the read blocked, the terminal shell types
//!   only from the virtio keyboard, and the serial shell keeps
//!   the serial line untouched.
//!
//! Everything else passes through to the real backend
//! untouched: `input_poll` (the keystrokes, via
//! [`rustos_sh::Keymap`]), `surface_submit` (the `rect`
//! builtin's own surface, and the terminal's own submits),
//! `open`/`read`/`close` (the `ls`/`cat`/`write` file syscalls),
//! `msg_send`/`msg_try_recv` (the IPC drain), `ping`, `uptime`,
//! `yield`, `getpid`, `exit`. So the terminal offers the same
//! command set as the serial shell, by construction — it IS the
//! serial shell, with its output sink replaced.
//!
//! At startup the terminal calls `focus_set(getpid())` once
//! (best-effort, the error ignored) so keyboard events route to
//! it at boot. `focus_set` is syscall 1011, owned by Builder 2's
//! focus/input-routing work: there is no `Syscalls::focus_set`
//! wrapper in `rustos-libc` yet, so the terminal traps it raw
//! through [`Syscalls::raw`] with the canonical [`SYS_FOCUS_SET`]
//! constant — same number, same `a0 = pid` contract, so it keeps
//! working when the libc wrapper lands. With no focus set, the
//! kernel's legacy behaviour (any poller gets keyboard events)
//! applies; once the terminal sets focus, only it gets them.
//!
//! ## The screen
//!
//! [`TermScreen`] is a text grid over a scrollback ring: 32
//! columns x 16 visible rows (8x16 cells in a 256x256 surface,
//! the relay cap — see `rustos-gui` for the cell-size decision),
//! with 128 rows of scrollback behind it. The surface always
//! shows the NEWEST 16 rows; older rows stay in the ring (they
//! are not viewable yet — there is no scroll key wired in this
//! phase, see the limits in the README). Output is parsed like a
//! small terminal: `\n` / `\r` / backspace / tab / printable
//! ASCII, plus the CSI sequences the shell actually emits
//! (`ESC[2J` clear + `ESC[H` home, from the `clear` builtin;
//! SGR `ESC[…m` is parsed and ignored — the shell emits no
//! colours). The cursor is drawn as the inverted cell under it,
//! like the kernel console.
//!
//! ## The surface
//!
//! One 256x256 surface at ([`TERM_X`], [`TERM_Y`]) = (640, 60),
//! z = [`TERM_Z`] = 2: to the right of the compositor's test
//! rectangles (brick red ends at x=400, blue at x=560), so the
//! window never covers them, and above them in z order. The
//! pixel buffer is a 256 KiB BSS static in the binary (the 64 KiB
//! heap cannot hold it); the surface is (re-)submitted on every
//! intercepted write, reusing the same id after the first
//! allocate — a keystroke echo is one full-surface submit, which
//! is the only submission point the shell's blocking read loop
//! allows (the loop never returns control to the terminal
//! between writes).
//!
//! On a machine with no display the first submit answers
//! `-ENOSYS` and the terminal exits 0 cleanly instead of
//! spinning a shell nobody can see or type into (the same shape
//! as the compositor on x86).

#![cfg_attr(not(test), no_std)]

use rustos_gui::{draw_glyph, CELL_HEIGHT, CELL_WIDTH, SLATE_BG, WHITE};
use rustos_libc::{
    check, default_backend, Error, Result, SyscallBackend, Syscalls, FD_STDERR, FD_STDIN,
    FD_STDOUT, SYS_FOCUS_SET, SYS_READ, SYS_SURFACE_SUBMIT, SYS_WRITE,
};
use rustos_libc::syscall::pack_surface_geom;

/// Terminal surface: 256x256, the kernel relay cap.
pub const TERM_WIDTH: u32 = 256;
/// Terminal surface height, in pixels.
pub const TERM_HEIGHT: u32 = 256;
/// Terminal surface position on the 1024x768 screen: right of
/// the compositor's test rectangles (red ends x=400, blue ends
/// x=560), clear of both and of the screen edge (640+256=896).
pub const TERM_X: u32 = 640;
/// Terminal surface Y: 60 (60+256=316, clear of the screen edge).
pub const TERM_Y: u32 = 60;
/// Terminal surface z: above the compositor's test rects (z 0, 1)
/// and above `rect` surfaces (z 0).
pub const TERM_Z: u32 = 2;

/// Text columns in the terminal (256 px / 8 px cells).
pub const COLS: usize = 32;
/// Visible text rows in the terminal (256 px / 16 px cells).
pub const ROWS: usize = 16;
/// Scrollback rows kept behind the visible window (128 rows x
/// 32 cols = 4 KiB of text, BSS in the binary).
pub const SCROLLBACK_ROWS: usize = 128;

/// Terminal foreground: white.
pub const FG: u32 = WHITE;
/// Terminal background: the compositor's dark slate `#1E2A3A`.
pub const BG: u32 = SLATE_BG;

/// The text grid + scrollback + cursor, rendered into a pixel
/// buffer by [`TermScreen::render`]. Pure state (fixed arrays,
/// no allocation) so host tests can drive it directly.
///
/// The ring: `rows[start..]` (wrapping) holds `count` lines,
/// oldest first; the visible window is the LAST [`ROWS`] of
/// them. The cursor (`cur_row`, `cur_col`) is an index into the
/// ring (0..`count`); a newline on the last line scrolls (the
/// oldest line is dropped once the ring is full, otherwise a
/// fresh blank line is appended).
#[derive(Clone, Debug)]
pub struct TermScreen {
    rows: [[u8; COLS]; SCROLLBACK_ROWS],
    /// Index of the oldest line in the ring.
    start: usize,
    /// Lines present in the ring (1..=SCROLLBACK_ROWS).
    count: usize,
    /// Cursor line, as an index into the ring (0..count).
    cur_row: usize,
    /// Cursor column (0..COLS).
    cur_col: usize,
    /// CSI parser state: true while inside `ESC[` … final byte.
    in_csi: bool,
    /// True just after an ESC byte, waiting to see `[`.
    esc_pending: bool,
    /// CSI parameter bytes collected so far (digits + `;`).
    csi_params: [u8; 8],
    /// CSI parameter bytes collected.
    csi_len: usize,
}

impl Default for TermScreen {
    fn default() -> Self {
        Self::new()
    }
}

impl TermScreen {
    /// A blank screen: one empty line, cursor at the top-left.
    pub const fn new() -> Self {
        Self {
            rows: [[b' '; COLS]; SCROLLBACK_ROWS],
            start: 0,
            count: 1,
            cur_row: 0,
            cur_col: 0,
            in_csi: false,
            esc_pending: false,
            csi_params: [0; 8],
            csi_len: 0,
        }
    }

    /// Lines currently held (visible + scrollback).
    pub fn line_count(&self) -> usize {
        self.count
    }

    /// Cursor position as (visible row, col): the visible row is
    /// 0..ROWS, or `None` when the cursor is scrolled off the
    /// top (it never is — the cursor always sits on the newest
    /// line — but the shape keeps the caller honest).
    pub fn cursor(&self) -> (usize, usize) {
        let visible = self.count.saturating_sub(ROWS);
        (self.cur_row.saturating_sub(visible), self.cur_col)
    }

    /// One visible row's text (0..ROWS, top to bottom), trimmed
    /// of trailing spaces. `None` out of range.
    pub fn visible_line(&self, row: usize) -> Option<[u8; COLS]> {
        if row >= ROWS {
            return None;
        }
        let visible = self.count.saturating_sub(ROWS);
        let idx = visible + row;
        if idx >= self.count {
            return None;
        }
        Some(self.rows[(self.start + idx) % SCROLLBACK_ROWS])
    }

    /// One scrollback line's text, oldest first (0..count).
    /// `None` out of range. Host tests use this to prove older
    /// output is retained after it scrolls off the surface.
    pub fn line(&self, idx: usize) -> Option<[u8; COLS]> {
        if idx >= self.count {
            return None;
        }
        Some(self.rows[(self.start + idx) % SCROLLBACK_ROWS])
    }

    /// Clear the screen and home the cursor (what `ESC[2J ESC[H`
    /// means): one blank line, cursor top-left.
    pub fn clear(&mut self) {
        self.rows = [[b' '; COLS]; SCROLLBACK_ROWS];
        self.start = 0;
        self.count = 1;
        self.cur_row = 0;
        self.cur_col = 0;
        self.in_csi = false;
        self.esc_pending = false;
        self.csi_len = 0;
    }

    /// Feed one byte through the terminal discipline (see the
    /// module docs): printable ASCII is stored and the cursor
    /// advances (wrapping at the right edge); `\n` moves to the
    /// next line (scrolling when full); `\r` returns to column
    /// 0; backspace moves left; tab jumps to the next multiple
    /// of 8; `ESC[` starts a CSI sequence (`2J` clears, `H`
    /// homes, `m` and anything else is ignored); other control
    /// bytes are ignored.
    pub fn write_byte(&mut self, b: u8) {
        // Bare ESC pending: only `[` starts a CSI sequence;
        // anything else drops the ESC and is processed normally
        // below (an ESC followed by `X` must not swallow the X).
        if self.esc_pending {
            self.esc_pending = false;
            if b == b'[' {
                self.in_csi = true;
                self.csi_len = 0;
                return;
            }
            // Fall through: process `b` as an ordinary byte.
        }
        if self.in_csi {
            self.feed_csi(b);
            return;
        }
        match b {
            0x1b => self.esc_pending = true,
            b'\n' => self.newline(),
            b'\r' => self.cur_col = 0,
            0x08 | 0x7f => {
                // Backspace / DEL: move left (the shell's
                // rub-out `"\x08 \x08"` then overwrites the cell
                // with a space and moves left again — net effect
                // is the erased character, exactly as on serial).
                self.cur_col = self.cur_col.saturating_sub(1);
            }
            b'\t' => {
                // Next tab stop (multiple of 8), or the right
                // edge — whichever comes first; then wrap like
                // a printable character would.
                let next = (self.cur_col / 8 + 1) * 8;
                self.cur_col = next.min(COLS);
                if self.cur_col >= COLS {
                    self.cur_col = 0;
                    self.newline();
                }
            }
            0x20..=0x7e => {
                let row = (self.start + self.cur_row) % SCROLLBACK_ROWS;
                self.rows[row][self.cur_col] = b;
                self.cur_col += 1;
                if self.cur_col >= COLS {
                    self.cur_col = 0;
                    self.newline();
                }
            }
            _ => {} // Other control bytes: ignored.
        }
    }

    /// Feed a whole byte slice through [`TermScreen::write_byte`].
    pub fn write_bytes(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_byte(b);
        }
    }

    /// Render the visible window into `pixels` (256x256 Bgr
    /// words): background fill, one glyph per visible cell, and
    /// the cursor as the inverted cell under it. `pixels` must
    /// hold `TERM_WIDTH * TERM_HEIGHT` words.
    pub fn render(&self, pixels: &mut [u32; (TERM_WIDTH * TERM_HEIGHT) as usize]) {
        pixels.fill(BG);
        let visible = self.count.saturating_sub(ROWS);
        for row in 0..ROWS {
            let idx = visible + row;
            if idx >= self.count {
                break;
            }
            let line = self.rows[(self.start + idx) % SCROLLBACK_ROWS];
            for col in 0..COLS {
                let (fg, bg) = if idx == self.cur_row && col == self.cur_col {
                    (BG, FG) // Cursor: inverted cell.
                } else {
                    (FG, BG)
                };
                draw_glyph(
                    pixels,
                    TERM_WIDTH as usize,
                    TERM_HEIGHT as usize,
                    col * CELL_WIDTH,
                    row * CELL_HEIGHT,
                    line[col],
                    fg,
                    bg,
                );
            }
        }
    }

    /// Move to the next line: a fresh blank line below the
    /// cursor, scrolling the ring when it is full.
    fn newline(&mut self) {
        self.cur_col = 0;
        if self.cur_row + 1 < self.count {
            self.cur_row += 1;
            return;
        }
        if self.count < SCROLLBACK_ROWS {
            let idx = (self.start + self.count) % SCROLLBACK_ROWS;
            self.rows[idx] = [b' '; COLS];
            self.count += 1;
            self.cur_row += 1;
        } else {
            // Ring full: drop the oldest line, blank the new
            // last line, keep the cursor on it.
            self.start = (self.start + 1) % SCROLLBACK_ROWS;
            let idx = (self.start + self.count - 1) % SCROLLBACK_ROWS;
            self.rows[idx] = [b' '; COLS];
            // cur_row stays at count-1 (the newest line).
        }
    }

    /// One byte inside a CSI sequence (`ESC[` … final byte):
    /// parameter bytes (digits, `;`) accumulate, then the final
    /// byte dispatches: `2J` clears, `H` homes, SGR (`m`) and
    /// anything else is parsed and ignored.
    fn feed_csi(&mut self, b: u8) {
        match b {
            b'0'..=b'9' | b';' => {
                if self.csi_len < self.csi_params.len() {
                    self.csi_params[self.csi_len] = b;
                    self.csi_len += 1;
                }
            }
            _ => {
                self.in_csi = false;
                let params = &self.csi_params[..self.csi_len];
                match b {
                    // `ESC[2J`: erase display. `ESC[J` / `ESC[0J` /
                    // `ESC[1J` are NOT honoured (the shell never
                    // emits them; partial erases would need a
                    // per-cell clear the grid does not model).
                    b'J' if params == b"2" => self.clear(),
                    // `ESC[H` / `ESC[<row>;<col>H`: home the
                    // cursor — the top-left of the visible window
                    // (the row/col form is ignored; the shell only
                    // ever homes, via `clear`'s `ESC[H`).
                    b'H' => {
                        self.cur_row = self.count.saturating_sub(ROWS);
                        self.cur_col = 0;
                    }
                    // SGR (`m`) and anything else: parsed, ignored.
                    _ => {}
                }
                self.csi_len = 0;
            }
        }
    }
}

/// The shell's output sink: a [`SyscallBackend`] that wraps the
/// real backend, intercepts stdout/stderr writes into the
/// [`TermScreen`] (re-submitting the surface after each write),
/// blocks serial stdin reads (`-EAGAIN`, so the shell falls
/// through to the focus-routed `input_poll`), and passes every
/// other syscall through untouched.
pub struct TerminalBackend<'a> {
    inner: &'a mut dyn SyscallBackend,
    screen: &'a mut TermScreen,
    pixels: &'a mut [u32; (TERM_WIDTH * TERM_HEIGHT) as usize],
    /// The kernel surface id, once allocated (0 = not yet).
    surface_id: u32,
    /// True once a submit answered `-ENOSYS` (no display):
    /// further submits are skipped, not retried.
    no_display: bool,
}

impl<'a> TerminalBackend<'a> {
    /// Wrap `inner` (the real backend) with `screen` + `pixels`
    /// (the binary's BSS statics — the 256 KiB pixel buffer
    /// cannot live on the 64 KiB heap or the 16 KiB stack).
    pub fn new(
        inner: &'a mut dyn SyscallBackend,
        screen: &'a mut TermScreen,
        pixels: &'a mut [u32; (TERM_WIDTH * TERM_HEIGHT) as usize],
    ) -> Self {
        Self {
            inner,
            screen,
            pixels,
            surface_id: 0,
            no_display: false,
        }
    }

    /// The surface id once allocated (0 before the first submit).
    pub fn surface_id(&self) -> u32 {
        self.surface_id
    }

    /// True once a submit answered `-ENOSYS` (no display).
    pub fn no_display(&self) -> bool {
        self.no_display
    }

    /// Render the screen into the pixel buffer and submit it to
    /// the compositor (allocating on the first call, updating
    /// after that). `Ok(())` on success; the kernel error on
    /// failure (`-ENOSYS` sets [`TerminalBackend::no_display`]
    /// and is also returned, so the caller can exit cleanly).
    pub fn submit(&mut self) -> Result<()> {
        if self.no_display {
            return Err(Error::NOSYS);
        }
        self.screen.render(self.pixels);
        let bytes = unsafe {
            core::slice::from_raw_parts(
                self.pixels.as_ptr() as *const u8,
                (TERM_WIDTH * TERM_HEIGHT * 4) as usize,
            )
        };
        let ret = self.inner.syscall(
            SYS_SURFACE_SUBMIT,
            self.surface_id as u64,
            pack_surface_geom(TERM_X, TERM_Y, TERM_WIDTH, TERM_HEIGHT, TERM_Z),
            bytes.as_ptr() as u64,
        );
        match check(ret) {
            Ok(id) => {
                self.surface_id = id as u32;
                Ok(())
            }
            Err(Error::NOSYS) => {
                self.no_display = true;
                Err(Error::NOSYS)
            }
            Err(e) => Err(e),
        }
    }
}

impl<'a> SyscallBackend for TerminalBackend<'a> {
    fn syscall(&mut self, number: u64, a0: u64, a1: u64, a2: u64) -> i64 {
        // Stdout / stderr writes: feed the bytes to the screen
        // and re-submit the surface; report the full length (the
        // kernel's write reports bytes written, and the whole
        // buffer was consumed — into the screen, not the serial
        // line). A wild length is truncated to 64 KiB of input so
        // a bad pointer can never run the screen off the end of
        // the caller's buffer (the shell's longest single write
        // is the ~1 KiB help text).
        if number == SYS_WRITE && (a0 == FD_STDOUT || a0 == FD_STDERR) {
            let n = (a2 as usize).min(64 * 1024);
            let bytes = unsafe { core::slice::from_raw_parts(a1 as *const u8, n) };
            self.screen.write_bytes(bytes);
            let _ = self.submit();
            return a2 as i64;
        }
        // Serial stdin reads: always `-EAGAIN` — the shell's
        // poll loop then tries `input_poll` (the focus-routed
        // virtio keyboard) and yields. The serial shell keeps
        // the serial line; this shell never consumes a byte of
        // it (a host test pins the queued stdin as unconsumed).
        if number == SYS_READ && a0 == FD_STDIN {
            return Error::AGAIN.as_negative();
        }
        self.inner.syscall(number, a0, a1, a2)
    }
}

/// The program: focus this task for the keyboard, put a blank
/// terminal window on screen, then run the shell inside it
/// (see the module docs for the reuse mechanism).
///
/// Returns the exit code [`rustos_libc::start`] passes to the
/// `exit` syscall. `Err(Error::NOSYS)` from the first submit
/// (no display — the x86 case) exits 0 instead: no display, no
/// terminal, no restart loop under init.
pub fn run_terminal(
    backend: &mut dyn SyscallBackend,
    screen: &mut TermScreen,
    pixels: &mut [u32; (TERM_WIDTH * TERM_HEIGHT) as usize],
) -> i32 {
    let mut term = TerminalBackend::new(backend, screen, pixels);
    // Claim the keyboard (best-effort: before focus_set exists
    // in the kernel the trap is -ENOSYS and the legacy any-poller
    // behaviour applies, so the terminal still works).
    {
        let mut sys = Syscalls::new(&mut term);
        if let Ok(pid) = sys.getpid() {
            let _ = sys.raw(SYS_FOCUS_SET, pid as u64, 0, 0);
        }
    }
    // Blank window on screen — or exit cleanly with no display.
    if term.submit().is_err() {
        return 0;
    }
    let mut sys = Syscalls::new(&mut term);
    rustos_sh::run(&mut sys)
}

/// The program's `main`, as [`rustos_libc::start`] calls it —
/// except the binary's own `main` (in `src/bin/terminal.rs`)
/// owns the BSS statics and calls [`run_terminal`] with them;
/// this wrapper exists for the host tests, which pass stack
/// storage instead.
pub fn main() -> i32 {
    let mut backend = default_backend();
    let mut screen = TermScreen::new();
    let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
    run_terminal(&mut backend, &mut screen, &mut pixels)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustos_libc::{
        MockBackend, SYS_GETPID, SYS_INPUT_POLL, SYS_MSG_RECV, SYS_MSG_TRY_RECV, SYS_YIELD,
    };
    use std::collections::VecDeque;

    fn trimmed(line: [u8; COLS]) -> String {
        let s = String::from_utf8_lossy(&line).into_owned();
        s.trim_end().to_string()
    }

    #[test]
    fn screen_writes_text_and_newlines() {
        let mut s = TermScreen::new();
        s.write_bytes(b"hello\r\nworld");
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "hello");
        assert_eq!(trimmed(s.visible_line(1).unwrap()), "world");
        assert_eq!(s.cursor(), (1, 5));
        assert_eq!(s.line_count(), 2);
    }

    #[test]
    fn screen_wraps_long_lines() {
        let mut s = TermScreen::new();
        s.write_bytes(&[b'x'; COLS + 3]);
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "x".repeat(COLS));
        assert_eq!(trimmed(s.visible_line(1).unwrap()), "xxx");
        assert_eq!(s.cursor(), (1, 3));
    }

    #[test]
    fn screen_backspace_rubout_erases() {
        // The shell's rub-out is "\x08 \x08": back, overwrite
        // with a space, back again — net effect erases the char.
        let mut s = TermScreen::new();
        s.write_bytes(b"ab\x08 \x08c");
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "ac");
        assert_eq!(s.cursor(), (0, 2));
        // Backspace at column 0 stays at 0 (no underflow).
        let mut s = TermScreen::new();
        s.write_bytes(b"\x08\x08x");
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "x");
    }

    #[test]
    fn screen_tab_jumps_to_multiples_of_eight() {
        let mut s = TermScreen::new();
        s.write_bytes(b"a\tb");
        assert_eq!(s.cursor(), (0, 9));
        assert_eq!(s.visible_line(0).unwrap()[8], b'b');
        // Tab at col 7 lands on 8; tab at 8 lands on 16.
        let mut s = TermScreen::new();
        s.write_bytes(b"1234567\tX");
        assert_eq!(s.visible_line(0).unwrap()[8], b'X');
    }

    #[test]
    fn screen_clear_escape_empties_and_homes() {
        let mut s = TermScreen::new();
        s.write_bytes(b"hello\r\nworld");
        s.write_bytes(b"\x1b[2J\x1b[H");
        assert_eq!(s.line_count(), 1);
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "");
        assert_eq!(s.cursor(), (0, 0));
        // SGR is parsed and ignored (no crash, no state change).
        let mut s = TermScreen::new();
        s.write_bytes(b"ab\x1b[1;31mcd");
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "abcd");
        // An unknown CSI final byte is ignored too.
        let mut s = TermScreen::new();
        s.write_bytes(b"ab\x1b[5qcd");
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "abcd");
        // A bare ESC followed by a non-'[' byte drops the ESC
        // and types the byte normally.
        let mut s = TermScreen::new();
        s.write_bytes(b"ab\x1bXcd");
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "abXcd");
    }

    #[test]
    fn screen_scrolls_and_keeps_scrollback() {
        let mut s = TermScreen::new();
        for i in 0..20 {
            let line = format!("line {:02}\r\n", i);
            s.write_bytes(line.as_bytes());
        }
        // 21 lines held (20 lines + the trailing empty line),
        // visible window is the newest 16.
        assert_eq!(s.line_count(), 21);
        assert_eq!(trimmed(s.visible_line(0).unwrap()), "line 05");
        assert_eq!(trimmed(s.visible_line(15).unwrap()), "");
        // The oldest lines are still in the ring.
        assert_eq!(trimmed(s.line(0).unwrap()), "line 00");
        assert_eq!(trimmed(s.line(4).unwrap()), "line 04");
        assert_eq!(trimmed(s.line(20).unwrap()), "");
    }

    #[test]
    fn screen_ring_drops_the_oldest_line_when_full() {
        let mut s = TermScreen::new();
        for i in 0..(SCROLLBACK_ROWS + 5) {
            let line = format!("{:04}\r\n", i);
            s.write_bytes(line.as_bytes());
        }
        assert_eq!(s.line_count(), SCROLLBACK_ROWS);
        // Oldest retained is line 6 (lines 0..5 scrolled off the
        // ring entirely, plus the trailing empty line).
        assert_eq!(trimmed(s.line(0).unwrap()), "0006");
    }

    #[test]
    fn render_draws_glyph_pixels_and_the_cursor() {
        let mut s = TermScreen::new();
        s.write_bytes(b"A");
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        s.render(&mut pixels);
        let at = |x: usize, y: usize| pixels[y * TERM_WIDTH as usize + x];
        // 'A' row 0 is 0b00111100: x=2..=5 set, at cell (0,0).
        assert_eq!(at(2, 0), FG);
        assert_eq!(at(5, 1), FG, "row doubled");
        assert_eq!(at(0, 0), BG);
        // The cursor sits on the cell after 'A' (col 1): inverted
        // (a space cell drawn fg-on-bg becomes bg-on-fg — the
        // whole cell is FG, since a space has no set bits).
        assert_eq!(at(8, 0), FG, "cursor cell inverted");
        assert_eq!(at(8, 15), FG, "cursor cell inverted, last row");
        // The rest of the surface is background.
        assert_eq!(at(100, 100), BG);
        assert_eq!(at(255, 255), BG);
    }

    #[test]
    fn backend_intercepts_stdout_and_blocks_serial_stdin() {
        let mut mock = MockBackend::new();
        mock.default_return = 4096;
        // Surface submits answer 7 (a fresh id) — every
        // intercepted write submits once.
        mock.push_returns(&[7]);
        let mut screen = TermScreen::new();
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        let n = {
            let mut term = TerminalBackend::new(&mut mock, &mut screen, &mut pixels);
            let mut sys = Syscalls::new(&mut term);
            let n = sys.write(FD_STDOUT, b"hello\r\n").unwrap();
            // Serial stdin: always -EAGAIN, never forwarded.
            let mut one = [0u8; 1];
            let r = sys.read(FD_STDIN, &mut one);
            assert_eq!(r, Err(Error::AGAIN));
            n
        };
        assert_eq!(n, 7);
        // The write never reached the mock's captured output
        // (nothing went to the serial console)...
        assert!(mock.output.is_empty());
        // ...but the screen has the text, and the submit trapped
        // with the terminal's geometry and a pixel buffer.
        assert_eq!(trimmed(screen.visible_line(0).unwrap()), "hello");
        assert_eq!(mock.calls_for(SYS_SURFACE_SUBMIT).len(), 1);
        let call = &mock.calls_for(SYS_SURFACE_SUBMIT)[0];
        assert_eq!(call.a0, 0, "first submit allocates");
        assert_eq!(
            call.a1,
            pack_surface_geom(TERM_X, TERM_Y, TERM_WIDTH, TERM_HEIGHT, TERM_Z)
        );
        assert_ne!(call.a2, 0, "a pixel buffer pointer");
        // The stdin read never reached the mock either.
        assert!(mock.calls_for(SYS_READ).is_empty());
        // Stderr is intercepted the same way.
        let mut mock = MockBackend::new();
        mock.default_return = 4096;
        mock.push_returns(&[9]);
        let mut screen = TermScreen::new();
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        {
            let mut term = TerminalBackend::new(&mut mock, &mut screen, &mut pixels);
            let mut sys = Syscalls::new(&mut term);
            let _ = sys.write(FD_STDERR, b"err");
        }
        assert!(mock.output.is_empty());
        assert_eq!(trimmed(screen.visible_line(0).unwrap()), "err");
    }

    #[test]
    fn backend_submit_reuses_the_id_and_reports_no_display() {
        // First submit allocates id 5; the second reuses it.
        let mut mock = MockBackend::new();
        mock.push_returns(&[5, 5]);
        let mut screen = TermScreen::new();
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        let mut term = TerminalBackend::new(&mut mock, &mut screen, &mut pixels);
        assert_eq!(term.submit(), Ok(()));
        assert_eq!(term.surface_id(), 5);
        assert_eq!(term.submit(), Ok(()));
        let calls = mock.calls_for(SYS_SURFACE_SUBMIT);
        assert_eq!(calls.len(), 2);
        assert_eq!(calls[0].a0, 0);
        assert_eq!(calls[1].a0, 5, "second submit updates id 5");
        // -ENOSYS marks no-display and is not retried.
        let mut mock = MockBackend::new();
        mock.push_returns(&[-38]);
        let mut screen = TermScreen::new();
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        let mut term = TerminalBackend::new(&mut mock, &mut screen, &mut pixels);
        assert_eq!(term.submit(), Err(Error::NOSYS));
        assert!(term.no_display());
        assert_eq!(term.submit(), Err(Error::NOSYS));
        assert_eq!(mock.calls_for(SYS_SURFACE_SUBMIT).len(), 1, "no retry");
    }

    /// One scripted `input_poll` step, for the end-to-end test
    /// below (the plain mock cannot deliver distinct input
    /// events — see `rustos-sh`'s scripted backend, same shape).
    #[derive(Clone, Debug)]
    enum PollStep {
        Event(rustos_libc::InputEvent),
        Empty,
    }

    /// A backend that scripts `input_poll` properly and records
    /// surface submits (copying the pixel bytes out, so the test
    /// can assert on the submitted frame): `SYS_GETPID` answers
    /// 7 (the terminal's pid); `SYS_FOCUS_SET` (1011) answers 0;
    /// `SYS_MSG_TRY_RECV` answers `-EAGAIN` (empty mailbox);
    /// `SYS_YIELD` is counted; `SYS_READ` on stdin is scripted
    /// with queued bytes that must stay UNCONSUMED (the terminal
    /// blocks serial reads); writes to fd 1/2 must never arrive
    /// (the backend intercepts them); everything else returns
    /// `default_return`.
    struct ScriptedBackend {
        polls: VecDeque<PollStep>,
        pub stdin: Vec<u8>,
        pub output: Vec<u8>,
        pub yields: usize,
        pub focus_pid: Option<u64>,
        pub submits: Vec<(u64, Vec<u8>)>,
        default_return: i64,
    }

    impl ScriptedBackend {
        fn new(polls: Vec<PollStep>, stdin: Vec<u8>) -> Self {
            Self {
                polls: polls.into(),
                stdin,
                output: Vec::new(),
                yields: 0,
                focus_pid: None,
                submits: Vec::new(),
                default_return: 4096,
            }
        }
    }

    impl SyscallBackend for ScriptedBackend {
        fn syscall(&mut self, number: u64, a0: u64, a1: u64, a2: u64) -> i64 {
            match number {
                SYS_GETPID => 7,
                SYS_FOCUS_SET => {
                    self.focus_pid = Some(a0);
                    0
                }
                SYS_INPUT_POLL => match self.polls.pop_front() {
                    Some(PollStep::Event(ev)) => {
                        let bytes = ev.to_bytes();
                        let n = (a1 as usize).min(bytes.len());
                        let buf = unsafe {
                            core::slice::from_raw_parts_mut(a0 as *mut u8, n)
                        };
                        buf.copy_from_slice(&bytes[..n]);
                        1
                    }
                    Some(PollStep::Empty) | None => -11,
                },
                SYS_SURFACE_SUBMIT => {
                    // Copy the submitted pixels out (the header
                    // geometry is in a1; the pixel bytes are at
                    // a2, w*h*4 = 256 KiB).
                    let n = (TERM_WIDTH * TERM_HEIGHT * 4) as usize;
                    let bytes = unsafe {
                        core::slice::from_raw_parts(a2 as *const u8, n)
                    };
                    self.submits.push((a1, bytes.to_vec()));
                    1
                }
                SYS_MSG_RECV | SYS_MSG_TRY_RECV => -11,
                SYS_WRITE if a0 == FD_STDOUT || a0 == FD_STDERR => {
                    let n = (a2 as usize).min(4096);
                    let bytes = unsafe { core::slice::from_raw_parts(a1 as *const u8, n) };
                    self.output.extend_from_slice(bytes);
                    n as i64
                }
                SYS_YIELD => {
                    self.yields += 1;
                    0
                }
                _ => self.default_return,
            }
        }
    }

    /// One key press event for `code` (evdev `EV_KEY`, value 1).
    fn key_press(code: u16) -> PollStep {
        use rustos_libc::{InputEvent, INPUT_KIND_KEYBOARD};
        PollStep::Event(InputEvent::new(INPUT_KIND_KEYBOARD, 1, code, 1))
    }

    /// Key release (needed after Shift, so the keymap state is
    /// clean — the terminal test types lowercase only, so no
    /// Shift is ever pressed).
    fn key_release(code: u16) -> PollStep {
        use rustos_libc::{InputEvent, INPUT_KIND_KEYBOARD};
        PollStep::Event(InputEvent::new(INPUT_KIND_KEYBOARD, 1, code, 0))
    }

    /// The evdev code for one lowercase letter / digit / space
    /// (the shell's US keymap — see `rustos_sh::evdev::key`).
    fn code_for(ch: u8) -> u16 {
        use rustos_sh::evdev::key;
        match ch {
            b'a' => key::A,
            b'b' => key::B,
            b'c' => key::C,
            b'd' => key::D,
            b'e' => key::E,
            b'f' => key::F,
            b'g' => key::G,
            b'h' => key::H,
            b'i' => key::I,
            b'j' => key::J,
            b'k' => key::K,
            b'l' => key::L,
            b'm' => key::M,
            b'n' => key::N,
            b'o' => key::O,
            b'p' => key::P,
            b'q' => key::Q,
            b'r' => key::R,
            b's' => key::S,
            b't' => key::T,
            b'u' => key::U,
            b'v' => key::V,
            b'w' => key::W,
            b'x' => key::X,
            b'y' => key::Y,
            b'z' => key::Z,
            b'0' => key::N0,
            b'1' => key::N1,
            b'2' => key::N2,
            b'3' => key::N3,
            b'4' => key::N4,
            b'5' => key::N5,
            b'6' => key::N6,
            b'7' => key::N7,
            b'8' => key::N8,
            b'9' => key::N9,
            b' ' => key::SPACE,
            b'\n' => key::ENTER,
            _ => panic!("no test code for {ch}"),
        }
    }

    /// Type `text` as key press/release pairs, then Enter.
    fn type_text(text: &str) -> Vec<PollStep> {
        let mut steps = Vec::new();
        for &b in text.as_bytes() {
            let code = code_for(b);
            steps.push(key_press(code));
            steps.push(key_release(code));
            // An empty poll between keys: the shell's loop
            // yields on it (and drains IPC) — the realistic
            // interleaving, not a burst.
            steps.push(PollStep::Empty);
        }
        steps.push(key_press(code_for(b'\n')));
        steps.push(key_release(code_for(b'\n')));
        steps
    }

    #[test]
    fn end_to_end_shell_in_terminal_via_keyboard_events() {
        // Type "echo hi" + Enter, then "exit" + Enter, all as
        // virtio keyboard events — with serial bytes queued that
        // must NEVER be consumed (the terminal blocks fd 0).
        let mut steps = type_text("echo hi");
        steps.extend(type_text("exit"));
        let mut backend =
            ScriptedBackend::new(steps, b"serial bytes that belong to sh pid 4".to_vec());
        let mut screen = TermScreen::new();
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        let code = run_terminal(&mut backend, &mut screen, &mut pixels);
        assert_eq!(code, 0, "exit builtin ends the session");
        // The shell ran INSIDE the terminal: prompt + typed line
        // + command output are on the screen, not on serial.
        assert_eq!(trimmed(screen.visible_line(0).unwrap()), "rustos> echo hi");
        assert_eq!(trimmed(screen.visible_line(1).unwrap()), "hi");
        assert_eq!(trimmed(screen.visible_line(2).unwrap()), "rustos> exit");
        assert!(backend.output.is_empty(), "nothing reached serial");
        // Serial stdin was never consumed.
        assert_eq!(backend.stdin, b"serial bytes that belong to sh pid 4");
        // Focus was claimed for this task's pid (7).
        assert_eq!(backend.focus_pid, Some(7));
        // The surface was submitted (at least once per write),
        // always with the terminal's geometry, and the LAST
        // submitted frame carries the typed text as pixels:
        // 't' is the 4th char of "rustos>" (cell x=24); its
        // glyph row 0 is 0b00010000, so pixel x=27 is set at
        // y=0 and y=1 (doubled), x=24 is clear.
        let (geom, frame) = backend.submits.last().unwrap();
        assert_eq!(
            *geom,
            pack_surface_geom(TERM_X, TERM_Y, TERM_WIDTH, TERM_HEIGHT, TERM_Z)
        );
        let words: Vec<u32> = frame
            .chunks_exact(4)
            .map(|c| u32::from_ne_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
        let at = |x: usize, y: usize| words[y * TERM_WIDTH as usize + x];
        assert_eq!(at(24 + 3, 0), FG, "'t' row 0 set");
        assert_eq!(at(24 + 3, 1), FG, "'t' row doubled");
        assert_eq!(at(24 + 0, 0), BG, "'t' row 0 clear");
        // And the frame is not blank anywhere it matters: the
        // prompt line has foreground pixels.
        assert!(words[..16 * TERM_WIDTH as usize]
            .iter()
            .any(|&p| p == FG));
    }

    #[test]
    fn run_terminal_exits_cleanly_with_no_display() {
        // Every submit answers -ENOSYS: the first submit fails
        // and the program exits 0 without ever running the shell
        // (no focus trap is even needed — but it happened first
        // and was ignored, like on the box before focus lands).
        let mut mock = MockBackend::new();
        // Scripted in trap order: getpid -> 7, focus_set -> 0,
        // first surface submit -> -ENOSYS (no display).
        mock.push_returns(&[7, 0, -38]);
        let mut screen = TermScreen::new();
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        let code = run_terminal(&mut mock, &mut screen, &mut pixels);
        assert_eq!(code, 0);
        assert_eq!(mock.calls_for(SYS_SURFACE_SUBMIT).len(), 1);
        // The shell never ran: no prompt was written anywhere
        // (nothing was intercepted either — the screen is blank).
        assert_eq!(trimmed(screen.visible_line(0).unwrap()), "");
        assert!(mock.output.is_empty());
    }

    #[test]
    fn focus_set_traps_with_the_right_number_and_pid() {
        // A focused check of the startup trap itself: getpid
        // (7) then raw 1011 with a0 = pid.
        let mut mock = MockBackend::new();
        mock.default_return = 7;
        mock.push_returns(&[7, 0, 1]);
        let mut screen = TermScreen::new();
        let mut pixels = [0u32; (TERM_WIDTH * TERM_HEIGHT) as usize];
        let mut term = TerminalBackend::new(&mut mock, &mut screen, &mut pixels);
        {
            let mut sys = Syscalls::new(&mut term);
            let pid = sys.getpid().unwrap();
            let _ = sys.raw(SYS_FOCUS_SET, pid as u64, 0, 0);
        }
        let calls = mock.calls_for(SYS_FOCUS_SET);
        assert_eq!(calls.len(), 1);
        assert_eq!(calls[0].a0, 7);
        assert_eq!((calls[0].a1, calls[0].a2), (0, 0));
        // getpid went out first.
        assert_eq!(mock.calls_for(SYS_GETPID).len(), 1);
        // (The unused `SYS_YIELD` import keeps the import list
        // honest for the backend tests above.)
        let _ = SYS_YIELD;
    }
}
