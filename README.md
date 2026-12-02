# rustos-terminal — RustOS terminal app

A ring-3 userspace program (Desktop Phase 3): a real client surface
for the compositor that runs the shell inside it. The terminal
window is a 256x256 surface at (640, 60), z 2 — right of the
compositor's test rectangles, above them in z order — showing 32
columns x 16 rows of 8x16 text on the dark-slate `#1E2A3A`
background, with 128 rows of scrollback behind the visible window.

## How it works

The terminal runs the real shell (`rustos-sh`) unmodified, behind
an intercepting backend (`TerminalBackend` in `src/lib.rs`):

- `SYS_WRITE` to stdout/stderr is intercepted: the bytes feed the
  `TermScreen` text grid and the surface is re-submitted to the
  compositor. The prompt, the echo, and every builtin's output
  (`help`, `echo`, `ls`, `cat`, `uname`, `clear`, `write`, `ping`,
  `input`, `rect`, `msg`, `uptime`, `fault`) render in the window
  with no per-command work — it IS the serial shell, with its
  output sink replaced.
- `SYS_READ` on stdin always answers `-EAGAIN`, so the shell falls
  through to `input_poll` (the focus-routed virtio keyboard). The
  terminal never consumes a serial byte: the serial shell (sh pid 4)
  keeps the serial line untouched.
- Everything else passes through: `input_poll`, `surface_submit`
  (the `rect` builtin's own surface), file syscalls, IPC, `ping`,
  `uptime`, `yield`, `exit`.

At startup the terminal calls `focus_set(getpid())` once
(best-effort, error ignored) so keyboard events route to it at boot.
`focus_set` is syscall 1011 (Builder 2's contract); there is no typed
`Syscalls::focus_set` wrapper yet, so it is trapped raw through
`Syscalls::raw` with the canonical `SYS_FOCUS_SET` constant.

## Layout

- `src/lib.rs` — the host-testable logic: `TermScreen` (text grid
  + 128-row scrollback ring + CSI parser + renderer), `TerminalBackend`
  (the intercepting `SyscallBackend`), `run_terminal` (focus, blank
  window, run the shell). Host tests drive the whole shell session
  through scripted keyboard events and assert on screen cells and
  submitted pixels.
- `src/bin/terminal.rs` — the freestanding entry point: `_start`
  reads the `StartInfo` (heap region) the kernel placed on the
  initial user stack and calls `rustos_libc::start`; panic handler
  exits(1). `_start` is naked, by necessity — see the module docs
  (the Batch 8 lesson: a plain Rust `_start` prologue shifts `rsp`
  below the `StartInfo`). The 256 KiB pixel buffer + text grid are
  BSS statics (the 64 KiB heap cannot hold them).
- `linker.ld` — links the program at `0x1800000` (the terminal
  slot's x86 code base — see `rustos-kernel/src/arch/x86_64/userspace.rs`).
  `linker-riscv.ld` — links at `0x87000000` (the riscv slot — see
  `rustos-kernel/src/arch/riscv64/layout.rs`). `ENTRY(_start)`.

## Behaviour

- Type in the window: the virtio keyboard goes to the focused
  terminal (it claims focus at boot). The serial shell still works
  on serial as the fallback.
- `clear` empties the window and homes the cursor. Output longer
  than 16 rows scrolls; the surface always shows the newest rows.
- On a machine with no display the first surface submit answers
  `-ENOSYS` and the terminal exits 0 cleanly (like the compositor
  on x86) instead of spinning a shell nobody can see or type into.
- `exit` ends the terminal session (init restarts it, like the shell).

## Limits (this phase)

- Scrollback is retained (128 rows) but not yet viewable: no scroll
  key is wired (the shell's keymap drops PgUp/PgDn), so the surface
  always shows the newest 16 rows.
- No mouse interaction with the window (click-to-focus, drag, resize
  are later phases); focus is claimed once at boot.
- No SGR colours: the shell emits no colours, and CSI `m` is parsed
  and ignored.

## Build

```sh
cargo test --target x86_64-unknown-linux-gnu   # host unit tests
cargo build        # x86_64-unknown-none (see .cargo/config.toml)
cargo build --target riscv64gc-unknown-none-elf  # riscv64 binary
```
