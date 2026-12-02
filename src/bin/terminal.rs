//! Freestanding entry point for the RustOS terminal app
//! (Desktop Phase 3).
//!
//! The kernel enters this program in ring 3 through an `iretq`
//! frame (see `rustos_kernel::userspace`): `RIP` is `_start`, `CS`
//!/`SS` are the user segments, and `RSP` points at the [`StartInfo`]
//! the kernel placed on the initial user stack — the heap region
//! the program's allocator needs. `_start` reads it from `[rsp]`
//! and hands it to [`rustos_libc::start`], which installs the heap
//! and runs [`main`] below.
//!
//! On riscv64 the entry is the same shape, one arch over: the
//! kernel enters in U-mode through an `sret` frame, `sp` points at
//! the [`StartInfo`], and the riscv `_start` below reads it from
//! `[sp]`.
//!
//! Entry stack alignment: the kernel sets the initial user `RSP`
//! to the terminal slot's stack top minus 24 (0x1bfffe8), i.e. 8
//! mod 16 — the System V entry alignment — with the 16-byte
//! [`StartInfo`] at `[rsp]` and 8 bytes of slack above it; on
//! riscv64 the initial `sp` is the stack top minus 16
//! (0x873ffff0), 16-aligned with the [`StartInfo`] at `[sp]`.
//!
//! `_start` MUST be naked (see `rustos-sh/src/bin/sh.rs`): a plain
//! Rust function is NOT a correct `_start` here, however right the
//! alignment looks. The compiler emits the prologue before any user
//! code runs, so an `asm!("mov {}, rsp")` in a normal function reads
//! the POST-prologue `rsp` — and the `StartInfo` read lands below
//! the real one (the Batch 8 lesson: hello died on its first run
//! with `#PF` at 0x400fc6 for exactly this). The naked `_start`
//! reads `[rsp]` with no prologue in the way, and `jmp`s (not
//! `call`s) into [`rustos_libc::start`], so `start` sees the entry
//! `rsp` exactly as a callee entry expects it.
//!
//! # The two statics
//!
//! The terminal's pixel buffer and its text grid are statics, not
//! heap allocations: the program heap is 64 KiB, a 256x256 surface
//! is 256 KiB of pixels, and the scrollback grid is another ~4 KiB.
//! Both live in the BSS (inside the 4 MiB image region), never on
//! the heap. Single-threaded terminal task; `main` is the only
//! accessor.

#![no_std]
#![no_main]

use core::panic::PanicInfo;
use rustos_libc::{default_backend, Syscalls};
use rustos_terminal::{run_terminal, TermScreen, TERM_HEIGHT, TERM_WIDTH};

/// The terminal's pixel buffer: one Bgr word per surface pixel,
/// in the BSS (see the module docs).
static mut PIXELS: [u32; (TERM_WIDTH * TERM_HEIGHT) as usize] =
    [0; (TERM_WIDTH * TERM_HEIGHT) as usize];

/// The terminal's text grid + scrollback, in the BSS (see the
/// module docs).
static mut SCREEN: TermScreen = TermScreen::new();

/// Program entry point, entered in ring 3 by the kernel's `iretq`.
/// `RSP` points at the [`StartInfo`] the kernel placed on the
/// initial user stack (heap base + size).
///
/// Naked, by necessity (see the module docs): any prologue would
/// move `rsp` before the `StartInfo` read. The four instructions
/// hand [`rustos_libc::start`] its arguments in registers —
/// `StartInfo` is two eightbytes, so `rdi` = heap base, `rsi` =
/// heap size — plus `main` in `rdx`, and jump (not call) so
/// `start` is entered with the entry `rsp` exactly as a callee
/// entry expects it (8 mod 16). `start` never returns (it exits
/// through the `exit` syscall when `main` returns), so no return
/// address is needed.
#[cfg(target_arch = "x86_64")]
#[unsafe(naked)]
#[no_mangle]
pub unsafe extern "C" fn _start() -> ! {
    core::arch::naked_asm!(
        "mov rdi, [rsp]",
        "mov rsi, [rsp + 8]",
        "lea rdx, [rip + {main}]",
        "jmp {start}",
        main = sym main,
        start = sym rustos_libc::start,
    );
}

/// Program entry point, entered in U-mode by the kernel's `sret`
/// frame. Same shape as the x86 `_start`, one arch over: `sp`
/// points at the [`StartInfo`], `a0` = heap base, `a1` = heap
/// size, `a2` = `main`, and `tail` jumps to
/// [`rustos_libc::start`] — which on riscv64 defaults to the
/// `EcallBackend`. The kernel sets the initial user `sp` to the
/// terminal slot's stack top minus 16 (0x873ffff0), i.e.
/// 16-aligned with the [`StartInfo`] at `[sp]`.
///
/// # Safety
///
/// The kernel — and only the kernel — may call this: it must be
/// entered in U-mode with `sp` pointing at a valid [`StartInfo`].
/// Any other entry reads garbage as the heap region and corrupts
/// memory. The function never returns.
#[cfg(target_arch = "riscv64")]
#[unsafe(naked)]
#[no_mangle]
pub unsafe extern "C" fn _start() -> ! {
    core::arch::naked_asm!(
        "ld a0, 0(sp)",
        "ld a1, 8(sp)",
        "la a2, {main}",
        "tail {start}",
        main = sym main,
        start = sym rustos_libc::start,
    );
}

/// The program's `main`, as [`rustos_libc::start`] calls it:
/// hand the BSS statics to [`run_terminal`] (focus the keyboard,
/// put the window on screen, run the shell inside it).
fn main() -> i32 {
    let mut backend = default_backend();
    // SAFETY: single-threaded terminal task; `main` runs once and
    // is the only accessor of these statics.
    let (pixels, screen) = unsafe {
        (
            &mut *core::ptr::addr_of_mut!(PIXELS),
            &mut *core::ptr::addr_of_mut!(SCREEN),
        )
    };
    run_terminal(&mut backend, screen, pixels)
}

/// Panic in userspace: there is no kernel `println!` to reach, so
/// exit(1) through the syscall backend. If the exit itself ever
/// returned (it cannot — the kernel terminates the task), yield
/// forever rather than returning into nowhere.
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    let mut backend = default_backend();
    let mut sys = Syscalls::new(&mut backend);
    sys.exit(1);
}
