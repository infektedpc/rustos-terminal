/* Linker script for the RustOS userspace terminal, RISC-V
 * (Desktop Phase 3).
 *
 * The riscv64 kernel maps the program at TERMINAL_LAYOUT
 * (0x87000000, in RAM — the x86 base 0x1800000 is device space on
 * QEMU `virt`, not RAM) with user-accessible pages, so the
 * link-time addresses must be the addresses the program actually
 * runs at: a static PIE-less ELF whose segments the kernel loads
 * verbatim at their vaddr. ENTRY is _start: the kernel's `sret`
 * frame jumps there in U-mode. `*(.text._start)` is pinned first
 * for the same entry-determinism reason as the x86 script (Batch
 * 9: the entry drifted off the code base once before).
 *
 * The image region is 4 MiB (0x87000000–0x87400000): the
 * terminal's 256x256 pixel buffer lives in its BSS (~256 KiB)
 * plus the scrollback text grid (~4 KiB) — the 64 KiB heap
 * cannot hold the pixel buffer, so both are statics, not heap
 * allocations (see src/bin/terminal.rs).
 */
ENTRY(_start)

SECTIONS {
    . = 0x87000000;

    .text : {
        *(.text._start)
        *(.text .text.*)
    }

    .rodata : {
        *(.rodata .rodata.*)
    }

    .data : {
        *(.data .data.*)
    }

    .bss : {
        *(.bss .bss.*)
        *(COMMON)
    }
}
