/* Linker script for the RustOS userspace terminal, x86_64.
 *
 * The kernel maps the program at TERMINAL_CODE_BASE (0x1800000)
 * with user-accessible pages, so the link-time addresses must be
 * the addresses the program actually runs at: a static PIE-less ELF
 * whose segments the kernel loads verbatim at their vaddr.
 * ENTRY is _start: the kernel's iretq frame jumps there in ring 3.
 * `*(.text._start)` is pinned first for entry determinism (Batch
 * 9: the entry drifted off the code base once before).
 *
 * Note: on x86 the terminal exits cleanly at startup (the first
 * surface submit is -ENOSYS with no display there) — the x86 slot
 * exists only so one SERVICES table works on both arches.
 */
ENTRY(_start)

SECTIONS {
    . = 0x1800000;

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
