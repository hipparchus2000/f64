/* Flat image at 0x100000 (emulator --image v6-f64.bin --load 0x100000).
 * Entry _start is the first word.  User slot at 0x800000 is RAM
 * only, not part of the image. */
ENTRY(_start)
SECTIONS
{
    . = 0x100000;
    __image_start = .;
    .text : {
        KEEP(*(.text.boot))
        KEEP(*(.text.trap))
        KEEP(*(.text.user))
        *(.text .text.*)
    }
    .rodata : { *(.rodata .rodata.*) *(.srodata .srodata.*) }
    .data : {
        __global_pointer$ = . + 0x800;
        *(.data .data.*) *(.sdata .sdata.*)
    }
    .bss : {
        __bss_start = .;
        *(.bss.trap_stack)
        *(.bss .bss.*) *(.sbss .sbss.*) *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    }
    .stack (NOLOAD) : {
        . = ALIGN(16);
        __stack_bottom = .;
        . += 64K;
        __stack_top = .;
    }
    __image_end = .;
    /DISCARD/ : {
        *(.note .note.*) *(.comment) *(.eh_frame .eh_frame.*)
        *(.riscv.attributes)
    }
}
