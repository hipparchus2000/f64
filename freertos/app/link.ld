/* F64 flat image layout: loaded at 0x100000 in RAM (emulator
 * --image freertos-f64.bin --load 0x100000), RAM is 256 MiB in the
 * simulation SoC map.  Entry _start is the first word. */
ENTRY(_start)

SECTIONS
{
    . = 0x100000;
    __image_start = .;

    .text : {
        KEEP(*(.text.boot))
        KEEP(*(.text.trap))
        *(.text .text.*)
    }
    .rodata : {
        *(.rodata .rodata.*)
        *(.srodata .srodata.*)
    }
    .data : {
        __global_pointer$ = . + 0x800;
        *(.data .data.*)
        *(.sdata .sdata.*)
    }
    .bss : {
        __bss_start = .;
        *(.bss.trap_stack)
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    }
    /* Boot/main stack (tasks have their own; trap stack is in .bss). */
    .stack (NOLOAD) : {
        . = ALIGN(16);
        __stack_bottom = .;
        . += 64K;
        __stack_top = .;
    }
    __image_end = .;

    /DISCARD/ : {
        *(.note .note.*)
        *(.comment)
        *(.eh_frame .eh_frame.*)
        *(.riscv.attributes)
    }
}
