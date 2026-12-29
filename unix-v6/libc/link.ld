/* Flat image at 0x100000, matching f64-emu --image --load and
 * the feasibility slice.  Stage B exec format replaces this. */
OUTPUT_ARCH(riscv)
ENTRY(_start)
SECTIONS {
  . = 0x100000;
  .text : { *(.text.boot) *(.text.trap) *(.text*) }
  .rodata : { *(.rodata*) *(.srodata*) }
  .data : { *(.data*) *(.sdata*) }
  .bss : {
    __bss_start = .;
    *(.bss*) *(.sbss*) *(COMMON)
    . = ALIGN(16);
    __bss_end = .;
  }
  PROVIDE(__global_pointer$ = .);
  __heap_start = .;
  . += 0x100000;                /* 1 MiB heap for sbrk/malloc */
  __stack_top = . + 0x10000;    /* 64 KiB stack above heap */
  /DISCARD/ : { *(.note*) *(.comment) *(.eh_frame*) }
}
