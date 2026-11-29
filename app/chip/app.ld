/*
Copyright (C) 2026 Thiemar Pty Ltd

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

/*
The application's linker script, for every board. The flash and RAM regions
(flash, sram) come from the board's µBL board file, boards/<board>/mubl/
board.h, through cmake/memory.ld.S: the application starts where µBL puts it
and keeps out of the handoff block at the start of RAM.

The vector table comes first, as µBL expects, then the app descriptor that
mubl_image.py stamps (8-byte aligned), then the code and constants, the
static constructors, and the initial values of .data. The stack starts at
the top of RAM and grows down towards .bss.
*/

INCLUDE memory.ld

OUTPUT_ARCH(arm)
ENTRY(app_reset)

__stack = ORIGIN(sram) + LENGTH(sram);

SECTIONS
{
    .text : {
        KEEP(*(.app_vectors))
        . = ALIGN(8);
        KEEP(*(.app_descriptor))
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > flash

    .init_array : {
        __init_array_start = .;
        KEEP(*(SORT_BY_INIT_PRIORITY(.init_array.*)))
        KEEP(*(.init_array))
        __init_array_end = .;
    } > flash

    .ARM.extab : {
        *(.ARM.extab*)
    } > flash

    .ARM.exidx : {
        *(.ARM.exidx*)
    } > flash

    .data : {
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > sram AT > flash
    _eronly = LOADADDR(.data);

    .bss (NOLOAD) : {
        . = ALIGN(4);
        _sbss = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > sram
}
