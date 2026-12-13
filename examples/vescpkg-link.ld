MEMORY
{
    MEM : org = 0, len = 128k
}

SECTIONS
{
    . = 0;
    _text = .;

    .program_ptr : ALIGN(4)
    {
        . = ALIGN(4);
        *(.program_ptr)
    } > MEM

    .init_fun : ALIGN(4)
    {
        . = ALIGN(4);
        *(.init_fun)
    } > MEM

    .program_address : ALIGN(4)
    {
        . = ALIGN(4);
        *(.program_address)
    } > MEM

    .data : ALIGN(4)
    {
        . = ALIGN(4);
        *(.data)
        *(.data*)
    } > MEM

    .bss : ALIGN(4)
    {
        . = ALIGN(4);
        *(.bss)
        *(.bss*)
        *(COMMON)
    } > MEM

    .got : ALIGN(4)
    {
        . = ALIGN(4);
        *(.got*)
        . = ALIGN(4);
    } > MEM

    .text : ALIGN(16)
    {
        *(.text)
        *(.text*)
    } > MEM

    .rodata : ALIGN(4)
    {
        *(.rodata)
        *(.rodata.*)
    } > MEM

    .vescpkg.image_offsets 0 (INFO) :
    {
        KEEP(*(.vescpkg.image_offsets))
    }

    .vescpkg.stack_audit 0 (INFO) :
    {
        KEEP(*(.vescpkg.stack_audit))
    }

    .vescpkg.contract 0 (INFO) :
    {
        KEEP(*(.vescpkg.contract))
        KEEP(*(.vescpkg.contract.*))
    }

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment*)
        *(.note*)
    }
}

PROVIDE(__vescpkg_allow_got = 0);
ASSERT(__vescpkg_allow_got != 0 || SIZEOF(.got) == 0, "VESC packages must not emit a .got");
