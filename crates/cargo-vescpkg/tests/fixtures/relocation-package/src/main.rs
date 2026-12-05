#![no_std]

use core::panic::PanicInfo;

#[repr(C)]
pub struct LoaderInfo {
    stop_fun: u32,
    arg: u32,
    base_addr: u32,
}

#[used]
#[unsafe(no_mangle)]
#[unsafe(link_section = ".program_ptr")]
static prog_ptr: u32 = 0;

#[cfg(not(any(
    feature = "clean",
    feature = "marked-image-offset",
    feature = "unmarked-image-offset",
    feature = "oversized-init-stack",
    feature = "oversized-packet-stack-audit",
    feature = "oversized-thread-stack-audit",
)))]
mod writable_static {
    static REFERENT: u8 = 7;

    #[used]
    #[unsafe(no_mangle)]
    pub static POINTER_BEARING_STATIC: &u8 = &REFERENT;
}

#[cfg(any(
    feature = "marked-image-offset",
    feature = "unmarked-image-offset"
))]
#[unsafe(no_mangle)]
extern "C" fn callback() {}

#[cfg(feature = "marked-image-offset")]
core::arch::global_asm!(
    ".global __vescpkg_image_offset_callback",
    ".set __vescpkg_image_offset_callback, callback",
);

#[cfg(feature = "clean")]
#[inline(never)]
fn clean_helper() -> bool {
    core::hint::black_box(true)
}

#[cfg(feature = "oversized-init-stack")]
#[inline(never)]
fn allocate_oversized_init_stack() {
    let mut scratch = [0_u8; 1200];
    core::hint::black_box(scratch.as_mut_ptr());
}

#[cfg(feature = "oversized-packet-stack-audit")]
#[unsafe(no_mangle)]
#[inline(never)]
pub extern "C" fn read_settings() {
    #[cfg(target_arch = "arm")]
    unsafe {
        core::arch::asm!(
            ".pushsection .vescpkg.stack_audit,\"R\",%progbits",
            ".balign 4",
            ".4byte 1",
            ".4byte 0",
            ".4byte {func}",
            ".popsection",
            func = sym read_settings,
            options(nomem, nostack, preserves_flags),
        );
    }
    let mut scratch = [0_u8; 1600];
    core::hint::black_box(scratch.as_mut_ptr());
}

#[cfg(feature = "oversized-thread-stack-audit")]
#[unsafe(no_mangle)]
#[inline(never)]
pub extern "C" fn worker_thread_entry() {
    let mut scratch = [0_u8; 700];
    core::hint::black_box(scratch.as_mut_ptr());
}

#[unsafe(no_mangle)]
#[unsafe(link_section = ".init_fun")]
pub extern "C" fn init(info: *const LoaderInfo) -> bool {
    #[cfg(all(
        not(feature = "clean"),
        not(feature = "marked-image-offset"),
        not(feature = "unmarked-image-offset"),
        not(feature = "oversized-init-stack"),
        not(feature = "oversized-packet-stack-audit"),
        not(feature = "oversized-thread-stack-audit"),
    ))]
    {
        let pointer = core::ptr::addr_of!(writable_static::POINTER_BEARING_STATIC);
        // Volatile access keeps the pointer-bearing static in the linked image.
        unsafe {
            core::ptr::read_volatile(pointer);
        }
    }

    #[cfg(feature = "clean")]
    {
        let _ = info;
        return clean_helper();
    }

    #[cfg(feature = "oversized-init-stack")]
    {
        let _ = info;
        allocate_oversized_init_stack();
    }

    #[cfg(feature = "oversized-packet-stack-audit")]
    {
        let _ = info;
        #[cfg(target_arch = "arm")]
        unsafe {
            core::arch::asm!(
                ".pushsection .vescpkg.stack_audit,\"R\",%progbits",
                ".balign 4",
                ".4byte 1",
                ".4byte 0",
                ".4byte {func}",
                ".popsection",
                func = sym read_settings,
                options(nomem, nostack, preserves_flags),
            );
        }
    }

    #[cfg(feature = "oversized-thread-stack-audit")]
    {
        let _ = info;
        #[cfg(target_arch = "arm")]
        unsafe {
            core::arch::asm!(
                ".pushsection .vescpkg.stack_audit,\"R\",%progbits",
                ".balign 4",
                ".4byte 3",
                ".4byte 1024",
                ".4byte {func}",
                ".popsection",
                func = sym worker_thread_entry,
                options(nomem, nostack, preserves_flags),
            );
        }
    }

    #[cfg(any(
        feature = "marked-image-offset",
        feature = "unmarked-image-offset"
    ))]
    {
        let image_offset = core::hint::black_box(callback as *const () as usize);
        // SAFETY: VESC's native loader supplies `LoaderInfo` for the loaded image.
        let loaded_address = unsafe { (*info).base_addr as usize }.wrapping_add(image_offset);
        // SAFETY: The base plus this marked image offset addresses `callback`.
        let callback = unsafe { core::mem::transmute::<usize, extern "C" fn()>(loaded_address) };
        callback();
    }

    true
}

#[panic_handler]
fn panic(_info: &PanicInfo<'_>) -> ! {
    loop {
        core::hint::spin_loop();
    }
}
