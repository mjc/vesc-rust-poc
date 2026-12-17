//! Constructor-gated safe VESC Express native-library facades.
//!
//! Raw ABI table parsing, relocation containers, and target metadata remain in
//! [`vescpkg_rs_sys::express`] and are re-exported here for callers that need
//! the Express loader contract alongside runtime, memory, synchronization, and
//! `LispBM` facades.

mod flat;
mod lisp;
mod memory;
mod runtime;
mod sync;

pub use flat::{
    ExpressFlatValue, ExpressFlatValueBuilder, ExpressFlatValueError, ExpressLispMessageError,
};
pub use lisp::{
    EvalPauseGuard, ExpressLisp, ExpressLispOperationError, ExpressLispSymbol, ExpressLispValue,
};
pub use memory::{ExpressAllocation, ExpressAllocationError, ZeroedExpressAllocation};
pub use runtime::ExpressRuntime;
pub use sync::{ExpressMutex, ExpressSemaphore, ExpressSyncError};
pub use vescpkg_rs_sys::express::*;

#[cfg(test)]
mod tests {
    use super::*;

    unsafe extern "C" fn express_noop(_: *mut core::ffi::c_void) {}

    unsafe extern "C" fn express_lisp_handler(_: *mut u32, _: u32) -> u32 {
        0
    }

    #[test]
    fn runtime_sync_and_alloc_slots_report_unavailable() {
        let interface = ExpressInterface::from_words(&[EXPRESS_C_IF_VERSION, 0, 0x1234]).unwrap();
        // SAFETY: `interface` has a validated v1 header word; no absent function slots are called.
        let runtime = unsafe { ExpressRuntime::from_interface(interface) };

        assert_eq!(
            runtime.system_time(),
            Err(ExpressCallError {
                slot: ExpressSlot::SystemTime
            })
        );
        assert!(matches!(
            ExpressMutex::new(runtime, 42_u32),
            Err(ExpressSyncError::Unavailable(ExpressCallError {
                slot: ExpressSlot::MutexCreate
            }))
        ));
        assert!(matches!(
            ExpressSemaphore::new(runtime),
            Err(ExpressSyncError::Unavailable(ExpressCallError {
                slot: ExpressSlot::SemCreate
            }))
        ));
        assert!(matches!(
            ExpressAllocation::new(runtime, 1),
            Err(ExpressAllocationError::Unavailable(ExpressCallError {
                slot: ExpressSlot::Malloc
            }))
        ));
        assert!(matches!(
            ExpressAllocation::new(runtime, 0),
            Err(ExpressAllocationError::ZeroSize)
        ));
        assert!(matches!(
            ExpressAllocation::new(runtime, (isize::MAX as usize) + 1),
            Err(ExpressAllocationError::SizeOverflow)
        ));
        assert_eq!(
            // SAFETY: slot is absent in this minimal fixture so no firmware pointer is dereferenced.
            unsafe { runtime.request_terminate(core::ptr::null_mut()) },
            Err(ExpressCallError {
                slot: ExpressSlot::RequestTerminate
            })
        );
        assert_eq!(
            // SAFETY: slot is absent in this minimal fixture so no firmware spawn occurs.
            unsafe { runtime.spawn(express_noop, 256, core::ptr::null(), core::ptr::null_mut()) },
            Err(ExpressCallError {
                slot: ExpressSlot::Spawn
            })
        );
        assert_eq!(
            // SAFETY: slot is absent in this minimal fixture.
            unsafe { runtime.get_arg(0) },
            Err(ExpressCallError {
                slot: ExpressSlot::GetArg
            })
        );
    }

    #[test]
    fn lisp_slots_report_unavailable() {
        let interface = ExpressInterface::from_words(&[EXPRESS_C_IF_VERSION, 0, 0x1234]).unwrap();
        // SAFETY: `interface` has a validated v1 header word; missing slots return errors cleanly.
        let lisp = unsafe { ExpressLisp::from_interface(interface) };
        assert_eq!(
            lisp.enc_i(1),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmEncI
            })
        );
        assert_eq!(
            lisp.is_number(ExpressLispValue::new(0)),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmIsNumber
            })
        );
        assert_eq!(
            lisp.symbol_nil(),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmEncSymNil
            })
        );
        assert_eq!(
            lisp.current_cid(),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmGetCurrentCid
            })
        );
        assert_eq!(
            // SAFETY: slot is absent in this minimal fixture.
            unsafe { lisp.dec_str(ExpressLispValue::new(0)) },
            Err(ExpressCallError {
                slot: ExpressSlot::LbmDecStr
            })
        );
        assert_eq!(
            lisp.is_symbol_nil(ExpressLispSymbol::new(0)),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmIsSymbolNil
            })
        );
        assert_eq!(
            lisp.is_symbol_true(ExpressLispSymbol::new(0)),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmIsSymbolTrue
            })
        );
        assert_eq!(
            lisp.symbol_merror(),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmEncSymMerror
            })
        );
        assert!(matches!(
            lisp.start_flatten(16),
            Err(ExpressFlatValueError::Unavailable(ExpressCallError {
                slot: ExpressSlot::LbmStartFlatten
            }))
        ));
        assert_eq!(
            lisp.eval_is_paused(),
            Err(ExpressCallError {
                slot: ExpressSlot::LbmEvalIsPaused
            })
        );
        assert_eq!(
            // SAFETY: slot is absent in this minimal fixture.
            unsafe { lisp.add_extension(core::ptr::null_mut(), express_lisp_handler) },
            Err(ExpressLispOperationError::Unavailable(ExpressCallError {
                slot: ExpressSlot::LbmAddExtension
            }))
        );
        assert_eq!(
            // SAFETY: slot is absent in this minimal fixture.
            unsafe { lisp.create_byte_array(core::ptr::null_mut(), 1) },
            Err(ExpressLispOperationError::Unavailable(ExpressCallError {
                slot: ExpressSlot::LbmCreateByteArray
            }))
        );
        assert_eq!(
            lisp.unblock_context_unboxed(1, ExpressLispValue::new(0)),
            Err(ExpressLispMessageError::Unavailable(ExpressCallError {
                slot: ExpressSlot::LbmUnblockCtxUnboxed
            }))
        );
    }
}
