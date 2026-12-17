//! Express interface-table shape and slot classification.

use super::types::{EXPRESS_C_IF_VERSION, EXPRESS_IF_SLOT_COUNT, ExpressAddress, ExpressWord};

/// Whether a pinned Express slot is a scalar word or a nullable function slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressSlotKind {
    /// Interface version or `LispBM` symbol constant stored inline.
    Scalar,
    /// Function pointer represented as a target word and allowed to be null on
    /// older firmware.
    Function,
}

macro_rules! define_express_slots {
    ($(($idx:literal, $variant:ident, $c_name:literal, $kind:ident)),+ $(,)?) => {
        /// A named slot in the pinned Express v1 table.
        ///
        /// The discriminants are part of the Express ABI and intentionally do not
        /// share the STM32 slot manifest.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[repr(usize)]
        #[expect(
            missing_docs,
            reason = "slot names are documented by the pinned Express header"
        )]
        pub enum ExpressSlot {
            $($variant = $idx,)+
        }

        impl ExpressSlot {
            /// Every v1 slot in source order.
            pub const ALL: [Self; EXPRESS_IF_SLOT_COUNT] = [$(Self::$variant,)+];

            /// Return the ABI index of this named slot.
            #[must_use]
            pub const fn index(self) -> usize {
                match self {
                    $(Self::$variant => $idx,)+
                }
            }

            /// Return the originating C declaration name for this slot.
            #[must_use]
            pub const fn name(self) -> &'static str {
                match self {
                    $(Self::$variant => $c_name,)+
                }
            }

            /// Return the pinned ABI kind for this slot.
            #[must_use]
            pub const fn kind(self) -> ExpressSlotKind {
                match self {
                    $(Self::$variant => ExpressSlotKind::$kind,)+
                }
            }

            /// Return whether this slot contains a nullable function pointer.
            #[must_use]
            pub const fn is_callable(self) -> bool {
                match self.kind() {
                    ExpressSlotKind::Function => true,
                    ExpressSlotKind::Scalar => false,
                }
            }
        }

        /// Return the pinned kind of an Express slot, if it is in the v1 table.
        #[must_use]
        pub const fn express_slot_kind(index: usize) -> Option<ExpressSlotKind> {
            match index {
                $($idx => Some(ExpressSlotKind::$kind),)+
                _ => None,
            }
        }
    };
}

define_express_slots!(
    (0, IfVersion, "if_version", Scalar),
    (1, LbmAddExtension, "lbm_add_extension", Function),
    (2, LbmSetErrorReason, "lbm_set_error_reason", Function),
    (3, LbmAddSymbolConst, "lbm_add_symbol_const", Function),
    (4, LbmGetSymbolByName, "lbm_get_symbol_by_name", Function),
    (
        5,
        LbmBlockCtxFromExtension,
        "lbm_block_ctx_from_extension",
        Function
    ),
    (6, LbmUnblockCtx, "lbm_unblock_ctx", Function),
    (7, LbmUnblockCtxUnboxed, "lbm_unblock_ctx_unboxed", Function),
    (8, LbmGetCurrentCid, "lbm_get_current_cid", Function),
    (9, LbmSendMessage, "lbm_send_message", Function),
    (10, LbmPauseEvalWithGc, "lbm_pause_eval_with_gc", Function),
    (11, LbmContinueEval, "lbm_continue_eval", Function),
    (12, LbmEvalIsPaused, "lbm_eval_is_paused", Function),
    (13, LbmCons, "lbm_cons", Function),
    (14, LbmCar, "lbm_car", Function),
    (15, LbmCdr, "lbm_cdr", Function),
    (
        16,
        LbmListDestructiveReverse,
        "lbm_list_destructive_reverse",
        Function
    ),
    (17, LbmCreateByteArray, "lbm_create_byte_array", Function),
    (18, LbmEncI, "lbm_enc_i", Function),
    (19, LbmEncU, "lbm_enc_u", Function),
    (20, LbmEncChar, "lbm_enc_char", Function),
    (21, LbmEncFloat, "lbm_enc_float", Function),
    (22, LbmEncU32, "lbm_enc_u32", Function),
    (23, LbmEncI32, "lbm_enc_i32", Function),
    (24, LbmEncSym, "lbm_enc_sym", Function),
    (25, LbmDecAsFloat, "lbm_dec_as_float", Function),
    (26, LbmDecAsU32, "lbm_dec_as_u32", Function),
    (27, LbmDecAsI32, "lbm_dec_as_i32", Function),
    (28, LbmDecChar, "lbm_dec_char", Function),
    (29, LbmDecStr, "lbm_dec_str", Function),
    (30, LbmDecSym, "lbm_dec_sym", Function),
    (31, LbmIsByteArray, "lbm_is_byte_array", Function),
    (32, LbmIsCons, "lbm_is_cons", Function),
    (33, LbmIsNumber, "lbm_is_number", Function),
    (34, LbmIsChar, "lbm_is_char", Function),
    (35, LbmIsSymbol, "lbm_is_symbol", Function),
    (36, LbmIsSymbolNil, "lbm_is_symbol_nil", Function),
    (37, LbmIsSymbolTrue, "lbm_is_symbol_true", Function),
    (38, LbmEncSymNil, "lbm_enc_sym_nil", Scalar),
    (39, LbmEncSymTrue, "lbm_enc_sym_true", Scalar),
    (40, LbmEncSymTerror, "lbm_enc_sym_terror", Scalar),
    (41, LbmEncSymEerror, "lbm_enc_sym_eerror", Scalar),
    (42, LbmEncSymMerror, "lbm_enc_sym_merror", Scalar),
    (43, LbmStartFlatten, "lbm_start_flatten", Function),
    (44, LbmFinishFlatten, "lbm_finish_flatten", Function),
    (45, FCons, "f_cons", Function),
    (46, FSym, "f_sym", Function),
    (47, FI, "f_i", Function),
    (48, FB, "f_b", Function),
    (49, FI32, "f_i32", Function),
    (50, FU32, "f_u32", Function),
    (51, FFloat, "f_float", Function),
    (52, FI64, "f_i64", Function),
    (53, FU64, "f_u64", Function),
    (54, FLbmArray, "f_lbm_array", Function),
    (55, SleepMs, "sleep_ms", Function),
    (56, SleepUs, "sleep_us", Function),
    (57, SystemTime, "system_time", Function),
    (58, TsToAgeS, "ts_to_age_s", Function),
    (59, SystemTimeTicks, "system_time_ticks", Function),
    (60, SleepTicks, "sleep_ticks", Function),
    (61, TimerTimeNow, "timer_time_now", Function),
    (
        62,
        TimerSecondsElapsedSince,
        "timer_seconds_elapsed_since",
        Function
    ),
    (63, TimerSleep, "timer_sleep", Function),
    (64, Printf, "printf", Function),
    (65, Malloc, "malloc", Function),
    (66, Free, "free", Function),
    (67, Spawn, "spawn", Function),
    (68, RequestTerminate, "request_terminate", Function),
    (69, ShouldTerminate, "should_terminate", Function),
    (70, ThreadSetPriority, "thread_set_priority", Function),
    (71, GetArg, "get_arg", Function),
    (72, MutexCreate, "mutex_create", Function),
    (73, MutexLock, "mutex_lock", Function),
    (74, MutexUnlock, "mutex_unlock", Function),
    (75, SemCreate, "sem_create", Function),
    (76, SemWait, "sem_wait", Function),
    (77, SemSignal, "sem_signal", Function),
    (78, SemWaitTo, "sem_wait_to", Function),
    (79, SemReset, "sem_reset", Function),
);

/// Borrowed Express table after its breaking layout version has been checked.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpressTable<'a> {
    words: &'a [u32],
}

impl<'a> ExpressTable<'a> {
    /// Validate the first slot and borrow all words supplied by firmware.
    ///
    /// A shorter table is valid for an older Express firmware: appended
    /// function slots are absent rather than shifted or reinterpreted.
    ///
    /// # Errors
    ///
    /// Returns [`ExpressTableError::Empty`] if `words` is empty, or
    /// [`ExpressTableError::VersionMismatch`] if slot 0 does not match
    /// [`EXPRESS_C_IF_VERSION`].
    pub const fn load(words: &'a [u32]) -> Result<Self, ExpressTableError> {
        let Some(&version) = words.first() else {
            return Err(ExpressTableError::Empty);
        };
        if version != EXPRESS_C_IF_VERSION {
            return Err(ExpressTableError::VersionMismatch {
                expected: EXPRESS_C_IF_VERSION,
                found: version,
            });
        }
        Ok(Self { words })
    }

    /// Return the validated interface version.
    #[must_use]
    pub const fn version(self) -> u32 {
        match self.words.first() {
            Some(&version) => version,
            None => 0,
        }
    }

    /// Return the number of words exposed by this firmware table.
    #[must_use]
    pub const fn len(self) -> usize {
        self.words.len()
    }

    /// Return whether the firmware exposed no table words.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.words.is_empty()
    }

    /// Return a raw word when the firmware exposes that appended slot.
    #[must_use]
    pub fn word(self, index: usize) -> Option<ExpressWord> {
        self.words.get(index).map(|word| ExpressWord::new(*word))
    }

    /// Return a raw word from a named Express slot.
    #[must_use]
    pub fn word_at(self, slot: ExpressSlot) -> Option<ExpressWord> {
        self.word(slot.index())
    }

    /// Return a non-null function address without converting it to a host
    /// pointer or making a call through an unverified ABI.
    #[must_use]
    pub fn function_address(self, index: usize) -> Option<ExpressAddress> {
        if express_slot_kind(index) != Some(ExpressSlotKind::Function) {
            return None;
        }
        self.words.get(index).copied().and_then(ExpressAddress::new)
    }

    /// Return a named Express function slot when firmware exposes it and it is
    /// non-null.
    #[must_use]
    pub fn function_address_at(self, slot: ExpressSlot) -> Option<ExpressAddress> {
        self.function_address(slot.index())
    }

    /// Return whether all slots in the pinned v1 table are present.
    #[must_use]
    pub const fn is_complete(self) -> bool {
        self.words.len() >= EXPRESS_IF_SLOT_COUNT
    }
}

/// Error returned before any Express table slot is used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExpressTableError {
    /// The firmware did not provide the version slot.
    Empty,
    /// The breaking interface version is not supported by this crate.
    VersionMismatch {
        /// Version expected by this table loader.
        expected: u32,
        /// Version found in the firmware table.
        found: u32,
    },
}

impl core::fmt::Display for ExpressTableError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Empty => formatter.write_str("Express interface table is empty"),
            Self::VersionMismatch { expected, found } => write!(
                formatter,
                "Express interface table version mismatch: expected {expected}, found {found}"
            ),
        }
    }
}

impl core::error::Error for ExpressTableError {}
