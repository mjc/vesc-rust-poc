use vescpkg_rs_sys::LbmValue;

use super::{FromLispValue, LispCtx, LispValue};

/// Typed `LispBM` extension callback arguments.
#[derive(Clone, Copy)]
pub struct LispArgs<'a> {
    values: &'a [LbmValue],
}

impl LispArgs<'static> {
    /// Construct an empty extension argument list for tests.
    #[cfg(any(test, feature = "test-support"))]
    #[must_use]
    pub const fn empty() -> Self {
        Self { values: &[] }
    }
}

impl LispArgs<'_> {
    /// Construct extension arguments from encoded values in host tests.
    #[cfg(feature = "test-support")]
    #[must_use]
    pub fn from_values(values: &[LispValue]) -> LispArgs<'_> {
        // SAFETY: `LispValue` is transparent over `LbmValue`, so the slice has
        // identical element layout and retains the caller's lifetime.
        let values = unsafe {
            core::slice::from_raw_parts(values.as_ptr().cast::<LbmValue>(), values.len())
        };
        LispArgs { values }
    }

    pub(super) fn from_raw(args: *mut u32, arg_count: u32) -> Option<Self> {
        let len = usize::try_from(arg_count).ok()?;
        if len == 0 {
            return Some(Self { values: &[] });
        }
        // SAFETY: this constructor forwards its pointer and length contract to
        // the slice conversion helper.
        unsafe { crate::firmware::lbm_args(args, arg_count).map(|values| Self { values }) }
    }

    /// Borrow the callback-scoped `LispBM` extension context.
    #[must_use]
    pub const fn ctx(&self) -> LispCtx<'_> {
        LispCtx::new()
    }

    /// Return the number of arguments supplied by `LispBM`.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.values.len()
    }

    /// Return whether `LispBM` supplied no arguments.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// Iterate over borrowed arguments as typed value handles.
    pub fn iter(&self) -> impl Iterator<Item = LispValue> + '_ {
        self.values.iter().copied().map(LispValue::from_raw)
    }

    /// Return one argument by position.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<LispValue> {
        self.values.get(index).copied().map(LispValue::from_raw)
    }

    /// Extract all arguments as a typed tuple (or `()`), requiring exact arity.
    #[must_use]
    pub fn extract<T: FromLispArgs>(self) -> Option<T> {
        T::from_lisp_args(self)
    }

    /// Extract the leading arguments as a typed tuple, ignoring trailing extras.
    #[must_use]
    pub fn extract_prefix<T: FromLispArgs>(self) -> Option<T> {
        T::from_lisp_args_prefix(self)
    }
}

/// Extract typed positional arguments from [`LispArgs`].
pub trait FromLispArgs: Sized {
    /// Decode `Self` from `args`, requiring an exact argument count match.
    #[must_use]
    fn from_lisp_args(args: LispArgs<'_>) -> Option<Self>;

    /// Decode `Self` from the leading arguments of `args`, ignoring trailing extras.
    #[must_use]
    fn from_lisp_args_prefix(args: LispArgs<'_>) -> Option<Self>;
}

impl FromLispArgs for () {
    fn from_lisp_args(args: LispArgs<'_>) -> Option<Self> {
        args.is_empty().then_some(())
    }

    fn from_lisp_args_prefix(_args: LispArgs<'_>) -> Option<Self> {
        Some(())
    }
}

macro_rules! impl_from_lisp_args_tuple {
    ($count:expr; $($name:ident : $ty:ident),+ $(,)?) => {
        impl<$($ty: FromLispValue),+> FromLispArgs for ($($ty,)+) {
            fn from_lisp_args(args: LispArgs<'_>) -> Option<Self> {
                if args.len() != $count {
                    return None;
                }
                Self::from_lisp_args_prefix(args)
            }

            fn from_lisp_args_prefix(args: LispArgs<'_>) -> Option<Self> {
                let [$($name,)+ ..] = args.values else {
                    return None;
                };
                Some((
                    $($ty::from_lisp_value(LispValue::from_raw(*$name))?,)+
                ))
            }
        }
    };
}

impl_from_lisp_args_tuple!(1; a0: T0);
impl_from_lisp_args_tuple!(2; a0: T0, a1: T1);
impl_from_lisp_args_tuple!(3; a0: T0, a1: T1, a2: T2);
impl_from_lisp_args_tuple!(4; a0: T0, a1: T1, a2: T2, a3: T3);
impl_from_lisp_args_tuple!(5; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4);
impl_from_lisp_args_tuple!(6; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4, a5: T5);
impl_from_lisp_args_tuple!(7; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4, a5: T5, a6: T6);
impl_from_lisp_args_tuple!(8; a0: T0, a1: T1, a2: T2, a3: T3, a4: T4, a5: T5, a6: T6, a7: T7);
