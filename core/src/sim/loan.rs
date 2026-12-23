//! Lending a reference to code that cannot hold one.
//!
//! The futures of tasks are stored away between runs and outlive every
//! borrow of the simulation, so they cannot keep a `&Nets`. Whoever runs
//! them lends it through a [`Loan`] instead, for the duration of the run.
//! A [`LoanMut`] does the same for a mutable reference, as the futures of
//! async peripherals and of CPU cores need.

#![expect(unsafe_code, reason = "a loan is a pointer, valid only while it is lent")]

use std::cell::Cell;
use std::ptr;
use std::thread::LocalKey;

pub(crate) struct Loan<T: 'static> {
    /// What is lent for the duration of [`Loan::lend`]; null otherwise.
    lent: Cell<*const T>,
}

impl<T: 'static> Default for Loan<T> {
    fn default() -> Self {
        Loan { lent: Cell::new(ptr::null()) }
    }
}

impl<T: 'static> Loan<T> {
    /// Make `value` available through [`Loan::with`] while `run` executes.
    pub fn lend<R>(&self, value: &T, run: impl FnOnce() -> R) -> R {
        /// Takes the loan back, also when `run` panics.
        struct Reset<'a, T>(&'a Cell<*const T>);
        impl<T> Drop for Reset<'_, T> {
            fn drop(&mut self) {
                self.0.set(ptr::null());
            }
        }

        assert!(self.lent.get().is_null(), "already lent");
        self.lent.set(value);
        let _reset = Reset(&self.lent);
        run()
    }

    /// Whether something is lent right now.
    pub fn is_lent(&self) -> bool {
        !self.lent.get().is_null()
    }

    /// Use what is lent. Panics with `otherwise` when nothing is.
    pub fn with<R>(&self, otherwise: &str, read: impl FnOnce(&T) -> R) -> R {
        assert!(self.is_lent(), "{otherwise}");
        let lent = self.lent.get();
        // SAFETY: the pointer is non-null only during `lend`, which holds a
        // shared borrow of the value for all of that time and clears the
        // pointer before it returns or unwinds. `read` must accept a
        // reference of any lifetime, so it cannot keep it or anything
        // borrowed from it, and `R` is chosen by the caller before that
        // lifetime exists.
        read(unsafe { &*lent })
    }
}

/// What a [`LoanMut`] lends: whose it is, and the pointer.
type Lent = Option<(u64, *mut ())>;

/// A mutable reference lent through a thread-local, for code that cannot
/// hold one.
///
/// The pointer's type is erased, so the code that lends it and the code
/// that uses it must agree on it. An owner id says whose it is: code that
/// uses it names the owner it expects, which catches a mix-up between
/// owners of different types. A use takes the pointer out of the loan for
/// as long as it lasts, so a second use cannot alias it.
pub struct LoanMut {
    lent: Cell<Lent>,
}

impl Default for LoanMut {
    fn default() -> Self {
        Self::new()
    }
}

/// Puts back what was lent before when it drops, also when the code in
/// between panics. [`LoanMut::take`] returns one for what it took.
pub struct Taken {
    loan: &'static LocalKey<LoanMut>,
    lent: Lent,
}

impl Drop for Taken {
    #[inline]
    fn drop(&mut self) {
        self.loan.with(|loan| loan.lent.set(self.lent));
    }
}

impl LoanMut {
    pub const fn new() -> Self {
        LoanMut { lent: Cell::new(None) }
    }

    /// Lend `pointer`, as `owner`'s, while `run` executes. Whatever was
    /// lent before is lent again afterwards, also when `run` panics.
    ///
    /// The pointer must stay valid for the call, and nothing else may use
    /// what it points to while `run` executes.
    #[inline]
    pub fn lend<R>(
        loan: &'static LocalKey<LoanMut>,
        owner: u64,
        pointer: *mut (),
        run: impl FnOnce() -> R,
    ) -> R {
        let lent = loan.with(|loan| loan.lent.replace(Some((owner, pointer))));
        let _restore = Taken { loan, lent };
        run()
    }

    /// Whether `owner` has lent something that is not taken at the moment.
    pub fn is_lent_by(loan: &'static LocalKey<LoanMut>, owner: u64) -> bool {
        loan.with(|loan| matches!(loan.lent.get(), Some((lender, _)) if lender == owner))
    }

    /// Take what `owner` lent out of the loan, until the returned guard
    /// drops. Panics with `outside` if nothing is lent, or it is already
    /// taken, and with `elsewhere` if another owner lent it.
    ///
    /// Turning the pointer into a reference is up to the caller, who
    /// knows its type. The reference must not outlive the guard.
    #[inline]
    pub fn take(
        loan: &'static LocalKey<LoanMut>,
        owner: u64,
        outside: &str,
        elsewhere: &str,
    ) -> (*mut (), Taken) {
        let lent = loan.with(|loan| loan.lent.take());
        let taken = Taken { loan, lent };
        match lent {
            Some((lender, pointer)) if lender == owner => (pointer, taken),
            _ => refuse(lent, outside, elsewhere),
        }
    }
}

/// Why [`LoanMut::take`] cannot take what is lent. Apart from it, so that
/// a take stays small.
#[cold]
#[inline(never)]
fn refuse(lent: Lent, outside: &str, elsewhere: &str) -> ! {
    match lent {
        None => panic!("{outside}"),
        Some(_) => panic!("{elsewhere}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_loan_lasts_for_the_call_and_no_longer() {
        let loan = Loan::default();
        let value = vec![1, 2, 3];
        let sum =
            loan.lend(&value, || loan.with("not lent", |lent: &Vec<i32>| lent.iter().sum::<i32>()));
        assert_eq!(sum, 6);
        let after = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            loan.with("not lent", |_| ());
        }));
        assert!(after.is_err());
    }

    #[test]
    fn a_panic_ends_the_loan() {
        let loan = Loan::default();
        let value = String::from("lent");
        let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            loan.lend(&value, || panic!("failed"))
        }));
        assert!(run.is_err());
        let after = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            loan.with("not lent", |_| ());
        }));
        assert!(after.is_err());
        // And it can be lent again.
        assert_eq!(loan.lend(&value, || loan.with("not lent", String::len)), 4);
    }

    thread_local! {
        static LOAN: LoanMut = const { LoanMut::new() };
    }

    fn add_one(owner: u64) {
        let (pointer, _restore) = LoanMut::take(&LOAN, owner, "not lent", "not mine");
        // SAFETY: the tests lend a `u32`, and the guard lives longer.
        unsafe { *pointer.cast::<u32>() += 1 };
    }

    #[test]
    fn a_mutable_loan_lasts_for_the_call_and_no_longer() {
        let mut value = 1u32;
        LoanMut::lend(&LOAN, 7, (&raw mut value).cast(), || add_one(7));
        assert_eq!(value, 2);
        let after = std::panic::catch_unwind(|| add_one(7));
        assert!(after.is_err());
    }

    #[test]
    #[should_panic(expected = "not mine")]
    fn only_the_owner_can_take_a_mutable_loan() {
        let mut value = 1u32;
        LoanMut::lend(&LOAN, 7, (&raw mut value).cast(), || add_one(8));
    }

    #[test]
    #[should_panic(expected = "not lent")]
    fn a_mutable_loan_cannot_be_taken_twice() {
        let mut value = 1u32;
        LoanMut::lend(&LOAN, 7, (&raw mut value).cast(), || {
            let (_, _taken) = LoanMut::take(&LOAN, 7, "not lent", "not mine");
            add_one(7);
        });
    }

    #[test]
    fn lending_again_inside_a_loan_restores_the_first() {
        let (mut outer, mut inner) = (1u32, 10u32);
        LoanMut::lend(&LOAN, 1, (&raw mut outer).cast(), || {
            LoanMut::lend(&LOAN, 2, (&raw mut inner).cast(), || add_one(2));
            add_one(1);
        });
        assert_eq!((outer, inner), (2, 11));
    }
}
