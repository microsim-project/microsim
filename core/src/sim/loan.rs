//! Lending a reference to code that cannot hold one.
//!
//! The futures of tasks are stored away between runs and outlive every
//! borrow of the simulation, so they cannot keep a `&Nets`. Whoever runs
//! them lends it through a [`Loan`] instead, for the duration of the run.

use std::cell::Cell;
use std::ptr;

pub struct Loan<T: 'static> {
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

    /// Use what is lent. Panics with `otherwise` when nothing is.
    pub fn with<R>(&self, otherwise: &str, read: impl FnOnce(&T) -> R) -> R {
        let lent = self.lent.get();
        assert!(!lent.is_null(), "{otherwise}");
        // SAFETY: the pointer is non-null only during `lend`, which holds a
        // shared borrow of the value for all of that time and clears the
        // pointer before it returns or unwinds. `read` must accept a
        // reference of any lifetime, so it cannot keep it or anything
        // borrowed from it, and `R` is chosen by the caller before that
        // lifetime exists.
        read(unsafe { &*lent })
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
            loan.with("not lent", |_| ())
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
            loan.with("not lent", |_| ())
        }));
        assert!(after.is_err());
        // And it can be lent again.
        assert_eq!(loan.lend(&value, || loan.with("not lent", |lent| lent.len())), 4);
    }
}
