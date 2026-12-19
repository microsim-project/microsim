//! Async code that runs either as a task of the simulation or inside a
//! chip's peripheral.
//!
//! A task's [`TaskCx`] counts time in [`Time`], and an async peripheral's
//! [`Cx`](crate::peripheral::task::Cx) in cycles of its chip's clock.
//! [`AsyncCx`] is what the two have in common, counted in [`Time`], so that
//! a part of a bus, such as a USB transceiver, is written once and runs in
//! either.
//!
//! Inside a peripheral, time moves on at the edges of the chip's clock.
//! [`AsyncCx::now`] is the time of the edge being processed, and a wait for
//! a time ends at the first edge at or after it.

use std::future::Future;
use std::pin::pin;

use futures_util::future::{Either, select};

use super::net::{Drive, DriverId, Level, NetId, Nets};
use super::{TaskCx, Time};
use crate::ComponentFault;
use crate::finding::Finding;

/// A handle to the simulation for `async` code that may run as a task or
/// inside a peripheral. It is `Copy`: pass it around freely.
///
/// Like the handles it stands for, it only works while the code it was
/// given to runs.
pub trait AsyncCx: Copy + Send + Sync {
    /// The instant being processed.
    fn now(&self) -> Time;

    /// Look at the nets.
    fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T;

    fn level(&self, net: NetId) -> Level {
        self.nets(|nets| nets.level(net))
    }

    /// Change a driver at [`AsyncCx::now`]. Nothing sees the change before
    /// the next wait.
    fn drive(&self, driver: DriverId, drive: Drive);

    /// Report something probably wrong. See [`crate::finding`].
    fn report(&self, finding: Finding<()>);

    /// Stop the run, as what `what` names is not modelled.
    fn unmodelled(&self, what: &'static str);

    /// Stop the run, as the datasheet leaves what `what` names undefined.
    fn undefined(&self, what: &'static str);

    /// Wait until the given time. Returns at once if it has passed.
    fn until(&self, time: Time) -> impl Future<Output = ()> + Send;

    /// Wait for a span of time.
    fn delay(&self, span: Time) -> impl Future<Output = ()> + Send {
        self.until(self.now() + span)
    }

    /// Wait for the net's level to change, counting from this call.
    fn changed(&self, net: NetId) -> impl Future<Output = ()> + Send;

    /// Run `future`, but give up after `span`. Returns `None` if it did
    /// not finish in time. If both are ready in the same poll, `future`
    /// wins.
    fn within<F>(&self, span: Time, future: F) -> impl Future<Output = Option<F::Output>> + Send
    where
        F: Future + Send,
    {
        let deadline = self.delay(span);
        async move {
            match select(pin!(future), pin!(deadline)).await {
                Either::Left((output, _)) => Some(output),
                Either::Right(((), _)) => None,
            }
        }
    }
}

impl AsyncCx for TaskCx {
    fn now(&self) -> Time {
        TaskCx::now(self)
    }

    fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T {
        TaskCx::nets(self, read)
    }

    fn drive(&self, driver: DriverId, drive: Drive) {
        TaskCx::drive(self, driver, drive);
    }

    fn report(&self, finding: Finding<()>) {
        TaskCx::report(self, finding);
    }

    fn unmodelled(&self, what: &'static str) {
        self.fault(ComponentFault::Unmodelled { what });
    }

    fn undefined(&self, what: &'static str) {
        self.fault(ComponentFault::Undefined { what });
    }

    fn until(&self, time: Time) -> impl Future<Output = ()> + Send {
        TaskCx::until(self, time)
    }

    fn changed(&self, net: NetId) -> impl Future<Output = ()> + Send {
        TaskCx::changed(self, net)
    }
}

#[cfg(test)]
mod tests;
