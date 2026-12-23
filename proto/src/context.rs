//! What a protocol needs of the task or the peripheral that it runs in.

use std::future::{Future, poll_fn};
use std::pin::pin;
use std::task::Poll;

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId, Nets};
use microsim_core::sim::{TaskCx, Time, first};
use microsim_core::{ComponentFault, Finding, PeripheralFault};

/// A handle to the simulation for a protocol that runs as a task, with a
/// [`TaskCx`], or inside a chip's `async` peripheral, with its [`Cx`].
///
/// It counts in [`Time`]. In a peripheral, a wait for a time ends at the first
/// edge of the peripheral's clock at or after it. One in an oscillator of its
/// own also runs when a net it waits for changes, between two edges, and
/// [`Context::now`] is the time of the change then.
///
/// Like the handles it stands for, it only works while the code it was given to
/// runs.
pub trait Context: Copy + Send + Sync {
    /// The time being processed.
    fn now(&self) -> Time;

    /// Look at the nets.
    fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T;

    fn level(&self, net: NetId) -> Level {
        self.nets(|nets| nets.level(net))
    }

    /// Change a driver at [`Context::now`]. Nothing sees the change before the
    /// next wait.
    fn drive(&self, driver: DriverId, drive: Drive);

    /// Report something probably wrong. See [`microsim_core::finding`].
    fn report(&self, finding: Finding<()>);

    /// Stop the run, as what `what` names is not modelled.
    fn unmodelled(&self, what: &'static str);

    /// Wait until the given time. Returns at once if it has passed.
    fn until(&self, time: Time) -> impl Future<Output = ()> + Send;

    /// Wait for a span of time.
    fn delay(&self, span: Time) -> impl Future<Output = ()> + Send {
        self.until(self.now() + span)
    }

    /// Wait for the net's level to change, counting from this call.
    fn changed(&self, net: NetId) -> impl Future<Output = ()> + Send;

    /// Run `future`, but give up after `span`. Returns `None` if it did not
    /// finish in time. If both are ready in the same poll, `future` wins.
    fn within<F>(&self, span: Time, future: F) -> impl Future<Output = Option<F::Output>> + Send
    where
        F: Future + Send,
    {
        let deadline = self.delay(span);
        async move {
            let (mut future, mut deadline) = (pin!(future), pin!(deadline));
            poll_fn(|context| match future.as_mut().poll(context) {
                Poll::Ready(output) => Poll::Ready(Some(output)),
                Poll::Pending => deadline.as_mut().poll(context).map(|()| None),
            })
            .await
        }
    }
}

impl Context for TaskCx {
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

    fn until(&self, time: Time) -> impl Future<Output = ()> + Send {
        TaskCx::until(self, time)
    }

    fn changed(&self, net: NetId) -> impl Future<Output = ()> + Send {
        TaskCx::changed(self, net)
    }
}

impl<R> Context for Cx<R> {
    fn now(&self) -> Time {
        self.access(|_, bus| bus.moment())
    }

    fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T {
        Cx::nets(self, |nets, _| read(nets))
    }

    fn drive(&self, driver: DriverId, drive: Drive) {
        self.pass_on(driver, drive);
    }

    fn report(&self, finding: Finding<()>) {
        Cx::report(self, finding);
    }

    fn unmodelled(&self, what: &'static str) {
        self.fault(PeripheralFault::Unmodelled { what });
    }

    async fn until(&self, time: Time) {
        while Context::now(self) < time {
            // A change of the clock moves its edges, so that the edge is found
            // again then.
            let edge = Cx::nets(self, |_, clock| clock.edge_at_or_after(time));
            let (which, ()) = first([Cx::until(self, edge), self.clock_changed()]).await;
            if which == 0 {
                // A function that runs between edges sees the edge before it
                // comes.
                self.edge().await;
            }
        }
    }

    fn changed(&self, net: NetId) -> impl Future<Output = ()> + Send {
        Cx::changed(self, net)
    }
}
