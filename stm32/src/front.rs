//! What stands in front of a peripheral's model and takes its accesses first.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};

/// Takes the accesses to a peripheral in place of its model, `inner`, and hands
/// on those that it lets through.
pub(crate) trait Filter: Send + 'static {
    fn read(
        &mut self,
        inner: &mut dyn Peripheral,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault>;

    fn write(
        &mut self,
        inner: &mut dyn Peripheral,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault>;

    /// RCC resets the peripheral alone, right before its model hears of it.
    fn reset_alone(&mut self, _: &mut BusCx) {}
}

/// A peripheral's model with a [`Filter`] in front of it.
pub(crate) struct Front<F> {
    pub inner: Box<dyn Peripheral>,
    pub filter: F,
}

impl<F: Filter> MemoryMapped for Front<F> {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.filter.read(&mut *self.inner, addr, size, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.filter.write(&mut *self.inner, addr, size, value, cx)
    }
}

/// Everything but the accesses goes to the model. The lint has every method be
/// here, as a default would answer for the model.
#[deny(clippy::missing_trait_methods)]
impl<F: Filter> Peripheral for Front<F> {
    fn poll(&mut self, cx: &mut BusCx) {
        self.inner.poll(cx);
    }

    fn polled_when_shared_changes(&self) -> bool {
        self.inner.polled_when_shared_changes()
    }

    fn runs_between_edges(&self) -> bool {
        self.inner.runs_between_edges()
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        self.inner.interrupts(cycle)
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        self.inner.interrupt_sources(line, cycle)
    }

    fn reads_interrupt_sources(&self) -> bool {
        self.inner.reads_interrupt_sources()
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        self.inner.acknowledge(vector, cx);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.inner.sleep(mode, cx)
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.inner.signal(signal, cx)
    }

    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.inner.reset_requested(cx)
    }

    fn waker_set(&mut self, waker: Waker) {
        self.inner.waker_set(waker);
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.inner.reset(cause, cx)
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.filter.reset_alone(cx);
        self.inner.reset_alone(cx)
    }
}
