//! An interrupt that a signal inside the chip requests while it is high.
//!
//! A peripheral requests 64 lines at most, from the one that
//! [`lines_place`](microsim_core::peripheral::Peripherals::lines_place) gives
//! it. One with an interrupt beyond them drives a signal, which a peripheral
//! without registers follows.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::net::{Level, NetId};

use crate::Context;

struct SignalInterrupt {
    signal: NetId,
    high: bool,
    waker: Option<Waker>,
}

/// Add a peripheral `name`, which requests the interrupt `irq` while `signal`
/// is high.
pub fn add(name: &str, signal: NetId, irq: u32, cx: &mut Context) {
    let id = cx.builder.unmapped(name, SignalInterrupt { signal, high: false, waker: None });
    cx.builder.lines_place(id, irq);
}

impl MemoryMapped for SignalInterrupt {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("it has no registers")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("it has no registers")
    }
}

impl Peripheral for SignalInterrupt {
    fn poll(&mut self, cx: &mut BusCx) {
        self.high = cx.nets.level(self.signal) == Level::High;
        if let Some(waker) = &self.waker {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Net(self.signal)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Net(self.signal), waker.clone()));
        }
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.high)
    }

    fn waker_set(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.high = false;
        Ok(())
    }
}
