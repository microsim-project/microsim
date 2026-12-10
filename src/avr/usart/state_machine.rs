//! USART behaviour as explicit state machines.
//!
//! Each engine is an enum saying where it is and when it next has something
//! to do. `run` steps whichever engine is due until neither is.

use super::{Regs, Usart, write_register};
use crate::avr::Fault;
use crate::sim::net::{Drive, DriverId, Level, NetId};
use crate::sim::task::Cx;

enum Tx {
    /// Nothing in the shifter. A byte in the buffer starts at the next tick
    /// of the bit clock.
    Idle,
    /// Sending. At cycle `at` the next step is due: steps 0 to 7 put out a
    /// data bit, step 8 the stop bit, step 9 is the end of the frame.
    Shifting { byte: u8, step: u8, at: u64 },
}

enum Rx {
    /// Waiting for a falling edge.
    Idle,
    /// A falling edge was seen; the start bit is decided at `at`.
    Start { first_sample: u64, at: u64 },
    /// The start bit was good; the frame is complete at `at`.
    Frame { first_sample: u64, at: u64 },
}

pub struct StateMachineUsart {
    regs: Regs,
    tx: Tx,
    rx: Rx,
    txd: DriverId,
    rxd: NetId,
}

impl StateMachineUsart {
    pub fn new(txd: DriverId, rxd: NetId) -> Self {
        StateMachineUsart { regs: Regs::default(), tx: Tx::Idle, rx: Rx::Idle, txd, rxd }
    }

    /// When the transmitter next has something to do.
    fn tx_due(&self) -> Option<u64> {
        match self.tx {
            Tx::Idle if self.regs.tx_buffer.is_some() => Some(self.regs.bit_tick_after(self.regs.tx_written_at)),
            Tx::Idle => None,
            Tx::Shifting { at, .. } => Some(at),
        }
    }

    fn rx_due(&self) -> Option<u64> {
        match self.rx {
            Rx::Idle => None,
            Rx::Start { at, .. } | Rx::Frame { at, .. } => Some(at),
        }
    }

    /// Start sending the byte in the buffer, with its start bit at `cycle`.
    fn start_frame(&mut self, cycle: u64, cx: &mut Cx) {
        let byte = self.regs.take_tx_byte(cycle);
        cx.nets.drive(self.txd, Drive::Low, cx.clock.time_of_edge(cycle));
        self.tx = Tx::Shifting { byte, step: 0, at: cycle + self.regs.bit_cycles() };
    }

    fn step_tx(&mut self, cycle: u64, cx: &mut Cx) {
        let time = cx.clock.time_of_edge(cycle);
        match self.tx {
            Tx::Idle => self.start_frame(cycle, cx),
            Tx::Shifting { byte, step, .. } => {
                let next = cycle + self.regs.bit_cycles();
                match step {
                    0..=7 => {
                        let drive = if byte >> step & 1 != 0 { Drive::High } else { Drive::Low };
                        cx.nets.drive(self.txd, drive, time);
                        self.tx = Tx::Shifting { byte, step: step + 1, at: next };
                    }
                    8 => {
                        cx.nets.drive(self.txd, Drive::High, time);
                        self.tx = Tx::Shifting { byte, step: 9, at: next };
                    }
                    _ => {
                        if self.regs.tx_buffer.is_some() {
                            self.start_frame(cycle, cx);
                        } else {
                            self.regs.transmit_complete(cycle);
                            self.tx = Tx::Idle;
                        }
                    }
                }
            }
        }
    }

    fn step_rx(&mut self, cycle: u64, cx: &mut Cx) {
        match self.rx {
            Rx::Idle => {}
            Rx::Start { first_sample, .. } => {
                let start_bit_is_high = self.regs.vote(first_sample, 0, cx.nets, cx.clock, self.rxd);
                self.rx = if start_bit_is_high {
                    Rx::Idle
                } else {
                    Rx::Frame { first_sample, at: self.regs.bit_decided_at(first_sample, 9) }
                };
            }
            Rx::Frame { first_sample, .. } => {
                let (byte, frame_error) = self.regs.frame(first_sample, cx.nets, cx.clock, self.rxd);
                self.regs.receive(byte, frame_error, cycle);
                self.rx = Rx::Idle;
            }
        }
    }
}

impl Usart for StateMachineUsart {
    fn read(&mut self, addr: u16, _: &mut Cx) -> u8 {
        self.regs.read(addr)
    }

    fn write(&mut self, addr: u16, value: u8, cx: &mut Cx) -> Result<(), Fault> {
        write_register(&mut self.regs, addr, value, self.txd, cx)
    }

    fn run(&mut self, cx: &mut Cx) {
        loop {
            let tx = self.tx_due().filter(|&at| at <= cx.cycle);
            let rx = self.rx_due().filter(|&at| at <= cx.cycle);
            match (tx, rx) {
                (Some(tx), Some(rx)) if rx < tx => self.step_rx(rx, cx),
                (Some(tx), _) => self.step_tx(tx, cx),
                (None, Some(rx)) => self.step_rx(rx, cx),
                (None, None) => return,
            }
        }
    }

    fn rx_changed(&mut self, cx: &mut Cx) {
        let falling = cx.nets.level(self.rxd) == Level::Low;
        if matches!(self.rx, Rx::Idle) && self.regs.rx_enabled() && falling {
            let first_sample = self.regs.first_sample(cx.nets, cx.clock, self.rxd);
            self.rx = Rx::Start { first_sample, at: self.regs.bit_decided_at(first_sample, 0) };
        }
    }

    fn next_wake(&self, cycle: u64) -> Option<u64> {
        [self.tx_due(), self.rx_due(), self.regs.next_interrupt_change(cycle)].into_iter().flatten().min()
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        self.regs.interrupts(cycle)
    }

    fn acknowledge(&mut self, vector: u32) {
        self.regs.acknowledge(vector);
    }

    fn pins_taken(&self) -> (bool, bool) {
        (self.regs.tx_enabled(), self.regs.rx_enabled())
    }
}
