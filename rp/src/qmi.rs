//! The RP2350's QSPI memory interface, the QMI, which reads the external flash:
//! RP2350 datasheet section 12.14.
//!
//! It reads the flash in two ways. For an access to the address windows of the
//! external memory that the cache cannot answer (see [`window`]), it sends the
//! command that M0_RFMT and M0_RCMD set up, with the address translated by
//! ATRANS0 to ATRANS3. In direct mode the firmware exchanges bytes with the
//! flash through two FIFOs, and an access to the windows is a bus error. An
//! `async` function, [`run::run`], does both on the pins.
//!
//! Where the datasheet leaves something open:
//!
//! - It "uses DDR input/output registers to enable a resolution of one half
//!   system clock cycle". The model drives the pins at whole cycles. With an
//!   odd divisor the serial clock rises half a cycle late, and falls on time.
//!   What is sampled is what was on the pins at the right half cycle.
//! - The processor gets its data at the end of the last period of the serial
//!   clock, and a miss of the cache reads all of its line first.
//!
//! Not modelled, and faults: writes to the external memory, the second chip
//! select, double transfer rate, a serial clock as fast as the system clock,
//! and RXDELAY of more than half a period of the serial clock.
// TODO: check on hardware how long after the last sample the processor gets its
// data, and whether a miss answers before it has the whole line.

use std::collections::VecDeque;

use microsim_core::finding::Finding;
use microsim_core::peripheral::{BusCx, Reset};

use crate::bus::{Block, Modelled, Refused};

pub(crate) mod ctrl;
pub(crate) mod run;
pub(crate) mod window;

const DIRECT_CSR: u32 = 0x00;
const DIRECT_TX: u32 = 0x04;
const DIRECT_RX: u32 = 0x08;
/// The registers of window 0, and then those of window 1.
const M0_TIMING: u32 = 0x0C;
const M1_WCMD: u32 = 0x30;
const ATRANS0: u32 = 0x34;
const ATRANS7: u32 = 0x50;

/// DIRECT_CSR's bits (table 1403).
mod csr {
    pub const EN: u32 = 1 << 0;
    pub const BUSY: u32 = 1 << 1;
    pub const ASSERT_CS0N: u32 = 1 << 2;
    pub const ASSERT_CS1N: u32 = 1 << 3;
    pub const AUTO_CS0N: u32 = 1 << 6;
    pub const AUTO_CS1N: u32 = 1 << 7;
    pub const TXFULL: u32 = 1 << 10;
    pub const TXEMPTY: u32 = 1 << 11;
    pub const TXLEVEL: u32 = 12;
    pub const RXEMPTY: u32 = 1 << 16;
    pub const RXFULL: u32 = 1 << 17;
    pub const RXLEVEL: u32 = 18;
    pub const CLKDIV: u32 = 22;
    pub const RXDELAY: u32 = 30;
    /// Those that hold what is written.
    pub const HELD: u32 = EN | ASSERT_CS0N | AUTO_CS0N | 0xFF << CLKDIV | 3 << RXDELAY;
    pub const RESET: u32 = 6 << CLKDIV;
}

/// DIRECT_TX's bits above the data (table 1404).
mod tx {
    pub const IWIDTH: u32 = 16;
    pub const DWIDTH: u32 = 1 << 18;
    pub const OE: u32 = 1 << 19;
    pub const NOPUSH: u32 = 1 << 20;
    pub const HELD: u32 = 0x1F_FFFF;
}

/// The bits of M0_RFMT (table 1407).
mod rfmt {
    pub const PREFIX_WIDTH: u32 = 0;
    pub const ADDR_WIDTH: u32 = 2;
    pub const SUFFIX_WIDTH: u32 = 4;
    pub const DUMMY_WIDTH: u32 = 6;
    pub const DATA_WIDTH: u32 = 8;
    pub const PREFIX: u32 = 1 << 12;
    /// In units of 4 bits. "Only values of 0 and 8 bits are supported."
    pub const SUFFIX_LEN: u32 = 14;
    pub const DUMMY_LEN: u32 = 16;
    pub const DTR: u32 = 1 << 28;
    pub const HELD: u32 = DTR | 7 << DUMMY_LEN | 3 << SUFFIX_LEN | PREFIX | 0x3FF;
}

/// The bits of M0_TIMING that are not reserved (table 1406).
const TIMING_HELD: u32 = 0xF3FF_F7FF;
/// Those of M0_RCMD and M0_WCMD, SUFFIX and PREFIX (table 1408).
const COMMAND_HELD: u32 = 0xFFFF;
/// Those of ATRANS0, SIZE and BASE (table 1416).
const ATRANS_HELD: u32 = 0x07FF_0FFF;

/// What a window's registers are after reset: TIMING, RFMT, RCMD, WFMT and WCMD
/// (tables 1406 to 1410).
const WINDOW_RESET: [u32; 5] = [0x4000_0004, 0x1000, 0xA003, 0x1000, 0xA002];

/// How many records each FIFO of the direct mode holds: figure 133 has "4 x
/// 21b" and "4 x 16b".
const DEPTH: usize = 4;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    // Its flags are those of a chip at rest, where table 1403 has 0.
    Modelled { name: "DIRECT_CSR", offset: DIRECT_CSR, reset: None },
    Modelled { name: "DIRECT_TX", offset: DIRECT_TX, reset: None },
    Modelled { name: "DIRECT_RX", offset: DIRECT_RX, reset: None },
    Modelled { name: "M0_TIMING", offset: 0x0C, reset: Some(WINDOW_RESET[0]) },
    Modelled { name: "M0_RFMT", offset: 0x10, reset: Some(WINDOW_RESET[1]) },
    Modelled { name: "M0_RCMD", offset: 0x14, reset: Some(WINDOW_RESET[2]) },
    Modelled { name: "M0_WFMT", offset: 0x18, reset: Some(WINDOW_RESET[3]) },
    Modelled { name: "M0_WCMD", offset: 0x1C, reset: Some(WINDOW_RESET[4]) },
    Modelled { name: "M1_TIMING", offset: 0x20, reset: Some(WINDOW_RESET[0]) },
    Modelled { name: "M1_RFMT", offset: 0x24, reset: Some(WINDOW_RESET[1]) },
    Modelled { name: "M1_RCMD", offset: 0x28, reset: Some(WINDOW_RESET[2]) },
    Modelled { name: "M1_WFMT", offset: 0x2C, reset: Some(WINDOW_RESET[3]) },
    Modelled { name: "M1_WCMD", offset: 0x30, reset: Some(WINDOW_RESET[4]) },
    Modelled { name: "ATRANS0", offset: 0x34, reset: Some(0x0400_0000) },
    Modelled { name: "ATRANS1", offset: 0x38, reset: Some(0x0400_0400) },
    Modelled { name: "ATRANS2", offset: 0x3C, reset: Some(0x0400_0800) },
    Modelled { name: "ATRANS3", offset: 0x40, reset: Some(0x0400_0C00) },
    Modelled { name: "ATRANS4", offset: 0x44, reset: Some(0x0400_0000) },
    Modelled { name: "ATRANS5", offset: 0x48, reset: Some(0x0400_0400) },
    Modelled { name: "ATRANS6", offset: 0x4C, reset: Some(0x0400_0800) },
    Modelled { name: "ATRANS7", offset: 0x50, reset: Some(0x0400_0C00) },
];

const CS1: &str = "the QMI's second chip select";

/// How fast the serial clock runs, and when the data is sampled.
#[derive(Clone, Copy, Debug)]
struct Pace {
    /// The period of the serial clock, in cycles of the system clock.
    period: u64,
    /// How long after the rising edge of the serial clock the data is sampled,
    /// in halves of a cycle of the system clock.
    delay: u64,
}

impl Pace {
    /// The pace that CLKDIV and RXDELAY give, if it has a model. "Divisors
    /// 1..255 are encoded directly, and a divisor of 256 is encoded with a
    /// value of CLKDIV=0."
    fn new(clkdiv: u32, rxdelay: u32) -> Result<Pace, Refused> {
        let period = if clkdiv == 0 { 256 } else { u64::from(clkdiv) };
        let delay = u64::from(rxdelay);
        if period == 1 {
            return Err(Refused::Unmodelled("a serial clock as fast as the system clock"));
        }
        // A sample after the falling edge relies on how long the flash takes to
        // change its data.
        if delay > period {
            let what = "an RXDELAY of more than half a period of the serial clock";
            return Err(Refused::Unmodelled(what));
        }
        Ok(Pace { period, delay })
    }

    /// The pace of the direct mode.
    fn direct(csr: u32) -> Result<Pace, Refused> {
        Pace::new(csr >> csr::CLKDIV & 0xFF, csr >> csr::RXDELAY)
    }

    /// The pace of a window, by its TIMING register.
    fn of_window(timing: u32) -> Result<Pace, Refused> {
        Pace::new(timing & 0xFF, timing >> 8 & 7)
    }

    /// "half an SCK clock period (rounded up for odd SCK divisors)".
    fn half(self) -> u64 {
        self.period.div_ceil(2)
    }
}

/// The registers of the QMI, but for what the windows' accesses ask of it.
#[derive(Clone)]
pub(crate) struct Qmi {
    csr: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    /// The TIMING, RFMT, RCMD, WFMT and WCMD of each window.
    windows: [[u32; 5]; 2],
    atrans: [u32; 8],
    /// A record of the direct mode is on the pins, or was less than half a
    /// period of the serial clock ago.
    shifting: bool,
    /// The chip select is low for an access to the window.
    selected: bool,
}

impl Default for Qmi {
    /// As after reset.
    fn default() -> Qmi {
        let atrans = std::array::from_fn(|pane| 0x0400_0000 | (pane as u32 % 4) << 10);
        Qmi {
            csr: csr::RESET,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            windows: [WINDOW_RESET; 2],
            atrans,
            shifting: false,
            selected: false,
        }
    }
}

impl Qmi {
    fn is_direct(&self) -> bool {
        self.csr & csr::EN != 0
    }

    /// Whether "data is currently being shifted in/out (or would be if the
    /// interface were not stalled on the RX FIFO)" in direct mode.
    fn is_shifting(&self) -> bool {
        self.shifting || self.is_direct() && !self.tx.is_empty()
    }

    /// Whether the chip select of window 0 is low.
    fn selects(&self) -> bool {
        self.selected
            || self.csr & csr::ASSERT_CS0N != 0
            || self.csr & csr::AUTO_CS0N != 0 && self.is_shifting()
    }

    /// The next record of the direct mode to send. "the interface will not
    /// begin a new serial frame when the DIRECT_TX FIFO is empty or the
    /// DIRECT_RX FIFO is full."
    fn record_take(&mut self) -> Option<u32> {
        if !self.is_direct() || self.rx.len() == DEPTH {
            return None;
        }
        self.tx.pop_front()
    }

    /// The physical address of `address`, an offset into the lower half of the
    /// external memory's space, or None where ATRANS maps nothing.
    ///
    /// Table 1416: "firstly bits 23:22 (the two MSBs) are masked to zero, and
    /// then BASE is added to bits 23:12 (the upper 12 bits) to form the
    /// physical address. Translation wraps on a 16 MiB boundary." It has
    /// "Offsets greater than SIZE return a bus error", and section 12.14.4 that
    /// of a SIZE of 0 "no address within this virtual address pane is
    /// accessible". The offset SIZE is so the first that is not.
    fn translate(&self, address: u32) -> Option<u32> {
        let atrans = self.atrans[(address >> 22) as usize % self.atrans.len()];
        let offset = address & 0x3F_FFFF;
        if offset >> 12 >= atrans >> 16 {
            return None;
        }
        Some((offset + ((atrans & 0xFFF) << 12)) & 0xFF_FFFF)
    }

    fn csr_read(&self) -> u32 {
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        let (tx, rx) = (self.tx.len(), self.rx.len());
        self.csr
            | flag(self.is_shifting() || self.is_direct() && self.selected, csr::BUSY)
            | flag(tx == DEPTH, csr::TXFULL)
            | flag(tx == 0, csr::TXEMPTY)
            | (tx as u32) << csr::TXLEVEL
            | flag(rx == 0, csr::RXEMPTY)
            | flag(rx == DEPTH, csr::RXFULL)
            | (rx as u32) << csr::RXLEVEL
    }

    fn csr_write(&mut self, value: u32) -> Result<(), Refused> {
        if value & (csr::ASSERT_CS1N | csr::AUTO_CS1N) != 0 {
            return Err(Refused::Unmodelled(CS1));
        }
        if value & csr::EN == 0 && self.shifting {
            return Err(Refused::Unmodelled("leaving the direct mode while it is busy"));
        }
        Pace::direct(value)?;
        self.csr = value & csr::HELD;
        Ok(())
    }

    fn tx_push(&mut self, value: u32) -> Result<(), Refused> {
        if value >> tx::IWIDTH & 3 == 3 {
            return Err(Refused::Unmodelled("an IWIDTH of 3, which is none"));
        }
        // "If the processor tries to write more data, that data will be
        // ignored."
        if self.tx.len() < DEPTH {
            self.tx.push_back(value & tx::HELD);
        }
        Ok(())
    }

    /// Take a write of `value` to the register `register` of a window, in the
    /// order of [`WINDOW_RESET`].
    fn window_write(&mut self, window: usize, register: usize, value: u32) -> Result<(), Refused> {
        let held = match register {
            0 => {
                Pace::of_window(value)?;
                TIMING_HELD
            }
            1 | 3 => {
                let widths = [
                    rfmt::PREFIX_WIDTH,
                    rfmt::ADDR_WIDTH,
                    rfmt::SUFFIX_WIDTH,
                    rfmt::DUMMY_WIDTH,
                    rfmt::DATA_WIDTH,
                ];
                if widths.iter().any(|width| value >> width & 3 == 3) {
                    return Err(Refused::Unmodelled("a transfer width of 3, which is none"));
                }
                if value >> rfmt::SUFFIX_LEN & 1 != 0 {
                    return Err(Refused::Unmodelled("a suffix of 4 or 12 bits"));
                }
                if value & rfmt::DTR != 0 {
                    return Err(Refused::Unmodelled("double transfer rate"));
                }
                rfmt::HELD
            }
            _ => COMMAND_HELD,
        };
        self.windows[window][register] = value & held;
        Ok(())
    }
}

/// The window of the register at `offset`, and which of its five it is.
fn of_window(offset: u32) -> (usize, usize) {
    let index = (offset - M0_TIMING) as usize / 4;
    (index / 5, index % 5)
}

impl Block for Qmi {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            DIRECT_CSR => self.csr_read(),
            DIRECT_RX => match self.rx.pop_front() {
                // The interface may have waited for the room.
                Some(data) => {
                    cx.wake();
                    data
                }
                // "the FIFO state is not affected, but the value returned to
                // the processor is undefined."
                None => {
                    let by = "a read of the empty DIRECT_RX";
                    cx.report(Finding::undefined_register(cx.time(), by));
                    0
                }
            },
            M0_TIMING..=M1_WCMD => {
                let (window, register) = of_window(offset);
                self.windows[window][register]
            }
            ATRANS0..=ATRANS7 => self.atrans[(offset - ATRANS0) as usize / 4],
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        match offset {
            DIRECT_CSR => self.csr_write(value),
            DIRECT_TX => self.tx_push(value),
            M0_TIMING..=M1_WCMD => {
                let (window, register) = of_window(offset);
                self.window_write(window, register, value)
            }
            ATRANS0..=ATRANS7 => {
                self.atrans[(offset - ATRANS0) as usize / 4] = value & ATRANS_HELD;
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for it.
    fn reset(&mut self) {}

    fn chip_reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Qmi::default();
    }
}
