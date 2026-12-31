//! The SSI, the serial interface to the flash chip: RP2040 datasheet
//! section 4.10. It is in the chip's description as XIP_SSI.
//!
//! The SSI is a master for the Motorola SPI format. A transfer starts
//! once the SSI is enabled, the slave is selected in SER, and the transmit
//! FIFO holds what the transfer needs. Two kinds of transfer have a model:
//!
//! - In the standard format, with one data line each way, "transmit and
//!   receive": what the boot ROM uses to read the second stage of the boot
//!   loader. The transfer ends when a frame is done and the FIFO is empty.
//! - In the quad format, with four data lines, "EEPROM read": what the second
//!   stage uses to put the flash in its continuous read. The SSI sends an
//!   instruction and an address as SPI_CTRLR0 says, each on one line or four,
//!   waits for a number of clocks with the data lines released, and then
//!   receives the frames that CTRLR1 asks for.
//!
//! An access to the XIP address window that its cache cannot answer is a
//! read in the quad format too, of one frame, with XIP_CMD and the
//! address of the access in place of what the transmit FIFO holds. See
//! [`crate::xip`].
//!
//! The registers are [`Ssi`]. An `async` function, [`shift`], shifts the
//! frames. Its outputs are nets inside the chip, which the pads pass on
//! to the pins that have the XIP function (see [`crate::pad`]): the clock,
//! the slave select, and the transmit data on SD0 to SD3. It samples the
//! receive data from the pads: SD1's in the standard format, and all four
//! in the quad format.
//! RX_SAMPLE_DLY moves the sampling later by cycles of the system clock,
//! up to half a period of the serial clock.
//!
//! Not modelled, and faults: the dual format, the other transfer modes
//! and combinations of mode and format, the TI and Microwire formats, the
//! slave select toggle, the loop-back test mode, double data rate,
//! interrupts and DMA.
//! The conditions that raise an interrupt are faults too: a write to the
//! full transmit FIFO, a read of the empty receive FIFO, and a frame
//! received while the receive FIFO is full. So is changing the set-up
//! while the SSI is enabled, as "the Synopsys SSI can not be reconfigured
//! at all without first disabling it" (section 2.8.1.3), and disabling it
//! during a transfer, which the datasheet does not describe.
// TODO: check on hardware what the SSI drives while it is idle. The model
// drives the clock at its inactive level and the slave select high, both
// always, and SD0 only during a transfer. The datasheet has sclk_out
// "held in an inactive state" outside a transfer, and "The slave select line is
// held high when the DW_apb_ssi is idle or disabled", and nothing on the output
// enables.
// TODO: check on hardware how long the slave select is low before the first
// clock edge. The model has half a clock period.
// TODO: check on hardware how long the slave select is high between two
// transfers, and between two reads for the XIP address window. The
// datasheet does not say. The model has a period of the serial clock at
// the least, which a Raspberry Pi Pico needs for its flash: at a system
// clock of 125 MHz and a BAUDR of 2, as its second stage sets, a period
// is 16 ns, and the W25Q16JV wants /CS high for 10 ns after a read
// (tSHSL1).
// TODO: the SSI samples the pads whatever function their pins have.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::xip::{Miss, Xip, lanes};

const CTRLR0: u32 = 0x000;
const CTRLR1: u32 = 0x004;
const SSIENR: u32 = 0x008;
const SER: u32 = 0x010;
const BAUDR: u32 = 0x014;
const TXFLR: u32 = 0x020;
const RXFLR: u32 = 0x024;
const SR: u32 = 0x028;
const ICR: u32 = 0x048;
const DR0: u32 = 0x060;
const RX_SAMPLE_DLY: u32 = 0x0F0;
const SPI_CTRLR0: u32 = 0x0F4;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRLR0", offset: CTRLR0, reset: Some(0) },
    Modelled { name: "CTRLR1", offset: CTRLR1, reset: Some(0) },
    Modelled { name: "SSIENR", offset: SSIENR, reset: Some(0) },
    Modelled { name: "SER", offset: SER, reset: Some(0) },
    Modelled { name: "BAUDR", offset: BAUDR, reset: Some(0) },
    Modelled { name: "TXFLR", offset: TXFLR, reset: Some(0) },
    Modelled { name: "RXFLR", offset: RXFLR, reset: Some(0) },
    Modelled { name: "SR", offset: SR, reset: None },
    Modelled { name: "ICR", offset: ICR, reset: Some(0) },
    Modelled { name: "DR0", offset: DR0, reset: None },
    Modelled { name: "RX_SAMPLE_DLY", offset: RX_SAMPLE_DLY, reset: Some(0) },
    Modelled { name: "SPI_CTRLR0", offset: SPI_CTRLR0, reset: Some(spi_ctrlr0::RESET) },
];

/// The fields of CTRLR0 (table 604).
mod ctrlr0 {
    /// SSTE: "Slave select toggle enable".
    pub const SSTE: u32 = 1 << 24;
    /// SPI_FRF: "SPI frame format", 0 for "Standard 1-bit SPI frame
    /// format" and 2 for "Quad-SPI frame format; four bits per SCK,
    /// half-duplex".
    pub const SPI_FRF: u32 = 3 << 21;
    pub const SPI_FRF_QUAD: u32 = 2 << 21;
    /// DFS_32: "Data frame size in 32b transfer mode. Value of n -> n+1
    /// clocks per frame."
    pub const DFS_32: u32 = 0x1F << 16;
    /// CFS: "Control frame size", for Microwire.
    pub const CFS: u32 = 0xF << 12;
    /// SRL: "Shift register loop (test mode)".
    pub const SRL: u32 = 1 << 11;
    /// SLV_OE: "Slave output enable".
    pub const SLV_OE: u32 = 1 << 10;
    /// TMOD: "Transfer mode", 0 for "Both transmit and receive" and 3 for
    /// "EEPROM read mode (TX then RX; RX starts after control data TX'd)".
    pub const TMOD: u32 = 3 << 8;
    pub const TMOD_EEPROM_READ: u32 = 3 << 8;
    /// SCPOL: "Serial clock polarity".
    pub const SCPOL: u32 = 1 << 7;
    /// SCPH: "Serial clock phase".
    pub const SCPH: u32 = 1 << 6;
    /// FRF: "Frame format", 0 for Motorola SPI.
    pub const FRF: u32 = 3 << 4;
    /// The fields that hold what is written. DFS, bits 3 to 0, "is invalid
    /// and writing to this register has no effect" (section 4.10.6).
    pub const HELD: u32 = SSTE | SPI_FRF | DFS_32 | CFS | SRL | SLV_OE | TMOD | SCPOL | SCPH | FRF;
}

/// The fields of SPI_CTRLR0 (table 630).
mod spi_ctrlr0 {
    /// XIP_CMD, bits 31 to 24, is 0x03 after reset.
    pub const RESET: u32 = 0x0300_0000;
    /// SPI_RXDS_EN, INST_DDR_EN and SPI_DDR_EN: the read data strobe and
    /// double data rate.
    pub const DDR: u32 = 7 << 16;
    /// The fields that hold what is written: XIP_CMD, WAIT_CYCLES, INST_L,
    /// ADDR_L and TRANS_TYPE.
    pub const HELD: u32 = 0xFF << 24 | 0x1F << 11 | 3 << 8 | 0xF << 2 | 3;
}

/// The flags of SR (table 614).
mod sr {
    pub const BUSY: u32 = 1 << 0;
    /// TFNF: "Transmit FIFO not full".
    pub const TFNF: u32 = 1 << 1;
    /// TFE: "Transmit FIFO empty".
    pub const TFE: u32 = 1 << 2;
    /// RFNE: "Receive FIFO not empty".
    pub const RFNE: u32 = 1 << 3;
    /// RFF: "Receive FIFO full".
    pub const RFF: u32 = 1 << 4;
}

/// The FIFOs "are 16 entries deep" (section 4.10.5).
const DEPTH: usize = 16;

/// The SSI's registers.
#[derive(Clone)]
pub(crate) struct Ssi {
    ctrlr0: u32,
    /// NDF: "Number of data frames" (table 605), less one.
    ctrlr1: u32,
    /// RSD: the "RXD sample delay" (table 629).
    sample_delay: u32,
    spi_ctrlr0: u32,
    enabled: bool,
    /// SER's bit 0: the slave is selected.
    selected: bool,
    baudr: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    /// A transfer is under way.
    busy: bool,
    /// Something happened while shifting that has no model. Every access
    /// from then on is a fault that says what.
    failed: Option<&'static str>,
}

impl Default for Ssi {
    fn default() -> Ssi {
        Ssi {
            ctrlr0: 0,
            ctrlr1: 0,
            sample_delay: 0,
            spi_ctrlr0: spi_ctrlr0::RESET,
            enabled: false,
            selected: false,
            baudr: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            busy: false,
            failed: None,
        }
    }
}

/// What a transfer is shifted with.
#[derive(Clone, Copy)]
struct Transfer {
    /// Half a period of the serial clock, in cycles of the system clock.
    half: u64,
    /// The bits of a frame.
    bits: u32,
    /// The clock's inactive level is high.
    polarity: bool,
    /// Data changes on the leading edge of the clock and is captured on
    /// the trailing edge, instead of the other way round.
    phase: bool,
    /// How many cycles of the system clock after its clock edge the
    /// receive data is sampled.
    delay: u64,
    /// The transfer is a read in the quad format, not an exchange of
    /// frames in the standard one.
    read: Option<Read>,
}

/// The phases of a read in the quad format (section 4.10.10.4.2).
#[derive(Clone, Copy)]
struct Read {
    /// The bits of the instruction and of the address. Either may be 0.
    instruction: u32,
    address: u32,
    /// The instruction and the address go out on four lines, not on SD0
    /// alone.
    wide_instruction: bool,
    wide_address: bool,
    /// The clocks between the address and the data.
    wait: u32,
    /// The data frames to receive.
    frames: u32,
}

/// A read of the flash for an access to the XIP address window.
#[derive(Clone, Copy)]
pub(crate) struct XipRead {
    transfer: Transfer,
    read: Read,
    /// XIP_CMD: "SPI Command to send in XIP mode (INST_L = 8-bit) or to
    /// append to Address (INST_L = 0-bit)" (table 630).
    command: u32,
}

impl Read {
    /// The frames of the transmit FIFO that the read sends: "An
    /// instruction takes one FIFO location", and so does an address of up
    /// to 32 bits (section 4.10.10.4.1).
    fn sends(&self) -> usize {
        usize::from(self.instruction != 0) + usize::from(self.address != 0)
    }
}

impl Ssi {
    fn polarity(&self) -> bool {
        self.ctrlr0 & ctrlr0::SCPOL != 0
    }

    /// The bits of a data frame.
    fn bits(&self) -> u32 {
        (self.ctrlr0 & ctrlr0::DFS_32) >> 16
    }

    /// Start a transfer, if there is one to start: "When the DW_apb_ssi is
    /// enabled (SSI_EN=1), at least one valid data entry is present in the
    /// transmit FIFO and a serial-slave device is selected" (section
    /// 4.10.9.1.2). "If SCKDV is 0, then sclk_out is disabled" (section
    /// 4.10.4).
    ///
    /// A read in the quad format waits for its instruction and its
    /// address: "DW_apb_ssi will wait until both have been programmed"
    /// (section 4.10.10.4.1).
    fn start(&mut self) -> Option<Transfer> {
        let read = self.quad_read();
        let needs = read.map_or(1, |read| read.sends());
        if !self.enabled || !self.selected || self.tx.len() < needs || self.baudr == 0 {
            return None;
        }
        self.busy = true;
        Some(self.transfer(read))
    }

    /// What a transfer is shifted with, as the registers are.
    fn transfer(&self, read: Option<Read>) -> Transfer {
        Transfer {
            half: u64::from(self.baudr / 2),
            bits: self.bits() + 1,
            polarity: self.polarity(),
            phase: self.ctrlr0 & ctrlr0::SCPH != 0,
            delay: u64::from(self.sample_delay),
            read,
        }
    }

    /// The read of the flash for an access to the XIP address window, as
    /// the registers are, or what about it has no model.
    ///
    /// Section 4.10.10.6: the read is one in an enhanced format, with the
    /// address length, the wait cycles and the transaction type of
    /// SPI_CTRLR0. Section 4.10.3 has the two ways to send XIP_CMD: as an
    /// instruction of 8 bits before an address of 24, or without an
    /// instruction after the address, as the last 8 of its 32 bits.
    ///
    /// The datasheet does not say what the window does while the SSI is
    /// disabled, has no slave selected or is in a transfer, nor with
    /// other lengths, so those are without a model.
    pub(crate) fn xip(&self) -> Result<XipRead, &'static str> {
        if !self.enabled {
            return Err("a read through the XIP address window while the SSI is disabled");
        }
        if !self.selected || self.baudr == 0 {
            return Err(
                "a read through the XIP address window without a slave selected and a clock",
            );
        }
        if self.busy || !self.tx.is_empty() {
            return Err("a read through the XIP address window during a transfer of the SSI");
        }
        let Some(read) = self.quad_read() else {
            return Err("a read through the XIP address window in the standard SPI frame format");
        };
        if self.bits() + 1 != 32 || read.frames != 1 {
            return Err(
                "a read through the XIP address window of other than one data frame of 32 bits",
            );
        }
        if !matches!((read.instruction, read.address), (8, 24) | (0, 32)) {
            return Err("a read through the XIP address window with other than an instruction \
                 of 8 bits and an address of 24, or no instruction and an address of 32");
        }
        Ok(XipRead { transfer: self.transfer(Some(read)), read, command: self.spi_ctrlr0 >> 24 })
    }

    /// The phases of a transfer, if the frame format is the quad one.
    ///
    /// Table 630: INST_L of 1, 2 and 3 is an instruction of 4, 8 and 16
    /// bits, ADDR_L counts in steps of 4 bits, and TRANS_TYPE of 0 has
    /// "Command and address both in standard SPI frame format", of 1 the
    /// address "in format specified by FRF", and of 2 both. The read
    /// lasts "until the number of data frames received by the DW_apb_ssi
    /// master matches the value of the NDF field in the CTRLR1 register +
    /// 1" (section 4.10.8.4).
    fn quad_read(&self) -> Option<Read> {
        if self.ctrlr0 & ctrlr0::SPI_FRF != ctrlr0::SPI_FRF_QUAD {
            return None;
        }
        let spi = self.spi_ctrlr0;
        let transfer_type = spi & 3;
        Some(Read {
            instruction: [0, 4, 8, 16][(spi >> 8 & 3) as usize],
            address: 4 * (spi >> 2 & 0xF),
            wide_instruction: transfer_type == 2,
            wide_address: transfer_type != 0,
            wait: spi >> 11 & 0x1F,
            frames: self.ctrlr1 + 1,
        })
    }

    /// What of the set-up has no model, if anything. The set-up cannot
    /// change while the SSI is enabled, so this is asked when it is
    /// enabled.
    fn unmodelled(&self) -> Option<&'static str> {
        // "a serial transfer (data frame) can be 4 to 16/32 bits in
        // length" (section 4.10.5).
        let bits = self.bits() + 1;
        if bits < 4 {
            return Some("a data frame of fewer than 4 bits");
        }
        let eeprom_read = self.ctrlr0 & ctrlr0::TMOD == ctrlr0::TMOD_EEPROM_READ;
        let half = self.baudr / 2;
        if self.sample_delay != 0 && self.ctrlr0 & ctrlr0::SCPH != 0 {
            return Some("a sample delay with SCPH set");
        }
        if self.sample_delay > half {
            return Some("a sample delay of more than half a period of the serial clock");
        }
        let Some(read) = self.quad_read() else {
            return eeprom_read.then_some("EEPROM read in the standard SPI frame format");
        };
        if !eeprom_read {
            return Some("transmit and receive in the quad SPI frame format");
        }
        if bits & 3 != 0 {
            return Some(
                "a data frame in the quad SPI frame format that is not a multiple of 4 bits",
            );
        }
        if read.sends() == 0 {
            return Some(
                "a read in the quad SPI frame format without an instruction and an address",
            );
        }
        if read.address > 32 {
            return Some("an address of more than 32 bits");
        }
        if self.spi_ctrlr0 & 3 == 3 {
            return Some("a TRANS_TYPE of 3");
        }
        None
    }
}

impl Block for Ssi {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        match offset {
            CTRLR0 => Ok(self.ctrlr0),
            CTRLR1 => Ok(self.ctrlr1),
            RX_SAMPLE_DLY => Ok(self.sample_delay),
            SPI_CTRLR0 => Ok(self.spi_ctrlr0),
            SSIENR => Ok(u32::from(self.enabled)),
            SER => Ok(u32::from(self.selected)),
            BAUDR => Ok(self.baudr),
            TXFLR => Ok(self.tx.len() as u32),
            RXFLR => Ok(self.rx.len() as u32),
            SR => {
                let flag = |set: bool, flag: u32| if set { flag } else { 0 };
                Ok(flag(self.busy, sr::BUSY)
                    | flag(self.tx.len() < DEPTH, sr::TFNF)
                    | flag(self.tx.is_empty(), sr::TFE)
                    | flag(!self.rx.is_empty(), sr::RFNE)
                    | flag(self.rx.len() == DEPTH, sr::RFF))
            }
            // "Clear-on-read all active interrupts" (table 622). None is
            // ever active, as what would raise one is a fault.
            ICR => Ok(0),
            DR0 => {
                self.rx.pop_front().ok_or(Refused::Unmodelled("a read of the empty receive FIFO"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        let unmodelled = |what| Err(Refused::Unmodelled(what));
        match offset {
            CTRLR0 | CTRLR1 | BAUDR | RX_SAMPLE_DLY | SPI_CTRLR0 if self.enabled => {
                unmodelled("a change of the set-up while the SSI is enabled")
            }
            CTRLR0 => {
                let value = value & ctrlr0::HELD;
                if !matches!(value & ctrlr0::SPI_FRF, 0 | ctrlr0::SPI_FRF_QUAD) {
                    return unmodelled("an SPI frame format other than standard and quad");
                }
                if value & ctrlr0::FRF != 0 {
                    return unmodelled("the TI and Microwire frame formats");
                }
                if !matches!(value & ctrlr0::TMOD, 0 | ctrlr0::TMOD_EEPROM_READ) {
                    return unmodelled("the transmit only and receive only transfer modes");
                }
                if value & (ctrlr0::SSTE | ctrlr0::SRL | ctrlr0::SLV_OE) != 0 {
                    return unmodelled("the SSTE, SRL and SLV_OE bits of CTRLR0");
                }
                self.ctrlr0 = value;
                Ok(())
            }
            CTRLR1 => {
                self.ctrlr1 = value & 0xFFFF;
                Ok(())
            }
            RX_SAMPLE_DLY => {
                self.sample_delay = value & 0xFF;
                Ok(())
            }
            SPI_CTRLR0 if value & spi_ctrlr0::DDR != 0 => {
                unmodelled("double data rate and the read data strobe")
            }
            SPI_CTRLR0 => {
                self.spi_ctrlr0 = value & spi_ctrlr0::HELD;
                Ok(())
            }
            SSIENR if value & 1 != 0 => match self.unmodelled() {
                Some(what) => unmodelled(what),
                None => {
                    self.enabled = true;
                    Ok(())
                }
            },
            SSIENR if self.busy => unmodelled("disabling the SSI during a transfer"),
            SSIENR => {
                // "The transmit and receive FIFO buffers are cleared when
                // the DW_apb_ssi is disabled" (section 4.10.5).
                self.enabled = false;
                self.tx.clear();
                self.rx.clear();
                Ok(())
            }
            SER => {
                self.selected = value & 1 != 0;
                Ok(())
            }
            // "any even value in the range 0 to 65,534" (section 4.10.4).
            BAUDR => {
                self.baudr = value & 0xFFFE;
                Ok(())
            }
            DR0 if !self.enabled => unmodelled("a write of data while the SSI is disabled"),
            DR0 if self.tx.len() == DEPTH => unmodelled("a write to the full transmit FIFO"),
            DR0 => {
                self.tx.push_back(value);
                Ok(())
            }
            TXFLR | RXFLR | SR | ICR => unmodelled("a write to a read-only register"),
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the SSI.
    fn reset(&mut self) {}
}

/// An output of the SSI: its driver on a net inside the chip, and what
/// the driver was last asked to do.
struct Line {
    driver: DriverId,
    driven: Drive,
}

impl Line {
    fn new(driver: DriverId) -> Line {
        Line { driver, driven: Drive::HighZ }
    }

    fn set(&mut self, drive: Drive, cx: &Cx<Xip>) {
        if drive != self.driven {
            self.driven = drive;
            cx.drive(self.driver, drive);
        }
    }
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// The place of SD0's pad among the pads of the QSPI bank. SD1 to SD3
/// follow it.
const SD0: usize = 2;

/// SD1 among the data lines: "The rxd[1] signal will be used to sample
/// incoming data in standard SPI mode of operation" (section 4.10.10.4.3).
const RXD: usize = 1;

/// The SSI's outputs, and how the transfer in progress clocks them.
struct Wires<'a> {
    cx: &'a Cx<Xip>,
    clock: Line,
    select: Line,
    /// The transmit data on SD0 to SD3.
    data: [Line; 4],
    transfer: Transfer,
    /// The cycle at which the slave select went high.
    deselected: u64,
}

impl Wires<'_> {
    /// Drive the slave select low for the transfer, once it has been
    /// high for a period of the transfer's clock.
    async fn select(&mut self) {
        self.cx.until(self.deselected + 2 * self.transfer.half).await;
        self.select.set(Drive::Low, self.cx);
    }

    /// Drive the slave select high, at the end of a transfer.
    fn deselect(&mut self) {
        self.select.set(Drive::High, self.cx);
        self.deselected = self.cx.now();
    }

    /// One period of the serial clock, with `out` on the data lines.
    /// Returns the receive data of the lines in `sample`, the first of
    /// them in the highest bit.
    ///
    /// With SCPH clear the data is out before the leading edge of the
    /// clock, and captured on that edge. With SCPH set, data "are
    /// propagated by the master peripherals on the leading edge", and
    /// captured on the trailing edge (section 4.10.10.1). A sample delay
    /// moves the capture "a number of ssi_clk cycles from the default"
    /// (section 4.10.9.1.1).
    async fn cycle(&mut self, out: [Drive; 4], sample: &[usize]) -> u32 {
        let Transfer { half, polarity, phase, delay, .. } = self.transfer;
        if !phase {
            self.put(out);
        }
        self.cx.clocks(half).await;
        self.clock.set(level(!polarity), self.cx);
        if phase {
            self.put(out);
            self.cx.clocks(half).await;
            self.clock.set(level(polarity), self.cx);
            return self.sample(sample);
        }
        if delay != 0 {
            self.cx.clocks(delay).await;
        }
        let received = self.sample(sample);
        if delay != half {
            self.cx.clocks(half - delay).await;
        }
        self.clock.set(level(polarity), self.cx);
        received
    }

    fn put(&mut self, out: [Drive; 4]) {
        for (line, drive) in self.data.iter_mut().zip(out) {
            line.set(drive, self.cx);
        }
    }

    /// The levels at the pads of the data lines in `lines`.
    fn sample(&self, lines: &[usize]) -> u32 {
        self.cx.access(|xip, bus| {
            let mut received = 0;
            for &line in lines {
                let pad = bus.shared::<Shared>().qspi[SD0 + line];
                let bit = pad.input("the SSI's receive data", bus).unwrap_or_else(|_| {
                    xip.ssi.block.failed = Some("receive data from a pad with its input disabled");
                    false
                });
                received = received << 1 | u32::from(bit);
            }
            received
        })
    }

    /// Send the lowest `bits` bits of `frame`, the highest of them first:
    /// four bits per clock on SD3 to SD0, or one per clock on SD0 with the
    /// other lines released.
    async fn send(&mut self, frame: u32, bits: u32, wide: bool) {
        if wide {
            for clock in (0..bits / 4).rev() {
                let four = frame >> (4 * clock);
                self.cycle([0, 1, 2, 3].map(|line| level(four >> line & 1 != 0)), &[]).await;
            }
        } else {
            for bit in (0..bits).rev() {
                let bit = level(frame >> bit & 1 != 0);
                self.cycle([bit, Drive::HighZ, Drive::HighZ, Drive::HighZ], &[]).await;
            }
        }
    }

    /// Exchange the frames of the transmit FIFO for frames in the receive
    /// FIFO: "transfers are terminated by the shift control logic when the
    /// transmit FIFO is empty" (section 4.10.9.1.3). Until then the frames
    /// follow each other with the slave selected.
    async fn exchange(&mut self) {
        while let Some(frame) = self.cx.regs(|xip| xip.ssi.block.tx.pop_front()) {
            let mut received = 0;
            for bit in (0..self.transfer.bits).rev() {
                let bit = level(frame >> bit & 1 != 0);
                let out = [bit, Drive::HighZ, Drive::HighZ, Drive::HighZ];
                received = received << 1 | self.cycle(out, &[RXD]).await;
            }
            self.receive(received);
        }
    }

    /// Read in the quad format: the instruction, the address, the wait
    /// cycles with the data lines released, and then the data on all four
    /// lines (section 4.10.10.4.2).
    async fn read(&mut self, read: Read) {
        for (bits, wide) in
            [(read.instruction, read.wide_instruction), (read.address, read.wide_address)]
        {
            if bits != 0 {
                let frame = self.cx.regs(|xip| xip.ssi.block.tx.pop_front());
                self.send(frame.expect("the transfer waited for it"), bits, wide).await;
            }
        }
        self.wait(read.wait).await;
        for _ in 0..read.frames {
            let received = self.frame().await;
            self.receive(received);
        }
    }

    /// Clocks with the data lines released.
    async fn wait(&mut self, clocks: u32) {
        for _ in 0..clocks {
            self.cycle([Drive::HighZ; 4], &[]).await;
        }
    }

    /// Receive a data frame on all four lines.
    async fn frame(&mut self) -> u32 {
        let mut received = 0;
        for _ in 0..self.transfer.bits / 4 {
            received = received << 4 | self.cycle([Drive::HighZ; 4], &[3, 2, 1, 0]).await;
        }
        received
    }

    /// Read the word at the flash address `word` for the XIP address
    /// window: XIP_CMD and the address, the wait cycles, and one frame.
    ///
    /// "XIP accesses are byte-swapped, such that the least-addressed byte
    /// is in the least-significant position" (section 4.10.3).
    async fn xip(&mut self, xip: XipRead, word: u32) -> u32 {
        let read = xip.read;
        if read.instruction == 0 {
            self.send(word << 8 | xip.command, 32, read.wide_address).await;
        } else {
            self.send(xip.command, 8, read.wide_instruction).await;
            self.send(word, 24, read.wide_address).await;
        }
        self.wait(read.wait).await;
        self.frame().await.swap_bytes()
    }

    /// Read the flash for an access to the XIP address window, and answer
    /// the access.
    async fn serve(&mut self, miss: Miss) {
        let cx = self.cx;
        let access = cx.deferred().await;
        let ready = cx.access(|xip, bus| xip.ready(bus));
        cx.until(ready).await;
        // The registers refused the access if the SSI could not read.
        let read = cx.regs(|xip| xip.ssi.block.xip()).expect("the access waits for a read");
        cx.regs(|xip| xip.ssi.block.busy = true);
        self.transfer = read.transfer;
        self.select().await;
        let data = self.xip(read, miss.word).await;
        self.deselect();
        let answer = cx.access(|xip, bus| {
            xip.ssi.block.busy = false;
            if let Some(what) = xip.ssi.block.failed {
                return Err(PeripheralFault::Unmodelled { what });
            }
            xip.fill(miss, data, bus);
            Ok(lanes(data, access.addr, access.size))
        });
        cx.answer(access, answer);
    }

    /// "The receive data from the target device is moved from the receive
    /// shift register into the receive FIFO at the end of each data frame"
    /// (section 4.10.8.1).
    fn receive(&self, frame: u32) {
        self.cx.regs(|xip| match xip.ssi.block.rx.len() {
            DEPTH => xip.ssi.block.failed = Some("a frame received with the receive FIFO full"),
            _ => xip.ssi.block.rx.push_back(frame),
        });
    }
}

/// Shift the frames of the transmit FIFO out and frames into the receive
/// FIFO, for as long as the chip runs.
///
/// `outputs` are the SSI's drivers on the nets of its clock, its slave
/// select and its transmit data on SD0 to SD3.
///
/// It reads the flash for the XIP address window too: an access there
/// that the cache cannot answer waits for it.
pub(crate) async fn shift(cx: Cx<Xip>, outputs: [DriverId; 6]) {
    let [clock, select, data @ ..] = outputs.map(Line::new);
    let idle = Transfer { half: 0, bits: 0, polarity: false, phase: false, delay: 0, read: None };
    let mut wires = Wires { cx: &cx, clock, select, data, transfer: idle, deselected: 0 };
    loop {
        // Idle: sclk_out is "held in an inactive state", and "The slave
        // select line is held high" (sections 4.10.4 and 4.10.1).
        wires.transfer = loop {
            let (polarity, transfer, miss) =
                cx.regs(|xip| (xip.ssi.block.polarity(), xip.ssi.block.start(), xip.miss.take()));
            wires.clock.set(level(polarity), &cx);
            wires.select.set(Drive::High, &cx);
            wires.put([Drive::HighZ; 4]);
            match (transfer, miss) {
                (Some(transfer), _) => break transfer,
                (None, Some(miss)) => wires.serve(miss).await,
                (None, None) => cx.written().await,
            }
        };
        wires.select().await;
        match wires.transfer.read {
            Some(read) => wires.read(read).await,
            None => wires.exchange().await,
        }
        wires.deselect();
        cx.regs(|xip| xip.ssi.block.busy = false);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::Time;
    use microsim_core::sim::net::{Drive, Electrical, Level};
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::{chip_with_flash, in_u1, release};

    const SSI: u32 = 0x1800_0000;
    const CTRLR0: u32 = SSI;
    const CTRLR1: u32 = SSI + 0x04;
    const SSIENR: u32 = SSI + 0x08;
    const SER: u32 = SSI + 0x10;
    const BAUDR: u32 = SSI + 0x14;
    const TXFLR: u32 = SSI + 0x20;
    const RXFLR: u32 = SSI + 0x24;
    const SR: u32 = SSI + 0x28;
    const ICR: u32 = SSI + 0x48;
    const DR0: u32 = SSI + 0x60;
    const RX_SAMPLE_DLY: u32 = SSI + 0xF0;
    const SPI_CTRLR0: u32 = SSI + 0xF4;
    const IO_QSPI: u32 = 0x4001_8000;

    /// Frames of 8 bits (table 604: DFS_32 is bits 20 to 16).
    const BYTES: u32 = 7 << 16;
    const SCPOL: u32 = 1 << 7;
    const SCPH: u32 = 1 << 6;
    /// The quad format and the EEPROM read mode (table 604: SPI_FRF is
    /// bits 22 and 21, and TMOD bits 9 and 8).
    const QUAD: u32 = 2 << 21;
    const EEPROM_READ: u32 = 3 << 8;
    /// Frames of 32 bits.
    const WORDS: u32 = 31 << 16;

    /// A value for SPI_CTRLR0 (table 630): WAIT_CYCLES is bits 15 to 11,
    /// INST_L bits 9 and 8, ADDR_L bits 5 to 2 and TRANS_TYPE bits 1 and
    /// 0.
    fn spi_ctrlr0(wait: u32, inst_l: u32, addr_l: u32, trans_type: u32) -> u32 {
        wait << 11 | inst_l << 8 | addr_l << 2 | trans_type
    }

    /// The second stage's read: an instruction of 8 bits on one line, 32
    /// bits of address on four, and 4 wait cycles.
    const FAST_READ_QUAD_IO: (u32, u32, u32, u32) = (4, 2, 8, 1);

    const BUSY: u32 = 1 << 0;
    const TFNF: u32 = 1 << 1;
    const TFE: u32 = 1 << 2;
    const RFNE: u32 = 1 << 3;
    const RFF: u32 = 1 << 4;

    /// Give the pins of the QSPI bank the XIP function, and set the SSI
    /// up with `ctrlr0`, a clock of the system clock divided by `baudr`,
    /// and the slave selected.
    fn set_up(chip: &mut Standalone, ctrlr0: u32, baudr: u32) {
        release(chip, "IO_QSPI");
        release(chip, "PADS_QSPI");
        for pin in 0..6 {
            chip.write(IO_QSPI + 4 + 8 * pin, Size::Word, 0).unwrap();
        }
        chip.write(CTRLR0, Size::Word, ctrlr0).unwrap();
        chip.write(BAUDR, Size::Word, baudr).unwrap();
        chip.write(SER, Size::Word, 1).unwrap();
        chip.write(SSIENR, Size::Word, 1).unwrap();
    }

    /// As [`set_up`], for reads in the quad format of `frames` frames,
    /// with the fields of SPI_CTRLR0 as [`spi_ctrlr0`] takes them.
    fn set_up_read(chip: &mut Standalone, ctrlr0: u32, spi: (u32, u32, u32, u32), frames: u32) {
        chip.write(SPI_CTRLR0, Size::Word, spi_ctrlr0(spi.0, spi.1, spi.2, spi.3)).unwrap();
        chip.write(CTRLR1, Size::Word, frames - 1).unwrap();
        set_up(chip, QUAD | EEPROM_READ | ctrlr0, 6);
    }

    /// The level of a pin at a time.
    fn level_at(chip: &Standalone, pin: &str, time: Time) -> Level {
        let history = chip.nets().history(chip.pad(pin).unwrap());
        history.iter().rev().find(|&&(since, _)| since <= time).expect("it has a level").1
    }

    /// A chip with nothing on its pins, set up for frames of 8 bits and a
    /// clock of a sixth of the system clock.
    fn alone(mode: u32) -> Standalone {
        let mut chip = crate::tests::chip();
        set_up(&mut chip, BYTES | mode, 6);
        // So that what follows is later than the set-up.
        chip.run(5).unwrap();
        chip
    }

    fn level(chip: &Standalone, pin: &str) -> Level {
        chip.nets().level(chip.pad(pin).unwrap())
    }

    /// When a pin changed, and to what, from `from` on.
    fn changes(chip: &Standalone, pin: &str, from: Time) -> Vec<(Time, Level)> {
        let history = chip.nets().history(chip.pad(pin).unwrap());
        history.iter().copied().filter(|&(time, _)| time >= from).collect()
    }

    /// Send `frames` and return what came back.
    fn exchange(chip: &mut Standalone, frames: &[u32]) -> Vec<u32> {
        for &frame in frames {
            chip.write(DR0, Size::Word, frame).unwrap();
        }
        chip.run(60 * frames.len() as u64).unwrap();
        frames.iter().map(|_| chip.read(DR0, Size::Word).unwrap()).collect()
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "XIP_SSI".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// In the standard format the SSI sends its frames on SD0 and receives the
    /// answer on SD1.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 4.10.8.1: "Transmit data are
    /// popped from the transmit FIFO and sent through the txd line to the
    /// target device, which replies with data on the rxd line." Section
    /// 4.10.2.1 has the data bus on QSPI_SD. Section 4.10.10.4.3: "The
    /// rxd[1] signal will be used to sample incoming data in standard SPI mode
    /// of operation."
    ///
    /// W25Q16JV datasheet revision H, page 47: the flash answers 9Fh with its
    /// JEDEC ID, EFh and two device ID bytes, which page 19 gives as 4015h. It
    /// samples its input on the rising edge of the clock, in SPI modes 0 and 3
    /// (page 9).
    #[test]
    fn frames_go_out_on_sd0_and_come_in_on_sd1() {
        for mode in [0, SCPOL | SCPH] {
            let mut chip = chip_with_flash(&[]);
            set_up(&mut chip, BYTES | mode, 6);
            let received = exchange(&mut chip, &[0x9F, 0, 0, 0]);
            assert_eq!(received[1..], [0xEF, 0x40, 0x15], "mode {mode:#x}");
        }
    }

    /// A frame is a clock per bit, at the system clock divided by SCKDV, with
    /// the slave selected.
    ///
    /// Section 4.10.4: the serial clock is the system clock divided by SCKDV,
    /// and "toggles only when an active transfer is in progress". Section
    /// 4.10.1: the slave select "is held high when the DW_apb_ssi is idle or
    /// disabled". Table 604: DFS_32 of n is "n+1 clocks per frame".
    #[test]
    fn a_frame_is_a_clock_per_bit_with_the_slave_selected() {
        let mut chip = alone(0);
        assert_eq!(level(&chip, "QSPI_SS"), Level::High);
        assert_eq!(level(&chip, "QSPI_SCLK"), Level::Low);
        let start = chip.now();
        chip.write(DR0, Size::Word, 0xA5).unwrap();
        chip.run(100).unwrap();
        let select = changes(&chip, "QSPI_SS", start);
        let clock = changes(&chip, "QSPI_SCLK", start);
        let levels: Vec<Level> = clock.iter().map(|&(_, level)| level).collect();
        assert_eq!(levels, [Level::High, Level::Low].repeat(8));
        // Six cycles of the system clock a period, from half a period
        // after the slave is selected.
        let first = (0..).find(|&cycle| chip.time_of_cycle(cycle) >= select[0].0).unwrap();
        for (edge, &(time, _)) in clock.iter().enumerate() {
            assert_eq!(time, chip.time_of_cycle(first + 3 * (edge as u64 + 1)), "edge {edge}");
        }
        assert_eq!(
            select,
            [(select[0].0, Level::Low), (chip.time_of_cycle(first + 48), Level::High)]
        );
    }

    /// The serial clock idles at the level that SCPOL sets.
    ///
    /// Section 4.10.10.1: "the clock polarity (SCPOL) configuration parameter
    /// determines whether the inactive state of the serial clock is high or
    /// low".
    #[test]
    fn the_clock_idles_at_the_level_of_its_polarity() {
        let mut chip = alone(SCPOL);
        assert_eq!(level(&chip, "QSPI_SCLK"), Level::High);
        let start = chip.now();
        chip.write(DR0, Size::Word, 0).unwrap();
        chip.run(100).unwrap();
        let clock = changes(&chip, "QSPI_SCLK", start);
        assert_eq!(clock.len(), 16);
        assert_eq!(clock[0].1, Level::Low);
        assert_eq!(level(&chip, "QSPI_SCLK"), Level::High);
    }

    /// SCPH decides whether the data change before the first clock edge or on
    /// it, most significant bit first.
    ///
    /// Section 4.10.10.1: with SCPH clear, "valid data must be present on the
    /// txd and rxd lines prior to the first serial clock edge". With SCPH set,
    /// "Data are propagated by the master peripherals on the leading edge of
    /// the serial clock". The most significant bit goes first (figures 125 and
    /// 127).
    #[test]
    fn the_phase_decides_which_clock_edge_the_data_changes_on() {
        for (mode, first_bit_at_first_edge) in [(0, false), (SCPH, true)] {
            let mut chip = alone(mode);
            let start = chip.now();
            chip.write(DR0, Size::Word, 0x80).unwrap();
            chip.run(100).unwrap();
            let clock = changes(&chip, "QSPI_SCLK", start);
            let data = changes(&chip, "QSPI_SD0", start);
            assert_eq!(data[0].1, Level::High, "the most significant bit");
            assert_eq!(data[0].0 == clock[0].0, first_bit_at_first_edge, "mode {mode:#x}");
            // The second bit follows a period later.
            assert_eq!(data[1], (clock[if first_bit_at_first_edge { 2 } else { 1 }].0, Level::Low));
        }
    }

    /// Frames in the transmit FIFO follow each other in one transfer, with the
    /// slave selected throughout.
    ///
    /// Section 4.10.9.1.3: "transfers are terminated by the shift control logic
    /// when the transmit FIFO is empty", and until then frames follow each
    /// other: "The slave select signal is held active for the duration of the
    /// transfer" (section 4.10.10.1).
    #[test]
    fn frames_in_the_fifo_follow_each_other_with_the_slave_selected() {
        let mut chip = alone(0);
        let start = chip.now();
        exchange(&mut chip, &[1, 2, 3]);
        let select: Vec<Level> =
            changes(&chip, "QSPI_SS", start).iter().map(|&(_, level)| level).collect();
        assert_eq!(select, [Level::Low, Level::High]);
        assert_eq!(changes(&chip, "QSPI_SCLK", start).len(), 3 * 16);
    }

    /// A transfer waits for a slave to be selected in SER and for a non-zero
    /// SCKDV.
    ///
    /// Section 4.10.9.1.3: "If no slaves are enabled prior to writing to the
    /// Data Register (DR), the transfer does not begin until a slave is
    /// enabled." Section 4.10.4: "If SCKDV is 0, then sclk_out is disabled".
    #[test]
    fn a_transfer_waits_for_the_slave_to_be_selected_and_for_a_clock() {
        let mut chip = alone(0);
        chip.write(SER, Size::Word, 0).unwrap();
        chip.write(DR0, Size::Word, 0x55).unwrap();
        chip.run(100).unwrap();
        assert_eq!(chip.read(TXFLR, Size::Word), Ok(1));
        assert_eq!(chip.read(SR, Size::Word), Ok(TFNF));
        chip.write(SER, Size::Word, 1).unwrap();
        chip.run(100).unwrap();
        assert_eq!(chip.read(TXFLR, Size::Word), Ok(0));
        assert_eq!(chip.read(RXFLR, Size::Word), Ok(1));

        let mut chip = crate::tests::chip();
        set_up(&mut chip, BYTES, 0);
        chip.write(DR0, Size::Word, 0x55).unwrap();
        chip.run(100).unwrap();
        assert_eq!(chip.read(TXFLR, Size::Word), Ok(1));
    }

    /// SR tells whether a transfer is under way and how full the FIFOs are, and
    /// TXFLR and RXFLR their levels.
    ///
    /// Table 614 has BUSY, TFNF, TFE, RFNE and RFF in bits 0 to 4 of SR.
    /// Section 4.10.9.1.2: "When actively transferring data, the busy flag
    /// (BUSY) in the status register (SR) is set." Tables 612 and 613: TXFLR
    /// and RXFLR are the FIFOs' levels.
    ///
    /// Not settled: table 614 gives TFE and TFNF a reset value of 0, and the
    /// model has them set after reset, as the transmit FIFO is empty then,
    /// which is what they say.
    #[test]
    fn the_status_register_tells_of_the_fifos_and_of_a_transfer() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(SR, Size::Word), Ok(TFE | TFNF));
        set_up(&mut chip, BYTES, 6);
        chip.write(DR0, Size::Word, 0).unwrap();
        chip.write(DR0, Size::Word, 0).unwrap();
        chip.run(10).unwrap();
        assert_eq!(chip.read(SR, Size::Word), Ok(BUSY | TFNF));
        assert_eq!(chip.read(TXFLR, Size::Word), Ok(1));
        chip.run(100).unwrap();
        assert_eq!(chip.read(SR, Size::Word), Ok(RFNE | TFE | TFNF));
        assert_eq!(chip.read(RXFLR, Size::Word), Ok(2));
    }

    /// The FIFOs hold 16 frames, and a write to the full transmit FIFO or a
    /// read of the empty receive FIFO faults.
    ///
    /// Section 4.10.5: the FIFOs "are 16 entries deep". A write to a full
    /// transmit FIFO raises "A transmit FIFO overflow interrupt", and a read of
    /// an empty receive FIFO "A receive FIFO underflow interrupt". Interrupts
    /// have no model.
    #[test]
    fn the_fifos_hold_16_frames_and_going_past_either_end_is_not_modelled() {
        let mut chip = alone(0);
        chip.write(SER, Size::Word, 0).unwrap();
        for _ in 0..16 {
            chip.write(DR0, Size::Word, 0).unwrap();
        }
        assert_eq!(chip.read(SR, Size::Word), Ok(0));
        assert_eq!(
            chip.write(DR0, Size::Word, 0),
            Err(unmodelled("a write to the full transmit FIFO"))
        );
        assert_eq!(chip.read(DR0, Size::Word), Err(unmodelled("a read of the empty receive FIFO")));
        chip.write(SER, Size::Word, 1).unwrap();
        chip.run(16 * 60).unwrap();
        assert_eq!(chip.read(SR, Size::Word), Ok(RFF | RFNE | TFE | TFNF));
    }

    /// A frame received while the receive FIFO is full faults.
    ///
    /// Section 4.10.5: "A receive FIFO overrun interrupt (ssi_rxo_intr) is
    /// generated when the receive shift logic attempts to load data into a
    /// completely full receive FIFO." Interrupts have no model.
    #[test]
    fn a_frame_received_with_the_receive_fifo_full_is_not_modelled() {
        let mut chip = alone(0);
        for _ in 0..16 {
            chip.write(DR0, Size::Word, 0).unwrap();
        }
        chip.run(16 * 60).unwrap();
        chip.write(DR0, Size::Word, 0).unwrap();
        chip.run(60).unwrap();
        assert_eq!(
            chip.read(SR, Size::Word),
            Err(unmodelled("a frame received with the receive FIFO full"))
        );
    }

    /// Disabling the SSI empties both FIFOs.
    ///
    /// Section 4.10.5: "The transmit and receive FIFO buffers are cleared when
    /// the DW_apb_ssi is disabled (SSI_EN = 0)".
    #[test]
    fn disabling_the_ssi_empties_the_fifos() {
        let mut chip = alone(0);
        exchange(&mut chip, &[1]);
        chip.write(DR0, Size::Word, 2).unwrap();
        chip.run(60).unwrap();
        chip.write(SER, Size::Word, 0).unwrap();
        chip.write(DR0, Size::Word, 3).unwrap();
        assert_eq!((chip.read(TXFLR, Size::Word), chip.read(RXFLR, Size::Word)), (Ok(1), Ok(1)));
        chip.write(SSIENR, Size::Word, 0).unwrap();
        assert_eq!((chip.read(TXFLR, Size::Word), chip.read(RXFLR, Size::Word)), (Ok(0), Ok(0)));
        assert_eq!(chip.read(SSIENR, Size::Word), Ok(0));
    }

    /// CTRLR0, BAUDR and SER hold the bits that have a model, and ICR reads as
    /// 0.
    ///
    /// Table 604: the fields of CTRLR0, and DFS in bits 3 to 0. Section 4.10.6:
    /// "The dfs (CTRLR0[3:0]) is invalid and writing to this register has no
    /// effect." Table 609: SCKDV is bits 15 to 0, and section 4.10.4 has it
    /// hold "any even value". Table 608: SER has one bit. Table 622: ICR is
    /// "Clear-on-read all active interrupts".
    #[test]
    fn the_control_registers_hold_what_the_model_has() {
        let mut chip = crate::tests::chip();
        chip.write(CTRLR0, Size::Word, 0xFE00_000F | 0x1F << 16 | 0xF << 12 | SCPOL | SCPH)
            .unwrap();
        assert_eq!(chip.read(CTRLR0, Size::Word), Ok(0x1F << 16 | 0xF << 12 | SCPOL | SCPH));
        chip.write(BAUDR, Size::Word, 0xFFFF_0007).unwrap();
        assert_eq!(chip.read(BAUDR, Size::Word), Ok(6));
        chip.write(SER, Size::Word, 0xFFFF_FFFF).unwrap();
        assert_eq!(chip.read(SER, Size::Word), Ok(1));
        assert_eq!(chip.read(ICR, Size::Word), Ok(0));
    }

    /// The dual, TI and Microwire formats, the transmit only and receive only
    /// modes, and SSTE, SRL and SLV_OE fault.
    ///
    /// Table 604: SPI_FRF selects the dual and quad formats, FRF the frame
    /// format, TMOD the transfer mode, and SSTE, SRL and SLV_OE are bits 24, 11
    /// and 10.
    #[test]
    fn the_other_formats_and_transfer_modes_are_not_modelled() {
        let mut chip = crate::tests::chip();
        for (ctrlr0, what) in [
            (1 << 21, "an SPI frame format other than standard and quad"),
            (3 << 21, "an SPI frame format other than standard and quad"),
            (1 << 4, "the TI and Microwire frame formats"),
            (1 << 8, "the transmit only and receive only transfer modes"),
            (2 << 8, "the transmit only and receive only transfer modes"),
            (1 << 24, "the SSTE, SRL and SLV_OE bits of CTRLR0"),
            (1 << 11, "the SSTE, SRL and SLV_OE bits of CTRLR0"),
            (1 << 10, "the SSTE, SRL and SLV_OE bits of CTRLR0"),
        ] {
            assert_eq!(chip.write(CTRLR0, Size::Word, BYTES | ctrlr0), Err(unmodelled(what)));
        }
        assert_eq!(chip.read(CTRLR0, Size::Word), Ok(0));
    }

    /// Set-ups and accesses that the datasheet does not describe fault.
    ///
    /// Section 4.10.5: "a serial transfer (data frame) can be 4 to 16/32 bits
    /// in length". The datasheet does not describe a change of the set-up while
    /// the SSI is enabled, a write of data while it is disabled, or disabling
    /// it during a transfer. Tables 612 to 614 and 622: TXFLR, RXFLR, SR and
    /// ICR are read-only.
    #[test]
    fn what_the_datasheet_does_not_describe_is_not_modelled() {
        let mut chip = crate::tests::chip();
        chip.write(CTRLR0, Size::Word, 2 << 16).unwrap();
        assert_eq!(
            chip.write(SSIENR, Size::Word, 1),
            Err(unmodelled("a data frame of fewer than 4 bits"))
        );
        assert_eq!(
            chip.write(DR0, Size::Word, 0),
            Err(unmodelled("a write of data while the SSI is disabled"))
        );
        let mut chip = alone(0);
        let what = "a change of the set-up while the SSI is enabled";
        for (register, value) in
            [(CTRLR0, BYTES), (CTRLR1, 0), (BAUDR, 4), (RX_SAMPLE_DLY, 0), (SPI_CTRLR0, 0)]
        {
            assert_eq!(chip.write(register, Size::Word, value), Err(unmodelled(what)));
        }
        chip.write(DR0, Size::Word, 0).unwrap();
        chip.run(10).unwrap();
        assert_eq!(
            chip.write(SSIENR, Size::Word, 0),
            Err(unmodelled("disabling the SSI during a transfer"))
        );
        for register in [TXFLR, RXFLR, SR, ICR] {
            assert_eq!(
                chip.write(register, Size::Word, 0),
                Err(unmodelled("a write to a read-only register"))
            );
        }
    }

    /// MWCR and the data registers after DR0 fault.
    ///
    /// Table 603: MWCR is at 0x00c, and DR0 at 0x060 is the "Data Register 0
    /// (of 36)".
    #[test]
    fn the_other_registers_have_no_model() {
        let mut chip = crate::tests::chip();
        let no_model = |register: Option<&str>, offset| {
            let register = register.map(String::from);
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "XIP_SSI".into(),
                fault: PeripheralFault::NoModel { register, offset },
            }))
        };
        assert_eq!(chip.read(SSI + 0x0C, Size::Word), no_model(Some("MWCR"), 0x0C));
        assert_eq!(chip.read(SSI + 0x64, Size::Word), no_model(None, 0x64));
    }

    /// A reset of the whole chip returns the SSI's registers to their reset
    /// values.
    ///
    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin low".
    /// Tables 604 to 606, 608, 609, 629 and 630 give the registers after reset.
    #[test]
    fn a_reset_of_the_chip_returns_the_ssi_to_its_reset_state() {
        let mut chip = crate::tests::chip();
        chip.write(CTRLR1, Size::Word, 5).unwrap();
        chip.write(RX_SAMPLE_DLY, Size::Word, 1).unwrap();
        chip.write(SPI_CTRLR0, Size::Word, 0).unwrap();
        set_up(&mut chip, BYTES | SCPOL, 6);
        chip.write(DR0, Size::Word, 0).unwrap();
        chip.run(10).unwrap();
        chip.reset(Reset::External).unwrap();
        for register in [CTRLR0, CTRLR1, SSIENR, SER, BAUDR, TXFLR, RXFLR, RX_SAMPLE_DLY] {
            assert_eq!(chip.read(register, Size::Word), Ok(0), "{register:#x}");
        }
        assert_eq!(chip.read(SPI_CTRLR0, Size::Word), Ok(0x0300_0000));
        assert_eq!(chip.read(SR, Size::Word), Ok(TFE | TFNF));
    }

    /// CTRLR1, RX_SAMPLE_DLY and SPI_CTRLR0 hold their fields, and double data
    /// rate and the read data strobe fault.
    ///
    /// Table 605: NDF is bits 15 to 0 of CTRLR1. Table 629: RSD is bits 7 to 0
    /// of RX_SAMPLE_DLY. Table 630: SPI_CTRLR0 has XIP_CMD in bits 31 to 24,
    /// which is 0x03 after reset, the read data strobe and double data rate
    /// enables in bits 18 to 16, WAIT_CYCLES in bits 15 to 11, INST_L in bits 9
    /// and 8, ADDR_L in bits 5 to 2 and TRANS_TYPE in bits 1 and 0.
    #[test]
    fn the_registers_for_reads_hold_their_fields() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(SPI_CTRLR0, Size::Word), Ok(0x0300_0000));
        chip.write(CTRLR1, Size::Word, 0xFFFF_FFFF).unwrap();
        assert_eq!(chip.read(CTRLR1, Size::Word), Ok(0xFFFF));
        chip.write(RX_SAMPLE_DLY, Size::Word, 0xFFFF_FFFF).unwrap();
        assert_eq!(chip.read(RX_SAMPLE_DLY, Size::Word), Ok(0xFF));
        chip.write(SPI_CTRLR0, Size::Word, 0xFFF8_FFFF).unwrap();
        assert_eq!(chip.read(SPI_CTRLR0, Size::Word), Ok(0xFF00_FB3F));
        for bit in [16, 17, 18] {
            assert_eq!(
                chip.write(SPI_CTRLR0, Size::Word, 1 << bit),
                Err(unmodelled("double data rate and the read data strobe"))
            );
        }
    }

    /// A read in the quad format sends the instruction and the address once and
    /// receives NDF + 1 frames.
    ///
    /// Section 4.10.10.4.2: "A Dual, or Quad, SPI read operation can be divided
    /// into four phases": instruction, address, wait cycles and data.
    /// "DW_apb_ssi sends instruction and control data once and waits until it
    /// receives NDF (CTRLR1 register) number of data frames and then de-asserts
    /// slave select signal." Section 4.10.8.4 has the number of frames as NDF +
    /// 1.
    ///
    /// W25Q16JV datasheet revision H, page 31: Fast Read Quad I/O takes its
    /// code, EBh, on one line, the address and eight mode bits on four, and
    /// after four dummy clocks sends the data on four lines, the high four bits
    /// of each byte first.
    #[test]
    fn a_quad_read_sends_instruction_and_address_and_receives_the_frames_ctrlr1_asks_for() {
        let image: Vec<u8> = (0..64).map(|byte| byte * 3 + 1).collect();
        let mut chip = chip_with_flash(&image);
        set_up_read(&mut chip, WORDS, FAST_READ_QUAD_IO, 2);
        chip.write(DR0, Size::Word, 0xEB).unwrap();
        chip.write(DR0, Size::Word, 0x0000_10F0).unwrap();
        chip.run(10).unwrap();
        assert_eq!(chip.read(SR, Size::Word).unwrap() & BUSY, BUSY);
        chip.run(300).unwrap();
        assert_eq!(chip.read(SR, Size::Word), Ok(RFNE | TFE | TFNF));
        for address in [0x10, 0x14] {
            let bytes: [u8; 4] = image[address..address + 4].try_into().unwrap();
            assert_eq!(chip.read(DR0, Size::Word), Ok(u32::from_be_bytes(bytes)));
        }
        assert_eq!(chip.read(RXFLR, Size::Word), Ok(0));
    }

    /// A read in the quad format with an INST_L of 0 starts with the address.
    ///
    /// Section 4.10.3: without an instruction, a transfer is the address alone,
    /// and "No command prefix is issued". Table 630: an INST_L of 0 is "No
    /// instruction".
    ///
    /// The W25Q16JV takes a read without its code after one with mode bits of
    /// Axh (see its model).
    #[test]
    fn a_quad_read_without_an_instruction_starts_with_the_address() {
        let image: Vec<u8> = (0..64).map(|byte| byte * 3 + 1).collect();
        let mut chip = chip_with_flash(&image);
        set_up_read(&mut chip, WORDS, FAST_READ_QUAD_IO, 1);
        chip.write(DR0, Size::Word, 0xEB).unwrap();
        chip.write(DR0, Size::Word, 0x0000_00A0).unwrap();
        chip.run(300).unwrap();
        chip.write(SSIENR, Size::Word, 0).unwrap();
        chip.write(SPI_CTRLR0, Size::Word, spi_ctrlr0(4, 0, 8, 2)).unwrap();
        chip.write(SSIENR, Size::Word, 1).unwrap();
        chip.write(DR0, Size::Word, 0x0000_20A0).unwrap();
        chip.run(300).unwrap();
        let bytes: [u8; 4] = image[0x20..0x24].try_into().unwrap();
        assert_eq!(chip.read(DR0, Size::Word), Ok(u32::from_be_bytes(bytes)));
    }

    /// A read in the quad format waits for its instruction and address, clocks
    /// four bits at a time, and releases the data lines after the address.
    ///
    /// Section 4.10.10.4.1: "Both the instruction and address must be
    /// programmed in the data register (DR). DW_apb_ssi will wait until both
    /// have been programmed". Figure 155: with a TRANS_TYPE of 1 only the
    /// output enable of txd[0] is active for the instruction, and all of
    /// them for the address. Figure 153: none is during the wait cycles and the
    /// data. Table 630: WAIT_CYCLES is "in SCLK cycles".
    #[test]
    fn a_quad_read_has_a_clock_per_four_bits_and_releases_the_lines_after_the_address() {
        let mut chip = crate::tests::chip();
        set_up_read(&mut chip, WORDS, FAST_READ_QUAD_IO, 1);
        chip.run(5).unwrap();
        let start = chip.now();
        chip.write(DR0, Size::Word, 0xEB).unwrap();
        chip.run(50).unwrap();
        assert_eq!(changes(&chip, "QSPI_SS", start), []);
        chip.write(DR0, Size::Word, 0xFFFF_FFFF).unwrap();
        chip.run(300).unwrap();
        // 8 clocks of instruction, 8 of address, 4 of waiting and 8 of
        // data.
        let clock = changes(&chip, "QSPI_SCLK", start);
        assert_eq!(clock.len(), 2 * (8 + 8 + 4 + 8));
        let (address, wait) = (clock[15].0, clock[31].0);
        for pin in ["QSPI_SD1", "QSPI_SD2", "QSPI_SD3"] {
            assert_eq!(
                changes(&chip, pin, start),
                [(address, Level::High), (wait, Level::Floating)],
                "{pin}"
            );
        }
        assert_eq!(changes(&chip, "QSPI_SD0", start).last(), Some(&(wait, Level::Floating)));
        let select = changes(&chip, "QSPI_SS", start);
        assert_eq!(select[1], (clock[55].0, Level::High));
        assert_eq!(chip.read(DR0, Size::Word), Ok(0));
    }

    /// TRANS_TYPE decides whether the instruction and the address go on one
    /// line or four.
    ///
    /// Table 630: a TRANS_TYPE of 0 has "Command and address both in standard
    /// SPI frame format", and of 2 "Command and address both in format
    /// specified by FRF". INST_L of 1 is a "4-bit instruction" and of 2 an
    /// "8-bit instruction". Table 600: an ADDR_L of 1 is a "4-bit Address
    /// Width".
    #[test]
    fn the_transfer_type_decides_which_of_instruction_and_address_use_four_lines() {
        // What SD3 to SD0 show at each rising edge of the clock.
        let shown = |spi: (u32, u32, u32, u32), instruction: u32, clocks: usize| {
            let mut chip = crate::tests::chip();
            set_up_read(&mut chip, BYTES, spi, 1);
            chip.run(5).unwrap();
            let start = chip.now();
            chip.write(DR0, Size::Word, instruction).unwrap();
            chip.write(DR0, Size::Word, 0x6).unwrap();
            chip.run(100).unwrap();
            let clock = changes(&chip, "QSPI_SCLK", start);
            let pins = ["QSPI_SD3", "QSPI_SD2", "QSPI_SD1", "QSPI_SD0"];
            let at = |edge: usize| pins.map(|pin| level_at(&chip, pin, clock[2 * edge].0));
            (0..clocks).map(at).collect::<Vec<_>>()
        };
        let (h, l, z) = (Level::High, Level::Low, Level::Floating);
        // The instruction 9h and the address 6h, a bit per clock on SD0.
        assert_eq!(shown((0, 1, 1, 0), 0x9, 8), [h, l, l, h, l, h, h, l].map(|sd0| [z, z, z, sd0]));
        // The instruction A5h and the address 6h, four bits per clock.
        assert_eq!(shown((0, 2, 1, 2), 0xA5, 3), [[h, l, h, l], [l, h, l, h], [l, h, h, l]]);
    }

    /// RX_SAMPLE_DLY moves the sampling of the receive data later by cycles of
    /// the system clock.
    ///
    /// Section 4.10.9.1.1: the sample delay moves "the sampling time of the rxd
    /// signal equal to a number of ssi_clk cycles from the default", and "has a
    /// resolution of one ssi_clk cycle". The second stage of the Pico SDK
    /// agrees: with a delay of 1 and a clock of half the system clock,
    /// "we capture it at the time that the next SCLK posedge is launched".
    ///
    /// Not settled: table 629 has RSD "in SCLK cycles", and the model follows
    /// the section, in cycles of the system clock.
    #[test]
    fn the_sample_delay_moves_the_capture_by_cycles_of_the_system_clock() {
        let received = |delay: u32, high_after: Option<Time>| {
            let mut chip = crate::tests::chip();
            let sd1 = chip.pad("QSPI_SD1").unwrap();
            let driver = chip
                .sim
                .component_build("bench", None)
                .on(chip.rails)
                .driver_add(sd1, Electrical::PLACEHOLDER);
            chip.sim.drive(driver, Drive::Low);
            chip.write(RX_SAMPLE_DLY, Size::Word, delay).unwrap();
            set_up(&mut chip, BYTES, 6);
            chip.run(5).unwrap();
            let start = chip.now();
            chip.write(DR0, Size::Word, 0).unwrap();
            if let Some(after) = high_after {
                chip.sim.driver_schedule(driver, Drive::High, after + Time::from_ps(1));
            }
            chip.run(100).unwrap();
            (chip.read(DR0, Size::Word).unwrap(), changes(&chip, "QSPI_SCLK", start)[0].0)
        };
        // The receive data rises just after the first rising edge of the
        // clock: too late for the first bit, unless the capture is a
        // cycle later.
        let (_, first_edge) = received(0, None);
        assert_eq!(received(0, Some(first_edge)).0, 0x7F);
        assert_eq!(received(1, Some(first_edge)).0, 0xFF);
        assert_eq!(received(3, Some(first_edge)).0, 0xFF);
    }

    /// Enabling the SSI with a set-up that has no model faults, naming what it
    /// lacks.
    ///
    /// Table 604: transmit only and receive only are "not for FRF == 0,
    /// standard SPI mode", and the quad format is "half-duplex". Section
    /// 4.10.10.4.2, case D, has a read without instruction and address, and
    /// table 600 addresses of up to 60 bits. Table 630 has no TRANS_TYPE of 3.
    /// None of these has a model, nor has a sample delay that goes beyond the
    /// next clock edge.
    #[test]
    fn a_set_up_without_a_model_cannot_be_enabled() {
        let enabled = |ctrlr0: u32, spi: (u32, u32, u32, u32), delay: u32| {
            let mut chip = crate::tests::chip();
            chip.write(CTRLR0, Size::Word, ctrlr0).unwrap();
            chip.write(BAUDR, Size::Word, 6).unwrap();
            chip.write(RX_SAMPLE_DLY, Size::Word, delay).unwrap();
            chip.write(SPI_CTRLR0, Size::Word, spi_ctrlr0(spi.0, spi.1, spi.2, spi.3)).unwrap();
            chip.write(SSIENR, Size::Word, 1)
        };
        let read = QUAD | EEPROM_READ | WORDS;
        assert_eq!(enabled(read, FAST_READ_QUAD_IO, 2), Ok(()));
        for (ctrlr0, spi, delay, what) in [
            (BYTES | EEPROM_READ, (0, 0, 0, 0), 0, "EEPROM read in the standard SPI frame format"),
            (QUAD | WORDS, (4, 2, 8, 1), 0, "transmit and receive in the quad SPI frame format"),
            (
                QUAD | EEPROM_READ | 8 << 16,
                (4, 2, 8, 1),
                0,
                "a data frame in the quad SPI frame format that is not a multiple of 4 bits",
            ),
            (
                read,
                (4, 0, 0, 0),
                0,
                "a read in the quad SPI frame format without an instruction and an address",
            ),
            (read, (4, 2, 9, 1), 0, "an address of more than 32 bits"),
            (read, (4, 2, 8, 3), 0, "a TRANS_TYPE of 3"),
            (BYTES | SCPH, (0, 0, 0, 0), 1, "a sample delay with SCPH set"),
            (
                BYTES,
                (0, 0, 0, 0),
                4,
                "a sample delay of more than half a period of the serial clock",
            ),
        ] {
            assert_eq!(enabled(ctrlr0, spi, delay), Err(unmodelled(what)));
        }
    }
}
