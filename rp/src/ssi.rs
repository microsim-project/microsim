//! The SSI, the serial interface to the flash chip: RP2040 datasheet
//! section 4.10. It is in the chip's description as XIP_SSI.
//!
//! The SSI is a master for the Motorola SPI format with one data line each
//! way, in the "transmit and receive" transfer mode: what the boot ROM
//! uses to read the second stage of the boot loader. A transfer starts
//! once the SSI is enabled, the slave is selected in SER, and the transmit
//! FIFO holds a frame. It ends when a frame is done and the FIFO is
//! empty.
//!
//! The registers are [`Ssi`]. An `async` function, [`shift`], shifts the
//! frames. Its outputs are nets inside the chip, which the pads pass on
//! to the pins that have the XIP function (see [`crate::pad`]): the clock,
//! the slave select, and the transmit data on SD0. It samples the receive
//! data from SD1's pad.
//!
//! Not modelled, and faults: the dual and quad formats, the other
//! transfer modes, the TI and Microwire formats, the slave select toggle,
//! the loop-back test mode, interrupts, DMA, the sample delay, and reading
//! the flash through the XIP address window. The conditions that raise an
//! interrupt are faults too: a write to the full transmit FIFO, a read of
//! the empty receive FIFO, and a frame received while the receive FIFO is
//! full. So is changing CTRLR0 or BAUDR while the SSI is enabled, as "the
//! Synopsys SSI can not be reconfigured at all without first disabling it"
//! (section 2.8.1.3), and disabling it during a transfer, which the
//! datasheet does not describe.
// TODO: check on hardware what the SSI drives while it is idle. The model
// drives the clock at its inactive level and the slave select high, both
// always, and SD0 only during a transfer. The datasheet has "sclk_out is
// held in inactive state" and "The slave select line is held high when
// the DW_apb_ssi is idle or disabled", and nothing on the output enables.
// TODO: check on hardware how long the slave select is low before the
// first clock edge. The model has half a clock period.
// TODO: the SSI samples SD1's pad whatever function the pin has.

use std::collections::VecDeque;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, DriverId};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};

const CTRLR0: u32 = 0x000;
const SSIENR: u32 = 0x008;
const SER: u32 = 0x010;
const BAUDR: u32 = 0x014;
const TXFLR: u32 = 0x020;
const RXFLR: u32 = 0x024;
const SR: u32 = 0x028;
const ICR: u32 = 0x048;
const DR0: u32 = 0x060;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRLR0", offset: CTRLR0, reset: Some(0) },
    Modelled { name: "SSIENR", offset: SSIENR, reset: Some(0) },
    Modelled { name: "SER", offset: SER, reset: Some(0) },
    Modelled { name: "BAUDR", offset: BAUDR, reset: Some(0) },
    Modelled { name: "TXFLR", offset: TXFLR, reset: Some(0) },
    Modelled { name: "RXFLR", offset: RXFLR, reset: Some(0) },
    Modelled { name: "SR", offset: SR, reset: None },
    Modelled { name: "ICR", offset: ICR, reset: Some(0) },
    Modelled { name: "DR0", offset: DR0, reset: None },
];

/// The fields of CTRLR0 (table 604).
mod ctrlr0 {
    /// SSTE: "Slave select toggle enable".
    pub const SSTE: u32 = 1 << 24;
    /// SPI_FRF: "SPI frame format", 0 for "Standard 1-bit SPI frame
    /// format".
    pub const SPI_FRF: u32 = 3 << 21;
    /// DFS_32: "Data frame size in 32b transfer mode. Value of n -> n+1
    /// clocks per frame."
    pub const DFS_32: u32 = 0x1F << 16;
    /// CFS: "Control frame size", for Microwire.
    pub const CFS: u32 = 0xF << 12;
    /// SRL: "Shift register loop (test mode)".
    pub const SRL: u32 = 1 << 11;
    /// SLV_OE: "Slave output enable".
    pub const SLV_OE: u32 = 1 << 10;
    /// TMOD: "Transfer mode", 0 for "Both transmit and receive".
    pub const TMOD: u32 = 3 << 8;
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
#[derive(Clone, Default)]
pub(crate) struct Ssi {
    ctrlr0: u32,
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
    fn start(&mut self) -> Option<Transfer> {
        if !self.enabled || !self.selected || self.tx.is_empty() || self.baudr == 0 {
            return None;
        }
        self.busy = true;
        Some(Transfer {
            half: u64::from(self.baudr / 2),
            bits: self.bits() + 1,
            polarity: self.polarity(),
            phase: self.ctrlr0 & ctrlr0::SCPH != 0,
        })
    }
}

impl Block for Ssi {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        match offset {
            CTRLR0 => Ok(self.ctrlr0),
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
            CTRLR0 | BAUDR if self.enabled => {
                unmodelled("a write to CTRLR0 or BAUDR while the SSI is enabled")
            }
            CTRLR0 => {
                let value = value & ctrlr0::HELD;
                if value & ctrlr0::SPI_FRF != 0 {
                    return unmodelled("the dual and quad SPI frame formats");
                }
                if value & ctrlr0::FRF != 0 {
                    return unmodelled("the TI and Microwire frame formats");
                }
                if value & ctrlr0::TMOD != 0 {
                    return unmodelled("a transfer mode other than transmit and receive");
                }
                if value & (ctrlr0::SSTE | ctrlr0::SRL | ctrlr0::SLV_OE) != 0 {
                    return unmodelled("the SSTE, SRL and SLV_OE bits of CTRLR0");
                }
                self.ctrlr0 = value;
                Ok(())
            }
            SSIENR if value & 1 != 0 => {
                // "a serial transfer (data frame) can be 4 to 16/32 bits in
                // length" (section 4.10.5).
                if self.bits() + 1 < 4 {
                    return unmodelled("a data frame of fewer than 4 bits");
                }
                self.enabled = true;
                Ok(())
            }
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

    fn set(&mut self, drive: Drive, cx: &Cx<Bus<Ssi>>) {
        if drive != self.driven {
            self.driven = drive;
            cx.drive(self.driver, drive);
        }
    }
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Shift the frames of the transmit FIFO out and frames into the receive
/// FIFO, for as long as the chip runs.
///
/// `outputs` are the SSI's drivers on the nets of its clock, its slave
/// select and its transmit data, and `receive` is the place of the pad
/// that the receive data comes from, SD1's.
pub(crate) async fn shift(cx: Cx<Bus<Ssi>>, outputs: [DriverId; 3], receive: usize) {
    let [mut clock, mut select, mut data] = outputs.map(Line::new);
    loop {
        // Idle: "sclk_out is held in inactive state", and "The slave
        // select line is held high" (sections 4.10.9.1 and 4.10.1).
        let transfer = loop {
            let (polarity, transfer) = cx.regs(|ssi| (ssi.block.polarity(), ssi.block.start()));
            clock.set(level(polarity), &cx);
            select.set(Drive::High, &cx);
            data.set(Drive::HighZ, &cx);
            match transfer {
                Some(transfer) => break transfer,
                None => cx.written().await,
            }
        };
        let Transfer { half, bits, polarity, phase } = transfer;
        select.set(Drive::Low, &cx);
        // "transfers are terminated by the shift control logic when the
        // transmit FIFO is empty" (section 4.10.9.1.3). Until then the
        // frames follow each other with the slave selected.
        while let Some(frame) = cx.regs(|ssi| ssi.block.tx.pop_front()) {
            let mut received = 0;
            let mut sample = || {
                let bit = cx.access(|ssi, bus| {
                    let pad = bus.shared::<Shared>().qspi[receive];
                    pad.input("the SSI's receive data", bus).unwrap_or_else(|_| {
                        ssi.block.failed = Some("receive data from a pad with its input disabled");
                        false
                    })
                });
                received = received << 1 | u32::from(bit);
            };
            // With SCPH clear the first bit is out before the first clock
            // edge, and each bit is captured on the leading edge. With
            // SCPH set, data "are propagated by the master peripherals on
            // the leading edge", and captured on the trailing edge
            // (section 4.10.10.1).
            for bit in (0..bits).rev() {
                let bit = level(frame >> bit & 1 != 0);
                if !phase {
                    data.set(bit, &cx);
                }
                cx.clocks(half).await;
                clock.set(level(!polarity), &cx);
                if phase {
                    data.set(bit, &cx);
                } else {
                    sample();
                }
                cx.clocks(half).await;
                clock.set(level(polarity), &cx);
                if phase {
                    sample();
                }
            }
            // "The receive data from the target device is moved from the
            // receive shift register into the receive FIFO at the end of
            // each data frame" (section 4.10.8.1).
            cx.regs(|ssi| match ssi.block.rx.len() {
                DEPTH => ssi.block.failed = Some("a frame received with the receive FIFO full"),
                _ => ssi.block.rx.push_back(received),
            });
        }
        cx.regs(|ssi| ssi.block.busy = false);
    }
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::Fault;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::Time;
    use microsim_core::sim::net::Level;

    use crate::tests::{chip_with_flash, release};

    const SSI: u32 = 0x1800_0000;
    const CTRLR0: u32 = SSI;
    const SSIENR: u32 = SSI + 0x08;
    const SER: u32 = SSI + 0x10;
    const BAUDR: u32 = SSI + 0x14;
    const TXFLR: u32 = SSI + 0x20;
    const RXFLR: u32 = SSI + 0x24;
    const SR: u32 = SSI + 0x28;
    const ICR: u32 = SSI + 0x48;
    const DR0: u32 = SSI + 0x60;
    const IO_QSPI: u32 = 0x4001_8000;

    /// Frames of 8 bits (table 604: DFS_32 is bits 20 to 16).
    const BYTES: u32 = 7 << 16;
    const SCPOL: u32 = 1 << 7;
    const SCPH: u32 = 1 << 6;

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
        chip.nets().level(chip.pin(pin).unwrap())
    }

    /// When a pin changed, and to what, from `from` on.
    fn changes(chip: &Standalone, pin: &str, from: Time) -> Vec<(Time, Level)> {
        let history = chip.nets().history(chip.pin(pin).unwrap());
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
        Fault::UnmodelledIn { peripheral: "XIP_SSI".into(), what }
    }

    /// RP2040-datasheet build 4c5ccacb2c2f section 4.10.8.1: "Transmit
    /// data are popped from the transmit FIFO and sent through the txd
    /// line to the target device, which replies with data on the rxd
    /// line." Section 4.10.2.1 has the data bus on QSPI_SD.
    ///
    /// W25Q16JV datasheet revision H, page 21: the flash answers 9Fh with
    /// its JEDEC ID, EFh, 40h and 15h. It samples its input on the rising
    /// edge of the clock in SPI modes 0 and 3 (page 8).
    #[test]
    fn frames_go_out_on_sd0_and_come_in_on_sd1() {
        for mode in [0, SCPOL | SCPH] {
            let mut chip = chip_with_flash(&[]);
            set_up(&mut chip, BYTES | mode, 6);
            let received = exchange(&mut chip, &[0x9F, 0, 0, 0]);
            assert_eq!(received[1..], [0xEF, 0x40, 0x15], "mode {mode:#x}");
        }
    }

    /// Section 4.10.4: the serial clock is the system clock divided by
    /// SCKDV, and "toggles only when an active transfer is in progress".
    /// Section 4.10.1: the slave select "is held high when the DW_apb_ssi
    /// is idle or disabled". Table 604: DFS_32 of n is "n+1 clocks per
    /// frame".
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

    /// Section 4.10.10.1: "the clock polarity (SCPOL) configuration
    /// parameter determines whether the inactive state of the serial clock
    /// is high or low".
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

    /// Section 4.10.10.1: with SCPH clear, "valid data must be present on
    /// the txd and rxd lines prior to the first serial clock edge". With
    /// SCPH set, "Data are propagated by the master peripherals on the
    /// leading edge of the serial clock". The most significant bit goes
    /// first (figures 125 and 127).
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

    /// Section 4.10.9.1.3: "transfers are terminated by the shift control
    /// logic when the transmit FIFO is empty", and until then frames follow
    /// each other: "The slave select signal is held active for the
    /// duration of the transfer" (section 4.10.10.1).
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

    /// Section 4.10.9.1.3: "If no slaves are enabled prior to writing to
    /// the Data Register (DR), the transfer does not begin until a slave
    /// is enabled." Section 4.10.4: "If SCKDV is 0, then sclk_out is
    /// disabled".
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

    /// Table 614 has BUSY, TFNF, TFE, RFNE and RFF in bits 0 to 4 of SR.
    /// Section 4.10.9.1.2: "When actively transferring data, the busy flag
    /// (BUSY) in the status register (SR) is set." Tables 612 and 613:
    /// TXFLR and RXFLR are the FIFOs' levels.
    ///
    /// Table 614 gives TFE and TFNF a reset value of 0. The model has them
    /// set after reset, as the transmit FIFO is empty then, which is what
    /// they say. Hardware has to settle it.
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

    /// Section 4.10.5: the FIFOs "are 16 entries deep". Writing to a full
    /// transmit FIFO and reading an empty receive FIFO raise interrupts,
    /// which have no model.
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

    /// Section 4.10.5: "A receive FIFO overrun interrupt (ssi_rxo_intr) is
    /// generated when the receive shift logic attempts to load data into
    /// a completely full receive FIFO." Interrupts have no model.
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

    /// Section 4.10.5: "The transmit and receive FIFO buffers are cleared
    /// when the DW_apb_ssi is disabled (SSI_EN = 0)".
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

    /// Table 604: the fields of CTRLR0, and DFS in bits 3 to 0. Section
    /// 4.10.6: "The dfs (CTRLR0[3:0]) is invalid and writing to this
    /// register has no effect." Table 609: SCKDV is bits 15 to 0, and
    /// section 4.10.4 has it hold "any even value". Table 622: ICR is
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

    /// Table 604: SPI_FRF selects the dual and quad formats, FRF the frame
    /// format, TMOD the transfer mode, and SSTE, SRL and SLV_OE are bits
    /// 24, 11 and 10.
    #[test]
    fn the_other_formats_and_transfer_modes_are_not_modelled() {
        let mut chip = crate::tests::chip();
        for (ctrlr0, what) in [
            (1 << 21, "the dual and quad SPI frame formats"),
            (2 << 21, "the dual and quad SPI frame formats"),
            (1 << 4, "the TI and Microwire frame formats"),
            (3 << 8, "a transfer mode other than transmit and receive"),
            (1 << 24, "the SSTE, SRL and SLV_OE bits of CTRLR0"),
            (1 << 11, "the SSTE, SRL and SLV_OE bits of CTRLR0"),
            (1 << 10, "the SSTE, SRL and SLV_OE bits of CTRLR0"),
        ] {
            assert_eq!(chip.write(CTRLR0, Size::Word, BYTES | ctrlr0), Err(unmodelled(what)));
        }
        assert_eq!(chip.read(CTRLR0, Size::Word), Ok(0));
    }

    /// Section 4.10.5: "a serial transfer (data frame) can be 4 to 16/32
    /// bits in length". The datasheet does not describe a change of the
    /// set-up while the SSI is enabled, a write of data while it is
    /// disabled, or disabling it during a transfer.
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
        let what = "a write to CTRLR0 or BAUDR while the SSI is enabled";
        assert_eq!(chip.write(CTRLR0, Size::Word, BYTES), Err(unmodelled(what)));
        assert_eq!(chip.write(BAUDR, Size::Word, 4), Err(unmodelled(what)));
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

    /// Table 603: CTRLR1 is at 0x004, and DR0 at 0x060 is the "Data
    /// Register 0 (of 36)".
    #[test]
    fn the_other_registers_have_no_model() {
        let mut chip = crate::tests::chip();
        let no_model = |register: Option<&str>, offset| {
            let register = register.map(String::from);
            Err(Fault::NoModel { peripheral: "XIP_SSI".into(), register, offset })
        };
        assert_eq!(chip.read(SSI + 0x04, Size::Word), no_model(Some("CTRLR1"), 0x04));
        assert_eq!(chip.read(SSI + 0x64, Size::Word), no_model(None, 0x64));
    }

    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin
    /// low". Tables 604, 606, 608 and 609 give the registers after reset.
    #[test]
    fn a_reset_of_the_chip_returns_the_ssi_to_its_reset_state() {
        let mut chip = alone(SCPOL);
        chip.write(DR0, Size::Word, 0).unwrap();
        chip.run(10).unwrap();
        chip.reset(Reset::External).unwrap();
        for register in [CTRLR0, SSIENR, SER, BAUDR, TXFLR, RXFLR] {
            assert_eq!(chip.read(register, Size::Word), Ok(0), "{register:#x}");
        }
        assert_eq!(chip.read(SR, Size::Word), Ok(TFE | TFNF));
    }
}
