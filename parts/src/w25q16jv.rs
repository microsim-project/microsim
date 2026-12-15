//! The W25Q16JV: a 16 Mbit serial flash memory, read over SPI.
//!
//! Written from Winbond's W25Q16JV datasheet, revision H. Its sections
//! are numbered unreliably, so the model and its tests cite the headings
//! and pages instead.
//!
//! An instruction starts when /CS falls and ends when it rises. The chip
//! takes the instruction code, and what follows it, from DI on the rising
//! edges of CLK, and shifts its answer out on DO on the falling edges, the
//! most significant bit first ("Standard SPI Instructions", page 8). SPI
//! modes 0 and 3 both work that way. DO is at high impedance except while
//! an answer is shifted out.
//!
//! # What is modelled
//!
//! Of the instruction set tables on pages 20 and 21, these:
//!
//! - Read Data (03h),
//! - Read Status Register-1 (05h) and Register-2 (35h),
//! - Read JEDEC ID (9Fh).
//!
//! Any other instruction of the tables stops the run with
//! [`Fault::Unmodelled`], which names it. So does a low /HOLD while the
//! chip is selected and the Quad Enable bit is 0. Nothing can change the
//! memory or the status registers yet, so the chip is never busy.
//!
//! # What the datasheet leaves open
//!
//! A code that is not in the tables stops the run with
//! [`Fault::Undefined`]. For an address beyond the memory, and after the
//! last byte of the JEDEC ID, DO is driven to a level nobody knows, which
//! is a finding for whoever samples it.
//!
//! FFh is the exception. It is not in the tables either, but the RP2040's
//! boot ROM sends it to every flash chip before it reads from it, to end a
//! continuous read on parts that have one, and boards with this chip boot.
//! So the model takes FFh as hardware shows it: the chip ignores what
//! follows until /CS rises.
//!
//! # Timing
//!
//! DO follows the falling edge of CLK by tCLQV and is released tSHQZ after
//! /CS rises ("AC Electrical Characteristics", page 61). Of what that
//! table asks of the inputs, [`Requirements`] has what is checked. What
//! misses it is a [`PulseDuration`](microsim_core::FindingKind::PulseDuration)
//! or [`SetupTime`](microsim_core::FindingKind::SetupTime) finding, and
//! the model carries on as if it had been met.

use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Sim, TaskCx, Time, first};
use microsim_core::{Fault, Finding};

use microsim_logic::{In, Out};

/// The size of the memory: 16 Mbit.
pub const SIZE: usize = 2 * 1024 * 1024;

/// The nets the chip's pins are on. Pin names as in the datasheet's
/// section 3.3. /CS, /WP and /HOLD are active low.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub cs: NetId,
    pub clk: NetId,
    /// DI, or IO0.
    pub di: NetId,
    /// DO, or IO1.
    pub r#do: NetId,
    /// /WP, or IO2.
    pub wp: NetId,
    /// /HOLD, or IO3.
    pub hold: NetId,
}

/// Which of the parts it is, by the ordering option at the end of the part
/// number ("Device ID and Instruction Set Tables", page 19, and "Quad
/// Enable (QE)", page 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// W25Q16JV-IQ or -JQ: Quad Enable is fixed at 1, so /HOLD does
    /// nothing.
    Iq,
    /// W25Q16JV-IM or -JM: Quad Enable is 0 from the factory.
    Im,
}

impl Part {
    /// The memory type and capacity of the JEDEC ID, ID15 to ID0.
    fn device_id(self) -> [u8; 2] {
        match self {
            Part::Iq => [0x40, 0x15],
            Part::Im => [0x70, 0x15],
        }
    }

    /// Status Register-2 from the factory: only QE, S9, differs.
    fn status_2(self) -> u8 {
        match self {
            Part::Iq => 0b10,
            Part::Im => 0,
        }
    }
}

/// The manufacturer ID of Winbond, MF7 to MF0.
const MANUFACTURER: u8 = 0xEF;

/// Output delays and what the chip asks of its inputs, from the
/// datasheet's "AC Electrical Characteristics", page 61.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tCLQV, clock low to output valid.
    pub clock_to_output: Time,
    /// tSHQZ, output disable time after /CS rises.
    pub disable: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// What is checked on the inputs.
///
/// Not checked: the set-up and hold times of /CS relative to CLK, the hold
/// time of DI, and the time from power-up to the first instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tCLH and tCLL, clock high or low: 45% of the period of the highest
    /// clock frequency.
    pub clock_pulse: Time,
    /// tCRLH and tCRLL, the same for the clocks of a Read Data (03h)
    /// instruction after its code, whose highest frequency is lower.
    pub read_clock_pulse: Time,
    /// tDVCH, DI before CLK↑.
    pub di_before_clk: Time,
    /// tSHSL1, /CS high between instructions.
    pub deselect: Time,
}

impl Timing {
    /// The maximum delays and minimum requirements at VCC = 3.0 V to
    /// 3.6 V, where the highest clock frequency is 133 MHz, and 50 MHz for
    /// Read Data.
    pub const MAX_3V0: Timing = Timing {
        clock_to_output: Time::from_ns(6),
        disable: Time::from_ns(7),
        requirements: Requirements {
            // 45% of 1 / 133 MHz, rounded up.
            clock_pulse: Time::from_ps(3384),
            read_clock_pulse: Time::from_ns(9),
            di_before_clk: Time::from_ns(1),
            deselect: Time::from_ns(10),
        },
    };
}

/// The instructions of the tables on pages 20 and 21 that have no model,
/// by code.
const UNMODELLED: &[(u8, &str)] = &[
    (0x06, "the W25Q16JV's Write Enable (06h)"),
    (0x50, "the W25Q16JV's Volatile SR Write Enable (50h)"),
    (0x04, "the W25Q16JV's Write Disable (04h)"),
    (0xAB, "the W25Q16JV's Release Power-down / ID (ABh)"),
    (0x90, "the W25Q16JV's Manufacturer/Device ID (90h)"),
    (0x4B, "the W25Q16JV's Read Unique ID (4Bh)"),
    (0x0B, "the W25Q16JV's Fast Read (0Bh)"),
    (0x02, "the W25Q16JV's Page Program (02h)"),
    (0x20, "the W25Q16JV's Sector Erase (20h)"),
    (0x52, "the W25Q16JV's Block Erase (52h)"),
    (0xD8, "the W25Q16JV's Block Erase (D8h)"),
    (0xC7, "the W25Q16JV's Chip Erase (C7h)"),
    (0x60, "the W25Q16JV's Chip Erase (60h)"),
    (0x01, "the W25Q16JV's Write Status Register-1 (01h)"),
    (0x31, "the W25Q16JV's Write Status Register-2 (31h)"),
    (0x15, "the W25Q16JV's Read Status Register-3 (15h)"),
    (0x11, "the W25Q16JV's Write Status Register-3 (11h)"),
    (0x5A, "the W25Q16JV's Read SFDP Register (5Ah)"),
    (0x44, "the W25Q16JV's Erase Security Register (44h)"),
    (0x42, "the W25Q16JV's Program Security Register (42h)"),
    (0x48, "the W25Q16JV's Read Security Register (48h)"),
    (0x7E, "the W25Q16JV's Global Block Lock (7Eh)"),
    (0x98, "the W25Q16JV's Global Block Unlock (98h)"),
    (0x3D, "the W25Q16JV's Read Block Lock (3Dh)"),
    (0x36, "the W25Q16JV's Individual Block Lock (36h)"),
    (0x39, "the W25Q16JV's Individual Block Unlock (39h)"),
    (0x75, "the W25Q16JV's Erase / Program Suspend (75h)"),
    (0x7A, "the W25Q16JV's Erase / Program Resume (7Ah)"),
    (0xB9, "the W25Q16JV's Power-down (B9h)"),
    (0x66, "the W25Q16JV's Enable Reset (66h)"),
    (0x99, "the W25Q16JV's Reset Device (99h)"),
    (0x3B, "the W25Q16JV's Fast Read Dual Output (3Bh)"),
    (0xBB, "the W25Q16JV's Fast Read Dual I/O (BBh)"),
    (0x92, "the W25Q16JV's Mftr./Device ID Dual I/O (92h)"),
    (0x32, "the W25Q16JV's Quad Input Page Program (32h)"),
    (0x6B, "the W25Q16JV's Fast Read Quad Output (6Bh)"),
    (0x94, "the W25Q16JV's Mftr./Device ID Quad I/O (94h)"),
    (0xEB, "the W25Q16JV's Fast Read Quad I/O (EBh)"),
    (0x77, "the W25Q16JV's Set Burst with Wrap (77h)"),
];

/// Put a W25Q16JV on the board. Its memory holds `image` from address 0,
/// and is erased, all ones, after it.
///
/// # Panics
///
/// If the image is larger than the memory.
pub fn add(sim: &mut Sim, pins: Pins, part: Part, timing: Timing, image: &[u8]) {
    assert!(image.len() <= SIZE, "a W25Q16JV holds {SIZE} bytes, not {}", image.len());
    let mut memory = image.to_vec();
    memory.resize(SIZE, 0xFF);
    let hold = In::new(sim, pins.hold).named("W25Q16JV /HOLD");
    let mut chip = Chip {
        cx: sim.cx(),
        cs: In::new(sim, pins.cs).named("W25Q16JV /CS"),
        clk: In::new(sim, pins.clk).named("W25Q16JV CLK"),
        di: In::new(sim, pins.di).named("W25Q16JV DI"),
        r#do: Out::delayed(sim, pins.r#do, timing.clock_to_output),
        timing,
        clk_was: Level::Floating,
        selected_at: Time::ZERO,
        reading: false,
    };
    sim.spawn(move |cx| async move {
        loop {
            chip.selected().await;
            if part == Part::Im && hold.sample() == Some(false) {
                cx.fault(Fault::Unmodelled { what: "the W25Q16JV's /HOLD" });
            }
            // Runs until /CS rises.
            let _: Option<()> = chip.instruction(part, &memory).await;
            chip.r#do.drive_after(Drive::HighZ, timing.disable);
        }
    });
}

/// The chip's pins on the SPI bus, and what it knows of the instruction in
/// progress.
struct Chip {
    cx: TaskCx,
    cs: In,
    clk: In,
    di: In,
    r#do: Out,
    timing: Timing,
    /// The level of CLK at its last edge, or when the chip was selected.
    clk_was: Level,
    selected_at: Time,
    /// The instruction in progress is Read Data, past its code.
    reading: bool,
}

/// An edge of CLK.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Clock {
    Rose,
    Fell,
}

impl Chip {
    /// Wait for /CS to fall: the start of an instruction.
    async fn selected(&mut self) {
        self.cs.falling().await;
        let required = self.timing.requirements.deselect;
        let now = self.cx.now();
        if let Some((began, Level::High)) = self.cs.previous()
            && now - began < required
        {
            self.cx.report(Finding::pulse_duration(self.cs.net(), now, "W25Q16JV /CS high"));
        }
        self.clk_was = self.clk.level();
        self.selected_at = now;
        self.reading = false;
    }

    /// Wait for the next edge of CLK. `None` once /CS is no longer low,
    /// which ends the instruction.
    async fn edge(&mut self) -> Option<Clock> {
        loop {
            first([self.clk.changed(), self.cs.changed()]).await;
            // A /CS that floats deselects the chip, and is a finding.
            if self.cs.sample() != Some(false) {
                return None;
            }
            let (was, is) = (self.clk_was, self.clk.level());
            if was == is {
                continue;
            }
            self.clk_was = is;
            let Some(high) = self.clk.sample() else { continue };
            self.check_pulse(was);
            return Some(if high { Clock::Rose } else { Clock::Fell });
        }
    }

    /// Report the high or low time of CLK that just ended, if it began
    /// within this instruction and was too short.
    fn check_pulse(&self, was: Level) {
        let Some((began, _)) = self.clk.previous() else { return };
        let required = self.timing.requirements;
        let (minimum, by) = match (self.reading, was) {
            (_, Level::Floating | Level::Unknown | Level::Conflict) => return,
            (false, Level::High) => (required.clock_pulse, "W25Q16JV CLK high"),
            (false, Level::Low) => (required.clock_pulse, "W25Q16JV CLK low"),
            (true, Level::High) => (required.read_clock_pulse, "W25Q16JV CLK high, Read Data"),
            (true, Level::Low) => (required.read_clock_pulse, "W25Q16JV CLK low, Read Data"),
        };
        let now = self.cx.now();
        if began >= self.selected_at && now - began < minimum {
            self.cx.report(Finding::pulse_duration(self.clk.net(), now, by));
        }
    }

    /// Take a byte from DI, most significant bit first.
    async fn byte_in(&mut self) -> Option<u8> {
        let mut byte = 0;
        for _ in 0..8 {
            while self.edge().await? != Clock::Rose {}
            let now = self.cx.now();
            if now - self.di.changed_at() < self.timing.requirements.di_before_clk {
                self.cx.report(Finding::setup_time(self.di.net(), now, "W25Q16JV DI before CLK↑"));
            }
            byte = byte << 1 | u8::from(self.di.is_high());
        }
        Some(byte)
    }

    /// Shift a byte out on DO, most significant bit first.
    async fn byte_out(&mut self, byte: u8) -> Option<()> {
        for bit in (0..8).rev() {
            while self.edge().await? != Clock::Fell {}
            self.r#do.set(byte >> bit & 1 != 0);
        }
        Some(())
    }

    /// From the next falling edge of CLK, drive DO to a level nobody
    /// knows: the datasheet does not say what the chip shifts out here.
    async fn unknown_out(&mut self) -> Option<()> {
        while self.edge().await? != Clock::Fell {}
        self.r#do.drive(Drive::Unknown);
        Some(())
    }

    /// Let the clocks pass until /CS rises.
    async fn ignore(&mut self) -> Option<()> {
        loop {
            self.edge().await?;
        }
    }

    /// Carry out one instruction. Returns, always with `None`, when /CS
    /// rises.
    async fn instruction(&mut self, part: Part, memory: &[u8]) -> Option<()> {
        let code = self.byte_in().await?;
        match code {
            // "Read Data (03h)", page 26.
            0x03 => {
                self.reading = true;
                let mut address = 0;
                for _ in 0..3 {
                    address = address << 8 | usize::from(self.byte_in().await?);
                }
                while let Some(&byte) = memory.get(address) {
                    self.byte_out(byte).await?;
                    address += 1;
                }
                // The datasheet has no address above the memory's last,
                // and does not say that addresses wrap.
                self.unknown_out().await?;
            }
            // "Read Status Register-1 (05h), Status Register-2 (35h)",
            // page 23. Register-1 is all factory defaults, 0, with the
            // chip neither busy nor write enabled.
            0x05 | 0x35 => {
                let status = if code == 0x05 { 0 } else { part.status_2() };
                loop {
                    self.byte_out(status).await?;
                }
            }
            // "Read JEDEC ID (9Fh)", page 47.
            0x9F => {
                let [memory_type, capacity] = part.device_id();
                for byte in [MANUFACTURER, memory_type, capacity] {
                    self.byte_out(byte).await?;
                }
                // Note 2 on page 21, about answers that repeat, is not on
                // this instruction.
                self.unknown_out().await?;
            }
            // Not an instruction, and ignored: see the module's
            // documentation.
            0xFF => {}
            _ => {
                let unmodelled = UNMODELLED.iter().find(|&&(other, _)| other == code);
                self.cx.fault(match unmodelled {
                    Some(&(_, what)) => Fault::Unmodelled { what },
                    None => Fault::Undefined {
                        what: "what a W25Q16JV does with a code that is not an instruction",
                    },
                });
            }
        }
        self.ignore().await
    }
}

#[cfg(test)]
mod tests;
