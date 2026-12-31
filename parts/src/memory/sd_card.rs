//! An SD memory card of standard or high capacity, SDSC, SDHC or SDXC, on the
//! SD bus or on SPI.
//!
//! Written from the SD Association's Physical Layer Simplified Specification,
//! version 9.10. It is not the model of a card that one can buy: what the
//! specification leaves to the maker is a choice of the model, and said below.
//!
//! The card has its power on in SD mode. The host puts it into SPI mode with a
//! CMD0 while CS is low, and only a new power-up ends that (section 7.2.1). It
//! takes its inputs on the rising edges of CLK. Its outputs change after the
//! falling edges, and in high-speed mode after the rising ones (figures 6-10 to
//! 6-13).
//!
//! | Pin of [`Pins`] | SD mode     | SPI mode |
//! |-----------------|-------------|----------|
//! | `clk`           | CLK         | SCLK     |
//! | `cmd`           | CMD         | DI       |
//! | `dat[0]`        | DAT0        | DO       |
//! | `dat[1]`        | DAT1        |          |
//! | `dat[2]`        | DAT2        |          |
//! | `dat[3]`        | DAT3, or CD | CS       |
//!
//! The board has to pull up CMD and the data lines (section 4.3.3). The card
//! has a pull-up on DAT3 alone, which ACMD42 turns off.
//!
//! # What is modelled
//!
//! - In SD mode, the states of table 4-35 with CMD0, CMD2 to CMD4, CMD6 to
//!   CMD10, CMD12, CMD13, CMD15 to CMD18, CMD24, CMD25, CMD27 to CMD30, CMD32,
//!   CMD33, CMD38, CMD42 and CMD55, and with ACMD6, ACMD13, ACMD22, ACMD23,
//!   ACMD41, ACMD42 and ACMD51. Data goes over one line or four, at default
//!   speed or high speed.
//! - In SPI mode, the same but for CMD2 to CMD4, CMD7, CMD15 and ACMD6, which
//!   it has not, and with CMD58 and CMD59.
//! - The CRCs, the errors in the card status, R1 and R2, and the data error and
//!   data response tokens.
//! - Writes and erases that take time, for which the card holds DAT0 low.
//! - The write protection of the whole card with CMD27, and the password lock
//!   with CMD42, of a card without Card Ownership Protection. The card keeps
//!   both without power.
//! - The addresses in bytes of a card of standard capacity, its short blocks,
//!   and the protection of groups of blocks with CMD28 to CMD30.
//!
//! CMD56, whose data its maker defines, the security commands and, in SPI mode,
//! CMD1 after ACMD41, stop the run with [`ComponentFault::Unmodelled`], which
//! names them. So does another card on the same CMD line. A command that is
//! optional and that the registers say the card does not have, such as CMD23,
//! is an illegal command, as on such a card.
//!
//! # The card
//!
//! It is of version 3.0X, and its size is that of its CSD. Up to [`SDSC_MAX`]
//! it is of standard capacity. A block that was
//! never written, or that was erased, reads as zeros
//! (DATA_STAT_AFTER_ERASE is 0). In the CID the manufacturer is 0 and the
//! product is "MICRO", which are nobody's. The serial number is that of
//! [`add_with_serial_number`], or follows from the simulation's seed and the
//! part's reference.
//!
//! The SD Status has Speed Class 2, which a card of version 3.0X needs. The
//! delays of [`Timing::TYPICAL`] are too long for its 2 Mbyte/s. The size of
//! the protected area reads as 0, as its least value is in another
//! specification.
//!
//! ACMD23 has no effect. The specification leaves open what the blocks hold
//! that it announces and that the host does not write. Here they keep what they
//! had.
//!
//! # What the specification leaves open
//!
//! The Simplified Specification leaves out the timing diagrams and the
//! voltages. These are choices of the model:
//!
//! - In SD mode, a response starts 5 clocks after the command, and the CRC
//!   status 2 clocks after the block.
//! - In SPI mode, a byte of ones comes before each response, and before the
//!   busy token that follows Stop Tran. A driver that takes that byte for the
//!   end of the busy, as embedded-sdmmc 0.8.2 does, gets a finding if its next
//!   command comes too early. The card releases DO as soon as CS rises.
//! - An erase takes as long for one block as for many.
//! - A block that is protected gets the CRC status of a good one, and is an
//!   error in the next response.
//! - A CMD0 locks a card that has a password.
//! - A CMD16 with 0 is an error of the block length.
//! - A CMD0 in SPI mode leaves the option of CMD59 as it is.
// TODO: measure on hardware: how long a card takes to answer in both modes, when
// it releases DO, whether a byte of ones comes before the busy token after Stop
// Tran, and what CMD0 does to the option of CMD59.
//!
//! These stop the run with [`ComponentFault::Undefined`]:
//!
//! - a reset by CMD0 or CMD15, or a loss of power, while the card writes or
//!   erases, which "may destroy the data contents on the card" (section 4.3),
//! - in SPI mode, a CS that rises within a command, or within a byte of a
//!   response or a block, a command other than CMD12 while the card reads, a
//!   block after one that the card rejected, and a token that the write does
//!   not take,
//! - a CMD42 whose block is shorter than what it says, which "is undefined"
//!   (section 4.3.7.2), and a CMD27 whose CSD has a wrong CRC7,
//! - a reserved bus width in ACMD6, and a CMD12 that cuts the status of CMD6
//!   short.
//!
//! CS may rise between the bytes of a response or a block, after which the card
//! goes on where it was. The specification does not say so, but drivers rely on
//! it: embedded-sdmmc 0.8.2 has CS high between a block and its CRC.
//!
//! # What is checked
//!
//! After the 8 clocks that the card has to change its speed (section 4.3.10.1),
//! a clock faster than 400 kHz until the card is identified (section 4.4), or
//! than 25 MHz, or 50 MHz in high-speed mode, is a
//! [`ClockFrequency`](microsim_core::FindingKind::ClockFrequency) finding. A
//! first command that comes less than 1 ms or 74 clocks after the power
//! (section 6.4.1.1) is a [`Protocol`](microsim_core::FindingKind::Protocol)
//! one, and in SPI mode a command or data for a busy card is a
//! [`Busy`](microsim_core::FindingKind::Busy) one.
//!
//! Not checked: the set-up and hold times, which the specification leaves out,
//! the 8 clocks after a transfer, and that ACMD41 comes every 50 ms if the
//! clock stops (section 4.4).
//!
//! [`ComponentFault::Undefined`]: microsim_core::ComponentFault::Undefined
//! [`ComponentFault::Unmodelled`]: microsim_core::ComponentFault::Unmodelled

use std::collections::{BTreeMap, BTreeSet};

use card::{Card, Stored};
use microsim_core::Finding;
use microsim_core::param::Params;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Signal, Sim, State, TaskCx, Time, first};
use sd_mode::SdMode;
use spi_mode::SpiMode;

mod card;
mod registers;
mod sd_mode;
mod spi_mode;

/// The size of a block in bytes.
pub const BLOCK: usize = 512;

/// The largest number of blocks of an SDSC card, 2028 MB: section 5.3.2.
pub const SDSC_MAX: u32 = 4_153_344;
/// The least number of blocks of an SDHC card: section 5.3.3.
pub const SDHC_MIN: u32 = 4_211_712;
/// The largest number of blocks of an SDHC card, 32 GB - 80 MB.
pub const SDHC_MAX: u32 = 66_945_024;
/// The least number of blocks of an SDXC card, 32 GB.
pub const SDXC_MIN: u32 = 67_108_864;
/// The largest number of blocks of an SDXC card, 2 TB - 128 MB.
pub const SDXC_MAX: u32 = 4_294_705_152;

/// The nets the card's pins are on, named as in SD mode.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub clk: NetId,
    /// CMD, or DI in SPI mode.
    pub cmd: NetId,
    /// DAT0 to DAT3, of which DAT0 is DO in SPI mode, and DAT3 is CS.
    pub dat: [NetId; 4],
}

/// How long the card takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From an edge of CLK to a change of an output.
    pub output: Time,
    /// From the end of a read command, or of a block, to the block that
    /// follows: the read access time.
    pub access: Time,
    /// How long the card is busy after a block that it writes, and after the
    /// end of a multiple write.
    pub program: Time,
    /// How long it is busy with an erase.
    pub erase: Time,
    /// From the first ACMD41 until the card is ready.
    pub initialisation: Time,
}

impl Timing {
    /// The typical times where the specification has them.
    ///
    /// The access time is TAAC, 1 ms, and the time to program R2W_FACTOR, 4,
    /// times that (sections 4.6.2 and 5.3.3). The delay of the outputs is the
    /// longest of figures 6-11 and 6-13.
    ///
    /// Nothing gives a typical time for the others. An erase takes the 250 ms
    /// that section 4.6.2.3 has a host estimate for one block, and the
    /// initialisation 10 ms, of the 1 s that section 4.2.3 allows.
    pub const TYPICAL: Timing = Timing {
        output: Time::from_ns(14),
        access: Time::from_ms(1),
        program: Time::from_ms(4),
        erase: Time::from_ms(250),
        initialisation: Time::from_ms(10),
    };
}

/// An SD card on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct SdCard {
    stored: State<Stored>,
}

impl SdCard {
    /// What the block at `address` holds, with the data of a write or an erase
    /// that still goes on.
    pub fn block(&self, sim: &mut Sim, address: u32) -> [u8; BLOCK] {
        sim.with_state(&self.stored, |stored| stored.read(address))
    }
}

/// What the findings name a clock that is too fast.
const IDENTIFICATION_CLOCK: &str = "CLK at 400 kHz until the card is identified";
const DEFAULT_CLOCK: &str = "CLK at 25 MHz";
const HIGH_SPEED_CLOCK: &str = "CLK at 50 MHz";

/// The card's end of its bus.
#[derive(Clone)]
struct Lines {
    clk: In,
    /// CMD, or DI.
    cmd: In,
    dat: [In; 4],
    cmd_out: Out,
    dat_out: [Out; 4],
    /// The pull-up on DAT3.
    pull_up: Out,
}

impl Lines {
    fn pull_up_set(&self, is_on: bool) {
        self.pull_up.clone().drive(if is_on { Drive::PullUp } else { Drive::HighZ });
    }
}

/// The mode of the bus.
enum Mode {
    Sd(SdMode),
    Spi(SpiMode),
}

/// Put an SD card of `blocks` on the board. It holds `image` from its first
/// block, and zeros after it.
///
/// Its serial number follows from the simulation's seed and the component's
/// reference. See [`add_with_serial_number`].
///
/// # Panics
///
/// If there is no card of `blocks`, or if the image is larger. An SDHC or SDXC
/// card has a multiple of 1024. An SDSC card has 1 to 4096 units of 4, 8, 16,
/// 32, 64, 128, 256 or 512 blocks, or of twice as many blocks if it has more
/// than 1 Gbyte.
pub fn add(sim: &mut Builder, pins: Pins, blocks: u32, timing: Timing, image: &[u8]) -> SdCard {
    let serial_number = Params::default().identifier("PSN", 4, sim, sim.component());
    add_with_serial_number(sim, pins, blocks, timing, image, serial_number.value() as u32)
}

/// Put an SD card on the board as [`add`] does, with `serial_number` in its
/// CID.
///
/// # Panics
///
/// As [`add`] does.
pub fn add_with_serial_number(
    sim: &mut Builder,
    pins: Pins,
    blocks: u32,
    timing: Timing,
    image: &[u8],
    serial_number: u32,
) -> SdCard {
    let is_high =
        (SDHC_MIN..=SDHC_MAX).contains(&blocks) || (SDXC_MIN..=SDXC_MAX).contains(&blocks);
    assert!(
        is_high && blocks.is_multiple_of(registers::SIZE_STEP)
            || registers::standard_size(blocks).is_some(),
        "there is no SD card of {blocks} blocks"
    );
    let image: BTreeMap<u32, Box<[u8; BLOCK]>> =
        (0..).zip(image.chunks(BLOCK)).map(filled).collect();
    assert!(image.len() <= blocks as usize, "the image is larger than the card");
    let stored = sim.state(Stored {
        blocks: image,
        count: blocks,
        flags: 0,
        protected: BTreeSet::new(),
        password: vec![],
        writing_until: None,
    });
    let writes = sim.signal();

    let pull_up = Electrical { pull_up: 50_000.0, ..Electrical::PLACEHOLDER };
    let out = |sim: &mut Builder, net, by| {
        Out::delayed(sim, net, timing.output, Electrical::PLACEHOLDER).push_pull(sim, by)
    };
    let names = ["DAT0", "DAT1", "DAT2", "DAT3"];
    let lines = Lines {
        clk: In::new(sim, pins.clk).named("CLK"),
        cmd: In::new(sim, pins.cmd).named("CMD"),
        dat: std::array::from_fn(|line| In::new(sim, pins.dat[line]).named(names[line])),
        cmd_out: out(sim, pins.cmd, "CMD"),
        dat_out: std::array::from_fn(|line| out(sim, pins.dat[line], names[line])),
        pull_up: Out::new(sim, pins.dat[3], pull_up),
    };
    let kept = stored.clone();
    sim.powered_spawn(move |cx| {
        let card = Card::new(cx, timing, kept.clone(), writes, serial_number);
        run(card, lines.clone())
    });
    let kept = stored.clone();
    sim.powered_spawn(move |cx| write_watch(cx, kept.clone(), writes));
    SdCard { stored }
}

/// A block of the image, of which the last may be shorter.
fn filled((address, part): (u32, &[u8])) -> (u32, Box<[u8; BLOCK]>) {
    let mut block = [0; BLOCK];
    block[..part.len()].copy_from_slice(part);
    (address, block.into())
}

/// Note when each write is over, unless the power goes before that.
async fn write_watch(cx: TaskCx, mut stored: State<Stored>, writes: Signal) {
    loop {
        writes.wait().await;
        while let Some(until) = stored.get(|stored| stored.writing_until) {
            if until <= cx.now() {
                stored.with(|stored| stored.writing_until = None);
            } else {
                cx.until(until).await;
            }
        }
    }
}

/// The card from the time its power comes on.
async fn run(mut card: Card, mut lines: Lines) {
    if card.is_damaged() {
        card.undefined("what a card holds that lost its power while it wrote or erased");
    }
    lines.pull_up_set(true);
    let mut mode = Mode::Sd(SdMode::new());
    let mut clk = lines.clk.level();
    let mut cs = lines.dat[3].level();
    let mut last_rise = None;
    loop {
        match mode {
            Mode::Sd(_) => lines.clk.changed().await,
            Mode::Spi(_) => {
                first([lines.clk.changed(), lines.dat[3].changed()]).await;
            }
        }
        if let Mode::Spi(spi) = &mut mode {
            let level = lines.dat[3].level();
            if level != std::mem::replace(&mut cs, level) {
                match level {
                    Level::Low => spi.select(&mut card, &mut lines),
                    _ if spi.is_selected() => spi.deselect(&card, &mut lines),
                    _ => {}
                }
            }
        }
        let level = lines.clk.level();
        if level == std::mem::replace(&mut clk, level) {
            continue;
        }
        let is_high_speed = card.is_high_speed;
        if level == Level::High {
            clock_check(&card, &lines, &mode, &mut last_rise);
            card.clock_count();
            match &mut mode {
                Mode::Sd(sd) => {
                    if sd.clock_rise(&mut card, &lines) {
                        mode = Mode::Spi(SpiMode::new());
                        cs = lines.dat[3].level();
                    }
                }
                Mode::Spi(spi) if spi.is_selected() => spi.clock_rise(&mut card, &lines),
                Mode::Spi(_) => {}
            }
        }
        if level == if is_high_speed { Level::High } else { Level::Low } {
            match &mut mode {
                Mode::Sd(sd) => sd.outputs_change(&mut card, &mut lines),
                Mode::Spi(spi) if spi.is_selected() => spi.outputs_change(&mut lines),
                Mode::Spi(_) => {}
            }
        }
    }
}

/// Check the time since the last rising edge of CLK. In SPI mode, only those
/// with CS low are for the card.
fn clock_check(card: &Card, lines: &Lines, mode: &Mode, last_rise: &mut Option<Time>) {
    let is_identifying = match mode {
        Mode::Sd(sd) => sd.is_identifying(),
        Mode::Spi(spi) if !spi.is_selected() => {
            *last_rise = None;
            return;
        }
        Mode::Spi(spi) => spi.is_idle(),
    };
    let (least, by) = match card.is_high_speed {
        _ if is_identifying => (Time::from_ns(2500), IDENTIFICATION_CLOCK),
        false => (Time::from_ns(40), DEFAULT_CLOCK),
        true => (Time::from_ns(20), HIGH_SPEED_CLOCK),
    };
    let now = card.cx.now();
    let is_fast = last_rise.replace(now).is_some_and(|last| now - last < least);
    if is_fast && !card.is_settling() {
        card.cx.report(Finding::clock_frequency(lines.clk.net(), now, by));
    }
}

#[cfg(test)]
mod tests;
