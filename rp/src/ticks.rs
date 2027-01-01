//! The tick generators: RP2350 datasheet section 8.5.
//!
//! There are six, one for each of the two SysTicks, the two timers, the
//! watchdog and the RISC-V platform timer. Each divides `clk_ref` by its CYCLES
//! "to generate a tick signal for each destination". They are part of the
//! clocks' [`Tree`](crate::clocks::Tree), which counts the ticks they make.
//! Of the destinations the SysTicks have no model.
//!
//! A watchdog reset stops them all, as it resets what is after RESETS in the
//! power-on sequence. The datasheet does not say so of them.
//! RUNNING says at once whether the generator is enabled. The datasheet does
//! not say how long it takes.
// TODO: measure on hardware how long RUNNING takes to follow ENABLE.
//!
//! Not modelled, and faults: COUNT, the cycles that are left before the next
//! tick, an enabled generator whose CYCLES is 0, for which the datasheet has
//! nothing, and a change of CYCLES while the generator is enabled: "Before
//! changing the cycle count, always stop the tick generator".

use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

/// The registers of each generator, from its own offset on.
const CTRL: u32 = 0x0;
const CYCLES: u32 = 0x4;
const SIZE: u32 = 0xC;

/// CTRL (table 650).
const ENABLE: u32 = 1 << 0;
const RUNNING: u32 = 1 << 1;
/// The bits of CYCLES (table 651).
const CYCLES_BITS: u32 = 0x1FF;

/// The generator of TIMER0. That of TIMER1 is the next.
pub(crate) const TIMER0: usize = 2;
/// The watchdog's generator.
pub(crate) const WATCHDOG: usize = 4;
/// That of the RISC-V platform timer, in the SIO.
pub(crate) const RISCV: usize = 5;

/// The generators, in the order of their registers (table 649).
const GENERATORS: u32 = 6;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "PROC0_CTRL", offset: 0x00, reset: Some(0) },
    Modelled { name: "PROC0_CYCLES", offset: 0x04, reset: Some(0) },
    Modelled { name: "PROC1_CTRL", offset: 0x0C, reset: Some(0) },
    Modelled { name: "PROC1_CYCLES", offset: 0x10, reset: Some(0) },
    Modelled { name: "TIMER0_CTRL", offset: 0x18, reset: Some(0) },
    Modelled { name: "TIMER0_CYCLES", offset: 0x1C, reset: Some(0) },
    Modelled { name: "TIMER1_CTRL", offset: 0x24, reset: Some(0) },
    Modelled { name: "TIMER1_CYCLES", offset: 0x28, reset: Some(0) },
    Modelled { name: "WATCHDOG_CTRL", offset: 0x30, reset: Some(0) },
    Modelled { name: "WATCHDOG_CYCLES", offset: 0x34, reset: Some(0) },
    Modelled { name: "RISCV_CTRL", offset: 0x3C, reset: Some(0) },
    Modelled { name: "RISCV_CYCLES", offset: 0x40, reset: Some(0) },
];

/// The registers of TICKS. What they hold is in the clocks' tree, which a reset
/// of the chip puts back.
#[derive(Default)]
pub(crate) struct Ticks;

/// The generator that the register at `offset` is of, and which of its
/// registers it is.
fn generator(offset: u32) -> Result<(usize, u32), Refused> {
    let which = offset / SIZE;
    if which >= GENERATORS {
        return Err(Refused::NoModel);
    }
    Ok((which as usize, offset % SIZE))
}

impl Block for Ticks {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let (which, register) = generator(offset)?;
        let now = cx.time();
        let tree = &cx.shared::<Shared>().clocks;
        let ticker = tree.tickers[which];
        match register {
            CTRL => {
                let running = if tree.is_ticking(which, now) { RUNNING } else { 0 };
                let enable = if ticker.enabled { ENABLE } else { 0 };
                Ok(enable | running)
            }
            CYCLES => Ok(ticker.cycles),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let (which, register) = generator(offset)?;
        let tree = cx.shared::<Shared>().clocks;
        let ticker = tree.tickers[which];
        let new = match register {
            CTRL => tree.with_tick(which, value & ENABLE != 0, ticker.cycles),
            CYCLES => {
                let cycles = value & CYCLES_BITS;
                if ticker.enabled && cycles != ticker.cycles {
                    let what = "a change of the cycles of a tick generator that is enabled";
                    return Err(Refused::Unmodelled(what));
                }
                tree.with_tick(which, ticker.enabled, cycles)
            }
            _ => return Err(Refused::NoModel),
        };
        if new.tickers[which].enabled && new.tickers[which].cycles == 0 {
            let what = "a tick generator that is enabled with 0 cycles for a tick";
            return Err(Refused::Unmodelled(what));
        }
        new.set(cx)
    }

    /// RESETS has no reset for the tick generators.
    fn reset(&mut self) {}
}
