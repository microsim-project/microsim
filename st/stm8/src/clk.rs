//! The clock controller, CLK. RM0016 rev 14, chapter 9.
//!
//! The master clock, fMASTER, is the HSI RC oscillator of 16 MHz divided
//! by CLK_CKDIVR's HSIDIV, 8 after reset (sections 9.1.2 and 9.2.1), or the
//! HSE crystal oscillator. It clocks the peripherals, and the CPU through
//! CPUDIV (section 9.4). The chip's clock is fMASTER: a write to HSIDIV
//! changes its frequency from the cycle of the write, if the HSI is the
//! master clock.
//!
//! # The HSE
//!
//! The crystal is a part of the board, which says what its frequency is
//! with [`Config::crystal`](crate::chip::Config::crystal), within what the
//! chip's [`Kind`] allows. HSEEN in CLK_ECKR starts the oscillator, and so
//! does a switch to it. HSERDY is set once it is stable: after tSU(HSE),
//! the crystal's start-up time, and then the HSE cycles that OPT5's HSECNT
//! gives, which the FLASH loads (see [`crate::flash`]). DS6120 rev 15 table
//! 33 has tSU(HSE) "measured from the moment it is enabled (by software) to
//! a stabilized 16 MHz oscillation", and RM0016 rev 14 section 9.1.1 has
//! the HSECNT cycles "inserted before the clock signal is released", so the
//! model counts them after it.
//!
//! The crystal takes OSCIN and OSCOUT, which a port has as PA1 and PA2. A
//! port output on either while the HSE runs faults, see [`crate::gpio`].
//!
//! # Switching the master clock
//!
//! A write of a source to CLK_SWR starts a switch, as section 9.2.2 and
//! figures 22 and 23 have it: SWBSY is set and the target oscillator starts.
//! Once it is ready, with SWEN set, the switch happens: CLK_CMSR takes the
//! source, SWBSY clears and SWIF is set. With SWEN clear, SWIF is set
//! instead, for the target being ready, and the switch happens when the
//! firmware sets SWEN, without setting SWIF again (figure 23). SWIF with
//! SWIEN requests the interrupt. Clearing SWBSY ends a switch, and puts
//! CLK_SWR back to the master clock. CLK_SWR is write-protected while
//! SWBSY is set.
//!
//! TODO: measure on hardware how many cycles a switch takes once the target
//! is ready. The model switches at the first edge of the old clock at or
//! after it.
//!
//! # Not modelled
//!
//! The peripheral clock gates, CLK_PCKENR1 and CLK_PCKENR2, are in what the
//! peripherals share (section 9.5, see [`crate::gate`]). Closing the gate of
//! a peripheral that is running faults, as the model would go on running.
//!
//! What is not modelled faults: a CPU clock slower than fMASTER, the LSI
//! oscillator and switching to it, switching the HSI off, a master clock
//! above 16 MHz, which needs the flash wait state of OPT7 (DS5839 rev 13
//! table 13), which the FLASH refuses, Halt and Active-halt mode with the
//! HSE on or a switch under way, the HSE on a board without a crystal,
//! switching it off during a switch to it, the clock security system, the
//! clock output, trimming the HSI and the SWIM clock. A write to a bit that
//! RM0016 marks reserved faults too.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Size};
use microsim_core::sim::{Time, first};

use crate::description::ModelledRegister;
use crate::shared::Shared;

/// The registers the model implements. RM0016 rev 14, table 19. CLK_SWCR
/// resets to 0xXX, so that reading it before a write faults, and
/// CLK_SWIMCCR to 0bXXXX_XXX0.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ICKR", offset: ICKR, reset: Some(0x01) },
    ModelledRegister { name: "ECKR", offset: ECKR, reset: Some(0x00) },
    ModelledRegister { name: "CMSR", offset: CMSR, reset: Some(HSI) },
    ModelledRegister { name: "SWR", offset: SWR, reset: Some(HSI) },
    ModelledRegister { name: "SWCR", offset: SWCR, reset: None },
    ModelledRegister { name: "CKDIVR", offset: CKDIVR, reset: Some(0x18) },
    ModelledRegister { name: "PCKENR1", offset: PCKENR1, reset: Some(0xFF) },
    ModelledRegister { name: "CSSR", offset: CSSR, reset: Some(0x00) },
    ModelledRegister { name: "CCOR", offset: CCOR, reset: Some(0x00) },
    ModelledRegister { name: "PCKENR2", offset: PCKENR2, reset: Some(0xFF) },
    ModelledRegister { name: "HSITRIMR", offset: HSITRIMR, reset: Some(0x00) },
    ModelledRegister { name: "SWIMCCR", offset: SWIMCCR, reset: Some(0x00) },
];

const ICKR: u32 = 0x00;
const ECKR: u32 = 0x01;
const CMSR: u32 = 0x03;
const SWR: u32 = 0x04;
const SWCR: u32 = 0x05;
const CKDIVR: u32 = 0x06;
const PCKENR1: u32 = 0x07;
const CSSR: u32 = 0x08;
const CCOR: u32 = 0x09;
const PCKENR2: u32 = 0x0A;
const HSITRIMR: u32 = 0x0C;
const SWIMCCR: u32 = 0x0D;

/// The frequency of the HSI RC oscillator. DS6120 rev 15 and DS7147 rev
/// 10, table 34.
pub const HSI_HZ: u64 = 16_000_000;

/// The fastest master clock without the flash wait state of OPT7: "1 wait
/// state is required if fCPU > 16 MHz" (DS5839 rev 13 table 13).
const NO_WAIT_STATE_HZ: u64 = 16_000_000;

/// CLK_CMSR and CLK_SWR's values for the HSI, the LSI and the HSE. RM0016
/// rev 14, sections 9.9.3 and 9.9.4.
const HSI: u8 = 0xE1;
const LSI: u8 = 0xD2;
const HSE: u8 = 0xB4;

// CLK_ICKR's bits. RM0016 rev 14, section 9.9.1.
const REGAH: u8 = 1 << 5;
const LSIEN: u8 = 1 << 3;
const FHWU: u8 = 1 << 2;
const HSIRDY: u8 = 1 << 1;
const HSIEN: u8 = 1 << 0;
/// CLK_ICKR's bits that are not reserved.
const ICKR_BITS: u8 = REGAH | 1 << 4 | LSIEN | FHWU | HSIRDY | HSIEN;

/// CLK_ECKR's HSERDY and HSEEN, the bits that are not reserved. Section
/// 9.9.2.
const HSERDY: u8 = 1 << 1;
const HSEEN: u8 = 1 << 0;

// CLK_SWCR's bits, the bits that are not reserved. Section 9.9.5.
const SWIF: u8 = 1 << 3;
const SWIEN: u8 = 1 << 2;
const SWEN: u8 = 1 << 1;
const SWBSY: u8 = 1 << 0;

/// CLK_CKDIVR's fields. Section 9.9.6.
const HSIDIV: u8 = 0b11 << 3;
const CPUDIV: u8 = 0b111;

/// CLK_CSSR's CSSDIE and CSSEN, and the bits that are not reserved.
/// Section 9.9.9.
const CSSDIE: u8 = 1 << 2;
const CSSEN: u8 = 1 << 0;
const CSSR_BITS: u8 = 0x0F;

/// CLK_CCOR's CCOSEL and CCOEN. Section 9.9.10.
const CCOSEL: u8 = 0b1111 << 1;
const CCOEN: u8 = 1 << 0;
const CCOR_BITS: u8 = 0x7F;

/// CLK_HSITRIMR's HSITRIM, the bits that are not reserved. Section 9.9.11.
const HSITRIM: u8 = 0x0F;

/// The clock controllers of the STM8S, which differ in the fastest HSE
/// crystal they take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Up to 16 MHz, as on the STM8S103, STM8S003 and STM8S105 (DS6120 rev
    /// 15 table 33, DS7147 rev 10 table 33 and DS5855 rev 16 table 32).
    Hse16Mhz,
    /// Up to 24 MHz, as on the STM8S207 (DS5839 rev 13 table 32).
    Hse24Mhz,
}

impl Kind {
    /// The kind that the kind file's variant `variant` names.
    pub fn of(variant: Option<&str>) -> Option<Kind> {
        match variant {
            Some("hse_16_mhz") => Some(Kind::Hse16Mhz),
            Some("hse_24_mhz") => Some(Kind::Hse24Mhz),
            _ => None,
        }
    }

    /// The fastest crystal, fHSE's maximum.
    pub fn max_crystal_hz(self) -> u64 {
        match self {
            Kind::Hse16Mhz => 16_000_000,
            Kind::Hse24Mhz => 24_000_000,
        }
    }
}

/// The HSE crystal or ceramic resonator on the board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crystal {
    pub hz: u64,
    /// tSU(HSE), from HSEEN to a stable oscillation, which "can vary
    /// significantly with the crystal manufacturer" (DS6120 rev 15 table 33
    /// note 4).
    pub start_up: Time,
}

impl Crystal {
    /// The slowest crystal, fHSE's minimum in each of the datasheets.
    pub const MIN_HZ: u64 = 1_000_000;

    /// The typical tSU(HSE), 1 ms in each of the datasheets.
    pub const TYPICAL_START_UP: Time = Time::from_ms(1);

    /// A crystal of `hz` with the typical start-up time.
    pub fn new(hz: u64) -> Crystal {
        Crystal { hz, start_up: Crystal::TYPICAL_START_UP }
    }

    /// Why a chip of kind `kind` does not take this crystal, if it does
    /// not.
    pub fn check(self, kind: Kind) -> Result<(), String> {
        let max = kind.max_crystal_hz();
        if !(Crystal::MIN_HZ..=max).contains(&self.hz) {
            return Err(format!(
                "an HSE crystal of {} Hz, outside the {} to {} Hz of its datasheet",
                self.hz,
                Crystal::MIN_HZ,
                max
            ));
        }
        Ok(())
    }
}

/// The HSE cycles of HSECNT, OPT5, in halves of a cycle, if the datasheets
/// give the value. DS6120 rev 15 table 12, DS7147 rev 10 table 13, DS5855
/// rev 16 table 12 and DS5839 rev 13 table 13.
pub fn stabilisation_halves(hsecnt: u8) -> Option<u64> {
    match hsecnt {
        0x00 => Some(2 * 2048),
        0xB4 => Some(2 * 128),
        0xD2 => Some(2 * 8),
        0xE1 => Some(1),
        _ => None,
    }
}

/// A source of the master clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Hsi,
    Hse,
}

impl Source {
    /// Its value in CLK_CMSR and CLK_SWR.
    fn code(self) -> u8 {
        match self {
            Source::Hsi => HSI,
            Source::Hse => HSE,
        }
    }
}

/// The registers and the oscillators.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    irq: u32,
    crystal: Option<Crystal>,
    /// CLK_ICKR's REGAH and FHWU, which matter only in Halt and Active-halt
    /// mode.
    ickr: u8,
    /// When the HSE is ready, while it is on.
    hse: Option<Time>,
    /// The master clock, CLK_CMSR.
    master: Source,
    /// The source a switch is to, while SWBSY is set, which CLK_SWR reads.
    target: Option<Source>,
    /// The target of the switch under way is ready, and SWIF has said so.
    ready: bool,
    /// CLK_SWCR has been written, so that its reserved bits are defined.
    swcr_written: bool,
    swif: bool,
    swien: bool,
    swen: bool,
    ckdivr: u8,
    /// CLK_CSSR's CSSDIE, which nothing raises a request for.
    cssr: u8,
    /// CLK_CCOR's CCOSEL, while the clock output is off.
    ccor: u8,
}

pub type Clk = Async<Regs>;

/// The clock controller at `base`, requesting IRQ `irq`, with `crystal` on
/// the board, as after reset.
pub fn new(base: u32, irq: u32, crystal: Option<Crystal>) -> Clk {
    let regs = Regs {
        base,
        irq,
        crystal,
        ickr: 0,
        hse: None,
        master: Source::Hsi,
        target: None,
        ready: false,
        swcr_written: false,
        swif: false,
        swien: false,
        swen: false,
        ckdivr: 0x18,
        cssr: 0,
        ccor: 0,
    };
    Async::new(regs, behaviour)
}

/// Carry a switch on as its target becomes ready. Wake for that, after
/// each write, and when the chip's clock changes, which moves the cycle at
/// which the target is ready.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = match cx.access(Regs::switch) {
            Ok(wake) => wake,
            Err(fault) => {
                cx.fault(fault);
                None
            }
        };
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// A write that sets a reserved bit.
const RESERVED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "setting a reserved bit of a CLK register" };

/// CLK_SWIMCCR, which only SWIM uses.
const SWIM_CLOCK: PeripheralFault =
    PeripheralFault::Unmodelled { what: "the SWIM clock (CLK_SWIMCCR)" };

impl Regs {
    /// Whether the main voltage regulator is off in Active-halt mode,
    /// CLK_ICKR's REGAH. Section 9.9.1.
    pub fn regulator_off_in_active_halt(&self) -> bool {
        self.ickr & REGAH != 0
    }

    /// The frequency of `source`.
    fn hz(&self, source: Source) -> u64 {
        match source {
            Source::Hsi => HSI_HZ >> ((self.ckdivr & HSIDIV) >> 3),
            Source::Hse => self.crystal.expect("the HSE runs only with a crystal").hz,
        }
    }

    /// Switch if the target is ready by the cycle being processed and SWEN
    /// is set, or say that it is ready, or give the cycle at which it is.
    fn switch(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(target) = self.target else { return Ok(None) };
        let ready = match target {
            Source::Hsi => Time::ZERO,
            Source::Hse => self.hse.expect("a switch to the HSE starts it"),
        };
        if ready > cx.clock.time_of_edge(cx.cycle) {
            return Ok(Some(cx.clock.edge_at_or_after(ready)));
        }
        if !self.swen {
            self.swif |= !std::mem::replace(&mut self.ready, true);
            return Ok(None);
        }
        let hz = self.hz(target);
        if hz > NO_WAIT_STATE_HZ {
            return Err(PeripheralFault::Unmodelled {
                what: "a master clock above 16 MHz, which needs the flash wait state of OPT7",
            });
        }
        // SWIF says that the switch happened, unless it said that the
        // target was ready (figures 22 and 23).
        self.swif |= !self.ready;
        (self.master, self.target, self.ready) = (target, None, false);
        if hz != cx.clock.hz() {
            cx.set_frequency(cx.cycle, hz);
        }
        Ok(None)
    }

    /// Start the HSE, unless it runs: it is ready after the crystal's
    /// start-up time and HSECNT's cycles.
    fn start_hse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(crystal) = self.crystal else {
            return Err(PeripheralFault::Unmodelled {
                what: "the HSE on a board without a crystal (CLK_ECKR.HSEEN)",
            });
        };
        if self.hse.is_some() {
            return Ok(());
        }
        if cx.shared::<Shared>().oscillator_pins_driven {
            return Err(PeripheralFault::Unmodelled {
                what: "the HSE while a port drives OSCIN or OSCOUT as an output",
            });
        }
        let hsecnt = cx.shared::<Shared>().hsecnt;
        let halves = stabilisation_halves(hsecnt).expect("the FLASH loads a defined HSECNT");
        let stabilisation = Time::from_ps(halves * 500_000_000_000 / crystal.hz);
        let now = cx.clock.time_of_edge(cx.cycle);
        self.hse = Some(now + crystal.start_up + stabilisation);
        cx.shared_mut::<Shared>().hse_on = true;
        Ok(())
    }

    /// Stop the HSE, as HSEEN cleared does, unless it cannot be.
    fn stop_hse(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.target == Some(Source::Hse) {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing CLK_ECKR.HSEEN during a switch to the HSE",
            });
        }
        // HSEEN "cannot be cleared when HSE is selected as clock master"
        // (section 9.9.2).
        if self.master != Source::Hse && self.hse.take().is_some() {
            cx.shared_mut::<Shared>().hse_on = false;
        }
        Ok(())
    }

    fn offset(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "an access to CLK wider than a byte" });
        }
        Ok(addr - self.base)
    }

    /// The register at `offset`, as the core reads it at `now`.
    fn value(&self, offset: u32, now: Time, shared: &Shared) -> Result<u8, PeripheralFault> {
        Ok(match offset {
            // The HSI is on and ready: it is released only once it is
            // ready, section 9.1.2. The reset value 0x01 is from before
            // that.
            ICKR => self.ickr | HSIRDY | HSIEN,
            ECKR => match self.hse {
                Some(ready) if ready <= now => HSEEN | HSERDY,
                Some(_) => HSEEN,
                None => 0,
            },
            CMSR => self.master.code(),
            SWR => self.target.unwrap_or(self.master).code(),
            SWCR if !self.swcr_written => {
                return Err(PeripheralFault::Undefined {
                    what: "CLK_SWCR before it is written, as RM0016 rev 14 resets it to 0xXX",
                });
            }
            SWCR => {
                let bit = |set: bool, bit: u8| if set { bit } else { 0 };
                bit(self.swif, SWIF)
                    | bit(self.swien, SWIEN)
                    | bit(self.swen, SWEN)
                    | bit(self.target.is_some(), SWBSY)
            }
            CKDIVR => self.ckdivr,
            PCKENR1 => shared.gates[0],
            PCKENR2 => shared.gates[1],
            CSSR => self.cssr,
            CCOR => self.ccor,
            HSITRIMR => 0,
            SWIMCCR => return Err(SWIM_CLOCK),
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        })
    }

    /// Start a switch to the source `value` selects, unless one is under
    /// way, as CLK_SWR is then write-protected (section 9.9.4).
    fn write_swr(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.target.is_some() {
            return Ok(());
        }
        let target = match value {
            HSI => Source::Hsi,
            HSE => Source::Hse,
            LSI => {
                return Err(PeripheralFault::Unmodelled {
                    what: "switching the master clock to the LSI (CLK_SWR)",
                });
            }
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "a value of CLK_SWR that selects no clock",
                });
            }
        };
        if target == Source::Hse {
            self.start_hse(cx)?;
        }
        (self.target, self.ready) = (Some(target), false);
        Ok(())
    }

    /// CLK_SWCR, whose reserved bits are clear in `value`.
    fn write_swcr(&mut self, value: u8) {
        self.swcr_written = true;
        // SWIF is cleared by writing 0, section 9.9.5.
        self.swif &= value & SWIF != 0;
        self.swien = value & SWIEN != 0;
        self.swen = value & SWEN != 0;
        // Clearing SWBSY ends the switch, and "will restore the CLK_SWR
        // register to its previous content" (section 9.2.2). Setting it
        // does nothing.
        if value & SWBSY == 0 {
            (self.target, self.ready) = (None, false);
        }
    }

    fn write_register(
        &mut self,
        offset: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let reserved = |bits: u8| if value & !bits != 0 { Err(RESERVED) } else { Ok(()) };
        match offset {
            ICKR => {
                reserved(ICKR_BITS)?;
                if value & LSIEN != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the LSI oscillator (CLK_ICKR.LSIEN)",
                    });
                }
                // HSIEN "cannot be cleared when HSI is selected as clock
                // master", section 9.9.1, and the ready flags are read-only.
                if value & HSIEN == 0 && self.master != Source::Hsi {
                    return Err(PeripheralFault::Unmodelled {
                        what: "switching the HSI off (CLK_ICKR.HSIEN)",
                    });
                }
                self.ickr = value & (REGAH | FHWU);
            }
            ECKR => {
                // HSERDY is read-only.
                reserved(HSERDY | HSEEN)?;
                match value & HSEEN != 0 {
                    true => self.start_hse(cx)?,
                    false => self.stop_hse(cx)?,
                }
            }
            // Read-only, section 9.9.3.
            CMSR => {}
            SWR => self.write_swr(value, cx)?,
            SWCR => {
                reserved(SWIF | SWIEN | SWEN | SWBSY)?;
                self.write_swcr(value);
            }
            CKDIVR => {
                reserved(HSIDIV | CPUDIV)?;
                if value & CPUDIV != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a CPU clock slower than fMASTER (CLK_CKDIVR.CPUDIV)",
                    });
                }
                self.ckdivr = value;
                let hz = self.hz(self.master);
                if hz != cx.clock.hz() {
                    cx.set_frequency(cx.cycle, hz);
                }
            }
            PCKENR1 => set_gates(cx, 0, value)?,
            PCKENR2 => set_gates(cx, 1, value)?,
            CSSR => {
                reserved(CSSR_BITS)?;
                if value & CSSEN != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the clock security system (CLK_CSSR.CSSEN)",
                    });
                }
                // CSSD is cleared by writing 0 and is never set, as the CSS
                // is off, and AUX is read-only.
                self.cssr = value & CSSDIE;
            }
            CCOR => {
                reserved(CCOR_BITS)?;
                if value & CCOEN != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the configurable clock output (CLK_CCOR.CCOEN)",
                    });
                }
                // CCOBSY and CCORDY are read-only, and clear as the output
                // is off.
                self.ccor = value & CCOSEL;
            }
            HSITRIMR => {
                reserved(HSITRIM)?;
                if value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "trimming the HSI (CLK_HSITRIMR)",
                    });
                }
            }
            SWIMCCR => return Err(SWIM_CLOCK),
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }
}

/// Set the gates of CLK_PCKENR1, `register` 0, or CLK_PCKENR2, 1.
fn set_gates(cx: &mut BusCx, register: usize, value: u8) -> Result<(), PeripheralFault> {
    let shared = cx.shared::<Shared>();
    if shared.held[register] & !value != 0 {
        return Err(PeripheralFault::Unmodelled {
            what: "stopping the clock of a running peripheral (CLK_PCKENRx)",
        });
    }
    if shared.gates[register] != value {
        cx.shared_mut::<Shared>().gates[register] = value;
    }
    Ok(())
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size)?;
        let now = cx.clock.time_of_edge(cx.cycle);
        self.value(offset, now, cx.shared::<Shared>()).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, size)?;
        self.write_register(offset, value as u8, cx)
    }

    /// HSERDY depends on the time, which a peek does not have.
    fn peek(&self, addr: u32, size: Size, cx: &PeekCx) -> Option<u32> {
        let offset = self.offset(addr, size).ok()?;
        if offset == ECKR && self.hse.is_some() {
            return None;
        }
        self.value(offset, Time::ZERO, cx.shared::<Shared>()).ok().map(u32::from)
    }
}

impl Registers for Regs {
    /// SWIF with SWIEN requests the interrupt. Section 9.8.
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.swif && self.swien { 1 << self.irq } else { 0 }
    }

    /// Halt and Active-halt mode stop the oscillators other than the LSI
    /// (RM0016 rev 14 sections 10.2.2 and 10.2.3), and the model has the
    /// HSI as the master clock as the chip wakes.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() {
            if self.hse.is_some() {
                return Err(PeripheralFault::Unmodelled {
                    what: "Halt or Active-halt mode with the HSE on",
                });
            }
            if self.target.is_some() {
                return Err(PeripheralFault::Unmodelled {
                    what: "Halt or Active-halt mode during a clock switch",
                });
            }
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
