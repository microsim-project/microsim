//! The EEPROM: reads, writes, and the EEPROM Ready interrupt.
//!
//! Sections are those of DS40002061B, 8.4 and 8.6. The same is in DS40002065A
//! sections 8.4 and 8.6, DS40002211A sections 8.3 and 9.2, Atmel-7766J section
//! 5.3, and Atmel-7799E sections 7.3 and 7.5.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]), whose
//! function sees each write through.
//!
//! # Reads
//!
//! Writing EERE reads the byte at EEAR into EEDR at once, and halts the CPU
//! for four cycles before the next instruction (section 8.6.3). EEAR keeps
//! only the bits the EEPROM's size needs. Microchip's simulator core agrees
//! with both, and with the rest of what reads do.
//!
//! The datasheet leaves EEAR undefined until it is written. Microchip's
//! core starts it at 0, but firmware that relies on that could read any
//! address on the chip, so a read of EEAR or an access to the EEPROM before
//! then is a fault.
//!
//! # Writes
//!
//! A write of EECR with EEMPE set and EEPE clear sets EEMPE for four cycles. A
//! write of EEPE within them writes EEDR to the byte at EEAR, and halts the CPU
//! for two cycles. Without EEMPE it does nothing. EEMPE written together with
//! EEPE is not set, as step 5 of the procedure in section 8.6.3 has it written
//! "while writing a zero to EEPE", and as in Microchip's core.
//!
//! EEPM selects what is done, and which of [`Times`] it takes (table 8-1): the
//! byte is erased and written, only erased, or only written. Erased, it is
//! 0xFF. The byte changes once the time is over, and EEPE is set until then.
//! The calibrated RC oscillator times it, whatever the system clock.
//!
//! Meanwhile EEAR and EEPM keep what they have, whatever is written to them
//! (section 8.6.3). SPM does nothing then either, and the EEPROM cannot be
//! written while SPM programs the flash: see [`crate::spm`].
//!
//! What the datasheets leave open of a write, an ATmega2560 on an Elegoo Mega
//! 2560 board settles (`tests/firmware/eeprom.c`):
//!
//! - a read during a write does nothing: EEDR keeps what it holds
//! - another start during a write does nothing, and the write ends when it
//!   would have
//! - a write of EEDR during a write leaves the byte as the write started
//! - a write only gives the byte ANDed with EEDR, as it clears bits and sets
//!   none
//!
//! A reset does not end a write: "the write operation will be completed
//! provided that the power supply voltage is sufficient" (section 8.4.2). EEPE
//! and EEPM stay set until it is over.
//!
//! What the datasheets do not say faults:
//!
//! - a write with EEPM at 11, "Reserved for future use"
//! - a write while SPM programs the flash, and one along with a read
//! - a loss of the supply during a write
//! - a sleep mode that stops the main clock during a write
//!
//! On the ATtiny13A "writing the EEPROM at VCC below 1.9V might fail"
//! (DS80000857A section 2.2.1), so a write that starts there is a finding, and
//! goes on.
//!
//! # The interrupt
//!
//! The EEPROM Ready interrupt "generates a constant interrupt when EEPE is
//! cleared", so it is requested while EERIE is set and nothing is written.
//!
//! Erased EEPROM reads as 0xFF. Firmware can bring contents of its own in
//! an ELF `.eeprom` section, and a test can set them with
//! [`Eeprom::contents_mut`].
// TODO: confirm the read's timing on hardware, and when EEMPE clears.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::Rails;
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::Shared;
use crate::layout::{Layout, ModelledRegister};
use crate::rc::{Programming, Trim};
use crate::sleep::Mode;

const EECR: u16 = 0x3F;
const EEDR: u16 = 0x40;
const EEARL: u16 = 0x41;
const EEARH: u16 = 0x42;

/// EEPROM Programming Mode, EEPROM Ready Interrupt Enable, EEPROM Master
/// Write Enable, EEPROM Write Enable and EEPROM Read Enable.
const EEPM: u8 = 0x30;
const EERIE: u8 = 0x08;
const EEMPE: u8 = 0x04;
const EEPE: u8 = 0x02;
const EERE: u8 = 0x01;

/// Section 8.6.3: "When the EEPROM is read, the CPU is halted for four
/// cycles before the next instruction is executed."
const READ_HALT: u64 = 4;

/// Section 8.6.3: "When EEPE has been set, the CPU is halted for two cycles
/// before the next instruction is executed."
const WRITE_HALT: u64 = 2;

/// Section 8.6.3: "When EEMPE has been written to one by software, hardware
/// clears the bit to zero after four clock cycles." An EEPE written at the last
/// of them still counts, as in Microchip's core.
const EEMPE_CYCLES: u64 = 4;

/// Where an ELF file has the EEPROM's contents: avr-gcc links the
/// `.eeprom` section at this address.
pub const ELF_ADDRESS: u32 = 0x81_0000;

/// How long each programming mode of EEPM takes: table 8-1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Times {
    /// EEPM at 00.
    pub erase_and_write: Time,
    /// EEPM at 01.
    pub erase: Time,
    /// EEPM at 10.
    pub write: Time,
}

/// A write under way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Write {
    address: u16,
    /// What the byte holds once it is over.
    byte: u8,
    programming: Programming,
}

/// The EEPROM and its registers, as on the ATmega328P by default.
#[derive(Clone, Debug)]
pub struct Eeprom {
    contents: Vec<u8>,
    eear: u16,
    /// The bits of EEAR that can be written. The others read as zero.
    eear_bits: u16,
    /// The bits of EEAR written since reset. The rest are undefined.
    eear_written: u16,
    eedr: u8,
    /// EEPM and EERIE. `eempe_until` and `writing` give EEMPE and EEPE, and the
    /// other bits read as zero.
    eecr: u8,
    /// EERIE before the last write to EECR, and the edge of that write.
    eerie_before: bool,
    written_at: u64,
    /// While EEMPE is set: the first cycle in which it is clear again.
    eempe_until: Option<u64>,
    writing: Option<Write>,
    /// The cycle in which EEPE last cleared. The interrupt is requested from
    /// the next.
    cleared_at: u64,
    /// The supply was lost during a write.
    cut_short: bool,
    /// The supply, and the lowest voltage of it at which a write is sure to
    /// work, where that is above the chip's own.
    least: Option<(Rails, f64)>,
    times: Times,
    layout: Layout,
    vector: u32,
}

/// The EEPROM as a peripheral.
pub fn placed(eeprom: Eeprom) -> Async<Eeprom> {
    Async::new(eeprom, behaviour)
}

/// See each write through, one that a reset came into too.
async fn behaviour(cx: Cx<Eeprom>) {
    if cx.regs(|eeprom| eeprom.cut_short) {
        return cx.fault(PeripheralFault::Undefined {
            what: "a loss of the supply during an EEPROM write",
        });
    }
    loop {
        if cx.regs(|eeprom| eeprom.writing.is_some()) {
            until_programmed(&cx, |eeprom| {
                &mut eeprom.writing.as_mut().expect("a write is under way").programming
            })
            .await;
            cx.access(Eeprom::finish);
        } else {
            cx.written().await;
        }
    }
}

/// Wait until the first edge of the clock at the end of `programming` or after
/// it, however that clock and the RC oscillator change meanwhile.
///
/// The RC oscillator does not change alone: see [`System`](crate::system).
pub(crate) async fn until_programmed<R: Registers>(
    cx: &Cx<R>,
    programming: impl Fn(&mut R) -> &mut Programming,
) {
    loop {
        let end = cx.access(|regs, bus| {
            let programming = programming(regs);
            programming.follow(bus.time(), bus.shared::<Shared>().rc);
            programming.end()
        });
        let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
        if cx.now() >= cycle {
            break;
        }
        first([cx.until(cycle), cx.clock_changed()]).await;
    }
}

/// Report `by`, a write that starts, if the RC oscillator is too fast to time
/// it.
pub(crate) fn report_too_fast(trim: Trim, by: &'static str, cx: &mut BusCx) {
    if trim.is_too_fast() {
        let (kind, time) = (FindingKind::ClockFrequency, cx.time());
        cx.report(Finding { kind, net: None, time, by, component: () });
    }
}

impl Eeprom {
    /// The registers the model implements. EEAR has no value until it is
    /// written: reading it before is a fault.
    pub(crate) const EEAR: ModelledRegister =
        ModelledRegister { name: "EEAR", bytes: &[EEARL, EEARH], reset: None };
    /// In place of [`Eeprom::EEAR`] on a chip without EEARH.
    pub(crate) const EEARL: ModelledRegister =
        ModelledRegister { name: "EEARL", bytes: &[EEARL], reset: None };
    pub(crate) const EEDR: ModelledRegister =
        ModelledRegister { name: "EEDR", bytes: &[EEDR], reset: Some(0) };
    pub(crate) const EECR: ModelledRegister =
        ModelledRegister { name: "EECR", bytes: &[EECR], reset: Some(0) };

    /// An erased EEPROM of `size` bytes, a power of two that EEAR's 16 bits
    /// address, with its registers where a device has them, the EEPROM Ready
    /// interrupt at `vector`, and writes that take `times`.
    pub(crate) fn new(size: usize, layout: Layout, vector: u32, times: Times) -> Self {
        assert!(size.is_power_of_two() && size <= 0x1_0000, "an EEPROM of {size} bytes");
        Eeprom {
            contents: vec![0xFF; size],
            eear: 0,
            eear_bits: (size - 1) as u16,
            eear_written: 0,
            eedr: 0,
            eecr: 0,
            eerie_before: false,
            written_at: 0,
            eempe_until: None,
            writing: None,
            cleared_at: 0,
            cut_short: false,
            least: None,
            times,
            layout,
            vector,
        }
    }

    /// The same, with `bits` the bits of EEAR that can be written, where
    /// EEAR has more than address the EEPROM, as on the ATmega32U4
    /// (Atmel-7766J section 5.3.2).
    ///
    /// Panics if `bits` do not cover the EEPROM's addresses.
    pub(crate) fn with_eear_bits(mut self, bits: u16) -> Self {
        let size = self.contents.len();
        assert_eq!(bits & self.mask(), self.mask(), "EEAR bits {bits:#x} for {size} bytes");
        self.eear_bits = bits;
        self
    }

    /// The same, with a write that starts below `volts` between `rails` a
    /// finding.
    pub(crate) fn with_least_voltage(mut self, rails: Rails, volts: f64) -> Self {
        self.least = Some((rails, volts));
        self
    }

    /// What the EEPROM holds.
    pub fn contents(&self) -> &[u8] {
        &self.contents
    }

    /// What the EEPROM holds, to change from outside, as a programmer does.
    pub fn contents_mut(&mut self) -> &mut [u8] {
        &mut self.contents
    }

    /// The bits of EEAR that address the EEPROM.
    fn mask(&self) -> u16 {
        (self.contents.len() - 1) as u16
    }

    /// EEAR, if all of `bits` that address the EEPROM have been written.
    fn eear(&self, bits: u16, what: &'static str) -> Result<u16, PeripheralFault> {
        if bits & self.mask() & !self.eear_written != 0 {
            return Err(PeripheralFault::Undefined { what });
        }
        Ok(self.eear)
    }

    /// EEAR and the byte of the EEPROM there, for the access `what`.
    fn addressed(
        &self,
        what: &'static str,
        past: &'static str,
    ) -> Result<(u16, u8), PeripheralFault> {
        let address = self.eear(0xFFFF, what)?;
        // Atmel-7766J section 5.3.2 does not say what an access past the end
        // of the EEPROM does.
        let byte = self.contents.get(usize::from(address));
        let byte = byte.ok_or(PeripheralFault::Unmodelled { what: past })?;
        Ok((address, *byte))
    }

    fn eecr_read(&self, cycle: u64) -> u8 {
        let eempe = self.eempe_until.is_some_and(|until| cycle < until);
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        self.eecr | bit(eempe, EEMPE) | bit(self.writing.is_some(), EEPE)
    }

    fn eecr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let armed = self.eempe_until.take().is_some_and(|until| cx.cycle <= until);
        self.eerie_before = self.eerie(cx.cycle);
        self.written_at = cx.cycle;
        // "While EEPE is set, any write to EEPMn will be ignored."
        let kept = if self.writing.is_some() { self.eecr & EEPM } else { value & EEPM };
        self.eecr = kept | value & EERIE;
        self.show_eerie(cx)?;

        let undefined = |what| Err(PeripheralFault::Undefined { what });
        // Neither a read nor another start does anything during a write.
        // TODO: measure whether the read halts the CPU, as one does otherwise.
        if self.writing.is_some() {
            return Ok(());
        }
        if armed && value & EEPE != 0 {
            if value & EERE != 0 {
                return undefined("an EEPROM read and write at once");
            }
            return self.start(cx);
        }
        if value & (EEMPE | EEPE) == EEMPE {
            self.eempe_until = Some(cx.cycle + EEMPE_CYCLES);
        }
        if value & EERE != 0 {
            let what = "an EEPROM read before EEARL and EEARH were written";
            (_, self.eedr) = self.addressed(what, "an EEPROM read past its end")?;
            cx.core_halt(READ_HALT);
        }
        Ok(())
    }

    /// Tell self-programming whether EERIE is set.
    ///
    /// Section 8.6.3: the interrupt "will not be generated during EEPROM write
    /// or SPM". Without a model of the latter, enabling it then faults.
    fn show_eerie(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let enabled = self.eecr & EERIE != 0;
        let shared = cx.shared::<Shared>();
        if shared.eeprom_ready_enabled != enabled {
            if enabled && shared.flash_busy {
                return Err(PeripheralFault::Unmodelled {
                    what: "enabling the EEPROM Ready interrupt while SPM programs the flash",
                });
            }
            cx.shared_mut::<Shared>().eeprom_ready_enabled = enabled;
        }
        Ok(())
    }

    /// Start to write EEDR to the byte at EEAR, as EEPM says.
    fn start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        if cx.shared::<Shared>().flash_busy {
            return undefined("an EEPROM write while SPM programs the flash");
        }
        let what = "an EEPROM write before EEARL and EEARH were written";
        let (address, old) = self.addressed(what, "an EEPROM write past its end")?;
        let (byte, time) = match (self.eecr & EEPM) >> 4 {
            0b00 => (self.eedr, self.times.erase_and_write),
            0b01 => (0xFF, self.times.erase),
            0b10 => (self.eedr & old, self.times.write),
            _ => return undefined("an EEPROM write with the reserved mode of EEPM"),
        };
        if let Some((rails, least)) = self.least {
            let volts = cx.nets.voltage(rails.vcc, rails.gnd);
            if volts.is_some_and(|volts| volts < least) {
                let by = "an EEPROM write at a voltage at which it might fail";
                let (kind, time) = (FindingKind::SupplyRange, cx.time());
                cx.report(Finding { kind, net: Some(rails.vcc), time, by, component: () });
            }
        }
        let trim = cx.shared::<Shared>().rc;
        report_too_fast(trim, "an EEPROM write", cx);
        let programming = Programming::new(cx.time(), time, trim);
        self.writing = Some(Write { address, byte, programming });
        let shared = cx.shared_mut::<Shared>();
        shared.eeprom_busy = true;
        shared.eeprom_writes = shared.eeprom_writes.wrapping_add(1);
        cx.core_halt(WRITE_HALT);
        Ok(())
    }

    /// The write under way is over.
    fn finish(&mut self, cx: &mut BusCx) {
        let write = self.writing.take().expect("a write is under way");
        self.contents[usize::from(write.address)] = write.byte;
        self.cleared_at = cx.cycle;
        cx.shared_mut::<Shared>().eeprom_busy = false;
    }

    /// Whether EERIE is set at the edge `cycle`.
    fn eerie(&self, cycle: u64) -> bool {
        if cycle > self.written_at { self.eecr & EERIE != 0 } else { self.eerie_before }
    }
}

impl MemoryMapped for Eeprom {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let byte = match self.layout.model(addr as u16) {
            EEARL => self.eear(0x00FF, "a read of EEARL before it was written")? as u8,
            EEARH => (self.eear(0xFF00, "a read of EEARH before it was written")? >> 8) as u8,
            EEDR => self.eedr,
            EECR => self.eecr_read(cx.cycle),
            _ => unreachable!("not an EEPROM register: {addr:#x}"),
        };
        Ok(byte.into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let value = value as u8;
        match self.layout.model(addr as u16) {
            // Section 8.6.3: during a write "it is neither possible to read the
            // EEPROM, nor to change the EEAR Register".
            EEARL | EEARH if self.writing.is_some() => {}
            EEARL => {
                self.eear = (self.eear & 0xFF00 | u16::from(value)) & self.eear_bits;
                self.eear_written |= 0x00FF;
            }
            EEARH => {
                self.eear = (self.eear & 0x00FF | u16::from(value) << 8) & self.eear_bits;
                self.eear_written |= 0xFF00;
            }
            // A write under way has its byte already.
            EEDR => self.eedr = value,
            EECR => self.eecr_write(value, cx)?,
            _ => unreachable!("not an EEPROM register: {addr:#x}"),
        }
        Ok(())
    }
}

impl Registers for Eeprom {
    /// EEPROM Ready, while EERIE is set and EEPE clear, from the cycle after
    /// EEPE cleared.
    fn interrupts(&self, cycle: u64) -> u64 {
        let ready = self.eerie(cycle) && self.writing.is_none() && cycle > self.cleared_at;
        u64::from(ready) << self.vector
    }

    /// The interrupt wakes the chip from idle and ADC noise reduction mode, so
    /// a write goes on in them. Of the modes that stop the main clock the
    /// datasheet does not say whether it does.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if self.writing.is_some() && mode.and_then(Mode::of).is_some_and(Mode::stops_main_clock) {
            return Err(PeripheralFault::Undefined {
                what: "a sleep mode that stops the main clock during an EEPROM write",
            });
        }
        Ok(false)
    }

    /// The registers as built, EEAR undefined again. The EEPROM keeps what
    /// it holds: it is non-volatile. A write goes on, and with it EEPM: "During
    /// reset, the EEPMn bits will be reset to 0b00 unless the EEPROM is busy
    /// programming" (section 8.6.3).
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        let contents = std::mem::take(&mut self.contents);
        let (eepm, writing, cut_short) = (self.eecr & EEPM, self.writing, self.cut_short);
        self.clone_from(initial);
        self.contents = contents;
        self.cut_short = cut_short || writing.is_some() && cause == Reset::PowerOn;
        if writing.is_some() && !self.cut_short {
            (self.writing, self.eecr) = (writing, eepm);
            cx.shared_mut::<Shared>().eeprom_busy = true;
        }
    }
}

#[cfg(test)]
mod tests;
