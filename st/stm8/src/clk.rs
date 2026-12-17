//! The clock controller, CLK. RM0016 rev 14, chapter 9.
//!
//! The master clock, fMASTER, is the HSI RC oscillator of 16 MHz divided
//! by CLK_CKDIVR's HSIDIV, 8 after reset (sections 9.1.2 and 9.2.1). It
//! clocks the peripherals, and the CPU through CPUDIV (section 9.4). The
//! chip's clock is fMASTER: a write to HSIDIV changes its frequency from the
//! cycle of the write.
//!
//! The peripheral clock gates, CLK_PCKENR1 and CLK_PCKENR2, are in what the
//! peripherals share (section 9.5, see [`crate::gate`]). Closing the gate of
//! a peripheral that is running faults, as the model would go on running.
//!
//! What is not modelled faults: a CPU clock slower than fMASTER, the HSE
//! and LSI oscillators and switching to them, the clock security system,
//! the clock output, trimming the HSI and the SWIM clock. A write to a bit
//! that RM0016 marks reserved faults too.
//!
//! The registers only hold values: nothing happens over time.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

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

/// CLK_CMSR and CLK_SWR's value for the HSI. RM0016 rev 14, section 9.9.3.
const HSI: u8 = 0xE1;

// CLK_ICKR's bits. RM0016 rev 14, section 9.9.1.
const REGAH: u8 = 1 << 5;
const LSIEN: u8 = 1 << 3;
const FHWU: u8 = 1 << 2;
const HSIRDY: u8 = 1 << 1;
const HSIEN: u8 = 1 << 0;
/// CLK_ICKR's bits that are not reserved.
const ICKR_BITS: u8 = REGAH | 1 << 4 | LSIEN | FHWU | HSIRDY | HSIEN;

/// CLK_ECKR's HSEEN, and the bits that are not reserved. Section 9.9.2.
const HSEEN: u8 = 1 << 0;
const ECKR_BITS: u8 = 0b11;

/// CLK_SWCR's bits that are not reserved. Section 9.9.5.
const SWCR_BITS: u8 = 0x0F;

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

/// The clock controller.
#[derive(Clone, Debug)]
pub struct Clk {
    base: u32,
    /// CLK_ICKR's REGAH and FHWU, which matter only in Halt and Active-halt
    /// mode.
    ickr: u8,
    /// CLK_SWCR, once a write has defined it.
    swcr: Option<u8>,
    ckdivr: u8,
    /// CLK_CSSR's CSSDIE, which nothing raises a request for.
    cssr: u8,
    /// CLK_CCOR's CCOSEL, while the clock output is off.
    ccor: u8,
}

impl Clk {
    /// The registers at `base`, as after reset.
    pub fn new(base: u32) -> Clk {
        Clk { base, ickr: 0, swcr: None, ckdivr: 0x18, cssr: 0, ccor: 0 }
    }

    /// Whether the main voltage regulator is off in Active-halt mode,
    /// CLK_ICKR's REGAH. Section 9.9.1.
    pub fn regulator_off_in_active_halt(&self) -> bool {
        self.ickr & REGAH != 0
    }

    /// fMASTER: the HSI divided by HSIDIV.
    pub fn master_hz(&self) -> u64 {
        HSI_HZ >> ((self.ckdivr & HSIDIV) >> 3)
    }

    fn offset(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: "an access to CLK wider than a byte" });
        }
        Ok(addr - self.base)
    }
}

/// A write that sets a reserved bit.
const RESERVED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "setting a reserved bit of a CLK register" };

impl MemoryMapped for Clk {
    #[expect(
        clippy::match_same_arms,
        reason = "one arm per register, in the order of the register map"
    )]
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match self.offset(addr, size)? {
            // The HSI is on and ready: it is the master clock, which is
            // released only once it is ready, section 9.1.2. The reset
            // value 0x01 is from before that.
            ICKR => self.ickr | HSIRDY | HSIEN,
            // The HSE is off.
            ECKR => 0,
            CMSR | SWR => HSI,
            SWCR => self.swcr.ok_or(PeripheralFault::Undefined {
                what: "CLK_SWCR before it is written, as RM0016 rev 14 resets it to 0xXX",
            })?,
            CKDIVR => self.ckdivr,
            PCKENR1 => cx.shared::<Shared>().gates[0],
            PCKENR2 => cx.shared::<Shared>().gates[1],
            CSSR => self.cssr,
            CCOR => self.ccor,
            HSITRIMR => 0,
            SWIMCCR => return Err(SWIM_CLOCK),
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, size)?;
        let value = value as u8;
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
                self.ickr = value & (REGAH | FHWU);
            }
            ECKR => {
                reserved(ECKR_BITS)?;
                if value & HSEEN != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the HSE oscillator (CLK_ECKR.HSEEN)",
                    });
                }
            }
            // Read-only, section 9.9.3.
            CMSR => {}
            SWR => return Err(SWITCH),
            SWCR => {
                reserved(SWCR_BITS)?;
                if value != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the clock switch (CLK_SWCR)",
                    });
                }
                // No switch, no flag and no interrupt: what the firmware
                // asks for, and what a switch that is not modelled leaves.
                self.swcr = Some(0);
            }
            CKDIVR => {
                reserved(HSIDIV | CPUDIV)?;
                if value & CPUDIV != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a CPU clock slower than fMASTER (CLK_CKDIVR.CPUDIV)",
                    });
                }
                let before = self.master_hz();
                self.ckdivr = value;
                if self.master_hz() != before {
                    cx.set_frequency(cx.cycle, self.master_hz());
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
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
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

/// CLK_SWIMCCR, which only SWIM uses.
const SWIM_CLOCK: PeripheralFault =
    PeripheralFault::Unmodelled { what: "the SWIM clock (CLK_SWIMCCR)" };
const SWITCH: PeripheralFault =
    PeripheralFault::Unmodelled { what: "switching the master clock (CLK_SWR)" };

impl Peripheral for Clk {
    fn poll(&mut self, _: &mut BusCx) {}

    /// The registers go back to their values after reset. The chip puts its
    /// clock back to the frequency at power-on, HSI/8, itself.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        *self = Clk::new(self.base);
        Ok(())
    }
}
