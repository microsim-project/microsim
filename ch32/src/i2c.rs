//! I2C1: reference manual V1.9 chapter 13.
//!
//! The registers are laid out as the STM32F1's, without I2C_TRISE. The model is
//! [`microsim_stm32::i2c::f4`], with the [`Traits`] of WCH's I2C. Its faults
//! have ST's names of the registers, such as I2C_CR1 for I2C_CTLR1.
//!
//! TxE rises together with ADDR, before software clears it. The manual does not
//! say, but ch32fun's driver for the SSD1306 waits for both in one read of
//! I2C_STAR1, and so do WCH's names of the events, such as
//! I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED.
//!
//! FREQ only gives SDA its hold time after SCL falls. The manual wants the
//! frequency of HCLK in it "to produce the correct timing" (section 13.11.2),
//! but ch32fun sets it to half of that at 48 MHz, so another value is a
//! finding. It is 8 to 48 MHz there, and at least 2 MHz, or 4 MHz in fast mode,
//! in section 13.2: less than 8 is a fault.
//!
//! An SCL whose low or high time is shorter than datasheet V1.8 table 3-21 has
//! it is a finding too. ch32fun's driver for the SSD1306 runs it at 1.9 MHz.
//!
//! With POS, ACK is for the byte after the one being received, as "the ACK bit
//! must be cleared immediately after clearing the ADDR bit" to refuse the
//! second (section 13.11.1).
//!
//! Not modelled, and a fault, besides what the model refuses: packet error
//! checking with the DMA, and writing 0 to ADDR in I2C_STAR1 while it is set.
//! Its table has it as cleared by that, as the errors are, and the text as
//! cleared by reads of the two status registers. SMBus mode is a fault too:
//! section 13.7 has bits for it that I2C_CTLR1 does not.
// TODO: measure on hardware: when TxE rises, SDA's hold time and what FREQ does
// to it, when a controller looks at SCL after it lets go of it, the least CCR,
// for which the model has the STM32F1's 4, or 1 with DUTY, whether a write
// clears ADDR, when ACK is taken with POS, and what a register does with the
// clock off.

pub use microsim_stm32::i2c::f4::SIGNALS;
use microsim_stm32::i2c::f4::{ADD, ADDMODE, CR1, ENPEC, PEC, SMBUS_MODE, Traits, add_with, reg};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of table 13-1.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTLR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CTLR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OADDR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "OADDR2", offset: reg::OAR2, reset: Some(0) },
    ModelledRegister { name: "DATAR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "STAR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "STAR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CKCFGR", offset: reg::CCR, reset: Some(0) },
];

/// Bit 14 of I2C_OADDR1, which section 13.11.3 has as reserved. WCH's SDK sets
/// it for an address of 7 bits, as I2C_AcknowledgedAddress_7bit, and twiboot
/// does too. Nothing says that it does anything.
// TODO: measure on hardware whether it reads back as 1.
const SEVEN_BITS: u32 = 1 << 14;

const TRAITS: Traits = Traits {
    refused: &[
        SMBUS_MODE,
        (reg::CR1, !(CR1 | ENPEC | PEC), "a reserved bit of I2C_CR1"),
        (reg::OAR1, !(ADDMODE | SEVEN_BITS | ADD), "a reserved bit of I2C_OAR1"),
        (reg::OAR2, !0xFF, "a reserved bit of I2C_OAR2"),
    ],
    check_oar1: |_| None,
    addresses: true,
    filter: false,
    has_trise: false,
    smbus: false,
    smbus_extended: false,
    acks_first: false,
    oar1: 0,
    trise: 0,
    least_freq: Some((8, 8)),
    takes_wrong_freq: true,
    // Datasheet V1.8 table 3-21, tw(SCKL) and tw(SCKH).
    least_times: Some([(4700, 4000), (1200, 600)]),
    txe_with_addr: true,
    addr_is_read_only: false,
    // Section 13.10: "it will reply a NAK, and in case of the main receiver,
    // regardless of the correct check result".
    nacks_code: true,
    extended: false,
    fast_plus: false,
    without_clock: false,
    // Each channel of the DMA serves fixed requests.
    request: |_, _| None,
    misplaced_stop: None,
    lost_bus: None,
};

/// Add an I2C interface, with its SCL and SDA signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, cx);
}

#[cfg(test)]
mod tests;
