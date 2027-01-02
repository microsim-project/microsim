//! The DMA controllers of the STM32U5, from RM0456 rev 7.
//!
//! They are the GPDMA of chapter 17, with 16 channels and two master ports, and
//! the LPDMA of chapter 18, with four channels, one port and no FIFOs. The
//! sections cited are the GPDMA's where the LPDMA's say the same.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`]. As in the STM32F4's DMA ([`super::f4`]), the function runs
//! both ports as one state machine, which acts at each cycle at which something
//! is due.
//!
//! A channel moves blocks of CxBR1's BNDT bytes from CxSAR to CxDAR, in bursts
//! that CxTR1 gives each side on its own, through its FIFO (section 17.4.10). A
//! port moves up to half of the FIFO for one grant, so a longer burst takes
//! several. CxTR1 also has data exchanged, extended, truncated, packed or
//! unpacked on the way (table 141). Channels 12 to 15 add an offset to an
//! address after each burst and each block, and repeat a block BRC times. An
//! LPDMA channel moves one item at a time, and writes it as soon as it has read
//! it (section 18.4.11).
//!
//! Once the data of a linked-list item is moved, the channel loads the
//! registers that CxLLR's update bits name from memory, and goes on with those,
//! until CxLLR is 0. In link step mode it stops after each item. An item may
//! have no data, if it loads a next one (sections 17.4.5 to 17.4.9).
//!
//! A burst at the peripheral waits for the request that REQSEL selects, or for
//! none with SWREQ. The U(S)ARTs, LPUART1, the SPIs, the I2Cs, the SAI, the
//! MDF, the ADF, the timers, LPTIM1 to LPTIM3 and the DAC make requests. An
//! update event of an LPTIM requests a whole block, with BREQ (sections 17.3.4
//! and 18.3.4).
//!
//! TRIGSEL selects a trigger that a block, an item, a link transfer or a burst
//! waits for. It is the pin that EXTI has on one of its first lines, an alarm
//! or the wakeup timer of the RTC, the transfer complete event of a channel of
//! either DMA, TRGO of TIM2 or TIM15, or an output of an LPTIM while that is
//! enabled. A hit during the transfer that the last one started waits for its
//! end, and one more is lost and sets TOF (figure 69).
//!
//! CxTR2's TCEM says after what TCF and HTF rise, and the event goes to the
//! other channels at the same time, as a pulse of a cycle. A bus error sets
//! DTEF, or ULEF for a link transfer, and settings that section 17.4.16 rules
//! out set USEF. Each disables the channel.
//!
//! No document gives the DMA's timing in full. As in the STM32F4's, a port
//! takes a cycle of arbitration, one for the address, one for each beat in
//! memory or on the AHB, and for a beat on an APB two of PCLK, with one more to
//! synchronise after the last. AN5593 rev 9 sections 2.4 to 2.6 have the cycle
//! of arbitration, which leaves "One GPDMA dead clock cycle … between two
//! back-to-back half data transfers", and "at least four AHB clock cycles …
//! between two occurrences of a same peripheral request".
//!
//! In Stop 0 and Stop 1, and for the LPDMA in Stop 2, a DMA asks for the bus
//! clocks while a channel has something to do (section 17.4.17), and does it
//! once they run: see `crate::pwr::u5::stop`. It reaches what has its clocks
//! in that domain then (table 116). For the LPDMA that takes the AMEN bits of
//! RCC_SRDAMR.
//!
//! A channel's registers are for Secure code alone with its bit of SECCFGR set,
//! and for privileged code alone with that of PRIVCFGR. It makes its accesses
//! with the same rights, apart from those of a secure channel to its source and
//! destination, which are Secure with SSEC and DSEC (sections 17.4.14 and
//! 17.4.15). What refuses an access has it read 0 or change nothing, and the
//! transfer goes on (table 11). With TrustZone off, no channel is secure.
//!
//! The configuration registers ignore writes while EN is set, as they are
//! read-only then. RCC may stop the clock of a DMA. With a channel at work that
//! is a finding, and the DMA goes on where it was when the clock is back.
//!
//! Not modelled, and a fault: the update event of LPTIM3
//! at the GPDMA, of which the manual does not say whether it is for a block,
//! the requests and triggers of peripherals without a model, a trigger from a
//! pin in analog mode, a change of the pin of one in EXTI_EXTICRx, two
//! enabled channels for one request, reserved bits, a linked-list item across
//! the end of its 64 Kbytes, RESET of a channel at work that is not suspended,
//! an enable of a channel with SUSP set, and an enable without what section
//! 17.4.16 wants after an error, or section 17.4.4 after an abort. So is an
//! access of the LPDMA to other than SRAM4 and the peripherals of the SmartRun
//! domain (section 2.1.13). The CPU and the DMAs do not wait for each other on
//! the bus, and memory takes no wait states.
// TODO: measure on hardware, as the documents do not settle it: the timing
// above, also on the bus matrix and with wait states; whether a block starts to
// read before the one before is written (the model: no); whether the transfer
// complete event of a block and of the channel are one (the model: yes);
// whether half a repeated block is the end of its only block with TCEM 01 and
// BRC 0 (the model: yes, by the letter of section 17.7); and whether a
// suspended channel that had just moved its last data sets SUSPF too (the
// model: yes).

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, BusError, MemoryMapped, Rights, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use super::{INTERNAL, Line, Target};
use crate::adc::adc1;
use crate::adc::adc4::AWD;
use crate::clocks::Apb;
use crate::comp::{COMP1, COMP2};
use crate::dmamux::{Progress, progress_tell};
use crate::exti::Source;
use crate::gate::{self, Gate, Hold, InStop};
use crate::gtzc::{self, Verdict};
use crate::pwr::u5::stop::hclk_of;
use crate::rcc::u5::kernels::autonomous;
use crate::rtc::{ALARM_TRIGGERS, WAKE_UP};
use crate::trigger::exti_pin;
use crate::trustzone::canonical;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, dmamux, fsmc,
    gfxmmu, ltdc, u5,
};

mod arbiter;
mod channel;

use arbiter::{Arbiter, Want};
use channel::{Channel, Conditioned, Linked, Phase, Side, Trigger, size_of};

pub mod reg {
    pub const SECCFGR: u32 = 0x00;
    pub const PRIVCFGR: u32 = 0x04;
    pub const RCFGLOCKR: u32 = 0x08;
    pub const MISR: u32 = 0x0C;
    pub const SMISR: u32 = 0x10;
    /// CxLBAR is at `LBAR + STRIDE * x`, and the other registers of channel x
    /// after it.
    pub const LBAR: u32 = 0x50;
    pub const FCR: u32 = 0x5C;
    pub const SR: u32 = 0x60;
    pub const CR: u32 = 0x64;
    pub const TR1: u32 = 0x90;
    pub const TR2: u32 = 0x94;
    pub const BR1: u32 = 0x98;
    pub const SAR: u32 = 0x9C;
    pub const DAR: u32 = 0xA0;
    pub const TR3: u32 = 0xA4;
    pub const BR2: u32 = 0xA8;
    pub const LLR: u32 = 0xCC;
    pub const STRIDE: u32 = 0x80;
}

// CxSR and CxFCR, sections 17.8.7 and 17.8.8.
pub const IDLEF: u32 = 1 << 0;
pub const TCF: u32 = 1 << 8;
pub const HTF: u32 = 1 << 9;
pub const DTEF: u32 = 1 << 10;
pub const ULEF: u32 = 1 << 11;
pub const USEF: u32 = 1 << 12;
pub const SUSPF: u32 = 1 << 13;
pub const TOF: u32 = 1 << 14;
const FLAGS: u32 = 0x7F << 8;
pub const FIFOL: u32 = 0xFF << 16;

// CxCR, section 17.8.9.
pub const EN: u32 = 1 << 0;
pub const RESET: u32 = 1 << 1;
pub const SUSP: u32 = 1 << 2;
pub const TCIE: u32 = 1 << 8;
pub const HTIE: u32 = 1 << 9;
pub const DTEIE: u32 = 1 << 10;
pub const ULEIE: u32 = 1 << 11;
pub const USEIE: u32 = 1 << 12;
pub const SUSPIE: u32 = 1 << 13;
pub const TOIE: u32 = 1 << 14;
const ENABLES: u32 = 0x7F << 8;
pub const LSM: u32 = 1 << 16;
pub const LAP: u32 = 1 << 17;
pub const PRIO: u32 = 0b11 << 22;

// CxTR1, section 17.8.10.
pub const SDW_LOG2: u32 = 0b11;
pub const SINC: u32 = 1 << 3;
pub const SBL_1: u32 = 0x3F << 4;
pub const PAM: u32 = 0b11 << 11;
/// PAM[1], which packs or unpacks.
const PACK: u32 = 1 << 12;
pub const SBX: u32 = 1 << 13;
pub const SAP: u32 = 1 << 14;
pub const SSEC: u32 = 1 << 15;
pub const DDW_LOG2: u32 = 0b11 << 16;
pub const DINC: u32 = 1 << 19;
pub const DBL_1: u32 = 0x3F << 20;
pub const DBX: u32 = 1 << 26;
pub const DHX: u32 = 1 << 27;
pub const DAP: u32 = 1 << 30;
pub const DSEC: u32 = 1 << 31;

// CxTR2, section 17.8.11.
pub const REQSEL: u32 = 0x7F;
pub const SWREQ: u32 = 1 << 9;
pub const DREQ: u32 = 1 << 10;
pub const BREQ: u32 = 1 << 11;
pub const TRIGM: u32 = 0b11 << 14;
pub const TRIGSEL: u32 = 0x7F << 16;
pub const TRIGPOL: u32 = 0b11 << 24;
pub const TCEM: u32 = 0b11 << 30;

// CxBR1, sections 17.8.12 and 17.8.13.
pub const BNDT: u32 = 0xFFFF;
pub const BRC: u32 = 0x7FF << 16;
pub const SDEC: u32 = 1 << 28;
pub const DDEC: u32 = 1 << 29;
pub const BRSDEC: u32 = 1 << 30;
pub const BRDDEC: u32 = 1 << 31;

// CxLLR, sections 17.8.18 and 17.8.19.
pub const LA: u32 = 0xFFFC;
pub const ULL: u32 = 1 << 16;
pub const UB1: u32 = 1 << 29;
/// The update bits, of which UT3 and UB2 are only for 2D addressing.
const UPDATES: u32 = 0xFE01_0000;
const UPDATES_2D: u32 = 0b11 << 25;

/// A grant at cycle c has its first beat at c + 2.
///
/// AN5593 rev 9 section 2.4: the arbitration "may introduce 1-cycle clock
/// latency … to generate the AHB address", which comes a cycle before the
/// data.
const GRANT: u64 = 2;
/// AN5593 rev 9 section 2.6: "at least four AHB clock cycles must occur between
/// two occurrences of a same peripheral request".
const BETWEEN_REQUESTS: u64 = 4;

/// Section 2.1.13: the LPDMA reaches SRAM4 and the peripherals on AHB3 and
/// APB3, which table 6 has at these addresses.
const SRAM4: std::ops::Range<u32> = 0x2800_0000..0x2800_4000;
const SMART_RUN: std::ops::Range<u32> = 0x4600_0000..0x4800_0000;
/// The SRAMs of the CPU domain and the peripherals, by section 2.3.2's memory
/// map: from the SRAMs' first address on the system bus.
const STOP_MODE: std::ops::Range<u32> = 0x2000_0000..0x4600_0000;
/// RCC_SRDAMR's SRAM4AMEN, section 11.8.45.
const SRAM4AMEN: u32 = 1 << 31;

/// PWR_CR1's LPMS for Stop 2 mode.
const STOP_2: u32 = 2;

/// The request `signal` as the LPDMA has it, whose acknowledge is not the
/// GPDMA's.
pub fn lpdma_line(signal: &str) -> String {
    format!("{signal}_LPDMA")
}

/// The registers of channel `$x`, with the reset values of section 17.8.
macro_rules! channel {
    ($x:literal: $($name:literal $offset:ident $reset:literal),+) => {
        [$(ModelledRegister {
            name: concat!("C", $x, $name),
            offset: reg::$offset + reg::STRIDE * $x,
            reset: Some($reset),
        }),+]
    };
    ($x:literal) => {
        channel!($x: "LBAR" LBAR 0, "FCR" FCR 0, "SR" SR 1, "CR" CR 0, "TR1" TR1 0, "TR2" TR2 0,
            "BR1" BR1 0, "SAR" SAR 0, "DAR" DAR 0, "LLR" LLR 0)
    };
}

const GLOBAL: [ModelledRegister; 5] = [
    ModelledRegister { name: "SECCFGR", offset: reg::SECCFGR, reset: Some(0) },
    ModelledRegister { name: "PRIVCFGR", offset: reg::PRIVCFGR, reset: Some(0) },
    ModelledRegister { name: "RCFGLOCKR", offset: reg::RCFGLOCKR, reset: Some(0) },
    ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
    ModelledRegister { name: "SMISR", offset: reg::SMISR, reset: Some(0) },
];

/// `GLOBAL`, the registers of `channels`, and `more`.
const fn all<const N: usize, const C: usize>(
    channels: [[ModelledRegister; 10]; C],
    more: &[[ModelledRegister; 2]],
) -> [ModelledRegister; N] {
    let mut registers = [GLOBAL[0]; N];
    let mut index = 0;
    while index < N {
        registers[index] = if index < 5 {
            GLOBAL[index]
        } else if index < 5 + 10 * C {
            channels[(index - 5) / 10][(index - 5) % 10]
        } else {
            let index = index - 5 - 10 * C;
            more[index / 2][index % 2]
        };
        index += 1;
    }
    registers
}

/// The registers of the GPDMA.
pub const REGISTERS: &[ModelledRegister] = &all::<{ 5 + 10 * 16 + 2 * 4 }, 16>(
    [
        channel!(0),
        channel!(1),
        channel!(2),
        channel!(3),
        channel!(4),
        channel!(5),
        channel!(6),
        channel!(7),
        channel!(8),
        channel!(9),
        channel!(10),
        channel!(11),
        channel!(12),
        channel!(13),
        channel!(14),
        channel!(15),
    ],
    &[
        channel!(12: "TR3" TR3 0, "BR2" BR2 0),
        channel!(13: "TR3" TR3 0, "BR2" BR2 0),
        channel!(14: "TR3" TR3 0, "BR2" BR2 0),
        channel!(15: "TR3" TR3 0, "BR2" BR2 0),
    ],
);

/// Those of the LPDMA.
pub const LPDMA_REGISTERS: &[ModelledRegister] =
    &all::<{ 5 + 10 * 4 }, 4>([channel!(0), channel!(1), channel!(2), channel!(3)], &[]);

/// The requests of a table: REQSEL, the peripheral and its request.
type Requests = &'static [(u32, &'static str, &'static str)];

/// Table 137, for the peripherals whose models make requests.
const GPDMA_REQUESTS: Requests = &[
    (0, "ADC1", ""),
    (1, "ADC4", ""),
    (2, "DAC1", "CH1"),
    (3, "DAC1", "CH2"),
    (4, "TIM6", "UP"),
    (5, "TIM7", "UP"),
    (6, "SPI1", "RX"),
    (7, "SPI1", "TX"),
    (8, "SPI2", "RX"),
    (9, "SPI2", "TX"),
    (10, "SPI3", "RX"),
    (11, "SPI3", "TX"),
    (12, "I2C1", "RX"),
    (13, "I2C1", "TX"),
    (14, "I2C1", "EVC"),
    (15, "I2C2", "RX"),
    (16, "I2C2", "TX"),
    (17, "I2C2", "EVC"),
    (18, "I2C3", "RX"),
    (19, "I2C3", "TX"),
    (20, "I2C3", "EVC"),
    (21, "I2C4", "RX"),
    (22, "I2C4", "TX"),
    (23, "I2C4", "EVC"),
    (24, "USART1", "RX"),
    (25, "USART1", "TX"),
    (26, "USART2", "RX"),
    (27, "USART2", "TX"),
    (28, "USART3", "RX"),
    (29, "USART3", "TX"),
    (30, "UART4", "RX"),
    (31, "UART4", "TX"),
    (32, "UART5", "RX"),
    (33, "UART5", "TX"),
    (34, "LPUART1", "RX"),
    (35, "LPUART1", "TX"),
    (36, "SAI1", "A"),
    (37, "SAI1", "B"),
    (38, "SAI2", "A"),
    (39, "SAI2", "B"),
    (40, "OCTOSPI1", "DR"),
    (41, "OCTOSPI2", "DR"),
    (42, "TIM1", "CH1"),
    (43, "TIM1", "CH2"),
    (44, "TIM1", "CH3"),
    (45, "TIM1", "CH4"),
    (46, "TIM1", "UP"),
    (47, "TIM1", "TRGI"),
    (48, "TIM1", "COM"),
    (49, "TIM8", "CH1"),
    (50, "TIM8", "CH2"),
    (51, "TIM8", "CH3"),
    (52, "TIM8", "CH4"),
    (53, "TIM8", "UP"),
    (54, "TIM8", "TRGI"),
    (55, "TIM8", "COM"),
    (56, "TIM2", "CH1"),
    (57, "TIM2", "CH2"),
    (58, "TIM2", "CH3"),
    (59, "TIM2", "CH4"),
    (60, "TIM2", "UP"),
    (61, "TIM3", "CH1"),
    (62, "TIM3", "CH2"),
    (63, "TIM3", "CH3"),
    (64, "TIM3", "CH4"),
    (65, "TIM3", "UP"),
    (66, "TIM3", "TRGI"),
    (67, "TIM4", "CH1"),
    (68, "TIM4", "CH2"),
    (69, "TIM4", "CH3"),
    (70, "TIM4", "CH4"),
    (71, "TIM4", "UP"),
    (72, "TIM5", "CH1"),
    (73, "TIM5", "CH2"),
    (74, "TIM5", "CH3"),
    (75, "TIM5", "CH4"),
    (76, "TIM5", "UP"),
    (77, "TIM5", "TRGI"),
    (78, "TIM15", "CH1"),
    (79, "TIM15", "UP"),
    (80, "TIM15", "TRGI"),
    (81, "TIM15", "COM"),
    (82, "TIM16", "CH1"),
    (83, "TIM16", "UP"),
    (84, "TIM17", "CH1"),
    (85, "TIM17", "UP"),
    // Also the PSSI's, which drives the same signal.
    (86, "DCMI", ""),
    (87, "AES", "IN"),
    (88, "AES", "OUT"),
    (89, "HASH", "IN"),
    (92, "MDF1", "FLT0"),
    (93, "MDF1", "FLT1"),
    (94, "MDF1", "FLT2"),
    (95, "MDF1", "FLT3"),
    (96, "MDF1", "FLT4"),
    (97, "MDF1", "FLT5"),
    (98, "ADF1", "FLT0"),
    (99, "FMAC", "READ"),
    (100, "FMAC", "WRITE"),
    (101, "CORDIC", "READ"),
    (102, "CORDIC", "WRITE"),
    (103, "SAES", "IN"),
    (104, "SAES", "OUT"),
    (105, "LPTIM1", "IC1"),
    (106, "LPTIM1", "IC2"),
    (107, "LPTIM1", "UE"),
    (108, "LPTIM2", "IC1"),
    (109, "LPTIM2", "IC2"),
    (110, "LPTIM2", "UE"),
    (111, "LPTIM3", "IC1"),
    (112, "LPTIM3", "IC2"),
    // 113 is lptim3_ue_dma, which table 138 does not have among the block
    // requests, while table 149 has it for the LPDMA.
    (114, "HSPI1", "DR"),
    (115, "I2C5", "RX"),
    (116, "I2C5", "TX"),
    (117, "I2C5", "EVC"),
    (118, "I2C6", "RX"),
    (119, "I2C6", "TX"),
    (120, "I2C6", "EVC"),
    (121, "USART6", "RX"),
    (122, "USART6", "TX"),
    (123, "ADC2", ""),
];

/// Table 148, for the same.
const LPDMA_REQUESTS: Requests = &[
    (0, "LPUART1", "RX"),
    (1, "LPUART1", "TX"),
    (2, "SPI3", "RX"),
    (3, "SPI3", "TX"),
    (4, "I2C3", "RX"),
    (5, "I2C3", "TX"),
    (6, "I2C3", "EVC"),
    (7, "ADC4", ""),
    (8, "DAC1", "CH1"),
    (9, "DAC1", "CH2"),
    (10, "ADF1", "FLT0"),
    (11, "LPTIM1", "IC1"),
    (12, "LPTIM1", "IC2"),
    (13, "LPTIM1", "UE"),
    (14, "LPTIM3", "IC1"),
    (15, "LPTIM3", "IC2"),
    (16, "LPTIM3", "UE"),
];

/// The triggers of table 139 that have a model, but for the lines of EXTI and
/// the transfer complete events of the DMAs.
const GPDMA_TRIGGERS: &[(u32, &str)] = &[
    (11, "LPTIM1_CH1"),
    (12, "LPTIM1_CH2"),
    (13, "LPTIM2_CH1"),
    (14, "LPTIM2_CH2"),
    (15, "LPTIM4_OUT"),
    (16, COMP1),
    (17, COMP2),
    (18, ALARM_TRIGGERS[0]),
    (19, ALARM_TRIGGERS[1]),
    (20, WAKE_UP),
    (42, "TIM2_TRGO"),
    (43, "TIM15_TRGO"),
    (57, AWD[0]),
    (58, adc1::AWD[0]),
];

/// Those that table 139 has "only available on STM32U59x/5Ax/5Fx/5Gx", of which
/// the DMA2D's have no model.
const GPDMA_TRIGGERS_U595: &[(u32, &str)] =
    &[(44, "TIM3_TRGO"), (45, "TIM4_TRGO"), (46, "TIM5_TRGO"), (47, ltdc::LINE_TRIGGER)];

/// Those of table 150.
const LPDMA_TRIGGERS: &[(u32, &str)] = &[
    (8, "LPTIM1_CH1"),
    (9, "LPTIM1_CH2"),
    (10, "LPTIM3_CH1"),
    (11, "LPTIM4_OUT"),
    (12, COMP1),
    (13, COMP2),
    (14, ALARM_TRIGGERS[0]),
    (15, ALARM_TRIGGERS[1]),
    (16, WAKE_UP),
    (17, AWD[0]),
    (30, "TIM2_TRGO"),
    (31, "TIM15_TRGO"),
];

/// The transfer complete events that a trigger selects: TRIGSEL, the DMA and
/// its channel.
fn events(lpdma: bool) -> Vec<(u32, &'static str, u32)> {
    if lpdma {
        // Table 150 has eight channels of the GPDMA.
        let gpdma = (22..).zip([0, 1, 4, 5, 6, 7, 12, 13]).map(|(id, x)| (id, "GPDMA1", x));
        (0..4).map(|x| (18 + x, "LPDMA1", x)).chain(gpdma).collect()
    } else {
        let gpdma = (0..16).map(|x| (22 + x, "GPDMA1", x));
        gpdma.chain((0..4).map(|x| (38 + x, "LPDMA1", x))).collect()
    }
}

/// The signal of the transfer complete event of channel `x` of `dma`, which the
/// manual names `gpdma1_ch0_tc`.
fn event_of(dma: &str, x: u32) -> String {
    format!("{dma}_CH{x}_TC")
}

/// Add the GPDMA or the LPDMA, by its kind.
///
/// # Panics
///
/// If the description does not give it an interrupt for each channel.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let lpdma = description.kind == "lpdma";
    let (count, requests, triggers) = if lpdma {
        (4, LPDMA_REQUESTS, LPDMA_TRIGGERS)
    } else {
        (16, GPDMA_REQUESTS, GPDMA_TRIGGERS)
    };
    let more =
        if !lpdma && u5::Line::of(chip) == u5::Line::U595 { GPDMA_TRIGGERS_U595 } else { &[] };
    assert_eq!(description.interrupts.len(), count, "a DMA has an interrupt for each channel");
    // An MDF has the filters that it has interrupts for.
    let is_on_chip = |(_, name, request): &&(u32, &str, &str)| {
        let peripheral = chip.peripheral(name);
        peripheral.is_some_and(|it| {
            *name != "MDF1" || it.interrupt_names.iter().any(|filter| filter == request)
        })
    };
    let requests = requests.iter().filter(is_on_chip);
    let requests = requests.map(|&(id, name, request)| {
        let signal = dmamux::request_of(name, request);
        Request {
            id,
            net: cx.signal(&signal),
            // Tables 138 and 149.
            block: request == "UE",
            handshake: (name.starts_with("TIM") || name == "DAC1").then(|| {
                let signal = if lpdma { lpdma_line(&signal) } else { signal.clone() };
                Line::new(id, signal, cx)
            }),
            signal,
            published: false,
        }
    });
    let requests = requests.collect();
    let mut signals: Vec<_> =
        triggers.iter().chain(more).map(|&(id, signal)| (id, signal.to_owned())).collect();
    signals.extend(events(lpdma).into_iter().map(|(id, dma, x)| (id, event_of(dma, x))));
    let triggers =
        signals.iter().filter_map(|(id, signal)| Some((*id, cx.signal_of_chip(signal)?)));
    let triggers = triggers.collect();
    let events = (0..count as u32).map(|x| {
        let net = cx.signal(&event_of(&description.name, x));
        Event { driver: cx.sim.driver_add(net, INTERNAL), until: None }
    });
    let events = events.collect();
    // Section 17.3.1 and table 145: FIFOs of 8 bytes, 32 bytes, or none.
    let channels = (0..count).map(|x| match x {
        _ if lpdma => Channel::new(false, 0),
        0..12 => Channel::new(false, 4),
        _ => Channel::new(true, 16),
    });
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        lpdma,
        irqs: description.interrupts.clone(),
        channels: channels.collect(),
        secure: 0,
        privileged: 0,
        locked: 0,
        source: if lpdma { gtzc::LPDMA1 } else { gtzc::GPDMA1 },
        ports: vec![Port::default(); if lpdma { 1 } else { 2 }],
        peripherals: Target::all(chip, |_, _| 0),
        requests,
        triggers,
        events,
        hclk: cx.signal(&hclk_of(&description.name)),
        amen: autonomous(&description.name),
        smart_run: smart_run(chip),
        is_stopped: false,
        is_clocked: true,
        in_stop: InStop::default(),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Where the peripherals of the SmartRun domain are, and their bits in
/// RCC_SRDAMR.
fn smart_run(chip: &Description) -> Vec<(std::ops::Range<u32>, Option<u32>)> {
    let peripherals = chip.peripherals.iter().filter(|it| SMART_RUN.contains(&it.base));
    peripherals.map(|it| (it.base..it.base + it.size, autonomous(&it.name))).collect()
}

/// Run the ports.
async fn behaviour(cx: Cx<Regs>) {
    cx.access(Regs::drive_events);
    // Those for the nets come after the first. Which nets those are seldom
    // changes, so their waits are kept until it does.
    let (mut waits, mut followed) = (vec![cx.written()], Vec::new());
    loop {
        let now = cx.now();
        cx.access(Regs::arrive);
        for port in 0..cx.regs(|regs| regs.ports.len()) {
            let due = cx.access(|regs, bus| or_fault(regs.due(port, bus), bus));
            let Some(due) = due else { return };
            let Some(beat) = due else { continue };
            let answer = match beat.value {
                // Section 2.1.5 does not have the GFXMMU among what its bus
                // reaches.
                _ if gfxmmu::is_virtual(canonical(beat.addr)) => Err(BusError { addr: beat.addr }),
                None => cx.bus_read_as(beat.rights, beat.addr, beat.size).await,
                Some(value) => {
                    cx.bus_write_as(beat.rights, beat.addr, beat.size, value).await.map(|()| 0)
                }
            };
            let taken = cx.access(|regs, bus| {
                let taken = regs.accessed(port, &beat, answer, bus.cycle);
                or_fault(taken, bus)
            });
            if taken.is_none() {
                return;
            }
        }
        let granted = cx.access(|regs, bus| {
            let granted = regs.arbitrate(bus);
            or_fault(granted, bus)
        });
        if granted.is_none() {
            return;
        }
        let (nets, due) = cx.regs(|regs| regs.waits(now));
        if nets != followed {
            waits.truncate(1);
            waits.extend(nets.iter().map(|&net| cx.changed(net)));
            followed = nets;
        }
        waits.iter_mut().for_each(Wait::renew);
        let kept = waits.len();
        waits.extend(due.map(|cycle| cx.until(cycle)));
        first(&mut waits).await;
        waits.truncate(kept);
    }
}

/// Report the erratum of a burst of bytes that is written to a PSRAM behind the
/// FSMC.
fn fsmc_check(addr: u32, cx: &mut BusCx) {
    let Some(offset) = addr.checked_sub(fsmc::WINDOW) else { return };
    let bank = (offset / fsmc::BANK_SIZE) as usize;
    if cx.shared::<Shared>().u5.fsmc_drops_byte_bursts.get(bank) == Some(&true) {
        let by = "a burst of bytes that the GPDMA writes to a PSRAM (ES0499 rev 12 section 2.5.4)";
        cx.report(Finding::erratum(cx.time(), by));
    }
}

/// What `result` has, or None after stopping the run for what the model
/// refuses.
fn or_fault<T>(result: Result<T, &'static str>, cx: &mut BusCx) -> Option<T> {
    result.map_err(|what| cx.fault(PeripheralFault::Unmodelled { what })).ok()
}

/// An access that a port makes, one beat of a burst or a single one.
#[derive(Clone, Copy, Debug)]
struct Beat {
    work: Work,
    rights: Rights,
    addr: u32,
    size: Size,
    /// What to write, or None for a read.
    value: Option<u32>,
    /// The cycles it takes, and those that the last beat takes more, to
    /// synchronise with the APB.
    cycles: u64,
    sync: u64,
}

/// What a port was granted, until its last beat has begun.
#[derive(Clone, Copy, Debug)]
struct Work {
    channel: usize,
    side: Side,
    /// The cycle of the next beat, and how many are left.
    at: u64,
    beats: u32,
}

/// A master port, and what it is at.
#[derive(Clone, Debug, Default)]
struct Port {
    arbiter: Arbiter,
    work: Option<Work>,
    /// The channel it served last, and the last cycle of that.
    last: Option<(usize, u64)>,
}

impl Port {
    /// Whether it is at work for channel `x` at `cycle`.
    fn serves(&self, x: usize, cycle: u64) -> bool {
        self.is_granted(x) || self.last.is_some_and(|(last, until)| last == x && cycle <= until)
    }

    /// Whether it is before the last cycle of what it does for channel `x`.
    fn is_ahead(&self, x: usize, cycle: u64) -> bool {
        self.is_granted(x) || self.last.is_some_and(|(last, until)| last == x && cycle < until)
    }

    fn is_granted(&self, x: usize) -> bool {
        self.work.is_some_and(|work| work.channel == x)
    }

    /// Whether its arbiter may grant it at `cycle`: from the last cycle of an
    /// access on.
    fn is_free(&self, cycle: u64) -> bool {
        self.work.is_none() && self.last.is_none_or(|(_, until)| cycle >= until)
    }
}

/// A request of a peripheral.
#[derive(Clone, Debug)]
struct Request {
    /// The value of REQSEL that selects it.
    id: u32,
    signal: String,
    net: NetId,
    /// Whether it is for a block, not for a burst.
    block: bool,
    /// The acknowledge, for a timer or the DAC, which hold their requests until
    /// then.
    handshake: Option<Line>,
    /// Whether this DMA tells the peripherals that it serves it.
    published: bool,
}

/// The transfer complete event of a channel, for the others.
#[derive(Clone, Copy, Debug)]
struct Event {
    driver: DriverId,
    /// The cycle at which its pulse ends.
    until: Option<u64>,
}

/// The registers, the channels and the ports.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    lpdma: bool,
    /// The interrupt of each channel.
    irqs: Vec<u32>,
    channels: Vec<Channel>,
    /// SECCFGR, PRIVCFGR and RCFGLOCKR, a bit for each channel.
    secure: u32,
    privileged: u32,
    locked: u32,
    /// What the TZIC has its registers as.
    source: gtzc::Source,
    ports: Vec<Port>,
    /// The chip's peripherals as the DMA reaches them.
    peripherals: Vec<Target>,
    requests: Vec<Request>,
    /// The triggers by TRIGSEL.
    triggers: Vec<(u32, NetId)>,
    events: Vec<Event>,
    /// Low while it has no HCLK in Stop mode.
    hclk: NetId,
    /// Its bit in RCC_SRDAMR, if it has one.
    amen: Option<u32>,
    smart_run: Vec<(std::ops::Range<u32>, Option<u32>)>,
    /// The chip is in Stop mode.
    is_stopped: bool,
    /// It had HCLK when it last looked.
    is_clocked: bool,
    /// What it does in Stop mode, as the gate was last told.
    in_stop: InStop,
}

impl Regs {
    /// Put what the ports have read by now in the FIFOs, and take the edges of
    /// the triggers.
    fn arrive(&mut self, cx: &mut BusCx) {
        let lines = self.exti_lines();
        for channel in &mut self.channels {
            channel.arrive(cx.cycle);
            if channel.trigger_follow(cx)
                && let Some((line, _)) = channel.selected_trigger()
                && line < lines
                && let Err(what) = exti_pin(line as usize, cx.shared())
            {
                cx.fault(PeripheralFault::Unmodelled { what });
            }
        }
    }

    /// Whether the domain that has `addr` has its clocks in Stop mode, on the
    /// request of this DMA: section 11.4.24 and table 116.
    fn stop_check(&self, addr: u32, cx: &BusCx) -> Result<(), &'static str> {
        if !self.lpdma {
            return if STOP_MODE.contains(&addr) {
                Ok(())
            } else {
                Err("an access of the GPDMA in Stop mode to other than the SRAMs and the \
                     peripherals of the CPU domain")
            };
        }
        let peripheral = self.smart_run.iter().find(|(range, _)| range.contains(&addr));
        let bit =
            if SRAM4.contains(&addr) { Some(SRAM4AMEN) } else { peripheral.and_then(|p| p.1) };
        if bit.is_some_and(|bit| cx.shared::<Shared>().srdamr & bit != 0) {
            Ok(())
        } else {
            Err("an access of the LPDMA in Stop mode to what has no AMEN bit set in RCC_SRDAMR")
        }
    }

    /// The APB that `addr` is on, or None on the AHB.
    fn path(&self, addr: u32, cx: &BusCx) -> Result<Option<Apb>, &'static str> {
        let has_trustzone = cx.shared::<Shared>().u5.gtzc.has_trustzone();
        let addr = if has_trustzone { canonical(addr) } else { addr };
        if self.lpdma && !SRAM4.contains(&addr) && !SMART_RUN.contains(&addr) {
            return Err("an access of the LPDMA to other than SRAM4 and the SmartRun domain");
        }
        if self.is_stopped {
            self.stop_check(addr, cx)?;
        }
        Ok(Target::at(&self.peripherals, addr).and_then(|target| target.apb))
    }

    /// The rights with which channel `x` makes its accesses on `side`: sections
    /// 17.4.14 and 17.4.15.
    fn rights(&self, x: usize, side: Side) -> Rights {
        let secure = match side {
            Side::Source => self.channels[x].tr1 & SSEC != 0,
            Side::Destination => self.channels[x].tr1 & DSEC != 0,
            Side::Link => self.secure >> x & 1 != 0,
        };
        Rights { secure, privileged: self.privileged >> x & 1 != 0 }
    }

    /// The access that `port` makes at this cycle, if it is time for one.
    fn due(&mut self, port: usize, cx: &mut BusCx) -> Result<Option<Beat>, &'static str> {
        let Some(work) = self.ports[port].work.filter(|work| work.at <= cx.cycle) else {
            return Ok(None);
        };
        let channel = &mut self.channels[work.channel];
        let (addr, width) = match (work.side, &channel.phase) {
            (Side::Source, _) => (channel.sar, channel.source_width()),
            (Side::Destination, _) => (channel.dar, channel.destination_width()),
            (Side::Link, Phase::Link(link)) => (link.addr, 4),
            (Side::Link, _) => return Ok(None),
        };
        let value = (work.side == Side::Destination).then(|| channel.beat_give());
        let (cycles, sync) = match self.path(addr, cx)? {
            None => (1, 0),
            Some(apb) => (2 * cx.shared::<Shared>().clocks.divider(apb), 1),
        };
        let rights = self.rights(work.channel, work.side);
        Ok(Some(Beat { work, rights, addr, size: size_of(width), value, cycles, sync }))
    }

    /// `port` made the access `beat`, and the bus answered `answer`.
    fn accessed(
        &mut self,
        port: usize,
        beat: &Beat,
        answer: Result<u32, BusError>,
        cycle: u64,
    ) -> Result<(), &'static str> {
        let Work { channel: x, side, beats, .. } = beat.work;
        let last = beats == 1;
        let over = cycle + beat.cycles + if last { beat.sync } else { 0 };
        let at = &mut self.ports[port];
        at.work = (!last).then_some(Work { at: over, beats: beats - 1, ..beat.work });
        if last {
            at.last = Some((x, over - 1));
        }
        let Ok(value) = answer else {
            at.work = None;
            at.last = Some((x, over - 1));
            self.fail(x, side, cycle);
            return Ok(());
        };
        let channel = &mut self.channels[x];
        match side {
            Side::Source => {
                channel.beat_take(value, over - 1);
                channel.request_from = channel.request_from.max(over);
                if self.lpdma {
                    // Section 18.4.11: "an AHB read single, immediately
                    // followed by an AHB write single".
                    let side = Side::Destination;
                    at.work = Some(Work { channel: x, side, at: over, beats: 1 });
                    return Ok(());
                }
            }
            Side::Destination => {
                let before = channel.gave_beat();
                channel.request_from = channel.request_from.max(over);
                if channel.reached_half(before) && channel.half_is_of_block() {
                    channel.raise(HTF, cycle);
                }
            }
            Side::Link => self.load(x, value)?,
        }
        Ok(())
    }

    /// Take a register of the next linked-list item of channel `x`.
    fn load(&mut self, x: usize, value: u32) -> Result<(), &'static str> {
        let Phase::Link(link) = &mut self.channels[x].phase else { return Ok(()) };
        link.begun = true;
        let register = link.registers.pop_front();
        let next = link.addr.wrapping_add(4);
        // Section 17.4.5: "The complete linked-list data structure must be
        // included in the 64-Kbyte addressable space."
        if !link.registers.is_empty() && next >> 16 != link.addr >> 16 {
            return Err("a DMA linked-list item across the end of its 64 Kbytes");
        }
        link.addr = next;
        register.map_or(Ok(()), |register| self.set(x, register, value))
    }

    /// Stop channel `x` as the bus refused what it did on `side`: section
    /// 17.4.16.
    fn fail(&mut self, x: usize, side: Side, cycle: u64) {
        for port in &mut self.ports {
            port.work = port.work.filter(|work| work.channel != x);
        }
        let channel = &mut self.channels[x];
        channel.arriving.clear();
        if side == Side::Link {
            // "the user must explicitly write the linked-list register file".
            let kept = |&(register, _): &(Linked, u32)| {
                channel.two_d || !matches!(register, Linked::Tr3 | Linked::Br2)
            };
            let registers = Linked::ALL.iter().filter(|entry| kept(entry));
            channel.stale = registers.fold(0, |bits, (register, _)| bits | register.bit());
            channel.raise(ULEF, cycle);
        } else {
            // "the user must issue a channel reset".
            channel.broken = true;
            channel.raise(DTEF, cycle);
        }
        channel.disable();
    }

    // ---- the linked list ----

    /// Begin the item in the registers of channel `x`, which is enabled.
    fn item_start(&mut self, x: usize, cx: &mut BusCx) -> Result<(), &'static str> {
        let channel = &self.channels[x];
        if channel.is_ill_set() {
            let channel = &mut self.channels[x];
            channel.raise(USEF, cx.cycle);
            channel.disable();
            return Ok(());
        }
        let trigger = self.trigger_of(channel, cx)?;
        let has_data = channel.br1 & BNDT != 0;
        let line = if has_data && !channel.software() { Some(self.line_of(x, cx)?) } else { None };
        let channel = &mut self.channels[x];
        channel.trigger = trigger;
        channel.line = line;
        channel.item_begun = false;
        channel.phase = Phase::Data;
        channel.block_start();
        if !has_data {
            self.link_follow(x, cx)?;
        }
        Ok(())
    }

    /// The trigger that `channel` waits for: the one it has, if its next item
    /// keeps it. Section 17.4.12: a new TRIGSEL or TRIGPOL "resets the
    /// monitoring, trashing the possible memorized hit".
    fn trigger_of(
        &self,
        channel: &Channel,
        cx: &mut BusCx,
    ) -> Result<Option<Trigger>, &'static str> {
        let Some((id, falling)) = channel.selected_trigger() else { return Ok(None) };
        let source = if id < self.exti_lines() {
            Source::Pin(exti_pin(id as usize, cx.shared())?)
        } else {
            let net = self.triggers.iter().find(|&&(known, _)| known == id).map(|&(_, net)| net);
            Source::Signal(net.ok_or("a trigger that is reserved or has no model (TRIGSEL)")?)
        };
        Ok(match &channel.trigger {
            Some(trigger) if trigger.watches(source, falling) => channel.trigger.clone(),
            _ => Some(Trigger::new(source, falling, cx)),
        })
    }

    /// How many lines of EXTI are triggers, the first of TRIGSEL (tables 139
    /// and 150).
    fn exti_lines(&self) -> u32 {
        if self.lpdma { 5 } else { 8 }
    }

    /// The request that REQSEL selects for channel `x`, by index.
    fn line_of(&self, x: usize, cx: &mut BusCx) -> Result<usize, &'static str> {
        let tr2 = self.channels[x].tr2;
        let line = self.requests.iter().position(|request| request.id == tr2 & REQSEL);
        let line = line.ok_or("a DMA request that is reserved or has no model (REQSEL)")?;
        let taken = |(y, other): (usize, &Channel)| y != x && other.line == Some(line);
        // Section 17.4.11: "The user must not assign a same input hardware
        // peripheral GPDMA request … to two different channels".
        let request = &self.requests[line];
        if request.block != (tr2 & BREQ != 0) {
            return Err("a DMA request by block that is for a burst, or the other way (BREQ)");
        }
        let elsewhere =
            !request.published && cx.shared::<Shared>().dma.fixed.contains_key(&request.signal);
        if elsewhere || self.channels.iter().enumerate().any(taken) {
            return Err("two DMA channels enabled for one request");
        }
        Ok(line)
    }

    /// The data of channel `x`'s item are moved: end the channel, load the next
    /// item, or begin the same one again. Returns whether the transfer is
    /// complete at the level of the item.
    fn link_follow(&mut self, x: usize, cx: &mut BusCx) -> Result<bool, &'static str> {
        let channel = &mut self.channels[x];
        if channel.is_last() {
            channel.disable();
            return Ok(true);
        }
        if channel.llr & UB1 == 0 {
            channel.counts_restore();
        }
        if let Some(link) = channel.next_link() {
            channel.block_start();
            channel.phase = Phase::Link(link);
            return Ok(false);
        }
        // Section 17.8.12: without an update bit "the current LLI is the last
        // one and is continuously executed".
        let complete = channel.mode() == 0b10;
        if channel.cr & LSM != 0 {
            channel.disable();
        } else {
            self.item_start(x, cx)?;
        }
        Ok(complete)
    }

    /// Channel `x` has moved a block.
    fn block_finish(&mut self, x: usize, cx: &mut BusCx) -> Result<(), &'static str> {
        let channel = &mut self.channels[x];
        channel.spend(Conditioned::Block);
        if channel.half_of_blocks() == Some(channel.blocks() - channel.brc) {
            channel.raise(HTF, cx.cycle);
        }
        channel.skip_after_block();
        // Section 17.8.11: TCEM 00 is at each block, and 01 at a repeated one,
        // for channels that have them.
        let mut complete = channel.mode() == 0b00 || channel.mode() == 0b01 && !channel.two_d;
        if channel.brc > 0 {
            channel.brc -= 1;
            channel.bndt = channel.br1 & BNDT;
            channel.block_start();
        } else {
            channel.spend(Conditioned::RepeatedBlock);
            complete |= channel.mode() == 0b01;
            complete |= self.link_follow(x, cx)?;
        }
        if complete {
            self.complete(x, cx);
        }
        Ok(())
    }

    /// Channel `x` has loaded its next item.
    fn link_finish(&mut self, x: usize, cx: &mut BusCx) -> Result<(), &'static str> {
        let channel = &mut self.channels[x];
        let Phase::Link(link) = std::mem::take(&mut channel.phase) else { return Ok(()) };
        if link.conditioned == Conditioned::Link
            && let Some(trigger) = &mut channel.trigger
        {
            trigger.spend();
        }
        let is_null = link.llr & UB1 != 0 && channel.br1 & BNDT == 0;
        if is_null {
            // Section 17.4.16: "a programmed linked-list item LLIn+1 with a
            // null data transfer".
            channel.raise(USEF, cx.cycle);
        }
        if is_null || channel.cr & LSM != 0 {
            channel.disable();
        } else {
            self.item_start(x, cx)?;
        }
        if link.mode == 0b10 {
            self.complete(x, cx);
        }
        Ok(())
    }

    /// The transfer complete event of channel `x`.
    fn complete(&mut self, x: usize, cx: &mut BusCx) {
        self.channels[x].raise(TCF, cx.cycle);
        let event = &mut self.events[x];
        // Section 17.7: "a high pulse of one clock cycle".
        event.until = Some(cx.cycle + 1);
        cx.drive(event.driver, Drive::High);
    }

    /// Drive the events low whose pulse is over, or was never begun.
    fn drive_events(&mut self, cx: &mut BusCx) {
        for event in &mut self.events {
            if event.until.is_none_or(|until| until <= cx.cycle) {
                event.until = None;
                cx.drive(event.driver, Drive::Low);
            }
        }
    }

    // ---- the ports ----

    /// End what is over at this cycle, and grant the ports that are free.
    fn arbitrate(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.arrive(cx);
        self.is_clocked = cx.nets.level(self.hclk) != Level::Low;
        if !self.is_clocked {
            self.publish(cx);
            return Ok(());
        }
        if self.events.iter().any(|event| event.until.is_some_and(|until| until <= cx.cycle)) {
            self.drive_events(cx);
        }
        for x in 0..self.channels.len() {
            let channel = &self.channels[x];
            let ahead = self.ports.iter().any(|port| port.is_ahead(x, cx.cycle));
            if channel.is_block_done() && !ahead {
                self.block_finish(x, cx)?;
            } else if matches!(&channel.phase, Phase::Link(link) if link.registers.is_empty()) {
                self.link_finish(x, cx)?;
            }
            self.suspend(x, cx.cycle);
        }
        // What a port granted to a write leaves may let the other one read.
        let ports = 0..self.ports.len();
        for port in ports.clone().chain(ports) {
            if self.ports[port].is_free(cx.cycle) {
                self.grant(port, cx);
            }
        }
        self.publish(cx);
        Ok(())
    }

    /// Suspend channel `x` if SUSP is set and nothing is under way. Section
    /// 17.4.3: that "means wait for the completion of any ongoing GPDMA
    /// transfer over its master ports".
    fn suspend(&mut self, x: usize, cycle: u64) {
        let at_work = self.ports.iter().any(|port| port.serves(x, cycle));
        let channel = &mut self.channels[x];
        let asked = channel.cr & (EN | SUSP) == EN | SUSP && !channel.suspended;
        if asked && !at_work && channel.arriving.is_empty() {
            channel.suspended = true;
            channel.raise(SUSPF, cycle);
        }
    }

    /// The beats that `port` would move for channel `x` on `side` now, if it
    /// may.
    fn wants(&self, port: usize, x: usize, side: Side, cx: &BusCx) -> Option<u32> {
        let channel = &self.channels[x];
        let allocated = match side {
            Side::Source => channel.tr1 & SAP,
            Side::Destination => channel.tr1 & DAP,
            Side::Link => channel.cr & LAP,
        };
        // An LPDMA channel writes with the grant of its read.
        let writes_alone = self.lpdma && side == Side::Destination;
        if !channel.is_active() || usize::from(allocated != 0) != port || writes_alone {
            return None;
        }
        if channel.is_held(side) || channel.needs_request(side) && !self.is_requested(x, cx) {
            return None;
        }
        channel.beats(side, self.ports.iter().any(|port| port.is_granted(x)))
    }

    /// Whether the peripheral of channel `x` requests, at a cycle at which the
    /// channel takes that.
    fn is_requested(&self, x: usize, cx: &BusCx) -> bool {
        let channel = &self.channels[x];
        cx.cycle >= channel.request_from
            && channel
                .line
                .is_some_and(|line| cx.nets.level(self.requests[line].net) == Level::High)
    }

    /// Grant `port` to a channel that wants it, if one does.
    fn grant(&mut self, port: usize, cx: &mut BusCx) {
        let wanting = |sides: &[Side]| -> Vec<Want> {
            let wants = |&(x, _): &(usize, &Channel)| {
                sides.iter().any(|&side| self.wants(port, x, side, cx).is_some())
            };
            let channels = self.channels.iter().enumerate();
            let channels = channels.filter(|(_, channel)| channel.is_active()).filter(wants);
            channels.map(|(x, channel)| (x, channel.priority())).collect()
        };
        let (reads, writes) = (wanting(&[Side::Source, Side::Link]), wanting(&[Side::Destination]));
        let Some((x, write)) = self.ports[port].arbiter.grant(&reads, &writes) else { return };
        let side = match self.channels[x].phase {
            Phase::Link(_) => Side::Link,
            _ if write => Side::Destination,
            _ => Side::Source,
        };
        let Some(beats) = self.wants(port, x, side, cx) else { return };
        let channel = &mut self.channels[x];
        if side == Side::Destination {
            channel.write_grant(beats);
            if beats > 1 && channel.destination_width() == 1 {
                fsmc_check(channel.dar, cx);
            }
        }
        if channel.is_requested(side) {
            channel.request_from = cx.cycle + BETWEEN_REQUESTS;
            let line = channel.line.map(|line| &mut self.requests[line]);
            if let Some(handshake) = line.and_then(|line| line.handshake.as_mut()) {
                handshake.acknowledge(cx);
            }
        }
        self.ports[port].work = Some(Work { channel: x, side, at: cx.cycle + GRANT, beats });
    }

    /// What to wait for after `cycle`: the requests and triggers of the enabled
    /// channels, and the first cycle at which something is due, if anything is.
    fn waits(&self, cycle: u64) -> (Vec<NetId>, Option<u64>) {
        let (mut nets, mut cycles) = (Vec::new(), Vec::new());
        for channel in self.channels.iter().filter(|channel| channel.enabled()) {
            nets.extend(channel.line.map(|line| self.requests[line].net));
            nets.extend(channel.trigger.as_ref().map(Trigger::net));
            cycles.extend(channel.arriving.front().map(|beat| beat.at));
            cycles.push(channel.request_from);
        }
        for port in &self.ports {
            cycles.extend(port.work.map(|work| work.at));
            // At the last cycle of an access the port is free, and after it
            // the channel is.
            let last = port.last.map(|(_, until)| until);
            cycles.extend(last.into_iter().flat_map(|until| [until, until + 1]));
        }
        if !self.is_clocked {
            nets.push(self.hclk);
        }
        cycles.extend(self.events.iter().filter_map(|event| event.until));
        (nets, cycles.into_iter().filter(|&at| at > cycle).min())
    }

    /// Tell the peripherals which of their requests a channel waits for and
    /// what it has done, and the gate whether closing it would stop a channel.
    fn publish(&mut self, cx: &mut BusCx) {
        let serving = self.channels.iter().filter_map(|channel| Some((channel.line?, channel)));
        let serving: Vec<_> = serving.collect();
        for (index, request) in self.requests.iter_mut().enumerate() {
            let serving = serving.iter().find(|&&(line, _)| line == index);
            if let Some(handshake) = &mut request.handshake {
                handshake.drive_ready(serving.is_some(), cx);
            }
            // No peripheral with a request here asks for the item that is under
            // way.
            let progress = serving.map(|(_, channel)| {
                let is_followed = channel.brc > 0 || !channel.is_last();
                Progress { left: channel.left(), serving: None, is_followed }
            });
            if progress.is_some() || request.published {
                progress_tell(&request.signal, progress, cx);
            }
            request.published = serving.is_some();
        }
        let selected = self.channels.iter().filter(|channel| channel.enabled());
        let selected = selected.filter_map(|channel| Some(channel.selected_trigger()?.0));
        let lines = selected.filter(|&id| id < self.exti_lines()).fold(0, |all, id| all | 1 << id);
        if cx.shared::<Shared>().exti_triggers.get(&self.base) != Some(&lines) {
            cx.shared_mut::<Shared>().exti_triggers.insert(self.base, lines);
        }
        let working = self.channels.iter().any(|channel| channel.enabled() && !channel.suspended);
        let hold = if working { Hold::Working("a DMA") } else { Hold::Idle };
        gate::hold_tell(self.gate, hold, cx);
        self.clock_ask(working, cx);
    }

    // ---- Stop mode ----

    /// Tell the gate whether it is to work in Stop mode, and there, whether it
    /// asks for the bus clocks.
    fn clock_ask(&mut self, works: bool, cx: &mut BusCx) {
        let asks = self.is_stopped && self.is_at_work(cx);
        let since = self.in_stop.asks_bus.unwrap_or(cx.time());
        let told = InStop { works, asks_bus: asks.then_some(since), ..InStop::default() };
        if std::mem::replace(&mut self.in_stop, told) != told {
            cx.shared_mut::<Shared>().gates.in_stop_set(self.gate, told);
        }
    }

    /// Whether a channel has something to do, or requests its interrupt:
    /// section 17.4.17.
    // TODO: measure on hardware whether a hit of a trigger alone keeps the
    // clock on while the request is still to come. The model has it on for the
    // two.
    fn is_at_work(&self, cx: &BusCx) -> bool {
        let interrupts = self.channels.iter().any(|channel| channel.interrupt(cx.cycle));
        let sides = [Side::Source, Side::Destination, Side::Link];
        let wants = |port: usize, x: usize| {
            sides.iter().any(|&side| self.wants(port, x, side, cx).is_some())
        };
        interrupts
            || self.waits(cx.cycle).1.is_some()
            || (0..self.ports.len()).any(|port| (0..self.channels.len()).any(|x| wants(port, x)))
    }

    /// Refuse a Stop mode in which an enabled channel would not work.
    fn stop_enter(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        if !self.in_stop.works {
            return Ok(());
        }
        let shared = cx.shared::<Shared>();
        let last = if self.lpdma { STOP_2 } else { STOP_2 - 1 };
        if shared.lpms > last {
            return Err(
                "a Stop mode in which a DMA with a channel enabled has no function: Stop 3, \
                        and for the GPDMA Stop 2",
            );
        }
        if self.amen.is_some_and(|bit| shared.srdamr & bit == 0) {
            return Err(
                "Stop mode with a channel of the LPDMA enabled and LPDMA1AMEN in RCC_SRDAMR \
                        clear",
            );
        }
        if self.is_at_work(cx) {
            // Section 10.7.4: "the low-power mode entry is delayed until the
            // clock request is released".
            return Err("Stop mode entered while a DMA asks for its clock, which delays it");
        }
        Ok(())
    }

    // ---- registers ----

    /// Set a register of channel `x` that a linked-list item may hold.
    fn set(&mut self, x: usize, register: Linked, value: u32) -> Result<(), &'static str> {
        // "A secure write is ignored when GPDMA_SECCFGR.SECx = 0."
        let is_secure = self.secure >> x & 1 != 0;
        let value = match register {
            Linked::Tr1 if !is_secure => value & !(SSEC | DSEC),
            _ => value,
        };
        // The LPDMA has neither ports nor DREQ. Embassy sets their bits in its
        // linked lists, and has tested that on a NUCLEO-U575ZI-Q.
        let value = match register {
            Linked::Tr1 if self.lpdma => value & !(SAP | DAP),
            Linked::Tr2 if self.lpdma => value & !DREQ,
            _ => value,
        };
        let channel = &mut self.channels[x];
        let (field, bits) = match register {
            Linked::Tr1 if self.lpdma => (&mut channel.tr1, 0x800B_880B),
            Linked::Tr1 => (&mut channel.tr1, 0xCFFB_FBFB),
            Linked::Tr2 if self.lpdma => (&mut channel.tr2, 0xC31F_CA1F),
            Linked::Tr2 => (&mut channel.tr2, 0xC37F_CE7F),
            Linked::Br1 if channel.two_d => (&mut channel.br1, 0xF7FF_FFFF),
            Linked::Br1 => (&mut channel.br1, BNDT),
            Linked::Sar => (&mut channel.sar, u32::MAX),
            Linked::Dar => (&mut channel.dar, u32::MAX),
            Linked::Tr3 => (&mut channel.tr3, 0x1FFF_1FFF),
            Linked::Br2 => (&mut channel.br2, u32::MAX),
            // "The two low-significant bits are write ignored."
            Linked::Llr if channel.two_d => (&mut channel.llr, UPDATES | LA | 0b11),
            Linked::Llr => (&mut channel.llr, (UPDATES & !UPDATES_2D) | LA | 0b11),
        };
        if value & !bits != 0 {
            return Err("a reserved bit of a DMA channel's register");
        }
        *field = if register == Linked::Llr { value & !0b11 } else { value };
        channel.stale &= !register.bit();
        if register == Linked::Br1 {
            channel.counts_restore();
        }
        Ok(())
    }

    /// The channel and the register at `offset`, as `reg`'s offsets for channel
    /// 0 give it, if the channel has it.
    fn channel_register(&self, offset: u32) -> Option<(usize, u32)> {
        let from = offset.checked_sub(reg::LBAR)?;
        let x = (from / reg::STRIDE) as usize;
        let register = reg::LBAR + from % reg::STRIDE;
        let channel = self.channels.get(x)?;
        let known = match register {
            reg::LBAR | reg::FCR | reg::SR | reg::CR | reg::LLR => true,
            reg::TR3 | reg::BR2 => channel.two_d,
            register => (reg::TR1..=reg::DAR).contains(&register),
        };
        known.then_some((x, register))
    }

    /// Whether `offset` is where CxTR3 would be of a channel of the GPDMA
    /// without 2D addressing.
    fn is_linear_tr3(&self, offset: u32) -> bool {
        let has_two_d = self.channels.iter().any(|channel| channel.two_d);
        let place = offset.checked_sub(reg::TR3).filter(|from| from % reg::STRIDE == 0);
        let channel = place.and_then(|from| self.channels.get((from / reg::STRIDE) as usize));
        has_two_d && channel.is_some_and(|channel| !channel.two_d)
    }

    /// Whether an access may reach a register of channel `x`.
    ///
    /// Section 17.4.14: a Non-secure read of one of a secure channel "is forced
    /// to return 0", a write "has no impact", and either is an illegal access.
    /// Section 17.4.15 has the same of an unprivileged access to a privileged
    /// one, without the last.
    fn channel_passes(&self, x: usize, cx: &mut BusCx) -> bool {
        let rights = cx.rights();
        let verdict = if self.secure >> x & 1 != 0 && !rights.secure {
            Verdict::Illegal
        } else if self.privileged >> x & 1 != 0 && !rights.privileged {
            Verdict::Denied
        } else {
            Verdict::Open
        };
        gtzc::passes(verdict, self.source, cx)
    }

    /// Whether an access may reach a register for Secure code, or for Secure
    /// and privileged code: "All secure registers in TrustZone-aware
    /// peripherals are RAZ/WI" with TrustZone off (section 3.5.7).
    fn secure_passes(&self, needs_privilege: bool, cx: &mut BusCx) -> bool {
        gtzc::trusted_passes(needs_privilege, self.source, cx)
    }

    /// The masked interrupt status of the channels of `among` that the access
    /// may see: "An unprivileged software is restricted to read the status of
    /// unprivileged […] channels" (sections 17.8.4 and 17.8.5).
    fn masked_status(&self, among: u32, cx: &BusCx) -> u32 {
        let privileged = if cx.rights().privileged { 0 } else { self.privileged };
        // "A logical OR of all the flags of GPDMA_CxSR, each source flag being
        // enabled".
        let requesting =
            |(x, channel): (usize, &Channel)| u32::from(channel.interrupt(u64::MAX)) << x;
        let all: u32 = self.channels.iter().enumerate().map(requesting).sum();
        all & among & !privileged
    }

    /// Write SECCFGR, PRIVCFGR or RCFGLOCKR: sections 17.8.1 to 17.8.3.
    fn rights_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), &'static str> {
        let rights = cx.rights();
        let passes = match offset {
            reg::PRIVCFGR => rights.privileged,
            _ => self.secure_passes(true, cx),
        };
        if !passes {
            return Ok(());
        }
        if value >> self.channels.len() != 0 {
            return Err("a reserved bit of a DMA's SECCFGR, PRIVCFGR or RCFGLOCKR");
        }
        if offset == reg::RCFGLOCKR {
            self.locked |= value;
            return Ok(());
        }
        // "This register is read-only when GPDMA_CxCR.EN = 1."
        let channels = self.channels.iter().enumerate();
        let enabled =
            channels.filter(|(_, channel)| channel.enabled()).fold(0, |all, (x, _)| all | 1 << x);
        let kept = self.locked | enabled;
        if offset == reg::PRIVCFGR {
            // "If a channel x is configured as secure (GPDMA_SECCFGR.SECx = 1),
            // the PRIVx bit can be written only by a secure (and privileged)
            // agent."
            let kept = kept | if rights.secure { 0 } else { self.secure };
            self.privileged = self.privileged & kept | value & !kept;
            return Ok(());
        }
        self.secure = self.secure & kept | value & !kept;
        for (x, channel) in self.channels.iter_mut().enumerate() {
            // "When GPDMA_SECCFGR.SECx is deasserted, this SSEC bit is also
            // deasserted by hardware".
            if self.secure >> x & 1 == 0 {
                channel.tr1 &= !(SSEC | DSEC);
            }
        }
        self.security_tell(cx);
        Ok(())
    }

    /// Tell which channels are secure, which RCC and DBGMCU go by.
    fn security_tell(&self, cx: &mut BusCx) {
        let state = &mut cx.shared_mut::<Shared>().u5.aware;
        *if self.lpdma { &mut state.lpdma } else { &mut state.gpdma } = self.secure;
    }

    fn register(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some((x, register)) = self.channel_register(offset) {
            if !self.channel_passes(x, cx) {
                return Ok(0);
            }
            let channel = &self.channels[x];
            return Ok(match register {
                reg::LBAR => channel.lbar,
                // Write-only.
                reg::FCR => 0,
                reg::SR => channel.sr(),
                reg::CR => channel.cr,
                reg::TR1 => channel.tr1,
                reg::TR2 => channel.tr2,
                reg::BR1 => channel.br1(),
                reg::SAR => channel.sar,
                reg::DAR => channel.dar,
                reg::TR3 => channel.tr3,
                reg::BR2 => channel.br2,
                _ => channel.llr,
            });
        }
        match offset {
            // "If a channel x is in secure state […], a read access to the
            // masked interrupt status bit MISx of this channel x returns zero."
            reg::MISR => Ok(self.masked_status(!self.secure, cx)),
            reg::SMISR if !self.secure_passes(false, cx) => Ok(0),
            reg::SMISR => Ok(self.masked_status(self.secure, cx)),
            reg::SECCFGR => Ok(self.secure),
            reg::PRIVCFGR => Ok(self.privileged),
            reg::RCFGLOCKR => Ok(self.locked),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let refused = |what| PeripheralFault::Unmodelled { what };
        let Some((x, register)) = self.channel_register(offset) else {
            return match offset {
                // Read-only.
                reg::MISR | reg::SMISR => Ok(()),
                reg::SECCFGR | reg::PRIVCFGR | reg::RCFGLOCKR => {
                    self.rights_write(offset, value, cx).map_err(refused)
                }
                // Embassy writes 0, for no 2D addressing, on any channel. The
                // GPDMA has CxTR3 of channels 12 to 15 only (section 17.8.16).
                offset if value == 0 && self.is_linear_tr3(offset) => Ok(()),
                offset => Err(self.names.no_model(offset)),
            };
        };
        if !self.channel_passes(x, cx) {
            return Ok(());
        }
        let channel = &mut self.channels[x];
        let linked = match register {
            reg::FCR => {
                if value & !FLAGS != 0 {
                    return Err(refused("a reserved bit of a DMA channel's register"));
                }
                channel.flags_clear(value);
                return Ok(());
            }
            reg::SR => return Ok(()),
            reg::CR => return self.cr_write(x, value, cx).map_err(refused),
            // The others are "read-only when GPDMA_CxCR.EN = 1".
            _ if channel.enabled() => return Ok(()),
            // "This register must be written by a privileged software."
            reg::LBAR if !cx.rights().privileged => return Ok(()),
            reg::LBAR => {
                if value & 0xFFFF != 0 {
                    return Err(refused("a reserved bit of a DMA channel's register"));
                }
                channel.lbar = value;
                return Ok(());
            }
            reg::TR1 => Linked::Tr1,
            reg::TR2 => Linked::Tr2,
            reg::BR1 => Linked::Br1,
            reg::SAR => Linked::Sar,
            reg::DAR => Linked::Dar,
            reg::TR3 => Linked::Tr3,
            reg::BR2 => Linked::Br2,
            _ => Linked::Llr,
        };
        self.set(x, linked, value).map_err(refused)
    }

    fn cr_write(&mut self, x: usize, value: u32, cx: &mut BusCx) -> Result<(), &'static str> {
        let port = if self.lpdma { 0 } else { LAP };
        if value & !(PRIO | port | LSM | ENABLES | SUSP | RESET | EN) != 0 {
            return Err("a reserved bit of a DMA channel's register");
        }
        let channel = &mut self.channels[x];
        let enabled = channel.enabled();
        // PRIO, LAP and LSM are read-only while EN is set.
        let writable = if enabled { ENABLES } else { ENABLES | PRIO | LAP | LSM };
        channel.cr = channel.cr & !writable | value & writable;
        if value & RESET != 0 {
            return channel.reset();
        }
        if !enabled {
            // SUSP is for "an active channel" (section 17.8.10). Embassy sets
            // it in any, waits for SUSPF or IDLEF, and then sets RESET.
            channel.cr = channel.cr & !SUSP | value & SUSP;
            channel.suspended &= value & SUSP != 0;
            return if value & EN != 0 { self.enable(x, cx) } else { Ok(()) };
        }
        // A write of 0 to EN is ignored.
        channel.cr = channel.cr & !SUSP | value & SUSP;
        if value & SUSP == 0 {
            channel.suspended = false;
        }
        Ok(())
    }

    /// Set channel `x`'s EN, with the rest of its registers written.
    fn enable(&mut self, x: usize, cx: &mut BusCx) -> Result<(), &'static str> {
        let channel = &mut self.channels[x];
        if channel.cr & SUSP != 0 {
            return Err("a DMA channel enabled with SUSP set");
        }
        if channel.broken {
            return Err("a DMA channel enabled after a data transfer error without a RESET");
        }
        // The addresses do not matter to an item without data.
        let addresses = Linked::Sar.bit() | Linked::Dar.bit();
        let unused = if channel.br1 & BNDT == 0 { addresses } else { 0 };
        if channel.stale & !unused != 0 {
            return Err("a DMA channel enabled after an abort or a link transfer error \
                        without its registers written again");
        }
        channel.stale = 0;
        channel.cr |= EN;
        channel.trigger = None;
        self.item_start(x, cx)
    }

    fn access_check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a DMA with its clock disabled in RCC",
            });
        }
        if size != Size::Word {
            // Section 17.8: "The GPDMA registers must be accessed with an
            // aligned 32-bit word data access."
            return Err(PeripheralFault::Unmodelled {
                what: "a byte or halfword access to a DMA register",
            });
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(size, cx)?;
        self.register(addr - self.base, cx)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.access_check(size, cx)?;
        self.register_write(addr - self.base, value, cx)?;
        self.publish(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        // Standby and Shutdown reset it.
        self.is_stopped = mode.is_some() && cx.shared::<Shared>().standby.is_none();
        if self.is_stopped {
            self.stop_enter(cx).map_err(|what| PeripheralFault::Unmodelled { what })?;
        }
        self.publish(cx);
        Ok(true)
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.channels.iter().zip(&self.irqs).filter(|(c, _)| c.interrupt(cycle));
        requested.fold(0, |lines, (_, irq)| lines | 1 << irq)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let levels: Vec<_> =
            self.requests.iter().map(|r| r.handshake.as_ref().map(|line| line.level)).collect();
        let published: Vec<_> = self.requests.iter().map(|request| request.published).collect();
        self.clone_from(initial);
        for ((request, level), published) in self.requests.iter_mut().zip(levels).zip(published) {
            request.published = published;
            if let (Some(line), Some(level)) = (&mut request.handshake, level) {
                line.keep(level, cx);
            }
        }
        self.security_tell(cx);
        self.drive_events(cx);
        self.publish(cx);
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests;
