//! An I2C controller, a Synopsys DW_apb_i2c: RP2040 datasheet section 4.3.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`I2c`], and what happens over time is the master on the
//! bus. SCL and SDA are nets inside the chip, which pins with the I2C as
//! their function follow (see [`crate::pad`]): low, which the pad drives
//! with its output enabled, or released, which leaves the pin to the
//! pulls. The I2C reads the lines at those pins.
//!
//! # What is modelled
//!
//! The master, with 7-bit addresses, in standard and fast mode. Commands
//! go through the transmit FIFO (section 4.3.7): a write sends its byte, a
//! read receives one, RESTART asks for a repeated START before the
//! command, or a STOP and a START with IC_RESTART_EN clear, and STOP for a
//! STOP after it. A change of direction is a repeated START too. With the
//! FIFO empty and no STOP, the master holds SCL low: a transmitter after
//! the acknowledge, a receiver before it, as only the next command says
//! whether it acknowledges (figure 81). A byte received enters the receive
//! FIFO before its acknowledge.
//!
//! A NACK to the address or to a byte written, and lost arbitration, abort
//! the transfer: TX_ABRT with its source, and both FIFOs flushed and held
//! so until IC_CLR_TX_ABRT is read. After a NACK the master sends a STOP.
//! After lost arbitration it releases the bus. Disabling the I2C while the
//! master holds SCL low waiting for a command leaves it so, as section
//! 4.3.10.3 has it, until a command comes.
//!
//! The DREQs of the FIFOs pace the DMA (see [`crate::dreq`]), while the
//! I2C and the DMA for the FIFO are enabled: TX carries the words the
//! transmit FIFO can take until it holds more than DMATDL, and RX those the
//! receive FIFO holds above DMARDL. A core's access to a FIFO while a busy
//! DMA channel is paced by its DREQ faults.
//!
//! A fault when selected: slave mode, 10-bit addresses, General Calls and
//! START bytes, ABORT, TX_CMD_BLOCK, holding the bus with the receive FIFO
//! full, a receive hold time, counts below the least of section 4.3.14.1,
//! a transmit hold time as long as the low period, a reserved
//! target address, disabling the I2C during a byte, a transfer with no pin
//! as SCL or SDA, and another device holding the bus at a START.
//!
//! # Timing model
//!
//! In cycles of `clk_sys`, which is `ic_clk` (section 4.3.1.2), from the
//! counts of the speed IC_CON selects (table 470). SCL is low for LCNT + 1
//! cycles and high for HCNT + IC_FS_SPKLEN + 7 (section 4.3.14.1), counted
//! from when the master sees it high, so that a device holding it low
//! stretches the clock. SDA changes IC_SDA_TX_HOLD cycles after SCL falls,
//! at least one. The master samples SDA at the end of the high period. A
//! START pulls SDA low, and SCL a tHD;STA later. A repeated START releases
//! SDA, then SCL, pulls SDA low a tSU;STA after SCL rose, and SCL a tHD;STA
//! later. A STOP pulls SDA low, releases SCL, and releases SDA a tSU;STO
//! after SCL rose. A START waits for tBUF after a STOP.
// TODO: measure on hardware: the cycles the master adds to each count of
// table 470 for START, repeated START and STOP, when it samples SDA in the
// high period, when a command popped from the transmit FIFO begins after a
// write of IC_DATA_CMD (the model: at once, and a master that held SCL low
// for it counts the low period again from there), what reads of the IC_CLR
// registers return (the model: the bit they clear, as IC_CLR_ACTIVITY has
// it), and what SCL and SDA are while no pin has them.

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::dreq::Dreq;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

const IC_CON: u32 = 0x00;
const IC_TAR: u32 = 0x04;
const IC_SAR: u32 = 0x08;
const IC_DATA_CMD: u32 = 0x10;
const IC_SS_SCL_HCNT: u32 = 0x14;
const IC_SS_SCL_LCNT: u32 = 0x18;
const IC_FS_SCL_HCNT: u32 = 0x1C;
const IC_FS_SCL_LCNT: u32 = 0x20;
const IC_INTR_STAT: u32 = 0x2C;
const IC_INTR_MASK: u32 = 0x30;
const IC_RAW_INTR_STAT: u32 = 0x34;
const IC_RX_TL: u32 = 0x38;
const IC_TX_TL: u32 = 0x3C;
const IC_CLR_INTR: u32 = 0x40;
const IC_CLR_RX_UNDER: u32 = 0x44;
const IC_CLR_RX_OVER: u32 = 0x48;
const IC_CLR_TX_OVER: u32 = 0x4C;
const IC_CLR_RD_REQ: u32 = 0x50;
const IC_CLR_TX_ABRT: u32 = 0x54;
const IC_CLR_RX_DONE: u32 = 0x58;
const IC_CLR_ACTIVITY: u32 = 0x5C;
const IC_CLR_STOP_DET: u32 = 0x60;
const IC_CLR_START_DET: u32 = 0x64;
const IC_CLR_GEN_CALL: u32 = 0x68;
const IC_ENABLE: u32 = 0x6C;
const IC_STATUS: u32 = 0x70;
const IC_TXFLR: u32 = 0x74;
const IC_RXFLR: u32 = 0x78;
const IC_SDA_HOLD: u32 = 0x7C;
const IC_TX_ABRT_SOURCE: u32 = 0x80;
const IC_SLV_DATA_NACK_ONLY: u32 = 0x84;
const IC_DMA_CR: u32 = 0x88;
const IC_DMA_TDLR: u32 = 0x8C;
const IC_DMA_RDLR: u32 = 0x90;
const IC_SDA_SETUP: u32 = 0x94;
const IC_ACK_GENERAL_CALL: u32 = 0x98;
const IC_ENABLE_STATUS: u32 = 0x9C;
const IC_FS_SPKLEN: u32 = 0xA0;
const IC_CLR_RESTART_DET: u32 = 0xA8;
const IC_COMP_PARAM_1: u32 = 0xF4;
const IC_COMP_VERSION: u32 = 0xF8;
const IC_COMP_TYPE: u32 = 0xFC;

// Reset values (tables 474 to 515).
const CON_RESET: u32 = 0x65;
const ADDRESS_RESET: u32 = 0x55;
const SS_HCNT_RESET: u32 = 0x28;
const SS_LCNT_RESET: u32 = 0x2F;
const FS_HCNT_RESET: u32 = 0x06;
const FS_LCNT_RESET: u32 = 0x0D;
const MASK_RESET: u32 = 0x8FF;
const SDA_SETUP_RESET: u32 = 0x64;
const SPKLEN_RESET: u32 = 0x07;
/// IC_COMP_VERSION and IC_COMP_TYPE (tables 514 and 515).
const COMP_VERSION: u32 = 0x3230_312A;
const COMP_TYPE: u32 = 0x4457_0140;

/// The registers the model implements.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "IC_CON", offset: IC_CON, reset: Some(CON_RESET) },
    Modelled { name: "IC_TAR", offset: IC_TAR, reset: Some(ADDRESS_RESET) },
    Modelled { name: "IC_SAR", offset: IC_SAR, reset: Some(ADDRESS_RESET) },
    Modelled { name: "IC_DATA_CMD", offset: IC_DATA_CMD, reset: Some(0) },
    Modelled { name: "IC_SS_SCL_HCNT", offset: IC_SS_SCL_HCNT, reset: Some(SS_HCNT_RESET) },
    Modelled { name: "IC_SS_SCL_LCNT", offset: IC_SS_SCL_LCNT, reset: Some(SS_LCNT_RESET) },
    Modelled { name: "IC_FS_SCL_HCNT", offset: IC_FS_SCL_HCNT, reset: Some(FS_HCNT_RESET) },
    Modelled { name: "IC_FS_SCL_LCNT", offset: IC_FS_SCL_LCNT, reset: Some(FS_LCNT_RESET) },
    Modelled { name: "IC_INTR_STAT", offset: IC_INTR_STAT, reset: Some(0) },
    Modelled { name: "IC_INTR_MASK", offset: IC_INTR_MASK, reset: Some(MASK_RESET) },
    Modelled { name: "IC_RAW_INTR_STAT", offset: IC_RAW_INTR_STAT, reset: Some(0) },
    Modelled { name: "IC_RX_TL", offset: IC_RX_TL, reset: Some(0) },
    Modelled { name: "IC_TX_TL", offset: IC_TX_TL, reset: Some(0) },
    Modelled { name: "IC_CLR_INTR", offset: IC_CLR_INTR, reset: Some(0) },
    Modelled { name: "IC_CLR_RX_UNDER", offset: IC_CLR_RX_UNDER, reset: Some(0) },
    Modelled { name: "IC_CLR_RX_OVER", offset: IC_CLR_RX_OVER, reset: Some(0) },
    Modelled { name: "IC_CLR_TX_OVER", offset: IC_CLR_TX_OVER, reset: Some(0) },
    Modelled { name: "IC_CLR_RD_REQ", offset: IC_CLR_RD_REQ, reset: Some(0) },
    Modelled { name: "IC_CLR_TX_ABRT", offset: IC_CLR_TX_ABRT, reset: Some(0) },
    Modelled { name: "IC_CLR_RX_DONE", offset: IC_CLR_RX_DONE, reset: Some(0) },
    Modelled { name: "IC_CLR_ACTIVITY", offset: IC_CLR_ACTIVITY, reset: Some(0) },
    Modelled { name: "IC_CLR_STOP_DET", offset: IC_CLR_STOP_DET, reset: Some(0) },
    Modelled { name: "IC_CLR_START_DET", offset: IC_CLR_START_DET, reset: Some(0) },
    Modelled { name: "IC_CLR_GEN_CALL", offset: IC_CLR_GEN_CALL, reset: Some(0) },
    Modelled { name: "IC_ENABLE", offset: IC_ENABLE, reset: Some(0) },
    Modelled { name: "IC_STATUS", offset: IC_STATUS, reset: Some(TFNF | TFE) },
    Modelled { name: "IC_TXFLR", offset: IC_TXFLR, reset: Some(0) },
    Modelled { name: "IC_RXFLR", offset: IC_RXFLR, reset: Some(0) },
    Modelled { name: "IC_SDA_HOLD", offset: IC_SDA_HOLD, reset: Some(1) },
    Modelled { name: "IC_TX_ABRT_SOURCE", offset: IC_TX_ABRT_SOURCE, reset: Some(0) },
    Modelled { name: "IC_SLV_DATA_NACK_ONLY", offset: IC_SLV_DATA_NACK_ONLY, reset: Some(0) },
    Modelled { name: "IC_DMA_CR", offset: IC_DMA_CR, reset: Some(0) },
    Modelled { name: "IC_DMA_TDLR", offset: IC_DMA_TDLR, reset: Some(0) },
    Modelled { name: "IC_DMA_RDLR", offset: IC_DMA_RDLR, reset: Some(0) },
    Modelled { name: "IC_SDA_SETUP", offset: IC_SDA_SETUP, reset: Some(SDA_SETUP_RESET) },
    Modelled { name: "IC_ACK_GENERAL_CALL", offset: IC_ACK_GENERAL_CALL, reset: Some(1) },
    Modelled { name: "IC_ENABLE_STATUS", offset: IC_ENABLE_STATUS, reset: Some(0) },
    Modelled { name: "IC_FS_SPKLEN", offset: IC_FS_SPKLEN, reset: Some(SPKLEN_RESET) },
    Modelled { name: "IC_CLR_RESTART_DET", offset: IC_CLR_RESTART_DET, reset: Some(0) },
    Modelled { name: "IC_COMP_PARAM_1", offset: IC_COMP_PARAM_1, reset: Some(0) },
    Modelled { name: "IC_COMP_VERSION", offset: IC_COMP_VERSION, reset: Some(COMP_VERSION) },
    Modelled { name: "IC_COMP_TYPE", offset: IC_COMP_TYPE, reset: Some(COMP_TYPE) },
];

/// The FIFOs' depth: "16-element transmit buffer" and "16-element receive
/// buffer" (section 4.3.1).
const DEPTH: usize = 16;

// IC_CON (table 474). Bit 10 is read-only, and reads as 0.
const CON_BITS: u32 = 0x3FF;
const RX_FIFO_FULL_HLD_CTRL: u32 = 1 << 9;
const TX_EMPTY_CTRL: u32 = 1 << 8;
const IC_SLAVE_DISABLE: u32 = 1 << 6;
const IC_RESTART_EN: u32 = 1 << 5;
const IC_10BITADDR_MASTER: u32 = 1 << 4;
const SPEED: u32 = 3 << 1;
const SPEED_STANDARD: u32 = 1 << 1;
const SPEED_FAST: u32 = 2 << 1;
const MASTER_MODE: u32 = 1 << 0;

// IC_TAR (table 475).
const TAR_BITS: u32 = 0xFFF;
const SPECIAL: u32 = 1 << 11;

// IC_DATA_CMD (table 477).
const FIRST_DATA_BYTE: u32 = 1 << 11;
const RESTART: u16 = 1 << 10;
const STOP: u16 = 1 << 9;
const CMD: u16 = 1 << 8;

// IC_ENABLE (table 498).
const TX_CMD_BLOCK: u32 = 1 << 2;
const ABORT: u32 = 1 << 1;
const ENABLE: u32 = 1 << 0;

// IC_STATUS (table 499).
const MST_ACTIVITY: u32 = 1 << 5;
const RFF: u32 = 1 << 4;
const RFNE: u32 = 1 << 3;
const TFE: u32 = 1 << 2;
const TFNF: u32 = 1 << 1;
const ACTIVITY_STATUS: u32 = 1 << 0;

// The interrupts, as in IC_INTR_STAT, IC_INTR_MASK and IC_RAW_INTR_STAT
// (tables 482 to 484).
const RESTART_DET: u32 = 1 << 12;
const GEN_CALL: u32 = 1 << 11;
const START_DET: u32 = 1 << 10;
const STOP_DET: u32 = 1 << 9;
const ACTIVITY: u32 = 1 << 8;
const RX_DONE: u32 = 1 << 7;
const TX_ABRT: u32 = 1 << 6;
const RD_REQ: u32 = 1 << 5;
const TX_EMPTY: u32 = 1 << 4;
const TX_OVER: u32 = 1 << 3;
const RX_FULL: u32 = 1 << 2;
const RX_OVER: u32 = 1 << 1;
const RX_UNDER: u32 = 1 << 0;
const INTERRUPTS: u32 = 0x1FFF;
/// Those software clears, "Set by Hardware/Cleared by Software" (table
/// 472).
const CLEARABLE: u32 = INTERRUPTS & !(TX_EMPTY | RX_FULL);

// IC_TX_ABRT_SOURCE (table 503).
const ARB_LOST: u32 = 1 << 12;
const ABRT_TXDATA_NOACK: u32 = 1 << 3;
const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
const TX_FLUSH_CNT: u32 = 23;

// IC_DMA_CR (table 505).
const TDMAE: u32 = 1 << 1;
const RDMAE: u32 = 1 << 0;

// IC_SDA_HOLD (table 502).
const SDA_HOLD_BITS: u32 = 0xFF_FFFF;

/// An I2C's outputs to the pads: SCL and SDA, nets inside the chip with
/// the I2C's drivers on them. Low pulls the line low, and high releases
/// it.
#[derive(Clone, Copy)]
pub(crate) struct Outputs {
    scl: (NetId, DriverId),
    sda: (NetId, DriverId),
    /// DREQ_I2Cn_TX and DREQ_I2Cn_RX (table 120).
    pub dreqs: [Dreq; 2],
}

impl Outputs {
    /// The outputs of I2C `index`, released as after reset, and its DREQs,
    /// with no words.
    pub(crate) fn new(sim: &mut microsim_core::sim::Builder, index: usize) -> Outputs {
        let mut output = |name: &str| {
            let net = sim.add_net(format!("I2C{index}_{name}"));
            let driver = sim.add_driver(net, INTERNAL);
            sim.drive(driver, Drive::High);
            (net, driver)
        };
        let (scl, sda) = (output("SCL"), output("SDA"));
        let dreqs = ["TX", "RX"].map(|fifo| Dreq::new(sim, &format!("DREQ_I2C{index}_{fifo}"), 0));
        Outputs { scl, sda, dreqs }
    }

    /// The net of SDA, for a pin whose role in table 280 is 0, or SCL, for
    /// 1.
    pub(crate) fn of_role(&self, role: usize) -> NetId {
        [self.sda, self.scl][role].0
    }

    /// Release both lines, as after reset. The DREQs have no words.
    pub(crate) fn quiet(&self, cx: &mut BusCx) {
        for (_, driver) in [self.scl, self.sda] {
            if cx.nets.drive_of(driver) != Drive::High {
                cx.drive(driver, Drive::High);
            }
        }
        for dreq in &self.dreqs {
            if dreq.words(cx.nets) != 0 {
                dreq.offer(0, cx);
            }
        }
    }
}

/// The counts of the speed IC_CON selects, in cycles of `ic_clk`, taken at
/// a START.
#[derive(Clone, Copy)]
struct Counts {
    hcnt: u64,
    lcnt: u64,
    spklen: u64,
    /// IC_SDA_TX_HOLD, at least one cycle.
    hold: u64,
    /// tSU;STA (table 470): LCNT in standard mode and HCNT in fast mode.
    su_sta: u64,
    /// IC_RESTART_EN.
    restart_en: bool,
    /// The address of the target, from IC_TAR.
    address: u8,
}

/// Why a transfer ended early: RESETS put the I2C into reset.
struct Reset;

#[derive(Clone)]
pub(crate) struct I2c {
    /// 0 for I2C0 and 1 for I2C1.
    index: usize,
    /// The number of its interrupt.
    interrupt: u32,
    outputs: Outputs,
    con: u32,
    tar: u32,
    sar: u32,
    ss_hcnt: u32,
    ss_lcnt: u32,
    fs_hcnt: u32,
    fs_lcnt: u32,
    mask: u32,
    rx_tl: u32,
    tx_tl: u32,
    enable: u32,
    sda_hold: u32,
    slv_data_nack_only: u32,
    dma_cr: u32,
    dma_tdlr: u32,
    dma_rdlr: u32,
    /// The words the DREQs offer, TX and RX.
    offered: [usize; 2],
    sda_setup: u32,
    ack_general_call: u32,
    spklen: u32,
    /// The raw interrupt status.
    raw: u32,
    /// The interrupts among them that were raised at the cycle
    /// `raised_at`.
    fresh: u32,
    raised_at: u64,
    abort_source: u32,
    /// The commands, bits 10 to 0 of what was written to IC_DATA_CMD.
    tx: VecDeque<u16>,
    /// The bytes received, and whether each is the first after an
    /// address.
    rx: VecDeque<(u8, bool)>,
    /// The FIFOs are held flushed after a transmit abort.
    flushed: bool,
    /// The master is not idle: from a START to the end of its STOP, or to
    /// lost arbitration.
    active: bool,
    /// The master holds SCL low, waiting for a command.
    holding: bool,
    /// The most recently popped command is done, for TX_EMPTY_CTRL.
    done: bool,
    /// The next byte received is the first after an address.
    first: bool,
    /// How often RESETS had put the I2C into reset when the registers
    /// were last looked at.
    resets: u32,
}

impl I2c {
    pub(crate) fn new(index: usize, interrupt: u32, outputs: Outputs) -> I2c {
        I2c {
            index,
            interrupt,
            outputs,
            con: CON_RESET,
            tar: ADDRESS_RESET,
            sar: ADDRESS_RESET,
            ss_hcnt: SS_HCNT_RESET,
            ss_lcnt: SS_LCNT_RESET,
            fs_hcnt: FS_HCNT_RESET,
            fs_lcnt: FS_LCNT_RESET,
            mask: MASK_RESET,
            rx_tl: 0,
            tx_tl: 0,
            enable: 0,
            sda_hold: 1,
            slv_data_nack_only: 0,
            dma_cr: 0,
            dma_tdlr: 0,
            dma_rdlr: 0,
            offered: [0; 2],
            sda_setup: SDA_SETUP_RESET,
            ack_general_call: 1,
            spklen: SPKLEN_RESET,
            raw: 0,
            fresh: 0,
            raised_at: 0,
            abort_source: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            flushed: false,
            active: false,
            holding: false,
            done: true,
            first: false,
            resets: 0,
        }
    }

    /// Reset the registers if RESETS has put the I2C into reset since
    /// they were last looked at, and say whether it has.
    fn sync(&mut self, cx: &BusCx) -> bool {
        let resets = cx.shared::<Shared>().i2c_resets[self.index];
        let reset = resets != self.resets;
        if reset {
            self.reset();
            self.resets = resets;
        }
        reset
    }

    fn enabled(&self) -> bool {
        self.enable & ENABLE != 0
    }

    /// Raise interrupts in the raw status at `cycle`.
    fn raise(&mut self, interrupts: u32, cycle: u64) {
        let new = interrupts & !self.raw;
        if self.raised_at != cycle {
            (self.fresh, self.raised_at) = (0, cycle);
        }
        self.fresh |= new;
        self.raw |= new;
    }

    /// Have TX_EMPTY and RX_FULL as the FIFOs are now, ACTIVITY set while
    /// the master is active, and the DREQs offer what the FIFOs allow.
    fn update(&mut self, cx: &mut BusCx) {
        // TX_EMPTY: "the transmit buffer is at or below the threshold
        // value", and with TX_EMPTY_CTRL "the transmission of the
        // address/data from the internal shift register for the most
        // recently popped command is completed". Disabled, it is set
        // "provided there is activity in the master or slave state
        // machines" (table 484).
        let tx_empty = match self.enabled() {
            true => {
                self.tx.len() <= self.tx_tl as usize && (self.con & TX_EMPTY_CTRL == 0 || self.done)
            }
            false => self.active,
        };
        // RX_FULL: "Set when the receive buffer reaches or goes above the
        // RX_TL threshold", where "A value of 0 sets the threshold for 1
        // entry" (tables 484 and 485).
        let rx_full = self.enabled() && self.rx.len() > self.rx_tl as usize;
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        let levels = flag(tx_empty, TX_EMPTY) | flag(rx_full, RX_FULL);
        self.raise(levels | flag(self.active, ACTIVITY), cx.cycle);
        self.raw = self.raw & !(TX_EMPTY | RX_FULL) | levels;
        // DMA transfers are "single transfers on the bus, each initiated by
        // a request" (section 4.3.15.2): dma_tx_req while the transmit FIFO
        // holds no more than DMATDL, and dma_rx_req while the receive FIFO
        // holds DMARDL + 1 or more (tables 506 and 507). So the DMA may move
        // the words that take a FIFO to the other side of its watermark.
        // While the I2C is disabled or after an abort the FIFOs are kept
        // cleared (section 4.3.10.2.1, table 484), and nothing is offered.
        let open = self.enabled() && !self.flushed;
        let (tx, rx) = (self.tx.len(), self.rx.len());
        let (tdl, rdl) = (self.dma_tdlr as usize, self.dma_rdlr as usize);
        let words = [
            if open && self.dma_cr & TDMAE != 0 && tx <= tdl { tdl + 1 - tx } else { 0 },
            if open && self.dma_cr & RDMAE != 0 && rx > rdl { rx - rdl } else { 0 },
        ];
        for (index, dreq) in self.outputs.dreqs.iter().enumerate() {
            if words[index] != self.offered[index] {
                dreq.offer(words[index], cx);
            }
        }
        self.offered = words;
    }

    /// Refuse a core's access to the FIFO with the DREQ `dreq`, 0 for TX
    /// and 1 for RX, while a busy DMA channel is paced by it: "the user
    /// must not access a FIFO which is currently being serviced by the
    /// DMA" (section 2.5.3.2).
    fn check_served(&self, dreq: usize, cx: &BusCx) -> Result<(), Refused> {
        if !cx.outside() && self.outputs.dreqs[dreq].served(cx.nets) {
            return Err(Refused::Unmodelled("a core's access to an I2C FIFO that the DMA serves"));
        }
        Ok(())
    }

    /// Whether the model has the master as the registers set it up, for an
    /// enable.
    fn check(&self) -> Result<(), Refused> {
        let what = if self.con & (MASTER_MODE | IC_SLAVE_DISABLE) != MASTER_MODE | IC_SLAVE_DISABLE
        {
            "slave mode (MASTER_MODE, IC_SLAVE_DISABLE)"
        } else if self.con & IC_10BITADDR_MASTER != 0 {
            "10-bit addresses (IC_10BITADDR_MASTER)"
        } else if self.con & RX_FIFO_FULL_HLD_CTRL != 0 {
            "holding the bus with the receive FIFO full (RX_FIFO_FULL_HLD_CTRL)"
        } else if self.tar & SPECIAL != 0 {
            "a General Call or START byte (SPECIAL)"
        } else if self.sda_hold >> 16 != 0 {
            "a receive hold time (IC_SDA_RX_HOLD)"
        } else {
            let (hcnt, lcnt) = self.counts_of_speed();
            // "IC_SS_SCL_LCNT and IC_FS_SCL_LCNT register values must be
            // larger than IC_FS_SPKLEN + 7", and the HCNT ones "larger than
            // IC_FS_SPKLEN + 5" (section 4.3.14.1).
            if lcnt <= self.spklen + 7 {
                "an SCL low count of no more than IC_FS_SPKLEN + 7"
            } else if hcnt <= self.spklen + 5 {
                "an SCL high count of no more than IC_FS_SPKLEN + 5"
            } else if self.sda_hold & 0xFFFF > lcnt - 1 {
                // "the programmed value cannot be larger than N_SCL_LOW-2"
                // (table 502), with the low period LCNT + 1.
                "a transmit hold time (IC_SDA_TX_HOLD) longer than the SCL low period allows"
            } else {
                return Ok(());
            }
        };
        Err(Refused::Unmodelled(what))
    }

    /// The high and low counts of the speed IC_CON selects.
    fn counts_of_speed(&self) -> (u32, u32) {
        match self.con & SPEED {
            SPEED_STANDARD => (self.ss_hcnt, self.ss_lcnt),
            _ => (self.fs_hcnt, self.fs_lcnt),
        }
    }

    /// The counts for a transfer that starts now.
    fn counts(&self) -> Counts {
        let (hcnt, lcnt) = self.counts_of_speed();
        let standard = self.con & SPEED == SPEED_STANDARD;
        Counts {
            hcnt: hcnt.into(),
            lcnt: lcnt.into(),
            spklen: self.spklen.into(),
            hold: (self.sda_hold & 0xFFFF).max(1).into(),
            su_sta: if standard { lcnt } else { hcnt }.into(),
            restart_en: self.con & IC_RESTART_EN != 0,
            address: (self.tar & 0x7F) as u8,
        }
    }

    /// Take the next command out of the transmit FIFO, if the I2C is
    /// enabled and has one.
    fn pop(&mut self, cx: &mut BusCx) -> Option<u16> {
        self.sync(cx);
        if !self.enabled() || self.flushed {
            return None;
        }
        let command = self.tx.pop_front()?;
        (self.active, self.holding, self.done) = (true, false, false);
        self.update(cx);
        Some(command)
    }

    /// The command popped last is done.
    fn finished(&mut self, cx: &mut BusCx) {
        self.done = true;
        self.update(cx);
    }

    /// Take in the byte `data` received.
    fn received(&mut self, data: u8, cx: &mut BusCx) {
        if self.rx.len() == DEPTH {
            // "any data bytes received after the FIFO is full are lost"
            // (table 484).
            self.raise(RX_OVER, cx.cycle);
        } else {
            self.rx.push_back((data, self.first));
        }
        self.first = false;
        self.update(cx);
    }

    /// Abort the transfer for `source`: "The DW_apb_i2c flushes/resets/
    /// empties the TX_FIFO and RX_FIFO whenever there is a transmit abort",
    /// and they stay so "until the register IC_CLR_TX_ABRT is read" (table
    /// 484). TX_FLUSH_CNT counts the commands flushed (table 503).
    fn abort(&mut self, source: u32, cx: &mut BusCx) {
        let flushed = self.tx.len() as u32;
        self.abort_source = source | flushed << TX_FLUSH_CNT;
        (self.flushed, self.done) = (true, true);
        self.tx.clear();
        self.rx.clear();
        self.raise(TX_ABRT, cx.cycle);
        self.update(cx);
    }

    /// The master went idle, after a STOP or lost arbitration.
    fn idle(&mut self, cx: &mut BusCx) {
        (self.active, self.holding) = (false, false);
        if !self.enabled() {
            self.disabled(cx);
        }
        self.update(cx);
    }

    /// The I2C is disabled with the master idle: what "when ic_en goes to
    /// 0" clears (table 484).
    fn disabled(&mut self, cx: &mut BusCx) {
        self.raw &= !(TX_OVER | RX_OVER | RX_UNDER | ACTIVITY | GEN_CALL);
        self.abort_source &= !(0x1FF << TX_FLUSH_CNT);
        self.update(cx);
    }

    /// The level the pins with the line `line` as their function have: the
    /// OR of them (section 2.19.2), or None if no pin has it.
    fn line(&self, line: NetId, cx: &mut BusCx) -> Result<Option<bool>, &'static str> {
        let pads = cx.shared::<Shared>().bank0;
        let by = ["I2C0's SCL or SDA", "I2C1's SCL or SDA"][self.index];
        let mut level = None;
        for pad in pads.iter().filter(|pad| pad.follows_i2c() == Some(line)) {
            let high = pad
                .input(by, cx)
                .map_err(|_| "an I2C's SCL or SDA from a pad with its input disabled")?;
            level = Some(level.unwrap_or(false) | high);
        }
        Ok(level)
    }

    /// The nets of the pins with the line `line` as their function.
    fn pins(&self, line: NetId, cx: &BusCx) -> Vec<NetId> {
        let pads = cx.shared::<Shared>().bank0;
        pads.iter().filter(|pad| pad.follows_i2c() == Some(line)).map(|pad| pad.net).collect()
    }

    /// Whether the read of offset `offset` clears interrupts: the bits it
    /// clears.
    fn clears(offset: u32) -> Option<u32> {
        Some(match offset {
            IC_CLR_INTR => CLEARABLE,
            IC_CLR_RX_UNDER => RX_UNDER,
            IC_CLR_RX_OVER => RX_OVER,
            IC_CLR_TX_OVER => TX_OVER,
            IC_CLR_RD_REQ => RD_REQ,
            IC_CLR_TX_ABRT => TX_ABRT,
            IC_CLR_RX_DONE => RX_DONE,
            IC_CLR_ACTIVITY => ACTIVITY,
            IC_CLR_STOP_DET => STOP_DET,
            IC_CLR_START_DET => START_DET,
            IC_CLR_GEN_CALL => GEN_CALL,
            IC_CLR_RESTART_DET => RESTART_DET,
            _ => return None,
        })
    }
}

/// The master on the bus: where it is in time, and what it drives.
struct Master<'a> {
    cx: &'a Cx<Bus<I2c>>,
    outputs: Outputs,
    counts: Counts,
    /// How often RESETS had put the I2C into reset when the transfer began.
    resets: u32,
    /// The cycle SCL last fell at.
    fall: u64,
}

impl Master<'_> {
    /// Wait until the edge `cycle`. An error if RESETS has put the I2C into
    /// reset since the transfer began.
    async fn at(&self, cycle: u64) -> Result<(), Reset> {
        self.cx.until(cycle).await;
        let resets = self.resets;
        match self.cx.access(|i2c, bus| !i2c.block.sync(bus) && i2c.block.resets == resets) {
            true => Ok(()),
            false => Err(Reset),
        }
    }

    fn now(&self) -> u64 {
        self.cx.now()
    }

    /// Pull `line` low, or release it.
    fn set(&self, (_, driver): (NetId, DriverId), high: bool) {
        let drive = if high { Drive::High } else { Drive::Low };
        if self.cx.nets(|nets, _| nets.drive_of(driver)) != drive {
            self.cx.drive(driver, drive);
        }
    }

    /// The level of `line` at its pins. A fault for a pad with its input
    /// disabled. No pin is low, but transfers check for their pins first.
    fn level(&self, (line, _): (NetId, DriverId)) -> bool {
        self.cx.access(|i2c, bus| match i2c.block.line(line, bus) {
            Ok(level) => level.unwrap_or(false),
            Err(what) => {
                bus.fault(PeripheralFault::Unmodelled { what });
                false
            }
        })
    }

    /// Raise `interrupts` now.
    fn raise(&self, interrupts: u32) {
        self.cx.access(|i2c, bus| i2c.block.raise(interrupts, bus.cycle));
    }

    /// Release SCL and wait until it is high: the cycle it rose at.
    async fn release_scl(&self) -> Result<u64, Reset> {
        self.set(self.outputs.scl, true);
        loop {
            if self.level(self.outputs.scl) {
                return Ok(self.now());
            }
            // A device that holds SCL low stretches the clock (section
            // 4.3.9).
            let pins = self.cx.access(|i2c, bus| i2c.block.pins(self.outputs.scl.0, bus));
            let waits: Vec<_> = pins.into_iter().map(|net| self.cx.changed(net)).collect();
            first(waits).await;
            self.at(self.now()).await?;
        }
    }

    /// One clock with `sda` on SDA, from SCL low: SDA changes a hold time
    /// after SCL fell, and SCL rises after the low period. The master
    /// samples SDA at the end of the high period, and SCL falls. Returns
    /// what it sampled, or None if it lost arbitration: with `arbitrates`,
    /// SDA released and read low. Then SCL stays released.
    async fn clock(&mut self, sda: bool, arbitrates: bool) -> Result<Option<bool>, Reset> {
        let Counts { hcnt, lcnt, spklen, hold, .. } = self.counts;
        self.at(self.fall + hold).await?;
        self.set(self.outputs.sda, sda);
        self.at(self.fall + lcnt + 1).await?;
        let rose = self.release_scl().await?;
        let end = rose + hcnt + spklen + 7;
        self.at(end).await?;
        let level = self.level(self.outputs.sda);
        if arbitrates && sda && !level {
            return Ok(None);
        }
        self.set(self.outputs.scl, false);
        self.fall = end;
        Ok(Some(level))
    }

    /// Send the byte `byte`, MSB first, and take its acknowledge. Whether
    /// it was acknowledged, or None if arbitration was lost.
    async fn send(&mut self, byte: u8) -> Result<Option<bool>, Reset> {
        for bit in (0..8).rev() {
            // Arbitration is lost "if what is on the data bus is not what
            // is supposed to be transmitted" (table 503, ARB_LOST).
            if self.clock(byte >> bit & 1 != 0, true).await?.is_none() {
                return Ok(None);
            }
        }
        Ok(self.clock(true, false).await?.map(|level| !level))
    }

    /// Receive a byte, MSB first, with SDA released, up to its acknowledge.
    async fn receive(&mut self) -> Result<u8, Reset> {
        let mut byte = 0;
        for _ in 0..8 {
            let level = self.clock(true, false).await?.expect("no arbitration");
            byte = byte << 1 | u8::from(level);
        }
        Ok(byte)
    }

    /// A START: SDA falls with SCL high, and SCL a tHD;STA later (table
    /// 470).
    async fn start(&mut self, at: u64) -> Result<(), Reset> {
        self.at(at).await?;
        self.set(self.outputs.sda, false);
        self.raise(START_DET);
        self.fall = at + self.counts.hcnt;
        self.at(self.fall).await?;
        self.set(self.outputs.scl, false);
        Ok(())
    }

    /// A repeated START, from SCL low: SDA and then SCL are released, SDA
    /// falls a tSU;STA after SCL rose, and SCL a tHD;STA later (table 470).
    async fn restart(&mut self) -> Result<(), Reset> {
        let Counts { lcnt, hold, su_sta, hcnt, .. } = self.counts;
        self.at(self.fall + hold).await?;
        self.set(self.outputs.sda, true);
        self.at(self.fall + lcnt + 1).await?;
        let rose = self.release_scl().await?;
        self.at(rose + su_sta).await?;
        self.set(self.outputs.sda, false);
        self.raise(START_DET);
        self.fall = rose + su_sta + hcnt;
        self.at(self.fall).await?;
        self.set(self.outputs.scl, false);
        Ok(())
    }

    /// A STOP, from SCL low: SDA falls, SCL is released, and SDA rises a
    /// tSU;STO after SCL rose (table 470). Returns the cycle the bus is
    /// free from, a tBUF later.
    async fn stop(&mut self) -> Result<u64, Reset> {
        let Counts { hcnt, lcnt, hold, .. } = self.counts;
        self.at(self.fall + hold).await?;
        self.set(self.outputs.sda, false);
        self.at(self.fall + lcnt + 1).await?;
        let rose = self.release_scl().await?;
        self.at(rose + hcnt).await?;
        self.set(self.outputs.sda, true);
        self.cx.access(|i2c, bus| {
            i2c.block.raise(STOP_DET, bus.cycle);
            i2c.block.idle(bus);
        });
        Ok(rose + hcnt + lcnt)
    }

    /// Wait for the next command, holding SCL low. The low period counts
    /// again from when it comes, if the master had to wait.
    async fn next(&mut self) -> Result<u16, Reset> {
        loop {
            let command = self.cx.access(|i2c, bus| {
                let command = i2c.block.pop(bus);
                i2c.block.holding = command.is_none();
                command
            });
            if let Some(command) = command {
                self.fall = self.fall.max(self.now());
                return Ok(command);
            }
            self.cx.written().await;
            self.at(self.now()).await?;
        }
    }

    /// Lost arbitration: release the bus, and abort.
    fn lost(&self) {
        self.set(self.outputs.scl, true);
        self.set(self.outputs.sda, true);
        self.cx.access(|i2c, bus| {
            i2c.block.abort(ARB_LOST, bus);
            i2c.block.idle(bus);
        });
    }

    /// A transfer that begins with `command`, from a START at `at` to the
    /// STOP or the abort. Returns the cycle the bus is free from.
    async fn transfer(&mut self, mut command: u16, at: u64) -> Result<u64, Reset> {
        self.start(at).await?;
        loop {
            // The address, with R/W.
            let read = command & CMD != 0;
            let address = self.counts.address << 1 | u8::from(read);
            match self.send(address).await? {
                None => {
                    self.lost();
                    return Ok(self.now());
                }
                Some(false) => {
                    self.cx.access(|i2c, bus| i2c.block.abort(ABRT_7B_ADDR_NOACK, bus));
                    return self.stop().await;
                }
                Some(true) => {}
            }
            self.cx.access(|i2c, _| i2c.block.first = true);
            // The data, while the direction holds.
            let next = loop {
                if command & CMD != 0 {
                    let byte = self.receive().await?;
                    self.cx.access(|i2c, bus| {
                        i2c.block.received(byte, bus);
                        i2c.block.finished(bus);
                    });
                    // "Master issues NOT ACK as required before RESTART
                    // when operating as receiver" (figure 81), and before
                    // a STOP.
                    if command & STOP != 0 {
                        self.clock(true, false).await?;
                        return self.stop().await;
                    }
                    let next = self.next().await?;
                    let more = next & (CMD | RESTART) == CMD;
                    self.clock(!more, false).await?;
                    if !more {
                        break next;
                    }
                    command = next;
                } else {
                    let acked = self.send(command as u8).await?;
                    self.cx.access(|i2c, bus| i2c.block.finished(bus));
                    match acked {
                        None => {
                            self.lost();
                            return Ok(self.now());
                        }
                        Some(false) => {
                            let source = ABRT_TXDATA_NOACK;
                            self.cx.access(|i2c, bus| i2c.block.abort(source, bus));
                            return self.stop().await;
                        }
                        Some(true) => {}
                    }
                    if command & STOP != 0 {
                        return self.stop().await;
                    }
                    let next = self.next().await?;
                    if next & (CMD | RESTART) != 0 {
                        break next;
                    }
                    command = next;
                }
            };
            // "If the direction of this transfer differs from the previous
            // transfer, the combined format is used" (section 4.3.5.2), and
            // with IC_RESTART_EN clear "a STOP followed by a START is
            // issued instead" (table 477).
            command = next;
            if self.counts.restart_en {
                self.restart().await?;
            } else {
                let free = self.stop().await?;
                self.cx.access(|i2c, bus| {
                    (i2c.block.active, i2c.block.done) = (true, false);
                    i2c.block.update(bus);
                });
                self.start(free.max(self.now())).await?;
            }
        }
    }
}

/// Run the master: a transfer for each START, for as long as the chip
/// runs.
pub(crate) async fn run(cx: Cx<Bus<I2c>>) {
    let outputs = cx.regs(|i2c| i2c.block.outputs);
    // The cycle the bus is free from, a tBUF after the last STOP.
    let mut free = 0;
    loop {
        let Some(command) = cx.access(|i2c, bus| i2c.block.pop(bus)) else {
            cx.written().await;
            continue;
        };
        let (counts, resets, checked) = cx.access(|i2c, bus| {
            let i2c = &mut i2c.block;
            let checked = check_bus(i2c, bus);
            (i2c.counts(), i2c.resets, checked)
        });
        if let Err(what) = checked {
            cx.fault(PeripheralFault::Unmodelled { what });
            return;
        }
        let mut master = Master { cx: &cx, outputs, counts, resets, fall: 0 };
        let at = free.max(cx.now());
        match master.transfer(command, at).await {
            Ok(cycle) => free = cycle,
            Err(Reset) => free = cx.now(),
        }
    }
}

/// Whether the model can start a transfer on the bus now: with a target
/// address that is not reserved, pins for SCL and SDA, and the bus free.
fn check_bus(i2c: &mut I2c, bus: &mut BusCx) -> Result<(), &'static str> {
    // "The correct operation of the device is not guaranteed if you
    // program the IC_SAR or IC_TAR to a reserved value", "0x00 to 0x07,
    // or 0x78 to 0x7f" (table 476).
    let address = i2c.tar & 0x7F;
    if !(0x08..0x78).contains(&address) {
        return Err("a reserved target address (IC_TAR)");
    }
    let (scl, sda) = (i2c.line(i2c.outputs.scl.0, bus)?, i2c.line(i2c.outputs.sda.0, bus)?);
    match (scl, sda) {
        (Some(true), Some(true)) => Ok(()),
        (None, _) | (_, None) => Err("an I2C transfer with no pin as its SCL or SDA"),
        _ => Err("another device holding SCL or SDA low at a START"),
    }
}

impl Block for I2c {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.sync(cx);
        if let Some(bits) = I2c::clears(offset) {
            // "Read this register to clear" the interrupt (tables 487 to
            // 497 and 512), and IC_TX_ABRT_SOURCE with TX_ABRT.
            let was = self.raw & bits != 0;
            self.raw &= !bits;
            if bits & TX_ABRT != 0 {
                (self.abort_source, self.flushed) = (0, false);
            }
            // "If the I2C module is still active on the bus, the ACTIVITY
            // interrupt bit continues to be set" (table 494).
            self.update(cx);
            return Ok(u32::from(was));
        }
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        match offset {
            IC_CON => Ok(self.con),
            IC_TAR => Ok(self.tar),
            IC_SAR => Ok(self.sar),
            IC_DATA_CMD => {
                self.check_served(1, cx)?;
                let Some((data, first)) = self.rx.pop_front() else {
                    // RX_UNDER is "Set if the processor attempts to read the
                    // receive buffer when it is empty" (table 484), and
                    // nothing says what the read returns.
                    self.raise(RX_UNDER, cx.cycle);
                    let empty = "a read of IC_DATA_CMD with the receive FIFO empty";
                    return Err(Refused::Unmodelled(empty));
                };
                self.update(cx);
                Ok(u32::from(data) | flag(first, FIRST_DATA_BYTE))
            }
            IC_SS_SCL_HCNT => Ok(self.ss_hcnt),
            IC_SS_SCL_LCNT => Ok(self.ss_lcnt),
            IC_FS_SCL_HCNT => Ok(self.fs_hcnt),
            IC_FS_SCL_LCNT => Ok(self.fs_lcnt),
            IC_INTR_STAT => Ok(self.raw & self.mask),
            IC_INTR_MASK => Ok(self.mask),
            IC_RAW_INTR_STAT => Ok(self.raw),
            IC_RX_TL => Ok(self.rx_tl),
            IC_TX_TL => Ok(self.tx_tl),
            IC_ENABLE => Ok(self.enable),
            IC_STATUS => Ok(flag(self.active, MST_ACTIVITY | ACTIVITY_STATUS)
                | flag(self.rx.len() == DEPTH, RFF)
                | flag(!self.rx.is_empty(), RFNE)
                | flag(self.tx.is_empty(), TFE)
                | flag(self.tx.len() < DEPTH, TFNF)),
            IC_TXFLR => Ok(self.tx.len() as u32),
            IC_RXFLR => Ok(self.rx.len() as u32),
            IC_SDA_HOLD => Ok(self.sda_hold),
            IC_TX_ABRT_SOURCE => Ok(self.abort_source),
            IC_SLV_DATA_NACK_ONLY => Ok(self.slv_data_nack_only),
            IC_DMA_CR => Ok(self.dma_cr),
            IC_DMA_TDLR => Ok(self.dma_tdlr),
            IC_DMA_RDLR => Ok(self.dma_rdlr),
            IC_SDA_SETUP => Ok(self.sda_setup),
            IC_ACK_GENERAL_CALL => Ok(self.ack_general_call),
            // IC_EN, bit 0, is set while enabled or the master is still
            // active (table 510).
            IC_ENABLE_STATUS => Ok(u32::from(self.enabled() || self.active)),
            IC_FS_SPKLEN => Ok(self.spklen),
            // "This register is not implemented and therefore reads as 0"
            // (table 513).
            IC_COMP_PARAM_1 => Ok(0),
            IC_COMP_VERSION => Ok(COMP_VERSION),
            IC_COMP_TYPE => Ok(COMP_TYPE),
            _ => Err(Refused::NoModel),
        }
    }

    #[expect(clippy::too_many_lines, reason = "one match over the I2C controller's registers")]
    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.sync(cx);
        // Those that "can be written only when the I2C interface is
        // disabled", where "Writes at other times have no effect" (tables
        // 474 to 481, 502, 508 and 511).
        let disabled = !self.enabled();
        match offset {
            IC_CON if disabled => {
                let mut con = value & CON_BITS;
                // "otherwise, hardware updates this register with the value
                // of IC_MAX_SPEED_MODE", which is fast mode, as the RP2040
                // has no high speed mode (section 4.3.2).
                if !matches!(con & SPEED, SPEED_STANDARD | SPEED_FAST) {
                    con = con & !SPEED | SPEED_FAST;
                }
                self.con = con;
            }
            IC_TAR if disabled => self.tar = value & TAR_BITS,
            IC_SAR if disabled => self.sar = value & 0x3FF,
            // "The minimum valid value is 6", and 8 for the low counts, and
            // "hardware prevents values less than this being written"
            // (tables 478 to 481).
            IC_SS_SCL_HCNT if disabled => self.ss_hcnt = (value & 0xFFFF).max(6),
            IC_SS_SCL_LCNT if disabled => self.ss_lcnt = (value & 0xFFFF).max(8),
            IC_FS_SCL_HCNT if disabled => self.fs_hcnt = (value & 0xFFFF).max(6),
            IC_FS_SCL_LCNT if disabled => self.fs_lcnt = (value & 0xFFFF).max(8),
            IC_SDA_HOLD if disabled => self.sda_hold = value & SDA_HOLD_BITS,
            IC_SDA_SETUP if disabled => self.sda_setup = value & 0xFF,
            // "The minimum valid value is 1" (table 511).
            IC_FS_SPKLEN if disabled => self.spklen = (value & 0xFF).max(1),
            IC_CON | IC_TAR | IC_SAR | IC_SS_SCL_HCNT | IC_SS_SCL_LCNT | IC_FS_SCL_HCNT
            | IC_FS_SCL_LCNT | IC_SDA_HOLD | IC_SDA_SETUP | IC_FS_SPKLEN => {}
            IC_SLV_DATA_NACK_ONLY => self.slv_data_nack_only = value & 1,
            IC_DATA_CMD => {
                self.check_served(0, cx)?;
                // "If the IC_DATA_CMD register is written before the
                // DW_apb_i2c is enabled, the data and commands are lost as
                // the buffers are kept cleared" (section 4.3.10.2.1), as
                // they are after an abort until IC_CLR_TX_ABRT is read
                // (table 484).
                if disabled || self.flushed {
                    return Ok(());
                }
                if self.tx.len() == DEPTH {
                    // TX_OVER: "the processor attempts to issue another I2C
                    // command" with the buffer full (table 484).
                    self.raise(TX_OVER, cx.cycle);
                    return Ok(());
                }
                self.tx.push_back((value & 0x7FF) as u16);
                self.update(cx);
            }
            IC_INTR_MASK => self.mask = value & INTERRUPTS,
            // "it may not be set to value larger than the depth of the
            // buffer", and is then the depth (tables 485 and 486).
            IC_RX_TL => self.rx_tl = (value & 0xFF).min(DEPTH as u32),
            IC_TX_TL => self.tx_tl = (value & 0xFF).min(DEPTH as u32),
            IC_ENABLE => {
                let value = value & 7;
                if value & TX_CMD_BLOCK != 0 {
                    return Err(Refused::Unmodelled("blocking the commands (TX_CMD_BLOCK)"));
                }
                if value & ABORT != 0 {
                    return Err(Refused::Unmodelled("aborting a transfer (ABORT)"));
                }
                if value & ENABLE != 0 {
                    self.check()?;
                } else if self.enabled() && self.active && !self.holding {
                    return Err(Refused::Unmodelled("disabling the I2C during a byte"));
                }
                let was = self.enabled();
                self.enable = value;
                if was && !self.enabled() {
                    // "The TX FIFO and RX FIFO get flushed" (table 498).
                    self.tx.clear();
                    self.rx.clear();
                    if !self.active {
                        self.disabled(cx);
                    }
                }
                self.update(cx);
            }
            // IC_DMA_CR "can be programmed regardless of the state of
            // IC_ENABLE" (section 4.3.17).
            IC_DMA_CR => {
                self.dma_cr = value & (TDMAE | RDMAE);
                self.update(cx);
            }
            IC_DMA_TDLR => {
                self.dma_tdlr = value & 0xF;
                self.update(cx);
            }
            IC_DMA_RDLR => {
                self.dma_rdlr = value & 0xF;
                self.update(cx);
            }
            IC_ACK_GENERAL_CALL => self.ack_general_call = value & 1,
            _ if I2c::clears(offset).is_some() => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            // Read-only in tables 482, 484, 499 to 501, 503, 510 and 513 to
            // 515, which do not say what a write does.
            IC_INTR_STAT | IC_RAW_INTR_STAT | IC_STATUS | IC_TXFLR | IC_RXFLR
            | IC_TX_ABRT_SOURCE | IC_ENABLE_STATUS | IC_COMP_PARAM_1 | IC_COMP_VERSION
            | IC_COMP_TYPE => return Err(Refused::Unmodelled("a write to a read-only register")),
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self) {
        *self = I2c { resets: self.resets, ..I2c::new(self.index, self.interrupt, self.outputs) };
    }

    /// The lines are released, as after reset.
    fn chip_reset(&mut self, _: microsim_core::peripheral::Reset, cx: &mut BusCx) {
        self.reset();
        self.outputs.quiet(cx);
    }

    /// An interrupt raised at one clock edge is requested from the next:
    /// "Single interrupt output" (section 4.3.2), of the bits IC_INTR_STAT
    /// has.
    fn interrupts(&self, cycle: u64) -> u64 {
        let fresh = if self.raised_at == cycle { self.fresh } else { 0 };
        if self.raw & self.mask & !fresh != 0 { 1 << self.interrupt } else { 0 }
    }
}

#[cfg(test)]
mod tests;
