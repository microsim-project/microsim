use microsim_arm::mcu::{Mcu, Standalone};
use microsim_arm::scs::exception::IRQ0;
use microsim_core::peripheral::Size;
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::{ComponentFault, ComponentId, Fault, PeripheralFault};
use microsim_parts::io::pcf8574::{self, Timing, Variant};

use crate::tests::{config, in_u1, release, rom_with};

const I2C0: u32 = 0x4004_4000;
const I2C1: u32 = 0x4004_8000;
const IO_BANK0: u32 = 0x4001_4000;
const PADS_BANK0: u32 = 0x4001_C000;
const RESETS: u32 = 0x4000_C000;

const CON: u32 = 0x00;
const TAR: u32 = 0x04;
const DATA_CMD: u32 = 0x10;
const SS_SCL_HCNT: u32 = 0x14;
const SS_SCL_LCNT: u32 = 0x18;
const FS_SCL_HCNT: u32 = 0x1C;
const FS_SCL_LCNT: u32 = 0x20;
const INTR_STAT: u32 = 0x2C;
const INTR_MASK: u32 = 0x30;
const RAW_INTR_STAT: u32 = 0x34;
const RX_TL: u32 = 0x38;
const TX_TL: u32 = 0x3C;
const CLR_INTR: u32 = 0x40;
const CLR_TX_OVER: u32 = 0x4C;
const CLR_TX_ABRT: u32 = 0x54;
const CLR_ACTIVITY: u32 = 0x5C;
const CLR_STOP_DET: u32 = 0x60;
const ENABLE: u32 = 0x6C;
const STATUS: u32 = 0x70;
const TXFLR: u32 = 0x74;
const RXFLR: u32 = 0x78;
const SDA_HOLD: u32 = 0x7C;
const TX_ABRT_SOURCE: u32 = 0x80;
const DMA_CR: u32 = 0x88;
const ENABLE_STATUS: u32 = 0x9C;
const FS_SPKLEN: u32 = 0xA0;
const COMP_PARAM_1: u32 = 0xF4;
const COMP_VERSION: u32 = 0xF8;
const COMP_TYPE: u32 = 0xFC;

// IC_CON (table 474).
const RX_FIFO_FULL_HLD_CTRL: u32 = 1 << 9;
const TX_EMPTY_CTRL: u32 = 1 << 8;
const SLAVE_DISABLE: u32 = 1 << 6;
const RESTART_EN: u32 = 1 << 5;
const TEN_BIT_MASTER: u32 = 1 << 4;
const STANDARD: u32 = 1 << 1;
const FAST: u32 = 2 << 1;
const MASTER_MODE: u32 = 1 << 0;
/// The master in standard mode, as the tests run it.
const MASTER: u32 = SLAVE_DISABLE | RESTART_EN | STANDARD | MASTER_MODE;

// IC_DATA_CMD (table 477).
const FIRST_DATA_BYTE: u32 = 1 << 11;
const RESTART: u32 = 1 << 10;
const STOP: u32 = 1 << 9;
const READ: u32 = 1 << 8;

// IC_STATUS (table 499).
const MST_ACTIVITY: u32 = 1 << 5;
const RFNE: u32 = 1 << 3;
const TFE: u32 = 1 << 2;
const TFNF: u32 = 1 << 1;
const ACTIVITY_STATUS: u32 = 1 << 0;

// The interrupts (table 484).
const START_DET: u32 = 1 << 10;
const STOP_DET: u32 = 1 << 9;
const ACTIVITY: u32 = 1 << 8;
const TX_ABRT: u32 = 1 << 6;
const TX_EMPTY: u32 = 1 << 4;
const TX_OVER: u32 = 1 << 3;
const RX_FULL: u32 = 1 << 2;
const RX_OVER: u32 = 1 << 1;

// IC_TX_ABRT_SOURCE (table 503).
const ARB_LOST: u32 = 1 << 12;
const ABRT_TXDATA_NOACK: u32 = 1 << 3;
const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;

/// I2C0_IRQ (table 81).
const IRQ: u32 = 23;
/// The function of an I2C (table 280).
const F3: u32 = 3;
/// A pad's control with its input and pull-up enabled, as section 4.3.1.3
/// asks for: IE, DRIVE 4 mA, PUE and SCHMITT (table 346).
const PULLED_UP: u32 = 0x5A;

/// The cycles SCL is low and high, LCNT + 1 and HCNT + IC_FS_SPKLEN + 7,
/// with the standard mode counts after reset, 0x2F and 0x28, and
/// IC_FS_SPKLEN 7 (section 4.3.14.1).
const LOW: u64 = 0x2F + 1;
const HIGH: u64 = 0x28 + 7 + 7;
/// The PCF8574's address with A2 to A0 low (PCF8574_PCF8574A rev 5
/// section 7.1.1).
const PCF: u32 = 0x20;
/// More cycles than any transfer of the tests takes.
const LONG: u64 = 20_000;

/// A chip whose ROM loops, so that time passes, with `pins` on the board's
/// nets, at 6.5 MHz. I2C0 and the user bank's pads are out of reset, and
/// GPIO0 and GPIO1 are I2C0's SDA and SCL, pulled up, and have been for
/// longer than a bus free time.
fn chip_with(sim: Sim, pins: &[(&str, NetId)], rails: Rails) -> Standalone {
    let mut sim = sim;
    // nop, and a branch back to it.
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let chip = Mcu::builder("U1", config(&rom));
    let chip = pins.iter().fold(chip, |chip, &(pin, net)| chip.pad(pin, net));
    let id = chip.rails(rails).build(&mut sim).unwrap();
    let mut chip = Standalone { sim, id, rails };
    for name in ["I2C0", "I2C1", "IO_BANK0", "PADS_BANK0"] {
        release(&mut chip, name);
    }
    for pin in [1, 0] {
        write(&mut chip, PADS_BANK0 + 4 + 4 * pin, PULLED_UP);
        write(&mut chip, IO_BANK0 + 4 + 8 * pin, F3);
    }
    // The lines rose with the pull-ups, a STOP to a device on the bus, so
    // wait out the bus free time after it.
    let at = chip.cycles();
    run_to(&mut chip, at + LOW);
    chip
}

/// [`chip_with`] with nothing on the board.
fn chip() -> Standalone {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    chip_with(sim, &[], rails)
}

/// [`chip_with`] with a PCF8574 on the bus, at 0x20, the nets of its P0 to
/// P7, and the test bench, which ties its address pins and pulls INT up.
fn chip_with_pcf8574() -> (Standalone, [NetId; 8], ComponentId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let (scl, sda) = (sim.net_add("SCL"), sim.net_add("SDA"));
    let mut net = |name: String| sim.net_add(name);
    let pins = pcf8574::Pins {
        a0: net("A0".into()),
        a1: net("A1".into()),
        a2: net("A2".into()),
        scl,
        sda,
        int: net("INT".into()),
        p: std::array::from_fn(|bit| net(format!("P{bit}"))),
    };
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    for net in [pins.a0, pins.a1, pins.a2] {
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::Low);
    }
    let int = sim.build(bench).driver_add(pins.int, Electrical::PLACEHOLDER);
    sim.drive(int, Drive::PullUp);
    let u2 = sim.component_add("U2", Some("PCF8574"));
    sim.rails_set(u2, rails);
    pcf8574::add(&mut sim.build(u2), Variant::Pcf8574, pins, Timing::MAX);
    (chip_with(sim, &[("GPIO0", sda), ("GPIO1", scl)], rails), pins.p, bench)
}

/// Set I2C0 up as a master with `con` and the target `tar`, and enable
/// it.
fn enable(chip: &mut Standalone, con: u32, tar: u32) {
    write(chip, I2C0 + ENABLE, 0);
    write(chip, I2C0 + CON, con);
    write(chip, I2C0 + TAR, tar);
    write(chip, I2C0 + ENABLE, 1);
}

/// Write the commands `commands` to IC_DATA_CMD. Returns the cycle of the
/// first.
fn send(chip: &mut Standalone, commands: &[u32]) -> u64 {
    let cycle = chip.cycles();
    for &command in commands {
        write(chip, I2C0 + DATA_CMD, command);
    }
    cycle
}

fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

/// Run the chip until the edge `cycle`.
fn run_to(chip: &mut Standalone, cycle: u64) {
    let time = chip.time_of_cycle(cycle);
    chip.advance_to(time).unwrap();
}

/// Run the chip until the raw interrupt status has STOP_DET or TX_ABRT,
/// and then for `LOW` more cycles.
fn finish(chip: &mut Standalone) {
    let from = chip.cycles();
    while read(chip, I2C0 + RAW_INTR_STAT) & STOP_DET == 0 {
        let at = chip.cycles();
        assert!(at < from + LONG, "no STOP_DET");
        run_to(chip, at + 10);
    }
    let at = chip.cycles();
    run_to(chip, at + LOW);
}

/// GPIO `pin` at each edge of `cycles` from `from` on: H, L or ?.
fn wave(chip: &Standalone, pin: u32, from: u64, cycles: u64) -> Vec<char> {
    let net = chip.pad(&format!("GPIO{pin}")).unwrap();
    let clock = chip.chip.clock();
    let level = |cycle| chip.nets().level_at(net, clock.time_of_edge(cycle));
    (from..from + cycles)
        .map(|cycle| match level(cycle) {
            Level::High => 'H',
            Level::Low => 'L',
            _ => '?',
        })
        .collect()
}

/// The bus from the edge `from` on to now, as a target sees it: S for a START,
/// Sr for a repeated START, P for a STOP, and each byte as two hex digits with
/// A for an acknowledge or N for none. Bits are taken at the rising edges
/// of SCL.
fn decode(chip: &Standalone, from: u64) -> Vec<String> {
    // From the edge before, as a START can come at the edge of the write.
    let from = from - 1;
    let cycles = chip.cycles() - from;
    let (sda, scl) = (wave(chip, 0, from, cycles), wave(chip, 1, from, cycles));
    let (mut events, mut bits, mut busy) = (Vec::new(), Vec::new(), false);
    for i in 1..sda.len() {
        if scl[i - 1] == 'H' && scl[i] == 'H' && sda[i - 1] != sda[i] {
            if sda[i] == 'L' {
                events.push(if busy { "Sr" } else { "S" }.to_string());
                busy = true;
            } else {
                events.push("P".to_string());
                busy = false;
            }
            bits.clear();
        } else if scl[i - 1] == 'L' && scl[i] == 'H' {
            bits.push(sda[i]);
            if bits.len() == 9 {
                let byte = bits[..8].iter().fold(0, |byte, &bit| byte << 1 | u8::from(bit == 'H'));
                let ack = if bits[8] == 'L' { 'A' } else { 'N' };
                events.push(format!("{byte:02X}{ack}"));
                bits.clear();
            }
        }
    }
    events
}

/// The cycles from the edge `from` on at which GPIO `pin` changes, and its
/// level then.
fn edges(chip: &Standalone, pin: u32, from: u64) -> Vec<(u64, char)> {
    let from = from - 1;
    let levels = wave(chip, pin, from, chip.cycles() - from);
    (1..levels.len())
        .filter(|&i| levels[i] != levels[i - 1])
        .map(|i| (from + i as u64, levels[i]))
        .collect()
}

/// The port of the PCF8574, P7 to P0.
fn port(chip: &Standalone, p: [NetId; 8]) -> u32 {
    p.iter()
        .enumerate()
        .fold(0, |byte, (bit, &net)| byte | u32::from(chip.nets().level(net) == Level::High) << bit)
}

fn unmodelled(what: &'static str) -> Fault {
    let fault = PeripheralFault::Unmodelled { what };
    in_u1(ComponentFault::Peripheral { peripheral: "I2C0".into(), fault })
}

/// A target on the bench, a test's own: it pulls SDA low through `driver`
/// in the acknowledge of each byte that `acks` says, counting the bytes
/// from each START. With `low_after_start`, it pulls SDA low from the
/// first fall of SCL after a START on, as a master that won arbitration
/// would.
struct Bench {
    driver: DriverId,
    acks: Vec<bool>,
    low_after_start: bool,
}

/// [`chip_with`] with a [`Bench`] target that pulls SDA through a driver,
/// which this returns.
fn chip_with_bench() -> (Standalone, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let sda = sim.net_add("SDA");
    let driver =
        sim.component_build("bench", None).on(rails).driver_add(sda, Electrical::PLACEHOLDER);
    (chip_with(sim, &[("GPIO0", sda)], rails), driver)
}

impl Bench {
    /// Run the chip one edge at a time for `cycles`, as the target.
    fn run(&self, chip: &mut Standalone, cycles: u64) {
        let (sda_net, scl_net) = (chip.pad("GPIO0").unwrap(), chip.pad("GPIO1").unwrap());
        let level = |chip: &Standalone, net| chip.nets().level(net);
        let (mut scl, mut sda) = (level(chip, scl_net), level(chip, sda_net));
        // A START at the edge of the write is on the bus already.
        let mut falls = (scl == Level::High && sda == Level::Low).then_some(0);
        let to = chip.cycles() + cycles;
        while chip.cycles() < to {
            let at = chip.cycles();
            run_to(chip, at + 1);
            let (now_scl, now_sda) = (level(chip, scl_net), level(chip, sda_net));
            let (was_high, high) = (scl == Level::High, now_scl == Level::High);
            if was_high && high && sda == Level::High && now_sda == Level::Low {
                falls = Some(0);
            }
            if was_high
                && now_scl == Level::Low
                && let Some(count) = falls.as_mut()
            {
                // The first fall is the START's, and then each clock's.
                *count += 1;
                let (byte, bit) = ((*count - 1) / 9, (*count - 1) % 9);
                let ack = bit == 8 && self.acks.get(byte).copied().unwrap_or(false);
                let low = ack || self.low_after_start;
                chip.sim.drive(self.driver, if low { Drive::Low } else { Drive::HighZ });
            }
            (scl, sda) = (now_scl, chip.nets().level(sda_net));
        }
    }
}

/// The registers after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 474 to 515: IC_CON resets to
/// 0x65, IC_TAR to 0x55, IC_INTR_MASK to 0x8FF, IC_STATUS to TFNF and
/// TFE, and IC_COMP_PARAM_1 is "not implemented and therefore reads as 0".
#[test]
fn after_reset_the_registers_have_their_reset_values() {
    let mut chip = chip();
    for i2c in [I2C0, I2C1] {
        let registers =
            [CON, TAR, INTR_MASK, STATUS, ENABLE, COMP_PARAM_1, COMP_VERSION, COMP_TYPE]
                .map(|register| read(&mut chip, i2c + register));
        let reset = [0x65, 0x55, 0x8FF, TFNF | TFE, 0, 0, 0x3230_312A, 0x4457_0140];
        assert_eq!(registers, reset);
    }
}

/// The master writes a byte to a PCF8574, which sets its port to it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.6.3.1: the master sends
/// the address with R/W 0, and the byte, each acknowledged, and table 477:
/// STOP "is issued after this byte". PCF8574_PCF8574A rev 5 section 8.2:
/// the byte written sets P7 to P0.
#[test]
fn a_write_sets_the_port_of_a_pcf8574() {
    let (mut chip, p, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[0xA5 | STOP]);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "40A", "A5A", "P"]);
    assert_eq!(port(&chip, p), 0xA5);
    assert_eq!(
        read(&mut chip, I2C0 + RAW_INTR_STAT) & (START_DET | STOP_DET | TX_ABRT),
        START_DET | STOP_DET
    );
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// The master reads a byte from a PCF8574, the levels on its port, into
/// the receive FIFO, with FIRST_DATA_BYTE, and does not acknowledge the
/// last byte.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.6.3.2: the master
/// "does not acknowledge the last byte", and table 477: FIRST_DATA_BYTE
/// marks the first byte received after the address.
#[test]
fn a_read_takes_the_port_of_a_pcf8574() {
    let (mut chip, p, bench) = chip_with_pcf8574();
    for bit in [1, 6] {
        let driver = chip.sim.build(bench).driver_add(p[bit], Electrical::PLACEHOLDER);
        chip.sim.drive(driver, Drive::Low);
    }
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[READ | STOP]);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "41A", "BDN", "P"]);
    assert_eq!(read(&mut chip, I2C0 + RXFLR), 1);
    assert_eq!(read(&mut chip, I2C0 + DATA_CMD), FIRST_DATA_BYTE | 0xBD);
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// Reads that follow each other are acknowledged but for the last, and
/// only the first byte has FIRST_DATA_BYTE.
///
/// RP2040-datasheet build 4c5ccacb2c2f figure 81: the master acknowledges
/// a byte when the next command is a read, and "Master issues NOT ACK as
/// required before RESTART" or STOP.
#[test]
fn reads_are_acknowledged_until_the_last() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[READ, READ, READ | STOP]);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "41A", "FFA", "FFA", "FFN", "P"]);
    let bytes = [0; 3].map(|_| read(&mut chip, I2C0 + DATA_CMD));
    assert_eq!(bytes, [FIRST_DATA_BYTE | 0xFF, 0xFF, 0xFF]);
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// A NACK to the address aborts the transfer with ABRT_7B_ADDR_NOACK: the
/// master sends a STOP, and flushes the transmit FIFO, counting the
/// commands it flushed.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 503: ABRT_7B_ADDR_NOACK is
/// bit 0, and TX_FLUSH_CNT, bits 31 to 23, "the number of Tx FIFO Data
/// Commands which are flushed due to TX_ABRT interrupt". Table 484:
/// TX_ABRT is bit 6.
#[test]
fn a_nack_to_the_address_aborts_the_transfer() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, 0x21);
    let from = send(&mut chip, &[0x01, 0x02, 0x03 | STOP]);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "42N", "P"]);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & TX_ABRT, TX_ABRT);
    assert_eq!(read(&mut chip, I2C0 + TX_ABRT_SOURCE), 2 << 23 | ABRT_7B_ADDR_NOACK);
    assert_eq!(read(&mut chip, I2C0 + TXFLR), 0);
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// After an abort the FIFOs stay flushed until IC_CLR_TX_ABRT is read,
/// which clears TX_ABRT and IC_TX_ABRT_SOURCE.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 484: the FIFOs are held
/// flushed "until the register IC_CLR_TX_ABRT is read", and table 492:
/// reading it clears TX_ABRT and IC_TX_ABRT_SOURCE.
#[test]
fn the_fifos_stay_flushed_until_the_abort_is_cleared() {
    let (mut chip, p, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, 0x21);
    send(&mut chip, &[0x01 | STOP]);
    finish(&mut chip);
    write(&mut chip, I2C0 + DATA_CMD, 0x02 | STOP);
    assert_eq!(read(&mut chip, I2C0 + TXFLR), 0, "lost while flushed");
    assert_eq!(read(&mut chip, I2C0 + CLR_TX_ABRT), 1);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & TX_ABRT, 0);
    assert_eq!(read(&mut chip, I2C0 + TX_ABRT_SOURCE), 0);
    // The master is ready for another transfer.
    write(&mut chip, I2C0 + ENABLE, 0);
    write(&mut chip, I2C0 + TAR, PCF);
    write(&mut chip, I2C0 + ENABLE, 1);
    read(&mut chip, I2C0 + CLR_STOP_DET);
    send(&mut chip, &[0x5A | STOP]);
    finish(&mut chip);
    assert_eq!(port(&chip, p), 0x5A);
}

/// A NACK to a byte written aborts the transfer with ABRT_TXDATA_NOACK,
/// and the master sends a STOP.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 503: ABRT_TXDATA_NOACK, bit
/// 3, is set when the master "did not receive an acknowledge from the
/// remote slave(s)" for data.
#[test]
fn a_nack_to_data_aborts_the_transfer() {
    let (mut chip, driver) = chip_with_bench();
    enable(&mut chip, MASTER, 0x30);
    let from = send(&mut chip, &[0x11, 0x22 | STOP]);
    let bench = Bench { driver, acks: vec![true], low_after_start: false };
    bench.run(&mut chip, 30 * (LOW + HIGH));
    assert_eq!(decode(&chip, from), ["S", "60A", "11N", "P"]);
    assert_eq!(read(&mut chip, I2C0 + TX_ABRT_SOURCE), 1 << 23 | ABRT_TXDATA_NOACK);
}

/// SCL is low for LCNT + 1 cycles and high for HCNT + IC_FS_SPKLEN + 7, of
/// the counts of the speed IC_CON selects.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.14.1: "SCL_High_time =
/// [(HCNT + IC_*_SPKLEN + 7) * ic_clk]" and "SCL_Low_time = [(LCNT + 1) *
/// ic_clk]".
#[test]
fn scl_is_low_for_lcnt_plus_1_and_high_for_hcnt_plus_spklen_plus_7() {
    let fast = MASTER & !STANDARD | FAST;
    let cases = [
        (MASTER, SS_SCL_HCNT, SS_SCL_LCNT, 50, 60, 3),
        (fast, FS_SCL_HCNT, FS_SCL_LCNT, 20, 30, 2),
    ];
    for (con, h, l, hcnt, lcnt, spklen) in cases {
        // No device answers, so the address is the only byte.
        let mut chip = chip();
        write(&mut chip, I2C0 + h, hcnt);
        write(&mut chip, I2C0 + l, lcnt);
        write(&mut chip, I2C0 + FS_SPKLEN, spklen);
        enable(&mut chip, con, PCF);
        let from = send(&mut chip, &[0xFF | STOP]);
        finish(&mut chip);
        let scl = edges(&chip, 1, from);
        let periods: Vec<u64> = scl.windows(2).map(|pair| pair[1].0 - pair[0].0).collect();
        let (low, high) = (u64::from(lcnt) + 1, u64::from(hcnt + spklen) + 7);
        // From the fall after the START, the 9 clocks of the address and
        // its acknowledge, and the low period before the STOP.
        assert_eq!(
            periods,
            [[low, high]; 9].concat().into_iter().chain([low]).collect::<Vec<_>>(),
            "{con:#x}"
        );
    }
}

/// SDA changes IC_SDA_TX_HOLD cycles after SCL falls.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 502: IC_SDA_TX_HOLD "Sets the
/// required SDA hold time in units of ic_clk period, when DW_apb_i2c acts
/// as a transmitter".
#[test]
fn sda_changes_the_hold_time_after_scl_falls() {
    let mut chip = chip();
    write(&mut chip, I2C0 + SDA_HOLD, 9);
    // The address byte 0x54, 0101 0100, changes SDA at its second to
    // seventh bits, and the acknowledge releases it.
    enable(&mut chip, MASTER, 0x2A);
    let from = send(&mut chip, &[STOP]);
    finish(&mut chip);
    let (scl, sda) = (edges(&chip, 1, from), edges(&chip, 0, from));
    let falls: Vec<u64> = scl.iter().filter(|edge| edge.1 == 'L').map(|edge| edge.0).collect();
    assert_eq!(sda.len(), 1 + 7 + 2, "START, the bits, and the STOP");
    for &(at, _) in &sda[1..8] {
        let fall = falls.iter().rev().find(|&&fall| fall <= at).unwrap();
        assert_eq!(at - fall, 9, "SDA at {at}");
    }
}

/// A START pulls SDA low with SCL high, and SCL falls HCNT cycles later. A
/// STOP releases SDA HCNT cycles after SCL rose. START_DET and STOP_DET
/// are raised.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 470: tHD;STA and tSU;STO are
/// HCNT cycles. Table 484: START_DET and STOP_DET "Indicates whether a
/// START or RESTART condition has occurred" and "whether a STOP condition
/// has occurred".
#[test]
fn a_start_and_a_stop_hold_for_hcnt() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[STOP]);
    finish(&mut chip);
    let (scl, sda) = (edges(&chip, 1, from), edges(&chip, 0, from));
    assert_eq!(scl[0].0 - sda[0].0, 0x28, "tHD;STA");
    let (rise, release) = (scl.last().unwrap(), sda.last().unwrap());
    assert_eq!((rise.1, release.1), ('H', 'H'));
    assert_eq!(release.0 - rise.0, 0x28, "tSU;STO");
    let raw = read(&mut chip, I2C0 + RAW_INTR_STAT);
    assert_eq!(raw & (START_DET | STOP_DET), START_DET | STOP_DET);
}

/// With the transmit FIFO empty and no STOP, the master holds SCL low after
/// the byte, and carries on with the next command.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.7.1: "If the Tx FIFO is
/// empty and the STOP bit is not set", the master "holds the SCL line low"
/// until a new command.
#[test]
fn the_master_holds_scl_low_for_the_next_command() {
    let (mut chip, p, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[0xA5]);
    run_to(&mut chip, from + 40 * (LOW + HIGH));
    assert_eq!(decode(&chip, from), ["S", "40A", "A5A"]);
    assert_eq!(
        wave(&chip, 1, chip.cycles() - 4 * (LOW + HIGH), 4 * (LOW + HIGH)),
        vec!['L'; 4 * (LOW + HIGH) as usize]
    );
    assert_eq!(port(&chip, p), 0xA5);
    let status = read(&mut chip, I2C0 + STATUS);
    assert_eq!(status, MST_ACTIVITY | TFE | TFNF | ACTIVITY_STATUS);
    send(&mut chip, &[0x3C | STOP]);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "40A", "A5A", "3CA", "P"]);
    assert_eq!(port(&chip, p), 0x3C);
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// A command with RESTART, or one of the other direction, gives a repeated
/// START and the address again.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 477: RESTART "a RESTART is
/// issued before the data is sent/received", and section 4.3.5.2: "If the
/// direction of this transfer differs from the previous transfer, the
/// combined format is used".
#[test]
fn a_restart_turns_a_write_into_a_read() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[0x0F, READ | STOP]);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "40A", "0FA", "Sr", "41A", "0FN", "P"]);
    let from = send(&mut chip, &[0xF0, RESTART | 0xFF | STOP]);
    read(&mut chip, I2C0 + CLR_STOP_DET);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "40A", "F0A", "Sr", "40A", "FFA", "P"]);
    assert_eq!(read(&mut chip, I2C0 + DATA_CMD), FIRST_DATA_BYTE | 0x0F);
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// With IC_RESTART_EN clear, a change of direction is a STOP and a START.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 477: with IC_RESTART_EN 0 "a
/// STOP followed by a START is issued instead".
#[test]
fn without_restart_en_a_change_of_direction_is_a_stop_and_a_start() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER & !RESTART_EN, PCF);
    let from = send(&mut chip, &[0x0F, READ | STOP]);
    finish(&mut chip);
    // finish returns at the first STOP_DET.
    read(&mut chip, I2C0 + CLR_STOP_DET);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "40A", "0FA", "P", "S", "41A", "0FN", "P"]);
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// A device that holds SCL low stretches the low period: the high period
/// counts from when SCL is high.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.9: "if another master
/// is holding the SCL line to 0, then the master goes into a HIGH wait
/// state until the SCL clock line transitions to one", and "slaves may
/// hold the SCL line low to slow down the bus".
#[test]
fn a_device_holding_scl_low_stretches_the_clock() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let scl = sim.net_add("SCL");
    let holder =
        sim.component_build("bench", None).on(rails).driver_add(scl, Electrical::PLACEHOLDER);
    let mut chip = chip_with(sim, &[("GPIO1", scl)], rails);
    enable(&mut chip, MASTER, 0x30);
    let from = send(&mut chip, &[STOP]);
    // Into the low period of the first bit, and on for 500 cycles.
    run_to(&mut chip, from + 0x28 + 10);
    chip.sim.drive(holder, Drive::Low);
    run_to(&mut chip, from + 0x28 + 510);
    chip.sim.drive(holder, Drive::HighZ);
    let released = chip.cycles();
    run_to(&mut chip, released + 2 * HIGH);
    let scl = edges(&chip, 1, from);
    assert_eq!(scl[1], (released, 'H'));
    assert_eq!(scl[2], (released + HIGH, 'L'));
}

/// A master that reads SDA low where it sends a 1 loses arbitration: it
/// aborts with ARB_LOST and releases the bus, without a STOP.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.8: "a master loses
/// arbitration if it transmits a high level while another master
/// transmits a low level", and table 503: ARB_LOST, bit 12, "Master has
/// lost arbitration".
#[test]
fn a_master_that_reads_low_where_it_sends_a_1_loses_arbitration() {
    let (mut chip, driver) = chip_with_bench();
    enable(&mut chip, MASTER, 0x40);
    let from = send(&mut chip, &[STOP]);
    let bench = Bench { driver, acks: vec![], low_after_start: true };
    bench.run(&mut chip, 4 * (LOW + HIGH));
    let source = read(&mut chip, I2C0 + TX_ABRT_SOURCE);
    assert_eq!(source, ARB_LOST);
    let raw = read(&mut chip, I2C0 + RAW_INTR_STAT);
    assert_eq!(raw & (TX_ABRT | STOP_DET), TX_ABRT);
    assert_eq!(read(&mut chip, I2C0 + STATUS) & MST_ACTIVITY, 0);
    let at = chip.cycles();
    // The address byte, 0x80, is lost at its first bit, the end of whose
    // high period is a tHD;STA and a clock after the START.
    let lost = from + 0x28 + LOW + HIGH;
    assert_eq!(edges(&chip, 1, from), [(from + 0x28, 'L'), (from + 0x28 + LOW, 'H')]);
    assert_eq!(wave(&chip, 1, lost, at - lost), vec!['H'; (at - lost) as usize], "SCL released");
}

/// TX_EMPTY follows the transmit FIFO and its threshold, and with
/// TX_EMPTY_CTRL also waits for the last command popped to be sent.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 484: TX_EMPTY is set "when
/// the transmit buffer is at or below the threshold value", and with
/// TX_EMPTY_CTRL when also "the transmission of the address/data from the
/// internal shift register for the most recently popped command is
/// completed".
#[test]
fn tx_empty_waits_for_the_byte_with_tx_empty_ctrl() {
    let raw = |chip: &mut Standalone| read(chip, I2C0 + RAW_INTR_STAT) & TX_EMPTY;
    let (mut chip, _, _) = chip_with_pcf8574();
    write(&mut chip, I2C0 + TX_TL, 1);
    enable(&mut chip, MASTER, PCF);
    // The master takes the first command at once.
    let from = send(&mut chip, &[0x01, 0x02]);
    assert_eq!(raw(&mut chip), TX_EMPTY, "one, at the threshold");
    write(&mut chip, I2C0 + DATA_CMD, 0x03 | STOP);
    assert_eq!(raw(&mut chip), 0, "two, above the threshold");
    run_to(&mut chip, from + 20 * (LOW + HIGH));
    assert_eq!(raw(&mut chip), TX_EMPTY, "one, after the first byte");
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER | TX_EMPTY_CTRL, PCF);
    let from = send(&mut chip, &[0x01]);
    run_to(&mut chip, from + 4);
    assert_eq!(raw(&mut chip), 0, "being sent");
    run_to(&mut chip, from + 20 * (LOW + HIGH));
    assert_eq!(raw(&mut chip), TX_EMPTY, "sent");
}

/// RX_FULL is set while the receive FIFO holds more than IC_RX_TL bytes.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 484: RX_FULL is "Set when the
/// receive buffer reaches or goes above the RX_TL threshold", and table
/// 485: "A value of 0 sets the threshold for 1 entry".
#[test]
fn rx_full_follows_the_threshold() {
    let (mut chip, _, _) = chip_with_pcf8574();
    write(&mut chip, I2C0 + RX_TL, 1);
    enable(&mut chip, MASTER, PCF);
    send(&mut chip, &[READ, READ | STOP]);
    finish(&mut chip);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & RX_FULL, RX_FULL);
    read(&mut chip, I2C0 + DATA_CMD);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & RX_FULL, 0);
}

/// IC_INTR_STAT is the raw status masked, and an interrupt in it is
/// requested from I2C0_IRQ, from the edge after it is raised.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 482: IC_INTR_STAT has the
/// bits "masked by the IC_INTR_MASK", and section 4.3.2: "Single interrupt
/// output". Table 81: I2C0_IRQ is 23.
#[test]
fn an_unmasked_interrupt_is_requested() {
    let (mut chip, _, _) = chip_with_pcf8574();
    write(&mut chip, I2C0 + INTR_MASK, STOP_DET);
    enable(&mut chip, MASTER, PCF);
    assert!(!chip.cpu.scs.is_pending(IRQ0 + IRQ));
    send(&mut chip, &[STOP]);
    finish(&mut chip);
    assert_eq!(read(&mut chip, I2C0 + INTR_STAT), STOP_DET);
    assert!(chip.cpu.scs.is_pending(IRQ0 + IRQ));
}

/// Reading IC_CLR_INTR clears the interrupts software clears, and those of
/// the I2C being active stay while it is.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 487: IC_CLR_INTR clears "the
/// combined interrupt, all individual interrupts". Table 494: "If the I2C
/// module is still active on the bus, the ACTIVITY interrupt bit continues
/// to be set".
#[test]
fn reading_clr_intr_clears_the_interrupts() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[0x00]);
    run_to(&mut chip, from + 20 * (LOW + HIGH));
    read(&mut chip, I2C0 + CLR_INTR);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT), ACTIVITY | TX_EMPTY);
    assert_eq!(read(&mut chip, I2C0 + CLR_ACTIVITY), 1);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & ACTIVITY, ACTIVITY);
}

/// A byte received with the receive FIFO full is lost, and sets RX_OVER.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 484: RX_OVER is set "if the
/// receive buffer is completely filled to IC_RX_BUFFER_DEPTH and an
/// additional byte is received from an external I2C device", and "any data
/// bytes received after the FIFO is full are lost". Section 4.3.1: a
/// "16-element receive buffer".
#[test]
fn a_byte_received_into_a_full_fifo_sets_rx_over() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    send(&mut chip, &[READ; 16]);
    send(&mut chip, &[READ | STOP]);
    finish(&mut chip);
    assert_eq!(read(&mut chip, I2C0 + RXFLR), 16);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & RX_OVER, RX_OVER);
}

/// A command written to a full transmit FIFO is lost, and sets TX_OVER.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 484: TX_OVER is "Set during
/// transmit if the transmit buffer is filled to IC_TX_BUFFER_DEPTH and the
/// processor attempts to issue another I2C command". Section 4.3.1: a
/// "16-element transmit buffer".
#[test]
fn a_command_to_a_full_fifo_sets_tx_over() {
    let mut chip = chip();
    enable(&mut chip, MASTER, PCF);
    // The master takes the first command at once.
    for command in 0..17 {
        write(&mut chip, I2C0 + DATA_CMD, command);
    }
    assert_eq!(read(&mut chip, I2C0 + TXFLR), 16);
    assert_eq!(read(&mut chip, I2C0 + STATUS) & TFNF, 0);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & TX_OVER, 0);
    write(&mut chip, I2C0 + DATA_CMD, 17);
    assert_eq!(read(&mut chip, I2C0 + TXFLR), 16);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & TX_OVER, TX_OVER);
    assert_eq!(read(&mut chip, I2C0 + CLR_TX_OVER), 1);
    assert_eq!(read(&mut chip, I2C0 + RAW_INTR_STAT) & TX_OVER, 0);
}

/// Commands written while the I2C is disabled are lost.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.10.2.1: "If the
/// IC_DATA_CMD register is written before the DW_apb_i2c is enabled, the
/// data and commands are lost as the buffers are kept cleared".
#[test]
fn commands_written_while_disabled_are_lost() {
    let mut chip = chip();
    write(&mut chip, I2C0 + DATA_CMD, 0x12);
    assert_eq!(read(&mut chip, I2C0 + TXFLR), 0);
    assert_eq!(read(&mut chip, I2C0 + STATUS), TFNF | TFE);
}

/// Writes to the setup registers while the I2C is enabled have no effect.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 474 to 481: they "can be
/// written only when the I2C interface is disabled", and "Writes at other
/// times have no effect".
#[test]
fn writes_to_the_setup_while_enabled_have_no_effect() {
    let mut chip = chip();
    enable(&mut chip, MASTER, PCF);
    for (register, value) in [(CON, MASTER & !RESTART_EN), (TAR, 0x30), (SS_SCL_HCNT, 0x99)] {
        let before = read(&mut chip, I2C0 + register);
        write(&mut chip, I2C0 + register, value);
        assert_eq!(read(&mut chip, I2C0 + register), before, "{register:#x}");
    }
}

/// The counts and IC_FS_SPKLEN have a least value, and a speed other than
/// standard and fast mode becomes fast mode.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 478 to 481: the least valid
/// count is 6 for HCNT and 8 for LCNT, and "hardware prevents values less
/// than this being written". Table 511: that of IC_FS_SPKLEN is 1. Table
/// 474: other speeds give IC_MAX_SPEED_MODE, and section 4.3.2: there is
/// no high speed mode.
#[test]
fn the_counts_have_a_least_value() {
    let mut chip = chip();
    for (register, least) in
        [(SS_SCL_HCNT, 6), (SS_SCL_LCNT, 8), (FS_SCL_HCNT, 6), (FS_SCL_LCNT, 8), (FS_SPKLEN, 1)]
    {
        write(&mut chip, I2C0 + register, 0);
        assert_eq!(read(&mut chip, I2C0 + register), least, "{register:#x}");
    }
    for speed in [0, 3] {
        write(&mut chip, I2C0 + CON, MASTER & !STANDARD | speed << 1);
        assert_eq!(read(&mut chip, I2C0 + CON), MASTER & !STANDARD | FAST);
    }
}

/// While the master holds the bus waiting for a command, disabling the I2C
/// leaves it holding SCL low, active, until a command after it is enabled
/// again, which can have a new target.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.10.3: the master stays
/// active after IC_ENABLE is cleared while it holds the bus. Table 510:
/// IC_EN is 1 while the I2C is "in an enabled state".
#[test]
fn disabling_while_holding_keeps_the_bus_for_the_next_command() {
    let (mut chip, p, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[0x81]);
    run_to(&mut chip, from + 20 * (LOW + HIGH));
    write(&mut chip, I2C0 + ENABLE, 0);
    assert_eq!(read(&mut chip, I2C0 + ENABLE_STATUS), 1);
    write(&mut chip, I2C0 + TAR, PCF);
    write(&mut chip, I2C0 + ENABLE, 1);
    send(&mut chip, &[RESTART | READ | STOP]);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "40A", "81A", "Sr", "41A", "81N", "P"]);
    assert_eq!(port(&chip, p), 0x81);
    write(&mut chip, I2C0 + ENABLE, 0);
    assert_eq!(read(&mut chip, I2C0 + ENABLE_STATUS), 0);
}

/// RESETS putting the I2C into reset during a transfer releases SCL and
/// SDA, and resets its registers.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.14: a peripheral in reset
/// is as after reset.
#[test]
fn a_reset_releases_the_bus() {
    let mut chip = chip();
    enable(&mut chip, MASTER, PCF);
    let from = send(&mut chip, &[STOP]);
    run_to(&mut chip, from + 3 * (LOW + HIGH) + 4);
    let bit = 1 << 3;
    write(&mut chip, RESETS + 0x2000, bit);
    let at = chip.cycles();
    run_to(&mut chip, at + 4);
    assert_eq!([0, 1].map(|pin| wave(&chip, pin, at + 2, 1)[0]), ['H', 'H']);
    write(&mut chip, RESETS + 0x3000, bit);
    run_to(&mut chip, at + 4 * (LOW + HIGH));
    assert_eq!(read(&mut chip, I2C0 + ENABLE), 0);
    assert_eq!(read(&mut chip, I2C0 + CON), 0x65);
}

/// A transfer after a reset that ended another goes as one with no other before
/// it, once the bus has been free.
#[test]
fn a_transfer_after_a_reset_waits_for_none_before_it() {
    let bit = 1 << 3;
    let mut starts = Vec::new();
    for ends_another in [false, true] {
        let mut chip = chip();
        enable(&mut chip, MASTER, PCF);
        if ends_another {
            let from = send(&mut chip, &[STOP]);
            // In the high time of SCL, with SDA low.
            run_to(&mut chip, from + 3 * (LOW + HIGH) + LOW + 4);
        }
        write(&mut chip, RESETS + 0x2000, bit);
        let at = chip.cycles();
        run_to(&mut chip, at + 1);
        write(&mut chip, RESETS + 0x3000, bit);
        enable(&mut chip, MASTER, PCF);
        // The lines are high from here on, so only the old transfer could hold
        // up the new one.
        run_to(&mut chip, at + 4);
        let from = send(&mut chip, &[STOP]);
        run_to(&mut chip, from + 3 * (LOW + HIGH));
        let relative = |pin| -> Vec<_> {
            edges(&chip, pin, from).into_iter().map(|(at, level)| (at - from, level)).collect()
        };
        starts.push([relative(0), relative(1)]);
    }
    assert_eq!(starts[0], starts[1]);
}

/// Table 81: I2C0_IRQ is 23.
#[test]
fn an_i2c_in_reset_requests_no_interrupt() {
    let mut chip = chip();
    write(&mut chip, I2C0 + INTR_MASK, TX_EMPTY);
    enable(&mut chip, MASTER, PCF);
    crate::tests::assert_drops_its_interrupt(&mut chip, "I2C0", IRQ);
}

/// Enabling the I2C with what the model lacks faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 474: MASTER_MODE and
/// IC_SLAVE_DISABLE, IC_10BITADDR_MASTER and RX_FIFO_FULL_HLD_CTRL. Table
/// 475: SPECIAL. Table 502: IC_SDA_RX_HOLD.
#[test]
fn enabling_what_is_not_modelled_faults() {
    let cases = [
        (CON, MASTER & !MASTER_MODE, "slave mode (MASTER_MODE, IC_SLAVE_DISABLE)"),
        (CON, MASTER & !SLAVE_DISABLE, "slave mode (MASTER_MODE, IC_SLAVE_DISABLE)"),
        (CON, MASTER | TEN_BIT_MASTER, "10-bit addresses (IC_10BITADDR_MASTER)"),
        (
            CON,
            MASTER | RX_FIFO_FULL_HLD_CTRL,
            "holding the bus with the receive FIFO full (RX_FIFO_FULL_HLD_CTRL)",
        ),
        (TAR, 1 << 11 | PCF, "a General Call or START byte (SPECIAL)"),
        (SDA_HOLD, 1 << 16 | 1, "a receive hold time (IC_SDA_RX_HOLD)"),
    ];
    for (register, value, what) in cases {
        let mut chip = chip();
        write(&mut chip, I2C0 + CON, MASTER);
        write(&mut chip, I2C0 + register, value);
        assert_eq!(chip.write(I2C0 + ENABLE, Size::Word, 1), Err(unmodelled(what)), "{what}");
    }
}

/// Counts below the least that section 4.3.14.1 allows fault.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.14.1: the LCNT
/// registers "must be larger than IC_FS_SPKLEN + 7", and the HCNT ones
/// "larger than IC_FS_SPKLEN + 5". Table 502: IC_SDA_TX_HOLD "cannot be
/// larger than N_SCL_LOW-2".
#[test]
fn counts_the_datasheet_does_not_allow_fault() {
    let cases = [
        (FS_SPKLEN, 40, "an SCL low count of no more than IC_FS_SPKLEN + 7"),
        (SS_SCL_HCNT, 12, "an SCL high count of no more than IC_FS_SPKLEN + 5"),
        (
            SDA_HOLD,
            0x2F,
            "a transmit hold time (IC_SDA_TX_HOLD) longer than the SCL low period allows",
        ),
    ];
    for (register, value, what) in cases {
        let mut chip = chip();
        write(&mut chip, I2C0 + CON, MASTER);
        write(&mut chip, I2C0 + register, value);
        assert_eq!(chip.write(I2C0 + ENABLE, Size::Word, 1), Err(unmodelled(what)), "{what}");
    }
}

/// ABORT and TX_CMD_BLOCK fault.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 498: TX_CMD_BLOCK is bit 2,
/// and ABORT bit 1.
#[test]
fn abort_and_tx_cmd_block_are_not_modelled() {
    let mut chip = chip();
    let what = "blocking the commands (TX_CMD_BLOCK)";
    assert_eq!(chip.write(I2C0 + ENABLE, Size::Word, 5), Err(unmodelled(what)));
    let what = "aborting a transfer (ABORT)";
    assert_eq!(chip.write(I2C0 + ENABLE, Size::Word, 3), Err(unmodelled(what)));
}

/// A transfer to a reserved address faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 476: "The correct operation
/// of the device is not guaranteed if you program the IC_SAR or IC_TAR to
/// a reserved value", "0x00 to 0x07, or 0x78 to 0x7f".
#[test]
fn a_transfer_to_a_reserved_address_faults() {
    for tar in [0x00, 0x07, 0x78, 0x7F] {
        let mut chip = chip();
        enable(&mut chip, MASTER, tar);
        let at = send(&mut chip, &[STOP]);
        let time = chip.time_of_cycle(at + 10);
        let what = "a reserved target address (IC_TAR)";
        assert_eq!(chip.advance_to(time), Err(unmodelled(what)), "{tar:#x}");
    }
}

/// A transfer with no pin as SCL or SDA faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.1.3: "Each controller
/// must connect its clock SCL and data SDA to one pair of GPIOs".
#[test]
fn a_transfer_without_pins_faults() {
    let mut chip = chip();
    write(&mut chip, IO_BANK0 + 4 + 8, 31);
    enable(&mut chip, MASTER, PCF);
    let at = send(&mut chip, &[STOP]);
    let time = chip.time_of_cycle(at + 10);
    let what = "an I2C transfer with no pin as its SCL or SDA";
    assert_eq!(chip.advance_to(time), Err(unmodelled(what)));
}

/// A START with SCL or SDA held low by another device faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.6.1: a START is "a
/// HIGH to LOW transition on the SDA line while SCL is 1".
#[test]
fn a_start_with_the_bus_held_low_faults() {
    let (mut chip, driver) = chip_with_bench();
    chip.sim.drive(driver, Drive::Low);
    enable(&mut chip, MASTER, PCF);
    let at = send(&mut chip, &[STOP]);
    let time = chip.time_of_cycle(at + 10);
    let what = "another device holding SCL or SDA low at a START";
    assert_eq!(chip.advance_to(time), Err(unmodelled(what)));
}

/// Disabling the I2C during a byte faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.3.10.3 describes
/// disabling while the master is idle or holds the bus.
#[test]
fn disabling_during_a_byte_is_not_modelled() {
    let (mut chip, _, _) = chip_with_pcf8574();
    enable(&mut chip, MASTER, PCF);
    let at = send(&mut chip, &[STOP]);
    run_to(&mut chip, at + 2 * (LOW + HIGH));
    let what = "disabling the I2C during a byte";
    assert_eq!(chip.write(I2C0 + ENABLE, Size::Word, 0), Err(unmodelled(what)));
}

/// A read of an empty receive FIFO faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 484: RX_UNDER is "Set if the
/// processor attempts to read the receive buffer when it is empty", and
/// nothing says what the read returns.
#[test]
fn a_read_of_an_empty_receive_fifo_is_not_modelled() {
    let mut chip = chip();
    enable(&mut chip, MASTER, PCF);
    let what = "a read of IC_DATA_CMD with the receive FIFO empty";
    assert_eq!(chip.read(I2C0 + DATA_CMD, Size::Word), Err(unmodelled(what)));
    assert_eq!(read(&mut chip, I2C0 + STATUS) & RFNE, 0);
}

const DMA: u32 = 0x5000_0000;
const SRAM: u32 = 0x2000_0000;
const FROM: u32 = SRAM + 0x1000;
const TO: u32 = SRAM + 0x2000;
/// A DMA channel's registers (table 119), those of channel n 0x40 apart.
const READ_ADDR: u32 = 0x00;
const WRITE_ADDR: u32 = 0x04;
const TRANS_COUNT: u32 = 0x08;
const CTRL_TRIG: u32 = 0x0C;
/// CTRL: EN, DATA_SIZE of a word, INCR_READ and INCR_WRITE (table 125).
const EN: u32 = 1 << 0;
const SIZE_WORD: u32 = 2 << 2;
const INCR_READ: u32 = 1 << 4;
const INCR_WRITE: u32 = 1 << 5;
/// DREQ_I2C0_TX and DREQ_I2C0_RX (table 120).
const DREQ_I2C0_TX: u32 = 32;
const DREQ_I2C0_RX: u32 = 33;
// IC_DMA_CR (table 505), and the watermark registers (tables 506 and 507).
const TDMAE: u32 = 1 << 1;
const RDMAE: u32 = 1 << 0;
const DMA_TDLR: u32 = 0x8C;
const DMA_RDLR: u32 = 0x90;

/// Start DMA channel `channel` to transfer `count` words from `from` to
/// `to`, with `ctrl` besides, its pacing among it, chaining to nothing.
fn dma(chip: &mut Standalone, channel: u32, (from, to): (u32, u32), count: u32, ctrl: u32) {
    let base = DMA + 0x40 * channel;
    write(chip, base + READ_ADDR, from);
    write(chip, base + WRITE_ADDR, to);
    write(chip, base + TRANS_COUNT, count);
    write(chip, base + CTRL_TRIG, EN | SIZE_WORD | channel << 11 | ctrl);
}

/// The words I2C0's DREQ for `fifo`, TX or RX, offers the DMA, from the
/// nets inside the chip that carry them.
fn offered(chip: &Standalone, fifo: &str) -> u32 {
    (0..5).fold(0, |words, bit| {
        let net = chip.nets().find(&format!("DREQ_I2C0_{fifo}_{bit}")).unwrap();
        words | u32::from(chip.nets().level(net) == Level::High) << bit
    })
}

/// The DMA writes the commands from SRAM and reads the bytes received into
/// it, paced by DREQ_I2C0_TX and DREQ_I2C0_RX.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 120: DREQ_I2C0_TX is 32 and
/// DREQ_I2C0_RX 33. Section 4.3.15.2: "The transfer is broken into single
/// transfers on the bus, each initiated by a request from the
/// DW_apb_i2c."
#[test]
fn the_dma_writes_commands_and_reads_bytes_through_the_dreqs() {
    let (mut chip, p, _) = chip_with_pcf8574();
    release(&mut chip, "DMA");
    for (addr, command) in (FROM..).step_by(4).zip([0x3C, READ, READ | STOP]) {
        write(&mut chip, addr, command);
    }
    write(&mut chip, I2C0 + DMA_CR, TDMAE | RDMAE);
    enable(&mut chip, MASTER, PCF);
    dma(&mut chip, 1, (I2C0 + DATA_CMD, TO), 2, INCR_WRITE | DREQ_I2C0_RX << 15);
    let from = chip.cycles();
    dma(&mut chip, 0, (FROM, I2C0 + DATA_CMD), 3, INCR_READ | DREQ_I2C0_TX << 15);
    finish(&mut chip);
    assert_eq!(decode(&chip, from), ["S", "40A", "3CA", "Sr", "41A", "3CA", "3CN", "P"]);
    assert_eq!(port(&chip, p), 0x3C);
    assert_eq!([TO, TO + 4].map(|addr| read(&mut chip, addr)), [FIRST_DATA_BYTE | 0x3C, 0x3C]);
    assert_eq!(read(&mut chip, DMA + 0x40 + TRANS_COUNT), 0);
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}

/// The DREQs request nothing while the I2C is disabled or its DMA for the
/// FIFO is.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 506: dma_tx_req is generated
/// when the transmit FIFO is at or below DMATDL "and TDMAE = 1", and
/// section 4.3.10.2.1: while the I2C is disabled "the buffers are kept
/// cleared".
#[test]
fn the_dreqs_request_only_with_the_i2c_and_its_dma_enabled() {
    let mut chip = chip();
    assert_eq!(offered(&chip, "TX"), 0, "after reset");
    write(&mut chip, I2C0 + DMA_CR, TDMAE);
    assert_eq!(offered(&chip, "TX"), 0, "the I2C disabled");
    write(&mut chip, I2C0 + DMA_CR, 0);
    enable(&mut chip, MASTER, PCF);
    assert_eq!(offered(&chip, "TX"), 0, "its DMA disabled");
    write(&mut chip, I2C0 + DMA_CR, TDMAE);
    assert_eq!(offered(&chip, "TX"), 1, "both enabled");
    write(&mut chip, I2C0 + ENABLE, 0);
    assert_eq!(offered(&chip, "TX"), 0, "disabled again");
}

/// TX offers the commands that take the transmit FIFO above DMATDL, and RX
/// the bytes that the receive FIFO holds above DMARDL.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 506: dma_tx_req is generated
/// "when the number of valid data entries in the transmit FIFO is equal to
/// or below this field value", and table 507: dma_rx_req "when the number
/// of valid data entries in the receive FIFO is equal to or more than this
/// field value + 1".
#[test]
fn the_dreqs_follow_the_watermarks() {
    let (mut chip, _, _) = chip_with_pcf8574();
    write(&mut chip, I2C0 + DMA_TDLR, 15);
    write(&mut chip, I2C0 + DMA_RDLR, 1);
    write(&mut chip, I2C0 + DMA_CR, TDMAE | RDMAE);
    enable(&mut chip, MASTER, PCF);
    assert_eq!(offered(&chip, "TX"), 16, "empty");
    // The master takes the first command at once.
    send(&mut chip, &[READ, READ, READ | STOP]);
    assert_eq!(offered(&chip, "TX"), 14, "two held");
    assert_eq!(offered(&chip, "RX"), 0, "none received");
    finish(&mut chip);
    assert_eq!(offered(&chip, "RX"), 2, "three received, one at the watermark");
    read(&mut chip, I2C0 + DATA_CMD);
    read(&mut chip, I2C0 + DATA_CMD);
    assert_eq!(offered(&chip, "RX"), 0, "one left");
}

/// A core's access to a FIFO whose DREQ paces a busy DMA channel faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2: "the user must not
/// access a FIFO which is currently being serviced by the DMA."
#[test]
fn a_cores_access_to_a_fifo_the_dma_serves_is_not_modelled() {
    // Wait for a word at the start of SRAM, and write it to the address
    // it gives.
    let mut chip = crate::tests::chip_running(&crate::tests::code(microsim_asm::thumb_asm!(
        "
            ldr r0, 2f
        1:  ldr r1, [r0]
            cmp r1, #0
            beq 1b
            str r1, [r1]
            b .
            .p2align 2
        2:  .word 0x20000000
        "
    )));
    for name in ["DMA", "I2C0"] {
        release(&mut chip, name);
    }
    dma(&mut chip, 0, (FROM, I2C0 + DATA_CMD), 4, INCR_READ | DREQ_I2C0_TX << 15);
    write(&mut chip, SRAM, I2C0 + DATA_CMD);
    let at = chip.cycles();
    let stopped = chip.advance_to(chip.time_of_cycle(at + 20));
    assert_eq!(stopped, Err(unmodelled("a core's access to an I2C FIFO that the DMA serves")));
}
