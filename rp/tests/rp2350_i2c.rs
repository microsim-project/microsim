//! The RP2350's I2Cs: their pins and interrupts.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8. What they have in common with the RP2040's has tests of its
//! own in `src/i2c/tests.rs`.

use microsim_core::sim::Sim;
use microsim_core::sim::net::{Drive, Electrical, NetId, Rails};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_parts::io::pcf8574::{self, Timing, Variant};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Mcu, Standalone, Stop};

use crate::rp2350::{CLR, asm, config, with, x};

const RESETS: u32 = 0x4002_0000;
/// I2C0, I2C1, IO_BANK0 and PADS_BANK0 in RESET (table 567).
const PERIPHERALS: u32 = 0b11 << 4 | 1 << 6 | 1 << 9;
const IO_BANK0: u32 = 0x4002_8000;
const PADS_BANK0: u32 = 0x4003_8000;

/// An I2C is function 3 of every pin (table 678).
const FUNC_I2C: u32 = 3;

const I2CS: [u32; 2] = [0x4009_0000, 0x4009_8000];
const IC_CON: u32 = 0x00;
const IC_TAR: u32 = 0x04;
const IC_DATA_CMD: u32 = 0x10;
const IC_SS_SCL_HCNT: u32 = 0x14;
const IC_SS_SCL_LCNT: u32 = 0x18;
const IC_RAW_INTR_STAT: u32 = 0x34;
const IC_ENABLE: u32 = 0x6C;
const IC_RXFLR: u32 = 0x78;

/// IC_CON for a master in standard mode: IC_SLAVE_DISABLE, IC_RESTART_EN, a
/// SPEED of 1 and MASTER_MODE.
const MASTER: u32 = 1 << 6 | 1 << 5 | 1 << 1 | 1;
/// CMD and STOP of IC_DATA_CMD, to read a byte and end the transfer.
const READ_AND_STOP: u32 = 1 << 8 | 1 << 9;
/// STOP_DET and TX_ABRT of IC_RAW_INTR_STAT.
const STOP_DET: u32 = 1 << 9;
const TX_ABRT: u32 = 1 << 6;

/// The PCF8574's address with A2 to A0 low (PCF8574_PCF8574A rev 5 section
/// 7.1.1).
const PCF: u32 = 0x20;
/// The level of its P7 to P0 in the tests.
pub(crate) const PORT: u32 = 0xA7;

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn run(mcu: &mut Standalone, cycles: u64) {
    let until = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(until).unwrap();
}

/// Add a PCF8574 on `sda` and `scl` to `sim`, with [`PORT`] on its port.
pub(crate) fn pcf8574_add(sim: &mut Sim, rails: Rails, [sda, scl]: [NetId; 2]) {
    let mut net = |name: &str| sim.net_add(name);
    let [a0, a1, a2, int] = ["A0", "A1", "A2", "INT"].map(&mut net);
    let p = ["P0", "P1", "P2", "P3", "P4", "P5", "P6", "P7"].map(net);
    let mut bench = sim.component_build("bench", None).on(rails);
    let ties = [a0, a1, a2].map(|net| (net, Drive::Low)).into_iter().chain([(int, Drive::PullUp)]);
    // Its port is high through weak pull-ups, which the board can pull low.
    let low = p.into_iter().enumerate().filter(|(bit, _)| PORT >> bit & 1 == 0);
    let tied: Vec<_> = ties
        .chain(low.map(|(_, net)| (net, Drive::Low)))
        .map(|(net, drive)| (bench.driver_add(net, Electrical::PLACEHOLDER), drive))
        .collect();
    drop(bench);
    for (driver, drive) in tied {
        sim.drive(driver, drive);
    }
    let pins = pcf8574::Pins { a0, a1, a2, scl, sda, int, p };
    let mut u2 = sim.component_build("U2", Some("PCF8574")).on(rails);
    pcf8574::add(&mut u2, Variant::Pcf8574, pins, Timing::MAX);
}

/// An RP2350B in a loop, with GPIO `sda` and the next, SCL, on the bus of a
/// PCF8574, pulled up.
fn chip(sda: u32) -> Standalone {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let bus = [sim.net_add("SDA"), sim.net_add("SCL")];
    pcf8574_add(&mut sim, rails, bus);
    let chip = Mcu::builder("U1", config().part("RP2350B"));
    let chip = chip.pad(format!("GPIO{sda}"), bus[0]).pad(format!("GPIO{}", sda + 1), bus[1]);
    let id = chip.rails(rails).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(asm!("1: addi a0, a0, 1\nj 1b"), EM_RISCV).unwrap()).unwrap();
    write(&mut mcu, RESETS + CLR, PERIPHERALS);
    for pin in [sda + 1, sda] {
        // PUE in place of PDE before ISO is cleared, or the pull-down would be
        // a START (table 885).
        write(&mut mcu, PADS_BANK0 + 4 + 4 * pin, 0x15A);
        write(&mut mcu, IO_BANK0 + 4 + 8 * pin, FUNC_I2C);
        write(&mut mcu, PADS_BANK0 + 4 + 4 * pin, 0x5A);
    }
    // The lines rose, which is a STOP, so wait out the bus free time.
    run(&mut mcu, 100);
    mcu
}

/// The I2C of GPIO `pin`, by table 678.
fn i2c_of(pin: u32) -> usize {
    usize::from(pin % 4 >= 2)
}

/// Table 678: the pins are an I2C's SDA and SCL in turn, up to GPIO47. On each
/// pair its I2C reads a byte from a device, which acknowledges its address and
/// sends the levels on its port.
#[test]
fn every_pair_of_pins_is_a_bus() {
    for sda in (0..48).step_by(2) {
        let mut mcu = chip(sda);
        let i2c = I2CS[i2c_of(sda)];
        write(&mut mcu, i2c + IC_CON, MASTER);
        write(&mut mcu, i2c + IC_TAR, PCF);
        // More than the 4 us and 4.7 us of standard mode, at 11 MHz.
        write(&mut mcu, i2c + IC_SS_SCL_HCNT, 50);
        write(&mut mcu, i2c + IC_SS_SCL_LCNT, 60);
        write(&mut mcu, i2c + IC_ENABLE, 1);
        write(&mut mcu, i2c + IC_DATA_CMD, READ_AND_STOP);
        // 20 bits of 125 cycles or fewer, with the START and the STOP.
        run(&mut mcu, 2_600);
        let status = read(&mut mcu, i2c + IC_RAW_INTR_STAT) & (STOP_DET | TX_ABRT);
        assert_eq!(status, STOP_DET, "GPIO{sda}");
        assert_eq!(read(&mut mcu, i2c + IC_RXFLR), 1, "GPIO{sda}");
        assert_eq!(read(&mut mcu, i2c + IC_DATA_CMD) & 0xFF, PORT, "GPIO{sda}");
    }
}

/// Table 95: I2C0_IRQ is interrupt 36 and I2C1_IRQ interrupt 37. TX_EMPTY is
/// raised while an enabled I2C has nothing to send (table 1119).
#[test]
fn each_i2c_has_its_interrupt() {
    let mut mcu = with(asm!(
        "
        .equ MEIPA, 0xBE1
        li t0, 0x40023000           # RESET, at the alias that clears
        li t1, 3 << 4
        sw t1, 0(t0)
        li t3, 2                    # The window of interrupts 32 to 47.
        li t0, 0x40090000
        call enable
        csrrs a0, MEIPA, t3
        li t0, 0x40098000
        call enable
        csrrs a1, MEIPA, t3
        j .
    enable:
        li t1, 0x63
        sw t1, 0(t0)                # IC_CON
        li t1, 1 << 4
        sw t1, 0x30(t0)             # IC_INTR_MASK: TX_EMPTY
        li t1, 1
        sw t1, 0x6C(t0)             # IC_ENABLE
        nop
        nop
        ret
        "
    ));
    assert_eq!(mcu.run(20_000), Ok(Stop::Halted));
    let pending = |register: usize| x(&mcu, register) >> 16;
    assert_eq!([pending(10), pending(11)], [1 << 4, 0b11 << 4]);
}
