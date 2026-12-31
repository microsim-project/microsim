//! The RP2350's PWM: its twelve slices, their pins and its two interrupts.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8. What a slice has in common with the RP2040's has tests of its
//! own in `src/pwm/tests.rs`.

use microsim_core::sim::net::{Drive, Level};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Standalone, Stop};

use crate::rp2350::{CLR, asm, config, unmodelled, with};
use crate::rp2350_gpio::host_add;

const RESETS: u32 = 0x4002_0000;
/// IO_BANK0, PADS_BANK0 and PWM in RESET (table 567).
const PERIPHERALS: u32 = 1 << 6 | 1 << 9 | 1 << 16;
const IO_BANK0: u32 = 0x4002_8000;
const PADS_BANK0: u32 = 0x4003_8000;
/// PWM is function 4 of every pin (table 678).
const FUNC_PWM: u32 = 4;
/// A pad's control with its input enabled, with and without its isolation
/// (table 885).
const IN_USE: u32 = 0x56;
const ISO: u32 = 1 << 8;

const PWM: u32 = 0x400A_8000;
const CSR: u32 = 0x00;
const DIV: u32 = 0x04;
const CTR: u32 = 0x08;
const CC: u32 = 0x0C;
const TOP: u32 = 0x10;
const EN: u32 = 0x0F0;
const INTR: u32 = 0x0F4;
const IRQ0_INTE: u32 = 0x0F8;
const IRQ0_INTF: u32 = 0x0FC;
const IRQ0_INTS: u32 = 0x100;
const IRQ1_INTE: u32 = 0x104;
const IRQ1_INTF: u32 = 0x108;
const IRQ1_INTS: u32 = 0x10C;

/// The register `register` of slice `slice` (table 1184).
fn slice(slice: u32, register: u32) -> u32 {
    PWM + 0x14 * slice + register
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

/// An RP2350B in a loop, with the PWM and the pins out of reset.
fn chip() -> Standalone {
    let mut mcu = Standalone::new(config().part("RP2350B")).unwrap();
    mcu.load(&elf_parse(asm!("1: addi a0, a0, 1\nj 1b"), EM_RISCV).unwrap()).unwrap();
    write(&mut mcu, RESETS + CLR, PERIPHERALS);
    mcu
}

/// Give GPIO `pin` to the PWM, in the order of the Pico SDK's
/// `gpio_set_function`: the pad's input, the function, and then the isolation.
fn pin_add(mcu: &mut Standalone, pin: u32) {
    write(mcu, PADS_BANK0 + 4 + 4 * pin, ISO | IN_USE & !0x40);
    write(mcu, PADS_BANK0 + 4 + 4 * pin, ISO | IN_USE);
    write(mcu, IO_BANK0 + 4 + 8 * pin, FUNC_PWM);
    write(mcu, PADS_BANK0 + 4 + 4 * pin, IN_USE);
}

fn run(mcu: &mut Standalone, cycles: u64) {
    let until = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(until).unwrap();
}

/// Tables 1185 to 1252: DIV resets to a divisor of 1, TOP to 0xffff, and the
/// rest to 0.
#[test]
fn twelve_slices_have_their_reset_values() {
    let mut mcu = chip();
    for index in 0..12 {
        let registers =
            [CSR, DIV, CTR, CC, TOP].map(|register| read(&mut mcu, slice(index, register)));
        assert_eq!(registers, [0, 0x10, 0, 0, 0xFFFF], "slice {index}");
    }
    for register in (EN..=IRQ1_INTS).step_by(4) {
        assert_eq!(read(&mut mcu, PWM + register), 0, "{register:#x}");
    }
}

/// Table 1183: GPIO0 to GPIO15 and GPIO16 to GPIO31 have 0A to 7B, and GPIO32
/// to GPIO39 and GPIO40 to GPIO47 have 8A to 11B.
#[test]
fn every_pin_has_its_output_of_a_slice() {
    let mut mcu = chip();
    (0..48).for_each(|pin| pin_add(&mut mcu, pin));
    for channel in 0..24 {
        // An output is high while the counter, 0, is below its compare value.
        let cc = slice(channel / 2, CC);
        write(&mut mcu, cc, 1 << (16 * (channel % 2)));
        let high =
            |pin: &u32| mcu.nets().level(mcu.pad(&format!("GPIO{pin}")).unwrap()) == Level::High;
        let pins: Vec<u32> = (0..48).filter(high).collect();
        let first = if channel < 16 { channel } else { channel + 16 };
        let expected = [first, first + if channel < 16 { 16 } else { 8 }];
        assert_eq!(pins, expected, "channel {channel}");
        write(&mut mcu, cc, 0);
    }
}

/// Section 12.5.2.1: with a TOP of 3 and a compare value of 1 the output "is
/// high for 1 cycle in 4". Section 12.5.2.7: EN starts slices together.
#[test]
fn slices_8_to_11_run_in_lockstep_with_the_others() {
    let mut mcu = chip();
    for (index, pin) in [(0, 0), (11, 46)] {
        pin_add(&mut mcu, pin);
        write(&mut mcu, slice(index, TOP), 3);
        write(&mut mcu, slice(index, CC), 1);
    }
    let from = mcu.cycles();
    write(&mut mcu, PWM + EN, 1 << 11 | 1);
    assert_eq!(read(&mut mcu, PWM + EN), 1 << 11 | 1);
    run(&mut mcu, 20);
    for pin in ["GPIO0", "GPIO46"] {
        let net = mcu.pad(pin).unwrap();
        let high = |cycle: &u64| {
            let time = mcu.time_of_cycle(from + cycle);
            mcu.nets().level_at(net, time) == Level::High
        };
        let high: Vec<u64> = (4..16).filter(high).collect();
        assert_eq!(high.windows(2).map(|two| two[1] - two[0]).collect::<Vec<_>>(), [4, 4], "{pin}");
    }
    let counters = [0, 11].map(|index| read(&mut mcu, slice(index, CTR)));
    assert_eq!(counters[0], counters[1]);
}

/// Table 1184: each line has an enable and a force of its own for each slice,
/// and INTR is one for both. Its flags are cleared by a write of 1 (table
/// 1246).
#[test]
fn each_interrupt_line_has_its_own_enables_and_forces() {
    let mut mcu = chip();
    for index in [2, 9] {
        write(&mut mcu, slice(index, TOP), 3);
    }
    write(&mut mcu, PWM + IRQ0_INTE, 1 << 2);
    write(&mut mcu, PWM + IRQ1_INTE, 1 << 9);
    write(&mut mcu, PWM + IRQ1_INTF, 1 << 5);
    write(&mut mcu, PWM + EN, 1 << 2 | 1 << 9);
    run(&mut mcu, 10);
    write(&mut mcu, PWM + EN, 0);
    assert_eq!(read(&mut mcu, PWM + INTR), 1 << 2 | 1 << 9);
    assert_eq!(read(&mut mcu, PWM + IRQ0_INTS), 1 << 2);
    assert_eq!(read(&mut mcu, PWM + IRQ1_INTS), 1 << 9 | 1 << 5);
    write(&mut mcu, PWM + INTR, 1 << 9);
    assert_eq!(read(&mut mcu, PWM + INTR), 1 << 2);
    assert_eq!(read(&mut mcu, PWM + IRQ1_INTS), 1 << 5);
    // Bits 31 to 12 are reserved.
    write(&mut mcu, PWM + IRQ0_INTF, !0);
    assert_eq!(read(&mut mcu, PWM + IRQ0_INTF), 0xFFF);
    let written = unmodelled(mcu.write(PWM + IRQ1_INTS, Word, 0));
    assert_eq!(written, ("PWM".into(), "a write to the read-only INTS"));
}

/// Table 95: PWM_IRQ_WRAP_0 is interrupt 8 and PWM_IRQ_WRAP_1 interrupt 9.
#[test]
fn each_line_requests_its_own_interrupt() {
    let mut mcu = with(asm!(
        "
        .equ MEIPA, 0xBE1
        li t0, 0x40023000           # RESET, at the alias that clears
        li t1, 1 << 16
        sw t1, 0(t0)
        li t0, 0x400A8000
        li t1, 1 << 11
        sw t1, 0xFC(t0)             # IRQ0_INTF
        csrr a0, MEIPA
        csrr a0, MEIPA
        csrr a0, MEIPA
        sw zero, 0xFC(t0)
        sw t1, 0x108(t0)            # IRQ1_INTF
        csrr a1, MEIPA
        csrr a1, MEIPA
        csrr a1, MEIPA
        j .
        "
    ));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    let pending = |register: usize| mcu.cpu.x(register) >> 16;
    assert_eq!([pending(10), pending(11)], [1 << 8, 1 << 9]);
}

/// Section 12.5.2: "If you use B pin as an input and select it on multiple GPIO
/// pins, the PWM slice sees the logical OR of those two GPIO inputs." The slice
/// gets the pin although its pad was isolated when the function was selected.
#[test]
fn slice_11_counts_the_edges_of_both_its_b_pins() {
    let mut mcu = chip();
    let hosts = ["GPIO39", "GPIO47"].map(|pin| host_add(&mut mcu, pin));
    for host in hosts {
        mcu.driver_schedule(host, Drive::Low, mcu.now());
    }
    run(&mut mcu, 2);
    // DIVMODE 2: "each rising edge of the PWM B pin" (table 1185).
    write(&mut mcu, slice(11, CSR), 2 << 4);
    pin_add(&mut mcu, 39);
    pin_add(&mut mcu, 47);
    write(&mut mcu, slice(11, CSR), 2 << 4 | 1);
    let from = mcu.cycles();
    // The first is of the pin that was set up last, and the last comes while
    // the other pin is high.
    for (host, at) in [(1, 10), (0, 30), (0, 50), (1, 55)] {
        for (drive, at) in [(Drive::High, at), (Drive::Low, at + 10)] {
            mcu.driver_schedule(hosts[host], drive, mcu.time_of_cycle(from + at));
        }
    }
    run(&mut mcu, 100);
    assert_eq!(read(&mut mcu, slice(11, CTR)), 3);
}
