//! The RP2350's power states: how the cores power domains down, and what wakes
//! them.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_asm::{riscv_asm, thumb_asm};
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_loader::{EM_ARM, EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::Architecture::{self, Arm, RiscV};
use microsim_rp::rp2350::{Config, Param, Standalone, device};

use crate::rp2350::{CLR, SET, fault, rom_to, unmodelled};
use crate::rp2350_clocks::{loaded, xosc_start};
use crate::rp2350_cores::{chip, riscv, thumb};
use crate::rp2350_gpio::{host_add, pin_use};

const RESETS: u32 = 0x4002_0000;
const GPIO0_CTRL: u32 = 0x4002_8004;
const PADS_GPIO0: u32 = 0x4003_8004;
const ISO: u32 = 1 << 8;
const IE: u32 = 1 << 6;
const PDE: u32 = 1 << 2;
const SIO: u32 = 0xD000_0000;
const GPIO_IN: u32 = SIO + 0x04;
const GPIO_OUT_SET: u32 = SIO + 0x18;
const GPIO_OE_SET: u32 = SIO + 0x38;
const WATCHDOG_SCRATCH0: u32 = 0x400D_800C;
const DMA: u32 = 0x5000_0000;
const DPRAM: u32 = 0x5010_0000;
const BOOTRAM: u32 = 0x400E_0000;
const OTP_BOOTDIS: u32 = 0x4012_0160;
const PSM_FRCE_OFF: u32 = 0x4001_8004;
const PROC1: u32 = 1 << 24;

const SRAM0: u32 = 0x2000_0000;
const SRAM0_LAST: u32 = 0x2003_FFFC;
const SRAM1: u32 = 0x2004_0000;
const SRAM1_LAST: u32 = 0x2008_1FFC;
/// Where the tests keep a word, which no program uses.
const KEPT: u32 = 0x2000_8000;

const POWMAN: u32 = 0x4010_0000;
const CHIP_RESET: u32 = POWMAN + 0x2C;
const SEQ_CFG: u32 = POWMAN + 0x34;
const STATE: u32 = POWMAN + 0x38;
const POW_FASTDIV: u32 = POWMAN + 0x3C;
const POW_DELAY: u32 = POWMAN + 0x40;
const READ_TIME_LOWER: u32 = POWMAN + 0x74;
const ALARM_TIME_15TO0: u32 = POWMAN + 0x84;
const TIMER: u32 = POWMAN + 0x88;
const PWRUP0: u32 = POWMAN + 0x8C;
const PWRUP1: u32 = POWMAN + 0x90;
const CURRENT_PWRUP_REQ: u32 = POWMAN + 0x9C;
const LAST_SWCORE_PWRUP: u32 = POWMAN + 0xA0;
const DBG_PWRCFG: u32 = POWMAN + 0xA4;
const BOOTDIS: u32 = POWMAN + 0xA8;
const SCRATCH0: u32 = POWMAN + 0xB0;
const BOOT3: u32 = POWMAN + 0xDC;
const INTR: u32 = POWMAN + 0xE0;
const INTE: u32 = POWMAN + 0xE4;
const INTS: u32 = POWMAN + 0xEC;
const PASSWORD: u32 = 0x5AFE_0000;

const HAD_RUN_LOW: u32 = 1 << 18;
const HAD_SWCORE_PD: u32 = 1 << 25;

// Of STATE (table 524).
const CHANGING: u32 = 1 << 13;
const WAITING: u32 = 1 << 12;
const BAD_SW_REQ: u32 = 1 << 10;
const PWRUP_WHILE_WAITING: u32 = 1 << 9;
const REQ_IGNORED: u32 = 1 << 8;

// Of TIMER (table 544).
const USING_LPOSC: u32 = 1 << 17;
const ALARM: u32 = 1 << 6;
const PWRUP_ON_ALARM: u32 = 1 << 5;
const ALARM_ENAB: u32 = 1 << 4;
const RUN: u32 = 1 << 1;

// Of PWRUP0 (table 545).
const RAW_STATUS: u32 = 1 << 10;
const STATUS: u32 = 1 << 9;
const EDGE: u32 = 1 << 8;
const HIGH_RISING: u32 = 1 << 7;
const ENABLE: u32 = 1 << 6;

/// Of SEQ_CFG (table 523).
const USING_FAST_POWCK: u32 = 1 << 20;
const USING_BOD_LP: u32 = 1 << 17;
const HW_PWRUP_SRAM0: u32 = 1 << 1;
const HW_PWRUP_SRAM1: u32 = 1 << 0;

/// Each core counts its start in the word of the number that SIO's CPUID gives,
/// from 0x20001800 on, and sleeps for good.
const ARM_SLEEPS: &[u8] = thumb!(
    "
        ldr r0, =0xD0000000
        ldr r0, [r0]
        ldr r1, =0x20001800
        ldr r2, [r1, r0, lsl #2]
        adds r2, #1
        str r2, [r1, r0, lsl #2]
    1:  wfi
        b 1b
    "
);
const RISCV_SLEEPS: &[u8] = riscv!(
    "
        csrr a0, mhartid
        li a1, 0x20001800
        slli a0, a0, 2
        add a1, a0, a1
        lw a2, 0(a1)
        addi a2, a2, 1
        sw a2, 0(a1)
    1:  wfi
        j 1b
    "
);
/// The same without a sleep.
const ARM_RUNS: &[u8] = thumb!("b .");
const STARTS: u32 = 0x2000_1800;

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

/// Write the low half of a register of POWMAN, with the password.
fn powman(mcu: &mut Standalone, addr: u32, value: u32) {
    write(mcu, addr, PASSWORD | value);
}

fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

/// A chip whose cores both run `elf`, with every peripheral out of reset.
fn running(architecture: Architecture, elf: &[u8]) -> Standalone {
    let mut mcu = chip(architecture);
    let machine = if architecture == Arm { EM_ARM } else { EM_RISCV };
    mcu.load(&elf_parse(elf, machine).unwrap()).unwrap();
    write(&mut mcu, RESETS + CLR, 0x1FFF_FFFF);
    wait(&mut mcu, Time::from_us(50));
    mcu
}

/// Chips of both architectures whose cores sleep.
fn sleepers() -> [Standalone; 2] {
    [running(Arm, ARM_SLEEPS), running(RiscV, RISCV_SLEEPS)]
}

/// Request the state whose domains are off as `off` has them.
fn request(mcu: &mut Standalone, off: u32) {
    powman(mcu, STATE, off << 4);
}

/// The domains that are off, as CURRENT has them.
fn current(mcu: &mut Standalone) -> u32 {
    read(mcu, STATE) & 0xF
}

/// Start the always-on timer at 0, whose alarm at `alarm` powers the chip up.
fn alarm_set(mcu: &mut Standalone, alarm: u32) {
    powman(mcu, ALARM_TIME_15TO0, alarm);
    powman(mcu, TIMER, RUN | ALARM_ENAB | PWRUP_ON_ALARM);
}

/// How often each core has started.
fn starts(mcu: &mut Standalone) -> [u32; 2] {
    [0, 4].map(|core| read(mcu, STARTS + core))
}

/// Eight steps of `steps` periods of the LPOSC, at 32.768 kHz.
fn periods(steps: u64) -> Time {
    Time::from_ps(8 * steps * 1_000_000_000_000 / 32_768)
}

/// How long the always-on timer takes to count to `ms` from a start. Section
/// 12.10.3: it gains the LPOSC's 32.768 ticks for each, in steps of whole
/// periods.
fn alarm_after(ms: u64) -> Time {
    Time::from_ps((ms * 32_768).div_ceil(1000) * 1_000_000_000_000 / 32_768)
}

/// A chip whose cores sleep in the ROM, and so need no SRAM.
fn in_rom() -> Standalone {
    let mut rom = vec![0; 0x8000];
    rom[..4].copy_from_slice(&SRAM1_LAST.to_le_bytes());
    rom[4..8].copy_from_slice(&0x101_u32.to_le_bytes());
    // wfi, and a branch back to it.
    rom[0x100..0x104].copy_from_slice(&0xE7FD_BF30_u32.to_le_bytes());
    let config = Config::new(device(), &rom).part("RP2350A").params(Param::Typical);
    let mut mcu = Standalone::new(config).unwrap();
    wait(&mut mcu, Time::from_us(10));
    mcu
}

/// Have GPIO `pin` be an input, and return what drives it from outside.
fn input(mcu: &mut Standalone, pin: u32) -> DriverId {
    let host = host_add(mcu, &format!("GPIO{pin}"));
    write(mcu, RESETS + CLR, 1 << 6 | 1 << 9);
    write(mcu, PADS_GPIO0 + 4 * pin, IE | PDE);
    host
}

// ---- the switched core ----

/// Section 6.2.3.2: "The alarm wakeup" powers the switched core up, which
/// starts in the boot ROM, as after a reset. Table 521: HAD_SWCORE_PD. Table
/// 550: bit 6 of LAST_SWCORE_PWRUP is the alarm.
#[test]
fn the_always_on_timer_wakes_the_cores_from_a_power_down() {
    for mut mcu in sleepers() {
        assert_eq!(starts(&mut mcu), [1, 1]);
        write(&mut mcu, KEPT, 0x1234_5678);
        write(&mut mcu, WATCHDOG_SCRATCH0, 5);
        write(&mut mcu, SCRATCH0, 7);
        alarm_set(&mut mcu, 20);
        request(&mut mcu, 0b1000);
        wait(&mut mcu, Time::from_ms(19));
        assert!(mcu.chip.held_in_reset());
        assert_eq!(mcu.chip.last_reset().map(|(cause, _)| cause), Some(Reset::Standby));
        wait(&mut mcu, Time::from_us(1_400));
        assert!(!mcu.chip.held_in_reset());
        assert_eq!(starts(&mut mcu), [2, 2]);
        assert_eq!(read(&mut mcu, CHIP_RESET), HAD_SWCORE_PD);
        assert_eq!(read(&mut mcu, LAST_SWCORE_PWRUP), 1 << 6);
        assert_eq!(read(&mut mcu, STATE), 0);
        // The SRAM and the always-on domain kept their power.
        assert_eq!(read(&mut mcu, KEPT), 0x1234_5678);
        assert_eq!(read(&mut mcu, SCRATCH0), 7);
        assert_eq!(read(&mut mcu, WATCHDOG_SCRATCH0), 0);
        assert!(read(&mut mcu, READ_TIME_LOWER) >= 20);
    }
}

/// Table 526: SWCORE_STEP and XIP_STEP are "measured in units of the lposc
/// period". Tables 102 and 103: a sequencer has eight steps.
#[test]
fn the_switched_core_comes_back_after_eight_steps() {
    for (delay, off, steps) in
        [(0x2011, 0b1000, 1), (0x2010, 0b1000, 1), (0x2003, 0b1000, 3), (0x2051, 0b1100, 5)]
    {
        let mut mcu = in_rom();
        powman(&mut mcu, POW_DELAY, delay);
        alarm_set(&mut mcu, 20);
        let start = mcu.now();
        request(&mut mcu, off);
        wait(&mut mcu, Time::from_ms(25));
        let woke = mcu.chip.clock().time_of_edge(mcu.chip.running_since().unwrap());
        let (after, due) = (woke - start, alarm_after(20) + periods(steps));
        // The divisor of 32.768 is a little less than that, and the chip wakes
        // at an edge of its clock.
        assert!(after > due - Time::from_us(2) && after < due + Time::from_us(2), "{after:?}");
    }
}

/// Section 6.2.3.1: "STATE.WAITING is set until both processors enter __wfi()",
/// and "the STATE.REQ field can be re-written to change or cancel the request".
#[test]
fn the_switched_core_waits_for_both_processors_to_sleep() {
    let mut mcu = running(Arm, ARM_RUNS);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, STATE), WAITING | 0b1000 << 4);
    request(&mut mcu, 0b1100);
    assert_eq!(read(&mut mcu, STATE), WAITING | 0b1100 << 4);
    request(&mut mcu, 0);
    assert_eq!(read(&mut mcu, STATE), 0);

    // Core 0 alone sleeps.
    let program = thumb!(
        "
            ldr r0, =0xD0000000
            ldr r0, [r0]
            cbnz r0, 2f
        1:  wfi
            b 1b
        2:  b 2b
        "
    );
    let mut mcu = running(Arm, program);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, STATE), WAITING | 0b1000 << 4);
}

/// Table 507 and section 6.5.5: the boot RAM is in the XIP domain, which can go
/// off with the switched core, and the contents are lost then. The USB
/// controller's RAM is in the switched core's.
#[test]
fn a_memory_loses_what_it_holds_with_its_power() {
    for (off, boot_ram) in [(0b1000, 0x5555), (0b1100, 0)] {
        let mut mcu = in_rom();
        write(&mut mcu, BOOTRAM, 0x5555);
        write(&mut mcu, RESETS + CLR, 1 << 28);
        write(&mut mcu, DPRAM, 0x6666);
        alarm_set(&mut mcu, 20);
        request(&mut mcu, off);
        wait(&mut mcu, Time::from_ms(25));
        write(&mut mcu, RESETS + CLR, 1 << 28);
        assert_eq!([BOOTRAM, DPRAM].map(|ram| read(&mut mcu, ram)), [boot_ram, 0]);
        assert_eq!(read(&mut mcu, CHIP_RESET), HAD_SWCORE_PD);
    }
}

/// Section 3.9.1: ARCHSEL "is reset by the earliest reset in the switched core
/// power domain".
#[test]
fn a_power_down_returns_to_the_default_architecture() {
    let mut mcu = running(Arm, ARM_SLEEPS);
    write(&mut mcu, 0x4012_0158, 0b11);
    alarm_set(&mut mcu, 20);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(25));
    assert_eq!(mcu.core(0).architecture(), Arm);
    assert_eq!(starts(&mut mcu), [2, 2]);
}

/// Tables 552 and 1476: "The BOOTDIS_NEXT bit is OR'd into the BOOTDIS_NOW bit
/// when the core is powered down", and cleared.
#[test]
fn a_power_down_disables_the_boot_vectors_if_asked() {
    let mut mcu = in_rom();
    powman(&mut mcu, BOOTDIS, 2);
    write(&mut mcu, OTP_BOOTDIS, 2);
    write(&mut mcu, BOOT3, 9);
    alarm_set(&mut mcu, 20);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(25));
    assert_eq!([BOOTDIS, OTP_BOOTDIS, BOOT3].map(|addr| read(&mut mcu, addr)), [1, 1, 9]);
}

/// Table 102: "On switched-core power-down the sequencer will switch the
/// AON-Timer back to LPOSC if software switched it to XOSC."
#[test]
fn the_timer_goes_back_to_the_low_power_oscillator() {
    // lui t0, 0x20001
    let rom = rom_to(0x2000_12B7);
    let config = Config::new(device(), &rom).part("RP2350A").params(Param::Typical);
    let mut mcu = loaded(config.boot_arch(RiscV), 12, RISCV_SLEEPS);
    xosc_start(&mut mcu, 0xAA0);
    write(&mut mcu, 0x4001_0030, 2);
    alarm_set(&mut mcu, 20);
    powman(&mut mcu, TIMER, RUN | ALARM_ENAB | PWRUP_ON_ALARM | 1 << 9);
    wait(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, TIMER) & 3 << 16, 1 << 16);
    request(&mut mcu, 0b1000);
    // "WAITING_TIMCK": until the next tick.
    assert!(!mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_ms(2));
    assert!(mcu.chip.held_in_reset());
    wait(&mut mcu, Time::from_ms(18));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(read(&mut mcu, TIMER) & 3 << 16, USING_LPOSC);
    assert_eq!(read(&mut mcu, LAST_SWCORE_PWRUP), 1 << 6);
}

/// Table 560: a low RUN takes the chip back to P0.0, with the power manager and
/// the pads as after reset.
#[test]
fn a_low_run_ends_a_power_down() {
    let mut mcu = running(Arm, ARM_SLEEPS);
    let run = host_add(&mut mcu, "RUN");
    output_high(&mut mcu);
    request(&mut mcu, 0b1101);
    wait(&mut mcu, Time::from_ms(10));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(gpio0(&mcu), Level::High);
    mcu.drive(run, Drive::Low);
    wait(&mut mcu, Time::from_us(10));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(gpio0(&mcu), Level::Low);
    mcu.drive(run, Drive::HighZ);
    wait(&mut mcu, Time::from_us(50));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(starts(&mut mcu), [2, 2]);
    assert_eq!([STATE, CHIP_RESET].map(|addr| read(&mut mcu, addr)), [0, HAD_RUN_LOW]);
    assert_eq!(read(&mut mcu, LAST_SWCORE_PWRUP), 1);
}

/// Table 558: INTF forces an interrupt, and resets to 0. Table 95:
/// POWMAN_IRQ_POW is interrupt 44, bit 12 of NVIC_ISPR1.
#[test]
fn a_reset_ends_a_forced_interrupt() {
    // SCRATCH1 of the watchdog has the pending interrupts.
    let program = thumb!(
        "
            ldr r0, =0xE000E204
            ldr r1, =0x400D8010
        1:  ldr r2, [r0]
            str r2, [r1]
            b 1b
        "
    );
    let mut mcu = running(Arm, program);
    let run = host_add(&mut mcu, "RUN");
    write(&mut mcu, 0x4010_00E8, 1);
    wait(&mut mcu, Time::from_us(50));
    assert_eq!(read(&mut mcu, 0x400D_8010), 1 << 12);
    mcu.drive(run, Drive::Low);
    wait(&mut mcu, Time::from_us(10));
    mcu.drive(run, Drive::HighZ);
    wait(&mut mcu, Time::from_ms(1));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(read(&mut mcu, 0x400D_8010), 0);
}

/// Section 6.2.3.1: the switched core waits "until both processors enter
/// __wfi()". One that slept and has been reset since runs.
#[test]
fn a_processor_that_is_reset_no_longer_sleeps() {
    // Core 1 sleeps after its first start, and runs after its second.
    let program = thumb!(
        "
            ldr r0, =0xD0000000
            ldr r0, [r0]
            cbz r0, 1f
            ldr r1, =0x400D8010
            ldr r2, [r1]
            adds r2, #1
            str r2, [r1]
            cmp r2, #1
            bne 2f
        1:  wfi
            b 1b
        2:  b 2b
        "
    );
    let mut mcu = running(Arm, program);
    wait(&mut mcu, Time::from_ms(1));
    write(&mut mcu, PSM_FRCE_OFF, PROC1);
    write(&mut mcu, PSM_FRCE_OFF, 0);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, 0x400D_8010), 2);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, STATE), WAITING | 0b1000 << 4);
}

#[test]
fn a_power_down_with_processor_1_in_reset_is_not_modelled() {
    let mut mcu = running(Arm, ARM_SLEEPS);
    write(&mut mcu, PSM_FRCE_OFF, PROC1);
    let refused = mcu.write(STATE, Word, PASSWORD | 0x80);
    let what = "a power-down while processor 1 is held in reset";
    assert_eq!(unmodelled(refused), ("POWMAN".into(), what));
}

// ---- the pads ----

fn gpio0(mcu: &Standalone) -> Level {
    mcu.nets().level(mcu.pad("GPIO0").unwrap())
}

/// Have the SIO drive GPIO0 high.
fn output_high(mcu: &mut Standalone) {
    pin_use(mcu, 0, 5);
    write(mcu, GPIO_OUT_SET, 1);
    write(mcu, GPIO_OE_SET, 1);
    write(mcu, PADS_GPIO0, IE | PDE);
    assert_eq!(gpio0(mcu), Level::High);
}

/// Section 9.7: "all Bank 0 and Bank 1 pads maintain the output state they held
/// immediately before the power down", and after it "until user software starts
/// up and clears the ISO bit". "The input signal from the pad back into the
/// switched core domain is not isolated."
#[test]
fn the_pads_hold_what_they_do_over_a_power_down() {
    let mut mcu = running(Arm, ARM_SLEEPS);
    output_high(&mut mcu);
    let pin = mcu.pad("GPIO0").unwrap();
    let before = mcu.nets().history(pin).len();
    alarm_set(&mut mcu, 20);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(25));
    assert_eq!(mcu.nets().history(pin).len(), before);
    write(&mut mcu, RESETS + CLR, 1 << 6 | 1 << 9);
    // The register is as after reset, and the pad has its input enabled.
    assert_eq!(read(&mut mcu, PADS_GPIO0), 0x116);
    assert_eq!(read(&mut mcu, GPIO_IN) & 1, 1);
    write(&mut mcu, PADS_GPIO0 + CLR, ISO);
    assert_eq!(gpio0(&mcu), Level::Low);
}

/// Section 9.7, for a pin that a peripheral drives: UART0's transmit data is
/// high between characters, and a pin that fell would begin one.
#[test]
fn a_pin_that_follows_a_peripheral_holds_its_level_over_a_power_down() {
    for state in [0b1000, 0b1100] {
        let mut mcu = running(Arm, ARM_SLEEPS);
        write(&mut mcu, RESETS + CLR, 1 << 26);
        // The function is selected while the pad already passes it on.
        pin_use(&mut mcu, 0, 31);
        write(&mut mcu, PADS_GPIO0, IE | PDE);
        write(&mut mcu, GPIO0_CTRL, 2);
        assert_eq!(gpio0(&mcu), Level::High);
        let pin = mcu.pad("GPIO0").unwrap();
        let before = mcu.nets().history(pin).len();
        alarm_set(&mut mcu, 20);
        request(&mut mcu, state);
        wait(&mut mcu, Time::from_ms(10));
        assert!(mcu.chip.held_in_reset());
        wait(&mut mcu, Time::from_ms(15));
        assert!(!mcu.chip.held_in_reset());
        assert_eq!(mcu.nets().history(pin).len(), before, "{state:#b}");
    }
}

// ---- the SRAM ----

/// Table 526: SRAM_STEP is "measured in units of the powman tick period", and
/// table 525: "when clk_pow is running from the fast clock it is divided".
/// Section 6.5.5: the addresses of each half, whose contents are lost.
#[test]
fn a_half_of_the_sram_goes_off_and_comes_back() {
    for (off, [first, last], kept) in
        [(0b10, [SRAM0, SRAM0_LAST], SRAM1), (0b01, [SRAM1, SRAM1_LAST], SRAM0_LAST)]
    {
        let mut mcu = in_rom();
        for addr in [first, last, kept] {
            write(&mut mcu, addr, 0x1234_5678);
        }
        // 8 steps of 3 ticks of 100 cycles each.
        powman(&mut mcu, POW_DELAY, 0x0311);
        powman(&mut mcu, POW_FASTDIV, 100);
        let clock = mcu.chip.clock();
        let takes = clock.time_of_edge(4_800) - clock.time_of_edge(2_400);
        for to in [off, 0] {
            request(&mut mcu, to);
            assert_eq!(read(&mut mcu, STATE), CHANGING | to << 4 | off ^ to);
            wait(&mut mcu, takes - Time::from_us(1));
            assert_eq!(read(&mut mcu, STATE) & CHANGING, CHANGING);
            wait(&mut mcu, Time::from_us(2));
            assert_eq!(read(&mut mcu, STATE), to << 4 | to);
        }
        assert_eq!([first, last, kept].map(|addr| read(&mut mcu, addr)), [0, 0, 0x1234_5678]);
    }
}

/// What an access does to an SRAM without power, the datasheet does not say.
#[test]
fn an_sram_without_power_cannot_be_accessed() {
    const NO_POWER: &str =
        "an access to an SRAM whose power domain is off or changing (STATE of POWMAN)";
    let reads = thumb!(
        "
            ldr r0, =0x40100038
            ldr r1, =0x5AFE0010
            str r1, [r0]
        1:  ldr r1, [r0]
            lsrs r1, #14
            bcs 1b
            ldr r0, =0x20080000
            ldr r0, [r0]
            b .
        "
    );
    let jumps = thumb!(
        "
            ldr r0, =0x40100038
            ldr r1, =0x5AFE0010
            str r1, [r0]
            ldr r0, =0x20040001
            bx r0
        "
    );
    for elf in [reads, jumps] {
        let mut mcu = chip(Arm);
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        let stopped = format!("{:?}", fault(mcu.run(100_000)));
        assert!(stopped.contains(NO_POWER), "{stopped}");
    }

    // A word from the other half to the one that is off, by the DMA.
    let mut mcu = in_rom();
    write(&mut mcu, RESETS + CLR, 1 << 2);
    request(&mut mcu, 0b10);
    wait(&mut mcu, Time::from_ms(5));
    write(&mut mcu, DMA, SRAM1);
    write(&mut mcu, DMA + 4, SRAM0);
    write(&mut mcu, DMA + 8, 1);
    write(&mut mcu, DMA + 0xC, 0x3F << 17 | 2 << 2 | 1);
    let until = mcu.now() + Time::from_us(10);
    let stopped = format!("{:?}", fault(mcu.advance_to(until)));
    assert!(stopped.contains(NO_POWER), "{stopped}");
}

/// Table 523: HW_PWRUP_SRAM0 and HW_PWRUP_SRAM1 have a half come back with the
/// switched core if clear, and not change if set.
#[test]
fn a_half_of_the_sram_comes_back_with_the_switched_core_if_configured() {
    for (off, seq_cfg, after) in [
        (0b1011, 0, 0),
        (0b1011, HW_PWRUP_SRAM0, 0b10),
        (0b1011, HW_PWRUP_SRAM1, 0b01),
        (0b1011, HW_PWRUP_SRAM0 | HW_PWRUP_SRAM1, 0b11),
        (0b1001, HW_PWRUP_SRAM0, 0),
        (0b1111, HW_PWRUP_SRAM1, 0b01),
    ] {
        let mut mcu = in_rom();
        powman(&mut mcu, SEQ_CFG, 0x11F0 | seq_cfg);
        alarm_set(&mut mcu, 20);
        request(&mut mcu, off);
        wait(&mut mcu, Time::from_us(20_500));
        assert!(!mcu.chip.held_in_reset());
        let changing = read(&mut mcu, STATE);
        let srams = off & 0b11;
        let expected = if srams == after { 0 } else { CHANGING } | after << 4 | srams;
        assert_eq!(changing, expected, "{off:#b} {seq_cfg}");
        wait(&mut mcu, Time::from_ms(5));
        assert_eq!(read(&mut mcu, STATE), after << 4 | after, "{off:#b} {seq_cfg}");
    }
}

/// Section 6.2.3.2: "The wakeups are not enabled until the power sequencer
/// completes the power down operation", which a half of the SRAM that goes off
/// with the switched core is part of. One that is off already takes no time.
#[test]
fn a_wake_up_waits_for_the_sram_to_go_off() {
    for (before, waits) in [(0, true), (0b01, false)] {
        let mut mcu = in_rom();
        request(&mut mcu, before);
        wait(&mut mcu, Time::from_ms(5));
        // 8 steps of 255 ticks, of 250 cycles of 11 MHz each, are 46 ms.
        powman(&mut mcu, POW_DELAY, 0xFF11);
        powman(&mut mcu, POW_FASTDIV, 250);
        powman(&mut mcu, SEQ_CFG, 0x11F0 | HW_PWRUP_SRAM0 | HW_PWRUP_SRAM1);
        alarm_set(&mut mcu, 20);
        request(&mut mcu, 0b1001);
        wait(&mut mcu, Time::from_ms(40));
        assert_eq!(mcu.chip.held_in_reset(), waits);
        wait(&mut mcu, Time::from_ms(30));
        assert!(!mcu.chip.held_in_reset());
    }
}

// ---- STATE and the sequencer ----

/// Table 508, and section 6.2.3.1: "If the requested state is invalid,
/// STATE.BAD_SW_REQ is set and no further action is taken". The description of
/// STATE says that the power-ups it asks for are done all the same.
#[test]
fn a_request_has_to_be_a_valid_transition() {
    let valid: [&[u32]; 4] = [
        &[0, 1, 2, 3, 8, 9, 10, 11, 12, 13, 14, 15],
        &[0, 1, 3, 9, 11, 13, 15],
        &[0, 2, 3, 10, 11, 14, 15],
        &[0, 1, 2, 3, 11, 15],
    ];
    for (from, valid) in (0..).zip(valid) {
        for to in 0..16 {
            let mut mcu = in_rom();
            request(&mut mcu, from);
            wait(&mut mcu, Time::from_ms(5));
            request(&mut mcu, to);
            let state = read(&mut mcu, STATE);
            let moves = if to == from { 0 } else { CHANGING };
            let flags = if valid.contains(&to) { moves } else { BAD_SW_REQ };
            assert_eq!(state, flags | to << 4 | from, "{from} to {to}");
            if flags == BAD_SW_REQ {
                wait(&mut mcu, Time::from_ms(5));
                assert_eq!(current(&mut mcu), from);
                request(&mut mcu, from);
                assert_eq!(read(&mut mcu, STATE), from << 4 | from);
            }
        }
    }
}

/// Section 6.2.3.1: "If there is a pending power up request, STATE.REQ_IGNORED
/// is set and no further action is taken". Tables 524 and 556: that is an
/// interrupt, and a write of 1 to the flag ends it. Table 549: the request goes
/// with ALARM_ENAB.
#[test]
fn a_pending_wake_has_a_request_ignored() {
    let mut mcu = in_rom();
    alarm_set(&mut mcu, 2);
    wait(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 1 << 6);
    request(&mut mcu, 0b1000);
    assert_eq!(read(&mut mcu, STATE), REQ_IGNORED);
    assert_eq!(read(&mut mcu, INTR), 1 << 2 | 1 << 1);
    powman(&mut mcu, STATE + CLR, REQ_IGNORED);
    assert_eq!([STATE, INTR].map(|addr| read(&mut mcu, addr)), [0, 1 << 1]);
    powman(&mut mcu, TIMER + CLR, ALARM_ENAB);
    assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 0);
    request(&mut mcu, 0b1000);
    assert_eq!(read(&mut mcu, STATE), CHANGING | 0x80);

    // Without PWRUP_ON_ALARM the alarm is none.
    let mut mcu = in_rom();
    alarm_set(&mut mcu, 2);
    powman(&mut mcu, TIMER + CLR, PWRUP_ON_ALARM);
    wait(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, TIMER) & ALARM, ALARM);
    assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 0);
}

/// Section 6.2.3.1: "If a hardware power up request is received while in the
/// WAITING state, the transition requested via STATE.REQ will be halted", and
/// both flags are set. That "can also raise an interrupt".
#[test]
fn a_wake_while_the_processors_run_halts_the_power_down() {
    let mut mcu = running(Arm, ARM_RUNS);
    powman(&mut mcu, INTE, 1 << 3);
    alarm_set(&mut mcu, 2);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(3));
    assert_eq!(read(&mut mcu, STATE), PWRUP_WHILE_WAITING | REQ_IGNORED);
    assert_eq!(read(&mut mcu, INTR), 1 << 3 | 1 << 2 | 1 << 1);
    assert_eq!(read(&mut mcu, INTS), 1 << 3);
}

/// Table 524: "POWMAN register writes are ignored until the transition
/// completes".
#[test]
fn writes_are_ignored_while_the_state_changes() {
    let mut mcu = in_rom();
    request(&mut mcu, 0b01);
    powman(&mut mcu, POW_DELAY, 0);
    write(&mut mcu, SCRATCH0, 5);
    request(&mut mcu, 0);
    assert_eq!(read(&mut mcu, STATE), CHANGING | 0b01 << 4);
    wait(&mut mcu, Time::from_ms(5));
    assert_eq!([STATE, POW_DELAY, SCRATCH0].map(|addr| read(&mut mcu, addr)), [0x11, 0x2011, 0]);
}

/// Tables 523, 525, 526 and 551: what can be written, and that the sequencer's
/// clock follows USE_FAST_POWCK, and the brown-out detector USE_BOD_HP, as the
/// switched core comes back.
#[test]
fn the_sequencers_registers_hold_what_is_written() {
    let mut mcu = in_rom();
    for (addr, value, reads) in [
        (SEQ_CFG, 0xFFFF, 0x11F3 | USING_FAST_POWCK),
        (POW_FASTDIV, 0xFFFF, 0x7FF),
        (POW_DELAY, 0x1234, 0x1234),
        (DBG_PWRCFG, 0xFFFF, 1),
        (SEQ_CFG, 0x0160, 0x0160 | USING_FAST_POWCK),
    ] {
        powman(&mut mcu, addr, value);
        assert_eq!(read(&mut mcu, addr), reads, "{addr:#x}");
    }
    alarm_set(&mut mcu, 20);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(25));
    assert_eq!(read(&mut mcu, SEQ_CFG), 0x0160 | USING_BOD_LP);
    for (addr, value, what) in [
        (SEQ_CFG, 0x11D0, "a power-up that leaves the regulator in its low-power mode (SEQ_CFG)"),
        (POW_FASTDIV, 0, "a POW_FASTDIV of 0"),
    ] {
        let refused = in_rom().write(addr, Word, PASSWORD | value);
        assert_eq!(unmodelled(refused), ("POWMAN".into(), what));
    }
}

// ---- the pins ----

/// Table 545 and section 6.2.3: a pin wakes the chip by its level or its edge,
/// high and rising or low and falling. Table 550: bit 1 of LAST_SWCORE_PWRUP is
/// PWRUP0, and bit 2 is PWRUP1.
#[test]
fn a_pin_wakes_the_cores_by_its_level_or_its_edge() {
    for (pwrup, bit) in [(PWRUP0, 1), (PWRUP1, 2)] {
        for (config, idle, wakes) in [
            (HIGH_RISING, Drive::Low, Drive::High),
            (0, Drive::High, Drive::Low),
            (EDGE | HIGH_RISING, Drive::Low, Drive::High),
            (EDGE, Drive::High, Drive::Low),
        ] {
            let mut mcu = in_rom();
            let host = input(&mut mcu, 7);
            mcu.drive(host, idle);
            wait(&mut mcu, Time::from_us(5));
            powman(&mut mcu, pwrup, 7 | ENABLE | config);
            request(&mut mcu, 0b1000);
            wait(&mut mcu, Time::from_ms(50));
            assert!(mcu.chip.held_in_reset(), "{config:#x}");
            // A pulse is enough.
            mcu.drive(host, wakes);
            wait(&mut mcu, Time::from_ns(20));
            mcu.drive(host, idle);
            wait(&mut mcu, periods(1) - Time::from_us(1));
            assert!(mcu.chip.held_in_reset(), "{config:#x}");
            wait(&mut mcu, Time::from_us(2));
            assert!(!mcu.chip.held_in_reset(), "{config:#x}");
            assert_eq!(read(&mut mcu, LAST_SWCORE_PWRUP), 1 << bit);
            assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 1 << bit);
            let raw = if idle == Drive::High { RAW_STATUS } else { 0 };
            assert_eq!(read(&mut mcu, pwrup), 7 | ENABLE | config | STATUS | raw);
        }
    }
}

/// Section 6.2.3.2: "The wakeups are not enabled until the power sequencer
/// completes the power down operation". A level that is there then wakes the
/// chip, and an edge that came before does not.
#[test]
fn a_pin_wakes_the_cores_only_once_they_are_down() {
    for (config, wakes) in [(HIGH_RISING, true), (EDGE | HIGH_RISING, false)] {
        let mut mcu = in_rom();
        let host = input(&mut mcu, 7);
        mcu.drive(host, Drive::Low);
        wait(&mut mcu, Time::from_us(5));
        powman(&mut mcu, PWRUP0, 7 | ENABLE | config);
        request(&mut mcu, 0b1000);
        wait(&mut mcu, Time::from_us(100));
        mcu.drive(host, Drive::High);
        wait(&mut mcu, periods(2) - Time::from_us(105));
        assert!(mcu.chip.held_in_reset());
        wait(&mut mcu, Time::from_us(10));
        assert_eq!(mcu.chip.held_in_reset(), !wakes);
    }
}

/// Table 545: clearing ENABLE clears "a pending wakeup event", but "if using
/// edge detect a latched edge needs to be cleared by writing 1 to the status
/// register also".
#[test]
fn a_latched_edge_needs_two_writes_to_go() {
    let mut mcu = in_rom();
    let host = input(&mut mcu, 7);
    mcu.drive(host, Drive::Low);
    wait(&mut mcu, Time::from_us(5));
    powman(&mut mcu, PWRUP0, 7 | ENABLE | EDGE | HIGH_RISING);
    request(&mut mcu, 0b1000);
    wait(&mut mcu, Time::from_ms(1));
    mcu.drive(host, Drive::High);
    wait(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 1 << 1);
    request(&mut mcu, 0b1000);
    assert_eq!(read(&mut mcu, STATE), REQ_IGNORED);
    powman(&mut mcu, PWRUP0 + CLR, ENABLE);
    assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 0);
    powman(&mut mcu, PWRUP0 + SET, ENABLE);
    assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 1 << 1);
    powman(&mut mcu, PWRUP0 + CLR, ENABLE);
    powman(&mut mcu, PWRUP0 + CLR, STATUS);
    powman(&mut mcu, PWRUP0 + SET, ENABLE);
    assert_eq!(read(&mut mcu, CURRENT_PWRUP_REQ), 0);
}

/// Table 545 and the list of the registers: source 47 is GPIO47, and sources 48
/// to 53 are SS, SD0 to SD3 and SCLK of the QSPI bank. "An invalid selection
/// will be ignored".
#[test]
fn a_wake_up_has_any_pin_as_its_source() {
    let qspi = ["QSPI_SS", "QSPI_SD0", "QSPI_SD1", "QSPI_SD2", "QSPI_SD3", "QSPI_SCLK"];
    for (source, pin) in (48..).zip(qspi) {
        let mut mcu = in_rom();
        let host = host_add(&mut mcu, pin);
        // After reset the pad pulls the pin to its idle level.
        let high = mcu.nets().level(mcu.pad(pin).unwrap()) == Level::High;
        let (direction, drive) = if high { (0, Drive::Low) } else { (HIGH_RISING, Drive::High) };
        powman(&mut mcu, PWRUP0, source | ENABLE | direction);
        request(&mut mcu, 0b1000);
        wait(&mut mcu, Time::from_ms(5));
        assert!(mcu.chip.held_in_reset(), "{pin}");
        mcu.drive(host, drive);
        wait(&mut mcu, Time::from_ms(1));
        assert!(!mcu.chip.held_in_reset(), "{pin}");
    }
    // The RP2350A has no GPIO40, and nothing has a source 63.
    for source in [40, 63] {
        let mut mcu = in_rom();
        powman(&mut mcu, PWRUP0, source | ENABLE);
        request(&mut mcu, 0b1000);
        wait(&mut mcu, Time::from_ms(5));
        assert!(mcu.chip.held_in_reset());
    }
}

#[test]
fn a_wake_up_from_a_pin_that_is_no_input_is_not_modelled() {
    let mut mcu = in_rom();
    powman(&mut mcu, PWRUP0, 7 | ENABLE);
    let refused = mcu.write(STATE, Word, PASSWORD | 0x80);
    let what = "a wake-up from a pin whose pad has its input disabled";
    assert_eq!(unmodelled(refused), ("POWMAN".into(), what));
}
