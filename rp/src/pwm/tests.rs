mod clock;

use microsim_arm::mcu::{Mcu, Standalone};
use microsim_arm::scs::exception::IRQ0;
use microsim_core::peripheral::Size;
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use crate::tests::{config, in_u1, release, rom_with};

const PWM: u32 = 0x4005_0000;
const IO_BANK0: u32 = 0x4001_4000;
const RESETS: u32 = 0x4000_C000;

const CSR: u32 = 0x00;
const DIV: u32 = 0x04;
const CTR: u32 = 0x08;
const CC: u32 = 0x0C;
const TOP: u32 = 0x10;
const EN: u32 = 0xA0;
const INTR: u32 = 0xA4;
const INTE: u32 = 0xA8;
const INTF: u32 = 0xAC;
const INTS: u32 = 0xB0;

// CSR (table 538).
const CSR_EN: u32 = 1 << 0;
const PH_CORRECT: u32 = 1 << 1;
const A_INV: u32 = 1 << 2;
const B_INV: u32 = 1 << 3;
const PH_RET: u32 = 1 << 6;
const PH_ADV: u32 = 1 << 7;

/// PWM's function number in IO_BANK0 (table 280).
const FUNCSEL_PWM: u32 = 4;
/// PWM_IRQ_WRAP (table 81).
const IRQ_WRAP: u32 = 4;

/// A chip whose ROM loops, so that time passes, with IO_BANK0, the user bank's
/// pads and the PWM out of reset, and PWM as the function of GPIO0 to GPIO3, A
/// and B of slices 0 and 1.
fn chip() -> Standalone {
    // nop, and a branch back to it.
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let mut chip = Standalone::new(config(&rom)).unwrap();
    for name in ["IO_BANK0", "PADS_BANK0", "PWM"] {
        release(&mut chip, name);
    }
    for pin in 0..4 {
        function(&mut chip, pin, FUNCSEL_PWM);
    }
    chip
}

/// Give GPIO `pin` the function `function` (table 286).
fn function(chip: &mut Standalone, pin: u32, function: u32) {
    chip.write(IO_BANK0 + 4 + 8 * pin, Size::Word, function).unwrap();
}

/// The address of register `register` of slice `slice`, 0x14 bytes apart (table
/// 537).
fn slice(slice: u32, register: u32) -> u32 {
    PWM + 0x14 * slice + register
}

fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

fn read(chip: &mut Standalone, address: u32) -> u32 {
    chip.read(address, Size::Word).unwrap()
}

/// Set slice `index` up as the example of section 4.5.2.1 does: TOP, the
/// compare values `a` and `b`, and then `csr`, with EN. Returns the cycle of
/// the write of CSR.
fn start(chip: &mut Standalone, index: u32, top: u32, a: u32, b: u32, csr: u32) -> u64 {
    write(chip, slice(index, TOP), top);
    write(chip, slice(index, CC), b << 16 | a);
    let cycle = chip.cycles();
    write(chip, slice(index, CSR), csr | CSR_EN);
    cycle
}

/// Run the chip until the edge `cycle`.
fn run_to(chip: &mut Standalone, cycle: u64) {
    let time = chip.time_of_cycle(cycle);
    chip.advance_to(time).unwrap();
}

/// GPIO `pin` at each edge of `cycles` from `from` on: H or L.
fn wave(chip: &Standalone, pin: u32, from: u64, cycles: u64) -> String {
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

/// Run until `cycles` after `from`, and give GPIO `pin` from there.
fn wave_run(chip: &mut Standalone, pin: u32, from: u64, cycles: u64) -> String {
    run_to(chip, from + cycles + 1);
    wave(chip, pin, from, cycles)
}

fn unmodelled(what: &'static str) -> Fault {
    let fault = PeripheralFault::Unmodelled { what };
    in_u1(ComponentFault::Peripheral { peripheral: "PWM".into(), fault })
}

/// The registers after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 538 to 547: CSR, CTR, CC, EN and
/// the interrupt registers reset to 0, DIV to 0x10, a divisor of 1, and TOP to
/// 0xffff.
#[test]
fn after_reset_the_registers_have_their_reset_values() {
    let mut chip = chip();
    for index in 0..8 {
        let registers =
            [CSR, DIV, CTR, CC, TOP].map(|register| read(&mut chip, slice(index, register)));
        assert_eq!(registers, [0, 0x10, 0, 0, 0xFFFF], "slice {index}");
    }
    let registers = [EN, INTR, INTE, INTF, INTS].map(|register| read(&mut chip, PWM + register));
    assert_eq!(registers, [0; 5]);
}

/// The example of section 4.5.2.1: a period of 4 cycles, with A high for 1 and
/// B for 3, their rising edges aligned.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.1, figure 106: "The slice
/// counts repeatedly from 0 to 3, which is configured as the TOP value. The
/// output waves therefore have a period of 4. Output A is high for 1 cycle in 4
/// [...] Output B is high for 3 cycles in every 4. Note the rising edges of A
/// and B are always aligned." Table 536: GPIO0 is A of slice 0, and GPIO1 B.
#[test]
fn a_slice_counts_to_top_and_compares_each_output() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 3, 1, 3, 0);
    assert_eq!(wave_run(&mut chip, 0, at, 12), "HLLLHLLLHLLL");
    assert_eq!(wave(&chip, 1, at, 12), "HHHLHHHLHHHL");
}

/// A compare value of 0 holds the output low, and one of TOP + 1 high, without
/// a glitch.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.2: "A CC value of 0 will
/// produce a 0% output, i.e. the output signal is always low. A CC value of
/// TOP + 1 [...] will produce a 100% output", and figure 108: "Glitch-free 0%
/// duty cycle output".
#[test]
fn compare_values_of_0_and_top_plus_1_hold_the_outputs() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 3, 0, 4, 0);
    assert_eq!(wave_run(&mut chip, 0, at, 12), "LLLLLLLLLLLL");
    assert_eq!(wave(&chip, 1, at, 12), "HHHHHHHHHHHH");
}

/// In phase-correct mode the counter counts back down from TOP, which halves
/// the frequency and centres the pulse.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.1: "the counter starts to
/// count downward after reaching TOP, until it reaches 0 again", and "The
/// output frequency is halved". Section 4.5.2.3: the copies are taken "on the 0
/// to 0 count transition". Section 4.5.2.6: the period is "(TOP + 1) ×
/// (CSR_PH_CORRECT + 1)" counts. So the counter goes 0, 1, 2, 3, 3, 2, 1, 0.
#[test]
fn in_phase_correct_mode_the_counter_counts_back_down() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 3, 1, 3, PH_CORRECT);
    assert_eq!(wave_run(&mut chip, 0, at, 16), "HLLLLLLHHLLLLLLH");
    assert_eq!(wave(&chip, 1, at, 16), "HHHLLHHHHHHLLHHH");
}

/// The divider slows the counter: an INT of 3 has each count last 3 cycles.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.4, figure 112: "The
/// counter only counts on cycles where this signal is high", with DIV_INT 3.
/// Table 539: INT is in bits 11 to 4.
#[test]
fn the_divider_has_each_count_last_int_cycles() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 3 << 4);
    let at = start(&mut chip, 0, 3, 1, 3, 0);
    assert_eq!(wave_run(&mut chip, 0, at, 24), "HHHLLLLLLLLLHHHLLLLLLLLL");
}

/// A fractional divisor spaces the counts unevenly, to the right rate on
/// average.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.4: "Fractional division
/// achieves an average fractional counting rate by spacing some enable pulses
/// further apart than others", with DIV_INT 2 and DIV_FRAC 5 in figure 112.
/// Section 4.5.2.6: "period = (TOP + 1) × (CSR_PH_CORRECT + 1) × (DIV_INT +
/// DIV_FRAC / 16)", 10 cycles for a TOP of 3 at 2.5.
#[test]
fn a_fractional_divisor_gives_the_average_rate() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 2 << 4 | 8);
    let at = start(&mut chip, 0, 3, 2, 3, 0);
    let wave = wave_run(&mut chip, 0, at, 40);
    assert_eq!(wave[..10], wave[10..20]);
    assert_eq!(wave[..20], wave[20..]);
    assert_eq!(wave.matches('H').count(), 20);
    assert_ne!(wave[..10], wave[5..15]);
}

/// The period is (TOP + 1) × (CSR_PH_CORRECT + 1) × the divisor.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.6: "period = (TOP + 1) ×
/// (CSR_PH_CORRECT +
/// 1) × (DIV_INT + DIV_FRAC / 16)": 5 × 2 × 2 = 20 cycles.
#[test]
fn the_period_follows_top_phase_correct_and_the_divisor() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 2 << 4);
    let at = start(&mut chip, 0, 4, 1, 0, PH_CORRECT);
    let wave = wave_run(&mut chip, 0, at, 60);
    assert_eq!(wave[..20], wave[20..40]);
    assert_eq!(wave[..20], wave[40..]);
    assert_eq!(&wave[..20], "HHLLLLLLLLLLLLLLLLHH");
}

/// An INT of 0 divides by 256.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.5: "At maximum division
/// (writing 0 to DIV_INT), the counter will only advance once per 256 high
/// input cycles".
#[test]
fn an_int_of_0_divides_by_256() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 0);
    let at = start(&mut chip, 0, 1, 1, 0, 0);
    let wave = wave_run(&mut chip, 0, at, 512);
    assert_eq!(wave, "H".repeat(256) + &"L".repeat(256));
}

/// A compare value written while the slice runs takes effect at the next wrap.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.3: "Software can modify
/// its copy of the register at will, but the changes are not captured by the
/// PWM output until the next wrap". Figure 111 has CC_A latched at each wrap.
#[test]
fn a_compare_value_written_while_running_waits_for_the_wrap() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 7, 1, 0, 0);
    run_to(&mut chip, at + 3);
    write(&mut chip, slice(0, CC), 6);
    assert_eq!(read(&mut chip, slice(0, CC)), 6);
    assert_eq!(wave_run(&mut chip, 0, at, 16), "HLLLLLLLHHHHHHLL");
}

/// TOP written while the slice runs takes effect at the next wrap.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.3: "each slice has two
/// copies of the CC and TOP registers: one copy which software can modify, and
/// another, internal copy which is updated from the first register at the
/// instant the counter wraps".
#[test]
fn top_written_while_running_waits_for_the_wrap() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 3, 1, 0, 0);
    run_to(&mut chip, at + 2);
    write(&mut chip, slice(0, TOP), 1);
    assert_eq!(wave_run(&mut chip, 0, at, 10), "HLLLHLHLHL");
}

/// In phase-correct mode the copies are taken where the counter turns at 0, not
/// at TOP.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.3: "In phase-correct mode
/// (CSR_PH_CORRECT is 1), the latched copies are updated on the 0 to 0 count
/// transition".
#[test]
fn in_phase_correct_mode_the_copies_are_taken_at_0() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 3, 1, 0, PH_CORRECT);
    run_to(&mut chip, at + 2);
    write(&mut chip, slice(0, CC), 4);
    assert_eq!(wave_run(&mut chip, 0, at, 16), "HLLLLLLHHHHHHHHH");
}

/// Compare values written while the slice is disabled take effect at once.
// The datasheet does not say. Its example in section 4.5.2.1 writes the compare values and then
// enables the slice, and figure 106 has them from the first period.
#[test]
fn a_compare_value_written_while_disabled_takes_effect_at_once() {
    let mut chip = chip();
    run_to(&mut chip, 10);
    let at = chip.cycles();
    write(&mut chip, slice(0, CC), 1);
    run_to(&mut chip, at + 4);
    assert_eq!(wave(&chip, 0, at - 1, 3), "LHH");
}

/// A_INV and B_INV invert the outputs.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 538: "B_INV: Invert output B",
/// "A_INV: Invert output A".
#[test]
fn a_inv_and_b_inv_invert_the_outputs() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 3, 1, 3, A_INV | B_INV);
    assert_eq!(wave_run(&mut chip, 0, at, 8), "LHHHLHHH");
    assert_eq!(wave(&chip, 1, at, 8), "LLLHLLLH");
}

/// A disabled slice holds its counter, and its outputs where they are.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 538: "EN: Enable the PWM channel".
/// Section 4.5.2.5: "each slice's counter is free-running, and will count
/// continuously whenever the slice is enabled".
#[test]
fn a_disabled_slice_holds_its_counter() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 7, 4, 0, 0);
    run_to(&mut chip, at + 5);
    write(&mut chip, slice(0, CSR), 0);
    let held = read(&mut chip, slice(0, CTR));
    run_to(&mut chip, at + 30);
    assert_eq!(read(&mut chip, slice(0, CTR)), held);
    assert_eq!(wave(&chip, 0, at + 10, 20), "L".repeat(20));
}

/// CTR reads the counter as it counts, and a write sets it.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 540: CTR, "Direct access to the
/// PWM counter".
#[test]
fn ctr_reads_and_sets_the_counter() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 4 << 4);
    let at = start(&mut chip, 0, 0xFFFF, 0, 0, 0);
    run_to(&mut chip, at + 40);
    assert_eq!(read(&mut chip, slice(0, CTR)), 10);
    write(&mut chip, slice(0, CTR), 1000);
    let at = chip.cycles();
    run_to(&mut chip, at + 8);
    assert_eq!(read(&mut chip, slice(0, CTR)), 1002);
}

/// EN starts slices together, in lockstep, and reads each slice's EN.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.8: "The global enable
/// register EN contains an alias of the CSR_EN flag for each slice, and allows
/// multiple slices to be started and stopped simultaneously. If two slices with
/// the same output frequency are started at the same time, they will run in
/// perfect lockstep". Table 536: GPIO2 is A of slice 1.
#[test]
fn en_starts_slices_in_lockstep() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 3 << 4 | 4);
    write(&mut chip, slice(1, DIV), 3 << 4 | 4);
    for index in 0..2 {
        write(&mut chip, slice(index, TOP), 9);
        write(&mut chip, slice(index, CC), 3);
    }
    let later = chip.cycles() + 7;
    run_to(&mut chip, later);
    let at = chip.cycles();
    write(&mut chip, PWM + EN, 0b11);
    assert_eq!(read(&mut chip, slice(1, CSR)), CSR_EN);
    assert_eq!(read(&mut chip, PWM + EN), 0b11);
    let a = wave_run(&mut chip, 0, at, 200);
    assert_eq!(wave(&chip, 2, at, 200), a);
    assert!(a.contains("HL") && a.contains("LH"));
}

/// A pin of GPIO16 to GPIO29 has the same output as the pin 16 below it.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 536 and section 4.5.2: "This
/// repeats for GPIO16 to GPIO29. GPIO16 is PWM0 A", and "The same PWM output
/// can be selected on two GPIO pins; the same signal will appear on each GPIO".
#[test]
fn gpio16_has_the_same_output_as_gpio0() {
    let mut chip = chip();
    function(&mut chip, 16, FUNCSEL_PWM);
    let at = start(&mut chip, 0, 3, 1, 3, 0);
    let a = wave_run(&mut chip, 0, at, 12);
    assert_eq!(wave(&chip, 16, at, 12), a);
}

/// Each wrap sets the slice's bit in INTR, which requests the interrupt while
/// enabled in INTE, until a write of 1 clears it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.7: "A slice generates an
/// interrupt request each time its counter wraps [...] This sets the flag
/// corresponding to this slice in the raw interrupt status register, INTR. If
/// this slice's interrupt is enabled in INTE, then this flag will cause the PWM
/// block's IRQ to be asserted, and the flag will also appear in the masked
/// interrupt status register INTS. Flags are cleared by writing a mask back to
/// INTR." Table 81: PWM_IRQ_WRAP is interrupt 4.
#[test]
fn a_wrap_raises_the_slices_interrupt() {
    let mut chip = chip();
    write(&mut chip, PWM + INTE, 0b10);
    let at = start(&mut chip, 1, 9, 0, 0, 0);
    start(&mut chip, 0, 99, 0, 0, 0);
    run_to(&mut chip, at + 9);
    assert_eq!(read(&mut chip, PWM + INTR), 0);
    run_to(&mut chip, at + 12);
    assert_eq!(read(&mut chip, PWM + INTR), 0b10);
    assert_eq!(read(&mut chip, PWM + INTS), 0b10);
    run_to(&mut chip, at + 20);
    assert!(chip.cpu.scs.is_pending(IRQ0 + IRQ_WRAP));
    run_to(&mut chip, at + 105);
    assert_eq!(read(&mut chip, PWM + INTR), 0b11);
    assert_eq!(read(&mut chip, PWM + INTS), 0b10);
    write(&mut chip, PWM + INTR, 0b10);
    assert_eq!(read(&mut chip, PWM + INTR), 0b01);
    assert_eq!(read(&mut chip, PWM + INTS), 0);
}

/// The atomic clear of INTR clears the slices it names, and no others.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.1.2: "Addr + 0x3000 : atomic
/// bitmask clear on write". Section 4.5.2.7, as above.
#[test]
fn an_atomic_clear_clears_the_slices_it_names() {
    let mut chip = chip();
    start(&mut chip, 0, 9, 0, 0, 0);
    let at = start(&mut chip, 1, 9, 0, 0, 0);
    run_to(&mut chip, at + 12);
    assert_eq!(read(&mut chip, PWM + INTR), 0b11);
    write(&mut chip, PWM + EN, 0);
    write(&mut chip, PWM + INTR + 0x3000, 0b10);
    assert_eq!(read(&mut chip, PWM + INTR), 0b01);
}

/// The interrupt is requested from the edge after the wrap.
// The datasheet does not say. The model raises it as the timer's alarms are.
#[test]
fn the_interrupt_follows_the_wrap_by_an_edge() {
    let mut chip = chip();
    write(&mut chip, PWM + INTE, 0b1);
    let at = start(&mut chip, 0, 9, 0, 0, 0);
    run_to(&mut chip, at + 10);
    let lines =
        [at + 10, at + 11].map(|cycle| chip.chip.io.interrupts(cycle).low() >> IRQ_WRAP & 1);
    assert_eq!(lines, [0, 1]);
}

/// INTF forces the interrupt without a wrap.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 546: INTF is the "Interrupt
/// Force". Table 547: INTS is the status "after masking & forcing".
#[test]
fn intf_forces_the_interrupt() {
    let mut chip = chip();
    write(&mut chip, PWM + INTF, 0b100);
    assert_eq!(read(&mut chip, PWM + INTS), 0b100);
    assert_eq!(read(&mut chip, PWM + INTR), 0);
    let later = chip.cycles() + 10;
    run_to(&mut chip, later);
    assert!(chip.cpu.scs.is_pending(IRQ0 + IRQ_WRAP));
}

/// RESETS puts the slices back as after reset, with the outputs low.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 203: PWM is bit 14 of RESET.
#[test]
fn a_reset_drives_the_outputs_low() {
    let mut chip = chip();
    let at = start(&mut chip, 0, 3, 4, 0, 0);
    run_to(&mut chip, at + 4);
    assert_eq!(wave(&chip, 0, at + 2, 1), "H");
    write(&mut chip, RESETS + 0x2000, 1 << 14);
    let reset = chip.cycles();
    release(&mut chip, "PWM");
    run_to(&mut chip, reset + 10);
    assert_eq!(wave(&chip, 0, reset + 2, 8), "L".repeat(8));
    assert_eq!(read(&mut chip, slice(0, CSR)), 0);
    assert_eq!(read(&mut chip, slice(0, TOP)), 0xFFFF);
}

/// A chip as [`chip`] gives, with a host on the board that drives GPIO3, B of
/// slice 1, low to begin with.
fn chip_with_host() -> (Standalone, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let wire = sim.net_add("HOST");
    let host =
        sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
    sim.drive(host, Drive::Low);
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let config = config(&rom);
    let id = Mcu::builder("U1", config).pad("GPIO3", wire).rails(rails).build(&mut sim).unwrap();
    let mut chip = Standalone { sim, id, rails };
    for name in ["IO_BANK0", "PADS_BANK0", "PWM"] {
        release(&mut chip, name);
    }
    for pin in 0..4 {
        function(&mut chip, pin, FUNCSEL_PWM);
    }
    (chip, host)
}

/// Have the host drive GPIO3 high from the edge `from` to the edge `to`.
fn pulse(chip: &mut Standalone, host: DriverId, from: u64, to: u64) {
    let (high, low) = (chip.time_of_cycle(from), chip.time_of_cycle(to));
    chip.driver_schedule(host, Drive::High, high);
    chip.driver_schedule(host, Drive::Low, low);
}

/// Set slice 1 up to count its B input in mode `divmode`, from 0 up to 0xffff,
/// at a divisor of `int`.
fn count_b(chip: &mut Standalone, divmode: u32, int: u32) {
    write(chip, slice(1, DIV), int << 4);
    write(chip, slice(1, CSR), divmode << 4 | CSR_EN);
}

/// In level-sensitive mode the divider counts the cycles in which the B pin is
/// high, here once in 4.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 538: DIVMODE 1, "Fractional
/// divider operation is gated by the PWM B pin". Section 4.5.2.5: "Count
/// continuously when a high level is detected on the B pin", and the example
/// `measure_duty_cycle` counts "once for every 100 cycles the PWM B
/// input is high".
#[test]
fn in_level_mode_the_divider_counts_cycles_with_b_high() {
    let (mut chip, host) = chip_with_host();
    count_b(&mut chip, 1, 4);
    let at = chip.cycles();
    pulse(&mut chip, host, at + 10, at + 50);
    pulse(&mut chip, host, at + 100, at + 120);
    run_to(&mut chip, at + 200);
    assert_eq!(read(&mut chip, slice(1, CTR)), 15);
}

/// In the edge-sensitive modes the counter counts the rising or the falling
/// edges of the B pin.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 538: DIVMODE 2, "Counter advances
/// with each rising edge of the PWM B pin", and 3, "with each falling edge".
/// Section 4.5.2.5: "the low period and high period of the measured signal must
/// both be strictly greater than the system clock period".
#[test]
fn in_edge_modes_the_counter_counts_the_b_pins_edges() {
    for divmode in [2, 3] {
        let (mut chip, host) = chip_with_host();
        count_b(&mut chip, divmode, 1);
        let at = chip.cycles();
        for pulse_at in (0..5).map(|index| at + 10 + 6 * index) {
            pulse(&mut chip, host, pulse_at, pulse_at + 3);
        }
        run_to(&mut chip, at + 25);
        let counted = read(&mut chip, slice(1, CTR));
        run_to(&mut chip, at + 100);
        assert_eq!(read(&mut chip, slice(1, CTR)), 5, "DIVMODE {divmode}");
        assert_eq!(counted, if divmode == 2 { 3 } else { 2 }, "DIVMODE {divmode}");
    }
}

/// The divider divides the edges too.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.5: "The clock divider is
/// still operational in level-sensitive and edge-sensitive mode [...] once per
/// 256 edges in edge-sensitive mode".
#[test]
fn the_divider_divides_the_edges() {
    let (mut chip, host) = chip_with_host();
    count_b(&mut chip, 2, 3);
    let at = chip.cycles();
    for pulse_at in (0..10).map(|index| at + 10 + 6 * index) {
        pulse(&mut chip, host, pulse_at, pulse_at + 3);
    }
    run_to(&mut chip, at + 100);
    assert_eq!(read(&mut chip, slice(1, CTR)), 3);
}

/// With the B pin an input, the slice does not drive it, and output A goes on.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.5: "In free-running mode,
/// the A and B pins are both outputs. In any other mode, the B pin becomes an
/// input, and controls the operation of the counter. CC_B is ignored when not
/// in free-running mode."
#[test]
fn the_b_pin_is_an_input_outside_free_running_mode() {
    let (mut chip, host) = chip_with_host();
    write(&mut chip, slice(1, CSR), 1 << 4);
    write(&mut chip, slice(1, TOP), 3);
    write(&mut chip, slice(1, CC), 4 << 16 | 4);
    let at = chip.cycles();
    write(&mut chip, slice(1, CSR), 1 << 4 | CSR_EN);
    pulse(&mut chip, host, at + 5, at + 8);
    run_to(&mut chip, at + 12);
    assert_eq!(wave(&chip, 3, at + 2, 8), "LLLHHHLL");
    assert_eq!(wave(&chip, 2, at + 2, 8), "HHHHHHHH");
}

/// The B input is the OR of the pins that have it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2: "If a PWM B pin is used
/// as an input, and is selected on multiple GPIO pins, then the PWM slice will
/// see the logical OR of those two GPIO inputs". Table 536: GPIO19 is B of
/// slice 1 too.
#[test]
fn the_b_input_is_the_or_of_its_pins() {
    let (mut chip, host) = chip_with_host();
    function(&mut chip, 19, FUNCSEL_PWM);
    count_b(&mut chip, 1, 1);
    let at = chip.cycles();
    pulse(&mut chip, host, at + 10, at + 20);
    run_to(&mut chip, at + 50);
    assert_eq!(read(&mut chip, slice(1, CTR)), 10);
}

/// A pad gives the B input its pin once its input is enabled, also after the
/// function was selected, and a low level while the firmware has it disabled.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 346: IE, bit 6 of a pad's control,
/// is "Input enable". A pad resets with it set. What a peripheral gets without
/// it is as on an RP2040 B1, where INTOPERI of GPIOx_STATUS is clear then.
#[test]
fn a_pads_input_can_be_enabled_after_the_function() {
    let (mut chip, host) = chip_with_host();
    let pad = 0x4001_C010;
    write(&mut chip, pad, 0x16);
    function(&mut chip, 3, FUNCSEL_PWM);
    write(&mut chip, pad, 0x56);
    count_b(&mut chip, 1, 1);
    let at = chip.cycles();
    pulse(&mut chip, host, at + 10, at + 20);
    run_to(&mut chip, at + 50);
    assert_eq!(read(&mut chip, slice(1, CTR)), 10);
    write(&mut chip, pad, 0x16);
    let at = chip.cycles();
    pulse(&mut chip, host, at + 10, at + 20);
    run_to(&mut chip, at + 50);
    assert_eq!(read(&mut chip, slice(1, CTR)), 10, "the input disabled");
}

/// A reset of the pads by RESETS enables their inputs again.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 346: IE resets to 1.
#[test]
fn a_reset_of_the_pads_gives_the_b_input_its_pin() {
    let (mut chip, host) = chip_with_host();
    write(&mut chip, 0x4001_C010, 0x16);
    // PADS_BANK0 is bit 8 (table 203), at the aliases that set and clear.
    write(&mut chip, RESETS + 0x2000, 1 << 8);
    write(&mut chip, RESETS + 0x3000, 1 << 8);
    count_b(&mut chip, 1, 1);
    let at = chip.cycles();
    pulse(&mut chip, host, at + 10, at + 20);
    run_to(&mut chip, at + 50);
    assert_eq!(read(&mut chip, slice(1, CTR)), 10);
}

/// A slice that counts a B input that no pin drives is a fault.
// The datasheet does not say what the slice sees without a pin.
#[test]
fn a_b_input_without_a_pin_is_not_modelled() {
    let mut chip = chip();
    write(&mut chip, slice(2, CSR), 1 << 4 | CSR_EN);
    let stopped = chip.advance_to(chip.time_of_cycle(chip.cycles() + 2));
    let what = "a B input that no pin drives";
    assert_eq!(stopped, Err(unmodelled(what)));
}

/// Phase advance counts once more, and phase retard once less, and either bit
/// reads as 1 until then.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.8: "The CSR_PH_ADV and
/// CSR_PH_RET fields will advance or retard a slice's output phase by one
/// count, whilst it is running", and "Once an enable pulse has been inserted or
/// deleted, the PH_ADV or PH_RET register bit will return to 0". Figure 114 has
/// DIV_INT 2.
#[test]
fn phase_advance_and_retard_move_the_counter_by_one() {
    for (bit, change) in [(PH_ADV, 1), (PH_RET, -1)] {
        let mut chip = chip();
        for index in 0..2 {
            write(&mut chip, slice(index, DIV), 2 << 4);
        }
        write(&mut chip, PWM + EN, 0b11);
        let at = chip.cycles();
        run_to(&mut chip, at + 11);
        write(&mut chip, slice(0, CSR), bit | CSR_EN);
        assert_eq!(read(&mut chip, slice(0, CSR)), bit | CSR_EN);
        run_to(&mut chip, at + 14);
        assert_eq!(read(&mut chip, slice(0, CSR)), CSR_EN);
        run_to(&mut chip, at + 41);
        let counters = [0, 1].map(|index| i64::from(read(&mut chip, slice(index, CTR))));
        assert_eq!(counters[0] - counters[1], change, "{bit:#x}");
    }
}

/// Phase retard waits while the divider gives no count, as with the B pin low.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.8: "the counter will not
/// start to count backward if PH_RET is asserted when the clock enable is
/// permanently low", and "PH_RET will always delete the next available pulse".
#[test]
fn phase_retard_waits_for_a_count() {
    let (mut chip, host) = chip_with_host();
    count_b(&mut chip, 1, 1);
    let at = chip.cycles();
    write(&mut chip, slice(1, CSR), 1 << 4 | PH_RET | CSR_EN);
    run_to(&mut chip, at + 20);
    assert_eq!(read(&mut chip, slice(1, CSR)) & PH_RET, PH_RET);
    pulse(&mut chip, host, at + 30, at + 40);
    run_to(&mut chip, at + 50);
    assert_eq!(read(&mut chip, slice(1, CSR)) & PH_RET, 0);
    assert_eq!(read(&mut chip, slice(1, CTR)), 9);
}

/// Phase retard that drops the count of a wrap drops the wrap.
///
/// RP2040-datasheet build 4c5ccacb2c2f figure 114: "Phase retard forces the
/// clock enable low when it would be high, holding the counter back by one
/// count."
#[test]
fn phase_retard_can_hold_back_a_wrap() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 4 << 4);
    let at = start(&mut chip, 0, 2, 0, 0, 0);
    run_to(&mut chip, at + 9);
    write(&mut chip, slice(0, CSR), PH_RET | CSR_EN);
    run_to(&mut chip, at + 13);
    assert_eq!(read(&mut chip, PWM + INTR), 0);
    assert_eq!(read(&mut chip, slice(0, CTR)), 2);
    run_to(&mut chip, at + 17);
    assert_eq!(read(&mut chip, PWM + INTR), 1);
}

/// Phase advance at a divisor of 1 while free-running is a fault.
// Section 4.5.2.8: "The counter can not count faster than once per cycle, so PH_ADV requires
// DIV_INT > 1 or DIV_FRAC > 0". It does not say what happens otherwise.
#[test]
fn phase_advance_at_a_divisor_of_1_is_not_modelled() {
    let mut chip = chip();
    start(&mut chip, 0, 3, 0, 0, 0);
    assert_eq!(
        chip.write(slice(0, CSR), Size::Word, PH_ADV | CSR_EN),
        Err(unmodelled("phase advance at a divisor of 1 while free-running"))
    );
}

/// Phase advance or retard of a slice that is not running is a fault.
// Table 538 has PH_ADV and PH_RET "while it is running", and PH_RET: "Counter must be running".
#[test]
fn phase_adjustment_of_a_stopped_slice_is_not_modelled() {
    let mut chip = chip();
    write(&mut chip, slice(0, DIV), 2 << 4);
    for bit in [PH_ADV, PH_RET] {
        assert_eq!(
            chip.write(slice(0, CSR), Size::Word, bit),
            Err(unmodelled("phase advance or retard of a slice that is not running"))
        );
    }
}

/// DMA channel 0's READ_ADDR, WRITE_ADDR, TRANS_COUNT and CTRL_TRIG (table
/// 119).
const DMA_CH0: u32 = 0x5000_0000;
/// CTRL: EN, DATA_SIZE of a word, INCR_READ, CHAIN_TO channel 0 itself, and
/// TREQ_SEL of DREQ_PWM_WRAP0, 24 (tables 120 and 125).
const PACED_BY_WRAP0: u32 = 1 | 2 << 2 | 1 << 4 | 24 << 15;
/// Where the DMA reads from.
const SRAM: u32 = 0x2000_0000;

/// Start DMA channel 0 to copy `values` to CH0_CC, paced by the wraps of slice
/// 0.
fn stream(chip: &mut Standalone, values: &[u32]) {
    release(chip, "DMA");
    for (address, &value) in (SRAM..).step_by(4).zip(values) {
        write(chip, address, value);
    }
    write(chip, DMA_CH0, SRAM);
    write(chip, DMA_CH0 + 4, slice(0, CC));
    write(chip, DMA_CH0 + 8, values.len() as u32);
    write(chip, DMA_CH0 + 0xC, PACED_BY_WRAP0);
}

/// A DMA channel paced by a slice's wraps writes a compare value each period,
/// which the next wrap takes.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.5.2.7: "The same pulse which
/// sets the interrupt flag in INTR is also available as a one-cycle data
/// request to the RP2040 system DMA. For each cycle the DMA sees a DREQ
/// asserted, it will make one data transfer [...] this allows the DMA to
/// efficiently stream data to a PWM slice at a rate of one transfer per counter
/// period." Table 120: DREQ_PWM_WRAP0 is 24.
#[test]
fn the_dma_streams_compare_values_one_per_period() {
    let mut chip = chip();
    stream(&mut chip, &[1, 2, 3]);
    let at = start(&mut chip, 0, 15, 0, 0, 0);
    let periods = [0, 0, 1, 2, 3, 3].map(|high| "H".repeat(high) + &"L".repeat(16 - high));
    assert_eq!(wave_run(&mut chip, 0, at, 96), periods.concat());
}

/// Without wraps the channel waits.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2: the DMA "waits until
/// the peripheral asserts the DREQ" for each transfer. Table 128: TRANS_COUNT
/// reads the transfers left.
#[test]
fn a_channel_paced_by_wraps_waits_for_them() {
    let mut chip = chip();
    stream(&mut chip, &[1, 1, 1, 1, 1]);
    let at = start(&mut chip, 0, 9, 0, 0, 0);
    run_to(&mut chip, at + 25);
    write(&mut chip, slice(0, CSR), 0);
    run_to(&mut chip, at + 200);
    assert_eq!(read(&mut chip, DMA_CH0 + 8), 3);
}

/// Two busy channels paced by one slice's wraps are a fault.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 2.5.3.2: "multiple channels
/// should not be connected to the same DREQ".
#[test]
fn two_channels_paced_by_one_slices_wraps_are_not_modelled() {
    let mut chip = chip();
    stream(&mut chip, &[1, 1]);
    write(&mut chip, DMA_CH0 + 0x40 + 8, 2);
    assert_eq!(
        chip.write(DMA_CH0 + 0x40 + 0xC, Size::Word, PACED_BY_WRAP0 | 1 << 11),
        Err(in_u1(ComponentFault::Peripheral {
            peripheral: "DMA".into(),
            fault: PeripheralFault::Unmodelled { what: "two busy DMA channels paced by one DREQ" }
        }))
    );
}

/// An INT of 0 with a FRAC is a fault.
// Section 4.5.2.5 has an INT of 0 divide by 256, and section 4.5.2.6 has "a minimum speed of one
// count per 255 15/16 cycles". Neither says what 0 with a FRAC divides by.
#[test]
fn an_int_of_0_with_a_frac_is_not_modelled() {
    let mut chip = chip();
    assert_eq!(
        chip.write(slice(0, DIV), Size::Word, 0x8),
        Err(unmodelled("a divisor with an INT of 0 and a FRAC"))
    );
}

/// A counter above TOP while the slice runs is a fault.
// The datasheet does not say what the counter does above TOP.
#[test]
fn a_counter_above_top_is_not_modelled() {
    let mut chip = chip();
    write(&mut chip, slice(0, TOP), 3);
    start(&mut chip, 0, 3, 0, 0, 0);
    assert_eq!(
        chip.write(slice(0, CTR), Size::Word, 4),
        Err(unmodelled("a counter above TOP while the slice runs"))
    );
    write(&mut chip, slice(1, TOP), 3);
    write(&mut chip, slice(1, CTR), 4);
    assert_eq!(
        chip.write(PWM + EN, Size::Word, 0b11),
        Err(unmodelled("a counter above TOP while the slice runs"))
    );
}

/// A change of PH_CORRECT while the slice runs is a fault.
// The datasheet does not say where the counter goes on.
#[test]
fn a_change_of_phase_correct_while_running_is_not_modelled() {
    let mut chip = chip();
    start(&mut chip, 0, 3, 0, 0, 0);
    assert_eq!(
        chip.write(slice(0, CSR), Size::Word, PH_CORRECT | CSR_EN),
        Err(unmodelled("a change of PH_CORRECT while the slice runs"))
    );
}

/// A write to INTS is a fault.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 547 has INTS read-only.
#[test]
fn a_write_to_ints_is_not_modelled() {
    let mut chip = chip();
    assert_eq!(
        chip.write(PWM + INTS, Size::Word, 0),
        Err(unmodelled("a write to the read-only INTS"))
    );
}
