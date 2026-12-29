//! The UARTs, at the 2 MHz of reset, and most of them UART1 on an
//! STM8S103F3, which stands for what the kinds have in common. Most tests
//! set it up
//! through the debugger, at the core's cycle, while the core sleeps, and
//! watch PD5, which carries UART1_TX, or drive PD6, which carries UART1_RX
//! (DS6120 rev 15 table 6).

use microsim_asm::stm8_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, FindingKind, PeripheralFault};
use microsim_loader::ihex_parse;

use super::{Kind, Register};
use crate::chip::{Config, Standalone};
use crate::halt::tests::{in_chip, in_u1, named, of_u1};
use crate::{stm8s103, stm8s105, stm8s207};

const SR: u32 = 0x5230;
const DR: u32 = 0x5231;
const BRR1: u32 = 0x5232;
const BRR2: u32 = 0x5233;
const CR1: u32 = 0x5234;
const CR2: u32 = 0x5235;
const CR3: u32 = 0x5236;
const CR4: u32 = 0x5237;
const CR5: u32 = 0x5238;
const PD_ODR: u32 = 0x500F;
const PD_DDR: u32 = 0x5011;
const PD_CR1: u32 = 0x5012;
const PD_CR2: u32 = 0x5013;
const CLK_PCKENR1: u32 = 0x50C7;

// UART1_SR's bits. RM0016 rev 14, section 22.7.1.
const TXE: u32 = 1 << 7;
const TC: u32 = 1 << 6;
const RXNE: u32 = 1 << 5;
const IDLE: u32 = 1 << 4;
const OR: u32 = 1 << 3;
const NF: u32 = 1 << 2;
const FE: u32 = 1 << 1;
const PE: u32 = 1 << 0;

// UART1_CR1's bits. Section 22.7.5.
const R8: u32 = 1 << 7;
const T8: u32 = 1 << 6;
const M: u32 = 1 << 4;
const PCEN: u32 = 1 << 2;
const PS: u32 = 1 << 1;

// UART1_CR2's bits. Section 22.7.6.
const TEN: u32 = 1 << 3;
const REN: u32 = 1 << 2;

/// The fault of UART1's leaving out `what`.
fn unmodelled(what: &'static str) -> ComponentFault {
    unmodelled_in("UART1", what)
}

/// The fault of `peripheral`'s leaving out `what`.
fn unmodelled_in(peripheral: &str, what: &'static str) -> ComponentFault {
    ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    }
}

/// The bit time of most tests, in cycles: UART_DIV = 0x20, BRR1 = 0x02.
const DIV: u64 = 32;

/// The most cycles a test program runs before it sleeps.
const MAX_CYCLES: u64 = 10_000;

/// An STM8S103F3 running `hex` from power-on.
fn chip(hex: &str) -> Standalone {
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&ihex_parse(hex).unwrap()).unwrap();
    mcu
}

/// A chip whose core sleeps in WFI, so that it can stop at any cycle.
fn idle() -> Standalone {
    let mut mcu = chip(stm8_asm!("wfi"));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu
}

/// A chip made from `config` whose core sleeps in WFI.
fn idle_with(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&ihex_parse(stm8_asm!("wfi")).unwrap()).unwrap();
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Byte, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Byte).unwrap()
}

/// Run until `cycles` cycles after `from`.
fn run_to(mcu: &mut Standalone, from: u64, cycles: u64) {
    let deadline = mcu.time_of_cycle(from + cycles);
    assert_eq!(mcu.advance_to(deadline), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), from + cycles);
}

/// Run for `cycles` cycles.
fn after(mcu: &mut Standalone, cycles: u64) {
    let from = mcu.cycles();
    run_to(mcu, from, cycles);
}

/// A chip with UART1 at bits of [`DIV`] cycles, PD5 push-pull, and `cr2`
/// in UART1_CR2. Gives the cycle of the write to CR2.
fn uart(cr2: u32) -> (Standalone, u64) {
    let mut mcu = idle();
    // PD_CR1 resets to 0x02, the pull-up of PD1.
    write(&mut mcu, PD_CR1, 0x22);
    write(&mut mcu, BRR1, 0x02);
    let cycle = mcu.cycles();
    write(&mut mcu, CR2, cr2);
    (mcu, cycle)
}

/// The changes of `pin` from cycle `from` on, as the cycles after it at
/// which they happened, with the levels.
fn changes(mcu: &Standalone, pin: &str, from: u64) -> Vec<(u64, Level)> {
    let net = mcu.pad(pin).unwrap();
    let clock = mcu.chip.clock();
    let start = mcu.time_of_cycle(from);
    let history = mcu.nets().history(net).iter().filter(|&&(time, _)| time >= start);
    history.map(|&(time, level)| (clock.edge_at_or_after(time) - from, level)).collect()
}

/// The changes on TX of the frame of 0x55, which alternates every bit,
/// from its start bit on, with bits of `div` cycles and one stop bit.
fn frame_of_0x55(div: u64) -> Vec<(u64, Level)> {
    let levels = [Level::Low, Level::High];
    (0..10).map(|bit| (bit * div, levels[bit as usize % 2])).collect()
}

/// A driver on PD6, idle high, as a serial adapter's TX would be.
fn line(mcu: &mut Standalone) -> DriverId {
    let pd6 = mcu.pad("PD6").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pd6, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    driver
}

/// Schedule `levels` on `driver`, one bit of `div` cycles each, from cycle
/// `start` on.
fn bits_send(mcu: &mut Standalone, driver: DriverId, start: u64, div: u64, levels: &[bool]) {
    for (bit, &high) in (0..).zip(levels) {
        let time = mcu.time_of_cycle(start + bit * div);
        mcu.driver_schedule(driver, if high { Drive::High } else { Drive::Low }, time);
    }
}

/// The frame of `byte` with one stop bit, `stop` its level.
fn frame(byte: u8, stop: bool) -> Vec<bool> {
    let data = (0..8).map(|bit| byte >> bit & 1 != 0);
    [false].into_iter().chain(data).chain([stop]).collect()
}

// ---- transmitter ----

/// RM0016 rev 14 section 22.3.2: "When no transmission is taking place, a
/// write instruction to the UART_DR register places the data directly in
/// the shift register, the data transmission starts, and the TXE bit is
/// immediately set". A frame is a start bit, the data with the lowest bit
/// first, and a stop bit, each lasting UART_DIV cycles of fMASTER, section
/// 22.3.4.
#[test]
fn a_byte_goes_out_on_tx_lowest_bit_first_with_a_start_and_a_stop_bit() {
    let (mut mcu, ten) = uart(TEN);
    run_to(&mut mcu, ten, 11 * DIV);
    let write_cycle = mcu.cycles();
    write(&mut mcu, DR, 0x55);
    assert_eq!(read(&mut mcu, SR) & TXE, TXE);
    run_to(&mut mcu, write_cycle, 10 * DIV + 1);
    assert_eq!(changes(&mcu, "PD5", write_cycle), frame_of_0x55(DIV));
}

/// RM0016 rev 14 section 22.3.2 note 2: "An idle frame will be sent after
/// the TEN bit is enabled", and "An idle frame transmission will include
/// the stop bits". Section 22.7.6 note 2: "When TEN is set there is a 1
/// bit-time delay before the transmission starts". A byte written at once
/// waits for both, with TXE clear.
#[test]
fn enabling_the_transmitter_sends_an_idle_frame_after_a_bit_time() {
    let (mut mcu, ten) = uart(TEN);
    assert_eq!(changes(&mcu, "PD5", ten), [(0, Level::High)]);
    write(&mut mcu, DR, 0x55);
    assert_eq!(read(&mut mcu, SR) & TXE, 0);
    run_to(&mut mcu, ten, 11 * DIV + 10 * DIV + 1);
    let expected = frame_of_0x55(DIV).into_iter().map(|(cycle, level)| (cycle + 11 * DIV, level));
    assert_eq!(changes(&mcu, "PD5", ten)[1..], expected.collect::<Vec<_>>());
}

/// RM0016 rev 14 section 22.7.7: STOP = 10 sends two stop bits, and section
/// 22.3.2 note 2: the idle frame includes them.
#[test]
fn two_stop_bits_lengthen_the_idle_frame_and_each_frame() {
    let mut mcu = idle();
    write(&mut mcu, PD_CR1, 0x22);
    write(&mut mcu, BRR1, 0x02);
    write(&mut mcu, CR3, 0b10 << 4);
    let ten = mcu.cycles();
    write(&mut mcu, CR2, TEN);
    write(&mut mcu, DR, 0x55);
    run_to(&mut mcu, ten, 12 * DIV + 1);
    // The first frame starts after the bit time and the 11 bits of idle.
    assert_eq!(changes(&mcu, "PD5", ten)[1..], [(12 * DIV, Level::Low)]);
    write(&mut mcu, DR, 0x55);
    run_to(&mut mcu, ten, 12 * DIV + 11 * DIV + 1);
    // The second follows after two stop bits.
    assert_eq!(changes(&mcu, "PD5", ten + 12 * DIV + 11 * DIV), [(0, Level::Low)]);
}

/// RM0016 rev 14 section 22.3.2: a byte written while a frame goes out
/// "is copied in the shift register at the end of the current
/// transmission", which sets TXE, and TC is set when "a frame transmission
/// is complete (after the stop bit) and the TXE bit is set" (figure 116).
#[test]
fn a_second_byte_waits_for_the_first_frame_and_tc_follows_the_last() {
    let (mut mcu, ten) = uart(TEN);
    run_to(&mut mcu, ten, 11 * DIV);
    let start = mcu.cycles();
    // Reading SR before writing DR clears TC, section 22.7.1.
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    write(&mut mcu, DR, 0x55);
    write(&mut mcu, DR, 0x55);
    assert_eq!(read(&mut mcu, SR), 0);
    run_to(&mut mcu, start, 10 * DIV - 1);
    assert_eq!(read(&mut mcu, SR), 0);
    run_to(&mut mcu, start, 10 * DIV + 1);
    assert_eq!(read(&mut mcu, SR), TXE);
    run_to(&mut mcu, start, 20 * DIV - 1);
    assert_eq!(read(&mut mcu, SR), TXE);
    run_to(&mut mcu, start, 20 * DIV + 1);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    assert_eq!(changes(&mcu, "PD5", start + 10 * DIV), frame_of_0x55(DIV));
}

/// RM0016 rev 14 section 22.7.1: TC "is cleared either by a software
/// sequence (a read to the UART_SR register followed by a write to the
/// UART_DR register), or by programming the bit to '0'". A write to DR
/// without the read leaves it set.
#[test]
fn tc_is_cleared_by_a_read_of_sr_then_a_write_of_dr_or_by_writing_0() {
    let (mut mcu, ten) = uart(TEN);
    run_to(&mut mcu, ten, 11 * DIV);
    write(&mut mcu, DR, 0x55);
    assert_eq!(read(&mut mcu, SR) & TC, TC, "without a read of SR first");
    run_to(&mut mcu, ten, 22 * DIV);
    write(&mut mcu, DR, 0x55);
    assert_eq!(read(&mut mcu, SR) & TC, 0, "after a read of SR");
    run_to(&mut mcu, ten, 33 * DIV);
    assert_eq!(read(&mut mcu, SR) & TC, TC);
    write(&mut mcu, SR, 0xFF);
    assert_eq!(read(&mut mcu, SR) & TC, TC, "writing 1 does nothing");
    write(&mut mcu, SR, 0xFF & !TC);
    assert_eq!(read(&mut mcu, SR) & TC, 0);
}

/// RM0016 rev 14 section 11.8.1: an alternate function output can be
/// "push-pull or pseudo open drain depending on the peripheral and Control
/// register 1 (Px_CR1)". With PD_CR1 bit 5 clear, as after reset, TX can
/// only pull PD5 low, and a high leaves it floating.
#[test]
fn tx_is_pseudo_open_drain_without_pd_cr1_set() {
    let mut mcu = idle();
    write(&mut mcu, BRR1, 0x02);
    let ten = mcu.cycles();
    write(&mut mcu, CR2, TEN);
    run_to(&mut mcu, ten, 11 * DIV);
    let start = mcu.cycles();
    write(&mut mcu, DR, 0x55);
    run_to(&mut mcu, start, 3 * DIV + 1);
    assert_eq!(
        changes(&mcu, "PD5", start),
        [
            (0, Level::Low),
            (DIV, Level::Floating),
            (2 * DIV, Level::Low),
            (3 * DIV, Level::Floating)
        ]
    );
}

/// RM0016 rev 14 section 11.8.1: the alternate function output takes
/// "precedence over the port bit in the data output latch register
/// (Px_ODR)", and section 22.3.2: TX is UART1's only while TEN is set, so
/// clearing it gives PD5 back to PD_ODR.
#[test]
fn tx_takes_pd5_from_the_port_while_ten_is_set() {
    let mut mcu = idle();
    write(&mut mcu, PD_CR1, 0x22);
    write(&mut mcu, PD_DDR, 0x20);
    let pd5 = mcu.pad("PD5").unwrap();
    assert_eq!(mcu.nets().level(pd5), Level::Low);
    write(&mut mcu, BRR1, 0x02);
    write(&mut mcu, CR2, TEN);
    after(&mut mcu, 1);
    assert_eq!(mcu.nets().level(pd5), Level::High);
    after(&mut mcu, 11 * DIV);
    write(&mut mcu, CR2, 0);
    after(&mut mcu, 1);
    assert_eq!(mcu.nets().level(pd5), Level::Low);
    write(&mut mcu, PD_ODR, 0x20);
    after(&mut mcu, 1);
    assert_eq!(mcu.nets().level(pd5), Level::High);
}

/// RM0016 rev 14 section 22.3.4: UART_DIV is BRR2[7:4], BRR1 and BRR2[3:0],
/// figure 119. Table 54 gives BRR1 = 0x68 and BRR2 = 0x03 for 9.6 kBd at
/// 16 MHz, which makes UART_DIV 0x0683, 1667, and 9.598 kBd, as the table
/// says. Its UART_DIV column says 0x0693, which agrees with neither. At 2
/// MHz, bits of 1667 cycles are 1200 Bd.
#[test]
fn uart_div_is_coded_in_brr1_and_brr2() {
    let mut mcu = idle();
    write(&mut mcu, PD_CR1, 0x22);
    write(&mut mcu, BRR2, 0x03);
    write(&mut mcu, BRR1, 0x68);
    let ten = mcu.cycles();
    write(&mut mcu, CR2, TEN);
    run_to(&mut mcu, ten, 11 * 0x683);
    let start = mcu.cycles();
    write(&mut mcu, DR, 0x55);
    run_to(&mut mcu, start, 10 * 0x683 + 1);
    assert_eq!(changes(&mcu, "PD5", start), frame_of_0x55(0x683));
}

/// RM0016 rev 14 section 22.7.3: "a write to BRR1 will update the baud
/// counters", so BRR2 written after it is not taken. What the counters do
/// then is not described.
#[test]
fn enabling_uart1_with_brr2_written_after_brr1_is_undefined() {
    let mut mcu = idle();
    write(&mut mcu, BRR1, 0x68);
    write(&mut mcu, BRR2, 0x03);
    assert_eq!(
        mcu.write(CR2, Size::Byte, TEN),
        Err(in_u1(named(
            "UART1",
            PeripheralFault::Undefined {
                what: "a UART1_BRR2 written after UART1_BRR1, which RM0016 rev 14 says the baud \
                   counters take only at a write to BRR1",
            }
        )))
    );
    write(&mut mcu, BRR1, 0x68);
    write(&mut mcu, CR2, TEN);
}

/// RM0016 rev 14 section 11.8.1: an alternate function output forces "the
/// Px_DDR corresponding bit to 1", and section 11.7.2: "External interrupt
/// capability is only available if the port is configured in input mode".
/// The port stops passing PD5 to EXTI while TX has it.
#[test]
fn tx_turns_off_the_external_interrupt_of_pd5() {
    let mut mcu = idle();
    write(&mut mcu, PD_CR1, 0x22);
    write(&mut mcu, PD_CR2, 0x20);
    after(&mut mcu, 1);
    let line = mcu.nets().find("EXTI.PD").unwrap();
    assert_eq!(mcu.nets().level(line), Level::High);
    write(&mut mcu, BRR1, 0x02);
    write(&mut mcu, CR2, TEN);
    after(&mut mcu, 1);
    assert_eq!(mcu.nets().level(line), Level::Floating);
}

// ---- receiver ----

/// RM0016 rev 14 section 22.3.3: a received byte moves to the RDR and sets
/// RXNE, which a read of DR clears. With one stop bit, the stop bit is
/// sampled on its 8th, 9th and 10th samples, at 16 a bit, and the model
/// sets RXNE at the 10th.
#[test]
fn a_frame_on_rx_sets_rxne_with_the_byte_in_dr() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame(0xA7, true));
    // Sample 1 is the edge after the fall, and sample 10 of bit 9, the stop
    // bit, (16 × 9 + 9) / 16 bits after it.
    let rxne = start + 1 + (16 * 9 + 9) * DIV / 16;
    run_to(&mut mcu, rxne - 1, 0);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    run_to(&mut mcu, rxne, 1);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE);
    assert_eq!(read(&mut mcu, DR), 0xA7);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// RM0016 rev 14 section 22.3.3: "The OR bit is set. The RDR content will
/// not be lost", and "The shift register will be overwritten". OR is
/// cleared by "a read to the UART_SR register followed by a UART_DR
/// register read operation".
#[test]
fn a_byte_arriving_while_rxne_is_set_is_lost_and_sets_or() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    bits_send(&mut mcu, driver, ren + 10, DIV, &frame(0x12, true));
    bits_send(&mut mcu, driver, ren + 10 + 10 * DIV, DIV, &frame(0x34, true));
    run_to(&mut mcu, ren, 21 * DIV);
    assert_eq!(read(&mut mcu, DR), 0x12, "DR without a read of SR first");
    assert_eq!(read(&mut mcu, SR), TXE | TC | OR);
    assert_eq!(read(&mut mcu, DR), 0x12);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// RM0016 rev 14 section 22.3.3: a framing error, a stop bit not
/// recognised, sets FE and still moves the byte to the RDR, and a break
/// character is handled as one. FE is cleared by a read of SR then DR.
#[test]
fn a_low_stop_bit_sets_fe_with_rxne() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    bits_send(&mut mcu, driver, ren + 10, DIV, &frame(0x00, false));
    run_to(&mut mcu, ren, 11 * DIV);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE | FE);
    assert_eq!(read(&mut mcu, DR), 0x00);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// RM0016 rev 14 section 22.3.3 and table 53: a bit is the majority of its
/// 8th, 9th and 10th samples, and samples that disagree set NF.
#[test]
fn a_glitch_on_one_sample_of_a_bit_sets_nf_and_the_majority_wins() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame(0x00, true));
    // Bit 0 of the data, the frame's bit 1, high at its 9th sample only.
    let sample = |k: u64| start + 1 + (16 + k - 1) * DIV / 16;
    let (rise, fall) = (mcu.time_of_cycle(sample(9) - 1), mcu.time_of_cycle(sample(9)));
    mcu.driver_schedule(driver, Drive::High, rise);
    mcu.driver_schedule(driver, Drive::Low, fall);
    run_to(&mut mcu, ren, 11 * DIV);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE | NF);
    assert_eq!(read(&mut mcu, DR), 0x00);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// RM0016 rev 14 figure 117: a start bit needs at least two of its 3rd,
/// 5th and 7th samples low, or "the start bit detection aborts and the
/// receiver returns to the idle state (no flag is set)".
#[test]
fn a_short_low_pulse_is_no_start_bit() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    bits_send(&mut mcu, driver, ren + 10, 4, &[false, true]);
    run_to(&mut mcu, ren, 12 * DIV);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// RM0016 rev 14 section 22.7.1: RXNE "is cleared by a read to the
/// UART_DR register. In UART2 and UART3, it can also be cleared by writing
/// 0", but section 22.3.3 says of every UART that "The RXNE flag can also
/// be cleared by writing a zero to it".
#[test]
fn clearing_rxne_by_writing_0_is_undefined() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    bits_send(&mut mcu, driver, ren + 10, DIV, &frame(0x12, true));
    run_to(&mut mcu, ren, 11 * DIV);
    assert!(
        matches!(mcu.write(SR, Size::Byte, 0).map_err(of_u1), Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } }) if peripheral == "UART1")
    );
    write(&mut mcu, SR, RXNE);
    assert_eq!(read(&mut mcu, SR), TXE | RXNE);
}

/// RM0016 rev 14 table 61: DR's reset value is undefined.
#[test]
fn reading_dr_before_a_byte_arrives_is_undefined() {
    let mut mcu = idle();
    assert_eq!(
        mcu.read(DR, Size::Byte),
        Err(in_u1(named(
            "UART1",
            PeripheralFault::Undefined { what: "UART1_DR read before UART1 received a byte" }
        )))
    );
}

// ---- idle lines ----

/// The cycles from a frame's start to sample 10 of its stop bit, at which
/// the receiver decides a frame with one stop bit: (16 × 9 + 9) / 16 bits.
const DECIDED: u64 = (16 * 9 + 9) * DIV / 16;

/// RM0016 rev 14 section 22.3.1: "An Idle character is interpreted as an
/// entire frame of '1's (the number of '1' 's includes the start bit, the
/// number of data bits and the number of stop bits)", and section 22.7.1:
/// IDLE "is set by hardware when an Idle Line is detected". The model
/// decides the idle frame as it does a byte's, from the end of the last
/// frame received. RXNE is set when data is "transferred to the UART_DR
/// register", which an idle line has none of.
#[test]
fn a_frame_of_high_after_a_byte_sets_idle_but_not_rxne() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame(0xA7, true));
    run_to(&mut mcu, start + 1, DECIDED);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE);
    assert_eq!(read(&mut mcu, DR), 0xA7);
    // Sample 1 of the frame is the edge after its fall, and it ends after
    // its 10 bits.
    let idle = start + 1 + 10 * DIV + DECIDED;
    run_to(&mut mcu, idle - 1, 0);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    run_to(&mut mcu, idle, 0);
    assert_eq!(read(&mut mcu, SR), TXE | TC | IDLE);
}

/// RM0016 rev 14 section 22.3.1: an idle character takes the stop bits too,
/// so with two stop bits (section 22.7.7) it is 11 bits of high, and the
/// receiver decides a frame at the end of its first stop bit.
#[test]
fn with_two_stop_bits_the_idle_frame_is_11_bits() {
    let mut mcu = idle();
    write(&mut mcu, BRR1, 0x02);
    write(&mut mcu, CR3, 0b10 << 4);
    let ren = mcu.cycles();
    write(&mut mcu, CR2, REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    let mut bits = frame(0xA7, true);
    bits.push(true);
    bits_send(&mut mcu, driver, start, DIV, &bits);
    let idle = start + 1 + 11 * DIV + 10 * DIV;
    run_to(&mut mcu, idle - 1, 0);
    assert_eq!(read(&mut mcu, SR) & IDLE, 0);
    run_to(&mut mcu, idle, 0);
    assert_eq!(read(&mut mcu, SR) & IDLE, IDLE);
}

/// RM0016 rev 14 section 22.7.1 note 1: "The IDLE bit will not be set again
/// until the RXNE bit has been set itself": a line that has been high since
/// the receiver was enabled is not an idle line.
#[test]
fn a_line_high_since_the_receiver_started_sets_no_idle() {
    let (mut mcu, ren) = uart(REN);
    line(&mut mcu);
    run_to(&mut mcu, ren, 40 * DIV);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// RM0016 rev 14 section 22.3.1: the idle character is an entire frame of
/// 1s, so a start bit before the frame is over means there was none.
#[test]
fn a_byte_within_a_frame_of_the_last_holds_off_idle() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    let second = start + 15 * DIV;
    bits_send(&mut mcu, driver, start, DIV, &frame(0x01, true));
    bits_send(&mut mcu, driver, second, DIV, &frame(0x02, true));
    let idle = second + 1 + 10 * DIV + DECIDED;
    run_to(&mut mcu, idle - 1, 0);
    assert_eq!(read(&mut mcu, SR) & IDLE, 0);
    run_to(&mut mcu, idle, 0);
    assert_eq!(read(&mut mcu, SR) & IDLE, IDLE);
}

/// RM0016 rev 14 section 22.3.1: a low pulse too short to be a start bit
/// still breaks the frame of 1s, so the idle frame counts from the edge on
/// which the receiver sees RX high again.
#[test]
fn a_short_low_pulse_restarts_the_idle_frame() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame(0xA7, true));
    let glitch = start + 1 + 13 * DIV;
    let (low, high) = (mcu.time_of_cycle(glitch), mcu.time_of_cycle(glitch + 2));
    mcu.driver_schedule(driver, Drive::Low, low);
    mcu.driver_schedule(driver, Drive::High, high);
    // The edge after the rise is the first to sample RX high.
    let idle = glitch + 3 + DECIDED;
    run_to(&mut mcu, idle - 1, 0);
    assert_eq!(read(&mut mcu, SR) & IDLE, 0);
    run_to(&mut mcu, idle, 0);
    assert_eq!(read(&mut mcu, SR) & IDLE, IDLE);
}

/// RM0016 rev 14 section 22.7.1: IDLE "is cleared by a software sequence (a
/// read to the UART_SR register followed by a read to the UART_DR
/// register)", and note 1: it "will not be set again until the RXNE bit has
/// been set itself (i.e. a new idle line occurs)".
#[test]
fn idle_is_cleared_by_reading_sr_then_dr_and_waits_for_the_next_byte() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame(0xA7, true));
    run_to(&mut mcu, start + 1 + 10 * DIV, DECIDED);
    assert_eq!(read(&mut mcu, DR), 0xA7);
    assert_eq!(read(&mut mcu, SR), TXE | TC | IDLE);
    assert_eq!(read(&mut mcu, DR), 0xA7);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    after(&mut mcu, 40 * DIV);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    let next = mcu.cycles() + 10;
    bits_send(&mut mcu, driver, next, DIV, &frame(0x5A, true));
    run_to(&mut mcu, next + 1 + 10 * DIV, DECIDED);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE | IDLE);
}

// ---- interrupts ----

/// DS6120 rev 15 table 10: UART1's receive interrupt is IRQ 18, its vector
/// at 0x8050, and RM0016 rev 14 section 22.7.6: RIEN requests it "whenever
/// OR=1 or RXNE=1". The handler sends each byte back, one more.
#[test]
fn the_receive_interrupt_echoes_each_byte() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int rx\n\
         start: mov 0x5012, #0x22\n mov 0x5232, #0x02\n mov 0x5235, #0x2C\n rim\n\
         wait: wfi\n jra wait\n\
         rx: ld a, 0x5231\n inc a\n ld 0x5231, a\n iret"
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let driver = line(&mut mcu);
    let start = mcu.cycles() + 20 * DIV;
    bits_send(&mut mcu, driver, start, DIV, &frame(0x41, true));
    run_to(&mut mcu, start, 25 * DIV);
    let echoed = changes(&mcu, "PD5", start + 9 * DIV);
    let (begun, level) = echoed[0];
    assert_eq!(level, Level::Low, "{echoed:?}");
    let bits: Vec<_> =
        echoed.iter().map(|&(cycle, level)| ((cycle - begun) / DIV, level)).collect();
    // 0x42: low for the start bit and bit 0, high, low for 4 bits, high,
    // low, and high for the stop bit.
    assert_eq!(
        bits,
        [
            (0, Level::Low),
            (2, Level::High),
            (3, Level::Low),
            (7, Level::High),
            (8, Level::Low),
            (9, Level::High)
        ]
    );
}

/// RM0016 rev 14 section 22.7.6: ILIEN requests an interrupt "whenever
/// IDLE=1", and section 22.6 note 1 puts the idle line on the receiver's
/// vector, IRQ 18 (DS6120 rev 15 table 10). With RIEN clear, the byte itself
/// requests nothing. The handler clears IDLE by reading SR, then DR.
#[test]
fn ilien_requests_the_receive_interrupt_on_an_idle_line() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int rx\n\
         start: mov 0x0000, #0\n mov 0x5232, #0x02\n mov 0x5235, #0x14\n rim\n\
         wait: wfi\n jra wait\n\
         rx: ld a, 0x5230\n ld a, 0x5231\n inc 0x0000\n iret"
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let driver = line(&mut mcu);
    let start = mcu.cycles() + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame(0x41, true));
    let idle = start + 1 + 10 * DIV + DECIDED;
    run_to(&mut mcu, idle, 0);
    assert_eq!(mcu.mem.peek(0x0000), Some(0));
    after(&mut mcu, 2 * DIV);
    assert_eq!(mcu.mem.peek(0x0000), Some(1));
    after(&mut mcu, 40 * DIV);
    assert_eq!(mcu.mem.peek(0x0000), Some(1));
}

/// RM0016 rev 14 section 22.7.6: TIEN requests UART1's transmit interrupt,
/// IRQ 17 (DS6120 rev 15 table 10), "whenever TXE=1".
#[test]
fn tien_requests_the_transmit_interrupt_while_txe_is_set() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int tx\n\
         start: mov 0x5232, #0x02\n mov 0x5235, #0x88\n rim\n\
         wait: wfi\n jra wait\n\
         tx: mov 0x5235, #0x08\n mov 0x0000, #1\n iret"
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(1));
    assert_eq!(read(&mut mcu, CR2), TEN);
}

// ---- word length and parity ----

/// A chip with UART1 at bits of [`DIV`] cycles, PD5 push-pull, `cr1` in
/// UART1_CR1 and then `cr2` in UART1_CR2. Gives the cycle of the write to
/// CR2.
fn uart_with(cr1: u32, cr2: u32) -> (Standalone, u64) {
    let mut mcu = idle();
    write(&mut mcu, PD_CR1, 0x22);
    write(&mut mcu, CR1, cr1);
    write(&mut mcu, BRR1, 0x02);
    let cycle = mcu.cycles();
    write(&mut mcu, CR2, cr2);
    (mcu, cycle)
}

/// The levels of a frame of `data_bits` data bits, `word`, with one stop
/// bit, `stop` its level.
fn frame_of(word: u16, data_bits: u32, stop: bool) -> Vec<bool> {
    let data = (0..data_bits).map(|bit| word >> bit & 1 != 0);
    [false].into_iter().chain(data).chain([stop]).collect()
}

/// The changes of a line idle high that carries `levels`, one bit of `div`
/// cycles each, as the cycles from the first bit on.
fn changes_of(levels: &[bool], div: u64) -> Vec<(u64, Level)> {
    let mut changes = Vec::new();
    let mut previous = true;
    for (bit, &high) in (0..).zip(levels) {
        if high != previous {
            changes.push((bit * div, if high { Level::High } else { Level::Low }));
            previous = high;
        }
    }
    changes
}

/// What UART1 sends on PD5 for `byte` written to DR with `cr1` in CR1, after
/// the idle frame, as the changes from the write on.
fn sent(cr1: u32, byte: u32) -> Vec<(u64, Level)> {
    let (mut mcu, ten) = uart_with(cr1, TEN);
    let frame_bits = if cr1 & M != 0 { 11 } else { 10 };
    run_to(&mut mcu, ten, (1 + frame_bits) * DIV);
    let write_cycle = mcu.cycles();
    write(&mut mcu, DR, byte);
    run_to(&mut mcu, write_cycle, frame_bits * DIV + 1);
    changes(&mcu, "PD5", write_cycle)
}

/// RM0016 rev 14 section 22.3.6 and table 57: with PCEN set and M clear, a
/// frame has 7 bits of data and the parity bit, which "is calculated to
/// obtain an even number of '1s' inside the frame made of the 7 or 8 LSB
/// bits [...] and the parity bit", or an odd number with PS set: "the MSB
/// bit of the data written in the data register is not transmitted but is
/// changed by the parity bit". The section's example is 00110101.
#[test]
fn with_pcen_bit_7_carries_the_parity_of_the_7_bits_below_it() {
    for (cr1, byte, word) in
        [(PCEN, 0x35, 0x35), (PCEN | PS, 0x35, 0xB5), (PCEN, 0x07, 0x87), (PCEN | PS, 0x87, 0x07)]
    {
        let expected = changes_of(&frame_of(word, 8, true), DIV);
        assert_eq!(sent(cr1, byte), expected, "{cr1:#x} {byte:#x}");
    }
}

/// RM0016 rev 14 section 22.3.2: "When the M bit is set, word length is 9
/// bits and the 9th bit (the MSB) has to be stored in the T8 bit in the
/// UART_CR1 register". Section 22.7.5: M = 1 gives "1 Start bit, 9 Data
/// bits, 1 Stop bit".
#[test]
fn with_m_the_ninth_bit_comes_from_t8() {
    for (cr1, byte, word) in [(M | T8, 0x55, 0x155), (M, 0xAA, 0x0AA), (M | T8, 0x00, 0x100)] {
        let expected = changes_of(&frame_of(word, 9, true), DIV);
        assert_eq!(sent(cr1, byte), expected, "{cr1:#x} {byte:#x}");
    }
}

/// RM0016 rev 14 section 22.3.6 and table 57: with M and PCEN set, a frame
/// has 8 bits of data and the parity bit, which takes the place of T8, "9th
/// bit if M=1" (section 22.7.5).
#[test]
fn with_m_and_pcen_the_ninth_bit_is_the_parity_of_the_byte() {
    for (cr1, byte, word) in [
        (M | PCEN | T8, 0x03, 0x003),
        (M | PCEN, 0x07, 0x107),
        (M | PCEN | PS | T8, 0x07, 0x007),
        (M | PCEN | PS, 0x03, 0x103),
    ] {
        let expected = changes_of(&frame_of(word, 9, true), DIV);
        assert_eq!(sent(cr1, byte), expected, "{cr1:#x} {byte:#x}");
    }
}

/// RM0016 rev 14 section 22.3.1: an idle character takes "the number of
/// data bits", so with M set the idle frame after TEN (section 22.3.2 note
/// 2) is 11 bits of high, after the bit time of section 22.7.6 note 2.
#[test]
fn with_m_the_idle_frame_is_11_bits() {
    let (mut mcu, ten) = uart_with(M, TEN);
    write(&mut mcu, DR, 0x55);
    run_to(&mut mcu, ten, 12 * DIV + 1);
    assert_eq!(changes(&mcu, "PD5", ten), [(0, Level::High), (12 * DIV, Level::Low)]);
}

/// RM0016 rev 14 section 22.7.5: PCEN "is active after the current byte
/// (in reception and in transmission)", and with PS "The parity will be
/// selected after the current byte". A byte that waits in the TDR while
/// PCEN is set goes out with parity.
#[test]
fn the_transmitter_takes_pcen_from_the_next_byte() {
    let (mut mcu, ten) = uart(TEN);
    run_to(&mut mcu, ten, 11 * DIV);
    let start = mcu.cycles();
    write(&mut mcu, DR, 0x07);
    write(&mut mcu, CR1, PCEN);
    write(&mut mcu, DR, 0x07);
    run_to(&mut mcu, start, 20 * DIV + 1);
    let mut levels = frame_of(0x07, 8, true);
    levels.extend(frame_of(0x87, 8, true));
    assert_eq!(changes(&mcu, "PD5", start), changes_of(&levels, DIV));
}

/// The cycles from a 9-bit frame's start to sample 10 of its stop bit, at
/// which the receiver decides it: (16 × 10 + 9) / 16 bits.
const DECIDED_9: u64 = (16 * 10 + 9) * DIV / 16;

/// RM0016 rev 14 section 22.3.3: "When the M bit is set, word length is 9
/// bits and the MSB is stored in the R8 bit in the UART_CR1 register".
/// RXNE rises at sample 10 of the stop bit, the frame's eleventh.
#[test]
fn a_9_bit_frame_puts_its_ninth_bit_in_r8() {
    let (mut mcu, ren) = uart_with(M, REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame_of(0x1A5, 9, true));
    run_to(&mut mcu, start + 1, DECIDED_9 - 1);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    run_to(&mut mcu, start + 1, DECIDED_9);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE);
    assert_eq!(read(&mut mcu, CR1), M | R8);
    assert_eq!(read(&mut mcu, DR), 0xA5);
    let second = start + 12 * DIV;
    bits_send(&mut mcu, driver, second, DIV, &frame_of(0x05A, 9, true));
    run_to(&mut mcu, second + 1, DECIDED_9);
    assert_eq!(read(&mut mcu, CR1), M);
    assert_eq!(read(&mut mcu, DR), 0x5A);
}

/// RM0016 rev 14 section 22.3.6: "If the parity check fails, the PE flag is
/// set in the UART_SR register", and section 22.7.1: PE "is cleared by a
/// software sequence (a read to the status register followed by a read to
/// the UART_DR data register)". The parity bit stays in DR's bit 7: "the
/// parity bit remains in the MSB" (note of section 22.3.7). The model sets PE
/// with RXNE, as it does NF and FE.
#[test]
fn a_frame_with_the_wrong_parity_sets_pe_with_rxne() {
    let (mut mcu, ren) = uart_with(PCEN, REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame_of(0x87, 8, true));
    run_to(&mut mcu, start + 1, DECIDED);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE);
    assert_eq!(read(&mut mcu, DR), 0x87);
    let second = start + 11 * DIV;
    bits_send(&mut mcu, driver, second, DIV, &frame_of(0x07, 8, true));
    run_to(&mut mcu, second + 1, DECIDED - 1);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    run_to(&mut mcu, second + 1, DECIDED);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE | PE);
    assert_eq!(read(&mut mcu, DR), 0x07);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// RM0016 rev 14 section 22.3.6: odd parity checks for "an odd number of
/// '1s' inside the frame made of the [...] 8 LSB bits [...] and the parity
/// bit", which with M set is the ninth bit, in R8.
#[test]
fn with_m_and_odd_parity_the_parity_bit_lands_in_r8() {
    let (mut mcu, ren) = uart_with(M | PCEN | PS, REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame_of(0x103, 9, true));
    run_to(&mut mcu, start + 1, DECIDED_9);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE);
    assert_eq!(read(&mut mcu, CR1), M | PCEN | PS | R8);
    assert_eq!(read(&mut mcu, DR), 0x03);
    let second = start + 12 * DIV;
    bits_send(&mut mcu, driver, second, DIV, &frame_of(0x003, 9, true));
    run_to(&mut mcu, second + 1, DECIDED_9);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE | PE);
    assert_eq!(read(&mut mcu, CR1), M | PCEN | PS);
}

/// RM0016 rev 14 section 22.7.1 note 4: a frame that overruns "will be
/// transferred and only the OR bit will be set", so a wrong parity bit in it
/// sets no PE.
#[test]
fn a_frame_that_overruns_sets_or_but_not_pe() {
    let (mut mcu, ren) = uart_with(PCEN, REN);
    let driver = line(&mut mcu);
    bits_send(&mut mcu, driver, ren + 10, DIV, &frame_of(0x87, 8, true));
    bits_send(&mut mcu, driver, ren + 10 + 10 * DIV, DIV, &frame_of(0x07, 8, true));
    run_to(&mut mcu, ren, 21 * DIV);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE | OR);
    assert_eq!(read(&mut mcu, DR), 0x87);
}

/// RM0016 rev 14 section 22.7.5: PCEN "is active after the current byte
/// (in reception and in transmission)", so the frame being received when it
/// is set goes unchecked, and the next is checked.
#[test]
fn the_receiver_takes_pcen_from_the_next_frame() {
    let (mut mcu, ren) = uart(REN);
    let driver = line(&mut mcu);
    let start = ren + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame_of(0x07, 8, true));
    run_to(&mut mcu, start, 4 * DIV);
    write(&mut mcu, CR1, PCEN);
    run_to(&mut mcu, start + 1, DECIDED);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE);
    assert_eq!(read(&mut mcu, DR), 0x07);
    let second = start + 11 * DIV;
    bits_send(&mut mcu, driver, second, DIV, &frame_of(0x07, 8, true));
    run_to(&mut mcu, second + 1, DECIDED);
    assert_eq!(read(&mut mcu, SR), TXE | TC | RXNE | PE);
}

/// RM0016 rev 14 section 22.7.5: PIEN generates an interrupt "whenever
/// PE=1", and section 22.6 note 1 puts the parity error on the receiver's
/// vector, IRQ 18 (DS6120 rev 15 table 10). With RIEN clear, a byte with the
/// right parity requests nothing.
#[test]
fn pien_requests_the_receive_interrupt_on_a_parity_error() {
    let mut mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int rx\n\
         start: mov 0x0000, #0\n mov 0x5234, #0x05\n mov 0x5232, #0x02\n\
         mov 0x5235, #0x04\n rim\n\
         wait: wfi\n jra wait\n\
         rx: ld a, 0x5230\n ld a, 0x5231\n inc 0x0000\n iret"
    ));
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let driver = line(&mut mcu);
    let start = mcu.cycles() + 10;
    bits_send(&mut mcu, driver, start, DIV, &frame_of(0x87, 8, true));
    run_to(&mut mcu, start, 11 * DIV);
    assert_eq!(mcu.mem.peek(0x0000), Some(0));
    assert_eq!(read(&mut mcu, DR), 0x87);
    let second = start + 11 * DIV;
    bits_send(&mut mcu, driver, second, DIV, &frame_of(0x07, 8, true));
    run_to(&mut mcu, second + 1, DECIDED);
    assert_eq!(mcu.mem.peek(0x0000), Some(0));
    after(&mut mcu, DIV);
    assert_eq!(mcu.mem.peek(0x0000), Some(1));
    assert_eq!(read(&mut mcu, SR), TXE | TC);
}

/// What firmware whose receive interrupt echoes each word, plus one, sends
/// back for `word` of `data_bits` bits sent to PD6, as the changes in bits from
/// its start bit on.
fn echo(mut mcu: Standalone, word: u16, data_bits: u32) -> Vec<(u64, Level)> {
    assert_eq!(mcu.run(1000), Ok(Stop::Halted));
    let driver = line(&mut mcu);
    let start = mcu.cycles() + 20 * DIV;
    bits_send(&mut mcu, driver, start, DIV, &frame_of(word, data_bits, true));
    run_to(&mut mcu, start, 30 * DIV);
    let echoed = changes(&mcu, "PD5", start + u64::from(data_bits + 1) * DIV);
    let (begun, level) = echoed[0];
    assert_eq!(level, Level::Low, "{echoed:?}");
    echoed.iter().map(|&(cycle, level)| ((cycle - begun) / DIV, level)).collect()
}

/// RM0016 rev 14 sections 22.3.2 and 22.3.3: firmware sends and receives
/// 9-bit words, with no parity and one stop bit, the ninth bit in T8 and
/// R8. The handler copies R8 to T8 and sends DR plus one.
#[test]
fn firmware_echoes_9n1_words() {
    let mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int rx\n\
         start: mov 0x5012, #0x22\n mov 0x5234, #0x10\n mov 0x5232, #0x02\n\
         mov 0x5235, #0x2C\n rim\n\
         wait: wfi\n jra wait\n\
         rx: btjf 0x5234, #7, low\n bset 0x5234, #6\n jra send\n\
         low: bres 0x5234, #6\n\
         send: ld a, 0x5231\n inc a\n ld 0x5231, a\n iret"
    ));
    assert_eq!(echo(mcu, 0x141, 9), changes_of(&frame_of(0x142, 9, true), 1));
}

/// RM0016 rev 14 section 22.3.6 and table 57: firmware sends and receives
/// 8E1, 8 bits of data and an even parity bit. The parity bit of 0x40 is
/// 1, and of 0x41, which goes back, 0.
#[test]
fn firmware_echoes_8e1_bytes() {
    let mcu = chip(stm8_asm!(
        "int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int start\n int start\n int start\n int start\n\
         int start\n int start\n int rx\n\
         start: mov 0x5012, #0x22\n mov 0x5234, #0x14\n mov 0x5232, #0x02\n\
         mov 0x5235, #0x2C\n rim\n\
         wait: wfi\n jra wait\n\
         rx: ld a, 0x5231\n inc a\n ld 0x5231, a\n iret"
    ));
    assert_eq!(echo(mcu, 0x140, 9), changes_of(&frame_of(0x041, 9, true), 1));
}

/// RM0016 rev 14 section 22.7.5 says M = 1 gives "1 Start bit, 9 Data bits,
/// 1 Stop bit", but section 22.3.2 has a break with M = 1 followed by "the
/// configured number of stop bits".
#[test]
fn enabling_uart1_with_9_bit_words_and_two_stop_bits_is_undefined() {
    let mut mcu = idle();
    write(&mut mcu, CR1, M);
    write(&mut mcu, CR3, 0b10 << 4);
    write(&mut mcu, BRR1, 0x02);
    assert!(matches!(
        mcu.write(CR2, Size::Byte, TEN).map_err(of_u1),
        Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } })
            if peripheral == "UART1"
    ));
    assert_eq!(read(&mut mcu, CR2), 0);
}

/// RM0016 rev 14 section 22.7.5: "The M bit must not be modified during a
/// data transfer", while PCEN and PS may change at any time.
#[test]
fn changing_the_word_length_while_the_uart_is_enabled_faults() {
    let (mut mcu, _) = uart(REN);
    assert_eq!(
        mcu.write(CR1, Size::Byte, M),
        Err(in_u1(unmodelled("changing the word length while the UART is enabled")))
    );
    write(&mut mcu, CR1, PCEN | PS);
    assert_eq!(read(&mut mcu, CR1), PCEN | PS);
}

/// RM0016 rev 14 section 22.7.5 marks R8 rw, but says only that it is "used
/// to store the 9th bit of the received word". A write that keeps it as it
/// is, such as BSET's, is fine.
#[test]
fn writing_r8_is_undefined() {
    let (mut mcu, ren) = uart_with(M, REN);
    let driver = line(&mut mcu);
    bits_send(&mut mcu, driver, ren + 10, DIV, &frame_of(0x100, 9, true));
    run_to(&mut mcu, ren, 12 * DIV);
    assert!(matches!(
        mcu.write(CR1, Size::Byte, M).map_err(of_u1),
        Err(ComponentFault::Peripheral { ref peripheral, fault: PeripheralFault::Undefined { .. } })
            if peripheral == "UART1"
    ));
    write(&mut mcu, CR1, M | R8 | T8);
    assert_eq!(read(&mut mcu, CR1), M | R8 | T8);
}

// ---- clock gate ----

/// RM0016 rev 14 section 9.5: CLK_PCKENR1 bit 3 gates UART1's fMASTER,
/// table 17. What its registers do without a clock is not described.
#[test]
fn uart1_with_its_clock_gated_off_faults() {
    let mut mcu = idle();
    write(&mut mcu, CLK_PCKENR1, 0xF7);
    assert_eq!(
        mcu.read(SR, Size::Byte),
        Err(in_u1(unmodelled("an access with the UART's clock gated off in CLK_PCKENR1")))
    );
}

/// DS5839 rev 13 table 6: the STM8S207's UART1 sends on PA5 and receives on
/// PA4, and table 3: its clock is PCKEN12, where the STM8S103's is PCKEN13.
#[test]
fn on_the_stm8s207_uart1_is_on_pa5_and_pa4_behind_pcken12() {
    let mut mcu = idle_with(Config::new(stm8s207::device()));
    // PA_CR1 makes PA5 push-pull. RM0016 rev 14 section 11.8.1.
    write(&mut mcu, 0x5003, 0x20);
    write(&mut mcu, CLK_PCKENR1, 0xF7);
    write(&mut mcu, BRR1, 0x02);
    write(&mut mcu, CLK_PCKENR1, 0xFB);
    assert_eq!(
        mcu.read(SR, Size::Byte),
        Err(in_chip(
            stm8s207::PART,
            unmodelled("an access with the UART's clock gated off in CLK_PCKENR1")
        ))
    );
    write(&mut mcu, CLK_PCKENR1, 0xFF);
    let ten = mcu.cycles();
    write(&mut mcu, CR2, TEN);
    run_to(&mut mcu, ten, 11 * DIV);
    let write_cycle = mcu.cycles();
    write(&mut mcu, DR, 0x55);
    run_to(&mut mcu, write_cycle, 10 * DIV + 1);
    assert_eq!(changes(&mcu, "PA5", write_cycle), frame_of_0x55(DIV));
    let pa4 = mcu.pad("PA4").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let driver = mcu.nets_mut().driver_add(pa4, bench, Electrical::PLACEHOLDER);
    mcu.drive(driver, Drive::High);
    write(&mut mcu, CR2, TEN | REN);
    let start = mcu.cycles() + DIV;
    bits_send(&mut mcu, driver, start, DIV, &frame(0xA5, true));
    run_to(&mut mcu, start, 10 * DIV);
    assert_eq!(read(&mut mcu, SR) & RXNE, RXNE);
    assert_eq!(read(&mut mcu, DR), 0xA5);
}

/// RM0016 rev 14 section 9.5: "you have to disable properly the peripheral
/// using the appropriate bit, before stopping the corresponding clock".
/// Closing the gate of a UART whose receiver is on is a finding, and of one
/// that is off is not.
#[test]
fn gating_off_the_clock_of_an_enabled_uart1_is_a_finding() {
    let (mut mcu, _) = uart(REN);
    let Err(ComponentFault::Finding { kind, by, .. }) =
        mcu.write(CLK_PCKENR1, Size::Byte, 0xF7).map_err(of_u1)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::ClockStopped, "UART1"));

    let (mut mcu, _) = uart(REN);
    write(&mut mcu, CR2, 0);
    write(&mut mcu, CLK_PCKENR1, 0xF7);
}

/// RM0016 rev 14 section 9.5: clearing PCKEN13 stops fMASTER to UART1 on
/// the STM8S103. A frame that comes and goes behind the closed gate is
/// lost, and the receiver takes the next once the gate opens.
#[test]
fn a_frame_sent_to_a_gated_uart_is_lost() {
    let (mut mcu, _) = uart(REN);
    mcu.sim.allow(FindingKind::ClockStopped);
    let driver = line(&mut mcu);
    write(&mut mcu, CLK_PCKENR1, 0xF7);
    let start = mcu.cycles() + DIV;
    bits_send(&mut mcu, driver, start, DIV, &frame(0x55, true));
    run_to(&mut mcu, start, 11 * DIV);
    write(&mut mcu, CLK_PCKENR1, 0xFF);
    after(&mut mcu, DIV);
    assert_eq!(read(&mut mcu, SR) & RXNE, 0);
    let start = mcu.cycles() + DIV;
    bits_send(&mut mcu, driver, start, DIV, &frame(0xA5, true));
    run_to(&mut mcu, start, 10 * DIV);
    assert_eq!(read(&mut mcu, SR) & RXNE, RXNE);
    assert_eq!(read(&mut mcu, DR), 0xA5);
}

// ---- what is not modelled ----

/// What the model leaves out faults, and the write changes nothing. RM0016
/// rev 14 sections 22.7.5 to 22.7.9, and table 61 for the reserved bits.
#[test]
fn what_is_not_modelled_faults() {
    let mut mcu = idle();
    for (addr, value, what) in [
        (CR1, 1 << 5, "the low-power stop (CR1.UARTD)"),
        (CR2, 1 << 1, "mute mode (CR2.RWU)"),
        (CR2, 1 << 0, "break characters (CR2.SBK)"),
        (CR3, 1 << 7, "setting a reserved bit of CR3"),
        (CR3, 1 << 6, "LIN mode (CR3.LINEN)"),
        (CR3, 0b11 << 4, "1.5 stop bits (smartcard)"),
        (CR3, 0b01 << 4, "the reserved STOP value"),
        (CR3, 1 << 3, "synchronous mode (CR3.CLKEN)"),
        (CR4, 1 << 7, "setting a reserved bit of CR4"),
        (CR4, 1 << 5, "LIN break detection (CR4.LBDIEN, LBDL, LBDF)"),
        (CR5, 1 << 0, "setting a reserved bit of CR5"),
        (CR5, 1 << 5, "smartcard, half-duplex or IrDA mode (CR5)"),
        (CR5, 1 << 3, "smartcard, half-duplex or IrDA mode (CR5)"),
    ] {
        assert_eq!(
            mcu.write(addr, Size::Byte, value),
            Err(in_u1(unmodelled(what))),
            "{addr:#x} {value:#x}"
        );
        assert_eq!(read(&mut mcu, addr), 0);
    }
    assert_eq!(mcu.read(SR, Size::Word), Err(in_u1(unmodelled("an access wider than a byte"))));
}

/// RM0016 rev 14 section 22.7.3: "BRR1 = 00h means UART clock is
/// disabled", whatever BRR2 holds.
#[test]
fn enabling_uart1_with_brr1_0_faults() {
    let mut mcu = idle();
    write(&mut mcu, BRR2, 0xFF);
    write(&mut mcu, BRR1, 0x00);
    assert_eq!(
        mcu.write(CR2, Size::Byte, REN),
        Err(in_u1(unmodelled("the UART's clock disabled by BRR1 = 0")))
    );
    assert_eq!(read(&mut mcu, CR2), 0);
}

/// RM0016 rev 14 section 22.7.3: "the Baud Register value should not be
/// changed during a transaction", and section 22.3.2 note 1: "The TEN bit
/// should not be reset during transmission of data".
#[test]
fn changing_the_baud_rate_or_stopping_the_transmitter_mid_frame_faults() {
    let (mut mcu, ten) = uart(TEN);
    assert_eq!(
        mcu.write(BRR1, Size::Byte, 0x03),
        Err(in_u1(unmodelled("changing the baud rate while the UART is enabled")))
    );
    write(&mut mcu, BRR1, 0x02);
    assert_eq!(
        mcu.write(CR3, Size::Byte, 0b10 << 4),
        Err(in_u1(unmodelled("changing the stop bits while the UART is enabled")))
    );
    assert_eq!(
        mcu.write(CR2, Size::Byte, 0),
        Err(in_u1(unmodelled("disabling the transmitter while it is sending"))),
        "the idle frame"
    );
    run_to(&mut mcu, ten, 11 * DIV);
    write(&mut mcu, DR, 0x55);
    assert_eq!(
        mcu.write(DR, Size::Byte, 0x55).and(mcu.write(DR, Size::Byte, 0x55)),
        Err(in_u1(unmodelled("writing DR while TXE is clear, over the byte waiting to be sent")))
    );
    run_to(&mut mcu, ten, 31 * DIV);
    write(&mut mcu, CR2, 0);
    assert_eq!(
        mcu.write(DR, Size::Byte, 0x55),
        Err(in_u1(unmodelled("writing DR while the transmitter is disabled")))
    );
}

// ---- UART2 and UART3 ----

// The registers of UART2 on the STM8S105 and UART3 on the STM8S207, both at
// 0x5240. DS5855 rev 16 table 8, DS5839 rev 13 table 9.
const X_SR: u32 = 0x5240;
const X_DR: u32 = 0x5241;
const X_BRR1: u32 = 0x5242;
const X_CR2: u32 = 0x5245;
const X_CR3: u32 = 0x5246;
const X_CR5: u32 = 0x5248;
const X_CR6: u32 = 0x5249;
const UART2_GTR: u32 = 0x524A;
const UART2_PSCR: u32 = 0x524B;

/// The model finds each register at the offset its kind's table gives,
/// and nothing anywhere else. RM0016 rev 14 tables 61 to 63.
#[test]
fn each_kind_has_its_registers_where_its_table_puts_them() {
    for kind in [Kind::Uart1, Kind::Uart2, Kind::Uart3] {
        for offset in 0..0x10 {
            let listed = kind.registers().iter().find(|register| register.offset == offset);
            let found = Register::at(kind, offset).map(|register| format!("{register:?}"));
            assert_eq!(
                found.map(|name| name.to_uppercase()).as_deref(),
                listed.map(|register| register.name),
                "{kind:?} at {offset:#x}"
            );
        }
    }
}

/// A chip from `config` with the UART at 0x5240 at bits of [`DIV`] cycles,
/// PD5 push-pull and a serial adapter's TX driving PD6 high.
fn uart_at_0x5240(config: Config) -> (Standalone, DriverId) {
    let mut mcu = idle_with(config);
    let pd_cr1 = read(&mut mcu, PD_CR1);
    write(&mut mcu, PD_CR1, pd_cr1 | 1 << 5);
    write(&mut mcu, X_BRR1, 0x02);
    let driver = line(&mut mcu);
    (mcu, driver)
}

/// Send 0x55 on the UART at 0x5240, which carries it on PD5, and receive
/// 0xA5 from PD6.
fn send_and_receive_at_0x5240(mcu: &mut Standalone, driver: DriverId) {
    assert_eq!(read(mcu, X_SR), TXE | TC);
    let ten = mcu.cycles();
    write(mcu, X_CR2, TEN | REN);
    run_to(mcu, ten, 11 * DIV);
    let write_cycle = mcu.cycles();
    write(mcu, X_DR, 0x55);
    run_to(mcu, write_cycle, 10 * DIV + 1);
    assert_eq!(changes(mcu, "PD5", write_cycle), frame_of_0x55(DIV));
    let start = mcu.cycles() + DIV;
    bits_send(mcu, driver, start, DIV, &frame(0xA5, true));
    run_to(mcu, start, 10 * DIV);
    assert_eq!(read(mcu, X_SR) & RXNE, RXNE);
    assert_eq!(read(mcu, X_DR), 0xA5);
}

/// DS5855 rev 16 tables 5 and 8: the STM8S105's UART2 is at 0x5240, sends
/// on PD5 and receives on PD6, and table 2: its clock is PCKEN13.
#[test]
fn on_the_stm8s105_uart2_is_at_0x5240_on_pd5_and_pd6_behind_pcken13() {
    let (mut mcu, driver) = uart_at_0x5240(Config::new(stm8s105::device()));
    write(&mut mcu, CLK_PCKENR1, 0xF7);
    assert_eq!(
        mcu.read(X_SR, Size::Byte),
        Err(in_chip(
            stm8s105::PART,
            unmodelled_in("UART2", "an access with the UART's clock gated off in CLK_PCKENR1")
        ))
    );
    write(&mut mcu, CLK_PCKENR1, 0xFF);
    send_and_receive_at_0x5240(&mut mcu, driver);
}

/// DS5839 rev 13 tables 6 and 9: the STM8S207's UART3 is at 0x5240, sends
/// on PD5 and receives on PD6, and table 3: its clock is PCKEN13. UART1's
/// faults name UART1, and UART3's UART3.
#[test]
fn on_the_stm8s207_uart3_is_at_0x5240_on_pd5_and_pd6_behind_pcken13() {
    let (mut mcu, driver) = uart_at_0x5240(Config::new(stm8s207::device()));
    write(&mut mcu, CLK_PCKENR1, 0xF3);
    let gated = "an access with the UART's clock gated off in CLK_PCKENR1";
    assert_eq!(
        mcu.read(SR, Size::Byte),
        Err(in_chip(stm8s207::PART, unmodelled_in("UART1", gated)))
    );
    assert_eq!(
        mcu.read(X_SR, Size::Byte),
        Err(in_chip(stm8s207::PART, unmodelled_in("UART3", gated)))
    );
    write(&mut mcu, CLK_PCKENR1, 0xFB);
    send_and_receive_at_0x5240(&mut mcu, driver);
}

/// DS5839 rev 13 table 6: in LQFP32 the STM8S207 has UART3 on PD5 and PD6,
/// but no pins for UART1, neither PA4 nor PA5. Enabling UART1 there is not
/// modelled. Its registers are there all the same.
#[test]
fn enabling_uart1_of_the_stm8s207_in_lqfp32_faults_as_it_has_no_pins() {
    let device = Box::leak(Box::new(stm8s207::part("STM8S207K8T").unwrap()));
    let (mut mcu, driver) = uart_at_0x5240(Config::new(device));
    write(&mut mcu, BRR1, 0x02);
    assert_eq!(read(&mut mcu, SR), TXE | TC);
    for enable in [TEN, REN] {
        let fault = unmodelled("a UART enabled in a package that has no pins for it");
        assert_eq!(
            mcu.write(CR2, Size::Byte, enable),
            Err(in_chip("STM8S207K8T", fault)),
            "{enable:#04x}"
        );
    }
    assert_eq!(read(&mut mcu, CR2), 0);
    send_and_receive_at_0x5240(&mut mcu, driver);
}

/// RM0016 rev 14 section 22.7.1: RXNE "is cleared by a read to the
/// UART_DR register. In UART2 and UART3, it can also be cleared by writing
/// 0". The next byte then arrives without an overrun.
#[test]
fn on_uart2_and_uart3_writing_0_to_rxne_clears_it() {
    for device in [stm8s105::device(), stm8s207::device()] {
        let (mut mcu, driver) = uart_at_0x5240(Config::new(device));
        let ren = mcu.cycles();
        write(&mut mcu, X_CR2, REN);
        bits_send(&mut mcu, driver, ren + 10, DIV, &frame(0x12, true));
        run_to(&mut mcu, ren, 11 * DIV);
        assert_eq!(read(&mut mcu, X_SR), TXE | TC | RXNE);
        // TC is rc_w0 too: writing 1 keeps it.
        write(&mut mcu, X_SR, TC);
        assert_eq!(read(&mut mcu, X_SR), TXE | TC);
        bits_send(&mut mcu, driver, ren + 12 * DIV, DIV, &frame(0x34, true));
        run_to(&mut mcu, ren, 23 * DIV);
        assert_eq!(read(&mut mcu, X_SR), TXE | TC | RXNE);
        assert_eq!(read(&mut mcu, X_DR), 0x34);
    }
}

/// RM0016 rev 14 table 62: UART2 has CR6 at 0x09, and GTR and PSCR after
/// it. Section 22.7.10: CR6 is LIN slave mode's, which faults, with LHDF
/// and LSF rc_w0 and clear without it. Section 22.7.9: UART2 has no HDSEL.
#[test]
fn uart2s_cr5_and_cr6_fault_on_what_is_not_modelled_and_gtr_and_pscr_follow() {
    let mut mcu = idle_with(Config::new(stm8s105::device()));
    write(&mut mcu, UART2_GTR, 0x12);
    write(&mut mcu, UART2_PSCR, 0x34);
    assert_eq!((read(&mut mcu, UART2_GTR), read(&mut mcu, UART2_PSCR)), (0x12, 0x34));
    write(&mut mcu, X_CR6, 0b11);
    for (addr, value, what) in [
        (X_CR5, 1 << 3, "setting CR5.HDSEL, which UART2 does not have"),
        (X_CR5, 1 << 5, "smartcard or IrDA mode (CR5)"),
        (X_CR5, 1 << 1, "smartcard or IrDA mode (CR5)"),
        (X_CR5, 1 << 0, "setting a reserved bit of CR5"),
        (X_CR6, 1 << 5, "LIN slave mode (CR6.LDUM, LSLV, LASE, LHDIEN)"),
        (X_CR6, 1 << 7, "LIN slave mode (CR6.LDUM, LSLV, LASE, LHDIEN)"),
        (X_CR6, 1 << 6, "setting a reserved bit of CR6"),
        (X_CR6, 1 << 3, "setting a reserved bit of CR6"),
    ] {
        let fault = Err(in_chip(stm8s105::PART, unmodelled_in("UART2", what)));
        assert_eq!(mcu.write(addr, Size::Byte, value), fault, "{addr:#x} {value:#x}");
        assert_eq!(read(&mut mcu, addr), 0);
    }
}

/// RM0016 rev 14 table 63: UART3 has no CR5, GTR or PSCR, and CR6 at 0x09.
/// Section 22.7.7: CR3's CLKEN, CPOL, CPHA and LBCL are "not available for
/// UART3".
#[test]
fn uart3_has_no_cr5_gtr_pscr_or_clock_bits() {
    let mut mcu = idle_with(Config::new(stm8s207::device()));
    let addr = X_CR5;
    assert_eq!(
        mcu.read(addr, Size::Byte),
        Err(in_chip(stm8s207::PART, named("UART3", PeripheralFault::BadDataAddress { addr })))
    );
    for addr in [UART2_GTR, UART2_PSCR] {
        assert_eq!(
            mcu.read(addr, Size::Byte),
            Err(in_chip(stm8s207::PART, ComponentFault::BadDataAddress { addr }))
        );
    }
    assert_eq!(read(&mut mcu, X_CR6), 0);
    assert_eq!(
        mcu.write(X_CR6, Size::Byte, 1 << 5),
        Err(in_chip(
            stm8s207::PART,
            unmodelled_in("UART3", "LIN slave mode (CR6.LDUM, LSLV, LASE, LHDIEN)")
        ))
    );
    let what = "setting CR3.CLKEN, CPOL, CPHA or LBCL, which UART3 does not have";
    for bit in 0..4 {
        assert_eq!(
            mcu.write(X_CR3, Size::Byte, 1 << bit),
            Err(in_chip(stm8s207::PART, unmodelled_in("UART3", what)))
        );
    }
    write(&mut mcu, X_CR3, 0b10 << 4);
    assert_eq!(read(&mut mcu, X_CR3), 0b10 << 4);
}

/// The receiver reads RX by its voltage. 2.5 V on the chip on 5 V is above
/// VIL, at most 0.3 VDD, and below VIH, at least 0.7 VDD, by DS6120 rev 15
/// table 38, so a data bit there is a finding.
#[test]
fn a_data_bit_between_the_thresholds_is_a_finding() {
    let (mut mcu, ren) = uart(REN);
    mcu.volts_set(5.0);
    let (pd6, gnd) = (mcu.pad("PD6").unwrap(), mcu.rails.gnd);
    let source = mcu.sim.source_add(pd6, gnd, 5.0);
    run_to(&mut mcu, ren, 10);
    mcu.sim.source_set(source, 0.0);
    after(&mut mcu, DIV);
    mcu.sim.source_set(source, 2.5);
    let end = mcu.time_of_cycle(mcu.cycles() + 10 * DIV);
    let fault = of_u1(mcu.advance_to(end).unwrap_err());
    let ComponentFault::Finding { kind, net, by, .. } = fault else { panic!("{fault}") };
    let expected = (FindingKind::UnknownInput, Some("PD6".into()), "a UART's receiver");
    assert_eq!((kind, net, by), expected);
}
