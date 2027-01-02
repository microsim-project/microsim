use microsim_arm::mcu::{Mcu, Standalone};
use microsim_arm::scs::exception::IRQ0;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};

use crate::tests::{config, crystal_add, in_u1, release, rom_with};

const SPI0: u32 = 0x4003_C000;
const SPI1: u32 = 0x4004_0000;
const IO_BANK0: u32 = 0x4001_4000;
const PADS_BANK0: u32 = 0x4001_C000;
const RESETS: u32 = 0x4000_C000;
const CLK_PERI_CTRL: u32 = 0x4000_8048;
const CLK_SYS_DIV: u32 = 0x4000_8040;

const CR0: u32 = 0x00;
const CR1: u32 = 0x04;
const DR: u32 = 0x08;
const SR: u32 = 0x0C;
const CPSR: u32 = 0x10;
const IMSC: u32 = 0x14;
const RIS: u32 = 0x18;
const MIS: u32 = 0x1C;
const ICR: u32 = 0x20;
const DMACR: u32 = 0x24;

// SSPCR0 (table 518).
const SPH: u32 = 1 << 7;
const SPO: u32 = 1 << 6;
/// DSS for 4 bits and for 8.
const BITS4: u32 = 3;
const BITS8: u32 = 7;
// SSPCR1 (table 519).
const SSE: u32 = 1 << 1;
// SSPSR (table 521).
const BSY: u32 = 1 << 4;
const RFF: u32 = 1 << 3;
const RNE: u32 = 1 << 2;
const TNF: u32 = 1 << 1;
const TFE: u32 = 1 << 0;
// The interrupts (tables 523 to 526).
const TX: u32 = 1 << 3;
const RX: u32 = 1 << 2;
const RT: u32 = 1 << 1;
const ROR: u32 = 1 << 0;

/// SPI0_IRQ (table 81).
const IRQ: u32 = 18;
/// The function of an SPI (table 280).
const F1: u32 = 1;

/// The cycles of the system clock in half a bit, with CPSDVSR 2 and SCR
/// 1, and `clk_peri` the system clock.
const HALF: u64 = 2;
/// The cycles of `clk_peri` from a write of SSPDR to the frame, as an RP2040 B1
/// has them.
const TO_START: u64 = 2;

/// A chip with a crystal of 4 MHz whose ROM loops, so that time passes, with
/// `pins` on the board's nets. `clk_peri` is the system clock, of 6.5 MHz.
/// SPI0, SPI1 and the user bank's pads are out of reset, and GPIO0 to GPIO3 are
/// SPI0's RX, CSn, SCK and TX.
fn chip_with(sim: Sim, pins: &[(&str, NetId)], rails: Rails) -> Standalone {
    let mut sim = sim;
    // nop, and a branch back to it.
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let chip = Mcu::builder("U1", config(&rom));
    let chip = pins.iter().fold(chip, |chip, &(pin, net)| chip.pad(pin, net));
    let id = chip.rails(rails).build(&mut sim).unwrap();
    let mut chip = Standalone { sim, id, rails };
    crystal_add(&mut chip, Crystal::new(Frequency::from_mhz(4)));
    write(&mut chip, CLK_PERI_CTRL, 1 << 11);
    for name in ["SPI0", "SPI1", "IO_BANK0", "PADS_BANK0"] {
        release(&mut chip, name);
    }
    for pin in 0..4 {
        function(&mut chip, pin, F1);
    }
    // clk_peri has its first edge at the next of the system clock's.
    let cycle = chip.cycles();
    run_to(&mut chip, cycle + 1);
    chip
}

/// [`chip_with`] with nothing on the board.
fn chip() -> Standalone {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    chip_with(sim, &[], rails)
}

/// [`chip_with`] with RX wired to TX on the board.
fn looped() -> Standalone {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let wire = sim.net_add("MOSI_MISO");
    chip_with(sim, &[("GPIO0", wire), ("GPIO3", wire)], rails)
}

/// [`chip_with`] with a host on the board that drives RX low.
fn chip_with_host() -> (Standalone, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let wire = sim.net_add("MISO");
    let host =
        sim.component_build("bench", None).on(rails).driver_add(wire, Electrical::PLACEHOLDER);
    sim.drive(host, Drive::Low);
    (chip_with(sim, &[("GPIO0", wire)], rails), host)
}

/// Give GPIO `pin` the function `function` (table 286).
fn function(chip: &mut Standalone, pin: u32, function: u32) {
    write(chip, IO_BANK0 + 4 + 8 * pin, function);
}

/// Set SPI0 up with `cr0`, CPSDVSR 2 and SCR 1, and enable it.
fn enable(chip: &mut Standalone, cr0: u32) {
    write(chip, SPI0 + CPSR, 2);
    write(chip, SPI0 + CR0, 1 << 8 | cr0);
    write(chip, SPI0 + CR1, SSE);
}

/// Write `data` to SPI0's transmit FIFO. Returns the cycle at which its frame
/// starts, if `clk_peri` is the system clock and the SPI idle.
fn send(chip: &mut Standalone, data: u32) -> u64 {
    let cycle = chip.cycles();
    write(chip, SPI0 + DR, data);
    cycle + TO_START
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

/// CSn, SCK and TX, GPIO1 to GPIO3, at each edge of `cycles` from `from`
/// on, after running until then.
fn waves(chip: &mut Standalone, from: u64, cycles: u64) -> [String; 3] {
    run_to(chip, from + cycles + 1);
    [1, 2, 3].map(|pin| wave(chip, pin, from, cycles))
}

fn unmodelled(what: &'static str) -> Fault {
    let fault = PeripheralFault::Unmodelled { what };
    in_u1(ComponentFault::Peripheral { peripheral: "SPI0".into(), fault })
}

/// The registers after reset.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 518 to 527: all reset to 0
/// but SSPSR, with TNF and TFE, and SSPRIS, with TXRIS.
#[test]
fn after_reset_the_registers_have_their_reset_values() {
    let mut chip = chip();
    for spi in [SPI0, SPI1] {
        let registers = [CR0, CR1, SR, CPSR, IMSC, RIS, MIS, DMACR]
            .map(|register| read(&mut chip, spi + register));
        assert_eq!(registers, [0, 0, TNF | TFE, 0, 0, TX, 0, 0]);
    }
}

/// The identification registers read as the PL022's.
///
/// RP2040-datasheet build 4c5ccacb2c2f tables 528 to 535.
#[test]
fn the_identification_registers_read_as_a_pl022() {
    let mut chip = chip();
    let ids = [0xFE0, 0xFE4, 0xFE8, 0xFEC, 0xFF0, 0xFF4, 0xFF8, 0xFFC]
        .map(|register| read(&mut chip, SPI0 + register));
    assert_eq!(ids, [0x22, 0x10, 0x34, 0x00, 0x0D, 0xF0, 0x05, 0xB1]);
    let what = "a write to a read-only register";
    assert_eq!(chip.write(SPI0 + 0xFE0, Size::Word, 0), Err(unmodelled(what)));
}

/// The least significant bit of CPSDVSR reads as 0.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 522: "The least significant
/// bit always returns zero on reads."
#[test]
fn the_prescale_divisor_is_even() {
    let mut chip = chip();
    write(&mut chip, SPI0 + CPSR, 0x1FF);
    assert_eq!(read(&mut chip, SPI0 + CPSR), 0xFE);
}

/// Between frames, SCK is low, CSn high and TX low, with SPO 0.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.10: "the SSPCLKOUT
/// signal is forced LOW", "the SSPFSSOUT signal is forced HIGH" and "the
/// transmit data line SSPTXD is arbitrarily forced LOW". Table 280:
/// function 1 of GPIO1 is SPI0 CSn, of GPIO2 SPI0 SCK and of GPIO3 SPI0
/// TX.
#[test]
fn an_idle_spi_has_sck_low_csn_high_and_tx_low() {
    let mut chip = chip();
    let at = chip.cycles();
    assert_eq!(waves(&mut chip, at, 4), ["HHHH", "LLLL", "LLLL"]);
}

/// SPO 1 holds SCK high between frames, once the SPI is enabled. Before, SCK is
/// low.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.9.1: "If the SPO
/// clock polarity control bit is HIGH, a steady state HIGH value is placed
/// on the SSPCLKOUT pin when data is not being transferred." That SCK is low
/// while the SPI is disabled is an RP2040 B1's, measured before it is enabled.
#[test]
fn spo_holds_sck_high_between_frames() {
    let mut chip = chip();
    write(&mut chip, SPI0 + CR0, SPO | BITS8);
    let at = chip.cycles();
    assert_eq!(waves(&mut chip, at, 4)[1], "LLLL");
    enable(&mut chip, SPO | BITS8);
    let at = chip.cycles();
    assert_eq!(waves(&mut chip, at, 4)[1], "HHHH");
    write(&mut chip, SPI0 + CR1, 0);
    let at = chip.cycles();
    assert_eq!(waves(&mut chip, at, 4)[1], "LLLL");
}

/// A frame starts two cycles after the write of SSPDR that gives the SPI its
/// word.
///
/// The datasheet does not say. Measured on an RP2040 B1.
#[test]
fn a_frame_starts_two_cycles_after_the_write() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    let at = chip.cycles();
    write(&mut chip, SPI0 + DR, 0);
    assert_eq!(waves(&mut chip, at, 4)[0], "HHLL");
}

/// A frame starts with a pulse of the prescaler, which comes every half of
/// CPSDVSR from the SPI's enabling.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.2.3 has the prescaler
/// "free-running". Measured on an RP2040 B1 with CPSDVSR 2, 4 and 8.
#[test]
fn a_frame_starts_with_a_pulse_of_the_prescaler() {
    for period in [1, 2, 4] {
        for late in 0..8 {
            let mut chip = chip();
            write(&mut chip, SPI0 + CPSR, 2 * period as u32);
            write(&mut chip, SPI0 + CR0, BITS4);
            write(&mut chip, SPI0 + CR1, SSE);
            let first = chip.cycles() + 1;
            run_to(&mut chip, first + 4 + late);
            let ready = send(&mut chip, 0);
            let csn = &waves(&mut chip, ready, 10)[0];
            let pulse = first + (ready - first).next_multiple_of(period);
            assert_eq!(csn.find('L'), Some((pulse - ready) as usize), "{period}, {late}");
        }
    }
}

/// TX goes low half a bit after the last capture, half a bit before CSn goes
/// high, whatever the last bit is.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.10 has TX low in "idle
/// periods", and does not say from when. Measured on an RP2040 B1.
#[test]
fn tx_goes_low_before_csn_goes_high() {
    for cr0 in [0, SPH] {
        let mut chip = chip();
        enable(&mut chip, cr0 | BITS4);
        let at = send(&mut chip, 0b0001);
        let [csn, _, tx] = waves(&mut chip, at, 22);
        assert_eq!(csn, "LLLLLLLLLLLLLLLLLLLLHH", "SSPCR0 {cr0:#x}");
        assert_eq!(tx, "LLLLLLLLLLLLLLHHHHLLLL", "SSPCR0 {cr0:#x}");
    }
}

/// A frame with SPO 0 and SPH 0: TX has the MSB half a bit after CSn goes
/// low, and SCK rises half a bit later, to capture it. CSn goes high a bit
/// after the last capture.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.10: "One-half
/// SSPCLKOUT period later, valid master data is transferred to the SSPTXD
/// pin. Now that both the master and slave data have been set, the
/// SSPCLKOUT master clock pin goes HIGH after one additional half
/// SSPCLKOUT period. The data is now captured on the rising and
/// propagated on the falling edges", and "the SSPFSSOUT line is returned
/// to its idle HIGH state one SSPCLKOUT period after the last bit has been
/// captured." Section 4.4.3.7: "transmitted starting with the MSB".
#[test]
fn a_frame_with_sph_0_captures_on_the_first_edge() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    let at = send(&mut chip, 0b1010);
    assert_eq!(
        waves(&mut chip, at, 22),
        ["LLLLLLLLLLLLLLLLLLLLHH", "LLLLHHLLHHLLHHLLHHLLLL", "LLHHHHLLLLHHHHLLLLLLLL",]
    );
}

/// A frame with SPO 0 and SPH 1: SCK rises half a bit after CSn goes low,
/// with the MSB on TX, and data is captured on its falling edges.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.11: "After an
/// additional one half SSPCLKOUT period, both master and slave valid data
/// is enabled onto their respective transmission lines. At the same time,
/// the SSPCLKOUT is enabled with a rising edge transition. Data is then
/// captured on the falling edges and propagated on the rising edges".
#[test]
fn a_frame_with_sph_1_captures_on_the_second_edge() {
    let mut chip = chip();
    enable(&mut chip, SPH | BITS4);
    let at = send(&mut chip, 0b1010);
    assert_eq!(
        waves(&mut chip, at, 22),
        ["LLLLLLLLLLLLLLLLLLLLHH", "LLHHLLHHLLHHLLHHLLLLLL", "LLHHHHLLLLHHHHLLLLLLLL",]
    );
}

/// SPO 1 inverts SCK, with SPH 0 and with SPH 1.
///
/// RP2040-datasheet build 4c5ccacb2c2f sections 4.4.3.12 and 4.4.3.13:
/// with SPH 0 "the SSPCLKOUT master clock pin becomes LOW after one
/// additional half SSPCLKOUT period", and with SPH 1 "the SSPCLKOUT is
/// enabled with a falling edge transition".
#[test]
fn spo_inverts_sck() {
    for (cr0, sck) in [(SPO, "HHHHLLHHLLHHLLHHLLHHHH"), (SPO | SPH, "HHLLHHLLHHLLHHLLHHHHHH")] {
        let mut chip = chip();
        enable(&mut chip, cr0 | BITS4);
        let at = send(&mut chip, 0b1010);
        assert_eq!(waves(&mut chip, at, 22)[1], sck, "SSPCR0 {cr0:#x}");
    }
}

/// The bit rate is `clk_peri` divided by CPSDVSR × (1 + SCR).
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.6.1: "The clock is
/// first divided by an even prescale value CPSDVSR in the range 2-254
/// [...] The clock is divided again by a value in the range 1-256, that is
/// 1 + SCR". With CPSDVSR 4 and SCR 2 a bit lasts 12 cycles of the system
/// clock, which is `clk_peri`.
#[test]
fn the_bit_rate_is_clk_peri_divided_by_cpsdvsr_and_one_more_than_scr() {
    let mut chip = chip();
    write(&mut chip, SPI0 + CPSR, 4);
    write(&mut chip, SPI0 + CR0, 2 << 8 | BITS4);
    write(&mut chip, SPI0 + CR1, SSE);
    // The frame starts with a pulse of the prescaler, one every other cycle.
    let pulses_from = chip.cycles() + 1;
    let ready = send(&mut chip, 0);
    let at = pulses_from + (ready - pulses_from).next_multiple_of(2);
    let sck = &waves(&mut chip, at, 60)[1];
    assert_eq!(sck, &("L".repeat(12) + &"HHHHHHLLLLLL".repeat(4)));
}

/// A frame receives RX at its captures, MSB first, here from a board that
/// wires TX to RX.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.10: "The data is now
/// captured on the rising and propagated on the falling edges", and
/// section 4.4.3.11 the other way round with SPH 1. Table 280: function 1
/// of GPIO0 is SPI0 RX.
#[test]
fn a_frame_receives_rx_at_its_captures() {
    for cr0 in [0, SPH, SPO, SPO | SPH] {
        let mut chip = looped();
        enable(&mut chip, cr0 | BITS8);
        let at = send(&mut chip, 0xA5);
        run_to(&mut chip, at + 40);
        assert_eq!(read(&mut chip, SPI0 + DR), 0xA5, "SSPCR0 {cr0:#x}");
    }
}

/// With no pin as its RX, an SPI receives zeroes.
// The datasheet does not say. Section 2.19.2: "If the same peripheral
// input is connected to multiple GPIOs, the peripheral sees the logical OR
// of these GPIO inputs", of which there are none.
#[test]
fn without_an_rx_pin_an_spi_receives_zeroes() {
    let mut chip = looped();
    function(&mut chip, 0, 31);
    enable(&mut chip, BITS8);
    let at = send(&mut chip, 0xA5);
    run_to(&mut chip, at + 40);
    assert_eq!(read(&mut chip, SPI0 + DR), 0);
}

/// RX that a host on the board drives high is received as ones.
#[test]
fn an_spi_receives_what_the_board_drives() {
    let (mut chip, host) = chip_with_host();
    chip.sim.drive(host, Drive::High);
    enable(&mut chip, BITS8);
    let at = send(&mut chip, 0);
    run_to(&mut chip, at + 40);
    assert_eq!(read(&mut chip, SPI0 + DR), 0xFF);
}

/// RX from a pad with its input disabled is low.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 346: IE, bit 6 of a pad's
/// control, is "Input enable". What a peripheral gets from a pad without
/// it, the datasheet does not say. On an RP2040 B1 INTOPERI of GPIOx_STATUS
/// is clear then.
#[test]
fn rx_from_a_pad_with_its_input_disabled_is_low() {
    let (mut chip, host) = chip_with_host();
    chip.sim.drive(host, Drive::High);
    write(&mut chip, PADS_BANK0 + 0x04, 0x16);
    enable(&mut chip, BITS8);
    let at = send(&mut chip, 0);
    run_to(&mut chip, at + 40);
    assert_eq!(read(&mut chip, SPI0 + DR), 0);
}

/// With SPH 1, the words of the transmit FIFO follow each other with CSn
/// held low.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.11: "For continuous
/// back-to-back transfers, the SSPFSSOUT pin is held LOW between
/// successive data words and termination is the same as that of the single
/// word transfer."
#[test]
fn with_sph_1_csn_stays_low_between_words() {
    let mut chip = chip();
    enable(&mut chip, SPH | BITS4);
    write(&mut chip, SPI0 + CR1, 0);
    write(&mut chip, SPI0 + DR, 0b1111);
    write(&mut chip, SPI0 + DR, 0b0000);
    let at = chip.cycles() + TO_START;
    write(&mut chip, SPI0 + CR1, SSE);
    let [csn, sck, tx] = waves(&mut chip, at, 38);
    assert_eq!(csn, "L".repeat(36) + "HH");
    assert_eq!(sck, "LL".to_string() + &"HHLL".repeat(8) + "LLLL");
    assert_eq!(tx, "LL".to_string() + &"H".repeat(16) + &"L".repeat(20));
}

/// With SPH 0, CSn goes high between words, for half a bit.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.10: "in the case of
/// continuous back-to-back transmissions, the SSPFSSOUT signal must be
/// pulsed HIGH between each data word transfer." For how long, it does not say.
/// On an RP2040 B1 it is a cycle with two cycles to a bit.
#[test]
fn with_sph_0_csn_pulses_high_between_words() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    write(&mut chip, SPI0 + CR1, 0);
    write(&mut chip, SPI0 + DR, 0b1111);
    write(&mut chip, SPI0 + DR, 0b1111);
    let at = chip.cycles() + TO_START;
    write(&mut chip, SPI0 + CR1, SSE);
    let csn = &waves(&mut chip, at, 44)[0];
    assert_eq!(csn, &("L".repeat(20) + "HH" + &"L".repeat(20) + "HH"));
}

/// BSY is set while a frame is on the line or the transmit FIFO has a
/// word, and the FIFOs' flags follow them.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 521: BSY is "currently
/// transmitting and/or receiving a frame or the transmit FIFO is not
/// empty".
#[test]
fn the_status_follows_the_frame_and_the_fifos() {
    let mut chip = chip();
    write(&mut chip, SPI0 + DR, 1);
    assert_eq!(read(&mut chip, SPI0 + SR), BSY | TNF, "a word waits, disabled");
    enable(&mut chip, BITS4);
    let at = chip.cycles();
    run_to(&mut chip, at + 4);
    assert_eq!(read(&mut chip, SPI0 + SR), BSY | TNF | TFE, "on the line");
    run_to(&mut chip, at + 4 * HALF * 4 + 2);
    assert_eq!(read(&mut chip, SPI0 + SR), RNE | TNF | TFE, "received");
    write(&mut chip, SPI0 + CR1, 0);
    for word in 0..8 {
        write(&mut chip, SPI0 + DR, word);
    }
    assert_eq!(read(&mut chip, SPI0 + SR) & (TNF | TFE), 0, "full");
}

/// The receive FIFO holds 8 words, and RFF says it is full.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.2.5: "The common
/// receive FIFO is a 16-bit wide, 8-locations deep memory buffer."
#[test]
fn the_receive_fifo_holds_eight_words() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    for _ in 0..8 {
        write(&mut chip, SPI0 + DR, 0);
    }
    let at = chip.cycles();
    run_to(&mut chip, at + 8 * 24 + 10);
    assert_eq!(read(&mut chip, SPI0 + SR), RFF | RNE | TNF | TFE);
    assert_eq!(read(&mut chip, SPI0 + RIS) & ROR, 0);
}

/// The transmit interrupt is raised while the transmit FIFO has four words
/// or fewer, whether the SPI is enabled or not.
///
/// ARM DDI0194H section 3.4.2: "The transmit interrupt is asserted when
/// there are four or fewer valid entries in the transmit FIFO. The
/// transmitter interrupt SSPTXINTR is not qualified with the PrimeCell SSP
/// enable signal". RP2040-datasheet build 4c5ccacb2c2f table 523 has it as
/// "half empty or less".
#[test]
fn the_transmit_interrupt_is_raised_at_four_words_or_fewer() {
    let mut chip = chip();
    for word in 0..4 {
        write(&mut chip, SPI0 + DR, word);
    }
    assert_eq!(read(&mut chip, SPI0 + RIS), TX);
    write(&mut chip, SPI0 + DR, 4);
    assert_eq!(read(&mut chip, SPI0 + RIS), 0);
    enable(&mut chip, BITS4);
    let at = chip.cycles();
    run_to(&mut chip, at + 2);
    assert_eq!(read(&mut chip, SPI0 + RIS), TX);
}

/// The receive interrupt is raised while the receive FIFO has four words
/// or more.
///
/// ARM DDI0194H section 3.4.1: "The receive interrupt is asserted when
/// there are four or more valid entries in the receive FIFO."
/// RP2040-datasheet build 4c5ccacb2c2f table 523 has "half full or less".
#[test]
fn the_receive_interrupt_is_raised_at_four_words_or_more() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    for word in 0..4 {
        write(&mut chip, SPI0 + DR, word);
    }
    let at = chip.cycles();
    run_to(&mut chip, at + 3 * 24);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RX, 0, "three words");
    run_to(&mut chip, at + 4 * 24);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RX, RX, "four");
    read(&mut chip, SPI0 + DR);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RX, 0, "three again");
}

/// A word received with the receive FIFO full is lost and raises the
/// overrun interrupt, which SSPICR clears.
///
/// ARM DDI0194H section 3.4.3: "The receive overrun interrupt SSPORINTR is
/// asserted when the FIFO is already full and an additional data frame is
/// received, causing an overrun of the FIFO. Data is over-written in the
/// receive shift register, but not the FIFO." RP2040-datasheet build
/// 4c5ccacb2c2f table 526: RORIC "Clears the SSPRORINTR interrupt".
#[test]
fn a_word_into_a_full_receive_fifo_is_an_overrun() {
    let (mut chip, host) = chip_with_host();
    enable(&mut chip, BITS4);
    for _ in 0..8 {
        write(&mut chip, SPI0 + DR, 0);
    }
    let at = chip.cycles();
    run_to(&mut chip, at + 8 * 24);
    chip.sim.drive(host, Drive::High);
    write(&mut chip, SPI0 + DR, 0);
    let at = chip.cycles();
    run_to(&mut chip, at + 24);
    assert_eq!(read(&mut chip, SPI0 + RIS) & ROR, ROR);
    let words: Vec<_> = (0..8).map(|_| read(&mut chip, SPI0 + DR)).collect();
    assert_eq!(words, [0; 8], "the ninth word is lost");
    write(&mut chip, SPI0 + ICR, 1);
    assert_eq!(read(&mut chip, SPI0 + RIS) & ROR, 0);
}

/// The receive timeout interrupt is raised when the receive FIFO has words
/// and the SPI has been idle for 32 bits. Reading the FIFO empty clears it,
/// and so does RTIC.
///
/// ARM DDI0194H section 3.4.4: "The receive timeout interrupt is asserted
/// when the receive FIFO is not empty and the PrimeCell SSP has remained
/// idle for a fixed 32 bit period. [...] This interrupt is deasserted if
/// the receive FIFO becomes empty by subsequent reads, or if new data is
/// received on SSPRXD. It can also be cleared by writing to the RTIC bit
/// in the SSPICR register."
// Where the 32 bits begin, the manual does not say. The model counts them
// from CSn going high.
#[test]
fn the_receive_timeout_is_raised_after_32_idle_bits() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    let at = send(&mut chip, 0);
    let end = at + 10 * HALF;
    run_to(&mut chip, end + 64 * HALF - 1);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RT, 0);
    run_to(&mut chip, end + 64 * HALF + 1);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RT, RT);
    read(&mut chip, SPI0 + DR);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RT, 0, "read empty");
    let at = send(&mut chip, 0);
    run_to(&mut chip, at + 10 * HALF + 64 * HALF + 1);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RT, RT);
    write(&mut chip, SPI0 + ICR, 2);
    assert_eq!(read(&mut chip, SPI0 + RIS) & RT, 0, "RTIC");
}

/// An interrupt that is raised and not masked is requested from SPI0_IRQ,
/// from the edge after it is raised.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.2.7: "A combined
/// interrupt output is generated as an OR function of the individual
/// interrupt requests." Table 81: SPI0_IRQ is 18.
#[test]
fn an_unmasked_interrupt_is_requested() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    write(&mut chip, SPI0 + IMSC, RX);
    for word in 0..4 {
        write(&mut chip, SPI0 + DR, word);
    }
    assert_eq!(read(&mut chip, SPI0 + MIS), 0);
    let at = chip.cycles();
    run_to(&mut chip, at + 4 * 24 + 4);
    assert_eq!(read(&mut chip, SPI0 + MIS), RX);
    let now = chip.cycles();
    run_to(&mut chip, now + 4);
    assert!(chip.cpu.scs.is_pending(IRQ0 + IRQ));
    write(&mut chip, SPI0 + IMSC, TX);
    assert_eq!(read(&mut chip, SPI0 + MIS), TX);
}

/// SSPDMACR keeps its bits.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 527: TXDMAE is bit 1 and
/// RXDMAE bit 0.
#[test]
fn dmacr_keeps_its_bits() {
    let mut chip = chip();
    write(&mut chip, SPI0 + DMACR, 0xFF);
    assert_eq!(read(&mut chip, SPI0 + DMACR), 3);
}

/// SPI1 is on GPIO8 to GPIO11, and SPI0 again on GPIO16 to GPIO19.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 280: function 1 of GPIO10 is
/// SPI1 SCK, and of GPIO18 SPI0 SCK.
#[test]
fn the_pins_of_each_spi_are_as_table_280_has_them() {
    let mut chip = chip();
    for pin in [10, 18] {
        function(&mut chip, pin, F1);
    }
    write(&mut chip, SPI1 + CPSR, 2);
    write(&mut chip, SPI1 + CR0, SPO | BITS8);
    write(&mut chip, SPI1 + CR1, SSE);
    let at = chip.cycles();
    run_to(&mut chip, at + 2);
    assert_eq!([wave(&chip, 10, at + 1, 1), wave(&chip, 18, at + 1, 1)], ["H", "L"]);
}

/// RESETS puts the SPI back as after reset, with its outputs idle, even in
/// the middle of a frame.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 203: SPI0 is bit 16 of RESET.
#[test]
fn a_reset_ends_a_frame() {
    let mut chip = chip();
    enable(&mut chip, SPO | BITS8);
    let at = send(&mut chip, 0xFF);
    run_to(&mut chip, at + 8);
    write(&mut chip, RESETS + 0x2000, 1 << 16);
    release(&mut chip, "SPI0");
    let reset = chip.cycles();
    assert_eq!(waves(&mut chip, reset, 40), ["H".repeat(40), "L".repeat(40), "L".repeat(40)]);
    assert_eq!(read(&mut chip, SPI0 + CR0), 0);
    assert_eq!(read(&mut chip, SPI0 + SR), TNF | TFE);
}

/// A frame after a reset that ended another is sent as the first one was, at
/// once.
#[test]
fn a_frame_after_a_reset_waits_for_none_before_it() {
    let mut chip = chip();
    enable(&mut chip, BITS8);
    let at = send(&mut chip, 0xA5);
    let first = waves(&mut chip, at, 50);
    // At each half of a bit, and in the time between frames.
    for ahead in 1..2 * HALF * 11 {
        let at = send(&mut chip, 0xFF);
        run_to(&mut chip, at + ahead);
        write(&mut chip, RESETS + 0x2000, 1 << 16);
        run_to(&mut chip, at + ahead + 1);
        release(&mut chip, "SPI0");
        enable(&mut chip, BITS8);
        let at = send(&mut chip, 0xA5);
        assert_eq!(waves(&mut chip, at, 50), first, "{ahead}");
    }
}

/// Table 81: SPI0_IRQ is 18.
#[test]
fn an_spi_in_reset_requests_no_interrupt() {
    let mut chip = chip();
    enable(&mut chip, BITS8);
    write(&mut chip, SPI0 + IMSC, TX);
    crate::tests::assert_drops_its_interrupt(&mut chip, "SPI0", IRQ);
}

/// Slave mode, loopback and the frame formats other than Motorola's fault.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 519: MS is bit 2 and LBM bit
/// 0. Table 518: FRF is bits 5 and 4.
#[test]
fn slave_mode_loopback_and_other_formats_are_not_modelled() {
    let mut chip = chip();
    let cases = [
        (CR1, 1 << 2, "slave mode (MS)"),
        (CR1, 1, "loopback (LBM)"),
        (CR0, 1 << 4, "the TI synchronous serial frame format (FRF)"),
        (CR0, 2 << 4, "the National Microwire frame format (FRF)"),
        (CR0, 3 << 4, "a reserved frame format (FRF)"),
    ];
    for (register, value, what) in cases {
        assert_eq!(chip.write(SPI0 + register, Size::Word, value), Err(unmodelled(what)));
    }
}

/// Enabling the SPI with a reserved data size or a prescale divisor of less
/// than 2 faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 518: DSS 0 to 2 are
/// "Reserved, undefined operation". Table 522: CPSDVSR "Must be an even
/// number from 2-254".
#[test]
fn enabling_without_a_valid_setup_is_not_modelled() {
    let mut chip = chip();
    let enabling = |chip: &mut Standalone| chip.write(SPI0 + CR1, Size::Word, SSE);
    assert_eq!(enabling(&mut chip), Err(unmodelled("a reserved data size (DSS)")));
    write(&mut chip, SPI0 + CR0, BITS8);
    let what = "a clock prescale divisor (CPSDVSR) of less than 2";
    assert_eq!(enabling(&mut chip), Err(unmodelled(what)));
}

/// Enabling the SPI with `clk_peri` faster than the system clock faults.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.4: "The frequency of
/// SSPCLK must be less than or equal to that of PCLK."
#[test]
fn a_clk_peri_faster_than_clk_sys_is_not_modelled() {
    let mut chip = chip();
    // The ring oscillator as the source of clk_peri, and the system clock
    // half as fast.
    write(&mut chip, CLK_PERI_CTRL, 0);
    write(&mut chip, CLK_PERI_CTRL, 3 << 5);
    write(&mut chip, CLK_PERI_CTRL, 1 << 11 | 3 << 5);
    write(&mut chip, CLK_SYS_DIV, 2 << 8);
    write(&mut chip, SPI0 + CPSR, 2);
    write(&mut chip, SPI0 + CR0, BITS8);
    let what = "a clk_peri faster than clk_sys";
    assert_eq!(chip.write(SPI0 + CR1, Size::Word, SSE), Err(unmodelled(what)));
}

/// The clocks cannot change to a `clk_peri` faster than the system clock while
/// an SPI is enabled.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.4: "The frequency of
/// SSPCLK must be less than or equal to that of PCLK." 4 MHz is more than half
/// of 6.5 MHz.
#[test]
fn a_system_clock_slower_than_clk_peri_faults_while_an_spi_is_enabled() {
    let mut chip = chip();
    on_the_crystal(&mut chip);
    enable(&mut chip, BITS8);
    let fault = PeripheralFault::Unmodelled { what: "a clk_peri faster than clk_sys" };
    let fault = in_u1(ComponentFault::Peripheral { peripheral: "CLOCKS".into(), fault });
    assert_eq!(chip.write(CLK_SYS_DIV, Size::Word, 2 << 8), Err(fault));
    write(&mut chip, SPI0 + CR1, 0);
    assert_eq!(chip.write(CLK_SYS_DIV, Size::Word, 2 << 8), Ok(()));
}

/// Have `clk_peri` run from the crystal of 4 MHz: it has an edge every 250
/// ns, and the system clock one every 153.8 ns.
fn on_the_crystal(chip: &mut Standalone) {
    // XOSC's STARTUP and CTRL, tables 260 and 263.
    write(chip, 0x4002_400C, 1);
    write(chip, 0x4002_4000, 0xFAB_AA0);
    let stable = chip.now() + Time::from_us(65);
    chip.advance_to(stable).unwrap();
    // ENABLE, and AUXSRC 4, the crystal oscillator (table 227).
    write(chip, CLK_PERI_CTRL, 0);
    write(chip, CLK_PERI_CTRL, 1 << 11 | 4 << 5);
    // Off the edge that clk_peri started from.
    let cycle = chip.cycles();
    run_to(chip, cycle + 5);
}

/// Half a bit with [`enable`] and [`on_the_crystal`]: 2 cycles of 4 MHz.
const CRYSTAL_HALF: Time = Time::from_ns(500);

/// The findings so far, each with its kind and the SPI.
fn findings(chip: &Standalone) -> Vec<(FindingKind, &'static str)> {
    chip.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect()
}

/// The times at which GPIO `pin` changed from `from` on.
fn changes(chip: &Standalone, pin: u32, from: Time) -> Vec<Time> {
    let history = chip.nets().history(chip.pad(&format!("GPIO{pin}")).unwrap());
    history.iter().map(|&(time, _)| time).filter(|&time| time >= from).collect()
}

/// `start` and `halves` halves of a bit [`on_the_crystal`].
fn halves_after(start: Time, halves: u64) -> Time {
    start + Time::from_ps(halves * CRYSTAL_HALF.as_ps())
}

/// The edges on the pins are of `clk_peri`, and need not fall on the system
/// clock's. A frame starts two cycles of `clk_peri` after its first edge after
/// the write.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4: "The SPI uses clk_peri as
/// its reference clock for SPI timing", and section 4.4.3.10 for where the
/// edges are. At 4 MHz, CPSDVSR 2 and SCR 1 a bit is 1 µs.
#[test]
fn the_edges_on_the_pins_are_timed_by_clk_peri() {
    let mut chip = chip();
    on_the_crystal(&mut chip);
    enable(&mut chip, BITS4);
    let written = chip.now();
    send(&mut chip, 0b1010);
    chip.advance_to(written + Time::from_us(10)).unwrap();
    let csn = changes(&chip, 1, written);
    let start = csn[0];
    let waited = start - written;
    assert!(waited > Time::from_ns(500) && waited <= Time::from_ns(750), "{waited}");
    assert_eq!(csn, [start, halves_after(start, 10)]);
    let sck: Vec<_> = (2..10).map(|half| halves_after(start, half)).collect();
    assert_eq!(changes(&chip, 2, written), sck);
    let sys = chip.chip.clock();
    let on_sys = |time: &Time| sys.time_of_edge(sys.edge_at_or_after(*time)) == *time;
    assert!(!sck.iter().all(on_sys), "some are between two edges of the system clock");
}

/// A change of the system clock does not touch a frame if `clk_peri` has
/// another source.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.2.3: `clk_peri` "can be
/// detached to maintain constant SPI frequency if the system clock is varied
/// dynamically".
#[test]
fn a_change_of_the_system_clock_does_not_touch_a_frame() {
    let mut chip = looped();
    on_the_crystal(&mut chip);
    // A clk_ref of the crystal's 4 MHz, for a system clock as slow as
    // clk_peri.
    write(&mut chip, 0x4000_8030, 2);
    enable(&mut chip, BITS8);
    let written = chip.now();
    send(&mut chip, 0xA5);
    chip.advance_to(written + Time::from_us(4)).unwrap();
    // Back to the ring oscillator, of 6.5 MHz.
    write(&mut chip, 0x4000_8030, 0);
    chip.advance_to(written + Time::from_us(12)).unwrap();
    let sck = changes(&chip, 2, written);
    assert_eq!(sck.len(), 16);
    assert!(sck.windows(2).all(|pair| pair[1] - pair[0] == CRYSTAL_HALF), "{sck:?}");
    assert_eq!(read(&mut chip, SPI0 + DR), 0xA5);
    assert_eq!(findings(&chip), []);
}

/// The clocks can change while an SPI is enabled and idle, and the next frame
/// has the new bits.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 227: CLK_PERI_CTRL "can be
/// changed on-the-fly (except for auxsrc)".
#[test]
fn a_change_of_clk_peri_between_frames_gives_the_next_its_bits() {
    let mut chip = chip();
    enable(&mut chip, BITS4);
    // clk_peri follows clk_sys, now of 3.25 MHz.
    write(&mut chip, CLK_SYS_DIV, 2 << 8);
    let at = chip.cycles() + 2;
    run_to(&mut chip, at);
    let at = send(&mut chip, 0b1010);
    assert_eq!(waves(&mut chip, at, 22)[1], "LLLLHHLLHHLLHHLLHHLLLL");
    assert_eq!(chip.chip.clock().hz(), 3_250_000);
    assert_eq!(findings(&chip), []);
}

/// A change of `clk_peri` with a frame on the line is a finding, and the rest
/// of the frame has the new bits.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.6.1: a bit is a number of
/// periods of SSPCLK, which last twice as long at half the frequency.
#[test]
fn a_change_of_clk_peri_in_a_frame_is_a_finding() {
    let mut chip = chip();
    chip.sim.allow(FindingKind::ClockChanged);
    enable(&mut chip, BITS8);
    let written = chip.now();
    let at = send(&mut chip, 0xA5);
    run_to(&mut chip, at + 9);
    write(&mut chip, CLK_SYS_DIV, 2 << 8);
    run_to(&mut chip, at + 60);
    assert_eq!(findings(&chip), [(FindingKind::ClockChanged, "SPI0")]);
    let sck = changes(&chip, 2, written);
    let halves = sck.windows(2).map(|pair| (pair[1] - pair[0]).as_ps() / 1000);
    let halves: Vec<_> = halves.collect();
    assert_eq!(halves.len(), 15);
    // 2 cycles of 6.5 MHz are 307.7 ns, and of 3.25 MHz 615.4 ns.
    assert!((307..=308).contains(&halves[0]), "before the change: {halves:?}");
    assert!(halves[4..].iter().all(|half| (615..=616).contains(half)), "{halves:?}");
}

/// A frame waits while `clk_peri` is stopped, which is a finding, and goes on
/// once it runs.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 227: ENABLE "Starts and stops the
/// clock generator cleanly".
#[test]
fn stopping_clk_peri_in_a_frame_is_a_finding() {
    let mut chip = looped();
    chip.sim.allow(FindingKind::ClockStopped);
    enable(&mut chip, BITS8);
    let at = send(&mut chip, 0xA5);
    run_to(&mut chip, at + 9);
    write(&mut chip, CLK_PERI_CTRL, 0);
    assert_eq!(findings(&chip), [(FindingKind::ClockStopped, "SPI0")]);
    let stopped = chip.now();
    run_to(&mut chip, at + 1000);
    let edge = stopped + Time::from_ns(200);
    assert_eq!([1, 2, 3].map(|pin| changes(&chip, pin, edge)), [[], [], []]);
    assert_eq!(read(&mut chip, SPI0 + SR) & (BSY | RNE), BSY);
    write(&mut chip, CLK_PERI_CTRL, 1 << 11);
    run_to(&mut chip, at + 1040);
    assert_eq!(read(&mut chip, SPI0 + DR), 0xA5);
    assert_eq!(read(&mut chip, SPI0 + SR) & BSY, 0);
    assert_eq!(findings(&chip).len(), 1);
}

/// A frame that a reset of the SPI ended is none for a change of `clk_peri` to
/// be a finding of.
#[test]
fn a_change_of_clk_peri_after_a_reset_ended_a_frame_is_no_finding() {
    let mut chip = chip();
    enable(&mut chip, BITS8);
    let at = send(&mut chip, 0xA5);
    run_to(&mut chip, at + 9);
    write(&mut chip, RESETS + 0x2000, 1 << 16);
    write(&mut chip, CLK_PERI_CTRL, 0);
    run_to(&mut chip, at + 40);
    assert_eq!(findings(&chip), []);
}

/// Enabling an SPI without `clk_peri` is a finding. Its registers work, and it
/// sends once `clk_peri` runs, from two cycles after its first edge.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4: "clk_sys is used as the bus
/// clock, and is referred to as PCLK".
#[test]
fn an_spi_without_clk_peri_sends_nothing_until_it_runs() {
    let mut chip = chip();
    chip.sim.allow(FindingKind::ClockStopped);
    write(&mut chip, CLK_PERI_CTRL, 0);
    write(&mut chip, SPI0 + CPSR, 2);
    write(&mut chip, SPI0 + CR0, 1 << 8 | BITS4);
    assert_eq!(findings(&chip), []);
    write(&mut chip, SPI0 + CR1, SSE);
    assert_eq!(findings(&chip), [(FindingKind::ClockStopped, "SPI0")]);
    let at = send(&mut chip, 0b1010);
    assert_eq!(waves(&mut chip, at, 100)[0], "H".repeat(100));
    assert_eq!(read(&mut chip, SPI0 + SR) & (BSY | TFE), BSY);
    let runs = chip.cycles();
    write(&mut chip, CLK_PERI_CTRL, 1 << 11);
    assert_eq!(
        waves(&mut chip, runs + 1 + TO_START, 22),
        ["LLLLLLLLLLLLLLLLLLLLHH", "LLLLHHLLHHLLHHLLHHLLLL", "LLHHHHLLLLHHHHLLLLLLLL"]
    );
}

/// Giving an enabled SPI a word to send after `clk_peri` was stopped is a
/// finding. Stopping it while the SPI was idle was none.
#[test]
fn a_word_for_an_spi_whose_clk_peri_was_stopped_is_a_finding() {
    let mut chip = chip();
    chip.sim.allow(FindingKind::ClockStopped);
    enable(&mut chip, BITS8);
    write(&mut chip, CLK_PERI_CTRL, 0);
    let at = chip.cycles();
    run_to(&mut chip, at + 10);
    assert_eq!(findings(&chip), []);
    send(&mut chip, 0xA5);
    assert_eq!(findings(&chip), [(FindingKind::ClockStopped, "SPI0")]);
}

/// A change of the format or the enable while a frame is on the line
/// faults.
// The datasheet does not say what it does.
#[test]
fn a_change_while_a_frame_is_on_the_line_is_not_modelled() {
    let mut chip = chip();
    enable(&mut chip, BITS8);
    let at = send(&mut chip, 0);
    run_to(&mut chip, at + 4);
    let what = "a change of the format or the bit rate while a frame is on the line";
    assert_eq!(chip.write(SPI0 + CR0, Size::Word, SPH | BITS8), Err(unmodelled(what)));
    assert_eq!(chip.write(SPI0 + CPSR, Size::Word, 4), Err(unmodelled(what)));
    let what = "disabling the SPI while a frame is on the line";
    assert_eq!(chip.write(SPI0 + CR1, Size::Word, 0), Err(unmodelled(what)));
}

/// A read of an empty receive FIFO, a write to a full transmit FIFO and
/// writes of the read-only registers fault. So does a read of SSPICR.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 520: SSPDR resets to "undef".
/// Tables 521, 524 and 525 have SSPSR, SSPRIS and SSPMIS read-only, and
/// table 526 SSPICR write-clear.
#[test]
fn the_fifos_ends_and_the_read_only_registers_are_not_modelled() {
    let mut chip = chip();
    let empty = "a read of SSPDR with the receive FIFO empty";
    assert_eq!(chip.read(SPI0 + DR, Size::Word), Err(unmodelled(empty)));
    for word in 0..8 {
        write(&mut chip, SPI0 + DR, word);
    }
    let full = "a write to SSPDR with the transmit FIFO full";
    assert_eq!(chip.write(SPI0 + DR, Size::Word, 8), Err(unmodelled(full)));
    for register in [SR, RIS, MIS] {
        let what = "a write to a read-only register";
        assert_eq!(chip.write(SPI0 + register, Size::Word, 0), Err(unmodelled(what)));
    }
    let what = "a read of the write-only SSPICR";
    assert_eq!(chip.read(SPI0 + ICR, Size::Word), Err(unmodelled(what)));
    // Section 2.1.2: the alias is a "read-modify-write" for the SPI.
    let cleared = chip.write(SPI0 + 0x3000 + ICR, Size::Word, 1);
    assert_eq!(cleared, Err(unmodelled(what)));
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
/// DREQ_SPI0_TX and DREQ_SPI0_RX (table 120).
const DREQ_SPI0_TX: u32 = 16;
const DREQ_SPI0_RX: u32 = 17;
// SSPDMACR (table 527).
const TXDMAE: u32 = 1 << 1;
const RXDMAE: u32 = 1 << 0;

/// Start DMA channel `channel` to transfer `count` words from `from` to
/// `to`, with `ctrl` besides, its pacing among it, chaining to nothing.
fn dma(chip: &mut Standalone, channel: u32, (from, to): (u32, u32), count: u32, ctrl: u32) {
    let base = DMA + 0x40 * channel;
    write(chip, base + READ_ADDR, from);
    write(chip, base + WRITE_ADDR, to);
    write(chip, base + TRANS_COUNT, count);
    write(chip, base + CTRL_TRIG, EN | SIZE_WORD | channel << 11 | ctrl);
}

/// The DMA sends from SRAM and receives into it, paced by DREQ_SPI0_TX and
/// DREQ_SPI0_RX, here from a board that wires TX to RX.
///
/// RP2040-datasheet build 4c5ccacb2c2f table 120: DREQ_SPI0_TX is 16 and
/// DREQ_SPI0_RX 17. Section 4.4.3.16: SSPTXDMASREQ "is asserted when there
/// is at least one empty location in the transmit FIFO", and SSPRXDMASREQ
/// "when the receive FIFO contains at least one character".
#[test]
fn the_dma_sends_and_receives_through_the_dreqs() {
    send_and_receive_with_the_dma(looped());
}

/// The DMA, on the system clock, serves an SPI on a `clk_peri` of its own.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.2.9: the SPI "supports both
/// asynchronous and synchronous operation of the clocks, PCLK and SSPCLK."
#[test]
fn the_dma_serves_an_spi_on_another_clock() {
    let mut chip = looped();
    on_the_crystal(&mut chip);
    send_and_receive_with_the_dma(chip);
}

/// Send 20 words from SRAM, and check that they come back.
fn send_and_receive_with_the_dma(mut chip: Standalone) {
    release(&mut chip, "DMA");
    let data: Vec<u32> = (0..20).map(|word| (0x31 * word) & 0xFF).collect();
    for (addr, &word) in (FROM..).step_by(4).zip(&data) {
        write(&mut chip, addr, word);
    }
    write(&mut chip, SPI0 + DMACR, TXDMAE | RXDMAE);
    enable(&mut chip, BITS8);
    dma(&mut chip, 1, (SPI0 + DR, TO), 20, INCR_WRITE | DREQ_SPI0_RX << 15);
    dma(&mut chip, 0, (FROM, SPI0 + DR), 20, INCR_READ | DREQ_SPI0_TX << 15);
    let at = chip.cycles();
    // A frame and the gap after it are 40 cycles of clk_peri, of at least
    // 4 MHz.
    run_to(&mut chip, at + 20 * 40 * 13 / 8 + 40);
    let received: Vec<u32> = (TO..).step_by(4).take(20).map(|addr| read(&mut chip, addr)).collect();
    assert_eq!(received, data);
    assert_eq!(read(&mut chip, SPI0 + RIS) & ROR, 0);
}

/// The DREQs request nothing while the SPI is disabled or its DMA for the
/// FIFO is.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.16: "All request
/// signals are deasserted if the PrimeCell SSP is disabled, or the DMA
/// enable signal is cleared." Table 527: TXDMAE is bit 1.
#[test]
fn the_dreqs_request_only_with_the_spi_and_its_dma_enabled() {
    let mut chip = chip();
    release(&mut chip, "DMA");
    dma(&mut chip, 0, (FROM, SPI0 + DR), 4, INCR_READ | DREQ_SPI0_TX << 15);
    write(&mut chip, SPI0 + DMACR, TXDMAE);
    let at = chip.cycles();
    run_to(&mut chip, at + 10);
    assert_eq!(read(&mut chip, DMA + TRANS_COUNT), 4, "the SPI disabled");
    write(&mut chip, SPI0 + DMACR, 0);
    enable(&mut chip, BITS8);
    run_to(&mut chip, at + 20);
    assert_eq!(read(&mut chip, DMA + TRANS_COUNT), 4, "its DMA disabled");
    write(&mut chip, SPI0 + DMACR, TXDMAE);
    run_to(&mut chip, at + 40);
    assert_eq!(read(&mut chip, DMA + TRANS_COUNT), 0, "both enabled");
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
    for name in ["DMA", "SPI0"] {
        release(&mut chip, name);
    }
    dma(&mut chip, 0, (FROM, SPI0 + DR), 4, INCR_READ | DREQ_SPI0_TX << 15);
    write(&mut chip, SRAM, SPI0 + DR);
    let at = chip.cycles();
    let stopped = chip.advance_to(chip.time_of_cycle(at + 20));
    assert_eq!(stopped, Err(unmodelled("a core's access to an SPI FIFO that the DMA serves")));
}

/// A board with a 74HC595 on SPI0: TX to SER, SCK to SRCLK, CSn to RCLK and
/// QH′ to RX, with OE low. SRCLR is high, and the test clears the shift
/// register with the driver this returns. Also the nets of QA to QH.
fn chip_with_hc595() -> (Standalone, DriverId, [NetId; 8]) {
    use microsim_parts::logic::hc595::{self, Pins, Timing};
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut tied = |name: &str, drive: Drive| {
        let net = sim.net_add(name);
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        (net, driver)
    };
    let ((srclr, clear), (oe, _)) = (tied("SRCLR", Drive::High), tied("OE", Drive::Low));
    let [ser, srclk, rclk, qh_serial] =
        ["SER", "SRCLK", "RCLK", "QH_SERIAL"].map(|name| sim.net_add(name));
    let q = ["QA", "QB", "QC", "QD", "QE", "QF", "QG", "QH"].map(|name| sim.net_add(name));
    let pins = Pins { ser, srclk, srclr, rclk, oe, q, qh_serial };
    let u2 = sim.component_add("U2", Some("74HC595"));
    sim.rails_set(u2, rails);
    hc595::add(&mut sim.build(u2), pins, Timing::TYPICAL_4V5);
    let board = [("GPIO0", qh_serial), ("GPIO1", rclk), ("GPIO2", srclk), ("GPIO3", ser)];
    (chip_with(sim, &board, rails), clear, q)
}

/// SPI0 shifts a byte into a 74HC595, MSB first, which latches it as CSn
/// rises, and receives the byte shifted out of it.
///
/// RP2040-datasheet build 4c5ccacb2c2f section 4.4.3.10: with SPO 0 and
/// SPH 0 data is "captured on the rising and propagated on the falling
/// edges", and CSn returns high after the last capture. SCLS041J table
/// 8-1: at a rising edge of SRCLK the 74HC595's "First stage of the shift
/// register" takes SER and the "Other stages store the data of previous
/// stage", and at one of RCLK "Shift-register data is stored in the
/// storage register". Section 8.2: QH′ is the last stage.
#[test]
fn an_spi_shifts_bytes_through_a_74hc595() {
    let (mut chip, clear, q) = chip_with_hc595();
    // Clear the shift register, so that QH′ has a level from the start.
    let at = chip.cycles();
    chip.sim.drive(clear, Drive::Low);
    run_to(&mut chip, at + 2);
    chip.sim.drive(clear, Drive::High);
    run_to(&mut chip, at + 4);
    enable(&mut chip, BITS8);
    let shown = |chip: &Standalone| {
        q.iter().enumerate().fold(0, |byte, (bit, &net)| {
            byte | u32::from(chip.nets().level(net) == Level::High) << bit
        })
    };
    for (byte, before) in [(0xA5, 0x00), (0x3C, 0xA5)] {
        let at = send(&mut chip, byte);
        run_to(&mut chip, at + 60);
        assert_eq!(shown(&chip), byte, "{byte:#04x} latched");
        assert_eq!(read(&mut chip, SPI0 + DR), before, "the byte before {byte:#04x} received");
    }
    assert!(chip.sim.findings().is_empty(), "{:?}", chip.sim.findings());
}
