//! The TD4, a 4-bit CPU of 74HC parts, built from its netlist and run with
//! programs.
//!
//! The netlist is in `td4/`, with where it comes from. The bench stands in for
//! what is not a logic part: it drives CLOCK and RESET in place of the 74HC14's
//! clock and reset circuits, drives the input port in place of its switches,
//! and plays the switch and diode ROM.
//!
//! The instructions follow from the schematic's decoding. D7 to D4 are the
//! opcode and D3 to D0 the immediate Im. The adder adds Im to what the 74HC153s
//! select: A, B, the input port, or 0. The sum is loaded into A, B, OUT or the
//! PC, as U10 and U11 decode:
//!
//! | Opcode | Instruction | Does         |
//! |--------|-------------|--------------|
//! | 0000   | ADD A,Im    | A = A + Im   |
//! | 0001   | MOV A,B     | A = B + Im   |
//! | 0010   | IN A        | A = IN + Im  |
//! | 0011   | MOV A,Im    | A = Im       |
//! | 0100   | MOV B,A     | B = A + Im   |
//! | 0101   | ADD B,Im    | B = B + Im   |
//! | 0110   | IN B        | B = IN + Im  |
//! | 0111   | MOV B,Im    | B = Im       |
//! | 1001   | OUT B       | OUT = B + Im |
//! | 1011   | OUT Im      | OUT = Im     |
//! | 1110   | JNC Im      | PC = Im if C is clear |
//! | 1111   | JMP Im      | PC = Im      |
//!
//! C is the adder's carry out, which U1 takes on every clock edge: JNC tests
//! the carry of the instruction before it.

use microsim_board::{Board, Builder, catalogue, netlist};
use microsim_core::ComponentId;
use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time, first};
use microsim_core::units::Resistance;

/// The clock's period: far longer than the path from the PC through the ROM,
/// the decoding and the adder to the registers' setup times.
const PERIOD: Time = Time::from_us(1);

/// Half of `PERIOD`, for which CLOCK is high and low.
const HALF: Time = Time::from_ns(500);

/// How long RESET is held low from power-up.
const RESET: Time = Time::from_us(2);

/// The 74HC154's pins for Y0 to Y15, the ROM's rows.
const ROWS: [u8; 16] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17];

/// The TD4, built on `sim`, with every part that is not a logic chip left out.
fn td4(sim: &mut Sim) -> Board {
    let netlist = netlist::read_kicad(include_str!("td4/td4.net")).expect("the netlist reads");
    let mut catalogue = catalogue::standard();
    for (value, part) in [
        ("SN74HC10N", "74HC10"),
        ("SN74HC32N", "74HC32"),
        ("SN74HC74N", "74HC74"),
        ("SN74HC153N", "74HC153"),
        ("SN74HC154NT", "74HC154"),
        ("SN74HC161N", "74HC161"),
        ("SN74HC283N", "74HC283"),
        ("SN74HC540N", "74HC540"),
    ] {
        catalogue.alias(value, part);
    }
    catalogue.insert("10K", catalogue::resistor(Resistance::from_ohms(10_000)));
    let passives = "the bench drives the nets of the clock, reset, ROM and input port";
    let mut builder = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .volts(5.0)
        .leave_out_value(
            "SN74HC14N",
            "the clock and reset circuits: the bench drives CLOCK and RESET",
        )
        .leave_out_value("1N4148", "the ROM's diodes: the bench plays the ROM")
        .leave_out_value("SW DIP-8", "the ROM's switches: the bench plays the ROM")
        .leave_out_value("SW DIP-4", "the input port's switch: the bench drives the port")
        .leave_out_value("LED", "the output port's LEDs: the test reads OUT")
        .leave_out_value("USB_Micro_5S_B", "the supply's connector")
        .leave_out_value("Header 2", "the supply's header")
        .leave_out("R3", "the clock's timing resistor: the bench drives CLOCK");
    for value in ["SW Push", "SW SPDT", "1K", "100K", "3.3K", "33K", "100R", "10uF"] {
        builder = builder.leave_out_value(value, passives);
    }
    builder.build(sim).expect("the board builds")
}

/// Play the ROM of `program`, word k at address k: while the 74HC154 pulls row
/// k low, data line j is low where bit j of word k is set, as its switch is
/// closed, and where it is not, its resistor among R20 to R27 pulls it up.
/// Where nobody knows whether a row is low, nobody knows the lines its switches
/// close.
fn rom(sim: &mut Sim, bench: ComponentId, board: &Board, program: [u8; 16]) {
    let pin = |reference: &str, pin: u8| board.pin(reference, &pin.to_string()).expect("a pin");
    let mut bench = sim.build(bench);
    let rows = ROWS.map(|row| In::new(&bench, pin("U13", row)));
    let lines: Vec<_> =
        (2..=9).map(|line| bench.add_driver(pin("U12", line), Electrical::PLACEHOLDER)).collect();
    bench.spawn(move |cx| async move {
        loop {
            for (bit, &line) in lines.iter().enumerate() {
                let mut drive = Drive::HighZ;
                for (address, row) in rows.iter().enumerate() {
                    if program[address] >> bit & 1 == 0 {
                        continue;
                    }
                    match row.level() {
                        Level::Low => drive = Drive::Low,
                        Level::High => {}
                        _ if drive != Drive::Low => drive = Drive::Unknown,
                        _ => {}
                    }
                }
                cx.drive(line, drive);
            }
            first(rows.map(In::changed)).await;
        }
    });
}

/// Drive the input port's lines to `nibble`: bits 0 and 1 on U7's 1C2 and 2C2,
/// bits 2 and 3 on U8's.
fn input(sim: &mut Sim, bench: ComponentId, board: &Board, nibble: u8) {
    for (bit, (reference, pin)) in
        [("U7", "4"), ("U7", "12"), ("U8", "4"), ("U8", "12")].into_iter().enumerate()
    {
        let driver = sim
            .build(bench)
            .add_driver(board.pin(reference, pin).expect("a pin"), Electrical::PLACEHOLDER);
        sim.drive(driver, if nibble >> bit & 1 != 0 { Drive::High } else { Drive::Low });
    }
}

/// Hold RESET low, release it, and clock CLOCK from then on, rising half a
/// period in.
fn clock_and_reset(sim: &mut Sim, bench: ComponentId, board: &Board) {
    let mut bench = sim.build(bench);
    let [clock, reset] = ["CLOCK", "RESET"]
        .map(|name| bench.add_driver(board.net(name).expect("a net"), Electrical::PLACEHOLDER));
    bench.drive(clock, Drive::Low);
    bench.drive(reset, Drive::Low);
    bench.spawn(move |cx| async move {
        cx.delay(RESET).await;
        cx.drive(reset, Drive::High);
        loop {
            cx.delay(HALF).await;
            cx.drive(clock, Drive::High);
            cx.delay(HALF).await;
            cx.drive(clock, Drive::Low);
        }
    });
}

/// What OUT, U5's QA to QD, shows at `at`, or `None` while a bit is not a plain
/// 0 or 1.
fn out(sim: &Sim, board: &Board, at: Time) -> Option<u8> {
    ["14", "13", "12", "11"].into_iter().enumerate().try_fold(0, |nibble, (bit, pin)| {
        let net: NetId = board.pin("U5", pin).expect("a pin");
        Some(nibble | u8::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// What OUT shows at the end of each of the first `cycles` clock cycles after
/// reset.
fn run(program: [u8; 16], port: u8, cycles: u64) -> Vec<Option<u8>> {
    let mut sim = Sim::new();
    let board = td4(&mut sim);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, board.rails().unwrap());
    rom(&mut sim, bench, &board, program);
    input(&mut sim, bench, &board, port);
    clock_and_reset(&mut sim, bench, &board);
    let end = RESET + PERIOD * cycles;
    assert_eq!(sim.run_until(end), Ok(Stop::Deadline));
    (1..=cycles).map(|cycle| out(&sim, &board, RESET + PERIOD * cycle - Time::from_ns(1))).collect()
}

/// A program counts on OUT from 0 to 15, and when adding to A carries, falls
/// through its loop and shows 10 for good.
///
/// Each instruction takes one clock cycle: the PC counts on each rising edge,
/// and the register the instruction loads takes the sum on the same edge.
#[test]
fn a_counting_program_counts_on_out_until_it_carries() {
    #[rustfmt::skip]
    let program = [
        0x30, // 0: MOV A,0
        0x40, // 1: MOV B,A
        0x90, // 2: OUT B
        0x01, // 3: ADD A,1
        0xe1, // 4: JNC 1
        0xba, // 5: OUT 10
        0xf6, // 6: JMP 6
        0, 0, 0, 0, 0, 0, 0, 0, 0,
    ];
    // RESET clears OUT. OUT B loads it in cycle 3, and again every 4 cycles
    // while the loop runs. In cycle 64, ADD A,1 on 15 carries, so JNC falls
    // through, and OUT 10 loads in cycle 66.
    let mut expected = vec![Some(0); 2];
    for value in 0..15 {
        expected.extend([Some(value); 4]);
    }
    expected.extend([Some(15); 3]);
    expected.extend([Some(10); 5]);
    assert_eq!(run(program, 0, 70), expected);
}

/// IN A reads the input port, and OUT shows it through B.
#[test]
fn in_reads_the_input_port() {
    #[rustfmt::skip]
    let program = [
        0x20, // 0: IN A
        0x40, // 1: MOV B,A
        0x90, // 2: OUT B
        0xf0, // 3: JMP 0
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ];
    // OUT B loads OUT in cycle 3, and again every 4 cycles.
    let expected = [[Some(0); 2].as_slice(), &[Some(6); 6]].concat();
    assert_eq!(run(program, 0b0110, 8), expected);
}
