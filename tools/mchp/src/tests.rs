//! That the core is driven as this crate says: these check the wrapper,
//! not the core.

use super::*;

/// Load `words` at address 0 and reset.
fn model_with(words: &[u16]) -> Model {
    let mut model = Model::atmega168p().unwrap();
    let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    model.flash_load(0, &bytes);
    model.reset();
    model
}

#[test]
fn a_program_runs_one_instruction_per_step() {
    // ldi r16, 0x5A; sts 0x0100, r16; inc r16; rjmp .
    let mut model = model_with(&[0xE50A, 0x9300, 0x0100, 0x9503, 0xCFFF]);
    assert_eq!((model.pc(), model.cycles(), model.sp()), (0, 1, 0x04FF));
    let mut trace = Vec::new();
    for _ in 0..4 {
        model.step();
        trace.push((model.pc(), model.cycles()));
    }
    assert_eq!(trace, [(1, 2), (3, 4), (4, 5), (4, 7)]);
    assert_eq!(model.registers()[16], 0x5B);
    assert_eq!(model.peek(Space::Data, 0x0100), 0x5A);
}

#[test]
fn the_data_space_ends_with_the_atmega168ps_sram() {
    let mut model = model_with(&[0xCFFF]);
    model.poke(Space::Data, 0x04FF, 0xA5);
    model.poke(Space::Data, 0x0500, 0xA5);
    assert_eq!((model.peek(Space::Data, 0x04FF), model.peek(Space::Data, 0x0500)), (0xA5, 0));
}

/// Timer0 at clk/1, read three times. Also what the first comparison with
/// Microsim's model found.
#[test]
fn timer0_counts() {
    // ldi r16, 1; out TCCR0B, r16; in r20, TCNT0; in r21, TCNT0; nop x3;
    // in r22, TCNT0; rjmp .
    let program = [0xE001, 0xBD05, 0xB546, 0xB556, 0, 0, 0, 0xB566, 0xCFFF];
    let run = || {
        let mut model = model_with(&program);
        for _ in 0..8 {
            model.step();
        }
        let r = model.registers();
        (r[20], r[21], r[22], model.cycles())
    };
    let first = run();
    assert_eq!(first, (0, 1, 5, 9));
    assert_eq!(run(), first, "the same program gives the same result");
}

/// MCUSR is at 0x54 in the data space.
#[test]
fn an_external_reset_starts_the_program_again_with_extrf_set() {
    // ldi r16, 1; rjmp .
    let mut model = model_with(&[0xE001, 0xCFFF]);
    assert_eq!(model.peek(Space::Data, 0x54), 0b01);
    model.step();
    model.external_reset();
    assert_eq!((model.pc(), model.peek(Space::Data, 0x54)), (0, 0b11));
    model.reset();
    assert_eq!(model.peek(Space::Data, 0x54), 0b01);
}

/// The pins are not connected, so an input is written into PINx. The CPU
/// sees it from the third cycle on, as if it had gone through the input
/// synchroniser.
#[test]
fn a_poked_input_reaches_the_cpu() {
    // in r20, PIND; in r21, PIND; in r22, PIND; in r23, PIND; rjmp .
    let mut model = model_with(&[0xB149, 0xB159, 0xB169, 0xB179, 0xCFFF]);
    model.poke(Space::Data, 0x29, 0x04);
    for _ in 0..4 {
        model.step();
    }
    assert_eq!(model.registers()[20..24], [0, 0, 4, 4]);
}

#[test]
#[expect(
    clippy::disallowed_methods,
    reason = "the second model can only be seen waiting in real time"
)]
fn models_take_turns() {
    let first = Model::atmega168p().unwrap();
    let handle = std::thread::spawn(|| Model::atmega168p().map(|_| ()));
    std::thread::sleep(std::time::Duration::from_millis(50));
    assert!(!handle.is_finished(), "the second model waits for the first");
    drop(first);
    handle.join().unwrap().unwrap();
}

/// The ATmega2560's core: its SRAM ends at 0x21FF, where SP starts, and a
/// call pushes three bytes.
#[test]
fn the_atmega2560s_core_runs_with_a_three_byte_return_address() {
    let mut model = Model::atmega2560().unwrap();
    // rcall .+0; rjmp .
    let bytes: Vec<u8> = [0xD000u16, 0xCFFF].iter().flat_map(|word| word.to_le_bytes()).collect();
    model.flash_load(0, &bytes);
    model.reset();
    assert_eq!((model.pc(), model.sp()), (0, 0x21FF));
    model.step();
    assert_eq!((model.pc(), model.sp()), (1, 0x21FC));
}

#[test]
fn a_device_no_core_models_is_refused() {
    assert_eq!(Model::new("ATmega328P").err(), Some(Error::Device("ATmega328P".into())));
}

/// The ATtiny84A's core is in another pack, and has 512 bytes of SRAM.
#[test]
fn the_attiny84as_core_runs_a_program() {
    let mut model = Model::attiny84a().unwrap();
    // ldi r16, 0x5A; sts 0x0060, r16; rjmp .
    let words = [0xE50Au16, 0x9300, 0x0060, 0xCFFF];
    let bytes: Vec<u8> = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    model.flash_load(0, &bytes);
    model.reset();
    assert_eq!((model.pc(), model.sp()), (0, 0x025F));
    model.step();
    model.step();
    assert_eq!((model.pc(), model.peek(Space::Data, 0x0060)), (3, 0x5A));
}

/// The ATtiny10's, 20's, 40's, 102's and 104's registers are not in the data
/// space either: their I/O registers start at 0 there. Their core has r16 to
/// r31 alone, and STS of one word.
#[test]
fn the_reduced_core_runs_one_instruction_per_step() {
    // ldi r16, 0x5A; sts 0x40, r16; push r16; in r17, SPL; rjmp .
    let program: [u16; 5] = [0xE50A, 0xA900, 0x930F, 0xB71D, 0xCFFF];
    let chips = [
        (Model::attiny10 as fn() -> _, 0x5F),
        (Model::attiny20, 0xBF),
        (Model::attiny40, 0x13F),
        (Model::attiny102, 0x5F),
        (Model::attiny104, 0x5F),
    ];
    for (model, ram_end) in chips {
        let mut model = model().unwrap();
        let bytes: Vec<u8> = program.iter().flat_map(|word| word.to_le_bytes()).collect();
        model.flash_load(0, &bytes);
        model.reset();
        assert_eq!((model.pc(), model.sp(), model.sreg()), (0, ram_end, 0));
        let start = model.cycles();
        let mut trace = Vec::new();
        for _ in 0..4 {
            model.step();
            trace.push((model.pc(), model.cycles() - start));
        }
        assert_eq!(trace, [(1, 1), (2, 2), (3, 3), (4, 4)]);
        assert_eq!((model.registers()[16], model.registers()[17]), (0x5A, ram_end as u8 - 1));
        assert_eq!(
            (model.peek(Space::Data, 0x40), model.peek(Space::Data, ram_end.into())),
            (0x5A, 0x5A)
        );
        model.register_poke(31, 0xC3);
        assert_eq!(model.registers()[31], 0xC3);
    }
}

/// The ATtiny1614's core is apart from its model, and its registers are not in
/// the data space.
#[test]
fn an_attiny1614_runs_one_instruction_per_step() {
    // ldi r16, 0x5A; push r16; lds r17, 0x3FFF; rjmp .
    let program: [u16; 5] = [0xE50A, 0x930F, 0x9110, 0x3FFF, 0xCFFF];
    let mut model = Model::attiny1614().unwrap();
    let bytes: Vec<u8> = program.iter().flat_map(|word| word.to_le_bytes()).collect();
    model.flash_load(0, &bytes);
    model.reset();
    model.register_poke(31, 0xC3);
    assert_eq!((model.pc(), model.cycles(), model.sp()), (0, 1, 0x3FFF));
    let mut trace = Vec::new();
    for _ in 0..4 {
        model.step();
        trace.push((model.pc(), model.cycles(), model.sp()));
    }
    let sp = 0x3FFE;
    assert_eq!(trace, [(1, 2, 0x3FFF), (2, 3, sp), (4, 6, sp), (4, 8, sp)]);
    let r = model.registers();
    assert_eq!((r[0], r[16], r[17], r[31]), (0, 0x5A, 0x5A, 0xC3));
    assert_eq!(model.peek(Space::Data, 0x3FFF), 0x5A);
}
