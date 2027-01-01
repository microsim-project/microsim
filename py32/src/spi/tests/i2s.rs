//! Tests of I2S mode against section 29.4 of the PY32F040 Reference Manual V0.2
//! ("RM"). SPI1 is a controller with WS on PA4, CK on PA5, MCK on PA6 and SD on
//! PA7. SPI2 is a target with WS on PB12, CK on PB13 and SD on PB15. All are
//! AF0 (PY32F040 Datasheet V1.1 tables 3-3 and 3-4). HCLK and PCLK have 8 MHz.

use super::*;
use crate::py32f040;
use crate::spi::i2s::{
    CHLEN, CHSIDE, CKPOL, CONTROLLER, I2SE, I2SMOD, MCKOE, ODD, PCMSYNC, RECEIVE, UDR,
};
use crate::testing::{Bench, RCC_APBENR1};

const SPI2: u32 = 0x4000_3800;
const GPIOB: u32 = 0x5000_0400;

const MSB: u32 = 1 << 4;
const LSB: u32 = 2 << 4;
const PCM: u32 = 3 << 4;
const BITS_24: u32 = 1 << 1;
const BITS_32: u32 = 2 << 1;

/// I2SDIV for a CK of 4 cycles of PCLK, and those cycles.
const DIV: u32 = 2;
const CK: u64 = 4;

/// Wires of the board, from one pin to another: CK and WS from SPI1 to SPI2,
/// and SD either way.
const CLOCKS: [(&str, &str); 2] = [("PA5", "PB13"), ("PA4", "PB12")];
const TO_TARGET: [(&str, &str); 3] = [CLOCKS[0], CLOCKS[1], ("PA7", "PB15")];
const FROM_TARGET: [(&str, &str); 3] = [CLOCKS[0], CLOCKS[1], ("PB15", "PA7")];

/// The chip with SPI1 and SPI2 on their pins, and `wires` on the board.
fn chip(wires: &[(&str, &str)]) -> Bench {
    let mut b = Bench::with(Config::new(py32f040::device()), SPI1);
    b.or(RCC_IOPENR, 0b11).or(RCC_APBENR2, 1 << 12).or(RCC_APBENR1, 1 << 14);
    for (port, mask, alternate) in [(GPIOA, 0xFF << 8, 0xAA << 8), (GPIOB, 0xFF << 24, 0xAA << 24)]
    {
        let moder = b.mcu.read(port, Size::Word).unwrap();
        b.mcu.write(port, Size::Word, moder & !mask | alternate).unwrap();
    }
    for (from, to) in wires {
        join(&mut b, from, to);
    }
    b.at(10); // The core sleeps from here on.
    b
}

/// Have the pin `to` follow the pin `from`.
fn join(b: &mut Bench, from: &str, to: &str) {
    let [from, to] = [from, to].map(|pin| b.mcu.pad(pin).unwrap());
    let component = b.mcu.sim.component_add("wire", None);
    b.mcu.sim.rails_set(component, b.mcu.rails);
    let mut board = b.mcu.sim.build(component);
    let input = In::new(&board, from);
    let output = Out::delayed(&mut board, to, Time::ZERO, Electrical::PLACEHOLDER);
    let timing = Timing::same(Time::ZERO, Time::ZERO, Time::ZERO);
    buffer(&mut board, input, [], |_| Some(true), output, timing);
}

/// Pull a pin up, or down.
fn pull(b: &mut Bench, pin: &str, up: bool) {
    let net = b.mcu.pad(pin).unwrap();
    let resistor = b.mcu.sim.component_add("R", None);
    b.mcu.sim.rails_set(resistor, b.mcu.rails);
    let driver = b.mcu.nets_mut().driver_add(net, resistor, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, if up { Drive::PullUp } else { Drive::PullDown });
}

/// Set one of the interfaces up with `cfgr`, and with I2SE.
pub(super) fn enable(b: &mut Bench, spi: u32, cfgr: u32) {
    b.mcu.write(spi + reg::I2SCFGR, Size::Word, I2SMOD | cfgr).unwrap();
    b.mcu.write(spi + reg::I2SCFGR, Size::Word, I2SMOD | I2SE | cfgr).unwrap();
}

fn sr(b: &mut Bench, spi: u32) -> u32 {
    b.mcu.read(spi + reg::SR, Size::Word).unwrap()
}

/// Run until SPI_SR has one of `flags`, and return it as it was then.
#[track_caller]
fn until(b: &mut Bench, spi: u32, flags: u32) -> u32 {
    for _ in 0..10_000 {
        let sr = sr(b, spi);
        if sr & flags != 0 {
            return sr;
        }
        wait(b, 1);
    }
    panic!("SPI_SR never has {flags:#x}: {:#x}", sr(b, spi));
}

fn wait(b: &mut Bench, cycles: u64) {
    let now = b.mcu.cycles();
    b.at(now + cycles);
}

/// Send `words` from SPI1, each once TXE is set, and wait for BSY to clear.
#[track_caller]
pub(super) fn send(b: &mut Bench, words: &[u16]) {
    send_from(b, SPI1, words);
}

/// The same from the interface at `spi`.
#[track_caller]
pub(super) fn send_from(b: &mut Bench, spi: u32, words: &[u16]) {
    for &word in words {
        until(b, spi, TXE);
        b.mcu.write(spi + reg::DR, Size::Word, u32::from(word)).unwrap();
    }
    while sr(b, spi) & BSY != 0 {
        wait(b, 1);
    }
}

/// The levels of `pin` at each rise of CK on PA5 after `from`, as a string of
/// digits.
pub(super) fn at_rises(b: &Bench, pin: &str, from: u64) -> String {
    at_rises_of(b, "PA5", pin, from)
}

/// The same with CK on the pin `ck`.
pub(super) fn at_rises_of(b: &Bench, ck: &str, pin: &str, from: u64) -> String {
    let from = b.mcu.time_of_cycle(from);
    let [ck, pin] = [ck, pin].map(|pin| b.mcu.pad(pin).unwrap());
    let nets = b.mcu.nets();
    let rises = nets.history(ck).iter().filter(|&&(at, level)| at > from && level == Level::High);
    let digit = |level| match level {
        Level::High => '1',
        Level::Low => '0',
        _ => 'x',
    };
    rises.map(|&(at, _)| digit(nets.level_at(pin, at))).collect()
}

/// What `words` look like as digits.
pub(super) fn digits(words: &[u16]) -> String {
    words.iter().map(|word| format!("{word:016b}")).collect()
}

/// SPI1 sends `words` with `cfgr`. Returns WS and SD at the rises of CK.
#[track_caller]
fn waveform(cfgr: u32, words: &[u16]) -> (String, String) {
    let mut b = chip(&[]);
    b.set(reg::I2SPR, DIV);
    let from = b.mcu.cycles() + 10;
    b.at(from);
    enable(&mut b, SPI1, CONTROLLER | cfgr);
    send(&mut b, words);
    wait(&mut b, 100);
    let result = (at_rises(&b, "PA4", from), at_rises(&b, "PA7", from));
    assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    result
}

/// Puya's HAL clears I2SE before it enables the clock (`HAL_I2S_DeInit`).
#[test]
fn i2scfgr_takes_only_0_with_the_clock_off() {
    let mut b = Bench::with(Config::new(py32f040::device()), SPI1);
    b.set(reg::I2SCFGR, 0);
    assert_eq!(b.read(reg::I2SCFGR), 0);
    assert!(b.refused(reg::I2SCFGR, I2SMOD).contains("clock disabled"));
}

/// Puya's LL library clears both bits at once (`LL_I2S_Disable`), and its HAL
/// the settings with them (`HAL_I2S_Init`).
#[test]
fn i2se_and_i2smod_are_cleared_together() {
    let mut b = chip(&[]);
    pull(&mut b, "PA7", true);
    enable(&mut b, SPI1, CONTROLLER);
    assert!(b.refused(reg::I2SCFGR, I2SMOD | CONTROLLER | BITS_24).contains("I2SE"));
    b.set(reg::I2SCFGR, CONTROLLER);
    assert_eq!(b.read(reg::I2SCFGR), CONTROLLER);
    // Receiving, it would go on to the end of a half-word with I2SMOD set.
    enable(&mut b, SPI1, CONTROLLER | RECEIVE);
    b.at(200).set(reg::I2SCFGR, 0).at(210);
    for pin in ["PA4", "PA5"] {
        assert_eq!(b.mcu.nets().level(b.mcu.pad(pin).unwrap()), Level::Floating, "{pin}");
    }
}

/// RM sections 29.5.8 and 29.5.9: SPI_I2SCFGR is 0 after reset, and SPI_I2SPR
/// is 2.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = chip(&[]);
    assert_eq!((b.read(reg::I2SCFGR), b.read(reg::I2SPR)), (0, 2));
    b.set(reg::I2SCFGR, 0xBB9 | CHLEN).set(reg::I2SPR, 0x3FF);
    assert_eq!((b.read(reg::I2SCFGR), b.read(reg::I2SPR)), (0xBB9, 0x3FF));
}

/// The Philips standard: WS is low for the left channel, and changes a clock
/// before the first bit of each.
///
/// RM section 29.4.2.1: "This pin is active 1 clock cycle before the first data
/// (MSB) is sent." Figure 29-11 has CK at rest low, and one clock more to begin
/// with.
#[test]
fn philips_has_ws_a_clock_ahead() {
    let words = [0x8EAA, 0x3355, 0x8001, 0x7FFE];
    let (ws, sd) = waveform(CKPOL, &words);
    assert_eq!(sd, format!("x{}", digits(&words)));
    let frame = "0".repeat(16) + &"1".repeat(16);
    assert_eq!(ws, format!("{}1", frame.repeat(2)));

    let (ws_low, sd_low) = waveform(0, &words);
    assert_eq!((ws_low, sd_low), (format!("1{ws}"), format!("x{sd}")));
}

/// The standards aligned to the MSB and the LSB are the same for a channel that
/// the data fills: WS is high for the left channel, and changes with the first
/// bit.
///
/// RM section 29.4.2.2: "the WS signal and the first data bit, the highest bit
/// (MSB), are generated at the same time." Figures 29-18 and 29-24.
#[test]
fn aligned_standards_have_ws_with_the_data() {
    let words = [0x8EAA, 0x3355, 0x8001, 0x7FFE];
    for standard in [MSB, LSB] {
        let (ws, sd) = waveform(CKPOL | standard, &words);
        assert_eq!(sd, digits(&words));
        assert_eq!(ws, ("1".repeat(16) + &"0".repeat(16)).repeat(2));
    }
}

/// PCM has a pulse of WS before each half-word, or one of 13 bits with
/// PCMSYNC.
///
/// RM section 29.4.2.4: "For long frames, the WS signal used for
/// synchronisation in master mode is valid for a fixed duration of 13 bits. For
/// short frames, the WS signal used to synchronise is only 1 bit long." Figure
/// 29-30.
#[test]
fn pcm_has_a_short_or_a_long_pulse() {
    let words = [0x8EAA, 0x3355, 0x8001];
    let (ws, sd) = waveform(CKPOL | PCM, &words);
    assert_eq!(sd, format!("x{}", digits(&words)));
    let gap = "0".repeat(15);
    assert_eq!(ws, format!("1{gap}1{gap}1{gap}0"));
    let (ws, sd) = waveform(CKPOL | PCM | PCMSYNC, &words);
    assert_eq!(sd, digits(&words));
    assert_eq!(ws, "1111111111111000".repeat(3));
}

/// A channel of 32 bits has data of 16, 24 or 32 bits, with zeros for the rest.
///
/// RM section 29.4.2.1: for 0x8EAA33 "The first write to register 0x8EAA; the
/// second 0x33XX", and with 16 bits "the lower 16 bits used to extend to 32-bit
/// are set to 0x0000 in hardware". Section 29.4.2.3 has the zeros first: for
/// 0x3478AE "the first write to the data register 0xXX34", "second write to
/// data register 0x78AE", and 0x76A3 is 0x0000_76A3.
#[test]
fn channels_of_32_bits_are_filled_with_zeros() {
    for (cfgr, words, expected) in [
        (MSB | BITS_24, [0x8EAA, 0x33FF, 0x1234, 0x56FF], [0x8EAA, 0x3300, 0x1234, 0x5600]),
        (LSB | BITS_24, [0xFF34, 0x78AE, 0xFF12, 0x3456], [0x0034, 0x78AE, 0x0012, 0x3456]),
        (MSB | BITS_32, [0x8EAA, 0x33FF, 0x1234, 0x56FF], [0x8EAA, 0x33FF, 0x1234, 0x56FF]),
    ] {
        let (ws, sd) = waveform(CKPOL | cfgr, &words);
        assert_eq!(sd, digits(&expected), "{cfgr:#x}");
        assert_eq!(ws, "1".repeat(32) + &"0".repeat(32));
    }
    let (_, sd) = waveform(CKPOL | MSB | CHLEN, &[0x76A3, 0x8001]);
    assert_eq!(sd, digits(&[0x76A3, 0, 0x8001, 0]));
    let (_, sd) = waveform(CKPOL | LSB | CHLEN, &[0x76A3, 0x8001]);
    assert_eq!(sd, digits(&[0, 0x76A3, 0, 0x8001]));
}

/// The periods of `pin` between its rises, in cycles.
fn periods(b: &Bench, pin: &str) -> Vec<u64> {
    let clock = b.mcu.chip.clock();
    let history = b.mcu.nets().history(b.mcu.pad(pin).unwrap()).iter();
    let rises: Vec<u64> = history
        .filter(|&&(_, level)| level == Level::High)
        .map(|&(at, _)| clock.edge_at_or_after(at))
        .collect();
    rises.windows(2).map(|pair| pair[1] - pair[0]).collect()
}

/// CK has PCLK / (2 * I2SDIV + ODD), and with MCKOE that is MCK, whose eighth
/// or quarter CK has.
///
/// RM section 29.4.3: Fs is "I2SxCLK/[(16*2)*((2*I2SDIV)+ODD)*8]", and with
/// channels of 32 bits "I2SxCLK/[(32*2)*((2*I2SDIV)+ODD)*4]", and without MCK
/// the same without the 8 and the 4.
#[test]
fn ck_and_mck_come_from_pclk() {
    for (pr, cfgr, ck, mck) in [
        (2, 0, 4, None),
        (3 | ODD, 0, 7, None),
        (3 | ODD, BITS_32, 7, None),
        (2 | MCKOE, 0, 32, Some(4)),
        (2 | ODD | MCKOE, 0, 40, Some(5)),
        (2 | ODD | MCKOE, BITS_32, 20, Some(5)),
    ] {
        let mut b = chip(&[]);
        b.set(reg::I2SPR, pr);
        wait(&mut b, 10);
        enable(&mut b, SPI1, CONTROLLER | cfgr);
        send(&mut b, &[0x1234; 4]);
        let clock = periods(&b, "PA5");
        assert!(clock.len() > 32 && clock.iter().all(|&period| period == ck), "{clock:?}");
        let master = periods(&b, "PA6");
        match mck {
            Some(mck) => assert!(master.iter().all(|&period| period == mck), "{master:?}"),
            None => assert_eq!(master, [0; 0]),
        }
    }
}

/// TXE is set as a half-word goes to the shift register, with CHSIDE for the
/// channel of the next. BSY stays set until there is nothing more to send. TXE
/// is clear without I2SE.
///
/// RM section 29.4.4: "When the data is moved from the transmit cache to the
/// shift register, the flag bit TXE is set to '1', at which point the data
/// corresponding to the right channel is to be written". Section 29.4.6.2:
/// "The flag bit is also '0' when I2S is switched off". Section 29.4.6.1: "in
/// master transmit mode, the BSY flag is always high during the entire
/// transmission".
#[test]
fn a_controllers_flags_ask_for_each_channel() {
    let mut b = chip(&[]);
    b.set(reg::I2SPR, DIV).set(reg::I2SCFGR, I2SMOD);
    assert_eq!(b.read(reg::SR), 0);
    enable(&mut b, SPI1, CONTROLLER | CKPOL | MSB | BITS_24);
    b.set(reg::CR2, TXEIE);
    assert_eq!(b.read(reg::SR), TXE);
    let mut seen = Vec::new();
    for word in [1, 2, 3, 4, 5, 6, 7, 8] {
        seen.push(until(&mut b, SPI1, TXE) & CHSIDE != 0);
        wait(&mut b, 1);
        assert!(b.requests(25), "the interrupt");
        b.set(reg::DR, word);
        assert_eq!(b.read(reg::SR) & (TXE | BSY), BSY);
    }
    assert_eq!(seen, [false, false, true, true, false, false, true, true]);
    let start = b.mcu.cycles();
    while b.read(reg::SR) & BSY != 0 {
        wait(&mut b, 1);
    }
    let bits = (b.mcu.cycles() - start) / CK;
    assert!((16..34).contains(&bits), "{bits}: two half-words were left");
    assert_eq!(b.read(reg::SR), TXE);
    b.set(reg::I2SCFGR, I2SMOD | CONTROLLER | CKPOL | MSB | BITS_24);
    assert_eq!(b.read(reg::SR), 0);
}

/// Every format of the frames, by the name of its standard, and what SPI_DR
/// gives for the half-words of [`WORDS`].
const FORMATS: [(u32, [u16; 4]); 12] = [
    (0, WORDS),
    (CKPOL | MSB, WORDS),
    (LSB, WORDS),
    (PCM, WORDS),
    (CKPOL | PCM | PCMSYNC, WORDS),
    (CHLEN, WORDS),
    (LSB | CHLEN, WORDS),
    (PCM | CHLEN, WORDS),
    (CKPOL | BITS_24, [WORDS[0], WORDS[1] & 0xFF00, WORDS[2], WORDS[3] & 0xFF00]),
    (LSB | BITS_24, [WORDS[0] & 0xFF, WORDS[1], WORDS[2] & 0xFF, WORDS[3]]),
    (MSB | BITS_32, WORDS),
    (PCM | PCMSYNC | BITS_32, WORDS),
];
const WORDS: [u16; 4] = [0x8EAA, 0x3355, 0x8001, 0x7FFE];

/// The channel of each of [`WORDS`] with `cfgr`, `true` for the right one.
fn channels(cfgr: u32) -> [bool; 4] {
    match cfgr & (PCM | BITS_24 | BITS_32) {
        pcm if pcm & PCM == PCM => [false; 4],
        halves if halves & (BITS_24 | BITS_32) != 0 => [false, false, true, true],
        _ => [false, true, false, true],
    }
}

/// A target takes what a controller sends, in every format. CHSIDE has the
/// channel of each half-word.
///
/// RM section 29.4.5: "each time the receive buffer is filled, the flag bit
/// RXNE is set to '1'", and section 29.4.2.3: "the data register 0x0034 is read
/// for the first time". Section 29.4.6.4, CHSIDE: "indicating the channel where
/// the received data is located".
#[test]
fn a_target_receives_every_format() {
    for (cfgr, expected) in FORMATS {
        let mut b = chip(&TO_TARGET);
        b.set(reg::I2SPR, 4);
        enable(&mut b, SPI2, RECEIVE | cfgr);
        enable(&mut b, SPI1, CONTROLLER | cfgr);
        wait(&mut b, 5);
        let mut received = Vec::new();
        let mut words = WORDS.iter().chain(&WORDS);
        while received.len() < 8 {
            if sr(&mut b, SPI1) & TXE != 0
                && let Some(&word) = words.next()
            {
                b.set(reg::DR, u32::from(word));
            }
            let sr = sr(&mut b, SPI2);
            if sr & RXNE != 0 {
                let word = b.mcu.read(SPI2 + reg::DR, Size::Half).unwrap();
                received.push((word as u16, sr & CHSIDE != 0));
            }
            wait(&mut b, 1);
        }
        let once: Vec<_> = expected.into_iter().zip(channels(cfgr)).collect();
        assert_eq!(received, [once.clone(), once].concat(), "{cfgr:#x}");
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// A controller takes what a target sends, in every format, and stops after the
/// last half-word as it is switched off as section 29.4.4 has it. BSY stays
/// clear.
///
/// RM section 29.4.4: "Wait for the penultimate (n-1) RXNE = 1; Wait for one
/// I2S clock cycle; turn off I2S". For 16 bits in a channel of 32 that is the
/// last RXNE, and with the LSB standard 17 clocks after the one before it. "The
/// BSY flag is always low".
#[test]
fn a_controller_receives_every_format() {
    for (cfgr, expected) in FORMATS {
        let mut b = chip(&FROM_TARGET);
        b.set(reg::I2SPR, 8);
        // The controller lets go of CK and WS as it is switched off.
        pull(&mut b, "PA5", cfgr & CKPOL != 0);
        pull(&mut b, "PA4", cfgr & PCM == 0);
        enable(&mut b, SPI2, cfgr);
        b.mcu.write(SPI2 + reg::DR, Size::Half, u32::from(WORDS[0])).unwrap();
        enable(&mut b, SPI1, CONTROLLER | RECEIVE | cfgr);
        let mut words = WORDS[1..].iter();
        let mut received = Vec::new();
        let (last, clocks) = match cfgr & (LSB | MSB | CHLEN | BITS_24 | BITS_32) {
            0x21 => (3, 17),
            0x01 | 0x31 => (4, 1),
            _ => (3, 1),
        };
        let mut off = None;
        while b.mcu.cycles() < 6000 {
            if sr(&mut b, SPI2) & TXE != 0
                && let Some(&word) = words.next()
            {
                b.mcu.write(SPI2 + reg::DR, Size::Half, u32::from(word)).unwrap();
            }
            let sr = b.read(reg::SR);
            assert_eq!(sr & BSY, 0);
            if sr & RXNE != 0 {
                received.push((b.read(reg::DR) as u16, sr & CHSIDE != 0));
                if received.len() == last {
                    off = Some(b.mcu.cycles() + clocks * 16);
                }
            }
            if off == Some(b.mcu.cycles()) {
                b.set(reg::I2SCFGR, I2SMOD | CONTROLLER | RECEIVE | cfgr);
            }
            wait(&mut b, 1);
        }
        let once: Vec<_> = expected.into_iter().zip(channels(cfgr)).collect();
        assert_eq!(received, once, "{cfgr:#x}");
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
    }
}

/// A target without data as it is due sets UDR, which requests the interrupt
/// with ERRIE, and which a read of SPI_SR clears. It sends nothing more until
/// I2SE is cleared and set again.
///
/// RM section 29.4.7.1: "In slave transmit mode, this flag bit is set to '1' if
/// new data is still not written to the SPI_DR register when the first clock
/// edge of the data transfer arrives", and "cleared by performing a read
/// operation on register SPI_SR". Section 29.4.6.4: "the I2S needs to be turned
/// off and on again before communication can be restarted".
#[test]
fn a_target_without_data_sets_udr() {
    let mut b = chip(&CLOCKS);
    b.set(reg::I2SPR, 4);
    enable(&mut b, SPI2, MSB);
    b.mcu.write(SPI2 + reg::CR2, Size::Word, ERRIE).unwrap();
    b.mcu.write(SPI2 + reg::DR, Size::Half, 0x1234).unwrap();
    enable(&mut b, SPI1, CONTROLLER | MSB);
    b.set(reg::DR, 0);
    until(&mut b, SPI1, TXE);
    b.set(reg::DR, 0);
    while !b.requests(26) {
        wait(&mut b, 1);
    }
    assert_eq!(sr(&mut b, SPI2), UDR | TXE | CHSIDE);
    assert_eq!(sr(&mut b, SPI2), TXE | CHSIDE);
    b.mcu.write(SPI2 + reg::I2SCFGR, Size::Word, I2SMOD | MSB).unwrap();
    enable(&mut b, SPI2, MSB);
    assert_eq!(sr(&mut b, SPI2), TXE);
}

/// A half-word that comes with RXNE set is lost, with OVR set, until SPI_SR and
/// then SPI_DR are read.
///
/// RM section 29.4.7.2: "A read operation on register SPI_DR returns the last
/// correctly received data. All other 16-bit data sent by the transmitting
/// device after the overflow has occurred is lost. This flag bit is cleared by
/// reading register SPI_SR and then register SPI_DR."
#[test]
fn a_half_word_that_does_not_fit_sets_ovr() {
    let mut b = chip(&TO_TARGET);
    b.set(reg::I2SPR, DIV);
    enable(&mut b, SPI2, RECEIVE | MSB);
    b.mcu.write(SPI2 + reg::CR2, Size::Word, ERRIE).unwrap();
    enable(&mut b, SPI1, CONTROLLER | MSB);
    send(&mut b, &[1, 2, 3, 4]);
    wait(&mut b, 50);
    assert!(b.requests(26));
    // Reading SPI_DR first clears RXNE alone.
    assert_eq!(b.mcu.read(SPI2 + reg::DR, Size::Half), Ok(1));
    assert_eq!(sr(&mut b, SPI2), OVR);
    assert_eq!(b.mcu.read(SPI2 + reg::DR, Size::Half), Ok(1));
    assert_eq!(sr(&mut b, SPI2), 0);
    send(&mut b, &[5, 6]);
    wait(&mut b, 5);
    assert_eq!(b.mcu.read(SPI2 + reg::DR, Size::Half), Ok(5));
}

/// BSY of a target is clear for a clock between its half-words. RM section
/// 29.4.6.1: "In slave mode, the BSY flag becomes low for 1 I2S clock cycle
/// between each data item transmission."
#[test]
fn a_targets_bsy_is_clear_between_half_words() {
    let mut b = chip(&TO_TARGET);
    b.set(reg::I2SPR, 4);
    enable(&mut b, SPI2, RECEIVE | MSB);
    enable(&mut b, SPI1, CONTROLLER | MSB);
    b.set(reg::DR, 1);
    until(&mut b, SPI1, TXE);
    b.set(reg::DR, 2);
    until(&mut b, SPI2, BSY);
    let mut lengths = Vec::new();
    for busy in [true, false, true] {
        let from = b.mcu.cycles();
        while (sr(&mut b, SPI2) & BSY != 0) == busy {
            wait(&mut b, 1);
        }
        lengths.push(b.mcu.cycles() - from);
    }
    assert_eq!(lengths, [15 * 8, 8, 15 * 8]);
}

/// The DMA fills SPI_DR as TXE asks for it. RM section 29.4.9: "Same as SPI
/// except for CRC function".
#[test]
fn the_dma_sends_audio() {
    let mut b = chip(&[]);
    b.or(crate::testing::RCC_AHBENR, 1).or(RCC_APBENR2, 1);
    for (address, value) in [
        (0x2000_0100, 0x3355_8EAA),
        (0x2000_0104, 0x7FFE_8001),
        (0x4001_0008, 4),              // SYSCFG_CFGR3: DMA1_MAP is SPI1_WR
        (0x4002_0010, SPI1 + reg::DR), // DMA_CPAR1
        (0x4002_0014, 0x2000_0100),    // DMA_CMAR1
        (0x4002_000C, 4),              // DMA_CNDTR1
        // DMA_CCR1: half-words, MINC, from the memory, and EN.
        (0x4002_0008, 1 << 10 | 1 << 8 | 1 << 7 | 1 << 4 | 1),
    ] {
        b.mcu.write(address, Size::Word, value).unwrap();
    }
    b.set(reg::I2SPR, DIV).set(reg::I2SCFGR, I2SMOD).set(reg::CR2, TXDMAEN);
    let from = b.mcu.cycles() + 10;
    b.at(from);
    enable(&mut b, SPI1, CONTROLLER | CKPOL | MSB);
    wait(&mut b, 4 * 16 * CK + 50);
    assert_eq!(at_rises(&b, "PA7", from), digits(&WORDS));
    assert_eq!(b.read(reg::SR), TXE);
}

/// A target's CK of over 7 MHz is a finding: Datasheet V1.1 section 5.3.22.3,
/// fCK in "Slave mode". PCLK is 48 MHz, whose seventh is 6.86 MHz.
#[test]
fn a_target_has_a_ck_of_7_mhz_at_most() {
    for (pr, fine) in [(3 | ODD, true), (3, false)] {
        let mut b = chip(&TO_TARGET);
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        f040::run_from_pll(&mut b, 0b0010);
        b.set(reg::I2SPR, pr);
        enable(&mut b, SPI2, RECEIVE | MSB);
        enable(&mut b, SPI1, CONTROLLER | MSB);
        send(&mut b, &[1, 2]);
        assert_eq!(b.mcu.sim.findings().is_empty(), fine, "SPI_I2SPR {pr:#x}");
    }
}

/// What the manual rules out or does not describe is a fault.
///
/// RM section 29.5.8: DATLEN "11: Not allowed", and the settings "can only be
/// set when I2S is switched off". Section 29.5.9: "Disable setting I2SDIV [7:0]
/// = 0 or I2SDIV [7:0] = 1". Section 29.4.1: "The register SPI_CR1 and all CRC
/// registers are not used in I2S mode."
#[test]
fn settings_that_the_manual_rules_out_are_faults() {
    let mut b = chip(&[]);
    for (offset, value, expected) in [
        (reg::I2SCFGR, 1 << 6, "a reserved bit of SPI_I2SCFGR"),
        (reg::I2SCFGR, 1 << 12, "a reserved bit of SPI_I2SCFGR"),
        (reg::I2SPR, 1 << 10, "a reserved bit of SPI_I2SPR"),
        (reg::I2SCFGR, I2SE, "I2SE without I2SMOD"),
        (reg::I2SCFGR, I2SMOD | I2SE | 0b110, "DATLEN 11"),
    ] {
        let text = b.refused(offset, value);
        assert!(text.contains(expected), "{offset:#x}: {text}");
    }
    b.set(reg::I2SPR, 1);
    let on = I2SMOD | I2SE | CONTROLLER;
    assert!(b.refused(reg::I2SCFGR, on).contains("I2SDIV of 0 or 1"));
    b.set(reg::I2SPR, 2).set(reg::I2SCFGR, on);
    for (offset, value, expected) in [
        (reg::I2SPR, 3, "changing SPI_I2SPR while I2SE is set"),
        (reg::I2SCFGR, on | CKPOL, "changing SPI_I2SCFGR while I2SE is set"),
        (reg::CR1, SPE, "setting SPE in I2S mode"),
    ] {
        let text = b.refused(offset, value);
        assert!(text.contains(expected), "{offset:#x}: {text}");
    }
    b.set(reg::DR, 1);
    assert!(b.refused(reg::DR, 2).contains("TXE clear"));
    assert!(b.refused(reg::I2SCFGR, on & !I2SE).contains("waits or goes out"));

    let mut b = chip(&[]);
    b.set(reg::CR1, SPE | MSTR | SSM | SSI);
    assert!(b.refused(reg::I2SCFGR, I2SMOD).contains("while SPE is set"));
}

/// A controller that has nothing to send in the middle of a frame is a fault.
/// RM section 29.4.4: "It is not possible to transmit only partial data frames,
/// e.g. data for the left channel only."
#[test]
fn a_controller_without_the_right_channel_is_a_fault() {
    let mut b = chip(&[]);
    b.set(reg::I2SPR, DIV);
    enable(&mut b, SPI1, CONTROLLER);
    b.set(reg::DR, 1);
    let time = b.mcu.time_of_cycle(b.mcu.cycles() + 200);
    let text = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(text.contains("nothing in SPI_DR in the middle of a frame"), "{text}");
}

/// A target whose WS changes before CHLEN says so is a fault. RM section
/// 29.4.2.4: "the time difference between two consecutive frames of data [..]
/// needs to be determined by setting the DATLEN and CHLEN bits".
#[test]
fn a_target_with_another_chlen_is_a_fault() {
    let mut b = chip(&TO_TARGET);
    b.set(reg::I2SPR, 4);
    enable(&mut b, SPI2, RECEIVE | CHLEN);
    enable(&mut b, SPI1, CONTROLLER);
    b.set(reg::DR, 1);
    until(&mut b, SPI1, TXE);
    b.set(reg::DR, 2);
    let time = b.mcu.time_of_cycle(b.mcu.cycles() + 1000);
    let text = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(text.contains("does not go with the length of a channel"), "{text}");
}
