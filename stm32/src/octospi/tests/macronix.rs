//! OCTOSPI1 with an MX25LM51245G, an octal flash, in its three modes.
//!
//! Sections, tables and figures are those of Macronix's MX25LM51245G datasheet,
//! PM2357 revision 1.1.

use microsim_parts::memory::mx25lm51245g::{self, Flash, Timing};

use super::psram::fast;
use super::*;

/// OCTOSPI_DCR1's MTYP for Macronix: "D1/D0 ordering in DTR 8-data-bit mode"
/// (RM0456 rev 7 section 28.7.2).
const MACRONIX: u32 = 0b001 << 24;

/// Two bytes of instruction, four of address, and data, on eight lines.
const STR: u32 = 4 | 1 << 4 | 4 << 8 | 0b11 << 12 | 4 << 24;
const DTR: u32 = STR | IDTR | ADDTR | DDTR | DQSE;
/// The same without data, and the instruction alone.
const NO_DATA: u32 = !(0b111 << 24 | DDTR | DQSE);
const ALONE: u32 = 0xF | IDTR | 0b11 << 4;

/// The chip's longest delays, but for tDQSQ, as with the PSRAM, and its typical
/// times for a program and an erase: table 24.
// TODO: use the longest tDQSQ once the delay block has a model.
const TIMING: Timing = Timing {
    strobe_to_data: Time::ZERO,
    cycles: mx25lm51245g::Cycles {
        program: Time::from_us(150),
        sector: Time::from_us(500),
        ..mx25lm51245g::Cycles::MAX
    },
    ..Timing::MAX
};

struct Board {
    b: Bench,
    flash: Flash,
    /// The format in the octal modes.
    format: u32,
}

fn image() -> Vec<u8> {
    (0..0x3000_u32).map(|address| (address ^ address >> 8 ^ 0x5A) as u8).collect()
}

/// The board with CLK at 50 MHz, with the flash in the SPI mode.
fn board() -> Board {
    let mut b = bare(fast());
    let high = ["PC1", "PC2", "PC3", "PC0"].map(|pin| b.mcu.pad(pin).unwrap());
    let pins = mx25lm51245g::Pins {
        cs: b.ncs,
        sclk: b.clk,
        sio: [b.io, high].concat().try_into().unwrap(),
        dqs: b.mcu.pad("PA1").unwrap(),
        reset: b.mcu.sim.net_add("RST"),
        ecs: None,
    };
    let rails = b.mcu.rails;
    let u3 = b.mcu.sim.component_add("U3", Some("MX25LM51245G"));
    b.mcu.sim.rails_set(u3, rails);
    let flash = mx25lm51245g::add(&mut b.mcu.sim.build(u3), pins, TIMING, &image());
    b.upper_connect();
    psram::kernel_set(&mut b);
    // 64 Mbytes, and NCS high for 60 ns: tSHSL is 40 ns after a write.
    b.set(reg::DCR1, 25 << 16 | MACRONIX | 5 << 8).set(reg::DCR2, 1).set(reg::CR, EN);
    b.pass(Time::from_ms(3));
    Board { b, flash, format: 0 }
}

/// The same with the flash switched to the mode of `format`: section 9-3.
fn octal(format: u32) -> Board {
    let mut m = board();
    m.b.instruct(0x06);
    let value = if format == STR { 1 } else { 2 };
    m.b.mode(INDIRECT_WRITE).set(reg::DLR, 0).format(1 | 1 << 8 | 0b11 << 12 | 1 << 24, 0);
    m.b.set(reg::IR, 0x72).set(reg::AR, 0).data_send(&[value]).complete();
    m.format = format;
    m
}

/// An instruction and its complement: section 8-2.
fn code(code: u8) -> u32 {
    u32::from_be_bytes([0, 0, code, !code])
}

impl Board {
    fn is_double(&self) -> bool {
        self.format & DDTR != 0
    }

    /// OCTOSPI_TCR: a quarter of a cycle between CLK and the outputs at double
    /// transfer rate, and a later sample at single, as tCLQV is 8 ns.
    fn tcr(&self, dummies: u32) -> u32 {
        dummies | if self.is_double() { DHQC } else { SSHIFT }
    }

    /// Write Enable, then a command without data.
    fn enable(&mut self) {
        let (format, tcr) = (self.format & ALONE, self.tcr(0));
        self.b.mode(INDIRECT_WRITE).format(format, tcr).set(reg::IR, code(0x06)).complete();
    }

    fn erase(&mut self, address: u32) {
        self.enable();
        let (format, tcr) = (self.format & NO_DATA, self.tcr(0));
        self.b.format(format, tcr).set(reg::IR, code(0x21)).set(reg::AR, address).complete();
        self.ready();
    }

    fn program(&mut self, address: u32, bytes: &[u8]) {
        self.enable();
        // Without DQS, of which the flash has only an output.
        let (format, tcr) = (self.format & !DQSE, self.tcr(0));
        self.b.set(reg::DLR, bytes.len() as u32 - 1).format(format, tcr);
        self.b.set(reg::IR, code(0x12)).set(reg::AR, address).data_send(bytes).complete();
        self.ready();
    }

    /// Poll the status register until WIP is 0: section 10-4.
    fn ready(&mut self) {
        let count = if self.is_double() { 2 } else { 1 };
        let (format, tcr) = (self.format, self.tcr(4));
        let cr = self.b.get(reg::CR) & !FMODE;
        self.b.set(reg::CR, cr | POLLING << 28 | APMS).set(reg::DLR, count - 1);
        self.b.set(reg::PSMKR, 1).set(reg::PSMAR, 0).set(reg::PIR, 0x10);
        self.b.format(format, tcr).set(reg::IR, code(0x05)).set(reg::AR, 0);
        self.b.until(SMF).set(reg::FCR, SMF);
    }

    fn read(&mut self, instruction: u8, dummies: u32, address: u32, count: usize) -> Vec<u8> {
        let (format, tcr) = (self.format, self.tcr(dummies));
        self.b.mode(INDIRECT_READ).set(reg::DLR, count as u32 - 1).format(format, tcr);
        self.b.set(reg::IR, code(instruction)).set(reg::AR, address);
        let bytes = self.b.data_take(count);
        self.b.complete();
        bytes
    }

    /// 8READ or 8DTRD.
    fn read_code(&self) -> u8 {
        if self.is_double() { 0xEE } else { 0xEC }
    }
}

/// Table 15 and figure 11.
#[test]
fn an_octal_flash_identifies_itself_in_the_spi_mode() {
    let mut m = board();
    m.b.mode(INDIRECT_READ).set(reg::DLR, 2).format(1 | 1 << 24, SSHIFT).set(reg::IR, 0x9F);
    assert_eq!(m.b.data_take(3), [0xC2, 0x85, 0x3A]);
    m.b.complete().clean();
}

/// Figures 12 and 13. At double transfer rate each byte lasts a whole clock,
/// and OCTOSPI1 takes it twice.
#[test]
fn an_octal_flash_identifies_itself_in_the_octal_modes() {
    let mut m = octal(STR);
    assert_eq!(m.read(0x9F, 4, 0, 3), [0xC2, 0x85, 0x3A]);
    m.b.clean();
    let mut m = octal(DTR);
    assert_eq!(m.read(0x9F, 4, 0, 6), [0xC2, 0xC2, 0x85, 0x85, 0x3A, 0x3A]);
    m.b.clean();
}

/// Tables 10 and 13. OCTOSPI1's MTYP puts the bytes in order again, which the
/// flash sends as D1, D0 (figures 43 and 72).
#[test]
fn an_octal_flash_is_erased_programmed_and_read() {
    for format in [STR, DTR] {
        let mut m = octal(format);
        m.erase(0x1234);
        let bytes: Vec<u8> = (0..32).map(|n: u8| n.wrapping_mul(7)).collect();
        m.program(0x1040, &bytes);
        assert_eq!(m.flash.memory(&mut m.b.mcu.sim, 0x1040, 32), bytes);
        assert_eq!(m.flash.memory(&mut m.b.mcu.sim, 0xFFF, 2), [image()[0xFFF], 0xFF]);
        assert_eq!(m.read(m.read_code(), 20, 0x1040, 32), bytes);
        assert_eq!(m.read(m.read_code(), 20, 0x2002, 4), image()[0x2002..0x2006]);
        m.b.clean();
    }
}

/// The core reads the flash in its window.
#[test]
fn the_core_reads_an_octal_flash_in_its_window() {
    for format in [STR, DTR] {
        let mut m = octal(format);
        let (tcr, read) = (m.tcr(20), code(m.read_code()));
        m.b.format(format, tcr).set(reg::IR, read);
        m.b.set(reg::CR, EN | MEMORY_MAPPED << 28);
        let image = image();
        let word = |at: usize| u32::from_le_bytes(image[at..at + 4].try_into().unwrap());
        let expected = [word(0), word(4), word(0x2020), word(8)];
        assert_eq!(m.b.reads(Size::Word, &[0, 4, 0x2020, 8]), expected);
        assert_eq!(m.b.reads(Size::Byte, &[3, 0x101]), [image[3], image[0x101]].map(u32::from));
        m.b.clean();
    }
}
