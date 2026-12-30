//! Tests of the PY32F031's I2C interfaces against the PY32F031 Reference Manual
//! V0.6 ("RM"). I2C1 is on PB6 and PB7 in AF6, and I2C2 in AF11 (PY32F031
//! Datasheet V1.1 table 3-4). What they share with the PY32F030's is tested
//! there.

use microsim_core::FindingKind;
use microsim_stm32::Config;

use super::*;
use crate::py32f031;

const I2C2: u32 = 0x4000_5800;

/// The board of the PY32F030's tests with a PY32F031.
fn board() -> Board {
    let mut board = board_on(Bench::with(Config::new(py32f031::device()), I2C), 6, true);
    board.b.set(reg::CR2, 8).set(reg::CCR, 40).set(reg::TRISE, 9).set(reg::CR1, PE);
    board
}

/// The board with HCLK and PCLK at 24 MHz, off the HSI, and the I2C off. Its
/// EEPROM is one for 400 kHz, and so has findings.
fn fast_board() -> Board {
    let mut board = board();
    for kind in [FindingKind::PulseDuration, FindingKind::SetupTime, FindingKind::HoldTime] {
        board.b.mcu.sim.allow(kind);
    }
    board.b.set(reg::CR1, 0);
    let word = board.b.mcu.read(0x1FFF_0F10, Size::Word).unwrap();
    board.poke(0x4002_1004, 0x0100_0000 | word); // RCC_ICSCR: RM section 8.6.2
    board.b.set(reg::CR2, 24);
    board
}

/// SCL's low and high times and SDA's hold time in the address byte, in cycles.
fn times(board: &mut Board) -> [u64; 3] {
    let start = board.now();
    board.address(WRITE).until(ADDR | AF);
    let (scl, sda) = (board.edges(board.scl, start), board.edges(board.sda, start - 1));
    // SDA falls for the START, rises for the first bit and falls for the
    // second.
    [scl[3].0 - scl[2].0, scl[2].0 - scl[1].0, sda[2].0 - scl[2].0]
}

/// RM section 27.5: every register is 0 after reset, but I2C_TRISE, which is
/// 0x82.
#[test]
fn the_registers_have_their_reset_values() {
    let mut board = board();
    board.b.set(reg::OAR1, 0x42).set(reg::CR1, SWRST).set(reg::CR1, 0);
    for register in F031_REGISTERS {
        assert_eq!(Some(board.b.read(register.offset)), register.reset, "{}", register.name);
    }
}

#[test]
fn a_controller_writes_and_reads_an_eeprom() {
    let mut board = board();
    board.address(WRITE).addressed().send(0x01).send(0x20).send(0x5A).send(0xC3).until(BTF);
    board.stop();
    assert_eq!(board.memory(0x0120, 2), [0x5A, 0xC3]);
    board.read_from(0x0120).addressed();
    assert_eq!(board.take(), 0x5A);
    board.no_findings();
}

/// RM section 27.5.8: in fast mode plus "Thigh = 3 * CCR x Tpclk", "Tlow = 5 x
/// CCR x Tpclk", and with DUTY "Thigh = 2 x CCR x Tpclk", "Tlow = 3 x CCR x
/// Tpclk". With F+ set F/S "is not concerned". Section 27.5.9 has SDA hold for
/// a "default hardware calculation", for which the model takes 120 ns: 3
/// cycles.
#[test]
fn fast_mode_plus_has_its_own_duty_cycles() {
    for fs in [0, FS] {
        for (ccr, low, high) in [(4, 20, 12), (DUTY | 5, 15, 10), (DUTY | 8, 24, 16)] {
            let mut board = fast_board();
            board.b.set(reg::CCR, FP | fs | ccr).set(reg::TRISE, 3).set(reg::CR1, PE);
            assert_eq!(times(&mut board), [low, high, 3], "CCR {ccr:#x}");
        }
    }
}

/// RM section 27.5.8: "The minimum allowed value is 0x04, and the minimum
/// allowed value in fast DUTY mode is 0x01".
#[test]
fn ccr_has_a_least_value_in_each_mode() {
    for (mode, least) in [(0, 4), (FS, 4), (FP, 4), (FS | DUTY, 1), (FP | DUTY, 1)] {
        for ccr in [least - 1, least] {
            let mut board = fast_board();
            // TRISE is below the shortest high time, of two cycles.
            board.b.set(reg::CCR, mode | ccr).set(reg::TRISE, 1);
            board.b.set(reg::CR1, PE | START);
            if ccr == least {
                board.until(SB);
            } else {
                let text = board.stopped_within(1000);
                assert!(text.contains("I2C_CCR below the least"), "{text}");
            }
        }
    }
}

/// RM section 27.5.9: with THOLDDATA_SEL set, THLDDATA has SDA's hold time.
/// Without it the hardware has 300 ns, here 3 cycles of 125 ns.
#[test]
fn thlddata_is_the_hold_time_of_sda() {
    for (trise, hold) in [
        (9, 3),
        (9 | 7 << 7, 3),
        (9 | 7 << 7 | THOLDDATA_SEL, 7),
        (9 | 1 << 7 | THOLDDATA_SEL, 1),
        (9 | 31 << 7 | THOLDDATA_SEL, 31),
    ] {
        let mut board = board();
        board.b.set(reg::CR1, 0).set(reg::TRISE, trise).set(reg::CR1, PE);
        assert_eq!(times(&mut board), [40, 40, hold], "TRISE {trise:#x}");
        board.no_findings();
    }
}

/// RM section 27.5.2: FREQ has seven bits, up to 72 MHz, and fast mode plus
/// needs 16 MHz.
#[test]
fn freq_has_seven_bits() {
    let mut board = board();
    board.b.set(reg::CR1, 0).set(reg::CR2, 72);
    assert_eq!(board.b.read(reg::CR2), 72);
    board.b.set(reg::CR2, 8).set(reg::CCR, FP | 4).set(reg::CR1, PE | START);
    let text = board.stopped_within(1000);
    assert!(text.contains("FREQ below the 16 MHz"), "{text}");
}

/// RM section 10.1.3: "01001: I2C1_TX", "01010: I2C1_RX", "11110: I2C2_TX" and
/// "11111: I2C2_RX". Section 12.1.3 has I2C1's interrupt at 23 and I2C2's at
/// 24.
#[test]
fn the_dma_and_the_interrupts_serve_both_interfaces() {
    for (base, clock, af, tx, irq) in [(I2C, 21, 6, 9, 23), (I2C2, 22, 11, 30, 24)] {
        let bench = Bench::with(Config::new(py32f031::device()), base);
        let mut board = board_on(bench, af, true);
        board.b.or(RCC_APBENR1, 1 << clock).or(RCC_AHBENR, 1).or(0x4002_1040, 1);
        for (address, value) in [
            (0x4001_0008, tx), // SYSCFG_CFGR3: DMA1_MAP
            (0x2000_0100, 0x6655_0005),
            (0x4002_0010, base + reg::DR),      // DMA_CPAR1
            (0x4002_0014, 0x2000_0100),         // DMA_CMAR1
            (0x4002_000C, 4),                   // DMA_CNDTR1
            (0x4002_0008, 1 << 7 | 1 << 4 | 1), // DMA_CCR1: MINC, DIR and EN
        ] {
            board.poke(address, value);
        }
        board.standard();
        board.or(reg::CR2, DMAEN | ITEVTEN).address(WRITE).until(ADDR);
        assert!(board.wait(1).b.requests(irq));
        board.addressed().until(BTF);
        board.stop();
        assert_eq!(board.memory(0x0500, 2), [0x55, 0x66]);
        board.no_findings();
    }
}

/// RM sections 27.5.1, 27.5.3 and 27.5.4: SMBus mode is "fixed to 0" if it "is
/// not supported", and so is I2C_OAR2. The text has packet error checking and
/// 10-bit addresses, but the bits for them in Puya's header are missing.
#[test]
fn what_the_documents_disagree_about_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, ENPEC, "packet error checking"),
        (reg::CR1, PEC, "packet error checking"),
        (reg::CR1, SMBUS, "SMBus"),
        (reg::CR1, SMBTYPE, "SMBus"),
        (reg::CR1, ENARP, "SMBus"),
        (reg::CR1, 1 << 14, "reserved"),
        (reg::OAR1, ADDMODE, "10-bit addresses"),
        (reg::OAR1, 1 << 8, "10-bit addresses"),
        (reg::OAR1, 1, "10-bit addresses"),
        (reg::OAR1, 1 << 14, "reserved"),
        (reg::OAR2, 0x42, "OAR2"),
        (reg::CCR, 1 << 12, "reserved"),
        (reg::TRISE, 1 << 13, "reserved"),
    ] {
        let mut board = board();
        board.b.set(reg::CR1, 0);
        let text = board.b.refused(offset, value);
        assert!(text.contains(what), "{offset:#x} {value:#x}: {text}");
    }
}
