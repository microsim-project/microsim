//! Tests of the PY32L090's I2C interfaces against the PY32L090 Reference Manual
//! (Chinese) V0.2 ("RM"). Both are on PB4 (SCL) and PB5 (SDA), I2C1 in AF4 and
//! I2C2 in AF6 (PY32L090 Datasheet V1.4 table 3-4). What they share with the
//! PY32F030's, the PY32F032's and the PY32F040's is tested there.

use microsim_core::FindingKind;
use microsim_stm32::Config;

use super::f032::answer;
use super::*;
use crate::py32l090;
use crate::timer::tests::f040::alternate;

/// The base of an interface, its bit in RCC_APBENR1 and RCC_APBRSTR1, its
/// interrupt (RM section 10.1.3) and its alternate function.
type Interface = (u32, u32, u32, u32);

const BOTH: [Interface; 2] = [(I2C, 1 << 21, 23, 4), (0x4000_5800, 1 << 22, 24, 6)];

const FIRST: u8 = 0x42;
const SECOND: u8 = 0x94;

/// The periods of PCLK in a step of TIMEOUTA and TIMEOUTB.
const STEP: u64 = 2048;

/// The board of the PY32F030's tests with one of the PY32L090's interfaces, at
/// 100 kHz with PCLK at 8 MHz.
fn board_of((base, enable, _, af): Interface) -> Board {
    let mut b = Bench::with(Config::new(py32l090::device()), base)
        .enable(RCC_APBENR1, enable)
        .enable(RCC_IOPENR, 0b11);
    b.at(100);
    for pad in ["PB4", "PB5"] {
        alternate(&mut b, pad, af);
    }
    b.or(GPIOB + 0x04, 0b11 << 4); // OTYPER: open drain
    let mut board = board_at(b, ["PB4", "PB5"], true);
    board.standard();
    board
}

fn board() -> Board {
    board_of(BOTH[0])
}

/// The board with the I2C listening to its two addresses, in SMBus mode.
fn target() -> Board {
    let mut board = board();
    board.b.set(reg::OAR1, FIRST.into()).set(reg::OAR2, u32::from(SECOND) | ENDUAL);
    board.b.set(reg::CR1, PE | ACK | SMBUS);
    board
}

/// RM section 29.8, and sections 6.4.9 and 6.4.15 for the clock and the reset.
#[test]
fn each_interface_has_its_registers_its_clock_and_its_reset() {
    for interface in BOTH {
        let mut board = board_of(interface);
        board.b.set(reg::CR1, 0).set(reg::OAR1, 0x42);
        for value in [interface.1, 0] {
            board.poke(0x4002_102C, value); // RCC_APBRSTR1
        }
        for register in L090_REGISTERS {
            let value = board.b.read(register.offset);
            assert_eq!(Some(value), register.reset, "{}", register.name);
        }
        board.b.set(reg::CR2, 8);
        board.poke(RCC_APBENR1, 0);
        assert!(board.b.unreadable(reg::CR2).contains("clock"));
    }
}

/// RM sections 29.3.5.4 and 29.3.5.5, with the interrupts of section 10.1.3.
#[test]
fn each_interface_writes_and_reads_an_eeprom_and_interrupts() {
    for interface in BOTH {
        let mut board = board_of(interface);
        board.address(WRITE).addressed().send(0x01).send(0x20).send(0x5A).until(BTF);
        assert!(!board.wait(2).b.requests(interface.2));
        board.or(reg::CR2, ITEVTEN).wait(2);
        assert!(board.b.requests(interface.2));
        board.clear(reg::CR2, ITEVTEN).stop();
        assert_eq!(board.memory(0x0120, 1), [0x5A]);
        board.read_from(0x0120).addressed();
        assert_eq!(board.take(), 0x5A);
        board.no_findings();
    }
}

/// RM sections 29.3.4 and 29.8.4: with OA2MSK at 2, ADD2[2:1] is left out, and
/// with 7 every address but the reserved ones is answered.
#[test]
fn oa2msk_leaves_low_bits_of_the_second_address_out() {
    for (mask, address, answers) in [
        (0, SECOND, true),
        (0, SECOND ^ 0b10, false),
        (2, SECOND ^ 0b110, true),
        (2, SECOND ^ 0b1000, false),
        (7, 0x30, true),
        (7, 0xF2, false),
    ] {
        let mut board = target();
        board.b.set(reg::OAR2, u32::from(SECOND) | mask << 8 | ENDUAL);
        let expected = answers.then_some(BUSY | DUALF);
        assert_eq!(answer(&mut board, address), expected, "{mask} {address:#x}");
    }
}

/// RM sections 29.3.4 and 29.8.2: FREQ is at least 4 MHz, 8 MHz in fast mode
/// and 16 MHz in fast mode plus.
#[test]
fn freq_has_a_least_value_in_each_mode() {
    for (ccr, fine) in [(40, true), (FS | 7, true), (FP | 4, false)] {
        let mut board = board();
        board.b.set(reg::CR1, 0).set(reg::CCR, ccr).set(reg::TRISE, 2);
        board.b.set(reg::CR1, PE | START);
        if fine {
            board.until(SB);
        } else {
            let text = board.stopped_within(1000);
            assert!(text.contains("fast mode plus"), "{text}");
        }
    }
}

/// How many cycles after `start` TIMEOUT is set.
fn timeout(board: &mut Board, start: u64) -> u64 {
    while board.b.read(reg::SR1) & TIMEOUT == 0 {
        board.wait(1);
        assert!(board.now() - start < 100 * STEP, "no time-out");
    }
    board.now() - start
}

/// RM section 29.3.10.4: with TIMOUTEN, TIMEOUT is set once SCL is low for
/// (TIMEOUTA + 1) * 2048 periods. Section 29.8.6: a controller sends a STOP
/// then, and a target lets go of the bus. Table 29-2: TIMEOUT requests the
/// interrupt with ITERREN.
#[test]
fn timeouta_limits_how_long_scl_is_low() {
    for (timeouta, controls) in [(0, false), (3, false), (3, true)] {
        let mut board = if controls { board() } else { target() };
        board.or(reg::CR1, SMBUS).or(reg::CR2, ITERREN);
        board.b.set(reg::TIMEOUTR, TIMOUTEN | timeouta);
        let [scl, _] = board.other;
        if controls {
            board.or(reg::CR1, START).until(SB);
            board.b.set(reg::DR, WRITE);
            // Into a low period of SCL.
            board.wait(100);
            while board.b.mcu.nets().level(board.scl) == Level::High {
                board.wait(1);
            }
        }
        let start = board.now();
        board.b.mcu.drive(scl, Drive::Low);
        let limit = (u64::from(timeouta) + 1) * STEP;
        let after = timeout(&mut board, start);
        assert!((limit - 100..=limit + 2).contains(&after), "{after} of {limit}");
        assert!(board.wait(2).b.requests(IRQ));
        board.b.set(reg::SR1, 0);
        assert!(!board.wait(2).b.requests(IRQ));
        board.b.mcu.drive(scl, Drive::HighZ);
        if controls {
            board.idle();
        }
        assert_eq!(board.wait(3 * STEP).sr().0, 0, "once");
    }
}

/// The same section: with TEXTEN, TIMEOUT is set once a controller holds SCL
/// low for (TIMEOUTB + 1) * 2048 periods in a byte.
#[test]
fn timeoutb_limits_how_long_a_controller_waits_for_software() {
    let mut board = board();
    board.or(reg::CR1, SMBUS).b.set(reg::TIMEOUTR, TEXTEN | 3 << 16);
    board.address(WRITE).addressed().until(TXE);
    for byte in [1, 2] {
        board.wait(3 * STEP);
        assert_eq!(board.sr().0 & TIMEOUT, 0, "each byte has the time anew");
        board.b.set(reg::DR, byte);
        board.until(BTF);
    }
    let start = board.now();
    let after = timeout(&mut board, start);
    assert!((4 * STEP - 2..=4 * STEP + 2).contains(&after), "{after}");
    board.idle();
    assert_eq!(board.sr(), (TIMEOUT, 0));
    // What the other device holds SCL low for does not count.
    board.b.set(reg::SR1, 0);
    board.address(WRITE).wait(100);
    let [scl, _] = board.other;
    board.b.mcu.drive(scl, Drive::Low);
    board.wait(20 * STEP);
    board.b.mcu.drive(scl, Drive::HighZ);
    board.until(ADDR);
    assert_eq!(board.sr().0 & TIMEOUT, 0);
}

/// The same for a target, in the whole of a message.
#[test]
fn timeoutb_limits_how_long_a_target_waits_for_software() {
    let mut board = target();
    board.b.set(reg::TIMEOUTR, TEXTEN | 3 << 16);
    let script = board.script(|c| async move {
        c.start().await;
        let answers = [c.send(FIRST).await, c.send(1).await, c.send(2).await, c.send(3).await];
        c.stop().await;
        answers
    });
    board.until(ADDR);
    board.wait(3 * STEP).addressed().until(BTF);
    let start = board.now();
    let after = timeout(&mut board, start);
    assert!((STEP - 100..=STEP + 10).contains(&after), "{after}");
    assert_eq!(board.done(&script), [true, true, true, false]);
}

/// The same section: with TIDLE, TIMEOUT is set once SCL and SDA are high for
/// (TIMEOUTA + 1) * 4 periods. The model sets it once for each time that they
/// are.
#[test]
fn tidle_tells_that_the_bus_is_idle() {
    let mut board = target();
    board.wait(1000).b.set(reg::TIMEOUTR, TIMOUTEN | TIDLE | 99);
    let start = board.now();
    let after = timeout(&mut board, start);
    assert!((400..=402).contains(&after), "{after}");
    board.b.set(reg::SR1, 0);
    board.wait(2000);
    assert_eq!(board.sr().0, 0, "once");
    let [_, sda] = board.other;
    board.b.mcu.drive(sda, Drive::Low);
    board.wait(1000);
    assert_eq!(board.sr().0, 0, "SDA is low");
    board.b.mcu.drive(sda, Drive::HighZ);
    let start = board.now();
    let after = timeout(&mut board, start);
    assert!((400..=402).contains(&after), "{after}");
}

/// SCL is high for 40 periods in each bit that the controller sends.
#[test]
fn a_controller_that_would_time_out_by_itself_is_a_fault() {
    for (timeouta, fine) in [(9, false), (10, true)] {
        let mut board = board();
        board.or(reg::CR1, SMBUS).b.set(reg::TIMEOUTR, TIMOUTEN | TIDLE | timeouta);
        board.or(reg::CR1, START);
        if fine {
            board.until(SB);
            board.b.set(reg::SR1, 0);
            board.b.set(reg::DR, WRITE);
            board.until(ADDR);
            assert_eq!(board.sr().0 & TIMEOUT, 0);
        } else {
            assert!(board.stopped_within(1000).contains("TIDLE"));
        }
    }
}

/// RM section 29.8.10: nothing is detected without the enables, and section
/// 29.8.6: nor without SMBus mode.
#[test]
fn without_the_enables_there_is_no_time_limit() {
    for (smbus, timeoutr) in [(SMBUS, 0), (0, TIMOUTEN | TEXTEN)] {
        let mut board = board();
        board.or(reg::CR1, smbus).b.set(reg::TIMEOUTR, timeoutr);
        board.address(WRITE).addressed().wait(40 * 8_000);
        assert_eq!(board.sr(), (TXE, MSL | BUSY | TRA));
    }
}

/// RM section 29.8.10: TIMEOUTA and TIDLE are writable with TIMOUTEN at 0 only,
/// and TIMEOUTB with TEXTEN at 0.
#[test]
fn the_time_limits_change_only_while_they_are_off() {
    let mut board = board();
    board.b.set(reg::TIMEOUTR, TIMOUTEN | 5);
    assert!(board.b.refused(reg::TIMEOUTR, TIMOUTEN | 6).contains("TIMOUTEN set"));
    assert!(board.b.refused(reg::TIMEOUTR, TIMOUTEN | TIDLE | 5).contains("TIMOUTEN set"));
    board.b.set(reg::TIMEOUTR, TIMOUTEN | TEXTEN | 7 << 16 | 5);
    assert!(board.b.refused(reg::TIMEOUTR, TIMOUTEN | TEXTEN | 5).contains("TEXTEN set"));
    board.b.set(reg::TIMEOUTR, 7 << 16 | 5).set(reg::TIMEOUTR, 6);
    assert_eq!(board.b.read(reg::TIMEOUTR), 6);
    board.b.set(reg::CR1, 0);
    assert_eq!(board.b.read(reg::TIMEOUTR), 6);
    board.b.set(reg::CR1, SWRST).set(reg::CR1, 0);
    assert_eq!(board.b.read(reg::TIMEOUTR), 0);
}

/// RM table 29-2: SMBALERT requests the interrupt with ITERREN. I2C1's SMBA is
/// on PA15 in AF3 (PY32L090 Datasheet V1.4 table 3-3).
#[test]
fn a_host_is_interrupted_as_smba_falls() {
    let mut board = board();
    alternate(&mut board.b, "PA15", 3);
    board.b.or(0x5000_0004, 1 << 15); // GPIOA_OTYPER
    let smba = board.b.mcu.pad("PA15").unwrap();
    let rails = board.b.mcu.rails;
    let sim = &mut board.b.mcu.sim;
    let outside = sim.component_add("alert", None);
    sim.rails_set(outside, rails);
    let device = sim.build(outside).driver_add(smba, Electrical::PLACEHOLDER);
    sim.drive(device, Drive::High);
    board.or(reg::CR2, ITERREN).or(reg::CR1, SMBUS | SMBTYPE).wait(3);
    assert!(!board.b.requests(IRQ));
    board.b.mcu.drive(device, Drive::Low);
    board.wait(3);
    assert_eq!(board.sr().0, SMBALERT);
    assert!(board.b.requests(IRQ));
}

/// Set up DMA channel 1 for `count` bytes, from memory for the TX request (10h)
/// or to it for the RX request (0Fh). RM section 8.1.3.
fn dma(board: &mut Board, sends: bool, memory: u32, count: u32) {
    const DIR: u32 = 1 << 5;
    const MINC: u32 = 1 << 10;
    board.b.or(RCC_AHBENR, 1).or(0x4002_1040, 1); // DMA, and SYSCFG
    let (request, ccr) = if sends { (0x10, MINC | DIR) } else { (0x0F, MINC) };
    for (address, value) in [
        (0x4002_0008, 0),
        (0x4001_0008, 0x3F3F_3F00 | request), // SYSCFG_CFGR3
        (0x4002_000C, count),
        (0x4002_0010, I2C + reg::DR),
        (0x4002_0014, memory),
        (0x4002_0008, ccr),
        (0x4002_0008, ccr | 1),
    ] {
        board.poke(address, value);
    }
}

/// RM section 29.3.9: the packet error code follows the last byte that the DMA
/// writes. A PEC of its own is not needed.
#[test]
fn the_code_follows_the_dmas_last_byte() {
    let mut board = board();
    board.poke(0x2000_0100, 0x005A_2001);
    dma(&mut board, true, 0x2000_0100, 3);
    board.or(reg::CR1, ENPEC).or(reg::CR2, DMAEN).address(WRITE).addressed().until(BTF);
    board.stop();
    // The PY32F040's test has the same message with the same code.
    assert_eq!(board.memory(0x0120, 3), [0x5A, 0xBB, image(0x0122)]);
    board.no_findings();
}

/// The same section: the byte that comes with one item left is taken for the
/// code, and goes to memory as well. The controller answers it with a NACK.
#[test]
fn the_dmas_last_byte_is_checked_as_the_code() {
    for (code, error) in [(0x2A, 0), (0x2B, PECERR)] {
        let mut board = board();
        board.address(WRITE).addressed().send(0x01).send(0x20).send(0x5A).send(code).until(BTF);
        board.stop();
        board.wait(6 * 8_000).or(reg::CR1, ENPEC).read_from(0x0120).until(ADDR);
        dma(&mut board, false, 0x2000_0200, 2);
        board.or(reg::CR2, DMAEN).addressed().wait(3000);
        board.or(reg::CR1, STOP).idle();
        assert_eq!(board.sr().0, error);
        assert_eq!(board.b.mcu.read(0x2000_0200, Size::Half), Ok(code << 8 | 0x5A));
        board.no_findings();
    }
}

/// The same section: a controller answers the code with a NACK whatever ACK is,
/// though it is right.
#[test]
fn a_controller_answers_the_right_code_with_a_nack() {
    let mut board = board();
    board.address(WRITE).addressed().send(0x01).send(0x20).send(0x5A).send(0x2A).until(BTF);
    board.stop();
    board.wait(6 * 8_000).or(reg::CR1, ENPEC).read_from(0x0120).addressed();
    assert_eq!(board.take(), 0x5A);
    board.or(reg::CR1, PEC);
    assert_eq!(board.take(), 0x2A);
    board.wait(3000);
    assert_eq!(board.sr().0, 0, "no byte follows it");
    board.stop();
    board.no_findings();
}

/// RM section 29.8: what is reserved, and the wake-up from Stop mode.
#[test]
fn what_the_model_does_not_have_is_refused() {
    for (offset, value, what) in [
        (reg::CR1, 1 << 2, "WUPEN"),
        (reg::CR1, 1 << 14, "reserved"),
        (reg::CR1, 1 << 20, "reserved"),
        (reg::CR1, ENARP, "without SMBUS"),
        (reg::CR2, 1 << 16, "reserved"),
        (reg::OAR1, 1 << 14, "reserved"),
        (reg::OAR2, 1 << 11, "reserved"),
        (reg::CCR, 1 << 12, "reserved"),
        (reg::TIMEOUTR, 1 << 13, "reserved"),
        (reg::TIMEOUTR, 1 << 28, "reserved"),
        (reg::OAR3, 1, "0x28"),
    ] {
        let mut board = board();
        board.b.set(reg::CR1, 0);
        let text = board.b.refused(offset, value);
        assert!(text.contains(what), "{offset:#x} {value:#x}: {text}");
    }
    let mut board = board();
    assert_eq!(board.b.set(reg::CR1, WKUP | PE).read(reg::CR1), WKUP | PE);
}

/// AN1112 V1.1 section 5: arbitration between controllers is not supported.
#[test]
fn losing_the_bus_is_a_finding() {
    let mut board = board();
    board.b.mcu.sim.allow(FindingKind::Erratum);
    board.or(reg::CR1, START).until(SB);
    let [_, sda] = board.other;
    board.b.mcu.drive(sda, Drive::Low);
    board.b.set(reg::DR, 0xFE);
    board.until(ARLO);
    assert_eq!(board.b.mcu.sim.findings().len(), 1);
}
