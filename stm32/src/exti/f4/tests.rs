//! Tests of EXTI on a whole STM32F411RE whose core sleeps while the test reads
//! and writes registers at chosen cycles, as a debugger would, and drives pins:
//! RM0383 rev 4 chapter 10. The F3's tests have what both series share.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_core::{ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_ARM, elf_parse};

use crate::stm32f411::{Config, Standalone, device};
use crate::testing::boot0_low;

const EXTI: u32 = 0x4001_3C00;
const SYSCFG_EXTICR1: u32 = 0x4001_3808;
const SYSCFG_EXTICR4: u32 = 0x4001_3814;
const RCC_AHB1ENR: u32 = 0x4002_3830;
const RCC_APB2ENR: u32 = 0x4002_3844;

const IMR: u32 = 0x00;
const EMR: u32 = 0x04;
const RTSR: u32 = 0x08;
const FTSR: u32 = 0x0C;
const SWIER: u32 = 0x10;
const PR: u32 = 0x14;

/// The lines that EXTI has: 0 to 18, 21 and 22. Section 10.3.1.
const LINES: u32 = 0x0067_FFFF;

/// The F411 sleeping in a WFI loop, with ports A, C and H and SYSCFG clocked.
struct Bench {
    mcu: Standalone,
}

fn bench() -> Bench {
    let mut mcu = boot0_low(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.write(RCC_AHB1ENR, Size::Word, 1 << 0 | 1 << 2 | 1 << 7).unwrap();
    mcu.write(RCC_APB2ENR, Size::Word, 1 << 14).unwrap();
    Bench { mcu }
}

impl Bench {
    /// Let the chip run up to `cycle`.
    fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    /// The driver of a part outside the chip on `pin`, which it drives high.
    fn driver(&mut self, pin: &str) -> DriverId {
        let bench = self.mcu.sim.component_add("bench", None);
        self.mcu.sim.rails_set(bench, self.mcu.rails);
        let net = self.mcu.pad(pin).unwrap();
        let driver = self.mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        self.mcu.drive(driver, Drive::High);
        driver
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        self.mcu.write(EXTI + offset, Size::Word, value).map_err(of_exti)
    }

    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(EXTI + offset, Size::Word).unwrap()
    }

    /// The interrupts requested at `cycle`, one bit each.
    fn requests(&self, cycle: u64) -> u64 {
        self.mcu.chip.io.interrupts(cycle).low()
    }
}

/// The fault of EXTI in `fault`.
#[track_caller]
fn of_exti(fault: Fault) -> PeripheralFault {
    match fault {
        Fault::Component { fault: ComponentFault::Peripheral { peripheral, fault }, .. }
            if peripheral == "EXTI" =>
        {
            fault
        }
        other => panic!("not EXTI's: {other}"),
    }
}

/// EXTI refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// Sections 10.3.1 to 10.3.6: every register resets to 0, with every line
/// masked. Table 38: there is no second set.
#[test]
fn there_is_one_set_of_registers_that_resets_to_0() {
    let mut b = bench();
    for offset in [IMR, EMR, RTSR, FTSR, SWIER, PR] {
        assert_eq!(b.read(offset), 0, "at {offset:#04X}");
    }
    for offset in [0x18, 0x20] {
        let fault = PeripheralFault::NoModel { register: None, offset };
        assert_eq!(b.write(offset, 0), Err(fault));
    }
}

/// Section 10.3: lines 0 to 18, 21 and 22 have a bit, and the others are
/// reserved.
#[test]
fn a_reserved_bit_is_refused() {
    let mut b = bench();
    b.set(IMR, LINES).set(EMR, LINES);
    assert_eq!((b.read(IMR), b.read(EMR)), (LINES, LINES));
    for (offset, what) in [
        (IMR, "a reserved bit of EXTI_IMR"),
        (EMR, "a reserved bit of EXTI_EMR"),
        (RTSR, "a reserved bit of EXTI_RTSR"),
        (FTSR, "a reserved bit of EXTI_FTSR"),
        (SWIER, "a reserved bit of EXTI_SWIER"),
        (PR, "a reserved bit of EXTI_PR"),
    ] {
        for bit in [19, 20, 23] {
            assert_eq!(b.write(offset, 1 << bit), refused(what), "bit {bit}");
        }
    }
}

/// The manual does not say which accesses EXTI takes. On an STM32F411RET6, a
/// byte or a half-word written to EXTI_RTSR changes nothing else.
#[test]
fn a_narrow_write_changes_only_its_own_bytes() {
    let mut b = bench();
    for (at, size, value, word) in [
        (0, Size::Half, 0x2001, 0x2001),
        (1, Size::Byte, 0x20, 0x2001),
        (0, Size::Byte, 0x05, 0x2005),
        (2, Size::Half, 0x0002, 0x2_2005),
        (0, Size::Half, 0x0000, 0x2_0000),
    ] {
        b.mcu.write(EXTI + RTSR + at, size, value).unwrap();
        assert_eq!(b.read(RTSR), word, "{at}, {size:?}");
    }
    assert_eq!(b.mcu.read(EXTI + RTSR + 2, Size::Byte), Ok(0x02));
}

/// Section 10.3.6: writing 1 clears a bit of EXTI_PR, and writing 0 does
/// nothing, so a byte clears none of the others.
#[test]
fn a_byte_written_to_pr_clears_its_own_bits_alone() {
    let mut b = bench();
    b.set(IMR, 0x0101).set(SWIER, 0x0101);
    b.mcu.write(EXTI + PR + 1, Size::Byte, 0x01).unwrap();
    assert_eq!((b.read(PR), b.read(SWIER)), (0x0001, 0x0001));
    // A second trigger of line 8, and none of line 0.
    b.mcu.write(EXTI + SWIER + 1, Size::Byte, 0x01).unwrap();
    assert_eq!(b.read(PR), 0x0101);
}

/// Section 10.2.5: a software trigger acts on an unmasked line alone. On an
/// STM32F411RET6 it still sets the bit of EXTI_SWIER, and unmasking the line
/// later or a second trigger brings nothing.
#[test]
fn a_software_trigger_of_a_masked_line_is_lost() {
    let mut b = bench();
    b.set(SWIER, 1 << 13);
    assert_eq!((b.read(SWIER), b.read(PR)), (1 << 13, 0));
    b.set(IMR, 1 << 13).set(SWIER, 1 << 13);
    assert_eq!(b.read(PR), 0);
    b.set(PR, 1 << 13);
    assert_eq!(b.read(SWIER), 0);
    b.set(SWIER, 1 << 13);
    assert_eq!(b.read(PR), 1 << 13);
}

/// Section 10.3.4: FTSR selects the falling edge, which sets the line's bit in
/// PR (section 10.3.6), and writing 1 clears it. Table 37: lines 10 to 15 share
/// vector 40. PC13 is the button of the NUCLEO-F411RE.
#[test]
fn a_falling_edge_on_pc13_requests_exti15_10_until_its_pending_bit_is_cleared() {
    let mut b = bench();
    let pc13 = b.driver("PC13");
    b.mcu.write(SYSCFG_EXTICR4, Size::Word, 0b0010 << 4).unwrap();
    b.set(IMR, 1 << 13).set(FTSR, 1 << 13);
    let time = b.mcu.time_of_cycle(100);
    b.mcu.driver_schedule(pc13, Drive::Low, time);
    assert_eq!(b.at(100).read(PR), 0);
    assert_eq!(b.at(101).read(PR), 1 << 13);
    assert_eq!(b.requests(102), 1 << 40);
    b.set(PR, 1 << 13);
    assert_eq!((b.read(PR), b.requests(103)), (0, 0));
}

/// Section 7.2.3: 0111 puts line 0 on PH0. Section 10.3.3: RTSR selects the
/// rising edge.
#[test]
fn a_line_can_be_on_port_h() {
    let mut b = bench();
    let (pa0, ph0) = (b.driver("PA0"), b.driver("PH0"));
    b.mcu.write(SYSCFG_EXTICR1, Size::Word, 0b0111).unwrap();
    b.set(IMR, 1).set(RTSR, 1);
    for (driver, drive, cycle) in
        [(pa0, Drive::Low, 100), (pa0, Drive::High, 110), (ph0, Drive::Low, 120)]
    {
        let time = b.mcu.time_of_cycle(cycle);
        b.mcu.driver_schedule(driver, drive, time);
    }
    assert_eq!(b.at(150).read(PR), 0, "PA0's edges and PH0's falling one");
    b.mcu.drive(ph0, Drive::High);
    assert_eq!(b.at(160).read(PR), 1);
}

/// Table 37: lines 0 to 4 have vectors 6 to 10, lines 5 to 9 share 23, lines 10
/// to 15 share 40, line 16, the PVD's, has 1, and lines 17, 21 and 22, the
/// RTC's, have 41, 2 and 3. Section 10.3.5: a software trigger of an unmasked
/// line sets its pending bit.
#[test]
fn each_line_requests_the_vector_of_table_37() {
    let vectors = [6, 7, 8, 9, 10, 23, 23, 23, 23, 23, 40, 40, 40, 40, 40, 40, 1];
    let rtc = [(17, 41), (21, 2), (22, 3)];
    for (line, vector) in vectors.into_iter().enumerate().chain(rtc) {
        let mut b = bench();
        b.set(IMR, 1 << line).at(100).set(SWIER, 1 << line);
        assert_eq!((b.read(SWIER), b.read(PR)), (1 << line, 1 << line));
        assert_eq!(b.requests(101), 1 << vector, "line {line}");
    }
}

/// Section 10.2.5: lines 16 and 18 are the PVD's and USB's, which have no
/// models. Table 37 gives USB the vector of its line.
#[test]
fn the_lines_of_sources_without_a_model_are_refused() {
    let mut b = bench();
    let pvd = refused("an edge of the PVD's output, on EXTI line 16");
    assert_eq!(b.write(RTSR, 1 << 16), pvd);
    let edge = "an edge of USB's wake-up, on EXTI line 18";
    assert_eq!(b.write(FTSR, 1 << 18), refused(edge));
    let trigger = "a software trigger of EXTI line 18, whose vector USB has";
    assert_eq!(b.write(SWIER, 1 << 18), refused(trigger));
}
