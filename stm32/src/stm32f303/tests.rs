use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{Component, ComponentFault, Fault, FindingKind, Lines, PeripheralFault};
use microsim_desc::Limits;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::CoreConfig;
use crate::clocks::TOO_FAST;

/// RM0316 rev 10 table 3: flash memory from 0x0800_0000 and 64 Kbytes of
/// SRAM from 0x2000_0000. DocID026415 rev 5 table 2: 512 Kbytes of flash on
/// the xE parts.
#[test]
fn the_part_has_the_flash_and_sram_of_its_size() {
    assert_eq!(device().flash, (0x0800_0000, 0x8_0000));
    assert_eq!(device().ram, (0x2000_0000, 0x1_0000));
}

#[test]
fn a_part_the_chip_does_not_have_is_refused() {
    let error = part("STM32F303RCT").unwrap_err();
    assert_eq!(error.message, "STM32F303xE has no part STM32F303RCT");
}

/// RM0316 rev 10 section 9.2.6: "After a system reset, the HSI oscillator
/// is selected as system clock", and section 9.2.2: the HSI is 8 MHz.
#[test]
fn the_core_starts_at_8_mhz() {
    assert_eq!(device().reset_hz, 8_000_000);
}

/// RM0316 rev 10 section 14.1.1: "4 bits of interrupt priority are used",
/// and table 82 numbers the vectors up to 84, SPI4's. DocID026415 rev 5
/// section 3.2: the core has the FPU and the MPU.
#[test]
fn the_core_is_a_cortex_m4_with_85_interrupts_and_16_priorities() {
    let CoreConfig::Armv7m(core) = device().core else { panic!("not an ARMv7-M core") };
    assert_eq!((core.irq_count, core.priority_bits), (85, 4));
    assert_eq!((core.dsp, core.fpu, core.mpu), (true, true, true));
    assert_eq!(device().peripheral("SPI4").unwrap().interrupts, [84]);
}

/// ES0261 rev 5 covers revision Y alone, which is what the description is of,
/// and the one revision that a chip can be built as.
#[test]
fn the_chip_is_revision_y() {
    let revision = device().revision.as_ref().map(|revision| revision.name.as_str());
    assert_eq!(revision, Some("Y"));
    assert!(Config::new(device()).revision("Y").is_ok());
    assert!(Config::new(device()).revision("Z").is_err());
}

/// RM0316 rev 10 section 4.5.7: read protection level 0, RDP 0xAA with its
/// complement 0x55, is the "ST production set up".
#[test]
fn the_option_bytes_are_shipped_without_read_protection() {
    let [user] = &device().options[..] else { panic!("one word of options") };
    assert_eq!(user.shipped & 0xFFFF, 0x55AA);
}

/// DocID026415 rev 5 table 2: the LQFP64 parts have 26 normal I/Os and 25
/// 5-volt tolerant ones. Table 13: PA5 on pin 21 and PB9 on pin 62.
#[test]
fn the_lqfp64_has_51_gpio_pins() {
    let ports = device().pins.iter().filter(|pin| pin.starts_with('P'));
    assert_eq!(ports.count(), 51);
    let pins = &device().pins;
    assert!(["PA5", "PB9"].iter().all(|pad| pins.iter().any(|pin| pin == pad)));
    assert!(!pins.iter().any(|pin| pin == "PE2"));
}

/// DocID026415 rev 5 table 13: PC14-OSC32_IN, PC15-OSC32_OUT, PF0-OSC_IN
/// and PF1-OSC_OUT.
#[test]
fn the_crystals_go_on_pc14_and_pc15_and_pf0_and_pf1() {
    assert_eq!(device().lse_pins, Some(["PC14".into(), "PC15".into()]));
    assert_eq!(device().hse_pins, Some(["PF0".into(), "PF1".into()]));
}

/// DocID026415 rev 5 table 14, a sample of each port: the NUCLEO-F303RE's
/// USART2 on PA2 and PA3, TIM2_CH1/TIM2_ETR as both signals, SPI3 with its
/// I2S names and I2S3ext, a debug pin of two names, and the FMC.
#[test]
fn pads_carry_the_alternate_functions_of_table_14() {
    let chip = crate::f3::stm32f303xe().unwrap();
    let carries = |pad: &str, af: Option<u8>, peripheral: Option<&str>, signal: &str| {
        let pad = chip.pads.iter().find(|candidate| candidate.name == pad).unwrap();
        pad.functions.iter().any(|function| {
            function.af == af
                && function.peripheral.as_deref() == peripheral
                && function.signal == signal
        })
    };
    let cases = [
        ("PA2", Some(7), Some("USART2"), "TX"),
        ("PA3", Some(7), Some("USART2"), "RX"),
        ("PA5", Some(1), Some("TIM2"), "CH1"),
        ("PA5", Some(1), Some("TIM2"), "ETR"),
        ("PA8", Some(0), Some("RCC"), "MCO"),
        ("PA13", Some(0), None, "SWDIO"),
        ("PA13", Some(0), None, "JTMS"),
        ("PB3", Some(6), Some("SPI3"), "SCK"),
        ("PB3", Some(6), Some("SPI3"), "I2S_CK"),
        ("PB4", Some(6), Some("I2S3ext"), "SD"),
        ("PB5", Some(4), Some("I2C1"), "SMBA"),
        ("PC4", Some(7), Some("USART1"), "TX"),
        ("PC10", Some(5), Some("UART4"), "TX"),
        ("PD7", Some(12), Some("FMC"), "NE1"),
        ("PE2", Some(0), None, "TRACECK"),
        ("PF4", Some(2), Some("COMP"), "COMP1_OUT"),
        ("PG10", Some(12), Some("FMC"), "NCE4_1"),
        ("PH0", Some(2), Some("TIM20"), "CH1"),
        ("PA15", Some(15), None, "EVENTOUT"),
        ("PF0", None, None, "OSC_IN"),
    ];
    for (pad, af, peripheral, signal) in cases {
        assert!(carries(pad, af, peripheral, signal), "{pad} AF{af:?} {peripheral:?} {signal}");
    }
}

/// DocID026415 rev 5 table 13: NRST is pin 7, a pin of its own and no
/// port's, which nothing models.
#[test]
fn no_port_pin_carries_nrst() {
    assert_eq!(device().nrst, None);
}

/// DocID026415 rev 5 table 13: VBAT on pin 1, VSSA on 12, VDDA on 13, and
/// VSS and VDD on 18 and 19, 31 and 32, 47 and 48, and 63 and 64.
#[test]
fn the_lqfp64_has_11_supply_pins() {
    let supplies = &device().supplies;
    assert_eq!(supplies.len(), 11, "{supplies:?}");
}

/// "The VDDA supply/reference voltage can be equal to or higher than VDD"
/// (RM0316 rev 10 section 7.1.1), and VBAT may be a battery's (section 7.1.2).
/// Every I/O is on VDD (figure 8).
#[test]
fn the_chip_runs_with_vdda_and_vbat_on_nets_of_their_own() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VDD", "GND", 3.0);
    let (analog, battery) = (sim.net_add("VDDA"), sim.net_add("BAT"));
    let chip = Mcu::builder("U1", Config::new(device()));
    let chip = chip.supply("13", analog).supply("1", battery).rails(rails);
    let id = chip.build(&mut sim).expect("the chip builds");
    for (net, volts) in [(analog, 3.3), (battery, 2.8)] {
        sim.source_add(net, rails.gnd, volts);
    }
    assert_eq!(sim.rails(sim.component_of(id.device())), Some(rails));
    assert!(sim.run_until(Time::from_us(100)).is_ok());
}

/// DocID026415 rev 5 table 21 gives no tRSTTEMPO, so the chip takes the
/// STM32F303xB/C's, DS9118 rev 14 table 26: 1.5 ms at least, 2.5 ms
/// typical and 4.5 ms at most. No hardware test settles the F303xE's.
#[test]
fn the_temporization_is_the_stm32f303xbcs() {
    let (minimum, typical, maximum) =
        (Some(Time::from_us(1500)), Some(Time::from_us(2500)), Some(Time::from_us(4500)));
    assert_eq!(device().temporization, Limits { minimum, typical, maximum });
}

/// DocID026415 rev 5 table 69: a pulse on NRST is not filtered from 500 ns.
#[test]
fn a_pulse_on_nrst_of_500_ns_is_not_filtered() {
    let expected = Limits { minimum: Some(Time::from_ns(500)), typical: None, maximum: None };
    assert_eq!(device().nrst_pulse, Some(expected));
}

/// DocID026415 rev 5 table 40: fHSI is 8 MHz, off by -2.8 to 3.8 % over
/// temperature. tSU(HSI) is 1 to 2 µs.
#[test]
fn the_hsi_is_as_table_40_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let limits = Limits { minimum: hz(7_776_000), typical: hz(8_000_000), maximum: hz(8_304_000) };
    assert_eq!(device().hsi_frequency, limits);
    let ns = |ns| Some(Time::from_ns(ns));
    let limits = Limits { minimum: ns(1_000), typical: None, maximum: ns(2_000) };
    assert_eq!(device().hsi_start_up, limits);
}

/// tLOCK is a parameter of the chip, 200 µs at most by DocID026415 rev 5 table
/// 42. PLLRDY rises that long after PLLON, with the PLL at 16 MHz from the
/// HSI: RM0316 rev 10 sections 9.4.1 and 9.4.2.
#[test]
fn the_pll_locks_after_the_chips_own_lock_time() {
    const CR: u32 = 0x4002_1000;
    const PLLRDY: u32 = 1 << 25;
    let chosen = |lock: &str| Config::new(device()).params(Param::Typical).param("tLOCK", lock);
    for (lock, us) in [("80 us", 80), ("200 us", 200)] {
        let mut mcu = sleeping_as(chosen(lock).unwrap());
        mcu.write(CR + 4, Size::Word, 0b0010 << 18).unwrap();
        let on = mcu.now();
        mcu.write(CR, Size::Word, 0x83 | 1 << 24).unwrap();
        assert_eq!(mcu.advance_to(on + Time::from_us(us - 1)), Ok(Stop::Deadline));
        assert_eq!(mcu.read(CR, Size::Word).map(|cr| cr & PLLRDY), Ok(0), "{lock}");
        assert_eq!(mcu.advance_to(on + Time::from_us(us + 1)), Ok(Stop::Deadline));
        assert_eq!(mcu.read(CR, Size::Word).map(|cr| cr & PLLRDY), Ok(PLLRDY), "{lock}");
    }
    let error = chosen("201 us").unwrap_err();
    assert!(error.to_string().contains("tLOCK"), "{error}");
}

/// DocID026415 rev 5 table 41: fLSI is 30 to 50 kHz, and 40 kHz typical.
/// tsu(LSI) is 85 µs at most.
#[test]
fn the_lsi_is_as_table_41_has_it() {
    let khz = |khz| Some(Frequency::from_khz(khz));
    let limits = Limits { minimum: khz(30), typical: khz(40), maximum: khz(50) };
    assert_eq!(device().lsi_frequency, limits);
    let maximum = Some(Time::from_us(85));
    assert_eq!(device().lsi_start_up, Limits { minimum: None, typical: None, maximum });
}

#[test]
fn the_chip_starts_up_after_its_temporization() {
    assert!(Standalone::new(Config::new(device())).is_ok());
}

/// RM0316 rev 10 sections 9.4.1 and 9.4.10: RCC_CR resets with the HSI on
/// and ready and HSITRIM at 16, and RCC_CSR with PORRSTF and PINRSTF set. A
/// revision Y STM32F303RET6 on a NUCLEO-F303RE sets V18PWRRSTF too, which
/// section 9.4.10's reset value leaves out.
#[test]
fn the_rcc_resets_with_the_hsi_on_and_the_power_on_flags_set() {
    assert_eq!(word_at(0x4002_1000), Ok(0x83));
    assert_eq!(word_at(0x4002_1024), Ok(0x0C80_0000));
}

/// RCC_AHBENR, RM0316 rev 10 section 9.4.6, which resets to 0x14, and its
/// IOPAEN and IOPCEN.
const AHBENR: u32 = 0x4002_1014;
const IOPAEN: u32 = 1 << 17;
const IOPCEN: u32 = 1 << 19;

/// RM0316 rev 10 sections 11.4.1 and 11.4.6: MODER's 01 makes a pin an
/// output and ODR sets its level. Port A's MODER resets to 0xA800_0000.
#[test]
fn a_port_drives_its_pins() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let pa5 = mcu.pad("PA5").unwrap();
    mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN).unwrap();
    mcu.write(0x4800_0014, Size::Word, 1 << 5).unwrap();
    mcu.write(0x4800_0000, Size::Word, 0xA800_0400).unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::High);
}

/// RM0316 rev 10 sections 11.4.1 and 11.4.5: a pin resets as an input, and
/// IDR reads its level. PC13 is the button of the NUCLEO-F303RE.
#[test]
fn a_port_reads_its_pins() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.write(AHBENR, Size::Word, 0x14 | IOPCEN).unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let pc13 = mcu.pad("PC13").unwrap();
    let button = mcu.nets_mut().driver_add(pc13, bench, Electrical::PLACEHOLDER);
    for (drive, idr) in [(Drive::High, 1 << 13), (Drive::Low, 0)] {
        mcu.drive(button, drive);
        assert_eq!(mcu.read(0x4800_0810, Size::Word), Ok(idr));
    }
}

/// Run the chip at 72 MHz from the HSI's PLL, x9 from PREDIV's 8 MHz, with
/// LATENCY at `latency` and PCLK1 at 36 MHz.
fn run_at_72_mhz(latency: u32) -> (Standalone, Result<Stop, Fault>) {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r2, [r1]
            ldr r3, =0x001C8400
            str r3, [r0, #4]
            ldr r3, [r0]
            orr r3, r3, #0x01000000
            str r3, [r0]
        wait:
            ldr r3, [r0]
            tst r3, #0x02000000
            beq wait
            ldr r3, [r0, #4]
            orr r3, r3, #2
            str r3, [r0, #4]
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0..3].copy_from_slice(&[0x4002_1000, 0x4002_2000, 0x10 | latency]);
    let stop = mcu.run_until(Time::from_us(300));
    (mcu, stop)
}

/// RM0316 rev 10 section 4.5.1: LATENCY 010, "Two wait states, if 48 < HCLK
/// ≤ 72 MHz". With them the chip runs at 72 MHz, and RCC_CFGR's SWS reads
/// the PLL (section 9.4.2).
#[test]
fn the_chip_runs_at_72_mhz_with_two_wait_states() {
    let (mut mcu, stop) = run_at_72_mhz(2);
    assert_eq!(stop, Ok(Stop::Halted), "the program ends in a loop");
    assert_eq!(mcu.read(0x4002_1004, Size::Word).map(|cfgr| cfgr >> 2 & 3), Ok(0b10));
}

/// RM0316 rev 10 section 4.5.1: one wait state is good for 48 MHz at most,
/// so switching to 72 MHz is refused.
#[test]
fn the_chip_refuses_72_mhz_with_one_wait_state() {
    let fault = PeripheralFault::Unmodelled { what: TOO_FAST };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: "RCC".into(), fault };
    assert_eq!(run_at_72_mhz(1).1, Err(Fault::Component { component, fault }));
}

/// The word at `addr`, loaded by a program.
fn word_at(addr: u32) -> Result<u32, Fault> {
    let mut mcu = chip_loading_from(addr);
    mcu.step().map(|()| mcu.cpu.r[1])
}

/// Run a program that loads a word from `addr`.
fn load_from(addr: u32) -> Result<(), Fault> {
    chip_loading_from(addr).step()
}

/// A chip whose program loads a word from `addr` into r1.
fn chip_loading_from(addr: u32) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r1, [r0]
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = addr;
    mcu
}

/// The CCM SRAM, RM0316 rev 10 table 3.
const CCM: u32 = 0x1000_0000;

/// The core reads and writes the 16 Kbytes of CCM SRAM, and runs code from
/// them: RM0316 rev 10 sections 3.1.1 and 3.1.2 make it a target of the I-bus
/// and the D-bus. Its last word is at 0x1000_3FFC (table 3), and nothing is
/// after it.
#[test]
fn the_core_reads_writes_and_runs_from_ccm_sram() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x10003FFC
            ldr r1, =0xA5A55A5A
            str r1, [r0]
            ldr r2, [r0]
            @ MOVS R3, #7 and BX LR, run from the CCM SRAM.
            ldr r0, =0x10000000
            ldr r1, =0x47702307
            str r1, [r0]
            orr r0, r0, #1
            blx r0
            b .
        "
    );
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.reg(2), mcu.cpu.reg(3)), (0xA5A5_5A5A, 7));
    assert_eq!(mcu.read(CCM + 0x3FFC, Size::Word), Ok(0xA5A5_5A5A));
    assert!(mcu.read(CCM + 0x4000, Size::Word).is_err());
}

/// RM0316 rev 10 sections 3.3.2 and 12.1.2: PAGEx_WP in SYSCFG_RCR protects
/// page x of the CCM SRAM, of 1 Kbyte, from writes. The manual does not say
/// what a write to it does, so the model refuses it. The page before is
/// written.
#[test]
fn a_write_to_a_page_of_ccm_sram_that_syscfg_rcr_protects_is_refused() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            @ SYSCFGEN in RCC_APB2ENR, and PAGE1_WP in SYSCFG_RCR.
            ldr r0, =0x40021018
            movs r1, #1
            str r1, [r0]
            ldr r0, =0x40010004
            movs r1, #2
            str r1, [r0]
            ldr r0, =0x10000000
            movs r1, #9
            str r1, [r0, #0x3FC]
            ldr r2, [r0, #0x400]
            str r1, [r0, #0x400]
            b .
        "
    );
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let what = "a write to a page of the CCM SRAM that SYSCFG_RCR protects";
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Unmodelled { what };
    assert_eq!(mcu.run(1_000), Err(Fault::Component { component, fault }));
    assert_eq!(mcu.read(CCM + 0x3FC, Size::Word), Ok(9));
    assert_eq!(mcu.read(CCM + 0x400, Size::Word), Ok(0));
}

/// The fault of `peripheral`, which has no model, at `register`.
fn no_model(peripheral: &str, register: &str, offset: u32) -> Result<(), Fault> {
    let fault = PeripheralFault::NoModel { register: Some(register.into()), offset };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: peripheral.into(), fault };
    Err(Fault::Component { component, fault })
}

/// RM0316 rev 10 section 19.6.1: TSC_CR is at offset 0.
#[test]
fn a_peripheral_without_a_model_names_the_register() {
    assert_eq!(load_from(0x4002_4000), no_model("TSC", "CR", 0));
}

/// RM0316 rev 10 section 9.4.8: PWREN, RCC_APB1ENR's bit 28, is clear after
/// reset, so PWR has no clock.
#[test]
fn pwr_without_its_clock_is_refused() {
    let what = "PWR with its clock disabled in RCC_APB1ENR";
    let fault = PeripheralFault::Unmodelled { what };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::Peripheral { peripheral: "PWR".into(), fault };
    assert_eq!(load_from(0x4000_7000), Err(Fault::Component { component, fault }));
}

/// RM0316 rev 10 table 3: SYSCFG, COMP and OPAMP share a block. Sections
/// 17.5.1 and 18.4.1: COMP1_CSR at 0x1C and OPAMP1_CSR at 0x38 in it. SYSCFG
/// answers at its own registers, and section 12.1.8 gives the STM32F303xE no
/// SYSCFG_CFGR3 at 0x50.
#[test]
fn peripherals_that_share_a_block_each_answer_at_their_registers() {
    let fault =
        PeripheralFault::Unmodelled { what: "SYSCFG with its clock disabled in RCC_APB2ENR" };
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let syscfg = ComponentFault::Peripheral { peripheral: "SYSCFG".into(), fault };
    assert_eq!(load_from(0x4001_0000), Err(Fault::Component { component, fault: syscfg }));
    assert_eq!(load_from(0x4001_001C), no_model("COMP", "COMP1_CSR", 0));
    assert_eq!(load_from(0x4001_0038), no_model("OPAMP", "OPAMP1_CSR", 0));
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::BadDataAddress { addr: 0x4001_0050 };
    assert_eq!(load_from(0x4001_0050), Err(Fault::Component { component, fault }));
}

/// RM0316 rev 10 table 74: SYSCFG's last register on the STM32F303xE is
/// CFGR4 at 0x48. Without a block of its own, it answers only at its
/// registers, and an access past them reaches nothing.
#[test]
fn a_peripheral_without_a_block_answers_only_at_its_registers() {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = ComponentFault::BadDataAddress { addr: 0x4001_004C };
    assert_eq!(load_from(0x4001_004C), Err(Fault::Component { component, fault }));
}

/// RM0316 rev 10 table 3: TIM20 at 0x4001_5000, whose vectors are 77 to 80 in
/// table 82. The chip builds without a model of it, and TIMx_CR1 is at offset
/// 0 (section 20.4.1).
#[test]
fn a_peripheral_past_irq63_without_a_model_names_the_register() {
    assert_eq!(load_from(0x4001_5000), no_model("TIM20", "CR1", 0));
}

/// A chip that sleeps in a WFI loop, built with the typical parameters.
fn sleeping() -> Standalone {
    sleeping_as(Config::new(device()).params(Param::Typical))
}

/// `config`'s chip, which sleeps in a WFI loop.
fn sleeping_as(config: Config) -> Standalone {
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
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// The IWDG, RM0316 rev 10 section 25.4.
const IWDG: u32 = 0x4000_3000;
/// RCC_CSR, section 9.4.10, and its RMVF.
const CSR: u32 = 0x4002_1024;
const RMVF: u32 = 1 << 24;

/// The IWDG's reset sets IWDGRSTF and PINRSTF in RCC_CSR, and stops the
/// watchdog.
///
/// RM0316 rev 10 section 9.4.10: IWDGRSTF is "set by hardware when an
/// independent watchdog reset from VDD domain occurs", and section 9.1.2
/// has every system reset act on NRST. On a revision Y STM32F303RET6 the
/// watchdog that software started does not run on after its reset.
#[test]
fn the_iwdg_reset_sets_iwdgrstf_and_stops_the_watchdog() {
    let mut mcu = sleeping();
    mcu.write(CSR, Size::Word, RMVF).unwrap();
    for key in [0xCCCC, 0x5555] {
        mcu.write(IWDG, Size::Word, key).unwrap();
    }
    mcu.write(IWDG + 0x08, Size::Word, 0x10).unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    // 17 steps of 4 periods of the typical 40 kHz LSI: 1.7 ms.
    mcu.write(IWDG, Size::Word, 0xAAAA).unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(3)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(CSR, Size::Word), Ok(0x2400_0000));
    mcu.write(CSR, Size::Word, RMVF).unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(500)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(CSR, Size::Word), Ok(0));
}

/// IWDG_SR's PVU and RVU each clear at the sixth LSI edge after the write,
/// more than 5 and at most 6 LSI periods later, whatever the prescaler.
///
/// RM0316 rev 10 section 25.4.4 gives each update as taking "up to five RC
/// 40 kHz cycles". A revision Y STM32F303RET6 takes 6 LSI periods, at PR /4
/// and /16 alike.
#[test]
fn the_iwdg_updates_take_6_lsi_periods() {
    let mut mcu = sleeping();
    for key in [0xCCCC, 0x5555] {
        mcu.write(IWDG, Size::Word, key).unwrap();
    }
    // Past the LSI's start-up.
    assert_eq!(mcu.advance_to(Time::from_us(200)), Ok(Stop::Deadline));
    // 25 µs a period at the typical 40 kHz.
    let period = Time::from_us(25);
    for (offset, value, flag) in [(0x04, 2, 1), (0x08, 0x10, 2)] {
        let written = mcu.sim.now();
        mcu.write(IWDG + offset, Size::Word, value).unwrap();
        let mut now = written;
        while mcu.read(IWDG + 0x0C, Size::Word).unwrap() & flag != 0 {
            now += Time::from_us(1);
            assert_eq!(mcu.advance_to(now), Ok(Stop::Deadline));
        }
        let took = now - written;
        assert!(took > period * 5 && took <= period * 6 + Time::from_us(1), "{took:?}");
    }
}

/// USART1, on APB2, and USART2, UART4 and UART5, on APB1: RM0316 rev 10
/// table 3.
const USART1: u32 = 0x4001_3800;
const USART2: u32 = 0x4000_4400;
const UART4: u32 = 0x4000_4C00;
const UART5: u32 = 0x4000_5000;
/// RCC_APB2ENR and RCC_APB1ENR, sections 9.4.7 and 9.4.8, with their U(S)ART
/// enables.
const APB2ENR: u32 = 0x4002_1018;
const APB1ENR: u32 = 0x4002_101C;
const USART1EN: u32 = 1 << 14;
const USART2EN: u32 = 1 << 17;
const UART4EN: u32 = 1 << 19;
const UART5EN: u32 = 1 << 20;

/// A sleeping chip with the clocks of every U(S)ART on.
fn usarts_clocked() -> Standalone {
    let mut mcu = sleeping();
    mcu.write(APB2ENR, Size::Word, USART1EN).unwrap();
    mcu.write(APB1ENR, Size::Word, USART2EN | UART4EN | UART5EN).unwrap();
    mcu
}

/// The fault of `peripheral` at a reserved bit or feature, `what`.
fn unmodelled(peripheral: &str, what: &'static str) -> Fault {
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = PeripheralFault::Unmodelled { what };
    Fault::Component {
        component,
        fault: ComponentFault::Peripheral { peripheral: peripheral.into(), fault },
    }
}

/// USART_ISR resets to TXE and TC.
///
/// RM0316 rev 10 section 29.8.8 gives 0x0200_00C0, with bit 25 set, though
/// it is reserved. A revision Y STM32F303RET6 on a NUCLEO-F303RE reads
/// USART2_ISR as 0x0000_00C0 after reset.
#[test]
fn usart_isr_resets_to_txe_and_tc() {
    let mut mcu = usarts_clocked();
    for usart in [USART1, USART2, UART4, UART5] {
        assert_eq!(mcu.read(usart + 0x1C, Size::Word), Ok(0x0000_00C0), "{usart:#x}");
    }
}

/// RM0316 rev 10 section 29.8.12: the registers end with USART_TDR at 0x28,
/// with no prescaler at 0x2C. A revision Y STM32F303RET6 reads 0 there, and
/// keeps nothing written to it.
#[test]
fn the_usart_has_no_prescaler() {
    let mut mcu = usarts_clocked();
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = PeripheralFault::NoModel { register: None, offset: 0x2C };
    let fault = ComponentFault::Peripheral { peripheral: "USART2".into(), fault };
    let fault = Fault::Component { component, fault };
    assert_eq!(mcu.read(USART2 + 0x2C, Size::Word), Err(fault.clone()));
    assert_eq!(mcu.write(USART2 + 0x2C, Size::Word, 0), Err(fault));
}

/// RM0316 rev 10 section 29.8.1: bits 31 to 29 of USART_CR1 are reserved. A
/// revision Y STM32F303RET6 reads them as 0 after they are written with 1.
#[test]
fn usart_cr1_has_no_fifo_bits() {
    let mut mcu = usarts_clocked();
    for bit in 29..32 {
        let fault =
            unmodelled("USART2", "a reserved bit of USART_CR1 (this instance has no FIFOs)");
        assert_eq!(mcu.write(USART2, Size::Word, 1 << bit), Err(fault), "bit {bit}");
    }
}

/// RM0316 rev 10 table 160: on the STM32F303xD/E, UART4 has DMA and UART5
/// does not. Section 29.8.3: DMAT is bit 7 of USART_CR3, DMAR bit 6.
#[test]
fn uart5_has_no_dma() {
    let mut mcu = usarts_clocked();
    for bits in [1 << 6, 1 << 7] {
        assert_eq!(mcu.write(UART4 + 0x08, Size::Word, bits), Ok(()));
        let fault = unmodelled("UART5", "a reserved bit of USART_CR3 (UART5 has no DMA)");
        assert_eq!(mcu.write(UART5 + 0x08, Size::Word, bits), Err(fault));
    }
}

/// RM0316 rev 10 section 29.8.9: CTSCF, bit 9, and EOBCF, bit 12, are
/// reserved where flow control and smartcard mode are not supported, and
/// table 160 supports neither on UART4 and UART5.
#[test]
fn uart4_and_uart5_have_no_ctscf_and_eobcf() {
    let mut mcu = usarts_clocked();
    for bit in [9, 12] {
        assert_eq!(mcu.write(USART2 + 0x20, Size::Word, 1 << bit), Ok(()));
        for (uart, name) in [(UART4, "UART4"), (UART5, "UART5")] {
            let fault = unmodelled(name, "a reserved bit of USART_ICR");
            assert_eq!(mcu.write(uart + 0x20, Size::Word, 1 << bit), Err(fault), "{name}");
        }
    }
}

/// USART1's bits last USARTDIV cycles of PCLK2, USART2's of PCLK1.
///
/// RM0316 rev 10 section 29.5.4: with oversampling by 16 the baud rate is the
/// kernel clock divided by USARTDIV. Section 9.2: USART1 is on APB2 and the
/// others on APB1, and RCC_CFGR3's USARTxSW selects PCLK after reset (section
/// 9.4.13). DocID026415 rev 5 table 14: PA9 carries USART1_TX and PA2
/// USART2_TX as AF7.
#[test]
fn usart1_counts_pclk2_and_usart2_pclk1() {
    // PCLK1 = HCLK / 2 and PCLK2 = HCLK / 4: PPRE1 100, PPRE2 101 (section
    // 9.4.2).
    for (usart, pin, pclk_divider) in [(USART1, "PA9", 4), (USART2, "PA2", 2)] {
        let mut mcu = usarts_clocked();
        mcu.write(0x4002_1004, Size::Word, 0b100 << 8 | 0b101 << 11).unwrap();
        mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN).unwrap();
        // PA2 or PA9 in alternate-function mode, AF7.
        let index = pin[2..].parse::<u32>().unwrap();
        let (afr, shift) = if index < 8 { (0x20, 4 * index) } else { (0x24, 4 * (index - 8)) };
        mcu.write(0x4800_0000 + afr, Size::Word, 7 << shift).unwrap();
        mcu.write(0x4800_0000, Size::Word, 0xA800_0000 | 0b10 << (2 * index)).unwrap();
        let net = mcu.pad(pin).unwrap();
        mcu.write(usart + 0x0C, Size::Word, 16).unwrap();
        mcu.write(usart, Size::Word, 1 << 3 | 1).unwrap();
        // The idle frame, ten bits, then a byte of 0x00: a start bit and
        // eight bits low.
        let bit = Time::from_ns(125) * (16 * pclk_divider);
        assert_eq!(mcu.advance_to(mcu.sim.now() + bit * 10), Ok(Stop::Deadline));
        mcu.write(usart + 0x28, Size::Word, 0x00).unwrap();
        let start = mcu.sim.now();
        assert_eq!(mcu.advance_to(start + bit * 12), Ok(Stop::Deadline));
        let history: Vec<_> =
            mcu.nets().history(net).iter().copied().filter(|&(time, _)| time >= start).collect();
        assert_eq!(history.len(), 2, "{pin}: {history:?}");
        assert_eq!(history[0].1, Level::Low, "{pin}");
        assert_eq!(history[1], (history[0].0 + bit * 9, Level::High), "{pin}");
    }
}

/// The WWDG, RM0316 rev 10 section 26.5, and its enable in RCC_APB1ENR,
/// section 9.4.8.
const WWDG: u32 = 0x4000_2C00;
const WWDGEN: u32 = 1 << 11;

/// A sleeping chip whose WWDG is started with T at 0x7F and WDGTB at `wdgtb`.
fn wwdg_started(wdgtb: u32) -> Standalone {
    let mut mcu = sleeping();
    mcu.write(APB1ENR, Size::Word, WWDGEN).unwrap();
    mcu.write(CSR, Size::Word, RMVF).unwrap();
    mcu.write(WWDG + 0x04, Size::Word, wdgtb << 7 | 0x7F).unwrap();
    mcu.write(WWDG, Size::Word, 0xFF).unwrap();
    mcu
}

/// The WWDG resets the chip when its counter steps from 0x40 to 0x3F, 64
/// steps after T = 0x7F, which sets WWDGRSTF and PINRSTF.
///
/// RM0316 rev 10 section 26.5.1: the counter steps every 4096 × 2^WDGTB PCLK
/// cycles, and section 26.3 resets the chip "when the 7-bit down-counter is
/// decremented from 0x40 to 0x3F". 64 × 4096 cycles of PCLK1 at 8 MHz is
/// 32.77 ms. A revision Y STM32F303RET6 on a NUCLEO-F303RE resets 32.8 ms
/// after WDGA is set, with RCC_CSR then at 0x4400_0000 (section 9.4.10).
#[test]
fn the_wwdg_resets_the_chip_64_steps_after_it_starts() {
    let mut mcu = wwdg_started(0);
    let start = mcu.sim.now();
    let step = Time::from_ns(125) * 4096;
    assert_eq!(mcu.advance_to(start + step * 64 - Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(CSR, Size::Word), Ok(0));
    assert_eq!(mcu.advance_to(start + step * 64 + Time::from_ms(4)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(CSR, Size::Word), Ok(0x4400_0000));
}

/// WDGTB is bits 8:7 of WWDG_CFR, dividing the counter's clock by 2^WDGTB:
/// RM0316 rev 10 section 26.5.2. At 11, a step is 8 × 4096 cycles of PCLK1.
#[test]
fn wdgtb_is_two_bits_of_wwdg_cfr() {
    let mut mcu = wwdg_started(0b11);
    let start = mcu.sim.now();
    let step = Time::from_ns(125) * 4096 * 8;
    assert_eq!(mcu.advance_to(start + step * 10 + Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(WWDG, Size::Word), Ok(0xFF - 10));
    let fault = unmodelled("WWDG", "a reserved bit of WWDG_CFR");
    assert_eq!(mcu.write(WWDG + 0x04, Size::Word, 1 << 11 | 0x7F), Err(fault));
}

/// The CRC, RM0316 rev 10 section 6.4, and its enable in RCC_AHBENR, section
/// 9.4.6, with the reset value's SRAMEN and FLITFEN.
const CRC: u32 = 0x4002_3000;
const CRCEN: u32 = 1 << 6;

/// CRC_IDR has 8 bits, and keeps what is written to them: RM0316 rev 10
/// section 6.4.2, "General-purpose 8-bit data register bits". A revision Y
/// STM32F303RET6 on a NUCLEO-F303RE keeps only those bits of a write of
/// 0xFFFF_FFFF.
#[test]
fn crc_idr_has_8_bits() {
    let mut mcu = sleeping();
    mcu.write(AHBENR, Size::Word, 0x14 | CRCEN).unwrap();
    mcu.write(CRC + 0x04, Size::Word, 0xA5).unwrap();
    assert_eq!(mcu.read(CRC + 0x04, Size::Word), Ok(0xA5));
    let fault = unmodelled("CRC", "a reserved bit of CRC_IDR");
    assert_eq!(mcu.write(CRC + 0x04, Size::Word, 0x1A5), Err(fault));
}

/// The CRC computes CRC-32 after reset: RM0316 rev 10 section 6.4.5 resets
/// CRC_POL to 0x04C1_1DB7, and section 6.4.1 CRC_DR to 0xFFFF_FFFF. Without
/// reversal, CRC-32/MPEG-2 of the word 0x1234_5678 is 0xDF8A_8A2B, which a
/// revision Y STM32F303RET6 on a NUCLEO-F303RE reads.
#[test]
fn the_crc_computes_crc_32_after_reset() {
    let mut mcu = sleeping();
    mcu.write(AHBENR, Size::Word, 0x14 | CRCEN).unwrap();
    mcu.write(CRC, Size::Word, 0x1234_5678).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(CRC, Size::Word), Ok(0xDF8A_8A2B));
}

/// DBGMCU, on the core's private peripheral bus: RM0316 rev 10 section 33.16.
const DBGMCU: u32 = 0xE004_2000;

/// DBGMCU_IDCODE reads the F303xD/E's DEV_ID, 0x446, and revision Y's REV_ID,
/// 0x1003 (RM0316 rev 10 section 33.6.1), and ignores writes, as it is
/// read-only.
#[test]
fn dbgmcu_idcode_gives_the_device_and_its_revision() {
    let mut mcu = sleeping();
    assert_eq!(mcu.read(DBGMCU, Size::Word), Ok(0x1003_0446));
    mcu.write(DBGMCU, Size::Word, 0).unwrap();
    assert_eq!(mcu.read(DBGMCU, Size::Word), Ok(0x1003_0446));
}

/// Firmware reads DBGMCU_IDCODE and writes DBGMCU_APB1_FZ through the core's
/// private peripheral bus: RM0316 rev 10 section 33.16.3, "it is still
/// possible for the user software to write to these registers".
#[test]
fn firmware_reaches_dbgmcu() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0xE0042000
            ldr r1, [r0]
            movs r2, #1
            str r2, [r0, #8]
            ldr r3, [r0, #8]
            b .
        "
    );
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.reg(1), mcu.cpu.reg(3)), (0x1003_0446, 1));
}

/// RM0316 rev 10 sections 33.16.3 to 33.16.5: the bits that DBGMCU_CR,
/// DBGMCU_APB1_FZ and DBGMCU_APB2_FZ have, but for TRACE_IOEN, are kept. They
/// are reset "by the PORESET (and not the system reset)", such as the IWDG's.
#[test]
fn a_system_reset_leaves_the_settings_of_dbgmcu() {
    let settings = [(0x04, 0xC7), (0x08, 0x4260_1C37), (0x0C, 0x3F)];
    let mut mcu = sleeping();
    for (offset, value) in settings {
        assert_eq!(mcu.read(DBGMCU + offset, Size::Word), Ok(0));
        mcu.write(DBGMCU + offset, Size::Word, value).unwrap();
    }
    for key in [0xCCCC, 0x5555] {
        mcu.write(IWDG, Size::Word, key).unwrap();
    }
    mcu.write(IWDG + 0x08, Size::Word, 0x10).unwrap();
    assert_eq!(mcu.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    mcu.write(IWDG, Size::Word, 0xAAAA).unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(3)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(CSR, Size::Word).map(|csr| csr & 1 << 29), Ok(1 << 29));
    for (offset, value) in settings {
        assert_eq!(mcu.read(DBGMCU + offset, Size::Word), Ok(value), "{offset:#x}");
    }
}

/// RM0316 rev 10 sections 33.16.3 to 33.16.5: "Only 32-bit access supported",
/// and reserved bits "must be kept at reset value". The trace port has no
/// model.
#[test]
fn what_dbgmcu_does_not_take_is_refused() {
    let mut mcu = sleeping();
    for (offset, bit, what) in [
        (0x04, 5, "the trace port's pins, with DBGMCU_CR's TRACE_IOEN"),
        (0x04, 3, "a reserved bit of DBGMCU_CR"),
        (0x08, 3, "a reserved bit of DBGMCU_APB1_FZ"),
        (0x08, 31, "a reserved bit of DBGMCU_APB1_FZ"),
        (0x0C, 6, "a reserved bit of DBGMCU_APB2_FZ"),
    ] {
        let written = mcu.write(DBGMCU + offset, Size::Word, 1 << bit);
        assert_eq!(written, Err(unmodelled("DBGMCU", what)), "{offset:#x} bit {bit}");
    }
    let what = "an access to DBGMCU narrower than a word";
    assert_eq!(mcu.write(DBGMCU + 4, Size::Half, 1), Err(unmodelled("DBGMCU", what)));
}

/// DMA1 and DMA2, RM0316 rev 10 table 3, and their enables in RCC_AHBENR,
/// section 9.4.6.
const DMA1: u32 = 0x4002_0000;
const DMA2: u32 = 0x4002_0400;
const DMA1EN: u32 = 1 << 0;
const DMA2EN: u32 = 1 << 1;
/// Where the DMA tests' blocks are, in SRAM.
const SOURCE: u32 = 0x2000_0100;
const DESTINATION: u32 = 0x2000_0200;

/// The address of `dma`'s channel `x`'s register at `offset` for channel 1:
/// section 13.6.3 puts channel x's 0x14 × (x - 1) further on.
fn dma_channel(dma: u32, x: u32, offset: u32) -> u32 {
    dma + offset + 0x14 * (x - 1)
}

/// A sleeping chip with both DMAs clocked, and SRAM and the flash interface
/// as after reset.
fn dmas_clocked() -> Standalone {
    let mut mcu = sleeping();
    mcu.write(AHBENR, Size::Word, 0x14 | DMA1EN | DMA2EN).unwrap();
    mcu
}

/// Move `count` items from `cpar` to `cmar`, or the other way with DIR, on
/// `dma`'s channel `x`, enabled with `ccr`.
fn dma_start(mcu: &mut Standalone, dma: u32, x: u32, cpar: u32, cmar: u32, count: u32, ccr: u32) {
    mcu.write(dma_channel(dma, x, 0x10), Size::Word, cpar).unwrap();
    mcu.write(dma_channel(dma, x, 0x14), Size::Word, cmar).unwrap();
    mcu.write(dma_channel(dma, x, 0x0C), Size::Word, count).unwrap();
    mcu.write(dma_channel(dma, x, 0x08), Size::Word, ccr | 1).unwrap();
}

/// DMA_CCRx's bits, RM0316 rev 10 section 13.6.3.
const TCIE: u32 = 1 << 1;
const DIR: u32 = 1 << 4;
const PINC: u32 = 1 << 6;
const MINC: u32 = 1 << 7;
const MEM2MEM: u32 = 1 << 14;

/// DMA2's fifth channel moves a block from memory to memory, and its
/// transfer-complete flag requests IRQ 60.
///
/// RM0316 rev 10 table 75 gives DMA2 5 channels, and table 82 DMA2_CH5 the
/// position 60. Section 13.6.1: TCIF5 is bit 17 of DMA_ISR, and GIF5 bit 16.
#[test]
fn dma2_moves_a_block_on_channel_5_and_requests_irq_60() {
    let mut mcu = dmas_clocked();
    mcu.write(SOURCE, Size::Word, 0x1234_5678).unwrap();
    mcu.write(SOURCE + 4, Size::Word, 0x9ABC_DEF0).unwrap();
    dma_start(
        &mut mcu,
        DMA2,
        5,
        SOURCE,
        DESTINATION,
        2,
        MEM2MEM | PINC | MINC | TCIE | 0b10 << 8 | 0b10 << 10,
    );
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(DESTINATION, Size::Word), Ok(0x1234_5678));
    assert_eq!(mcu.read(DESTINATION + 4, Size::Word), Ok(0x9ABC_DEF0));
    assert_eq!(mcu.read(DMA2, Size::Word), Ok(0b0111 << 16));
    let interrupts = mcu.chip.io.interrupts(mcu.cycles()).low();
    assert_eq!(interrupts, 1 << 60);
}

/// DMA2 has no sixth channel: RM0316 rev 10 table 75.
#[test]
fn dma2_has_five_channels() {
    let mut mcu = dmas_clocked();
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = PeripheralFault::NoModel { register: None, offset: 0x6C };
    let fault = ComponentFault::Peripheral { peripheral: "DMA2".into(), fault };
    let fault = Fault::Component { component, fault };
    assert_eq!(mcu.write(dma_channel(DMA2, 6, 0x08), Size::Word, 0), Err(fault));
    let fault = unmodelled(
        "DMA2",
        "a bit of DMA_IFCR that is reserved, or for a channel the chip does not have",
    );
    assert_eq!(mcu.write(DMA2 + 0x04, Size::Word, 1 << 20), Err(fault));
}

/// The half-transfer flag rises with the only item of a block of one.
///
/// RM0316 rev 10 section 13.6.1 does not say at which item HTIF rises, which
/// leaves a block of one open. A revision Y STM32F303RET6 on a NUCLEO-F303RE
/// reads DMA_ISR as 0x7 after a memory-to-memory block of one item on DMA1's
/// channel 1.
#[test]
fn htif_rises_with_a_block_of_one() {
    let mut mcu = dmas_clocked();
    dma_start(&mut mcu, DMA1, 1, SOURCE, DESTINATION, 1, MEM2MEM);
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(DMA1, Size::Word), Ok(0x7));
}

/// USART2 with BRR = 16, sending on PA2 (AF7, DocID026415 rev 5 table 14),
/// with `cr3`.
fn usart2_sending(cr3: u32) -> Standalone {
    let mut mcu = dmas_clocked();
    mcu.write(APB1ENR, Size::Word, USART2EN).unwrap();
    mcu.write(AHBENR, Size::Word, 0x14 | DMA1EN | DMA2EN | IOPAEN).unwrap();
    mcu.write(0x4800_0020, Size::Word, 7 << 8).unwrap();
    mcu.write(0x4800_0000, Size::Word, 0xA800_0000 | 0b10 << 4).unwrap();
    mcu.write(USART2 + 0x0C, Size::Word, 16).unwrap();
    mcu.write(USART2 + 0x08, Size::Word, cr3).unwrap();
    // TE and UE.
    mcu.write(USART2, Size::Word, 1 << 3 | 1).unwrap();
    mcu
}

/// The bytes that `net` carries as frames of 8 data bits, at `bit` a bit.
fn frames_on(mcu: &Standalone, net: NetId, bit: Time) -> Vec<u8> {
    let history = mcu.nets().history(net);
    let level_at = |time: Time| {
        let changes = history.iter().take_while(|&&(at, _)| at <= time);
        changes.last().map(|&(_, level)| level)
    };
    let half = Time::from_ps(bit.as_ps() / 2);
    let mut bytes = Vec::new();
    let mut from = Time::ZERO;
    while let Some(&(start, _)) =
        history.iter().find(|&&(at, level)| at > from && level == Level::Low)
    {
        let sample =
            |index: u32| level_at(start + bit * u64::from(index) + half) == Some(Level::High);
        bytes.push((0..8).fold(0, |byte, index| byte | u8::from(sample(index + 1)) << index));
        from = start + bit * 9 + half;
    }
    bytes
}

/// DMA1's channel 7 serves USART2_TX, and sends a block through USART2_TDR.
///
/// RM0316 rev 10 table 76 gives channel 7 USART2_TX, and section 29.5.15 has
/// the USART request an item while TXE is set and DMAT, bit 7 of USART_CR3,
/// is. At 8 MHz and BRR = 16 a bit is 2 µs.
#[test]
fn usart2_sends_a_block_by_dma1_channel_7() {
    let mut mcu = usart2_sending(1 << 7);
    for (index, byte) in (0..).zip(b"DMA") {
        mcu.write(SOURCE + index, Size::Byte, u32::from(*byte)).unwrap();
    }
    dma_start(&mut mcu, DMA1, 7, USART2 + 0x28, SOURCE, 3, DIR | MINC);
    let bit = Time::from_us(2);
    assert_eq!(mcu.advance_to(mcu.sim.now() + bit * 40), Ok(Stop::Deadline));
    assert_eq!(mcu.read(dma_channel(DMA1, 7, 0x0C), Size::Word), Ok(0));
    let tx = mcu.pad("PA2").unwrap();
    assert_eq!(frames_on(&mcu, tx, bit), b"DMA");
}

/// A channel serves only the requests of its row in table 76: channel 4
/// serves USART1_TX, so USART2's requests leave it waiting.
#[test]
fn a_dma_channel_serves_only_its_own_requests() {
    let mut mcu = usart2_sending(1 << 7);
    dma_start(&mut mcu, DMA1, 4, USART2 + 0x28, SOURCE, 3, DIR | MINC);
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(80)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(dma_channel(DMA1, 4, 0x0C), Size::Word), Ok(3));
}

/// A DMA transfer to CCM SRAM is a transfer error: RM0316 rev 10 section 3.3
/// gives the DMA no access to it. A revision Y STM32F303RET6 on a
/// NUCLEO-F303RE, moving a word from SRAM to 0x1000_0000 on DMA1's channel 1,
/// reads DMA_ISR as 0x9, with EN clear and DMA_CNDTR1 at 1, as section 13.4.6
/// has it for a reserved address.
#[test]
fn a_dma_transfer_to_ccm_sram_is_a_transfer_error() {
    let mut mcu = dmas_clocked();
    dma_start(&mut mcu, DMA1, 1, SOURCE, 0x1000_0000, 1, MEM2MEM | 0b10 << 8 | 0b10 << 10);
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(DMA1, Size::Word), Ok(0x9));
    assert_eq!(mcu.read(dma_channel(DMA1, 1, 0x08), Size::Word), Ok(0x4A00));
    assert_eq!(mcu.read(dma_channel(DMA1, 1, 0x0C), Size::Word), Ok(1));
}

/// TIM6 and TIM7, RM0316 rev 10 table 3, their enables in RCC_APB1ENR, section
/// 9.4.8, and RCC_CFGR, section 9.4.2.
const TIM6: u32 = 0x4000_1000;
const TIM7: u32 = 0x4000_1400;
const TIM6EN: u32 = 1 << 4;
const TIM7EN: u32 = 1 << 5;
const CFGR: u32 = 0x4002_1004;

/// The offsets of a timer's registers, section 22.4.
const TIM_CR1: u32 = 0x00;
const TIM_DIER: u32 = 0x0C;
const TIM_SR: u32 = 0x10;
const TIM_PSC: u32 = 0x28;
const TIM_ARR: u32 = 0x2C;

/// A sleeping chip with TIM6 and TIM7 clocked, and RCC_CFGR at `cfgr`.
fn basic_timers(cfgr: u32) -> Standalone {
    let mut mcu = sleeping();
    mcu.write(CFGR, Size::Word, cfgr).unwrap();
    mcu.write(APB1ENR, Size::Word, TIM6EN | TIM7EN).unwrap();
    mcu
}

/// TIMx_ARR of TIM6 and TIM7 resets to 0xFFFF: RM0316 rev 10 section 22.4.8.
/// A revision Y STM32F303RET6 on a NUCLEO-F303RE reads 0xFFFF in both.
#[test]
fn basic_timer_arr_resets_to_0xffff() {
    let mut mcu = basic_timers(0);
    for timer in [TIM6, TIM7] {
        assert_eq!(mcu.read(timer + TIM_ARR, Size::Word), Ok(0xFFFF), "{timer:#x}");
    }
}

/// TIM6 counts twice PCLK1 with APB1's prescaler above 1, whatever APB2's.
///
/// RM0316 rev 10 section 9.2: the timers' clock is PCLK "if the APB
/// prescaler is 1, otherwise ... twice the frequency" of PCLK. With HCLK at
/// 8 MHz and PPRE1 at 4, TIM6 counts 4 MHz, so PSC = 3 and ARR = 999 make an
/// update every 1 ms. PPRE2 at 16 does not change it.
#[test]
fn tim6_counts_twice_pclk1() {
    // PPRE1 101, /4, and PPRE2 111, /16 (section 9.4.2).
    let mut mcu = basic_timers(0b101 << 8 | 0b111 << 11);
    mcu.write(TIM6 + TIM_PSC, Size::Word, 3).unwrap();
    mcu.write(TIM6 + TIM_ARR, Size::Word, 999).unwrap();
    // UG loads PSC, which is preloaded (section 22.4.7), and sets UIF.
    mcu.write(TIM6 + 0x14, Size::Word, 1).unwrap();
    mcu.write(TIM6 + TIM_SR, Size::Word, 0).unwrap();
    mcu.write(TIM6 + TIM_CR1, Size::Word, 1).unwrap();
    let start = mcu.sim.now();
    assert_eq!(mcu.advance_to(start + Time::from_us(990)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(TIM6 + TIM_SR, Size::Word), Ok(0));
    assert_eq!(mcu.advance_to(start + Time::from_us(1010)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(TIM6 + TIM_SR, Size::Word), Ok(1));
}

/// TIM7's update requests IRQ 55, TIM7: RM0316 rev 10 table 82. UIE is bit 0
/// of TIMx_DIER (section 22.4.3).
#[test]
fn tim7_requests_irq_55() {
    let mut mcu = basic_timers(0);
    mcu.write(TIM7 + TIM_ARR, Size::Word, 99).unwrap();
    mcu.write(TIM7 + TIM_DIER, Size::Word, 1).unwrap();
    mcu.write(TIM7 + TIM_CR1, Size::Word, 1).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(20)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 1 << 55);
}

/// TIM6's update requests DMA2's channel 3, as RM0316 rev 10 table 78 has it
/// with SYSCFG_CFGR1 as after reset. UDE is bit 8 of TIMx_DIER (section
/// 22.4.3).
#[test]
fn tim6_updates_request_dma2_channel_3() {
    let mut mcu = basic_timers(0);
    mcu.write(AHBENR, Size::Word, 0x14 | DMA2EN).unwrap();
    for (index, value) in (0..).zip([100, 200, 300]) {
        mcu.write(SOURCE + 4 * index, Size::Word, value).unwrap();
    }
    // Each update writes the next ARR.
    dma_start(&mut mcu, DMA2, 3, TIM6 + TIM_ARR, SOURCE, 3, DIR | MINC | 0b10 << 8 | 0b10 << 10);
    mcu.write(TIM6 + TIM_ARR, Size::Word, 49).unwrap();
    mcu.write(TIM6 + TIM_DIER, Size::Word, 1 << 8).unwrap();
    mcu.write(TIM6 + TIM_CR1, Size::Word, 1).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(100)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(dma_channel(DMA2, 3, 0x0C), Size::Word), Ok(0));
    assert_eq!(mcu.read(TIM6 + TIM_ARR, Size::Word), Ok(300));
}

/// UART4_RX and TIM6_UP, which DMA2's channel 3 ORs, requesting at once are a
/// fault: RM0316 rev 10 section 13.3.2 has "only one request must be enabled
/// at a time".
#[test]
fn two_requests_at_once_on_a_dma_channel_are_refused() {
    let mut mcu = basic_timers(0);
    mcu.write(APB1ENR, Size::Word, TIM6EN | UART4EN).unwrap();
    mcu.write(AHBENR, Size::Word, 0x14 | DMA2EN | IOPCEN).unwrap();
    // PC11, UART4_RX, in alternate-function mode, AF5 (DocID026415 rev 5
    // table 14), with a sender outside the chip holding it high.
    mcu.write(0x4800_0824, Size::Word, 5 << 12).unwrap();
    mcu.write(0x4800_0800, Size::Word, 0b10 << 22).unwrap();
    let rx = mcu.pad("PC11").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let sender = mcu.nets_mut().driver_add(rx, bench, Electrical::PLACEHOLDER);
    mcu.drive(sender, Drive::High);
    // UART4 with BRR = 16, 2 µs a bit, DMAR, then UE and RE.
    mcu.write(UART4 + 0x0C, Size::Word, 16).unwrap();
    mcu.write(UART4 + 0x08, Size::Word, 1 << 6).unwrap();
    mcu.write(UART4, Size::Word, 1 << 2 | 1).unwrap();
    // TIM6 requests at its first update, which nothing serves yet.
    mcu.write(TIM6 + TIM_ARR, Size::Word, 9).unwrap();
    mcu.write(TIM6 + TIM_DIER, Size::Word, 1 << 8).unwrap();
    mcu.write(TIM6 + TIM_CR1, Size::Word, 1).unwrap();
    // A frame of 0x00 on PC11: the start bit and eight bits low, then the
    // stop bit high. UART4 then requests too, with RXNE set.
    let start = mcu.sim.now() + Time::from_us(10);
    mcu.driver_schedule(sender, Drive::Low, start);
    mcu.driver_schedule(sender, Drive::High, start + Time::from_us(18));
    assert_eq!(mcu.advance_to(start + Time::from_us(30)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(UART4 + 0x1C, Size::Word).map(|isr| isr & 1 << 5), Ok(1 << 5));
    dma_start(&mut mcu, DMA2, 3, UART4 + 0x24, DESTINATION, 2, MINC);
    let fault = unmodelled("DMA2", "two DMA requests at once on one channel");
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(10)), Err(fault));
}

/// TIM2, TIM3 and TIM4, RM0316 rev 10 table 3, with their enables in
/// RCC_APB1ENR, section 9.4.8.
const TIM2: u32 = 0x4000_0000;
const TIM3: u32 = 0x4000_0400;
const TIM4: u32 = 0x4000_0800;
const TIM2EN: u32 = 1 << 0;
const TIM3EN: u32 = 1 << 1;
const TIM4EN: u32 = 1 << 2;
const IOPBEN: u32 = 1 << 18;

/// The offsets of more of a timer's registers, section 21.4.
const TIM_SMCR: u32 = 0x08;
const TIM_EGR: u32 = 0x14;
const TIM_CCMR1: u32 = 0x18;
const TIM_CCER: u32 = 0x20;
const TIM_CNT: u32 = 0x24;
const TIM_CCR1: u32 = 0x34;

/// A sleeping chip with TIM2, TIM3 and TIM4 clocked.
fn general_timers() -> Standalone {
    let mut mcu = sleeping();
    mcu.write(APB1ENR, Size::Word, TIM2EN | TIM3EN | TIM4EN).unwrap();
    mcu
}

/// Put `pin`, such as "PA6", in alternate-function mode with `af`.
fn alternate(mcu: &mut Standalone, pin: &str, af: u32) {
    let port = 0x4800_0000 + 0x400 * u32::from(pin.as_bytes()[1] - b'A');
    let index = pin[2..].parse::<u32>().unwrap();
    let (afr, shift) = if index < 8 { (0x20, 4 * index) } else { (0x24, 4 * (index - 8)) };
    let value = mcu.read(port + afr, Size::Word).unwrap();
    mcu.write(port + afr, Size::Word, value & !(0xF << shift) | af << shift).unwrap();
    let moder = mcu.read(port, Size::Word).unwrap();
    mcu.write(port, Size::Word, moder & !(0b11 << (2 * index)) | 0b10 << (2 * index)).unwrap();
}

/// A sleeping chip on the PLL at 72 MHz, as [`run_at_72_mhz`] has it: two wait
/// states, the HSI through PREDIV times 9, and APB1 at HCLK / 2.
fn sleeping_at_72_mhz() -> Standalone {
    sleeping_on_pll(9, 2)
}

/// A sleeping chip on the PLL at 8 MHz × `mul`, from the HSI through PREDIV
/// (RM0316 rev 10 section 9.4.2), with `latency` wait states and APB1 at HCLK
/// / 2.
fn sleeping_on_pll(mul: u32, latency: u32) -> Standalone {
    let mut mcu = sleeping();
    mcu.write(0x4002_2000, Size::Word, 0x10 | latency).unwrap();
    let cfgr = 0x8400 | (mul - 2) << 18;
    mcu.write(CFGR, Size::Word, cfgr).unwrap();
    let cr = mcu.read(0x4002_1000, Size::Word).unwrap();
    mcu.write(0x4002_1000, Size::Word, cr | 1 << 24).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(200)), Ok(Stop::Deadline));
    assert_ne!(mcu.read(0x4002_1000, Size::Word).unwrap() & 1 << 25, 0, "PLLRDY");
    mcu.write(CFGR, Size::Word, cfgr | 2).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(1)), Ok(Stop::Deadline));
    mcu
}

/// The changes on `pin` from `from`, in HCLK cycles.
fn edges_in_cycles(mcu: &Standalone, pin: &str, from: Time) -> Vec<(u64, Level)> {
    let net = mcu.pad(pin).unwrap();
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(net).iter().filter(|&&(time, _)| time >= from);
    history.map(|&(time, level)| (clock.edge_at_or_after(time), level)).collect()
}

/// TIM2, TIM3 and TIM4 make PWM on their first channel's pin at 72 MHz, with
/// APB1 at HCLK / 2, so that the timers count twice PCLK1, 72 MHz.
///
/// RM0316 rev 10 section 21.3.10: PWM mode 1 holds OC1REF high while CNT is
/// below CCR1, so ARR = 71 and CCR1 = 18 make it high for 18 of every 72
/// cycles. DocID026415 rev 5 table 14: TIM2_CH1 is PA0's AF1, TIM3_CH1 PA6's
/// AF2 and TIM4_CH1 PB6's AF2.
#[test]
fn general_timers_make_pwm_at_72_mhz_with_apb1_at_hclk_over_2() {
    for (timer, enable, pin, af) in
        [(TIM2, TIM2EN, "PA0", 1), (TIM3, TIM3EN, "PA6", 2), (TIM4, TIM4EN, "PB6", 2)]
    {
        let mut mcu = sleeping_at_72_mhz();
        mcu.write(APB1ENR, Size::Word, enable).unwrap();
        mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN | IOPBEN).unwrap();
        alternate(&mut mcu, pin, af);
        mcu.write(timer + TIM_ARR, Size::Word, 71).unwrap();
        mcu.write(timer + TIM_CCR1, Size::Word, 18).unwrap();
        // OC1M 110, PWM mode 1, with OC1PE (section 21.4.7), and CC1E
        // (section 21.4.11).
        mcu.write(timer + TIM_CCMR1, Size::Word, 0b110 << 4 | 1 << 3).unwrap();
        mcu.write(timer + TIM_CCER, Size::Word, 1).unwrap();
        mcu.write(timer + TIM_EGR, Size::Word, 1).unwrap();
        mcu.write(timer + TIM_CR1, Size::Word, 1 << 7 | 1).unwrap();
        let from = mcu.sim.now() + Time::from_us(2);
        assert_eq!(mcu.advance_to(from + Time::from_us(3)), Ok(Stop::Deadline));
        let edges = edges_in_cycles(&mcu, pin, from);
        let rises: Vec<_> = edges.iter().filter(|(_, level)| *level == Level::High).collect();
        let falls: Vec<_> = edges.iter().filter(|(_, level)| *level == Level::Low).collect();
        assert!(rises.len() >= 2, "{pin}: {edges:?}");
        assert_eq!(rises[1].0 - rises[0].0, 72, "{pin}: the period");
        let fall = falls.iter().find(|(cycle, _)| *cycle > rises[0].0).unwrap();
        assert_eq!(fall.0 - rises[0].0, 18, "{pin}: the time high");
    }
}

/// TIM2's counter has 32 bits, and TIM3's and TIM4's 16: RM0316 rev 10 section
/// 21.4.12. A revision Y STM32F303RET6 on a NUCLEO-F303RE resets TIM3's and
/// TIM4's ARR to 0xFFFF and TIM2's to 0xFFFF_FFFF, and keeps 16 bits of a
/// write of 0xFFFF_FFFF to TIM3_CCR1.
#[test]
fn tim2_counts_32_bits_and_tim3_and_tim4_16() {
    let mut mcu = general_timers();
    assert_eq!(mcu.read(TIM2 + TIM_ARR, Size::Word), Ok(0xFFFF_FFFF));
    assert_eq!(mcu.read(TIM3 + TIM_ARR, Size::Word), Ok(0xFFFF));
    assert_eq!(mcu.read(TIM4 + TIM_ARR, Size::Word), Ok(0xFFFF));
    mcu.write(TIM2 + TIM_CNT, Size::Word, 0x1_2345).unwrap();
    assert_eq!(mcu.read(TIM2 + TIM_CNT, Size::Word), Ok(0x1_2345));
    // The chip drops the upper bits of a write of 0xFFFF_FFFF to TIM3_CCR1,
    // which section 21.4.16 gives TIM2 only, and the model refuses them.
    let fault = unmodelled("TIM3", "a reserved bit of TIMx_CCRx");
    assert_eq!(mcu.write(TIM3 + TIM_CCR1, Size::Word, 0xFFFF_FFFF), Err(fault));
    assert_eq!(mcu.write(TIM3 + TIM_CCR1, Size::Word, 0xFFFF), Ok(()));
}

/// TS is three bits of TIMx_SMCR, 6:4, on TIM2 to TIM4: RM0316 rev 10 section
/// 21.4.3 has bits 31:17 reserved.
#[test]
fn general_timer_ts_has_three_bits() {
    let mut mcu = general_timers();
    assert_eq!(mcu.write(TIM3 + TIM_SMCR, Size::Word, 0b011 << 4 | 1 << 16), Ok(()));
    let fault = unmodelled("TIM3", "a reserved bit of TIMx_SMCR");
    assert_eq!(mcu.write(TIM3 + TIM_SMCR, Size::Word, 1 << 20), Err(fault));
}

/// TIM3's ITR1 is TIM2's TRGO: RM0316 rev 10 table 125. With MMS 010, TIM2's
/// updates are TRGO (section 21.4.2), and external clock mode 1, SMS 0111,
/// clocks TIM3 with them (section 21.4.3).
#[test]
fn tim3_counts_the_updates_of_tim2_on_itr1() {
    let mut mcu = general_timers();
    mcu.write(TIM2 + TIM_ARR, Size::Word, 9).unwrap();
    mcu.write(TIM2 + 0x04, Size::Word, 0b010 << 4).unwrap();
    mcu.write(TIM3 + TIM_SMCR, Size::Word, 0b001 << 4 | 0b111).unwrap();
    mcu.write(TIM3 + TIM_CR1, Size::Word, 1).unwrap();
    mcu.write(TIM2 + TIM_CR1, Size::Word, 1).unwrap();
    // 10 cycles of TIM2 at 8 MHz an update: 1.25 µs.
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_ns(1250 * 8 + 500)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(TIM3 + TIM_CNT, Size::Word), Ok(8));
}

/// TIM3's trigger requests DMA1's channel 6: RM0316 rev 10 table 76. TG in
/// TIMx_EGR makes a trigger event (section 21.4.6), and TDE, bit 14 of
/// TIMx_DIER, enables its request (section 21.4.4).
#[test]
fn tim3_trigger_requests_dma1_channel_6() {
    let mut mcu = general_timers();
    mcu.write(AHBENR, Size::Word, 0x14 | DMA1EN).unwrap();
    mcu.write(SOURCE, Size::Word, 1234).unwrap();
    dma_start(&mut mcu, DMA1, 6, TIM3 + TIM_ARR, SOURCE, 1, DIR | 0b10 << 8 | 0b10 << 10);
    mcu.write(TIM3 + TIM_DIER, Size::Word, 1 << 14).unwrap();
    mcu.write(TIM3 + TIM_EGR, Size::Word, 1 << 6).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(TIM3 + TIM_ARR, Size::Word), Ok(1234));
}

/// OCREF clear with OCCS clear takes the OCREF_CLR input, which the
/// comparators drive (RM0316 rev 10 section 21.4.3 and chapter 17). They have
/// no model, so a channel with OC1CE then is refused.
#[test]
fn ocref_clear_from_a_comparator_is_refused() {
    let mut mcu = general_timers();
    // OC1M 110 with OC1CE, bit 7 of TIMx_CCMR1 (section 21.4.7).
    let fault = unmodelled(
        "TIM3",
        "a comparator as the source of the timer's OCREF clear (TIMx_SMCR OCCS clear)",
    );
    let written = mcu.write(TIM3 + TIM_CCMR1, Size::Word, 1 << 7 | 0b110 << 4);
    let enabled = written.and_then(|()| mcu.write(TIM3 + TIM_CR1, Size::Word, 1));
    assert_eq!(enabled, Err(fault));
}

/// TIM15, TIM16 and TIM17, RM0316 rev 10 table 3, with their enables in
/// RCC_APB2ENR, section 9.4.7.
const TIM15: u32 = 0x4001_4000;
const TIM16: u32 = 0x4001_4400;
const TIM17: u32 = 0x4001_4800;
const TIM15EN: u32 = 1 << 16;
const TIM16EN: u32 = 1 << 17;
const TIM17EN: u32 = 1 << 18;
const TIM_BDTR: u32 = 0x44;
/// TIMx_BDTR's MOE, sections 23.5.16 and 23.6.14.
const MOE: u32 = 1 << 15;

/// A sleeping chip with TIM15, TIM16 and TIM17 clocked.
fn timers_15_to_17() -> Standalone {
    let mut mcu = sleeping();
    mcu.write(APB2ENR, Size::Word, TIM15EN | TIM16EN | TIM17EN).unwrap();
    mcu
}

/// TIM15, TIM16 and TIM17 make complementary PWM with a dead-time at 72 MHz,
/// on PCLK2, with APB2's prescaler at 1.
///
/// RM0316 rev 10 section 23.4.13: with CC1E and CC1NE set, OC1 is OC1REF and
/// OC1N its inverse, each rising a dead-time of DTG × tDTS after OC1REF's
/// change, with DTG below 128 (section 23.6.14). With ARR = 71, CCR1 = 18 and
/// DTG = 9, OC1 is high for 9 of every 72 cycles and OC1N for 45. DocID026415
/// rev 5 table 14: TIM15's CH1 and CH1N are PA2 and PA1 at AF9, TIM16's PA6
/// and PB6 at AF1, and TIM17's PA7 and PB7 at AF1.
#[test]
fn timers_15_to_17_make_complementary_pwm_with_a_dead_time_at_72_mhz() {
    let timers = [
        (TIM15, TIM15EN, "PA2", "PA1", 9),
        (TIM16, TIM16EN, "PA6", "PB6", 1),
        (TIM17, TIM17EN, "PA7", "PB7", 1),
    ];
    for (timer, enable, pin, complement, af) in timers {
        let mut mcu = sleeping_at_72_mhz();
        mcu.write(APB2ENR, Size::Word, enable).unwrap();
        mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN | IOPBEN).unwrap();
        alternate(&mut mcu, pin, af);
        alternate(&mut mcu, complement, af);
        mcu.write(timer + TIM_ARR, Size::Word, 71).unwrap();
        mcu.write(timer + TIM_CCR1, Size::Word, 18).unwrap();
        mcu.write(timer + TIM_CCMR1, Size::Word, 0b110 << 4 | 1 << 3).unwrap();
        // CC1E and CC1NE (sections 23.5.9 and 23.6.8).
        mcu.write(timer + TIM_CCER, Size::Word, 1 | 1 << 2).unwrap();
        mcu.write(timer + TIM_BDTR, Size::Word, MOE | 9).unwrap();
        mcu.write(timer + TIM_EGR, Size::Word, 1).unwrap();
        mcu.write(timer + TIM_CR1, Size::Word, 1 << 7 | 1).unwrap();
        let from = mcu.sim.now() + Time::from_us(2);
        assert_eq!(mcu.advance_to(from + Time::from_us(3)), Ok(Stop::Deadline));
        for (pin, high) in [(pin, 9), (complement, 45)] {
            let edges = edges_in_cycles(&mcu, pin, from);
            let rises: Vec<_> = edges.iter().filter(|(_, level)| *level == Level::High).collect();
            assert!(rises.len() >= 2, "{pin}: {edges:?}");
            assert_eq!(rises[1].0 - rises[0].0, 72, "{pin}: the period");
            let fall =
                edges.iter().find(|&&(cycle, level)| cycle > rises[0].0 && level == Level::Low);
            assert_eq!(fall.unwrap().0 - rises[0].0, high, "{pin}: the time high");
        }
    }
}

/// TIM15 to TIM17 have no break filter: RM0316 rev 10 sections 23.5.16 and
/// 23.6.14 have bits 31:16 of TIMx_BDTR reserved, where the G0's BKF is.
#[test]
fn timers_15_to_17_have_no_break_filter() {
    let mut mcu = timers_15_to_17();
    for (timer, name) in [(TIM15, "TIM15"), (TIM16, "TIM16"), (TIM17, "TIM17")] {
        let fault = unmodelled(name, "a reserved bit of TIMx_BDTR");
        assert_eq!(mcu.write(timer + TIM_BDTR, Size::Word, 1 << 16), Err(fault), "{name}");
    }
}

/// TIM15 has no CC2DE: RM0316 rev 10 section 23.5.4 has bit 10 of TIM15_DIER
/// reserved, and table 76 no request of TIM15's channel 2.
#[test]
fn tim15_has_no_cc2de() {
    let mut mcu = timers_15_to_17();
    assert_eq!(mcu.write(TIM15 + TIM_DIER, Size::Word, 1 << 9), Ok(()));
    let fault = unmodelled("TIM15", "a reserved bit of TIMx_DIER");
    assert_eq!(mcu.write(TIM15 + TIM_DIER, Size::Word, 1 << 10), Err(fault));
}

/// TIM16_OR's TI1_RMP selects RTCCLK, HSE/32 or MCO as TI1, which RCC does not
/// give the timer, so they are refused: RM0316 rev 10 section 23.6.17. TIM17
/// has no TIMx_OR.
#[test]
fn tim16_refuses_its_ti1_remaps_and_tim17_has_no_or() {
    let mut mcu = timers_15_to_17();
    assert_eq!(mcu.write(TIM16 + 0x50, Size::Word, 0), Ok(()));
    let fault = unmodelled("TIM16", "MCO as TIM16's TI1 input (TIM16_OR TI1_RMP)");
    assert_eq!(mcu.write(TIM16 + 0x50, Size::Word, 0b11), Err(fault));
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    let fault = PeripheralFault::NoModel { register: None, offset: 0x50 };
    let fault = ComponentFault::Peripheral { peripheral: "TIM17".into(), fault };
    assert_eq!(mcu.write(TIM17 + 0x50, Size::Word, 0), Err(Fault::Component { component, fault }));
}

/// The updates of TIM15, TIM16 and TIM17 request DMA1's channels 5, 3 and 1:
/// RM0316 rev 10 table 76. UG makes an update (sections 23.5.6 and 23.6.5),
/// and UDE enables its request (sections 23.5.4 and 23.6.3).
#[test]
fn timer_15_to_17_updates_request_their_dma1_channels() {
    for (timer, x) in [(TIM15, 5), (TIM16, 3), (TIM17, 1)] {
        let mut mcu = timers_15_to_17();
        mcu.write(AHBENR, Size::Word, 0x14 | DMA1EN).unwrap();
        mcu.write(SOURCE, Size::Word, 1234).unwrap();
        dma_start(&mut mcu, DMA1, x, timer + TIM_ARR, SOURCE, 1, DIR | 0b10 << 8 | 0b10 << 10);
        mcu.write(timer + TIM_DIER, Size::Word, 1 << 8).unwrap();
        mcu.write(timer + TIM_EGR, Size::Word, 1).unwrap();
        assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(2)), Ok(Stop::Deadline));
        assert_eq!(mcu.read(timer + TIM_ARR, Size::Word), Ok(1234), "{timer:#x}");
    }
}

/// TIM15's ITR0 is TIM2's TRGO: RM0316 rev 10 table 129.
#[test]
fn tim15_counts_the_updates_of_tim2_on_itr0() {
    let mut mcu = timers_15_to_17();
    mcu.write(APB1ENR, Size::Word, TIM2EN).unwrap();
    mcu.write(TIM2 + TIM_ARR, Size::Word, 9).unwrap();
    mcu.write(TIM2 + 0x04, Size::Word, 0b010 << 4).unwrap();
    mcu.write(TIM15 + TIM_SMCR, Size::Word, 0b111).unwrap();
    mcu.write(TIM15 + TIM_CR1, Size::Word, 1).unwrap();
    mcu.write(TIM2 + TIM_CR1, Size::Word, 1).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_ns(1250 * 8 + 500)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(TIM15 + TIM_CNT, Size::Word), Ok(8));
}

/// TIM1, TIM8 and TIM20, RM0316 rev 10 table 3, with TIM1's and TIM8's enables
/// in RCC_APB2ENR, section 9.4.7.
const TIM1: u32 = 0x4001_2C00;
const TIM8: u32 = 0x4001_3400;
const TIM20: u32 = 0x4001_5000;
const TIM1EN: u32 = 1 << 11;
const TIM8EN: u32 = 1 << 13;

/// A sleeping chip with TIM1 and TIM8 clocked.
fn advanced_timers() -> Standalone {
    let mut mcu = sleeping();
    mcu.write(APB2ENR, Size::Word, TIM1EN | TIM8EN).unwrap();
    mcu
}

/// TIM1 and TIM8 make complementary PWM with a dead-time at 72 MHz, on PCLK2,
/// with APB2's prescaler at 1.
///
/// RM0316 rev 10 section 20.3.15: with CC1E and CC1NE set, OC1 is OC1REF and
/// OC1N its inverse, each rising a dead-time of DTG × tDTS after OC1REF's
/// change, with DTG below 128 (section 20.4.20). With ARR = 71, CCR1 = 18 and
/// DTG = 9, OC1 is high for 9 of every 72 cycles and OC1N for 45. DocID026415
/// rev 5 table 14: TIM1's CH1 and CH1N are PA8 and PA7 at AF6, and TIM8's PC6
/// and PC10 at AF4.
#[test]
fn advanced_timers_make_complementary_pwm_with_a_dead_time_at_72_mhz() {
    for (timer, enable, pin, complement, af) in
        [(TIM1, TIM1EN, "PA8", "PA7", 6), (TIM8, TIM8EN, "PC6", "PC10", 4)]
    {
        let mut mcu = sleeping_at_72_mhz();
        mcu.write(APB2ENR, Size::Word, enable).unwrap();
        mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN | IOPCEN).unwrap();
        alternate(&mut mcu, pin, af);
        alternate(&mut mcu, complement, af);
        mcu.write(timer + TIM_ARR, Size::Word, 71).unwrap();
        mcu.write(timer + TIM_CCR1, Size::Word, 18).unwrap();
        mcu.write(timer + TIM_CCMR1, Size::Word, 0b110 << 4 | 1 << 3).unwrap();
        // CC1E and CC1NE (section 20.4.11).
        mcu.write(timer + TIM_CCER, Size::Word, 1 | 1 << 2).unwrap();
        mcu.write(timer + TIM_BDTR, Size::Word, MOE | 9).unwrap();
        mcu.write(timer + TIM_EGR, Size::Word, 1).unwrap();
        mcu.write(timer + TIM_CR1, Size::Word, 1 << 7 | 1).unwrap();
        let from = mcu.sim.now() + Time::from_us(2);
        assert_eq!(mcu.advance_to(from + Time::from_us(3)), Ok(Stop::Deadline));
        for (pin, high) in [(pin, 9), (complement, 45)] {
            let edges = edges_in_cycles(&mcu, pin, from);
            let rises: Vec<_> = edges.iter().filter(|(_, level)| *level == Level::High).collect();
            assert!(rises.len() >= 2, "{pin}: {edges:?}");
            assert_eq!(rises[1].0 - rises[0].0, 72, "{pin}: the period");
            let fall =
                edges.iter().find(|&&(cycle, level)| cycle > rises[0].0 && level == Level::Low);
            assert_eq!(fall.unwrap().0 - rises[0].0, high, "{pin}: the time high");
        }
    }
}

/// TIM1's and TIM8's events request their own vectors: RM0316 rev 10 table 82
/// gives TIM1 24 to 27 and TIM8 43 to 46, for the break, the update, the
/// trigger and commutation, and the captures and compares.
///
/// Section 20.4.6: BG, UG, TG, COMG and CC1G of TIMx_EGR make the events, and
/// section 20.4.4: BIE, UIE, TIE, COMIE and CC1IE enable their interrupts, at
/// the same bits of TIMx_DIER. COMG needs CCPC, bit 0 of TIMx_CR2 (section
/// 20.4.2).
#[test]
fn advanced_timer_events_request_their_own_vectors() {
    for (timer, first) in [(TIM1, 24), (TIM8, 43)] {
        let events = [(1 << 7, 0), (1, 1), (1 << 6, 2), (1 << 5, 2), (1 << 1, 3)];
        for (event, vector) in events {
            let mut mcu = advanced_timers();
            mcu.write(timer + 0x04, Size::Word, 1).unwrap();
            mcu.write(timer + TIM_DIER, Size::Word, event).unwrap();
            mcu.write(timer + TIM_EGR, Size::Word, event).unwrap();
            assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(1)), Ok(Stop::Deadline));
            let irq = first + vector;
            assert_eq!(
                mcu.chip.io.interrupts(mcu.cycles()).low(),
                1 << irq,
                "{timer:#x} {event:#x}"
            );
        }
    }
}

/// TIM1's update requests DMA1's channel 5 and TIM8's DMA2's channel 1: RM0316
/// rev 10 tables 76 and 78. UDE is bit 8 of TIMx_DIER (section 20.4.4).
#[test]
fn advanced_timer_updates_request_their_dma_channels() {
    for (timer, dma, enable, x) in [(TIM1, DMA1, DMA1EN, 5), (TIM8, DMA2, DMA2EN, 1)] {
        let mut mcu = advanced_timers();
        mcu.write(AHBENR, Size::Word, 0x14 | enable).unwrap();
        mcu.write(SOURCE, Size::Word, 1234).unwrap();
        dma_start(&mut mcu, dma, x, timer + TIM_ARR, SOURCE, 1, DIR | 0b10 << 8 | 0b10 << 10);
        mcu.write(timer + TIM_DIER, Size::Word, 1 << 8).unwrap();
        mcu.write(timer + TIM_EGR, Size::Word, 1).unwrap();
        assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(2)), Ok(Stop::Deadline));
        assert_eq!(mcu.read(timer + TIM_ARR, Size::Word), Ok(1234), "{timer:#x}");
    }
}

/// TIM1's and TIM8's breaks have two inputs with their own filters, but no
/// disarm nor bidirectional mode: RM0316 rev 10 section 20.4.20 has bits 25:16
/// of TIMx_BDTR for BK2P, BK2E, BK2F and BKF, and bits 31:26 reserved. The
/// model refuses BK2E without OSSI and OSSR, so it is left clear.
#[test]
fn advanced_timers_have_no_break_disarm_nor_bidirectional_mode() {
    let mut mcu = advanced_timers();
    for (timer, name) in [(TIM1, "TIM1"), (TIM8, "TIM8")] {
        assert_eq!(mcu.write(timer + TIM_BDTR, Size::Word, 0x2FF << 16), Ok(()), "{name}");
        mcu.write(timer + TIM_BDTR, Size::Word, 0).unwrap();
        let fault = unmodelled(name, "a reserved bit of TIMx_BDTR");
        assert_eq!(mcu.write(timer + TIM_BDTR, Size::Word, 1 << 28), Err(fault), "{name}");
    }
}

/// TIMx_OR of TIM1 and TIM8 remaps the ADCs' analog watchdogs onto ETR
/// (RM0316 rev 10 section 20.4.23), which has no model.
#[test]
fn advanced_timer_or_has_no_model() {
    let mut mcu = advanced_timers();
    assert_eq!(mcu.write(TIM1 + 0x50, Size::Word, 0), no_model("TIM1", "OR", 0x50));
    assert_eq!(mcu.write(TIM8 + 0x50, Size::Word, 0), no_model("TIM8", "OR", 0x50));
}

/// ITR2 is TIM3's TRGO for TIM1 and TIM4's for TIM8: RM0316 rev 10 table 121.
/// With MMS 010, updates are TRGO (section 21.4.2), and external clock mode
/// 1, SMS 0111, clocks the timer with them (section 20.4.3).
#[test]
fn advanced_timers_count_the_updates_of_their_itr2() {
    for (timer, master) in [(TIM1, TIM3), (TIM8, TIM4)] {
        let mut mcu = advanced_timers();
        mcu.write(APB1ENR, Size::Word, TIM3EN | TIM4EN).unwrap();
        mcu.write(master + TIM_ARR, Size::Word, 9).unwrap();
        mcu.write(master + 0x04, Size::Word, 0b010 << 4).unwrap();
        mcu.write(timer + TIM_SMCR, Size::Word, 0b010 << 4 | 0b111).unwrap();
        mcu.write(timer + TIM_CR1, Size::Word, 1).unwrap();
        mcu.write(master + TIM_CR1, Size::Word, 1).unwrap();
        // 10 cycles of the master at 8 MHz an update: 1.25 µs.
        let deadline = mcu.sim.now() + Time::from_ns(1250 * 8 + 500);
        assert_eq!(mcu.advance_to(deadline), Ok(Stop::Deadline));
        assert_eq!(mcu.read(timer + TIM_CNT, Size::Word), Ok(8), "{timer:#x}");
    }
}

/// TIM20 has no model, as DocID026415 rev 5 table 2 gives it to the V and Z
/// parts only, and TIMx_CR1 is at offset 0 (RM0316 rev 10 section 20.4.1).
#[test]
fn tim20_has_no_model() {
    assert_eq!(load_from(TIM20), no_model("TIM20", "CR1", 0));
}

/// The SPIs, RM0316 rev 10 table 3, with their enables in RCC_APB2ENR and
/// RCC_APB1ENR, sections 9.4.7 and 9.4.8.
const SPI1: u32 = 0x4001_3000;
const SPI2: u32 = 0x4000_3800;
const SPI3: u32 = 0x4000_3C00;
const SPI4: u32 = 0x4001_3C00;
const SPI1EN: u32 = 1 << 12;
const SPI2EN: u32 = 1 << 14;
const SPI3EN: u32 = 1 << 15;
const SPI4EN: u32 = 1 << 15;

/// The offsets of an SPI's registers and their bits, RM0316 rev 10 section
/// 30.9.
const SPI_CR2: u32 = 0x04;
const SPI_SR: u32 = 0x08;
const SPI_DR: u32 = 0x0C;
const SPI_MSTR: u32 = 1 << 2;
const SPI_SPE: u32 = 1 << 6;
const SPI_SSI: u32 = 1 << 8;
const SPI_SSM: u32 = 1 << 9;
const SPI_RXONLY: u32 = 1 << 10;
const SPI_RXNE: u32 = 1 << 0;
const SPI_TXDMAEN: u32 = 1 << 1;
const SPI_TXEIE: u32 = 1 << 7;
const SPI_FRXTH: u32 = 1 << 12;
const SPI_LDMA_TX: u32 = 1 << 14;
/// 8-bit frames, DS = 0111.
const SPI_BYTES: u32 = 0b0111 << 8;
/// A controller with the internal NSS high, so that it does not see a mode
/// fault (section 30.5.5).
const SPI_CONTROLLER: u32 = SPI_MSTR | SPI_SSM | SPI_SSI;

/// Put `sck`, `miso` and `mosi` in alternate-function mode with `af`, with
/// MISO pulled down, so that a controller does not read it floating.
fn spi_pins(mcu: &mut Standalone, [sck, miso, mosi]: [&str; 3], af: u32) {
    for pin in [sck, miso, mosi] {
        alternate(mcu, pin, af);
    }
    let port = 0x4800_0000 + 0x400 * u32::from(miso.as_bytes()[1] - b'A');
    let index = miso[2..].parse::<u32>().unwrap();
    let pupdr = mcu.read(port + 0x0C, Size::Word).unwrap();
    mcu.write(port + 0x0C, Size::Word, pupdr & !(0b11 << (2 * index)) | 0b10 << (2 * index))
        .unwrap();
}

/// The bytes on `mosi` from `from`, MSB first, sampled at the rising edges of
/// `sck`, which capture them with CPOL and CPHA clear (section 30.5.6).
fn spi_bytes(mcu: &Standalone, [sck, mosi]: [&str; 2], from: Time) -> Vec<u8> {
    let (sck, mosi) = (mcu.pad(sck).unwrap(), mcu.pad(mosi).unwrap());
    let history = mcu.nets().history(sck);
    let rises = history.iter().filter(|&&(time, level)| time >= from && level == Level::High);
    let bits: Vec<bool> =
        rises.map(|&(time, _)| mcu.nets().level_at(mosi, time) == Level::High).collect();
    let byte = |chunk: &[bool]| chunk.iter().fold(0, |byte, &bit| byte << 1 | u8::from(bit));
    bits.chunks(8).map(byte).collect()
}

/// SPI1 counts PCLK2, and SPI2 and SPI3 PCLK1, so that at 72 MHz with APB1 at
/// HCLK / 2 each has an SCK of 18 MHz, 4 cycles of HCLK, with BR at 001 for
/// SPI1 and 000 for the others.
///
/// RM0316 rev 10 section 30.9.1: BR gives fPCLK / 2^(BR + 1). Sections 9.4.7
/// and 9.4.8 put SPI1 on APB2 and SPI2 and SPI3 on APB1. DocID026415 rev 5
/// table 14: SPI1's SCK, MISO and MOSI are PA5 to PA7 at AF5, SPI2's PB13 to
/// PB15 at AF5, and SPI3's PC10 to PC12 at AF6.
#[test]
fn spis_count_the_pclk_of_their_apb() {
    let spis = [
        (SPI1, APB2ENR, SPI1EN, ["PA5", "PA6", "PA7"], 5, 1),
        (SPI2, APB1ENR, SPI2EN, ["PB13", "PB14", "PB15"], 5, 0),
        (SPI3, APB1ENR, SPI3EN, ["PC10", "PC11", "PC12"], 6, 0),
    ];
    for (spi, enable_register, enable, pins, af, br) in spis {
        let mut mcu = sleeping_at_72_mhz();
        mcu.write(enable_register, Size::Word, enable).unwrap();
        mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN | IOPBEN | IOPCEN).unwrap();
        spi_pins(&mut mcu, pins, af);
        mcu.write(spi, Size::Half, SPI_CONTROLLER | br << 3).unwrap();
        mcu.write(spi, Size::Half, SPI_CONTROLLER | br << 3 | SPI_SPE).unwrap();
        let from = mcu.sim.now();
        mcu.write(spi + SPI_DR, Size::Byte, 0xA5).unwrap();
        assert_eq!(mcu.advance_to(from + Time::from_us(2)), Ok(Stop::Deadline));
        let edges = edges_in_cycles(&mcu, pins[0], from);
        let rises: Vec<_> = edges.iter().filter(|(_, level)| *level == Level::High).collect();
        assert_eq!(rises.len(), 8, "{spi:#x}: {edges:?}");
        assert!(rises.windows(2).all(|pair| pair[1].0 - pair[0].0 == 4), "{spi:#x}: {rises:?}");
        assert_eq!(spi_bytes(&mcu, [pins[0], pins[2]], from), [0xA5], "{spi:#x}");
    }
}

/// An SCK above 24 MHz is a finding: DocID026415 rev 5 table 74 gives fSCK at
/// most 24 MHz, on SPI1 and SPI4, and 18 MHz on the others. At 72 MHz with
/// BR at 000, SPI1's is 36 MHz (RM0316 rev 10 section 30.9.1).
#[test]
fn an_sck_above_table_74_is_a_finding() {
    let mut mcu = sleeping_at_72_mhz();
    mcu.write(APB2ENR, Size::Word, SPI1EN).unwrap();
    mcu.write(SPI1, Size::Half, SPI_CONTROLLER).unwrap();
    let written = mcu.write(SPI1, Size::Half, SPI_CONTROLLER | SPI_SPE);
    let finding = |fault: &ComponentFault| {
        matches!(fault, ComponentFault::Finding { kind: FindingKind::ClockFrequency, .. })
    };
    assert!(
        matches!(&written, Err(Fault::Component { fault, .. }) if finding(fault)),
        "{written:?}"
    );
}

/// SPI1's SCK above 18 MHz and up to 24 MHz is refused: DocID026415 rev 5
/// table 74 allows it only with VDD at 2.7 V or more, which the model does not
/// know. At 48 MHz with BR at 000, SPI1's is 24 MHz (RM0316 rev 10 section
/// 30.9.1), and with BR at 001 12 MHz.
#[test]
fn spi1_refuses_an_sck_that_needs_vdd_at_2v7() {
    let mut mcu = sleeping_on_pll(6, 1);
    mcu.write(APB2ENR, Size::Word, SPI1EN).unwrap();
    mcu.write(SPI1, Size::Half, SPI_CONTROLLER | 1 << 3).unwrap();
    assert_eq!(mcu.write(SPI1, Size::Half, SPI_CONTROLLER | 1 << 3 | SPI_SPE), Ok(()));
    mcu.write(SPI1, Size::Half, SPI_CONTROLLER).unwrap();
    let fault = unmodelled(
        "SPI1",
        "an SCK above 18 MHz on SPI1 or SPI4, which DocID026415 table 74 allows only with VDD \
         at 2.7 V or more",
    );
    assert_eq!(mcu.write(SPI1, Size::Half, SPI_CONTROLLER | SPI_SPE), Err(fault));
}

/// SPI1's TX requests DMA1's channel 3 (RM0316 rev 10 table 76), and with
/// LDMA_TX the last half-word that the DMA writes sends its low byte alone
/// ("Packing with DMA", section 30.5.9): two half-words send three bytes.
#[test]
fn spi1_sends_an_odd_number_of_bytes_by_dma1_channel_3() {
    let mut mcu = sleeping();
    mcu.write(AHBENR, Size::Word, 0x14 | DMA1EN | IOPAEN).unwrap();
    mcu.write(APB2ENR, Size::Word, SPI1EN).unwrap();
    spi_pins(&mut mcu, ["PA5", "PA6", "PA7"], 5);
    mcu.write(SOURCE, Size::Word, 0x0033_2211).unwrap();
    mcu.write(SPI1 + SPI_CR2, Size::Half, SPI_BYTES | SPI_LDMA_TX | SPI_TXDMAEN).unwrap();
    mcu.write(SPI1, Size::Half, SPI_CONTROLLER | 1 << 3).unwrap();
    // PSIZE and MSIZE 01, 16 bits (section 13.6.3).
    dma_start(&mut mcu, DMA1, 3, SPI1 + SPI_DR, SOURCE, 2, DIR | MINC | 0b01 << 8 | 0b01 << 10);
    let from = mcu.sim.now();
    mcu.write(SPI1, Size::Half, SPI_CONTROLLER | 1 << 3 | SPI_SPE).unwrap();
    assert_eq!(mcu.advance_to(from + Time::from_us(30)), Ok(Stop::Deadline));
    assert_eq!(spi_bytes(&mcu, ["PA5", "PA7"], from), [0x11, 0x22, 0x33]);
}

/// SPI2's TXE requests IRQ 36 with TXEIE: RM0316 rev 10 table 82 and section
/// 30.9.2. TXE is set from reset (section 30.9.3).
#[test]
fn spi2_txe_requests_irq_36() {
    let mut mcu = sleeping();
    mcu.write(APB1ENR, Size::Word, SPI2EN).unwrap();
    mcu.write(SPI2 + SPI_CR2, Size::Half, SPI_BYTES | SPI_TXEIE).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 1 << 36);
}

/// SPI4's TXE requests IRQ 84 with TXEIE: RM0316 rev 10 table 82 and section
/// 30.9.2. TXE is set from reset (section 30.9.3), and SPI4EN is bit 15 of
/// RCC_APB2ENR (section 9.4.7).
#[test]
fn spi4_txe_requests_irq_84() {
    let mut mcu = sleeping();
    mcu.write(APB2ENR, Size::Word, SPI4EN).unwrap();
    mcu.write(SPI4 + SPI_CR2, Size::Half, SPI_BYTES | SPI_TXEIE).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(*mcu.chip.io.interrupts(mcu.cycles()), Lines::line(84));
}

/// SPI2 and SPI3 have I2S, and SPI1 not: RM0316 rev 10 table 170. Section
/// 30.9.9 gives SPIx_I2SPR the reset value 0x0002. A revision Y STM32F303RET6
/// on a NUCLEO-F303RE reads it so on SPI2, and reads SPI1's SPIx_I2SCFGR and
/// SPIx_I2SPR as 0 and ignores writes to them. The model faults on SPI1's, as
/// it has no register there.
#[test]
fn spi1_has_no_i2s_registers() {
    let mut mcu = sleeping();
    mcu.write(APB1ENR, Size::Word, SPI2EN | SPI3EN).unwrap();
    mcu.write(APB2ENR, Size::Word, SPI1EN).unwrap();
    assert_eq!(mcu.read(SPI2 + 0x20, Size::Half), Ok(0x0002));
    assert_eq!(mcu.read(SPI3 + 0x20, Size::Half), Ok(0x0002));
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    for offset in [0x1C, 0x20] {
        let fault = PeripheralFault::NoModel { register: None, offset };
        let fault = ComponentFault::Peripheral { peripheral: "SPI1".into(), fault };
        let fault = Fault::Component { component: component.clone(), fault };
        assert_eq!(mcu.read(SPI1 + offset, Size::Half), Err(fault.clone()));
        assert_eq!(mcu.write(SPI1 + offset, Size::Half, 0), Err(fault));
    }
}

/// SPIx_I2SCFGR has bits 15:12 reserved: RM0316 rev 10 section 30.9.8, where
/// the C0's and G0's have ASTRTEN in bit 12. I2S mode is not modelled.
#[test]
fn i2scfgr_has_no_astrten() {
    let mut mcu = sleeping();
    mcu.write(APB1ENR, Size::Word, SPI2EN).unwrap();
    // All but I2SMOD and I2SE.
    assert_eq!(mcu.write(SPI2 + 0x1C, Size::Half, 0x0FBF & !(0b11 << 10)), Ok(()));
    let fault = unmodelled("SPI2", "a reserved bit of SPI_I2SCFGR");
    assert_eq!(mcu.write(SPI2 + 0x1C, Size::Half, 1 << 12), Err(fault));
    // The F3's I2S has a clock of its own, which the model lacks.
    let fault = unmodelled("SPI2", "the SPI's I2S mode (SPI_I2SCFGR I2SMOD)");
    assert_eq!(mcu.write(SPI2 + 0x1C, Size::Half, 1 << 11), Err(fault));
}

/// Clearing SPE right after RXNE rises in receive-only mode ends the frame
/// under way, with no finding: ES0261 rev 5 does not have BSY stay set then,
/// as ES0568 rev 4 section 2.10.1 has it on the STM32C0. RM0316 rev 10 section
/// 30.5.9: with RXONLY the controller receives from SPE on, and the frame that
/// is under way as SPE is cleared still comes in.
#[test]
fn clearing_spe_right_after_rxne_rises_is_no_finding() {
    let mut mcu = sleeping();
    mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN).unwrap();
    mcu.write(APB2ENR, Size::Word, SPI1EN).unwrap();
    spi_pins(&mut mcu, ["PA5", "PA6", "PA7"], 5);
    mcu.write(SPI1 + SPI_CR2, Size::Half, SPI_BYTES | SPI_FRXTH).unwrap();
    let cr1 = SPI_CONTROLLER | 2 << 3 | SPI_RXONLY;
    mcu.write(SPI1, Size::Half, cr1).unwrap();
    mcu.write(SPI1, Size::Half, cr1 | SPI_SPE).unwrap();
    let start = mcu.sim.now();
    while mcu.read(SPI1 + SPI_SR, Size::Half).unwrap() & SPI_RXNE == 0 {
        assert!(mcu.sim.now() < start + Time::from_us(20), "RXNE");
        assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_ns(125)), Ok(Stop::Deadline));
    }
    assert_eq!(mcu.write(SPI1, Size::Half, cr1), Ok(()));
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(20)), Ok(Stop::Deadline));
    // BSY, bit 7 of SPIx_SR, is clear with the last frame in.
    assert_eq!(mcu.read(SPI1 + SPI_SR, Size::Half).map(|sr| sr & 1 << 7), Ok(0));
}

/// I2C1, RM0316 rev 10 table 3, with its enable in RCC_APB1ENR, section
/// 9.4.8, and the offsets and bits of its registers, section 28.9.
const I2C1: u32 = 0x4000_5400;
const I2C1EN: u32 = 1 << 21;
const I2C_CR2: u32 = 0x04;
const I2C_TIMINGR: u32 = 0x10;
const I2C_TXDR: u32 = 0x28;
const I2C_PE: u32 = 1 << 0;
const I2C_STOPIE: u32 = 1 << 5;
const I2C_ERRIE: u32 = 1 << 7;
const I2C_TXDMAEN: u32 = 1 << 14;
/// I2C_CR2 for a write of one byte to the 7-bit address 0x20, with AUTOEND
/// and START.
const I2C_WRITE_ONE: u32 = 1 << 25 | 1 << 16 | 1 << 13 | 0x20 << 1;
/// Table 149: 10 kHz from an I2CCLK of 8 MHz, with tSCLL 50 µs and tSCLH 49
/// µs.
const I2C_10_KHZ: u32 = 0x1042_C3C7;

/// A PCF8574 at the address 0x20 on PB6 and PB7, pulled up, with its P pins.
/// DocID026415 rev 5 table 14: PB6's AF4 is I2C1_SCL and PB7's I2C1_SDA.
fn expander_on_i2c1(mcu: &mut Standalone) -> [NetId; 8] {
    use microsim_parts::io::pcf8574::{self, Pins, Timing, Variant};
    let (scl, sda) = (mcu.pad("PB6").unwrap(), mcu.pad("PB7").unwrap());
    let rails = mcu.rails;
    let sim = &mut mcu.sim;
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let [a0, a1, a2, int] = ["A0", "A1", "A2", "INT"].map(|name| sim.net_add(name));
    let drives = [(scl, Drive::PullUp), (sda, Drive::PullUp), (int, Drive::PullUp)];
    let low = [a0, a1, a2].map(|net| (net, Drive::Low));
    for (net, drive) in drives.into_iter().chain(low) {
        let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
    }
    let p = std::array::from_fn(|bit| sim.net_add(format!("P{bit}")));
    let u2 = sim.component_add("U2", Some("PCF8574"));
    sim.rails_set(u2, rails);
    let pins = Pins { a0, a1, a2, scl, sda, int, p };
    pcf8574::add(&mut sim.build(u2), Variant::Pcf8574, pins, Timing::MAX);
    p
}

/// Clock GPIOB and I2C1, and put PB6 and PB7 in open-drain mode with AF4.
fn i2c1_on_its_pins(mcu: &mut Standalone, ahbenr: u32) {
    mcu.write(AHBENR, Size::Word, 0x14 | IOPBEN | ahbenr).unwrap();
    mcu.write(APB1ENR, Size::Word, I2C1EN).unwrap();
    alternate(mcu, "PB6", 4);
    alternate(mcu, "PB7", 4);
    mcu.write(0x4800_0404, Size::Word, 0b11 << 6).unwrap();
}

/// I2C1 writes a byte from DMA1's channel 6 to a PCF8574 at 10 kHz, on the
/// HSI's 8 MHz with HCLK at 72 MHz, and its STOPF requests IRQ 31.
///
/// RM0316 rev 10 section 9.4.13: I2C1SW is clear after reset, which takes the
/// HSI as I2CCLK. Table 149: TIMINGR 0x1042_C3C7 makes tSCLL 50 µs and tSCLH
/// 49 µs, and tSCL ~100 µs with SCL's detection. Table 76: I2C1_TX is on
/// DMA1's channel 6, with TXDMAEN (section 28.7.1). Table 82: I2C1_EV is
/// vector 31, which STOPF with STOPIE requests (table 158).
#[test]
fn i2c1_writes_by_dma_on_the_hsi() {
    let mut mcu = sleeping_at_72_mhz();
    let p = expander_on_i2c1(&mut mcu);
    i2c1_on_its_pins(&mut mcu, DMA1EN);
    mcu.write(SOURCE, Size::Word, 0x5A).unwrap();
    dma_start(&mut mcu, DMA1, 6, I2C1 + I2C_TXDR, SOURCE, 1, DIR);
    mcu.write(I2C1 + I2C_TIMINGR, Size::Word, I2C_10_KHZ).unwrap();
    mcu.write(I2C1, Size::Word, I2C_PE | I2C_STOPIE | I2C_TXDMAEN).unwrap();
    let from = mcu.sim.now();
    mcu.write(I2C1 + I2C_CR2, Size::Word, I2C_WRITE_ONE).unwrap();
    assert_eq!(mcu.advance_to(from + Time::from_ms(3)), Ok(Stop::Deadline));
    let port = p.iter().enumerate().fold(0u8, |byte, (bit, &net)| {
        byte | u8::from(mcu.nets().level(net) == Level::High) << bit
    });
    assert_eq!(port, 0x5A);
    let scl = mcu.pad("PB6").unwrap();
    let falls: Vec<Time> = mcu
        .nets()
        .history(scl)
        .iter()
        .filter(|&&(time, level)| time > from && level == Level::Low)
        .map(|&(time, _)| time)
        .collect();
    // The address byte's second and third clocks.
    let period = falls[2] - falls[1];
    assert!(period > Time::from_us(99) && period < Time::from_us(101), "{period:?}");
    assert_eq!(mcu.chip.io.interrupts(mcu.cycles()).low(), 1 << 31);
}

/// An I2C on the HSI needs HCLK to be a multiple of the HSI's 8 MHz, as the
/// model counts I2CCLK's periods in HCLK cycles. With HPRE at 1000, HCLK is
/// SYSCLK / 2 (RM0316 rev 10 section 9.4.2), 4 MHz.
#[test]
fn an_i2c_on_the_hsi_refuses_an_hclk_that_is_not_a_multiple_of_8_mhz() {
    let mut mcu = sleeping();
    mcu.write(CFGR, Size::Word, 0b1000 << 4).unwrap();
    mcu.write(APB1ENR, Size::Word, I2C1EN).unwrap();
    let fault =
        unmodelled("I2C1", "an I2C on the HSI with an HCLK that is not a multiple of its 8 MHz");
    assert_eq!(mcu.write(I2C1, Size::Word, I2C_PE), Err(fault));
}

/// HCLK stays as it is while an I2C counts the HSI's periods in its cycles,
/// from PE until PE is cleared.
#[test]
fn hclk_stays_while_an_i2c_runs_on_the_hsi() {
    let mut mcu = sleeping();
    mcu.write(APB1ENR, Size::Word, I2C1EN).unwrap();
    mcu.write(I2C1, Size::Word, I2C_PE).unwrap();
    let fault = unmodelled(
        "RCC",
        "changing HCLK while a peripheral counts the HSI's periods in HCLK cycles",
    );
    assert_eq!(mcu.write(CFGR, Size::Word, 0b1000 << 4), Err(fault));
    mcu.write(I2C1, Size::Word, 0).unwrap();
    assert_eq!(mcu.write(CFGR, Size::Word, 0b1000 << 4), Ok(()));
}

/// A chip that runs on an HSE crystal of 8 MHz on PF0 and PF1 (DocID026415
/// rev 5 table 13), with SW at 01 (RM0316 rev 10 section 9.4.2).
fn sleeping_on_the_hse() -> Standalone {
    let mut mcu = sleeping();
    crate::testing::crystal_place(&mut mcu, ["PF0", "PF1"], 8_000_000, Time::from_us(100));
    let cr = mcu.read(0x4002_1000, Size::Word).unwrap();
    mcu.write(0x4002_1000, Size::Word, cr | 1 << 16).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(500)), Ok(Stop::Deadline));
    mcu.write(CFGR, Size::Word, 0b01).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(1)), Ok(Stop::Deadline));
    mcu
}

/// RCC keeps the HSI on while it clocks an I2C, and an I2C does not start
/// while the HSI is off: RM0316 rev 10 section 9.4.13 has the HSI as its
/// I2CCLK after reset, and section 9.4.1 HSION stop the HSI.
#[test]
fn an_i2c_on_the_hsi_keeps_it_on() {
    let mut mcu = sleeping_on_the_hse();
    mcu.write(APB1ENR, Size::Word, I2C1EN).unwrap();
    mcu.write(I2C1, Size::Word, I2C_PE).unwrap();
    let cr = mcu.read(0x4002_1000, Size::Word).unwrap();
    let fault = unmodelled("RCC", "clearing HSION while the HSI clocks an I2C with PE set");
    assert_eq!(mcu.write(0x4002_1000, Size::Word, cr & !1), Err(fault));
    mcu.write(I2C1, Size::Word, 0).unwrap();
    assert_eq!(mcu.write(0x4002_1000, Size::Word, cr & !1), Ok(()));
    let fault =
        unmodelled("I2C1", "an I2C enabled (I2C_CR1 PE) while its I2CCLK, the HSI, is not ready");
    assert_eq!(mcu.write(I2C1, Size::Word, I2C_PE), Err(fault));
}

/// A START with ERRIE set is a finding: ES0261 rev 5 section 2.6.6 has BERR
/// rise spuriously in a controller's transfer, which with ERRIE requests
/// I2C_ER, and the model cannot say when.
#[test]
fn a_start_with_errie_set_is_a_finding() {
    let mut mcu = sleeping();
    expander_on_i2c1(&mut mcu);
    i2c1_on_its_pins(&mut mcu, 0);
    mcu.write(I2C1 + I2C_TIMINGR, Size::Word, I2C_10_KHZ).unwrap();
    mcu.write(I2C1, Size::Word, I2C_PE | I2C_ERRIE).unwrap();
    let ran = mcu.write(I2C1 + I2C_CR2, Size::Word, I2C_WRITE_ONE);
    let erratum = |fault: &ComponentFault| {
        matches!(fault, ComponentFault::Finding { kind: FindingKind::Erratum, .. })
    };
    assert!(matches!(&ran, Err(Fault::Component { fault, .. }) if erratum(fault)), "{ran:?}");
}

/// I2C3 writes to an address that nothing answers, on PA8 and PC9 pulled up,
/// and its NACKF requests IRQ 72 with NACKIE: RM0316 rev 10 table 82 and
/// table 158. I2C3EN is bit 30 of RCC_APB1ENR (section 9.4.8). DocID026415
/// rev 5 table 14: PA8's AF3 is I2C3_SCL and PC9's I2C3_SDA.
#[test]
fn i2c3_nackf_requests_irq_72() {
    const I2C3: u32 = 0x4000_7800;
    let mut mcu = sleeping();
    let pins = [mcu.pad("PA8").unwrap(), mcu.pad("PC9").unwrap()];
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    for net in pins {
        let driver = mcu.sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
        mcu.sim.drive(driver, Drive::PullUp);
    }
    mcu.write(AHBENR, Size::Word, 0x14 | IOPAEN | IOPCEN).unwrap();
    mcu.write(APB1ENR, Size::Word, 1 << 30).unwrap();
    alternate(&mut mcu, "PA8", 3);
    alternate(&mut mcu, "PC9", 3);
    mcu.write(0x4800_0004, Size::Word, 1 << 8).unwrap();
    mcu.write(0x4800_0804, Size::Word, 1 << 9).unwrap();
    mcu.write(I2C3 + I2C_TIMINGR, Size::Word, I2C_10_KHZ).unwrap();
    mcu.write(I2C3, Size::Word, I2C_PE | crate::i2c::NACKIE).unwrap();
    mcu.write(I2C3 + I2C_CR2, Size::Word, I2C_WRITE_ONE).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_ms(2)), Ok(Stop::Deadline));
    assert_eq!(*mcu.chip.io.interrupts(mcu.cycles()), Lines::line(72));
}

/// RCC refuses to stop the clock of a busy I2C whose I2CCLK, the HSI, is slower
/// than HCLK, as the I2C need not go on at an edge of HCLK when its clock is
/// back.
#[test]
fn the_clock_of_a_busy_i2c_on_the_hsi_stays_on() {
    let mut mcu = sleeping_at_72_mhz();
    expander_on_i2c1(&mut mcu);
    i2c1_on_its_pins(&mut mcu, 0);
    mcu.write(I2C1 + I2C_TIMINGR, Size::Word, I2C_10_KHZ).unwrap();
    mcu.write(I2C1, Size::Word, I2C_PE).unwrap();
    mcu.write(I2C1 + I2C_CR2, Size::Word, I2C_WRITE_ONE).unwrap();
    assert_eq!(mcu.advance_to(mcu.sim.now() + Time::from_us(50)), Ok(Stop::Deadline));
    let fault = unmodelled(
        "RCC",
        "stopping the clock of a busy I2C whose I2CCLK, the HSI, is slower than HCLK",
    );
    assert_eq!(mcu.write(APB1ENR, Size::Word, 0), Err(fault));
}

/// Enables SYSCFG's clock, writes r4 to SYSCFG_CFGR1, enables the FPU and
/// IRQ 81, the FPU's, and divides by zero. The handler counts its entries in
/// r5, and at the third clears the flags in the FPSCR it stacked, as PM0214
/// rev 10 section 4.6.7 has it with lazy stacking: a read of FPSCR, into r6,
/// saves the floating-point state, and FPSCR is at FPCAR + 0x40.
fn dividing_by_zero(cfgr1: u32) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            .word 0x20001000, main
            .org 4 * 97
            .word fpu
            .org 4 * 101
            .thumb_func
        main:
            ldr r0, =0x40021018
            movs r1, #1
            str r1, [r0]
            ldr r0, =0x40010000
            str r4, [r0]
            ldr r0, =0xE000ED88
            mov r1, #0xF00000
            str r1, [r0]
            ldr r0, =0xE000E108
            mov r1, #1 << 17
            str r1, [r0]
            dsb
            isb
            vmov.f32 s0, #1.0
            vdiv.f32 s2, s0, s1
            b .
            .thumb_func
        fpu:
            adds r5, #1
            cmp r5, #3
            bne 1f
            vmrs r6, fpscr
            ldr r1, =0xE000EF38
            ldr r1, [r1]
            ldr r0, [r1, #0x40]
            bic r0, r0, #0x8F
            str r0, [r1, #0x40]
            dmb
        1:
            bx lr
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[4] = cfgr1;
    assert_eq!(mcu.run_until(Time::from_us(100)), Ok(Stop::Halted));
    mcu
}

/// RM0316 rev 10 section 12.1.1 and table 82: with its bit of FPU_IE, an
/// FPSCR flag requests IRQ 81. A revision Y STM32F303RET6 requests it as a
/// level, and so takes it again after the handler returns, until the
/// handler clears the flag in the stacked FPSCR. Its own floating-point
/// context starts with FPSCR clear.
#[test]
fn a_division_by_zero_requests_the_fpu_interrupt_until_its_flag_is_cleared() {
    let mcu = dividing_by_zero(0x7C00_0000);
    assert_eq!(mcu.cpu.r[5], 3);
    assert_eq!(mcu.cpu.r[6], 0, "the handler's FPSCR");
    assert_eq!(mcu.cpu.fpscr & 0x8F, 0, "FPSCR, as unstacked");
    assert_eq!(*mcu.chip.io.interrupts(mcu.cycles()), Lines::default());
}

/// RM0316 rev 10 section 12.1.1: FPU_IE[1] enables the divide-by-zero
/// interrupt, so without it the division requests nothing.
#[test]
fn a_division_by_zero_requests_nothing_without_its_bit_of_fpu_ie() {
    let mcu = dividing_by_zero(0x7400_0000);
    assert_eq!(mcu.cpu.r[5], 0);
    assert_eq!(mcu.cpu.fpscr & 0x8F, 0x02, "DZC");
}
