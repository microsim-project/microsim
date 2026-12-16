//! The chip through its bus: its memories, the peripherals that have models
//! and those that do not, its clock and its power-on reset.
//!
//! Programs start at 0x8000, where reset goes, without a vector table.

use microsim_asm::stm8_asm;
use microsim_core::chip::{Core, StartUp};
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, FindingKind};
use microsim_loader::{Segment, parse_ihex};

use super::{Config, RESET_HZ, Standalone};
use crate::description::Description;
use crate::flag::I0;
use crate::{Error, Sleep, stm8s, stm8s003, stm8s103};

/// The most cycles a test program runs.
const MAX_CYCLES: u64 = 10_000;

/// `device` with `hex` loaded, running its first instruction at power-on.
fn chip_of(device: &'static Description, hex: &str) -> Standalone {
    let config = Config::new(device).start_up(StartUp::Skip);
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_ihex(hex).unwrap()).unwrap();
    mcu
}

/// An STM8S103F3 with `hex` loaded, running its first instruction at
/// power-on.
fn chip(hex: &str) -> Standalone {
    chip_of(stm8s103::device(), hex)
}

/// The fault that the program `hex` stops with.
fn fault(hex: &str) -> Fault {
    chip(hex).run(MAX_CYCLES).unwrap_err()
}

// ---- memories ----

/// DS6120 rev 15 section 6.1: 1 Kbyte of RAM from 0x0000, flash from 0x8000.
#[test]
fn firmware_runs_from_flash_and_keeps_its_data_in_ram() {
    let mut mcu = chip(stm8_asm!("ld a, #0x42\n ld 0x0000, a\n ld 0x03FF, a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x0000), mcu.mem.peek(0x03FF)), (Some(0x42), Some(0x42)));
    assert_eq!(mcu.mem.peek(0x0400), None);
}

/// DS6120 rev 15 table 9: SP is 0x03FF after reset, the top of RAM.
#[test]
fn the_stack_starts_at_the_top_of_ram() {
    let mut mcu = chip(stm8_asm!("ld a, #0x42\n push a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x03FF), Some(0x42));
    assert_eq!(mcu.cpu.cpu.registers().sp, 0x03FE);
}

#[test]
fn an_address_that_nothing_has_faults() {
    assert_eq!(fault(stm8_asm!("ld a, 0x0400\n jra .")), Fault::BadDataAddress { addr: 0x0400 });
    assert_eq!(fault(stm8_asm!("jpf 0x00A000")), Fault::BadProgramAddress { word_addr: 0xA000 });
}

/// SRAM powers up holding no known value.
#[test]
fn a_read_of_ram_that_nothing_has_written_is_a_finding() {
    let hex = stm8_asm!("ld a, 0x0100\n ld 0x0000, a\n jra .");
    let Fault::Finding { kind, by, .. } = fault(hex) else { panic!("not a finding") };
    assert_eq!((kind, by), (FindingKind::UnwrittenMemory, "the STM8 core"));
    let mut mcu = chip(hex);
    mcu.sim.allow(FindingKind::UnwrittenMemory);
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
}

#[test]
fn running_code_from_ram_that_nothing_has_written_faults() {
    assert_eq!(
        fault(stm8_asm!("jp 0x0100")),
        Fault::Undefined { what: "an instruction fetched from RAM nothing has written" }
    );
}

/// RM0016 rev 14 section 4: writing flash and the data EEPROM takes the
/// flash interface, which is not modelled.
#[test]
fn a_write_to_flash_or_the_eeprom_faults() {
    assert_eq!(
        fault(stm8_asm!("ld a, #1\n ld 0x9000, a\n jra .")),
        Fault::Unmodelled { what: "programming the flash memory" }
    );
    assert_eq!(
        fault(stm8_asm!("ld a, #1\n ld 0x4000, a\n jra .")),
        Fault::Unmodelled { what: "programming the data EEPROM" }
    );
}

/// DS6120 rev 15 section 6.1: 640 bytes of data EEPROM from 0x4000. An
/// image puts data there, as a programmer does.
#[test]
fn the_eeprom_holds_what_the_image_puts_there() {
    let mut mcu = chip(stm8_asm!("ld a, 0x427F\n ld 0x0000, a\n jra ."));
    mcu.load(&[Segment { addr: 0x427F, data: vec![0x5A] }]).unwrap();
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x5A));
    let out = mcu.load(&[Segment { addr: 0x427F, data: vec![0, 0] }]);
    assert!(out.is_err(), "a segment past the EEPROM's end");
}

/// RM0016 rev 14 sections 4.6.2 and 4.6.4: erasing writes 0x00.
#[test]
fn erased_flash_reads_as_0x00() {
    let mut mcu = chip(stm8_asm!("ld a, 0x9FFF\n ld 0x0000, a\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x00));
}

/// DS6120 rev 15 section 6.1: the option bytes at 0x4800 and the unique ID
/// at 0x4865. DS7147 rev 10 figure 6 gives the STM8S003 no unique ID.
#[test]
fn the_option_bytes_and_the_unique_id_fault_when_touched() {
    assert_eq!(
        fault(stm8_asm!("ld a, 0x4800\n jra .")),
        Fault::Unmodelled { what: "access to the option bytes" }
    );
    assert_eq!(
        fault(stm8_asm!("ld a, 0x4865\n jra .")),
        Fault::Unmodelled { what: "access to the unique ID" }
    );
    let mut s003 = chip_of(stm8s003::device(), stm8_asm!("ld a, 0x4865\n jra ."));
    assert_eq!(s003.run(MAX_CYCLES), Err(Fault::BadDataAddress { addr: 0x4865 }));
}

/// PM0044 rev 3 section 4.2: the most significant byte of a word is at the
/// lower address.
#[test]
fn a_debugger_reads_words_most_significant_byte_first() {
    let mut mcu = chip(stm8_asm!("ld a, #0x12\n jra ."));
    assert_eq!(mcu.read(0x8000, Size::Half), Ok(0xA612));
    mcu.write(0x0010, Size::Half, 0x3456).unwrap();
    assert_eq!((mcu.mem.peek(0x0010), mcu.mem.peek(0x0011)), (Some(0x34), Some(0x56)));
}

// ---- peripherals ----

/// DS6120 rev 15 table 8: UART1_SR at 0x5230.
#[test]
fn a_peripheral_without_a_model_faults_naming_its_register() {
    assert_eq!(
        fault(stm8_asm!("ld a, 0x5230\n jra .")),
        Fault::NoModel { peripheral: "UART1".into(), register: Some("SR".into()), offset: 0 }
    );
    // DS6120 rev 15 table 8: I2C has no register at 0x5215.
    assert_eq!(
        fault(stm8_asm!("ld a, #1\n ld 0x5215, a\n jra .")),
        Fault::NoModel { peripheral: "I2C".into(), register: None, offset: 5 }
    );
}

/// RM0016 rev 14 section 1.2.2: the CPU registers "can only be accessed by
/// the debug module but not by memory access instructions".
#[test]
fn the_core_cannot_reach_its_own_registers_on_the_bus() {
    assert_eq!(
        fault(stm8_asm!("ld a, 0x7F0A\n jra .")),
        Fault::NoModel { peripheral: "CPU".into(), register: Some("CCR".into()), offset: 0x0A }
    );
}

/// RM0016 rev 14 sections 6.5.2 and 6.9.2: level 0, 10, cannot be written,
/// and keeps the priority that was there. Its example: 0xCF, then 0x64
/// written, gives 0x44.
#[test]
fn a_priority_of_level_0_is_not_written() {
    let mut mcu = chip(stm8_asm!(
        "mov 0x7F71, #0xCF\n mov 0x7F71, #0x64\n ld a, 0x7F71\n ld 0x0000, a\n jra ."
    ));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x44));
}

/// RM0016 rev 14 section 6.9.2: "ITC_SPR1 bits 1:0 are forced to 1 by
/// hardware (TLI)" and "ITC_SPR8 bits 7:4 are forced to 1 by hardware".
///
/// Not settled: table 10 note 1 says TLI's bits "can be read and written",
/// and table 12 gives ITC_SPR8 no VECT29 in bits 3:2. The model follows
/// section 6.9.2.
#[test]
fn the_bits_of_tli_and_the_top_of_itc_spr8_are_forced_to_1() {
    let mut mcu = chip(stm8_asm!(
        "clr 0x7F70\n clr 0x7F77\n ld a, 0x7F70\n ld 0x0000, a\n ld a, 0x7F77\n ld 0x0001, a\n\
         jra ."
    ));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!((mcu.mem.peek(0x0000), mcu.mem.peek(0x0001)), (Some(0x03), Some(0xF0)));
}

/// RM0016 rev 14 section 6.9.2: IRQ 3's priority is in ITC_SPR1 bits 7:6.
/// At level 1 in CC, a request of IRQ 3 at level 2, 00, is taken, and one
/// at level 1, 01, is not.
#[test]
fn the_core_takes_the_priorities_from_itc_spr() {
    for (spr1, taken) in [(0x3F, true), (0x7F, false)] {
        let hex = stm8_asm!("ld a, 0x0000\n ld 0x7F70, a\n jra .");
        let mut mcu = chip(hex);
        mcu.write(0x0000, Size::Byte, spr1).unwrap();
        assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
        let mut registers = mcu.cpu.cpu.registers();
        registers.cc = I0;
        mcu.cpu.cpu.set_registers(registers);
        assert_eq!(mcu.cpu.has_work(1 << 3), taken, "ITC_SPR1 {spr1:#04x}");
    }
}

/// RM0016 rev 14 section 1.3.3: AL is bit 1 of CFG_GCR.
#[test]
fn the_core_takes_the_activation_level_from_cfg_gcr() {
    let mut mcu = chip(stm8_asm!("mov 0x7F60, #0x02\n nop\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert!(mcu.cpu.cpu.al());
    assert_eq!(mcu.read(0x7F60, Size::Byte), Ok(0x02));
}

/// RM0016 rev 14 section 1.3.3: bits 7:2 of CFG_GCR are reserved.
#[test]
fn setting_a_reserved_bit_of_cfg_gcr_faults() {
    assert_eq!(
        fault(stm8_asm!("mov 0x7F60, #0x04\n jra .")),
        Fault::Unmodelled { what: "setting a reserved bit of CFG_GCR" }
    );
}

/// RM0016 rev 14 sections 1.3.3 and 6.9.2: CFG_GCR resets to 0x00 and
/// ITC_SPRx to 0xFF. Memory keeps what it holds.
#[test]
fn a_reset_resets_the_registers_and_keeps_ram() {
    let mut mcu =
        chip(stm8_asm!("mov 0x0000, #0x42\n mov 0x7F60, #0x02\n mov 0x7F70, #0x00\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(0x7F60, Size::Byte), Ok(0x00));
    assert_eq!(mcu.read(0x7F70, Size::Byte), Ok(0xFF));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x42));
    assert_eq!(mcu.cpu.cpu.registers().pc, 0x8000);
}

// ---- the core ----

/// PM0044 rev 3 section 7.4: WFI waits for an interrupt, which nothing
/// raises here.
#[test]
fn wfi_sleeps_until_an_interrupt() {
    let mut mcu = chip(stm8_asm!("wfi\n jra ."));
    assert_eq!(mcu.run(MAX_CYCLES), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.cpu.sleeping(), Some(Sleep::Wait));
    assert!(mcu.cpu.has_work(1 << 3), "WFI sets level 0");
}

/// RM0016 rev 14 section 10.2.2: Halt mode stops the clocks, which is not
/// modelled.
#[test]
fn halt_faults() {
    assert_eq!(fault(stm8_asm!("halt")), Fault::Unsupported { pc: 0x8000, what: "HALT" });
}

/// RM0016 rev 14 section 8.3.5: an illegal opcode resets the chip, which
/// is not modelled. 0x75 is no opcode of PM0044 rev 3.
#[test]
fn an_illegal_opcode_faults() {
    assert_eq!(fault(stm8_asm!(".db 0x75")), Fault::InvalidOpcode { pc: 0x8000, opcode: 0x75 });
}

// ---- clock and power-on ----

/// RM0016 rev 14 section 9.1.2: "At startup the master clock source is
/// automatically selected as HSI RC clock output divided by 8", and DS6120
/// rev 15 table 34 gives the HSI 16 MHz.
#[test]
fn the_chip_runs_at_2_mhz_after_reset() {
    let mcu = chip(stm8_asm!("jra ."));
    assert_eq!(RESET_HZ, 2_000_000);
    assert_eq!(mcu.time_of_cycle(2), Time::from_us(1));
}

/// DS6120 rev 15 table 20: "Reset is always generated after a tTEMP
/// delay", of 1.7 ms at most.
#[test]
fn the_first_instruction_runs_after_t_temp() {
    let mut mcu = Standalone::new(stm8s103::device()).unwrap();
    mcu.load(&parse_ihex(stm8_asm!("mov 0x0000, #0x42\n jra .")).unwrap()).unwrap();
    assert_eq!(mcu.run_to(Time::from_us(1699)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.cpu.registers().pc, 0x8000);
    assert_eq!(mcu.run_to(Time::from_us(1710)), Ok(Stop::Deadline));
    assert_eq!(mcu.mem.peek(0x0000), Some(0x42));
}

/// DS6120 rev 15 table 20 gives tTEMP no typical value.
#[test]
fn a_chip_is_not_built_with_a_typical_t_temp() {
    let config = Config::new(stm8s103::device()).start_up(StartUp::Typical);
    let error = Standalone::new(config).err().unwrap();
    assert!(error.to_string().contains("no typical value"), "{error}");
}

// ---- descriptions ----

#[test]
fn a_part_the_chip_does_not_have_is_refused() {
    let error = stm8s103::part("STM8S103K3T").unwrap_err();
    assert_eq!(error.message, "STM8S103 has no part STM8S103K3T");
}

/// DS6120 rev 15 figure 62: F2 parts have 4 Kbytes of flash.
#[test]
fn a_part_has_the_flash_of_its_size() {
    let part = stm8s103::part("STM8S103F2U").unwrap();
    let flash = part.memory(crate::description::MemoryKind::Flash).unwrap();
    assert_eq!((flash.start, flash.size), (0x8000, 0x1000));
}

/// The STM8S103 with `edit` made to its description.
fn edited(edit: impl FnOnce(&mut microsim_chipdesc::Chip)) -> Result<Description, Error> {
    let mut chip = stm8s::stm8s103().unwrap();
    edit(&mut chip);
    Description::new(&chip, stm8s103::PART)
}

#[test]
fn a_peripheral_with_a_model_has_to_be_checked() {
    let error = edited(|chip| {
        chip.peripherals.iter_mut().find(|p| p.name == "ITC").unwrap().checked = false;
    });
    assert_eq!(error.unwrap_err().message, "ITC, which has a model, is not checked");
}

#[test]
fn a_model_and_its_description_have_to_agree() {
    let error = edited(|chip| {
        let itc = chip.peripherals.iter_mut().find(|p| p.name == "ITC").unwrap();
        itc.registers[2].reset.value = 0x00;
    });
    assert_eq!(error.unwrap_err().message, "ITC.SPR3 resets to 0x00, but its model to 0xff");
}

#[test]
fn memories_and_peripherals_may_not_overlap() {
    let error = edited(|chip| {
        let uart = chip.peripherals.iter_mut().find(|p| p.name == "UART1").unwrap();
        for register in &mut uart.registers {
            register.address -= 0x5230 - 0x03F0;
        }
        uart.base = Some(0x03F0);
    });
    assert_eq!(error.unwrap_err().message, "ram and UART1 overlap");
}
