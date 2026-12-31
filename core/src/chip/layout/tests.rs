//! Tests of the memories, without a core. Those with one are in the crates of
//! the cores.

use super::*;
use crate::chip::Memory as _;

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;

/// A chip with 16 bytes of flash, which address 0 shows too, and 16 of RAM.
fn builder() -> Builder<()> {
    let mut builder = Builder::new("chip", (), 1_000_000);
    builder.memory("flash", FLASH, 16, false, 0xFF).memory("ram", RAM, 16, true, 0xAA);
    builder.alias(0, "flash");
    builder
}

fn memory(builder: Builder<()>) -> Memory {
    builder.into_parts().1.mem
}

#[test]
fn an_alias_shows_the_region_it_names() {
    let mut mem = memory(builder());
    mem.load(&[Segment { addr: FLASH + 4, data: vec![1, 2, 3, 4] }]).unwrap();
    assert_eq!(mem.fetch(4, Size::Word), Some(0x0403_0201));
}

#[test]
fn firmware_is_loaded_at_the_addresses_of_an_alias_too() {
    let mut mem = memory(builder());
    mem.load(&[Segment { addr: 4, data: vec![1, 2, 3, 4] }]).unwrap();
    assert_eq!(mem.fetch(FLASH + 4, Size::Word), Some(0x0403_0201));
    // It does not go on past the end of the region.
    let error = mem.load(&[Segment { addr: 14, data: vec![1, 2, 3] }]).unwrap_err();
    assert_eq!(error, LoadError::OutOfRange { addr: 14, len: 3 });
}

#[test]
fn an_access_past_the_end_of_a_region_finds_no_memory() {
    let mut mem = memory(builder());
    assert_eq!(mem.fetch(RAM + 14, Size::Half), Some(0xAAAA));
    assert_eq!(mem.fetch(RAM + 14, Size::Word), None);
    assert_eq!(mem.store(RAM + 14, Size::Word, 0), None);
}

#[test]
fn a_store_to_flash_that_nothing_programs_faults() {
    let mut mem = memory(builder());
    let fault = ComponentFault::Unmodelled { what: "writing to flash" };
    assert_eq!(mem.store(FLASH, Size::Byte, 0), Some(Err(fault)));
}

#[test]
fn a_bus_master_finds_nothing_in_the_ram_of_the_core() {
    let mut builder = builder();
    builder.core_ram("ccm", 0x1000_0000, 16, 0);
    let mut mem = memory(builder);
    assert_eq!(mem.fetch(0x1000_0000, Size::Word), Some(0));
    assert_eq!(mem.master_read(0x1000_0000, Size::Word), None);
}

#[test]
fn only_code_in_a_private_area_reads_it() {
    let mut mem = memory(builder());
    let guard = Guard {
        private: Some((FLASH, FLASH + 7)),
        own_code: false,
        read_only: Vec::new(),
        what: "a read of protected flash",
    };
    mem.request(MemoryRequest::Guard { addr: FLASH, guard: Some(guard) }).unwrap();
    mem.code_enter(FLASH + 2).unwrap();
    assert_eq!(mem.access_check(FLASH, Size::Word, false), Ok(()));
    mem.code_enter(FLASH + 8).unwrap();
    let fault = ComponentFault::Unmodelled { what: "a read of protected flash" };
    assert_eq!(mem.access_check(FLASH, Size::Word, false), Err(fault));
}
