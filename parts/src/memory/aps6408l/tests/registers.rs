//! The mode registers.

use super::*;

impl Rig {
    /// Read the register at `address` and what comes after it.
    fn registers(&mut self, address: u32, count: usize) -> Vec<Option<u8>> {
        self.read(REGISTER_READ, address, count)
    }
}

/// Tables 3 to 19: a latency code of 5, a drive of 100 Ω, the vendor "APM", a
/// good die of generation 3 with 64 Mbit, RBX on 3 V, the fast refresh and a
/// hybrid wrap of 32 bytes. Figure 12: the register at the address comes first,
/// then the next of the table, in turns.
#[test]
fn the_registers_have_the_defaults_of_the_tables() {
    let mut rig = Rig::new();
    let registers =
        [(0, 0b1001), (1, 0b01101), (2, 0b1001_0011), (3, 0b1110_0000), (4, 0x40), (8, 5)];
    for (n, &(address, value)) in registers.iter().enumerate() {
        let (_, next) = registers[(n + 1) % registers.len()];
        assert_eq!(rig.registers(address, 4), known(&[value, next, value, next]), "MR{address}");
    }
    assert_eq!(rig.findings(), []);
}

/// Table 6: a register read has the latency code of MR0, "LC" for both latency
/// types, and no refresh puts it off.
#[test]
fn a_register_read_has_the_plain_latency() {
    let mut rig = Rig::with(Timing { refresh: Refresh::Most, ..Timing::STANDARD });
    for (mr0, latency) in [(0b1001, 5), (0b0010_1001, 5), (0b0101, 4)] {
        rig.register_write(0, mr0);
        assert_eq!(rig.read_after(latency, REGISTER_READ, 0, 1), [Some(mr0)]);
        let (at, _) = rig.strobed()[0];
        assert_eq!(at, rig.rises[2 + latency] + Time::from_ps(5_500));
    }
}

/// Table 3: MR0, MR4 and MR8 are "R/W". Figure 13: "Register Writes are Latency
/// 1", so the byte comes at the fourth rising edge.
#[test]
fn a_register_reads_as_it_is_written() {
    let mut rig = Rig::new();
    for (address, value) in [(0, 0b0010_0111), (4, 0b1000_0000), (8, 0b1010)] {
        rig.register_write(address, value);
        rig.half = ns(8);
        let latency = if address == 0 { 4 } else { 5 };
        assert_eq!(rig.read_after(latency, REGISTER_READ, address, 1), [Some(value)]);
        rig.register_write(0, 0b1001);
    }
}

/// Table 14: the flag is 1 for the fast refresh, and 0 once MR4\[3\] allows the
/// slow one, here at a temperature that is low enough.
#[test]
fn the_self_refresh_flag_follows_what_mr4_allows() {
    let mut rig = Rig::new();
    rig.register_write(4, 0x40 | 1 << 3);
    assert_eq!(rig.registers(3, 2), known(&[0b1100_0000, 0x48]));
}

/// The address's other bytes are "×" in section 8.4, don't care.
#[test]
fn a_register_command_ignores_the_rest_of_the_address() {
    let mut rig = Rig::new();
    assert_eq!(rig.registers(0xFFFF_FF01, 1), [Some(0b01101)]);
}

/// Section 8.7: "Registers 1, 2 and 3 are read-only", and "MR0\[6\], MR0\[7\],
/// MR4\[4\] and MR8\[7\] must be written to b'0". Tables 5 and 15 have
/// reserved latency codes.
#[test]
fn a_register_access_that_is_not_allowed_stops_the_run() {
    let reserved = "a reserved value of a mode register of an APS6408L";
    let missing = "a mode register that an APS6408L does not have";
    let read_only = "a write to a read-only mode register of an APS6408L";
    let mut read = command(REGISTER_READ, 5);
    read.resize(20, Driven::default());
    let short = command(REGISTER_WRITE, 0);
    for (edges, what) in [
        (register_write_edges(0, 1 << 6), reserved),
        (register_write_edges(0, 1 << 7), reserved),
        (register_write_edges(0, 0b011 << 2), reserved),
        (register_write_edges(0, 0b100 << 2), reserved),
        (register_write_edges(4, 1 << 4), reserved),
        (register_write_edges(4, 0b001 << 5), reserved),
        (register_write_edges(4, 0b110 << 5), reserved),
        (register_write_edges(8, 1 << 7), reserved),
        (register_write_edges(8, 1 << 4), reserved),
        (register_write_edges(1, 0), read_only),
        (register_write_edges(3, 0), read_only),
        (register_write_edges(5, 0), missing),
        (register_write_edges(9, 0), missing),
        (read, missing),
        (short, "a mode register write of an APS6408L without its byte"),
    ] {
        let fault = Rig::new().try_transfer(&edges);
        assert_eq!(fault, Err(ComponentFault::Undefined { what }));
    }
}

/// Table 17's partial refresh would lose a part of the memory.
#[test]
fn a_partial_refresh_has_no_model() {
    let fault = Rig::new().try_transfer(&register_write_edges(4, 0x41));
    let what = "the partial array self refresh of an APS6408L (MR4 PASR)";
    assert_eq!(fault, Err(ComponentFault::Unmodelled { what }));
}
