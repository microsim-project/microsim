//! Reads and writes of the memory.

use super::*;

/// Section 8.4: 80h writes and 00h reads. Section 8.3: the instruction is
/// "latched on 1st CLK rising edge" and the address on the four edges from the
/// second rising one on, A3 first.
#[test]
fn a_read_returns_what_a_write_left() {
    let mut rig = Rig::new();
    rig.write(WRITE, 0x7A_5C32, &[0x12, 0x34, 0x56, 0x78]);
    assert_eq!(
        rig.memory(0x7A_5C30, 8),
        [None, None, Some(0x12), Some(0x34), Some(0x56), Some(0x78), None, None]
    );
    assert_eq!(rig.read(READ, 0x7A_5C32, 4), known(&[0x12, 0x34, 0x56, 0x78]));
    assert_eq!(rig.findings(), []);
}

/// Figure 8 and table 5: the first data come with the latency code after the
/// third rising edge, 5 by default, and "MR0\[5\]=1" doubles it.
#[test]
fn the_first_data_come_at_the_latency_after_the_third_clock() {
    for (mr0, latency, half) in [
        (0b0000, 3, 8),
        (0b0100, 4, 5),
        (0b1000, 5, 5),
        (0b0010_0000, 6, 8),
        (0b0010_0100, 8, 5),
        (0b0010_1000, 10, 5),
    ] {
        let mut rig = Rig::new();
        rig.half = ns(half);
        rig.write(WRITE, 0, &[0xA5, 0x5A]);
        rig.register_write(0, mr0);
        assert_eq!(rig.read_after(latency, READ, 0, 2), known(&[0xA5, 0x5A]));
        let (first, _) = rig.strobed()[0];
        // tDQSCK, table 29.
        assert_eq!(first, rig.rises[2 + latency] + Time::from_ps(5_500), "{mr0:#b}");
        assert_eq!(rig.findings(), []);
    }
}

/// Table 15: the first data of a write come with the write latency code after
/// the third rising edge.
#[test]
fn a_write_takes_its_data_after_the_write_latency() {
    for (mr4, latency, half) in [(0b000 << 5, 3, 8), (0b100 << 5, 4, 5), (0b010 << 5, 5, 5)] {
        let mut rig = Rig::new();
        rig.register_write(4, mr4);
        rig.half = ns(half);
        rig.transfer(&write_edges(latency, WRITE, 0x100, &[(1, false), (2, false)]));
        assert_eq!(rig.memory(0x100, 2), known(&[1, 2]), "{mr4:#b}");
        assert_eq!(rig.findings(), []);
    }
}

/// Table 2: "DM=1 means “do not write”". Section 8.6: a single byte is written
/// "by masking the un-written byte with DQS/DM".
#[test]
fn a_masked_byte_stays_as_it_was() {
    let mut rig = Rig::new();
    rig.write(WRITE, 0x40, &[1, 2, 3, 4]);
    rig.transfer(&write_edges(
        5,
        WRITE,
        0x40,
        &[(0x11, true), (0x22, false), (0x33, false), (0x44, true)],
    ));
    assert_eq!(rig.memory(0x40, 4), known(&[1, 0x22, 0x33, 4]));
}

/// Nobody knows whether a byte is written while DQS/DM floats.
#[test]
fn a_byte_whose_mask_is_not_clear_is_not_known() {
    let mut rig = Rig::new();
    rig.sim.allow(FindingKind::FloatingInput);
    rig.write(WRITE, 0, &[1, 2, 3, 4]);
    let mut edges = write_edges(5, WRITE, 0, &[(5, false), (6, false)]);
    edges.last_mut().unwrap().mask = None;
    rig.transfer(&edges);
    assert_eq!(rig.memory(0, 4), [Some(5), None, Some(3), Some(4)]);
}

/// The bytes of 1 KB count up in pages of 256, with the page added.
fn row_byte(address: usize) -> u8 {
    (address + address / 256) as u8
}

/// Fill the row at `base` with [`row_byte`].
fn row_fill(rig: &mut Rig, base: u32) {
    for block in 0..4 {
        let start = 256 * block;
        let bytes: Vec<u8> = (start..start + 256).map(row_byte).collect();
        rig.write(WRITE_LINEAR, base + start as u32, &bytes);
    }
}

/// Table 18: the bytes that follow the starting address by MR8. The default is
/// "32 Byte Hybrid Wrap".
#[test]
fn a_read_wraps_as_mr8_says() {
    let mut rig = Rig::new();
    row_fill(&mut rig, 0x400);
    // The registers' reset value comes first.
    let check = |rig: &mut Rig, block: usize, is_hybrid: bool| {
        let start = 128 + 4;
        let count = 2 * block + 6;
        let expected: Vec<_> = (0..count)
            .map(|n| match n {
                _ if n < block || !is_hybrid => 128 + (4 + n) % block,
                _ => 128 + n,
            })
            .map(|address| Some(row_byte(address)))
            .collect();
        assert_eq!(rig.read(READ, 0x400 + start, count), expected, "{block} {is_hybrid}");
    };
    check(&mut rig, 32, true);
    for (code, block) in [(0b00, 16), (0b01, 32), (0b10, 64)] {
        for is_hybrid in [false, true] {
            rig.register_write(8, u8::from(is_hybrid) << 2 | code);
            check(&mut rig, block, is_hybrid);
        }
    }
    assert_eq!(rig.findings(), []);
}

/// Table 18: a hybrid burst goes on "up to maximum column address (1K) before
/// wrapping around", and with a length of 1K there is only that wrap.
#[test]
fn a_burst_wraps_at_the_end_of_the_row() {
    let mut rig = Rig::new();
    row_fill(&mut rig, 0);
    let after = |first: usize, count: usize| -> Vec<_> {
        (first..first + count).map(|address| Some(row_byte(address % 1024))).collect()
    };
    let mut expected = after(1022, 2);
    expected.extend((992..1022).map(|address| Some(row_byte(address))));
    expected.extend(after(0, 4));
    assert_eq!(rig.read(READ, 1022, 36), expected);
    for mr8 in [0b011, 0b111] {
        rig.register_write(8, mr8);
        assert_eq!(rig.read(READ, 1020, 8), after(1020, 8), "{mr8:#b}");
    }
}

/// Section 8.7: a linear burst overrides MR8\[2:0\], and "at the end of the
/// page, then wraps back to the beginning of the page", in reads and writes.
#[test]
fn a_linear_burst_wraps_at_the_end_of_the_row() {
    let mut rig = Rig::new();
    let bytes = counted(1, 40);
    rig.write(WRITE_LINEAR, 0x7F0, &bytes);
    assert_eq!(rig.memory(0x7F0, 16), known(&bytes[..16]));
    assert_eq!(rig.memory(0x400, 24), known(&bytes[16..]));
    assert_eq!(rig.memory(0x800, 1), [None]);
    assert_eq!(rig.read(READ_LINEAR, 0x7F0, 40), known(&bytes));
}

/// Table 18 holds for writes too: section 8.2, "Read and write operations are
/// default Hybrid Wrap 32 mode".
#[test]
fn a_write_wraps_as_mr8_says() {
    let mut rig = Rig::new();
    rig.write(WRITE, 28, &counted(1, 36));
    assert_eq!(rig.memory(28, 4), known(&counted(1, 4)));
    assert_eq!(rig.memory(0, 28), known(&counted(5, 28)));
    assert_eq!(rig.memory(32, 5), [Some(33), Some(34), Some(35), Some(36), None]);
}

/// Table 19 and figure 6: with MR8\[3\] a linear read goes on in the next row.
/// It waits tRBXwait between them, 65 ns at most (table 28). A write stays in
/// the row, as does a read that is not linear.
#[test]
fn a_linear_read_crosses_rows_once_mr8_allows_it() {
    let mut rig = Rig::new();
    rig.write(WRITE_LINEAR, 0x3FC, &[1, 2, 3, 4]);
    rig.write(WRITE_LINEAR, 0x000, &[5, 6]);
    rig.register_write(8, 0b1111);
    rig.write(WRITE_LINEAR, 0x7FE, &[7, 8, 9, 10]);
    assert_eq!(rig.memory(0x400, 2), known(&[9, 10]));
    let mut edges = command(READ_LINEAR, 0x3FC);
    edges.resize(2 * 25, Driven::default());
    rig.transfer(&edges);
    let strobed = rig.strobed();
    let bytes: Vec<_> = strobed.iter().map(|&(_, byte)| byte).take(6).collect();
    assert_eq!(bytes, known(&[1, 2, 3, 4, 9, 10]));
    // A clock of 10 ns: the first one after 65 ns.
    assert_eq!(strobed[4].0 - strobed[2].0, ns(70));
    assert_eq!(rig.read(READ, 0x3FC, 6), known(&[1, 2, 3, 4, 5, 6]));
    // A read that begins with a row has nothing to wait for.
    assert_eq!(rig.read(READ_LINEAR, 0x400, 2), known(&[9, 10]));
    assert_eq!(rig.strobed()[0].0, rig.rises[7] + Time::from_ps(5_500));
}

/// Table 28: tRBXwait is 65 ns at most, which is five clocks of 13 ns.
#[test]
fn a_read_waits_between_rows_for_no_clock_more_than_it_needs() {
    let mut rig = Rig::new();
    rig.write(WRITE_LINEAR, 0x3FE, &[1, 2]);
    rig.register_write(8, 0b1111);
    rig.half = Time::from_ps(6_500);
    let mut edges = command(READ_LINEAR, 0x3FE);
    edges.resize(2 * 16, Driven::default());
    rig.transfer(&edges);
    let strobed = rig.strobed();
    assert_eq!(strobed[2].0 - strobed[0].0, ns(65));
}

/// Section 8.5: "variable latency output data may be delayed by up to (LC*2)
/// latency cycles", "The 1st DQS/DM rising edge after read pre-amble indicates
/// the beginning of valid data".
#[test]
fn the_refresh_puts_off_a_read_with_a_variable_latency() {
    let clocks = |refresh, mr0| {
        let mut rig = Rig::with(Timing { refresh, ..Timing::STANDARD });
        rig.register_write(0, mr0);
        rig.write(WRITE, 0, &[0xC3, 0x3C]);
        let mut waited = Vec::new();
        for _ in 0..40 {
            let mut edges = command(READ, 0);
            edges.resize(2 * 14, Driven::default());
            rig.transfer(&edges);
            let (at, byte) = rig.strobed()[0];
            assert_eq!(byte, Some(0xC3));
            waited.push(rig.rises.iter().filter(|&&rise| rise < at).count() - 3);
        }
        waited
    };
    assert_eq!(clocks(Refresh::Never, 0b1001), [5; 40]);
    assert_eq!(clocks(Refresh::Most, 0b1001), [10; 40]);
    assert_eq!(clocks(Refresh::Most, 0b0010_1001), [10; 40]);
    let drawn = clocks(Refresh::Random, 0b1001);
    assert!((5..=10).all(|latency| drawn.contains(&latency)), "{drawn:?}");
    assert!(drawn.iter().all(|latency| (5..=10).contains(latency)), "{drawn:?}");
    assert_eq!(clocks(Refresh::Random, 0b1001), drawn);
}

/// No section says what the memory holds after power-up. It drives levels, but
/// nobody knows which.
#[test]
fn memory_that_was_not_written_reads_as_unknown_levels() {
    let mut rig = Rig::new();
    assert_eq!(rig.read(READ, 0x20, 2), [None, None]);
    let (at, _) = rig.strobed()[0];
    assert_eq!(rig.level_at(rig.pins.adq[0], at + ns(1)), Level::Unknown);
}

/// Commands that the datasheet does not allow stop the run.
///
/// Section 8.1: "Memory accesses are required to start on even addresses".
/// Section 8.4: "unused address bits are reserved". Section 8.2: "Write burst
/// length has a minimum of 2 bytes".
#[test]
fn a_command_that_is_not_allowed_stops_the_run() {
    let read = |address| {
        let mut edges = command(READ, address);
        edges.resize(20, Driven::default());
        edges
    };
    let odd = "an odd address of an APS6408L";
    let outside = "an address of an APS6408L with bits set that it does not use";
    let count = "a write of an APS6408L of no byte, or of an odd number";
    let code = "an instruction that an APS6408L does not have";
    for (edges, what) in [
        (read(1), odd),
        (read(SIZE as u32), outside),
        (read(1 << 31), outside),
        (write_edges(5, WRITE, 3, &[(0, false); 2]), odd),
        (write_edges(5, WRITE, 0, &[]), count),
        (write_edges(5, WRITE, 0, &[(0, false); 3]), count),
        (command(0x01, 0), code),
        (command(0x60, 0), code),
        (command(0xC1, 0), code),
    ] {
        let fault = Rig::new().try_transfer(&edges);
        assert_eq!(fault, Err(ComponentFault::Undefined { what }));
    }
}
