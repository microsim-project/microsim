//! Tests of the command path: section 31.5.4.

use super::*;

/// Table 277: a start bit, a transmission bit of 1, the index, the argument, a
/// CRC7 and an end bit. "The CMDSENT flag is set" after a command without a
/// response, and CPSMEN is cleared.
#[test]
fn a_command_goes_out_with_its_crc() {
    let mut b = bench();
    b.set(reg::ARGR, 0x1234_5678).command(17, Reply::default());
    assert_eq!(b.star(), CPSMACT);
    let star = b.until(CMDSENT);
    // For eight cycles more, it is not ready for the next one.
    assert_eq!(star & !CPSMACT, CMDSENT);
    let bytes = [0x51, 0x12, 0x34, 0x56, 0x78];
    let expected = bytes.iter().fold(0, |all, &byte| all << 8 | u64::from(byte)) << 8;
    assert_eq!(b.card().commands, [expected | u64::from(crc7(&bytes)) << 1 | 1]);
    b.cycles(1);
    assert_eq!(b.get(reg::CMDR), 17);
    b.clean();
}

/// Section 31.5.4: "The CPSM remains in the Idle state for at least eight
/// SDMMC_CK periods to meet the NCC and NRC timing constraints."
#[test]
fn eight_cycles_are_between_commands() {
    let mut b = bench();
    let from = b.now();
    b.command(1, Reply::default()).until(CMDSENT);
    b.set(reg::ICR, CMDSENT).cycles(1);
    b.command(2, Reply::default()).until(CMDSENT);
    let cmd = b.sampled(b.cmd, from);
    let start = cmd.iter().position(|&level| level == Level::Low).unwrap();
    let next = cmd[start + 48..].iter().position(|&level| level == Level::Low).unwrap();
    assert!(next >= 8, "{next}");
    assert_eq!(b.card().commands.len(), 2);
    b.clean();
}

/// Section 31.10.1: after the power-on the interface is disabled "for the first
/// 74 SDMMC_CK cycles". The model has a command wait for their end.
#[test]
fn a_command_waits_for_the_first_74_cycles() {
    let mut b = bare();
    b.set(reg::CLKCR, 1);
    let from = b.now();
    b.set(reg::POWER, POWER_ON).command(0, Reply::default()).until(CMDSENT);
    let cmd = b.sampled(b.cmd, from);
    let start = cmd.iter().position(|&level| level == Level::Low).unwrap();
    assert!((74..=76).contains(&start), "{start}");
    b.clean();
}

/// Section 31.10.5 and table 295: a short response has its index in
/// SDMMC_RESPCMDR and its 32 bits in SDMMC_RESP1R.
#[test]
fn a_short_response_is_in_resp1r() {
    let mut b = bench();
    b.command(8 | SHORT, short(8, 0xC000_01AA));
    assert_eq!(b.until(CMDREND | CCRCFAIL | CTIMEOUT) & !CPSMACT, CMDREND);
    let registers = [reg::RESPCMDR, reg::RESP1R, reg::RESP2R, reg::RESP3R, reg::RESP4R];
    assert_eq!(registers.map(|offset| b.get(offset)), [8, 0xC000_01AA, 0, 0, 0]);
    b.clean();
}

/// Table 279: a long response has 127 bits of the CID or CSD with its CRC.
/// Table 295: SDMMC_RESP1R has the highest of them. "The SDMMC_RESP4R register
/// LSB is always 0."
#[test]
fn a_long_response_is_in_all_four_registers() {
    let mut b = bench();
    let mut bytes: Vec<u8> = (0..15).map(|n: u8| n.wrapping_mul(0x33) ^ 0x81).collect();
    bytes.push(crc7(&bytes) << 1 | 1);
    let word = |n: usize| u32::from_be_bytes(bytes[4 * n..4 * n + 4].try_into().unwrap());
    let expected = [word(0), word(1), word(2), word(3) & !1];
    let reply = |bytes: &[u8]| {
        let cmd = [vec![None; 2], bits_of(&[0x3F]), bits_of(bytes)].concat();
        Reply { cmd, data: Vec::new() }
    };
    b.command(2 | LONG, reply(&bytes));
    assert_eq!(b.until(CMDREND | CCRCFAIL | CTIMEOUT) & !CPSMACT, CMDREND);
    assert_eq!(b.get(reg::RESPCMDR), 0x3F);
    let registers = [reg::RESP1R, reg::RESP2R, reg::RESP3R, reg::RESP4R];
    assert_eq!(registers.map(|offset| b.get(offset)), expected);
    // With a bit of the first ones wrong, the CRC fails.
    bytes[1] ^= 0x40;
    b.set(reg::ICR, CMDREND).cycles(10).command(2 | LONG, reply(&bytes));
    assert_eq!(b.until(CMDREND | CCRCFAIL | CTIMEOUT) & !CPSMACT, CCRCFAIL);
    b.clean();
}

/// Table 281: "Command response received, CRC check failed", but not without
/// the check, which the OCR and the like do not have. A low end bit fails too,
/// in the model.
#[test]
fn a_wrong_response_sets_ccrcfail() {
    let mut b = bench();
    for (bit, cmdr, flag) in [
        (20, SHORT, CCRCFAIL),
        (47, SHORT, CCRCFAIL),
        (41, SHORT, CCRCFAIL),
        (20, SHORT_NO_CRC, CMDREND),
        (41, SHORT_NO_CRC, CMDREND),
    ] {
        let mut reply = short(3, 0x1357_9BDF);
        reply.cmd[2 + bit] = reply.cmd[2 + bit].map(|level| !level);
        b.command(3 | cmdr, reply);
        assert_eq!(b.until(CMDREND | CCRCFAIL | CTIMEOUT) & !CPSMACT, flag, "{bit}");
        b.set(reg::ICR, STATIC).cycles(10);
        assert_eq!(b.get(reg::CMDR) & CPSMEN, 0);
    }
    b.clean();
}

/// Section 31.5.4: "The response timeout has a fixed value of 64 SDMMC_CK clock
/// periods."
#[test]
fn a_response_may_take_64_cycles() {
    for (after, flag) in [(0, CMDREND), (63, CMDREND), (64, CTIMEOUT)] {
        let mut b = bench();
        let mut reply = short(13, 0x900);
        reply.cmd.splice(..2, vec![None; after]);
        b.command(13 | SHORT, reply);
        assert_eq!(b.until(CMDREND | CCRCFAIL | CTIMEOUT) & !CPSMACT, flag, "{after}");
        b.clean();
    }
    let mut b = bench();
    let from = b.now();
    b.command(13 | SHORT, Reply::default()).until(CTIMEOUT);
    let count = b.sampled(b.cmd, from).len();
    assert!((48 + 64..48 + 68).contains(&count), "{count}");
}

/// Section 31.10.11: BUSYD0 is the "Inverted value of SDMMC_D0 line (Busy),
/// sampled at the end of a CMD response and a second time 2 SDMMC_CK cycles
/// after the CMD response". Table 285: BUSYD0END is "Set after the command
/// response when end of busy before the timeout."
#[test]
fn busy_after_a_response_is_signalled() {
    for late in [0, 1, 2] {
        let mut b = bench();
        b.set(reg::DTIMER, 100);
        let reply = short(7, 0);
        let end = reply.end();
        let busy = [vec![None; end - 1 + late], vec![Some((1, 0)); 50]].concat();
        b.command(7 | SHORT, reply.with(busy)).until(CMDREND);
        b.cycles(2);
        assert_eq!(b.star() & (BUSYD0 | DPSMACT), BUSYD0 | DPSMACT, "{late}");
        let star = b.until(BUSYD0END | DTIMEOUT);
        assert_eq!(star & (BUSYD0END | DTIMEOUT | BUSYD0 | DPSMACT), BUSYD0END, "{late}");
        b.clean();
    }
    // Without busy there is no flag. Nor if it comes later.
    for late in [3, 100] {
        let mut b = bench();
        let reply = short(7, 0);
        let end = reply.end();
        let busy = [vec![None; end - 1 + late], vec![Some((1, 0)); 20]].concat();
        b.command(7 | SHORT, reply.with(busy)).until(CMDREND);
        b.cycles(30);
        assert_eq!(b.star(), CMDREND, "{late}");
    }
}

/// Section 31.5.4: "When DATATIME = 0 [...] After a R1b response busy is timed
/// out 2 cycles after the response end bit." The data path stays busy until an
/// abort, after which DABORT is set once "busy has finished" (table 285).
#[test]
fn busy_after_a_response_times_out() {
    for datatime in [0, 20] {
        let mut b = bench();
        b.set(reg::DTIMER, datatime);
        let reply = short(38, 0);
        let end = reply.end();
        let busy = |cycles| [vec![None; end - 1], vec![Some((1, 0)); cycles]].concat();
        b.command(38 | SHORT, reply.with(busy(200))).until(CMDREND);
        let from = b.now();
        b.until(DTIMEOUT);
        let count = b.rises(from).len();
        assert!((datatime as usize + 1..=datatime as usize + 3).contains(&count), "{count}");
        b.cycles(200);
        assert_eq!(b.star() & (BUSYD0END | DPSMACT | DABORT), DPSMACT);
        b.command(12 | SHORT | CMDSTOP, short(12, 0)).until(DABORT);
        assert_eq!(b.star() & (BUSYD0END | DPSMACT | BUSYD0), 0);
        b.clean();
    }
}

/// The timeout is not reached by a card that is ready in time.
#[test]
fn busy_ends_just_in_time() {
    for late in [0, 2] {
        for (cycles, flag) in [(22, BUSYD0END), (23, DTIMEOUT)] {
            let mut b = bench();
            b.set(reg::DTIMER, 20);
            let reply = short(38, 0);
            let idle = vec![None; reply.end() - 1 + late];
            let busy = [idle, vec![Some((1, 0)); cycles - late]].concat();
            b.command(38 | SHORT, reply.with(busy));
            let star = b.until(BUSYD0END | DTIMEOUT);
            assert_eq!(star & (BUSYD0END | DTIMEOUT), flag, "{late} {cycles}");
        }
    }
    // And a single cycle of it is enough, at the end of the response.
    let mut b = bench();
    b.set(reg::DTIMER, 20);
    let reply = short(38, 0);
    let busy = [vec![None; reply.end() - 1], vec![Some((1, 0))]].concat();
    b.command(38 | SHORT, reply.with(busy)).until(BUSYD0END);
}

/// A line without its pull-up resistor floats while nobody drives it.
#[test]
fn a_floating_cmd_is_a_finding() {
    let mut b = bench();
    let pull = b.pulls[0];
    b.mcu.drive(pull, Drive::HighZ);
    b.command(13 | SHORT, Reply::default());
    let fault = format!("{}", b.stops(Time::from_us(100)));
    assert!(fault.contains("floating") && fault.contains(BY), "{fault}");
}

/// Section 31.9: a flag that SDMMC_MASKR has requests the interrupt, until
/// SDMMC_ICR clears it.
#[test]
fn a_flag_requests_the_interrupt() {
    let mut b = bench();
    b.command(0, Reply::default()).until(CMDSENT);
    assert!(!b.interrupt());
    b.set(reg::MASKR, CMDSENT);
    assert!(b.interrupt());
    b.set(reg::ICR, CMDREND);
    assert!(b.interrupt());
    b.set(reg::ICR, CMDSENT);
    assert!(!b.interrupt());
    assert_eq!(b.star(), 0);
}

/// The CRC does not matter to the busy signal.
#[test]
fn a_wrong_response_may_be_followed_by_busy() {
    let mut b = bench();
    b.set(reg::DTIMER, 100);
    let mut reply = short(7, 0);
    reply.cmd[20] = reply.cmd[20].map(|level| !level);
    let busy = [vec![None; reply.end()], vec![Some((1, 0)); 20]].concat();
    b.command(7 | SHORT, reply.with(busy)).until(CCRCFAIL);
    assert_eq!(b.until(BUSYD0END) & (BUSYD0END | CMDREND), BUSYD0END);
}

/// The abort of a command with CMDSTOP while nothing is transferred is over at
/// its end: the next transfer goes on, and so does the busy signal after it.
#[test]
fn a_stop_without_a_transfer_aborts_nothing() {
    let mut b = bench();
    b.set(reg::DTIMER, 100);
    let reply = short(12, 0);
    let busy = [vec![None; reply.end() - 1], vec![Some((1, 0)); 20]].concat();
    b.command(12 | SHORT | CMDSTOP, reply.with(busy));
    assert_eq!(b.until(BUSYD0END | DABORT) & (BUSYD0END | DABORT), BUSYD0END);
}

/// It does not matter to the second sample of BUSYD0 that the firmware clears
/// the flag of the response before it.
#[test]
fn a_cleared_flag_does_not_hide_the_busy_signal() {
    let mut b = bench();
    b.set(reg::DTIMER, 100);
    let reply = short(7, 0);
    let busy = [vec![None; reply.end() + 1], vec![Some((1, 0)); 20]].concat();
    b.command(7 | SHORT, reply.with(busy)).until(CMDREND);
    b.set(reg::ICR, CMDREND);
    assert_eq!(b.star(), 0);
    assert_eq!(b.until(BUSYD0END | DTIMEOUT) & (BUSYD0END | DTIMEOUT), BUSYD0END);
}

/// The model looks for busy only after a response.
#[test]
fn a_command_without_a_response_has_no_busy_signal() {
    for (cmdr, flag) in [(0, CMDSENT), (13 | SHORT, CTIMEOUT)] {
        let mut b = bench();
        let reply = Reply::default().with(vec![Some((1, 0)); 200]);
        b.command(cmdr, reply).until(flag);
        b.cycles(5);
        assert_eq!(b.star(), flag);
    }
}
