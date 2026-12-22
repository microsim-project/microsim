//! The external memory interface at the pins of an ATmega2560, DS40002211A
//! chapter 9, with a latch and an SRAM on the bus as figure 9-2 wires them.

use std::sync::atomic::AtomicU8;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::{Arc, Mutex};

use microsim_asm::avr_asm;
use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{TaskCx, Time, first};

use crate::atmega2560::{Standalone, Stop, device};
use crate::testing::{Board, load_elf_for};

/// A clock period at 16 MHz.
const CYCLE: u64 = 62_500;

/// An ATmega2560 on a 16 MHz crystal, undivided, with the JTAG interface
/// off.
fn board() -> Board {
    Board::new(device())
        .crystal(16_000_000)
        .fuse("CKSEL", 0b1111)
        .fuse("SUT", 0b11)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .skip_start_up()
}

fn net(mcu: &Standalone, name: &str) -> NetId {
    mcu.pin(name).unwrap()
}

/// The nets of eight pins, such as `PA0` to `PA7` for `"PA"`.
fn eight(mcu: &Standalone, port: &str) -> [NetId; 8] {
    std::array::from_fn(|bit| net(mcu, &format!("{port}{bit}")))
}

/// The byte that eight nets carry at `time`. A line that is neither high
/// nor low panics.
fn byte_at(mcu: &Standalone, nets: [NetId; 8], time: Time) -> u8 {
    nets.iter().enumerate().fold(0, |byte, (bit, &net)| match mcu.nets().level_at(net, time) {
        Level::High => byte | 1 << bit,
        Level::Low => byte,
        level => panic!("bit {bit} is {level:?} at {time:?}"),
    })
}

/// The times at which a net went low and back high, after it was first
/// driven: the strobes of RD or WR, and the pulses of ALE inverted.
fn changes(mcu: &Standalone, name: &str, to: Level) -> Vec<u64> {
    let history = mcu.nets().history(net(mcu, name));
    let driven = history.iter().skip_while(|&&(_, level)| level == Level::Floating).skip(1);
    driven.filter(|&&(_, level)| level == to).map(|&(time, _)| time.as_ps()).collect()
}

/// A transparent latch and a 64 kB SRAM on the bus, ideal parts as in
/// figure 9-2. The latch holds AD7:0 from the falling edge of ALE. The SRAM
/// drives its byte 10 ns after RD falls until 10 ns after it rises, and
/// takes AD7:0 as WR rises. Port C's pins are A15:8, and one that floats
/// counts as 0.
fn sram(mcu: &mut Standalone) -> Arc<Mutex<Vec<u8>>> {
    let (ad, a) = (eight(mcu, "PA"), eight(mcu, "PC"));
    let (wr, rd, ale) = (net(mcu, "PG0"), net(mcu, "PG1"), net(mcu, "PG2"));
    let memory = Arc::new(Mutex::new(vec![0; 0x1_0000]));
    let mut bench = mcu.sim.build_component("sram", None).on(mcu.rails);
    let drivers = ad.map(|net| bench.add_driver(net, Electrical::PLACEHOLDER));
    let contents = Arc::clone(&memory);
    let byte = |cx: &TaskCx, nets: [NetId; 8]| {
        (0..8).filter(|&bit| cx.level(nets[bit]) == Level::High).fold(0u8, |b, bit| b | 1 << bit)
    };
    let latch = Arc::new(AtomicU8::new(0));
    let address = {
        let latch = Arc::clone(&latch);
        move |cx: &TaskCx| usize::from(byte(cx, a)) << 8 | usize::from(latch.load(Relaxed))
    };
    let (written, written_at) = (Arc::clone(&memory), address.clone());
    let _latch = bench.spawn(move |cx| async move {
        let mut levels = [Level::Floating; 2];
        loop {
            first([cx.changed(ale), cx.changed(wr)]).await;
            let before = std::mem::replace(&mut levels, [ale, wr].map(|net| cx.level(net)));
            if (before[0], levels[0]) == (Level::High, Level::Low) {
                latch.store(byte(&cx, ad), Relaxed);
            }
            if (before[1], levels[1]) == (Level::Low, Level::High) {
                written.lock().unwrap()[written_at(&cx)] = byte(&cx, ad);
            }
        }
    });
    let _outputs = bench.spawn(move |cx| async move {
        loop {
            cx.changed(rd).await;
            let value =
                (cx.level(rd) == Level::Low).then(|| contents.lock().unwrap()[address(&cx)]);
            cx.delay(Time::from_ns(10)).await;
            for (bit, &driver) in drivers.iter().enumerate() {
                let drive = match value.map(|value| value >> bit & 1 != 0) {
                    Some(true) => Drive::High,
                    Some(false) => Drive::Low,
                    None => Drive::HighZ,
                };
                cx.drive(driver, drive);
            }
        }
    });
    memory
}

/// Sections 9.1.1 and 9.4.1: with SRE set, the data space above SRAM is
/// external memory, which STS writes and LDS reads through the latch. RD stays
/// low until the data is taken (figure 9-3), also where the data comes before
/// that, so the SRAM lets go of the bus only after it.
#[test]
fn a_store_and_a_load_reach_an_sram_on_the_bus() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0x80       ; SRE
            sts 0x74, r16
            ldi r17, 0x5A
            sts 0x8123, r17
            ldi r17, 0xC3
            sts 0x2200, r17
            lds r20, 0x8123
            lds r21, 0x2200
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf_for(board(), program);
    let memory = sram(&mut mcu);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let memory = memory.lock().unwrap();
    assert_eq!((memory[0x8123], memory[0x2200]), (0x5A, 0xC3));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21]), (0x5A, 0xC3));
    let rises = changes(&mcu, "PG1", Level::High);
    let let_go = changes(&mcu, "PA0", Level::Floating);
    assert_eq!(rises.len(), 2, "a read each");
    for rise in &rises {
        assert!(let_go.contains(&(rise + 10_000)), "{rises:?} {let_go:?}");
    }
}

/// Figure 9-3, without wait states: ALE is high for one cycle, from T1,
/// and holds the address in the latch as it falls, A15:8 carrying the high
/// byte. WR is low in T3, with the data on AD7:0 as it rises. The chip
/// counts whole cycles, so where the figure has a change at a falling edge
/// of the clock, the model has it at a rising one.
#[test]
fn a_store_without_wait_states_has_the_bus_cycle_of_figure_9_3() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0x80       ; SRE
            sts 0x74, r16
            ldi r17, 0x3C
            sts 0xA55A, r17
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let (ale_rose, ale_fell) =
        (changes(&mcu, "PG2", Level::High), changes(&mcu, "PG2", Level::Low));
    let (wr_fell, wr_rose) = (changes(&mcu, "PG0", Level::Low), changes(&mcu, "PG0", Level::High));
    assert_eq!((ale_rose.len(), ale_fell.len(), wr_fell.len(), wr_rose.len()), (1, 1, 1, 1));
    assert_eq!(ale_fell[0] - ale_rose[0], CYCLE, "ALE high in T1");
    assert_eq!(wr_fell[0] - ale_fell[0], CYCLE, "WR falls at T3");
    assert_eq!(wr_rose[0] - wr_fell[0], CYCLE, "WR low in T3");
    let at = |ps| Time::from_ps(ps);
    let (ad, a) = (eight(&mcu, "PA"), eight(&mcu, "PC"));
    // 0x5A has AD1 high: it goes high when the low byte goes out at T2.
    let history = mcu.nets().history(net(&mcu, "PA1"));
    let ad1_high = history.iter().find(|&&(_, level)| level == Level::High).map(|&(time, _)| time);
    assert_eq!(ad1_high, Some(at(ale_fell[0])), "the low byte at T2");
    assert_eq!(byte_at(&mcu, ad, at(ale_fell[0])), 0x5A, "the low byte as ALE falls");
    assert_eq!(byte_at(&mcu, a, at(ale_fell[0])), 0xA5, "the high byte");
    assert_eq!(byte_at(&mcu, ad, at(wr_rose[0])), 0x3C, "the data as WR rises");
    assert_eq!(byte_at(&mcu, a, at(wr_rose[0])), 0xA5, "the high byte still");
}

/// The cycles RD is low in each read of a program that reads external
/// memory with XMCRA set to `xmcra`, at the addresses `addresses`.
fn read_strobes(xmcra: u8, addresses: [u16; 2]) -> Vec<u64> {
    let mut program = vec![0xE0_00 | u16::from(xmcra >> 4) << 8 | u16::from(xmcra & 0xF)];
    // sts 0x74, r16; lds r20, k; lds r20, k; rjmp .
    program.extend([0x9300, 0x0074, 0x9140, addresses[0], 0x9140, addresses[1], 0xCFFF]);
    let bytes: Vec<u8> = program.iter().flat_map(|word| word.to_le_bytes()).collect();
    let mut mcu = board().build().unwrap();
    mcu.mem.load_flash(0, &bytes).unwrap();
    sram(&mut mcu);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let (fell, rose) = (changes(&mcu, "PG1", Level::Low), changes(&mcu, "PG1", Level::High));
    fell.iter().zip(&rose).map(|(fell, rose)| (rose - fell) / CYCLE).collect()
}

/// Table 9-3 and figures 9-3 to 9-6: with one or two wait states the
/// strobe lasts one or two cycles more, and with three as long as with
/// two, followed by a cycle before the next address. SRW11 and SRW10 set
/// them while the whole space is the upper sector.
#[test]
fn wait_states_lengthen_the_strobe_as_table_9_3_says() {
    for (srw, cycles) in [(0, 1), (1, 2), (2, 3), (3, 3)] {
        let xmcra = 0x80 | srw << 2;
        assert_eq!(read_strobes(xmcra, [0x8000, 0x8001]), [cycles, cycles], "SRW1 {srw}");
    }
}

/// Table 9-2: SRL = 010 makes 0x2200 to 0x3FFF the lower sector, with the
/// wait states of SRW01 and SRW00, and the rest the upper sector.
#[test]
fn the_sector_limit_gives_the_lower_sector_wait_states_of_its_own() {
    // SRE, SRL 010, SRW1 00, SRW0 01.
    assert_eq!(read_strobes(0b1010_0001, [0x3FFF, 0x4000]), [2, 1]);
    // SRL 001 has no lower sector: SRW0 does not count.
    assert_eq!(read_strobes(0b1001_0001, [0x2200, 0x3FFF]), [1, 1]);
}

/// Table 9-4: XMM = 010 gives PC7 and PC6 back to the port, which drives
/// them as PORTC says, while PC5 to PC0 carry A13 to A8.
#[test]
fn xmm_gives_the_high_address_lines_back_to_port_c() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0xC0
            out 0x07, r16       ; DDRC: PC7 and PC6 outputs
            ldi r16, 0x80
            out 0x08, r16       ; PORTC: PC7 high, PC6 low
            ldi r16, 0x02       ; XMM 010
            sts 0x75, r16
            ldi r16, 0x80       ; SRE
            sts 0x74, r16
            sts 0x7F2A, r1
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(byte_at(&mcu, eight(&mcu, "PC"), mcu.now()), 0x80 | 0x3F);
}

/// Section 9.4.1: SRE overrides DDRx. With PG2 to PG0 outputs driving low,
/// setting SRE makes WR and RD high and ALE low, and clearing it gives the
/// pins back to the port.
#[test]
fn sre_takes_the_control_lines_over_whatever_ddrx_says() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0x07
            out 0x13, r16       ; DDRG: PG2 to PG0 outputs, low
            ldi r16, 0x80       ; SRE
            sts 0x74, r16
            nop
            sts 0x74, r1
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let levels = |pin| {
        let history = mcu.nets().history(net(&mcu, pin));
        history.iter().map(|&(_, level)| level).collect::<Vec<_>>()
    };
    // Floating as inputs, low as the port's outputs, idle as the
    // interface's, and the port's again. The STS that clears SRE is an
    // access while SRE is still set, which pulses ALE.
    let (floating, low, high) = (Level::Floating, Level::Low, Level::High);
    assert_eq!(levels("PG0"), [floating, low, high, low], "WR");
    assert_eq!(levels("PG1"), [floating, low, high, low], "RD");
    assert_eq!(levels("PG2"), [floating, low, high, low], "ALE, one pulse");
}

/// Table 13-4: while the interface lets AD7:0 go for a read, a pin has its
/// pull-up if its PORTA bit is set. So with nothing on the bus a read
/// takes those bits as ones, and nothing floats.
#[test]
fn a_read_with_nothing_on_the_bus_takes_the_pull_ups_of_porta() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0xF0
            out 0x02, r16       ; PORTA: pull-ups on AD7 to AD4
            ldi r16, 0x80       ; SRE
            sts 0x74, r16
            lds r20, 0x8000
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf_for(board(), program);
    for net in eight(&mcu, "PA") {
        mcu.sim.allow_on(FindingKind::FloatingInput, net);
    }
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[20], 0xF0);
    let floating = mcu.sim.findings().iter().filter(|f| f.kind == FindingKind::FloatingInput);
    assert_eq!(floating.count(), 4, "AD3 to AD0 float");
}

/// Section 9.4.2: with XMBK set, the bus keeper holds the last level on
/// AD7:0 once nothing drives them, here what the SRAM drove for a read.
/// Without it they float.
#[test]
fn the_bus_keeper_holds_the_last_level_of_ad7_0() {
    for xmbk in [false, true] {
        let program = avr_asm!(
            mcu = "atmega2560",
            "
                sts 0x75, r18       ; XMCRB
                ldi r16, 0x80       ; SRE
                sts 0x74, r16
                lds r20, 0x9000
                nop
                nop
            done:
                rjmp done
            "
        );
        let mut mcu = load_elf_for(board(), program);
        mcu.cpu.r[18] = if xmbk { 0x80 } else { 0 };
        sram(&mut mcu).lock().unwrap()[0x9000] = 0xA6;
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[20], 0xA6);
        let ad = eight(&mcu, "PA").map(|net| mcu.nets().level(net));
        if xmbk {
            assert_eq!(byte_at(&mcu, eight(&mcu, "PA"), mcu.now()), 0xA6);
        } else {
            assert_eq!(ad, [Level::Floating; 8]);
        }
    }
}

/// Section 8.2: the stack can be in external memory. RCALL pushes the
/// return address there, three bytes, and RET takes it back.
#[test]
fn the_stack_can_be_in_external_memory() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0x80       ; SRE
            sts 0x74, r16
            ldi r16, 0xFF
            out 0x3D, r16
            ldi r16, 0x8F
            out 0x3E, r16       ; SP = 0x8FFF
            rcall sub
            ldi r21, 1
        done:
            rjmp done
        sub:
            ldi r20, 1
            ret
        "
    );
    let mut mcu = load_elf_for(board(), program);
    let memory = sram(&mut mcu);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[20], mcu.cpu.r[21], mcu.cpu.sp), (1, 1, 0x8FFF));
    // The return address, the word after RCALL's, low byte first at the top.
    assert_eq!(memory.lock().unwrap()[0x8FFD..=0x8FFF], [0x00, 0x00, 0x08]);
}

/// A reset clears XMCRA, section 9.4.1, which gives the pins back to the
/// ports: inputs, as after power-on.
#[test]
fn a_reset_gives_the_pins_back_to_the_ports() {
    let program = avr_asm!(
        mcu = "atmega2560",
        "
            ldi r16, 0x80       ; SRE
            sts 0x74, r16
            sts 0x9000, r1
        done:
            rjmp done
        "
    );
    let mut mcu = load_elf_for(board(), program);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.nets().level(net(&mcu, "PG0")), Level::High, "WR idle");
    mcu.reset(Reset::External).unwrap();
    assert_eq!(mcu.read(0x74, Size::Byte), Ok(0));
    for pin in ["PG0", "PG1", "PG2", "PA0", "PC0"] {
        assert_eq!(mcu.nets().level(net(&mcu, pin)), Level::Floating, "{pin}");
    }
}

/// Section 9.4.2: bits 6 to 3 of XMCRB are reserved and read as zero.
#[test]
fn the_reserved_bits_of_xmcrb_read_as_zero() {
    let mut mcu = board().build().unwrap();
    mcu.write(0x75, Size::Byte, 0xFF).unwrap();
    assert_eq!(mcu.read(0x75, Size::Byte), Ok(0x87));
    mcu.write(0x74, Size::Byte, 0x7F).unwrap();
    assert_eq!(mcu.read(0x74, Size::Byte), Ok(0x7F));
}

/// A chip that sets XMBK and SRE, with the pull-ups of port A off, then
/// runs `words` and halts in `rjmp .`.
fn run_after_sre(words: &[u16]) -> Standalone {
    // ldi r16, 0x80; sts 0x75, r16; sts 0x74, r16
    let mut program = vec![0xE800, 0x9300, 0x0075, 0x9300, 0x0074];
    program.extend(words);
    program.push(0xCFFF);
    let bytes: Vec<u8> = program.iter().flat_map(|word| word.to_le_bytes()).collect();
    let mut mcu = board().build().unwrap();
    mcu.mem.load_flash(0, &bytes).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    mcu
}

/// Section 9.1.1: while SRE is set, "an internal access will cause
/// activity on address, data and ALE ports, but the RD and WR strobes will
/// not toggle". On an Arduino Mega 2560 each instruction that accesses the
/// data space gave one ALE pulse, also for the registers and the I/O
/// registers there, calls and returns too, and IN and OUT none:
/// `tests/firmware/xmem-internal.c`.
#[test]
fn internal_accesses_pulse_ale_once_per_instruction_as_on_hardware() {
    let cases: [(&str, &[u16], usize); 11] = [
        ("LDS SRAM", &[0x9120, 0x1000], 1),
        ("STS SRAM", &[0x9210, 0x1000], 1),
        ("LD X", &[0xE1B0, 0x912C], 1),
        ("LDS r16", &[0x9120, 0x0010], 1),
        ("LDS GPIOR0", &[0x9120, 0x003E], 1),
        ("IN GPIOR0", &[0xB12E], 0),
        ("OUT GPIOR0", &[0xB81E], 0),
        ("LDS UBRR0L", &[0x9120, 0x00C4], 1),
        ("PUSH, POP", &[0x921F, 0x912F], 2),
        ("RCALL", &[0xD000], 1),
        ("RCALL, RET", &[0xD001, 0xC001, 0x9508], 2),
    ];
    for (name, words, pulses) in cases {
        let mcu = run_after_sre(words);
        assert_eq!(changes(&mcu, "PG2", Level::Low).len(), pulses, "{name}: ALE");
        for strobe in ["PG0", "PG1"] {
            assert!(changes(&mcu, strobe, Level::Low).is_empty(), "{name}: {strobe}");
        }
    }
}

/// On an Arduino Mega 2560, with the bus keeper on, PINA read right after
/// an internal STS has the low byte of its address, and three cycles later
/// its data. After an internal LDS it has the address, not the byte read:
/// `tests/firmware/xmem-internal.c`.
#[test]
fn internal_accesses_leave_the_address_or_data_on_ad7_0_as_on_hardware() {
    // ldi r16, 0xA5 / 0x96; in r17, PINA; nop
    let (a5, x96, in_pina, nop) = (0xEA05, 0xE906, 0xB110, 0x0000);
    let sts = [0x9300, 0x1055];
    let lds = [0x9100, 0x1034];
    let sram = [x96, 0x9300, 0x1034];
    let cases: [(&str, Vec<u16>, u8); 4] = [
        ("STS, IN", [&[a5][..], &sts, &[in_pina]].concat(), 0x55),
        ("STS, 3 NOPs, IN", [&[a5][..], &sts, &[nop, nop, nop, in_pina]].concat(), 0xA5),
        ("LDS, IN", [&sram[..], &lds, &[in_pina]].concat(), 0x34),
        ("LDS, 3 NOPs, IN", [&sram[..], &lds, &[nop, nop, nop, in_pina]].concat(), 0x34),
    ];
    for (name, words, pins) in cases {
        let mcu = run_after_sre(&words);
        assert_eq!(mcu.cpu.r[17], pins, "{name}");
    }
}
