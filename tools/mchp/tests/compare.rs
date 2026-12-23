//! Microsim's ATmega168P against Microchip's simulator core for it: both run
//! the same firmware, and after every instruction the CPU state and the
//! cycle count must agree, and for firmware that uses peripherals, the I/O
//! registers Microsim models. At the end, so must those and SRAM.
//!
//! A disagreement is a mistake on one side. The datasheet decides which.
#![cfg(all(target_os = "linux", target_arch = "x86_64"))]

use std::collections::VecDeque;
use std::path::Path;

use microsim_asm::avr_asm;
use microsim_avr::atmega168p;
use microsim_avr::mega::{Config, Mega, Standalone};
use microsim_core::chip::oscillator::{Pins, add_crystal};
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Crystal, Drive, DriverId, Electrical};
use microsim_core::units::{Capacitance, Frequency};
use microsim_loader::{EM_AVR, Segment, elf_symbol, parse_elf};
use microsim_mchp::{Model, Space};

/// The bits of PINB, DDRB and PORTB that are the port's. Those of PB6 and PB7,
/// which carry the crystal, "will all read 0" (DS40002061B section 14.3.1), but
/// Microchip's core has no crystal and shows them.
const PORT_B: u8 = 0x3F;

/// The I/O registers that Microsim models, by data-space address. Not
/// UDR0: reading it takes a byte from the receiver. Not EEARL and EEARH:
/// they are undefined until written, and reading them before then is a
/// fault. Not TCNT1 and ICR1: reading their low byte changes TEMP. Firmware
/// reads them instead. Not TCCR1C, whose strobes Microchip's core shows as
/// 0xFF to a peek.
const IO: [(u16, &str); 47] = [
    (0x23, "PINB"),
    (0x24, "DDRB"),
    (0x25, "PORTB"),
    (0x26, "PINC"),
    (0x27, "DDRC"),
    (0x28, "PORTC"),
    (0x29, "PIND"),
    (0x2A, "DDRD"),
    (0x2B, "PORTD"),
    (0x35, "TIFR0"),
    (0x36, "TIFR1"),
    (0x3B, "PCIFR"),
    (0x3C, "EIFR"),
    (0x3D, "EIMSK"),
    (0x3E, "GPIOR0"),
    (0x3F, "EECR"),
    (0x40, "EEDR"),
    (0x44, "TCCR0A"),
    (0x45, "TCCR0B"),
    (0x46, "TCNT0"),
    (0x47, "OCR0A"),
    (0x48, "OCR0B"),
    (0x4A, "GPIOR1"),
    (0x4B, "GPIOR2"),
    (0x53, "SMCR"),
    (0x54, "MCUSR"),
    (0x55, "MCUCR"),
    (0x60, "WDTCSR"),
    (0x61, "CLKPR"),
    (0x68, "PCICR"),
    (0x69, "EICRA"),
    (0x6B, "PCMSK0"),
    (0x6C, "PCMSK1"),
    (0x6D, "PCMSK2"),
    (0x6E, "TIMSK0"),
    (0x6F, "TIMSK1"),
    (0x80, "TCCR1A"),
    (0x81, "TCCR1B"),
    (0x88, "OCR1AL"),
    (0x89, "OCR1AH"),
    (0x8A, "OCR1BL"),
    (0x8B, "OCR1BH"),
    (0xC0, "UCSR0A"),
    (0xC1, "UCSR0B"),
    (0xC2, "UCSR0C"),
    (0xC4, "UBRR0L"),
    (0xC5, "UBRR0H"),
];

const RAM: std::ops::RangeInclusive<u16> = 0x0100..=0x04FF;

/// `rjmp .`, which ends a program when interrupts are off.
const HALT: u16 = 0xCFFF;

#[derive(Debug, PartialEq, Eq)]
struct State {
    pc: u32,
    cycle: u64,
    sp: u16,
    sreg: u8,
    r: [u8; 32],
    io: Vec<(&'static str, u8)>,
}

/// Pins of a port that change from outside the chip.
#[derive(Clone, Copy, Debug)]
struct Stimulus {
    /// The pins change at the first instruction boundary at or after this
    /// cycle.
    cycle: u64,
    /// `'B'`, `'C'` or `'D'`.
    port: char,
    /// The level of each pin the stimuli drive, as PINx shows it.
    value: u8,
}

impl Stimulus {
    /// The data-space address of the port's PINx.
    fn pinx(&self) -> u32 {
        match self.port {
            'B' => 0x23,
            'C' => 0x26,
            'D' => 0x29,
            port => panic!("no port {port}"),
        }
    }
}

/// Both chips, with the same firmware.
struct Pair {
    name: String,
    ours: Standalone,
    theirs: Model,
    /// Microchip's cycle counter where ours is 0, modulo 2^64.
    offset: u64,
    /// Compare the I/O registers after every step, not only at the end.
    /// Reading them is most of the time a comparison takes, and firmware
    /// that uses no peripheral does not change them.
    io_every_step: bool,
    /// Compare PINx. Microchip's core has no pins: its PINx shows neither a
    /// pull-up nor a floating pin.
    pinx: bool,
    /// Pin changes still to come, in order.
    stimuli: VecDeque<Stimulus>,
    /// Our drivers on the pins the stimuli drive, by port and bit.
    drivers: Vec<(char, u8, DriverId)>,
}

impl Pair {
    fn new(name: &str, load: impl Fn(&mut Standalone, &mut Model)) -> Pair {
        // A 16 MHz crystal on the full swing oscillator, undivided. Like
        // Microchip's core, it runs its first instruction at power-on.
        let config = Config::new(atmega168p::device())
            .fuse("CKSEL", 0b0111)
            .unprogram("CKDIV8")
            .skip_start_up();
        let mut ours = Standalone::new(config).unwrap();
        let [input, output] = ["PB6", "PB7"].map(|pin| ours.pin(pin).unwrap());
        let crystal = Crystal::new(Frequency::from_mhz(16));
        let pins = Pins { input, output, ground: ours.rails.gnd };
        let mut y1 = ours.sim.build_component("Y1", None);
        add_crystal(&mut y1, pins, crystal, Capacitance::from_pf(22));
        let mut theirs = Model::atmega168p().unwrap();
        load(&mut ours, &mut theirs);
        theirs.reset();
        let offset = theirs.cycles();
        Pair {
            name: name.to_owned(),
            ours,
            theirs,
            offset,
            io_every_step: true,
            pinx: true,
            stimuli: VecDeque::new(),
            drivers: Vec::new(),
        }
    }

    /// Change pins from outside, on both sides alike.
    ///
    /// Microchip's core has no pins, but a value poked into PINx reaches
    /// its input synchroniser: poked at an instruction boundary in cycle C,
    /// a PINx read sees it from cycle C + 2. On our side the pins change at
    /// the clock edge that starts cycle C + 1, which the synchroniser takes
    /// in for a read in cycle C + 2, the same.
    ///
    /// The pins a stimulus drives are low until then. The firmware must not
    /// wait in a loop Microsim skips while stimuli are to come.
    fn with_stimuli(mut self, stimuli: &[Stimulus]) -> Pair {
        let bench = self.ours.sim.add_component("bench", None);
        self.ours.sim.set_rails(bench, self.ours.rails);
        for stimulus in stimuli {
            for bit in 0..8 {
                let driven =
                    self.drivers.iter().any(|&(port, b, _)| (port, b) == (stimulus.port, bit));
                if stimulus.value & 1 << bit != 0 && !driven {
                    let net = self.ours.pin(&format!("P{}{bit}", stimulus.port)).unwrap();
                    let driver =
                        self.ours.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
                    self.ours.drive(driver, Drive::Low);
                    self.drivers.push((stimulus.port, bit, driver));
                }
            }
        }
        assert!(stimuli.is_sorted_by_key(|stimulus| stimulus.cycle));
        self.stimuli = stimuli.iter().copied().collect();
        self
    }

    /// Apply the stimuli due by now. Both sides are at the same boundary.
    fn apply_stimuli(&mut self) {
        let now = self.ours.cycles();
        while let Some(stimulus) = self.stimuli.front().copied().filter(|s| s.cycle <= now) {
            self.stimuli.pop_front();
            self.theirs.poke(Space::Data, stimulus.pinx(), stimulus.value);
            let time = self.ours.time_of_cycle(now + 1);
            for &(_, bit, driver) in
                self.drivers.iter().filter(|&&(port, ..)| port == stimulus.port)
            {
                let high = stimulus.value & 1 << bit != 0;
                self.ours.schedule_drive(driver, if high { Drive::High } else { Drive::Low }, time);
            }
        }
    }

    /// Both sides with a checked-in firmware file.
    fn elf(name: &str) -> Pair {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("firmware").join(name);
        Pair::from_elf(name, &std::fs::read(&path).unwrap())
    }

    /// Both sides with the program of an ELF file, such as `avr_asm!` gives.
    fn from_elf(name: &str, elf: &[u8]) -> Pair {
        let segments = parse_elf(elf, EM_AVR).unwrap();
        Pair::new(name, |ours, theirs| load(ours, theirs, &segments))
    }

    /// Whether to look at an I/O register now. Peeking PINx in Microchip's
    /// core shows a poked value at once, without the synchroniser a read by
    /// the CPU goes through, so while pins change from outside, PINx is
    /// compared only at the end. What the firmware reads from it is
    /// compared all along.
    fn looks_at(&self, name: &str, with_io: bool, at_the_end: bool) -> bool {
        let pin = name.starts_with("PIN");
        with_io && (!pin || (self.pinx && (at_the_end || self.drivers.is_empty())))
    }

    fn ours(&mut self, with_io: bool) -> State {
        self.ours_at(with_io, false)
    }

    fn ours_at(&mut self, with_io: bool, at_the_end: bool) -> State {
        let names: Vec<_> =
            IO.iter().filter(|&&(_, name)| self.looks_at(name, with_io, at_the_end)).collect();
        let mcu = &mut self.ours;
        let io = names
            .into_iter()
            .map(|&(addr, name)| {
                let value = mcu.read(u32::from(addr), Size::Byte);
                (name, value.unwrap_or_else(|fault| panic!("reading {name}: {fault}")) as u8)
            })
            .collect();
        State {
            pc: mcu.cpu.pc,
            cycle: mcu.cycles(),
            sp: mcu.cpu.sp,
            sreg: mcu.cpu.sreg,
            r: mcu.cpu.r,
            io,
        }
    }

    fn theirs(&self, with_io: bool) -> State {
        self.theirs_at(with_io, false)
    }

    fn theirs_at(&self, with_io: bool, at_the_end: bool) -> State {
        let model = &self.theirs;
        let shown = |name: &str| match name {
            "PINB" | "DDRB" | "PORTB" => PORT_B,
            _ => 0xFF,
        };
        let io = IO
            .iter()
            .filter(|&&(_, name)| self.looks_at(name, with_io, at_the_end))
            .map(|&(addr, name)| (name, model.peek(Space::Data, addr.into()) & shown(name)))
            .collect();
        State {
            pc: model.pc(),
            cycle: model.cycles().wrapping_sub(self.offset),
            sp: model.sp(),
            sreg: model.sreg(),
            r: model.registers(),
            io,
        }
    }

    fn their_cycle(&self) -> u64 {
        self.theirs.cycles().wrapping_sub(self.offset)
    }

    /// Reset both chips as a low level on RESET does. Microchip's cycle
    /// counter starts again, while ours goes on.
    fn external_reset(&mut self) {
        assert_eq!(self.ours.reset(Reset::External), Ok(()));
        self.theirs.external_reset();
        self.offset = self.theirs.cycles().wrapping_sub(self.ours.cycles());
    }

    /// Run both until the program halts or `max_cycles` have passed,
    /// comparing after every step. Returns the number of steps compared.
    ///
    /// A step is one instruction or one interrupt entry. Where one side
    /// takes several cycles at once, as Microsim does in a loop that waits
    /// for an interrupt, the other side catches up before they are
    /// compared.
    fn compare(&mut self, max_cycles: u64) -> u64 {
        let name = self.name.clone();
        let mut steps = 0;
        let mut before = self.ours(true);
        loop {
            let io = self.io_every_step;
            let (ours, theirs) = (self.ours(io), self.theirs(io));
            assert!(
                ours == theirs,
                "{name}: step {steps} disagrees\nbefore:    {before:02x?}\nmicrosim:  {ours:02x?}\nmicrochip: {theirs:02x?}"
            );
            let opcode = self.ours.mem.flash_word(ours.pc).unwrap();
            let interrupts_on = ours.sreg & 0x80 != 0;
            if (opcode == HALT && !interrupts_on) || ours.cycle >= max_cycles {
                let (ours, theirs) = (self.ours_at(true, true), self.theirs_at(true, true));
                assert_eq!(ours.io, theirs.io, "{name}: I/O registers differ at the end");
                break;
            }
            before = ours;
            self.apply_stimuli();
            if let Err(fault) = self.ours.step() {
                panic!("{name}: step {steps}: Microsim faulted: {fault}");
            }
            if let Some(stimulus) = self.stimuli.front() {
                // No instruction and no interrupt entry is this long.
                assert!(
                    self.ours.cycles() <= stimulus.cycle.max(before.cycle) + 8,
                    "{name}: Microsim skipped from cycle {} to {}, past a stimulus at {}",
                    before.cycle,
                    self.ours.cycles(),
                    stimulus.cycle,
                );
            }
            for _ in 0..1_000_000 {
                if self.their_cycle() < self.ours.cycles() {
                    self.theirs.step();
                } else if self.ours.cycles() < self.their_cycle() {
                    if let Err(fault) = self.ours.step() {
                        panic!("{name}: step {steps}: Microsim faulted: {fault}");
                    }
                } else {
                    break;
                }
            }
            steps += 1;
        }
        for addr in RAM {
            let ours = self.ours.mem.peek(addr).unwrap();
            let theirs = self.theirs.peek(Space::Data, addr.into());
            assert_eq!(ours, theirs, "{name}: SRAM differs at {addr:#06x} after {steps} steps");
        }
        for (addr, &ours) in self.ours.eeprom().contents().iter().enumerate() {
            let theirs = self.theirs.peek(Space::Eeprom, addr as u32);
            assert_eq!(ours, theirs, "{name}: EEPROM differs at {addr:#05x} after {steps} steps");
        }
        steps
    }
}

/// Where avr-gcc links the `.eeprom` section.
const EEPROM_IN_ELF: u32 = 0x81_0000;

fn load(ours: &mut Standalone, theirs: &mut Model, segments: &[Segment]) {
    ours.load(segments).unwrap();
    for segment in segments {
        match segment.addr.checked_sub(EEPROM_IN_ELF) {
            Some(start) => {
                for (addr, &byte) in (start..).zip(&segment.data) {
                    theirs.poke(Space::Eeprom, addr, byte);
                }
            }
            None => theirs.load_flash(segment.addr, &segment.data),
        }
    }
}

#[test]
fn every_instruction_form_runs_as_in_microchips_core() {
    assert!(Pair::elf("instr.elf").compare(u64::MAX) > 150);
}

/// Compiled C that uses no peripheral, so the I/O registers are compared
/// only at the end.
fn arith(name: &str) -> u64 {
    let mut pair = Pair::elf(name);
    pair.io_every_step = false;
    pair.compare(u64::MAX)
}

#[test]
#[ignore = "slow: about half a minute"]
fn the_unoptimised_arithmetic_program_runs_as_in_microchips_core() {
    assert!(arith("arith-O0.elf") > 1_000_000);
}

#[test]
#[ignore = "slow: about half a minute"]
fn the_arithmetic_program_optimised_for_size_runs_as_in_microchips_core() {
    assert!(arith("arith-Os.elf") > 1_000_000);
}

#[test]
#[ignore = "slow: about half a minute"]
fn the_arithmetic_program_optimised_for_speed_runs_as_in_microchips_core() {
    assert!(arith("arith-O2.elf") > 1_000_000);
}

/// Timer0's three interrupts at clk/1, from a busy loop and in CTC mode.
#[test]
fn timer_interrupts_arrive_as_in_microchips_core() {
    assert!(Pair::elf("timer.elf").compare(u64::MAX) > 1000);
}

/// Stimuli from changes of single pins: `(cycle, pin, high)`, with pins
/// named like `"PD2"`. Changes at the same cycle on one port become one
/// stimulus.
fn stimuli(changes: &[(u64, &str, bool)]) -> Vec<Stimulus> {
    let mut changes = changes.to_vec();
    changes.sort_by_key(|&(cycle, ..)| cycle);
    let mut levels = [0u8; 3];
    let mut stimuli: Vec<Stimulus> = Vec::new();
    for (cycle, pin, high) in changes {
        let port = pin.chars().nth(1).unwrap();
        let bit: u8 = pin[2..].parse().unwrap();
        let level = &mut levels[(port as u8 - b'B') as usize];
        *level = if high { *level | 1 << bit } else { *level & !(1 << bit) };
        match stimuli.last_mut() {
            Some(last) if (last.cycle, last.port) == (cycle, port) => last.value = *level,
            _ => stimuli.push(Stimulus { cycle, port, value: *level }),
        }
    }
    stimuli
}

/// The external and pin change interrupts, with pins changing from outside
/// (`exint.S`): every sense mode of INT0 and INT1, a change in each group
/// of pin change interrupts, pulses of one cycle, changes on several pins
/// at once, an edge from before a change of mode showing in INTF0, and a
/// mask cleared while changes are on their way.
#[test]
fn external_interrupts_arrive_as_in_microchips_core() {
    let mut changes = Vec::new();
    let mut toggle = |pin: &'static str, from: u64, to: u64, every: u64| {
        for (n, cycle) in (from..to).step_by(every as usize).enumerate() {
            changes.push((cycle, pin, n % 2 == 0));
        }
    };
    // Phase 1: INT0 on any change, INT1 falling, the pin changes.
    toggle("PD3", 0, 1400, 101);
    toggle("PD2", 30, 1390, 37);
    toggle("PD4", 40, 1400, 53);
    toggle("PB0", 50, 1400, 61);
    toggle("PC1", 60, 1400, 79);
    // Pulses of one cycle, and changes on every pin at once.
    changes.extend([
        (700, "PD2", true),
        (701, "PD2", false),
        (900, "PD4", true),
        (901, "PD4", false),
    ]);
    for pin in ["PD2", "PD3", "PD4", "PB0", "PC1"] {
        changes.push((1000, pin, true));
        changes.push((1100, pin, false));
    }
    changes.push((1450, "PD2", false));
    changes.push((1500, "PB1", true));
    // Phase 2: INT0 on a low level, held, then pulses.
    changes.extend([(1700, "PD2", true), (1800, "PD2", false), (1850, "PD2", true)]);
    changes.extend([(1900, "PD2", false), (1901, "PD2", true)]);
    // Phase 3: INT0 off while PD2 falls and rises.
    changes.push((2100, "PB1", false));
    changes.extend([(2150, "PD2", false), (2200, "PD2", true)]);
    // Phase 4: INT0 to rising.
    changes.push((2300, "PB1", true));
    // Phase 5: PCMSK2 cleared while PD4 changes.
    changes.push((2500, "PB1", false));
    toggle_after(&mut changes, "PD4", 2495, 2520, 3);
    changes.push((2700, "PB1", true));

    let mut pair = Pair::elf("exint.elf").with_stimuli(&stimuli(&changes));
    assert!(pair.compare(u64::MAX) > 500);
    let r = pair.ours.cpu.r;
    for (count, name) in [(2, "INT0"), (3, "INT1"), (4, "PCINT0"), (5, "PCINT1"), (6, "PCINT2")] {
        assert!(r[count] > 3, "{name} taken {} times", r[count]);
    }
    assert_eq!(r[20] & 1, 1, "INTF0 shows the rise from before the switch to rising");
}

/// EEPROM reads by SBI and by OUT, EEAR, EECR and EEDR read back, and the
/// EEPROM Ready interrupt, with the contents from the ELF file.
#[test]
fn eeprom_reads_go_as_in_microchips_core() {
    let mut pair = Pair::elf("eeprom.elf");
    assert!(pair.compare(u64::MAX) > 50);
    let r = pair.ours.cpu.r;
    assert_eq!(r[2..8], [0x11, 0x33, 0x5A, 0xA5, 0x00, 0x22], "the bytes read");
    assert_eq!(r[8..13], [0x01, 0xFF, 0x30, 0x00, 0x22], "EEARH, EEARL, EECR, EECR, EEDR");
    assert_eq!(r[21], 0x5A, "the read with EEPROM Ready interrupts");
    assert!(r[20] > 3, "EEPROM Ready taken {} times", r[20]);
}

/// EEPROM writes: how long EEMPE stays set and lets EEPE start one, the halt of
/// the CPU, and what the registers take meanwhile. The comparison ends while
/// the last write is under way, as Microchip's core has a programming time of
/// its own, which is the same in every mode. It also changes the byte at the
/// start, so the write is of what the byte holds.
#[test]
fn eeprom_writes_go_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            ldi r16, 0
            out EEARH, r16
            ldi r16, 5
            out EEARL, r16
            ldi r16, 0x5A
            out EEDR, r16
            ldi r17, 1 << EEMPE
            ldi r18, 1 << EEPE
            ldi r19, (1 << EEMPE) | (1 << EEPE)
            ldi r20, 0
            out EECR, r17           ; EEMPE clears itself
            nop
            nop
            nop
            nop
            in r5, EECR
            out EECR, r17
            nop
            nop
            nop
            in r6, EECR
            out EECR, r18           ; too late
            nop
            out EECR, r19           ; no EEMPE along with EEPE
            out EECR, r19
            nop
            out EECR, r17
            out EECR, r20           ; EEMPE cleared
            out EECR, r18
            nop
            out EECR, r17
            nop
            nop
            nop
            out EECR, r18           ; the last cycle
            nop
            nop
            out EEARL, r18          ; EEAR and EEPM stay, and SPMCSR but SPMIE
            in r2, EEARL
            ldi r16, 1 << EEPM0
            out EECR, r16
            ldi r16, 0x83
            out SPMCSR, r16
            in r3, SPMCSR
            in r4, EECR
        done:
            rjmp done
            .section .eeprom, \"aw\"
            .byte 0, 0, 0, 0, 0, 0x5A
        "
    );
    let mut pair = Pair::from_elf("eeprom_writes", elf);
    pair.compare(u64::MAX);
    assert_eq!(pair.ours.cpu.r[2..7], [0x05, 0x80, 0x02, 0x00, 0x04]);
}

/// Moving the interrupt vectors, with the EEPROM Ready interrupt requested all
/// along: how long a write of IVCE or IVSEL holds it, which vector it finds,
/// and which writes change IVSEL.
#[test]
#[expect(clippy::too_many_lines, reason = "one program, whose cases follow each other")]
fn the_interrupt_vectors_move_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            jmp main
            .org 0x58               ; EE_READY
            jmp application
            .org 0x100              ; the boot loader section's vector jumps here
        boot:
            ldi r21, 2
            rjmp handler
        application:
            ldi r21, 1
        handler:
            cbi EECR, EERIE
            st X+, r20
            st X+, r21
            in r22, MCUCR
            st X+, r22
            reti
        .macro request              ; the interrupt comes after the next instruction
            clr r20
            sbi EECR, EERIE
            sei
        .endm
        .macro count
            inc r20
            inc r20
            inc r20
            inc r20
            inc r20
            inc r20
            cli
        .endm
        main:
            ldi r26, 0x00
            ldi r27, 0x02
            ldi r17, 1 << IVCE
            ldi r18, 1 << IVSEL
            ldi r19, 0
            ldi r23, (1 << IVCE) | (1 << IVSEL)
            request
            out MCUCR, r17          ; IVCE alone
            count
            request
            out MCUCR, r18          ; no IVCE: nothing changes
            count
            request
            out MCUCR, r17
            out MCUCR, r18          ; to the boot loader section
            count
            request
            out MCUCR, r19          ; no IVCE
            count
            request
            sts MCUCR + 0x20, r17
            nop
            nop
            nop
            out MCUCR, r19          ; the fourth cycle
            count
            request
            out MCUCR, r17
            nop
            nop
            nop
            nop
            out MCUCR, r18          ; too late
            count
            request
            out MCUCR, r23          ; IVCE along with IVSEL
            count
            out MCUCR, r17
            nop
            nop
            nop
            in r5, MCUCR
            out MCUCR, r17
            nop
            nop
            nop
            nop
            in r6, MCUCR
        done:
            rjmp done
        "
    );
    let vector = avr_asm!(mcu = "atmega168p", "jmp 0x100");
    let [elf, vector] = [elf, vector].map(|elf| parse_elf(elf, EM_AVR).unwrap());
    let mut pair = Pair::new("vectors", |ours, theirs| {
        load(ours, theirs, &elf);
        // The boot loader section starts at word 0x1C00, as shipped.
        let boot = 2 * 0x1C00 + 0x58;
        ours.mem.load_flash(boot, &vector[0].data).unwrap();
        theirs.load_flash(boot, &vector[0].data);
    });
    pair.compare(u64::MAX);
    let seen: Vec<_> = (0x200..0x215).map(|addr| pair.ours.mem.peek(addr).unwrap()).collect();
    // The instructions that count before the interrupt, the vector, 1 in the
    // application section and 2 in the boot loader section, and MCUCR.
    let expected = [[5, 1, 0], [0, 1, 0], [1, 2, 2], [0, 2, 2], [1, 1, 0], [0, 1, 0], [5, 1, 0]];
    assert_eq!(seen, expected.concat());
    assert_eq!(pair.ours.cpu.r[5..7], [1, 0], "IVCE in its fourth cycle, and after");
}

/// BODSE clears itself four cycles after it is set along with BODS, or as a
/// zero is written, and BODS is set only within them.
#[test]
fn bodse_clears_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            ldi r16, 0
            ldi r17, (1 << BODS) | (1 << BODSE)
            ldi r18, 1 << BODS
            out MCUCR, r18          ; no BODSE
            nop
            out MCUCR, r17
            in r2, MCUCR
            nop
            nop
            nop
            out MCUCR, r18          ; too late
            in r3, MCUCR
            out MCUCR, r17
            out MCUCR, r16          ; ends the sequence
            out MCUCR, r18
            in r4, MCUCR
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("bodse", elf);
    pair.compare(u64::MAX);
    assert_eq!(pair.ours.cpu.r[2..5], [0x20, 0, 0]);
}

/// BODS "is automatically cleared after three clock cycles" (DS40002061B
/// section 10.11.2), and the model has it so. Microchip's core has four.
#[test]
fn known_disagreement_bods_stays_set_a_cycle_longer() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            ldi r17, (1 << BODS) | (1 << BODSE)
            ldi r18, 1 << BODS
            out MCUCR, r17
            nop
            nop
            nop
            out MCUCR, r18          ; the last cycle
            nop
            nop
            in r2, MCUCR
            in r3, MCUCR
            in r4, MCUCR
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("bods", elf);
    let (ours, theirs) = run_apart_to(&mut pair, label(elf, "done"), 1000);
    assert!(ours.is_some() && ours == theirs);
    assert_eq!(pair.ours.cpu.r[2..5], [0x40, 0, 0]);
    assert_eq!(pair.theirs.registers()[2..5], [0x40, 0x40, 0]);
}

/// WDTCSR takes its writes, by the timed sequence and without, and WDCE
/// clears itself as in Microchip's core. The watchdog is stopped or restarted
/// before it times out: that core's oscillator has a rate of its own.
#[test]
fn the_watchdogs_settings_change_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
        .macro sequence value, gap
            ldi r16, (1 << WDCE) | (1 << WDE)
            ldi r17, \\value
            sts WDTCSR, r16
            .rept \\gap
            nop
            .endr
            sts WDTCSR, r17
            lds r18, WDTCSR
            nop
            nop
            nop
        .endm
        .macro plain value
            ldi r17, \\value
            sts WDTCSR, r17
            lds r18, WDTCSR
        .endm
            sequence 0x40, 0        ; the interrupt mode
            sequence 0x43, 1        ; with another time-out
            sequence 0x61, 2        ; in the last cycle
            wdr
            plain 0x47              ; the time-out stays
            plain 0x48              ; WDE is set
            plain 0x40              ; and stays
            plain 0x10              ; WDCE alone is not set
            plain 0x07
            sequence 0x21, 3        ; too late
            sequence 0x21, 0        ; 8 s, with WDIE and WDE clear
            plain 0x08
            sequence 0x00, 2
        done:
            rjmp done
        "
    );
    Pair::from_elf("watchdog_settings", elf).compare(u64::MAX);
}

fn toggle_after(
    changes: &mut Vec<(u64, &'static str, bool)>,
    pin: &'static str,
    from: u64,
    to: u64,
    every: u64,
) {
    for (n, cycle) in (from..to).step_by(every as usize).enumerate() {
        changes.push((cycle, pin, n % 2 == 0));
    }
}

/// Timer0 at clk/1, read three times. With OCR0A and OCR0B at 0, the first
/// count raises no compare flag: reset blocks that match.
#[test]
fn timer0_starts_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            ldi r16, 1
            out TCCR0B, r16
            in r20, TCNT0
            in r21, TCNT0
            nop
            nop
            nop
            in r22, TCNT0
            cli
        done:
            rjmp done
        "
    );
    Pair::from_elf("timer0_starts", elf).compare(u64::MAX);
}

/// An external reset sets every I/O register to its initial value, sets
/// EXTRF in MCUSR, and starts the program again from the reset vector
/// (DS40002061B sections 11.1 and 11.9.1). SRAM and r0 to r31 keep what
/// they hold. The firmware writes registers of each peripheral first, and
/// keeps MCUSR in SRAM each time it starts.
#[test]
fn an_external_reset_goes_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            in r17, MCUSR
            sbrc r17, EXTRF
            rjmp again
            ldi r16, 0xFF
            out DDRB, r16
            out DDRD, r16
            ldi r16, 0xA5
            out PORTB, r16
            out PORTC, r16
            out GPIOR0, r16
            out GPIOR1, r16
            out GPIOR2, r16
            out OCR0A, r16
            sts UBRR0L, r16
            ldi r16, 1
            out TCCR0B, r16     ; clk/1
            ldi r16, 2
            out TCCR0A, r16     ; CTC
            ldi r16, 0x0F
            sts EICRA, r16
            ldi r16, 0x03
            out EIMSK, r16
            sts PCICR, r16
            sts PCMSK0, r16
            sts TIMSK0, r16
            ldi r16, 1 << TXEN0
            sts UCSR0B, r16
            ldi r16, 1 << SE
            out SMCR, r16
            ldi r16, 1 << CLKPCE
            sts CLKPR, r16
            ldi r16, 1
            sts CLKPR, r16      ; clk/2
            out MCUSR, r1
            sts 0x0100, r17
            ldi r18, 0x5A
        first:
            rjmp first
        again:
            sts 0x0101, r17
        done:
            rjmp done
        "
    );
    // PORTC's pull-ups raise PINC, and after the reset every pin floats.
    let mut pair = Pair::from_elf("an_external_reset", elf);
    pair.pinx = false;
    pair.compare(u64::MAX);
    pair.external_reset();
    pair.compare(u64::MAX);
    let ours = &mut pair.ours;
    assert_eq!((ours.mem.peek(0x0100), ours.mem.peek(0x0101)), (Some(0b01), Some(0b10)));
    assert_eq!(ours.cpu.r[18], 0x5A);
}

/// Stopping and restarting the timer does not block a compare match, as
/// reset does: with OCR0A set to the stopped count, the first count after
/// the restart raises OCF0A.
#[test]
fn timer0_restarted_at_the_compare_value_counts_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            ldi r16, 1
            out TCCR0B, r16     ; clk/1
            .rept 5
            nop
            .endr
            out TCCR0B, r1      ; stop
            in r17, TCNT0
            out OCR0A, r17
            ldi r18, 7
            out TIFR0, r18
            out TCCR0B, r16
            nop
            nop
            nop
            in r19, TIFR0
            cli
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("timer0_restarted_at_the_compare_value", elf);
    pair.compare(u64::MAX);
    assert_eq!(pair.ours.cpu.r[19] & 0x02, 0x02, "OCF0A");
}

/// The word address of the label `name` in the program of an ELF file.
fn label(elf: &[u8], name: &str) -> u32 {
    // Symbols in flash have byte addresses, and the program counter counts
    // words.
    elf_symbol(elf, EM_AVR, name).unwrap() / 2
}

/// Runs both sides apart, without comparing them, until each reaches the
/// word address `pc` or has run `max_cycles`. Returns the cycle at which
/// each got there.
fn run_apart_to(pair: &mut Pair, pc: u32, max_cycles: u64) -> (Option<u64>, Option<u64>) {
    while pair.ours.cpu.pc != pc && pair.ours.cycles() < max_cycles {
        pair.ours.step().unwrap();
    }
    while pair.theirs.pc() != pc && pair.their_cycle() < max_cycles {
        pair.theirs.step();
    }
    let ours = (pair.ours.cpu.pc == pc).then(|| pair.ours.cycles());
    let theirs = (pair.theirs.pc() == pc).then(|| pair.their_cycle());
    (ours, theirs)
}

/// A known disagreement, where the datasheet sides with Microsim.
///
/// DS40002061B section 17.2: "The prescaler is free running, i.e., operates
/// independently of the Clock Select logic of the Timer/Counter", so the
/// first count after the timer is enabled comes "from 1 to N+1 system clock
/// cycles" later. In Microchip's core it always comes N cycles after the
/// timer is enabled, as if the prescaler restarted then. In Microsim it
/// comes at the next multiple of N since reset.
///
/// This pins both down, so that a change on either side shows. Firmware
/// compared step by step either uses clk/1, or starts a prescaled timer at
/// a multiple of the division.
#[test]
fn known_disagreement_the_prescaler_restarts_with_the_timer() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            ldi r16, 2
            out TCCR0B, r16     ; clk/8, written in cycle 1
            .irp d, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
            in r\\d, TCNT0      ; in cycles 2 to 17
            .endr
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("prescaler", elf);
    run_apart_to(&mut pair, label(elf, "done"), 100);
    let first = |r: &[u8]| r[..16].iter().position(|&count| count != 0).map(|d| d + 2);
    let (ours, theirs) = (first(&pair.ours.cpu.r), first(&pair.theirs.registers()));
    assert_eq!((ours, theirs), (Some(8), Some(10)), "cycle of the first read to see a count");
}

/// A known disagreement, where hardware sides with Microsim.
///
/// DS40002061B section 7.7.1: "If an interrupt occurs when the MCU is in
/// sleep mode, the interrupt execution response time is increased by four
/// clock cycles", "in addition to the start-up time from the selected sleep
/// mode". Idle mode has none. Awake, both sides reach the vector four
/// cycles after the edge that raises the flag, at the soonest. Asleep in
/// idle mode, Microsim takes five cycles more, as an Elegoo Mega 2560 does
/// with its ATmega2560 (`Cpu::perform` in `avr/src/mega.rs`), and
/// Microchip's core six.
///
/// Firmware compared step by step does not sleep with interrupts enabled.
#[test]
fn known_disagreement_waking_from_idle_takes_a_cycle_more() {
    // Two programs, alike but for `sleep`, or a `nop` in its place.
    let awake = avr_asm!(
        mcu = "atmega168p",
        "
            rjmp main
            .org 2 * 0x1C       ; Timer0 compare match A
        compare_a:
            rjmp compare_a
            .org 2 * 0x20
        main:
            ldi r16, 1
            out SMCR, r16       ; idle
            ldi r16, 40
            out OCR0A, r16
            ldi r16, 2
            sts TIMSK0, r16     ; OCIE0A
            ldi r16, 1
            out TCCR0B, r16     ; clk/1
            sei
            nop
            .rept 64
            nop
            .endr
        "
    );
    let asleep = avr_asm!(
        mcu = "atmega168p",
        "
            rjmp main
            .org 2 * 0x1C       ; Timer0 compare match A
        compare_a:
            rjmp compare_a
            .org 2 * 0x20
        main:
            ldi r16, 1
            out SMCR, r16       ; idle
            ldi r16, 40
            out OCR0A, r16
            ldi r16, 2
            sts TIMSK0, r16     ; OCIE0A
            ldi r16, 1
            out TCCR0B, r16     ; clk/1
            sei
            sleep
            .rept 64
            nop
            .endr
        "
    );
    let vector_reached = |elf| {
        let mut pair = Pair::from_elf("asleep", elf);
        run_apart_to(&mut pair, label(elf, "compare_a"), 1000)
    };
    let (awake, asleep) = (vector_reached(awake), vector_reached(asleep));
    assert_eq!(awake.0, awake.1, "awake, both reach the vector at the same cycle");
    let more = |asleep: Option<u64>, awake: Option<u64>| Some(asleep? - awake?);
    assert_eq!(
        (more(asleep.0, awake.0), more(asleep.1, awake.1)),
        (Some(5), Some(6)),
        "cycles more asleep"
    );
}

/// Timer/Counter1 (DS40002061B chapter 16): TCNT1 read through TEMP, the
/// compare and overflow interrupts in normal mode, and CTC mode with TOP
/// from OCR1A and from ICR1, where ICF1 marks TOP, all at clk/1.
///
/// Not at a prescaled clock: Microchip's core counts N cycles after each
/// timer is started, where DS40002061B section 17.2 has one prescaler that
/// runs freely from reset for Timer/Counter0 and 1, so that the first count
/// comes 1 to N + 1 cycles after the start. The models follow the
/// datasheet.
///
/// Not the input capture from ICP1: Microchip's core raises ICF1 a cycle
/// after a value poked into PINB, where DS40002061B section 16.6.1 has the
/// pin sampled as T1 is, which section 17.3 has taking 2.5 to 3.5 cycles.
/// The core has no pins, so the poke may not go through the synchroniser
/// as a pin would. The model follows the datasheet, and its own tests
/// check that.
#[test]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn timer1_runs_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            jmp main
            .org TIMER1_CAPT_vect_num * 4
            rjmp capt
            .org TIMER1_COMPA_vect_num * 4
            rjmp compa
            .org TIMER1_COMPB_vect_num * 4
            rjmp compb
            .org TIMER1_OVF_vect_num * 4
            rjmp ovf
            .org _VECTORS_SIZE
        capt:
            inc r5
            lds r6, ICR1L
            lds r7, ICR1H
            reti
        compa:
            inc r2
            reti
        compb:
            inc r3
            reti
        ovf:
            inc r4
            reti
        wait:
            ldi r24, 0x80
            ldi r25, 0
        1:
            sbiw r24, 1
            brne 1b
            ret
        main:
            ; Normal mode at clk/1: TCNT1, then the compare and overflow
            ; interrupts.
            ldi r16, 1 << CS10
            sts TCCR1B, r16
            in r20, TCNT0
            lds r21, TCNT1H
            lds r22, TCNT1L
            lds r23, TCNT1H
            ldi r16, 0x00
            sts OCR1AH, r16
            ldi r16, 0x40
            sts OCR1AL, r16
            ldi r16, 0x01
            sts OCR1BH, r16
            ldi r16, 0x80
            sts OCR1BL, r16
            ldi r16, (1 << OCIE1A) | (1 << OCIE1B) | (1 << TOIE1)
            sts TIMSK1, r16
            sei
            rcall wait
            cli
            ldi r16, 0xFF
            sts TCNT1H, r16
            ldi r16, 0xF0
            sts TCNT1L, r16
            sei
            rcall wait
            ; CTC mode with TOP from OCR1A.
            cli
            sts TCNT1H, r1
            sts TCNT1L, r1
            ldi r16, 0x00
            sts OCR1AH, r16
            ldi r16, 0x20
            sts OCR1AL, r16
            ldi r16, (1 << WGM12) | (1 << CS10)
            sts TCCR1B, r16
            sei
            rcall wait
            ; CTC mode with TOP from ICR1, at clk/1, and its ICF1.
            cli
            sts TCNT1H, r1
            sts TCNT1L, r1
            ldi r16, (1 << WGM13) | (1 << WGM12) | (1 << CS10)
            sts TCCR1B, r16
            ldi r16, 0x00
            sts ICR1H, r16
            ldi r16, 0x30
            sts ICR1L, r16
            ldi r16, 1 << ICIE1
            sts TIMSK1, r16
            sei
            rcall wait
            cli
            in r8, TIFR1
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("timer1", elf);
    assert!(pair.compare(u64::MAX) > 500);
    let r = pair.ours.cpu.r;
    for (count, name) in [(2, "COMPA"), (3, "COMPB"), (4, "OVF"), (5, "CAPT")] {
        assert!(r[count] > 0, "{name} taken {} times", r[count]);
    }
}

/// Timer/Counter1's compare output OC1A on PB1 (DS40002061B section 16.8),
/// toggled by its compare matches in CTC mode at clk/1 and by a forced
/// compare, read back through PINB in every cycle.
///
/// The I/O registers are compared at the end only. Microchip's core shows
/// a pin's new level in PINB as the instruction that drives it ends, where
/// DS40002061B section 14.2.4 has it pass the input synchroniser first.
/// The reads by IN agree.
#[test]
fn oc1a_toggles_pb1_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            ldi r16, 1 << COM1A0
            sts TCCR1A, r16
            ldi r16, 1 << FOC1A
            sts TCCR1C, r16         ; OC1A high
            sbi DDRB, 1
            ldi r16, 0
            sts OCR1AH, r16
            ldi r16, 2
            sts OCR1AL, r16
            ldi r16, (1 << WGM12) | (1 << CS10)
            sts TCCR1B, r16
            in r20, PINB
            in r21, PINB
            in r22, PINB
            in r23, PINB
            in r24, PINB
            in r25, PINB
            in r26, PINB
            in r27, PINB
            ldi r16, 1 << FOC1A
            sts TCCR1C, r16
            in r28, PINB
            in r29, PINB
            in r30, PINB
            in r31, PINB
            in r20, TIFR1
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("oc1a", elf);
    pair.io_every_step = false;
    pair.compare(u64::MAX);
    let r = pair.ours.cpu.r;
    let pb1: Vec<u8> = r[21..32].iter().map(|pinb| pinb >> 1 & 1).collect();
    assert!(pb1.contains(&0) && pb1.contains(&1), "PB1 does not toggle: {pb1:?}");
}

/// Timer/Counter1's PWM modes (DS40002061B section 16.9): fast PWM with
/// TOP from ICR1, phase correct with TOP from ICR1, phase and frequency
/// correct with TOP from OCR1A, and the fixed 8-bit modes, with OC1A and
/// OC1B on PB1 and PB2, the flags, the count and the buffered OCR1x
/// sampled into registers as the counter runs at clk/1.
///
/// The I/O registers are compared at the end only, as for
/// `oc1a_toggles_pb1_as_in_microchips_core`.
#[test]
#[expect(clippy::too_many_lines, reason = "the test's program is inline")]
fn timer1_pwm_runs_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
            jmp main
            .org _VECTORS_SIZE, 0xff
        ; Sample PINB, TIFR1, clearing it, and TCNT1, 0x40 times.
        sample:
            ldi r24, 0x40
        1:
            in r20, PINB
            in r21, TIFR1
            out TIFR1, r21
            lds r22, TCNT1L
            lds r23, TCNT1H
            dec r24
            brne 1b
            ret
        ; Stop the timer and clear its count.
        stop:
            sts TCCR1B, r1
            sts TCNT1H, r1
            sts TCNT1L, r1
            ldi r16, 0x27
            out TIFR1, r16
            ret
        main:
            ldi r16, 0b110
            out DDRB, r16
            ; Fast PWM, TOP from ICR1 = 0x12, OC1A non-inverting at 5, and
            ; OC1B inverting at TOP.
            ldi r16, (1 << COM1A1) | (1 << COM1B1) | (1 << COM1B0) | (1 << WGM11)
            sts TCCR1A, r16
            ldi r16, (1 << WGM13) | (1 << WGM12)
            sts TCCR1B, r16
            sts ICR1H, r1
            ldi r16, 0x12
            sts ICR1L, r16
            sts OCR1BH, r1
            sts OCR1BL, r16
            sts OCR1AH, r1
            ldi r16, 5
            sts OCR1AL, r16
            ldi r16, (1 << WGM13) | (1 << WGM12) | (1 << CS10)
            sts TCCR1B, r16
            rcall sample
            ; A new OCR1A waits in its buffer for BOTTOM.
            ldi r16, 9
            sts OCR1AL, r16
            lds r25, OCR1AL
            rcall sample
            rcall stop
            ; Phase correct, TOP from ICR1 = 0x10, OC1A non-inverting at 4,
            ; OC1B non-inverting at BOTTOM.
            ldi r16, (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11)
            sts TCCR1A, r16
            ldi r16, 1 << WGM13
            sts TCCR1B, r16
            ldi r16, 0x10
            sts ICR1L, r16
            ldi r16, 4
            sts OCR1AL, r16
            sts OCR1BL, r1
            ldi r16, (1 << WGM13) | (1 << CS10)
            sts TCCR1B, r16
            rcall sample
            ldi r16, 7
            sts OCR1AL, r16
            rcall sample
            rcall stop
            ; Phase and frequency correct, TOP from OCR1A = 0x11, OC1A
            ; toggling, OC1B inverting at 6.
            ldi r16, (1 << COM1A0) | (1 << COM1B1) | (1 << COM1B0) | (1 << WGM10)
            sts TCCR1A, r16
            ldi r16, 0x11
            sts OCR1AL, r16
            ldi r16, 6
            sts OCR1BL, r16
            ldi r16, (1 << WGM13) | (1 << CS10)
            sts TCCR1B, r16
            rcall sample
            rcall stop
            ; Fast PWM, 8-bit, where an OCR1A write is masked to 8 bits.
            ldi r16, (1 << COM1A1) | (1 << WGM10)
            sts TCCR1A, r16
            ldi r16, 0x12
            sts OCR1AH, r16
            ldi r16, 0x80
            sts OCR1AL, r16
            lds r26, OCR1AL
            lds r27, OCR1AH
            ldi r16, (1 << WGM12) | (1 << CS10)
            sts TCCR1B, r16
            rcall sample
            rcall stop
            ; Phase correct, 8-bit, OC1A at 0x40.
            ldi r16, (1 << COM1A1) | (1 << WGM10)
            sts TCCR1A, r16
            ldi r16, 0x40
            sts OCR1AL, r16
            ldi r16, 1 << CS10
            sts TCCR1B, r16
            rcall sample
            rcall sample
            rcall sample
            rcall sample
            rcall sample
            rcall sample
            rcall stop
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("timer1 pwm", elf);
    pair.io_every_step = false;
    assert!(pair.compare(u64::MAX) > 2000);
    let r = pair.ours.cpu.r;
    assert_eq!((r[25], r[26], r[27]), (9, 0x80, 0));
}

/// Each of Timer/Counter0 and 1 stands while its bit in PRR is set, and then
/// counts at the edges of the prescaler they share, which has run on.
///
/// Microchip's core has the registers of a stopped timer read as they were
/// left and ignores writes to them, where the model faults. It keeps the
/// reserved bit 4 of PRR too, which "will always read as zero" (DS40002061B
/// section 10.11.3).
#[test]
fn stopped_timers_go_on_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
        .macro stop bit, cycles
            ldi r16, 1 << \\bit
            sts PRR, r16
            lds r2, PRR
            .rept \\cycles
            nop
            .endr
            sts PRR, r17
            .rept 30
            nop
            .endr
        .endm
            ldi r17, 0
            ldi r18, 1 << CS01      ; clk/8
            .rept 5                 ; to the prescaler's edge, where that core
            nop                     ; restarts it with the timer
            .endr
            out TCCR0B, r18
            sts TCCR1B, r18
            stop PRTIM0, 43
            stop PRTIM1, 38
            stop PRTIM0, 1
            ldi r18, 1 << CS00      ; clk/1
            out TCCR0B, r18
            stop PRTIM0, 10
            stop PRTIM1, 5
            lds r3, TCNT1L
            ldi r16, 0xEF
            sts PRR, r16
            lds r4, PRR
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("power", elf);
    pair.compare(u64::MAX);
    assert_eq!(pair.ours.cpu.r[4], 0xEF);
}

/// GTCCR halts Timer/Counter0 and 1 with TSM, also at clk/1, and starts their
/// prescaler again (DS40002061B section 17.4.1). TSM alone halts neither.
#[test]
fn the_timers_are_halted_and_started_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
        .macro wait cycles
            .rept \\cycles
            nop
            .endr
        .endm
            ldi r17, 0
            ldi r18, 0x81           ; TSM and PSRSYNC
            ldi r19, 0x01           ; PSRSYNC, and clk/1
            ldi r20, 0x02           ; clk/8
            ldi r21, 0x80           ; TSM
            out GTCCR, r18
            in r2, GTCCR
            out TCCR0B, r20
            sts TCCR1B, r19
            wait 30
            out GTCCR, r17          ; both start
            wait 29
            out GTCCR, r19          ; the prescaler starts again
            in r3, GTCCR
            wait 30
            out GTCCR, r21          ; TSM alone
            in r4, GTCCR
            wait 30
            out GTCCR, r18
            wait 20
            out GTCCR, r21          ; both start
            wait 30
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("gtccr", elf);
    pair.compare(u64::MAX);
    assert_eq!([2, 3, 4].map(|r| pair.ours.cpu.r[r]), [0x81, 0, 0x80]);
}

/// TOV0 triggers the ADC (DS40002061B sections 24.3 and 24.4) while it is
/// enabled: ADSC and ADIF read the same in every cycle, from the overflow to
/// the end of the conversion and as the next overflow follows, with TOV0 left
/// set and then cleared. Where setting ADATE or changing ADTS meets a flag that
/// is set, the model follows figure 24-2 and Microchip's core does not, so that
/// is left out.
#[test]
fn a_timer_triggers_the_adc_as_in_microchips_core() {
    let elf = avr_asm!(
        mcu = "atmega168p",
        "
        .macro look count
            .rept \\count
            lds r24, ADCSRA
            .endr
        .endm
            ldi r16, 0x4F           ; AVCC, GND
            sts ADMUX, r16
            ldi r16, 0xC4           ; ADEN, ADSC, clk/16
            sts ADCSRA, r16
            look 250
            ldi r16, 0x04           ; TOV0
            sts ADCSRB, r16
            ldi r16, 0xB4           ; ADEN, ADATE, ADIF, clk/16
            sts ADCSRA, r16
            ldi r17, 1
            ldi r18, 0xF0
            out TCNT0, r18
            out TCCR0B, r17         ; clk/1
            look 200                ; the overflow after the first triggers none
            sts ADCSRA, r16         ; clears ADIF
            out TIFR0, r17
            look 200
            sts ADCSRA, r16
            out TIFR0, r17
            nop                     ; in the other cycles
            look 200
        done:
            rjmp done
        "
    );
    let mut pair = Pair::from_elf("adc trigger", elf);
    pair.compare(u64::MAX);
    assert_eq!(pair.ours.cpu.r[24], 0xE4, "the last overflow triggered a conversion");
}
