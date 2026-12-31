//! A stand-in for an octal memory, and for others that take writes in their
//! window, on the pins of OCTOSPI1.
//!
//! It is a RAM, like a PSRAM: a write needs no command before it. What goes
//! over its lines and when is as RM0456 rev 7 figures 147 to 157 have it.

use std::ops::{Deref, DerefMut};
use std::sync::{Arc, Mutex};

use microsim_core::sim::{TaskCx, first};

use super::*;

/// How a memory has its commands.
#[derive(Clone, Copy, Debug)]
pub struct Kind {
    /// The lines of the instruction, the address and the data.
    pub lines: [usize; 3],
    /// Those of them that are at double transfer rate.
    pub doubles: [bool; 3],
    /// The bytes of the instruction and the address.
    pub bytes: [usize; 2],
    /// The dummy cycles of a read and a write.
    pub dummies: [u32; 2],
    /// The second byte of each two comes first, and a read begins with the
    /// rising edge of CLK: figures 148 and 150. Without it the first comes
    /// first, with the falling edge: figure 157.
    pub is_reversed: bool,
    /// Strobe the data of a read with DQS.
    pub strobes: bool,
    /// How long after an edge of CLK an output changes.
    pub delay: Time,
    /// How long after an edge of DQS its data change.
    pub skew: Time,
}

/// Eight lines at double transfer rate, with the bytes in their order.
pub const DOUBLE: Kind = Kind {
    lines: [8; 3],
    doubles: [true; 3],
    bytes: [2, 4],
    dummies: [6, 4],
    is_reversed: false,
    strobes: true,
    delay: Time::from_ps(2_000),
    skew: Time::ZERO,
};

/// Eight lines at single transfer rate.
pub const SINGLE: Kind = Kind { doubles: [false; 3], bytes: [1, 4], strobes: false, ..DOUBLE };

/// The instructions, of which the second byte is sent if there are two.
pub const READ: u32 = 0xEE11;
pub const WRITE: u32 = 0x12ED;

pub const SIZE: usize = 0x1_0000;

/// What the memory has seen and holds.
#[derive(Debug, Default)]
pub struct State {
    pub bytes: Vec<u8>,
    /// The commands: the instruction, the address, and how many bytes of data.
    pub commands: Vec<(u32, u32, usize)>,
}

pub struct Octal {
    pub b: Bench,
    pub kind: Kind,
    pub state: Arc<Mutex<State>>,
    pub lines: [NetId; 8],
    pub dqs: NetId,
}

impl Deref for Octal {
    type Target = Bench;

    fn deref(&self) -> &Bench {
        &self.b
    }
}

impl DerefMut for Octal {
    fn deref_mut(&mut self) -> &mut Bench {
        &mut self.b
    }
}

/// The byte of the memory at `address`, as it starts.
pub fn first_byte(address: u32) -> u8 {
    (address ^ address >> 8 ^ 0x5A) as u8
}

/// The board with a memory of `kind`, and OCTOSPI1 set up for it, with CLK at 2
/// MHz. The core executes `elf`.
///
/// IO4 to IO6 are on PC1 to PC3 and DQS on PA1, with AF10, and IO7 is on PC0
/// with AF3 (DS14216 rev 5 tables 27 and 28).
pub fn octal_of(kind: Kind, elf: &[u8]) -> Octal {
    octal_on(kind, chip(elf))
}

pub fn octal_on(kind: Kind, mcu: Standalone) -> Octal {
    let mut b = bare(mcu);
    let high = ["PC1", "PC2", "PC3", "PC0"].map(|pin| b.mcu.pad(pin).unwrap());
    let dqs = b.mcu.pad("PA1").unwrap();
    let lines: [NetId; 8] = [b.io, high].concat().try_into().unwrap();
    let bytes = (0..SIZE as u32).map(first_byte).collect();
    let state = Arc::new(Mutex::new(State { bytes, commands: Vec::new() }));
    let shared = Arc::clone(&state);
    let (ncs, clk) = (b.ncs, b.clk);
    let mut sim = b.mcu.sim.build(b.bench);
    let drivers = lines.map(|net| sim.driver_add(net, INTERNAL));
    let strobe = sim.driver_add(dqs, INTERNAL);
    sim.spawn(move |cx| async move {
        let mut memory = Memory { cx, kind, ncs, clk, lines, dqs, drivers, strobe, shared };
        memory.run().await;
    });
    b.or(AHB2ENR1, 0b111);
    let (port_a, port_c) = (GPIOA, 0x4202_0800);
    let moder = [port_a, port_c].map(|port| b.peek(port));
    b.or(port_a + 0x20, 0xA0).poke(port_a, moder[0] & !0xC | 0x8);
    b.poke(port_c + 0x20, 0xAAA3).poke(port_c, moder[1] & !0xFF | 0xAA);
    let mtyp = u32::from(kind.is_reversed);
    // 64 kbytes.
    b.set(reg::DCR1, 15 << 16 | mtyp << 24).set(reg::DCR2, 1).set(reg::CR, EN);
    Octal { b, kind, state, lines, dqs }
}

pub fn octal(kind: Kind) -> Octal {
    octal_of(kind, READER)
}

impl Octal {
    /// OCTOSPI_CCR or OCTOSPI_WCCR for a command.
    pub fn ccr(&self, reads: bool) -> u32 {
        let Kind { lines, doubles, bytes, strobes, .. } = self.kind;
        let mode = |lines: usize| lines.ilog2() + 1;
        let [instruction, address, data] = lines.map(mode);
        let bits = [IDTR, ADDTR, DDTR].into_iter().zip(doubles);
        let doubles = bits.fold(0, |all, (bit, is_set)| if is_set { all | bit } else { all });
        let sizes = (bytes[0] as u32 - 1) << 4 | (bytes[1] as u32 - 1) << 12;
        let dqse = if strobes || !reads { DQSE } else { 0 };
        instruction | address << 8 | data << 24 | sizes | doubles | dqse
    }

    pub fn instruction(&self, instruction: u32) -> u32 {
        if self.kind.bytes[0] == 1 { instruction >> 8 } else { instruction }
    }

    /// Read `count` bytes from `address` in indirect mode.
    pub fn indirect_read(&mut self, address: u32, count: usize) -> Vec<u8> {
        let (ccr, ir) = (self.ccr(true), self.instruction(READ));
        let dummies = self.kind.dummies[0];
        self.mode(INDIRECT_READ).set(reg::DLR, count as u32 - 1);
        self.format(ccr, dummies).set(reg::IR, ir).set(reg::AR, address);
        self.data_take(count)
    }

    /// Set up a write in indirect mode that only needs its data.
    pub fn write_start(&mut self, address: u32, count: usize) {
        let (ccr, ir) = (self.ccr(false), self.instruction(WRITE));
        let dummies = self.kind.dummies[1];
        self.mode(INDIRECT_WRITE).set(reg::DLR, count as u32 - 1);
        self.format(ccr, dummies).set(reg::IR, ir).set(reg::AR, address);
    }

    pub fn indirect_write(&mut self, address: u32, bytes: &[u8]) {
        self.write_start(address, bytes.len());
        for &byte in bytes {
            self.until(FTF).data_send(&[byte]);
        }
        self.complete();
    }

    /// Map the memory for reads and writes, with `bits` in OCTOSPI_CR.
    pub fn map_all(&mut self, bits: u32) -> &mut Self {
        let formats = [self.ccr(true), self.ccr(false)];
        let instructions = [READ, WRITE].map(|instruction| self.instruction(instruction));
        let dummies = self.kind.dummies;
        self.format(formats[0], dummies[0]).set(reg::IR, instructions[0]);
        self.set(reg::WCCR, formats[1]).set(reg::WTCR, dummies[1]);
        self.set(reg::WIR, instructions[1]);
        self.set(reg::CR, EN | MEMORY_MAPPED << 28 | bits);
        self
    }

    /// What the memory has at `address`.
    pub fn held(&self, address: u32, count: usize) -> Vec<u8> {
        self.state.lock().unwrap().bytes[address as usize..][..count].to_vec()
    }

    /// The commands that the memory has seen, and forget them.
    pub fn seen(&mut self) -> Vec<(u32, u32, usize)> {
        std::mem::take(&mut self.state.lock().unwrap().commands)
    }
}

/// NCS rose.
struct Ended;

struct Memory {
    cx: TaskCx,
    kind: Kind,
    ncs: NetId,
    clk: NetId,
    lines: [NetId; 8],
    dqs: NetId,
    drivers: [DriverId; 8],
    strobe: DriverId,
    shared: Arc<Mutex<State>>,
}

impl Memory {
    async fn run(&mut self) {
        loop {
            while self.cx.level(self.ncs) != Level::Low {
                self.cx.changed(self.ncs).await;
            }
            let _: Result<(), Ended> = self.command().await;
            while self.cx.level(self.ncs) == Level::Low {
                self.cx.changed(self.ncs).await;
            }
            for driver in self.drivers {
                self.cx.drive(driver, Drive::HighZ);
            }
            self.cx.drive(self.strobe, Drive::HighZ);
        }
    }

    /// Wait until CLK goes to `level`.
    async fn edge(&self, level: Level) -> Result<(), Ended> {
        let mut was = self.cx.level(self.clk);
        loop {
            first([self.cx.changed(self.clk), self.cx.changed(self.ncs)]).await;
            if self.cx.level(self.ncs) != Level::Low {
                return Err(Ended);
            }
            let is = self.cx.level(self.clk);
            if is != std::mem::replace(&mut was, is) && is == level {
                return Ok(());
            }
        }
    }

    /// The levels of the first `lines` lines, which have to be clear.
    fn sampled(&self, lines: usize) -> u32 {
        let levels = self.lines[..lines].iter().map(|&line| self.cx.level(line));
        (0..).zip(levels).fold(0, |bits, (index, level)| match level {
            Level::High => bits | 1 << index,
            Level::Low => bits,
            level => panic!("the memory reads {level:?} at {:?}", self.cx.now()),
        })
    }

    /// Take `bytes` bytes, the highest first.
    async fn take(&self, bytes: usize, lines: usize, is_double: bool) -> Result<u32, Ended> {
        let mut value = 0;
        for n in 0..8 * bytes / lines {
            self.edge(if is_double && n % 2 == 1 { Level::Low } else { Level::High }).await?;
            value = value << lines | self.sampled(lines);
        }
        Ok(value)
    }

    async fn command(&self) -> Result<(), Ended> {
        let Kind { lines, doubles, bytes, dummies, .. } = self.kind;
        let instruction = self.take(bytes[0], lines[0], doubles[0]).await?;
        let address = self.take(bytes[1], lines[1], doubles[1]).await?;
        self.shared.lock().unwrap().commands.push((instruction, address, 0));
        let is_read = instruction >> (8 * (bytes[0] - 1)) == READ >> 8;
        if is_read && self.kind.strobes {
            self.cx.drive(self.strobe, Drive::Low);
        }
        for _ in 0..dummies[usize::from(!is_read)] {
            self.edge(Level::High).await?;
        }
        if is_read { self.read(address as usize).await } else { self.write(address as usize).await }
    }

    fn pairs(&self) -> bool {
        self.kind.lines[2] == 8 && self.kind.doubles[2]
    }

    /// Where the byte number `n` of the data is.
    fn place(&self, address: usize, n: usize) -> usize {
        ((address + n) ^ usize::from(self.pairs() && self.kind.is_reversed)) % SIZE
    }

    fn count(&self) {
        self.shared.lock().unwrap().commands.last_mut().unwrap().2 += 1;
    }

    async fn write(&self, address: usize) -> Result<(), Ended> {
        let (lines, is_double) = (self.kind.lines[2], self.kind.doubles[2]);
        assert!(!self.pairs() || address.is_multiple_of(2), "{address:#x}");
        for n in 0.. {
            if self.pairs() {
                let is_second = n % 2 == 1;
                self.edge(if is_second { Level::Low } else { Level::High }).await?;
                match self.cx.level(self.dqs) {
                    // DQS has the memory leave the byte out.
                    Level::High => continue,
                    Level::Low => {}
                    level => panic!("DQS is {level:?} at {:?}", self.cx.now()),
                }
                let byte = self.sampled(8) as u8;
                self.shared.lock().unwrap().bytes[self.place(address, n)] = byte;
            } else {
                let byte = self.take(1, lines, is_double).await? as u8;
                assert_eq!(self.cx.level(self.dqs), Level::Low);
                self.shared.lock().unwrap().bytes[self.place(address, n)] = byte;
            }
            self.count();
        }
        Ok(())
    }

    async fn read(&self, address: usize) -> Result<(), Ended> {
        let (lines, is_double) = (self.kind.lines[2], self.kind.doubles[2]);
        assert!(!self.pairs() || address.is_multiple_of(2), "{address:#x}");
        let mut edge = if self.kind.is_reversed { Level::High } else { Level::Low };
        for n in 0.. {
            let byte = self.shared.lock().unwrap().bytes[self.place(address, n)];
            for shift in (0..8).step_by(lines).rev() {
                self.edge(edge).await?;
                if is_double {
                    edge = if edge == Level::High { Level::Low } else { Level::High };
                }
                self.cx.delay(self.kind.delay).await;
                if self.kind.strobes {
                    self.cx.drive(self.strobe, if n % 2 == 0 { Drive::High } else { Drive::Low });
                }
                if self.kind.skew > Time::ZERO {
                    self.cx.delay(self.kind.skew).await;
                }
                for line in 0..lines {
                    let is_high = byte >> shift >> line & 1 != 0;
                    let driver = if lines == 1 { 1 } else { line };
                    self.cx.drive(
                        self.drivers[driver],
                        if is_high { Drive::High } else { Drive::Low },
                    );
                }
            }
            self.count();
        }
        Ok(())
    }
}
