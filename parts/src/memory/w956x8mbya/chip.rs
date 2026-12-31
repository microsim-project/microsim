//! What the chip does with its transactions.

use microsim_core::pin::In;
use microsim_core::sim::net::Level;
use microsim_core::sim::{State, TaskCx, Time};
use microsim_core::{ComponentFault, Finding, param};

use super::{Memory, Refresh, SIZE, Timing};
use crate::memory::octal::{Bus, Deselected};

// The first byte of the command and address, table 2.
const READ: u8 = 1 << 7;
const REGISTER: u8 = 1 << 6;
const LINEAR: u8 = 1 << 5;

// Configuration Register 0, table 8.
const AWAKE: u16 = 1 << 15;
const CR0_RESERVED: u16 = 0b1111 << 8;
const FIXED: u16 = 1 << 3;
const LEGACY: u16 = 1 << 2;
const BURST: u16 = 0b11;
// Configuration Register 1, table 11.
const CR1_RESERVED: u16 = 0x1FF << 7;
const SINGLE_ENDED: u16 = 1 << 6;
const HYBRID_SLEEP: u16 = 1 << 5;
const PARTIAL_REFRESH: u16 = 0b111 << 2;
/// The distributed refresh interval, which is read-only: 4 µs.
const INTERVAL: u16 = 0b11;
const INTERVAL_4US: u16 = 0b01;

/// The registers after a reset, by the defaults of tables 8 and 11: a fixed
/// latency of 7 clocks and the legacy wrap of 32 bytes.
const CR0: u16 = AWAKE | CR0_RESERVED | 0b0010 << 4 | FIXED | LEGACY | 0b11;
const CR1: u16 = CR1_RESERVED | SINGLE_ENDED | INTERVAL_4US;
/// Tables 6 and 7: 13 row and 9 column address bits, Winbond, HyperRAM 2.0.
const ID0: u16 = 0b01100 << 8 | 0b1000 << 4 | 0b0110;
const ID1: u16 = 0b0001;

/// The least period of the clock, table 22.
const SHORTEST: Time = Time::from_ns(5);

/// What a CS# that stays low for longer than tCSM is reported as.
pub const TOO_LONG: &str = "CS# low for longer than tCSM, which keeps a HyperRAM from its refresh";

/// The initial latency of table 8 in clocks and the least period of the clock
/// with it, unless it is reserved.
fn latency(cr0: u16) -> Option<(u32, Time)> {
    let (clocks, period) = match cr0 >> 4 & 0b1111 {
        0b1110 => (3, 12_048),
        0b1111 => (4, 10_000),
        0b0000 => (5, 7_500),
        0b0001 => (6, 6_000),
        0b0010 => (7, 5_000),
        _ => return None,
    };
    Some((clocks, Time::from_ps(period)))
}

/// Where the words of a burst are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Burst {
    start: usize,
    /// The words that it wraps in, unless it is linear.
    group: Option<usize>,
    /// Whether it goes on after the group, table 9's hybrid burst.
    is_hybrid: bool,
}

impl Burst {
    /// The address of word `n`. Past the last one are the first ones (sections
    /// 7.2 and 7.3).
    fn address(self, n: usize) -> usize {
        let address = match self.group {
            None => self.start + n,
            Some(group) => {
                let first = self.start & !(group - 1);
                if self.is_hybrid && n >= group {
                    first + n
                } else {
                    first | (self.start + n) & (group - 1)
                }
            }
        };
        address % (SIZE / 2)
    }
}

/// What the chip is doing between transactions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Power {
    Standby,
    HybridSleep,
    DeepPowerDown,
}

/// The chip while it has power.
pub struct Chip {
    cx: TaskCx,
    bus: Bus,
    reset: In,
    cs: In,
    timing: Timing,
    memory: State<Memory>,
    /// What the refreshes that come in the way follow from, and how many
    /// transactions there were.
    seed: u64,
    transactions: u64,
    power: Power,
    /// From when on the chip takes transactions, and which time that is.
    ready: (Time, &'static str),
    /// The time after power-up is not over, and starts again with RESET#.
    is_powering_up: bool,
    /// When the last transaction ended.
    ended_at: Option<Time>,
    cr0: u16,
    cr1: u16,
}

impl Chip {
    pub fn new(
        cx: TaskCx,
        bus: Bus,
        [reset, cs]: [In; 2],
        timing: Timing,
        seed: u64,
        memory: State<Memory>,
    ) -> Chip {
        Chip {
            cx,
            bus,
            reset,
            cs,
            timing,
            memory,
            seed,
            transactions: 0,
            power: Power::Standby,
            ready: (Time::ZERO, ""),
            is_powering_up: true,
            ended_at: None,
            cr0: CR0,
            cr1: CR1,
        }
    }

    pub async fn run(mut self) {
        self.forget();
        self.power_up_wait();
        loop {
            if self.reset.level() == Level::Low {
                self.reset_take().await;
            }
            if !self.bus.select(SHORTEST).await {
                continue;
            }
            if self.power != Power::Standby {
                self.wake().await;
                continue;
            }
            if self.bus.is_clock_high() {
                self.undefined("CS# of a HyperRAM falling while CK is high");
            }
            let (ready_at, by) = self.ready;
            let now = self.cx.now();
            if now < ready_at {
                self.cx.report(Finding::setup_time(self.cs.net(), now, by));
            }
            self.is_powering_up &= now < ready_at;
            let _: Result<(), Deselected> = self.transaction().await;
            self.bus.ignore().await;
            self.ended_at = Some(self.cx.now());
            if self.reset.level() == Level::Low {
                continue;
            }
            if self.bus.is_clock_high() {
                self.undefined("CS# of a HyperRAM rising while CK is high");
            }
            if (1..3).contains(&self.bus.clocks()) {
                self.undefined("CS# of a HyperRAM rising within the command and address");
            }
        }
    }

    fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    // ---- power and resets ----

    /// The registers and the memory after a reset or Deep Power Down.
    fn forget(&mut self) {
        (self.cr0, self.cr1) = (CR0, CR1);
        self.memory.with(|memory| *memory = Memory::new(None));
    }

    fn ready_after(&mut self, span: Time, by: &'static str) {
        self.ready = (self.cx.now() + span, by);
    }

    fn power_up_wait(&mut self) {
        self.ready_after(self.timing.requirements.power_up, "a transaction after power-up (tVCS)");
    }

    /// RESET# is low: wait for it to rise. Section 11.3.6.
    async fn reset_take(&mut self) {
        let began = self.cx.now();
        if self.cs.level() == Level::Low {
            self.undefined("RESET# of a HyperRAM low while CS# is");
        }
        self.is_powering_up &= began < self.ready.0;
        self.reset.rising().await;
        let now = self.cx.now();
        self.power = Power::Standby;
        self.forget();
        if self.is_powering_up {
            // Section 11.3.4: "If RESET# is Low during power up, the device
            // delays start of the tVCS period until RESET# is High."
            self.power_up_wait();
            return;
        }
        if now - began < self.timing.requirements.reset_pulse {
            self.cx.report(Finding::pulse_duration(self.reset.net(), now, "RESET# low (tRP)"));
        }
        self.ready_after(self.timing.requirements.reset, "a transaction after RESET# (tRH)");
    }

    /// CS# low ends Hybrid Sleep or Deep Power Down, whatever else comes on the
    /// bus: sections 10.2.3 and 10.2.4, and tables 25 and 26.
    async fn wake(&mut self) {
        let began = self.cx.now();
        self.bus.ignore().await;
        if self.reset.level() == Level::Low {
            return;
        }
        let now = self.cx.now();
        let is_deep = std::mem::replace(&mut self.power, Power::Standby) == Power::DeepPowerDown;
        let (shortest, pulse) = if is_deep {
            (200, "CS# low to exit Deep Power Down (tCSDPD)")
        } else {
            (60, "CS# low to exit Hybrid Sleep (tCSHS)")
        };
        if !(Time::from_ns(shortest)..=Time::from_ns(3_000)).contains(&(now - began)) {
            self.cx.report(Finding::pulse_duration(self.cs.net(), now, pulse));
        }
        self.cr1 &= !HYBRID_SLEEP;
        if is_deep {
            self.ready_after(Time::from_us(150), "a transaction after Deep Power Down (tEXTDPD)");
        } else {
            self.ready_after(Time::from_us(100), "a transaction after Hybrid Sleep (tEXTHS)");
        }
    }

    // ---- transactions ----

    /// Whether the next transaction has the latency twice.
    fn is_put_off(&mut self) -> bool {
        self.transactions += 1;
        match self.timing.refresh {
            _ if self.cr0 & FIXED != 0 => true,
            Refresh::Never => false,
            Refresh::Always => true,
            Refresh::Random => param::draw(self.seed, "", &self.transactions.to_string()) % 2 == 1,
        }
    }

    /// Carry out one transaction, until CS# rises.
    async fn transaction(&mut self) -> Result<(), Deselected> {
        let is_put_off = self.is_put_off();
        self.bus.strobe(is_put_off, self.timing.select_to_strobe);
        let mut command = [0; 6];
        for (n, byte) in command.iter_mut().enumerate() {
            self.edge(n).await?;
            if n == 3 {
                self.recovery_check();
            }
            // The data lines report a level that is not clear.
            let Some(taken) = self.bus.take() else { return Ok(()) };
            *byte = taken;
        }
        let [kind, rest @ ..] = command;
        let (clocks, period) = latency(self.cr0).expect("a write of the register checks it");
        let latency = if is_put_off { 2 * clocks } else { clocks };
        if kind & (READ | REGISTER) == REGISTER {
            return self.register_write(kind, rest).await;
        }
        self.bus.period_set(period);
        let register = if kind & REGISTER != 0 {
            let Some(value) = self.register(kind, rest) else { return Ok(()) };
            Some(value)
        } else {
            None
        };
        let burst = self.burst(command);
        if kind & READ == 0 {
            return self.write(latency, burst).await;
        }
        self.bus.strobe(false, self.timing.clock_to_strobe_low);
        self.bus.skip(latency - 1).await?;
        for n in 0.. {
            let word = match register {
                Some(value) => value.to_be_bytes().map(Some),
                None => {
                    let address = 2 * burst.address(n);
                    self.memory.get(|memory| [memory.get(address), memory.get(address + 1)])
                }
            };
            for (half, byte) in word.into_iter().enumerate() {
                self.edge(half).await?;
                let strobe = self.timing.clock_to_strobe;
                self.bus.strobe(half == 0, strobe);
                self.bus.drive(None, strobe);
                self.bus.drive(byte, strobe + self.timing.strobe_to_data);
            }
        }
        Ok(())
    }

    /// Wait for the edge of CK that byte `n` comes with.
    async fn edge(&mut self, n: usize) -> Result<(), Deselected> {
        if n.is_multiple_of(2) { self.bus.rise().await } else { self.bus.fall().await }
    }

    /// Report a fourth edge of CK that comes too early after the last
    /// transaction: figures 27 and 30.
    fn recovery_check(&self) {
        let now = self.cx.now();
        if self.ended_at.is_some_and(|ended| now - ended < self.timing.requirements.recovery) {
            let by = "a transaction after another (tRWR)";
            self.cx.report(Finding::pulse_duration(self.cs.net(), now, by));
        }
    }

    /// The burst of a command and address: table 2, and Configuration Register
    /// 0 for one that wraps.
    fn burst(&self, command: [u8; 6]) -> Burst {
        // The bits of the fifth byte are reserved, and "don't care".
        let [a, b, c, d, _, lower] = command.map(usize::from);
        let upper = (a & 0x1F) << 24 | b << 16 | c << 8 | d;
        let start = upper << 3 | lower & 0b111;
        if start >= SIZE / 2 {
            self.undefined("an address beyond the memory of a HyperRAM");
        }
        let group = [64, 32, 8, 16][usize::from(self.cr0 & BURST)];
        Burst {
            start,
            group: (command[0] & LINEAR == 0).then_some(group),
            is_hybrid: self.cr0 & LEGACY == 0,
        }
    }

    /// Section 7.3.
    async fn write(&mut self, latency: u32, burst: Burst) -> Result<(), Deselected> {
        self.bus.strobe_release(self.timing.disable);
        self.bus.skip(latency - 1).await?;
        for n in 0.. {
            self.edge(n).await?;
            let is_masked = self.bus.strobe_take();
            if is_masked != Some(true) {
                let byte = self.bus.take().filter(|_| is_masked.is_some());
                let address = 2 * burst.address(n / 2) + n % 2;
                self.memory.with(|memory| memory.set(address, byte));
            }
        }
        Ok(())
    }

    // ---- registers ----

    /// The register that a command reads, by table 5: "CA\[45\] may be either 0
    /// or 1".
    fn register(&self, kind: u8, address: [u8; 5]) -> Option<u16> {
        match (kind & !LINEAR, address) {
            (0xC0, [0, 0, 0, 0, 0]) => Some(ID0),
            (0xC0, [0, 0, 0, 0, 1]) => Some(ID1),
            (0xC0, [0, 1, 0, 0, 0]) => Some(self.cr0),
            (0xC0, [0, 1, 0, 0, 1]) => Some(self.cr1),
            _ => {
                self.undefined("a register that a HyperRAM does not have");
                None
            }
        }
    }

    /// Section 7.4: the word follows the address at once.
    async fn register_write(&mut self, kind: u8, address: [u8; 5]) -> Result<(), Deselected> {
        self.bus.strobe_release(self.timing.disable);
        let is_first = match (kind, address) {
            (0x60, [0, 1, 0, 0, 0]) => true,
            (0x60, [0, 1, 0, 0, 1]) => false,
            _ => {
                self.undefined("a register write that a HyperRAM does not have");
                return Ok(());
            }
        };
        let mut word = [0; 2];
        for (n, byte) in word.iter_mut().enumerate() {
            if self.edge(n).await.is_err() {
                self.undefined("a register write of a HyperRAM without its word");
                return Ok(());
            }
            let Some(taken) = self.bus.take() else { return Ok(()) };
            *byte = taken;
        }
        let value = u16::from_be_bytes(word);
        if is_first {
            self.cr0_write(value);
        } else {
            self.cr1_write(value);
        }
        self.bus.rise().await?;
        self.undefined("a register write of a HyperRAM of more than a word");
        Ok(())
    }

    fn cr0_write(&mut self, value: u16) {
        if value & CR0_RESERVED != CR0_RESERVED || latency(value).is_none() {
            self.undefined("a reserved value of Configuration Register 0 of a HyperRAM");
            return;
        }
        self.cr0 = value;
        if value & AWAKE == 0 {
            // Section 9.4.6: "All register contents are lost".
            self.power = Power::DeepPowerDown;
            self.forget();
        }
    }

    fn cr1_write(&mut self, value: u16) {
        let unmodelled = |what| self.cx.fault(ComponentFault::Unmodelled { what });
        if value & CR1_RESERVED != CR1_RESERVED {
            self.undefined("a reserved value of Configuration Register 1 of a HyperRAM");
        }
        if value & SINGLE_ENDED == 0 {
            unmodelled("the differential clock of a HyperRAM");
        }
        if value & PARTIAL_REFRESH != 0 {
            unmodelled("the partial array refresh of a HyperRAM");
        }
        self.cr1 = value & !INTERVAL | INTERVAL_4US;
        if value & HYBRID_SLEEP != 0 {
            self.power = Power::HybridSleep;
        }
    }
}
