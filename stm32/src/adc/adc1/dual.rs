//! ADC1 and ADC2 together: the peripheral that has both, the common registers
//! and the dual modes of section 33.4.31, in which ADC1 is the master.
//!
//! In a simultaneous mode both ADCs begin a group at the same time, with the
//! triggers of ADC1. In the interleaved mode ADC2 begins DELAY + 1 cycles after
//! ADC1 has sampled. In the alternate trigger mode the injected triggers of
//! ADC1 start the injected group of ADC1 and of ADC2 in turn.
// Table 320 has DELAY in cycles of "Fadc_ker_ck", and the figures 262 and 263 in
// "ADCCLK cycles". TODO: measure on hardware with PRESC above 0 (the model:
// cycles of the ADC's clock, which PRESC divides).
//!
//! Where the regular groups are together, an injected start on either ADC stops
//! both, and they go on together after the injected conversions. Simultaneous
//! ones begin the interrupted conversion again, and interleaved ones the
//! sequence, with ADC1.
// TODO: measure on hardware: whether an interleaved ADC1 that had finished its
// sequence converts it again when only ADC2 was interrupted (the model: yes, as
// "the sequence is restarted from the master").
//!
//! With DAMDF, the DMA request of ADC1 is high while both ADCs have a result,
//! and a read of ADC12_CDR takes both.
// Section 33.4.31 also has a request for DAMDF of 11 "when four new 8-bit values
// are available". Its example, and ADC12_CDR, have two.
//!
//! # Findings
//!
//! - injected conversions in an interleaved mode that start as the last ones
//!   end, after which the chip may start regular ones (ES0553 rev 6 section
//!   2.8.1)
//! - the regular simultaneous mode with one DMA channel for both ADCs and
//!   OVRMOD clear, in which ADC2's data may be shifted (section 2.8.3)
//!
//! # Not modelled, and a fault
//!
//! - ADC12_CDR2, whose data alternate between the ADCs
//! - AUTDLY, JAUTO and TROVS in a dual mode, and the oversampler in an
//!   interleaved one
//! - the MDF in an interleaved mode
//! - groups that run together with other lengths, resolutions, sampling times
//!   or oversampling
//! - ADSTP and JADSTP of ADC2 for a group of its own in a dual mode, which
//!   section 33.4.31 has without effect, and the group as independent

use super::*;

// ADC12_CCR, section 33.7.2.
pub const DUAL: u32 = 0x1F;
pub const DELAY: u32 = 0xF << 8;
pub const DAMDF: u32 = 0b11 << 14;
/// The bits for dual mode, "available only the devices that support dual mode".
const DUAL_BITS: u32 = DUAL | DELAY | DAMDF;

/// The bits of ADC_CFGR1 that ADC2 has from ADC1 in a dual mode.
const SHARED: u32 = CONT | AUTDLY | DISCEN | DISCNUM | JDISCEN | JAUTO;

/// How the regular groups run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Regular {
    #[default]
    Independent,
    Simultaneous,
    Interleaved,
}

/// How the injected groups run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Injected {
    #[default]
    Independent,
    Simultaneous,
    /// ADC1 and ADC2 in turn.
    Alternate,
}

/// The dual mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Dual {
    regular: Regular,
    injected: Injected,
}

impl Dual {
    /// That of DUAL in `ccr`, unless it is reserved.
    fn of(ccr: u32) -> Option<Dual> {
        let (regular, injected) = match ccr & DUAL {
            0b00000 => (Regular::Independent, Injected::Independent),
            0b00001 => (Regular::Simultaneous, Injected::Simultaneous),
            0b00010 => (Regular::Simultaneous, Injected::Alternate),
            0b00011 => (Regular::Interleaved, Injected::Simultaneous),
            0b00101 => (Regular::Independent, Injected::Simultaneous),
            0b00110 => (Regular::Simultaneous, Injected::Independent),
            0b00111 => (Regular::Interleaved, Injected::Independent),
            0b01001 => (Regular::Independent, Injected::Alternate),
            _ => return None,
        };
        Some(Dual { regular, injected })
    }

    pub fn is_on(self) -> bool {
        self != Dual::default()
    }

    /// Whether ADC1 starts `group` of both ADCs.
    pub fn couples(self, group: usize) -> bool {
        if group == REGULAR {
            self.regular != Regular::Independent
        } else {
            self.injected != Injected::Independent
        }
    }
}

/// The registers of the ADCs, and what they do together.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    irq: u32,
    /// ADC1, and ADC2 on a chip that has it.
    adcs: Vec<Adc>,
    /// Which ADC the next trigger starts in the alternate trigger mode.
    turn: usize,
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
}

impl Regs {
    pub(super) fn new(base: u32, irq: u32, adcs: Vec<Adc>) -> Regs {
        Regs { base, irq, adcs, turn: 0, interrupted_before: false, changed_at: 0 }
    }

    pub(super) fn has_rails(&self) -> bool {
        self.adcs[0].wiring.is_some()
    }

    pub(super) fn outs_reset(&self, cx: &mut BusCx) {
        for adc in &self.adcs {
            adc.wiring().outs.reset(cx);
        }
    }

    /// The nets of the triggers that are selected.
    pub(super) fn nets(&self) -> Vec<NetId> {
        let triggers = self.adcs.iter().flat_map(|adc| adc.triggers.as_flattened());
        triggers.filter_map(Triggers::net).collect()
    }

    fn dual(&self) -> Dual {
        self.adcs[0].dual
    }

    fn ccr(&self) -> u32 {
        self.adcs[0].common.ccr
    }

    // ---- what happens by itself ----

    /// Do what is due by the cycle being processed. The next cycle at which
    /// something is.
    pub(super) fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let result = self.noting(cx.cycle, |regs| {
            regs.steps_take(cx)?;
            for index in 0..regs.adcs.len() {
                regs.adcs[index].triggers_take(cx)?;
                regs.asked_take(cx)?;
            }
            regs.steps_take(cx)
        });
        self.requests_drive(cx);
        result?;
        let mut next = None;
        for adc in &self.adcs {
            next = [next, adc.next(cx)?].into_iter().flatten().min();
        }
        Ok(next)
    }

    /// Take the steps of both ADCs that are due.
    fn steps_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        loop {
            for adc in &mut self.adcs {
                adc.steps_take(cx)?;
            }
            if !self.resume(cx)? {
                return Ok(());
            }
        }
    }

    // ---- starts of both ADCs ----

    /// Make the starts that the ADCs asked for.
    fn asked_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for index in 0..self.adcs.len() {
            for (group, time) in std::mem::take(&mut self.adcs[index].asked) {
                if group == INJECTED {
                    self.injected_start(index, time, cx)?;
                } else {
                    self.regular_start(time, cx)?;
                }
            }
        }
        Ok(())
    }

    /// Start injected conversions for a trigger or a start bit of the ADC
    /// `index` at `time`. One during the conversions that it would start does
    /// nothing (figure 268).
    // TODO: measure on hardware whether an ignored trigger of the alternate
    // trigger mode takes the turn (the model: no).
    fn injected_start(
        &mut self,
        index: usize,
        time: Time,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let dual = self.dual();
        let targets = match dual.injected {
            Injected::Independent => vec![index],
            Injected::Simultaneous => vec![0, 1],
            Injected::Alternate => vec![self.turn],
        };
        if targets.iter().any(|&target| self.adcs[target].groups[INJECTED].left > 0) {
            return Ok(());
        }
        if dual.injected == Injected::Alternate {
            self.turn ^= 1;
        }
        self.unexpected_check(cx);
        for &target in &targets {
            self.adcs[target].start_check(INJECTED, cx)?;
        }
        if dual.injected == Injected::Simultaneous {
            self.pair_check(INJECTED)?;
        }
        let clock = self.adcs[0].clock(cx)?;
        let resets = if dual.couples(REGULAR) {
            self.regular_hold(cx)
        } else {
            targets.iter().fold(false, |cut, &target| self.adcs[target].regular_cut(cx) | cut)
        };
        let tick = clock.tick(time, cx) + Adc::latency(&clock, resets);
        for target in targets {
            let adc = &mut self.adcs[target];
            adc.groups[INJECTED].left = adc.length(INJECTED);
            adc.begin(INJECTED, tick, &clock, cx)?;
        }
        Ok(())
    }

    /// Report injected conversions of an interleaved mode that start as the
    /// last ones end: ES0553 rev 6 section 2.8.1.
    fn unexpected_check(&self, cx: &mut BusCx) {
        let has_ended = |adc: &Adc| {
            adc.groups[INJECTED].left == 0
                && adc.injected_last.is_some_and(|(cycle, ..)| cycle == cx.cycle)
        };
        if self.dual().regular == Regular::Interleaved && self.adcs.iter().any(has_ended) {
            let by = "ADC1 and ADC2 interleaved, whose injected conversions start as the last ones \
                      end, after which a regular one may start (ES0553 rev 6 section 2.8.1)";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }

    /// Have both ADCs stop their regular conversions until the injected ones
    /// are over. Whether that reset a conversion.
    fn regular_hold(&mut self, cx: &mut BusCx) -> bool {
        let is_converting =
            self.adcs.iter().any(|adc| adc.groups[REGULAR].left > 0 || adc.follows_at.is_some());
        let is_interleaved = self.dual().regular == Regular::Interleaved;
        let mut resets = false;
        for adc in &mut self.adcs {
            resets |= adc.regular_cut(cx);
            if !is_converting {
                continue;
            }
            adc.is_held = true;
            if is_interleaved {
                adc.follows_at = None;
                adc.groups[REGULAR].position = 0;
                adc.groups[REGULAR].left = adc.length(REGULAR);
            }
        }
        resets
    }

    /// Go on with the regular conversions once the injected ones that held them
    /// are over. Whether it did.
    fn resume(&mut self, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let is_busy = |adc: &Adc| adc.groups[INJECTED].left > 0 || adc.job.is_some();
        if !self.adcs[0].is_held || self.adcs.iter().any(is_busy) {
            return Ok(false);
        }
        let mut tick = 0;
        for adc in &mut self.adcs {
            adc.is_held = false;
            tick = tick.max(adc.free_at);
        }
        self.regular_begin(tick, cx)?;
        Ok(true)
    }

    /// Start the regular conversions of both ADCs at `time`, or have them wait
    /// for the injected ones.
    fn regular_start(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for adc in &self.adcs {
            adc.start_check(REGULAR, cx)?;
        }
        self.pair_check(REGULAR)?;
        let is_held = self.adcs.iter().any(|adc| adc.groups[INJECTED].left > 0);
        let is_simultaneous = self.dual().regular == Regular::Simultaneous;
        for adc in &mut self.adcs {
            adc.is_held = is_held;
            if is_held || is_simultaneous || adc.index == 0 {
                adc.groups[REGULAR].left = adc.length(REGULAR);
            }
        }
        if is_held {
            return Ok(());
        }
        let clock = self.adcs[0].clock(cx)?;
        self.regular_begin(clock.tick(time, cx) + Adc::latency(&clock, false), cx)
    }

    /// Begin the regular conversions of both ADCs, ADC1's at `tick`.
    fn regular_begin(&mut self, tick: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let clock = self.adcs[0].clock(cx)?;
        if self.dual().regular == Regular::Simultaneous {
            for adc in self.adcs.iter_mut().filter(|adc| adc.groups[REGULAR].left > 0) {
                adc.begin(REGULAR, tick, &clock, cx)?;
            }
            return Ok(());
        }
        let delay = self.delay();
        let [master, slave] = self.adcs.as_mut_slice() else { panic!("a dual mode has two ADCs") };
        if slave.job.is_some_and(|job| job.sampled_at > tick) {
            return undefined(OVERLAP);
        }
        master.begin(REGULAR, tick, &clock, cx)?;
        let channel = master.sequence(REGULAR)[master.groups[REGULAR].position];
        let follows_at = tick + Adc::ticks(&clock, master.sampling(channel) + delay);
        if slave.job.is_some() {
            slave.follows_at = Some(follows_at);
            return Ok(());
        }
        slave.groups[REGULAR].left = slave.length(REGULAR);
        slave.begin(REGULAR, follows_at, &clock, cx)
    }

    /// The cycles between ADC1's sampling and ADC2's: table 320.
    fn delay(&self) -> u64 {
        let most = [16, 16, 15, 13][self.adcs[0].res()];
        (u64::from((self.ccr() & DELAY) >> 8) + 1).min(most)
    }

    /// Check that the ADCs can convert `group` together: "one must convert
    /// sequences with the same length", with "the same sampling time" in each
    /// place, and not "the same channel on the two ADCs".
    fn pair_check(&self, group: usize) -> Result<(), PeripheralFault> {
        let [master, slave] = self.adcs.as_slice() else { panic!("a dual mode has two ADCs") };
        let sequences = [master, slave].map(|adc| adc.sequence(group));
        let times = [(master, &sequences[0]), (slave, &sequences[1])].map(|(adc, sequence)| {
            sequence.iter().map(|&channel| adc.sampling(channel)).collect::<Vec<_>>()
        });
        let oversampling = [master, slave].map(|adc| {
            if adc.is_oversampled(group) { adc.cfgr2 & (ROVSE | JOVSE | ROVSM | OSR) } else { 0 }
        });
        if times[0] != times[1] || master.res() != slave.res() || oversampling[0] != oversampling[1]
        {
            return refused(
                "groups of ADC1 and ADC2 that run together with other lengths, sampling times, \
                 resolutions or oversampling",
            );
        }
        if group == INJECTED || self.dual().regular == Regular::Simultaneous {
            if sequences[0].iter().zip(&sequences[1]).any(|(one, other)| one == other) {
                return undefined("the same channel converted by ADC1 and ADC2 at the same time");
            }
            return Ok(());
        }
        if oversampling[0] != 0 {
            return refused("the oversampler of ADC1 and ADC2 in an interleaved mode");
        }
        let (times, converting) = (&times[0], CONVERTING[master.res()]);
        if times.iter().any(|&time| time != times[0]) {
            return refused("interleaved sequences of ADC1 and ADC2 with several sampling times");
        }
        let goes_on = master.has(CONT) || master.length(REGULAR) > 1;
        if goes_on && times[0] + self.delay() > converting {
            return undefined(OVERLAP);
        }
        Ok(())
    }

    // ---- the start bits ----

    /// ADC1's start bit of `group` was set in a dual mode: start ADC2 too, and
    /// check the settings.
    fn lead(&mut self, group: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let dual = self.dual();
        let is_packed = self.ccr() & DAMDF != 0;
        let [master, slave] = self.adcs.as_mut_slice() else { panic!("a dual mode has two ADCs") };
        if master.has(AUTDLY | JAUTO) {
            return refused("AUTDLY or JAUTO in ADC1_CFGR1 in a dual mode");
        }
        if !dual.couples(group) {
            return Ok(());
        }
        let is_triggered = master.is_triggered(group);
        slave.go_check()?;
        if group == INJECTED {
            if dual.injected == Injected::Alternate && !is_triggered {
                return undefined("the alternate trigger mode with JEXTEN of ADC1_JSQR at 0");
            }
            self.turn = 0;
        } else {
            if (master.cfgr2 | slave.cfgr2) & TROVS != 0 {
                return refused("TROVS in ADC1_CFGR2 or ADC2_CFGR2 in a dual mode");
            }
            let is_for_mdf = |adc: &Adc| adc.cfgr1 & DMNGT == MDF;
            if dual.regular == Regular::Interleaved && (is_for_mdf(master) || is_for_mdf(slave)) {
                return refused("the MDF with ADC1 and ADC2 interleaved");
            }
            let is_for_dma = master.is_for_dma() || slave.is_for_dma();
            if dual.regular == Regular::Interleaved && is_for_dma && !is_packed {
                return undefined("the DMA with ADC1 and ADC2 interleaved without DAMDF");
            }
            if slave.isr & EOC != 0 && !is_triggered {
                cx.report(Finding::busy(cx.time(), "ADC2, started by software while EOC is set"));
            }
            let keeps_all = !master.has(OVRMOD) || !slave.has(OVRMOD);
            let is_shifted = is_packed && master.is_for_dma() && keeps_all;
            if dual.regular == Regular::Simultaneous && is_shifted {
                let by = "ADC2, whose data may be shifted in the regular simultaneous mode with \
                          one DMA channel and OVRMOD clear (ES0553 rev 6 section 2.8.3)";
                cx.report(Finding::erratum(cx.time(), by));
            }
        }
        slave.is_led_by_trigger[group] = is_triggered;
        slave.groups[group].started = true;
        Ok(())
    }

    /// Write ADC_CR of the ADC `index`.
    fn cr_write(
        &mut self,
        index: usize,
        mut value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        const BITS: [(u32, u32); 2] = [(ADSTART, ADSTP), (JADSTART, JADSTP)];
        let dual = self.dual();
        if index == 1 && dual.is_on() {
            for (group, (start, stop)) in BITS.into_iter().enumerate() {
                if dual.couples(group) {
                    if value & !self.adcs[1].cr() & start != 0 {
                        return undefined(
                            "ADSTART or JADSTART in ADC2_CR for a group that ADC1 starts",
                        );
                    }
                    // "The other ADSTP control bit of the slave ADC has no
                    // effect in dual ADC mode."
                    value &= !stop;
                } else if value & stop != 0 {
                    return refused("ADSTP or JADSTP in ADC2_CR for its own group in a dual mode");
                }
            }
        }
        let before = self.adcs[index].groups.map(|group| group.started);
        self.adcs[index].cr_write(value, cx)?;
        if !dual.is_on() {
            return Ok(());
        }
        if index == 1 {
            return if self.adcs[0].has(AUTDLY | JAUTO) {
                refused("AUTDLY or JAUTO in ADC1_CFGR1 in a dual mode")
            } else {
                self.asked_take(cx)
            };
        }
        let mut stops = false;
        for (group, (_, stop)) in BITS.into_iter().enumerate() {
            if !before[group] && self.adcs[0].groups[group].started {
                self.lead(group, cx)?;
            }
            if value & stop != 0 && dual.couples(group) {
                self.adcs[1].stop(group, cx);
                stops = true;
            }
        }
        if stops {
            let tick = self.adcs[0].clock(cx)?.tick(cx.time(), cx);
            for adc in &mut self.adcs {
                adc.proceed(tick, cx)?;
            }
        }
        self.asked_take(cx)
    }

    // ---- the interrupt and the DMA ----

    fn interrupts_now(&self) -> bool {
        self.adcs.iter().any(Adc::interrupts_now)
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            (self.interrupted_before, self.changed_at) = (before, cycle);
        }
        result
    }

    /// Whether a read of ADC12_CDR takes the results of both ADCs.
    fn is_packed(&self) -> bool {
        self.ccr() & DAMDF != 0 && self.dual().couples(REGULAR)
    }

    /// Drive the DMA requests. In a dual mode, "if an overrun is detected on
    /// one of the ADCs, the DMA requests are no longer issued".
    fn requests_drive(&mut self, cx: &mut BusCx) {
        if !self.has_rails() {
            return;
        }
        let mut requesting: Vec<bool> = self.adcs.iter().map(Adc::is_requesting).collect();
        if self.dual().is_on() && self.adcs.iter().any(|adc| adc.isr & OVR != 0) {
            requesting.fill(false);
        }
        if self.is_packed() {
            requesting = vec![requesting[0] && !self.adcs[1].fifo.is_empty(), false];
        }
        for (adc, requesting) in self.adcs.iter_mut().zip(requesting) {
            adc.request_drive(requesting, cx);
        }
    }

    /// Read ADC12_CDR.
    fn results_take(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.is_packed() {
            return undefined("a read of ADC12_CDR without DAMDF and a regular dual mode");
        }
        if cx.outside() && self.adcs[0].is_for_dma() && self.adcs[1].fifo.is_empty() {
            return refused("a DMA burst from ADC12_CDR of more results than there are");
        }
        let master = self.adcs[0].result_take(cx)?;
        if self.adcs[0].is_over {
            let started = self.adcs[1].groups[REGULAR].started;
            let fifo = std::mem::take(&mut self.adcs[1].fifo);
            self.adcs[1].stop(REGULAR, cx);
            self.adcs[1].groups[REGULAR].started = started;
            self.adcs[1].fifo = fifo;
        }
        let slave = self.adcs[1].result_pop(cx)?;
        if self.adcs[0].is_over {
            self.adcs[1].fifo.clear();
        }
        Ok(if self.ccr() & DAMDF == DAMDF {
            (slave & 0xFF) << 8 | master & 0xFF
        } else {
            slave << 16 | master & 0xFFFF
        })
    }

    // ---- registers ----

    /// Have ADC2 share what it does in a dual mode.
    fn settings_share(&mut self) {
        if self.dual().is_on() {
            self.adcs[1].cfgr1 = self.adcs[1].cfgr1 & !SHARED | self.adcs[0].cfgr1 & SHARED;
        }
    }

    fn ccr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let bits = CCR_BITS | if self.adcs.len() > 1 { DUAL_BITS } else { 0 };
        let dual = Dual::of(value).filter(|_| value & DAMDF != 0b01 << 14);
        let (Some(dual), false, 0) = (dual, Common::is_reserved(value), value & !bits) else {
            return refused(RESERVED[0]);
        };
        // "The software is allowed to write" them "only when the ADCs are
        // disabled", but this changes nothing. Embassy does so for ADC2.
        if value == self.ccr() {
            return Ok(());
        }
        for adc in &self.adcs {
            adc.disabled_check()?;
        }
        for adc in &mut self.adcs {
            adc.common.set(value, cx.time());
            adc.dual = dual;
        }
        self.settings_share();
        Ok(())
    }

    /// The ADC that has the register at `offset`, and the offset from its base.
    fn adc_at(&self, offset: u32) -> Option<(usize, u32)> {
        let index = (offset >> 8) as usize;
        (index < self.adcs.len()).then_some((index, offset & 0xFF))
    }

    fn register_write(
        &mut self,
        offset: u32,
        mut value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match (self.adc_at(offset), offset) {
            (Some((index, reg::CR)), _) => self.cr_write(index, value, cx),
            (Some((index, reg::CFGR1)), _) => {
                if index == 1 && self.dual().is_on() {
                    value = value & !SHARED | self.adcs[0].cfgr1 & SHARED;
                }
                self.adcs[index].cfgr1_write(value)?;
                self.settings_share();
                Ok(())
            }
            (Some((index, offset)), _) => self.adcs[index].register_write(offset, value, cx),
            (None, reg::CCR) => self.ccr_write(value, cx),
            // Read-only.
            (None, reg::CSR | reg::CDR | reg::CDR2) if self.adcs.len() > 1 => Ok(()),
            _ => Err(self.adcs[0].names.no_model(offset)),
        }
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match (self.adc_at(offset), offset) {
            (Some((index, offset)), _) => self.adcs[index].register_read(offset, cx),
            (None, reg::CCR) => Ok(self.ccr()),
            (None, reg::CSR) if self.adcs.len() > 1 => {
                Ok(self.adcs[1].status() << 16 | self.adcs[0].status())
            }
            (None, reg::CDR) if self.adcs.len() > 1 => self.results_take(cx),
            (None, reg::CDR2) if self.adcs.len() > 1 => {
                refused("ADC12_CDR2, whose data alternate between ADC1 and ADC2")
            }
            _ => Err(self.adcs[0].names.no_model(offset)),
        }
    }

    /// Check an access to the register at `offset`.
    fn access_check(&self, offset: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let index = self.adc_at(offset).map_or(0, |(index, _)| index);
        self.adcs[index].access_check(cx)
    }
}

const OVERLAP: &str =
    "ADC1 and ADC2 interleaved so that one begins while the other samples (DELAY, SMPx)";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = (addr & !3) - self.base;
        self.access_check(offset, cx)?;
        self.catch_up(cx)?;
        let word = self.noting(cx.cycle, |regs| regs.register_read(offset, cx))?;
        self.catch_up(cx)?;
        let (mask, shift) = lanes(addr, size);
        Ok((word & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = (addr & !3) - self.base;
        self.access_check(offset, cx)?;
        if size != Size::Word {
            let index = self.adc_at(offset).map_or(0, |(index, _)| index);
            return refused(both!("a byte or half-word write to an ", " register")[index]);
        }
        self.catch_up(cx)?;
        self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx))?;
        self.catch_up(cx)?;
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let is_stop = mode.is_some() && cx.shared::<Shared>().standby.is_none();
        for adc in self.adcs.iter().filter(|_| is_stop) {
            adc.stop_check()?;
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        for (adc, initial) in self.adcs.iter_mut().zip(&initial.adcs) {
            adc.reset(initial, cx)?;
        }
        (self.turn, self.interrupted_before, self.changed_at) = (0, false, 0);
        Ok(())
    }
}
