//! What the ADC makes of its codes: the resolution and the alignment, and the
//! PY32L090's oversampler, offsets and gain. Sections are those of the PY32L090
//! Reference Manual (Chinese) V0.2 ("RM") unless they say otherwise.

use super::*;

impl Traits {
    /// Whether the ADC has an oversampler, offsets and a gain.
    pub(super) fn corrects(&self) -> bool {
        self.cfgr2 & ROVSE != 0
    }
}

impl Regs {
    /// Whether the oversampler adds up the conversions of `group`.
    pub(super) fn is_oversampled(&self, group: usize) -> bool {
        self.cfgr2 & [ROVSE, JOVSE][group] != 0
    }

    /// Start the sum of the regular channel over, which a change of the
    /// settings does.
    pub(super) fn oversampler_clear(&mut self) {
        let group = &mut self.groups[REGULAR];
        (group.samples, group.sum) = (0, Some(0));
    }

    /// Do what an injected start does to the oversampling of a regular channel.
    ///
    /// Section 12.3.25.5: with ROVSM clear it goes on after the injected
    /// conversions, and with ROVSM set it starts over, as it does with JOVSE
    /// (section 12.3.25.7). So it does with TROVS, and the conversion that the
    /// start resets is not repeated (section 12.3.25.8 and figure 12-25).
    pub(super) fn oversampler_interrupt(&mut self) {
        if self.cfgr2 & (ROVSM | JOVSE | TROVS) != 0 {
            self.oversampler_clear();
        }
        if self.cfgr2 & TROVS != 0 {
            self.groups[REGULAR].left = 0;
        }
    }

    /// Check the settings of the oversampler for a start of `group`.
    pub(super) fn oversampler_check(&self, group: usize) -> Result<(), PeripheralFault> {
        let oversampled = self.cfgr2 & (ROVSE | JOVSE);
        if self.has(JAUTO) && !matches!(oversampled, 0 | 0b11) {
            return undefined("JAUTO in ADC_CFGR with only one of ROVSE and JOVSE");
        }
        if self.cfgr2 & TROVS == 0 {
            return Ok(());
        }
        if self.has(CONT) {
            return undefined("TROVS in ADC_CFGR2 together with CONT");
        }
        // The table of section 12.3.25.10 has no TROVS with JOVSE, but section
        // 12.3.25.9 has it with JAUTO.
        if oversampled != ROVSE
            || self.has(DISCNUM)
            || group == REGULAR && !self.is_triggered(REGULAR)
        {
            return refused(
                "TROVS in ADC_CFGR2 without ROVSE or a hardware trigger, or with JOVSE or DISCNUM",
            );
        }
        Ok(())
    }

    /// Report what section 3.2 of Puya's application note AN1112 V1.1 rules out
    /// for injected conversions.
    pub(super) fn an1112_check(&self, cx: &mut BusCx) {
        let mut report = |by| cx.report(Finding::erratum(cx.time(), by));
        if self.has(DISCEN) && self.has(AUTDLY) {
            report("injected conversions with DISCEN and AUTDLY (AN1112 section 3.2)");
        }
        if self.is_triggered(INJECTED) {
            return;
        }
        if !self.has(CONT) {
            report("JADSTART by software with CONT clear (AN1112 section 3.2)");
        }
        if self.groups[INJECTED].waits {
            report("JADSTART with AUTDLY before JEOS is cleared (AN1112 section 3.2)");
        }
    }

    /// Take a code of `group`. What the conversions of its channel add up to
    /// once they are all there, which is None if one of them is not known.
    pub(super) fn oversample(&mut self, group: usize, code: Option<u16>) -> Option<Option<u32>> {
        let fewer = 2 * self.res();
        let code = code.map(|code| u32::from(code >> fewer));
        if !self.is_oversampled(group) {
            return Some(code);
        }
        let ratio = 2 << ((self.cfgr2 & OVSR) >> 2);
        let is_triggered = group == REGULAR && self.cfgr2 & TROVS != 0;
        let group = &mut self.groups[group];
        group.samples += 1;
        group.sum = group.sum.zip(code).map(|(sum, code)| sum + code);
        if group.samples < ratio {
            if is_triggered {
                // Section 12.3.25.3: each conversion needs its own trigger.
                group.left = 0;
            }
            return None;
        }
        group.samples = 0;
        Some(group.sum.replace(0))
    }

    /// What the data register gets of `sum`, and what the watchdog compares, of
    /// 12 bits.
    pub(super) fn result(&self, job: Job, sum: u32) -> Result<(u16, i64), PeripheralFault> {
        if self.is_oversampled(job.group) {
            let data = self.averaged(sum)?;
            // Section 12.3.25.2: the watchdog compares bits 15 to 4.
            return Ok((data, i64::from(data >> 4)));
        }
        let res = self.res();
        let bits = 12 - 2 * res;
        let (value, is_signed) = self.offset(job.channel, sum.into(), bits)?;
        let value = self.gained(value);
        let compared = value << (12 - bits);
        // The PY32F032's section 14.3.21.1 has 6 bits "aligned on a byte", and
        // figures 12-13 to 12-16 leave a bit for the sign.
        let (shift, most) = match (self.has(ALIGN), is_signed) {
            (false, false) => (0, i64::from(u16::MAX)),
            (false, true) => (0, i64::from(i16::MAX)),
            (true, _) => ([4, 6, 8, 2][res] - usize::from(is_signed), (1 << bits) - 1),
        };
        if value > most {
            return undefined("a result of the ADC that the gain makes too large for ALIGN");
        }
        Ok(((value << shift) as u16, compared))
    }

    /// The sum of the oversampler, shifted, rounded and cut to 16 bits: section
    /// 12.3.25.
    fn averaged(&self, sum: u32) -> Result<u16, PeripheralFault> {
        let shift = (self.cfgr2 & OVSS) >> 5;
        let value = (sum + (1 << shift >> 1)) >> shift;
        if self.cfgr2 & GCOMP == 0 {
            return Ok(value as u16);
        }
        // Section 12.3.22.3 has the gain after the shift, and no document what
        // is cut off first.
        u16::try_from(value)
            .and_then(|value| u16::try_from(self.gained(value.into())))
            .or_else(|_| refused("a result of the oversampler above 16 bits with GCOMP"))
    }

    /// `value` with the offset of `channel` taken off, and whether it has a
    /// sign: sections 12.3.22.2 and 12.3.22.4.
    fn offset(
        &self,
        channel: usize,
        value: i64,
        bits: usize,
    ) -> Result<(i64, bool), PeripheralFault> {
        let guards = |ofr: u32| ofr & OFFSET_EN != 0 && (ofr & OFFSET_CH) >> 25 == channel as u32;
        let Some(&ofr) = self.ofr.iter().find(|&&ofr| guards(ofr)) else {
            return Ok((value, false));
        };
        let (offset, fewer) = (i64::from(ofr & OFFSET), 12 - bits);
        if offset & ((1 << fewer) - 1) != 0 {
            return undefined("an offset in ADC_OFRx with bits below the resolution");
        }
        let (offset, most) = (offset >> fewer, (1 << bits) - 1);
        let value = if self.ofr[0] & OFFSETPOS != 0 { value + offset } else { value - offset };
        if self.ofr[0] & SATEN != 0 {
            return Ok((value.clamp(0, most), false));
        }
        if value > most {
            return undefined(
                "a result of the ADC above its full scale with OFFSETPOS but no SATEN",
            );
        }
        Ok((value, true))
    }

    /// `value` times the gain, if that is on, rounded: section 12.3.22.3.
    fn gained(&self, value: i64) -> i64 {
        if self.cfgr2 & GCOMP == 0 {
            return value;
        }
        (value * i64::from(self.gcomp) + (1 << 11)) >> 12
    }

    /// The pin that `channel` is measured against with DIFF_EN: section 12.3.2
    /// has pairs for channels 0, 1 and 17.
    pub(super) fn negative(&self, channel: usize, cx: &BusCx) -> Option<NetId> {
        if self.ccr & DIFF_EN == 0 || !matches!(channel, 0 | 1 | 17) {
            return None;
        }
        let (port, pin) = self.pin(channel + 1)?;
        Some(cx.shared::<Shared>().inputs[&port].pads[pin].net)
    }
}
