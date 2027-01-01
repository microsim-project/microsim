//! The real-time clock, RTC, of the STM32C0, the STM32G0, the STM32F3, the
//! STM32F4 and the STM32U5: RM0490 rev 6 chapter 24, RM0444 rev 6 chapter 30,
//! RM0316 rev 10 chapter 27, RM0383 rev 4 chapter 17 and RM0456 rev 7 chapter
//! 63.
//!
//! The sections cited are RM0490's, unless they say otherwise.
//!
//! A calendar of sub-seconds, seconds, minutes, hours, week day, date, month
//! and year, in BCD, counted from RTCCLK through two prescalers, with one
//! alarm.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work the calendar out from RTCCLK's edges
//! when asked, as the IWDG does its counter, and the function wakes when the
//! alarm matches, to raise ALRAF and the interrupt.
//!
//! RTCCLK is the LSI or the LSE, while RCC_CSR1 selects and enables it (see
//! [`crate::rcc::RtcDomain`]). Every PREDIV_A + 1 edges of it are a tick of
//! ck_apre, which counts the sub-second counter SS down. A tick at SS = 0
//! loads it with PREDIV_S and adds a second to the calendar (section
//! 24.3.4). The calendar knows the length of each month and leap years,
//! every fourth year from 00 (section 24.2), and stops at its largest value,
//! 99-12-31 23:59:59 (section 24.6.2). The week day steps with the date.
//!
//! Setting INIT in RTC_ICSR stops the calendar, and INITF rises at the second
//! RTCCLK edge after the write: then RTC_TR, RTC_DR, RTC_PRER and RTC_CR's
//! FMT take writes. Clearing INIT loads the calendar from RTC_TR and RTC_DR,
//! with SS at PREDIV_S, and it counts again from the fourth RTCCLK edge after
//! the write (section 24.3.7).
// TODO: measure on hardware: the edges at which INITF rises, at which the
// calendar stops after INIT is set (the model: at INITF), and from which it
// counts again; and whether RTC_PRER really needs "two separate write
// accesses" (section 24.6.5), which the model does not ask for.
//!
//! RTC_SSR, RTC_TR and RTC_DR read shadow registers, copied from the
//! calendar at every RTCCLK edge while it counts, each copy setting RSF
//! (sections 24.3.5 and 24.3.8). Reading RTC_SSR or RTC_TR keeps the higher
//! registers as they were until RTC_DR is read. With BYPSHAD they read the
//! calendar itself, and RSF stays clear.
//!
//! In Stop mode the calendar counts and no copy is made. Then "the shadow
//! registers are updated after up to 4 RTCCLK periods" (section 24.3.5), the
//! model: at the fourth edge. Until then they read as before Stop mode, and
//! RSF stays set, unless firmware clears it after the wake-up and waits for
//! it, as section 24.3.8 tells it to.
// TODO: measure on hardware: how often the shadow registers are copied.
// Sections 24.3.5 and 24.3.8 say every RTCCLK cycle, and RTC_CR's BYPSHAD
// "once every two RTCCLK cycles". The model copies at every edge. And at
// which edge after Stop mode the first copy is made.
//!
//! Alarm A compares the fields of RTC_ALRMAR that its MSKx bits do not mask
//! with the calendar, and the low MASKSS bits of RTC_ALRMASSR with SS: at
//! each tick of ck_apre, or at each new second with MASKSS = 0 (section
//! 24.6.14). A match sets ALRAF, and ALRAF with ALRAIE requests the
//! interrupt. That goes to the NVIC directly, and wakes the chip from Stop
//! mode if EXTI_IMR1 unmasks EXTI's line 19 (sections 5.3 and 14.3.2). If
//! EXTI_EMR1 does, the request sends the core an event as it rises. Stop
//! mode is a fault while both mask the line and the alarm could request its
//! interrupt, and while it does request it without waking the core, which
//! aborts the entry on the chip (table 28, note 2). ALRAWF rises at the second
//! RTCCLK edge after ALRAE is cleared.
// TODO: measure on hardware: when ALRAWF rises, how long after a write RTC_CR
// takes effect ("around 2 RTCCLK clock cycles", section 24.3.7: the model
// takes ALRAE and ALRAIE at once), and how soon CALRAF clears ALRAF (the
// model: at once).
//!
//! The registers that take writes only after the keys 0xCA and 0x53 in
//! RTC_WPR ignore writes without them, as on the chip (section 24.3.7). The
//! RTC is in the RTC domain, which a power-on reset or RCC_CSR1's RTCRST
//! resets.
//!
//! Sources disagree on what a system reset does to the C0's. Section 24.3.9
//! keeps the calendar and most registers. ES0568 rev 4 section 2.7.3, of both
//! revisions: "The system reset unduly resets the RTC registers. As a
//! consequence, the RTC calendar and the configuration contents are lost." The
//! model follows the errata sheet, whatever caused the reset. RCC_CSR1 is not
//! an RTC register, and keeps RTCCLK running.
// TODO: measure on hardware: whether RCC_CSR1 survives a system reset, and
// whether the calendar counts on from its reset value after one.
//!
//! Not modelled, and a fault: accesses narrower than a word, which section
//! 24.6 rules out, accesses with RTCAPBEN clear or while RTCRST holds the
//! domain in reset, and PCLK below twice RTCCLK (section 24.3.4), or below
//! seven times it for a shadow register (section 24.3.8). So are the C0's
//! timestamp (TSE), smooth calibration (RTC_CALR), shifts (RTC_SHIFTR),
//! reference clock detection (REFCKON), ADD1H and SUB1H, and the outputs
//! (OSEL, COE, OUT2EN). So are a time or date that is not one, writing
//! RTC_TR, RTC_DR, RTC_PRER or FMT outside initialisation mode or the alarm
//! registers while ALRAWF is clear, which the manual rules out, an alarm on
//! the seconds with PREDIV_S below 3 (section 24.3.6), a system reset in
//! initialisation mode, and reading the calendar or enabling the alarm while
//! RTCCLK runs on a calendar not initialised since the RTC's reset, whose start
//! the model does not know.
//!
//! The model counts RTCCLK's edges from its oscillator's start, and cannot
//! follow RTCCLK stopping or changing while it waits for them: while the
//! calendar or the wakeup timer counts, or INITF or a write flag is to rise.
//! The RTC tells RCC so in [`Shared::rtc_needs_clock`], and RCC refuses such a
//! change of RCC_CSR1. A reset that stops the HSE then is a fault too.
//!
//! ES0568 rev 4 section 2.7.1 and ES0418 rev 6 section 2.10.1: setting INIT
//! again one to two RTCCLK cycles after clearing it is an erratum, which the
//! model reports. INITF rises at once then.
//!
//! # The STM32G071
//!
//! The G071's RTC has alarm B too, which is as alarm A. WUTWF in RTC_ICSR is
//! a flag, where the C0 has a reserved bit that reads 1. ALRAWF and ALRBWF
//! fall while their alarm is enabled or in initialisation mode (RM0444 rev 6
//! section 30.6.4), but on a revision B STM32G071 on a NUCLEO-G071RB both
//! read 1 throughout, and RTC_ALRMAR and RTC_ALRMBR ignored a write while
//! their alarm was enabled. The model follows the chip. A write to
//! RTC_ALRMASSR or RTC_ALRMBSSR then, which was not measured, is a fault.
//!
//! A write of INIT or ALRxE is taken at the first RTCCLK edge at least 15
//! cycles of the bus clock after it, as on a revision B STM32G071 on a
//! NUCLEO-G071RB at PCLK of 16 MHz and of 4 MHz. INITF rises at the edge
//! after that one, and the alarm catches the ticks of ck_apre after it.
//!
//! Its calendar ticks on RTCCLK's falling edges, as on that chip. After INIT
//! is cleared, with the edge s taking the write, ck_apre ticks at s + 0.5 +
//! j (PREDIV_A + 1) for j from 1, where RM0444 rev 6 section 30.3.10 has it
//! count "after 4 RTCCLK clock cycles". After INIT is set, the last tick is
//! at s + 0.5. An alarm's flag rises at the rising edge after its tick, and
//! the shadow registers change with the calendar, as the chip showed. A
//! single write of RTC_PRER takes. The model keeps TAMP's prescaler and the
//! timestamp on the rising edges that the calendar's ticks come before,
//! which no measurement has settled.
//!
//! A system reset leaves the calendar counting and keeps the registers, but
//! for the shadow registers, INIT, INITF and RSF (RM0444 section 30.3.10).
//!
//! Its registers are in the RTC domain, behind PWR_CR1's DBP (RM0444 sections
//! 4.1.2 and 30.3.8). A write to any of them while DBP is clear is a fault, as
//! the manual does not say what comes of it.
// TODO: measure on hardware: whether DBP protects RTC_WPR and RTC_SCR too, and
// whether a write without it is ignored.
//!
//! The domain keeps its supply in Standby and Shutdown, where the calendar
//! counts on and no copy to the shadow registers is made (RM0444 section
//! 30.3.5). The model has the first one as after Stop mode. An interrupt
//! request wakes the chip through PWR's internal wake-up line (sections 4.3.10
//! and 30.4).
//!
//! The wakeup timer counts edges of ck_wut, which is RTCCLK divided by 2, 4, 8
//! or 16, or ck_spre, the calendar's seconds (RM0444 section 30.3.7). The
//! manual has the first WUTF "between WUT and (WUT + 1) ck_wut cycles after
//! WUTE is set" (section 30.6.6), and WUTWF clear in initialisation mode
//! (section 30.6.4). The model follows a revision B STM32G071 on a
//! NUCLEO-G071RB instead. With the edge s taking WUTE, as INIT is taken, the
//! divider restarts at s, and WUTF rises at the falling edge s + (WUT + 1)
//! div + 1.5, and every (WUT + 1) div from there on. Counting ck_spre, it
//! counts the seconds that roll over from s + 1.5 on, and WUTF rises at the
//! rising edge after the (WUT + 1)th, then every WUT + 1 seconds. A WUTF that
//! firmware has not cleared by then stays set. WUTWF falls at s + 1 after WUTE
//! is set and rises at s + 1 after it is cleared, and stays set in
//! initialisation mode. RTC_WUTR and WUCKSEL take writes while WUTE is clear
//! and WUTWF set, or in initialisation mode, and RTC_WUTR ignores them while
//! WUTWF is clear and WUTE set.
//!
//! TIM16's TI1 may read the wakeup timer's signal, [`WAKE_UP`], which is
//! high while WUTF is set. RM0444 section 5.2.16 says it "requires to enable
//! the RTC interrupt", but a revision B STM32G071 on a NUCLEO-G071RB captures
//! each rise of WUTF with WUTIE clear and EXTI's line 19 masked. A WUTF that
//! is not cleared makes no further edge.
//!
//! Not modelled, and a fault: the wakeup timer counting ck_spre while the
//! calendar does not count, WUT 0 with RTCCLK divided by 2, which is forbidden,
//! clearing WUTF less than 1.5 RTCCLK periods before it rises again, which the
//! manual rules out, and a write of RTC_WUTR after WUTE is set while WUTWF
//! still reads 1, which was not measured. So is the timestamp of the switch to
//! VBAT (ITSE).
//!
//! The outputs RTC_OUT1 and RTC_OUT2 carry TAMPALRM, the output of the alarms,
//! the wakeup timer and the tamper flags, and the calibration clock CALIB:
//! see [`output`].
//!
//! The timestamp input RTC_TS is on the pad that the chip's description gives
//! it, PC13 on the G071 (DS12232 rev 5 table 12). While TSE is set, the RTC has
//! the pad as an input, as TAMP has a tamper input's (see [`crate::tamp`]): the
//! port's output and pulls do not act on it, but IDR and EXTI still read it.
//! The detection sees the pin's level, inverted by TSEDGE, and while TSE is
//! clear sees it as low, unless the pad is in the RTC domain (RM0444 section
//! 4.1.2). A rise of that level while TSE is set is an event. A revision B
//! STM32G071 on a NUCLEO-G071RB lets go of PC13 as TSE is set, and stamps
//! nothing as TSE is set with PC13 high.
//!
//! At the second tick of ck_apre after an event, the calendar is saved in
//! RTC_TSTR, RTC_TSDR and RTC_TSSSR, and TSF rises: "TSF is set 2 ck_apre
//! cycles after the timestamp event occurs" (section 30.3.14). An event while
//! TSF is set or due sets TSOVF at once, and keeps the stamp. Clearing TSF
//! clears the stamp (sections 30.6.11 to 30.6.13), and TSIE requests the
//! interrupt. The chip above has all of this: TSF at the second tick at
//! PREDIV_A 127 and 0, RTC_TSSSR two less than the SS read before the event,
//! and TSOVF at once, with TSF still clear.
//!
//! With TAMPTS, a tamper event takes a timestamp too, which TAMP tells the RTC
//! of through [`Shared::tamper_events`]. The calendar is saved at the second
//! tick of ck_apre after the event, and at the third, together with the
//! tamper's flag (RM0444 section 31.3.4), TSF rises, or TSOVF while TSF is
//! set. The chip above has it so in edge detection too, and sets TSOVF of a
//! tamper event at the third tick: sources disagree, as section 30.3.14 has
//! "no delay in the setting of TSOVF".
// TODO: measure on hardware the timestamp of a tamper event with filtering
// (the model: as in edge detection, from the last sample).
//!
//! Not modelled, and a fault: TSE or TAMPTS while the calendar does not count,
//! a change of TSEDGE while TSE is set, which section 30.6.7 rules out, and
//! initialisation mode while TSE or TAMPTS is set or a timestamp is due.
//!
//! # The STM32F3
//!
//! The F3's RTC has the calendar, alarm B and the wakeup timer of the G0's, in
//! a register map of its own (RM0316 rev 10 section 27.6.20). RTC_ISR is
//! RTC_ICSR with RTC_SR's flags from bit 8, and writing 0 to a flag clears it
//! (section 27.6.4). The flags take writes without the keys in RTC_WPR, and
//! INIT and RSF only with them (section 27.3.7). The backup registers
//! RTC_BKPxR, as many as the description gives, take writes without the keys
//! too. The RTC domain keeps them over a system reset, and an RTC domain reset
//! clears them (section 27.6.19).
//!
//! Every write needs PWR_CR's DBP, and one without it is a fault (section
//! 27.3.7). A system reset is as on the G0 (section 27.3.9). PCLK1 has to be at
//! least RTCCLK, and seven times it to read a shadow register (section 27.3.8).
//!
//! The interrupt requests are not the core's lines but signals to EXTI:
//! [`ALARM_REQUEST`] while ALRAF or ALRBF is set with its interrupt enable,
//! on line 17, [`TAMP_STAMP_REQUEST`] on line 19 and [`WKUP_REQUEST`], WUTF
//! with WUTIE, on line 20. EXTI has their vectors and sets their pending bits
//! on the edges it selects (section 27.5 and table 82).
//!
//! Its timing is the manual's, as the C0's: INITF at the second RTCCLK edge
//! after INIT is set, the calendar counting from the fourth after it is
//! cleared, ALRxWF clear while their alarm is enabled or in initialisation
//! mode. The wakeup timer's first WUTF comes (WUT + 1) ck_wut cycles and two
//! RTCCLK edges after the edge that takes WUTE: "The first assertion of WUTF
//! occurs (WUT+1) ck_wut cycles after WUTE is set" (section 27.6.6), and "Each
//! change of the RTC_CR register is taken into account after around 2 RTCCLK
//! clock cycles" (section 27.3.7).
// TODO: measure on hardware: the F3's RTC timing, as on the G0: INITF, the
// calendar's start, ALRxWF, WUTWF and the first WUTF.
//!
//! The timestamp input RTC_TS, the tamper input RTC_TAMP1 and the output
//! RTC_OUT are on PC13, RTC_TAMP2 on PA0 and RTC_TAMP3 on PE6 (DocID026415 rev
//! 5 table 13). "TSF is set 2 ck_apre cycles after the time-stamp event
//! occurs", and "There is no delay in the setting of TSOVF" (section 27.3.13).
//! As on the G0, TSE set at the pin's active level takes no timestamp.
// TODO: measure on hardware: whether it does on the F3.
//!
//! RTC_TAFCR sets the tamper inputs up, whose detection is that of the G0's
//! TAMP (see [`crate::tamp`]) but for this: an input enabled at its active
//! level is an event in edge detection too (section 27.3.14). TAMPxF rises at
//! once in edge detection, and three ticks of ck_apre after the event with
//! filtering, or with TAMPTS, together with TSF. An event clears the backup
//! registers, which take no writes while a TAMPxF is set (section 27.6.19).
//! TAMPIE requests the interrupt on the timestamp's line.
// TODO: measure on hardware: the first sample after an input is enabled (the
// model: 30 edges, as measured on the G0).
//!
//! The output carries RTC_ALARM, with OSEL, or RTC_CALIB, with COE: see
//! [`output`].
//!
//! Not modelled, and a fault: RTC_TAFCR's control of PC13 to PC15, HSE/32 as
//! RTCCLK, which RCC refuses, a write to RTC_WUTR while WUTE is set, which
//! section 27.3.7 rules out, a change of a tamper input's TAMPxTRG or of the
//! filter while it is enabled, which section 27.6.16 rules out, RTC_TS on the
//! pin of a tamper input with filtering without TAMPTS, which section 27.3.13
//! rules out, and Stop and Standby mode, which RCC refuses too.
//!
//! # The STM32F4
//!
//! The F4's RTC is the F3's, with 20 backup registers and RTC_CALIBR at 0x18
//! (RM0383 rev 4 section 17.6.21). Its requests are on EXTI's lines 17, 21 and
//! 22 (section 17.5). INITF comes after "1 to 2 RTCCLK clock cycles" (section
//! 17.3.5). The calendar and the wakeup timer count as the G0's, on RTCCLK's
//! falling edges. On an STM32F411RET6, the first tick of ck_apre came 1.4
//! RTCCLK cycles and a period of it after INIT was cleared, where section
//! 17.3.5 has it count "after 4 RTCCLK clock cycles". The first WUTF came WUT +
//! 1 ck_wut and 1.5 to 2.3 RTCCLK cycles after WUTE. The shadow registers are
//! copied at every RTCCLK cycle there, as section 17.3.6 has it, and not at
//! every other, as sections 17.3.2 and 17.6.3 have it.
//!
//! The backup registers take bytes and half-words. A write of one is repeated
//! over the word, as on that chip: 0xAA becomes 0xAAAA_AAAA.
//!
//! The timestamp is the G0's, on PC13. "TSF is set 2 ck_apre cycles after the
//! timestamp event occurs", and "There is no delay in the setting of TSOVF"
//! (section 17.3.12). Its pin is in the backup domain, and so, as on the G0,
//! TSE set at the pin's active level takes no timestamp, which an
//! STM32F411RET6 showed for a rising edge.
//!
//! The tamper input and the output are the F3's, with RTC_TAMP1 and RTC_OUT on
//! PC13 and no others (section 8.3.15). But enabling the input at its active
//! level is no event in edge detection. Section 17.3.13 has it that "a tamper
//! event is detected as soon as TAMPERx is enabled", but an STM32F411RET6 sets
//! no flag, for either edge. The manual gives no latency for TAMP1F, and the
//! model has the F3's. On that chip the flag came 9.2 ms after the second of
//! two samples with filtering, which is three ticks of a ck_apre of 256 Hz.
// TODO: measure on hardware: the F4's latency of TAMP1F with TAMPTS.
//!
//! Three errata of ES0287 rev 6 are findings. By section 2.8.1, disabling a
//! tamper input in edge detection of a falling edge while its pin is high is a
//! false tamper event. The others are INIT set again too soon (section
//! 2.8.4), and section 2.8.2. By that, reading RTC_SSR or RTC_TR "one APB clock
//! period before the shadow registers are updated" may not keep the higher
//! registers. The model does not keep them then, and reports it if the copy
//! changes them. An interrupt masked by another on the same line (section
//! 2.8.3) comes of EXTI's line seeing one edge.
//!
//! The smooth calibration of RTC_CALR is in [`calibration`].
//!
//! Not modelled, and a fault: the coarse calibration of RTC_CALIBR and DCE,
//! CALP with CALW8 or CALW16, the smooth calibration with CALIB, a write of
//! RTC_CALR while the calendar does not count, RECALPF is set, the tamper input
//! filters or a timestamp is due, initialisation mode while RECALPF is set, and
//! what the F3's does not have.
//!
//! # The STM32U5
//!
//! The U5's RTC has the registers of the G0's, and RTC_ALRABINR and
//! RTC_ALRBBINR for binary mode, whose SS\[14:0\] are those of RTC_ALRMASSR and
//! RTC_ALRMBSSR (RM0456 rev 7 sections 63.6.24 and 63.6.25). It is on APB3, in
//! the backup domain behind PWR_DBPR's DBP, and a system reset is as on the G0
//! (section 63.3.13).
//!
//! RTC_SECCFGR and RTC_PRIVCFGR, and the bits that they hide, are those of
//! `crate::trustzone`. The flags of secure functions are in RTC_SMISR and
//! request RTC_S, and the keys for RTC_WPR count only with the rights to what
//! they unlock (sections 63.3.4, 63.3.5 and 63.3.11). With TrustZone off,
//! nothing is secure.
//!
//! RTC_WUTR and the alarms' registers take writes without the keys in RTC_WPR,
//! as their sections do not call them write protected, where those of the G0
//! do. Of RTC_ICSR only INIT, BIN and BCDU need the keys, and of RTC_CR only
//! FMT, SUB1H, ADD1H and REFCKON (section 63.3.11). Its RTC_ICSR has no ALRAWF
//! and ALRBWF. The alarms' registers "can be written only when ALRAE is reset",
//! and RTC_WUTR only while WUTWF is set (sections 63.6.6 and 63.6.16 to
//! 63.6.19). Other writes are faults.
//!
//! Its timing is the manual's, as the F3's. INITF is set "around 2 RTCCLK
//! cycles after INIT bit is set", the calendar counts "after 4 RTCCLK clock
//! cycles", and WUTWF follows WUTE "around 1 ck_wut + 1 RTCCLK cycles" later,
//! or with ck_spre "up to 1 ck_apre + 1 RTCCLK cycles" (section 63.3.11). The
//! first WUTF comes "between WUT and (WUT + 2) ck_wut cycles after WUTE is set"
//! (section 63.6.6).
// TODO: measure on hardware: the U5's RTC timing, as the F3's, and whether its
// alarm registers take writes without the keys. ES0587 rev 6 section 2.14.4 has
// seldom wrong reads of the shadow registers, which the model does not have.
//!
//! In binary mode SS counts down with 32 bits and the calendar stands, and in
//! mixed mode it counts too, a second each time the bits of SS that BCDU gives
//! reach 0 (section 63.3.6). An alarm compares up to all 32 bits, and in binary
//! mode nothing else. SSRUF tells of the underflow of SS, unless an alarm with
//! SSCLR has it count from 0xFFFF_FFFF to its value only. If that alarm is
//! switched off at its value, SS counts on, as ES0587 rev 6 section 2.14.2 has
//! it of a changed RTC_ALRxBINR.
//!
//! A write of RTC_SHIFTR adds SUBFS to SS at the second tick of ck_apre, with
//! ADD1S a second too, and ADD1H and SUB1H change the hour with the next
//! second. An alarm on what they bring the calendar to sets its flag. ALRAFCLR
//! and ALRBFCLR have hardware clear an alarm's flag after a tick of ck_apre,
//! and WUTOCLR has it clear WUTF as the wakeup timer reaches that value.
//!
//! The timestamp and the outputs are the G0's, on PC13 and PB2, and the smooth
//! calibration the F4's, with LPCAL: see [`calibration`]. A transition on PC13
//! while the LSE runs from a crystal is a finding of RCC's, by ES0587 rev 6
//! section 2.2.1. ITSE can be set, but nothing sets ITSF, as the model never
//! switches to VBAT.
// TODO: measure on hardware: all of the above.
//!
//! Not modelled, and a fault: the reference clock (REFCKON), privileged access
//! only (RTC_PRIVCFGR), ADD1H and SUB1H in binary mode, in the last second of
//! an hour, or of ADD1H at 23 h, and a shift while the wakeup timer counts
//! ck_spre or CALIB is at 1 Hz, while SS\[15\] is set, or in mixed mode
//! SS\[BCDU+8\], or one that sets the latter. So are initialisation mode, a
//! write of RTC_CALR and another change while one of these is to come, SSCLR
//! outside binary mode, in both alarms or while the wakeup timer counts SS, and
//! an alarm in binary mode with MASKSS at 0.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Rights, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use self::calibration::{CALP, CALR_BITS, CALW8, CALW16, Calibration, LPCAL, calr_stuck};
use crate::apb::Word;
use crate::clocks::{Apb, apb_of};
use crate::exti::DirectLine;
use crate::gate::Gate;
use crate::oscillator::Oscillator;
use crate::rcc::{RTC_DOMAIN_RESET, RtcClock, RtcDomain};
use crate::tamp::TAMPFLT;
use crate::tamp::input::{Found, Inputs, Setup};
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Pin, Shared, pwr,
};

pub mod reg {
    pub const TR: u32 = 0x00;
    pub const DR: u32 = 0x04;
    pub const SSR: u32 = 0x08;
    pub const ICSR: u32 = 0x0C;
    pub const PRER: u32 = 0x10;
    pub const WUTR: u32 = 0x14;
    pub const CR: u32 = 0x18;
    pub const WPR: u32 = 0x24;
    pub const CALR: u32 = 0x28;
    pub const SHIFTR: u32 = 0x2C;
    pub const TSTR: u32 = 0x30;
    pub const TSDR: u32 = 0x34;
    pub const TSSSR: u32 = 0x38;
    pub const ALRMAR: u32 = 0x40;
    pub const ALRMASSR: u32 = 0x44;
    pub const ALRMBR: u32 = 0x48;
    pub const ALRMBSSR: u32 = 0x4C;
    pub const SR: u32 = 0x50;
    pub const MISR: u32 = 0x54;
    pub const SCR: u32 = 0x5C;
}

/// The bits of RTC_TR, section 24.6.1.
pub const TR_BITS: u32 = 0x007F_7F7F;
/// RTC_TR's PM.
#[cfg(test)]
pub const PM: u32 = 1 << 22;
/// The bits of RTC_DR, section 24.6.2.
pub const DR_BITS: u32 = 0x00FF_FF3F;
/// RTC_DR after power-on: Monday, 00-01-01.
pub const DR_RESET: u32 = 0x0000_2101;

// RTC_ICSR, section 24.6.4.
pub const ALRAWF: u32 = 1 << 0;
pub const INITS: u32 = 1 << 4;
pub const RSF: u32 = 1 << 5;
pub const INITF: u32 = 1 << 6;
pub const INIT: u32 = 1 << 7;
/// RM0444 rev 6 section 30.6.4.
pub const ALRBWF: u32 = 1 << 1;
/// RM0444 rev 6 section 30.6.4.
pub const WUTWF: u32 = 1 << 2;
/// Bits 2:1 of the C0's, reserved, which read as 1 from power-on, as
/// [`WUTWF`] and [`ALRBWF`] do on RTCs that have them. Writes to them are
/// ignored.
// TODO: measure on hardware: whether writing 0 to them does anything. Section
// 24.6.4 says only "must be kept at reset value".
const ICSR_RESERVED: u32 = WUTWF | ALRBWF;
pub const ICSR_RESET: u32 = ICSR_RESERVED | ALRAWF;

// RTC_PRER, section 24.6.5.
pub const PREDIV_S: u32 = 0x7FFF;
pub const PREDIV_A: u32 = 0x7F << 16;
pub const PRER_RESET: u32 = 0x007F_00FF;

// RTC_CR, section 24.6.6.
pub const TSEDGE: u32 = 1 << 3;
pub const REFCKON: u32 = 1 << 4;
pub const BYPSHAD: u32 = 1 << 5;
pub const FMT: u32 = 1 << 6;
/// The STM32F4's, RM0383 rev 4 section 17.6.3.
pub const DCE: u32 = 1 << 7;
pub const ALRAE: u32 = 1 << 8;
pub const TSE: u32 = 1 << 11;
pub const ALRAIE: u32 = 1 << 12;
pub const TSIE: u32 = 1 << 15;
pub const ADD1H: u32 = 1 << 16;
pub const SUB1H: u32 = 1 << 17;
pub const BKP: u32 = 1 << 18;
pub const COSEL: u32 = 1 << 19;
pub const POL: u32 = 1 << 20;
pub const OSEL: u32 = 0b11 << 21;
pub const COE: u32 = 1 << 23;
/// The STM32U5's, RM0456 rev 7 section 63.6.7. SSRUIE has the bit of the
/// STM32F4's DCE.
pub const SSRUIE: u32 = 1 << 7;
pub const ALRAFCLR: u32 = 1 << 27;
pub const TAMPALRM_PU: u32 = 1 << 29;
pub const TAMPALRM_TYPE: u32 = 1 << 30;
pub const OUT2EN: u32 = 1 << 31;
// The bits that only the G0's has, RM0444 rev 6 section 30.6.7.
pub const WUCKSEL: u32 = 0b111;
pub const ALRBE: u32 = 1 << 9;
pub const WUTE: u32 = 1 << 10;
pub const ALRBIE: u32 = 1 << 13;
pub const WUTIE: u32 = 1 << 14;
pub const ITSE: u32 = 1 << 24;
pub const TAMPTS: u32 = 1 << 25;
pub const TAMPOE: u32 = 1 << 26;
const CR_BITS: u32 = TSEDGE
    | REFCKON
    | BYPSHAD
    | FMT
    | ALRAE
    | TSE
    | ALRAIE
    | TSIE
    | ADD1H
    | SUB1H
    | BKP
    | COSEL
    | POL
    | OSEL
    | COE
    | TAMPALRM_PU
    | TAMPALRM_TYPE
    | OUT2EN;
const G0_CR_BITS: u32 = CR_BITS | WUCKSEL | ALRBE | WUTE | ALRBIE | WUTIE | ITSE | TAMPTS | TAMPOE;

// RTC_WPR's keys, section 24.3.7.
pub const KEY1: u32 = 0xCA;
pub const KEY2: u32 = 0x53;

// RTC_ALRMAR, section 24.6.13.
pub const MSK1: u32 = 1 << 7;
pub const MSK2: u32 = 1 << 15;
pub const MSK3: u32 = 1 << 23;
pub const WDSEL: u32 = 1 << 30;
pub const MSK4: u32 = 1 << 31;

// RTC_ALRMASSR, section 24.6.14.
pub const MASKSS: u32 = 0xF << 24;
/// RTC_ALRMASSR's SS.
const ALARM_SS: u32 = 0x7FFF;
const ALRMASSR_BITS: u32 = MASKSS | ALARM_SS;
/// The STM32U5's MASKSS, and its SSCLR, for binary mode. RM0456 rev 7 section
/// 63.6.17.
pub const U5_MASKSS: u32 = 0x3F << 24;
pub const SSCLR: u32 = 1 << 31;
/// The STM32U5's BIN and BCDU in RTC_ICSR, 0 in BCD mode. RM0456 rev 7 section
/// 63.6.4.
pub const BIN: u32 = 0b11 << 8;
pub const BCDU: u32 = 0b111 << 10;
/// RTC_ICSR's SHPF. RM0456 rev 7 section 63.6.4.
pub const SHPF: u32 = 1 << 3;
/// The STM32U5's WUTOCLR in RTC_WUTR. RM0456 rev 7 section 63.6.6.
pub const WUTOCLR: u32 = 0xFFFF << 16;
/// RTC_SHIFTR's ADD1S and SUBFS. RM0456 rev 7 section 63.6.12.
pub const ADD1S: u32 = 1 << 31;
pub const SUBFS: u32 = 0x7FFF;

// RTC_SR and RTC_SCR, sections 24.6.15 and 24.6.17.
pub const ALRAF: u32 = 1 << 0;
/// RTC_SR's TSF and TSOVF, which RTC_SCR's CTSF and CTSOVF clear.
pub const TSF: u32 = 1 << 3;
pub const TSOVF: u32 = 1 << 4;
const SCR_BITS: u32 = ALRAF | 1 << 3 | 1 << 4;
/// RM0444 rev 6 sections 30.6.18 and 30.6.20.
pub const ALRBF: u32 = 1 << 1;
pub const WUTF: u32 = 1 << 2;
/// RTCAPBAMEN in the STM32U5's RCC_SRDAMR: RM0456 rev 7 section 11.8.45.
pub const RTCAPBAMEN: u32 = 1 << 21;

/// RTC_SR's SSRUF, the STM32U5's. RM0456 rev 7 section 63.6.20.
pub const SSRUF: u32 = 1 << 6;
/// ITSF of RTC_SR.
const ITSF: u32 = 1 << 5;
const G0_SCR_BITS: u32 = SCR_BITS | ALRBF | WUTF | ITSF;

/// RTC_WUTR after an RTC domain reset. RM0444 rev 6 section 30.6.6.
pub const WUTR_RESET: u32 = 0xFFFF;

/// What differs between the families' RTCs.
#[derive(Clone, Copy, Debug)]
pub struct Layout {
    /// How many events it has: alarm A, or alarms A and B and the wakeup timer.
    pub events: usize,
    /// Its registers take writes only while [`Shared::dbp`] is set, and the
    /// fault of a write while it is clear.
    pub dbp: Option<&'static str>,
    /// Its domain keeps its supply in Standby and Shutdown.
    pub in_standby: bool,
    /// It tells PWR of its interrupt request and TAMP of its prescaler and
    /// overflow: see `Signals`.
    pub signals: bool,
    /// Its interrupt requests are signals to lines of EXTI, which has their
    /// vectors: see [`ALARM_REQUEST`]. Otherwise it has its interrupt, and
    /// EXTI a direct line of it.
    pub exti_requests: bool,
    /// The direct line of its interrupt in EXTI, if it has one, and the fault
    /// of Stop mode with that masked.
    pub direct_line: Option<(u32, &'static str)>,
    /// Its interrupt wakes the chip from Stop mode by itself, while
    /// RTCAPBAMEN in [`Shared::srdamr`] is set.
    pub autonomous: bool,
    /// PCLK has to be at least this many times RTCCLK, and the fault of a
    /// PCLK below it.
    pub min_pclk: (u64, &'static str),
    /// A system reset resets it, by an erratum.
    pub lost_at_reset: bool,
    pub cr_bits: u32,
    pub scr_bits: u32,
    /// What names the erratum of INIT set again too soon, if it has it.
    pub init_erratum: Option<&'static str>,
    /// What names the erratum of reading RTC_SSR or RTC_TR an APB cycle before
    /// a copy, which does not keep the higher shadow registers, if it has it.
    pub lock_erratum: Option<&'static str>,
    /// It has a model of the timestamp, TSE.
    pub timestamp: bool,
    /// It has a model of the outputs: see [`output`].
    pub outputs: bool,
    /// It has the tamper inputs, which RTC_TAFCR sets up, and no TAMP.
    pub tafcr: Option<Tafcr>,
    /// Its ALRxWF fall while their alarm is enabled or in initialisation
    /// mode, as the manuals have them. Otherwise they always read 1.
    pub alarm_write_flags: bool,
    /// RTC_WUTR ignores a write while WUTE is set and WUTWF clear, and
    /// RTC_ALRMxR while its alarm is enabled, as on a revision B STM32G071.
    /// Otherwise such a write is a fault.
    pub writes_ignored: bool,
    /// RTC_WUTR, RTC_ALRMxR, RTC_ALRMxSSR and all of RTC_ICSR and RTC_CR take
    /// writes only with the keys in RTC_WPR. Otherwise only the bits of the
    /// latter two that set up or calibrate the calendar need them.
    pub timers_protected: bool,
    /// WUTWF follows WUTE a period of ck_wut later than otherwise, or one of
    /// ck_apre while the wakeup timer counts ck_spre.
    pub slow_wutwf: bool,
    /// The bits of its RTC_ALRMxSSR.
    pub alarm_ssr_bits: u32,
    /// How many cycles of the bus clock before an RTCCLK edge a write of
    /// INIT, ALRxE or WUTE must come for that edge to take it. Otherwise the
    /// first edge after the write takes it, whenever it comes.
    pub write_cutoff: Option<u64>,
    /// Its calendar ticks on RTCCLK's falling edges: the tick the model counts
    /// at an edge comes half a period before it. And it counts from the edge
    /// after the one that takes the clearing of INIT, where otherwise it
    /// counts from the fourth edge after the write.
    pub falling_ticks: bool,
    /// Its backup registers take accesses narrower than a word.
    pub narrow_backup: bool,
    /// The bits of its RTC_CALR, if it has a model of the smooth calibration.
    pub calr_bits: u32,
    /// It has a model of RTC_SHIFTR, and of RTC_CR's ADD1H and SUB1H.
    pub shifts: bool,
    /// How many RTCCLK edges a write of RTC_CR or INIT takes to synchronise,
    /// with the one that takes it: INITF and the write flags follow at the
    /// last.
    pub sync_edges: u64,
}

/// What differs between RTC_TAFCR of the families that have it.
#[derive(Clone, Copy, Debug)]
pub struct Tafcr {
    /// The bits that the manual gives it.
    bits: u32,
    /// What names the erratum of an input disabled in edge detection of a
    /// falling edge, which is an event while its pin is high, if it has it.
    disable_erratum: Option<&'static str>,
    /// Its RTC_ALARM output in open-drain mode needs the GPIO in input mode.
    alarm_needs_input: bool,
    /// An input enabled at its active level is an event in edge detection.
    event_at_enable: bool,
}

// RTC_TAFCR, RM0316 rev 10 section 27.6.16 and RM0383 rev 4 section 17.6.17.
pub const TAMP1E: u32 = 1 << 0;
pub const TAMP1TRG: u32 = 1 << 1;
pub const TAMPIE: u32 = 1 << 2;
/// RTC_TAFCR's TAMPTS, which the STM32G0's RTC_CR has.
pub const TAFCR_TAMPTS: u32 = 1 << 7;
/// TAMPFREQ, TAMPFLT, TAMPPRCH and TAMPPUDIS, in the order of TAMP_FLTCR.
const TAFCR_FILTER: u32 = 0xFF << 8;
/// ALARMOUTTYPE, or PC13VALUE of the STM32F3: RTC_ALARM is push-pull.
pub const ALARMOUTTYPE: u32 = 1 << 18;
/// The F4's TAMP1INSEL and TSINSEL, whose 1 is reserved.
const INSEL: u32 = 0b11 << 16;
/// The F3's TAMP2E, TAMP2TRG, TAMP3E and TAMP3TRG.
const TAMP23: u32 = 0b1111 << 3;
/// The F3's PC13MODE, PC14MODE and PC15MODE, with the last two's VALUE.
const PC_MODES: u32 = 0b11_1110 << 18;
const F4_TAFCR_BITS: u32 =
    TAMP1E | TAMP1TRG | TAMPIE | TAFCR_TAMPTS | TAFCR_FILTER | INSEL | ALARMOUTTYPE;
const F3_TAFCR_BITS: u32 = F4_TAFCR_BITS & !INSEL | TAMP23 | PC_MODES;

/// The flag of tamper input 1 as RTC_SR would have it, 8 below RTC_ISR's
/// TAMP1F. Those of inputs 2 and 3 follow.
const TAMP1F: u32 = 1 << 5;
const TAMPERS: u32 = 0b111 * TAMP1F;

/// The bits of tamper inputs 1 to 3 in RTC_TAFCR `tafcr`, from input 1's bit
/// `first`: TAMP1E, or TAMP1TRG. Those of inputs 2 and 3 are not next to them.
fn tamper_bits(tafcr: u32, first: u32) -> u32 {
    let at = first.trailing_zeros();
    tafcr >> at & 1 | (tafcr >> (at + 3) & 1) << 1 | (tafcr >> (at + 5) & 1) << 2
}

/// What firmware has to give PCLK: twice RTCCLK, RM0490 rev 6 section 24.3.4
/// and RM0444 rev 6 section 30.3.10.
const TWICE_RTCCLK: (u64, &str) = (2, "PCLK below twice RTCCLK, which the manual rules out");

pub const C0: Layout = Layout {
    events: 1,
    dbp: None,
    in_standby: false,
    signals: false,
    exti_requests: false,
    direct_line: Some(G0_LINE),
    autonomous: false,
    min_pclk: TWICE_RTCCLK,
    lost_at_reset: true,
    cr_bits: CR_BITS,
    scr_bits: SCR_BITS,
    init_erratum: Some(
        "RTC_ICSR's INIT set one to two RTCCLK cycles after it was cleared (ES0568 rev 4 section \
         2.7.1)",
    ),
    lock_erratum: None,
    timestamp: false,
    outputs: false,
    tafcr: None,
    alarm_write_flags: true,
    writes_ignored: false,
    timers_protected: true,
    slow_wutwf: false,
    alarm_ssr_bits: ALRMASSR_BITS,
    write_cutoff: None,
    falling_ticks: false,
    narrow_backup: false,
    calr_bits: 0,
    shifts: false,
    sync_edges: 2,
};

pub const G0: Layout = Layout {
    events: 3,
    dbp: Some("a write to the RTC while PWR_CR1's DBP is clear"),
    in_standby: true,
    signals: true,
    exti_requests: false,
    direct_line: Some(G0_LINE),
    autonomous: false,
    min_pclk: TWICE_RTCCLK,
    lost_at_reset: false,
    cr_bits: G0_CR_BITS,
    scr_bits: G0_SCR_BITS,
    init_erratum: Some(
        "RTC_ICSR's INIT set one to two RTCCLK cycles after it was cleared (ES0418 rev 6 section \
         2.10.1)",
    ),
    lock_erratum: None,
    timestamp: true,
    outputs: true,
    tafcr: None,
    alarm_write_flags: false,
    writes_ignored: true,
    timers_protected: true,
    slow_wutwf: false,
    alarm_ssr_bits: ALRMASSR_BITS,
    write_cutoff: Some(15),
    falling_ticks: true,
    narrow_backup: false,
    calr_bits: 0,
    shifts: false,
    sync_edges: 2,
};

/// The bits of the STM32F3's RTC_CR. RM0316 rev 10 section 27.6.3.
const F3_CR_BITS: u32 = TSEDGE
    | REFCKON
    | BYPSHAD
    | FMT
    | ALRAE
    | TSE
    | ALRAIE
    | TSIE
    | ADD1H
    | SUB1H
    | BKP
    | COSEL
    | POL
    | OSEL
    | COE
    | WUCKSEL
    | ALRBE
    | WUTE
    | ALRBIE
    | WUTIE;

/// The STM32F3's, RM0316 rev 10 chapter 27.
pub const F3: Layout = Layout {
    events: 3,
    dbp: Some("a write to the RTC while PWR_CR's DBP is clear"),
    in_standby: true,
    signals: false,
    exti_requests: true,
    direct_line: None,
    autonomous: false,
    // Section 27.3.8: "the APB1 clock frequency must never be lower than the
    // RTC clock frequency".
    min_pclk: (1, "PCLK1 below RTCCLK, which the manual rules out"),
    lost_at_reset: false,
    cr_bits: F3_CR_BITS,
    scr_bits: 0,
    init_erratum: None,
    lock_erratum: None,
    timestamp: true,
    outputs: true,
    tafcr: Some(Tafcr {
        bits: F3_TAFCR_BITS,
        disable_erratum: None,
        alarm_needs_input: true,
        event_at_enable: true,
    }),
    alarm_write_flags: true,
    writes_ignored: false,
    timers_protected: true,
    slow_wutwf: false,
    alarm_ssr_bits: ALRMASSR_BITS,
    write_cutoff: None,
    falling_ticks: false,
    narrow_backup: false,
    calr_bits: 0,
    shifts: false,
    sync_edges: 2,
};

/// The STM32F4's, RM0383 rev 4 chapter 17.
pub const F4: Layout = Layout {
    cr_bits: F3_CR_BITS | DCE,
    // Section 17.3.6: "In any case the APB1 clock frequency must never be lower
    // than the RTC clock frequency."
    min_pclk: F3.min_pclk,
    init_erratum: Some(
        "RTC_ISR's INIT set one to two RTCCLK cycles after it was cleared (ES0287 rev 6 section \
         2.8.4)",
    ),
    lock_erratum: Some(
        "RTC_SSR or RTC_TR read an APB cycle before a copy to the shadow registers, which does \
         not keep the higher ones (ES0287 rev 6 section 2.8.2)",
    ),
    tafcr: Some(Tafcr {
        bits: F4_TAFCR_BITS,
        disable_erratum: Some(
            "a tamper input disabled while its pin is high, with TAMPFLT 0 and TAMPxTRG 1, which \
             gives a false tamper event (ES0287 rev 6 section 2.8.1)",
        ),
        alarm_needs_input: false,
        event_at_enable: false,
    }),
    narrow_backup: true,
    calr_bits: CALR_BITS,
    shifts: false,
    sync_edges: 2,
    falling_ticks: true,
    ..F3
};

/// The RTC's line in EXTI. RM0490 rev 6 section 5.3 and table 60.
const G0_LINE: (u32, &str) = (
    19,
    "Stop mode with an interrupt of the RTC on and its line 19 masked in EXTI_IMR1 and EXTI_EMR1, \
     so that it does not wake the chip",
);

/// The signal of the STM32F3's and F4's request of alarm A's or B's interrupt,
/// which EXTI's line 17 sees. RM0316 rev 10 section 27.5 and table 82, and
/// RM0383 rev 4 section 17.5.
pub const ALARM_REQUEST: &str = "RTC_ALARM";
/// The signal of their request of the timestamp's or a tamper's interrupt,
/// which EXTI's line 19 sees, or on the F4 line 21.
pub const TAMP_STAMP_REQUEST: &str = "RTC_TAMP_STAMP";
/// The signal of their request of the wakeup timer's interrupt, which EXTI's
/// line 20 sees, or on the F4 line 22.
pub const WKUP_REQUEST: &str = "RTC_WKUP";

/// The registers of the STM32F3's RTC, RM0316 rev 10 section 27.6.20, and of
/// the STM32F4's, RM0383 rev 4 section 17.6.21.
pub mod f3_reg {
    pub const TR: u32 = 0x00;
    pub const DR: u32 = 0x04;
    pub const CR: u32 = 0x08;
    pub const ISR: u32 = 0x0C;
    pub const PRER: u32 = 0x10;
    pub const WUTR: u32 = 0x14;
    /// The STM32F4's.
    pub const CALIBR: u32 = 0x18;
    pub const ALRMAR: u32 = 0x1C;
    pub const ALRMBR: u32 = 0x20;
    pub const WPR: u32 = 0x24;
    pub const SSR: u32 = 0x28;
    pub const SHIFTR: u32 = 0x2C;
    pub const TSTR: u32 = 0x30;
    pub const TSDR: u32 = 0x34;
    pub const TSSSR: u32 = 0x38;
    pub const CALR: u32 = 0x3C;
    pub const TAFCR: u32 = 0x40;
    pub const ALRMASSR: u32 = 0x44;
    pub const ALRMBSSR: u32 = 0x48;
    /// RTC_BKP0R, the first of the backup registers, a word apart.
    pub const BKP0R: u32 = 0x50;
}

/// The flags of RTC_SR, where the STM32F3's RTC_ISR has them. RM0316 rev 10
/// section 27.6.4.
const ISR_FLAGS: u32 = 8;
/// RTC_ISR's RECALPF. RM0383 rev 4 section 17.6.4.
pub const RECALPF: u32 = 1 << 16;

/// The registers of the STM32C0's RTC, with their power-on values.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "TR", offset: reg::TR, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(DR_RESET) },
    ModelledRegister { name: "SSR", offset: reg::SSR, reset: Some(0) },
    ModelledRegister { name: "ICSR", offset: reg::ICSR, reset: Some(ICSR_RESET) },
    ModelledRegister { name: "PRER", offset: reg::PRER, reset: Some(PRER_RESET) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "WPR", offset: reg::WPR, reset: Some(0) },
    ModelledRegister { name: "CALR", offset: reg::CALR, reset: Some(0) },
    ModelledRegister { name: "SHIFTR", offset: reg::SHIFTR, reset: Some(0) },
    ModelledRegister { name: "TSTR", offset: reg::TSTR, reset: Some(0) },
    ModelledRegister { name: "TSDR", offset: reg::TSDR, reset: Some(0) },
    ModelledRegister { name: "TSSSR", offset: reg::TSSSR, reset: Some(0) },
    ModelledRegister { name: "ALRMAR", offset: reg::ALRMAR, reset: Some(0) },
    ModelledRegister { name: "ALRMASSR", offset: reg::ALRMASSR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
];

/// The registers of the STM32G0's RTC, with their reset values after an RTC
/// domain reset. RM0444 rev 6 section 30.6.
pub const G0_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "TR", offset: reg::TR, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(DR_RESET) },
    ModelledRegister { name: "SSR", offset: reg::SSR, reset: Some(0) },
    ModelledRegister { name: "ICSR", offset: reg::ICSR, reset: Some(ICSR_RESET) },
    ModelledRegister { name: "PRER", offset: reg::PRER, reset: Some(PRER_RESET) },
    ModelledRegister { name: "WUTR", offset: reg::WUTR, reset: Some(WUTR_RESET) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "WPR", offset: reg::WPR, reset: Some(0) },
    ModelledRegister { name: "CALR", offset: reg::CALR, reset: Some(0) },
    ModelledRegister { name: "SHIFTR", offset: reg::SHIFTR, reset: Some(0) },
    ModelledRegister { name: "TSTR", offset: reg::TSTR, reset: Some(0) },
    ModelledRegister { name: "TSDR", offset: reg::TSDR, reset: Some(0) },
    ModelledRegister { name: "TSSSR", offset: reg::TSSSR, reset: Some(0) },
    ModelledRegister { name: "ALRMAR", offset: reg::ALRMAR, reset: Some(0) },
    ModelledRegister { name: "ALRMASSR", offset: reg::ALRMASSR, reset: Some(0) },
    ModelledRegister { name: "ALRMBR", offset: reg::ALRMBR, reset: Some(0) },
    ModelledRegister { name: "ALRMBSSR", offset: reg::ALRMBSSR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
];

/// The registers of the STM32F3's RTC, with their reset values after an RTC
/// domain reset. RM0316 rev 10 section 27.6.
pub const F3_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "TR", offset: f3_reg::TR, reset: Some(0) },
    ModelledRegister { name: "DR", offset: f3_reg::DR, reset: Some(DR_RESET) },
    ModelledRegister { name: "CR", offset: f3_reg::CR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: f3_reg::ISR, reset: Some(ICSR_RESET) },
    ModelledRegister { name: "PRER", offset: f3_reg::PRER, reset: Some(PRER_RESET) },
    ModelledRegister { name: "WUTR", offset: f3_reg::WUTR, reset: Some(WUTR_RESET) },
    ModelledRegister { name: "ALRMAR", offset: f3_reg::ALRMAR, reset: Some(0) },
    ModelledRegister { name: "ALRMBR", offset: f3_reg::ALRMBR, reset: Some(0) },
    ModelledRegister { name: "WPR", offset: f3_reg::WPR, reset: Some(0) },
    ModelledRegister { name: "SSR", offset: f3_reg::SSR, reset: Some(0) },
    ModelledRegister { name: "SHIFTR", offset: f3_reg::SHIFTR, reset: Some(0) },
    ModelledRegister { name: "TSTR", offset: f3_reg::TSTR, reset: Some(0) },
    ModelledRegister { name: "TSDR", offset: f3_reg::TSDR, reset: Some(0) },
    ModelledRegister { name: "TSSSR", offset: f3_reg::TSSSR, reset: Some(0) },
    ModelledRegister { name: "CALR", offset: f3_reg::CALR, reset: Some(0) },
    ModelledRegister { name: "TAFCR", offset: f3_reg::TAFCR, reset: Some(0) },
    ModelledRegister { name: "ALRMASSR", offset: f3_reg::ALRMASSR, reset: Some(0) },
    ModelledRegister { name: "ALRMBSSR", offset: f3_reg::ALRMBSSR, reset: Some(0) },
];

/// The registers of the STM32F4's RTC, with their reset values after a backup
/// domain reset. RM0383 rev 4 section 17.6.
pub const F4_REGISTERS: &[ModelledRegister] = &{
    let calibr = ModelledRegister { name: "CALIBR", offset: f3_reg::CALIBR, reset: Some(0) };
    let mut registers = [calibr; F3_REGISTERS.len() + 1];
    let mut i = 0;
    while i < F3_REGISTERS.len() {
        registers[i] = F3_REGISTERS[i];
        i += 1;
    }
    registers
};

/// The backup registers of the STM32F3's RTC, of which a part has 16 or 5
/// (RM0316 rev 10 section 27.3.1), and of the STM32F4's, which has 20 (RM0383
/// rev 4 section 17.6.20).
pub const BACKUP_REGISTERS: &[ModelledRegister] = &{
    const NAMES: [&str; 20] = [
        "BKP0R", "BKP1R", "BKP2R", "BKP3R", "BKP4R", "BKP5R", "BKP6R", "BKP7R", "BKP8R", "BKP9R",
        "BKP10R", "BKP11R", "BKP12R", "BKP13R", "BKP14R", "BKP15R", "BKP16R", "BKP17R", "BKP18R",
        "BKP19R",
    ];
    let mut registers = [ModelledRegister { name: "", offset: 0, reset: Some(0) }; 20];
    let mut i = 0;
    while i < 20 {
        registers[i].name = NAMES[i];
        registers[i].offset = f3_reg::BKP0R + 4 * i as u32;
        i += 1;
    }
    registers
};

/// A register of the RTC, by its name in the chip's description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Register {
    Tr,
    Dr,
    Ssr,
    Icsr,
    /// The STM32F3's and F4's RTC_ISR, RTC_ICSR and RTC_SR in one.
    Isr,
    Prer,
    Wutr,
    Cr,
    Wpr,
    Calr,
    Shiftr,
    Tstr,
    Tsdr,
    Tsssr,
    Alrmar,
    Alrmassr,
    Alrmbr,
    Alrmbssr,
    Sr,
    Misr,
    Scr,
    Tafcr,
    Calibr,
    Privcfgr,
    Seccfgr,
    Smisr,
    Alrabinr,
    Alrbbinr,
    /// RTC_BKPxR, by its number.
    Bkp(usize),
}

impl Register {
    fn named(name: &str) -> Option<Register> {
        use Register::*;
        Some(match name {
            "TR" => Tr,
            "DR" => Dr,
            "SSR" => Ssr,
            "ICSR" => Icsr,
            "ISR" => Isr,
            "PRER" => Prer,
            "WUTR" => Wutr,
            "CR" => Cr,
            "WPR" => Wpr,
            "CALR" => Calr,
            "SHIFTR" => Shiftr,
            "TSTR" => Tstr,
            "TSDR" => Tsdr,
            "TSSSR" => Tsssr,
            "ALRMAR" => Alrmar,
            "ALRMASSR" => Alrmassr,
            "ALRMBR" => Alrmbr,
            "ALRMBSSR" => Alrmbssr,
            "SR" => Sr,
            "MISR" => Misr,
            "SCR" => Scr,
            "TAFCR" => Tafcr,
            "CALIBR" => Calibr,
            "PRIVCFGR" => Privcfgr,
            "SECCFGR" => Seccfgr,
            "SMISR" => Smisr,
            "ALRABINR" => Alrabinr,
            "ALRBBINR" => Alrbbinr,
            name => Bkp(name.strip_prefix("BKP")?.strip_suffix('R')?.parse().ok()?),
        })
    }
}

/// Add the RTC, as `layout` says that the family has it.
pub fn add(
    layout: &'static Layout,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    // The STM32U5's has the interrupt of secure code beside its own, "global".
    let irq = match (description.interrupts.as_slice(), layout.exti_requests) {
        ([], true) => None,
        (&[irq], false) => Some(irq),
        (irqs, false) => {
            let own = description.interrupt_names.iter().position(|name| name == "global");
            Some(irqs[own.expect("one of the RTC's interrupts is its own")])
        }
        _ => panic!("the RTC has one interrupt, or EXTI has its vectors"),
    };
    let reset = cx.signal(RTC_DOMAIN_RESET);
    let mut signal = |name| {
        let net = cx.signal(name);
        let driver = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
        let now = cx.sim.now();
        cx.sim.nets_mut().drive(driver, Drive::Low, now);
        Signal { driver, high: false }
    };
    let signals = layout.signals.then(|| Signals {
        wakes: signal(pwr::RTC_WAKES),
        overflows: signal(CALENDAR_OVERFLOW),
        wake_up: signal(WAKE_UP),
        alarms: ALARM_TRIGGERS.map(&mut signal),
    });
    let requests = layout
        .exti_requests
        .then(|| [ALARM_REQUEST, TAMP_STAMP_REQUEST, WKUP_REQUEST].map(&mut signal));
    let input = chip.timestamp_input.as_ref().filter(|_| layout.timestamp);
    let input = input.map(|pad| timestamp_input(pad, chip, cx));
    let tamper_event = layout.signals.then(|| cx.signal(TAMPER_EVENT));
    let tampers = layout.tafcr.map(|_| Inputs::new(chip, cx)).unwrap_or_default();
    let gate = cx.gate(&description.name);
    let mut regs = Regs::new(layout, description, gate, irq, reset, signals);
    (regs.timestamp_input, regs.tamper_event) = (input, tamper_event);
    regs.requests = requests;
    let secure = description.interrupt_names.iter().position(|name| name == "S");
    regs.secure_irq = secure.map(|index| description.interrupts[index]);
    regs.apb = apb_of(chip, &description.name).unwrap_or(Apb::One);
    regs.tampers = tampers;
    if layout.outputs {
        regs.outputs = output::outputs(&chip.rtc_outputs, cx);
    }
    if layout.signals {
        regs.tamper_flags = Some(cx.signal(output::TAMPER_FLAGS));
    }
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// The pin of pad `pad`, a GPIO's, and the GPIO by its port's letter and its
/// number.
pub(crate) fn pad_pin(pad: &str, cx: &Context) -> (Pin, (char, usize)) {
    let mut name = pad.strip_prefix('P').expect("the RTC's pins are GPIOs' pads").chars();
    let letter = name.next().expect("a pad has a port");
    let number: usize = name.as_str().parse().expect("a pad has a number");
    let Some(port) = cx.shared.inputs.get(&letter) else {
        panic!("no port before the RTC has its pin {pad}")
    };
    (port.pads[number], (letter, number))
}

/// The timestamp input on pad `pad`.
fn timestamp_input(pad: &str, chip: &Description, cx: &mut Context) -> TimestampInput {
    let (pin, gpio) = pad_pin(pad, cx);
    let net = cx.signal(TS_TAKEN);
    let taken = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
    let now = cx.sim.now();
    cx.sim.nets_mut().drive(taken, Drive::Low, now);
    let rtc_domain = chip.in_rtc_domain(pad);
    let (has, seen, level) = (false, false, None);
    TimestampInput { pin, gpio, rtc_domain, taken, has, seen, level }
}

/// Catch up, and raise an alarm's flag when it matches. Wake for that, after a
/// write, when RCC resets the RTC domain, when the chip's clock changes, which
/// moves the cycle at which an RTCCLK edge falls, when RTC_TS changes while
/// TSE is set, at a tamper event that takes a timestamp, when a flag of TAMP
/// rises or falls, for TAMPALRM, and for the RTC's own tamper inputs.
async fn behaviour(cx: Cx<Regs>) {
    let (reset, tamper_event, tamper_flags) =
        cx.regs(|regs| (regs.domain_reset, regs.tamper_event, regs.tamper_flags));
    loop {
        let (wake, pins) = cx.access(|regs, bus| {
            if regs.has_lost_hse(bus) {
                bus.fault(PeripheralFault::Unmodelled {
                    what: "a reset that stops the HSE while the RTC counts it",
                });
                return (None, Vec::new());
            }
            let synced = regs.sync(bus).and_then(|()| regs.pins_follow(bus));
            regs.publish(bus);
            if let Err(fault) = synced {
                bus.fault(fault);
                return (None, Vec::new());
            }
            (regs.next_wake(bus), regs.watched())
        });
        let waits = [cx.written(), cx.changed(reset), cx.clock_changed()].into_iter();
        let nets = [tamper_event, tamper_flags].into_iter().flatten().chain(pins);
        let waits = waits.chain(nets.map(|net| cx.changed(net)));
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// The calendar's arithmetic: dates from 00-01-01 to 99-12-31, in seconds.
pub mod calendar {
    /// Seconds in a day.
    pub const DAY: u64 = 86_400;

    /// Section 24.2: "Automatic correction for 28, 29 (leap year), 30, and
    /// 31 days of the month". Every fourth year from 00 is a leap year.
    pub fn days_in_month(year: u32, month: u32) -> u32 {
        match month {
            2 if year.is_multiple_of(4) => 29,
            2 => 28,
            4 | 6 | 9 | 11 => 30,
            _ => 31,
        }
    }

    fn days_in_year(year: u32) -> u64 {
        if year.is_multiple_of(4) { 366 } else { 365 }
    }

    /// The days from 00-01-01 to a date.
    pub fn day(year: u32, month: u32, date: u32) -> u64 {
        let years: u64 = (0..year).map(days_in_year).sum();
        let months: u64 = (1..month).map(|m| u64::from(days_in_month(year, m))).sum();
        years + months + u64::from(date - 1)
    }

    /// The date of a day counted from 00-01-01.
    pub fn date(mut day: u64) -> (u32, u32, u32) {
        let mut year = 0;
        while day >= days_in_year(year) {
            day -= days_in_year(year);
            year += 1;
        }
        let mut month = 1;
        while day >= u64::from(days_in_month(year, month)) {
            day -= u64::from(days_in_month(year, month));
            month += 1;
        }
        (year, month, day as u32 + 1)
    }

    /// The largest value, at which the calendar stops (section 24.6.2: "The
    /// calendar is frozen when reaching the maximum value").
    pub fn max() -> u64 {
        day(99, 12, 31) * DAY + DAY - 1
    }

    /// The week day, 1 for Monday to 7 for Sunday, `days` after `weekday`.
    pub fn weekday_after(weekday: u32, days: u64) -> u32 {
        ((u64::from(weekday) - 1 + days % 7) % 7) as u32 + 1
    }

    /// A BCD byte's value, if its digits are digits.
    fn bcd(byte: u32) -> Option<u32> {
        let (tens, units) = (byte >> 4, byte & 0xF);
        (units <= 9 && tens <= 9).then_some(tens * 10 + units)
    }

    fn to_bcd(value: u32) -> u32 {
        ((value / 10) << 4) | (value % 10)
    }

    /// PM, HT and HU of RTC_TR.
    pub const HOURS: u32 = 0x7F << 16;

    /// The hour in 24-hour form of an RTC_TR or RTC_ALRMAR hour field (PM,
    /// HT, HU), in the format FMT gives.
    pub fn hour(field: u32, twelve: bool) -> Option<u32> {
        let pm = field & 0x40 != 0;
        let hour = bcd(field & 0x3F)?;
        match (twelve, pm) {
            (false, false) if hour < 24 => Some(hour),
            (true, _) if (1..=12).contains(&hour) => Some(hour % 12 + if pm { 12 } else { 0 }),
            _ => None,
        }
    }

    /// The hour field of an hour in 24-hour form.
    pub fn hour_field(hour: u32, twelve: bool) -> u32 {
        if !twelve {
            return to_bcd(hour);
        }
        let pm = if hour >= 12 { 0x40 } else { 0 };
        let twelve_hour = match hour % 12 {
            0 => 12,
            h => h,
        };
        pm | to_bcd(twelve_hour)
    }

    /// The calendar, in seconds from 00-01-01 00:00:00, and the week day of
    /// RTC_TR and RTC_DR, if they hold a time and a date. The hour may be 0
    /// with `twelve`, as RTC_TR has it after a reset.
    pub fn parse(tr: u32, dr: u32, twelve: bool) -> Option<(u64, u32)> {
        let seconds = bcd(tr & 0x7F).filter(|&s| s < 60)?;
        let minutes = bcd(tr >> 8 & 0x7F).filter(|&m| m < 60)?;
        let hours = hour(tr >> 16 & 0x7F, twelve && tr & HOURS != 0)?;
        let year = bcd(dr >> 16 & 0xFF)?;
        let month = bcd(dr >> 8 & 0x1F).filter(|m| (1..=12).contains(m))?;
        let date = bcd(dr & 0x3F).filter(|&d| d >= 1 && d <= days_in_month(year, month))?;
        let weekday = dr >> 13 & 0b111;
        if weekday == 0 {
            // Section 24.6.2: "000: forbidden".
            return None;
        }
        let time = u64::from(hours * 3600 + minutes * 60 + seconds);
        Some((day(year, month, date) * DAY + time, weekday))
    }

    /// RTC_TR for `time` seconds into a day.
    pub fn time_field(time: u32, twelve: bool) -> u32 {
        let (hours, minutes, seconds) = (time / 3600, time / 60 % 60, time % 60);
        hour_field(hours, twelve) << 16 | to_bcd(minutes) << 8 | to_bcd(seconds)
    }

    /// RTC_DR for day `day` from 00-01-01, a `weekday`.
    pub fn date_field(day: u64, weekday: u32) -> u32 {
        let (year, month, date) = date(day);
        to_bcd(year) << 16 | weekday << 13 | to_bcd(month) << 8 | to_bcd(date)
    }

    /// RTC_TR and RTC_DR for the calendar at `seconds` on week day
    /// `weekday`.
    pub fn encode(seconds: u64, weekday: u32, twelve: bool) -> (u32, u32) {
        let tr = time_field((seconds % DAY) as u32, twelve);
        (tr, date_field(seconds / DAY, weekday))
    }

    /// Whether an alarm field of RTC_ALRMAR, other than the masked ones,
    /// holds a value the calendar can reach.
    pub fn alarm_valid(alrmar: u32, twelve: bool) -> bool {
        let seconds = alrmar & super::MSK1 != 0 || bcd(alrmar & 0x7F).is_some_and(|s| s < 60);
        let minutes = alrmar & super::MSK2 != 0 || bcd(alrmar >> 8 & 0x7F).is_some_and(|m| m < 60);
        let hours = alrmar & super::MSK3 != 0 || hour(alrmar >> 16 & 0x7F, twelve).is_some();
        let day = alrmar & super::MSK4 != 0
            || if alrmar & super::WDSEL != 0 {
                (1..=7).contains(&(alrmar >> 24 & 0xF))
            } else {
                bcd(alrmar >> 24 & 0x3F).is_some_and(|d| (1..=31).contains(&d))
            };
        seconds && minutes && hours && day
    }
}

/// The calendar counter: its value at tick `base` of ck_apre, which it counts
/// from RTCCLK edge `from` on.
#[derive(Clone, Copy, Debug)]
struct Counter {
    seconds: u64,
    weekday: u32,
    ss: u32,
    /// The edge from which it counts, `None` while it is stopped.
    from: Option<u64>,
    /// The tick of ck_apre since `from` at which it has the value.
    base: u64,
    /// The edge at which it stops for initialisation mode, and its seconds,
    /// week day and SS there.
    stop: Option<(u64, (u64, u32, u32))>,
}

/// What the calendar counts, by RTC_ICSR's BIN. RM0456 rev 7 section 63.3.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    /// The calendar, with SS counting down from PREDIV_S each second.
    Bcd,
    /// SS alone, with 32 bits.
    Binary,
    /// SS with 32 bits, and the calendar.
    Mixed,
}

/// A change of the calendar to come, by a write of RTC_SHIFTR, or of ADD1H or
/// SUB1H.
#[derive(Clone, Copy, Debug)]
struct Change {
    /// The RTCCLK edge at which it comes, with a tick of ck_apre.
    at: u64,
    /// The counter from then on, whose base is that tick.
    counter: Counter,
    /// The tick begins a second.
    begins: bool,
    /// It is a shift, which SHPF tells of.
    shift: bool,
}

/// Initialisation mode, section 24.3.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Init {
    /// INIT is set, and INITF rises at this edge.
    Pending(u64),
    /// INITF is set.
    Ready,
}

/// The places in [`Regs::protection`] of the registers that initialise the
/// calendar. Those that calibrate it are at the next.
const INITIALISES: usize = 0;

/// What of the RTC is for secure code alone, and what for privileged code.
///
/// Those are the bits of the STM32U5's RTC_SECCFGR and RTC_PRIVCFGR (RM0456 rev
/// 7 sections 63.6.8 and 63.6.9). The other families have neither.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Protected {
    pub secure: u32,
    pub privileged: u32,
}

impl Protected {
    /// Alarm A and the underflow of RTC_SSR, alarm B, the wakeup timer and the
    /// timestamp.
    pub const ALRA: u32 = 1 << 0;
    pub const ALRB: u32 = 1 << 1;
    pub const WUT: u32 = 1 << 2;
    pub const TS: u32 = 1 << 3;
    /// The calibration and the initialisation of the calendar.
    pub const CAL: u32 = 1 << 13;
    pub const INIT: u32 = 1 << 14;
    /// The whole RTC.
    pub const ALL: u32 = 1 << 15;

    /// Whether `function` takes an access with `rights`.
    fn takes(self, function: u32, rights: Rights) -> bool {
        let bits = Protected::ALL | function;
        (rights.secure || self.secure & bits == 0)
            && (rights.privileged || self.privileged & bits == 0)
    }

    /// The flags of RTC_SR that are of secure functions, which request the
    /// interrupt of secure code: tables 639 and 640.
    fn secure_flags(self) -> u32 {
        if self.secure & Protected::ALL != 0 {
            return u32::MAX;
        }
        Protected::flags(self.secure)
    }

    /// The flags of `functions`, which have the same places in RTC_SR,
    /// RTC_MISR, RTC_SMISR and RTC_SCR.
    fn flags(functions: u32) -> u32 {
        let flags = [
            (Protected::ALRA, ALRAF | SSRUF),
            (Protected::ALRB, ALRBF),
            (Protected::WUT, WUTF),
            (Protected::TS, TSF | TSOVF | ITSF),
        ];
        let protected = flags.iter().filter(|(function, _)| functions & function != 0);
        protected.fold(0, |all, (_, flags)| all | flags)
    }
}

/// The write protection's state, section 24.3.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protection {
    Locked,
    /// 0xCA was written.
    Half,
    Unlocked,
}

/// The RTC's asynchronous prescaler, for TAMP, whose latency counts its ticks
/// of ck_apre.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Prescaler {
    /// The RTCCLK edge from which it ticks, every `divider` edges, or `None`
    /// while it stands, in initialisation mode.
    pub from: Option<u64>,
    /// PREDIV_A + 1.
    pub divider: u64,
    /// The smooth calibration of the RTCCLK that it counts.
    pub calibration: Calibration,
}

impl Prescaler {
    /// The RTCCLK edge of the `n`th tick of ck_apre after edge `edge`, while
    /// the prescaler ticks: the first is `divider` edges after `from`.
    pub fn tick_after(&self, edge: u64, n: u64) -> Option<u64> {
        self.edge(self.ticks(edge).unwrap_or(0) + n)
    }

    /// The ticks up to edge `edge`, from `from` on.
    fn ticks(&self, edge: u64) -> Option<u64> {
        let cycles = edge.checked_sub(self.from?)?;
        Some(self.calibration.pulses(cycles, self.divider) / self.divider)
    }

    /// The edge of tick `tick`, counted from `from`.
    fn edge(&self, tick: u64) -> Option<u64> {
        Some(self.from? + self.calibration.cycles(tick * self.divider, self.divider))
    }
}

/// RTCCLK's oscillator, while it runs and reaches the RTC domain.
pub(crate) fn rtcclk<'a>(cx: &'a BusCx) -> Option<&'a Oscillator> {
    Regs::rtcclk(cx)
}

/// The signal that the calendar has reached its largest value, for TAMP: high
/// while [`Shared::calendar_overflowed`] says since when.
pub const CALENDAR_OVERFLOW: &str = "RTC_CALOVF";

/// The signal of the wakeup timer for TIM16's TI1: high while WUTF is set.
pub const WAKE_UP: &str = "RTC_WKUP";

/// The signals of alarm A and B for the peripherals that they trigger, high
/// while ALRAF and ALRBF are set: `rtc_alra_trg` and `rtc_alrb_trg` of RM0456
/// rev 7 figure 773.
#[doc(hidden)]
pub const ALARM_TRIGGERS: [&str; 2] = ["RTC_ALRA_TRG", "RTC_ALRB_TRG"];

/// The signal by which the RTC tells the port of RTC_TS that it has the pin,
/// while it is high.
pub const TS_TAKEN: &str = "RTC_TS_TAKEN";

/// What findings of the timestamp input name.
const BY: &str = "the RTC's timestamp input RTC_TS";

/// The timestamp input RTC_TS, if a pin of the part's package carries it.
#[derive(Clone, Copy, Debug)]
struct TimestampInput {
    pin: Pin,
    /// Its pad's GPIO, by its port's letter and its number.
    gpio: (char, usize),
    /// Its pad is in the RTC domain, and the detection sees the pin while TSE
    /// is clear too.
    rtc_domain: bool,
    /// The driver of [`TS_TAKEN`].
    taken: DriverId,
    /// The RTC has the pin.
    has: bool,
    /// The level last seen, the pin's while TSE is set or the pad is in the
    /// RTC domain and otherwise low, inverted by TSEDGE.
    seen: bool,
    /// The pin's level last read while TSE is set, for the findings.
    level: Option<Level>,
}

/// The signal that TAMP inverts at each tamper event that takes a timestamp,
/// which it puts in [`Shared::tamper_events`].
pub const TAMPER_EVENT: &str = "TAMP_EVT";

/// A timestamp to come, after an event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Due {
    /// The RTCCLK edge whose calendar it saves.
    stamp_at: u64,
    /// That calendar, once a change of it has come since.
    saved: Option<(u32, u32, u32)>,
    /// The RTCCLK edge at which TSF or TSOVF rises.
    flags_at: u64,
}

/// The calendar as a timestamp saved it: RTC_TSTR, RTC_TSDR and RTC_TSSSR.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Stamp {
    tr: u32,
    dr: u32,
    ss: u32,
    /// The cycle at which TSF rose with it.
    at: u64,
}

/// A signal of the RTC to another peripheral.
#[derive(Clone, Copy, Debug)]
struct Signal {
    driver: DriverId,
    /// The RTC drives it high.
    high: bool,
}

impl Signal {
    fn set(&mut self, high: bool, cx: &mut BusCx) {
        if self.high != high {
            self.high = high;
            cx.drive(self.driver, if high { Drive::High } else { Drive::Low });
        }
    }
}

/// What the RTC tells other peripherals.
#[derive(Clone, Copy, Debug)]
struct Signals {
    /// [`pwr::RTC_WAKES`].
    wakes: Signal,
    /// [`CALENDAR_OVERFLOW`].
    overflows: Signal,
    /// [`WAKE_UP`].
    wake_up: Signal,
    /// [`ALARM_TRIGGERS`].
    alarms: [Signal; 2],
}

/// What sets a flag at an RTCCLK edge: alarm A or B or the wakeup timer.
///
/// Number `i` of them has bit `i` of RTC_SR, RTC_MISR and RTC_SCR for its flag,
/// bit `i` of RTC_ICSR for its write flag, and RTC_CR's `ALRAE << i` and
/// `ALRAIE << i` to enable it and its interrupt.
#[derive(Clone, Copy, Debug, Default)]
struct Event {
    /// Its flag, and the cycle at which it rose.
    flag: Option<u64>,
    /// The edge from which its write flag is set, while it is disabled: 0 once
    /// it is.
    write_from: u64,
    /// The edge from which the wakeup timer's write flag is clear, after it is
    /// enabled: 0 once it is.
    write_until: u64,
    /// The next edge at which its flag rises.
    next: Option<u64>,
    /// The edge at which hardware clears its flag: see ALRAFCLR and WUTOCLR.
    clears: Option<u64>,
}

/// The number of the wakeup timer's [`Event`], after alarms A and B.
const WAKEUP: usize = 2;

/// Alarm A's or B's registers.
#[derive(Clone, Copy, Debug, Default)]
struct Alarm {
    /// RTC_ALRMxR.
    fields: u32,
    /// RTC_ALRMxSSR.
    ssr: u32,
    /// SS\[31:15\] of the STM32U5's RTC_ALRxBINR, which BCD mode does not
    /// compare.
    ss_high: u32,
}

impl Alarm {
    /// The STM32U5's RTC_ALRxBINR, whose SS\[14:0\] is RTC_ALRMxSSR's.
    fn binr(&self) -> u32 {
        self.ss_high | self.ssr & ALARM_SS
    }

    /// Whether its day field matches RTC_DR `dr`.
    fn day_matches(&self, dr: u32) -> bool {
        let a = self.fields;
        if a & MSK4 != 0 {
            return true;
        }
        if a & WDSEL != 0 { a >> 24 & 0xF == dr >> 13 & 0b111 } else { a >> 24 & 0x3F == dr & 0x3F }
    }

    /// Whether its time fields match RTC_TR `tr`.
    fn time_matches(&self, tr: u32) -> bool {
        let a = self.fields;
        let field = |mask: u32, shift: u32| a & mask != 0 || (a ^ tr) >> shift & 0x7F == 0;
        field(MSK1, 0) && field(MSK2, 8) && field(MSK3, 16)
    }
}

/// The registers and the calendar.
#[derive(Clone)]
pub struct Regs {
    layout: &'static Layout,
    base: u32,
    names: Names,
    gate: Gate,
    /// The registers that the description gives, by their offsets.
    registers: Vec<(u32, Register)>,
    /// Its interrupt, unless EXTI has its vectors, and that for secure code, if
    /// it has one.
    irq: Option<u32>,
    secure_irq: Option<u32>,
    /// The line in EXTI that the interrupt request is on, by
    /// [`Layout::direct_line`].
    line: Option<DirectLine>,
    /// The APB that clocks it.
    apb: Apb,
    /// The signals of the interrupt requests to EXTI, if EXTI has the vectors:
    /// [`ALARM_REQUEST`], [`TAMP_STAMP_REQUEST`] and [`WKUP_REQUEST`].
    requests: Option<[Signal; 3]>,
    /// RTC_BKPxR, as many as the description gives.
    backup: Vec<u32>,
    /// The write protection of the registers that initialise the calendar, and
    /// of those that calibrate it.
    protection: [Protection; 2],
    /// What of it is secure and privileged.
    protected: Protected,
    /// The calendar, `None` until it is initialised after a reset of the RTC.
    counter: Option<Counter>,
    prer: u32,
    cr: u32,
    /// Alarms A and B. A family without B never enables it.
    alarms: [Alarm; 2],
    /// RTC_WUTR.
    wutr: u32,
    /// What alarms A and B and the wakeup timer do.
    events: [Event; 3],
    /// SSRUF, and the edge at which it rises next.
    underflow: Event,
    /// RTC_ICSR's BIN and BCDU.
    bin: u32,
    /// The change of the calendar to come.
    change: Option<Change>,
    /// INIT, and INITF.
    init: Option<Init>,
    /// RTC_TR and RTC_DR as written, and as the shadow registers held them,
    /// in initialisation mode.
    held: (u32, u32),
    /// The shadow registers, RTC_TR, RTC_DR and RTC_SSR, until the next copy.
    shadow: (u32, u32, u32),
    /// The higher shadow registers that reading RTC_SSR or RTC_TR keeps
    /// until RTC_DR is read.
    locked: Option<(u32, u32)>,
    /// The first edge at which a copy sets RSF.
    rsf_from: u64,
    /// RSF was set as the chip went into Stop mode, and stays set until
    /// firmware clears it.
    rsf_kept: bool,
    /// The first edge from which copies replace `shadow`, after a system
    /// reset or Stop mode.
    shadow_from: u64,
    /// When firmware last cleared INIT.
    left_init: Option<Time>,
    /// The end of the hour 0 that firmware started the calendar with in the
    /// 12-hour format, in its seconds. RTC_TR has it after a reset, and ST's
    /// `HAL_RTC_Init` leaves it. It reads as it is, and 1 follows it.
    // TODO: measure on hardware what follows it.
    hour_zero_until: u64,
    /// A system reset happened, which [`Regs::sync`] completes; and it
    /// happened in initialisation mode.
    reset: Option<bool>,
    /// The last RTC domain reset seen.
    domain_reset_at: Time,
    /// The net of [`RTC_DOMAIN_RESET`].
    domain_reset: NetId,
    /// What it tells PWR and TAMP, if the chip has such a line and a TAMP.
    signals: Option<Signals>,
    /// When the calendar reached its largest value, at which it stands.
    overflowed: Option<Time>,
    /// RTC_TS, if the part's package has its pin and the family a model of it.
    timestamp_input: Option<TimestampInput>,
    /// The timestamp while TSF is set.
    stamp: Option<Stamp>,
    /// The timestamps to come, by [`Due::flags_at`].
    due: Vec<Due>,
    /// The net of [`TAMPER_EVENT`], if the chip has a TAMP.
    tamper_event: Option<NetId>,
    /// TSOVF.
    tsovf: bool,
    /// RTC_OUT1 and RTC_OUT2, each if the part's package has its pin and the
    /// family a model of it.
    outputs: [Option<output::Output>; 2],
    /// The net of [`output::TAMPER_FLAGS`], if the chip has a TAMP.
    tamper_flags: Option<NetId>,
    /// The RTCCLK edge at which CALIB takes its pin, its first rising edge
    /// after COE was set, while COE is set.
    calib: Option<u64>,
    /// RTC_CALR.
    calr: u32,
    /// What RTC_CALR makes of RTCCLK for the calendar.
    calibration: Calibration,
    /// The RTCCLK edge at which RECALPF falls.
    recalpf_until: u64,
    /// RTC_TAFCR.
    tafcr: u32,
    /// The flags TAMPxF, bit 0 for input 1.
    tamped: u32,
    /// Its own tamper inputs, by [`Layout::tafcr`].
    tampers: Inputs,
}

impl Regs {
    fn new(
        layout: &'static Layout,
        description: &PeripheralDescription,
        gate: Gate,
        irq: Option<u32>,
        domain_reset: NetId,
        signals: Option<Signals>,
    ) -> Self {
        let registers: Vec<_> = description
            .registers
            .iter()
            .filter_map(|register| {
                let named = Register::named(&register.name)?;
                Some((register.address - description.base, named))
            })
            .collect();
        let backups = registers.iter().filter(|(_, register)| matches!(register, Register::Bkp(_)));
        let backup = vec![0; backups.count()];
        Regs {
            layout,
            base: description.base,
            names: Names::new(description),
            gate,
            registers,
            irq,
            secure_irq: None,
            line: layout.direct_line.map(|(line, _)| DirectLine::new(line)),
            apb: Apb::One,
            requests: None,
            backup,
            protection: [Protection::Locked; 2],
            protected: Protected::default(),
            counter: None,
            prer: PRER_RESET,
            cr: 0,
            alarms: [Alarm::default(); 2],
            wutr: WUTR_RESET,
            events: [Event::default(); 3],
            underflow: Event::default(),
            bin: 0,
            change: None,
            init: None,
            held: (0, DR_RESET),
            shadow: (0, DR_RESET, 0),
            locked: None,
            rsf_from: u64::MAX,
            rsf_kept: false,
            shadow_from: 0,
            left_init: None,
            hour_zero_until: 0,
            reset: None,
            domain_reset_at: Time::ZERO,
            domain_reset,
            signals,
            overflowed: None,
            timestamp_input: None,
            stamp: None,
            due: Vec::new(),
            tamper_event: None,
            tsovf: false,
            outputs: [None; 2],
            tamper_flags: None,
            calib: None,
            calr: 0,
            calibration: Calibration::default(),
            recalpf_until: 0,
            tafcr: 0,
            tamped: 0,
            tampers: Inputs::default(),
        }
    }

    // ---- RTCCLK ----

    fn domain(cx: &BusCx) -> RtcDomain {
        cx.shared::<Shared>().rtc
    }

    /// Whether a reset has switched off the HSE that the RTC counted, which is
    /// not in its domain.
    fn has_lost_hse(&self, cx: &BusCx) -> bool {
        let on_hse = Regs::domain(cx).source == Some(RtcClock::Hse);
        on_hse && Regs::rtcclk(cx).is_none() && self.needs_rtcclk()
    }

    /// RTCCLK's oscillator, while it runs and reaches the RTC.
    fn rtcclk<'a>(cx: &'a BusCx) -> Option<&'a Oscillator> {
        let domain = Regs::domain(cx);
        if !domain.enabled || domain.held {
            return None;
        }
        let shared = cx.shared::<Shared>();
        match domain.source? {
            RtcClock::Lsi => Some(&shared.lsi),
            // RCC_CSR1's LSEON runs the LSE, and the RTC does not ask for it.
            RtcClock::Lse => shared.lse.as_ref().filter(|lse| lse.started().is_some()),
            RtcClock::Hse => shared.hse.as_ref(),
        }
    }

    fn now(cx: &BusCx) -> Time {
        cx.clock.time_of_edge(cx.cycle)
    }

    /// The last RTCCLK edge at or before the cycle being processed.
    fn edge(cx: &BusCx) -> Option<u64> {
        Regs::rtcclk(cx)?.edge_at_or_before(Regs::now(cx))
    }

    /// The first RTCCLK edge after the cycle being processed.
    fn next_edge(cx: &BusCx) -> u64 {
        Regs::edge(cx).map_or(0, |edge| edge + 1)
    }

    /// The RTCCLK edge that takes a write of INIT, ALRxE or WUTE at the cycle
    /// being processed: the first after it, or with [`Layout::write_cutoff`]
    /// the first at least that many cycles after it.
    fn taking_edge(&self, cx: &BusCx) -> u64 {
        let Some(cycles) = self.layout.write_cutoff else { return Regs::next_edge(cx) };
        let time = cx.clock.time_of_edge(cx.cycle + cycles);
        Regs::rtcclk(cx).and_then(|clock| clock.edge_at_or_after(time)).unwrap_or(0)
    }

    /// Half of RTCCLK's period, by which [`Layout::falling_ticks`] brings a
    /// tick forward, or zero.
    fn half_period(&self, cx: &BusCx) -> Time {
        match Regs::rtcclk(cx) {
            Some(clock) if self.layout.falling_ticks => Time::from_ps(500_000_000_000 / clock.hz()),
            _ => Time::ZERO,
        }
    }

    /// The last RTCCLK edge whose tick of ck_apre has come by the cycle being
    /// processed: see [`Layout::falling_ticks`].
    fn calendar_edge(&self, cx: &BusCx) -> Option<u64> {
        Regs::rtcclk(cx)?.edge_at_or_before(Regs::now(cx) + self.half_period(cx))
    }

    fn prediv_a(&self) -> u64 {
        u64::from(self.prer >> 16 & 0x7F) + 1
    }

    fn prediv_s(&self) -> u32 {
        self.prer & PREDIV_S
    }

    fn twelve(&self) -> bool {
        self.cr & FMT != 0
    }

    // ---- the calendar ----

    fn mode(&self) -> Mode {
        match (self.bin & BIN) >> BIN.trailing_zeros() {
            0b00 => Mode::Bcd,
            0b01 => Mode::Binary,
            _ => Mode::Mixed,
        }
    }

    /// The ticks of ck_apre in a second: PREDIV_S + 1, or what BCDU gives.
    ///
    /// RM0456 rev 7 section 63.6.4: "0x0: 1s calendar increment is generated
    /// each time SS\[7:0\] = 0". In binary mode it is the period of the clock
    /// that the wakeup timer counts, section 63.6.7.
    fn second(&self) -> u64 {
        match self.mode() {
            Mode::Bcd => u64::from(self.prediv_s()) + 1,
            _ => 256 << ((self.bin & BCDU) >> BCDU.trailing_zeros()),
        }
    }

    /// The counter's first tick of ck_apre after its base that begins a second.
    ///
    /// In BCD mode, that is the one that loads PREDIV_S after SS was 0. In the
    /// others, the calendar "is updated (1 second increment) each time the
    /// SSR\[BCDU+7:0\] reaches 0", RM0456 rev 7 section 63.3.11.
    // TODO: measure on hardware: whether the second begins as the bits reach 0,
    // or a tick later.
    fn first_second(&self, counter: &Counter) -> u64 {
        let ss = u64::from(counter.ss);
        match self.mode() {
            Mode::Bcd => ss + 1,
            _ => match ss % self.second() {
                0 => self.second(),
                left => left,
            },
        }
    }

    /// The counter's ticks of ck_apre since its base, up to edge `edge`.
    fn ticks(&self, counter: &Counter, edge: u64) -> Option<u64> {
        Some(self.ticking(counter).ticks(edge)?.saturating_sub(counter.base))
    }

    /// The edge of the counter's tick `tick` of ck_apre, counted from its base.
    fn tick_edge(&self, counter: &Counter, tick: u64) -> Option<u64> {
        self.ticking(counter).edge(counter.base + tick)
    }

    /// The value at which SS is loaded with 0xFFFF_FFFF instead of 0, while an
    /// alarm with SSCLR is enabled in binary mode. RM0456 rev 7 section
    /// 63.6.17.
    fn ss_cleared_at(&self) -> Option<u32> {
        let clears = |&i: &usize| self.cr & ALRAE << i != 0 && self.alarms[i].ssr & SSCLR != 0;
        let i = (0..WAKEUP).find(clears).filter(|_| self.mode() == Mode::Binary)?;
        Some(self.alarms[i].binr())
    }

    /// The 32 bits of SS, `ticks` ticks after they were `ss`.
    fn ss_after(&self, ss: u32, ticks: u64) -> u32 {
        let Some(last) = self.ss_cleared_at() else { return ss.wrapping_sub(ticks as u32) };
        let left = ss_left(ss, last);
        match ticks.checked_sub(left + 1) {
            None => ss - ticks as u32,
            Some(rest) => u32::MAX - (rest % (u64::from(u32::MAX - last) + 1)) as u32,
        }
    }

    /// The asynchronous prescaler, as `counter` counts its ticks.
    fn ticking(&self, counter: &Counter) -> Prescaler {
        let (divider, calibration) = (self.prediv_a(), self.calibration);
        Prescaler { from: counter.from, divider, calibration }
    }

    /// The counter's seconds, week day and SS at RTCCLK edge `edge`.
    fn state_at(&self, counter: &Counter, edge: Option<u64>) -> (u64, u32, u32) {
        match counter.stop {
            Some((stop, state)) if edge.is_some_and(|edge| edge >= stop) => state,
            _ => {
                let ticks = edge.and_then(|edge| self.ticks(counter, edge)).unwrap_or(0);
                self.after(counter, ticks)
            }
        }
    }

    /// The calendar's seconds, week day and SS after `ticks` ticks.
    fn after(&self, counter: &Counter, ticks: u64) -> (u64, u32, u32) {
        let (first, second) = (self.first_second(counter), self.second());
        let rest = ticks.checked_sub(first);
        let added = match rest {
            // Section 63.3.11: in binary mode the calendar registers "are not
            // used".
            _ if self.mode() == Mode::Binary => 0,
            None => 0,
            Some(rest) => 1 + rest / second,
        };
        let ss = match (self.mode(), rest) {
            (Mode::Bcd, Some(rest)) => (second - 1 - rest % second) as u32,
            _ => self.ss_after(counter.ss, ticks),
        };
        let seconds = (counter.seconds + added).min(calendar::max());
        let days = seconds / calendar::DAY - counter.seconds / calendar::DAY;
        (seconds, calendar::weekday_after(counter.weekday, days), ss)
    }

    /// RTC_TR, RTC_DR and RTC_SSR at RTCCLK edge `edge`.
    fn calendar_at(&self, edge: Option<u64>) -> (u32, u32, u32) {
        let Some(counter) = &self.counter else { return (0, DR_RESET, 0) };
        let (seconds, weekday, ss) = self.state_at(counter, edge);
        let (tr, dr) = calendar::encode(seconds, weekday, self.twelve());
        (self.hour_zero(tr, seconds), dr, ss)
    }

    /// `tr`, RTC_TR at `seconds` of the calendar, in the hour 0 that the
    /// calendar was started with if that is not over.
    fn hour_zero(&self, tr: u32, seconds: u64) -> u32 {
        if seconds < self.hour_zero_until { tr & !calendar::HOURS } else { tr }
    }

    /// When the calendar, as it counts, reaches its largest value.
    fn overflow(&self, cx: &BusCx) -> Option<Time> {
        let counter = self.counter.as_ref().filter(|_| self.mode() != Mode::Binary)?;
        let ticks = match calendar::max() - counter.seconds {
            0 => 0,
            left => self.first_second(counter) + (left - 1) * self.second(),
        };
        let edge = self.tick_edge(counter, ticks)?;
        Some(Regs::rtcclk(cx)?.edge(edge)? - self.half_period(cx))
    }

    /// The first edge from which copies to the shadow registers are made,
    /// while the calendar counts.
    fn copies_from(&self) -> Option<u64> {
        if self.init.is_some() || self.cr & BYPSHAD != 0 {
            return None;
        }
        self.counter.and_then(|counter| counter.from).map(|from| from.max(self.shadow_from))
    }

    /// The shadow registers at the cycle being processed.
    fn shadow(&self, cx: &BusCx) -> (u32, u32, u32) {
        if self.init.is_some() {
            return (self.held.0, self.held.1, self.shadow.2);
        }
        let copy =
            self.copies_from().zip(self.calendar_edge(cx)).filter(|&(from, edge)| edge >= from);
        match copy {
            Some((_, edge)) => self.calendar_at(Some(edge)),
            None => self.shadow,
        }
    }

    fn rsf(&self, cx: &BusCx) -> bool {
        if self.rsf_kept {
            return true;
        }
        // RM0456 rev 7 section 63.6.4: cleared "while a shift operation is
        // pending".
        if self.shifts() {
            return false;
        }
        let from = self.copies_from().map(|from| from.max(self.rsf_from));
        from.zip(Regs::edge(cx)).is_some_and(|(from, edge)| edge >= from)
    }

    fn initf(&self, cx: &BusCx) -> bool {
        match self.init {
            Some(Init::Ready) => true,
            Some(Init::Pending(at)) => Regs::edge(cx).is_some_and(|edge| edge >= at),
            None => false,
        }
    }

    /// Event `i`'s write flag: ALRAWF, ALRBWF or WUTWF.
    ///
    /// WUTWF stays set until the edge after the one that takes the setting of
    /// WUTE, and in initialisation mode too, as on a revision B STM32G071.
    fn writable(&self, i: usize, cx: &BusCx) -> bool {
        let passed = |at: u64| at == 0 || Regs::edge(cx).is_some_and(|edge| edge >= at);
        if i == WAKEUP && self.cr & WUTE != 0 {
            let until = self.events[WAKEUP].write_until;
            return until != 0 && !passed(until);
        }
        if self.cr & ALRAE << i != 0 || i != WAKEUP && self.init.is_some() {
            return false;
        }
        passed(self.events[i].write_from)
    }

    /// Alarm `i`'s write flag, ALRAWF or ALRBWF.
    fn alarm_writable(&self, i: usize, cx: &BusCx) -> bool {
        !self.layout.alarm_write_flags || self.writable(i, cx)
    }

    /// Section 24.6.4: INITS is set "when the calendar year field is
    /// different from 0".
    fn inits(&self, cx: &BusCx) -> bool {
        self.calendar_at(self.calendar_edge(cx)).1 >> 16 & 0xFF != 0
    }

    // ---- the alarms ----

    /// The bits of SS that `alarm` compares, by its MASKSS.
    ///
    /// "In BCD mode (BIN=00) the overflow bits of the synchronous counter (bits
    /// 31:15) are never compared", RM0456 rev 7 section 63.6.17.
    fn alarm_ss_bits(&self, alarm: &Alarm) -> u32 {
        let most = if self.mode() == Mode::Bcd { 15 } else { 32 };
        ((alarm.ssr & U5_MASKSS) >> 24).min(most)
    }

    /// The first tick of ck_apre after tick `after` at which `alarm`
    /// matches, counting ticks from the counter's base, if it does within
    /// 62 days, which reaches every date RTC_ALRMAR can hold.
    fn next_alarm_tick(&self, alarm: &Alarm, counter: &Counter, after: u64) -> Option<u64> {
        let bits = self.alarm_ss_bits(alarm);
        let mask = u32::MAX.checked_shr(32 - bits).unwrap_or(0);
        let target = alarm.binr();
        let first = after + 1;
        // The ticks from `tick` on until SS matches: it counts down by one with
        // each, and is loaded with 0xFFFF_FFFF, which borrows.
        let until = |tick| u64::from(self.after(counter, tick).2.wrapping_sub(target) & mask);
        if self.mode() == Mode::Binary {
            let Some(last) = self.ss_cleared_at() else { return Some(first + until(first)) };
            // SS matches before it is loaded, after it, or never.
            let left = ss_left(self.after(counter, first).2, last);
            if until(first) <= left {
                return Some(first + until(first));
            }
            let loaded = first + left + 1;
            let is_reached = until(loaded) <= u64::from(u32::MAX - last);
            return is_reached.then(|| loaded + until(loaded));
        }
        let (begins, period) = (self.first_second(counter), self.second());
        let twelve = self.twelve();
        // How far second `second` of the counter is from the next one that may
        // match.
        let miss = |second: u64| {
            let seconds = counter.seconds + second;
            let day = seconds / calendar::DAY;
            let days = day - counter.seconds / calendar::DAY;
            let weekday = calendar::weekday_after(counter.weekday, days);
            if !alarm.day_matches(calendar::date_field(day, weekday)) {
                // The next day's first second.
                return calendar::DAY - seconds % calendar::DAY;
            }
            let tr = calendar::time_field((seconds % calendar::DAY) as u32, twelve);
            u64::from(!alarm.time_matches(self.hour_zero(tr, seconds)))
        };
        let second_of = |tick: u64| if tick < begins { 0 } else { 1 + (tick - begins) / period };
        if u64::from(mask) >= period && self.mode() == Mode::Mixed {
            // SS matches at most once a second.
            let step = 1 << bits;
            let start = first + until(first);
            let ticks = (0..62 * calendar::DAY).map(|i| start + i * step);
            return ticks
                .take_while(|&tick| counter.seconds + second_of(tick) <= calendar::max())
                .find(|&tick| miss(second_of(tick)) == 0);
        }
        // The first tick of second `k` of the counter.
        let begin = |k: u64| if k == 0 { 1 } else { begins + (k - 1) * period };
        let mut k = second_of(first);
        let last = k + 62 * calendar::DAY;
        while k <= last {
            if counter.seconds + k > calendar::max() {
                return None;
            }
            match miss(k) {
                // Section 24.6.14: "The alarm is set when the seconds unit is
                // incremented".
                0 if bits == 0 => {
                    if k >= 1 && begin(k) >= first {
                        return Some(begin(k));
                    }
                    k += 1;
                }
                0 => {
                    let (low, high) = (begin(k).max(first), begin(k + 1) - 1);
                    if low <= high && until(low) <= high - low {
                        return Some(low + until(low));
                    }
                    k += 1;
                }
                seconds => k += seconds,
            }
        }
        None
    }

    /// Whether `alarm` matches at the base of `counter`, a tick that begins a
    /// second if `begins`.
    fn alarm_matches(&self, alarm: &Alarm, counter: &Counter, begins: bool) -> bool {
        let bits = self.alarm_ss_bits(alarm);
        let ss = match bits {
            0 => begins,
            _ => (counter.ss ^ alarm.binr()) << (32 - bits) == 0,
        };
        let (tr, dr) = calendar::encode(counter.seconds, counter.weekday, self.twelve());
        let time = alarm.day_matches(dr) && alarm.time_matches(self.hour_zero(tr, counter.seconds));
        ss && (time || self.mode() == Mode::Binary)
    }

    /// Schedule alarm `i` from after edge `after`.
    fn alarm_schedule(&mut self, i: usize, after: Option<u64>) {
        self.events[i].next = None;
        if self.cr & ALRAE << i == 0 || self.init.is_some() {
            return;
        }
        let Some(counter) = self.counter else { return };
        if counter.from.is_none() {
            return;
        }
        let after_tick = after.and_then(|edge| self.ticks(&counter, edge)).unwrap_or(0);
        let tick = self.next_alarm_tick(&self.alarms[i], &counter, after_tick);
        self.events[i].next = tick.and_then(|tick| self.tick_edge(&counter, tick));
    }

    /// Schedule SSRUF from after edge `after`.
    ///
    /// RM0456 rev 7 section 63.6.20: it is set "when the SSR is reloaded with
    /// 0xFFFF FFFF after reaching 0", "only in binary and mixed modes", and
    /// "not set when SSCLR = 1".
    fn underflow_schedule(&mut self, after: Option<u64>) {
        self.underflow.next = None;
        let counts = self.mode() != Mode::Bcd && self.ss_cleared_at().is_none();
        let Some(counter) = self.counter.filter(|_| counts && self.init.is_none()) else { return };
        let ticks = after.and_then(|edge| self.ticks(&counter, edge)).unwrap_or(0);
        let left = u64::from(self.after(&counter, ticks).2) + 1;
        self.underflow.next = self.tick_edge(&counter, ticks + left);
    }

    // ---- changes of the calendar ----

    /// SHPF: whether a shift is to come.
    fn shifts(&self) -> bool {
        self.change.is_some_and(|change| change.shift)
    }

    /// The counter with its base at its tick `tick`.
    fn rebased(&self, counter: &Counter, tick: u64) -> Counter {
        let (seconds, weekday, ss) = self.after(counter, tick);
        Counter { seconds, weekday, ss, base: counter.base + tick, ..*counter }
    }

    /// Have the timestamps due keep the calendar from before edge `at`.
    fn stamps_save(&mut self, at: u64) {
        for i in 0..self.due.len() {
            let due = self.due[i];
            if due.stamp_at < at && due.saved.is_none() {
                self.due[i].saved = Some(self.calendar_at(Some(due.stamp_at)));
            }
        }
    }

    /// Take the change of the calendar that has come.
    fn change_take(&mut self, change: Change, cx: &BusCx) {
        self.stamps_save(change.at);
        self.change = None;
        self.counter = Some(change.counter);
        for i in 0..WAKEUP {
            if self.cr & ALRAE << i == 0 {
                continue;
            }
            if self.alarm_matches(&self.alarms[i], &change.counter, change.begins) {
                self.event_raise(i, change.at, cx);
            }
            self.alarm_schedule(i, Some(change.at));
        }
        self.underflow_schedule(Some(change.at));
    }

    /// Write RTC_SHIFTR: add SUBFS to SS, and with ADD1S a second to the
    /// calendar, at the second tick of ck_apre.
    ///
    /// RM0456 rev 7 sections 63.3.14 and 63.6.12.
    // TODO: measure on hardware: when SHPF falls, and whether an alarm on the
    // second that ADD1S adds sets its flag (the model: it does).
    fn shiftr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if !self.layout.shifts {
            return refuse("a shift of the RTC's calendar (RTC_SHIFTR)");
        }
        if value & !(ADD1S | SUBFS) != 0 {
            return refuse("a reserved bit of RTC_SHIFTR");
        }
        if self.shifts() {
            // "Writing to this bit has no effect when a shift operation is
            // pending".
            return Ok(());
        }
        let counter = self.change_check("a shift of a calendar that does not count", cx)?;
        if self.cr & WUTE != 0 && self.wakeup_counts_seconds() {
            return refuse("a shift of the calendar while the wakeup timer counts ck_spre");
        }
        if self.cr & COE != 0 && self.cr & COSEL != 0 {
            return refuse("a shift of the calendar while CALIB is at 1 Hz (RTC_CR COE, COSEL)");
        }
        let overflow = match self.mode() {
            Mode::Bcd => 1 << 15,
            Mode::Mixed => self.second() as u32,
            Mode::Binary => 0,
        };
        let subfs = value & SUBFS;
        let ss = self.calendar_at(Regs::edge(cx)).2;
        if ss & overflow != 0 {
            return refuse(
                "a shift of the calendar while SS[15] is set, or in mixed mode SS[BCDU+8], which \
                 the manual rules out",
            );
        }
        let edge = Regs::edge(cx).expect("the calendar counts");
        let ticks = self.ticks(&counter, edge).unwrap_or(0) + 2;
        let before = self.rebased(&counter, ticks - 1);
        let mut after = self.rebased(&counter, ticks);
        let Some(shifted) = after.ss.checked_add(subfs) else {
            return refuse("a shift of SS beyond 0xFFFF FFFF");
        };
        if self.mode() == Mode::Mixed && (after.ss ^ shifted) & !(overflow - 1) != 0 {
            return refuse("a shift in mixed mode that carries into SS[BCDU+8]");
        }
        after.ss = shifted;
        if value & ADD1S != 0 && self.mode() != Mode::Binary {
            if after.seconds == calendar::max() {
                return refuse("a second added to the last of 2099 (RTC_SHIFTR ADD1S)");
            }
            after.seconds += 1;
            let days = u64::from(after.seconds.is_multiple_of(calendar::DAY));
            after.weekday = calendar::weekday_after(after.weekday, days);
        }
        self.change_set(after, after.seconds != before.seconds, true)
    }

    /// Have the calendar go on as `counter` from its base on.
    fn change_set(
        &mut self,
        counter: Counter,
        begins: bool,
        shift: bool,
    ) -> Result<(), PeripheralFault> {
        let at = self.tick_edge(&counter, 0).expect("the calendar counts");
        self.change = Some(Change { at, counter, begins, shift });
        Ok(())
    }

    /// The counter, if it counts and may change.
    fn change_check(&self, what: &'static str, cx: &BusCx) -> Result<Counter, PeripheralFault> {
        let counting = self.counter.filter(|counter| counter.from.is_some());
        let counting = counting.filter(|_| self.init.is_none() && Regs::edge(cx).is_some());
        let Some(counter) = counting else { return Err(PeripheralFault::Unmodelled { what }) };
        if self.change.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "a shift, or adding or subtracting an hour, while another is to come",
            });
        }
        if counter.from > Regs::edge(cx) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(counter)
    }

    /// Take RTC_CR's ADD1H or SUB1H, "effective in the next second".
    ///
    /// RM0456 rev 7 section 63.6.7: "Setting this bit has no effect when
    /// current hour is 0" of SUB1H, and "ADD1H is ignored when SUB1H is set."
    /// It does not say whether ADD1H in the last hour of a day changes the
    /// date.
    // TODO: measure on hardware: ADD1H from 23 h.
    fn hour_change(&mut self, subtract: bool, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let what = "adding or subtracting an hour while the calendar does not count";
        let counter = self.change_check(what, cx)?;
        if self.mode() == Mode::Binary {
            return refuse("adding or subtracting an hour in binary mode");
        }
        let edge = Regs::edge(cx).expect("the calendar counts");
        let ticks = self.ticks(&counter, edge).unwrap_or(0);
        let hour = self.after(&counter, ticks).0 % calendar::DAY / 3600;
        if subtract && hour == 0 {
            return Ok(());
        }
        if !subtract && hour == 23 {
            return refuse("adding an hour in the last hour of a day (RTC_CR ADD1H)");
        }
        let now = self.rebased(&counter, ticks);
        let mut after = self.rebased(&now, self.first_second(&now));
        if after.seconds.is_multiple_of(3600) {
            return refuse(
                "adding or subtracting an hour as the calendar's hour changes, which the manual \
                 warns of",
            );
        }
        if subtract {
            after.seconds -= 3600;
        } else {
            after.seconds += 3600;
        }
        self.change_set(after, true, false)
    }

    // ---- the wakeup timer ----

    /// Whether the wakeup timer counts ck_spre, and not RTCCLK divided.
    fn wakeup_counts_seconds(&self) -> bool {
        self.cr & WUCKSEL >= 0b100
    }

    /// The RTCCLK edges from one of ck_wut to the next, uncalibrated.
    ///
    /// RM0444 rev 6 section 30.6.7: WUCKSEL is "000: RTC/16", "001: RTC/8",
    /// "010: RTC/4", "011: RTC/2" and "1xx: ck_spre".
    fn wakeup_divider(&self) -> u64 {
        match self.cr & WUCKSEL {
            sel @ 0..=0b011 => 16 >> sel,
            _ => self.second() * self.prediv_a(),
        }
    }

    /// How many RTCCLK edges later than otherwise WUTWF follows WUTE, with
    /// WUCKSEL in `cr`: see [`Layout::slow_wutwf`].
    ///
    /// RM0456 rev 7 section 63.3.11: "around 1 ck_wut + 1 RTCCLK cycles", and
    /// "up to 1 ck_apre + 1 RTCCLK cycles" if WUCKSEL\[2\] is 1.
    // TODO: measure on hardware: when WUTWF follows WUTE.
    fn wutwf_delay(&self, cr: u32) -> u64 {
        match cr & WUCKSEL {
            _ if !self.layout.slow_wutwf => 0,
            sel @ 0..=0b011 => 16 >> sel,
            _ => self.prediv_a(),
        }
    }

    /// The edges of ck_wut from one WUTF to the next: WUT + 1.
    ///
    /// RM0444 rev 6 section 30.6.6: "When WUCKSEL\[2\] = 1, the wake-up timer
    /// becomes 17-bits and WUCKSEL\[1\] effectively becomes WUT\[16\]".
    fn wakeup_count(&self) -> u64 {
        let high = if self.cr & WUCKSEL >= 0b110 { 1 << 16 } else { 0 };
        u64::from(high | self.wutr & !WUTOCLR) + 1
    }

    /// Start the wakeup timer, as on a revision B STM32G071, with the edge s
    /// taking the write.
    ///
    /// RTCCLK divided by `div` restarts at s, and WUTF rises at the falling
    /// edge s + (WUT + 1) div + 1.5. That is later than "between WUT and
    /// (WUT + 1) ck_wut cycles after WUTE is set" (RM0444 rev 6 section
    /// 30.6.6). Counting ck_spre, it counts the seconds that roll over from
    /// s + 1.5 on, and WUTF rises at the rising edge after the (WUT + 1)th.
    fn wakeup_start(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if Regs::rtcclk(cx).is_none() {
            return refuse("the RTC's wakeup timer without RTCCLK");
        }
        if self.wutr & !WUTOCLR == 0 && self.cr & WUCKSEL == 0b011 {
            return refuse("the RTC's wakeup timer with WUT 0 and WUCKSEL 011, which is forbidden");
        }
        if self.wakeup_clears_after().is_none() && self.wutr & WUTOCLR != 0 {
            return refuse(
                "the RTC's wakeup timer with WUTOCLR above WUT, which the manual rules out",
            );
        }
        if self.wakeup_counts_seconds() && self.ss_cleared_at().is_some() {
            return refuse("the RTC's wakeup timer counting SS while an alarm clears it (SSCLR)");
        }
        let s = self.taking_edge(cx);
        self.events[WAKEUP].next = if self.wakeup_counts_seconds() {
            let Some(counter) = self.counter.filter(|counter| counter.from.is_some()) else {
                return refuse(
                    "the RTC's wakeup timer counting ck_spre while the calendar does not count",
                );
            };
            // The tick that begins the calendar's first second, and those that
            // begin the others. Each rolls over half a period before its edge.
            let (first, second) = (self.first_second(&counter), self.second());
            let next = self.ticks(&counter, s + 1).map_or(0, |ticks| ticks + 1);
            let first = first + next.saturating_sub(first).next_multiple_of(second);
            self.tick_edge(&counter, first + (self.wakeup_count() - 1) * second)
        } else {
            // The flag comes half a period before this edge: see
            // `Regs::wakeup_lead`.
            Some(s + self.wakeup_count() * self.wakeup_divider() + self.layout.sync_edges)
        };
        Ok(())
    }

    /// The edge of the WUTF that follows the one at `edge`.
    fn wakeup_after(&self, edge: u64) -> Option<u64> {
        self.wakeup_edge(edge, self.wakeup_count())
    }

    /// The edge `count` periods of ck_wut after the one at `edge`.
    fn wakeup_edge(&self, edge: u64, count: u64) -> Option<u64> {
        if !self.wakeup_counts_seconds() {
            return Some(edge + count * self.wakeup_divider());
        }
        let ticking = self.ticking(&self.counter?);
        ticking.edge(ticking.ticks(edge)? + count * self.second())
    }

    /// The periods of ck_wut from WUTF to where hardware clears it, if
    /// WUTOCLR has it do so and is within the counter's range.
    ///
    /// RM0456 rev 7 section 63.6.6: "WUTF is set by hardware when the
    /// auto-reload down-counter reaches 0 and is cleared by hardware when the
    /// auto-reload downcounter reaches WUTOCLR". It counts WUT + 1 periods from
    /// 0 to 0, so it is at WUT a period after 0.
    fn wakeup_clears_after(&self) -> Option<u64> {
        let at = u64::from(self.wutr >> WUTOCLR.trailing_zeros());
        self.wakeup_count().checked_sub(at).filter(|_| at != 0 && at < self.wakeup_count())
    }

    /// How long before its edge WUTF rises: half a period while the wakeup
    /// timer counts RTCCLK divided, as it rises on a falling edge.
    fn wakeup_lead(&self, cx: &BusCx) -> Time {
        match self.wakeup_counts_seconds() {
            true => Time::ZERO,
            false => self.half_period(cx),
        }
    }

    /// When the wakeup timer's flag rises at its edge `edge`.
    fn wakeup_at(&self, edge: u64, cx: &BusCx) -> Option<Time> {
        Some(Regs::rtcclk(cx)?.edge(edge)? - self.wakeup_lead(cx))
    }

    /// Whether RTC_WUTR and WUCKSEL take writes: while WUTWF is set, or WUTE
    /// clear in initialisation mode.
    ///
    /// RM0444 rev 6 sections 30.3.8, 30.6.4, 30.6.6 and 30.6.7.
    fn wakeup_configurable(&self, cx: &BusCx) -> bool {
        self.writable(WAKEUP, cx) || self.cr & WUTE == 0 && self.initf(cx)
    }

    /// Refuse to clear a WUTF that rises again too soon.
    ///
    /// RM0444 rev 6 section 30.6.18: "This flag must be cleared by software at
    /// least 1.5 RTCCLK periods before WUTF is set to 1 again."
    fn wutf_clear_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let Event { flag: Some(_), next: Some(next), .. } = self.events[WAKEUP] else {
            return Ok(());
        };
        let Some(clock) = Regs::rtcclk(cx) else { return Ok(()) };
        let Some(rise) = self.wakeup_at(next, cx) else { return Ok(()) };
        let left = u128::from((rise - Regs::now(cx)).as_ps()) * u128::from(clock.hz());
        if 2 * left < 3 * u128::from(Time::from_secs(1).as_ps()) {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing the RTC's WUTF less than 1.5 RTCCLK periods before it rises again",
            });
        }
        Ok(())
    }

    // ---- the timestamp ----

    /// The RTCCLK edge of the `n`th tick of ck_apre after edge `edge`, while
    /// the calendar counts.
    fn tick_after(&self, edge: u64, n: u64) -> Option<u64> {
        self.prescaler()?.tick_after(edge, n)
    }

    /// Take the tamper events that TAMP has told of: each saves the calendar
    /// at the second tick of ck_apre after it, and sets TSF or TSOVF at the
    /// third, with the tamper's flag. Those from before an RTC domain reset,
    /// after which the calendar does not count, are lost.
    fn tamper_events_take(&mut self, cx: &mut BusCx) {
        let events = std::mem::take(&mut cx.shared_mut::<Shared>().tamper_events);
        self.stamp_tampers(events);
    }

    /// Have the tamper events at the RTCCLK edges `events` take timestamps.
    fn stamp_tampers(&mut self, events: Vec<u64>) {
        for edge in events {
            let ticks = self.tick_after(edge, 2).zip(self.tick_after(edge, 3));
            if let Some((stamp_at, flags_at)) = ticks {
                self.due.push(Due { stamp_at, saved: None, flags_at });
            }
        }
        self.due.sort_by_key(|due| due.flags_at);
    }

    /// Raise the flags of the timestamps due by the cycle being processed:
    /// TSF with the stamp, or TSOVF while TSF is set.
    fn stamps_take(&mut self, cx: &BusCx) {
        let Some(clock) = Regs::rtcclk(cx) else { return };
        while let Some(&Due { stamp_at, saved, flags_at }) = self.due.first() {
            let Some(time) = clock.edge(flags_at).filter(|&time| time <= Regs::now(cx)) else {
                return;
            };
            self.due.remove(0);
            if self.stamp.is_some() {
                self.tsovf = true;
                continue;
            }
            let (tr, dr, ss) = saved.unwrap_or_else(|| self.calendar_at(Some(stamp_at)));
            // RM0444 rev 6 section 30.6.12: RTC_TSDR has no year.
            let at = cx.clock.edge_at_or_after(time);
            self.stamp = Some(Stamp { tr, dr: dr & 0xFF3F, ss, at });
        }
    }

    /// Take an event on RTC_TS at the cycle being processed: TSOVF at once
    /// while TSF is set or due, and otherwise a timestamp at the second tick
    /// of ck_apre.
    fn timestamp_event(&mut self, cx: &BusCx) {
        if self.stamp.is_some() || !self.due.is_empty() {
            self.tsovf = true;
            return;
        }
        let edge =
            Regs::edge(cx).expect("the RTC refuses the timestamp without a counting calendar");
        let at =
            self.tick_after(edge, 2).expect("the RTC refuses the timestamp without a calendar");
        self.due.push(Due { stamp_at: at, saved: None, flags_at: at });
    }

    /// Give and take RTC_TS's pin, and take an event where its seen level
    /// rises while TSE is set.
    fn input_follow(&mut self, cx: &mut BusCx) {
        let on = self.cr & TSE != 0;
        let falling = self.cr & TSEDGE != 0;
        let Some(input) = &mut self.timestamp_input else { return };
        if input.has != on {
            input.has = on;
            let (letter, number) = input.gpio;
            let inputs = cx.shared_mut::<Shared>().inputs.get_mut(&letter);
            let port = inputs.expect("the port of RTC_TS is in the shared state");
            port.timestamp = port.timestamp & !(1 << number) | u16::from(on) << number;
            cx.drive(input.taken, if on { Drive::High } else { Drive::Low });
        }
        let now = Regs::now(cx);
        let high = (on || input.rtc_domain) && {
            let level = cx.nets.reading_at(input.pin.input, now);
            if on && input.level != Some(level) {
                input.level = Some(level);
                if let Some(finding) = Finding::unclear_input(level, input.pin.net, now, BY) {
                    cx.report(finding);
                }
            }
            level == Level::High
        };
        if !on {
            input.level = None;
        }
        let seen = high != falling;
        let event = on && seen && !input.seen;
        input.seen = seen;
        if event {
            self.timestamp_event(cx);
        }
    }

    /// The nets of RTC_TS's pin, while TSE is set, and of the pins of the
    /// RTC's own tamper inputs in edge detection.
    fn watched(&self) -> Vec<NetId> {
        let timestamp = self.timestamp_input.filter(|_| self.cr & TSE != 0);
        let mut nets = self.tampers.watched(&self.tamper_setup());
        nets.extend(timestamp.map(|input| input.pin.net));
        nets
    }

    /// Follow RTC_TS, the tamper inputs and the outputs.
    fn pins_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.input_follow(cx);
        self.tampers_follow(cx)?;
        self.outputs_follow(cx);
        Ok(())
    }

    // ---- the RTC's own tamper inputs ----

    /// What RTC_TAFCR sets the tamper inputs up as.
    fn tamper_setup(&self) -> Setup {
        Setup {
            enabled: tamper_bits(self.tafcr, TAMP1E),
            trg: tamper_bits(self.tafcr, TAMP1TRG),
            masked: 0,
            fltcr: self.tafcr >> 8 & 0xFF,
            tampts: self.tafcr & TAFCR_TAMPTS != 0,
            // RM0316 rev 10 section 27.3.14: "a tamper event is detected as
            // soon as TAMPERx is enabled".
            at_enable: self.layout.tafcr.as_ref().is_some_and(|tafcr| tafcr.event_at_enable),
            at_sample: false,
            prescaler: self.prescaler(),
            by: "a tamper input of the RTC",
        }
    }

    /// Take the events, samples and flags of the RTC's own tamper inputs.
    fn tampers_follow(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.layout.tafcr.is_none() {
            return Ok(());
        }
        let setup = self.tamper_setup();
        let found = self.tampers.detect(&setup, self.tamped, cx)?;
        self.tampers_take(found);
        let found = self.tampers.follow(&setup, self.tamped, cx)?;
        self.tampers_take(found);
        self.stamps_take(cx);
        Ok(())
    }

    /// Raise the flags found, which clear the backup registers, and have the
    /// tamper events take their timestamps.
    fn tampers_take(&mut self, found: Found) {
        self.tamped |= found.flags;
        if found.flags != 0 {
            self.backup.fill(0);
        }
        self.stamp_tampers(found.stamps);
    }

    /// Write RTC_TAFCR.
    fn tafcr_write(
        &mut self,
        layout: &Tafcr,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.tafcr_check(layout, value, cx)?;
        let before = self.tamper_setup();
        let disabled = before.enabled & !tamper_bits(value, TAMP1E);
        if let Some(by) = layout.disable_erratum
            && before.fltcr & TAMPFLT == 0
        {
            let events = self.tampers.high(disabled & before.trg, cx);
            if events != 0 {
                cx.report(Finding::erratum(cx.time(), by));
                let mut found = Found::default();
                self.tampers.edge_events(events, &before, self.tamped, &mut found, cx)?;
                self.tampers_take(found);
            }
        }
        self.tafcr = value;
        Ok(())
    }

    /// Refuse a value of RTC_TAFCR that the model does not have.
    fn tafcr_check(&self, layout: &Tafcr, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if value & !layout.bits != 0 {
            return refuse("a reserved bit of RTC_TAFCR");
        }
        if value & layout.bits & INSEL != 0 {
            return refuse("a reserved input of RTC_TAFCR's TAMP1INSEL or TSINSEL");
        }
        if value & layout.bits & PC_MODES != 0 {
            return refuse("the RTC's control of PC13 to PC15 (RTC_TAFCR PC13MODE to PC15MODE)");
        }
        let (on, was_on) = (tamper_bits(value, TAMP1E), tamper_bits(self.tafcr, TAMP1E));
        if on & !self.tampers.pinned() != 0 {
            return refuse("a tamper input without a pin on the part's package (RTC_TAFCR TAMPxE)");
        }
        let filtering = value >> 8 & TAMPFLT != 0;
        let changed = tamper_bits(value ^ self.tafcr, TAMP1TRG);
        // "TAMPxE must be reset when TAMPxTRG is changed to avoid spuriously
        // setting TAMPxF".
        if on & was_on & changed != 0
            || on & was_on != 0 && (value ^ self.tafcr) & TAFCR_FILTER != 0
        {
            return refuse(
                "a change of RTC_TAFCR's TAMPxTRG or filter while a tamper input is enabled",
            );
        }
        let now = cx.time();
        let clocked = Regs::rtcclk(cx).is_some_and(|clock| clock.edge_at_or_before(now).is_some());
        if on != 0 && filtering && !clocked {
            return refuse("level detection with filtering of the tamper inputs without RTCCLK");
        }
        if value & !self.tafcr & TAFCR_TAMPTS != 0 {
            self.counts_check(cx)?;
        }
        self.open_drain_check(self.cr, value, cx)?;
        self.check_shared_pin(self.cr, value)?;
        let driven = output::driven_nets(cx.shared::<Shared>());
        if self.tampers.nets(on).any(|net| driven.contains(&net)) {
            return refuse(
                "a tamper input on a pin that an output of the RTC drives (RTC_TAFCR TAMPxE)",
            );
        }
        Ok(())
    }

    /// Refuse RTC_TS on the pin of a tamper input with filtering without
    /// TAMPTS, which RM0383 rev 4 section 17.3.12 and RM0316 rev 10 section
    /// 27.3.13 rule out, with RTC_CR at `cr` and RTC_TAFCR at `tafcr`.
    fn check_shared_pin(&self, cr: u32, tafcr: u32) -> Result<(), PeripheralFault> {
        let Some(input) = self.timestamp_input.filter(|_| cr & TSE != 0) else { return Ok(()) };
        let filtering = tafcr >> 8 & TAMPFLT != 0;
        let mut tampers = self.tampers.nets(tamper_bits(tafcr, TAMP1E));
        if filtering && tafcr & TAFCR_TAMPTS == 0 && tampers.any(|net| net == input.pin.net) {
            return Err(PeripheralFault::Unmodelled {
                what: "RTC_TS on the pin of a tamper input with filtering without TAMPTS, which \
                       the manual rules out",
            });
        }
        Ok(())
    }

    // ---- catching up ----

    /// Catch up with RCC, the resets, the clocks, the alarms and the wakeup
    /// timer.
    fn sync(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let domain = Regs::domain(cx);
        if domain.reset_at != self.domain_reset_at {
            // RTCRST, or a power-on reset: section 6.1.3.
            *self = Regs { domain_reset_at: domain.reset_at, ..self.power_on() };
        }
        if self.reset == Some(true) {
            return Err(PeripheralFault::Unmodelled {
                what: "a system reset while the RTC is in initialisation mode",
            });
        }
        if self.reset.is_some()
            && let Some((cycle, edges)) = Regs::copies_after_reset(cx)
        {
            self.reset = None;
            let time = cx.clock.time_of_edge(cycle);
            let edge = Regs::rtcclk(cx).and_then(|clock| clock.edge_at_or_after(time));
            self.rsf_from = edge.map_or(0, |edge| edge + edges);
            self.shadow_from = self.rsf_from;
        }
        if self.overflowed.is_none()
            && let Some(time) = self.overflow(cx)
            && time <= Regs::now(cx)
        {
            self.overflowed = Some(time);
        }
        self.settle(cx);
        let (times, what) = self.layout.min_pclk;
        if let Some(clock) = Regs::rtcclk(cx)
            && self.pclk(cx) < times * clock.hz()
        {
            return Err(PeripheralFault::Unmodelled { what });
        }
        if let Some(change) = self.change
            && Regs::edge(cx).is_some_and(|edge| edge >= change.at)
        {
            self.events_take(change.at, cx);
            self.change_take(change, cx);
        }
        self.events_take(u64::MAX, cx);
        self.tamper_events_take(cx);
        self.stamps_take(cx);
        Ok(())
    }

    /// Raise and clear the flags whose edges, before edge `before`, have come.
    fn events_take(&mut self, before: u64, cx: &BusCx) {
        for i in 0..self.layout.events {
            let has_come = |&edge: &u64| {
                let at = match i {
                    WAKEUP => self.wakeup_at(edge, cx),
                    _ => Regs::rtcclk(cx).and_then(|clock| clock.edge(edge)),
                };
                edge < before && at.is_some_and(|time| time <= Regs::now(cx))
            };
            let Event { next, clears, .. } = self.events[i];
            let (next, clears) = (next.filter(has_come), clears.filter(has_come));
            if clears.is_some() {
                self.events[i].flag = None;
                self.events[i].clears = None;
            }
            if let Some(edge) = next {
                self.event_raise(i, edge, cx);
                if i == WAKEUP {
                    self.events[i].next = self.wakeup_after(edge);
                } else {
                    self.alarm_schedule(i, Some(edge));
                }
            }
        }
        if let Some(edge) = self.underflow.next.filter(|&edge| edge < before)
            && let Some(time) = Regs::rtcclk(cx).and_then(|clock| clock.edge(edge))
            && time <= Regs::now(cx)
        {
            self.underflow.flag = Some(cx.clock.edge_at_or_after(time));
            self.underflow_schedule(Some(edge));
        }
    }

    /// Raise event `i`'s flag at its edge `edge`, and have hardware clear it
    /// again with ALRAFCLR, ALRBFCLR or WUTOCLR.
    ///
    /// RM0456 rev 7 section 63.6.7: "ALRAF is automatically cleared by hardware
    /// after 1 ck_apre cycle."
    fn event_raise(&mut self, i: usize, edge: u64, cx: &BusCx) {
        let time = match i {
            WAKEUP => self.wakeup_at(edge, cx),
            _ => Regs::rtcclk(cx).and_then(|clock| clock.edge(edge)),
        };
        let clears = match i {
            WAKEUP => self.wakeup_clears_after().and_then(|count| self.wakeup_edge(edge, count)),
            _ if self.cr & self.layout.cr_bits & ALRAFCLR << i == 0 => None,
            _ => self.tick_after(edge, 1),
        };
        let event = &mut self.events[i];
        event.flag = time.map(|time| cx.clock.edge_at_or_after(time));
        event.clears = clears;
    }

    /// After a system reset, the cycle from which copies to the shadow
    /// registers are made again, and how many edges after its first.
    ///
    /// None are made in Standby, and then "after up to 4 RTCCLK periods"
    /// (RM0444 rev 6 section 30.3.5), so not before the chip has left it.
    fn copies_after_reset(cx: &BusCx) -> Option<(u64, u64)> {
        match cx.last_reset() {
            Some((Reset::Standby | Reset::Shutdown, _)) => Some((cx.running_since()?, 3)),
            Some((_, cycle)) => Some((cycle, 0)),
            None => Some((0, 0)),
        }
    }

    fn pclk(&self, cx: &BusCx) -> u64 {
        let clocks = &cx.shared::<Shared>().clocks;
        clocks.hclk() / clocks.divider(self.apb)
    }

    /// Fix what RTCCLK's edges have decided by now, INITF, a stop for
    /// initialisation mode and the write flags, so that it no longer needs
    /// them.
    fn settle(&mut self, cx: &BusCx) {
        let Some(edge) = Regs::edge(cx) else { return };
        if let Some(Init::Pending(at)) = self.init
            && edge >= at
        {
            self.init = Some(Init::Ready);
        }
        if let Some(counter) = &mut self.counter
            && let Some((stop, (seconds, weekday, ss))) = counter.stop
            && edge >= stop
        {
            *counter = Counter { seconds, weekday, ss, from: None, base: 0, stop: None };
        }
        for event in &mut self.events {
            if edge >= event.write_from {
                event.write_from = 0;
            }
            if edge >= event.write_until {
                event.write_until = 0;
            }
        }
    }

    /// Whether the RTC still needs RTCCLK's edges, which RCC_CSR1 may then
    /// not stop or change: while the calendar counts or stops or the wakeup
    /// timer counts, or INITF or a write flag is to rise.
    fn needs_rtcclk(&self) -> bool {
        self.counter.is_some_and(|counter| counter.from.is_some())
            || self.cr & WUTE != 0
            || matches!(self.init, Some(Init::Pending(_)))
            || self.write_flag_to_rise().is_some()
            || !self.due.is_empty()
            || self.tampers.needs_clock()
    }

    /// The next edge at which a write flag rises.
    fn write_flag_to_rise(&self) -> Option<u64> {
        let rises = |i: usize| self.events[i].write_from != 0 && self.cr & ALRAE << i == 0;
        (0..3).filter(|&i| rises(i)).map(|i| self.events[i].write_from).min()
    }

    /// The chip goes into Stop mode, where no copies are made.
    fn stop(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let masked = match (&self.line, self.layout.direct_line) {
            (Some(line), _) if line.wakes(cx) => None,
            (Some(_), direct) => direct.map(|(_, masked)| masked),
            _ if !self.layout.autonomous => {
                return Err(PeripheralFault::Unmodelled {
                    what: "Stop and Standby mode with an RTC without a direct line of EXTI",
                });
            }
            _ if let Some(with) = cx.shared::<Shared>().stop_3_with => (!with.rtc).then_some(
                "Stop 3 mode with an interrupt of the RTC on and not as the source of WKUP7 \
                     (PWR_WUCR1 and PWR_WUCR3), so that it does not wake the chip",
            ),
            _ if cx.shared::<Shared>().srdamr & RTCAPBAMEN != 0 => None,
            _ => Some(
                "Stop mode with an interrupt of the RTC on and RCC_SRDAMR's RTCAPBAMEN clear, so \
                 that it does not wake the chip",
            ),
        };
        let standby = cx.shared::<Shared>().standby.is_some();
        let cr = self.cr;
        let events = (0..self.layout.events)
            .map(|i| (cr & ALRAIE << i != 0, cr & ALRAE << i != 0, self.events[i].flag.is_some()));
        let timestamp = (cr & TSIE != 0, cr & TSE != 0, self.stamp.is_some());
        let underflow = (self.ssruie(), self.mode() != Mode::Bcd, self.underflow.flag.is_some());
        for (enabled, on, flagged) in events.chain([timestamp, underflow]) {
            if !enabled {
                continue;
            }
            if let Some(what) = masked.filter(|_| !standby && on) {
                return Err(PeripheralFault::Unmodelled { what });
            }
            if flagged {
                return Err(PeripheralFault::Unmodelled {
                    what: "Stop, Standby or Shutdown mode with a flag of the RTC and its \
                           interrupt enable set, which aborts the entry",
                });
            }
        }
        self.rsf_kept = self.rsf(cx);
        self.shadow = self.shadow(cx);
        self.shadow_from = u64::MAX;
        Ok(())
    }

    /// Tell RCC whether the RTC needs RTCCLK, EXTI and PWR whether it requests
    /// its interrupt, and TAMP whether the calendar has overflowed.
    fn publish(&mut self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().rtc_protected = self.protected;
        cx.shared_mut::<Shared>().rtc_needs_clock = self.needs_rtcclk();
        let misr = self.misr();
        let requests = misr != 0;
        match &mut self.requests {
            Some([alarm, tamp_stamp, wkup]) => {
                alarm.set(misr & (ALRAF | ALRBF) != 0, cx);
                tamp_stamp.set(misr & (TSF | TAMPERS) != 0, cx);
                wkup.set(misr & WUTF != 0, cx);
            }
            None => self.line.iter_mut().for_each(|line| line.follow(requests, cx)),
        }
        let (overflowed, prescaler, sr) = (self.overflowed, self.prescaler(), self.sr());
        if let Some(Signals { wakes, overflows, wake_up, alarms }) = &mut self.signals {
            cx.shared_mut::<Shared>().rtc_prescaler = prescaler;
            cx.shared_mut::<Shared>().tampts = self.cr & TAMPTS != 0;
            cx.shared_mut::<Shared>().calendar_overflowed = overflowed;
            wakes.set(requests, cx);
            overflows.set(overflowed.is_some(), cx);
            wake_up.set(sr & WUTF != 0, cx);
            for (alarm, flag) in alarms.iter_mut().zip([ALRAF, ALRBF]) {
                alarm.set(sr & flag != 0, cx);
            }
        }
    }

    /// The asynchronous prescaler, while the RTC has a calendar or is in
    /// initialisation mode. It stands from INIT until the calendar counts
    /// again.
    fn prescaler(&self) -> Option<Prescaler> {
        if self.init.is_some() {
            let (divider, calibration) = (self.prediv_a(), self.calibration);
            return Some(Prescaler { from: None, divider, calibration });
        }
        let counter = self.counter?;
        let ticking = self.ticking(&counter);
        Some(Prescaler { from: counter.from.filter(|_| counter.stop.is_none()), ..ticking })
    }

    /// These registers as after power-on.
    fn power_on(&self) -> Regs {
        let mut regs = self.clone();
        regs.protection = [Protection::Locked; 2];
        regs.protected = Protected::default();
        regs.counter = None;
        regs.prer = PRER_RESET;
        regs.cr = 0;
        regs.alarms = [Alarm::default(); 2];
        regs.wutr = WUTR_RESET;
        regs.events = [Event::default(); 3];
        regs.underflow = Event::default();
        (regs.bin, regs.change) = (0, None);
        regs.init = None;
        regs.held = (0, DR_RESET);
        regs.shadow = (0, DR_RESET, 0);
        regs.locked = None;
        regs.rsf_from = u64::MAX;
        regs.rsf_kept = false;
        regs.shadow_from = 0;
        regs.left_init = None;
        regs.hour_zero_until = 0;
        regs.overflowed = None;
        regs.reset = None;
        regs.stamp = None;
        regs.due.clear();
        regs.tsovf = false;
        regs.calib = None;
        (regs.calr, regs.recalpf_until) = (0, 0);
        regs.calibration = Calibration::default();
        (regs.tafcr, regs.tamped) = (0, 0);
        regs.tampers.domain_reset();
        regs.backup.fill(0);
        regs
    }

    /// The cycle at which a flag of an alarm or the wakeup timer rises next, or
    /// at which an edge the RTC waits for settles something (see
    /// [`Regs::settle`]), so that RCC learns it no longer needs RTCCLK.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let clock = Regs::rtcclk(cx)?;
        let stop = self.counter.and_then(|counter| counter.stop).map(|(stop, _)| stop);
        let initf = match self.init {
            Some(Init::Pending(at)) => Some(at),
            _ => None,
        };
        let [a, b, _] = self.events.map(|event| event.next.into_iter().chain(event.clears).min());
        let wakeup = self.events[WAKEUP];
        let wakeup = wakeup.next.into_iter().chain(wakeup.clears).min();
        let change = self.change.map(|change| change.at);
        let due = self.due.first().map(|due| due.flags_at);
        let calib = self.calib.filter(|&at| Regs::edge(cx).is_none_or(|edge| edge < at));
        let tamper = self.tampers.next_edge(&self.tamper_setup());
        let others = [change, self.underflow.next];
        let edges = [a, b, stop, initf, self.write_flag_to_rise(), due, calib, tamper];
        let edges = edges.into_iter().chain(others);
        let event = edges.flatten().min().and_then(|edge| clock.edge(edge));
        let wakeup = wakeup.and_then(|edge| self.wakeup_at(edge, cx));
        let overflow = if self.overflowed.is_none() { self.overflow(cx) } else { None };
        let time = event.into_iter().chain(wakeup).chain(overflow).min()?;
        Some(cx.clock.edge_at_or_after(time))
    }

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let Some(irq) = self.irq else { return 0 };
        let raised = |i: usize| {
            self.cr & ALRAIE << i != 0 && self.events[i].flag.is_some_and(|at| at <= cycle)
        };
        let stamped = self.cr & TSIE != 0 && self.stamp.is_some_and(|stamp| stamp.at <= cycle);
        let underflowed = self.ssruie() && self.underflow.flag.is_some_and(|at| at <= cycle);
        let flags = (0..3).filter(|&i| raised(i)).fold(0, |flags, i| flags | ALRAF << i);
        let flags = flags | if stamped { TSF } else { 0 } | if underflowed { SSRUF } else { 0 };
        let secure = self.protected.secure_flags();
        let own = if flags & !secure != 0 { 1 << irq } else { 0 };
        let of_secure = if flags & secure != 0 { self.secure_irq } else { None };
        own | of_secure.map_or(0, |irq| 1 << irq)
    }

    /// Whether SSRUF requests the interrupt.
    fn ssruie(&self) -> bool {
        self.has_binary_mode() && self.cr & SSRUIE != 0
    }

    /// RTC_SR.
    fn sr(&self) -> u32 {
        let flags = (0..3).filter(|&i| self.events[i].flag.is_some()).map(|i| ALRAF << i);
        let tsf = if self.stamp.is_some() { TSF } else { 0 };
        let tsovf = if self.tsovf { TSOVF } else { 0 };
        let ssruf = if self.underflow.flag.is_some() { SSRUF } else { 0 };
        flags.sum::<u32>() | tsf | tsovf | ssruf | (self.tamped * TAMP1F)
    }

    /// RTC_MISR: the flags whose interrupt is enabled. TSIE enables TSF's, and
    /// TSOVMF is set with TSMF: section 30.6.19.
    fn misr(&self) -> u32 {
        let masked = self.sr() & self.cr >> ALRAIE.trailing_zeros() & (ALRAF | ALRBF | WUTF | TSF);
        let overflow = if masked & TSF != 0 && self.tsovf { TSOVF } else { 0 };
        let tampers = if self.tafcr & TAMPIE != 0 { self.tamped * TAMP1F } else { 0 };
        let underflow = if self.ssruie() { self.sr() & SSRUF } else { 0 };
        masked | overflow | tampers | underflow
    }

    // ---- registers ----

    /// The word that an access of `size` at `addr` reaches.
    fn check(&self, addr: u32, size: Size, cx: &BusCx) -> Result<Word, PeripheralFault> {
        if !cx.shared::<Shared>().gates.is_on(self.gate) {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC with its clock disabled in RCC (RTCAPBEN)",
            });
        }
        if Regs::domain(cx).held {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the RTC while RCC_CSR1's RTCRST, or RCC_BDCR's BDRST, holds it \
                       in reset",
            });
        }
        let word = Word::of(addr, size);
        let backup = matches!(self.register(word.addr - self.base), Some(Register::Bkp(_)));
        if size != Size::Word && !(backup && self.layout.narrow_backup) {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the RTC narrower than a word",
            });
        }
        Ok(word)
    }

    /// Refuse to read the calendar of an RTC whose start is unknown.
    fn check_placed(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.counter.is_none() && Regs::rtcclk(cx).is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "the calendar of an RTC not initialised since its reset, while RTCCLK runs",
            });
        }
        Ok(())
    }

    /// Whether reading `register`, RTC_SSR or RTC_TR, does not keep the higher
    /// shadow registers, now at `held`, by [`Layout::lock_erratum`]: the next
    /// copy comes within an APB cycle, and changes them.
    fn fails_to_lock(&self, register: Register, held: (u32, u32), cx: &mut BusCx) -> bool {
        let Some(erratum) = self.layout.lock_erratum else { return false };
        if register == Register::Tr && self.locked.is_some() {
            return false;
        }
        // The copy comes with the calendar's tick.
        let edge = self.calendar_edge(cx).map_or(0, |edge| edge + 1);
        let apb = cx.shared::<Shared>().clocks.divider(self.apb);
        let soon = cx.clock.time_of_edge(cx.cycle + apb);
        let copied = self.copies_from().is_some_and(|from| edge >= from);
        let at = Regs::rtcclk(cx).and_then(|clock| clock.edge(edge));
        let near = at.is_some_and(|at| at - self.half_period(cx) <= soon);
        if !copied || !near {
            return false;
        }
        let (tr, dr, _) = self.calendar_at(Some(edge));
        let changes = dr != held.1 || register == Register::Ssr && tr != held.0;
        if changes {
            cx.report(Finding::erratum(Regs::now(cx), erratum));
        }
        changes
    }

    /// Read RTC_TR, RTC_DR or RTC_SSR.
    fn calendar_read(
        &mut self,
        register: Register,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.check_placed(cx)?;
        if self.cr & BYPSHAD != 0 {
            let (tr, dr, ss) = self.calendar_at(self.calendar_edge(cx));
            return Ok(match register {
                Register::Tr => tr,
                Register::Dr => dr,
                _ => ss,
            });
        }
        if let Some(clock) = Regs::rtcclk(cx)
            && self.pclk(cx) < 7 * clock.hz()
        {
            return Err(PeripheralFault::Unmodelled {
                what: "reading the RTC's shadow registers with PCLK below seven times \
                           RTCCLK, which the manual rules out",
            });
        }
        let (tr, dr, ss) = self.shadow(cx);
        let keeps = register == Register::Dr || !self.fails_to_lock(register, (tr, dr), cx);
        Ok(match register {
            Register::Ssr => {
                self.locked = keeps.then_some((tr, dr));
                ss
            }
            Register::Tr => {
                let (tr, dr) = self.locked.unwrap_or((tr, dr));
                self.locked = keeps.then_some((tr, dr));
                tr
            }
            _ => self.locked.take().map_or(dr, |(_, dr)| dr),
        })
    }

    fn icsr(&self, cx: &BusCx) -> u32 {
        let flag = |on: bool, bit: u32| if on { bit } else { 0 };
        let others = if self.layout.events == 3 {
            flag(self.alarm_writable(1, cx), ALRBWF) | flag(self.writable(WAKEUP, cx), WUTWF)
        } else {
            ICSR_RESERVED
        };
        others
            | self.bin
            | flag(self.shifts(), SHPF)
            | flag(self.recalibrates(cx), RECALPF)
            | flag(self.init.is_some(), INIT)
            | flag(self.initf(cx), INITF)
            | flag(self.rsf(cx), RSF)
            | flag(self.inits(cx), INITS)
            | flag(self.alarm_writable(0, cx), ALRAWF)
    }

    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let word = self.check(addr, size, cx)?;
        self.sync(cx)?;
        self.pins_follow(cx)?;
        let offset = word.addr - self.base;
        let both = self.layout.events == 3;
        use Register::*;
        Ok(match self.register(offset) {
            Some(register @ (Tr | Dr | Ssr)) => self.calendar_read(register, cx)?,
            Some(Icsr) => self.icsr(cx),
            Some(Isr) => self.icsr(cx) | self.sr() << ISR_FLAGS,
            Some(Prer) => self.prer,
            Some(Cr) => self.cr,
            Some(Alrmar) => self.alarms[0].fields,
            Some(Alrmassr) => self.alarms[0].ssr,
            Some(Alrmbr) if both => self.alarms[1].fields,
            Some(Alrmbssr) if both => self.alarms[1].ssr,
            Some(Wutr) if both => self.wutr,
            Some(Sr) => self.sr(),
            Some(Misr) => self.misr() & !self.protected.secure_flags(),
            Some(Smisr) => self.misr() & self.protected.secure_flags(),
            // Cleared with TSF: sections 30.6.11 to 30.6.13.
            Some(Tstr) => self.stamp.map_or(0, |stamp| stamp.tr),
            Some(Tsdr) => self.stamp.map_or(0, |stamp| stamp.dr),
            Some(Tsssr) => self.stamp.map_or(0, |stamp| stamp.ss),
            Some(Calr) => self.calr,
            // Write-only, or taking only 0, or kept by what takes the accesses
            // before the RTC.
            Some(Wpr | Shiftr | Scr | Calibr | Privcfgr | Seccfgr) => 0,
            Some(Alrabinr) => self.alarms[0].binr(),
            Some(Alrbbinr) => self.alarms[1].binr(),
            Some(Tafcr) => self.tafcr,
            Some(Bkp(i)) => word.read(self.backup[i]),
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// The register at `offset`, if the description gives one there.
    fn register(&self, offset: u32) -> Option<Register> {
        self.registers.iter().find(|&&(at, _)| at == offset).map(|&(_, register)| register)
    }

    /// Take a key. Of the STM32U5, RM0456 rev 7 section 63.3.11 has it "be
    /// performed with the privilege and security mode defined by" what protects
    /// the registers, and otherwise "has no effect".
    fn wpr_write(&mut self, value: u32, rights: Rights) -> Result<(), PeripheralFault> {
        if value & !0xFF != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of RTC_WPR" });
        }
        // Section 24.3.7: "Writing a wrong key reactivates the write
        // protection."
        let functions = [Protected::INIT, Protected::CAL];
        for (protection, function) in self.protection.iter_mut().zip(functions) {
            if self.protected.takes(function, rights) {
                *protection = match (*protection, value) {
                    (_, KEY1) => Protection::Half,
                    (Protection::Half, KEY2) => Protection::Unlocked,
                    _ => Protection::Locked,
                };
            }
        }
        Ok(())
    }

    /// Whether it is the STM32U5's, which has binary mode and more that the
    /// others do not.
    fn has_binary_mode(&self) -> bool {
        self.layout.alarm_ssr_bits & SSCLR != 0
    }

    /// Take a write of RTC_ICSR, of which only INIT and RSF can be written.
    ///
    /// Sources disagree on the reserved bits. RM0490 rev 6 section 24.6.4 has
    /// them "kept at reset value", which is 0, while LL_RTC_EnableInitMode and
    /// LL_RTC_DisableInitMode of ST's STM32CubeC0 1.4 write 1 to all of them.
    /// The model ignores what is written there.
    fn icsr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.has_binary_mode() && value & (BIN | BCDU) != self.bin {
            // Section 63.6.4: INIT is "used to program" them too.
            if !self.initf(cx) {
                return Err(PeripheralFault::Unmodelled {
                    what: "a change of RTC_ICSR's BIN or BCDU outside initialisation mode",
                });
            }
            self.bin = value & (BIN | BCDU);
        }
        // RSF is rc_w0: writing 0 clears it until the next copy.
        if value & RSF == 0 {
            self.rsf_kept = false;
            self.rsf_from = Regs::next_edge(cx);
        }
        match (self.init.is_some(), value & INIT != 0) {
            (false, true) => self.init_enter(cx)?,
            (true, false) => self.init_leave(cx)?,
            _ => {}
        }
        Ok(())
    }

    /// Take a write of the STM32F3's or F4's RTC_ISR: writing 0 to a flag
    /// clears it, and the low byte is RTC_ICSR's, which only INIT and RSF of
    /// take writes, and only while the registers are unlocked. RM0316 rev 10
    /// sections 27.3.7 and 27.6.4, and RM0383 rev 4 sections 17.3.5 and 17.6.4.
    ///
    /// The other bits are read-only or reserved, and the model ignores what is
    /// written there, as section 27.6.4 does not say what comes of it.
    // TODO: measure on hardware: what writing 1 to a reserved bit of RTC_ISR
    // does, and how long a flag takes to clear: "cleared 2 APB clock cycles
    // after programming them to 0" (the model: at once).
    fn isr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let flags = ALRAF | ALRBF | WUTF | TSF | TSOVF | TAMPERS;
        self.flags_clear(!value >> ISR_FLAGS & flags, cx)?;
        if self.protection[INITIALISES] == Protection::Unlocked {
            self.icsr_write(value & 0xFF, cx)?;
        }
        Ok(())
    }

    /// Whether firmware sets INIT now "between one and two RTCCLK cycles after
    /// being cleared", when INITF rises at once: ES0568 rev 4 section 2.7.1 and
    /// ES0418 rev 6 section 2.10.1, and ES0287 rev 6 section 2.8.4.
    fn too_soon(&self, hz: u64, cx: &BusCx) -> bool {
        let Some(left) = self.left_init else { return false };
        let cycles = u128::from((Regs::now(cx) - left).as_ps()) * u128::from(hz);
        let cycle = u128::from(Time::from_secs(1).as_ps());
        (cycle..=2 * cycle).contains(&cycles)
    }

    fn init_enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(clock) = Regs::rtcclk(cx) else {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's initialisation mode without RTCCLK",
            });
        };
        if self.cr & WUTE != 0 && self.wakeup_counts_seconds() {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's initialisation mode while its wakeup timer counts ck_spre",
            });
        }
        if self.cr & (TSE | TAMPTS) != 0 || !self.due.is_empty() {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's initialisation mode while its timestamp is enabled or due",
            });
        }
        if self.cr & COE != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's initialisation mode while CALIB is on (RTC_CR COE)",
            });
        }
        if self.recalibrates(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's initialisation mode while RTC_ISR's RECALPF is set",
            });
        }
        if self.change.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's initialisation mode while a shift of the calendar, or an hour \
                       added or subtracted, is to come",
            });
        }
        let erratum = self.layout.init_erratum.filter(|_| self.too_soon(clock.hz(), cx));
        let too_soon = erratum.is_some();
        if let Some(erratum) = erratum {
            cx.report(Finding::erratum(Regs::now(cx), erratum));
        }
        let (tr, dr, ss) = self.shadow(cx);
        self.held = (tr, dr);
        self.shadow = (tr, dr, ss);
        self.locked = None;
        self.rsf_kept = false;
        // INITF rises at the last edge of the synchronisation, and the
        // calendar stops there. With the erratum, it is at once.
        let initf = match self.low_power_from() {
            _ if too_soon => Regs::next_edge(cx) - 1,
            // RM0456 rev 7 section 63.3.11: "If LPCAL=1: INITF is set up to 2
            // ck_apre cycle after INIT bit is set."
            Some(from) => {
                let edge = Regs::edge(cx).unwrap_or(0).max(from);
                self.tick_after(edge, 2).expect("the calendar counts")
            }
            None => self.taking_edge(cx) + self.layout.sync_edges - 1,
        };
        self.init = Some(Init::Pending(initf));
        if let Some(counter) = self.counter
            && counter.from.is_some()
        {
            let state = self.state_at(&counter, Some(initf));
            self.counter = Some(Counter { stop: Some((initf, state)), ..counter });
        }
        for event in &mut self.events[..WAKEUP] {
            event.next = None;
        }
        self.underflow.next = None;
        Ok(())
    }

    fn init_leave(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if !self.initf(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing RTC_ICSR's INIT before INITF is set",
            });
        }
        if Regs::rtcclk(cx).is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "leaving the RTC's initialisation mode without RTCCLK",
            });
        }
        let (tr, dr) = self.held;
        let Some((seconds, weekday)) = calendar::parse(tr, dr, self.twelve()) else {
            return Err(PeripheralFault::Unmodelled {
                what: "RTC_TR and RTC_DR not holding a time and a date in the format FMT gives",
            });
        };
        let is_hour_zero = self.twelve() && tr & calendar::HOURS == 0;
        self.hour_zero_until = if is_hour_zero { (seconds / 3600 + 1) * 3600 } else { 0 };
        // Counting starts again at the fourth edge after the write, or at the
        // edge after the one that takes it.
        let from = match self.layout.falling_ticks {
            true => self.taking_edge(cx) + 1,
            // RM0456 rev 7 section 63.3.11: "If LPCAL=1: the counting restarts
            // after up to 2 RTCCLK + 1 ck_apre."
            false if self.calr & LPCAL != 0 && self.prediv_a().is_power_of_two() => {
                Regs::next_edge(cx) + 1 + self.prediv_a()
            }
            false => Regs::next_edge(cx) + 3,
        };
        // Section 63.3.11: RTC_SSR starts at PREDIV_S in BCD mode, and at
        // 0xFFFF FFFF in the others.
        let ss = if self.mode() == Mode::Bcd { self.prediv_s() } else { u32::MAX };
        self.counter =
            Some(Counter { seconds, weekday, ss, from: Some(from), base: 0, stop: None });
        self.init = None;
        self.calibration = Calibration::new(self.calr);
        self.overflowed = None;
        self.left_init = Some(Regs::now(cx));
        self.shadow = (tr, dr, ss);
        self.rsf_from = from;
        for i in 0..WAKEUP {
            self.alarm_check(i)?;
            self.alarm_schedule(i, Some(from));
        }
        self.underflow_schedule(Some(from));
        Ok(())
    }

    /// The edge from which the calendar counts, while LPCAL has the whole RTC
    /// clocked by ck_apre only: RM0456 rev 7 section 63.3.8.
    fn low_power_from(&self) -> Option<u64> {
        let low_power = self.calr & LPCAL != 0 && self.prediv_a().is_power_of_two();
        self.counter.filter(|_| low_power)?.from
    }

    /// Refuse an alarm the model would get wrong.
    fn alarm_check(&self, i: usize) -> Result<(), PeripheralFault> {
        if self.cr & ALRAE << i == 0 {
            return Ok(());
        }
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if self.alarms[i].ssr & SSCLR != 0 {
            if self.mode() != Mode::Binary {
                return refuse(
                    "an alarm with SSCLR outside binary mode, which the manual rules out",
                );
            }
            if self.cr & ALRAE << (1 - i) != 0 && self.alarms[1 - i].ssr & SSCLR != 0 {
                return refuse("two alarms that clear SSR (RTC_ALRMASSR and RTC_ALRMBSSR SSCLR)");
            }
            if self.cr & WUTE != 0 && self.wakeup_counts_seconds() {
                return refuse(
                    "the RTC's wakeup timer counting SS while an alarm clears it (SSCLR)",
                );
            }
        }
        if self.mode() == Mode::Binary {
            // "The alarm is set when the seconds unit is incremented", and
            // there are no seconds.
            return match self.alarm_ss_bits(&self.alarms[i]) {
                0 => refuse("an alarm in binary mode that does not compare SS (MASKSS at 0)"),
                _ => Ok(()),
            };
        }
        if !calendar::alarm_valid(self.alarms[i].fields, self.twelve()) {
            return Err(PeripheralFault::Unmodelled {
                what: "an alarm that is not a time or day in the format FMT gives",
            });
        }
        if self.alarms[i].fields & MSK1 == 0 && self.mode() == Mode::Bcd && self.prediv_s() < 3 {
            return Err(PeripheralFault::Unmodelled {
                what: "an alarm on the seconds with PREDIV_S below 3, which the manual rules out",
            });
        }
        Ok(())
    }

    fn cr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.cr_check(value, cx)?;
        // ADD1H and SUB1H are "always read as 0".
        let hours = value & (ADD1H | SUB1H);
        let value = value & !hours;
        if hours != 0 {
            self.hour_change(hours & SUB1H != 0, cx)?;
        }
        let old = self.cr;
        let cleared_at = self.ss_cleared_at();
        self.cr = value;
        if self.ss_cleared_at() != cleared_at {
            self.cr = old;
            self.ss_hold(cx)?;
            self.cr = value;
        }
        if value & !old & COE != 0 {
            self.calib = self.calib_rise(cx);
        }
        if (old ^ value) & BYPSHAD != 0 {
            self.locked = None;
            self.rsf_kept = false;
            if value & BYPSHAD == 0 {
                self.rsf_from = Regs::next_edge(cx);
            }
        }
        let synced = self.layout.sync_edges - 1;
        for i in 0..self.layout.events {
            let on = ALRAE << i;
            if old & !value & on != 0 {
                // The write flag rises at the last edge of the synchronisation.
                let taken = match i {
                    WAKEUP => self.taking_edge(cx) + self.wutwf_delay(old),
                    _ => Regs::next_edge(cx),
                };
                self.events[i].next = None;
                if i == WAKEUP {
                    self.events[i].clears = None;
                }
                self.events[i].write_from = taken + synced;
                self.events[i].write_until = 0;
            }
            if i == WAKEUP && value & !old & on != 0 {
                self.events[i].write_from = 0;
                let taken = self.taking_edge(cx) + self.wutwf_delay(value);
                self.events[i].write_until = taken + synced;
            }
            if value & !old & on != 0
                && let Err(fault) = self.enable(i, cx)
            {
                self.cr = old;
                return Err(fault);
            }
        }
        if self.ss_cleared_at() != cleared_at {
            let edge = Regs::edge(cx);
            (0..WAKEUP).for_each(|i| self.alarm_schedule(i, edge));
            self.underflow_schedule(edge);
        }
        Ok(())
    }

    /// Refuse a value of RTC_CR that the model does not have.
    fn cr_check(&self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if value & !self.layout.cr_bits != 0 {
            return refuse("a reserved bit of RTC_CR");
        }
        self.outputs_check(value, cx)?;
        if !self.layout.timestamp && value & (TSE | ITSE | TAMPTS) != 0 {
            return refuse("the RTC's timestamp (RTC_CR TSE, ITSE, TAMPTS)");
        }
        if value & ITSE != 0 && !self.has_binary_mode() {
            return refuse("the RTC's timestamp of the switch to VBAT (RTC_CR ITSE)");
        }
        self.timestamp_check(value, cx)?;
        self.check_shared_pin(value, self.tafcr)?;
        // The STM32U5's SSRUIE has the bit of DCE.
        if value & DCE != 0 && !self.has_binary_mode() {
            return refuse("coarse calibration (RTC_CR DCE)");
        }
        if value & REFCKON != 0 {
            return refuse("the RTC's reference clock detection (RTC_CR REFCKON)");
        }
        if value & (ADD1H | SUB1H) != 0 && !self.layout.shifts {
            return refuse("adding or subtracting an hour (RTC_CR ADD1H, SUB1H)");
        }
        if (value ^ self.cr) & FMT != 0 && !self.initf(cx) {
            return refuse("a change of RTC_CR's FMT outside initialisation mode");
        }
        if (value ^ self.cr) & WUCKSEL != 0
            && (self.cr & WUTE != 0 || !self.wakeup_configurable(cx))
        {
            return refuse("a change of RTC_CR's WUCKSEL while WUTE is set or WUTWF clear");
        }
        if value & !self.cr & WUTE != 0 && !self.wakeup_configurable(cx) {
            return refuse("setting RTC_CR's WUTE again while WUTWF is clear");
        }
        Ok(())
    }

    /// Have SS count on from its value now, as the value changes at which an
    /// alarm clears it.
    fn ss_hold(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.change.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of the alarm that clears SSR while a shift is to come",
            });
        }
        let edge = Regs::edge(cx).unwrap_or(0);
        if let Some(counter) = self.counter.filter(|counter| counter.from.is_some()) {
            let ticks = self.ticks(&counter, edge).unwrap_or(0);
            self.counter = Some(self.rebased(&counter, ticks));
        }
        Ok(())
    }

    /// Refuse a setup of the timestamp, TSE, TSEDGE and TAMPTS in RTC_CR
    /// `value`, that the model does not have.
    fn timestamp_check(&self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        // Section 30.6.7: "TSE must be reset when TSEDGE is changed to avoid
        // unwanted TSF setting."
        if self.cr & TSE != 0 && (value ^ self.cr) & TSEDGE != 0 {
            return refuse("a change of RTC_CR's TSEDGE while TSE is set");
        }
        if value & !self.cr & (TSE | TAMPTS) == 0 {
            return Ok(());
        }
        if value & !self.cr & TSE != 0 && self.timestamp_input.is_none() {
            return refuse("the RTC's timestamp input RTC_TS without a pin on the part's package");
        }
        self.counts_check(cx)
    }

    /// Refuse the timestamp while the calendar does not count.
    fn counts_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let counts = self.counter.is_some_and(|counter| counter.from.is_some());
        if !counts || self.init.is_some() || Regs::rtcclk(cx).is_none() {
            return refuse("the RTC's timestamp while the calendar does not count");
        }
        Ok(())
    }

    /// Enable alarm `i`, or the wakeup timer.
    fn enable(&mut self, i: usize, cx: &BusCx) -> Result<(), PeripheralFault> {
        if i == WAKEUP {
            return self.wakeup_start(cx);
        }
        if self.counter.is_none() && Regs::rtcclk(cx).is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "the alarm of an RTC not initialised since its reset, while RTCCLK runs",
            });
        }
        self.alarm_check(i)?;
        let after = match self.layout.write_cutoff {
            Some(_) => Some(self.taking_edge(cx)),
            None => Regs::edge(cx),
        };
        self.alarm_schedule(i, after);
        Ok(())
    }

    /// Write RTC_TR, RTC_DR or RTC_PRER, which take writes in initialisation
    /// mode only.
    fn initialisation_write(
        &mut self,
        register: Register,
        value: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let (bits, reserved, outside) = match register {
            Register::Tr => (
                TR_BITS,
                "a reserved bit of RTC_TR",
                "a write to RTC_TR or RTC_DR outside initialisation mode",
            ),
            Register::Dr => (
                DR_BITS,
                "a reserved bit of RTC_DR",
                "a write to RTC_TR or RTC_DR outside initialisation mode",
            ),
            _ => (
                PREDIV_A | PREDIV_S,
                "a reserved bit of RTC_PRER",
                "a write to RTC_PRER outside initialisation mode",
            ),
        };
        if value & !bits != 0 {
            return refuse(reserved);
        }
        if !self.initf(cx) {
            return refuse(outside);
        }
        match register {
            Register::Tr => self.held.0 = value,
            Register::Dr => self.held.1 = value,
            _ => self.prer = value,
        }
        Ok(())
    }

    /// Write alarm `i`'s RTC_ALRMxSSR if `sub_second`, or its RTC_ALRMxR.
    ///
    /// They take writes while ALRxWF or INITF is set. Where ALRxWF always
    /// reads 1, they take writes while the alarm is disabled or in
    /// initialisation mode, and RTC_ALRMxR ignores them otherwise, as on a
    /// revision B STM32G071.
    fn alarm_write(
        &mut self,
        i: usize,
        sub_second: bool,
        value: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if sub_second && value & !self.layout.alarm_ssr_bits != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "a reserved bit of RTC_ALRMASSR or RTC_ALRMBSSR",
            });
        }
        self.alarm_disabled_check(i)?;
        let enabled = self.cr & ALRAE << i != 0 && !self.initf(cx);
        if !self.layout.alarm_write_flags && enabled {
            if sub_second {
                return Err(PeripheralFault::Unmodelled {
                    what: "a write to RTC_ALRMASSR or RTC_ALRMBSSR while its alarm is enabled, \
                           outside initialisation mode",
                });
            }
            return Ok(());
        }
        if self.layout.alarm_write_flags && !self.writable(i, cx) && !self.initf(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to an alarm's registers while its write flag in RTC_ICSR is clear, \
                       outside initialisation mode",
            });
        }
        let alarm = &mut self.alarms[i];
        if sub_second {
            alarm.ssr = value;
        } else {
            alarm.fields = value;
        }
        Ok(())
    }

    /// Refuse a write of alarm `i`'s registers while it is enabled, on an RTC
    /// that has no ALRxWF and was not seen to ignore it.
    fn alarm_disabled_check(&self, i: usize) -> Result<(), PeripheralFault> {
        let layout = self.layout;
        if layout.alarm_write_flags || layout.writes_ignored || self.cr & ALRAE << i == 0 {
            return Ok(());
        }
        Err(PeripheralFault::Unmodelled {
            what: "a write to an alarm's registers while it is enabled, which the manual rules out",
        })
    }

    /// Write alarm `i`'s RTC_ALRxBINR.
    fn binr_write(&mut self, i: usize, value: u32) -> Result<(), PeripheralFault> {
        self.alarm_disabled_check(i)?;
        let alarm = &mut self.alarms[i];
        alarm.ss_high = value & !ALARM_SS;
        alarm.ssr = alarm.ssr & !ALARM_SS | value & ALARM_SS;
        Ok(())
    }

    /// Write RTC_WUTR.
    ///
    /// It ignores a write while WUTE is set and WUTWF clear, as on a revision B
    /// STM32G071.
    fn wutr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & WUTOCLR != 0 && !self.has_binary_mode() {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of RTC_WUTR" });
        }
        if self.cr & WUTE != 0 && self.layout.writes_ignored {
            if self.writable(WAKEUP, cx) {
                return Err(PeripheralFault::Unmodelled {
                    what: "a write to RTC_WUTR after WUTE is set, while WUTWF still reads 1",
                });
            }
            return Ok(());
        }
        if self.cr & WUTE != 0 || !self.wakeup_configurable(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to RTC_WUTR while WUTE is set or WUTWF clear",
            });
        }
        self.wutr = value;
        Ok(())
    }

    // ---- the smooth calibration ----

    /// RECALPF: whether the last write of RTC_CALR is still to be taken into
    /// account. It falls with a tick of ck_apre.
    fn recalibrates(&self, cx: &BusCx) -> bool {
        self.recalpf_until != 0
            && self.calendar_edge(cx).is_none_or(|edge| edge < self.recalpf_until)
    }

    /// Write RTC_CALR, which counts from the second tick of ck_apre on. See
    /// [`calibration`].
    fn calr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if value & !self.layout.calr_bits != 0 {
            return refuse("a reserved bit of RTC_CALR");
        }
        let window = value & (CALW8 | CALW16);
        if window == CALW8 | CALW16 {
            return refuse("RTC_CALR with both CALW8 and CALW16, which the manual rules out");
        }
        if value & CALP != 0 && window != 0 {
            return refuse("smooth calibration with CALP and CALW8 or CALW16 (RTC_CALR)");
        }
        let counter = self.counter.filter(|_| self.init.is_none());
        let Some((counter, from)) = counter.and_then(|counter| Some((counter, counter.from?)))
        else {
            return match value == 0 && self.calr == 0 {
                true => Ok(()),
                false => refuse("a write to RTC_CALR while the calendar does not count"),
            };
        };
        if self.recalibrates(cx) {
            return refuse("a write to RTC_CALR while RTC_ISR's RECALPF is set");
        }
        if self.change.is_some() {
            return refuse(
                "a write to RTC_CALR while a shift of the calendar, or an hour added or \
                 subtracted, is to come",
            );
        }
        if (value | self.calr & LPCAL) != 0 && self.cr & COE != 0 {
            return refuse("smooth calibration while CALIB is on (RTC_CALR, RTC_CR COE)");
        }
        if self.tampers.needs_clock() || !self.due.is_empty() {
            return refuse(
                "a write to RTC_CALR while a tamper input filters or a timestamp is due",
            );
        }
        self.calr = calr_stuck(value);
        let old = self.ticking(&counter);
        let edge = self.calendar_edge(cx).unwrap_or(0);
        let since = old.tick_after(edge, 2).expect("the calendar counts") - from;
        self.calibration.change(self.calr, since, old.divider);
        let new = self.ticking(&counter);
        self.recalpf_until = new.tick_after(edge, 4).expect("the calendar counts");
        // What waits for a tick waits for the same one.
        let seconds = self.wakeup_counts_seconds();
        for (i, event) in self.events.iter_mut().enumerate() {
            if i != WAKEUP || seconds {
                let moved = |edge| old.ticks(edge).and_then(|tick| new.edge(tick));
                event.next = event.next.and_then(moved);
                event.clears = event.clears.and_then(moved);
            }
        }
        let tick = self.underflow.next.and_then(|edge| old.ticks(edge));
        self.underflow.next = tick.and_then(|tick| new.edge(tick));
        Ok(())
    }

    /// Write RTC_SCR, which clears the flags of its set bits.
    fn scr_write(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & !self.layout.scr_bits != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of RTC_SCR" });
        }
        self.flags_clear(value, cx)
    }

    /// Clear the flags `flags`, as RTC_SR has them.
    fn flags_clear(&mut self, flags: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if flags & WUTF != 0 {
            self.wutf_clear_check(cx)?;
        }
        for (i, event) in self.events.iter_mut().enumerate() {
            if flags & ALRAF << i != 0 {
                event.flag = None;
            }
        }
        if flags & TSF != 0 {
            self.stamp = None;
        }
        if flags & TSOVF != 0 {
            self.tsovf = false;
        }
        if flags & SSRUF != 0 {
            self.underflow.flag = None;
        }
        self.tamped &= !((flags & TAMPERS) / TAMP1F);
        Ok(())
    }

    fn register_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let word = self.check(addr, size, cx)?;
        self.sync(cx)?;
        self.pins_follow(cx)?;
        let offset = word.addr - self.base;
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if let Some(what) = self.layout.dbp
            && !cx.shared::<Shared>().dbp
        {
            return refuse(what);
        }
        use Register::*;
        let register = self.register(offset);
        let protected =
            matches!(register, Some(Tr | Dr | Icsr | Prer | Cr | Calr | Calibr | Shiftr));
        let of_timers = matches!(register, Some(Wutr | Alrmar | Alrmassr | Alrmbr | Alrmbssr));
        let protected = protected || of_timers && self.layout.timers_protected;
        let mut value = value;
        // Section 24.3.7: the register is write-protected.
        let is_locked = self.protection.map(|protection| protection != Protection::Unlocked);
        let calibrates = matches!(register, Some(Calr | Calibr | Shiftr));
        let (kept, bits) = match register {
            _ if !protected || is_locked == [false; 2] => (0, 0),
            Some(Icsr) if !self.layout.timers_protected => {
                let bits = if is_locked[INITIALISES] { INIT | BIN | BCDU } else { 0 };
                (if self.init.is_some() { INIT } else { 0 }, bits)
            }
            Some(Cr) if !self.layout.timers_protected => {
                let bits = [FMT, SUB1H | ADD1H | REFCKON];
                let locked = bits.iter().zip(is_locked).filter(|(_, is_locked)| *is_locked);
                (self.cr, locked.fold(0, |all, (bits, _)| all | bits))
            }
            _ if is_locked[usize::from(calibrates)] => return Ok(()),
            _ => (0, 0),
        };
        value = value & !bits | kept & bits;
        let both = self.layout.events == 3;
        match register {
            Some(register @ (Tr | Dr | Prer)) => self.initialisation_write(register, value, cx)?,
            Some(Icsr) => self.icsr_write(value, cx)?,
            Some(Isr) => self.isr_write(value, cx)?,
            Some(Cr) => self.cr_write(value, cx)?,
            Some(Wpr) => self.wpr_write(value, cx.rights())?,
            Some(Calr) if self.layout.calr_bits != 0 => self.calr_write(value, cx)?,
            Some(Calr) if value != 0 => return refuse("smooth calibration (RTC_CALR)"),
            Some(Calibr) if value != 0 => return refuse("coarse calibration (RTC_CALIBR)"),
            Some(Shiftr) => self.shiftr_write(value, cx)?,
            Some(Alrmar) => self.alarm_write(0, false, value, cx)?,
            Some(Alrmassr) => self.alarm_write(0, true, value, cx)?,
            Some(Alrmbr) if both => self.alarm_write(1, false, value, cx)?,
            Some(Alrmbssr) if both => self.alarm_write(1, true, value, cx)?,
            Some(Wutr) if both => self.wutr_write(value, cx)?,
            Some(Tafcr) if let Some(layout) = &self.layout.tafcr => {
                self.tafcr_write(layout, value, cx)?;
            }
            Some(Alrabinr) => self.binr_write(0, value)?,
            Some(Alrbbinr) => self.binr_write(1, value)?,
            // What takes the accesses before the RTC has them.
            Some(Privcfgr | Seccfgr) => self.protected = cx.shared::<Shared>().rtc_protected,
            // The others' RTC_CALR and RTC_CALIBR at 0 change nothing, and the
            // rest are read-only.
            Some(Calr | Calibr | Ssr | Tstr | Tsdr | Tsssr | Sr | Misr | Smisr) => {}
            Some(Scr) => self.scr_write(value, cx)?,
            // RM0383 rev 4 section 17.6.20 and RM0316 rev 10 section 27.6.19:
            // "This register is reset on a tamper detection event, as long as
            // TAMPxF=1".
            Some(Bkp(_)) if self.tamped != 0 => {}
            Some(Bkp(i)) => self.backup[i] = word.written(value),
            _ => return Err(self.names.no_model(offset)),
        }
        self.pins_follow(cx)
    }
}

/// The ticks from SS at `ss` until an alarm that clears it at `last` has it
/// loaded again, less one. Below `last`, SS counts on through 0.
fn ss_left(ss: u32, last: u32) -> u64 {
    u64::from(if ss >= last { ss - last } else { ss })
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let read = self.register_read(addr, size, cx);
        self.publish(cx);
        read
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let written = self.register_write(addr, size, value, cx);
        self.publish(cx);
        written
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    /// The RTC is in the RTC domain, which only a power-on reset resets
    /// here. But "The system reset unduly resets the RTC registers" of the C0
    /// (ES0568 rev 4 section 2.7.3).
    ///
    /// A system reset of the G0 resets the shadow registers, INIT, INITF and
    /// RSF (RM0444 rev 6 sections 30.3.10 and 30.6.4: "not affected, except
    /// INIT, INITF, and RSF bits which are cleared to 0"). Standby and Shutdown
    /// power down the C0's, as table 27 and section 24.4 have it. The G0's
    /// keeps its supply (RM0444 rev 6 sections 5.1.1 and 30.4).
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        let off = matches!(cause, Reset::Standby | Reset::Shutdown);
        let lost = cause == Reset::PowerOn || off && !self.layout.in_standby;
        let lost = lost || self.layout.lost_at_reset;
        self.outputs.iter_mut().flatten().for_each(|output| output.reset(!lost));
        self.tampers.reset();
        if lost {
            let had = self.timestamp_input.is_some_and(|input| input.has);
            let (outputs, tampers) = (self.outputs, self.tampers);
            self.clone_from(initial);
            // Give back the pins that the RTC had.
            if let Some(input) = &mut self.timestamp_input {
                input.has = had;
            }
            self.outputs = outputs;
            self.tampers = tampers;
            self.tampers.domain_reset();
            self.tampers.pins_give(0, cx);
            self.input_follow(cx);
            self.outputs_follow(cx);
            return;
        }
        // The function starts again, and has let go of them. The outputs, in
        // the RTC domain, take their pins again.
        self.signals = initial.signals;
        self.outputs_follow(cx);
        let in_init = self.init.take().is_some();
        self.shadow = (0, DR_RESET, 0);
        self.held = (0, DR_RESET);
        self.locked = None;
        self.rsf_kept = false;
        self.reset = Some(in_init);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(_) => self.stop(cx)?,
            None => self.shadow_from = Regs::edge(cx).map_or(0, |edge| edge + 4),
        }
        Ok(false)
    }
}

pub mod calibration;
pub mod output;
#[cfg(feature = "stm32u5")]
pub mod u5;

#[cfg(all(test, feature = "stm32f3"))]
mod f3_tests;
#[cfg(all(test, feature = "stm32f4"))]
mod f4_tests;
#[cfg(all(test, feature = "stm32g0"))]
pub(crate) mod g0_tests;
#[cfg(all(test, feature = "stm32f4"))]
mod tafcr_tests;
#[cfg(test)]
pub(crate) mod testing;
#[cfg(all(test, feature = "stm32c0"))]
mod tests;
#[cfg(all(test, feature = "stm32g0"))]
mod timestamp_tests;
#[cfg(all(test, feature = "stm32u5"))]
mod u5_calendar_tests;
#[cfg(all(test, feature = "stm32u5"))]
pub(crate) mod u5_tests;
