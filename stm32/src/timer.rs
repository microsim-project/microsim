//! The timers of the STM32C0, the STM32G0, the STM32F3, the STM32F4 and the
//! STM32U5.
//!
//! Another family's timers with these registers can use the model through
//! [`add`], with a table of [`Capabilities`] of their own.
//!
//! The C0's TIM1, TIM3, TIM14, TIM16 and TIM17 follow RM0490 rev 6 chapters 17
//! to 20, and the G0's, with TIM2, TIM6, TIM7 and TIM15, RM0444 rev 6 chapters
//! 21 to 25 (see [`g0`]). The F3's follow RM0316 rev 10 (see [`f3`]), and the
//! F4's RM0383 rev 4 (see [`f4`]). The U5's follow RM0456 rev 7 (see [`u5`]).
//! The sections cited are RM0490's.
//!
//! Each is a counter with a prescaler, an update interrupt, and channels as
//! outputs, for output compare and PWM, or as inputs, for input capture.
//!
//! TIM14 counts up and has one channel, which captures. TIM3 also counts down,
//! or up and down (centre-aligned), and has four channels, which capture too.
//! TIM16 and TIM17 count up and have one channel, which captures, with a
//! repetition counter and the main output enable of the break. TIM1 has what
//! TIM3 and TIM16 have, on four channels, and channels 5 and 6, which compare
//! but have no pin, with two interrupt lines. The G0's TIM2 is TIM3 with a
//! 32-bit counter, ARR and CCRx. Its TIM6 and TIM7 count up and have no
//! channels, their update requesting the interrupt and the DMA. Its TIM15
//! counts up and has two channels, which capture, the first with a
//! complementary output, with the repetition counter, the break and the slave
//! mode controller. All are the one model, which takes the registers and
//! settings its [`Capabilities`] name.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which count and capture in [`Regs::catch_up`]
//! before every access, and the function wakes at each tick that does more
//! than count and at each change of an input that a channel captures, to drive
//! the pins and to raise the interrupt. Channel n drives its pin through the
//! signal `<TIMx>_CHn` and reads it through `<TIMx>_CHn_IN`, which the GPIO
//! ports route to pins in alternate-function mode.
//!
//! # Timing model
//!
//! The prescaler counts CK_PSC, the timer clock TIMPCLK. That is PCLK when the
//! APB prescaler is 1, else twice PCLK (RM0490 rev 6 section 6.2.11), so one
//! CK_PSC cycle lasts one HCLK cycle with an APB prescaler of 1 or 2 and half
//! the prescaler's HCLK cycles above that. The APB prescaler cannot change
//! while the counter runs. The F4's TIMPRE raises that to four times PCLK: see
//! [`Clocks::timer_divider`](crate::clocks::Clocks::timer_divider).
//!
//! On the G071's revision B, "TIM16 and TIM17 are unduly clocked by SYSCLK"
//! whatever the prescalers (ES0418 rev 6 section 2.8.6), as a revision B
//! STM32G071 on a NUCLEO-G071RB does with HPRE 2 and 4. Each counts in a clock
//! domain of its own, which RCC runs at SYSCLK while its gate is open and Stop
//! mode does not stop SYSCLK (see [`crate::gate`]). Counting with SYSCLK above
//! four times PCLK, where the timers are no longer "fully functional", is a
//! finding.
//!
//! On the G071, RCC_CCIPR selects TIMPCLK or PLLQCLK for TIM1 and TIM15
//! (RM0444 rev 6 section 5.2.13), as a revision B STM32G071 on a
//! NUCLEO-G071RB counts them. Each counts in a clock domain of its own too,
//! which follows the chip's clock for TIMPCLK and runs at PLLQCLK otherwise.
//!
//! The counter starts one CK_PSC cycle after CEN is set (section 18.3.1,
//! figures 168 and 169) and steps once every PSC + 1 CK_PSC cycles, the
//! prescaler counting from where it stopped. Counting up, it counts from 0 to
//! the auto-reload value and back to 0, which is the overflow. Counting down,
//! it counts from the auto-reload value to 0 and back to the auto-reload value,
//! which is the underflow. Centre-aligned, it counts up from 0 to the
//! auto-reload value, the overflow, and down to 0, the underflow, turning at
//! each (section 18.3.2, figure 131). The overflow and the underflow are update
//! events (UEV) unless UDIS is set. An update event sets UIF and loads the
//! active PSC, ARR and CCRx from their preload registers, before a counter
//! counting down takes the auto-reload value. ARR and CCRx without preload take
//! a write at once. UG in TIMx_EGR clears the counter and the prescaler, or
//! sets the counter to the auto-reload value counting down, and is an update
//! event unless UDIS is set, which sets UIF unless URS is set too (section
//! 18.4.6).
//!
//! TIM1, TIM16 and TIM17 make the update event of an overflow or underflow
//! only when their repetition counter is 0, which reloads it from TIMx_RCR.
//! Other overflows and underflows count it down. UG reloads it and is an update
//! event whatever it holds (sections 17.3.3 and 20.4.3).
//!
//! The comparison of a channel (section 18.3.8) matches on the tick that
//! makes the counter equal to the active CCRx. That sets CCxIF and, in the
//! output compare modes, sets, clears or toggles OCxREF. With CCRx above ARR
//! the counter never matches, and CCxIF goes high at the overflow, or the
//! underflow counting down, instead (section 18.4.5). Centre-aligned, CMS
//! chooses whether a match counting up, counting down or both sets CCxIF.
//!
//! PWM mode 1 holds OCxREF high while the counter is below CCRx counting up,
//! and while it is not above CCRx counting down. PWM mode 2 is the inverse
//! (section 18.4.8). OCxREF follows the comparison when its result changes,
//! and when the mode switches from frozen to PWM. The pin is OCxREF, inverted
//! by CCxP, while CCxE is set, and not driven otherwise (table 86).
//!
//! The pin and the trigger outputs have OCxREFC, which is OCxREF but for three
//! modes. A combined mode makes it the OR or the AND of the OCxREF of the two
//! channels of a pair, 1 and 2, 3 and 4 or 5 and 6. An asymmetric mode makes it
//! the channel's own OCxREF counting up and the other's counting down. GC5Cx in
//! TIM1_CCR5 ANDs OC5REF with that of channel x (sections 17.3.12 to 17.3.14).
//!
//! TIM1's channels 1 to 3, and TIM16's and TIM17's channel, have a
//! complementary output OCxN, which drives the signal `<TIMx>_CHnN` and is
//! enabled by CCxNE. The two outputs follow tables 82 and 94. With MOE set in
//! TIMx_BDTR and only one of CCxE and CCxNE set, that output is OCxREF,
//! inverted by CCxP or CCxNP, and the other is inactive with OSSR set or not
//! driven without. With both set, OCx is OCxREF and OCxN its inverse, each
//! inverted by its polarity bit, and each output's change to active comes a
//! dead-time after the change of OCxREF that makes it. A pulse shorter than the
//! dead-time is lost (sections 17.3.15 and 20.4.12). The dead-time is DTG in
//! TIMx_BDTR times tDTS, the timer clock times 1, 2 or 4 as CKD says, for DTG
//! below 128. Above, it is (64 + `DTG[5:0]`) × 2, (32 + `DTG[4:0]`) × 8 or
//! (32 + `DTG[4:0]`) × 16 times tDTS as `DTG[7:5]` is 10x, 110 or 111 (section
//! 17.4.20). On the second generation, TIMx_DTR2 can give OCxN a dead-time of
//! its own, and have both wait for the update event (RM0456 rev 7 section
//! 54.3.15). A channel without a complementary output, on TIM1 or the others,
//! drives its pin as OCxREF, inverted by CCxP, while CCxE is set, and is not
//! driven otherwise.
//!
//! With MOE clear, both outputs of a channel are at their idle levels OISx and
//! OISxN while OSSI and either of CCxE and CCxNE are set, and not driven
//! otherwise. When MOE falls, a channel with a complementary output first has
//! both at their inactive levels, for the dead-time and two cycles of the timer
//! clock. Idle levels that would have both active leave both inactive (section
//! 17.3.16 and figure 101). MOE is clear after reset, and BG in TIMx_EGR clears
//! it and sets BIF, as B2G does on TIM1 with B2IF. With AOE set, the next
//! update event sets it again (section 20.4.13).
//!
//! LOCK in TIMx_BDTR write-protects settings: from level 1 the dead-time, the
//! idle levels, the break's settings and TIMx_AF1 and TIM1_AF2, from level 2
//! also OSSI, OSSR and the polarity of output channels, and at level 3 also
//! their OCxM and OCxPE. A write leaves the protected bits as they are. The
//! first write of TIMx_BDTR sets LOCK until the next reset, also to 0 (section
//! 17.4.20).
//!
//! TIM1, TIM16 and TIM17 read the break input BKIN, and TIM1 also BKIN2,
//! through the signals `<TIMx>_BKIN` and `<TIMx>_BKIN2`, or with `_IN` where
//! they can be bidirectional. A break is enabled by
//! BKE or BK2E in TIMx_BDTR and BKINE or BK2INE in TIMx_AF1 or TIM1_AF2, and
//! requested while its input is at its active level. That is high when one of
//! BKINP and BKP is set, or of BK2INP and BK2P, and low when neither or both
//! are, as BKINP inverts the input before BKP selects (figures 100 and 207).
//! Section 20.6.17 has TIM16's and TIM17's BKINP set the active level alone,
//! but a revision B STM32G071 inverts the input before BKP on TIM16 as on
//! TIM1, and so does BKCMP1P with COMP1's output (ENG-1147, 2026-12-22). A
//! break that becomes requested clears MOE and sets BIF or B2IF. Without a
//! filter it turns the outputs off at once, also between two edges of HCLK, and
//! the registers show it from the next edge. While it is requested, MOE cannot
//! be set, by software or by AOE, and BIF or B2IF cannot be cleared (section
//! 17.3.16). BKF and BK2F filter the inputs (see `timer/filter.rs`). BIE
//! enables the interrupt of both flags. A write of BKE, BKP, BK2E or BK2P acts
//! from the cycle at which a read shows it, one APB clock cycle after the
//! write. Break 2 holds the outputs at their inactive levels, until break 1
//! has them go on to the idle levels (table 78 and figure 102). On a chip that
//! ORs its internal break sources with BKIN after BKP, they reach the timer on
//! the signal `<TIMx>_BRK_ACTH` (see [`internal_break_of`]).
//!
//! With BKBID or BK2BID and an active low polarity, the break input is
//! bidirectional: a break that its input or BG or B2G requests while BKE or
//! BK2E is set also drives the pin low, on `<TIMx>_BKIN` or `<TIMx>_BKIN2`, and
//! the input is `<TIMx>_BKIN_IN` or `<TIMx>_BKIN2_IN`. The low level requests
//! the break again until BKDSRM or BK2DSRM, set while MOE is clear, releases
//! the pin. That bit clears once the input is inactive, and then MOE can be set
//! (section 17.3.17). On the G0 a break shorter than two timer clock cycles, or
//! by software, does not reach the pin (ES0418 rev 6 section 2.8.4), which is a
//! finding.
// TODO: measure on hardware whether a break before BKBID is set reaches the pin
// once it is (the model: no), and from which cycle on the pin is low.
//!
//! In one-pulse mode (OPM) the counter stops "at the next update event
//! (clearing the bit CEN)" (sections 17.3.20 and 17.4.1), one that UG or a
//! trigger makes included, but not an overflow that is none because of UDIS or
//! the repetition counter. The combined reset and trigger mode starts it again
//! at once.
// TODO: check on hardware that UG clears CEN with OPM set, as section 17.4.1
// reads.
//!
//! In the retriggerable one-pulse modes, OCxREF is at its idle level, high in
//! mode 1 and low in mode 2 counting up, until a trigger in the combined reset
//! and trigger mode starts a pulse, which the next update event ends. Another
//! trigger restarts the counter and so extends the pulse (section 17.3.21).
//! Counting down, mode 1 idles low. Mode 2 is a fault then, as section 17.4.8
//! has it compare as PWM mode 1 does, which would make a pulse of its idle
//! level.
// TODO: measure on hardware retriggerable one-pulse mode 2 counting down.
//!
//! A channel with CCxS = 01 captures from its own input, and with 10 from its
//! neighbour's: channels 1 and 2 share TI1 and TI2, 3 and 4 TI3 and TI4
//! (section 18.4.7). While CCxE is set, each active edge, rising, falling or
//! both as CCxP and CCxNP choose (section 18.4.11), counts in the prescaler,
//! and each edge, or every second, fourth or eighth as ICxPSC says, captures.
//! ICxF filters TIx (see `timer/filter.rs`). With TI1S, TI1 is the XOR of the
//! pins of channels 1 to 3, or 1 and 2 on TIM15 (section 17.3.24). A
//! capture copies CNT, as it is after the tick at the edge where the GPIO port
//! passes the change, into CCRx, sets CCxIF, and sets CCxOF if CCxIF was set
//! already (section 18.3.5). Reading CCRx clears CCxIF. An input that floats or
//! is at a level nobody knows while a channel captures from it is a finding,
//! and reads as low.
//!
//! TI1SEL in TIMx_TISEL, or TI1_RMP in TIMx_OR, has TIM14, TIM16 and TIM17 read
//! a clock of RCC as TI1 instead of the pin (RM0490 rev 6 section 6.2.14 and
//! RM0444 rev 6 section 5.2.16): see [`crate::mco`]. The G0's TIM16 may read
//! the RTC's wake-up instead, which is high while WUTF is set, as the RTC's
//! module describes. The timer works out the
//! edges of a clock that it captures, and wakes at one only if the capture
//! requests something (see `timer/capture.rs`). A clock whose half periods are
//! shorter than a cycle of the timer's clock is a fault, as the input's
//! resynchronisation misses edges of it. So is a change of the source while the
//! channel captures.
//!
//! The G0's TIM1, TIM3, TIM16 and TIM17 are the C0's with COMP1 and COMP2 as
//! further sources: of ETR, of TI1 and TI2, of the breaks, and of OCREF clear
//! through TIMx_OR1, which TIM1 and TIM3 have. TIM16's and TIM17's TI1SEL
//! choose different inputs. Every such source is refused by name, as COMP
//! has no model.
//!
//! With CCPC in TIMx_CR2, writes to OCxM, CCxE, CCxP, CCxNE and CCxNP of the
//! channels with a complementary output wait for the commutation event, COM,
//! and then act on all of them at once, for 6-step motor control (section
//! 17.3.19). A read returns what was written. COM is COMG in TIMx_EGR, or with
//! CCUS also a rising edge of TRGI, which TS selects, in any slave mode and in
//! none. It sets COMIF.
// TODO: check on hardware: that COM comes from TRGI with SMS = 000, as ST's
// HAL_TIMEx_ConfigCommutEvent relies on; and that clearing CCPC has the
// preloaded bits act at once, as "not preloaded" reads.
//!
//! A flag raised at one tick requests the interrupt from the next HCLK edge
//! on. The interrupt is any flag with its enable bit set in TIMx_DIER.
//!
//! A timer with MMS in TIMx_CR2 drives its trigger output on the signal
//! `<TIMx>_TRGO` (see [`trigger_output_of`]), for other peripherals to start
//! by. That is a pulse for UG, for an update event or for the event that sets
//! CC1IF, whether or not it is set already, or the level of CEN or of an OCxREF
//! (sections 17.4.2 and 18.4.2). A pulse lasts one cycle of the timer clock.
//! MMS2 does the same for TIM1's second trigger output, `<TIMx>_TRGO2` (see
//! [`second_trigger_output_of`]), with channels 5 and 6 to choose from too, or
//! a pulse at edges of OC4REF to OC6REF.
// TODO: measure on hardware how long TRGO's pulses are, which no manual says,
// and when it rises after CEN is set (the model: at once).
//!
//! TIM1, TIM3, and the G0's TIM2 and TIM15 have the slave mode controller, by
//! which a trigger resets, gates, starts or clocks the counter, or an encoder
//! turns it (see [`slave`]). ETR also clears OCxREF.
//!
//! DMA: every timer but TIM14 requests the DMA on the signal `<TIMx>_UP_DMA`
//! at each update event that sets UIF, with UDE, and on `<TIMx>_CHn_DMA` at
//! each event that sets CCnIF, with CCnDE, or at the update event instead
//! with CCDS. A timer with TDE or COMDE also requests it at each event that
//! sets TIF or COMIF, on the signals that [`Capabilities::event_requests`]
//! names. The DMAMUX routes them (see [`crate::dmamux`]). A request stays
//! raised until the DMA acknowledges it on `<signal>_ACK`, whose every change
//! is an acknowledge (RM0490 rev 6 section 11.4.3). An event that comes while
//! its request is still raised, and a DMA channel waits for it, as
//! `<signal>_READY` says, is an [`Overrun`] finding, as one transfer is lost.
//!
//! A DMA burst moves DBL + 1 items for one event, through TIMx_DMAR (sections
//! 17.3.28, 18.3.20 and 20.4.22). An access to TIMx_DMAR from outside the core
//! is made to the register at (DBA + index) × 4 from TIMx_CR1, and moves the
//! index on. Until the index has gone from 0 to DBL, each such access raises
//! the request that the DMA acknowledged last again, so that the DMA serves
//! the burst's next item. The DMA serves one item at a time, so that is the
//! request of the burst. The burst then starts again at index 0. A write of 0
//! to an offset without a register is let through, as "A null value can be
//! written to the reserved registers". An event of the burst's request from
//! the acknowledge of an item to the access of the burst's next is an
//! overrun too: the burst raises the request for its next item anyway. A
//! write of TIMx_DCR starts the burst again at index 0, as a revision B
//! STM32G071 does. On the U5, the request that is raised again is that of the
//! event which DBSS in TIMx_DCR selects (RM0456 rev 7 section 54.3.32).
//!
//! An access to TIMx_DMAR reaches the register with its own size. RM0444 rev
//! 6 section 22.4.21 draws TIMx_DMAR 16 bits wide, also for TIM2, but on a
//! revision B STM32G071 a word moves all 32 bits of TIM2's CNT, ARR and CCRx,
//! a halfword written lands in both halves and a halfword read is the low
//! half. The G071's core may access TIMx_DMAR of TIM1, TIM2 and TIM3 as well,
//! as the chip lets it: the core's accesses reach the registers and move the
//! index as the DMA's do, and raise no request.
// TODO: measure on hardware: whether an event of another request in the
// middle of a burst moves on the same index.
//!
//! [`Overrun`]: microsim_core::FindingKind::Overrun
// TODO: measure on hardware: the phase of CK_PSC against HCLK when the APB
// prescaler divides; how long after UG the counter steps; whether a counter
// cleared by UG matches CCRx = 0; whether OCxREF follows a CCRx or CNT write
// in PWM mode at once or at the next tick; whether switching to a PWM mode
// from a mode other than frozen, or between the two PWM modes, changes OCxREF
// before the comparison changes (the model: it does not, as section 18.4.8
// reads); whether the overflow with CCRx above ARR acts on OCxREF in the
// output compare modes (the model: it does not, as section 18.3.8 asks for a
// match); which CMS values set CCxIF at a match where the centre-aligned
// counter turns, at 0 and at ARR (the model: all, as figure 148 seems to
// show); which way a centre-aligned counter counts after UG (the model: up, as
// it restarts from 0) and after a write to TIMx_CNT while stopped (the model:
// up after 0, down after ARR and on as before otherwise, as the hints under
// figure 148 give for a running counter); how many cycles an edge takes from
// the pin to the capture, through the input's resynchronisation (the model:
// none after the GPIO port's); whether the capture prescaler captures at the
// first edge it counts or the last (the model: the last); and whether a write
// to CCRx of an input channel is ignored or does something (the model:
// refused unless it writes the value already there); whether the repetition
// counter counts and reloads at overflows while UDIS is set (the model: it
// does) and whether UG reloads it with UDIS set (the model: it does); and how
// long after a write that sets MOE or changes BKP a read of TIMx_BDTR shows it
// (the model: refused for one APB clock cycle, which section 20.4.13 gives
// BKP); whether the dead-time also delays an output that turns active because
// CCxE, CCxNE or MOE was set rather than because OCxREF changed (the model: it
// counts from the last change of OCxREF only); where the dead-time starts
// against tDTS when CKD divides (the model: at the HCLK cycle where OCxREF
// changes); at which cycle a write of BKE or BKP takes effect (the model: when
// a read shows it); how long a break input takes from the pin to the outputs
// (the model: none after the GPIO port's); and
// whether a complementary output with OSSI clear is inactive for a dead-time
// before the timer releases it when MOE falls, as figure 103 shows, or
// released at once, as table 82 has it and the model does; how long the
// outputs are inactive before their idle levels, a dead-time that is "slightly
// longer than usual (around 2 ck_tim clock cycles)" (the model: 2 longer);
// whether a dead-time separates an active idle level of one output from the
// other's active level when MOE is set (the model: none, as above); and what a
// break does that comes with MOE clear already (the model: break 1 leaves the
// idle levels, and break 2 makes the outputs inactive, as table 78 reads).
//!
//! Stop mode stops the timer's clock: the counter and the outputs hold until
//! the chip wakes. Only a break without a filter acts, "even if the MCU
//! oscillator is off" (section 17.3.16). It clears MOE, and the outputs go to
//! their inactive levels or are released. The dead-time before the idle levels
//! of a pair, and the interrupt, wait for the clock.
//!
//! Stop mode is a fault while a channel captures, as it would miss edges, in a
//! slave mode for the same reason, with a filter on a break that is enabled,
//! which samples with the clock, within the delay of a write of the break's
//! bits, and with a bidirectional break input, as no document says whether the
//! timer holds its pin low without a clock.
//!
//! RCC's enable bit stops the timer's clock in the same way (section 5.3.1),
//! which is a finding while CEN is set. RCC refuses it while a channel
//! captures, in a slave mode with CEN set, with a filter on an enabled break or
//! a bidirectional break input while MOE is set, while a DMA request waits, and
//! while the counter runs with an APB prescaler above 2, whose phase would have
//! to be kept. An input that changed meanwhile is seen at the first edge after,
//! and only by the level that it has then.
// TODO: measure on hardware whether a trigger input that changed without the
// clock is an edge once the clock is back (the model: yes).
//!
//! With CCxS = 11 a channel captures from TRC, which is the internal trigger or
//! TI1F_ED that TS selects, whatever the slave mode (figures 85 and 112). TRC
//! joins after the polarity (figure 85), so that CCxP and CCxNP do not act on
//! it. With TI1S and the reset mode, that is the interface to Hall sensors
//! (section 17.3.25).
//!
//! On the second generation the comparators' outputs can be TIx, ETR, the
//! source of OCREF clear and, with BKCMPxE and BK2CMPxE, a break (RM0456 rev 7
//! tables 534 to 544). With BKCMP7E and BK2CMP7E, the MDF breaks TIM1 and TIM8.
//! BKCMPxP inverts one before BKP selects, as on the G071. A break with more
//! than one of its pin, the comparators and the MDF as sources is a fault while
//! it is active low or filtered, as the manual leaves open how they go
//! together. OC5 is the signal `<TIMx>_OC5`, which blanks a comparator.
//!
//! The second generation has dithering, which lengthens some of 16 periods of
//! ARR and CCRx by a cycle (RM0456 rev 7 section 54.3.13).
// TODO: measure on hardware where the pattern starts (the model: at the first
// period after an update by UG, and it goes on when CEN stops the counter), and
// whether a new value of ARR or CCRx restarts it (the model: no).
//!
//! Not modelled, and a fault when selected: encoder modes 1 and 2 but on the
//! second generation, the second generation's index input, dithering where the
//! counter does not count whole periods, the comparators as sources of ETR, of
//! TIx, of a break and of OCREF clear but on the second generation,
//! retriggerable one-pulse mode 2 counting down, a combined
//! PWM mode whose neighbour is not in the opposite PWM mode, the core's
//! accesses to TIMx_DMAR, which the manual describes only for the DMA, but for
//! the G071's TIM1, TIM2 and TIM3, and on those in the middle of a DMA burst, a
//! burst that reaches TIMx_DCR or TIMx_DMAR, CCxNE on a channel that captures,
//! break 2 without OSSI and OSSR set (BK2E, B2G), the system break sources,
//! none of which arises (a lockup ends the run, RCC refuses the clock security
//! system but on the U5, the option bytes as shipped leave the SRAM parity
//! check off, and on the G0 the PVD and the flash memory's ECC errors break
//! only through SYSCFG_CFGR2, which refuses PVD_LOCK, RM0444 rev 6 section
//! 8.1.2, and the model has no ECC errors), COMG without
//! CCPC and a change of CCxS with it, TIM15's inputs other than the pins, an
//! idle level OISx or OISxN other than the inactive level after
//! software cleared MOE with AOE set, for which section 17.3.16 has the
//! inactive level and section 17.4.20 the idle one, under LOCK a change of
//! BKDSRM or BK2DSRM, or at level 1 of TIM1's OSSI or OSSR, which the
//! descriptions of LOCK and of those bits differ on, CNT written above ARR, ARR
//! written below CNT without preload, ARR = 0, which blocks the counter, CCxNP
//! on an output without a complementary output, changing CCxS while CCxE is
//! set, changing the direction or the counting mode while the counter runs,
//! writing CNT while centre-aligned counting runs, which the hints under figure
//! 148 advise against, reserved settings, and the accesses sections 17.4, 18.4,
//! 19.4 and 20.6 rule out.
//!
//! The model misses the second of two matches at consecutive ticks as ES0568
//! rev 4 section 2.6.2, ES0418 rev 6 section 2.8.2 and ES0287 rev 6 section
//! 2.6.3 describe, and on those
//! chips a write that makes CNT equal CCRx has the compare event, as the
//! G071 does (see `Regs::tick` and `Regs::rematch`).

use std::iter;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Cursor, Drive, DriverId, Edges, Electrical, Level, NetId, Wave};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use crate::apb::Word;
use crate::clocks::Apb;
use crate::gate::{Gate, Hold};
use crate::mco::{HSE_32, LSE, LSI, MCO, MCO2, RTCCLK};
use crate::{
    Context, Direction, ModelledRegister, Names, PeripheralDescription, Shared, dmamux,
    input_signal,
};

mod capture;
mod capture_mode;
mod filter;
mod line;
pub mod slave;

use capture_mode::{LEVEL, Overflow};
use filter::{Filter, Sampling};
use line::Line;

/// The electrical characteristics of the model's drivers on nets inside the
/// chip.
///
/// Nothing outside the chip loads those nets, so the values do not matter.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SMCR: u32 = 0x08;
    pub const DIER: u32 = 0x0C;
    pub const SR: u32 = 0x10;
    pub const EGR: u32 = 0x14;
    pub const CCMR1: u32 = 0x18;
    pub const CCMR2: u32 = 0x1C;
    pub const CCER: u32 = 0x20;
    pub const CNT: u32 = 0x24;
    pub const PSC: u32 = 0x28;
    pub const ARR: u32 = 0x2C;
    pub const RCR: u32 = 0x30;
    pub const CCR1: u32 = 0x34;
    pub const CCR2: u32 = 0x38;
    pub const CCR3: u32 = 0x3C;
    pub const CCR4: u32 = 0x40;
    pub const BDTR: u32 = 0x44;
    pub const DCR: u32 = 0x48;
    pub const DMAR: u32 = 0x4C;
    pub const CCMR3: u32 = 0x54;
    pub const CCR5: u32 = 0x58;
    pub const CCR6: u32 = 0x5C;
    pub const AF1: u32 = 0x60;
    pub const AF2: u32 = 0x64;
    /// The G0's TIM1, TIM2 and TIM3 (RM0444 rev 6 sections 21.4.23 and
    /// 22.4.23).
    pub const OR1: u32 = 0x50;
    /// The PY32F030's TIM14, in the place of TIMx_OR1.
    pub const OR: u32 = 0x50;
    pub const TISEL: u32 = 0x68;
    /// Registers of the second generation only. They are past the last offset
    /// of a timer, as [`Generation`](super::Generation) places them.
    pub const DTR2: u32 = 0x400;
    pub const ECR: u32 = 0x404;

    /// TIMx_CCRn, for channels 1 to 6.
    pub const fn ccr(n: usize) -> u32 {
        if n <= 4 { CCR1 + 4 * (n as u32 - 1) } else { CCR5 + 4 * (n as u32 - 5) }
    }

    /// The TIMx_CCMRx that sets up channel n.
    pub const fn ccmr(n: usize) -> u32 {
        match n {
            1 | 2 => CCMR1,
            3 | 4 => CCMR2,
            _ => CCMR3,
        }
    }
}

// TIMx_CR1, sections 18.4.1 and 19.4.1.
pub const CEN: u32 = 1 << 0;
pub const UDIS: u32 = 1 << 1;
pub const URS: u32 = 1 << 2;
pub const OPM: u32 = 1 << 3;
pub const DIR: u32 = 1 << 4;
pub const CMS: u32 = 0b11 << 5;
pub const ARPE: u32 = 1 << 7;
pub const CKD: u32 = 0b11 << 8;
pub const UIFREMAP: u32 = 1 << 11;
pub const DITHEN: u32 = 1 << 12;
/// WCH's: CH32V003 Reference Manual V1.9 section 10.4.1.
pub const CAPOV: u32 = 1 << 14;
pub const CAPLVL: u32 = 1 << 15;
/// The bits of a 16-bit timer's TIMx_ARR and TIMx_CCRx that only dithering
/// uses.
const DITHERED: u32 = 0xF << 16;

/// The periods in which dithering adds one to ARR or CCRx: those whose number
/// here the four fractional bits reach. RM0456 rev 7 table 545 gives them for
/// 16 periods, and table 546 for 8 centre-aligned ones, counting up and down,
/// which come to the same.
const PATTERN: [u32; 16] = [1, 9, 5, 13, 3, 11, 7, 15, 2, 10, 6, 14, 4, 12, 8, 16];

/// CMS values, section 18.4.1.
pub mod cms {
    /// Compare flags set counting down.
    pub const CENTRE_1: u32 = 0b01 << 5;
    /// Compare flags set counting up.
    pub const CENTRE_2: u32 = 0b10 << 5;
    /// Compare flags set both ways.
    pub const CENTRE_3: u32 = 0b11 << 5;
}

// TIMx_CR2, sections 17.4.2, 18.4.2 and 20.6.2.
pub const CCPC: u32 = 1 << 0;
pub const CCUS: u32 = 1 << 2;
pub const CCDS: u32 = 1 << 3;
pub const MMS: u32 = 0b111 << 4;
/// `MMS[3]`, of the second generation.
pub const MMS_3: u32 = 1 << 25;

/// What TRGO and TRGO2 carry, by MMS and MMS2, whose lower values are the same
/// (sections 17.4.2 and 18.4.2). From `OC1REF` on it is the OCxREF of each
/// channel, and for MMS2 from `EDGES` on a pulse at edges of OCxREF.
mod mms {
    pub const RESET: u32 = 0b000;
    pub const ENABLE: u32 = 0b001;
    pub const UPDATE: u32 = 0b010;
    pub const COMPARE_PULSE: u32 = 0b011;
    pub const OC1REF: u32 = 0b100;
    pub const EDGES: u32 = 0b1010;
    /// The clock of an encoder, 1000 of the second generation's MMS, whose
    /// fourth bit is apart.
    pub const ENCODER_CLOCK: u32 = 1 << 4;

    /// The channels whose OCxREF gives a pulse as it rises, and as it falls,
    /// for each value from `EDGES` on.
    pub const PULSES: [(&[usize], &[usize]); 6] =
        [(&[4], &[4]), (&[6], &[6]), (&[4, 6], &[]), (&[4], &[6]), (&[5, 6], &[]), (&[5], &[6])];
}

pub const TI1S: u32 = 1 << 7;
pub const OIS1: u32 = 1 << 8;
pub const OIS1N: u32 = 1 << 9;
pub const MMS2: u32 = 0xF << 20;

/// OISn, for channels 1 to 6.
pub const fn ois(n: usize) -> u32 {
    OIS1 << (2 * (n - 1))
}

/// OISnN, for channels 1 to 3.
pub const fn oisn(n: usize) -> u32 {
    OIS1N << (2 * (n - 1))
}

// TIMx_SMCR, section 18.4.3.
/// `SMS[2:0]`. `SMS[3]` is [`SMS_3`].
pub const SMS: u32 = 0b111;
pub const OCCS: u32 = 1 << 3;
pub const MSM: u32 = 1 << 7;
pub const ETF: u32 = 0xF << 8;
pub const ETPS: u32 = 0b11 << 12;
pub const ETP: u32 = 1 << 15;
/// TS\[2:0\] and TS\[4:3\].
pub const TS: u32 = 0b111 << 4 | 0b11 << 20;
pub const SMS_3: u32 = 1 << 16;
pub const ECE: u32 = 1 << 14;
/// Of the second generation (RM0456 rev 7 section 54.6.3).
pub const SMSPE: u32 = 1 << 24;
pub const SMSPS: u32 = 1 << 25;

// TIMx_DIER, sections 18.4.4, 19.4.2 and 20.6.3.
pub const UIE: u32 = 1 << 0;
pub const CC1IE: u32 = 1 << 1;
pub const COMIE: u32 = 1 << 5;
pub const TIE: u32 = 1 << 6;
pub const BIE: u32 = 1 << 7;
pub const UDE: u32 = 1 << 8;
pub const COMDE: u32 = 1 << 13;
pub const TDE: u32 = 1 << 14;

/// CCnIE, for channels 1 to 4.
pub const fn ccie(n: usize) -> u32 {
    1 << n
}

/// CCnDE, for channels 1 to 4.
pub const fn ccde(n: usize) -> u32 {
    1 << (8 + n)
}

// TIMx_DCR, sections 17.4.21, 18.4.20 and 20.6.15.
pub const DBA: u32 = 0b1_1111;
pub const DBL: u32 = 0b1_1111 << 8;
/// DBSS of the second [`Generation`], RM0456 rev 7 section 54.6.29.
pub const DBSS: u32 = 0xF << 16;

// TIMx_SR, sections 18.4.5, 19.4.3 and 20.6.4.
pub const UIF: u32 = 1 << 0;
pub const CC1IF: u32 = 1 << 1;
pub const COMIF: u32 = 1 << 5;
pub const TIF: u32 = 1 << 6;
pub const BIF: u32 = 1 << 7;
pub const B2IF: u32 = 1 << 8;
/// On the TIM1 and TIM8 of the U5: RM0456 rev 7 section 54.6.5.
pub const SBIF: u32 = 1 << 13;
/// The flags of an encoder's change of direction and transition error, of the
/// second generation, whose enables in TIMx_DIER are at the same bits.
pub const DIRF: u32 = 1 << 21;
pub const TERRF: u32 = 1 << 23;
/// IDXF, DIRF, IERRF and TERRF, the encoder's flags on the second generation.
const ENCODER_FLAGS: u32 = 0xF << 20;
/// The flags of the breaks, whose interrupts BIE enables.
const BREAK_FLAGS: u32 = BIF | B2IF | SBIF;

/// CCnIF, for channels 1 to 6. CC5IF and CC6IF are bits 16 and 17 of
/// TIM1_SR (section 17.4.5).
pub const fn ccif(n: usize) -> u32 {
    if n <= 4 { 1 << n } else { 1 << (11 + n) }
}

/// CCnOF, for channels 1 to 4.
pub const fn ccof(n: usize) -> u32 {
    1 << (8 + n)
}

/// The flag of a rising edge that channel n, 1 to 4, captured at, on a timer
/// with [`Capabilities::shows_edges`] and not of
/// [`Generation::Rearranged`].
pub const fn icir(n: usize) -> u32 {
    1 << (15 + n)
}

/// The flag of a falling edge, as [`icir`].
pub const fn icif(n: usize) -> u32 {
    1 << (19 + n)
}

// TIMx_EGR, sections 18.4.6, 19.4.4 and 20.6.5.
pub const UG: u32 = 1 << 0;
pub const CC1G: u32 = 1 << 1;
pub const COMG: u32 = 1 << 5;
pub const TG: u32 = 1 << 6;
pub const BG: u32 = 1 << 7;
pub const B2G: u32 = 1 << 8;

/// CCnG, for channels 1 to 4.
pub const fn ccg(n: usize) -> u32 {
    1 << n
}

// The byte of TIMx_CCMRx for a channel in output compare mode, sections
// 18.4.8, 18.4.10 and 19.4.6. Channel 1 and 3 have the low byte, 2 and 4 the
// next.
pub const CC1S: u32 = 0b11;
pub const OC1FE: u32 = 1 << 2;
pub const OC1PE: u32 = 1 << 3;
/// `OC1M[2:0]`. `OC1M[3]` is [`OC1M_3`].
pub const OC1M: u32 = 0b111 << 4;
pub const OC1CE: u32 = 1 << 7;
pub const OC1M_3: u32 = 1 << 16;

/// The shift of channel n's bits in its TIMx_CCMRx.
const fn ccmr_shift(n: usize) -> u32 {
    8 * ((n as u32 - 1) % 2)
}

/// TIMx_CCMRx with channel n's OCnM set to `mode`.
pub const fn ocm(n: usize, mode: u32) -> u32 {
    ((mode & 0b111) << 4 | (mode >> 3) << 16) << ccmr_shift(n)
}

/// TIMx_CCMR1 with OC1M set to `mode`.
pub const fn oc1m(mode: u32) -> u32 {
    ocm(1, mode)
}

/// Channel n's CCnS, OCnFE, OCnPE or OCnCE: `bit` is channel 1's.
pub const fn ccmr_bit(n: usize, bit: u32) -> u32 {
    bit << ccmr_shift(n)
}

// TIMx_CCER, sections 18.4.11, 19.4.7 and 20.6.8.
pub const CC1E: u32 = 1 << 0;
pub const CC1P: u32 = 1 << 1;
pub const CC1NE: u32 = 1 << 2;
pub const CC1NP: u32 = 1 << 3;

/// CCnE, for channels 1 to 4.
pub const fn cce(n: usize) -> u32 {
    CC1E << (4 * (n - 1))
}

/// CCnP, for channels 1 to 4.
pub const fn ccp(n: usize) -> u32 {
    CC1P << (4 * (n - 1))
}

/// CCnNP, for channels 1 to 4.
pub const fn ccnp(n: usize) -> u32 {
    CC1NP << (4 * (n - 1))
}

/// TIMx_CNT bit 31, a copy of UIF while UIFREMAP is set (section 18.4.13).
pub const UIFCPY: u32 = 1 << 31;

// TIMx_BDTR, section 20.6.14.
pub const DTG: u32 = 0xFF;

/// TIMx_DTR2, of the second generation.
pub const DTGF: u32 = 0xFF;
pub const DTAE: u32 = 1 << 16;
pub const DTPE: u32 = 1 << 17;

/// The pulse generator in TIMx_ECR, of the second generation.
pub const PW: u32 = 0xFF << 16;
pub const PWPRSC: u32 = 0b111 << 24;

pub const LOCK: u32 = 0b11 << 8;
pub const OSSI: u32 = 1 << 10;
pub const OSSR: u32 = 1 << 11;
pub const BKE: u32 = 1 << 12;
pub const BKP: u32 = 1 << 13;
pub const AOE: u32 = 1 << 14;
pub const MOE: u32 = 1 << 15;
pub const BKF: u32 = 0xF << 16;
pub const BK2F: u32 = 0xF << 20;
pub const BK2E: u32 = 1 << 24;
pub const BK2P: u32 = 1 << 25;
pub const BKDSRM: u32 = 1 << 26;
pub const BK2DSRM: u32 = 1 << 27;
pub const BKBID: u32 = 1 << 28;
pub const BK2BID: u32 = 1 << 29;
/// OISx and OISxN in TIMx_CR2.
const IDLE_LEVELS: u32 = 0b0101_1111_1111 << 8;

/// The bits of TIMx_BDTR whose writes take an APB clock cycle to act.
const BREAK_BITS: u32 = BKE | BKP | BK2E | BK2P | BKBID | BK2BID | BKDSRM | BK2DSRM;

// TIMx_AF1 and TIM1_AF2, sections 17.4.26, 17.4.27, 20.6.17 and 20.6.19.
pub const BKINE: u32 = 1 << 0;
pub const BKINP: u32 = 1 << 9;
pub const ETRSEL: u32 = 0xF << 14;
pub const BK2INE: u32 = 1 << 0;
pub const BK2INP: u32 = 1 << 9;
/// The G0's BKCMP1E and BKCMP2E, and BK2CMP1E and BK2CMP2E at the same bits
/// of TIM1_AF2 (RM0444 rev 6 sections 21.4.27, 21.4.28 and 25.6.17).
pub const BKCMPE: u32 = 0b11 << 1;
pub const BKCMP1E: u32 = 1 << 1;
pub const BKCMP1P: u32 = 1 << 10;
/// The bits of TIMx_AF1 and TIMx_AF2 that enable a break by a comparator or, on
/// the STM32U5, by MDF1. Others have fewer of them.
const BREAK_SOURCES: u32 = 0xFF << 1;
/// The G0's BKCMP1P and BKCMP2P, and BK2CMP1P and BK2CMP2P.
pub const BKCMPP: u32 = 0b11 << 10;

/// TIMx_AF2's OCRSEL, the source of OCREF clear of a later [`Generation`].
pub const OCRSEL: u32 = 0b111 << 16;

/// TIMx_OR1's OCREF_CLR, on the G0.
pub const OCREF_CLR: u32 = 0b11;

/// HSE32EN in TIMx_OR1 of the second generation, which gives the timer the HSE
/// over 32.
pub const HSE32EN: u32 = 1 << 1;
/// TIMx_TISEL with the HSE over 32 as TI1 on a timer with HSE32EN.
const HSE_32_TISEL: u32 = 0b0011;
/// The key of the TI1 source that nothing drives, for the HSE over 32 with
/// HSE32EN clear.
const HSE_32_OFF: u32 = u32::MAX;

/// TIMx_OR's TI1_RMP.
pub const TI1_RMP: u32 = 0b11;

/// A source that a selection field can choose other than the pin: its
/// value, and the fault that refuses it, which names it.
pub type Source = (u32, &'static str);

const ADC_AWD: TiSource =
    TiSource::Unmodelled("an ADC analog watchdog as the timer's ETR source (TIMx_AF1 ETRSEL)");
/// The input of OCREF clear with OCCS clear on the G0: see TIMx_OR1.
const COMPARATOR_CLEAR: ClearInput = ClearInput::Unmodelled(
    "a comparator as the source of the timer's OCREF clear (TIMx_OR1 OCREF_CLR)",
);
const COMP1_ETR: TiSource =
    TiSource::Unmodelled("COMP1 as the timer's ETR source (TIMx_AF1 ETRSEL)");
const COMP2_ETR: TiSource =
    TiSource::Unmodelled("COMP2 as the timer's ETR source (TIMx_AF1 ETRSEL)");
const COMP1_TI1: TiSource =
    TiSource::Unmodelled("COMP1 as the timer's TI1 input (TIMx_TISEL TI1SEL)");
const COMP2_TI2: TiSource =
    TiSource::Unmodelled("COMP2 as the timer's TI2 input (TIMx_TISEL TI2SEL)");
const BREAK_COMPARATORS: &str = "COMP1 or COMP2 as a timer break input (BKCMPxE, BK2CMPxE)";

/// GC5C1 to GC5C3 in TIM1_CCR5, section 17.4.24.
pub const GC5C: u32 = 0b111 << 29;
pub const GC5C1: u32 = 1 << 29;

/// OCxM values, section 18.4.8.
pub mod mode {
    pub const FROZEN: u32 = 0b0000;
    pub const ACTIVE_ON_MATCH: u32 = 0b0001;
    pub const INACTIVE_ON_MATCH: u32 = 0b0010;
    pub const TOGGLE: u32 = 0b0011;
    pub const FORCE_INACTIVE: u32 = 0b0100;
    pub const FORCE_ACTIVE: u32 = 0b0101;
    pub const PWM1: u32 = 0b0110;
    pub const PWM2: u32 = 0b0111;
    pub const RETRIGGERABLE_1: u32 = 0b1000;
    pub const RETRIGGERABLE_2: u32 = 0b1001;
    /// Of channels 3 and 4 of the second generation (RM0456 rev 7 section
    /// 54.6.10).
    pub const PULSE_ON_COMPARE: u32 = 0b1010;
    pub const DIRECTION: u32 = 0b1011;
    pub const COMBINED_1: u32 = 0b1100;
    pub const COMBINED_2: u32 = 0b1101;
    pub const ASYMMETRIC_1: u32 = 0b1110;
    pub const ASYMMETRIC_2: u32 = 0b1111;
}

/// What a timer can read as a TIx, or as ETR, in place of its pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TiSource {
    /// A signal inside the chip, by its name.
    Signal(&'static str),
    /// The pin, which more values than 0 select.
    Pin,
    /// A source without a model, as the fault of selecting it calls it.
    Unmodelled(&'static str),
}

/// What clears OCxREF with OCCS clear, or on a timer without OCCS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClearInput {
    /// Nothing.
    Unconnected,
    /// The signal `<TIMx>_OCREF_CLR` while it is high, which the chip's own
    /// model drives (see [`clear_input_of`]).
    Signal,
    /// The signal with this name while it is high, such as a comparator's
    /// output.
    Named(&'static str),
    /// The one of the signals with these names, by OCRSEL in TIMx_AF2 from 0,
    /// that the field selects, while it is high.
    Selected(&'static [&'static str]),
    /// ETRF, on a timer without OCCS.
    ExternalTrigger,
    /// An input without a model, as the fault of using it calls it.
    Unmodelled(&'static str),
}

/// Which design of ST's timers a timer is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Generation {
    First,
    /// The STM32U5's, which moves some of the registers and adds dithering,
    /// encoder modes, an index input, a pulse on compare and more triggers.
    Second,
    /// Puya's in the PY32F032: the first with its registers in the places of
    /// the second, and the flags of [`Capabilities::shows_edges`] in places of
    /// their own.
    Rearranged,
}

impl Generation {
    /// The offsets of the second generation's registers that are not those in
    /// [`reg`], with the ones there: RM0456 rev 7 table 555.
    const MOVED: [(u32, u32); 9] = [
        (0x48, reg::CCR5),
        (0x4C, reg::CCR6),
        (0x50, reg::CCMR3),
        (0x54, reg::DTR2),
        (0x58, reg::ECR),
        (0x5C, reg::TISEL),
        (0x68, reg::OR1),
        (0x3DC, reg::DCR),
        (0x3E0, reg::DMAR),
    ];

    /// The offset in [`reg`] of the register at `offset` of a timer, if there
    /// is one there.
    pub fn register(self, offset: u32) -> Option<u32> {
        if self == Generation::First {
            return Some(offset);
        }
        let moved = Self::MOVED.iter().find(|&&(at, _)| at == offset);
        match moved {
            Some(&(_, register)) => Some(register),
            None if Self::MOVED.iter().any(|&(_, register)| register == offset) => None,
            None => Some(offset),
        }
    }
}

/// A field of a register, by the register's offset in [`reg`] and its bits,
/// that a timer has and the model does not, with the fault that refuses a
/// value but 0.
pub type Field = (u32, u32, &'static str);

/// How TIMx_TISEL selects the inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tisel {
    /// No TIMx_TISEL.
    Absent,
    /// Every value but 0000, the pin, is reserved.
    Reserved,
    /// The sources of each TIxSEL field, TI1SEL first, by value. Other values
    /// but 0000, the pin, are reserved.
    Sources(&'static [&'static [(u32, TiSource)]]),
}

/// What a timer has: one constant per timer and family describes it, and the
/// one model takes the registers and settings it names.
///
/// A register mask holds the bits that exist, whether the model acts on them
/// or refuses them. A mask of 0 means the register does not exist.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// The bits of TIMx_CNT, TIMx_ARR and TIMx_CCRx.
    pub counter: u32,
    /// TIMx_ARR after reset.
    pub reload: u32,
    /// The channels that compare: those on pins, and any inside.
    pub channels: usize,
    /// The channels on pins, the first ones.
    pub pins: usize,
    /// The channels with a complementary output, the first ones.
    pub complementary: usize,
    /// The channels with a polarity bit CCxNP, the first ones. On one without
    /// a complementary output, only input capture uses it.
    pub negated: usize,
    /// Whether it counts down and centre-aligned: DIR and CMS in TIMx_CR1.
    pub up_down: bool,
    /// TIMx_CR1.
    pub cr1: u32,
    /// TIMx_SMCR. With it come the trigger, and capture from the
    /// neighbouring input and from TRC (CCxS 10 and 11).
    pub smcr: u32,
    /// Whether the place of TIMx_SMCR, on a timer without it, reads as 0 and
    /// takes a write of 0.
    pub null_smcr: bool,
    /// Whether the place of TIMx_RCR, on a timer without it, reads as 0 and
    /// takes a write of 0.
    pub null_rcr: bool,
    /// The signals of the internal triggers ITR0 to ITR3, on a timer with the
    /// slave mode controller: `None` for one that is reserved.
    pub triggers: [Option<&'static str>; 4],
    /// The signals of the internal triggers from ITR4 on, which TS selects
    /// from 01000 on.
    pub further_triggers: &'static [Option<&'static str>],
    /// Whether ETR is the signal `<TIMx>_ETR_SRC`, on which the chip's own
    /// model puts the source that it selects, rather than the pin's
    /// `<TIMx>_ETR` (see [`external_trigger_of`]).
    pub external_trigger: bool,
    /// Whether the channels have OCxCE, OCREF clear.
    pub ocref_clear: bool,
    /// The input of OCREF clear with OCCS clear.
    pub clear_input: ClearInput,
    /// The channel, from 1, whose input is the signal `<TIMx>_CHy_SRC`, on
    /// which the chip's own model puts the source that it selects, rather than
    /// the pin's (see [`selected_input_of`]).
    pub selected_input: Option<usize>,
    /// Whether OCxM has the retriggerable one-pulse modes, 1000 and 1001.
    pub retriggerable: bool,
    /// Whether OCxM has the combined PWM modes, 1100 and 1101.
    pub combined: bool,
    /// Whether OCxM has the asymmetric PWM modes, 1110 and 1111.
    pub asymmetric: bool,
    /// Whether TIMx_CCMRx has `OCxM[3]`, in its upper half.
    pub ocm_3: bool,
    /// TIMx_CR2.
    pub cr2: u32,
    /// TIMx_DIER.
    pub dier: u32,
    /// TIMx_EGR.
    pub egr: u32,
    /// Whether it requests the DMA, on the update and on each channel on a
    /// pin.
    pub dma: bool,
    /// Its other DMA requests, those of the trigger and commutation events: the
    /// name of each, and the bits of TIMx_DIER that enable its events, TDE and
    /// COMDE.
    pub event_requests: &'static [(&'static str, u32)],
    /// Whether it has TIMx_DCR and TIMx_DMAR, for DMA bursts.
    pub burst: bool,
    /// TIMx_RCR, the repetition counter.
    pub rcr: u32,
    /// TIMx_BDTR, the break and dead-time register.
    pub bdtr: u32,
    /// How many break inputs it has: BKIN, and then BKIN2.
    pub break_inputs: usize,
    /// Whether the chip's internal break sources reach it on the signal
    /// `<TIMx>_BRK_ACTH`, active high, whatever BKP says. They request break 1
    /// while BKE is set.
    pub internal_break: bool,
    /// Whether SBIF in TIMx_SR tells that an internal break source is active,
    /// whatever BKE says.
    pub system_flag: bool,
    /// TIMx_AF1. A mask of 0 is a register whose values but 0 are all
    /// reserved, and `None` no register.
    pub af1: Option<u32>,
    /// TIMx_AF2.
    pub af2: u32,
    /// The sources of ETRSEL in TIMx_AF1, by value, other than 0000, the pin.
    /// The others are reserved.
    pub etr_sources: &'static [(u32, TiSource)],
    /// The bits of TIMx_AF1 and TIM1_AF2 that enable a comparator as a
    /// break input, which the model refuses.
    pub break_comparators: u32,
    /// The signals that BKCMP1E and BKCMP2E in TIMx_AF1 make sources of the
    /// break, and BK2CMP1E and BK2CMP2E in TIMx_AF2 ones of break 2, as far as
    /// the model has them: the comparators' outputs.
    pub break_signals: &'static [&'static str],
    /// The signals of the MDF that BKCMP7E in TIMx_AF1 makes a source of the
    /// break, and BK2CMP7E in TIMx_AF2 one of break 2.
    pub modulator_breaks: Option<[&'static str; 2]>,
    /// Whether it has TIMx_OR1, with OCREF_CLR on the first generation and
    /// HSE32EN on the second.
    pub or1: bool,
    /// The sources of TI1_RMP in TIMx_OR, by value, or none if it does not have
    /// the register. Other values but 00, the pin, are reserved.
    pub ti1_rmp: &'static [(u32, TiSource)],
    /// The other fields of TIMx_OR, by mask, with the fault that refuses a
    /// value but 0.
    pub remaps: &'static [Source],
    /// Whether TIMx_SR shows for each channel which edges it captured at:
    /// ICnIR, a rising one, at bits 16 to 19 and ICnIF, a falling one, at bits
    /// 20 to 23. It has at most four channels then.
    ///
    /// On [`Generation::Rearranged`], which can have six, ICnIR are bits 18,
    /// 19, 24 and 25 and ICnIF bits 26 to 29.
    pub shows_edges: bool,
    /// TIMx_TISEL, if it has one.
    pub tisel: Tisel,
    /// Whether the comparator signals the moment CNT comes to equal CCRx, so
    /// that a write can make a compare event and the second of two matches at
    /// consecutive ticks can be missed, as the errata of the C0, the G0 and the
    /// F4 have it (see `Regs::tick` and `Regs::rematch`).
    pub misses_matches: bool,
    /// Whether a bidirectional break input does not signal a break shorter than
    /// two timer clock cycles, nor one by software, an erratum of the G0.
    pub misses_breaks: bool,
    /// Whether the break must not be used with a complementary pair of which
    /// one output idles active and the other inactive, an erratum of the
    /// PY32F040 before version C.
    pub misidles: bool,
    /// Whether SYSCLK clocks it in place of TIMPCLK, an erratum of the G071's
    /// revision B.
    pub on_sysclk: bool,
    /// Whether the core may access TIMx_DMAR, as the G071's TIM1, TIM2 and
    /// TIM3 let it.
    pub core_dmar: bool,
    /// Whether a register that holds 0 can be read with the clock off in RCC,
    /// as firmware for the PY32 does, and Embassy's for the STM32U5: a
    /// timestamp before `init` reads the counter of its time driver.
    pub without_clock: bool,
    /// How many interrupt lines it has.
    pub interrupts: usize,
    /// Whether its registers take byte accesses.
    pub bytes: bool,
    pub generation: Generation,
    /// Whether a document of the chip says that a halfword written lands in
    /// both halves of the register's word. Without one, a halfword write is a
    /// fault if the other half has bits.
    pub copies_halves: bool,
    /// The fields that it has and the model does not. A register with all its
    /// bits here reads as 0.
    pub unmodelled: &'static [Field],
}

/// The STM32C0's timers, from RM0490 rev 6.
pub mod c0 {
    use super::*;

    /// TIM1, the advanced-control timer (chapter 17).
    ///
    /// Four channels on pins and two more inside, counting up, down or
    /// centre-aligned, with complementary outputs, the repetition counter, two
    /// break inputs, the slave mode controller and DMA.
    pub const TIM1: Capabilities = Capabilities {
        counter: 0xFFFF,
        reload: 0xFFFF,
        channels: 6,
        pins: 4,
        complementary: 3,
        negated: 4,
        up_down: true,
        cr1: CEN | UDIS | URS | OPM | DIR | CMS | ARPE | CKD | UIFREMAP,
        // SMS, TS, MSM and the ETR settings: all but bits 31:22 and 19:17.
        smcr: 0xFFFF | TS | SMS_3,
        null_smcr: false,
        null_rcr: false,
        // Table 81. TIM15 and TIM2 are on larger chips than the STM32C031.
        triggers: [None, None, Some("TIM3_TRGO"), Some("TIM17_CH1")],
        further_triggers: &[],
        external_trigger: false,
        ocref_clear: true,
        // Section 18.4.3: with OCCS clear, "OCREF_CLR_INT is unconnected".
        clear_input: ClearInput::Unconnected,
        selected_input: None,
        retriggerable: true,
        combined: true,
        asymmetric: true,
        ocm_3: true,
        // Section 17.4.2.
        cr2: CCPC
            | CCUS
            | CCDS
            | MMS
            | TI1S
            | ois(1)
            | ois(2)
            | ois(3)
            | ois(4)
            | ois(5)
            | ois(6)
            | oisn(1)
            | oisn(2)
            | oisn(3)
            | MMS2,
        // Section 17.4.4.
        dier: UIE
            | ccie(1)
            | ccie(2)
            | ccie(3)
            | ccie(4)
            | COMIE
            | TIE
            | BIE
            | UDE
            | ccde(1)
            | ccde(2)
            | ccde(3)
            | ccde(4)
            | COMDE
            | TDE,
        // Section 17.4.6.
        egr: UG | ccg(1) | ccg(2) | ccg(3) | ccg(4) | COMG | TG | BG | B2G,
        event_requests: &[("TRGI_COM", TDE | COMDE)],
        dma: true,
        burst: true,
        // Section 17.4.15.
        rcr: 0xFFFF,
        // Section 17.4.20.
        bdtr: DTG
            | LOCK
            | OSSI
            | OSSR
            | BKE
            | BKP
            | AOE
            | MOE
            | BKF
            | BKDSRM
            | BKBID
            | BK2F
            | BK2E
            | BK2P
            | BK2DSRM
            | BK2BID,
        break_inputs: 2,
        internal_break: false,
        system_flag: false,
        // Sections 17.4.26 and 17.4.27.
        af1: Some(BKINE | BKINP | ETRSEL),
        af2: BK2INE | BK2INP,
        // Section 17.4.26.
        etr_sources: &[(0b0011, ADC_AWD), (0b0100, ADC_AWD), (0b0101, ADC_AWD)],
        break_comparators: 0,
        break_signals: &[],
        modulator_breaks: None,
        or1: false,
        ti1_rmp: &[],
        remaps: &[],
        shows_edges: false,
        // Section 17.4.28.
        tisel: Tisel::Reserved,
        misses_matches: true,
        misses_breaks: false,
        misidles: false,
        on_sysclk: false,
        core_dmar: false,
        without_clock: false,
        interrupts: 2,
        bytes: false,
        generation: Generation::First,
        copies_halves: true,
        unmodelled: &[],
    };

    /// TIM3: four channels, counting up, down or centre-aligned, with the
    /// slave mode controller and DMA (chapter 18). ARR is 16 bits, as the
    /// counter is (section 18.2).
    pub const TIM3: Capabilities = Capabilities {
        counter: 0xFFFF,
        reload: 0xFFFF,
        channels: 4,
        pins: 4,
        complementary: 0,
        negated: 4,
        up_down: true,
        cr1: CEN | UDIS | URS | OPM | DIR | CMS | ARPE | CKD | UIFREMAP,
        // SMS, TS, MSM and the ETR settings: all but bits 31:22 and 19:17.
        smcr: 0xFFFF | TS | SMS_3,
        null_smcr: false,
        null_rcr: false,
        // Table 85. TIM2 and TIM15 are on larger chips than the STM32C031.
        triggers: [Some("TIM1_TRGO"), None, None, Some("TIM14_CH1")],
        further_triggers: &[],
        external_trigger: false,
        ocref_clear: true,
        // Section 18.4.3: with OCCS clear, "OCREF_CLR_INT is unconnected".
        clear_input: ClearInput::Unconnected,
        selected_input: None,
        retriggerable: true,
        combined: true,
        asymmetric: true,
        ocm_3: true,
        // Section 18.4.2.
        cr2: CCDS | MMS | TI1S,
        // Section 18.4.4.
        dier: UIE
            | ccie(1)
            | ccie(2)
            | ccie(3)
            | ccie(4)
            | TIE
            | UDE
            | ccde(1)
            | ccde(2)
            | ccde(3)
            | ccde(4)
            | TDE,
        // Section 18.4.6.
        egr: UG | ccg(1) | ccg(2) | ccg(3) | ccg(4) | TG,
        event_requests: &[("TRGI", TDE)],
        dma: true,
        burst: true,
        rcr: 0,
        bdtr: 0,
        break_inputs: 0,
        internal_break: false,
        system_flag: false,
        // Section 18.4.23: ETRSEL values but 0000 are reserved.
        af1: Some(0),
        af2: 0,
        etr_sources: &[],
        break_comparators: 0,
        break_signals: &[],
        modulator_breaks: None,
        or1: false,
        ti1_rmp: &[],
        remaps: &[],
        shows_edges: false,
        // Section 18.4.25.
        tisel: Tisel::Reserved,
        misses_matches: true,
        misses_breaks: false,
        misidles: false,
        on_sysclk: false,
        core_dmar: false,
        without_clock: false,
        interrupts: 1,
        bytes: false,
        generation: Generation::First,
        copies_halves: true,
        unmodelled: &[],
    };

    /// TIM14: one channel, counting up (chapter 19).
    pub const TIM14: Capabilities = Capabilities {
        counter: 0xFFFF,
        reload: 0xFFFF,
        channels: 1,
        pins: 1,
        complementary: 0,
        negated: 1,
        up_down: false,
        cr1: CEN | UDIS | URS | OPM | ARPE | CKD | UIFREMAP,
        smcr: 0,
        null_smcr: false,
        null_rcr: false,
        triggers: [None; 4],
        further_triggers: &[],
        external_trigger: false,
        ocref_clear: false,
        clear_input: ClearInput::Unconnected,
        selected_input: None,
        retriggerable: false,
        combined: false,
        asymmetric: false,
        ocm_3: true,
        cr2: 0,
        // Section 19.4.2.
        dier: UIE | ccie(1),
        // Section 19.4.4.
        egr: UG | ccg(1),
        event_requests: &[],
        dma: false,
        burst: false,
        rcr: 0,
        bdtr: 0,
        break_inputs: 0,
        internal_break: false,
        system_flag: false,
        af1: None,
        af2: 0,
        etr_sources: &[],
        break_comparators: 0,
        break_signals: &[],
        modulator_breaks: None,
        or1: false,
        ti1_rmp: &[],
        remaps: &[],
        shows_edges: false,
        // Section 19.4.12.
        tisel: Tisel::Sources(&[&[
            (0b0001, TiSource::Signal(RTCCLK)),
            (0b0010, TiSource::Signal(HSE_32)),
            (0b0011, TiSource::Signal(MCO)),
            (0b0100, TiSource::Signal(MCO2)),
        ]]),
        misses_matches: true,
        misses_breaks: false,
        misidles: false,
        on_sysclk: false,
        core_dmar: false,
        without_clock: false,
        interrupts: 1,
        bytes: true,
        generation: Generation::First,
        copies_halves: true,
        unmodelled: &[],
    };

    /// TIM16: one channel with a complementary output, counting up, with the
    /// repetition counter, the break and DMA (chapter 20).
    pub const TIM16: Capabilities = Capabilities {
        counter: 0xFFFF,
        reload: 0xFFFF,
        channels: 1,
        pins: 1,
        complementary: 1,
        negated: 1,
        up_down: false,
        cr1: CEN | UDIS | URS | OPM | ARPE | CKD | UIFREMAP,
        smcr: 0,
        null_smcr: false,
        null_rcr: false,
        triggers: [None; 4],
        further_triggers: &[],
        external_trigger: false,
        ocref_clear: false,
        clear_input: ClearInput::Unconnected,
        selected_input: None,
        retriggerable: false,
        combined: false,
        asymmetric: false,
        ocm_3: true,
        // Section 20.6.2.
        cr2: CCPC | CCUS | CCDS | ois(1) | oisn(1),
        // Section 20.6.3.
        dier: UIE | ccie(1) | COMIE | BIE | UDE | ccde(1),
        // Section 20.6.5.
        egr: UG | ccg(1) | COMG | BG,
        event_requests: &[],
        dma: true,
        burst: true,
        // Section 20.6.12.
        rcr: 0xFF,
        // Section 20.6.14.
        bdtr: DTG | LOCK | OSSI | OSSR | BKE | BKP | AOE | MOE | BKF | BKDSRM | BKBID,
        break_inputs: 1,
        internal_break: false,
        system_flag: false,
        // Sections 20.6.17 and 20.6.19.
        af1: Some(BKINE | BKINP),
        af2: 0,
        etr_sources: &[],
        break_comparators: 0,
        break_signals: &[],
        modulator_breaks: None,
        or1: false,
        ti1_rmp: &[],
        remaps: &[],
        shows_edges: false,
        // Section 20.6.18.
        tisel: Tisel::Sources(&[&[
            (0b0001, TiSource::Signal(LSI)),
            (0b0010, TiSource::Signal(LSE)),
            (0b0100, TiSource::Signal(MCO2)),
        ]]),
        misses_matches: true,
        misses_breaks: false,
        misidles: false,
        on_sysclk: false,
        core_dmar: false,
        without_clock: false,
        interrupts: 1,
        bytes: false,
        generation: Generation::First,
        copies_halves: true,
        unmodelled: &[],
    };

    /// TIM17: TIM16 but for TI1's sources (section 20.6.20). HSIUSB48/256 is on
    /// the STM32C071 only.
    pub const TIM17: Capabilities = Capabilities {
        tisel: Tisel::Sources(&[&[
            (0b0010, TiSource::Signal(HSE_32)),
            (0b0011, TiSource::Signal(MCO)),
            (0b0100, TiSource::Signal(MCO2)),
        ]]),
        ..TIM16
    };
}

/// The STM32G0's timers, from RM0444 rev 6.
pub mod g0 {
    use super::TiSource::Unmodelled as unmodelled;
    use super::*;

    /// TIM14: one channel, counting up (chapter 24).
    ///
    /// It is the C0's but for TI1SEL: section 24.4.12 gives MCO2, 0100, on
    /// the STM32G0B1 and G0C1 only, which have no description, so on the
    /// others 0100 is reserved.
    pub const TIM14: Capabilities = Capabilities {
        tisel: Tisel::Sources(&[&[
            (0b0001, TiSource::Signal(RTCCLK)),
            (0b0010, TiSource::Signal(HSE_32)),
            (0b0011, TiSource::Signal(MCO)),
        ]]),
        ..c0::TIM14
    };

    /// TI1 from COMP1 and TI2 from COMP2, on TIM1 and TIM3 (sections 21.4.29
    /// and 22.4.29). TI3SEL's COMP3 is on the G0B1 and G0C1 only.
    const COMPARATOR_INPUTS: Tisel =
        Tisel::Sources(&[&[(0b0001, COMP1_TI1)], &[(0b0001, COMP2_TI2)], &[], &[]]);
    /// The same for TIM2 and TIM3, which have no TI4SEL (sections 22.4.28 and
    /// 22.4.29).
    const THREE_COMPARATOR_INPUTS: Tisel =
        Tisel::Sources(&[&[(0b0001, COMP1_TI1)], &[(0b0001, COMP2_TI2)], &[]]);

    /// TIM1, the advanced-control timer (chapter 21).
    ///
    /// It is the C0's, with the comparators as sources: of ETR (section
    /// 21.4.27), of TI1 and TI2 (section 21.4.29), of the breaks (sections
    /// 21.4.27 and 21.4.28) and of OCREF clear through TIM1_OR1 (section
    /// 21.4.23). COMP3, on the G0B1 and G0C1 only, is reserved.
    pub const TIM1: Capabilities = Capabilities {
        af1: Some(BKINE | BKCMPE | BKINP | BKCMPP | ETRSEL),
        af2: BK2INE | BKCMPE | BK2INP | BKCMPP,
        etr_sources: &[
            (0b0001, COMP1_ETR),
            (0b0010, COMP2_ETR),
            (0b0011, ADC_AWD),
            (0b0100, ADC_AWD),
            (0b0101, ADC_AWD),
        ],
        break_comparators: BKCMPE,
        break_signals: &[],
        modulator_breaks: None,
        or1: true,
        clear_input: COMPARATOR_CLEAR,
        selected_input: None,
        tisel: COMPARATOR_INPUTS,
        // Table 119.
        triggers: [Some("TIM15_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM17_CH1")],
        misses_breaks: true,
        misidles: false,
        core_dmar: true,
        ..c0::TIM1
    };

    /// TIM3 (chapter 22): the C0's, with the comparators as sources of ETR
    /// (section 22.4.26), of TI1 and TI2 (section 22.4.29) and of OCREF clear
    /// through TIM3_OR1 (section 22.4.23).
    pub const TIM3: Capabilities = Capabilities {
        af1: Some(ETRSEL),
        etr_sources: &[(0b0001, COMP1_ETR), (0b0010, COMP2_ETR)],
        or1: true,
        clear_input: COMPARATOR_CLEAR,
        selected_input: None,
        tisel: THREE_COMPARATOR_INPUTS,
        // Table 123.
        triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM15_TRGO"), Some("TIM14_CH1")],
        core_dmar: true,
        ..c0::TIM3
    };

    /// TIM2 (chapter 22): TIM3 with a 32-bit counter (section 22.2), whose
    /// ETR can also come from the LSE (section 22.4.25).
    pub const TIM2: Capabilities = Capabilities {
        counter: 0xFFFF_FFFF,
        reload: 0xFFFF_FFFF,
        // Table 123.
        triggers: [Some("TIM1_TRGO"), Some("TIM15_TRGO"), Some("TIM3_TRGO"), Some("TIM14_CH1")],
        etr_sources: &[
            (0b0001, COMP1_ETR),
            (0b0010, COMP2_ETR),
            (0b0011, TiSource::Unmodelled("the LSE as the timer's ETR source (TIMx_AF1 ETRSEL)")),
        ],
        ..TIM3
    };

    /// TIM6 and TIM7, the basic timers (chapter 23): a counter counting up,
    /// with no channels, whose update requests the interrupt and the DMA.
    pub const TIM6: Capabilities = Capabilities {
        counter: 0xFFFF,
        reload: 0xFFFF,
        channels: 0,
        pins: 0,
        complementary: 0,
        negated: 0,
        up_down: false,
        // Section 23.4.1.
        cr1: CEN | UDIS | URS | OPM | ARPE | UIFREMAP,
        smcr: 0,
        null_smcr: false,
        null_rcr: false,
        triggers: [None; 4],
        further_triggers: &[],
        external_trigger: false,
        ocref_clear: false,
        clear_input: ClearInput::Unconnected,
        selected_input: None,
        retriggerable: false,
        combined: false,
        asymmetric: false,
        ocm_3: false,
        // Section 23.4.2.
        cr2: MMS,
        // Section 23.4.3.
        dier: UIE | UDE,
        // Section 23.4.5.
        egr: UG,
        event_requests: &[],
        dma: true,
        // Table 126 has neither TIMx_DCR nor TIMx_DMAR.
        burst: false,
        rcr: 0,
        bdtr: 0,
        break_inputs: 0,
        internal_break: false,
        system_flag: false,
        af1: None,
        af2: 0,
        etr_sources: &[],
        break_comparators: 0,
        break_signals: &[],
        modulator_breaks: None,
        or1: false,
        ti1_rmp: &[],
        remaps: &[],
        shows_edges: false,
        tisel: Tisel::Absent,
        misses_matches: true,
        misses_breaks: false,
        misidles: false,
        on_sysclk: false,
        core_dmar: false,
        without_clock: false,
        interrupts: 1,
        // Section 23.4: "The peripheral registers can be accessed by
        // half-words (16-bit) or words (32-bit)."
        bytes: false,
        generation: Generation::First,
        copies_halves: true,
        unmodelled: &[],
    };

    /// TIM15 (chapter 25): two channels counting up, of which the first has
    /// a complementary output, with the repetition counter, the break, the
    /// slave mode controller without ETR, and DMA.
    pub const TIM15: Capabilities = Capabilities {
        counter: 0xFFFF,
        reload: 0xFFFF,
        channels: 2,
        pins: 2,
        complementary: 1,
        negated: 2,
        up_down: false,
        // Section 25.5.1.
        cr1: CEN | UDIS | URS | OPM | ARPE | CKD | UIFREMAP,
        // Section 25.5.3.
        smcr: SMS | SMS_3 | TS | MSM,
        null_smcr: false,
        null_rcr: false,
        // Table 130.
        triggers: [Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM16_CH1"), Some("TIM17_CH1")],
        further_triggers: &[],
        // Section 25.5.8: no OCxCE, and OCxM 1110 and 1111 are reserved.
        external_trigger: false,
        ocref_clear: false,
        clear_input: ClearInput::Unconnected,
        selected_input: None,
        retriggerable: true,
        combined: true,
        asymmetric: false,
        ocm_3: true,
        // Section 25.5.2.
        cr2: CCPC | CCUS | CCDS | MMS | TI1S | ois(1) | oisn(1) | ois(2),
        // Section 25.5.4 gives CC1DE but no CC2DE, and table 55 a TIM15_CH2
        // request. A revision B STM32G071 takes CC2DE.
        dier: UIE | ccie(1) | ccie(2) | COMIE | TIE | BIE | UDE | ccde(1) | ccde(2) | COMDE | TDE,
        // Section 25.5.6.
        egr: UG | ccg(1) | ccg(2) | COMG | TG | BG,
        event_requests: &[("TRGI_COM", TDE | COMDE)],
        dma: true,
        burst: true,
        // Section 25.5.13.
        rcr: 0xFF,
        // Section 25.5.16.
        bdtr: DTG | LOCK | OSSI | OSSR | BKE | BKP | AOE | MOE | BKF | BKDSRM | BKBID,
        break_inputs: 1,
        internal_break: false,
        system_flag: false,
        // Section 25.5.19. BKCMP3E and BKCMP3P are on the G0B1 and G0C1 only.
        af1: Some(BKINE | BKCMPE | BKINP | BKCMPP),
        af2: 0,
        etr_sources: &[],
        break_comparators: BKCMPE,
        break_signals: &[],
        modulator_breaks: None,
        or1: false,
        ti1_rmp: &[],
        remaps: &[],
        shows_edges: false,
        misses_matches: true,
        misses_breaks: true,
        misidles: false,
        on_sysclk: false,
        core_dmar: false,
        without_clock: false,
        // Section 25.5.20.
        tisel: Tisel::Sources(&[
            &[
                (0b0001, unmodelled("TIM2's IC1 as TIM15's TI1 input (TIM15_TISEL TI1SEL)")),
                (0b0010, unmodelled("TIM3's IC1 as TIM15's TI1 input (TIM15_TISEL TI1SEL)")),
            ],
            &[
                (0b0001, unmodelled("TIM2's IC2 as TIM15's TI2 input (TIM15_TISEL TI2SEL)")),
                (0b0010, unmodelled("TIM3's IC2 as TIM15's TI2 input (TIM15_TISEL TI2SEL)")),
            ],
        ]),
        interrupts: 1,
        // Section 25.5: "The peripheral registers can be accessed by
        // half-words (16-bit) or words (32-bit)."
        bytes: false,
        generation: Generation::First,
        copies_halves: true,
        unmodelled: &[],
    };

    /// TIM16 (chapter 25): the C0's, with the comparators as break inputs
    /// (section 25.6.17), and TI1 from the LSI, the LSE or the RTC's
    /// wake-up (section 25.6.18). MCO2 is on the G0B1 and G0C1 only.
    pub const TIM16: Capabilities = Capabilities {
        af1: Some(BKINE | BKCMPE | BKINP | BKCMPP),
        break_comparators: BKCMPE,
        break_signals: &[],
        modulator_breaks: None,
        tisel: Tisel::Sources(&[&[
            (0b0001, TiSource::Signal(LSI)),
            (0b0010, TiSource::Signal(LSE)),
            (0b0011, TiSource::Signal(crate::rtc::WAKE_UP)),
        ]]),
        misses_breaks: true,
        misidles: false,
        ..c0::TIM16
    };

    /// TIM17 (chapter 25): TIM16 but for TI1's sources, HSE/32 and MCO
    /// (section 25.6.20). HSI48/256 and MCO2 are on the G0B1 and G0C1 only.
    pub const TIM17: Capabilities = Capabilities {
        tisel: Tisel::Sources(&[&[
            (0b0010, TiSource::Signal(HSE_32)),
            (0b0011, TiSource::Signal(MCO)),
        ]]),
        ..TIM16
    };

    /// TIM16 on the G071's revision B, which "unduly" runs on SYSCLK: ES0418
    /// rev 6 section 2.8.6.
    pub const TIM16_B: Capabilities = Capabilities { on_sysclk: true, ..TIM16 };

    /// TIM17 on the G071's revision B, as [`TIM16_B`].
    pub const TIM17_B: Capabilities = Capabilities { on_sysclk: true, ..TIM17 };
}

/// The STM32F3's timers, from RM0316 rev 10.
pub mod f3 {
    use super::*;

    /// TIM6 and TIM7, the basic timers (chapter 22): the G0's, whose
    /// registers section 22.4 gives the same bits.
    pub const TIM6: Capabilities = g0::TIM6;

    /// TIM3 and TIM4 (chapter 21): the C0's TIM3 with a 3-bit TS.
    ///
    /// Section 21.4.3 has TS in bits 6:4, and there is no TIMx_AF1 nor
    /// TIMx_TISEL. A revision Y STM32F303RET6 on a NUCLEO-F303RE resets their
    /// ARR to 0xFFFF and keeps 16 bits of a write of TIMx_CCR1, where section
    /// 21.4.15 has 0xFFFF_FFFF.
    pub const TIM3: Capabilities = Capabilities {
        // SMS, OCCS, TS, MSM and the ETR settings: bits 15:0, and SMS[3].
        smcr: 0xFFFF | SMS_3,
        // Table 125.
        triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM15_TRGO"), Some("TIM4_TRGO")],
        // Section 21.4.3: with OCCS clear, OCREF_CLR_INT is the OCREF_CLR
        // input, which the comparators drive (chapter 17).
        clear_input: COMPARATOR_CLEAR_INPUT,
        // RM0316 rev 10 table 76 serves TIM3_TRIG on DMA1's channel 6.
        event_requests: &[("TRGI", TDE)],
        af1: None,
        tisel: Tisel::Absent,
        // ES0261 rev 5 has no such erratum.
        misses_matches: false,
        ..c0::TIM3
    };

    /// TIM4: TIM3 with its own triggers (table 125). Table 76 gives no DMA
    /// channel TIM4_TRIG, so TDE requests nothing.
    pub const TIM4: Capabilities = Capabilities {
        triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM8_TRGO")],
        event_requests: &[],
        ..TIM3
    };

    /// TIM2: TIM3 with a 32-bit counter, ARR and CCRx (section 21.4.12), and
    /// its own triggers (table 125). As for TIM4, TDE requests nothing.
    pub const TIM2: Capabilities = Capabilities {
        counter: 0xFFFF_FFFF,
        reload: 0xFFFF_FFFF,
        triggers: [Some("TIM1_TRGO"), Some("TIM8_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO")],
        event_requests: &[],
        ..TIM3
    };

    /// TIM1 and TIM8, the advanced-control timers (chapter 20): the C0's TIM1
    /// with a 3-bit TS and four vectors.
    ///
    /// Section 20.4.3 has TS in bits 6:4, and section 20.4.20 neither the
    /// breaks' disarm nor their bidirectional mode. There is no TIMx_AF1,
    /// TIMx_AF2 nor TIMx_TISEL. TIMx_OR has only the remaps of the ADCs'
    /// watchdogs onto ETR (section 20.4.23), which the model does not
    /// implement. Table 82 gives each its BRK, UP, TRG_COM and CC vectors.
    pub const TIM1: Capabilities = Capabilities {
        // SMS, OCCS, TS, MSM and the ETR settings: bits 15:0, and SMS[3].
        smcr: 0xFFFF | SMS_3,
        // Table 121, with SYSCFG_CFGR1's TIM1_ITR3_RMP clear (section 12.1.1).
        triggers: [Some("TIM15_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO")],
        clear_input: COMPARATOR_CLEAR_INPUT,
        bdtr: DTG | LOCK | OSSI | OSSR | BKE | BKP | AOE | MOE | BKF | BK2F | BK2E | BK2P,
        af1: None,
        af2: 0,
        etr_sources: &[],
        tisel: Tisel::Absent,
        misses_matches: false,
        interrupts: 4,
        ..c0::TIM1
    };

    /// TIM8: TIM1 with its own triggers (table 121).
    pub const TIM8: Capabilities = Capabilities {
        triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM4_TRGO"), Some("TIM3_TRGO")],
        ..TIM1
    };

    /// The bits of TIMx_BDTR of TIM15 to TIM17, without the break filter:
    /// sections 23.5.16 and 23.6.14. ST's SVD has BKF in bits 19:16, which
    /// those sections reserve.
    const BDTR: u32 = DTG | LOCK | OSSI | OSSR | BKE | BKP | AOE | MOE;

    /// TIM15 (section 23.5): the G0's, with a 3-bit TS, the triggers of table
    /// 129, no CC2DE and no break filter, and without TIMx_AF1 and
    /// TIMx_TISEL.
    pub const TIM15: Capabilities = Capabilities {
        // Section 23.5.3.
        smcr: SMS | SMS_3 | 0b111 << 4 | MSM,
        triggers: [Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM16_CH1"), Some("TIM17_CH1")],
        // Section 23.5.4.
        dier: UIE | ccie(1) | ccie(2) | COMIE | TIE | BIE | UDE | ccde(1) | COMDE | TDE,
        bdtr: BDTR,
        af1: None,
        break_comparators: 0,
        break_signals: &[],
        modulator_breaks: None,
        tisel: Tisel::Absent,
        misses_matches: false,
        misses_breaks: false,
        misidles: false,
        ..g0::TIM15
    };

    /// TIM16 (section 23.6): the C0's, with TI1_RMP in TIM16_OR.
    ///
    /// It has no break filter, TIMx_AF1 nor TIMx_TISEL. TI1_RMP's sources
    /// (section 23.6.17), RTCCLK, HSE/32 and MCO, are refused, as RCC does
    /// not give them the timer.
    pub const TIM16: Capabilities = Capabilities {
        bdtr: BDTR,
        af1: None,
        tisel: Tisel::Absent,
        ti1_rmp: &[
            (0b01, TiSource::Unmodelled("RTCCLK as TIM16's TI1 input (TIM16_OR TI1_RMP)")),
            (0b10, TiSource::Unmodelled("HSE/32 as TIM16's TI1 input (TIM16_OR TI1_RMP)")),
            (0b11, TiSource::Unmodelled("MCO as TIM16's TI1 input (TIM16_OR TI1_RMP)")),
        ],
        misses_matches: false,
        ..c0::TIM16
    };

    /// TIM17: TIM16 without TIM16_OR.
    pub const TIM17: Capabilities = Capabilities { ti1_rmp: &[], ..TIM16 };

    const COMPARATOR_CLEAR_INPUT: ClearInput = ClearInput::Unmodelled(
        "a comparator as the source of the timer's OCREF clear (TIMx_SMCR OCCS clear)",
    );
}

/// The STM32F4's timers, from RM0383 rev 4.
pub mod f4 {
    use super::*;

    /// TIM1 (chapter 12): the C0's, with a 3-bit TS and SMS, none of the modes
    /// with a fourth bit of OCxM, no channels 5 and 6, and one break input.
    ///
    /// There is no UIFREMAP (section 12.4.1), TRGO2 (section 12.4.2), break
    /// filter (section 12.4.18), TIMx_AF1 nor TIMx_TISEL. Table 37 has its four
    /// vectors.
    pub const TIM1: Capabilities = Capabilities {
        channels: 4,
        cr1: CEN | UDIS | URS | OPM | DIR | CMS | ARPE | CKD,
        // Section 12.4.3: bit 3, OCCS on other series, is reserved.
        smcr: 0xFFFF & !OCCS,
        // Table 49.
        triggers: [Some("TIM5_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO")],
        // Section 12.3.13: "applying a High level to the ETRF input".
        clear_input: ClearInput::ExternalTrigger,
        retriggerable: false,
        combined: false,
        asymmetric: false,
        ocm_3: false,
        // Section 12.4.2.
        cr2: CCPC
            | CCUS
            | CCDS
            | MMS
            | TI1S
            | ois(1)
            | ois(2)
            | ois(3)
            | ois(4)
            | oisn(1)
            | oisn(2)
            | oisn(3),
        // Section 12.4.6.
        egr: UG | ccg(1) | ccg(2) | ccg(3) | ccg(4) | COMG | TG | BG,
        // Table 28 has TIM1_TRIG on a stream without TIM1_COM.
        event_requests: &[("TRGI", TDE), ("COM", COMDE)],
        // Section 12.4.13.
        rcr: 0xFF,
        bdtr: DTG | LOCK | OSSI | OSSR | BKE | BKP | AOE | MOE,
        break_inputs: 1,
        af1: None,
        af2: 0,
        etr_sources: &[],
        tisel: Tisel::Absent,
        interrupts: 4,
        bytes: true,
        ..c0::TIM1
    };

    /// TIM3 (chapter 13): the C0's, with a 3-bit TS and SMS and none of the
    /// modes with a fourth bit of OCxM.
    ///
    /// There is no UIFREMAP (section 13.4.1), TIMx_AF1 nor TIMx_TISEL. ES0287
    /// rev 6 section 2.6.3 has the missed compare event.
    pub const TIM3: Capabilities = Capabilities {
        cr1: CEN | UDIS | URS | OPM | DIR | CMS | ARPE | CKD,
        // Section 13.4.3: bit 3, OCCS on other series, is reserved.
        smcr: 0xFFFF & !OCCS,
        // Table 53.
        triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM5_TRGO"), Some("TIM4_TRGO")],
        // Section 13.3.11: "applying a High level to the ETRF input".
        clear_input: ClearInput::ExternalTrigger,
        retriggerable: false,
        combined: false,
        asymmetric: false,
        ocm_3: false,
        // Table 27 has TIM3_TRIG.
        event_requests: &[("TRGI", TDE)],
        af1: None,
        tisel: Tisel::Absent,
        bytes: true,
        ..c0::TIM3
    };

    /// TIM4: TIM3 with its own triggers (table 53). Table 27 has no
    /// TIM4_TRIG, so TDE requests nothing.
    pub const TIM4: Capabilities = Capabilities {
        triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), None],
        event_requests: &[],
        ..TIM3
    };

    /// TIM2: TIM3 with a 32-bit counter, ARR and CCRx (section 13.4.10), its
    /// own triggers (table 53) and TIM2_OR. As for TIM4, TDE requests nothing.
    pub const TIM2: Capabilities = Capabilities {
        counter: 0xFFFF_FFFF,
        reload: 0xFFFF_FFFF,
        triggers: [Some("TIM1_TRGO"), None, Some("TIM3_TRGO"), Some("TIM4_TRGO")],
        event_requests: &[],
        // Section 13.4.19: 00 is reserved, and the reset value.
        remaps: &[(0b11 << 10, "a source of TIM2's internal trigger ITR1 (TIM2_OR ITR1_RMP)")],
        ..TIM3
    };

    /// TIM5: TIM2 with its own triggers (table 53) and TIM5_OR. Table 27 has
    /// TIM5_TRIG.
    pub const TIM5: Capabilities = Capabilities {
        triggers: [Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO"), None],
        event_requests: &[("TRGI", TDE)],
        // Section 13.4.20.
        remaps: &[(
            0b11 << 6,
            "the LSI, the LSE or the RTC's wake-up as TIM5's TI4 input (TIM5_OR TI4_RMP)",
        )],
        ..TIM2
    };

    /// TIM10 (section 14.5): the C0's TIM14 without UIFREMAP and TIMx_TISEL.
    pub const TIM10: Capabilities = Capabilities {
        cr1: CEN | UDIS | URS | OPM | ARPE | CKD,
        tisel: Tisel::Absent,
        bytes: true,
        ocm_3: false, // Section 14.4.7.
        ..c0::TIM14
    };

    /// TIM11: TIM10 with TIM11_OR (section 14.5.11). HSE_RTC is refused, as
    /// RCC does not give it the timer.
    pub const TIM11: Capabilities = Capabilities {
        ti1_rmp: &[
            (0b01, TiSource::Pin),
            (0b10, TiSource::Unmodelled("HSE_RTC as TIM11's TI1 input (TIM11_OR TI1_RMP)")),
            (0b11, TiSource::Pin),
        ],
        ..TIM10
    };

    /// TIM9 (section 14.4): TIM10 with a second channel and the slave mode
    /// controller, but no ETR, encoder mode nor TRGO.
    pub const TIM9: Capabilities = Capabilities {
        channels: 2,
        pins: 2,
        negated: 2,
        // Section 14.4.2.
        smcr: SMS | 0b111 << 4 | MSM,
        // Table 56, whose TIM10_OC and TIM11_OC are their channels.
        triggers: [Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM10_CH1"), Some("TIM11_CH1")],
        // Section 14.4.3.
        dier: UIE | ccie(1) | ccie(2) | TIE,
        // Section 14.4.5.
        egr: UG | ccg(1) | ccg(2) | TG,
        ..TIM10
    };
}

/// The x of the internal trigger ITRx that `ts`, a TS, selects: 00000 to 00011
/// for ITR0 to ITR3 and, on some timers, 01000 on for ITR4 on.
fn trigger_index(ts: u32) -> Option<usize> {
    match ts {
        0..4 => Some(ts as usize),
        0b00100..=0b00111 => None,
        _ => Some(ts as usize - 4),
    }
}

#[cfg(feature = "stm32u5")]
pub mod u5;

impl Capabilities {
    /// Whether it has the slave mode controller and TIMx_SMCR.
    fn slave(&self) -> bool {
        self.smcr != 0
    }

    /// Whether it has TIMx_OR, which remaps its inputs.
    fn remapped(&self) -> bool {
        !self.ti1_rmp.is_empty() || !self.remaps.is_empty()
    }

    /// Whether it has TIMx_DTR2, a dead-time for falling edges.
    fn second_dead_time(&self) -> bool {
        self.breaks() && self.generation == Generation::Second
    }

    /// Whether it has TIMx_ECR, the pulse on compare and the direction output.
    fn pulse_on_compare(&self) -> bool {
        self.up_down && self.channels > 3 && self.generation == Generation::Second
    }

    /// Whether it has the break and dead-time register, the main output
    /// enable and the output idle states.
    fn breaks(&self) -> bool {
        self.bdtr != 0
    }

    /// The signal of the internal trigger that `ts`, a TS, selects: `None` for
    /// one that is reserved.
    fn trigger(&self, ts: u32) -> Option<&'static str> {
        let index = trigger_index(ts)?;
        self.internal_triggers().nth(index).flatten()
    }

    /// The signals of the internal triggers, from ITR0 on.
    fn internal_triggers(&self) -> impl Iterator<Item = Option<&'static str>> {
        self.triggers.iter().chain(self.further_triggers).copied()
    }

    /// The flags in TIMx_SR of a rising and of a falling edge that channel `n`
    /// captured at: see [`Capabilities::shows_edges`].
    const fn edge_flags(&self, n: usize) -> [u32; 2] {
        match self.generation {
            Generation::First | Generation::Second => [icir(n), icif(n)],
            // PY32F032 Reference Manual V0.3 sections 17.4.5 and 18.4.5.
            Generation::Rearranged => [1 << if n < 3 { 17 + n } else { 21 + n }, 1 << (25 + n)],
        }
    }

    /// The bits of all of these flags.
    fn edges(&self) -> u32 {
        let channels = match (self.shows_edges, self.generation) {
            (false, _) => 0,
            (true, Generation::Rearranged) => self.pins,
            // The PY32F040's and the PY32F002B's SVDs have those of four
            // channels on every timer.
            (true, _) => 4,
        };
        (1..=channels).flat_map(|n| self.edge_flags(n)).fold(0, |bits, flag| bits | flag)
    }

    /// Whether channel `index`, from 0, has a complementary output.
    fn complementary(&self, index: usize) -> bool {
        index < self.complementary
    }

    /// The bits that the register at `register`, an offset in [`reg`], has,
    /// with those that the model refuses. The others are reserved.
    ///
    /// TIMx_CCMRx has fewer than these for a channel that captures.
    pub fn bits(&self, register: u32) -> u32 {
        let second = self.generation == Generation::Second;
        let dithered = if second { DITHERED } else { 0 };
        let bits = match register {
            reg::CR1 if second => self.cr1 | DITHEN,
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::SMCR => self.smcr,
            reg::DIER => self.dier,
            // RM0456 rev 7 sections 54.6.5 and 55.5.5: IDXF, DIRF, IERRF and
            // TERRF.
            reg::SR if self.pulse_on_compare() && self.channels > 4 => {
                0xFFFF | ccif(5) | ccif(6) | ENCODER_FLAGS
            }
            reg::SR if self.pulse_on_compare() => 0xFFFF | ENCODER_FLAGS,
            // Bits 16 and 17 are CC5IF and CC6IF.
            reg::SR if self.channels > 4 => 0xFFFF | ccif(5) | ccif(6) | self.edges(),
            reg::SR => 0xFFFF | self.edges(),
            reg::PSC => 0xFFFF,
            reg::EGR => self.egr,
            reg::CCMR1 => self.ccmr_bits(0, 0) | self.ccmr_bits(0, u32::MAX),
            reg::CCMR2 => self.ccmr_bits(1, 0) | self.ccmr_bits(1, u32::MAX),
            reg::CCMR3 => self.ccmr_bits(2, 0),
            reg::CCER => self.ccer_bits(),
            reg::CNT => self.counter,
            reg::ARR | reg::CCR1 | reg::CCR2 | reg::CCR3 | reg::CCR4 | reg::CCR6 => {
                self.counter | dithered
            }
            // Only with the combined modes can channel 5 be grouped.
            reg::CCR5 if self.combined => self.counter | dithered | GC5C,
            reg::CCR5 => self.counter | dithered,
            reg::RCR => self.rcr,
            reg::BDTR => self.bdtr,
            reg::DCR if second => DBL | DBA | DBSS,
            reg::DCR => DBL | DBA,
            // The values of ETRSEL but 0 are all reserved: RM0490 rev 6 section
            // 18.4.23.
            reg::AF1 if self.af1 == Some(0) => ETRSEL,
            reg::AF1 => self.af1.unwrap_or(0),
            reg::AF2 => self.af2,
            reg::OR1 if self.or1 && second => HSE32EN,
            reg::OR1 if self.or1 => OCREF_CLR,
            reg::OR if self.ti1_rmp.is_empty() => 0,
            reg::OR => TI1_RMP,
            reg::TISEL => match self.tisel {
                Tisel::Absent => 0,
                Tisel::Reserved => u32::MAX,
                Tisel::Sources(inputs) => {
                    (0..inputs.len()).fold(0, |bits, input| bits | 0xF << (8 * input))
                }
            },
            // None of the others can be written.
            _ => u32::MAX,
        };
        let refused = self.unmodelled.iter().filter(|(other, ..)| *other == register);
        let remaps = if register == reg::OR { self.remaps } else { &[] };
        let bits = refused.fold(bits, |bits, (_, field, _)| bits | field);
        remaps.iter().fold(bits, |bits, (field, _)| bits | field)
    }

    /// The bits of TIMx_CCER.
    fn ccer_bits(&self) -> u32 {
        // Section 17.4.11: channels 5 and 6 have CCxE and CCxP.
        let enables = (0..self.channels).fold(0, |bits, index| bits | (CC1E | CC1P) << (4 * index));
        let complementary = (0..self.pins.min(self.complementary))
            .fold(0, |bits, index| bits | CC1NE << (4 * index));
        (1..=self.negated).fold(enables | complementary, |bits, n| bits | ccnp(n))
    }

    /// The bits of TIMx_CCMR1, or for `index` 1 TIMx_CCMR2 and for 2
    /// TIM1_CCMR3, with the CCxS of `value`, which select what the others are.
    fn ccmr_bits(&self, index: usize, value: u32) -> u32 {
        let first = 2 * index;
        let modes = OC1M | if self.ocm_3 { OC1M_3 } else { 0 };
        let mut bits = 0;
        for index in first..self.channels.min(first + 2) {
            let n = index + 1;
            bits |= if index >= self.pins {
                // Section 17.4.23: channels 5 and 6 are outputs only.
                ccmr_bit(n, OC1FE | OC1PE | modes)
            } else if value & ccmr_bit(n, CC1S) != 0 {
                // Section 18.4.7: CCxS, ICxPSC and ICxF fill the byte.
                ccmr_bit(n, 0xFF)
            } else {
                ccmr_bit(n, CC1S | OC1FE | OC1PE | modes)
            };
            if self.ocref_clear {
                bits |= ccmr_bit(n, OC1CE);
            }
        }
        bits
    }
}

/// The registers of TIM14, with the reset values of section 19.4.
pub const TIM14_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of TIM3, with the reset values of section 18.4. ARR is 16
/// bits, as TIM3's counter is (section 18.2).
pub const TIM3_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of TIM1, with the reset values of section 17.4.
pub const TIM1_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "CCMR3", offset: reg::CCMR3, reset: Some(0) },
    ModelledRegister { name: "CCR5", offset: reg::CCR5, reset: Some(0) },
    ModelledRegister { name: "CCR6", offset: reg::CCR6, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(BKINE) },
    ModelledRegister { name: "AF2", offset: reg::AF2, reset: Some(BK2INE) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of TIM16 and TIM17, with the reset values of section 20.6.
pub const TIM16_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(BKINE) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of the G0's TIM1: the C0's and TIM1_OR1 (RM0444 rev 6
/// section 21.4).
pub const G0_TIM1_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "OR1", offset: reg::OR1, reset: Some(0) },
    ModelledRegister { name: "CCMR3", offset: reg::CCMR3, reset: Some(0) },
    ModelledRegister { name: "CCR5", offset: reg::CCR5, reset: Some(0) },
    ModelledRegister { name: "CCR6", offset: reg::CCR6, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(BKINE) },
    ModelledRegister { name: "AF2", offset: reg::AF2, reset: Some(BK2INE) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of the G0's TIM3: the C0's and TIM3_OR1 (RM0444 rev 6
/// section 22.4).
pub const G0_TIM3_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "OR1", offset: reg::OR1, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of the G0's TIM6 and TIM7, with the reset values of
/// RM0444 rev 6 section 23.4.
pub const G0_TIM6_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
];

/// The registers of the G0's TIM15, with the reset values of RM0444 rev 6
/// section 25.5.
pub const G0_TIM15_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(1) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// The registers of the STM32F3's TIM1 and TIM8, with the reset values of
/// RM0316 rev 10 section 20.4, but TIMx_OR (section 20.4.23).
pub const F3_TIM1_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "CCMR3", offset: reg::CCMR3, reset: Some(0) },
    ModelledRegister { name: "CCR5", offset: reg::CCR5, reset: Some(0) },
    ModelledRegister { name: "CCR6", offset: reg::CCR6, reset: Some(0) },
];

/// The registers of the STM32F3's TIM15, with the reset values of RM0316 rev
/// 10 section 23.5.
pub const F3_TIM15_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
];

/// The registers of the STM32F3's TIM17, with the reset values of RM0316 rev
/// 10 section 23.6.
pub const F3_TIM17_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
];

/// The registers of the STM32F3's TIM16: TIM17's, and TIM16_OR (RM0316 rev 10
/// section 23.6.17).
pub const F3_TIM16_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "OR", offset: reg::OR, reset: Some(0) },
];

/// The registers of the STM32F3's TIM3 and TIM4, with the reset values of
/// RM0316 rev 10 section 21.4 but for ARR's, which is 0xFFFF on a revision Y
/// STM32F303RET6.
pub const F3_TIM3_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
];

/// The registers of the STM32F3's TIM2, with the reset values of RM0316 rev
/// 10 section 21.4.
pub const F3_TIM2_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF_FFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
];

/// The registers of the STM32F4's TIM1, with the reset values of RM0383 rev 4
/// section 12.4.
pub const F4_TIM1_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
];

/// The registers of the STM32F4's TIM2 and TIM5, with the reset values of
/// RM0383 rev 4 section 13.4.
pub const F4_TIM2_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF_FFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "OR", offset: reg::OR, reset: Some(0) },
];

/// The registers of the STM32F4's TIM9, with the reset values of RM0383 rev 4
/// section 14.4.
pub const F4_TIM9_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
];

/// The registers of the STM32F4's TIM10, with the reset values of RM0383 rev 4
/// section 14.5.
pub const F4_TIM10_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
];

/// The registers of the STM32F4's TIM11: TIM10's, and TIM11_OR (RM0383 rev 4
/// section 14.5.11).
pub const F4_TIM11_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "OR", offset: reg::OR, reset: Some(0) },
];

/// The registers of the G0's TIM2: TIM3's, but for ARR's reset value
/// (RM0444 rev 6 section 22.4.15).
pub const G0_TIM2_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF_FFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: reg::DCR, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: reg::DMAR, reset: Some(0) },
    ModelledRegister { name: "OR1", offset: reg::OR1, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: reg::TISEL, reset: Some(0) },
];

/// TIM1's signals: its channels drive their pins for compare and read them
/// for capture, CH1N to CH3N are their complementary outputs, and BKIN and
/// BKIN2 the break inputs. The model refuses ETR's uses.
pub const TIM1_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("CH1N", Direction::Out),
    ("CH2N", Direction::Out),
    ("CH3N", Direction::Out),
    ("BKIN", Direction::Both),
    ("BKIN2", Direction::Both),
    ("ETR", Direction::In),
];

/// TIM2's and TIM3's signals: their channels drive their pins for compare and
/// read them for capture. ETR is the external trigger input.
pub const TIM3_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("ETR", Direction::In),
];

/// The signals of the STM32F4's TIM1, whose break input only reads its pin, as
/// it has no BKBID.
pub const F4_TIM1_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("CH1N", Direction::Out),
    ("CH2N", Direction::Out),
    ("CH3N", Direction::Out),
    ("ETR", Direction::In),
    ("BKIN", Direction::In),
];

/// The signals of the STM32F4's TIM9, as [`TIM3_SIGNALS`].
pub const F4_TIM9_SIGNALS: &[(&str, Direction)] =
    &[("CH1", Direction::Both), ("CH2", Direction::Both)];

/// TIM14's signal, as [`TIM3_SIGNALS`].
pub const TIM14_SIGNALS: &[(&str, Direction)] = &[("CH1", Direction::Both)];

/// TIM15's signals. CH1N is the complementary output and BKIN the break
/// input.
pub const TIM15_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH1N", Direction::Out),
    ("BKIN", Direction::Both),
];

/// TIM16's and TIM17's signals, as [`TIM15_SIGNALS`].
pub const TIM16_SIGNALS: &[(&str, Direction)] =
    &[("CH1", Direction::Both), ("CH1N", Direction::Out), ("BKIN", Direction::Both)];

/// The signals of the STM32F3's TIM1 and TIM8, whose break inputs only read
/// their pins, as they have no BKBID nor BK2BID.
pub const F3_TIM1_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("CH1N", Direction::Out),
    ("CH2N", Direction::Out),
    ("CH3N", Direction::Out),
    ("ETR", Direction::In),
    ("BKIN", Direction::In),
    ("BKIN2", Direction::In),
];

/// The signals of the STM32F3's TIM15, whose break input only reads its pin, as
/// it has no BKBID.
pub const F3_TIM15_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH1N", Direction::Out),
    ("BKIN", Direction::In),
];

/// The signals of the STM32F3's TIM16 and TIM17, as [`F3_TIM15_SIGNALS`].
pub const F3_TIM16_SIGNALS: &[(&str, Direction)] =
    &[("CH1", Direction::Both), ("CH1N", Direction::Out), ("BKIN", Direction::In)];

/// Add a timer with the capabilities `caps`, with its signals: the channels
/// on pins, their complementary outputs, the break inputs, ETR and the DMA
/// requests.
///
/// A family's model of a timer calls it with the timer's entry in the
/// family's table, such as [`c0::TIM1`]. The timer is on APB1, or the only
/// APB: see [`add_on`].
pub fn add(caps: &'static Capabilities, description: &PeripheralDescription, cx: &mut Context) {
    add_on(caps, description, Apb::One, cx);
}

/// The sources of the breaks of the timer `name`.
fn breaks(caps: &Capabilities, name: &str, cx: &mut Context) -> Vec<Break> {
    let breaks = iter::zip([BreakSource::Bkin, BreakSource::Bkin2], ["BKIN", "BKIN2"])
        .take(caps.break_inputs)
        .map(|(source, signal)| {
            let signal = format!("{name}_{signal}");
            if caps.bdtr & BKBID == 0 {
                return Break::new(source, cx.signal(&signal), None);
            }
            let output = cx.signal(&signal);
            let output = cx.sim.driver_add(output, INTERNAL);
            Break::new(source, cx.signal(&input_signal(&signal)), Some(output))
        });
    let mut breaks: Vec<_> = breaks.collect();
    if caps.internal_break {
        let net = cx.signal(&internal_break_of(name));
        breaks.push(Break::new(BreakSource::Internal, net, None));
    }
    for (index, signal) in caps.break_signals.iter().enumerate() {
        let Some(net) = cx.signal_of_chip(signal) else { continue };
        let sources = [BreakSource::Comparator(index), BreakSource::Comparator2(index)];
        let sources = sources.into_iter().take(caps.break_inputs);
        breaks.extend(sources.map(|source| Break::new(source, net, None)));
    }
    let [first, second] = [BreakSource::Comparator, BreakSource::Comparator2];
    for (source, signal) in
        [first, second].into_iter().zip(caps.modulator_breaks.unwrap_or([""; 2]))
    {
        if !signal.is_empty() {
            breaks.push(Break::new(source(MODULATOR), cx.signal(signal), None));
        }
    }
    breaks
}

/// Add a timer as [`add`] does, on `apb`, whose PCLK clocks it.
pub fn add_on(
    caps: &'static Capabilities,
    description: &PeripheralDescription,
    apb: Apb,
    cx: &mut Context,
) {
    let name = &description.name;
    if caps.on_sysclk {
        cx.shared.on_sysclk.push(cx.gate(name));
    }
    // OC5 goes to no pin, but blanks a comparator (RM0456 rev 7 table 358, and
    // PY32F032 Reference Manual V0.3 section 15.5.1).
    let internal =
        (caps.generation != Generation::First && caps.channels > 4).then(|| output_5_of(name));
    let outputs = (1..=caps.pins)
        .map(|n| format!("{name}_CH{n}"))
        .chain(internal)
        .map(|signal| {
            let signal = cx.signal(&signal);
            cx.sim.driver_add(signal, INTERNAL)
        })
        .collect();
    let complements = (1..=caps.pins)
        .map(|n| {
            caps.complementary(n - 1).then(|| {
                let signal = cx.signal(&format!("{name}_CH{n}N"));
                cx.sim.driver_add(signal, INTERNAL)
            })
        })
        .collect();
    let input = |n| match caps.selected_input {
        Some(channel) if channel == n => selected_input_of(name, n),
        _ => input_signal(&format!("{name}_CH{n}")),
    };
    let inputs: Vec<_> = (1..=caps.pins).map(|n| cx.signal(&input(n))).collect();
    let breaks = breaks(caps, name, cx);
    assert_eq!(description.interrupts.len(), caps.interrupts, "{name}'s interrupts");
    let irqs = description.interrupts.clone();
    let requests = requests(caps, name, cx);
    let slave_inputs = slave_inputs(caps, name, &inputs, cx);
    let triggers = [(MMS, trigger_output_of(name)), (MMS2, second_trigger_output_of(name))]
        .into_iter()
        .filter(|&(field, _)| caps.cr2 & field != 0)
        .map(|(field, signal)| {
            let signal = cx.signal(&signal);
            let driver = cx.sim.driver_add(signal, INTERNAL);
            TriggerOutput { field, driver, driven: None, pulsed_at: None }
        })
        .collect();
    let ti_sources = [0, 1, 2, 3].map(|index| source_nets(ti_sources(caps, index), cx));
    let etr = slave_inputs.iter().find_map(slave::Input::external_net);
    let mut etr_sources = source_nets(caps.etr_sources, cx);
    etr_sources.extend(etr.map(|pin| (0, pin)));
    let clear_sources = match caps.clear_input {
        ClearInput::Selected(signals) => {
            signals.iter().filter_map(|signal| cx.signal_of_chip(signal)).collect()
        }
        _ => Vec::new(),
    };
    let pins = Pins {
        outputs,
        complements,
        inputs,
        ti_sources,
        etr_sources,
        breaks,
        slave: slave::Controller::new(slave_inputs, clear_sources),
        triggers,
    };
    let mut regs = Regs::new(caps, description, cx.gate(name), irqs, pins, requests);
    regs.apb = apb;
    let last = description.base + description.size - 1;
    cx.builder.peripheral(
        name,
        description.base,
        last,
        Async::new(regs, behaviour).between_edges(),
    );
}

/// The DMA requests of the timer `name`.
fn requests(caps: &Capabilities, name: &str, cx: &mut Context) -> Vec<Request> {
    let sources = if caps.dma { 1 + caps.pins } else { 0 };
    (0..sources)
        .map(|index| match index {
            0 => ("UP".to_owned(), UDE),
            n => (format!("CH{n}"), ccde(n)),
        })
        .chain(caps.event_requests.iter().map(|&(source, enables)| (source.to_owned(), enables)))
        .map(|(source, enables)| {
            let signal = dmamux::request_of(name, &source);
            let net = cx.signal(&signal);
            Request {
                enables,
                driver: cx.sim.driver_add(net, INTERNAL),
                net,
                acknowledge: cx.signal(&dmamux::acknowledge_of(&signal)),
                ready: cx.signal(&dmamux::ready_of(&signal)),
                seen: Cursor::START,
                raised: false,
                driven: None,
                overrun: false,
            }
        })
        .collect()
}

/// The sources of TIx, by `index` from 0, of a timer with `caps` other than the
/// pin, by the value of TIMx_TISEL or TIMx_OR that selects each.
fn ti_sources(caps: &Capabilities, index: usize) -> &'static [(u32, TiSource)] {
    match caps.tisel {
        Tisel::Sources(inputs) => inputs.get(index).copied().unwrap_or_default(),
        Tisel::Absent | Tisel::Reserved if index == 0 => caps.ti1_rmp,
        Tisel::Absent | Tisel::Reserved => &[],
    }
}

/// The nets of the signals among `sources`, by the value that selects each.
fn source_nets(sources: &[(u32, TiSource)], cx: &mut Context) -> Vec<(u32, NetId)> {
    let nets = sources.iter().filter_map(|&(value, source)| match source {
        TiSource::Signal(name) => Some((value, cx.signal_of_chip(name)?)),
        TiSource::Pin | TiSource::Unmodelled(_) => None,
    });
    nets.collect()
}

/// The inputs of the slave mode controller of the timer `name`, if it has one,
/// whose channels read the signals `inputs`, and the one that clears OCxREF,
/// which a timer without the controller may have too.
fn slave_inputs(
    caps: &Capabilities,
    name: &str,
    inputs: &[NetId],
    cx: &mut Context,
) -> Vec<slave::Input> {
    let clear = match caps.clear_input {
        ClearInput::Signal => Some(clear_input_of(name)),
        ClearInput::Named(signal) => Some(signal.to_owned()),
        ClearInput::Selected(signals) => Some(signals[0].to_owned()),
        _ => None,
    };
    let clear = clear.map(|signal| slave::Input::new(slave::Source::Clear, cx.signal(&signal)));
    if !caps.slave() {
        return clear.into_iter().collect();
    }
    let internal = caps.internal_triggers().enumerate().filter_map(|(index, signal)| {
        Some(slave::Input::new(slave::Source::Internal(index), cx.signal(signal?)))
    });
    let channels = inputs.iter().take(2).enumerate();
    let channels =
        channels.map(|(index, &net)| slave::Input::new(slave::Source::Channel(index), net));
    let mut found: Vec<_> = internal.chain(channels).collect();
    if caps.smcr & ECE != 0 {
        let signal =
            if caps.external_trigger { external_trigger_of(name) } else { format!("{name}_ETR") };
        found.push(slave::Input::new(slave::Source::External, cx.signal(&signal)));
    }
    found.extend(clear);
    found
}

/// The signal of the selected source of ETR of the timer `name`: see
/// [`Capabilities::external_trigger`].
pub fn external_trigger_of(name: &str) -> String {
    format!("{name}_ETR_SRC")
}

/// The signal of the selected source of a channel, from 1, of the timer `name`:
/// see [`Capabilities::selected_input`].
pub fn selected_input_of(name: &str, channel: usize) -> String {
    format!("{name}_CH{channel}_SRC")
}

/// The signal that clears OCxREF of the timer `name`: see
/// [`ClearInput::Signal`].
pub fn clear_input_of(name: &str) -> String {
    format!("{name}_OCREF_CLR")
}

/// The signal of the internal break sources of the timer `name`: see
/// [`Capabilities::internal_break`].
pub fn internal_break_of(name: &str) -> String {
    format!("{name}_BRK_ACTH")
}

/// The signal of OC5 of the timer `name`, one of a [`Generation`] after the
/// first with that channel, which has no pin.
pub fn output_5_of(name: &str) -> String {
    format!("{name}_OC5")
}

/// The signal of the trigger output TRGO of the timer `name`, which one with
/// MMS drives.
pub fn trigger_output_of(name: &str) -> String {
    format!("{name}_TRGO")
}

/// The signal of the second trigger output TRGO2 of the timer `name`, which one
/// with MMS2 drives for the ADC.
pub fn second_trigger_output_of(name: &str) -> String {
    format!("{name}_TRGO2")
}

/// Catch up and drive the pins, again at each tick that does more than count,
/// whenever an interrupt request can change and whenever an input that a
/// channel captures from changes. The counting and the capturing are in
/// [`Regs::catch_up`], which the registers also run before each access.
///
/// All of that is at the edges of the clock. Between them, and in Stop mode,
/// which has none, only a break acts.
async fn behaviour(cx: Cx<Regs>) {
    // What drives the internal break may be reset with the timer, and lets go
    // of it then.
    let mut stands = cx.access(|regs, bus| regs.internal_break_start(bus));
    loop {
        let (wake, clocked, watched) = cx.access(|regs, bus| {
            let now = bus.cycle;
            if stands.is_some_and(|at| now >= at) {
                stands = None;
                regs.look_at_breaks(bus);
            }
            regs.catch_up(bus);
            regs.outputs_drive(bus);
            regs.drive_breaks(bus);
            regs.triggers_drive(bus);
            regs.drive_requests(bus);
            regs.tell_gate(bus);
            regs.captured_clocks_check(bus);
            let wake =
                regs.next_wake(now).into_iter().chain(regs.next_capture(bus)).chain(stands).min();
            (wake, regs.captures_a_clock(bus), regs.watched(bus))
        });
        let changes = watched.into_iter().map(|(net, edges)| match edges {
            true => cx.changed(net),
            false => cx.wave_changed(net),
        });
        // The edges of a clock fall in other cycles once the chip's changes.
        let clock = clocked.then(|| cx.clock_changed());
        let wake = wake.map(|cycle| cx.until(cycle));
        first(iter::once(cx.written()).chain(wake).chain(clock).chain(changes)).await;
        while cx.early() {
            let breaks = cx.access(|regs, bus| {
                regs.breaks_follow(bus);
                regs.breaks.iter().map(|brk| brk.net).collect::<Vec<_>>()
            });
            first(iter::once(cx.edge()).chain(breaks.into_iter().map(|net| cx.changed(net)))).await;
        }
    }
}

/// The signals of the channels, by channel.
struct Pins {
    /// Those on pins, and OC5 (see [`output_5_of`]).
    outputs: Vec<DriverId>,
    /// The complementary outputs, for the channels that have one.
    complements: Vec<Option<DriverId>>,
    /// The inputs, for a timer that captures.
    inputs: Vec<NetId>,
    /// What each TIx can be instead: see [`Regs::ti_sources`].
    ti_sources: [Vec<(u32, NetId)>; 4],
    etr_sources: Vec<(u32, NetId)>,
    breaks: Vec<Break>,
    slave: slave::Controller,
    triggers: Vec<TriggerOutput>,
}

/// A trigger output: TRGO or TRGO2.
#[derive(Clone)]
struct TriggerOutput {
    /// The field of TIMx_CR2 that selects what it carries: MMS or MMS2.
    field: u32,
    driver: DriverId,
    /// What the driver last drove: None before the first time.
    driven: Option<bool>,
    /// The cycle at which the last pulse began, for a selection that gives
    /// pulses.
    pulsed_at: Option<u64>,
}

impl TriggerOutput {
    /// What it carries with TIMx_CR2 at `cr2`: see [`mms`].
    fn mode(&self, cr2: u32) -> u32 {
        if self.field == MMS && cr2 & MMS_3 != 0 {
            return mms::ENCODER_CLOCK;
        }
        (cr2 & self.field) >> self.field.trailing_zeros()
    }
}

/// The index of the MDF's signals among the sources that BKCMPxE enable.
const MODULATOR: usize = 6;

/// Where a break comes from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum BreakSource {
    Bkin,
    Bkin2,
    /// The chip's internal sources.
    Internal,
    /// The one of [`Capabilities::break_signals`] with this index, or the MDF's
    /// for [`MODULATOR`], as a source of the break.
    Comparator(usize),
    /// The same as a source of break 2.
    Comparator2(usize),
}

impl BreakSource {
    /// Whether it requests break 2.
    fn is_second(self) -> bool {
        matches!(self, BreakSource::Bkin2 | BreakSource::Comparator2(_))
    }

    /// The flag of the break that it requests.
    fn flag(self) -> u32 {
        if self.is_second() { B2IF } else { BIF }
    }

    /// The bits of TIMx_BDTR that make its input bidirectional and disarm it.
    fn direction_bits(self) -> (u32, u32) {
        if self.is_second() { (BK2BID, BK2DSRM) } else { (BKBID, BKDSRM) }
    }

    /// How its filter samples, with TIMx_BDTR and TIMx_CR1 at `bdtr` and `cr1`,
    /// and `ck_int` HCLK cycles per timer clock cycle. Without a filter, the
    /// input acts "asynchronously" (section 17.4.20), whatever CKD says. The
    /// internal sources join after the filter (figure 100).
    fn sampling(self, bdtr: u32, cr1: u32, ck_int: u64) -> Sampling {
        let bits = match self {
            BreakSource::Bkin | BreakSource::Comparator(_) => (bdtr & BKF) >> BKF.trailing_zeros(),
            BreakSource::Bkin2 | BreakSource::Comparator2(_) => {
                (bdtr & BK2F) >> BK2F.trailing_zeros()
            }
            BreakSource::Internal => 0,
        };
        if bits == 0 { Sampling::DIRECT } else { Sampling::new(bits, cr1, ck_int) }
    }
}

/// Why to look at a break.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Look {
    /// Its input changed before the edge, or while the clock is stopped.
    Early,
    /// Its input changed, as of the edge.
    Input,
    /// Its setting changed at the edge.
    Setting,
}

/// A break input, and the break it requests.
#[derive(Clone)]
struct Break {
    source: BreakSource,
    net: NetId,
    /// How far the input's changes are seen, as for a channel's input, and
    /// the level after them.
    seen: Cursor,
    level: Level,
    /// The filter of BKF or BK2F.
    filter: Filter,
    /// Whether the break was enabled and requested at the last look.
    enabled: bool,
    active: bool,
    /// The driver of the pin of a break input that can be bidirectional, and
    /// what it drives.
    output: Option<DriverId>,
    driven: Drive,
    /// The cycle from which the pin signals a break, while it does.
    signalled_at: Option<u64>,
}

impl Break {
    fn new(source: BreakSource, net: NetId, output: Option<DriverId>) -> Self {
        let level = Level::Floating;
        Break {
            source,
            net,
            seen: Cursor::START,
            level,
            filter: Filter::new(level),
            enabled: false,
            active: false,
            output,
            driven: Drive::HighZ,
            signalled_at: None,
        }
    }
}

/// A DMA request: the update's, a channel's, or that of the trigger and
/// commutation events.
#[derive(Clone)]
struct Request {
    /// The bits of TIMx_DIER that enable its events.
    enables: u32,
    driver: DriverId,
    net: NetId,
    /// The signal on which the DMA acknowledges it, and how far its changes
    /// are seen. Each change is an acknowledge.
    acknowledge: NetId,
    seen: Cursor,
    /// The signal that is high while a DMA channel waits for it.
    ready: NetId,
    /// Raised by its event, and not acknowledged yet.
    raised: bool,
    /// What the driver last drove: None before the first time.
    driven: Option<bool>,
    /// Its event came again while it was raised, which is still to report
    /// if a DMA channel waits for it.
    overrun: bool,
}

/// What dithering makes ARR from, and its place in the pattern.
#[derive(Clone)]
struct Dither {
    /// The active ARR, with the fraction. [`Channel::ccr_active`] is the same
    /// for a CCRx.
    arr: u32,
    /// The period of [`PATTERN`], from 0.
    period: usize,
}

/// The dead-times.
#[derive(Clone, Default)]
struct DeadTime {
    /// TIMx_DTR2, of the second generation.
    dtr2: u32,
    /// DTG and DTGF as they act, which DTPE has wait for the update event.
    acting: [u32; 2],
    /// The dead-times after a rising and after a falling edge of OCxREF in HCLK
    /// cycles, as of the last drive of the pins.
    cycles: [u64; 2],
}

/// The generator of the pulse on compare.
#[derive(Clone, Default)]
struct PulseGenerator {
    /// TIMx_ECR.
    ecr: u32,
    /// The cycle at which it last started, while its pulse lasts.
    started: Option<u64>,
}

/// A channel, as an output or an input.
#[derive(Clone)]
struct Channel {
    /// The driver of its pin, for a channel on a pin.
    output: Option<DriverId>,
    /// The driver of its complementary output's pin, for a channel with one.
    complement: Option<DriverId>,
    /// The preload register, as firmware reads and writes it. An input
    /// channel captures into it.
    ccr: u32,
    /// The active register, and the value the comparison uses, which differs
    /// with dithering.
    ccr_active: u32,
    ccr_now: u32,
    /// The output reference, OCxREF.
    ocref: bool,
    /// The last result of the comparison: CNT < CCRx counting up, CNT <=
    /// CCRx counting down.
    compare: bool,
    /// Whether CNT equalled CCRx when last compared, for the erratum of the
    /// consecutive compare event (see [`Regs::tick`]).
    matched: bool,
    /// What the pin and the complementary output's pin are driven with.
    driven: Drive,
    driven_n: Drive,
    /// OCxREFC as the pins last saw it, and the cycle at which it took that
    /// level, from which the dead-time counts.
    ref_seen: bool,
    ref_at: u64,
    /// Input capture: the input, whether it was high after the changes seen,
    /// and the active edges the prescaler has counted. The input has a cursor
    /// rather than a time, as a change can reach it at the edge being processed
    /// after the timer saw it.
    line: Line,
    filter: Filter,
    high: bool,
    events: u32,
    /// For CAPOV and CAPLVL.
    overflow: Overflow,
    level: bool,
}

impl Channel {
    /// A channel as after a reset, with the drivers of its outputs.
    fn new(output: Option<DriverId>, complement: Option<DriverId>) -> Self {
        Channel {
            output,
            complement,
            ccr: 0,
            ccr_active: 0,
            ccr_now: 0,
            ocref: false,
            compare: false,
            // CNT and CCRx reset to 0.
            matched: true,
            driven: Drive::HighZ,
            driven_n: Drive::HighZ,
            ref_seen: false,
            ref_at: 0,
            line: Line::new(&[]),
            filter: Filter::new(Level::Low),
            high: false,
            events: 0,
            overflow: Overflow::None,
            level: false,
        }
    }
}

/// The flags of TIMx_SR that request the interrupt, each at the bit of its
/// enable in TIMx_DIER: UIF, CC1IF to CC4IF, COMIF, TIF and BIF. A timer
/// without a flag refuses its enable.
const INTERRUPT_FLAGS: u32 = 0xFF | DIRF | TERRF;

/// The flags that TIM1 requests its capture/compare interrupt with rather
/// than the other (RM0490 rev 6 table 56).
const CC_FLAGS: u32 = 0b1_1110;

/// The registers, the counter and the channels.
#[derive(Clone)]
pub struct Regs {
    caps: &'static Capabilities,
    /// The APB whose PCLK clocks the timer.
    apb: Apb,
    base: u32,
    names: Names,
    gate: Gate,
    /// The interrupt lines: one, or for TIM1 BRK_UP_TRG_COM and CC.
    irqs: Vec<u32>,
    channels: Vec<Channel>,
    /// The signals TI1 to TI4 that the channels capture from, for a timer
    /// that captures.
    inputs: Vec<NetId>,
    /// The signals inside the chip that each TIx can be in place of its pin, by
    /// the value of TIMx_TISEL or TIMx_OR that selects each.
    ti_sources: [Vec<(u32, NetId)>; 4],
    /// The signals that ETR can be, by the value of ETRSEL in TIMx_AF1 that
    /// selects each: 0 is the pin.
    etr_sources: Vec<(u32, NetId)>,
    /// The DMA requests of a timer with DMA.
    requests: Vec<Request>,
    /// The request the DMA acknowledged last, by index, which a burst
    /// raises again for its next item.
    acknowledged: Option<usize>,
    /// TIMx_DCR, the index of the burst's next item, and whether the DMA
    /// moved it there.
    dcr: u32,
    burst: u32,
    burst_by_dma: bool,
    /// TIMx_CR1 but for DIR, which is [`Regs::down`].
    cr1: u32,
    cr2: u32,
    /// TIMx_SMCR as it acts. [`slave::Controller`] has it as it was written.
    smcr: u32,
    slave: slave::Controller,
    dier: u32,
    sr: u32,
    /// TIMx_CCMRx and TIMx_CCER as they act.
    ccmr: [u32; 3],
    ccer: u32,
    /// The same as firmware reads and writes them, from which the preloaded
    /// bits come to act at a commutation event with CCPC set.
    ccmr_preload: [u32; 3],
    ccer_preload: u32,
    tisel: u32,
    /// TIMx_BDTR, TIMx_RCR, TIMx_AF1 and TIM1_AF2, for a timer that has
    /// them.
    bdtr: u32,
    rcr: u32,
    af1: u32,
    af2: u32,
    /// TIMx_OR1 or TIMx_OR, on a timer with one.
    or1: u32,
    /// GC5C1 to GC5C3 of TIM1_CCR5, as firmware reads and writes them and as
    /// they act.
    grouped: u32,
    grouped_now: u32,
    /// The repetition counter, REP_CNT, which counts the overflows down to
    /// the next update event.
    repetitions: u32,
    /// Whether TIMx_BDTR was written since the reset, which freezes LOCK.
    lock_frozen: bool,
    off: Off,
    /// The cycle from which a read of TIMx_BDTR shows the last write.
    bdtr_settled: u64,
    /// The break inputs, by break.
    breaks: Vec<Break>,
    /// The [`BREAK_BITS`] as they act until `breaks_at`, the cycle at
    /// which the last write of them takes effect, and whether that write
    /// is still to take effect.
    breaks_before: u32,
    breaks_at: u64,
    breaks_pending: bool,
    cnt: u32,
    /// Whether the counter counts down.
    down: bool,
    /// The preload registers, as firmware reads and writes them.
    psc: u32,
    arr: u32,
    /// The active registers, which the counter uses.
    psc_now: u32,
    arr_now: u32,
    dither: Dither,
    /// The cycle at which each flag of TIMx_SR was set, by bit.
    raised_at: [u64; 24],
    /// HCLK cycles per CK_PSC cycle, from the clock tree when CEN is set.
    /// The clock tree keeps it while CEN is.
    ck_psc: u64,
    /// Whether the clock tree keeps the timer's clock for it, as CEN was at the
    /// last [`Regs::clock_hold`].
    held: bool,
    /// What the clock tree was last told: see [`Regs::tell_gate`].
    told: Hold,
    /// The cycle of the counter's next tick while it runs.
    next_tick: Option<u64>,
    /// CK_PSC cycles the prescaler had counted when the counter stopped, or has
    /// counted of an external clock.
    prescaled: u64,
    /// Whether a trigger has started a pulse in the retriggerable one-pulse
    /// modes, which the next update event ends.
    pulsing: bool,
    dead_time: DeadTime,
    /// How much longer than the dead-time the outputs are inactive before their
    /// idle levels, in HCLK cycles.
    resynchronisation: u64,
    /// TRGO and TRGO2, for a timer with MMS and MMS2, and how many cycles their
    /// pulses last.
    triggers: Vec<TriggerOutput>,
    pulse: u64,
    generator: PulseGenerator,
    /// The OCxREFC as the trigger outputs last saw them, by channel.
    refs_seen: [bool; 6],
    /// The channels that have captured since [`Regs::captures_check`] last
    /// looked, one bit each from bit 1.
    captured: u32,
    /// Why one of them has no known result: see [`Regs::capture_value`].
    capture_refused: Option<&'static str>,
}

/// What a channel reads its input for, in findings.
const CAPTURE: &str = "a timer's input capture";

/// What a timer on SYSCLK runs into with a slow PCLK.
const TOO_SLOW_A_PCLK: &str = "a TIM16 or TIM17 that SYSCLK clocks, with PCLK below a quarter of \
                               SYSCLK (ES0418 rev 6 section 2.8.6)";

/// The level that the outputs have, or go to, while MOE is clear.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Off {
    /// The idle level, since the reset.
    Idle,
    /// The idle level, a dead-time after MOE fell or break 1 came at this
    /// cycle.
    IdleFrom(u64),
    /// The inactive level, by break 2.
    Inactive,
    /// One that the manuals disagree on, after software cleared MOE with AOE
    /// set. [`Regs::check_idle`] refuses settings that it matters for.
    Disputed,
}

/// What a bidirectional break input of the G0 runs into.
const MISIDLED_BREAK: &str = "a timer break (TIMx_BDTR BKE) with a complementary pair of which one \
                              output idles active and the other inactive (OISx, OISxN, CCxP, CCxNP)";
const MISSED_BREAK: &str = "a bidirectional break shorter than two timer clock cycles, or by \
                            software, which the break input does not signal (ES0418 rev 6 section \
                            2.8.4)";

/// Refuse a `value` that sets a bit outside `bits`, as `what`.
fn reserved(value: u32, bits: u32, what: &'static str) -> Result<(), PeripheralFault> {
    if value & !bits != 0 { Err(PeripheralFault::Unmodelled { what }) } else { Ok(()) }
}

/// Refuse a `value` of a field that selects a TIx from its pin, 0, and
/// `sources` if it is not one of them, as `reserved`, or has no model. Of the
/// signals, those with one of `nets` are on the chip.
fn source_check(
    value: u32,
    sources: &[(u32, TiSource)],
    nets: &[(u32, NetId)],
    reserved: &'static str,
) -> Result<(), PeripheralFault> {
    match sources.iter().find(|&&(source, _)| source == value) {
        Some((_, TiSource::Signal(_))) if nets.iter().all(|&(source, _)| source != value) => {
            Err(PeripheralFault::Unmodelled { what: reserved })
        }
        Some((_, TiSource::Signal(_) | TiSource::Pin)) => Ok(()),
        Some(&(_, TiSource::Unmodelled(what))) => Err(PeripheralFault::Unmodelled { what }),
        None if value == 0 => Ok(()),
        None => Err(PeripheralFault::Unmodelled { what: reserved }),
    }
}

impl Regs {
    fn new(
        caps: &'static Capabilities,
        description: &PeripheralDescription,
        gate: Gate,
        irqs: Vec<u32>,
        pins: Pins,
        requests: Vec<Request>,
    ) -> Self {
        let Pins { outputs, complements, inputs, ti_sources, etr_sources, breaks, slave, triggers } =
            pins;
        let channels = (0..caps.channels)
            .map(|index| {
                let complement = complements.get(index).copied().flatten();
                Channel::new(outputs.get(index).copied(), complement)
            })
            .collect();
        Regs {
            caps,
            apb: Apb::One,
            base: description.base,
            names: Names::new(description),
            gate,
            irqs,
            channels,
            inputs,
            ti_sources,
            etr_sources,
            requests,
            acknowledged: None,
            burst_by_dma: false,
            dcr: 0,
            burst: 0,
            cr1: 0,
            cr2: 0,
            smcr: 0,
            slave,
            dier: 0,
            sr: 0,
            ccmr: [0; 3],
            ccer: 0,
            ccmr_preload: [0; 3],
            ccer_preload: 0,
            tisel: 0,
            bdtr: 0,
            rcr: 0,
            af1: if caps.break_inputs > 0 { BKINE } else { 0 },
            af2: if caps.break_inputs > 1 { BK2INE } else { 0 },
            or1: 0,
            grouped: 0,
            grouped_now: 0,
            repetitions: 0,
            lock_frozen: false,
            off: Off::Idle,
            bdtr_settled: 0,
            breaks,
            breaks_before: 0,
            breaks_at: 0,
            breaks_pending: false,
            cnt: 0,
            down: false,
            psc: 0,
            arr: caps.reload,
            psc_now: 0,
            arr_now: caps.reload,
            dither: Dither { arr: caps.reload, period: 0 },
            raised_at: [0; 24],
            ck_psc: 1,
            held: false,
            told: Hold::Idle,
            next_tick: None,
            prescaled: 0,
            pulsing: false,
            dead_time: DeadTime::default(),
            resynchronisation: 0,
            triggers,
            pulse: 1,
            generator: PulseGenerator::default(),
            refs_seen: [false; 6],
            captured: 0,
            capture_refused: None,
        }
    }

    fn centre(&self) -> bool {
        self.cr1 & CMS != 0
    }

    fn running(&self) -> bool {
        self.cr1 & CEN != 0
    }

    /// The OCxM of channel `index`, from 0.
    fn mode(&self, index: usize) -> u32 {
        mode_of(self.ccmr, index)
    }

    /// The CCxS of channel `index`, from 0: 00 for an output, else the input
    /// it captures.
    fn selection(&self, index: usize) -> u32 {
        self.ccmr[index / 2] >> ccmr_shift(index + 1) & CC1S
    }

    fn is_input(&self, index: usize) -> bool {
        self.selection(index) != 0
    }

    /// The channels that are outputs.
    fn outputs(&self) -> Vec<usize> {
        (0..self.channels.len()).filter(|&index| !self.is_input(index)).collect()
    }

    /// For the modes in which OCxREF is that of a PWM mode, whether it is
    /// mode 2's.
    fn pwm2(&self, index: usize) -> Option<bool> {
        pwm2_of(self.mode(index))
    }

    /// OCxREFC of channel `index`, from 0: what its OCxREF and those of other
    /// channels make (figure 87, sections 17.3.12 to 17.3.14 and 17.4.8).
    fn combined_reference(&self, index: usize) -> bool {
        let own = self.channels[index].ocref;
        let neighbour = self.channels.get(index ^ 1).is_some_and(|channel| channel.ocref);
        let reference = match self.mode(index) {
            _ if self.is_input(index) => own,
            mode::COMBINED_1 => own || neighbour,
            mode::COMBINED_2 => own && neighbour,
            mode::ASYMMETRIC_1 | mode::ASYMMETRIC_2 if self.down => neighbour,
            _ => own,
        };
        let grouped = index < 3 && self.grouped_now & GC5C1 << index != 0;
        reference && (!grouped || self.channels[4].ocref)
    }

    /// HCLK cycles per counter tick.
    fn period(&self) -> u64 {
        self.ck_psc * (u64::from(self.psc_now) + 1)
    }

    /// Set the flag at `bit` of TIMx_SR.
    fn raise(&mut self, bit: u32, cycle: u64) {
        if self.sr & bit == 0 {
            // A flag that is set already goes on requesting the interrupt.
            self.raised_at[bit.trailing_zeros() as usize] = cycle;
        }
        self.sr |= bit;
        if bit == ccif(1) {
            self.pulse_trigger(mms::COMPARE_PULSE, cycle);
        }
        // Sections 17.4.2, 18.4.2 and 20.6.2: with CCDS, "CCx DMA requests
        // sent when update event occurs" rather than at the CCx event.
        let on_update = self.cr2 & CCDS != 0;
        let channels = (1..=4).filter(|&n| bit == if on_update { UIF } else { ccif(n) });
        let others = [(UIF, UDE), (TIF, TDE), (COMIF, COMDE)];
        let others = others.into_iter().filter(|&(flag, _)| flag == bit).map(|(_, enable)| enable);
        self.dma_events(channels.map(ccde).chain(others).fold(0, |bits, enable| bits | enable));
    }

    /// The events whose DMA requests `enables`, bits of TIMx_DIER, enable:
    /// raise each request that TIMx_DIER does enable, or note an overrun if it
    /// is raised already.
    fn dma_events(&mut self, enables: u32) {
        let enabled = self.dier & enables;
        for request in self.requests.iter_mut().filter(|request| request.enables & enabled != 0) {
            if request.raised {
                request.overrun = true;
            }
            request.raised = true;
        }
    }

    /// Take the DMA's acknowledges that reached the timer at or before the
    /// cycle being processed: each releases its request (RM0490 rev 6 section
    /// 11.4.3).
    fn acknowledges_follow(&mut self, cx: &BusCx) {
        let now = cx.time();
        for (index, request) in self.requests.iter_mut().enumerate() {
            if cx.nets.changes_since(request.acknowledge, &mut request.seen, now).next().is_some() {
                request.raised = false;
                self.acknowledged = Some(index);
            }
        }
    }

    /// Drive the DMA requests whose level changed, and report the overruns.
    fn drive_requests(&mut self, cx: &mut BusCx) {
        for request in &mut self.requests {
            let level = request.raised && self.dier & request.enables != 0;
            if request.driven != Some(level) {
                request.driven = Some(level);
                cx.drive(request.driver, if level { Drive::High } else { Drive::Low });
            }
            // An event that no channel waits for is lost by design, as after
            // the last item of a block.
            let waited = cx.nets.level(request.ready) == Level::High;
            if std::mem::take(&mut request.overrun) && waited {
                cx.report(Finding::overrun(request.net, cx.time(), "a timer's DMA request"));
            }
        }
    }

    // ---- the trigger outputs ----

    /// The timer's domain's cycles per cycle of the timer clock: see
    /// [`Clocks::timer_divider`](crate::clocks::Clocks::timer_divider).
    ///
    /// A timer on SYSCLK or PLLQCLK counts each cycle of its domain, which
    /// runs at that clock.
    fn timer_clock(&self, cx: &BusCx) -> u64 {
        let shared = cx.shared::<Shared>();
        if shared.gates.on_own_clock(self.gate) {
            return 1;
        }
        shared.clocks.timer_divider(self.apb)
    }

    /// The event of `mode` at `cycle`: a pulse on each trigger output whose
    /// field selects it.
    fn pulse_trigger(&mut self, mode: u32, cycle: u64) {
        for trigger in &mut self.triggers {
            if trigger.mode(self.cr2) == mode {
                trigger.pulsed_at = Some(cycle);
            }
        }
    }

    /// The cycles at which the last pulses of the trigger outputs end.
    fn pulse_ends(&self) -> impl Iterator<Item = u64> + '_ {
        self.triggers.iter().filter_map(|trigger| Some(trigger.pulsed_at? + self.pulse))
    }

    /// Drive the trigger outputs whose level changed.
    fn triggers_drive(&mut self, cx: &mut BusCx) {
        if self.triggers.is_empty() {
            return;
        }
        self.pulse = self.timer_clock(cx);
        let counting = self.counting();
        let mut refs = [false; 6];
        for (index, seen) in refs[..self.channels.len()].iter_mut().enumerate() {
            *seen = self.combined_reference(index);
        }
        let before = std::mem::replace(&mut self.refs_seen, refs);
        for trigger in &mut self.triggers {
            let mode = trigger.mode(self.cr2);
            if (mms::EDGES..mms::ENCODER_CLOCK).contains(&mode) {
                let (rising, falling) = mms::PULSES[(mode - mms::EDGES) as usize];
                let to =
                    |high: bool| move |&n: &usize| refs[n - 1] == high && before[n - 1] != high;
                if rising.iter().any(to(true)) || falling.iter().any(to(false)) {
                    trigger.pulsed_at = Some(cx.cycle);
                }
            }
            let level = match mode {
                mms::ENABLE => counting,
                mms::OC1REF..mms::EDGES => refs[(mode - mms::OC1REF) as usize],
                _ => trigger.pulsed_at.is_some_and(|at| cx.cycle < at + self.pulse),
            };
            if trigger.driven != Some(level) {
                trigger.driven = Some(level);
                cx.drive(trigger.driver, if level { Drive::High } else { Drive::Low });
            }
        }
    }

    // ---- counting ----

    /// Catch up with every change of the inputs and every tick at or before
    /// the cycle being processed.
    pub fn catch_up(&mut self, cx: &mut BusCx) {
        self.acknowledges_follow(cx);
        self.inputs_follow(cx);
        self.captures_check(cx);
        self.sync(cx.cycle);
        self.sms_take(cx);
        self.clock_hold(cx);
    }

    /// Refuse a capture of a channel that triggers the ADC, as no document says
    /// whether that starts a conversion, and one whose result no document
    /// gives.
    fn captures_check(&mut self, cx: &mut BusCx) {
        if let Some(what) = self.capture_refused.take() {
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        let captured = std::mem::take(&mut self.captured);
        if captured == 0 {
            return;
        }
        let mut triggers = cx.shared::<Shared>().adc_channels.iter().flatten();
        if triggers.any(|&(base, channel)| base == self.base && captured >> channel & 1 != 0) {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a capture of a timer's channel that is the ADC's trigger",
            });
        }
    }

    /// Catch up with every tick at or before `cycle`.
    pub fn sync(&mut self, cycle: u64) {
        while let Some(next) = self.next_tick
            && next <= cycle
        {
            let period = self.period();
            let available = (cycle - next) / period + 1;
            let quiet = self.ticks_to_event() - 1;
            if quiet >= available {
                self.count(available as u32);
                self.next_tick = Some(next + available * period);
                break;
            }
            self.count(quiet as u32);
            let at = next + quiet * period;
            self.tick(at);
            // One-pulse mode may have stopped the counter.
            self.next_tick = self.running().then(|| at + self.period());
        }
        self.pulse_generator_follow(cycle);
    }

    /// Ticks that only count, `ticks` of them.
    fn count(&mut self, ticks: u32) {
        if self.down {
            self.cnt -= ticks;
        } else {
            self.cnt += ticks;
        }
        if ticks > 0 {
            self.matches_track();
        }
    }

    /// The number of ticks up to and including the next one that does more
    /// than count: the overflow or underflow, a turn, or one that makes CNT
    /// equal a CCRx.
    fn ticks_to_event(&self) -> u64 {
        // In u64, as the distance to the overflow of a 32-bit counter can be
        // 2^32 ticks.
        let (cnt, arr) = (u64::from(self.cnt), u64::from(self.arr_now));
        let wrap = match (self.centre(), self.down) {
            (false, false) => arr - cnt + 1,
            (false, true) => cnt + 1,
            (true, false) => arr - cnt,
            (true, true) => cnt,
        };
        debug_assert!(wrap > 0, "the counter steps before it turns");
        let outputs = self.channels.iter().enumerate().filter(|&(index, _)| !self.is_input(index));
        let compare = outputs.filter_map(|(_, channel)| {
            let ccr = u64::from(channel.ccr_now);
            if self.down {
                (ccr < cnt).then(|| cnt - ccr)
            } else {
                (ccr > cnt && ccr <= arr).then(|| ccr - cnt)
            }
        });
        compare.fold(wrap, u64::min)
    }

    /// Note whether CNT equals each CCRx, after ticks that raise no compare
    /// event or a change that cannot.
    fn matches_track(&mut self) {
        for channel in &mut self.channels {
            channel.matched = self.cnt == channel.ccr_now;
        }
    }

    /// One tick of the counter, at `cycle`.
    ///
    /// ES0568 rev 4 section 2.6.2 and ES0418 rev 6 section 2.8.2: of two
    /// matches at consecutive ticks, the second, the compare event that sets
    /// CCxIF and acts on OCxREF in the output compare modes, is missed when
    /// CCRx changes from ARR to 0 in edge-aligned mode, from ARR - 1 to ARR
    /// at the crest, or from 1 to 0 at the valley, in centre-aligned mode.
    ///
    /// On the G071's revision B, the compare event is the moment CNT comes to
    /// equal CCRx, whatever changed (see [`Regs::rematch`]). An update event
    /// that moves CCRx with the counter, from its preload, leaves them equal
    /// across the tick, and the second match is missed, flag and output alike.
    /// So it is in every case where that happens: counting down in
    /// edge-aligned mode, from 0 to ARR, which the errata do not name, and
    /// with TIMx_RCR other than 0, at the turns that make an update. CCRx
    /// written by software between the two ticks stops matching for a while,
    /// and the second match is not missed. The C0's erratum names the same
    /// cases, as does the F4's, ES0287 rev 6 section 2.6.3, and the model takes
    /// their comparators to work alike.
    fn tick(&mut self, cycle: u64) {
        self.pulse_generator_follow(cycle);
        let centre = self.centre();
        let counting_down = self.down;
        // The overflow or the underflow.
        let wrapped = match (centre, counting_down) {
            (false, false) => {
                let wrapped = self.cnt == self.arr_now;
                self.cnt = if wrapped { 0 } else { self.cnt + 1 };
                wrapped
            }
            (false, true) => {
                let wrapped = self.cnt == 0;
                self.cnt = self.cnt.wrapping_sub(1);
                wrapped
            }
            (true, false) => {
                self.cnt += 1;
                self.down = self.cnt == self.arr_now;
                self.down
            }
            (true, true) => {
                self.cnt -= 1;
                self.down = self.cnt != 0;
                !self.down
            }
        };
        if wrapped && self.caps.cr1 & CAPOV != 0 {
            self.overflow_note(!centre && !counting_down);
        }
        if wrapped && self.repeated() && self.cr1 & UDIS == 0 {
            self.update();
            self.slave.sms_due = true;
            self.pulse_trigger(mms::UPDATE, cycle);
            self.raise(UIF, cycle);
        }
        if wrapped && self.cr1 & DITHEN != 0 {
            self.dither_step();
        }
        if wrapped && !centre && counting_down {
            // Section 18.3.2: "the auto-reload is updated before the counter
            // is reloaded".
            self.cnt = self.arr_now;
        }
        // Section 18.4.1: CMS chooses the direction in which a match sets
        // the flag. Where the counter turns, figure 148 shows the flag for
        // every CMS.
        let flags = wrapped || self.flags_counting(counting_down);
        // Section 18.4.5: with CCRx above ARR the flag goes high "on the
        // counter overflow (in up-counting and up/down-counting modes) or
        // underflow (in down-counting mode)".
        let past_arr = wrapped && !(centre && counting_down);
        for index in 0..self.channels.len() {
            let ccr = self.channels[index].ccr_now;
            let matched = self.cnt == ccr;
            let missed = self.caps.misses_matches && matched && self.channels[index].matched;
            self.channels[index].matched = matched;
            if missed || self.is_input(index) {
                continue;
            }
            if flags && (matched || (past_arr && ccr > self.arr_now)) {
                self.raise(ccif(index + 1), cycle);
            }
            if matched {
                self.act_on_match(index, cycle);
            }
        }
        if past_arr {
            self.full_outputs_enable();
        }
        self.compare();
    }

    /// Whether a match counting down, or else up, sets CCxIF: always in
    /// edge-aligned mode, and in the direction that CMS chooses in
    /// centre-aligned mode (section 18.4.1).
    fn flags_counting(&self, down: bool) -> bool {
        match self.cr1 & CMS {
            cms::CENTRE_1 => down,
            cms::CENTRE_2 => !down,
            _ => true,
        }
    }

    /// What a compare event on output channel `index` at `cycle` does to
    /// OCxREF in the output compare modes (section 18.4.7).
    fn act_on_match(&mut self, index: usize, cycle: u64) {
        let mode = self.mode(index);
        if mode == mode::PULSE_ON_COMPARE {
            self.generator.started = Some(cycle);
            self.channels[index].ocref = true;
        }
        let channel = &mut self.channels[index];
        match mode {
            mode::ACTIVE_ON_MATCH => channel.ocref = true,
            mode::INACTIVE_ON_MATCH => channel.ocref = false,
            mode::TOGGLE => channel.ocref = !channel.ocref,
            _ => {}
        }
    }

    // ---- the pulse on compare ----

    /// The cycle at which the pulse under way ends, which a match on either
    /// channel makes later: "tPW = PW\[7:0\] x tPWG where tPWG =
    /// (2(PWPRSC\[2:0\])) x ttim_ker_ck" (RM0456 rev 7 section 54.3.24).
    // TODO: measure on hardware how long after the match the pulse starts, and
    // whether the prescaler runs freely, which would shorten it (the model: at
    // the match, and with a prescaler that starts with it).
    fn pulse_generator_end(&self) -> Option<u64> {
        let units =
            u64::from((self.generator.ecr & PW) >> 16) << ((self.generator.ecr & PWPRSC) >> 24);
        self.generator.started.map(|start| start + units * self.pulse)
    }

    /// End the pulse of the generator if it is over at `cycle`: it resets
    /// OCxREF of both channels, as figure 566 has it.
    fn pulse_generator_follow(&mut self, cycle: u64) {
        if self.pulse_generator_end().is_none_or(|end| end > cycle) {
            return;
        }
        self.generator.started = None;
        for index in self.outputs() {
            if self.mode(index) == mode::PULSE_ON_COMPARE {
                self.channels[index].ocref = false;
            }
        }
    }

    /// Take a write of TIMx_ECR (RM0456 rev 7 sections 54.6.25 and 55.5.19).
    fn ecr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        reserved(value, PW | PWPRSC, "a reserved bit of TIMx_ECR")?;
        if self.generator.started.is_some() && value != self.generator.ecr {
            // The manual does not say what becomes of the pulse.
            return Err(PeripheralFault::Unmodelled {
                what: "changing the width of a timer's pulse on compare (TIMx_ECR) during a pulse",
            });
        }
        self.generator.ecr = value;
        Ok(())
    }

    /// Compare CNT with each CCRx after a change other than a tick, at
    /// `cycle`. On a timer whose comparator signals the moment they come to
    /// be equal, an output channel whose CCRx CNT now equals, and did not,
    /// has its compare event.
    ///
    /// Measured on the G071's revision B: writing CCRx or CNT equal to the
    /// other, or UG bringing CNT to CCRx, sets CCxIF and toggles OCxREF in
    /// toggle mode, with the counter running or not. Writing the value that
    /// already matches does nothing. An STM32F411RET6 does so for a write of
    /// CNT, and for one of CCRx with the counter stopped.
    // TODO: measure on hardware: an STM32F411RET6 took no compare event from
    // CCR1 written equal to CNT with the counter running at PSC 999, where the
    // model has one, as the G071 does.
    fn rematch(&mut self, cycle: u64) {
        for index in 0..self.channels.len() {
            let matched = self.cnt == self.channels[index].ccr_now;
            let rose = matched && !self.channels[index].matched;
            self.channels[index].matched = matched;
            if !self.caps.misses_matches || !rose || self.is_input(index) {
                continue;
            }
            if self.flags_counting(self.down) {
                self.raise(ccif(index + 1), cycle);
            }
            self.act_on_match(index, cycle);
        }
    }

    /// Whether an overflow is the one the repetition counter waits for,
    /// which reloads it, or else counts it down (section 20.4.3). Without a
    /// repetition counter, every overflow is.
    fn repeated(&mut self) -> bool {
        if self.repetitions == 0 {
            self.repetitions = self.rcr;
            true
        } else {
            self.repetitions -= 1;
            false
        }
    }

    /// An update event: the active registers take the preload values.
    /// Without preload, ARR and CCRx already hold them. With AOE set and no
    /// break requested, MOE is set (section 20.6.14). With OPM set, the counter
    /// stops.
    fn update(&mut self) {
        (self.psc_now, self.dither.arr) = (self.psc, self.arr);
        self.dead_time_take();
        self.grouped_now = self.grouped;
        self.pulsing = false;
        for channel in &mut self.channels {
            channel.ccr_active = channel.ccr;
        }
        self.dither_follow();
        // Section 20.6.14: AOE sets MOE "if the break input is not be
        // active".
        if self.bdtr & AOE != 0 && !self.breaking() && !self.holds_restart() {
            self.bdtr |= MOE;
        }
        if self.cr1 & OPM != 0 {
            self.cr1 &= !CEN;
        }
    }

    // ---- dithering ----

    /// What `raw`, an active ARR or CCRx, is in this period, with TIMx_CR1 at
    /// `cr1`: with dithering, "the four LSBs are coding for the enhanced
    /// resolution part (fractional part)", which adds "or not one timer clock
    /// period" as [`PATTERN`] has it (RM0456 rev 7 section 54.3.13).
    fn dithered(&self, raw: u32, cr1: u32) -> u32 {
        if cr1 & DITHEN == 0 {
            return raw;
        }
        let period = if cr1 & CMS != 0 {
            self.dither.period & !1 | usize::from(self.down)
        } else {
            self.dither.period
        };
        (raw >> 4) + u32::from(raw & 0xF >= PATTERN[period])
    }

    /// Have the active ARR and CCRx act as this period has them.
    fn dither_follow(&mut self) {
        self.arr_now = self.dithered(self.dither.arr, self.cr1);
        for index in 0..self.channels.len() {
            let ccr = self.dithered(self.channels[index].ccr_active, self.cr1);
            self.channels[index].ccr_now = ccr;
        }
    }

    /// The counter has wrapped or turned: go on to the next period of the
    /// pattern.
    fn dither_step(&mut self) {
        self.dither.period = match (self.centre(), self.down) {
            (false, _) => self.dither.period + 1,
            (true, true) => self.dither.period,
            (true, false) => (self.dither.period & !1) + 2,
        } % PATTERN.len();
        self.dither_follow();
    }

    /// Refuse `value` for TIMx_ARR or a TIMx_CCRx where the timer has no such
    /// value with TIMx_CR1 at `cr1`. `what` is the fault of the bits that only
    /// dithering uses.
    fn dither_range_check(
        &self,
        value: u32,
        cr1: u32,
        what: &'static str,
    ) -> Result<(), PeripheralFault> {
        let short = self.caps.counter <= 0xFFFF;
        let dithers = self.caps.generation == Generation::Second;
        if cr1 & DITHEN == 0 {
            if dithers && short && value & DITHERED != 0 {
                return Err(PeripheralFault::Unmodelled { what });
            }
        } else if value > if short { 0xF_FFEF } else { 0xFFFF_FFEF } {
            // Section 54.3.13: "The maximum TIMx_ARR and TIMxCCRy values are
            // limited to 0xFFFEF in dithering mode", and section 55.4.10 for 32
            // bits.
            return Err(PeripheralFault::Unmodelled {
                what: "a TIMx_ARR or TIMx_CCRx above the limit of dithering",
            });
        }
        Ok(())
    }

    /// Refuse the TIMx_ARR `arr` with TIMx_CR1 at `cr1` if it blocks the
    /// counter, or if the manual does not say what dithering does with it.
    pub(super) fn reload_check(&self, arr: u32, cr1: u32) -> Result<(), PeripheralFault> {
        self.dither_range_check(arr, cr1, DITHERED_ARR)?;
        let dithers = cr1 & DITHEN != 0;
        if arr >> if dithers { 4 } else { 0 } == 0 {
            // Section 18.4.15: "The counter is blocked while the
            // auto-reload value is null."
            return Err(PeripheralFault::Unmodelled {
                what: "a timer auto-reload value of 0, which blocks the counter",
            });
        }
        if dithers && cr1 & CMS != 0 && arr & 0xF != 0 {
            // Table 546 has the pattern "in center-aligned PWM mode" for CCRx
            // alone.
            return Err(PeripheralFault::Unmodelled {
                what: "a dithered TIMx_ARR in centre-aligned mode",
            });
        }
        Ok(())
    }

    /// Whether DITHEN can become as `cr1`, a value for TIMx_CR1, has it.
    fn dithen_check(&self, cr1: u32) -> Result<(), PeripheralFault> {
        let dithers = cr1 & DITHEN != 0;
        if (cr1 ^ self.cr1) & DITHEN == 0 {
            return Ok(());
        }
        let what = if self.running() {
            // Section 54.6.1: "The DITHEN bit can only be modified when CEN bit
            // is reset."
            "changing TIMx_CR1 DITHEN while the counter runs"
        } else if !dithers && self.cr1 & ARPE != 0 {
            // Section 54.3.13: "CEN and ARPE bits must be reset" first.
            "clearing TIMx_CR1 DITHEN while ARPE is set"
        } else {
            for channel in &self.channels {
                for ccr in [channel.ccr, channel.ccr_active] {
                    self.dither_range_check(ccr, cr1, DITHERED_CCR)?;
                }
            }
            if dithers {
                // TIM2's TIMx_ARR resets to a value above the limit, which
                // matters once the counter starts.
                return Ok(());
            }
            return self.dither_range_check(self.arr, cr1, DITHERED_ARR);
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Refuse what the manual does not describe dithering with: a counter that
    /// restarts or turns otherwise than at the end of a period, and the
    /// retriggerable one-pulse modes, whose CCRx are 0 or at ARR.
    fn dither_check(&self, cr1: u32, smcr: u32, ccmr: [u32; 3]) -> Result<(), PeripheralFault> {
        if cr1 & DITHEN == 0 {
            return Ok(());
        }
        let retriggerable = |index: usize| {
            let output = ccmr[index / 2] & ccmr_bit(index + 1, CC1S) == 0;
            let mode = mode_of(ccmr, index);
            output && matches!(mode, mode::RETRIGGERABLE_1 | mode::RETRIGGERABLE_2)
        };
        let what = if slave::restarts(smcr) {
            "a timer's dithering with a slave mode that resets the counter or an encoder mode"
        } else if (0..self.channels.len()).any(retriggerable) {
            "a timer's dithering with a retriggerable one-pulse mode"
        } else {
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Compare CNT with each CCRx again, which in PWM mode moves OCxREF when
    /// the result changes.
    fn compare(&mut self) {
        for index in self.outputs() {
            if let Some(level) = self.retriggered(index) {
                self.channels[index].ocref = level;
            }
            if self.mode(index) == mode::DIRECTION {
                self.channels[index].ocref = self.down;
            }
            let pwm2 = self.pwm2(index);
            let (cnt, down) = (self.cnt, self.down);
            let channel = &mut self.channels[index];
            let compare = if down { cnt <= channel.ccr_now } else { cnt < channel.ccr_now };
            if compare != channel.compare {
                channel.compare = compare;
                if let Some(pwm2) = pwm2 {
                    channel.ocref = compare != pwm2;
                }
            }
        }
        self.outputs_clear();
    }

    // ---- input capture ----

    /// The channels that capture from a TIx: inputs with CCxE set.
    fn capturing(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.channels.len())
            .filter(|&index| self.ti_of(index).is_some() && self.ccer & cce(index + 1) != 0)
    }

    /// The TIx that channel `index` captures from, by index from 0: its own
    /// with CCxS = 01, its neighbour's with 10 (section 18.4.7), and none from
    /// TRC.
    fn ti_of(&self, index: usize) -> Option<usize> {
        match self.selection(index) {
            0b01 => Some(index),
            0b10 => Some(index ^ 1),
            _ => None,
        }
    }

    /// TIx, by `index` from 0, as TI1S has it.
    fn line_of(&self, index: usize) -> Line {
        if index == 0 && self.cr2 & TI1S != 0 {
            let inputs = (0..self.inputs.len().min(3)).map(|index| self.input_of(index));
            return Line::new(&inputs.collect::<Vec<_>>());
        }
        Line::new(&[self.input_of(index)])
    }

    /// The net of TIx, by `index` from 0: its pin, or the source that is
    /// selected instead.
    fn input_of(&self, index: usize) -> NetId {
        let selected = match self.tisel >> (8 * index) & 0xFF {
            _ if !self.caps.ti1_rmp.is_empty() => self.or1,
            HSE_32_TISEL if self.caps.or1 && self.or1 & HSE32EN == 0 => HSE_32_OFF,
            selected => selected,
        };
        let source = self.ti_sources[index].iter().find(|&&(value, _)| value == selected);
        source.map_or(self.inputs[index], |&(_, net)| net)
    }

    /// How the filter of TIx, by `index` from 0, samples, with `unit` HCLK
    /// cycles per timer clock cycle. ICxF of the channel with the same number
    /// sets it, also for the neighbour that captures from TIx (figure 142). An
    /// output channel has no ICxF.
    fn sampling_of(&self, index: usize, unit: u64) -> Sampling {
        let bits = if index < self.channels.len() && self.is_input(index) {
            self.ccmr[index / 2] >> ccmr_shift(index + 1) >> 4 & 0xF
        } else {
            0
        };
        Sampling::new(bits, self.cr1, unit)
    }

    /// The inputs whose changes the channels capture or the slave mode
    /// controller follows, and the break inputs, each with whether every edge
    /// of a clock on it counts as a change.
    fn watched(&self, cx: &BusCx) -> Vec<(NetId, bool)> {
        let breaks = self.breaks.iter().map(|brk| brk.net);
        let raised = self.requests.iter().filter(|request| request.raised);
        let acknowledges = raised.map(|request| request.acknowledge);
        let inputs = self.capturing().flat_map(|index| {
            let edges = !self.counts_edges(index, cx);
            self.channels[index].line.nets().map(move |net| (net, edges))
        });
        let slave = self.slave.inputs.iter().filter(|input| input.used);
        let slave = slave.flat_map(|input| input.line.nets());
        inputs.chain(slave.chain(breaks).chain(acknowledges).map(|net| (net, true))).collect()
    }

    /// Follow every change of the inputs that reached the timer at or before
    /// the cycle being processed, and a write of the break bits that takes
    /// effect by then, in the order of their times. The counter catches up to
    /// each first, so that a capture takes CNT as it is at that cycle and a
    /// break clears MOE before the update events after it.
    fn inputs_follow(&mut self, cx: &mut BusCx) {
        enum Event {
            Capture(usize, Level),
            /// A capture at an edge that rises or not, which the prescaler has
            /// counted.
            Counted(usize, bool),
            Slave(usize, Level),
            Break(usize, Level),
            Settle,
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let mut events = Vec::new();
        let nets = cx.nets;
        let started = cx.clock_started();
        let (clock, unit) = (cx.clock, self.timer_clock(cx));
        let ti = [0, 1, 2, 3].map(|index| self.sampling_of(index, unit));
        for index in self.capturing().collect::<Vec<_>>() {
            for (time, rises) in self.count_edges(index, now, cx) {
                let cycle = clock.edge_at_or_after(time);
                events.push((clock.time_of_edge(cycle), Event::Counted(index, rises)));
            }
            let filter = ti[self.ti_of(index).expect("a channel that captures from TIx")];
            let channel = &mut self.channels[index];
            let changes = channel.line.changes(now, cx).into_iter();
            let changes = changes.map(|(time, level)| (clock.edge_at_or_after(time), level));
            for (cycle, level) in channel.filter.follow(changes, cx.cycle, filter, started) {
                events.push((clock.time_of_edge(cycle), Event::Capture(index, level)));
            }
        }
        let etr = Sampling::new((self.smcr & ETF) >> 8, self.cr1, unit);
        for (which, input) in self.slave.inputs.iter_mut().enumerate() {
            if input.used {
                for (cycle, level) in input.changes(ti, etr, cx.cycle, cx) {
                    events.push((clock.time_of_edge(cycle), Event::Slave(which, level)));
                }
            }
        }
        for (which, brk) in self.breaks.iter_mut().enumerate() {
            let changes = nets.changes_since(brk.net, &mut brk.seen, now);
            let changes = changes.map(|change| (clock.edge_at_or_after(change.time), change.to));
            let sampling = brk.source.sampling(self.bdtr, self.cr1, unit);
            for (cycle, level) in brk.filter.follow(changes, cx.cycle, sampling, started) {
                events.push((clock.time_of_edge(cycle), Event::Break(which, level)));
            }
        }
        if self.breaks_pending && self.breaks_at <= cx.cycle {
            self.breaks_pending = false;
            events.push((cx.clock.time_of_edge(self.breaks_at), Event::Settle));
        }
        events.sort_by_key(|&(time, _)| time);
        for (time, event) in events {
            let cycle = cx.clock.edge_at_or_after(time);
            self.sync(cycle);
            self.sms_take(cx);
            match event {
                Event::Capture(index, level) => {
                    self.input_changed(index, time, level, cycle, cx);
                }
                Event::Counted(index, rises) => self.capture_at(index, cycle, Some(rises)),
                Event::Slave(which, level) => {
                    self.slave_input_changed(which, level, time, cycle, cx);
                }
                Event::Break(which, level) => {
                    self.breaks[which].level = level;
                    self.look_at_break(which, cycle, time, Look::Input, cx);
                }
                Event::Settle => {
                    for which in 0..self.breaks.len() {
                        self.look_at_break(which, cycle, time, Look::Setting, cx);
                    }
                }
            }
            self.sms_take(cx);
        }
    }

    // ---- the break ----

    /// Follow the internal break from now on. SBIF does not need BKE, so that
    /// one from before a reset would set it again. Returns when to look at one
    /// that is active.
    fn internal_break_start(&mut self, cx: &BusCx) -> Option<u64> {
        let time = cx.time();
        let mut is_active = false;
        for brk in &mut self.breaks {
            if brk.source == BreakSource::Internal {
                (brk.seen, brk.level) =
                    (cx.nets.cursor(brk.net, time), cx.nets.level_at(brk.net, time));
                brk.filter = Filter::new(brk.level);
                is_active |= brk.level == Level::High;
            }
        }
        is_active.then_some(cx.cycle + 1)
    }

    /// Follow the break inputs without a filter between two edges, before the
    /// edge `cx.cycle`. A break clears MOE "asynchronously" (section 17.3.16),
    /// so the outputs go off at once. The rest of the timer follows at the
    /// edge, which in Stop mode is the first after the chip wakes: "This is
    /// done asynchronously so that it works even if no clock is provided to the
    /// timer."
    fn breaks_follow(&mut self, cx: &mut BusCx) {
        // Not up to the edge, as more can change until then.
        let now = cx.moment();
        let unit = self.timer_clock(cx);
        let mut looked = false;
        for which in 0..self.breaks.len() {
            let brk = &mut self.breaks[which];
            if brk.source.sampling(self.bdtr, self.cr1, unit) != Sampling::DIRECT {
                continue;
            }
            // A level that a filter held back until now passes at the edge.
            if brk.filter.due.is_some() {
                continue;
            }
            for change in cx.nets.changes_since(brk.net, &mut brk.seen, now) {
                self.breaks[which].level = change.to;
                self.breaks[which].filter = Filter::new(change.to);
                self.look_at_break(which, cx.cycle, change.time, Look::Early, cx);
                looked = true;
            }
        }
        if looked && self.bdtr & MOE == 0 {
            // What else changes at the edge is not to show yet.
            self.levels_drive(cx.cycle.saturating_sub(1), cx);
        }
    }

    /// The [`BREAK_BITS`] as they act at `cycle`: a write of them takes "1 APB
    /// clock cycle" to become effective (sections 17.3.16, 17.4.20 and
    /// 20.4.13).
    fn break_bits(&self, cycle: u64) -> u32 {
        if cycle < self.breaks_at { self.breaks_before } else { self.bdtr & BREAK_BITS }
    }

    /// Whether the break from `source` is enabled at
    /// `cycle`, and the level of its input at which it is requested: its
    /// input enabled by BKINE in TIMx_AF1 or BK2INE in TIM1_AF2, inverted by
    /// BKINP or BK2INP, and active high with BKP or BK2P set (figures 100 and
    /// 207). The internal sources are active high.
    fn break_setting(&self, source: BreakSource, cycle: u64) -> (bool, bool) {
        let bits = self.break_bits(cycle);
        if source == BreakSource::Internal {
            return (bits & BKE != 0, true);
        }
        let (af, enable, polarity) =
            if source.is_second() { (self.af2, BK2E, BK2P) } else { (self.af1, BKE, BKP) };
        // The bits of the second break are where those of the first are.
        let (input, inverted) = match source {
            // It has no bit for its polarity.
            BreakSource::Comparator(MODULATOR) | BreakSource::Comparator2(MODULATOR) => {
                (BKCMP1E << MODULATOR, 0)
            }
            BreakSource::Comparator(index) | BreakSource::Comparator2(index) => {
                (BKCMP1E << index, BKCMP1P << index)
            }
            _ => (BKINE, BKINP),
        };
        let enabled = bits & enable != 0 && af & input != 0;
        (enabled, (af & inverted != 0) != (bits & polarity != 0))
    }

    /// Look at break `which` at `cycle`, for what happened at `time`. A break
    /// that becomes requested clears MOE and sets BIF or B2IF (section
    /// 17.3.16). An input that floats or is at a level nobody knows while it is
    /// enabled is a finding, and reads as low.
    ///
    /// A change before the edge meets the settings as they are until then.
    fn look_at_break(&mut self, which: usize, cycle: u64, time: Time, look: Look, cx: &mut BusCx) {
        let source = self.breaks[which].source;
        let set = if look == Look::Early { cycle.saturating_sub(1) } else { cycle };
        let (enabled, active_high) = self.break_setting(source, set);
        let brk = &self.breaks[which];
        if enabled
            && (look != Look::Setting || !brk.enabled)
            && let Some(finding) = Finding::unclear_input(brk.level, brk.net, time, "a timer break")
        {
            cx.report(finding);
        }
        let active = enabled && (brk.level == Level::High) == active_high;
        let was = brk.active;
        let brk = &mut self.breaks[which];
        (brk.enabled, brk.active) = (enabled, active);
        if active && !was {
            self.moe_clear(source, cycle);
            self.raise(source.flag(), cycle);
            self.break_signal(self.break_pin(which), cycle, false, cx);
        }
        if self.is_system_break(&self.breaks[which]) {
            self.raise(SBIF, cycle);
        }
        let brk = &mut self.breaks[which];
        if !active && brk.signalled_at.is_some_and(|at| cycle < at) {
            brk.signalled_at = None;
            cx.report(Finding::erratum(time, MISSED_BREAK));
        }
        let disarm = source.direction_bits().1;
        if self.break_bits(set) & disarm != 0 {
            // Table 79: only with MOE clear.
            if self.bdtr & MOE == 0 {
                let pin = self.break_pin(which);
                self.breaks[pin].signalled_at = None;
            }
            // Section 17.4.20: "This bit is cleared by hardware when no break
            // source is active."
            let mut others = self.breaks.iter().filter(|brk| brk.source.flag() == source.flag());
            if !others.any(|brk| brk.active) {
                self.bdtr &= !disarm;
                self.breaks_before &= !disarm;
            }
        }
    }

    /// Clear MOE at `cycle` for a break from `source`, and set what the
    /// outputs go to. Table 78: break 1 has priority over break 2.
    fn moe_clear(&mut self, source: BreakSource, cycle: u64) {
        let was_set = self.bdtr & MOE != 0;
        self.bdtr &= !MOE;
        if source.is_second() {
            let first = |brk: &Break| brk.active && !brk.source.is_second();
            if !self.breaks.iter().any(first) {
                self.off = Off::Inactive;
            }
        } else if was_set || matches!(self.off, Off::Inactive | Off::Disputed) {
            self.off = Off::IdleFrom(cycle);
        }
    }

    /// The cycle from which the outputs of a channel with a complementary
    /// output are at their idle levels, if they are to be. Section 17.3.16:
    /// "because of the resynchronization on MOE, the dead-time duration is
    /// slightly longer than usual (around 2 ck_tim clock cycles)".
    fn idle_at(&self) -> Option<u64> {
        match self.off {
            Off::Idle => Some(0),
            Off::IdleFrom(cycle) => Some(cycle + self.dead_time.cycles[0] + self.resynchronisation),
            Off::Inactive | Off::Disputed => None,
        }
    }

    /// The break input that is on a pin and requests the same break as `which`.
    /// Section 54.3.19 of RM0456 rev 7: "Any break request coming either from
    /// system (for example CSS), from on-chip peripherals, or from break inputs
    /// forces a low level on the break input".
    fn break_pin(&self, which: usize) -> usize {
        usize::from(self.breaks[which].source.is_second())
    }

    /// Refuse several sources of one break, its pin and the comparators, in
    /// what the manual leaves open, with TIMx_AF1, TIMx_AF2 and TIMx_BDTR at
    /// `af1`, `af2` and `bdtr`.
    ///
    /// Figure 556 of RM0456 rev 7 ORs the sources before BKP and the filter,
    /// which would have a break that is active low wait for all to be low. The
    /// texts of BKINP and BKCMP1P have each active low by itself.
    // TODO: measure on hardware which it is.
    fn break_sources_check(&self, af1: u32, af2: u32, bdtr: u32) -> Result<(), PeripheralFault> {
        if self.caps.break_signals.is_empty() {
            return Ok(());
        }
        for index in 0..self.caps.break_signals.len() {
            let is_source = |source: &Break| source.source == BreakSource::Comparator(index);
            if (af1 | af2) & BKCMP1E << index != 0 && !self.breaks.iter().any(is_source) {
                return Err(PeripheralFault::Unmodelled {
                    what: "a comparator that the chip does not have as a timer break input \
                           (BKCMPxE, BK2CMPxE)",
                });
            }
        }
        let several = |af: u32| (af & (BKINE | BREAK_SOURCES)).count_ones() > 1;
        for (af, enable, polarity, filter) in [(af1, BKE, BKP, BKF), (af2, BK2E, BK2P, BK2F)] {
            if !several(af) || bdtr & enable == 0 {
                continue;
            }
            if bdtr & polarity == 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "a timer break that is active low (BKP, BK2P) with more than one of its \
                           pin and the comparators as sources (BKINE, BKCMPxE, BK2INE, BK2CMPxE)",
                });
            }
            if bdtr & filter != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "the filter of a timer break (BKF, BK2F) with more than one of its pin \
                           and the comparators as sources (BKINE, BKCMPxE, BK2INE, BK2CMPxE)",
                });
            }
        }
        Ok(())
    }

    /// Whether the input of break `which` is bidirectional at `cycle`: with
    /// BKBID or BK2BID, the break enabled, and its input active low (section
    /// 17.3.17).
    fn is_bidirectional(&self, which: usize, cycle: u64) -> bool {
        let source = self.breaks[which].source;
        let bits = self.break_bits(cycle);
        let enable = if source.is_second() { BK2E } else { BKE };
        let (_, active_high) = self.break_setting(source, cycle);
        self.breaks[which].output.is_some()
            && bits & source.direction_bits().0 != 0
            && bits & enable != 0
            && !active_high
    }

    /// Have break `which`, which was requested at `cycle` by its input or by
    /// `software`, force its pin low if that is bidirectional, until it is
    /// disarmed.
    ///
    /// ES0418 rev 6 section 2.8.4: "not functional when the pulse width on
    /// break/break2 input is lower than two tim_ker_clk periods. This
    /// limitation is also valid when software break events are generated".
    fn break_signal(&mut self, which: usize, cycle: u64, software: bool, cx: &mut BusCx) {
        if !self.is_bidirectional(which, cycle) || self.breaks[which].signalled_at.is_some() {
            return;
        }
        let missed = self.caps.misses_breaks;
        if missed && software {
            cx.report(Finding::erratum(cx.clock.time_of_edge(cycle), MISSED_BREAK));
            return;
        }
        let delay = if missed { 2 * self.timer_clock(cx) } else { 0 };
        self.breaks[which].signalled_at = Some(cycle + delay);
    }

    /// Drive the bidirectional break inputs whose level changed.
    fn drive_breaks(&mut self, cx: &mut BusCx) {
        for which in 0..self.breaks.len() {
            let Some(output) = self.breaks[which].output else { continue };
            // Table 79: once MOE is set again, the break is over and armed.
            if self.bdtr & MOE != 0 || !self.is_bidirectional(which, cx.cycle) {
                self.breaks[which].signalled_at = None;
            }
            let brk = &mut self.breaks[which];
            let low = brk.signalled_at.is_some_and(|at| at <= cx.cycle);
            let drive = if low { Drive::Low } else { Drive::HighZ };
            if drive != brk.driven {
                brk.driven = drive;
                cx.drive(output, drive);
            }
        }
    }

    /// Look at the breaks after a write of TIMx_AF1 or TIM1_AF2, which acts
    /// at once.
    fn look_at_breaks(&mut self, cx: &mut BusCx) {
        let time = cx.time();
        for which in 0..self.breaks.len() {
            self.look_at_break(which, cx.cycle, time, Look::Setting, cx);
        }
    }

    /// Whether the settings are those that [`Capabilities::misidles`] rules
    /// out, now or from the next commutation event on.
    fn misidles(&self) -> bool {
        let differ = |ccer: u32, n: usize| {
            let both = cce(n) | cce(n) << 2;
            let active = (self.cr2 & ois(n) != 0) != (ccer & ccp(n) != 0);
            let complement = (self.cr2 & oisn(n) != 0) != (ccer & ccnp(n) != 0);
            ccer & both == both && active != complement
        };
        let mut pairs = (1..=self.caps.pins).filter(|&n| self.caps.complementary(n - 1));
        self.caps.misidles
            && self.bdtr & BKE != 0
            && pairs.any(|n| differ(self.ccer, n) || differ(self.ccer_preload, n))
    }

    /// Whether a break input requests the break, which keeps MOE clear.
    fn breaking(&self) -> bool {
        self.breaks.iter().any(|brk| brk.active)
    }

    /// The flags of the breaks whose inputs request them, which "can be
    /// cleared by software if the break input is not active" only (section
    /// 17.4.5).
    fn held_flags(&self) -> u32 {
        let active = self.breaks.iter().filter(|brk| brk.active);
        let flags = active.fold(0, |flags, brk| flags | brk.source.flag());
        if self.breaks.iter().any(|brk| self.is_system_break(brk)) { flags | SBIF } else { flags }
    }

    /// Whether `brk` is an internal source that is active and that SBIF tells
    /// of: figure 556 of RM0456 rev 7 has the flag before BKE.
    fn is_system_break(&self, brk: &Break) -> bool {
        self.caps.system_flag && brk.source == BreakSource::Internal && brk.level == Level::High
    }

    /// Whether SBIF keeps MOE from being set: "This flag must be reset to
    /// re-start PWM operation" (RM0456 rev 7 section 54.6.5).
    // TODO: measure on hardware what setting MOE with SBIF set does. The model
    // leaves MOE clear.
    fn holds_restart(&self) -> bool {
        self.bdtr & MOE == 0 && self.sr & SBIF != 0
    }

    /// Channel `index`'s input changed to `level` at `time`, the edge
    /// of `cycle`. An unclear level is a finding, and reads as low.
    fn input_changed(
        &mut self,
        index: usize,
        time: Time,
        level: Level,
        cycle: u64,
        cx: &mut BusCx,
    ) {
        if let Some(finding) = self.channels[index].line.unclear(level, time, CAPTURE, cx) {
            cx.report(finding);
        }
        let high = level == Level::High;
        let channel = &mut self.channels[index];
        if high == channel.high {
            return;
        }
        channel.high = high;
        if self.is_active_edge(index, high) {
            self.capture_event(index, cycle, Some(high));
        }
    }

    /// An event for channel `index` to capture at, which its prescaler counts:
    /// an edge that `rises` or not, or a trigger. Section 18.4.7: ICxPSC
    /// captures "once every 2 events", 4 or 8.
    fn capture_event(&mut self, index: usize, cycle: u64, rises: Option<bool>) {
        let every = self.capture_prescaler(index);
        let channel = &mut self.channels[index];
        channel.events += 1;
        if channel.events < every {
            return;
        }
        channel.events = 0;
        self.capture_at(index, cycle, rises);
    }

    /// The events per capture of channel `index`, as ICxPSC says.
    fn capture_prescaler(&self, index: usize) -> u32 {
        1 << (self.ccmr[index / 2] >> ccmr_shift(index + 1) >> 2 & 0b11)
    }

    /// Capture for channel `index`, at an edge that `rises` or not, or at a
    /// trigger.
    fn capture_at(&mut self, index: usize, cycle: u64, rises: Option<bool>) {
        self.capture_now(index, cycle);
        self.capture_level(index, rises);
        if let Some(rises) = rises
            && self.caps.shows_edges
        {
            // They request nothing.
            let [rising, falling] = self.caps.edge_flags(index + 1);
            self.sr |= if rises { rising } else { falling };
        }
    }

    /// Whether an input that becomes `high`, or low, makes an active edge for
    /// channel `index`. Section 18.4.11: CCxP alone selects the falling edge,
    /// and CCxP with CCxNP both edges.
    fn is_active_edge(&self, index: usize, high: bool) -> bool {
        let n = index + 1;
        match (self.ccer & ccp(n) != 0, self.ccer & ccnp(n) != 0) {
            (false, _) => high,
            (true, false) => !high,
            (true, true) => true,
        }
    }

    /// Capture CNT into channel `index`'s CCRx at `cycle`, setting CCxIF,
    /// and CCxOF if CCxIF was set already (section 18.3.5).
    fn capture_now(&mut self, index: usize, cycle: u64) {
        let n = index + 1;
        self.captured |= 1 << n;
        // RM0456 rev 7 section 54.6.16: "The register holds the capture in
        // CCR1\[19:4\]. The CCR1\[3:0\] bits are reset."
        let shift = if self.cr1 & DITHEN != 0 { 4 } else { 0 };
        self.channels[index].ccr = self.capture_value(index) << shift;
        if self.sr & ccif(n) != 0 {
            self.raise(ccof(n), cycle);
        }
        self.raise(ccif(n), cycle);
    }

    /// Start watching channel `index`'s input from `cx`'s cycle on, as its
    /// capture is enabled, with the prescaler cleared. An unclear input is
    /// a finding.
    fn start_capture(&mut self, index: usize, cx: &mut BusCx) {
        self.channels[index].events = 0;
        let Some(ti) = self.ti_of(index) else { return };
        let now = cx.time();
        let mut line = self.line_of(ti);
        line.follow_from(now, cx);
        let level = line.level();
        if let Some(finding) = line.unclear(level, now, CAPTURE, cx) {
            cx.report(finding);
        }
        let channel = &mut self.channels[index];
        (channel.line, channel.high) = (line, level == Level::High);
        channel.filter = Filter::new(level);
    }

    /// The cycle of the next tick that does more than count, or after
    /// `cycle` at which [`Regs::interrupts`] can change without a register
    /// access. The counter must be synced to `cycle`.
    fn next_wake(&self, cycle: u64) -> Option<u64> {
        let event = self.next_tick.map(|next| next + (self.ticks_to_event() - 1) * self.period());
        let pending = (0..self.raised_at.len())
            .filter(|&bit| self.pending() & 1 << bit != 0)
            .map(|bit| self.raised_at[bit])
            .filter(|&raised| raised >= cycle)
            .map(|raised| raised + 1)
            .min();
        // A channel with a complementary output may have an output waiting
        // out the dead-time. Waking when none is changes nothing.
        let settled = (0..self.caps.pins)
            .filter(|&index| self.caps.complementary(index))
            .map(|index| self.settles_at(index, self.channels[index].ref_seen))
            .chain(self.idle_at())
            .filter(|&at| at > cycle)
            .min();
        let signalled = self.breaks.iter().filter_map(|brk| brk.signalled_at);
        let breaks = signalled.filter(|&at| at > cycle);
        let breaks = breaks.chain(self.breaks_pending.then_some(self.breaks_at)).min();
        let pulse = self.pulse_ends().chain(self.pulse_generator_end());
        let pulse = pulse.filter(|&end| end > cycle).min();
        let captures = self.capturing().map(|index| &self.channels[index].filter);
        let triggers = self.slave.inputs.iter().filter(|input| input.used);
        let breaks_in = self.breaks.iter().map(|brk| &brk.filter);
        let filters = captures.chain(triggers.map(|input| &input.filter)).chain(breaks_in);
        let filtered = filters.filter_map(|filter| filter.due).min();
        let event = event.into_iter().chain(filtered).min();
        event.into_iter().chain(pending).chain(settled).chain(breaks).chain(pulse).min()
    }

    /// The dead-times in HCLK cycles, with `ck_int` HCLK cycles per timer clock
    /// cycle: DTG and CKD as section 17.4.20 gives them, and DTGF in place of
    /// DTG after a falling edge with DTAE set (RM0456 rev 7 section 54.6.24).
    fn dead_time_of(&self, ck_int: u64) -> [u64; 2] {
        let [dtg, dtgf] = self.dead_time.acting;
        [dtg, if self.dead_time.dtr2 & DTAE != 0 { dtgf } else { dtg }].map(|setting| {
            let setting = u64::from(setting);
            let units = match setting >> 5 {
                0..=3 => setting,
                4 | 5 => (64 + (setting & 0x3F)) * 2,
                6 => (32 + (setting & 0x1F)) * 8,
                _ => (32 + (setting & 0x1F)) * 16,
            };
            units * (ck_int << ((self.cr1 & CKD) >> 8))
        })
    }

    /// The cycle at which the dead-time of channel `index` ends, whose OCxREF
    /// has become `high`, or low.
    fn settles_at(&self, index: usize, high: bool) -> u64 {
        self.channels[index].ref_at + self.dead_time.cycles[usize::from(!high)]
    }

    /// Have DTG and DTGF act.
    fn dead_time_take(&mut self) {
        self.dead_time.acting = [self.bdtr & DTG, self.dead_time.dtr2 & DTGF];
    }

    /// Take a write of TIMx_DTR2 (RM0456 rev 7 sections 54.6.24, 56.7.17 and
    /// 56.8.15).
    fn dtr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        reserved(value, DTPE | DTAE | DTGF, "a reserved bit of TIMx_DTR2")?;
        // Of each of its fields: "can not be modified as long as LOCK level 1,
        // 2 or 3 has been programmed".
        if self.lock_level() >= 1 {
            return Ok(());
        }
        let changed = value ^ self.dead_time.dtr2;
        if self.running() && changed & DTAE != 0 {
            // Section 54.3.15: "The DTAE bit must be written before enabling
            // the counter and must not be modified while CEN = 1."
            return Err(PeripheralFault::Unmodelled {
                what: "changing TIMx_DTR2 DTAE while the counter runs",
            });
        }
        if self.running() && changed & DTPE != 0 {
            // Section 54.3.15: "any new value written since last update is
            // discarded and previous value is used", though without DTPE a new
            // value acts at once.
            return Err(PeripheralFault::Unmodelled {
                what: "changing TIMx_DTR2 DTPE while the counter runs",
            });
        }
        self.dead_time.dtr2 = value;
        if value & DTPE == 0 {
            self.dead_time_take();
        }
        Ok(())
    }

    /// Whether an output is to go to an active idle level after dead-times that
    /// differ, of which the manual does not say which one counts.
    fn idles_after_which(&self) -> bool {
        let [rise, fall] = self.dead_time.cycles;
        let idles = self.bdtr & (MOE | OSSI) == OSSI && matches!(self.off, Off::IdleFrom(_));
        rise != fall
            && idles
            && self.outputs().into_iter().any(|index| {
                let n = index + 1;
                self.caps.complementary(index)
                    && self.ccer & (cce(n) | CC1NE << (4 * index)) != 0
                    && ((self.cr2 & ois(n) != 0) != (self.ccer & ccp(n) != 0)
                        || (self.cr2 & oisn(n) != 0) != (self.ccer & ccnp(n) != 0))
            })
    }

    /// The levels channel `index` drives its pin and its complementary
    /// output's pin with at `now`, where it drives them: OCxREF inverted by
    /// CCxP while CCxE is set, and for a timer with the break, as tables 82
    /// and 94 give them. An input channel drives neither.
    fn output_levels(&self, index: usize, now: u64) -> (Option<bool>, Option<bool>) {
        let n = index + 1;
        let enabled = self.ccer & cce(n) != 0;
        let enabled_n = self.caps.complementary(index) && self.ccer & CC1NE << (4 * index) != 0;
        let (polarity, polarity_n) = (self.ccer & ccp(n) != 0, self.ccer & ccnp(n) != 0);
        let ocref = self.combined_reference(index);
        if self.is_input(index) {
            (None, None)
        } else if !self.caps.breaks() {
            (enabled.then_some(ocref != polarity), None)
        } else if self.bdtr & MOE != 0 {
            // Tables 82 and 94: OSSR drives the other output of a pair at
            // its inactive level, "Off-State", when only one is enabled.
            let ossr = self.bdtr & OSSR != 0;
            match (enabled, enabled_n) {
                (false, false) => (None, None),
                (true, false) => (Some(ocref != polarity), ossr.then_some(polarity_n)),
                // "When only OCxN is enabled (CCxE=0, CCxNE=1), it is not
                // complemented" (section 17.3.15).
                (false, true) => (ossr.then_some(polarity), Some(ocref != polarity_n)),
                // Section 17.3.15: each output's rising edge is delayed by
                // the dead-time, and a pulse shorter than it is lost.
                (true, true) => {
                    let settled = now >= self.settles_at(index, ocref);
                    let active = ocref && settled;
                    let active_n = !ocref && settled;
                    (Some(active != polarity), Some(active_n != polarity_n))
                }
            }
        } else if self.bdtr & OSSI != 0 && (enabled || enabled_n) {
            // Tables 82 and 94 with MOE clear: first the inactive levels CCxP
            // and CCxNP, then OISx and OISxN. Section 17.3.16: without a
            // complementary output "as soon as MOE=0".
            let complementary = self.caps.complementary(index);
            let idle = self.idle_at().is_some_and(|at| !complementary || now >= at);
            let active = idle && (self.cr2 & ois(n) != 0) != polarity;
            let active_n = idle && complementary && (self.cr2 & oisn(n) != 0) != polarity_n;
            // Section 17.3.16: the two "cannot be set both to active level at
            // a given time, whatever the OISx and OISxN values".
            let both = active && active_n;
            (
                Some((active && !both) != polarity),
                complementary.then_some((active_n && !both) != polarity_n),
            )
        } else {
            (None, None)
        }
    }

    /// Drive the pins as [`Regs::output_levels`] says, where that changed,
    /// first noting where OCxREF changed and the dead-time as the clock tree
    /// has it.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        let now = cx.cycle;
        let ck_int = self.timer_clock(cx);
        self.dead_time.cycles = self.dead_time_of(ck_int);
        self.resynchronisation = 2 * ck_int;
        if self.idles_after_which() {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a timer's active idle level (OISx, OISxN) after an asymmetric dead-time \
                       (TIMx_DTR2 DTAE)",
            });
        }
        for index in 0..self.channels.len() {
            let reference = self.combined_reference(index);
            let channel = &mut self.channels[index];
            if reference != channel.ref_seen {
                (channel.ref_seen, channel.ref_at) = (reference, now);
            }
        }
        self.levels_drive(now, cx);
    }

    /// Drive the pins, and OC5 where it has a signal, with their
    /// [`Regs::output_levels`] at the cycle `now`, where those changed.
    fn levels_drive(&mut self, now: u64, cx: &mut BusCx) {
        let drive = |level: Option<bool>| match level {
            None => Drive::HighZ,
            Some(true) => Drive::High,
            Some(false) => Drive::Low,
        };
        for index in 0..self.channels.len() {
            let Some(output) = self.channels[index].output else { continue };
            let (main, complement) = self.output_levels(index, now);
            let channel = &mut self.channels[index];
            if drive(main) != channel.driven {
                channel.driven = drive(main);
                cx.pass_on(output, channel.driven);
            }
            if let Some(output) = channel.complement
                && drive(complement) != channel.driven_n
            {
                channel.driven_n = drive(complement);
                cx.pass_on(output, channel.driven_n);
            }
        }
    }

    // ---- registers ----

    /// The offset in [`reg`] of the register at `offset`, a multiple of four.
    fn place(&self, offset: u32) -> Result<u32, PeripheralFault> {
        self.caps.generation.register(offset).ok_or_else(|| self.names.no_model(offset))
    }

    /// The register at `offset`, a multiple of four, as a word.
    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        let caps = self.caps;
        let whole = |register| {
            caps.unmodelled.iter().any(|&(other, bits, _)| other == register && bits == u32::MAX)
        };
        Ok(match self.place(offset)? {
            reg::CR1 => self.control(),
            reg::CR2 if caps.cr2 != 0 => self.cr2,
            reg::SMCR if caps.slave() || caps.null_smcr => self.slave.smcr_preload,
            reg::DCR if caps.burst => self.dcr,
            reg::AF1 if caps.af1.is_some() => self.af1,
            reg::OR1 if caps.or1 || caps.remapped() => self.or1,
            reg::AF2 if caps.af2 != 0 => self.af2,
            reg::RCR if caps.rcr != 0 || caps.null_rcr => self.rcr,
            reg::BDTR if caps.breaks() => self.bdtr,
            reg::DTR2 if caps.second_dead_time() => self.dead_time.dtr2,
            reg::ECR if caps.pulse_on_compare() => self.generator.ecr,
            reg::DIER => self.dier,
            reg::SR => self.sr,
            reg::EGR => 0,
            reg::CCMR1 if !self.channels.is_empty() => self.ccmr_preload[0],
            reg::CCMR2 if self.channels.len() > 2 => self.ccmr_preload[1],
            reg::CCMR3 if self.channels.len() > 4 => self.ccmr_preload[2],
            reg::CCER if !self.channels.is_empty() => self.ccer_preload,
            reg::CNT => self.cnt_read(),
            reg::PSC => self.psc,
            reg::ARR => self.arr,
            register if self.channel_of(register).is_some() => {
                let index = self.channel_of(register).unwrap();
                let level = self.is_input(index) && self.channels[index].level;
                let grouped = if index == 4 { self.grouped } else { 0 };
                self.channels[index].ccr | grouped | if level { LEVEL } else { 0 }
            }
            reg::TISEL if caps.tisel != Tisel::Absent => self.tisel,
            register if whole(register) => 0,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    /// The index of the channel whose TIMx_CCRx is `register`, an offset in
    /// [`reg`].
    fn channel_of(&self, register: u32) -> Option<usize> {
        (0..self.channels.len()).find(|&index| reg::ccr(index + 1) == register)
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let caps = self.caps;
        let register = self.place(offset)?;
        let mut fields = caps.unmodelled.iter().filter(|(other, ..)| *other == register);
        if let Some(&(.., what)) = fields.clone().find(|(_, bits, _)| value & bits != 0) {
            return Err(PeripheralFault::Unmodelled { what });
        }
        match register {
            reg::CR1 => self.cr1_write(value, cx)?,
            reg::CR2 if caps.cr2 != 0 => self.cr2_write(value, cx)?,
            reg::SMCR if caps.slave() || caps.null_smcr => self.smcr_write(value, cx)?,
            reg::DIER => self.dier_write(value)?,
            // rc_w0: writing 0 clears a flag. Other bits are left alone, as
            // firmware commonly clears a flag by writing its complement.
            reg::SR => self.sr &= value | self.held_flags(),
            reg::EGR => self.egr_write(value, cx)?,
            reg::CCMR1 if !self.channels.is_empty() => self.ccmr_write(0, value, cx)?,
            reg::CCMR2 if self.channels.len() > 2 => self.ccmr_write(1, value, cx)?,
            reg::CCMR3 if self.channels.len() > 4 => self.ccmr_write(2, value, cx)?,
            reg::CCER if !self.channels.is_empty() => self.ccer_write(value, cx)?,
            reg::CNT => self.cnt_write(value, cx.cycle)?,
            reg::PSC => {
                reserved(value, 0xFFFF, "a reserved bit of TIMx_PSC")?;
                self.psc = value;
            }
            reg::ARR => {
                self.arr_write(value)?;
            }
            register if self.channel_of(register).is_some() => {
                self.ccr_write(self.channel_of(register).unwrap(), value, cx.cycle)?;
            }
            reg::RCR if caps.rcr != 0 || caps.null_rcr => {
                reserved(value, caps.rcr, "a reserved bit of TIMx_RCR")?;
                // Section 20.6.12: the repetition counter takes the value at
                // the next update event that it makes.
                self.rcr = value;
            }
            reg::BDTR if caps.breaks() => self.bdtr_write(value, cx)?,
            reg::DTR2 if caps.second_dead_time() => self.dtr2_write(value)?,
            reg::ECR if caps.pulse_on_compare() => self.ecr_write(value)?,
            reg::DCR if caps.burst => self.dcr_write(value)?,
            reg::AF1 if caps.af1 == Some(0) => {
                reserved(value, 0, "a reserved TIMx_AF1 value")?;
            }
            reg::AF1 if caps.af1.is_some() => self.af1_write(value, cx)?,
            reg::AF2 if caps.af2 != 0 => self.af2_write(value, cx)?,
            reg::OR1 if caps.or1 && caps.generation == Generation::Second => {
                self.hse32en_write(value)?;
            }
            reg::OR1 if caps.or1 => self.or1_write(value)?,
            reg::OR if caps.remapped() => {
                if let Some(&(_, what)) = caps.remaps.iter().find(|(mask, _)| value & mask != 0) {
                    return Err(PeripheralFault::Unmodelled { what });
                }
                reserved(value, caps.bits(reg::OR), "a reserved bit of TIMx_OR")?;
                let nets = &self.ti_sources[0];
                source_check(value, caps.ti1_rmp, nets, "a reserved TI1_RMP value in TIMx_OR")?;
                self.ti_free_check(0, value != self.or1)?;
                self.or1 = value;
            }
            reg::TISEL if caps.tisel != Tisel::Absent => self.tisel_write(value)?,
            _ if fields.any(|&(_, bits, _)| bits == u32::MAX) => {}
            _ => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    /// TIMx_CR1 as it is read.
    fn control(&self) -> u32 {
        self.cr1 | if self.down { DIR } else { 0 }
    }

    /// Take a write of TIMx_AF1, whose break comparators are refused.
    fn af1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let caps = self.caps;
        reserved(value, caps.af1.unwrap_or(0), "a reserved bit of TIMx_AF1")?;
        // Section 17.4.26, of each of its bits: "can not be modified as long
        // as LOCK level 1 has been programmed".
        if self.lock_level() >= 1 {
            return Ok(());
        }
        let etrsel = (value & ETRSEL) >> ETRSEL.trailing_zeros();
        let nets = &self.etr_sources;
        source_check(etrsel, caps.etr_sources, nets, "a reserved TIMx_AF1 ETRSEL value")?;
        if value & caps.break_comparators != 0 {
            return Err(PeripheralFault::Unmodelled { what: BREAK_COMPARATORS });
        }
        self.break_sources_check(value, self.af2, self.bdtr)?;
        if (value ^ self.af1) & ETRSEL != 0 {
            self.etr_select(etrsel)?;
        }
        self.af1 = value;
        self.look_at_breaks(cx);
        Ok(())
    }

    /// Take a write of TIM1_AF2, whose break comparators are refused.
    fn af2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        reserved(value, self.caps.af2, "a reserved bit of TIMx_AF2")?;
        // Section 17.4.27, as TIMx_AF1.
        if self.lock_level() >= 1 {
            return Ok(());
        }
        if value & self.caps.break_comparators != 0 {
            return Err(PeripheralFault::Unmodelled { what: BREAK_COMPARATORS });
        }
        self.break_sources_check(self.af1, value, self.bdtr)?;
        if (value ^ self.af2) & OCRSEL != 0 {
            self.clear_select((value & OCRSEL) >> OCRSEL.trailing_zeros())?;
        }
        self.af2 = value;
        self.look_at_breaks(cx);
        Ok(())
    }

    /// Take a write of TIMx_OR1 of the second generation: HSE32EN (RM0456 rev 7
    /// section 56.8.20).
    fn hse32en_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        reserved(value, HSE32EN, "a reserved bit of TIMx_OR1")?;
        if self.tisel == HSE_32_TISEL {
            self.ti_free_check(0, value != self.or1)?;
        }
        self.or1 = value;
        Ok(())
    }

    /// Take a write of TIMx_OR1 of the first generation.
    ///
    /// OCREF clear, which OCREF_CLR selects a comparator for, is refused, so
    /// the selection is kept. 10, COMP3, is on the G0B1 and G0C1 only, and 11
    /// is reserved.
    fn or1_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        reserved(value, OCREF_CLR, "a reserved bit of TIMx_OR1")?;
        if value > 0b01 {
            return Err(PeripheralFault::Unmodelled {
                what: "a reserved TIMx_OR1 OCREF_CLR value",
            });
        }
        self.or1 = value;
        Ok(())
    }

    /// Take a write of TIMx_DIER, with the interrupt and DMA request enables
    /// this timer has.
    fn dier_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        reserved(value, self.caps.dier, "a reserved bit of TIMx_DIER")?;
        self.dier = value;
        Ok(())
    }

    /// Generate the events that a write of TIMx_EGR asks for.
    fn egr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        reserved(value, self.caps.egr, "a reserved bit of TIMx_EGR")?;
        if value & COMG != 0 && self.cr2 & CCPC == 0 {
            // Section 17.4.6: "When CCPC bit is set, it allows CCxE, CCxNE and
            // OCxM bits to be updated." Whether it sets COMIF without is open.
            return Err(PeripheralFault::Unmodelled {
                what: "the timer commutation event (COMG) without CCPC set",
            });
        }
        // Table 82: "BRK2 can only be used if OSSI = OSSR = 1."
        if value & B2G != 0 && self.bdtr & (OSSI | OSSR) != OSSI | OSSR {
            return Err(PeripheralFault::Unmodelled {
                what: "the timer break 2 event (B2G) without OSSI and OSSR set",
            });
        }
        if value & UG != 0 {
            if self.sms_waits() && self.cr1 & UDIS == 0 {
                return Err(PeripheralFault::Unmodelled { what: slave::UNCLEAR_SMS });
            }
            self.update_generate(cx.cycle);
            self.clock_hold(cx);
        }
        // Section 18.4.6: with the channel an output, "CC1IF flag is
        // set". With it an input, "The current value of the counter is
        // captured in TIMx_CCR1 register."
        for index in 0..self.caps.pins {
            if value & ccg(index + 1) == 0 {
            } else if self.is_input(index) {
                self.capture_now(index, cx.cycle);
                self.capture_level(index, None);
            } else {
                self.raise(ccif(index + 1), cx.cycle);
            }
        }
        if value & COMG != 0 {
            self.commute(cx.cycle, cx);
        }
        // Section 18.4.6: "The TIF flag is set".
        if value & TG != 0 {
            self.raise(TIF, cx.cycle);
        }
        // Section 20.6.5: "MOE bit is cleared and BIF flag is set."
        // Section 17.4.6: B2G does the same with B2IF.
        for (event, source) in [(BG, BreakSource::Bkin), (B2G, BreakSource::Bkin2)] {
            if value & event == 0 {
                continue;
            }
            self.moe_clear(source, cx.cycle);
            self.raise(source.flag(), cx.cycle);
            if let Some(which) = self.breaks.iter().position(|brk| brk.source == source) {
                self.break_signal(which, cx.cycle, true, cx);
            }
        }
        Ok(())
    }

    /// Take a write of TIMx_CCER, and start capturing on the input channels it
    /// enables.
    fn ccer_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        reserved(value, self.caps.ccer_bits(), "a reserved bit of TIMx_CCER")?;
        let locked = self.locked_polarities();
        let value = value & !locked | self.ccer_preload & locked;
        let held = self.preloaded(self.cr2).1;
        let active = value & !held | self.ccer & held;
        for (ccmr, ccer) in [(self.ccmr, active), (self.ccmr_preload, value)] {
            self.channels_check(ccmr, ccer)?;
            self.slave_check(self.control(), self.cr2, self.smcr, ccmr, ccer)?;
            self.check_idle(self.cr2, ccer, self.bdtr, self.off)?;
        }
        self.ccer_preload = value;
        self.ccer_set(active, cx);
        Ok(())
    }

    /// Have the bits of TIMx_CCER act as `value`, which is checked.
    fn ccer_set(&mut self, value: u32, cx: &mut BusCx) {
        let old = std::mem::replace(&mut self.ccer, value);
        for index in 0..self.channels.len() {
            let enable = cce(index + 1);
            if self.is_input(index) && value & enable != 0 && old & enable == 0 {
                self.start_capture(index, cx);
            }
        }
        self.triggers_follow(cx);
        // CCxP moves the level that gated mode counts at.
        self.clock_follow(cx);
    }

    /// Take a write of channel `index`'s TIMx_CCRx.
    fn ccr_write(&mut self, index: usize, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        let grouped = if index == 4 && self.caps.combined { value & GC5C } else { 0 };
        let value = value & !grouped;
        self.dither_range_check(value, self.cr1, DITHERED_CCR)?;
        reserved(value, self.value_bits(), "a reserved bit of TIMx_CCRx")?;
        if self.is_input(index) {
            // Section 18.4.16: "The TIMx_CCR1 register is read-only
            // and cannot be programmed."
            if value != self.channels[index].ccr {
                return Err(PeripheralFault::Unmodelled {
                    what: "writing TIMx_CCRx of a channel that captures",
                });
            }
            return Ok(());
        }
        if self.pulses(index, self.ccmr_preload, self.ccer_preload) {
            pulse_check(value, self.down, self.arr)?;
        }
        if index == 4 {
            self.grouped = grouped;
            self.group_at_once();
        }
        self.channels[index].ccr = value;
        if self.ccmr[index / 2] & ccmr_bit(index + 1, OC1PE) == 0 {
            self.channels[index].ccr_active = value;
            self.dither_follow();
            self.rematch(cycle);
            self.compare();
        }
        Ok(())
    }

    fn arr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        self.reload_check(value, self.cr1)?;
        reserved(value, self.value_bits(), "a reserved bit of TIMx_ARR")?;
        self.pulses_check(self.control(), value)?;
        if self.cr1 & ARPE == 0 {
            self.arr_check(self.dithered(value, self.cr1))?;
            self.dither.arr = value;
            self.dither_follow();
        }
        self.arr = value;
        Ok(())
    }

    /// The bits that TIMx_ARR and the TIMx_CCRx have.
    fn value_bits(&self) -> u32 {
        self.caps.counter | if self.cr1 & DITHEN != 0 { DITHERED } else { 0 }
    }

    /// Have the GC5Cx of the channels without preload act. Section 17.4.24:
    /// "This bit can either have immediate effect or be preloaded", as OCxPE of
    /// channel x selects.
    fn group_at_once(&mut self) {
        for index in 0..self.channels.len().min(3) {
            if self.ccmr[index / 2] & ccmr_bit(index + 1, OC1PE) == 0 {
                let bit = GC5C1 << index;
                self.grouped_now = self.grouped_now & !bit | self.grouped & bit;
            }
        }
    }

    /// Take a write of TIMx_TISEL.
    fn tisel_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        match self.caps.tisel {
            Tisel::Absent => unreachable!("a timer without TIMx_TISEL has no register there"),
            Tisel::Reserved => reserved(value, 0, "a reserved TIMx_TISEL value")?,
            Tisel::Sources(inputs) => {
                for (input, nets) in self.ti_sources.iter().enumerate() {
                    let field = value >> (8 * input) & 0xFF;
                    let sources = inputs.get(input).copied().unwrap_or_default();
                    source_check(field, sources, nets, "a reserved TIMx_TISEL value")?;
                }
            }
        }
        for index in 0..4 {
            self.ti_free_check(index, (value ^ self.tisel) >> (8 * index) & 0xFF != 0)?;
        }
        self.tisel = value;
        Ok(())
    }

    /// Whether ARR can take `arr` at once, without preload.
    fn arr_check(&self, arr: u32) -> Result<(), PeripheralFault> {
        // Counting up centre-aligned, the counter would never reach ARR = CNT.
        if arr < self.cnt || (self.centre() && !self.down && arr == self.cnt) {
            return Err(PeripheralFault::Unmodelled {
                what: "TIMx_ARR set below TIMx_CNT without preload",
            });
        }
        Ok(())
    }

    /// Whether the timer has what `mode`, an MMS, puts on TRGO: the event of
    /// channel 1, or the OCxREF of a channel. RM0444 rev 6 sections 23.4.2 and
    /// 25.5.2 have the others as reserved.
    fn has_trigger(&self, mode: u32) -> bool {
        let channel = match mode {
            mms::RESET..=mms::UPDATE => return true,
            mms::COMPARE_PULSE => 0,
            mode => mode - mms::OC1REF,
        };
        (channel as usize) < self.caps.pins
    }

    fn cr2_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // Section 17.4.2: OISx and OISxN "can not be modified as long as LOCK
        // level 1, 2 or 3 has been programmed".
        let locked = if self.lock_level() >= 1 { self.caps.cr2 & IDLE_LEVELS } else { 0 };
        let value = value & !locked | self.cr2 & locked;
        let what = if value & !self.caps.cr2 != 0 {
            "a reserved bit of TIMx_CR2"
        } else if (self.cr2 ^ value) & TI1S != 0 && self.follows_ti1() {
            // The manuals do not say what an edge that the switch makes does.
            "changing TIMx_CR2 TI1S while the timer follows TI1"
        } else if !self.has_trigger((value & MMS) >> MMS.trailing_zeros())
            || value & MMS_3 != 0 && value & MMS != 0
        {
            "a reserved TIMx_CR2 MMS value"
        } else if commutates(value) && !self.caps.slave() {
            "timer commutation by the trigger input (CCUS) on a timer without one"
        } else {
            for (ccmr, ccer) in self.compare_controls() {
                self.slave_check(self.control(), value, self.smcr, ccmr, ccer)?;
                self.check_idle(value, ccer, self.bdtr, self.off)?;
            }
            // CCUS acts only with CCPC, OISxN only on channels with a
            // complementary output, and OIS5 and OIS6 on no pin.
            for trigger in &mut self.triggers {
                if trigger.mode(value) != trigger.mode(self.cr2) {
                    trigger.pulsed_at = None;
                }
            }
            self.cr2 = value;
            if value & CCPC == 0 {
                // Section 17.4.2: "CCxE, CCxNE and OCxM bits are not
                // preloaded".
                self.preload_take(cx);
            }
            self.triggers_follow(cx);
            return Ok(());
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    fn bdtr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.caps.bdtr != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of TIMx_BDTR" });
        }
        let value = self.unlocked(value)?;
        // Table 82: "BRK2 can only be used if OSSI = OSSR = 1."
        if value & BK2E != 0 && value & (OSSI | OSSR) != OSSI | OSSR {
            return Err(PeripheralFault::Unmodelled {
                what: "the timer break 2 input (BK2E) without OSSI and OSSR set",
            });
        }
        self.break_sources_check(self.af1, self.af2, value)?;
        // Section 17.3.16: "the MOE cannot be set while the break input is
        // active (neither automatically nor by software)."
        let held = self.breaking() || self.holds_restart();
        let value = if held { value & !MOE } else { value };
        // Sections 17.3.16 and 20.4.13: a write of BKE, BKP, BK2E or BK2P
        // takes "1 APB clock cycle" to become effective and to show in a
        // read, and one that sets MOE needs "a delay" before a read too.
        let cycle = cx.cycle;
        let off = if self.bdtr & !value & MOE == 0 {
            self.off
        } else if value & AOE != 0 {
            Off::Disputed
        } else {
            Off::IdleFrom(cycle)
        };
        for (_, ccer) in self.compare_controls() {
            self.check_idle(self.cr2, ccer, value, off)?;
        }
        self.off = off;
        self.lock_frozen = true;
        let apb = cx.shared::<Shared>().clocks.divider(self.apb);
        let before = self.break_bits(cycle);
        let old = std::mem::replace(&mut self.bdtr, value);
        if self.dead_time.dtr2 & DTPE == 0 {
            self.dead_time_take();
        }
        if (old ^ value) & BREAK_BITS != 0 {
            (self.breaks_before, self.breaks_at) = (before, cycle + apb + 1);
            self.breaks_pending = true;
        }
        if (old ^ value) & BREAK_BITS != 0 || value & !old & MOE != 0 {
            self.bdtr_settled = cycle + apb + 1;
        }
        Ok(())
    }

    /// The level of LOCK, 0 to 3.
    fn lock_level(&self) -> u32 {
        (self.bdtr & LOCK) >> LOCK.trailing_zeros()
    }

    /// The bits of TIMx_CCER that LOCK protects: from level 2, CCxP and CCxNP
    /// "as long as the related channel is configured in output" (section
    /// 17.4.20).
    fn locked_polarities(&self) -> u32 {
        if self.lock_level() < 2 {
            return 0;
        }
        let outputs = self.outputs().into_iter();
        outputs.fold(0, |bits, index| bits | (CC1P | CC1NP) << (4 * index))
    }

    /// `value`, written to TIMx_BDTR, with the bits that LOCK protects as they
    /// are.
    fn unlocked(&self, value: u32) -> Result<u32, PeripheralFault> {
        // Section 17.4.20: "Once the TIMx_BDTR register has been written, their
        // content is frozen until the next reset."
        let mut locked = if self.lock_frozen { LOCK } else { 0 };
        let level = self.lock_level();
        if level >= 1 {
            // The text of LOCK has BKDSRM locked for TIM1, and the bit's own
            // description does not, but has firmware set it after a break. For
            // TIM16, the note above the bits alone names it.
            // RM0456 rev 7 section 54.6.20 has it locked nowhere.
            if self.caps.generation != Generation::Second
                && (value ^ self.bdtr) & (BKDSRM | BK2DSRM) != 0
            {
                return Err(PeripheralFault::Unmodelled {
                    what: "changing a break disarm bit (BKDSRM, BK2DSRM) under timer LOCK",
                });
            }
            // On the timer with two breaks, level 1 has OSSI and OSSR locked
            // in the text of LOCK, and level 2 there too and in that of the
            // bits. RM0456 rev 7 section 54.6.20 has them at level 2 alone.
            let disputed = self.caps.break_inputs > 1
                && level == 1
                && self.caps.generation != Generation::Second;
            if disputed && (value ^ self.bdtr) & (OSSI | OSSR) != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "changing the off-state bits (OSSI, OSSR) under timer LOCK level 1",
                });
            }
            locked |= DTG | BKE | BKP | AOE | BKF | BK2E | BK2P | BK2F | BKBID | BK2BID;
        }
        if level >= 2 {
            locked |= OSSI | OSSR;
        }
        Ok(value & !locked | self.bdtr & locked)
    }

    /// Whether the pins can be driven as `cr2`, `ccer`, `bdtr` and `off` would
    /// have them: an idle level OISx other than CCxP, or OISxN other than
    /// CCxNP, is refused where the manuals disagree on whether the outputs go
    /// to it.
    fn check_idle(&self, cr2: u32, ccer: u32, bdtr: u32, off: Off) -> Result<(), PeripheralFault> {
        if off != Off::Disputed || bdtr & (MOE | OSSI) != OSSI {
            return Ok(());
        }
        for index in self.outputs().into_iter().filter(|&index| index < self.caps.pins) {
            let n = index + 1;
            let complementary = self.caps.complementary(index);
            if ccer & (cce(n) | CC1NE << (4 * index)) == 0 {
                continue;
            }
            let idle = (cr2 & ois(n) != 0) == (ccer & ccp(n) != 0);
            let idle_n = !complementary || (cr2 & oisn(n) != 0) == (ccer & ccnp(n) != 0);
            if !(idle && idle_n) {
                return Err(PeripheralFault::Unmodelled {
                    what: "an active timer idle level (OISx, OISxN) after clearing MOE with AOE set",
                });
            }
        }
        Ok(())
    }

    fn cr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        reserved(value, self.caps.bits(reg::CR1), "a reserved bit of TIMx_CR1")?;
        self.dithen_check(value)?;
        if value & CKD == CKD {
            return Err(PeripheralFault::Unmodelled { what: "the reserved TIMx_CR1 CKD value 11" });
        }
        for (ccmr, ccer) in self.compare_controls() {
            self.channels_check(ccmr, ccer)?;
            self.slave_check(value, self.cr2, self.smcr, ccmr, ccer)?;
        }
        let old = self.cr1;
        let running = old & CEN != 0;
        let cms_changed = (old ^ value) & CMS != 0;
        let dir = value & DIR != 0;
        if running && cms_changed {
            // Section 18.4.1: "It is not allowed to switch from edge-aligned
            // mode to center-aligned mode as long as the counter is enabled".
            return Err(PeripheralFault::Unmodelled {
                what: "changing TIMx_CR1 CMS while the counter runs",
            });
        }
        if cms_changed && dir != self.down {
            // Section 18.3.9: "the DIR and CMS bits must not be changed at
            // the same time by the software".
            return Err(PeripheralFault::Unmodelled {
                what: "changing TIMx_CR1 DIR and CMS at once",
            });
        }
        // DIR is read-only centre-aligned and in encoder mode (section 18.4.1).
        let centre = value & CMS != 0;
        let down = if centre || self.encoding() { self.down } else { dir };
        if running && down != self.down {
            return Err(PeripheralFault::Unmodelled {
                what: "changing TIMx_CR1 DIR while the counter runs",
            });
        }
        let arr = if value & ARPE == 0 { self.arr } else { self.dither.arr };
        if !running && value & CEN != 0 {
            self.reload_check(arr, value)?;
        }
        let arr_now = self.dithered(arr, value);
        if arr_now != self.arr_now {
            self.arr_check(arr_now)?;
        }
        let start = !running && value & CEN != 0;
        if start && centre && (if down { self.cnt == 0 } else { self.cnt >= arr_now }) {
            return Err(PeripheralFault::Unmodelled {
                what: "starting centre-aligned counting where the counter turns",
            });
        }
        self.dither.arr = arr;
        self.cr1 = value & !(DIR | CEN) | self.cr1 & CEN;
        self.down = down;
        self.dither_follow();
        self.enable(value & CEN != 0, cx);
        self.clock_follow(cx);
        self.compare();
        Ok(())
    }

    /// TIMx_CNT as firmware reads it: with UIFREMAP set, bit 31 is UIFCPY,
    /// over `CNT[31]` of a 32-bit counter (sections 22.4.12 and 22.4.13).
    fn cnt_read(&self) -> u32 {
        if self.cr1 & UIFREMAP == 0 {
            self.cnt
        } else {
            self.cnt & !UIFCPY | if self.sr & UIF != 0 { UIFCPY } else { 0 }
        }
    }

    fn cnt_write(&mut self, value: u32, cycle: u64) -> Result<(), PeripheralFault> {
        // UIFCPY is read-only, and only reads see it. A write of a 32-bit
        // counter takes bit 31 as `CNT[31]`, with UIFREMAP set or not, as a
        // revision B STM32G071 does. A 16-bit counter has nothing at bit 31,
        // and takes the bit as before.
        let value = if self.caps.counter <= 0xFFFF { value & !UIFCPY } else { value };
        if value & !self.caps.counter != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of TIMx_CNT" });
        }
        if value > self.arr_now {
            return Err(PeripheralFault::Unmodelled { what: "TIMx_CNT set above TIMx_ARR" });
        }
        if self.centre() {
            if self.running() {
                // The hints under figure 148: "Writing to the counter while
                // running in center-aligned mode is not recommended".
                return Err(PeripheralFault::Unmodelled {
                    what: "writing TIMx_CNT while centre-aligned counting runs",
                });
            }
            // The hints under figure 148: "The direction is updated if 0 or
            // the TIMx_ARR value is written in the counter".
            if value == 0 {
                self.down = false;
            } else if value == self.arr_now {
                self.down = true;
            }
        }
        self.cnt = value;
        self.overflow_doubt();
        self.rematch(cycle);
        self.compare();
        Ok(())
    }

    /// UG: clear the counter and the prescaler, or set the counter to ARR
    /// counting down, with an update event unless UDIS is set (section
    /// 18.4.6).
    fn update_generate(&mut self, cycle: u64) {
        // Section 20.4.3: "the repetition counter is reloaded".
        self.repetitions = self.rcr;
        self.dither.period = 0;
        self.pulse_trigger(mms::RESET, cycle);
        if self.cr1 & UDIS == 0 {
            self.update();
            self.pulse_trigger(mms::UPDATE, cycle);
            if self.cr1 & URS == 0 {
                self.raise(UIF, cycle);
            }
        }
        if self.centre() {
            // Section 18.3.2: "the counter restarts counting from 0".
            self.down = false;
        }
        self.dither_follow();
        self.cnt = if self.down { self.arr_now } else { 0 };
        self.overflow_doubt();
        self.rematch(cycle);
        self.prescaled = 0;
        if self.next_tick.is_some() {
            self.next_tick = self.running().then(|| cycle + self.period());
        }
        self.compare();
    }

    /// Refuse an output compare mode OCxM in `ccmr`, the TIMx_CCMRx, of channel
    /// `index`, from 0, that is not modelled or that the timer does not have.
    fn mode_check(&self, index: usize, ccmr: [u32; 3]) -> Result<(), PeripheralFault> {
        let what = match mode_of(ccmr, index) {
            0b0000..=0b0111 => return Ok(()),
            0b1000 | 0b1001 if self.caps.retriggerable => return Ok(()),
            0b1100 | 0b1101 if self.caps.combined => return Ok(()),
            0b1110 | 0b1111 if self.caps.asymmetric => return Ok(()),
            mode::PULSE_ON_COMPARE | mode::DIRECTION
                if self.caps.pulse_on_compare() && matches!(index, 2 | 3) =>
            {
                // OCxCE clears OCxREF until an update event in PWM mode, and
                // the manual does not say until when in these.
                if ccmr[index / 2] & ccmr_bit(index + 1, OC1CE) == 0 {
                    return Ok(());
                }
                "the OCREF clear of a timer channel with a pulse on compare or the direction \
                 (TIMx_CCMR2 OCxCE)"
            }
            _ => "a reserved TIMx_CCMRx OCxM value",
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// TIMx_CCMR1, or for `index` 1 TIMx_CCMR2 and for 2 TIM1_CCMR3.
    fn ccmr_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let caps = self.caps;
        let first = 2 * index;
        let channels = first..self.channels.len().min(first + 2);
        reserved(value, caps.ccmr_bits(index, value), "a reserved bit of TIMx_CCMRx")?;
        let value = self.unlocked_modes(index, value)?;
        let held = self.preloaded(self.cr2).0[index];
        let (mut ccmr, mut preload) = (self.ccmr, self.ccmr_preload);
        ccmr[index] = value & !held | ccmr[index] & held;
        preload[index] = value;
        for (ccmr, ccer) in [(ccmr, self.ccer), (preload, self.ccer_preload)] {
            self.channels_check(ccmr, ccer)?;
            self.slave_check(self.control(), self.cr2, self.smcr, ccmr, ccer)?;
        }
        for index in channels {
            let n = index + 1;
            let selection = value & ccmr_bit(n, CC1S);
            let changes = selection != self.ccmr[index / 2] & ccmr_bit(n, CC1S);
            if changes && self.cr2 & CCPC != 0 && caps.complementary(index) {
                // OCxM is preloaded, and the bits of ICxF and ICxPSC in its
                // place are not said to be.
                return Err(PeripheralFault::Unmodelled {
                    what: "changing TIMx_CCMRx CCxS while CCPC preloads the channel",
                });
            }
            if changes && (self.ccer | self.ccer_preload) & cce(n) != 0 {
                // Section 18.4.7: "CC1S bits are writable only when the
                // channel is OFF (CC1E = 0 in TIMx_CCER)."
                return Err(PeripheralFault::Unmodelled {
                    what: "changing TIMx_CCMRx CCxS while CCxE is set",
                });
            }
            if caps.shows_edges && selection == ccmr_bit(n, 0b11) {
                return Err(PeripheralFault::Unmodelled {
                    what: "capturing from TRC (TIMx_CCMRx CCxS = 11), for which the manual does \
                           not say what edge TIMx_SR shows",
                });
            }
            if selection != 0 {
                continue;
            }
            self.mode_check(index, preload)?;
        }
        self.ccmr_preload = preload;
        self.ccmr_set(ccmr, cx);
        Ok(())
    }

    /// `value`, written to TIMx_CCMR1, 2 or 3 as `index` says, with the bits
    /// that LOCK protects as they are: at level 3, OCxM and OCxPE "as long as
    /// the related channel is configured in output" (section 17.4.20).
    fn unlocked_modes(&self, index: usize, value: u32) -> Result<u32, PeripheralFault> {
        if self.lock_level() < 3 {
            return Ok(value);
        }
        let mut locked = 0;
        for n in self.outputs().into_iter().filter(|channel| channel / 2 == index).map(|i| i + 1) {
            if value & ccmr_bit(n, CC1S) != 0 {
                // They would be bits of ICxF then.
                return Err(PeripheralFault::Unmodelled {
                    what: "making an input of a timer channel whose mode LOCK protects",
                });
            }
            locked |= ccmr_bit(n, OC1M | OC1M_3 | OC1PE);
        }
        Ok(value & !locked | self.ccmr_preload[index] & locked)
    }

    /// Have the bits of the TIMx_CCMRx act as `ccmr`, which is checked.
    fn ccmr_set(&mut self, ccmr: [u32; 3], cx: &mut BusCx) {
        let old: Vec<u32> = (0..self.channels.len()).map(|index| self.mode(index)).collect();
        // A capture moves CCRx without a compare: a channel that becomes an
        // output starts from what its CCRx and CNT are.
        self.matches_track();
        self.ccmr = ccmr;
        self.triggers_follow(cx);
        for (index, old) in old.into_iter().enumerate() {
            if self.is_input(index) {
                continue;
            }
            let mode = self.mode(index);
            let channel = &mut self.channels[index];
            match mode {
                mode::FORCE_INACTIVE => channel.ocref = false,
                mode::FORCE_ACTIVE => channel.ocref = true,
                // The pulse generator has not set it yet.
                mode::PULSE_ON_COMPARE if old != mode => channel.ocref = false,
                // Section 18.4.8: OCxREF changes "when the output compare
                // mode switches from “frozen” mode to “PWM” mode". RM0456 rev 7
                // section 54.6.8 adds "from “force active/inactive” mode".
                mode if old == mode::FROZEN
                    || self.caps.generation == Generation::Second
                        && matches!(old, mode::FORCE_INACTIVE | mode::FORCE_ACTIVE) =>
                {
                    if let Some(pwm2) = pwm2_of(mode) {
                        channel.ocref = channel.compare != pwm2;
                    }
                }
                _ => {}
            }
            if ccmr[index / 2] & ccmr_bit(index + 1, OC1PE) == 0 {
                channel.ccr_active = channel.ccr;
            }
        }
        self.dither_follow();
        self.group_at_once();
        self.rematch(cx.cycle);
        self.compare();
    }

    // ---- commutation ----

    /// The bits of the TIMx_CCMRx and of TIMx_CCER that `cr2`, TIMx_CR2, has
    /// preloaded: with CCPC, OCxM and CCxE, CCxP, CCxNE and CCxNP of the
    /// channels with a complementary output (sections 17.4.2, 17.4.8 and
    /// 17.4.11).
    fn preloaded(&self, cr2: u32) -> ([u32; 3], u32) {
        let (mut ccmr, mut ccer) = ([0; 3], 0);
        if cr2 & CCPC != 0 {
            for index in (0..self.channels.len()).filter(|&index| self.caps.complementary(index)) {
                ccer |= (CC1E | CC1P | CC1NE | CC1NP) << (4 * index);
                if !self.is_input(index) {
                    ccmr[index / 2] |= ccmr_bit(index + 1, OC1M | OC1M_3);
                }
            }
        }
        (ccmr, ccer)
    }

    /// The TIMx_CCMRx and TIMx_CCER as they act, and as they will after a
    /// commutation event.
    fn compare_controls(&self) -> [([u32; 3], u32); 2] {
        [(self.ccmr, self.ccer), (self.ccmr_preload, self.ccer_preload)]
    }

    /// Have the preloaded bits act.
    fn preload_take(&mut self, cx: &mut BusCx) {
        if self.ccmr != self.ccmr_preload {
            self.ccmr_set(self.ccmr_preload, cx);
        }
        if self.ccer != self.ccer_preload {
            self.ccer_set(self.ccer_preload, cx);
        }
    }

    /// A commutation event at `cycle`: the preloaded bits act on all channels
    /// at once, and COMIF is set (section 17.3.19).
    fn commute(&mut self, cycle: u64, cx: &mut BusCx) {
        self.preload_take(cx);
        self.raise(COMIF, cycle);
    }

    /// Whether the channels can be set up as `cr1`, `ccmr` and `ccer` would
    /// have them.
    fn channels_check(&self, ccmr: [u32; 3], ccer: u32) -> Result<(), PeripheralFault> {
        for index in 0..self.channels.len() {
            let n = index + 1;
            let bits = ccmr[index / 2] >> ccmr_shift(n);
            let (polarity, negated) = (ccer & ccp(n) != 0, ccer & ccnp(n) != 0);
            let what = match bits & CC1S {
                // Section 18.4.11: "CC1 channel configured as output: CC1NP
                // must be kept cleared in this case." A channel with a
                // complementary output takes it as that output's polarity.
                0b00 if negated && !self.caps.complementary(index) => {
                    "TIMx_CCER CCxNP, which only input capture uses"
                }
                0b00 if ccer & (CC1E | CC1NE) << (4 * index) != 0 && !combines(ccmr, index) => {
                    "timer combined PWM without the opposite PWM mode on the channel's neighbour \
                     (OCxM)"
                }
                0b00 => continue,
                // Section 17.4.11: CCxNE enables the complementary output of
                // a channel "configured as output".
                _ if ccer & CC1NE << (4 * index) != 0 => {
                    "TIMx_CCER CCxNE on a channel that captures"
                }
                // Section 20.6.6: CC1S 10 and 11 are reserved.
                0b10 | 0b11 if !self.caps.slave() => "a reserved TIMx_CCMR1 CC1S value",
                // Section 18.4.11: "CC1NP=1, CC1P=0: This configuration is
                // reserved".
                _ if negated && !polarity => "the reserved TIMx_CCER CCxNP, CCxP value 10",
                // The filter of TIx has the bits of OCxM and OCxCE.
                0b10 if ccer & cce(n) != 0 && {
                    let other = ccmr[index / 2] >> ccmr_shift((index ^ 1) + 1);
                    other & CC1S == 0 && other & 0xF0 != 0
                } =>
                {
                    "timer input capture from the input of a channel with an output mode (CCxS = 10)"
                }
                _ => continue,
            };
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    /// Whether a read with the clock off gives 0 in any case, as the register
    /// holds 0. TIMx_DMAR stands for other registers.
    fn is_idle(&self, addr: u32, size: Size, cx: &mut BusCx) -> bool {
        let offset = addr - self.base;
        self.caps.without_clock
            && !self.gate.is_on(cx)
            && size != Size::Byte
            && offset != reg::DMAR
            && self.register(offset) == Ok(0)
    }

    fn gate_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a timer with its clock disabled in RCC",
            });
        }
        Ok(())
    }

    // ---- interrupts ----

    /// The flags of TIMx_SR that are set with their interrupts enabled. BIE
    /// enables all of [`BREAK_FLAGS`] (section 17.4.5).
    fn pending(&self) -> u32 {
        let breaks = if self.dier & BIE != 0 { BREAK_FLAGS } else { 0 };
        self.sr & (self.dier & INTERRUPT_FLAGS | breaks)
    }

    /// The interrupt lines requested at `cycle`. The C0's and G0's TIM1
    /// request CC for the capture/compare flags and BRK_UP_TRG_COM for the
    /// others. The F3's TIM1 and TIM8 have BRK, UP, TRG_COM and CC each, and
    /// the U5's too, with a transition error on BRK and a change of direction
    /// on TRG_COM (RM0456 rev 7 table 186).
    pub fn interrupts(&self, cycle: u64) -> u64 {
        let line = |irq: u32, flags: u32| if self.requested(flags, cycle) { 1 << irq } else { 0 };
        match self.irqs[..] {
            [irq] => line(irq, u32::MAX),
            [other, cc] => line(other, !CC_FLAGS) | line(cc, CC_FLAGS),
            [brk, up, trg_com, cc] => {
                line(brk, BREAK_FLAGS | TERRF)
                    | line(up, UIF)
                    | line(trg_com, TIF | COMIF | DIRF)
                    | line(cc, CC_FLAGS)
            }
            _ => unreachable!("a timer has one, two or four interrupt lines"),
        }
    }

    /// Whether any of `flags` requests its interrupt at `cycle`.
    fn requested(&self, flags: u32, cycle: u64) -> bool {
        let pending = self.pending();
        (0..self.raised_at.len())
            .any(|bit| pending & flags & 1 << bit != 0 && self.raised_at[bit] < cycle)
    }

    /// The sources that request interrupt `line` at `cycle`. TIM1's
    /// BRK_UP_TRG_COM has four, which SYSCFG_ITLINE13 shows as TIM1_BRK,
    /// TIM1_UPD, TIM1_TRG and TIM1_CCU at bits 3 to 0 (RM0490 rev 6 section
    /// 9.1.17). Break 2 is a break. The other lines have one source each.
    pub fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        match self.irqs[..] {
            [other, _] if line == other => [BREAK_FLAGS, UIF, TIF, COMIF]
                .into_iter()
                .fold(0, |bits, flags| bits << 1 | u32::from(self.requested(flags, cycle))),
            _ => 1,
        }
    }
}

/// The OCxM of channel `index`, from 0, in `ccmr`, the TIMx_CCMRx.
fn mode_of(ccmr: [u32; 3], index: usize) -> u32 {
    let ccmr = ccmr[index / 2] >> ccmr_shift(index + 1);
    (ccmr & OC1M) >> 4 | (ccmr & OC1M_3) >> 13
}

/// For an OCxM in which OCxREF "has the same behavior as in PWM mode 1" or 2
/// (section 17.4.8), whether it is 2.
fn pwm2_of(mode: u32) -> Option<bool> {
    match mode {
        mode::PWM1 | mode::COMBINED_1 | mode::ASYMMETRIC_1 => Some(false),
        mode::PWM2 | mode::COMBINED_2 | mode::ASYMMETRIC_2 => Some(true),
        _ => None,
    }
}

/// Whether a channel in a retriggerable one-pulse mode can have CCRx at `ccr`
/// counting down or up, with ARR at `arr`. Section 17.3.21: counting up it
/// "must be set to 0", and counting down it "must be above or equal to ARR".
fn pulse_check(ccr: u32, down: bool, arr: u32) -> Result<(), PeripheralFault> {
    let what = if !down && ccr != 0 {
        "timer retriggerable one-pulse mode counting up with CCRx other than 0"
    } else if down && ccr < arr {
        "timer retriggerable one-pulse mode counting down with CCRx below ARR"
    } else {
        return Ok(());
    };
    Err(PeripheralFault::Unmodelled { what })
}

/// Whether channel `index`, from 0, can be an output with `ccmr`, the
/// TIMx_CCMRx: in a combined mode, "its complementary channel must be
/// configured in the opposite PWM mode" (section 17.3.13), which is the other
/// of its pair.
fn combines(ccmr: [u32; 3], index: usize) -> bool {
    let mode = mode_of(ccmr, index);
    if !matches!(mode, mode::COMBINED_1 | mode::COMBINED_2) {
        return true;
    }
    let other = index ^ 1;
    let output = ccmr[other / 2] >> ccmr_shift(other + 1) & CC1S == 0;
    let opposite = match mode_of(ccmr, other) {
        mode::PWM1 | mode::COMBINED_1 => mode == mode::COMBINED_2,
        mode::PWM2 | mode::COMBINED_2 => mode == mode::COMBINED_1,
        _ => false,
    };
    output && opposite
}

/// Whether a rising edge of TRGI is a commutation event with `cr2`, a TIMx_CR2:
/// with CCUS and CCPC set (section 17.4.2).
fn commutates(cr2: u32) -> bool {
    cr2 & (CCUS | CCPC) == CCUS | CCPC
}

/// The bits of a word that an access of `size` covers, before the shift to
/// its offset.
fn size_mask(size: Size) -> u32 {
    match size {
        Size::Byte => 0xFF,
        Size::Half => 0xFFFF,
        Size::Word => u32::MAX,
    }
}

const DITHERED_ARR: &str = "bits 19:16 of TIMx_ARR, which a timer uses for dithering alone";
const DITHERED_CCR: &str = "bits 19:16 of TIMx_CCRx, which a timer uses for dithering alone";

/// The fault for a halfword write to a register with bits in the other half, on
/// a chip whose documents do not say what the write does to them.
const HALF_OF_32_BITS: &str = "a halfword write to a timer register with bits in the \
                               other half, which the chip's documents do not describe";

impl Regs {
    fn register_read(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        if self.is_idle(addr, size, cx) {
            return Ok(0);
        }
        self.gate_check(cx)?;
        if size == Size::Byte && !self.caps.bytes {
            // Sections 18.4 and 20.6: "The peripheral registers can be
            // accessed by half-words (16-bit) or words (32-bit)."
            return Err(PeripheralFault::Unmodelled { what: "a byte access to a timer register" });
        }
        self.catch_up(cx);
        let offset = addr - self.base;
        if offset & !3 == reg::BDTR && self.caps.breaks() && cx.cycle < self.bdtr_settled {
            return Err(PeripheralFault::Unmodelled {
                what: "reading TIMx_BDTR before a write that sets MOE or changes a break bit shows",
            });
        }
        let shift = 8 * (offset & 3);
        let value = self.register(offset & !3)? >> shift & size_mask(size);
        // Section 18.4.5: CCxIF is cleared "by reading the TIMx_CCR1 register
        // (input capture mode only)".
        if let Some(index) = self.channel_of(self.place(offset & !3)?)
            && self.is_input(index)
        {
            if self.sr & ccif(index + 1) != 0 {
                // The next capture may request the interrupt again.
                cx.wake();
            }
            self.sr &= !ccif(index + 1);
            if self.caps.shows_edges {
                // They are cleared as CCxIF is.
                let [rising, falling] = self.caps.edge_flags(index + 1);
                self.sr &= !(rising | falling);
            }
        }
        Ok(value)
    }

    fn write_sized(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate_check(cx)?;
        if size == Size::Byte {
            // Sections 18.4, 19.4 and 20.6: registers are written by
            // half-words or words. A revision B STM32G071 copies a byte
            // written to TIM2_ARR into every lane, as the bridge of section
            // 2.1 does, but the manual leaves bytes out, so they stay refused.
            return Err(PeripheralFault::Unmodelled { what: "a byte access to a timer register" });
        }
        self.catch_up(cx);
        // RM0444 rev 6 and RM0490 rev 6 section 2.1: the APB bridge copies a
        // halfword into both halves of the word, and a revision B STM32G071
        // does so for its timers: a halfword write of 0x1234 to TIM2_ARR
        // reads back as 0x1234_1234. A copy that lands in a reserved bit has
        // no effect.
        let word = Word::of(addr, size);
        let register = word.addr - self.base;
        let bits = match self.place(register)? {
            reg::CCMR1 => self.caps.ccmr_bits(0, word.written(value)),
            reg::CCMR2 => self.caps.ccmr_bits(1, word.written(value)),
            reg::CCMR3 => self.caps.ccmr_bits(2, word.written(value)),
            // Bits 19:16 of the second generation's TIMx_ARR and TIMx_CCRx are
            // those of dithering. Without it they "are reset" (RM0456 rev 7
            // section 54.6.15), so a copy does nothing there, as the DMA's
            // "half words into the CCRx registers" need (section 54.3.32). With
            // it, they are bits like the others, which the copy reaches.
            place if place == reg::ARR || self.channel_of(place).is_some() => {
                self.caps.bits(place) & !(DITHERED & !self.value_bits())
            }
            place => self.caps.bits(place),
        };
        if !self.caps.copies_halves && bits & !word.covered != 0 {
            return Err(PeripheralFault::Unmodelled { what: HALF_OF_32_BITS });
        }
        let value = word.written_but(value, !bits);
        self.register_write(register, value, cx)?;
        self.outputs_drive(cx);
        self.drive_breaks(cx);
        Ok(())
    }
}

impl Regs {
    /// The request, by index, that `dcr`, a TIMx_DCR, has DBSS select.
    fn burst_source(&self, dcr: u32) -> Option<usize> {
        let enable = match (dcr & DBSS) >> DBSS.trailing_zeros() {
            0b0001 => UDE,
            channel @ 0b0010..=0b0101 => ccde(channel as usize - 1),
            0b0110 => COMDE,
            0b0111 => TDE,
            _ => return None,
        };
        let enable = enable & self.caps.dier;
        self.requests.iter().position(|request| request.enables & enable != 0)
    }

    /// Take a write of TIMx_DCR.
    fn dcr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let second = self.caps.generation == Generation::Second;
        reserved(value, self.caps.bits(reg::DCR), "a reserved bit of TIMx_DCR")?;
        // Sections 17.4.21, 18.4.20 and 20.6.15: DBL goes up to "10001: 18
        // transfers". RM0456 rev 7 sections 54.6.29 and 55.5.23: up to "11010:
        // 26 transfers", which is off by one.
        let last = if second && self.caps.channels > 2 { 25 } else { 17 };
        if (value & DBL) >> 8 > last {
            return Err(PeripheralFault::Unmodelled { what: "a reserved DBL value in TIMx_DCR" });
        }
        if value & DBSS != 0 && self.burst_source(value).is_none() {
            return Err(PeripheralFault::Unmodelled { what: "a reserved DBSS value in TIMx_DCR" });
        }
        self.dcr = value;
        self.burst = 0;
        self.burst_by_dma = false;
        Ok(())
    }

    /// The address that an access to TIMx_DMAR at `addr` reaches, or None
    /// for another register.
    fn burst_target(&self, addr: u32, cx: &mut BusCx) -> Result<Option<u32>, PeripheralFault> {
        let offset = addr - self.base;
        let place = |offset| self.caps.generation.register(offset);
        if !self.caps.burst || place(offset & !3) != Some(reg::DMAR) {
            return Ok(None);
        }
        self.gate_check(cx)?;
        if !cx.outside() && !self.caps.core_dmar {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to TIMx_DMAR from the core, which the manual describes for DMA \
                       bursts only",
            });
        }
        if !cx.outside() && self.burst_by_dma {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to TIMx_DMAR from the core in the middle of a DMA burst",
            });
        }
        // RM0456 rev 7 section 54.6.29: DBSS 0000 is reserved.
        if self.caps.generation == Generation::Second && self.burst_source(self.dcr).is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to TIMx_DMAR without an event for the burst (TIMx_DCR DBSS)",
            });
        }
        // Sections 17.4.22, 18.4.21 and 20.6.16: "(TIMx_CR1 address) + (DBA +
        // DMA index) x 4".
        let target = ((self.dcr & DBA) + self.burst) * 4;
        if matches!(place(target), Some(reg::DCR | reg::DMAR)) {
            return Err(PeripheralFault::Unmodelled {
                what: "a timer DMA burst that reaches TIMx_DCR or TIMx_DMAR",
            });
        }
        // RM0444 rev 6 section 22.4.21 draws TIMx_DMAR 16 bits wide, also
        // for TIM2, but the access reaches the register as it is, all 32 bits
        // of TIM2's CNT, ARR and CCRx for a word.
        Ok(Some(self.base + target + (offset & 3)))
    }

    /// Move a burst on after an access to TIMx_DMAR, by the DMA if `dma`:
    /// raise the request of the burst again for its next item, or start
    /// again after the last. The core's accesses move the index alone.
    fn burst_step(&mut self, dma: bool) {
        if self.burst < (self.dcr & DBL) >> 8 {
            self.burst += 1;
            self.burst_by_dma = dma;
            let request = match self.caps.generation {
                Generation::First | Generation::Rearranged => self.acknowledged,
                Generation::Second => self.burst_source(self.dcr),
            };
            if let Some(index) = request.filter(|_| dma) {
                // A request raised already has had an event since the DMA
                // acknowledged the item, which the burst's next item takes.
                let request = &mut self.requests[index];
                if request.raised {
                    request.overrun = true;
                }
                request.raised = true;
            }
        } else {
            self.burst = 0;
            self.burst_by_dma = false;
            // The PY32F032's DMA may acknowledge a whole burst only with its
            // last item, and that before is not for the next burst.
            self.acknowledged = None;
        }
    }

    /// Whether a burst's `value` for the register at `addr` is a null one
    /// for an offset without a register, which sections 17.3.28, 18.3.20 and
    /// 20.4.22 allow: "A null value can be written to the reserved
    /// registers".
    fn null_to_reserved(&self, addr: u32, value: u32) -> bool {
        let unnamed = matches!(
            self.register((addr - self.base) & !3),
            Err(PeripheralFault::NoModel { register: None, .. })
        );
        value == 0 && unnamed
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match self.burst_target(addr, cx) {
            Ok(Some(target)) => {
                let dma = cx.outside();
                self.register_read(target, size, cx).inspect(|_| self.burst_step(dma))
            }
            Ok(None) => self.register_read(addr, size, cx),
            Err(fault) => Err(fault),
        };
        self.drive_requests(cx);
        self.tell_gate(cx);
        value
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let misidled = self.misidles();
        let written = match self.burst_target(addr, cx) {
            Ok(Some(target)) if self.null_to_reserved(target, value) => {
                self.burst_step(cx.outside());
                Ok(())
            }
            Ok(Some(target)) => {
                let dma = cx.outside();
                self.write_sized(target, size, value, cx).inspect(|()| self.burst_step(dma))
            }
            Ok(None) => self.write_sized(addr, size, value, cx),
            Err(fault) => Err(fault),
        };
        if !misidled && self.misidles() {
            cx.report(Finding::erratum(cx.time(), MISIDLED_BREAK));
        }
        self.drive_requests(cx);
        self.tell_gate(cx);
        written
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() || cx.shared::<Shared>().standby.is_some() {
            return Ok(false);
        }
        if self.capturing().next().is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with a channel that captures, whose clock it stops",
            });
        }
        if self.slave.inputs.iter().any(|input| input.used) {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode with a timer that follows a trigger, whose clock it stops",
            });
        }
        if cx.cycle < self.breaks_at {
            return Err(PeripheralFault::Unmodelled {
                what: "Stop mode before a write of the break's bits in TIMx_BDTR has taken \
                       effect, for which it needs its clock",
            });
        }
        let unit = self.timer_clock(cx);
        for which in 0..self.breaks.len() {
            let source = self.breaks[which].source;
            let filtered = source.sampling(self.bdtr, self.cr1, unit) != Sampling::DIRECT;
            // Section 17.3.16: "An asynchronous (clockless) operation is only
            // guaranteed when the programmable filter is disabled."
            if filtered && self.break_setting(source, cx.cycle).0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "Stop mode with a filter on a break input (TIMx_BDTR BKF, BK2F), \
                           whose clock it stops",
                });
            }
            // TODO: measure on hardware whether a break in Stop mode forces a
            // bidirectional input low before the chip wakes.
            if self.is_bidirectional(which, cx.cycle) {
                return Err(PeripheralFault::Unmodelled {
                    what: "Stop mode with a bidirectional break input (TIMx_BDTR BKBID, BK2BID)",
                });
            }
        }
        Ok(false)
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        Regs::interrupt_sources(self, line, cycle)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        if self.held {
            shared.clocks.pclk_hold(false);
        }
        self.clone_from(initial);
        // The DMA's acknowledges until now were for the requests of before.
        self.acknowledges_follow(cx);
        self.acknowledged = None;
        Ok(())
    }
}

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod bidirectional_tests;
#[cfg(test)]
mod capabilities_tests;
#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod clock_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod combined_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod commutation_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod filter_tests;
#[cfg(all(test, feature = "stm32g0"))]
mod g0_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod gate_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod hall_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod off_state_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod one_pulse_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod slave_tests;
#[cfg(test)]
mod svd_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod tim14_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod tim16_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod tim1_tests;
#[cfg(all(test, feature = "stm32c0"))]
mod tim3_tests;
#[cfg(all(test, feature = "stm32u5"))]
mod u5_tests;
