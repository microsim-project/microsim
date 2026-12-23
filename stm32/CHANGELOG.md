# Changelog

What changes for users of `microsim-stm32`.

## 0.2.0 (unreleased)

- STM32G071: TAMP_IN1 on PC13, in the RTC domain, sees its pin while TAMP1E
  is clear, so that enabling it at its active level no longer sets TAMP1F.
  TAMP_IN2 on PA0 still does, as a revision B chip has it.
- STM32G071: models the RTC's timestamp on RTC_TS, TSE and TSEDGE, with TSF,
  TSOVF and TSIE. Firmware that set TSE faulted before.
- STM32G071: models the timestamp of tamper events, TAMPTS. With it, the flag
  of a tamper input in edge detection rises three ticks of ck_apre after the
  event, with TSF. Firmware that set TAMPTS faulted before.
- `rtc::Prescaler::tick_after` gives the tick of ck_apre after an edge.
- Breaking: `Family` has a new field, `rtc_domain_output`, `Description` one,
  `timestamp_input`, `PortInputs` one, `timestamp`, and `Shared` two, `tampts`
  and `tamper_events`.
- A model behind `lacking::add` still does what it does without a clock, such as
  a timer's break.
- Breaking: uses `microsim-core` 0.2.0.

## 0.1.0

The first release, with the STM32C031, STM32G071 and STM32F303.
