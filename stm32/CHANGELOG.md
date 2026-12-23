# Changelog

What changes for users of `microsim-stm32`.

## 0.2.0 (unreleased)

- STM32G071: TAMP_IN1 on PC13, in the RTC domain, sees its pin while TAMP1E
  is clear, so that enabling it at its active level no longer sets TAMP1F.
  TAMP_IN2 on PA0 still does, as a revision B chip has it.
- STM32G071: models the RTC's timestamp on RTC_TS, TSE and TSEDGE, with TSF,
  TSOVF and TSIE. Firmware that set TSE faulted before.
- Breaking: `Family` has a new field, `rtc_domain_output`, `Description` one,
  `timestamp_input`, and `PortInputs` one, `timestamp`.

## 0.1.0

The first release, with the STM32C031, STM32G071 and STM32F303.
