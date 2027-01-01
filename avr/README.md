# microsim-avr

The AVR core of Microsim, and the megaAVR and tinyAVR chips built from it: the
ATmega328P, ATmega168P, ATmega32U4, ATmega2560, ATmega16U2, ATtiny4, ATtiny5,
ATtiny9, ATtiny10, ATtiny20, ATtiny40, ATtiny102, ATtiny104, ATtiny13A,
ATtiny2313A, ATtiny4313, ATtiny24A, ATtiny44A, ATtiny84A, ATtiny25, ATtiny45,
ATtiny85, ATtiny48, ATtiny88, ATtiny261A, ATtiny461A, ATtiny861A, ATtiny441,
ATtiny841, ATtiny828, ATtiny1634, ATtiny87, ATtiny167, ATtiny43U, ATtiny202,
ATtiny204, ATtiny402, ATtiny404, ATtiny406, ATtiny804, ATtiny806, ATtiny807,
ATtiny1604, ATtiny1606, ATtiny1607, ATtiny212, ATtiny214, ATtiny412, ATtiny414,
ATtiny416, ATtiny417, ATtiny814, ATtiny816, ATtiny817, ATtiny1614, ATtiny1616,
ATtiny1617, ATtiny3216, ATtiny3217, ATtiny424, ATtiny426, ATtiny427, ATtiny824,
ATtiny826, ATtiny827, ATtiny1624, ATtiny1626, ATtiny1627, ATtiny3224, ATtiny3226
and ATtiny3227.

The chips need the feature of their core: `rc` for the ATtiny4, ATtiny5,
ATtiny9, ATtiny10, ATtiny20, ATtiny40, ATtiny102 and ATtiny104, `xt` for the
tinyAVR 0-, 1- and 2-series, which are the ATtiny202 and those after it above, and
`classic` for the others. None is on by default.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
