# ATDF files

Microchip's descriptions of the ATmega328P, 168P, 32U4, 2560 and 16U2, copied
unchanged from the Microchip ATmega_DFP pack, version 3.6.299, and those of the
ATtiny4, 5, 9, 10, 20, 40, 102, 104, 13A, 2313A, 4313, 24A, 44A, 84A, 25, 45,
85, 261A, 461A, 861A, 48, 88, 441, 841, 828, 202, 204, 402, 404, 406, 804, 806,
807, 1604, 1606, 1607, 212, 214, 412, 414, 416, 417, 814, 816, 817, 1614, 1616,
1617, 3216, 3217, 424, 426, 427, 824, 826, 827, 1624, 1626, 1627, 3224, 3226,
3227, 1634, 87, 167 and 43U from the ATtiny_DFP pack, version 3.4.278. The
ATtiny861's is there for its pins, which that of the ATtiny861A leaves out. All
are under the licence in `LICENSE.txt` (Apache-2.0).

The crate builds its chips from its own descriptions in `chips`. These files are
witnesses: `tests/atmega48_description.rs`, `tests/atmega16u4_description.rs`,
`tests/atmega640_description.rs`, `tests/atmega8u2_description.rs`,
`tests/attiny13a_description.rs`, `tests/attiny2313a_description.rs`,
`tests/attiny24a_description.rs`, `tests/attiny25_description.rs`,
`tests/attiny261a_description.rs`, `tests/attiny441_description.rs`,
`tests/attiny48_description.rs`, `tests/attiny828_description.rs`,
`tests/attiny1614_description.rs`, `tests/attiny1624_description.rs`,
`tests/attiny1634_description.rs`, `tests/attiny4_description.rs`,
`tests/attiny20_description.rs`, `tests/attiny40_description.rs`,
`tests/attiny102_description.rs`, `tests/attiny87_description.rs` and
`tests/attiny43u_description.rs` check the descriptions against them, and list
every difference with the section of the datasheet that decides it.

They are copies so that the tests run without the `resources` submodule. A
test checks that they still match the packs there. To update them, update the
packs in `resources` and copy them again.

Do not correct these files. A difference belongs in the test's list.
