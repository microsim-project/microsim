//! How long the CPU waits for the peripherals and the RTC memory.
//!
//! No document has it. The cycles are measured with mpccr on an ESP32-C3 of
//! revision 0.4 on a carrier board, with the same program in the SRAM.

use microsim_core::peripheral::Size;

use crate::chip::{Bus, DRAM, chip, iram, pll_set};

const SYSCLK_CONF: u32 = 0x600C_0058;
const CPU_PER_CONF: u32 = 0x600C_0008;

const RTC_MEMORY: u32 = 0x5000_1000;
const GPIO_OUT: u32 = 0x6000_4004;
const RTC_STORE0: u32 = 0x6000_8050;
const CPU_INTR_FROM_CPU_0: u32 = 0x600C_0028;

const S0: usize = 8;

/// Store the cycles that 0, 1, 2, 3 and 8 loads from the address in s0 take
/// with the read of the counter, and then those of the stores, each after a
/// load. It waits until s0 is set.
const PROGRAM: &[u8] = iram!(
    "
    .macro measure n, before, access
    .balign 32
    \\before
    csrr a4, 0x7E2
    .rept \\n
    \\access
    .endr
    csrr a5, 0x7E2
    sub a5, a5, a4
    sw a5, 0(s1)
    addi s1, s1, 4
    .endm
    .macro series before, access
    measure 0, \"\\before\", \"\\access\"
    measure 1, \"\\before\", \"\\access\"
    measure 2, \"\\before\", \"\\access\"
    measure 3, \"\\before\", \"\\access\"
    measure 8, \"\\before\", \"\\access\"
    .endm
    1:
    beqz s0, 1b
    lui s1, 0x3FC81
    csrwi 0x7E0, 1
    series \"nop\", \"lw a3, 0(s0)\"
    series \"lw a1, 0(s0)\", \"sw a1, 0(s0)\"
    j .
    "
);

/// The cycles of the loads and of the stores at `address`, with the CPU at 160
/// MHz and its bus at 80 MHz, or with both at 20 MHz.
fn cycles(address: u32, is_fast: bool) -> [Vec<u32>; 2] {
    let mut mcu = chip(PROGRAM);
    if is_fast {
        pll_set(&mut mcu, 480);
        mcu.set(CPU_PER_CONF, 1 << 3 | 1 << 2 | 1);
        mcu.set(SYSCLK_CONF, 1 << 10);
    }
    mcu.cpu.set_x(S0, address);
    mcu.run(1_000).unwrap();
    let cycles = |n: u32| mcu.mem.peek(DRAM + 0x1000 + 4 * n, Size::Word).unwrap();
    [(0..5).map(cycles).collect(), (5..10).map(cycles).collect()]
}

/// Each is within a cycle of `expected`, as the bus's clock has two cycles of
/// the CPU, and an access can start in either.
#[track_caller]
fn assert_near(cycles: &[u32], expected: [u32; 5]) {
    let near = cycles.iter().zip(expected).all(|(&cycles, expected)| cycles.abs_diff(expected) < 2);
    assert!(near, "{cycles:?}, not {expected:?}");
}

/// The chip had the same cycles at GPIO, IO_MUX, UART0, SYSTIMER, TIMG0 and
/// SHA.
#[test]
fn an_access_to_a_peripheral_takes_cycles_of_the_cpu_and_of_its_bus() {
    let [loads, stores] = cycles(GPIO_OUT, true);
    assert_near(&loads, [1, 2, 8, 14, 44]);
    assert_near(&stores, [6, 8, 17, 25, 65]);
    // Measured at 80 MHz, where the bus has the CPU's clock too.
    let [loads, stores] = cycles(GPIO_OUT, false);
    assert_eq!(loads, [1, 2, 6, 10, 30]);
    assert_eq!(stores, [4, 5, 10, 15, 40]);
}

/// The chip had the same cycles at SYSTEM, the interrupt matrix, EXTMEM and
/// ASSIST_DEBUG, at 160 MHz and at 80 MHz.
#[test]
fn an_access_to_the_registers_of_the_system_takes_cycles_of_the_cpu_alone() {
    for is_fast in [true, false] {
        let [loads, stores] = cycles(CPU_INTR_FROM_CPU_0, is_fast);
        assert_eq!(loads, [1, 2, 4, 6, 16]);
        assert_eq!(stores, [2, 3, 6, 9, 24]);
    }
}

#[test]
fn an_access_to_the_rtc_memory_takes_cycles_of_the_cpu_alone() {
    let [loads, _] = cycles(RTC_MEMORY, true);
    assert_eq!(loads, [1, 2, 4, 6, 16]);
}

/// The chip took from 26 to 29, 50 to 53 and 170 to 173 cycles for two, three
/// and eight loads at 80 MHz, and from 51 to 54, 100 to 102 and 339 to 342 at
/// 160 MHz. The eFuses had the same.
#[test]
fn an_access_to_the_rtc_controller_takes_24_cycles_of_its_bus() {
    let [loads, stores] = cycles(RTC_STORE0, false);
    assert_eq!(loads, [1, 2, 26, 50, 170]);
    assert_eq!(stores, [24, 25, 49, 73, 193]);
    let [loads, _] = cycles(RTC_STORE0, true);
    assert_near(&loads, [1, 2, 50, 98, 338]);
}
