//! CAN controllers that answer the frames of another node at 500 kbit/s.
//!
//! The node sends [`LENGTH`] bytes in frames of 8, and waits for the answer
//! after each: the same data, under an identifier that is one higher. The core
//! sleeps until the controller's interrupt. The rate counts a byte once, not
//! both ways. The first exchange, before the measurement starts, shows that the
//! firmware is ready. In the idle cases nothing follows it.

use microsim_asm::thumb_asm;
use microsim_core::chip::{Core, Standalone};
use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Stop, Time};
use microsim_core::units::Frequency;
use microsim_devices::can::CanNode;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_proto::can::{Frame, Id, Pins, transceiver};
use microsim_py32::py32f072;
use microsim_stm32::stm32u545;

use crate::benchmark::{Benchmark, Run, Work, prepared};
use crate::boards::crystal_place;

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32u545/fdcan", prepare: || stm32u545(Case::Frames) },
    Benchmark { name: "stm32u545/fdcan-idle", prepare: || stm32u545(Case::Idle) },
    Benchmark { name: "py32f072/can", prepare: || py32f072(Case::Frames) },
    Benchmark { name: "py32f072/can-idle", prepare: || py32f072(Case::Idle) },
];

#[derive(Clone, Copy)]
enum Case {
    Frames,
    Idle,
}

/// The bytes that the node sends.
const LENGTH: usize = 256;

/// How long the bus is idle.
const IDLE: Time = Time::from_ms(10);

/// When both chips have started and their firmware is ready.
const SET_UP: Time = Time::from_ms(10);

/// FDCAN1, on the HSE of 4 MHz.
fn stm32u545(case: Case) -> Run {
    let config = stm32u545::Config::new(stm32u545::device()).skip_start_up();
    let mut mcu = stm32u545::Standalone::new(config).unwrap();
    let ends = ["PH0", "PH1"].map(|pin| mcu.pad(pin).unwrap());
    crystal_place(&mut mcu.sim, ends, mcu.rails.gnd, Frequency::from_mhz(4));
    mcu.load(&elf_parse(STM32U545, EM_ARM).unwrap()).unwrap();
    run(mcu, ["PA12", "PA11"], case)
}

/// The CAN controller, on the PLL's 48 MHz.
fn py32f072(case: Case) -> Run {
    let config = py32f072::Config::new(py32f072::device()).skip_start_up();
    let mut mcu = py32f072::Standalone::new(config.params(Param::Typical)).unwrap();
    mcu.load(&elf_parse(PY32F072, EM_ARM).unwrap()).unwrap();
    run(mcu, ["PB9", "PB8"], case)
}

/// `mcu` with a transceiver on its pins `[tx, rx]`, and a node on the bus.
fn run<C: Core + 'static>(mut mcu: Standalone<C>, pins: [&str; 2], case: Case) -> Run {
    let [tx, rx] = pins.map(|pin| mcu.pad(pin).unwrap());
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let bus = bench.net_add("CAN");
    let pull_up = bench.driver_add(bus, Electrical::PLACEHOLDER);
    bench.drive(pull_up, Drive::PullUp);
    transceiver(&mut bench, Pins { tx, rx }, bus, Time::from_ns(200));
    let mut node = CanNode::new(&mut bench, bus, 500_000);
    bench.spawn(move |cx| async move {
        cx.until(SET_UP).await;
        exchange(&mut node, 0).await;
        prepared(&cx).await;
        if let Case::Frames = case {
            for n in 1..=LENGTH / 8 {
                exchange(&mut node, n).await;
            }
            cx.stop();
        }
    });
    assert_eq!(mcu.run_until(Time::from_ms(50)), Ok(Stop::Requested));
    let (begin, cycles) = (mcu.now(), mcu.cycles());
    Box::new(move || match case {
        Case::Frames => {
            assert_eq!(mcu.run_until(begin + Time::from_ms(100)), Ok(Stop::Requested));
            Work::bytes(LENGTH as u64)
        }
        Case::Idle => {
            assert_eq!(mcu.advance_to(begin + IDLE), Ok(Stop::Deadline));
            Work::cycles(mcu.cycles() - cycles)
        }
    })
}

/// Sends frame `n`, and checks the answer.
async fn exchange(node: &mut CanNode, n: usize) {
    let data: [u8; 8] = std::array::from_fn(|i| (n * 31 + i * 7) as u8);
    let id = 0x100 + 2 * n as u16;
    node.send(Frame::data(Id::Standard(id), &data)).await;
    let answer = node.receive().await;
    assert_eq!(answer, Frame::data(Id::Standard(id + 1), &data));
    assert!(node.errors().is_empty(), "errors on the bus: {:?}", node.errors());
}

const STM32U545: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .p2align 2
        .word 0x20001000, reset
        .org 0xDC
        .word frame             @ 39: FDCAN1_IT0
        .thumb_func
    reset:
        ldr r0, =0x46020C00     @ RCC
        ldr r1, [r0]
        orr r1, r1, #0x10000
        str r1, [r0]            @ CR: HSEON
    1:  ldr r1, [r0]
        tst r1, #0x20000        @ HSERDY
        beq 1b
        ldr r1, [r0, #0x8C]
        orr r1, r1, #1
        str r1, [r0, #0x8C]     @ AHB2ENR1: GPIOA
        ldr r1, [r0, #0xA0]
        orr r1, r1, #0x200
        str r1, [r0, #0xA0]     @ APB1ENR2: FDCAN1
        ldr r2, =0x42020000     @ GPIOA
        ldr r1, =0x99000
        str r1, [r2, #0x24]     @ AFRH: PA11 and PA12 AF9
        ldr r1, [r2]
        bic r1, r1, #0x01400000
        str r1, [r2]            @ MODER: both alternate
        ldr r4, =0x4000A400     @ FDCAN1
        ldr r5, =0x4000AC00     @ its message RAM
        movs r0, #0
        movs r1, #212
    2:  str r0, [r5], #4
        subs r1, #1
        bne 2b
        movs r0, #1
        str r0, [r4, #0x18]     @ CCCR: INIT
    3:  ldr r1, [r4, #0x18]
        tst r1, #1
        beq 3b
        movs r0, #3
        str r0, [r4, #0x18]     @ CCCR: INIT and CCE
        ldr r0, =0x02000401
        str r0, [r4, #0x1C]     @ NBTP: 8 quanta of 250 ns
        movs r0, #1
        str r0, [r4, #0x54]     @ IE: RF0NE
        str r0, [r4, #0x5C]     @ ILE: EINT0
        ldr r1, =0xE000E104     @ NVIC_ISER1
        movs r0, #0x80
        str r0, [r1]
        movs r0, #0
        str r0, [r4, #0x18]     @ CCCR
    4:  wfi
        b 4b

        .thumb_func
    frame:
        movs r0, #1
        str r0, [r4, #0x50]     @ IR: RF0N
        ldr r0, [r4, #0x90]     @ RXF0S
        ubfx r0, r0, #8, #2     @ F0GI
        movs r1, #72
        ldr r3, =0x4000ACB0     @ Rx FIFO 0
        mla r2, r0, r1, r3
        ldr r3, [r4, #0xC4]     @ TXFQS
        ubfx r3, r3, #16, #2    @ TFQPI
        ldr r6, =0x4000AE78     @ the Tx buffers
        mla r1, r3, r1, r6
        ldr r6, [r2]
        add r6, r6, #0x40000    @ the next identifier
        str r6, [r1]
        ldr r6, [r2, #4]
        and r6, r6, #0xF0000    @ DLC
        str r6, [r1, #4]
        ldr r6, [r2, #8]
        str r6, [r1, #8]
        ldr r6, [r2, #12]
        str r6, [r1, #12]
        str r0, [r4, #0x94]     @ RXF0A
        movs r0, #1
        lsls r0, r3
        str r0, [r4, #0xCC]     @ TXBAR
        bx lr
    "
);

const PY32F072: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20001000, reset
        .org 0xB8
        .word frame             @ 30: CAN
        .thumb_func
    reset:
        ldr r0, =0x40022000     @ FLASH_ACR: a wait state
        ldr r1, [r0]
        movs r2, #1
        orrs r1, r2
        str r1, [r0]
        ldr r0, =0x40021000     @ RCC
        ldr r1, =0x00FF9080
        str r1, [r0, #0x04]     @ ICSCR: the HSI at 24 MHz
        movs r1, #2
        str r1, [r0, #0x0C]     @ PLLCFGR: the HSI, doubled
        ldr r1, =0x01000100
        str r1, [r0]            @ CR: HSION and PLLON
        ldr r2, =0x02000000     @ PLLRDY
    1:  ldr r1, [r0]
        tst r1, r2
        beq 1b
        movs r1, #2
        str r1, [r0, #0x08]     @ CFGR: the PLL
    2:  ldr r1, [r0, #0x08]
        movs r2, #0x38          @ SWS
        ands r1, r2
        cmp r1, #0x10
        bne 2b
        ldr r1, [r0, #0x3C]
        ldr r2, =0x02000000
        orrs r1, r2
        str r1, [r0, #0x3C]     @ APBENR1: CAN
        ldr r1, [r0, #0x34]
        movs r2, #2
        orrs r1, r2
        str r1, [r0, #0x34]     @ IOPENR: GPIOB
        ldr r3, =0x50000400     @ GPIOB
        movs r1, #0x44
        str r1, [r3, #0x24]     @ AFRH: PB8 and PB9 AF4
        ldr r1, [r3]
        ldr r2, =0x50000
        bics r1, r2
        str r1, [r3]            @ MODER: both alternate
        ldr r4, =0x40006400     @ CAN
        ldr r1, =0x0303000A
        str r1, [r4, #0x04]     @ ACBTR: 16 quanta of 125 ns
        ldr r1, =0x77000005
        str r1, [r4, #0x10]     @ RLSSP
        movs r1, #0
        mvns r2, r1
        str r1, [r4, #0x48]     @ ACFC and ACFM: every message
        str r1, [r4, #0x4C]
        str r1, [r4, #0x50]
        str r2, [r4, #0x58]
        str r2, [r4, #0x5C]
        str r2, [r4, #0x60]
        movs r1, #0x80
        ldr r2, [r4, #0x28]
        bics r2, r1
        str r2, [r4, #0x28]     @ MCR: out of reset
        str r1, [r4, #0x18]     @ IER: RIE
        ldr r0, =0xE000E100     @ NVIC_ISER
        ldr r1, =0x40000000
        str r1, [r0]
    3:  wfi
        b 3b

        .thumb_func
    frame:
        ldr r0, =0x40006400     @ CAN
        movs r1, #0x80
        str r1, [r0, #0x14]     @ IFR: RIF
        movs r2, r0
        adds r2, #0x70          @ RBUF
        movs r3, r0
        adds r3, #0x94          @ TBUF
        ldr r1, [r2]
        ldr r0, =0x40000        @ the next identifier
        adds r1, r0
        str r1, [r3]
        ldr r1, [r2, #0x04]     @ FORMAT
        movs r0, #0xF
        ands r1, r0
        str r1, [r3, #0x04]
        movs r1, #0
        str r1, [r3, #0x08]     @ TYPE
        ldr r1, [r2, #0x1C]
        str r1, [r3, #0x1C]     @ DATA
        ldr r1, [r2, #0x20]
        str r1, [r3, #0x20]
        ldr r0, =0x40006400
        ldr r1, [r0, #0x28]
        ldr r2, =0x10001000
        orrs r1, r2
        str r1, [r0, #0x28]     @ MCR: RREL and TPE
        bx lr
    "
);
