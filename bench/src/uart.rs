//! UARTs that echo in upper case what a serial port sends them.
//!
//! The port sends [`LENGTH`] bytes in lines, and waits for the answer after
//! each. The chip answers a byte while the next arrives. The rate counts a byte
//! once, not both ways. The firmware sets itself up before the measurement
//! starts.

use microsim_asm::{msp430_asm, thumb_asm};
use microsim_core::chip::{Core, Standalone};
use microsim_core::param::Param;
use microsim_core::sim::{Stop, Time};
use microsim_devices::serial::SerialPort;
use microsim_loader::{EM_ARM, elf_parse, ihex_parse};
use microsim_rp::rp2040;
use microsim_stm8::stm8s103;
use microsim_stm32::{stm32c031, stm32f411};

use crate::benchmark::{Benchmark, Run, Work, firmware, prepared};
use crate::boards;

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32c031/uart", prepare: stm32c031 },
    Benchmark { name: "stm32f411/uart", prepare: stm32f411 },
    Benchmark { name: "rp2040/uart", prepare: rp2040 },
    Benchmark { name: "nrf52840/uarte", prepare: nrf52840 },
    Benchmark { name: "lpc55s69/usart", prepare: lpc55s69 },
    Benchmark { name: "esp32c3/uart", prepare: esp32c3 },
    Benchmark { name: "atmega328p/usart", prepare: atmega328p },
    Benchmark { name: "ch32v003/usart", prepare: ch32v003 },
    Benchmark { name: "stm8s103/uart", prepare: stm8s103 },
    Benchmark { name: "msp430g2553/uart", prepare: msp430g2553 },
];

/// The bytes that the port sends.
const LENGTH: usize = 256;

/// A line, short enough for the buffer of firmware that answers more slowly
/// than the bytes arrive.
const LINE: &[u8; 32] = b"the quick brown fox jumps over..";

/// When every chip has started and its firmware is ready.
const SET_UP: Time = Time::from_ms(5);

/// USART2, from interrupts.
fn stm32c031() -> Run {
    let config = stm32c031::Config::new(stm32c031::device()).skip_start_up();
    let mut mcu = stm32c031::Standalone::new(config).unwrap();
    let elf = firmware("stm32/tests/firmware/echo.elf");
    mcu.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    echo(mcu, ["PA3", "PA2"], 115_200)
}

/// USART2, the older kind, from interrupts.
fn stm32f411() -> Run {
    let config = stm32f411::Config::new(stm32f411::device()).skip_start_up();
    let mcu = stm32f411::Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd));
    let mut mcu = mcu.unwrap();
    let elf = firmware("stm32/tests/firmware/f411/echo.elf");
    mcu.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    echo(mcu, ["PA3", "PA2"], 115_200)
}

/// UART0, polled.
fn rp2040() -> Run {
    let config =
        rp2040::Config::new(rp2040::device(), &crate::rp2040::rom(RP2040)).params(Param::Typical);
    echo(rp2040::Standalone::new(config).unwrap(), ["GPIO1", "GPIO0"], 115_200)
}

/// UARTE0, which moves each byte by EasyDMA, from interrupts.
fn nrf52840() -> Run {
    let mcu = boards::nrf52840(&firmware("nrf/tests/firmware/echo.elf"));
    echo(mcu, ["P1.12", "P1.11"], 250_000)
}

/// The USART of Flexcomm 0, polled.
fn lpc55s69() -> Run {
    echo(boards::lpc55s69(LPC55S69), ["PIO0_29", "PIO0_30"], 115_200)
}

/// UART0, polled.
fn esp32c3() -> Run {
    echo(boards::esp32c3(ESP32C3), ["GPIO20", "GPIO21"], 115_200)
}

/// USART0, from interrupts.
fn atmega328p() -> Run {
    let mcu = boards::atmega328p(&firmware("avr/tests/firmware/echo.elf"));
    echo(mcu, ["PD0", "PD1"], 38_400)
}

/// USART1, polled.
fn ch32v003() -> Run {
    echo(boards::ch32v003(CH32V003), ["PD6", "PD5"], 115_200)
}

/// UART1, from interrupts.
fn stm8s103() -> Run {
    let config = microsim_stm8::chip::Config::new(stm8s103::device()).skip_start_up();
    let mut mcu = stm8s103::Standalone::new(config).unwrap();
    let hex = String::from_utf8(firmware("stm8/tests/firmware/echo.ihx")).unwrap();
    mcu.load(&ihex_parse(&hex).unwrap()).unwrap();
    echo(mcu, ["PD6", "PD5"], 115_200)
}

/// USCI_A0, polled.
fn msp430g2553() -> Run {
    echo(boards::msp430g2553(MSP430G2553), ["P1.1", "P1.2"], 115_200)
}

/// `mcu` with a serial port at `baud` on its pins `[rx, tx]`, until the last
/// answer is in.
fn echo<C: Core + 'static>(mut mcu: Standalone<C>, pins: [&str; 2], baud: u64) -> Run {
    let [rx, tx] = pins.map(|pin| mcu.pad(pin).unwrap());
    let mut bench = mcu.sim.component_build("bench", None).on(mcu.rails);
    let mut port = SerialPort::new(&mut bench, rx, tx, baud);
    bench.spawn(|cx| async move {
        cx.until(SET_UP).await;
        prepared(&cx).await;
        for _ in 0..LENGTH / LINE.len() {
            port.send(LINE).await;
            let answer = port.bytes_receive(LINE.len()).await;
            assert!(answer == LINE.to_ascii_uppercase(), "not the line in upper case");
        }
        cx.stop();
    });
    assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Requested));
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(200)), Ok(Stop::Requested));
        Work::bytes(LENGTH as u64)
    })
}

/// The ROSC gives 6.5 MHz, so a divisor of 3 and 34/64 makes 115 044 Bd.
const RP2040: &[u8] = thumb_asm!(
    "
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x400120       @ UART0, IO_BANK0 and PADS_BANK0
        str r1, [r0]
        ldr r0, =0x40008000     @ CLOCKS
        ldr r1, =0x800          @ ENABLE
        str r1, [r0, #0x48]     @ CLK_PERI_CTRL
        ldr r0, =0x40034000     @ UART0
        movs r1, #3
        str r1, [r0, #0x24]     @ UARTIBRD
        movs r1, #34
        str r1, [r0, #0x28]     @ UARTFBRD
        movs r1, #0x70          @ 8 bits, with the FIFOs
        str r1, [r0, #0x2C]     @ UARTLCR_H
        ldr r1, =0x40014000     @ IO_BANK0
        movs r2, #2             @ a UART
        str r2, [r1, #0x04]     @ GPIO0_CTRL
        str r2, [r1, #0x0C]     @ GPIO1_CTRL
        ldr r1, =0x301          @ RXE, TXE and UARTEN
        str r1, [r0, #0x30]     @ UARTCR
        movs r2, #0x10          @ RXFE
    1:  ldr r3, [r0, #0x18]     @ UARTFR
        tst r3, r2
        bne 1b
        ldr r1, [r0]            @ UARTDR
        cmp r1, #'a'
        blo 2f
        subs r1, r1, #0x20
    2:  str r1, [r0]            @ the FIFO has room
        b 1b
    "
);

/// The FRO gives 12 MHz, of which 13 times 8 make 115 385 Bd.
const LPC55S69: &[u8] = boards::lpc55s69_asm!(
    "
        .word 0x20008000, main
        .fill 62, 4, 0
        .thumb_func
    main:
        mov r0, #0x40000000     @ SYSCON
        mov r1, #0x2000
        str r1, [r0, #0x220]    @ AHBCLKCTRLSET0: IOCON
        mov r1, #0x800
        str r1, [r0, #0x224]    @ AHBCLKCTRLSET1: Flexcomm 0
        movs r1, #2
        str r1, [r0, #0x2B0]    @ FCCLKSEL0: the FRO of 12 MHz
        ldr r0, =0x40001000     @ IOCON
        ldr r1, =0x101          @ function 1, digital
        str r1, [r0, #0x74]     @ PIO0_29: RXD
        str r1, [r0, #0x78]     @ PIO0_30: TXD
        ldr r0, =0x40086000     @ Flexcomm 0
        movs r1, #1
        str r1, [r0, #0xFF8]    @ PSELID: a USART
        movs r1, #12
        str r1, [r0, #0x20]     @ BRG: 13 clocks
        movs r1, #7
        str r1, [r0, #0x28]     @ OSR: 8 of them a bit
        movs r1, #3
        str r1, [r0, #0xE00]    @ FIFOCFG: both
        movs r1, #5
        str r1, [r0]            @ CFG: 8 bits, ENABLE
    1:  ldr r1, [r0, #0xE04]    @ FIFOSTAT
        tst r1, #0x40           @ RXNOTEMPTY
        beq 1b
        ldrb r1, [r0, #0xE30]   @ FIFORD
        cmp r1, #'a'
        blo 2f
        subs r1, r1, #0x20
    2:  str r1, [r0, #0xE20]    @ FIFOWR, which has room
        b 1b
    "
);

/// The crystal gives 40 MHz, so a divisor of 347 and 4/16 makes 115 191 Bd.
const ESP32C3: &[u8] = boards::esp32c3_asm!(
    "
        li a0, 0x60000000       # UART0, whose pins are its own after reset
        li a1, 0x03700000
        sw a1, 0x78(a0)         # CLK_CONF: the crystal
        li a1, 0x40015B
        sw a1, 0x14(a0)         # CLKDIV
        li a1, 0x1002001C
        sw a1, 0x20(a0)         # CONF0: 8 bits, RXFIFO_RST
        li a1, 0x1000001C
        sw a1, 0x20(a0)
        li a2, 0x61             # a
    1:  lw a1, 0x1C(a0)         # STATUS
        andi a1, a1, 0x3FF      # RXFIFO_CNT
        beqz a1, 1b
        lw a3, 0(a0)            # FIFO
        bltu a3, a2, 2f
        addi a3, a3, -0x20
    2:  sw a3, 0(a0)            # the FIFO has room
        j 1b
    "
);

/// HCLK is 24 MHz, so a divisor of 208 makes 115 385 Bd.
const CH32V003: &[u8] = boards::ch32v003_asm!(
    "
        li a0, 0x40021000       # RCC
        sw zero, 0x04(a0)       # CFGR0: HCLK is the HSI, 24 MHz
        li a1, 0x4020
        sw a1, 0x18(a0)         # APB2PCENR: USART1 and port D
        li a0, 0x40011400       # GPIOD
        li a1, 0x44B44444
        sw a1, 0(a0)            # CFGLR: PD5 multiplexed, PD6 an input
        li a0, 0x40013800       # USART1
        li a1, 208
        sw a1, 0x08(a0)         # BRR
        li a1, 0x200C
        sw a1, 0x0C(a0)         # CTLR1: UE, TE, RE
        li a2, 0x61             # a
    1:  lw a1, 0(a0)            # STATR
        andi a1, a1, 0x20       # RXNE
        beqz a1, 1b
        lw a3, 4(a0)            # DATAR
        bltu a3, a2, 2f
        addi a3, a3, -0x20
    2:  lw a1, 0(a0)
        andi a1, a1, 0x80       # TXE
        beqz a1, 2b
        sw a3, 4(a0)
        j 1b
    "
);

/// SMCLK is the DCO's 16 MHz, for which SLAU144K table 15-4 gives UCBRx = 138
/// and UCBRSx = 7.
const MSP430G2553: &[u8] = msp430_asm!(
    "
        mov #0x5A80, &0x0120    ; WDTCTL: hold
        clr.b &0x0056           ; DCOCTL
        mov.b &0x10F9, &0x0057  ; BCSCTL1 = CALBC1_16MHZ
        mov.b &0x10F8, &0x0056  ; DCOCTL = CALDCO_16MHZ
        mov.b #0x81, &0x0061    ; UCA0CTL1: SMCLK, UCSWRST
        mov.b #138, &0x0062     ; UCA0BR0
        clr.b &0x0063           ; UCA0BR1
        mov.b #0x0E, &0x0064    ; UCA0MCTL: UCBRS = 7
        mov.b #0x06, &0x0026    ; P1SEL: P1.1 and P1.2
        mov.b #0x06, &0x0041    ; P1SEL2
        mov.b #0x80, &0x0061    ; UCA0CTL1: out of reset
    1:  bit.b #1, &0x0003       ; IFG2: UCA0RXIFG
        jz 1b
        mov.b &0x0066, r12      ; UCA0RXBUF
        cmp.b #0x61, r12
        jlo 2f
        sub.b #0x20, r12
    2:  bit.b #2, &0x0003       ; IFG2: UCA0TXIFG
        jz 2b
        mov.b r12, &0x0067      ; UCA0TXBUF
        jmp 1b
    "
);
