; Blink PB0 of the board's W65C22: T1 runs freely and interrupts every
; 50,000 cycles, 50 ms at 1 MHz, and the handler toggles the pin. The core
; sleeps in WAI in between.

ORB  = $6000
DDRB = $6002
T1CL = $6004
T1CH = $6005
ACR  = $600B
IER  = $600E

; The pin's level, kept in RAM: a read of ORB would read PB1 to PB7, which
; are inputs that nothing drives.
led  = $00

; T1 times out every N + 2 cycles in free-run mode. W65C22 datasheet of
; 2010-09-13, figure 2-4.
PERIOD = 50000 - 2

.segment "CODE"
reset:
        ldx #$FF
        txs
        stz led
        lda #$01
        sta DDRB        ; PB0 is an output, low
        lda #$40
        sta ACR         ; T1 runs freely
        lda #$C0
        sta IER         ; T1 interrupts
        lda #<PERIOD
        sta T1CL
        lda #>PERIOD
        sta T1CH        ; T1 starts
        cli
sleep:
        wai
        bra sleep

irq:
        bit T1CL        ; clears T1's flag
        lda led
        eor #$01
        sta led
        sta ORB
        rti

.segment "VECTORS"
        .word reset, reset, irq
