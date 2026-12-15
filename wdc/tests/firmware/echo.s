; Greet on the W65C51N, then send back every byte it receives.
;
; 19,200 baud, 8 data bits and 1 stop bit. The W65C51N cannot tell when a
; byte has gone out, so each one is followed by a wait longer than its
; frame: 10 bits, 521 us.

DATA    = $4000
STATUS  = $4001
COMMAND = $4002
CONTROL = $4003

.segment "CODE"

reset:
        ldx #$FF
        txs
        sei             ; IRQB only ends WAI
        lda #$1F        ; 19,200 baud from the generator, for both directions
        sta CONTROL
        lda #$09        ; DTR, and the receiver's interrupt
        sta COMMAND
        ldy #0
greet:
        lda hello,y
        beq echo
        jsr send
        iny
        bra greet

echo:
        wai
        lda STATUS      ; which clears IRQB
        and #$08        ; RDRF
        beq echo
        lda DATA
        jsr send
        bra echo

; Send A, and wait until it has gone out: 2 + 106 * 5 - 1 + 6 cycles after
; the write, 537 us at 1 MHz.
send:
        sta DATA
        ldx #106
wait:
        dex
        bne wait
        rts

hello:
        .byte "Hello from the W65C02S!", $0A, 0

.segment "VECTORS"
        .word reset, reset, reset
