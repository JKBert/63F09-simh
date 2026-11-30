; ps2.s : PS/2 63F20 without devices (SET PS2 NOKEYBOARD, NOMOUSE / soc63f09, which has no model of the lines) : registers,
; a byte sent to nobody (TXERR after 21.8 ms), the interrupt EIRQ10.  Results at $FFFC0100 (see run_ps2.py).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
PS2     = $FFFE2000
RES     = $FFFC0100
CNT     = $FFFC01F0
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldx     #PS2
        ldy     #RES
        clr     CNT
        lda     ,x
        sta     ,y+             ; 0 : status $00
        lda     2,x
        sta     ,y+             ; 1 : count 0
        lda     1,x
        sta     ,y+             ; 2 : empty FIFO : 0
        lda     #$01
        sta     ,x              ; EN
        lda     3,x
        sta     ,y+             ; 3 : lines $03
        lda     #$FF
        sta     1,x             ; to the keyboard : nobody
        lda     ,x
        sta     ,y+             ; 4 : $02 (TXBUSY)
        bsr     wait
        sta     ,y+             ; 5 : $10 (TXERR)
        lda     #$05
        sta     ,x              ; TXIE
        lda     ,x
        sta     ,y+             ; 6 : $90 (IRQ)
        lda     #$0D
        sta     ,x              ; CLR
        lda     #20             ; the clear crosses into SYSCLK and the flags come back : a few cycles
c1:     deca
        bne     c1
        lda     ,x
        sta     ,y+             ; 7 : $00
; the mouse channel, with the interrupt
        lda     #$05
        sta     4,x             ; EN, TXIE
        eni
        lda     #$F4
        sta     5,x
        ldq     #2000000
w1:     lda     CNT
        bne     d1
        decq
        bne     w1
d1:     dii
        sta     ,y+             ; 8 : 1 interrupt
        lda     4,x
        sta     ,y+             ; 9 : $00 (cleared by the handler)
        lda     #$FF
        sta     ,y+             ; 10 : end mark
fin:    bra     fin

wait:   lda     ,x
        bita    #$02
        bne     wait
        rts

eirq10: pshs    a
        lda     #$0D
        sta     PS2+4           ; CLR : the interrupt falls
        inc     CNT
        puls    a
        rti

        .section .vectors,"a"
        .fill   20,1,0
        .fdb    %lo16(eirq10)   ; EIRQ10 : $FFD4
        .fill   40,1,0
        .fdb    %lo16(_start)
