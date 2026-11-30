; host.s : RTC RX4111CE on SS2 following the host (default of the simulator) : the time of the day, then a time written by the
; program (Friday 2026-01-02 03:04:05) read back.  Results at $FFFC0100 (see run_spi.py).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
SPI     = $FFFEC000
RES     = $FFFC0100
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldx     #SPI
        ldy     #RES
        lda     #$01
        sta     1,x
        ldd     #99
        std     ,x              ; D = 99 : 2 MHz
        clr     1,x
        bsr     rtime           ; 0-6 : the time of the day
        ldd     #$FFFB          ; write bank 1 from 0 : 05 04 03 20 02 01 26
        std     2,x
        lda     #$10
        bsr     xf
        ldu     #tset
        ldb     #7
wt:     lda     ,u+
        bsr     xf
        decb
        bne     wt
        bsr     desel
        bsr     rtime           ; 7-13 : 05 04 03 20 02 01 26
        lda     #$FF
        sta     ,y+             ; 14 : end mark
fin:    bra     fin

tset:   .fcb    $05,$04,$03,$20,$02,$01,$26

xf:     sta     ,x
xw:     lda     1,x
        bpl     xw
        lda     ,x
        rts
desel:  pshs    d
        ldd     #$FFFF
        std     2,x
        puls    d,pc
rtime:  ldd     #$FFFB
        std     2,x
        lda     #$90
        bsr     xf
        ldb     #7
rt:     bsr     xf
        sta     ,y+
        decb
        bne     rt
        bra     desel

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
