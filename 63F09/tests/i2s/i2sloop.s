; i2sloop.s : I2S 63F35 with SD_IN = SD_OUT (SET I2S LOOP, simulator only) : eight 16-bit samples sent and received,
; the same samples in the WAV file attached to the I2S.  Results at $FFFC0100 (see run_i2s.py).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
I2S     = $FFFE3000
RES     = $FFFC0100
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldu     #I2S
        ldy     #RES
        lda     #$04            ; 16-bit samples, nothing enabled
        sta     ,u
        ldx     #samples
        ldw     #16
        pshs    y
        leay    1,u
        tfm     x+,y
        puls    y
        ldd     #16
        std     4,u             ; RXTHR
        lda     #$07            ; transmit and receive
        sta     ,u
w1:     lda     ,u
        bita    #$04            ; TXUNDER : the eight samples are gone
        beq     w1
        clr     ,u              ; the clocks stop at the end of the frame
w2:     lda     ,u
        bita    #$40
        bne     w2
        ldx     #RES
        ldw     #16
        pshs    y
        leay    1,u
        tfm     y,x+            ; 0-15 : the samples received
        puls    y
        lda     #$FF
        sta     RES+16          ; 16 : end mark
done:   bra     done

samples:.fdb    $1234,$5678,$9ABC,$DEF0,$0001,$FFFF,$8000,$7FFF

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
