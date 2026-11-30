; i2s.s : I2S 63F35 without a codec (SD_IN at 0) : FIFOs, thresholds, TXUNDER, the stop at the end of a frame, RXOVER.
; Results at $FFFC0100 (see run_i2s.py).  DIV = 0 : BCLK 12 MHz, a frame of 5.3 us.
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
        lda     ,u
        sta     ,y+             ; 0 : STATUS $22 (RXEMPTY, TXLOW)
        ldd     6,u
        std     ,y++            ; 1-2 : DIV $0003
        clra
        clrb
        std     6,u             ; DIV = 0
        lda     #$04            ; 16-bit samples, nothing enabled
        sta     ,u
; the transmit FIFO filled while the transmitter is off : 4096 bytes kept, the 4097th lost
        ldx     #$FFFF0000
        ldw     #4097
        pshs    y
        leay    1,u
        tfm     x+,y
        puls    y
        ldd     2,u
        std     ,y++            ; 3-4 : TXLEVEL $1000
        lda     ,u
        sta     ,y+             ; 5 : $30 (RXEMPTY, TXFULL)
        ldd     #$1000
        std     2,u             ; TXTHR
        lda     ,u
        sta     ,y+             ; 6 : $32 (TXLOW)
        lda     #$44            ; TXIE
        sta     ,u
        lda     ,u
        sta     ,y+             ; 7 : $B2 (IRQ)
; transmit until the FIFO is empty
        lda     #$05
        sta     ,u
w1:     lda     ,u
        bita    #$04
        beq     w1
        lda     ,u
        sta     ,y+             ; 8 : $66 (ACTIVE, RXEMPTY, TXUNDER, TXLOW)
        ldd     2,u
        std     ,y++            ; 9-10 : $0000
        lda     #$24            ; CLRERR, transmitter off : the clocks stop at the end of the frame
        sta     ,u
w2:     lda     ,u
        bita    #$40
        bne     w2
        lda     ,u
        sta     ,y+             ; 11 : $22
; receive until RXHIGH (16 bytes), stop, read 16 bytes : zeros
        ldd     #16
        std     4,u
        lda     #$06
        sta     ,u
w3:     lda     ,u
        bita    #$01
        beq     w3
        lda     #$04
        sta     ,u
w4:     lda     ,u
        bita    #$40
        bne     w4
        clrb
        lda     #16
r1:     orb     1,u
        deca
        bne     r1
        stb     ,y+             ; 12 : $00
w5:     lda     1,u             ; empties the FIFO
        lda     ,u
        bita    #$20
        beq     w5
        lda     ,u
        sta     ,y+             ; 13 : $22
; receive until RXOVER : the FIFO full
        lda     #$06
        sta     ,u
w6:     lda     ,u
        bita    #$08
        beq     w6
        lda     #$04
        sta     ,u
w7:     lda     ,u
        bita    #$40
        bne     w7
        ldd     4,u
        std     ,y++            ; 14-15 : RXLEVEL $1000
        lda     ,u
        sta     ,y+             ; 16 : $0B (RXOVER, TXLOW, RXHIGH)
        lda     #$20
        sta     ,u              ; CLRERR
        lda     #20             ; the clear crosses into the audio clock and the flags come back : a few cycles
c1:     deca
        bne     c1
        lda     ,u
        sta     ,y+             ; 17 : $03
        lda     #$FF
        sta     ,y+             ; 18 : end mark
done:   bra     done

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
