; spi.s : SPI 63F52 as a master, with the test slave on SS0 (it answers the previous byte, $A5 first) ; results at $FFFC0100.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
SPI     = $FFFEC000
RES     = $FFFC0100
CNT     = $FFFC01F0
LAST    = $FFFC01F1
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldx     #SPI
        ldy     #RES
        clr     CNT
; after the reset
        lda     1,x
        sta     ,y+             ; 0 : $40 (TXE)
        ldd     2,x
        std     ,y++            ; 1-2 : $FFFF
; the divisor
        lda     #$01
        sta     1,x
        ldd     #$0123
        std     ,x              ; the write of +1 closes the access
        lda     1,x
        sta     ,y+             ; 3 : $40
        lda     #$01
        sta     1,x
        ldd     ,x              ; the read of +1 closes it too
        std     ,y++            ; 4-5 : $0123
        lda     1,x
        sta     ,y+             ; 6 : $40
        lda     #$01
        sta     1,x
        ldd     #3
        std     ,x              ; D = 3 : 50 MHz
        clr     1,x             ; master, mode 0
        ldd     #$FFFE
        std     2,x             ; SS0 selected
; two bytes
        lda     #$11
        bsr     xfer
        sta     ,y+             ; 7 : $A5
        lda     #$22
        bsr     xfer
        sta     ,y+             ; 8 : $11
; the transmit register : $33 is taken at once, $44 waits, $55 replaces it.  D = 999 : a byte lasts 16000 periods of PERCLK (40 us)
        lda     #$01
        sta     1,x
        ldd     #999
        std     ,x
        lda     #$33
        sta     ,x
        lda     #$44
        sta     ,x
        lda     1,x
        anda    #$40
        sta     ,y+             ; 9 : TXE 0 ($44 waits)
        lda     #$55
        sta     ,x
        bsr     rx
        sta     ,y+             ; 10 : $22
        bsr     rx
        sta     ,y+             ; 11 : $33
        lda     #$66
        bsr     xfer
        sta     ,y+             ; 12 : $55 ($44 was replaced)
; a byte arrives while DR is set : it is kept and DR rises again
        lda     #$77
        sta     ,x
        lda     #$88
        sta     ,x
        ldu     #20000
dl:     leau    -1,u
        cmpu    #0
        bne     dl              ; both bytes are over (more than 80 us)
        lda     ,x              ; the newest byte
        sta     ,y+             ; 13 : $77
        lda     1,x
        anda    #$80
        sta     ,y+             ; 14 : $80 (DR again)
        lda     ,x
        sta     ,y+             ; 15 : $77
        lda     1,x
        anda    #$80
        sta     ,y+             ; 16 : 0
; interrupt EIRQ13 on DR
        lda     #$20
        sta     1,x             ; RXIE
        eni
        lda     #$99
        sta     ,x
        ldu     #20000
w1:     lda     CNT
        bne     d1
        leau    -1,u
        cmpu    #0
        bne     w1
d1:     dii
        sta     ,y+             ; 17 : 1 interrupt
        lda     LAST
        sta     ,y+             ; 18 : $88 (read by the handler)
        clr     1,x
        ldd     #$FFFF
        std     2,x
        ldd     2,x
        std     ,y++            ; 19-20 : $FFFF
        lda     #$FF
        sta     ,y+             ; 21 : end mark
fin:    bra     fin

; sends A, returns the byte received in A
xfer:   sta     ,x
rx:     lda     1,x
        bpl     rx
        lda     ,x
        rts

eirq13: pshs    a
        lda     SPI             ; clears DR
        sta     LAST
        inc     CNT
        puls    a
        rti

        .section .vectors,"a"
        .fill   26,1,0
        .fdb    %lo16(eirq13)   ; EIRQ13 : $FFDA
        .fill   34,1,0
        .fdb    %lo16(_start)
