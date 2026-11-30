; twi10.s : TWI 63F54, 10-bit address $2A5 (TEN) ; the EEPROM at $7A (%1111010) acknowledges the header (see run_twi.py).
; The low byte of the address ($A5) is taken by the EEPROM as its word address.  Results at $FFFC0100.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
TWI     = $FFFEB000
RES     = $FFFC0100
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldx     #TWI
        ldy     #RES
        ldq     #$000502A5
        stq     4,x             ; D = 5, address $2A5
        lda     #$01
        sta     2,x             ; TEN
        lda     6,x
        sta     ,y+             ; 0 : $F2
        lda     #$3C
        ldb     #$09
        bsr     cmd             ; START : header (write), $A5, $3C, STOP
        lda     2,x
        sta     ,y+             ; 1 : $49 (TXE, ACK, TEN)
        ldb     #$0B
        stb     1,x             ; START R/W STOP : header, $A5, Sr, header (read), one byte
rw:     lda     2,x
        bpl     rw
        lda     ,x
        sta     ,y+             ; 2 : $3C
        bsr     wait
        lda     3,x
        sta     ,y+             ; 3 : $01
        lda     #$FF
        sta     ,y+             ; 4 : end mark
fin:    bra     fin

cmd:    sta     ,x
        stb     1,x
wait:   lda     2,x
        bita    #$02
        bne     wait
        rts

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
