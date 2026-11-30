; twi.s : TWI 63F54 (master) with an I2C EEPROM at $50 (SET TWI EEPROM=50 / soc63f09 --twi-eeprom 0x50), results at $FFFC0100.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
TWI     = $FFFEB000
RES     = $FFFC0100
CNT     = $FFFC01F0
LAST    = $FFFC01F1
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldx     #TWI
        ldy     #RES
        clr     CNT
; after the reset
        lda     2,x
        sta     ,y+             ; 0 : control $40 (TXE)
        lda     3,x
        sta     ,y+             ; 1 : state $01 (ready)
        lda     6,x
        sta     ,y+             ; 2 : $F0
        lda     1,x
        sta     ,y+             ; 3 : no command waiting
        ldq     #$00050050
        stq     4,x             ; D = 5, device $50
; write $3C, $5B at $10
        lda     #$10
        ldb     #$01
        bsr     cmd             ; START, $50 write, $10
        lda     2,x
        sta     ,y+             ; 4 : $48 (TXE, ACK)
        lda     3,x
        sta     ,y+             ; 5 : $07 (hold : the transaction is open)
        lda     #$3C
        ldb     #$01
        bsr     cmd             ; next byte
        lda     #$5B
        ldb     #$09
        bsr     cmd             ; next byte and STOP
        lda     3,x
        sta     ,y+             ; 6 : $01
; random read : word address, then repeated START and one byte without MACK, STOP
        lda     #$10
        ldb     #$01
        bsr     cmd
        ldb     #$0B
        bsr     rcmd
        sta     ,y+             ; 7 : $3C
        bsr     wait
        lda     2,x
        sta     ,y+             ; 8 : $48
; sequential read : word address, one byte with MACK, one without
        lda     #$10
        ldb     #$01
        bsr     cmd
        ldb     #$07
        bsr     rcmd
        sta     ,y+             ; 9 : $3C
        bsr     wait
        lda     3,x
        sta     ,y+             ; 10 : $07
        ldb     #$0B
        bsr     rcmd
        sta     ,y+             ; 11 : $5B
        bsr     wait
; nobody at $51
        lda     #$51
        sta     7,x
        lda     #$99
        ldb     #$01
        bsr     cmd
        lda     2,x
        sta     ,y+             ; 12 : $44 (TXE, AERR)
        lda     3,x
        sta     ,y+             ; 13 : $01 (the controller sent the STOP)
        lda     #$50
        sta     7,x
; interrupt EIRQ12 on DR
        lda     #$10
        ldb     #$01
        bsr     cmd
        lda     #$20
        sta     2,x             ; RXIE
        eni
        lda     #$0B
        sta     1,x
        ldu     #50000
w1:     lda     CNT
        bne     d1
        leau    -1,u
        cmpu    #0
        bne     w1
d1:     dii
        sta     ,y+             ; 14 : 1 interrupt
        lda     LAST
        sta     ,y+             ; 15 : $3C
        bsr     wait
        lda     #$FF
        sta     ,y+             ; 16 : end mark
fin:    bra     fin

; A : byte to send, B : command ; waits until the controller is free
cmd:    sta     ,x
        stb     1,x
wait:   lda     2,x
        bita    #$02
        bne     wait
        rts
; B : read command ; returns the byte received in A
rcmd:   stb     1,x
rw:     lda     2,x
        bpl     rw
        lda     ,x
        rts

eirq12: pshs    a
        lda     TWI
        sta     LAST
        inc     CNT
        puls    a
        rti

        .section .vectors,"a"
        .fill   24,1,0
        .fdb    %lo16(eirq12)   ; EIRQ12 : $FFD8
        .fill   36,1,0
        .fdb    %lo16(_start)
