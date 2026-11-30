; pia.s : PIA 63F21 n0 (see run_pia.py), results at $FFFC0100.  The program shows its phase on PA3-PA0 (outputs) ; the script
; then drives C1 and C2 : phase 1 C1 up then down, 2 C1 up, 3 C2 down then released, 4 C1 down.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
PIA     = $FFFEF000
RES     = $FFFC0100
CNT     = $FFFC01F0
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldu     #PIA
        ldy     #RES
        clr     CNT
; after the reset
        lda     1,u
        sta     ,y+             ; 0 : control $00
        lda     ,u
        sta     ,y+             ; 1 : DDR $00
; direction and data
        lda     #$0F
        sta     ,u              ; DDR : PA3-PA0 outputs
        lda     #$04
        sta     1,u             ; data register
        lda     #$A5
        sta     ,u
        lda     ,u
        sta     ,y+             ; 2 : $F5 (inputs pulled up)
        clr     1,u
        lda     ,u
        sta     ,y+             ; 3 : DDR $0F
        lda     #$3C
        sta     1,u             ; C2 output, high (111)
        lda     1,u
        sta     ,y+             ; 4 : $3C
        lda     #$34
        sta     1,u             ; C2 low (110)
; phase 1 : flag of C1, falling edge
        lda     #$04
        sta     1,u
        lda     ,u              ; flags cleared
        lda     #$01
        sta     ,u              ; phase 1
        bsr     wait7
        sta     ,y+             ; 5 : $84
        lda     ,u              ; acknowledges
        lda     1,u
        sta     ,y+             ; 6 : $04
; phase 2 : rising edge of C1, interrupt EIRQ19
        lda     #$07
        sta     1,u
        eni
        lda     #$02
        sta     ,u              ; phase 2
        ldx     #0
w2:     lda     CNT
        bne     d2
        leax    1,x
        cmpx    #60000
        bne     w2
d2:     dii
        sta     ,y+             ; 7 : 1 interrupt
        lda     1,u
        sta     ,y+             ; 8 : $07 (acknowledged by the handler)
; phase 3 : flag of C2, input, falling edge
        lda     #$04
        sta     1,u
        lda     #$03
        sta     ,u              ; phase 3
        ldx     #0
w3:     lda     1,u
        bita    #$40
        bne     d3
        leax    1,x
        cmpx    #60000
        bne     w3
d3:     sta     ,y+             ; 9 : $44
        lda     ,u
        lda     1,u
        sta     ,y+             ; 10 : $04
; phase 4 : handshake (100) : the read clears C2, an active edge of C1 (falling) sets it and the flag
        lda     #$24
        sta     1,u
        lda     ,u              ; C2 = 0
        lda     #$04
        sta     ,u              ; phase 4
        bsr     wait7
        sta     ,y+             ; 11 : $A4
        lda     #$FF
        sta     ,y+             ; 12 : end mark
fin:    bra     fin

wait7:  ldx     #0
w7:     lda     1,u
        bmi     d7
        leax    1,x
        cmpx    #60000
        bne     w7
d7:     rts

eirq19: pshs    a
        lda     PIA             ; acknowledges the flag
        inc     CNT
        puls    a
        rti

        .section .vectors,"a"
        .fill   38,1,0
        .fdb    %lo16(eirq19)   ; EIRQ19 : $FFE6
        .fill   22,1,0
        .fdb    %lo16(_start)
