; arp.s : Ethernet 63F62 attached to the NAT of the simulator (ATTACH ETH nat:) : an ARP request for the gateway 10.0.2.2,
; then the answer.  Simulator only (see run_eth.py).  Results at $FFFC0100.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
ETH     = $FFFE0000
RES     = $FFFC0100
BUF     = $FFFC1000
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldu     #ETH
        ldy     #RES
        ldx     #req+6          ; own address : the source of the request
        lda     ,x+
        sta     4,u
        lda     ,x+
        sta     5,u
        lda     ,x+
        sta     6,u
        lda     ,x+
        sta     7,u
        lda     ,x+
        sta     8,u
        lda     ,x+
        sta     9,u
        lda     #$07            ; RX_EN, TX_EN, BCAST
        sta     ,u
        ldx     #req
        ldw     #42
        pshs    y
        ldy     #ETH+$18
        tfm     x+,y
        puls    y
        ldd     #42
        std     $1C,u
        lda     #1
        sta     $1E,u
; the frames received : an ARP answer is kept, the others are dropped
wait:   lda     1,u
        bita    #$01
        beq     wait
        ldd     $12,u
        std     BUF+1600
        ldx     #BUF
        ldw     #42
        pshs    y
        ldy     #ETH+$10
        tfm     y,x+
        puls    y
        lda     #1
        sta     $14,u           ; NEXT
        ldd     BUF+12
        cmpd    #$0806
        bne     wait
        ldd     BUF+20
        cmpd    #$0002
        bne     wait
        ldd     BUF+1600
        std     ,y++            ; 0-1 : length (60 at least)
        ldd     BUF+12
        std     ,y++            ; 2-3 : $0806
        ldd     BUF+20
        std     ,y++            ; 4-5 : $0002 (answer)
        ldq     BUF+28
        stq     ,y++            ; 6-9 : $0A000202 (10.0.2.2) ; ,Y++ moves by the size of the data
        ldq     BUF+38
        stq     ,y++            ; 10-13 : $0A00020F (10.0.2.15, us)
        lda     #$FF
        sta     ,y              ; 14 : end mark
done:   bra     done

req:    .fcb    $FF,$FF,$FF,$FF,$FF,$FF, $02,$00,$00,$00,$00,$01, $08,$06
        .fcb    $00,$01, $08,$00, $06, $04, $00,$01
        .fcb    $02,$00,$00,$00,$00,$01, 10,0,2,15
        .fcb    $00,$00,$00,$00,$00,$00, 10,0,2,2

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
