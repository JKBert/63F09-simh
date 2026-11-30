; amc.s : control page of the AMC 63F42 (windows), results at $FFFC0100 (see run_amc.py).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
; Memories : 64-bit side at $F00000000 (16 MB), byte side at $F00100000 (64 KB) ; the window covers $00100000-$0010FFFF.
AMC     = $FFFE1000
RES     = $FFFC0100
ADR     = $00100010
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldx     #AMC
        ldy     #RES
; after the reset
        lda     ,x
        sta     ,y+             ; 0 : BASE0 MSB 0
        lda     6,x
        sta     ,y+             ; 1 : ATTR0 0
        lda     $20,x
        sta     ,y+             ; 2 : LINK_STATUS 0
        lda     $21,x
        sta     ,y+             ; 3 : LINK_CTRL 0
; shadow copies
        lda     #$F0
        sta     ,x
        lda     #$01
        sta     1,x
        clr     2,x             ; BASE0 = $F00100 (A35-A12)
        lda     #$FF
        sta     3,x
        sta     4,x
        lda     #$F0
        sta     5,x             ; MASK0 = $FFFFF0 : 64 KB
        lda     ,x
        sta     ,y+             ; 4 : still 0 (shadow)
        lda     #$C0
        sta     6,x             ; ATTR0 : EN, bit 6 written 1 (reserved), byte side, ATT 0
        lda     ,x
        sta     ,y+             ; 5 : $F0
        lda     1,x
        sta     ,y+             ; 6 : $01
        lda     5,x
        sta     ,y+             ; 7 : $F0
        lda     6,x
        sta     ,y+             ; 8 : $80 (bit 6 reads 0)
        lda     $46,x
        sta     ,y+             ; 9 : $80 (the registers repeat every 64 bytes)
; byte side, then 64-bit side at the same address
        lda     #$5A
        sta     >ADR            ; byte side
        clr     6,x             ; window 0 off
        lda     >ADR
        sta     ,y+             ; 10 : 0 (64-bit side, untouched)
        lda     #$A5
        sta     >ADR            ; 64-bit side
        lda     #$80
        sta     6,x             ; window 0 on again (the effective BASE and MASK are kept)
        lda     >ADR
        sta     ,y+             ; 11 : $5A
; priority : window 1 over the same range, 64-bit (W64)
        lda     #$F0
        sta     8,x
        lda     #$01
        sta     9,x
        clr     10,x
        lda     #$FF
        sta     11,x
        sta     12,x
        lda     #$F0
        sta     13,x
        lda     #$A0
        sta     14,x            ; ATTR1 : EN, W64
        lda     >ADR
        sta     ,y+             ; 12 : $5A (window 0 wins)
        clr     6,x
        lda     >ADR
        sta     ,y+             ; 13 : $A5 (window 1 : 64-bit side)
        clr     14,x
; byte side without memory : window 2 over $00200000
        lda     #$F0
        sta     16,x
        lda     #$02
        sta     17,x
        clr     18,x
        lda     #$FF
        sta     19,x
        sta     20,x
        sta     21,x
        lda     #$80
        sta     22,x
        lda     >$00200000
        sta     ,y+             ; 14 : $FF
        clr     22,x
; LINK_CTRL : RST_n kept, LINK_EN stays 0
        lda     #$03
        sta     $21,x
        lda     $21,x
        sta     ,y+             ; 15 : $02
        lda     #$FF
        sta     ,y+             ; 16 : end mark
fin:    bra     fin

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
