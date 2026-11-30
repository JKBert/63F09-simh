; ps2dev.s : PS/2 63F20 with the keyboard and the mouse of the simulator (simulator only, see run_ps2.py) : commands and
; answers, keys typed by the script (SET PS2 KEYS=a, then KEYS=b while the keyboard is inhibited), a mouse packet
; (SET PS2 MOUSE=5:-3:1).  Results at $FFFC0100.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
PS2     = $FFFE2000
RES     = $FFFC0100
        .text
        .globl  _start, bk1, bk2, bk3
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldx     #PS2
        ldy     #RES
        lda     #$01
        sta     ,x              ; EN
        lda     #$FF
        ldb     #2
        bsr     kcmd            ; 0-1 : FA AA
        lda     #$F2
        ldb     #3
        bsr     kcmd            ; 2-4 : FA AB 83
        lda     #$ED
        ldb     #1
        bsr     kcmd            ; 5 : FA
        lda     #$07
        ldb     #1
        bsr     kcmd            ; 6 : FA
        lda     #$F0
        ldb     #1
        bsr     kcmd            ; 7 : FA
        clra
        ldb     #2
        bsr     kcmd            ; 8-9 : FA 02 (scan code set 2)
        lda     #$EE
        ldb     #1
        bsr     kcmd            ; 10 : EE
        lda     #$11
        ldb     #1
        bsr     kcmd            ; 11 : FE (unknown command)
bk1:    ldb     #3
        bsr     rx              ; 12-14 : 1C F0 1C ('a', typed by the script)
        clr     ,x              ; inhibited : 'b' waits in the keyboard
bk2:    ldq     #500000
w1:     decq
        bne     w1
        lda     2,x
        sta     ,y+             ; 15 : 0
        lda     #$01
        sta     ,x
        ldb     #3
        bsr     rx              ; 16-18 : 32 F0 32 ('b')
        lda     #$01
        sta     4,x             ; the mouse
        lda     #$F4
        sta     5,x
        bsr     mwait
        lda     5,x
        sta     ,y+             ; 19 : FA
bk3:    leax    4,x
        ldb     #3
        bsr     rx              ; 20-22 : 29 05 FD (packet : left button, dx 5, dy -3)
        lda     #$FF
        sta     ,y+             ; 23 : end mark
fin:    bra     fin

; keyboard : sends A, then reads B bytes
kcmd:   sta     1,x
kw:     lda     ,x
        bita    #$02
        bne     kw
; reads B bytes into Y
rx:     lda     ,x
        bita    #$01
        beq     rx
        lda     1,x
        sta     ,y+
        decb
        bne     rx
        rts
mwait:  lda     4,x
        bita    #$01
        beq     mwait
        rts

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
