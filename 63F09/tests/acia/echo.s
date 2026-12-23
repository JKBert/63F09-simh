; echo.s : ACIA0 and ACIA1 echo what they receive, each character plus one on ACIA1 (ATTACH ACIA0 / ACIA1 port, run_telnet.py).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
ACIA0   = $FFFEE000
ACIA1   = $FFFEE004
LCTRL   = $FFFE1021             ; LINK_CTRL of the AMC
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        lda     #$04            ; the ACIA1 to its outside port, not to the companion (the monitor does it on the SoC)
        sta     LCTRL
        ldx     #ACIA0
        ldy     #ACIA1
        lda     #$03
        sta     ,x              ; master reset
        sta     ,y
        ldd     #12             ; divisor 12 : 115200 bauds with /16
        std     2,x
        std     2,y
        lda     #$15            ; /16, 8 bits, no parity, 1 stop
        sta     ,x
        sta     ,y
loop:   lda     ,x
        bita    #$01
        beq     one
        ldb     1,x
w0:     lda     ,x
        bita    #$02
        beq     w0
        stb     1,x             ; ACIA0 : the same character
one:    lda     ,y
        bita    #$01
        beq     loop
        ldb     1,y
        incb
w1:     lda     ,y
        bita    #$02
        beq     w1
        stb     1,y             ; ACIA1 : the character plus one
        bra     loop

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
