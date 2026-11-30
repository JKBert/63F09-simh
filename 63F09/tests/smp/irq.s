; irq.s : routing of EIRQ23 (ACIA0, transmitter empty with TIE) by the BAC between two cores.  Each interrupt is logged with the
; number of the core that served it ($FFFC0110..).  Masks: $FF (round robin), $02, $00 (last core again), $01.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
BAC     = $FFFEA000
ACIA    = $FFFEE000
SERVED  = $FFFC0100
READY   = $FFFC0101
DONE    = $FFFC0102
PTR     = $FFFC0103
LOG     = $FFFC0110
        .text
        .globl  _start
_start:
        ldmd    #$31
        lda     BAC+1
        cmpa    #$01
        bne     core1
core0:
        lds     #$FFFD0000
        clr     SERVED
        clr     READY
        clr     DONE
        clr     PTR
        ldx     #LOG
        ldb     #16
clrlog: clr     ,x+
        decb
        bne     clrlog
        lda     #$03            ; master reset
        sta     ACIA
        lda     #$15            ; 8N1, /16, TIE off
        sta     ACIA
        lda     #$03
        sta     BAC             ; start core 1
w0:     tst     READY
        beq     w0
        eni
        ldb     #4
        bsr     burst           ; mask $FF
        lda     #$02
        sta     BAC+$1C
        ldb     #3
        bsr     burst
        clr     BAC+$1C
        ldb     #3
        bsr     burst
        lda     #$01
        sta     BAC+$1C
        ldb     #3
        bsr     burst
        lda     #$FF
        sta     BAC+$1C
        lda     #$01
        sta     DONE
end0:   bra     end0
burst:  lda     SERVED
        inca
        pshs    a
        lda     #$35            ; TIE on: the line rises at once
        sta     ACIA
bw:     lda     SERVED
        cmpa    ,s
        bne     bw
        leas    1,s
        decb
        bne     burst
        rts
core1:
        lds     #$FFFCF000
        eni
        lda     #$01
        sta     READY
w1:     tst     DONE
        beq     w1
end1:   bra     end1

eirq23: pshs    d,x             ; MD.FM = 0: the frame of an EIRQ is short (PC and CC)
        lda     #$15            ; TIE off: the line falls
        sta     ACIA
        ldx     #LOG
        ldb     PTR
        abx
        lda     BAC+29
        anda    #$07
        sta     ,x
        inc     PTR
        inc     SERVED
        puls    d,x
        rti

        .section .vectors,"a"
        .fill   46,1,0
        .fdb    %lo16(eirq23)
        .fill   14,1,0
        .fdb    %lo16(_start)
