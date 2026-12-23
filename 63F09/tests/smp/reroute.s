; reroute.s : the BAC 63F81 chooses the core of an active line again when the masks change (EIRQ23 = ACIA0, transmitter empty
; with TIE).  Core 1 takes no interrupt before its ENI.
;   mask $02 : the line goes to core 1, not taken ; mask $01 : it moves to core 0, which serves it.
;   mask $00 : the line goes to no core (nothing served) ; mask $02 then ENI on core 1 : core 1 serves it.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
BAC     = $FFFEA000
ACIA    = $FFFEE000
SERVED  = $FFFC0100
READY   = $FFFC0101
DONE    = $FFFC0102
PTR     = $FFFC0103
GO      = $FFFC0104
LOG     = $FFFC0110
NOCPU   = $FFFC0120
NOCPU2  = $FFFC0121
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
        clr     PTR
        clr     GO
        ldd     #$FFFF
        std     LOG
        lda     #$03            ; master reset
        sta     ACIA
        lda     #$15            ; 8N1, /16, TIE off
        sta     ACIA
        lda     #$03
        sta     BAC             ; start core 1
w0:     tst     READY
        beq     w0
        eni
        lda     #$02
        sta     BAC+$1C
        lda     #$35            ; TIE on: the line rises at once
        sta     ACIA
        bsr     delay
        lda     SERVED
        sta     NOCPU
        lda     #$01
        sta     BAC+$1C
        lda     #1
        bsr     wait
        clr     BAC+$1C
        lda     #$35
        sta     ACIA
        bsr     delay
        lda     SERVED
        sta     NOCPU2
        lda     #$02
        sta     BAC+$1C
        lda     #1
        sta     GO
        lda     #2
        bsr     wait
        lda     #$01
        sta     DONE
end0:   bra     end0
delay:  ldx     #2000
dl:     leax    -1,x
        bne     dl
        rts
wait:   ldx     #20000          ; bounded: a wrong routing must not hang the test
wl:     cmpa    SERVED
        beq     wx
        leax    -1,x
        bne     wl
wx:     rts
core1:
        lds     #$FFFCF000
        lda     #$01
        sta     READY
w1:     tst     GO
        beq     w1
        eni
end1:   bra     end1

eirq23: pshs    d,x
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
