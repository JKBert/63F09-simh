; regs.s : registers of the BAC seen by the two cores, and a core stopped then restarted by the other one.
; Results: core 0 at $FFFC0100.., core 1 at $FFFC0140.. (see run_smp.py for the expected values).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
BAC     = $FFFEA000
CNT     = $FFFC0180
DONE    = $FFFC0190
        .text
        .globl  _start
_start:
        ldmd    #$31
        lda     BAC+1
        cmpa    #$01
        lbne    core1
core0:
        lds     #$FFFD0000
        ldd     #0
        std     CNT
        clr     DONE
        ldx     #$FFFC0100
        lda     BAC+1           ; 0: $01
        sta     ,x+
        lda     BAC+29          ; 1: $28 (2 cores, shared FPU, core 0)
        sta     ,x+
        lda     BAC+30          ; 2: 3
        sta     ,x+
        lda     BAC+31          ; 3: $64
        sta     ,x+
        clr     BAC             ; refused: names no core
        lda     BAC             ; 4: $01
        sta     ,x+
        lda     #$80            ; refused: names no existing core
        sta     BAC
        lda     BAC             ; 5: $01
        sta     ,x+
        lda     #6
        sta     BAC+30
        lda     BAC+30          ; 6: 6
        sta     ,x+
        lda     BAC+31          ; 7: $32 (50 MHz)
        sta     ,x+
        lda     #200            ; ignored
        sta     BAC+30
        lda     BAC+30          ; 8: 6
        sta     ,x+
        lda     #3
        sta     BAC+30
        lda     #$5A
        sta     BAC+5           ; EIRQ0 assignment
        lda     BAC+5           ; 9: $5A
        sta     ,x+
        lda     #$FF
        sta     BAC+5
        lda     #$FE            ; core 0 keeps its bit, core 1 starts
        sta     BAC
        lda     BAC             ; 10: $03
        sta     ,x+
loop0:
        ldd     CNT
        addd    #1
        std     CNT
        tst     DONE
        beq     loop0
end0:   bra     end0

core1:
        lds     #$FFFCF000
        ldx     #$FFFC0140
        lda     BAC+1           ; 0: $02
        sta     ,x+
        lda     BAC+29          ; 1: $29
        sta     ,x+
        lda     #$01            ; core 1 cannot stop itself
        sta     BAC
        lda     BAC             ; 2: $03
        sta     ,x+
w1:     ldd     CNT
        cmpd    #20
        blo     w1
        lda     #$02            ; stops core 0 (core 1 keeps its own bit)
        sta     BAC
        lda     BAC             ; 3: $02
        sta     ,x+
        ldd     CNT
        std     $FFFC0160
        ldy     #300
d1:     leay    -1,y
        bne     d1
        ldd     CNT
        cmpd    $FFFC0160
        bne     moved
        lda     #$01            ; 4: 1 = core 0 did not move while stopped
        bra     st4
moved:  clra
st4:    sta     ,x+
        lda     #$03            ; core 0 again, from where it was
        sta     BAC
        ldy     #300
d2:     leay    -1,y
        bne     d2
        ldd     CNT
        cmpd    $FFFC0160
        bls     still
        lda     #$01            ; 5: 1 = core 0 runs again
        bra     st5
still:  clra
st5:    sta     ,x+
        lda     #$01
        sta     DONE
end1:   bra     end1

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
