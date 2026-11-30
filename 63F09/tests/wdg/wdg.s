; wdg.s : the watchdog 63F46 resets the SoC ; the internal RAM is kept, the BAC is reset, the watchdog stays armed (ACT = 1).
; Results at $FFFC0100 : 0 pass number at the reset, 1 status at the second start, 2 BAC speed seen, 3 BAC config seen, 4 end mark.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
WDG     = $FFFE9000
BAC     = $FFFEA000
RES     = $FFFC0100
MAGIC   = $FFFC01F0
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldx     #WDG
        lda     4,x
        bita    #$01
        bne     again           ; ACT = 1 : the reset came from the watchdog
        ldd     #$A55A          ; first start : the RAM is not cleared, mark it
        std     MAGIC
        clr     RES
        clr     RES+1
        clr     RES+4
        lda     #6
        sta     BAC+30          ; cores slowed down : the reset must bring back N = 3
        ldq     #2400           ; 100 us
        stq     ,x
        lda     #$01
        sta     4,x             ; armed, never reloaded
loop:   nop                     ; not a branch to itself (the simulator would stop)
        bra     loop
again:  sta     RES+1           ; status after the reset by the watchdog
        lda     BAC+30
        sta     RES+2
        lda     BAC
        sta     RES+3
        ldd     MAGIC
        cmpd    #$A55A
        bne     lost
        inc     RES             ; the RAM survived
lost:   clr     4,x             ; watchdog stopped
        lda     #$FF
        sta     RES+4
end:    bra     end

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
