; wdglock.s : core 1 takes LOCK and sleeps (SYNC, no source) ; the watchdog resets the SoC.  The reset releases LOCK : core 0
; runs again and writes $600D at $FFFC0100.  A simulator which keeps the other cores stopped never ends.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
WDG     = $FFFE9000
        .text
        .globl  _start
_start:
        ldmd    #$31
        orcc    #$50
        lda     $FFFEA001
        cmpa    #$01
        bne     holder
        lds     #$FFFD0000
        lda     WDG+4
        bita    #$01
        bne     after           ; ACT : this is the start which follows the reset of the watchdog
        ldd     #0
        std     $FFFC0100
        std     WDG
        ldd     #48000          ; 2 ms of SYSCLK
        std     WDG+2
        lda     #$01
        sta     WDG+4
        lda     #$03
        sta     $FFFEA000       ; starts core 1
poll:   lda     $FFFC0100
        bra     poll
after:
        clr     WDG+4
        ldd     #$600D
        std     $FFFC0100
done:   bra     done
holder:
        lock
        sync
        bra     holder

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
