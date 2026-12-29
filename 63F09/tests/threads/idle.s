; idle.s : core 0 sleeps in SYNC and is woken by PTM0 every 100 us, 10000 times (one second of the simulated clock), then
; stops (HCF).  Cores 1 to 7 sleep in SYNC with no source.  run_threads.py measures the host processor time.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
PTM     = $FFFED000
BAC     = $FFFEA000
        .text
        .globl  _start
_start:
        ldmd    #$31
        orcc    #$50
        lda     BAC+1
        cmpa    #$01
        bne     sleeper
        lds     #$FFFD0000
        lda     #$01
        sta     BAC+26          ; EIRQ21 (PTM0) : core 0 only
        lda     #$FF
        sta     BAC
        ldx     #PTM
        lda     #$01
        sta     1,x             ; CR2 : address 0 is CR1
        lda     #$03
        sta     ,x              ; CR1 : hold
        ldd     #2399
        std     2,x
        lda     #$42
        sta     ,x              ; CR1 : run, SYSCLK, continuous, interrupt enabled
        ldy     #10000
tick:   sync
        lda     1,x             ; status, then the counter : the flag is cleared
        ldd     2,x
        leay    -1,y
        bne     tick
        ldd     #$600D
        std     $FFFC0100
        hcf
sleeper:
        sync
        bra     sleeper

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
