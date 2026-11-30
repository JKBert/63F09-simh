; sleep.s : SLEEP in the BAC (provisional registers base+32..+43), results at $FFFC0100 (see run_sleep.py).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
; The interrupts stay masked: SYNC ends on any line, masked or not.  PTM0 timer 1 counts SYSCLK from $FFFF in continuous mode and
; measures how long the peripherals ran during each sleep of 24000 periods of EXTAL (1 ms) ended by the wake timer.
BAC     = $FFFEA000
PTM     = $FFFED000
RES     = $FFFC0100
TMP     = $FFFC01F0
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii                     ; EIRQ masked (bits 31-8 of MD), I and F set by the reset
        ldx     #BAC
        ldy     #RES
; values after the reset
        lda     32,x
        sta     ,y+             ; 0 : SLEEP_MODE 0
        lda     33,x
        sta     ,y+             ; 1 : SLEEP_STATUS 0
        ldd     34,x
        std     ,y++            ; 2-3 : WAKE_MASK $FF7F
        ldd     36,x
        std     ,y++            ; 4-5 : WAKE_CAUSE 0
        ldq     40,x
        stq     ,y
        leay    4,y             ; 6-9 : WAKE_TIMER 0
        ldy     #RES+16         ; (10-15 : the wake timer while awake, at the end)
; PTM0 timer 1 runs
        ldu     #PTM
        lda     #$01
        sta     1,u             ; CR2 : address 0 is CR1
        lda     #$02
        sta     ,u              ; CR1 : run, SYSCLK, continuous, no interrupt
        ldd     #$FFFF
        std     2,u
        lda     #1
        bsr     dosleep         ; 16-21
        lda     #2
        bsr     dosleep         ; 22-27
        lda     #3
        bsr     dosleep         ; 28-33
; SLEEP_MODE 0 : SYNC waits as before (the wake timer ends it), no sleep
        clra
        bsr     dosleep         ; 34-39
; TDIV (bit 7 of WAKE_MASK) : the wake timer counts milliseconds, 2 ms of SYNC without sleep
        lda     #$FF
        sta     35,x            ; WAKE_MASK $FFFF
        ldd     2,u
        std     TMP+2
        ldq     #2
        stq     40,x
        ldq     40,x
        stf     ,y+             ; 40 : 2 (read back at once, low byte of Q)
        sync
        ldd     2,u
        std     TMP
        ldd     TMP+2
        subd    TMP
        std     ,y++            ; 41-42 : about 48000 SYSCLK edges
        lda     #$40
        sta     37,x
        lda     #$7F
        sta     35,x
; the wake timer while awake: 2400 periods (100 us).  At the end: the core of the RTL before its correction (2026-11-30, private tree
; sleep_vhdl_20261130) kept a masked request (MASKEDI_REQ) after the line was released, and the next SYNC ended at once (sync.s).
        ldy     #RES+10
        ldq     #2400
        stq     40,x
w1:     lda     37,x
        bita    #$40
        beq     w1
        sta     ,y+             ; 10 : $40
        ldq     40,x
        stq     ,y
        leay    4,y             ; 11-14 : 0, stopped
        lda     #$40
        sta     37,x            ; cleared, EIRQ14 released
        lda     37,x
        sta     ,y+             ; 15 : 0
        lda     #$FF
        sta     RES+43          ; 43 : end mark
fin:    bra     fin

; A = mode : 0-1 SYSCLK edges counted by the PTM during the SYNC, 2 SLEEP_STATUS, 3 SLEEP_MODE after, 4 WAKE_CAUSE, 5 cause cleared
dosleep:
        sta     32,x
        ldd     2,u
        std     TMP+2           ; counter before
        ldq     #24000
        stq     40,x
        sync
        ldd     2,u
        std     TMP             ; counter after
        ldd     TMP+2
        subd    TMP
        std     ,y++
        lda     33,x
        sta     ,y+
        lda     32,x
        sta     ,y+
        lda     37,x
        sta     ,y+
        lda     #$40
        sta     37,x
        lda     37,x
        sta     ,y+
        rts

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
