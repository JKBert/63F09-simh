; sync.s : SYNC after masked interrupts (results at $FFFC0100, see run_sleep.py).  The EIRQs stay masked (DII).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
; T1 : EIRQ14 (wake timer of the BAC) asserted then released while masked ; the next SYNC waits for the timer (1 ms).
; T2 : EIRQ14 and EIRQ21 (PTM0, timer 2) asserted together while masked : SYNC ends at once (masked lines active) ; both
;      released, the next SYNC waits for the timer.
; Each SYNC : SYSCLK edges counted by PTM0 timer 1 meanwhile.  Before the correction of the core (MASKEDI_REQ kept after the
; line was released, one request acknowledged per SYNC), the second SYNC of T1 and of T2 ended at once.
BAC     = $FFFEA000
PTM     = $FFFED000
RES     = $FFFC0100
TMP     = $FFFC01F0
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldx     #BAC
        ldy     #RES
        ldu     #PTM
        lda     #$01
        sta     1,u             ; CR2 : address 0 is CR1
        lda     #$02
        sta     ,u              ; CR1 : timer 1 runs, SYSCLK, continuous
        ldd     #$FFFF
        std     2,u
; T1
        ldq     #240
        stq     40,x            ; 10 us
w1:     lda     37,x
        bita    #$40
        beq     w1
        lda     #$40
        sta     37,x            ; EIRQ14 released
        bsr     wsync           ; 0-1 : about 24000
; T2
        ldd     #99
        std     4,u             ; timer 2 : 100 edges
        lda     #$43
        sta     1,u             ; CR2 : SYSCLK, interrupt on, CR1 selected
        ldq     #240
        stq     40,x
w2:     lda     37,x
        bita    #$40
        beq     w2
        lda     1,u
        anda    #$02
        sta     ,y+             ; 2 : flag of timer 2 ($02)
        sync                    ; masked lines active : goes on
        lda     #$03
        sta     1,u             ; CR2 : interrupt of timer 2 off
        lda     1,u
        lda     5,u             ; status, then LSB of timer 2 : flag cleared, EIRQ21 released
        lda     #$40
        sta     37,x            ; EIRQ14 released
        bsr     wsync           ; 3-4 : about 24000
        lda     #$FF
        sta     ,y+             ; 5 : end mark
fin:    bra     fin

wsync:  ldd     2,u
        std     TMP+2
        ldq     #24000
        stq     40,x
        sync
        ldd     2,u
        std     TMP
        ldd     TMP+2
        subd    TMP
        std     ,y++
        lda     #$40
        sta     37,x
        rts

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
