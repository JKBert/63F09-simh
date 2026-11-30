; lock.s : two cores add 1000 each to the same 16-bit counter ($FFFC0100) between LOCK and UNLOCK (example of the manual, chapter BAC).
; Expected: $07D0.  With -DNOLOCK-like edit (run_smp.py removes the LOCK/UNLOCK lines) the result depends on the interleaving.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
        .text
        .globl  _start
_start:
        ldmd    #$31
        lda     $FFFEA001
        cmpa    #$01
        bne     core1
core0:
        lds     #$FFFD0000
        ldd     #0
        std     $FFFC0100
        clr     $FFFC0110
        clr     $FFFC0111
        ldx     #$FFFEA000
        lda     #$03
        sta     ,x
        ldy     #1000
loop0:
        lock
        ldd     $FFFC0100
        addd    #1
        std     $FFFC0100
        unlock
        leay    -1,y
        bne     loop0
        lda     #$01
        sta     $FFFC0110
wait0:
        lda     $FFFC0111
        beq     wait0
end0:   bra     end0
core1:
        lds     #$FFFCF000
        ldy     #1000
loop1:
        lock
        ldd     $FFFC0100
        addd    #1
        std     $FFFC0100
        unlock
        leay    -1,y
        bne     loop1
        lda     #$01
        sta     $FFFC0111
end1:   bra     end1

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
