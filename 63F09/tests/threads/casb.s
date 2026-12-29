; casb.s : eight cores add 2000 each to one 16-bit counter ($FFFC0102) under a lock of one byte ($FFFC0100) taken with CASB.
; Expected : $3E80.  A CASB which is not indivisible loses increments (or the run never ends).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
        .text
        .globl  _start
_start:
        ldmd    #$31
        orcc    #$50
        lda     $FFFEA001       ; bit of the core
        cmpa    #$01
        bne     other
        lds     #$FFFD0000
        ldd     #0
        std     $FFFC0100
        std     $FFFC0102
        std     $FFFC0110
        std     $FFFC0112
        std     $FFFC0114
        std     $FFFC0116
        lda     #$FF
        sta     $FFFEA000       ; starts cores 1 to 7
        ldx     #$FFFC0110
        bra     work
other:
        ldx     #$FFFC0110
slot:   lsra
        beq     found
        leax    1,x
        bra     slot
found:
        tfr     x,u             ; its flag
        lds     #$FFFCF000
work:
        ldy     #2000
take:
        lda     #0
        ldb     #1
        casb    $FFFC0100
        bne     take
        ldd     $FFFC0102
        addd    #1
        std     $FFFC0102
        clr     $FFFC0100
        leay    -1,y
        bne     take
        lda     $FFFEA001
        cmpa    #$01
        beq     main_end
        lda     #1
        sta     ,u
end:    bra     end
main_end:
        ldx     #$FFFC0111
wait:   lda     ,x
        beq     wait
        leax    1,x
        cmpx    #$FFFC0118
        bne     wait
done:   bra     done

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
