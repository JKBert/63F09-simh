; tear.s : core 1 writes $0000 and $FFFF in turn into one 16-bit word ($FFFC0100) with STD, core 0 reads it 2000 times with LDD
; and counts the values that are neither : a byte of the old value and a byte of the new one (a torn access).  Without LOCK
; the SoC can give the bus to the other core between the two bytes of LDD or of STD (SET CPU INTERLEAVE=ACCESS or RANDOM
; shows it) ; with LOCK around each access (run_interleave.py keeps the lines marked ";L") it never happens.
; Results : $FFFC0110-0113 torn reads (U has 32 bits), $FFFC0118 = 1 when core 0 has finished.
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
        clr     $FFFC0118
        ldx     #$FFFEA000
        lda     #$03
        sta     ,x              ; starts core 1
        ldy     #2000
        ldu     #0
loop0:
        lock                    ;L
        ldd     $FFFC0100
        unlock                  ;L
        cmpd    #$0000
        beq     ok0
        cmpd    #$FFFF
        beq     ok0
        leau    1,u             ; torn
ok0:    leay    -1,y
        bne     loop0
        stu     $FFFC0110
        lda     #1
        sta     $FFFC0118
end0:   bra     end0
core1:
        lds     #$FFFCF000
loop1:
        ldd     #$FFFF
        lock                    ;L
        std     $FFFC0100
        unlock                  ;L
        ldd     #$0000
        lock                    ;L
        std     $FFFC0100
        unlock                  ;L
        lda     $FFFC0118
        beq     loop1
end1:   bra     end1

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
