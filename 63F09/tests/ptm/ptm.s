; ptm.s : PTM0 (63F40) on SYSCLK, results at $FFFC0100 (see run_ptm.py for the expected values).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
PTM     = $FFFED000
RES     = $FFFC0100
ICNT    = $FFFC01F0
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldx     #PTM
        ldy     #RES
; T1 transfer register, timers held (CR1 bit 0)
        lda     #$01
        sta     1,x             ; CR2 : address 0 is CR1
        lda     #$03
        sta     ,x              ; CR1 : hold, SYSCLK
        ldd     #$1234
        std     2,x
        ldd     2,x             ; held: the counter reads the latch
        std     ,y++            ; 0-1 : $1234
        lda     #$56
        sta     3,x             ; LSB alone: MSB from the buffer
        ldd     2,x
        std     ,y++            ; 2-3 : $1256
        lda     #$AB
        sta     2,x             ; MSB alone: nothing changes
        ldd     2,x
        std     ,y++            ; 4-5 : $1256
        lda     3,x             ; LSB alone: the copy of the last MSB read
        sta     ,y+             ; 6 : $56
; T2 timer 1 every 100 edges, timer 2 every 1000 edges: flags of timer 1 during five of timer 2
        lda     #$03
        sta     1,x             ; CR2 : SYSCLK, continuous, CR1 selected
        lda     #$02
        sta     ,x              ; CR1 : run, SYSCLK, continuous
        ldd     #99
        std     2,x
        ldd     #999
        std     4,x
        bsr     count5
        stb     ,y+             ; 7 : about 50
; T3 single shot (mode 100), 200 edges: one flag, none during the next 3000 edges
        lda     #$22
        sta     ,x              ; CR1 : single shot, SYSCLK
        ldd     #199
        std     2,x
        bsr     settle
w3:     lda     1,x
        bita    #$01
        beq     w3
        lda     3,x             ; status then LSB: cleared
        lda     1,x
        anda    #$01
        sta     ,y+             ; 8 : 0 (cleared)
        bsr     count3
        stb     ,y+             ; 9 : 0 (no second flag)
; T4 a write of the latch after an odd number of timeouts (defect of RELOAD), then after an even number
        lda     #$02
        sta     ,x              ; CR1 : continuous
        ldd     #99
        std     2,x             ; reload: SET_IRQ = 0
        lbsr    settle
w4:     lda     1,x
        bita    #$01
        beq     w4              ; one timeout
        ldd     #99
        std     2,x             ; clears the flag, reload
        clra
        ora     1,x
        ora     1,x
        ora     1,x
        ora     1,x
        anda    #$01
        sta     ,y+             ; 10 : 0 (the flag set again by RELOAD lives one SYSCLK period)
        lbsr    settle
        ldd     #99
        std     2,x             ; clears the flag, reload (SET_IRQ now 0 in both cases)
        lbsr    settle
        ldb     #2
w4b:    lda     1,x
        bita    #$01
        beq     w4b
        lda     3,x
        decb
        bne     w4b             ; two timeouts
        ldd     #99
        std     2,x
        clra
        ora     1,x
        ora     1,x
        ora     1,x
        ora     1,x
        anda    #$01
        sta     ,y+             ; 11 : 0
; T5 timer 1 two 8-bit counters, M = 4, L = 9 : (9 + 1)(4 + 1) = 50 edges
        lda     #$06
        sta     ,x
        ldd     #$0409
        std     2,x
        bsr     count5
        stb     ,y+             ; 12 : about 100
; T6 timer 3 prescaled by 8, latch 24 : 200 edges ; timer 1 stopped (C_n clock)
        clr     ,x              ; CR1 : C_n clock, timer 1 does not count
        lda     #$02
        sta     1,x             ; CR2 : CR3 selected, SYSCLK, continuous
        lda     #$03
        sta     ,x              ; CR3 : SYSCLK, prescaler
        ldd     #24
        std     6,x
        clrb
        clre
l6:     lda     1,x
        bita    #$04
        beq     n6a
        tst     7,x
        incb
n6a:    bita    #$02
        beq     l6
        tst     5,x
        ince
        cmpe    #5
        bne     l6
        stb     ,y+             ; 13 : about 25
; T7 interrupt of timer 1 (EIRQ21) every 100 edges during five flags of timer 2
        clr     ,x              ; CR3 : timer 3 on C_n
        lda     #$03
        sta     1,x             ; CR2 : CR1 selected
        clr     ICNT
        eni
        lda     #$42
        sta     ,x              ; CR1 : IE, continuous, SYSCLK
        ldd     #99
        std     2,x
        ldd     #999
        std     4,x
        clre
l7:     lda     1,x
        bita    #$02
        beq     l7
        tst     5,x
        ince
        cmpe    #5
        bne     l7
        dii
        lda     ICNT
        sta     ,y+             ; 14 : about 50
        lda     #$FF
        sta     ,y+             ; 15 : end mark
fin:    bra     fin

; a few edges after a write of a latch, then status and the three LSB: clears the flags (and a flag set again by RELOAD)
settle: pshs    b
        ldb     #12
st1:    decb
        bne     st1
        lda     1,x
        tst     3,x
        tst     5,x
        tst     7,x
        puls    b
        rts
; flags of timer 1 (bit 0) while timer 2 (bit 1) gives five ; timer 2 restarted first
count5: ldd     #999
        std     4,x
        bsr     settle
        clrb
        clre
l5:     lda     1,x
        bita    #$01
        beq     n5
        tst     3,x
        incb
n5:     bita    #$02
        beq     l5
        tst     5,x
        ince
        cmpe    #5
        bne     l5
        rts
; flags of timer 1 while timer 2 gives three
count3: ldd     #999
        std     4,x
        bsr     settle
        clrb
        clre
l3:     lda     1,x
        bita    #$01
        beq     n3
        tst     3,x
        incb
n3:     bita    #$02
        beq     l3
        tst     5,x
        ince
        cmpe    #3
        bne     l3
        rts

eirq21: pshs    a
        lda     PTM+1
        lda     PTM+3
        inc     ICNT
        puls    a
        rti

        .section .vectors,"a"
        .fill   42,1,0
        .fdb    %lo16(eirq21)
        .fill   18,1,0
        .fdb    %lo16(_start)
