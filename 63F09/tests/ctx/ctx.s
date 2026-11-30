; ctx.s : the context engine of MMU0 and the context store of the BAC (compact register map, 256 slots).
; Statuses at $FFFC0100 (see run_ctx_engine.py), image of a SPILL at $F:0000:1000 (external memory, 512 bytes).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
MMU     = $FFFD0000
DMA     = $FFFE8000
RES     = $FFFC0100
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldy     #RES
        ldx     #MMU
        lda     12,x            ; 0 : INDIRECTIONS = 64
        sta     ,y+
        lda     13,x            ; 1 : not decoded = $FF
        sta     ,y+
        lda     $14,x           ; 2 : PAYLOAD reads $FF
        sta     ,y+
; a new task of ring 1
        ldd     #$4001
        std     $2F,x           ; TASK_NEXT, the background search starts
        bsr     dly
        lda     $21,x           ; 3 : $10 MISS
        sta     ,y+
        lda     #5
        sta     $20,x           ; CLEAR
        lda     $21,x           ; 4 : $12
        sta     ,y+
        ldd     $2D,x           ; 5-6 : TASK_CUR = $4001
        std     ,y++
        ldq     #$00012000      ; three entries in ring 1
        stq     4,x
        ldq     #$01000123
        stq     $14,x
        ldq     #$00034000
        stq     4,x
        ldq     #$07000456
        stq     $14,x
        ldq     #$ABCDE000
        stq     4,x
        ldq     #$0F000789
        stq     $14,x
        lda     #1
        sta     $20,x           ; SAVE
        lda     $21,x           ; 7 : $0A
        sta     ,y+
        clr     $27,x           ; SLOT_SEL = 0
        clr     $28,x
        ldd     $29,x           ; 8-9 : tag $4001
        std     ,y++
        lda     $2B,x           ; 10 : valid 1
        sta     ,y+
; a second task, then SWAP back to the first one
        ldd     #$4002
        std     $2F,x
        lda     #5
        sta     $20,x           ; CLEAR (ring 1 emptied)
        ldq     #$00055000
        stq     4,x
        ldq     #$01000AAA
        stq     $14,x
        ldd     #$4001
        std     $2F,x
        lda     #3
        sta     $20,x           ; SWAP : $4002 saved (slot 1), $4001 loaded
        lda     $21,x           ; 11 : $0A
        sta     ,y+
        ldd     $2D,x           ; 12-13 : TASK_CUR = $4001
        std     ,y++
        lda     #1
        sta     $20,x           ; SAVE again : the same image as the first one (slot 0)
        lda     $21,x           ; 14 : $0A
        sta     ,y+
; failures
        ldd     #$4003
        std     $2F,x
        lda     #2
        sta     $20,x           ; LOAD of an absent task
        lda     $21,x           ; 15 : $12
        sta     ,y+
        lda     #8
        sta     $20,x           ; reserved code
        lda     $21,x           ; 16 : $82
        sta     ,y+
        lda     $20,x           ; 17 : CTX_CMD reads 8
        sta     ,y+
        ldd     #$4002
        std     $2F,x
        lda     #4
        sta     $20,x           ; DROP $4002
        lda     $21,x           ; 18 : $12
        sta     ,y+
; fill the store with ring 0 tasks 0, 1, ... until FULL
        clrb
        clre
fill:   clra
        std     $2D,x           ; TASK_CUR = 0..
        lda     #1
        sta     $20,x           ; SAVE
        lda     $21,x
        bita    #$20            ; FULL
        bne     full
        ince
        incb
        bne     fill
full:   sta     ,y+             ; 19 : $32 FULL (MISS : TASK_NEXT is absent)
        tfr     e,a
        sta     ,y+             ; 20 : SAVE that succeeded (255)
        ldd     #$7777
        std     $2F,x
        bsr     dly
        lda     $21,x           ; 21 : $30 MISS + FULL
        sta     ,y+
        ldd     #$0005
        std     $2F,x
        lda     #4
        sta     $20,x           ; DROP task 5 : one free slot
        lda     $21,x           ; 22 : $12
        sta     ,y+
; SPILL / FILL through the context window of the DMA : $F:0000:0000 .. $F:0010:0000
        ldx     #DMA
        clr     $30,x
        clr     $31,x
        clr     $32,x
        lda     #$0F
        sta     $33,x
        clr     $34,x
        clr     $35,x
        clr     $36,x
        clr     $37,x           ; CTX_BASE = $F:0000:0000
        clr     $38,x
        clr     $39,x
        clr     $3A,x
        lda     #$0F
        sta     $3B,x
        clr     $3C,x
        lda     #$10
        sta     $3D,x
        clr     $3E,x
        clr     $3F,x           ; CTX_LIMIT = $F:0010:0000
        ldx     #MMU
        lda     #$0F
        sta     $31,x
        clr     $32,x
        clr     $33,x
        lda     #$10
        sta     $34,x
        clr     $35,x           ; CTX_ADDR = $F:0000:1000
        ldd     #$4001
        std     $2F,x
        lda     #6
        sta     $20,x           ; SPILL
        lda     $36,x           ; 23 : $01 BUSY
        sta     ,y+
        bsr     xwait           ; 24 : $02 DONE
        ldd     #$4001
        std     $2F,x
        bsr     dly
        lda     $21,x           ; 25 : $10 MISS (the slot was freed, two free slots)
        sta     ,y+
        lda     #7
        sta     $20,x           ; FILL from the same zone
        bsr     xwait           ; 26 : $02
        lda     #2
        sta     $20,x           ; LOAD
        lda     $21,x           ; 27 : $0A
        sta     ,y+
        lda     #7
        sta     $20,x           ; FILL of a task already resident
        bsr     xwait           ; 28 : $12 DONE REFUSED
        lda     #$11
        sta     $35,x           ; CTX_ADDR not aligned
        ldd     #$4001
        std     $2F,x
        lda     #6
        sta     $20,x
        bsr     xwait           ; 29 : $22 DONE ERROR
        lda     $37,x           ; 30 : cause 2
        sta     ,y+
        lda     #$FF
        sta     ,y+             ; 31 : end mark
fin:    bra     fin

dly:    pshs    b
        ldb     #20
d1:     decb
        bne     d1
        puls    b
        rts
xwait:  lda     $36,x
        bita    #$01
        bne     xwait
        sta     ,y+
        rts

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
