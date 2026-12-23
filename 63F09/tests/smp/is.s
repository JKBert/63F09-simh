; is.s : MD(IS).  After an interrupt, no request is received until S is used again, and LDMD is allowed again.
;   +1  served count while S is not loaded (0), +2 after LDS (1)
;   +0  $31 : LDMD #$31 accepted in a SWI3 handler ; +3  $AA : the LDMD that follows LDS traps
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
ACIA    = $FFFEE000
RES     = $FFFC0100
SERVED  = $FFFC0180
PHASE   = $FFFC0181
        .text
        .globl  _start
_start:
        ldmd    #$39
        lds     #$FFFD0000
        clrd
        std     RES
        std     RES+2
        std     SERVED
        lda     #$03            ; master reset
        sta     ACIA
        lda     #$15            ; 8N1, /16, TIE off
        sta     ACIA
        eni
        swi3
swi3h:  tst     PHASE
        bne     second
        lda     #$35            ; TIE on : EIRQ23 rises, held as long as S is not used
        sta     ACIA
        ldx     #200
w1:     leax    -1,x
        bne     w1
        lda     SERVED
        sta     RES+1
        lds     #$FFFD0000      ; the request is taken now
        nop
        nop
        lda     SERVED
        sta     RES+2
        inc     PHASE
        swi3
second: ldmd    #$31
        lds     #$FFFC4000
        lda     #$31
        sta     RES
        ldmd    #$31            ; S is loaded : TRAP
end0:   bra     end0
trap:   lda     #$AA
        sta     RES+3
end1:   bra     end1
eirq23: pshs    a
        lda     #$15
        sta     ACIA
        inc     SERVED
        puls    a
        rti

        .section .vectors,"a"
        .fill   46,1,0
        .fdb    %lo16(eirq23)
        .fdb    %lo16(trap)
        .fdb    %lo16(swi3h)
        .fill   10,1,0
        .fdb    %lo16(_start)
