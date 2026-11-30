; sleep2.s : sources of WAKE_MASK in mode 2, driven by run_sleep.py (results at $FFFC0100).
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
; B: WAKE_MASK = ACIA0 RX ; the script sends a character: it wakes the SoC and is lost (the ACIA has no clock in mode 2).
; A: WAKE_MASK = EXT_EIRQ3 only ; the wake timer expires during the sleep (EIRQ14) and does not wake ; the script asserts EIRQ3.
; B comes first: on the core of the RTL before its correction (sync.s), a pin asserted while the EIRQs are masked left a request
; latched (MASKEDI_REQ) that the SYNC did not acknowledge when EIRQ14 was asserted too, and the next SYNC ended at once.
BAC     = $FFFEA000
ACIA0   = $FFFEE000
RES     = $FFFC0100
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldx     #BAC
        ldy     #RES
        ldd     #$0010
        std     34,x            ; WAKE_MASK : ACIA0 RX
        lda     #2
        sta     32,x
        sync
        ldd     36,x
        std     ,y++            ; 0-1 : $0010
        lda     33,x
        sta     ,y+             ; 2 : $82
        lda     ACIA0
        anda    #$01
        sta     ,y+             ; 3 : RDRF 0, the character is lost
        ldd     #$FFFF
        std     36,x            ; all the causes cleared, EIRQ14 released
        ldd     #$0800
        std     34,x            ; WAKE_MASK : EXT_EIRQ3
        lda     #2
        sta     32,x
        ldq     #24000
        stq     40,x
        sync
        ldd     36,x
        std     ,y++            ; 4-5 : WAKE_CAUSE $0840
        lda     33,x
        sta     ,y+             ; 6 : $82
        lda     #$FF
        sta     ,y+             ; 7 : end mark
fin:    bra     fin

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
