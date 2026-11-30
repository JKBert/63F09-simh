; devs.s : MRAM MR25H256A on SS1 and RTC RX4111CE on SS2 (simulator only, see run_spi.py), results at $FFFC0100.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
; The RTC is started by SET SPI RTCTIME=261130235958 (Monday 2026-11-30 23:59:58) ; it is a real clock (time of the host).
SPI     = $FFFEC000
RES     = $FFFC0100
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        ldx     #SPI
        ldy     #RES
        lda     #$01
        sta     1,x
        ldd     #3
        std     ,x              ; D = 3
        clr     1,x             ; master, mode 0
; ---- MRAM
        lda     #$05
        bsr     m1r
        sta     ,y+             ; 0 : status 0
        ldd     #$0010
        lda     #$5A            ; WRITE without WREN : ignored
        bsr     mwr0010
        ldd     #$0010
        bsr     mrd
        sta     ,y+             ; 1 : 0
        lda     #$06
        bsr     m1              ; WREN
        lda     #$05
        bsr     m1r
        sta     ,y+             ; 2 : $02
        ldd     #$FFFD          ; WRITE $7FFE : A1 A2 A3 (rolls over to 0)
        std     2,x
        lda     #$02
        bsr     xf
        lda     #$7F
        bsr     xf
        lda     #$FE
        bsr     xf
        lda     #$A1
        bsr     xf
        lda     #$A2
        bsr     xf
        lda     #$A3
        bsr     xf
        bsr     desel
        ldd     #$FFFD          ; READ $7FFE, two bytes
        std     2,x
        lda     #$03
        bsr     xf
        lda     #$7F
        bsr     xf
        lda     #$FE
        bsr     xf
        bsr     xf
        sta     ,y+             ; 3 : $A1
        bsr     xf
        sta     ,y+             ; 4 : $A2
        bsr     desel
        ldd     #$0000
        bsr     mrd
        sta     ,y+             ; 5 : $A3
        lda     #$05
        bsr     m1r
        sta     ,y+             ; 6 : $02 (WEL kept)
        ldd     #$FFFD          ; WRSR $0C : BP1 BP0 = 11, everything protected
        std     2,x
        lda     #$01
        bsr     xf
        lda     #$0C
        bsr     xf
        bsr     desel
        lda     #$05
        bsr     m1r
        sta     ,y+             ; 7 : $0E
        lda     #$55
        bsr     mwr0000
        ldd     #$0000
        bsr     mrd
        sta     ,y+             ; 8 : $A3 (protected)
        ldd     #$FFFD          ; WRSR 0
        std     2,x
        lda     #$01
        bsr     xf
        clra
        bsr     xf
        bsr     desel
        lda     #$55
        bsr     mwr0000
        ldd     #$0000
        bsr     mrd
        sta     ,y+             ; 9 : $55
        lda     #$04
        bsr     m1              ; WRDI
        lda     #$05
        bsr     m1r
        sta     ,y+             ; 10 : 0
        lda     #$B9
        bsr     m1              ; SLEEP
        ldd     #$0000
        bsr     mrd
        sta     ,y+             ; 11 : $FF (asleep)
        lda     #$05
        bsr     m1r
        sta     ,y+             ; 12 : $FF
        lda     #$AB
        bsr     m1              ; WAKE
        ldd     #$0000
        bsr     mrd
        sta     ,y+             ; 13 : $55
; ---- RTC
        bsr     rtime           ; 14-20 : 58 59 23 02 30 11 26
        ldd     #$FFFB
        std     2,x
        lda     #$9E            ; read bank 1, E : flags
        bsr     xf
        bsr     xf
        sta     ,y+             ; 21 : 0
        bsr     desel
        ldq     #100000000      ; the clock is real : wait (2 s of the host) until the seconds read 00 after midnight
wm:     pshs    y
        ldy     #RES+22
        bsr     rtime           ; 22-28 : 00 00 00 04 01 12 26 (Tuesday 2026-12-01 00:00:00)
        puls    y
        lda     RES+22
        beq     dm
        decq
        bne     wm
dm:     leay    7,y
        ldd     #$FFFB          ; RAM, bank 4 : 11 22 33 44
        std     2,x
        lda     #$40
        bsr     xf
        lda     #$11
        bsr     xf
        lda     #$22
        bsr     xf
        lda     #$33
        bsr     xf
        lda     #$44
        bsr     xf
        bsr     desel
        ldd     #$FFFB
        std     2,x
        lda     #$C0
        bsr     xf
        ldb     #4
ram:    bsr     xf
        sta     ,y+             ; 29-32 : 11 22 33 44
        decb
        bne     ram
        bsr     desel
        ldd     #$FFFB          ; STOP, SEC = 30
        std     2,x
        lda     #$1F
        bsr     xf
        lda     #$01
        bsr     xf
        bsr     desel
        ldd     #$FFFB
        std     2,x
        lda     #$10
        bsr     xf
        lda     #$30
        bsr     xf
        bsr     desel
        ldq     #40000000       ; about 1.6 s
wq:     decq
        bne     wq
        ldd     #$FFFB
        std     2,x
        lda     #$90
        bsr     xf
        bsr     xf
        sta     ,y+             ; 33 : $30 (stopped)
        bsr     desel
        lda     #$FF
        sta     ,y+             ; 34 : end mark
fin:    bra     fin

; sends A, returns the byte received in A
xf:     sta     ,x
xw:     lda     1,x
        bpl     xw
        lda     ,x
        rts
desel:  pshs    d
        ldd     #$FFFF
        std     2,x
        puls    d,pc
; MRAM : one byte command (A) ; one byte command then one byte read
m1:     pshs    a
        ldd     #$FFFD
        std     2,x
        puls    a
        bsr     xf
        bra     desel
m1r:    pshs    a
        ldd     #$FFFD
        std     2,x
        puls    a
        bsr     xf
        bsr     xf
        bra     desel
; MRAM : READ one byte at D, in A
mrd:    pshs    d
        ldd     #$FFFD
        std     2,x
        lda     #$03
        bsr     xf
        puls    d
        bsr     xf
        tfr     b,a
        bsr     xf
        bsr     xf
        bra     desel
; MRAM : WRITE A at $0010 / $0000
mwr0010: ldb    #$10
        bra     mwr
mwr0000: clrb
mwr:    pshs    d
        ldd     #$FFFD
        std     2,x
        lda     #$02
        bsr     xf
        clra
        bsr     xf
        lda     1,s
        bsr     xf
        lda     ,s
        bsr     xf
        puls    d
        bra     desel
; RTC : the seven time registers at Y (Y advances)
rtime:  ldd     #$FFFB
        std     2,x
        lda     #$90
        bsr     xf
        ldb     #7
rt:     bsr     xf
        sta     ,y+
        decb
        bne     rt
        bra     desel

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
