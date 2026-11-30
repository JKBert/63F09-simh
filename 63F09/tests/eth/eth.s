; eth.s : Ethernet 63F62 with its PHY in loopback (SET ETH LOOP / soc63f09 --eth-loop), results at $FFFC0100.
; Copyright (C) 2026 Dr. BERTRAND Joel, Claude
ETH     = $FFFE0000
RES     = $FFFC0100
BUF     = $FFFC1000
BUF2    = $FFFC2000
        .text
        .globl  _start
_start:
        ldmd    #$31
        lds     #$FFFD0000
        dii
        ldu     #ETH
        ldy     #RES
; after the reset
        lda     ,u
        sta     ,y+             ; 0 : CTRL $00
        lda     1,u
        sta     ,y+             ; 1 : STATUS $02 (TX_IDLE)
        ldd     $1A,u
        std     ,y++            ; 2-3 : TX_FREE $2000
        lda     $15,u
        sta     ,y+             ; 4 : RX_COUNT 0
; management : read register 1 and 2 of the PHY at address 1, write and read back register 0
        lda     #1
        bsr     mdrd
        std     ,y++            ; 5-6 : $786D
        lda     #2
        bsr     mdrd
        std     ,y++            ; 7-8 : $2000
        ldd     #$9100          ; reset bit (clears itself), 100 Mbit/s, full duplex
        std     $32,u
        clr     $31,u
        lda     #$C1            ; START, write, PHY 1
        sta     $30,u
        bsr     mdwait
        clra
        bsr     mdrd
        std     ,y++            ; 9-10 : $1100
        lda     $30,u
        sta     ,y+             ; 11 : MDIO_CTL $01 (read, PHY 1)
; own address, receiver and transmitter on, broadcast accepted
        ldx     #mac
        lda     ,x+
        sta     4,u
        lda     ,x+
        sta     5,u
        lda     ,x+
        sta     6,u
        lda     ,x+
        sta     7,u
        lda     ,x+
        sta     8,u
        lda     ,x+
        sta     9,u
        lda     #$07
        sta     ,u
; a frame of 60 bytes to the own address
        ldx     #f_own
        ldw     #60
        bsr     send
        bsr     rxwait
        bsr     rxdesc          ; 12-15 : count 1, flags $04, length $003C
        ldx     #BUF
        ldw     #60
        bsr     rd
        ldd     BUF+12
        std     ,y++            ; 16-17 : type $0800
        lda     BUF+59
        sta     ,y+             ; 18 : $3B
        lda     #1
        sta     $14,u           ; NEXT
; a frame of 20 bytes : completed to 60 by the transmitter (zeros)
        ldx     #f_own
        ldw     #20
        bsr     send
        bsr     rxwait
        bsr     rxdesc          ; 19-22 : 1, $04, $003C
        ldx     #BUF
        ldw     #60
        bsr     rd
        lda     BUF+19
        sta     ,y+             ; 23 : $13
        lda     BUF+20
        sta     ,y+             ; 24 : $00 (padding)
        lda     BUF+59
        sta     ,y+             ; 25 : $00
        lda     #1
        sta     $14,u
; a frame to another address : refused by the filter, not counted
        ldx     #f_other
        ldw     #60
        bsr     send
        bsr     txwait
        bsr     delay
        lda     $15,u
        sta     ,y+             ; 26 : RX_COUNT 0
; broadcast, then multicast refused (ALLMULTI off), then multicast accepted : two frames waiting
        ldx     #f_bc
        ldw     #64
        bsr     send
        ldx     #f_mc
        ldw     #64
        bsr     send
        bsr     txwait
        bsr     delay
        lda     #$0F
        sta     ,u              ; ALLMULTI
        ldx     #f_mc
        ldw     #64
        bsr     send
        bsr     txwait
        bsr     delay
        bsr     rxdesc          ; 27-30 : 2, $01, $0040
        lda     #1
        sta     $14,u           ; NEXT without reading the frame
        bsr     rxdesc          ; 31-34 : 1, $02, $0040
        lda     $10,u
        sta     ,y+             ; 35 : first byte $01
        lda     $10,u
        sta     ,y+             ; 36 : $00
        lda     #1
        sta     $14,u
        lda     1,u
        sta     ,y+             ; 37 : STATUS $02
; the longest frame : 1518 bytes (header, then 1504 bytes 0, 1, 2...)
        ldx     #BUF2
        clra
fl:     sta     ,x+
        inca
        cmpx    #BUF2+1504
        bne     fl
        ldx     #f_own
        ldw     #14
        bsr     wr
        ldx     #BUF2
        ldw     #1504
        bsr     wr
        ldd     #1518
        std     $1C,u
        lda     #1
        sta     $1E,u
        bsr     rxwait
        bsr     rxdesc          ; 38-41 : 1, $04, $05EE
        ldx     #BUF
        ldw     #1518
        bsr     rd
        ldd     BUF+1516
        std     ,y++            ; 42-43 : $DEDF
        lda     #1
        sta     $14,u
; refused commands : length 10, length larger than the bytes written
        ldx     #f_own
        ldw     #10
        bsr     wr
        ldd     #10
        std     $1C,u
        lda     #1
        sta     $1E,u
        lda     1,u
        sta     ,y+             ; 44 : STATUS $06 (TX_ERR)
        lda     1,u
        sta     ,y+             ; 45 : $02 (cleared by the read)
        ldd     $1A,u
        std     ,y++            ; 46-47 : TX_FREE $2000 (the bytes were dropped)
        ldx     #f_own
        ldw     #20
        bsr     wr
        ldd     #30
        std     $1C,u
        lda     #1
        sta     $1E,u
        lda     1,u
        sta     ,y+             ; 48 : $06
; counters, interrupt status
        ldd     $20,u
        std     ,y++            ; 49-50 : RX_OK 5
        ldd     $22,u
        std     ,y++            ; 51-52 : RX_DROP 0
        ldd     $24,u
        std     ,y++            ; 53-54 : RX_CRC 0
        ldd     $26,u
        std     ,y++            ; 55-56 : RX_LEN 0
        ldd     $28,u
        std     ,y++            ; 57-58 : TX_OK 7
        lda     3,u
        sta     ,y+             ; 59 : INT_STATUS $0B
        lda     #$0F
        sta     3,u
        lda     3,u
        sta     ,y+             ; 60 : $00
; soft reset : counters to zero, configuration kept
        lda     #$87
        sta     ,u
        bsr     delay
        ldd     $28,u
        std     ,y++            ; 61-62 : TX_OK $0000
        lda     ,u
        sta     ,y+             ; 63 : CTRL $07
        lda     4,u
        sta     ,y+             ; 64 : MAC $02
        lda     #$FF
        sta     ,y+             ; 65 : end
done:   bra     done

; management read of register A of the PHY at address 1 : D = value
mdrd:   sta     $31,u
        lda     #$81
        sta     $30,u
        bsr     mdwait
        ldd     $32,u
        rts
mdwait: lda     1,u
        bita    #$10
        bne     mdwait
        rts
; writes W bytes from X into TX_DATA
wr:     pshs    y
        ldy     #ETH+$18
        tfm     x+,y
        puls    y,pc
; reads W bytes of RX_DATA at X
rd:     pshs    y
        ldy     #ETH+$10
        tfm     y,x+
        puls    y,pc
; sends a frame : W bytes from X
send:   pshs    w
        bsr     wr
        puls    w
        tfr     w,d
        std     $1C,u
        lda     #1
        sta     $1E,u
        rts
rxwait: lda     1,u
        bita    #$01
        beq     rxwait
        rts
txwait: lda     1,u
        bita    #$02
        beq     txwait
        rts
; RX_COUNT, RX_FLAGS, RX_LEN at Y
rxdesc: lda     $15,u
        sta     ,y+
        lda     $11,u
        sta     ,y+
        ldd     $12,u
        std     ,y++
        rts
delay:  ldx     #2000
dl:     leax    -1,x
        bne     dl
        rts

mac:    .fcb    $02,$00,$00,$00,$00,$01
f_own:  .fcb    $02,$00,$00,$00,$00,$01, $02,$00,$00,$00,$00,$02, $08,$00
        .fcb    14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46
        .fcb    47,48,49,50,51,52,53,54,55,56,57,58,59
f_other:.fcb    $02,$00,$00,$00,$00,$09, $02,$00,$00,$00,$00,$02, $08,$00
        .fill   46,1,$AA
f_bc:   .fcb    $FF,$FF,$FF,$FF,$FF,$FF, $02,$00,$00,$00,$00,$02, $08,$06
        .fill   50,1,$BB
f_mc:   .fcb    $01,$00,$5E,$00,$00,$FB, $02,$00,$00,$00,$00,$02, $08,$00
        .fill   50,1,$CC

        .section .vectors,"a"
        .fill   62,1,0
        .fdb    %lo16(_start)
