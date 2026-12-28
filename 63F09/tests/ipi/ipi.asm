* ipi : interrupts between cores of the BAC (register at BAC+38, EIRQ14 of the target), 4 cores.
* Copyright (C) 2026 Dr. BERTRAND Joel, Claude
* A 1 in another core's bit raises its interrupt, a 1 in the writer's own bit acknowledges it, a 0 does nothing.
* RESULT = $600D, or $BAD0 + number of the step which failed.
*   1 : core 0 raises $0E : cores 1, 2, 3 take it once each, core 0 nothing, the register reads 0
*   2 : $0F (own bit included) : the same once more, core 0 not interrupted
*   3 : the own bit alone and $00 : no interrupt at all
*   4 : core 0 masked (DII) ; the others answer $01 ; core 0 then SENDS : its pending bit must survive ; ENI takes it
*   5 : core 3 stopped : the request stays pending, taken when the core is started
*   6 : crossed sends, 200 rounds, every core to every other : the last request of every sender is seen
	ORG		$FFFF0010

START:
	LDMD	#$31
	LDA		>BAC0+1
	CMPA	#$01
	BEQ		CPU0
	CMPA	#$02
	BNE		NOT1
	LDS		#$FFFC0C00
	BRA		OTHER
NOT1:
	CMPA	#$04
	BNE		NOT2
	LDS		#$FFFC0E00
	BRA		OTHER
NOT2:
	LDS		#$FFFC1200
OTHER:
	ENI
	ANDCC	#$AF
	LDA		>BAC0+1
	LDX		#READY
	INC		A,X
WGO:
	TST		>GO
	BEQ		WGO
	JSR		STRESS
PARK:
	BRA		PARK

CPU0:
	LDS		#$FFFC0B00
	LDQ		#0
	LDX		#$FFFC0000
	LDY		#$0200
CLR1:
	STQ		,X
	LEAX	4,X
	LEAY	-1,Y
	BNE		CLR1
	ENI
	ANDCC	#$AF
	LDA		#$0F
	STA		>BAC0
WRDY:
	LDA		>READY+2
	ANDA	>READY+4
	ANDA	>READY+8
	BEQ		WRDY

* step 1
	LDA		#1
	STA		>STEP
	LDA		#$0E
	STA		>IPI
	JSR		DELAY
	LDD		#$0001
	JSR		CHECK3
	LDA		>PEND+2
	BITA	#$02
	LBEQ	FAIL

* step 2
	INC		>STEP
	LDA		#$0F
	STA		>IPI
	JSR		DELAY
	LDD		#$0002
	JSR		CHECK3

* step 3
	INC		>STEP
	LDA		#$01
	STA		>IPI
	CLR		>IPI
	JSR		DELAY
	LDD		#$0002
	JSR		CHECK3

* step 4
	INC		>STEP
	DII
	LDA		#1
	STA		>PHASE
	LDA		#$0E
	STA		>IPI
	JSR		DELAY
	LDA		>IPI
	CMPA	#$01
	LBNE	FAIL
	CLR		>PHASE
	LDA		#$02
	STA		>IPI
	JSR		DELAY
	LDA		>IPI
	CMPA	#$01
	LBNE	FAIL
	TST		>CNT+1
	LBNE	FAIL
	ENI
	JSR		DELAY
	LDA		>CNT+1
	CMPA	#1
	LBNE	FAIL
	LDA		>IPI
	LBNE	FAIL
	LDA		>CNT+2
	CMPA	#4
	LBNE	FAIL
	LDA		>CNT+4
	CMPA	#3
	LBNE	FAIL
	LDA		>CNT+8
	CMPA	#3
	LBNE	FAIL

* step 5
	INC		>STEP
	LDA		#$07
	STA		>BAC0
	JSR		DELAY
	LDA		#$08
	STA		>IPI
	JSR		DELAY
	LDA		>IPI
	CMPA	#$08
	LBNE	FAIL
	LDA		>CNT+8
	CMPA	#3
	LBNE	FAIL
	LDA		#$0F
	STA		>BAC0
	JSR		DELAY
	LDA		>CNT+8
	CMPA	#4
	LBNE	FAIL
	LDA		>IPI
	LBNE	FAIL

* step 6
	INC		>STEP
	LDA		#2
	STA		>PHASE
	LDA		#1
	STA		>GO
	JSR		STRESS
WDONE:
	LDA		>DONE+2
	ANDA	>DONE+4
	ANDA	>DONE+8
	BEQ		WDONE
	JSR		DELAY
	LDA		>IPI
	LBNE	FAIL
* SEEN[t][s] = 200 for every s /= t
	LDX		#SEEN
	CLR		>TI
CHKT:
	CLR		>SI
CHKS:
	LDA		,X+
	LDB		>TI
	CMPB	>SI
	BEQ		CHKN
	CMPA	#ROUNDS
	LBNE	FAIL
CHKN:
	INC		>SI
	LDB		>SI
	CMPB	#4
	BNE		CHKS
	INC		>TI
	LDB		>TI
	CMPB	#4
	BNE		CHKT
	LDD		#$600D
	STD		>RESULT
	BRA		END
FAIL:
	LDB		>STEP
	LDA		#$BA
	ADDB	#$D0
	STD		>RESULT
END:
	FCB		$CF
PARK2:
	BRA		PARK2

* A = 0, B = expected count of cores 1, 2, 3 ; core 0 none ; nothing pending
CHECK3:
	CMPB	>CNT+2
	BNE		CHKF
	CMPB	>CNT+4
	BNE		CHKF
	CMPB	>CNT+8
	BNE		CHKF
	TST		>CNT+1
	BNE		CHKF
	TST		>IPI
	BNE		CHKF
	RTS
CHKF:
	LEAS	2,S
	LBRA	FAIL

DELAY:
	PSHS	Y
	LDY		#200
DLY:
	LEAY	-1,Y
	BNE		DLY
	PULS	Y
	RTS

* every core : ROUNDS times, a new request number for each of the others, then one write which interrupts them all
STRESS:
	LDA		>BAC0+1
	CLRB
IDX1:
	LSRA
	BCS		IDX2
	INCB
	BRA		IDX1
IDX2:
	LSLB
	LSLB
	LDX		#REQ
	ABX
	LDA		>BAC0+1
	COMA
	ANDA	#$0F
	LDB		#1
SLOOP:
	STB		0,X
	STB		1,X
	STB		2,X
	STB		3,X
	STA		>IPI
	CMPB	#ROUNDS
	BEQ		SEND
	INCB
	BRA		SLOOP
SEND:
	LDA		>BAC0+1
	LDX		#DONE
	INC		A,X
	RTS

* EIRQ14 : acknowledge FIRST, then read what is asked
IPIH:
	PSHS	A,B,X,Y
	LDB		>IPI
	LDA		>BAC0+1
	STA		>IPI
	LDX		#CNT
	INC		A,X
	LDX		#PEND
	STB		A,X
	LDB		>PHASE
	CMPB	#1
	BNE		NOREPLY
	CMPA	#$01
	BEQ		HDONE
	LDB		#$01
	STB		>IPI
	BRA		HDONE
NOREPLY:
	CMPB	#2
	BNE		HDONE
	CLRB
HIX1:
	LSRA
	BCS		HIX2
	INCB
	BRA		HIX1
HIX2:
	LDX		#REQ
	ABX
	LSLB
	LSLB
	LDY		#SEEN
	LEAY	B,Y
	LDA		0,X
	STA		0,Y
	LDA		4,X
	STA		1,Y
	LDA		8,X
	STA		2,Y
	LDA		12,X
	STA		3,Y
HDONE:
	PULS	A,B,X,Y
	RTI

BAC0	EQU		$FFFEA000
IPI		EQU		$FFFEA026
ROUNDS	EQU		200
PHASE	EQU		$FFFC0010
STEP	EQU		$FFFC0011
GO		EQU		$FFFC0012
TI		EQU		$FFFC0013
SI		EQU		$FFFC0014
RESULT	EQU		$FFFC0020
READY	EQU		$FFFC0100
DONE	EQU		$FFFC0110
CNT		EQU		$FFFC0120
PEND	EQU		$FFFC0130
REQ		EQU		$FFFC0200
SEEN	EQU		$FFFC0240

	ORG		$FFFFFFDC
	FDB		IPIH
	ORG		$FFFFFFFE
	FDB		$0010

	END
