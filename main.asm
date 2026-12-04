
;*******************************************************************
; COE538 EEBOT PROJECT - LINE FOLLOWER WITH BASIC MAZE MEMORY
;*******************************************************************

        XDEF    Entry, _Startup
        ABSENTRY Entry

        INCLUDE 'mc9s12c32.inc'

;*******************************************************************
; EQUATES
;*******************************************************************

LCD_DAT         EQU     PORTB
LCD_CNTR        EQU     PTJ
LCD_E           EQU     $80
LCD_RS          EQU     $40

FRONT_BUMP      EQU     $04
REAR_BUMP       EQU     $08

; ---- SENSOR CALIBRATION (read the values on the LCD and adjust) ----
; Absolute sensors A,B,C,D: higher reading = darker (over the black line)
; Light floor is roughly 5C-66, black line roughly 99-CC
BLACK_TH        EQU     125             ; midway between floor and line

; Line sensor E-F: value when the robot is centred on the line.
; The lab handout gives about $68 (range $28 .. $A8). Check yours.
LINE_CENTER     EQU     104
LINE_BAND       EQU     14              ; dead band either side of centre (wider = straighter)
LINE_HIGH       EQU     LINE_CENTER+LINE_BAND
LINE_LOW        EQU     LINE_CENTER-LINE_BAND

; ---- JUNCTION DETECTION ----
; A side sensor must read (BLACK_TH + SIDE_MARGIN) or darker for
; INTERSECT_NEED scans in a row before it counts as a junction.
;   Turns on a plain straight line  -> raise INTERSECT_NEED or SIDE_MARGIN
;   Misses real junctions           -> lower them
SIDE_MARGIN     EQU     12
INTERSECT_NEED  EQU     5

; ---- TIMING (units of 50 us, used with LDY #x / JSR DEL_50US) ----
SETTLE_TIME     EQU     50              ; 2.5 ms for the CdS cell to settle (raise if readings look noisy)
ADVANCE_TIME    EQU     2000            ; 100 ms creep into a junction (raise if a T shows a phantom straight exit)
BACKUP_TIME     EQU     6000            ; 300 ms reverse after front bump
BUMP_DEBOUNCE   EQU     2000            ; 100 ms wait after a bumper is released

; ---- TURN LENGTH ----
; The minimum is a BLIND pivot. After it, the robot pivots in small
; steps until the bow sensor sees the line.
TURN_90_MIN     EQU     9000            ; 350 ms blind pivot for a 90 deg turn
U_TURN_MIN      EQU     23000           ; 1.1 s blind pivot for a 180 deg turn
TURN_SETTLE     EQU     70             ; 5 ms sensor settle while turning (slower = more reliable)
TURN_STEP       EQU     300             ; 15 ms pivot step while searching
TURN_TIMEOUT    EQU     150             ; max search steps (8-bit, max 255)

START_STRAIGHT  EQU     3000            ; short blind straight run at start (150 ms)
START_DEBOUNCE  EQU     2000            ; 100 ms debounce after the start press is released

DRIVE_TIME      EQU     2000            ; 100 ms straight drive pulse per cycle
STEER_TIME      EQU     800             ; 40 ms steering pulse per cycle
LINE_BIG        EQU     30              ; E-F error that doubles the steering pulse

; If the robot steers AWAY from the line, change this to 1
STEER_INVERT    EQU     0

; 0 = keep driving after a steering pulse (faster), 1 = stop to read
STOP_AFTER_STEER EQU    0

START_CYCLES    EQU     15              ; scans to drive dead straight after start
INTERSECT_HOLD  EQU     20              ; cycles to ignore side sensors after a junction

MAX_JUNCTIONS   EQU     20

LEFT_BIT        EQU     $01
STRAIGHT_BIT    EQU     $02
RIGHT_BIT       EQU     $04
UTURN_BIT       EQU     $08             ; only used as a "turn all the way round" code

;*******************************************************************
; RAM VARIABLES
;*******************************************************************

        ORG     $3800

SENSOR_LINE     RMB     1
SENSOR_BOW      RMB     1
SENSOR_PORT     RMB     1
SENSOR_MID      RMB     1
SENSOR_STBD     RMB     1

SENSOR_NUM      RMB     1
TEMP            RMB     1

LINE_FOUND      RMB     1
STOPPED         RMB     1

BUMP_CNT        RMB     1

JUNCTION_COUNT  RMB     1
JUNCTION_INDEX  RMB     1

PATH_HISTORY    RMB     MAX_JUNCTIONS
PATH_VISITED    RMB     MAX_JUNCTIONS

AVAILABLE_DIRS  RMB     1
TRIED_DIRS      RMB     1
CURRENT_DIR     RMB     1

MAZE_MODE       RMB     1
BACKTRACK_FLAG  RMB     1

INTERSECTION    RMB     1
INTERSECT_CNT   RMB     1
DEAD_END_FLAG   RMB     1

TURN_DIR        RMB     1               ; 0 = pivot left, 1 = pivot right
TURN_CNT        RMB     1

BLACK_TH_VAR    RMB     1               ; calibrated dark/light threshold
LINE_CENTER_VAR RMB     1               ; calibrated E-F centre value
LINE_LO_VAR     RMB     1
LINE_HI_VAR     RMB     1
CAL_LINE        RMB     1
CAL_FLOOR       RMB     1
LAST_STEER      RMB     1               ; 0 = left, 1 = right
LCD_CNT         RMB     1
STEER_LEN       RMB     2               ; length of this steering pulse

HEADING         RMB     1               ; 0=N 1=E 2=S 3=W (start facing East)
ABS_DIRS        RMB     1               ; exits at this junction, absolute mask
UNTRIED         RMB     1
CD_IDX          RMB     1
CD_DIR          RMB     1
CD_MASK         RMB     1
INTERSECT_BLOCK RMB     1
START_CNT       RMB     1

SIDE_TH_VAR     RMB     1               ; threshold for side sensors at a junction
SIDE_PORT       RMB     1               ; side readings captured AT the junction
SIDE_STBD       RMB     1

; Path memory, one entry per junction passed (N=1 E=2 S=4 W=8 masks)
PATH_ARRIVE     RMB     MAX_JUNCTIONS   ; heading when we arrived
PATH_TAKEN      RMB     MAX_JUNCTIONS   ; absolute direction last chosen

;*******************************************************************
; PROGRAM
;*******************************************************************

        ORG     $4000

Entry:
_Startup:

        LDS     #$4000

        JSR     INIT_PORTS
        JSR     OPEN_ADC
        JSR     INIT_MOTORS
        JSR     INIT_LCD
        JSR     CLEAR_LCD

        CLR     STOPPED
        CLR     JUNCTION_COUNT
        CLR     JUNCTION_INDEX
        CLR     MAZE_MODE
        CLR     BACKTRACK_FLAG
        CLR     INTERSECTION
        CLR     INTERSECT_CNT
        CLR     DEAD_END_FLAG
        CLR     TURN_DIR
        CLR     TURN_CNT

        CLR     LAST_STEER
        CLR     LCD_CNT
        MOVB    #1,HEADING
        MOVB    #START_CYCLES,START_CNT
        MOVB    #INTERSECT_HOLD,INTERSECT_BLOCK
        MOVB    #BLACK_TH,BLACK_TH_VAR
        MOVB    #LINE_CENTER,LINE_CENTER_VAR

        JSR     G_LEDS_ON

        ; Robot must be sitting centred on the line, bow over the line
        JSR     CALIBRATE
        JSR     UPDATE_LCD

        LDY     #40000                  ; 2 s to read the display
        JSR     DEL_50US

        ; start stopped: wait for a front bumper press, then go straight
        JSR     MOTOR_STOP

WAIT_START_PRESS:
        BRSET   PORTAD0,FRONT_BUMP,WAIT_START_PRESS   ; bit set = not pressed

WAIT_START_RELEASE:
        BRCLR   PORTAD0,FRONT_BUMP,WAIT_START_RELEASE ; wait for release

        LDY     #START_DEBOUNCE         ; 100 ms debounce
        JSR     DEL_50US

        ; drive straight ahead briefly, then follow the line
        JSR     MOTOR_FORWARD

        LDY     #START_STRAIGHT
        JSR     DEL_50US

        CLI

;*******************************************************************
; MAIN LOOP
;*******************************************************************

MAIN:

        JSR     CHECK_BUMPERS

        LDAA    STOPPED
        CMPA    #1
        BEQ     MAIN_TO_STOPPED

        JSR     READ_SENSORS
        JSR     CHECK_LINE
        JSR     CHECK_INTERSECTION

        LDAA    INTERSECTION
        CMPA    #1
        BEQ     MAIN_TO_INTERSECTION

        LDAA    LINE_FOUND
        CMPA    #1
        BEQ     MAIN_TO_NORMAL

        JSR     SEARCH_LINE

        JMP     MAIN

MAIN_TO_STOPPED:
        JMP     MAIN_STOPPED

MAIN_TO_INTERSECTION:
        JMP     HANDLE_INTERSECTION

MAIN_TO_NORMAL:
        JMP     NORMAL_FOLLOW

MAIN_TO_DEAD:
        JMP     HANDLE_DEAD_END

NORMAL_FOLLOW:

        JSR     LINE_FOLLOW

        INC     LCD_CNT                 ; redraw LCD only every 8th scan
        LDAA    LCD_CNT
        ANDA    #7
        BNE     NF_SKIP_LCD

        JSR     UPDATE_LCD

NF_SKIP_LCD:

        JMP     MAIN

MAIN_STOPPED:

        JSR     MOTOR_STOP
        JSR     READ_SENSORS
        JSR     UPDATE_LCD

        JMP     MAIN

;*******************************************************************
; INITIALIZATION
;*******************************************************************

INIT_PORTS:

        ; PORTAD0 pins are input-only on the C32 - no DDR register exists
        BSET    DDRA,$FF
        BSET    DDRT,%00110000
        BSET    DDRB,$FF
        BSET    DDRJ,%11000000

        RTS

INIT_MOTORS:

        BCLR    PTT,%00110000
        BCLR    PORTA,%00000011

        RTS

OPEN_ADC:

        MOVB    #$80,ATDCTL2

        LDY     #1
        JSR     DEL_50US

        MOVB    #$20,ATDCTL3
        MOVB    #$97,ATDCTL4

        BSET    ATDDIEN,$0C

        RTS

;*******************************************************************
; GUIDER LEDS
;*******************************************************************

G_LEDS_ON:

        BSET    PORTA,%00100000
        RTS

G_LEDS_OFF:

        BCLR    PORTA,%00100000
        RTS

;*******************************************************************
; READ SENSORS
; The CdS cells are slow, so each sensor needs SETTLE_TIME after it
; is selected before it is read.
;*******************************************************************

READ_SENSORS:

        CLR     SENSOR_NUM
        LDX     #SENSOR_LINE

RS_MAIN_LOOP:

        LDAA    SENSOR_NUM
        JSR     SELECT_SENSOR

        LDY     #SETTLE_TIME
        JSR     DEL_50US

        LDAA    #%10000001
        STAA    ATDCTL5

RS_WAIT:

        BRCLR   ATDSTAT0,$80,RS_WAIT

        LDAA    ATDDR0L
        STAA    0,X

        CPX     #SENSOR_STBD
        BEQ     RS_EXIT

        INC     SENSOR_NUM
        INX

        BRA     RS_MAIN_LOOP

RS_EXIT:

        RTS

;*******************************************************************
; READ ONLY THE BOW SENSOR (used while pivoting)
;*******************************************************************

READ_BOW_QUICK:

        LDAA    #1
        JSR     SELECT_SENSOR

        LDY     #TURN_SETTLE
        JSR     DEL_50US

        LDAA    #%10000001
        STAA    ATDCTL5

RBQ_WAIT:

        BRCLR   ATDSTAT0,$80,RBQ_WAIT

        LDAA    ATDDR0L
        STAA    SENSOR_BOW

        RTS

SELECT_SENSOR:

        PSHA

        LDAA    PORTA
        ANDA    #%11100011
        STAA    TEMP

        PULA

        ASLA
        ASLA
        ANDA    #%00011100

        ORAA    TEMP
        STAA    PORTA

        RTS

;*******************************************************************
; LINE DETECTION
;*******************************************************************

CHECK_LINE:

        CLR     LINE_FOUND

        LDAA    SENSOR_BOW
        CMPA    BLACK_TH_VAR
        BHS     CL_FOUND

        LDAA    SENSOR_MID
        CMPA    BLACK_TH_VAR
        BHS     CL_FOUND

        RTS

CL_FOUND:

        LDAA    #1
        STAA    LINE_FOUND

        RTS

;*******************************************************************
; INTERSECTION DETECTION
; A side sensor (port or starboard) clearly on the line (SIDE_TH_VAR)
; for INTERSECT_NEED scans in a row means a branch (T or L junction).
; Ignored for a while after a junction so the same one is not
; counted twice.
;*******************************************************************

CHECK_INTERSECTION:

        CLR     INTERSECTION

        LDAA    INTERSECT_BLOCK
        BEQ     CI_ACTIVE

        DEC     INTERSECT_BLOCK
        CLR     INTERSECT_CNT

        RTS

CI_ACTIVE:

        LDAA    SENSOR_PORT
        CMPA    SIDE_TH_VAR
        BHS     CI_SEEN

        LDAA    SENSOR_STBD
        CMPA    SIDE_TH_VAR
        BHS     CI_SEEN

        CLR     INTERSECT_CNT

        RTS

CI_SEEN:

        INC     INTERSECT_CNT

        LDAA    INTERSECT_CNT
        CMPA    #INTERSECT_NEED
        BLO     CI_EXIT

        LDAA    #1
        STAA    INTERSECTION

        CLR     INTERSECT_CNT

CI_EXIT:

        RTS

;*******************************************************************
; DEAD END DETECTION
;*******************************************************************

CHECK_DEAD_END:

        CLR     DEAD_END_FLAG

        LDAA    SENSOR_BOW
        CMPA    BLACK_TH_VAR
        BHS     CDE_EXIT

        LDAA    SENSOR_MID
        CMPA    BLACK_TH_VAR
        BHS     CDE_EXIT

        LDAA    SENSOR_PORT
        CMPA    BLACK_TH_VAR
        BHS     CDE_EXIT

        LDAA    SENSOR_STBD
        CMPA    BLACK_TH_VAR
        BHS     CDE_EXIT

        LDAA    #1
        STAA    DEAD_END_FLAG

CDE_EXIT:

        RTS

;*******************************************************************
; INTERSECTION HANDLING
; 1. remember what the side sensors saw AT the junction
; 2. creep forward, stop, take a fresh reading (bow = does the line
;    carry on straight?)
; 3. put the side readings back, work out the exits, decide
;*******************************************************************

HANDLE_INTERSECTION:

        JSR     MOTOR_STOP

        LDAA    SENSOR_PORT
        STAA    SIDE_PORT
        LDAA    SENSOR_STBD
        STAA    SIDE_STBD

        JSR     MOTOR_FORWARD

        LDY     #ADVANCE_TIME
        JSR     DEL_50US

        JSR     MOTOR_STOP

        JSR     READ_SENSORS            ; fresh bow reading after the creep

        LDAA    SIDE_PORT               ; side exits come from the junction itself
        STAA    SENSOR_PORT
        LDAA    SIDE_STBD
        STAA    SENSOR_STBD

        LDAA    #INTERSECT_HOLD
        STAA    INTERSECT_BLOCK

        JSR     DETECT_AVAILABLE_DIRS

        LDAA    MAZE_MODE
        BNE     HI_RETURN

        ; exploring: if we just came back (obstacle / all exits tried),
        ; re-use the junction already stored instead of saving a new one
        LDAA    BACKTRACK_FLAG
        BEQ     HI_SAVE

        CLR     BACKTRACK_FLAG

        LDAA    JUNCTION_COUNT
        BNE     HI_CHOOSE

HI_SAVE:

        JSR     SAVE_INTERSECTION

HI_CHOOSE:

        JSR     CHOOSE_DIRECTION

        BRA     HI_DISPATCH

HI_RETURN:

        JSR     RETURN_DIRECTION

HI_DISPATCH:

        LDAA    CURRENT_DIR

        CMPA    #LEFT_BIT
        BEQ     HI_LEFT

        CMPA    #STRAIGHT_BIT
        BEQ     HI_STRAIGHT

        CMPA    #RIGHT_BIT
        BEQ     HI_RIGHT

        CMPA    #UTURN_BIT
        BEQ     HI_UTURN

        JMP     START_BACKTRACK

HI_LEFT:

        JMP     TAKE_LEFT

HI_STRAIGHT:

        JMP     TAKE_STRAIGHT

HI_RIGHT:

        JMP     TAKE_RIGHT

HI_UTURN:

        JMP     TAKE_UTURN

TAKE_LEFT:

        LDAA    HEADING
        ADDA    #3
        ANDA    #3
        STAA    HEADING

        LDAA    #0
        STAA    TURN_DIR

        LDY     #TURN_90_MIN
        JSR     TURN_TO_LINE

        JSR     MOTOR_FORWARD

        JMP     MAIN

TAKE_STRAIGHT:

        JSR     MOTOR_FORWARD

        LDY     #1000
        JSR     DEL_50US

        JMP     MAIN

TAKE_RIGHT:

        LDAA    HEADING
        ADDA    #1
        ANDA    #3
        STAA    HEADING

        LDAA    #1
        STAA    TURN_DIR

        LDY     #TURN_90_MIN
        JSR     TURN_TO_LINE

        JSR     MOTOR_FORWARD

        JMP     MAIN

TAKE_UTURN:

        LDAA    HEADING
        ADDA    #2
        ANDA    #3
        STAA    HEADING

        LDAA    #0
        STAA    TURN_DIR

        LDY     #U_TURN_MIN
        JSR     TURN_TO_LINE

        JSR     MOTOR_FORWARD

        JMP     MAIN

;*******************************************************************
; TURN TO LINE
; Passed: TURN_DIR (0 = left, 1 = right), Y = minimum pivot time
; Pivots for the minimum time, then pivots in short steps, stopping
; after each step to read the bow sensor, until it sees the line.
;*******************************************************************

TURN_TO_LINE:

        JSR     PIVOT_START
        JSR     DEL_50US

        LDAA    #TURN_TIMEOUT
        STAA    TURN_CNT

TTL_LOOP:

        JSR     MOTOR_STOP
        JSR     READ_BOW_QUICK

        LDAA    SENSOR_BOW
        CMPA    BLACK_TH_VAR
        BHS     TTL_DONE

        DEC     TURN_CNT
        BEQ     TTL_DONE

        JSR     PIVOT_START

        LDY     #TURN_STEP
        JSR     DEL_50US

        BRA     TTL_LOOP

TTL_DONE:

        JSR     MOTOR_STOP

        RTS

PIVOT_START:

        LDAA    TURN_DIR
        BEQ     PS_LEFT

        JSR     MOTOR_RIGHT

        RTS

PS_LEFT:

        JSR     MOTOR_LEFT

        RTS

;*******************************************************************
; DETECT AVAILABLE DIRECTIONS
; Builds the relative exits (AVAILABLE_DIRS) from the sensors, then
; converts them to absolute compass exits (ABS_DIRS) using HEADING.
;*******************************************************************

DETECT_AVAILABLE_DIRS:

        CLR     AVAILABLE_DIRS

        LDAA    SENSOR_PORT
        CMPA    BLACK_TH_VAR
        BLO     DAD_STRAIGHT

        LDAA    AVAILABLE_DIRS
        ORAA    #LEFT_BIT
        STAA    AVAILABLE_DIRS

DAD_STRAIGHT:

        LDAA    SENSOR_BOW
        CMPA    BLACK_TH_VAR
        BLO     DAD_RIGHT

        LDAA    AVAILABLE_DIRS
        ORAA    #STRAIGHT_BIT
        STAA    AVAILABLE_DIRS

DAD_RIGHT:

        LDAA    SENSOR_STBD
        CMPA    BLACK_TH_VAR
        BLO     DAD_CONVERT

        LDAA    AVAILABLE_DIRS
        ORAA    #RIGHT_BIT
        STAA    AVAILABLE_DIRS

DAD_CONVERT:

        CLR     ABS_DIRS

        LDAA    AVAILABLE_DIRS
        ANDA    #LEFT_BIT
        BEQ     DAD_CONV_S

        LDAA    HEADING
        ADDA    #3
        ANDA    #3
        JSR     DIR_MASK
        ORAA    ABS_DIRS
        STAA    ABS_DIRS

DAD_CONV_S:

        LDAA    AVAILABLE_DIRS
        ANDA    #STRAIGHT_BIT
        BEQ     DAD_CONV_R

        LDAA    HEADING
        JSR     DIR_MASK
        ORAA    ABS_DIRS
        STAA    ABS_DIRS

DAD_CONV_R:

        LDAA    AVAILABLE_DIRS
        ANDA    #RIGHT_BIT
        BEQ     DAD_DONE

        LDAA    HEADING
        ADDA    #1
        ANDA    #3
        JSR     DIR_MASK
        ORAA    ABS_DIRS
        STAA    ABS_DIRS

DAD_DONE:

        RTS

; Passed: A = direction 0..3   Returns: A = mask 1,2,4,8   (B changed)
DIR_MASK:

        LDAB    #1

DM_LOOP:

        TSTA
        BEQ     DM_DONE

        ASLB
        DECA

        BRA     DM_LOOP

DM_DONE:

        TBA

        RTS

;*******************************************************************
; SAVE INTERSECTION
; Remembers the exits found here, the heading we arrived with, and
; that nothing has been tried yet.
;*******************************************************************

SAVE_INTERSECTION:

        LDAA    JUNCTION_COUNT
        CMPA    #MAX_JUNCTIONS
        BHS     SI_EXIT

        TAB

        LDX     #PATH_HISTORY
        ABX

        LDAA    ABS_DIRS
        STAA    0,X

        LDX     #PATH_VISITED
        ABX

        CLR     0,X

        LDX     #PATH_ARRIVE
        ABX

        LDAA    HEADING
        STAA    0,X

        INC     JUNCTION_COUNT

SI_EXIT:

        RTS

;*******************************************************************
; CHOOSE DIRECTION (exploring)
; Picks the first exit not yet tried (straight, left, right), marks
; it as tried, and remembers it in PATH_TAKEN. Returns CURRENT_DIR =
; LEFT_BIT / STRAIGHT_BIT / RIGHT_BIT, or 0 if every exit was tried.
;*******************************************************************

CHOOSE_DIRECTION:

        CLR     CURRENT_DIR

        LDAA    JUNCTION_COUNT
        BEQ     CD_NONE

        DECA
        TAB
        STAB    CD_IDX

        LDX     #PATH_HISTORY
        ABX

        LDAA    0,X
        STAA    AVAILABLE_DIRS

        LDX     #PATH_VISITED
        ABX

        LDAA    0,X
        STAA    TRIED_DIRS

        COMA
        ANDA    AVAILABLE_DIRS
        STAA    UNTRIED

        ; 1) straight on
        LDAA    HEADING
        STAA    CD_DIR
        JSR     DIR_MASK
        BITA    UNTRIED
        BEQ     CD_LEFT

        LDAB    #STRAIGHT_BIT
        BRA     CD_PICK

CD_LEFT:

        LDAA    HEADING
        ADDA    #3
        ANDA    #3
        STAA    CD_DIR
        JSR     DIR_MASK
        BITA    UNTRIED
        BEQ     CD_RIGHT

        LDAB    #LEFT_BIT
        BRA     CD_PICK

CD_RIGHT:

        LDAA    HEADING
        ADDA    #1
        ANDA    #3
        STAA    CD_DIR
        JSR     DIR_MASK
        BITA    UNTRIED
        BEQ     CD_NONE

        LDAB    #RIGHT_BIT

CD_PICK:

        STAB    CURRENT_DIR
        STAA    CD_MASK

        LDAB    CD_IDX

        LDX     #PATH_VISITED
        ABX

        LDAA    0,X
        ORAA    CD_MASK
        STAA    0,X

        LDX     #PATH_TAKEN
        ABX

        LDAA    CD_DIR
        STAA    0,X

        RTS

CD_NONE:

        CLR     CURRENT_DIR

        RTS

;*******************************************************************
; RETURN DIRECTION
; Pops the last junction and leaves it by the road we first arrived
; on. Used when retracing after the rear bumper was tapped, and when
; every exit of a junction has been tried (backtracking).
; Returns CURRENT_DIR = LEFT / STRAIGHT / RIGHT / UTURN bit.
;*******************************************************************

RETURN_DIRECTION:

        LDAA    JUNCTION_COUNT
        BEQ     RD_STRAIGHT

        DECA
        STAA    JUNCTION_COUNT
        TAB

        LDX     #PATH_ARRIVE
        ABX

        LDAA    0,X
        ADDA    #2
        ANDA    #3
        SUBA    HEADING
        ANDA    #3

        BEQ     RD_STRAIGHT

        CMPA    #1
        BEQ     RD_RIGHT

        CMPA    #3
        BEQ     RD_LEFT

        ; difference of 2 = turn all the way round
        LDAA    #UTURN_BIT
        STAA    CURRENT_DIR

        RTS

RD_STRAIGHT:

        LDAA    #STRAIGHT_BIT
        STAA    CURRENT_DIR

        RTS

RD_RIGHT:

        LDAA    #RIGHT_BIT
        STAA    CURRENT_DIR

        RTS

RD_LEFT:

        LDAA    #LEFT_BIT
        STAA    CURRENT_DIR

        RTS

;*******************************************************************
; BACKTRACK
;*******************************************************************

HANDLE_DEAD_END:

        JSR     MOTOR_STOP

        LDAA    #1
        STAA    BACKTRACK_FLAG

        JSR     MOTOR_REVERSE

        LDY     #1000
        JSR     DEL_50US

        JSR     MOTOR_STOP
        JSR     REVERSE_SEARCH

        JMP     MAIN

START_BACKTRACK:

        ; every exit here has been tried: forget this junction and leave
        ; it by the road we first came in on (left / right / straight /
        ; U-turn, whichever it takes from the way we are facing now)
        LDAA    #1
        STAA    BACKTRACK_FLAG

        JSR     RETURN_DIRECTION

        JMP     HI_DISPATCH

;*******************************************************************
; REVERSE SEARCH
;*******************************************************************

REVERSE_SEARCH:

        LDAA    #100
        STAA    BUMP_CNT

RSR_LOOP:

        JSR     READ_SENSORS

        LDAA    SENSOR_LINE

        CMPA    LINE_LO_VAR
        BLO     RSR_LEFT

        CMPA    LINE_HI_VAR
        BHI     RSR_RIGHT

        JSR     MOTOR_REVERSE

        BRA     RSR_CHECK

RSR_LEFT:

        JSR     MOTOR_RIGHT

        BRA     RSR_CHECK

RSR_RIGHT:

        JSR     MOTOR_LEFT

RSR_CHECK:

        LDY     #50
        JSR     DEL_50US

        DEC     BUMP_CNT
        BNE     RSR_LOOP

        JSR     MOTOR_STOP

        RTS

;*******************************************************************
; LINE FOLLOWING
;*******************************************************************

LINE_FOLLOW:

        LDAA    LINE_FOUND
        CMPA    #1
        BEQ     LF_TRACK

        JSR     SEARCH_LINE

        RTS

LF_TRACK:

        LDAA    SENSOR_LINE

        CMPA    LINE_HI_VAR
        BHI     LF_HIGH

        CMPA    LINE_LO_VAR
        BLO     LF_LOW

        ; on the line: keep driving through the next scan (no stop)
        JSR     MOTOR_FORWARD

        RTS

LF_HIGH:

        LDAA    SENSOR_LINE
        SUBA    LINE_CENTER_VAR
        JSR     SET_STEER_LEN

        LDAA    #STEER_INVERT
        BNE     LF_TURN_LEFT
        BRA     LF_TURN_RIGHT

LF_LOW:

        LDAA    LINE_CENTER_VAR
        SUBA    SENSOR_LINE
        JSR     SET_STEER_LEN

        LDAA    #STEER_INVERT
        BNE     LF_TURN_RIGHT
        BRA     LF_TURN_LEFT

;*******************************************************************
; MOTOR CONTROL
;*******************************************************************

MOTOR_FORWARD:

        BCLR    PORTA,%00000011
        BSET    PTT,%00110000

        RTS

MOTOR_REVERSE:

        BSET    PORTA,%00000011
        BSET    PTT,%00110000

        RTS

MOTOR_LEFT:

        BSET    PORTA,%00000001
        BCLR    PORTA,%00000010
        BSET    PTT,%00110000

        RTS

MOTOR_RIGHT:

        BCLR    PORTA,%00000001
        BSET    PORTA,%00000010
        BSET    PTT,%00110000

        RTS

MOTOR_STOP:

        BCLR    PTT,%00110000

        RTS

;*******************************************************************
; STEERING
; Each correction is a short pulse; then the robot either carries on
; forward or stops (STOP_AFTER_STEER).
;*******************************************************************

; Passed: A = how far the E-F reading is from centre
; Big error -> longer steering pulse
SET_STEER_LEN:

        CMPA    #LINE_BIG
        BHI     SSL_BIG

        CMPA    #LINE_BAND+8
        BHI     SSL_MED

        LDY     #STEER_TIME/2           ; small error: tiny nudge
        STY     STEER_LEN

        RTS

SSL_MED:

        LDY     #STEER_TIME
        STY     STEER_LEN

        RTS

SSL_BIG:

        LDY     #STEER_TIME*2
        STY     STEER_LEN

        RTS

; End of a steering pulse: carry on forward, or stop to read cleanly
STEER_FINISH:

        LDAA    #STOP_AFTER_STEER
        BNE     SF_STOP

        JSR     MOTOR_FORWARD

        RTS

SF_STOP:

        JSR     MOTOR_STOP

        RTS

LF_TURN_LEFT:

        BCLR    PORTA,%00000011

        BCLR    PTT,%00010000
        BSET    PTT,%00100000

        LDAA    #0
        STAA    LAST_STEER

        LDY     STEER_LEN
        JSR     DEL_50US

        JSR     STEER_FINISH

        RTS

LF_TURN_RIGHT:

        BCLR    PORTA,%00000011

        BCLR    PTT,%00100000
        BSET    PTT,%00010000

        LDAA    #1
        STAA    LAST_STEER

        LDY     STEER_LEN
        JSR     DEL_50US

        JSR     STEER_FINISH

        RTS

; Line lost: pivot a small step toward the side we last steered to
SEARCH_LINE:

        LDAA    START_CNT
        BEQ     SL_SEARCH

        DEC     START_CNT

        JSR     MOTOR_FORWARD

        RTS

SL_SEARCH:

        LDAA    LAST_STEER
        BNE     SL_RIGHT

        JSR     MOTOR_LEFT

        BRA     SL_GO

SL_RIGHT:

        JSR     MOTOR_RIGHT

SL_GO:

        LDY     #TURN_STEP
        JSR     DEL_50US

        JSR     MOTOR_STOP

        RTS

;*******************************************************************
; CALIBRATE (robot stationary, centred on the line at start-up)
; Bow/mid sensors are on the line, port/starboard are on the floor,
; so the dark/light threshold is the average of the two, and the
; E-F reading is the centre value for steering.
; Also builds the stricter side-sensor threshold for junctions.
;*******************************************************************

CALIBRATE:

        JSR     READ_SENSORS

        LDAA    SENSOR_BOW
        LSRA
        STAA    TEMP
        LDAA    SENSOR_MID
        LSRA
        ADDA    TEMP
        STAA    CAL_LINE

        LDAA    SENSOR_PORT
        LSRA
        STAA    TEMP
        LDAA    SENSOR_STBD
        LSRA
        ADDA    TEMP
        STAA    CAL_FLOOR

        LDAA    CAL_LINE
        SUBA    CAL_FLOOR
        BLS     CAL_DONE
        CMPA    #30
        BLO     CAL_DONE

        LDAA    CAL_LINE
        LSRA
        STAA    TEMP
        LDAA    CAL_FLOOR
        LSRA
        ADDA    TEMP
        STAA    BLACK_TH_VAR

        LDAA    SENSOR_LINE
        STAA    LINE_CENTER_VAR

CAL_DONE:

        LDAA    LINE_CENTER_VAR
        ADDA    #LINE_BAND
        STAA    LINE_HI_VAR

        LDAA    LINE_CENTER_VAR
        SUBA    #LINE_BAND
        STAA    LINE_LO_VAR

        LDAA    BLACK_TH_VAR
        ADDA    #SIDE_MARGIN
        BCC     CAL_SIDE_OK
        LDAA    #$FF

CAL_SIDE_OK:

        STAA    SIDE_TH_VAR

        RTS

;*******************************************************************
; BUMPER CONTROL
;*******************************************************************

CHECK_BUMPERS:

        LDAA    STOPPED
        CMPA    #1
        BEQ     CB_RESTART

        BRSET   PORTAD0,FRONT_BUMP,CB_CHECK_REAR

        JSR     FRONT_BUMPER_HIT

        RTS

CB_CHECK_REAR:

        BRSET   PORTAD0,REAR_BUMP,CB_EXIT

        LDAA    MAZE_MODE
        BNE     CB_STOP

        ; first rear tap = destination reached: turn around and
        ; retrace the saved path back to the start
        JSR     MOTOR_STOP

CB_REAR_RELEASE:

        BRCLR   PORTAD0,REAR_BUMP,CB_REAR_RELEASE

        LDY     #BUMP_DEBOUNCE          ; let the bumper stop bouncing
        JSR     DEL_50US

        LDAA    #1
        STAA    MAZE_MODE

        CLR     BACKTRACK_FLAG
        CLR     INTERSECT_CNT

        LDAA    #INTERSECT_HOLD
        STAA    INTERSECT_BLOCK

        LDAA    HEADING
        ADDA    #2
        ANDA    #3
        STAA    HEADING

        LDAA    #0
        STAA    TURN_DIR

        LDY     #U_TURN_MIN
        JSR     TURN_TO_LINE

        JSR     MOTOR_FORWARD

        RTS

CB_STOP:

        LDAA    #1
        STAA    STOPPED

        JSR     MOTOR_STOP

        RTS

CB_RESTART:

        BRSET   PORTAD0,FRONT_BUMP,CB_STOPPED

        CLR     STOPPED

        RTS

CB_STOPPED:

        JSR     MOTOR_STOP

        RTS

CB_EXIT:

        RTS

;*******************************************************************
; FRONT BUMPER RECOVERY
; Back away from the obstacle, wait for the bumper to release,
; debounce, make a full 180 degree turn back onto the line, and flag
; that we are retracing so the next junction re-uses the stored one
; and tries its other exit.
;*******************************************************************

FRONT_BUMPER_HIT:

        JSR     MOTOR_REVERSE

        LDY     #BACKUP_TIME
        JSR     DEL_50US

        JSR     MOTOR_STOP

FB_WAIT_RELEASE:

        BRCLR   PORTAD0,FRONT_BUMP,FB_WAIT_RELEASE

        LDY     #BUMP_DEBOUNCE          ; let the bumper stop bouncing
        JSR     DEL_50US

        LDAA    #1
        STAA    BACKTRACK_FLAG

        CLR     INTERSECT_CNT

        LDAA    #INTERSECT_HOLD
        STAA    INTERSECT_BLOCK

        LDAA    HEADING
        ADDA    #2
        ANDA    #3
        STAA    HEADING

        LDAA    #0
        STAA    TURN_DIR

        LDY     #U_TURN_MIN             ; long blind pivot, then search for line
        JSR     TURN_TO_LINE

        JSR     MOTOR_FORWARD

        RTS

;*******************************************************************
; LCD ROUTINES (8-bit interface, as in the read-guider lab code)
;*******************************************************************

INIT_LCD:

        LDY     #2000
        JSR     DEL_50US

        LDAA    #$38
        JSR     CMD2LCD

        LDAA    #$0C
        JSR     CMD2LCD

        LDAA    #$06
        JSR     CMD2LCD

        LDAA    #$01
        JSR     CMD2LCD

        LDY     #40
        JSR     DEL_50US

        RTS

CLEAR_LCD:

        LDAA    #$01
        JSR     CMD2LCD

        LDY     #40
        JSR     DEL_50US

        RTS

CMD2LCD:

        BCLR    LCD_CNTR,LCD_RS
        JSR     DATA_MOV

        RTS

PUTC_LCD:

        BSET    LCD_CNTR,LCD_RS
        JSR     DATA_MOV

        RTS

PUTS_LCD:

        LDAA    1,X+
        BEQ     LCD_STRING_DONE

        JSR     PUTC_LCD

        BRA     PUTS_LCD

LCD_STRING_DONE:

        RTS

DATA_MOV:

        BSET    LCD_CNTR,LCD_E
        STAA    LCD_DAT

        NOP
        NOP
        NOP

        BCLR    LCD_CNTR,LCD_E

        LDY     #1
        JSR     DEL_50US

        RTS

;*******************************************************************
; LCD DISPLAY
;*******************************************************************

UPDATE_LCD:

        LDAA    #$80
        JSR     CMD2LCD

        LDAA    #$41
        JSR     PUTC_LCD

        LDAA    #$3A
        JSR     PUTC_LCD

        LDAA    SENSOR_BOW
        JSR     DISPLAY_HEX

        LDAA    #$20
        JSR     PUTC_LCD

        LDAA    #$42
        JSR     PUTC_LCD

        LDAA    #$3A
        JSR     PUTC_LCD

        LDAA    SENSOR_PORT
        JSR     DISPLAY_HEX

        LDAA    #$20
        JSR     PUTC_LCD

        LDAA    #$43
        JSR     PUTC_LCD

        LDAA    #$3A
        JSR     PUTC_LCD

        LDAA    SENSOR_MID
        JSR     DISPLAY_HEX

        LDX     #HEAD_TAB               ; heading letter N/E/S/W
        LDAB    HEADING
        LDAA    B,X
        JSR     PUTC_LCD

        LDAA    #$46                    ; F = exploring, R = returning
        TST     MAZE_MODE
        BEQ     UL_MODE
        LDAA    #$52

UL_MODE:

        JSR     PUTC_LCD

        LDAA    #$C0
        JSR     CMD2LCD

        LDAA    #$44
        JSR     PUTC_LCD

        LDAA    #$3A
        JSR     PUTC_LCD

        LDAA    SENSOR_STBD
        JSR     DISPLAY_HEX

        LDAA    #$20
        JSR     PUTC_LCD

        LDAA    #$45
        JSR     PUTC_LCD

        LDAA    #$46
        JSR     PUTC_LCD

        LDAA    #$3A
        JSR     PUTC_LCD

        LDAA    SENSOR_LINE
        JSR     DISPLAY_HEX

        LDAA    #$20                    ; J:nn = junctions saved
        JSR     PUTC_LCD

        LDAA    #$4A
        JSR     PUTC_LCD

        LDAA    #$3A
        JSR     PUTC_LCD

        LDAA    JUNCTION_COUNT
        JSR     DISPLAY_HEX

        RTS

HEAD_TAB:
        FCC     "NESW"

;*******************************************************************
; HEX DISPLAY
;*******************************************************************

DISPLAY_HEX:

        PSHA

        LSRA
        LSRA
        LSRA
        LSRA

        JSR     HEX_TO_ASCII
        JSR     PUTC_LCD

        PULA

        ANDA    #$0F

        JSR     HEX_TO_ASCII
        JSR     PUTC_LCD

        RTS

HEX_TO_ASCII:

        CMPA    #$09
        BLS     HEX_DIGIT

        ADDA    #$37

        RTS

HEX_DIGIT:

        ADDA    #$30

        RTS

;*******************************************************************
; DELAY
;*******************************************************************

DEL_50US:

        PSHX

DEL_OUTER:

        LDX     #300

DEL_INNER:

        NOP

        DBNE    X,DEL_INNER
        DBNE    Y,DEL_OUTER

        PULX

        RTS

;*******************************************************************
; RESET VECTOR
;*******************************************************************

        ORG     $FFFE




