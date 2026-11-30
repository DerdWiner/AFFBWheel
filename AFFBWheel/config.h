#pragma once
#include <Arduino.h> //for analog pin macros (A0..A11) used in sanity checks below
//---------------------------Constants, do not change--------------------
#define ST_ENCODER  0
#define ST_TLE5010  1
#define ST_AS5600   2
#define ST_MLX90316 3

#define PT_INTERNAL     0
#define PT_HC164        1
#define PT_MCP3204_4W   2
#define PT_MCP3204_SPI  3
#define PT_ADS1015      4
#define PT_ADS7828      5

#define BT_74HC165      0
#define BT_MCP23017     1
#define BT_CD4021B      2
#define BT_PCF857x      3
#define BT_NONE         0xFF
//-----------------------------------------------------------------------

//---------------------------Configuration-------------------------------

#define SERIAL_BAUDRATE 2000000

//Bench test build of the wheel PCB: buttons, NJU3718 display and the serial
//console only. HID/FFB wiring is not called and drops out of the link
//(gc-sections), which frees several KB. Keep undefined for the real wheel.
//#define WHEELTEST

//Bench wiring: use the same Arduino pins as the bench test sketches
//(btntest/displaytest/btndisp): SCK/DISP_CLK=15, PL=3, shared DATA=2,
//STB=6; buttons wired straight to 165 outputs so pressed = QH HIGH
//(no HC03 inverter), all 24 chain inputs wired (no floating mask);
//AS5600 I2C moved to 4/5 because 2/3 are taken by the bus.
//Comment out when flashing the real v7 wheel board.
#define BENCH_WIRING

//Release build for the real wheel: drops the serial console (processSerial,
//the Print machinery and all its format strings) from the link to free
//space for HID/FFB. The USB CDC interface itself stays but is silent.
//Choose either this or WHEELTEST, not both.
//#define NO_SERIAL

#if defined(WHEELTEST) && defined(NO_SERIAL)
#error config.h: WHEELTEST is console-only and NO_SERIAL is HID-only, they cannot be combined
#endif

//---------------------------Steering axis-------------------------------
//different types of wheel sensor. Choose only one!
//#define STEER_TYPE ST_ENCODER
//#define STEER_TYPE ST_TLE5010
#define STEER_TYPE ST_AS5600
//#define STEER_TYPE ST_MLX90316

//settings for encoder
#define ENCODER_PIN1  0       //encoder pins must be interrupt pins:[0, 1, 2, 3]
#define ENCODER_PIN2  1    
#define ENCODER_PPR   400    //PPR = CPR/4

//settings for TLE5010
#define TLE5010_PIN_CS 1

//settings for MLX90316
#define MLX90316_PIN_CS 1

//wheel sensor bitdepth. Not supposed to be changed.
#define STEER_BITDEPTH 13
//default wheel range in degrees.
#define WHEEL_RANGE_DEFAULT 900

//transmission ratio (see readme)
//#define STEER_TM_RATIO_ENABLED       //Uncomment to enable feature
#define STEER_TM_RATIO_MUL       1   //Multiplication factor
#define STEER_TM_RATIO_DIV       1   //Division factor

//---------------------------I2C----------------------------------------
//bitbang I2С pins - AS5600 on the steering axis (pedal ADCs when added)
//pro micro: pins 2/3 are SDA/SCL on the ATmega32U4 as well
#define I2C_PIN_SDA   2  //any free pins
#define I2C_PIN_SCL   3

#define I2C_DELAY 1
//---------------------------analog axes---------------------------
//aux analog axes pins
//If aux axis is not needed, comment out corresponding line.
//pedals are not wired yet and no aux axes on this build -> all off
//#define PIN_AUX1    A3
//#define PIN_AUX2    A8
//#define PIN_AUX3    A6
//#define PIN_AUX4    A7


//different ways of connecting pedals. Choose only one!
#define PEDALS_TYPE PT_INTERNAL           //use internal ADC
//#define PEDALS_TYPE PT_HC164              //use analog multiplexer 74HC4051/74HC4052/74HC4067 + 74HC164
//#define PEDALS_TYPE PT_MCP3204_4W         //use external ADC MCP3204 (4-wire)
//#define PEDALS_TYPE PT_MCP3204_SPI        //use external ADC MCP3204 (6-wire SPI)
//#define PEDALS_TYPE PT_ADS1015            //use external ADC ADS1015
//#define PEDALS_TYPE PT_ADS7828            //use external ADC ADS7828

//settings for internal ADC
//analog axes pins
#define PIN_ACC     A0
#define PIN_BRAKE   A1
#define PIN_CLUTCH  A2

//#define AA_PULLUP              //internal ADC with pullups for analog axes
//#define AA_PULLUP_LINEARIZE    //uncomment if need to linearize

//settings for analog multiplexer + 74HC164
#define MP_HC164_PIN_ADATA  A0       //analog pin
#define MP_HC164_PIN_SCK    15       

//settings for MCP3204
#define MCP3204_CH_ACC     0     //channels for axes
#define MCP3204_CH_BRAKE   1
#define MCP3204_CH_CLUTCH  2

//settings for MCP3204 (SPI)
#define MCP3204_PIN_CS    A0

//settings for MCP3204 (4wire)
//v1
#define MCP3204_4W_PIN_SCK  A0
#define MCP3204_4W_PIN_MOSI 16
#define MCP3204_4W_PIN_MISO 14

//v2 
//#define MCP3204_4W_PIN_SCK  15
//#define MCP3204_4W_PIN_MOSI A0
//#define MCP3204_4W_PIN_MISO A0

//v3
//#define MCP3204_4W_PIN_SCK  A1
//#define MCP3204_4W_PIN_MOSI A0
//#define MCP3204_4W_PIN_MISO A0

//settings for ADS1015
#define ADS1015_CH_ACC     0     //channels for axes
#define ADS1015_CH_BRAKE   1
#define ADS1015_CH_CLUTCH  2

//---------------------------Smoothing-----------------------------------
/*
 * Smoothing is performed with moving average filter.
 * Level means filter window size as power of 2.
 * 2 means averaging 4 values, 3 - 8 values and so on.
 */
//Smoothing for wheel axis. 
#define MA_LEVEL_WHEEL_POSITION       2
#define MA_LEVEL_WHEEL_VELOCITY       2
#define MA_LEVEL_WHEEL_ACCELERATION   3

//Level of smoothing for analog axes. 
#define MA_LEVEL_AXIS_ACC     4
#define MA_LEVEL_AXIS_BRAKE   4
#define MA_LEVEL_AXIS_CLUTCH  4
#define MA_LEVEL_AXIS_AUX1    0
#define MA_LEVEL_AXIS_AUX2    0
#define MA_LEVEL_AXIS_AUX3    0
#define MA_LEVEL_AXIS_AUX4    0

//----------------------------Buttons-------------------------------------
//different ways of connecting buttons. Choose only one!
#define BUTTONS_TYPE BT_74HC165       //Use 74HC165 shift registers
//#define BUTTONS_TYPE BT_MCP23017    //Use MCP23017 I2C port expanders
//#define BUTTONS_TYPE BT_CD4021B     //Use CD4021B shift registers
//#define BUTTONS_TYPE BT_PCF857x     //Use PCF857x I2C port expanders
//#define BUTTONS_TYPE BT_NONE          //No buttons


//settings for 74HC165
//factory wheel: the HC03 on the wheel board exposes a native 165 interface,
//see the DISPLAY_NJU3718 block below (SCK via shared display clock, DATA
//from HC03 leg 11, PL to HC03 leg 13). DATA1/DATA2 defaults below apply to
//standalone boards only; with DISPLAY_NJU3718 they are redefined/removed.
#define HC165_PIN_SCK     7          //standalone boards only
#define HC165_PIN_DATA1   14         //standalone boards only
#define HC165_PIN_DATA2   16         //standalone boards only
#define HC165_PIN_PL      15         //pin for PL (comment this line if using RC to omit PL line)

//settings for CD4021
#define CD4021_PIN_SCK     15
#define CD4021_PIN_DATA1   2          //pin for DATA#1
#define CD4021_PIN_DATA2   7          //pin for DATA#2
#define CD4021_PIN_PL      3          //pin for PL (comment this line if using RC to omit PL line)

//settings for MCP23017
#define MCP23017_ADDR1  0x20
#define MCP23017_ADDR2  0x21

//settings for PCF857x
#define PCF857x_L1_TYPE   PCF8575
#define PCF857x_L1_ADDR1  0x20
#define PCF857x_L1_ADDR2  0x21

#define PCF857x_L2_TYPE   PCF8574
#define PCF857x_L2_ADDR1  0x22
#define PCF857x_L2_ADDR2  0x23


//analog pin buttons
//#define APB
#define APB_PIN        A11
#define APB_BTN_COUNT  2
#define APB_VALUES     32,96
#define APB_TOLERANCE  10
#define APB_BTNS       25,26

//buttons directly connected to pins 
//#define DPB        //Enable
#define DPB_PINS       3,4
#define DPB_1ST_BTN    1

//button matrix
//#define BM            //enable
#define BM_COL_PINS   2,3,4
#define BM_ROW_PINS   5,6,7
#define BM_1ST_BTN    1


//analog H-shifter
//#define ASHIFTER
#define ASHIFTER_PINX     A4
#define ASHIFTER_PINY     A5
#define ASHIFTER_POS      8   //6 or 8 positions
#define ASHIFTER_Y1       50 
#define ASHIFTER_Y2       200
#define ASHIFTER_X1       64  
#define ASHIFTER_X2       128  
#define ASHIFTER_X3       192  
#define ASHIFTER_1ST_BTN  25

//Hat switch
//#define HATSWITCH
#define HAT_BTN_UP     13
#define HAT_BTN_DOWN   15
#define HAT_BTN_LEFT   14
#define HAT_BTN_RIGHT  16
#define HAT_CLR_BTNS   //clear buttons state

//----------------------------Displays-----------------------------------
//Seven seven-segment digits of the factory wheel behind one NJU3718
//20-bit serial-to-parallel converter, MULTIPLEXED: identical segments of
//all digits share 8 outputs (P1..P8), the digits sit in two rows and are
//enabled one at a time through transistor switches on other outputs.
//Row 1: three single digits, panel labels 11,12,13.
//Row 2: two double digits, panel labels 21,22,23,24.
//Details and runtime probing: see display.h.
#define DISPLAY_NJU3718

#define DISP_PIN_CLK   5    //shared clock wire: HC03:9 (gate3 in) -> CLK of NJU + both 165s
#define DISP_PIN_STB   6    //to STB (NJU 17) via ribbon contact 6
//#define DISP_PIN_CLR  8   //to CLR; CLR is at VCC on the wheel board - do not wire

//factory wheel (wiring map v7): the HC03 chip on the wheel board exposes
//a native 74HC165 interface AND the display DATA on the same line
//  DATA  = HC03 leg 11 (gate4 4Y, OPEN-DRAIN output) = NJU3718:15 = ribbon
//          "DATA1" = HC165_PIN_DATA1: the SAME wire and pin read buttons
//          and write display frames (replaces DISP_PIN_DATA entirely)
//  SCK   -> HC03 leg 9 (gate3 input; 3B=VCC => inverter; 3Y(8) drives the
//          shared CLK of the NJU and all three 165s; DISP_PIN_CLK is
//          that wire)
//  PL    -> HC03 leg 13 (gate4 4B input AND SH/LD of both 165s; the PIC
//          RA5 wire, PIC removed; low = load buttons, high = shift)
//gate4: 12(4A)=QH1 (165 #1 leg 9), 13(4B)=PL net, 11(4Y)=NOT(4A*4B)
//  scan:  PL=1 -> gate passes NOT(QH1): LOW = pressed (165s idle-loaded,
//         so all-pressed QH1 is 1 only after the previous scan's shift;
//         while PL=0 the gate is OFF, its 4B is 0)
//  frame: PL=0 -> gate output Z -> the Arduino drives the bus; the 165s
//         idle-loaded meanwhile: pressed buttons force their D lines high
//         into the registers, their QH stays 1, the gate stays OFF
//         (4A=1,4B=0 -> Z) -> no bus fight at any button state
//The v7 board cascades three 165s (#3 -> #2 -> #1; 8+8+4 buttons, the
//last four live on the base). The 24 scan clocks shift zeros through
//the NJU shift register, harmless:
//its outputs only update on the STB latch, and display.step() writes a
//full fresh frame right after every readButtons() call.
#ifdef DISPLAY_NJU3718
  #undef HC165_PIN_SCK
  #define HC165_PIN_SCK DISP_PIN_CLK
  #define HC165_CLK_SHARED
  #undef HC165_PIN_DATA1
  #define HC165_PIN_DATA1 21         //Pro Micro pin wired to HC03 leg 11 (20=A2 is taken by pedals)
  #undef HC165_PIN_DATA2             //the cascade is serial: one data line for any
                                     //chain length, the chain size is below
  #define HC165_BTN_CHAIN 3          //three 165s, 24 bits read in scan (bits 16-23 = #3)
  // #3 carries the four factory paddles on QE..QH (legs 11..14): scanned
  // QH first, so they land on word bits 20..23 = report buttons 21..24.
  // Its QA..QD (legs 3..6) are unwired and float: clear them after each
  // scan so they can never fake a button press.
  #define HC165_BTN_UNUSED 0x000F0000u
  #undef DISP_PIN_DATA               //there is NO separate DATA wire on the factory wheel:
  #define DISP_PIN_DATA HC165_PIN_DATA1 //display DATA shares the button data bus (v7 map)
  #ifndef HC165_PIN_PL
    #error "config.h: factory wheel buttons need HC165_PIN_PL wired to HC03 leg 13"
  #endif

  #ifdef BENCH_WIRING
    //bench: same pins as the test sketches - shared CLK=15, DATA=2,
    //PL=3, STB stays 6. Buttons sit directly on 165 outputs:
    //pressed = QH HIGH (HC165_BTN_ACTIVE_HIGH flips the scan condition),
    //the whole 24-bit chain is wired so no unwired-input mask.
    #undef DISP_PIN_CLK
    #define DISP_PIN_CLK 15          //HC165_PIN_SCK follows it (shared wire)
    #undef HC165_PIN_DATA1
    #define HC165_PIN_DATA1 2
    #undef HC165_PIN_PL
    #define HC165_PIN_PL 3
    #undef HC165_BTN_UNUSED
    #define HC165_BTN_UNUSED 0x00000000u
    #define HC165_BTN_ACTIVE_HIGH
    //AS5600 clears 2/3:
    #undef I2C_PIN_SDA
    #define I2C_PIN_SDA 4
    #undef I2C_PIN_SCL
    #define I2C_PIN_SCL 5
  #endif
#endif

//chip bit (0..19, position in the 20-bit word, MSB-first) for each
//segment a,b,c,d,e,f,g,dp. From the factory test script comment bit i
//drives chip output P(i+1), and segments a..dp are listed as the first
//eight frame bits => P1..P8, i.e. bits 0..7 (verify with `dispprobe`)
#define DISP_SEG_BITS    {0, 1, 2, 3, 4, 5, 6, 7}
//chip bits enabling digits 1..7 in panel reading order:
// 1..3 = row 1 single digits (labels 11,12,13), 4..7 = row 2 (21,22,23,24).
//From the test.ino comment: label "11"=P12=bit 11, "12"=P11=bit 10,
//"13"=P9=bit 8, "21"=P16=bit 15, "22"=P15=bit 14, "23"=P14=bit 13,
//"24"=P13=bit 12. Confirm each with `dispprobe <bit>`, fix the order
//with `dispdigit <1..7> <bit>`, then keep the result here:
#define DISP_DIGIT_BITS  {11, 10, 8, 15, 14, 13, 12}

#ifdef BENCH_WIRING
  //bench displays, verified empirically by displaytest/btndisp ("9." from
  //myarr): segments a..dp are word bits 19..12 (outputs P20..P13, MSB end),
  //digit commons: "11"=bit8, "12"=bit9, "13"=bit11, "21"=bit4, "22"=bit5,
  //"23"=bit6, "24"=bit7, and they turn ON with a HIGH output (myarr keeps
  //all of them 1 and every display is lit at once).
  #undef DISP_SEG_BITS
  #define DISP_SEG_BITS    {19, 18, 17, 16, 15, 14, 13, 12}
  #undef DISP_DIGIT_BITS
  #define DISP_DIGIT_BITS  {8, 9, 11, 4, 5, 6, 7}
  #define DISP_DIGIT_ACTIVE_HIGH
#endif

//uncomment if the digit switches turn on with a HIGH chip output
//(source followers); default is active-LOW like the segments
//#define DISP_DIGIT_ACTIVE_HIGH

//content update period in ms. Digit multiplexing runs on every main loop
//pass; this only sets how often the displayed VALUE changes
#define DISP_UPDATE_PERIOD 50

//what to show by default:
//0-off, 1-wheel angle (deg), 2-FFB force (raw), 3-wheel velocity (raw),
//4-wheel acceleration (raw), 5/6/7-accel/brake/clutch (%), 8-loops per second
//(changeable on the fly with `dispmap` command)
#define DISP_SRC_DEFAULT 1

//----------------------------FFB settings-------------------------------
//L298N: ENA and ENB tied together and wired here. The pin goes 1 while
//FFB is on and 0 otherwise, so a disabled FFB fully de-energizes the H-bridge.
#define MOTOR_ENABLE_PIN      8

//default FFB PWM bitdepth
#define DEFAULT_FFB_BITDEPTH  9   //15.6 KHz

//Effect parameters
#define DEFAULT_MAX_VELOCITY        500
#define DEFAULT_MAX_ACCELERATION    500

#define DEFAULT_ENDSTOP_OFFSET         0        //force level endstop effect will start from (0-16383). Increasing will make endstop harder.
#define DEFAULT_ENDSTOP_WIDTH          1024     //length of excess position where endstop effect will rise to maximum level. Decreasing makes endstop harder.

//Auto find center
//#define AFC_ON                                //Uncomment to enable autofind center at start. Requires presence of mechanical limiters (see description)
#define AFC_FORCE     9000                      //Force [0...16383] to exert when finding center. 
#define AFC_PERIOD    50                        //Position check period in milliseconds
#define AFC_TRESHOLD  10                        //Minimum position change to detect movement
//#define AFC_NORANGE                           //Uncomment to disable range setting
#define AFC_RANGE_FIX 1                         //range will be decreased by this value (in degrees), to prevent wheel kicking on limiters.
#define AFC_BUTTON    0                         //Button # to start (1-32, 0 if not needed)
#define AFC_TIMEOUT   60000                     //give up auto-find-center after this many milliseconds
//#define AFC_DEBUG                             //print position/distance during auto-find-center (costs ~350 bytes flash)
//#define DEBUG_TIMING                          //compile in the mainLoop timing instrumentation, 'timing' serial command shows per-stage times (costs ~500 bytes flash)

//---------------------------Sanity checks-------------------------------
/*
 * Compile-time pin conflict detection.
 * Builds bitmasks of the pins used by the *selected* configuration and
 * fails compilation if one pin is used by two incompatible parts of it.
 * Intentionally shared pins (I2C bus lines, hardware SPI lines, MCP3204
 * 4-wire MOSI/MISO on a single pin) are grouped, so sharing within a
 * group is allowed.
 */
namespace cfgcheck {
  constexpr uint32_t cfgBit(int pin) { return (pin >= 0 && pin < 32) ? (1UL << pin) : 0u; }
  constexpr int popcount(uint32_t v) { return v ? ((int)(v & 1u) + popcount(v >> 1)) : 0; }
  constexpr uint32_t listMask(const uint8_t* l, uint8_t n) { return n ? (listMask(l + 1, n - 1) | cfgBit(*l)) : 0u; }
  constexpr bool hasBit(const uint8_t* l, uint8_t n, uint8_t v) { return n ? ((*l == v) || hasBit(l + 1, n - 1, v)) : false; }
  constexpr bool dupIn(const uint8_t* l, uint8_t n) { return (n < 2) ? false : ((hasBit(l + 1, n - 1, *l)) || dupIn(l + 1, n - 1)); }

  #ifdef DISPLAY_NJU3718
  //display wiring tables, mirrored here so the compiler can check them
  static constexpr uint8_t dispSegBits[] = DISP_SEG_BITS;
  static constexpr uint8_t dispDigBits[] = DISP_DIGIT_BITS;
  #endif

  // pins reserved by the board / FFB driver
  constexpr uint32_t motorPins = cfgBit(9) | cfgBit(10) // Timer1 OC1A/OC1B -> BTS7960 L_PWM/R_PWM
    #ifdef MOTOR_ENABLE_PIN
      | cfgBit(MOTOR_ENABLE_PIN)
    #endif
    ;

  #if (STEER_TYPE == ST_TLE5010) || (STEER_TYPE == ST_MLX90316) || (PEDALS_TYPE == PT_MCP3204_SPI)
    constexpr uint32_t spiPins = cfgBit(14) | cfgBit(15) | cfgBit(16); // hardware SPI MISO/SCK/MOSI
  #else
    constexpr uint32_t spiPins = 0u;
  #endif

  #if STEER_TYPE == ST_TLE5010
    constexpr uint32_t tleClockPins = cfgBit(5); // 4 MHz clock output for TLE5010
  #else
    constexpr uint32_t tleClockPins = 0u;
  #endif

  #if (STEER_TYPE == ST_AS5600) || (PEDALS_TYPE == PT_ADS1015) || (PEDALS_TYPE == PT_ADS7828) || (BUTTONS_TYPE == BT_MCP23017) || (BUTTONS_TYPE == BT_PCF857x)
    constexpr uint32_t i2cPins = cfgBit(I2C_PIN_SDA) | cfgBit(I2C_PIN_SCL);
  #else
    constexpr uint32_t i2cPins = 0u;
  #endif

  #if STEER_TYPE == ST_ENCODER
    constexpr uint32_t steerPins = cfgBit(ENCODER_PIN1) | cfgBit(ENCODER_PIN2);
  #elif STEER_TYPE == ST_TLE5010
    constexpr uint32_t steerPins = cfgBit(TLE5010_PIN_CS);
  #elif STEER_TYPE == ST_MLX90316
    constexpr uint32_t steerPins = cfgBit(MLX90316_PIN_CS);
  #else // ST_AS5600 uses shared I2C pins
    constexpr uint32_t steerPins = 0u;
  #endif

  #if PEDALS_TYPE == PT_INTERNAL
    constexpr uint32_t pedalsPins = cfgBit(PIN_ACC) | cfgBit(PIN_BRAKE) | cfgBit(PIN_CLUTCH);
  #elif PEDALS_TYPE == PT_HC164
    constexpr uint32_t pedalsPins = cfgBit(MP_HC164_PIN_ADATA) | cfgBit(MP_HC164_PIN_SCK);
  #elif PEDALS_TYPE == PT_MCP3204_4W
    // MOSI and MISO may intentionally share one pin (4-wire variants v2/v3)
    constexpr uint32_t pedalsPins = cfgBit(MCP3204_4W_PIN_SCK) | cfgBit(MCP3204_4W_PIN_MOSI)
      | (MCP3204_4W_PIN_MISO == MCP3204_4W_PIN_MOSI ? 0u : cfgBit(MCP3204_4W_PIN_MISO));
  #elif PEDALS_TYPE == PT_MCP3204_SPI
    constexpr uint32_t pedalsPins = cfgBit(MCP3204_PIN_CS);
  #else // PT_ADS1015 / PT_ADS7828 use shared I2C pins
    constexpr uint32_t pedalsPins = 0u;
  #endif

  #if BUTTONS_TYPE == BT_74HC165
    constexpr uint32_t buttonsPins =
      #ifdef HC165_CLK_SHARED
        //SCK is the display CLK pin by design (not a conflict), DATA comes
        //from HC03 leg 11, DATA2 does not exist on the factory wheel
        cfgBit(HC165_PIN_DATA1)
      #else
        cfgBit(HC165_PIN_SCK) | cfgBit(HC165_PIN_DATA1) | cfgBit(HC165_PIN_DATA2)
      #endif
      #ifdef HC165_PIN_PL
        | cfgBit(HC165_PIN_PL)
      #endif
      ;
  #elif BUTTONS_TYPE == BT_CD4021B
    constexpr uint32_t buttonsPins = cfgBit(CD4021_PIN_SCK) | cfgBit(CD4021_PIN_DATA1) | cfgBit(CD4021_PIN_DATA2)
      #ifdef CD4021_PIN_PL
        | cfgBit(CD4021_PIN_PL)
      #endif
      ;
  #else // BT_MCP23017 / BT_PCF857x use shared I2C pins, BT_NONE uses none
    constexpr uint32_t buttonsPins = 0u;
  #endif

  #ifdef DISPLAY_NJU3718
    constexpr uint32_t displayPins = cfgBit(DISP_PIN_CLK) | cfgBit(DISP_PIN_STB)
      #ifdef DISP_PIN_CLR
        | cfgBit(DISP_PIN_CLR)
      #endif
      #ifndef HC165_CLK_SHARED
        | cfgBit(DISP_PIN_DATA)  //standalone wiring has its own DATA pin
      #endif
      ;  //with HC165_CLK_SHARED DATA is on the button bus (D21), counted in buttonsPins
  #else
    constexpr uint32_t displayPins = 0u;
  #endif

  constexpr uint32_t auxPins =
    #ifdef PIN_AUX1
      cfgBit(PIN_AUX1) |
    #endif
    #ifdef PIN_AUX2
      cfgBit(PIN_AUX2) |
    #endif
    #ifdef PIN_AUX3
      cfgBit(PIN_AUX3) |
    #endif
    #ifdef PIN_AUX4
      cfgBit(PIN_AUX4) |
    #endif
    0u;

  constexpr uint8_t auxCount = 0
    #ifdef PIN_AUX1
      + 1
    #endif
    #ifdef PIN_AUX2
      + 1
    #endif
    #ifdef PIN_AUX3
      + 1
    #endif
    #ifdef PIN_AUX4
      + 1
    #endif
    ;

  #ifdef DPB
    static constexpr uint8_t dpbList[] = {DPB_PINS};
  #endif
  #ifdef BM
    static constexpr uint8_t bmCols[] = {BM_COL_PINS};
    static constexpr uint8_t bmRows[] = {BM_ROW_PINS};
  #endif

  constexpr uint32_t optPins =
    #ifdef APB
      cfgBit(APB_PIN) |
    #endif
    #ifdef ASHIFTER
      cfgBit(ASHIFTER_PINX) | cfgBit(ASHIFTER_PINY) |
    #endif
    #ifdef DPB
      listMask(dpbList, sizeof(dpbList)) |
    #endif
    #ifdef BM
      listMask(bmCols, sizeof(bmCols)) | listMask(bmRows, sizeof(bmRows)) |
    #endif
    0u;

  constexpr uint32_t reservedPins = motorPins | spiPins | tleClockPins;
}

// pins within one group must be distinct
#if (STEER_TYPE == ST_AS5600) || (PEDALS_TYPE == PT_ADS1015) || (PEDALS_TYPE == PT_ADS7828) || (BUTTONS_TYPE == BT_MCP23017) || (BUTTONS_TYPE == BT_PCF857x)
  static_assert(cfgcheck::popcount(cfgcheck::i2cPins) == 2, "config.h: I2C_PIN_SDA and I2C_PIN_SCL must be different pins");
#endif

#if STEER_TYPE == ST_ENCODER
  static_assert(ENCODER_PIN1 >= 0 && ENCODER_PIN1 <= 3 && ENCODER_PIN2 >= 0 && ENCODER_PIN2 <= 3, "config.h: encoder pins must be hardware interrupt pins (0..3)");
  static_assert(cfgcheck::popcount(cfgcheck::steerPins) == 2, "config.h: ENCODER_PIN1 and ENCODER_PIN2 must be different pins");
#endif

#if BUTTONS_TYPE == BT_74HC165
  #if defined(HC165_CLK_SHARED)
    static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 2, "config.h: factory wheel needs exactly DATA1 (HC03 leg 11) and PL (leg 13) pins (SCK shared with display by design)");
  #elif defined(HC165_PIN_PL)
    static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 4, "config.h: 74HC165 SCK/DATA1/DATA2/PL pins must be distinct");
  #else
    static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 3, "config.h: 74HC165 SCK/DATA1/DATA2 pins must be distinct");
  #endif
#endif

#if BUTTONS_TYPE == BT_CD4021B
  #ifdef CD4021_PIN_PL
    static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 4, "config.h: CD4021 SCK/DATA1/DATA2/PL pins must be distinct");
  #else
    static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 3, "config.h: CD4021 SCK/DATA1/DATA2 pins must be distinct");
  #endif
#endif

#if PEDALS_TYPE == PT_MCP3204_4W
  static_assert(MCP3204_4W_PIN_SCK != MCP3204_4W_PIN_MOSI && MCP3204_4W_PIN_SCK != MCP3204_4W_PIN_MISO, "config.h: MCP3204 4-wire SCK must differ from MOSI/MISO");
#endif

static_assert(cfgcheck::popcount(cfgcheck::auxPins) == cfgcheck::auxCount, "config.h: PIN_AUX1..PIN_AUX4 must be distinct pins");

#ifdef MOTOR_ENABLE_PIN
  static_assert(MOTOR_ENABLE_PIN != 9 && MOTOR_ENABLE_PIN != 10, "config.h: MOTOR_ENABLE_PIN must not be a motor PWM pin (9/10)");
#endif

#ifdef ASHIFTER
  static_assert(ASHIFTER_PINX != ASHIFTER_PINY, "config.h: ASHIFTER_PINX and ASHIFTER_PINY must be different pins");
#endif

#ifdef DPB
  static_assert(cfgcheck::popcount(cfgcheck::listMask(cfgcheck::dpbList, sizeof(cfgcheck::dpbList))) == (int)sizeof(cfgcheck::dpbList), "config.h: DPB_PINS must be distinct");
#endif

#ifdef BM
  static_assert(cfgcheck::popcount(cfgcheck::listMask(cfgcheck::bmCols, sizeof(cfgcheck::bmCols)) | cfgcheck::listMask(cfgcheck::bmRows, sizeof(cfgcheck::bmRows))) == (int)(sizeof(cfgcheck::bmCols) + sizeof(cfgcheck::bmRows)), "config.h: BM_COL_PINS/BM_ROW_PINS must be distinct");
#endif

#ifdef DISPLAY_NJU3718
  #ifdef DISP_PIN_CLR
    static_assert(cfgcheck::popcount(cfgcheck::displayPins) == 4, "config.h: display DATA/CLK/STB/CLR pins must be distinct");
  #elif defined(HC165_CLK_SHARED)
    //factory wheel: DATA lives on the button bus, only CLK/STB are ours
    static_assert(cfgcheck::popcount(cfgcheck::displayPins) == 2, "config.h: display CLK/STB pins must be distinct");
    static_assert(DISP_PIN_DATA == HC165_PIN_DATA1, "config.h: factory wheel display DATA must be the shared button bus pin");
  #else
    static_assert(cfgcheck::popcount(cfgcheck::displayPins) == 3, "config.h: display DATA/CLK/STB pins must be distinct");
  #endif
#endif

// pins of different parts of the configuration must not overlap
static_assert((cfgcheck::i2cPins & cfgcheck::reservedPins) == 0u, "config.h: I2C pins conflict with motor PWM / SPI / TLE5010 clock pins");
static_assert((cfgcheck::steerPins & (cfgcheck::reservedPins | cfgcheck::i2cPins)) == 0u, "config.h: steering sensor pins conflict with motor/SPI/I2C pins");
static_assert((cfgcheck::pedalsPins & (cfgcheck::reservedPins | cfgcheck::i2cPins | cfgcheck::steerPins)) == 0u, "config.h: analog axis (pedals) pins conflict with other configured pins");
static_assert((cfgcheck::buttonsPins & (cfgcheck::reservedPins | cfgcheck::i2cPins | cfgcheck::steerPins | cfgcheck::pedalsPins)) == 0u, "config.h: button pins conflict with other configured pins");
static_assert((cfgcheck::auxPins & (cfgcheck::reservedPins | cfgcheck::i2cPins | cfgcheck::steerPins | cfgcheck::pedalsPins | cfgcheck::buttonsPins)) == 0u, "config.h: AUX axis pins conflict with other configured pins");
static_assert((cfgcheck::optPins & (cfgcheck::reservedPins | cfgcheck::i2cPins | cfgcheck::steerPins | cfgcheck::pedalsPins | cfgcheck::buttonsPins | cfgcheck::auxPins)) == 0u, "config.h: optional feature pins (APB/ASHIFTER/DPB/BM) conflict with other configured pins");
static_assert((cfgcheck::displayPins & (cfgcheck::reservedPins | cfgcheck::i2cPins | cfgcheck::steerPins | cfgcheck::pedalsPins | cfgcheck::buttonsPins | cfgcheck::auxPins)) == 0u, "config.h: display pins conflict with other configured pins");
static_assert((cfgcheck::displayPins & cfgcheck::optPins) == 0u, "config.h: display pins conflict with optional feature pins (APB/ASHIFTER/DPB/BM)");

#ifdef DISPLAY_NJU3718
  //display wiring tables must be usable: no duplicate bit, and a segment bit
  //must never be reused as a digit bit (that would light a segment on every
  //digit or enable a digit together with a segment)
  static_assert(!cfgcheck::dupIn(cfgcheck::dispSegBits, sizeof(cfgcheck::dispSegBits)), "config.h: DISP_SEG_BITS must be distinct");
  static_assert(!cfgcheck::dupIn(cfgcheck::dispDigBits, sizeof(cfgcheck::dispDigBits)), "config.h: DISP_DIGIT_BITS must be distinct");
  static_assert(cfgcheck::popcount(cfgcheck::listMask(cfgcheck::dispSegBits, sizeof(cfgcheck::dispSegBits)) | cfgcheck::listMask(cfgcheck::dispDigBits, sizeof(cfgcheck::dispDigBits))) == (int)(sizeof(cfgcheck::dispSegBits) + sizeof(cfgcheck::dispDigBits)), "config.h: DISP_SEG_BITS and DISP_DIGIT_BITS must not share a chip bit");
  static_assert(sizeof(cfgcheck::dispSegBits) == 8, "config.h: DISP_SEG_BITS needs one entry per segment a..g,dp");
#endif
