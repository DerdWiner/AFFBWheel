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
//factory wheel: two 165s cascaded QH(2nd)->SER(1st). There is NO separate
//button data wire in the six-wire harness: button bits come back on the PL
//net through factory 74HC03 gate4 (PL = NOT(display DATA AND QH1)). With
//display DATA released high, the net is simply NOT(QH1): HC165_PL_READ mode
//below reads them there. DATA1/DATA2 pins do not exist on the factory wheel.
//the 165 clock is shared with the NJU display clock (both on the factory
//74HC03 gate3 output): with DISPLAY_NJU3718 on, HC165_PIN_SCK is redefined
//below to DISP_PIN_CLK, button reads are clocked together with the display.
#define HC165_PIN_SCK     7          //standalone boards only
#define HC165_PIN_DATA1   14         //standalone boards only (factory wheel has none)
#define HC165_PIN_DATA2   16         //standalone boards only (factory wheel has none)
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

#define DISP_PIN_DATA  4    //to DATA of the chip (NJU pin 15; also gate4 4A net)
#define DISP_PIN_CLK   5    //to CLK (via the factory 74HC03 inverter, gate3 input)
#define DISP_PIN_STB   6    //to STB
//#define DISP_PIN_CLR  8   //to CLR; uncomment only if CLR is actually wired

#ifdef DISPLAY_NJU3718
  //factory wheel: only six wires come from the housing - VCC, GND and
  //DATA, CLK, STB, PL. There is no button-data wire at all: the 165 bits
  //come back on the PL net via factory 74HC03 gate4, PL = NOT(DATA AND QH1).
  //Releasing display DATA high makes that net NOT(QH1), so a button read is:
  //DATA released (input, the board's ~5k pull-up holds it high), PL pin
  //driven low for a moment to parallel-load both 165s, PL pin back to input
  //(the net floats high via gate4's off state plus pull-up; add an external
  //4.7-10k to 5V at our side if the board turns out to have none on that
  //net), 16 clocks on the shared CLK while reading PL, then PL driven low
  //again to load the next frame. Those 16 clocks also clock zeros through
  //the NJU shift register, which is harmless: its outputs only update on
  //the STB latch at the end of the display's own 20-bit frame, refreshed
  //right after every readButtons() call.
  #undef HC165_PIN_SCK
  #define HC165_PIN_SCK DISP_PIN_CLK
  #define HC165_CLK_SHARED
  #ifndef HC165_PIN_PL
    #error "config.h: factory wheel buttons need HC165_PIN_PL wired to the PL net"
  #endif
  #undef HC165_PIN_DATA1
  #undef HC165_PIN_DATA2
  #define HC165_PL_READ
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
      #ifdef HC165_PL_READ
        0u //SCK is the display CLK pin by design; DATA comes on the PL net
      #elif defined(HC165_CLK_SHARED)
        cfgBit(HC165_PIN_DATA1) | cfgBit(HC165_PIN_DATA2)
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
    constexpr uint32_t displayPins = cfgBit(DISP_PIN_DATA) | cfgBit(DISP_PIN_CLK) | cfgBit(DISP_PIN_STB)
      #ifdef DISP_PIN_CLR
        | cfgBit(DISP_PIN_CLR)
      #endif
      ;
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
  #ifdef HC165_PL_READ
    static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 1, "config.h: factory PL-read needs exactly the PL pin (SCK shared with display by design)");
  #elif defined(HC165_PIN_PL)
    #ifdef HC165_CLK_SHARED
      static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 3, "config.h: 74HC165 DATA1/DATA2/PL pins must be distinct (SCK shared with display)");
    #else
      static_assert(cfgcheck::popcount(cfgcheck::buttonsPins) == 4, "config.h: 74HC165 SCK/DATA1/DATA2/PL pins must be distinct");
    #endif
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
