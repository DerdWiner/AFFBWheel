#pragma once
#include <Arduino.h>
#include "config.h"
#include "axis.h"

#if defined(DISPLAY_NJU3718)

#include <digitalWriteFast.h>

/*
 * Five seven-segment displays of the factory wheel behind one NJU3718
 * 20-bit serial-to-parallel converter, MULTIPLEXED: all identical
 * segments of the five digits are tied together on 8 chip outputs
 * (a,b,c,d,e,f,g,dp) and the digits themselves are enabled one at a
 * time through 5 more outputs (transistor switches). The main loop
 * cycles through the digits: each step() call latches the word for the
 * next digit, so a digit dwells for one main loop period. At a typical
 * 0.5..2 ms loop time the full frame refreshes at 100..400 Hz - no
 * visible flicker. The displayed VALUE is recomputed only every
 * DISP_UPDATE_PERIOD ms.
 *
 * Timing convention from the working factory test script (test.ino):
 *   DATA is written inverted: line LOW -> chip output HIGH; the masks
 *   below are in "chip output" terms
 *   segment on = chip output LOW (chip sinks the segment current)
 *   digit on   = chip output LOW by default (high-side switches);
 *                uncomment DISP_DIGIT_ACTIVE_HIGH in config.h if the
 *                switches source current instead
 *   STB is held LOW while shifting and raised at the end: the output
 *   latches update on the RISING edge
 *   one bit per clock, MSB first (bit 19 of the word goes out first),
 *   data set up before the CLK rising edge
 *
 * Which chip bit drives which segment/digit is configured in config.h
 * (DISP_SEG_BITS / DISP_DIGIT_BITS) and can be probed and remapped at
 * runtime without reflashing:
 *   dispprobe <0..19>   - hold that single chip output "active" (lit):
 *                         find out on the panel what it drives
 *   dispprobe off       - leave probe mode
 *   dispseg <0..7> <b>  - map segment 0=a,1=b,..,6=g,7=dp to chip bit b
 *   dispdigit <1..5> <b>- map digit 1 (leftmost)..5 (rightmost) to bit b
 * Remapping is kept in RAM; move the found values into config.h.
 *
 * Each segment needs a current limiting resistor (220..470 ohm).
 */

//display sources for DISP_SRC_DEFAULT / `dispmap` command
#define DISP_SRC_OFF      0
#define DISP_SRC_ANGLE    1 //wheel angle, degrees
#define DISP_SRC_FORCE    2 //FFB force, raw [-16383..16383]
#define DISP_SRC_VELOCITY 3 //wheel velocity, raw
#define DISP_SRC_ACCEL    4 //wheel acceleration, raw
#define DISP_SRC_ACC      5 //accelerator pedal, %
#define DISP_SRC_BRAKE    6 //brake pedal, %
#define DISP_SRC_CLUTCH   7 //clutch pedal, %
#define DISP_SRC_LOOPS    8 //main loops per second

//fallbacks if config.h predates the multiplexed driver
#ifndef DISP_SEG_BITS
#define DISP_SEG_BITS    {0, 1, 2, 3, 4, 5, 6, 7}
#endif
#ifndef DISP_DIGIT_BITS
#define DISP_DIGIT_BITS  {12, 13, 14, 15, 8}
#endif

class Display
{
  public:
    void begin();
    //call from the main loop: latches the next digit on every call,
    //recomputes the content at most once per DISP_UPDATE_PERIOD ms
    void step(AxisWheel* axis, Axis** analogAxes, int16_t force);
    void setNumber(int32_t value);        //manual mode
    void setDigit(uint8_t digit, char c); //manual mode, digit 1..5 (left to right)
    void setSource(uint8_t src);          //back to automatic mode
    uint8_t getSource() const { return source; }

    //output remapping / probing (see the comment at the top)
    bool probe(uint8_t bit);        //hold one chip output active
    void probeOff() { probeBit=-1; }
    bool setSegBit(uint8_t seg, uint8_t bit);
    bool setDigitBit(uint8_t digit, uint8_t bit);

  private:
    void render(AxisWheel* axis, Axis** analogAxes, int16_t force);
    void renderNumber(int32_t value);
    void refresh();                    //latch the word for digit mux
    void shiftWord(uint32_t highBits); //set bits -> chip outputs HIGH

    uint8_t digits[5]; //segment patterns: bit0=a ... bit6=g, bit7=dp
    uint8_t segBit[8] = DISP_SEG_BITS;  //chip bit index per segment a..g,dp
    uint8_t digBit[5] = DISP_DIGIT_BITS;//chip bit index per digit, left to right
    int8_t probeBit=-1; //>=0: single-output probe mode
    uint8_t mux=0;      //digit currently driven
    uint8_t source=DISP_SRC_DEFAULT;
    bool manual=false; //last command was an explicit number/digit
    uint32_t prevTime=0;
    uint32_t loopCounter=0;
    uint32_t loopsPerSec=0;
};

#endif
