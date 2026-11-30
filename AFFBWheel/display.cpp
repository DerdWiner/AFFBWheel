#include "display.h"

#if defined(DISPLAY_NJU3718)

//one digit is latched per slot. DISP_DIGITS slots of DISP_MUX_PERIOD_MS
//make up one full frame, so every digit is refreshed
//1000/(DISP_MUX_PERIOD_MS*DISP_DIGITS) times a second (~140 Hz at 1 ms) and
//the refresh rate no longer depends on how fast the main loop runs.
#ifndef DISP_MUX_PERIOD_MS
#define DISP_MUX_PERIOD_MS 1
#endif

//segment patterns: bit0=a, bit1=b, bit2=c, bit3=d, bit4=e, bit5=f, bit6=g, bit7=dp
static uint8_t charPattern(char c)
{
  switch (c)
  {
    case '0': return 0b00111111;
    case '1': return 0b00000110;
    case '2': return 0b01011011;
    case '3': return 0b01001111;
    case '4': return 0b01100110;
    case '5': return 0b01101101;
    case '6': return 0b01111101;
    case '7': return 0b00000111;
    case '8': return 0b01111111;
    case '9': return 0b01101111;
    case '-': return 0b01000000;
    default:  return 0; //space and unsupported characters: blank
    //letters were dropped to save flash: renderNumber emits digits and '-'
    //only, and hardware mapping discovery uses `dispprobe`, not letters
  }
}

void Display::begin()
{
  #ifdef HC165_CLK_SHARED
    //shared bus (D21 = HC03 leg 11): release it high via pull-up,
    //shiftWord() takes OUTPUT only during frames.
    //plain pinMode: pinModeFast(P,INPUT_PULLUP) leaves the pin as OUTPUT
    digitalWriteFast(DISP_PIN_DATA, 1);
    pinMode(DISP_PIN_DATA, INPUT_PULLUP);
  #else
    pinModeFast(DISP_PIN_DATA, OUTPUT);
    digitalWriteFast(DISP_PIN_DATA, 0);
  #endif
  pinModeFast(DISP_PIN_CLK, OUTPUT);
  pinModeFast(DISP_PIN_STB, OUTPUT);
  digitalWriteFast(DISP_PIN_CLK, 0);
  digitalWriteFast(DISP_PIN_STB, 1);

  #ifdef DISP_PIN_CLR
    pinModeFast(DISP_PIN_CLR, OUTPUT);
    digitalWriteFast(DISP_PIN_CLR, 0); //reset all latches
    delay(1);
    digitalWriteFast(DISP_PIN_CLR, 1);
  #endif

  for (uint8_t i=0;i<DISP_DIGITS;i++)
    digits[i]=0;

  refresh(); //latch the "everything off" word
}

void Display::step(AxisWheel* axis, Axis** analogAxes, int16_t force)
{
  loopCounter++;

  //content: recompute at most once per DISP_UPDATE_PERIOD
  uint32_t t=millis();
  uint32_t dt=t-prevTime;
  if (dt>=DISP_UPDATE_PERIOD)
  {
    if (dt>=1000)
    {
      loopsPerSec=(uint32_t)((loopCounter*1000u)/dt);
      loopCounter=0;
    }
    if (!manual)
      render(axis, analogAxes, force);
    prevTime=t;
  }

  //multiplexing: one digit per slot. The old code latched a digit on every
  //main loop pass, which shifted the same 20-bit frame hundreds of times per
  //second and stole time from the FFB loop for no visible gain.
  if ((uint32_t)(t-slotTime) >= DISP_MUX_PERIOD_MS)
  {
    refresh();
    mux++;
    if (mux>=DISP_DIGITS)
      mux=0;
    slotTime=t;
  }
}

void Display::render(AxisWheel* axis, Axis** analogAxes, int16_t force)
{
  switch (source)
  {
    case DISP_SRC_ANGLE:
      renderNumber(((int32_t)axis->value * axis->range) / 65534);
      break;
    case DISP_SRC_FORCE:
      renderNumber(force);
      break;
    case DISP_SRC_VELOCITY:
      renderNumber(axis->velocity);
      break;
    case DISP_SRC_ACCEL:
      renderNumber(axis->acceleration);
      break;
    case DISP_SRC_ACC: //analogAxes indices: see AXIS_* in wheel.h
    case DISP_SRC_BRAKE:
    case DISP_SRC_CLUTCH:
      renderNumber(((int32_t)analogAxes[source-DISP_SRC_ACC]->value * 100) / 65534 + 50);
      break;
    case DISP_SRC_LOOPS:
      renderNumber((int32_t)loopsPerSec);
      break;
    default: //DISP_SRC_OFF
      for (uint8_t i=0;i<DISP_DIGITS;i++)
        digits[i]=0;
  }
}

//right-aligned signed integer across all 7 positions (row 1 catches the
//high digits of long values), leading zeros blank, [-999999..9999999]
void Display::renderNumber(int32_t value)
{
  bool neg=value<0;
  uint32_t a;
  if (neg)
    a=(value<-999999)?999999:(uint32_t)(-value);
  else
    a=(value>9999999)?9999999:(uint32_t)value;

  char buf[DISP_DIGITS];
  for (uint8_t i=0;i<DISP_DIGITS;i++)
    buf[i]=' ';
  int i=DISP_DIGITS-1;
  if (a==0)
    buf[i]='0';
  while (a)
  {
    buf[i]=char('0'+(a%10));
    i--;
    a/=10;
  }
  if (neg && i>=0)
    buf[i]='-';

  for (i=0;i<DISP_DIGITS;i++)
    digits[i]=charPattern(buf[i]);
}

void Display::setNumber(int32_t value)
{
  renderNumber(value);
  manual=true;
}

void Display::setDigit(uint8_t digit, char c)
{
  if ((digit>=1)&&(digit<=DISP_DIGITS))
  {
    digits[digit-1]=charPattern(c);
    manual=true;
  }
}

void Display::setSource(uint8_t src)
{
  if (src<=DISP_SRC_LOOPS)
  {
    source=src;
    manual=false;
  }
}

bool Display::probe(uint8_t bit)
{
  if (bit<20)
  {
    probeBit=(int8_t)bit;
    return true;
  }
  return false;
}

bool Display::setSegBit(uint8_t seg, uint8_t bit)
{
  if ((seg<8)&&(bit<20))
  {
    segBit[seg]=bit;
    return true;
  }
  return false;
}

bool Display::setDigitBit(uint8_t digit, uint8_t bit)
{
  if ((digit>=1)&&(digit<=DISP_DIGITS)&&(bit<20))
  {
    digBit[digit-1]=bit;
    return true;
  }
  return false;
}

void Display::refresh()
{
  //which outputs must be ACTIVE (lit) right now, and which of the used
  //outputs are active-HIGH instead of the default active-LOW
  uint32_t used=0, active=0, highActive=0;

  if (probeBit>=0)
  {
    active=1UL<<probeBit;
    used=active;
  }
  else
  {
    uint8_t pat=digits[mux];
    for (uint8_t s=0;s<8;s++)
    {
      used |= 1UL<<segBit[s];
      if (pat&(1UL<<s))
        active |= 1UL<<segBit[s];
    }
    for (uint8_t d=0;d<DISP_DIGITS;d++)
    {
      used |= 1UL<<digBit[d];
      #ifdef DISP_DIGIT_ACTIVE_HIGH
        highActive |= 1UL<<digBit[d];
      #endif
    }
    active |= 1UL<<digBit[mux]; //the multiplexer selects this digit
  }

  //every used output: active-normal -> LOW, inactive-normal -> HIGH,
  //active-high: HIGH when active, LOW when inactive
  uint32_t high = used & ~(active ^ highActive);
  shiftWord(high);
}

void Display::shiftWord(uint32_t highBits)
{
  // datasheet protocol: clock everything with STB=HIGH - then the clocks
  // only load the shift register and the outputs stay untouched. One short
  // LOW pulse at the end does the update: HIGH->LOW transfers register to
  // the latch, LOW->HIGH freezes it. No clock edges inside the strobe
  // window, so the tSSTB/tCLK-STB 30ns spec is met by microseconds.
  // (The old order - STB LOW during the whole shift - let the outputs
  // follow the register for ~30us per frame and briefly showed whatever
  // the previous scan had shifted in.)

  #ifdef HC165_CLK_SHARED
    //factory wheel: display DATA shares the button data bus (D21, HC03
    //leg 11). PL is LOW at this point (set by readButtons), gate4 is
    //released, so we can drive the bus; take over the pin as OUTPUT
    digitalWriteFast(DISP_PIN_DATA, 1);      //high = all outputs inactive
    pinModeFast(DISP_PIN_DATA, OUTPUT);
  #endif

  //20 bits, MSB first (bit 19 leaves first and ends up at the farthest
  //output P20, bit 0 stays at P1). The v7 factory chain is inverted (line
  //LOW -> lit), keep that convention there. The bench is NOT inverted:
  //displaytest/btndisp proved line LOW = segment/common ON, so the bench
  //writes the word straight out - otherwise blanks light up as "8." and
  //'1' renders as "E." (every inactive segment becomes lit).
  //plain digitalWrite() for the data bit: digitalWriteFast needs a
  //compile-time constant value, the CLK pause dominates anyway
  for (int8_t i=19;i>=0;i--)
  {
    #ifdef BENCH_WIRING
      digitalWrite(DISP_PIN_DATA, (highBits>>i)&1UL);
    #else
      digitalWrite(DISP_PIN_DATA, !((highBits>>i)&1UL));
    #endif
    digitalWriteFast(DISP_PIN_CLK, 1);
    delayMicroseconds(1);
    digitalWriteFast(DISP_PIN_CLK, 0);
  }

  digitalWriteFast(DISP_PIN_STB, 0); //register -> latch
  delayMicroseconds(2);
  digitalWriteFast(DISP_PIN_STB, 1); //freeze outputs on the new word

  #ifdef HC165_CLK_SHARED
    //release the bus for the next button scan (pull-up keeps it high)
    //plain pinMode: pinModeFast(P,INPUT_PULLUP) leaves the pin as OUTPUT
    digitalWriteFast(DISP_PIN_DATA, 1);
    pinMode(DISP_PIN_DATA, INPUT_PULLUP);
  #endif
}

#endif
