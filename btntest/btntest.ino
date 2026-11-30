// btntest.ino - buttons only: three 74HC165, ORIGINAL vsulako/AFFBWheel pins
// Prints one 0/1 line per button-state change to the serial console
// (1 = pressed, 0 = released). No display, no HID, no motor - scan + print.
//
// Pins = upstream config.h defaults (github.com/vsulako/AFFBWheel, master):
//   SCK   = 15
//   PL    = 3
//   DATA1 = 2
//   DATA2 = 7
//
// Original topology: TWO independent data lines, 16 clocks each
// (a line carries a chain of up to two 165s). For three chips here:
//   DATA1 <- QH of #1 ; QH of #2 -> DS (pin 10) of #1   => 16 bits: #1 then #2
//   DATA2 <- QH of #3 ; tie  DS (pin 10) of #3 to GND   => 8 bits + 8 zeros
// If your wiring puts a different number of chips per line, adjust CHAIN1/
// CHAIN2 below (max 2 each, the stock scan always clocks 16).
//
// Scan protocol copied from the stock scan: PL high -> 16x (read DATA1,
// read DATA2, pulse SCK high->low) -> PL low (165s stay loaded).
// DATA line LOW = pressed, exactly as the stock code expects.
//
// Print order per chip: QH QG QF QE QD QC QB QA (165 pins 14,13,12,11,6,5,4,3);
// the chip closest to its DATA pin prints first.

#include <digitalWriteFast.h>   // same fast pin access as the main firmware

#define PIN_SCK   15
#define PIN_PL    3
#define PIN_DATA1 2
#define PIN_DATA2 7

#define CHAIN1    2          // 165s on DATA1 (#1 closest to the pin, then #2)
#define CHAIN2    1          // 165s on DATA2 (#3)
#define CLOCKS    16         // stock scan: 16 clocks on both lines

// chain word of one line: the first shifted bit ends up at bit 15
static uint32_t readLine(uint8_t pin, uint32_t acc)
{
  acc <<= 1;
  if (!digitalReadFast(pin))   // LOW = pressed
    acc |= 1;
  return acc;
}

// 32-bit word: bits 31..16 = DATA1 chain, bits 15..0 = DATA2 chain
// (first bit shifted out of a line = its highest bit)
static uint32_t readChain()
{
  uint32_t a = 0, b = 0;

  digitalWriteFast(PIN_PL, HIGH);   // shift mode

  for (uint8_t clk = 0; clk < CLOCKS; clk++)
  {
    a = readLine(PIN_DATA1, a);
    b = readLine(PIN_DATA2, b);
    digitalWriteFast(PIN_SCK, HIGH);
    digitalWriteFast(PIN_SCK, LOW);
  }

  digitalWriteFast(PIN_PL, LOW);    // idle: keep the buttons loaded
  return (a << 16) | b;
}

static void printState(uint32_t v)
{
  // QH bit of chips #1,#2 sits at 31,23 (DATA1 chain); #3 at 15 (DATA2)
  const uint8_t qh[3] = {31, 23, 15};
  for (int chip = 0; chip < CHAIN1 + CHAIN2; chip++)
  {
    if (chip)
      Serial.print(chip == CHAIN1 ? "  |  " : "  "); // '|' between the two DATA lines
    Serial.print('#');
    Serial.print(chip + 1);
    Serial.print(": ");
    for (int b = 7; b >= 0; b--)   // QH first
    {
      Serial.print((v >> (qh[chip] - b)) & 1 ? '1' : '0');
      if (b) Serial.print(' ');
    }
  }
  Serial.println();
}

void setup()
{
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) {} // give the CDC port a moment

  pinMode(PIN_SCK, OUTPUT);
  digitalWrite(PIN_SCK, LOW);
  pinMode(PIN_PL, OUTPUT);
  digitalWrite(PIN_PL, LOW);          // keep the 165s loaded until first scan
  pinMode(PIN_DATA1, INPUT_PULLUP);
  pinMode(PIN_DATA2, INPUT_PULLUP);

  Serial.println();
  Serial.println("btntest: 3x 74HC165, vsulako pins (SCK=15 PL=3 DATA1=2 DATA2=7)");
  Serial.println("1 = pressed, 0 = released");
  Serial.println("order: #1 #2 (DATA1 chain) | #3 (DATA2) ; per chip:");
  Serial.println("       QH QG QF QE QD QC QB QA  (165 pins 14 13 12 11 6 5 4 3)");
  Serial.println("----------------------------------------------------------------");
  printState(readChain());            // baseline
}

void loop()
{
  static uint32_t last = 0;
  static bool first = true;

  uint32_t v = readChain();

  if (first || v != last)
  {
    first = false;
    last = v;
    Serial.print(millis());
    Serial.print("  ");
    printState(v);
  }

  delay(10); // ~100 scans/s: plenty for buttons, keeps the log readable
}
