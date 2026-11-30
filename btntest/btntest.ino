// btntest.ino - buttons only: three 74HC165 in ONE series chain on DATA1
// (vsulako pin numbers kept: SCK=15, PL=3, DATA1=2; DATA2 unused)
// Prints one 0/1 line per button-state change to the serial console
// (1 = pressed, 0 = released). No display, no HID, no motor - scan + print.
//
// Wiring: DATA1(2) <- QH of #1 ; QH of #2 -> DS(10) of #1 ; QH of #3 -> DS(10) of #2
// One serial chain: chain length only means more clocks - 24 here.
//   SCK = 15
//   PL  = 3
//   DATA1 = 2
//
// Scan protocol same as stock: PL high -> 24x (read DATA1, pulse SCK
// high->low) -> PL low (165s stay loaded). INVERTED convention: DATA line
// HIGH = pressed.
//
// Print order per chip: QH QG QF QE QD QC QB QA (165 pins 14,13,12,11,6,5,4,3);
// the chip closest to the DATA pin prints first.

#include <digitalWriteFast.h>   // same fast pin access as the main firmware

#define PIN_SCK   15
#define PIN_PL    3
#define PIN_DATA1 2

#define CHAIN     3          // three 165s on DATA1 = 24 bits
#define CLOCKS    (8 * CHAIN)

// shift the 24-bit chain in: first bit shifted out (#1's QH) ends up at bit 23
static uint32_t readChain()
{
  uint32_t v = 0;

  digitalWriteFast(PIN_PL, HIGH);   // shift mode

  for (uint8_t clk = 0; clk < CLOCKS; clk++)
  {
    v <<= 1;
    if (digitalReadFast(PIN_DATA1))    // INVERTED: HIGH = pressed
      v |= 1;
    digitalWriteFast(PIN_SCK, HIGH);
    digitalWriteFast(PIN_SCK, LOW);
  }

  digitalWriteFast(PIN_PL, LOW);    // idle: keep the buttons loaded
  return v;
}

static void printState(uint32_t v)
{
  // QH bit of chips #1, #2, #3 sits at 23, 15, 7
  for (int chip = 0; chip < CHAIN; chip++)
  {
    if (chip) Serial.print("  ");
    Serial.print('#');
    Serial.print(chip + 1);
    Serial.print(": ");
    for (int b = 7; b >= 0; b--)   // QH first
    {
      Serial.print((v >> (chip * 8 + b)) & 1 ? '1' : '0');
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

  Serial.println();
  Serial.println("btntest: 3x 74HC165 one chain, pins SCK=15 PL=3 DATA1=2");
  Serial.println("1 = pressed, 0 = released");
  Serial.println("order: #1 (closest to DATA) #2 #3 ; per chip:");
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
