// btndisp.ino - btndisp + displaytest вместе: 3x74HC165 (кнопки) + NJU3718 (экран)
//
// ВАЖНО (почему DATA больше не общая): QH чипа #1 - push-pull выход, у него
// нет разрешающего входа, как у HC03 gate4 на плате v7. При общей wire-линии
// он во время дисплей-кадра дерется с Arduino (незажатые кнопки держат QH1=LOW
// и давят все HIGH-биты кадра -> экран игнорирует myarr, "горят все").
// На v7 этот конфликт решает открытый сток gate4 (при PL=LOW он отключен),
// на стенде буфера нет -> DATA дисплея выделена отдельным пином.
//
//   DATA = 2   только 165: QH чипа #1 (вход, всегда INPUT_PULLUP)
//   DDISP= 21  только NJU DATA (выход Arduino) - ОДНА ПРОВОЛОКА перетыкается
//              с общей шины на пин 21
//   CLK  = 15  общий: SCK всех 165 + CLK NJU3718
//              (PL=LOW между сканами -> 165 игнорируют такты кадра;
//               STB=HIGH между кадрами -> NJU игнорирует такты скана)
//   PL   = 3   SH/LD 165
//   STB  = 6   защёлка NJU
//
// Кнопки: 24 бита цепочки #1<-#2<-#3, полярность ИНВЕРТИРОВАНА (HIGH = нажата),
// печать строки только при изменении. Экран: тот же паттерн myarr из
// displaytest.ino, кадр каждые 200 мс.

#include <digitalWriteFast.h>

#define PIN_SCK   15   // общий CLK: 165 + NJU
#define PIN_PL    3    // SH/LD 165
#define PIN_DATA  2    // вход: QH чипа #1 (только 165)
#define PIN_DDISP 21   // выход: DATA NJU3718 (отдельный!)
#define PIN_STB   6    // защёлка NJU

#define CHAIN     3
#define CLOCKS    (8 * CHAIN)

// массив как в displaytest: 0 = сегмент горит (активные низкие выходы NJU)
bool myarr[20] = {1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
//                a  b  c  d  e  f  g  DP 13 ?  12 11 24 23 22 21 ?  ?  ?  ?

static uint32_t readChain()
{
  uint32_t v = 0;

  digitalWriteFast(PIN_PL, HIGH);      // shift mode

  for (uint8_t clk = 0; clk < CLOCKS; clk++)
  {
    v <<= 1;
    if (digitalReadFast(PIN_DATA))     // INVERTED: HIGH = pressed
      v |= 1;
    digitalWriteFast(PIN_SCK, HIGH);
    digitalWriteFast(PIN_SCK, LOW);
  }

  digitalWriteFast(PIN_PL, LOW);       // idle: 165 загружены, игнорируют CLK
  return v;
}

static void printState(uint32_t v)
{
  // QH чипов #1,#2,#3 = биты 23,15,7; порядок в группе QH..QA (14,13,12,11,6,5,4,3)
  for (int chip = 0; chip < CHAIN; chip++)
  {
    if (chip) Serial.print("  ");
    Serial.print('#');
    Serial.print(chip + 1);
    Serial.print(": ");
    for (int b = 7; b >= 0; b--)
    {
      Serial.print((v >> (chip * 8 + b)) & 1 ? '1' : '0');
      if (b) Serial.print(' ');
    }
  }
  Serial.println();
}

static void shiftOut20(void)
{
  digitalWriteFast(PIN_STB, LOW);      // NJU принимает данные

  for (int i = 19; i >= 0; i--)        // MSB first
  {
    // digitalWriteFast требует константное значение - явная ветка (!myarr);
    // скобки обязательны: макрос сам раскрывается в if/else
    if (myarr[i])
    {
      digitalWriteFast(PIN_DDISP, LOW);
    }
    else
    {
      digitalWriteFast(PIN_DDISP, HIGH);
    }
    digitalWriteFast(PIN_SCK, HIGH);
    delayMicroseconds(1);
    digitalWriteFast(PIN_SCK, LOW);
  }

  digitalWriteFast(PIN_STB, HIGH);     // строб: 20 бит на выходы OUT1-OUT20
}

void setup()
{
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) {}

  pinMode(PIN_SCK, OUTPUT);
  digitalWrite(PIN_SCK, LOW);
  pinMode(PIN_PL, OUTPUT);
  digitalWrite(PIN_PL, LOW);           // 165 загружены до первого скана
  pinMode(PIN_STB, OUTPUT);
  digitalWrite(PIN_STB, HIGH);         // выходы NJU залатчены
  pinMode(PIN_DATA, INPUT_PULLUP);     // навсегда вход (165 ведет шину)
  pinMode(PIN_DDISP, OUTPUT);
  digitalWrite(PIN_DDISP, HIGH);       // NJU idle: все выходы неактивны

  Serial.println();
  Serial.println("btndisp: 3x165 + NJU3718; DATA(btn)=2, DDISP=21, CLK=15, PL=3, STB=6");
  Serial.println("buttons: 1 = pressed (HIGH=pressed), print on change only");
  Serial.println("order: #1 (closest to DATA) #2 #3 ; QH QG QF QE QD QC QB QA");
  Serial.println("display: myarr frame every 200 ms (NJU DATA -> pin 21!)");
  Serial.println("----------------------------------------------------------------");
  printState(readChain());
  shiftOut20();                        // baseline на экране
}

void loop()
{
  static uint32_t last = 0;
  static bool first = true;
  static unsigned long tDisp = 0;

  uint32_t v = readChain();
  if (first || v != last)
  {
    first = false;
    last = v;
    Serial.print(millis());
    Serial.print("  ");
    printState(v);
  }

  if (millis() - tDisp >= 200)         // экран: кадр каждые 200 мс
  {
    tDisp = millis();
    shiftOut20();
  }

  delay(10);                           // ~100 сканов кнопок/с
}
