// btndisp.ino - btntest + displaytest вместе: 3x74HC165 (кнопки) + NJU3718 (экран)
// на общей шине, по образцу схемы v7 (HC03 на стенде есть):
//   DATA = 2   общий: HC03 gate4 4Y (открытый сток) = NJU DATA = Arduino D2;
//                QH чипа #1 -> gate4 4A; направление Arduino переключается
//                между кадрами, при PL=LOW gate4 выключен и шина наша
//   ДИАГНОСТИКА: каждый бит кадра читается обратно с линии (PIN-регистр).
//   Если gate4 держит шину (4B(13) не на PL / 4A(12) висячий или в 1),
//   HIGH-биты не дойдут - скрипт напечатает какие (BUS-CLASH ... X...)
//   CLK  = 15  общий: SCK всех 165 + CLK NJU3718 (оба видят одни импульсы)
//   PL   = 3   SH/LD 165: LOW = загружены (так и висит между сканами, поэтому
//                20 тактов дисплейного кадра для 165 безвредны (PL=0 гасит gate4)
//   STB  = 6   STB NJU (по даташиту): при HIGH такты грузят только регистр,
//                защелка не меняется; HIGH->LOW = перенос регистра в защелку;
//                при LOW такты выходы следуют за регистром. Протокол: все
//                такты (скан и кадр) при STB=HIGH, после кадра короткий
//                строб LOW->HIGH. Так защелка никогда не видит мусор скана.
//
// Кнопки: 24 бита цепочки #1<-#2<-#3, полярность ИНВЕРТИРОВАНА (HIGH = нажата),
// печать строки только при изменении. Экран: тот же "бегущий огонь" из
// displaytest.ino (паттерн myarr, кадр каждые 200 мс).

#include <digitalWriteFast.h>

#define PIN_SCK   15   // общий CLK: 165 + NJU
#define PIN_PL    3    // SH/LD 165
#define PIN_DATA  2    // общий DATA: 165 QH#1 / NJU DATA
#define PIN_STB   6    // защёлка NJU

#define CHAIN     3
#define CLOCKS    (8 * CHAIN)

static uint32_t fBad = 0;        // биты кадра, не дошедшие до линии
static unsigned long tDiag = 0;  // throttling диагностики
static uint8_t mode = 3;         // 1..5, команды '1'..'5' из консоли

static void pollCmd()
{
  while (Serial.available())
  {
    char c = (char)Serial.read();
    if (c >= '1' && c <= '5')
    {
      mode = (uint8_t)(c - '0');
      Serial.print(F("MODE "));
      Serial.println(mode);
    }
  }
}

// массив как в displaytest: 0 = сегмент горит (активные низкие выходы NJU)
bool myarr[20] = {1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
//                a  b  c  d  e  f  g  DP 13 ?  12 11 24 23 22 21 ?  ?  ?  ?

static uint32_t readChain()
{
  uint32_t v = 0;

  // STB при скане держим HIGH: по даташиту при STB=H такты сдвигают только
  // регистр, защелка (выходы) НЕ меняются. LOW = перенос регистра в защелку,
  // и при LOW+такты выходы СЛЕДУЮТ за регистром - вот почему вариант
  // "STB LOW на время скана" показывал "8.": биты кнопок лились прямо в выход.
  // ВАЖНО: обычный pinMode, не pinModeFast! pinModeFast пишет V прямо в DDR
  // бит, а INPUT_PULLUP==2 -> DDR=1, т.е. пин стал бы ВЫХОДОМ (шина ломается).
  pinMode(PIN_DATA, INPUT_PULLUP);     // шина принадлежит 165 (через gate4)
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
  pinMode(PIN_DATA, OUTPUT);           // шина принадлежит Arduino (обычный pinMode)
  // такты кадра идут при STB=HIGH: регистр NJU загружается myarr, защелка цела
  fBad = 0;

  for (int i = 19; i >= 0; i--)        // MSB first
  {
    // digitalWriteFast требует константное значение - явная ветка (!myarr);
    // скобки обязательны: макрос сам раскрывается в if/else
    if (myarr[i])
    {
      digitalWriteFast(PIN_DATA, LOW);
    }
    else
    {
      digitalWriteFast(PIN_DATA, HIGH);
    }

    digitalWriteFast(PIN_SCK, HIGH);
    delayMicroseconds(1);
    digitalWriteFast(PIN_SCK, LOW);

    // read-back сразу ПОСЛЕ фронта CLK: ровно в этот миг NJU сэмплирует
    // линию; фолк = линия равна противоположному записанному
    if (digitalReadFast(PIN_DATA) == (myarr[i] ? HIGH : LOW))
      fBad |= (1UL << i);
  }

  // строб по режиму: 4 = БЕЗ строба (STB все время HIGH - если экран все
  // равно обновится, линия STB до чипа не доходит);
  // 5 = строб без возврата в HIGH (STB остается LOW)
  if (mode == 4)
  {
    // намеренно ничего: переноса регистра в защелку не происходит
  }
  else
  {
    digitalWriteFast(PIN_STB, LOW);    // строб HIGH->LOW: регистр(myarr) -> защелка
    delayMicroseconds(2);              // тактов в этом окне нет
    if (mode != 5)
      digitalWriteFast(PIN_STB, HIGH); // LOW->HIGH: выход заморожен на myarr
  }

  if (fBad && millis() - tDiag > 1000) // не чаще раза в секунду
  {
    tDiag = millis();
    Serial.print(F("BUS-CLASH: "));
    for (int i = 19; i >= 0; i--)
      Serial.print((fBad >> i) & 1 ? 'X' : '.'); // X = бит не дошел до линии
    Serial.println(F("  (line held LOW? check HC03 4B=13->PL, 4A=12->QH1)"));
  }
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
  pinMode(PIN_DATA, INPUT_PULLUP);

  Serial.println();
  Serial.println("btndisp: 3x165 + NJU3718, shared bus DATA=2 CLK=15, PL=3 STB=6");
  Serial.println("buttons: 1 = pressed (HIGH=pressed), print on change only");
  Serial.println("order: #1 (closest to DATA) #2 #3 ; QH QG QF QE QD QC QB QA");
  Serial.println("display: myarr frame every 200 ms + bus read-back at CLK edge");
  Serial.println("MODES: '1'=scan '2'=frames '3'=both '4'=frames NO strobe '5'=frames, STB stays LOW");
  Serial.println("----------------------------------------------------------------");
  printState(readChain());
  shiftOut20();                        // baseline на экране
}

void loop()
{
  static uint32_t last = 0;
  static bool first = true;
  static unsigned long tDisp = 0;

  pollCmd();                           // команды режима прямо в loop

  if (mode == 1 || mode == 3)          // скан кнопок
  {
    uint32_t v = readChain();
    if (first || v != last)
    {
      first = false;
      last = v;
      Serial.print(millis());
      Serial.print("  ");
      printState(v);
    }
  }

  if (mode >= 2 && millis() - tDisp >= 200)  // экран: кадр каждые 200 мс
  {
    tDisp = millis();
    shiftOut20();
  }

  delay(10);                           // ~100 сканов кнопок/с
}
