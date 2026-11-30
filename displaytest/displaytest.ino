// displaytest.ino - "бегущий огонь" по всем 20 выходам NJU3718 (тест дисплея)
// Брался из bench-скрипта test.ino; DATA/CLK совпадают с пинами кнопок из
// оригинального репозитория vsulako/AFFBWheel (DATA1=2, SCK=15) - два провода
// общие, STB - отдельный. Тесты запускаются по одному!
//
//   STB (защелка, NJU3718 pin 17)  = 6   (перенесён с 3: в оригинальной карте
//                                        6 свободен, и это же DISP_PIN_STB=6
//                                        в основной прошивке форка)
//   DATA (NJU3718 pin 15)          = 2
//   CLK  (NJU3718 pin 16)          = 15

const int latchPin = 6;  // STB (Строб / Защелка) на NJU3718
const int dataPin  = 2;  // DATA (Данные) на NJU3718
const int clockPin = 15; // CLK (Такты) на NJU3718

bool myarr[20] = {1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
//                a  b  c  d  e  f  g  DP 13 ?  12 11 24 23 22 21 ?  ?  ?  ?

void shiftOut20(uint32_t data);

void setup() {
  // Настраиваем пины на вывод
  pinMode(latchPin, OUTPUT);
  pinMode(dataPin, OUTPUT);
  pinMode(clockPin, OUTPUT);

  // Инициализируем начальное состояние пинов
  digitalWrite(latchPin, HIGH);
  digitalWrite(clockPin, LOW);
  digitalWrite(dataPin, LOW);
}

void loop() {
  // Бегущий огонь по всем 20 выходам микросхемы
  for (int i = 0; i < 20; i++) {
    // Формируем 20-битную маску, где включен только i-й бит
    uint32_t bitmask = (1UL << i);

    // Передаем эти данные в NJU3718
    shiftOut20(bitmask);

    delay(200); // Задержка 200 мс перед следующим шагом
  }
}

// Функция для отправки ровно 20 бит данных в NJU3718
void shiftOut20(uint32_t data) {
  // Опускаем защелку (STB) в LOW, подготавливая регистр к приему данных
  digitalWrite(latchPin, LOW);

  // NJU3718 считывает данные поочередно.
  // Обычно сдвиг идет начиная со старшего бита (MSB First) к младшему.
  for (int i = 19; i >= 0; i--) {
    // Проверяем состояние текущего бита (1 или 0)
    //bool bitValue = (data >> i) & 0x01;
    bool bitValue = myarr[i];
    // Выставляем значение на пин DATA
    digitalWrite(dataPin, !bitValue);

    // Импульс на пине CLK (микросхема считывает бит по переднему фронту LOW -> HIGH)
    digitalWrite(clockPin, HIGH);
    delayMicroseconds(1); // Короткая пауза для стабильности
    digitalWrite(clockPin, LOW);
  }

  // Поднимаем защелку (STB) в HIGH, чтобы вывести принятые 20 бит на выходы OUT1-OUT20
  digitalWrite(latchPin, HIGH);
}
