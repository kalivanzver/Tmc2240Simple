#include <Arduino.h>
#include <Tmc2240Simple.h>

TmcMotor axisX, axisY;

void setup() {
  // Пример запускает движение сразу. Проверьте пины и свободный ход.
  Serial.begin(115200);
#if defined(ARDUINO_ARCH_ESP32)
  const bool ready = initSpi(5, 6, 4);  // SCK, MISO, MOSI
#else
  const bool ready = initSpi();
#endif
  if (!ready) {
    Serial.println(getSpiInitError());
    return;
  }
#if defined(ARDUINO_ARCH_ESP32)
  if (!initDriver(axisX, 40, 39, 7, 15)) return;
  if (!initDriver(axisY, 38, 17, 21, 15)) return;
#else
  // Пример для Arduino Uno и Mega 2560.
  if (!initDriver(axisX, 2, 3, 7, 15)) return;
  if (!initDriver(axisY, 4, 5, 8, 15)) return;
#endif

  int64_t x, y;
  if (!getPosition(axisX, x) || !getPosition(axisY, y)) return;
  if (!moveOneAbsolute(axisX, x + 1000LL, 5000, 10000)) return;
  if (!moveCoordinatedAbsolute(axisX, x, axisY, y + 500LL, 3000, 6000)) return;
}

void loop() {}
