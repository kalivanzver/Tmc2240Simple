#pragma once

#include <Arduino.h>
#include <stdint.h>

// Штатная шина платы или явные SCK, MISO, MOSI. Вызвать до initDriver().
bool initSpi();
bool initSpi(int sck, int miso, int mosi);
const char *getSpiInitError();

// Один объект на мотор.
class TmcMotor {
 public:
  uint8_t id() const { return id_; }

 private:
  friend bool initDriver(TmcMotor &, int, int, int, int, int);
  uint8_t id_ = 0;
};

// current задаёт IRUN и IHOLD (0..31). Последний аргумент необязателен.
bool initDriver(TmcMotor &motor, int step, int dir, int cs, int current,
             int microsteps = 256);

// Знак шагов задаёт направление. Скорость в STEP/с, ускорение в STEP/с².
// Разгон и торможение симметричны. Вызовы блокируют до конца движения.
bool moveOne(const TmcMotor &motor, int64_t steps, float speed, float accel);

// Средние по двум осям скорость и ускорение. Порядок: мотор, шаги, мотор, шаги.
bool moveCoordinated(const TmcMotor &a, int64_t stepsA, const TmcMotor &b,
              int64_t stepsB, float speed, float accel);

// Текущая координата в STEP-импульсах относительно нуля хоуминга.
// До первого успешного хоуминга отсчёт идёт от положения после включения.
// Если позиция неизвестна, getPosition возвращает TMC_INVALID_POSITION.
// Вариант с выходным параметром возвращает false и не меняет position.
constexpr int64_t TMC_INVALID_POSITION = INT64_MIN;
int64_t getPosition(const TmcMotor &motor);
bool getPosition(const TmcMotor &motor, int64_t &position);

// Перемещение одного мотора в абсолютную координату (в STEP-импульсах).
bool moveOneAbsolute(const TmcMotor &motor, int64_t target, float speed, float accel);

// Одновременное перемещение двух моторов в абсолютные координаты.
bool moveCoordinatedAbsolute(const TmcMotor &a, int64_t targetA, const TmcMotor &b,
                int64_t targetB, float speed, float accel);

// Поиск дома по StallGuard4. dir: 0 вперёд, 1 назад. speed в STEP/с.
// current: 1..31, sensitivity: 0..255. maxSteps ограничивает только поиск.
// После первого хоуминга за точку дома в сторону хоуминга уйти нельзя,
// в другую сторону ограничений нет.
bool homeDriver(const TmcMotor &motor, int dir, float speed, int current,
             int sensitivity, uint64_t maxSteps = 2560000);
