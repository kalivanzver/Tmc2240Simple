#include "Tmc2240Simple.h"

#include <SPI.h>
#include <math.h>
#include <stdint.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <type_traits>
#include <esp_timer.h>
#endif

namespace {

constexpr uint8_t DRIVER_COUNT = 3;
constexpr uint8_t STEP_PULSE_US = 2;
constexpr uint8_t DIR_SETUP_US = 5;
constexpr uint32_t TMC_SPI_CLOCK = 2000000;
constexpr float HOME_ACCEL = 76800.0f;
int spiSck = -1, spiMiso = -1, spiMosi = -1;
constexpr uint32_t TMC_COOLTHRS_ALWAYS = 0x000FFFFFUL;
constexpr uint8_t TMC_STALL_CONFIRM_COUNT = 2;
constexpr uint8_t TMC_HOME_SETTLE_FULL_STEPS = 2;

// GCONF: en_pwm_mode = 1 (StealthChop), multistep_filt = 1,
// управление через STEP/DIR.
constexpr uint32_t TMC_GCONF_STEPDIR = 0x0000000Cu;

// PWMCONF для StealthChop2 с автонастройкой (pwm_autoscale и pwm_autograd).
constexpr uint32_t TMC_PWMCONF_STEALTHCHOP = 0xC40C001Du;

// CHOPCONF из исходного проекта. MRES (биты 24..27) подставляется из
// параметра microsteps.
constexpr uint32_t TMC_CHOPCONF_BASE = 0x110100C5u & ~(0x0FUL << 24);

struct DriverSlot {
  uint8_t csPin = 0;
  uint8_t stepPin = 0;
  uint8_t dirPin = 0;
  uint8_t currentIrun = 0;
  uint16_t microsteps = 0;
  int64_t homeLimitPosition = 0; // граница первого хоуминга
  bool homeLimitActive = false;  // после хоуминга за эту границу нельзя
  int64_t positionSteps = 0;     // позиция в STEP-импульсах от точки дома
  bool positionKnown = false;    // true после успешного хоуминга
  bool homedReverse = false;     // направление, которым был найден дом
  bool ready = false;
};

DriverSlot g_drivers[DRIVER_COUNT + 1];

uint64_t nowUs() {
#if defined(ARDUINO_ARCH_ESP32)
  return esp_timer_get_time();
#else
  // Во время блокирующего движения учитываем переполнение micros().
  static uint32_t previous = 0;
  static uint64_t elapsed = 0;
  const uint32_t now = micros();
  elapsed += uint32_t(now - previous);
  previous = now;
  return elapsed;
#endif
}

// Ждем нужный момент и не держим watchdog без yield().
void waitUntilUs(uint64_t targetUs) {
  for (;;) {
    const uint64_t now = nowUs();
    const uint64_t remaining = targetUs - now;
    if (!remaining || remaining > uint64_t(INT64_MAX)) return;
    if (remaining > 10000ULL) {
      // Длинную паузу режем на куски, чтобы успевать отдавать управление.
      delayMicroseconds(5000);
      yield();
    } else {
      delayMicroseconds((uint32_t)remaining);
      yield();
    }
  }
}

bool microstepsToMres(int microsteps, uint8_t &mres) {
  switch (microsteps) {
    case 256: mres = 0; return true;
    case 128: mres = 1; return true;
    case 64:  mres = 2; return true;
    case 32:  mres = 3; return true;
    case 16:  mres = 4; return true;
    case 8:   mres = 5; return true;
    case 4:   mres = 6; return true;
    case 2:   mres = 7; return true;
    case 1:   mres = 8; return true;
    default:  return false;
  }
}

bool positionAllowed(const DriverSlot &slot, int64_t target) {
  if (!slot.homeLimitActive) return true;
  if (!slot.positionKnown) return false;

  if (slot.homedReverse) {
    // Дом найден в обратную сторону: за точку дома назад нельзя,
    // вперёд ограничений нет.
    return target >= slot.homeLimitPosition;
  }

  // Дом найден вперёд: за точку дома вперёд нельзя,
  // назад ограничений нет.
  return target <= slot.homeLimitPosition;
}

// Один кадр SPI: адрес и 32 бита данных, старший байт первым.
enum Register : uint8_t {
  GCONF = 0x00, GSTAT = 0x01, IHOLD_IRUN = 0x10,
  TPWMTHRS = 0x13, TCOOLTHRS = 0x14, CHOPCONF = 0x6C,
  COOLCONF = 0x6D, PWMCONF = 0x70, SG4_THRS = 0x74, SG4_RESULT = 0x75
};

uint32_t transferFrame(uint8_t cs, uint8_t command, uint32_t data) {
  digitalWrite(cs, LOW);
  SPI.transfer(command);
  uint32_t result = 0;
  for (int shift = 24; shift >= 0; shift -= 8) {
    result = (result << 8) | SPI.transfer(uint8_t(data >> shift));
  }
  digitalWrite(cs, HIGH);
  return result;
}

void writeRegister(uint8_t cs, Register reg, uint32_t value) {
  SPI.beginTransaction(SPISettings(TMC_SPI_CLOCK, MSBFIRST, SPI_MODE3));
  transferFrame(cs, reg | 0x80, value);
  SPI.endTransaction();
}

uint32_t readRegister(uint8_t cs, Register reg) {
  SPI.beginTransaction(SPISettings(TMC_SPI_CLOCK, MSBFIRST, SPI_MODE3));
  transferFrame(cs, reg, 0);
  delayMicroseconds(5);
  // Ответ на запрос приходит в следующем кадре.
  const uint32_t value = transferFrame(cs, reg, 0);
  SPI.endTransaction();
  return value;
}

void writeDriverCurrent(const DriverSlot &slot, uint8_t current) {
  const uint32_t value = (6UL << 16) | (uint32_t(current) << 8) | current;
  writeRegister(slot.csPin, IHOLD_IRUN, value);
}

void prepareStallGuard(DriverSlot &slot, uint8_t stallThreshold) {
  // Для StallGuard4 нужен StealthChop с автонастройкой. TCOOLTHRS =
  // максимум включает StallGuard на всех рабочих скоростях.
  writeRegister(slot.csPin, GCONF, TMC_GCONF_STEPDIR);
  writeRegister(slot.csPin, PWMCONF, TMC_PWMCONF_STEALTHCHOP);
  writeRegister(slot.csPin, TPWMTHRS, 0);
  writeRegister(slot.csPin, TCOOLTHRS, TMC_COOLTHRS_ALWAYS);
  writeRegister(slot.csPin, COOLCONF, 0);
  // SG4_THRS[7:0] - порог, бит 9 - sg4_angle_offset.
  writeRegister(slot.csPin, SG4_THRS, (uint32_t)stallThreshold | 0x00000200u);
}

// Нулевой SG4_RESULT возможен и при обрыве MISO. Проверяем записанный порог.
bool stallGuardConfigured(const DriverSlot &slot, uint8_t threshold) {
  return (readRegister(slot.csPin, SG4_THRS) & 0x3FFu) == (0x200u | threshold);
}

bool readStallGuard(DriverSlot &slot, uint8_t stallThreshold) {
  const uint16_t result =
      (uint16_t)(readRegister(slot.csPin, SG4_RESULT) & 0x03FFu);
  return result <= stallThreshold;
}

// Считаем интервал одного шага. Даже на AVR с 32-битным double
// большая координата не участвует в вычитании соседних времён.
struct StepClock {
  uint64_t deadline;
  float fraction = 0.5f;
  float accel;
  float rampSteps;
  float cruiseUs;

  StepClock(float speed, float acceleration)
      : deadline(nowUs()), accel(acceleration),
        rampSteps(0.5f * speed * (speed / acceleration)),
        cruiseUs(1000000.0f / speed) {}

  // offset — расстояние от ближайшего края профиля в целых шагах.
  // В нечётном ходе центральный шаг состоит из двух симметричных половин.
  float interval(uint64_t offset, bool center) const {
    const float start = float(offset);
    if (start >= rampSteps) return cruiseUs;
    const float width = center ? 0.5f : 1.0f;
    const float ramp = fminf(width, rampSteps - start);
    const float v0 = sqrtf(2.0f * accel * start);
    const float v1 = sqrtf(2.0f * accel * (start + ramp));
    if (v1 == 0) return cruiseUs;
    const float us = 2000000.0f * ramp / (v0 + v1) + (width - ramp) * cruiseUs;
    return center ? 2.0f * us : us;
  }

  void advance(uint64_t offset, bool center = false) {
    const float us = interval(offset, center) + fraction;
    const uint64_t whole = uint64_t(us);
    fraction = us - float(whole);
    deadline += whole;
  }
};

// Ограничиваем время одного интервала и промежуточные расчёты профиля.
bool validTiming(float speed, float accel) {
  return speed > 0 && accel > 0 && isfinite(speed) && isfinite(accel) &&
         1000000.0f / speed < 1.0e18f && 2000000.0f / sqrtf(accel) < 1.0e18f &&
         isfinite(speed * speed) && isfinite(accel * 2.0f);
}

void pulseOne(uint8_t pin) {
  digitalWrite(pin, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(pin, LOW);
}

void pulseBoth(uint8_t pin1, uint8_t pin2) {
  digitalWrite(pin1, HIGH);
  digitalWrite(pin2, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(pin1, LOW);
  digitalWrite(pin2, LOW);
}

// Ведомая ось получает первый и последний импульс вместе с ведущей.
// Между ними равномерно распределяем оставшиеся импульсы без округления float.
struct PulseDivider {
  uint64_t intervals;
  uint64_t increment;
  uint64_t error;

  constexpr PulseDivider(uint64_t major, uint64_t minor)
      : intervals(major - 1), increment(minor - 1), error(increment / 2) {}

#if __cplusplus >= 201402L
  constexpr
#endif
  bool due(uint64_t index) {
    if (index == 0) return true;
    if (error >= intervals - increment) {
      error -= intervals - increment;
      return true;
    }
    error += increment;
    return false;
  }
};

#if __cplusplus >= 201402L
constexpr bool checkDivider(uint64_t major, uint64_t minor) {
  PulseDivider divider(major, minor);
  uint64_t count = 0;
  for (uint64_t i = 0; i < major; ++i) {
    const bool pulse = divider.due(i);
    if (!pulse && (i == 0 || (minor > 1 && i == major - 1))) return false;
    if (pulse) ++count;
  }
  return count == minor;
}

static_assert(checkDivider(1, 1) && checkDivider(19, 1) &&
              checkDivider(37, 2) && checkDivider(37, 23) &&
              checkDivider(99, 99) && checkDivider(1000, 500),
              "Incorrect pulse count or endpoints");
#endif

void execute(uint8_t majorPin, uint64_t major, uint8_t minorPin,
             uint64_t minor, float speed, float accel) {
  StepClock clock(speed, accel);
  PulseDivider divider(major, minor ? minor : 1);
  for (uint64_t i = 0; i < major; ++i) {
    waitUntilUs(clock.deadline);
    if (minor && divider.due(i)) {
      pulseBoth(majorPin, minorPin);
    } else {
      pulseOne(majorPin);
    }
    const uint64_t remaining = major - 1 - i;
    clock.advance(i < remaining ? i : remaining, i == remaining);
  }
  waitUntilUs(clock.deadline);
}

bool driverReady(uint8_t driver) {
  return driver >= 1 && driver <= DRIVER_COUNT && g_drivers[driver].ready;
}

}  // namespace

bool homeDriver(const TmcMotor &motor, int dir, float speed, int current,
             int sensitivity, uint64_t maxSteps) {
  if (!driverReady(motor.id()) || (dir != 0 && dir != 1) ||
      current < 1 || current > 31 || sensitivity < 0 || sensitivity > 255 ||
      !validTiming(speed, HOME_ACCEL) || !maxSteps ||
      maxSteps > static_cast<uint64_t>(INT64_MAX)) return false;

  DriverSlot &slot = g_drivers[motor.id()];
  const float accelTime = speed / HOME_ACCEL;
  const float accelDistance = 0.5f * speed * accelTime;
  if (!isfinite(accelDistance) || accelDistance >= maxSteps) return false;

  // После разгона ждём два полных шага и два измерения StallGuard.
  const uint32_t ms = slot.microsteps;
  const uint64_t firstSample =
      (uint64_t(ceilf(accelDistance / ms)) + TMC_HOME_SETTLE_FULL_STEPS) * ms;
  if (firstSample + (TMC_STALL_CONFIRM_COUNT - 1) * ms > maxSteps) return false;

  writeDriverCurrent(slot, current);
  prepareStallGuard(slot, sensitivity);
  bool found = false;
  slot.positionKnown = false;
  slot.homeLimitActive = true;
  if (stallGuardConfigured(slot, sensitivity)) {
    digitalWrite(slot.dirPin, dir ? LOW : HIGH);
    delay(2);
    uint8_t hits = 0;
    StepClock clock(speed, HOME_ACCEL);
    for (uint64_t i = 0; i < maxSteps; ++i) {
      waitUntilUs(clock.deadline);
      pulseOne(slot.stepPin);
      clock.advance(i);
      const uint64_t done = i + 1;
      if (done < firstSample || done % ms != 0) continue;
      hits = readStallGuard(slot, sensitivity) ? hits + 1 : 0;
      if (hits >= TMC_STALL_CONFIRM_COUNT) {
        found = stallGuardConfigured(slot, sensitivity);
        break;
      }
    }
  }

  writeDriverCurrent(slot, slot.currentIrun);
  writeRegister(slot.csPin, TCOOLTHRS, 0);
  if (found) {
    slot.positionSteps = 0;
    slot.homeLimitPosition = 0;
    slot.positionKnown = true;
    slot.homedReverse = dir == 1;
  }
  return found;
}

bool getPosition(const TmcMotor &motor, int64_t &position) {
  if (!driverReady(motor.id())) return false;
  const DriverSlot &slot = g_drivers[motor.id()];
  if (slot.homeLimitActive && !slot.positionKnown) return false;
  position = slot.positionSteps;
  return true;
}

int64_t getPosition(const TmcMotor &motor) {
  int64_t position;
  return getPosition(motor, position) ? position : TMC_INVALID_POSITION;
}

namespace {

// INT64_MIN зарезервирован для ошибки. Проверяем границы до сложения и смены знака.
constexpr bool canAdd(int64_t position, int64_t delta) {
  return delta != INT64_MIN &&
         (delta >= 0 ? position <= INT64_MAX - delta : position > INT64_MIN - delta);
}

static_assert(canAdd(INT64_MAX - 1, 1) && !canAdd(INT64_MAX, 1) &&
              canAdd(-INT64_MAX, 0) && !canAdd(-INT64_MAX, -1) &&
              !canAdd(0, INT64_MIN) && canAdd(0, 5120000000LL),
              "Invalid position bounds");

bool absoluteDelta(const TmcMotor &motor, int64_t target, int64_t &delta) {
  int64_t current;
  if (target == TMC_INVALID_POSITION || !getPosition(motor, current) ||
      !canAdd(target, -current)) return false;
  delta = target - current;
  return true;
}

bool runMove(uint8_t first, int64_t deltaA, uint8_t second, int64_t deltaB,
             float speed, float accel) {
  if (!driverReady(first) || (second && (!driverReady(second) || first == second)) ||
      !isfinite(speed) || speed <= 0 || !isfinite(accel) || accel <= 0) {
    return false;
  }

  DriverSlot &a = g_drivers[first];
  DriverSlot &b = g_drivers[second];  // Индекс 0 зарезервирован для одиночного хода.
  if (!canAdd(a.positionSteps, deltaA) || !canAdd(b.positionSteps, deltaB)) return false;
  const int64_t targetA = a.positionSteps + deltaA;
  const int64_t targetB = b.positionSteps + deltaB;
  if (!positionAllowed(a, targetA) || (second && !positionAllowed(b, targetB))) {
    return false;
  }

  const uint64_t countA = deltaA < 0 ? -deltaA : deltaA;
  const uint64_t countB = deltaB < 0 ? -deltaB : deltaB;
  if (!countA && !countB) return true;

  const bool leadA = countA >= countB;
  const uint64_t major = leadA ? countA : countB;
  const uint64_t minor = leadA ? countB : countA;

  // При нулевом ходе одной оси используем обычную скорость второй.
  if (minor) {
    const float scale = 2.0f * major / (float(major) + minor);
    speed *= scale;
    accel *= scale;
  }
  if (!validTiming(speed, accel)) return false;

  if (countA) digitalWrite(a.dirPin, deltaA < 0 ? LOW : HIGH);
  if (countB) digitalWrite(b.dirPin, deltaB < 0 ? LOW : HIGH);
  delayMicroseconds(DIR_SETUP_US);
  execute(leadA ? a.stepPin : b.stepPin, major,
          leadA ? b.stepPin : a.stepPin, minor, speed, accel);

  a.positionSteps = targetA;
  if (second) b.positionSteps = targetB;
  return true;
}

}  // namespace

namespace {

bool validPin(int pin, bool output) {
  if (pin < 0 || pin >= 255) return false;
#if defined(ARDUINO_ARCH_ESP32)
  if (pin >= 64) return false;
  return output ? digitalPinCanOutput(pin) : digitalPinIsValid(pin);
#else
  (void)output;
#ifdef NUM_DIGITAL_PINS
  return pin < NUM_DIGITAL_PINS;
#else
  return true;
#endif
#endif
}

// Некоторые ядра объявляют имена SPI как константы, другие — как макросы.
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_AVR) || \
    (defined(SCK) && defined(MISO) && defined(MOSI))
constexpr int boardSck = SCK, boardMiso = MISO, boardMosi = MOSI;
#elif defined(PIN_SPI_SCK) && defined(PIN_SPI_MISO) && defined(PIN_SPI_MOSI)
constexpr int boardSck = PIN_SPI_SCK, boardMiso = PIN_SPI_MISO, boardMosi = PIN_SPI_MOSI;
#elif defined(PIN_SPI_SCK) && defined(PIN_SPI_CIPO) && defined(PIN_SPI_COPI)
constexpr int boardSck = PIN_SPI_SCK, boardMiso = PIN_SPI_CIPO, boardMosi = PIN_SPI_COPI;
#else
constexpr int boardSck = -1, boardMiso = -1, boardMosi = -1;
#endif

bool spiStarted = false;
const char *spiError = "";

bool failSpi(const char *message) {
  spiError = message;
  return false;
}

#if defined(ARDUINO_ARCH_ESP32)
// В разных версиях ESP32 SPI.begin() возвращает bool или void.
template <typename Begin>
bool startSpi(Begin begin, std::true_type) {
  begin();
  return true;
}

template <typename Begin>
bool startSpi(Begin begin, std::false_type) {
  return begin();
}
#endif

bool initBus(int sck, int miso, int mosi, bool useDefault) {
  spiError = "";
  if (!useDefault || boardSck >= 0) {
    if (!validPin(sck, true) || !validPin(miso, false) || !validPin(mosi, true) ||
        sck == miso || sck == mosi || miso == mosi) {
      return failSpi("Invalid SPI pins");
    }
  }
#if !defined(ARDUINO_ARCH_ESP32)
  if (!useDefault && (sck != boardSck || miso != boardMiso || mosi != boardMosi)) {
    return failSpi("Unsupported SPI pins. Use initSpi() with board SPI pins");
  }
#endif
  if (spiStarted) {
    if (sck == spiSck && miso == spiMiso && mosi == spiMosi) return true;
    return failSpi("SPI already configured on other pins");
  }
#if defined(ARDUINO_ARCH_ESP32)
  auto begin = [=]() { return SPI.begin(sck, miso, mosi, -1); };
  if (!startSpi(begin, std::is_void<decltype(begin())>())) return failSpi("SPI.begin failed");
#else
  SPI.begin();
#endif
  spiSck = sck;
  spiMiso = miso;
  spiMosi = mosi;
  spiStarted = true;
  return true;
}

}  // namespace

const char *getSpiInitError() { return spiError; }

bool initSpi() { return initBus(boardSck, boardMiso, boardMosi, true); }

bool initSpi(int sck, int miso, int mosi) { return initBus(sck, miso, mosi, false); }

bool initDriver(TmcMotor &motor, int step, int dir, int cs, int current, int microsteps) {
  if (motor.id() || !spiStarted || current < 0 || current > 31 ||
      cs == step || cs == dir || step == dir) return false;

  uint8_t mres = 0;
  if (!microstepsToMres(microsteps, mres)) return false;
  const int pins[] = {step, dir, cs};
  for (int pin : pins) {
    if (!validPin(pin, true) ||
        pin == spiSck || pin == spiMiso || pin == spiMosi) return false;
  }

  uint8_t id = 1;
  while (id <= DRIVER_COUNT && g_drivers[id].ready) {
    const DriverSlot &used = g_drivers[id];
    for (int pin : pins) {
      if (pin == used.csPin || pin == used.stepPin || pin == used.dirPin) return false;
    }
    ++id;
  }
  if (id > DRIVER_COUNT) return false;

  pinMode(cs, OUTPUT);
  digitalWrite(cs, HIGH);
  pinMode(step, OUTPUT);
  digitalWrite(step, LOW);
  pinMode(dir, OUTPUT);
  digitalWrite(dir, LOW);

  DriverSlot &slot = g_drivers[id];
  slot.csPin = cs;
  slot.stepPin = step;
  slot.dirPin = dir;
  slot.currentIrun = current;
  slot.microsteps = microsteps;

  writeRegister(cs, GSTAT, 0x07);
  writeRegister(cs, GCONF, TMC_GCONF_STEPDIR);
  writeRegister(cs, PWMCONF, TMC_PWMCONF_STEALTHCHOP);
  writeDriverCurrent(slot, current);
  const uint32_t chop = TMC_CHOPCONF_BASE | (uint32_t(mres) << 24);
  writeRegister(cs, CHOPCONF, chop);
  // Проверяем MRES и TOFF непосредственно на драйвере.
  constexpr uint32_t mask = 0x0F00000Fu;
  if ((readRegister(cs, CHOPCONF) & mask) != (chop & mask)) return false;

  slot.ready = true;
  motor.id_ = id;
  return true;
}

bool moveOne(const TmcMotor &motor, int64_t steps, float speed, float accel) {
  return runMove(motor.id(), steps, 0, 0, speed, accel);
}

bool moveCoordinated(const TmcMotor &a, int64_t stepsA, const TmcMotor &b,
              int64_t stepsB, float speed, float accel) {
  if (!b.id()) return false;
  return runMove(a.id(), stepsA, b.id(), stepsB, speed, accel);
}

bool moveOneAbsolute(const TmcMotor &motor, int64_t target, float speed, float accel) {
  int64_t delta = 0;
  if (!absoluteDelta(motor, target, delta)) return false;
  return moveOne(motor, delta, speed, accel);
}

bool moveCoordinatedAbsolute(const TmcMotor &a, int64_t targetA, const TmcMotor &b,
                int64_t targetB, float speed, float accel) {
  if (a.id() == b.id()) return false;
  int64_t deltaA = 0;
  int64_t deltaB = 0;
  if (!absoluteDelta(a, targetA, deltaA) ||
      !absoluteDelta(b, targetB, deltaB)) {
    return false;
  }
  return moveCoordinated(a, deltaA, b, deltaB, speed, accel);
}
