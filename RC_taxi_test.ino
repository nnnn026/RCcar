/*
  RC 택시 통합 제어 — Arduino Uno R3 최종 통합본 (안정화 개선판)

  [현재 구현 범위]
- 버튼, 기어, 깜빡이, 브레이크등, 요금 계산, 14바이트 시리얼 통신
- 조향 서보(D9): 수신한 steer 값을 45~135°로 변환
- 구동 서보(D3): 연속회전 서보/ESC용. D 기어 0~+200, R 기어 0~-200, P/N은 0(정지) + 가감속 램프 적용
- 요금 표시: 16x2 I2C LCD (하드웨어 I2C, A4/A5, 주소 0x27)
- 지붕 TAXI 표시: 2.42" OLED 128x64 (소프트웨어 I2C, D11/D10/D8)
- 구동 서보는 별도 전원을 쓰고 GND만 아두이노와 공통으로 연결하세요.

  [버튼]
  1: 좌측 깜빡이 / 2: 우측 깜빡이 / 3: 기어 위쪽 / 6: 기어 아래쪽
  4: 빈차 → 예약 → 운행중 → 휴무 → 빈차 / 10: 주차 브레이크
  11: 계량 시작(운행중으로 자동 변경) → 금액 유지 → 초기화(빈차로 자동 변경)
  12: 지붕 OLED 표시 켜기/끄기 (시작 시 켜짐)

  [통신]
  AA 55 + steer/brake/accelerator/buttons/pov 각 uint16 little-endian + 55 AA
  정상 프레임을 받으면 동일한 14바이트를 반환합니다.
  Serial.print는 바이너리 통신을 깨뜨리므로 추가하지 마세요.
*/

#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <U8g2lib.h>

// ============================================================
//  1. 핀 설정 (모든 핀은 여기서만 변경)
// ============================================================
// D0/D1 : USB 시리얼 통신용 (사용 금지)
constexpr uint8_t FRONT_LEFT_LED_PIN  = 2;   // 앞쪽 왼쪽 LED (왼쪽 깜빡이)
constexpr uint8_t DRIVE_SERVO_PIN     = 3;   // 구동 서보 신호 (속도/전진·후진 제어)
constexpr uint8_t FRONT_RIGHT_LED_PIN = 4;   // 앞쪽 오른쪽 LED (오른쪽 깜빡이)
constexpr uint8_t REAR_LEFT_LED_PIN   = 5;   // 뒤쪽 왼쪽 LED (깜빡이/브레이크등 겸용)
constexpr uint8_t REAR_RIGHT_LED_PIN  = 6;   // 뒤쪽 오른쪽 LED (깜빡이/브레이크등 겸용)
constexpr uint8_t OLED_RES_PIN        = 8;   // 지붕 OLED RES (리셋)
constexpr uint8_t STEERING_PIN        = 9;   // 조향 서보 신호 (바퀴 방향 제어)
constexpr uint8_t OLED_SDA_PIN        = 10;  // 지붕 OLED SDA (소프트웨어 I2C)
constexpr uint8_t OLED_SCL_PIN        = 11;  // 지붕 OLED SCL (소프트웨어 I2C)
// D12, D13, A0~A3 : 미사용
// A4(SDA)/A5(SCL) : 요금 LCD 16x2 (하드웨어 I2C, Wire 라이브러리가 자동 사용)

constexpr uint8_t LCD_ADDRESS = 0x27;        // 요금 LCD I2C 주소 (핀이 아닌 주소)

// ============================================================
//  2. 동작 설정값
// ============================================================
// ---- 조향 ----
constexpr uint8_t STEER_MIN_ANGLE = 45;
constexpr uint8_t STEER_CENTER_ANGLE = 90;
constexpr uint8_t STEER_MAX_ANGLE = 135;
constexpr bool REVERSE_STEERING = false;

// ---- 페달 ----
constexpr bool REVERSE_BRAKE_PEDAL = false;
constexpr bool REVERSE_ACCELERATOR_PEDAL = false;
constexpr uint16_t PEDAL_DEADZONE = 1000;
constexpr uint16_t BRAKE_THRESHOLD = 1000;

// ---- 기어/버튼 ----
// false: 버튼 3이 위쪽(P 방향), 버튼 6이 아래쪽(D 방향)
constexpr bool BUTTON_3_TOWARD_D = false;
constexpr uint32_t SHIFT_PAUSE_MS = 400;

// ---- 깜빡이 ----
constexpr uint32_t BLINK_INTERVAL_MS = 500;

// ---- 요금 ----
constexpr uint32_t FARE_INTERVAL_MS = 60000;  // 1분마다 100원
constexpr uint32_t BASE_FARE = 4000;
constexpr uint32_t FARE_STEP = 100;

// ---- 구동 모터 명령값 및 가감속 램프 (개선 5번) ----
constexpr int16_t MAX_DRIVE_COMMAND = 200;    // D/R 최대 구동값 (엑셀 끝까지 밟았을 때)
constexpr int16_t PARKING_COMMAND_MAX = 50;   // 주차 브레이크 ON일 때 최대값
constexpr uint32_t RAMP_INTERVAL_MS = 10;     // 10ms마다 목표 속도 추종
constexpr int16_t RAMP_STEP = 15;             // 1회 갱신당 최대 명령 변화량 (작을수록 부드러움)

static_assert(MAX_DRIVE_COMMAND > 0 && MAX_DRIVE_COMMAND <= 1000,
              "Invalid max drive command");
static_assert(PARKING_COMMAND_MAX > 0 && PARKING_COMMAND_MAX <= MAX_DRIVE_COMMAND,
              "Invalid parking command limit");

// ---- 구동 서보 (연속회전 서보 / ESC) ----
constexpr uint16_t DRIVE_STOP_US = 1500;   // 정지 펄스 폭 (서보마다 1450~1550 사이에서 미세 조정)
constexpr uint16_t DRIVE_SPAN_US = 300;    // 최대 명령(±MAX_DRIVE_COMMAND)일 때 정지점에서 벗어나는 폭 (최대 500)
constexpr bool REVERSE_DRIVE = false;      // D에서 반대로 돌면 true

// ---- 통신 (개선 3번: 타임아웃 1000ms로 완화) ----
constexpr uint8_t START_MARKER[2] = {0xAA, 0x55};
constexpr uint8_t END_MARKER[2] = {0x55, 0xAA};
constexpr size_t PAYLOAD_SIZE = 10;
constexpr uint16_t BUTTON_MASK = 0x1FFF;
constexpr uint32_t LINK_TIMEOUT_MS = 1000;
constexpr uint32_t FRAME_GAP_TIMEOUT_MS = 100;

// ============================================================
//  3. 타입 정의
// ============================================================
enum class ReceiveState : uint8_t {
  WaitForStartFirst, WaitForStartSecond, ReadPayload,
  WaitForEndFirst, WaitForEndSecond
};
enum class Gear : uint8_t { P, R, N, D };
enum class TaxiStatus : uint8_t { Available, Reserved, InService, OffDuty };
enum class FareState : uint8_t { Hidden, Running, Frozen };
enum class TurnSignal : uint8_t { Off, Left, Right };

// ============================================================
//  4. 전역 상태 (기능별)
// ============================================================
// ---- 통신 ----
ReceiveState receiveState = ReceiveState::WaitForStartFirst;
uint8_t payload[PAYLOAD_SIZE];
size_t payloadIndex = 0;
uint32_t lastByteMs = 0;
uint32_t lastPacketMs = 0;
bool linkHealthy = false;

// ---- 수신된 입력값 ----
uint16_t receivedSteer = 32768;
uint16_t receivedBrakePedal = 0;
uint16_t receivedAcceleratorPedal = 0;
uint16_t receivedButtons = 0;
uint16_t receivedPov = 0xFFFF;
uint16_t previousButtons = 0;

// ---- 기어/모터 ----
Gear gear = Gear::P;
bool acceleratorReleased = false;
bool parkingBrakeEnabled = false;
uint32_t lastShiftMs = 0;
int16_t motorCommand = 0;

// ---- 깜빡이 ----
TurnSignal turnSignal = TurnSignal::Off;
bool blinkOn = false;
uint32_t lastBlinkMs = 0;

// ---- 요금/택시 상태 ----
TaxiStatus taxiStatus = TaxiStatus::Available;
FareState fareState = FareState::Hidden;
bool taxiLightEnabled = true;    // 지붕 OLED 표시 켜짐 여부
uint32_t lastFareTickMs = 0;
uint32_t fareWon = 0;

// ---- 장치 객체 ----
Servo steeringServo;
Servo driveServo;
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
// 2.42" 128x64 OLED (기존 정상 동작 설정 유지)
U8G2_SSD1309_128X64_NONAME2_1_SW_I2C oled(U8G2_R0, OLED_SCL_PIN, OLED_SDA_PIN, OLED_RES_PIN);

// ============================================================
//  5. 표시 장치 (요금 LCD / 지붕 OLED — 개선 4번: SRAM 절약 적용)
// ============================================================
void lcdPrintLine(uint8_t row, const char* text) {
  char line[17];
  snprintf_P(line, sizeof(line), PSTR("%-16s"), text);
  lcd.setCursor(0, row);
  lcd.print(line);
}

void lcdPrintLine(uint8_t row, const __FlashStringHelper* text) {
  char line[17];
  snprintf_P(line, sizeof(line), PSTR("%-16S"), text);
  lcd.setCursor(0, row);
  lcd.print(line);
}

void writeFareDisplay(bool visible, uint32_t amountWon, bool running) {
  if (!visible) {
    lcdPrintLine(0, F("TAXI READY"));
    lcdPrintLine(1, F(""));
    return;
  }
  lcdPrintLine(0, running ? F("FARE RUNNING") : F("FARE STOPPED"));
  char buf[17];
  snprintf_P(buf, sizeof(buf), PSTR("%lu WON"), static_cast<unsigned long>(amountWon));
  lcdPrintLine(1, buf);
}

// 지붕 OLED: 빈차/예약/운행중/휴무
void drawRoofDisplay() {
  if (!taxiLightEnabled) return;
  const char* text =
      taxiStatus == TaxiStatus::Available ? "EMPTY" :
      taxiStatus == TaxiStatus::Reserved  ? "RESERVED" :
      taxiStatus == TaxiStatus::InService ? "ON TRIP" : "OFF DUTY";

  oled.firstPage();
  do {
    oled.drawFrame(2, 2, 124, 60);
    oled.setFont(u8g2_font_6x12_tr);
    oled.drawStr((128 - oled.getStrWidth("TAXI")) / 2, 15, "TAXI");
    oled.setFont(u8g2_font_helvB14_tr);
    oled.drawStr((128 - oled.getStrWidth(text)) / 2, 45, text);
  } while (oled.nextPage());
}

void updateRoofDisplayPower() {
  oled.setPowerSave(taxiLightEnabled ? 0 : 1);
  drawRoofDisplay();
}

void writeTaxiDisplay(TaxiStatus status) {
  (void)status;
  drawRoofDisplay();
}

// ============================================================
//  6. 요금 계산
// ============================================================
void updateFare(uint32_t now) {
  if (fareState != FareState::Running) return;
  const uint32_t ticks = (now - lastFareTickMs) / FARE_INTERVAL_MS;
  if (ticks == 0) return;
  fareWon += ticks * FARE_STEP;
  lastFareTickMs += ticks * FARE_INTERVAL_MS;
  writeFareDisplay(true, fareWon, true);
}

void cycleFare(uint32_t now) {
  updateFare(now);
  if (fareState == FareState::Hidden) {
    fareState = FareState::Running;
    fareWon = BASE_FARE;
    lastFareTickMs = now;
    taxiStatus = TaxiStatus::InService;   // 계량 시작 → 운행중
    writeTaxiDisplay(taxiStatus);
  } else if (fareState == FareState::Running) {
    fareState = FareState::Frozen;
  } else {
    fareState = FareState::Hidden;
    fareWon = 0;
    taxiStatus = TaxiStatus::Available;   // 초기화 → 빈차
    writeTaxiDisplay(taxiStatus);
  }
  writeFareDisplay(fareState != FareState::Hidden,
                   fareWon, fareState == FareState::Running);
}

// ============================================================
//  7. 입력 해석 (버튼 비트 / 페달)
// ============================================================
bool hasButton(uint16_t bits, uint8_t number) {
  if (number < 1 || number > 13) return false;
  return (bits & (static_cast<uint16_t>(1) << (number - 1))) != 0;
}

uint16_t normalizePedal(uint16_t raw, bool reversed) {
  return reversed ? static_cast<uint16_t>(65535UL - raw) : raw;
}

// [개선 1번] '-' 오타를 '*'로 수정하여 0~1000 범위로 정확히 매핑
uint16_t acceleratorLevel() {
  if (receivedAcceleratorPedal <= PEDAL_DEADZONE) return 0;
  return static_cast<uint16_t>(
      (static_cast<uint32_t>(receivedAcceleratorPedal) - PEDAL_DEADZONE)
      * 1000UL / (65535UL - PEDAL_DEADZONE));
}

// ============================================================
//  8. 기어
// ============================================================
void changeGear(int8_t step, uint32_t now) {
  if (acceleratorLevel() != 0) return;
  int8_t next = static_cast<int8_t>(gear) + step;
  if (next < 0 || next > 3 || next == static_cast<int8_t>(gear)) return;
  gear = static_cast<Gear>(next);
  lastShiftMs = now;
}

// ============================================================
//  9. 깜빡이 / 브레이크등
// ============================================================
void restartBlink(uint32_t now) {
  blinkOn = true;
  lastBlinkMs = now;
}

void updateIndicators(uint32_t now) {
  const bool active = turnSignal != TurnSignal::Off;
  if (active) {
    const uint32_t ticks = (now - lastBlinkMs) / BLINK_INTERVAL_MS;
    if (ticks > 0) {
      if (ticks & 1UL) blinkOn = !blinkOn;
      lastBlinkMs += ticks * BLINK_INTERVAL_MS;
    }
  } else {
    blinkOn = false;
  }
  const bool leftBlinking = turnSignal == TurnSignal::Left;
  const bool rightBlinking = turnSignal == TurnSignal::Right;
  const bool leftOn = leftBlinking && blinkOn;
  const bool rightOn = rightBlinking && blinkOn;
  const bool brakePressed = linkHealthy && receivedBrakePedal > BRAKE_THRESHOLD;

  digitalWrite(FRONT_LEFT_LED_PIN, leftOn ? HIGH : LOW);
  digitalWrite(FRONT_RIGHT_LED_PIN, rightOn ? HIGH : LOW);
  digitalWrite(REAR_LEFT_LED_PIN, (brakePressed || leftOn) ? HIGH : LOW);
  digitalWrite(REAR_RIGHT_LED_PIN, (brakePressed || rightOn) ? HIGH : LOW);
}

// ============================================================
//  11. 구동 서보 (D3 — 개선 5번: 부드러운 가감속 램프 적용)
// ============================================================
void writeMotorOutput(int16_t targetCommand, bool emergencyStop, uint32_t now) {
  static int16_t currentCommand = 0;
  static uint32_t lastRampMs = 0;

  if (emergencyStop) {
    // 브레이크 입력 또는 통신 끊김 시 램프 없이 즉시 정지
    currentCommand = 0;
    lastRampMs = now;
  } else if (now - lastRampMs >= RAMP_INTERVAL_MS) {
    lastRampMs = now;
    if (currentCommand < targetCommand) {
      currentCommand = min<int16_t>(targetCommand, currentCommand + RAMP_STEP);
    } else if (currentCommand > targetCommand) {
      currentCommand = max<int16_t>(targetCommand, currentCommand - RAMP_STEP);
    }
  }

  int32_t us = DRIVE_STOP_US;
  if (currentCommand != 0) {
    int32_t offset = static_cast<int32_t>(currentCommand) * DRIVE_SPAN_US / MAX_DRIVE_COMMAND;
    if (REVERSE_DRIVE) offset = -offset;
    us += offset;
  }
  us = constrain(us, DRIVE_STOP_US - 500L, DRIVE_STOP_US + 500L);
  driveServo.writeMicroseconds(static_cast<int>(us));
}

int16_t calculateMotorCommand(uint32_t now) {
  if (!linkHealthy || !acceleratorReleased) return 0;       // 연결 끊김/재연결 후 엑셀 안 뗐으면 0
  if (receivedBrakePedal > BRAKE_THRESHOLD) return 0;       // 브레이크 밟으면 0
  if (gear == Gear::P || gear == Gear::N) return 0;         // P, N: 바퀴 정지
  if (now - lastShiftMs < SHIFT_PAUSE_MS) return 0;         // 기어 변경 직후 잠깐 정지

  const uint16_t accelerator = acceleratorLevel();          // 0~1000, 안 밟으면 0
  const int16_t limit = parkingBrakeEnabled ? PARKING_COMMAND_MAX : MAX_DRIVE_COMMAND;
  const int16_t magnitude =
      static_cast<int16_t>((static_cast<int32_t>(limit) * accelerator) / 1000L);

  return gear == Gear::R ? -magnitude : magnitude;          // D: +, R: -
}

// ============================================================
//  12. 버튼 이벤트 처리 (위 기능들을 호출)
// ============================================================
void handleButtonEdges(uint16_t pressed, uint32_t now) {
  // 1/2: 좌/우 깜빡이
  {
    const bool left = hasButton(pressed, 1);
    const bool right = hasButton(pressed, 2);
    if (left != right) {
      const TurnSignal selected = left ? TurnSignal::Left : TurnSignal::Right;
      turnSignal = (turnSignal == selected) ? TurnSignal::Off : selected;
      restartBlink(now);
    }
  }

  // 3/6: 기어
  const bool shift3 = hasButton(pressed, 3);
  const bool shift6 = hasButton(pressed, 6);
  if (shift3 != shift6) {
    int8_t step = shift3 ? 1 : -1;
    if (!BUTTON_3_TOWARD_D) step = -step;
    changeGear(step, now);
  }

  // 4: 택시 상태 순환
  if (hasButton(pressed, 4)) {
    taxiStatus = static_cast<TaxiStatus>((static_cast<uint8_t>(taxiStatus) + 1) % 4);
    writeTaxiDisplay(taxiStatus);
  }
  // 10: 주차 브레이크
  if (hasButton(pressed, 10)) parkingBrakeEnabled = !parkingBrakeEnabled;
  // 11: 계량기
  if (hasButton(pressed, 11)) cycleFare(now);
  // 12: 지붕 OLED 켜기/끄기
  if (hasButton(pressed, 12)) {
    taxiLightEnabled = !taxiLightEnabled;
    updateRoofDisplayPower();
  }
}

// ============================================================
//  13. 시리얼 패킷 수신 / 연결 감시 (개선 3번: 재연결 출발 잠금 완화)
// ============================================================
uint16_t readUint16LE(const uint8_t* data) {
  return static_cast<uint16_t>(data[0]) |
         (static_cast<uint16_t>(data[1]) << 8);
}

void acceptPacket(uint32_t now) {
  const bool reconnecting = !linkHealthy || (now - lastPacketMs > LINK_TIMEOUT_MS);
  receivedSteer = readUint16LE(&payload[0]);
  receivedBrakePedal = normalizePedal(readUint16LE(&payload[2]), REVERSE_BRAKE_PEDAL);
  receivedAcceleratorPedal = normalizePedal(readUint16LE(&payload[4]), REVERSE_ACCELERATOR_PEDAL);
  receivedButtons = readUint16LE(&payload[6]) & BUTTON_MASK;
  receivedPov = readUint16LE(&payload[8]);

  linkHealthy = true;
  lastPacketMs = now;
  updateFare(now);

  if (reconnecting) {
    gear = Gear::P;
    lastShiftMs = now;
    previousButtons = receivedButtons;
    // 연결 시점에 페달을 밟고 있지 않다면 즉시 출발 잠금 해제
    acceleratorReleased = (acceleratorLevel() == 0);
  } else {
    const uint16_t pressed = receivedButtons & static_cast<uint16_t>(~previousButtons);
    previousButtons = receivedButtons;
    handleButtonEdges(pressed, now);
  }

  if (acceleratorLevel() == 0) acceleratorReleased = true;

  // 정상 프레임 에코 (14바이트)
  Serial.write(START_MARKER, 2);
  Serial.write(payload, PAYLOAD_SIZE);
  Serial.write(END_MARKER, 2);
}

void receiveByte(uint8_t value, uint32_t now) {
  if (receiveState != ReceiveState::WaitForStartFirst &&
      now - lastByteMs > FRAME_GAP_TIMEOUT_MS) {
    receiveState = ReceiveState::WaitForStartFirst;
    payloadIndex = 0;
  }
  lastByteMs = now;

  switch (receiveState) {
    case ReceiveState::WaitForStartFirst:
      if (value == START_MARKER[0]) receiveState = ReceiveState::WaitForStartSecond;
      break;
    case ReceiveState::WaitForStartSecond:
      if (value == START_MARKER[1]) {
        payloadIndex = 0;
        receiveState = ReceiveState::ReadPayload;
      } else if (value != START_MARKER[0]) {
        receiveState = ReceiveState::WaitForStartFirst;
      }
      break;
    case ReceiveState::ReadPayload:
      payload[payloadIndex++] = value;
      if (payloadIndex == PAYLOAD_SIZE) receiveState = ReceiveState::WaitForEndFirst;
      break;
    case ReceiveState::WaitForEndFirst:
      if (value == END_MARKER[0]) receiveState = ReceiveState::WaitForEndSecond;
      else if (value == START_MARKER[0]) receiveState = ReceiveState::WaitForStartSecond;
      else receiveState = ReceiveState::WaitForStartFirst;
      break;
    case ReceiveState::WaitForEndSecond:
      receiveState = ReceiveState::WaitForStartFirst;
      if (value == END_MARKER[1]) acceptPacket(now);
      break;
  }
}

void checkConnection(uint32_t now) {
  if (!linkHealthy || now - lastPacketMs <= LINK_TIMEOUT_MS) return;
  linkHealthy = false;
  gear = Gear::P;
  receivedButtons = 0;
  motorCommand = 0;
  receiveState = ReceiveState::WaitForStartFirst;
  payloadIndex = 0;
}

// ============================================================
//  14. 출력 통합 (조향 + 등화 + 구동)
// ============================================================
void updateOutputs(uint32_t now) {
  // 조향 서보 (D9)
  int val = STEER_CENTER_ANGLE;
  if (linkHealthy) {
    const uint16_t steer = REVERSE_STEERING
        ? static_cast<uint16_t>(65535UL - receivedSteer) : receivedSteer;
    val = map(steer, 0, 65535, STEER_MIN_ANGLE, STEER_MAX_ANGLE);
  }
  steeringServo.write(val);

  // 등화 (깜빡이 + 브레이크등)
  const bool brakePressed = linkHealthy && receivedBrakePedal > BRAKE_THRESHOLD;
  updateIndicators(now);

  // 구동 서보 (D3)
  motorCommand = calculateMotorCommand(now);
  writeMotorOutput(motorCommand, !linkHealthy || brakePressed, now);
}

// ============================================================
//  15. setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);

  // LED 출력 핀
  const uint8_t outputPins[] = {
    FRONT_LEFT_LED_PIN, FRONT_RIGHT_LED_PIN,
    REAR_LEFT_LED_PIN, REAR_RIGHT_LED_PIN
  };
  for (uint8_t i = 0; i < sizeof(outputPins) / sizeof(outputPins[0]); ++i) {
    digitalWrite(outputPins[i], LOW);
    pinMode(outputPins[i], OUTPUT);
  }

  // 조향 서보, 구동 서보 (시작 시 정지 상태)
  steeringServo.attach(STEERING_PIN);
  steeringServo.write(STEER_CENTER_ANGLE);
  driveServo.attach(DRIVE_SERVO_PIN);
  writeMotorOutput(0, true, millis());

  // 디스플레이
  lcd.init();
  lcd.backlight();
  oled.begin();
  oled.setPowerSave(0);   // 시작 시 켜짐 (버튼 12로 끄기/켜기)

  writeFareDisplay(false, 0, false);
  writeTaxiDisplay(taxiStatus);
}

void loop() {
  for (uint8_t i = 0; i < 64 && Serial.available() > 0; ++i) {
    receiveByte(static_cast<uint8_t>(Serial.read()), millis());
  }
  const uint32_t now = millis();
  checkConnection(now);
  updateFare(now);
  updateOutputs(now);
}
