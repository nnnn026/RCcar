
/*
  RC 택시 통합 제어 — Arduino Uno R3 최종 통합본

  [현재 구현 범위]
  - 버튼, 기어, 깜빡이, 경적, 브레이크등, 요금 계산, 조향 서보, 14바이트 시리얼 통신
  - 요금 표시: 16x2 I2C LCD (하드웨어 I2C, A4/A5, 주소 0x27)
  - 지붕 TAXI 표시: 2.42" OLED 128x64 JMD2.42IIC (소프트웨어 I2C, D11/D10/D8)
    빈차/예약/운행중/휴무 표시
  - 속도: D9 서보 신호로 출력 (A안: 기어·크리프·주차 브레이크 반영)
    모터를 아두이노에 직접 연결하지 마세요.

  [핀 배치]
  D2  : 앞쪽 왼쪽 LED        D4  : 앞쪽 오른쪽 LED
  D5  : 뒤쪽 왼쪽 LED        D6  : 뒤쪽 오른쪽 LED (브레이크등 겸용)
  D7  : 패시브 부저          D9  : 속도(모터) 신호
  D3  : 조향 서보 신호
  D8  : OLED RES             D10 : OLED SDA (소프트웨어 I2C)
  D11 : OLED SCL (소프트웨어 I2C)
  A4/A5: 요금 LCD (하드웨어 I2C)
  D0/D1: USB 시리얼 통신용으로 비워두기

  [버튼]
  1: 좌측 깜빡이 / 2: 우측 깜빡이 / 3: 기어 위쪽(D→N→R→P 방향) / 6: 기어 아래쪽
  4: 빈차 → 예약 → 운행중 → 휴무 → 빈차 / 5: 누르는 동안 경적 / 9: 비상등 / 10: 주차 브레이크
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

// ==================== 사용자가 바꿀 설정 ====================
constexpr uint8_t FRONT_LEFT_LED_PIN = 2;
constexpr uint8_t FRONT_RIGHT_LED_PIN = 4;
constexpr uint8_t REAR_LEFT_LED_PIN = 5;
constexpr uint8_t REAR_RIGHT_LED_PIN = 6;
constexpr uint8_t HORN_PIN = 7;
const int STEER_PIN = 3;       // 좌우 데이터선
const int SPEED_PIN = 9;       // 속도(모터) 데이터선

const int STOP_US = 1500;      // 정지 (바퀴가 살살 돌면 1480~1520에서 조절)
const int MAX_US  = 1700;      // 최고속 (반대로 돌면 1300)

constexpr uint8_t OLED_SCL_PIN = 11;
constexpr uint8_t OLED_SDA_PIN = 10;
constexpr uint8_t OLED_RES_PIN = 8;
constexpr uint8_t LCD_ADDRESS = 0x27;

constexpr bool PASSIVE_BUZZER = true;
constexpr unsigned int HORN_FREQUENCY = 1200;

constexpr uint8_t STEER_MIN_ANGLE = 45;
constexpr uint8_t STEER_CENTER_ANGLE = 90;
constexpr uint8_t STEER_MAX_ANGLE = 135;
constexpr bool REVERSE_STEERING = false;
constexpr bool REVERSE_BRAKE_PEDAL = false;
constexpr bool REVERSE_ACCELERATOR_PEDAL = false;

// false: 버튼 3이 위쪽(P 방향), 버튼 6이 아래쪽(D 방향)
constexpr bool BUTTON_3_TOWARD_D = false;

constexpr uint16_t PEDAL_DEADZONE = 1000;
constexpr uint16_t BRAKE_THRESHOLD = 1000;
constexpr uint32_t BLINK_INTERVAL_MS = 500;
constexpr uint32_t LINK_TIMEOUT_MS = 500;
constexpr uint32_t FRAME_GAP_TIMEOUT_MS = 100;
constexpr uint32_t SHIFT_PAUSE_MS = 400;
constexpr uint32_t FARE_INTERVAL_MS = 10000;  // 10초마다 100원 
constexpr uint32_t BASE_FARE = 4000;
constexpr uint32_t FARE_STEP = 100;

constexpr int16_t CREEP_COMMAND = 30;
constexpr int16_t MAX_DRIVE_COMMAND = 200;
constexpr int16_t PARKING_COMMAND_MAX = 50;
static_assert(CREEP_COMMAND > 0, "Creep must be positive");
static_assert(PARKING_COMMAND_MAX > CREEP_COMMAND, "Parking command must exceed creep");
static_assert(MAX_DRIVE_COMMAND >= PARKING_COMMAND_MAX && MAX_DRIVE_COMMAND <= 1000,
              "Invalid drive command limits");

// ==================== 통신과 상태 ====================
constexpr uint8_t START_MARKER[2] = {0xAA, 0x55};
constexpr uint8_t END_MARKER[2] = {0x55, 0xAA};
constexpr size_t PAYLOAD_SIZE = 10;
constexpr uint16_t BUTTON_MASK = 0x1FFF;

enum class ReceiveState : uint8_t {
  WaitForStartFirst, WaitForStartSecond, ReadPayload,
  WaitForEndFirst, WaitForEndSecond
};
enum class Gear : uint8_t { P, R, N, D };
enum class TaxiStatus : uint8_t { Available, Reserved, InService, OffDuty };
enum class FareState : uint8_t { Hidden, Running, Frozen };
enum class TurnSignal : uint8_t { Off, Left, Right };

void writeTaxiDisplay(TaxiStatus status);

ReceiveState receiveState = ReceiveState::WaitForStartFirst;
uint8_t payload[PAYLOAD_SIZE];
size_t payloadIndex = 0;
uint32_t lastByteMs = 0;
uint32_t lastPacketMs = 0;
bool linkHealthy = false;
bool acceleratorReleased = false;

uint16_t receivedSteer = 32768;
uint16_t receivedBrakePedal = 0;
uint16_t receivedAcceleratorPedal = 0;
uint16_t receivedButtons = 0;
uint16_t receivedPov = 0xFFFF;
uint16_t previousButtons = 0;

Servo myservo;                 // 좌우
Servo myservo2;                // 속도
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
// 2.42" 128x64 OLED (보통 SSD1309). 안 나오면 U8G2_SSD1306_128X64_NONAME_1_SW_I2C 로 교체
U8G2_SSD1309_128X64_NONAME2_1_SW_I2C oled(U8G2_R0, OLED_SCL_PIN, OLED_SDA_PIN, OLED_RES_PIN);

Gear gear = Gear::N;
TaxiStatus taxiStatus = TaxiStatus::Available;
FareState fareState = FareState::Hidden;
TurnSignal turnSignal = TurnSignal::Off;
bool hazardEnabled = false;
bool parkingBrakeEnabled = false;
bool taxiLightEnabled = true;    // 지붕 OLED 표시 켜짐 여부
bool blinkOn = false;
bool hornWasOn = false;
uint32_t lastBlinkMs = 0;
uint32_t lastShiftMs = 0;
uint32_t lastFareTickMs = 0;
uint32_t fareWon = 0;
int16_t motorCommand = 0;

// ==================== 표시 장치 ====================
// 요금 LCD: 16x2, 줄 전체를 공백으로 채워 덮어쓰므로 clear() 깜빡임이 없습니다.
void lcdPrintLine(uint8_t row, const char* text) {
  char line[17];
  snprintf(line, sizeof(line), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(line);
}

void writeFareDisplay(bool visible, uint32_t amountWon, bool running) {
  if (!visible) {
    lcdPrintLine(0, "TAXI READY");
    lcdPrintLine(1, "");
    return;
  }
  lcdPrintLine(0, running ? "FARE RUNNING" : "FARE STOPPED");
  char buf[17];
  snprintf(buf, sizeof(buf), "%lu WON", static_cast<unsigned long>(amountWon));
  lcdPrintLine(1, buf);
}

// 지붕 OLED: 빈차/예약/운행중/휴무. 한글 폰트는 Uno 플래시에 들어가지 않아 영문으로 표시합니다.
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
  (void)status;  // 상태는 전역 taxiStatus를 사용합니다.
  drawRoofDisplay();
}

// ==================== 하드웨어 확정 후 채울 부분 ====================
void writeMotorOutput(int16_t command, bool brakeRequested) {
  // command(-200~200)를 서보 신호로 변환. 음수는 후진, 브레이크면 정지.
  int speedUs = STOP_US;
  if (!brakeRequested) {
    speedUs += static_cast<int32_t>(command) * (MAX_US - STOP_US) / MAX_DRIVE_COMMAND;
  }
  myservo2.writeMicroseconds(speedUs);
}

// ==================== 버튼과 요금 ====================
bool hasButton(uint16_t bits, uint8_t number) {
  if (number < 1 || number > 13) return false;
  return (bits & (static_cast<uint16_t>(1) << (number - 1))) != 0;
}

uint16_t normalizePedal(uint16_t raw, bool reversed) {
  return reversed ? static_cast<uint16_t>(65535UL - raw) : raw;
}

uint16_t acceleratorLevel() {
  if (receivedAcceleratorPedal <= PEDAL_DEADZONE) return 0;
  return static_cast<uint16_t>(
      (static_cast<uint32_t>(receivedAcceleratorPedal) - PEDAL_DEADZONE)
      * 1000UL / (65535UL - PEDAL_DEADZONE));
}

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

void restartBlink(uint32_t now) {
  blinkOn = true;
  lastBlinkMs = now;
}

void changeGear(int8_t step, uint32_t now) {
  if (acceleratorLevel() != 0) return;
  int8_t next = static_cast<int8_t>(gear) + step;
  if (next < 0 || next > 3 || next == static_cast<int8_t>(gear)) return;
  gear = static_cast<Gear>(next);
  lastShiftMs = now;
}

void handleButtonEdges(uint16_t pressed, uint32_t now) {
  if (hasButton(pressed, 9)) {
    hazardEnabled = !hazardEnabled;
    restartBlink(now);
  }

  if (!hazardEnabled) {
    const bool left = hasButton(pressed, 1);
    const bool right = hasButton(pressed, 2);
    if (left != right) {
      const TurnSignal selected = left ? TurnSignal::Left : TurnSignal::Right;
      turnSignal = (turnSignal == selected) ? TurnSignal::Off : selected;
      restartBlink(now);
    }
  }

  const bool shift3 = hasButton(pressed, 3);
  const bool shift6 = hasButton(pressed, 6);
  if (shift3 != shift6) {
    int8_t step = shift3 ? 1 : -1;
    if (!BUTTON_3_TOWARD_D) step = -step;
    changeGear(step, now);
  }

  // ===== 4번 버튼: ON TRIP 진입 시 요금 자동 시작 =====
  if (hasButton(pressed, 4)) {
    taxiStatus = static_cast<TaxiStatus>(
        (static_cast<uint8_t>(taxiStatus) + 1) % 4);

    if (taxiStatus == TaxiStatus::InService &&
        fareState == FareState::Hidden) {
      fareState = FareState::Running;
      fareWon = BASE_FARE;
      lastFareTickMs = now;
      writeFareDisplay(true, fareWon, true);
    }

    writeTaxiDisplay(taxiStatus);
  }

  if (hasButton(pressed, 10)) parkingBrakeEnabled = !parkingBrakeEnabled;
  if (hasButton(pressed, 11)) cycleFare(now);
  if (hasButton(pressed, 12)) {
    taxiLightEnabled = !taxiLightEnabled;
    updateRoofDisplayPower();
  }
}

// ==================== 패킷 수신 ====================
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
    gear = Gear::N;
    lastShiftMs = now;
    acceleratorReleased = false;
    previousButtons = receivedButtons;
  } else {
    const uint16_t pressed = receivedButtons & static_cast<uint16_t>(~previousButtons);
    previousButtons = receivedButtons;
    handleButtonEdges(pressed, now);
  }

  if (gear == Gear::N && acceleratorLevel() == 0) acceleratorReleased = true;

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
  acceleratorReleased = false;
  receivedSteer = 32768;
  gear = Gear::N;
  receivedButtons = 0;
  motorCommand = 0;
  receiveState = ReceiveState::WaitForStartFirst;
  payloadIndex = 0;
}

// ==================== 출력 상태 계산 ====================
void updateIndicators(uint32_t now) {
  const bool active = hazardEnabled || turnSignal != TurnSignal::Off;
  if (active) {
    const uint32_t ticks = (now - lastBlinkMs) / BLINK_INTERVAL_MS;
    if (ticks > 0) {
      if (ticks & 1UL) blinkOn = !blinkOn;
      lastBlinkMs += ticks * BLINK_INTERVAL_MS;
    }
  } else {
    blinkOn = false;
  }
  const bool leftBlinking = hazardEnabled || turnSignal == TurnSignal::Left;
  const bool rightBlinking = hazardEnabled || turnSignal == TurnSignal::Right;
  const bool leftOn = leftBlinking && blinkOn;
  const bool rightOn = rightBlinking && blinkOn;
  const bool brakePressed = linkHealthy && receivedBrakePedal > BRAKE_THRESHOLD;

  digitalWrite(FRONT_LEFT_LED_PIN, leftOn ? HIGH : LOW);
  digitalWrite(FRONT_RIGHT_LED_PIN, rightOn ? HIGH : LOW);
  digitalWrite(REAR_LEFT_LED_PIN, (leftBlinking ? blinkOn : brakePressed) ? HIGH : LOW);
  digitalWrite(REAR_RIGHT_LED_PIN, (rightBlinking ? blinkOn : brakePressed) ? HIGH : LOW);
}

void updateHorn(bool on) {
  if (on == hornWasOn) return;
  hornWasOn = on;
  if (PASSIVE_BUZZER) {
    if (on) tone(HORN_PIN, HORN_FREQUENCY);
    else noTone(HORN_PIN);
  } else {
    digitalWrite(HORN_PIN, on ? HIGH : LOW);
  }
}

int16_t calculateMotorCommand(uint32_t now) {
  if (!linkHealthy || !acceleratorReleased) return 0;
  if (receivedBrakePedal > BRAKE_THRESHOLD) return 0;
  if (gear == Gear::P || gear == Gear::N) return 0;
  if (now - lastShiftMs < SHIFT_PAUSE_MS) return 0;

  const uint16_t accelerator = acceleratorLevel();
  int16_t magnitude;
  if (parkingBrakeEnabled) {
    if (accelerator == 0) return 0;
    magnitude = CREEP_COMMAND + 1 +
        static_cast<int16_t>((static_cast<int32_t>(PARKING_COMMAND_MAX - CREEP_COMMAND - 1)
                              * accelerator) / 1000L);
  } else {
    magnitude = CREEP_COMMAND +
        static_cast<int16_t>((static_cast<int32_t>(MAX_DRIVE_COMMAND - CREEP_COMMAND)
                              * accelerator) / 1000L);
  }
  return gear == Gear::R ? -magnitude : magnitude;
}

void updateOutputs(uint32_t now) {
  // 좌우: 핸들 (바퀴가 끝에 걸리지 않게 45~135도)
  myservo.write(map(receivedSteer, 65535L, 0, 45, 135));

  const bool brakePressed = linkHealthy && receivedBrakePedal > BRAKE_THRESHOLD;
  updateHorn(linkHealthy && hasButton(receivedButtons, 5));
  updateIndicators(now);

  motorCommand = calculateMotorCommand(now);
  writeMotorOutput(motorCommand, !linkHealthy || brakePressed);
}

void setup() {
  Serial.begin(115200);
  const uint8_t outputPins[] = {
    FRONT_LEFT_LED_PIN, FRONT_RIGHT_LED_PIN,
    REAR_LEFT_LED_PIN, REAR_RIGHT_LED_PIN, HORN_PIN
  };
  for (uint8_t i = 0; i < sizeof(outputPins) / sizeof(outputPins[0]); ++i) {
    digitalWrite(outputPins[i], LOW);
    pinMode(outputPins[i], OUTPUT);
  }
  myservo.attach(STEER_PIN);
  myservo2.attach(SPEED_PIN);

  myservo.write(90);                    // 중앙
  myservo2.writeMicroseconds(STOP_US);  // 정지
  delay(2000);                          // ESC라면 정지 신호를 인식할 시간

  writeMotorOutput(0, true);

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
