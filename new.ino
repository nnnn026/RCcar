/*
  RC 택시 통합 제어 + 초음파 센서 2개 (Arduino Uno R3)

  [핀 배치]
  --- 초음파 센서 (기존 배선, 변경 금지) ---
  D9  : TRIG_PIN  / D10 : ECHO_PIN   (센서 1)
  D5  : TRIG_PIN2 / D6  : ECHO_PIN2  (센서 2)

  --- RC 택시 (센서 핀과 겹쳐서 변경한 항목은 [변경] 표시) ---
  D2  : 앞쪽 왼쪽 LED (방향지시등)
  D4  : 앞쪽 오른쪽 LED (방향지시등)
  D3  : 뒤쪽 왼쪽 LED (방향지시등 + 브레이크등)   [변경: D5 -> D3]
  D8  : 뒤쪽 오른쪽 LED (방향지시등 + 브레이크등) [변경: D6 -> D8]
  D7  : 패시브 부저 모듈 신호 입력
  D11 : 조향 서보 신호                            [변경: D9 -> D11]
  D12 : 지붕 TAXI LED
  D0/D1: USB 시리얼 통신용으로 비워두기
  A4/A5: 추후 I2C 표시 장치용으로 예약 가능

  [시리얼 주의]
  RC 택시의 14바이트 바이너리 통신(115200)을 쓰므로 Serial.print를 추가하지 마세요.
  센서 거리값은 distance1Cm, distance2Cm 변수에 저장만 합니다. (-1 = 측정 실패)

  [LED 작동]
  - 왼쪽 방향지시등: 앞쪽 왼쪽 + 뒤쪽 왼쪽 동시 점멸.
  - 오른쪽 방향지시등: 앞쪽 오른쪽 + 뒤쪽 오른쪽 동시 점멸.
  - 비상등: 앞뒤 4개 동시 점멸.
  - 브레이크만: 뒤쪽 2개 계속 점등, 앞쪽은 꺼짐.
  - 브레이크 + 방향지시등: 선택한 쪽 앞뒤는 점멸, 반대쪽 뒤는 계속 점등.
  - 브레이크 + 비상등: 점멸 우선, 앞뒤 4개 모두 동시 점멸.
  - TAXI LED는 버튼 12로 독립 제어.
  LED에는 각각 330옴 저항 하나씩 사용하고 GND는 공통으로 연결합니다.
  모터, 서보, 고전류 등화/경적은 별도 전원과 적절한 구동 회로가 필요합니다.

  [버튼]
  1: 좌측 깜빡이 토글 / 2: 우측 깜빡이 토글
  3: 위쪽 D → N → R → P 방향으로 한 단계
  6: 아래쪽 P → R → N → D 방향으로 한 단계
     끝에서는 멈춥니다. 순환하지 않습니다. 시작은 N입니다.
  4: 빈차 → 예약 → 휴무 → 빈차
  5: 누르는 동안 경적
  9: 비상등 토글 / 10: 주차 브레이크 토글
  11: 계량 시작 → 금액 유지 → 초기화(미표시)
  12: 지붕 TAXI LED 토글
  7, 8, 13: 미할당

  [입력 가정]
  PC가 페달을 놓았을 때 0, 끝까지 밟았을 때 65535를 전송한다고 가정합니다.

  [통신]
  AA 55 + steer/brake/accelerator/buttons/pov 각 uint16 little-endian + 55 AA
  정상 프레임을 받으면 원래와 동일한 14바이트를 반환합니다.

  [주행 명령]
  motorCommand는 -1000~1000 범위의 내부 명령입니다.
  음수=후진, 0=구동 요청 없음, 양수=전진. 실제 PWM/속도/제동력이 아닙니다.
*/

#include <Arduino.h>
#include <Servo.h>

// ==================== 초음파 센서 핀 (변경 금지) ====================
const int TRIG_PIN = 9;
const int ECHO_PIN = 10;
const int TRIG_PIN2 = 5;
const int ECHO_PIN2 = 6;

// ==================== 사용자가 바꿀 설정 ====================
constexpr uint8_t FRONT_LEFT_LED_PIN = 2;
constexpr uint8_t FRONT_RIGHT_LED_PIN = 4;
constexpr uint8_t REAR_LEFT_LED_PIN = 3;    // 변경: 5 -> 3
constexpr uint8_t REAR_RIGHT_LED_PIN = 8;   // 변경: 6 -> 8
constexpr uint8_t HORN_PIN = 7;
constexpr uint8_t STEERING_PIN = 11;        // 변경: 9 -> 11
constexpr uint8_t TAXI_LED_PIN = 12;

// true: 패시브 부저용 tone() / false: 액티브 부저 모듈용 HIGH/LOW
constexpr bool PASSIVE_BUZZER = true;
constexpr unsigned int HORN_FREQUENCY = 1200;

constexpr uint8_t STEER_MIN_ANGLE = 45;
constexpr uint8_t STEER_CENTER_ANGLE = 90;
constexpr uint8_t STEER_MAX_ANGLE = 135;
constexpr bool REVERSE_STEERING = false;
constexpr bool REVERSE_BRAKE_PEDAL = false;
constexpr bool REVERSE_ACCELERATOR_PEDAL = false;

// 기어 배치는 위에서부터 P / R / N / D 입니다.
constexpr bool BUTTON_3_TOWARD_D = false;

constexpr uint16_t PEDAL_DEADZONE = 1000;
constexpr uint16_t BRAKE_THRESHOLD = 1000;
constexpr uint32_t BLINK_INTERVAL_MS = 500;
constexpr uint32_t LINK_TIMEOUT_MS = 500;
constexpr uint32_t FRAME_GAP_TIMEOUT_MS = 100;
constexpr uint32_t SHIFT_PAUSE_MS = 400;
constexpr uint32_t FARE_INTERVAL_MS = 60000;  // 1분마다 100원
constexpr uint32_t BASE_FARE = 4000;
constexpr uint32_t FARE_STEP = 100;

// 초음파 센서: 센서 하나를 이 간격마다 번갈아 측정 (신호 간섭 방지)
constexpr uint32_t SENSOR_INTERVAL_MS = 50;
constexpr unsigned long ECHO_TIMEOUT_US = 15000;  // 약 2.5m. 통신 수신 지연을 줄이기 위해 단축

// 실제 차량 속도가 아닌 내부 명령값입니다. 낮은 값부터 보정하세요.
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
enum class TaxiStatus : uint8_t { Available, Reserved, OffDuty };
enum class FareState : uint8_t { Hidden, Running, Frozen };
enum class TurnSignal : uint8_t { Off, Left, Right };

// Arduino IDE의 자동 함수 선언보다 사용자 정의 자료형을 먼저 알립니다.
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

Servo steeringServo;
Gear gear = Gear::N;
TaxiStatus taxiStatus = TaxiStatus::Available;
FareState fareState = FareState::Hidden;
TurnSignal turnSignal = TurnSignal::Off;
bool hazardEnabled = false;
bool parkingBrakeEnabled = false;
bool taxiLightEnabled = false;
bool blinkOn = false;
bool hornWasOn = false;
uint32_t lastBlinkMs = 0;
uint32_t lastShiftMs = 0;
uint32_t lastFareTickMs = 0;
uint32_t fareWon = 0;  // 요금 단위: 원
int16_t motorCommand = 0;

// 초음파 센서 상태
float distance1Cm = -1;   // 센서 1 거리(cm), 실패 시 -1
float distance2Cm = -1;   // 센서 2 거리(cm), 실패 시 -1
uint32_t lastSensorMs = 0;
bool sensorTurnIsFirst = true;

// ==================== 하드웨어 확정 후 채울 부분 ====================
void writeMotorOutput(int16_t command, bool brakeRequested) {
  // 아직 출력하지 않습니다. 실제 모터/ESC 핀도 지정하지 않았습니다.
  // analogWrite만 추가하거나 command를 바로 Servo 각도로 쓰면 안 됩니다.
  (void)command;
  (void)brakeRequested;
}

void writeTaxiDisplay(TaxiStatus status) {
  // Available=빈차, Reserved=예약, OffDuty=휴무.
  (void)status;
}

void writeFareDisplay(bool visible, uint32_t amountWon, bool running) {
  // visible=false이면 화면의 요금 부분을 지우도록 구현하세요.
  (void)visible;
  (void)amountWon;
  (void)running;
}

// ==================== 초음파 센서 ====================
// 거리(cm) 측정, 실패 시 -1
float measure(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long duration = pulseIn(echo, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1;
  return duration * 0.034 / 2.0;
}

// delay() 없이 센서 1, 2를 SENSOR_INTERVAL_MS마다 번갈아 측정합니다.
void updateSensors(uint32_t now) {
  if (now - lastSensorMs < SENSOR_INTERVAL_MS) return;
  lastSensorMs = now;
  if (sensorTurnIsFirst) distance1Cm = measure(TRIG_PIN, ECHO_PIN);
  else distance2Cm = measure(TRIG_PIN2, ECHO_PIN2);
  sensorTurnIsFirst = !sensorTurnIsFirst;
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
  } else if (fareState == FareState::Running) {
    fareState = FareState::Frozen;
  } else {
    fareState = FareState::Hidden;
    fareWon = 0;
  }
  writeFareDisplay(fareState != FareState::Hidden,
                   fareWon, fareState == FareState::Running);
}

void restartBlink(uint32_t now) {
  blinkOn = true;
  lastBlinkMs = now;
}

void changeGear(int8_t step, uint32_t now) {
  // 안전: 엑셀을 놓아야 변속됩니다. 끝단에서 다른 끝으로 순환하지 않습니다.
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
    // 좌우 버튼이 동시에 새로 눌리면 방향 선택은 바꾸지 않습니다.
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

  if (hasButton(pressed, 4)) {
    taxiStatus = static_cast<TaxiStatus>((static_cast<uint8_t>(taxiStatus) + 1) % 3);
    writeTaxiDisplay(taxiStatus);
  }
  if (hasButton(pressed, 10)) parkingBrakeEnabled = !parkingBrakeEnabled;
  if (hasButton(pressed, 11)) cycleFare(now);
  if (hasButton(pressed, 12)) taxiLightEnabled = !taxiLightEnabled;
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
    // 연결 직후/재연결 때는 N으로 복귀합니다.
    // 이미 누르고 있던 버튼은 새 누름으로 처리하지 않습니다.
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

  // 기존 PC 프로그램의 정상 프레임 반환 규격을 유지합니다.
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

  // 앞쪽 LED는 방향지시등/비상등 역할만 수행합니다.
  digitalWrite(FRONT_LEFT_LED_PIN, leftOn ? HIGH : LOW);
  digitalWrite(FRONT_RIGHT_LED_PIN, rightOn ? HIGH : LOW);

  // 뒤쪽 LED는 방향지시등과 브레이크등을 겸합니다.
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
  int angle = STEER_CENTER_ANGLE;
  if (linkHealthy) {
    const uint16_t steer = REVERSE_STEERING
        ? static_cast<uint16_t>(65535UL - receivedSteer) : receivedSteer;
    angle = STEER_MIN_ANGLE +
        static_cast<int>((static_cast<int32_t>(steer)
                         * (STEER_MAX_ANGLE - STEER_MIN_ANGLE)) / 65535L);
  }
  steeringServo.write(angle);

  const bool brakePressed = linkHealthy && receivedBrakePedal > BRAKE_THRESHOLD;
  digitalWrite(TAXI_LED_PIN, taxiLightEnabled ? HIGH : LOW);
  updateHorn(linkHealthy && hasButton(receivedButtons, 5));
  updateIndicators(now);

  motorCommand = calculateMotorCommand(now);
  writeMotorOutput(motorCommand, !linkHealthy || brakePressed);
}

void setup() {
  Serial.begin(115200);  // RC 택시 통신 속도 (기존 센서 코드의 9600에서 변경)

  // 초음파 센서 핀
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(TRIG_PIN2, OUTPUT);
  pinMode(ECHO_PIN2, INPUT);

  // RC 택시 출력 핀
  const uint8_t outputPins[] = {
    FRONT_LEFT_LED_PIN, FRONT_RIGHT_LED_PIN,
    REAR_LEFT_LED_PIN, REAR_RIGHT_LED_PIN, HORN_PIN, TAXI_LED_PIN
  };
  for (uint8_t i = 0; i < sizeof(outputPins) / sizeof(outputPins[0]); ++i) {
    digitalWrite(outputPins[i], LOW);
    pinMode(outputPins[i], OUTPUT);
  }
  steeringServo.attach(STEERING_PIN);
  steeringServo.write(STEER_CENTER_ANGLE);
  writeMotorOutput(0, true);
  writeTaxiDisplay(taxiStatus);
  writeFareDisplay(false, 0, false);
}

void loop() {
  // 수신이 많아도 다른 기능을 계속 갱신하도록 한 번에 최대 64바이트만 처리합니다.
  for (uint8_t i = 0; i < 64 && Serial.available() > 0; ++i) {
    receiveByte(static_cast<uint8_t>(Serial.read()), millis());
  }
  const uint32_t now = millis();
  checkConnection(now);
  updateFare(now);
  updateOutputs(now);
  updateSensors(now);
}
