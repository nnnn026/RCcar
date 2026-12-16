/*
  ==============================================================================
  [프로젝트 개요] RC 택시 통합 제어 시스템 — Arduino Uno R3
  ==============================================================================
  1. 전체 동작 흐름 (PPT 시스템 구성도 참고용)
     [PC 레이싱 휠] --(USB 시리얼 14바이트 패킷)--> [Arduino Uno R3]
                                                       ├─ 조향 서보 (D9): 바퀴 좌우 각도 제어 (45~135도)
                                                       ├─ 구동 서보 (D3): 전진(D)/후진(R)/정지(P,N) 및 가감속 램프 제어
                                                       ├─ 등화 장치 (D2,4,5,6): 좌/우 방향지시등 및 브레이크등
                                                       ├─ 요금 미터기 (A4,A5 / I2C LCD): 기본요금 및 시간당 주행 요금 표시
                                                       └─ 지붕 표시등 (D8,10,11 / OLED): 택시 상태(빈차/예약/운행중/휴무) 표시

  2. 버튼 매핑 (레이싱 휠 입력)
     - 버튼 1 / 2 : 좌측 / 우측 깜빡이 토글
     - 버튼 3 / 6 : 기어 변속 (P ↔ R ↔ N ↔ D)
     - 버튼 4     : 지붕 택시 상태 순환 (빈차 → 예약 → 운행중 → 휴무)
     - 버튼 10    : 주차 브레이크 ON/OFF (ON 시 최고 속도 제한)
     - 버튼 11    : 택시 미터기 제어 (계량 시작 → 금액 정지 → 초기화)
     - 버튼 12    : 지붕 OLED 전원 ON/OFF

  3. 통신 프로토콜 (14바이트 바이너리 프레임)
     - 구조: [시작 2B: AA 55] + [조향 2B] + [브레이크 2B] + [엑셀 2B] + [버튼 2B] + [POV 2B] + [끝 2B: 55 AA]
     - 특징: 정상 수신 시 PC로 동일한 14바이트를 에코(Echo) 반환하여 통신 상태 확인
  ==============================================================================
*/

#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <U8g2lib.h>

// ==============================================================================
//  1. 하드웨어 핀 맵핑 (Arduino Uno R3)
// ==============================================================================
// D0(RX), D1(TX) : PC와의 USB 시리얼 통신 전용 (핀 연결 금지)
constexpr uint8_t FRONT_LEFT_LED_PIN  = 2;   // 전방 좌측 방향지시등 LED
constexpr uint8_t DRIVE_SERVO_PIN     = 3;   // 구동용 360도 연속회전 서보 (전진/후진/속도)
constexpr uint8_t FRONT_RIGHT_LED_PIN = 4;   // 전방 우측 방향지시등 LED
constexpr uint8_t REAR_LEFT_LED_PIN   = 5;   // 후방 좌측 LED (깜빡이 + 브레이크등 겸용)
constexpr uint8_t REAR_RIGHT_LED_PIN  = 6;   // 후방 우측 LED (깜빡이 + 브레이크등 겸용)
constexpr uint8_t OLED_RES_PIN        = 8;   // 지붕 2.42인치 OLED 리셋(RES) 핀
constexpr uint8_t STEERING_PIN        = 9;   // 조향용 180도 서보 (앞바퀴 좌우 회전)
constexpr uint8_t OLED_SDA_PIN        = 10;  // 지붕 OLED 데이터(SDA) 핀 (소프트웨어 I2C)
constexpr uint8_t OLED_SCL_PIN        = 11;  // 지붕 OLED 클럭(SCL) 핀 (소프트웨어 I2C)
// A4(SDA), A5(SCL) : 요금 표시용 16x2 캐릭터 LCD (하드웨어 I2C)

constexpr uint8_t LCD_ADDRESS = 0x27;        // I2C LCD 모듈 고유 주소

// ==============================================================================
//  2. 주행 및 시스템 파라미터 설정
// ==============================================================================
// ---- [조향 제어 설정] ----
constexpr uint8_t STEER_MIN_ANGLE    = 45;     // 좌회전 최대 각도
constexpr uint8_t STEER_CENTER_ANGLE = 90;     // 정면 직진 각도
constexpr uint8_t STEER_MAX_ANGLE    = 135;    // 우회전 최대 각도
constexpr bool REVERSE_STEERING      = false;  // 조향 방향 반전 여부

// ---- [페달 입력 및 데드존 설정] ----
constexpr bool REVERSE_BRAKE_PEDAL       = false;
constexpr bool REVERSE_ACCELERATOR_PEDAL = false;
constexpr uint16_t PEDAL_DEADZONE        = 1000; // 페달 미세 떨림 무시 구간 (0~65535 중 1000 이하 무시)
constexpr uint16_t BRAKE_THRESHOLD       = 1000; // 브레이크 작동 인식 기준값

// ---- [기어 변속 설정] ----
constexpr bool BUTTON_3_TOWARD_D  = false;     // false: 버튼3(P방향 상단), 버튼6(D방향 하단)
constexpr uint32_t SHIFT_PAUSE_MS = 400;       // 기어 변경 직후 변속기 보호용 일시 정지 시간(0.4초)

// ---- [등화 및 택시 요금 설정] ----
constexpr uint32_t BLINK_INTERVAL_MS = 500;    // 깜빡이 점멸 주기 (0.5초)
constexpr uint32_t FARE_INTERVAL_MS  = 60000;  // 요금 추가 주기 (60초 = 1분)
constexpr uint32_t BASE_FARE         = 4000;   // 기본 요금 (4,000원)
constexpr uint32_t FARE_STEP         = 100;    // 시간당 추가 요금 (100원)

// ---- [구동 모터 출력 및 부드러운 가감속(램프) 설정] ----
constexpr int16_t MAX_DRIVE_COMMAND   = 200;   // 일반 주행 시 최대 출력 명령값
constexpr int16_t PARKING_COMMAND_MAX = 50;    // 주차 브레이크 체결 시 제한 출력값 (25% 속도)
constexpr uint32_t RAMP_INTERVAL_MS   = 10;    // 가감속 램프 갱신 주기 (10ms)
constexpr int16_t RAMP_STEP           = 15;    // 10ms당 최대 속도 변화량 (급출발·전류 피크 방지)

static_assert(MAX_DRIVE_COMMAND > 0 && MAX_DRIVE_COMMAND <= 1000, "Invalid max drive command");
static_assert(PARKING_COMMAND_MAX > 0 && PARKING_COMMAND_MAX <= MAX_DRIVE_COMMAND, "Invalid parking command limit");

// ---- [구동 서보 PWM 펄스 설정] ----
constexpr uint16_t DRIVE_STOP_US = 1500;       // 연속회전 서보 정지 기준 펄스 (1500µs = 중립)
constexpr uint16_t DRIVE_SPAN_US = 300;        // 최대 가속 시 펄스 변화폭 (전진 1800µs / 후진 1200µs)
constexpr bool REVERSE_DRIVE     = false;      // 구동 모터 회전 방향 반전 여부

// ---- [시리얼 통신 및 안전 타임아웃 설정] ----
constexpr uint8_t START_MARKER[2]      = {0xAA, 0x55}; // 패킷 시작 식별자
constexpr uint8_t END_MARKER[2]        = {0x55, 0xAA}; // 패킷 종료 식별자
constexpr size_t PAYLOAD_SIZE          = 10;           // 실제 제어 데이터 크기 (5개 항목 × 2바이트)
constexpr uint16_t BUTTON_MASK         = 0x1FFF;       // 유효 버튼 비트 마스크 (1~13번 버튼)
constexpr uint32_t LINK_TIMEOUT_MS     = 1000;         // 1초 이상 통신 끊김 시 비상 정지 및 P기어 전환
constexpr uint32_t FRAME_GAP_TIMEOUT_MS = 100;         // 패킷 수신 중 바이트 간 최대 지연 허용 시간

// ==============================================================================
//  3. 상태 열거형(Enum) 정의 — 코드 가독성 및 상태 머신 관리
// ==============================================================================
enum class ReceiveState : uint8_t {          // 시리얼 패킷 파싱 상태 단계
  WaitForStartFirst, WaitForStartSecond, ReadPayload,
  WaitForEndFirst, WaitForEndSecond
};
enum class Gear : uint8_t { P, R, N, D };      // 변속기 기어 (파킹, 후진, 중립, 주행)
enum class TaxiStatus : uint8_t {              // 지붕 표시등 상태
  Available, Reserved, InService, OffDuty      // 빈차, 예약, 운행중, 휴무
};
enum class FareState : uint8_t {               // 요금 미터기 상태
  Hidden, Running, Frozen                      // 대기(숨김), 계량중, 요금고정(정산)
};
enum class TurnSignal : uint8_t {              // 방향지시등 상태
  Off, Left, Right
};

// ==============================================================================
//  4. 전역 상태 변수
// ==============================================================================
// ---- 통신 상태 ----
ReceiveState receiveState = ReceiveState::WaitForStartFirst;
uint8_t payload[PAYLOAD_SIZE];
size_t payloadIndex   = 0;
uint32_t lastByteMs   = 0;
uint32_t lastPacketMs = 0;
bool linkHealthy      = false;                 // PC와의 통신 정상 연결 여부

// ---- PC로부터 수신된 조작 값 ----
uint16_t receivedSteer            = 32768;     // 핸들 조향 값 (0 ~ 65535, 중앙 32768)
uint16_t receivedBrakePedal       = 0;         // 브레이크 페달 값 (0 ~ 65535)
uint16_t receivedAcceleratorPedal = 0;         // 엑셀 페달 값 (0 ~ 65535)
uint16_t receivedButtons          = 0;         // 현재 눌린 버튼 비트열
uint16_t receivedPov              = 0xFFFF;    // 십자키(POV) 값
uint16_t previousButtons          = 0;         // 이전 프레임 버튼 상태 (버튼 누름 엣지 검출용)

// ---- 차량 주행 상태 ----
Gear gear                = Gear::P;            // 현재 기어 (초기값: P 파킹)
bool acceleratorReleased = false;              // 안전장치: 연결 직후 엑셀 페달이 0이었는지 확인
bool parkingBrakeEnabled = false;              // 주차 브레이크 체결 여부
uint32_t lastShiftMs     = 0;                  // 마지막 기어 변속 시각
int16_t motorCommand     = 0;                  // 계산된 목표 모터 명령값 (-200 ~ +200)

// ---- 등화 상태 ----
TurnSignal turnSignal = TurnSignal::Off;
bool blinkOn          = false;
uint32_t lastBlinkMs  = 0;

// ---- 택시 영업 및 요금 상태 ----
TaxiStatus taxiStatus   = TaxiStatus::Available;
FareState fareState     = FareState::Hidden;
bool taxiLightEnabled   = true;                // 지붕 OLED 켜짐/꺼짐 상태
uint32_t lastFareTickMs = 0;
uint32_t fareWon        = 0;                   // 현재 누적 요금 (원)

// ---- 하드웨어 제어 객체 ----
Servo steeringServo;
Servo driveServo;
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);
U8G2_SSD1309_128X64_NONAME2_1_SW_I2C oled(U8G2_R0, OLED_SCL_PIN, OLED_SDA_PIN, OLED_RES_PIN);

// ==============================================================================
//  5. 디스플레이 제어 (요금 LCD & 지붕 OLED)
// ==============================================================================
// LCD 특정 줄에 16칸 공백 패딩을 적용해 잔상 없이 문자열 출력 (RAM 문자열용)
void lcdPrintLine(uint8_t row, const char* text) {
  char line[17];
  snprintf_P(line, sizeof(line), PSTR("%-16s"), text);
  lcd.setCursor(0, row);
  lcd.print(line);
}

// 위 함수의 플래시 메모리(F 매크로) 전용 오버로딩 — 아두이노 Uno SRAM 절약 목적
void lcdPrintLine(uint8_t row, const __FlashStringHelper* text) {
  char line[17];
  snprintf_P(line, sizeof(line), PSTR("%-16S"), text);
  lcd.setCursor(0, row);
  lcd.print(line);
}

// 요금 미터기 상태(대기 / 계량중 / 정산)에 맞춰 LCD 2줄 화면 갱신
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

// 지붕 2.42인치 OLED에 택시 영업 상태(EMPTY / RESERVED / ON TRIP / OFF DUTY) 그리기
void drawRoofDisplay() {
  if (!taxiLightEnabled) return;
  const char* text =
      taxiStatus == TaxiStatus::Available ? "EMPTY" :
      taxiStatus == TaxiStatus::Reserved  ? "RESERVED" :
      taxiStatus == TaxiStatus::InService ? "ON TRIP" : "OFF DUTY";

  oled.firstPage();
  do {
    oled.drawFrame(2, 2, 124, 60);                                  // 외곽 테두리 박스
    oled.setFont(u8g2_font_6x12_tr);
    oled.drawStr((128 - oled.getStrWidth("TAXI")) / 2, 15, "TAXI"); // 상단 "TAXI" 중앙 정렬
    oled.setFont(u8g2_font_helvB14_tr);
    oled.drawStr((128 - oled.getStrWidth(text)) / 2, 45, text);     // 중앙 영업 상태 텍스트
  } while (oled.nextPage());
}

// 지붕 OLED 화면 전원 절전 모드 ON/OFF 전환
void updateRoofDisplayPower() {
  oled.setPowerSave(taxiLightEnabled ? 0 : 1);
  drawRoofDisplay();
}

void writeTaxiDisplay(TaxiStatus status) {
  (void)status;
  drawRoofDisplay();
}

// ==============================================================================
//  6. 택시 요금 계산 로직
// ==============================================================================
// 계량 중(Running)일 때 1분(FARE_INTERVAL_MS) 경과마다 100원씩 자동 가산
void updateFare(uint32_t now) {
  if (fareState != FareState::Running) return;
  const uint32_t ticks = (now - lastFareTickMs) / FARE_INTERVAL_MS;
  if (ticks == 0) return;
  fareWon += ticks * FARE_STEP;
  lastFareTickMs += ticks * FARE_INTERVAL_MS;
  writeFareDisplay(true, fareWon, true);
}

// 버튼 11 입력 시 미터기 상태 순환: [계량 시작(운행중)] → [요금 정지] → [초기화(빈차)]
void cycleFare(uint32_t now) {
  updateFare(now);
  if (fareState == FareState::Hidden) {
    fareState = FareState::Running;
    fareWon = BASE_FARE;
    lastFareTickMs = now;
    taxiStatus = TaxiStatus::InService;   // 계량 시작 시 지붕 표시등도 '운행중'으로 자동 연동
    writeTaxiDisplay(taxiStatus);
  } else if (fareState == FareState::Running) {
    fareState = FareState::Frozen;        // 도착 후 최종 요금 확인용 일시정지
  } else {
    fareState = FareState::Hidden;
    fareWon = 0;
    taxiStatus = TaxiStatus::Available;   // 초기화 시 지붕 표시등도 '빈차'로 자동 연동
    writeTaxiDisplay(taxiStatus);
  }
  writeFareDisplay(fareState != FareState::Hidden,
                   fareWon, fareState == FareState::Running);
}

// ==============================================================================
//  7. 입력 데이터 정규화 (버튼 & 페달)
// ==============================================================================
// 16비트 버튼 데이터에서 특정 번호(1~13번) 버튼이 눌렸는지 확인
bool hasButton(uint16_t bits, uint8_t number) {
  if (number < 1 || number > 13) return false;
  return (bits & (static_cast<uint16_t>(1) << (number - 1))) != 0;
}

// 페달 하드웨어 특성에 따른 입력값 반전 처리
uint16_t normalizePedal(uint16_t raw, bool reversed) {
  return reversed ? static_cast<uint16_t>(65535UL - raw) : raw;
}

// 엑셀 페달 원시값(0~65535)에서 데드존을 제거하고 0~1000 단계의 정밀 가속도로 변환
uint16_t acceleratorLevel() {
  if (receivedAcceleratorPedal <= PEDAL_DEADZONE) return 0;
  return static_cast<uint16_t>(
      (static_cast<uint32_t>(receivedAcceleratorPedal) - PEDAL_DEADZONE)
      * 1000UL / (65535UL - PEDAL_DEADZONE));
}

// ==============================================================================
//  8. 기어 변속 제어
// ==============================================================================
// 엑셀을 완전히 뗀 상태(0)에서만 P ↔ R ↔ N ↔ D 순차 변속 허용
void changeGear(int8_t step, uint32_t now) {
  if (acceleratorLevel() != 0) return;
  int8_t next = static_cast<int8_t>(gear) + step;
  if (next < 0 || next > 3 || next == static_cast<int8_t>(gear)) return;
  gear = static_cast<Gear>(next);
  lastShiftMs = now;
}

// ==============================================================================
//  9. 등화 장치 제어 (방향지시등 & 브레이크등)
// ==============================================================================
void restartBlink(uint32_t now) {
  blinkOn = true;
  lastBlinkMs = now;
}

// 앞/뒤 깜빡이 점멸 및 후미등 브레이크 연동 제어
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

  const bool leftOn       = (turnSignal == TurnSignal::Left)  && blinkOn;
  const bool rightOn      = (turnSignal == TurnSignal::Right) && blinkOn;
  const bool brakePressed = linkHealthy && receivedBrakePedal > BRAKE_THRESHOLD;

  // 전방 LED: 순수 방향지시등으로만 동작
  digitalWrite(FRONT_LEFT_LED_PIN, leftOn ? HIGH : LOW);
  digitalWrite(FRONT_RIGHT_LED_PIN, rightOn ? HIGH : LOW);

  // 후방 LED: 브레이크를 밟으면 상시 점등, 평소에는 방향지시등으로 점멸
  digitalWrite(REAR_LEFT_LED_PIN, (brakePressed || leftOn) ? HIGH : LOW);
  digitalWrite(REAR_RIGHT_LED_PIN, (brakePressed || rightOn) ? HIGH : LOW);
}

// ==============================================================================
//  11. 구동 서보 출력 제어 (가감속 램프 및 PWM 변환)
// ==============================================================================
// 목표 명령값(targetCommand)을 서보 PWM 펄스(µs)로 변환하여 출력
// - 가감속 램프: 급출발 방지 및 모터 돌입 전류 보호를 위해 10ms당 15씩 서서히 추종
// - 비상 정지(emergencyStop): 브레이크 입력이나 통신 단절 시 지연 없이 즉시 정지(1500µs)
void writeMotorOutput(int16_t targetCommand, bool emergencyStop, uint32_t now) {
  static int16_t currentCommand = 0;
  static uint32_t lastRampMs    = 0;

  if (emergencyStop) {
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

// 현재 기어, 페달 입력, 안전 조건을 종합하여 목표 구동 명령값(-200 ~ +200) 산출
int16_t calculateMotorCommand(uint32_t now) {
  if (!linkHealthy || !acceleratorReleased) return 0; // 통신 끊김 또는 초기 엑셀 안전 잠금 시 정지
  if (receivedBrakePedal > BRAKE_THRESHOLD) return 0; // 브레이크 우선 정지
  if (gear == Gear::P || gear == Gear::N) return 0;   // 파킹/중립 기어 시 정지
  if (now - lastShiftMs < SHIFT_PAUSE_MS) return 0;   // 변속 직후 0.4초간 정지

  const uint16_t accelerator = acceleratorLevel();
  const int16_t limit = parkingBrakeEnabled ? PARKING_COMMAND_MAX : MAX_DRIVE_COMMAND;
  const int16_t magnitude =
      static_cast<int16_t>((static_cast<int32_t>(limit) * accelerator) / 1000L);

  return gear == Gear::R ? -magnitude : magnitude;    // D 기어: 양수(전진), R 기어: 음수(후진)
}

// ==============================================================================
//  12. 버튼 이벤트 디스패처 (버튼 눌림 순간 1회 실행)
// ==============================================================================
void handleButtonEdges(uint16_t pressed, uint32_t now) {
  // 버튼 1, 2: 좌/우 깜빡이 켜기/끄기
  const bool left  = hasButton(pressed, 1);
  const bool right = hasButton(pressed, 2);
  if (left != right) {
    const TurnSignal selected = left ? TurnSignal::Left : TurnSignal::Right;
    turnSignal = (turnSignal == selected) ? TurnSignal::Off : selected;
    restartBlink(now);
  }

  // 버튼 3, 6: 기어 위/아래 변속
  const bool shift3 = hasButton(pressed, 3);
  const bool shift6 = hasButton(pressed, 6);
  if (shift3 != shift6) {
    int8_t step = shift3 ? 1 : -1;
    if (!BUTTON_3_TOWARD_D) step = -step;
    changeGear(step, now);
  }

  // 버튼 4: 택시 지붕 상태 수동 순환 (빈차 → 예약 → 운행중 → 휴무)
  if (hasButton(pressed, 4)) {
    taxiStatus = static_cast<TaxiStatus>((static_cast<uint8_t>(taxiStatus) + 1) % 4);
    writeTaxiDisplay(taxiStatus);
  }

  // 버튼 10: 주차 브레이크 토글
  if (hasButton(pressed, 10)) parkingBrakeEnabled = !parkingBrakeEnabled;

  // 버튼 11: 요금 미터기 시작/정지/초기화
  if (hasButton(pressed, 11)) cycleFare(now);

  // 버튼 12: 지붕 OLED 전원 ON/OFF
  if (hasButton(pressed, 12)) {
    taxiLightEnabled = !taxiLightEnabled;
    updateRoofDisplayPower();
  }
}

// ==============================================================================
//  13. 시리얼 패킷 수신기 및 통신 감시 (페일세이프)
// ==============================================================================
// 리틀 엔디언(Little-Endian) 2바이트를 16비트 정수로 조립
uint16_t readUint16LE(const uint8_t* data) {
  return static_cast<uint16_t>(data[0]) |
         (static_cast<uint16_t>(data[1]) << 8);
}

// 검증 완료된 10바이트 페이로드를 해석하여 시스템 상태 업데이트 후 PC로 에코 반환
void acceptPacket(uint32_t now) {
  const bool reconnecting = !linkHealthy || (now - lastPacketMs > LINK_TIMEOUT_MS);
  receivedSteer            = readUint16LE(&payload[0]);
  receivedBrakePedal       = normalizePedal(readUint16LE(&payload[2]), REVERSE_BRAKE_PEDAL);
  receivedAcceleratorPedal = normalizePedal(readUint16LE(&payload[4]), REVERSE_ACCELERATOR_PEDAL);
  receivedButtons          = readUint16LE(&payload[6]) & BUTTON_MASK;
  receivedPov              = readUint16LE(&payload[8]);

  linkHealthy  = true;
  lastPacketMs = now;
  updateFare(now);

  if (reconnecting) {
    // 통신 재연결 시 안전을 위해 기어를 P로 초기화하고 급발진 방지 잠금 확인
    gear                = Gear::P;
    lastShiftMs         = now;
    previousButtons     = receivedButtons;
    acceleratorReleased = (acceleratorLevel() == 0);
  } else {
    // 직전 프레임 대비 새로 눌린 버튼(Rising Edge)만 추출해 이벤트 실행
    const uint16_t pressed = receivedButtons & static_cast<uint16_t>(~previousButtons);
    previousButtons = receivedButtons;
    handleButtonEdges(pressed, now);
  }

  if (acceleratorLevel() == 0) acceleratorReleased = true;

  // PC 측 통신 확인용 14바이트 원본 프레임 에코 전송
  Serial.write(START_MARKER, 2);
  Serial.write(payload, PAYLOAD_SIZE);
  Serial.write(END_MARKER, 2);
}

// 1바이트씩 들어오는 시리얼 스트림에서 [AA 55 ... 55 AA] 프레임을 찾아내는 상태 머신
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

// 통신 단절 감시 (페일세이프): 1초 이상 패킷 미수신 시 강제 정지 및 P기어 전환
void checkConnection(uint32_t now) {
  if (!linkHealthy || now - lastPacketMs <= LINK_TIMEOUT_MS) return;
  linkHealthy     = false;
  gear            = Gear::P;
  receivedButtons = 0;
  motorCommand    = 0;
  receiveState    = ReceiveState::WaitForStartFirst;
  payloadIndex    = 0;
}

// ==============================================================================
//  14. 전체 액추에이터 출력 통합 실행
// ==============================================================================
void updateOutputs(uint32_t now) {
  // 1. 조향 서보 제어 (수신값 0~65535 → 45~135도 매핑, 통신 끊김 시 90도 직진 복귀)
  int val = STEER_CENTER_ANGLE;
  if (linkHealthy) {
    const uint16_t steer = REVERSE_STEERING
        ? static_cast<uint16_t>(65535UL - receivedSteer) : receivedSteer;
    val = map(steer, 0, 65535, STEER_MIN_ANGLE, STEER_MAX_ANGLE);
  }
  steeringServo.write(val);

  // 2. 방향지시등 및 브레이크등 LED 제어
  const bool brakePressed = linkHealthy && receivedBrakePedal > BRAKE_THRESHOLD;
  updateIndicators(now);

  // 3. 구동 서보 속도 및 방향 제어
  motorCommand = calculateMotorCommand(now);
  writeMotorOutput(motorCommand, !linkHealthy || brakePressed, now);
}

// ==============================================================================
//  15. 메인 초기화(setup) 및 무한 루프(loop)
// ==============================================================================
void setup() {
  Serial.begin(115200); // PC와 초당 115,200비트 속도로 고속 바이너리 통신 시작

  // LED 핀 출력 모드 설정 및 초기 소등
  const uint8_t outputPins[] = {
    FRONT_LEFT_LED_PIN, FRONT_RIGHT_LED_PIN,
    REAR_LEFT_LED_PIN, REAR_RIGHT_LED_PIN
  };
  for (uint8_t i = 0; i < sizeof(outputPins) / sizeof(outputPins[0]); ++i) {
    digitalWrite(outputPins[i], LOW);
    pinMode(outputPins[i], OUTPUT);
  }

  // 조향 및 구동 서보 초기화 (안전을 위해 중립/정지 상태로 시작)
  steeringServo.attach(STEERING_PIN);
  steeringServo.write(STEER_CENTER_ANGLE);
  driveServo.attach(DRIVE_SERVO_PIN);
  writeMotorOutput(0, true, millis());

  // 요금 LCD 및 지붕 OLED 디스플레이 초기화
  lcd.init();
  lcd.backlight();
  oled.begin();
  oled.setPowerSave(0);

  writeFareDisplay(false, 0, false);
  writeTaxiDisplay(taxiStatus);
}

void loop() {
  // 1단계: 시리얼 버퍼에 도착한 패킷 데이터 읽기 (한 루프당 최대 64바이트 처리)
  for (uint8_t i = 0; i < 64 && Serial.available() > 0; ++i) {
    receiveByte(static_cast<uint8_t>(Serial.read()), millis());
  }

  // 2단계: 현재 시각 기준으로 통신 상태 감시, 요금 계산, 모터·LED 최종 출력 갱신
  const uint32_t now = millis();
  checkConnection(now);
  updateFare(now);
  updateOutputs(now);
}
