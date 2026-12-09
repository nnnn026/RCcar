
const THRESHOLD = 5;
let distances = [null, null];

let btn, port, reader;
let audioBtn;

let osc = [];
const FREQS = [600, 1400];
let buffer = "";

// 경적 설정
const HORN_BUTTON_INDEX = 4; // 실제 버튼 번호 확인 필요
let hornOsc;
let hornOn = false;

function setup() {
  createCanvas(500, 360);
  textAlign(CENTER, CENTER);

  // 센서 경고음
  for (let i = 0; i < 2; i++) {
    const o = new p5.Oscillator(i === 0 ? 'square' : 'triangle');
    o.freq(FREQS[i]);
    o.amp(0);
    o.start();
    osc.push(o);
  }

  // 노트북 경적 소리
  hornOsc = new p5.Oscillator('sawtooth');
  hornOsc.freq(1200);
  hornOsc.amp(0);
  hornOsc.start();

  // 오디오 활성화
  audioBtn = createButton('소리 활성화');
  audioBtn.mousePressed(() => {
    userStartAudio();
    audioBtn.hide();
  });

  // 아두이노 연결
  btn = createButton('아두이노 연결');
  btn.mousePressed(connectSerial);
}

async function connectSerial() {
  userStartAudio();

  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 9600 });
  } catch (e) {
    console.error("연결 실패:", e);
    return;
  }

  btn.hide();

  const decoder = new TextDecoderStream();
  port.readable.pipeTo(decoder.writable);
  reader = decoder.readable.getReader();
  readNext();
}

function readNext() {
  reader.read().then(({ value, done }) => {
    if (done) return;

    buffer += value;
    const lines = buffer.split("\n");
    buffer = lines.pop();

    for (const l of lines) {
      const parts = l.trim().split(",");

      if (parts.length === 2) {
        for (let i = 0; i < 2; i++) {
          const v = parseFloat(parts[i]);
          distances[i] = (!isNaN(v) && v >= 0) ? v : null;
        }
      }
    }

    readNext();
  });
}

function isWarn(d) {
  return d !== null && d <= THRESHOLD;
}

function draw() {
  // =========================
  // 1. 센서 경고 상태
  // =========================
  const warn1 = isWarn(distances[0]);
  const warn2 = isWarn(distances[1]);
  const warn = warn1 || warn2;

  background(warn ? color(220, 40, 40) : 30);
  fill(255);

  textSize(36);

  for (let i = 0; i < 2; i++) {
    const d = distances[i];
    const label = "센서" + (i + 1) + ": " +
      (d === null ? "대기/범위 밖" : d.toFixed(1) + " cm");

    text(label, width / 2, height / 2 - 40 + i * 60);
  }

  textSize(20);

  let msg = "정상";

  if (warn1 && warn2) msg = "경고! 센서 1, 2 모두 가까워요";
  else if (warn1) msg = "경고! 센서 1이 가까워요";
  else if (warn2) msg = "경고! 센서 2가 가까워요";

  text(msg, width / 2, height / 2 + 100);

  // =========================
  // 2. 기존 센서 경고음
  // =========================
  const w = [warn1, warn2];
  const beepOn = frameCount % 30 < 15;
  const slot = floor(frameCount / 15) % 2;

  for (let i = 0; i < 2; i++) {
    let on = w[i] && beepOn;

    if (warn1 && warn2) on = (slot === i);

    osc[i].amp(on ? 0.3 : 0, 0.02);
  }

  // =========================
  // 3. Thrustmaster 버튼 감지
  // =========================
  const pads = navigator.getGamepads();
  let hornPressed = false;
  let controllerFound = false;
  let pressedLabel = "없음";

  for (const pad of pads) {
    if (!pad || !pad.connected) continue;

    controllerFound = true;

    for (let i = 0; i < pad.buttons.length; i++) {
      if (pad.buttons[i].pressed) {
        pressedLabel = "버튼 " + (i + 1);

        if (i === HORN_BUTTON_INDEX) {
          hornPressed = true;
        }
      }
    }
  }

  // =========================
  // 4. 노트북 경적 출력
  // =========================
  if (hornPressed !== hornOn) {
    hornOsc.amp(hornPressed ? 0.2 : 0, 0.03);
    hornOn = hornPressed;
  }

  // =========================
  // 5. 컨트롤러 상태 표시
  // =========================
  textSize(14);

  text(
    controllerFound ? "휠 연결됨" : "휠 연결 대기",
    width / 2,
    25
  );

  text(
    "눌린 버튼: " + pressedLabel,
    width / 2,
    320
  );

  if (hornOn) {
    fill(255, 100, 100);
    textSize(22);
    text("HONK!", width / 2, 290);
  }
}
