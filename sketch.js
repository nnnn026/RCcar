const THRESHOLD = 5;   // 경고 기준(cm), 두 센서 동일
let distances = [null, null];
let  btn, port, reader;
let osc = [];            // 센서별 오실레이터
const FREQS = [600, 1400];   // 센서1: 낮은 음, 센서2: 높은 음
let buffer = "";

function setup() {
  createCanvas(500, 300);
  textAlign(CENTER, CENTER);
  for (let i = 0; i < 2; i++) {
  const o = new p5.Oscillator(i === 0 ? 'square' : 'triangle');
  o.freq(FREQS[i]);
  o.amp(0);
  o.start();
  osc.push(o);
}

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
          // -1은 측정 실패라서 null 처리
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
  const warn1 = isWarn(distances[0]);
  const warn2 = isWarn(distances[1]);
  const warn = warn1 || warn2;
  background(warn ? color(220, 40, 40) : 30);
  fill(255);

  textSize(36);
  for (let i = 0; i < 2; i++) {
    const d = distances[i];
    const label = "센서" + (i + 1) + ": " + (d === null ? "대기/범위 밖" : d.toFixed(1) + " cm");
    text(label, width / 2, height / 2 - 40 + i * 60);
  }

  textSize(20);
  let msg = "정상";
  if (warn1 && warn2) msg = "경고! 센서 1, 2 모두 가까워요";
  else if (warn1) msg = "경고! 센서 1이 가까워요";
  else if (warn2) msg = "경고! 센서 2가 가까워요";
  text(msg, width / 2, height / 2 + 100);

  const w = [warn1, warn2];
const beepOn = frameCount % 30 < 15;
const slot = floor(frameCount / 15) % 2;

for (let i = 0; i < 2; i++) {
  let on = w[i] && beepOn;
  if (warn1 && warn2) on = (slot === i);
  osc[i].amp(on ? 0.3 : 0, 0.02);
}

}
