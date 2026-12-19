const tracks = {
  hrc2026: ["Sa bàn HRC 2026", "Sa bàn 4000 × 3000 mm: 2 cua R175, đảo màu 350 mm, 3 lục giác 400 mm, bánh răng R231 + mất line, vòng R218, 4 nhánh STOP, HUST 720 mm, 3 gờ giảm tốc và ô Finish 300 × 300 mm."],
  straight: ["Thẳng 1 m", "Đoạn thẳng từ vị trí xuất phát đến mốc cách 1 m."],
  curve: ["Cua R100", "Cua phải 90° có bán kính 100 mm và mốc sau cua."],
  hexagon: ["3 lục giác", "Ba lục giác liên tiếp, mỗi hình dài 400 mm."],
  left90: ["Trái 90°", "Cua trái sau đoạn thẳng dài 1.045 m."],
  right90: ["Phải 90°", "Cua phải sau đoạn thẳng dài 1.045 m."],
  corner: ["Góc nhọn", "Góc trong 60° với mốc trên đoạn ra."],
  cross: ["Ngã tư", "Hai line giao nhau vuông góc."],
  gap: ["Đứt line", "Line bị ngắt một đoạn 100 mm giữa sa bàn."],
  finish: ["Ô đích", "Xe tiến vào ô tối mô phỏng có kích thước 400 × 300 mm."],
};

const elements = Object.fromEntries([
  "tracks", "track-title", "track-description", "board", "run-state", "conn", "arm-state",
  "play", "play-label", "step", "reset", "playback-rate", "timeline", "clock", "live-log",
  "settings", "settings-note", "kp", "ki", "kd", "speed", "pivot", "bump",
  "sensor-bits", "left", "right", "left-meter", "right-meter",
  "error", "distance", "line", "t-pwm", "t-vel", "t-bump", "t-gear", "t-mode", "stop",
  "cmd-form", "command", "reply", "apply-all", "load-get", "checkpoint-key", "alert",
].map(id => [id, document.getElementById(id)]));

const fields = {
  kp: elements.kp,
  ki: elements.ki,
  kd: elements.kd,
  speed: elements.speed,
  pivot: elements.pivot,
  bump: elements.bump,
};
const settingsInputs = Object.values(fields);
const trackButtons = [...elements.tracks.querySelectorAll("button")];
const bitCells = [...elements["sensor-bits"].children];
const ctx = elements.board.getContext("2d");
const fixed = new Intl.NumberFormat("vi-VN", { minimumFractionDigits: 2, maximumFractionDigits: 2 });
const integer = new Intl.NumberFormat("vi-VN", { maximumFractionDigits: 0 });

let config;
let run;
let selected = "hrc2026";
let index = 0;
let elapsed = 0;
let started = false;
let manualArmed = false;
let playing = false;
let busy = false;
let tuningChanged = false;
let lastTimestamp = 0;
let animation;

function drawLabel(text, x, y, color = "#526782") {
  ctx.fillStyle = color;
  const displayWidth = Math.max(1, elements.board.clientWidth || 720);
  const fontSize = Math.max(17, 10 * elements.board.width / displayWidth);
  ctx.font = `700 ${fontSize}px system-ui, sans-serif`;
  ctx.fillText(text, x, y);
}

function drawSurface(track) {
  if (elements.board.width !== track.width || elements.board.height !== track.height) {
    elements.board.width = track.width;
    elements.board.height = track.height;
    elements.board.style.aspectRatio = `${track.width} / ${track.height}`;
  }
  ctx.fillStyle = "#f8fafd";
  ctx.fillRect(0, 0, track.width, track.height);
  ctx.fillStyle = "#d7e1ee";
  const gridStep = track.width > 2400 ? 100 : (track.width > 1600 ? 50 : 25);
  for (let x = gridStep; x < track.width; x += gridStep) {
    for (let y = gridStep; y < track.height; y += gridStep) {
      ctx.fillRect(x, y, 2, 2);
    }
  }
  ctx.strokeStyle = "#e0e8f1";
  ctx.lineWidth = 2;
  ctx.strokeRect(24, 24, track.width - 48, track.height - 48);
  ctx.lineWidth = track.lineWidth;
  ctx.lineCap = "round";
  ctx.lineJoin = "round";
  ctx.strokeStyle = "#27384d";
  for (const path of track.paths) {
    ctx.beginPath();
    ctx.moveTo(...path[0]);
    for (const point of path.slice(1)) ctx.lineTo(...point);
    ctx.stroke();
  }
  for (const [cx, cy, length, width, angle, lineW] of (track.invertedZones || [])) {
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(angle);
    ctx.fillStyle = "#27384d";
    ctx.fillRect(-length / 2, -width / 2, length, width);
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = lineW || track.lineWidth;
    ctx.lineCap = "butt";
    ctx.beginPath();
    ctx.moveTo(-length / 2, 0);
    ctx.lineTo(length / 2, 0);
    ctx.stroke();
    ctx.restore();
    drawLabel("ĐẢO MÀU", cx - 190, cy - 110, "#27384d");
  }
  for (const [x, y, width, height] of (track.zones || [])) {
    ctx.fillStyle = "#27384d";
    ctx.fillRect(x, y, width, height);
    drawLabel("Ô ĐÍCH · 400 × 300 mm", x + 22, y + 36, "#deebfc");
  }
  for (const [x, y, width, height, angle = 0, label = "START / FINISH"] of (track.boxes || [])) {
    ctx.save();
    ctx.translate(x + width / 2, y + height / 2);
    ctx.rotate(angle);
    ctx.fillStyle = "#ffffff";
    ctx.fillRect(-width / 2, -height / 2, width, height);
    ctx.strokeStyle = "#27384d";
    ctx.lineWidth = 4;
    ctx.strokeRect(-width / 2, -height / 2, width, height);
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    const displayWidth = Math.max(1, elements.board.clientWidth || 720);
    const fontSize = Math.max(17, 10 * elements.board.width / displayWidth);
    ctx.font = `700 ${fontSize}px system-ui, sans-serif`;
    ctx.fillStyle = "#27384d";
    ctx.fillText(label, 0, 0);
    ctx.restore();
  }
  for (const [x, y] of (track.stopMarkers || [])) {
    ctx.save();
    ctx.beginPath();
    ctx.arc(x, y, 42, 0, 2 * Math.PI);
    ctx.fillStyle = "#fff5f5";
    ctx.fill();
    ctx.lineWidth = 4;
    ctx.strokeStyle = "#c82e2e";
    ctx.stroke();
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.font = "700 28px system-ui, sans-serif";
    ctx.fillStyle = "#c82e2e";
    ctx.fillText("STOP", x, y + 1);
    ctx.restore();
  }
  const [startX, startY] = track.start;
  const startAngle = track.startAngle || 0;
  const swX = 61 * Math.sin(startAngle);
  const swY = 61 * Math.cos(startAngle);
  ctx.strokeStyle = "#7f96b0";
  ctx.lineWidth = track.width > 1600 ? 4 : 2;
  ctx.setLineDash([8, 8]);
  ctx.beginPath();
  ctx.moveTo(startX + swX, startY - swY);
  ctx.lineTo(startX - swX, startY + swY);
  ctx.stroke();
  drawLabel("START", startX + (swX > 15 ? 72 : -25), startY - (swX > 15 ? -8 : 70));
  for (const [x, y, angle] of track.checkpoints) {
    const wideX = 45 * Math.sin(angle);
    const wideY = 45 * Math.cos(angle);
    ctx.strokeStyle = "#18825e";
    ctx.beginPath();
    ctx.moveTo(x + wideX, y - wideY);
    ctx.lineTo(x - wideX, y + wideY);
    ctx.stroke();
    drawLabel("MỐC", x + (wideX > 15 ? 55 : -14), y - (wideX > 15 ? -8 : 48), "#147655");
  }
  ctx.setLineDash([]);
  ctx.strokeStyle = "#7f96b0";
  ctx.beginPath();
  ctx.moveTo(55, track.height - 51);
  ctx.lineTo(155, track.height - 51);
  ctx.moveTo(55, track.height - 57);
  ctx.lineTo(55, track.height - 45);
  ctx.moveTo(155, track.height - 57);
  ctx.lineTo(155, track.height - 45);
  ctx.stroke();
  drawLabel("100 mm", 64, track.height - 62);
}

function drawTrail(frames) {
  ctx.beginPath();
  ctx.moveTo(frames[0].x, frames[0].y);
  for (let i = 1; i <= index; i++) ctx.lineTo(frames[i].x, frames[i].y);
  ctx.strokeStyle = "#67baff";
  ctx.lineWidth = run.track.width > 1600 ? 6 : 4;
  ctx.stroke();
}

function roundedRect(x, y, width, height, radius, fill, border) {
  ctx.fillStyle = fill;
  ctx.beginPath();
  ctx.roundRect(x, y, width, height, radius);
  ctx.fill();
  if (border) {
    ctx.lineWidth = 2;
    ctx.strokeStyle = border;
    ctx.stroke();
  }
}

function drawRobot(frame, track, stopped) {
  ctx.save();
  ctx.translate(frame.x, frame.y);
  ctx.rotate(frame.angle);
  const dark = stopped ? "#993d2c" : "#17365f";
  const light = stopped ? "#ffebe4" : "#e0efff";
  const accent = stopped ? "#b95039" : "#185dc6";
  roundedRect(-52, -34, 113, 68, 12, light, dark);
  roundedRect(-23, -track.wheelTrack / 2 - 9, 46, 18, 5, "#27384d");
  roundedRect(-23, track.wheelTrack / 2 - 9, 46, 18, 5, "#27384d");
  roundedRect(-32, -24, 60, 48, 7, "#ffffff", "#adc1db");
  roundedRect(track.sensorAhead - 7, -29, 14, 58, 5, dark);
  ctx.fillStyle = accent;
  ctx.beginPath();
  ctx.moveTo(13, 0);
  ctx.lineTo(-7, -10);
  ctx.lineTo(-7, 10);
  ctx.fill();
  for (const [i, bit] of [...frame.bits].entries()) {
    ctx.beginPath();
    ctx.arc(track.sensorAhead, (i - 2) * track.sensorSpacing, 3.4, 0, 2 * Math.PI);
    ctx.fillStyle = bit === "1" ? "#80edd0" : "#9bacc1";
    ctx.fill();
  }
  ctx.restore();
}

function showError(message) {
  elements.alert.textContent = message;
  elements.alert.hidden = !message;
}

function formatGetString() {
  if (!config) return "";
  return `KP=${fields.kp.value} KI=${fields.ki.value} KD=${fields.kd.value} SPD=${fields.speed.value} MAX=${config.maxSpeed} PIVOT=${fields.pivot.value} BUMP=${fields.bump.value} TRIM=0 LIMIT=${config.runMs} PULSE=10000 FF=0,0,0,0/0,0,0,0`;
}

function renderControls() {
  elements.tracks.disabled = busy || !config;
  for (const input of settingsInputs) input.disabled = busy || !config;
  elements.play.disabled = busy || !run;
  elements.step.disabled = busy || !run || playing || index >= run.frames.length - 1;
  elements.reset.disabled = busy || !run || !started;
  elements.timeline.disabled = busy || !run || run.frames.length < 2;
  elements.play.querySelector("span").textContent = playing ? "Ⅱ" : "▶";
  let playLabel = "Chạy mô phỏng";
  if (playing) playLabel = "Tạm dừng";
  else if (started && !tuningChanged && index < run.frames.length - 1) playLabel = "Tiếp tục";
  else if (started) playLabel = "Chạy lại";
  elements["play-label"].textContent = playLabel;
  if (config) {
    elements["settings-note"].textContent = tuningChanged
      ? "Thông số đã thay đổi — bấm Áp dụng hoặc Chạy để mô phỏng lại."
      : `Giới hạn lượt chạy ${fixed.format(config.runMs / 1000)} s.`;
  }
}

function render() {
  renderControls();
  if (!run) return;
  const frame = run.frames[index];
  const ended = started && index === run.frames.length - 1;
  const success = ended && run.checkpointReached;
  drawSurface(run.track);
  drawTrail(run.frames);
  drawRobot(frame, run.track, ended && !success);

  const state = elements["run-state"];
  const stateText = ended ? (success ? "Qua mốc" : "Xe đã dừng")
    : frame.braking ? "Phanh điện"
    : playing ? "Đang chạy"
    : started ? "Tạm dừng"
    : "Sẵn sàng";
  if (state.textContent !== stateText) state.textContent = stateText;
  state.dataset.state = ended ? (success ? "success" : "stopped")
    : frame.braking ? "stopped"
    : playing ? "running"
    : "idle";

  const isArmed = (started && frame.armed) || manualArmed;
  elements["arm-state"].textContent = isArmed ? "ARMED" : "DISARMED";
  elements["arm-state"].dataset.armed = Boolean(isArmed);

  elements.conn.textContent = playing ? "Đang chạy" : isArmed ? "ARMED" : ended ? stateText : "Sẵn sàng";
  elements.conn.className = "pill " + (playing ? "run" : (ended && !success) ? "err" : "ok");

  elements.timeline.max = run.frames.length - 1;
  elements.timeline.value = index;
  elements.clock.textContent = `${fixed.format(frame.t / 1000)} s`;
  elements.timeline.setAttribute("aria-valuetext", elements.clock.textContent);
  elements["sensor-bits"].setAttribute("aria-label", `Năm cảm biến: ${frame.bits}`);

  for (const [i, cell] of bitCells.entries()) {
    const on = frame.bits[i] === "1";
    cell.classList.toggle("on", on);
    cell.querySelector("b").textContent = frame.bits[i];
  }

  for (const side of ["left", "right"]) {
    const val = frame[side];
    elements[side].textContent = val;
    elements[side].classList.toggle("rev", val < 0);
    const meter = elements[`${side}-meter`];
    meter.style.width = `${Math.min(100, Math.abs(val) * 100 / config.maxSpeed)}%`;
    meter.classList.toggle("rev", val < 0);
  }

  elements["t-pwm"].textContent = `${frame.left} / ${frame.right}`;
  elements["t-pwm"].className = (frame.left < 0 || frame.right < 0) ? "rev" : "";
  const vl = Number(frame.vl ?? 0).toFixed(2);
  const vr = Number(frame.vr ?? 0).toFixed(2);
  elements["t-vel"].textContent = `${vl} / ${vr} m/s`;

  const bumpOn = Boolean(frame.bump);
  elements["t-bump"].textContent = bumpOn ? "Đang giảm tốc" : "Tắt";
  elements["t-bump"].className = bumpOn ? "bump" : "";

  const gearOn = Boolean(frame.gear);
  elements["t-gear"].textContent = gearOn ? "Đang hãm cua" : "Bình thường";
  elements["t-gear"].className = gearOn ? "bump" : "";

  const modeStr = frame.mode || "LINE_FOLLOW";
  elements["t-mode"].textContent = modeStr;

  elements.error.textContent = fixed.format(frame.error);
  elements.distance.textContent = `${integer.format(frame.distance)} mm`;
  elements.line.textContent = frame.line;
  const stopCode = (ended || frame.stop) ? (frame.stop || "–") : "–";
  elements.stop.textContent = stopCode;

  elements["live-log"].textContent =
    `t=${frame.t} MODE=${modeStr} RUN=${playing && frame.running ? 1 : 0} ARM=${isArmed ? 1 : 0} ` +
    `LINE=${frame.line} BITS=${frame.bits} e=${frame.error.toFixed(2)} ` +
    `PWM_L=${frame.left} PWM_R=${frame.right} VL=${vl} VR=${vr} ` +
    `BUMP=${bumpOn ? 1 : 0} GEAR=${gearOn ? 1 : 0} STOP=${ended ? (frame.stop || "STOP") : "-"}`;

  elements["checkpoint-key"].hidden = !run.track.checkpoints.length;
  const stopKey = document.getElementById("stop-key");
  if (stopKey) stopKey.hidden = !(run.track.stopMarkers || []).length;
}

function pause() {
  playing = false;
  cancelAnimationFrame(animation);
}

function seek(frameIndex) {
  index = frameIndex;
  elapsed = run.frames[index].t;
  render();
}

function tick(timestamp) {
  const rate = Number(elements["playback-rate"].value) || 1;
  elapsed += Math.max(0, timestamp - lastTimestamp) * rate;
  lastTimestamp = timestamp;
  while (index + 1 < run.frames.length && run.frames[index + 1].t <= elapsed) index++;
  if (index === run.frames.length - 1) pause();
  render();
  if (playing) animation = requestAnimationFrame(tick);
}

function play() {
  if (index === run.frames.length - 1) {
    index = 0;
    elapsed = 0;
  }
  started = true;
  manualArmed = true;
  playing = run.frames.length > 1;
  lastTimestamp = performance.now();
  render();
  if (playing) animation = requestAnimationFrame(tick);
}

async function readJson(url) {
  const response = await fetch(url);
  const body = await response.json();
  if (!response.ok) throw new Error(body.error || "Không tải được dữ liệu mô phỏng.");
  return body;
}

async function loadTrack(track, autoplay = false) {
  if (!elements.settings.reportValidity()) return false;
  const query = new URLSearchParams({
    track,
    kp: fields.kp.value,
    ki: fields.ki.value,
    kd: fields.kd.value,
    speed: fields.speed.value,
    pivot: fields.pivot.value,
    bump: fields.bump.value,
  });
  pause();
  busy = true;
  showError("");
  render();
  try {
    run = await readJson(`/api/run?${query}`);
    selected = track;
    index = 0;
    elapsed = 0;
    started = false;
    tuningChanged = false;
    elements["track-title"].textContent = tracks[track][0];
    elements["track-description"].textContent = tracks[track][1];
    for (const button of trackButtons) button.setAttribute("aria-pressed", button.dataset.track === track);
  } catch (error) {
    showError(error.message);
    if (!run) elements["run-state"].textContent = "Không tải được";
    return false;
  } finally {
    busy = false;
    render();
  }
  if (autoplay) play();
  return true;
}

async function applySettings(autoplay = false, label = "APPLY") {
  if (playing) {
    elements.reply.textContent = `${label} → ERR STOP before changing settings`;
    return false;
  }
  const ok = await loadTrack(selected, autoplay);
  if (ok) {
    elements.reply.textContent = `${label} → OK (${formatGetString()})`;
  }
  return ok;
}

async function runCommand(raw) {
  const cmd = raw.trim().toUpperCase();
  if (!cmd) return;
  if (cmd === "GET") {
    elements.reply.textContent = `GET → ${formatGetString()}`;
    return;
  }
  if (cmd === "HELP") {
    elements.reply.textContent = "HELP → GET | KP=28 | KI=1.5 | KD=2.6 | SPD=170 | PIVOT=130 | BUMP=105 | ARM | GO | STOP | DISARM";
    return;
  }
  if (cmd === "ARM") {
    manualArmed = true;
    render();
    elements.reply.textContent = "ARM → OK ARMED";
    return;
  }
  if (cmd === "GO") {
    manualArmed = true;
    if (tuningChanged) {
      await loadTrack(selected, true);
    } else {
      play();
    }
    elements.reply.textContent = "GO → OK GO";
    return;
  }
  if (cmd === "STOP") {
    pause();
    render();
    elements.reply.textContent = "STOP → OK STOP";
    return;
  }
  if (cmd === "DISARM") {
    pause();
    started = false;
    manualArmed = false;
    seek(0);
    elements.reply.textContent = "DISARM → OK DISARM";
    return;
  }
  if (cmd.includes("=")) {
    if (playing) {
      elements.reply.textContent = `${cmd} → ERR STOP before changing settings`;
      return;
    }
    const [key, rawVal] = cmd.split("=", 2);
    const map = { KP: "kp", KI: "ki", KD: "kd", SPD: "speed", PIVOT: "pivot", BUMP: "bump" };
    const id = map[key];
    if (!id) {
      elements.reply.textContent = `${cmd} → ERR unknown command; use HELP`;
      return;
    }
    const num = Number(rawVal);
    const isGain = key === "KP" || key === "KI" || key === "KD";
    if (!Number.isFinite(num) || (isGain ? (num < 0 || num > 1000) : (!Number.isInteger(num) || num < 1 || num > config.maxSpeed))) {
      elements.reply.textContent = `${cmd} → ERR invalid ${isGain ? "gain" : "speed"}`;
      return;
    }
    fields[id].value = num;
    tuningChanged = true;
    const ok = await loadTrack(selected, false);
    if (ok) {
      elements.reply.textContent = `${cmd} → ${isGain ? "OK gain" : "OK speed"}`;
    }
    return;
  }
  elements.reply.textContent = `${cmd} → ERR unknown command; use HELP`;
}

for (const button of trackButtons) button.addEventListener("click", () => loadTrack(button.dataset.track));

elements.play.addEventListener("click", () => {
  if (playing) { pause(); render(); }
  else if (tuningChanged) loadTrack(selected, true);
  else play();
});
elements.step.addEventListener("click", () => { started = true; seek(index + 1); });
elements.reset.addEventListener("click", () => { pause(); started = false; manualArmed = false; seek(0); });
elements.timeline.addEventListener("input", () => { pause(); started = true; seek(elements.timeline.valueAsNumber); });

for (const button of document.querySelectorAll("[data-step]")) {
  button.addEventListener("click", () => {
    const [id, deltaStr] = button.dataset.step.split(":");
    const input = fields[id];
    const delta = parseFloat(deltaStr);
    const cur = parseFloat(input.value || "0");
    const min = parseFloat(input.min || "0");
    const max = parseFloat(input.max || "1000");
    const next = Math.min(max, Math.max(min, cur + delta));
    input.value = Number.isInteger(delta) ? Math.round(next) : Math.round(next * 100) / 100;
    tuningChanged = true;
    renderControls();
  });
}

for (const button of document.querySelectorAll("[data-apply]")) {
  button.addEventListener("click", () => {
    const [name, id] = button.dataset.apply.split(":");
    applySettings(false, `${name}=${fields[id].value}`);
  });
}

elements["apply-all"].addEventListener("click", () => applySettings(true, "ÁP DỤNG & CHẠY"));
elements["load-get"].addEventListener("click", async () => {
  if (!config) return;
  for (const [id, input] of Object.entries(fields)) input.value = config[id];
  tuningChanged = true;
  await loadTrack(selected, false);
  elements.reply.textContent = `GET → ${formatGetString()}`;
});

for (const button of document.querySelectorAll("[data-cmd]")) {
  button.addEventListener("click", () => runCommand(button.dataset.cmd));
}
elements["cmd-form"].addEventListener("submit", event => {
  event.preventDefault();
  runCommand(elements.command.value);
});

elements.settings.addEventListener("input", () => { tuningChanged = true; renderControls(); });
elements.settings.addEventListener("submit", event => {
  event.preventDefault();
  if (!busy && !playing) loadTrack(selected, true);
});
new ResizeObserver(() => { if (run) render(); }).observe(elements.board);

async function initialize() {
  try {
    config = await readJson("/api/config");
    for (const [id, input] of Object.entries(fields)) input.value = config[id];
    fields.speed.max = config.maxSpeed;
    fields.pivot.max = config.maxSpeed;
    fields.bump.max = config.maxSpeed;
    elements.step.textContent = `Bước +${config.stepMs} ms`;
    renderControls();
    await loadTrack(selected);
    elements.reply.textContent = `GET → ${formatGetString()}`;
  } catch (error) {
    showError(error.message);
    elements["run-state"].textContent = "Không tải được";
    elements.conn.textContent = "Lỗi tải";
    elements.conn.className = "pill err";
  }
}

initialize();
