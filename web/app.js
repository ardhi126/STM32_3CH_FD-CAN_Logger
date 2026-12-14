"use strict";

const STATUS_SIZE = 42;
const STATUS_MAGIC_0 = 0x43;
const STATUS_MAGIC_1 = 0x53;
const STATUS_VERSION = 1;
const SETTINGS_FIELDS = [
  "enabled",
  "mode",
  "nominal_bitrate",
  "data_bitrate",
  "brs",
  "listen_only",
  "auto_retransmission",
  "accept_standard",
  "accept_extended",
  "accept_remote"
];
const BOOLEAN_FIELDS = new Set([
  "enabled", "brs", "listen_only", "auto_retransmission",
  "accept_standard", "accept_extended", "accept_remote"
]);
const DEFAULT_SETTINGS = () => ({
  enabled: true,
  mode: "classic",
  nominal_bitrate: 125000,
  data_bitrate: 125000,
  brs: false,
  listen_only: true,
  auto_retransmission: true,
  accept_standard: true,
  accept_extended: true,
  accept_remote: true
});
const MODE_NAMES = ["Standby", "Idle", "Logging", "Error"];
const BUS_STATES = [
  ["Disabled", "state-disabled"],
  ["Active", "state-active"],
  ["Warning", "state-warning"],
  ["Error passive", "state-error-passive"],
  ["Bus off", "state-bus-off"],
  ["Read error", "state-read-error"]
];
const numberFormat = new Intl.NumberFormat();
const delay = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

const ui = {
  connect: document.querySelector("#connect-button"),
  disconnect: document.querySelector("#disconnect-button"),
  connectionIndicator: document.querySelector("#connection-indicator"),
  connectionLabel: document.querySelector("#connection-label"),
  telemetryLabel: document.querySelector("#telemetry-label"),
  mode: document.querySelector("#logger-mode"),
  start: document.querySelector("#start-button"),
  stop: document.querySelector("#stop-button"),
  save: document.querySelector("#save-button"),
  load: document.querySelector("#load-button"),
  defaults: document.querySelector("#defaults-button"),
  settingsGrid: document.querySelector("#settings-grid"),
  settingsHint: document.querySelector("#settings-hint"),
  log: document.querySelector("#activity-log"),
  clearLog: document.querySelector("#clear-log-button"),
  lastUpdate: document.querySelector("#last-update")
};

let port = null;
let reader = null;
let writer = null;
let readTask = null;
let disconnecting = false;
let writeQueue = Promise.resolve();
let rxBuffer = new Uint8Array(0);
let textRemainder = "";
let telemetryReceived = false;
let settingsLoaded = false;
let currentMode = -1;
let lastSequence = null;
let canSettings = [DEFAULT_SETTINGS(), DEFAULT_SETTINGS(), DEFAULT_SETTINGS()];

function logActivity(kind, message) {
  const empty = ui.log.querySelector(".activity-empty");
  if (empty) empty.remove();
  const row = document.createElement("div");
  row.className = "activity-line";
  const time = document.createElement("span");
  time.className = "activity-time";
  time.textContent = new Date().toLocaleTimeString([], { hour12: false });
  const label = document.createElement("span");
  label.className = `activity-kind ${kind}`;
  label.textContent = kind.toUpperCase();
  const text = document.createElement("span");
  text.textContent = message;
  row.append(time, label, text);
  ui.log.prepend(row);
  while (ui.log.children.length > 100) ui.log.lastElementChild.remove();
}

function setConnected(connected) {
  ui.connectionIndicator.classList.toggle("connected", connected);
  ui.connectionLabel.textContent = connected ? "Connected" : "Disconnected";
  ui.connect.hidden = connected;
  ui.disconnect.hidden = !connected;
  ui.telemetryLabel.textContent = telemetryReceived ? "Telemetry live" : "Waiting for telemetry";
  document.querySelector(".live-badge").classList.toggle("active", telemetryReceived);
  ui.save.disabled = !connected || !settingsLoaded || currentMode !== 0;
  ui.load.disabled = !connected || currentMode !== 0;
  ui.defaults.disabled = !connected || currentMode !== 0;
  ui.start.disabled = !connected || currentMode !== 0;
  ui.stop.disabled = !connected || (currentMode !== 1 && currentMode !== 2);
  const canEditSettings = connected && settingsLoaded && currentMode === 0;
  document.querySelectorAll(".settings-card").forEach((card) => {
    const fdMode = card.querySelector('[data-field="mode"]').value === "fd";
    card.querySelectorAll("[data-field]").forEach((input) => {
      input.disabled = !canEditSettings ||
        ((input.dataset.field === "data_bitrate" || input.dataset.field === "brs") && !fdMode);
    });
  });
  document.querySelectorAll(".apply-channel").forEach((button) => {
    button.disabled = !canEditSettings;
  });
}

function renderSettings() {
  ui.settingsGrid.replaceChildren();
  canSettings.forEach((settings, index) => {
    const channel = index + 1;
    const card = document.createElement("section");
    card.className = "settings-card";
    card.innerHTML = `
      <div class="settings-card-head"><span>CAN ${channel}</span><span>BUS ${String(channel).padStart(2, "0")}</span></div>
      <label class="setting-field">
        <span>Protocol mode</span>
        <select data-field="mode">
          <option value="classic">Classic CAN</option>
          <option value="fd">CAN FD</option>
        </select>
      </label>
      <label class="setting-field">
        <span>Nominal bitrate (bit/s)</span>
        <input data-field="nominal_bitrate" type="number" min="10000" max="1000000" step="1000">
      </label>
      <label class="setting-field">
        <span>Data bitrate (bit/s)</span>
        <input data-field="data_bitrate" type="number" min="10000" max="5000000" step="1000">
      </label>
      <div class="setting-checks">
        <label><input data-field="enabled" type="checkbox">Enabled</label>
        <label><input data-field="brs" type="checkbox">BRS</label>
        <label><input data-field="listen_only" type="checkbox">Listen only</label>
        <label><input data-field="auto_retransmission" type="checkbox">Retry</label>
        <label><input data-field="accept_standard" type="checkbox">Standard</label>
        <label><input data-field="accept_extended" type="checkbox">Extended</label>
        <label><input data-field="accept_remote" type="checkbox">Remote</label>
      </div>
      <button class="apply-channel" data-channel="${channel}" disabled>Apply channel</button>
    `;
    for (const field of SETTINGS_FIELDS) {
      const input = card.querySelector(`[data-field="${field}"]`);
      input.checked = BOOLEAN_FIELDS.has(field) ? Boolean(settings[field]) : input.checked;
      if (!BOOLEAN_FIELDS.has(field)) input.value = settings[field];
      input.addEventListener("change", () => {
        const mode = card.querySelector('[data-field="mode"]').value;
        card.querySelector('[data-field="brs"]').disabled = mode !== "fd";
        card.querySelector('[data-field="data_bitrate"]').disabled = mode !== "fd";
      });
    }
    card.querySelector('[data-field="brs"]').disabled = settings.mode !== "fd";
    card.querySelector('[data-field="data_bitrate"]').disabled = settings.mode !== "fd";
    card.querySelector(".apply-channel").addEventListener("click", () => applyChannel(channel));
    ui.settingsGrid.append(card);
  });
  setConnected(Boolean(port));
}

function settingValue(card, field) {
  const input = card.querySelector(`[data-field="${field}"]`);
  if (BOOLEAN_FIELDS.has(field)) return input.checked;
  if (field === "mode") return input.value;
  return Number(input.value);
}

function settingAsWireValue(field, value) {
  if (field === "mode") return value;
  if (BOOLEAN_FIELDS.has(field)) return value ? "1" : "0";
  return String(value);
}

async function writeCommand(command, logIt = true) {
  if (!writer) throw new Error("Not connected to a serial device");
  if (logIt) logActivity("send", command);
  const payload = new TextEncoder().encode(`${command}\n`);
  const currentWrite = writeQueue.then(() => writer.write(payload));
  writeQueue = currentWrite.catch((error) => {
    logActivity("error", `Serial write failed: ${error.message}`);
  });
  await currentWrite;
}

async function applyChannel(channel) {
  if (!port || !settingsLoaded || currentMode !== 0) return;
  const index = channel - 1;
  const card = ui.settingsGrid.querySelector(`.settings-card:nth-child(${channel})`);
  const next = {};
  for (const field of SETTINGS_FIELDS) next[field] = settingValue(card, field);
  if (next.mode === "classic") next.brs = false;

  const changes = SETTINGS_FIELDS.filter((field) => next[field] !== canSettings[index][field]);
  if (changes.length === 0) {
    logActivity("info", `CAN ${channel} already matches these settings`);
    return;
  }

  const button = card.querySelector(".apply-channel");
  button.disabled = true;
  ui.settingsHint.textContent = `Applying CAN ${channel} settings…`;
  try {
    for (const field of changes) {
      await writeCommand(`SET CAN${channel} ${field} ${settingAsWireValue(field, next[field])}`);
      await delay(80);
    }
    canSettings[index] = next;
    ui.settingsHint.textContent = "Verifying applied values with the device…";
    await delay(120);
    await writeCommand("GET", false);
  } catch (error) {
    logActivity("error", `Could not apply CAN ${channel}: ${error.message}`);
    ui.settingsHint.textContent = "Settings were not fully sent; check device responses.";
  } finally {
    setConnected(Boolean(port));
  }
}

function concatBytes(left, right) {
  const result = new Uint8Array(left.length + right.length);
  result.set(left);
  result.set(right, left.length);
  return result;
}

function findStatusFrame(buffer) {
  for (let i = 0; i <= buffer.length - 4; i++) {
    if (buffer[i] === STATUS_MAGIC_0 &&
        buffer[i + 1] === STATUS_MAGIC_1 &&
        buffer[i + 2] === STATUS_VERSION &&
        buffer[i + 3] === STATUS_SIZE) {
      return i;
    }
  }
  return -1;
}

function possibleHeaderSuffixLength(buffer) {
  const length = buffer.length;
  if (length >= 3 &&
      buffer[length - 3] === STATUS_MAGIC_0 &&
      buffer[length - 2] === STATUS_MAGIC_1 &&
      buffer[length - 1] === STATUS_VERSION) return 3;
  if (length >= 2 &&
      buffer[length - 2] === STATUS_MAGIC_0 &&
      buffer[length - 1] === STATUS_MAGIC_1) return 2;
  if (length >= 1 && buffer[length - 1] === STATUS_MAGIC_0) return 1;
  return 0;
}

function appendDeviceText(bytes) {
  if (!bytes.length) return;
  textRemainder += new TextDecoder().decode(bytes);
  let newline;
  while ((newline = textRemainder.indexOf("\n")) >= 0) {
    const line = textRemainder.slice(0, newline).replace(/\r$/, "").trim();
    textRemainder = textRemainder.slice(newline + 1);
    if (line) handleDeviceLine(line);
  }
  if (textRemainder.length > 2048) {
    logActivity("info", textRemainder.slice(0, 160));
    textRemainder = textRemainder.slice(-256);
  }
}

function consumeBytes(bytes) {
  rxBuffer = concatBytes(rxBuffer, bytes);
  while (rxBuffer.length) {
    const frameIndex = findStatusFrame(rxBuffer);
    if (frameIndex >= 0) {
      if (frameIndex > 0) {
        appendDeviceText(rxBuffer.slice(0, frameIndex));
        rxBuffer = rxBuffer.slice(frameIndex);
      }
      if (rxBuffer.length < STATUS_SIZE) return;
      handleStatusFrame(rxBuffer.slice(0, STATUS_SIZE));
      rxBuffer = rxBuffer.slice(STATUS_SIZE);
      continue;
    }

    const newline = rxBuffer.indexOf(0x0a);
    if (newline >= 0) {
      appendDeviceText(rxBuffer.slice(0, newline + 1));
      rxBuffer = rxBuffer.slice(newline + 1);
      continue;
    }

    const keep = possibleHeaderSuffixLength(rxBuffer);
    const consume = rxBuffer.length - keep;
    if (consume > 0) {
      appendDeviceText(rxBuffer.slice(0, consume));
      rxBuffer = rxBuffer.slice(consume);
    }
    return;
  }
}

function handleStatusFrame(frame) {
  const view = new DataView(frame.buffer, frame.byteOffset, frame.byteLength);
  const sequence = view.getUint16(4, true);
  const mode = frame[6];
  if (mode > 3) return;

  if (lastSequence !== null && sequence !== ((lastSequence + 1) & 0xffff)) {
    const missed = (sequence - lastSequence - 1) & 0xffff;
    if (missed > 0) logActivity("info", `${missed} status sample${missed === 1 ? "" : "s"} skipped`);
  }
  lastSequence = sequence;
  telemetryReceived = true;
  currentMode = mode;

  ui.mode.textContent = MODE_NAMES[mode].toUpperCase();
  ui.mode.className = `mode-pill ${mode === 3 ? "mode-error" : (mode === 1 || mode === 2 ? `mode-${mode === 1 ? "idle" : "running"}` : "")}`;
  document.querySelector("#session-frames").textContent = numberFormat.format(view.getUint32(7, true));
  document.querySelector("#session-bytes").textContent = formatBytes(view.getUint32(11, true));
  document.querySelector("#loss-ram").textContent = numberFormat.format(view.getUint16(15, true));
  document.querySelector("#loss-fifo").textContent = numberFormat.format(view.getUint16(17, true));
  document.querySelector("#write-errors").textContent = numberFormat.format(view.getUint16(19, true));

  const channelOffsets = [21, 28, 35];
  for (let i = 0; i < channelOffsets.length; i++) {
    const offset = channelOffsets[i];
    const frames = view.getUint32(offset, true);
    const rate = view.getUint16(offset + 4, true);
    const state = frame[offset + 6];
    const [stateText, stateClass] = BUS_STATES[state] || ["Unknown", "state-unknown"];
    document.querySelector(`#bus-frames-${i + 1}`).textContent = numberFormat.format(frames);
    document.querySelector(`#bus-rate-${i + 1}`).textContent = numberFormat.format(rate);
    const chip = document.querySelector(`#bus-state-${i + 1}`);
    chip.textContent = stateText.toUpperCase();
    chip.className = `state-chip ${stateClass}`;
    document.querySelector(`#bus-meter-${i + 1}`).style.width = `${Math.min(100, (rate / 10000) * 100)}%`;
  }
  ui.lastUpdate.textContent = `Updated ${new Date().toLocaleTimeString([], { hour12: false })} · seq ${sequence}`;
  ui.telemetryLabel.textContent = "Telemetry live";
  document.querySelector(".live-badge").classList.add("active");
  setConnected(Boolean(port));
}

function formatBytes(bytes) {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(1)} KB`;
  return `${(bytes / (1024 * 1024)).toFixed(2)} MB`;
}

function handleDeviceLine(line) {
  const match = line.match(/^CAN([1-3])\s+(.+)$/);
  if (match) {
    const channel = Number(match[1]) - 1;
    const parsed = { ...canSettings[channel] };
    for (const pair of match[2].split(/\s+/)) {
      const equal = pair.indexOf("=");
      if (equal < 1) continue;
      const key = pair.slice(0, equal);
      const value = pair.slice(equal + 1);
      if (!SETTINGS_FIELDS.includes(key)) continue;
      parsed[key] = BOOLEAN_FIELDS.has(key) ? value === "1" :
        (key === "mode" ? value : Number(value));
    }
    canSettings[channel] = parsed;
    renderSettings();
    return;
  }

  if (line === "OK END") {
    settingsLoaded = true;
    ui.settingsHint.textContent = "Settings loaded from device. Apply changes, then save to SD.";
    renderSettings();
    return;
  }

  if (line === "OK LOADED" || line.startsWith("OK DEFAULTS")) {
    void writeCommand("GET").catch((error) => logActivity("error", error.message));
  }

  const kind = line.startsWith("ERR") ? "error" :
    (line.startsWith("OK") ? "success" : "info");
  logActivity(kind, line);
}

async function readLoop() {
  const activeReader = port.readable.getReader();
  reader = activeReader;
  try {
    while (true) {
      const { value, done } = await activeReader.read();
      if (done) break;
      if (value) consumeBytes(value);
    }
  } catch (error) {
    if (!disconnecting) logActivity("error", `Serial read stopped: ${error.message}`);
  } finally {
    activeReader.releaseLock();
    if (reader === activeReader) reader = null;
    if (!disconnecting && port) {
      logActivity("info", "Serial connection closed by device");
      readTask = null;
      void disconnectDevice();
    }
  }
}

async function connectDevice() {
  if (!("serial" in navigator)) {
    logActivity("error", "Web Serial is unavailable. Use Chrome or Edge on localhost or HTTPS.");
    return;
  }
  try {
    port = await navigator.serial.requestPort({
      filters: [{ usbVendorId: 0xcafe, usbProductId: 0x4010 }]
    });
    await port.open({ baudRate: 115200 });
    writer = port.writable.getWriter();
    rxBuffer = new Uint8Array(0);
    textRemainder = "";
    telemetryReceived = false;
    settingsLoaded = false;
    lastSequence = null;
    currentMode = -1;
    canSettings = [DEFAULT_SETTINGS(), DEFAULT_SETTINGS(), DEFAULT_SETTINGS()];
    renderSettings();
    setConnected(true);
    ui.connectionLabel.textContent = "Connected · USB CDC";
    logActivity("success", "USB serial device connected");
    readTask = readLoop();
    await writeCommand("GET");
  } catch (error) {
    logActivity("error", `Could not connect: ${error.message}`);
    await disconnectDevice();
  }
}

async function disconnectDevice(closePort = true) {
  if (disconnecting) return;
  disconnecting = true;
  const oldPort = port;
  const oldReader = reader;
  const oldWriter = writer;
  port = null;
  reader = null;
  writer = null;
  try {
    if (oldReader) await oldReader.cancel();
    if (readTask) await readTask.catch(() => {});
    if (oldWriter) oldWriter.releaseLock();
    if (closePort && oldPort) await oldPort.close();
  } catch (error) {
    logActivity("info", `Serial port closed: ${error.message}`);
  } finally {
    readTask = null;
    writeQueue = Promise.resolve();
    disconnecting = false;
    telemetryReceived = false;
    settingsLoaded = false;
    currentMode = -1;
    ui.mode.textContent = "DISCONNECTED";
    ui.mode.className = "mode-pill";
    ui.telemetryLabel.textContent = "Waiting for device";
    ui.lastUpdate.textContent = "No telemetry received";
    ui.settingsHint.textContent = "Connect to load settings; changes are available in standby.";
    document.querySelector("#session-frames").textContent = "—";
    document.querySelector("#session-bytes").textContent = "—";
    document.querySelector("#loss-ram").textContent = "—";
    document.querySelector("#loss-fifo").textContent = "—";
    document.querySelector("#write-errors").textContent = "—";
    for (let channel = 1; channel <= 3; channel++) {
      document.querySelector(`#bus-frames-${channel}`).textContent = "—";
      document.querySelector(`#bus-rate-${channel}`).textContent = "—";
      const state = document.querySelector(`#bus-state-${channel}`);
      state.textContent = "NO DATA";
      state.className = "state-chip state-unknown";
      document.querySelector(`#bus-meter-${channel}`).style.width = "0";
    }
    document.querySelector(".live-badge").classList.remove("active");
    setConnected(false);
    if (oldPort) logActivity("info", "USB serial disconnected");
  }
}

ui.connect.addEventListener("click", connectDevice);
ui.disconnect.addEventListener("click", () => disconnectDevice());
ui.start.addEventListener("click", () => writeCommand("START").catch((error) => logActivity("error", error.message)));
ui.stop.addEventListener("click", () => writeCommand("STOP").catch((error) => logActivity("error", error.message)));
ui.save.addEventListener("click", () => writeCommand("SAVE").catch((error) => logActivity("error", error.message)));
ui.load.addEventListener("click", () => writeCommand("LOAD").catch((error) => logActivity("error", error.message)));
ui.defaults.addEventListener("click", () => writeCommand("DEFAULTS").catch((error) => logActivity("error", error.message)));
ui.clearLog.addEventListener("click", () => {
  ui.log.replaceChildren();
  const empty = document.createElement("p");
  empty.className = "activity-empty";
  empty.textContent = "Activity cleared.";
  ui.log.append(empty);
});

if (!("serial" in navigator)) {
  ui.connect.title = "Web Serial requires Chrome or Edge on localhost or HTTPS";
}
