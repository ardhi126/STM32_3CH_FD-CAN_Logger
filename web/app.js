"use strict";

/* ============================================================================
 * Protocol Specification (STM32G474 3-CH CAN Logger · USB CDC Protocol v1)
 * ========================================================================== */

const PROTOCOL = Object.freeze({
  USB_VID: 0xcafe,
  USB_PID: 0x4010,
  STATUS_SIZE: 42,
  MAGIC_0: 0x43, // 'C'
  MAGIC_1: 0x53, // 'S'
  VERSION: 1,
  MAX_CMD_BYTES: 127,
  NOMINAL_MIN: 10_000,
  NOMINAL_MAX: 1_000_000,
  DATA_MIN: 10_000,
  DATA_MAX: 5_000_000,
  SPARK_POINTS: 60,
  MAX_LOG_ENTRIES: 300
});

const THEME_STORAGE_KEY = "can-logger-theme";

const FIELDS = [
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

const BOOL_FIELDS = new Set([
  "enabled",
  "brs",
  "listen_only",
  "auto_retransmission",
  "accept_standard",
  "accept_extended",
  "accept_remote"
]);

const MODE_META = [
  { name: "Standby", cls: "mode-standby" },
  { name: "Idle", cls: "mode-idle" },
  { name: "Logging", cls: "mode-logging" },
  { name: "Error", cls: "mode-error" }
];

const BUS_STATES = [
  { label: "Disabled", cls: "state-disabled", tone: "tone-dim" },
  { label: "Error Active", cls: "state-active", tone: "" },
  { label: "Warning", cls: "state-warning", tone: "tone-warn" },
  { label: "Error Passive", cls: "state-error-passive", tone: "tone-warn" },
  { label: "Bus Off", cls: "state-bus-off", tone: "tone-err" },
  { label: "Read Error", cls: "state-read-error", tone: "tone-err" }
];

const NOMINAL_PRESETS = [
  { label: "125k", value: 125_000 },
  { label: "250k", value: 250_000 },
  { label: "500k", value: 500_000 },
  { label: "1M", value: 1_000_000 }
];

const DATA_PRESETS = [
  { label: "1M", value: 1_000_000 },
  { label: "2M", value: 2_000_000 },
  { label: "4M", value: 4_000_000 },
  { label: "5M", value: 5_000_000 }
];

const numFmt = new Intl.NumberFormat();

function defaultChannelSettings() {
  return {
    enabled: true,
    mode: "classic",
    nominal_bitrate: 125_000,
    data_bitrate: 125_000,
    brs: false,
    listen_only: true,
    auto_retransmission: true,
    accept_standard: true,
    accept_extended: true,
    accept_remote: true
  };
}

function cloneSettings(list) {
  return list.map((ch) => ({ ...ch }));
}

function formatBytes(bytes) {
  if (bytes < 1024) return `${bytes} B`;
  if (bytes < 1024 ** 2) return `${(bytes / 1024).toFixed(1)} KB`;
  if (bytes < 1024 ** 3) return `${(bytes / 1024 ** 2).toFixed(2)} MB`;
  return `${(bytes / 1024 ** 3).toFixed(2)} GB`;
}

function formatBitrate(bps) {
  if (!Number.isFinite(bps)) return "?";
  if (bps >= 1_000_000 && bps % 100_000 === 0) {
    return `${(bps / 1_000_000).toFixed(bps % 1_000_000 === 0 ? 0 : 1)}M`;
  }
  if (bps >= 1_000 && bps % 1_000 === 0) {
    return `${bps / 1_000}k`;
  }
  return numFmt.format(bps);
}

function formatDuration(ms) {
  const totalSec = Math.max(0, Math.floor(ms / 1000));
  const h = Math.floor(totalSec / 3600);
  const m = Math.floor((totalSec % 3600) / 60);
  const s = totalSec % 60;
  return `${String(h).padStart(2, "0")}:${String(m).padStart(2, "0")}:${String(s).padStart(2, "0")}`;
}

function formatTimeNow() {
  return new Date().toLocaleTimeString([], { hour12: false });
}

function validateChannelSettings(cfg) {
  const errors = [];
  if (cfg.mode !== "classic" && cfg.mode !== "fd") {
    errors.push("Invalid mode (expected classic or fd)");
  }
  if (!Number.isInteger(cfg.nominal_bitrate) ||
      cfg.nominal_bitrate < PROTOCOL.NOMINAL_MIN ||
      cfg.nominal_bitrate > PROTOCOL.NOMINAL_MAX) {
    errors.push(`Nominal bitrate must be ${numFmt.format(PROTOCOL.NOMINAL_MIN)}–${numFmt.format(PROTOCOL.NOMINAL_MAX)} bit/s`);
  }
  if (!Number.isInteger(cfg.data_bitrate) ||
      cfg.data_bitrate < PROTOCOL.DATA_MIN ||
      cfg.data_bitrate > PROTOCOL.DATA_MAX) {
    errors.push(`Data bitrate must be ${numFmt.format(PROTOCOL.DATA_MIN)}–${numFmt.format(PROTOCOL.DATA_MAX)} bit/s`);
  }
  if (cfg.mode === "classic" && cfg.brs) {
    errors.push("BRS requires CAN FD mode");
  }
  return errors;
}

function toWireValue(field, value) {
  if (field === "mode") return value;
  if (BOOL_FIELDS.has(field)) return value ? "1" : "0";
  return String(value);
}

/**
 * Computes changed fields in a protocol-safe order so immediate firmware
 * validation never sees an invalid intermediate combination (e.g. classic + brs=1).
 */
function orderedChanges(current, next) {
  const raw = FIELDS.filter((field) => current[field] !== next[field]);
  if (raw.length <= 1) return raw;

  const set = new Set(raw);
  const ordered = [];
  const take = (field) => {
    if (set.has(field)) {
      ordered.push(field);
      set.delete(field);
    }
  };

  if (set.has("enabled") && next.enabled === false) take("enabled");

  if (next.mode === "classic") {
    take("brs");
    take("mode");
  } else {
    take("mode");
  }

  if (set.has("nominal_bitrate") && set.has("data_bitrate")) {
    if (next.nominal_bitrate > current.data_bitrate) {
      take("data_bitrate");
      take("nominal_bitrate");
    } else {
      take("nominal_bitrate");
      take("data_bitrate");
    }
  } else {
    take("nominal_bitrate");
    take("data_bitrate");
  }

  take("brs");

  for (const field of raw) {
    if (field !== "enabled") take(field);
  }

  take("enabled");
  return ordered;
}

/* ============================================================================
 * Offline CANCFG.TXT Serializer & Strict Validator
 * Matches serial_protocol.md: version=1 + 10 required keys for can1..can3.
 * ========================================================================== */

function serializeCanCfg(settingsList) {
  const allErrors = [];
  settingsList.forEach((cfg, idx) => {
    const normalized = cfg.mode === "classic" ? { ...cfg, brs: false } : cfg;
    const errs = validateChannelSettings(normalized);
    errs.forEach((e) => allErrors.push(`CAN ${idx + 1}: ${e}`));
  });
  if (allErrors.length > 0) {
    throw new Error(allErrors.join(" | "));
  }

  const lines = [`version=${PROTOCOL.VERSION}`];
  settingsList.forEach((cfg, idx) => {
    const prefix = `can${idx + 1}`;
    const normalized = cfg.mode === "classic" ? { ...cfg, brs: false } : cfg;
    for (const field of FIELDS) {
      lines.push(`${prefix}.${field}=${toWireValue(field, normalized[field])}`);
    }
  });
  return `${lines.join("\n")}\n`;
}

function parseCanCfg(rawText) {
  const warnings = [];
  const errors = [];
  let text = rawText;

  if (text.startsWith("\uFEFF")) {
    warnings.push("UTF-8 BOM detected; re-exporting will produce clean ASCII without BOM.");
    text = text.slice(1);
  }

  const seenKeys = new Set();
  const parsed = [defaultChannelSettings(), defaultChannelSettings(), defaultChannelSettings()];
  let versionSeen = false;

  const lines = text.split(/\r?\n/);
  lines.forEach((rawLine, idx) => {
    const lineNo = idx + 1;
    const line = rawLine.trim();
    if (line === "") return;

    const eq = line.indexOf("=");
    if (eq <= 0 || eq !== line.lastIndexOf("=")) {
      errors.push(`Line ${lineNo}: malformed entry "${line}" (expected key=value)`);
      return;
    }

    const key = line.slice(0, eq);
    const value = line.slice(eq + 1);

    if (seenKeys.has(key)) {
      errors.push(`Line ${lineNo}: duplicate key "${key}"`);
      return;
    }
    seenKeys.add(key);

    if (key === "version") {
      if (value !== String(PROTOCOL.VERSION)) {
        errors.push(`Line ${lineNo}: unsupported version "${value}" (expected ${PROTOCOL.VERSION})`);
      } else {
        versionSeen = true;
      }
      return;
    }

    const keyMatch = key.match(/^can([1-3])\.([a-z_]+)$/);
    if (!keyMatch || !FIELDS.includes(keyMatch[2])) {
      errors.push(`Line ${lineNo}: unknown key "${key}"`);
      return;
    }

    const chIdx = Number(keyMatch[1]) - 1;
    const field = keyMatch[2];

    if (BOOL_FIELDS.has(field)) {
      if (value !== "0" && value !== "1") {
        errors.push(`Line ${lineNo}: "${key}" must be 0 or 1 (got "${value}")`);
        return;
      }
      parsed[chIdx][field] = value === "1";
    } else if (field === "mode") {
      if (value !== "classic" && value !== "fd") {
        errors.push(`Line ${lineNo}: "${key}" must be classic or fd (got "${value}")`);
        return;
      }
      parsed[chIdx].mode = value;
    } else {
      if (!/^\d+$/.test(value)) {
        errors.push(`Line ${lineNo}: "${key}" must be a decimal integer (got "${value}")`);
        return;
      }
      parsed[chIdx][field] = Number(value);
    }
  });

  if (!versionSeen && !seenKeys.has("version")) {
    errors.push("Missing required key: version=1");
  }

  for (let ch = 1; ch <= 3; ch++) {
    for (const field of FIELDS) {
      const expectedKey = `can${ch}.${field}`;
      if (!seenKeys.has(expectedKey)) {
        errors.push(`Missing required key: ${expectedKey}`);
      }
    }
  }

  if (errors.length === 0) {
    parsed.forEach((cfg, idx) => {
      const chErrs = validateChannelSettings(cfg);
      chErrs.forEach((e) => errors.push(`CAN ${idx + 1}: ${e}`));
    });
  }

  if (errors.length > 0) {
    const err = new Error(`Invalid CANCFG.TXT (${errors.length} issue${errors.length === 1 ? "" : "s"})`);
    err.details = errors;
    throw err;
  }

  return { settings: parsed, warnings };
}

/* ============================================================================
 * Binary / ASCII Stream Demuxer
 * ========================================================================== */

class StreamDemuxer {
  constructor({ onStatusFrame, onTextLine }) {
    this.onStatusFrame = onStatusFrame;
    this.onTextLine = onTextLine;
    this.rxBuffer = new Uint8Array(0);
    this.textDecoder = new TextDecoder("utf-8");
    this.textRemainder = "";
  }

  reset() {
    this.rxBuffer = new Uint8Array(0);
    this.textDecoder = new TextDecoder("utf-8");
    this.textRemainder = "";
  }

  push(chunk) {
    if (!chunk || chunk.length === 0) return;
    const merged = new Uint8Array(this.rxBuffer.length + chunk.length);
    merged.set(this.rxBuffer, 0);
    merged.set(chunk, this.rxBuffer.length);
    this.rxBuffer = merged;

    while (this.rxBuffer.length > 0) {
      const frameIdx = this.findHeaderIndex(this.rxBuffer);

      if (frameIdx >= 0) {
        if (frameIdx > 0) {
          this.appendText(this.rxBuffer.subarray(0, frameIdx));
          this.rxBuffer = this.rxBuffer.subarray(frameIdx);
        }
        if (this.rxBuffer.length < PROTOCOL.STATUS_SIZE) return;

        const candidate = this.rxBuffer.subarray(0, PROTOCOL.STATUS_SIZE);
        if (this.isPlausibleStatusFrame(candidate)) {
          this.onStatusFrame(this.parseStatusFrame(candidate));
          this.rxBuffer = this.rxBuffer.subarray(PROTOCOL.STATUS_SIZE);
        } else {
          this.appendText(this.rxBuffer.subarray(0, 1));
          this.rxBuffer = this.rxBuffer.subarray(1);
        }
        continue;
      }

      const nlIdx = this.rxBuffer.indexOf(0x0a);
      if (nlIdx >= 0) {
        this.appendText(this.rxBuffer.subarray(0, nlIdx + 1));
        this.rxBuffer = this.rxBuffer.subarray(nlIdx + 1);
        continue;
      }

      const keep = this.trailingHeaderPrefixLength(this.rxBuffer);
      const flushCount = this.rxBuffer.length - keep;
      if (flushCount > 0) {
        this.appendText(this.rxBuffer.subarray(0, flushCount));
        this.rxBuffer = this.rxBuffer.subarray(flushCount);
      }
      return;
    }
  }

  findHeaderIndex(buf) {
    const limit = buf.length - 4;
    for (let i = 0; i <= limit; i++) {
      if (buf[i] === PROTOCOL.MAGIC_0 &&
          buf[i + 1] === PROTOCOL.MAGIC_1 &&
          buf[i + 2] === PROTOCOL.VERSION &&
          buf[i + 3] === PROTOCOL.STATUS_SIZE) {
        return i;
      }
    }
    return -1;
  }

  trailingHeaderPrefixLength(buf) {
    const n = buf.length;
    if (n >= 3 && buf[n - 3] === PROTOCOL.MAGIC_0 && buf[n - 2] === PROTOCOL.MAGIC_1 && buf[n - 1] === PROTOCOL.VERSION) return 3;
    if (n >= 2 && buf[n - 2] === PROTOCOL.MAGIC_0 && buf[n - 1] === PROTOCOL.MAGIC_1) return 2;
    if (n >= 1 && buf[n - 1] === PROTOCOL.MAGIC_0) return 1;
    return 0;
  }

  isPlausibleStatusFrame(frame) {
    return frame[6] <= 3 && frame[27] <= 5 && frame[34] <= 5 && frame[41] <= 5;
  }

  parseStatusFrame(frame) {
    const view = new DataView(frame.buffer, frame.byteOffset, frame.byteLength);
    return {
      sequence: view.getUint16(4, true),
      mode: frame[6],
      sessionFrames: view.getUint32(7, true),
      sessionBytes: view.getUint32(11, true),
      ramDrops: view.getUint16(15, true),
      fifoDrops: view.getUint16(17, true),
      sdErrors: view.getUint16(19, true),
      channels: [21, 28, 35].map((offset) => ({
        totalFrames: view.getUint32(offset, true),
        rate: view.getUint16(offset + 4, true),
        state: frame[offset + 6]
      }))
    };
  }

  appendText(bytes) {
    if (!bytes.length) return;
    this.textRemainder += this.textDecoder.decode(bytes, { stream: true });
    let idx;
    while ((idx = this.textRemainder.indexOf("\n")) >= 0) {
      const line = this.textRemainder.slice(0, idx).replace(/\r$/, "").trim();
      this.textRemainder = this.textRemainder.slice(idx + 1);
      if (line) this.onTextLine(line);
    }
    if (this.textRemainder.length > 2048) {
      this.onTextLine(this.textRemainder.slice(0, 200));
      this.textRemainder = this.textRemainder.slice(-256);
    }
  }
}

/* ============================================================================
 * Transports: Real Web Serial & In-Browser Protocol Simulator
 * ========================================================================== */

class WebSerialTransport {
  constructor({ onBytes, onDisconnect, onError }) {
    this.onBytes = onBytes;
    this.onDisconnect = onDisconnect;
    this.onError = onError;
    this.port = null;
    this.portOpened = false;
    this.reader = null;
    this.writer = null;
    this.readLoopPromise = null;
    this.closing = false;
    this.encoder = new TextEncoder();
    this.handleHardwareDisconnect = (event) => {
      if (this.port && event.target === this.port) {
        this.close("USB device unplugged");
      }
    };
  }

  async open({ filterByVidPid = true } = {}) {
    if (!("serial" in navigator)) {
      throw new Error("Web Serial API is not available in this browser.");
    }
    const options = filterByVidPid
      ? { filters: [{ usbVendorId: PROTOCOL.USB_VID, usbProductId: PROTOCOL.USB_PID }] }
      : {};

    let selectedPort;
    try {
      selectedPort = await navigator.serial.requestPort(options);
    } catch (err) {
      if (err && err.name === "NotFoundError") {
        return { cancelled: true };
      }
      throw err;
    }

    this.port = selectedPort;
    this.closing = false;
    this.portOpened = false;

    try {
      await this.port.open({ baudRate: 115200 });
      this.portOpened = true;
      this.writer = this.port.writable.getWriter();
      navigator.serial.addEventListener("disconnect", this.handleHardwareDisconnect);
      this.readLoopPromise = this.runReadLoop();

      const info = this.port.getInfo();
      const meta = info.usbVendorId !== undefined
        ? `USB 0x${info.usbVendorId.toString(16).toUpperCase().padStart(4, "0")} : 0x${(info.usbProductId || 0).toString(16).toUpperCase().padStart(4, "0")}`
        : "USB CDC Serial";
      return { cancelled: false, meta };
    } catch (err) {
      await this.close();
      throw err;
    }
  }

  async writeLine(line) {
    const activeWriter = this.writer;
    if (!activeWriter || this.closing) {
      throw new Error("Serial port is not connected");
    }
    await activeWriter.write(this.encoder.encode(`${line}\n`));
  }

  async runReadLoop() {
    const activeReader = this.port.readable.getReader();
    this.reader = activeReader;
    try {
      while (true) {
        const { value, done } = await activeReader.read();
        if (done) break;
        if (value && value.length) this.onBytes(value);
      }
    } catch (err) {
      if (!this.closing) {
        this.onError(`Serial read error: ${err.message}`);
      }
    } finally {
      try { activeReader.releaseLock(); } catch { /* noop */ }
      if (this.reader === activeReader) this.reader = null;
      if (!this.closing) {
        this.readLoopPromise = null;
        await this.close("Serial connection closed by device");
      }
    }
  }

  async close(reason = "Disconnected") {
    if (this.closing) return;
    this.closing = true;
    navigator.serial.removeEventListener("disconnect", this.handleHardwareDisconnect);

    const oldPort = this.port;
    const oldReader = this.reader;
    const oldWriter = this.writer;
    const wasOpened = this.portOpened;

    this.port = null;
    this.reader = null;
    this.writer = null;
    this.portOpened = false;

    try {
      if (oldReader) await oldReader.cancel().catch(() => {});
      if (this.readLoopPromise) await this.readLoopPromise.catch(() => {});
      if (oldWriter) {
        try { oldWriter.releaseLock(); } catch { /* noop */ }
      }
      if (wasOpened && oldPort) {
        await oldPort.close().catch(() => {});
      }
    } finally {
      this.readLoopPromise = null;
      this.closing = false;
      this.onDisconnect(reason);
    }
  }
}

class DemoDeviceTransport {
  constructor({ onBytes, onDisconnect }) {
    this.onBytes = onBytes;
    this.onDisconnect = onDisconnect;
    this.encoder = new TextEncoder();
    this.timer = null;
    this.active = false;
    this.seq = 0;
    this.mode = 0;
    this.sessionFrames = 0;
    this.sessionBytes = 0;
    this.ramDrops = 0;
    this.fifoDrops = 0;
    this.sdErrors = 0;
    this.bootTotals = [42_180, 118_904, 0];
    this.sdSettings = [
      { ...defaultChannelSettings(), mode: "fd", nominal_bitrate: 500_000, data_bitrate: 2_000_000, brs: true },
      { ...defaultChannelSettings(), mode: "classic", nominal_bitrate: 500_000, data_bitrate: 500_000 },
      { ...defaultChannelSettings(), enabled: false }
    ];
    this.ramSettings = cloneSettings(this.sdSettings);
  }

  async open() {
    this.active = true;
    this.timer = setInterval(() => this.emitStatusFrame(), 500);
    setTimeout(() => { if (this.active) this.emitStatusFrame(); }, 60);
    return { cancelled: false, meta: "Simulated STM32G474 · 2 Hz" };
  }

  async close(reason = "Demo stopped") {
    if (!this.active) return;
    this.active = false;
    if (this.timer) {
      clearInterval(this.timer);
      this.timer = null;
    }
    this.onDisconnect(reason);
  }

  emitFragmented(bytes) {
    if (!this.active) return;
    if (bytes.length > 10) {
      const split = 3 + Math.floor(Math.random() * (bytes.length - 6));
      this.onBytes(bytes.subarray(0, split));
      setTimeout(() => {
        if (this.active) this.onBytes(bytes.subarray(split));
      }, 6);
    } else {
      this.onBytes(bytes);
    }
  }

  emitText(text) {
    this.emitFragmented(this.encoder.encode(`${text}\r\n`));
  }

  emitStatusFrame() {
    if (!this.active) return;
    const frame = new Uint8Array(PROTOCOL.STATUS_SIZE);
    const view = new DataView(frame.buffer);
    frame[0] = PROTOCOL.MAGIC_0;
    frame[1] = PROTOCOL.MAGIC_1;
    frame[2] = PROTOCOL.VERSION;
    frame[3] = PROTOCOL.STATUS_SIZE;
    view.setUint16(4, this.seq, true);
    this.seq = (this.seq + 1) & 0xffff;
    frame[6] = this.mode;

    const baseRates = [1420, 680, 290];
    const rates = this.ramSettings.map((cfg, idx) => {
      if (!cfg.enabled) return 0;
      const wave = Math.sin(this.seq * 0.25 + idx * 1.8) * 0.22;
      const jitter = (Math.random() - 0.5) * 0.14;
      const boost = cfg.mode === "fd" ? 1.35 : 1.0;
      return Math.max(10, Math.round(baseRates[idx] * boost * (1 + wave + jitter)));
    });

    const halfSecFrames = rates.map((r) => Math.round(r * 0.5));
    for (let i = 0; i < 3; i++) {
      this.bootTotals[i] = (this.bootTotals[i] + halfSecFrames[i]) >>> 0;
    }

    if (this.mode === 2) {
      const deltaFrames = halfSecFrames[0] + halfSecFrames[1] + halfSecFrames[2];
      this.sessionFrames = (this.sessionFrames + deltaFrames) >>> 0;
      this.sessionBytes = (this.sessionBytes + deltaFrames * 28) >>> 0;
    }

    view.setUint32(7, this.sessionFrames, true);
    view.setUint32(11, this.sessionBytes, true);
    view.setUint16(15, this.ramDrops, true);
    view.setUint16(17, this.fifoDrops, true);
    view.setUint16(19, this.sdErrors, true);

    const offsets = [21, 28, 35];
    for (let i = 0; i < 3; i++) {
      const cfg = this.ramSettings[i];
      view.setUint32(offsets[i], this.bootTotals[i], true);
      view.setUint16(offsets[i] + 4, rates[i], true);
      frame[offsets[i] + 6] = cfg.enabled ? (i === 1 && !cfg.listen_only ? 2 : 1) : 0;
    }

    this.emitFragmented(frame);
  }

  async writeLine(line) {
    if (!this.active) throw new Error("Simulator not running");
    setTimeout(() => this.handleCommand(line.trim()), 25);
  }

  handleCommand(cmd) {
    if (!this.active) return;
    if (cmd === "HELP") {
      this.emitText("OK HELP GET SET SAVE LOAD DEFAULTS START STOP");
      return;
    }
    if (cmd === "GET") {
      const lines = ["OK BEGIN"];
      this.ramSettings.forEach((cfg, i) => {
        const kv = FIELDS.map((f) => `${f}=${toWireValue(f, cfg[f])}`).join(" ");
        lines.push(`CAN${i + 1} ${kv}`);
      });
      lines.push("OK END");
      this.emitText(lines.join("\r\n"));
      return;
    }
    if (cmd === "START") {
      if (this.mode !== 0) return this.emitText("ERR BUSY");
      this.ramSettings = cloneSettings(this.sdSettings);
      this.sessionFrames = 0;
      this.sessionBytes = 0;
      this.ramDrops = 0;
      this.fifoDrops = 0;
      this.sdErrors = 0;
      this.mode = 2;
      this.emitText("OK STARTED");
      this.emitStatusFrame();
      return;
    }
    if (cmd === "STOP") {
      if (this.mode !== 1 && this.mode !== 2) return this.emitText("ERR NOT_LOGGING");
      this.mode = 0;
      this.emitText("OK STOPPED");
      this.emitStatusFrame();
      return;
    }
    if (cmd === "SAVE") {
      if (this.mode !== 0) return this.emitText("ERR BUSY");
      this.sdSettings = cloneSettings(this.ramSettings);
      this.emitText("OK SAVED");
      return;
    }
    if (cmd === "LOAD") {
      if (this.mode !== 0) return this.emitText("ERR BUSY");
      this.ramSettings = cloneSettings(this.sdSettings);
      this.emitText("OK LOADED");
      return;
    }
    if (cmd === "DEFAULTS") {
      if (this.mode !== 0) return this.emitText("ERR BUSY");
      this.ramSettings = [defaultChannelSettings(), defaultChannelSettings(), defaultChannelSettings()];
      this.emitText("OK DEFAULTS (use SAVE to persist)");
      return;
    }
    const setMatch = cmd.match(/^SET\s+CAN([1-3])\s+(\S+)\s+(\S+)$/);
    if (setMatch) {
      if (this.mode !== 0) return this.emitText("ERR BUSY");
      const ch = Number(setMatch[1]) - 1;
      const field = setMatch[2];
      const rawVal = setMatch[3];
      if (!FIELDS.includes(field)) return this.emitText("ERR INVALID_VALUE");

      const candidate = { ...this.ramSettings[ch] };
      if (BOOL_FIELDS.has(field)) {
        if (rawVal !== "0" && rawVal !== "1") return this.emitText("ERR INVALID_VALUE");
        candidate[field] = rawVal === "1";
      } else if (field === "mode") {
        if (rawVal !== "classic" && rawVal !== "fd") return this.emitText("ERR INVALID_VALUE");
        candidate[field] = rawVal;
      } else {
        const parsed = Number(rawVal);
        if (!Number.isInteger(parsed)) return this.emitText("ERR INVALID_VALUE");
        candidate[field] = parsed;
      }
      if (validateChannelSettings(candidate).length > 0) {
        return this.emitText("ERR INVALID_VALUE");
      }
      this.ramSettings[ch] = candidate;
      this.emitText("OK SET");
      return;
    }
    this.emitText("ERR UNKNOWN_CMD");
  }
}

/* ============================================================================
 * Application State & DOM Bindings
 * ========================================================================== */

const $ = (sel) => document.querySelector(sel);

const dom = {
  connectBtn: $("#connect-btn"),
  connectAnyBtn: $("#connect-any-btn"),
  disconnectBtn: $("#disconnect-btn"),
  demoBtn: $("#demo-btn"),
  themeBtn: $("#theme-btn"),
  themeIconSun: $("#theme-icon-sun"),
  themeIconMoon: $("#theme-icon-moon"),
  themeLabel: $("#theme-label"),

  connDot: $("#conn-dot"),
  connStatus: $("#conn-status"),
  connMeta: $("#conn-meta"),
  browserBanner: $("#browser-banner"),
  errorBanner: $("#error-banner"),

  telemetryPill: $("#telemetry-pill"),
  telemetryText: $("#telemetry-text"),
  seqBadge: $("#seq-badge"),

  modePill: $("#logger-mode-pill"),
  statFrames: $("#stat-frames"),
  statBytes: $("#stat-bytes"),
  statThroughput: $("#stat-throughput"),
  statDuration: $("#stat-duration"),
  lossRam: $("#loss-ram"),
  lossFifo: $("#loss-fifo"),
  lossSd: $("#loss-sd"),
  lossRamCard: $("#loss-ram-card"),
  lossFifoCard: $("#loss-fifo-card"),
  lossSdCard: $("#loss-sd-card"),
  sdUnsavedNotice: $("#sd-unsaved-notice"),
  sdQuickSaveBtn: $("#sd-quick-save-btn"),
  startBtn: $("#start-btn"),
  stopBtn: $("#stop-btn"),

  settingsModeBadge: $("#settings-mode-badge"),
  importCfgBtn: $("#import-cfg-btn"),
  exportCfgBtn: $("#export-cfg-btn"),
  cfgFileInput: $("#cfg-file-input"),
  applyAllBtn: $("#apply-all-btn"),
  refreshBtn: $("#refresh-btn"),
  loadBtn: $("#load-btn"),
  saveBtn: $("#save-btn"),
  defaultsBtn: $("#defaults-btn"),
  saveDirtyDot: $("#save-dirty-dot"),
  settingsGrid: $("#settings-grid"),
  settingsStatus: $("#settings-status"),

  consoleLog: $("#console-log"),
  consoleForm: $("#console-form"),
  consoleInput: $("#console-input"),
  consoleSendBtn: $("#console-send-btn"),
  consoleGetBtn: $("#console-get-btn"),
  consoleHelpBtn: $("#console-help-btn"),
  consoleCopyBtn: $("#console-copy-btn"),
  consoleClearBtn: $("#console-clear-btn"),
  consoleFilters: $("#console-filters"),

  footerMode: $("#footer-mode"),
  footerUpdate: $("#footer-update")
};

const state = {
  connected: false,
  isDemo: false,
  connMeta: "VID 0xCAFE : PID 0x4010",
  busy: false,
  telemetryLive: false,
  settingsLoaded: false,
  offlineEdited: false,
  ramDiffersFromSd: false,
  mode: -1,
  lastSeq: null,
  lastBytesSample: null,
  loggingStartedAt: null,
  activeFilter: "all",

  peaks: [0, 0, 0],
  history: [[], [], []],

  deviceSettings: [defaultChannelSettings(), defaultChannelSettings(), defaultChannelSettings()],
  draftSettings: [defaultChannelSettings(), defaultChannelSettings(), defaultChannelSettings()],
  pendingGetBatch: null
};

let transport = null;
let commandQueue = Promise.resolve();
let activeWaiter = null;
let durationInterval = null;
const settingsCards = [];

const demuxer = new StreamDemuxer({
  onStatusFrame: handleStatusFrame,
  onTextLine: handleDeviceLine
});

/* ============================================================================
 * Theme Toggle (Light / Dark)
 * ========================================================================== */

function currentTheme() {
  return document.documentElement.dataset.theme === "light" ? "light" : "dark";
}

function applyTheme(theme, persist = true) {
  const next = theme === "light" ? "light" : "dark";
  document.documentElement.dataset.theme = next;

  const meta = document.querySelector('meta[name="theme-color"]');
  if (meta) meta.setAttribute("content", next === "light" ? "#eef2f6" : "#090d12");

  // Show the icon/label for the mode you will switch TO
  const isLight = next === "light";
  dom.themeIconSun.hidden = isLight;
  dom.themeIconMoon.hidden = !isLight;
  dom.themeLabel.textContent = isLight ? "Dark" : "Light";
  dom.themeBtn.setAttribute("aria-label", isLight ? "Switch to dark theme" : "Switch to light theme");

  if (persist) {
    try { localStorage.setItem(THEME_STORAGE_KEY, next); } catch { /* noop */ }
  }
}

/* ============================================================================
 * Console Logging
 * ========================================================================== */

function logEntry(kind, text) {
  const empty = dom.consoleLog.querySelector(".console-empty");
  if (empty) empty.remove();

  const atBottom = (dom.consoleLog.scrollHeight - dom.consoleLog.scrollTop - dom.consoleLog.clientHeight) < 28;

  const row = document.createElement("div");
  row.className = "log-row";
  row.dataset.kind = kind;
  if (!matchesFilter(kind, state.activeFilter)) {
    row.classList.add("hidden-by-filter");
  }

  const ts = document.createElement("span");
  ts.className = "log-ts";
  ts.textContent = formatTimeNow();

  const tag = document.createElement("span");
  tag.className = `log-tag ${kind}`;
  tag.textContent = kind.toUpperCase();

  const msg = document.createElement("span");
  msg.className = "log-msg";
  msg.textContent = text;

  row.append(ts, tag, msg);
  dom.consoleLog.append(row);

  while (dom.consoleLog.children.length > PROTOCOL.MAX_LOG_ENTRIES) {
    dom.consoleLog.firstElementChild.remove();
  }

  if (atBottom) {
    dom.consoleLog.scrollTop = dom.consoleLog.scrollHeight;
  }
}

function matchesFilter(kind, filter) {
  if (filter === "all") return true;
  if (filter === "tx") return kind === "tx";
  if (filter === "rx") return kind === "ok" || kind === "info";
  if (filter === "err") return kind === "err" || kind === "warn";
  return true;
}

function applyConsoleFilter(filter) {
  state.activeFilter = filter;
  dom.consoleFilters.querySelectorAll(".filter-btn").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.filter === filter);
  });
  dom.consoleLog.querySelectorAll(".log-row").forEach((row) => {
    row.classList.toggle("hidden-by-filter", !matchesFilter(row.dataset.kind, filter));
  });
  dom.consoleLog.scrollTop = dom.consoleLog.scrollHeight;
}

/* ============================================================================
 * Serialized Command Runner
 * ========================================================================== */

function rejectActiveWaiter(reason) {
  if (!activeWaiter) return;
  const waiter = activeWaiter;
  activeWaiter = null;
  clearTimeout(waiter.timer);
  waiter.reject(new Error(reason));
}

function sendCommand(command, { expect = "ok-or-err", timeoutMs = 2000, silent = false } = {}) {
  const trimmed = command.trim();
  if (!trimmed) return Promise.resolve(null);
  if (new TextEncoder().encode(trimmed).length > PROTOCOL.MAX_CMD_BYTES) {
    return Promise.reject(new Error(`Command exceeds ${PROTOCOL.MAX_CMD_BYTES}-byte limit`));
  }

  const task = commandQueue.then(async () => {
    if (!transport || !state.connected) {
      throw new Error("Not connected to a device");
    }

    if (!silent) logEntry("tx", trimmed);

    if (expect === "none") {
      await transport.writeLine(trimmed);
      return null;
    }

    return new Promise(async (resolve, reject) => {
      const timer = setTimeout(() => {
        if (activeWaiter && activeWaiter.reject === reject) {
          activeWaiter = null;
          reject(new Error(`Timed out waiting for response to "${trimmed}"`));
        }
      }, timeoutMs);

      activeWaiter = { expect, resolve, reject, timer };

      try {
        await transport.writeLine(trimmed);
      } catch (err) {
        clearTimeout(timer);
        if (activeWaiter && activeWaiter.reject === reject) activeWaiter = null;
        reject(err);
      }
    });
  });

  commandQueue = task.catch(() => {});
  return task;
}

/* ============================================================================
 * Telemetry & Protocol Handlers
 * ========================================================================== */

function handleStatusFrame(pkt) {
  if (state.lastSeq !== null) {
    const expected = (state.lastSeq + 1) & 0xffff;
    if (pkt.sequence !== expected) {
      const missed = (pkt.sequence - state.lastSeq - 1) & 0xffff;
      if (missed > 0 && missed < 1000) {
        logEntry("warn", `Skipped ${missed} status frame${missed === 1 ? "" : "s"} (seq ${state.lastSeq} → ${pkt.sequence})`);
      }
    }
  }
  state.lastSeq = pkt.sequence;
  state.telemetryLive = true;

  const prevMode = state.mode;
  state.mode = pkt.mode;

  const isLoggingNow = pkt.mode === 1 || pkt.mode === 2;
  const wasLogging = prevMode === 1 || prevMode === 2;
  if (isLoggingNow && !wasLogging) {
    state.loggingStartedAt = Date.now();
    state.lastBytesSample = { bytes: pkt.sessionBytes, ts: Date.now() };
    startDurationTicker();
  } else if (!isLoggingNow && wasLogging) {
    stopDurationTicker();
    state.loggingStartedAt = null;
    state.lastBytesSample = null;
  }

  let throughputText = isLoggingNow ? "0 B/s" : "—";
  const now = Date.now();
  if (isLoggingNow && state.lastBytesSample) {
    const dtSec = (now - state.lastBytesSample.ts) / 1000;
    const dBytes = pkt.sessionBytes - state.lastBytesSample.bytes;
    if (dtSec > 0.1 && dBytes >= 0) {
      throughputText = `${formatBytes(Math.round(dBytes / dtSec))}/s`;
    }
  }
  state.lastBytesSample = { bytes: pkt.sessionBytes, ts: now };

  dom.telemetryPill.classList.add("live");
  dom.telemetryText.textContent = state.isDemo ? "Simulated live" : "Telemetry live";
  dom.seqBadge.textContent = `SEQ ${pkt.sequence}`;

  const meta = MODE_META[pkt.mode] || { name: "Unknown", cls: "" };
  dom.modePill.textContent = meta.name.toUpperCase();
  dom.modePill.className = `mode-pill ${meta.cls}`;
  dom.errorBanner.hidden = pkt.mode !== 3;

  dom.statFrames.textContent = numFmt.format(pkt.sessionFrames);
  dom.statBytes.textContent = formatBytes(pkt.sessionBytes);
  dom.statThroughput.textContent = throughputText;
  if (!isLoggingNow) dom.statDuration.textContent = "—";

  updateHealthCell(dom.lossRamCard, dom.lossRam, pkt.ramDrops, "alert-warn");
  updateHealthCell(dom.lossFifoCard, dom.lossFifo, pkt.fifoDrops, "alert-warn");
  updateHealthCell(dom.lossSdCard, dom.lossSd, pkt.sdErrors, "alert-err");

  pkt.channels.forEach((ch, idx) => {
    const n = idx + 1;
    const bus = BUS_STATES[ch.state] || { label: "Unknown", cls: "state-unknown", tone: "tone-dim" };

    if (ch.rate > state.peaks[idx]) state.peaks[idx] = ch.rate;
    const hist = state.history[idx];
    hist.push(ch.rate);
    if (hist.length > PROTOCOL.SPARK_POINTS) hist.shift();

    $(`#ch-rate-${n}`).textContent = numFmt.format(ch.rate);
    $(`#ch-peak-${n}`).textContent = numFmt.format(state.peaks[idx]);
    $(`#ch-total-${n}`).textContent = numFmt.format(ch.totalFrames);

    const stateEl = $(`#ch-state-${n}`);
    stateEl.textContent = bus.label.toUpperCase();
    stateEl.className = `state-pill ${bus.cls}`;

    $(`#ch-card-${n}`).className = `channel-pane ${bus.tone}`;
    renderSparkline(n, hist);
  });

  dom.footerUpdate.textContent = `Updated ${formatTimeNow()} · seq ${pkt.sequence}`;
  syncControls();
}

function updateHealthCell(cardEl, valEl, count, alertClass) {
  valEl.textContent = count >= 65535 ? "65,535+" : numFmt.format(count);
  cardEl.classList.toggle(alertClass, count > 0);
}

function renderSparkline(channelNum, samples) {
  const line = $(`#ch-spark-${channelNum}`);
  const area = $(`#ch-area-${channelNum}`);
  if (!samples.length) {
    line.setAttribute("points", "");
    area.setAttribute("d", "");
    return;
  }

  const width = 240;
  const height = 40;
  const padTop = 4;
  const padBottom = 3;
  const maxVal = Math.max(100, ...samples);
  const stepX = width / Math.max(1, PROTOCOL.SPARK_POINTS - 1);
  const startX = width - (samples.length - 1) * stepX;

  const coords = samples.map((val, i) => {
    const x = +(startX + i * stepX).toFixed(1);
    const ratio = val / maxVal;
    const y = +(height - padBottom - ratio * (height - padTop - padBottom)).toFixed(1);
    return [x, y];
  });

  line.setAttribute("points", coords.map(([x, y]) => `${x},${y}`).join(" "));
  const first = coords[0];
  const last = coords[coords.length - 1];
  area.setAttribute(
    "d",
    `M ${first[0]} ${height} L ${coords.map(([x, y]) => `${x} ${y}`).join(" L ")} L ${last[0]} ${height} Z`
  );
}

function handleDeviceLine(line) {
  if (line === "OK BEGIN") {
    state.pendingGetBatch = cloneSettings(state.deviceSettings);
    return;
  }

  const canMatch = line.match(/^CAN([1-3])\s+(.+)$/);
  if (canMatch) {
    const idx = Number(canMatch[1]) - 1;
    const base = state.pendingGetBatch ? state.pendingGetBatch[idx] : state.deviceSettings[idx];
    const parsed = { ...base };

    for (const token of canMatch[2].split(/\s+/)) {
      const eq = token.indexOf("=");
      if (eq < 1) continue;
      const key = token.slice(0, eq);
      const val = token.slice(eq + 1);
      if (!FIELDS.includes(key)) continue;
      parsed[key] = BOOL_FIELDS.has(key)
        ? val === "1"
        : (key === "mode" ? val : Number(val));
    }

    if (state.pendingGetBatch) {
      state.pendingGetBatch[idx] = parsed;
    } else {
      state.deviceSettings[idx] = parsed;
      state.draftSettings[idx] = { ...parsed };
      syncSettingsCardFromDraft(idx);
      updateChannelConfigSummaries();
    }
    return;
  }

  if (line === "OK END") {
    let preservedOfflineDiffs = false;
    if (state.pendingGetBatch) {
      const isInitialSync = !state.settingsLoaded;
      for (let i = 0; i < 3; i++) {
        const hadLiveDraft = !isInitialSync && isChannelDirty(i);
        state.deviceSettings[i] = state.pendingGetBatch[i];

        if (isInitialSync && state.offlineEdited) {
          // Keep user's offline draft intact so they can review diffs and Apply all
          refreshChannelDirtyVisuals(i);
          if (isChannelDirty(i)) preservedOfflineDiffs = true;
        } else if (isInitialSync || !hadLiveDraft) {
          state.draftSettings[i] = { ...state.deviceSettings[i] };
          syncSettingsCardFromDraft(i);
        } else {
          refreshChannelDirtyVisuals(i);
        }
      }
      state.pendingGetBatch = null;
    }
    state.settingsLoaded = true;
    state.offlineEdited = false;

    if (preservedOfflineDiffs) {
      logEntry("info", "Kept your offline configuration edits — click Apply all to push to device or Reset to match device.");
      dom.settingsStatus.textContent = "Offline edits differ from device RAM. Click Apply all to send, or Reset per channel.";
    } else {
      dom.settingsStatus.textContent = "Synced with device RAM. Apply changes, then Save SD (or export CANCFG.TXT).";
    }

    updateChannelConfigSummaries();
    syncControls();
    resolveWaiterIfMatched(line, "get");
    return;
  }

  if (line.startsWith("ERR")) {
    logEntry("err", line);
    resolveWaiterIfMatched(line, "err");
    return;
  }

  if (line.startsWith("OK")) {
    logEntry("ok", line);
    if (line === "OK SAVED" || line === "OK LOADED" || line === "OK STARTED") {
      state.ramDiffersFromSd = false;
    } else if (line.startsWith("OK DEFAULTS")) {
      state.ramDiffersFromSd = true;
    }
    resolveWaiterIfMatched(line, "ok");
    syncControls();
    return;
  }

  logEntry("info", line);
}

function resolveWaiterIfMatched(line, category) {
  if (!activeWaiter) return;
  const { expect, resolve, reject, timer } = activeWaiter;

  if (category === "err") {
    activeWaiter = null;
    clearTimeout(timer);
    reject(new Error(line));
    return;
  }

  if ((expect === "get" && category === "get") ||
      (expect === "ok-or-err" && category === "ok")) {
    activeWaiter = null;
    clearTimeout(timer);
    resolve(line);
  }
}

/* ============================================================================
 * Settings Panel & Offline SD Card Prep
 * ========================================================================== */

function buildSettingsCards() {
  dom.settingsGrid.replaceChildren();
  settingsCards.length = 0;

  for (let idx = 0; idx < 3; idx++) {
    const ch = idx + 1;
    const card = document.createElement("section");
    card.className = "ch-settings-card";
    card.dataset.channel = String(ch);

    card.innerHTML = `
      <div class="ch-settings-head">
        <strong>CAN ${ch}</strong>
        <div class="ch-badge-row">
          <span class="mini-pill" data-badge="normal" hidden title="Listen-only disabled: node may ACK bus traffic">NORMAL ACK</span>
          <span class="mini-pill" data-badge="dirty" hidden>EDITED</span>
        </div>
      </div>

      <label class="field">
        <div class="field-label-row">
          <span class="field-label">Protocol mode</span>
        </div>
        <select data-field="mode">
          <option value="classic">Classic CAN</option>
          <option value="fd">CAN FD</option>
        </select>
      </label>

      <label class="field">
        <div class="field-label-row">
          <span class="field-label">Nominal bitrate</span>
          <span class="field-note">10k–1M</span>
        </div>
        <input data-field="nominal_bitrate" type="number" min="10000" max="1000000" step="1000">
        <div class="presets" data-presets="nominal_bitrate">
          ${NOMINAL_PRESETS.map((p) => `<button type="button" class="preset-btn" data-val="${p.value}">${p.label}</button>`).join("")}
        </div>
      </label>

      <label class="field">
        <div class="field-label-row">
          <span class="field-label">Data bitrate</span>
          <span class="field-note">FD only · 10k–5M</span>
        </div>
        <input data-field="data_bitrate" type="number" min="10000" max="5000000" step="1000">
        <div class="presets" data-presets="data_bitrate">
          ${DATA_PRESETS.map((p) => `<button type="button" class="preset-btn" data-val="${p.value}">${p.label}</button>`).join("")}
        </div>
      </label>

      <div class="checks-grid">
        <label class="check-item"><input data-field="enabled" type="checkbox"><span>Enabled</span></label>
        <label class="check-item"><input data-field="brs" type="checkbox"><span>BRS</span></label>
        <label class="check-item"><input data-field="listen_only" type="checkbox"><span>Listen only</span></label>
        <label class="check-item"><input data-field="auto_retransmission" type="checkbox"><span>Auto retry</span></label>
        <label class="check-item"><input data-field="accept_standard" type="checkbox"><span>Std 11-bit</span></label>
        <label class="check-item"><input data-field="accept_extended" type="checkbox"><span>Ext 29-bit</span></label>
        <label class="check-item"><input data-field="accept_remote" type="checkbox"><span>Remote RTR</span></label>
      </div>

      <div class="ch-card-actions">
        <button type="button" class="btn btn-apply" data-action="apply" disabled>Apply CAN ${ch}</button>
        <button type="button" class="btn btn-xs btn-ghost" data-action="revert" disabled title="Revert changes on CAN ${ch}">Reset</button>
      </div>
    `;

    for (const field of FIELDS) {
      const input = card.querySelector(`[data-field="${field}"]`);
      const evt = input.type === "number" ? "input" : "change";
      input.addEventListener(evt, () => {
        const draft = state.draftSettings[idx];
        if (BOOL_FIELDS.has(field)) {
          draft[field] = input.checked;
        } else if (field === "mode") {
          draft.mode = input.value;
          if (draft.mode === "classic") {
            draft.brs = false;
            card.querySelector('[data-field="brs"]').checked = false;
            // Ensure classic mode always retains a valid data_bitrate for CANCFG.TXT
            if (!Number.isInteger(draft.data_bitrate) ||
                draft.data_bitrate < PROTOCOL.DATA_MIN ||
                draft.data_bitrate > PROTOCOL.DATA_MAX) {
              draft.data_bitrate = Number.isInteger(draft.nominal_bitrate) ? draft.nominal_bitrate : 125_000;
              card.querySelector('[data-field="data_bitrate"]').value = String(draft.data_bitrate);
            }
          }
        } else {
          draft[field] = input.value === "" ? NaN : Number(input.value);
        }

        if (!state.connected) state.offlineEdited = true;
        refreshChannelDirtyVisuals(idx);
        updateChannelConfigSummaries();
        syncControls();
      });
    }

    card.querySelectorAll(".presets").forEach((group) => {
      const field = group.dataset.presets;
      group.querySelectorAll(".preset-btn").forEach((btn) => {
        btn.addEventListener("click", () => {
          const val = Number(btn.dataset.val);
          state.draftSettings[idx][field] = val;
          card.querySelector(`[data-field="${field}"]`).value = String(val);
          if (!state.connected) state.offlineEdited = true;
          refreshChannelDirtyVisuals(idx);
          updateChannelConfigSummaries();
          syncControls();
        });
      });
    });

    card.querySelector('[data-action="apply"]').addEventListener("click", () => applyChannel(idx));
    card.querySelector('[data-action="revert"]').addEventListener("click", () => {
      state.draftSettings[idx] = state.connected
        ? { ...state.deviceSettings[idx] }
        : defaultChannelSettings();
      syncSettingsCardFromDraft(idx);
      updateChannelConfigSummaries();
      syncControls();
    });

    dom.settingsGrid.append(card);
    settingsCards.push(card);
    syncSettingsCardFromDraft(idx);
  }
}

function syncSettingsCardFromDraft(idx) {
  const card = settingsCards[idx];
  const draft = state.draftSettings[idx];
  for (const field of FIELDS) {
    const input = card.querySelector(`[data-field="${field}"]`);
    if (BOOL_FIELDS.has(field)) {
      input.checked = Boolean(draft[field]);
    } else {
      input.value = Number.isNaN(draft[field]) ? "" : String(draft[field]);
    }
  }
  refreshChannelDirtyVisuals(idx);
}

function isChannelDirty(idx) {
  const baseline = state.connected ? state.deviceSettings[idx] : defaultChannelSettings();
  const draft = state.draftSettings[idx];
  return FIELDS.some((f) => baseline[f] !== draft[f]);
}

function refreshChannelDirtyVisuals(idx) {
  const card = settingsCards[idx];
  const draft = state.draftSettings[idx];
  const dirty = state.connected ? (state.settingsLoaded && isChannelDirty(idx)) : isChannelDirty(idx);
  const errs = validateChannelSettings(draft);

  card.classList.toggle("dirty", dirty);
  const dirtyBadge = card.querySelector('[data-badge="dirty"]');
  dirtyBadge.hidden = !dirty;
  dirtyBadge.textContent = state.connected ? "EDITED" : "MODIFIED";
  card.querySelector('[data-badge="normal"]').hidden = draft.listen_only;

  const nomInput = card.querySelector('[data-field="nominal_bitrate"]');
  const dataInput = card.querySelector('[data-field="data_bitrate"]');
  const nomValid = Number.isInteger(draft.nominal_bitrate) &&
    draft.nominal_bitrate >= PROTOCOL.NOMINAL_MIN &&
    draft.nominal_bitrate <= PROTOCOL.NOMINAL_MAX;
  const dataValid = Number.isInteger(draft.data_bitrate) &&
    draft.data_bitrate >= PROTOCOL.DATA_MIN &&
    draft.data_bitrate <= PROTOCOL.DATA_MAX;

  nomInput.classList.toggle("invalid", !nomValid);
  dataInput.classList.toggle("invalid", !dataValid);
  card.dataset.valid = errs.length === 0 ? "1" : "0";
}

function updateChannelConfigSummaries() {
  for (let idx = 0; idx < 3; idx++) {
    const el = $(`#ch-cfg-${idx + 1}`);
    const source = (state.connected && state.settingsLoaded)
      ? state.deviceSettings[idx]
      : state.draftSettings[idx];

    if (!source.enabled) {
      el.textContent = state.connected ? "Disabled" : "Offline · Disabled";
      continue;
    }

    const parts = [];
    if (!state.connected) parts.push("Offline");
    if (source.mode === "fd") {
      parts.push(`FD ${formatBitrate(source.nominal_bitrate)}/${formatBitrate(source.data_bitrate)}`);
      if (source.brs) parts.push("BRS");
    } else {
      parts.push(`Classic ${formatBitrate(source.nominal_bitrate)}`);
    }
    parts.push(source.listen_only ? "Listen-only" : "Normal ACK");
    el.textContent = parts.join(" · ");
  }
}

async function handleImportCanCfg(file) {
  if (!file) return;
  try {
    const text = await file.text();
    const { settings, warnings } = parseCanCfg(text);
    warnings.forEach((w) => logEntry("warn", `${file.name}: ${w}`));

    state.draftSettings = cloneSettings(settings);
    if (!state.connected) state.offlineEdited = true;

    for (let i = 0; i < 3; i++) syncSettingsCardFromDraft(i);
    updateChannelConfigSummaries();
    syncControls();

    logEntry("ok", `Imported ${file.name} (validated v${PROTOCOL.VERSION}, 30 keys across CAN1–CAN3)`);
    dom.settingsStatus.textContent = state.connected
      ? `Loaded ${file.name} into editor. Review EDITED channels and click Apply all, then Save SD.`
      : `Loaded ${file.name} into Offline SD Prep. Edit values or Export CANCFG.TXT when ready.`;
  } catch (err) {
    logEntry("err", `Import failed for ${file.name}: ${err.message}`);
    if (Array.isArray(err.details)) {
      err.details.slice(0, 12).forEach((detail) => logEntry("err", `  • ${detail}`));
      if (err.details.length > 12) {
        logEntry("err", `  • …and ${err.details.length - 12} more validation error(s)`);
      }
    }
    dom.settingsStatus.textContent = `Could not import ${file.name}: ${err.message} (see console).`;
  }
}

function handleExportCanCfg() {
  try {
    const content = serializeCanCfg(state.draftSettings);
    const blob = new Blob([content], { type: "text/plain;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const link = document.createElement("a");
    link.href = url;
    link.download = "CANCFG.TXT";
    document.body.append(link);
    link.click();
    link.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);

    const anyLiveUnapplied = state.connected && [0, 1, 2].some((i) => isChannelDirty(i));
    logEntry(
      "ok",
      anyLiveUnapplied
        ? "Exported CANCFG.TXT from current editor drafts (includes unapplied channel edits)"
        : "Exported CANCFG.TXT (version=1, ready for SD card root 0:/CANCFG.TXT)"
    );
    dom.settingsStatus.textContent = "Downloaded CANCFG.TXT — copy it to the root of the logger's SD card.";
  } catch (err) {
    logEntry("err", `Export blocked: ${err.message}`);
    dom.settingsStatus.textContent = `Cannot export CANCFG.TXT until validation errors are fixed.`;
  }
}

/* ============================================================================
 * UI State Synchronization
 * ========================================================================== */

function syncControls() {
  const { connected, isDemo, busy, settingsLoaded, mode } = state;
  const inStandby = connected && mode === 0;
  const isLogging = connected && (mode === 1 || mode === 2);
  const offlineMode = !connected;

  dom.connDot.className = `dot ${connected ? (isDemo ? "demo" : "connected") : ""}`;
  dom.connStatus.textContent = connected ? (isDemo ? "Demo Simulator" : "Connected") : "Disconnected";
  dom.connMeta.textContent = state.connMeta;

  dom.connectBtn.hidden = connected;
  dom.connectAnyBtn.hidden = connected;
  dom.demoBtn.hidden = connected;
  dom.disconnectBtn.hidden = !connected;

  dom.startBtn.disabled = !inStandby || busy;
  dom.stopBtn.disabled = !isLogging || busy;

  // Settings mode badge & footer status
  if (offlineMode) {
    dom.settingsModeBadge.textContent = "OFFLINE SD PREP";
    dom.settingsModeBadge.className = "mode-pill mode-offline";
    dom.footerMode.textContent = "Offline SD Prep";
  } else if (inStandby) {
    dom.settingsModeBadge.textContent = "STANDBY · EDITABLE";
    dom.settingsModeBadge.className = "mode-pill mode-standby";
    dom.footerMode.textContent = isDemo ? "Demo Simulator" : "USB CDC Connected";
  } else {
    dom.settingsModeBadge.textContent = isLogging ? "LOCKED · LOGGING" : "LOCKED";
    dom.settingsModeBadge.className = `mode-pill ${mode === 3 ? "mode-error" : "mode-idle"}`;
    dom.footerMode.textContent = isDemo ? "Demo Simulator" : "USB CDC Connected";
  }

  const canEdit = offlineMode || (inStandby && settingsLoaded && !busy);
  const allCardsValid = settingsCards.every((c) => c.dataset.valid === "1");
  const dirtyChannels = [0, 1, 2].filter((i) => isChannelDirty(i));

  dom.importCfgBtn.disabled = !canEdit;
  dom.exportCfgBtn.disabled = !allCardsValid;

  dom.applyAllBtn.hidden = !connected || dirtyChannels.length === 0;
  dom.applyAllBtn.disabled = !inStandby || !settingsLoaded || busy || !allCardsValid;
  dom.applyAllBtn.textContent = dirtyChannels.length > 1 ? `Apply all (${dirtyChannels.length})` : "Apply changes";

  dom.refreshBtn.disabled = !connected || busy;
  dom.loadBtn.disabled = !inStandby || busy;
  dom.saveBtn.disabled = !inStandby || !settingsLoaded || busy;
  dom.defaultsBtn.disabled = offlineMode ? false : (!inStandby || busy);

  const showUnsavedSd = inStandby && settingsLoaded && state.ramDiffersFromSd;
  dom.saveDirtyDot.hidden = !showUnsavedSd;
  dom.sdUnsavedNotice.hidden = !showUnsavedSd;
  dom.sdQuickSaveBtn.disabled = busy;

  dom.consoleInput.disabled = !connected || busy;
  dom.consoleSendBtn.disabled = !connected || busy;
  dom.consoleGetBtn.disabled = !connected || busy;
  dom.consoleHelpBtn.disabled = !connected || busy;

  settingsCards.forEach((card, idx) => {
    const draft = state.draftSettings[idx];
    const isFd = draft.mode === "fd";

    card.querySelectorAll("[data-field]").forEach((input) => {
      const f = input.dataset.field;
      const fdOnly = f === "brs" || f === "data_bitrate";
      const disabled = !canEdit || (fdOnly && !isFd);
      input.disabled = disabled;
      if (input.type === "checkbox") {
        input.closest(".check-item").classList.toggle("disabled", disabled);
      }
    });

    card.querySelectorAll('.presets[data-presets="nominal_bitrate"] .preset-btn').forEach((b) => {
      b.disabled = !canEdit;
    });
    card.querySelectorAll('.presets[data-presets="data_bitrate"] .preset-btn').forEach((b) => {
      b.disabled = !canEdit || !isFd;
    });

    const dirty = isChannelDirty(idx);
    const valid = card.dataset.valid === "1";
    const applyBtn = card.querySelector('[data-action="apply"]');
    const revertBtn = card.querySelector('[data-action="revert"]');

    applyBtn.hidden = offlineMode;
    applyBtn.disabled = !inStandby || !settingsLoaded || busy || !dirty || !valid;
    revertBtn.disabled = !canEdit || !dirty;
    revertBtn.textContent = offlineMode ? "Default" : "Reset";
  });
}

/* ============================================================================
 * Device Actions
 * ========================================================================== */

async function withBusy(statusMessage, fn) {
  if (state.busy) return;
  state.busy = true;
  if (statusMessage) dom.settingsStatus.textContent = statusMessage;
  syncControls();
  try {
    await fn();
  } finally {
    state.busy = false;
    syncControls();
  }
}

async function fetchSettings({ silent = false } = {}) {
  await sendCommand("GET", { expect: "get", timeoutMs: 2500, silent });
}

async function applyChannel(idx) {
  await applyChannels([idx]);
}

async function applyChannels(indices) {
  const targets = indices.filter((idx) => isChannelDirty(idx));
  if (!targets.length) return;

  for (const idx of targets) {
    const draft = state.draftSettings[idx].mode === "classic"
      ? { ...state.draftSettings[idx], brs: false }
      : { ...state.draftSettings[idx] };
    const errs = validateChannelSettings(draft);
    if (errs.length > 0) {
      logEntry("err", `CAN ${idx + 1} validation failed: ${errs.join("; ")}`);
      return;
    }
  }

  const label = targets.length === 1 ? `CAN ${targets[0] + 1}` : `${targets.length} channels`;
  await withBusy(`Applying settings to ${label}…`, async () => {
    let appliedAny = false;
    try {
      for (const idx of targets) {
        const ch = idx + 1;
        const draft = state.draftSettings[idx].mode === "classic"
          ? { ...state.draftSettings[idx], brs: false }
          : { ...state.draftSettings[idx] };
        const changes = orderedChanges(state.deviceSettings[idx], draft);
        for (const field of changes) {
          await sendCommand(`SET CAN${ch} ${field} ${toWireValue(field, draft[field])}`);
          state.deviceSettings[idx][field] = draft[field];
          appliedAny = true;
        }
        state.draftSettings[idx] = { ...state.deviceSettings[idx] };
      }
      if (appliedAny) state.ramDiffersFromSd = true;
      await fetchSettings({ silent: true });
      dom.settingsStatus.textContent = `Updated ${label} in RAM. Click Save SD to persist to CANCFG.TXT.`;
    } catch (err) {
      logEntry("err", `Apply halted: ${err.message}`);
      if (appliedAny) state.ramDiffersFromSd = true;
      targets.forEach((idx) => { state.draftSettings[idx] = { ...state.deviceSettings[idx] }; });
      await fetchSettings({ silent: true }).catch(() => {});
      dom.settingsStatus.textContent = `Device rejected a setting (${err.message}); resynced actual values.`;
    }
  });
}

async function runSimpleAction(command, { busyMsg, reloadSettings = false, resetAllDrafts = false } = {}) {
  await withBusy(busyMsg, async () => {
    try {
      await sendCommand(command);
      if (resetAllDrafts) {
        state.draftSettings = cloneSettings(state.deviceSettings);
      }
      if (reloadSettings) {
        await fetchSettings({ silent: true });
      }
    } catch (err) {
      logEntry("err", `${command} failed: ${err.message}`);
      dom.settingsStatus.textContent = `${command} failed: ${err.message}`;
    }
  });
}

async function connect({ demo = false, filterByVidPid = true } = {}) {
  if (transport) return;

  demuxer.reset();
  const nextTransport = demo
    ? new DemoDeviceTransport({
        onBytes: (chunk) => demuxer.push(chunk),
        onDisconnect: (reason) => handleTransportClosed(reason)
      })
    : new WebSerialTransport({
        onBytes: (chunk) => demuxer.push(chunk),
        onDisconnect: (reason) => handleTransportClosed(reason),
        onError: (msg) => logEntry("err", msg)
      });

  try {
    const result = await nextTransport.open({ filterByVidPid });
    if (result.cancelled) return;

    transport = nextTransport;
    state.connected = true;
    state.isDemo = demo;
    state.connMeta = result.meta;
    state.telemetryLive = false;
    state.settingsLoaded = false;
    state.ramDiffersFromSd = false;
    state.mode = -1;
    state.lastSeq = null;
    state.peaks = [0, 0, 0];
    state.history = [[], [], []];

    syncControls();
    logEntry("ok", demo ? "Demo simulator started (42-byte binary + ASCII protocol)" : `Connected (${result.meta})`);

    await withBusy(demo ? "Loading channel settings from device…" : "Loading saved CAN settings from SD…", async () => {
      let sdLoadError = null;
      if (!demo) {
        try {
          await sendCommand("LOAD", { timeoutMs: 3000 });
        } catch (err) {
          sdLoadError = err;
          logEntry("warn", `Could not load CANCFG.TXT from SD: ${err.message}`);
        }
      }

      try {
        await fetchSettings();
        if (sdLoadError) {
          dom.settingsStatus.textContent = `SD restore failed (${sdLoadError.message}); showing current device RAM settings.`;
        } else if (!demo) {
          dom.settingsStatus.textContent = "Loaded CANCFG.TXT from SD and synchronized channel settings.";
        }
      } catch (err) {
        logEntry("warn", `Initial settings read did not complete: ${err.message}`);
        dom.settingsStatus.textContent = sdLoadError
          ? `SD restore failed (${sdLoadError.message}); settings read failed (${err.message}). Try Refresh.`
          : `Connected, but settings read failed (${err.message}). Try Refresh.`;
      }
    });
  } catch (err) {
    logEntry("err", `Connection failed: ${err.message}`);
    transport = null;
    syncControls();
  }
}

async function disconnect() {
  if (!transport) return;
  await transport.close("Disconnected by user");
}

function handleTransportClosed(reason) {
  rejectActiveWaiter("Connection closed");
  stopDurationTicker();

  const wasDemo = state.isDemo;
  const hadLiveSettings = state.settingsLoaded && !wasDemo;

  transport = null;
  commandQueue = Promise.resolve();
  demuxer.reset();

  state.connected = false;
  state.isDemo = false;
  state.busy = false;
  state.telemetryLive = false;
  state.settingsLoaded = false;
  state.ramDiffersFromSd = false;
  state.mode = -1;
  state.lastSeq = null;
  state.lastBytesSample = null;
  state.loggingStartedAt = null;
  state.connMeta = "VID 0xCAFE : PID 0x4010";
  state.peaks = [0, 0, 0];
  state.history = [[], [], []];
  state.deviceSettings = [defaultChannelSettings(), defaultChannelSettings(), defaultChannelSettings()];

  // Retain real hardware settings in offline editor after disconnect; reset after Demo
  if (!hadLiveSettings) {
    state.draftSettings = [defaultChannelSettings(), defaultChannelSettings(), defaultChannelSettings()];
    state.offlineEdited = false;
  }

  dom.telemetryPill.classList.remove("live");
  dom.telemetryText.textContent = "Waiting for device";
  dom.seqBadge.textContent = "SEQ —";
  dom.modePill.textContent = "DISCONNECTED";
  dom.modePill.className = "mode-pill mode-disconnected";
  dom.errorBanner.hidden = true;

  dom.statFrames.textContent = "—";
  dom.statBytes.textContent = "—";
  dom.statThroughput.textContent = "—";
  dom.statDuration.textContent = "—";

  for (const [card, val] of [
    [dom.lossRamCard, dom.lossRam],
    [dom.lossFifoCard, dom.lossFifo],
    [dom.lossSdCard, dom.lossSd]
  ]) {
    val.textContent = "—";
    card.classList.remove("alert-warn", "alert-err");
  }

  for (let i = 1; i <= 3; i++) {
    $(`#ch-rate-${i}`).textContent = "—";
    $(`#ch-peak-${i}`).textContent = "—";
    $(`#ch-total-${i}`).textContent = "—";
    $(`#ch-state-${i}`).textContent = "NO DATA";
    $(`#ch-state-${i}`).className = "state-pill state-unknown";
    $(`#ch-card-${i}`).className = "channel-pane tone-dim";
    renderSparkline(i, []);
    syncSettingsCardFromDraft(i - 1);
  }

  updateChannelConfigSummaries();
  dom.settingsStatus.textContent = hadLiveSettings
    ? "Offline SD Prep active (kept last device settings). Edit or export CANCFG.TXT."
    : "Offline SD Prep active — edit channels and export CANCFG.TXT, or connect a logger.";
  dom.footerUpdate.textContent = "No telemetry received";

  syncControls();
  logEntry("info", reason);
}

/* ============================================================================
 * Session Duration Ticker
 * ========================================================================== */

function startDurationTicker() {
  stopDurationTicker();
  const tick = () => {
    if (state.loggingStartedAt !== null) {
      dom.statDuration.textContent = formatDuration(Date.now() - state.loggingStartedAt);
    }
  };
  tick();
  durationInterval = setInterval(tick, 1000);
}

function stopDurationTicker() {
  if (durationInterval) {
    clearInterval(durationInterval);
    durationInterval = null;
  }
}

/* ============================================================================
 * Event Wiring & Boot
 * ========================================================================== */

function init() {
  applyTheme(currentTheme(), false);

  if (window.matchMedia) {
    window.matchMedia("(prefers-color-scheme: light)").addEventListener("change", (e) => {
      try {
        if (!localStorage.getItem(THEME_STORAGE_KEY)) {
          applyTheme(e.matches ? "light" : "dark", false);
        }
      } catch { /* noop */ }
    });
  }

  dom.themeBtn.addEventListener("click", () => {
    applyTheme(currentTheme() === "light" ? "dark" : "light", true);
  });

  buildSettingsCards();
  updateChannelConfigSummaries();

  if (!("serial" in navigator)) {
    dom.browserBanner.hidden = false;
    dom.connectBtn.disabled = true;
    dom.connectAnyBtn.disabled = true;
  }

  dom.connectBtn.addEventListener("click", () => connect({ demo: false, filterByVidPid: true }));
  dom.connectAnyBtn.addEventListener("click", () => connect({ demo: false, filterByVidPid: false }));
  dom.demoBtn.addEventListener("click", () => connect({ demo: true }));
  dom.disconnectBtn.addEventListener("click", disconnect);

  dom.startBtn.addEventListener("click", () =>
    runSimpleAction("START", { busyMsg: "Starting logging session…", reloadSettings: true, resetAllDrafts: true })
  );
  dom.stopBtn.addEventListener("click", () =>
    runSimpleAction("STOP", { busyMsg: "Flushing and stopping capture…" })
  );

  // Offline & online CANCFG.TXT tools
  dom.importCfgBtn.addEventListener("click", () => dom.cfgFileInput.click());
  dom.cfgFileInput.addEventListener("change", async () => {
    const file = dom.cfgFileInput.files && dom.cfgFileInput.files[0];
    dom.cfgFileInput.value = "";
    if (file) await handleImportCanCfg(file);
  });
  dom.exportCfgBtn.addEventListener("click", handleExportCanCfg);

  dom.applyAllBtn.addEventListener("click", () => applyChannels([0, 1, 2]));
  dom.refreshBtn.addEventListener("click", () =>
    withBusy("Reading settings from device…", () => fetchSettings().catch((e) => logEntry("err", e.message)))
  );
  dom.loadBtn.addEventListener("click", () =>
    runSimpleAction("LOAD", { busyMsg: "Loading CANCFG.TXT from SD…", reloadSettings: true, resetAllDrafts: true })
  );
  dom.saveBtn.addEventListener("click", () =>
    runSimpleAction("SAVE", { busyMsg: "Writing CANCFG.TXT to SD…" })
  );
  dom.sdQuickSaveBtn.addEventListener("click", () =>
    runSimpleAction("SAVE", { busyMsg: "Writing CANCFG.TXT to SD…" })
  );
  dom.defaultsBtn.addEventListener("click", () => {
    if (!state.connected) {
      state.draftSettings = [defaultChannelSettings(), defaultChannelSettings(), defaultChannelSettings()];
      state.offlineEdited = false;
      for (let i = 0; i < 3; i++) syncSettingsCardFromDraft(i);
      updateChannelConfigSummaries();
      syncControls();
      logEntry("info", "Restored firmware default values in Offline SD Prep.");
      dom.settingsStatus.textContent = "Offline editor reset to firmware defaults.";
      return;
    }

    if (!window.confirm("Restore firmware default settings in RAM for all 3 CAN channels?\n\nYou will still need to click Save SD to persist them.")) {
      return;
    }
    runSimpleAction("DEFAULTS", { busyMsg: "Restoring defaults in RAM…", reloadSettings: true, resetAllDrafts: true });
  });

  // Console controls
  dom.consoleFilters.addEventListener("click", (e) => {
    const btn = e.target.closest(".filter-btn");
    if (btn) applyConsoleFilter(btn.dataset.filter);
  });

  dom.consoleGetBtn.addEventListener("click", () =>
    withBusy("Reading settings…", () => fetchSettings().catch((e) => logEntry("err", e.message)))
  );
  dom.consoleHelpBtn.addEventListener("click", () =>
    sendCommand("HELP", { expect: "none" }).catch((e) => logEntry("err", e.message))
  );

  dom.consoleForm.addEventListener("submit", async (e) => {
    e.preventDefault();
    const cmd = dom.consoleInput.value.trim();
    if (!cmd) return;
    dom.consoleInput.value = "";
    try {
      await sendCommand(cmd, { expect: "none" });
    } catch (err) {
      logEntry("err", err.message);
    }
  });

  dom.consoleClearBtn.addEventListener("click", () => {
    dom.consoleLog.replaceChildren();
    const empty = document.createElement("div");
    empty.className = "console-empty";
    empty.textContent = "Console cleared.";
    dom.consoleLog.append(empty);
  });

  dom.consoleCopyBtn.addEventListener("click", async () => {
    const lines = Array.from(dom.consoleLog.querySelectorAll(".log-row"))
      .map((row) => Array.from(row.children).map((c) => c.textContent).join("  "))
      .join("\n");
    if (!lines) return;
    try {
      await navigator.clipboard.writeText(lines);
      const prev = dom.consoleCopyBtn.textContent;
      dom.consoleCopyBtn.textContent = "Copied";
      setTimeout(() => { dom.consoleCopyBtn.textContent = prev; }, 1200);
    } catch {
      logEntry("warn", "Clipboard access denied by browser.");
    }
  });

  syncControls();
}

init();