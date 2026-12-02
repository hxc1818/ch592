#!/usr/bin/env node
/**
 * SlimeVR CH592F 2.4GHz RF -> Node.js dgram Virtual Tracker Bridge
 *
 * Reads 36-byte binary imu_usb_frame_t packets from the CH592F USB CDC receiver
 * (carrying the 6-DOF quaternion fused directly on the TX MCU at 1600Hz), and
 * streams SlimeVR UDP protocol packets (port 6969) to SlimeVR Server.
 *
 * Because orientation fusion happens on the TX MCU before RF transmission,
 * RF packet loss causes ZERO heading/attitude drift.
 *
 * Usage:
 *   node index.js                    (auto-detects CH592_RX VID=1A86 PID=8040)
 *   node index.js --port COM10       (specify COM port)
 *   node index.js --host 127.0.0.1   (specify SlimeVR Server IP)
 */

'use strict';

const dgram = require('dgram');
const { SerialPort } = require('serialport');

/* --- CLI Arguments --- */
const args = process.argv.slice(2);
function getArg(name, fallback) {
  const idx = args.indexOf(name);
  return (idx !== -1 && idx + 1 < args.length) ? args[idx + 1] : fallback;
}
const SERIAL_PORT_ARG = getArg('--port', '');
const SLIMEVR_HOST    = getArg('--host', '127.0.0.1');
const SLIMEVR_PORT    = parseInt(getArg('--udp-port', '6969'), 10);

/* --- IMU Scaling (BMI270 / BMI220: +/-8g, Q15 quaternion) --- */
const ACC_LSB_PER_G = 4096.0;
const G_TO_MPS2     = 9.80665;
const Q15_SCALE     = 1.0 / 32767.0;

/* --- USB Binary Frame Constants (36 bytes) --- */
const FRAME_SIZE = 36;
const SYNC0      = 0xAA;
const SYNC1      = 0x55;
const PKT_MAGIC  = 0xA5;

const STATUS_IMU_OK  = 1 << 0;
const STATUS_QUAT_OK = 1 << 2;

/* --- SlimeVR UDP Packet Types --- */
const PKT_HEARTBEAT       = 0;
const PKT_HANDSHAKE       = 3;
const PKT_ACCEL           = 4;
const PKT_PING_PONG       = 10;
const PKT_BATTERY_LEVEL   = 12;
const PKT_SENSOR_INFO     = 15;
const PKT_ROTATION_DATA   = 17;
const PKT_SIGNAL_STRENGTH = 19;

/* ============================================================================
 * Virtual SlimeVR Tracker (one UDP socket per physical CH592F tracker_uid)
 * ========================================================================== */
class VirtualSlimeTracker {
  constructor(uid) {
    this.uid = uid;
    this.uidHex = uid.toString(16).toUpperCase().padStart(8, '0');
    this.mac = Buffer.from([
      0xC5, 0x92,
      (uid >>> 24) & 0xFF,
      (uid >>> 16) & 0xFF,
      (uid >>> 8) & 0xFF,
      uid & 0xFF
    ]);
    this.pktNum = 0n;
    this.connected = false;
    this.serverAddr = SLIMEVR_HOST;
    this.serverPort = SLIMEVR_PORT;

    // Latest fused quaternion from TX (w, x, y, z)
    this.qw = 1.0;
    this.qx = 0.0;
    this.qy = 0.0;
    this.qz = 0.0;
    this.quatOk = false;

    // Stats
    this.rxCount = 0;
    this.lastSeq = -1;
    this.lostCount = 0;
    this.vbatMv = 0;
    this.rssi = 0;

    this.sock = dgram.createSocket('udp4');
    this.sock.on('message', (msg, rinfo) => this.onUdpMessage(msg, rinfo));
    this.sock.on('error', (err) => console.error(`[${this.uidHex}] UDP error:`, err.message));
    this.sock.bind(0, () => {
      this.sendHandshake();
    });

    // Periodic handshake retry (if disconnected) + heartbeat + battery/RSSI
    this.timer = setInterval(() => {
      if (!this.connected) {
        this.sendHandshake();
      } else {
        this.sendHeartbeat();
        this.sendBatteryAndRssi();
      }
    }, 900);

    console.log(`[SlimeVR] Discovered tracker UID=${this.uidHex} MAC=${this.mac.toString('hex').match(/../g).join(':')}`);
  }

  nextPktNum() {
    const n = this.pktNum;
    this.pktNum += 1n;
    return n;
  }

  writeHeader(buf, type) {
    buf.writeUInt32BE(type, 0);
    buf.writeBigUInt64BE(this.nextPktNum(), 4);
  }

  sendRaw(buf) {
    this.sock.send(buf, this.serverPort, this.serverAddr);
  }

  sendHandshake() {
    const fwStr = Buffer.from('CH592-RF-AHRS', 'ascii');
    const buf = Buffer.alloc(12 + 28 + 1 + fwStr.length + 6);
    this.writeHeader(buf, PKT_HANDSHAKE);
    let o = 12;
    buf.writeInt32BE(0, o);  o += 4; // boardType: CUSTOM
    buf.writeInt32BE(7, o);  o += 4; // imuType: BMI270
    buf.writeInt32BE(0, o);  o += 4; // mcuType: OTHER
    buf.writeInt32BE(0, o);  o += 4; // imuInfo[0]
    buf.writeInt32BE(0, o);  o += 4; // imuInfo[1]
    buf.writeInt32BE(0, o);  o += 4; // imuInfo[2]
    buf.writeInt32BE(19, o); o += 4; // protocol build version
    buf.writeUInt8(fwStr.length, o); o += 1;
    fwStr.copy(buf, o); o += fwStr.length;
    this.mac.copy(buf, o);
    this.sendRaw(buf);
  }

  sendSensorInfo() {
    const buf = Buffer.alloc(12 + 3);
    this.writeHeader(buf, PKT_SENSOR_INFO);
    buf.writeUInt8(0, 12); // sensorId = 0
    buf.writeUInt8(1, 13); // sensorStatus = OK
    buf.writeUInt8(7, 14); // sensorType = BMI270
    this.sendRaw(buf);
  }

  sendHeartbeat() {
    const buf = Buffer.alloc(12);
    this.writeHeader(buf, PKT_HEARTBEAT);
    this.sendRaw(buf);
  }

  sendBatteryAndRssi() {
    if (this.vbatMv > 0) {
      const v = this.vbatMv / 1000.0;
      const pct = Math.max(0.0, Math.min(1.0, (v - 3.3) / (4.2 - 3.3)));
      const b = Buffer.alloc(12 + 8);
      this.writeHeader(b, PKT_BATTERY_LEVEL);
      b.writeFloatBE(v, 12);
      b.writeFloatBE(pct, 16);
      this.sendRaw(b);
    }
    const r = Buffer.alloc(12 + 2);
    this.writeHeader(r, PKT_SIGNAL_STRENGTH);
    r.writeUInt8(255, 12);
    r.writeInt8(Math.max(-128, Math.min(127, this.rssi)), 13);
    this.sendRaw(r);
  }

  sendRotationAndAccel(axMps2, ayMps2, azMps2) {
    if (!this.connected || !this.quatOk) return;

    // Packet 17: Rotation Data (qx, qy, qz, qw)
    const rot = Buffer.alloc(12 + 19);
    this.writeHeader(rot, PKT_ROTATION_DATA);
    rot.writeUInt8(0, 12); // sensorId = 0
    rot.writeUInt8(1, 13); // dataType = NORMAL
    rot.writeFloatBE(this.qx, 14);
    rot.writeFloatBE(this.qy, 18);
    rot.writeFloatBE(this.qz, 22);
    rot.writeFloatBE(this.qw, 26);
    rot.writeUInt8(0, 30); // calibrationInfo
    this.sendRaw(rot);

    // Packet 4: Raw Acceleration (m/s^2)
    const acc = Buffer.alloc(12 + 13);
    this.writeHeader(acc, PKT_ACCEL);
    acc.writeFloatBE(axMps2, 12);
    acc.writeFloatBE(ayMps2, 16);
    acc.writeFloatBE(azMps2, 20);
    acc.writeUInt8(0, 24); // sensorId = 0
    this.sendRaw(acc);
  }

  onUdpMessage(msg, rinfo) {
    if (msg.length < 1) return;

    // Handshake ACK from SlimeVR Server: starts with 0x03 "Hey OVR =D 5"
    if (msg[0] === PKT_HANDSHAKE && msg.toString('ascii', 1).includes('Hey OVR')) {
      this.serverAddr = rinfo.address;
      this.serverPort = rinfo.port;
      if (!this.connected) {
        this.connected = true;
        console.log(`[${this.uidHex}] Connected to SlimeVR Server at ${rinfo.address}:${rinfo.port}!`);
      }
      this.sendSensorInfo();
      this.sendBatteryAndRssi();
      return;
    }

    if (msg.length >= 4) {
      const type = msg.readUInt32BE(0);
      if (type === PKT_PING_PONG) {
        this.sendRaw(msg);
      } else if (type === PKT_HEARTBEAT) {
        this.sendHeartbeat();
      }
    }
  }

  onFrame(seq, axRaw, ayRaw, azRaw, qwQ15, qxQ15, qyQ15, qzQ15, vbatMv, status, rssi) {
    if (this.lastSeq !== -1) {
      const diff = (seq - this.lastSeq - 1) & 0xFFFF;
      if (diff > 0 && diff < 1000) this.lostCount += diff;
    }
    this.lastSeq = seq;
    this.rxCount++;
    this.vbatMv = vbatMv;
    this.rssi = rssi;

    const calibrated = (status & STATUS_QUAT_OK) !== 0;
    if (calibrated && !this.quatOk) {
      console.log(`[${this.uidHex}] TX on-chip gyro bias calibrated & AHRS active.`);
    }
    this.quatOk = calibrated;

    if (calibrated) {
      const w = qwQ15 * Q15_SCALE;
      const x = qxQ15 * Q15_SCALE;
      const y = qyQ15 * Q15_SCALE;
      const z = qzQ15 * Q15_SCALE;
      const norm = Math.hypot(w, x, y, z);
      if (norm > 0.1) {
        const inv = 1.0 / norm;
        this.qw = w * inv;
        this.qx = x * inv;
        this.qy = y * inv;
        this.qz = z * inv;
      }
    }

    const axMps2 = (axRaw / ACC_LSB_PER_G) * G_TO_MPS2;
    const ayMps2 = (ayRaw / ACC_LSB_PER_G) * G_TO_MPS2;
    const azMps2 = (azRaw / ACC_LSB_PER_G) * G_TO_MPS2;
    this.sendRotationAndAccel(axMps2, ayMps2, azMps2);
  }
}

/* ============================================================================
 * Serial Port Framing & Main Entry
 * ========================================================================== */
const trackers = new Map();

function getOrCreateTracker(uid) {
  let t = trackers.get(uid);
  if (!t) {
    t = new VirtualSlimeTracker(uid);
    trackers.set(uid, t);
  }
  return t;
}

async function resolveSerialPort() {
  if (SERIAL_PORT_ARG) return SERIAL_PORT_ARG;
  const ports = await SerialPort.list();
  const match = ports.find(
    (p) => (p.vendorId || '').toUpperCase() === '1A86' &&
           (p.productId || '').toUpperCase() === '8040'
  );
  if (match) return match.path;
  throw new Error(
    'CH592_RX (VID=1A86 PID=8040) not found. Available ports: ' +
    (ports.map((p) => p.path).join(', ') || 'none')
  );
}

async function main() {
  const portPath = await resolveSerialPort();
  console.log(`[Serial] Opening ${portPath} -> SlimeVR UDP ${SLIMEVR_HOST}:${SLIMEVR_PORT}`);

  const port = new SerialPort({
    path: portPath,
    baudRate: 921600,
    autoOpen: false
  });

  let rxBuf = Buffer.alloc(0);

  port.on('data', (chunk) => {
    rxBuf = Buffer.concat([rxBuf, chunk]);

    let offset = 0;
    while (offset + FRAME_SIZE <= rxBuf.length) {
      if (rxBuf[offset] !== SYNC0 || rxBuf[offset + 1] !== SYNC1 || rxBuf[offset + 2] !== PKT_MAGIC) {
        offset++;
        continue;
      }

      // Verify XOR checksum over pkt (32B) + rssi (1B)
      let chk = 0;
      for (let i = 2; i < FRAME_SIZE - 1; i++) chk ^= rxBuf[offset + i];
      if (chk !== rxBuf[offset + FRAME_SIZE - 1]) {
        offset++;
        continue;
      }

      const seq    = rxBuf.readUInt16LE(offset + 4);
      const uid    = rxBuf.readUInt32LE(offset + 6);
      const ax     = rxBuf.readInt16LE(offset + 10);
      const ay     = rxBuf.readInt16LE(offset + 12);
      const az     = rxBuf.readInt16LE(offset + 14);
      // offset + 16..20: gx, gy, gz (raw gyro available if needed)
      const qw     = rxBuf.readInt16LE(offset + 22);
      const qx     = rxBuf.readInt16LE(offset + 24);
      const qy     = rxBuf.readInt16LE(offset + 26);
      const qz     = rxBuf.readInt16LE(offset + 28);
      const vbatMv = rxBuf.readUInt16LE(offset + 30);
      const status = rxBuf[offset + 32];
      const rssi   = rxBuf.readInt8(offset + 34);

      if (status & STATUS_IMU_OK) {
        getOrCreateTracker(uid).onFrame(seq, ax, ay, az, qw, qx, qy, qz, vbatMv, status, rssi);
      }

      offset += FRAME_SIZE;
    }

    if (offset > 0) {
      rxBuf = rxBuf.subarray(offset);
    }
    if (rxBuf.length > 4096) {
      rxBuf = Buffer.alloc(0);
    }
  });

  port.on('error', (err) => {
    console.error('[Serial] Error:', err.message);
  });

  port.open((err) => {
    if (err) {
      console.error('[Serial] Failed to open:', err.message);
      process.exit(1);
    }
    port.set({ dtr: true }, () => {
      port.write(Buffer.from('b'));
    });
    console.log('[Serial] Connected & streaming TX-fused quaternions in binary mode.');
  });

  setInterval(() => {
    for (const t of trackers.values()) {
      const hz = (t.rxCount / 2.0).toFixed(0);
      t.rxCount = 0;
      const srv = t.connected ? 'CONNECTED' : 'WAIT_SERVER';
      const cal = t.quatOk ? 'QUAT_OK' : 'HOLD_STILL_CAL';
      console.log(
        `[${t.uidHex}] ${srv}/${cal} | ${hz} Hz | lost=${t.lostCount} | ` +
        `q=(${t.qw.toFixed(3)}, ${t.qx.toFixed(3)}, ${t.qy.toFixed(3)}, ${t.qz.toFixed(3)}) | ` +
        `vbat=${(t.vbatMv / 1000).toFixed(2)}V | rssi=${t.rssi}dBm`
      );
    }
  }, 2000);
}

main().catch((err) => {
  console.error(err.message);
  process.exit(1);
});
