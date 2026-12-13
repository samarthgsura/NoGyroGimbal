/* STARFORGE SIL engine, rev B geometry: pure JavaScript, no DOM. Every number it produces is SIMULATED.
   Core 1 emulation: one deterministic fixed step of 2 ms per tick (500 Hz).
   Geometry, joint order, masses and inertias come from the rev B CAD (D:\NoGyro_CAD\src\gimbal.py, stand.py):
     base turns about the stand's ball, then the OUTER roll frame about X, then the INNER pitch yoke about Y,
     R_payload = R_base * Rx(roll joint) * Ry(pitch joint), both axes through the pivot (0, 0, 72) mm.
   Servo, sensor-noise and stiffness constants are datasheet-order or estimated values, not measurements. */
var SF = (function () {
  'use strict';
  var D2R = Math.PI / 180, R2D = 180 / Math.PI, G = 9.80665;

  var CFG = {
    dt: 0.002,               // Core 1 control period, 500 Hz
    physSub: 4,              // plant substeps per control tick (0.5 ms)
    bootS: 0.5,              // gyro bias calibration window at boot, platform held still
    servo: {
      frameTicks: 10,        // 50 Hz PWM frame: command latched every 10 control ticks
      delayS: 0.018,         // transport delay after the latch
      slew: 500,             // deg/s no-load ceiling
      accel: 30000,          // deg/s^2: ESTIMATE, the motor reaches full speed in about 17 ms
      kpos: 33,              // 1/s: ESTIMATE, internal position loop (small steps settle with a time constant of about 30 ms)
      deadband: 0.15,        // deg
      limit: 40,             // deg: rev B frames clear each other to +-40 (CAD limit sweep); firmware clamps here
      degraded: 0.25,        // slew fraction when the "degraded" fault is injected
      stallNm: 0.147         // SG90 stall torque, 1.5 kg cm (datasheet 1.2-1.8 kg cm)
    },
    geom: {                  // from the rev B CAD, mm
      pivot: [0, 0, 72],
      ball: [0, 10, -29],    // stand ball centre: the base turns about this point
      ballStop: 31,          // deg: the socket hits the pole collar here (stand CAD check)
      imuPay: [20.5, 0, 66.8],   // payload IMU board centre on the plate (CAD imu_board)
      imuBase: [40, 61, 1.5]     // base IMU: ASSUMED in the front electronics tray (not placed in the CAD)
    },
    body: {                  // computed from the CAD solids: PLA 0.91 g/cm3 effective (40 % infill estimate),
                             // SG90 9 g (datasheet), horn 1 g, laser 2.5 g, IMU board 2 g (estimates)
      pitch: { m: 0.0221, cg: [-2.34, 2.42, -3.40], I: 7.595e-6 },   // yoke + horn + laser holder + laser + IMU
      roll: { m: 0.0615, cg: [2.34, 10.38, -11.29], I: 6.922e-5 }    // roll frame + horn + pitch servo + pitch body
    },
    link: { k: 2.8, zeta: 0.3 },   // N m/rad servo-gear-horn stiffness (ESTIMATE: about 3 deg give at stall), damping ratio
    imu: {
      gyroNoise: 0.08,       // dps, 1 sigma per sample (datasheet-order)
      accNoise: 0.004,       // g, 1 sigma per sample (datasheet-order)
      biasRW: 0.02,          // dps / sqrt(s) gyro bias random walk
      bias0: 0.8,            // dps, 1 sigma initial bias (removed by boot calibration)
      driftRate: 1.5,        // dps per second ramp under the "severe drift" fault
      gLsb: 8192,            // +-4 g range quantisation
      gyroRange: 1000,       // dps full scale (see notes: +-500 clipped in the first, decoupled model)
      wLsb: 32.8,            // LSB per dps at +-1000 dps
      gyroLpf: 41,           // Hz: DLPF_CFG 3, as the firmware configures it (MPU6500 datasheet)
      accLpf: 44.8           // Hz: A_DLPF_CFG 3 (ACCEL_CONFIG2 0x03)
    },
    fusion: { alpha: 0.985, staleS: 0.020, frozenN: 25, trustLo: 0.85, trustHi: 1.15, trustRate: 120, baseGate: 60,   // dps: ignore the payload accel while the base turns faster than this
      leverComp: true,       // subtract the pivot's acceleration (from the base gyro and the CAD lever arm) from the payload accel
      alphaTau: 0.01 },      // s, filter on the differentiated base gyro
    pid: { outLim: 40, intLim: 40, dTau: 0.01 },
    sm: { recoverS: 0.5, followErr: 8, residErr: 4, followS: 0.3, clearErr: 2, clearS: 0.5, cmdTau: 0.035 }
  };

  var DEFAULTS = {
    stab: true, ff: true, tgtP: 0, tgtR: 0, kff: 1.0, krate: 0.06,
    gains: { pitch: { kp: 0.25, ki: 8, kd: 0 }, roll: { kp: 0.25, ki: 8, kd: 0 } },
    dist: { mode: 'sine', mag: 12, freq: 0.5 }
  };

  function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
  function wrap180(a) { a = (a + 180) % 360; if (a < 0) a += 360; return a - 180; }
  function copy(o) { return JSON.parse(JSON.stringify(o)); }

  /* ---------------- small 3x3 / vector helpers (row-major arrays) ---------------- */
  function rx(a) { var c = Math.cos(a), s = Math.sin(a); return [1, 0, 0, 0, c, -s, 0, s, c]; }
  function ry(a) { var c = Math.cos(a), s = Math.sin(a); return [c, 0, s, 0, 1, 0, -s, 0, c]; }
  function mm(A, B) {
    var C = new Array(9);
    for (var i = 0; i < 3; i++) for (var j = 0; j < 3; j++) C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    return C;
  }
  function mv(A, v) { return [A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2], A[6] * v[0] + A[7] * v[1] + A[8] * v[2]]; }
  function mtv(A, v) { return [A[0] * v[0] + A[3] * v[1] + A[6] * v[2], A[1] * v[0] + A[4] * v[1] + A[7] * v[2], A[2] * v[0] + A[5] * v[1] + A[8] * v[2]]; }
  function cross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
  function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
  function sc(a, k) { return [a[0] * k, a[1] * k, a[2] * k]; }
  // Z-Y-X Euler angles with zero yaw: R = Ry(pitch) * Rx(roll); and back, from the gravity column
  function fromEuler(pDeg, rDeg) { return mm(ry(pDeg * D2R), rx(rDeg * D2R)); }
  function eulerOf(R) { return { p: Math.asin(clamp(-R[6], -1, 1)) * R2D, r: Math.atan2(R[7], R[8]) * R2D }; }
  // body angular velocity (rad/s) from two attitudes h seconds apart
  function omegaBody(R0, R1, h) {
    var M = mm([R0[0], R0[3], R0[6], R0[1], R0[4], R0[7], R0[2], R0[5], R0[8]], R1);   // R0^T R1
    return [(M[7] - M[5]) / (2 * h), (M[2] - M[6]) / (2 * h), (M[3] - M[1]) / (2 * h)];
  }

  /* ---------------- levelling IK, ported from the firmware (src/control/leveling_ik.cpp) ---------------- */
  function levelingIK(baseRoll, basePitch, tRoll, tPitch) {
    var br = baseRoll * D2R, bp = basePitch * D2R;
    var gx = -Math.sin(bp), gy = Math.sin(br) * Math.cos(bp), gz = Math.cos(br) * Math.cos(bp);
    var tr = tRoll * D2R, tp = tPitch * D2R;
    var vx = -Math.sin(tp), vy = Math.sin(tr) * Math.cos(tp), vz = Math.cos(tr) * Math.cos(tp);
    var rho = Math.sqrt(vx * vx + vz * vz), phi = Math.atan2(vz, vx);
    var delta = Math.acos(clamp(rho > 1e-6 ? gx / rho : 0, -1, 1));
    var c1 = wrap180((phi - delta) * R2D), c2 = wrap180((phi + delta) * R2D);
    var p = Math.abs(c1) <= Math.abs(c2) ? c1 : c2, pr = p * D2R;
    var uy = vy, uz = -vx * Math.sin(pr) + vz * Math.cos(pr);
    return { r: Math.atan2(uy * gz - uz * gy, uy * gy + uz * gz) * R2D, p: p };
  }

  function rng(seed) {
    var a = seed >>> 0, spare = null;
    function u() {
      a = (a + 0x6D2B79F5) | 0;
      var t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    }
    function n() {
      if (spare !== null) { var s = spare; spare = null; return s; }
      var x, y, r;
      do { x = 2 * u() - 1; y = 2 * u() - 1; r = x * x + y * y; } while (r === 0 || r >= 1);
      var f = Math.sqrt(-2 * Math.log(r) / r);
      spare = y * f; return x * f;
    }
    return { u: u, n: n };
  }

  /* ---------------- disturbance: base attitude on the ball joint, degrees ---------------- */
  function Disturbance(rand) {
    this.rand = rand; this.mode = 'sine'; this.mag = 12; this.freq = 0.5;
    this.t0 = 0; this.ou = [0, 0]; this.lp = [0, 0]; this.lp2 = [0, 0]; this.stepAt = 0; this.stepVal = [0, 0];
    this.kicks = []; this.stopped = false;
  }
  Disturbance.prototype.setMode = function (mode, now) {
    if (mode !== this.mode) { this.mode = mode; this.t0 = now; this.stepAt = now + 0.5; }
  };
  Disturbance.prototype.kick = function (now) { this.kicks.push(now); if (this.kicks.length > 6) this.kicks.shift(); };
  Disturbance.prototype.sample = function (t, h, live) {
    var A = this.mag, w = 2 * Math.PI * this.freq, p = 0, r = 0, i;
    if (!live) return [0, 0];
    var tl = t - this.t0;
    switch (this.mode) {
      case 'sine': p = A * Math.sin(w * tl); r = 0.6 * A * Math.sin(0.77 * w * tl + 1.1) - 0.6 * A * Math.sin(1.1); break;
      case 'pitchStep': this.stepVal[0] += ((t >= this.stepAt ? A : 0) - this.stepVal[0]) * h / 0.03; p = this.stepVal[0]; break;
      case 'rollStep': this.stepVal[1] += ((t >= this.stepAt ? A : 0) - this.stepVal[1]) * h / 0.03; r = this.stepVal[1]; break;
      case 'turbulence':
        var tau = 1 / (2 * Math.PI * Math.max(this.freq, 0.05)), sig = A / 2;
        for (i = 0; i < 2; i++) {
          this.ou[i] += -this.ou[i] / tau * h + sig * Math.sqrt(2 * h / tau) * this.rand.n();
          this.lp[i] += (this.ou[i] - this.lp[i]) * h / 0.06;     // two filter stages: finite rate and acceleration
          this.lp2[i] += (this.lp[i] - this.lp2[i]) * h / 0.06;
        }
        p = this.lp2[0]; r = this.lp2[1]; break;
      case 'combined': var env2 = 1 - Math.exp(-tl / 0.5); p = A * Math.sin(w * tl); r = -A * Math.cos(w * tl) * env2; break;   // a 15 deg cone needs no offset
      default: break;
    }
    if (this.mode !== 'pitchStep') this.stepVal[0] *= 0.999;
    if (this.mode !== 'rollStep') this.stepVal[1] *= 0.999;
    for (i = 0; i < this.kicks.length; i++) {
      var dt = t - this.kicks[i];
      if (dt >= 0 && dt < 3) {
        var env = (1 - Math.exp(-dt / 0.02)) * Math.exp(-dt / 0.35);
        p += 12 * env * Math.sin(2 * Math.PI * 2 * dt);
        r += 9 * env * Math.sin(2 * Math.PI * 2.4 * dt + 0.7);
      }
    }
    // the stand's ball joint stops the base at 31 deg of tilt in any direction
    var tilt = Math.acos(clamp(Math.cos(p * D2R) * Math.cos(r * D2R), -1, 1)) * R2D, stop = CFG.geom.ballStop;
    this.stopped = tilt > stop;
    if (this.stopped) { var f = stop / tilt; p *= f; r *= f; }
    return [p, r];
  };

  /* ---------------- virtual SG90: no position feedback reaches the controller ---------------- */
  function Servo(name) { this.name = name; this.fault = 'healthy'; this.reset(); }
  Servo.prototype.reset = function () {
    this.cmd = 0; this.latched = 0; this.target = 0; this.actual = 0; this.vel = 0; this.queue = []; this.n = 0; this.load = 0;
  };
  Servo.prototype.command = function (deg, t) {      // called every control tick (500 Hz)
    var S = CFG.servo;
    this.cmd = deg;
    if (this.n % S.frameTicks === 0) {              // 50 Hz frame latch
      this.latched = clamp(deg, -S.limit, S.limit);
      this.queue.push([t + S.delayS, this.latched]);
    }
    this.n++;
    while (this.queue.length && this.queue[0][0] <= t + 1e-9) this.target = this.queue.shift()[1];
  };
  // load: torque (N m) the linkage pushes back with, positive when it resists positive motion
  Servo.prototype.move = function (h, load) {
    var S = CFG.servo, slew = S.slew, tgt = this.target, f = this.fault;
    this.load = load;
    if (f === 'stalled') { this.vel = 0; return; }
    if (f === 'hardPos') tgt = S.limit;
    if (f === 'hardNeg') tgt = -S.limit;
    if (f === 'degraded') slew *= S.degraded;
    var e = tgt - this.actual;
    if (e * load > 0) slew *= Math.max(0, 1 - Math.abs(load) / S.stallNm);   // linear speed-torque line
    // internal proportional position loop, capped by the slew ceiling and by braking distance; stops inside the deadband
    var vDes = Math.abs(e) < S.deadband ? 0 : Math.sign(e) * Math.min(slew, S.kpos * Math.abs(e), Math.sqrt(2 * S.accel * Math.abs(e)));
    this.vel += clamp(vDes - this.vel, -S.accel * h, S.accel * h);
    var next = this.actual + this.vel * h;
    if ((tgt - next) * e < 0 && Math.abs(e) >= S.deadband) { next = tgt; this.vel = 0; }   // do not pass the target
    if (next > S.limit || next < -S.limit) { next = clamp(next, -S.limit, S.limit); this.vel = 0; }
    this.actual = next;
  };

  /* ---------------- virtual MPU6500 (reads the true specific force and body rate at its mounting point) ---------------- */
  function Imu(name, rand) {
    this.name = name; this.rand = rand; this.fault = 'healthy'; this.last = null;
    var b = CFG.imu.bias0;
    this.bias = [rand.n() * b, rand.n() * b, rand.n() * b];
    this.raw = null;
  }
  Imu.prototype.sample = function (tr, t, dt) {    // tr.f: specific force in g (body axes); tr.w: body rate rad/s
    var C = CFG.imu, f = this.fault, i;
    for (i = 0; i < 3; i++) this.bias[i] += this.rand.n() * C.biasRW * Math.sqrt(dt);
    if (f === 'drift') { this.bias[0] += C.driftRate * dt; this.bias[1] -= C.driftRate * dt; }
    if (f === 'disconnected') { this.raw = null; return { ok: false, err: 'I2C timeout' }; }
    if (f === 'frozen' && this.last) { var fr = copy(this.last); fr.t = t; this.raw = fr; return fr; }
    var k = f === 'noise' ? 10 : 1, gyr = [], acc = [];
    for (i = 0; i < 3; i++) {
      gyr[i] = tr.w[i] * R2D + this.bias[i] + k * C.gyroNoise * this.rand.n();
      acc[i] = tr.f[i] + k * C.accNoise * this.rand.n();
    }
    if (f === 'calOffset') { acc[0] += 0.08; acc[1] -= 0.05; gyr[0] += 2.5; gyr[1] += 2.5; }
    for (i = 0; i < 3; i++) {
      acc[i] = Math.round(clamp(acc[i], -4, 4) * C.gLsb) / C.gLsb;
      gyr[i] = Math.round(clamp(gyr[i], -C.gyroRange, C.gyroRange) * C.wLsb) / C.wLsb;
    }
    this.last = { ok: true, ax: acc[0], ay: acc[1], az: acc[2], gx: gyr[0], gy: gyr[1], gz: gyr[2], t: t };
    this.raw = this.last;
    return this.last;
  };

  /* ---------------- complementary filter with validity monitoring ---------------- */
  function Fusion(name) { this.name = name; this.reset(); }
  Fusion.prototype.reset = function () {
    this.pitch = 0; this.roll = 0; this.pr = 0; this.rr = 0; this.init = false; this.valid = false;
    this.lastT = -1e9; this.prevRaw = null; this.same = 0; this.trusted = false; this.flag = 'no data';
    this.bias = [0, 0, 0]; this.calSum = [0, 0, 0]; this.calN = 0; this.errors = 0; this.sat = false; this.satCount = 0;
  };
  Fusion.prototype.calibrate = function (s) {
    if (!s || !s.ok) return;
    this.calSum[0] += s.gx; this.calSum[1] += s.gy; this.calSum[2] += s.gz; this.calN++;
  };
  Fusion.prototype.finishCal = function () {
    if (this.calN > 0) for (var i = 0; i < 3; i++) this.bias[i] = this.calSum[i] / this.calN;
  };
  Fusion.prototype.update = function (s, t, dt) {
    var F = CFG.fusion;
    if (!s || !s.ok) {
      this.errors++;
      if (t - this.lastT > F.staleS) { this.valid = false; this.flag = 'stale: ' + (s ? s.err : 'no data'); }
      return;
    }
    var p = this.prevRaw;
    if (p && p.ax === s.ax && p.ay === s.ay && p.az === s.az && p.gx === s.gx && p.gy === s.gy && p.gz === s.gz) this.same++;
    else this.same = 0;
    this.prevRaw = s;
    if (this.same >= F.frozenN) { this.valid = false; this.flag = 'frozen readings'; return; }
    if (this.same > 0) { if (t - this.lastT > F.staleS) { this.valid = false; this.flag = 'stale'; } return; }
    this.lastT = t;
    if (this.comp) s = { ax: s.ax - this.comp[0], ay: s.ay - this.comp[1], az: s.az - this.comp[2], gx: s.gx, gy: s.gy, gz: s.gz };
    var gx = (s.gx - this.bias[0]) * D2R, gy = (s.gy - this.bias[1]) * D2R, gz = (s.gz - this.bias[2]) * D2R;
    var am = Math.sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    var rate = Math.sqrt(gx * gx + gy * gy + gz * gz) * R2D;   // fast rotation means the accel sees motion, not just gravity
    this.trusted = am >= F.trustLo && am <= F.trustHi && rate < F.trustRate && !this.gate;
    var aRoll = Math.atan2(s.ay, s.az) * R2D;
    var aPitch = Math.atan2(-s.ax, Math.sqrt(s.ay * s.ay + s.az * s.az)) * R2D;
    if (!this.init) { this.roll = aRoll; this.pitch = aPitch; this.init = true; }
    var ph = this.roll * D2R, th = this.pitch * D2R;
    var phd = gx + (gy * Math.sin(ph) + gz * Math.cos(ph)) * Math.tan(th);
    var thd = gy * Math.cos(ph) - gz * Math.sin(ph);
    this.rr = phd * R2D; this.pr = thd * R2D;
    var gRoll = this.roll + this.rr * dt, gPitch = this.pitch + this.pr * dt;
    if (this.trusted) {
      var a = F.alpha;
      this.roll = wrap180(gRoll + (1 - a) * wrap180(aRoll - gRoll));
      this.pitch = a * gPitch + (1 - a) * aPitch;
    } else { this.roll = wrap180(gRoll); this.pitch = gPitch; }
    var fs = CFG.imu.gyroRange * 0.995;
    this.sat = Math.abs(s.gx) >= fs || Math.abs(s.gy) >= fs || Math.abs(s.gz) >= fs;
    if (this.sat) this.satCount++;
    this.valid = true; this.flag = this.sat ? 'ok, gyro saturated' : this.trusted ? 'ok' : 'ok, accel untrusted (gyro only)';
  };

  /* ---------------- PID: derivative on measurement, conditional integration ---------------- */
  function Pid(g) { this.g = g; this.reset(); }
  Pid.prototype.reset = function () { this.i = 0; this.d = 0; this.prev = null; this.p = 0; this.out = 0; };
  Pid.prototype.update = function (target, meas, dt, ff) {
    var P = CFG.pid, g = this.g, e = target - meas;
    var dRaw = this.prev === null ? 0 : -(meas - this.prev) / dt;
    this.prev = meas;
    this.d += (dRaw - this.d) * dt / (P.dTau + dt);
    this.p = g.kp * e;
    var iNew = clamp(this.i + g.ki * e * dt, -P.intLim, P.intLim);
    var u = ff + this.p + iNew + g.kd * this.d;
    var sat = u > P.outLim || u < -P.outLim;
    if (!sat || (u > P.outLim && e < 0) || (u < -P.outLim && e > 0)) this.i = iNew;
    this.out = clamp(ff + this.p + this.i + g.kd * this.d, -P.outLim, P.outLim);
    return this.out;
  };

  /* ---------------- telemetry ring buffer (Core 0 side) ---------------- */
  var FIELDS = ['t', 'state', 'baseP', 'baseR', 'payP', 'payR', 'estP', 'estR', 'tgtP', 'tgtR',
    'cmdP', 'actP', 'cmdR', 'actR', 'baseEstP', 'baseEstR', 'jointP', 'jointR'];
  function Ring(cap) { this.cap = cap; this.n = 0; this.head = 0; this.cols = FIELDS.map(function () { return new Float32Array(cap); }); }
  Ring.prototype.push = function (row) {
    for (var i = 0; i < FIELDS.length; i++) this.cols[i][this.head] = row[i];
    this.head = (this.head + 1) % this.cap; if (this.n < this.cap) this.n++;
  };
  Ring.prototype.get = function (f, k) { return this.cols[f][(this.head - this.n + k + this.cap) % this.cap]; };
  Ring.prototype.clear = function () { this.n = 0; this.head = 0; };

  var STATES = ['STANDBY', 'ACTIVE', 'DEGRADED', 'SAFE_LOCK'];

  /* ---------------- the simulator ---------------- */
  function Sim(opt) {
    opt = opt || {};
    this.params = copy(DEFAULTS);
    if (opt.params) merge(this.params, opt.params);
    this.ring = new Ring(opt.ringCap || 6000);   // 60 s at 100 Hz
    this.reset(opt.seed == null ? 1 : opt.seed);
  }
  function merge(a, b) { for (var k in b) { if (b[k] && typeof b[k] === 'object' && !Array.isArray(b[k])) { a[k] = a[k] || {}; merge(a[k], b[k]); } else a[k] = b[k]; } }

  Sim.prototype.reset = function (seed) {
    if (seed != null) this.seed = seed;
    var r = rng(this.seed);
    this.rand = r; this.t = 0; this.tick = 0; this.state = 'STANDBY'; this.booted = false;
    this.dist = new Disturbance(r);
    this.dist.mode = this.params.dist.mode; this.dist.mag = this.params.dist.mag; this.dist.freq = this.params.dist.freq;
    this.dist.t0 = CFG.bootS; this.dist.stepAt = CFG.bootS + 0.5;
    this.base = { p: 0, r: 0 }; this.pay = { p: 0, r: 0 };
    this.q = { r: 0, p: 0, rd: 0, pd: 0 };          // joint angles (deg) and rates (deg/s): truth
    this.Rb = fromEuler(0, 0); this.Rr = this.Rb; this.Rp = this.Rb; this.wb = [0, 0, 0];
    this.kin = { pay: this.kinInit(), base: this.kinInit() };
    this.servoP = new Servo('pitch'); this.servoR = new Servo('roll');
    this.imuB = new Imu('base', r); this.imuP = new Imu('payload', r);
    this.fusB = new Fusion('base'); this.fusP = new Fusion('payload');
    this.pidP = new Pid(this.params.gains.pitch); this.pidR = new Pid(this.params.gains.roll);
    this.payOkSince = null; this.lockCount = 0;
    this.follow = { p: { bad: 0, good: 0, fault: false, lp: 0, res: 0 }, r: { bad: 0, good: 0, fault: false, lp: 0, res: 0 } };
    this.ff = { p: 0, r: 0 }; this.events = []; this.seen = { p: 0, r: 0 }; this.ballStop = false;
    this.tau = { r: 0, p: 0, gr: 0, gp: 0 };
    this.execUs = 0; this.ring.clear();
    this.sense = { pay: { f: [0, 0, 1], w: [0, 0, 0] }, base: { f: [0, 0, 1], w: [0, 0, 0] } };
  };
  Sim.prototype.kinInit = function () { return { pos: null, prev: false, vel: [0, 0, 0], f: [0, 0, 1], w: [0, 0, 0] }; };
  Sim.prototype.log = function (msg) { this.events.push({ t: this.t, msg: msg }); if (this.events.length > 60) this.events.shift(); };
  Sim.prototype.setFault = function (what, kind) {
    var o = { imuBase: this.imuB, imuPayload: this.imuP, servoPitch: this.servoP, servoRoll: this.servoR }[what];
    if (o && o.fault !== kind) { o.fault = kind; this.log('fault ' + what + ' = ' + kind); }
  };
  Sim.prototype.setDist = function (mode, mag, freq) {
    var d = this.params.dist;
    if (mode != null) { d.mode = mode; this.dist.setMode(mode, Math.max(this.t, CFG.bootS)); }
    if (mag != null) { d.mag = mag; this.dist.mag = mag; }
    if (freq != null) { d.freq = freq; this.dist.freq = freq; }
  };
  Sim.prototype.impulse = function () { this.dist.kick(this.t); this.log('step impulse'); };

  Sim.prototype.stepOnce = function () {
    var dt = CFG.dt, t = this.t, P = this.params;
    var booting = t < CFG.bootS;

    /* 1. sense: average of the last tick's true motion at each IMU, then the sensor model */
    this.seen = { p: this.pay.p, r: this.pay.r };   // payload truth at the instant the IMU sampled it
    var sB = this.imuB.sample(this.sense.base, t, dt), sP = this.imuP.sample(this.sense.pay, t, dt);
    if (booting) { this.fusB.calibrate(sB); this.fusP.calibrate(sP); }
    else if (!this.booted) { this.fusB.finishCal(); this.fusP.finishCal(); this.booted = true; this.log('gyro bias calibrated'); }
    this.fusB.update(sB, t, dt);
    this.fusP.comp = CFG.fusion.leverComp ? this.leverComp(sB, dt) : null;
    // the pivot is 101 mm above the ball: while the base rocks fast, the payload accelerometer sees that motion
    this.fusP.gate = this.fusB.valid && Math.sqrt(this.fusB.pr * this.fusB.pr + this.fusB.rr * this.fusB.rr) > CFG.fusion.baseGate;
    this.fusP.update(sP, t, dt);
    if (t - this.fusB.lastT > CFG.fusion.staleS) this.fusB.valid = false;
    if (t - this.fusP.lastT > CFG.fusion.staleS) this.fusP.valid = false;

    /* 2. state machine */
    var prev = this.state, st;
    var payOk = this.fusP.valid, baseOk = this.fusB.valid;
    if (payOk) { if (this.payOkSince === null) this.payOkSince = t; } else this.payOkSince = null;
    if (booting || !P.stab) st = 'STANDBY';
    else if (!payOk) st = 'SAFE_LOCK';
    else if (prev === 'SAFE_LOCK' && t - this.payOkSince < CFG.sm.recoverS) st = 'SAFE_LOCK';
    else st = baseOk ? 'ACTIVE' : 'DEGRADED';
    if (st !== prev) {
      if (st === 'SAFE_LOCK' || st === 'STANDBY') { this.pidP.reset(); this.pidR.reset(); }
      if (st === 'SAFE_LOCK') this.lockCount++;
      this.log(prev + ' -> ' + st); this.state = st;
    }

    /* 3. control law: feed-forward = levelling IK on the predicted base attitude; PID trims the rest */
    var cmdP = 0, cmdR = 0;
    this.pidP.g = P.gains.pitch; this.pidR.g = P.gains.roll;
    if (st === 'ACTIVE' || st === 'DEGRADED') {
      var useFF = P.ff && st === 'ACTIVE';
      var bp = useFF ? P.kff * (this.fusB.pitch + P.krate * this.fusB.pr) : 0;
      var br = useFF ? P.kff * (this.fusB.roll + P.krate * this.fusB.rr) : 0;
      var ik = levelingIK(br, bp, P.tgtR, P.tgtP);
      this.ff.p = ik.p; this.ff.r = ik.r;
      cmdP = this.pidP.update(P.tgtP, this.fusP.pitch, dt, ik.p);
      cmdR = this.pidR.update(P.tgtR, this.fusP.roll, dt, ik.r);
      var seenJ = baseOk ? levelingIK(this.fusB.roll, this.fusB.pitch, this.fusP.roll, this.fusP.pitch) : null;
      this.watch(this.follow.p, cmdP, seenJ ? seenJ.p : 0, P.tgtP - this.fusP.pitch, baseOk, 'pitch');
      this.watch(this.follow.r, cmdR, seenJ ? seenJ.r : 0, P.tgtR - this.fusP.roll, baseOk, 'roll');
    } else { this.ff.p = this.ff.r = 0; }
    this.servoP.command(cmdP, t); this.servoR.command(cmdR, t);

    /* 4. plant: base on the ball, servo motion, nested joint dynamics, IMU kinematics */
    var h = dt / CFG.physSub;
    for (var s = 0; s < CFG.physSub; s++) this.physics(t + (s + 1) * h, h, !booting);
    this.sense.pay = { f: this.kin.pay.f.slice(), w: this.kin.pay.w.slice() };      // after the on-chip DLPF
    this.sense.base = { f: this.kin.base.f.slice(), w: this.kin.base.w.slice() };
    this.t = t + dt; this.tick++;

    if (this.tick % 5 === 0) this.ring.push([this.t, STATES.indexOf(this.state), this.base.p, this.base.r,
      this.pay.p, this.pay.r, this.fusP.pitch, this.fusP.roll, P.tgtP, P.tgtR,
      this.servoP.cmd, this.servoP.actual, this.servoR.cmd, this.servoR.actual, this.fusB.pitch, this.fusB.roll, this.q.p, this.q.r]);
  };

  Sim.prototype.physics = function (tt, h, live) {
    var Gm = CFG.geom, B = CFG.body, L = CFG.link, S = CFG.servo, q = this.q;
    // base attitude on the ball (kinematic: the disturbance drives it)
    var bd = this.dist.sample(tt, h, live);
    this.ballStop = this.dist.stopped;
    var Rb = fromEuler(bd[0], bd[1]);
    var wbBody = omegaBody(this.Rb, Rb, h), wb = mv(Rb, wbBody);          // base rate, world axes
    var ab = sc(sub(wb, this.wb), 1 / h);                                // base angular acceleration, world axes
    this.Rb = Rb; this.wb = wb; this.base = { p: bd[0], r: bd[1] };
    // servo shafts move toward their latched targets against the linkage torque
    var cR = 2 * L.zeta * Math.sqrt(L.k * B.roll.I), cP = 2 * L.zeta * Math.sqrt(L.k * B.pitch.I);
    var tauR = L.k * (this.servoR.actual - q.r) * D2R + cR * (this.servoR.vel - q.rd) * D2R;
    var tauP = L.k * (this.servoP.actual - q.p) * D2R + cP * (this.servoP.vel - q.pd) * D2R;
    this.servoR.move(h, tauR); this.servoP.move(h, tauP);
    // nested joints: roll frame about the base's X axis, pitch yoke about the roll frame's Y axis
    var Rr = mm(Rb, rx(q.r * D2R)), Rp = mm(Rr, ry(q.p * D2R));
    var axR = mv(Rb, [1, 0, 0]), axP = mv(Rr, [0, 1, 0]);
    var gF = [0, 0, -G];
    var tgR = dot(axR, cross(sc(mv(Rr, B.roll.cg), 0.001), sc(gF, B.roll.m)));     // gravity torque, N m
    var tgP = dot(axP, cross(sc(mv(Rp, B.pitch.cg), 0.001), sc(gF, B.pitch.m)));
    tauR = L.k * (this.servoR.actual - q.r) * D2R + cR * (this.servoR.vel - q.rd) * D2R;
    tauP = L.k * (this.servoP.actual - q.p) * D2R + cP * (this.servoP.vel - q.pd) * D2R;
    var qrdd = (tauR + tgR) / B.roll.I - dot(ab, axR);                  // rad/s^2, relative to the base
    var qpdd = (tauP + tgP) / B.pitch.I - dot(ab, axP);
    q.rd += qrdd * R2D * h; q.pd += qpdd * R2D * h;
    q.r += q.rd * h; q.p += q.pd * h;
    var stop = S.limit + 0.5;                                            // frames meet just past the servo limit
    if (q.r > stop) { q.r = stop; q.rd = Math.min(q.rd, 0); } if (q.r < -stop) { q.r = -stop; q.rd = Math.max(q.rd, 0); }
    if (q.p > stop) { q.p = stop; q.pd = Math.min(q.pd, 0); } if (q.p < -stop) { q.p = -stop; q.pd = Math.max(q.pd, 0); }
    this.tau = { r: tauR, p: tauP, gr: tgR, gp: tgP };
    Rr = mm(Rb, rx(q.r * D2R)); Rp = mm(Rr, ry(q.p * D2R));
    this.Rr = Rr; var RpOld = this.Rp; this.Rp = Rp;
    var e = eulerOf(Rp); this.pay = { p: e.p, r: e.r };
    // IMU kinematics: world position of each IMU, its acceleration, and the body rate
    var ball = Gm.ball, piv = add(ball, mv(Rb, sub(Gm.pivot, ball)));
    var posP = sc(add(piv, mv(Rp, sub(Gm.imuPay, Gm.pivot))), 0.001);
    var posB = sc(add(ball, mv(Rb, sub(Gm.imuBase, ball))), 0.001);
    this.accum(this.kin.pay, posP, Rp, omegaBody(RpOld, Rp, h), h);
    this.accum(this.kin.base, posB, Rb, wbBody, h);
  };
  // Firmware-side lever-arm compensation, sensor data only: the base IMU's rates give the base's angular velocity and
  // acceleration; the CAD gives the arm from the ball to the pivot (fixed in the base). The pivot's acceleration is
  // rotated into payload axes through the joint angles the two IMU estimates imply, then removed from the payload accel.
  Sim.prototype.leverComp = function (sB, dt) {
    var c = this.lc || (this.lc = { w: [0, 0, 0], a: [0, 0, 0], ok: false });
    if (!sB || !sB.ok || !this.fusB.valid) { c.ok = false; return null; }
    var b = this.fusB.bias, w = [(sB.gx - b[0]) * D2R, (sB.gy - b[1]) * D2R, (sB.gz - b[2]) * D2R];
    var k = dt / (CFG.fusion.alphaTau + dt);
    for (var i = 0; i < 3; i++) { var wf = c.w[i] + (w[i] - c.w[i]) * k; if (c.ok) c.a[i] += ((wf - c.w[i]) / dt - c.a[i]) * k; c.w[i] = wf; }
    c.ok = true;
    var r = sc(sub(CFG.geom.pivot, CFG.geom.ball), 0.001);                      // m, base axes
    var acc = add(cross(c.a, r), cross(c.w, cross(c.w, r)));                     // m/s^2, base axes
    var j = levelingIK(this.fusB.roll, this.fusB.pitch, this.fusP.roll, this.fusP.pitch);
    var Rbp = mm(rx(j.r * D2R), ry(j.p * D2R));
    return sc(mtv(Rbp, acc), 1 / G);                                             // g, payload axes
  };
  // specific force in g, body axes: R^T (a / g + up); then the MPU6500's digital low-pass filters (first order here)
  Sim.prototype.accum = function (k, pos, R, w, h) {
    var a = [0, 0, 0], C = CFG.imu;
    if (k.pos) { var v = sc(sub(pos, k.pos), 1 / h); if (k.prev) a = sc(sub(v, k.vel), 1 / h); k.vel = v; k.prev = true; }
    k.pos = pos;
    var f = mtv(R, add(sc(a, 1 / G), [0, 0, 1]));
    var ka = 2 * Math.PI * C.accLpf * h, kg = 2 * Math.PI * C.gyroLpf * h;
    ka /= 1 + ka; kg /= 1 + kg;
    for (var i = 0; i < 3; i++) { k.f[i] += (f[i] - k.f[i]) * ka; k.w[i] += (w[i] - k.w[i]) * kg; }
  };
  // SG90 gives no position feedback: the joint angles are inferred from the two IMUs through the IK and compared
  // with the low-passed command (servo latency). Without the base IMU, the payload error alone is used.
  Sim.prototype.watch = function (w, cmd, joint, err, baseOk, name) {
    var Sm = CFG.sm, dt = CFG.dt;
    w.lp += (cmd - w.lp) * dt / (Sm.cmdTau + dt);
    w.res = baseOk ? w.lp - joint : err;
    var lim = baseOk ? Sm.residErr : Sm.followErr;
    if (Math.abs(w.res) > lim) { w.bad += dt; w.good = 0; } else if (Math.abs(w.res) < Sm.clearErr) { w.good += dt; w.bad = 0; }
    if (!w.fault && w.bad >= Sm.followS) { w.fault = true; this.log(name + ' axis not following (inferred from the two IMUs)'); }
    if (w.fault && w.good >= Sm.clearS) { w.fault = false; this.log(name + ' axis following again'); }
  };
  Sim.prototype.run = function (n) { for (var i = 0; i < n; i++) this.stepOnce(); };

  /* ---------------- Tests 1-10: headless, deterministic (seeded) ---------------- */
  function rms(a) { var s = 0; for (var i = 0; i < a.length; i++) s += a[i] * a[i]; return Math.sqrt(s / Math.max(a.length, 1)); }
  function finite(a) { for (var i = 0; i < a.length; i++) if (!isFinite(a[i])) return false; return true; }
  function f2(x) { return (Math.round(x * 100) / 100).toFixed(2); }
  function record(sim, ticks, hook) {
    var out = { t: [], tgtP: [], tgtR: [], baseP: [], baseR: [], payP: [], payR: [], estP: [], estR: [], cmdP: [], cmdR: [], actP: [], actR: [], state: [], iR: [] };
    for (var k = 0; k < ticks; k++) {
      if (hook) hook(sim, k);
      sim.stepOnce();
      if (k % 5 === 0) {
        var P = sim.params;
        out.t.push(sim.t); out.tgtP.push(P.tgtP); out.tgtR.push(P.tgtR);
        out.baseP.push(sim.base.p); out.baseR.push(sim.base.r); out.payP.push(sim.pay.p); out.payR.push(sim.pay.r);
        out.estP.push(sim.fusP.pitch); out.estR.push(sim.fusP.roll);
        out.cmdP.push(sim.servoP.cmd); out.cmdR.push(sim.servoR.cmd); out.actP.push(sim.servoP.actual); out.actR.push(sim.servoR.actual);
        out.state.push(sim.state); out.iR.push(sim.pidR.i);
      }
    }
    return out;
  }
  function slice(rec, key, t0, t1) { var r = []; for (var i = 0; i < rec.t.length; i++) if (rec.t[i] >= t0 && rec.t[i] <= t1) r.push(rec[key][i]); return r; }
  function errs(rec, ax, t0, t1) {
    var e = [], P = ax === 'P' ? 'payP' : 'payR', T = ax === 'P' ? 'tgtP' : 'tgtR';
    for (var i = 0; i < rec.t.length; i++) if (rec.t[i] >= t0 && rec.t[i] <= t1) e.push(rec[P][i] - rec[T][i]);
    return e;
  }
  function settle(rec, ax, tStep, band) {
    var P = ax === 'P' ? 'payP' : 'payR', T = ax === 'P' ? 'tgtP' : 'tgtR', last = tStep;
    for (var i = 0; i < rec.t.length; i++) if (rec.t[i] >= tStep && Math.abs(rec[P][i] - rec[T][i]) > band) last = rec.t[i];
    return last - tStep;
  }
  function peak(a) { var m = 0; for (var i = 0; i < a.length; i++) m = Math.max(m, Math.abs(a[i])); return m; }
  function mean0(a) { var m = a.reduce(function (x, y) { return x + y; }, 0) / Math.max(a.length, 1); return a.map(function (v) { return v - m; }); }
  function mk(params, seed) { return new Sim({ params: params, seed: seed || 42, ringCap: 16 }); }
  function series(rec, keys) { return { t: rec.t, lines: keys.map(function (k) { return { key: k[0], name: k[1], data: rec[k[0]] }; }) }; }
  function merge2(a, b) { var c = copy(a); merge(c, b); return c; }

  var SPEC_INT_LIM = 40;   // fixed here so a changed config cannot hide a missing clamp
  var TESTS = [
    { name: 'Normal target hold', desc: 'No disturbance. Target pitch +10 deg, roll -5 deg. Pass: final 1 s RMS error under 0.5 deg on both axes.',
      run: function () {
        var s = mk({ tgtP: 10, tgtR: -5, dist: { mode: 'none' } }), rec = record(s, 2500);
        var eP = rms(errs(rec, 'P', 4, 5)), eR = rms(errs(rec, 'R', 4, 5));
        return { pass: eP < 0.5 && eR < 0.5, metrics: 'RMS error pitch ' + f2(eP) + ' deg, roll ' + f2(eR) + ' deg', plot: series(rec, [['tgtP', 'target pitch'], ['payP', 'payload pitch'], ['tgtR', 'target roll'], ['payR', 'payload roll']]) };
      } },
    { name: 'Pitch step', desc: 'Base pitch steps +15 deg on the ball at t = 1.0 s. Pass: payload back within 1 deg in under 0.8 s, final error under 0.5 deg.',
      run: function () {
        var s = mk({ dist: { mode: 'pitchStep', mag: 15 } }), rec = record(s, 2000);
        var st = settle(rec, 'P', 1.0, 1.0), pk = peak(errs(rec, 'P', 1.0, 4)), fin = rms(errs(rec, 'P', 3, 4));
        return { pass: st < 0.8 && fin < 0.5, metrics: 'peak deviation ' + f2(pk) + ' deg, settle (1 deg) ' + f2(st) + ' s, final ' + f2(fin) + ' deg', plot: series(rec, [['baseP', 'base pitch'], ['payP', 'payload pitch'], ['cmdP', 'servo cmd'], ['actP', 'servo shaft']]) };
      } },
    { name: 'Roll step', desc: 'Base roll steps +15 deg on the ball at t = 1.0 s. Pass: payload back within 1 deg in under 0.8 s, final error under 0.5 deg.',
      run: function () {
        var s = mk({ dist: { mode: 'rollStep', mag: 15 } }), rec = record(s, 2000);
        var st = settle(rec, 'R', 1.0, 1.0), pk = peak(errs(rec, 'R', 1.0, 4)), fin = rms(errs(rec, 'R', 3, 4));
        return { pass: st < 0.8 && fin < 0.5, metrics: 'peak deviation ' + f2(pk) + ' deg, settle (1 deg) ' + f2(st) + ' s, final ' + f2(fin) + ' deg', plot: series(rec, [['baseR', 'base roll'], ['payR', 'payload roll'], ['cmdR', 'servo cmd'], ['actR', 'servo shaft']]) };
      } },
    { name: 'Combined multi-axis', desc: 'Pitch and roll sinusoids 15 deg at 0.5 Hz, 90 deg apart: a 15 deg cone on the ball. Pass: disturbance rejection over 85 % on both axes.',
      run: function () {
        var s = mk({ dist: { mode: 'combined', mag: 15, freq: 0.5 } }), rec = record(s, 4500);
        var jP = 100 * (1 - rms(errs(rec, 'P', 3, 9)) / rms(mean0(slice(rec, 'baseP', 3, 9))));
        var jR = 100 * (1 - rms(errs(rec, 'R', 3, 9)) / rms(mean0(slice(rec, 'baseR', 3, 9))));
        return { pass: jP > 85 && jR > 85, metrics: 'rejection pitch ' + f2(jP) + ' %, roll ' + f2(jR) + ' %', plot: series(rec, [['baseP', 'base pitch'], ['payP', 'payload pitch'], ['baseR', 'base roll'], ['payR', 'payload roll']]) };
      } },
    { name: '10x sensor noise', desc: 'Both IMUs at 10x noise, sinusoid 10 deg at 0.3 Hz. Pass: payload RMS error under 1.5 deg, no NaN, servo command steps under 3 deg per tick.',
      run: function () {
        var s = mk({ dist: { mode: 'sine', mag: 10, freq: 0.3 } }); s.setFault('imuBase', 'noise'); s.setFault('imuPayload', 'noise');
        var rec = record(s, 4000), eP = rms(errs(rec, 'P', 2, 8)), eR = rms(errs(rec, 'R', 2, 8)), j = 0;
        for (var i = 1; i < rec.cmdP.length; i++) j = Math.max(j, Math.abs(rec.cmdP[i] - rec.cmdP[i - 1]) / 5);
        var ok = finite(rec.payP) && finite(rec.cmdP) && finite(rec.cmdR);
        return { pass: ok && eP < 1.5 && eR < 1.5 && j < 3, metrics: 'RMS error pitch ' + f2(eP) + ', roll ' + f2(eR) + ' deg, largest cmd step ' + f2(j) + ' deg/tick', plot: series(rec, [['baseP', 'base pitch'], ['payP', 'payload true'], ['estP', 'payload estimate'], ['cmdP', 'servo cmd']]) };
      } },
    { name: 'IMU failover and safe lock', desc: 'Base IMU disconnected at 1.0 s, payload IMU at 2.0 s, both restored at 3.0 s. Pass: DEGRADED within 50 ms, SAFE LOCK within 50 ms with commands at 0, back to ACTIVE within 1 s.',
      run: function () {
        var s = mk({ dist: { mode: 'sine', mag: 8, freq: 0.4 } }), tDeg = null, tLock = null, tBack = null, cmd0 = true;
        var rec = record(s, 2500, function (sim) {
          var t = sim.t;
          if (Math.abs(t - 1.0) < 1e-6) sim.setFault('imuBase', 'disconnected');
          if (Math.abs(t - 2.0) < 1e-6) sim.setFault('imuPayload', 'disconnected');
          if (Math.abs(t - 3.0) < 1e-6) { sim.setFault('imuBase', 'healthy'); sim.setFault('imuPayload', 'healthy'); }
          if (tDeg === null && t > 1 && sim.state === 'DEGRADED') tDeg = t - 1;
          if (tLock === null && t > 2 && sim.state === 'SAFE_LOCK') tLock = t - 2;
          if (tLock !== null && t < 3 && t > 2 + tLock + 0.002 && (sim.servoP.cmd !== 0 || sim.servoR.cmd !== 0 || sim.pidP.i !== 0)) cmd0 = false;
          if (tBack === null && t > 3 && sim.state === 'ACTIVE') tBack = t - 3;
        });
        var pass = tDeg !== null && tDeg <= 0.05 && tLock !== null && tLock <= 0.05 && cmd0 && tBack !== null && tBack <= 1.0;
        return { pass: pass, metrics: 'DEGRADED after ' + (tDeg === null ? 'never' : f2(tDeg * 1000) + ' ms') + ', SAFE LOCK after ' + (tLock === null ? 'never' : f2(tLock * 1000) + ' ms') + ', commands held at 0: ' + (cmd0 ? 'yes' : 'no') + ', ACTIVE again after ' + (tBack === null ? 'never' : f2(tBack) + ' s'), plot: series(rec, [['baseP', 'base pitch'], ['payP', 'payload pitch'], ['cmdP', 'servo cmd'], ['actP', 'servo shaft']]) };
      } },
    { name: 'Servo stall isolation', desc: 'Roll servo stalls at 1.5 s under a 10 deg, 0.5 Hz sinusoid. Pass: pitch error within 1.3x the healthy run, roll integrator inside its +-40 deg clamp, roll fault inferred from the two IMUs.',
      run: function () {
        var p = { dist: { mode: 'sine', mag: 10, freq: 0.5 } };
        var ref = record(mk(p), 3500), eRef = rms(errs(ref, 'P', 2, 7));
        var s = mk(p), flagged = false;
        var rec = record(s, 3500, function (sim) { if (Math.abs(sim.t - 1.5) < 1e-6) sim.setFault('servoRoll', 'stalled'); if (sim.follow.r.fault) flagged = true; });
        var eP = rms(errs(rec, 'P', 2, 7)), iMax = peak(rec.iR);
        return { pass: eP <= 1.3 * eRef + 0.05 && iMax <= SPEC_INT_LIM + 1e-6 && flagged, metrics: 'pitch RMS ' + f2(eP) + ' deg (healthy ' + f2(eRef) + '), roll integrator peak ' + f2(iMax) + ' deg (spec clamp ' + SPEC_INT_LIM + '), fault inferred: ' + (flagged ? 'yes' : 'no'), plot: series(rec, [['baseR', 'base roll'], ['payR', 'payload roll'], ['cmdR', 'roll cmd'], ['actR', 'roll shaft']]) };
      } },
    { name: 'PID tuning comparison', desc: 'Pitch step 15 deg, feed-forward off, three gain sets. Pass: the default set has a lower integral of absolute error than the soft set, and less overshoot than the aggressive set.',
      run: function () {
        var sets = [['soft', { kp: 0.15, ki: 4, kd: 0 }], ['default', copy(DEFAULTS.gains.pitch)], ['aggressive', { kp: 0.8, ki: 28, kd: 0.01 }]], res = [], plot = null, lines = [];
        sets.forEach(function (g) {
          var r = record(mk({ ff: false, dist: { mode: 'pitchStep', mag: 15 }, gains: { pitch: g[1] } }), 2000);
          var e = errs(r, 'P', 1.0, 4), iae = 0, os = 0, first = 0, i;
          for (i = 0; i < e.length; i++) { iae += Math.abs(e[i]) * 0.01; if (Math.abs(e[i]) > Math.abs(first)) first = e[i]; }
          for (i = 0; i < e.length; i++) if (e[i] * first < 0) os = Math.max(os, Math.abs(e[i]));   // swing past the target
          res.push({ n: g[0], iae: iae, os: os });
          lines.push({ key: 'payP', name: g[0], data: r.payP }); plot = r.t;
        });
        var d = res[1];
        return { pass: d.iae < res[0].iae && d.os < res[2].os, metrics: res.map(function (x) { return x.n + ': IAE ' + f2(x.iae) + ' deg s, overshoot ' + f2(x.os) + ' deg'; }).join('; '), plot: { t: plot, lines: lines } };
      } },
    { name: 'Feed-forward comparison', desc: 'Sinusoid 15 deg at 1 Hz with feed-forward off, then on. Pass: feed-forward cuts RMS pitch error below 50 % of the feedback-only run.',
      run: function () {
        var p = { dist: { mode: 'sine', mag: 15, freq: 1.0 } };
        var off = record(mk(merge2(p, { ff: false })), 3500), on = record(mk(merge2(p, { ff: true })), 3500);
        var eOff = rms(errs(off, 'P', 2, 7)), eOn = rms(errs(on, 'P', 2, 7));
        return { pass: eOn < 0.5 * eOff, metrics: 'RMS pitch error, feedback only ' + f2(eOff) + ' deg, with feed-forward ' + f2(eOn) + ' deg (' + f2(100 * eOn / eOff) + ' %)', plot: { t: on.t, lines: [{ key: 'baseP', name: 'base pitch', data: on.baseP }, { key: 'off', name: 'payload, feedback only', data: off.payP }, { key: 'payP', name: 'payload, with feed-forward', data: on.payP }] } };
      } },
    { name: '30 s endurance', desc: '15,000 ticks of turbulence (12 deg, 0.6 Hz) plus impulses every 5 s. Pass: exactly 15,000 ticks, no NaN, ACTIVE at the end, estimate RMS error under 1 deg and not growing (last 5 s under 1.5x the first 5 s), transient estimate peaks under 3 deg, payload RMS error under 1.5 deg.',
      run: function () {
        var s = mk({ dist: { mode: 'turbulence', mag: 12, freq: 0.6 } }, 7), w0 = [], w1 = [], all = [], ee = 0;
        var rec = record(s, 15000, function (sim, k) {
          if (k > 0 && k % 2500 === 0) sim.impulse();
          if (sim.t > 1) {
            var a = sim.fusP.pitch - sim.seen.p, b = sim.fusP.roll - sim.seen.r;
            all.push(a, b); ee = Math.max(ee, Math.abs(a), Math.abs(b));
            if (sim.t < 6) w0.push(a, b); if (sim.t > 25) w1.push(a, b);
          }
        });
        var eP = rms(errs(rec, 'P', 1, 30)), eR = rms(errs(rec, 'R', 1, 30)), eAll = rms(all), r0 = rms(w0), r1 = rms(w1);
        var ok = s.tick === 15000 && finite(rec.payP) && finite(rec.payR) && finite(rec.cmdP) && finite(rec.cmdR) && s.state === 'ACTIVE';
        return { pass: ok && eAll < 1 && r1 < 1.5 * r0 && ee < 3 && eP < 1.5 && eR < 1.5,
          metrics: 'ticks ' + s.tick + ', final ' + s.state + ', estimate RMS ' + f2(eAll) + ' deg (first 5 s ' + f2(r0) + ', last 5 s ' + f2(r1) + '), worst transient ' + f2(ee) + ' deg, payload RMS error pitch ' + f2(eP) + ', roll ' + f2(eR) + ' deg',
          plot: series(rec, [['baseP', 'base pitch'], ['payP', 'payload pitch'], ['baseR', 'base roll'], ['payR', 'payload roll']]) };
      } }
  ];

  return { CFG: CFG, DEFAULTS: DEFAULTS, Sim: Sim, FIELDS: FIELDS, STATES: STATES, TESTS: TESTS, copy: copy,
    levelingIK: levelingIK, fromEuler: fromEuler, eulerOf: eulerOf, mm: mm, rx: rx, ry: ry };
})();
if (typeof module !== 'undefined') module.exports = SF;
