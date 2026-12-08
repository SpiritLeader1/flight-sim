// F-16 flight dynamics for the web simulator. Use it INSTEAD of physics.js.
// SPDX-License-Identifier: GPL-3.0-only
//
// Ported from AeroBenchVVPython by Stanley Bak (GPL-3.0), commit 94d4464:
//   https://github.com/stanleybak/AeroBenchVVPython  (code/aerobench/lowlevel/)
//   morellif16.py, subf16_model.py, thrust.py, tgear.py, pdot.py, rtau.py, adc.py
// Original references:
//   [1] E. A. Morelli, "Global nonlinear parametric modelling with application to
//       F-16 aerodynamics", American Control Conference, 1998.
//   [2] B. L. Stevens, F. L. Lewis, "Aircraft Control and Simulation".
//   [3] L. T. Nguyen et al., NASA Technical Paper 1538, 1979.
// Changes from the source (2026): translated to JavaScript; the extra table damping
// (dampp) is NOT added, because Morelli's polynomials already contain damping;
// angle limits applied; quaternion attitude. The flight control laws, actuator lag
// and ground handling below are simple additions and come from NO reference.
// Not for flight training. Does not represent any operational aircraft.

(() => { // keeps these names from clashing with main.js

const DEG = Math.PI / 180;
const FT = 0.3048;
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));

// ---- Aircraft constants (subf16_model.py), units: ft, slug, s ----
const S = 300, B = 30, CBAR = 11.32, G_FT = 32.17, INV_MASS = 1.57e-3, HE = 160;
const C1 = -0.770, C2 = 0.02755, C3 = 1.055e-4, C4 = 1.642e-6, C5 = 0.9604;
const C6 = 1.759e-2, C7 = 1.792e-5, C8 = -0.7336, C9 = 1.587e-5;

// ---- Morelli polynomial coefficients (morellif16.py) ----
const K = {
  a: [-1.943367e-2, 2.136104e-1, -2.903457e-1, -3.348641e-3, -2.060504e-1, 6.988016e-1, -9.035381e-1],
  b: [4.833383e-1, 8.644627, 1.131098e1, -7.422961e1, 6.075776e1],
  c: [-1.145916, 6.016057e-2, 1.642479e-1],
  d: [-1.006733e-1, 8.679799e-1, 4.260586, -6.923267],
  e: [8.071648e-1, 1.189633e-1, 4.177702, -9.162236],
  f: [-1.378278e-1, -4.211369, 4.775187, -1.026225e1, 8.399763, -4.354000e-1],
  g: [-3.054956e1, -4.132305e1, 3.292788e2, -6.848038e2, 4.080244e2],
  h: [-1.05853e-1, -5.776677e-1, -1.672435e-2, 1.357256e-1, 2.172952e-1, 3.464156, -2.835451, -1.098104],
  i: [-4.126806e-1, -1.189974e-1, 1.247721, -7.391132e-1],
  j: [6.250437e-2, 6.067723e-1, -1.101964, 9.100087, -1.192672e1],
  k: [-1.463144e-1, -4.07391e-2, 3.253159e-2, 4.851209e-1, 2.978850e-1, -3.746393e-1, -3.213068e-1],
  l: [2.635729e-2, -2.192910e-2, -3.152901e-3, -5.817803e-2, 4.516159e-1, -4.928702e-1, -1.579864e-2],
  m: [-2.029370e-2, 4.660702e-2, -6.012308e-1, -8.062977e-2, 8.320429e-2, 5.018538e-1, 6.378864e-1, 4.226356e-1],
  n: [-5.19153, -3.554716, -3.598636e1, 2.247355e2, -4.120991e2, 2.411750e2],
  o: [2.993363e-1, 6.594004e-2, -2.003125e-1, -6.233977e-2, -2.107885, 2.141420, 8.476901e-1],
  p: [2.677652e-2, -3.298246e-1, 1.926178e-1, 4.013325, -4.404302],
  q: [-3.698756e-1, -1.167551e-1, -7.641297e-1],
  r: [-3.348717e-2, 4.276655e-2, 6.573646e-3, 3.535831e-1, -1.373308, 1.237582, 2.302543e-1, -2.512876e-1, 1.588105e-1, -5.199526e-1],
  s: [-8.115894e-2, -1.156580e-2, 2.514167e-2, 2.038748e-1, -3.337476e-1, 1.004297e-1],
};

// Aerodynamic coefficients. Angles and deflections in rad, rates in rad/s.
function aero(al, be, de, da, dr, p, q, r, V) {
  const { a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p: pp, q: qq, r: rr, s } = K;
  const al2 = al * al, al3 = al2 * al, al4 = al3 * al;
  const ph = p * B / (2 * V), qh = q * CBAR / (2 * V), rh = r * B / (2 * V);
  const poly = (co) => co.reduce((sum, x, n_) => sum + x * al ** n_, 0);

  const Cx = a[0] + a[1] * al + a[2] * de * de + a[3] * de + a[4] * al * de + a[5] * al2 + a[6] * al3
    + poly(b) * qh;
  const Cy = c[0] * be + c[1] * da + c[2] * dr + poly(d) * ph + poly(e) * rh;
  const Cz = (f[0] + f[1] * al + f[2] * al2 + f[3] * al3 + f[4] * al4) * (1 - be * be) + f[5] * de
    + poly(g) * qh;
  const Clda = k[0] + k[1] * al + k[2] * be + k[3] * al2 + k[4] * al * be + k[5] * al2 * be + k[6] * al3;
  const Cldr = l[0] + l[1] * al + l[2] * be + l[3] * al * be + l[4] * al2 * be + l[5] * al3 * be
    + l[6] * be * be;
  const Cl = h[0] * be + h[1] * al * be + h[2] * al2 * be + h[3] * be * be + h[4] * al * be * be
    + h[5] * al3 * be + h[6] * al4 * be + h[7] * al2 * be * be
    + poly(i) * ph + poly(j) * rh + Clda * da + Cldr * dr;
  const Cm = m[0] + m[1] * al + m[2] * de + m[3] * al * de + m[4] * de * de + m[5] * al2 * de
    + m[6] * de ** 3 + m[7] * al * de * de + poly(n) * qh;
  const Cnda = rr[0] + rr[1] * al + rr[2] * be + rr[3] * al * be + rr[4] * al2 * be + rr[5] * al3 * be
    + rr[6] * al2 + rr[7] * al3 + rr[8] * be ** 3 + rr[9] * al * be ** 3;
  const Cndr = s[0] + s[1] * al + s[2] * be + s[3] * al * be + s[4] * al2 * be + s[5] * al2;
  const Cn = o[0] * be + o[1] * al * be + o[2] * be * be + o[3] * al * be * be + o[4] * al2 * be
    + o[5] * al2 * be * be + o[6] * al3 * be
    + poly(pp) * ph + poly(qq) * rh + Cnda * da + Cndr * dr;
  return { Cx, Cy, Cz, Cl, Cm, Cn };
}

// ---- Engine (thrust.py, tgear.py, pdot.py, rtau.py). Rows: Mach 0..1 by 0.2;
//      columns: altitude 0..50000 ft by 10000. Values in lbf. ----
const IDLE = [
  [1060, 670, 880, 1140, 1500, 1860],
  [635, 425, 690, 1010, 1330, 1700],
  [60, 25, 345, 755, 1130, 1525],
  [-1020, -170, -300, 350, 910, 1360],
  [-2700, -1900, -1300, -247, 600, 1100],
  [-3600, -1400, -595, -342, -200, 700],
];
const MIL = [
  [12680, 9150, 6200, 3950, 2450, 1400],
  [12680, 9150, 6313, 4040, 2470, 1400],
  [12610, 9312, 6610, 4290, 2600, 1560],
  [12640, 9839, 7090, 4660, 2840, 1660],
  [12390, 10176, 7750, 5320, 3250, 1930],
  [11680, 9848, 8050, 6100, 3800, 2310],
];
const MAX = [
  [20000, 15000, 10800, 7000, 4000, 2500],
  [21420, 15700, 11225, 7323, 4435, 2600],
  [22700, 16860, 12250, 8154, 5000, 2835],
  [24240, 18910, 13760, 9285, 5700, 3215],
  [26070, 21075, 15975, 11115, 6860, 3950],
  [28886, 23319, 18300, 13484, 8642, 5057],
];

function thrust(power, altFt, mach) {
  const h = 0.0001 * Math.max(altFt, 0.01);
  const i = Math.min(Math.trunc(h), 4), dh = h - i;
  const mm = clamp(Math.trunc(5 * mach), 0, 4), dm = 5 * mach - mm;
  const look = (T) => {
    const lo = T[mm][i] * (1 - dh) + T[mm][i + 1] * dh;
    const hi = T[mm + 1][i] * (1 - dh) + T[mm + 1][i + 1] * dh;
    return lo + (hi - lo) * dm;
  };
  const mil = look(MIL);
  if (power < 50) { const idle = look(IDLE); return idle + (mil - idle) * power * 0.02; }
  return mil + (look(MAX) - mil) * (power - 50) * 0.02;
}

const powerCommand = (t) => (t <= 0.77 ? 64.94 * t : 217.38 * t - 117.38);

function powerRate(power, command) {
  const rtau = (dp) => (dp <= 25 ? 1 : dp >= 50 ? 0.1 : 1.9 - 0.036 * dp);
  let target = command, rate;
  if (command >= 50) {
    if (power >= 50) rate = 5;
    else { target = 60; rate = rtau(target - power); }
  } else if (power >= 50) { rate = 5; target = 40; } else rate = rtau(target - power);
  return rate * (target - power);
}

// ---- Equations of motion (subf16_model.py). ft/s, rad, deflections in degrees ----
function accelerations(x) {
  const { u, v, w, p, q, r, phi, theta, de, da, dr, power, altFt } = x;
  const vt = Math.hypot(u, v, w);
  const V = Math.max(vt, 50); // avoids divide-by-zero on the ground
  // Limits of the model's valid range
  const al = vt > 50 ? clamp(Math.atan2(w, u), -10 * DEG, 45 * DEG) : 0;
  const be = vt > 50 ? clamp(Math.asin(v / vt), -30 * DEG, 30 * DEG) : 0;
  const tfac = 1 - 0.703e-5 * altFt;                          // adc.py
  const temp = altFt >= 35000 ? 390 : 519 * tfac;
  const mach = vt / Math.sqrt(1.4 * 1716.3 * temp);
  const qbar = 0.5 * 2.377e-3 * tfac ** 4.14 * vt * vt;
  const co = aero(al, be, de * DEG, da * DEG, dr * DEG, p, q, r, V);
  const qs = qbar * S;
  const T = thrust(power, altFt, mach);
  return {
    du: r * v - q * w - G_FT * Math.sin(theta) + INV_MASS * (qs * co.Cx + T),
    dv: p * w - r * u + G_FT * Math.cos(theta) * Math.sin(phi) + INV_MASS * qs * co.Cy,
    dw: q * u - p * v + G_FT * Math.cos(theta) * Math.cos(phi) + INV_MASS * qs * co.Cz,
    dp: (C2 * p + C1 * r + C4 * HE) * q + qs * B * (C3 * co.Cl + C4 * co.Cn),
    dq: (C5 * p - C7 * HE) * r + C6 * (r * r - p * p) + qs * CBAR * C7 * co.Cm,
    dr: (C8 * p - C2 * r + C9 * HE) * q + qs * B * (C4 * co.Cl + C9 * co.Cn),
  };
}

// ---- Interface used by main.js (SI units, same names as physics.js) ----
function newState() {
  const V = 153, alpha = 0.0389; // near the trim point in low_level_controller.py
  return {
    north: 0, east: 0, h: 500,
    u: V * Math.cos(alpha), v: 0, w: V * Math.sin(alpha),
    phi: 0, theta: alpha, psi: 36.6 * DEG,
    p: 0, q: 0, r: 0,
    power: 9.06, de: -0.75, da: 0, dr: 0, trim: -0.75,
  };
}

// Simple fly-by-wire (not from a reference): keys command pitch rate and roll rate.
function flightControls(s, ctl, dt, onGround) {
  const V = Math.max(Math.hypot(s.u, s.v, s.w), 50);
  const alpha = V > 50 ? Math.atan2(s.w, s.u) : 0;
  const pitch = clamp(ctl.pitch / 0.5, -1, 1); // main.js sends +-0.5, +-0.3, +-0.5
  const roll = clamp(ctl.roll / 0.3, -1, 1);
  const yaw = clamp(ctl.yaw / 0.5, -1, 1);
  const turn = 9.81 / V * Math.sin(s.phi);

  let de, da = 0;
  if (onGround) {
    s.trim = 0;
    de = -20 * pitch;
  } else {
    let qCmd = 15 * DEG * pitch;
    if (Math.abs(s.phi) < 70 * DEG) qCmd += turn * Math.tan(s.phi); // hold height in turns
    qCmd = Math.min(qCmd, 2.0 * (25 * DEG - alpha));               // angle of attack limiter
    qCmd = Math.min(qCmd, 8 * 9.81 / V);                           // load factor limiter
    const error = (qCmd - s.q) / DEG;
    s.trim = clamp(s.trim - 1.5 * error * dt, -25, 25);
    de = s.trim - 0.6 * error;
    da = -0.25 * (120 * DEG * roll - s.p) / DEG;
  }
  const yawRate = s.r * Math.cos(alpha) - s.p * Math.sin(alpha) - turn;
  const dr = -20 * yaw + (onGround ? 0 : 0.8 * yawRate / DEG);

  const lag = Math.min(1, 20 * dt); // actuator lag
  s.de += (clamp(de, -25, 25) - s.de) * lag;
  s.da += (clamp(da, -21.5, 21.5) - s.da) * lag;
  s.dr += (clamp(dr, -30, 30) - s.dr) * lag;
}

function step(s, ctl, dt) {
  const ground = s.ground || 0;
  const onGround = s.h <= ground + 0.01;
  flightControls(s, ctl, dt, onGround);
  s.power += powerRate(s.power, powerCommand(ctl.throttle)) * dt;

  const a = accelerations({
    u: s.u / FT, v: s.v / FT, w: s.w / FT, p: s.p, q: s.q, r: s.r,
    phi: s.phi, theta: s.theta, de: s.de, da: s.da, dr: s.dr,
    power: s.power, altFt: s.h / FT,
  });
  s.u += a.du * FT * dt; s.v += a.dv * FT * dt; s.w += a.dw * FT * dt;
  s.p += a.dp * dt; s.q += a.dq * dt; s.r += a.dr * dt;

  // Attitude as a quaternion, so loops and vertical flight work
  const cr = Math.cos(s.phi / 2), sr = Math.sin(s.phi / 2);
  const cp = Math.cos(s.theta / 2), sp = Math.sin(s.theta / 2);
  const cy = Math.cos(s.psi / 2), sy = Math.sin(s.psi / 2);
  let qw = cr * cp * cy + sr * sp * sy, qx = sr * cp * cy - cr * sp * sy;
  let qy = cr * sp * cy + sr * cp * sy, qz = cr * cp * sy - sr * sp * cy;
  const h = 0.5 * dt, { p, q, r } = s;
  [qw, qx, qy, qz] = [
    qw + h * (-qx * p - qy * q - qz * r), qx + h * (qw * p + qy * r - qz * q),
    qy + h * (qw * q - qx * r + qz * p), qz + h * (qw * r + qx * q - qy * p),
  ];
  const len = Math.hypot(qw, qx, qy, qz);
  qw /= len; qx /= len; qy /= len; qz /= len;
  s.phi = Math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy));
  s.theta = Math.asin(clamp(2 * (qw * qy - qz * qx), -1, 1));
  s.psi = (Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)) + 2 * Math.PI) % (2 * Math.PI);

  // Position
  const sf = Math.sin(s.phi), cf = Math.cos(s.phi), st = Math.sin(s.theta), ct = Math.cos(s.theta);
  const ss = Math.sin(s.psi), cs = Math.cos(s.psi);
  s.north += (s.u * ct * cs + s.v * (sf * st * cs - cf * ss) + s.w * (cf * st * cs + sf * ss)) * dt;
  s.east += (s.u * ct * ss + s.v * (sf * st * ss + cf * cs) + s.w * (cf * st * ss - sf * cs)) * dt;
  s.h += (s.u * st - s.v * sf * ct - s.w * cf * ct) * dt;

  // Very simple ground (same idea as physics.js; no crash detection)
  if (s.h <= ground) {
    s.h = ground; s.phi = 0; s.p = 0; s.v = 0;
    if (s.theta <= 0) { s.theta = 0; s.q = Math.max(s.q, 0); }
    if (s.theta >= 14 * DEG) { s.theta = 14 * DEG; s.q = Math.min(s.q, 0); }
    s.w = s.u * Math.tan(s.theta);
    s.r = ctl.yaw * 0.3 * clamp(s.u / 8, 0, 1);
    s.u = Math.max(0, s.u - (ctl.brake ? 5 : 0.3) * dt);
  }
}

if (typeof window !== 'undefined') Object.assign(window, { newState, step });
if (typeof module !== 'undefined') module.exports = { newState, step, aero, thrust, accelerations, powerRate, powerCommand };
})();
