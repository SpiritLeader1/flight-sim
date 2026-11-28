const G = 9.81
const AC = { m: 1043, S: 16.2, b: 11.0, c: 1.49, Ix: 1285, Iy: 1825, Iz: 2667 };
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));

function newState() {
    return {
        north: 0, east: 0, h: 500,      // position (m)
        u: 52, v: 0, w: 0.7,            // velocity in body axes (m/s)
        phi: 0, theta: 0.014, psi: 0,   // roll, pitch, heading (rad)
        p: 0, q: 0, r: 0,               // angular velocity (rad/s)
    };
}

function step(s, ctl, dt) {
    const V = Math.hypot(s.u, s.v, s.w);
    const Vs = Math.max(V, 15);                         // pre-determined stall speed
    const alpha = V > 1 ? Math.atan2(s.w, s.u) : 0;     // angle of attack
    const beta = V > 1 ? Math.asin(s.v / V) : 0;        // angle of sideslip
    const rho = 1.225 * Math.exp(-s.h / 8500);          // air density
    const Q = 0.5 * rho * V * V;                        // dynamic pressure
    const ph = s.p * AC.b / (2 * Vs);
    const qh = s.q * AC.c / (2 * Vs);
    const rh = s.r * AC.b / (2 * Vs);
    const de = 0.4 * ctl.pitch;
    const da = 0.3 * ctl.roll;
    const dr = 0.3 * ctl.yaw;

    // Aerodynamics coefficients
    const stalled = Math.abs(alpha) > 0.28; // ~ approx 16 deg
    const CL = (stalled ? Math.sin(2 * alpha) : 0.31 + 5.14 * alpha) + 3.9 * qh + 0.43 * de;
    const CD = 0.031 + 0.054 * CL * CL + (stalled ? 2 * Math.sin(alpha) ** 2 : 0);
    const CY = -0.31 * beta - 0.187 * dr;
    const Cl = -0.089 * beta - 0.47 * ph + 0.096 * rh + 0.178 * da - 0.0147 * dr;
    const Cm = 0.05 - 0.89 * alpha - 12.4 * qh + 1.28 * de;
    const Cn = 0.065 * beta - 0.03 * ph - 0.099 * rh - 0.0053 * da + 0.0657 * dr;

    // Forces and moments in body axes
    const thrust = ctl.throttle * Math.min(2600, 96000 / Vs) * (rho / 1.225);
    const X = thrust + Q * AC.S * (CL * Math.sin(alpha) - CD * Math.cos(alpha));
    const Y = Q * AC.S * CY;
    const Z = -Q * AC.S * (CL * Math.cos(alpha) + CD * Math.sin(alpha));
    const L = Q * AC.S * AC.b * Cl;
    const M = Q * AC.S * AC.c * Cm;
    const N = Q * AC.S * AC.b * Cn;

    const sf = Math.sin(s.phi), cf = Math.cos(s.phi);
    const st = Math.sin(s.theta), ct = Math.cos(s.theta);
    const sp = Math.sin(s.psi), cp = Math.cos(s.psi);

    // Newton's and Euler's equations
    const du = s.r * s.v - s.q * s.w - G * st + X / AC.m;
    const dv = s.p * s.w - s.r * s.u + G * ct * sf + Y / AC.m;
    const dw = s.q * s.u - s.p * s.v + G * ct * cf + Z / AC.m;
    const dp = (L + (AC.Iy - AC.Iz) * s.q * s.r) / AC.Ix;
    const dq = (M + (AC.Iz - AC.Ix) * s.p * s.r) / AC.Iy;
    const dr_ = (N + (AC.Ix - AC.Iy) * s.p * s.q) / AC.Iz;

    // Attitude rates
    const dphi = s.p + (s.q * sf + s.r * cf) * Math.tan(s.theta);
    const dtheta = s.q * cf - s.r * sf;
    const dpsi = (s.q * sf + s.r * cf) / ct;

    // Euler integration with a small time step.
    // Velocity is updated first, so the new value moves the aircraft (needed for take-off).
    s.u += du * dt; s.v += dv * dt; s.w += dw * dt;

    // Velocity in North / East / Up
    const vn = s.u * ct * cp + s.v * (sf * st * cp - cf * sp) + s.w * (cf * st * cp + sf * sp);
    const ve = s.u * ct * sp + s.v * (sf * st * sp + cf * cp) + s.w * (cf * st * sp - sf * cp);
    const vup = s.u * st - s.v * sf * ct - s.w * cf * ct;

    s.p += dp * dt; s.q += dq * dt; s.r += dr_ * dt;
    s.phi += dphi * dt;
    s.theta = clamp(s.theta + dtheta * dt, -1.48, 1.48); // Euler angles break at 90 deg
    s.psi = (s.psi + dpsi * dt + 2 * Math.PI) % (2 * Math.PI);
    s.north += vn * dt; s.east += ve * dt; s.h += vup * dt;

    // Very simple ground: flat, wings level, no sideways sliding
    const ground = s.ground || 0;
    if (s.h <= ground) {
        s.h = ground; s.phi = 0; s.p = 0; s.v = 0;
        if (s.theta <= 0) { s.theta = 0; s.q = Math.max(s.q, 0); }
        s.w = s.u * Math.tan(s.theta);                 // no vertical speed
        s.r = ctl.yaw * 0.3 * clamp(s.u / 8, 0, 1);    // nose-wheel steering
        s.u = Math.max(0, s.u - (ctl.brake ? 4 : 0.3) * dt);
    }
}

if (typeof module !== 'undefined') module.exports = { newState, step };