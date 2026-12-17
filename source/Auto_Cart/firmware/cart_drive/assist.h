// Push assist ("hand-rolling help") for one wheel, from that wheel's encoder only.
// Pure C++ with no Arduino calls, so tools/assist_sim/ can compile and test the same code on a PC.
//
// What it does, per wheel, every control tick:
//   * Standing still (|v| below V_ON): no help at all. A person has to push to start; nothing can start the cart.
//   * Rolling: help = friction feed-forward in the direction of motion
//                    + GAIN x (measured acceleration)      push harder -> more help, slow down -> braking help
//                    - DAMP x (speed), only taking back the feed-forward, so a cart that is let go coasts to a stop
//     clamped to +-cap PWM, and never more than SLEW PWM per second of change.
//   * Guard: speed above V_MAX, or acceleration above what a person can produce (A_MAX: a lifted wheel, or the
//     help feeding on itself), trips the wheel: it brakes against the direction it was moving, never past zero,
//     then gives no help at all for LOCKOUT seconds.
// Units: speed in encoder counts/s, acceleration in counts/s^2, output in PWM (-255..255, sign = direction).
// 1 m/s = 28875 counts/s (wheel radius 0.0762 m, 13824 counts per turn).
#pragma once
#include <math.h>

struct AssistParams {
  float ff = 0;            // PWM: friction feed-forward (set per wheel after a calibration; 0 = none)
  float gain = 0.0002f;    // PWM per count/s^2   (1 m/s^2 push -> about 6 PWM of help). Kept low: the help makes
                           // the wheel accelerate more, which asks for more help. With a strong motor and the empty
                           // cart, 0.0007 ran away in tools/assist_sim; 0.0002 keeps that loop under half.
  float damp = 0.0002f;    // PWM per count/s     (1 m/s -> about 6 PWM). Only takes back the feed-forward (ff, kv):
                           // it never adds drag of its own, so with ff = kv = 0 there is no damping either.
  float cap = 50;          // PWM: most help or braking the assist ever gives
  float vOn = 1444;        // counts/s (0.05 m/s): slower than this = standing, no help
  float vMax = 28875;      // counts/s (1.0 m/s): faster trips the guard
  float aMax = 86600;      // counts/s^2 (3 m/s^2): more than a person pushes, trips the guard
  float aDead = 4300;      // counts/s^2 (0.15 m/s^2): smaller accelerations give no help/braking help (noise)
  float aPush = 1000;      // counts/s^2 (0.035 m/s^2): speeding up more than this = someone pushes (feed-forward on).
                           // Lower than aDead: 80 N on the fully loaded cart is only ~0.2 m/s^2 before friction.
  float tauV = 0.04f;      // s: speed filter
  float tauA = 0.06f;      // s: acceleration filter
  float slew = 1500;       // PWM per second: fastest change of the help
  float guardBrake = 0.004f; // PWM per count/s while the guard brakes (capped at cap)
  float brakeMax = 0.002f; // PWM per count/s: braking help never stronger than this x speed (so it cannot reverse a wheel)
  float kv = 0;            // PWM per count/s: back-EMF feed-forward (cancels motor drag; 0 until measured)
  float ffHold = 3.0f;     // s: feed-forward (ff, kv) stays on this long after the last push...
  float ffFade = 2.0f;     // s: ...then fades out over this long. So even a feed-forward set too high cannot keep
                           // a cart that nobody pushes rolling: it is back to plain coasting within ffHold+ffFade.
  float lockout = 1.0f;    // s: no help after the guard tripped
};

struct AssistWheel {
  float vf = 0, vfPrev = 0, af = 0;   // filtered speed, previous, filtered acceleration
  float out = 0;                      // last output, PWM
  signed char guardDir = 0;           // !=0: guard braking against this direction
  float lockLeft = 0;                 // s of lockout left
  float ffScale = 0;                  // 0..1: how much of the feed-forward is on
  float sincePush = 0;                // s since the last push (acceleration in the direction of motion)
  bool started = false;
  unsigned char trips = 0;            // guard trips (for the status line), wraps
};

inline float assist_clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// One tick. v: speed measured over the last tick (counts/s), dt: tick length (s).
// allow: false = give no help (dead-man released, wrong state...); the filters still run.
// Returns the PWM to apply (the caller applies 0 in dry-run).
inline float assist_step(AssistWheel &w, const AssistParams &p, float v, float dt, bool allow) {
  if (dt <= 0) return w.out;
  if (!w.started) { w.vf = w.vfPrev = v; w.af = 0; w.started = true; }
  w.vf += (v - w.vf) * dt / (p.tauV + dt);
  float a = (w.vf - w.vfPrev) / dt;
  w.vfPrev = w.vf;
  w.af += (a - w.af) * dt / (p.tauA + dt);

  float speed = fabsf(w.vf);
  float dir = w.vf > 0 ? 1.0f : -1.0f;
  float target = 0;

  if (w.lockLeft > 0) w.lockLeft -= dt;

  // Only speeding up counts: a hard slow-down is something stopping the cart, not a runaway.
  if (w.guardDir == 0 && (speed > p.vMax || w.af * dir > p.aMax) && speed >= p.vOn) {
    w.guardDir = (signed char)dir;                    // trip: brake against the current motion
    w.trips++;
  }
  if (w.guardDir != 0) {
    if (w.vf * w.guardDir <= p.vOn || v * w.guardDir <= p.vOn) {                 // stopped, or now moving the other way: done braking
      w.guardDir = 0;
      w.lockLeft = p.lockout;
      target = 0;
      w.out = 0;                                      // brake released at once, no slew
      return 0;
    }
    target = -w.guardDir * assist_clamp(p.guardBrake * (fminf(speed, fabsf(v)) - p.vOn), 0, p.cap);
    w.out = target;                                   // braking goes straight out, no slew limit
    return w.out;
  }

  // The raw reading (not the filtered one) decides "still rolling the same way": the filter lags ~40 ms.
  bool rolling = speed >= p.vOn && v * dir >= p.vOn;
  if (allow && w.lockLeft <= 0 && rolling) {
    float acc = fabsf(w.af) < p.aDead ? 0 : w.af;
    // Feed-forward only while someone is pushing: a push (speeding up) turns it on; slowing down harder than the
    // dead band (someone holding the cart back) cuts it at once; nothing for ffHold s fades it out.
    if (w.af * dir > p.aPush) { w.ffScale = 1; w.sincePush = 0; }
    else if (acc * dir < 0) { w.ffScale = 0; w.sincePush = p.ffHold + p.ffFade; }
    else {
      w.sincePush += dt;
      if (w.sincePush > p.ffHold) w.ffScale = assist_clamp(w.ffScale - dt / p.ffFade, 0, 1);
    }
    // Feed-forward (friction, back-EMF) minus damping, never below zero: a let-go cart is helped less and less
    // as it slows, and the damping never becomes a brake of its own.
    float ffwd = (p.ff + p.kv * speed - p.damp * speed) * w.ffScale;
    if (ffwd < 0) ffwd = 0;
    target = dir * ffwd + p.gain * acc;
    // Braking help (against the motion) shrinks with speed, like the e-stop brake: it cannot reverse a wheel.
    float brakeLim = p.brakeMax * (fminf(speed, fabsf(v)) - p.vOn);   // raw speed too: the filter lags a hard stop
    if (brakeLim < 0) brakeLim = 0;
    if (target * dir < -brakeLim) target = -dir * brakeLim;
    target = assist_clamp(target, -p.cap, p.cap);
  }

  float step = p.slew * dt;
  if (target > w.out + step) w.out += step;
  else if (target < w.out - step) w.out -= step;
  else w.out = target;
  if (!rolling || !allow || w.lockLeft > 0) { w.out = 0; w.ffScale = 0; }   // standing, dead-man released, locked out: off at once
  return w.out;
}

inline void assist_reset(AssistWheel &w) { w = AssistWheel(); }
