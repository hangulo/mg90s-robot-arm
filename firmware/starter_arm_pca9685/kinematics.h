/*
  The arm's geometry, in millimetres and degrees.

  Three questions that every robot arm's software answers:
    handAt()    "If my joints are bent like this, where is my hand?"   (forward kinematics)
    reach()     "My hand should go there. How do I bend my joints?"    (inverse kinematics)
    clearance() "Would that pose hit my own base or the desk?"         (self-collision check)

  Position: x is toward your right when you face the arm, y is toward you,
  z is up from the desk. The middle of the base is x = 0, y = 0.

  The sizes come from the 3D design. If you change a printed length, change it here too.
*/
#pragma once
#include <math.h>

enum { TURN, SHOULDER, ELBOW, CLAW, JOINTS };

struct Vec { float x, y, z; };

const float SHOULDER_Z = 81.4;     // the shoulder joint, above the desk
const float UPPER_ARM = 60;        // shoulder to elbow
const float FOREARM = 82;          // elbow to the middle of the claw's grip
const float GRIP_DROP = 4.45;      // the claw's grip sits this far below the forearm's middle line
const float SIDE_STEP = 12.25;     // the hand runs this far to the side of the turning axis

static inline float rad(float d) { return d * 0.0174533f; }
static inline float deg(float r) { return r * 57.29578f; }

// A point on the arm: f along it, s to its side, u up.
static inline Vec armPoint(const float* q, bool forearm, float f, float s, float u) {
  const float a = rad(q[SHOULDER]);
  float r, h;
  if (forearm) {
    const float b = rad(q[SHOULDER] + q[ELBOW]);
    r = UPPER_ARM * cosf(a) + f * cosf(b) - u * sinf(b);
    h = UPPER_ARM * sinf(a) + f * sinf(b) + u * cosf(b);
  } else {
    r = f * cosf(a) - u * sinf(a);
    h = f * sinf(a) + u * cosf(a);
  }
  const float t = rad(q[TURN]);
  return { r * sinf(t) + s * cosf(t), r * cosf(t) - s * sinf(t), SHOULDER_Z + h };
}

static inline Vec handAt(const float* q) {
  return armPoint(q, true, FOREARM, SIDE_STEP, -GRIP_DROP);
}

// The same, seen from the side: r is how far out along the arm, z is the height above the desk.
static inline void handFromSide(const float* q, float& r, float& z) {
  const float a = rad(q[SHOULDER]), b = rad(q[SHOULDER] + q[ELBOW]);
  r = UPPER_ARM * cosf(a) + FOREARM * cosf(b) + GRIP_DROP * sinf(b);
  z = SHOULDER_Z + UPPER_ARM * sinf(a) + FOREARM * sinf(b) - GRIP_DROP * cosf(b);
}

// Finds the shoulder and elbow angles for a hand at r, z. Returns false if it's out of reach.
static inline bool bend(float r, float z, float& shoulder, float& elbow) {
  const float h = z - SHOULDER_Z;                     // how far above the shoulder
  // Upper arm, forearm and the line from shoulder to hand make a triangle. Solve it.
  const float lower = sqrtf(FOREARM * FOREARM + GRIP_DROP * GRIP_DROP);
  const float c = (r * r + h * h - UPPER_ARM * UPPER_ARM - lower * lower) / (2 * UPPER_ARM * lower);
  if (c > 1 || c < -1) return false;
  const float angle = -acosf(c);                      // minus: elbow up, forearm hanging down
  shoulder = deg(atan2f(h, r) - atan2f(lower * sinf(angle), UPPER_ARM + lower * cosf(angle)));
  elbow = deg(angle + atan2f(GRIP_DROP, FOREARM));
  return true;
}

// Writes the turn, shoulder and elbow angles that put the hand at p. Returns false if it's out of reach.
static inline bool reach(Vec p, float out[3]) {
  const float flat2 = p.x * p.x + p.y * p.y - SIDE_STEP * SIDE_STEP;
  if (flat2 < 1) return false;
  const float r = sqrtf(flat2);                       // how far out along the arm
  out[TURN] = deg(atan2f(p.x, p.y) - atan2f(SIDE_STEP, r));
  return bend(r, p.z, out[SHOULDER], out[ELBOW]);
}

// ---------- Will it hit something? ----------
// The arm is wrapped in balls. Each ball: f, s, u, radius.

const float UPPER_BALLS[][4] = {
  {27.8f, 17.4f, -0.6f, 13.5f},
  {66.1f, 18.5f, -0.9f, 12.4f},
  {47.8f, 19.1f, -7.8f, 12.1f},
  {60.4f, 33.2f, 0.1f, 10.7f},
  {1.0f, 17.2f, 0.0f, 11.5f},
  {61.4f, 16.9f, 5.3f, 12.7f},
  {12.7f, 17.2f, 0.2f, 12.8f},
  {41.0f, 19.2f, 4.5f, 11.9f},
  {49.4f, 33.8f, 0.0f, 10.6f}
};
const float FOREARM_BALLS[][4] = {
  {53.3f, 16.2f, 1.5f, 7.0f},
  {8.3f, 6.9f, 0.1f, 11.5f},
  {55.9f, 15.6f, 9.0f, 8.8f},
  {45.8f, -12.0f, 0.1f, 14.2f},
  {46.9f, 15.6f, -8.3f, 9.8f},
  {33.4f, 4.4f, 0.1f, 13.9f},
  {84.6f, 12.4f, -5.0f, 11.7f},
  {72.4f, 9.8f, -3.8f, 12.3f},
  {84.3f, 13.1f, 8.3f, 12.1f},
  {43.0f, 15.7f, 5.2f, 9.7f},
  {74.9f, 16.0f, 21.6f, 11.9f},
  {60.4f, 15.3f, -3.0f, 8.7f},
  {70.8f, 6.8f, 13.0f, 11.4f},
  {0.3f, 6.8f, 0.0f, 11.2f},
  {78.8f, 9.5f, 21.1f, 12.4f},
  {51.6f, 3.8f, -7.9f, 12.4f},
  {19.3f, 7.2f, -0.2f, 12.6f},
  {53.0f, 3.1f, 4.9f, 11.9f},
  {63.1f, 16.9f, 14.8f, 10.3f},
  {69.1f, 16.4f, 3.1f, 10.5f}
};
// Corners that could touch the desk: f, u.
const float DESK_POINTS[][2] = { {92, -8.5}, {64, -10.5}, {26, -10.5}, {-10, 0}, {0, -10}, {92, 40} };

// The base is a cone: 64 mm in radius up to 3 mm high, then narrowing to 28 mm at 48 mm.
static inline float baseGap(Vec p, float radius) {
  const float out = sqrtf(p.x * p.x + p.y * p.y);
  const float slope = sqrtf(36.0f * 36.0f + 45.0f * 45.0f);
  const float side = ((out - 64) * 45 + (p.z - 3) * 36) / slope;   // distance from the sloping side
  return fmaxf(fmaxf(side, out - 64), p.z - 48) - radius;
}

// The smallest gap to the desk in this pose, in mm. Below 0 it would touch.
static inline float deskGap(const float* q) {
  float gap = 1000;
  for (auto& b : UPPER_BALLS) gap = fminf(gap, armPoint(q, false, b[0], b[1], b[2]).z - b[3]);
  for (auto& d : DESK_POINTS) gap = fminf(gap, armPoint(q, true, d[0], SIDE_STEP, d[1]).z);
  return gap;
}

// The smallest gap to the base or the desk, in mm. It errs on the careful side.
static inline float clearance(const float* q) {
  float gap = deskGap(q);
  for (auto& b : FOREARM_BALLS) gap = fminf(gap, baseGap(armPoint(q, true, b[0], b[1], b[2]), b[3]));
  return gap;
}
