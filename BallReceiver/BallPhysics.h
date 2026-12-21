#pragma once

#include <math.h>
#include <stdint.h>

namespace discs {

constexpr int kSize = 4;
constexpr int kSpawnMargin = 4;
constexpr uint32_t kTickMs = 4;
constexpr int kInitialFallMs = 36;
// ESP32-C3 has no hardware FPU. Keep the repeated contact passes in integers.
constexpr int kPixel = 4096;   // position units per LED pitch
constexpr int kSpeed = 256;    // velocity units per pixel/second
constexpr int kDiameter = kSize * kPixel;
constexpr int kDiameterSq = kDiameter * kDiameter;
constexpr int kHz = 1000 / kTickMs;

struct Ball {
  int x, y;  // top left of sprite; centre differences are identical
  int vx, vy;
  uint32_t color;
  bool initialFall;
  uint16_t fallTicks = 0;

  float left() const { return float(x) / kPixel; }
  float top() const { return float(y) / kPixel; }
};

inline int magnitude(int n) { return n < 0 ? -n : n; }

// Only square small differences. More distant pairs cannot touch.
inline bool touching(int dx, int dy) {
  return magnitude(dx) <= kDiameter && magnitude(dy) <= kDiameter &&
         dx * dx + dy * dy <= kDiameterSq;
}

template<int Width, int Height>
class Field {
  static_assert(Width % kSize == 0 && Height % kSize == 0, "Incomplete packing grid");
  static constexpr int cols = Width / kSize, rows = Height / kSize;
  static constexpr int right = (Width - kSize) * kPixel;
  static constexpr int bottom = (Height - kSize) * kPixel;

 public:
  static constexpr int capacity = cols * rows;
  Ball balls[capacity] = {};
  int count = 0;
  bool settled = true;

  void wake() {
    quietTicks = 0;
    settled = false;
  }

  void stop() {
    for (int i = 0; i < count; ++i) {
      balls[i].vx = balls[i].vy = 0;
      balls[i].initialFall = false;
    }
    settled = true;
  }

  // The margin applies to the whole sprite, only on entry.
  static bool central(int x) {
    return x >= kSpawnMargin && x + kSize <= Width - kSpawnMargin;
  }

  bool fitsAtTop(int x) const {
    if (x < 0 || x + kSize > Width) return false;
    for (int i = 0; i < count; ++i) {
      const int dx = x * kPixel - balls[i].x, dy = balls[i].y;
      if (magnitude(dx) < kDiameter && dy < kDiameter &&
          dx * dx + dy * dy < kDiameterSq) return false;
    }
    return true;
  }

  int freeEntry(uint32_t random) const {
    int options[Width - kSize + 1];
    for (int pass = 0; pass < 2; ++pass) {
      int n = 0;
      for (int x = 0; x <= Width - kSize; ++x) {
        if (central(x) == (pass == 0) && fitsAtTop(x)) options[n++] = x;
      }
      if (n) return options[random % n];
    }
    return -1;
  }

  bool spawn(uint32_t color, uint32_t random, bool slowFall) {
    if (count >= capacity) return false;
    int x = freeEntry(random);
    if (x < 0) x = makeRoom(random);
    if (x < 0) return false;
    balls[count++] = {x * kPixel, 0, 0, 0, color, slowFall};
    wake();
    return true;
  }

  // Tilt is already filtered and includes the short impulse from a shake.
  void step(float gx, float gy, int msPerPixel) {
    if (settled || !count) return;
    constexpr float acceleration = 172.0f * kSpeed / kHz;
    const int ax = lroundf(gx * acceleration), ay = lroundf(gy * acceleration);
    const int limit = 1000 * kSpeed / msPerPixel;
    int oldX[capacity], oldY[capacity];
    for (int i = 0; i < count; ++i) {
      Ball& p = balls[i];
      oldX[i] = p.x;
      oldY[i] = p.y;
      if (p.initialFall) {
        p.vx = 0;
        p.vy = 1000 * kSpeed / kInitialFallMs;
      } else {
        // Drag coefficient 1.15/s at 4 ms per tick, then the tilt speed cap.
        p.vx = (p.vx + ax) * 9954 / 10000;
        p.vy = (p.vy + ay) * 9954 / 10000;
        const int speedSq = p.vx * p.vx + p.vy * p.vy;
        if (speedSq > limit * limit) {
          const int speed = int(sqrtf(float(speedSq)));
          p.vx = p.vx * limit / speed;
          p.vy = p.vy * limit / speed;
        }
      }
      p.x += displacement(p.vx);
      // Enter at y=0. Derive the first fall from elapsed ticks so rounding
      // cannot accumulate or delay contact with the floor by one tick.
      if (p.initialFall) {
        p.y = ++p.fallTicks * kPixel * kTickMs / kInitialFallMs;
      } else {
        p.y += displacement(p.vy);
      }
    }

    // Propagate impulses through a pile, alternating traversal to avoid a
    // permanent bias towards the most recently inserted disc.
    for (int pass = 0; pass < 16; ++pass) {
      bool changed = false;
      for (int i = 0; i < count; ++i) walls(balls[i]);
      for (int i = 0; i < count; ++i) {
        const int a = (pass & 1) ? count - 1 - i : i;
        for (int j = i + 1; j < count; ++j) {
          const int b = (pass & 1) ? count - 1 - j : j;
          changed |= contact(balls[a], balls[b]);
        }
      }
      if (!changed) break;
    }
    bool quiet = true;
    for (int i = 0; i < count; ++i) {
      Ball& p = balls[i];
      walls(p);
      if ((!p.y && ay < 0) || (p.y == bottom && ay > 0)) p.vx = brake(p.vx);
      if ((!p.x && ax < 0) || (p.x == right && ax > 0)) p.vy = brake(p.vy);
      if (magnitude(p.x - oldX[i]) > 2 || magnitude(p.y - oldY[i]) > 2) quiet = false;
    }
    quietTicks = quiet ? quietTicks + 1 : 0;
    if (quietTicks >= 80 / kTickMs) stop();
  }

 private:
  unsigned quietTicks = 0;

  static int displacement(int v) {
    return (v * (kPixel / kSpeed) + (v < 0 ? -kHz / 2 : kHz / 2)) / kHz;
  }

  // Rolling resistance at a supporting wall, 3.6/s plus 10 px/s².
  static int brake(int v) {
    const int speed = magnitude(v) * 986 / 1000 - 10 * kSpeed / kHz;
    return speed <= 0 ? 0 : (v < 0 ? -speed : speed);
  }

  static void wall(int& pos, int& velocity, int end) {
    if (pos <= 0) {
      pos = 0;
      if (velocity < 0) velocity = 0;
    } else if (pos >= end) {
      pos = end;
      if (velocity > 0) velocity = 0;
    }
  }

  static void walls(Ball& p) {
    wall(p.x, p.vx, right);
    wall(p.y, p.vy, bottom);
    if (p.y == bottom) p.initialFall = false;
  }

  static bool contact(Ball& a, Ball& b) {
    const int dx = b.x - a.x, dy = b.y - a.y;
    if (!touching(dx, dy)) return false;
    // Break the unstable, exactly centred landing once, never at rest.
    if (dx == 0 && (a.initialFall != b.initialFall)) {
      Ball& falling = a.initialFall ? a : b;
      if (falling.y < (a.initialFall ? b.y : a.y)) {
        falling.vx = falling.x < right / 2 ? kSpeed : -kSpeed;
      }
    }
    a.initialFall = b.initialFall = false;
    const int d = !dx ? magnitude(dy) : !dy ? magnitude(dx) : int(sqrtf(float(dx * dx + dy * dy)));
    if (!d) return false;  // spawns and bounded steps keep centres distinct
    const int nx = dx * kDiameter / d, ny = dy * kDiameter / d;
    const int shift = (kDiameter - d + 1) / 2;
    if (shift) {
      const int sx = nx * shift / kDiameter, sy = ny * shift / kDiameter;
      a.x -= sx; a.y -= sy;
      b.x += sx; b.y += sy;
    }
    // Equal masses, zero restitution. Preserve tangential motion.
    const int impulse = ((a.vx - b.vx) * nx + (a.vy - b.vy) * ny) / (2 * kDiameter);
    if (impulse > 0) {
      const int ix = nx * impulse / kDiameter, iy = ny * impulse / kDiameter;
      a.vx -= ix; a.vy -= iy;
      b.vx += ix; b.vy += iy;
    }
    return shift > 1 || impulse > 1;
  }

  // Only for a completely blocked entrance. Diagonal neighbours can round
  // to the same slot, so reserve a distinct nearest grid slot for each ball.
  int makeRoom(uint32_t random) {
    int owner[capacity];
    for (int& cell : owner) cell = -1;
    for (int i = 0; i < count; ++i) {
      Ball& p = balls[i];
      int best = -1, distance = 0;
      for (int cell = 0; cell < capacity; ++cell) {
        if (owner[cell] >= 0) continue;
        const int dx = (p.x - cell % cols * kDiameter) / (kPixel / 16);
        const int dy = (p.y - cell / cols * kDiameter) / (kPixel / 16);
        const int d = dx * dx + dy * dy;
        if (best < 0 || d < distance) {
          distance = d;
          best = cell;
        }
      }
      owner[best] = i;
      p = {best % cols * kDiameter, best / cols * kDiameter, 0, 0, p.color, false};
    }
    // Prefer a central column with space, moving as few balls as possible.
    for (int pass = 0; pass < 2; ++pass) {
      for (int row = 0; row < rows; ++row) {
        int choices[cols], n = 0;
        for (int col = 0; col < cols; ++col) {
          if (central(col * kSize) == (pass == 0) && owner[row * cols + col] < 0)
            choices[n++] = col;
        }
        if (!n) continue;
        const int col = choices[random % n];
        for (int r = row; r > 0; --r) balls[owner[(r - 1) * cols + col]].y += kDiameter;
        return col * kSize;
      }
    }
    return -1;  // unreachable: spawn reserves capacity before packing
  }
};

}  // namespace discs
