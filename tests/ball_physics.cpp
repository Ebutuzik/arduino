// Run with a host C++ compiler, e.g. c++ -std=c++17 tests/ball_physics.cpp -o physics
#include <assert.h>
#include "../BallReceiver/BallPhysics.h"

using namespace discs;

template<int H>
void validate(const Field<16, H>& field) {
  for (int i = 0; i < field.count; ++i) {
    const Ball& p = field.balls[i];
    assert(p.x >= 0 && p.x <= 12 * kPixel && p.y >= 0 && p.y <= (H - 4) * kPixel);
    for (int j = 0; j < i; ++j) {
      const float dx = p.left() - field.balls[j].left();
      const float dy = p.top() - field.balls[j].top();
      // Allow subpixel residuals during a large simultaneous impact.
      assert(dx * dx + dy * dy > 3.95f * 3.95f);
    }
  }
}

template<int H>
void testField() {
  using Board = Field<16, H>;
  constexpr int floorY = (H - 4) * kPixel;
  Board field;
  assert(!field.fitsAtTop(-1) && !field.fitsAtTop(13));
  for (unsigned r = 0; r < 100; ++r) assert(field.freeEntry(r) == int(4 + r % 5));
  assert(field.spawn(1, 0, true));
  assert(field.balls[0].x == 4 * kPixel);
  for (unsigned r = 0; r < 20; ++r) assert(field.freeEntry(r) == 8);
  assert(field.spawn(2, 0, true));
  assert(field.freeEntry(0) == 0 && field.freeEntry(1) == 12);
  assert(field.spawn(3, 0, false) && field.freeEntry(0) == 12);
  assert(field.spawn(4, 0, false) && field.freeEntry(0) == -1);
  assert(field.spawn(5, 0, false));
  assert(field.balls[4].x == 4 * kPixel && field.balls[4].y == 0);
  validate(field);

  // When both central columns are full, packing must use a side column.
  field.count = 0;
  for (int i = 0; i < H / 4; ++i) {
    for (int x = 0; x <= 12; x += 4) {
      if (i && (x == 0 || x == 12)) continue;
      field.balls[field.count++] = {x * kPixel, i * kDiameter, 0, 0, 2, false};
    }
  }
  assert(field.spawn(1, 1, false));
  assert(field.balls[field.count - 1].x == 12 * kPixel);
  validate(field);

  // A diagonal can share bounding boxes, but never solid discs.
  field.count = 1;
  field.balls[0] = {5 * kPixel, 3 * kPixel, 0, 0, 1, false};
  assert(field.fitsAtTop(8) && !field.fitsAtTop(7));
  assert(field.freeEntry(0) == 8);
  field.balls[0].y = 3 * kPixel + 1;
  assert(field.freeEntry(0) == 8);

  field = {};
  assert(field.spawn(1, 2, true));
  for (unsigned t = 0; t < (H - 4) * kInitialFallMs; t += kTickMs) {
    assert(field.balls[0].y < floorY);
    if (t % kInitialFallMs == 0) assert(field.balls[0].y == int(t / kInitialFallMs) * kPixel);
    field.step(0, 1, 28);
  }
  assert(field.balls[0].y == floorY && !field.balls[0].initialFall);
  for (int i = 0; i < 50; ++i) field.step(0, 1, 28);
  assert(field.settled && field.balls[0].vy == 0);
  field.wake();
  for (int i = 0; i < 45; ++i) field.step(0, -0.85f, 29);
  const int height = field.balls[0].y;
  field.step(0, 1, 28);
  assert(field.balls[0].y < height && height < floorY);
  field.stop();
  assert(field.balls[0].vx == 0 && field.balls[0].vy == 0);

  // Reproduce the preview: an upper disc pushes two free supports apart.
  field.count = 2;
  field.balls[0] = {3 * kPixel, floorY, 0, 0, 1, false};
  field.balls[1] = {9 * kPixel, floorY, 0, 0, 2, false};
  assert(field.spawn(3, 2, true));
  for (int i = 0; i < 400; ++i) {
    field.step(0, 1, 28);
    validate(field);
  }
  assert(field.balls[0].x <= 2 * kPixel && field.balls[1].x >= 10 * kPixel);
  assert(field.balls[2].y == floorY && field.settled);

  // A perfectly centered drop should not balance indefinitely on one ball.
  field.count = 1;
  field.balls[0] = {6 * kPixel, floorY, 0, 0, 1, false};
  assert(field.spawn(2, 2, true));
  for (int i = 0; i < 600; ++i) field.step(0, 1, 28);
  assert(field.balls[1].y == floorY);

  // Constrained supports form a triangular stack with height sqrt(12).
  field.count = 4;
  for (int i = 0; i < 4; ++i) field.balls[i] = {i * kDiameter, floorY, 0, 0, uint32_t(i+1), false};
  assert(field.spawn(5, 2, true));
  for (int i = 0; i < 400; ++i) field.step(0, 1, 28);
  validate(field);
  assert(field.settled && fabsf(field.balls[4].top() - (H - 4 - sqrtf(12))) < 0.01f);

  // Rapid drops with repeated changes of tilt, including a blocked top.
  unsigned rng = 43;
  for (int run = 0; run < 20; ++run) {
    field = {};
    for (int n = 0; n < Board::capacity; ++n) {
      rng = rng * 1664525u + 1013904223u;
      const int x = field.freeEntry(rng);
      assert(field.spawn(n + 1, rng, false));
      if (x >= 0) assert(field.balls[n].x == x * kPixel);
      for (int t = 0; t < 80; ++t) {
        const float angle = (n + run) * 0.39269908f;
        field.step(cosf(angle), sinf(angle), 28);
        validate(field);
      }
      for (int i = 0; i <= n; ++i) assert(field.balls[i].color == unsigned(i+1));
    }
    assert(!field.spawn(100, 0, true));
    assert(field.count == Board::capacity);
  }
}

int main() {
  testField<16>();
  testField<24>();
  return 0;
}
