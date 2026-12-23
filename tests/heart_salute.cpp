// c++ -std=c++17 tests/heart_salute.cpp -o heart_salute
#include <assert.h>
#include "../BallReceiver/HeartSalute.h"

struct Motion {
  salute::TossDetector detector;
  uint32_t now = 0;
  int events = 0;

  void hold(float load, int ms) {
    for (int i = 0; i < ms; i += 10) {
      if (detector.sample(now, load * load)) ++events;
      now += 10;
    }
  }

  void swing() {
    hold(0.73f, 130);  // Accelerate down.
    hold(1.0f, 40);
    hold(1.34f, 220);  // Reverse at the bottom, lift.
    hold(0.77f, 110);  // Brake at the top.
    hold(1.0f, 140);
  }
};

void testSwings() {
  Motion motion;
  motion.now = UINT32_MAX - 830;  // Wrap during the second swing.
  for (int i = 1; i <= 3; ++i) {
    motion.swing();
    assert(motion.events == i && motion.detector.count == i);
  }
  motion.hold(1, 1500);
  assert(motion.detector.count == 0);
  motion.swing();
  assert(motion.detector.count == 1);
  motion.now += 1000;  // No samples for one second.
  motion.swing();
  assert(motion.detector.count == 1);

  // Continuous smooth oscillation: the brake and next down phase blend.
  Motion continuous;
  for (int i = 0; i < 180; ++i) {
    continuous.hold(1 - 0.29f * cosf(i * 6.2831853f / 60), 10);
  }
  assert(continuous.events == 3 && continuous.detector.count == 3);

  Motion noise;
  for (int i = 0; i < 200; ++i) {
    const float x = sinf(i * 0.07f), y = cosf(i * 0.07f);
    assert(!noise.detector.sample(noise.now, x*x + y*y));
    noise.now += 10;
  }
  noise.hold(1.5f, 200);  // No preceding down phase.
  noise.hold(0.55f, 20);  // Short drop.
  noise.hold(1.4f, 200);
  noise.hold(0.6f, 30);   // Impact.
  noise.hold(1.5f, 30);
  noise.hold(0.75f, 100);
  noise.hold(1.0f, 700);  // Too long between halves.
  noise.hold(1.4f, 100);
  noise.hold(0.7f, 100);
  noise.now += 100;       // Sensor gap during a swing.
  noise.hold(1.4f, 120);
  assert(noise.events == 0 && noise.detector.count == 0);
}

void testHeart() {
  constexpr char expected[16][17] = {
    "................",
    "....##....##....",
    "...####..####...",
    "..#####..#####..",
    ".##############.",
    ".##############.",
    ".##############.",
    ".##############.",
    "..############..",
    "..############..",
    "...##########...",
    "....########....",
    ".....######.....",
    "......####......",
    ".......##.......",
    "................",
  };
  auto checkFrame = [&](float bloom, float squeeze) {
    float frame[16][16] = {};
    salute::drawHeart<16, 16>(bloom, squeeze, [&](int x, int y, float weight) {
      assert(x >= 0 && x < 16 && y >= 0 && y < 16);
      assert(weight >= 0 && weight <= 1);
      frame[y][x] = weight;
    });
    for (int y = 0; y < 16; ++y) {
      for (int x = 0; x < 16; ++x) {
        const float w = frame[y][x];
        assert(w == frame[y][15 - x]);
        if (x == 0 || x == 15 || y == 0 || y == 15) assert(w == 0);
        const bool center = (x == 7 || x == 8) && (y == 7 || y == 8);
        if (center) assert(w == 1);
        if (bloom == 0 && !center) assert(w < 0.001f);
        if (bloom == 1 && squeeze == 0) assert(w == (expected[y][x] == '#'));
      }
    }
  };
  for (int i = 0; i <= 100; ++i) {
    const float t = salute::smooth(i / 100.0f);
    checkFrame(t, 0);
    checkFrame(1, 0.13f * t);
    checkFrame(1, 0.23f * t);
  }
}

template<int H>
void testSalute(uint32_t color) {
  const unsigned brightness = (color >> 16) + (color & 255);
  salute::Firework<16, H> effect;
  bool heart[H][16] = {};
  salute::drawHeart<16, H>(1, 0, [&](int x, int y, float weight) {
    heart[y][x] = weight != 0;
  });
  auto lit = [&](int x, int y) { return heart[y][x]; };
  effect.capture(lit);
  bool left = false, right = false, redAccent = false, blueAccent = false;
  for (uint32_t t = 0; t <= salute::kDurationMs; t += 20) {
    unsigned pixels[H][16] = {};
    int total = 0;
    effect.draw(t, color, [&](int x, int y, uint32_t rgb) {
      assert(x >= 0 && x < 16 && y >= 0 && y < H);
      const unsigned r = rgb >> 16, b = rgb & 255;
      assert(!(rgb & 0xFF00) && r + b <= brightness);
      if (!(color & 255)) assert(!b);
      if (!(color >> 16)) assert(!r);
      if (r + b >= 3 * brightness / 8) {
        redAccent |= r > b;
        blueAccent |= b > 3*r;
      }
      if (t > 500 && y < 2) {
        left |= x < 5;
        right |= x >= 11;
      }
      pixels[y][x] = rgb;
      ++total;
    });
    if (!t) {
      for (int y = 0; y < H; ++y) {
        for (int x = 0; x < 16; ++x) assert(pixels[y][x] == (lit(x, y) ? color : 0));
      }
    }
    if (t == salute::kCompressMs + 10) {
      for (int y = 0; y < H/2; ++y) for (unsigned c : pixels[y]) assert(c == 0);
    }
    if (t < 2300) assert(total);
    if (t == salute::kDurationMs) assert(!total);
  }
  assert(left && right);
  if ((color >> 16) && (color & 255)) assert(redAccent && blueAccent);
}

int main() {
  testSwings();
  testHeart();
  testSalute<16>(8u << 16);
  testSalute<16>(8);
  testSalute<16>((2u << 16) | 6);
  testSalute<24>((2u << 16) | 6);
  testSalute<16>(32u << 16);
  testSalute<16>(32);
  testSalute<16>((10u << 16) | 22);
  testSalute<24>((10u << 16) | 22);
  return 0;
}
