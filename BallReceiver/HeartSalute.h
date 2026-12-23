#pragma once

#include <math.h>
#include <stdint.h>

namespace salute {

// Downward acceleration reduces apparent weight, then the lift increases it.
// Measure the length of the raw 3-axis vector, so tilting is not a toss.
class TossDetector {
 public:
  static constexpr uint32_t kSeriesGapMs = 1400;
  static constexpr uint32_t kRearmMs = 250;
  static constexpr uint32_t kMaxSwingMs = 600;
  static constexpr float kLightG = 0.84f;
  static constexpr float kHeavyG = 1.16f;

  uint8_t count = 0;
  uint32_t lastToss = 0;

  // Called on fresh 100 Hz samples only. Return true once per complete swing.
  bool sample(uint32_t now, float loadSq) {
    if (now - lastSample > 60 || (count && now - lastToss > kSeriesGapMs)) {
      *this = {};
    }
    lastSample = now;
    if (count && now - lastToss < kRearmMs) return false;
    if (lifting && now - downAt > kMaxSwingMs) {
      lifting = false;
      consecutive = 0;
    }
    const bool match = lifting ? loadSq >= kHeavyG * kHeavyG : loadSq <= kLightG * kLightG;
    consecutive = match ? consecutive + 1 : 0;
    if (consecutive < 3) return false;
    consecutive = 0;
    if (!lifting) {
      downAt = now;
      lifting = true;
      return false;
    }
    lifting = false;
    if (now - downAt < 60) return false;  // A short impact, not a swing.
    lastToss = now;
    ++count;
    return true;
  }

 private:
  uint32_t lastSample = 0, downAt = 0;
  uint8_t consecutive = 0;
  bool lifting = false;
};

constexpr uint32_t kPulseMs = 400;
constexpr uint32_t kCompressMs = 290;
constexpr uint32_t kDurationMs = 3320;

inline float smooth(float u) {
  if (u <= 0) return 0;
  if (u >= 1) return 1;
  return u * u * (3 - 2 * u);
}

// Fraction of one LED covered by a scaled strip of the heart.
inline float coverage(int pixel, float start, float end) {
  return fmaxf(0, fminf(pixel + 1, end) - fmaxf(pixel, start));
}

template<int Width, int Height, class Paint>
void drawHeart(float bloom, float squeeze, Paint paint) {
  // Distances from the center seam to each edge of the right half, top to bottom.
  // Use the 14x14 silhouette on the 16x16 panel, keeping one LED dark on each side.
  static constexpr uint8_t inset[] = {4, 5, 6, 7, 7, 7, 7, 6, 6, 5, 4, 3, 2, 1};
  static constexpr uint8_t full[] = {5, 6, 7, 8, 8, 8, 8, 8, 7, 7, 6, 5, 4, 3, 2, 1};
  static constexpr uint8_t inner[16] = {2, 1, 1};
  constexpr bool useInset = Width == 16 && Height == 16;
  constexpr const uint8_t* outer = useInset ? inset : full;
  constexpr int side = useInset ? 14 : 16;
  constexpr int targetWidth = useInset ? side : Width;
  constexpr int targetHeight = useInset ? side : Height;
  const float scaleX = (2 + bloom * (targetWidth - 2)) / side * (1 - 0.54f * squeeze);
  const float scaleY = (2 + bloom * (targetHeight - 2)) / side * (1 - squeeze);
  const float centerY = Height * (0.5f + 0.375f * squeeze);
  for (int y = 0; y < Height; ++y) {
    float light[Width / 2] = {};
    for (int row = 0; row < side; ++row) {
      const float top = centerY + (row - side / 2) * scaleY;
      const float height = coverage(y, top, top + scaleY);
      if (height == 0) continue;
      for (int x = 0; x < Width / 2; ++x) {
        light[x] += height * coverage(x, inner[row] * scaleX, outer[row] * scaleX);
      }
    }
    // Keep the 2x2 center lit through the handoff from the spiral.
    if (y == Height / 2 - 1 || y == Height / 2) light[0] = 1;
    for (int x = 0; x < Width / 2; ++x) {
      const float weight = bloom >= 1 && !squeeze ? roundf(light[x]) : smooth(light[x]);
      paint(Width / 2 + x, y, weight);
      paint(Width / 2 - 1 - x, y, weight);
    }
  }
}

// Capture the receiver's actual heart mask, including rectangular displays.
// The same seed gives each source LED the trajectory it had in the preview.
template<int Width, int Height>
class Firework {
  struct Spark {
    uint8_t x, y, jitter, light, wave, speed, phase;
  };
  Spark sparks[Width * Height];
  int size = 0;

 public:
  template<class IsLit>
  void capture(IsLit lit) {
    uint32_t seed = 1279;
    auto next = [&]() {
      seed = seed * 1664525u + 1013904223u;
      return uint8_t(seed >> 24);
    };
    size = 0;
    for (int y = 0; y < Height; ++y) {
      for (int x = 0; x < Width; ++x) {
        if (lit(x, y)) sparks[size++] = {uint8_t(x), uint8_t(y), next(), next(), next(), next(), next()};
      }
    }
  }

  // Write one pixel at a time. At overlaps the caller keeps the brighter spark.
  template<class Paint>
  void draw(uint32_t elapsed, uint32_t color, Paint paint) const {
    const float red = color >> 16, blue = color & 255;
    const float center = (Width - 1) * 0.5f;
    const float k = smooth(float(elapsed) / kCompressMs);
    const float t = (float(elapsed) - kCompressMs) * 0.001f;
    for (int i = 0; i < size; ++i) {
      const Spark& p = sparks[i];
      const float x = center + (p.x - center) * (1 - 0.59f * k);
      const float y = p.y * (1 - 0.58f * k) + 8.35f * (Height / 16.0f) * k;
      // Three bursts, staggered within each row so the fan breaks into points.
      const float wave = p.wave < 133 ? 0.02f : p.wave < 205 ? 0.41f : 0.80f;
      const float jitter = p.jitter / 256.0f;
      const float age = t - wave - 0.18f * p.y / (Height - 1) - 0.20f * jitter;
      if (age <= 0) {
        dot(x, y, red, blue, paint);
        continue;
      }
      const float progress = age / (0.67f + 1.09f * (p.speed / 256.0f));
      const bool bright = p.light >= 200;
      if (progress >= (bright ? 1.061f : 1.0f)) continue;
      const int lane = (7 * ((p.jitter + 2 * p.speed) & 255)) / 256 - 3;
      const float end = center + (2.42f * lane + 1.35f * (jitter - 0.5f)) * (Width / 16.0f);
      const float peak = p.light / 256.0f;
      const float energy = bright ? 1.46f : 0.12f + 0.5f * peak;
      const float phase = p.phase / 256.0f + age * (1.11f + 0.95f * (p.wave / 256.0f));
      const float twinkle = 0.34f + 0.66f * smooth(fabsf(2 * (phase - floorf(phase)) - 1));
      const float fade = smooth(age / 0.14f);
      const float light = 1 - fade * (1 - fminf(1, energy * twinkle * (0.35f + 1.15f * peak)));
      // Only a mixed heart separates into red and blue highlights.
      const float accent = red && blue && lane % 2 ? 0.46f * fade : 0;
      const float r = red + accent * (lane < 0 ? blue : -red);
      for (int tail = bright ? 1 : 0; tail >= 0; --tail) {
        const float u = progress - 0.061f * tail;
        if (u < 0 || u >= 1) continue;
        // Ease the spread without powf in the ESP32-C3's inner loop.
        const float spread = u * (1.65f - u * (0.5f + 0.15f * u));
        const float px = fminf(Width - 1, fmaxf(0, x + (end - x) * spread));
        const float py = y - (y + 1.2f) * u * (1.37f - 0.37f * u);
        const float strength = tail ? 0.17f : light;
        dot(px, py, r * strength, (red + blue - r) * strength, paint);
      }
    }
  }

 private:
  template<class Paint>
  static void dot(float x, float y, float red, float blue, Paint& paint) {
    const int left = int(floorf(x)), top = int(floorf(y));
    const float fx = smooth(x - left), fy = smooth(y - top);
    for (int j = 0; j < 2; ++j) {
      if (top + j < 0 || top + j >= Height) continue;
      for (int i = 0; i < 2; ++i) {
        if (left + i < 0 || left + i >= Width) continue;
        const float w = (i ? fx : 1 - fx) * (j ? fy : 1 - fy);
        if (w == 0) continue;
        const int level = int((red + blue) * w + 0.5f);
        const int r = int(red * w + 0.5f);
        if (level) paint(left + i, top + j, uint32_t(r << 16) | (level - r));
      }
    }
  }
};

}  // namespace salute
