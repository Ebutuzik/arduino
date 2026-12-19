// ESP32-C3 SuperMini, Arduino ESP32 core 3.x or later, Adafruit NeoPixel.
// Button between GPIO3 and GND. GPIO4 = SDA, GPIO5 = SCL, GPIO6 = 74AHCT125 input.
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_random.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <algorithm>
#include <atomic>
#include <math.h>
#include <string.h>

constexpr uint8_t kButtonPin = 3;
constexpr uint32_t kDebounceMs = 15;
constexpr uint32_t kResetHoldMs = 1500;
constexpr uint8_t kDataPin = 6;
constexpr int kSdaPin = 4;
constexpr int kSclPin = 5;
constexpr uint8_t kMpuAddresses[] = {0x68, 0x69};

constexpr int kTileSize = 8;
// Front view: M1 -> M2 on top, M4 <- M3 below. All four modules face the same way.
constexpr int kModuleColumns = 2;
constexpr int kModuleRows = 2;
constexpr int kWidth = kModuleColumns * kTileSize;
constexpr int kHeight = kModuleRows * kTileSize;
constexpr int kPixelCount = kWidth * kHeight;
constexpr int kBallSize = 4;
constexpr float kBallCenter = (kBallSize - 1) * 0.5f;
constexpr int kMaxBalls = (kWidth / kBallSize) * (kHeight / kBallSize);
static_assert(kMaxBalls > 0, "The screen must fit at least one ball");
constexpr uint8_t kBrightness = 32;  // Raw PWM value, out of 255.
const uint32_t kRed = Adafruit_NeoPixel::Color(kBrightness, 0, 0);
const uint32_t kGreen = Adafruit_NeoPixel::Color(0, kBrightness, 0);
const uint32_t kBlue = Adafruit_NeoPixel::Color(0, 0, kBrightness);
// Share the single-color PWM budget between red and blue.
const uint32_t kPurple = Adafruit_NeoPixel::Color(kBrightness / 3, 0, kBrightness - kBrightness / 3);
const uint32_t kYellow = Adafruit_NeoPixel::Color(kBrightness, kBrightness, 0);

constexpr uint8_t kColumnsFirst = 1;
constexpr uint8_t kZigzag = 2;
constexpr uint8_t kFlipX = 4;
constexpr uint8_t kFlipY = 8;
// Front view of QYF-0728: LED 0 is bottom right; each row runs right to left.
constexpr uint8_t kDefaultLayout = kFlipX | kFlipY;
uint8_t matrixLayout = kDefaultLayout;
bool mappingTest = false;

enum class ScreenMode { BALLS, DANCE, HEART };
ScreenMode mode = ScreenMode::BALLS;
constexpr uint32_t kDanceFrameMs = 20;
constexpr uint32_t kJoinMs = 1000;
constexpr uint32_t kLapMs = 2600;
constexpr uint32_t kSpiralMs = 1400;
constexpr uint32_t kBloomMs = 1000;
constexpr uint32_t kDanceMs = kJoinMs + kLapMs + kSpiralMs + kBloomMs;
uint32_t danceStartedAt = 0;
uint32_t heartColor = 0;
int orbitOrder[kMaxBalls];
float orbitStart = 0;
float orbitSpacing = 0;

// Keep the channel and packet format identical in both sketches.
constexpr uint8_t kChannel = 1;
constexpr uint8_t kBroadcast[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint32_t kMagic = 0x42414C32;  // BAL2: explicit color in drops and ACKs.
constexpr uint8_t kDrop = 1;
constexpr uint8_t kAck = 2;
constexpr uint8_t kAccepted = 1;
constexpr uint8_t kFull = 2;
enum class Profile : uint8_t { RED = 1, BLUE = 2 };

struct RadioPacket {
  uint32_t magic;
  uint32_t session;
  uint32_t sequence;
  uint8_t kind;
  uint8_t result;
  Profile profile;
  uint8_t reserved;
};
static_assert(sizeof(RadioPacket) == 16, "ESP-NOW packet layout changed");

// Tag packets locally so a queued request cannot cross a reset.
struct QueuedDrop {
  RadioPacket packet;
  uint32_t generation;
};
std::atomic<uint32_t> dropGeneration{0};
QueueHandle_t drops = nullptr;
bool radioReady = false;
constexpr int kReplyHistory = 16;
struct ReplyHistory {
  RadioPacket replies[kReplyHistory] = {};
  int next = 0;
};
// A burst from one remote must not evict the other remote's pending ACK.
ReplyHistory redHistory, blueHistory;

Adafruit_NeoPixel pixels(kPixelCount, kDataPin, NEO_GRB + NEO_KHZ800);
Preferences settings;
bool settingsReady = false;

uint8_t sensorAddress = 0;
uint8_t sensorProbeAddress = 0;
uint8_t sensorId = 0;
bool sensorWarningPrinted = false;
uint8_t sensorReadErrors = 0;
uint32_t nextSensorAttempt = 0;
float gravity[3] = {};
bool reducedLoad = false;
// Calibrated back-mounted sensor: screen right is -X, down is -Y.
// The saved r/d calibration overrides these defaults.
int8_t rightAxis = -1;
int8_t downAxis = -2;
int8_t calibrationRight = 0;

constexpr uint32_t kSensorMs = 10;
constexpr uint32_t kFastStepMs = 28;
constexpr uint32_t kInitialFallStepMs = 36;
constexpr uint32_t kSlowStepMs = 80;
// Allow time to transmit a complete frame on both supported panel sizes.
constexpr uint32_t kRollFrameMs = kPixelCount <= 256 ? 10 : 14;
constexpr float kGravityReturnRate = 0.60f;  // After a jolt only. 1.0 restores the 160 ms response.
constexpr uint32_t kCoastMs = uint32_t(160.0f / kGravityReturnRate + 0.5f);
constexpr float kJoltThreshold = 0.50f;  // Change in normalized screen tilt.
constexpr float kLiftThreshold = 0.26f;  // Drop in pull along the recent downhill direction.
constexpr float kLightLoadG = 0.85f;  // Upper limit for the assisted lift.
constexpr float kLiftGain = 1.25f;
constexpr float kTiltBlend = 0.125f;     // Track the last ~80 ms at 10 ms per sample.
constexpr uint32_t kRefreshMs = 1000;  // Also recover if matrix power comes on late.
constexpr int kStill = -1;
uint32_t lastSensorAt = 0;
uint32_t lastStepAt = 0;
uint32_t lastFrameAt = 0;
uint32_t stepMs = kFastStepMs;
int sector = kStill;  // Clockwise from screen right in 22.5-degree increments.
bool settled = true;
bool displayDirty = true;
bool rolling = false;

// All balls feel the same acceleration in the plane of the screen.
struct MotionHistory {
  float slowX, slowY;
  bool ready = false;
  float peakX = 0, peakY = 0;
  float peakDeltaSq = 0;
  uint32_t peakAt = 0;
};
MotionHistory motion = {};

struct LedFrame {
  uint32_t color[kPixelCount];
};

// One extra row and column allow fractional positions between LEDs.
struct BallSprite {
  float light[kBallSize + 1][kBallSize + 1] = {};
};

QueueHandle_t frames = nullptr;
std::atomic<uint32_t> lastShowUs{0};
uint32_t maxStepUs = 0;
uint32_t maxSensorUs = 0;
uint32_t maxLoopUs = 0;
uint32_t lastLoopUs = 0;
uint32_t frameCount = 0;
uint32_t statsSince = 0;

struct Ball {
  // The full bounding box, including the four dark corners, blocks other balls.
  int x;
  int y;
  uint32_t color;
  uint32_t lastFallAt;
  bool initialFall;
  // Only the display interpolates a step. Collisions use the new x,y immediately.
  int8_t rollDx, rollDy;
  uint8_t rollDurationMs;
  uint32_t rollStartedAt;
};

Ball balls[kMaxBalls];
int16_t occupied[kPixelCount];
int ballCount = 0;
int pendingDrops = 0;
uint32_t shuffleState = 1;

void onReceive(const esp_now_recv_info_t*, const uint8_t* data, int length) {
  if (length != static_cast<int>(sizeof(RadioPacket))) {
    return;
  }
  RadioPacket packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic == kMagic && packet.kind == kDrop &&
      (packet.profile == Profile::RED || packet.profile == Profile::BLUE)) {
    // The Wi-Fi callback only queues packets. The loop owns the simulation.
    const QueuedDrop drop{packet, dropGeneration.load(std::memory_order_relaxed)};
    xQueueSend(drops, &drop, 0);
  }
}

bool startRadio() {
  drops = xQueueCreate(16, sizeof(QueuedDrop));
  if (drops == nullptr || !WiFi.mode(WIFI_STA)) {
    return false;
  }
  WiFi.setSleep(false);
  if (esp_wifi_set_channel(kChannel, WIFI_SECOND_CHAN_NONE) != ESP_OK ||
      esp_now_init() != ESP_OK) {
    return false;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBroadcast, sizeof(kBroadcast));
  peer.channel = kChannel;
  peer.ifidx = WIFI_IF_STA;
  return esp_now_add_peer(&peer) == ESP_OK &&
         esp_now_register_recv_cb(onReceive) == ESP_OK;
}

void receiveDrops() {
  QueuedDrop drop;
  for (int i = 0; i < 8 && xQueueReceive(drops, &drop, 0) == pdTRUE; ++i) {
    const RadioPacket& request = drop.packet;
    ReplyHistory& history = request.profile == Profile::RED ? redHistory : blueHistory;
    RadioPacket reply = {};
    for (const RadioPacket& previous : history.replies) {
      if (previous.kind == kAck && previous.session == request.session &&
          previous.sequence == request.sequence) {
        reply = previous;
        break;
      }
    }

    const bool fresh = reply.kind != kAck;
    if (fresh) {
      // Reply "full" even during the dance so the remote will not retry after reset.
      const bool canAccept = mode == ScreenMode::BALLS &&
          drop.generation == dropGeneration.load(std::memory_order_relaxed) &&
          ballCount + pendingDrops < kMaxBalls;
      if (canAccept) {
        // Pending balls follow the active ones in arrival order. Only their color is set.
        balls[ballCount + pendingDrops].color = request.profile == Profile::RED ? kRed : kBlue;
        ++pendingDrops;
      }
      reply = {kMagic, request.session, request.sequence, kAck,
               canAccept ? kAccepted : kFull, request.profile, 0};
      history.replies[history.next] = reply;
      history.next = (history.next + 1) % kReplyHistory;
    }
    esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(&reply), sizeof(reply));
    if (fresh && Serial.availableForWrite() >= 16) {
      Serial.println(reply.result == kAccepted ? "Drop received" : "Screen full");
    }
  }
}

bool readMpu(uint8_t address, uint8_t reg, uint8_t* dest, size_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(address, count, true) != count) {
    return false;
  }
  for (size_t i = 0; i < count; ++i) {
    dest[i] = Wire.read();
  }
  return true;
}

bool writeMpu(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool configureMpu(uint8_t address, uint8_t id) {
  // Some MPU-6050-compatible modules report WHO_AM_I as 0x74.
  const bool mpu6050Compatible = id == 0x68 || id == 0x74;
  if (!mpu6050Compatible && id != 0x70) {
    return false;
  }
  // Both parts share the accelerometer registers, with separate filter registers.
  const uint8_t filterRegister = mpu6050Compatible ? 0x1A : 0x1D;
  return writeMpu(address, 0x6B, 0x01) && writeMpu(address, 0x6C, 0x00) &&
         writeMpu(address, 0x1C, 0x00) && writeMpu(address, filterRegister, 0x03);
}

bool readGravity(uint8_t address, float (&sample)[3]) {
  uint8_t data[6];
  if (!readMpu(address, 0x3B, data, sizeof(data))) {
    return false;
  }
  // In screen coordinates the apparent gravity is opposite the accelerometer reading.
  for (int i = 0; i < 3; ++i) {
    const int16_t raw = static_cast<int16_t>((uint16_t(data[2 * i]) << 8) | data[2 * i + 1]);
    sample[i] = -raw / 16384.0f;
  }
  return true;
}

void updateSensor(uint32_t now) {
  if (sensorAddress == 0) {
    if (static_cast<int32_t>(now - nextSensorAttempt) < 0) {
      return;
    }
    nextSensorAttempt = now + 1000;
    sensorProbeAddress = 0;
    for (const uint8_t address : kMpuAddresses) {
      uint8_t who;
      if (!readMpu(address, 0x75, &who, 1)) {
        continue;
      }
      sensorProbeAddress = address;
      sensorId = who;
      if (configureMpu(address, who) && readGravity(address, gravity)) {
        sensorAddress = address;
        sensorReadErrors = 0;
        sensorWarningPrinted = false;
        Serial.printf("Accelerometer ready at 0x%02X (WHO_AM_I 0x%02X).\n",
                      unsigned(address), unsigned(sensorId));
        return;
      }
    }
    if (!sensorWarningPrinted) {
      Serial.println("Accelerometer unavailable. Using downward gravity. Send ? for details.");
      sensorWarningPrinted = true;
    }
    return;
  }

  float sample[3];
  if (!readGravity(sensorAddress, sample)) {
    if (++sensorReadErrors == 3) {
      sensorAddress = 0;
      nextSensorAttempt = now;
      Serial.println("Accelerometer connection lost. Using downward gravity. Send ? for details.");
      sensorWarningPrinted = true;
    }
    return;
  }
  sensorReadErrors = 0;
  // Measure before filtering: averaging two different orientations can
  // briefly look like a drop in acceleration even during a normal rotation.
  const float loadSq = sample[0] * sample[0] + sample[1] * sample[1] + sample[2] * sample[2];
  reducedLoad = loadSq < kLightLoadG * kLightLoadG;
  for (int i = 0; i < 3; ++i) {
    gravity[i] += (sample[i] - gravity[i]) * 0.50f;
  }
}

int axisNumber(int8_t axis) {
  return axis < 0 ? -axis : axis;
}

float tilt(int8_t axis) {
  constexpr float kDeadZone = 0.06f;
  const float component = gravity[axisNumber(axis) - 1];
  const float value = axis < 0 ? -component : component;
  const float magnitude = fminf(1.0f, fabsf(value));
  return magnitude <= kDeadZone ? 0 :
      copysignf((magnitude - kDeadZone) / (1.0f - kDeadZone), value);
}

int cellIndex(int x, int y) {
  return y * kWidth + x;
}

bool inside(int x, int y) {
  return x >= 0 && x + kBallSize <= kWidth && y >= 0 && y + kBallSize <= kHeight;
}

// A one-pixel step overlaps part of the moving ball's own footprint.
int blockerAt(int x, int y, int self) {
  for (int dy = 0; dy < kBallSize; ++dy) {
    for (int dx = 0; dx < kBallSize; ++dx) {
      const int owner = occupied[cellIndex(x + dx, y + dy)];
      if (owner >= 0 && owner != self) {
        return owner;
      }
    }
  }
  return -1;
}

bool canPlace(int x, int y, int self) {
  return inside(x, y) && blockerAt(x, y, self) < 0;
}

void markBall(const Ball& ball, int owner) {
  for (int dy = 0; dy < kBallSize; ++dy) {
    for (int dx = 0; dx < kBallSize; ++dx) {
      occupied[cellIndex(ball.x + dx, ball.y + dy)] = owner;
    }
  }
}

void moveBall(int ballIndex, int x, int y) {
  Ball& ball = balls[ballIndex];
  markBall(ball, -1);
  ball.x = x;
  ball.y = y;
  markBall(ball, ballIndex);
}

void clearScreen() {
  dropGeneration.fetch_add(1, std::memory_order_relaxed);
  mode = ScreenMode::BALLS;
  mappingTest = false;
  for (int16_t& cell : occupied) {
    cell = -1;
  }
  ballCount = 0;
  pendingDrops = 0;
  motion = {};
  settled = true;
  rolling = false;
  displayDirty = true;
}

void startDance(uint32_t now) {
  if (mode != ScreenMode::BALLS || mappingTest || !ballCount) return;
  mode = ScreenMode::DANCE;
  danceStartedAt = now;
  pendingDrops = 0;
  displayDirty = true;
  heartColor = 0;

  // Keep the balls in their original clockwise order as they spread onto the ring.
  float angles[kMaxBalls];
  for (int i = 0; i < ballCount; ++i) {
    const Ball& ball = balls[i];
    heartColor |= ball.color;
    angles[i] = atan2f(ball.y - (kHeight - kBallSize) * 0.5f,
                       ball.x - (kWidth - kBallSize) * 0.5f);
    orbitOrder[i] = i;
  }
  if (heartColor == (kRed | kBlue)) heartColor = kPurple;
  std::sort(orbitOrder, orbitOrder + ballCount, [&](int a, int b) {
    return angles[a] < angles[b];
  });
  // Leave one gap to make rotation visible even on a crowded single-color ring.
  orbitSpacing = TWO_PI / (ballCount + (ballCount >= 8 ? 1 : 0));
  orbitStart = 0;
  for (int i = 0; i < ballCount; ++i) {
    orbitStart += angles[orbitOrder[i]] - i * orbitSpacing;
  }
  orbitStart /= ballCount;
}

void updateButton(uint32_t now) {
  static bool rawPressed = false, stablePressed = false, longPress = false;
  static uint32_t changedAt = 0, pressedAt = 0;
  const bool pressed = digitalRead(kButtonPin) == LOW;
  if (rawPressed != pressed) {
    rawPressed = pressed;
    changedAt = now;
  }
  // Latch the duration across millis() rollover, but act only on a stable release.
  if (pressed && stablePressed && now - pressedAt >= kResetHoldMs) longPress = true;
  if (pressed == stablePressed || now - changedAt < kDebounceMs) return;
  stablePressed = pressed;
  if (pressed) {
    pressedAt = changedAt;
    longPress = false;
  } else if (longPress || changedAt - pressedAt >= kResetHoldMs) {
    clearScreen();
  } else {
    startDance(now);
  }
}

int findFreeX(int y, int stride) {
  int freeColumns[kWidth];
  int freeCount = 0;
  for (int x = 0; x <= kWidth - kBallSize; x += stride) {
    if (canPlace(x, y, -1)) freeColumns[freeCount++] = x;
  }
  return freeCount ? freeColumns[esp_random() % freeCount] : -1;
}

int makeSpawnRoom() {
  // Snap to a grid anchored at the bottom left only when the entrance jams.
  // On a 16x16 screen the packed rows start at y = 0, 4, 8 and 12.
  constexpr int gridTop = kHeight % kBallSize;
  for (int16_t& cell : occupied) {
    cell = -1;
  }
  for (int i = 0; i < ballCount; ++i) {
    Ball& ball = balls[i];
    ball.x -= ball.x % kBallSize;
    ball.y += (kHeight - ball.y) % kBallSize;
    ball.rollDurationMs = 0;
    markBall(ball, i);
  }
  // Every column above the first row with a gap is solid.
  for (int y = gridTop; y < kHeight; y += kBallSize) {
    const int x = findFreeX(y, kBallSize);
    if (x < 0) continue;
    for (int row = y; row > gridTop; row -= kBallSize) {
      const int index = occupied[cellIndex(x, row - kBallSize)];
      moveBall(index, x, row);
    }
    return x;
  }
  return -1;
}

// Sectors 3, 4 and 5 all try straight down before any other direction.
bool fastDownwardMotion() {
  return sector >= 3 && sector <= 5 && stepMs < kInitialFallStepMs;
}

void spawnBall(uint32_t now) {
  if (pendingDrops == 0 || ballCount >= kMaxBalls) {
    return;
  }
  int x = findFreeX(0, 1);
  if (x < 0) {
    x = makeSpawnRoom();
  }
  if (x >= 0) {
    Ball& ball = balls[ballCount];
    ball.x = x;
    ball.y = 0;
    ball.initialFall = fastDownwardMotion();
    ball.lastFallAt = now;
    ball.rollDurationMs = 0;
    markBall(ball, ballCount);
    ++ballCount;
    --pendingDrops;
    settled = false;
    displayDirty = true;
  }
}

void applyInertia(float& x, float& y, uint32_t now) {
  // Seed the reference from a live sample after startup, reset or reconnection.
  const bool valid = sensorAddress && !sensorReadErrors && !mappingTest;
  if (!valid || !motion.ready || !ballCount) {
    motion = {x, y, valid};
    return;
  }

  // Compare the current pull with the recent tilt, before adding any inertia.
  const float dx = x - motion.slowX;
  const float dy = y - motion.slowY;
  const float unloading = -(dx * motion.slowX + dy * motion.slowY);
  motion.slowX += dx * kTiltBlend;
  motion.slowY += dy * kTiltBlend;
  if (now - motion.peakAt >= kCoastMs) motion.peakDeltaSq = 0;

  // An upright panel can briefly feel lighter without reversing gravity.
  // Use the change in pull to launch the balls. A normal tilt keeps the
  // three-axis acceleration near 1 g even as its screen projection shrinks.
  const float deltaSq = dx * dx + dy * dy;
  const bool outward = dx * x + dy * y > 0 && deltaSq > kJoltThreshold * kJoltThreshold;
  const bool lift = reducedLoad && unloading > kLiftThreshold;
  const float gain = lift ? fminf(kLiftGain, kLightLoadG / sqrtf(deltaSq)) : 1.0f;
  const float kickX = lift ? dx * gain : x;
  const float kickY = lift ? dy * gain : y;

  // Follow the pull as it builds. Only a stronger jolt can reverse it early.
  const bool growing = (kickX - motion.peakX) * motion.peakX +
                       (kickY - motion.peakY) * motion.peakY >= 0;
  if ((lift || outward) && (deltaSq > motion.peakDeltaSq || growing)) {
    motion.peakX = kickX;
    motion.peakY = kickY;
    motion.peakDeltaSq = fmaxf(motion.peakDeltaSq, deltaSq);
    motion.peakAt = now;
  }
  if (motion.peakDeltaSq > 0) {
    // Ease back to live gravity without feeding the result into the sensor filter.
    const float t = float(now - motion.peakAt) / kCoastMs;
    const float blend = t * t * t;
    x = motion.peakX + (x - motion.peakX) * blend;
    y = motion.peakY + (y - motion.peakY) * blend;
  }
}

// Calculate the shared direction and normal step period per sensor sample.
// Sector 0 is right, 4 is down, 8 is left, 12 is up.
void updateMotion(uint32_t now) {
  float x = sensorAddress ? tilt(rightAxis) : 0.0f;
  float y = sensorAddress ? tilt(downAxis) : 1.0f;
  applyInertia(x, y, now);
  const float strength = fminf(1.0f, sqrtf(x * x + y * y));
  // Hysteresis keeps a stationary panel from creeping on a table.
  int direction = kStill;
  if (strength > (sector == kStill ? 0.075f : 0.045f)) {
    direction = int(lroundf(atan2f(y, x) * (8.0f / PI)) + 16) & 15;
  }
  const bool wasFastDownward = fastDownwardMotion();
  if (direction != sector) {
    sector = direction;
    settled = false;
  }
  const float slope = 1.0f - strength;
  stepMs = kFastStepMs + uint32_t((kSlowStepMs - kFastStepMs) * slope * slope + 0.5f);
  if (wasFastDownward && !fastDownwardMotion()) {
    // Tilting the panel away ends the initial fall, even if it later tilts back.
    for (int i = 0; i < ballCount; ++i) balls[i].initialFall = false;
  }
}

// Local PRNG for movement order only.
uint32_t nextShuffle() {
  shuffleState ^= shuffleState << 13;
  shuffleState ^= shuffleState >> 17;
  shuffleState ^= shuffleState << 5;
  return shuffleState;
}

constexpr int8_t kDx[] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int8_t kDy[] = {0, 1, 1, 1, 0, -1, -1, -1};

bool tryMove(int index, int dir) {
  const int x = balls[index].x + kDx[dir];
  const int y = balls[index].y + kDy[dir];
  if (!canPlace(x, y, index)) {
    return false;
  }
  moveBall(index, x, y);
  return true;
}

// Look up to one ball width sideways. Only the last step can be diagonal.
int spillDistance(int index, int forward, int side) {
  int x = balls[index].x;
  int y = balls[index].y;
  for (int distance = 1; distance <= kBallSize; ++distance) {
    x += kDx[side];
    y += kDy[side];
    if (canPlace(x + kDx[forward], y + kDy[forward], index)) return distance;
    if (!canPlace(x, y, index)) break;
  }
  return kBallSize + 1;
}

bool moveGrain(int index) {
  // For each quadrant: first axis, diagonal and second axis, clockwise.
  const int a = (sector / 4) * 2;
  const int diagonal = a + 1;
  const int b = (a + 2) & 7;
  switch (sector & 3) {
    case 0: {
      if (tryMove(index, a)) return true;
      if (!inside(balls[index].x + kDx[a], balls[index].y + kDy[a])) return false;
      // Prefer the nearer opening so a second sideways step keeps its direction.
      const int opposite = (b + 4) & 7;
      const int cw = spillDistance(index, a, b);
      const int ccw = spillDistance(index, a, opposite);
      if (cw > kBallSize && ccw > kBallSize) return false;
      const bool clockwise = cw == ccw ? (nextShuffle() & 1) : cw < ccw;
      if (clockwise) return tryMove(index, cw == 1 ? diagonal : b);
      return tryMove(index, ccw == 1 ? (a + 7) & 7 : opposite);
    }
    case 1:
      return tryMove(index, a) || tryMove(index, diagonal) || tryMove(index, b);
    case 2:
      if (tryMove(index, diagonal)) return true;
      return (nextShuffle() & 1) ? (tryMove(index, a) || tryMove(index, b))
                                 : (tryMove(index, b) || tryMove(index, a));
    default:
      return tryMove(index, b) || tryMove(index, diagonal) || tryMove(index, a);
  }
}

bool stepPhysics(uint32_t now) {
  if (sector == kStill || settled || ballCount == 0) return false;
  const bool normalStep = now - lastStepAt >= stepMs;
  if (normalStep) lastStepAt = now;

  // Each new ball has its own clock until it first touches a ball or the floor.
  uint16_t order[kMaxBalls];
  int due = 0;
  for (int i = 0; i < ballCount; ++i) {
    Ball& ball = balls[i];
    if (ball.initialFall) {
      const bool fallStep = now - ball.lastFallAt >= kInitialFallStepMs;
      if (!normalStep && !fallStep) continue;
      ball.initialFall = canPlace(ball.x, ball.y + 1, i);
      if (ball.initialFall) {
        if (!fallStep) continue;
        ball.lastFallAt = now;
      }
    }
    if (normalStep || ball.initialFall) order[due++] = i;
  }
  // Random sampling without replacement: every due grain moves at most once.
  bool moved = false;
  for (int remaining = due; remaining > 0; --remaining) {
    const int pick = ((nextShuffle() >> 16) * remaining) >> 16;
    const int index = order[pick];
    order[pick] = order[remaining - 1];
    Ball& ball = balls[index];
    const int oldX = ball.x, oldY = ball.y;
    if (!moveGrain(index)) continue;
    moved = true;
    ball.rollDx = ball.x - oldX;
    ball.rollDy = ball.y - oldY;
    ball.rollStartedAt = now;
    ball.rollDurationMs = ball.rollDx ? stepMs : 0;
  }
  // A ball waiting for its own tick is still moving.
  settled = !moved && due == ballCount;
  return moved;
}

uint16_t pixelIndex(int x, int y) {
  int tileX = x / kTileSize;
  const int tileY = y / kTileSize;
  int localX = x % kTileSize;
  int localY = y % kTileSize;
  // M1 -> M2 on the top row, then the next row in reverse.
  if (tileY % 2 != 0) {
    tileX = kModuleColumns - 1 - tileX;
  }
  if (matrixLayout & kFlipX) {
    localX = kTileSize - 1 - localX;
  }
  if (matrixLayout & kFlipY) {
    localY = kTileSize - 1 - localY;
  }
  const bool columnsFirst = matrixLayout & kColumnsFirst;
  const int line = columnsFirst ? localX : localY;
  int along = columnsFirst ? localY : localX;
  if ((matrixLayout & kZigzag) && line % 2 != 0) {
    along = kTileSize - 1 - along;
  }
  const int tile = tileY * kModuleColumns + tileX;
  return tile * kTileSize * kTileSize + line * kTileSize + along;
}

float ease(float t) {
  t = fminf(1.0f, fmaxf(0.0f, t));
  return t * t * (3.0f - 2.0f * t);
}

// Ball and heart colors use only the red and blue channels.
uint32_t redBlue(float red, float blue) {
  return (uint32_t(red + 0.5f) << 16) | uint32_t(blue + 0.5f);
}

// Show the first fraction immediately, then finish before the next physics step.
float remainingStep(const Ball& ball, uint32_t now) {
  const uint32_t elapsed = now - ball.rollStartedAt;
  if (elapsed >= ball.rollDurationMs) return 0;
  return fmaxf(0, 1 - float(elapsed + kRollFrameMs) / ball.rollDurationMs);
}

// Rotate a same-color stripe in the ball's own coordinates, then distribute
// each LED's light between neighboring pixels for fractional screen positions.
void paintStripe(BallSprite& sprite, float left, float top) {
  // No-slip rolling: horizontal travel divided by the ball radius, in radians.
  const float angle = left * (2.0f / kBallSize);
  const float nx = cosf(angle), ny = sinf(angle);
  const float fx = left - floorf(left), fy = top - floorf(top);
  for (int j = 0; j < kBallSize; ++j) {
    for (int i = 0; i < kBallSize; ++i) {
      const float dx = i - kBallCenter, dy = j - kBallCenter;
      if (dx * dx + dy * dy >= kBallSize * kBallSize * 0.25f) continue;
      const float across = fabsf(dx * nx + dy * ny);
      const float band = fminf(1, fmaxf(0, 1.75f - 1.65f * across));
      const float level = 0.25f + 0.75f * band;
      const float a = level * (1 - fx), b = level * fx;
      sprite.light[j][i]         += a * (1 - fy);
      sprite.light[j][i + 1]     += b * (1 - fy);
      sprite.light[j + 1][i]     += a * fy;
      sprite.light[j + 1][i + 1] += b * fy;
    }
  }
}

void drawBall(LedFrame& frame, float x, float y, float size, uint32_t color, float mix,
              float stripe) {
  const float red = (color >> 16) * (1 - mix) + (heartColor >> 16) * mix;
  const float blue = (color & 255) * (1 - mix) + (heartColor & 255) * mix;
  const int left = int(floorf(x - kBallCenter)), top = int(floorf(y - kBallCenter));
  BallSprite sprite;
  if (stripe > 0) paintStripe(sprite, x - kBallCenter, y - kBallCenter);
  // Fade into the original rounded shape as the balls join the ring.
  const float edge = (size + 1) * 0.5f;
  const float core = fminf(edge, 1.5f);
  for (int py = top; py <= top + kBallSize; ++py) {
    if (py < 0 || py >= kHeight) continue;
    const float dy = fabsf(py - y);
    const float wy = fminf(1, fmaxf(0, edge - dy));
    const float cy = fminf(1, fmaxf(0, core - dy));
    for (int px = left; px <= left + kBallSize; ++px) {
      if (px < 0 || px >= kWidth) continue;
      float weight = sprite.light[py - top][px - left];
      if (stripe < 1) {
        const float dx = fabsf(px - x);
        const float wx = fminf(1, fmaxf(0, edge - dx));
        const float cx = fminf(1, fmaxf(0, core - dx));
        const float plain = 0.5f * (wx * cy + cx * wy);
        weight = stripe * weight + (1 - stripe) * plain;
      }
      if (weight == 0) continue;
      uint32_t& pixel = frame.color[pixelIndex(px, py)];
      pixel = redBlue(fmaxf(pixel >> 16, red * weight), fmaxf(pixel & 255, blue * weight));
    }
  }
}

// Fraction of one LED covered by a scaled strip of the heart.
float coverage(int pixel, float start, float end) {
  return fmaxf(0, fminf(pixel + 1, end) - fmaxf(pixel, start));
}

void drawHeart(LedFrame& frame, float bloom) {
  // Distances from the center seam to each edge of the right half, top to bottom.
  static constexpr uint8_t outer[] = {5, 6, 7, 8, 8, 8, 8, 8, 7, 7, 6, 5, 4, 3, 2, 1};
  static constexpr uint8_t inner[] = {2, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  const float scaleX = (2 + bloom * (kWidth - 2)) / 16;
  const float scaleY = (2 + bloom * (kHeight - 2)) / 16;
  for (int y = 0; y < kHeight; ++y) {
    float light[kWidth / 2] = {};
    for (int row = 0; row < 16; ++row) {
      const float top = kHeight * 0.5f + (row - 8) * scaleY;
      const float height = coverage(y, top, top + scaleY);
      if (height == 0) continue;
      for (int x = 0; x < kWidth / 2; ++x) {
        light[x] += height * coverage(x, inner[row] * scaleX, outer[row] * scaleX);
      }
    }
    // Keep the 2x2 center lit through the handoff from the spiral.
    if (y == kHeight / 2 - 1 || y == kHeight / 2) light[0] = 1;
    for (int x = 0; x < kWidth / 2; ++x) {
      const float weight = bloom >= 1 ? roundf(light[x]) : ease(light[x]);
      const uint32_t color = redBlue((heartColor >> 16) * weight, (heartColor & 255) * weight);
      frame.color[pixelIndex(kWidth / 2 + x, y)] = color;
      frame.color[pixelIndex(kWidth / 2 - 1 - x, y)] = color;
    }
  }
}

void drawDance(LedFrame& frame, uint32_t elapsed) {
  constexpr uint32_t kSpiralStart = kJoinMs + kLapMs;
  constexpr uint32_t kBloomStart = kSpiralStart + kSpiralMs;
  if (elapsed >= kBloomStart) {
    drawHeart(frame, ease(float(elapsed - kBloomStart) / kBloomMs));
    return;
  }

  const float join = ease(float(elapsed) / kJoinMs);
  const float spiral = ease((float(elapsed) - kSpiralStart) / kSpiralMs);
  const float side = kWidth < kHeight ? kWidth : kHeight;
  // Shrink the dancers on a crowded ring, then merge into the central 2x2 LEDs.
  const float ringSize = fmaxf(1, fminf(kBallSize, 0.32f * side * orbitSpacing));
  const float size = kBallSize + join * (ringSize - kBallSize) + spiral * (2 - ringSize);
  const float radius = (side - ringSize) * 0.5f * (1 - spiral);
  // Accelerate into the lap without reversing the direction of the leading ball.
  const float turnMs = elapsed < kJoinMs ? 0.5f * elapsed * elapsed / kJoinMs
                                         : elapsed - 0.5f * kJoinMs;
  const float angle = orbitStart + TWO_PI * turnMs / kLapMs;
  for (int i = 0; i < ballCount; ++i) {
    const Ball& ball = balls[orbitOrder[i]];
    const float phase = angle + i * orbitSpacing;
    const float x = (kWidth - 1) * 0.5f + radius * cosf(phase);
    const float y = (kHeight - 1) * 0.5f + radius * sinf(phase);
    const float remaining = remainingStep(ball, danceStartedAt);
    const float startX = ball.x + kBallCenter - remaining * ball.rollDx;
    const float startY = ball.y + kBallCenter - remaining * ball.rollDy;
    drawBall(frame, startX + join * (x - startX), startY + join * (y - startY),
             size, ball.color, spiral, 1 - join);
  }
}

void buildFrame(LedFrame& frame, uint32_t now) {
  rolling = false;
  for (uint32_t& c : frame.color) c = 0;
  if (mode == ScreenMode::DANCE) {
    drawDance(frame, now - danceStartedAt);
  } else if (mode == ScreenMode::HEART) {
    drawHeart(frame, 1);
  } else if (mappingTest) {
    for (int i = 0; i < 3; ++i) {
      frame.color[pixelIndex(i, 0)] = kGreen;
      frame.color[pixelIndex(kWidth - 1, i)] = kBlue;
    }
    frame.color[pixelIndex(0, kHeight - 1)] = kRed;
    frame.color[pixelIndex(kWidth - 1, kHeight - 1)] = kYellow;
  } else {
    for (int i = 0; i < ballCount; ++i) {
      Ball& ball = balls[i];
      const float remaining = remainingStep(ball, now);
      if (remaining > 0) rolling = true;
      else ball.rollDurationMs = 0;
      drawBall(frame, ball.x + kBallCenter - remaining * ball.rollDx,
               ball.y + kBallCenter - remaining * ball.rollDy, kBallSize, ball.color, 0, 1);
    }
  }
}

void showFrame(const LedFrame& frame) {
  for (int i = 0; i < kPixelCount; ++i) {
    pixels.setPixelColor(i, frame.color[i]);
  }
  const uint32_t started = micros();
  pixels.show();
  lastShowUs.store(micros() - started, std::memory_order_relaxed);
}

void displayTask(void*) {
  LedFrame frame;
  for (;;) {
    if (xQueueReceive(frames, &frame, portMAX_DELAY) == pdTRUE) {
      showFrame(frame);
    }
  }
}

void startDisplay() {
  pixels.begin();
  frames = xQueueCreate(1, sizeof(LedFrame));
  if (frames && xTaskCreate(displayTask, "matrix", 4096, nullptr, 1, nullptr) != pdPASS) {
    vQueueDelete(frames);
    frames = nullptr;
  }
  if (!frames) Serial.println("Using synchronous LED output.");
}

// Only the LED task touches NeoPixel while running asynchronously. The queue
// owns a full copy, so the loop can accept the next drop during transmission.
void render(uint32_t now) {
  LedFrame frame;
  buildFrame(frame, now);
  if (frames) {
    xQueueOverwrite(frames, &frame);
  } else {
    showFrame(frame);
  }
  displayDirty = false;
  lastFrameAt = now;
  ++frameCount;
}

void printPerformance() {
  const uint32_t now = millis();
  Serial.printf("Output %s, %lu frames queued in %lu ms, step interval %lu ms, sector %d.\n",
                frames ? "async" : "sync", (unsigned long)frameCount,
                (unsigned long)(now - statsSince), (unsigned long)stepMs, sector);
  Serial.printf("us: LED last=%lu, sensor max=%lu, physics max=%lu, loop gap max=%lu.\n",
                (unsigned long)lastShowUs.load(std::memory_order_relaxed),
                (unsigned long)maxSensorUs, (unsigned long)maxStepUs, (unsigned long)maxLoopUs);
  frameCount = maxStepUs = maxSensorUs = maxLoopUs = 0;
  statsSince = now;
  lastLoopUs = 0;
}

void printControls() {
  Serial.printf("Screen %dx%d, layout %u, test %s, balls %d.\n",
                kWidth, kHeight, unsigned(matrixLayout), mappingTest ? "on" : "off", ballCount);
  Serial.printf("Mode: %s. GPIO3: release to dance, hold %.1f s and release to clear.\n",
                mode == ScreenMode::BALLS ? "balls" : mode == ScreenMode::DANCE ? "dance" : "heart",
                kResetHoldMs / 1000.0);
  Serial.println("m: mapping test on/off; 1/2: rows straight/zigzag; 3/4: columns straight/zigzag");
  Serial.println("x/y: mirror matrix; r then d: calibrate tilt; c: clear balls; ?: status; p: timings");
  Serial.println("Test: green top left, blue top right, red bottom left, yellow bottom right.");
}

void printSensorStatus() {
  if (sensorAddress == 0) {
    Serial.println("Using downward gravity until the accelerometer is ready.");
    if (sensorProbeAddress != 0) {
      Serial.printf("Last I2C reply at 0x%02X (WHO_AM_I 0x%02X), no usable samples.\n",
                    unsigned(sensorProbeAddress), unsigned(sensorId));
    } else {
      Serial.println("No reply at 0x68 or 0x69. Check SDA GPIO4, SCL GPIO5, 3.3V and GND.");
    }
    return;
  }
  Serial.printf("Accelerometer at 0x%02X (WHO_AM_I 0x%02X). X=%+.2f Y=%+.2f Z=%+.2f g.\n",
                unsigned(sensorAddress), unsigned(sensorId), gravity[0], gravity[1], gravity[2]);
  Serial.printf("Screen tilt right=%+.2f down=%+.2f. Axes %d, %d.\n",
                tilt(rightAxis), tilt(downAxis), int(rightAxis), int(downAxis));
}

void setLayout(uint8_t layout) {
  if (mode != ScreenMode::BALLS) return;
  matrixLayout = layout;
  mappingTest = true;
  displayDirty = true;
  if (settingsReady) {
    settings.putUChar("layout", matrixLayout);
  }
  Serial.printf("Layout %u. Send m to return to the balls.\n", unsigned(matrixLayout));
}

void calibrateTilt(char command) {
  if (sensorAddress == 0) {
    Serial.println("Connect the accelerometer before calibrating tilt.");
    return;
  }
  int dominant = 0;
  for (int i = 1; i < 3; ++i) {
    if (fabsf(gravity[i]) > fabsf(gravity[dominant])) {
      dominant = i;
    }
  }
  const float component = gravity[dominant];
  if (fabsf(component) < 0.75f) {
    Serial.println("Hold the screen upright with the requested edge down and try again.");
    return;
  }
  const int8_t axis = (dominant + 1) * (component > 0 ? 1 : -1);
  if (command == 'r') {
    calibrationRight = axis;
    Serial.println("Right recorded. Now hold the bottom edge lower and send d.");
    return;
  }
  if (calibrationRight == 0 || axisNumber(calibrationRight) == axisNumber(axis)) {
    Serial.println("Use r with the right edge lowered, then d with the bottom edge lowered.");
    return;
  }
  rightAxis = calibrationRight;
  downAxis = axis;
  motion = {};
  calibrationRight = 0;
  if (settingsReady) {
    const int8_t axes[] = {rightAxis, downAxis};
    settings.putBytes("axes", axes, sizeof(axes));
  }
  Serial.println("Tilt calibrated.");
}

void readControls() {
  while (Serial.available()) {
    const char command = Serial.read();
    switch (command) {
      case 'm':
        if (mode != ScreenMode::BALLS) break;
        mappingTest = !mappingTest;
        displayDirty = true;
        if (mappingTest) {
          printControls();
        }
        break;
      case '1':
      case '2':
      case '3':
      case '4': {
        constexpr uint8_t layouts[] = {0, kZigzag, kColumnsFirst, kColumnsFirst | kZigzag};
        setLayout((matrixLayout & (kFlipX | kFlipY)) | layouts[command - '1']);
        break;
      }
      case 'x':
        setLayout(matrixLayout ^ kFlipX);
        break;
      case 'y':
        setLayout(matrixLayout ^ kFlipY);
        break;
      case 'r':
      case 'd':
        calibrateTilt(command);
        break;
      case 'c':
        clearScreen();
        Serial.println("Screen cleared.");
        break;
      case 'p':
        printPerformance();
        break;
      case '?':
        printControls();
        printSensorStatus();
        break;
    }
  }
}

void setup() {
  pinMode(kButtonPin, INPUT_PULLUP);
  Serial.begin(115200);
  clearScreen();
  startDisplay();
  render(millis());
  settingsReady = settings.begin("ball-screen", false);
  if (settingsReady) {
    matrixLayout = settings.getUChar("layout", kDefaultLayout) & 0x0F;
    int8_t axes[2];
    if (settings.getBytes("axes", axes, sizeof(axes)) == sizeof(axes)) {
      const int a = axisNumber(axes[0]);
      const int b = axisNumber(axes[1]);
      if (a >= 1 && a <= 3 && b >= 1 && b <= 3 && a != b) {
        rightAxis = axes[0];
        downAxis = axes[1];
      }
    }
  }
  Wire.begin(kSdaPin, kSclPin, 100000);
  Wire.setTimeOut(10);
  radioReady = startRadio();
  shuffleState = esp_random() | 1u;
  Serial.println(radioReady ? "Ball receiver ready" : "ESP-NOW setup failed");
  printControls();
  statsSince = millis();
  lastSensorAt = statsSince - kSensorMs;
}

void loop() {
  const uint32_t loopUs = micros();
  if (lastLoopUs && loopUs - lastLoopUs > maxLoopUs) maxLoopUs = loopUs - lastLoopUs;
  lastLoopUs = loopUs;
  readControls();
  const uint32_t now = millis();
  updateButton(now);
  if (radioReady) receiveDrops();
  if (now - lastSensorAt >= kSensorMs) {
    lastSensorAt = now;
    const uint32_t start = micros();
    updateSensor(now);
    if (mode == ScreenMode::BALLS) updateMotion(now);
    const uint32_t elapsed = micros() - start;
    if (elapsed > maxSensorUs) maxSensorUs = elapsed;
  }
  if (mode == ScreenMode::BALLS) {
    if (rolling && now - lastFrameAt >= kRollFrameMs) displayDirty = true;
    if (ballCount && !settled && sector != kStill) {
      const uint32_t start = micros();
      if (stepPhysics(now) && !mappingTest) displayDirty = true;
      const uint32_t elapsed = micros() - start;
      if (elapsed > maxStepUs) maxStepUs = elapsed;
    }
    // Inserting a new grain need not wait for the next movement tick.
    if (pendingDrops) {
      if (!ballCount || settled) lastStepAt = now;
      spawnBall(now);
    }
  } else if (mode == ScreenMode::DANCE) {
    if (now - danceStartedAt >= kDanceMs) {
      mode = ScreenMode::HEART;
      displayDirty = true;
    } else if (now - lastFrameAt >= kDanceFrameMs) {
      displayDirty = true;
    }
  }
  if (displayDirty || now - lastFrameAt >= kRefreshMs) {
    render(now);
  }
  delay(1);
}
