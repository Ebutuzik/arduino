// ESP32-C3 SuperMini, Arduino ESP32 core 3.x or later, Adafruit NeoPixel.
// GPIO4 = SDA, GPIO5 = SCL, GPIO6 = 74AHCT125 input.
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
#include <atomic>
#include <math.h>
#include <string.h>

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
constexpr int kBallSize = 3;
constexpr int kMaxBalls = (kWidth / kBallSize) * (kHeight / kBallSize);
static_assert(kMaxBalls > 0, "The screen must fit at least one ball");
constexpr uint8_t kBrightness = 32;  // Raw PWM value, out of 255.
const uint32_t kRed = Adafruit_NeoPixel::Color(kBrightness, 0, 0);
const uint32_t kGreen = Adafruit_NeoPixel::Color(0, kBrightness, 0);
const uint32_t kBlue = Adafruit_NeoPixel::Color(0, 0, kBrightness);
const uint32_t kYellow = Adafruit_NeoPixel::Color(kBrightness, kBrightness, 0);

constexpr uint8_t kColumnsFirst = 1;
constexpr uint8_t kZigzag = 2;
constexpr uint8_t kFlipX = 4;
constexpr uint8_t kFlipY = 8;
// Front view of QYF-0728: LED 0 is bottom right; each row runs right to left.
constexpr uint8_t kDefaultLayout = kFlipX | kFlipY;
uint8_t matrixLayout = kDefaultLayout;
bool mappingTest = false;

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
// Calibrated back-mounted sensor: screen right is -X, down is -Y.
// The saved r/d calibration overrides these defaults.
int8_t rightAxis = -1;
int8_t downAxis = -2;
int8_t calibrationRight = 0;

constexpr uint32_t kSensorMs = 10;
constexpr uint32_t kFastStepMs = 18;
constexpr uint32_t kInitialFallStepMs = 24;
constexpr uint32_t kSlowStepMs = 90;
constexpr uint32_t kRefreshMs = 1000;  // Also recover if matrix power comes on late.
constexpr int kStill = -1;
uint32_t lastSensorAt = 0;
uint32_t lastStepAt = 0;
uint32_t lastFrameAt = 0;
uint32_t stepMs = kFastStepMs;
int sector = kStill;  // Clockwise from screen right in 22.5-degree increments.
bool settled = true;
bool displayDirty = true;

struct LedFrame {
  uint32_t color[kPixelCount];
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
  // Top-left pixel of the square, in screen coordinates.
  int x;
  int y;
  uint32_t color;
  uint32_t lastFallAt;
  bool initialFall;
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
    xQueueSend(drops, &packet, 0);
  }
}

bool startRadio() {
  drops = xQueueCreate(16, sizeof(RadioPacket));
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
  RadioPacket request;
  for (int i = 0; i < 8 && xQueueReceive(drops, &request, 0) == pdTRUE; ++i) {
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
      const bool canAccept = ballCount + pendingDrops < kMaxBalls;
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
  for (int16_t& cell : occupied) {
    cell = -1;
  }
  ballCount = 0;
  pendingDrops = 0;
  settled = true;
  displayDirty = true;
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
  // On a 16x16 screen the packed rows start at y = 1, 4, 7, 10 and 13.
  constexpr int gridTop = kHeight % kBallSize;
  for (int16_t& cell : occupied) {
    cell = -1;
  }
  for (int i = 0; i < ballCount; ++i) {
    Ball& ball = balls[i];
    ball.x -= ball.x % kBallSize;
    ball.y += (kHeight - ball.y) % kBallSize;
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
    markBall(ball, ballCount);
    ++ballCount;
    --pendingDrops;
    settled = false;
    displayDirty = true;
  }
}

// Calculate the shared direction and normal step period per sensor sample.
// Sector 0 is right, 4 is down, 8 is left, 12 is up.
void updateMotion() {
  const float x = sensorAddress ? tilt(rightAxis) : 0.0f;
  const float y = sensorAddress ? tilt(downAxis) : 1.0f;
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
    if (moveGrain(index)) moved = true;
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

void buildFrame(LedFrame& frame) {
  for (uint32_t& c : frame.color) c = 0;
  if (mappingTest) {
    for (int i = 0; i < 3; ++i) {
      frame.color[pixelIndex(i, 0)] = kGreen;
      frame.color[pixelIndex(kWidth - 1, i)] = kBlue;
    }
    frame.color[pixelIndex(0, kHeight - 1)] = kRed;
    frame.color[pixelIndex(kWidth - 1, kHeight - 1)] = kYellow;
  } else {
    for (int i = 0; i < ballCount; ++i) {
      const Ball& ball = balls[i];
      for (int dy = 0; dy < kBallSize; ++dy) {
        for (int dx = 0; dx < kBallSize; ++dx) {
          frame.color[pixelIndex(ball.x + dx, ball.y + dy)] = ball.color;
        }
      }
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
void render() {
  LedFrame frame;
  buildFrame(frame);
  if (frames) {
    xQueueOverwrite(frames, &frame);
  } else {
    showFrame(frame);
  }
  displayDirty = false;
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
  Serial.begin(115200);
  clearScreen();
  startDisplay();
  render();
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
  if (radioReady) {
    receiveDrops();
  }
  readControls();
  const uint32_t now = millis();
  if (now - lastSensorAt >= kSensorMs) {
    lastSensorAt = now;
    const uint32_t start = micros();
    updateSensor(now);
    updateMotion();
    const uint32_t elapsed = micros() - start;
    if (elapsed > maxSensorUs) maxSensorUs = elapsed;
  }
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
  if (displayDirty || now - lastFrameAt >= kRefreshMs) {
    lastFrameAt = now;
    render();
  }
  delay(1);
}
