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
#include <math.h>
#include <string.h>

constexpr uint8_t kDataPin = 6;
constexpr int kSdaPin = 4;
constexpr int kSclPin = 5;
constexpr uint8_t kMpuAddresses[] = {0x68, 0x69};

constexpr int kTileSize = 8;
constexpr int kModuleColumns = 1;    // For the 16 x 24 screen, set to 2.
constexpr int kModuleRows = 1;       // For the 16 x 24 screen, set to 3.
constexpr int kWidth = kModuleColumns * kTileSize;
constexpr int kHeight = kModuleRows * kTileSize;
constexpr int kPixelCount = kWidth * kHeight;
constexpr uint8_t kBrightness = 32;  // Raw PWM value, out of 255.
const uint32_t kRed = Adafruit_NeoPixel::Color(kBrightness, 0, 0);
const uint32_t kGreen = Adafruit_NeoPixel::Color(0, kBrightness, 0);
const uint32_t kBlue = Adafruit_NeoPixel::Color(0, 0, kBrightness);

constexpr uint8_t kColumnsFirst = 1;
constexpr uint8_t kZigzag = 2;
constexpr uint8_t kFlipX = 4;
constexpr uint8_t kFlipY = 8;
// Front view, with the module installed as in the assembly drawing.
constexpr uint8_t kDefaultLayout = kColumnsFirst | kFlipX | kFlipY;
uint8_t matrixLayout = kDefaultLayout;
bool mappingTest = false;

// Keep the channel and packet format identical in both sketches.
constexpr uint8_t kChannel = 1;
constexpr uint8_t kBroadcast[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint32_t kMagic = 0x42414C31;
constexpr uint8_t kDrop = 1;
constexpr uint8_t kAck = 2;
constexpr uint8_t kAccepted = 1;
constexpr uint8_t kFull = 2;

struct RadioPacket {
  uint32_t magic;
  uint32_t session;
  uint32_t sequence;
  uint8_t kind;
  uint8_t result;
  uint8_t reserved[2];
};
static_assert(sizeof(RadioPacket) == 16, "ESP-NOW packet layout changed");

QueueHandle_t drops = nullptr;
bool radioReady = false;
constexpr int kReplyHistory = 16;
RadioPacket replies[kReplyHistory] = {};
int nextReply = 0;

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
constexpr float kShakeThresholdG = 1.8f;
constexpr uint32_t kShakeQuietMs = 500;
uint32_t lastShakePeakAt = 0u - kShakeQuietMs;  // Allow the first shake immediately.
// Signed axis numbers 1, 2 and 3 select sensor X, Y and Z.
int8_t rightAxis = -1;
int8_t downAxis = 2;
int8_t calibrationRight = 0;

constexpr uint32_t kFrameMs = 20;
constexpr float kTimeStep = kFrameMs / 1000.0f;
constexpr float kAcceleration = 36.0f;
constexpr float kLaunchSpeed = 11.5f;
constexpr float kMaxSpeed = 14.0f;
constexpr float kRollingDrag = 0.992f;
constexpr float kBounce = 0.2f;
static_assert(kMaxSpeed * kTimeStep < 0.5f, "Physics step may skip a cell");

struct Ball {
  int x;
  int y;
  float offsetX;
  float offsetY;
  float speedX;
  float speedY;
  uint32_t color;
};

Ball balls[kPixelCount];
int16_t occupied[kPixelCount];
int ballCount = 0;
int pendingDrops = 0;
bool reverseOrder = false;
uint32_t lastFrameAt = 0;

void onReceive(const esp_now_recv_info_t*, const uint8_t* data, int length) {
  if (length != static_cast<int>(sizeof(RadioPacket))) {
    return;
  }
  RadioPacket packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic == kMagic && packet.kind == kDrop) {
    // Keep game state and the LED driver on the Arduino loop task.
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
    RadioPacket reply = {};
    for (const RadioPacket& previous : replies) {
      if (previous.kind == kAck && previous.session == request.session &&
          previous.sequence == request.sequence) {
        reply = previous;
        break;
      }
    }

    if (reply.kind != kAck) {
      const bool canAccept = ballCount + pendingDrops < kPixelCount;
      if (canAccept) {
        ++pendingDrops;
      }
      reply = {kMagic, request.session, request.sequence, kAck,
               canAccept ? kAccepted : kFull, {0, 0}};
      replies[nextReply] = reply;
      nextReply = (nextReply + 1) % kReplyHistory;
      Serial.println(canAccept ? "Drop received" : "Screen full");
    }
    esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(&reply), sizeof(reply));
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
  if (id != 0x68 && id != 0x70) {
    return false;
  }
  // Both parts share the accelerometer registers, with separate filter registers.
  const uint8_t filterRegister = id == 0x68 ? 0x1A : 0x1D;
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

bool detectShake(const float (&sample)[3], uint32_t now) {
  // Use the unfiltered magnitude so a brief jolt counts in any orientation.
  const float magnitudeSq = sample[0] * sample[0] + sample[1] * sample[1] +
                            sample[2] * sample[2];
  if (magnitudeSq < kShakeThresholdG * kShakeThresholdG) {
    return false;
  }
  // Treat successive peaks as one shake until the device settles.
  const bool newShake = now - lastShakePeakAt >= kShakeQuietMs;
  lastShakePeakAt = now;
  return newShake;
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
  if (detectShake(sample, now)) {
    mappingTest = false;
    clearScreen();
    Serial.println("Shake detected. Screen cleared.");
  }
  for (int i = 0; i < 3; ++i) {
    gravity[i] += (sample[i] - gravity[i]) * 0.23f;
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
  return x >= 0 && x < kWidth && y >= 0 && y < kHeight;
}

bool isEmpty(int x, int y) {
  return inside(x, y) && occupied[cellIndex(x, y)] < 0;
}

void moveBall(int ballIndex, int x, int y) {
  Ball& ball = balls[ballIndex];
  occupied[cellIndex(ball.x, ball.y)] = -1;
  ball.x = x;
  ball.y = y;
  occupied[cellIndex(x, y)] = ballIndex;
}

void clearScreen() {
  for (int16_t& cell : occupied) {
    cell = -1;
  }
  ballCount = 0;
  pendingDrops = 0;
}

void spawnBall() {
  if (pendingDrops == 0) {
    return;
  }
  // Scan out from the top center.
  for (int i = 0; i < kWidth; ++i) {
    const int offset = (i + 1) / 2;
    const int x = kWidth / 2 + (i % 2 == 0 ? offset : -offset);
    if (isEmpty(x, 0)) {
      const uint32_t color = (esp_random() & 1u) ? kRed : kBlue;
      // Roll in from the top even when the screen lies level and gravity is out of plane.
      balls[ballCount] = {x, 0, 0, 0, 0, kLaunchSpeed, color};
      occupied[cellIndex(x, 0)] = ballCount;
      ++ballCount;
      --pendingDrops;
      return;
    }
  }
  // Push a jammed column toward the first free cell, one cell per frame.
  // Every cell above this gap is occupied, so the gap works back to the top.
  for (int cell = kWidth; cell < kPixelCount; ++cell) {
    if (occupied[cell] < 0) {
      const int ballIndex = occupied[cell - kWidth];
      Ball& ball = balls[ballIndex];
      moveBall(ballIndex, ball.x, ball.y + 1);
      ball.offsetY = 0;
      ball.speedY = 0;
      return;
    }
  }
}

void advanceAxis(int ballIndex, bool horizontal) {
  Ball& ball = balls[ballIndex];
  float& offset = horizontal ? ball.offsetX : ball.offsetY;
  float& speed = horizontal ? ball.speedX : ball.speedY;
  const float nextOffset = offset + speed * kTimeStep;
  if (fabsf(nextOffset) < 0.5f) {
    offset = nextOffset;
    return;
  }

  const int direction = nextOffset > 0 ? 1 : -1;
  const int nextX = ball.x + (horizontal ? direction : 0);
  const int nextY = ball.y + (horizontal ? 0 : direction);
  if (isEmpty(nextX, nextY)) {
    moveBall(ballIndex, nextX, nextY);
    offset = nextOffset - direction;
    return;
  }

  offset = direction * 0.49f;
  if (!inside(nextX, nextY)) {
    speed = fabsf(speed) < 0.85f ? 0 : -speed * kBounce;
    return;
  }

  Ball& other = balls[occupied[cellIndex(nextX, nextY)]];
  float& otherSpeed = horizontal ? other.speedX : other.speedY;
  const float relative = speed - otherSpeed;
  if (relative * direction <= 0) {
    return;
  }
  // Equal masses, with a damped rebound along the collision axis.
  const float impulse = relative * (1.0f + kBounce) * 0.5f;
  speed -= impulse;
  otherSpeed += impulse;
  if (fabsf(relative) > 1.4f) {
    // Let balls roll around each other along either screen axis.
    float& sideSpeed = horizontal ? ball.speedY : ball.speedX;
    const int preferred = fabsf(sideSpeed) > 0.25f ?
        (sideSpeed > 0 ? 1 : -1) : (ballIndex % 2 == 0 ? 1 : -1);
    const int sides[] = {preferred, -preferred};
    for (const int side : sides) {
      const int sideX = horizontal ? 0 : side;
      const int sideY = horizontal ? side : 0;
      if (isEmpty(ball.x + sideX, ball.y + sideY) && isEmpty(nextX + sideX, nextY + sideY)) {
        sideSpeed = side * fmaxf(fabsf(sideSpeed), 3.5f);
        break;
      }
    }
  }
}

float accelerate(float speed, float acceleration) {
  const float nextSpeed = (speed + acceleration * kTimeStep) * kRollingDrag;
  return fmaxf(-kMaxSpeed, fminf(kMaxSpeed, nextSpeed));
}

void stepPhysics() {
  const float across = sensorAddress == 0 ? 0 : tilt(rightAxis) * kAcceleration;
  const float down = sensorAddress == 0 ? kAcceleration : tilt(downAxis) * kAcceleration;
  for (int i = 0; i < ballCount; ++i) {
    const int index = reverseOrder ? ballCount - 1 - i : i;
    Ball& ball = balls[index];
    ball.speedX = accelerate(ball.speedX, across);
    ball.speedY = accelerate(ball.speedY, down);
    advanceAxis(index, true);
    advanceAxis(index, false);
  }
  reverseOrder = !reverseOrder;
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

void render() {
  pixels.clear();
  if (mappingTest) {
    for (int i = 0; i < 3; ++i) {
      pixels.setPixelColor(pixelIndex(i, 0), kGreen);
      pixels.setPixelColor(pixelIndex(kWidth - 1, i), kBlue);
    }
    pixels.setPixelColor(pixelIndex(0, kHeight - 1), kRed);
  } else {
    for (int i = 0; i < ballCount; ++i) {
      const Ball& ball = balls[i];
      pixels.setPixelColor(pixelIndex(ball.x, ball.y), ball.color);
    }
  }
  pixels.show();
}

void printControls() {
  Serial.println("m: mapping test on/off; 1/2: rows straight/zigzag; 3/4: columns straight/zigzag");
  Serial.println("x/y: mirror matrix; r then d: calibrate tilt; c: clear balls; ?: sensor status");
  Serial.println("Test: green top left, blue top right, red bottom left.");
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
  pixels.begin();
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
  Serial.println(radioReady ? "Ball receiver ready" : "ESP-NOW setup failed");
  printControls();
}

void loop() {
  if (radioReady) {
    receiveDrops();
  }
  readControls();
  const uint32_t now = millis();
  if (now - lastFrameAt >= kFrameMs) {
    lastFrameAt += kFrameMs;
    if (now - lastFrameAt >= kFrameMs) {
      lastFrameAt = now;
    }
    updateSensor(now);
    stepPhysics();
    spawnBall();
    render();
  }
  delay(1);
}
