// ESP32-C3 SuperMini, Arduino ESP32 core 3.x or later, Adafruit NeoPixel.
// GPIO4 = SDA, GPIO5 = SCL, GPIO6 = 74AHCT125 input.
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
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
constexpr uint8_t kRed = 32;         // Raw PWM value, out of 255.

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
bool sensorWarningPrinted = false;
uint8_t sensorReadErrors = 0;
uint32_t nextSensorAttempt = 0;
float gravityX = 0;
float gravityY = 0;
// Axis numbers +/-1 and +/-2 mean sensor X and Y, including direction.
int8_t rightAxis = -1;
int8_t downAxis = 2;
int8_t calibrationRight = 0;

constexpr uint32_t kFrameMs = 20;
constexpr float kTimeStep = kFrameMs / 1000.0f;
constexpr float kAcceleration = 36.0f;
constexpr float kMaxSpeed = 14.0f;
constexpr float kDrag = 0.965f;
constexpr float kBounce = 0.2f;
static_assert(kMaxSpeed * kTimeStep < 0.5f, "Physics step may skip a cell");

struct Ball {
  int x;
  int y;
  float offsetX;
  float offsetY;
  float speedX;
  float speedY;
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

bool readGravity(uint8_t address, float& x, float& y) {
  uint8_t data[4];
  if (!readMpu(address, 0x3B, data, sizeof(data))) {
    return false;
  }
  const int16_t rawX = static_cast<int16_t>((uint16_t(data[0]) << 8) | data[1]);
  const int16_t rawY = static_cast<int16_t>((uint16_t(data[2]) << 8) | data[3]);
  // A stationary accelerometer measures proper acceleration, opposite gravity.
  x = -rawX / 16384.0f;
  y = -rawY / 16384.0f;
  return true;
}

void updateSensor(uint32_t now) {
  if (sensorAddress == 0) {
    if (static_cast<int32_t>(now - nextSensorAttempt) < 0) {
      return;
    }
    nextSensorAttempt = now + 1000;
    for (const uint8_t address : kMpuAddresses) {
      uint8_t who;
      // WHO_AM_I is 0x68 at either address. Wake the sensor, enable its filter and select +/-2 g.
      if (readMpu(address, 0x75, &who, 1) && who == 0x68 &&
          writeMpu(address, 0x6B, 0x01) && writeMpu(address, 0x1A, 0x03) &&
          writeMpu(address, 0x1C, 0x00) && readGravity(address, gravityX, gravityY)) {
        sensorAddress = address;
        sensorReadErrors = 0;
        sensorWarningPrinted = false;
        Serial.printf("MPU6050 ready at 0x%02X.\n", unsigned(address));
        return;
      }
    }
    if (!sensorWarningPrinted) {
      Serial.println("MPU6050 unavailable. Check SDA GPIO4, SCL GPIO5 and power. Motion paused.");
      sensorWarningPrinted = true;
    }
    return;
  }

  float x, y;
  if (!readGravity(sensorAddress, x, y)) {
    if (++sensorReadErrors == 3) {
      sensorAddress = 0;
      nextSensorAttempt = now;
      Serial.println("MPU6050 connection lost. Motion paused.");
      sensorWarningPrinted = true;
    }
    return;
  }
  sensorReadErrors = 0;
  gravityX += (x - gravityX) * 0.23f;
  gravityY += (y - gravityY) * 0.23f;
}

int axisNumber(int8_t axis) {
  return axis < 0 ? -axis : axis;
}

float tilt(int8_t axis) {
  constexpr float kDeadZone = 0.06f;
  const float component = axisNumber(axis) == 1 ? gravityX : gravityY;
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
  // Scan out from the top center. A blocked top row leaves the drop queued.
  for (int i = 0; i < kWidth; ++i) {
    const int offset = (i + 1) / 2;
    const int x = kWidth / 2 + (i % 2 == 0 ? offset : -offset);
    if (isEmpty(x, 0)) {
      balls[ballCount] = {x, 0, 0, 0, 0, 0};
      occupied[cellIndex(x, 0)] = ballCount;
      ++ballCount;
      --pendingDrops;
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
    occupied[cellIndex(ball.x, ball.y)] = -1;
    ball.x = nextX;
    ball.y = nextY;
    occupied[cellIndex(ball.x, ball.y)] = ballIndex;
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
  if (relative * direction > 0) {
    // Equal masses, with a damped rebound along the collision axis.
    const float impulse = relative * (1.0f + kBounce) * 0.5f;
    speed -= impulse;
    otherSpeed += impulse;
  }
  if (!horizontal && fabsf(relative) > 1.4f) {
    // A ball can roll off the side of another ball if both cells are open.
    const int preferred = fabsf(ball.speedX) > 0.25f ?
        (ball.speedX > 0 ? 1 : -1) : (ballIndex % 2 == 0 ? 1 : -1);
    const int sides[] = {preferred, -preferred};
    for (const int side : sides) {
      if (isEmpty(ball.x + side, ball.y) && isEmpty(ball.x + side, nextY)) {
        ball.speedX = side * fmaxf(fabsf(ball.speedX), 3.5f);
        break;
      }
    }
  }
}

float accelerate(float speed, float acceleration) {
  const float nextSpeed = (speed + acceleration * kTimeStep) * kDrag;
  return fmaxf(-kMaxSpeed, fminf(kMaxSpeed, nextSpeed));
}

void stepPhysics() {
  if (sensorAddress == 0) {
    return;
  }
  const float across = tilt(rightAxis) * kAcceleration;
  const float down = tilt(downAxis) * kAcceleration;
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
      pixels.setPixelColor(pixelIndex(i, 0), 0, kRed, 0);
      pixels.setPixelColor(pixelIndex(kWidth - 1, i), 0, 0, kRed);
    }
    pixels.setPixelColor(pixelIndex(0, kHeight - 1), kRed, 0, 0);
  } else {
    for (int i = 0; i < ballCount; ++i) {
      pixels.setPixelColor(pixelIndex(balls[i].x, balls[i].y), kRed, 0, 0);
    }
  }
  pixels.show();
}

void printControls() {
  Serial.println("m: mapping test on/off; 1/2: rows straight/zigzag; 3/4: columns straight/zigzag");
  Serial.println("x/y: mirror matrix; r then d: calibrate tilt; c: clear balls; ?: sensor status");
  Serial.println("Test: green top left, blue top right, red bottom left.");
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
    Serial.println("Connect the MPU6050 before calibrating tilt.");
    return;
  }
  const bool useX = fabsf(gravityX) >= fabsf(gravityY);
  const float component = useX ? gravityX : gravityY;
  if (fabsf(component) < 0.38f) {
    Serial.println("Hold the edge lower and send the command again.");
    return;
  }
  const int8_t axis = (useX ? 1 : 2) * (component > 0 ? 1 : -1);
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
        if (sensorAddress == 0) {
          Serial.println("MPU6050 unavailable. Check SDA GPIO4, SCL GPIO5 and power.");
        } else {
          Serial.printf("MPU6050 at 0x%02X. Tilt right=%+.2f down=%+.2f\n",
                        unsigned(sensorAddress), tilt(rightAxis), tilt(downAxis));
        }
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
      if ((a == 1 && b == 2) || (a == 2 && b == 1)) {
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
