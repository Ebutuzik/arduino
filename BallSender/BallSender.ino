// ESP32-C3 SuperMini, Arduino ESP32 core 3.x or later.
// Button between GPIO3 and GND. Red LED from GPIO4 through 330 ohms to GND.
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_random.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string.h>

enum class Profile : uint8_t { RED = 1, BLUE = 2 };

// Select Profile::RED or Profile::BLUE before uploading to each remote.
#ifndef BALL_PROFILE
#define BALL_PROFILE Profile::BLUE
#endif

constexpr uint8_t kButtonPin = 3;
constexpr uint8_t kLedPin = 4;
constexpr uint32_t kDebounceMs = 12;

// Keep the channel and packet format identical in both sketches.
constexpr uint8_t kChannel = 1;
constexpr uint8_t kBroadcast[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint32_t kMagic = 0x42414C32;  // BAL2: explicit color in drops and ACKs.
constexpr uint8_t kDrop = 1;
constexpr uint8_t kAck = 2;
constexpr uint8_t kAccepted = 1;
constexpr uint8_t kFull = 2;
constexpr uint32_t kRetryMs = 90;
constexpr uint8_t kMaxAttempts = 6;
constexpr uint8_t kMaxQueued = 64;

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

QueueHandle_t replies = nullptr;
bool radioReady = false;
uint32_t radioSession = 0;
RadioPacket inFlight = {};
uint8_t queuedReleases = 0;
uint8_t attempts = 0;
bool awaitingAck = false;
uint32_t lastAttemptAt = 0;

bool rawPressed = false;
bool stablePressed = false;
uint32_t rawChangedAt = 0;

void onReceive(const esp_now_recv_info_t*, const uint8_t* data, int length) {
  if (length != static_cast<int>(sizeof(RadioPacket))) {
    return;
  }
  RadioPacket packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic == kMagic && packet.kind == kAck && packet.profile == BALL_PROFILE &&
      (packet.result == kAccepted || packet.result == kFull)) {
    // The Wi-Fi callback runs in a separate task. Leave logging and retries to loop().
    xQueueSend(replies, &packet, 0);
  }
}

bool startRadio() {
  replies = xQueueCreate(8, sizeof(RadioPacket));
  if (replies == nullptr || !WiFi.mode(WIFI_STA)) {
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
  if (esp_now_add_peer(&peer) != ESP_OK ||
      esp_now_register_recv_cb(onReceive) != ESP_OK) {
    return false;
  }
  radioSession = esp_random();
  return true;
}

void updateButton(uint32_t now) {
  const bool pressed = digitalRead(kButtonPin) == LOW;
  if (pressed != rawPressed) {
    rawPressed = pressed;
    rawChangedAt = now;
  }
  if (pressed == stablePressed || now - rawChangedAt < kDebounceMs) {
    return;
  }

  stablePressed = pressed;
  digitalWrite(kLedPin, pressed ? HIGH : LOW);
  if (pressed) {
    return;
  }
  if (radioReady && queuedReleases < kMaxQueued) {
    ++queuedReleases;
  } else {
    Serial.println("Release could not be queued");
  }
}

void updateRadio(uint32_t now) {
  RadioPacket reply;
  while (xQueueReceive(replies, &reply, 0) == pdTRUE) {
    if (awaitingAck && reply.session == inFlight.session &&
        reply.sequence == inFlight.sequence) {
      awaitingAck = false;
      Serial.println(reply.result == kAccepted ? "Ball accepted" : "Screen full");
    }
  }

  if (!awaitingAck) {
    if (queuedReleases == 0) {
      return;
    }
    --queuedReleases;
    inFlight = {kMagic, radioSession, inFlight.sequence + 1, kDrop, 0, BALL_PROFILE, 0};
    attempts = 0;
    awaitingAck = true;
  }
  if (attempts != 0 && now - lastAttemptAt < kRetryMs) {
    return;
  }
  if (attempts == kMaxAttempts) {
    awaitingAck = false;
    Serial.println("No ACK from the screen");
    return;
  }

  lastAttemptAt = now;
  ++attempts;
  esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(&inFlight), sizeof(inFlight));
}

void setup() {
  pinMode(kButtonPin, INPUT_PULLUP);
  pinMode(kLedPin, OUTPUT);
  digitalWrite(kLedPin, LOW);
  Serial.begin(115200);
  Serial.println(BALL_PROFILE == Profile::RED ? "Profile: RED" : "Profile: BLUE");
  radioReady = startRadio();
  Serial.println(radioReady ? "Ball sender ready" : "ESP-NOW setup failed");
}

void loop() {
  const uint32_t now = millis();
  updateButton(now);
  if (radioReady) {
    updateRadio(now);
  }
  delay(1);
}
