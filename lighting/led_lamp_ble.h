#pragma once

// BLE operations belong to the shared mapper task. Never hold either
// spinlock across a BLE call.
static bool lightingCarRgb(uint8_t rgb[3]);

struct LedLampPeer {
  char address[18] = {};
  char name[24] = {};
};

static LedLampPeer ledLampPeers[6];
static uint8_t ledLampCount = 0;
static char ledLampAddress[18] = {};
static const char *ledLampState = "idle";

struct LedLampLink {
  BLEClient *client = nullptr;
  BLERemoteCharacteristic *output = nullptr;
  char address[18] = {};
  uint32_t retryAt = 0;
  uint32_t sentAt = 0;
  uint8_t lastRgb[3] = {};
  bool sent = false;
  bool melkProtocol = false;
};

static LedLampLink ledLampLink;

static void ledLampLoad() {
  bool found = false;
  if (!nvsCheckedReadBlob("s3xyreg", "ledLamp", ledLampAddress, sizeof(ledLampAddress), found)) {
    ledLampAddress[0] = 0;
  } else if (!found) {
    // The currently connected controller is MELK-OA10 03.
    strcpy(ledLampAddress, "be:69:7d:0b:51:0b");
  } else if (ledLampAddress[17] != 0 || strlen(ledLampAddress) != 17) {
    ledLampAddress[0] = 0;
  }
}

static bool ledLampDiscover(const char *address, const char *name) {
  if (strncasecmp(name, "LEDDMX", 6) && strncasecmp(name, "LED DMX", 7) &&
      strncasecmp(name, "MELK", 4)) return false;
  LedLampPeer peer;
  snprintf(peer.address, sizeof(peer.address), "%s", address);
  snprintf(peer.name, sizeof(peer.name), "%s", name);
  portENTER_CRITICAL(&s3xyMux);
  uint8_t index = 0;
  while (index < ledLampCount && !s3xyAddressEquals(address, ledLampPeers[index].address)) ++index;
  if (index < sizeof(ledLampPeers) / sizeof(ledLampPeers[0])) {
    ledLampPeers[index] = peer;
    if (index == ledLampCount) ++ledLampCount;
  }
  portEXIT_CRITICAL(&s3xyMux);
  return true;
}

static bool ledLampSelect(const char *address) {
  char selected[sizeof(ledLampAddress)] = {};
  if (address[0]) {
    portENTER_CRITICAL(&s3xyMux);
    for (uint8_t i = 0; i < ledLampCount; ++i) {
      if (s3xyAddressEquals(address, ledLampPeers[i].address)) {
        memcpy(selected, ledLampPeers[i].address, sizeof(selected));
        break;
      }
    }
    portEXIT_CRITICAL(&s3xyMux);
    if (!selected[0]) return false;
  }
  if (!nvsCheckedWriteBlob("s3xyreg", "ledLamp", selected, sizeof(selected))) return false;
  portENTER_CRITICAL(&s3xyMux);
  memcpy(ledLampAddress, selected, sizeof(selected));
  ledLampState = "idle";
  portEXIT_CRITICAL(&s3xyMux);
  return true;
}

static void ledLampStats(JsonWriterArduino &jw, String &json) {
  LedLampPeer peers[6];
  char address[sizeof(ledLampAddress)];
  portENTER_CRITICAL(&s3xyMux);
  memcpy(address, ledLampAddress, sizeof(address));
  const char *state = ledLampState;
  const uint8_t count = ledLampCount;
  memcpy(peers, ledLampPeers, count * sizeof(LedLampPeer));
  portEXIT_CRITICAL(&s3xyMux);
  jw.string("lampAddress", s3xyJsonEscape(address));
  jw.string("lampState", state);
  jw.beginArray("lampResults");
  for (uint8_t i = 0; i < count; ++i) {
    if (i) json += ',';
    JsonWriterArduino row(json);
    row.string("name", s3xyJsonEscape(peers[i].name));
    row.string("address", s3xyJsonEscape(peers[i].address));
    row.finish();
  }
  jw.endArray();
}

static bool ledLampSelected(const char *state = nullptr) {
  portENTER_CRITICAL(&s3xyMux);
  const bool active = s3xyBluetoothEnabled && !s3xyRuntimeStopRequested &&
                      s3xyAddressEquals(ledLampAddress, ledLampLink.address);
  if (active && state) ledLampState = state;
  portEXIT_CRITICAL(&s3xyMux);
  return active;
}

static void ledLampDisconnect() {
  auto &link = ledLampLink;
  link.output = nullptr;
  link.sent = false;
  if (link.client && link.client->isConnected()) {
    link.client->disconnect();
    vTaskDelay(pdMS_TO_TICKS(S3XY_DISCONNECT_SETTLE_MS));
  }
}

static bool ledLampConnect() {
  auto &link = ledLampLink;
  if (s3xyConnectedCount() >= CONFIG_BT_NIMBLE_MAX_CONNECTIONS) {
    ledLampSelected("full");
    return false;
  }
  if (!ledLampSelected("connecting")) return false;
  // Scan first so an unplugged strip never causes a full connection timeout.
  const bool found = s3xyScanTarget(link.address, 1, -1);
  if (found && s3xyTarget && ledLampSelected()) {
    if (!link.client) {
      link.client = BLEDevice::createClient();
      s3xyLastCreatedClient = link.client;
    }
    if (link.client && link.client->connectTimeout(s3xyTarget, 3000)) {
      // The Arduino client caches services across connections, even on rebind.
      link.client->getServices();
      link.melkProtocol = strncasecmp(s3xyTarget->getName().c_str(), "MELK", 4) == 0;
      const uint16_t serviceId = link.melkProtocol ? 0xfff0u : 0xffe0u;
      const uint16_t characteristicId = link.melkProtocol ? 0xfff3u : 0xffe1u;
      auto *service = link.client->getService(BLEUUID(serviceId));
      auto *output = service ? service->getCharacteristic(BLEUUID(characteristicId)) : nullptr;
      if (output && (output->canWrite() || output->canWriteNoResponse())) link.output = output;
    }
  }
  s3xyClearTarget();
  if (link.output && ledLampSelected("waiting")) return true;
  ledLampSelected(link.client && link.client->isConnected() ? "unsupported" : "offline");
  ledLampDisconnect();
  return false;
}

static void ledLampTick() {
  auto &link = ledLampLink;
  portENTER_CRITICAL(&s3xyMux);
  const bool changed = strcmp(link.address, ledLampAddress) != 0;
  if (changed) memcpy(link.address, ledLampAddress, sizeof(link.address));
  portEXIT_CRITICAL(&s3xyMux);
  if (changed) {
    ledLampDisconnect();
    link.retryAt = 0;
  }
  if (!link.address[0]) return;
  if (link.output && !link.client->isConnected()) ledLampDisconnect();
  // Wait for a real BODY colour before occupying a BLE connection. Take
  // another snapshot after discovery because the car may change colour then.
  uint8_t rgb[3];
  if (!link.output) {
    if (link.retryAt && int32_t(millis() - link.retryAt) < 0) return;
    if (!lightingCarRgb(rgb)) {
      ledLampSelected("waiting");
      return;
    }
    if (!ledLampConnect()) {
      link.retryAt = millis() + 10000;
      return;
    }
    link.retryAt = 0;
  }

  if (!lightingCarRgb(rgb)) {
    link.sent = false;
    ledLampSelected("waiting");
    return;
  }
  if (link.sent && (memcmp(link.lastRgb, rgb, 3) == 0 || millis() - link.sentAt < 50)) return;
  if (!ledLampSelected()) return;
  uint8_t frame[9];
  if (link.melkProtocol) {
    const uint8_t melk[] = {0x7e, 0x07, 0x05, 0x03,
                            rgb[0], rgb[1], rgb[2], 0x10, 0xef};
    memcpy(frame, melk, sizeof(frame));
  } else {
    const uint8_t ledDmx[] = {0x7b, 0xff, 0x07, rgb[0], rgb[1], rgb[2], 0x00, 0xff, 0xbf};
    memcpy(frame, ledDmx, sizeof(frame));
  }
  if (!link.output->writeValue(frame, sizeof(frame), !link.melkProtocol && link.output->canWrite())) {
    ledLampSelected("failed");
    ledLampDisconnect();
    link.retryAt = millis() + 2000;
    return;
  }
  memcpy(link.lastRgb, rgb, 3);
  link.sentAt = millis();
  link.sent = true;
  ledLampSelected("sent");
}
