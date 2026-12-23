#pragma once

// BLE operations belong to the shared mapper task. Never hold either
// spinlock across a BLE call.
static bool lightingCarRgb(uint8_t rgb[3], uint8_t &brightness, uint32_t *changes,
                           uint8_t *carPct = nullptr);
static constexpr char LED_DMX_034D[] = "25:07:10:00:03:4d";
static constexpr char MELK_OA10[] = "be:69:7d:0b:51:0b";

struct LedLampPeer {
  char address[18] = {};
  char name[24] = {};
};

static LedLampPeer ledLampPeers[6];
static uint8_t ledLampCount = 0;
static char ledLampAddress[18] = {};
static const char *ledLampState = "idle";
static uint32_t ledLampBrightnessWrites = 0;
static uint32_t ledLampBrightnessChanges = 0;
static uint8_t ledLampBrightnessPct = 0;
static uint8_t ledLampRhythmGainPct = 100;
static uint8_t ledLampMaxBrightness = 100;

// The 034D car capture has a full-scale hue sweep with constant D4. Its
// variable speed is a proxy for the beat, not a measured light level.
struct LedLampRhythm {
  uint8_t previous[3] = {};
  uint8_t brightness = 0;
  uint32_t sampledAt = 0;
  uint32_t movedAt = 0;
  uint32_t fastAt = 0;
  bool fast = false;
  bool active = false;
  uint8_t gain = 100;

  uint8_t update(const uint8_t rgb[3], uint8_t level, uint32_t now) {
    const uint32_t elapsed = now - sampledAt;
    const bool sweep = (rgb[0] == 255 || rgb[1] == 255 || rgb[2] == 255) &&
                       (!rgb[0] || !rgb[1] || !rgb[2]);
    if (!sweep || !level) {
      *this = {};
      return 100;
    }
    unsigned delta = 0;
    for (unsigned i = 0; i < 3; ++i) {
      delta += abs(int(rgb[i]) - int(previous[i]));
    }
    // A real dimmer change, a manual colour jump or a stalled mapper takes
    // precedence. Require two fast samples before enabling the envelope.
    if (brightness != level || !elapsed || elapsed > 120 || delta > 120) {
      *this = {};
    } else {
      if (delta) movedAt = now;
      if (fast && now - fastAt > 120) fast = false;
      if (delta >= 5 && delta * 5 >= elapsed) {
        if (fast) active = true;
        fast = true;
        fastAt = now;
      }
      if (active && now - movedAt > 200) {
        // Restore steady illumination when the car stops streaming.
        const unsigned restored = gain + elapsed / 4;
        gain = restored < 100 ? restored : 100;
        if (gain == 100) active = false;
      } else if (active) {
        // 16–20 counts per 20 ms on strong beats, 1 per 50–67 ms at rest.
        const unsigned target = delta <= 1 ? 30 : 30 + delta * 80 / elapsed;
        const unsigned release = gain > 30 + elapsed / 3 ? gain - elapsed / 3 : 30;
        gain = target > release ? (target > 100 ? 100 : target) : release;
      }
    }
    memcpy(previous, rgb, sizeof(previous));
    brightness = level;
    sampledAt = now;
    return gain;
  }
};

struct LedLampLink {
  BLEClient *client = nullptr;
  BLERemoteCharacteristic *output = nullptr;
  char address[18] = {};
  uint32_t retryAt = 0;
  uint32_t sentAt = 0;
  uint8_t lastRgb[3] = {};
  bool sent = false;
  bool brightnessPending = false;
  uint8_t lastPercent = 0;
  bool melkProtocol = false;
  LedLampRhythm rhythm;
};

static LedLampLink ledLampLink;

static void ledLampLoad() {
  bool found = false;
  if (!nvsCheckedReadBlob("s3xyreg", "ledLamp", ledLampAddress, sizeof(ledLampAddress), found)) {
    ledLampAddress[0] = 0;
  } else if (!found) {
    strcpy(ledLampAddress, LED_DMX_034D);
  } else if (ledLampAddress[17] != 0 || strlen(ledLampAddress) != 17) {
    ledLampAddress[0] = 0;
  }
  uint8_t maximum = 100;
  found = false;
  if (nvsCheckedReadBlob("s3xyreg", "lampMax", &maximum, sizeof(maximum), found) &&
      found && maximum <= 100u) {
    ledLampMaxBrightness = maximum;
  } else {
    ledLampMaxBrightness = 100;
  }
}

static bool ledLampSetMaxBrightness(uint8_t maximum) {
  if (maximum > 100u ||
      !nvsCheckedWriteBlob("s3xyreg", "lampMax", &maximum, sizeof(maximum))) return false;
  portENTER_CRITICAL(&s3xyMux);
  ledLampMaxBrightness = maximum;
  portEXIT_CRITICAL(&s3xyMux);
  return true;
}

static uint8_t ledLampGetMaxBrightness() {
  portENTER_CRITICAL(&s3xyMux);
  const uint8_t maximum = ledLampMaxBrightness;
  portEXIT_CRITICAL(&s3xyMux);
  return maximum;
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
  if (s3xyAddressEquals(address, LED_DMX_034D) || s3xyAddressEquals(address, MELK_OA10)) {
    strcpy(selected, address);
  } else if (address[0]) {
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
  const uint32_t brightnessWrites = ledLampBrightnessWrites;
  const uint32_t brightnessChanges = ledLampBrightnessChanges;
  const uint8_t gain = ledLampRhythmGainPct;
  const uint8_t percent = ledLampBrightnessPct;
  const uint8_t count = ledLampCount;
  memcpy(peers, ledLampPeers, count * sizeof(LedLampPeer));
  portEXIT_CRITICAL(&s3xyMux);
  jw.string("lampAddress", s3xyJsonEscape(address));
  jw.string("lampState", state);
  uint8_t carRgb[3], brightness, carPct = 0;
  uint32_t changes;
  if (lightingCarRgb(carRgb, brightness, &changes, &carPct)) {
    jw.u32("lampCarBrightness", brightness);
    jw.u32("lampCarBrightnessPct", carPct);
    jw.u32("lampCarBrightnessChanges", changes);
  }
  jw.u32("lampBrightnessWrites", brightnessWrites);
  jw.u32("lampBrightnessChanges", brightnessChanges);
  jw.u32("lampRhythmGainPct", gain);
  jw.u32("lampMaxBrightness", ledLampGetMaxBrightness());
  if (brightnessWrites) jw.u32("lampLastBrightnessPct", percent);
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
  link.rhythm = {};
  link.sent = false;
  link.brightnessPending = false;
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
      link.melkProtocol = s3xyAddressEquals(link.address, MELK_OA10) ||
                          strncasecmp(s3xyTarget->getName().c_str(), "MELK", 4) == 0;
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

// Move the RGB peak into the dimmer so fades encoded in either the colour
// channels or BODY byte 4 drive the same LEDDMX brightness command.
static uint8_t ledLampDmxLevel(uint8_t rgb[3], uint8_t brightness) {
  uint8_t peak = rgb[0];
  if (rgb[1] > peak) peak = rgb[1];
  if (rgb[2] > peak) peak = rgb[2];
  if (!peak) return 0;
  const uint32_t intensity = uint32_t(peak) * brightness;
  for (unsigned i = 0; i < 3; ++i) {
    rgb[i] = (uint16_t(rgb[i]) * 255u + peak / 2u) / peak;
  }
  constexpr uint32_t fullScale = 255u * 255u;
  return (intensity * 100u + fullScale / 2u) / fullScale;
}

// Car slider 10% → 10% of the cross-link cap; car 100% → full cap (ledLampMax).
static uint8_t ledLampLinkedPct(uint8_t carPct) {
  const uint8_t maximum = ledLampGetMaxBrightness();
  return (uint16_t(carPct) * maximum + 99u) / 100u;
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
  uint8_t brightness, carPct;
  if (!link.output) {
    if (link.retryAt && int32_t(millis() - link.retryAt) < 0) return;
    if (!lightingCarRgb(rgb, brightness, nullptr, &carPct)) {
      ledLampSelected("waiting");
      return;
    }
    if (!ledLampConnect()) {
      link.retryAt = millis() + 10000;
      return;
    }
    link.retryAt = 0;
  }

  // The mapper runs every 20 ms. Drop superseded samples instead of queuing
  // old music frames behind a slow write or a reconnect.
  if (!lightingCarRgb(rgb, brightness, nullptr, &carPct)) {
    link.rhythm = {};
    link.sent = false;
    link.brightnessPending = false;
    ledLampSelected("waiting");
    return;
  }
  if (link.sent && millis() - link.sentAt < 20u) return;
  if (!ledLampSelected()) return;
  uint8_t frame[9];
  uint8_t percent = 0;
  uint8_t gain = 100;
  bool sendBrightness = false;
  const uint8_t linked = ledLampLinkedPct(carPct);
  if (link.melkProtocol) {
    const uint8_t level = (uint16_t(linked) * 255u + 50u) / 100u;
    for (unsigned i = 0; i < 3; ++i) rgb[i] = (uint16_t(rgb[i]) * level + 127u) / 255u;
    if (link.sent && memcmp(link.lastRgb, rgb, 3) == 0) return;
    const uint8_t melk[] = {0x7e, 0x07, 0x05, 0x03,
                            rgb[0], rgb[1], rgb[2], 0x10, 0xef};
    memcpy(frame, melk, sizeof(frame));
  } else {
    if (s3xyAddressEquals(link.address, LED_DMX_034D)) {
      // Forward the car colour wheel verbatim. D4 follows the car slider via
      // linked%; hue speed still drives the beat envelope on top of that cap.
      percent = linked;
      if (!rgb[0] && !rgb[1] && !rgb[2]) percent = 0;
      gain = link.rhythm.update(rgb, percent, millis());
    } else {
      const uint8_t scaled = (uint16_t(carPct) * 255u + 50u) / 100u;
      percent = ledLampDmxLevel(rgb, scaled);
      percent = (uint16_t(percent) * ledLampGetMaxBrightness() + 99u) / 100u;
    }
  }
  if (!link.melkProtocol) {
    // Beat envelope sits on the car-linked ceiling so rhythm stays in range.
    percent = (percent * gain + 99u) / 100u;
    // At zero intensity keep the last hue so a black beat takes just one
    // dimmer write. A new link starts with black if the car is already dark.
    if (!percent && !link.sent) memset(rgb, 0, 3);
    const bool colorChanged = !link.sent || (percent && memcmp(link.lastRgb, rgb, 3) != 0);
    // Colour can reset the dimmer. Reserve the following BLE tick for 0x01
    // even when the hue keeps changing. Never queue an old music sample.
    sendBrightness = link.brightnessPending || !colorChanged;
    if (sendBrightness) {
      if (!link.brightnessPending && percent == link.lastPercent) return;
      const uint8_t step = uint16_t(percent) * 32u / 100u;
      const uint8_t level[] = {0x7b, 0xff, 0x01, step, percent, 0x00, 0xff, 0xff, 0xbf};
      memcpy(frame, level, sizeof(frame));
    } else {
      const uint8_t color[] = {0x7b, 0xff, 0x07, rgb[0], rgb[1], rgb[2], 0x00, 0xff, 0xbf};
      memcpy(frame, color, sizeof(frame));
    }
  }
  if (!link.output->writeValue(frame, sizeof(frame), !link.output->canWriteNoResponse())) {
    ledLampSelected("failed");
    ledLampDisconnect();
    link.retryAt = millis() + 2000;
    return;
  }
  if (sendBrightness) {
    link.lastPercent = percent;
    link.brightnessPending = false;
    portENTER_CRITICAL(&s3xyMux);
    if (ledLampBrightnessWrites && ledLampBrightnessPct != percent) ++ledLampBrightnessChanges;
    ledLampBrightnessPct = percent;
    ledLampRhythmGainPct = gain;
    ++ledLampBrightnessWrites;
    portEXIT_CRITICAL(&s3xyMux);
  } else {
    memcpy(link.lastRgb, rgb, 3);
    link.brightnessPending = !link.melkProtocol;
  }
  link.sentAt = millis();
  link.sent = true;
  ledLampSelected("sent");
}
