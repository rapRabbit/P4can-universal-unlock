#pragma once
// ─────────────────────────────────────────────────────────────
// 灯光桥接层 —— 让「更多功能」固件用上作者 v3.35.8 官方 lighting 模块。
//
// 算法接口保持兼容；目标工程继续保留 universal 版的 AP 安全门控参数。
// 这里用作者的完整运行时（lighting_runtime.h + lighting_strobe.h + lighting_web.h）
// 替换我们自己写的 feifan_lighting.h。为了不动「更多」页的 q1a/q1b 兼容层与诊断 JSON，本文件
// 把旧的 ffLight* 符号全部转发到作者模块的状态与函数。
//
// 本文件在 web_api.h / feifan_api.h 顶部被包含，必须在 can_runtime.h、
// web_api.h 之前，且依赖 stateMux / canTxBarrierState / nagCtx 等已定义。
// ─────────────────────────────────────────────────────────────
#include "lighting_runtime.h"
// 注意：不 include 作者的 lighting_web.h。它的 httpLightingUpdate 依赖
// web_api.h 后文才定义的 httpBoolArg()，而本头在 web_api.h 顶部被包含。
// 这里自己实现同名 HTTP handler，JSON 字段与「更多」页完全对齐。

// ── 旧布尔解析（与 httpBoolArg 语义一致，严格别名）─────────────
static inline bool ffLightHttpBool(const char *name, bool &out) {
  if (!server.hasArg(name)) return false;
  const String v = server.arg(name);
  if (v == "1" || v == "true" || v == "on")  { out = true;  return true; }
  if (v == "0" || v == "false" || v == "off") { out = false; return true; }
  return false;
}

// ── 旧符号 → 作者状态 兼容映射 ─────────────────────────────────
// 这些变量是 feifan_super3can.h（q1a/q1b）与诊断 JSON 读取的。
static inline bool ffLightApGet()      { return lightingPermission; }
static inline bool ffLightStrobeGet()  { return lightingHighStrobePermission; }
static inline bool ffLightRearFogGet() { return lightingRearFogPermission; }
static inline uint8_t ffLightBrakeModeGet() { return lightingBrakeMode; }

// 旧代码里 ffLightAp / ffLightStrobe / ffLightRearFog 是「变量」，被直接读写。
// 作者模块把它们改成 lightingSettingsSave 统一写入。这里用宏把旧变量访问
// 映射到作者状态，保证 feifan_super3can.h 的 `return ffLightStrobe;` 等照常编译。
#define ffLightAp           lightingPermission
#define ffLightStrobe       lightingHighStrobePermission
#define ffLightRearFog      lightingRearFogPermission
#define ffLightBrakeMode    lightingBrakeMode

// 旧 load/task/observe 直接映射到作者实现。
static inline void ffLightLoad() { lightingSettingsLoad(); }
static inline void ffLightingObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                                     const uint8_t *data, uint32_t epoch, uint32_t ms) {
  lightingObserve(bus, id, dlc, data, epoch, ms);
}
// 作者 lightingTask 与旧 ffLightingTask 都是无限循环 5 ms 任务。
static inline void ffLightingTask(void *arg) { lightingTask(arg); }

// 旧 q1a/q1b 开关写入 → 作者统一 save（保留四项当前值）。
static inline bool ffLightingSetStrobe(bool on) {
  return lightingSettingsSave(lightingPermission, lightingBrakeMode,
                              on, lightingRearFogPermission);
}
static inline bool ffLightingSetHighBeam(bool on) {
  return lightingSettingsSave(on, lightingBrakeMode,
                              lightingHighStrobePermission, lightingRearFogPermission);
}

// 0x249 占用判据：作者用 strobe.high.armed || release；旧的还把 AP1 补发算进去。
// 这里对齐作者（作者 runtime 已经把 AP1 补发的让位放在 lightingService 内部）。
static inline bool ffLightStrobeOwns249() {
  portENTER_CRITICAL(&lightingSettingsMux);
  const bool owns = lightingStrobeOwns249(lightingState.strobe);
  portEXIT_CRITICAL(&lightingSettingsMux);
  return owns;
}

// ── 旧诊断 JSON：字段与「更多」页保持一致，值取自作者状态 ──────
static String ffLightingConfigJson() {
  // AP 门控原始量（Lx 同名字段）：AP 强制远光不亮时，第一眼看的就是这三个值。
  portENTER_CRITICAL(&stateMux);
  const bool rawApGate = gateAPActive, rawDasValid = dasAutopilotStateValid;
  const uint8_t rawDasState = dasAutopilotState4;
  const uint32_t rawDasMs = lastDASStatusMillis;
  portEXIT_CRITICAL(&stateMux);
  portENTER_CRITICAL(&lightingSettingsMux);
  const bool ap = lightingPermission;
  const bool strobe = lightingHighStrobePermission;
  const bool fog = lightingRearFogPermission;
  const uint8_t brakeMode = lightingBrakeMode;
  const bool running = lightingState.run.running;
  const bool strobeRunning = lightingState.strobe.high.armed;
  const bool fogRunning = lightingState.strobe.fogEdges != 0u;
  const uint8_t fogEdge = lightingState.strobe.fogEdges;
  // 已按下的第一下（双击串进度）：闪动中显示「再按一下停止」，别让用户以为没反应。
  const uint8_t fogPress = lightingState.strobe.fogPressCount;
  const uint32_t txOk = lightingTxOk, txFail = lightingTxFail;
  const uint32_t hzGapMax = lightingHzGapMaxMs, hzSkips = lightingHzSkips;
  const uint32_t hzFlips = lightingHzFlips, svcBusy = lightingSvcBusy;
  const bool stalkTpl = lightingState.stalk.valid;
  // 远光爆闪的输入源：0x249 真的被拨动过才算拨杆车，否则读 0x3C2 远光按钮。
  const bool highUseButton = lightingHighUsesButton(lightingState.strobe);
  const bool highBtnFrame = lightingHighButtonReady(lightingState.strobe);
  // 无杆车注入计数：区分「手势没触发」和「发了但灯不亮」。
  const uint32_t high3c2Tx = lighting3c2Tx;
  // 氛围闪：开关/颜色/模式/状态 + 车机 0x679 模板是否收到。
  const bool ambEnabled = lightingAmbientEnabled;
  const uint8_t ambPreset = lightingAmbientPreset, ambMode = lightingAmbientMode;
  const uint8_t ambHi = lightingAmbientHi, ambLo = lightingAmbientLo, ambRate = lightingAmbientRate;
  const uint8_t ambColor2 = lightingAmbientColor2;
  const uint32_t ambNow = millis();
  const bool ambActive = lightingAmbientPhaseActivePure(lightingState.ambPhase2,ambNow) ||
                         lightingAmbientPhaseActivePure(lightingState.ambPhase3,ambNow);
  const bool ambCar = lightingState.ambCarValid;
  const uint8_t ambCarD4 = lightingState.ambCarD4, ambBrightPeak = lightingState.ambBrightPeak;
  const uint32_t ambOk = lightingAmbientTxOk, ambFail = lightingAmbientTxFail;
  // AP 强制远光：模板 / 决策写入 / 拨杆边沿 / 补发配额。字段名与 Lx 对齐，
  // 这样两边同一个现象可以直接逐字段比对，不必再靠抓包猜。
  const bool beamBodyValid = lightingState.body.valid &&
                             uint32_t(millis() - lightingState.body.ms) <= 1500u;
  const bool beamTplReady = lightingState.beam5Ms != 0u &&
                            uint32_t(millis() - lightingState.beam5Ms) <= LIGHTING_3F5_FRESH_MS;
  const bool beamLit = lightingState.beamLitNow;
  const uint8_t beam5 = lightingState.beam5, beamD4 = lightingState.beamD4;
  const uint8_t bodyD2 = lightingState.body.valid ? lightingState.body.data[2] : 0u;
  const uint32_t ap3e9Ok = lightingState.ap3e9TxOk, hbEdge = lightingState.hbEdgeCount;
  const uint32_t rearmCnt = lightingState.rearmCount, rearmTo = lightingState.rearmFailCount;
  const bool rearmAct = lightingState.train.left != 0u;
  portEXIT_CRITICAL(&lightingSettingsMux);

  String j = "{";
  j += "\"apForcedHighBeam\":"; j += ap ? "true" : "false";
  j += ",\"highBeamStrobe\":";  j += strobe ? "true" : "false";
  j += ",\"rearFogStrobe\":";   j += fog ? "true" : "false";
  j += ",\"dynamicBrakeMode\":"; j += String((unsigned)brakeMode);
  j += ",\"running\":"; j += running ? "true" : "false";
  j += ",\"apActive\":"; j += lightingApSnapshot(millis()) ? "true" : "false";
  j += ",\"stalkSupported\":"; j += (activeTurnSignalVariant == TURN_SIGNAL_STALK) ? "true" : "false";
  // 远光爆闪是否可用：手势与车型无关，三档全车可用。
  // 面板不用 stalkSupported 判灰，否则 Highland/Juniper 的爆闪开关会被永久置灰。
  j += ",\"highStrobeSupported\":"; j += lightingHighStrobeSupported() ? "true" : "false";
  j += ",\"highTrigMax\":"; j += String((unsigned)LIGHTING_HIGH_TRIG_MAX);
  // 输入源：stalk = 左拨杆（0x249）；button = 方向盘远光按钮（0x3C2 MUX1 d5 bit7）。
  j += ",\"highSource\":\""; j += highUseButton ? "button" : "stalk"; j += "\"";
  // 对应模板帧是否已收到：有杆车看 0x249，无杆车看 0x3C2 MUX1，没有时先显示「等模板」。
  j += ",\"stalkFrame\":"; j += (highUseButton ? highBtnFrame : stalkTpl) ? "true" : "false";
  j += ",\"high3c2Tx\":"; j += String((unsigned long)high3c2Tx);
  j += ",\"strobeRunning\":"; j += strobeRunning ? "true" : "false";
  j += ",\"apRunning\":"; j += running ? "true" : "false";
  j += ",\"fogRunning\":"; j += fogRunning ? "true" : "false";
  j += ",\"fogEdge\":"; j += String((unsigned)fogEdge);
  j += ",\"fogPress\":"; j += String((unsigned)fogPress);
  // 爆闪时长（秒），默认 6，范围 2-15；与开关位域分开存。
  j += ",\"highSec\":"; j += String((unsigned)lightingHighSec);
  j += ",\"fogSec\":"; j += String((unsigned)lightingFogSec);
  j += ",\"secMin\":"; j += String((unsigned)LIGHTING_SEC_MIN);
  j += ",\"secMax\":"; j += String((unsigned)LIGHTING_SEC_MAX);
  // 远光触发方式：0=三连 1=按住 2=二合一。三档对车型一致，只换输入源。
  j += ",\"highTrig\":"; j += String((unsigned)lightingHighTriggerEff());
  // 0x3C2 MUX1 是否已收到：无杆车的远光按钮只有收到它才有信号可读。
  j += ",\"pressSupported\":"; j += lightingSeenVcleftPress ? "true" : "false";
  // 后雾灯触发方式：0=旧手势 1=左滚轮双击（默认）
  j += ",\"fogTrig\":"; j += String((unsigned)lightingFogTrigger);
  // 远光爆闪频率：半周期毫秒，越小越快（40-250，默认 70 ≈ 7.1 Hz）
  j += ",\"highHalf\":"; j += String((unsigned)lightingHighHalfMs);
  j += ",\"highShare\":"; j += String((unsigned)lightingHighShare);
  j += ",\"halfMin\":"; j += String((unsigned)LIGHTING_HIGH_HALF_MIN_MS);
  j += ",\"halfMax\":"; j += String((unsigned)LIGHTING_HIGH_HALF_MAX_MS);
  // 频闪诊断：本次爆闪内的最大翻转间隔 / 被吞掉的半周期数 / 翻转次数。
  // gapMax 正常应≈highHalf（最多多一个 tick）；明显偏大或 skips 增长，
  // 说明 5 ms 任务被抢占或发送被拒，是「闪得不连贯」的直接证据。
  j += ",\"halfGapMax\":"; j += String((unsigned)hzGapMax);
  j += ",\"halfSkips\":"; j += String((unsigned)hzSkips);
  j += ",\"halfFlips\":"; j += String((unsigned)hzFlips);
  j += ",\"svcBusy\":"; j += String((unsigned)svcBusy);
  j += ",\"txOk\":"; j += String((unsigned)txOk);
  j += ",\"txFail\":"; j += String((unsigned)txFail);
  // 转向灯氛围闪
  j += ",\"ambientBlink\":"; j += ambEnabled ? "true" : "false";
  j += ",\"ambientPreset\":"; j += String((unsigned)ambPreset);
  j += ",\"ambientMode\":"; j += String((unsigned)ambMode);
  j += ",\"ambientHi\":"; j += String((unsigned)ambHi);
  j += ",\"ambientLo\":"; j += String((unsigned)ambLo);
  j += ",\"ambientRate\":"; j += String((unsigned)ambRate);
  j += ",\"ambientColor2\":"; j += String((unsigned)ambColor2);
  j += ",\"ambientActive\":"; j += (ambEnabled && ambActive) ? "true" : "false";
  j += ",\"ambientTemplate\":"; j += ambCar ? "true" : "false";
  // 亮度诊断：车机当前 d4 / 车机用过的最大 d4。用来判断「暗」是我们写错值还是车机覆盖。
  j += ",\"ambientCarD4\":"; j += String((unsigned)ambCarD4);
  j += ",\"ledLampMaxBrightness\":"; j += String((unsigned)ledLampGetMaxBrightness());
  j += ",\"ambientBrightPeak\":"; j += String((unsigned)ambBrightPeak);
  j += ",\"ambientTxOk\":"; j += String((unsigned)ambOk);
  j += ",\"ambientTxFail\":"; j += String((unsigned)ambFail);
  // --- AP 强制远光诊断（字段名对齐 Lx 固件）---
  j += ",\"rawApGate\":"; j += rawApGate ? "true" : "false";
  j += ",\"rawDasValid\":"; j += rawDasValid ? "true" : "false";
  j += ",\"rawDasState\":"; j += String((unsigned)rawDasState);
  j += ",\"rawDasMs\":"; j += String((unsigned long)rawDasMs);
  j += ",\"bodyValid\":"; j += beamBodyValid ? "true" : "false";
  j += ",\"highBeamTemplateReady\":"; j += beamTplReady ? "true" : "false";
  j += ",\"beamLit\":"; j += beamLit ? "true" : "false";
  j += ",\"beam5\":"; j += String((unsigned)beam5);
  j += ",\"beamD4\":"; j += String((unsigned)beamD4);
  j += ",\"bodyD2\":"; j += String((unsigned)bodyD2);
  j += ",\"ap3e9TxOk\":"; j += String((unsigned long)ap3e9Ok);
  j += ",\"hbEdge\":"; j += String((unsigned long)hbEdge);
  j += ",\"rearmCount\":"; j += String((unsigned long)rearmCnt);
  j += ",\"rearmTimeout\":"; j += String((unsigned long)rearmTo);
  j += ",\"rearmActive\":"; j += rearmAct ? "true" : "false";
  j += "}";
  return j;
}

// ── HTTP：保留旧处理函数名，逻辑对齐作者 lighting_web.h ─────────
static void httpFfLightingStats() {
  server.send(200, "application/json", "{\"ok\":true," +
              ffLightingConfigJson().substring(1));
}

static void httpFfLightingUpdate() {
  portENTER_CRITICAL(&lightingSettingsMux);
  bool permission = lightingPermission, highStrobe = lightingHighStrobePermission;
  bool rearFog = lightingRearFogPermission; uint8_t mode = lightingBrakeMode;
  bool ambEnabled = lightingAmbientEnabled;
  uint8_t ambPreset = lightingAmbientPreset, ambMode = lightingAmbientMode;
  uint8_t ambHi = lightingAmbientHi, ambLo = lightingAmbientLo, ambRate = lightingAmbientRate;
  uint8_t ambColor2 = lightingAmbientColor2;
  portEXIT_CRITICAL(&lightingSettingsMux);

  // 氛围闪：开关 / 颜色预设(1-7) / 模式(兼容) / 呼吸三参数，可与其它参数一起传。
  const bool hasAmbBlink = server.hasArg("ambientBlink");
  const bool hasAmbPreset = server.hasArg("ambientPreset");
  const bool hasAmbMode = server.hasArg("ambientMode");
  const bool hasAmbHi = server.hasArg("ambientHi");
  const bool hasAmbLo = server.hasArg("ambientLo");
  const bool hasAmbRate = server.hasArg("ambientRate");
  const bool hasAmbColor2 = server.hasArg("ambientColor2");
  const bool hasLedLampMax = server.hasArg("ledLampMaxBrightness");
  uint8_t ledLampMax = 0;
  if (hasLedLampMax) {
    const String value = server.arg("ledLampMaxBrightness");
    const long n = value.toInt();
    if (n < 0 || n > 100 || value != String(n)) {
      server.send(400, "application/json", "{\"error\":\"invalid-led-lamp-max-brightness\"}"); return;
    }
    ledLampMax = (uint8_t)n;
  }
  if (hasAmbBlink && !ffLightHttpBool("ambientBlink", ambEnabled)) {
    server.send(400, "application/json", "{\"error\":\"invalid-ambient-blink\"}"); return;
  }
  if (hasAmbPreset) {
    const String v = server.arg("ambientPreset");
    const long n = v.toInt();
    if (v.length() == 0 || n < 1 || n > (long)LIGHTING_AMBIENT_PRESET_COUNT) {
      server.send(400, "application/json", "{\"error\":\"invalid-ambient-preset\"}"); return;
    }
    ambPreset = (uint8_t)n;
  }
  if (hasAmbMode) {
    const String v = server.arg("ambientMode");
    if (v != "0" && v != "1") {
      server.send(400, "application/json", "{\"error\":\"invalid-ambient-mode\"}"); return;
    }
    ambMode = (uint8_t)v.toInt();
  }
  // 呼吸三参数：最亮 32-255 / 熄灭 0-128 / 频率 50-200（%）。
  if (hasAmbHi) {
    const String v = server.arg("ambientHi");
    const long n = v.toInt();
    if (v.length() == 0 || n < 32 || n > 255) {
      server.send(400, "application/json", "{\"error\":\"invalid-ambient-hi\"}"); return;
    }
    ambHi = (uint8_t)n;
  }
  if (hasAmbLo) {
    const String v = server.arg("ambientLo");
    const long n = v.toInt();
    if (v.length() == 0 || n < 0 || n > 128) {
      server.send(400, "application/json", "{\"error\":\"invalid-ambient-lo\"}"); return;
    }
    ambLo = (uint8_t)n;
  }
  if (hasAmbRate) {
    const String v = server.arg("ambientRate");
    const long n = v.toInt();
    if (v.length() == 0 || n < (long)LIGHTING_AMBIENT_RATE_MIN || n > (long)LIGHTING_AMBIENT_RATE_MAX) {
      server.send(400, "application/json", "{\"error\":\"invalid-ambient-rate\"}"); return;
    }
    ambRate = (uint8_t)n;
  }
  if (hasAmbColor2) {
    const String v = server.arg("ambientColor2");
    const long n = v.toInt();
    if (v.length() == 0 || n < 0 || n > (long)LIGHTING_AMBIENT_PRESET_COUNT) {
      server.send(400, "application/json", "{\"error\":\"invalid-ambient-color2\"}"); return;
    }
    ambColor2 = (uint8_t)n;
  }

  // 时长单独更新：highSec/fogSec 为 2-15 的整数，可与开关一起传，也可单独传。
  const bool hasSec = server.hasArg("highSec") || server.hasArg("fogSec");
  // 远光触发方式：0=三连 1=按住 2=二合一
  bool hasHighTrig = server.hasArg("highTrig");
  uint8_t reqHighTrig = lightingHighTrigger;
  if (hasHighTrig) {
    const String v = server.arg("highTrig");
    const long n = v.toInt();
    if (v.length() == 0 || n < 0 || n > (long)LIGHTING_HIGH_TRIG_MAX) {
      server.send(400, "application/json", "{\"error\":\"invalid-high-trig\"}"); return;
    }
    reqHighTrig = (uint8_t)n;
  }
  // 后雾灯触发方式（二选一）：0=旧手势 1=左滚轮双击
  const bool hasFogTrig = server.hasArg("fogTrig");
  uint8_t reqFogTrig = lightingFogTrigger;
  if (hasFogTrig) {
    const String v = server.arg("fogTrig");
    const long n = v.toInt();
    if (v.length() == 0 || n < 0 || n > 1) {
      server.send(400, "application/json", "{\"error\":\"invalid-fog-trig\"}"); return;
    }
    reqFogTrig = (uint8_t)n;
  }
  // 远光爆闪频率：半周期毫秒，40-250，越小越快。
  const bool hasShare = server.hasArg("highShare");
  uint8_t reqShare = lightingHighShare;
  if(hasShare){
    const String value=server.arg("highShare");
    if(value.length()!=2||value[0]<'0'||value[0]>'9'||value[1]<'0'||value[1]>'9'||value.toInt()<20||value.toInt()>80){
      server.send(400,"application/json","{\"error\":\"invalid-high-share\"}"); return;
    }
    reqShare=(uint8_t)value.toInt();
  }
  const bool hasHalf = server.hasArg("highHalf");
  uint32_t reqHalf = lightingHighHalfMs;
  if (hasHalf) {
    const String v = server.arg("highHalf");
    const long n = v.toInt();
    if (v.length() == 0 || n < (long)LIGHTING_HIGH_HALF_MIN_MS || n > (long)LIGHTING_HIGH_HALF_MAX_MS) {
      server.send(400, "application/json", "{\"error\":\"invalid-high-half\"}"); return;
    }
    reqHalf = (uint32_t)n;
  }
  uint8_t reqHighSec = lightingHighSec, reqFogSec = lightingFogSec;
  if (server.hasArg("highSec")) {
    const String v = server.arg("highSec");
    const long n = v.toInt();
    // 0 = 手动停止（无限闪），2-15 秒。
    if (v.length() == 0 || (n != LIGHTING_SEC_MANUAL && (n < LIGHTING_SEC_MIN || n > LIGHTING_SEC_MAX))) {
      server.send(400, "application/json", "{\"error\":\"invalid-high-sec\"}"); return;
    }
    reqHighSec = (uint8_t)n;
  }
  if (server.hasArg("fogSec")) {
    const String v = server.arg("fogSec");
    const long n = v.toInt();
    if (v.length() == 0 || n < LIGHTING_SEC_MIN || n > LIGHTING_SEC_MAX) {
      server.send(400, "application/json", "{\"error\":\"invalid-fog-sec\"}"); return;
    }
    reqFogSec = (uint8_t)n;
  }
  if (!server.hasArg("apForcedHighBeam") && !server.hasArg("highBeamStrobe")
      && !server.hasArg("rearFogStrobe") && !server.hasArg("dynamicBrakeMode")
      && !hasSec && !hasHighTrig && !hasFogTrig && !hasHalf && !hasShare
      && !hasAmbBlink && !hasAmbPreset && !hasAmbMode
      && !hasAmbHi && !hasAmbLo && !hasAmbRate && !hasAmbColor2 && !hasLedLampMax) {
    server.send(400, "application/json", "{\"error\":\"no-setting\"}"); return;
  }
  if (server.hasArg("apForcedHighBeam") && !ffLightHttpBool("apForcedHighBeam", permission)) {
    server.send(400, "application/json", "{\"error\":\"invalid-ap\"}"); return;
  }
  if (server.hasArg("highBeamStrobe") && !ffLightHttpBool("highBeamStrobe", highStrobe)) {
    server.send(400, "application/json", "{\"error\":\"invalid-strobe\"}"); return;
  }
  if (server.hasArg("rearFogStrobe") && !ffLightHttpBool("rearFogStrobe", rearFog)) {
    server.send(400, "application/json", "{\"error\":\"invalid-fog\"}"); return;
  }
  if (server.hasArg("dynamicBrakeMode")) {
    const String v = server.arg("dynamicBrakeMode");
    if (v != "0" && v != "1" && v != "2") {
      server.send(400, "application/json", "{\"error\":\"invalid-brake-mode\"}"); return;
    }
    mode = (uint8_t)v.toInt();
  }
  // 对齐作者 v3.35.8：仅当「本次请求的开关」被打开且车型无拨杆时才拒绝；
  // 否则关闭已有开关也会被 409 拦下，造成「保存不了、重进又变回去」。
  if (server.hasArg("apForcedHighBeam") && permission &&
      activeTurnSignalVariant != TURN_SIGNAL_STALK) {
    server.send(409, "application/json", "{\"error\":\"stalk-required\"}"); return;
  }
  if (hasSec && !lightingSecsSave(reqHighSec, reqFogSec)) {
    server.send(503, "application/json", "{\"error\":\"sec-save-failed-or-busy\"}"); return;
  }
  if (hasHighTrig && !lightingHighTriggerSave(reqHighTrig)) {
    server.send(503, "application/json", "{\"error\":\"high-trig-save-failed-or-busy\"}"); return;
  }
  if (hasFogTrig && !lightingFogTriggerSave(reqFogTrig)) {
    server.send(503, "application/json", "{\"error\":\"fog-trig-save-failed-or-busy\"}"); return;
  }
  if(hasShare&&!lightingHighShareSave(reqShare)){
    server.send(503,"application/json","{\"error\":\"high-share-save-failed-or-busy\"}"); return;
  }
  if (hasHalf && !lightingHighHalfSave(reqHalf)) {
    server.send(503, "application/json", "{\"error\":\"high-half-save-failed-or-busy\"}"); return;
  }
  // 只有带开关参数时才写作者的开关位域；纯时长请求不动开关。
  const bool hasSwitch = server.hasArg("apForcedHighBeam") || server.hasArg("highBeamStrobe")
      || server.hasArg("rearFogStrobe") || server.hasArg("dynamicBrakeMode");
  if (hasSwitch && !lightingSettingsSave(permission, mode, highStrobe, rearFog)) {
    server.send(503, "application/json", "{\"error\":\"save-failed-or-busy\"}"); return;
  }
  if ((hasAmbBlink || hasAmbPreset || hasAmbMode) &&
      !lightingAmbientSave(ambEnabled, ambPreset, ambMode)) {
    server.send(503, "application/json", "{\"error\":\"ambient-save-failed-or-busy\"}"); return;
  }
  if ((hasAmbHi || hasAmbLo || hasAmbRate) &&
      !lightingAmbientTuneSave(ambHi, ambLo, ambRate)) {
    server.send(503, "application/json", "{\"error\":\"ambient-tune-save-failed-or-busy\"}"); return;
  }
  if ((hasAmbMode || hasAmbColor2) &&
      !lightingAmbientAltSave(ambMode, ambColor2)) {
    server.send(503, "application/json", "{\"error\":\"ambient-alt-save-failed-or-busy\"}"); return;
  }
  if (hasLedLampMax && !ledLampSetMaxBrightness(ledLampMax)) {
    server.send(503, "application/json", "{\"error\":\"led-lamp-max-save-failed\"}"); return;
  }
  httpFfLightingStats();
}
