# TLSSC 防重启（0x331 Replay）实现规格

面向「可还原实现」的说明文档，对应 **P4-CAN Universal** 仓库中的 **TLSSC 防重启** 功能。主实现文件为 `eap_anti_restart.h`，与 **维护模式 → 恢复红绿灯辅助（TLSSC Restore）** 配合，但为**独立 NVS 开关**。

**文档结构**：第 1–8 节为行为规格与挂接说明；**附录 A** 为 `eap_anti_restart.h` 完整源码（与仓库同步，用于一字不差还原主文件）；**附录 B** 为其余文件的挂接摘录。

可将本文档交给其他模型，按规格 + 附录还原实现，并运行 `python tests/test_tlssc_anti_restart_static.py` 做静态检查。

> 源码快照版本：**P4-CAN Universal v3.39.0**（`eap_anti_restart.h` 共 467 行）。

---

## 1. 背景与目标

### 1.1 问题

- **TLSSC Restore**（`service_settings.h` 的 `chinaRestoreEcho`）：车在总线上发 `0x331`（`DAS_autopilotConfig`）时，把 `data[0]` **低 6 位**改成 `0x1B`（`SELF_DRIVING`），再注入一帧。
- 这是 **「车发一帧 → 我们再改一帧」** 的被动旁路，不是主动造帧。
- 车机 MCU **上电/唤醒时只读一次** DAS 配置并锁存。若读配置那一刻总线上还没有「已补丁」的 `0x331`，会锁存「封禁」→ 用户需 **重启车机**，每轮上电都要再捅一次（上游文档也把 TLSSC Restore 标成会触发 MCU reboot）。

### 1.2 防重启在做什么

在 **TLSSC Restore 已开** 且车型/拓扑满足前提时：

1. **缓存**最近一次合法补丁后的 `0x331` 载荷（RAM；每上电周期最多写一次 NVS）。
2. **上电后 60s 窗口**内以 **10 Hz** 主动把缓存帧补发到 **CAN B（Chassis/VH）**，不等车先发 → 车机读配置时总线上已有 `SELF_DRIVING` 的 `0x331`。
3. 车自己开始发 `0x331`（**2s 内有新鲜帧**）→ **立即停止主动补发**，只保留 Restore 的读改重发路径。
4. **休眠唤醒**：`0x331` 间隔 ≥ **15s** 后又出现 → **重新开窗**补发（P4 未断电但上电窗口已过期时的复发场景）。
5. **换挡让位**：驾驶员动换挡杆（`0x229`）或本轮已挂过 R/D → 停止主动补发，避免与真实换挡抢总线。

**不做的事**：没有缓存时不合成帧；开关关着也仍可 **只缓存 RAM**（方便用户稍后打开）；**焕新 Y（YL）** 不参与此补发路径。

---

## 2. 与 TLSSC Restore 的关系

| 能力 | NVS / 开关 | 行为 |
|------|------------|------|
| 恢复红绿灯辅助 | `features/chinaRestore` | 每帧跟随车端 `0x331` 注入补丁 |
| TLSSC 防重启 | `features/eapNrOn`（写）；兼容读 `eapNr` | 主动周期性 replay + 缓存 `eapHex` |

**补发前提**（Universal 版，无旧版 `bannedCar` / `tlsscRestore` 全局）：

```cpp
static bool eapNrRestoreEnabled() {
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool enabled = chinaRestoreEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  return enabled;
}

static bool eapNrRestorePrereq() {
  return eapNrRestoreEnabled()
      && activeCanBIsChassis()   // 标准 3/Y：B=Chassis
      && !activeProfileIsYl();
}
```

Restore 注入补丁规则（与缓存补丁一致）：

```cpp
// chinaRestoreEcho 内：
out.data[0] = (out.data[0] & 0xC0u) | 0x1Bu;
// 仅当 (data[0]&0x3f)!=0x1b 且开关开时才发
```

`serviceRestoreBus()`：焕新 Y 为 `P4_PARTY`，标准车型为 `P4_CHASSIS`（与 `0x331` 观察总线一致）。

---

## 3. 常量与 NVS（不要改 key）

```cpp
#define FEIFAN_EAP_NR_NS              "features"
#define FEIFAN_EAP_NR_KEY_ON          "eapNrOn"      // 正式写入；默认 true
#define FEIFAN_EAP_NR_KEY_ON_ALT      "eapNr"        // 仅读兼容 play4/trig4
#define FEIFAN_EAP_NR_KEY_HEX         "eapHex"       // 16 字符 hex = 8 字节载荷

#define FEIFAN_EAP_NR_WINDOW_MS       60000u
#define FEIFAN_EAP_NR_PERIOD_MS       100u           // 10 Hz
#define FEIFAN_EAP_NR_MAX_FRAMES      600u
#define FEIFAN_EAP_NR_STOCK_FRESH_MS  2000u
#define FEIFAN_EAP_NR_WAKE_GAP_MS     15000u
#define FEIFAN_EAP_NR_STALK_YIELD_MS  8000u
#define FEIFAN_EAP_NR_PATCHED_GRADE   0x1Bu

static constexpr bool FEIFAN_EAP_NR_REBOOTFIX = true;  // 单次持锁发送路径
```

**NVS 加载逻辑**：

- 开关：若存在 `eapNr` 则读它，否则读 `eapNrOn`，都没有则 **默认开**。
- `eapHex`：必须 **长度 16**，且 `(frame[0] & 0x3F) == 0x1B` 才 `eapNrFrameValid=true`。
- 从 NVS 读回有效缓存 → `eapNrPersisted=true`（本周期不再写 flash）。

**Flash 写入规则**：**只有 Web 任务** 调 `feifanEapNrPersistFrame()` / 轮询 JSON 时落盘；**CAN RX/TX 路径绝不写 NVS**（避免擦写卡 CAN 几十 ms）。

---

## 4. 核心状态（`eap_anti_restart.h`）

```cpp
static portMUX_TYPE eapNrMux;
static volatile bool eapNrEnabled;           // NVS 开关
static uint8_t eapNrFrame[8];
static volatile uint8_t eapNrFrameLen;
static volatile bool eapNrFrameValid;
static volatile bool eapNrPersisted;
static volatile uint32_t eapNrStockMs;       // 上次车端 0x331 时间
static volatile uint32_t eapNrArmedMs;       // 补发窗口起点
static volatile uint16_t eapNrBurst;         // 本轮已发次数
static volatile uint32_t eapNrLastReplayMs;  // 节流
static volatile bool eapNrDriveSeen;         // 本轮挂过 R/D
static volatile uint32_t eapNrStalkMs;       // 上次换挡边沿
// + 诊断计数：replayOk/Fail/Busy/Skip/gateReject/yielded/wakeRearms/...
```

跨核（`p4can_core_state.h`）：

```cpp
static constexpr uint8_t CAN_TX_FRESH_PARTY = 0x01;
static constexpr uint8_t CAN_TX_FRESH_VH = 0x02;
static constexpr uint8_t CAN_TX_FRESH_BOTH = CAN_TX_FRESH_PARTY | CAN_TX_FRESH_VH;

static constexpr bool FEIFAN_EAP_NR_VH_ONLY_BARRIER = true;
static constexpr uint8_t FEIFAN_EAP_NR_TX_MASK =
    FEIFAN_EAP_NR_VH_ONLY_BARRIER ? CAN_TX_FRESH_VH : CAN_TX_FRESH_BOTH;
static constexpr bool FEIFAN_EAP_NR_PRIORITY_HOLD = true;
static constexpr uint32_t FEIFAN_EAP_NR_PRIORITY_HOLD_MS = 5000u;
static volatile bool eapNrPriorityHold;
```

仅要求 **VH fresh**：`0x331` 只在 CAN B 上发；旧版要求 PARTY 也 fresh 时，冷启动 CAN A 晚到会拒发整窗补发。

---

## 5. 函数规格（按调用链）

### 5.1 `eapNrObserve331(bus, id, dlc, data, epoch, ms)` — CAN RX

**挂载点**（`can_runtime.h`，紧接 `chinaRestoreEcho` 之后，共 **3 处**）：

1. Extra 总线 drain 循环  
2. Native A（Party）RX  
3. Native B（Chassis）RX  

**门控**（不满足则 return）：

```cpp
bus == serviceRestoreBus()   // YL=PARTY，标准=CHASSIS
&& id == 0x331
&& dlc >= 1 && dlc <= 8
&& data != nullptr
&& epoch != 0 && epoch == canTxBarrierState.epoch
&& (millis() - ms) <= 100
```

**行为**：

1. `FEIFAN_EAP_NR_REBOOTFIX && activeProfileIsYl()` → return（不缓存）。
2. `eapNrStockRx++`，更新 `eapNrStockMs`。
3. **Wake rearm**：若 `eapNrEnabled && eapNrFrameValid && eapNrStockMs != 0` 且距上次 ≥ `FEIFAN_EAP_NR_WAKE_GAP_MS` → 重置 `eapNrArmedMs`、`eapNrBurst`、`eapNrLastReplayMs`、`eapNrDriveSeen=false`，`wakeRearms++`。
4. 构造 `patched[]`：复制 payload，`patched[0] = (patched[0] & 0xC0) | 0x1B`；有变化则临界区写入 `eapNrFrame*`（**不写 NVS**）。

> 开关关着也会更新 RAM 缓存，便于用户后来打开开关。

### 5.2 `feifanEapNrNoteGearStalk(d, n)` — `0x229` SCCM

**挂载**：`can_runtime.h`，`partyId == 0x229 && dlc >= 3`（YL/标准两路由统一）。

**解析**（勿按 0x118 的 bit21..23 读 `d[2]` 高位）：

```cpp
const uint8_t code = (d[1] >> 4) & 0x07;  // 0=中位 1=N 2=R 3=P 4=D
const uint8_t req = code ? code : ((d[2] & 0x01) ? 3 : 0);
const uint8_t prev = eapNrStalkLastReq;
eapNrStalkLastReq = req;
if (req == 0) return;
// 仅 req 从 0→非 0 的边沿：更新 eapNrStalkMs、stalkCount、gearStalkActionMs
if (req != prev) { /* stalkMs, stalkCount++ */ }
if (req == 2 || req == 4) eapNrDriveSeen = true;  // R 或 D
```

### 5.3 `feifanEapNrTick()` — CAN B service 段

**挂载**：`can_runtime.h` 的 service 循环内，`tsl9InputServiceCanB()` 之后调用 **`eapNrTick()` 一次**。

**优先级让路**（给灯光）：

```cpp
const bool eapReady = eapNrEnabled && eapNrRestorePrereq() && twaiReady
    && !canTxAdministrativeHold && !canUsbPassive();
__atomic_store_n(&eapNrPriorityHold,
    FEIFAN_EAP_NR_PRIORITY_HOLD && eapReady
        && eapNrFirstReplayMs == 0 && eapNrArmedMs != 0
        && (now - eapNrArmedMs) < FEIFAN_EAP_NR_PRIORITY_HOLD_MS,
    __ATOMIC_RELEASE);
```

`lighting/lighting_runtime.h` 的 `lightingService()` 开头：

```cpp
if (__atomic_load_n(&eapNrPriorityHold, __ATOMIC_ACQUIRE)) return;
```

**补发门控顺序**：

1. `!eapNrEnabled` → return  
2. `!eapNrRestorePrereq()` → return  
3. `!twaiReady || canTxAdministrativeHold || canUsbPassive()` → return  
4. `eapNrDriveSeen` → `driveSkip++`，return  
5. `eapNrStalkMs` 且距现在 `< FEIFAN_EAP_NR_STALK_YIELD_MS` → `stalkYield++`，return  
6. `eapNrArmedMs == 0` → 设为 `now`（非零）  
7. `now - eapNrArmedMs > FEIFAN_EAP_NR_WINDOW_MS` → return  
8. `eapNrBurst >= FEIFAN_EAP_NR_MAX_FRAMES` → return  
9. `!eapNrFrameValid` → `replaySkip++`，return  
10. `eapNrStockMs` 且 `< FEIFAN_EAP_NR_STOCK_FRESH_MS` → `yielded++`，return  
11. `eapNrLastReplayMs` 且 `< FEIFAN_EAP_NR_PERIOD_MS` → return  
12. `FEIFAN_EAP_NR_REBOOTFIX && activeProfileIsYl()` → skip  

**发送**：`identifier = 0x331`，标准帧，`data_length_code = eapNrFrameLen`，data 来自 `eapNrFrame`。

**REBOOTFIX 路径**（`FEIFAN_EAP_NR_REBOOTFIX == true`）— 必须与灯光任务「两次拿锁」旧路径区分；否则 5 ms 灯光抢锁会导致 epoch 过期、补发失败：

```cpp
if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) {
  eapNrReplayBusy++;
  eapNrLastErr = (int16_t)ESP_ERR_TIMEOUT;
  return;
}
const uint32_t epoch = canTxBarrierState.epoch;  // 已持锁，禁止 canTxEpochSnapshot()
const bool barrierFresh = canTxBarrierAllowsMaskedPure(
    canTxBarrierState, epoch, FEIFAN_EAP_NR_TX_MASK);
if (!barrierFresh || !twaiReady) {
  eapNrGateReject++;
  err = ESP_ERR_INVALID_STATE;
} else {
  err = p4CanSendB(&out, 0, P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART);
}
xSemaphoreGive(canTxBarrierMutex);
```

**旧路径**（`FEIFAN_EAP_NR_REBOOTFIX == false`，仅 A/B 对比）：

```cpp
const uint32_t epoch = canTxEpochSnapshot();
err = canTxTwaiTransmit(&out, epoch);
```

**结果处理**：

- `ESP_ERR_TIMEOUT`：`replayBusy++`、`queueBusy++`，**不**更新 `eapNrLastReplayMs`、**不**增加 `burst`。
- 其它：更新 `eapNrLastReplayMs`、`burst++`；`ESP_OK` 时 `replayOk++`，且若 `eapNrFirstReplayMs == 0` 则记录首帧；失败则 `replayFail++`。

### 5.4 传输层：`p4_can.h`

```cpp
static constexpr uint8_t P4_CAN_TX_SOURCE_TLSSC_RESTORE = 0xf1u;
static constexpr uint8_t P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART = 0xf2u;

static bool p4CanAntiRestartParkBypass(const twai_message_t *f, uint8_t source) {
  return source == P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART
      && !activeProfileIsYl() && f
      && !f->extd && !f->rtr && f->identifier == 0x331u
      && (f->data_length_code == 6u || f->data_length_code == 8u)
      && (f->data[0] & 0x3fu) == 0x1bu;
}
```

`p4CanSendB` 内：

```cpp
const bool antiRestart = p4CanAntiRestartParkBypass(f, source);
if (p4CanParkTxBlocked() && !antiRestart) return ESP_ERR_INVALID_STATE;
// ...
const esp_err_t err = priority
    ? p4_twai_transmit_r79_v2(...)
    : mux1ImmediateOnly ? p4_twai_transmit_mux1_now_v2(...)
    : antiRestart && p4CanParkTxBlocked()
    ? p4_twai_transmit_restore_now_v2(p4CanHandles[bus], f)
    : twai_transmit_v2(p4CanHandles[bus], f, wait);
```

含义：P 档 / Summon 阻塞普通 TX 队列时，**仅**合法的 anti-restart `0x331` 可走 `restore_now` 空闲槽。

### 5.5 NVS / Web API

```cpp
static bool feifanEapNrSet(bool on, const char *&note) {
  // Preferences namespace FEIFAN_EAP_NR_NS，putBool FEIFAN_EAP_NR_KEY_ON
  eapNrEnabled = on;
  if (on && eapNrFrameValid && !eapNrPersisted) feifanEapNrPersistFrame();
  eapNrArmedMs = 0;
  eapNrBurst = 0;
  eapNrStockMs = 0;
  return true;
}
```

| 端点 | 处理 |
|------|------|
| `POST /api/service-mode/anti-restart?enabled=0\|1` | `httpServiceSettingsAntiRestart` → `eapNrSetEnabled` → `httpServiceSettingsStats` |
| 维护模式统计 GET（与 restore 共用） | `eapNrStatsAppend(jw)` 嵌入 `eap` 字段 |

`feifanEapNrConfigJson()` 字段示例：`enabled`, `prereq`, `restore`, `cacheValid`, `cacheLen`, `cacheHex`, `stockRx`, `stockMs`, `replayOk`, `replayFail`, `replayBusy`, `replaySkip`, `gateReject`, `queueBusy`, `yielded`, `firstReplayMs`, `burst`, `wakeRearms`, `stalkCount`, `stalkYield`, `driveSkip`, `driveSeen`, `restoreTxOk`, `restoreTxFail`, `lastMs`, `lastErr`, `lastErrName`, `txMask`, `priorityHold`, `epoch`。

**Web 主循环**（`web_api.h`）：每次 `server.handleClient()` 之后 `eapNrPersistFrame();`。

### 5.6 固件启动

`P4-CAN-Universal-*.ino`：

```cpp
#include "eap_anti_restart.h"

void setup() {
  // ...
  serviceSettingsLoad();
  eapNrLoad();
  // ...
}
```

---

## 6. 端到端时序（状态机）

```mermaid
stateDiagram-v2
  [*] --> Idle: 上电 eapNrLoad
  Idle --> Armed: CAN B ready / 用户打开开关 / Wake rearm
  Armed --> Replaying: 有 cache 且门控通过且真帧不新鲜
  Replaying --> YieldStock: 2s 内有车端 0x331
  Replaying --> YieldStalk: 换挡边沿或已 R/D
  Replaying --> Done: 60s 或 burst>=600
  YieldStock --> Armed: 真帧再次不新鲜且仍在窗口内
  YieldStalk --> Done: driveSeen 或 stalk 窗口内
  Done --> Armed: Wake rearm 15s gap
  Armed --> Idle: 开关关或 prereq 失败
```

---

## 7. Dashboard 前端

维护模式（`dashboard_source.html` 及 zh-CN/zh-TW、嵌入的 `index_html*.h`）：

- Toggle：`id="eapNrToggle"`，文案 **TLSSC 防重启**。
- `changeServiceAntiRestart()` → `POST /api/service-mode/anti-restart?enabled=…`。
- 状态：`eapNrStatus`；轮询 service settings JSON 中的 `eap.*`。

与 **恢复红绿灯辅助**（`chinaRestore` / `chinaRestore` toggle）是 **两个 API、两个 NVS key**。

---

## 8. 还原检查清单

运行：`python tests/test_tlssc_anti_restart_static.py`

期望：

1. `eap_anti_restart.h` 含 `FEIFAN_EAP_NR_REBOOTFIX`、`feifanEapNrTick`、`eapHex`、`eapNrRestorePrereq`、`chinaRestoreEnabled`；**无** `bannedCar`、`tlsscRestoreEnabled`、`fsdHideGradeRaw`。
2. `can_runtime.h`：`eapNrObserve331(` **恰好 3 次**；`eapNrTick();` **1 次**；含 `feifanEapNrNoteGearStalk`。
3. 唯一 `.ino`：`#include "eap_anti_restart.h"` 且连续两行 `serviceSettingsLoad();` 与 `eapNrLoad();`。
4. `web_api.h`：`server.on("/api/service-mode/anti-restart",...)`、`eapNrSetEnabled`、`eapNrStatsAppend`、`eapNrPersistFrame` 在 web 循环。
5. `p4can_core_state.h`：`FEIFAN_EAP_NR_TX_MASK`；`lighting_runtime.h`：`eapNrPriorityHold`。
6. `p4_can.h`：`P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART`、`p4CanAntiRestartParkBypass`、`p4_twai_transmit_restore_now_v2` 与 park 阻塞分支。
7. 补发调用字符串：`p4CanSendB(&out, 0, P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART)`。

---

## 9. 最小骨架伪代码

单头文件逻辑 + 上文挂接即可搭出等价实现：

```cpp
void eapNrObserve331(...) {
  if (!validRxGate(...)) return;
  if (REBOOTFIX && activeProfileIsYl()) return;
  maybeWakeRearm();
  updateStockMs();
  patchAndCacheFrame(data, dlc);  // RAM only, no NVS on CAN path
}

void feifanEapNrTick() {
  updatePriorityHoldForLighting();
  if (!enabled || !prereq || !transportOk) return;
  if (driveSeen || stalkYieldWindow) return;
  armWindowIfNeeded();
  if (windowExpired || burstMax || !cacheValid) return;
  if (stockFresh2s) return;
  if (rateLimit100ms) return;
  send331OnBusB_withSingleLockRebootfix();
}

bool eapNrSetEnabled(bool on) { /* NVS eapNrOn; reset arm; maybe persist */ }
String feifanEapNrConfigJson() { persistFrameFromWebTask(); return diagnostics; }
```

完整主文件见 **附录 A**；挂接摘录见 **附录 B**。

---

## 10. 相关文件索引

| 文件 | 角色 |
|------|------|
| `eap_anti_restart.h` | 防重启主逻辑 |
| `service_settings.h` | TLSSC Restore、`chinaRestoreEnabled`、`serviceRestoreBus()` |
| `can_runtime.h` | RX observe ×3、gear stalk、`eapNrTick` |
| `p4can_core_state.h` | TX mask、priority hold 常量 |
| `p4_can.h` | `p4CanSendB`、park bypass、`restore_now_v2` |
| `lighting/lighting_runtime.h` | 补发首帧前让路灯光 |
| `web_api.h` | HTTP API、JSON 统计、NVS persist 循环 |
| `P4-CAN-Universal-v3.39.0.ino` | include 与 `eapNrLoad()` |
| `tests/test_tlssc_anti_restart_static.py` | 静态集成测试 |

---

## 附录 A：`eap_anti_restart.h` 完整源码

以下为仓库根目录 `eap_anti_restart.h` 全文。还原时可直接复制为同名文件；依赖符号见附录 B（须在 include 顺序上先于 `can_runtime.h` / `web_api.h` 所在翻译单元可见）。

```cpp
// ─────────────────────────────────────────────────────────────
// 0x331 补发（0x331 replay）—— 「更多功能」里的一个独立开关
//
// 要解决的问题
// ------------
// TLSSC 恢复（vehicle_logic.h 的 doInjectTlsscRestore）只做一件事：
// 收到车自己发的 0x331 DAS_autopilotConfig → 把 byte0 低 6 位改成
// 0x1B（SELF_DRIVING）→ 原帧照发 + 我们再补一份改过的。
//
// 这是「车发一帧、我们改一帧」的旁路改写，不是主动造帧。而车机（MCU）
// 只在自己启动时读一次 DAS 配置并锁存：如果那一刻总线上还没有被改过的
// 0x331，车机就锁存「封禁」，必须人工重启车机让它重读 —— 于是每轮上电
// 都要捅一次，这正是用户抱怨的那个现象。上游 Flipper 项目的文档也把
// TLSSC Restore 直接标成 "Triggers MCU reboot"。
//
// 本开关做的事情
// --------------
//   1) 把「上一次成功补丁过的 0x331 载荷」缓存到 NVS（每个上电周期最多
//      写一次，避免频繁擦写）。断电后仍在，下一轮上电即可用。
//   2) 每次上电（CAN B 就绪）后开一个 60 秒窗口，以 10 Hz 把这条缓存帧
//      补发回总线 —— 不等车先发。这样车机在启动读配置的任何时刻，总线上
//      都已经有一条 SELF_DRIVING 的 0x331。
//   3) 一旦车自己开始发 0x331（2 秒内有新鲜帧），立刻停手，回到原来的
//      「跟随原厂 + 读改重发」模式，不跟真帧抢总线。
//   4) 窗口到期或补发次数到上限就彻底停手，不会无限期造帧。
//
// 边界与安全
// ----------
//   · 只在「被封车辆」+「TLSSC 恢复」都打开时才动作。少了任何一个都
//     直接返回，绝不替用户决定去改 DAS 配置。
//   · 只走 CAN B（chassis / VH），与 0x331 的原生路由一致。
//   · 过和普通注入一样的闸门：TX 屏障、管理员挂起、USB 被动、epoch。
//     0x331 只在 CAN B(VH) 上发，屏障只要求 VH fresh；旧版要求 CAN A(PARTY)
//     也 fresh，冷启动 CAN A 晚到时整窗口都发不出，车机就锁存封禁重启。
//   · CAN 任务绝不碰 flash：缓存帧的 NVS 落盘只由 Web 任务做，避免上电
//     关键窗口里一次擦写阻塞 CAN 收发几十毫秒（作者 v3.35.8 同做法）。
//   · 没有缓存帧（首次使用）时什么都不发，页面显示「等待首帧」，
//     不做无依据的合成帧。
//   · 所有发送失败只计数，不阻断 CAN 任务。
// ─────────────────────────────────────────────────────────────
#pragma once

#define FEIFAN_EAP_NR_NS      "features" // Universal v3.36 feature namespace
// 开关本身（跨上电保持）。key 必须与 v3.29.3-ui-final / nr-wifi9 / chiptemp
// 保持一致（"eapNrOn"，默认开）：这几版一直是默认开启，设备 NVS 里存的是这个
// key。曾有一版误照上游改成 "eapNr" 且默认 false —— 结果老设备的「已开启」
// 状态读不到，补发静默变成关闭，P 档休眠唤醒后车机读不到 SELF_DRIVING 的
// 0x331 又锁存封禁重启。改动 key 等于改用户设置，不要再改名。
#define FEIFAN_EAP_NR_KEY_ON  "eapNrOn"
// 分叉版（play4 / trig4）误用的 key：只读，用来继承用户在那两版页面里手动
// 设置过的开关状态；写入永远只落正式 key，下一版起不再产生这个 key。
#define FEIFAN_EAP_NR_KEY_ON_ALT "eapNr"
#define FEIFAN_EAP_NR_KEY_HEX "eapHex"   // 缓存的 0x331 载荷（8 字节 hex）

#define FEIFAN_EAP_NR_WINDOW_MS      60000u  // 每次上电的补发窗口
#define FEIFAN_EAP_NR_PERIOD_MS        100u  // 补发周期 = 10 Hz
#define FEIFAN_EAP_NR_MAX_FRAMES       600u  // 单次上电最多补发帧数
#define FEIFAN_EAP_NR_STOCK_FRESH_MS  2000u  // 车自己在发：2 秒内有帧就让位
#define FEIFAN_EAP_NR_PATCHED_GRADE  0x1Bu  // SELF_DRIVING in DAS_autopilotConfig

static bool eapNrRestoreEnabled() {
  portENTER_CRITICAL(&serviceSettingsMux);
  const bool enabled = chinaRestoreEnabled;
  portEXIT_CRITICAL(&serviceSettingsMux);
  return enabled;
}

// The universal project has no separate legacy Banned Car switch. Its
// Service-mode TLSSC Restore toggle is the explicit prerequisite, while the
// standard 3/Y chassis route remains the only supported replay route.
static bool eapNrRestorePrereq() {
  return eapNrRestoreEnabled() && activeCanBIsChassis() && !activeProfileIsYl();
}

// ── rebootfix（对齐作者 v3.35.8 eap_anti_restart.h）──────────────
// 背景：加爆闪后，灯光任务每 5 ms 抢同一把 TX 屏障锁。旧补发路径先
// canTxEpochSnapshot()（非阻塞拿锁）再 canTxTwaiTransmit()（再拿一次锁），
// 两次拿锁之间若被灯光插队，epoch 快照会过期甚至拿到 0，屏障判定随即拒绝
// 补发；休眠唤醒时车机重读 DAS 配置拿不到 SELF_DRIVING 的 0x331，就复现了
// 我们 PR 修过的车机重启。改为「拿一次锁 → 持锁读 epoch → 持锁判定屏障 →
// 直接发送」，与作者 rebootfix 完全一致，消除这段竞争窗口。
// 设 false 可恢复旧的两次拿锁行为做 A/B 对比。
static constexpr bool FEIFAN_EAP_NR_REBOOTFIX = true;
// 车辆休眠时 0x331 完全消失，唤醒后车机 MCU 重启并重读 DAS 配置。P4 设备
// 本身没断电，上电补发窗口早已过期；若不重新武装，车机读不到 SELF_DRIVING
// 的 0x331 就会锁存封禁并重启（PR 修过的现象在休眠唤醒场景复发）。
// 检测到 0x331 间隔超过此阈值后重新开窗、清零计数，恢复 PR 的补发行为。
// 补发仍受「车自己在发就立即让位」门控约束，不会和真帧长期抢总线。
#define FEIFAN_EAP_NR_WAKE_GAP_MS     15000u

// ── 换挡让位（v3.29.3-sru3 起）────────────────────────────────
// 背景：老款 3/Y 的换挡拨杆走 VEH 上的 0x229 SCCM_gearControl。
// 0x331 replay 是「不等车发、主动造帧」，上电窗口内 10 Hz 连发 60 s。
// 若用户在窗口内拨杆挂挡，总线上同时存在「我们伪造的 DAS 配置」和
// 「车自己的换挡请求」，车机会把这类非常规 0x331 判成配置不一致，
// 表现就是 P 档拨杆没反应 / 提示换挡不可用（焕新 Y 无杆，不走 0x229，
// 且 0x331 replay 已被 activeProfileIsYl() 排除，所以不会出现）。
//
// 处理：只要看到驾驶员真的在动换挡杆，立刻停手；本轮上电只要挂上过
// 非 P 档，就永久停手（车都开起来了，不需要再补 DAS 配置）。
// 休眠唤醒重新开窗时把「挂过挡」清掉，保证「唤醒后车机重读配置」这条
// 主路径不受影响 —— 那正是这个开关存在的理由。
#define FEIFAN_EAP_NR_STALK_YIELD_MS  8000u

// CAN 任务写缓存、Web 任务读缓存并落盘；8 字节虽小，仍用短临界区取快照，
// 避免 Web 侧读到半更新的一帧。
static portMUX_TYPE eapNrMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool eapNrEnabled = true;       // 开关（NVS 持久化，默认开启）
static uint8_t eapNrFrame[8] = {};              // 缓存的那条 0x331（已补丁）
static volatile uint8_t eapNrFrameLen = 0;
static volatile bool eapNrFrameValid = false;
static volatile bool eapNrPersisted = false;    // 本轮上电是否已写过 NVS
static volatile uint32_t eapNrStockRx = 0;      // 收到的车端 0x331 帧数
static volatile uint32_t eapNrStockMs = 0;      // 最近一次车端 0x331 的时刻
static volatile uint32_t eapNrReplayOk = 0;
static volatile uint32_t eapNrReplayFail = 0;
static volatile uint32_t eapNrReplayBusy = 0;   // TX 屏障锁被别的注入占用（让位，非真失败）
static volatile uint32_t eapNrReplaySkip = 0;   // 因门控/缺数据跳过的周期数
static volatile uint32_t eapNrGateReject = 0;   // 屏障 epoch/fresh 未放行的次数
static volatile uint32_t eapNrQueueBusy = 0;    // TWAI TX 队列满（wait=0 直接丢弃）
static volatile uint32_t eapNrYielded = 0;      // 因车端 0x331 仍新鲜而让位的周期数
static volatile uint32_t eapNrFirstReplayMs = 0; // 本轮首次真正发出补发的时刻
static volatile uint32_t eapNrLastReplayMs = 0;
static volatile int16_t eapNrLastErr = 0;   // esp_err_t 高字节非零（如 TIMEOUT=0x107），int8_t 会截断
static volatile uint32_t eapNrArmedMs = 0;      // 窗口起点（CAN B 首次就绪）
static volatile uint16_t eapNrBurst = 0;        // 本轮已补发帧数
static volatile uint32_t eapNrWakeRearms = 0;   // 休眠唤醒后重新开窗次数（诊断）
static volatile uint32_t eapNrStalkCount = 0;   // 观察到的换挡动作次数（诊断）
static volatile uint32_t eapNrStalkYield = 0;   // 因驾驶员动换挡杆而让位的帧数（诊断）
static volatile uint32_t eapNrDriveSkip = 0;    // 因本轮已挂过非 P 档而跳过的周期数
static volatile uint32_t eapNrStalkMs = 0;      // 最近一次真实换挡动作的时刻
static volatile uint8_t eapNrStalkLastReq = 0;  // 上一帧 0x229 的档位请求（做边沿判断）
static volatile bool eapNrDriveSeen = false;    // 本轮上电是否已经挂过非 P 档
static volatile uint32_t eapNrStalkActionMs = 0;

// 0x229 换挡杆观察：由 can_runtime.h 的 VEH 分发表调用。
// 只在「档位请求位从 0 变成非 0」的边沿记一次动作，不做持续状态判断 ——
// 否则常驻非零会让我们永远让位，反而把 P 档热重启的修复一起废掉。
static void feifanEapNrNoteGearStalk(const uint8_t *d, uint8_t n) {
  if (!d || n < 3) return;
  // 0x229 SCCM_rightStalk（老款 3/Y 的换挡杆）：
  //   d[0]      CRC
  //   d[1] 低4位 计数器，高4位 档位码（0=杆在中位、1=N、2=R、3=P、4=D）
  //   d[2] bit0  P 请求位（部分变体用 0 码 + 这一位表示 P）
  // 注意：d[2] 高位是 Reserved，不是档位 —— 早先按 0x118 的 bit21..23 读，
  // 结果永远是 0，让位保护形同虚设。
  const uint8_t code = (uint8_t)((d[1] >> 4) & 0x07u);
  const uint8_t req = (code != 0u) ? code : ((d[2] & 0x01u) ? 3u : 0u);
  const uint8_t prev = eapNrStalkLastReq;
  eapNrStalkLastReq = req;
  if (req == 0u) return;
  // 只有边沿才记账：杆推到位后 code 会连续保持几帧，不该算成多次请求。
  if (req != prev) {
    eapNrStalkMs = (uint32_t)millis();
    if (eapNrStalkMs == 0u) eapNrStalkMs = 1u;
    eapNrStalkActionMs = eapNrStalkMs;
    gearStalkActionMs = eapNrStalkMs;
    if (eapNrStalkCount != UINT32_MAX) eapNrStalkCount++;
  }
  // R / D 才是「驾驶员已经自己挂上挡」，这时不必再补 DAS 配置。
  if (req == 2u || req == 4u) eapNrDriveSeen = true;
}

// ── NVS ───────────────────────────────────────────────────────
static void feifanEapNrLoad() {
  Preferences p;
  if (!p.begin(FEIFAN_EAP_NR_NS, true)) return;
  // 默认开启（与 v3.29.3-ui-final 起的历次发布一致）。只有用户显式关过才关。
  // 读取顺序：先看误改那一版写下的 "eapNr"（它代表用户最近一次手动选择），
  // 没有再看历次发布用的 "eapNrOn"，两者都没有就用默认值开。
  bool on = true;
  if (p.isKey(FEIFAN_EAP_NR_KEY_ON_ALT))
    on = p.getBool(FEIFAN_EAP_NR_KEY_ON_ALT, true);
  else if (p.isKey(FEIFAN_EAP_NR_KEY_ON))
    on = p.getBool(FEIFAN_EAP_NR_KEY_ON, true);
  eapNrEnabled = on;
  String hex = p.getString(FEIFAN_EAP_NR_KEY_HEX, "");
  p.end();

  if (hex.length() == 16) {
    bool ok = true;
    for (uint8_t i = 0; i < 8; i++) {
      const char hi = hex[i * 2], lo = hex[i * 2 + 1];
      auto nib = [](char c) -> int8_t {
        if (c >= '0' && c <= '9') return (int8_t)(c - '0');
        if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
        if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
        return -1;
      };
      const int8_t a = nib(hi), b = nib(lo);
      if (a < 0 || b < 0) { ok = false; break; }
      eapNrFrame[i] = (uint8_t)((a << 4) | b);
    }
    // 与作者的 eapNrRecordValid 对齐：只接受已经打过 SELF_DRIVING 补丁的
    // 载荷。旧版/损坏 record 不能拿去补发，否则车机拿到语义错误的 0x331。
    if (ok && (eapNrFrame[0] & 0x3FU) == FEIFAN_EAP_NR_PATCHED_GRADE) {
      eapNrFrameLen = 8;
      eapNrFrameValid = true;
    }
  }
  eapNrPersisted = eapNrFrameValid;  // 已从 NVS 读回，本轮不必再写同一条
}
static void eapNrLoad() { feifanEapNrLoad(); }

// 每个上电周期最多写一次：0x331 的计数器每帧都变，逐帧落盘会把 flash 写废。
// 只允许 Web 任务调用（见 feifanEapNrConfigJson）；CAN 任务绝不写 flash。
static void feifanEapNrPersistFrame() {
  if (eapNrPersisted || !eapNrFrameValid) return;
  uint8_t frame[8] = {};
  uint8_t len = 0;
  portENTER_CRITICAL(&eapNrMux);
  if (eapNrPersisted || !eapNrFrameValid) { portEXIT_CRITICAL(&eapNrMux); return; }
  len = eapNrFrameLen > 8 ? 8 : eapNrFrameLen;
  memcpy(frame, eapNrFrame, 8);
  portEXIT_CRITICAL(&eapNrMux);
  char hex[17];
  for (uint8_t i = 0; i < len; i++)
    snprintf(hex + i * 2, 3, "%02X", frame[i]);
  hex[len * 2] = '\0';
  Preferences p;
  if (!p.begin(FEIFAN_EAP_NR_NS, false)) return;
  const size_t n = p.putString(FEIFAN_EAP_NR_KEY_HEX, hex);
  p.end();
  if (n > 0) eapNrPersisted = true;
}
static void eapNrPersistFrame() { feifanEapNrPersistFrame(); }

// ── 开关写入：落 NVS，重启后仍然是用户选的状态 ────────────────
// 这是「更多功能」里唯一一个跨上电保持的项 —— 它的全部意义就是
// 「以后每轮上电都不用人再点一次」，所以必须持久化。
static bool feifanEapNrSet(bool on, const char *&note) {
  note = "applied";
  Preferences p;
  if (!p.begin(FEIFAN_EAP_NR_NS, false)) {
    note = "nvs-open-failed";
    return false;
  }
  const size_t n = p.putBool(FEIFAN_EAP_NR_KEY_ON, on);
  p.end();
  if (n == 0) {
    note = "nvs-write-failed";
    return false;
  }
  eapNrEnabled = on;
  // 打开时重新开窗：用户在车上刚点开，应该立刻开始补发，而不是等下一轮上电。
  // 若本轮已经观察过 0x331（缓存里有 RAM 副本），顺手补一次 NVS，下次上电即可用。
  if (on && eapNrFrameValid && !eapNrPersisted) feifanEapNrPersistFrame();
  eapNrArmedMs = 0;
  eapNrBurst = 0;
  eapNrStockMs = 0;
  return true;
}
static bool eapNrSetEnabled(bool on) {
  const char *note = nullptr;
  return feifanEapNrSet(on, note);
}

// ── 车端 0x331 观察：记录「车确实在自己发」，并缓存补丁后的载荷 ──
// 由 can_runtime.h 的 CAN B 分发表调用（紧跟在 doInjectTlsscRestore 之后）。
// 注意：开关关着也要缓存（只写 RAM）。否则用户第一次打开时会因为「还没有
// 缓存帧」而白等一轮上电；关着时缓存不发任何帧，没有副作用。
static void eapNrObserve331(uint8_t bus, uint32_t id, uint8_t dlc,
                            const uint8_t *data, uint32_t epoch, uint32_t ms) {
  if (bus != serviceRestoreBus() || id != 0x331u || dlc < 1u || dlc > 8u ||
      !data || epoch == 0u || epoch != canTxBarrierState.epoch ||
      (uint32_t)((uint32_t)millis() - ms) > 100u) return;
  // 对齐作者 rebootfix：Model Y L 不缓存 0x331（该模型的 0x331 路由未验证）。
  if (FEIFAN_EAP_NR_REBOOTFIX && activeProfileIsYl()) return;
  const uint32_t now = (uint32_t)millis();
  eapNrStockRx++;
  // 休眠唤醒：0x331 长时间消失后重新出现，说明车辆刚休眠唤醒、车机 MCU
  // 重启并重读 DAS 配置。此时 P4 没断过电，上电补发窗口早已过期。重新开窗，
  // 让补发逻辑在车机读配置的头几百 ms 内提供 SELF_DRIVING 的 0x331。
  if (eapNrEnabled && eapNrFrameValid && eapNrStockMs != 0 &&
      (uint32_t)(now - eapNrStockMs) >= FEIFAN_EAP_NR_WAKE_GAP_MS) {
    eapNrArmedMs = now ? now : 1u;
    eapNrBurst = 0;
    eapNrLastReplayMs = 0;
    // 新的一轮「唤醒/重启后重读配置」，把挂过挡的标记清掉，否则停车休眠
    // 唤醒后不再补发，P 档热重启会在原地复发。
    eapNrDriveSeen = false;
    if (eapNrWakeRearms != UINT32_MAX) eapNrWakeRearms++;
  }
  eapNrStockMs = now;
  // 只缓存我们真正要用的形状：byte0 高 2 位保留、低 6 位强制 SELF_DRIVING。
  uint8_t patched[8] = {};
  const uint8_t n = dlc;
  for (uint8_t i = 0; i < n; i++) patched[i] = data[i];
  patched[0] = (uint8_t)((patched[0] & 0xC0U) | FEIFAN_EAP_NR_PATCHED_GRADE);
  bool changed = (eapNrFrameLen != n) || !eapNrFrameValid;
  for (uint8_t i = 0; i < n && !changed; i++)
    if (eapNrFrame[i] != patched[i]) changed = true;
  if (changed) {
    portENTER_CRITICAL(&eapNrMux);
    for (uint8_t i = 0; i < n; i++) eapNrFrame[i] = patched[i];
    eapNrFrameLen = n;
    eapNrFrameValid = true;
    portEXIT_CRITICAL(&eapNrMux);
    // 这里运行在 CAN B 的 RX 热路径上，绝不写 flash。NVS 落盘改由 Web 任务
    // 在 feifanEapNrConfigJson()（页面轮询）里完成；否则一次 NVS 擦写会卡住
    // CAN 任务几十毫秒，正好错过车机读 DAS 配置的窗口。
  }
}

// ── 周期性补发：由 CAN B 任务的 service 段调用 ─────────────────
static void feifanEapNrTick() {
  const uint32_t now = (uint32_t)millis();
  // 方案 A：只在补发真的有机会、且首帧还没成功发出时让灯光让路，
  // 最多 5 秒。门控不成立就不 hold，避免白禁用灯光功能。
  const bool eapReady = eapNrEnabled && eapNrRestorePrereq() && twaiReady && !canTxAdministrativeHold &&
      !canUsbPassive();
  // 跨核共享（CAN B 在 core 1 写、灯光在 core 0 读），用原子存取。
  __atomic_store_n(&eapNrPriorityHold,
      FEIFAN_EAP_NR_PRIORITY_HOLD && eapReady &&
          eapNrFirstReplayMs == 0 && eapNrArmedMs != 0 &&
          (uint32_t)(now - eapNrArmedMs) < FEIFAN_EAP_NR_PRIORITY_HOLD_MS,
      __ATOMIC_RELEASE);

  if (!eapNrEnabled) return;
  // Only the explicit Service-mode Restore prerequisite may arm replay.
  if (!eapNrRestorePrereq()) return;
  if (!twaiReady || canTxAdministrativeHold || canUsbPassive()) return;

  // 换挡让位（v3.29.3-sru3）：
  //   1) 驾驶员刚动过换挡杆（8 s 窗口）→ 立刻停，别和真实换挡请求抢总线。
  //   2) 本轮上电已经挂过非 P 档 → 车都在跑了，不需要再补 DAS 配置。
  // 两条都只影响「我们主动造帧」，不影响「跟随原厂 + 读改重发」那条路。
  if (eapNrDriveSeen) { eapNrDriveSkip++; return; }
  if (eapNrStalkMs && (uint32_t)(now - eapNrStalkMs) < FEIFAN_EAP_NR_STALK_YIELD_MS) {
    eapNrStalkYield++;
    return;
  }

  if (eapNrArmedMs == 0) eapNrArmedMs = now ? now : 1u;
  if ((uint32_t)(now - eapNrArmedMs) > FEIFAN_EAP_NR_WINDOW_MS) return;
  if (eapNrBurst >= FEIFAN_EAP_NR_MAX_FRAMES) return;
  if (!eapNrFrameValid) { eapNrReplaySkip++; return; }

  // 车自己在发 0x331 就让位：读改重发那条路已经覆盖，不要和真帧抢总线。
  if (eapNrStockMs && (uint32_t)(now - eapNrStockMs) < FEIFAN_EAP_NR_STOCK_FRESH_MS) {
    eapNrYielded++;
    return;
  }
  if (eapNrLastReplayMs && (uint32_t)(now - eapNrLastReplayMs) < FEIFAN_EAP_NR_PERIOD_MS)
    return;

  // 模型门控（对齐作者 rebootfix / v3.29.3）：Model Y L 不走 0x331 CHASSIS
  // 补发，避免语义未验证的 PARTY 路由。
  if (FEIFAN_EAP_NR_REBOOTFIX && activeProfileIsYl()) { eapNrReplaySkip++; return; }

  twai_message_t out = {};
  out.identifier = 0x331;
  out.extd = 0;
  out.rtr = 0;
  out.data_length_code = eapNrFrameLen;
  for (uint8_t i = 0; i < eapNrFrameLen; i++) out.data[i] = eapNrFrame[i];

  esp_err_t err;
  if (FEIFAN_EAP_NR_REBOOTFIX) {
    // 持锁一次完成「读 epoch → 判屏障 → 发送」，消除与灯光任务的两次拿锁竞争。
    if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) {
      // 屏障锁正被灯光/AP/维护占用，本周期让位，下个 100 ms 周期自然重试。
      eapNrReplayBusy++;
      eapNrLastErr = (int16_t)ESP_ERR_TIMEOUT;
      return;
    }
    const uint32_t epoch = canTxBarrierState.epoch;  // 已持锁，不可再调 canTxEpochSnapshot()
    // 只要求 VH fresh：0x331 只在 CAN B 上发，且 YL 已在上面排除。旧版
    // 要求 PARTY 也 fresh，冷启动 CAN A 晚到时整个窗口的补发全被拒。
    const bool barrierFresh = canTxBarrierAllowsMaskedPure(
        canTxBarrierState, epoch, FEIFAN_EAP_NR_TX_MASK);
    if (!barrierFresh || !twaiReady) {
      eapNrGateReject++;
      err = ESP_ERR_INVALID_STATE;
    } else {
      err = p4CanSendB(&out, 0, P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART);
    }
    xSemaphoreGive(canTxBarrierMutex);
  } else {
    const uint32_t epoch = canTxEpochSnapshot();
    err = canTxTwaiTransmit(&out, epoch);
  }
  eapNrLastErr = (int16_t)err;
  if (err == ESP_ERR_TIMEOUT) {
    // TWAI TX 队列满（灯光/爆闪/AP 抢占）或屏障锁忙，本周期让位。
    // 不推进节流时间戳、不计入 burst，下一个 100 ms 周期自然重试。
    eapNrReplayBusy++;
    eapNrQueueBusy++;
    return;
  }
  eapNrLastReplayMs = now ? now : 1u;
  eapNrBurst++;
  // 只在真正发送成功时才记录首帧：否则屏障拒绝/队列失败也会让
  // 优先级让路窗口提前结束，违背「补发出来之前别的任务先别抢」。
  if (err == ESP_OK) {
    eapNrReplayOk++;
    if (eapNrFirstReplayMs == 0) eapNrFirstReplayMs = eapNrLastReplayMs;
  } else {
    eapNrReplayFail++;
  }
}

static String feifanEapNrConfigJson() {
  // 本函数只在 Web 任务里被调用：把 CAN RX 路径上缓存的新 0x331 落盘。
  // 绝不在 CAN 任务里写 flash —— 一次 NVS 擦写足以卡住 CAN 收发几十毫秒。
  eapNrPersistFrame();
  String j = "{";
  j += "\"enabled\":"; j += eapNrEnabled ? "true" : "false";
  j += ",\"prereq\":";  // 页面据此提示「还要开哪两个开关」
  j += eapNrRestorePrereq() ? "true" : "false";
  j += ",\"restore\":"; j += eapNrRestoreEnabled() ? "true" : "false";
  j += ",\"cacheValid\":"; j += eapNrFrameValid ? "true" : "false";
  j += ",\"cacheLen\":"; j += String((unsigned)eapNrFrameLen);
  j += ",\"cacheHex\":\"";
  if (eapNrFrameValid) {
    for (uint8_t i = 0; i < eapNrFrameLen; i++) {
      char b[3];
      snprintf(b, sizeof(b), "%02X", eapNrFrame[i]);
      j += b;
    }
  }
  j += "\",\"stockRx\":"; j += String((unsigned long)eapNrStockRx);
  j += ",\"stockMs\":"; j += String((unsigned long)eapNrStockMs);
  j += ",\"replayOk\":"; j += String((unsigned long)eapNrReplayOk);
  j += ",\"replayFail\":"; j += String((unsigned long)eapNrReplayFail);
  j += ",\"replayBusy\":"; j += String((unsigned long)eapNrReplayBusy);
  j += ",\"replaySkip\":"; j += String((unsigned long)eapNrReplaySkip);
  j += ",\"gateReject\":"; j += String((unsigned long)eapNrGateReject);
  j += ",\"queueBusy\":"; j += String((unsigned long)eapNrQueueBusy);
  j += ",\"yielded\":"; j += String((unsigned long)eapNrYielded);
  j += ",\"firstReplayMs\":"; j += String((unsigned long)eapNrFirstReplayMs);
  j += ",\"txMask\":"; j += String((unsigned)FEIFAN_EAP_NR_TX_MASK);
  j += ",\"priorityHold\":"; j += __atomic_load_n(&eapNrPriorityHold, __ATOMIC_ACQUIRE) ? "true" : "false";
  j += ",\"priorityHoldEnabled\":"; j += FEIFAN_EAP_NR_PRIORITY_HOLD ? "true" : "false";
  j += ",\"burst\":"; j += String((unsigned)eapNrBurst);
  j += ",\"wakeRearms\":"; j += String((unsigned long)eapNrWakeRearms);
  j += ",\"stalkCount\":"; j += String((unsigned long)eapNrStalkCount);
  j += ",\"stalkYield\":"; j += String((unsigned long)eapNrStalkYield);
  j += ",\"driveSkip\":"; j += String((unsigned long)eapNrDriveSkip);
  j += ",\"driveSeen\":"; j += eapNrDriveSeen ? "true" : "false";
  portENTER_CRITICAL(&serviceSettingsMux);
  const uint32_t restoreOk = chinaRestoreTxOk, restoreFail = chinaRestoreTxFail;
  portEXIT_CRITICAL(&serviceSettingsMux);
  j += ",\"restoreTxOk\":"; j += String((unsigned long)restoreOk);
  j += ",\"restoreTxFail\":"; j += String((unsigned long)restoreFail);
  j += ",\"lastMs\":"; j += String((unsigned long)eapNrLastReplayMs);
  j += ",\"lastErr\":"; j += String((int)eapNrLastErr);
  j += ",\"lastErrName\":\"";
  // 0x107 = ESP_ERR_TIMEOUT（锁忙，已单列 busy）；0x103 = INVALID_STATE；
  // 0x10B = ESP_FAIL。页面直接显示名字，不再只给一个截断的数字。
  switch ((uint16_t)eapNrLastErr) {
    case 0: j += "OK"; break;
    case 0x107: j += "TX-busy"; break;
    case 0x103: j += "gate-closed"; break;
    case 0x10B: j += "send-failed"; break;
    default: j += "other"; break;
  }
  j += "\",\"epoch\":\""; j += canTxEpochSnapshot() ? "live" : "boot";
  j += "\"}";
  return j;
}
static void eapNrTick() { feifanEapNrTick(); }
static void eapNrStatsAppend(JsonWriterArduino &jw) {
  jw.raw("eap", feifanEapNrConfigJson());
}
```

---

## 附录 B：外围挂接源码摘录

以下片段须与附录 A 同时存在，静态测试才会通过。行号为 v3.39.0 参考位置，合并时以「调用是否存在、字符串是否匹配」为准。

### B.1 `service_settings.h` — TLSSC Restore（前提）

```cpp
static uint8_t serviceRestoreBus(){return activeProfileIsYl()?P4_PARTY:P4_CHASSIS;}

static void chinaRestoreEcho(uint8_t bus,uint32_t id,uint8_t dlc,const uint8_t *data,uint32_t epoch,uint32_t ms){
  if(bus!=serviceRestoreBus()||id!=0x331u||(dlc!=6u&&dlc!=8u)||!data||epoch==0u||epoch!=canTxBarrierState.epoch||uint32_t((uint32_t)millis()-ms)>100u)return;
  // ... enabled check ...
  // Echo only when (data[0]&0x3fu)!=0x1b
  // out.data[0]=(out.data[0]&0xC0u)|0x1Bu;
  // p4CanSendFrame(&out,P4_CAN_TX_SOURCE_TLSSC_RESTORE);
}
```

### B.2 `p4can_core_state.h` — TX mask 与灯光让路

```cpp
static constexpr uint8_t CAN_TX_FRESH_PARTY = 0x01;
static constexpr uint8_t CAN_TX_FRESH_VH = 0x02;
static constexpr uint8_t CAN_TX_FRESH_BOTH = CAN_TX_FRESH_PARTY | CAN_TX_FRESH_VH;

static constexpr bool FEIFAN_EAP_NR_VH_ONLY_BARRIER = true;
static constexpr uint8_t FEIFAN_EAP_NR_TX_MASK =
    FEIFAN_EAP_NR_VH_ONLY_BARRIER ? CAN_TX_FRESH_VH : CAN_TX_FRESH_BOTH;
static constexpr bool FEIFAN_EAP_NR_PRIORITY_HOLD = true;
static constexpr uint32_t FEIFAN_EAP_NR_PRIORITY_HOLD_MS = 5000u;
static volatile bool eapNrPriorityHold = false;
```

### B.3 `p4_can.h` — 发送源与 P 档 bypass

```cpp
static constexpr uint8_t P4_CAN_TX_SOURCE_TLSSC_RESTORE=0xf1u;
static constexpr uint8_t P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART=0xf2u;

static bool p4CanAntiRestartParkBypass(const twai_message_t *f, uint8_t source){
  return source==P4_CAN_TX_SOURCE_TLSSC_ANTI_RESTART && !activeProfileIsYl() && f &&
      !f->extd && !f->rtr && f->identifier==0x331u &&
      (f->data_length_code==6u || f->data_length_code==8u) &&
      (f->data[0]&0x3fu)==0x1bu;
}

// p4CanSendB 内：
const bool antiRestart=p4CanAntiRestartParkBypass(f,source);
if(p4CanParkTxBlocked()&&!antiRestart)return ESP_ERR_INVALID_STATE;
// ...
: antiRestart && p4CanParkTxBlocked()
? p4_twai_transmit_restore_now_v2(p4CanHandles[bus], f)
: twai_transmit_v2(p4CanHandles[bus], f, wait);
```

### B.4 `can_runtime.h` — RX ×3、换挡、`eapNrTick`

```cpp
// Extra bus drain（chinaRestoreEcho 下一行）：
chinaRestoreEcho(frame.bus, frame.can_id, frame.can_dlc, frame.data, rxEpoch, rxMs);
eapNrObserve331(frame.bus, frame.can_id, frame.can_dlc, frame.data, rxEpoch, rxMs);

// Native A RX：
chinaRestoreEcho(rxf.bus,rxf.can_id,rxf.can_dlc,rxf.data,countryRxEpoch,prefetchedRxMs[bi]);
eapNrObserve331(rxf.bus,rxf.can_id,rxf.can_dlc,rxf.data,countryRxEpoch,prefetchedRxMs[bi]);
// ...
if (partyId == 0x229 && rxf.can_dlc >= 3)
  feifanEapNrNoteGearStalk(rxf.data, rxf.can_dlc);

// Native B RX：
chinaRestoreEcho(p4CanBusB(),f.identifier,f.data_length_code,f.data,countryRxEpoch,stockRxMs);
eapNrObserve331(p4CanBusB(),f.identifier,f.data_length_code,f.data,countryRxEpoch,stockRxMs);

// CAN B service 段：
tsl9InputServiceCanB();
eapNrTick();
```

### B.5 `lighting/lighting_runtime.h` — 补发首帧前让路

```cpp
static void lightingService(){
  if (__atomic_load_n(&eapNrPriorityHold, __ATOMIC_ACQUIRE)) return;
  // ...
}
```

### B.6 `web_api.h` — HTTP 与 NVS 落盘循环

```cpp
static void httpServiceSettingsStats(){
  // ... chinaRestore fields ...
  eapNrStatsAppend(jw);
}

static void httpServiceSettingsAntiRestart(){
  bool enabled;
  if(!httpBoolArg("enabled",enabled)){ /* 400 */ return; }
  if(!eapNrSetEnabled(enabled)){ /* 503 */ return; }
  httpServiceSettingsStats();
}

// 路由注册：
server.on("/api/service-mode/anti-restart",HTTP_POST,httpServiceSettingsAntiRestart);

// Web 任务循环：
for (;;) {
  server.handleClient();
  eapNrPersistFrame();
  // ...
}
```

### B.7 `P4-CAN-Universal-v3.39.0.ino` — include 与加载顺序

```cpp
#include "eap_anti_restart.h"
// setup():
serviceSettingsLoad();
eapNrLoad();
```

### B.8 Dashboard（维护模式）

- Toggle：`id="eapNrToggle"`
- API：`POST /api/service-mode/anti-restart?enabled=0|1`
- 状态元素：`eapNrStatus`
- 处理函数名：`changeServiceAntiRestart`（与 `changeServiceSettings` 分离）