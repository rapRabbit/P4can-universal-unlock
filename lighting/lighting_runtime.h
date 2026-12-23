#pragma once
#include "lighting_reference_pure.h"
#include "lighting_ambient_pure.h"
#include "../auto_blinker_pure.h"
#include "../tesla_can_fields_pure.h"

// All lighting output uses physical BODY and the shared TX barrier.
struct LightingTemplate {
  bool valid=false, sent=false;
  uint32_t ms=0, sentMs=0;
  uint8_t data[8]={}, last[8]={}, counter=0;
};
#include "lighting_strobe.h"
struct LightingRuntime {
  LightingStrobeRuntime strobe;
  uint32_t epoch=0;
  LightingTemplate stalk, body;
  LightingAp1RunPure run={};
  LightingAp1PushPure train={};
  LightingDynHighPure dynamic={};
  LightingBrakeSignalPure brake[2]={};
  bool brakeSeen[2]={}; uint32_t brakeMs[2]={};
  uint8_t prevPush=0, beam5=0, beamD4=0, beam6=3;
  uint32_t carPushMs=0, beam5Ms=0, beam6Ms=0;
  // AP 强制远光在线诊断，字段名与 Lx 固件 /api/lighting 对齐：
  // 实车不亮时不再靠猜，直接看断在 AP 门控 / 0x3E9 写入 / 拨杆边沿 / 补发哪一环。
  uint32_t ap3e9TxOk=0;       // 0x3E9 决策帧成功发出次数（Lx: ap3e9TxOk）
  uint32_t hbEdgeCount=0;     // 识别到的远光拨杆 PUSH 边沿数（Lx: hbEdge）
  uint32_t rearmCount=0;      // 因拨杆边沿重新武装的次数（Lx: rearmActive 上升沿）
  uint32_t rearmFailCount=0;  // 一轮补发配额用尽的次数（Lx: rearmTimeout）
  uint32_t lastHbEdgeMs=0;
  bool beamLitNow=false;      // 最近一次 0x3F5/0x3F6 报的灯态（Lx: beamLit）
  bool dynSent=false;
  uint32_t lastBodyAttempt=0, lastStalkAttempt=0;
  // 转向灯氛围闪烁：车机 0x679 模板 + 两组灯相位 + 上一帧回显去重。
  bool ambCarValid=false;
  uint32_t ambCarMs=0;
  uint8_t ambCar[7]={};
  LightingAmbientPhasePure ambPhase2={}, ambPhase3={};
  bool ambLastValid=false;
  uint32_t ambLastMs=0, ambTxMs=0;
  uint8_t ambLast[7]={};
  // 上一帧我们的颜色：交替时两色都在 600 ms 回显窗内，只比最后一帧会误判。
  bool ambPrevValid=false;
  uint8_t ambPrev[7]={};
  // 车机推了新 0x679：下一 tick 立即回发，不必等 20 ms 保活间隔。
  bool ambCarPending=false;
  // 上一次已响应的车机 0x679 内容签名（d1-d5）。音潮律动会持续推相同内容的帧，
  // 只有内容真正变化才算新事件，否则每帧都置 pending 会退化成 10 ms 泛洪。
  uint8_t ambCarSig[5]={};
  bool ambCarSigValid=false;
  bool ambOverride=false;          // 正在接管：模板冻结，整段只发选中的那一种颜色
  uint8_t ambFrozen[7]={};         // 接管瞬间的车机模板：帧结构与亮度上限都基于它
  uint8_t ambRestore[7]={};        // 最近一次车机原色，退出时还一帧交还控制权
  bool ambRestoreValid=false;
  uint32_t ambCarEventMs=0,ambCarHandledMs=0;  // 车机新 0x679 到达/已压制
  // 最近一次「不是我们刚发那一帧」的 0x679 到达时刻（含被 echo 判掉的车机帧）。
  // 跟发判定用它：颜色恰好与我们相同的时候 echo 会判成回环，若拿 eventMs 判
  // 就会误以为车机安静了、退回 21 ms 自由跑，又和车机 20 ms 的流打错拍。
  uint32_t ambRxAnyMs=0;
  // 最近两次「车机真帧」之间的间隔。音潮律动 / 播放音乐时 GTW 推 0x679 的节奏
  // 跟着音频走（实测 8~30 ms 抖动），它在动，我们任何固定回发窗口都可能落进
  // 下一帧的起始位 → 同 ID 同步起步 → 位错误连读 32 次 → TEC 256 → BUS OFF。
  // 所以帧率本身就是判据：车机在高速主动推 = 这一段总线归它，我们一帧都不发。
  uint32_t ambRxIntervalMs=0;
  // 车机自己用过的最大亮度（d4）。我们发的亮度必须落在这个已验证范围内，
  // 直接写 255 可能被当成非法值被降级成暗光。
  uint8_t ambBrightPeak=160, ambCarD4=0;
  uint32_t ambBrightnessChanges=0;
};
static portMUX_TYPE lightingSettingsMux=portMUX_INITIALIZER_UNLOCKED;
static LightingRuntime lightingState;

// Map BODY 0x679 d4 to 0–100% for LEDDMX cross-link.
// Tesla usually uses raw d4≈0–160 for the touchscreen slider (peak learned as
// ambBrightPeak, default 160). Music rhythm often leaves d4 fixed at 100 meaning
// «full» in percent units while RGB sweeps. Values above peak are clamped.
static uint8_t lightingCarBrightPct(uint8_t d4, uint8_t peak) {
  if (!d4) return 0;
  if (d4 <= 100u && peak <= 100u) return d4;
  if (!peak) peak = 160;
  if (d4 <= 100u && peak > 100u) {
    if (d4 == 100u) return 100u;
    const unsigned scaled = (unsigned(d4) * 100u + peak / 2u) / peak;
    return scaled > 100u ? 100u : (uint8_t)scaled;
  }
  const unsigned pct = (unsigned(d4) * 100u + peak / 2u) / peak;
  return pct > 100u ? 100u : (uint8_t)pct;
}

// Use the most recent non-echo frame even while the turn signal freezes ambCar.
static bool lightingCarRgb(uint8_t rgb[3], uint8_t &brightness, uint32_t *changes,
                           uint8_t *carPct = nullptr) {
  portENTER_CRITICAL(&lightingSettingsMux);
  const bool valid = lightingState.ambRestoreValid;
  if (valid) {
    memcpy(rgb, lightingState.ambRestore + 1, 3);
    brightness = lightingState.ambRestore[4];
    if (changes) *changes = lightingState.ambBrightnessChanges;
    if (carPct) *carPct = lightingCarBrightPct(brightness, lightingState.ambBrightPeak);
  }
  portEXIT_CRITICAL(&lightingSettingsMux);
  return valid;
}

static bool lightingPermission=false;
static uint8_t lightingBrakeMode=0;
// 氛围闪设置：单独存 NVS key「ambBlink」，不动作者 features.lighting 位域
// （bit3 远光爆闪 / bit4 后雾灯已被占用）。
// bit0=开关 bit1-3=预设(1-7) bit4=模式(0暗闪/1双色) bit8=已写入标记
static bool lightingAmbientEnabled=false;
static uint8_t lightingAmbientPreset=5u;   // 默认红（抓到的 7 色之一）
static uint8_t lightingAmbientMode=0u;     // 0=单色呼吸 1=双色交替
static uint8_t lightingAmbientColor2=0u;   // 交替色2：0=车机当前色 1-7=预设
// 呼吸三参数：最亮亮度 / 熄灭亮度 / 频率百分比（100=跟随转向灯，20 最慢，200 最快）
static uint8_t lightingAmbientHi=255u, lightingAmbientLo=0u, lightingAmbientRate=100u;
static uint32_t lightingAmbientTxOk=0, lightingAmbientTxFail=0;
// 爆闪时长（秒）：远光三连拨到点自动停、后雾灯按秒数换算闪烁次数。
// 远光 highSec=0 表示「手动停止」：无限闪，直到真实拨杆停止（往内 PULL / 往外 PUSH 均可）。
// 远光触发是二合一：三连拨走时长档；按住拨杆超过 220 ms 转按住模式、松手停，此时 highSec 不生效。
// 远光自动档/手动档都已去除作者的提前停止路径（自发帧回显误判 + stalk 200ms 过期），
// 停止只由时长到点、真实拨杆手势或松手决定。
// 默认 6 s，范围 2-15 s；单独存 NVS（features/lightingSec 低 8 位远光、高 8 位雾灯），
// 不动作者原有的 features/lighting 位域。
static uint8_t lightingHighSec=6u, lightingFogSec=6u;
static constexpr uint8_t LIGHTING_SEC_MIN=2u, LIGHTING_SEC_MAX=15u;
static constexpr uint8_t LIGHTING_SEC_MANUAL=0u;  // 仅远光有效：手动停止，无限闪
static uint32_t lightingTxOk=0,lightingTxFail=0;
// 拿不到 TX 屏障而整个 tick 直接返回的次数。灯光优先级 1，
// 与免重启 replay / SmartShift 抢同一把锁；这里计数用于判断频闪抖动来源。
static volatile uint32_t lightingSvcBusy=0;
static bool lightingApSnapshot(uint32_t now) {
  portENTER_CRITICAL(&stateMux);
  const bool ap=gateAPActive, valid=dasAutopilotStateValid;
  const uint8_t state=dasAutopilotState4;
  const uint32_t ms=lastDASStatusMillis;
  portEXIT_CRITICAL(&stateMux);
  // No reference harness exception: missing DAS data always closes the gate.
  return valid && ms!=0u && lightingApGateActivePure(ap,valid,state,ms,now);
}
static void lightingSettingsLoad(){
  Preferences p;uint32_t raw=0;
  if(p.begin("features",true)){raw=p.getUInt("lighting",0);p.end();}
  if((raw&~0x11fu)==0u&&(raw&0x100u)&&((raw>>1)&3u)<=2u){lightingPermission=(raw&1u)!=0;lightingBrakeMode=(raw>>1)&3u;lightingHighStrobePermission=(raw&8u)!=0;lightingRearFogPermission=(raw&16u)!=0;}
  // 时长：独立 key，缺省 6 s；越界回退到 6 s，不动作者位域。
  uint32_t secs=0;
  if(p.begin("features",true)){secs=p.getUInt("lightingSec",0);p.end();}
  if(secs!=0u){
    const uint8_t h=secs&0xffu,f=(secs>>8)&0xffu;
    // 远光：0=手动停止（无限闪），2-15 秒；雾灯仅 2-15 秒。
    lightingHighSec=((h==LIGHTING_SEC_MANUAL)||(h>=LIGHTING_SEC_MIN&&h<=LIGHTING_SEC_MAX))?h:6u;
    lightingFogSec =(f>=LIGHTING_SEC_MIN&&f<=LIGHTING_SEC_MAX)?f:6u;
  }
  // 远光触发方式：独立 key，缺省 0（三连 + 时长）。
  // 现为三档：0=三连 1=按住 2=二合一。手势对有杆 / 无杆车一致，
  // 车型只决定输入源（拨杆 or 方向盘远光按钮）。
  // 旧版是四档：2=左滚轮四连击（已移除）、3=二合一。升级时按下面的映射迁移，
  // 否则老用户会读到「2」以为还是四连击，实际变成二合一。
  uint32_t highTrig=0u;
  if(p.begin("features",true)){highTrig=p.getUInt("highTrig",0u);p.end();}
  if(highTrig==3u)highTrig=2u;        // 旧「二合一」3 -> 新 2
  else if(highTrig>2u)highTrig=0u;    // 旧「四连击」2 已移除，落回三连
  lightingHighTrigger=(highTrig<=LIGHTING_HIGH_TRIG_MAX)?(uint8_t)highTrig:LIGHTING_HIGH_TRIG_TRIPLE;
  // 后雾灯触发方式：独立 key，缺省 1（左滚轮双击）。
  uint32_t trig=1u;
  if(p.begin("features",true)){trig=p.getUInt("fogTrig",1u);p.end();}
  lightingFogTrigger=(trig<=1u)?(uint8_t)trig:1u;
  // 远光爆闪频率（半周期 ms）：独立 key，缺省 70；越界回退默认。
  uint32_t half=0u;
  if(p.begin("features",true)){half=p.getUInt("highHalf",0u);p.end();}
  lightingHighHalfMs=(half>=LIGHTING_HIGH_HALF_MIN_MS&&half<=LIGHTING_HIGH_HALF_MAX_MS)?half:LIGHTING_HIGH_HALF_DEFAULT_MS;
  if(p.begin("features",true)){
    const uint8_t share=p.getUChar("highShare",50u);
    lightingHighShare=(share>=20u&&share<=80u)?share:50u;
    p.end();
  }
  // 氛围闪：独立 key，缺省关 / 红色 / 单色呼吸。
  // mode 的唯一真源是 ambAlt；ambBlink bit4 只在 ambAlt 尚未写入时兼容旧版。
  bool altValid=false;
  uint32_t amb=0u;
  if(p.begin("features",true)){amb=p.getUInt("ambBlink",0u);p.end();}
  if((amb&~0x11fu)==0u&&(amb&0x100u)){
    lightingAmbientEnabled=(amb&1u)!=0u;
    const uint8_t preset=(amb>>1)&7u;
    lightingAmbientPreset=lightingAmbientPresetValidPure(preset)?preset:5u;
  }
  // 呼吸三参数：独立 key ambTune，缺省 255 / 0 / 100，不动 ambBlink 位域。
  uint32_t tune=0u;
  if(p.begin("features",true)){tune=p.getUInt("ambTune",0u);p.end();}
  if((tune&0x1000000u)!=0u){
    const uint8_t hi=(uint8_t)(tune&0xffu),lo=(uint8_t)((tune>>8)&0xffu),rate=(uint8_t)((tune>>16)&0xffu);
    if(hi>lo&&lo<=128u&&rate>=LIGHTING_AMBIENT_RATE_MIN&&rate<=LIGHTING_AMBIENT_RATE_MAX){
      lightingAmbientHi=hi;lightingAmbientLo=lo;lightingAmbientRate=rate;
    }
  }
  // 交替模式与颜色2：独立 key ambAlt，缺省 0/0（呼吸 / 车机当前色）。
  uint32_t alt=0u;
  if(p.begin("features",true)){alt=p.getUInt("ambAlt",0u);p.end();}
  if((alt&0x100u)!=0u){
    altValid=true;
    lightingAmbientMode=(alt&1u)?1u:0u;
    const uint8_t c2=(uint8_t)((alt>>1)&7u);
    lightingAmbientColor2=c2<=LIGHTING_AMBIENT_PRESET_COUNT?c2:0u;
  }
  if(!altValid)lightingAmbientMode=(amb&0x10u)?1u:0u;
  lightingState.strobe.manualStop=(lightingHighSec==LIGHTING_SEC_MANUAL);
}
// 只写氛围闪开关/预设。模式(mode)的唯一真源是 ambAlt，绝不写进 ambBlink——
// 以前两个 key 都写，ambAlt 覆盖 ambBlink，任一次写失败就会让模式回退，
// 表现为「设了双色交替却没反应」。
// 快捷指令用：临时换色，到期自动恢复原设置（不写 NVS，避免频繁擦写）
static uint8_t lightingAmbTmpPrevPreset=5u;
static bool lightingAmbTmpPrevEnabled=false;
static uint8_t lightingAmbTmpActive=0u;
static uint32_t lightingAmbTmpUntil=0u;

static bool lightingAmbientTemporary(uint8_t preset,uint16_t seconds){
  if(!lightingAmbientPresetValidPure(preset))return false;
  const uint32_t now=(uint32_t)millis();
  portENTER_CRITICAL(&lightingSettingsMux);
  if(!lightingAmbTmpActive){
    lightingAmbTmpPrevPreset=lightingAmbientPreset;
    lightingAmbTmpPrevEnabled=lightingAmbientEnabled;
  }
  lightingAmbientEnabled=true;
  lightingAmbientPreset=preset;
  lightingAmbTmpActive=1u;
  lightingAmbTmpUntil=seconds?(now+uint32_t(seconds)*1000u):0u;
  portEXIT_CRITICAL(&lightingSettingsMux);
  return true;
}

static void lightingAmbientTemporaryRestore(){
  portENTER_CRITICAL(&lightingSettingsMux);
  if(lightingAmbTmpActive){
    lightingAmbientEnabled=lightingAmbTmpPrevEnabled;
    lightingAmbientPreset=lightingAmbTmpPrevPreset;
  }
  lightingAmbTmpActive=0u;
  lightingAmbTmpUntil=0u;
  portEXIT_CRITICAL(&lightingSettingsMux);
}

static void lightingAmbientTemporaryTick(uint32_t now){
  if(!lightingAmbTmpActive||!lightingAmbTmpUntil)return;
  if(int32_t(now-lightingAmbTmpUntil)>=0)lightingAmbientTemporaryRestore();
}

static bool lightingAmbientSave(bool enabled,uint8_t preset,uint8_t mode){
  (void)mode;
  if(!lightingAmbientPresetValidPure(preset))return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  const uint32_t value=0x100u|(enabled?1u:0u)|((uint32_t)preset<<1);
  if(p.begin("features",false)){
    saved=p.putUInt("ambBlink",value)==sizeof(uint32_t)&&p.getUInt("ambBlink",0u)==value;
    p.end();
  }
  if(saved){
    portENTER_CRITICAL(&lightingSettingsMux);
    lightingAmbientEnabled=enabled;lightingAmbientPreset=preset;
    if(!enabled){lightingState.ambPhase2.timing=false;lightingState.ambPhase3.timing=false;
                 lightingState.ambCarPending=false;}
    portEXIT_CRITICAL(&lightingSettingsMux);
  }
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
// 只写呼吸三参数（最亮/熄灭亮度 + 频率百分比），独立 key ambTune。
static bool lightingAmbientTuneSave(uint8_t hi,uint8_t lo,uint8_t rate){
  if(lo>128u||rate<LIGHTING_AMBIENT_RATE_MIN||rate>LIGHTING_AMBIENT_RATE_MAX||hi<=lo)return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  const uint32_t value=0x1000000u|(uint32_t)hi|((uint32_t)lo<<8)|((uint32_t)rate<<16);
  if(p.begin("features",false)){
    saved=p.putUInt("ambTune",value)==sizeof(uint32_t)&&p.getUInt("ambTune",0u)==value;
    p.end();
  }
  if(saved){
    portENTER_CRITICAL(&lightingSettingsMux);
    lightingAmbientHi=hi;lightingAmbientLo=lo;lightingAmbientRate=rate;
    portEXIT_CRITICAL(&lightingSettingsMux);
  }
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
// 只写交替模式与颜色2（0=车机当前色 1-7=预设），独立 key ambAlt。
static bool lightingAmbientAltSave(uint8_t mode,uint8_t color2){
  if(mode>1u||color2>LIGHTING_AMBIENT_PRESET_COUNT)return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  const uint32_t value=0x100u|(mode?1u:0u)|((uint32_t)color2<<1);
  if(p.begin("features",false)){
    saved=p.putUInt("ambAlt",value)==sizeof(uint32_t)&&p.getUInt("ambAlt",0u)==value;
    p.end();
  }
  if(saved){
    portENTER_CRITICAL(&lightingSettingsMux);
    lightingAmbientMode=mode;lightingAmbientColor2=color2;
    // 模式/颜色2 变化后强制下一帧带 announce=1，执行器才会锁存新颜色。
    lightingState.ambLastValid=false;lightingState.ambPrevValid=false;
    lightingState.ambCarPending=false;
    portEXIT_CRITICAL(&lightingSettingsMux);
  }
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
// 只写远光触发方式（0=三连 1=按住 2=二合一），不动作者位域与时长。
// 三档对车型一致，不再按有杆 / 无杆改写档位。
static bool lightingHighTriggerSave(uint8_t trig){
  if(trig>LIGHTING_HIGH_TRIG_MAX)return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  if(p.begin("features",false)){
    saved=p.putUInt("highTrig",trig)==sizeof(uint32_t)&&p.getUInt("highTrig",0u)==trig;
    p.end();
  }
  if(saved){portENTER_CRITICAL(&lightingSettingsMux);lightingStrobeStopHigh(lightingState.strobe);lightingHighTrigger=trig;lightingStrobeConfigure(lightingState.strobe,lightingHighStrobePermission,lightingRearFogPermission);portEXIT_CRITICAL(&lightingSettingsMux);}
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
// 只写后雾灯触发方式（0=旧手势，1=左滚轮双击），不动作者位域与时长。
static bool lightingFogTriggerSave(uint8_t trig){
  if(trig>1u)return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  if(p.begin("features",false)){
    saved=p.putUInt("fogTrig",trig)==sizeof(uint32_t)&&p.getUInt("fogTrig",1u)==trig;
    p.end();
  }
  if(saved){portENTER_CRITICAL(&lightingSettingsMux);lightingFogTrigger=trig;lightingStrobeConfigure(lightingState.strobe,lightingHighStrobePermission,lightingRearFogPermission);portEXIT_CRITICAL(&lightingSettingsMux);}
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
// 只写远光爆闪频率（半周期 ms，40-250），不动作者位域与时长。
// 频率是运行中直接读取的，改完下一次判定即生效，不需要重启爆闪。
static bool lightingHighHalfSave(uint32_t half){
  if(half<LIGHTING_HIGH_HALF_MIN_MS||half>LIGHTING_HIGH_HALF_MAX_MS)return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  if(p.begin("features",false)){
    saved=p.putUInt("highHalf",half)==sizeof(uint32_t)&&p.getUInt("highHalf",0u)==half;
    p.end();
  }
  if(saved){portENTER_CRITICAL(&lightingSettingsMux);lightingHighHalfMs=half;portEXIT_CRITICAL(&lightingSettingsMux);}
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
static bool lightingHighShareSave(uint8_t share){
  if(share<20u||share>80u)return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  if(p.begin("features",false)){
    saved=p.putUChar("highShare",share)==sizeof(uint8_t)&&p.getUChar("highShare",0u)==share;
    p.end();
  }
  if(saved){portENTER_CRITICAL(&lightingSettingsMux);lightingHighShare=share;portEXIT_CRITICAL(&lightingSettingsMux);}
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
// 只写时长，不动作者的开关位域。成功返回 true。
static bool lightingSecsSave(uint8_t highSec,uint8_t fogSec){
  const bool highOk=(highSec==LIGHTING_SEC_MANUAL)||(highSec>=LIGHTING_SEC_MIN&&highSec<=LIGHTING_SEC_MAX);
  if(!highOk||fogSec<LIGHTING_SEC_MIN||fogSec>LIGHTING_SEC_MAX)return false;
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  if(p.begin("features",false)){
    const uint32_t v=(uint32_t)highSec|((uint32_t)fogSec<<8);
    saved=p.putUInt("lightingSec",v)==sizeof(uint32_t)&&p.getUInt("lightingSec",0)==v;
    p.end();
  }
  if(saved){portENTER_CRITICAL(&lightingSettingsMux);lightingHighSec=highSec;lightingFogSec=fogSec;lightingState.strobe.manualStop=(highSec==LIGHTING_SEC_MANUAL);portEXIT_CRITICAL(&lightingSettingsMux);}
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
static bool lightingSettingsSave(bool permission,uint8_t brakeMode,bool highStrobe=false,bool rearFog=false){
  if(brakeMode>2u||!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,pdMS_TO_TICKS(100))!=pdTRUE)return false;
  Preferences p;bool saved=false;
  if(p.begin("features",false)){const uint32_t value=0x100u|(permission?1u:0u)|(uint32_t(brakeMode)<<1)|(highStrobe?8u:0u)|(rearFog?16u:0u);saved=p.putUInt("lighting",value)==sizeof(uint32_t)&&p.getUInt("lighting",0)==value;p.end();}
  if(saved){portENTER_CRITICAL(&lightingSettingsMux);if(permission!=lightingPermission||!permission){lightingState.run={};lightingState.train={};}if(brakeMode!=lightingBrakeMode)lightingDynHighResetPure(lightingState.dynamic);lightingStrobeConfigure(lightingState.strobe,highStrobe,rearFog);lightingHighStrobePermission=highStrobe;lightingRearFogPermission=rearFog;lightingPermission=permission;lightingBrakeMode=brakeMode;portEXIT_CRITICAL(&lightingSettingsMux);}
  xSemaphoreGive(canTxBarrierMutex);return saved;
}
static void lightingObserve(uint8_t bus,uint32_t id,uint8_t dlc,const uint8_t *data,uint32_t epoch,uint32_t ms){
  if(!data||dlc>8u||id>0x7ffu||epoch==0u)return;
  const bool ap=lightingApSnapshot(ms);
  portENTER_CRITICAL(&lightingSettingsMux);
  if(lightingState.epoch!=epoch){lightingState=LightingRuntime{};lightingState.epoch=epoch;lightingState.strobe.manualStop=(lightingHighSec==LIGHTING_SEC_MANUAL);}
  auto &s=lightingState;
  if(bus==P4_CHASSIS&&((id==0x145u&&dlc==8u)||(id==0x39du&&dlc==5u))){
    const uint8_t i=id==0x145u?0u:1u;
    s.brake[i]=i==0?lightingDecodeBrake145Pure(data,dlc):lightingDecodeBrake39DPure(data,dlc);s.brakeMs[i]=ms;s.brakeSeen[i]=true;
  }
  if(bus==P4_BODY){
    lightingStrobeObserveFog(s.strobe,id,dlc,data,ms);
    if(id==0x3f5u&&dlc>=5u){s.beam5=lightingHighBeamControlStatePure(data);s.beamD4=data[4];s.beam5Ms=ms;}
    if(id==0x3f6u&&dlc>=1u){s.beam6=lightingHighBeamLeftStatusPure(data);s.beam6Ms=ms;}
    // 转向灯两组灯：抓包无法证明哪个 ID 对应哪一侧，两个相位都独立喂。
    if(id==0x3e2u&&dlc>=1u)lightingAmbientPhaseObservePure(s.ambPhase2,(data[0]&0x10u)!=0u,ms);
    if(id==0x3e3u&&dlc>=1u)lightingAmbientPhaseObservePure(s.ambPhase3,(data[0]&0x10u)!=0u,ms);
    // 车机氛围灯 0x679：自己发的帧会回环。回显判定必须比较「我们完全掌控的
    // 字段」d1-d5（RGB + 亮度 + 模式），不能只比 RGB——amb6 只比 RGB 时，车机
    // 改亮度但颜色不变的帧会被当成回显，既不补发也不更新恢复色，亮度就跟着
    // 车机当前值走了。d0 的 changed 位不计（回环时可能被改写）。
    if(id==0x679u&&dlc==7u){
      // 车机在不在推：把「我们自己发出去的回环」排除掉就行（逐字节等于上一帧
      // 发出的内容），比走 echo 判定更可靠 —— echo 会因为颜色相同把我们自己
      // 的回环和车机的真帧混在一起。
      if(!(s.ambLastValid&&memcmp(data+1,s.ambLast+1,6)==0)){
        if(s.ambRxAnyMs!=0u)s.ambRxIntervalMs=ms-s.ambRxAnyMs;
        s.ambRxAnyMs=ms;
      }
      const bool recentLast=s.ambLastValid&&uint32_t(ms-s.ambLastMs)<LIGHTING_AMBIENT_ECHO_WINDOW_MS&&
        memcmp(data+1,s.ambLast+1,5)==0;
      const bool recentPrev=s.ambPrevValid&&uint32_t(ms-s.ambLastMs)<LIGHTING_AMBIENT_ECHO_WINDOW_MS&&
        memcmp(data+1,s.ambPrev+1,5)==0;
      // 回显帧可能是上一色的延迟环回（交替半周期约 355 ms），最后一帧与上一帧
      // 都比，避免把旧色的回环当成车机新色污染颜色2「当前氛围灯颜色」。
      const bool echo=recentLast||recentPrev;
      if(!echo){
        // 记录车机实际用过的亮度范围，作为我们写入 d4 的安全上限。
        if(s.ambRestoreValid && s.ambCarD4!=data[4]) ++s.ambBrightnessChanges;
        s.ambCarD4=data[4];
        if(data[4]>s.ambBrightPeak&&data[4]<=200u)s.ambBrightPeak=data[4];
        // 始终记下最近的车机原色：闪烁结束要还这一帧，音潮律动下就是当前色。
        memcpy(s.ambRestore,data,7);s.ambRestoreValid=true;
        // 接管期间模板冻结，不再跟着车机的音乐节奏改结构/亮度上限。
        if(!s.ambOverride){memcpy(s.ambCar,data,7);s.ambCarMs=ms;s.ambCarValid=true;}
        s.ambCarEventMs=ms;
        // 只有车机 0x679 的内容（RGB+亮度+模式）真正变化才算新事件。音潮律动
        // 会以 20 ms 节奏持续推相同内容的帧，若每帧都置 pending，就等于每 10 ms
        // （TX_MIN_GAP）注入一帧、跑满 core0 饿死 IDLE0 喂狗 → TASK_WDT 热重启。
        const bool sigChanged=!s.ambCarSigValid||memcmp(data+1,s.ambCarSig,5)!=0;
        if(sigChanged){
          memcpy(s.ambCarSig,data+1,5);s.ambCarSigValid=true;
          if(s.ambOverride)s.ambCarPending=true;
        }
      }
    }
    if((id==0x249u&&dlc==4u)||(id==0x3e9u&&dlc==8u)){
      auto &t=id==0x249u?s.stalk:s.body;
      const bool stalk=id==0x249u;
      const bool ownStrobe=stalk&&lightingStrobeEcho249(s.strobe,data,ms);
      const bool echo=ownStrobe||((!stalk||!lightingStrobeOwns249(s.strobe))&&t.sent&&uint32_t(ms-t.sentMs)<(stalk?700u:200u)&&
        (stalk?((data[1]&0xf0u)==(t.last[1]&0xf0u)&&memcmp(data+2,t.last+2,2)==0):memcmp(data,t.last,6)==0));
      const bool checksum=stalk?data[0]==leftStalkChecksumPure(data,data[1]&15u):data[7]==teslaAdditiveChecksumPure(0x3e9u,data);
      if(!echo&&checksum){
        t.valid=true;t.ms=ms;memcpy(t.data,data,dlc);
        if(!stalk||(s.train.left==0&&!lightingStrobeOwns249(s.strobe)))t.counter=stalk?(data[1]&15u):(data[6]>>4);
        if(stalk){
          lightingStrobeObserve249(s.strobe,data,ms,lightingHighStrobePermission&&lightingHighStrobeSupported());
          const uint8_t push=(data[1]>>4)&3u;
          const bool edge=push==2u&&s.prevPush!=2u;
          // quiet 只挡「我们自己的补发列车还在总线上」那段回显雾霾。
          // 旧写法用最后一次发送时刻算 1500 ms 长窗口，而补发每 300 ms 就重启
          // 一轮 —— 窗口永远不会过期，用户每一次真实拨杆都被吞掉，表现就是
          // 「能开、关不掉，想再开也没反应」。改成按列车起点算：
          // 4 帧 × 10 ms + 100 ms 沉降，之后立刻把拨杆交还给车主。
          const bool quiet=s.train.lastTrainMs==0u||
            uint32_t(ms-s.train.lastTrainMs)>=((uint32_t)LIGHTING_AP1_PUSH_FRAMES*LIGHTING_AP1_PUSH_SPACING_MS+LIGHTING_AP1_CAR_PUSH_SETTLE_MS);
          if(edge){s.hbEdgeCount++;s.lastHbEdgeMs=ms?ms:1u;}
          const bool wasRunning=s.run.running;
          const bool nowRunning=lightingAp1RunStepPure(s.run,lightingPermission&&ap&&activeTurnSignalVariant==TURN_SIGNAL_STALK,edge,quiet,ms);
          // Lx 的 rearm 语义：一次真实拨杆把灯拉起来，就把补发配额重新给满。
          // 我们的 spent 一旦置位只能等「灯亮」复位，灯本来就不亮时等于永久
          // 放弃 —— 这正是「拨了没反应」的直接原因，搬 Lx 的 rearm 到这里。
          if(edge&&nowRunning&&!wasRunning){s.train.spent=false;s.train.attempts=0u;s.train.lastTrainMs=0u;s.rearmCount++;}
          s.prevPush=push;if(push==2u)s.carPushMs=ms;
        }
      }
    }
  }
  portEXIT_CRITICAL(&lightingSettingsMux);
}
// 生成下一帧氛围闪。调用方持有 lightingSettingsMux 与 TX 屏障；帧在解锁后发送。
//
// 单色呼吸：接管期间 RGB 永远是要选的颜色，只有亮度随转向灯周期起伏；
// 车机每次推 0x679（音潮律动）都在下一 tick 回发，防止原色漏出来；
// 退出时只还一帧最近的车机原色，之后完全交还车机。
static bool lightingAmbientStepLocked(LightingRuntime &s,uint32_t now,CanFrame &out,bool alert){
  const bool templateFresh=s.ambCarValid&&uint32_t(now-s.ambCarMs)<=LIGHTING_AMBIENT_TEMPLATE_MAX_AGE_MS;
  bool active=false;
  if(lightingAmbientEnabled&&(s.ambOverride||templateFresh)){
    active=lightingAmbientPhaseActivePure(s.ambPhase2,now)||lightingAmbientPhaseActivePure(s.ambPhase3,now);
  }
  uint8_t frame[7];
  alert=alert&&(s.ambOverride||templateFresh);
  if(!active&&!alert){
    if(!s.ambOverride)return false;
    // 转向灯结束或功能关闭：还一帧最近的车机原色，交还控制权。
    if(uint32_t(now-s.ambTxMs)<LIGHTING_AMBIENT_TX_MIN_GAP_MS)return false;
    s.ambOverride=false;
    if(!s.ambRestoreValid)return false;
    memcpy(frame,s.ambRestore,7);
    frame[0]=(uint8_t)((frame[0]&0xF7u)|0x08u);  // 让执行器重新应用原色
  }else{
    // 进入接管：冻结车机模板，后面不再跟车机的音乐节奏走。
    if(!s.ambOverride){
      memcpy(s.ambFrozen,s.ambCar,7);
      s.ambOverride=true;
      s.ambCarHandledMs=s.ambCarEventMs;
    }
    // 两组灯相位同源，取边沿更新的一组。
    const LightingAmbientPhasePure &phase=
      (s.ambPhase2.timing&&(!s.ambPhase3.timing||s.ambPhase2.lastOnMs>=s.ambPhase3.lastOnMs))
        ?s.ambPhase2:s.ambPhase3;
    uint8_t r,g,b,level;
    // 亮度严格按滑块写：峰值=最亮亮度、谷底=熄灭亮度，不加任何「车机已验证
    // 亮度」钳制。amb9 把峰值锁到 ambBrightPeak（缺省 160），滑块设 255 实际
    // 只写 160，呼吸平均又只有峰值一半，打灯反而比车机当前常亮还暗。撤销钳制，
    // 复原到原版 Universal 的语义——d4 亮度由我们全权决定，不继承车机当前值。
    uint8_t ceiling=lightingAmbientHi;
    uint8_t floorLevel=lightingAmbientLo;
    if(floorLevel>ceiling)floorLevel=ceiling;
    if(alert){ r=255;g=104;b=8;level=ceiling>128?128:ceiling; }else if(lightingAmbientMode==1u){
      // 双色交替：跟随转向灯的真实亮/灭相位（亮=颜色1 灭=颜色2），与转向灯
      // 同频。呼吸频率 rate 只作用于呼吸模式，不再缩放交替周期——否则降到
      // 20% 时交替周期 3.5 s，远大于 active 窗口，整段闪只停在一种颜色。
      const bool high=lightingAmbientPhaseOnPure(phase,now);
      const uint8_t preset=high?lightingAmbientPreset:lightingAmbientColor2;
      if(preset==0u){
        // 车机当前色取最近一次非回显帧，音潮律动下会跟着变。
        r=s.ambRestoreValid?s.ambRestore[1]:s.ambFrozen[1];
        g=s.ambRestoreValid?s.ambRestore[2]:s.ambFrozen[2];
        b=s.ambRestoreValid?s.ambRestore[3]:s.ambFrozen[3];
      }else{
        const LightingAmbientColorPure &c=LIGHTING_AMBIENT_PRESETS[lightingAmbientPresetIndexPure(preset)];
        r=c.r;g=c.g;b=c.b;
      }
      // 亮度固定在我们设的峰值（受车机已验证范围约束），不继承车机当前亮度。
      level=ceiling;
    }else{
      const LightingAmbientColorPure &c=LIGHTING_AMBIENT_PRESETS[lightingAmbientPresetIndexPure(lightingAmbientPreset)];
      r=c.r;g=c.g;b=c.b;
      level=lightingAmbientBreathPure(phase,now,floorLevel,ceiling,lightingAmbientRate);
    }
    memcpy(frame,s.ambFrozen,7);
    // d4/d5 显式写我们的亮度与 0xF9；其余未知字段保留车机模板。
    // 这样即使车机把亮度改回自己的值，我们下一帧仍是设定的亮度。
    frame[1]=r;frame[2]=g;frame[3]=b;frame[4]=level;frame[5]=0xF9u;
    // bit3=value-changed 必须每帧置 1：执行器只在该位为 1 时应用 d4 亮度。
    // amb6 把它改成「仅颜色变化才置位」后，交替模式里亮度帧全被忽略，亮度
    // 就退回跟车机当前值走了。交替两色的区分靠上面 last+prev 的回显过滤。
    frame[0]=(uint8_t)((frame[0]&0xF7u)|0x08u);
    // 注入节拍（crumb16）：车机自己在推 0x679 时必须**跟发**，不能自由跑。
    // 音潮律动下 GTW 是 20 ms 一帧持续推，我们再按 20 ms 自由注入，就是两个
    // 节点对同一个 ID 各 50 帧/秒 —— 一旦在同一个起始位同时起步，仲裁对相同
    // ID 分不出胜负，进数据段数据不同 → 位错误 → 双方重发 → 再次对齐 → 连读
    // 32 次就能把 TEC 顶到 256，节点 BUS OFF。实车 20 秒转向灯 + 氛围灯联动
    // 掉了 2 次线（总线错误 64、恢复启动 2）就是这条路径。
    //
    // 现在的规则：车机在流（40 ms 内见过真帧）→ 只回「这一帧」，且必须落在
    // 车机帧结束后的 2~14 ms 窗口里（此时总线空闲、下一次车机帧还有 6 ms 以上），
    // 一帧车机帧只回一帧。车机安静（音乐停、0x679 回归 500 ms 周期）→ 退回
    // 自己按 21 ms 保活（21 与 500 互质，不会周期对齐）。
    const bool carStreaming=s.ambRxAnyMs!=0u&&uint32_t(now-s.ambRxAnyMs)<=40u;
    // 车机自己在高速推（播放音乐 / 音潮律动，帧率随音频抖动）→ 这一段完全让给
    // 车机，我们一帧都不注入。实车证据：不播音乐 20 s 转向灯 TEC 0/总线错误 0；
    // 一播音乐同样的操作 TEC 70、总线错误 16；紧跟几秒爆闪就把 TEC 顶过 256，
    // BUS OFF 1、恢复启动 1。固定回发窗口挡不住变速的音频节拍，只能退出。
    // 音乐停止后 GTW 回到 DBC 的 500 ms 周期（GenMsgCycleTime=500），自动恢复。
    const bool carLive=s.ambRxAnyMs!=0u&&uint32_t(now-s.ambRxAnyMs)<=240u;
    const bool carBusy=carLive&&s.ambRxIntervalMs!=0u&&s.ambRxIntervalMs<=LIGHTING_AMBIENT_CAR_BUSY_MS;
    if(carBusy)return false;
    if(carStreaming){
      const uint32_t since=uint32_t(now-s.ambRxAnyMs);
      if(since<LIGHTING_AMBIENT_FOLLOW_MIN_MS||since>LIGHTING_AMBIENT_FOLLOW_MAX_MS)return false;
      // 这一帧车机帧已经回过了（我们上一次发送晚于它）→ 等下一帧，别连发。
      if((int32_t)(s.ambTxMs-s.ambRxAnyMs)>=0)return false;
    }else{
      const bool urgent=s.ambCarPending;
      if(!urgent&&uint32_t(now-s.ambTxMs)<LIGHTING_AMBIENT_TX_INTERVAL_MS)return false;
    }
    if(uint32_t(now-s.ambTxMs)<LIGHTING_AMBIENT_TX_MIN_GAP_MS)return false;
    s.ambCarHandledMs=s.ambCarEventMs;
    s.ambCarPending=false;
  }
  if(s.ambLastValid){memcpy(s.ambPrev,s.ambLast,7);s.ambPrevValid=true;}
  s.ambTxMs=now;
  s.ambLastValid=true;s.ambLastMs=now;memcpy(s.ambLast,frame,7);
  out.can_id=0x679u;out.can_dlc=7;memcpy(out.data,frame,7);
  return true;
}
static void lightingService(){
  // 上电补发优先：0x331 首帧成功发出前（最多 5 s），灯光不抢 TX 屏障、
  // 不占 TWAI 队列。由 feifanEapNrTick() 更新，总开关
  // FEIFAN_EAP_NR_PRIORITY_HOLD=false 可恢复旧行为。
  if (__atomic_load_n(&eapNrPriorityHold, __ATOMIC_ACQUIRE)) return;
  const uint32_t now=millis();
  if(!canTxBarrierMutex||xSemaphoreTake(canTxBarrierMutex,0)!=pdTRUE){lightingSvcBusy++;return;}
  const uint32_t epoch=canTxBarrierState.epoch;
  const bool transport=!canTxAdministrativeHold&&!canUsbPassive()&&p4CanAllRunning()&&epoch!=0u&&(P4_BODY!=p4CanBusB()||twaiNonSummonAdmissionOpen());
  const bool ap=lightingApSnapshot(now);
  portENTER_CRITICAL(&stateMux);
  const uint8_t gear=gear118Raw;const uint32_t gearMs=gear118Ms;
  portEXIT_CRITICAL(&stateMux);
  portENTER_CRITICAL(&nagCtxMux);
  const bool speedValid=nagCtx.vehicleSpeedValid&&uint32_t(now-nagCtx.lastVehicleSpeedMs)<=500u;
  const int32_t speed=nagPartySpeedKphX100Pure(nagCtx.vehicleSpeedRaw);
  portEXIT_CRITICAL(&nagCtxMux);
  portENTER_CRITICAL(&blinkAMux);
  const bool blinkerBusy=activeTurn!=STALK_IDLE||blinkerTxRequestState.pendingDir!=0u;
  portEXIT_CRITICAL(&blinkAMux);
  CanFrame out={};out.bus=P4_BODY;bool send=false,stalkSend=false;uint8_t counter=0;bool requested=false;uint8_t strobeKind=0;
  // v3.36 does not carry the separate Unlock-more FFLab telemetry module;
  // keep the lighting runtime's ambient path enabled instead of referencing
  // an unavailable symbol from that optional module.
  const bool ffAlert=false;
  CanFrame ambOut={};ambOut.bus=P4_BODY;bool ambSend=false;
  // 0x3E9 强制远光决策独立成帧：不能和爆闪/补发列车共用 out 的 else-if 链，
  // 否则列车期间整拍不发 0x3E9，车机 decision=OFF 趁空窗把灯拉回近光。
  CanFrame bodyOut={};bodyOut.bus=P4_BODY;bool bodySend=false;uint8_t bodyCounter=0;bool bodyBeam=false;
  portENTER_CRITICAL(&lightingSettingsMux);
  auto &s=lightingState;
  if(s.epoch!=epoch){s=LightingRuntime{};s.epoch=epoch;s.strobe.manualStop=(lightingHighSec==LIGHTING_SEC_MANUAL);}
  if(!transport){s.run={};s.train={};s.dynamic={};s.dynSent=false;s.strobe=LightingStrobeRuntime{};s.strobe.manualStop=(lightingHighSec==LIGHTING_SEC_MANUAL);s.ambPhase2.timing=false;s.ambPhase3.timing=false;}
  else {
    ambSend=lightingAmbientStepLocked(s,now,ambOut,ffAlert);
    lightingAp1RunStepPure(s.run,lightingPermission&&ap&&activeTurnSignalVariant==TURN_SIGNAL_STALK,false,true,now);
    const bool beam=lightingPermission&&ap&&s.run.running&&!lightingStrobeOwns249(s.strobe);
    LightingBrakeSignalPure a={},b={};
    if(s.brakeSeen[0]&&uint32_t(now-s.brakeMs[0])<=300u)a=s.brake[0];
    if(s.brakeSeen[1]&&uint32_t(now-s.brakeMs[1])<=300u)b=s.brake[1];
    const auto brake=lightingMergeBrakePure(a,b);
    const bool driveFresh=gearMs!=0u&&uint32_t(now-gearMs)<=500u&&speedValid;
    lightingDynHighStepPure(s.dynamic,driveFresh?lightingBrakeMode:0u,brake.brake,brake.hard,gear,driveFresh?speed:0);
    requested=s.dynamic.requested;
    bool fresh=false,lit=false,cancel=false;
    lightingBeamReportPure(now,s.beam6Ms,s.beam6,s.beam5Ms,s.beam5,fresh,lit,cancel,s.beamD4,s.beam5Ms!=0u);
    if(fresh)s.beamLitNow=lit;
    LightingAp1TopupEventPure event={};
    bool train=false;
    if(!beam)lightingAp1PushResetPure(s.train);
    else if(fresh||s.train.left!=0u){
      const bool wasSpent=s.train.spent;
      train=lightingAp1TopupDuePure(s.train,beam,fresh,lit,s.carPushMs!=0u&&uint32_t(now-s.carPushMs)<120u,s.carPushMs,now,LIGHTING_TOPUP_PROFILE_RETRY,&event);
      // Lx 的 rearmTimeout：配额用尽即放弃，直到下一次真实拨杆重新武装。
      if(!wasSpent&&s.train.spent)s.rearmFailCount++;
    }
    // Own four-frame train yields to normal blinker work; never replace a real stalk action.
    strobeKind=lightingStrobePrepare(s.strobe,s.stalk,now,blinkerBusy,out);
    if(strobeKind){send=true;}
    else if(train&&!lightingStrobeOwns249(s.strobe)&&!blinkerBusy&&s.stalk.valid&&uint32_t(now-s.stalk.ms)<=200u&&uint32_t(now-s.lastStalkAttempt)>=10u&&((s.stalk.data[1]>>4)&3u)==0u&&(s.stalk.data[2]&15u)==0u){
      stalkSend=send=true;out.can_id=0x249u;out.can_dlc=4;memcpy(out.data,s.stalk.data,4);
      counter=(s.stalk.counter+1u)&15u;out.data[1]=(out.data[1]&0xc0u)|0x20u|counter;
      out.data[0]=leftStalkChecksumPure(out.data,counter);s.lastStalkAttempt=now;
    }
    if(s.body.valid&&uint32_t(now-s.body.ms)<=1500u&&uint32_t(now-s.lastBodyAttempt)>=20u&&(beam||requested||s.dynSent)){
      bodySend=true;bodyOut.can_id=0x3e9u;bodyOut.can_dlc=8;memcpy(bodyOut.data,s.body.data,8);
      // Preserve the car's brake request and all unrelated bits. No beam write on stop.
      if(requested)lightingApplyDynamicBrakePure(bodyOut.data,true);
      // 2026-12-07: keep AHLB override=1 + clear OffReason while forcing beam,
      // matching P4can-universal-noreboot-plus. Clearing the override bit let
      // AHB take the lamp back within 10 ms on lit roads (the "打架" fight).
      if(beam){bodyBeam=true;lightingApplyApForcedHighBeamPure(bodyOut.data,true,false);}
      bodyCounter=(s.body.counter+1u)&15u;bodyOut.data[6]=(bodyOut.data[6]&15u)|(bodyCounter<<4);
      bodyOut.data[7]=teslaAdditiveChecksumPure(0x3e9u,bodyOut.data);
    }
  }
  portEXIT_CRITICAL(&lightingSettingsMux);
  if(send){
    const esp_err_t result=p4CanSendFrame(&out);
    portENTER_CRITICAL(&lightingSettingsMux);
    if(result==ESP_OK){
      lightingTxOk++;if(strobeKind){lightingStrobeSent(s.strobe,s.stalk,strobeKind,out,now);}else{s.stalk.counter=counter;s.stalk.sent=true;s.stalk.sentMs=now;memcpy(s.stalk.last,out.data,out.can_dlc);
      lightingAp1PushSentPure(s.train);}
    }else {lightingTxFail++;if(strobeKind)lightingStrobeFailed(lightingState.strobe,strobeKind,now);}
    portEXIT_CRITICAL(&lightingSettingsMux);
  }
  if(bodySend){
    const esp_err_t bodyResult=p4CanSendFrame(&bodyOut);
    portENTER_CRITICAL(&lightingSettingsMux);
    if(bodyResult==ESP_OK){
      lightingTxOk++;
      if(bodyBeam)s.ap3e9TxOk++;
      s.body.counter=bodyCounter;s.body.sent=true;s.body.sentMs=now;
      memcpy(s.body.last,bodyOut.data,8);
      s.lastBodyAttempt=now;s.dynSent=requested;
    }else lightingTxFail++;
    portEXIT_CRITICAL(&lightingSettingsMux);
  }
  // 氛围闪是独立帧（0x679），与爆闪/AP 不共用 out，可在同一 tick 各发一帧。
  // 不在临界区内发送，避免 p4CanSendFrame 内部持锁造成嵌套。
  if(ambSend){
    const esp_err_t ambResult=p4CanSendFrame(&ambOut);
    if(ambResult==ESP_OK)lightingAmbientTxOk++;else lightingAmbientTxFail++;
  }
  xSemaphoreGive(canTxBarrierMutex);
}
// 爆闪时长守护：远光到点自动停、后雾灯按配置秒数换算边沿数。
// 每 5 ms 调用，放在 lightingService 之前；不动作者的提前停止保护，
// 只在作者原有停止路径之外追加一个可配置的时长上限。
static uint32_t lightingHighStartMs=0;
static bool lightingLastHighArmed=false;
static uint8_t lightingLastFogEdges=0;
// 后雾灯的绝对上限：从「开始活动」起算，超过 配置秒数 + 3 s 就强制收尾。
// 正常路径是边沿数减到 0 自停（每 100 ms 一帧）；这条只在计数异常、
// 模板过期发不出帧、或被外部写成很大的边沿数时兜底，保证不会无限闪。
static uint32_t lightingFogStartMs=0;
static bool lightingLastFogActive=false;
static void lightingDurationGuard(uint32_t now){
  portENTER_CRITICAL(&lightingSettingsMux);
  auto &s=lightingState.strobe;
  // 远光：armed 上升沿记录起点；达到配置秒数后走作者的 stopHigh 收尾（含 release）。
  if(s.high.armed&&!lightingLastHighArmed)lightingHighStartMs=now?now:1u;
  if(!s.high.armed){lightingHighStartMs=0;lightingLastHighArmed=false;}
  else{
    lightingLastHighArmed=true;
    // highSec=0 为「手动停止」；按住档 / 按住起闪由松手停止。其余按时长自动停。
    const bool holdStopped=lightingHighTriggerEff()==LIGHTING_HIGH_TRIG_HOLD||s.highHeld;
    if(!holdStopped&&lightingHighSec!=LIGHTING_SEC_MANUAL&&lightingHighStartMs&&
       (uint32_t)(now-lightingHighStartMs)>=((uint32_t)lightingHighSec*1000u)){
      lightingStrobeStopHigh(s);lightingLastHighArmed=false;lightingHighStartMs=0;
    }
  }
  // 后雾灯：作者在 observe 里固定写 LIGHTING_REAR_FOG_FLASHES*2(=40) 边沿，
  // 这里在上升沿按配置秒数改写（100 ms 半周期 => sec*10 边沿，2-15s => 20-150）。
  if(s.fogEdges!=0u&&lightingLastFogEdges==0u)s.fogEdges=(uint8_t)(lightingFogSec*10u);
  lightingLastFogEdges=s.fogEdges;
  // 绝对上限：只在「持续活动」超时的那一拍调一次停（之后 StartMs 归零，不重复调，
  // 免得反复重置 stall 计时把补发灭帧卡住）。
  const bool fogActive=(s.fogEdges!=0u||s.fogRelease);
  if(fogActive&&!lightingLastFogActive)lightingFogStartMs=now?now:1u;
  if(!fogActive)lightingFogStartMs=0;
  lightingLastFogActive=fogActive;
  if(fogActive&&lightingFogStartMs&&
     (uint32_t)(now-lightingFogStartMs)>=((uint32_t)lightingFogSec*1000u+3000u)){
    lightingStrobeStopFog(s);lightingFogStartMs=0;lightingLastFogActive=false;
  }
  portEXIT_CRITICAL(&lightingSettingsMux);
}
static void lightingTask(void*){for(;;){lightingDurationGuard(millis());lightingService();vTaskDelay(pdMS_TO_TICKS(5));}}
