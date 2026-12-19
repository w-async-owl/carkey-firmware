#pragma once
#include <Arduino.h>

enum BleJobResult {
  BLE_JOB_NONE = 0,
  BLE_JOB_OK,
  BLE_JOB_NO_DEVICE,
  BLE_JOB_CONNECT_FAIL,
  BLE_JOB_NO_CHAR,
  BLE_JOB_HANDSHAKE_FAIL,
  BLE_JOB_AUTH_FAIL,
  BLE_JOB_TIMEOUT,
  BLE_JOB_NO_KEY,
  BLE_JOB_NO_ACK,     // v1.42：帧发出去 3 次都没等到 0x24 回执
  BLE_JOB_ACK_FAIL    // v1.42：车机回了回执，但结果是失败（res != 1）
};

void bleBegin();
void bleLoop();

/* 车机长连接保活：掉线自动补偿一条预处理任务（cmd=0） */
void bleKeepTick();

/* v2.2.3：解锁/锁车动作链排队或执行期间置 true，后台 keep 预热让路，
   避免预热 job 占住 BLE、把真正的控车任务饿死。 */
void bleSetControlPending(bool pending);
bool bleControlPending();

/* ★ v1.46：OTA 独占 —— 挂起车机链路（断开连接、清任务队列、不再扫描）。
   刷固件期间射频全部让给手机那条 BLE 链路。 */
void bleSuspend(bool on);

// 提交一个控车任务（非阻塞）。cmd: BYD_CMD_UNLOCK / BYD_CMD_LOCK
bool bleSubmit(uint8_t cmd, uint32_t* jobIdOut);
/* ★ 2026-12-14（走近解锁慢）：手机链路刚变成「可信」时，先把车机那边的
   **老钥匙会话**备好（预热任务 cmd=0），让那 0.7~0.9 秒的握手和 ARRIVE 的
   稳定判定并行，而不是等 ARRIVE 触发了才去握手。
   只能在主循环调用（会读 NVS / 排队列），不要在蓝牙回调里调。 */
void blePrearm();
// 预热接口已删除（v1.56：判定不再有外圈预警）。
// 动作链结束后立刻断开与车机的连接；正在发帧/队列有任务时什么都不做。
void bleReleaseLink();

/* ★ v1.93：请求丢掉「车机长连接」这条热链路（换车 / 改了 carMac / 换了协议族时）。
   ⚠ 只能置标志 —— 真正的 keepDrop() 在 blejob 任务里做。主循环直接调
   BLEClient::disconnect() 属于同步蓝牙栈调用，正是 v1.78~v1.80 三次挂死的来源。 */
void bleKeepDropReq();

// 扫描 N 秒并返回发现的设备列表（JSON 数组字符串）
String bleScanDevices(uint32_t ms);
// ★ 2.2.5.16：扫描 N 毫秒并把设备地址/名字/RSSI 逐条写进日志（只做诊断）
void bleRssiScanLog(uint32_t ms);

// 当前状态
bool bleBusy();
bool bleIdle();   // 2.2.9：任务没在跑且队列为空（重启/静默判定用）
// 到车机的那条 BLE 长连接还在不在（预热/控车后会留着复用）
bool bleLinked();
uint32_t bleLastJobId();
uint8_t bleLastCmd();
uint8_t bleLastResult();
uint32_t bleLastMs();
String bleGattDump();
String bleStatusJson();

// 最近一条控车回执（0x24 帧）：res=0xFF 表示没收到过；cmd 是它对应的指令。
// 只给锁车复核用 —— 有 result=1 才说明车机真的执行了那一帧。
uint8_t bleLastAckRes();
uint8_t bleLastAckCmd();
// v1.26：回执帧 payload[1] 的指令回显（0 = 车机没填）
uint8_t bleLastAckEcho();
uint32_t bleLastAckMs();

// 最近一次连接的设备地址（快照拷贝，跨任务安全）
String bleLastAddr();
// v1.38：写进调用方的定长缓冲，回调/主循环里用这个，别构造 String
void bleLastAddrInto(char* out, size_t cap);

// 最近一次任务的失败细节（如 t1/0、ks=0 k0、auth=96 k2）
String bleLastDetail();

/* v1.41：车况接口（bleKeyDoorBits / bleKeyDoorAgeMs / bleKeyBrake /
   bleKeyBrakeAgeMs / bleKeyPowerState）已全部删除 —— 状态帧不再解析，
   拉门上电、刹车上电、按车况确认锁车这三处一起下线。 */
