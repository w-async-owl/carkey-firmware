#pragma once
#include <Arduino.h>

/* ══════════════════════════════════════════════════════════════════════
   v1.46：BLE 控制通道（替代原来的 HTTP 网页）
   ──────────────────────────────────────────────────────────────────────
   WiFi 已彻底删除。配置、日志、OTA 全部走同一条 BLE 特征
   （CFG_SVC 4259C001 / CFG_CHR 4259C002），手机就是已经连着的那条 HID 链路。

   协议（写特征 → 读特征取响应）：

     写（ASCII，全部大写在 App 侧拼好）
       Q:status            生成状态 JSON
       Q:config            生成配置 JSON
       Q:power             生成功耗透视 JSON
       Q:clients           生成已连接设备 JSON
       Q:log               生成日志文本
       Q:scan:<sec>        扫描车机（2~10 秒，阻塞，OTA 期间拒绝）
       R<offset>           把读指针移到 offset（配合分片读）
       P:<k=v&k=v>         保存配置（同原 /api/config 的字段名）
       W:add,AA:BB:..      白名单添加
       W:clear             白名单清空
       H:on=1 / H:kick / H:restart / H:trust / H:unpair
       H:reboot（2.2.9；兼容 A:reboot；未配对可发但受安全/状态/60s 限频约束）
       A:unlock / A:lock / A:reboot
       B:<size>:<md5>      OTA 开始
       E:<md5>             OTA 结束（校验+切换分区+重启）

     写（二进制，首字节 0x01）
       0x01 | seq(4B LE) | data(≤500B)    OTA 数据片

     读
       有响应时返回 payload 片（≤480B）；Q: 的第一次读带 "#<总长>\n" 头。
       没有响应时返回判定状态文本（与旧版一致，App 的波形/台账继续用）。

   线程模型：写/读回调跑在 btc_task（栈 3072），只做 memcpy + 置标志；
   所有字符串拼接、NVS 写入、flash 写入都在主循环 bctlLoop() 里做。
   ══════════════════════════════════════════════════════════════════════ */

void bctlBegin();
void bctlLoop();

// 串口配置入口（UART0 收到一行 'P:...' 直接写 NVS，用于蓝牙写入不可用时的兜底）
void bctlSerialLine(const char* s);

// 以下两个由 hid_phone 的配置特征回调直接调用（btc_task，必须无阻塞）
// v1.49：带 conn_id —— 控制通道只接受已加密链路，高危命令还要认「我的手机」。
void   bctlOnWrite(const uint8_t* d, size_t n, uint16_t connId);
size_t bctlOnRead(char* out, size_t cap, uint16_t connId);

// OTA 进行中（含排队等待）：判定冻结、车机链路断开、拒绝新连接
bool bctlOtaActive();

// 读片大小（App 侧同值）
#define BCTL_CHUNK 480
