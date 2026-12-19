#include "prox.h"
#include "logbuf.h"
#include "hid_phone.h"
#include "cfg.h"

/* ══════════════════════════════════════════════════════════════════════
   v1.56：链路状态判定（无信号值）
   ──────────────────────────────────────────────────────────────────────
   只有两个计时器：

     linkSince : 当前这条 HID 链路是什么时候连上的
     lostSince : 这条链路是什么时候断的

   到场 = 链路连续在线 >= unlockStabSec（默认 2 秒）
   离开 = 断开持续 >= leaveSec（0~20 秒，用户可设）

   没有采样窗、没有中位数、没有投票、没有阈值。链路层已经替我们做过
   CRC/重传/超时，应用层再猜一次只会把「通」猜成「远」。
   ══════════════════════════════════════════════════════════════════════ */

static volatile bool g_present = false;
static volatile bool g_leaving = false;
static volatile bool g_hold = false;
static volatile int g_evt = PROX_EVT_NONE;

static volatile uint32_t g_linkSince = 0;   // 当前链路起点（0=没连）
static volatile uint32_t g_lostSince = 0;   // 本次断开起点（0=没断）
static volatile uint32_t g_lastUpMs = 0;    // 最后一次确认在线
static volatile uint32_t g_leaveStart = 0;
static volatile uint32_t g_leaveWin = 15;
/* ★ 2026-12-14：判定「链路稳定多久」时，计时要从**连接建立**起算。
   记下「这条可信链路在我们第一次看到它时已经连了多久」，
   之后用 (now - g_linkSince) + 这个值 —— 手机回连走 SMP 的那 2~4 秒不再白等。 */
static volatile uint32_t g_connAgeAtUp = 0;

static SemaphoreHandle_t g_mux = nullptr;

static void postEvt(int e) {
  if (g_mux) xSemaphoreTake(g_mux, portMAX_DELAY);
  g_evt = e;
  if (g_mux) xSemaphoreGive(g_mux);
}

void proxBegin() {
  if (!g_mux) g_mux = xSemaphoreCreateMutex();
  logAdd("prox: link-state only (no rssi)");
}

/* 冻结/解冻。解冻时把两个计时器都重置到「现在」：
   冻结期间发生的断链/回连不算证据，否则一次车控链跑完就会立刻补一个
   LEAVE（把车锁上）或 ARRIVE（把车打开）。 */
void proxSetHold(bool on) {
  if (g_hold == on) return;
  g_hold = on;
  if (on) {
    logAdd("judge pause");
    return;
  }
  uint32_t now = millis();
  bool up = hidConnected();
  g_linkSince = up ? now : 0;
  g_lostSince = up ? 0 : now;
  g_connAgeAtUp = 0;    /* 冻结期间发生了什么都不算证据：解冻后重新数 ustab */
  g_leaving = false;
  g_leaveStart = 0;
  logAdd("judge resume");
}

bool proxHeld() { return g_hold; }

void proxLoop() {
  static uint32_t last = 0;
  /* 50ms 看一眼链路状态。这里不碰射频，成本就是一次 bool 读。 */
  if (millis() - last < 50) return;
  last = millis();
  if (g_hold) return;

  uint32_t now = millis();
  bool up = hidConnected();

  if (up) {
    g_lastUpMs = now;
    g_lostSince = 0;
    if (!g_linkSince) {
      g_linkSince = now;
      /* 这条链路在我们看到它时已经连了多久（手机回连走 SMP 的那段时间也算进去） */
      g_connAgeAtUp = hidLinkUpMs();
      logf("link up");
    }
    if (!g_present) {
      uint32_t stable = cfgUnlockStabSec() * 1000UL;
      /* ★★★ 2026-12-14（用户：「走进后回连慢，到车边要等十秒」）：
         稳定时长从**这条链路连上的那一刻**算起，而不是从「我们发现它已经可信」
         才开始计 —— 手机回连要先走完 SMP（2~4 秒，RPA 轮换后更久），
         这段时间人已经走到车边了；以前从可信那一刻重新数满 ustab（默认 2 秒），
         等于白等一整段。现在加密一完成就能立刻判到场。
         提前的只是计时起点：进这个分支的前提仍然是「已加密 + 可信」，
         安全判据（由 hidConnected 把关）一点没松。

         ★ 2026-12-14（审查）：SMP 那段只作为**有限补偿**（最多 3 秒）。
         不加上限时，ustab≤4 的用户等于没有稳定窗（SMP 2.5s 就把 2s 吃光了）；
         加个上限既保住「加密完成即可判到场」，又不至于让 ustab 形同虚设。 */
      uint32_t credit = g_connAgeAtUp;
      if (credit > 3000) credit = 3000;
      uint32_t stableFor = (now - g_linkSince) + credit;
      if (stableFor >= stable) {
        g_present = true;
        g_leaving = false;
        g_leaveStart = 0;
        postEvt(PROX_EVT_ARRIVE);
        logf("ARRIVE link=%lums up=%lums stab=%lus",
             (unsigned long)stableFor, (unsigned long)(now - g_linkSince),
             (unsigned long)(stable / 1000));
      }
    }
    return;
  }

  /* ── 链路断开 ─────────────────────────────────────────────────── */
  if (g_linkSince) {
    g_linkSince = 0;
    g_lostSince = now;
    logf("link down");
  }
  if (!g_present) return;

  uint32_t win = cfgLeaveSec();
  if (win > 20) win = 20;
  if (!g_leaving) {
    g_leaving = true;
    g_leaveStart = now;
    g_leaveWin = win;
    logf("leave win %lus", (unsigned long)win);
  }
  uint32_t gone = (now - g_lostSince) / 1000;
  if (win == 0 || gone >= win) {
    g_present = false;
    g_leaving = false;
    g_leaveStart = 0;
    postEvt(PROX_EVT_LEAVE);
    logf("LEAVE drop %lus", (unsigned long)gone);
  }
}

int proxTakeEvent() {
  int e = PROX_EVT_NONE;
  if (g_mux) xSemaphoreTake(g_mux, portMAX_DELAY);
  e = g_evt;
  g_evt = PROX_EVT_NONE;
  if (g_mux) xSemaphoreGive(g_mux);
  return e;
}

bool proxPresent() { return g_present; }

void proxForceRearm() {
  g_present = false;
  g_leaving = false;
  g_leaveStart = 0;
  g_linkSince = hidConnected() ? millis() : 0;
  g_lostSince = hidConnected() ? 0 : millis();
  g_connAgeAtUp = 0;
  logAdd("rearm");
}

bool proxLeaving() { return g_leaving; }

uint32_t proxLeaveLeftSec() {
  if (!g_leaving || !g_leaveStart) return 0;
  uint32_t e = (millis() - g_leaveStart) / 1000;
  uint32_t w = g_leaveWin;
  return e >= w ? 0 : (w - e);
}

uint32_t proxLinkUpSec() {
  if (!g_linkSince) return 0;
  return (millis() - g_linkSince) / 1000;
}

String proxStatusJson() {
  String j = "{";
  j += "\"present\":" + String(g_present ? "true" : "false") + ",";
  j += "\"leaving\":" + String(g_leaving ? "true" : "false") + ",";
  j += "\"leftSec\":" + String(proxLeaveLeftSec()) + ",";
  j += "\"win\":" + String(cfgLeaveSec()) + ",";
  j += "\"stab\":" + String(cfgUnlockStabSec()) + ",";
  j += "\"link\":" + String(proxLinkUpSec()) + ",";
  j += "\"hold\":" + String(g_hold ? "true" : "false") + ",";
  j += "\"phone\":" + String(hidConnected() ? "true" : "false") + ",";
  j += "\"peers\":" + String(hidPeerCount());
  j += "}";
  return j;
}
