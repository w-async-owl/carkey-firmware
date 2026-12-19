#pragma once
#include <Arduino.h>

/**
 * v1.19：给 App 看的「为什么动 / 为什么没动」。
 *
 * 第一行是活状态（一行、定格式）：
 *   v1.20 p<在场> lv<离开窗> br<RSSI> n<进入阈值> f<离开阈值> hold<秒>
 *         pl<计划tag>/<已发步数>/<总步数> car<车机链路> c<可信手机数> b<绑定数>
 * 后面每行一条最近的决策（最多 10 条，新的在后）：
 *   ARRIVE br=-45 n=-70 en=1
 *   ARRIVE -> hold 12s
 *   S 05 job=7
 *   R 05 ok
 *   UNLOCK fail r=3 retry 1
 *   LEAVE en=1
 *
 * App 通过配置特征 4259C002 读取（同时还能写 APON/APOFF）。
 */
String planStatusText();

/** 2.2.9：动作链/冷静期挂起中（重启安全判定用） */
bool planBusy();

/* ★★★ v1.30：给蓝牙读回调用的缓存副本。
   为什么必须缓存：App 每 800ms 读一次配置特征，而读回调跑在**蓝牙协议栈任务**
   里，那个任务的栈只有 3072 字节。planStatusText() 要开 char[200] + 10 个 String
   对象 + 一堆拼接，栈上要吃掉七八百字节，叠在协议栈自己的读事件链上就是栈溢出 ——
   表现就是「手机刚认证完就 PANIC」。改成主循环每 400ms 算一次存成纯 C 字符串，
   回调里只做一次拷贝。代价最多 0.4 秒的状态滞后，换掉一个必崩点。 */
void planStatusCacheRefresh();
const char* planStatusCached();
