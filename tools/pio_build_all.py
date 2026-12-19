# -*- coding: utf-8 -*-
"""
pio_build_all.py —— 挂在 PlatformIO 构建后的 post action 上。

一次 `pio run`（或 VS Code 里点 Build）同时产出两个包：

  dist/<项目名>-<ver>-ota.bin    升级包：App 钥匙页「固件升级」选它（写 app 槽）
  dist/<项目名>-<ver>-full.bin   全量包：USB 整片写 0x0（含 bootloader + 分区表 + otadata）
  dist/<项目名>-merged.bin       同上，固定名字 —— tools/flash.ps1 默认就读这个

为什么两个包不能混：
  · 升级包是**纯应用镜像**（1.1MB 左右），只能写进 app 分区；
  · 全量包是 bootloader(0x0) + 分区表(0x8000) + boot_app0/otadata(0xe000) + app(0x10000) 的拼接，
    写进 app 槽会被固件的 esp_ota_end 镜像校验拒掉（安全但白等）。

挂载方式（platformio.ini）：
  extra_scripts = post:tools/pio_build_all.py
"""

Import("env")  # noqa: F821  (PlatformIO 注入)

import os
import re
import shutil
import subprocess


def _read_version(project_dir):
    """从 src/version.h 取 CARKEY_FW_VERSION。"""
    path = os.path.join(project_dir, "src", "version.h")
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                m = re.search(r'CARKEY_FW_VERSION\s+"([^"]+)"', line)
                if m:
                    return m.group(1)
    except OSError:
        pass
    return "unknown"


def _read_app_offset(project_dir, env=None):
    """从 partitions.csv 找第一个 app 分区的 offset（C3 是 0x10000）。"""
    name = "partitions.csv"
    if env is not None:
        name = env.BoardConfig().get("build.partitions", name)
    path = name if os.path.isabs(name) else os.path.join(project_dir, name)
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                line = line.split("#", 1)[0].strip()
                if not line:
                    continue
                cols = [c.strip() for c in line.split(",")]
                if len(cols) >= 4 and cols[1] == "app":
                    return cols[3]
    except OSError:
        pass
    return "0x10000"


def _freq_str(raw):
    """f_flash 可能是 40000000L / 80M / 80 之类，统一成 esptool 认的 40m/80m。"""
    s = str(raw).upper().replace("L", "")
    if s.endswith("M"):
        return s[:-1].lower() + "m"
    try:
        hz = int(s)
        return "%dm" % max(1, hz // 1000000)
    except ValueError:
        return "80m"


def _merge(source, target, env):
    project_dir = env.subst("$PROJECT_DIR")
    build_dir = env.subst("$BUILD_DIR")
    app_bin = target[0].get_abspath()

    boot = os.path.join(build_dir, "bootloader.bin")
    parts = os.path.join(build_dir, "partitions.bin")
    if not (os.path.exists(boot) and os.path.exists(parts) and os.path.exists(app_bin)):
        print("[build-all] bootloader/partitions 还没生成，跳过合并")
        return

    framework = env.PioPlatform().get_package_dir("framework-arduinoespressif32") or ""
    boot_app0 = os.path.join(framework, "tools", "partitions", "boot_app0.bin")
    if not os.path.exists(boot_app0):
        print("[build-all] 找不到 boot_app0.bin，跳过合并")
        return

    e = str(env["PIOENV"])
    if "s3" in e:
        prefix = "carkey-s3"
    elif "c3" in e:
        prefix = "carkey-c3"
    else:
        prefix = "carkey-" + e
    dist = os.path.join(project_dir, "dist")
    os.makedirs(dist, exist_ok=True)

    ver = _read_version(project_dir)
    app_off = _read_app_offset(project_dir, env)
    mode = env.BoardConfig().get("build.flash_mode", "dio")
    freq = _freq_str(env.BoardConfig().get("build.f_flash", "80000000L"))
    flash_size = env.BoardConfig().get("upload.flash_size", "4MB")

    merged = os.path.join(dist, ("%s-merged.bin" % prefix))
    packed = os.path.join(dist, ("%s-%s-full.bin" % (prefix, ver)))
    ota = os.path.join(dist, ("%s-%s-ota.bin" % (prefix, ver)))

    python = env.subst("$PYTHONEXE")
    esptool = os.path.join(env.PioPlatform().get_package_dir("tool-esptoolpy") or "",
                           "esptool.py")

    cmd = [
        python, esptool, "--chip", env.BoardConfig().get("build.mcu", "esp32c3"), "merge_bin",
        "-o", merged,
        "--flash_mode", mode, "--flash_freq", freq, "--flash_size", flash_size,
        "0x0", boot,
        "0x8000", parts,
        "0xe000", boot_app0,
        app_off, app_bin,
    ]
    try:
        subprocess.check_call(cmd, stdout=subprocess.DEVNULL)
    except (subprocess.CalledProcessError, OSError) as exc:
        print("[build-all] merge_bin 失败：%s" % exc)
        return

    shutil.copyfile(merged, packed)
    shutil.copyfile(app_bin, ota)

    print("")
    print("[build-all] both packages ready:")
    print("[build-all]   OTA  (pick in app) : dist/%s  %.2f MB" %
          (os.path.basename(ota), os.path.getsize(ota) / 1048576.0))
    print("[build-all]   FULL (usb @0x0)   : dist/%s  %.2f MB" %
          (os.path.basename(packed), os.path.getsize(packed) / 1048576.0))
    print("[build-all]   alias (flash.ps1): dist/<项目名>-merged.bin")
    print("[build-all]   app offset %s, flash %s @ %s" % (app_off, mode, freq))


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", _merge)
