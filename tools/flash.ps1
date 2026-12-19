# 整包烧写 CarKey 固件（bootloader + 分区表 + boot_app0 + 应用一起写 0x0）
#
# 为什么要有这个脚本：
#   只烧 firmware.bin 到 app 分区、不写 bootloader/分区表时，板上残留的旧 otadata
#   可能指向空槽 → 「ROM 横幅 → 立刻复位」无限循环，表现就是「串口一直循环、蓝牙搜不到」。
#   整包写 0x0 一步到位；代价是**会清 NVS**（绑定 / 钥匙 / 名单 / 参数全丢）。
#
# 用法：
#   .\flash.ps1 -Board c3 -Port COM5
#   .\flash.ps1 -Board s3 -Port COM7 -EraseAll     # 连 NVS 一起清
#   .\flash.ps1 -Board s3 -Bin ..\dist\carkey-s3-2.0.1-full.bin
#
# -Board 决定：芯片型号、flash 大小、默认镜像名。

param(
    [ValidateSet("c3", "s3")][string]$Board = "c3",
    [string]$Port = "",
    [switch]$EraseAll,
    [string]$Bin = ""
)

$ErrorActionPreference = "Stop"

$py  = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\python.exe"
$esp = Join-Path $env:USERPROFILE ".platformio\packages\tool-esptoolpy\esptool.py"

$chip  = if ($Board -eq "s3") { "esp32s3" } else { "esp32c3" }
$size  = if ($Board -eq "s3") { "16MB" }    else { "4MB" }
$baud  = if ($Board -eq "s3") { "921600" }  else { "460800" }

if ($Bin -eq "") {
    $Bin = Join-Path $PSScriptRoot ("..\dist\carkey-$Board-merged.bin")
}
if (-not (Test-Path $Bin)) {
    throw "找不到镜像：$Bin`n先跑  pio run -e $Board  （或 tools/build-merged.ps1 -Env $Board）"
}
if (-not (Test-Path $py)) {
    throw "找不到 PlatformIO 的 python：$py"
}

Write-Host ("板型：" + $Board + "  芯片：" + $chip + "  flash：" + $size)
Write-Host ("镜像：" + (Resolve-Path $Bin).Path + "  " + (Get-Item $Bin).Length + " 字节")
if ($Port -eq "") {
    Write-Host "未指定 -Port，交给 esptool 自动找串口" -ForegroundColor Yellow
}

$common = @("--chip", $chip)
if ($Port -ne "") { $common += @("--port", $Port) }
$common += @("--baud", $baud, "--before", "default_reset", "--after", "hard_reset")

if ($EraseAll) {
    Write-Host "整片擦除（含 NVS，绑定/钥匙/名单会丢）…" -ForegroundColor Yellow
    & $py $esp @common erase_flash
}

Write-Host "写入 0x0 …" -ForegroundColor Cyan
& $py $esp @common write_flash -z --flash_mode dio --flash_freq 80m --flash_size $size 0x0 $Bin

Write-Host ""
Write-Host "完成。打开串口 115200 应看到：" -ForegroundColor Green
Write-Host "  === CarKey v2.0.1 ==="
if ($Board -eq "s3") {
    Write-Host "  chip=ESP32-S3 cores=2 flash=16MB cpu=80MHz heap=xxxxxx"
} else {
    Write-Host "  chip=ESP32-C3 cores=1 flash=4MB cpu=160MHz heap=xxxxxx"
}
Write-Host "  [CFG] phones=0 key=empty leave=15s stab=2s txp=7"
Write-Host "  === READY ==="
