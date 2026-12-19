# 回读诊断：不猜，直接把芯片里的东西读出来看
#
# 默认只读三小块（几秒）：
#   1. flash_id        —— 芯片型号、真实容量、当前 flash 参数
#   2. 0x8000  4KB     —— 分区表
#   3. 0x11000 8KB     —— OTA 选区（otadata）：为空=引导 app0；有数据=按它选槽
#   4. 0x20000 32B     —— 应用镜像头（0xE9 = 有效镜像）
#
# 用法：
#   .\verify.ps1 -Port COM5
#   .\verify.ps1 -Port COM5 -Full      # 再整体回读 1.2MB 逐字节比对

param(
    [string]$Port = "",
    [switch]$Full,
    [string]$Bin = ""
)

$ErrorActionPreference = "Stop"

$py  = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\python.exe"
$esp = Join-Path $env:USERPROFILE ".platformio\packages\tool-esptoolpy\esptool.py"
if ($Bin -eq "") { $Bin = Join-Path $PSScriptRoot "..\dist\carkey-c3-merged.bin" }

$common = @("--chip", "esp32c3")
if ($Port -ne "") { $common += @("--port", $Port) }
$common += @("--baud", "460800", "--before", "default_reset")

function Read-Region([int]$addr, [int]$len, [string]$tag) {
    $tmp = Join-Path $env:TEMP ("c3-" + $tag + ".bin")
    & $py $esp @common read_flash ("0x{0:X}" -f $addr) ("0x{0:X}" -f $len) $tmp | Out-Null
    return [System.IO.File]::ReadAllBytes($tmp)
}

Write-Host "=== 1. 芯片 / flash ===" -ForegroundColor Cyan
& $py $esp @common flash_id

Write-Host ""
Write-Host "=== 2. 分区表 @0x8000 ===" -ForegroundColor Cyan
$pt = Read-Region 0x8000 0x1000 "pt"
$found = 0
for ($e = 0; $e -lt 12; $e++) {
    $base = $e * 32
    $magic = $pt[$base] -bor ($pt[$base + 1] -shl 8)
    if ($magic -ne 0x50AA) { break }
    $type = $pt[$base + 2]
    $sub = $pt[$base + 3]
    $pOff = [BitConverter]::ToUInt32($pt, $base + 4)
    $pSize = [BitConverter]::ToUInt32($pt, $base + 8)
    $label = [System.Text.Encoding]::ASCII.GetString($pt, $base + 12, 16).Trim([char]0)
    $tName = switch ($type) { 0 { "app" } 1 { "data" } default { "?" } }
    Write-Host ("  {0,-10} {1}/{2} off=0x{3:X6} size=0x{4:X6}" -f $label, $tName, $sub, $pOff, $pSize)
    $found++
}
if ($found -eq 0) {
    Write-Host "  ✗ 读不到分区表（0x50AA 魔数不在）—— 分区表没写进去，或写到了别处" -ForegroundColor Red
}

Write-Host ""
Write-Host "=== 3. OTA 选区 @0x11000 ===" -ForegroundColor Cyan
$od = Read-Region 0x11000 0x2000 "otadata"
$blank = $true
foreach ($b in $od) { if ($b -ne 0xFF) { $blank = $false; break } }
if ($blank) {
    Write-Host "  空（全 0xFF）→ bootloader 会引导 app0，正常" -ForegroundColor Green
} else {
    $seq = [BitConverter]::ToUInt32($od, 0)
    $state = [BitConverter]::ToUInt32($od, 24)
    Write-Host ("  非空：seq={0} state={1} —— bootloader 会按这里选槽" -f $seq, $state) -ForegroundColor Yellow
    Write-Host "  ⚠ 若它指向 app1 而 app1 是空的，就会「引导失败→复位」死循环。擦一下就好。" -ForegroundColor Yellow
}

Write-Host ""
Write-Host "=== 4. 应用镜像头 @0x20000 ===" -ForegroundColor Cyan
$hdr = Read-Region 0x20000 0x20 "apphdr"
$hex = ($hdr | ForEach-Object { $_.ToString('X2') }) -join ' '
Write-Host ("  " + $hex)
if ($hdr[0] -eq 0xE9) {
    Write-Host "  ✓ 0xE9 = 有效应用镜像（magic 正确）" -ForegroundColor Green
} elseif ($hdr[0] -eq 0xFF) {
    Write-Host "  ✗ 0xFF = 这里是空片 —— 应用没写到 0x20000" -ForegroundColor Red
} else {
    Write-Host ("  ✗ 头字节 0x{0:X2}，不是合法镜像" -f $hdr[0]) -ForegroundColor Red
}

if ($Full) {
    Write-Host ""
    Write-Host "=== 5. 整体回读比对（约 30 秒）===" -ForegroundColor Cyan
    if (-not (Test-Path $Bin)) { throw "找不到镜像：$Bin" }
    $img = [System.IO.File]::ReadAllBytes((Resolve-Path $Bin).Path)
    $readLen = [math]::Ceiling($img.Length / 4096) * 4096
    $rb = Read-Region 0 $readLen "full"
    $n = [math]::Min($img.Length, $rb.Length)
    $firstDiff = -1
    $diff = 0
    for ($i = 0; $i -lt $n; $i++) {
        if ($img[$i] -ne $rb[$i]) { if ($firstDiff -lt 0) { $firstDiff = $i }; $diff++ }
    }
    if ($firstDiff -lt 0) {
        Write-Host "  ✓ flash 内容与本地镜像完全一致 → 写没问题，问题在引导/运行" -ForegroundColor Green
    } else {
        Write-Host ("  ✗ 第 0x{0:X} 处开始不一致，共 {1} 字节不同" -f $firstDiff, $diff) -ForegroundColor Red
    }
}
