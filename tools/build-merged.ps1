# 重新生成 dist\carkey-<board>-merged.bin（0x0 起一整包，供 tools/flash.ps1 用）
#
# 用法：
#   .\build-merged.ps1 -Board c3
#   .\build-merged.ps1 -Board s3
#   .\build-merged.ps1 -Env diag-c3        # 自检固件
#   .\build-merged.ps1 -Board c3 -Mode dout -Freq 40m    # 慢速 flash 版
#
# 说明：正常的 pio run 已经会自动产 merged.bin（tools/pio_build_all.py 里做同样的事），
# 这个脚本是手动补救/自定义参数时用的。

param(
    [ValidateSet("c3", "s3")][string]$Board = "c3",
    [string]$Env = "",
    # 镜像头里的 flash 参数：ROM 按它来配置 SPI，所以必须与构建一致
    [string]$Mode = "dio",
    [string]$Freq = "80m",
    # 应用起始地址，必须和 partitions/<board>.csv 的 app0 offset 一致
    [string]$AppOffset = "0x10000"
)

$ErrorActionPreference = "Stop"

if ($Env -eq "") { $Env = $Board }

$proj = Split-Path $PSScriptRoot -Parent
$build = Join-Path $proj ".pio\build\$Env"
$bootApp0 = Join-Path $env:USERPROFILE ".platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin"

$chip = if ($Board -eq "s3") { "esp32s3" } else { "esp32c3" }
$size = if ($Board -eq "s3") { "16MB" }    else { "4MB" }

$outName = if ($Env -eq $Board) { "carkey-$Board-merged.bin" } else { "carkey-$Board-$Env-merged.bin" }
$out = Join-Path $proj "dist\$outName"

foreach ($f in @("bootloader.bin", "partitions.bin", "firmware.bin")) {
    if (-not (Test-Path (Join-Path $build $f))) {
        throw "缺少 $Env 的 $f —— 先跑  pio run -e $Env"
    }
}

New-Item -ItemType Directory -Force -Path (Split-Path $out) | Out-Null

$py  = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\python.exe"
$esp = Join-Path $env:USERPROFILE ".platformio\packages\tool-esptoolpy\esptool.py"

& $py $esp --chip $chip merge_bin -o $out `
    --flash_mode $Mode --flash_freq $Freq --flash_size $size `
    0x0     (Join-Path $build "bootloader.bin") `
    0x8000  (Join-Path $build "partitions.bin") `
    0xe000  $bootApp0 `
    $AppOffset (Join-Path $build "firmware.bin")

Write-Host ("生成：" + $out + "  " + (Get-Item $out).Length + " 字节") -ForegroundColor Green
