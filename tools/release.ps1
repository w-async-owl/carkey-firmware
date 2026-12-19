# -*- coding: utf-8 -*-
<#
.SYNOPSIS
  一条命令发版：编译 → 打 tag → 建 Release（带两个 bin）。

.DESCRIPTION
  版本号来自 src/version.h 的 CARKEY_FW_VERSION，tag 形如 v1.92。
  附件：dist/carkey-c3-<ver>-ota.bin（App OTA）与 -full.bin（USB 0x0）。
  发布说明自动从 README 的「变更记录」表里抓当前版本那一行。

  默认是**演练**（只编译 + 打印将要做的事）；
  加 -Publish 才真的打 tag、推送、建 Release。
  装了 GitHub CLI（gh）就全自动建；没装则打印网页发布步骤。

.EXAMPLE
  .\tools\release.ps1                 # 演练：编译 + 打印
  .\tools\release.ps1 -Publish        # 真发
  .\tools\release.ps1 -Publish -Draft # 发成草稿
#>
param(
  [switch]$Publish,
  [switch]$Draft
)

$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
$ErrorActionPreference = 'Stop'

# ── 1. 版本号 ────────────────────────────────────────────────────────
$m = Select-String -Path 'src\version.h' -Pattern 'CARKEY_FW_VERSION\s+"([^"]+)"'
if (-not $m) { Write-Host "读不到版本号" -ForegroundColor Red; exit 1 }
$ver = $m.Matches[0].Groups[1].Value
$tag = "v$ver"
Write-Host "固件版本 : $ver" -ForegroundColor Cyan
Write-Host "发布 tag : $tag" -ForegroundColor Cyan

# ── 2. 工作区检查 ────────────────────────────────────────────────────
$dirty = @(git status --porcelain | Where-Object { $_ -notmatch '^\?\? dist/' })
if ($dirty.Count -gt 0) {
  Write-Host "`n工作区还有未提交的改动：" -ForegroundColor Yellow
  $dirty | ForEach-Object { Write-Host "  $_" }
  Write-Host "请先 commit（Release 的 tag 要指向一个已推送的提交）。" -ForegroundColor Yellow
  if ($Publish) { exit 1 }
}

# ── 3. 编译 ──────────────────────────────────────────────────────────
Write-Host "`n编译中…" -ForegroundColor Cyan
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run | Out-Null
if ($LASTEXITCODE -ne 0) { Write-Host "编译失败" -ForegroundColor Red; exit 1 }

$ota  = Join-Path $root "dist\carkey-c3-$ver-ota.bin"
$full = Join-Path $root "dist\carkey-c3-$ver-full.bin"
foreach ($f in @($ota, $full)) {
  if (-not (Test-Path $f)) { Write-Host "缺少产物: $f" -ForegroundColor Red; exit 1 }
}

# ── 4. 发布说明：从 README 变更记录抓当前版本那一行 ──────────────────
$notes = "固件 v$ver`n`n"
$row = Select-String -Path 'README.md' -Pattern "^\|\s*$([regex]::Escape($ver))\s*\|" | Select-Object -First 1
if ($row) {
  $cells = $row.Line.Trim().Trim('|').Split('|')
  if ($cells.Count -ge 2) { $notes += $cells[1].Trim() + "`n`n" }
}
$notes += @"
## 附件说明
- carkey-c3-$ver-ota.bin   App「钥匙页 → 固件升级」选它，写入非运行槽，约 3~5 分钟
- carkey-c3-$ver-full.bin  USB 整片写 0x0（首次刷机 / 救砖 / 换分区表时用）

刷完串口应看到：=== CarKey v$ver === 与 OTA run=app0 next=app1

全文见 README 第 11 节变更记录。
"@

$notesFile = Join-Path $env:TEMP "carkey-release-$ver.md"
[IO.File]::WriteAllText($notesFile, $notes, (New-Object Text.UTF8Encoding($false)))

# ── 5. 打印 / 执行 ───────────────────────────────────────────────────
Write-Host "`n产物：" -ForegroundColor Cyan
Get-Item $ota, $full | ForEach-Object { "  {0}  {1:N2} MB" -f $_.Name, ($_.Length / 1MB) }
Write-Host "`n发布说明：" -ForegroundColor Cyan
Get-Content $notesFile -Encoding utf8 | ForEach-Object { "  $_" }

$repoUrl = (git remote get-url origin) -replace '\.git$', ''
if (-not $Publish) {
  Write-Host "`n（演练模式，没有改动远端）" -ForegroundColor Yellow
  Write-Host "真发：.\tools\release.ps1 -Publish"
  exit 0
}

# tag + 推送
git rev-parse -q --verify "refs/tags/$tag" | Out-Null
if ($LASTEXITCODE -eq 0) { git tag -d $tag | Out-Null }
git tag -a $tag -m "carkey-c3 $ver"
git push origin $tag

$gh = Get-Command gh -ErrorAction SilentlyContinue
if ($gh) {
  $ghArgs = @('release', 'create', $tag, $ota, $full,
              '--title', "carkey-c3 $ver", '--notes-file', $notesFile)
  if ($Draft) { $ghArgs += '--draft' }
  & gh @ghArgs
  Write-Host "`n已发布：$repoUrl/releases/tag/$tag" -ForegroundColor Green
} else {
  Write-Host "`n没装 gh，用网页发（30 秒）：" -ForegroundColor Yellow
  Write-Host "  1) 打开 $repoUrl/releases/new?tag=$tag"
  Write-Host "  2) 标题填：carkey-c3 $ver"
  Write-Host "  3) 说明粘贴（文件已生成）：$notesFile"
  Write-Host "  4) 附件拖入："
  Write-Host "       $ota"
  Write-Host "       $full"
}
