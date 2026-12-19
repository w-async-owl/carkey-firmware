# -*- coding: utf-8 -*-
# 发布 carkey-c3 v1.92 到 GitHub Release（用本机已授权的 git 凭据）
param(
  [Parameter(Mandatory = $true)][string]$Owner,
  [Parameter(Mandatory = $true)][string]$Repo,
  [Parameter(Mandatory = $true)][string]$Tag,
  [Parameter(Mandatory = $true)][string]$Title,
  [Parameter(Mandatory = $true)][string]$NotesFile,
  [Parameter(Mandatory = $true)][string[]]$Assets
)

$env:GIT_TERMINAL_PROMPT = '0'
$cred = "protocol=https`nhost=github.com`n`n" | git credential fill 2>&1
$tok = ($cred | Select-String '^password=' | ForEach-Object { $_.Line.Substring(9) })
if (-not $tok) { Write-Host '拿不到凭据（先在仓库里 push 一次）' -ForegroundColor Red; exit 1 }
$hdr = @{ Authorization = "token $tok"; Accept = 'application/vnd.github+json'; 'User-Agent' = 'carkey-release' }

# -File 传进来的数组会变成一个逗号串，这里拆开
$Assets = @($Assets | ForEach-Object { $_ -split ',' } | Where-Object { $_.Trim().Length -gt 0 } | ForEach-Object { $_.Trim() })
if ($Assets.Count -eq 0) { Write-Host '没有附件' -ForegroundColor Red; exit 1 }

function Invoke-Api {
  param([string]$Method, [string]$Url, $Body, [string]$ContentType)
  $p = @{ Method = $Method; Uri = $Url; Headers = $hdr; ErrorAction = 'Stop' }
  if ($Body -ne $null) {
    $p.Body = [Text.Encoding]::UTF8.GetBytes(($Body | ConvertTo-Json -Depth 5 -Compress))
    $p.ContentType = 'application/json; charset=utf-8'
  }
  return Invoke-RestMethod @p
}

# 已存在就复用
$rel = $null
try {
  $rel = Invoke-Api GET "https://api.github.com/repos/$Owner/$Repo/releases/tags/$Tag"
  Write-Host "Release $Tag 已存在，复用 (id=$($rel.id))" -ForegroundColor Yellow
} catch {
  $body = @{
    tag_name         = $Tag
    target_commitish = 'main'
    name             = $Title
    body             = [IO.File]::ReadAllText($NotesFile, [Text.Encoding]::UTF8)
    draft            = $false
    prerelease       = $false
  }
  $rel = Invoke-Api POST "https://api.github.com/repos/$Owner/$Repo/releases" $body
  Write-Host "已创建 Release $Tag (id=$($rel.id))" -ForegroundColor Green
}

foreach ($a in $Assets) {
  $name = Split-Path $a -Leaf
  $size = (Get-Item $a).Length
  Write-Host ("上传 {0} ({1:N2} MB)…" -f $name, ($size / 1MB)) -NoNewline
  $up = @{
    Method      = 'Post'
    Uri         = "https://uploads.github.com/repos/$Owner/$Repo/releases/$($rel.id)/assets?name=$([uri]::EscapeDataString($name))"
    Headers     = $hdr
    ContentType = 'application/octet-stream'
    InFile      = $a
    ErrorAction = 'Stop'
  }
  $r = Invoke-RestMethod @up
  Write-Host " ✓ ($([math]::Round($r.size/1MB,2)) MB)" -ForegroundColor Green
}

Write-Host "`n发布地址: $($rel.html_url)" -ForegroundColor Cyan
exit 0
