# 从账号密码算老钥匙蓝牙密码（pwd14）
#
# 官方口径（与 Android 端 pwd14Of / 鸿蒙端 LegacySetup.pwdHex14 完全一致）：
#     pwd14 = MD5(账号密码) 取前 14 字节 → 28 位十六进制
# 车机只认这 14 字节 + 授权手机号（11 位 uid11）。
#
# 用法：
#   .\mkpwd.ps1 -Password "你的比亚迪App登录密码"
#
# 然后把输出的两条命令粘到串口（115200，USB 口）：

param(
    [Parameter(Mandatory = $true)]
    [string]$Password,

    [string]$Phone = ""
)

$bytes = [System.Text.Encoding]::UTF8.GetBytes($Password)
$md5 = [System.Security.Cryptography.MD5]::Create()
$hash = $md5.ComputeHash($bytes)
$pwd14 = (($hash[0..13] | ForEach-Object { $_.ToString('x2') }) -join '').ToUpper()

Write-Host ""
Write-Host "legacyPwd   = $pwd14" -ForegroundColor Green

if ($Phone -ne "") {
    $digits = ($Phone -replace '[^0-9]', '')
    if ($digits.Length -ne 11) {
        Write-Host "警告：手机号应为 11 位，当前 $($digits.Length) 位" -ForegroundColor Yellow
    }
    Write-Host ""
    Write-Host "把下面这一行粘到串口（一行为一条命令，回车结束）：" -ForegroundColor Cyan
    Write-Host ("P:legacy=1&legacyPwd=" + $pwd14 + "&legacyPhone=" + $digits) -ForegroundColor White
} else {
    Write-Host ""
    Write-Host "把下面这一行粘到串口，<手机号> 换成车机授权的那台手机号（11 位）：" -ForegroundColor Cyan
    Write-Host ("P:legacy=1&legacyPwd=" + $pwd14 + "&legacyPhone=<手机号>") -ForegroundColor White
}
Write-Host ""
Write-Host "写完发一条 DSTATUS 核对：legacy=true / legacyCred=true / legacyPhoneTail=后4位" -ForegroundColor DarkGray
