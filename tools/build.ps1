<#
一键编译 / 烧录 / 监视 ESP32-S3-Touch-LCD-7 官方 LVGL demo

用法（项目根目录下执行）：
    .\tools\build.ps1                  # 编译 + 烧录 + 监视（只有一个串口时自动选）
    .\tools\build.ps1 -Port COM5       # 指定串口
    .\tools\build.ps1 -BuildOnly       # 只编译，不烧录
    .\tools\build.ps1 -Clean           # 清除缓存后重新编译

退出串口监视：Ctrl + ]
#>
param(
    [string]$Port,
    [switch]$BuildOnly,
    [switch]$Clean
)

$ErrorActionPreference = 'Stop'

$RootDir   = Split-Path -Parent $PSScriptRoot
$AppDir    = Join-Path $RootDir 'app'
$EnvScript = Join-Path $PSScriptRoot 'idf_env.ps1'

. $EnvScript

Push-Location $AppDir
try {
    if ($Clean) {
        Write-Host '[build] 清除构建缓存' -ForegroundColor Yellow
        idf.py fullclean
    }

    if (-not (Test-Path 'sdkconfig')) {
        Write-Host '[build] 首次构建，设置目标芯片为 esp32s3' -ForegroundColor Cyan
        idf.py set-target esp32s3
    }

    if ($BuildOnly) {
        idf.py build
        return
    }

    if (-not $Port) {
        $available = [System.IO.Ports.SerialPort]::GetPortNames()
        if ($available.Count -eq 1) {
            $Port = $available[0]
            Write-Host "[build] 自动选择串口 $Port" -ForegroundColor Cyan
        }
        else {
            throw "[build] 检测到 $($available.Count) 个串口（$($available -join ', ')），请用 -Port COMx 指定"
        }
    }

    Write-Host "[build] 目标芯片 esp32s3 / 串口 $Port" -ForegroundColor Cyan
    idf.py -p $Port build flash monitor
}
finally {
    Pop-Location
}
