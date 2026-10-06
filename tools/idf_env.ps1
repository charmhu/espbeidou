# 载入 ESP-IDF 环境（供 CodeBuddy / 普通 PowerShell 使用）
#
# 用法（项目根目录）：
#   . .\tools\idf_env.ps1
#
# 原理：ESP-IDF 自带的 export.ps1 会反推 venv 路径，而 EIM 把 venv 建在非默认位置
#       （C:\Espressif\tools\python\<版本>\venv），只有通过 IDF_PYTHON_ENV_PATH 才能找到。
#       普通 PowerShell 里没有这个变量，export.ps1 必然失败。
#       所以这里直接走 EIM 生成的激活脚本 —— 也就是开始菜单里"ESP-IDF PowerShell"跑的那个。
#
# 如需手动指定激活脚本：
#   $env:IDF_ACTIVATION_PS1 = 'C:\Espressif\tools\Microsoft.v5.5.5.PowerShell_profile.ps1'

if (Get-Command idf.py -ErrorAction SilentlyContinue) {
    Write-Host "[idf_env] 已检测到 idf.py，无需重复载入：" -NoNewline
    idf.py --version
    return
}

$activation = $env:IDF_ACTIVATION_PS1

# EIM 会写下 eim_idf.json，其中 activationScript 就是本次安装的激活脚本
if (-not $activation) {
    $jsonCandidates = @(
        "$env:IDF_TOOLS_PATH\eim_idf.json",
        'C:\Espressif\tools\eim_idf.json',
        "$env:USERPROFILE\.espressif\eim_idf.json"
    ) | Where-Object { $_ -and (Test-Path -LiteralPath $_) }

    foreach ($json in $jsonCandidates) {
        try {
            $eim = Get-Content -Raw -LiteralPath $json | ConvertFrom-Json
        }
        catch {
            continue
        }

        $installs = @($eim.idfInstalled)
        $selected = $installs | Where-Object { $_.id -eq $eim.idfSelectedId } | Select-Object -First 1
        if (-not $selected) { $selected = $installs | Select-Object -First 1 }

        if ($selected -and $selected.activationScript -and (Test-Path -LiteralPath $selected.activationScript)) {
            $activation = $selected.activationScript
            Write-Host "[idf_env] EIM 安装：$($selected.name)  IDF_PATH=$($selected.path)" -ForegroundColor Cyan
            break
        }
    }
}

# 兜底：直接在 IDF_TOOLS_PATH 下找 EIM 生成的激活脚本
if (-not $activation) {
    $toolRoots = @("$env:IDF_TOOLS_PATH", 'C:\Espressif\tools', "$env:USERPROFILE\.espressif") |
        Where-Object { $_ -and (Test-Path -LiteralPath $_) }

    foreach ($root in $toolRoots) {
        $found = Get-ChildItem -LiteralPath $root -Filter 'Microsoft.*.PowerShell_profile.ps1' `
            -ErrorAction SilentlyContinue |
            Sort-Object Name |
            Select-Object -First 1 -ExpandProperty FullName
        if ($found) { $activation = $found; break }
    }
}

if (-not $activation) {
    throw "[idf_env] 没找到 ESP-IDF 激活脚本。请确认 ESP-IDF 已通过 EIM 安装，或用 `$env:IDF_ACTIVATION_PS1 显式指定。"
}

Write-Host "[idf_env] 激活 $activation" -ForegroundColor Cyan

# 激活脚本内部有若干 Write-Error 的容错分支，这里临时放宽，避免误判为致命错误
$prevEap = $ErrorActionPreference
$ErrorActionPreference = 'Continue'
try {
    . $activation
}
finally {
    $ErrorActionPreference = $prevEap
}

if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
    throw "[idf_env] 激活脚本已执行，但 idf.py 仍不可用，请检查上面的输出。"
}

Write-Host "[idf_env] 就绪：" -NoNewline
idf.py --version
