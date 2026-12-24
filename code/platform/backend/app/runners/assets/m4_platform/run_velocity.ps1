# M4 velocity 训练闭环（票据 22）：训练 → 指令扫描评估 → 自持网关副本三维指令闭环 → 证据归档
# 结构镜像 v1 scripts/win/run_m4.ps1（uvicorn → powershell → python，P0 实飞验证过的执行形态；
# 2026-09-12 排障：uvicorn 直接父进程下 multiprocessing spawn 死锁 → 回退 ps1 包装层）。
# 用法: powershell -ExecutionPolicy Bypass -File run_velocity.ps1 -Robot b2 -Steps 2000000 [-Workers 8] [-SkipTrain] [-EvidenceName m4_vel_b2] [-Seed 0] [-CfgB64 <base64>]
param(
    [string]$Robot = "b2",
    [int]$Steps = 2000000,
    [int]$Workers = 8,
    [switch]$SkipTrain,
    [string]$EvidenceName = "m4_vel_b2",
    [int]$Seed = 0,
    [string]$CfgB64 = ""
)
# EAP=Continue：PS5.1 下 native stderr(如 SB3 CUDA 警告)经 2>&1 变 NativeCommandError，EAP=Stop 会误杀脚本；
# 退出控制依赖显式 $LASTEXITCODE 检查。
$ErrorActionPreference = "Continue"
$env:PYTHONIOENCODING = "utf-8"

# 从包目录向上找仓库根（含 code\.venv）
$Dir = $PSScriptRoot
while ($Dir -and -not (Test-Path (Join-Path $Dir "code\.venv\Scripts\python.exe"))) { $Dir = Split-Path $Dir }
if (-not $Dir) { Write-Error "未找到仓库根（code\.venv 缺失）"; exit 1 }
$Root = $Dir
$Py = Join-Path $Root "code\.venv\Scripts\python.exe"
$Pkg = $PSScriptRoot
$RunDir = Join-Path $Pkg "runs\m4_vel_${Robot}_v1"
$Ev = Join-Path $Root ".scratch\evidence\$EvidenceName"
if (-not (Test-Path $Py)) { Write-Error "venv python 不存在: $Py"; exit 1 }
foreach ($d in @("train", "eval", "gateway")) { New-Item -ItemType Directory -Force -Path (Join-Path $Ev $d) | Out-Null }
$sw = [System.Diagnostics.Stopwatch]::StartNew()

function Step($name) { Write-Host "`n========== [$name] $(Get-Date -Format HH:mm:ss) ==========" -ForegroundColor Cyan }

# ---- 1. 训练 ----
Step "1/3 PPO 训练（velocity 指令化 · seed=$Seed）"
if ($SkipTrain -and (Test-Path (Join-Path $RunDir "policy.npz"))) {
    Write-Host "跳过训练，复用 $RunDir"
} else {
    # 票 111：CfgB64（base64 JSON，无空格无引号）→ train_velocity.py --cfg-b64（feature_probs/reward/dr/learning_rate）
    $trainArgs = @((Join-Path $Pkg "train_velocity.py"), "--robot", $Robot, "--steps", "$Steps",
        "--workers", "$Workers", "--seed", "$Seed", "--out", $RunDir)
    if ($CfgB64) { $trainArgs += @("--cfg-b64", $CfgB64) }
    & $Py @trainArgs 2>&1 | Tee-Object -FilePath (Join-Path $Ev "train\train_log.txt")
    if ($LASTEXITCODE -ne 0) { Write-Error "训练失败"; exit 1 }
    Copy-Item (Join-Path $RunDir "progress.csv"), (Join-Path $RunDir "train_meta.json"), (Join-Path $RunDir "policy.npz"), (Join-Path $RunDir "policy_manifest.json") (Join-Path $Ev "train") -Force -ErrorAction SilentlyContinue
}
Get-ChildItem (Join-Path $RunDir "monitor_*.csv") -ErrorAction SilentlyContinue | Copy-Item -Destination (Join-Path $Ev "train") -Force

# ---- 2. 指令扫描评估 ----
Step "2/3 指令扫描评估（27 格网格 + 低摩擦档 + 窄梁）"
& $Py (Join-Path $Pkg "eval_command_sweep.py") --robot $Robot --policy (Join-Path $RunDir "policy.npz") --out (Join-Path $Ev "eval")
if ($LASTEXITCODE -ne 0) { Write-Error "评估失败"; exit 1 }

# ---- 3. Mock 网关闭环（自持副本，三维指令下发验证）----
Step "3/3 Mock 网关闭环（自持副本 · 三维指令）"
$gw = Start-Process -FilePath $Py -ArgumentList "$Pkg\gateway_velocity.py", "8420", "--robot", $Robot -PassThru -WindowStyle Hidden `
      -RedirectStandardOutput (Join-Path $Ev "gateway\gateway_stdout.log") -RedirectStandardError (Join-Path $Ev "gateway\gateway_stderr.log")
try {
    Start-Sleep -Seconds 8
    & $Py (Join-Path $Pkg "gateway_client_demo.py") --policy (Join-Path $RunDir "policy.npz") --name "m4_vel_${Robot}_v1" `
        --feature flat --cmd-vx 0.6 --cmd-vy 0.15 --cmd-wyaw -0.3 --duration 12 --rt 2 --port 8420 --out (Join-Path $Ev "gateway")
    $demoRc = $LASTEXITCODE
} finally {
    if (-not $gw.HasExited) { Stop-Process -Id $gw.Id -Force }
}
if ($demoRc -ne 0) { Write-Warning "网关演示未达成 success（rc=$demoRc），证据保留继续" }

# ---- 汇总 ----
$totalMin = [math]::Round($sw.Elapsed.TotalMinutes, 1)
Write-Host "`nM4 velocity 闭环完成（robot=$Robot steps=$Steps / $totalMin min），证据见 $Ev" -ForegroundColor Green
