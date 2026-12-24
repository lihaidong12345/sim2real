# M4 一键闭环：冒烟 → 训练 → 通过率对比评估 → Mock 网关闭环演示 → 证据归档
# 用法（repo 根目录）: powershell -ExecutionPolicy Bypass -File scripts\win\run_m4.ps1 [-SkipTrain] [-Steps 4000000]
param(
    [switch]$SkipTrain,
    [int]$Steps = 4000000,
    [int]$Workers = 8,
    [string]$EvidenceName = "m4_dog_v1"
)
$ErrorActionPreference = "Stop"
$env:PYTHONIOENCODING = "utf-8"
$env:M4_GATEWAY_PORT = "8420"

$Repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)   # scripts/win -> repo
$Py = Join-Path $Repo "code\.venv\Scripts\python.exe"
$M4 = Join-Path $Repo "code\m4"
$Ev = Join-Path $Repo ".scratch\evidence\$EvidenceName"
if (-not (Test-Path $Py)) { Write-Error "venv python 不存在: $Py"; exit 1 }
foreach ($d in @("smoke", "train", "eval", "gateway")) { New-Item -ItemType Directory -Force -Path (Join-Path $Ev $d) | Out-Null }
Set-Location $M4
$sw = [System.Diagnostics.Stopwatch]::StartNew()

function Step($name) { Write-Host "`n========== [$name] $(Get-Date -Format HH:mm:ss) ==========" -ForegroundColor Cyan }

# ---- 1. 冒烟 ----
Step "1/5 B2 资产冒烟"
& $Py smoke_b2.py
if ($LASTEXITCODE -ne 0) { Write-Error "冒烟失败"; exit 1 }
Copy-Item smoke_b2_curve.png, smoke_b2_snapshot.png (Join-Path $Ev "smoke") -Force

# ---- 2. 训练（可跳过复用）----
Step "2/5 PPO 训练"
if ($SkipTrain -and (Test-Path (Join-Path $M4 "runs\m4_ppo_v1\model.zip"))) {
    Write-Host "跳过训练，复用 runs/m4_ppo_v1"
} else {
    & $Py train_ppo.py --steps $Steps --workers $Workers --out runs/m4_ppo_v1 2>&1 | Tee-Object -FilePath (Join-Path $Ev "train\train_log.txt")
    if ($LASTEXITCODE -ne 0) { Write-Error "训练失败"; exit 1 }
}
Copy-Item runs\m4_ppo_v1\progress.csv, runs\m4_ppo_v1\train_meta.json (Join-Path $Ev "train") -Force
Copy-Item runs\m4_ppo_v1\policy.npz, runs\m4_ppo_v1\policy_manifest.json (Join-Path $Ev "train") -Force
Get-ChildItem runs\m4_ppo_v1\monitor_*.csv | Copy-Item -Destination (Join-Path $Ev "train") -Force

# ---- 3. 通过率对比评估 ----
Step "3/5 训练前后通过率对比"
& $Py eval_passrate.py --model runs/m4_ppo_v1 --out (Join-Path $Ev "eval")
if ($LASTEXITCODE -ne 0) { Write-Error "评估失败"; exit 1 }

# ---- 4. Mock 网关闭环演示 ----
Step "4/5 Mock 网关闭环（策略下发→模拟执行→数据回流）"
$gw = Start-Process -FilePath $Py -ArgumentList "gateway.py", "8420" -PassThru -WindowStyle Hidden `
      -RedirectStandardOutput (Join-Path $Ev "gateway\gateway_stdout.log") -RedirectStandardError (Join-Path $Ev "gateway\gateway_stderr.log")
try {
    Start-Sleep -Seconds 8
    & $Py gateway_demo.py --policy runs/m4_ppo_v1/policy.npz --name m4_ppo_v1 `
        --feature mixed --cmd-vx 0.6 --duration 20 --rt 2 --out (Join-Path $Ev "gateway")
    $demoRc = $LASTEXITCODE
} finally {
    if (-not $gw.HasExited) { Stop-Process -Id $gw.Id -Force }
}
if ($demoRc -ne 0) { Write-Warning "网关演示未达成 success（rc=$demoRc），证据保留继续" }

# ---- 5. 汇总 ----
Step "5/5 归档完成"
$totalMin = [math]::Round($sw.Elapsed.TotalMinutes, 1)
@("证据目录: $Ev", "总耗时: $totalMin min") | ForEach-Object { Write-Host $_ }
Get-ChildItem $Ev -Recurse -File | Select-Object @{n='File';e={$_.FullName.Substring($Ev.Length+1)}}, @{n='KB';e={[math]::Round($_.Length/1KB,1)}} | Format-Table -AutoSize
$mode = if ($SkipTrain) { "训练/复用" } else { "训练" }
Write-Host "`nM4 闭环完成（$mode / 评估 / 网关演示证据见 $Ev）" -ForegroundColor Green
