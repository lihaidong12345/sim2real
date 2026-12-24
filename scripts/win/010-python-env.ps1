# 010-python-env.ps1 — Windows 侧 Python 环境搭建（幂等）
# 用途：uv 创建 Python 3.11 venv，安装 MuJoCo/PyTorch CUDA/Stable-Baselines3
# 说明：Python 3.11 而非 3.13 —— Open3D 暂无 3.13 wheel（平台兼容性清单 C3）
# 用法：powershell -ExecutionPolicy Bypass -File scripts\win\010-python-env.ps1
$ErrorActionPreference = "Stop"
$code = Join-Path (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)) "code"
New-Item -ItemType Directory -Force -Path $code | Out-Null
Set-Location $code

# 1) venv（已存在则复用）
if (-not (Test-Path ".venv\Scripts\python.exe")) {
  uv venv --python 3.11 .venv
}
$py = Join-Path $code ".venv\Scripts\python.exe"

# 2) 依赖（uv 幂等：已安装自动跳过）
uv pip install --python $py mujoco numpy
uv pip install --python $py torch --index-url https://download.pytorch.org/whl/cu126
uv pip install --python $py "stable-baselines3[extra]" gymnasium

# 3) 验证
& $py -c "import mujoco, torch, stable_baselines3 as sb3; print('mujoco', mujoco.__version__); print('torch', torch.__version__, '| cuda:', torch.cuda.is_available()); print('sb3', sb3.__version__)"
Write-Host "Windows Python 环境就绪：$py"
