# 020-colmap.ps1 — Windows 侧 COLMAP 安装（幂等）
# 用途：下载 COLMAP Windows CUDA 预编译包并解压到 tools\
# 说明：2026-09 实测 Windows 直连 github.com/releases 间歇超时，默认走 gh-proxy 镜像；
#       版本与资产名从 api.github.com 动态获取（2026 年资产名已是小写 colmap-x64-windows-cuda.zip）
# 用法：powershell -ExecutionPolicy Bypass -File scripts\win\020-colmap.ps1
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)   # sim2real 根目录
$tools = Join-Path $root "tools"
New-Item -ItemType Directory -Force -Path $tools | Out-Null
Set-Location $tools

# 已安装则跳过
$existing = Get-ChildItem -Directory -Filter "colmap-x64-windows-cuda" -ErrorAction SilentlyContinue
if ($existing) { Write-Host "COLMAP 已存在：$($existing.FullName)"; exit 0 }

# 1) 取最新 tag（api.github.com 直连可用；失败则回退已知版本）
$tag = "4.2.0"
try {
  $rel = Invoke-RestMethod -Uri "https://api.github.com/repos/colmap/colmap/releases/latest" -TimeoutSec 20
  if ($rel.tag_name) { $tag = $rel.tag_name.TrimStart("v") }
} catch { Write-Host "api.github.com 不可达，使用回退版本 $tag" }

# 2) 下载（代理优先，直连兜底）
$asset = "colmap-x64-windows-cuda.zip"
$urls = @(
  "https://gh-proxy.com/https://github.com/colmap/colmap/releases/download/$tag/$asset",
  "https://github.com/colmap/colmap/releases/download/$tag/$asset"
)
$zip = Join-Path $tools $asset
foreach ($u in $urls) {
  Write-Host "下载：$u"
  try {
    curl.exe -L --connect-timeout 20 --retry 3 --retry-delay 5 -o $zip $u
    if ((Get-Item $zip).Length -gt 100MB) { break }
  } catch { Write-Host "  失败：$($_.Exception.Message)" }
}
if (-not (Test-Path $zip) -or (Get-Item $zip).Length -lt 100MB) { throw "COLMAP 下载失败" }

# 3) 解压并验证
Expand-Archive -Path $zip -DestinationPath $tools -Force
$colmapExe = Join-Path $tools "colmap-x64-windows-cuda\bin\colmap.exe"
& $colmapExe --help | Select-Object -First 2
Write-Host "COLMAP $tag 安装完成：$colmapExe"
Write-Host "（建议把 tools\colmap-x64-windows-cuda\bin 加入 PATH，或在平台配置中登记路径）"
