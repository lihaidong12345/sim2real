# sim2real · 具身智能仿真训练平台

sim2real 是一个在单台工作站上运行的具身智能仿真训练平台。你在浏览器里配置无人机和机器狗的仿真任务，实时查看 3D 画面，回放任务过程，并保存运行证据。

项目定位是学习与技术验证，不以商业化为目标。

## 主要功能

- **仿真任务。** 无人机部分包括航线闭环优化、避障强化、Real2Sim 环飞和故障注入。机器狗部分包括 B2 和 Go2 两种机型的强化学习训练。
- **机器狗建图与巡检。** 平台把 GPU 深度图反投影成 3D 雷达数据，用它采集先验地图，再在地图上规划巡检路线并做局部避障。
- **遥操作。** 你可以用手柄经浏览器控制 MuJoCo 中的机器狗，或 PX4 SITL 中的无人机。
- **合成缺陷巡检。** 平台在场景里注册缺陷，用 Blender 渲染带像素级标注的图像，训练并评估 YOLO11 分割模型，再把检测结果反投影到 3D 场景并生成报告。
- **场景资产。** 平台导入摄影测量模型或 Real2Sim 重建结果，并为它们生成碰撞体。
- **Web 平台。** 平台提供任务编排、3D 实时视图与回放、证据中心和一个 Agent 对话面板。

前端使用 Vue 3、Element Plus 和 three.js。后端使用 FastAPI 和 PostgreSQL。

## 目录结构

| 路径 | 内容 |
|---|---|
| `code/platform/backend/` | Web 平台后端（FastAPI），监听 8421 端口 |
| `code/platform/frontend/` | Web 平台前端（Vue 3），开发服务器监听 5173 端口 |
| `code/m2a/`、`code/m2b/`、`code/m3/`、`code/m4f/` | 四条无人机仿真链路的脚本和资产，依次对应航线闭环优化、避障强化、Real2Sim 环飞、故障注入 |
| `code/m4/` | 机器狗训练的脚本和模型 |
| `code/sim_scene/` | Gazebo 合成场景（输电线路巡检） |
| `scripts/` | 环境安装脚本（`win/` 和 `linux/` 两个子目录），以及各链路的运行和检查脚本 |
| `tools/` | 独立工具：`scan_pipeline/` 生成仿真扫描场景资产，`robot2glb/` 把机器人模型转成 glb，`defect_render/` 渲染合成缺陷并生成数据集，`splats/` 处理 Mill19 场景的重建 |
| `docker/` | 平台的 Docker Compose 文件和 Dockerfile |
| `datasets/` | 外部数据集的下载和校验说明 |
| `规划/` | 项目规划与操作手册（部分文档随仓库发布） |

## 运行环境

项目在下面的环境里开发和验证：

- Windows 11，开启 WSL2 并安装 Ubuntu 24.04。
- NVIDIA 显卡。开发机的配置是 RTX 4070 Ti SUPER（16 GB 显存）、Ryzen 7 7700 和 32 GB 内存。
- Python 3.11、uv、Node.js 22 和 Git。
- Docker Desktop。开发时用它运行 PostgreSQL。
- WSL 内安装 ROS 2 Jazzy、Gazebo Harmonic 和 PX4 v1.17.0。

机器狗训练在 Windows 上运行。无人机仿真链路需要 WSL 里的仿真软件。

安装脚本也兼容原生 Ubuntu 24.04，但还没有在生产机上实测。

## 启动 Web 平台

### 创建后端的 Python 环境

```powershell
cd code\platform\backend
uv venv --python 3.11 .venv
.venv\Scripts\activate
pip install -r requirements.txt -r requirements-dev.txt
pip install torch==2.14.1+cu126 torchvision==0.29.1+cu126 --index-url https://download.pytorch.org/whl/cu126
pip install ultralytics==8.4.171
```

先安装 torch，再安装 ultralytics。PyTorch 必须从官方的 cu126 源安装。从其他镜像安装会得到不支持 CUDA 的版本。

依赖清单分三份。`requirements.txt` 是容器镜像安装的全部。`requirements-host.txt` 在它之上加上只有宿主用得到的依赖，目前是 `ultralytics`。`requirements-dev.txt` 把前两份和测试工具一起装上。

### 配置数据库

把 `.env.example` 复制为 `.env`，再按你的 PostgreSQL 实例修改其中的 `SIM2REAL_PG_*` 配置。`SIM2REAL_PG_ADMIN_*` 是建库用的管理员账号。

Agent 对话面板是可选功能。要启用它，在 `.env` 里填写智谱 GLM 的 API Key（`SIM2REAL_GLM_API_KEY`）。

### 建库并启动后端

```powershell
.venv\Scripts\python scripts\bootstrap_db.py
.venv\Scripts\python -m app.main
```

`bootstrap_db.py` 创建数据库 `sim2real` 和角色 `sim2real_app`，并执行数据库迁移。这个脚本可以重复执行。

后端监听 8421 端口。后端不会自动重载，修改后端代码后要重启进程。

### 启动前端

```powershell
cd ..\frontend
npm install
npm run dev
```

然后打开 http://localhost:5173。顶栏显示「后端 在线 :8421」表示启动成功。

## 安装无人机仿真软件

无人机仿真软件安装在 WSL 里。先进入 WSL，切换到仓库目录，再依次执行：

```bash
sudo bash scripts/linux/010-wsl-setup.sh
sudo bash scripts/linux/020-ros2-jazzy.sh
sudo bash scripts/linux/030-px4.sh
```

- `010-wsl-setup.sh` 安装基础软件包，并创建普通用户 `dev`。
- `020-ros2-jazzy.sh` 安装 ROS 2 Jazzy 和 Gazebo Harmonic。
- `030-px4.sh` 把 PX4-Autopilot 克隆到 `~/sim2real/third_party/` 并编译，需要下载 2 到 4 GB。克隆直接连 GitHub，脚本不修改 git 配置。直连不通时，用 `sudo GIT_PROXY=ghfast bash scripts/linux/030-px4.sh` 重跑，这一次运行里的 GitHub 访问会经由第三方中转站 ghfast.top。该选项只作用于当次命令；脚本不校验经中转拿到的提交。子模块修复脚本 `035`、`036` 接受同一个选项。

如果脚本报换行符错误，先用 `tr -d '\r'` 去掉脚本里的回车符，再运行。

避障强化链路还需要 ego-planner-swarm：

```bash
cd ~/sim2real/third_party
git clone -b ros2_version https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git
cd ego-planner-swarm && colcon build --packages-select ego_planner --symlink-install
```

然后运行 `code/platform/backend/app/runners/assets/m2b_overlay/build_m2b_overlay.sh` 构建平台的 overlay。打补丁的步骤见《环境搭建手册》第 5.1 节。

安装完成后，按《环境搭建手册》第 9 节的清单逐项检查。

## 运行机器狗训练链路

机器狗训练使用另一个 Python 环境 `code/.venv`。`scripts/win/010-python-env.ps1` 会创建它并安装 MuJoCo、PyTorch 和 Stable-Baselines3。

```powershell
powershell -ExecutionPolicy Bypass -File scripts\win\010-python-env.ps1
powershell -ExecutionPolicy Bypass -File scripts\win\run_m4.ps1
```

`run_m4.ps1` 依次运行冒烟测试、训练、评估和网关演示。

## 用 Docker 启动

```bash
docker compose -f docker/compose.platform.yml build
docker compose -f docker/compose.platform.yml up -d
docker compose -f docker/compose.platform.yml exec backend python scripts/bootstrap_db.py
```

启动后打开 http://localhost:8090。

后端没有登录和认证，能连上接口的人就能发起任务、删除设备、调用大模型接口、下载证据文件。因此 compose 发布的三个端口（8090、8422、5434）默认只绑定本机，只能从这台机器访问。确实要让局域网里的其他机器访问时，在 `docker/.env` 里设置 `SIM2REAL_BIND_ADDRESS=0.0.0.0`，并先确认所在网络可信。接口文档（`/docs`、`/redoc`、`/openapi.json`）在容器里是关闭的。

运行前，把 `docker/.env.example` 复制为 `docker/.env`，并设置 `SIM2REAL_PG_ADMIN_PASSWORD`。它的值必须与后端 `.env` 里的值一致。

Docker 形态实测验证过的就是上面三件（数据库、后端、前端）。容器里的后端会拒绝所有仿真链路任务，并返回 HTTP 422。训练和飞行任务只能在宿主机上运行。`docker/compose.sitl.yml`（PX4 SITL 栈）还没有验证过。功能完整的部署走宿主形态，见下节「迁移到另一台机器」。

### 迁移到另一台机器

迁移包有两种形态，按目标机选：

**宿主形态**——目标机是另一台 Windows 机器，**功能完整**（实飞、训练、缺陷推理都在宿主上跑）。`bash scripts/migrate/pack_host.sh` 打包（源码、不入库资产、数据库镜像、两套 Python 环境清单）；目标机在 Git Bash 里运行包里的 `install_host.sh`，自动完成还原、配置、Python 环境、数据库和 WSL 软件安装，`start_host.sh` / `stop_host.sh` 启停。其中还原、配置、Python 环境、启停已在开发机完整演练过，WSL 软件步骤由目标机联网重建。详见《环境搭建手册》第 0.4 节。

**Docker 形态**——目标机是 Linux 服务器，**只承载 Web 服务**（任务 API、视图、证据、Agent）。`bash scripts/migrate/pack.sh` 打包（默认约 2 GB；`--with-assets`、`--with-datasets`、`--with-evidence`、`--with-training`、`--with-data` 按需带资产与数据），目标机装好 Docker 和 compose 插件后在解开的包目录里运行 `bash deploy.sh`，自动校验、载镜像、生成配置、启动、建库并自检，默认安装到 `/opt/sim2real`。换一个新包再运行一次就是升级。容器里的后端会拒绝链路类任务（HTTP 422），实飞、训练、缺陷推理需要宿主形态。详见《Docker 迁移手册》第 3 节。

两个部署脚本都还没有在干净的目标机上实测过，第一次正式部署前请先在测试机上演练。

## 运行测试

首次运行前，先创建测试库：

```powershell
cd code\platform\backend
$env:SIM2REAL_PG_DB = "sim2real_test"
.venv\Scripts\python scripts\bootstrap_db.py
Remove-Item Env:SIM2REAL_PG_DB
```

然后运行测试：

```powershell
.venv\Scripts\python.exe -m pytest -q
```

测试只连接测试库 `sim2real_test`。每个用到数据库的用例开始前，会清空这个库里的任务表。开发库 `sim2real` 和证据文件不受影响。

`bootstrap_db.py` 从环境变量 `SIM2REAL_PG_DB` 读取要创建的库名，所以要先设置，用完再清除。如果留着这个变量，之后从同一个终端启动的后端也会连接测试库。

仓库根目录带 `ruff.toml` 和提交前钩子 `.githooks/pre-commit`，用 `ruff` 拦住未定义名字（F821）和语法错误。新克隆启用钩子和手动全仓检查：

```bash
git config core.hooksPath .githooks
ruff check .
```

## 场景、数据集与权重

仓库不包含场景模型、数据集和 YOLO 预训练权重。使用前请自行下载，并遵守各自的许可。

| 资产 | 用途 | 许可 | 获取方式 |
|---|---|---|---|
| Kannonzaki Battery Historic Site 场景模型（作者 STUDIO DUCKBILL） | 无人机巡检和合成缺陷演示 | CC BY-NC-ND 4.0 | 从 Sketchfab 下载，见 `datasets/glb/CREDITS.md` |
| Hautefort City Hall (2023) 场景模型（作者 3DA - Loïs PUIG） | 机器狗建图与巡检 | CC-BY-4.0 | 从 Sketchfab 下载，见 `datasets/city_hall/CREDITS.md` |
| Replica 数据集的 office_0 场景 | Real2Sim 环飞 | 仅限非商业的研究和教育用途 | 从 Meta 的 GitHub Release 下载，见 `datasets/replica/README.md` |
| BlendedMVS 数据集 | Real2Sim 重建素材 | CC BY 4.0 | 从 GitHub Release 下载，见 `datasets/blendedmvs/README.md` |
| ETH3D courtyard 和 COLMAP south-building 数据集 | Real2Sim 重建素材 | 没有单独的数据许可 | 见 `datasets/README-real2sim.md` |
| Mill19 场景（Mega-NeRF 的 building-pixsfm，tools/splats 的重建处理） | 无人机巡检（纯 splat 场景） | 数据集未附许可条款（下载自 storage.cmusatyalab.org/mega-nerf-data，README 只有代码许可 MIT）；仅限本地演示，不得再分发、不得进公开材料 | 从 storage.cmusatyalab.org/mega-nerf-data 下载 building-pixsfm（处理脚本见 `tools/splats/`） |
| YOLO11-seg 预训练权重 `yolo11s-seg.pt` | 缺陷分割 | AGPL-3.0 | 从 Ultralytics 的 GitHub Release 下载，放到 `code/platform/backend/` |

Kannonzaki 模型只允许非商业使用，也不允许再分发修改后的版本。由它渲染或转换得到的图片和模型只能在本地使用。

这些数据不受本仓库代码许可证的约束。

## 第三方组件与许可

| 组件 | 用途 | 许可 | 是否在仓库中 |
|---|---|---|---|
| [ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm) 的 `ego_planner` 包 | 无人机局部规划 | GPL-3.0 | 在。源码副本位于 `code/platform/backend/app/runners/assets/m2b_overlay/src/ego_planner/` |
| [rl_sar](https://github.com/fan-ziqi/rl_sar) 和 [robot_lab](https://github.com/fan-ziqi/robot_lab) 的 B2 步态策略 | 预训练步态策略 | Apache-2.0 | 在。权重位于 `code/platform/backend/app/runners/assets/m4_platform/policies/b2_rl_sar/`，许可证全文在同目录的 `LICENSE` 文件中 |
| [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) 和 [unitree_ros](https://github.com/unitreerobotics/unitree_ros) 的机器人模型 | B2 和 Go2 的模型 | BSD-3-Clause | 在。仓库包含模型网格。重新生成 B2 的训练副本时，需要把 unitree_mujoco 克隆到 `code/third_party/unitree_mujoco/` |
| [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models) 的 x500 模型 | 前端显示用的无人机模型 | BSD-3-Clause | 在。仓库包含转换后的 `x500.glb` |
| [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) | 无人机飞控仿真 | BSD-3-Clause | 不在。`scripts/linux/030-px4.sh` 会克隆它 |
| [COLMAP](https://github.com/colmap/colmap) | 运动恢复结构 | BSD-3-Clause | 不在。`scripts/win/020-colmap.ps1` 会安装它 |
| [Ultralytics YOLO11](https://github.com/ultralytics/ultralytics) | 缺陷分割 | AGPL-3.0 | 不在。它是 Python 依赖 |

其余 Python 和前端依赖的许可证，见 `code/platform/backend/requirements.txt` 和 `code/platform/frontend/package.json` 列出的各个项目。

## 许可证

本项目代码按 [MIT 许可证](LICENSE) 开源发布，可以自由使用、修改和再分发。

仓库中有两部分内容按各自的许可证使用，不受 MIT 约束：

- `code/platform/backend/app/runners/assets/m2b_overlay/src/ego_planner/` 是 ego-planner-swarm 的源码副本，按 GPL-3.0 许可证使用。
- `code/platform/backend/app/runners/assets/m4_platform/policies/b2_rl_sar/` 下的策略权重按 Apache-2.0 许可证使用。

场景模型、数据集和 YOLO 预训练权重不属于本仓库，按各自的许可条款获取和使用，见上文「场景、数据集与权重」。

## 更多文档

- [环境搭建手册](规划/环境搭建手册.md)：安装、启动和新机验收的完整说明。
- [平台操作手册](规划/平台操作手册.md)：各个页面的操作步骤和预期结果。
- [场景素材准备指南](规划/场景素材准备指南.md)：如何准备场景模型并把它们导入平台。
- [Docker 迁移手册](规划/Docker迁移手册.md)：容器化部署的功能范围和迁移步骤。
- [Real2Sim 拍摄指南](规划/Real2Sim拍摄指南.md)：为 Real2Sim 重建拍摄素材的方法。
- [机器狗网关 SDK 字段对照](规划/机器狗网关SDK字段对照.md)：遥操作网关与 SDK 的字段对应关系。
