# Docker 迁移手册（能迁移什么 / 能跑起哪部分 / 什么迁不了）

版本 v1.6 · 2026-12-10 · 迁移包的默认输出位置改为备份盘 `D:\download\sim2real\migrate\`，没有这个目录的机器上仍输出到 `dist/`（§3）。

v1.5 · 2026-12-10 · 迁移包新增 `--with-training`，可以带上训练结果、训练数据和模型文件；compose 把训练结果目录只读挂载进容器，带训练数据部署后，训练回放页和 YOLO 效果页可以查看（§3、§6）。

v1.4 · 2026-12-10 · 记录带 `datasets/` 和证据目录的迁移包在本机的演练结果（§2.1），补充目标机的磁盘空间要求（§3）。

v1.3 · 2026-12-10 · 平台三件改用迁移包迁移（`scripts/migrate/`），第 2、3 节相应改写。后端镜像降到 593 MB，前端镜像按当前代码重建。算力看板在容器里报错、数据集列表卡住后端、宿主专用接口返回 500 这三处问题已修复。

v1.2 · 2026-12-09 · 按仓库与镜像的现状逐条复核：补入 2026-12-08 起生效的端口绑定与启动行为，记录重建后的镜像现状，并更正了「迁到容器后哪些功能可用」中的几处错误（§2.1、§6）。

v1.1 · 2026-10-07 · 收官项2 产出（v1.0 定稿于 2026-10-06）；v1.1 = 可读性优化（wait-what + unslop 各跑一遍）：兼容性清单编号引用就地内联解释，读完本文档即可理解主干，无需连读其他文档。结论、事实、编号锚零变化

---

## 0. 先读我：防误读声明（★ 本手册第一结论）

**现行运行态 = Windows 原生，不是 Docker。**

| 组件 | 现行运行方式 |
|---|---|
| 平台后端 | 宿主 8421，`code\platform\backend\.venv` 下 `python -m app.main`（**无 --reload,改后端必须手动重启**） |
| 平台前端 | 5173 vite dev（开发）；生产构建 dist **由 8421 后端托管**（main.py 检测 frontend/dist 存在即挂载） |
| 数据库 | 用户既有 Docker 容器 `demo-postgres`（宿主 5433）中的独立库 sim2real；后端起不来先 `docker start demo-postgres`（该容器不自启，见兼容性清单 C24） |
| 实飞/训练链路 | WSL2 原生进程（gz/PX4/ROS2/ego-planner）+ Windows 原生进程（双 venv/COLMAP/Blender），**全部不经容器** |

`docker/` 下两个 compose 文件都是**交付/迁移预案**，不是现役架构：

- `compose.platform.yml`（平台三件）：已文档化，2026-10-06 实跑通过，2026-12-10 用瘦身后的后端镜像和重建后的前端镜像复核（见 §2.1）——但它是「容器编排面」形态，链路类任务按设计拒绝（§4 行1）；
- `compose.sitl.yml`（PX4 SITL 栈）：**已文档化未验证**，镜像从未构建（§4 行4）。

互引说明：本文档按编号引用《平台兼容性清单.md》（下称「清单」）。编号只是跨文档锚点，每处含义就地说明——读懂本文档不需要先读清单；要查完整现象/根因/处置时再按号翻。本手册用到的编号：

| 编号 | 清单条目主题 |
|---|---|
| C5 | GPU 透传差异：Linux 容器需 nvidia-container-toolkit，Windows 走 WSL2 半虚拟化 |
| C8 | DDS 组播在虚拟网络受限；SITL 容器用单播 4560 规避 |
| C11 | Windows CRLF 换行会让 shell 脚本在 Linux 容器内报错（仓库已强制 LF） |
| C12/C13 | WSL2 mirrored 网络回环限制：MAVLink 14540 跨不出 WSL / ros2 CLI daemon 卡死 |
| C14 | gz 深度相机内存泄漏（~135MB/s），深度路径已确认缓办 |
| C22 | PX4 SITL 参数持久化污染：实验 param set 会固化进下次启动 |
| C24 | 平台依赖用户既有 demo-postgres 实例，Docker 重启后不自启 |
| C31 | Windows 上 uvicorn 进程内 multiprocessing spawn 全挂（Linux 无此问题） |

另互引：《环境搭建手册.md》§0.3（双 venv 分工）§7（Docker 部署）、《场景素材准备指南.md》§6（碰撞双链）。

> 术语「双轨口径」（票据 25）= 宿主形态承载全部功能（实飞/训练/GPU 链路），容器编排面只承载 Web 服务（任务 API/视图/证据/Agent）；链路类任务在容器面按设计拒绝，详见 §4 行1 与 §6。

---

## 1. 结论速览：11 行能力矩阵

| # | 行 | 结论 | 一句话依据 |
|---|---|---|---|
| 1 | backend 容器 | ✅ **实跑通过**（有缺口，见 §4）；镜像 593 MB | 2026-12-10 用瘦身后的镜像复核：`compose up` + `/api/system/health` 200（§2.1） |
| 2 | frontend 容器 | ✅ **实跑通过**；镜像已于 2026-12-10 重建，565 MB | 8090 静态托管 200 + `/api` 反代 200（nginx.conf）；此前的旧镜像缺 9 个后来新增的页面 |
| 3 | pg + 数据卷 | ✅ 实跑通过；**卷不随 save 迁移**，数据走 pg_dump | pgvector:pg16 healthy + bootstrap 建出 8 张业务表；`sim2real_pgdata` 为具名卷 |
| 4 | px4-sitl + ros2-agent 镜像 | 🟡 已文档化**未验证**，镜像未产出 | compose.sitl.yml/px4-sitl.Dockerfile 自注明「M2a 前补验」；本机 images 无此二镜像 |
| 5 | WSL 侧 gz / PX4 SITL | 🔵 非 Docker 路径 | `~/sim2real/third_party/PX4-Autopilot`（v1.17）原生编译；迁移=scripts/linux 重建 |
| 6 | ROS2 + ego-planner overlay + colcon | 🔵 非 Docker 路径 | `~/sim2real/platform_ws`（build/install/log/src）colcon 实态；迁移=020 脚本+colcon |
| 7 | CGAL alpha wrap（碰撞重包） | 🔵 非 Docker 路径 | `scripts/alpha_wrap_cli`（1.3MB ELF，**git 不追踪盘上唯一**）；迁移=build_alpha_wrap.sh 重编 |
| 8 | CoACD（凸包分解） | ✅ pip 化，容器随 requirements 自带 | requirements.txt `coacd>=1.0`；容器内 `import coacd` 实测可用 |
| 9 | t48-venv（WSL 资产管线） | 🔵 非 Docker 路径 | 实位 `~/t48-venv`（Py3.12）；迁移=两行命令重建（环境手册 §5.4） |
| 10 | m2b_ev 等运行目录 | 🔵 运行期再生产物，无需迁移 | `~/sim2real/{m2a,m2b,m3,m4f}_ev`、`teleop_ev` 由链路运行自动生成 |
| 11 | GPU 渲染（Blender Cycles 缺陷渲染 / 训练 GPU 直通） | ❌ **容器化迁不了（现状）** | Blender=Windows 版 `tools/bin/blender-4.5.13` + Cycles **OPTIX GPU**（defect_render.py:411）；训练=Windows 原生 torch cu126；容器面守卫直接拒 GPU 链路 |

结论四档：✅ 容器化就绪（load 即跑）· 🟡 已文档化未验证 · 🔵 非 Docker 迁移路径（WSL/scripts 重建，指路环境手册）· ❌ 迁不了（硬缺口）。

---

## 2. 实跑实证记录

### 2.1 现状（2026-12-10 复核）

| 镜像 | 构建时间 | 体积 | 说明 |
|---|---|---|---|
| `sim2real/platform-backend:0.1`（`01011583742b`） | 2026-12-10 | 593 MB | 含当前代码；只安装容器用得到的依赖 |
| `sim2real/platform-frontend:0.1`（`241408cc1d81`） | 2026-12-10 | 565 MB | 含全部 20 个页面 |
| `pgvector/pgvector:pg16` | 第三方镜像 | 438 MB | 随 `docker save` 一并带走 |

复核用了两种方式，结果一致：用迁移包部署到一个临时目录，以及在开发机上临时执行 `compose up -d` → `bootstrap_db.py` → 逐项请求 → `compose down -v`。两种方式事后都不留容器、数据卷和网络。

| 检查项 | 结果 |
|---|---|
| 全新数据卷上启动 | 建库前健康检查 500（库还不存在），建库后不用重启即 200（2026-12-08 实测） |
| `/api/system/health` | 200，直连 8422 与经 8090 反代相同 |
| `/docs`、`/redoc`、`/openapi.json` | 均 404 |
| 宿主端口 8422、8090、5434 | 均只绑 `127.0.0.1` |
| `bootstrap_db.py` | 建出 8 张业务表，另有一张 Alembic 版本表 |
| 重启后端 | 启动收口正常执行，健康检查 200（2026-12-08 实测） |
| 发起链路任务、缺陷检测、缺陷回灌、数据回流导入 | 均 422，附宿主形态的启动指引 |
| 算力看板 `/api/system/resources` | 200 |
| 数据集列表 `/api/datasets` | 200，遍历期间健康检查照常得到响应。带 `datasets/` 部署时，这个接口实测耗时约 14 秒（2026-12-10） |
| 训练运行清单 `/api/m4/runs`、回放清单 `/api/m4/rollouts` | 迁移包带 `--with-training` 时均 200，清单与本机一致（2026-12-10 复核）；不带时返回空清单 |
| 迁移包恢复数据 | 开发库的 245 条任务记录、19 条场景资产，在目标库中一致 |

迁移包在本机的演练结果（2026-12-10）：默认包 2.0 GB，打包 25 秒，部署 142 秒；带 `assets/` 目录和数据库导出文件的包 5.1 GB，打包 78 秒，部署 157 秒；带 `datasets/` 和证据目录的包 17 GB，打包约 2.5 分钟，部署约 4 分钟（含校验包内全部文件）。带数据集和证据部署后，安装位置里的 4,967 个数据文件与源目录逐个比对一致，数据集列表、证据浏览和下载接口都正常。带训练数据的包 4.2 GB，打包约 1.5 分钟，部署约 2.5 分钟；部署后训练运行清单（165 项）和回放清单（16 项）与本机一致。对同一目标再部署一次（升级路径）也通过，已有配置保持不变。部署脚本还没有在干净的 Linux 机器上运行过。

2026-12-08 另测过局域网地址：从 WSL 里连宿主的局域网地址，8422 / 8090 / 5434 都是 Connection refused；同一地址上发布在所有网卡的 `demo-postgres` 5433 能连上，作为对照。没有从另一台机器实测。从 Windows 侧连本机自己的局域网地址时，连对照组也超时，这种测法在这台机器上说明不了问题。

### 2.2 历史记录

**2026-12-08 至 12-10 的镜像调整与修复**：后端镜像按新代码重建后曾有 8.58 GB。`requirements.txt` 里的 `ultralytics` 让镜像装入了 `torch` 和 CUDA 库（约 5.5 GB），`.dockerignore` 又没有排除未入库的训练运行产物（约 1.7 GB），而容器编排面不做 YOLO 推理，这些在容器里都用不上。此后依赖清单拆成三份：容器用的 `requirements.txt`、宿主专用的 `requirements-host.txt`、开发用的 `requirements-dev.txt`；训练运行产物不再进镜像。后端镜像降到 593 MB。同期的复核还发现并修复了三处问题：算力看板在容器里返回 500，数据集列表的同步遍历会卡住后端约一分钟，宿主专用接口被守卫拒绝时返回 500 而不是 422。

**2026-10-06 首次实跑**（矩阵行 1/2/3）。环境：Docker Desktop 29.2.1（WSL2 后端）；镜像 `platform-backend:0.1`（535 MB）与 `frontend:0.1`（161 MB）均为 2026-09-13 构建。当时手工执行 `compose up -d` 和 `bootstrap_db.py`，结果如下：pg 为 Healthy；`/api/system/health` 返回 `{"status":"ok","pg":"ok"}`；8090 的首页和 `/api` 反代均返回 200；发起 `m2b_mission` 任务返回 422，并附宿主切换指引。当时镜像里没有 `torch`、`ultralytics` 和 `cv2`（导入报 `ModuleNotFoundError`），YOLO 缺陷推理不可用。实跑后执行 `compose down -v`，宿主原生后端（8421）复核正常。

离线纪律（两个 Dockerfile 头部注释同文）：镜像只在有网的开发机 build 一次，然后 `docker save` 打包；生产侧只 `docker load`，绝不在生产机上 build/pull。平台三件用迁移包打包和部署（§3）。

---

## 3. 迁移 playbook（开发机 → 生产 Linux 汇总）

平台三件用迁移包迁移，一共两条命令：

| 在哪台机器 | 命令 | 做什么 |
|---|---|---|
| 开发机 | `bash scripts/migrate/pack.sh` | 生成迁移包到 `D:\download\sim2real\migrate\`（没有这个目录时用 `dist/`），默认约 2 GB |
| 目标机 | `bash deploy.sh` | 在解开的迁移包目录里运行：校验、载入镜像、生成配置、启动、建库、自检 |

- 目标机要先装好 Docker 和 compose 插件，部署过程不需要联网。默认安装到 `/opt/sim2real`，用 `--target` 更改。
- 安装位置所在磁盘的可用空间，部署脚本要求不少于迁移包体积的 1.5 倍。数据全部带上的包约 22 GB，需要约 33 GB。
- 默认只带平台本身。数据按需带上：`--with-assets`（场景与航线 `assets/`，约 3.1 GB）、`--with-datasets`（数据集，约 5.0 GB）、`--with-evidence`（证据文件，约 9.4 GB）、`--with-training`（训练结果、训练数据和模型文件，约 2.3 GB）。前三个不带时，场景、数据集、证据三类浏览页面是空态；`--with-training` 不带时，训练回放页和 YOLO 效果页没有数据。
- `--with-training` 带上的内容安装到安装位置下，目录结构与仓库里相同：平台训练目录 `code/platform/backend/app/runners/assets/m4_platform/runs`，`code/m4/` 下的 `runs`、`rollouts`、`gateway_runs`，`code/yolo/`（训练数据、微调结果、预训练权重），`weights/`，以及仓库根目录和 `code/platform/backend/` 下的 `yolo11s-seg.pt`。后端按这些相对路径读取训练结果，位置不能改；其中的训练结果目录由 compose 只读挂载进容器（§6）。
- 要连数据库数据一起带：打包时加 `--with-data`，部署时加 `--restore-data`。目标库里原有的数据会被替换。
- 两份配置文件（`docker/.env`、`code/platform/backend/.env`）不在迁移包里，首次部署时自动生成，口令随机产生。要开放局域网访问，或填写 AI 功能的 API Key，部署后修改它们。
- 升级：换一个迁移包，再执行一次 `deploy.sh`。已有的配置和数据保留。
- 迁移脚本还没有在干净的 Linux 机器上运行过。第一次正式部署前，先在一台测试机上完整走一遍。
- 参数说明：`bash scripts/migrate/pack.sh --help`、`bash deploy.sh --help`。

数据库数据、实飞与训练链路、GPU 渲染的迁移：

| 目标 | 动作序列 | 本手册 |
|---|---|---|
| 数据库数据 | 用迁移包：打包时加 `--with-data`，部署时加 `--restore-data`。手工做是 `pg_dump` 后在目标库 `pg_restore`。`docker save` 不含数据卷 | §4 行3 |
| 实飞/训练链路（m2b/m3/m4） | **不走 Docker**：生产 Linux 上 clone 仓库 → `scripts/linux/*.sh` 重建 WSL 等价层（010、020、030、035、036 五个幂等安装脚本，自动识别非 WSL 并跳过 WSL 专属步骤；**在生产机上尚未实测**）→ 双 venv 重建（环境手册 §2）→ 三工具重建（§4 行5-9） | §4 行5-10 |
| 缺陷渲染 GPU 链 | 生产 Linux 装 Blender Linux 版 + `nvidia-container-toolkit`（若容器化）/ 原生驱动 + CUDA，`defect_render` 参数无需改（OPTIX 不可用自动落 CUDA）——**本机未验证**，现状仅 Windows | §4 行11 |

**对外暴露（2026-12-08 起）**：后端没有认证，能连上接口的人就能发起任务、删除设备、调用大模型接口、下载证据。compose 的三个宿主端口默认只绑 `127.0.0.1`，只能在该机器本机访问。要让局域网里的其他机器访问，在 `docker/.env` 设 `SIM2REAL_BIND_ADDRESS=0.0.0.0`（或指定一块网卡地址），前提是所在网络可信。接口文档（`/docs`、`/redoc`、`/openapi.json`）在容器里默认关闭。

---

## 4. 逐格详表（11 行 × 结论/依据/迁移方式/行为差异）

### 行1 · backend 容器 —— ✅ 实跑通过，带四个行为差异

- **结论**：✅ 容器化就绪（矩阵第一行实证 = §2 实跑：起服务 + `/api/system/health` 通过）。
- **依据**：`docker/backend.Dockerfile`（python:3.11-slim + requirements.txt 安装 + CMD uvicorn 0.0.0.0:8421）；`requirements.txt` 是镜像安装的全部依赖，只含容器用得到的部分；`ultralytics` 等只有宿主用得到的依赖在 `requirements-host.txt`，不进镜像（§2.2）；compose 映射宿主 **8422**→容器 8421（避让宿主原生 8421；宿主侧默认只绑 127.0.0.1）。
- **迁移方式**：迁移包（§3）。
- **行为差异（四个，均实测/实锤）**：
  1. **宿主专用接口一律返回 422**：容器里发起链路任务（实飞/训练/重建）、缺陷检测、缺陷回灌、数据回流的导入，接口都返回 422，报错文案给出宿主形态的启动指引。实现 = 容器标志 `SIM2REAL_DEPLOY=compose` 激活守卫 `require_host_runtime()`（app/core/runtime.py），调用点在任务创建（tasks.py:127）、缺陷推理（defects.py:38、65）和数据回流（backflow.py:106、184、641）；守卫抛出的异常由 app/main.py 的全局处理器统一转成 422（2026-12-10 实测）。设计意图：容器编排面只承载「任务 API/视图/证据/Agent」——它不是现役后端的全部能力。
  2. **YOLO 缺陷推理与分割不可用**。镜像里没有 `torch`、`ultralytics` 和 `cv2`，相关接口在 compose 形态下也被守卫拒绝。代码侧是函数内惰性导入，服务启动与其它功能不受影响。缺陷检测与缺陷分割评估页需宿主形态 8421。
  3. **uvicorn 直跑在容器内无碍**：清单 C31 的问题是「Windows 上 uvicorn 进程里再起 multiprocessing 子进程会全部挂死」，Linux 容器没有这个父进程环境；且链路类负载本就被守卫拒在容器外，无冲突。
  4. **接口文档关闭**：compose 给后端传 `SIM2REAL_API_DOCS_ENABLED=false`，`/docs`、`/redoc`、`/openapi.json` 返回 404（2026-12-08 实测，见 §2.1）。后端没有认证，文档页等于把接口清单交给任何能连上的人。2026-09-13 的旧镜像不认这个变量；现在的 `0.1` 镜像认这个变量。

### 行2 · frontend 容器 —— ✅ 实跑通过

- **结论**：✅ 容器化就绪（node:22-alpine 构建 → nginx:alpine 托管）。
- **依据**：§2 实跑（8090 静态 200 + `/api` 反代 200）；`docker/nginx.conf`（SPA 回退 try_files、`/assets/` 缓存、`/ws/` WebSocket Upgrade、SSE（任务事件流）友好：proxy_buffering off）。
- **迁移方式**：save/load，同 compose 三件。
- **镜像现状**：`frontend:0.1` 已于 2026-12-10 按当前代码重建（565 MB），包含全部 20 个页面。2026-09-13 的旧镜像缺数据回流、缺陷报告、机器狗巡检与回放、遥操作、建图采集、YOLO 效果等 9 个后来新增的页面。新镜像的体积主要来自 `public/assets/` 下 469 MB 不入库的场景副本和机器人模型，所以从干净的克隆构建不出同样的镜像。
- **行为差异**：容器 8090 与现役「5173 dev / 8421 托管 dist」三态并存——容器面访问入口是 8090；`/ws/` 反代已覆盖 /ws/events、遥测、stream 三通道（nginx.conf:33）。

### 行3 · pg + 数据卷 —— ✅ 实跑通过；卷需 pg_dump 迁移

- **结论**：✅ 就绪，但**数据迁移不走 docker save**（卷不在镜像层）。
- **依据**：§2 实跑 pgvector/pgvector:pg16 Healthy + bootstrap 幂等建表（现为 8 张业务表）；`compose.platform.yml` 具名卷 `sim2real_pgdata` + unless-stopped 自启策略（落实清单 C24 建议⑤：平台自带 PG 容器应设自启）+ healthcheck pg_isready。
- **迁移方式**：库结构 = bootstrap 全自动（Alembic 到 head）；库数据 = `pg_dump -U demo sim2real` → 生产回灌。compose 的 pg 宿主端口 **5434**（避让 demo-postgres 5433；默认只绑 127.0.0.1）。
- **行为差异**：容器面后端经 compose 网络内服务名 `pg:5432` 连库（environment 覆盖 .env），与宿主形态连 127.0.0.1:5433 是**两套独立数据库**——容器面看到的是 compose 卷里的库，不是现役库。

### 行4 · px4-sitl + ros2-agent 镜像 —— 🟡 已文档化未验证

- **结论**：🟡 配置在、流程写明，**镜像从未构建、全流程从未跑通**（本机 `docker images` 无 `sim2real/px4-sitl:v1.17.0` 与 `ros2-jazzy-agent:v1`）。
- **依据**：`docker/px4-sitl.Dockerfile`（PX4 v1.17 + gz Harmonic headless，自注明「📋 已文档化未验证（镜像构建量大，M2a 前补验）」）；`docker/compose.sitl.yml`（px4-sitl + ros2-agent；DDS 发现走单播 4560，规避清单 C8 的虚拟网络组播限制；MAVLink 14540/14550 映射宿主；与平台三件不同，这两个端口绑定所有网卡）。
- **迁移方式**（文件头部流程，未验证）：开发机 build 两镜像 → `docker save -o dist/sim2real-sitl-images.tar` → 生产 load → `compose -f docker/compose.sitl.yml up`。
- **行为差异/风险**：① CMD 里 `make px4_sitl` 交互 shell 问题文件自注明「生产编排中改为非交互命令」；② Linux 生产加 GPU 需 `nvidia-container-toolkit` + `gpus: all`（清单 C5 GPU 透传差异）；③ 在 Windows 上验证时 localhost:14540 直连受清单 C12 限制（mirrored 网络下 MAVLink 回环跨不出 WSL）。**结论维持原口径：实飞链路生产化前必须补验，不是可交付态。**

### 行5 · WSL 侧 gz / PX4 SITL —— 🔵 非 Docker 路径

- **结论**：🔵 不容器化（现役实飞链路的仿真底座），迁移 = Linux 侧重建。
- **依据**：`~/sim2real/third_party/PX4-Autopilot`（v1.17 原生编译，含 rootfs 参数持久化——即清单 C22「实验 param set 会固化进下次启动」的载体）+ gz Harmonic（apt 装，环境搭建手册 §4.3）；compose.sitl.yml 是替代预案但未验证（行4）。
- **迁移方式**：生产 Ubuntu 24.04 上运行 `scripts/linux/` 的五个安装脚本（010、020、030、035、036）。它们可以重复执行，会自动识别非 WSL 环境并跳过 WSL 专属步骤（环境手册 §0.1 路径 B）。**在生产机上尚未实测**。脚本默认直连 GitHub；连不上时用 `GIT_PROXY=ghfast` 重跑，源码会经由第三方中转（环境手册 §4.4）。
- **行为差异**：生产 Linux 是原生网络，三类 WSL 网络怪癖都不存在——C4（NAT 模式下 SITL 与 Windows 侧工具不通）、C12（MAVLink 回环跨不出 WSL）、C13（ros2 CLI daemon 卡死）；清单 C14 的 gz 相机内存泄漏（~135MB/s）在原生 Linux+硬件 GPU 是否复现未验证（2026-09-06 用户确认缓办，有 Linux GPU 机时一条复现命令可定性）。

### 行6 · ROS2 + ego-planner overlay + colcon —— 🔵 非 Docker 路径

- **结论**：🔵 不容器化。
- **依据**：`~/sim2real/platform_ws`（build/install/log/src colcon 标准四目录实态）+ `third_party/ego-planner-swarm`、`Micro-XRCE-DDS-Agent`；ROS2 Jazzy（环境手册 §4.3/§5.1）。
- **迁移方式**：020 脚本装 ROS2 Jazzy → clone ego-planner → platform_ws `colcon build`（环境手册 §5.1）。
- **行为差异**：无（生产 Linux 是 ROS2 原生环境，反而更顺——C13 的 CLI daemon 问题不存在）。

### 行7 · CGAL alpha wrap（碰撞重包二进制）—— 🔵 非 Docker 路径

- **结论**：🔵 WSL 编译的 ELF 二进制，**git 不追踪、盘上唯一**（clone 不带它），迁移 = 重新编译。
- **依据**：`code/platform/backend/scripts/alpha_wrap_cli`（1,368,504 字节，2026-10-04 构建；`git ls-files` 只有 .cpp 与 build_alpha_wrap.sh，无二进制）；环境手册 §5.3 明文「环境不持久，WSL 重装后重跑」。
- **迁移方式**：生产/新 WSL 上 `apt install libcgal-dev libeigen3-dev libboost-dev g++ cmake` → `bash scripts/build_alpha_wrap.sh`（产物落 cpp 同目录）。
- **行为差异**：无（参数定版 --alpha 0.2 --offset 0.1 在调用侧 real2sim_alphawrap.py，二进制本身无配置）。

### 行8 · CoACD（凸包分解）—— ✅ pip 化，三处实位

- **结论**：✅ 已 pip 化（`coacd>=1.0` 在 requirements.txt），**容器内实测 import 可用**；与 CGAL 双链并存构成碰撞双路线（素材指南 §6）。
- **依据**：三处实位——① backend 容器（§2 实测 `import coacd` ok）；② Windows `backend\.venv` coacd 1.0.14；③ WSL `~/t48-venv` coacd 1.0.14（票98 重包实录，环境手册 §5.4）。
- **迁移方式**：无需单独迁移（随 requirements/pip 自动就位）。
- **行为差异**：无。

### 行9 · t48-venv（WSL 资产管线 Python 环境）—— 🔵 非 Docker 路径

- **结论**：🔵 venv 类产物不迁移，重建成本两行命令。
- **依据**：实位 **`~/t48-venv`**（Py3.12，2026-10-06 盘点核实）。⚠️ 环境搭建手册 §5.4 原写作 `~/sim2real/t48-venv`，与实态有路径偏差——2026-10-07 已同步对齐为 `~/t48-venv`（t48-venv 本体已随项5 归档，此路径仅用于未来重建）。
- **迁移方式**：`python3 -m venv ~/t48-venv && ~/t48-venv/bin/pip install coacd==1.0.14 rtree`（版本按票98 实录钉死）。
- **行为差异**：无。

### 行10 · m2b_ev 等运行目录 —— 🔵 运行期再生产物

- **结论**：🔵 无需迁移：ev 目录是链路运行的工作目录（运行期自动生成），迁的是「重建能力」不是「目录本身」。
- **依据**：`~/sim2real/` 下 m2a_ev / m2b_ev / m3_ev / m4f_ev / teleop_ev / platform_scenes 2026-10-06 盘点核实在位；环境手册 §5.2「ev 运行目录（任务工作目录，自动生成）」。
- **迁移方式**：不迁移；历史 trace/证据按需拷 `.scratch/evidence`（注意清单 C15：运行期产物一律写 WSL ext4——直接写 /mnt/c 会撞 9P I/O 停摆冻结，跑完再回拷 Windows 侧）。
- **行为差异**：无。

### 行11 · GPU 渲染（Blender Cycles 缺陷渲染 / 训练 GPU 直通）—— ❌ 现状迁不了

- **结论**：❌ **容器化路径现状为零**：渲染与训练都锚在 Windows 原生 GPU 栈上，backend 容器里做不了 YOLO 推理（行1），SITL 容器未验证（行4）。
- **依据**：
  - **缺陷渲染**：Blender 是 Windows 版 `tools/bin/blender-4.5.13-windows-x64/`；`tools/defect_render/defect_render.py:411` 设备优先级 `("OPTIX", "CUDA")`、`cycles.device = "GPU"`——锚 NVIDIA GPU + OPTIX；该工具不在任何容器镜像内，由平台 defect runner 经宿主进程调用（defects.py 守卫注释「本机 GPU 推理」）。
  - **训练 GPU 直通**：`code\.venv` torch 2.14.0+cu126（环境手册 §0.3），yolo_finetune / train_velocity 均宿主 Windows 原生跑；容器面 `SIM2REAL_DEPLOY=compose` 直接拒（§2 实测 422）。
- **迁移方式（如果要）**：生产 Linux 装 Blender Linux 版（defect_render 逻辑可复用，OPTIX 缺失自动落 CUDA）+ 原生 NVIDIA 驱动/CUDA；容器化则加 `nvidia-container-toolkit` + `gpus: all`（清单 C5）。**本机全部未验证**，有 Linux GPU 机时单列验证任务。
- **行为差异**：GPU 访问形态差异（清单 C5）——Windows WSL2 半虚拟化 vs Linux 原生透传；OPTIX 仅 NVIDIA+Blender 官方构建。

---

## 5. 已知缺口汇总（迁移视角的三句话结论）

1. **能直接容器化迁移的**：平台三件（pg + backend + frontend）——用迁移包部署（§3），2026-12-10 在本机演练通过。代价是容器面只是「编排面」：做不了 YOLO 推理，没有 GPU，链路任务返回 422（**迁移后逐功能可用/不可用清单见 §6**）。迁移脚本还没有在干净的 Linux 机器上运行过。
2. **要走原生重建（非 Docker）的**：全部实飞/训练/资产链路（行5-10）——生产 Ubuntu + scripts/linux 安装脚本 + 双 venv + 三工具重编，环境手册是唯一权威路径。这条路在生产机上尚未实测。
3. **现状迁不了/未验证的**：GPU 渲染与训练的容器化（行11，❌）、px4-sitl 容器栈（行4，🟡 未验证非不可行——镜像构建量大，M2a 前补验）。

---

## 6. 平台三件迁移后可用功能清单（行1-3 展开：迁到其他环境后能干什么）

> 本节回答「三件迁到别的机器后，浏览器打开 8090，哪些功能真能用」。形态 = `SIM2REAL_DEPLOY=compose` 容器编排面；**前端构建进镜像，全部页面都能打开**（前端镜像已于 2026-12-10 按当前代码重建），差别在数据与操作（下表）。访问范围见 §3「对外暴露」：后端没有认证，宿主端口默认只绑本机。
>
> **复核日期**：下表是 2026-10-06 的实测结果。2026-12-09 和 2026-12-10 复核了标注日期的行，其余行没有逐项复测。
>
> **数据前提**：compose 按仓库根的相对路径挂载下面十二个路径。用迁移包部署时，这些路径由 `deploy.sh` 安装；迁移包没有带的训练结果目录，在启动时由 Docker 建成空目录。只读挂载十一个：`assets/`、`datasets/`、`code/m2a/`、`code/m2b/`、`code/platform/frontend/public/`、`code/platform/backend/.env`，以及五个训练结果目录（`code/m4/` 下的 `runs`、`rollouts`、`gateway_runs`，`code/yolo/runs`，平台训练目录 `code/platform/backend/app/runners/assets/m4_platform/runs`）；读写挂载一个：`.scratch/evidence/`。迁移包默认不带 `assets/`、`datasets/`、证据目录和训练数据，不带时对应的页面是空态（§3）。注意 `assets/waypoints/`、`assets/scenes/*/model*` 是 **gitignore 盘上唯一**，clone 不带。

### 6.1 ✅ 迁过去就能用（纯 API + DB + 只读资产 + GLM HTTP）

| 功能 | 依据 |
|---|---|
| 系统健康 + 算力看板 | `/api/system/health`、`/api/system/resources`（psutil 采样；没有 GPU 的环境里 GPU 一段为空）。2026-12-10 复核：均 200 |
| AI Agent 全套（会话/消息/日报/AI 发起任务记录） | GLM OpenAI 兼容 API 直连（httpx 纯 HTTP；GLM Key 经 backend/.env 进容器） |
| AI 视觉分析（场景质量评估/训练诊断/图表解读） | GLM 直连，图源 = 挂载目录 |
| 场景语义标注 / 材质绑定（人工确认入库） | 写 `scene_assets.meta`（**DB**，catalog/agent 实态） |
| 场景库浏览 / 碰撞清单 / 碰撞文件下载 | assets 只读挂载 |
| 重建工作区列表（浏览） | assets 只读挂载；2026-12-09 复核：200。**发起重建属任务创建 → 6.2** |
| 数据集列表（浏览） | datasets 只读挂载。2026-12-10 复核：200，遍历期间后端照常响应其他请求 |
| 训练回放页（训练运行清单、曲线、回放）、YOLO 效果页的产物图 | 迁移包带 `--with-training` 时可用：训练结果目录只读挂载，清单与本机一致。2026-12-10 复核 |
| 数据回流：标注队列列表 | 2026-12-09 复核：200；场景名非法时返回 400。上传、导入、采集属宿主专用 → 6.2 |
| 证据浏览 / 下载 | `.scratch/evidence` 挂载（读写挂载，但容器面无 runner 产生新证据） |
| 设备管理 CRUD | DB |
| 策略库 + deploy 登记 | DB（`Policy.meta.deploys` 追加记录；对真网关的实际生效见 6.3） |
| 行业方案包浏览 | assets/datasets 读 |
| 缺陷历史查看（检出结果/照片/报告/实例/贴图） | 读挂载的**已有**产物 |
| 任务历史只读（列表/详情/事件/遥测回放/artifacts） | DB + 挂载 |

### 6.2 ❌ 守卫拒绝（422，报错明确，设计如此）

| 功能 | 表现 |
|---|---|
| 任务创建——任意 kind（实飞/Real2Sim 重建/训练/评测，全部链路类） | `POST /api/tasks` → 422 + 宿主切换指引（tasks.py:127；2026-12-10 复核） |
| 缺陷检测 detect / 缺陷拍摄回灌 ingest（本机 GPU 推理） | 422（defects.py:38、65；2026-12-10 复核） |
| 数据回流的导入 | 422（backflow.py:184；2026-12-10 复核）。上传和采集在入口处调用同一个守卫（backflow.py:106、641） |

### 6.3 ⚠️ 静默不可用（无守卫，注意识别——表现为空态/写失败，不是 422）

| 功能 | 容器面表现 | 根因 |
|---|---|---|
| 遥操作 start / stop | 启动失败（TeleopError 409 或进程异常） | 网关进程 = Windows `code\.venv\Scripts\python.exe` 拉起（teleop 服务 VENV_REL 硬编码），容器内无此文件、无 MuJoCo |
| 训练回放页（m4stats 曲线 / rollouts） | **空清单**（空态，不报错） | 迁移包没有带 `--with-training`：五个训练结果目录是空挂载。训练运行产物不在后端镜像里 |
| 缺陷分割评估页 YOLO 产物图 | 空 | 同上，迁移包没有带 `--with-training` 时 `code/yolo/runs` 是空挂载 |
| 训练回放页保存备注（命名、标签、备注） | **写失败（500）** | 要往训练结果目录里写 `run_notes.json`，训练结果目录是 **只读挂载**（与航线编辑器同一类） |
| 航线编辑器：保存/模板创建/删除；编辑器出生点拖拽保存 | **写失败（500）** | 写 `assets/waypoints/`、`assets/scenes/*/flight_plan.json`——assets 为 **:ro 只读挂载**（GET 浏览可用） |
| 策略 deploy 对真网关生效 | 登记成功但无实际效果 | 容器面无 8420 网关进程 |

### 6.4 一句话口径

三件迁过去 = **「Web 查询 + AI 分析 + 资产/证据浏览」站**：看、问、管（设备/策略/任务记录）都在；凡涉及「**跑链路、跑 GPU、写资产**」的功能（发任务、缺陷推理、遥操作、航点/出生点编辑保存、训练结果的备注编辑）一律回到宿主形态后端 8421（Windows 现役）或生产 Linux 原生重建（§3 的「实飞/训练链路」一行）。
