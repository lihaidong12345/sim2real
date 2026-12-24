# Replica 数据集（票据 08 · 已就位 2 个场景）

- **下载日期**：2026-09-05
- **来源**：官方 GitHub Release v1.0 —— https://github.com/facebookresearch/Replica-Dataset/releases/tag/v1.0
  - 官方分发 = 17 个分卷 tar.gz（`replica_v1_0.tar.gz.partaa…q`，合计 33,859,047,808 字节 ≈ 33.9GB，**仅整包无按场景下载**）
  - 下载方式：用户手动直连下载（免 VPN，实测 ~14MB/s，约 40 分钟）
- **许可**：Replica Dataset Research Terms——仅限非商业研究/教育用途（本项目为学习/技术验证，适用）；引用条目见官方 README
- **筛选策略**：全量 18 场景解压后约 45GB，按票据 08 只保留 2 个场景；分卷已删除

## 已保留场景

| 场景 | 内容 | 文件数 | 大小 | mesh.ply 顶点数 |
|---|---|---|---|---|
| `office_0/` | 办公室室内场景 | 17 | 1.00 GB | 589,517 |
| `hotel_0/` | 酒店室内场景 | 19 | 1.86 GB | 1,097,438 |

每场景自带完整结构（未改名任何内部文件）：`mesh.ply`（带顶点色四边形网格，mesh→Gazebo 导入链路的目标文件）、`textures/`（HDR ptex）、`glass.sur`（玻璃/镜面参数化）、`semantic.*`/`preseg.*`（分割）、`habitat/`（AI Habitat 导出）。

## 18 场景全量清单（来自完整 tar 清单，解压前记录）

apartment_0/1/2（7.68/3.21/3.61GB）、frl_apartment_0-5（各约 3GB）、hotel_0（1.86GB）、office_0-4（0.72-2.01GB）、room_0-2（1.09-1.62GB）；合计约 45.4GB。

## 验证记录（2026-09-05）

1. 分卷验收：17 个文件字节数与 GitHub API 发布值逐一相符，无临时残片
2. 全量完整性校验：完整解压流扫描（gzip CRC + 全部 tar 成员校验和），RC=0
3. 选择性解压：`cat part* | tar -xz office_0 hotel_0`，与 tar 清单逐文件核对——两场景 0 缺失、0 字节偏差
4. 分卷删除：33.9GB 已释放（C 盘余 143.2GiB）；`parts/` 空目录因残留进程句柄暂无法删除（0 字节，无影响，进程退出后可手动删除）
5. 追加其他场景：需重新下载 17 分卷再选择性解压（官方无按场景分发；这也是当初选 2 个场景的原因）

## 用途

票据 05 选定的「mesh → Gazebo 导入」第二验证场景（M3 增量接入，不阻塞 M2a）。

## 公开仓库说明（2026-12-24 起）

仓库不再跟踪由 `mesh.ply` 派生的 Gazebo 网格与重建报告（`code/m3/assets/replica_office_0/meshes/`、
`code/sim_scene/models/replica_office_0/meshes/` 及 `process_report.json`——数据集许可为非商业研究/教育
用途，禁止再分发；本机磁盘上的副本保留）。需要时，下载本数据集后运行：

```bash
code/m3/process_mesh.py datasets/replica/office_0/mesh.ply --outdir code/sim_scene/models/replica_office_0
```

即可重新生成 `visual.glb` / `collision.stl`（平台里对应 scene_convert 任务，同一链路）。
`model.sdf` / `model.config` 是项目自写的 Gazebo 包装，仍在仓库中，无需再生成。
