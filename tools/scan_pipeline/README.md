# 票 177 · 仿真扫描场景资产生成管线(tools/scan_pipeline/)

「真实扫描导入」方案的仿真预演工具化(票 176 调研收编;用户推荐案两管线之一,
RL 主线维持 2.5D 不变)。全 CPU 零 GPU、零训练、不碰 8421/5173、不写 assets/scenes。

## 一键全链(刀 1→2→3)

```bash
bash tools/scan_pipeline/run_pipeline.sh <scene> <ckpt_dir> <out_dir> [budget_s=600]
# 产物 <out_dir>/:
#   scan/        cloud_raw.ply + cloud_voxel.ply + frames.npz + trajectory_ep0.csv
#                + sweep_summary.json(含轨迹零扰动收据)+ coverage_eval.json
#   recon/       meshed-poisson.ply + meshed-poisson-simplified.ply + recon_log.json
#   collision/   part_*.obj + coacd_report.json
#   scene_pkg/   visual.ply + model/meshes/collision/* + meta.json
#                + dog_loop.json + coverage_walk.npz + coverage_patrol.json
#                + ground_terrain.npz + dog_data_summary.json   ← 狗端四件套(刀 3)
```

## 分工具

| 工具 | 作用 | 关键参数 |
|---|---|---|
| `sweep_scan.py`(刀 1) | 离线稠密扫描:直连 mj_ray 48 环(-85°..+55°)×720 方位 @2Hz 12m(票 176 实测冻结档),进程内 monkeypatch eval_coverage.lidar_scan,零产品代码 | `--scene --ckpt --out --budget-s --ref-traj`(轨迹零扰动收据) |
| `recon_mesh.py`(刀 2) | 统计离群去除(20,2.0)→ 法线(knn30 朝向扫描原点)→ COLMAP poisson_mesher depth11(真机同款 tools/bin/colmap.exe)→ mesh_simplifier 10 万面 | `--cloud --frames --out-dir [--noise-sigma]` |
| `coacd_pack.py`(刀 2) | CoACD 凸包分解(threshold 0.05=票 20 先例)→ 场景包(布局对齐 v2 票 20) | `--mesh --out-dir --pkg-dir --visual --scene-name` |
| `make_dog_data.py`(刀 3) | 狗端四件套:dog_loop(轨迹派生环线)/coverage_walk(云足迹占用∩薄高程带≤1.2m)/coverage_patrol(票 175 蛇形/周界环口径)/ground_terrain;附 ground_z_m 核验+l0_mode 决策辅助 | `--traj --cloud --out-dir --spacing` |

## 契约(冻结)

- **RL 主线零触碰**:扫描器直连 mj_ray 绕过 LidarParams 在线校验域(48 环超
  LAYERS_RANGE(1,4)=票 174 离线档同口径);不改 eval_coverage 评测语义;
  每场景附轨迹零扰动收据(trajectory 与参照集 array_equal)。
- **质量门 GT 口径=传感器可见面**(票 176 冻结),不对 visual.glb 门判;sim
  碰撞-visual 表征差=已知独立发现随记录,不阻本票。
- 成本带(票 176 实测):扫描 138s+后段 94s/场景 ~67MB 原始云;10-60min CPU。

## 刀 4(导入验收 E2E,独立跑)

场景包注册进狗端场景清单(assets/scenes/<scene>)→ 雷达页加载/spawn 可走校验
→ 巡检会话全链;与原场景走查对比。v1 数据件为云导出口径,ray-ground 探针
校准版待 E2E 后定版(make_dog_data.py 头注)。

## 票 188 · 新场景 onboarding 流水线(`onboard_scene.py`)

177 管线产「包」,本工具管「进门」——四段一刀:
**G 门预检**(G1 四件套完整性/G2 ground_terrain 128b schema/G3 活动域覆盖
(契约面=spawn∪dog_loop 环线 ⊆ 云足迹域±3m;coverage_patrol 航线与 terrain
网格域溢出=advisory,l0_ground=terrain 声明时升级硬门)/G4 spawn 可走/G5 航点
全可走)→**可走定标**(格数/面积/占比+逐航点 in/out+l0_mode 判定+cull 预览)
→**配方推荐**(recipe.json:l0_ground/cull_ground_hulls 推荐 vs 在册 diff+
lidar 三分档 174+策略域注记 181)→**预注册模板**(onboarding_report.json+md:
A/B 判责口径=177 刀 4 冻结+E2E checklist 六项)。

```bash
# 已注册场景(消费端直连:scene_l0.load_ground_terrain / patrol.validate_spawn_walkable)
python onboard_scene.py --scene hautefort_scan --in-place   # 报告落包内
# 注册前预检(任意路径;栅格可走式与 validate_spawn_walkable 同式内联)
python onboard_scene.py --pkg <场景包路径> --out <报告目录>
```

退出码:0=全门 PASS / 1=有门 FAIL / 2=用法或装载错误。全 CPU;产品代码零触碰
(包内只新增 recipe.json+onboarding_report_*.json/md,既有件零改动)。
