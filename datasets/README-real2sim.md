# datasets · Real2Sim 重建素材(P1 票据 20 解压校验记录)

> 本目录整体 gitignore(`datasets/**`,放行 `*.md`);档案为原始素材勿改动,派生工作区在 `assets/reconstruct/`。
> 解压执行:2026-09-12(票据 20 批1),工具 py7zr 1.1.3 / stdlib zipfile,日志 `.scratch/evidence/t20-real2sim/extract.log`。

## 1. ETH3D courtyard(正式重建,已知位姿 + 激光真值定尺度)

| 项 | 值 |
|---|---|
| 档案 | `courtyard_dslr_undistorted.7z`(478 MB)→ `courtyard/` |
| 图像 | `courtyard/images/dslr_images_undistorted/` **38 张**(~6200×4134 JPG,已去畸变) |
| 标定 | `courtyard/dslr_calibration_undistorted/{cameras,images,points3D}.txt` — **COLMAP 文本格式已知位姿**(4 相机 PINHOLE,坐标系=数据集世界系) |
| 激光真值 | `courtyard_scan_eval/courtyard/dslr_scan_eval/{scan1,scan2}.ply`(195/201 MB)+ `scan_alignment.mlp` — 与标定同世界系,定尺度/对标用 |
| 来源 | https://www.eth3d.net/data/courtyard_dslr_undistorted.7z ;scan_eval 取自 https://www.eth3d.net/data/multi_view_training_dslr_scan_eval.7z 的 courtyard 子集(4 项,6s) |
| 协议 | 官网未附正式 license 文本,惯例非商业科研+引用(ETH3D: Schöps et al. CVPR 2017) |
| 用法 | `mode=known_poses`:特征→匹配→point_triangulator(免 SfM,坐标直出数据集系)→稠密→Poisson;mesh 顶点与激光真值直接对标 |

## 2. COLMAP south-building(管线演练,无 GT 尺度)

| 项 | 值 |
|---|---|
| 档案 | `south-building.zip`(400 MB)→ `south-building/` |
| 图像 | `south-building/images/` **128 张** JPG |
| 自带 | `database.db`(212 MB 官方特征库)+ `sparse/{cameras,images,points3D}.txt`(官方模型)——本平台演练**从零跑全流程**,不使用自带 db/sparse |
| 来源 | https://github.com/colmap/colmap/releases/download/3.11.1/south-building.zip (COLMAP 官方示例) |
| 协议 | BSD 软件项目附带,无单独数据协议 |
| 用法 | `mode=sfm`:feature_extractor(SIMPLE_RADIAL single_camera)→ exhaustive_matcher → mapper → 稠密 → Poisson |

## 3. 备选素材(未解压,随需)

- `multi_view_training_dslr_scan_eval.7z`(1.8G):ETH3D 全 24 场景激光真值,其余 23 场景按需同法提取子集。
- BlendedMVS 3 场景:`datasets/blendedmvs/`(已有);Replica:`datasets/replica/`(v1 遗产,office_0/hotel_0)。
- 实拍素材到位后走同一导入口(拍摄指南 v0,票据 09)。

## 4. 校验结论(2026-09-12)

- [x] courtyard:38 图 + 标定三件套齐;PINHOLE 内参 4 组,images.txt 位姿 38 组,均值观测 3653 点/图
- [x] courtyard 激光:scan1/scan2.ply 解压完整(195/201 MB)
- [x] south-building:128 图;官方 db/sparse 在位(备用)
- [x] 三档案体积与票据 09 记录一致(478M/1.8G/400M)
