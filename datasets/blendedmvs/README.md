# BlendedMVS 数据集（票据 08 · 已就位 3 个场景）

- **下载日期**：2026-09-05
- **来源**：官方 GitHub Release v1.0.0 —— https://github.com/YoYo000/BlendedMVS/releases/tag/v1.0.0
  - 官方分发形式为分卷 zip（`BlendedMVS.z01…z15` + `BlendedMVS.zip`，合计 29.53 GB，GitHub 单文件 2GB 上限所致）
  - 本目录**未下载整包**：解析末卷中央目录获得全部 71,842 个条目的卷内偏移后，按场景字节区间以 HTTP Range 精准抽取（方法与脚本：`download/parse_cd.py`、`download/analyze_layout.py`、`download/extract_blendedmvs.py`，共下载约 760 MB）
  - 仓库 `download/BlendedMVS-master/project_lists/` 内含官方场景清单（PID→数据集划分），113 个 PID 与官方 `BlendedMVS.txt` 全部对应
- **许可**：CC BY 4.0（学习/研究可用，须注明出处，引用条目见官方 README）
- **结构**：与官方 zip 内部结构一致，未改名任何内部文件（MVSNet 输入格式）

## 已下载场景清单

| PID | 内容（预览确认） | 图像数 | 解压后大小 |
|---|---|---|---|
| `58eaf1513353456af3a1682a` | 圣心大教堂及周边街区（无人机航拍，"街道"典型场景，README 封面场景之一） | 125 | 279 MB |
| `58f7f7299f5b5647873cb110` | 乡村公路旁凉亭（无人机航拍，中小型室外结构+道路） | 294 | 633 MB |
| `58cf4771d0f5fb221defe6da` | 街边青铜雕塑群（最小场景，雕塑级细节，可检验重建精度） | 64 | 132 MB |

合计解压 1.1 GB（每场景含 `blended_images/`（原图+masked 成对）、`cams/`（`*_cam.txt` + `pair.txt`）、`rendered_depth_maps/`（.pfm），数量三者一致）。

## 完整性验证（2026-09-05）

- 抽取文件数与官方中央目录逐一相符（501 / 1177 / 257），无零字节文件
- 抽检：jpg SOI 头 ✓、pfm `Pf` 魔数 ✓、`*_cam.txt` 为官方 `extrinsic` 格式 ✓、`pair.txt` 首行数量与图像数一致 ✓
- 未做全量 CRC 比对（条目级文件名+字节数+抽检均通过；如需更强校验可补）

## 追加场景方法

如需再取其他场景：`cd sim2real && python download/extract_blendedmvs.py <PID> [<PID> ...]`。
场景字节布局见 `download/blendedmvs_layout.json`（各 PID 所在分卷与字节区间）；预览脚本 `download/preview_scenes.py <PID>` 可先取每场景前 2 张图确认内容。
