# robots 原始模型素材（gitignore，可再生）

来源（download/ 完整镜像 zip，2026-09-11 提取）：

| 目录 | 来源 | 说明 |
|---|---|---|
| `x500/` `x500_base/` | PX4-gazebo-models-main.zip `models/x500*` | 无人机（v1 同款机架）；DAE+STL+纹理，SDF 引用 `x500_base/meshes` |
| `b2_description/` | unitree_ros-master.zip `robots/b2_description` | 机器狗 B2（v1 同款）；URDF 引用 `meshes/` 13 个 DAE |
| `go2_description/` | unitree_ros-master.zip `robots/go2_description` | 机器狗 Go2 对照；URDF 引用 `dae/` 7 个 DAE（meshes/ 与 dae/ 重复已删） |

已删减（未被 URDF 引用）：b2 trunk*.dae（47.9MB 高模，URDF 最终产物用 base_link.dae）。

再生：从 download/ 两个 zip 重新提取（保持上表相对结构）。three.js 侧加载：x500 走 DAE（ColladaLoader），Go2/B2 走 URDF（urdf-loader，需把 `package://<pkg>/...` 映射到本目录）。3D 接入属票据 16 挂起范围，M4′ 不动。
