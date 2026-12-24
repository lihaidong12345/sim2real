# robot2glb · 机器人真模型转换管线（票据 34）

DAE/STL + URDF/SDF → 单文件 Draco 压缩 glb，three.js GLTFLoader 直载。

## 用法

```bash
# Blender 4.5 portable（tools/bin/，南京大学镜像下载，免安装免 VPN）
tools/bin/blender-4.5.13-windows-x64/blender.exe --background --python tools/robot2glb/convert_robots.py -- [--only x500|b2|go2]
```

产物（入 git，可再生）：`code/platform/frontend/public/assets/robots/glb/{x500,b2,go2}.glb`
当前体积：x500 2.4MB（碳纤维纹理为主）/ b2 0.74MB / go2 0.53MB。

## 管线要点

1. **装配**：SDF 按 link(pose)∘visual(pose)、URDF 按 joint 树自根累计变换，把每个网格实例摆到位
   （`package://pkg/...` 与 `model://pkg/...` 两种 uri 都解析；`file://media/...` 为 gazebo 内建材质，跳过）。
2. **减面**：按**唯一网格** Decimate 到 ≤6k 面/网格，烘回共享数据——linked 实例导出自动去重
   （按实例减面会让每条腿各存一份，首跑 x500 曾 19.5MB）。
3. **压缩**：glTF 导出开 Draco mesh compression（5-10×）；解码器已从 three
   `examples/jsm/libs/draco/gltf/` 本地化到 `public/assets/robots/draco/`（离线可用，无 CDN）。
4. **贴图**：内嵌前最长边降到 1024（CF.png 4K→1024）。
5. **坐标系**：URDF/SDF 机器人学惯例 +X 前 +Z 上；Blender 导出 Z-up→Y-up，glb 内 +X 前 +Y 上，
   three.js 机体朝向按此对齐（yaw=0 时机头 +X）。
6. **单位哨兵**：装配后实测跨度与期望差整数量级（cm/mm 导入坑）时按 10^n 因子归一，日志打印。

## 再生

源素材 77MB gitignored（`download/` 两个 zip 重提取，见 `public/assets/robots/README.md`）；
glb 产物入 git，正常开发无需重跑本管线，改模型素材后才需要。
