# PX4 v1.17 SITL + Gazebo Harmonic（headless）构建镜像
# ⚠️ 使用约束（2026-09-05 用户要求）：本 Dockerfile 【仅在有网的开发机上使用一次】，
#    用于产出离线镜像；Linux 生产环境可能无网络，生产侧只执行 docker load，绝不在生产拉取。
#
# 开发机流程（有网，一次性）：
#   1) docker build -t sim2real/px4-sitl:v1.17.0 -f docker/px4-sitl.Dockerfile docker/
#   2) docker save -o dist/sim2real-sitl-images.tar sim2real/px4-sitl:v1.17.0 sim2real/ros2-jazzy-agent:v1
# 生产机流程（无网）：
#   3) docker load -i sim2real-sitl-images.tar
#   4) docker compose -f docker/compose.sitl.yml up
# 状态：📋 已文档化未验证（镜像构建量大，M2a 前补验）
FROM px4io/px4-dev-noble:latest
ARG PX4_VERSION=v1.17.0

# Gazebo Harmonic（osrf 官方源，仅开发机构建阶段访问）
RUN apt-get update && apt-get install -y --no-install-recommends curl gnupg lsb-release \
 && echo "deb [signed-by=/usr/share/keyrings/gz.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" > /etc/apt/sources.list.d/gazebo-stable.list \
 && curl -sSL https://packages.osrfoundation.org/gazebo.gpg | gpg --dearmor -o /usr/share/keyrings/gz.gpg \
 && apt-get update && apt-get install -y --no-install-recommends gz-harmonic \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /src
RUN git clone --branch ${PX4_VERSION} --depth 1 --recursive \
      https://github.com/PX4/PX4-Autopilot.git
WORKDIR /src/PX4-Autopilot
RUN make px4_sitl gz_x500 -j$(nproc)

ENV HEADLESS=1
EXPOSE 14540/udp 14550/udp 4560/udp
# 容器默认启动即 headless SITL（验证过 make 会进入交互 shell，生产编排中改为非交互命令）
CMD ["bash", "-lc", "timeout 60 make px4_sitl gz_x500 HEADLESS=1 || true; sleep infinity"]
