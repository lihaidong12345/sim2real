# 平台后端镜像（票据 25）。离线纪律（v1 docker/px4-sitl.Dockerfile 同源）：
# 仅在有网的开发机 build 一次产出镜像 → docker save → 生产侧只 docker load，绝不在生产拉取。
# 行尾 C11：仓库 .gitattributes 保 LF；构建上下文经根 .dockerignore 白名单收窄。
FROM python:3.11-slim
ENV PYTHONUNBUFFERED=1 \
    PIP_INDEX_URL=https://pypi.tuna.tsinghua.edu.cn/simple \
    PIP_DISABLE_PIP_VERSION_CHECK=1

# 容器内复刻仓库布局：/sim2real = 仓库根（config.project_root_win 依赖 config.py 上溯 5 级）
WORKDIR /sim2real/code/platform/backend

COPY code/platform/backend/requirements.txt ./
RUN pip install --no-cache-dir -r requirements.txt

COPY code/platform/backend/app ./app
COPY code/platform/backend/alembic.ini ./alembic.ini
COPY code/platform/backend/alembic ./alembic
COPY code/platform/backend/scripts ./scripts
# 前端静态兜底（nginx 为主托管；dist 不进镜像，main.py 检测缺失即跳过挂载）

EXPOSE 8421
# CMD 显式绑 0.0.0.0：容器内必须对外监听，不受宿主 .env 的 SIM2REAL_API_HOST=127.0.0.1 影响
CMD ["python", "-m", "uvicorn", "app.main:app", "--host", "0.0.0.0", "--port", "8421"]
