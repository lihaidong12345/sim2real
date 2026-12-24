# 平台前端镜像（票据 25）：node 构建 → nginx 托管 + /api /ws 反代 backend 容器。
# 离线纪律同 backend.Dockerfile：开发机 build 一次 → save → 生产只 load。
# 行尾 C11：仓库 .gitattributes 保 LF。
FROM node:22-alpine AS build
WORKDIR /build
RUN npm config set registry https://registry.npmmirror.com
COPY code/platform/frontend/package.json code/platform/frontend/package-lock.json ./
RUN npm ci
COPY code/platform/frontend/index.html code/platform/frontend/vite.config.ts \
     code/platform/frontend/tsconfig.json ./
COPY code/platform/frontend/src ./src
COPY code/platform/frontend/public ./public
RUN npm run build

FROM nginx:alpine
COPY docker/nginx.conf /etc/nginx/conf.d/default.conf
COPY --from=build /build/dist /usr/share/nginx/html
EXPOSE 80
