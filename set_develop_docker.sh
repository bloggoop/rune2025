#!/bin/bash
# 文件名：start_develop_docker.sh

CODE_PATH="$(pwd)"
CONTAINER_NAME="develop-docker"
IMAGE="ghcr.io/heu-wings-of-dream/autoaim-develop"

echo "使用代码路径：$CODE_PATH"
echo "容器名称：$CONTAINER_NAME"

# 检查容器是否已存在，如存在则报错退出
if sudo docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
    echo "错误：容器 $CONTAINER_NAME 已存在，请先处理（如手动删除或改名）" >&2
    exit 1
fi

# 确保 .ros 目录存在，避免挂载失败
mkdir -p "$HOME/.ros"

sudo docker run -itd --privileged --network host \
  --device=/dev:/dev \
  -v "$CODE_PATH":/workspace/AutoAim \
  -v "$HOME/.ros":/root/.ros \
  -w /workspace/AutoAim \
  --name "$CONTAINER_NAME" \
  "$IMAGE" \
  /bin/bash

if [ $? -eq 0 ]; then
    echo "容器 $CONTAINER_NAME 启动成功"
    echo "进入容器：sudo docker exec -it $CONTAINER_NAME /bin/bash"
else
    echo "容器启动失败，请检查错误信息" >&2
    exit 1
fi