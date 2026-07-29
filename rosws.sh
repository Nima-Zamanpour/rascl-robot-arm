#!/usr/bin/bash
# Group-specific names: the lab machine is shared and another group runs
# the same tooling -- a common name would silently attach to THEIR
# container (and their image builds would shadow ours).
IMAGE_NAME=${IMAGE_NAME:-ros2-irs-rascl-gruppe2}
CONTAINER_NAME=${CONTAINER_NAME:-$IMAGE_NAME}

set -e

# Succeeds if the image is missing, or was built before the last Dockerfile edit.
# A plain (cached) build is cheap when the Dockerfile content did not actually
# change, so triggering on the timestamp is safe.
image_is_stale() {
  local created image_time dockerfile_time
  created=$(docker image inspect -f '{{.Created}}' "$IMAGE_NAME" 2>/dev/null) || return 0
  image_time=$(date -d "$created" +%s 2>/dev/null) || return 0
  dockerfile_time=$(stat -c %Y Dockerfile 2>/dev/null) || return 1
  [ "$dockerfile_time" -gt "$image_time" ]
}

# Check if the container is already running
if ${NO_ATTACH:-false} || ! docker ps --format "{{.Names}}" | grep -q "$CONTAINER_NAME"; then
  if ${REBUILD:-false}; then
    echo "Rebuilding Container without cache"
    docker buildx build --network host --no-cache -t $IMAGE_NAME .
  elif ${SOFT_REBUILD:-false} || image_is_stale; then
    echo "Building Container (image is missing or older than the Dockerfile)"
    docker buildx build --network host -t $IMAGE_NAME .
  else
    echo "Container build has been skipped since the image is up to date."
    echo "To force a full rebuild without cache, pass REBUILD=true."
  fi
  echo "Starting Container ..."
  mkdir -p .devcontainer/
  touch .devcontainer/.bash_history

  # Detect WSL and set X11 socket mount accordingly
  if grep -qiE "microsoft|wsl" /proc/version; then
    X11_MOUNT="-v /mnt/wslg/.X11-unix:/tmp/.X11-unix"
  else
    X11_MOUNT="-v /tmp/.X11-unix:/tmp/.X11-unix"
  fi

  docker run -it --rm \
    --name ${CONTAINER_NAME} \
    --privileged \
    --network=host \
    --cap-add CAP_NET_RAW \
    --cap-add CAP_NET_ADMIN \
    --cap-add CAP_IPC_LOCK \
    --cap-add CAP_SYS_NICE \
    -v ./:/root/ws \
    -v ./.devcontainer/.bash_history:/root/.bash_history \
    ${X11_MOUNT} \
    -v ${XDG_RUNTIME_DIR}/${WAYLAND_DISPLAY}:/run/user/$(id -u)/${WAYLAND_DISPLAY} \
    -v ${HOME}/.Xauthority:/root/.Xauthority \
    -e XAUTHORITY=/root/.Xauthority \
    -e DISPLAY \
    -e WAYLAND_DISPLAY \
    -e XDG_RUNTIME_DIR=/run/user/$(id -u) \
    -e "TERM=xterm-256color" \
    -e "QT_X11_NO_MITSHM=1" \
    -e LIBGL_ALWAYS_SOFTWARE=0 \
    -e MESA_GL_VERSION_OVERRIDE=3.3 \
    --log-driver=none \
    --device /dev/cpu_dma_latency \
    ${IMAGE_NAME}
else
  echo "Attaching to running container ..."
  echo "$INFO"
  docker exec -it ${CONTAINER_NAME} bash
fi

echo "Good bye!"
