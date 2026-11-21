#!/usr/bin/env bash
# 맥에서 스캔 PC 도구를 Linux 컨테이너(docker/station)로 실행한다.
# 사용: scripts/station_docker.sh [--build] [명령...]   (명령이 없으면 bash)
#   scripts/station_docker.sh tools/scan.sh --hello --only L
#   scripts/station_docker.sh python tools/snapshot_test.py --robot L --count 24 --save
#   scripts/station_docker.sh python -m pytest -q tests/test_env.py tests/test_align.py
# 저장소는 /work에 그대로 연결되므로 scans/, out/ 결과는 맥에서 바로 보인다.
# 컨테이너의 .venv는 도커 볼륨(scan3d-station-venv-<arch>)이라 맥의 .venv와 섞이지 않는다.
# 기본 플랫폼은 linux/amd64(Apple Silicon에서는 에뮬레이션). arm64용 pyrealsense2 2.59.2는 rs.align 채움이
# 낮아(tests/test_align.py::test_align_identity 88%, amd64 96%) 실제 스캔 PC(x86 Ubuntu)와 결과가 달라진다.
# arm64로 돌리려면 SCAN3D_PLATFORM=linux/arm64.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PLATFORM="${SCAN3D_PLATFORM:-linux/amd64}"
ARCH="${PLATFORM#linux/}"
IMAGE="scan3d-station:24.04-$ARCH"
VOLUME="scan3d-station-venv-$ARCH"

if [ "${1:-}" = "--build" ] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    [ "${1:-}" = "--build" ] && shift
    docker build --platform "$PLATFORM" -t "$IMAGE" "$ROOT/docker/station"
fi

TTY=()
if [ -t 0 ] && [ -t 1 ]; then
    TTY=(-it)
fi

exec docker run --rm ${TTY[@]+"${TTY[@]}"} --platform "$PLATFORM" \
    -v "$ROOT:/work" \
    -v "$VOLUME:/work/.venv" \
    -v "$HOME/.ssh:/host-ssh:ro" \
    -e SCAN3D_UPLOAD="${SCAN3D_UPLOAD:-}" \
    "$IMAGE" "$@"
