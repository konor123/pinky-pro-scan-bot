#!/usr/bin/env bash
# 호스트 ~/.ssh에서 로봇 접속에 필요한 파일만 복사하고, .venv가 없으면 setup_station.sh로 만든 뒤 명령을 실행한다.
set -euo pipefail

if [ -d /host-ssh ]; then
    mkdir -p /root/.ssh && chmod 0700 /root/.ssh
    for f in config known_hosts pinky pinky.pub; do
        [ -f "/host-ssh/$f" ] && cp "/host-ssh/$f" "/root/.ssh/$f"
    done
    chmod 0600 /root/.ssh/* 2>/dev/null || true
fi

if [ -f /work/scripts/setup_station.sh ] && { [ ! -x /work/.venv/bin/python ] || [ ! -f /work/.venv/.station_ok ]; }; then
    echo "[station] .venv 설치(처음 한 번, 몇 분 걸림)" >&2
    scripts/setup_station.sh >&2
    touch /work/.venv/.station_ok
fi

export PATH="/work/.venv/bin:$PATH"
exec "$@"
