# 스캔 PC 환경(Ubuntu 24.04, Python 3.12). macOS에는 pyrealsense2 2.59.2 휠이 없어 맥에서는 이 컨테이너로 스캔 PC 도구를 돌린다.
# 파이썬 패키지는 이미지에 넣지 않고, 첫 실행 때 scripts/setup_station.sh가 볼륨(/work/.venv)에 설치한다.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 PYTHONUNBUFFERED=1
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-venv python3-pip \
        openssh-client rsync curl ca-certificates \
        libgomp1 libgfortran5 libgl1 libegl1 libglib2.0-0 libx11-6 libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /usr/local/bin/station-entrypoint
RUN chmod 0755 /usr/local/bin/station-entrypoint
WORKDIR /work
ENTRYPOINT ["station-entrypoint"]
CMD ["bash"]
