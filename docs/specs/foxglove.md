# foxglove

- 코드: `tools/scan_to_mcap.py`, `ros/scan3d_robot/launch/foxglove.launch.xml`, `scripts/robot.sh start foxglove`
- 테스트: `tests/test_scan_to_mcap.py`
- 출처: foxglove-sdk 0.31.0(Python, `foxglove.open_mcap`, `foxglove.log`, `foxglove.messages.SceneUpdate`), apt `ros-jazzy-foxglove-bridge`

## 하는 일

보기 전용이다. 스캔 흐름(`robot_agent` ↔ `station`)은 바꾸지 않는다.

1. **로봇 ROS 보기**: 로봇에서 Foxglove 브리지(웹소켓, 기본 8765)를 띄워 맥의 Foxglove 앱이 ROS 토픽(`/map`, `/scan`, `/tf`, `/odom`, Nav2 `/plan`·costmap 등)을 본다. TCP 하나라 Docker·NAT·로봇 AP에서도 된다.
2. **스캔 결과 보기**: 재구성이 끝난 `scans/<id>`를 MCAP 파일 하나로 바꿔 Foxglove 3D 패널에서 연다.

## 인터페이스

- `scripts/robot.sh -H <host> start foxglove`: `robot_scan`이 떠 있으면 그 역할 도메인(L 11, H 12)과 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로, 아니면 기본 도메인으로 브리지를 띄운다. `stop foxglove`·`stop all`로 끈다. 로봇에 `ros-jazzy-foxglove-bridge`가 있어야 한다(sudo apt).
- `tools/scan_to_mcap.py scans/<id> [-o out.mcap]` → 기본 `scans/<id>/out/scan.mcap`
  - `/scan/mesh`: `out/mesh.ply`의 꼭짓점·삼각형·꼭짓점 색(`TriangleListPrimitive`, indices)
  - `/scan/board`: 판 테두리(`board_mm`)와 표식 사각형(`tags[].corners`). `scans/<id>/board.json`, 없으면 `config/board.json`
  - `/scan/cameras`: 역할별 `views.json`의 `T_cam_board`에서 카메라 위치 `−Rᵀt`(공 2 cm)와 광축 `Rᵀ·z` 0.1 m(선). L 파랑, H 주황
  - 모든 엔티티의 frame은 `board`(판 좌표, m)
- `convert(scan_dir, out) -> {"vertices", "triangles", "cameras": {role: n}, "out"}`, `camera_poses(scan_dir) -> {role: [(p, tip)]}`

## 사용

- 지도 작성·Nav2: `robot.sh start robot` → `start mapping`(또는 `navigation map:=…`) → `start foxglove` → 앱에서 `ws://<로봇 주소>:8765`
- 스캔 중: `robot.sh start robot_scan` → `start foxglove` → 앱에서 `/scan`·`/odom`·`/tf`. 카메라 영상은 토픽이 없어 보이지 않는다.
- 스캔 뒤: `scripts/station_docker.sh python tools/scan_to_mcap.py scans/<id>` → 앱에서 `scan.mcap` 열기 → 3D 패널 Display frame `board`

## 완료 테스트

| 테스트 함수 | 입력 | 통과 조건 |
|---|---|---|
| `test_convert` | 0.1 m 상자 메시, L 시점 1개 | 꼭짓점 8, 삼각형 12, 카메라 `{L: 1}`, MCAP에 `/scan/mesh`·`/scan/board`·`/scan/cameras` 세 토픽이 `foxglove.SceneUpdate` 스키마로 있음 |
| `test_camera_position` | 판 +x 0.6 m, 높이 0.2 m에서 판 중심을 보는 카메라 | 위치가 같고 광축 끝이 −x로 0.1 m |
