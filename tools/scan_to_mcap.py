#!/usr/bin/env python3
"""스캔 결과를 Foxglove에서 여는 MCAP 파일로 바꾼다(docs/specs/foxglove.md).

  tools/scan_to_mcap.py scans/<id>            → scans/<id>/out/scan.mcap
  tools/scan_to_mcap.py scans/<id> -o a.mcap

담는 것(모두 판 좌표 `board`, 단위 m):
  /scan/mesh     색 있는 메시(out/mesh.ply)
  /scan/board    판 테두리와 표식 사각형(config/board.json, scans/<id>/board.json이 있으면 그것)
  /scan/cameras  역할별 시점마다 카메라 위치(공)와 광축 0.1 m(선). L 파랑, H 주황
Foxglove: 파일 열기 → 3D 패널 → Frame `board`, 위 토픽 켜기.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parents[1]

FRAME = "board"
ROLE_COLOR = {"L": (0.15, 0.45, 0.95), "H": (0.95, 0.55, 0.1)}
AXIS_LEN = 0.10


def _fm():
    from foxglove import messages as m
    return m


def mesh_entity(mesh_path: Path):
    """메시 → SceneEntity(TriangleListPrimitive, 꼭짓점 + indices + 꼭짓점 색)."""
    m = _fm()
    mesh = o3d.io.read_triangle_mesh(str(mesh_path))
    V = np.asarray(mesh.vertices, float)
    F = np.asarray(mesh.triangles, np.int64)
    C = np.asarray(mesh.vertex_colors, float) if mesh.has_vertex_colors() else np.full((len(V), 3), 0.7)
    tri = m.TriangleListPrimitive(
        points=[m.Point3(x=float(x), y=float(y), z=float(z)) for x, y, z in V],
        colors=[m.Color(r=float(r), g=float(g), b=float(b), a=1.0) for r, g, b in C],
        indices=[int(i) for i in F.reshape(-1)],
    )
    return m.SceneEntity(frame_id=FRAME, id="mesh", triangles=[tri]), len(V), len(F)


def board_entity(board: dict):
    """판 테두리 사각형 + 표식마다 모서리 사각형(LineLoop 대신 LineList로 한 번에)."""
    m = _fm()
    half = float(board["board_mm"]) / 2000.0
    loops = [[(-half, -half, 0.0), (half, -half, 0.0), (half, half, 0.0), (-half, half, 0.0)]]
    loops += [[tuple(c) for c in t["corners"]] for t in board["tags"]]
    pts = []
    for loop in loops:
        for a, b in zip(loop, loop[1:] + loop[:1]):
            pts += [m.Point3(x=a[0], y=a[1], z=a[2]), m.Point3(x=b[0], y=b[1], z=b[2])]
    line = m.LinePrimitive(type=m.LinePrimitiveLineType.LineList, thickness=2.0, scale_invariant=True,
                           points=pts, color=m.Color(r=0.1, g=0.1, b=0.1, a=1.0))
    return m.SceneEntity(frame_id=FRAME, id="board", lines=[line])


def camera_poses(scan_dir: Path) -> dict:
    """역할별 views.json의 T_cam_board → [(카메라 위치 −Rᵀt, 광축 끝 위치 + AXIS_LEN·Rᵀz)], 판 좌표."""
    out = {}
    for role in ROLE_COLOR:
        vpath = scan_dir / role / "views.json"
        if not vpath.exists():
            continue
        poses = []
        for v in json.loads(vpath.read_text(encoding="utf-8")):
            T = np.asarray(v["T_cam_board"], float)
            R, t = T[:3, :3], T[:3, 3]
            p = -R.T @ t
            poses.append((p, p + AXIS_LEN * (R.T @ np.array([0.0, 0.0, 1.0]))))
        out[role] = poses
    return out


def camera_entities(scan_dir: Path):
    """camera_poses → 역할별 SceneEntity(위치 공 + 광축 선)."""
    m = _fm()
    ents, counts = [], {}
    for role, poses in camera_poses(scan_dir).items():
        rgb = ROLE_COLOR[role]
        col = m.Color(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
        spheres, pts = [], []
        for p, q in poses:
            spheres.append(m.SpherePrimitive(
                pose=m.Pose(position=m.Vector3(x=p[0], y=p[1], z=p[2]),
                            orientation=m.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)),
                size=m.Vector3(x=0.02, y=0.02, z=0.02), color=col))
            pts += [m.Point3(x=p[0], y=p[1], z=p[2]), m.Point3(x=q[0], y=q[1], z=q[2])]
        lines = [m.LinePrimitive(type=m.LinePrimitiveLineType.LineList, thickness=2.0, scale_invariant=True,
                                 points=pts, color=col)] if pts else []
        ents.append(m.SceneEntity(frame_id=FRAME, id=f"cameras_{role}", spheres=spheres, lines=lines))
        counts[role] = len(poses)
    return ents, counts


def load_board(scan_dir: Path) -> dict:
    p = scan_dir / "board.json"
    if not p.exists():
        p = ROOT / "config" / "board.json"
    return json.loads(p.read_text(encoding="utf-8"))


def convert(scan_dir: Path, out: Path) -> dict:
    """scan_dir의 결과를 out(MCAP)에 쓴다. 돌려주는 값은 요약(테스트·출력용)."""
    import foxglove
    m = _fm()
    mesh_path = scan_dir / "out" / "mesh.ply"
    if not mesh_path.exists():
        raise FileNotFoundError(f"{mesh_path} 없음(재구성이 끝난 스캔 폴더인지 확인)")
    mesh_ent, nv, nf = mesh_entity(mesh_path)
    cam_ents, counts = camera_entities(scan_dir)
    board_ent = board_entity(load_board(scan_dir))
    out.parent.mkdir(parents=True, exist_ok=True)
    with foxglove.open_mcap(str(out), allow_overwrite=True):
        foxglove.log("/scan/mesh", m.SceneUpdate(entities=[mesh_ent]), log_time=0)
        foxglove.log("/scan/board", m.SceneUpdate(entities=[board_ent]), log_time=0)
        foxglove.log("/scan/cameras", m.SceneUpdate(entities=cam_ents), log_time=0)
    return {"vertices": nv, "triangles": nf, "cameras": counts, "out": str(out)}


def main(argv=None):
    ap = argparse.ArgumentParser(description="스캔 결과 → Foxglove MCAP")
    ap.add_argument("scan_dir", help="scans/<id>")
    ap.add_argument("-o", "--out", default=None, help="기본 scans/<id>/out/scan.mcap")
    args = ap.parse_args(argv)
    scan_dir = Path(args.scan_dir)
    out = Path(args.out) if args.out else scan_dir / "out" / "scan.mcap"
    s = convert(scan_dir, out)
    cams = ", ".join(f"{r} {n}" for r, n in s["cameras"].items()) or "없음"
    print(f"{s['out']}: 메시 꼭짓점 {s['vertices']}, 삼각형 {s['triangles']}, 카메라 {cams}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
