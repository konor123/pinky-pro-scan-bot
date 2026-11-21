"""tools/scan_to_mcap.py: 스캔 폴더 → Foxglove MCAP(docs/specs/foxglove.md)."""
import json

import numpy as np
import open3d as o3d
from mcap.reader import make_reader

from tools import scan_to_mcap


def _scan_dir(tmp_path):
    d = tmp_path / "scan"
    (d / "out").mkdir(parents=True)
    box = o3d.geometry.TriangleMesh.create_box(0.1, 0.1, 0.1)
    box.paint_uniform_color([1.0, 0.0, 0.0])
    o3d.io.write_triangle_mesh(str(d / "out" / "mesh.ply"), box)
    # 판 +x 쪽 0.6 m, 높이 0.2 m에서 판 중심을 보는 카메라(광축 −x)
    R_bc = np.column_stack([[0, -1.0, 0], [0, 0, -1.0], [-1.0, 0, 0]])  # 열 = 카메라 x,y,z의 판 좌표
    p = np.array([0.6, 0.0, 0.2])
    T = np.eye(4)
    T[:3, :3] = R_bc.T
    T[:3, 3] = -R_bc.T @ p
    (d / "L").mkdir()
    (d / "L" / "views.json").write_text(json.dumps([{"k": 0, "T_cam_board": T.tolist()}]), encoding="utf-8")
    return d, p


def test_convert(tmp_path):
    d, p = _scan_dir(tmp_path)
    s = scan_to_mcap.convert(d, d / "out" / "scan.mcap")
    assert s["vertices"] == 8 and s["triangles"] == 12 and s["cameras"] == {"L": 1}

    with open(d / "out" / "scan.mcap", "rb") as f:
        msgs = {ch.topic: (sc.name, len(m.data)) for sc, ch, m in make_reader(f).iter_messages()}
    assert set(msgs) == {"/scan/mesh", "/scan/board", "/scan/cameras"}
    assert all(name == "foxglove.SceneUpdate" and n > 0 for name, n in msgs.values())


def test_camera_position(tmp_path):
    d, p = _scan_dir(tmp_path)
    poses = scan_to_mcap.camera_poses(d)
    assert list(poses) == ["L"] and len(poses["L"]) == 1
    pos, tip = poses["L"][0]
    assert np.allclose(pos, p, atol=1e-9)
    assert np.allclose(tip - pos, [-scan_to_mcap.AXIS_LEN, 0, 0], atol=1e-9)
