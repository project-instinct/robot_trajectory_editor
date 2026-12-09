import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from app import _safe_upload_relative_path, app


def test_config_returns_default_steps():
    client = app.test_client()
    resp = client.get("/api/config")
    assert resp.status_code == 200
    data = resp.get_json()
    assert data["nudge_step"] == 0.01
    assert data["frame_step"] == 1


def test_urdf_path_cannot_escape_robot_directory(tmp_path):
    import app as app_module

    urdf_dir = tmp_path / "robot"
    urdf_dir.mkdir()
    (tmp_path / "outside.urdf").write_text("outside")
    app_module.ROBOT_URDF_PATH = str(urdf_dir / "inside.urdf")
    (urdf_dir / "inside.urdf").write_text("inside")

    client = app.test_client()
    assert client.get("/api/robot/urdf?path=../outside.urdf").status_code == 404
    assert client.get("/api/robot/urdf?path=inside.urdf").status_code == 200


def test_upload_rejects_path_traversal():
    assert _safe_upload_relative_path("meshes/foot.stl") == os.path.join("meshes", "foot.stl")
    for filename in ("../outside", "/tmp/outside", "..\\outside"):
        try:
            _safe_upload_relative_path(filename)
        except ValueError:
            pass
        else:
            raise AssertionError(f"unsafe filename accepted: {filename}")


def test_trajectory_optimize_requires_loaded_robot(monkeypatch):
    import app as app_module
    monkeypatch.setattr(app_module, 'ROBOT_URDF_PATH', None)
    monkeypatch.setattr(app_module, 'UPLOADED_ROBOT_DIR', None)
    response = app.test_client().post('/api/trajectory/optimize', json={'trajectory': {}})
    assert response.status_code == 400
    assert 'URDF' in response.get_json()['error']


def test_trajectory_optimize_rejects_invalid_friction(tmp_path, monkeypatch):
    import app as app_module
    path = tmp_path / 'robot.urdf'
    path.write_text('model')
    monkeypatch.setattr(app_module, 'ROBOT_URDF_PATH', str(path))
    for value in [-.1, None, True, '0.7']:
        response = app.test_client().post('/api/trajectory/optimize', json={'trajectory': {}, 'friction': value})
        assert response.status_code == 422
        assert 'friction' in response.get_json()['error']


def test_trajectory_optimize_uses_requested_model_and_propagates_failure(tmp_path, monkeypatch):
    import app as app_module
    from trajectory_optimize import TrajectoryOptimizeError
    first, selected = tmp_path / 'first.urdf', tmp_path / 'selected.urdf'
    first.write_text('first')
    selected.write_text('selected')
    monkeypatch.setattr(app_module, 'ROBOT_URDF_PATH', str(first))
    def fail(trajectory, keyframes, path, terrain, resolver, friction, max_effort_scale=1.0, **options):
        assert friction == .7
        assert max_effort_scale == 1.0
        assert options == {'smoothing_hz': 4, 'glitch_speed_scale': 0}
        assert path == str(selected)
        assert keyframes == [0, 2]
        assert terrain == 'edited mesh'
        raise TrajectoryOptimizeError('Fixed keyframe 2 penetrates terrain by 0.01 m.')
    monkeypatch.setattr(app_module, 'optimize_trajectory', fail)
    response = app.test_client().post('/api/trajectory/optimize', json={
        'trajectory': {}, 'keyframes': [0, 2], 'urdf_path': 'selected.urdf', 'terrain_obj': 'edited mesh',
        'smoothing_hz': 4, 'glitch_speed_scale': 0,
    })
    assert response.status_code == 422
    assert '0.01 m' in response.get_json()['error']
    assert 'trajectory' not in response.get_json()
    response = app.test_client().post('/api/trajectory/optimize', json={'urdf_path': '../outside.urdf'})
    assert response.status_code == 400


def test_trajectory_optimize_runs_one_request_at_a_time(tmp_path, monkeypatch):
    import threading
    import time
    import app as app_module
    path = tmp_path / 'robot.urdf'
    path.write_text('model')
    monkeypatch.setattr(app_module, 'ROBOT_URDF_PATH', str(path))
    running, overlap = [0], [False]

    def solve(*args, **kwargs):
        running[0] += 1
        overlap[0] |= running[0] > 1
        time.sleep(.05)
        running[0] -= 1
        return {'success': True}
    monkeypatch.setattr(app_module, 'optimize_trajectory', solve)

    def post():
        assert app.test_client().post('/api/trajectory/optimize', json={'trajectory': {}}).status_code == 200
    threads = [threading.Thread(target=post) for _ in range(3)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert not overlap[0]


def test_resolve_package_uri_and_urdf_path(tmp_path, monkeypatch):
    import importlib
    import app as app_module

    pkg_root = tmp_path / "fake_robot_pkg"
    (pkg_root / "urdf").mkdir(parents=True)
    (pkg_root / "meshes").mkdir(parents=True)
    (pkg_root / "__init__.py").write_text("")
    urdf_file = pkg_root / "urdf" / "robot.urdf"
    urdf_file.write_text("<robot name='fake'/>")
    mesh_file = pkg_root / "meshes" / "link.stl"
    mesh_file.write_text("solid")
    (tmp_path / "outside.urdf").write_text("outside")

    monkeypatch.syspath_prepend(str(tmp_path))
    importlib.invalidate_caches()

    assert app_module.resolve_urdf_path("package://fake_robot_pkg/urdf/robot.urdf") == str(urdf_file)
    assert app_module.resolve_mesh_path("package://fake_robot_pkg/meshes/link.stl") == str(mesh_file)

    for bad in (
        "package://fake_robot_pkg/../outside.urdf",
        "package://nonexistent_pkg_xyz/urdf/robot.urdf",
        "package://fake_robot_pkg/urdf/missing.urdf",
    ):
        try:
            app_module.resolve_urdf_path(bad)
        except FileNotFoundError:
            pass
        else:
            raise AssertionError(f"Expected FileNotFoundError for {bad}")

    try:
        app_module.resolve_urdf_path("package://onlypkg")
    except ValueError:
        pass
    else:
        raise AssertionError("Expected ValueError for malformed package:// URI")


def test_frontend_static_serving(tmp_path, monkeypatch):
    import app as app_module

    dist_dir = tmp_path / "dist"
    (dist_dir / "assets").mkdir(parents=True)
    (dist_dir / "index.html").write_text("<html><body>Editor</body></html>")
    (dist_dir / "assets" / "main.js").write_text("console.log('ok');")

    monkeypatch.setattr(app_module, "FRONTEND_DIST_DIR", str(dist_dir))
    client = app.test_client()

    resp = client.get("/")
    assert resp.status_code == 200
    assert b"Editor" in resp.data

    asset = client.get("/assets/main.js")
    assert asset.status_code == 200
    assert b"console.log" in asset.data

    missing_api = client.get("/api/robot/nonexistent")
    assert missing_api.status_code == 404


def test_launch_cli_parses_both_urdf_flag_aliases():
    repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    if repo_root not in sys.path:
        sys.path.insert(0, repo_root)
    from robot_trajectory_editor.launch import build_parser

    parser = build_parser()
    a = parser.parse_args(["--robot-urdf", "/tmp/a.urdf", "--port", "5050", "--dev"])
    assert a.robot_urdf_path == "/tmp/a.urdf"
    assert a.port == 5050
    assert a.dev is True

    b = parser.parse_args(["--robot_urdf_path", "package://robot_description/urdf/robot.urdf"])
    assert b.robot_urdf_path == "package://robot_description/urdf/robot.urdf"
    assert b.dev is False
    assert b.file_explorer_side == "client"

    c = parser.parse_args(["--file-explorer-side", "server"])
    assert c.file_explorer_side == "server"


def test_server_file_explorer_disabled_by_default(monkeypatch):
    import app as app_module

    monkeypatch.setattr(app_module, "FILE_EXPLORER_SIDE", "client")
    client = app.test_client()
    assert client.get("/api/config").get_json()["file_explorer_side"] == "client"
    assert client.get("/api/fs/list").status_code == 403
    assert client.post("/api/fs/trajectory/load", json={"paths": []}).status_code == 403


def test_server_file_explorer_list_load_save_and_robot(tmp_path, monkeypatch):
    import app as app_module
    from npz_io import serialize_npz

    monkeypatch.setattr(app_module, "FILE_EXPLORER_SIDE", "server")
    client = app.test_client()
    assert client.get("/api/config").get_json()["file_explorer_side"] == "server"

    subdir = tmp_path / "motions"
    subdir.mkdir()
    sample = {
        "framerate": 30.0,
        "joint_names": ["j1"],
        "joint_pos": [[0.1], [0.2]],
        "base_pos_w": [[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]],
        "base_quat_w": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
    }
    npz_file = subdir / "walk.npz"
    npz_file.write_bytes(serialize_npz(sample))
    (subdir / "notes.txt").write_text("ignore")
    terrain_file = tmp_path / "ground.obj"
    terrain_file.write_text("v 0 0 0\n")
    urdf_file = tmp_path / "bot.urdf"
    urdf_file.write_text("<robot name='bot'/>")

    # Directory listing with extension filter
    res = client.get(f"/api/fs/list?path={subdir}&ext=.npz")
    assert res.status_code == 200
    body = res.get_json()
    names = [e["name"] for e in body["entries"]]
    assert names == ["walk.npz"]
    assert "file" not in body

    # Direct file path returns parent directory listing plus resolved file
    file_res = client.get(f"/api/fs/list?path={npz_file}&ext=.npz")
    assert file_res.status_code == 200
    file_body = file_res.get_json()
    assert file_body["file"] == str(npz_file)
    assert file_body["path"] == str(subdir)
    assert [e["name"] for e in file_body["entries"]] == ["walk.npz"]

    # Direct file path with mismatched extension is rejected
    bad_ext = client.get(f"/api/fs/list?path={subdir / 'notes.txt'}&ext=.npz")
    assert bad_ext.status_code == 400
    assert "Unsupported file type" in bad_ext.get_json()["error"]

    # Nonexistent path is rejected
    missing = client.get(f"/api/fs/list?path={subdir / 'missing.npz'}&ext=.npz")
    assert missing.status_code == 400
    assert "Path not found" in missing.get_json()["error"]

    # Load by file path and by folder
    loaded = client.post("/api/fs/trajectory/load", json={"paths": [str(npz_file)]})
    assert loaded.status_code == 200
    assert len(loaded.get_json()["trajectories"]) == 1
    assert loaded.get_json()["trajectories"][0]["name"] == "walk.npz"

    loaded_dir = client.post("/api/fs/trajectory/load", json={"directory": str(tmp_path)})
    assert loaded_dir.status_code == 200
    assert len(loaded_dir.get_json()["trajectories"]) == 1

    # Save trajectory on server
    saved_path = tmp_path / "out" / "saved.npz"
    save_res = client.post("/api/fs/trajectory/save", json={"path": str(saved_path), "trajectory": sample})
    assert save_res.status_code == 200
    assert saved_path.is_file()

    # Load and save terrain on server
    t_res = client.get(f"/api/fs/terrain?path={terrain_file}")
    assert t_res.status_code == 200
    assert b"v 0 0 0" in t_res.data

    t_out = tmp_path / "edited.obj"
    ts_res = client.post("/api/fs/terrain/save", json={"path": str(t_out), "content": "v 1 2 3\n"})
    assert ts_res.status_code == 200
    assert t_out.read_text() == "v 1 2 3\n"

    # Select URDF on server
    u_res = client.post("/api/fs/robot/select", json={"path": str(urdf_file)})
    assert u_res.status_code == 200
    assert app_module.ROBOT_URDF_PATH == str(urdf_file)

    # Parse standalone object .npz via client endpoint (no object_scale)
    import io
    import numpy as np

    obj_buf = io.BytesIO()
    np.savez(
        obj_buf,
        framerate=np.array(30.0, dtype=np.float32),
        object_names=np.array(["crate", "stool"]),
        object_pos_w=np.array(
            [[[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]],
            dtype=np.float32,
        ),
        object_quat_w=np.array(
            [[[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]],
            dtype=np.float32,
        ),
    )
    obj_npz_bytes = obj_buf.getvalue()
    parse_res = client.post(
        "/api/object/parse",
        data={"file": (io.BytesIO(obj_npz_bytes), "scene_objects.npz")},
        content_type="multipart/form-data",
    )
    assert parse_res.status_code == 200
    parse_body = parse_res.get_json()
    assert parse_body["object_names"] == ["crate", "stool"]
    assert "object_scale" not in parse_body
    assert parse_body["object_pos_w"] == [[[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]]

    # Load unified .npz object trajectory via shared object_meshes/ + per-clip relative symlinks
    mesh_dir = tmp_path / "object_meshes"
    mesh_dir.mkdir()
    obj_mesh = mesh_dir / "crate.obj"
    obj_mesh.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    stool_mesh = mesh_dir / "stool.stl"
    stool_mesh.write_text("solid stool\nendsolid stool\n")

    clip_dir = tmp_path / "clip_01"
    clip_dir.mkdir()
    os.symlink(os.path.relpath(obj_mesh, clip_dir), clip_dir / "crate.obj")
    os.symlink(os.path.relpath(stool_mesh, clip_dir), clip_dir / "stool.stl")
    obj_npz = clip_dir / "scene_objects.npz"
    obj_npz.write_bytes(obj_npz_bytes)

    # Omitting mesh_dir resolves relative symlinks from the trajectory file's own directory
    o_res = client.post(
        "/api/fs/object/load",
        json={"trajectory_path": str(obj_npz)},
    )
    assert o_res.status_code == 200
    o_body = o_res.get_json()
    assert o_body["trajectory_name"] == "scene_objects.npz"
    assert o_body["trajectory"]["object_names"] == ["crate", "stool"]
    assert [m["mesh_name"] for m in o_body["meshes"]] == ["crate.obj", "stool.stl"]

    # Fetch resolved object mesh bytes through the relative symlink via /api/fs/object/mesh
    mesh_fetch = client.get(f"/api/fs/object/mesh?path={o_body['meshes'][0]['mesh_path']}")
    assert mesh_fetch.status_code == 200
    assert b"v 0 0 0" in mesh_fetch.data

    # Resolve embedded object_names directly with mesh_dir + explicit override
    alt_stool = tmp_path / "custom_stool.glb"
    alt_stool.write_bytes(b"glTF")
    emb_res = client.post(
        "/api/fs/object/load",
        json={
            "object_names": ["crate", "stool"],
            "mesh_dir": str(mesh_dir),
            "mesh_paths": {"stool": str(alt_stool)},
        },
    )
    assert emb_res.status_code == 200
    assert [m["mesh_name"] for m in emb_res.get_json()["meshes"]] == ["crate.obj", "custom_stool.glb"]

    # Missing object mesh returns 404
    o_missing = client.post(
        "/api/fs/object/load",
        json={"object_names": ["nonexistent_obj"], "mesh_dir": str(mesh_dir)},
    )
    assert o_missing.status_code == 404
