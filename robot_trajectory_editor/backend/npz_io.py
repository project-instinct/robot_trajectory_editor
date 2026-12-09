import io
from typing import Any

import numpy as np

ROBOT_TRAJECTORY_KEYS = ("framerate", "joint_names", "joint_pos", "base_pos_w", "base_quat_w")
OBJECT_TRAJECTORY_KEYS = ("object_names", "object_pos_w", "object_quat_w")


def _extract_framerate(npz: Any) -> float:
    framerate_arr = npz["framerate"]
    try:
        return float(framerate_arr.item())
    except (ValueError, AttributeError):
        return float(framerate_arr[0])


def _validate_and_extract_object_arrays(
    object_names_arr: np.ndarray,
    object_pos_w_arr: np.ndarray,
    object_quat_w_arr: np.ndarray,
) -> dict[str, Any]:
    if object_names_arr.ndim != 1 or object_names_arr.shape[0] < 1:
        raise ValueError(
            f"'object_names' must be a non-empty 1D array of strings, got shape {object_names_arr.shape}"
        )
    object_names = [str(n) for n in object_names_arr]
    if any(not n.strip() for n in object_names):
        raise ValueError("'object_names' must not contain empty names")
    num_objects = len(object_names)

    pos = np.asarray(object_pos_w_arr, dtype=np.float64)
    if pos.ndim != 3 or pos.shape[0] < 1 or pos.shape[1] != num_objects or pos.shape[2] != 3:
        raise ValueError(
            f"'object_pos_w' must have shape (T, {num_objects}, 3) with T >= 1, got {pos.shape}"
        )
    if not np.all(np.isfinite(pos)):
        raise ValueError("'object_pos_w' contains non-finite values")

    quat = np.asarray(object_quat_w_arr, dtype=np.float64)
    if quat.ndim != 3 or quat.shape != (pos.shape[0], num_objects, 4):
        raise ValueError(
            f"'object_quat_w' must have shape ({pos.shape[0]}, {num_objects}, 4), got {quat.shape}"
        )
    if not np.all(np.isfinite(quat)):
        raise ValueError("'object_quat_w' contains non-finite values")

    # Never scale or modify object_pos_w / object_quat_w; meshes are pre-scaled 1:1 meters.
    return {
        "object_names": object_names,
        "object_pos_w": object_pos_w_arr.astype(np.float32, copy=False).tolist(),
        "object_quat_w": object_quat_w_arr.astype(np.float32, copy=False).tolist(),
    }


def _load_npz(data: bytes) -> Any:
    buf = io.BytesIO(data)
    try:
        # The trajectory format contains only numeric arrays and string names.
        # Disabling pickle prevents crafted uploads from executing code while
        # NumPy materializes object arrays.
        return np.load(buf, allow_pickle=False)
    except Exception as e:
        raise ValueError(f"Not a valid .npz file: {e}")


def parse_npz(data: bytes) -> dict[str, Any]:
    npz = _load_npz(data)

    missing = [k for k in ROBOT_TRAJECTORY_KEYS if k not in npz.files]
    if missing:
        raise ValueError(f"Missing keys in .npz: {missing}. Found keys: {list(npz.files)}")

    present_obj = [k for k in OBJECT_TRAJECTORY_KEYS if k in npz.files]
    if present_obj and len(present_obj) != len(OBJECT_TRAJECTORY_KEYS):
        missing_obj = [k for k in OBJECT_TRAJECTORY_KEYS if k not in npz.files]
        raise ValueError(f"Incomplete embedded object trajectory keys in .npz; missing: {missing_obj}")

    with npz:
        result: dict[str, Any] = {
            "framerate": _extract_framerate(npz),
            "joint_names": [str(n) for n in npz["joint_names"]],
            "joint_pos": npz["joint_pos"].tolist(),
            "base_pos_w": npz["base_pos_w"].tolist(),
            "base_quat_w": npz["base_quat_w"].tolist(),
        }
        if present_obj:
            result.update(
                _validate_and_extract_object_arrays(
                    npz["object_names"],
                    npz["object_pos_w"],
                    npz["object_quat_w"],
                )
            )

    return result


def parse_object_npz(data: bytes) -> dict[str, Any]:
    npz = _load_npz(data)

    required = ("framerate", *OBJECT_TRAJECTORY_KEYS)
    missing = [k for k in required if k not in npz.files]
    if missing:
        raise ValueError(f"Missing object trajectory keys in .npz: {missing}. Found keys: {list(npz.files)}")

    with npz:
        result = {"framerate": _extract_framerate(npz)}
        result.update(
            _validate_and_extract_object_arrays(
                npz["object_names"],
                npz["object_pos_w"],
                npz["object_quat_w"],
            )
        )
    return result


def serialize_npz(payload: dict[str, Any]) -> bytes:
    arrays: dict[str, np.ndarray] = {
        "framerate": np.array(payload["framerate"], dtype=np.float32).reshape(()),
        "joint_names": np.array(payload["joint_names"], dtype=str),
        "joint_pos": np.array(payload["joint_pos"], dtype=np.float32),
        "base_pos_w": np.array(payload["base_pos_w"], dtype=np.float32),
        "base_quat_w": np.array(payload["base_quat_w"], dtype=np.float32),
    }

    present_obj = [k for k in OBJECT_TRAJECTORY_KEYS if payload.get(k) is not None]
    if present_obj:
        if len(present_obj) != len(OBJECT_TRAJECTORY_KEYS):
            missing_obj = [k for k in OBJECT_TRAJECTORY_KEYS if payload.get(k) is None]
            raise ValueError(f"Incomplete object trajectory fields in payload; missing: {missing_obj}")
        object_names = np.array(payload["object_names"], dtype=str)
        object_pos_w = np.array(payload["object_pos_w"], dtype=np.float32)
        object_quat_w = np.array(payload["object_quat_w"], dtype=np.float32)
        _validate_and_extract_object_arrays(object_names, object_pos_w, object_quat_w)
        arrays["object_names"] = object_names
        arrays["object_pos_w"] = object_pos_w
        arrays["object_quat_w"] = object_quat_w

    buf = io.BytesIO()
    np.savez(buf, **arrays)
    return buf.getvalue()
