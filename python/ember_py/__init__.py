"""Zero-dependency Python ctypes + NumPy binding for libember_api (EMBER Exact Mesh Booleans).

Supports persistent warm CUDA GPU + multi-threaded CPU sessions, exact 2-input & multi-input
(2..8 meshes) Booleans, face-attribute propagation, and in-memory lossless ESUP v1 Iterated CSG.
"""

from __future__ import annotations

import ctypes
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple, Union

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None  # type: ignore


OP_MAP: Dict[str, int] = {
    "unite": 0,
    "union": 0,
    "intersect": 1,
    "intersection": 1,
    "subtract": 2,
    "difference": 2,
    "xor": 3,
    "custom": 4,
}


class _EmberRawMesh(ctypes.Structure):
    _fields_ = [
        ("verts", ctypes.POINTER(ctypes.c_double)),
        ("num_verts", ctypes.c_int32),
        ("tris", ctypes.POINTER(ctypes.c_int32)),
        ("num_tris", ctypes.c_int32),
    ]


class _EmberStats(ctypes.Structure):
    _fields_ = [
        ("total_ms", ctypes.c_double),
        ("quantize_ms", ctypes.c_double),
        ("compute_ms", ctypes.c_double),
        ("extract_ms", ctypes.c_double),
        ("gpu_pack_ms", ctypes.c_double),
        ("gpu_h2d_ms", ctypes.c_double),
        ("gpu_kernel_ms", ctypes.c_double),
        ("gpu_d2h_ms", ctypes.c_double),
        ("gpu_unpack_ms", ctypes.c_double),
        ("gpu_fallback_ms", ctypes.c_double),
        ("used_gpu", ctypes.c_int32),
        ("gpu_leaves", ctypes.c_int32),
        ("gpu_fallback_leaves", ctypes.c_int32),
        ("exact_poly_count", ctypes.c_int32),
        ("exact_bound_count", ctypes.c_int32),
    ]


class _EmberMeshResult(ctypes.Structure):
    _fields_ = [
        ("exit_code", ctypes.c_int32),
        ("verts", ctypes.POINTER(ctypes.c_double)),
        ("num_verts", ctypes.c_int32),
        ("tris", ctypes.POINTER(ctypes.c_int32)),
        ("num_tris", ctypes.c_int32),
        ("tri_mesh_ids", ctypes.POINTER(ctypes.c_int32)),
        ("tri_orig_ids", ctypes.POINTER(ctypes.c_int64)),
        ("tri_attr_ids", ctypes.POINTER(ctypes.c_int32)),
        ("tri_flipped", ctypes.POINTER(ctypes.c_uint8)),
        ("exact_esoup", ctypes.POINTER(ctypes.c_uint8)),
        ("exact_esoup_size", ctypes.c_size_t),
        ("stats", _EmberStats),
        ("error_msg", ctypes.c_char * 256),
    ]


@dataclass
class BooleanResult:
    verts: "np.ndarray"
    tris: "np.ndarray"
    mesh_ids: "np.ndarray"
    orig_ids: "np.ndarray"
    attr_ids: "np.ndarray"
    flipped: "np.ndarray"
    esoup: Optional[bytes]
    stats: Dict[str, Union[int, float, bool]]


def _find_library(lib_path: Optional[Union[str, os.PathLike]]) -> str:
    if lib_path is not None:
        return str(lib_path)
    env_path = os.environ.get("EMBER_API_LIB")
    if env_path:
        return env_path
    here = Path(__file__).resolve().parent.parent.parent
    candidates = [
        here / "build-cuda" / "libember_api.so",
        here / "build" / "libember_api.so",
        here / "build-api" / "libember_api.so",
        here / "libember_api.so",
        here / "build" / "libember_api.dylib",
        here / "build" / "Release" / "ember_api.dll",
        here / "build" / "ember_api.dll",
        here / "ember_api.dll",
    ]
    for c in candidates:
        if c.is_file():
            return str(c)
    return "libember_api.so"


def _bind_library(lib: ctypes.CDLL) -> None:
    lib.ember_session_create.argtypes = [ctypes.c_int, ctypes.c_int]
    lib.ember_session_create.restype = ctypes.c_void_p

    lib.ember_session_destroy.argtypes = [ctypes.c_void_p]
    lib.ember_session_destroy.restype = None

    lib.ember_session_has_gpu.argtypes = [ctypes.c_void_p]
    lib.ember_session_has_gpu.restype = ctypes.c_int

    lib.ember_session_gpu_name.argtypes = [ctypes.c_void_p]
    lib.ember_session_gpu_name.restype = ctypes.c_char_p

    lib.ember_session_boolean_mesh.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.POINTER(_EmberRawMesh),
        ctypes.POINTER(_EmberRawMesh),
        ctypes.POINTER(ctypes.c_int32),
        ctypes.POINTER(ctypes.c_int32),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.POINTER(_EmberMeshResult),
    ]
    lib.ember_session_boolean_mesh.restype = ctypes.c_int

    lib.ember_session_boolean_esoup.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_size_t,
        ctypes.POINTER(_EmberRawMesh),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.POINTER(_EmberMeshResult),
    ]
    lib.ember_session_boolean_esoup.restype = ctypes.c_int

    lib.ember_session_multi_boolean.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int,
        ctypes.c_uint64,
        ctypes.c_int,
        ctypes.POINTER(_EmberRawMesh),
        ctypes.POINTER(ctypes.POINTER(ctypes.c_int32)),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.POINTER(_EmberMeshResult),
    ]
    lib.ember_session_multi_boolean.restype = ctypes.c_int

    lib.ember_mesh_result_free.argtypes = [ctypes.POINTER(_EmberMeshResult)]
    lib.ember_mesh_result_free.restype = None


def _as_raw_mesh(verts, tris) -> Tuple[_EmberRawMesh, "np.ndarray", "np.ndarray"]:
    if np is None:
        raise RuntimeError("numpy is required for ember_py array conversion")
    v = np.ascontiguousarray(verts, dtype=np.float64)
    t = np.ascontiguousarray(tris, dtype=np.int32)
    if v.ndim != 2 or v.shape[1] != 3:
        raise ValueError(f"verts must have shape (N, 3), got {v.shape}")
    if t.ndim != 2 or t.shape[1] != 3:
        raise ValueError(f"tris must have shape (M, 3), got {t.shape}")
    if v.shape[0] > 0x7FFFFFFF or t.shape[0] > 0x7FFFFFFF:
        raise ValueError("vertex or triangle count exceeds int32 limit")
    rm = _EmberRawMesh(
        verts=v.ctypes.data_as(ctypes.POINTER(ctypes.c_double)) if v.size else None,
        num_verts=int(v.shape[0]),
        tris=t.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)) if t.size else None,
        num_tris=int(t.shape[0]),
    )
    return rm, v, t


def _unpack_result(lib: ctypes.CDLL, res: _EmberMeshResult) -> BooleanResult:
    try:
        if res.exit_code != 0:
            msg = res.error_msg.decode("utf-8", errors="replace")
            raise RuntimeError(f"ember boolean failed (exit={res.exit_code}): {msg}")
        if np is None:
            raise RuntimeError("numpy is required for ember_py result unpacking")
        nv = int(res.num_verts)
        nt = int(res.num_tris)
        if nv > 0:
            verts = np.ctypeslib.as_array(res.verts, shape=(nv, 3)).copy()
        else:
            verts = np.zeros((0, 3), dtype=np.float64)
        if nt > 0:
            tris = np.ctypeslib.as_array(res.tris, shape=(nt, 3)).copy()
            mesh_ids = np.ctypeslib.as_array(res.tri_mesh_ids, shape=(nt,)).copy()
            orig_ids = np.ctypeslib.as_array(res.tri_orig_ids, shape=(nt,)).copy()
            attr_ids = np.ctypeslib.as_array(res.tri_attr_ids, shape=(nt,)).copy()
            flipped = np.ctypeslib.as_array(res.tri_flipped, shape=(nt,)).copy()
        else:
            tris = np.zeros((0, 3), dtype=np.int32)
            mesh_ids = np.zeros((0,), dtype=np.int32)
            orig_ids = np.zeros((0,), dtype=np.int64)
            attr_ids = np.zeros((0,), dtype=np.int32)
            flipped = np.zeros((0,), dtype=np.uint8)
        esoup: Optional[bytes] = None
        if res.exact_esoup and res.exact_esoup_size > 0:
            esoup = ctypes.string_at(res.exact_esoup, res.exact_esoup_size)
        st = res.stats
        stats: Dict[str, Union[int, float, bool]] = {
            "total_ms": float(st.total_ms),
            "quantize_ms": float(st.quantize_ms),
            "compute_ms": float(st.compute_ms),
            "extract_ms": float(st.extract_ms),
            "gpu_pack_ms": float(st.gpu_pack_ms),
            "gpu_h2d_ms": float(st.gpu_h2d_ms),
            "gpu_kernel_ms": float(st.gpu_kernel_ms),
            "gpu_d2h_ms": float(st.gpu_d2h_ms),
            "gpu_unpack_ms": float(st.gpu_unpack_ms),
            "gpu_fallback_ms": float(st.gpu_fallback_ms),
            "used_gpu": bool(st.used_gpu),
            "gpu_leaves": int(st.gpu_leaves),
            "gpu_fallback_leaves": int(st.gpu_fallback_leaves),
            "exact_poly_count": int(st.exact_poly_count),
            "exact_bound_count": int(st.exact_bound_count),
        }
        return BooleanResult(
            verts=verts,
            tris=tris,
            mesh_ids=mesh_ids,
            orig_ids=orig_ids,
            attr_ids=attr_ids,
            flipped=flipped,
            esoup=esoup,
            stats=stats,
        )
    finally:
        lib.ember_mesh_result_free(ctypes.byref(res))


class Session:
    """Persistent EMBER Boolean session (keeps CUDA context warm across calls)."""

    def __init__(
        self,
        use_gpu: bool = False,
        threads: int = 1,
        lib_path: Optional[Union[str, os.PathLike]] = None,
    ) -> None:
        self._handle = None
        self._lib = ctypes.CDLL(_find_library(lib_path))
        _bind_library(self._lib)
        self._handle = self._lib.ember_session_create(1 if use_gpu else 0, int(threads))
        if not self._handle:
            raise RuntimeError("ember_session_create failed")

    @property
    def has_gpu(self) -> bool:
        return bool(self._handle and self._lib.ember_session_has_gpu(self._handle))

    @property
    def gpu_name(self) -> str:
        if not self._handle:
            return ""
        raw = self._lib.ember_session_gpu_name(self._handle)
        return raw.decode("utf-8", errors="replace") if raw else ""

    def close(self) -> None:
        if self._handle:
            self._lib.ember_session_destroy(self._handle)
            self._handle = None

    def __enter__(self) -> "Session":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()

    def boolean(
        self,
        verts_a,
        tris_a,
        verts_b,
        tris_b,
        op: Union[str, int] = "unite",
        attrs_a=None,
        attrs_b=None,
        nsi: bool = False,
        nnc: bool = False,
        leaf_threshold: int = 25,
        max_depth: int = 20,
        want_esoup: bool = False,
        auto_leaf_threshold: bool = False,
    ) -> BooleanResult:
        if not self._handle:
            raise RuntimeError("Session is closed")
        op_id = OP_MAP[op.lower()] if isinstance(op, str) else int(op)
        rm_a, _va, _ta = _as_raw_mesh(verts_a, tris_a)
        rm_b, _vb, _tb = _as_raw_mesh(verts_b, tris_b)
        aa_ptr = None
        ab_ptr = None
        _aa = None
        _ab = None
        if attrs_a is not None:
            _aa = np.ascontiguousarray(attrs_a, dtype=np.int32)
            if _aa.ndim != 1 or _aa.shape[0] != rm_a.num_tris:
                raise ValueError(f"attrs_a must have shape ({rm_a.num_tris},), got {_aa.shape}")
            aa_ptr = _aa.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)) if _aa.size else None
        if attrs_b is not None:
            _ab = np.ascontiguousarray(attrs_b, dtype=np.int32)
            if _ab.ndim != 1 or _ab.shape[0] != rm_b.num_tris:
                raise ValueError(f"attrs_b must have shape ({rm_b.num_tris},), got {_ab.shape}")
            ab_ptr = _ab.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)) if _ab.size else None
        res = _EmberMeshResult()
        self._lib.ember_session_boolean_mesh(
            self._handle,
            op_id,
            ctypes.byref(rm_a),
            ctypes.byref(rm_b),
            aa_ptr,
            ab_ptr,
            1 if nsi else 0,
            1 if nnc else 0,
            -1 if auto_leaf_threshold else int(leaf_threshold),
            int(max_depth),
            1 if want_esoup else 0,
            ctypes.byref(res),
        )
        return _unpack_result(self._lib, res)

    def boolean_esoup(
        self,
        esoup_a: bytes,
        verts_b,
        tris_b,
        op: Union[str, int] = "subtract",
        nsi: bool = False,
        nnc: bool = False,
        leaf_threshold: int = 25,
        max_depth: int = 20,
        want_esoup: bool = True,
        auto_leaf_threshold: bool = False,
    ) -> BooleanResult:
        if not self._handle:
            raise RuntimeError("Session is closed")
        op_id = OP_MAP[op.lower()] if isinstance(op, str) else int(op)
        rm_b, _vb, _tb = _as_raw_mesh(verts_b, tris_b)
        buf = (ctypes.c_uint8 * len(esoup_a)).from_buffer_copy(esoup_a)
        res = _EmberMeshResult()
        self._lib.ember_session_boolean_esoup(
            self._handle,
            op_id,
            buf,
            len(esoup_a),
            ctypes.byref(rm_b),
            1 if nsi else 0,
            1 if nnc else 0,
            -1 if auto_leaf_threshold else int(leaf_threshold),
            int(max_depth),
            1 if want_esoup else 0,
            ctypes.byref(res),
        )
        return _unpack_result(self._lib, res)

    def multi_boolean(
        self,
        meshes: Sequence[Tuple],
        op: Union[str, int] = "unite",
        custom_mask: int = 0,
        face_attrs: Optional[Sequence] = None,
        leaf_threshold: int = 25,
        max_depth: int = 20,
        want_esoup: bool = False,
        auto_leaf_threshold: bool = False,
    ) -> BooleanResult:
        if not self._handle:
            raise RuntimeError("Session is closed")
        op_id = OP_MAP[op.lower()] if isinstance(op, str) else int(op)
        n = len(meshes)
        arr_type = _EmberRawMesh * n
        raw_arr = arr_type()
        keep_refs: List = []
        for i, (vs, ts) in enumerate(meshes):
            rm, v_ref, t_ref = _as_raw_mesh(vs, ts)
            raw_arr[i] = rm
            keep_refs.append((v_ref, t_ref))
        attr_ptrs = None
        if face_attrs is not None:
            ptrs_type = ctypes.POINTER(ctypes.c_int32) * n
            attr_ptrs = ptrs_type()
            for i in range(n):
                if i < len(face_attrs) and face_attrs[i] is not None:
                    a = np.ascontiguousarray(face_attrs[i], dtype=np.int32)
                    if a.ndim != 1 or a.shape[0] != raw_arr[i].num_tris:
                        raise ValueError(
                            f"face_attrs[{i}] must have shape ({raw_arr[i].num_tris},), got {a.shape}"
                        )
                    keep_refs.append(a)
                    attr_ptrs[i] = a.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)) if a.size else None
                else:
                    attr_ptrs[i] = None
        res = _EmberMeshResult()
        self._lib.ember_session_multi_boolean(
            self._handle,
            op_id,
            ctypes.c_uint64(custom_mask),
            n,
            raw_arr,
            attr_ptrs,
            -1 if auto_leaf_threshold else int(leaf_threshold),
            int(max_depth),
            1 if want_esoup else 0,
            ctypes.byref(res),
        )
        return _unpack_result(self._lib, res)
