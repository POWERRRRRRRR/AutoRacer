"""Offline fixed-geometry TM99 view synthesis. Diagnostic outputs never enter the driver."""
import ctypes as ct
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import json

import numpy as np

from autoracer.common import Invalid, file_hash, require


def build(work):
    """Compile only repository sources. CUDA is optional for the ordinary camera task."""
    nvcc = shutil.which("nvcc") or "/usr/local/cuda/bin/nvcc"
    require(Path(nvcc).is_file(), "高斯渲染需要 CUDA 和 nvcc")
    with tempfile.TemporaryDirectory(prefix="splat-build-", dir=work) as tmp:
        files = [Path(__file__).with_name(name) for name in ("pix_splat.cu", "pix_texture.cu")]
        so = Path(tmp)/"scene.so"
        try:
            subprocess.run([nvcc, "-arch=native", "-O3", "-std=c++17", "-Xcompiler=-fPIC",
                            "-shared", *files, "-o", so], check=True,
                           env=dict(os.environ, TMPDIR=tmp, CUDA_CACHE_PATH=tmp))
            return ct.CDLL(str(so.resolve()))
        except (OSError, subprocess.CalledProcessError) as exc:
            raise Invalid("无法构建高斯渲染器，请核对 CUDA、GPU 和 C++17 编译器") from exc


def byte(x):
    return np.clip(x + .5, 0, 255).astype(np.uint8)


def background(color, valid):
    """Multiscale interpolation for the display layer only."""
    import cv2

    alpha = valid.astype(np.float32)
    stack = []
    premul = color.astype(np.float32)*alpha[:, :, None]
    while min(alpha.shape) > 3:
        stack.append((alpha, premul))
        alpha = cv2.pyrDown(alpha)
        premul = cv2.pyrDown(premul)
    out = premul / np.maximum(.001, alpha)[:, :, None]
    for alpha, premul in stack[::-1]:
        out = cv2.pyrUp(out, dstsize=(alpha.shape[1], alpha.shape[0]))
        out = premul + out*(1-alpha[:, :, None])
    return out


class Appearance:
    """Per-map model. Separate measured projections from learned and unobserved regions."""

    def __init__(self, scene, path, work):
        root = Path(path)
        self.scene = scene
        require((root/"scene.json").is_file(), "缺少外观模型 scene.json")
        meta = json.loads((root/"scene.json").read_text())
        require(meta["schema"] == 1 and meta["atlas_sha256"] == file_hash(scene.root/"atlas.npz"),
                "外观模型与相机图集不匹配")
        self.xyz = np.load(root/"patches.npy", mmap_mode="r")
        self.light = np.load(root/"colors.npy", mmap_mode="r")
        self.road = np.load(root/"ribbon.npy", mmap_mode="r")
        self.display = np.load(root/"display.npy", mmap_mode="r")
        require(self.display.shape == self.road.shape[:2]+(3,) and self.display.dtype == np.uint8,
                "外观预览纹理尺寸无效")
        n = meta["count"]
        for a, size, dtype in ((self.xyz, (n, 12), np.float32), (self.light, (n, 5), np.float32),
                               (self.road, ((len(scene.s)-1)*10, 384, 4), np.uint8)):
            require(a.shape == size and a.dtype == dtype and a.flags.c_contiguous,
                    "高斯模型或路面纹理尺寸无效")
        self.s = np.ascontiguousarray(self.xyz[:, 9], dtype=np.float64)
        require(n > 0 and np.isfinite(self.s).all() and np.all(np.diff(self.s) >= 0), "高斯索引无效")
        self._bind(build(work))

    def _bind(self, lib):
        i, p = ct.c_int, ct.c_void_p
        self.draw = lib.draw
        self.draw.argtypes = [i, p, p, p, i, i, p, ct.c_float]
        self.texture = lib.texture
        self.texture.argtypes = [i, i, p, i, p, p, p, p]
        self.coords = self.scene.library.coordinates
        self.coords.argtypes = [i, i, p, p, i, p, p]
        self.coords.restype = None
        self.elevated = self.scene.library.elevated
        self.elevated.argtypes = [i, i, p, p, i, p]
        self.elevated.restype = None

    def _ribbon(self, target, w, h, idx, anchors):
        import cv2

        begin, end = max(0, idx-236), min(len(self.scene.road), idx+237)
        road = np.ascontiguousarray(self.scene.road[begin:end], dtype=np.float32)
        z = np.empty((h, w), np.float32)
        coord = np.empty((h, w, 2), np.float32)
        self.coords(w, h, target.ctypes.data, road.ctypes.data, len(road), z.ctypes.data, coord.ctypes.data)
        coord *= np.array([self.road.shape[1]-1, 10], np.float32)
        tile = cv2.remap(self.road[begin*10:end*10], coord, None, cv2.INTER_LINEAR)
        surf = np.empty_like(z)
        self.elevated(w, h, target.ctypes.data, anchors.ctypes.data, len(anchors), surf.ctypes.data)
        on = (z < 50) & (surf > z - np.maximum(.45, .055*z))
        preview = cv2.remap(self.display[begin*10:end*10], coord, None, cv2.INTER_LINEAR)
        return tile[:, :, :3], on & (tile[:, :, 3] > 0), on, preview

    def layers(self, pos, rotation, width=512, height=288, fov=90.):
        """Centered pinhole. Return a Gaussian rendering, a texture projection and a display frame."""
        import cv2

        w, h = width, height
        pos, rot = np.asarray(pos, float), np.asarray(rotation, float)
        require(type(w) is int and type(h) is int and 32 <= w <= 1280 and 32 <= h <= 720
                and 30 <= fov <= 115 and pos.shape == (3,) and np.isfinite(pos).all()
                and rot.shape == (3, 3) and np.allclose(rot.T @ rot, np.eye(3), atol=1e-5)
                and np.linalg.det(rot) > 0, "无效的虚拟相机")
        distance, idx = self.scene.route.query(pos)
        require(distance < 15, "超出视觉场景")
        target = np.r_[pos, rot.T.ravel(), w/(2*np.tan(np.deg2rad(fov/2))),
                       (w-1)/2, (h-1)/2, 0., 0.].astype(np.float32)
        center = self.scene.s[idx]
        lo, hi = np.searchsorted(self.s, [center-70, center+70])
        anchors = self.xyz[lo:hi]
        light = self.light[lo:hi]
        require(0 < len(anchors) <= 2000000, "高斯块尺寸无效")
        gs = np.empty((h, w, 6), np.float32)
        rc = self.draw(len(anchors), anchors.ctypes.data, light.ctypes.data, target.ctypes.data,
                       w, h, gs.ctypes.data, 1.)
        require(rc == 0, f"CUDA 高斯投影失败 {rc}")
        road, use, on, painted = self._ribbon(target, w, h, idx, anchors)
        # Use a bounded number of actual nearby camera frames for view-dependent detail.
        d, ix = self.scene.index.query(pos, k=min(24, len(self.scene.poses)))
        ix = np.atleast_1d(ix)[np.atleast_1d(d) < 14]
        require(len(ix) > 0, "附近没有相机观测")
        photos = np.stack([self.scene.images[group][j] for group, j in self.scene.ids[ix, :2]])
        cameras = np.ascontiguousarray(self.scene.poses[ix], dtype=np.float32)
        shading = np.empty((h, w, 4), np.uint8)
        rc = self.texture(w, h, target.ctypes.data, len(cameras), cameras.ctypes.data,
                          photos.ctypes.data, gs.ctypes.data, shading.ctypes.data)
        require(rc == 0, f"CUDA 多视角投影失败 {rc}")
        opacity = gs[:, :, 3]
        covered = opacity >= .80
        gaussian = byte(gs[:, :, :3]*255)
        gaussian[~covered] = 0
        # Sky and unresolved far layers have no metric support even if they look plausible.
        rgb = shading[:, :, :3].copy()
        rgb[use] = road[use]
        known = use | covered
        valid = on | (shading[:, :, 3] > 0)
        upper = np.arange(h)[:, None] < .38*h
        ceiling = np.mean((opacity[:h//5] > .6) & (gs[:h//5, :, 4] < 16)) > .45
        frame = rgb.copy()
        frame[on] = painted[on]
        if not ceiling:
            sky = upper & ~valid
            frame[sky] = (242, 246, 250)
            valid |= sky
        preview = background(frame, valid)
        bg = cv2.GaussianBlur(preview, (0, 0), max(w/180., 1.))
        fade = np.where(on, 0, np.clip((.98-opacity)*1.5, 0, 1))
        preview = byte(preview + (bg-preview)*fade[:, :, None])
        rgb[~known] = 0
        return dict(gaussian=gaussian, gs_mask=covered, projection=rgb, supported=known,
                    preview=preview, road=road, road_mask=use)


def supplement(rgb, origin, layers):
    """Never replace a directly observed pixel with a model prediction or preview."""
    seen = origin > 0
    ribbon = layers["road_mask"] & ~seen
    learned = layers["gs_mask"] & ~(seen | ribbon)
    labels = np.zeros(origin.shape, np.uint8)
    labels[seen] = 1
    labels[ribbon] = 2
    labels[learned] = 3
    output = np.zeros_like(rgb)
    output[seen] = rgb[seen]
    output[ribbon] = layers["road"][ribbon]
    output[learned] = layers["projection"][learned]
    return output, labels
