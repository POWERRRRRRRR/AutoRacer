"""TM99 visual sensor. World poses stay in the simulator. RGB has no pose overlay."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import ctypes as ct
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
from scipy.spatial import cKDTree

from autoracer.common import Invalid, require


def unit(x):
    norm = np.linalg.norm(x)
    if not np.isfinite(norm) or norm < 1.e-9:
        raise ValueError("degenerate route frame")
    return x / norm


def renderer(build_dir):
    # Compile our own renderer only. Asset directories contain no executable input.
    build_dir = Path(build_dir)
    build_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="camera-build-", dir=build_dir) as tmp:
        so = Path(tmp) / "render.so"
        cpp = Path(__file__).resolve().with_suffix(".cpp")
        try:
            subprocess.run(["c++", "-std=c++17", "-O3", "-fPIC", "-shared", str(cpp), "-o", str(so)],
                           check=True, env=dict(os.environ, TMPDIR=tmp))
        except (OSError, subprocess.CalledProcessError) as exc:
            raise Invalid("camera 需要可用的 C++17 编译器") from exc
        library = ct.CDLL(str(so.resolve()))
        render = library.render
    i, p = ct.c_int, ct.c_void_p
    render.restype = None
    render.argtypes = [i, i, p, p, i, p, i, p, i, p, p, p, p, p]
    return library


class VisualMap:
    """Static multi-view imagery, ENU road ribbon and lidar surfels."""

    def __init__(self, root, *, build_dir=None):
        root = Path(root)
        self.root = root
        with np.load(root / "atlas.npz") as a:
            self.poses = a["poses"]
            self.ids = a["row"]
            names = [f"{t}-{i}-rgb.npy" for t in ("uphill", "downhill") for i in (1, 2)]
            if a["names"].tolist() != names:
                raise ValueError("unexpected camera groups")
            self.images = [np.load(root / file, mmap_mode="r") for file in names]
            self.road = a["road"]
            self.axis = a["axis"]
            self.s = a["s"]
        self.points = np.load(root / "sorted.npy", mmap_mode="r")
        with np.load(root / "cells.npz") as cells:
            start, labels = cells["start"], cells["label"]
        if (self.ids.ndim != 2 or self.ids.shape[1] != 6 or not len(self.ids)
                or self.ids.dtype != np.int64 or self.poses.shape != (len(self.ids), 17)
                or not np.isfinite(self.poses).all() or np.any(self.poses[:, 12] <= 0)
                or self.points.dtype != np.float32 or self.points.shape[1:] != (4,)
                or self.axis.shape != (self.s.size, 3) or self.s.ndim != 1 or self.s.size < 2
                or not np.isfinite(self.s).all() or np.any(np.diff(self.s) <= 0)
                or self.road.shape != (len(self.axis), 2, 3) or not np.isfinite(self.road).all()
                or any(im.shape[1:] != (384, 512, 3) or im.dtype != np.uint8
                       or not im.flags.c_contiguous for im in self.images)
                or labels.ndim != 1 or start.shape != (len(labels)+1,) or start[0] != 0
                or start[-1] != len(self.points) or np.any(np.diff(start) <= 0)
                or np.any(np.diff(labels) <= 0)):
            raise ValueError("incompatible visual resource")
        groups, indices = self.ids[:, :2].T
        if (np.any(groups < 0) or np.any(groups >= len(names)) or np.any(indices < 0)
                or np.any(indices >= np.array([len(im) for im in self.images])[groups])):
            raise ValueError("invalid source frame reference")
        self.cells = {int(k): (int(a), int(b)) for k, a, b in zip(labels, start, start[1:])}
        self.index = cKDTree(self.poses[:, :3])
        self.route = cKDTree(self.axis)
        self.library = renderer(build_dir or Path(__file__).resolve().parents[2] / "dist/tm99/pix")
        self.render = self.library.render

    def course(self, s, lateral=0., height=1.5, yaw=0., pitch=6.):
        """Diagnostic pose on downhill axis. Angles in degrees, positive yaw left, pitch down."""
        if not np.isfinite([s, lateral, height, yaw, pitch]).all() or not self.s[0] <= s <= self.s[-1]:
            raise ValueError("outside reconstructed route")
        i = np.searchsorted(self.s, s).clip(1, len(self.s)-1)
        a = (s-self.s[i-1])/(self.s[i]-self.s[i-1])
        center = self.axis[i-1]*(1-a)+self.axis[i]*a
        front = unit(self.axis[min(i+6, len(self.axis)-1)]-self.axis[max(0, i-6)])
        normal = unit(np.cross(front, self.road[i, 0]-self.road[i, 1]))
        left = np.cross(normal, front)
        heading, tilt = np.deg2rad([yaw, pitch])
        front = front*np.cos(heading)+left*np.sin(heading)
        right = np.cross(front, normal)
        front = front*np.cos(tilt)-normal*np.sin(tilt)
        return center+normal*height+left*lateral, np.stack((right, np.cross(front, right), front), axis=1)

    def nearby(self, pos, distance=36.):
        lo = np.floor((pos-distance)/12).astype(int)
        hi = np.floor((pos+distance)/12).astype(int)
        spans = []
        for x in range(lo[0], hi[0]+1):
            for y in range(lo[1], hi[1]+1):
                k = (x+200)*1000000+(y+400)*1000+50
                for z in range(lo[2], hi[2]+1):
                    interval = self.cells.get(k+z)
                    if interval:
                        spans.append(self.points[slice(*interval)])
        if not spans:
            raise ValueError("no map geometry near camera")
        points = np.ascontiguousarray(np.concatenate(spans))
        if not np.isfinite(points[:, :3]).all():
            raise ValueError("invalid visual map geometry")
        return points

    def capture(self, center, rotation, width=512, height=288, fov=90., limit=18, exclude=(),
                *, far_layer=None, principal=None):
        """Rectified pinhole at camera center. Rotation columns are right, down, forward in ENU."""
        if not all(type(v) is int for v in (width, height, limit)):
            raise ValueError("camera dimensions and view count must be integers")
        if far_layer is not None:
            if (far_layer.shape != (height, width, 3) or far_layer.dtype != np.uint8
                    or not far_layer.flags.c_contiguous or not far_layer.flags.writeable):
                raise ValueError("invalid preview layer")
            far_layer.fill(0)
        center, rot = np.asarray(center, float), np.asarray(rotation, float)
        if (center.shape != (3,) or not np.isfinite(center).all() or rot.shape != (3, 3)
                or not np.allclose(rot.T @ rot, np.eye(3), atol=1.e-5)
                or np.linalg.det(rot) < 0 or not 20 <= fov <= 130
                or not 1 <= limit <= 48 or not 16 <= width <= 4096 or not 16 <= height <= 2160):
            raise ValueError("invalid virtual camera")
        f = width/(2*np.tan(np.deg2rad(fov/2)))
        if principal is None:
            principal = ((width-1)/2, (height-1)/2)
        cx, cy = principal
        if not (0 <= cx < width and 0 <= cy < height):
            raise ValueError("invalid camera principal point")
        distance, j = self.route.query(center)
        if distance > 50:
            raise ValueError("outside visual map")
        target = np.r_[center, rot.T.ravel(), f, cx, cy, 0., 0.].astype(np.float32)
        near = self.nearby(center)
        road = self.road[max(0, j-210):j+211].astype('f', order='C')
        choices = np.array(self.index.query_ball_point(center+rot[:, 2]*4, 19), int)
        choices = choices[~np.isin(choices, exclude)]
        if len(choices):
            # Rank by coverage of a sparse target frustum at several depths.
            dx, dy = np.meshgrid(np.linspace(-.47, .47, 7)*width/f, np.linspace(-.38, .43, 4)*height/f)
            dx += ((width-1)/2-cx)/f
            dy += ((height-1)/2-cy)/f
            rays = np.c_[dx.ravel(), dy.ravel(), np.ones(dx.size)]@rot.T
            test = center+np.vstack([rays*z for z in [4, 10, 20]])
            view = self.poses[choices]
            vec = test[None]-view[:, None,:3]
            local = np.einsum('nij,nkj->nki', view[:, 3:12].reshape(-1, 3, 3), vec)
            visible = ((local[:,:, 2]>1)&(abs(local[:,:, 0])<local[:,:, 2]*1.05)
                       &(abs(local[:,:, 1])<local[:,:, 2]*.80))
            dist = np.linalg.norm(view[:,:3]-center, axis=1)
            native = (view[:, 9:12] @ rot[:, 2]) > .95
            weight = visible.astype(float)/(1+dist[:, None]*.22)
            # Select overlapping images with complementary visibility on near and far road.
            keep = []
            credit = np.ones(test.shape[0])
            for _ in range(limit):
                rank = weight @ credit
                k = int(rank.argmax())
                if rank[k] <= 0:
                    break
                keep.append(k)
                credit[visible[k]] = .025+.28*credit[visible[k]]
                weight[k] = 0
            # Near an original camera, prioritize direct views to reduce blending seams.
            if np.any(native & (dist < 2.)):
                rank = visible.mean(axis=1)/(1+.22*dist)
                order = np.argsort(-rank)
                keep = order[rank[order] > 0][:min(12, limit)]
            choices = choices[keep]
        source = self.poses[choices].astype('f', order='C')
        images = [self.images[g][k] for g, k in self.ids[choices,:2]]
        addr = (ct.c_void_p*len(images))(*(a.ctypes.data for a in images))
        rgb = np.empty((height, width, 3), np.uint8)
        depth = np.empty((height, width), np.float32)
        origin = np.empty((height, width), np.uint8)
        self.render(width, height, target.ctypes.data, near.ctypes.data, len(near), road.ctypes.data, len(road),
                    source.ctypes.data, len(source), addr, rgb.ctypes.data, depth.ctypes.data, origin.ctypes.data,
                    None if far_layer is None else far_layer.ctypes.data)
        return rgb, depth, origin, self.ids[choices]

    def stereo(self, left_center, rotation, baseline_m, **optics):
        """Parallel rectified pair. Left and right share intrinsics, but render visibility separately."""
        if not 0 < baseline_m < 1 or "far_layer" in optics:
            raise ValueError("invalid stereo geometry or preview requested for stereo")
        left = self.capture(left_center, rotation, **optics)
        right_center = np.asarray(left_center) + np.asarray(rotation)[:, 0]*baseline_m
        return left, self.capture(right_center, rotation, **optics)


def stereo_depth_mm(left, right, focal_px, baseline_m):
    """Estimate axial depth from RGB alone. Zero is unknown. No simulator depth input."""
    import cv2

    if (left.ndim != 3 or left.shape[2] != 3 or left.shape != right.shape
            or left.dtype != np.uint8 or right.dtype != np.uint8
            or left.shape[1] <= 48 or left.shape[0] < 5
            or not 0 < baseline_m < 1 or not 0 < focal_px < 20000):
        raise ValueError("invalid rectified image pair or calibration")
    a, b = (cv2.cvtColor(x, cv2.COLOR_RGB2GRAY) for x in (left, right))
    matcher = cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=48, blockSize=5, P1=8*25, P2=32*25,
        disp12MaxDiff=1, preFilterCap=31, uniquenessRatio=10, speckleWindowSize=60,
        speckleRange=1, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    disparity = matcher.compute(a, b) / 16.
    meters = np.divide(focal_px*baseline_m, disparity, where=disparity >= 1,
                       out=np.zeros_like(disparity))
    # Missing pixels are black. Reject the complete matching window in either eye.
    # Genuine black areas can thus lower recall. Never return them as range evidence.
    def visible(rgb):
        lit = np.any(rgb != 0, axis=2).astype(np.uint8)
        return cv2.erode(lit, np.ones((5, 5), np.uint8)).astype(bool)

    y, x = np.indices(disparity.shape)
    rx = np.rint(x-disparity).astype(int)
    valid = (rx >= 0) & (rx < left.shape[1]) & visible(left)
    valid &= visible(right)[y, rx.clip(0, left.shape[1]-1)]
    measured = np.rint(meters*1000)
    measured[~valid | (measured > 65535)] = 0
    return measured.astype(np.uint16)


def export(archive, root, station, lateral, yaw, baseline_m=None, appearance=None):
    """One offline diagnostic frame. Never attach the pose or reference depth to driving."""
    import cv2

    root = Path(root).resolve()
    require((root / "atlas.npz").is_file(), "缺少视觉地图 atlas.npz")
    scene = VisualMap(root, build_dir=archive)
    center, rotation = scene.course(station, lateral=lateral, yaw=yaw)
    if baseline_m is None:
        preview = np.zeros((288, 512, 3), np.uint8)
        rgb, depth, origin, ledger = scene.capture(center, rotation, far_layer=preview)
    else:
        left, right = scene.stereo(center, rotation, baseline_m)
        rgb, depth, origin, ledger = left
    if baseline_m is not None:
        require(np.any(right[2]), "右眼没有可用的实拍投影")
    require(np.any(origin), "此视点没有可用的实拍投影")
    images = {"rgb": rgb[:, :, ::-1], "mask": (origin > 0).astype(np.uint8)*255,
              "source": origin}
    if baseline_m is None:
        images["preview"] = np.maximum(rgb, preview)[:, :, ::-1]
    else:
        images.update(right=right[0][:, :, ::-1], right_source=right[2],
                      right_mask=(right[2] > 0).astype(np.uint8)*255,
                      measured_mm=stereo_depth_mm(rgb, right[0], 256., baseline_m))
    if appearance is not None:
        from .pix_splat import Appearance, supplement

        model = Appearance(scene, appearance, archive)
        layers = model.layers(center, rotation)
        combined, evidence = supplement(rgb, origin, layers)
        images.update(gaussian=layers["gaussian"][:, :, ::-1],
                      reconstructed=combined[:, :, ::-1], evidence=evidence,
                      scene_preview=layers["preview"][:, :, ::-1])
    folder = Path(tempfile.mkdtemp(prefix="camera-", dir=archive))
    for name, image in images.items():
        require(cv2.imwrite(str(folder / (name+".png")), image), "无法写入相机输出")
    np.save(folder / "depth_m.npy", depth)
    result = dict(passed=True, status="offline_frame_created", execution_authorized=False,
                  folder=str(folder.resolve()), resource=str(root), station_m=station,
                  lateral_m=lateral, yaw_deg=yaw, height_m=1.5, pitch_down_deg=6.,
                  width=512, height=288, horizontal_fov_deg=90., coverage=float(np.mean(origin > 0)),
                  source_columns=["group", "frame", "db3_row", "header_ns", "received_ns", "ordinal"],
                  source_groups=["uphill-1", "uphill-2", "downhill-1", "downhill-2"],
                  sources=ledger.tolist())
    if baseline_m is not None:
        result.update(baseline_m=baseline_m, focal_px=256., right_sources=right[3].tolist(),
                      measured_fraction=float(np.mean(images["measured_mm"] > 0)))
    if appearance is not None:
        result.update(appearance=str(Path(appearance).resolve()), appearance_eye="left",
                      evidence_labels=["unknown", "direct", "ribbon", "fitted_gaussian"],
                      evidence_pixels=np.bincount(evidence.ravel(), minlength=4).tolist(),
                      display_only="scene_preview.png")
    (folder / "frame.json").write_text(json.dumps(result, indent=2))
    return result


# External scene bytes and the two Python wheel directories only. Executable
# AutoRacer sources always come from the freshly packaged repository.
MIP_ROOT = Path("/mnt/data8t/zjs/autoracer-tm99-full-Y9V6jfmQ")
MIP_SCENES = {
    "refined": ("refine/export", "fea56bd847373d322f393667fc92421d676e99b67f63b262f127715f4ce172e0"),
    "recast": ("next/recast/export", "621d9f0ac2eec3f254a33e69916351aa797c6a66e59ab7d2c577497a5c3db507"),
    "layered": ("next/recast/multi/export", "e8865521cf071695ca65b465698f6b91586e5bb740d74b34d9a9f95aadd484b4"),
    "restored": ("next/recast/multi/restored", "57a30106a3c5c88cf2e8ae3eb9c494ee8dea2ea3b5b8a852b22f7857a233f09a"),
    # Four-layer historical profile is for rescoring only.
    "continuous": ("world/export", "6fe50be8ebbb53b4aeeffbc122f20435aae5e77fb5b3ca472d157ac0596df8b4"),
}


def live_profile(name):
    require(isinstance(name,str) and name in MIP_SCENES, "未注册的 Mip 相机资产")
    return dict(name=name, atlas_sha256=MIP_SCENES[name][1], width=960, height=600,
                hz=10, z_m=1.5, down_deg=6., lens_480=[313.16571,313.16571,237.3086,151.16855])


def live_pose(frame, profile):
    """ENU midpoint, roll/pitch/yaw to optical right/down/forward."""
    from scipy.spatial.transform import Rotation

    frame = np.asarray(frame,float)
    require(frame.shape == (6,) and np.isfinite(frame).all(), "无效 CarMaker 相机位姿")
    body = Rotation.from_euler("xyz",frame[3:]).as_matrix()
    down = np.deg2rad(profile["down_deg"])
    mount = np.array([[0.,-np.sin(down),np.cos(down)],[-1.,0.,0.],
                      [0.,-np.cos(down),-np.sin(down)]])
    return frame[:3] + body[:,2]*profile["z_m"], (body@mount).T


def _camera_atlas(path, profile):
    """Identify the exact world used by the renderer and by offline verification."""
    require(path.is_file() and not path.is_symlink(), "B1 缺少匹配的 Mip 场景清单")
    data = path.read_bytes()
    require(hashlib.sha256(data).hexdigest() == profile["atlas_sha256"], "Mip 场景清单摘要不匹配")
    return data


def _world_meshes(atlas, kinds):
    rows = [p for p in atlas.get("relief", ()) if p["kind"] in kinds]
    require({p["kind"] for p in rows} == set(kinds), "重建相机缺少必需的世界网格层")
    require(len({p["name"] for p in rows}) == len(rows), "重建相机存在重复网格页")
    return rows


@contextmanager
def live(base, profile):
    """A single EGL worker. No route, movie or driving publishers."""
    from .pix import MIP_CAMERAS, MIP_MESH_KINDS
    from .pix_cloud import digest

    require(profile["name"] in MIP_CAMERAS and profile == live_profile(profile["name"]), "相机合同已变更")
    scene = MIP_ROOT/MIP_SCENES[profile["name"]][0]
    data = _camera_atlas(scene/"atlas.json",profile)
    meshes = set()
    if profile["name"] in MIP_MESH_KINDS:
        atlas = json.loads(data)
        meshes = {p["name"] for p in _world_meshes(atlas, MIP_MESH_KINDS[profile["name"]])}
        # Mesh pages load on demand. Reject an incomplete deployment before
        # starting the plant, including missing pages beyond the first bend.
        for row in atlas["relief"]:
            tile = scene/"tiles"/(row["name"]+".js")
            require(tile.is_file() and not tile.is_symlink() and digest(tile)==row["sha"],
                    "重建场景缺少表面或摘要不匹配 " + tile.name)
    with_dependencies = list(sys.path)
    try:
        sys.path.extend(str(p) for p in (MIP_ROOT/"world/deps", MIP_ROOT/"deps"))
        import cv2
        from .pix_fit_world import World

        cv2.setNumThreads(1)
        work = base/"work"
        work.mkdir()
        subprocess.run(["g++","-O3","-std=c++17","-march=native","-fPIC","-shared",
                        str(Path(__file__).with_name("pix_fit_sort.cpp")), "-o",str(work/"sort.so")],
                       check=True)
        warmup = time.monotonic_ns()
        print("Mip camera preload",profile["name"],flush=True)
        # Create and release GL on the same thread that renders. At most one
        # capture can be in flight. The driver's NDT runs in a separate process.
        with ThreadPoolExecutor(1,thread_name_prefix="mip") as worker:
            renderer = worker.submit(World,base,profile["width"],profile["height"],scene=scene).result()
            try:
                if meshes:
                    require(renderer.meta == atlas, "相机初始化期间场景清单改变")
                    with (base/"camera.atlas.json").open("xb") as receipt:
                        receipt.write(data)
                if 5 in MIP_MESH_KINDS.get(profile["name"], ()):
                    worker.submit(renderer.prepare_materials).result()
                worker.submit(renderer.preload).result()
                startup = (time.monotonic_ns()-warmup)*1.e-9
                gpu = worker.submit(lambda: renderer.ctx.info["GL_RENDERER"]).result()
                print("Mip camera ready",gpu,"preload_s",startup,flush=True)
                with (base/"camera.mjpg").open("xb") as images, (base/"camera.jsonl").open("x") as log:
                    index = 0

                    def capture(tick, frame, issued):
                        nonlocal index
                        require(type(tick) is int and tick == index*5, "相机时钟中断")
                        start = time.monotonic_ns()
                        eye, rot = live_pose(frame, profile)
                        rgb = renderer.render(eye,rot,profile["lens_480"])
                        rendered = time.monotonic_ns()
                        ok, data = cv2.imencode(".jpg",rgb[:,:,::-1],[cv2.IMWRITE_JPEG_QUALITY,97])
                        require(ok, "相机编码失败")
                        images.write(data)
                        images.flush()
                        packet = dict(tick=tick, stamp_ns=tick*20_000_000, eye=eye.tolist(), rot=rot.tolist(),
                                      issued_ns=issued, started_ns=start, rendered_ns=rendered,
                                      written_ns=time.monotonic_ns(), rgb_sha256=hashlib.sha256(rgb).hexdigest(),
                                      size=len(data), jpg_sha256=hashlib.sha256(data).hexdigest())
                        if meshes:
                            # These are the actual resident pages after drawing.
                            # A page may be behind the camera or fully occluded.
                            packet.update(atlas_sha256=profile["atlas_sha256"],
                                          mesh_pages=sorted(meshes.intersection(renderer.relief_cache)))
                        print(json.dumps(packet,allow_nan=False),file=log,flush=True)
                        index += 1

                    @contextmanager
                    def dispatch(tick,frame):
                        future = worker.submit(capture,tick,frame,time.monotonic_ns())
                        try:
                            yield
                        finally:
                            # No next command until this exact acquisition succeeds.
                            future.result()

                    yield dispatch
            finally:
                worker.submit(renderer.close).result()
    finally:
        sys.path[:] = with_dependencies


def audit_live(out, run, profile, ticks):
    """Check every image against the independently saved plant stream."""
    import cv2
    from .pix import MIP_MESH_KINDS
    from .pix_cloud import digest

    poses = np.loadtxt(run/"plant.txt",usecols=range(1,9),ndmin=2)
    records = [json.loads(line) for line in (out/"camera.jsonl").read_text().splitlines()]
    require(len(poses)==ticks and len(records)==(ticks+4)//5 and ticks>0,
            "相机与车身记录不完整")
    kinds = MIP_MESH_KINDS.get(profile["name"], ())
    if kinds:
        require(profile == live_profile(profile["name"]), "重建相机合同已变更")
        pages = _world_meshes(json.loads(_camera_atlas(out/"camera.atlas.json",profile)), kinds)
        origins = np.asarray([p["origin"] for p in pages])
        radii = np.asarray([p["radius"] for p in pages])
        layer_frames = dict.fromkeys(kinds, 0)
        loaded,mesh_frames = set(),0
    latency,render,issued = [],[],[]
    previous = 0
    with (out/"camera.mjpg").open("rb") as stream:
        for i,row in enumerate(records):
            t = 5*i
            require(poses[t,0] == row["tick"] == t and row["stamp_ns"] == t*20_000_000
                    and abs(poses[t,1]-.02*t)<1.e-5, "相机与仿真时钟不一致")
            eye,rot = live_pose(poses[t,2:],profile)
            require(np.allclose(row["eye"],eye,atol=1.e-8,rtol=0)
                    and np.allclose(row["rot"],rot,atol=1.e-8,rtol=0),"相机与本拍车身不一致")
            if kinds:
                # Reconstruct the spatial working set from the plant alone.
                # World converts the optical centre to float32 before culling.
                ids = np.flatnonzero(np.linalg.norm(origins-eye.astype("f"),axis=1)<radii)
                expected = sorted(pages[j]["name"] for j in ids)
                require(row.get("atlas_sha256")==profile["atlas_sha256"] and row.get("mesh_pages")==expected,
                        "相机网格页与当拍车身位置或场景不符")
                loaded.update(expected)
                mesh_frames += bool(expected)
                for kind in {pages[j]["kind"] for j in ids}:
                    layer_frames[kind] += 1
            issued.append(row.get("issued_ns",row["started_ns"]))
            require(previous<issued[-1]<=row["started_ns"]<row["rendered_ns"]<row["written_ns"],
                    "相机墙钟顺序错误")
            previous = row["written_ns"]
            latency.append((previous-issued[-1])*1.e-6)
            render.append((row["rendered_ns"]-row["started_ns"])*1.e-6)
            require(0<row["size"]<4_000_000,"相机帧大小异常")
            data = stream.read(row["size"])
            require(len(data)==row["size"] and hashlib.sha256(data).hexdigest()==row["jpg_sha256"],
                    "相机帧校验失败")
            im = cv2.imdecode(np.frombuffer(data,"u1"),cv2.IMREAD_COLOR)
            require(im is not None and im.shape==(profile["height"],profile["width"],3),
                    "相机帧无法解码")
        require(not stream.read(1),"相机尾帧未登记")
    displacement = float(np.linalg.norm(np.asarray(records[-1]["eye"])-records[0]["eye"]))
    distinct = len({r["jpg_sha256"] for r in records})
    require(displacement<1. or distinct>1,"相机没有随车辆运动")
    mesh_report = {}
    if kinds:
        require(mesh_frames>0, "没有采集到载入重建网格的相机帧")
        # A return to the initial pose must not hide a camera frozen en route.
        eyes = np.asarray([r["eye"] for r in records])
        excursion = float(np.linalg.norm(eyes-eyes[0],axis=1).max())
        require(excursion<1. or distinct>1, "重建相机画面在位移期间一直未变")
        mesh_report = dict(mesh_frames=mesh_frames,mesh_pages=len(loaded),total_mesh_pages=len(pages),
                           max_displacement_m=excursion)
        if len(kinds)>1:
            # Residency is distinct from visibility. Distant geometry may
            # never enter the frustum or survive the depth test on a probe.
            layers = {}
            for kind in kinds:
                names = {p["name"] for p in pages if p["kind"]==kind}
                layers[str(kind)] = dict(frames=layer_frames[kind], loaded=len(names & loaded),
                                         total=len(names))
            mesh_report["resident_layers"] = layers
    gaps = np.diff(issued)*1.e-6
    return dict(**profile,**mesh_report,frames=len(records),distinct=distinct,displacement_m=displacement,
                wall_intervals_ms_p50_p95_p99_max=np.percentile(gaps,[50,95,99,100]).tolist() if len(gaps) else [],
                wall_intervals_over_100ms=int(np.count_nonzero(gaps>100.)),
                first_tick=0,last_tick=records[-1]["tick"],
                render_ms_p50_p95_p99_max=np.percentile(render,[50,95,99,100]).tolist(),
                capture_ms_p50_p95_p99_max=np.percentile(latency,[50,95,99,100]).tolist(),
                over_100ms=int(np.count_nonzero(np.array(latency)>100.)),
                stream_sha256=digest(out/"camera.mjpg"),log_sha256=digest(out/"camera.jsonl"),
                stream=str(out/"camera.mjpg"),lockstep=True,driving_input=False)


def preview_live(out, camera):
    """Encode a convenience movie only after the independent clock/pixel audit."""
    import cv2
    from .pix_cloud import digest
    from .pix_fit import _encode_mip

    cv2.setNumThreads(1)
    frames = []
    def rgb():
        with (out/"camera.mjpg").open("rb") as stream, (out/"camera.jsonl").open() as log:
            for line in log:
                entry = json.loads(line)
                data = stream.read(entry["size"])
                require(hashlib.sha256(data).hexdigest()==entry["jpg_sha256"],"编码期间相机帧有变化")
                bgr = cv2.imdecode(np.frombuffer(data,"u1"),cv2.IMREAD_COLOR)
                frames.append(cv2.resize(bgr,(96,60),interpolation=cv2.INTER_AREA))
                yield cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)

    path = out/"camera.mp4"
    with tempfile.TemporaryDirectory(dir=out,prefix="camera-movie-") as tmp:
        temp = Path(tmp)/path.name
        _encode_mip([rgb()],temp,camera["hz"],(camera["width"],camera["height"]))
        cap = cv2.VideoCapture(str(temp))
        worst = 0.
        try:
            require(len(frames)==camera["frames"] and cap.isOpened()
                    and abs(cap.get(cv2.CAP_PROP_FPS)-camera["hz"])<.0001, "相机预览帧率错误")
            for ref in frames:
                ok,bgr = cap.read()
                require(ok and bgr.shape==(camera["height"],camera["width"],3),"相机预览尺寸或帧数错误")
                im = cv2.resize(bgr,(96,60),interpolation=cv2.INTER_AREA)
                worst = max(worst,float(cv2.absdiff(ref,im).mean()))
            require(not cap.read()[0] and worst<12.,"相机预览与测量帧不符")
        finally:
            cap.release()
        temp.replace(path)
    return dict(preview=str(path),preview_sha256=digest(path),preview_peak_mae=worst)
