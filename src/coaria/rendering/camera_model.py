"""Camera image post-processing: rendered RGB (+ optional depth) -> camera-like uint8 image.

Models imaging and ISP after rendering; not a projection model (intrinsics come from the
camera field of view). `--randomize-camera` samples these parameters only (appearance), never the
camera pose or field of view.

Pure NumPy (PIL only for the optional JPEG round trip). Applied after the renderer, before the
image becomes a SensorFrame; the acquisition stamp is the render stamp (post-processing time is
not part of the sensor timing model). Nothing here reads simulator ground truth: depth is used
only to draw sky and distance haze into the picture, never passed on.

Order (linear light unless noted):
  sky / haze from depth -> supersample box filter -> lens distortion + lateral chromatic
  aberration -> defocus blur -> exposure, white balance, vignetting -> shot + read noise ->
  sRGB: contrast S-curve, saturation -> 8 bit -> JPEG round trip.

Parameter values and ranges are provisional, not fitted to a real camera.

Kernel: numba (`@njit`, imported lazily, only here; numba==0.68.1 is in the `sim` extra) when it
can be imported, otherwise NumPy. `COARIA_CAMERA_KERNEL=numpy` forces NumPy. Both run the same
float32 operations in the same order; they agree to within 1 LSB of the uint8 output (float32
exp / dot rounding can differ; tests/test_numba_camera_postprocess.py). The JPEG round trip
stays in PIL. `COARIA_CAMERA_THREADS` (default min(8, CPUs this process may use)) sets the numba
threads; calls of the parallel kernels are serialised by this module's lock, and also against
the LiDAR mesh kernel when numba runs its workqueue threading layer, which does not support
concurrent launches (`coaria.rendering.numba_threads`; omp / tbb are thread safe).
"""
from __future__ import annotations

import os
import threading
from dataclasses import asdict, dataclass

import numpy as np

from coaria.rendering.numba_threads import kernel_lock

_TO_LIN = ((np.arange(256, dtype=np.float32) / 255.0) ** 2.2).astype(np.float32)
_LUMA = np.array([0.2126, 0.7152, 0.0722], np.float32)


def _srgb_to_lin(c) -> np.ndarray:
    return np.asarray(c, np.float32) ** 2.2


@dataclass(frozen=True)
class CameraModelParams:
    exposure_ev: float = 0.0
    wb_gain: tuple[float, float, float] = (1.0, 1.0, 1.0)
    contrast: float = 0.2  # 0: none, 1: full smoothstep S-curve
    saturation: float = 1.0
    vignette: float = 0.0  # light loss at the image corner (fraction)
    k1: float = 0.0  # radial distortion (normalised by the half diagonal); < 0 barrel
    k2: float = 0.0
    chromatic_px: float = 0.0  # lateral chromatic aberration at the corner, px (R out, B in)
    blur_sigma: float = 0.0  # px, defocus
    shot_noise: float = 0.0  # variance per unit linear signal
    read_noise: float = 0.0  # sigma, linear
    jpeg_quality: int = 0  # 0: no compression
    haze_rgb: tuple[float, float, float] = (0.80, 0.83, 0.87)  # sRGB
    sky_zenith_rgb: tuple[float, float, float] = (0.36, 0.55, 0.82)
    sky_horizon_rgb: tuple[float, float, float] = (0.80, 0.85, 0.90)

    def as_dict(self) -> dict:
        return asdict(self)


def _u(rng, lo_hi) -> float:
    lo, hi = lo_hi
    return float(lo if lo == hi else rng.uniform(lo, hi))


@dataclass(frozen=True)
class CameraModelRanges:
    """Uniform ranges (lo, hi) of the randomised parameters; `nominal()` takes the midpoints."""
    exposure_ev: tuple[float, float] = (0.0, 0.0)
    wb: tuple[float, float] = (0.0, 0.0)  # +-relative gain of R and B (G fixed)
    contrast: tuple[float, float] = (0.2, 0.2)
    saturation: tuple[float, float] = (1.0, 1.0)
    vignette: tuple[float, float] = (0.0, 0.0)
    k1: tuple[float, float] = (0.0, 0.0)
    k2: tuple[float, float] = (0.0, 0.0)
    chromatic_px: tuple[float, float] = (0.0, 0.0)
    blur_sigma: tuple[float, float] = (0.0, 0.0)
    shot_noise: tuple[float, float] = (0.0, 0.0)
    read_noise: tuple[float, float] = (0.0, 0.0)
    jpeg_quality: tuple[int, int] = (0, 0)

    @classmethod
    def mild(cls) -> CameraModelRanges:
        return cls(exposure_ev=(-0.3, 0.3), wb=(-0.05, 0.05), contrast=(0.15, 0.3),
                   saturation=(0.95, 1.1), vignette=(0.15, 0.3), blur_sigma=(0.0, 0.4),
                   shot_noise=(0.0005, 0.002), read_noise=(0.001, 0.002))

    @classmethod
    def full(cls) -> CameraModelRanges:
        return cls(exposure_ev=(-0.5, 0.5), wb=(-0.08, 0.08), contrast=(0.2, 0.4),
                   saturation=(0.9, 1.15), vignette=(0.2, 0.4), k1=(-0.08, -0.02),
                   k2=(0.0, 0.01), chromatic_px=(0.3, 1.0), blur_sigma=(0.3, 0.7),
                   shot_noise=(0.001, 0.004), read_noise=(0.001, 0.003), jpeg_quality=(80, 95))

    @property
    def warps_geometry(self) -> bool:
        """True if a parameter that moves pixels (radial distortion k1 / k2, lateral chromatic
        aberration) can be non-zero: the images are then not those of an undistorted pinhole.
        This warp is not a plumb_bob model either: it maps each output pixel to its source in
        the pinhole render (the inverse direction), zooms the image so the corners stay inside
        (another focal length) and shifts R and B differently (`CameraModel._lens`)."""
        return any(lo or hi for lo, hi in (self.k1, self.k2, self.chromatic_px))

    def nominal(self) -> CameraModelParams:
        return self._make(lambda r: 0.5 * (r[0] + r[1]), wb=(0.0, 0.0))

    def sample(self, rng: np.random.Generator) -> CameraModelParams:
        w = self.wb
        return self._make(lambda r: _u(rng, r), wb=(_u(rng, w), _u(rng, w)))

    def _make(self, pick, wb) -> CameraModelParams:
        q = pick(self.jpeg_quality)
        return CameraModelParams(
            exposure_ev=pick(self.exposure_ev), wb_gain=(1.0 + wb[0], 1.0, 1.0 + wb[1]),
            contrast=pick(self.contrast), saturation=pick(self.saturation),
            vignette=pick(self.vignette), k1=pick(self.k1), k2=pick(self.k2),
            chromatic_px=pick(self.chromatic_px), blur_sigma=pick(self.blur_sigma),
            shot_noise=pick(self.shot_noise), read_noise=pick(self.read_noise),
            jpeg_quality=round(q) if q > 0 else 0)


def _box_down(x: np.ndarray, k: int) -> np.ndarray:
    """Box filter by k (sum of strided slices: much faster than a reshaped mean)."""
    if k == 1:
        return x
    h, w = x.shape[0] // k * k, x.shape[1] // k * k
    acc = x[0:h:k, 0:w:k].astype(np.float32, copy=True)
    for i in range(k):
        for j in range(k):
            if i or j:
                acc += x[i:h:k, j:w:k]
    acc *= np.float32(1.0 / (k * k))
    return acc


def _gauss_blur(x: np.ndarray, sigma: float) -> np.ndarray:
    if sigma < 0.2:
        return x
    r = max(1, int(np.ceil(2.5 * sigma)))
    t = np.arange(-r, r + 1, dtype=np.float32)
    g = np.exp(-0.5 * (t / sigma) ** 2)
    g /= g.sum()
    for axis in (0, 1):
        p = np.pad(x, [(r, r) if a == axis else (0, 0) for a in range(3)], mode="edge")
        n = x.shape[axis]
        acc = np.zeros_like(x)
        for i, wgt in enumerate(g):
            acc += wgt * (p[i:i + n] if axis == 0 else p[:, i:i + n])
        x = acc
    return x


def _gauss_taps(sigma: float) -> np.ndarray:
    """The float32 taps `_gauss_blur` uses (empty below sigma 0.2: no blur)."""
    if sigma < 0.2:
        return np.zeros(0, np.float32)
    r = max(1, int(np.ceil(2.5 * sigma)))
    t = np.arange(-r, r + 1, dtype=np.float32)
    g = np.exp(-0.5 * (t / sigma) ** 2)
    g /= g.sum()
    return g


# ---------------------------------------------------------------------------- numba kernels
_KERNEL_LOCK = threading.Lock()
_NB: dict = {}


def kernel_name() -> str:
    """"numba" or "numpy": the kernel `CameraModel.process` uses."""
    if os.environ.get("COARIA_CAMERA_KERNEL", "").lower() == "numpy":
        return "numpy"
    return "numba" if _numba_kernels() is not None else "numpy"


def _threads() -> int:
    v = os.environ.get("COARIA_CAMERA_THREADS")
    if v:
        return max(1, int(v))
    try:
        cpus = len(os.sched_getaffinity(0)) or 1
    except (AttributeError, OSError):
        cpus = os.cpu_count() or 1
    return min(8, cpus)


def _numba_kernels():
    if "k" in _NB:
        return _NB["k"]
    try:
        import numba
    except ImportError:  # optional: NumPy path
        _NB["k"] = None
        return None
    from numba import njit, prange

    from coaria.numba_cache import cache_ok
    from coaria.rendering.numba_threads import quiet_tbb_warning
    quiet_tbb_warning()  # the one 'TBB too old' NumbaWarning (numba then uses omp)

    f32 = np.float32
    cache = cache_ok(kernel_name, __name__)  # False: no writable cache dir (compile per process)

    @njit(cache=cache, parallel=True, nogil=True)
    def pre(rgb, depth, use_depth, k, lut, inv_kk, hd, haze, sky, out):  # pragma: no cover
        # sRGB -> linear, k x k box filter; with depth: sky / haze composite (process())
        H, W = out.shape[0], out.shape[1]
        one = f32(1.0)
        zero = f32(0.0)
        for y in prange(H):
            for xo in range(W):
                s0 = zero
                s1 = zero
                s2 = zero
                ns = zero
                sa = zero
                for i in range(k):
                    for j in range(k):
                        yy = y * k + i
                        xx = xo * k + j
                        v0 = lut[rgb[yy, xx, 0]]
                        v1 = lut[rgb[yy, xx, 1]]
                        v2 = lut[rgb[yy, xx, 2]]
                        a = zero
                        o = zero
                        if use_depth:
                            d = depth[yy, xx]
                            if np.isfinite(d) and d > zero and d < f32(5e3):
                                o = one
                                a = one - np.exp(-d / hd)
                            else:
                                v0 = zero
                                v1 = zero
                                v2 = zero
                        if i == 0 and j == 0:
                            s0 = v0
                            s1 = v1
                            s2 = v2
                            ns = o
                            sa = a
                        else:
                            s0 += v0
                            s1 += v1
                            s2 += v2
                            ns += o
                            sa += a
                s0 *= inv_kk
                s1 *= inv_kk
                s2 *= inv_kk
                if use_depth:
                    ns *= inv_kk
                    sa *= inv_kk
                    m = one - sa / max(ns, f32(1e-6))
                    t = one - ns
                    s0 = s0 * m + sa * haze[0] + t * sky[y, 0]
                    s1 = s1 * m + sa * haze[1] + t * sky[y, 1]
                    s2 = s2 * m + sa * haze[2] + t * sky[y, 2]
                out[y, xo, 0] = s0
                out[y, xo, 1] = s1
                out[y, xo, 2] = s2

    @njit(cache=cache, parallel=True, nogil=True)
    def warp(x, idx, wts, out):  # pragma: no cover - compiled
        H, W = out.shape[0], out.shape[1]
        xf = x.reshape(-1)
        for y in prange(H):
            for xo in range(W):
                p = y * W + xo
                for c in range(3):
                    i = idx[c, p]
                    out[y, xo, c] = (xf[3 * i + c] * wts[c, 0, p]
                                     + xf[3 * (i + 1) + c] * wts[c, 1, p]
                                     + xf[3 * (i + W) + c] * wts[c, 2, p]
                                     + xf[3 * (i + W + 1) + c] * wts[c, 3, p])

    @njit(cache=cache, parallel=True, nogil=True)
    def vblur(x, g, out):  # pragma: no cover - compiled
        H, W = x.shape[0], x.shape[1]
        r = (g.shape[0] - 1) // 2
        for y in prange(H):
            for xo in range(W):
                for c in range(3):
                    acc = f32(0.0)
                    for t in range(g.shape[0]):
                        yy = min(max(y + t - r, 0), H - 1)
                        acc += g[t] * x[yy, xo, c]
                    out[y, xo, c] = acc

    @njit(cache=cache, parallel=True, nogil=True)
    def grade(x, g, gain, vign, sat, luma_w, noise, shot, read2, lut, out):  # pragma: no cover
        # [horizontal blur], exposure / white balance / vignetting, saturation, noise, LUT
        H, W = x.shape[0], x.shape[1]
        nt = g.shape[0]
        r = (nt - 1) // 2
        zero = f32(0.0)
        one = f32(1.0)
        do_sat = sat != one
        do_noise = noise.shape[0] > 0
        for y in prange(H):
            v = np.empty(3, np.float32)
            for xo in range(W):
                for c in range(3):
                    if nt > 0:
                        acc = zero
                        for t in range(nt):
                            xx = min(max(xo + t - r, 0), W - 1)
                            acc += g[t] * x[y, xx, c]
                    else:
                        acc = x[y, xo, c]
                    v[c] = acc * gain[c] * vign[y, xo, 0]
                if do_sat:
                    luma = v[0] * luma_w[0] + v[1] * luma_w[1] + v[2] * luma_w[2]
                    for c in range(3):
                        v[c] = luma + sat * (v[c] - luma)
                for c in range(3):
                    s = v[c]
                    if do_noise:
                        sd = np.sqrt(max(s, zero) * shot + read2)
                        s = s + sd * noise[(y * W + xo) * 3 + c]
                    # clip to [0, 1]; NaN (only from non-finite params) -> 0 like the NumPy
                    # cast, never an out-of-range LUT index
                    if s > one:
                        s = one
                    elif not (s > zero):
                        s = zero
                    out[y, xo, c] = lut[np.uint16(np.sqrt(s) * f32(4095) + f32(0.5))]

    _NB["k"] = (pre, warp, vblur, grade, numba)
    return _NB["k"]


class CameraModel:
    """Post-processing of one camera stream. Maps (lens warp, vignette, sky gradient) are cached
    per image size; noise uses the generator given at construction (seeded: reproducible)."""

    def __init__(self, params: CameraModelParams | None, supersample: int = 1,
                 sky_haze: bool = False, haze_distance: float = 450.0,
                 rng: np.random.Generator | None = None) -> None:
        self.p = params
        self.k = max(1, int(supersample))
        self.sky_haze = sky_haze
        self.haze_distance = haze_distance
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self._cache: dict = {}

    @property
    def needs_depth(self) -> bool:
        return self.sky_haze

    @property
    def identity(self) -> bool:
        return self.p is None and self.k == 1 and not self.sky_haze

    # ------------------------------------------------------------------ cached maps
    def _sky(self, h: int) -> np.ndarray:
        key = ("sky", h)
        if key not in self._cache:
            p = self.p or CameraModelParams()
            t = (np.linspace(0.0, 1.0, h, dtype=np.float32) ** 0.7)[:, None, None]
            self._cache[key] = ((1 - t) * _srgb_to_lin(p.sky_zenith_rgb)
                                + t * _srgb_to_lin(p.sky_horizon_rgb)).astype(np.float32)
        return self._cache[key]

    def _lens(self, h: int, w: int):
        key = ("lens", h, w)
        if key not in self._cache:
            p = self.p
            yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
            cx, cy = (w - 1) / 2, (h - 1) / 2
            s = np.hypot(cx, cy)
            u, v = (xx - cx) / s, (yy - cy) / s
            r2 = u * u + v * v
            vign = (1.0 - p.vignette * r2 ** 1.5).astype(np.float32)[..., None]
            warp = None
            if p.k1 or p.k2 or p.chromatic_px:
                f = 1 + p.k1 * r2 + p.k2 * r2 * r2
                # keep the corners inside the image (zoom so the warped corner maps to the edge)
                zoom = 1.0 / max(1 + p.k1 + p.k2, 1e-3) if (p.k1 + p.k2) < 0 else 1.0
                warp = []
                for c, ca in enumerate((p.chromatic_px, 0.0, -p.chromatic_px)):
                    sc = f * zoom * (1 + ca * (c != 1) / s)
                    sx = np.clip(cx + u * sc * s, 0, w - 1.001)
                    sy = np.clip(cy + v * sc * s, 0, h - 1.001)
                    x0, y0 = np.floor(sx).astype(np.int64), np.floor(sy).astype(np.int64)
                    fx, fy = (sx - x0).astype(np.float32), (sy - y0).astype(np.float32)
                    warp.append(((y0 * w + x0).ravel(), ((1 - fx) * (1 - fy)).ravel(),
                                 (fx * (1 - fy)).ravel(), ((1 - fx) * fy).ravel(),
                                 (fx * fy).ravel()))
            self._cache[key] = (vign, warp)
        return self._cache[key]

    def _out_lut(self) -> np.ndarray:
        if "out" not in self._cache:
            p = self.p
            y = (np.linspace(0, 1, 4096) ** 2) ** (1 / 2.2)
            if p.contrast:
                y = (1 - p.contrast) * y + p.contrast * (y * y * (3 - 2 * y))
            self._cache["out"] = np.clip(y * 255 + 0.5, 0, 255).astype(np.uint8)
        return self._cache["out"]

    def _noise(self, n: int) -> np.ndarray:
        """n standard normals: a random window of a bank (4 frames) drawn once (much cheaper
        than fresh draws; consecutive frames still get independent-looking windows)."""
        bank = self._cache.get("noise")
        if bank is None or bank.size < 4 * n:
            bank = self._cache["noise"] = self.rng.standard_normal(4 * n, dtype=np.float32)
        o = int(self.rng.integers(0, bank.size - n))
        return bank[o:o + n]

    # ------------------------------------------------------------------ main
    def process(self, rgb: np.ndarray, depth: np.ndarray | None = None) -> np.ndarray:
        """rgb: (H*k, W*k, 3) uint8 render; depth: same size, metres (<= 0 or not finite: sky).
        Returns (H, W, 3) uint8."""
        if self.identity:
            return rgb
        if kernel_name() == "numba":
            out = self._process_numba(rgb, depth)
        else:
            out = self._process_numpy(rgb, depth)
        return self._jpeg(out)

    def warm_up(self, h: int, w: int) -> None:
        """Compile / load the numba kernels now (no-op with NumPy or identity) on a (h, w)
        render, so the first frame does not pay for it. Draws no noise from the generator."""
        if self.identity or kernel_name() != "numba":
            return
        rgb = np.zeros((h, w, 3), np.uint8)
        d = np.ones((h, w), np.float32) if self.sky_haze else None
        self._process_numba(rgb, d, noise=False)

    def _jpeg(self, out: np.ndarray) -> np.ndarray:
        p = self.p
        if p is not None and p.jpeg_quality:
            import io

            from PIL import Image
            buf = io.BytesIO()
            Image.fromarray(out).save(buf, format="JPEG", quality=int(p.jpeg_quality))
            out = np.asarray(Image.open(io.BytesIO(buf.getvalue())).convert("RGB"))
        return out

    def _process_numba(self, rgb: np.ndarray, depth: np.ndarray | None,
                       noise: bool = True) -> np.ndarray:
        pre, warp, vblur, grade, numba = _numba_kernels()
        rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
        if rgb.ndim != 3 or rgb.shape[2] < 3:
            raise ValueError(f"rgb must be (H, W, 3) uint8, got shape {rgb.shape}")
        k = self.k
        h, w = rgb.shape[0] // k, rgb.shape[1] // k
        use_d = self.sky_haze and depth is not None
        p0 = self.p or CameraModelParams()
        d = (np.ascontiguousarray(depth, dtype=np.float32) if use_d
             else np.zeros((1, 1), np.float32))
        if use_d and d.shape != rgb.shape[:2]:  # the kernel does not bounds-check
            raise ValueError(f"depth shape {d.shape} does not match rgb {rgb.shape[:2]}")
        sky = (np.ascontiguousarray(self._sky(h).reshape(h, 3)) if use_d
               else np.zeros((1, 3), np.float32))
        p = self.p
        with kernel_lock(_KERNEL_LOCK):  # see coaria.rendering.numba_threads
            numba.set_num_threads(min(_threads(), numba.config.NUMBA_NUM_THREADS))
            x = np.empty((h, w, 3), np.float32)
            pre(rgb, d, use_d, k, _TO_LIN, np.float32(1.0 / (k * k)),
                np.float32(self.haze_distance), _srgb_to_lin(p0.haze_rgb), sky, x)
            if p is None:
                return np.clip(x ** (1 / 2.2) * 255 + 0.5, 0, 255).astype(np.uint8)
            vign = self._lens(h, w)[0]
            lw = self._lens_nb(h, w)
            if lw is not None:
                y = np.empty_like(x)
                warp(x, lw[0], lw[1], y)
                x = y
            g = self._cache.get(("taps", p.blur_sigma))
            if g is None:
                g = self._cache[("taps", p.blur_sigma)] = _gauss_taps(p.blur_sigma)
            if g.size:
                y = np.empty_like(x)
                vblur(x, g, y)
                x = y
            gain = np.float32(2.0 ** p.exposure_ev) * np.asarray(p.wb_gain, np.float32)
            nz = (self._noise(x.size) if noise and (p.shot_noise or p.read_noise)
                  else np.zeros(0, np.float32))
            out = np.empty((h, w, 3), np.uint8)
            grade(x, g, gain, vign, np.float32(p.saturation), _LUMA, nz,
                  np.float32(p.shot_noise), np.float32(p.read_noise ** 2), self._out_lut(), out)
        return out

    def _lens_nb(self, h: int, w: int):
        """The warp of `_lens` stacked for the numba kernel: (3, N) int64 index, (3, 4, N)
        float32 weights; None without warp."""
        key = ("lens_nb", h, w)
        if key not in self._cache:
            warp = self._lens(h, w)[1]
            self._cache[key] = None if warp is None else (
                np.ascontiguousarray(np.stack([c[0] for c in warp])),
                np.ascontiguousarray(np.stack([np.stack(c[1:]) for c in warp]), np.float32))
        return self._cache[key]

    def _process_numpy(self, rgb: np.ndarray, depth: np.ndarray | None) -> np.ndarray:
        x = _TO_LIN[rgb]
        if self.sky_haze and depth is not None:
            # composite after the box filter: per output pixel, ns = non-sky fraction,
            # x = mean colour of the non-sky samples (x ns), a = mean haze weight (x ns)
            d = np.asarray(depth, np.float32)
            ok = np.isfinite(d) & (d > 0) & (d < 5e3)
            a = np.where(ok, 1.0 - np.exp(-np.where(ok, d, 0.0) / self.haze_distance), 0.0)
            x *= ok[..., None]
            x = _box_down(x, self.k)
            ns = _box_down(ok[..., None].astype(np.float32), self.k)
            a = _box_down(a[..., None].astype(np.float32), self.k)
            p0 = self.p or CameraModelParams()
            x = (x * (1 - a / np.maximum(ns, 1e-6)) + a * _srgb_to_lin(p0.haze_rgb)
                 + (1 - ns) * self._sky(x.shape[0]))
        else:
            x = _box_down(x, self.k)
        p = self.p
        if p is None:
            return np.clip(x ** (1 / 2.2) * 255 + 0.5, 0, 255).astype(np.uint8)
        h, w = x.shape[:2]
        vign, warp = self._lens(h, w)
        if warp is not None:
            planes = np.ascontiguousarray(np.moveaxis(x, -1, 0)).reshape(3, -1)
            out = np.empty((3, h * w), np.float32)
            for c, (i00, w00, w01, w10, w11) in enumerate(warp):
                pl = planes[c]
                out[c] = (pl.take(i00) * w00 + pl.take(i00 + 1) * w01
                          + pl.take(i00 + w) * w10 + pl.take(i00 + w + 1) * w11)
            x = np.moveaxis(out.reshape(3, h, w), 0, -1)
        x = _gauss_blur(x, p.blur_sigma)
        x = x * (np.float32(2.0 ** p.exposure_ev) * np.asarray(p.wb_gain, np.float32)) * vign
        if p.saturation != 1.0:  # in linear light
            luma = (x @ np.array([0.2126, 0.7152, 0.0722], np.float32))[..., None]
            x = luma + np.float32(p.saturation) * (x - luma)
        if p.shot_noise or p.read_noise:
            sd = np.sqrt(np.maximum(x, 0) * np.float32(p.shot_noise)
                         + np.float32(p.read_noise ** 2))
            x = x + sd * self._noise(x.size).reshape(x.shape)
        # sRGB encode + contrast S-curve as one 8-bit table indexed by sqrt(linear)
        idx = (np.sqrt(np.clip(x, 0, 1)) * 4095 + 0.5).astype(np.uint16)
        return self._out_lut()[idx]


def make_camera_models(quality, names, seed: int = 0) -> dict[str, CameraModel]:
    """One CameraModel per camera name for a RenderQuality: nominal parameters, or sampled per
    camera from the preset ranges when `quality.randomize` (seeded by `seed` and the order)."""
    rng = np.random.default_rng(seed + 7919)
    out = {}
    for name in names:
        r = quality.camera_model
        p = None if r is None else (r.sample(rng) if quality.randomize else r.nominal())
        out[name] = CameraModel(p, quality.supersample, quality.sky_haze,
                                quality.haze_distance,
                                np.random.default_rng(int(rng.integers(1 << 31))))
    return out


__all__ = ["CameraModel", "CameraModelParams", "CameraModelRanges", "make_camera_models"]
