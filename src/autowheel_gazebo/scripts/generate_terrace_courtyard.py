#!/usr/bin/env python3
"""Procedural Landscape Architecture Generator for `terrace_courtyard.sdf`.

Inspired directly by the real Shenzhen campus point cloud
(`20261128-024759-mapping-260485/map.pcd`):
- Continuous gentle 3D topography (~1.18 m elevation relief, <= 2.6 deg walkable
  grade — ADA wheelchair-accessible while genuinely testing 3D IMU leveling,
  Autoware CZM ground segmentation, and 3D NDT z-tracking).
- Faithful spatial bones: West Main Boulevard & stepped Academic Wing, iconic
  SW Curved Crescent Rain-Garden, East Colonnade Promenade & South Innovation
  Pavilion, Central Rising Terraced Courtyard with Mirror Reflecting Pool &
  fanned limestone planters, Upper North Cultural Hall, and Northeast Cedar
  Timber Pergola & Shade Grove, connected by complete drivable outer & inner loops.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Callable, Iterable, List, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

PKG_URI_PREFIX = "package://autowheel_gazebo/worlds/terrace_courtyard"

# World extent (meters)
WORLD_X_MIN, WORLD_X_MAX = -32.0, 40.0
WORLD_Y_MIN, WORLD_Y_MAX = -30.0, 34.0


# ---------------------------------------------------------------------------
# 1. Continuous 3D Topography Model (Inspired by real map.pcd slope profile)
# ---------------------------------------------------------------------------
def _raw_walkable_height(x: float, y: float) -> float:
    """Smooth continuous elevation on all navigable pavements and plazas.

    Matches the real Shenzhen site gradient:
      - South boulevard (y = -20): ~ -0.45 m
      - Origin junction (0, 0):    0.00 m
      - East colonnade (x=12, y=-1): ~ -0.15 m
      - Central courtyard (y=+10): ~ +0.30 m
      - Upper north terrace (y=+20): ~ +0.58 m
    Maximum walkable grade stays <= 2.6 deg (~4.5%), smooth C1 everywhere.
    """
    z_ns = 0.56 * math.tanh(y / 22.0) + 0.005 * y
    dip_east = (
        -0.14
        * math.exp(-((y + 1.5) / 5.8) ** 2)
        * (0.5 * (1.0 + math.tanh((x - 3.5) / 4.2)))
    )
    rise_ne = (
        0.10
        * (0.5 * (1.0 + math.tanh((x - 4.0) / 8.0)))
        * (0.5 * (1.0 + math.tanh((y - 6.0) / 6.0)))
    )
    return z_ns + dip_east + rise_ne


_Z0 = _raw_walkable_height(0.0, 0.0)


def walkable_height(x: float, y: float) -> float:
    return _raw_walkable_height(x, y) - _Z0


def _smoothstep(edge0: float, edge1: float, v: float) -> float:
    if edge1 <= edge0:
        return 1.0 if v >= edge1 else 0.0
    t = max(0.0, min(1.0, (v - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def _dist_point_to_box(x: float, y: float, x0: float, x1: float, y0: float, y1: float) -> float:
    dx = max(x0 - x, 0.0, x - x1)
    dy = max(y0 - y, 0.0, y - y1)
    return math.hypot(dx, dy)


def _signed_dist_box(x: float, y: float, x0: float, x1: float, y0: float, y1: float) -> float:
    """Negative inside [x0, x1] x [y0, y1], positive outside."""
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    hx, hy = 0.5 * (x1 - x0), 0.5 * (y1 - y0)
    qx = abs(x - cx) - hx
    qy = abs(y - cy) - hy
    outside = math.hypot(max(qx, 0.0), max(qy, 0.0))
    inside = min(max(qx, qy), 0.0)
    return outside + inside


def _signed_dist_rot_box(
    x: float, y: float, cx: float, cy: float, sx: float, sy: float, yaw: float
) -> float:
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx = c * (x - cx) - s * (y - cy)
    ly = s * (x - cx) + c * (y - cy)
    qx = abs(lx) - 0.5 * sx
    qy = abs(ly) - 0.5 * sy
    return math.hypot(max(qx, 0.0), max(qy, 0.0)) + min(max(qx, qy), 0.0)


def _signed_dist_circle(x: float, y: float, cx: float, cy: float, r: float) -> float:
    return math.hypot(x - cx, y - cy) - r


def _signed_dist_capsule(
    x: float, y: float, ax: float, ay: float, bx: float, by: float, r: float
) -> float:
    pax, pay = x - ax, y - ay
    bax, bay = bx - ax, by - ay
    denom = bax * bax + bay * bay
    h = max(0.0, min(1.0, (pax * bax + pay * bay) / denom)) if denom > 1e-9 else 0.0
    return math.hypot(pax - bax * h, pay - bay * h) - r


def _signed_dist_rounded_box(
    x: float, y: float, x0: float, x1: float, y0: float, y1: float, r: float
) -> float:
    """Negative inside rounded rectangle [x0, x1] x [y0, y1] with corner radius r."""
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    hx = max(0.0, 0.5 * (x1 - x0) - r)
    hy = max(0.0, 0.5 * (y1 - y0) - r)
    qx = abs(x - cx) - hx
    qy = abs(y - cy) - hy
    return math.hypot(max(qx, 0.0), max(qy, 0.0)) + min(max(qx, qy), 0.0) - r


def _smin(a: float, b: float, k: float = 1.6) -> float:
    """Polynomial smooth-minimum for graceful organic landscape path fillets."""
    h = max(k - abs(a - b), 0.0) / k
    return min(a, b) - 0.25 * h * h * k


def _smin_list(vals: Sequence[float], k: float = 1.6) -> float:
    res = vals[0]
    for v in vals[1:]:
        res = _smin(res, v, k)
    return res


# Surface classification signed-distance functions (negative = inside paved zone)
def paved_sdf(x: float, y: float) -> float:
    """Signed distance to the continuous navigable hardscape network.

    Balanced ~50% graceful curved granite promenades & focal plazas,
    ~50% lush sculpted garden rooms, shade groves, and terraced lawns.
    All intersections smoothly filleted, every passage >= 3.2 m clear width.
    """
    zones = [
        # 1. West Main Boulevard (4.8 m wide, X in [-10.4, -5.6])
        _signed_dist_rounded_box(x, y, -10.4, -5.6, -21.2, 20.6, 1.8),
        # 2. Origin Arrival Plaza (generous focal arrival court around (0, 0))
        _signed_dist_rounded_box(x, y, -7.8, 4.6, -4.2, 3.2, 1.5),
        # 3. East Colonnade Promenade (5.2 m wide + covered arcade under South Pavilion)
        _signed_dist_rounded_box(x, y, -2.5, 29.0, -6.7, 1.4, 1.2),
        # 4. Central Mirror Reflecting Pool Court (10.2 m wide court around pool at (2.6, 8.4))
        _signed_dist_rounded_box(x, y, -2.6, 7.6, 3.2, 13.8, 1.5),
        # 5. Sweeping Promenade Connector: Origin -> Mirror Pool Court
        _signed_dist_capsule(x, y, 0.5, 1.5, 1.2, 5.2, 2.3),
        # 6. Sweeping Upper Connector: Mirror Pool -> North Cultural Forecourt
        _signed_dist_capsule(x, y, 2.6, 12.6, 2.6, 16.8, 2.4),
        # 7. Scenic Diagonal Garden Walks: Mirror Pool <-> NE Cedar Pergola Terrace
        _signed_dist_capsule(x, y, 6.2, 12.8, 16.2, 13.4, 1.85),
        _signed_dist_capsule(x, y, 5.8, 2.4, 16.4, 7.2, 1.80),
        # 8. Northeast Cedar Pergola Terrace Deck
        _signed_dist_rounded_box(x, y, 15.6, 24.4, 7.2, 14.8, 1.4),
        # 9. Upper North Cultural Hall Forecourt (4.8 m wide)
        _signed_dist_rounded_box(x, y, -10.4, 29.0, 15.8, 20.6, 1.6),
        # 10. East Garden Loop Promenade (3.8 m wide)
        _signed_dist_rounded_box(x, y, 25.2, 29.0, -21.2, 20.6, 1.6),
        # 11. South Sunken Park Loop Walk (4.4 m wide — buffered from pavilion by lush lawn!)
        _signed_dist_rounded_box(x, y, -10.4, 29.0, -21.2, -16.8, 1.6),
        # 12. SW Pocket Passage weaving gracefully between Crescent Rain-Garden & South Pavilion
        _signed_dist_capsule(x, y, 1.2, -3.5, 1.2, -17.5, 1.95),
        # 13. SW Pocket Courtyard South Connector around Crescent Rain-Garden
        _signed_dist_capsule(x, y, -6.2, -14.2, 1.2, -14.2, 2.0),
    ]
    d = _smin_list(zones, k=1.4)

    # Smoothly connect SW arrival plaza completely around the Crescent Rain-Garden (-3.1, -9.5)
    # so the circular travertine planter sits cleanly in granite paving with zero awkward grass tails
    d_crescent_plaza = _signed_dist_circle(x, y, -3.1, -9.5, 5.1)
    d = _smin(d, d_crescent_plaza, k=1.4)

    # Carve signature SW Crescent Rain-Garden island (centered at (-3.1, -9.5), r=2.30 m)
    d_crescent_bed = _signed_dist_circle(x, y, -3.1, -9.5, 2.30)
    d = max(d, -d_crescent_bed)

    # Carve lush rounded-pill Garden Island separating West Blvd (-10.4..-5.6) from Mirror Pool Court (-2.6..7.6)
    d_west_island = _signed_dist_rounded_box(x, y, -5.2, -2.9, 4.6, 14.2, 1.05)
    d = max(d, -d_west_island)

    return d


def accent_travertine_sdf(x: float, y: float) -> float:
    """Warm cream travertine architectural accent plazas (flush with paving)."""
    accents = [
        # Origin arrival plaza carpet
        _signed_dist_rounded_box(x, y, -2.6, 3.2, -3.0, 2.2, 0.8),
        # Central Mirror Pool ceremonial surround
        _signed_dist_rounded_box(x, y, -1.2, 6.4, 4.4, 12.4, 0.8),
        # Northeast Pergola terrace deck
        _signed_dist_rounded_box(x, y, 16.0, 24.0, 7.6, 14.4, 0.8),
        # Upper North Cultural Hall forecourt carpet
        _signed_dist_rounded_box(x, y, -5.5, 13.5, 16.4, 20.2, 0.8),
        # Covered South Pavilion Colonnade floor
        _signed_dist_box(x, y, 3.2, 23.8, -6.8, -4.1),
    ]
    return min(accents)


def berm_offset(x: float, y: float) -> float:
    """Gentle sculpted earth mounds strictly inside enclosed lawn/garden beds.

    Always 0.0 on or within 0.50 m of any navigable paved walkway!
    """
    d_pave = paved_sdf(x, y)
    if d_pave <= 0.50:
        return 0.0
    blend = _smoothstep(0.50, 2.4, d_pave)

    mounds = 0.0
    # Crescent Rain-Garden sculpted rain-garden mound
    mounds += 0.32 * math.exp(-((x + 3.1) ** 2 + (y + 9.5) ** 2) / (1.6 ** 2))
    # West Courtyard Pill Lawn soft organic mound
    mounds += 0.24 * math.exp(-((x + 4.05) ** 2 / (1.3 ** 2) + (y - 9.4) ** 2 / (4.2 ** 2)))
    # Central-East terraced garden soft earth rise
    mounds += 0.36 * math.exp(-((x - 11.4) ** 2 / (3.8 ** 2) + (y - 8.8) ** 2 / (4.4 ** 2)))
    # Outer rolling park backdrop berms (smooth rounded bowl outside active park)
    d_park = _signed_dist_rounded_box(x, y, -11.2, 29.8, -22.0, 21.8, 4.0)
    if d_park > 0.0:
        mounds += 0.42 * _smoothstep(0.0, 6.5, d_park)
    return blend * mounds


def terrain_height(x: float, y: float) -> float:
    return walkable_height(x, y) + berm_offset(x, y)


def surface_kind(x: float, y: float) -> str:
    """Classify each ground triangle for crisp multi-material rendering."""
    d_pave = paved_sdf(x, y)
    if d_pave <= -0.28:
        if accent_travertine_sdf(x, y) <= 0.0:
            return "travertine"
        return "granite"
    if d_pave <= 0.08:
        return "basalt"
    return "lawn"


# ---------------------------------------------------------------------------
# 2. Procedural Seamless Architectural PBR Textures (512x512 PNGs)
# ---------------------------------------------------------------------------
def _make_noise(rng: np.random.Generator, size: int, scale: int) -> np.ndarray:
    small = rng.random((scale, scale), dtype=np.float32)
    img = Image.fromarray((small * 255).astype(np.uint8), mode="L")
    img = img.resize((size, size), resample=Image.Resampling.BICUBIC)
    return np.asarray(img, dtype=np.float32) / 255.0


def generate_textures(tex_dir: Path) -> None:
    tex_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(20261128)
    S = 512

    # 1) Honed Ashlar Light Granite Pavers (running bond stone slabs + grout joints)
    n1 = _make_noise(rng, S, 64)
    n2 = _make_noise(rng, S, 256)
    base = np.zeros((S, S, 3), dtype=np.float32)
    rows, cols = 8, 4
    rh, cw = S // rows, S // cols
    for r in range(rows):
        offset = (cw // 2) if (r % 2 == 1) else 0
        for c in range(-1, cols + 1):
            x0 = c * cw + offset
            y0 = r * rh
            tint = rng.uniform(-0.045, 0.045)
            warm = rng.uniform(-0.015, 0.020)
            col = np.array([0.74 + tint + warm, 0.73 + tint + 0.5 * warm, 0.69 + tint], dtype=np.float32)
            xs0, xs1 = max(0, x0), min(S, x0 + cw)
            ys0, ys1 = max(0, y0), min(S, y0 + rh)
            if xs1 > xs0 and ys1 > ys0:
                base[ys0:ys1, xs0:xs1] = col
    # Mineral grain
    grain = (n1 - 0.5) * 0.07 + (n2 - 0.5) * 0.06
    base = np.clip(base + grain[..., None], 0.0, 1.0)
    # Recessed mortar lines
    grout = np.array([0.48, 0.47, 0.44], dtype=np.float32)
    for r in range(rows):
        y = r * rh
        base[y : min(S, y + 3), :] = grout
        offset = (cw // 2) if (r % 2 == 1) else 0
        for c in range(cols + 1):
            x = (c * cw + offset) % S
            base[y : min(S, y + rh), x : min(S, x + 3)] = grout
    Image.fromarray((base * 255).astype(np.uint8)).save(tex_dir / "granite_paver.png")

    # 2) Warm Honed Travertine Plaza Stone (large-format creamy limestone slabs)
    n1 = _make_noise(rng, S, 48)
    n2 = _make_noise(rng, S, 192)
    trav = np.zeros((S, S, 3), dtype=np.float32)
    rows_t, cols_t = 4, 4
    rh_t, cw_t = S // rows_t, S // cols_t
    for r in range(rows_t):
        for c in range(cols_t):
            tint = rng.uniform(-0.035, 0.035)
            trav[r * rh_t : (r + 1) * rh_t, c * cw_t : (c + 1) * cw_t] = np.array(
                [0.83 + tint, 0.78 + tint * 0.9, 0.68 + tint * 0.8], dtype=np.float32
            )
    # Subtle travertine horizontal veining
    vein = _make_noise(rng, S, 16)
    vein = np.roll(vein, 7, axis=1)
    trav_noise = (n1 - 0.5) * 0.055 + (n2 - 0.5) * 0.035 + (vein - 0.5) * 0.04
    trav = np.clip(trav + trav_noise[..., None], 0.0, 1.0)
    grout_t = np.array([0.58, 0.54, 0.46], dtype=np.float32)
    for r in range(rows_t):
        trav[r * rh_t : r * rh_t + 3, :] = grout_t
    for c in range(cols_t):
        trav[:, c * cw_t : c * cw_t + 3] = grout_t
    Image.fromarray((trav * 255).astype(np.uint8)).save(tex_dir / "travertine_plaza.png")

    # 3) Honed Dark Basalt Trim & Coping Stone
    n1 = _make_noise(rng, S, 64)
    n2 = _make_noise(rng, S, 256)
    basalt = np.zeros((S, S, 3), dtype=np.float32)
    basalt[..., 0] = 0.25 + (n1 - 0.5) * 0.06 + (n2 - 0.5) * 0.05
    basalt[..., 1] = 0.27 + (n1 - 0.5) * 0.06 + (n2 - 0.5) * 0.05
    basalt[..., 2] = 0.29 + (n1 - 0.5) * 0.06 + (n2 - 0.5) * 0.05
    for i in range(0, S, 128):
        basalt[i : i + 2, :] *= 0.72
    Image.fromarray((np.clip(basalt, 0, 1) * 255).astype(np.uint8)).save(tex_dir / "basalt_trim.png")

    # 4) Subtropical Campus Meadow Turf (rich organic multi-tone green)
    n_macro = _make_noise(rng, S, 16)
    n_med = _make_noise(rng, S, 64)
    n_fine = _make_noise(rng, S, 256)
    lawn = np.zeros((S, S, 3), dtype=np.float32)
    lawn[..., 0] = 0.26 + (n_macro - 0.5) * 0.09 + (n_med - 0.5) * 0.07 + (n_fine - 0.5) * 0.08
    lawn[..., 1] = 0.43 + (n_macro - 0.5) * 0.11 + (n_med - 0.5) * 0.09 + (n_fine - 0.5) * 0.09
    lawn[..., 2] = 0.18 + (n_macro - 0.5) * 0.05 + (n_med - 0.5) * 0.05 + (n_fine - 0.5) * 0.05
    Image.fromarray((np.clip(lawn, 0, 1) * 255).astype(np.uint8)).save(tex_dir / "lawn_meadow.png")

    # 5) Warm Architectural Limestone / Travertine Wall Panels
    n1 = _make_noise(rng, S, 32)
    n2 = _make_noise(rng, S, 128)
    wall = np.zeros((S, S, 3), dtype=np.float32)
    wall[..., 0] = 0.82 + (n1 - 0.5) * 0.05 + (n2 - 0.5) * 0.03
    wall[..., 1] = 0.78 + (n1 - 0.5) * 0.05 + (n2 - 0.5) * 0.03
    wall[..., 2] = 0.70 + (n1 - 0.5) * 0.04 + (n2 - 0.5) * 0.03
    for y in range(0, S, 64):
        wall[y : y + 3, :] *= 0.80
    for x in range(0, S, 128):
        wall[:, x : x + 2] *= 0.86
    Image.fromarray((np.clip(wall, 0, 1) * 255).astype(np.uint8)).save(tex_dir / "travertine_wall.png")

    # 6) Fair-Faced Architectural Concrete
    n1 = _make_noise(rng, S, 32)
    n2 = _make_noise(rng, S, 192)
    conc = np.zeros((S, S, 3), dtype=np.float32)
    g = 0.67 + (n1 - 0.5) * 0.07 + (n2 - 0.5) * 0.04
    conc[..., 0] = g + 0.01
    conc[..., 1] = g + 0.005
    conc[..., 2] = g - 0.01
    for y in range(0, S, 128):
        conc[y : y + 2, :] *= 0.82
    for x in range(0, S, 128):
        conc[:, x : x + 2] *= 0.85
    # Subtle tie-rod dimples
    im_c = Image.fromarray((np.clip(conc, 0, 1) * 255).astype(np.uint8))
    draw = ImageDraw.Draw(im_c)
    for y in range(64, S, 128):
        for x in range(64, S, 128):
            draw.ellipse((x - 3, y - 3, x + 3, y + 3), fill=(120, 118, 114))
    im_c.save(tex_dir / "concrete_arch.png")

    # 7) Natural Warm Cedar Wood Slats
    y_idx = np.linspace(0, 1, S, dtype=np.float32)[:, None]
    x_idx = np.linspace(0, 1, S, dtype=np.float32)[None, :]
    grain_wave = np.sin(2.0 * math.pi * (y_idx * 18.0 + 0.15 * _make_noise(rng, S, 16))) * 0.04
    n_wood = (_make_noise(rng, S, 64) - 0.5) * 0.06
    wood = np.zeros((S, S, 3), dtype=np.float32)
    wood[..., 0] = 0.60 + grain_wave + n_wood
    wood[..., 1] = 0.39 + grain_wave * 0.75 + n_wood * 0.75
    wood[..., 2] = 0.21 + grain_wave * 0.45 + n_wood * 0.45
    for y in range(0, S, 42):
        wood[y : y + 3, :] *= 0.62
    Image.fromarray((np.clip(wood, 0, 1) * 255).astype(np.uint8)).save(tex_dir / "cedar_wood.png")

    # 8) Reflecting Pool Shimmering Teal Water
    w1 = _make_noise(rng, S, 24)
    w2 = _make_noise(rng, S, 64)
    caustic = np.maximum(0.0, 1.0 - np.abs(w1 - 0.5) * 6.0) ** 2
    water = np.zeros((S, S, 3), dtype=np.float32)
    water[..., 0] = 0.08 + 0.12 * caustic + (w2 - 0.5) * 0.04
    water[..., 1] = 0.35 + 0.18 * caustic + (w2 - 0.5) * 0.05
    water[..., 2] = 0.46 + 0.16 * caustic + (w2 - 0.5) * 0.05
    im_w = Image.fromarray((np.clip(water, 0, 1) * 255).astype(np.uint8))
    im_w = im_w.filter(ImageFilter.GaussianBlur(radius=1.2))
    im_w.save(tex_dir / "water_pool.png")

    # 9) High-Resolution 2048x2048 Anti-Aliased Composite Terrain Albedo Map!
    # Eliminates all mesh-grid sawtooth edges on curved & diagonal walkways/borders!
    print("Baking 2048x2048 anti-aliased composite terrain albedo map...")
    W_TEX, H_TEX = 2048, 2048
    t_granite = np.asarray(Image.open(tex_dir / "granite_paver.png"), dtype=np.float32) / 255.0
    t_trav = np.asarray(Image.open(tex_dir / "travertine_plaza.png"), dtype=np.float32) / 255.0
    t_basalt = np.asarray(Image.open(tex_dir / "basalt_trim.png"), dtype=np.float32) / 255.0
    t_lawn = np.asarray(Image.open(tex_dir / "lawn_meadow.png"), dtype=np.float32) / 255.0

    # Vectorized world coordinates for every pixel (note: image row 0 = top = v=1 = WORLD_Y_MAX)
    u_lin = np.linspace(0.0, 1.0, W_TEX, dtype=np.float32)
    v_lin = np.linspace(1.0, 0.0, H_TEX, dtype=np.float32)
    WX = WORLD_X_MIN + u_lin[None, :] * (WORLD_X_MAX - WORLD_X_MIN)
    WY = WORLD_Y_MIN + v_lin[:, None] * (WORLD_Y_MAX - WORLD_Y_MIN)

    # Vectorized SDF helpers (same exact analytical shapes as paved_sdf & accent_travertine_sdf!)
    def v_rbox(x0, x1, y0, y1, r):
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        hx, hy = max(0.0, 0.5 * (x1 - x0) - r), max(0.0, 0.5 * (y1 - y0) - r)
        qx = np.abs(WX - cx) - hx
        qy = np.abs(WY - cy) - hy
        return np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0)) + np.minimum(np.maximum(qx, qy), 0.0) - r

    def v_caps(ax, ay, bx, by, r):
        pax, pay = WX - ax, WY - ay
        bax, bay = bx - ax, by - ay
        denom = bax * bax + bay * bay
        h = np.clip((pax * bax + pay * bay) / denom, 0.0, 1.0)
        return np.hypot(pax - bax * h, pay - bay * h) - r

    def v_smin(a, b, k=1.4):
        h = np.maximum(k - np.abs(a - b), 0.0) / k
        return np.minimum(a, b) - 0.25 * h * h * k

    v_zones = [
        v_rbox(-10.4, -5.6, -21.2, 20.6, 1.8),
        v_rbox(-7.8, 4.6, -4.2, 3.2, 1.5),
        v_rbox(-2.5, 29.0, -6.7, 1.4, 1.2),
        v_rbox(-2.6, 7.6, 3.2, 13.8, 1.5),
        v_caps(0.5, 1.5, 1.2, 5.2, 2.3),
        v_caps(2.6, 12.6, 2.6, 16.8, 2.4),
        v_caps(6.2, 12.8, 16.2, 13.4, 1.85),
        v_caps(5.8, 2.4, 16.4, 7.2, 1.80),
        v_rbox(15.6, 24.4, 7.2, 14.8, 1.4),
        v_rbox(-10.4, 29.0, 15.8, 20.6, 1.6),
        v_rbox(25.2, 29.0, -21.2, 20.6, 1.6),
        v_rbox(-10.4, 29.0, -21.2, -16.8, 1.6),
        v_caps(1.2, -3.5, 1.2, -17.5, 1.95),
        v_caps(-6.2, -14.2, 1.2, -14.2, 2.0),
    ]
    d_pave = v_zones[0]
    for vz in v_zones[1:]:
        d_pave = v_smin(d_pave, vz, 1.4)
    d_pave = v_smin(d_pave, np.hypot(WX + 3.1, WY + 9.5) - 5.1, 1.4)
    d_pave = np.maximum(d_pave, -(np.hypot(WX + 3.1, WY + 9.5) - 2.30))
    d_pave = np.maximum(d_pave, -v_rbox(-5.2, -2.9, 4.6, 14.2, 1.05))

    d_acc = np.minimum.reduce([
        v_rbox(-2.6, 3.2, -3.0, 2.2, 0.8),
        v_rbox(-1.2, 6.4, 4.4, 12.4, 0.8),
        v_rbox(16.0, 24.0, 7.6, 14.4, 0.8),
        v_rbox(-5.5, 13.5, 16.4, 20.2, 0.8),
        v_rbox(3.2, 23.8, -6.8, -4.1, 0.05),
    ])

    def sample_tiled(tex, scale_m):
        ix = (np.floor((WX / scale_m) * S).astype(np.int64)) % S
        iy = (np.floor((WY / scale_m) * S).astype(np.int64)) % S
        return tex[iy, ix]

    c_gran = sample_tiled(t_granite, 2.4)
    c_trav = sample_tiled(t_trav, 3.2)
    c_basa = sample_tiled(t_basalt, 2.0)
    c_lawn = sample_tiled(t_lawn, 6.5)

    def v_ss(e0, e1, val):
        t = np.clip((val - e0) / (e1 - e0), 0.0, 1.0)
        return t * t * (3.0 - 2.0 * t)

    # Anti-aliased blending: granite <-> travertine plaza carpets (with crisp 12cm basalt inlay frame!)
    w_trav = 1.0 - v_ss(-0.04, 0.04, d_acc)
    w_acc_frame = v_ss(-0.14, -0.08, d_acc) * (1.0 - v_ss(0.02, 0.08, d_acc))
    pave_col = c_gran * (1.0 - w_trav[..., None]) + c_trav * w_trav[..., None]
    pave_col = pave_col * (1.0 - 0.65 * w_acc_frame[..., None]) + c_basa * (0.65 * w_acc_frame[..., None])

    # Crisp 26 cm honed basalt curb border between paving and lush lawn!
    w_basalt = v_ss(-0.28, -0.22, d_pave) * (1.0 - v_ss(0.02, 0.08, d_pave))
    w_lawn = v_ss(0.02, 0.08, d_pave)
    comp = pave_col * (1.0 - w_lawn[..., None]) + c_lawn * w_lawn[..., None]
    comp = comp * (1.0 - w_basalt[..., None]) + c_basa * w_basalt[..., None]

    # Subtle ambient occlusion shadow darkening right along lawn/curb seam
    ao = 1.0 - 0.14 * np.exp(-((d_pave - 0.06) / 0.16) ** 2)
    comp = np.clip(comp * ao[..., None], 0.0, 1.0)
    Image.fromarray((comp * 255).astype(np.uint8)).save(tex_dir / "terrain_master_albedo.png")


# ---------------------------------------------------------------------------
# 3. OBJ Mesh Builders (Terrain, Curved Crescent Wall, Sculptural Trees)
# ---------------------------------------------------------------------------
def write_obj(
    path: Path,
    verts: Sequence[Tuple[float, float, float]],
    uvs: Sequence[Tuple[float, float]],
    normals: Sequence[Tuple[float, float, float]],
    faces: Sequence[Tuple[int, int, int]],
) -> None:
    """Write a clean Wavefront OBJ with per-vertex positions, UVs, and normals."""
    lines = ["# Generated by generate_terrace_courtyard.py\n"]
    for vx, vy, vz in verts:
        lines.append(f"v {vx:.5f} {vy:.5f} {vz:.5f}\n")
    for u, v in uvs:
        lines.append(f"vt {u:.5f} {v:.5f}\n")
    for nx, ny, nz in normals:
        lines.append(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n")
    for i0, i1, i2 in faces:
        a, b, c = i0 + 1, i1 + 1, i2 + 1
        lines.append(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n")
    path.write_text("".join(lines), encoding="utf-8")


def generate_terrain_meshes(mesh_dir: Path) -> None:
    """Generate smooth continuous 3D collision mesh + 4 textured visual layer meshes.

    Grid spacing 0.40 m gives silky-smooth wheel rolling over all slopes & berms
    (~181 x 161 vertices, ~58k total triangles — super fast in Ogre2 & Bullet/DART).
    """
    mesh_dir.mkdir(parents=True, exist_ok=True)
    step = 0.40
    nx = int(round((WORLD_X_MAX - WORLD_X_MIN) / step)) + 1
    ny = int(round((WORLD_Y_MAX - WORLD_Y_MIN) / step)) + 1

    xs = np.linspace(WORLD_X_MIN, WORLD_X_MAX, nx)
    ys = np.linspace(WORLD_Y_MIN, WORLD_Y_MAX, ny)

    Z = np.zeros((ny, nx), dtype=np.float64)
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            Z[j, i] = terrain_height(float(x), float(y))

    # Central-difference smooth vertex normals
    dZdx = np.gradient(Z, step, axis=1)
    dZdy = np.gradient(Z, step, axis=0)
    NX = -dZdx
    NY = -dZdy
    NZ = np.ones_like(Z)
    norm_len = np.sqrt(NX * NX + NY * NY + NZ * NZ)
    NX /= norm_len
    NY /= norm_len
    NZ /= norm_len

    # Build unified smooth mesh (exact 0..1 normalized UVs matching terrain_master_albedo.png!)
    all_verts: List[Tuple[float, float, float]] = []
    all_uvs: List[Tuple[float, float]] = []
    all_norms: List[Tuple[float, float, float]] = []
    x_span = WORLD_X_MAX - WORLD_X_MIN
    y_span = WORLD_Y_MAX - WORLD_Y_MIN
    for j in range(ny):
        v_coord = float((ys[j] - WORLD_Y_MIN) / y_span)
        for i in range(nx):
            u_coord = float((xs[i] - WORLD_X_MIN) / x_span)
            all_verts.append((float(xs[i]), float(ys[j]), float(Z[j, i])))
            all_uvs.append((u_coord, v_coord))
            all_norms.append((float(NX[j, i]), float(NY[j, i]), float(NZ[j, i])))

    coll_faces: List[Tuple[int, int, int]] = []
    for j in range(ny - 1):
        for i in range(nx - 1):
            v00 = j * nx + i
            v10 = j * nx + (i + 1)
            v01 = (j + 1) * nx + i
            v11 = (j + 1) * nx + (i + 1)
            coll_faces.append((v00, v10, v11))
            coll_faces.append((v00, v11, v01))

    write_obj(mesh_dir / "terrain_collision.obj", all_verts, all_uvs, all_norms, coll_faces)
    # Remove legacy split visual meshes if present
    for old_name in ("terrain_granite.obj", "terrain_travertine.obj", "terrain_basalt.obj", "terrain_lawn.obj"):
        old_p = mesh_dir / old_name
        if old_p.exists():
            old_p.unlink()


def _extrude_arc_ring(
    cx: float,
    cy: float,
    r_inner: float,
    r_outer: float,
    theta0: float,
    theta1: float,
    z_bot_fn: Callable[[float, float], float],
    z_top_fn: Callable[[float, float], float],
    segments: int = 28,
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float]], List[Tuple[float, float, float]], List[Tuple[int, int, int]]]:
    """Build a watertight curved masonry/timber arc mesh following terrain elevation."""
    verts: List[Tuple[float, float, float]] = []
    uvs: List[Tuple[float, float]] = []
    norms: List[Tuple[float, float, float]] = []
    faces: List[Tuple[int, int, int]] = []

    def add_quad(p0, p1, p2, p3, u0, u1, v0, v1):
        # Compute flat/clean outward normal
        a = np.array(p1) - np.array(p0)
        b = np.array(p2) - np.array(p0)
        n = np.cross(a, b)
        ln = float(np.linalg.norm(n))
        n_tup = (float(n[0] / ln), float(n[1] / ln), float(n[2] / ln)) if ln > 1e-9 else (0.0, 0.0, 1.0)
        base = len(verts)
        for p, uv in zip((p0, p1, p2, p3), ((u0, v0), (u1, v0), (u1, v1), (u0, v1))):
            verts.append(p)
            uvs.append(uv)
            norms.append(n_tup)
        faces.append((base, base + 1, base + 2))
        faces.append((base, base + 2, base + 3))

    thetas = [theta0 + (theta1 - theta0) * k / segments for k in range(segments + 1)]
    pts = []
    for th in thetas:
        ct, st = math.cos(th), math.sin(th)
        xi, yi = cx + r_inner * ct, cy + r_inner * st
        xo, yo = cx + r_outer * ct, cy + r_outer * st
        pts.append((
            (xi, yi, z_bot_fn(xi, yi)),
            (xo, yo, z_bot_fn(xo, yo)),
            (xo, yo, z_top_fn(xo, yo)),
            (xi, yi, z_top_fn(xi, yi)),
            th * r_outer,
        ))

    for k in range(segments):
        ib0, ob0, ot0, it0, s0 = pts[k]
        ib1, ob1, ot1, it1, s1 = pts[k + 1]
        # Outer face
        add_quad(ob0, ob1, ot1, ot0, s0 / 2.0, s1 / 2.0, 0.0, 0.5)
        # Inner face
        add_quad(ib1, ib0, it0, it1, s1 / 2.0, s0 / 2.0, 0.0, 0.5)
        # Top cap
        add_quad(ot0, ot1, it1, it0, s0 / 2.0, s1 / 2.0, 0.0, 0.4)
        # Bottom cap
        add_quad(ib0, ib1, ob1, ob0, s0 / 2.0, s1 / 2.0, 0.0, 0.4)

    # Start & end caps
    ib0, ob0, ot0, it0, _ = pts[0]
    add_quad(ib0, ob0, ot0, it0, 0.0, 0.4, 0.0, 0.5)
    ib1, ob1, ot1, it1, _ = pts[-1]
    add_quad(ob1, ib1, it1, ot1, 0.0, 0.4, 0.0, 0.5)
    return verts, uvs, norms, faces


def generate_crescent_meshes(mesh_dir: Path) -> None:
    """Generate the signature SW curved limestone planter wall & curved cedar bench."""
    cx, cy = -3.1, -9.5
    # Full sculptural ring planter curb enclosing the crescent rain-garden
    v, u, n, f = _extrude_arc_ring(
        cx, cy,
        r_inner=2.10, r_outer=2.45,
        theta0=0.0, theta1=2.0 * math.pi,
        z_bot_fn=lambda x, y: walkable_height(x, y) - 0.35,
        z_top_fn=lambda x, y: walkable_height(x, y) + 0.46,
        segments=36,
    )
    write_obj(mesh_dir / "crescent_wall.obj", v, u, n, f)

    # Dark basalt bevel coping cap
    v, u, n, f = _extrude_arc_ring(
        cx, cy,
        r_inner=2.06, r_outer=2.49,
        theta0=0.0, theta1=2.0 * math.pi,
        z_bot_fn=lambda x, y: walkable_height(x, y) + 0.46,
        z_top_fn=lambda x, y: walkable_height(x, y) + 0.52,
        segments=36,
    )
    write_obj(mesh_dir / "crescent_coping.obj", v, u, n, f)

    # Sweeping curved cedar timber bench cantilevered along the east/north promenade arc!
    v, u, n, f = _extrude_arc_ring(
        cx, cy,
        r_inner=2.45, r_outer=2.88,
        theta0=-0.50, theta1=1.40,
        z_bot_fn=lambda x, y: walkable_height(x, y) + 0.38,
        z_top_fn=lambda x, y: walkable_height(x, y) + 0.46,
        segments=24,
    )
    write_obj(mesh_dir / "crescent_bench.obj", v, u, n, f)


def _icosphere_cluster(
    spheres: Sequence[Tuple[float, float, float, float, float, float]],
    subdiv_lat: int = 8,
    subdiv_lon: int = 12,
    seed: int = 1,
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float]], List[Tuple[float, float, float]], List[Tuple[int, int, int]]]:
    """Generate organic multi-lobed sculpted foliage mesh (asymmetric ellipsoids with gentle organic bump)."""
    rng = np.random.default_rng(seed)
    verts: List[Tuple[float, float, float]] = []
    uvs: List[Tuple[float, float]] = []
    norms: List[Tuple[float, float, float]] = []
    faces: List[Tuple[int, int, int]] = []

    for cx, cy, cz, rx, ry, rz in spheres:
        base = len(verts)
        # Deterministic organic harmonic perturbation per lobe
        ph1, ph2 = float(rng.uniform(0, 6.28)), float(rng.uniform(0, 6.28))
        for j in range(subdiv_lat + 1):
            v = j / subdiv_lat
            phi = math.pi * (v - 0.5)
            cp, sp = math.cos(phi), math.sin(phi)
            for i in range(subdiv_lon + 1):
                u = i / subdiv_lon
                theta = 2.0 * math.pi * u
                ct, st = math.cos(theta), math.sin(theta)
                bump = 1.0 + 0.08 * math.sin(3 * theta + ph1) * cp + 0.06 * math.cos(2 * phi + ph2)
                px = cx + rx * bump * cp * ct
                py = cy + ry * bump * cp * st
                pz = cz + rz * bump * sp
                nx, ny, nz = cp * ct / rx, cp * st / ry, sp / rz
                ln = math.hypot(nx, ny, nz)
                verts.append((px, py, pz))
                uvs.append((u, v))
                norms.append((nx / ln, ny / ln, nz / ln))

        stride = subdiv_lon + 1
        for j in range(subdiv_lat):
            for i in range(subdiv_lon):
                a = base + j * stride + i
                b = a + 1
                c = a + stride
                d = c + 1
                faces.append((a, b, d))
                faces.append((a, d, c))
    return verts, uvs, norms, faces


def _tapered_branch_mesh(
    segments_list: Sequence[Tuple[Tuple[float, float, float], Tuple[float, float, float], float, float]],
    sides: int = 10,
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float]], List[Tuple[float, float, float]], List[Tuple[int, int, int]]]:
    """Generate organic tapered trunk + forked limbs mesh."""
    verts: List[Tuple[float, float, float]] = []
    uvs: List[Tuple[float, float]] = []
    norms: List[Tuple[float, float, float]] = []
    faces: List[Tuple[int, int, int]] = []

    for p0, p1, r0, r1 in segments_list:
        a = np.array(p0, dtype=np.float64)
        b = np.array(p1, dtype=np.float64)
        axis = b - a
        length = float(np.linalg.norm(axis))
        if length < 1e-6:
            continue
        w = axis / length
        ref = np.array([1.0, 0.0, 0.0]) if abs(w[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
        u = np.cross(w, ref)
        u /= np.linalg.norm(u)
        v = np.cross(w, u)

        base = len(verts)
        for ring_idx, (center, rad, tv) in enumerate(((a, r0, 0.0), (b, r1, length))):
            for k in range(sides + 1):
                ang = 2.0 * math.pi * k / sides
                d = math.cos(ang) * u + math.sin(ang) * v
                pt = center + rad * d
                verts.append((float(pt[0]), float(pt[1]), float(pt[2])))
                uvs.append((k / sides, tv))
                norms.append((float(d[0]), float(d[1]), float(d[2])))

        stride = sides + 1
        for k in range(sides):
            i0 = base + k
            i1 = base + k + 1
            i2 = base + stride + k + 1
            i3 = base + stride + k
            faces.append((i0, i1, i2))
            faces.append((i0, i2, i3))
    return verts, uvs, norms, faces


def generate_tree_and_sculpture_meshes(mesh_dir: Path) -> None:
    """Create 3 architectural tree species + minimalist reflecting pool bronze sculpture."""
    # Species A: Broad Lingnan Camphor / Banyan Shade Tree (5.2 m tall)
    trunk_a = [
        ((0.0, 0.0, -0.35), (0.04, 0.02, 2.05), 0.24, 0.16),
        ((0.04, 0.02, 1.85), (0.65, 0.35, 3.10), 0.13, 0.07),
        ((0.04, 0.02, 1.95), (-0.60, 0.40, 3.05), 0.12, 0.06),
        ((0.04, 0.02, 1.90), (-0.15, -0.68, 3.15), 0.12, 0.06),
        ((0.04, 0.02, 2.00), (0.18, 0.10, 3.45), 0.11, 0.06),
    ]
    write_obj(mesh_dir / "tree_camphor_trunk.obj", *_tapered_branch_mesh(trunk_a, 10))
    crown_a = [
        (0.0, 0.0, 3.65, 1.65, 1.55, 1.05),
        (0.95, 0.45, 3.35, 1.15, 1.05, 0.82),
        (-0.90, 0.52, 3.40, 1.20, 1.10, 0.85),
        (-0.25, -0.95, 3.30, 1.15, 1.05, 0.78),
        (0.55, -0.75, 3.55, 0.95, 0.90, 0.72),
        (0.15, 0.25, 4.45, 1.05, 1.00, 0.75),
    ]
    write_obj(mesh_dir / "tree_camphor_crown.obj", *_icosphere_cluster(crown_a, 8, 12, seed=11))

    # Species B: Sculptural Multi-Stem Ornamental Maple / Bauhinia (3.8 m tall)
    trunk_b = [
        ((0.0, 0.0, -0.35), (0.35, 0.18, 1.85), 0.13, 0.07),
        ((0.0, 0.0, -0.35), (-0.32, 0.28, 1.75), 0.12, 0.06),
        ((0.0, 0.0, -0.35), (-0.05, -0.35, 1.95), 0.11, 0.06),
        ((0.35, 0.18, 1.75), (0.85, 0.45, 2.65), 0.07, 0.035),
        ((-0.32, 0.28, 1.65), (-0.82, 0.55, 2.55), 0.065, 0.035),
    ]
    write_obj(mesh_dir / "tree_ornamental_trunk.obj", *_tapered_branch_mesh(trunk_b, 8))
    crown_b = [
        (0.68, 0.38, 2.85, 1.05, 0.95, 0.58),
        (-0.68, 0.48, 2.72, 1.00, 0.92, 0.55),
        (-0.10, -0.55, 2.75, 0.92, 0.88, 0.55),
        (0.08, 0.12, 3.35, 0.95, 0.90, 0.52),
    ]
    write_obj(mesh_dir / "tree_ornamental_crown.obj", *_icosphere_cluster(crown_b, 7, 10, seed=29))

    # Minimalist Brushed-Bronze Water Court Torus-Ring Sculpture (1.75 m diameter ring)
    verts, uvs, norms, faces = [], [], [], []
    R, r = 0.78, 0.105
    n_u, n_v = 32, 14
    for i in range(n_u + 1):
        u = 2.0 * math.pi * i / n_u
        cu, su = math.cos(u), math.sin(u)
        for j in range(n_v + 1):
            v = 2.0 * math.pi * j / n_v
            cv, sv = math.cos(v), math.sin(v)
            # Upright sculptural ring in X-Z plane with subtle organic twist
            rad = R + r * cv
            px = rad * cu
            py = r * sv + 0.08 * math.sin(u)
            pz = rad * su + R + 0.18
            nx, ny, nz = cv * cu, sv, cv * su
            ln = math.hypot(nx, ny, nz)
            verts.append((px, py, pz))
            uvs.append((i / n_u, j / n_v))
            norms.append((nx / ln, ny / ln, nz / ln))
    stride = n_v + 1
    for i in range(n_u):
        for j in range(n_v):
            a = i * stride + j
            b = a + 1
            c = a + stride
            d = c + 1
            faces.append((a, c, d))
            faces.append((a, d, b))
    write_obj(mesh_dir / "bronze_ring_sculpture.obj", verts, uvs, norms, faces)

    # Organic Ruffled Multi-Lobe Shrub Cluster (replaces smooth primitive spheres!)
    shrub_lobes = [
        (0.00, 0.00, 0.34, 0.62, 0.56, 0.42),
        (0.38, 0.22, 0.28, 0.44, 0.42, 0.32),
        (-0.36, 0.24, 0.30, 0.46, 0.40, 0.34),
        (0.18, -0.36, 0.26, 0.42, 0.40, 0.30),
        (-0.26, -0.28, 0.25, 0.38, 0.38, 0.28),
        (0.05, 0.08, 0.54, 0.36, 0.34, 0.26),
    ]
    write_obj(mesh_dir / "shrub_cluster.obj", *_icosphere_cluster(shrub_lobes, 6, 10, seed=73))

    # Sculpted Angular Natural Basalt Landscape Boulder (replaces round boulder spheres!)
    boulder_lobes = [
        (0.00, 0.00, 0.26, 0.72, 0.54, 0.42),
        (0.28, -0.12, 0.22, 0.44, 0.38, 0.34),
    ]
    write_obj(mesh_dir / "boulder_natural.obj", *_icosphere_cluster(boulder_lobes, 4, 7, seed=41))


# ---------------------------------------------------------------------------
# 4. SDF World Composition Helpers
# ---------------------------------------------------------------------------
def _el(parent: ET.Element, tag: str, text: str | None = None, **attrib: str) -> ET.Element:
    e = ET.SubElement(parent, tag, attrib)
    if text is not None:
        e.text = text
    return e


def _mat_pbr(
    parent: ET.Element,
    rgba: Tuple[float, float, float, float],
    roughness: float = 0.78,
    metalness: float = 0.02,
    albedo_tex: str | None = None,
    emissive: Tuple[float, float, float, float] | None = None,
    specular: Tuple[float, float, float, float] | None = None,
) -> ET.Element:
    m = _el(parent, "material")
    if albedo_tex:
        _el(m, "ambient", "0.88 0.88 0.88 1")
        _el(m, "diffuse", "0.96 0.96 0.96 1")
    else:
        s = f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}"
        _el(m, "ambient", s)
        _el(m, "diffuse", s)
    if specular:
        _el(m, "specular", f"{specular[0]:.3f} {specular[1]:.3f} {specular[2]:.3f} {specular[3]:.3f}")
    if emissive:
        _el(m, "emissive", f"{emissive[0]:.3f} {emissive[1]:.3f} {emissive[2]:.3f} {emissive[3]:.3f}")
    pbr = _el(m, "pbr")
    metal = _el(pbr, "metal")
    if albedo_tex:
        _el(metal, "albedo_map", f"{PKG_URI_PREFIX}/textures/{albedo_tex}")
    _el(metal, "roughness", f"{roughness:.3f}")
    _el(metal, "metalness", f"{metalness:.3f}")
    return m


def _add_box(
    model: ET.Element,
    name: str,
    pose: Tuple[float, float, float, float, float, float],
    size: Tuple[float, float, float],
    rgba: Tuple[float, float, float, float],
    collide: bool = True,
    roughness: float = 0.78,
    metalness: float = 0.02,
    albedo_tex: str | None = None,
    emissive: Tuple[float, float, float, float] | None = None,
    specular: Tuple[float, float, float, float] | None = None,
) -> None:
    link = _el(model, "link", name=name)
    pose_str = " ".join(f"{v:.4f}" for v in pose)
    size_str = " ".join(f"{v:.4f}" for v in size)
    if collide:
        c = _el(link, "collision", name="c")
        _el(c, "pose", pose_str)
        _el(_el(_el(c, "geometry"), "box"), "size", size_str)
    v = _el(link, "visual", name="v")
    _el(v, "pose", pose_str)
    _el(_el(_el(v, "geometry"), "box"), "size", size_str)
    _mat_pbr(v, rgba, roughness=roughness, metalness=metalness, albedo_tex=albedo_tex, emissive=emissive, specular=specular)


def _add_cyl(
    model: ET.Element,
    name: str,
    pose: Tuple[float, float, float, float, float, float],
    radius: float,
    length: float,
    rgba: Tuple[float, float, float, float],
    collide: bool = True,
    visual: bool = True,
    roughness: float = 0.72,
    metalness: float = 0.05,
    albedo_tex: str | None = None,
    emissive: Tuple[float, float, float, float] | None = None,
) -> None:
    link = _el(model, "link", name=name)
    pose_str = " ".join(f"{v:.4f}" for v in pose)
    if collide:
        c = _el(link, "collision", name="c")
        _el(c, "pose", pose_str)
        cyl = _el(_el(c, "geometry"), "cylinder")
        _el(cyl, "radius", f"{radius:.4f}")
        _el(cyl, "length", f"{length:.4f}")
    if visual:
        v = _el(link, "visual", name="v")
        _el(v, "pose", pose_str)
        cyl = _el(_el(v, "geometry"), "cylinder")
        _el(cyl, "radius", f"{radius:.4f}")
        _el(cyl, "length", f"{length:.4f}")
        _mat_pbr(v, rgba, roughness=roughness, metalness=metalness, albedo_tex=albedo_tex, emissive=emissive)


def _add_sphere(
    model: ET.Element,
    name: str,
    pose: Tuple[float, float, float, float, float, float],
    radius: float,
    rgba: Tuple[float, float, float, float],
    collide: bool = False,
    roughness: float = 0.90,
) -> None:
    link = _el(model, "link", name=name)
    pose_str = " ".join(f"{v:.4f}" for v in pose)
    if collide:
        c = _el(link, "collision", name="c")
        _el(c, "pose", pose_str)
        _el(_el(_el(c, "geometry"), "sphere"), "radius", f"{radius:.4f}")
    v = _el(link, "visual", name="v")
    _el(v, "pose", pose_str)
    _el(_el(_el(v, "geometry"), "sphere"), "radius", f"{radius:.4f}")
    _mat_pbr(v, rgba, roughness=roughness, metalness=0.0)


def _add_mesh_link(
    model: ET.Element,
    name: str,
    mesh_file: str,
    pose: Tuple[float, float, float, float, float, float],
    rgba: Tuple[float, float, float, float],
    scale: Tuple[float, float, float] = (1.0, 1.0, 1.0),
    collide: bool = False,
    roughness: float = 0.78,
    metalness: float = 0.02,
    albedo_tex: str | None = None,
) -> None:
    link = _el(model, "link", name=name)
    pose_str = " ".join(f"{v:.4f}" for v in pose)
    scale_str = " ".join(f"{v:.4f}" for v in scale)
    uri = f"{PKG_URI_PREFIX}/meshes/{mesh_file}"
    if collide:
        c = _el(link, "collision", name="c")
        _el(c, "pose", pose_str)
        m = _el(_el(c, "geometry"), "mesh")
        _el(m, "uri", uri)
        _el(m, "scale", scale_str)
    v = _el(link, "visual", name="v")
    _el(v, "pose", pose_str)
    m = _el(_el(v, "geometry"), "mesh")
    _el(m, "uri", uri)
    _el(m, "scale", scale_str)
    _mat_pbr(v, rgba, roughness=roughness, metalness=metalness, albedo_tex=albedo_tex)


def _footprint_min_z(cx: float, cy: float, sx: float, sy: float, yaw: float = 0.0) -> float:
    c, s = math.cos(yaw), math.sin(yaw)
    zs = []
    for dx in (-0.5 * sx, 0.0, 0.5 * sx):
        for dy in (-0.5 * sy, 0.0, 0.5 * sy):
            wx = cx + c * dx - s * dy
            wy = cy + s * dx + c * dy
            zs.append(terrain_height(wx, wy))
    return min(zs)


def _footprint_max_z(cx: float, cy: float, sx: float, sy: float, yaw: float = 0.0) -> float:
    c, s = math.cos(yaw), math.sin(yaw)
    zs = []
    for dx in (-0.5 * sx, 0.0, 0.5 * sx):
        for dy in (-0.5 * sy, 0.0, 0.5 * sy):
            wx = cx + c * dx - s * dy
            wy = cy + s * dx + c * dy
            zs.append(terrain_height(wx, wy))
    return max(zs)


# ---------------------------------------------------------------------------
# 5. Architectural & Landscape Builders
# ---------------------------------------------------------------------------
# Cohesive Lingnan contemporary palette
COL_TRAVERTINE = (0.83, 0.78, 0.69, 1.0)
COL_CONCRETE = (0.69, 0.68, 0.65, 1.0)
COL_BASALT = (0.25, 0.27, 0.29, 1.0)
COL_BRONZE = (0.24, 0.21, 0.18, 1.0)
COL_BRASS = (0.72, 0.56, 0.30, 1.0)
COL_CEDAR = (0.58, 0.37, 0.20, 1.0)
COL_GLASS = (0.14, 0.31, 0.38, 1.0)
COL_SOFFIT = (0.62, 0.42, 0.24, 1.0)
COL_ROOF = (0.22, 0.24, 0.26, 1.0)
COL_BARK = (0.31, 0.22, 0.15, 1.0)
COL_FOLIAGE_DARK = (0.17, 0.36, 0.19, 1.0)
COL_FOLIAGE_MID = (0.23, 0.44, 0.22, 1.0)
COL_FOLIAGE_SPRING = (0.31, 0.51, 0.25, 1.0)
COL_BLOSSOM_CORAL = (0.74, 0.42, 0.42, 1.0)
COL_BLOSSOM_MAPLE = (0.70, 0.36, 0.24, 1.0)
COL_SHRUB_SAGE = (0.24, 0.39, 0.23, 1.0)
COL_SHRUB_FLOWER = (0.64, 0.33, 0.42, 1.0)
COL_SHRUB_GOLD = (0.58, 0.56, 0.28, 1.0)
COL_TERRACOTTA = (0.66, 0.34, 0.22, 1.0)


def build_world_sdf(out_sdf: Path) -> None:
    sdf = ET.Element("sdf", version="1.8")
    # Keep world name "campus" so existing bridge.yaml (/world/campus/clock) works seamlessly
    world = _el(sdf, "world", name="campus")

    # Physics & Gazebo Harmonic plugins (matched to campus.sdf)
    physics = _el(world, "physics", name="fast", type="ignored")
    _el(physics, "max_step_size", "0.001")
    _el(physics, "real_time_factor", "1.0")
    _el(physics, "real_time_update_rate", "1000")

    for fname, cname in [
        ("gz-sim-physics-system", "gz::sim::systems::Physics"),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
    ]:
        _el(world, "plugin", filename=fname, name=cname)
    sensors = _el(world, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors")
    _el(sensors, "render_engine", "ogre2")
    _el(world, "plugin", filename="gz-sim-imu-system", name="gz::sim::systems::Imu")
    _el(world, "plugin", filename="gz-sim-navsat-system", name="gz::sim::systems::NavSat")

    # Shenzhen campus WGS84 reference (matching real hardware coordinates!)
    sc = _el(world, "spherical_coordinates")
    _el(sc, "surface_model", "EARTH_WGS84")
    _el(sc, "world_frame_orientation", "ENU")
    _el(sc, "latitude_deg", "22.5892")
    _el(sc, "longitude_deg", "113.9746")
    _el(sc, "elevation", "32.0")
    _el(sc, "heading_deg", "0.0")

    _el(world, "plugin", filename="kinematic_drive", name="autowheel::KinematicDrive")

    # Warm late-morning subtropical daylight + soft sky shadows
    scene = _el(world, "scene")
    _el(scene, "ambient", "0.46 0.49 0.53 1")
    _el(scene, "background", "0.62 0.77 0.90 1")
    _el(scene, "shadows", "true")
    _el(_el(scene, "sky"), "time", "9.5")

    sun = _el(world, "light", type="directional", name="sun")
    _el(sun, "cast_shadows", "true")
    _el(sun, "pose", "0 0 30 0 0 0")
    _el(sun, "diffuse", "0.98 0.93 0.84 1")
    _el(sun, "specular", "0.42 0.40 0.36 1")
    _el(sun, "direction", "-0.42 0.32 -0.85")

    # -----------------------------------------------------------------------
    # 1. Sculpted Continuous 3D Ground Terrain (Collision + 4 PBR Visual Layers)
    # -----------------------------------------------------------------------
    terrain = _el(world, "model", name="sculpted_terrain")
    _el(terrain, "static", "true")
    tlink = _el(terrain, "link", name="ground_link")

    c = _el(tlink, "collision", name="terrain_collision")
    _el(_el(_el(c, "geometry"), "mesh"), "uri", f"{PKG_URI_PREFIX}/meshes/terrain_collision.obj")
    surf = _el(c, "surface")
    ode = _el(_el(surf, "friction"), "ode")
    _el(ode, "mu", "0.98")
    _el(ode, "mu2", "0.98")

    v = _el(tlink, "visual", name="vis_terrain_master")
    _el(_el(_el(v, "geometry"), "mesh"), "uri", f"{PKG_URI_PREFIX}/meshes/terrain_collision.obj")
    _mat_pbr(v, (1, 1, 1, 1), roughness=0.78, metalness=0.02, albedo_tex="terrain_master_albedo.png")

    # -----------------------------------------------------------------------
    # 2. West Academic Gallery (Stepped Lingnan 2-3 story wing, X in [-22, -13.2])
    # -----------------------------------------------------------------------
    west_bldg = _el(world, "model", name="west_academic_gallery")
    _el(west_bldg, "static", "true")

    # South gallery wing (2-story, 6.2 m above plinth)
    z0_ws = _footprint_min_z(-17.4, -7.5, 8.2, 16.0) - 0.5
    h_ws = 6.8
    _add_box(west_bldg, "south_wing", (-17.4, -7.5, z0_ws + 0.5 * h_ws, 0, 0, 0),
             (8.2, 16.0, h_ws), COL_TRAVERTINE, albedo_tex="travertine_wall.png", roughness=0.76)
    _add_box(west_bldg, "south_roof", (-17.4, -7.5, z0_ws + h_ws + 0.15, 0, 0, 0),
             (8.8, 16.6, 0.30), COL_ROOF, collide=False, roughness=0.65)
    # Recessed curtain glass facing east boulevard
    _add_box(west_bldg, "south_glass_1", (-13.26, -7.5, z0_ws + 2.1, 0, 0, 0),
             (0.10, 12.6, 2.8), COL_GLASS, collide=False, roughness=0.08, metalness=0.28, specular=(0.7, 0.7, 0.7, 1))
    _add_box(west_bldg, "south_glass_2", (-13.26, -7.5, z0_ws + 5.1, 0, 0, 0),
             (0.10, 12.6, 1.9), COL_GLASS, collide=False, roughness=0.08, metalness=0.28, specular=(0.7, 0.7, 0.7, 1))
    # Rhythmic cedar sun-shading louvers along facade
    for idx, ly in enumerate(np.linspace(-13.4, -1.6, 10)):
        _add_box(west_bldg, f"south_louver_{idx}", (-13.12, float(ly), z0_ws + 4.9, 0, 0, 0),
                 (0.28, 0.12, 2.3), COL_CEDAR, collide=False, albedo_tex="cedar_wood.png", roughness=0.68)

    # North studio tower (3-story, 8.8 m tall — mirrors real PCD's 8.7 m NW facade!)
    z0_wn = _footprint_min_z(-17.8, 9.5, 9.0, 17.5) - 0.5
    h_wn = 9.3
    _add_box(west_bldg, "north_tower", (-17.8, 9.5, z0_wn + 0.5 * h_wn, 0, 0, 0),
             (9.0, 17.5, h_wn), COL_CONCRETE, albedo_tex="concrete_arch.png", roughness=0.80)
    _add_box(west_bldg, "north_plinth", (-17.7, 9.5, z0_wn + 1.1, 0, 0, 0),
             (9.2, 17.7, 2.2), COL_TRAVERTINE, collide=False, albedo_tex="travertine_wall.png")
    _add_box(west_bldg, "north_roof", (-17.8, 9.5, z0_wn + h_wn + 0.18, 0, 0, 0),
             (9.8, 18.3, 0.36), COL_ROOF, collide=False, roughness=0.65)
    # Double-height & upper glass bands
    for fl, fz in enumerate((2.4, 5.2, 7.6)):
        _add_box(west_bldg, f"north_glass_{fl}", (-13.26, 9.5, z0_wn + fz, 0, 0, 0),
                 (0.10, 14.2, 1.85), COL_GLASS, collide=False, roughness=0.08, metalness=0.28, specular=(0.7, 0.7, 0.7, 1))
    # Architectural horizontal stone spandrel bands
    for fl, fz in enumerate((3.8, 6.4)):
        _add_box(west_bldg, f"north_band_{fl}", (-13.15, 9.5, z0_wn + fz, 0, 0, 0),
                 (0.35, 16.0, 0.24), COL_TRAVERTINE, collide=False)
    # Cantilevered glass & bronze entry canopy facing origin plaza (Y = 0.8)
    z_can = terrain_height(-12.5, 0.8)
    _add_box(west_bldg, "entry_canopy", (-12.1, 0.8, z_can + 3.45, 0, 0, 0),
             (2.6, 5.2, 0.18), COL_BRONZE, collide=False, roughness=0.35, metalness=0.65)
    _add_box(west_bldg, "entry_soffit", (-12.1, 0.8, z_can + 3.34, 0, 0, 0),
             (2.4, 4.9, 0.05), COL_SOFFIT, collide=False, albedo_tex="cedar_wood.png")

    # West Boulevard low architectural stone border wall & trimmed boxwood hedge (X = -10.8)
    west_edge = _el(world, "model", name="west_boulevard_border")
    _el(west_edge, "static", "true")
    for seg_i, (y0, y1) in enumerate(((-20.5, -1.8), (3.4, 19.8))):
        ym = 0.5 * (y0 + y1)
        L = y1 - y0
        n_sub = max(2, int(round(L / 4.2)))
        sub_l = L / n_sub
        for k in range(n_sub):
            yc = y0 + (k + 0.5) * sub_l
            zc = walkable_height(-10.8, yc)
            _add_box(west_edge, f"curb_{seg_i}_{k}", (-10.85, yc, zc + 0.09, 0, 0, 0),
                     (0.36, sub_l - 0.03, 0.78), COL_TRAVERTINE, albedo_tex="travertine_wall.png")
            _add_box(west_edge, f"cap_{seg_i}_{k}", (-10.85, yc, zc + 0.51, 0, 0, 0),
                     (0.42, sub_l - 0.02, 0.06), COL_BASALT, collide=False, albedo_tex="basalt_trim.png")
            _add_box(west_edge, f"hedge_{seg_i}_{k}", (-11.65, yc, zc + 0.48, 0, 0, 0),
                     (0.85, sub_l - 0.06, 0.92), COL_SHRUB_SAGE, collide=True, roughness=0.92)

    # -----------------------------------------------------------------------
    # 3. South Innovation Pavilion & Shaded Colonnade (X in [2.8, 23.8], Y in [-14.2, -4.2])
    # -----------------------------------------------------------------------
    south_pav = _el(world, "model", name="south_innovation_pavilion")
    _el(south_pav, "static", "true")
    z0_sp = _footprint_min_z(13.3, -9.2, 21.0, 10.0) - 0.5
    z_col_ref = walkable_height(13.3, -4.3)

    # Recessed ground-floor core (Y in [-14.0, -6.8]) -> creates 2.6 m covered colonnade!
    _add_box(south_pav, "ground_core", (13.3, -10.4, z0_sp + 2.0, 0, 0, 0),
             (20.6, 7.2, 4.0), COL_TRAVERTINE, albedo_tex="travertine_wall.png")
    # Dark-bronze storefront glazing along covered arcade
    _add_box(south_pav, "arcade_glass", (13.3, -6.76, z_col_ref + 1.65, 0, 0, 0),
             (18.6, 0.08, 3.1), COL_GLASS, collide=False, roughness=0.07, metalness=0.30, specular=(0.75, 0.75, 0.75, 1))
    # Vertical bronze window mullions
    for idx, mx in enumerate(np.linspace(4.2, 22.4, 9)):
        _add_box(south_pav, f"mullion_{idx}", (float(mx), -6.71, z_col_ref + 1.65, 0, 0, 0),
                 (0.10, 0.14, 3.15), COL_BRONZE, collide=False, roughness=0.35, metalness=0.70)

    # Cantilevered upper gallery floor overhanging the colonnade (Y in [-14.2, -4.1])
    z_upper_bot = z_col_ref + 3.45
    _add_box(south_pav, "upper_gallery", (13.3, -9.15, z_upper_bot + 1.35, 0, 0, 0),
             (21.2, 10.1, 2.70), COL_CONCRETE, albedo_tex="concrete_arch.png")
    # Warm cedar-slat soffit ceiling under colonnade overhang!
    _add_box(south_pav, "colonnade_soffit", (13.3, -5.45, z_upper_bot - 0.04, 0, 0, 0),
             (20.8, 2.75, 0.08), COL_SOFFIT, collide=False, albedo_tex="cedar_wood.png", roughness=0.65)
    # Upper ribbon glass & crisp dark cornice
    _add_box(south_pav, "upper_glass_n", (13.3, -4.06, z_upper_bot + 1.35, 0, 0, 0),
             (19.0, 0.08, 1.55), COL_GLASS, collide=False, roughness=0.08, metalness=0.28)
    _add_box(south_pav, "upper_glass_s", (13.3, -14.24, z_upper_bot + 1.35, 0, 0, 0),
             (19.0, 0.08, 1.55), COL_GLASS, collide=False, roughness=0.08, metalness=0.28)
    _add_box(south_pav, "roof_cap", (13.3, -9.15, z_upper_bot + 2.82, 0, 0, 0),
             (21.8, 10.7, 0.24), COL_ROOF, collide=False)
    # Rooftop garden strip & architectural clerestory
    _add_box(south_pav, "roof_garden", (13.3, -9.2, z_upper_bot + 3.06, 0, 0, 0),
             (14.0, 5.2, 0.24), COL_FOLIAGE_MID, collide=False, albedo_tex="lawn_meadow.png", roughness=0.92)
    _add_box(south_pav, "clerestory", (8.5, -10.5, z_upper_bot + 3.55, 0, 0, 0),
             (6.0, 2.8, 0.95), COL_BRONZE, collide=False, roughness=0.40, metalness=0.55)

    # 6 Rhythmic Limestone Colonnade Columns along Y = -4.35 (crisp NDT landmarks!)
    for idx, cx in enumerate((3.4, 7.4, 11.4, 15.4, 19.4, 23.2)):
        zc = walkable_height(cx, -4.35)
        col_h = (z_upper_bot - (zc - 0.30))
        _add_box(south_pav, f"col_{idx}", (cx, -4.35, zc - 0.30 + 0.5 * col_h, 0, 0, 0),
                 (0.42, 0.42, col_h), COL_TRAVERTINE, collide=True, albedo_tex="travertine_wall.png")
        _add_box(south_pav, f"col_base_{idx}", (cx, -4.35, zc + 0.08, 0, 0, 0),
                 (0.52, 0.52, 0.24), COL_BASALT, collide=False, albedo_tex="basalt_trim.png")

    # Inviting Cafe Bistro Alcoves tucked cleanly inside the covered colonnade (Y = -5.65)
    cafe = _el(world, "model", name="colonnade_cafe")
    _el(cafe, "static", "true")
    for idx, tx in enumerate((5.4, 9.4, 17.4, 21.3)):
        zt = walkable_height(tx, -5.65)
        _add_cyl(cafe, f"tbl_base_{idx}", (tx, -5.65, zt + 0.36, 0, 0, 0), 0.06, 0.72, COL_BRONZE, collide=True, metalness=0.7)
        _add_cyl(cafe, f"tbl_top_{idx}", (tx, -5.65, zt + 0.74, 0, 0, 0), 0.42, 0.06, COL_TRAVERTINE, collide=True, roughness=0.55)
        # Flanking minimalist bistro stools
        for side, dx in (("l", -0.66), ("r", 0.66)):
            _add_cyl(cafe, f"stool_{idx}_{side}", (tx + dx, -5.65, zt + 0.23, 0, 0, 0), 0.18, 0.46, COL_CEDAR, collide=True, albedo_tex="cedar_wood.png")
    # Terracotta accent planters at colonnade ends
    for idx, (px, py) in enumerate(((2.9, -6.1), (13.4, -6.1), (23.7, -6.1))):
        zp = walkable_height(px, py)
        _add_cyl(cafe, f"pot_{idx}", (px, py, zp + 0.26, 0, 0, 0), 0.32, 0.52, COL_TERRACOTTA, collide=True, roughness=0.82)
        _add_sphere(cafe, f"pot_bush_{idx}", (px, py, zp + 0.68, 0, 0, 0), 0.36, COL_FOLIAGE_MID, collide=False)

    # -----------------------------------------------------------------------
    # 4. North Cultural & Library Hall (X in [-11.5, +15.5], Y in [+21.6, +30.0])
    # -----------------------------------------------------------------------
    north_hall = _el(world, "model", name="north_cultural_hall")
    _el(north_hall, "static", "true")
    z0_nh = _footprint_min_z(2.0, 25.8, 27.0, 8.4) - 0.5
    h_nh = 9.0
    # West & East Travertine Stone Wings
    _add_box(north_hall, "wing_west", (-7.0, 25.8, z0_nh + 0.5 * h_nh, 0, 0, 0),
             (9.0, 8.2, h_nh), COL_TRAVERTINE, albedo_tex="travertine_wall.png")
    _add_box(north_hall, "wing_east", (11.0, 25.8, z0_nh + 0.5 * h_nh, 0, 0, 0),
             (9.0, 8.2, h_nh), COL_TRAVERTINE, albedo_tex="travertine_wall.png")
    # Recessed Grand Glass Atrium in the center (X in [-2.5, +6.5])
    _add_box(north_hall, "atrium_core", (2.0, 26.4, z0_nh + 0.5 * h_nh, 0, 0, 0),
             (9.2, 7.0, h_nh), COL_CONCRETE, albedo_tex="concrete_arch.png")
    _add_box(north_hall, "atrium_glass", (2.0, 22.86, z0_nh + 4.2, 0, 0, 0),
             (8.8, 0.12, 7.2), COL_GLASS, collide=False, roughness=0.06, metalness=0.32, specular=(0.8, 0.8, 0.8, 1))
    # Dramatic vertical limestone architectural fins across both wings
    for idx, fx in enumerate((-10.2, -8.2, -6.2, -4.2, 8.2, 10.2, 12.2, 14.2)):
        _add_box(north_hall, f"fin_{idx}", (fx, 21.58, z0_nh + 4.8, 0, 0, 0),
                 (0.24, 0.52, 7.6), COL_CONCRETE, collide=False)
    for idx, wx in enumerate((-7.0, 11.0)):
        _add_box(north_hall, f"wing_glass_{idx}", (wx, 21.66, z0_nh + 4.8, 0, 0, 0),
                 (6.6, 0.08, 6.4), COL_GLASS, collide=False, roughness=0.08, metalness=0.28)
    # Vertical atrium curtain-wall mullions on North Cultural Hall
    for idx, mx in enumerate((-1.2, 0.4, 2.0, 3.6, 5.2)):
        _add_box(north_hall, f"atrium_mullion_{idx}", (mx, 22.80, z0_nh + 4.2, 0, 0, 0),
                 (0.10, 0.16, 7.2), COL_BRONZE, collide=False, metalness=0.70, roughness=0.35)
    for idx, hz in enumerate((2.6, 5.4)):
        _add_box(north_hall, f"atrium_transom_{idx}", (2.0, 22.80, z0_nh + hz, 0, 0, 0),
                 (8.8, 0.16, 0.14), COL_BRONZE, collide=False, metalness=0.70, roughness=0.35)
    # Floating cantilevered dark-bronze roof overhang
    _add_box(north_hall, "roof_overhang", (2.0, 25.0, z0_nh + h_nh + 0.22, 0, 0, 0),
             (28.6, 10.6, 0.44), COL_BRONZE, collide=False, roughness=0.45, metalness=0.55)
    _add_box(north_hall, "roof_soffit", (2.0, 21.2, z0_nh + h_nh - 0.02, 0, 0, 0),
             (27.6, 2.4, 0.08), COL_SOFFIT, collide=False, albedo_tex="cedar_wood.png")

    # -----------------------------------------------------------------------
    # 5. Signature SW Crescent Rain-Garden & Curved Bench (center -3.1, -9.5)
    # -----------------------------------------------------------------------
    crescent = _el(world, "model", name="crescent_rain_garden")
    _el(crescent, "static", "true")
    _add_mesh_link(crescent, "wall", "crescent_wall.obj", (0, 0, 0, 0, 0, 0),
                   COL_TRAVERTINE, collide=True, albedo_tex="travertine_wall.png", roughness=0.74)
    _add_mesh_link(crescent, "coping", "crescent_coping.obj", (0, 0, 0, 0, 0, 0),
                   COL_BASALT, collide=False, albedo_tex="basalt_trim.png", roughness=0.60)
    _add_mesh_link(crescent, "curved_bench", "crescent_bench.obj", (0, 0, 0, 0, 0, 0),
                   COL_CEDAR, collide=True, albedo_tex="cedar_wood.png", roughness=0.65)
    # Dark steel bench support ribs underneath the curved bench
    for idx, th in enumerate(np.linspace(-0.40, 1.30, 6)):
        bx = -3.1 + 2.66 * math.cos(float(th))
        by = -9.5 + 2.66 * math.sin(float(th))
        zb = walkable_height(bx, by)
        _add_box(crescent, f"bench_leg_{idx}", (bx, by, zb + 0.19, 0, 0, float(th)),
                 (0.36, 0.08, 0.38), COL_BRONZE, collide=False, metalness=0.75, roughness=0.32)
    # Sculpted angular basalt landscape boulders & organic ruffled shrubs inside the crescent
    for idx, (rx, ry, sc, yaw) in enumerate((
        (-3.8, -8.8, 0.72, 0.4), (-2.2, -10.1, 0.62, 1.8), (-3.5, -10.6, 0.54, 3.1), (-2.0, -8.9, 0.48, 5.0)
    )):
        zr = terrain_height(rx, ry)
        _add_mesh_link(crescent, f"boulder_{idx}", "boulder_natural.obj",
                       (rx, ry, zr - 0.04, 0, 0, yaw), COL_BASALT, scale=(sc, sc, sc),
                       collide=True, albedo_tex="basalt_trim.png", roughness=0.78)
    for idx, (sx, sy, sc, yaw, col) in enumerate((
        (-4.0, -9.9, 0.85, 0.6, COL_SHRUB_SAGE),
        (-2.5, -8.4, 0.78, 2.1, COL_SHRUB_FLOWER),
        (-2.1, -9.5, 0.72, 3.8, COL_SHRUB_GOLD),
        (-3.8, -8.3, 0.68, 5.1, COL_FOLIAGE_SPRING),
        (-3.0, -10.7, 0.76, 1.2, COL_SHRUB_FLOWER),
    )):
        zs = terrain_height(sx, sy)
        _add_mesh_link(crescent, f"shrub_{idx}", "shrub_cluster.obj",
                       (sx, sy, zs - 0.05, 0, 0, yaw), col, scale=(sc, sc, sc), collide=False, roughness=0.92)

    # Botanical accents inside West Courtyard Pill Island (X=-4.05, Y in [4.6..14.2]) & South Pavilion Buffer Lawn
    pill = _el(world, "model", name="courtyard_pill_garden")
    _el(pill, "static", "true")
    for idx, (sx, sy, sc, yaw, col) in enumerate((
        (-4.05, 5.8, 0.92, 0.5, COL_SHRUB_SAGE),
        (-4.05, 7.3, 0.82, 2.2, COL_SHRUB_FLOWER),
        (-4.05, 11.4, 0.88, 3.7, COL_SHRUB_GOLD),
        (-4.05, 12.9, 0.86, 5.0, COL_FOLIAGE_SPRING),
        # South Pavilion Buffer Lawn seasonal border
        (5.5, -15.4, 0.96, 0.8, COL_SHRUB_SAGE),
        (8.5, -15.4, 0.84, 2.4, COL_SHRUB_FLOWER),
        (13.5, -15.4, 0.98, 4.1, COL_FOLIAGE_MID),
        (18.5, -15.4, 0.86, 1.5, COL_SHRUB_GOLD),
        (21.5, -15.4, 0.92, 3.2, COL_SHRUB_SAGE),
    )):
        zs = terrain_height(sx, sy)
        _add_mesh_link(pill, f"island_shrub_{idx}", "shrub_cluster.obj",
                       (sx, sy, zs - 0.05, 0, 0, yaw), col, scale=(sc, sc, sc), collide=False, roughness=0.92)

    # -----------------------------------------------------------------------
    # 6. Central Mirror Reflecting Pool & Bronze Sculpture (center 2.6, 8.4)
    # -----------------------------------------------------------------------
    pool = _el(world, "model", name="mirror_reflecting_pool")
    _el(pool, "static", "true")
    pcx, pcy = 2.6, 8.4
    p_len_x, p_len_y = 3.6, 4.4
    # Water plane sits level based on high side of slope so rim never submerges
    z_pool_base = _footprint_min_z(pcx, pcy, p_len_x, p_len_y) - 0.25
    z_pool_top = _footprint_max_z(pcx, pcy, p_len_x, p_len_y) + 0.34
    rim_h = z_pool_top - z_pool_base
    rim_t = 0.28
    # 4 crisp honed basalt basin rim walls (collision enabled -> clean LiDAR obstacle)
    _add_box(pool, "rim_n", (pcx, pcy + 0.5 * p_len_y - 0.5 * rim_t, z_pool_base + 0.5 * rim_h, 0, 0, 0),
             (p_len_x, rim_t, rim_h), COL_BASALT, albedo_tex="basalt_trim.png", roughness=0.58)
    _add_box(pool, "rim_s", (pcx, pcy - 0.5 * p_len_y + 0.5 * rim_t, z_pool_base + 0.5 * rim_h, 0, 0, 0),
             (p_len_x, rim_t, rim_h), COL_BASALT, albedo_tex="basalt_trim.png", roughness=0.58)
    _add_box(pool, "rim_w", (pcx - 0.5 * p_len_x + 0.5 * rim_t, pcy, z_pool_base + 0.5 * rim_h, 0, 0, 0),
             (rim_t, p_len_y - 2 * rim_t, rim_h), COL_BASALT, albedo_tex="basalt_trim.png", roughness=0.58)
    _add_box(pool, "rim_e", (pcx + 0.5 * p_len_x - 0.5 * rim_t, pcy, z_pool_base + 0.5 * rim_h, 0, 0, 0),
             (rim_t, p_len_y - 2 * rim_t, rim_h), COL_BASALT, albedo_tex="basalt_trim.png", roughness=0.58)
    # Shimmering mirror water surface
    _add_box(pool, "water_surface", (pcx, pcy, z_pool_top - 0.06, 0, 0, 0),
             (p_len_x - 2 * rim_t + 0.02, p_len_y - 2 * rim_t + 0.02, 0.08),
             (0.10, 0.38, 0.48, 1.0), collide=False, albedo_tex="water_pool.png", roughness=0.06, metalness=0.18, specular=(0.85, 0.85, 0.85, 1))
    # Submerged stone sculpture plinth + minimalist brushed-bronze ring sculpture
    _add_box(pool, "plinth", (pcx, pcy, z_pool_top - 0.08, 0, 0, 0),
             (0.95, 0.95, 0.34), COL_TRAVERTINE, collide=True, albedo_tex="travertine_wall.png")
    _add_mesh_link(pool, "bronze_ring", "bronze_ring_sculpture.obj",
                   (pcx, pcy, z_pool_top + 0.06, 0, 0, 0.42),
                   COL_BRASS, collide=False, roughness=0.26, metalness=0.84)

    # -----------------------------------------------------------------------
    # 7. Central-East Fanned Terraced Limestone Planters (Echoing real PCD ribs!)
    # -----------------------------------------------------------------------
    terraces = _el(world, "model", name="fanned_courtyard_terraces")
    _el(terraces, "static", "true")
    # 4 staggered diagonally angled (16 deg) limestone planter walls stepping up the slope
    terrace_specs = [
        (10.6, 5.2, 4.6, 1.15, 0.24, COL_SHRUB_SAGE, COL_SHRUB_GOLD),
        (11.3, 7.6, 5.0, 1.25, 0.27, COL_FOLIAGE_MID, COL_SHRUB_FLOWER),
        (11.8, 10.1, 4.8, 1.20, 0.28, COL_SHRUB_SAGE, COL_BLOSSOM_CORAL),
        (11.4, 12.4, 4.2, 1.10, 0.25, COL_FOLIAGE_SPRING, COL_SHRUB_GOLD),
    ]
    for idx, (tx, ty, sl, sw, yaw, c_leaf, c_bloom) in enumerate(terrace_specs):
        zb = _footprint_min_z(tx, ty, sl, sw, yaw) - 0.25
        zt = _footprint_max_z(tx, ty, sl, sw, yaw) + 0.44
        h = zt - zb
        _add_box(terraces, f"wall_{idx}", (tx, ty, zb + 0.5 * h, 0, 0, yaw),
                 (sl, sw, h), COL_TRAVERTINE, collide=True, albedo_tex="travertine_wall.png")
        _add_box(terraces, f"cap_{idx}", (tx, ty, zt + 0.03, 0, 0, yaw),
                 (sl + 0.06, sw + 0.06, 0.06), COL_BASALT, collide=False, albedo_tex="basalt_trim.png")
        # Tiered organic ruffled shrubs along the planter crest
        c_y, s_y = math.cos(yaw), math.sin(yaw)
        for k, off in enumerate((-1.4, -0.45, 0.55, 1.45)):
            if abs(off) > 0.5 * sl - 0.4:
                continue
            bx = tx + c_y * off
            by = ty + s_y * off
            col = c_bloom if (k % 2 == 1) else c_leaf
            sc = 0.72 if (k % 2 == 0) else 0.62
            _add_mesh_link(terraces, f"bush_{idx}_{k}", "shrub_cluster.obj",
                           (bx, by, zt - 0.04, 0, 0, yaw + k * 1.1), col,
                           scale=(sc, sc, sc), collide=False, roughness=0.92)

    # Low sculpted granite planter strips bordering North side of East Promenade (Y = +2.05)
    # with wide 4.5 m accessible openings at X = [-2, +4.5] and X = [12, 16.5]
    prom_curb = _el(world, "model", name="promenade_planter_strips")
    _el(prom_curb, "static", "true")
    for idx, (px, pl) in enumerate(((7.6, 5.6), (20.2, 6.8))):
        py = 2.05
        zb = _footprint_min_z(px, py, pl, 0.72) - 0.25
        zt = _footprint_max_z(px, py, pl, 0.72) + 0.38
        h = zt - zb
        _add_box(prom_curb, f"strip_{idx}", (px, py, zb + 0.5 * h, 0, 0, 0),
                 (pl, 0.72, h), COL_TRAVERTINE, collide=True, albedo_tex="travertine_wall.png")
        _add_box(prom_curb, f"strip_cap_{idx}", (px, py, zt + 0.025, 0, 0, 0),
                 (pl + 0.05, 0.78, 0.05), COL_BASALT, collide=False, albedo_tex="basalt_trim.png")
        # Low linear ornamental grass ribbon
        _add_box(prom_curb, f"strip_hedge_{idx}", (px, py, zt + 0.16, 0, 0, 0),
                 (pl - 0.30, 0.48, 0.30), COL_FOLIAGE_MID, collide=False, roughness=0.92)

    # -----------------------------------------------------------------------
    # 8. Northeast Cedar & Steel Shade Pergola Pavilion (center 20.0, 11.2)
    # -----------------------------------------------------------------------
    pergola = _el(world, "model", name="ne_timber_pergola")
    _el(pergola, "static", "true")
    gx, gy = 20.0, 11.2
    gl, gw = 6.8, 4.4
    z_g_ref = _footprint_max_z(gx, gy, gl, gw)
    z_roof = z_g_ref + 3.20

    # 6 slender matte-charcoal architectural steel columns
    for idx, (cx, cy) in enumerate((
        (gx - 3.2, gy - 2.0), (gx, gy - 2.0), (gx + 3.2, gy - 2.0),
        (gx - 3.2, gy + 2.0), (gx, gy + 2.0), (gx + 3.2, gy + 2.0),
    )):
        zc = walkable_height(cx, cy)
        ch = z_roof - (zc - 0.25)
        _add_box(pergola, f"post_{idx}", (cx, cy, zc - 0.25 + 0.5 * ch, 0, 0, 0),
                 (0.15, 0.15, ch), COL_BRONZE, collide=True, roughness=0.35, metalness=0.72)

    # Perimeter steel frame beams
    _add_box(pergola, "beam_s", (gx, gy - 2.0, z_roof, 0, 0, 0), (gl + 0.3, 0.16, 0.22), COL_BRONZE, collide=False, metalness=0.72)
    _add_box(pergola, "beam_n", (gx, gy + 2.0, z_roof, 0, 0, 0), (gl + 0.3, 0.16, 0.22), COL_BRONZE, collide=False, metalness=0.72)
    _add_box(pergola, "beam_w", (gx - 3.2, gy, z_roof, 0, 0, 0), (0.16, gw, 0.22), COL_BRONZE, collide=False, metalness=0.72)
    _add_box(pergola, "beam_e", (gx + 3.2, gy, z_roof, 0, 0, 0), (0.16, gw, 0.22), COL_BRONZE, collide=False, metalness=0.72)

    # 17 rhythmic overhead cedar shade louvers -> casts iconic sunlit stripes!
    for idx, lx in enumerate(np.linspace(gx - 3.0, gx + 3.0, 17)):
        _add_box(pergola, f"slat_{idx}", (float(lx), gy, z_roof + 0.08, 0, 0, 0),
                 (0.08, gw + 0.5, 0.15), COL_CEDAR, collide=False, albedo_tex="cedar_wood.png", roughness=0.66)

    # Two modern integrated stone-and-cedar lounge benches inside pergola
    for idx, bx in enumerate((gx - 1.5, gx + 1.5)):
        by = gy + 1.35
        zb = walkable_height(bx, by)
        _add_box(pergola, f"bench_base_{idx}", (bx, by, zb + 0.20, 0, 0, 0),
                 (2.1, 0.56, 0.40), COL_TRAVERTINE, collide=True, albedo_tex="travertine_wall.png")
        _add_box(pergola, f"bench_top_{idx}", (bx, by, zb + 0.43, 0, 0, 0),
                 (2.15, 0.60, 0.07), COL_CEDAR, collide=False, albedo_tex="cedar_wood.png")

    # -----------------------------------------------------------------------
    # 9. Sculptural Multi-Species Trees (3D Branching Trunks + Organic Crowns)
    # -----------------------------------------------------------------------
    trees = _el(world, "model", name="landscape_trees")
    _el(trees, "static", "true")

    # Species A: Broad Lingnan Camphor / Banyan Allee & Grove
    camphor_sites = [
        # West Boulevard Shade Allee (X = -11.9, cleanly west of boulevard curb)
        (-11.9, -17.0, 1.05, 0.4, COL_FOLIAGE_DARK),
        (-11.9, -9.0, 0.96, 1.8, COL_FOLIAGE_MID),
        (-11.9, 5.8, 1.08, 3.1, COL_FOLIAGE_DARK),
        (-11.9, 14.2, 0.98, 4.5, COL_FOLIAGE_MID),
        # Northeast Shade Grove (mirrors dense NE canopy in real PCD!)
        (17.6, 22.8, 1.12, 0.8, COL_FOLIAGE_DARK),
        (23.6, 22.2, 1.04, 2.3, COL_FOLIAGE_MID),
        (21.5, 4.6, 0.95, 5.1, COL_FOLIAGE_SPRING),
        # East Park Edge Allee (X = 31.2, cleanly east of East Loop Walk)
        (31.2, 13.5, 1.08, 1.2, COL_FOLIAGE_DARK),
        (31.2, 3.5, 1.00, 2.9, COL_FOLIAGE_MID),
        (31.2, -7.5, 1.05, 4.1, COL_FOLIAGE_DARK),
        (31.2, -17.5, 0.96, 0.6, COL_FOLIAGE_SPRING),
        # South Pocket Garden Backdrop
        (6.5, -24.0, 1.08, 1.9, COL_FOLIAGE_DARK),
        (18.5, -24.0, 1.02, 3.7, COL_FOLIAGE_MID),
        (-5.5, -24.2, 0.98, 5.0, COL_FOLIAGE_DARK),
    ]
    for idx, (tx, ty, sc, yaw, col) in enumerate(camphor_sites):
        zt = terrain_height(tx, ty)
        _add_cyl(trees, f"camphor_col_{idx}", (tx, ty, zt + 0.95, 0, 0, 0),
                 0.22 * sc, 2.2, COL_BARK, collide=True, visual=False)
        _add_mesh_link(trees, f"camphor_tr_{idx}", "tree_camphor_trunk.obj",
                       (tx, ty, zt, 0, 0, yaw), COL_BARK, scale=(sc, sc, sc), collide=False, roughness=0.92)
        _add_mesh_link(trees, f"camphor_cr_{idx}", "tree_camphor_crown.obj",
                       (tx, ty, zt, 0, 0, yaw), col, scale=(sc, sc, sc), collide=False, roughness=0.90)

    # Species B: Sculptural Ornamental Maple / Bauhinia Accent Trees
    ornamental_sites = [
        # Signature focal tree inside the SW Crescent Rain-Garden!
        (-3.1, -9.4, 1.00, 0.5, COL_BLOSSOM_CORAL),
        # West Courtyard Pill Garden Island sculptural focal tree
        (-4.05, 9.4, 0.96, 3.6, COL_BLOSSOM_MAPLE),
        # Courtyard Mirror Pool accent framing
        (8.4, 13.8, 0.95, 2.1, COL_BLOSSOM_MAPLE),
        # Pergola entrance accent
        (15.2, 5.4, 0.96, 1.4, COL_BLOSSOM_CORAL),
        # South Pavilion pocket corner
        (25.2, -14.2, 0.94, 3.2, COL_BLOSSOM_MAPLE),
        # North Cultural forecourt east corner
        (28.0, 23.0, 1.00, 0.9, COL_FOLIAGE_SPRING),
    ]
    for idx, (tx, ty, sc, yaw, col) in enumerate(ornamental_sites):
        zt = terrain_height(tx, ty)
        _add_cyl(trees, f"orn_col_{idx}", (tx, ty, zt + 0.80, 0, 0, 0),
                 0.16 * sc, 1.8, COL_BARK, collide=True, visual=False)
        _add_mesh_link(trees, f"orn_tr_{idx}", "tree_ornamental_trunk.obj",
                       (tx, ty, zt, 0, 0, yaw), COL_BARK, scale=(sc, sc, sc), collide=False, roughness=0.90)
        _add_mesh_link(trees, f"orn_cr_{idx}", "tree_ornamental_crown.obj",
                       (tx, ty, zt, 0, 0, yaw), col, scale=(sc, sc, sc), collide=False, roughness=0.88)

    # -----------------------------------------------------------------------
    # 10. Architectural Street Furniture (Benches, Lamps, Bollards, Wayfinding)
    # -----------------------------------------------------------------------
    furniture = _el(world, "model", name="courtyard_furniture")
    _el(furniture, "static", "true")

    # Modern Cedar & Charcoal Steel Benches facing focal plazas (well clear of walkways!)
    benches = [
        # Facing Mirror Pool from West Pill Edge & North
        (-2.2, 8.4, math.pi / 2),
        (2.6, 12.2, math.pi),
        # Along West Boulevard edge (tucked beside stone curb)
        (-9.9, -13.5, math.pi / 2),
        (-9.9, 9.5, math.pi / 2),
        # Along North Cultural Forecourt looking south down the slope
        (1.5, 20.0, 0.0),
        (8.5, 20.0, 0.0),
        # South Loop Walk overlooking buffer garden
        (9.5, -17.3, 0.0),
        (17.5, -17.3, 0.0),
    ]
    for idx, (bx, by, yaw) in enumerate(benches):
        zb = walkable_height(bx, by)
        _add_box(furniture, f"bench_seat_{idx}", (bx, by, zb + 0.44, 0, 0, yaw),
                 (1.85, 0.52, 0.08), COL_CEDAR, collide=True, albedo_tex="cedar_wood.png", roughness=0.66)
        # Backrest tilted gently
        c_y, s_y = math.cos(yaw), math.sin(yaw)
        rx = bx + s_y * 0.22
        ry = by - c_y * 0.22
        _add_box(furniture, f"bench_back_{idx}", (rx, ry, zb + 0.72, 0.16, 0, yaw),
                 (1.85, 0.07, 0.42), COL_CEDAR, collide=False, albedo_tex="cedar_wood.png", roughness=0.66)
        for s_i, off in enumerate((-0.72, 0.72)):
            lx = bx + c_y * off
            ly = by + s_y * off
            _add_box(furniture, f"bench_leg_{idx}_{s_i}", (lx, ly, zb + 0.21, 0, 0, yaw),
                     (0.08, 0.46, 0.42), COL_BRONZE, collide=False, metalness=0.75, roughness=0.32)

    # Contemporary Cantilevered Architectural Lamp Posts (3.6 m charcoal aluminum + warm LED bar)
    lamps = [
        (-10.1, -17.5, 0.0), (-10.1, -4.5, 0.0), (-10.1, 6.5, 0.0), (-10.1, 17.5, 0.0),
        (5.5, 1.6, -math.pi / 2), (16.5, 1.6, -math.pi / 2), (24.6, -3.8, math.pi),
        (28.7, 6.0, math.pi), (28.7, 16.5, math.pi), (28.7, -14.5, math.pi),
        (13.5, -17.0, math.pi / 2), (-1.5, 16.0, -math.pi / 2), (11.5, 16.0, -math.pi / 2),
    ]
    for idx, (lx, ly, yaw) in enumerate(lamps):
        zl = walkable_height(lx, ly)
        _add_cyl(furniture, f"lamp_pole_{idx}", (lx, ly, zl + 1.80, 0, 0, 0),
                 0.06, 3.60, COL_BRONZE, collide=True, metalness=0.72, roughness=0.35)
        c_y, s_y = math.cos(yaw), math.sin(yaw)
        ax, ay = lx + c_y * 0.42, ly + s_y * 0.42
        _add_box(furniture, f"lamp_arm_{idx}", (ax, ay, zl + 3.58, 0, 0, yaw),
                 (0.86, 0.14, 0.09), COL_BRONZE, collide=False, metalness=0.72, roughness=0.35)
        _add_box(furniture, f"lamp_led_{idx}", (ax + c_y * 0.14, ay + s_y * 0.14, zl + 3.52, 0, 0, yaw),
                 (0.54, 0.10, 0.03), (1.0, 0.95, 0.80, 1.0), collide=False,
                 emissive=(0.45, 0.38, 0.22, 1.0), roughness=0.2)

    # Minimalist Illuminated Stone Bollards framing curves & ramp thresholds (great 2D/3D landmarks!)
    bollards = [
        (-2.2, 2.2), (4.2, 2.2), (-2.2, -4.4), (2.4, -4.4),
        (-2.4, -14.8), (2.4, -14.8), (15.6, 7.2), (15.6, 14.8),
        (24.6, 7.2), (24.6, 14.8),
    ]
    for idx, (bx, by) in enumerate(bollards):
        zb = walkable_height(bx, by)
        _add_cyl(furniture, f"bollard_{idx}", (bx, by, zb + 0.34, 0, 0, 0),
                 0.095, 0.68, COL_BASALT, collide=True, albedo_tex="basalt_trim.png", roughness=0.55)
        _add_cyl(furniture, f"bollard_ring_{idx}", (bx, by, zb + 0.56, 0, 0, 0),
                 0.100, 0.07, (1.0, 0.90, 0.68, 1.0), collide=False, emissive=(0.55, 0.42, 0.18, 1.0))

    # Sleek Contemporary Wayfinding Totems (Origin Arrival + Upper Forecourt)
    for idx, (wx, wy, yaw) in enumerate(((-2.8, 3.2, -0.35), (14.6, 19.6, 0.25))):
        zw = walkable_height(wx, wy)
        _add_box(furniture, f"totem_body_{idx}", (wx, wy, zw + 1.05, 0, 0, yaw),
                 (0.18, 0.72, 2.10), COL_BRONZE, collide=True, metalness=0.62, roughness=0.38)
        _add_box(furniture, f"totem_accent_{idx}", (wx, wy, zw + 1.72, 0, 0, yaw),
                 (0.20, 0.62, 0.22), COL_BRASS, collide=False, metalness=0.80, roughness=0.28)

    # -----------------------------------------------------------------------
    # 11. Low Architectural Campus Perimeter Stone Wall & Distant Context
    # -----------------------------------------------------------------------
    perimeter = _el(world, "model", name="campus_perimeter")
    _el(perimeter, "static", "true")
    # Clean perimeter stone walls enclosing the active park (X in [-25, 34], Y in [-26, 31])
    perim_segs = [
        ("east_wall", 34.2, 2.0, 0.45, 56.0),
        ("south_wall", 4.5, -26.2, 59.0, 0.45),
        ("north_east_wall", 25.0, 30.2, 18.8, 0.45),
        ("west_back_wall", -24.5, 2.0, 0.45, 56.0),
    ]
    for name, cx, cy, sx, sy in perim_segs:
        zb = _footprint_min_z(cx, cy, sx, sy) - 0.4
        zt = _footprint_max_z(cx, cy, sx, sy) + 1.25
        _add_box(perimeter, name, (cx, cy, zb + 0.5 * (zt - zb), 0, 0, 0),
                 (sx, sy, zt - zb), COL_CONCRETE, collide=True, albedo_tex="concrete_arch.png")

    # Distant architectural skyline massing on the East & South beyond perimeter with ribbon glazing
    skyline = _el(world, "model", name="distant_skyline")
    _el(skyline, "static", "true")
    for idx, (cx, cy, sx, sy, sh, col, tex, face_west) in enumerate((
        (37.2, 15.0, 5.2, 16.0, 10.5, COL_CONCRETE, "concrete_arch.png", True),
        (37.2, -10.0, 5.2, 15.0, 8.2, COL_TRAVERTINE, "travertine_wall.png", True),
        (16.0, -28.2, 18.0, 4.0, 7.4, COL_TRAVERTINE, "travertine_wall.png", False),
    )):
        zb = _footprint_min_z(cx, cy, sx, sy) - 0.5
        _add_box(skyline, f"mass_{idx}", (cx, cy, zb + 0.5 * sh, 0, 0, 0),
                 (sx, sy, sh), col, collide=True, albedo_tex=tex)
        _add_box(skyline, f"roof_{idx}", (cx, cy, zb + sh + 0.15, 0, 0, 0),
                 (sx + 0.5, sy + 0.5, 0.30), COL_ROOF, collide=False)
        for fl, fz in enumerate((3.2, 6.2, 8.8)):
            if fz + 0.9 > sh:
                continue
            if face_west:
                _add_box(skyline, f"win_{idx}_{fl}", (cx - 0.5 * sx - 0.04, cy, zb + fz, 0, 0, 0),
                         (0.08, sy - 2.4, 1.5), COL_GLASS, collide=False, roughness=0.08, metalness=0.28)
            else:
                _add_box(skyline, f"win_{idx}_{fl}", (cx, cy + 0.5 * sy + 0.04, zb + fz, 0, 0, 0),
                         (sx - 2.4, 0.08, 1.5), COL_GLASS, collide=False, roughness=0.08, metalness=0.28)

    ET.indent(sdf, space="  ")
    out_sdf.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(sdf).write(out_sdf, encoding="utf-8", xml_declaration=True)


# ---------------------------------------------------------------------------
# 6. Architectural Masterplan & Topography Preview Render (PNG)
# ---------------------------------------------------------------------------
def render_masterplan_preview(out_png: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon, Rectangle

    fig, axes = plt.subplots(1, 3, figsize=(19, 6.4), dpi=160)
    fig.patch.set_facecolor("#11161c")

    nx, ny = 280, 250
    xs = np.linspace(WORLD_X_MIN, WORLD_X_MAX, nx)
    ys = np.linspace(WORLD_Y_MIN, WORLD_Y_MAX, ny)
    XX, YY = np.meshgrid(xs, ys)
    Z = np.zeros_like(XX)
    Z_walk = np.zeros_like(XX)
    RGB = np.zeros((ny, nx, 3), dtype=np.float32)

    palette = {
        "granite": np.array([0.78, 0.77, 0.73]),
        "travertine": np.array([0.88, 0.83, 0.72]),
        "basalt": np.array([0.30, 0.33, 0.36]),
        "lawn": np.array([0.32, 0.50, 0.27]),
    }
    for j in range(ny):
        for i in range(nx):
            x, y = float(xs[i]), float(ys[j])
            Z[j, i] = terrain_height(x, y)
            Z_walk[j, i] = walkable_height(x, y)
            RGB[j, i] = palette[surface_kind(x, y)]

    # Hillshade for panel 1 (Landscape Masterplan)
    dzdy, dzdx = np.gradient(Z, ys[1] - ys[0], xs[1] - xs[0])
    light = np.array([-0.45, 0.35, 0.82])
    light /= np.linalg.norm(light)
    nx_n, ny_n, nz_n = -dzdx, -dzdy, np.ones_like(Z)
    nl = np.sqrt(nx_n**2 + ny_n**2 + nz_n**2)
    shade = np.clip((nx_n * light[0] + ny_n * light[1] + nz_n * light[2]) / nl, 0.35, 1.05)
    shaded = np.clip(RGB * (0.55 + 0.55 * shade[..., None]), 0.0, 1.0)

    ax = axes[0]
    ax.imshow(shaded, origin="lower", extent=[WORLD_X_MIN, WORLD_X_MAX, WORLD_Y_MIN, WORLD_Y_MAX])
    ax.contour(XX, YY, Z_walk, levels=np.arange(-0.6, 0.8, 0.10), colors="#ffffff", alpha=0.28, linewidths=0.7)

    # Overlay architectural footprints
    def rect(x0, y0, w, h, fc, ec="#222", lw=1.0, alpha=0.95):
        ax.add_patch(Rectangle((x0, y0), w, h, facecolor=fc, edgecolor=ec, linewidth=lw, alpha=alpha))

    rect(-21.5, -15.5, 8.2, 16.0, "#cfc5b2", "#4a4338", 1.2)   # West south wing
    rect(-22.3, 0.75, 9.0, 17.5, "#b3b0a9", "#444", 1.2)      # West north tower
    rect(2.8, -14.2, 21.0, 10.0, "#c8c2b4", "#444", 1.2)      # South pavilion
    rect(2.8, -6.8, 21.0, 2.7, "#b69874", "#5a4630", 0.9, 0.65)  # Colonnade overhang
    rect(-11.5, 21.6, 27.0, 8.4, "#cfc5b2", "#444", 1.2)      # North cultural hall
    rect(0.8, 6.2, 3.6, 4.4, "#1e7c96", "#2f353b", 2.0)       # Mirror reflecting pool
    rect(16.6, 9.0, 6.8, 4.4, "#9c6b3b", "#3a2818", 1.2, 0.55)  # NE Pergola
    ax.add_patch(Circle((-3.1, -9.5), 2.45, facecolor="#4c7340", edgecolor="#d4cbb8", linewidth=2.5))
    ax.plot(0.0, 0.0, marker="*", markersize=11, color="#ffcf40", markeredgecolor="#111", zorder=10)
    ax.text(0.8, -0.7, "Spawn (0,0)", color="#111", fontsize=8, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.2", fc="#ffcf40", alpha=0.88, lw=0))
    ax.set_title("1. Landscape Masterplan (Hillshaded)", color="#e8eef5", fontsize=11, fontweight="bold")
    ax.set_xlabel("X (m)", color="#b8c4d0")
    ax.set_ylabel("Y (m)", color="#b8c4d0")

    # Panel 2: Terrain Elevation Z (directly comparable to real-map-20261128-024759 Panel 3!)
    ax2 = axes[1]
    im2 = ax2.imshow(Z, origin="lower", extent=[WORLD_X_MIN, WORLD_X_MAX, WORLD_Y_MIN, WORLD_Y_MAX],
                     cmap="coolwarm", vmin=-0.50, vmax=0.70)
    cs = ax2.contour(XX, YY, Z_walk, levels=np.arange(-0.5, 0.7, 0.15), colors="#111", linewidths=0.7, alpha=0.55)
    ax2.clabel(cs, fmt="%+.2fm", fontsize=7)
    cb2 = fig.colorbar(im2, ax=ax2, fraction=0.046, pad=0.04)
    cb2.set_label("Elevation Z (m)", color="#b8c4d0")
    cb2.ax.yaxis.set_tick_params(color="#b8c4d0")
    plt.setp(cb2.ax.get_yticklabels(), color="#b8c4d0")
    ax2.set_title("2. 3D Elevation Profile (Real Site Slope)", color="#e8eef5", fontsize=11, fontweight="bold")
    ax2.set_xlabel("X (m)", color="#b8c4d0")

    # Panel 3: Walkable Grade (deg) — proves ADA wheelchair accessibility <= 3 deg everywhere on paving!
    ax3 = axes[2]
    slope_deg = np.degrees(np.arctan(np.hypot(dzdx, dzdy)))
    walk_mask = np.zeros_like(Z, dtype=bool)
    for j in range(ny):
        for i in range(nx):
            walk_mask[j, i] = paved_sdf(float(xs[i]), float(ys[j])) <= 0.0
    display_slope = np.where(walk_mask, slope_deg, np.nan)
    im3 = ax3.imshow(display_slope, origin="lower", extent=[WORLD_X_MIN, WORLD_X_MAX, WORLD_Y_MIN, WORLD_Y_MAX],
                     cmap="viridis", vmin=0.0, vmax=4.0)
    max_walk_slope = float(np.nanmax(display_slope))
    cb3 = fig.colorbar(im3, ax=ax3, fraction=0.046, pad=0.04)
    cb3.set_label("Walkable Grade (deg)", color="#b8c4d0")
    cb3.ax.yaxis.set_tick_params(color="#b8c4d0")
    plt.setp(cb3.ax.get_yticklabels(), color="#b8c4d0")
    ax3.set_title(f"3. Navigable Network & Grade (Max {max_walk_slope:.2f}°)", color="#e8eef5", fontsize=11, fontweight="bold")
    ax3.set_xlabel("X (m)", color="#b8c4d0")

    for a in axes:
        a.set_facecolor("#18202a")
        a.tick_params(colors="#b8c4d0")
        for sp in a.spines.values():
            sp.set_color("#324050")
        a.set_aspect("equal")

    plt.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"Walkable terrain Z range: [{Z_walk[walk_mask].min():+.3f}, {Z_walk[walk_mask].max():+.3f}] m, "
          f"max walkable grade: {max_walk_slope:.2f} deg")


def main() -> None:
    repo_root = Path(__file__).resolve().parents[3]
    worlds_dir = repo_root / "src" / "autowheel_gazebo" / "worlds"
    asset_dir = worlds_dir / "terrace_courtyard"
    tex_dir = asset_dir / "textures"
    mesh_dir = asset_dir / "meshes"
    out_sdf = worlds_dir / "terrace_courtyard.sdf"

    print("Generating procedural architectural textures...")
    generate_textures(tex_dir)
    print("Generating continuous 3D terrain & sculpted landscape meshes...")
    generate_terrain_meshes(mesh_dir)
    generate_crescent_meshes(mesh_dir)
    generate_tree_and_sculpture_meshes(mesh_dir)
    print(f"Writing SDF world: {out_sdf}")
    build_world_sdf(out_sdf)

    preview_path = os.environ.get("TERRACE_PREVIEW_PNG")
    if preview_path:
        render_masterplan_preview(Path(preview_path))
        print(f"Saved preview: {preview_path}")
    print("Done.")


if __name__ == "__main__":
    main()
