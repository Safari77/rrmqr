#!/usr/bin/env python3
"""Batch-generate distorted rMQR test images with exact ground-truth geometry."""

import argparse
import itertools
import json
import math
import os
import secrets
import sys

import cv2
import numpy as np


def save_bytes_atomic(dst_path: str, data: bytes) -> None:
    """Write bytes to a 0600 temp file in the target dir, fsync, and rename."""
    dst_dir = os.path.dirname(os.path.abspath(dst_path))
    tmp_path = os.path.join(dst_dir, f".tmp_rmqr_{secrets.token_hex(8)}")
    fd = -1
    try:
        fd = os.open(tmp_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        view = memoryview(data)
        total = 0
        while total < len(view):
            total += os.write(fd, view[total:])
        os.fsync(fd)
        os.close(fd)
        fd = -1
        os.replace(tmp_path, dst_path)
    except Exception:
        if fd >= 0:
            os.close(fd)
        if os.path.exists(tmp_path):
            os.unlink(tmp_path)
        raise


def parse_float_list(raw: str) -> list[float]:
    return [float(x.strip()) for x in raw.split(",") if x.strip()]


def parse_int_list(raw: str) -> list[int]:
    return [int(x.strip()) for x in raw.split(",") if x.strip()]


def infer_ecc_level(input_path: str) -> str | None:
    """Infer rMQR error correction level ('M' or 'H') from filename suffix (_M / _H)."""
    stem, _ = os.path.splitext(os.path.basename(input_path))
    upper = stem.upper()
    if upper.endswith("_H"):
        return "H"
    if upper.endswith("_M"):
        return "M"
    return None


def add_quiet_zone_clutter(
    padded: np.ndarray,
    margin_px: int,
    rng: np.random.Generator,
    gap_px: int = 8,
) -> np.ndarray:
    """Place dense text, borders, and fake 1:1:3:1:1 distractors outside the quiet zone."""
    out = padded.copy()
    h, w = out.shape[:2]
    x0, y0 = margin_px - gap_px, margin_px - gap_px
    x1, y1 = w - margin_px + gap_px, h - margin_px + gap_px

    # Box frame hugging the quiet zone boundary.
    cv2.rectangle(out, (x0, y0), (x1, y1), color=30, thickness=3)

    # Dense printed label text directly above and below.
    cv2.putText(
        out,
        "LOT 2026-12-03 SN:9948102A",
        (max(4, x0), max(18, y0 - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        25,
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        out,
        "EXP 2029-05 ISO/IEC 23941",
        (max(4, x0), min(h - 6, y1 + 24)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        25,
        2,
        cv2.LINE_AA,
    )

    # Vertical 1D-barcode-like bars along left/right margins to trigger false finder hits.
    for x in range(4, max(5, x0 - 6), 5):
        if rng.random() > 0.4:
            cv2.line(
                out, (x, y0), (x, y1), color=25, thickness=int(rng.integers(1, 4))
            )
    return out


def apply_wrinkle_warp(
    img: np.ndarray,
    amplitude_px: float = 6.0,
    wavelength_px: float = 90.0,
    phase: float = 0.0,
) -> np.ndarray:
    """Simulate a creased or wavy label surface (non-homographic, non-cylindrical)."""
    if amplitude_px == 0.0 or wavelength_px <= 0.0:
        return img.copy()
    h, w = img.shape[:2]
    yy, xx = np.indices((h, w), dtype=np.float32)
    wave = amplitude_px * np.sin(
        2.0 * np.pi * (xx * 0.8 + yy * 0.6) / wavelength_px + phase
    )
    map_x = (xx + wave * 0.4).astype(np.float32)
    map_y = (yy + wave).astype(np.float32)
    return cv2.remap(
        img,
        map_x,
        map_y,
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=140,
    )


def apply_hard_cast_shadow(
    img: np.ndarray,
    rng: np.random.Generator,
    darkness: float = 0.30,
    edge_softness_px: float = 4.0,
) -> np.ndarray:
    """Drop a sharp-edged shadow across part of the symbol to break local binarizers."""
    h, w = img.shape[:2]
    yy, xx = np.indices((h, w), dtype=np.float32)
    angle = rng.uniform(0.0, 2.0 * np.pi)
    cx = w * rng.uniform(0.3, 0.7)
    cy = h * rng.uniform(0.3, 0.7)
    signed_dist = (xx - cx) * np.cos(angle) + (yy - cy) * np.sin(angle)
    mask = 1.0 / (1.0 + np.exp(-signed_dist / max(edge_softness_px, 0.5)))
    gain = darkness + (1.0 - darkness) * mask
    return np.clip(img.astype(np.float32) * gain, 0, 255).astype(np.uint8)


def apply_directional_motion_blur(
    img: np.ndarray, length_px: int = 11, angle_deg: float = 15.0
) -> np.ndarray:
    """Simulate hand shake or conveyor motion blur along an arbitrary angle."""
    if length_px <= 1:
        return img.copy()
    k = np.zeros((length_px, length_px), dtype=np.float32)
    k[length_px // 2, :] = 1.0
    rot = cv2.getRotationMatrix2D((length_px / 2.0, length_px / 2.0), angle_deg, 1.0)
    k = cv2.warpAffine(k, rot, (length_px, length_px))
    s = float(k.sum())
    if s > 0:
        k /= s
    return cv2.filter2D(img, -1, k)


def apply_thermal_defects_and_scratches(
    img: np.ndarray,
    rng: np.random.Generator,
    n_scratches: int = 3,
    dead_streak: bool = True,
) -> np.ndarray:
    """Simulate dead thermal printhead streaks (white lines) and surface scratches."""
    out = img.copy()
    h, w = out.shape[:2]
    # Dead printhead column (white void streak).
    if dead_streak and w >= 5:
        dead_x = int(rng.integers(w // 5, max(w // 5 + 1, 4 * w // 5)))
        cv2.line(out, (dead_x, 0), (dead_x, h - 1), color=225, thickness=2)
    # Random diagonal scuffs/scratches.
    for _ in range(max(0, n_scratches)):
        p1 = (int(rng.integers(0, w)), int(rng.integers(0, h)))
        p2 = (int(rng.integers(0, w)), int(rng.integers(0, h)))
        val = int(rng.choice([30, 230]))
        cv2.line(out, p1, p2, color=val, thickness=int(rng.integers(1, 3)))
    return out


def apply_low_contrast_or_invert(
    img: np.ndarray, contrast: float = 0.25, invert: bool = False
) -> np.ndarray:
    """Compress dynamic range (simulating faded/laser-etched DPM) or invert polarity."""
    f = img.astype(np.float32)
    if invert:
        f = 255.0 - f
    mid = 128.0
    f = mid + (f - mid) * contrast
    return np.clip(f, 0, 255).astype(np.uint8)


def simulate_print_and_paper(
    gray: np.ndarray,
    rng: np.random.Generator,
    ink_bleed_px: int = 1,
    ink_level: int = 35,
    paper_level: int = 225,
    margin_px: int = 80,
    clutter: bool = False,
    clutter_gap_px: int = 8,
) -> np.ndarray:
    """Apply ink gain, padding, optional quiet-zone clutter, reflectance, and fiber grain."""
    if ink_bleed_px > 0:
        k = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * ink_bleed_px + 1, 2 * ink_bleed_px + 1)
        )
        gray = cv2.erode(gray, k)
    elif ink_bleed_px < 0:
        r = abs(ink_bleed_px)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        gray = cv2.dilate(gray, k)

    padded = cv2.copyMakeBorder(
        gray,
        margin_px,
        margin_px,
        margin_px,
        margin_px,
        cv2.BORDER_CONSTANT,
        value=255,
    )

    if clutter:
        padded = add_quiet_zone_clutter(
            padded, margin_px=margin_px, rng=rng, gap_px=clutter_gap_px
        )

    norm = padded.astype(np.float32) / 255.0
    printed = ink_level + norm * (paper_level - ink_level)
    grain = rng.normal(0.0, 2.5, printed.shape).astype(np.float32)
    return np.clip(printed + grain, 0, 255).astype(np.uint8)


def apply_cylindrical_warp(
    img: np.ndarray,
    radius_ratio: float,
    focal_ratio: float = 2.2,
    bg_value: int = 140,
) -> np.ndarray:
    """Wrap horizontally around a cylinder (radius_ratio <= 0 keeps image flat)."""
    if radius_ratio <= 0.0:
        return img.copy()

    h, w = img.shape[:2]
    cx = (w - 1) / 2.0
    cy = (h - 1) / 2.0
    radius = w * radius_ratio
    focal = w * focal_ratio

    yy, xx = np.indices((h, w), dtype=np.float32)
    xc = xx - cx
    yc = yy - cy

    valid = np.abs(xc) < radius
    safe_ratio = np.where(valid, xc / radius, 0.0)
    theta = np.arcsin(safe_ratio)
    depth = radius * (1.0 - np.cos(theta))

    map_x = np.where(valid, cx + radius * theta, -1.0).astype(np.float32)
    map_y = np.where(valid, cy + yc * (focal + depth) / focal, -1.0).astype(np.float32)

    warped = cv2.remap(
        img,
        map_x,
        map_y,
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=bg_value,
    )

    shade = np.where(valid, np.clip(np.cos(theta), 0.45, 1.0), 1.0)
    return np.clip(warped.astype(np.float32) * shade, 0, 255).astype(np.uint8)


def apply_perspective_tilt(
    img: np.ndarray,
    yaw_deg: float,
    pitch_deg: float,
    roll_deg: float,
    bg_value: int = 110,
) -> tuple[np.ndarray, np.ndarray]:
    """Apply 3D camera rotation via pinhole projection and return (image, H)."""
    h, w = img.shape[:2]
    cx = (w - 1) / 2.0
    cy = (h - 1) / 2.0
    focal = max(w, h) * 1.6

    rx, ry, rz = map(math.radians, (pitch_deg, yaw_deg, roll_deg))
    rot_x = np.array(
        [[1, 0, 0], [0, math.cos(rx), -math.sin(rx)], [0, math.sin(rx), math.cos(rx)]],
        dtype=np.float64,
    )
    rot_y = np.array(
        [[math.cos(ry), 0, math.sin(ry)], [0, 1, 0], [-math.sin(ry), 0, math.cos(ry)]],
        dtype=np.float64,
    )
    rot_z = np.array(
        [[math.cos(rz), -math.sin(rz), 0], [math.sin(rz), math.cos(rz), 0], [0, 0, 1]],
        dtype=np.float64,
    )
    rot = rot_z @ rot_y @ rot_x

    corners_3d = np.array(
        [[-cx, -cy, 0.0], [cx, -cy, 0.0], [cx, cy, 0.0], [-cx, cy, 0.0]],
        dtype=np.float64,
    )
    rotated = corners_3d @ rot.T
    z = rotated[:, 2] + focal * 1.25
    dst_pts = np.stack(
        [focal * rotated[:, 0] / z + cx, focal * rotated[:, 1] / z + cy], axis=1
    ).astype(np.float32)
    src_pts = np.array(
        [[0.0, 0.0], [w - 1.0, 0.0], [w - 1.0, h - 1.0], [0.0, h - 1.0]],
        dtype=np.float32,
    )

    min_x = min(0.0, float(np.floor(dst_pts[:, 0].min())))
    min_y = min(0.0, float(np.floor(dst_pts[:, 1].min())))
    max_x = max(float(w - 1), float(np.ceil(dst_pts[:, 0].max())))
    max_y = max(float(h - 1), float(np.ceil(dst_pts[:, 1].max())))

    dst_pts_shifted = dst_pts.copy()
    dst_pts_shifted[:, 0] -= min_x
    dst_pts_shifted[:, 1] -= min_y
    out_w = int(max_x - min_x) + 1
    out_h = int(max_y - min_y) + 1

    homography = cv2.getPerspectiveTransform(src_pts, dst_pts_shifted)
    warped = cv2.warpPerspective(
        img,
        homography,
        (out_w, out_h),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=bg_value,
    )
    return warped, homography


def apply_lighting_and_optics(
    img: np.ndarray,
    rng: np.random.Generator,
    blur_sigma: float,
    downscale: float,
    glare_strength: float = 45.0,
    noise_sigma: float = 5.0,
    shadow_darkness: float = 1.0,
    shadow_softness: float = 4.0,
    motion_blur_px: int = 0,
    motion_blur_angle: float = 15.0,
    contrast: float = 1.0,
    invert: bool = False,
) -> np.ndarray:
    """Apply lighting, shadow, glare, blur/motion blur, downscale, contrast/invert, and noise."""
    h, w = img.shape[:2]
    yy, xx = np.indices((h, w), dtype=np.float32)

    grad = 0.80 + 0.30 * (xx / max(w, 1) * 0.7 + yy / max(h, 1) * 0.3)
    lit = img.astype(np.float32) * grad

    if glare_strength > 0.0:
        gx = w * rng.uniform(0.25, 0.75)
        gy = h * rng.uniform(0.30, 0.70)
        sigma_x, sigma_y = w * 0.14, h * 0.22
        glare = glare_strength * np.exp(
            -(((xx - gx) ** 2) / (2 * sigma_x**2) + ((yy - gy) ** 2) / (2 * sigma_y**2))
        )
        lit = lit + glare

    out = np.clip(lit, 0, 255).astype(np.uint8)

    if 0.0 <= shadow_darkness < 1.0:
        out = apply_hard_cast_shadow(
            out,
            rng=rng,
            darkness=shadow_darkness,
            edge_softness_px=shadow_softness,
        )

    if motion_blur_px > 1:
        out = apply_directional_motion_blur(
            out, length_px=motion_blur_px, angle_deg=motion_blur_angle
        )

    if blur_sigma > 0.0:
        out = cv2.GaussianBlur(out, (0, 0), sigmaX=blur_sigma)

    if 0.0 < downscale < 1.0:
        out_w = max(1, int(round(w * downscale)))
        out_h = max(1, int(round(h * downscale)))
        out = cv2.resize(out, (out_w, out_h), interpolation=cv2.INTER_AREA)

    if contrast != 1.0 or invert:
        out = apply_low_contrast_or_invert(out, contrast=contrast, invert=invert)

    if noise_sigma > 0.0:
        noise = rng.normal(0.0, noise_sigma, out.shape).astype(np.float32)
        out = np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    return out


def project_points(
    pts_src: np.ndarray,
    margin_px: int,
    padded_shape: tuple[int, int],
    tilted_shape: tuple[int, int],
    out_shape: tuple[int, int],
    radius_ratio: float,
    focal_ratio: float,
    homography: np.ndarray,
    wrinkle_amplitude: float = 0.0,
    wrinkle_wavelength: float = 90.0,
    wrinkle_phase: float = 0.0,
) -> tuple[np.ndarray, bool, bool]:
    """Forward-project input pixel-center coordinates through pad -> cylinder -> tilt -> wrinkle -> resize."""
    h, w = padded_shape
    tilt_h, tilt_w = tilted_shape
    out_h, out_w = out_shape
    cx = (w - 1) / 2.0
    cy = (h - 1) / 2.0

    # 1. Padding translation.
    pts = pts_src.astype(np.float64) + float(margin_px)

    # 2. Forward cylindrical projection (exact inverse of cv2.remap warp).
    visible_on_cylinder = True
    if radius_ratio > 0.0:
        radius = w * radius_ratio
        focal = w * focal_ratio
        theta = (pts[:, 0] - cx) / radius
        if np.any(np.abs(theta) >= (math.pi / 2.0 - 1e-3)):
            visible_on_cylinder = False
        theta_clamped = np.clip(theta, -math.pi / 2.0 + 1e-3, math.pi / 2.0 - 1e-3)
        depth = radius * (1.0 - np.cos(theta_clamped))
        x2 = cx + radius * np.sin(theta_clamped)
        y2 = cy + (pts[:, 1] - cy) * focal / (focal + depth)
        pts = np.stack([x2, y2], axis=1)

    # 3. Perspective homography.
    ones = np.ones((pts.shape[0], 1), dtype=np.float64)
    proj = np.concatenate([pts, ones], axis=1) @ homography.T
    pts = proj[:, :2] / proj[:, 2:3]

    # 3b. Forward wrinkle warp (exact inverse of apply_wrinkle_warp's cv2.remap).
    if wrinkle_amplitude != 0.0 and wrinkle_wavelength > 0.0:
        k = 2.0 * math.pi / wrinkle_wavelength
        s_src = 0.8 * pts[:, 0] + 0.6 * pts[:, 1]
        s = s_src.copy()
        for _ in range(8):
            g = s + 0.92 * wrinkle_amplitude * np.sin(k * s + wrinkle_phase) - s_src
            gp = np.maximum(
                0.1, 1.0 + 0.92 * wrinkle_amplitude * k * np.cos(k * s + wrinkle_phase)
            )
            s = s - g / gp
        wave = wrinkle_amplitude * np.sin(k * s + wrinkle_phase)
        pts[:, 0] = pts[:, 0] - 0.4 * wave
        pts[:, 1] = pts[:, 1] - wave

    # 4. OpenCV resize pixel-center scaling.
    sx = out_w / float(tilt_w)
    sy = out_h / float(tilt_h)
    pts[:, 0] = (pts[:, 0] + 0.5) * sx - 0.5
    pts[:, 1] = (pts[:, 1] + 0.5) * sy - 0.5

    in_bounds = bool(
        visible_on_cylinder
        and np.all(pts[:, 0] >= 0.0)
        and np.all(pts[:, 0] <= out_w - 1.0)
        and np.all(pts[:, 1] >= 0.0)
        and np.all(pts[:, 1] <= out_h - 1.0)
    )
    return pts, visible_on_cylinder, in_bounds


def draw_debug_overlay(
    gray: np.ndarray,
    corners: np.ndarray,
    top_edge: np.ndarray,
    bottom_edge: np.ndarray,
) -> np.ndarray:
    """Render ground-truth curved edges and numbered corners for visual QA."""
    vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    cv2.polylines(vis, [np.round(top_edge).astype(np.int32)], False, (0, 220, 0), 1)
    cv2.polylines(vis, [np.round(bottom_edge).astype(np.int32)], False, (0, 220, 0), 1)
    cv2.line(
        vis,
        tuple(np.round(corners[0]).astype(int)),
        tuple(np.round(corners[3]).astype(int)),
        (0, 220, 0),
        1,
    )
    cv2.line(
        vis,
        tuple(np.round(corners[1]).astype(int)),
        tuple(np.round(corners[2]).astype(int)),
        (0, 220, 0),
        1,
    )
    # Highlight top-left finder corner in red, remaining corners in cyan.
    for idx, pt in enumerate(corners):
        color = (0, 0, 255) if idx == 0 else (255, 200, 0)
        cv2.circle(vis, tuple(np.round(pt).astype(int)), 3, color, -1)
    return vis


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Sweep cylindrical curvature, tilt, blur, and JPEG quality on an rMQR image."
    )
    parser.add_argument("input_png", help="Path to clean high-res rMQR PNG")
    parser.add_argument(
        "output_dir", help="Directory for distorted JPEGs and ground_truth.json"
    )
    parser.add_argument(
        "--quiet-zone-px",
        type=float,
        default=0.0,
        help="Quiet-zone width in pixels already present on each side of input_png (default: 0)",
    )
    parser.add_argument(
        "--radii",
        default="0,1.2,0.75",
        help="Comma-separated cylinder radius ratios; 0 means flat (default: 0,1.2,0.75)",
    )
    parser.add_argument(
        "--yaws", default="0,20,-20", help="Comma-separated yaw angles in degrees"
    )
    parser.add_argument(
        "--pitches", default="0,15", help="Comma-separated pitch angles in degrees"
    )
    parser.add_argument(
        "--rolls", default="0", help="Comma-separated roll angles in degrees"
    )
    parser.add_argument(
        "--blurs", default="0.0,1.0,2.0", help="Comma-separated Gaussian blur sigmas"
    )
    parser.add_argument(
        "--qualities", default="90,60,35", help="Comma-separated JPEG qualities (1-100)"
    )
    parser.add_argument(
        "--margin-px", type=int, default=80, help="White padding before warp"
    )
    parser.add_argument(
        "--downscale", type=float, default=0.5, help="Final scale factor (0, 1]"
    )
    parser.add_argument(
        "--edge-samples",
        type=int,
        default=9,
        help="Points sampled along top/bottom arcs",
    )
    parser.add_argument(
        "--glare",
        type=float,
        default=45.0,
        help="Specular glare intensity (0 disables)",
    )
    parser.add_argument(
        "--noise", type=float, default=5.0, help="Gaussian sensor noise sigma"
    )
    parser.add_argument(
        "--ink-bleed-px", type=int, default=1, help="Ink gain kernel radius in px"
    )
    parser.add_argument(
        "--clutter",
        action="store_true",
        help="Add border frame, label text, and 1D-barcode distractors outside the quiet zone",
    )
    parser.add_argument(
        "--clutter-gap-px",
        type=int,
        default=8,
        help="Gap in px outside the padded image border for quiet-zone clutter (default: 8)",
    )
    parser.add_argument(
        "--wrinkle-amplitude",
        type=float,
        default=0.0,
        help="Non-homographic sinusoidal wrinkle amplitude in px (0 disables; e.g. 6.0)",
    )
    parser.add_argument(
        "--wrinkle-wavelength",
        type=float,
        default=90.0,
        help="Sinusoidal wrinkle wavelength in px (default: 90.0)",
    )
    parser.add_argument(
        "--wrinkle-phase",
        type=float,
        default=None,
        help="Fixed wrinkle phase in radians (default: randomized per sample)",
    )
    parser.add_argument(
        "--shadow-darkness",
        type=float,
        default=1.0,
        help="Hard cast shadow gain in [0, 1); 1.0 disables (e.g. 0.30)",
    )
    parser.add_argument(
        "--shadow-softness",
        type=float,
        default=4.0,
        help="Hard cast shadow edge softness in px (default: 4.0)",
    )
    parser.add_argument(
        "--motion-blur-px",
        type=int,
        default=0,
        help="Directional motion blur kernel length in px (<=1 disables; e.g. 11)",
    )
    parser.add_argument(
        "--motion-blur-angle",
        type=float,
        default=None,
        help="Directional motion blur angle in degrees (default: randomized per sample)",
    )
    parser.add_argument(
        "--thermal-defects",
        action="store_true",
        help="Add a dead thermal printhead white streak and surface scratches",
    )
    parser.add_argument(
        "--scratches",
        type=int,
        default=None,
        help="Number of random surface scratches (defaults to 3 with --thermal-defects, 0 otherwise)",
    )
    parser.add_argument(
        "--contrast",
        type=float,
        default=1.0,
        help="Dynamic range contrast multiplier in (0, 1]; 1.0 disables (e.g. 0.25)",
    )
    parser.add_argument(
        "--invert",
        action="store_true",
        help="Invert image polarity (light modules on dark background)",
    )
    parser.add_argument(
        "--max-samples", type=int, default=0, help="Optional cap via random subset"
    )
    parser.add_argument("--seed", type=int, default=42, help="Master RNG seed")
    parser.add_argument(
        "--ecc-level",
        choices=["M", "H"],
        default=None,
        help="rMQR error correction level ('M' or 'H'); auto-inferred from _M/_H filename suffix if omitted",
    )
    parser.add_argument(
        "--draw-overlays",
        action="store_true",
        help="Also save PNG overlays showing projected ground-truth corners and curved edges",
    )
    return parser


def main() -> int:
    args = build_arg_parser().parse_args()

    raw = cv2.imread(args.input_png, cv2.IMREAD_GRAYSCALE)
    if raw is None:
        sys.stderr.write(f"Failed to read input image: {args.input_png}\n")
        return 1

    h0, w0 = raw.shape[:2]
    qz = args.quiet_zone_px
    if qz * 2 >= min(h0, w0):
        sys.stderr.write("--quiet-zone-px is too large for input image dimensions\n")
        return 1

    os.makedirs(args.output_dir, exist_ok=True)
    overlay_dir = os.path.join(args.output_dir, "overlays")
    if args.draw_overlays:
        os.makedirs(overlay_dir, exist_ok=True)

    # Outer symbol boundary in OpenCV pixel-center coordinates: [TL, TR, BR, BL].
    x_min, x_max = qz - 0.5, w0 - qz - 0.5
    y_min, y_max = qz - 0.5, h0 - qz - 0.5
    src_corners = np.array(
        [[x_min, y_min], [x_max, y_min], [x_max, y_max], [x_min, y_max]],
        dtype=np.float64,
    )
    edge_xs = np.linspace(x_min, x_max, max(2, args.edge_samples))
    src_top = np.stack([edge_xs, np.full_like(edge_xs, y_min)], axis=1)
    src_bottom = np.stack([edge_xs, np.full_like(edge_xs, y_max)], axis=1)

    combos = list(
        itertools.product(
            parse_float_list(args.radii),
            parse_float_list(args.yaws),
            parse_float_list(args.pitches),
            parse_float_list(args.rolls),
            parse_float_list(args.blurs),
            parse_int_list(args.qualities),
        )
    )

    master_rng = np.random.default_rng(args.seed)
    if args.max_samples > 0 and args.max_samples < len(combos):
        indices = master_rng.choice(len(combos), size=args.max_samples, replace=False)
        combos = [combos[int(i)] for i in sorted(indices)]

    focal_ratio = 2.2
    records: list[dict[str, object]] = []

    for idx, (radius_ratio, yaw, pitch, roll, blur_sigma, quality) in enumerate(combos):
        sample_rng = np.random.default_rng(args.seed + idx * 1009)

        printed = simulate_print_and_paper(
            raw,
            rng=sample_rng,
            ink_bleed_px=args.ink_bleed_px,
            margin_px=args.margin_px,
            clutter=args.clutter,
            clutter_gap_px=args.clutter_gap_px,
        )
        padded_shape = printed.shape[:2]

        curved = apply_cylindrical_warp(
            printed, radius_ratio=radius_ratio, focal_ratio=focal_ratio
        )
        tilted, homography = apply_perspective_tilt(
            curved, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll
        )

        wrinkle_phase = 0.0
        distorted = tilted
        if args.wrinkle_amplitude != 0.0:
            wrinkle_phase = (
                float(args.wrinkle_phase)
                if args.wrinkle_phase is not None
                else float(sample_rng.uniform(0.0, 2.0 * math.pi))
            )
            distorted = apply_wrinkle_warp(
                distorted,
                amplitude_px=args.wrinkle_amplitude,
                wavelength_px=args.wrinkle_wavelength,
                phase=wrinkle_phase,
            )

        n_scratches = (
            args.scratches
            if args.scratches is not None
            else (3 if args.thermal_defects else 0)
        )
        if args.thermal_defects or n_scratches > 0:
            distorted = apply_thermal_defects_and_scratches(
                distorted,
                rng=sample_rng,
                n_scratches=n_scratches,
                dead_streak=args.thermal_defects,
            )

        motion_blur_angle = 0.0
        if args.motion_blur_px > 1:
            motion_blur_angle = (
                float(args.motion_blur_angle)
                if args.motion_blur_angle is not None
                else float(sample_rng.uniform(0.0, 180.0))
            )

        final_img = apply_lighting_and_optics(
            distorted,
            rng=sample_rng,
            blur_sigma=blur_sigma,
            downscale=args.downscale,
            glare_strength=args.glare,
            noise_sigma=args.noise,
            shadow_darkness=args.shadow_darkness,
            shadow_softness=args.shadow_softness,
            motion_blur_px=args.motion_blur_px,
            motion_blur_angle=motion_blur_angle,
            contrast=args.contrast,
            invert=args.invert,
        )

        # Project corners and curved top/bottom polylines identically.
        all_src = np.vstack([src_corners, src_top, src_bottom])
        all_dst, vis_cyl, in_bounds = project_points(
            all_src,
            margin_px=args.margin_px,
            padded_shape=padded_shape,
            tilted_shape=tilted.shape[:2],
            out_shape=final_img.shape[:2],
            radius_ratio=radius_ratio,
            focal_ratio=focal_ratio,
            homography=homography,
            wrinkle_amplitude=args.wrinkle_amplitude,
            wrinkle_wavelength=args.wrinkle_wavelength,
            wrinkle_phase=wrinkle_phase,
        )
        n_edge = len(edge_xs)
        dst_corners = all_dst[:4]
        dst_top = all_dst[4 : 4 + n_edge]
        dst_bottom = all_dst[4 + n_edge :]

        filename = f"rmqr_{idx:04d}.jpg"
        ok, encoded = cv2.imencode(
            ".jpg", final_img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)]
        )
        if not ok:
            sys.stderr.write(f"JPEG encoding failed on sample {idx}\n")
            return 1
        save_bytes_atomic(os.path.join(args.output_dir, filename), encoded.tobytes())

        if args.draw_overlays:
            overlay = draw_debug_overlay(final_img, dst_corners, dst_top, dst_bottom)
            ok_ov, enc_ov = cv2.imencode(".png", overlay)
            if ok_ov:
                save_bytes_atomic(
                    os.path.join(overlay_dir, f"rmqr_{idx:04d}_gt.png"),
                    enc_ov.tobytes(),
                )

        sample_params: dict[str, object] = {
            "radius_ratio": radius_ratio,
            "yaw_deg": yaw,
            "pitch_deg": pitch,
            "roll_deg": roll,
            "blur_sigma": blur_sigma,
            "jpeg_quality": int(quality),
            "downscale": args.downscale,
            "ink_bleed_px": args.ink_bleed_px,
        }
        if args.clutter:
            sample_params["clutter"] = True
            sample_params["clutter_gap_px"] = args.clutter_gap_px
        if args.wrinkle_amplitude != 0.0:
            sample_params["wrinkle_amplitude_px"] = args.wrinkle_amplitude
            sample_params["wrinkle_wavelength_px"] = args.wrinkle_wavelength
            sample_params["wrinkle_phase_rad"] = round(wrinkle_phase, 4)
        if 0.0 <= args.shadow_darkness < 1.0:
            sample_params["shadow_darkness"] = args.shadow_darkness
            sample_params["shadow_softness_px"] = args.shadow_softness
        if args.motion_blur_px > 1:
            sample_params["motion_blur_px"] = args.motion_blur_px
            sample_params["motion_blur_angle_deg"] = round(motion_blur_angle, 2)
        if args.thermal_defects or n_scratches > 0:
            sample_params["thermal_defects"] = bool(args.thermal_defects)
            sample_params["scratches"] = n_scratches
        if args.contrast != 1.0:
            sample_params["contrast"] = args.contrast
        if args.invert:
            sample_params["invert"] = True

        records.append(
            {
                "id": idx,
                "filename": filename,
                "width": int(final_img.shape[1]),
                "height": int(final_img.shape[0]),
                "in_bounds": in_bounds,
                "visible_on_cylinder": vis_cyl,
                "params": sample_params,
                "corners": [
                    [round(float(x), 3), round(float(y), 3)] for x, y in dst_corners
                ],
                "top_edge": [
                    [round(float(x), 3), round(float(y), 3)] for x, y in dst_top
                ],
                "bottom_edge": [
                    [round(float(x), 3), round(float(y), 3)] for x, y in dst_bottom
                ],
            }
        )

    ecc_level: str | None = args.ecc_level or infer_ecc_level(args.input_png)

    manifest = {
        "source_image": os.path.basename(args.input_png),
        "ecc_level": ecc_level,
        "source_size": [int(w0), int(h0)],
        "quiet_zone_px": args.quiet_zone_px,
        "corner_order": ["top_left_finder", "top_right", "bottom_right", "bottom_left"],
        "coordinate_system": "opencv_pixel_center",
        "samples": records,
    }
    manifest_bytes = (json.dumps(manifest, indent=2) + "\n").encode("utf-8")
    save_bytes_atomic(
        os.path.join(args.output_dir, "ground_truth.json"), manifest_bytes
    )

    sys.stdout.write(
        f"Generated {len(records)} images and ground_truth.json in {args.output_dir}\n"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
