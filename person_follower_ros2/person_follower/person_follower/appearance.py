"""Torso HSV appearance extraction and similarity matching for target lock-on."""

from typing import Optional

import cv2
import numpy as np

from person_follower.types import AppearanceFeature, Detection


def _extract_region_hist(bgr_patch: np.ndarray) -> Optional[tuple]:
    if bgr_patch is None or bgr_patch.size == 0:
        return None
    if bgr_patch.shape[0] < 8 or bgr_patch.shape[1] < 8:
        return None

    hsv = cv2.cvtColor(bgr_patch, cv2.COLOR_BGR2HSV)
    # 2D Hue-Saturation histogram (16 x 8 bins) captures clothing color while
    # staying moderately robust to brightness shifts outdoors.
    hs_hist = cv2.calcHist([hsv], [0, 1], None, [16, 8], [0, 180, 0, 256]).astype(np.float32)
    hs_sum = float(hs_hist.sum())
    if hs_sum <= 1e-6:
        return None
    hs_hist = (hs_hist / hs_sum).reshape(-1)

    v_hist = cv2.calcHist([hsv], [2], None, [8], [0, 256]).astype(np.float32)
    v_sum = float(v_hist.sum())
    if v_sum <= 1e-6:
        return None
    v_hist = (v_hist / v_sum).reshape(-1)
    return (hs_hist, v_hist)


def extract_appearance(bgr_image: np.ndarray, det: Detection) -> Optional[AppearanceFeature]:
    """Extract upper-body and optional lower-body HSV histograms from a person box."""
    if bgr_image is None or bgr_image.size == 0:
        return None
    img_h, img_w = bgr_image.shape[:2]

    x1 = max(0, min(img_w - 1, int(round(det.x1))))
    y1 = max(0, min(img_h - 1, int(round(det.y1))))
    x2 = max(x1 + 1, min(img_w, int(round(det.x2))))
    y2 = max(y1 + 1, min(img_h, int(round(det.y2))))

    box_w = x2 - x1
    box_h = y2 - y1
    if box_w < 16 or box_h < 24:
        return None

    # Upper torso (shirt/jacket/backpack area): central 50% width, 18%..52% height.
    ux1 = x1 + int(box_w * 0.25)
    ux2 = x1 + int(box_w * 0.75)
    uy1 = y1 + int(box_h * 0.18)
    uy2 = y1 + int(box_h * 0.52)
    upper = _extract_region_hist(bgr_image[uy1:uy2, ux1:ux2])
    if upper is None:
        return None

    # Lower body (pants/skirt): central 44% width, 54%..85% height.
    # Skip if box bottom is heavily clipped at the bottom edge of the image.
    lower = None
    if det.y2 < img_h - 6:
        lx1 = x1 + int(box_w * 0.28)
        lx2 = x1 + int(box_w * 0.72)
        ly1 = y1 + int(box_h * 0.54)
        ly2 = y1 + int(box_h * 0.85)
        lower = _extract_region_hist(bgr_image[ly1:ly2, lx1:lx2])

    return AppearanceFeature(
        upper_hs=upper[0],
        upper_v=upper[1],
        lower_hs=lower[0] if lower is not None else None,
        lower_v=lower[1] if lower is not None else None,
    )


def _bhattacharyya_coeff(hist_a: np.ndarray, hist_b: np.ndarray) -> float:
    prod = np.maximum(hist_a, 0.0) * np.maximum(hist_b, 0.0)
    return float(np.clip(np.sum(np.sqrt(prod)), 0.0, 1.0))


def compare_appearance(feat_a: Optional[AppearanceFeature], feat_b: Optional[AppearanceFeature]) -> float:
    """Return similarity score in [0.0, 1.0]; higher means more similar."""
    if feat_a is None or feat_b is None:
        return 0.0

    upper_hs_sim = _bhattacharyya_coeff(feat_a.upper_hs, feat_b.upper_hs)
    upper_v_sim = _bhattacharyya_coeff(feat_a.upper_v, feat_b.upper_v)
    upper_sim = 0.80 * upper_hs_sim + 0.20 * upper_v_sim

    if feat_a.lower_hs is not None and feat_b.lower_hs is not None:
        lower_hs_sim = _bhattacharyya_coeff(feat_a.lower_hs, feat_b.lower_hs)
        lower_v_sim = _bhattacharyya_coeff(feat_a.lower_v, feat_b.lower_v)
        lower_sim = 0.80 * lower_hs_sim + 0.20 * lower_v_sim
        return float(0.68 * upper_sim + 0.32 * lower_sim)

    return float(upper_sim)


def blend_appearance(
    template: AppearanceFeature,
    observation: AppearanceFeature,
    alpha: float = 0.05,
) -> AppearanceFeature:
    """Slowly update template histograms via exponential moving average."""
    a = float(np.clip(alpha, 0.0, 1.0))

    def _ema(old: np.ndarray, new: np.ndarray) -> np.ndarray:
        mixed = (1.0 - a) * old + a * new
        s = float(mixed.sum())
        return (mixed / s).astype(np.float32) if s > 1e-6 else old

    upper_hs = _ema(template.upper_hs, observation.upper_hs)
    upper_v = _ema(template.upper_v, observation.upper_v)

    lower_hs = template.lower_hs
    lower_v = template.lower_v
    if observation.lower_hs is not None and observation.lower_v is not None:
        if lower_hs is None or lower_v is None:
            lower_hs = observation.lower_hs.copy()
            lower_v = observation.lower_v.copy()
        else:
            lower_hs = _ema(lower_hs, observation.lower_hs)
            lower_v = _ema(lower_v, observation.lower_v)

    return AppearanceFeature(
        upper_hs=upper_hs,
        upper_v=upper_v,
        lower_hs=lower_hs,
        lower_v=lower_v,
    )
