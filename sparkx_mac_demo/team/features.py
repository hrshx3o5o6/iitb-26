"""Per-blob features. The same function is used at run time and when building the training set."""
import cv2
import numpy as np

FEATURE_NAMES = [
    "thermal_peak_rel_k",     # hottest pixel minus 300 K
    "thermal_mean_rel_k",     # mean of the blob minus 300 K
    "width_m",                # blob width from depth and focal length
    "height_m",               # blob height
    "aspect_h_over_w",
    "sat_mean",               # mean HSV saturation, 0..1 (flat grey drums and lockers are ~0)
    "skin_frac",              # fraction of pixels in a skin tone (a head is visible)
    "lum_std",                # texture: clothing and pants vary, uniform metal does not
]
THERMAL_ONLY = [0, 1, 2, 3, 4]


def blob_features(thermal_k, rgb, depth_m, sub_mask, bbox, focal_px):
    """Feature vector for one warm blob, or None when there is no usable depth.

    sub_mask: boolean (h, w) mask of the blob inside bbox = (x, y, w, h).
    Returns (features, depth_m_median).
    """
    x, y, w, h = bbox
    depth_v = depth_m[y:y + h, x:x + w][sub_mask]
    depth_v = depth_v[np.isfinite(depth_v) & (depth_v > 0.3)]
    if depth_v.size == 0:
        return None
    d = float(np.median(depth_v))
    k = thermal_k[y:y + h, x:x + w][sub_mask]
    width_m = w * d / focal_px
    height_m = h * d / focal_px

    crop = rgb[y:y + h, x:x + w]
    px = crop[sub_mask].astype(np.float32) / 255.0
    r, g, b = px[:, 0], px[:, 1], px[:, 2]
    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    sat = (mx - mn) / np.maximum(mx, 1e-6)
    skin = (r > g) & (g > b) & (sat > 0.15) & (sat < 0.45) & (mx > 0.47) & ((r - g) < 0.35)
    lum = 0.299 * r + 0.587 * g + 0.114 * b

    feats = np.array([
        float(k.max()) - 300.0,
        float(k.mean()) - 300.0,
        width_m,
        height_m,
        height_m / max(width_m, 0.05),
        float(sat.mean()),
        float(skin.mean()),
        float(lum.std()),
    ], dtype=np.float64)
    return feats, d


def label_components(mask):
    """8-connected components of a boolean mask, dropping the background. Returns (n, labels, stats)."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    return n, labels, stats
