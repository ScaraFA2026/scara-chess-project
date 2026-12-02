"""Radial team-head features from the v6_team_rotation_209 training run."""
import cv2
import numpy as np


axis = np.arange(96, dtype=np.float32) - 47.5
radius = np.hypot(axis[:, None], axis[None, :])
# Each annulus contributes intensity and signed local-contrast percentiles.
# The outer bins capture the sticker rim. The colors share the same transform.
ring = np.minimum((radius / 3.5).astype(int), 15).ravel() * 256
levels = np.array([.015,.04,.08,.15,.23,.33,.42,.50,.58,.67,.77,.85,.92,.96,.985])


def quantiles(values):
    indices = ring + np.rint(np.clip(values.ravel(), 0, 1)*255).astype(int)
    cumulative = np.bincount(indices, minlength=16*256).reshape(16,256).cumsum(1)
    # Offset each CDF into its own sorted interval for a single binary search.
    stride = cumulative[:, -1].max()+2
    offsets = (np.arange(16)*stride)[:, None]
    target = np.ceil(cumulative[:, -1:] * levels) + offsets
    return (np.searchsorted((cumulative+offsets).ravel(),target) % 256).astype(np.float32)/255


def radial_view(t):
    lum = quantiles(t)
    mid = np.median(lum[2:8,7])
    span = max(.08, float(lum[:9,-2].max()-lum[:9,1].min()))
    normalized = np.clip(.5 + .60*(lum-mid)/span, 0, 1)
    detail = t - cv2.GaussianBlur(t, (0,0), 7)
    signed = quantiles(.5 + 2.5*detail/span)
    return cv2.resize(np.hstack((lum, normalized, signed)), (96,96), interpolation=cv2.INTER_LINEAR)
