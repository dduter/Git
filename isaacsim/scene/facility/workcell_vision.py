"""Triggered image acquisition and fixed overhead depth inspection."""

import numpy as np


class TriggeredFrame:
    """Expose a frame on normal render ticks, leaving the render product idle between requests."""

    def __init__(self, camera_path, annotator_name, resolution):
        self.camera_path = camera_path
        self.annotator_name = annotator_name
        self.resolution = resolution
        self.product = None
        self.annotator = None
        self.frame_started = None

    def acquire(self, frame_number):
        """Return (done, image). A completed request can return no image."""
        try:
            if self.frame_started is None:
                import omni.replicator.core as rep

                if self.product is None:
                    self.product = rep.create.render_product(self.camera_path, self.resolution)
                    self.annotator = rep.AnnotatorRegistry.get_annotator(self.annotator_name)
                    self.annotator.attach([self.product.path])
                self.product.hydra_texture.set_updates_enabled(True)
                self.frame_started = frame_number
                return False, None
            elapsed = frame_number - self.frame_started
            if elapsed < 4:
                return False, None
            data = self.annotator.get_data()
            if data is not None and np.size(data):
                image = np.array(data, copy=True)
                self.cancel()
                return True, image
            if elapsed < 16:
                return False, None
        except Exception as exc:
            print(f"[vision] {self.camera_path}: {exc}", flush=True)
        self.cancel()
        return True, None

    def cancel(self):
        if self.frame_started is not None:
            self.product.hydra_texture.set_updates_enabled(False)
            self.frame_started = None

    def close(self):
        self.cancel()
        if self.product is not None:
            self.annotator.detach([self.product.path])
            self.product.destroy()
            self.product = None


def measure_round_surface(depth, *, camera_z, focal_ratio, expected_z, radius, inner_fraction=0.70):
    """Measure a circular top surface in world metres relative to a vertical optical axis."""
    if depth is None:
        return None
    depth = np.squeeze(depth)
    if depth.ndim != 2:
        return None
    rows, cols = np.indices(depth.shape)
    focal_pixels = focal_ratio * depth.shape[1]
    valid = np.isfinite(depth) & (depth > 0)
    distance = np.where(valid, depth, 0.0)
    x = (cols + 0.5 - depth.shape[1] / 2) * distance / focal_pixels
    y = (depth.shape[0] / 2 - rows - 0.5) * distance / focal_pixels
    z = camera_z - distance
    r = np.hypot(x, y)
    top = valid & (np.abs(z - expected_z) <= 0.065) & (r < radius + 0.09)
    annulus = top & (r > radius * inner_fraction) & (r < radius * 0.96)
    if annulus.sum() < 100 or any(
        (annulus & (x * sx > 0) & (y * sy > 0)).sum() < 50
        for sx, sy in ((1, 1), (-1, 1), (1, -1), (-1, -1))
    ):
        return None

    a, b, height = np.linalg.lstsq(
        np.column_stack((x[annulus], y[annulus], np.ones(annulus.sum()))), z[annulus], rcond=None
    )[0]
    residual = np.abs(z - (a * x + b * y + height))
    surface = top & (residual < 0.004)
    if surface.sum() < 300:
        return None
    # Fit the rim across azimuths so the handle and small occlusions do not shift the centre.
    theta = np.arctan2(y[surface], x[surface])
    radius_samples = r[surface]
    angles = np.linspace(-np.pi, np.pi, 73)
    bins = np.clip(np.searchsorted(angles, theta, side="right") - 1, 0, 71)
    rim_r = np.full(72, np.nan)
    for index in np.unique(bins):
        rim_r[index] = np.max(radius_samples[bins == index])
    phi = (angles[:-1] + angles[1:]) / 2
    use = np.isfinite(rim_r) & (np.abs(rim_r - radius) < 0.055)
    design = np.column_stack((np.cos(phi), np.sin(phi), np.ones(phi.size)))
    for _ in range(3):
        if use.sum() < 45:
            return None
        dx, dy, fitted_radius = np.linalg.lstsq(design[use], rim_r[use], rcond=None)[0]
        use &= np.abs(rim_r - design @ (dx, dy, fitted_radius)) < 0.010
    if abs(fitted_radius - radius) > 0.025:
        return None
    return float(dx), float(dy), float(height), float(np.degrees(np.arctan(np.hypot(a, b))))
