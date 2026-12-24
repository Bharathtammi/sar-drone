"""The replay camera must agree with sar.geo: a marker at a known ground position has to appear
exactly where geo.ground_offset_to_image says, for any heading. Otherwise victim positions are wrong."""
import pytest

np = pytest.importorskip("numpy")
cv2 = pytest.importorskip("cv2")

from sar import geo  # noqa: E402
from sar.replay import ReplayCamera, World  # noqa: E402


@pytest.mark.parametrize("heading", [0, 30, 90, 215])
def test_render_matches_geo(heading):
    gsd = 0.05
    img = np.zeros((2000, 2000, 3), np.uint8)              # 100 m x 100 m world
    marker_ne = (55.0, 47.0)                                  # north, east of SW corner
    mx = int(marker_ne[1] / gsd)
    my = int(img.shape[0] - marker_ne[0] / gsd)
    cv2.circle(img, (mx, my), 8, (255, 255, 255), -1)
    world = World(img, gsd, [marker_ne], [])
    cam = ReplayCamera(world, vehicle=None, hfov_deg=66, vfov_deg=52, noise_sigma=0, jpeg_quality=100)

    drone_ne, alt = (50.0, 50.0), 20.0
    frame = cam.render(*drone_ne, alt, heading)
    ys, xs = np.nonzero(frame[:, :, 0] > 128)
    assert len(xs), "marker not visible"
    cx, cy = xs.mean() / frame.shape[1], ys.mean() / frame.shape[0]

    ecx, ecy = geo.ground_offset_to_image(marker_ne[0] - drone_ne[0], marker_ne[1] - drone_ne[1],
                                          alt, heading, 66, 52)
    assert cx == pytest.approx(ecx, abs=0.01)
    assert cy == pytest.approx(ecy, abs=0.01)
