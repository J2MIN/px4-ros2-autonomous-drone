import math
import random
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ground_check import GroundCheck, fit, position
from rs4_person_tracker.geolocate import Camera, rotation

CAM = Camera([384.46, 0, 326.97, 0, 384.07, 245.69, 0, 0, 1], [-.0565, .0671, -.00082, .00087, -.0220], 640, 480, True)


def record(f, r, h, g, mount=(0, 0, 0), noise=0, rnd=None):
    b = (rotation(*g) @ rotation(*mount)).T @ np.array([f, r, h])
    u, v = CAM.project(b)
    if noise:
        u, v = u+rnd.gauss(0, noise), v+rnd.gauss(0, noise)
    return {'u': u, 'v': v, 'height': h, 'gimbal': g, 'forward': f, 'right': r}


def test_position_low_height():
    p = position(CAM, record(1.5, 0.3, 0.6, (0, -25, 0)))
    assert p[0] == pytest.approx(1.5, abs=1e-3) and p[1] == pytest.approx(0.3, abs=1e-3)


def test_fit_recovers_mount():
    rnd = random.Random(4)
    pts = [(1, 0), (1.5, .4), (1.5, -.4), (2.2, 0), (2.2, .6)]
    rec = [record(f, r, 1.2, (-2.5, -35, .5), (3.0, -2.0, 1.5), .5, rnd) for f, r in pts]
    m = fit(CAM, rec)
    assert m == pytest.approx((3, -2, 1.5), abs=.5)
    assert fit(CAM, rec[:2]) is None


def test_store(tmp_path):
    g = GroundCheck(tmp_path/'m.json')
    for f in (1, 1.5, 2):
        g.add(record(f, 0, 1.2, (0, -35, 0), (0, -2, 0)))
    g = GroundCheck(tmp_path/'m.json')
    r = g.report(CAM)
    assert len(r['records']) == 3 and r['raw'][2]['percent'] > 5 and r['fitted'][2]['percent'] < .5
    g.delete(2)
    assert [x['id'] for x in g.records] == [1, 3]
