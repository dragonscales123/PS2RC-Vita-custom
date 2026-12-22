"""The Vita's camera options (hle/vita/hle_vita_cam.h), compiled with the host gcc against tests/cfg/vita_cam_main.c."""
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
UP, DOWN, LEFT, RIGHT = 1, 2, 4, 8
DRAW, SAVE, CLOSE, OPEN = 1, 2, 4, 8


@pytest.fixture(scope="module")
def exe(tmp_path_factory):
    cc = shutil.which("gcc") or shutil.which("cc")
    if not cc:
        pytest.skip("no host C compiler")
    out = str(tmp_path_factory.mktemp("cam") / "vita_cam_t")
    subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-I", os.path.join(ROOT, "hle", "vita"),
                    os.path.join(HERE, "vita_cam_main.c"), "-o", out], check=True)
    return out


def seq(exe, frames):
    """frames: (paused, D-pad) -> per frame (to the game, result, row, (invert, sx, sy))"""
    r = subprocess.run([exe, "seq"], input="\n".join("%d %x" % f for f in frames), capture_output=True, text=True, check=True)
    return [(int(a, 16), int(b), int(w), (int(c), int(d), int(e))) for a, b, w, c, d, e in map(str.split, r.stdout.splitlines())]


def taps(*keys):
    return [f for k in keys for f in ((1, k), (1, 0))]


def test_axis(exe):
    assert subprocess.run([exe, "axis"], capture_output=True, text=True).stdout == "axis ok\n"


def test_not_paused_is_untouched(exe):
    keys = [UP, UP | LEFT, 0, DOWN, RIGHT, 0]
    r = seq(exe, [(0, k) for k in keys])
    assert [x[0] for x in r] == keys and all(x[1:] == (0, 0, (0, 100, 100)) for x in r)


def test_opens_toggles_and_closes(exe):
    r = seq(exe, [(1, 0)] + taps(RIGHT, DOWN, LEFT) + [(0, 0)])
    assert [x[1] for x in r] == [DRAW | OPEN, DRAW | SAVE, 0, DRAW, 0, DRAW | SAVE, 0, CLOSE]
    assert r[-1][3] == (3, 100, 100) and all(x[0] == 0 for x in r)


def test_rows_wrap_and_speeds_stop_at_limits(exe):
    r = seq(exe, taps(UP) + taps(*[LEFT] * 15) + taps(UP) + taps(*[RIGHT] * 15))
    assert r[-1][2:] == (2, (0, 20, 200))
    assert r[-2][1] == DRAW                                   # at the limit: nothing to save


def test_holding_counts_once(exe):
    assert seq(exe, [(1, RIGHT)] * 20)[-1][3][0] == 1


def test_direction_held_across_the_pause(exe):
    # held when the pause starts: no change; held when it ends: hidden from the game until let go
    r = seq(exe, [(0, UP), (1, UP), (1, 0), (1, DOWN), (0, DOWN), (0, 0), (0, DOWN)])
    assert [x[0] for x in r] == [UP, 0, 0, 0, 0, 0, DOWN] and r[1][2] == 0
