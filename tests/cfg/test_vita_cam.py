"""The Vita's camera options (hle/vita/hle_vita_cam.h), compiled with the host gcc against tests/cfg/vita_cam_main.c."""
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
SEL, UP, DOWN, LEFT, RIGHT, TRI, CROSS, CIRCLE, SQUARE, OTHER = (1 << i for i in range(10))
CHANGED, SAVE = 1, 2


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
    r = subprocess.run([exe, "seq"], input="\n".join("%x" % f for f in frames), capture_output=True, text=True, check=True)
    rows = [ln.split() for ln in r.stdout.splitlines()]
    return [(int(a, 16), int(b), (int(c), int(d), int(e))) for a, b, c, d, e in rows]


def test_axis(exe):
    assert subprocess.run([exe, "axis"], capture_output=True, text=True).stdout == "axis ok\n"


def test_toggles_hidden_from_game_and_saved_once(exe):
    r = seq(exe, [SEL, SEL | UP, SEL | UP, SEL, SEL | LEFT, SEL, 0, 0])
    assert all(p == 0 for p, _, _ in r)                       # neither SELECT nor the keys reach the game
    assert [x for _, x, _ in r] == [0, CHANGED, 0, 0, CHANGED, 0, SAVE, 0]
    assert r[1][2] == (1, 100, 100) and r[-1][2] == (3, 100, 100)


def test_speed_steps_and_limits(exe):
    r = seq(exe, [SEL] + [SEL | TRI, SEL] * 15 + [SEL | SQUARE, SEL] * 15 + [0])
    assert r[-1][2] == (0, 20, 200)


def test_select_alone_is_a_tap_on_release(exe):
    r = seq(exe, [SEL, SEL, SEL] + [0] * 8)
    assert [p for p, _, _ in r] == [0, 0, 0] + [SEL] * 6 + [0, 0]
    assert r[-1][2] == (0, 100, 100) and all(x == 0 for _, x, _ in r)


def test_key_released_after_select_does_not_leak(exe):
    r = seq(exe, [SEL, SEL | CROSS, CROSS, CROSS, 0, CROSS])
    assert [p for p, _, _ in r] == [0, 0, 0, 0, 0, CROSS]


def test_other_buttons_untouched(exe):
    assert [p for p, _, _ in seq(exe, [UP, UP | CROSS, OTHER, 0])] == [UP, UP | CROSS, OTHER, 0]
    # a direction already held when SELECT goes down keeps going to the game and changes nothing
    r = seq(exe, [UP, UP | SEL, UP | SEL, UP])
    assert [p for p, _, _ in r][:3] == [UP, UP, UP] and r[-1][2][0] == 0


def test_game_combinations_with_select(exe):
    r = seq(exe, [OTHER, OTHER | SEL, OTHER | SEL | UP, 0, 0])
    assert [p for p, _, _ in r] == [OTHER, OTHER | SEL, OTHER | SEL | UP, 0, 0] and r[-1][2] == (0, 100, 100)
