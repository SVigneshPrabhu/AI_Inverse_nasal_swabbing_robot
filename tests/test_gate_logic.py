"""Hardware-free tests for the perception gate in main_control.py.

The controller module imports camera/display libraries and two hardware
adapters at import time.  These tests replace those modules with small stubs,
then exercise only the decision logic: no camera, arm, model weights or
serial device is needed.
"""

import sys
import types
from types import SimpleNamespace

import pytest


def _install_import_stubs():
    sys.modules.setdefault("cv2", types.ModuleType("cv2"))
    sys.modules.setdefault("numpy", types.ModuleType("numpy"))

    cam2_gate = types.ModuleType("cam2_gate")
    cam2_gate.make_cam2 = lambda *args, **kwargs: None
    sys.modules.setdefault("cam2_gate", cam2_gate)

    end_effector = types.ModuleType("end_effector")
    end_effector.make_end_effector = lambda *args, **kwargs: None
    sys.modules.setdefault("end_effector", end_effector)


_install_import_stubs()

import main_control as mc  # noqa: E402


REFERENCE = {mc.SWAB: (100.0, 100.0), mc.NOSE: (220.0, 100.0)}
GOOD = dict(REFERENCE)


class FakeCam2:
    def __init__(self, ok=True, text="cam2 ok"):
        self.ok = ok
        self.text = text

    def check(self):
        return self.ok, self.text


class FakeArm:
    def __init__(self):
        self.held = False

    def hold(self):
        self.held = True


class FakeEffector:
    def __init__(self):
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def status(self):
        return "busy"

    def stop(self):
        self.stopped = True


def make_controller(**cfg_overrides):
    cfg = SimpleNamespace(
        gap_max=150.0,
        gap_min=50.0,
        gate_timeout=60.0,
        effector_timeout=60.0,
        wait=120.0,
        auto=False,
        auto_restart=False,
    )
    for key, value in cfg_overrides.items():
        setattr(cfg, key, value)

    effector = FakeEffector()
    controller = mc.Controller(
        camera=None,
        detector=None,
        arm=FakeArm(),
        effector=effector,
        cam2=FakeCam2(),
        ui=None,
        poses={},
        cfg=cfg,
        reference=dict(REFERENCE),
    )
    return controller, effector


def test_start_check_accepts_saved_positions():
    controller, _ = make_controller()
    ok, reason = controller.start_check(GOOD)
    assert ok is True
    assert reason == ""


@pytest.mark.parametrize(
    "found, code",
    [
        ({mc.NOSE: REFERENCE[mc.NOSE]}, "no_swab"),
        ({mc.SWAB: REFERENCE[mc.SWAB]}, "no_nose"),
        ({mc.SWAB: REFERENCE[mc.SWAB], mc.NOSE: (261.0, 100.0)}, "nose_moved"),
        ({mc.SWAB: (59.0, 100.0), mc.NOSE: REFERENCE[mc.NOSE]}, "swab_moved"),
    ],
)
def test_start_check_holds_on_missing_or_moved_detection(found, code):
    controller, _ = make_controller()
    ok, _reason = controller.start_check(found)
    assert ok is False
    assert controller.code == code


def test_start_check_boundary_is_inclusive():
    controller, _ = make_controller()
    found = {mc.SWAB: (60.0, 100.0), mc.NOSE: (260.0, 100.0)}
    ok, _reason = controller.start_check(found)
    assert ok is True


def test_gate_check_accepts_gap_inside_band():
    controller, _ = make_controller()
    ok, reason = controller.gate_check(GOOD)
    assert ok is True
    assert "gap 120 px" in reason


@pytest.mark.parametrize(
    "found, code",
    [
        ({mc.SWAB: (60.0, 100.0), mc.NOSE: (220.0, 100.0)}, "far"),
        ({mc.SWAB: (180.0, 100.0), mc.NOSE: (220.0, 100.0)}, "close"),
        ({mc.NOSE: REFERENCE[mc.NOSE]}, "no_swab"),
        ({mc.SWAB: REFERENCE[mc.SWAB]}, "no_nose"),
    ],
)
def test_gate_check_holds_outside_gap_band_or_missing(found, code):
    controller, _ = make_controller()
    ok, _reason = controller.gate_check(found)
    assert ok is False
    assert controller.code == code


def test_gate_check_respects_cam2_veto():
    controller, _ = make_controller()
    controller.cam2 = FakeCam2(ok=False, text="cam2 not ready")
    ok, reason = controller.gate_check(GOOD)
    assert ok is False
    assert controller.code == "cam2"
    assert reason == "cam2 not ready"


def test_idle_requires_ten_consecutive_good_frames():
    controller, _ = make_controller()
    for _ in range(mc.STABLE_FRAMES - 1):
        controller.on_idle(GOOD, "g")
    assert controller.state == "IDLE"
    assert controller.ok_frames == mc.STABLE_FRAMES - 1

    controller.on_idle(GOOD, "g")
    assert controller.state == "ARM_CONFIRM"


def test_one_bad_frame_resets_stable_frame_count():
    controller, _ = make_controller()
    for _ in range(mc.STABLE_FRAMES - 1):
        controller.on_idle(GOOD, None)
    controller.on_idle({mc.NOSE: REFERENCE[mc.NOSE]}, None)
    assert controller.ok_frames == 0

    for _ in range(mc.STABLE_FRAMES - 1):
        controller.on_idle(GOOD, "g")
    assert controller.state == "IDLE"


def test_gate_starts_effector_only_after_ten_good_frames():
    controller, effector = make_controller(auto=True)
    controller.state = "GATE"
    controller.gate_deadline = mc.now() + 60

    for _ in range(mc.STABLE_FRAMES - 1):
        controller.on_gate(GOOD, None)
    assert effector.started is False
    assert controller.state == "GATE"

    controller.on_gate(GOOD, None)
    assert effector.started is True
    assert controller.state == "EFFECTOR"


def test_gate_timeout_stops_instead_of_proceeding(monkeypatch):
    controller, effector = make_controller(auto=True, gate_timeout=5.0)
    controller.state = "GATE"
    controller.gate_deadline = 100.0
    monkeypatch.setattr(mc, "now", lambda: 101.0)

    controller.on_gate({mc.NOSE: REFERENCE[mc.NOSE]}, None)

    assert effector.started is False
    assert controller.state == "STOPPED"
    assert "No go within 5 s" in controller.message


class _Box:
    def __init__(self, cls, conf, xywh):
        self.cls = cls
        self.conf = conf
        self.xywh = [SimpleNamespace(tolist=lambda: xywh)]


class _Result:
    names = {0: mc.SWAB, 1: mc.NOSE}

    def __init__(self, boxes):
        self.boxes = boxes

    def plot(self):
        return "annotated"


def test_detector_ignores_low_confidence_and_keeps_best_box():
    detector = mc.YoloDetector.__new__(mc.YoloDetector)
    boxes = [
        _Box(0, 0.59, [10.0, 10.0, 4.0, 4.0]),   # below MIN_CONFIDENCE
        _Box(0, 0.70, [100.0, 100.0, 4.0, 4.0]),
        _Box(0, 0.90, [101.0, 99.0, 4.0, 4.0]),  # best swab box wins
        _Box(1, 0.60, [220.0, 100.0, 8.0, 8.0]),  # boundary is accepted
    ]
    detector.model = lambda *args, **kwargs: [_Result(boxes)]

    found, annotated = detector.detect(frame=object())

    assert found == {mc.SWAB: (101.0, 99.0), mc.NOSE: (220.0, 100.0)}
    assert annotated == "annotated"
