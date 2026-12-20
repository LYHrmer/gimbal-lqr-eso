"""Actual C gimbal API binding; verify all new ABI fields with a C compiler."""
import ctypes as ct
from functools import lru_cache

from sim.c_core import Config, Controller, Core, Feedback, Output, Reference, verify_c_layout


class GimbalConfig(ct.Structure):
    _fields_ = [("control", Config)] + [(name, ct.c_float) for name in (
        "gravity_cos_nm gravity_sin_nm joint_min_rad joint_max_rad joint_margin_rad").split()] + [
        ("pitch_enabled", ct.c_bool)]


class Pose(ct.Structure):
    _fields_ = [(name, ct.c_float) for name in (
        "joint_position_rad joint_velocity_rad_s gravity_angle_rad age_s").split()] + [
        ("valid", ct.c_bool)]


class GimbalController(ct.Structure):
    _fields_ = [("core", Controller), ("config", GimbalConfig),
                ("last_gravity_nm", ct.c_float), ("initialized", ct.c_bool)]


class GimbalOutput(ct.Structure):
    _fields_ = [("control", Output), ("gravity_feedforward_nm", ct.c_float),
                ("joint_reference_rad", ct.c_float)]


@lru_cache(maxsize=1)
def verify_gimbal_layout():
    return verify_c_layout(
        ["gimbal_controller.h"],
        {"GimbalConfig": GimbalConfig, "GimbalPose": Pose,
         "GimbalController": GimbalController, "GimbalOutput": GimbalOutput},
        standard="c11",
    )


class PitchCore:
    def __init__(self, library=None):
        self.base = Core(library)
        self.lib, self.path = self.base.lib, self.base.path
        self.layout = verify_gimbal_layout()
        self.lib.gimbal_controller_init.argtypes = [ct.POINTER(GimbalController),
                                                   ct.POINTER(GimbalConfig)]
        self.lib.gimbal_controller_init.restype = ct.c_bool
        self.lib.gimbal_controller_step.argtypes = [ct.POINTER(GimbalController),
            ct.POINTER(Feedback), ct.POINTER(Reference), ct.POINTER(Pose), ct.c_float,
            ct.POINTER(GimbalOutput)]
        self.lib.gimbal_controller_step.restype = ct.c_int

    def init(self, config):
        controller = GimbalController()
        if not self.lib.gimbal_controller_init(ct.byref(controller), ct.byref(config)):
            raise ValueError("C gimbal controller rejected pitch configuration")
        return controller

    def step(self, controller, feedback, reference, pose, dt):
        output = GimbalOutput()
        status = self.lib.gimbal_controller_step(ct.byref(controller), ct.byref(feedback),
            ct.byref(reference), ct.byref(pose), dt, ct.byref(output))
        if status != output.control.status:
            raise RuntimeError("C gimbal status/output mismatch")
        return output
