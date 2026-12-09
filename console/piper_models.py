"""Model registry and manufacturer joint limits for the AgileX PiPER series."""
from __future__ import annotations

ARM_JOINTS = tuple(f'joint{i}' for i in range(1, 7))
JOINTS = ARM_JOINTS + ('gripper',)

SUPPORTED_ARM_TYPES = ('piper', 'piper_h', 'piper_l', 'piper_x')

ARM_LABELS = {
    'piper': 'PiPER',
    'piper_h': 'PiPER-H',
    'piper_l': 'PiPER-L',
    'piper_x': 'PiPER-X',
}

ARM_BRANDS = {
    'piper': 'PiPER',
    'piper_h': 'PiPER / H',
    'piper_l': 'PiPER / L',
    'piper_x': 'PiPER / X',
}

# Manufacturer URDF & pyAgxArm joint limits (degrees for J1-J6, mm for gripper).
ARM_LIMITS = {
    'piper': dict(zip(JOINTS, (
        (-150., 150.), (0., 180.), (-170., 0.),
        (-100., 100.), (-70., 70.), (-170., 170.), (0., 100.),
    ))),
    'piper_h': dict(zip(JOINTS, (
        (-150., 150.), (0., 180.), (-170., 0.),
        (-135., 135.), (-89.5, 89.5), (-170., 170.), (0., 100.),
    ))),
    'piper_l': dict(zip(JOINTS, (
        (-150., 150.), (0., 180.), (-170., 0.),
        (-127., 127.), (-89.5, 89.5), (-170., 170.), (0., 100.),
    ))),
    'piper_x': dict(zip(JOINTS, (
        (-150., 150.), (0., 180.), (-170., 0.),
        (-89., 89.), (-89., 89.), (-170., 170.), (0., 100.),
    ))),
}

DEFAULT_ARM_TYPE = 'piper_x'
LIMITS = ARM_LIMITS[DEFAULT_ARM_TYPE]


def normalize_arm_type(arm_type, *, allow_auto=False):
    """Validate and normalize a PiPER series arm_type identifier."""
    value = str(arm_type).strip().lower() if arm_type is not None else ''
    if allow_auto and value in ('', 'auto'):
        return 'auto'
    if value not in SUPPORTED_ARM_TYPES:
        choices = ' / '.join(SUPPORTED_ARM_TYPES)
        raise ValueError(f'不支持的机械臂型号 {arm_type!r}；目前支持 PiPER 系列：{choices}')
    return value


def limits_for_arm(arm_type=DEFAULT_ARM_TYPE):
    """Return a copy of joint/gripper limits for the given PiPER series model."""
    key = normalize_arm_type(arm_type)
    return dict(ARM_LIMITS[key])


def arm_label(arm_type=DEFAULT_ARM_TYPE):
    return ARM_LABELS.get(str(arm_type).strip().lower(), 'PiPER')


def arm_brand(arm_type=DEFAULT_ARM_TYPE):
    return ARM_BRANDS.get(str(arm_type).strip().lower(), 'PiPER')
