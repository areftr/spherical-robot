from enum import IntEnum


class SphrRobotInitCondSetType(IntEnum):
    Custom = 1
    AllForCheck = 2
    OnPath = 3
    Random = 4


class MechParamVersion(IntEnum):
    V1_TwoTiltedSingleHandles = 1
    V2_ThreeDoubleTwoSingleHandles = 2
    V3_TwoAlignedSingleHandles = 3
    V4_DualEccentricFlywheels = 4
    V5_SerialGimbalPendulum = 5
    V6_TwoOrthogonalSingleHandles = 6


class CntcParamVersion(IntEnum):
    V1_Default = 1
    V2_StiffHighFriction = 2


__all__ = [
    "CntcParamVersion",
    "MechParamVersion",
    "SphrRobotInitCondSetType",
]
