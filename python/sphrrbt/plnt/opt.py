from __future__ import annotations

import numpy as np

from dynsysutils.plnt.opt import PlantOpt
from dynsysutils.utils.subfields_repr import SubfieldsReprMixin
from sphrrbt.enums import SphrRobotInitCondSetType

VAL_TARGETS_DEFAULT: list[str] = [
    "Kin",
    "Dyn",
    "Cntc",
    "Simulators",
]


class SphrRbtInitCondOpt(SubfieldsReprMixin):
    norm_by_ideal_rotation: bool
    tang_by_ideal_rotation: bool
    auto_set_type: SphrRobotInitCondSetType
    SphrRobotInitCondCustom: np.ndarray | None
    sphrrobotInitCondPath: object | None

    def __init__(self) -> None:
        self.norm_by_ideal_rotation = False
        self.tang_by_ideal_rotation = False
        self.auto_set_type = SphrRobotInitCondSetType.AllForCheck
        self.SphrRobotInitCondCustom = None
        self.sphrrobotInitCondPath = None

    def validate(self) -> None:
        if self.auto_set_type == SphrRobotInitCondSetType.Custom:
            if self.SphrRobotInitCondCustom is None:
                raise ValueError(
                    "SphrRobotInitCondCustom must not be None when auto_set_type is Custom"
                )
        elif self.SphrRobotInitCondCustom is not None:
            raise ValueError(
                "SphrRobotInitCondCustom must be None when auto_set_type is not Custom"
            )
        if self.auto_set_type == SphrRobotInitCondSetType.OnPath:
            if self.sphrrobotInitCondPath is None:
                raise ValueError(
                    "sphrrobotInitCondPath must not be None when auto_set_type is OnPath"
                )
        elif self.sphrrobotInitCondPath is not None:
            raise ValueError(
                "sphrrobotInitCondPath must be None when auto_set_type is not OnPath"
            )


class SphrRbtValOpt(SubfieldsReprMixin):
    active: bool
    tol: np.float64
    targets: list[str]

    def __init__(self) -> None:
        self.active = True
        self.tol = np.float64(1e-7)
        self.targets = list[str](VAL_TARGETS_DEFAULT)


class SphrRbtOpt(PlantOpt):
    initcond: SphrRbtInitCondOpt
    val: SphrRbtValOpt

    def __init__(
        self,
        x0: np.ndarray | None = None,
        initcond: SphrRbtInitCondOpt | None = None,
        val: SphrRbtValOpt | None = None,
    ) -> None:
        super().__init__(x0=x0)
        self.initcond = SphrRbtInitCondOpt() if initcond is None else initcond
        self.val = SphrRbtValOpt() if val is None else val


SphrRbtSimOpt = SphrRbtOpt
