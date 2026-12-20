from __future__ import annotations

from dynsysutils.enums import FieldType, SurfaceContactType
from dynsysutils.plnt.opt import PlantConf
from dynsysutils.utils.subfields_repr import SubfieldsReprMixin


class SphrRbtRbtOpt(SubfieldsReprMixin):
    paramVersion: int
    cntcParamVersion: int

    def __init__(self) -> None:
        self.paramVersion = 1
        self.cntcParamVersion = 1


class SphrRbtFieldOpt(SubfieldsReprMixin):
    field_type: FieldType
    seed: int
    n_static_obstacles: int
    n_dynamic_obstacles: int
    bounds: tuple[float, float, float, float]

    def __init__(
        self,
        field_type: FieldType = FieldType.FlatGround,
        seed: int = 42,
        n_static_obstacles: int = 6,
        n_dynamic_obstacles: int = 2,
        bounds: tuple[float, float, float, float] = (-5.0, 5.0, -5.0, 5.0),
    ) -> None:
        self.field_type = field_type
        self.seed = int(seed)
        self.n_static_obstacles = int(n_static_obstacles)
        self.n_dynamic_obstacles = int(n_dynamic_obstacles)
        self.bounds = bounds


class SphrRbtConf(PlantConf):
    rbt: SphrRbtRbtOpt
    field: SphrRbtFieldOpt
    baseSurfaceContactType: SurfaceContactType
    sense_deriv_dependent: bool
    apply_mdl_uncertainty: bool

    def __init__(
        self,
        rbt: SphrRbtRbtOpt | None = None,
        field: SphrRbtFieldOpt | None = None,
        baseSurfaceContactType: SurfaceContactType = SurfaceContactType.IdealRotation,
        sense_deriv_dependent: bool = False,
        apply_mdl_uncertainty: bool = True,
    ) -> None:
        self.rbt = SphrRbtRbtOpt() if rbt is None else rbt
        self.field = SphrRbtFieldOpt() if field is None else field
        self.baseSurfaceContactType = baseSurfaceContactType
        self.sense_deriv_dependent = sense_deriv_dependent
        self.apply_mdl_uncertainty = apply_mdl_uncertainty
