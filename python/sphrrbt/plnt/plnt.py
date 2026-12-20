import copy

import numpy as np

from dynsysutils.enums import SurfaceContactType
from dynsysutils.physmdl.mechanical.model import MechanicalModel
from dynsysutils.physmdl.mechanical.utils.cmd import print_model_ss_maps
from dynsysutils.plnt.plant import PhysicalPlant
from dynsysutils.utils.subfields_repr import SubfieldsReprMixin
from dynsysutils.enums import FieldType
from sphrrbt.enums import SphrRobotInitCondSetType
from sphrrbt.plnt.conf import SphrRbtConf
from sphrrbt.plnt.opt import SphrRbtOpt
from sphrrbt.plnt.initcond import configure_initcond
from sphrrbt.plnt.mdl.field import Field
from sphrrbt.plnt.mdl.loader import load_mdl, load_nominal_model
from sphrrbt.plnt.mdl.output_map import default_sensor_output_map
from sphrrbt.plnt.mdl.pure_rolling import PureRollingMechanicalModel


class SphrRbt(PhysicalPlant, SubfieldsReprMixin):
    conf: SphrRbtConf
    opt: SphrRbtOpt
    field: Field

    def __init__(
        self,
        conf: SphrRbtConf | None = None,
        opt: SphrRbtOpt | None = None,
        name: str = "sphrrbt",
        field: Field | None = None,
    ) -> None:
        print(f"=== Plant Creation ({name}) ===")
        conf_use = SphrRbtConf() if conf is None else conf
        opt_use = SphrRbtOpt() if opt is None else opt
        self.conf = conf_use
        self.opt = opt_use
        effective_cntc = conf_use.baseSurfaceContactType
        self.baseSurfaceContactType = effective_cntc
        mdl_cls = (
            PureRollingMechanicalModel
            if (int(conf_use.rbt.paramVersion) >= 4 and effective_cntc == SurfaceContactType.IdealRotation)
            else MechanicalModel
        )
        mdl = load_mdl(
            conf_use.rbt.paramVersion,
            conf_use.rbt.cntcParamVersion,
            effective_cntc,
            model_cls=mdl_cls,
            sense_deriv_dependent=conf_use.sense_deriv_dependent,
            field_opt=conf_use.field,
            field=field,
        )
        self.field = mdl.field
        if conf_use.apply_mdl_uncertainty:
            pert_profile = "physical" if int(conf_use.rbt.paramVersion) >= 4 else "legacy"
            mdl_nom = load_nominal_model(mdl, perturbation_profile=pert_profile)
        else:
            mdl_nom = copy.deepcopy(mdl)
        print_model_ss_maps(mdl)
        PhysicalPlant.__init__(
            self,
            name=name,
            mdl=mdl,
            mdl_nom=mdl_nom,
            map_y_to_sensor=default_sensor_output_map(mdl),
            conf=conf_use,
            opt=opt_use,
        )
        print("--- Initial Condition ---")
        x0 = opt_use.x0.copy() if opt_use.x0 is not None else self.configure_initcond()
        self.assign_x0(x0)
        for idx, label in self.mdlbase.map_x_to_sensor:
            print(f"  {'x0[' + str(idx) + ']':<10s} {label:<32s} {float(x0[int(idx)]):.8g}")

    def configure_initcond(
        self,
        auto_type: SphrRobotInitCondSetType | None = None,
        ref_path_fn=None,
    ) -> np.ndarray:
        custom_x0 = None
        if auto_type is None:
            self.opt.initcond.validate()
            auto_type = self.opt.initcond.auto_set_type
            custom_x0 = self.opt.initcond.SphrRobotInitCondCustom
            if ref_path_fn is None:
                ref_path_fn = self.opt.initcond.sphrrobotInitCondPath
        if not isinstance(self.mdlbase, MechanicalModel):
            raise TypeError("SphrRbt.configure_initcond requires MechanicalModel")
        x0 = configure_initcond(
            self.mdlbase,
            auto_type=auto_type,
            ref_path_fn=ref_path_fn,
            custom_x0=custom_x0,
        )
        return x0

    def output_fcn(self, t_plnt: np.float64, x_plnt: np.ndarray) -> np.ndarray:
        _ = t_plnt
        y_plnt = x_plnt.copy()
        return y_plnt

    def meas_fcn(self, t_plnt: np.float64, y_plnt: np.ndarray) -> np.ndarray:
        _ = t_plnt
        y_meas = y_plnt.copy()
        return y_meas
