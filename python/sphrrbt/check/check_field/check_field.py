# =============================================================================
# Imports
# =============================================================================
import numpy as np

from dynsysutils.controller.iotimespec import IoTimeSpec
from dynsysutils.enums import FieldType, PhysicalEngineType, SurfaceContactType, TimeDomain
from dynsysutils.physeng.engopt import PhysEngOpt, PhysEngSolverOpt
from dynsysutils.physeng.ode.ode import OdeEngine
from dynsysutils.physeng.runopt import RunOpt
from dynsysutils.physeng.simscape.simscape import SimscapeEngine
from dynsysutils.physeng.simscape.opt import SimscapeOpt
from dynsysutils.scenario.predefined.odeevl.odeevlscenario import OdeEvlScenario
from dynsysutils.scenario.predefined.odeevl.odeevlsuite import OdeEvlSuite

from sphrrbt import pathconfig
from sphrrbt.ctrl.dummy import SphrRbtDynDummyOlController
from sphrrbt.enums import (
    CntcParamVersion,
    MechParamVersion,
    SphrRobotInitCondSetType,
)
from sphrrbt.plnt.conf import SphrRbtConf
from sphrrbt.plnt.opt import SphrRbtOpt
from sphrrbt.plnt.plnt import SphrRbt

# =============================================================================
# Main
# =============================================================================

SCNVAR_FIELD: list[FieldType] = [
    # FieldType.FlatGround,
    # FieldType.InclinedSurfaces.InclinedDynamicSurface.CustomSurface.CustomDynamicSurface,
    # FieldType.Stairs,
    # FieldType.RandomObstacles,
]

SCNVAR_CNTC: list[SurfaceContactType] = [
    # SurfaceContactType.IdealRotation,
    # SurfaceContactType.SimscapeDefault,
    SurfaceContactType.SmoothStickSlip,
]

CASEVAR_ENG: list[PhysicalEngineType] = [
    PhysicalEngineType.Ode,
    PhysicalEngineType.Simscape,
]

INITCOND_TYPE: SphrRobotInitCondSetType = SphrRobotInitCondSetType.AllForCheck
# INITCOND_TYPE = SphrRobotInitCondSetType.Custom
# INITCOND_TYPE = SphrRobotInitCondSetType.OnPath
# INITCOND_TYPE = SphrRobotInitCondSetType.Random
INITCOND_CUSTOM: np.ndarray | None = None
INITCOND_PATH = None

CTRL_CLS: type = SphrRbtDynDummyOlController

TIMEDOMAIN: list = [
    TimeDomain.Continuous, None, TimeDomain.Continuous, None, TimeDomain.Continuous, None,
]
# [TimeDomain.Continuous, None, TimeDomain.Continuous, None, TimeDomain.Discrete, 1e-2]
# [TimeDomain.Continuous, None, TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None]
# [TimeDomain.Continuous, None, TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 1e-2]
# [TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None, TimeDomain.Continuous, None]
# [TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None, TimeDomain.Discrete, 1e-2]
# [TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None]
# [TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 1e-2]

PARAMVERSION: MechParamVersion = MechParamVersion.V1_TwoTiltedSingleHandles
# PARAMVERSION = MechParamVersion.V2_ThreeDoubleTwoSingleHandles
# PARAMVERSION = MechParamVersion.V3_TwoAlignedSingleHandles
# PARAMVERSION = MechParamVersion.V4_DualEccentricFlywheels
# PARAMVERSION = MechParamVersion.V5_SerialGimbalPendulum
# PARAMVERSION = MechParamVersion.V6_TwoOrthogonalSingleHandles
CNTCPARAMVERSION: CntcParamVersion = CntcParamVersion.V1_Default
# CNTCPARAMVERSION = CntcParamVersion.V2_StiffHighFriction


def run_check_field(
    scnvar_field: list[FieldType] | None = None,
    scnvar_cntc: list[SurfaceContactType] | None = None,
    casevar_eng: list[PhysicalEngineType] | None = None,
    initcond_type: SphrRobotInitCondSetType | None = None,
    initcond_custom: np.ndarray | None = None,
    initcond_path=None,
    ctrl_cls: type | None = None,
    timedomain: list | None = None,
    sense_deriv: bool | None = None,
    t0: float | np.float64 | None = None,
    tf: float | np.float64 | None = None,
    ts_rec: float | np.float64 | None = None,
    solver: PhysEngSolverOpt | None = None,
    paramversion: MechParamVersion | int | None = None,
    cntcparamversion: CntcParamVersion | int | None = None,
    simscapeopt_gui: bool | None = None,
    simscapeeng_show_bd: bool | None = None,
) -> OdeEvlSuite:
    if scnvar_field is None:
        scnvar_field = SCNVAR_FIELD
    if scnvar_cntc is None:
        scnvar_cntc = SCNVAR_CNTC
    if casevar_eng is None:
        casevar_eng = CASEVAR_ENG
    if initcond_type is None:
        initcond_type = INITCOND_TYPE
    if initcond_custom is None:
        initcond_custom = INITCOND_CUSTOM
    if initcond_path is None:
        initcond_path = INITCOND_PATH
    if ctrl_cls is None:
        ctrl_cls = CTRL_CLS
    if timedomain is None:
        timedomain = TIMEDOMAIN
    if sense_deriv is None:
        sense_deriv = False
    if t0 is None:
        t0 = np.float64(0.0)
    else:
        t0 = np.float64(t0)
    if tf is None:
        tf = np.float64(0.2)
    else:
        tf = np.float64(tf)
    if ts_rec is None:
        ts_rec = np.float64(1e-2)
    else:
        ts_rec = np.float64(ts_rec)
    if solver is None:
        solver = PhysEngSolverOpt(
            ts_max=np.float64(5e-4),
            rtol=np.float64(1e-5),
            atol=np.float64(1e-7),
        )
    if paramversion is None:
        paramversion = PARAMVERSION
    if cntcparamversion is None:
        cntcparamversion = CNTCPARAMVERSION
    if simscapeopt_gui is None:
        simscapeopt_gui = True
    if simscapeeng_show_bd is None:
        simscapeeng_show_bd = True

    suite = OdeEvlSuite(
        name="sphrrbt_check_field",
    )

    has_simscape = PhysicalEngineType.Simscape in casevar_eng
    has_ode = PhysicalEngineType.Ode in casevar_eng

    for field_type in scnvar_field:
        for cntc_type in scnvar_cntc:
            conf = SphrRbtConf(
                baseSurfaceContactType=cntc_type,
                sense_deriv_dependent=sense_deriv,
            )
            conf.rbt.paramVersion = int(paramversion)
            conf.rbt.cntcParamVersion = int(cntcparamversion)
            conf.field.field_type = field_type
            conf.field.seed = 42

            plant_opt = SphrRbtOpt()
            plant_opt.initcond.auto_set_type = initcond_type
            plant_opt.initcond.SphrRobotInitCondCustom = initcond_custom
            plant_opt.initcond.sphrrobotInitCondPath = initcond_path

            plant = SphrRbt(conf=conf, opt=plant_opt)

            if cntc_type == SurfaceContactType.IdealRotation:
                cntc_tag = "idealrotation"
            elif cntc_type == SurfaceContactType.SimscapeDefault:
                cntc_tag = "simscapedefault"
            else:
                cntc_tag = "stickslip"

            td_act, ts_act, td_meas, ts_meas, td_ctrl, ts_ctrl = timedomain
            match ctrl_cls:
                case c if c is SphrRbtDynDummyOlController:
                    ctrl_name = "dyndummyol"
                    controller = SphrRbtDynDummyOlController(
                        name=ctrl_name,
                        nu_plnt=plant.nu,
                        ny_plnt=plant.ny,
                        td_update=td_ctrl,
                        ts_update=ts_ctrl,
                        activate=True,
                    )
                case _:
                    raise ValueError(f"Unsupported controller class: {ctrl_cls}")

            scenario_name = f"{field_type.name.lower()}::{cntc_tag}"

            iotimespec = IoTimeSpec(
                td_actuation=td_act,
                td_meas=td_meas,
                ts_actuation=ts_act,
                ts_meas=ts_meas,
                ts_rec=ts_rec,
            )

            scenario = OdeEvlScenario(
                name=scenario_name,
                tag=scenario_name,
                plant=plant,
                controller=controller,
            )

            if has_simscape:
                scenario.add_ref_case(
                    engine_cls=SimscapeEngine,
                    engine_opt=SimscapeOpt(
                        gui=simscapeopt_gui,
                        show_bd=simscapeeng_show_bd,
                        solver=solver,
                        eng_root=pathconfig.ENG_SIMSCAPE_DIR,
                        force_rebuild=False,
                    ),
                    runopt=RunOpt(t0=t0, tf=tf, iotimespec=iotimespec),
                    tag=f"{scenario_name}::ref",
                )

            if has_ode:
                ode_io = IoTimeSpec(
                    td_actuation=td_act,
                    td_meas=td_meas,
                    ts_actuation=ts_act,
                    ts_meas=ts_meas,
                    tspan_rec=[] if has_simscape else None,
                    ts_rec=None if has_simscape else ts_rec,
                )
                scenario.add_ode_case(
                    engine_cls=OdeEngine,
                    engine_opt=PhysEngOpt(solver=solver),
                    runopt=RunOpt(t0=t0, tf=tf, iotimespec=ode_io),
                    tag=f"{scenario_name}::ode",
                )

            suite.add_scenario(scenario)

    suite.run()

    return suite


if __name__ == "__main__":
    run_check_field()
