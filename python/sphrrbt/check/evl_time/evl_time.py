# =============================================================================
# Imports
# =============================================================================
import numpy as np

from dynsysutils.controller.iotimespec import IoTimeSpec
from dynsysutils.enums import SurfaceContactType, TimeDomain
from dynsysutils.physeng.engopt import PhysEngOpt, PhysEngSolverOpt
from dynsysutils.physeng.ode.ode import OdeEngine
from dynsysutils.physeng.runopt import RunOpt
from dynsysutils.scenario.predefined.timeanalysis import (
    TimeAnalysisCase,
    TimeAnalysisScenario,
    TimeAnalysisSuite,
)

from sphrrbt.ctrl.dummy.dyndummyol import SphrRbtDynDummyOlController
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

SCNVAR_CNTC: list[SurfaceContactType] = [
    SurfaceContactType.IdealRotation,
    # SurfaceContactType.SmoothStickSlip,
]

SCNVAR_TIMEDOMAIN: list[list] = [
    [TimeDomain.Continuous, None, TimeDomain.Continuous, None, TimeDomain.Continuous, None],
    [TimeDomain.Continuous, None, TimeDomain.Continuous, None, TimeDomain.Discrete, 0.2],
    # [TimeDomain.Continuous, None, TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None],
    # [TimeDomain.Continuous, None, TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 1e-2],
    # [TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None, TimeDomain.Continuous, None],
    # [TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None, TimeDomain.Discrete, 1e-2],
    # [TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 5e-3, TimeDomain.Continuous, None],
    # [TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 5e-3, TimeDomain.Discrete, 1e-2],
]

INITCOND_TYPE: SphrRobotInitCondSetType = SphrRobotInitCondSetType.AllForCheck
# INITCOND_TYPE = SphrRobotInitCondSetType.Custom
# INITCOND_TYPE = SphrRobotInitCondSetType.OnPath
# INITCOND_TYPE = SphrRobotInitCondSetType.Random
INITCOND_CUSTOM: np.ndarray | None = None
INITCOND_PATH = None

CTRL_CLS: type = SphrRbtDynDummyOlController

PARAMVERSION: MechParamVersion = MechParamVersion.V1_TwoTiltedSingleHandles
# PARAMVERSION = MechParamVersion.V2_ThreeDoubleTwoSingleHandles
# PARAMVERSION = MechParamVersion.V3_TwoAlignedSingleHandles
# PARAMVERSION = MechParamVersion.V4_DualEccentricFlywheels
# PARAMVERSION = MechParamVersion.V5_SerialGimbalPendulum
# PARAMVERSION = MechParamVersion.V6_TwoOrthogonalSingleHandles
CNTCPARAMVERSION: CntcParamVersion = CntcParamVersion.V1_Default
# CNTCPARAMVERSION = CntcParamVersion.V2_StiffHighFriction


def _td_tag(
    td_act: TimeDomain,
    td_meas: TimeDomain,
    td_ctrl: TimeDomain,
) -> str:
    a = "C" if td_act == TimeDomain.Continuous else "D"
    m = "C" if td_meas == TimeDomain.Continuous else "D"
    c = "C" if td_ctrl == TimeDomain.Continuous else "D"
    return f"in{a}_out{m}_ctrl{c}"


def run_evl_time(
    scnvar_cntc: list[SurfaceContactType] | None = None,
    scnvar_timedomain: list[list] | None = None,
    initcond_type: SphrRobotInitCondSetType | None = None,
    initcond_custom: np.ndarray | None = None,
    initcond_path=None,
    ctrl_cls: type | None = None,
    t0: float | np.float64 | None = None,
    tf: float | np.float64 | None = None,
    ts_rec: float | np.float64 | None = None,
    solver: PhysEngSolverOpt | None = None,
    paramversion: MechParamVersion | int | None = None,
    cntcparamversion: CntcParamVersion | int | None = None,
) -> TimeAnalysisSuite:
    if scnvar_cntc is None:
        scnvar_cntc = SCNVAR_CNTC
    if scnvar_timedomain is None:
        scnvar_timedomain = SCNVAR_TIMEDOMAIN
    if initcond_type is None:
        initcond_type = INITCOND_TYPE
    if initcond_custom is None:
        initcond_custom = INITCOND_CUSTOM
    if initcond_path is None:
        initcond_path = INITCOND_PATH
    if ctrl_cls is None:
        ctrl_cls = CTRL_CLS
    if t0 is None:
        t0 = np.float64(0.0)
    else:
        t0 = np.float64(t0)
    if tf is None:
        tf = np.float64(0.1)
    else:
        tf = np.float64(tf)
    if ts_rec is None:
        ts_rec = np.float64(1e-3)
    else:
        ts_rec = np.float64(ts_rec)
    if solver is None:
        solver = PhysEngSolverOpt(
            ts_max=np.float64(1e-2),
            rtol=np.float64(1e-5),
            atol=np.float64(1e-7),
        )
    if paramversion is None:
        paramversion = PARAMVERSION
    if cntcparamversion is None:
        cntcparamversion = CNTCPARAMVERSION

    suite = TimeAnalysisSuite(
        name="sphrrbt_evl_time",
    )

    for cntc_type in scnvar_cntc:
        conf = SphrRbtConf(baseSurfaceContactType=cntc_type)
        conf.rbt.paramVersion = int(paramversion)
        conf.rbt.cntcParamVersion = int(cntcparamversion)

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

        for td_act, ts_act, td_meas, ts_meas, td_ctrl, ts_ctrl in scnvar_timedomain:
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

            td_tag = _td_tag(td_act, td_meas, td_ctrl)
            scenario_name = f"{td_tag}::{ctrl_name}::{cntc_tag}"

            iotimespec = IoTimeSpec(
                td_actuation=td_act,
                td_meas=td_meas,
                ts_actuation=ts_act,
                ts_meas=ts_meas,
                ts_rec=ts_rec,
            )

            scenario = TimeAnalysisScenario(
                name=scenario_name,
                tag=scenario_name,
                plant=plant,
                controller=controller,
            )
            scenario.add_case(
                TimeAnalysisCase(
                    name="ode",
                    tag=f"{scenario_name}::ode",
                    engine_cls=OdeEngine,
                    engine_opt=PhysEngOpt(solver=solver),
                    runopt=RunOpt(t0=t0, tf=tf, iotimespec=iotimespec),
                )
            )
            suite.add_scenario(scenario)

    suite.run()

    return suite


if __name__ == "__main__":
    run_evl_time()
