# =============================================================================
# Imports
# =============================================================================
import numpy as np

from dynsysutils.controller.controller import CtrlTrackerConf
from dynsysutils.controller.iotimespec import IoTimeSpec
from dynsysutils.enums import FieldType, PhysicalEngineType, SurfaceContactType, TimeDomain
from dynsysutils.physeng.engopt import PhysEngOpt, PhysEngSolverOpt
from dynsysutils.physeng.ode.ode import OdeEngine
from dynsysutils.physeng.runopt import RunOpt
from dynsysutils.physeng.simscape.simscape import SimscapeEngine
from dynsysutils.physeng.simscape.opt import SimscapeOpt
from dynsysutils.scenario.core import ScenarioCases, ScenarioSuite

from sphrrbt import pathconfig
from sphrrbt.ctrl.article1 import (
    SphrRbtTrAlsaadi2025Ctrl,
    SphrRbtTrBlfItsmcCtrl,
    SphrRbtTrLi2025Ctrl,
    SphrRbtTrSayyed2026Ctrl,
    SphrRbtTrSttSphCtrl,
    SphrRbtTrUsmcNoRlCtrl,
    SphrRbtTrUsmcRlCtrl,
    SphrRbtTrYou2026Ctrl,
)
from sphrrbt.ctrl.unstabletracker import (
    SphrRbtTrMechComCtrl,
    SphrRbtTrSphrOriginDirectCtrl,
    SphrRbtTrSphrOriginLinearInequalitySearchCtrl,
)
from sphrrbt.ctrl.unstabletracker.tr_sphrorigin_direct.tr_sphrorigin_direct import (
    _identity_output_to_state,
)
from sphrrbt.enums import (
    CntcParamVersion,
    MechParamVersion,
    SphrRobotInitCondSetType,
)
from sphrrbt.plnt.conf import SphrRbtConf
from sphrrbt.plnt.opt import SphrRbtOpt
from sphrrbt.plnt.plnt import SphrRbt
from sphrrbt.scenarios.sphrorigintracking import CircleTrackRef, SphrOriginTrackingScenario

# =============================================================================
# Main
# =============================================================================

CASEVAR_CTRL: list[type] = [
    # SphrRbtTrMechComCtrl,
    SphrRbtTrSphrOriginLinearInequalitySearchCtrl,
    SphrRbtTrSphrOriginDirectCtrl,
    # SphrRbtTrUsmcRlCtrl,
    # SphrRbtTrUsmcNoRlCtrl,
    # SphrRbtTrBlfItsmcCtrl,
    # SphrRbtTrLi2025Ctrl,
    # SphrRbtTrAlsaadi2025Ctrl,
    # SphrRbtTrYou2026Ctrl,
    # SphrRbtTrSayyed2026Ctrl,
    # SphrRbtTrSttSphCtrl,
]

ENG: PhysicalEngineType = PhysicalEngineType.Ode
# ENG = PhysicalEngineType.Simscape

CNTC: SurfaceContactType = SurfaceContactType.IdealRotation
# CNTC = SurfaceContactType.SimscapeDefault
# CNTC = SurfaceContactType.SmoothStickSlip

FIELD: FieldType = FieldType.FlatGround
# FIELD = FieldType.InclinedSurfaces
# FIELD = FieldType.InclinedDynamicSurface
# FIELD = FieldType.CustomSurface
# FIELD = FieldType.CustomDynamicSurface
# FIELD = FieldType.Stairs
# FIELD = FieldType.RandomObstacles

INITCOND_TYPE: SphrRobotInitCondSetType = SphrRobotInitCondSetType.AllForCheck
# INITCOND_TYPE = SphrRobotInitCondSetType.Custom
# INITCOND_TYPE = SphrRobotInitCondSetType.OnPath
# INITCOND_TYPE = SphrRobotInitCondSetType.Random
INITCOND_CUSTOM: np.ndarray | None = None
INITCOND_PATH = None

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

TRACK_REF = CircleTrackRef(
    cx=np.float64(0.0),
    cy=np.float64(0.0),
    cz=np.float64(0.0),
    rad=np.float64(0.3),
    omega=np.float64(0.5),
    name="circle",
)


def run_check_ctrl_tracking(
    casevar_ctrl: list[type] | None = None,
    eng: PhysicalEngineType | None = None,
    cntc: SurfaceContactType | None = None,
    field: FieldType | None = None,
    initcond_type: SphrRobotInitCondSetType | None = None,
    initcond_custom: np.ndarray | None = None,
    initcond_path=None,
    timedomain: list | None = None,
    track_ref=None,
    apply_mdl_uncertainty: bool | None = None,
    use_gpu: bool | None = None,
    sense_deriv: bool | None = None,
    t0: float | np.float64 | None = None,
    tf: float | np.float64 | None = None,
    ts_rec: float | np.float64 | None = None,
    solver: PhysEngSolverOpt | None = None,
    paramversion: MechParamVersion | int | None = None,
    cntcparamversion: CntcParamVersion | int | None = None,
    simscapeopt_gui: bool | None = None,
    simscapeeng_show_bd: bool | None = None,
    simscapeopt_force_rebuild: bool | None = None,
) -> ScenarioSuite:
    if casevar_ctrl is None:
        casevar_ctrl = CASEVAR_CTRL
    if eng is None:
        eng = ENG
    if cntc is None:
        cntc = CNTC
    if field is None:
        field = FIELD
    if initcond_type is None:
        initcond_type = INITCOND_TYPE
    if initcond_custom is None:
        initcond_custom = INITCOND_CUSTOM
    if initcond_path is None:
        initcond_path = INITCOND_PATH
    if timedomain is None:
        timedomain = TIMEDOMAIN
    if track_ref is None:
        track_ref = TRACK_REF
    if apply_mdl_uncertainty is None:
        apply_mdl_uncertainty = True
    if use_gpu is None:
        use_gpu = False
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
            ts_max=np.float64(1e-2),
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
    if simscapeopt_force_rebuild is None:
        simscapeopt_force_rebuild = False

    conf = SphrRbtConf(
        baseSurfaceContactType=cntc,
        sense_deriv_dependent=sense_deriv,
        apply_mdl_uncertainty=apply_mdl_uncertainty,
    )
    conf.rbt.paramVersion = int(paramversion)
    conf.rbt.cntcParamVersion = int(cntcparamversion)
    conf.field.field_type = field
    conf.field.seed = 42

    plant_opt = SphrRbtOpt()
    plant_opt.initcond.auto_set_type = initcond_type
    plant_opt.initcond.SphrRobotInitCondCustom = initcond_custom
    plant_opt.initcond.sphrrobotInitCondPath = initcond_path

    plant = SphrRbt(conf=conf, opt=plant_opt)

    if eng == PhysicalEngineType.Simscape:
        engine_cls = SimscapeEngine
        engine_opt = SimscapeOpt(
            gui=simscapeopt_gui,
            show_bd=simscapeeng_show_bd,
            solver=solver,
            eng_root=pathconfig.ENG_SIMSCAPE_DIR,
            force_rebuild=simscapeopt_force_rebuild,
        )
    else:
        engine_cls = OdeEngine
        engine_opt = PhysEngOpt(solver=solver)

    suite = ScenarioSuite(
        name="sphrrbt_check_ctrl_tracking",
        plant=plant,
        plant_opt=plant_opt,
        engine_cls=engine_cls,
        engine_opt=engine_opt,
    )

    sjnt_cart = plant.mdlbase.mechanism.joint_dict["sjnt_cart"]

    td_act, ts_act, td_meas, ts_meas, td_ctrl, ts_ctrl = timedomain
    scenario_name = "tracking"

    iotimespec = IoTimeSpec(
        td_actuation=td_act,
        td_meas=td_meas,
        ts_actuation=ts_act,
        ts_meas=ts_meas,
        ts_rec=ts_rec,
    )
    scenario = SphrOriginTrackingScenario(
        name=scenario_name,
        tag=scenario_name,
        plant=plant,
        track_ref=track_ref,
        runopt=RunOpt(t0=t0, tf=tf, iotimespec=iotimespec),
    )
    tracking_ref = scenario.build_tracking_reference(track_ref)

    for ctrl_cls in casevar_ctrl:
        match ctrl_cls:
            case c if c is SphrRbtTrMechComCtrl:
                ctrl_name = "tr_mechcom"
                controller = SphrRbtTrMechComCtrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    idx_x_o_by_y=np.arange(plant.n, dtype=np.int64),
                    fcn_x_o_by_y=_identity_output_to_state,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    mdl_nom=plant.mdl_nom,
                    activate=True,
                    x0_plnt=plant.x0,
                )
            case c if c is SphrRbtTrSphrOriginLinearInequalitySearchCtrl:
                ctrl_name = "tr_sphrorigin_linearinqualitysearch"
                controller = SphrRbtTrSphrOriginLinearInequalitySearchCtrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    idx_x_o_by_y=np.arange(plant.n, dtype=np.int64),
                    fcn_x_o_by_y=_identity_output_to_state,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    mdl_nom=plant.mdl_nom,
                    activate=True,
                    x0_plnt=plant.x0,
                )
            case c if c is SphrRbtTrSphrOriginDirectCtrl:
                ctrl_name = "tr_sphrorigin_direct"
                controller = SphrRbtTrSphrOriginDirectCtrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    idx_x_o_by_y=np.arange(plant.n, dtype=np.int64),
                    fcn_x_o_by_y=_identity_output_to_state,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    mdl_nom=plant.mdl_nom,
                    activate=True,
                    x0_plnt=plant.x0,
                )
            case c if c is SphrRbtTrUsmcRlCtrl:
                ctrl_name = "tr_usmcrl"
                controller = SphrRbtTrUsmcRlCtrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-2),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                    learning=False,
                    use_gpu=use_gpu,
                )
            case c if c is SphrRbtTrUsmcNoRlCtrl:
                ctrl_name = "tr_usmc_norl"
                controller = SphrRbtTrUsmcNoRlCtrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-2),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                )
            case c if c is SphrRbtTrBlfItsmcCtrl:
                ctrl_name = "tr_blfitsmc"
                controller = SphrRbtTrBlfItsmcCtrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-9),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                )
            case c if c is SphrRbtTrLi2025Ctrl:
                ctrl_name = "tr_li2025"
                controller = SphrRbtTrLi2025Ctrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-2),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                )
            case c if c is SphrRbtTrAlsaadi2025Ctrl:
                ctrl_name = "tr_alsaadi2025"
                controller = SphrRbtTrAlsaadi2025Ctrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-2),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                    learning=False,
                    use_gpu=use_gpu,
                )
            case c if c is SphrRbtTrYou2026Ctrl:
                ctrl_name = "tr_you2026"
                controller = SphrRbtTrYou2026Ctrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-2),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                    learning=False,
                    use_gpu=use_gpu,
                )
            case c if c is SphrRbtTrSayyed2026Ctrl:
                ctrl_name = "tr_sayyed2026"
                controller = SphrRbtTrSayyed2026Ctrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-2),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                    learning=False,
                    use_gpu=use_gpu,
                )
            case c if c is SphrRbtTrSttSphCtrl:
                ctrl_name = "tr_sttsph"
                controller = SphrRbtTrSttSphCtrl(
                    name=ctrl_name,
                    nu_plnt=plant.nu,
                    ny_plnt=plant.ny,
                    iotimespec=iotimespec,
                    mdl_nom=plant.mdl_nom,
                    td_update=td_ctrl,
                    ts_update=ts_ctrl,
                    tracker=CtrlTrackerConf(track_ref=tracking_ref),
                    reg=np.float64(1.0e-2),
                    tau_limit=np.float64(100.0),
                    mission_tf=tf,
                    learning=False,
                    use_gpu=use_gpu,
                )
            case _:
                raise ValueError(f"Unsupported controller class: {ctrl_cls}")

        case = ScenarioCases(
            name=ctrl_name,
            tag=ctrl_name,
            controller=controller,
        )
        scenario.add_case(case)

    suite.add_scenario(scenario)
    suite.run()

    return suite


if __name__ == "__main__":
    run_check_ctrl_tracking()
