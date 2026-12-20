# =============================================================================
# Imports
# =============================================================================
from typing import Any

import numpy as np

from dynsysutils.controller.by_feature.trainable import OfflineTrainableController
from dynsysutils.controller.controller import CtrlTrackerConf
from dynsysutils.controller.iotimespec import IoTimeSpec
from dynsysutils.enums import FieldType, PhysicalEngineType, SurfaceContactType, TimeDomain
from dynsysutils.physeng.engopt import PhysEngOpt, PhysEngSolverOpt
from dynsysutils.physeng.ode.ode import OdeEngine
from dynsysutils.physeng.runopt import RunOpt
from dynsysutils.physeng.simscape.opt import SimscapeOpt
from dynsysutils.physeng.simscape.simscape import SimscapeEngine
from dynsysutils.scenario.core import ScenarioCases, ScenarioSuite

from sphrrbt import pathconfig
from sphrrbt.pathconfig import DATA_DIR
from sphrrbt.ctrl.article1 import SphrRbtTrAlsaadi2025Ctrl
from sphrrbt.enums import (
    CntcParamVersion,
    MechParamVersion,
    SphrRobotInitCondSetType,
)
from sphrrbt.plnt.conf import SphrRbtConf
from sphrrbt.plnt.opt import SphrRbtOpt
from sphrrbt.plnt.plnt import SphrRbt
from sphrrbt.scenarios.sphrorigintracking import SphrOriginTrackingScenario
from sphrrbt.scenarios.sphrorigintracking.refs import (
    CircleTrackRef,
    LemniscateTrackRef,
    LineSegTrackRef,
    LissajousTrackRef,
    PolylineTrackRef,
    SCurveTrackRef,
    SpiralTrackRef,
    path_fn_of,
)

# =============================================================================
# Main
# =============================================================================

CASEVAR_ENG: list[PhysicalEngineType] = [
    PhysicalEngineType.Ode,
    # PhysicalEngineType.Simscape,
]

CTRLPAR_1: dict[str, Any] = {
    "name": "default",
}
# CTRLPAR_2: dict[str, Any] = {
#     "name": "tight_tau",
#     "tau_limit": np.float64(25.0),
#     "reg": np.float64(1.0e-4),
# }
CASEVAR_CTRLPAR: list[dict[str, Any]] = [
    CTRLPAR_1,
    # CTRLPAR_2,
]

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
    TimeDomain.Continuous, None, TimeDomain.Continuous, None, TimeDomain.Discrete, 2e-2,
]
# [TimeDomain.Continuous, None, TimeDomain.Continuous, None, TimeDomain.Continuous, None]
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
# TRACK_REF = LineSegTrackRef(
#     p0=np.array([0.2, -0.2], dtype=np.float64),
#     p1=np.array([-0.3, 0.4], dtype=np.float64),
#     tf=np.float64(10.0),
#     name="lineseg",
# )
# TRACK_REF = SCurveTrackRef(
#     p0=np.array([-0.35, -0.1], dtype=np.float64),
#     p1=np.array([0.35, 0.15], dtype=np.float64),
#     amp=np.float64(0.18),
#     tf=np.float64(10.0),
#     name="scurve",
# )
# TRACK_REF = LemniscateTrackRef(
#     cx=np.float64(0.0),
#     cy=np.float64(0.0),
#     a=np.float64(0.35),
#     omega=np.float64(0.6),
#     name="lemniscate",
# )
# TRACK_REF = SpiralTrackRef(
#     cx=np.float64(0.0),
#     cy=np.float64(0.0),
#     r0=np.float64(0.08),
#     r1=np.float64(0.32),
#     omega=np.float64(0.7),
#     tf=np.float64(10.0),
#     name="spiral",
# )
# TRACK_REF = PolylineTrackRef(
#     waypoints=np.array([[0.0, 0.0], [0.3, 0.0], [0.3, 0.3], [0.0, 0.3]], dtype=np.float64),
#     tf=np.float64(10.0),
#     name="polyline",
# )
# TRACK_REF = LissajousTrackRef(
#     cx=np.float64(0.05),
#     cy=np.float64(0.08),
#     ax=np.float64(0.28),
#     ay=np.float64(0.18),
#     nx=np.float64(3.0),
#     ny=np.float64(2.0),
#     omega=np.float64(0.55),
#     phase=np.float64(0.7),
#     name="lissajous",
# )


def run_test(
    casevar_eng: list[PhysicalEngineType] | None = None,
    casevar_ctrlpar: list[dict[str, Any]] | None = None,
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
    if casevar_eng is None:
        casevar_eng = CASEVAR_ENG
    if casevar_ctrlpar is None:
        casevar_ctrlpar = CASEVAR_CTRLPAR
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
    if initcond_type == SphrRobotInitCondSetType.OnPath and initcond_path is None:
        initcond_path = path_fn_of(track_ref)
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

    suite = ScenarioSuite(
        name="sphrrbt_test_tr_alsaadi2025",
        plant=plant,
        plant_opt=plant_opt,
    )

    td_act, ts_act, td_meas, ts_meas, td_ctrl, ts_ctrl = timedomain
    iotimespec = IoTimeSpec(
        td_actuation=td_act,
        td_meas=td_meas,
        ts_actuation=ts_act,
        ts_meas=ts_meas,
        ts_rec=ts_rec,
    )
    scenario = SphrOriginTrackingScenario(
        name="tracking",
        tag="tracking",
        plant=plant,
        track_ref=track_ref,
        runopt=RunOpt(t0=t0, tf=tf, iotimespec=iotimespec),
    )
    tracking_ref = scenario.build_tracking_reference(track_ref)

    for eng in casevar_eng:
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

        for i_par, ctrlpar in enumerate(casevar_ctrlpar):
            par_name = str(ctrlpar.get("name", f"par{i_par + 1}"))
            case_name = f"tr_alsaadi2025__{eng.name.lower()}__{par_name}"
            controller = SphrRbtTrAlsaadi2025Ctrl(
                name=case_name,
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
            for k, v in ctrlpar.items():
                if k != "name":
                    setattr(controller.param, k, v)
            model_path = DATA_DIR / "ctrl" / "tr_alsaadi2025.pt"
            if isinstance(controller, OfflineTrainableController) and model_path.is_file():
                controller.load_model(model_path)
                controller.opt.learning = False

            case = ScenarioCases(
                name=case_name,
                tag=case_name,
                controller=controller,
                engine_cls=engine_cls,
                engine_opt=engine_opt,
            )
            scenario.add_case(case)

    suite.add_scenario(scenario)
    suite.run()

    return suite


if __name__ == "__main__":
    run_test()
