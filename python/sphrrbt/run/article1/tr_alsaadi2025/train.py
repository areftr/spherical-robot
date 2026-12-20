import numpy as np

from dynsysutils.controller.controller import CtrlTrackerConf
from dynsysutils.controller.iotimespec import IoTimeSpec
from dynsysutils.enums import SurfaceContactType
from dynsysutils.physeng.engopt import PhysEngOpt
from dynsysutils.physeng.ode.ode import OdeEngine
from dynsysutils.physeng.runopt import RunOpt
from sphrrbt.ctrl.article1.tr_alsaadi2025 import SphrRbtTrAlsaadi2025Ctrl
from sphrrbt.enums import SphrRobotInitCondSetType
from sphrrbt.plnt.conf import SphrRbtConf
from sphrrbt.plnt.opt import SphrRbtOpt
from sphrrbt.pathconfig import DATA_DIR
from sphrrbt.plnt.plnt import SphrRbt
from sphrrbt.scenarios.sphrorigintracking import SphrOriginTrackingScenario
from sphrrbt.scenarios.sphrorigintracking.refs import LissajousTrackRef, path_fn_of, train_curves

N_EPOCH = 6
USE_GPU = True
TF = np.float64(5.0)


def main() -> None:
    conf = SphrRbtConf(baseSurfaceContactType=SurfaceContactType.IdealRotation)
    conf.rbt.paramVersion = 1
    conf.rbt.cntcParamVersion = 1
    opt = SphrRbtOpt()
    opt.initcond.auto_set_type = SphrRobotInitCondSetType.AllForCheck
    plant = SphrRbt(conf=conf, opt=opt)
    ref = train_curves()[0]
    href = LissajousTrackRef(cx=np.float64(0.05), cy=np.float64(0.08), ax=np.float64(0.28), ay=np.float64(0.18), nx=np.float64(3.0), ny=np.float64(2.0), omega=np.float64(0.55), phase=np.float64(0.7), name="lissajous_odd")
    controller = SphrRbtTrAlsaadi2025Ctrl(
        name="tr_alsaadi2025",
        nu_plnt=plant.nu,
        ny_plnt=plant.ny,
        iotimespec=IoTimeSpec(),
        tracker=CtrlTrackerConf(track_ref=SphrOriginTrackingScenario(name="tmp", plant=plant).build_tracking_reference(href)),
        mdl_nom=plant.mdl_nom,
        reg=np.float64(1.0e-2),
        tau_limit=np.float64(100.0),
        mission_tf=TF,
        learning=True,
    )
    model_path = DATA_DIR / "ctrl" / "tr_alsaadi2025.pt"
    controller.begin_session(fresh=True)
    for i_ep in range(N_EPOCH):
        controller.set_track_ref(SphrOriginTrackingScenario(name="tmp", plant=plant).build_tracking_reference(ref))
        x0 = plant.configure_initcond(auto_type=SphrRobotInitCondSetType.OnPath, ref_path_fn=path_fn_of(ref))
        plant.assign_x0(x0)
        eng = OdeEngine(plant=plant, controller=controller, opt=PhysEngOpt())
        runrec = eng.run(runopt=RunOpt(t0=np.float64(0.0), tf=TF), tag=f"tr_alsaadi2025::{ref.name}::ep{i_ep}")
        controller.learn_from_runrec(runrec)
    controller.save_model(model_path)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--n-epoch", type=int, default=None)
    parser.add_argument("--tf", type=float, default=None)
    parser.add_argument("--use-gpu", choices=("true", "false"), default=None)
    args = parser.parse_args()
    if args.n_epoch is not None:
        N_EPOCH = args.n_epoch
    if args.tf is not None:
        TF = np.float64(args.tf)
    if args.use_gpu is not None:
        USE_GPU = args.use_gpu == "true"
    main()
