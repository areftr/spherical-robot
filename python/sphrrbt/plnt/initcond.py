from collections.abc import Callable

import numpy as np
from sciutils.rotation.elementary import R_from_seq
from sciutils.rotation.quaternions import rotm2quat

from dynsysutils.physmdl.mechanical.mechanism.utility.constraint.idealrotation import (
    IdealRotationConstraint,
)
from dynsysutils.physmdl.mechanical.model import MechanicalModel
from sphrrbt.enums import SphrRobotInitCondSetType

pi = np.pi


def get_nshndl(mdl: MechanicalModel) -> int:
    result = len(mdl.mechanism.group("shndl").components)
    return result


def get_ndhndl(mdl: MechanicalModel) -> int:
    result = len(mdl.mechanism.group("dhndl").components)
    return result


def get_nhndl(mdl: MechanicalModel) -> int:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    result = nShndl + 2 * nDhndl
    return result


def get_idealrotation_active(mdl: MechanicalModel) -> bool:
    for cnst in mdl.mechanism.component_list:
        if isinstance(cnst, IdealRotationConstraint) and cnst.conf.enabled:
            result = True
            return result
    result = False
    return result


def set_custom_init_cond_idealrotation(mdl: MechanicalModel) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    R_XYZ = R_from_seq("xyz")(0.0, 0.0, 0.0)
    quat = rotm2quat(R_XYZ)
    sphjnt = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[sphjnt.conf.q_p_state__coor] = quat
    result = x0
    return result


def set_custom_init_cond_unconstrained(mdl: MechanicalModel) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    R_XYZ = R_from_seq("xyz")(0.0, 0.0, 0.0)
    quat = rotm2quat(R_XYZ)
    sjnt_sphr = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[sjnt_sphr.conf.q_p_state__coor] = quat
    result = x0
    return result


def set_auto_all_for_check_idealrotation(mdl: MechanicalModel) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    rad = float(mdl.mechanism.body_dict["sphere"].rad)
    R_XYZ = R_from_seq("xyz")(20.0 * (pi / 180.0), 40.0 * (pi / 180.0), 0.0)
    quat = rotm2quat(R_XYZ)
    vel = np.array([0.5, -0.1, 0.0], dtype=np.float64)
    omega = np.array([-vel[1] / rad, vel[0] / rad, 0.0], dtype=np.float64)
    cjnt = mdl.mechanism.joint_dict["sjnt_cart"]
    sphjnt = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[cjnt.conf.q_p_state__coor] = np.array([0.4, -0.5, 0.0], dtype=np.float64)
    x0[cjnt.conf.q_v_state__coor] = vel
    x0[sphjnt.conf.q_p_state__coor] = quat
    x0[sphjnt.conf.q_v_state__coor] = omega
    i_shndl = 0
    for shndl_ in mdl.mechanism.group("shndl").components:
        i_shndl = i_shndl + 1
        hndlj = mdl.mechanism.joint_dict["hjnt" + shndl_.uname[4:]]
        x0[hndlj.conf.q_p_state__coor] = (45.0) * (pi / 180) + (10.0) * i_shndl * (pi / 180)
        x0[hndlj.conf.q_v_state__coor] = (1.0) * (2 * pi) + (0.1) * i_shndl * (2 * pi)
    i_dhndl = 0
    for dhndlj_group in mdl.mechanism.group("dhndl").components:
        i_dhndl = i_dhndl + 1
        idx1 = 2 * i_dhndl - 1
        idx2 = 2 * i_dhndl
        hndlj1 = dhndlj_group[0]
        x0[hndlj1.conf.q_p_state__coor] = (50.0) * (pi / 180) + (15.0) * idx1 * (pi / 180)
        x0[hndlj1.conf.q_v_state__coor] = (1.5) * (2 * pi) + (0.2) * idx1 * (2 * pi)
        hndlj2 = dhndlj_group[1]
        x0[hndlj2.conf.q_p_state__coor] = (60.0) * (pi / 180) + (20.0) * idx2 * (pi / 180)
        x0[hndlj2.conf.q_v_state__coor] = (-1.5) * (2 * pi) + (0.3) * idx2 * (2 * pi)
    result = x0
    return result


def set_auto_all_for_check_unconstrained(mdl: MechanicalModel) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    rad = float(mdl.mechanism.body_dict["sphere"].rad)
    R_XYZ = R_from_seq("xyz")(20.0 * (pi / 180.0), 40.0 * (pi / 180.0), 0.0)
    quat = rotm2quat(R_XYZ)
    d_pen = 1e-4
    v_cntc = np.array([0.01, -0.01, 0.0], dtype=np.float64)
    vel = np.array([0.5, -0.1, 0.0], dtype=np.float64)
    omega = np.array(
        [
            -(vel[1] + v_cntc[1]) / rad,
            (vel[0] + v_cntc[0]) / rad,
            v_cntc[2],
        ],
        dtype=np.float64,
    )
    sjnt_cart = mdl.mechanism.joint_dict["sjnt_cart"]
    sjnt_sphr = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[sjnt_cart.conf.q_p_state__coor] = np.array([0.4, -0.5, rad - d_pen], dtype=np.float64)
    x0[sjnt_sphr.conf.q_p_state__coor] = quat
    x0[sjnt_cart.conf.q_v_state__coor] = vel
    x0[sjnt_sphr.conf.q_v_state__coor] = omega
    i_shndl = 0
    for shndl_ in mdl.mechanism.group("shndl").components:
        i_shndl = i_shndl + 1
        hndlj = mdl.mechanism.joint_dict["hjnt" + shndl_.uname[4:]]
        x0[hndlj.conf.q_p_state__coor] = (45.0) * (pi / 180) + (10.0) * i_shndl * (pi / 180)
        x0[hndlj.conf.q_v_state__coor] = (1.0) * (2 * pi) + (0.1) * i_shndl * (2 * pi)
    i_dhndl = 0
    for dhndlj_group in mdl.mechanism.group("dhndl").components:
        i_dhndl = i_dhndl + 1
        idx1 = 2 * i_dhndl - 1
        idx2 = 2 * i_dhndl
        hndlj1 = dhndlj_group[0]
        x0[hndlj1.conf.q_p_state__coor] = (50.0) * (pi / 180) + (15.0) * idx1 * (pi / 180)
        x0[hndlj1.conf.q_v_state__coor] = (1.5) * (2 * pi) + (0.2) * idx1 * (2 * pi)
        hndlj2 = dhndlj_group[1]
        x0[hndlj2.conf.q_p_state__coor] = (60.0) * (pi / 180) + (20.0) * idx2 * (pi / 180)
        x0[hndlj2.conf.q_v_state__coor] = (-1.5) * (2 * pi) + (0.3) * idx2 * (2 * pi)
    result = x0
    return result


def set_auto_on_reference_path_idealrotation(
    mdl: MechanicalModel,
    ref_path_fn: Callable[[float], tuple[np.ndarray, np.ndarray, np.ndarray]],
) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    p_tar_ref_init, v_tar_ref_init, _ = ref_path_fn(0.0)
    pos = p_tar_ref_init.copy()
    vel = v_tar_ref_init.copy()
    rad = float(mdl.mechanism.body_dict["sphere"].rad)
    R_XYZ = R_from_seq("xyz")(0.0, 0.0, 0.0)
    quat = rotm2quat(R_XYZ)
    omega = np.array([-vel[1] / rad, vel[0] / rad, 0.0], dtype=np.float64)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    cjnt = mdl.mechanism.joint_dict["sjnt_cart"]
    sphjnt = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[cjnt.conf.q_p_state__coor] = np.array([float(pos[0]), float(pos[1]), 0.0], dtype=np.float64)
    x0[cjnt.conf.q_v_state__coor] = vel
    x0[sphjnt.conf.q_p_state__coor] = quat
    x0[sphjnt.conf.q_v_state__coor] = omega
    result = x0
    return result


def set_auto_on_reference_path_unconstrained(
    mdl: MechanicalModel,
    ref_path_fn: Callable[[float], tuple[np.ndarray, np.ndarray, np.ndarray]],
) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    p_tar_ref_init, v_tar_ref_init, _ = ref_path_fn(0.0)
    pos = p_tar_ref_init.copy()
    vel = v_tar_ref_init.copy()
    rad = float(mdl.mechanism.body_dict["sphere"].rad)
    R_XYZ = R_from_seq("xyz")(0.0, 0.0, 0.0)
    quat = rotm2quat(R_XYZ)
    omega = np.array([-vel[1] / rad, vel[0] / rad, 0.0], dtype=np.float64)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    sjnt_cart = mdl.mechanism.joint_dict["sjnt_cart"]
    sjnt_sphr = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[sjnt_cart.conf.q_p_state__coor] = pos[0:3]
    x0[sjnt_sphr.conf.q_p_state__coor] = quat
    x0[sjnt_cart.conf.q_v_state__coor] = vel[0:3]
    x0[sjnt_sphr.conf.q_v_state__coor] = omega[0:3]
    result = x0
    return result


def set_auto_random_idealrotation(
    mdl: MechanicalModel,
    rng: np.random.Generator,
) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    rad = float(mdl.mechanism.body_dict["sphere"].rad)
    roll = float(rng.uniform(-0.3, 0.3))
    pitch = float(rng.uniform(-0.3, 0.3))
    yaw = float(rng.uniform(-np.pi, np.pi))
    R_XYZ = R_from_seq("xyz")(roll, pitch, yaw)
    quat = rotm2quat(R_XYZ)
    vx = float(rng.uniform(-0.5, 0.5))
    vy = float(rng.uniform(-0.5, 0.5))
    omega_z = float(rng.uniform(-0.5, 0.5))
    pos = np.array(
        [float(rng.uniform(-1.0, 1.0)), float(rng.uniform(-1.0, 1.0)), 0.0],
        dtype=np.float64,
    )
    vel = np.array([vx, vy, 0.0], dtype=np.float64)
    omega = np.array([-vy / rad, vx / rad, omega_z], dtype=np.float64)
    cjnt = mdl.mechanism.joint_dict["sjnt_cart"]
    sphjnt = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[cjnt.conf.q_p_state__coor] = pos
    x0[cjnt.conf.q_v_state__coor] = vel
    x0[sphjnt.conf.q_p_state__coor] = quat
    x0[sphjnt.conf.q_v_state__coor] = omega
    i_shndl = 0
    for shndl_ in mdl.mechanism.group("shndl").components:
        i_shndl = i_shndl + 1
        hndlj = mdl.mechanism.joint_dict["hjnt" + shndl_.uname[4:]]
        x0[hndlj.conf.q_p_state__coor] = float(rng.uniform(-0.5, 0.5))
        x0[hndlj.conf.q_v_state__coor] = float(rng.uniform(-1.0, 1.0))
    i_dhndl = 0
    for dhndlj_group in mdl.mechanism.group("dhndl").components:
        i_dhndl = i_dhndl + 1
        idx1 = 2 * i_dhndl - 1
        idx2 = 2 * i_dhndl
        hndlj1 = dhndlj_group[0]
        x0[hndlj1.conf.q_p_state__coor] = float(rng.uniform(-0.5, 0.5))
        x0[hndlj1.conf.q_v_state__coor] = float(rng.uniform(-1.0, 1.0))
        hndlj2 = dhndlj_group[1]
        x0[hndlj2.conf.q_p_state__coor] = float(rng.uniform(-0.5, 0.5))
        x0[hndlj2.conf.q_v_state__coor] = float(rng.uniform(-1.0, 1.0))
    result = x0
    return result


def set_auto_random_unconstrained(
    mdl: MechanicalModel,
    rng: np.random.Generator,
) -> np.ndarray:
    nShndl = get_nshndl(mdl)
    nDhndl = get_ndhndl(mdl)
    nHndl = get_nhndl(mdl)
    x0 = np.zeros((mdl.n_state(),), dtype=np.float64)
    rad = float(mdl.mechanism.body_dict["sphere"].rad)
    roll = float(rng.uniform(-0.3, 0.3))
    pitch = float(rng.uniform(-0.3, 0.3))
    yaw = float(rng.uniform(-np.pi, np.pi))
    R_XYZ = R_from_seq("xyz")(roll, pitch, yaw)
    quat = rotm2quat(R_XYZ)
    vx = float(rng.uniform(-0.5, 0.5))
    vy = float(rng.uniform(-0.5, 0.5))
    omega_z = float(rng.uniform(-0.5, 0.5))
    d_pen = float(rng.uniform(0.0, 1e-5))
    pos = np.array(
        [float(rng.uniform(-1.0, 1.0)), float(rng.uniform(-1.0, 1.0)), rad - d_pen],
        dtype=np.float64,
    )
    vz = float(rng.uniform(-0.05, 0.05))
    vel = np.array([vx, vy, vz], dtype=np.float64)
    omega = np.array(
        [float(rng.uniform(-1.0, 1.0)), float(rng.uniform(-1.0, 1.0)), omega_z],
        dtype=np.float64,
    )
    sjnt_cart = mdl.mechanism.joint_dict["sjnt_cart"]
    sjnt_sphr = mdl.mechanism.joint_dict["sjnt_sphr"]
    x0[sjnt_cart.conf.q_p_state__coor] = pos[0:3]
    x0[sjnt_sphr.conf.q_p_state__coor] = quat
    x0[sjnt_cart.conf.q_v_state__coor] = vel[0:3]
    x0[sjnt_sphr.conf.q_v_state__coor] = omega[0:3]
    i_shndl = 0
    for shndl_ in mdl.mechanism.group("shndl").components:
        i_shndl = i_shndl + 1
        hndlj = mdl.mechanism.joint_dict["hjnt" + shndl_.uname[4:]]
        x0[hndlj.conf.q_p_state__coor] = float(rng.uniform(-0.5, 0.5))
        x0[hndlj.conf.q_v_state__coor] = float(rng.uniform(-1.0, 1.0))
    i_dhndl = 0
    for dhndlj_group in mdl.mechanism.group("dhndl").components:
        i_dhndl = i_dhndl + 1
        idx1 = 2 * i_dhndl - 1
        idx2 = 2 * i_dhndl
        hndlj1 = dhndlj_group[0]
        x0[hndlj1.conf.q_p_state__coor] = float(rng.uniform(-0.5, 0.5))
        x0[hndlj1.conf.q_v_state__coor] = float(rng.uniform(-1.0, 1.0))
        hndlj2 = dhndlj_group[1]
        x0[hndlj2.conf.q_p_state__coor] = float(rng.uniform(-0.5, 0.5))
        x0[hndlj2.conf.q_v_state__coor] = float(rng.uniform(-1.0, 1.0))
    result = x0
    return result


def configure_initcond(
    mdl: MechanicalModel,
    auto_type: SphrRobotInitCondSetType,
    ref_path_fn: Callable[[float], tuple[np.ndarray, np.ndarray, np.ndarray]] | None = None,
    rng: np.random.Generator | None = None,
    custom_x0: np.ndarray | None = None,
) -> np.ndarray:
    idealrotation_active = get_idealrotation_active(mdl)
    match auto_type:
        case SphrRobotInitCondSetType.Custom:
            if custom_x0 is not None:
                x0 = np.asarray(custom_x0, dtype=np.float64).reshape(-1).copy()
            elif idealrotation_active:
                x0 = set_custom_init_cond_idealrotation(mdl)
            else:
                x0 = set_custom_init_cond_unconstrained(mdl)
            print("Initial condition set by custom.")
        case SphrRobotInitCondSetType.AllForCheck:
            if idealrotation_active:
                x0 = set_auto_all_for_check_idealrotation(mdl)
            else:
                x0 = set_auto_all_for_check_unconstrained(mdl)
            print("Initial condition set on all for check.")
        case SphrRobotInitCondSetType.OnPath:
            if ref_path_fn is None:
                raise RuntimeError(
                    "SphrRobotInitCondSetType.OnPath requires a reference-path function handle"
                )
            if idealrotation_active:
                x0 = set_auto_on_reference_path_idealrotation(mdl, ref_path_fn)
            else:
                x0 = set_auto_on_reference_path_unconstrained(mdl, ref_path_fn)
            print("Initial condition set on path.")
        case SphrRobotInitCondSetType.Random:
            if rng is None:
                rng = np.random.default_rng()
            if idealrotation_active:
                x0 = set_auto_random_idealrotation(mdl, rng)
            else:
                x0 = set_auto_random_unconstrained(mdl, rng)
            print("Initial condition set randomly.")
        case _:
            raise ValueError(f"Undefined SphrRobotInitCondSetType: {auto_type}")
    field = getattr(mdl, "field", None)
    if (not idealrotation_active) and field is not None and field.has_nonflat_surface:
        cjnt = mdl.mechanism.joint_dict["sjnt_cart"]
        rad = float(mdl.mechanism.body_dict["sphere"].rad)
        pos_idx = cjnt.conf.q_p_state__coor
        z_surf = field.surface_height(float(x0[pos_idx[0]]), float(x0[pos_idx[1]]), 0.0)
        old_z = float(x0[pos_idx[2]])
        new_z = float(z_surf + rad - 1e-4)
        x0[pos_idx[2]] = np.float64(new_z)
        if mdl.mechanism.cntc_list:
            u0 = np.zeros(int(mdl.nu), dtype=np.float64)
            cntc0 = mdl.mechanism.cntc_list[0]
            for _ in range(3):
                mdl.runtime.time = np.float64(0.0)
                mdl._update_primitive(x0, u0)
                cntc0.update_kinematics()
                if cntc0.runtime.d_pen is None or float(cntc0.runtime.d_pen) <= 0.0:
                    break
                err_pen = float(cntc0.runtime.d_pen) - 1e-4
                if abs(err_pen) < 1e-9:
                    break
                x0[pos_idx[2]] = np.float64(float(x0[pos_idx[2]]) + err_pen)
                new_z = float(x0[pos_idx[2]])
        if abs(new_z - old_z) > 1e-12:
            banner = "*" * 88
            print(f"\n{banner}")
            print("⚠️  WARNING: INITIAL CONDITION AUTO-MODIFIED FOR NON-FLAT FIELD  ⚠️")
            print(
                f"⚠️  field={field.field_type.name} | sjnt_cart.kin.pos[2]: "
                f"{old_z:.8g} -> {new_z:.8g}"
            )
            print(f"{banner}\n")
    result = x0
    return result
