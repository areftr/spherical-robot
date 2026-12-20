import numpy as np
from sciutils.rotation.elementary import Rz
from dynsysutils.physmdl.mechanical.mechanism.body import CubicBodyParam, SphericalBodyParam
from dynsysutils.physmdl.mechanical.mechanism.joint.revolute import RevoluteJointParam
from dynsysutils.physmdl.mechanical.mechanism.utility.transformation import TransformationParam


def robot_v5() -> dict:
    """Physically realizable minimum-phase Architecture B (serial 2-DOF gimbaled inertial pendulum).

    In dynsysutils, RevoluteJoint(free_axis_index=3) rotates about the joint frame's local +x axis.
    Every rigid-body inertia strictly obeys the triangle inequality, the spherical-cavity bound
    (I_x + I_y + I_z < 2 m r_max^2) inside the R = 0.30 m shell, AND the Proposition 1 minimum-phase
    condition I_2 > m_2 l (R - l) under true d'Alembert pure rolling (PureRollingMechanicalModel):
      - Shell: m_s = 1.80 kg, R = 0.30 m, I_s = diag(0.095, 0.100, 0.105) kg*m^2
        (k_g in [0.230, 0.242] m < R; sum(I_s) = 0.300 < 2 m_s R^2 = 0.324).
      - Link 1 (outer gimbal ring, r_1 = 0.23 m): m_1 = 0.40 kg, CoM at o_s, R_b1 = I (axis e_1 = R_s i_0),
        I_1 = diag(0.008, 0.008, 0.008) kg*m^2 (k_g = 0.141 m < r_1; sum = 0.024 < 0.0423).
      - Link 2 (inner eccentric hollow weighted sphere, r_2 = 0.215 m): m_2 = 2.40 kg, l = 0.035 m,
        r_c = [0, 0, -0.035] m, R_b2 = Rz(pi/2) relative to Link 1 (axis e_2 = R_1 j_0),
        I_2 = diag(0.068, 0.068, 0.068) kg*m^2 (k_g = 0.168 m < r_2 = 0.215 m; envelope 0.250 m < R_in = 0.285 m;
        sum(I_2) = 0.204 < 2 m_2 r_2^2 = 0.222;
        minimum-phase margin I_2 = 0.068 > m_2 l (R - l) = 0.02226).
    """
    sphr_rad = 0.30
    sphr = {
        "rad": sphr_rad,
        "mass": 1.80,
        "r_c_rel_o_fBody": np.array([0.0, 0.0, 0.0]),
        "I_c_prnc_fBody": np.array([0.095, 0.100, 0.105]),
        "I_c_prdc_fBody": np.array([0.0, 0.0, 0.0]),
        "c": 0.0,
    }

    nDhndl = 1
    nShndl = 0
    nHndl = 2
    k_hndl = 0.0
    c_hndl = 0.05

    hndl1 = {
        "dim": np.array([0.02, 0.02, 0.02]),
        "r_c_rel_o_fBody": np.array([0.0, 0.0, 0.0]),
        "mass": 0.40,
        "I_c_prnc_fBody": np.array([0.008, 0.008, 0.008]),
        "I_c_prdc_fBody": np.array([0.0, 0.0, 0.0]),
        "k": k_hndl,
        "c": c_hndl,
        "r_o_rel_oPrnt_fPrnt": np.array([0.0, 0.0, 0.0]),
        "R_base_rel_prnt": np.eye(3, dtype=np.float64),
        "parent": 0,
        "child": 2,
    }
    hndl2 = {
        "dim": np.array([0.215, 0.215, 0.215]),
        "r_c_rel_o_fBody": np.array([0.0, 0.0, -0.035]),
        "mass": 2.40,
        "I_c_prnc_fBody": np.array([0.068, 0.068, 0.068]),
        "I_c_prdc_fBody": np.array([0.0, 0.0, 0.0]),
        "k": k_hndl,
        "c": c_hndl,
        "r_o_rel_oPrnt_fPrnt": np.array([0.0, 0.0, 0.0]),
        "R_base_rel_prnt": Rz(np.pi / 2.0),
        "parent": 1,
        "child": 0,
    }
    hndl_list = [hndl1, hndl2]

    sphr_param = SphericalBodyParam(
        rad=np.float64(sphr["rad"]),
        mass=np.float64(sphr["mass"]),
        r_c_rel_o_fBody=np.asarray(sphr["r_c_rel_o_fBody"], dtype=np.float64),
        I_c_prnc_fBody=np.asarray(sphr["I_c_prnc_fBody"], dtype=np.float64),
        I_c_prdc_fBody=np.asarray(sphr["I_c_prdc_fBody"], dtype=np.float64),
    )
    hndl_spec: list[dict] = []
    for hndl in hndl_list:
        hndl_spec.append(
            {
                "body_param": CubicBodyParam(
                    dim=np.asarray(hndl["dim"], dtype=np.float64),
                    mass=np.float64(hndl["mass"]),
                    r_c_rel_o_fBody=np.asarray(hndl["r_c_rel_o_fBody"], dtype=np.float64),
                    I_c_prnc_fBody=np.asarray(hndl["I_c_prnc_fBody"], dtype=np.float64),
                    I_c_prdc_fBody=np.asarray(hndl["I_c_prdc_fBody"], dtype=np.float64),
                ),
                "joint_param": RevoluteJointParam(
                    free_axis_index=3,
                    k=np.float64(hndl["k"]),
                    c=np.float64(hndl["c"]),
                ),
                "transform_param": TransformationParam(
                    r_rel_prnt_fPrnt=np.asarray(hndl["r_o_rel_oPrnt_fPrnt"], dtype=np.float64),
                    R_rel_prnt_fPrnt=np.asarray(hndl["R_base_rel_prnt"], dtype=np.float64),
                ),
                "parent": int(hndl["parent"]),
                "child": int(hndl["child"]),
            }
        )

    return {
        "g": 9.80665,
        "sphr": sphr,
        "sphr_param": sphr_param,
        "hndl": hndl_list,
        "hndl_spec": hndl_spec,
        "nHndl": nHndl,
        "nShndl": nShndl,
        "nDhndl": nDhndl,
        "base_ground": {
            "name": "Base Ground",
            "centroid": np.array([0.0, 0.0, -0.1]),
            "dim": np.array([4.0, 5.0, 0.2]),
            "r_o_rel_oPrnt_fPrnt": np.array([0.0, 0.0, -0.1]),
            "orientation": np.eye(3, dtype=np.float64),
        },
        "obstacles": [],
    }
