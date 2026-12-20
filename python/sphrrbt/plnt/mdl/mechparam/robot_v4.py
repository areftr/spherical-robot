import numpy as np
from sciutils.rotation.elementary import Rz
from dynsysutils.physmdl.mechanical.mechanism.body import CubicBodyParam, SphericalBodyParam
from dynsysutils.physmdl.mechanical.mechanism.joint.revolute import RevoluteJointParam
from dynsysutils.physmdl.mechanical.mechanism.utility.transformation import TransformationParam


def robot_v4() -> dict:
    """Physically realizable minimum-phase Architecture A (dual orthogonal eccentric flywheel handles).

    In dynsysutils, RevoluteJoint(free_axis_index=3) rotates about the joint frame's local +x axis.
    Every rigid-body inertia strictly obeys the triangle inequality, the spherical-cavity bound
    (I_x + I_y + I_z < 2 m r_max^2) inside the R = 0.30 m shell, AND the Proposition 1 minimum-phase
    condition I_{h,x} > m_h l (R - l) under true d'Alembert pure rolling (PureRollingMechanicalModel):
      - Shell: m_s = 1.80 kg, R = 0.30 m, I_s = diag(0.095, 0.100, 0.105) kg*m^2
        (k_g in [0.230, 0.242] m < R; sum(I_s) = 0.300 < 2 m_s R^2 = 0.324).
      - Handles 1 & 2 (rim-weighted eccentric flywheels, r_w = 0.22 m, thickness 0.03 m):
        m_h = 1.60 kg, CoM offset r_c = [0, 0, -0.02] m (l = 0.02 m),
        pivots [0, 0, +0.015] m and [0, 0, -0.015] m, axes e_1 = R_s i_0 (I) and e_2 = R_s j_0 (Rz(pi/2)),
        I_h = diag(0.060, 0.032, 0.032) kg*m^2 (k_{g,x} = 0.194 m < r_w = 0.22 m;
        radial envelope sqrt((0.22+0.02)^2 + 0.03^2) = 0.242 m < R_in = 0.285 m;
        triangle 0.032+0.032=0.064 > 0.060; sum(I_h) = 0.124 < 2 m_h r_w^2 = 0.155;
        minimum-phase margin I_{h,x} = 0.060 >> m_h l (R - l) = 0.00896).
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

    nDhndl = 0
    nShndl = 2
    nHndl = 2
    dim_hndl = np.array([0.03, 0.22, 0.22])
    r_c_hndl = np.array([0.0, 0.0, -0.02])  # hangs vertically down at theta = 0
    mass_hndl = 1.60
    I_hndl = np.array([0.060, 0.032, 0.032])
    I_prdc = np.array([0.0, 0.0, 0.0])
    k_hndl = 0.0
    c_hndl = 0.05

    pivots = [
        np.array([0.0, 0.0, 0.015]),
        np.array([0.0, 0.0, -0.015]),
    ]
    R_bases = [
        np.eye(3, dtype=np.float64),
        Rz(np.pi / 2.0),
    ]

    hndl_list: list[dict] = []
    for i in range(2):
        hndl_list.append({
            "dim": dim_hndl.copy(),
            "r_c_rel_o_fBody": r_c_hndl.copy(),
            "mass": mass_hndl,
            "I_c_prnc_fBody": I_hndl.copy(),
            "I_c_prdc_fBody": I_prdc.copy(),
            "k": k_hndl,
            "c": c_hndl,
            "r_o_rel_oPrnt_fPrnt": pivots[i].copy(),
            "R_base_rel_prnt": R_bases[i].copy(),
            "child": 0,
            "parent": 0,
        })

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
