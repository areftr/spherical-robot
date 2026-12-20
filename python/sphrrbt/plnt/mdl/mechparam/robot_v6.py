import numpy as np
from sciutils.rotation.elementary import Rz
from dynsysutils.physmdl.mechanical.mechanism.body import CubicBodyParam, SphericalBodyParam
from dynsysutils.physmdl.mechanical.mechanism.joint.revolute import RevoluteJointParam
from dynsysutils.physmdl.mechanical.mechanism.utility.transformation import TransformationParam


def robot_v6() -> dict:
    """Two separate single handles on opposite sides with orthogonal revolute axes (I and Rz(pi/2))."""
    sphr_rad = 0.3
    sphr = {
        "rad": sphr_rad,
        "mass": 1.5,
        "r_c_rel_o_fBody": np.array([0.0, 0.0, 0.0]),
        "I_c_prnc_fBody": np.array([0.1, 0.2, 0.3]),
        "I_c_prdc_fBody": np.array([0.0, 0.0, 0.0]),
        "c": 0.0,
    }

    nDhndl = 0
    nShndl = 2
    nHndl = 2 * nDhndl + nShndl
    dim_hndl_fHndl = np.array([0.02, 0.05, sphr_rad / 3.0])
    r_cHndl_rel_oHndl_fHndl = np.array([0.0, 0.0, -0.15])
    mass_hndl = 0.5
    I_hndl_cHndl_prnc_fHndl = np.array([0.2, 0.3, 0.5])
    I_hndl_cHhdl_prdc_fHndl = np.array([0.0, 0.0, 0.0])
    k_hndl = 0.5
    c_hndl = 0.1
    r_oHndlX_rel_oPrnt_fPrnt = np.array([2.0 * sphr_rad / 3.0, 0.0, 0.0])

    R_bases = [
        np.eye(3, dtype=np.float64),
        Rz(np.pi / 2.0),
    ]

    hndl_list: list[dict] = []
    for iHndl in range(1, nShndl + 1):
        iAngle = (iHndl - 1) * (2.0 * np.pi) / nShndl
        hndl_list.append({
            "dim": dim_hndl_fHndl.copy(),
            "r_c_rel_o_fBody": r_cHndl_rel_oHndl_fHndl.copy(),
            "mass": mass_hndl,
            "I_c_prnc_fBody": I_hndl_cHndl_prnc_fHndl.copy(),
            "I_c_prdc_fBody": I_hndl_cHhdl_prdc_fHndl.copy(),
            "k": k_hndl,
            "c": c_hndl,
            "r_o_rel_oPrnt_fPrnt": Rz(iAngle) @ r_oHndlX_rel_oPrnt_fPrnt,
            "R_base_rel_prnt": R_bases[iHndl - 1].copy(),
            "child": 0,
            "parent": 0,
        })

    rot_full_w1 = 0.03
    rot_full_w2 = 0.001
    rot_full_t = 0.04
    rot_full_x = sphr_rad + np.array([-rot_full_t, -rot_full_t, 0.0, 0.0])
    rotVis_full_z = np.array([rot_full_w1, 0.0, 0.0, rot_full_w2 / 2.0])
    rot_prtl_angle = np.pi / 4.0
    rot_prtl_offset = rot_prtl_angle / 2.0
    rot_prtl_w1 = rot_full_w2
    rot_prtl_w2 = 0.05
    rot_prtl_t = 0.04
    rot_prtl_x = sphr_rad + np.array([0.0, 0.0, rot_prtl_t, rot_prtl_t])
    rot_prtl_z = np.array([rot_full_w1, 0.0, 0.0, rot_full_w2])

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
                "joint_param": RevoluteJointParam(free_axis_index=3, k=np.float64(hndl["k"]), c=np.float64(hndl["c"])),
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
        "vis": {
            "rot_full_w1": rot_full_w1,
            "rot_full_w2": rot_full_w2,
            "rot_full_t": rot_full_t,
            "rot_full_x": rot_full_x,
            "rotVis_full_z": rotVis_full_z,
            "rot_full_crsc": np.column_stack([rot_full_x, rotVis_full_z]),
            "rot_prtl_angle": rot_prtl_angle,
            "rot_prtl_offset": rot_prtl_offset,
            "rot_prtl_w1": rot_prtl_w1,
            "rot_prtl_w2": rot_prtl_w2,
            "rot_prtl_t": rot_prtl_t,
            "rot_prtl_x": rot_prtl_x,
            "rot_prtl_z": rot_prtl_z,
            "rot_prtl_crsc": np.column_stack([rot_prtl_x, rot_prtl_z]),
        },
        "base_ground": {
            "name": "Base Ground",
            "centroid": np.array([0.0, 0.0, -0.1]),
            "dim": np.array([4.0, 5.0, 0.2]),
            "r_o_rel_oPrnt_fPrnt": np.array([0.0, 0.0, -0.1]),
            "orientation": np.eye(3, dtype=np.float64),
        },
        "obstacles": [],
    }
