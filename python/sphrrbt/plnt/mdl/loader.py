from collections.abc import Callable
import copy

import numpy as np

from dynsysutils.enums import SurfaceContactType
from dynsysutils.physmdl.mechanical.mechanism.utility.spatialcontact.cntcforce.smoothstickslip import (
    SimscapeDefaultStickSlip,
    SmoothStickSlip,
)
from dynsysutils.physmdl.mechanical.mechanism.utility.spatialcontact.spatialcontact import (
    SpatialContact,
)
from dynsysutils.physmdl.mechanical.mechanism.body import (
    CubicBody,
    CubicBodyParam,
    SphericalBody,
    SphericalBodyParam,
)
from dynsysutils.physmdl.mechanical.mechanism.body.body import RigidBody
from dynsysutils.physmdl.mechanical.mechanism.component import MechanismComponent
from dynsysutils.physmdl.mechanical.mechanism.joint.weld import WeldJoint
from dynsysutils.physmdl.mechanical.mechanism.joint.cartesian import CartesianJoint
from dynsysutils.physmdl.mechanical.mechanism.joint.revolute import RevoluteJoint, RevoluteJointParam
from dynsysutils.physmdl.mechanical.mechanism.joint.spherical import SphericalJoint
from dynsysutils.physmdl.mechanical.mechanism.mechanism import Mechanism
from dynsysutils.physmdl.mechanical.element.frame import WORLD_FRAME, Frame
from dynsysutils.physmdl.mechanical.mechanism.utility.constraint.idealrotation import (
    IdealRotationConstraint,
)
from dynsysutils.physmdl.mechanical.mechanism.utility.transformation import (
    Transformation,
    TransformationParam,
)
from dynsysutils.physmdl.mechanical.model import MechanicalModel
from dynsysutils.enums import FieldType
from sphrrbt.plnt.conf import SphrRbtFieldOpt
from sphrrbt.plnt.mdl.cntcparam.cntc_v1 import cntc_v1
from sphrrbt.plnt.mdl.cntcparam.cntc_v2 import cntc_v2
from sphrrbt.plnt.mdl.field import Field, FieldContact, build_field, create_field
from sphrrbt.plnt.mdl.mechparam.robot_v1 import robot_v1
from sphrrbt.plnt.mdl.mechparam.robot_v2 import robot_v2
from sphrrbt.plnt.mdl.mechparam.robot_v3 import robot_v3
from sphrrbt.plnt.mdl.mechparam.robot_v4 import robot_v4
from sphrrbt.plnt.mdl.mechparam.robot_v5 import robot_v5
from sphrrbt.plnt.mdl.mechparam.robot_v6 import robot_v6

_MechBuilder = Callable[[], dict]
_MECH_VERSIONS: dict[int, _MechBuilder] = {
    1: robot_v1,
    2: robot_v2,
    3: robot_v3,
    4: robot_v4,
    5: robot_v5,
    6: robot_v6,
}
_CNTC_VERSIONS: dict[int, _MechBuilder] = {1: cntc_v1, 2: cntc_v2}


def load_mech_param_dict(param_version: int) -> dict:
    builder = _MECH_VERSIONS.get(int(param_version), robot_v1)
    param_dict = builder()
    print(
        f"[mechparam] loaded version={int(param_version)} "
        f"(nShndl={param_dict['nShndl']}, nDhndl={param_dict['nDhndl']}, nHndl={param_dict['nHndl']})"
    )
    return param_dict


def load_cntc_param_dict(param_version: int) -> dict:
    builder = _CNTC_VERSIONS.get(int(param_version), cntc_v1)
    param_dict = builder()
    print(f"[cntcparam] loaded version={int(param_version)}")
    return param_dict


def _body_uname(idx: int) -> str:
    if idx == 0:
        return "sphere"
    return f"hndl{idx}"


def _hndl_hid(i_hndl: int, n_shndl: int) -> str:
    if i_hndl < n_shndl:
        result = str(i_hndl + 1)
        return result
    pair = (i_hndl - n_shndl) // 2
    side = (i_hndl - n_shndl) % 2 + 1
    pair_id = n_shndl + 1 + pair
    result = f"{pair_id}{side}"
    return result


def _hndl_id(uname: str) -> str:
    if not uname.startswith("hndl"):
        raise ValueError(f"expected hndl* uname, got {uname!r}")
    result = uname[4:]
    return result


def build_robot_mech(
    param_dict: dict,
    with_free_joint: bool = True,
    sense_deriv: bool = False,
) -> Mechanism:
    sphr_d = param_dict["sphr"]
    sphr_param = param_dict.get("sphr_param")
    if sphr_param is None:
        sphr_param = SphericalBodyParam(
            rad=np.float64(sphr_d["rad"]),
            mass=np.float64(sphr_d["mass"]),
            r_c_rel_o_fBody=np.asarray(sphr_d["r_c_rel_o_fBody"], dtype=np.float64),
            I_c_prnc_fBody=np.asarray(sphr_d["I_c_prnc_fBody"], dtype=np.float64),
            I_c_prdc_fBody=np.asarray(sphr_d["I_c_prdc_fBody"], dtype=np.float64),
        )
    sphr = SphericalBody(
        uname="sphere",
        param=sphr_param,
        vis=param_dict.get("vis"),
    )
    bodies: list[RigidBody] = [sphr]
    body_by_uname: dict[str, RigidBody] = {sphr.uname: sphr}
    body_by_idx: dict[int, str] = {0: "sphere"}
    joints = []
    xforms: list[Transformation] = []
    if with_free_joint:
        f_mid = Frame(uname="fSjnt")
        sjnt_cart = CartesianJoint(uname="sjnt_cart", sensed=True, sense_deriv=sense_deriv)
        sjnt_sphr = SphericalJoint(uname="sjnt_sphr", sensed=True, sense_deriv=sense_deriv)
        sjnt_cart.connect_B(WORLD_FRAME)
        sjnt_cart.connect_F(f_mid)
        sjnt_cart.register_child(sjnt_sphr.uname)
        sjnt_sphr.connect_B(f_mid)
        sjnt_sphr.connect_F(sphr.runtime.frame)
        joints.extend([sjnt_cart, sjnt_sphr])

    hndl_spec = param_dict.get("hndl_spec")
    if hndl_spec is None:
        hndl_spec = []
        for hndl_d in param_dict["hndl"]:
            hndl_spec.append(
                {
                    "body_param": CubicBodyParam(
                        dim=np.asarray(hndl_d["dim"], dtype=np.float64),
                        mass=np.float64(hndl_d["mass"]),
                        r_c_rel_o_fBody=np.asarray(hndl_d["r_c_rel_o_fBody"], dtype=np.float64),
                        I_c_prnc_fBody=np.asarray(hndl_d["I_c_prnc_fBody"], dtype=np.float64),
                        I_c_prdc_fBody=np.asarray(hndl_d["I_c_prdc_fBody"], dtype=np.float64),
                    ),
                    "joint_param": None,
                    "transform_param": TransformationParam(
                        r_rel_prnt_fPrnt=np.asarray(hndl_d["r_o_rel_oPrnt_fPrnt"], dtype=np.float64),
                        R_rel_prnt_fPrnt=np.asarray(hndl_d["R_base_rel_prnt"], dtype=np.float64),
                    ),
                    "parent": int(hndl_d["parent"]),
                    "child": int(hndl_d["child"]),
                    "k": np.float64(hndl_d["k"]),
                    "c": np.float64(hndl_d["c"]),
                }
            )

    n_shndl = int(param_dict["nShndl"])
    for i_hndl, hndl_d in enumerate(hndl_spec):
        body_idx = i_hndl + 1
        prnt_idx = int(hndl_d["parent"])
        prnt_uname = body_by_idx[prnt_idx]
        prnt_body = body_by_uname[prnt_uname]
        body_uname = f"hndl{_hndl_hid(i_hndl, n_shndl)}"
        hid = _hndl_id(body_uname)
        pin_param = hndl_d["transform_param"]
        hndl_param = hndl_d["body_param"]
        hndl = CubicBody(
            uname=body_uname,
            param=hndl_param,
        )
        bodies.append(hndl)
        body_by_uname[body_uname] = hndl
        body_by_idx[body_idx] = body_uname
        jnt_param = hndl_d.get("joint_param")
        if jnt_param is None:
            k_val = hndl_d.get("k")
            c_val = hndl_d.get("c")
            jnt_param = RevoluteJointParam(
                free_axis_index=3,
                k=None if k_val is None else np.float64(k_val),
                c=None if c_val is None else np.float64(c_val),
            )
        f_pinb = Frame(uname=f"fPinb{hid}")
        f_pinf = Frame(uname=f"fPinf{hid}")
        tf_pinb = Transformation(
            uname=f"tf_pinb{hid}",
            param=pin_param,
            frame_F=f_pinb,
        )
        tf_pinb.connect_B(prnt_body.runtime.frame)
        prnt_body.register_child(tf_pinb.uname)
        jnt = RevoluteJoint(
            uname=f"hjnt{hid}",
            sensed=True,
            param=jnt_param,
            sense_deriv=sense_deriv,
        )
        jnt.connect_B(f_pinb)
        tf_pinb.register_child(jnt.uname)
        jnt.connect_F(f_pinf)
        tf_hndl = Transformation(
            uname=f"tf_hndl{hid}",
            param=TransformationParam(
                r_rel_prnt_fPrnt=np.zeros(3, dtype=np.float64),
                R_rel_prnt_fPrnt=np.eye(3, dtype=np.float64),
            ),
        )
        tf_hndl.connect_B(f_pinf)
        jnt.register_child(tf_hndl.uname)
        tf_hndl.connect_F(hndl.runtime.frame)
        joints.append(jnt)
        xforms.extend([tf_pinb, tf_hndl])

    robot = Mechanism(
        name="SphericalRobot",
        body_dict={b.uname: b for b in bodies},
        joint_dict={j.uname: j for j in joints},
        transformation_dict={x.uname: x for x in xforms},
    )
    return robot


def build_ground_parts(param_dict: dict) -> tuple[CubicBody, Transformation]:
    ground_d = param_dict["base_ground"]
    dim = np.asarray(ground_d["dim"], dtype=np.float64).reshape(3)
    if "r_o_rel_oPrnt_fPrnt" in ground_d:
        r_rel = np.asarray(ground_d["r_o_rel_oPrnt_fPrnt"], dtype=np.float64).reshape(3)
    else:
        r_rel = np.array([0.0, 0.0, -0.5 * float(dim[2])], dtype=np.float64)
    R_rel = np.asarray(ground_d["orientation"], dtype=np.float64).reshape(3, 3)
    centroid = np.asarray(ground_d["centroid"], dtype=np.float64).reshape(3)
    r_c = R_rel.T @ (centroid - r_rel)
    ground_param = CubicBodyParam(
        dim=dim,
        mass=np.float64(0.0),
        r_c_rel_o_fBody=r_c,
        I_c_prnc_fBody=np.zeros(3, dtype=np.float64),
        I_c_prdc_fBody=np.zeros(3, dtype=np.float64),
    )
    ground = CubicBody(
        uname="ground",
        param=ground_param,
        sense=False,
        sense_com=False,
    )
    tf_ground = Transformation(
        uname="tf_ground",
        param=TransformationParam(
            r_rel_prnt_fPrnt=r_rel,
            R_rel_prnt_fPrnt=R_rel,
        ),
    )
    tf_ground.connect_B(WORLD_FRAME)
    tf_ground.connect_F(ground.runtime.frame)
    return ground, tf_ground


def build_ground_mech(param_dict: dict) -> Mechanism:
    ground, tf_ground = build_ground_parts(param_dict)
    mech = Mechanism(
        name="Base Ground",
        body_dict={ground.uname: ground},
        transformation_dict={tf_ground.uname: tf_ground},
    )
    return mech


def build_cntc(
    cntc_list: list[SpatialContact],
    robot: Mechanism,
    ground: CubicBody,
    baseSurfaceContactType: SurfaceContactType,
    cntc_param_dict: dict,
    sense_deriv: bool = False,
) -> None:
    if len(cntc_list) != 0:
        raise ValueError("build_cntc requires empty cntc_list")
    mechanical_ir = baseSurfaceContactType == SurfaceContactType.IdealRotation
    if mechanical_ir:
        print("[build_cntc] skipped SpatialContact for mechanical IdealRotation")
        return
    sphr = robot.body_dict["sphere"]
    if baseSurfaceContactType == SurfaceContactType.IdealRotation:
        forcemdl = None
    elif baseSurfaceContactType == SurfaceContactType.SimscapeDefault:
        forcemdl = SimscapeDefaultStickSlip(cntc_param_dict)
    else:
        forcemdl = SmoothStickSlip(cntc_param_dict)
    cntc_list.append(
        SpatialContact(
            body1=ground,
            body2=sphr,
            forcemdl=forcemdl,
            uname="cntc",
            sensed=True,
            sense_deriv=sense_deriv,
        )
    )
    print(
        f"[build_cntc] cntc_list={len(cntc_list)} "
        f"baseSurfaceContactType={baseSurfaceContactType.name}"
    )


def _add_ideal_rotation_chain(
    robot: Mechanism,
    ground: CubicBody,
    sense_deriv: bool = False,
) -> IdealRotationConstraint:
    sphr = robot.body_dict["sphere"]
    if isinstance(sphr, SphericalBody) and sphr.rad is not None:
        rad = float(sphr.rad)
    else:
        rad = 1.0
    ir = IdealRotationConstraint(
        body1=ground,
        body2=sphr,
        name="cntc",
        r_cntc_rel_oBody1_fBody1=np.array([0.0, 0.0, -rad], dtype=np.float64),
        n_cnst=3,
        nDof=0,
        rad=rad,
        sensed=False,
        sense_deriv=sense_deriv,
    )
    ir.wire_chain()
    robot.register_transformation(ir.xf_surf)
    robot.register_joint(ir.cartesian)
    robot.register_transformation(ir.xf_z)
    robot.register_joint(ir.spherical)
    robot.component_list.append(ir)
    ordered: dict = {
        ir.cartesian.uname: ir.cartesian,
        ir.spherical.uname: ir.spherical,
    }
    for uname, jnt in robot.joint_dict.items():
        if uname not in ordered:
            ordered[uname] = jnt
    robot.joint_dict = ordered
    print(
        f"[ideal_rotation] chain ground -> {ir.xf_surf.uname} -> {ir.cartesian.uname} "
        f"-> {ir.xf_z.uname} -> {ir.spherical.uname} -> {sphr.uname}"
    )
    return ir


def _populate_structure(
    robot: Mechanism,
    ground: CubicBody,
    tf_ground: Transformation,
    nShndl: int,
    nDhndl: int,
    nHndl: int,
    field: Field,
    sense_deriv: bool = False,
) -> None:
    from dynsysutils.physmdl.mechanical.mechanism.group import MechanismGroup
    from dynsysutils.physmdl.mechanical.sensor import TranslationalKinSensor

    hndl: list[MechanismComponent] = []
    for body in robot.body_dict.values():
        if body.uname.startswith("hndl"):
            hndl.append(body)
    shndl: list[MechanismComponent] = list(hndl[:nShndl])
    dhndl_pair_groups: list[MechanismGroup] = []
    for i_dhndl in range(nDhndl):
        idx1 = nShndl + 2 * i_dhndl
        idx2 = idx1 + 1
        hndlj1 = robot.joint_dict["hjnt" + hndl[idx1].uname[4:]]
        hndlj2 = robot.joint_dict["hjnt" + hndl[idx2].uname[4:]]
        dhndl_pair = MechanismGroup(
            uname=f"dhndl{i_dhndl + 1}",
            components=[hndlj1, hndlj2],
        )
        dhndl_pair_groups.append(dhndl_pair)
    sphr = robot.body_dict["sphere"]
    robot_comps: list[MechanismComponent] = [sphr, *hndl]
    hndl_group = MechanismGroup(uname="hndl", components=hndl)
    shndl_group = MechanismGroup(uname="shndl", components=shndl)
    dhndl_group = MechanismGroup(
        uname="dhndl",
        components=list(dhndl_pair_groups),
        subgroups=list(dhndl_pair_groups),
    )
    subgroups = [hndl_group, shndl_group, dhndl_group]
    extra_comps: list = [hndl_group, shndl_group, dhndl_group]
    if field.field_type != FieldType.Void:
        field_group, field_subgroups = field.build_mechanism_group(ground)
        subgroups.append(field_group)
        extra_comps.extend(field_subgroups)
    from dynsysutils.physmdl.mechanical.mechanism.group import MechanismGroupConf

    robot_group = MechanismGroup(
        uname="robot",
        components=robot_comps,
        conf=MechanismGroupConf(sensed=True, sense_deriv=sense_deriv, sensor_name="mech"),
    )
    subgroups.append(robot_group)
    structure = MechanismGroup(
        uname="structure",
        components=[],
        subgroups=subgroups,
    )
    robot.component_list.extend([*extra_comps, robot_group, structure])
    robot.structure = structure


def load_mdl(
    mech_param_version: int,
    cntc_param_version: int,
    baseSurfaceContactType: SurfaceContactType,
    model_cls: type[MechanicalModel] = MechanicalModel,
    sense_deriv_dependent: bool = False,
    field_opt: SphrRbtFieldOpt | None = None,
    field: Field | None = None,
) -> MechanicalModel:
    print("--- Model Creation ---")
    mech_param_dict = load_mech_param_dict(mech_param_version)
    cntc_param_dict = load_cntc_param_dict(cntc_param_version)
    mdl = model_cls(name="sphrrbt")
    mdl.conf.sense_deriv_dependent = sense_deriv_dependent
    mdl.environment.param.g = np.float64(mech_param_dict["g"])
    ground, tf_ground = build_ground_parts(mech_param_dict)
    resolved_field = (
        build_field(field_opt=field_opt, ground_body=ground) if field is None else field
    )
    is_void = resolved_field.field_type == FieldType.Void
    if (not is_void) and resolved_field.ground_body is None:
        resolved_field.ground_body = ground
    mechanical_ir = (not is_void) and (baseSurfaceContactType == SurfaceContactType.IdealRotation)
    robot = build_robot_mech(
        mech_param_dict,
        with_free_joint=not mechanical_ir,
        sense_deriv=sense_deriv_dependent,
    )
    weld = None
    has_base_ground = mechanical_ir or (
        resolved_field.field_type
        in (
            FieldType.FlatGround,
            FieldType.RandomObstacles,
            FieldType.InclinedSurfaces,
            FieldType.Stairs,
        )
    )
    if has_base_ground:
        weld_frame = Frame(uname="f_wjnt_ground")
        weld = WeldJoint(uname="wjnt_ground", sensed=True, sense_deriv=sense_deriv_dependent)
        if "ground" in tf_ground.chld_uname_list:
            tf_ground.chld_uname_list.remove("ground")
        if tf_ground.uname in ground.runtime.frame.prnt_uname_list:
            ground.runtime.frame.prnt_uname_list.remove(tf_ground.uname)
        tf_ground.connect_F(weld_frame)
        tf_ground.register_child(weld.uname)
        weld.connect_B(weld_frame)
        weld.connect_F(ground.runtime.frame)
        robot.register_body(ground)
        robot.register_joint(weld)
        robot.register_transformation(tf_ground)
    create_field(
        robot,
        resolved_field.field_type,
        ground_body=ground if has_base_ground else None,
        tf_ground=tf_ground if has_base_ground else None,
        ground_joint=weld if has_base_ground else None,
        resolved_field=resolved_field,
    )
    _populate_structure(
        robot,
        ground,
        tf_ground,
        nShndl=int(mech_param_dict["nShndl"]),
        nDhndl=int(mech_param_dict["nDhndl"]),
        nHndl=int(mech_param_dict["nHndl"]),
        field=resolved_field,
        sense_deriv=sense_deriv_dependent,
    )
    for body in robot.body_dict.values():
        body.conf.sense = True
        body.conf.sense_com = True
        body.conf.sense_deriv = sense_deriv_dependent
        body.conf.sensor_name = "sphr" if body.uname == "sphere" else body.uname
        body.runtime.frame.conf.sensed = True
        if body.runtime.frame_com is not None:
            body.runtime.frame_com.conf.sensed = True
    mdl.mechanism = robot
    mdl.mechanism.cntc_list = []
    if is_void:
        pass
    elif not mechanical_ir:
        sphr = robot.body_dict["sphere"]
        ground_bodies = list(mdl.environment.field.ground) if mdl.environment.field is not None else [ground]
        if baseSurfaceContactType == SurfaceContactType.SimscapeDefault:
            from dynsysutils.physmdl.mechanical.mechanism.utility.spatialcontact.cntcforce.smoothstickslip import (
                SimscapeDefaultStickSlip,
            )

            def _make_forcemdl():
                return SimscapeDefaultStickSlip(cntc_param_dict)
        else:
            def _make_forcemdl():
                return SmoothStickSlip(cntc_param_dict)
        for idx_g, g_body in enumerate(ground_bodies):
            cntc_uname = "cntc" if idx_g == 0 else f"cntc_{g_body.uname}"
            sc = SpatialContact(
                body1=g_body,
                body2=sphr,
                forcemdl=_make_forcemdl(),
                uname=cntc_uname,
                sensed=True,
                sense_deriv=sense_deriv_dependent,
            )
            mdl.mechanism.cntc_list.append(sc)
            mdl.mechanism.spatialcontact_dict[sc.uname] = sc
        print(
            f"[build_cntc] cntc_list={len(mdl.mechanism.cntc_list)} "
            f"baseSurfaceContactType={baseSurfaceContactType.name}"
        )
        if resolved_field.has_obstacles:
            fc = FieldContact(
                ground=ground_bodies[0],
                sphere=sphr,
                field=resolved_field,
                forcemdl=_make_forcemdl(),
                uname="field_cntc",
                include_surfaces=False,
                include_obstacles=True,
            )
            mdl.mechanism.spatialcontact_dict[fc.uname] = fc
            print(f"[field] attached FieldContact (obstacles) for {resolved_field.field_type.name}")
    if mechanical_ir:
        _add_ideal_rotation_chain(robot, ground, sense_deriv=sense_deriv_dependent)
    mdl.field = resolved_field
    mdl.configure(verbose=False)
    print(f"[load_mdl] n={mdl.n} np={mdl.np} nv={mdl.nv} nu={mdl.nu}")
    return mdl


def load_nominal_model(
    mdl: MechanicalModel,
    perturbation_profile: str = "legacy",
) -> MechanicalModel:
    mdl_nom = copy.deepcopy(mdl)
    sphr = mdl_nom.mechanism.body_dict["sphere"]
    if perturbation_profile == "physical":
        # Realistic anisotropic +10% shell mass, +20%/+15%/+25% shell inertia,
        # +15% handle mass, +20% handle inertia, and -40% nominal joint damping mismatch.
        sphr.param.mass = np.float64(float(sphr.param.mass) * 1.10)
        I_sphr = sphr.param.I_c_prnc_fBody.copy()
        I_sphr = I_sphr * np.array([1.20, 1.15, 1.25], dtype=np.float64)
        sphr.param.I_c_prnc_fBody = I_sphr
        for bname, body in mdl_nom.mechanism.body_dict.items():
            if bname.startswith("hndl"):
                body.param.mass = np.float64(float(body.param.mass) * 1.15)
                body.param.I_c_prnc_fBody = body.param.I_c_prnc_fBody * np.float64(1.20)
        for jname, jnt in mdl_nom.mechanism.joint_dict.items():
            if jname.startswith("hjnt") and jnt.param.c is not None:
                jnt.param.c = np.float64(float(jnt.param.c) * 0.60)
        print(
            f"[load_nominal_model:physical] sphere m={float(sphr.param.mass):.3f} "
            f"I={np.round(sphr.param.I_c_prnc_fBody, 4)}; handles +15% m, +20% I, -40% c"
        )
        return mdl_nom

    I_sphr = sphr.param.I_c_prnc_fBody.copy()
    I_sphr[2] = I_sphr[2] * np.float64(1.2)
    sphr.param.I_c_prnc_fBody = I_sphr
    print(f"[load_nominal_model] sphere I_c_prnc_fBody[2]={I_sphr[2]}")
    hndl_key = "hndl1" if "hndl1" in mdl_nom.mechanism.body_dict else "hndl12"
    hndl = mdl_nom.mechanism.body_dict[hndl_key]
    I_hndl = hndl.param.I_c_prnc_fBody.copy()
    I_hndl[0] = I_hndl[0] * np.float64(1.15)
    hndl.param.I_c_prnc_fBody = I_hndl
    print(f"[load_nominal_model] {hndl_key} I_c_prnc_fBody[0]={I_hndl[0]}")
    return mdl_nom
