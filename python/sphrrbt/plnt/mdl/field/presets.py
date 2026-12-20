from __future__ import annotations

import numpy as np

from dynsysutils.physmdl.mechanical.element.frame import WORLD_FRAME, Frame
from dynsysutils.physmdl.mechanical.mechanism.body import (
    CubicBody,
    CubicBodyParam,
    GridSurfaceBody,
    GridSurfaceBodyParam,
    SphericalBody,
    SphericalBodyParam,
)
from dynsysutils.physmdl.mechanical.element.field import Field as DynsysField
from dynsysutils.physmdl.mechanical.mechanism.joint import Joint
from dynsysutils.physmdl.mechanical.mechanism.joint.prismatic import (
    PrismaticJoint,
    PrismaticJointParam,
)
from dynsysutils.physmdl.mechanical.mechanism.joint.revolute import (
    RevoluteJoint,
    RevoluteJointParam,
)
from dynsysutils.physmdl.mechanical.mechanism.mechanism import Mechanism
from dynsysutils.physmdl.mechanical.mechanism.utility.transformation import (
    Transformation,
    TransformationParam,
)
from dynsysutils.physmdl.mechanical.model import MechanicalModel
from sciutils.rotation.elementary import Ry
from dynsysutils.enums import FieldType
from sphrrbt.plnt.conf import SphrRbtFieldOpt
from sphrrbt.plnt.mdl.field.elements import (
    AnalyticSurface,
    CircularMotion,
    DynamicObstacle,
    FieldElement,
    FlatPlaneSurface,
    InclinedPlaneSurface,
    SinusoidalMotion,
    StaircaseSurface,
    StaticBoxObstacle,
    StaticCylinderObstacle,
    StaticSphereObstacle,
    make_sinusoidal_hill_surface,
)
from sphrrbt.plnt.mdl.field.field import Field


def build_field(
    field_opt: SphrRbtFieldOpt | None = None,
    ground_body: CubicBody | None = None,
) -> Field:
    """Build a ``Field`` preset according to ``field_opt.field_type``."""
    opt = SphrRbtFieldOpt() if field_opt is None else field_opt
    ftype = opt.field_type
    xmin, xmax, ymin, ymax = opt.bounds

    if ftype == FieldType.Void:
        return Field(
            field_type=ftype,
            name="void",
            ground_body=None,
            surfaces=[],
            static_obstacles=[],
            dynamic_obstacles=[],
        )

    base_flat = FlatPlaneSurface(
        uname="base_flat_ground",
        z0=0.0,
        bounds=(min(xmin, -20.0), max(xmax, 20.0), min(ymin, -20.0), max(ymax, 20.0)),
    )

    if ftype == FieldType.FlatGround:
        return Field(
            field_type=ftype,
            name="flat_ground",
            ground_body=ground_body,
            surfaces=[base_flat],
            static_obstacles=[],
            dynamic_obstacles=[],
        )

    if ftype == FieldType.RandomObstacles:
        rng = np.random.default_rng(int(opt.seed))
        static_obs: list[FieldElement] = []
        dynamic_obs: list[FieldElement] = []
        placed: list[tuple[float, float, float]] = [(0.0, 0.0, 0.9), (0.4, -0.5, 0.9)]
        for i in range(int(opt.n_static_obstacles)):
            for _ in range(40):
                x = float(rng.uniform(xmin + 0.6, xmax - 0.6))
                y = float(rng.uniform(ymin + 0.6, ymax - 0.6))
                rad = float(rng.uniform(0.18, 0.42))
                if all(np.hypot(x - px, y - py) > (rad + pr + 0.35) for px, py, pr in placed):
                    placed.append((x, y, rad))
                    kind = i % 3
                    if kind == 0:
                        static_obs.append(
                            StaticCylinderObstacle(
                                uname=f"obs_static_cyl_{i + 1}",
                                center_xy=(x, y),
                                radius=rad,
                                height=float(rng.uniform(0.5, 1.0)),
                            )
                        )
                    elif kind == 1:
                        h = float(rng.uniform(0.4, 0.8))
                        static_obs.append(
                            StaticBoxObstacle(
                                uname=f"obs_static_box_{i + 1}",
                                center=(x, y, 0.5 * h),
                                dim=(2.0 * rad, 1.6 * rad, h),
                                rpy_rad=(0.0, 0.0, float(rng.uniform(-np.pi, np.pi))),
                            )
                        )
                    else:
                        static_obs.append(
                            StaticSphereObstacle(
                                uname=f"obs_static_sphr_{i + 1}",
                                center=(x, y, rad),
                                radius=rad,
                            )
                        )
                    break
        for j in range(int(opt.n_dynamic_obstacles)):
            cx = float(rng.uniform(xmin + 1.2, xmax - 1.2))
            cy = float(rng.uniform(ymin + 1.2, ymax - 1.2))
            if np.hypot(cx, cy) < 1.2:
                cx = 1.6 * (1.0 if j % 2 == 0 else -1.0)
            if j % 2 == 0:
                motion = SinusoidalMotion(
                    p0=(cx, cy, 0.28),
                    amplitude=(0.6, 0.0, 0.0),
                    omega=float(rng.uniform(0.6, 1.4)),
                    phase=float(rng.uniform(0.0, 2.0 * np.pi)),
                )
                dynamic_obs.append(
                    DynamicObstacle(
                        uname=f"obs_dyn_sphr_{j + 1}",
                        shape="sphere",
                        motion=motion,
                        radius=0.28,
                    )
                )
            else:
                motion = CircularMotion(
                    center=(cx, cy, 0.0),
                    orbit_radius=0.75,
                    omega=float(rng.uniform(0.5, 1.1)),
                    phase=float(rng.uniform(0.0, 2.0 * np.pi)),
                )
                dynamic_obs.append(
                    DynamicObstacle(
                        uname=f"obs_dyn_cyl_{j + 1}",
                        shape="cylinder",
                        motion=motion,
                        radius=0.24,
                        height=0.7,
                    )
                )
        return Field(
            field_type=ftype,
            name="random_obstacles",
            ground_body=ground_body,
            surfaces=[base_flat],
            static_obstacles=static_obs,
            dynamic_obstacles=dynamic_obs,
        )

    if ftype == FieldType.InclinedSurfaces:
        ramp1 = InclinedPlaneSurface(
            uname="inclined_ramp_east",
            top_center=np.array([1.6, 0.0, 0.14], dtype=np.float64),
            length=2.0,
            width=2.0,
            pitch_rad=-np.radians(8.0),
        )
        ramp2 = InclinedPlaneSurface(
            uname="inclined_ramp_north",
            top_center=np.array([-1.5, 1.8, 0.16], dtype=np.float64),
            length=1.8,
            width=1.8,
            roll_rad=np.radians(10.0),
        )
        return Field(
            field_type=ftype,
            name="inclined_surfaces",
            ground_body=ground_body,
            surfaces=[base_flat, ramp1, ramp2],
            static_obstacles=[],
            dynamic_obstacles=[],
        )

    if ftype == FieldType.InclinedDynamicSurface:
        inclined_dyn = InclinedPlaneSurface(
            uname="inclined_dynamic_ground",
            top_center=np.array([0.0, 0.0, 0.0], dtype=np.float64),
            length=10.0,
            width=10.0,
            pitch_rad=-np.radians(6.0),
        )
        return Field(
            field_type=ftype,
            name="inclined_dynamic_surface",
            ground_body=ground_body,
            surfaces=[inclined_dyn],
            static_obstacles=[],
            dynamic_obstacles=[],
        )

    if ftype == FieldType.Stairs:
        stairs = StaircaseSurface(
            uname="staircase_main",
            origin=(1.8, 0.0, 0.0),
            n_steps=5,
            tread=0.38,
            riser=0.06,
            width=4.0,
            yaw_rad=0.0,
            landing_length=1.2,
        )
        return Field(
            field_type=ftype,
            name="stairs",
            ground_body=ground_body,
            surfaces=[base_flat, stairs],
            static_obstacles=[],
            dynamic_obstacles=[],
        )

    if ftype in (FieldType.CustomSurface, FieldType.CustomDynamicSurface):
        hill = make_sinusoidal_hill_surface(
            uname="custom_analytic_surface",
            bounds=(-4.0, 4.0, -4.0, 4.0),
            amp_wave=0.08,
            kx=0.8,
            ky=0.8,
            amp_dome=0.10,
            dome_center=(0.8, 0.5),
            dome_sigma=1.0,
            base_z=0.0,
            smooth_blend=True,
        )
        return Field(
            field_type=ftype,
            name="custom_surface"
            if ftype == FieldType.CustomSurface
            else "custom_dynamic_surface",
            ground_body=ground_body,
            surfaces=[hill],
            static_obstacles=[],
            dynamic_obstacles=[],
        )

    raise ValueError(f"Unknown FieldType: {ftype!r}")


def _make_field_cubic(
    uname: str,
    dim: np.ndarray,
    center: np.ndarray,
    R: np.ndarray | None = None,
) -> tuple[CubicBody, Transformation]:
    R_use = np.eye(3, dtype=np.float64) if R is None else np.asarray(R, dtype=np.float64).reshape(3, 3)
    c_use = np.asarray(center, dtype=np.float64).reshape(3)
    param = CubicBodyParam(
        dim=np.asarray(dim, dtype=np.float64).reshape(3),
        mass=np.float64(0.0),
        r_c_rel_o_fBody=np.zeros(3, dtype=np.float64),
        I_c_prnc_fBody=np.zeros(3, dtype=np.float64),
        I_c_prdc_fBody=np.zeros(3, dtype=np.float64),
    )
    body = CubicBody(uname=uname, param=param, sense=False, sense_com=False)
    body.runtime.frame.runtime.r_o = c_use.copy()
    body.runtime.frame.runtime.R = R_use.copy()
    xf = Transformation(
        uname=f"tf_{uname}",
        param=TransformationParam(r_rel_prnt_fPrnt=c_use, R_rel_prnt_fPrnt=R_use),
    )
    xf.connect_B(WORLD_FRAME)
    xf.connect_F(body.runtime.frame)
    return body, xf


def _make_field_sphere(
    uname: str,
    radius: float,
    center: np.ndarray,
) -> tuple[SphericalBody, Transformation]:
    c_use = np.asarray(center, dtype=np.float64).reshape(3)
    param = SphericalBodyParam(
        rad=np.float64(radius),
        mass=np.float64(0.0),
        r_c_rel_o_fBody=np.zeros(3, dtype=np.float64),
        I_c_prnc_fBody=np.zeros(3, dtype=np.float64),
        I_c_prdc_fBody=np.zeros(3, dtype=np.float64),
    )
    body = SphericalBody(uname=uname, param=param, sense=False, sense_com=False)
    body.runtime.frame.conf.sensed = False
    if body.runtime.frame_com is not None:
        body.runtime.frame_com.conf.sensed = False
    body.runtime.frame.runtime.r_o = c_use.copy()
    body.runtime.frame.runtime.R = np.eye(3, dtype=np.float64)
    xf = Transformation(
        uname=f"tf_{uname}",
        param=TransformationParam(r_rel_prnt_fPrnt=c_use, R_rel_prnt_fPrnt=np.eye(3, dtype=np.float64)),
    )
    xf.connect_B(WORLD_FRAME)
    xf.connect_F(body.runtime.frame)
    return body, xf


def _make_grid_surface_body(
    surf: AnalyticSurface,
    uname: str = "custom_grid_surface",
    n_grid: int = 161,
    connect_world: bool = True,
) -> tuple[GridSurfaceBody, Transformation | None]:
    xmin, xmax, ymin, ymax = surf.bounds
    xg = np.linspace(float(xmin), float(xmax), int(n_grid), dtype=np.float64)
    yg = np.linspace(float(ymin), float(ymax), int(n_grid), dtype=np.float64)
    zg = np.zeros((xg.size, yg.size), dtype=np.float64)
    for i, xv in enumerate(xg):
        for j, yv in enumerate(yg):
            zg[i, j] = float(surf.height_fn(float(xv), float(yv)))
    body = GridSurfaceBody(
        uname=uname,
        param=GridSurfaceBodyParam(x_grid=xg, y_grid=yg, z_heights=zg),
        vis={"opacity": 0.65},
        sense=False,
        sense_com=False,
    )
    body.runtime.frame.runtime.r_o = np.zeros(3, dtype=np.float64)
    body.runtime.frame.runtime.R = np.eye(3, dtype=np.float64)
    if not connect_world:
        return body, None
    xf = Transformation(
        uname=f"tf_{uname}",
        param=TransformationParam(
            r_rel_prnt_fPrnt=np.zeros(3, dtype=np.float64),
            R_rel_prnt_fPrnt=np.eye(3, dtype=np.float64),
        ),
    )
    xf.connect_B(WORLD_FRAME)
    xf.connect_F(body.runtime.frame)
    return body, xf


def _add_surface_to_field(field: DynsysField, surf: FieldElement) -> None:
    if isinstance(surf, InclinedPlaneSurface):
        body, xf = _make_field_cubic(surf.uname, 2.0 * surf._half, surf._center, surf.rot)
        field.add_ground(body, transform=xf)
    elif isinstance(surf, StaircaseSurface):
        for k, (center, half, _smin, _smax, _ztop) in enumerate(surf._steps):
            body, xf = _make_field_cubic(f"{surf.uname}_step_{k + 1}", 2.0 * half, center, surf.rot)
            field.add_ground(body, transform=xf)
    elif isinstance(surf, AnalyticSurface):
        body, xf = _make_grid_surface_body(surf, uname=surf.uname, connect_world=True)
        field.add_ground(body, transform=xf)


def _add_obstacle_to_field(field: DynsysField, obs: FieldElement) -> None:
    if isinstance(obs, StaticBoxObstacle):
        rot = getattr(obs, "rot", np.eye(3, dtype=np.float64))
        body, xf = _make_field_cubic(obs.uname, obs.dim, obs.center, rot)
        field.add_obstacle(body, transform=xf)
    elif isinstance(obs, StaticCylinderObstacle):
        dim = np.array([2.0 * obs.radius, 2.0 * obs.radius, obs.height], dtype=np.float64)
        center = np.array([obs.cx, obs.cy, obs.z_base + 0.5 * obs.height], dtype=np.float64)
        body, xf = _make_field_cubic(obs.uname, dim, center)
        field.add_obstacle(body, transform=xf)
    elif isinstance(obs, StaticSphereObstacle):
        body, xf = _make_field_sphere(obs.uname, obs.radius, obs.center)
        field.add_obstacle(body, transform=xf)
    elif isinstance(obs, DynamicObstacle):
        pos0 = obs.pose(0.0)[0]
        if obs.shape == "sphere":
            body, xf = _make_field_sphere(obs.uname, obs.radius, pos0)
        elif obs.shape == "cylinder":
            dim = np.array([2.0 * obs.radius, 2.0 * obs.radius, obs.height], dtype=np.float64)
            center = np.array([pos0[0], pos0[1], pos0[2] + 0.5 * obs.height], dtype=np.float64)
            body, xf = _make_field_cubic(obs.uname, dim, center)
        else:
            dim = np.asarray(obs.dim, dtype=np.float64).reshape(3)
            body, xf = _make_field_cubic(obs.uname, dim, pos0)
        field.add_obstacle(body, transform=xf)


def create_field(
    target: MechanicalModel | Mechanism,
    field_type: FieldType,
    *,
    ground_body: CubicBody | None = None,
    tf_ground: Transformation | None = None,
    ground_joint: Joint | None = None,
    resolved_field: Field | None = None,
) -> DynsysField | None:
    """Create and attach a library ``Field`` on ``target`` according to ``field_type``."""
    env = target.environment if isinstance(target, MechanicalModel) else target
    if env is None:
        raise ValueError("create_field: target has no MechanicalEnvironment")
    match field_type:
        case FieldType.Void:
            env.field = None
            return None
        case (
            FieldType.FlatGround
            | FieldType.RandomObstacles
            | FieldType.InclinedSurfaces
            | FieldType.Stairs
        ):
            field = DynsysField(name=field_type.name.lower())
            if ground_body is not None:
                field.add_ground(ground_body, transform=tf_ground, joint=ground_joint)
            src_field = resolved_field if resolved_field is not None else build_field(
                SphrRbtFieldOpt(field_type=field_type), ground_body=ground_body
            )
            for surf in src_field.surfaces:
                _add_surface_to_field(field, surf)
            for obs in src_field.obstacles:
                _add_obstacle_to_field(field, obs)
            env.field = field
            return field
        case FieldType.InclinedDynamicSurface:
            field = DynsysField(name="inclined_dynamic_surface")
            if ground_body is not None:
                field.add_ground(ground_body, transform=tf_ground, joint=ground_joint)
            src_field = resolved_field if resolved_field is not None else build_field(
                SphrRbtFieldOpt(field_type=field_type), ground_body=ground_body
            )
            surf = next(
                (s for s in src_field.surfaces if isinstance(s, InclinedPlaneSurface)),
                None,
            )
            if surf is not None:
                xf_base = Transformation(
                    uname=f"tf_{surf.uname}_base",
                    param=TransformationParam(
                        r_rel_prnt_fPrnt=surf._center.copy(),
                        R_rel_prnt_fPrnt=surf.rot.copy(),
                    ),
                )
                f_jnt = Frame(uname=f"f_{surf.uname}_jnt")
                jnt = RevoluteJoint(
                    uname="jnt_dyn_pitch",
                    param=RevoluteJointParam(free_axis_index=4),
                    motion_actuated_dof=[4],
                    sensed=False,
                    sense_deriv=False,
                )
                body = CubicBody(
                    uname=surf.uname,
                    param=CubicBodyParam(
                        dim=2.0 * surf._half,
                        mass=np.float64(0.0),
                        r_c_rel_o_fBody=np.zeros(3, dtype=np.float64),
                        I_c_prnc_fBody=np.zeros(3, dtype=np.float64),
                        I_c_prdc_fBody=np.zeros(3, dtype=np.float64),
                    ),
                    sense=False,
                    sense_com=False,
                )
                xf_base.connect_B(WORLD_FRAME)
                xf_base.connect_F(f_jnt)
                jnt.connect_B(f_jnt)
                jnt.connect_F(body.runtime.frame)
                field.add_ground(
                    body,
                    transform=xf_base,
                    joint=jnt,
                    joint_motion=(0.0, 0.05, 1.5, 0.0),
                )
                field.update_kinematics(0.0)
            env.field = field
            return field
        case FieldType.CustomSurface:
            field = DynsysField(name="custom_surface")
            if ground_body is not None:
                field.add_ground(ground_body, transform=tf_ground, joint=ground_joint)
            src_field = resolved_field if resolved_field is not None else build_field(
                SphrRbtFieldOpt(field_type=field_type), ground_body=ground_body
            )
            for surf in src_field.surfaces:
                _add_surface_to_field(field, surf)
            env.field = field
            return field
        case FieldType.CustomDynamicSurface:
            field = DynsysField(name="custom_dynamic_surface")
            if ground_body is not None:
                field.add_ground(ground_body, transform=tf_ground, joint=ground_joint)
            src_field = resolved_field if resolved_field is not None else build_field(
                SphrRbtFieldOpt(field_type=field_type), ground_body=ground_body
            )
            surf = next(
                (s for s in src_field.surfaces if isinstance(s, AnalyticSurface)),
                None,
            )
            if surf is not None:
                f_mid = Frame(uname="f_custom_dyn_mid")
                jnt_z = PrismaticJoint(
                    uname="jnt_custom_dyn_z",
                    param=PrismaticJointParam(free_axis_index=2),
                    motion_actuated_dof=[2],
                    sensed=False,
                    sense_deriv=False,
                )
                jnt_pitch = RevoluteJoint(
                    uname="jnt_custom_dyn_pitch",
                    param=RevoluteJointParam(free_axis_index=4),
                    motion_actuated_dof=[4],
                    sensed=False,
                    sense_deriv=False,
                )
                body, _ = _make_grid_surface_body(surf, uname=surf.uname, connect_world=False)
                jnt_z.connect_B(WORLD_FRAME)
                jnt_z.connect_F(f_mid)
                jnt_pitch.connect_B(f_mid)
                jnt_pitch.connect_F(body.runtime.frame)
                field.add_ground(
                    body,
                    joint=jnt_z,
                    joint_motion=(0.0, 0.03, 1.8, 0.0),
                )
                field.add_ground(
                    None,
                    joint=jnt_pitch,
                    joint_motion=(0.0, 0.04, 1.2, 0.0),
                )
                field.update_kinematics(0.0)
            env.field = field
            return field
        case _:
            raise ValueError(f"Unknown FieldType: {field_type!r}")
