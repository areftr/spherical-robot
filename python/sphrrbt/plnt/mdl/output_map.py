from dynsysutils.physmdl.iomap import SensorOutputMapEntry
from dynsysutils.physmdl.mechanical.basic.configure import u_pack_joints
from dynsysutils.physmdl.mechanical.mechanism.joint import (
    CartesianJoint,
    GimbalJoint,
    PrismaticJoint,
    RevoluteJoint,
    SphericalJoint,
)
from dynsysutils.physmdl.mechanical.model import MechanicalModel


def default_sensor_output_map(mdl: MechanicalModel) -> list[SensorOutputMapEntry]:
    entries: list[SensorOutputMapEntry] = []
    y_i = 0
    joints = u_pack_joints(mdl.mechanism)
    packed = []
    for jnt in joints:
        if isinstance(jnt, (RevoluteJoint, GimbalJoint)):
            q_sigs = ("theta",)
            qd_sigs = ("omega",)
        elif isinstance(jnt, PrismaticJoint):
            q_sigs = ("pos",)
            qd_sigs = ("vel",)
        elif isinstance(jnt, CartesianJoint):
            q_sigs = ("pos", "pos", "pos")
            qd_sigs = ("vel", "vel", "vel")
        elif isinstance(jnt, SphericalJoint):
            q_sigs = ("quat", "quat", "quat", "quat")
            qd_sigs = ("omega", "omega", "omega")
        else:
            continue
        packed.append((jnt, q_sigs, qd_sigs, jnt.conf.np_motcal, jnt.conf.nv_motcal))
    for jnt, q_sigs, _qd_sigs, nq, _nv in packed:
        msk_m = jnt._nv_motion_mask()
        for k in range(nq):
            if msk_m.size == nq and bool(msk_m[k]):
                continue
            axis = k if nq > 1 else None
            entries.append(
                SensorOutputMapEntry(
                    y_index=y_i,
                    component=jnt.uname,
                    signal=q_sigs[k],
                    axis=axis,
                )
            )
            y_i += 1
    for jnt, _q_sigs, qd_sigs, _nq, nv in packed:
        msk_m = jnt._nv_motion_mask()
        for k in range(nv):
            if msk_m.size == nv and bool(msk_m[k]):
                continue
            axis = k if nv > 1 else None
            entries.append(
                SensorOutputMapEntry(
                    y_index=y_i,
                    component=jnt.uname,
                    signal=qd_sigs[k],
                    axis=axis,
                )
            )
            y_i += 1
    return entries
