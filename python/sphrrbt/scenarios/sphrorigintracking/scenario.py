import numpy as np
from beartype import beartype

from dynsysutils.controller.by_objective.tracker import TrackingReference, TrackingReferenceType
from dynsysutils.scenario.predefined.ctrl.tracking import TrackingScenario
from sciutils.trajectory import Trajectory


@beartype
class SphrOriginTrackingScenario(TrackingScenario):
    def _sjnt_cart(self):
        if self.plant is None:
            raise RuntimeError("SphrOriginTrackingScenario: plant is not set on scenario")
        return self.plant.mdl.mechanism.joint_dict["sjnt_cart"]

    def build_tracking_reference(
        self,
        traj: Trajectory,
        map_to_y: bool = True,
        map_to_x: bool = True,
        map_to_xdot: bool = True,
    ) -> TrackingReference:
        sjnt_cart = self._sjnt_cart()
        tr = TrackingReference(trj_ref_pack=[traj])
        idx_3 = np.array([0, 1, 2], dtype=np.int64)
        is_tgt = np.array([True, True, False], dtype=bool)
        idx_pos = sjnt_cart.conf.q_p_state__coor[:3]
        idx_vel = sjnt_cart.conf.q_v_state__coor[:3]

        tr.add_idx_ref_to_p_ref_traj(TrackingReferenceType.Trajectory, 0, idx_3, is_target=is_tgt)
        tr.add_idx_ref_to_v_ref_trj(TrackingReferenceType.Trajectory, 0, idx_3, is_target=is_tgt)
        tr.add_idx_ref_to_a_ref_traj(TrackingReferenceType.Trajectory, 0, idx_3, is_target=is_tgt)

        if map_to_y:
            tr.add_idx_ref_to_y(TrackingReferenceType.Trajectory, 0, idx_3, idx_pos, deriv_order=0, is_target=is_tgt)
            tr.add_idx_ref_to_y(TrackingReferenceType.Trajectory, 0, idx_3, idx_vel, deriv_order=1, is_target=is_tgt)
        if map_to_x:
            tr.add_idx_ref_to_x(TrackingReferenceType.Trajectory, 0, idx_3, idx_pos, deriv_order=0, is_target=is_tgt)
            tr.add_idx_ref_to_x(TrackingReferenceType.Trajectory, 0, idx_3, idx_vel, deriv_order=1, is_target=is_tgt)
        if map_to_xdot:
            tr.add_idx_ref_to_xdot(TrackingReferenceType.Trajectory, 0, idx_3, idx_pos, deriv_order=1, is_target=is_tgt)
            tr.add_idx_ref_to_xdot(TrackingReferenceType.Trajectory, 0, idx_3, idx_vel, deriv_order=2, is_target=is_tgt)
        return tr
