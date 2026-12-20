import numpy as np
from dynsysutils.physmdl.mechanical.model import MechanicalModel


class PureRollingMechanicalModel(MechanicalModel):
    """Exact d'Alembert pure-rolling 5-DOF model (Article 1 Eqs. (11) and (15)).

    Applies the full constraint Jacobian transpose -A_c^T * F_cntc (including the
    contact-point reaction moment r_{c/o} x F_cntc on sjnt_sphr), rather than a
    purely translational servo-constraint on sjnt_cart. Consequently:
      1. The reduced 5-DOF inertia matrix is the exact symmetric positive-definite
         M_m(q) = S^T M_dyn(q) S of Article 1 Eq. (15).
      2. Ideal pure rolling performs zero virtual work (exact energy conservation).
      3. Ground reaction forces match physical spatial contact (SmoothStickSlip).
      4. Jacobi's complementary minor identity det(B_p) = R^2 det(A_int)/det(M_m)
         holds identically to machine precision.
    """

    def _create_equations(self) -> None:
        super()._create_equations()
        eqs = self.runtime.equations
        eq_aug = eqs.motcal_aug
        uncon = self.q_v_motcal_uncon__coor
        for con in self.mechanism.constraint_list:
            lam = con.q_v_motcal__coor
            eq_aug.M[np.ix_(uncon, lam)] = (
                eq_aug.M[np.ix_(uncon, lam)] - eq_aug.M[np.ix_(lam, uncon)].T
            )
        if self._nv_motcal_con() > 0:
            lam_all = np.concatenate([c.q_v_motcal__coor for c in self.mechanism.constraint_list])
            sec_con = np.concatenate([self.q_v_motcal_con__coor, lam_all])
            _cblk, eq_uncon = eq_aug._schur_reduce(sec1=sec_con, sec2=uncon, eq2=None)
            eqs.motcal_aug_uncon = eq_uncon
            eqs.motcal_aug_con = eq_aug.row_section(lam_all, None)
            eqs.con = eqs.motcal_aug_con
