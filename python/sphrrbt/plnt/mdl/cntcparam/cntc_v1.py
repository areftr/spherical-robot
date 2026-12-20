import numpy as np

from dynsysutils.physmdl.mechanical.mechanism.utility.spatialcontact.cntcforce import load_mu_eff_db


def cntc_v1() -> dict:
    x_db, y_db = load_mu_eff_db()
    return {
        "normal": {
            "k": np.float64(5e4),
            "b": np.float64(1e4),
            "w": np.float64(1e-4),
        },
        "frictional": {
            "mu_static": np.float64(0.5),
            "mu_dynamic": np.float64(0.3),
            "v_crit": np.float64(1e-3),
        },
        "mu_eff_db": {
            "x": np.asarray(x_db, dtype=np.float64),
            "y": np.asarray(y_db, dtype=np.float64),
        },
    }
