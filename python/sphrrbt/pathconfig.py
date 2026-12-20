from pathlib import Path

SPHRRBT_ROOT: Path = Path(__file__).parent
PLANT_ROOT: Path = SPHRRBT_ROOT.parent.parent

DATA_DIR: Path = PLANT_ROOT / "data"
DOC_DIR: Path = PLANT_ROOT / "doc"
CHECKPOINT_DIR: Path = PLANT_ROOT / "checkpoint"
LOG_DIR: Path = PLANT_ROOT / "logs"
REF_CHECKPOINT_DIR: Path = DATA_DIR / "ref-checkpoint"
VERSION_CHECKPOINT_DIR: Path = DATA_DIR / "version-checkpoint"
ENG_DATA_DIR: Path = DATA_DIR / "eng"
ENG_ISAAC_DIR: Path = PLANT_ROOT / "engine" / "isaac-sim"
ENG_SIMSCAPE_DIR: Path = PLANT_ROOT / "engine" / "simscape"
VIS_DIR: Path = LOG_DIR / "vis"
