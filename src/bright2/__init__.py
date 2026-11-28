"""Location of the source workspace or the flat bundle shipped to the robot container."""
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent
ROOT = PACKAGE_DIR.parent
if ROOT.name == "src":
    ROOT = ROOT.parent
