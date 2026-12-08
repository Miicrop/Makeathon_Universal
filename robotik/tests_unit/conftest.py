"""pytest: robotik/ und vision/ in den Suchpfad, damit "import config", "ur", "bin_picking", "erkennen" klappen."""
import sys
from pathlib import Path

ROBOTIK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROBOTIK.parent / "vision"))
sys.path.insert(0, str(ROBOTIK))
