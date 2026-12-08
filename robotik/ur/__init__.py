"""Kleine UR-Bibliothek für den Makeathon: from ur import Robot"""
import sys
from pathlib import Path

# robotik/ in den Suchpfad, damit "import config" von überall klappt
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
# Umlaute/Pfeile auch in Windows-Konsolen und Pipes korrekt ausgeben
for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        _stream.reconfigure(encoding="utf-8", errors="replace")

from . import poses  # noqa: E402
from .robot import Robot, StopRequested  # noqa: E402
from .bridge import PolyScopeBridge  # noqa: E402
from .interpreter import InterpreterFehler, InterpreterRobot, verbinden  # noqa: E402

__all__ = ["Robot", "StopRequested", "PolyScopeBridge", "poses", "InterpreterRobot", "InterpreterFehler",
           "verbinden"]
