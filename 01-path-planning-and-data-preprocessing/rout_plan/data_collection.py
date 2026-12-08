"""Paste this script into a Grasshopper Python 3 Script component."""

import json
from pathlib import Path

import Rhino


def xy(point, elevation, tolerance):
    if abs(point.Z - elevation) > tolerance:
        raise ValueError("Use a single horizontal XY floor.")
    return [float(point.X), float(point.Y)]


def polygon(curve, elevation, tolerance):
    ok, polyline = curve.TryGetPolyline()
    if not ok or not curve.IsClosed:
        raise ValueError("Boundary and holes must be closed polylines.")
    return [xy(point, elevation, tolerance) for point in polyline][:-1]


def segments(curves, elevation, tolerance):
    result = []
    for curve in curves or []:
        if not curve.IsLinear(tolerance) or curve.GetLength() <= tolerance:
            raise ValueError("Walls and exits must be individual straight segments.")
        result.append([
            xy(curve.PointAtStart, elevation, tolerance),
            xy(curve.PointAtEnd, elevation, tolerance),
        ])
    return result


message = "Set Write to True to export."
if Write:
    doc = Rhino.RhinoDoc.ActiveDoc
    scale = Rhino.RhinoMath.UnitScale(doc.ModelUnitSystem, Rhino.UnitSystem.Meters)
    elevation = Boundary.PointAtStart.Z
    tolerance = doc.ModelAbsoluteTolerance
    data = {
        "boundary": polygon(Boundary, elevation, tolerance),
        "holes": [polygon(curve, elevation, tolerance) for curve in Holes or []],
        "walls": segments(Walls, elevation, tolerance),
        "exits": segments(Exits, elevation, tolerance),
        "starts": [xy(point, elevation, tolerance) for point in Starts or []],
        "meters_per_unit": scale,
    }
    destination = Path(FilePath)
    if not destination.is_absolute() or destination.suffix.lower() != ".json":
        raise ValueError("FilePath must be an absolute path ending in .json.")
    destination.write_text(json.dumps(data, indent=2, allow_nan=False), encoding="utf-8")
    message = str(destination)
