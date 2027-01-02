// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Base/Vector3d.h>
#include <Mod/Sketcher/SketcherGlobal.h>

namespace Part
{
class Geometry;
}

namespace Sketcher
{

class SketchObject;

struct SmoothEnvelopeResult
{
    bool ok = false;
    std::string error;

    /// New exact geometry to add to the sketch: lines and circular arcs (or one
    /// full circle). Guide edges already in the sketch are not duplicated.
    std::vector<std::unique_ptr<Part::Geometry>> generated;

    /// Closed preview contour in sketch coordinates (the last point is not
    /// repeated). It contains the unchanged guide curves and the generated
    /// curves.
    std::vector<Base::Vector3d> preview;
};

/**
 * Build a smooth single outer contour around the selected closed loops.
 *
 * Selected closed loops (automatically expanding to the whole loop when one
 * edge is selected) are holes. Selected open chains are guide edges kept as
 * part of the contour. All other non-construction geometry is treated as an
 * obstacle and must stay outside the contour. Construction geometry is
 * ignored.
 *
 * @param distance   Minimum clearance from holes and obstacles in mm.
 * @param smoothing  Smoothing radius used to round valleys and corners in mm.
 */
SketcherExport SmoothEnvelopeResult computeSmoothEnvelope(
    const SketchObject& sketch,
    const std::vector<int>& selectedGeoIds,
    double distance,
    double smoothing
);

}  // namespace Sketcher
