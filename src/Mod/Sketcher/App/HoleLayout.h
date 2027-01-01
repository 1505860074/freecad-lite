// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#pragma once

#include <array>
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

/// Shape used for all holes of one generation run.
enum class HolePattern
{
    Circle,
    RoundedTriangle,
    Slot,
    RoundedRectangle,
    RegularHexagon,
    Ellipse
};

struct HoleLayoutParams
{
    HolePattern pattern = HolePattern::Circle;

    /// Shortest allowed longest-direction outer size of a generated hole (mm).
    double minSize = 5.0;
    /// Largest allowed longest-direction outer size of a generated hole (mm).
    double maxSpan = 15.0;
    /// Minimum clearance to the region boundary and all existing geometry (mm).
    double borderDistance = 2.0;
    /// Minimum clearance between generated holes (mm).
    double minSpacing = 3.0;
    /// Corner radius range for patterns with rounded corners (mm).
    double cornerRadiusMin = 0.5;
    double cornerRadiusMax = 1.5;
};

/// A closed planar region bounded by an outer loop and optional inner holes.
/// Coordinates are in sketch coordinates. Outer and hole loops are stored
/// counter-clockwise and do not repeat the first point at the end.
struct HoleLayoutRegion
{
    std::vector<Base::Vector3d> outer;
    std::vector<std::vector<Base::Vector3d>> holes;
};

/// Description of one generated hole.
struct HoleLayoutHole
{
    HolePattern pattern = HolePattern::Circle;
    Base::Vector3d center;
    /// Longest-direction outer size (mm).
    double span = 0.0;
    /// Minor size for ellipse/rounded rectangle (mm). For slot this is width.
    double minorSpan = 0.0;
    /// Actual corner radius used (0 for circle/ellipse).
    double cornerRadius = 0.0;
    /// Rotation of the shape's local major axis in radians.
    double angle = 0.0;
    /// Closed sampled outline without repeating the first point.
    std::vector<Base::Vector3d> outline;
};

struct HoleLayoutRegionResult
{
    bool skipped = false;
    int holeCount = 0;
    int skippedPockets = 0;
    std::string message;
    std::vector<HoleLayoutHole> holes;
};

struct HoleLayoutResult
{
    bool ok = false;
    std::string error;
    std::vector<HoleLayoutRegionResult> regions;
    /// New native sketch geometry for all non-skipped regions. No constraints
    /// are created.
    std::vector<std::unique_ptr<Part::Geometry>> generated;
    /// Closed outlines (one per hole, first point not repeated) for previews.
    std::vector<std::vector<Base::Vector3d>> preview;
    int holeCount = 0;
    int skippedRegionCount = 0;
    int skippedPocketCount = 0;
    std::string summary;
};

/// Extract all closed planar faces from the sketch. Closed loops are formed by
/// closed curves and connected chains of ordinary curves. Nested loops become
/// holes of their enclosing face. Construction geometry and points are ignored.
SketcherExport std::vector<HoleLayoutRegion> extractHoleLayoutRegions(const SketchObject& sketch);

/// Return the index of the region containing point, or -1 if none contains it.
SketcherExport int findHoleLayoutRegionAtPoint(
    const std::vector<HoleLayoutRegion>& regions,
    const Base::Vector3d& point
);

/// Triangulate a region (outer minus holes) for translucent UI highlighting.
/// Returned triangles are in sketch coordinates. An empty result means the
/// polygon could not be triangulated; callers may fall back to outlines.
SketcherExport std::vector<std::array<Base::Vector3d, 3>> triangulateHoleLayoutRegion(
    const HoleLayoutRegion& region
);

/// Heuristically place adaptive lightening holes in the selected regions.
/// Existing geometry (all non-construction curves, including the region
/// boundaries and open lines) acts as an obstacle with borderDistance clearance.
SketcherExport HoleLayoutResult computeHoleLayout(
    const SketchObject& sketch,
    const std::vector<int>& selectedRegionIndices,
    const HoleLayoutParams& params
);

}  // namespace Sketcher
