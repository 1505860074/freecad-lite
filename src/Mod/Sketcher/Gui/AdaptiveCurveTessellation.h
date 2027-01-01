// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileCopyrightText: 2026 FreeCAD contributors
// SPDX-FileNotice: Part of the FreeCAD project.

/******************************************************************************
 *                                                                            *
 *   FreeCAD is free software: you can redistribute it and/or modify          *
 *   it under the terms of the GNU Lesser General Public License as           *
 *   published by the Free Software Foundation, either version 2.1            *
 *   of the License, or (at your option) any later version.                   *
 *                                                                            *
 *   FreeCAD is distributed in the hope that it will be useful,               *
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of           *
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the             *
 *   GNU Lesser General Public License for more details.                      *
 *                                                                            *
 *   You should have received a copy of the GNU Lesser General Public        *
 *   License along with FreeCAD. If not, see https://www.gnu.org/licenses    *
 *                                                                            *
 ******************************************************************************/

#pragma once

#include <vector>

#include <Base/Tools2D.h>
#include <Base/Vector3D.h>

namespace Part
{
class Geometry;
class GeomCurve;
}  // namespace Part

namespace SketcherGui
{

/** @brief Parameters controlling the screen-space adaptive tessellation of curves.
 */
struct CurveTessellationOptions
{
    double screenErrorPixels = 0.5;
    int maxSegmentsPerCurve = 4096;
    int maxTotalVertices = 300000;
    int offscreenSegments = 16;
    int fallbackSegments = 50;

    static CurveTessellationOptions fromPreferences();
    void sanitize();
};

/** @brief Snapshot of the sketch plane to screen pixel mapping.
 *
 * The projection is approximated by an affine map which is valid for the standard
 * orthographic sketch view. Visibility tests use the viewport rectangle in sketch
 * coordinates.
 */
struct ScreenProjection
{
    Base::Vector2d origin;
    Base::Vector2d ex;
    Base::Vector2d ey;
    Base::BoundBox2d visibleBox;
    bool hasVisibleBox = false;
    bool valid = false;
    bool perspective = false;

    // Homography mapping sketch (x, y, 1) to screen pixels (u, v, w).
    double h00 = 1.0;
    double h01 = 0.0;
    double h02 = 0.0;
    double h10 = 0.0;
    double h11 = 1.0;
    double h12 = 0.0;
    double h20 = 0.0;
    double h21 = 0.0;

    void setFromQuad(
        const Base::Vector2d& p00,
        const Base::Vector2d& p10,
        const Base::Vector2d& p01,
        const Base::Vector2d& p11,
        bool isPerspective
    );
    Base::Vector2d project(const Base::Vector3d& point) const;
    double pixelScale() const;
};

bool projectionsDiffer(const ScreenProjection& lhs, const ScreenProjection& rhs);
bool isCurveVisible(const Part::Geometry& geometry, const ScreenProjection& projection);

struct CurveSamplingResult
{
    std::vector<Base::Vector3d> points;
    int segments = 0;
};

/** @brief Sample a curve with an adaptive number of segments.
 *
 * Lines are returned as their two endpoints. For curved geometry, the sampling
 * density is chosen so that the deviation from the true curve in screen space does
 * not exceed the configured screen error, subject to the segment cap. Points are
 * returned in sketch coordinates and closed full conics contain an exact duplicate
 * of the first point as the last point.
 */
CurveSamplingResult sampleCurve(
    const Part::Geometry& geometry,
    const ScreenProjection& projection,
    const CurveTessellationOptions& options,
    bool visible,
    int maxSegmentsOverride = -1
);

}  // namespace SketcherGui
