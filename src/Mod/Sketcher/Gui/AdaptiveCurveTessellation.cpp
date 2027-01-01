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

#include "AdaptiveCurveTessellation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include <App/Application.h>
#include <Base/BoundBox.h>
#include <Base/Parameter.h>
#include <Mod/Part/App/Geometry.h>


namespace SketcherGui
{

void ScreenProjection::setFromQuad(
    const Base::Vector2d& p00,
    const Base::Vector2d& p10,
    const Base::Vector2d& p01,
    const Base::Vector2d& p11,
    bool isPerspective
)
{
    perspective = isPerspective;
    origin = p00;
    ex = p10 - p00;
    ey = p01 - p00;

    const auto setAffine = [&]() {
        h00 = ex.x;
        h01 = ey.x;
        h02 = origin.x;
        h10 = ex.y;
        h11 = ey.y;
        h12 = origin.y;
        h20 = 0.0;
        h21 = 0.0;
    };

    if (!isPerspective) {
        setAffine();
        return;
    }

    const double x1 = p10.x;
    const double y1 = p10.y;
    const double x3 = p01.x;
    const double y3 = p01.y;
    const double x2 = p11.x;
    const double y2 = p11.y;

    const double dx1 = x1 - x2;
    const double dx2 = x3 - x2;
    const double dy1 = y1 - y2;
    const double dy2 = y3 - y2;
    const double dx3 = origin.x - x1 + x2 - x3;
    const double dy3 = origin.y - y1 + y2 - y3;

    const double determinant = dx1 * dy2 - dx2 * dy1;
    const double quadScale = std::max(
        {1.0,
         ex.Length(),
         ey.Length(),
         (p11 - p10).Length(),
         (p11 - p01).Length()}
    );
    if (std::abs(determinant) <= 1e-12 * quadScale * quadScale) {
        setAffine();
        return;
    }

    const double g = (dx3 * dy2 - dx2 * dy3) / determinant;
    const double h = (dx1 * dy3 - dx3 * dy1) / determinant;

    const double a = x1 * (1.0 + g) - origin.x;
    const double b = x3 * (1.0 + h) - origin.x;
    const double d = y1 * (1.0 + g) - origin.y;
    const double e = y3 * (1.0 + h) - origin.y;

    if (!std::isfinite(g) || !std::isfinite(h) || !std::isfinite(a) || !std::isfinite(b)
        || !std::isfinite(d) || !std::isfinite(e)
        || std::abs(g) + std::abs(h) > 1e6) {
        setAffine();
        return;
    }

    h00 = a;
    h01 = b;
    h02 = origin.x;
    h10 = d;
    h11 = e;
    h12 = origin.y;
    h20 = g;
    h21 = h;
}

Base::Vector2d ScreenProjection::project(const Base::Vector3d& point) const
{
    const double scale = h20 * point.x + h21 * point.y + 1.0;
    if (std::abs(scale) <= 1e-12) {
        return origin;
    }
    return {
        (h00 * point.x + h01 * point.y + h02) / scale,
        (h10 * point.x + h11 * point.y + h12) / scale
    };
}

double ScreenProjection::pixelScale() const
{
    return std::max(ex.Length(), ey.Length());
}

void CurveTessellationOptions::sanitize()
{
    screenErrorPixels = std::clamp(screenErrorPixels, 0.05, 5.0);
    maxSegmentsPerCurve = std::clamp(maxSegmentsPerCurve, 8, 65536);
    maxTotalVertices = std::clamp(maxTotalVertices, 1000, 10000000);
    offscreenSegments = std::clamp(offscreenSegments, 4, 256);
    fallbackSegments = std::clamp(fallbackSegments, 8, 1000);
}

CurveTessellationOptions CurveTessellationOptions::fromPreferences()
{
    CurveTessellationOptions options;
    ParameterGrp::handle hGrp = App::GetApplication().GetParameterGroupByPath(
        "User parameter:BaseApp/Preferences/Mod/Sketcher/General"
    );

    options.screenErrorPixels = hGrp->GetFloat(
        "CurveTessellationScreenError",
        options.screenErrorPixels
    );
    options.maxSegmentsPerCurve = hGrp->GetInt(
        "CurveTessellationMaxSegmentsPerCurve",
        options.maxSegmentsPerCurve
    );
    options.maxTotalVertices = hGrp->GetInt(
        "CurveTessellationMaxVertices",
        options.maxTotalVertices
    );
    options.sanitize();
    return options;
}

bool projectionsDiffer(const ScreenProjection& lhs, const ScreenProjection& rhs)
{
    if (lhs.valid != rhs.valid) {
        return true;
    }
    if (!lhs.valid && !rhs.valid) {
        return false;
    }

    const auto vectorDiffers = [](const Base::Vector2d& a, const Base::Vector2d& b, double tol) {
        return (a - b).Length() > tol;
    };

    if (vectorDiffers(lhs.origin, rhs.origin, 0.01)
        || vectorDiffers(lhs.ex, rhs.ex, 1e-4)
        || vectorDiffers(lhs.ey, rhs.ey, 1e-4)) {
        return true;
    }

    if (lhs.perspective != rhs.perspective || std::abs(lhs.h20 - rhs.h20) > 1e-8
        || std::abs(lhs.h21 - rhs.h21) > 1e-8) {
        return true;
    }

    if (lhs.hasVisibleBox != rhs.hasVisibleBox) {
        return true;
    }
    if (!lhs.hasVisibleBox) {
        return false;
    }

    const double scale = std::max(
        {1.0,
         lhs.visibleBox.Width(),
         lhs.visibleBox.Height(),
         rhs.visibleBox.Width(),
         rhs.visibleBox.Height()}
    );
    const double tolerance = 1e-5 * scale;
    return std::abs(lhs.visibleBox.MinX - rhs.visibleBox.MinX) > tolerance
        || std::abs(lhs.visibleBox.MaxX - rhs.visibleBox.MaxX) > tolerance
        || std::abs(lhs.visibleBox.MinY - rhs.visibleBox.MinY) > tolerance
        || std::abs(lhs.visibleBox.MaxY - rhs.visibleBox.MaxY) > tolerance;
}

bool isCurveVisible(const Part::Geometry& geometry, const ScreenProjection& projection)
{
    if (!projection.valid || !projection.hasVisibleBox) {
        return true;
    }

    const Base::BoundBox3d bounds = geometry.getBoundBox();
    if (!bounds.IsValid()) {
        return true;
    }

    const Base::Vector3d minimum = bounds.GetMinimum();
    const Base::Vector3d maximum = bounds.GetMaximum();
    const double scale = projection.pixelScale();
    const double margin = scale > 1e-12 ? 8.0 / scale : 0.0;

    return !(maximum.x < projection.visibleBox.MinX - margin
             || minimum.x > projection.visibleBox.MaxX + margin
             || maximum.y < projection.visibleBox.MinY - margin
             || minimum.y > projection.visibleBox.MaxY + margin);
}

namespace
{

double pointToSegmentDistance(
    const Base::Vector2d& point,
    const Base::Vector2d& start,
    const Base::Vector2d& end
)
{
    const Base::Vector2d direction = end - start;
    const double lengthSquared = direction.Sqr();
    if (lengthSquared <= 1e-24) {
        return (point - start).Length();
    }

    const double parameter = std::clamp((point - start) * direction / lengthSquared, 0.0, 1.0);
    const Base::Vector2d projected = start + direction * parameter;
    return (point - projected).Length();
}

void appendUniform(
    const Part::GeomCurve& curve,
    double first,
    double last,
    bool closedCurve,
    int segments,
    std::vector<Base::Vector3d>& points
)
{
    points.clear();
    segments = std::max(1, segments);
    points.reserve(static_cast<size_t>(segments) + 1);

    const double delta = last - first;
    if (closedCurve) {
        for (int i = 0; i < segments; ++i) {
            const double fraction = static_cast<double>(i) / static_cast<double>(segments);
            points.push_back(curve.value(first + delta * fraction));
        }
        const Base::Vector3d start = points.empty() ? curve.value(first) : points.front();
        points.push_back(start);
    }
    else {
        for (int i = 0; i <= segments; ++i) {
            const double u = (i == 0)
                ? first
                : (i == segments ? last
                                 : first + delta * static_cast<double>(i) / static_cast<double>(segments));
            points.push_back(curve.value(u));
        }
    }
}

void finalizeResult(
    const Part::GeomCurve& curve,
    bool closedCurve,
    CurveSamplingResult& result
)
{
    const double first = curve.getFirstParameter();
    const double last = curve.getLastParameter();
    if (result.points.empty()) {
        result.points.push_back(curve.value(first));
    }
    if (closedCurve) {
        if (result.points.size() > 1) {
            result.points.back() = result.points.front();
        }
    }
    else if (result.points.size() > 1) {
        result.points.front() = curve.value(first);
        result.points.back() = curve.value(last);
    }
    result.segments = result.points.size() > 1 ? static_cast<int>(result.points.size()) - 1 : 0;
}

int circleSegmentCount(
    double radiusPixels,
    double sweepRadians,
    double tolerancePixels,
    int minSegments,
    int maxSegments
)
{
    if (maxSegments <= 1) {
        return 1;
    }
    minSegments = std::clamp(minSegments, 1, maxSegments);
    if (!(radiusPixels > 0.0) || !(sweepRadians > 0.0) || !(tolerancePixels > 0.0)) {
        return minSegments;
    }

    const double ratio = std::clamp(1.0 - tolerancePixels / radiusPixels, -1.0, 1.0);
    const double maxAngle = 2.0 * std::acos(ratio);
    if (!(maxAngle > 1e-12) || !std::isfinite(maxAngle)) {
        return maxSegments;
    }

    const double raw = std::ceil(sweepRadians / maxAngle);
    if (!std::isfinite(raw)) {
        return maxSegments;
    }
    return std::clamp(
        static_cast<int>(std::min(raw, static_cast<double>(maxSegments))),
        minSegments,
        maxSegments
    );
}

std::vector<double> parameterBreaks(
    const Part::Geometry& geometry,
    const Part::GeomCurve& curve
)
{
    const double first = curve.getFirstParameter();
    const double last = curve.getLastParameter();
    std::vector<double> breaks;
    breaks.push_back(first);

    if (geometry.is<Part::GeomBSplineCurve>() && last > first) {
        const auto* bspline = static_cast<const Part::GeomBSplineCurve*>(&geometry);
        const double tolerance = 1e-12 * std::max(1.0, std::max(std::abs(first), std::abs(last)));
        for (double knot : bspline->getKnots()) {
            if (knot > first + tolerance && knot < last - tolerance) {
                breaks.push_back(knot);
            }
        }
    }

    breaks.push_back(last);
    if (last > first && breaks.size() > 2) {
        std::sort(breaks.begin() + 1, breaks.end() - 1);
    }

    std::vector<double> unique;
    unique.reserve(breaks.size());
    for (double value : breaks) {
        if (unique.empty()
            || std::abs(value - unique.back())
                > 1e-12 * std::max({1.0, std::abs(value), std::abs(unique.back())})) {
            unique.push_back(value);
        }
    }
    if (unique.size() < 2) {
        unique = {first, last};
    }
    return unique;
}

class AdaptivePieceSampler
{
public:
    AdaptivePieceSampler(
        const Part::GeomCurve& curve,
        const ScreenProjection& projection,
        double tolerancePixels,
        int maxSegments,
        std::vector<Base::Vector3d>& points
    )
        : curve(curve)
        , projection(projection)
        , tolerancePixels(tolerancePixels)
        , maxSegments(maxSegments)
        , points(points)
    {}

    bool budgetExceeded() const
    {
        return exceeded;
    }

    void appendInterval(
        double u0,
        const Base::Vector3d& p0,
        double u1,
        const Base::Vector3d& p1,
        int depth
    )
    {
        if (exceeded) {
            return;
        }
        if (emitted >= maxSegments) {
            exceeded = true;
            return;
        }

        const double span = u1 - u0;
        const double scale = std::max({1.0, std::abs(u0), std::abs(u1)});
        if (depth >= maxDepth || std::abs(span) <= 1e-12 * scale) {
            points.push_back(p1);
            ++emitted;
            return;
        }

        const Base::Vector2d s0 = projection.project(p0);
        const Base::Vector2d s1 = projection.project(p1);
        const double um = u0 + span * 0.5;
        const Base::Vector3d pm = curve.value(um);
        double deviation = pointToSegmentDistance(projection.project(pm), s0, s1);

        if (deviation <= tolerancePixels) {
            const Base::Vector3d pq1 = curve.value(u0 + span * 0.25);
            const Base::Vector3d pq3 = curve.value(u0 + span * 0.75);
            deviation = std::max(
                {deviation,
                 pointToSegmentDistance(projection.project(pq1), s0, s1),
                 pointToSegmentDistance(projection.project(pq3), s0, s1)}
            );
        }

        if (deviation <= tolerancePixels) {
            points.push_back(p1);
            ++emitted;
            return;
        }

        appendInterval(u0, p0, um, pm, depth + 1);
        if (exceeded) {
            return;
        }
        appendInterval(um, pm, u1, p1, depth + 1);
    }

private:
    static constexpr int maxDepth = 24;

    const Part::GeomCurve& curve;
    const ScreenProjection& projection;
    double tolerancePixels;
    int maxSegments;
    std::vector<Base::Vector3d>& points;
    int emitted = 0;
    bool exceeded = false;
};

CurveSamplingResult sampleGeneric(
    const Part::Geometry& geometry,
    const Part::GeomCurve& curve,
    const ScreenProjection& projection,
    const CurveTessellationOptions& options,
    bool visible,
    int limit,
    bool closedCurve
)
{
    CurveSamplingResult result;
    const double first = curve.getFirstParameter();
    const double last = curve.getLastParameter();
    const int minClosed = std::min(8, limit);
    const int minOpen = 1;
    const std::vector<double> breaks = parameterBreaks(geometry, curve);
    const size_t spanCount = breaks.size() > 1 ? breaks.size() - 1 : 1;

    if (!visible) {
        const int minSegments = closedCurve ? minClosed : minOpen;
        const int n = std::clamp(options.offscreenSegments, minSegments, limit);
        appendUniform(curve, first, last, closedCurve, n, result.points);
        finalizeResult(curve, closedCurve, result);
        return result;
    }

    if (!projection.valid || limit <= 1) {
        const long long fallbackSegments
            = static_cast<long long>(options.fallbackSegments)
            * static_cast<long long>(std::min<size_t>(spanCount, 64));
        const int minSegments = closedCurve ? minClosed : minOpen;
        const int n = static_cast<int>(
            std::clamp<long long>(fallbackSegments, minSegments, limit)
        );
        appendUniform(curve, first, last, closedCurve, n, result.points);
        finalizeResult(curve, closedCurve, result);
        return result;
    }

    result.points.reserve(64);
    result.points.push_back(curve.value(first));

    AdaptivePieceSampler sampler(
        curve,
        projection,
        options.screenErrorPixels,
        limit,
        result.points
    );

    for (size_t i = 0; i + 1 < breaks.size(); ++i) {
        const double u0 = breaks[i];
        const double u1 = breaks[i + 1];
        const double scale = std::max({1.0, std::abs(u0), std::abs(u1)});
        if (std::abs(u1 - u0) <= 1e-12 * scale) {
            continue;
        }

        const Base::Vector3d p0 = result.points.back();
        const Base::Vector3d p1 = curve.value(u1);
        sampler.appendInterval(u0, p0, u1, p1, 0);
        if (sampler.budgetExceeded()) {
            break;
        }
    }

    if (sampler.budgetExceeded() || result.points.size() < 2) {
        appendUniform(curve, first, last, closedCurve, limit, result.points);
        finalizeResult(curve, closedCurve, result);
        return result;
    }

    if (closedCurve) {
        const int minSegments = minClosed;
        const int segments = static_cast<int>(result.points.size()) - 1;
        if (segments < minSegments) {
            appendUniform(curve, first, last, true, minSegments, result.points);
        }
    }

    finalizeResult(curve, closedCurve, result);
    return result;
}

}  // namespace

CurveSamplingResult sampleCurve(
    const Part::Geometry& geometry,
    const ScreenProjection& projection,
    const CurveTessellationOptions& options,
    bool visible,
    int maxSegmentsOverride
)
{
    CurveTessellationOptions effectiveOptions = options;
    effectiveOptions.sanitize();

    int limit = effectiveOptions.maxSegmentsPerCurve;
    if (maxSegmentsOverride > 0) {
        limit = std::min(limit, maxSegmentsOverride);
    }
    limit = std::max(1, limit);

    CurveSamplingResult result;

    if (geometry.is<Part::GeomLineSegment>()) {
        const auto* line = static_cast<const Part::GeomLineSegment*>(&geometry);
        result.points.push_back(line->getStartPoint());
        result.points.push_back(line->getEndPoint());
        result.segments = 1;
        return result;
    }

    const auto* curve = dynamic_cast<const Part::GeomCurve*>(&geometry);
    if (!curve) {
        return result;
    }

    const Base::Type typeId = geometry.getTypeId();
    if (!typeId.isDerivedFrom(Part::GeomBoundedCurve::getClassTypeId())
        && !typeId.isDerivedFrom(Part::GeomConic::getClassTypeId())) {
        return result;
    }

    if (geometry.is<Part::GeomCircle>() && !projection.perspective) {
        const auto* circle = static_cast<const Part::GeomCircle*>(&geometry);
        const double first = circle->getFirstParameter();
        const double last = circle->getLastParameter();
        double sweep = std::abs(last - first);
        if (sweep < 1e-12) {
            sweep = 2.0 * std::numbers::pi;
        }

        const int minSegments = std::min(8, limit);
        int segments = minSegments;
        if (!visible) {
            segments = std::clamp(effectiveOptions.offscreenSegments, minSegments, limit);
        }
        else if (!projection.valid) {
            segments = std::clamp(effectiveOptions.fallbackSegments, minSegments, limit);
        }
        else {
            const double radiusPixels
                = std::abs(circle->getRadius()) * projection.pixelScale();
            segments = circleSegmentCount(
                radiusPixels,
                sweep,
                effectiveOptions.screenErrorPixels,
                minSegments,
                limit
            );
        }

        appendUniform(*circle, first, last, true, segments, result.points);
        finalizeResult(*circle, true, result);
        return result;
    }

    if (geometry.is<Part::GeomArcOfCircle>() && !projection.perspective) {
        const auto* arc = static_cast<const Part::GeomArcOfCircle*>(&geometry);
        const double first = arc->getFirstParameter();
        const double last = arc->getLastParameter();
        const double sweep = std::abs(last - first);

        const int minSegments = std::min(2, limit);
        int segments = minSegments;
        if (!visible) {
            segments = std::clamp(effectiveOptions.offscreenSegments, minSegments, limit);
        }
        else if (!projection.valid) {
            segments = std::clamp(effectiveOptions.fallbackSegments, minSegments, limit);
        }
        else {
            const double radiusPixels = std::abs(arc->getRadius()) * projection.pixelScale();
            segments = circleSegmentCount(
                radiusPixels,
                sweep,
                effectiveOptions.screenErrorPixels,
                minSegments,
                limit
            );
        }

        appendUniform(*arc, first, last, false, segments, result.points);
        finalizeResult(*arc, false, result);
        return result;
    }

    const bool closedCurve = geometry.is<Part::GeomCircle>() || geometry.is<Part::GeomEllipse>();
    return sampleGeneric(
        geometry,
        *curve,
        projection,
        effectiveOptions,
        visible,
        limit,
        closedCurve
    );
}

}  // namespace SketcherGui
