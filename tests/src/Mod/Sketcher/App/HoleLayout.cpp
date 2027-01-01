// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

#include <FCConfig.h>

#include <Mod/Part/App/Geometry.h>
#include <Mod/Sketcher/App/HoleLayout.h>
#include <Mod/Sketcher/App/SketchObject.h>

#include "SketcherTestHelpers.h"

using namespace SketcherTestHelpers;
using namespace Sketcher;

namespace
{

struct P2
{
    double x = 0.0;
    double y = 0.0;
};

double vdist(const P2& a, const P2& b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

double pointSegmentDistance(const P2& p, const P2& a, const P2& b)
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double l2 = dx * dx + dy * dy;
    double t = 0.0;
    if (l2 > 1e-24) {
        t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.0, 1.0);
    }
    return vdist(p, {a.x + dx * t, a.y + dy * t});
}

double segmentSegmentDistance(const P2& a, const P2& b, const P2& c, const P2& d)
{
    // Small helper adequate for the axis-aligned / separated test geometries.
    const auto orient = [](const P2& p, const P2& q, const P2& r) {
        return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
    };
    const double o1 = orient(a, b, c);
    const double o2 = orient(a, b, d);
    const double o3 = orient(c, d, a);
    const double o4 = orient(c, d, b);
    if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0))
        && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) {
        return 0.0;
    }
    return std::min(
        std::min(pointSegmentDistance(a, c, d), pointSegmentDistance(b, c, d)),
        std::min(pointSegmentDistance(c, a, b), pointSegmentDistance(d, a, b))
    );
}

bool pointInPolygon(const P2& p, const std::vector<Base::Vector3d>& poly)
{
    bool inside = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const P2 a {poly[j].x, poly[j].y};
        const P2 b {poly[i].x, poly[i].y};
        if (((a.y > p.y) != (b.y > p.y))
            && (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)) {
            inside = !inside;
        }
    }
    return inside;
}

int addCircle(SketchObject& sketch, double cx, double cy, double radius)
{
    Part::GeomCircle circle;
    circle.setCenter(Base::Vector3d(cx, cy, 0.0));
    circle.setRadius(radius);
    return sketch.addGeometry(&circle);
}

int addLine(SketchObject& sketch, double x0, double y0, double x1, double y1)
{
    Part::GeomLineSegment line;
    line.setPoints(Base::Vector3d(x0, y0, 0.0), Base::Vector3d(x1, y1, 0.0));
    return sketch.addGeometry(&line);
}

int addArc(SketchObject& sketch, double cx, double cy, double radius, double a0, double a1)
{
    Part::GeomArcOfCircle arc;
    arc.setCenter(Base::Vector3d(cx, cy, 0.0));
    arc.setRadius(radius);
    arc.setRange(a0, a1, true);
    return sketch.addGeometry(&arc);
}

void addRectangle(SketchObject& sketch, double x0, double y0, double x1, double y1)
{
    addLine(sketch, x0, y0, x1, y0);
    addLine(sketch, x1, y0, x1, y1);
    addLine(sketch, x1, y1, x0, y1);
    addLine(sketch, x0, y1, x0, y0);
}

std::vector<P2> toP2(const std::vector<Base::Vector3d>& pts)
{
    std::vector<P2> out;
    out.reserve(pts.size());
    for (const auto& p : pts) {
        out.push_back({p.x, p.y});
    }
    return out;
}

double polygonPerimeterDistanceMinimum(
    const std::vector<Base::Vector3d>& a,
    const std::vector<Base::Vector3d>& b
)
{
    const auto pa = toP2(a);
    const auto pb = toP2(b);
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < pa.size(); ++i) {
        const P2 a0 = pa[i];
        const P2 a1 = pa[(i + 1) % pa.size()];
        for (std::size_t j = 0; j < pb.size(); ++j) {
            const P2 b0 = pb[j];
            const P2 b1 = pb[(j + 1) % pb.size()];
            best = std::min(best, segmentSegmentDistance(a0, a1, b0, b1));
        }
    }
    return best;
}

double distanceToRectangleBoundary(const P2& p, double x0, double y0, double x1, double y1)
{
    const double left = std::abs(p.x - x0);
    const double right = std::abs(x1 - p.x);
    const double bottom = std::abs(p.y - y0);
    const double top = std::abs(y1 - p.y);
    return std::min({left, right, bottom, top});
}

HoleLayoutParams circleParams()
{
    HoleLayoutParams params;
    params.pattern = HolePattern::Circle;
    params.minSize = 6.0;
    params.maxSpan = 14.0;
    params.borderDistance = 2.0;
    params.minSpacing = 3.0;
    params.cornerRadiusMin = 0.3;
    params.cornerRadiusMax = 1.2;
    return params;
}

}  // namespace

TEST_F(SketchObjectTest, holeLayoutExtractRegionsAndHitTest)
{
    addRectangle(*getObject(), -50.0, -30.0, 50.0, 30.0);
    addCircle(*getObject(), 0.0, 0.0, 10.0);

    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 1U);
    EXPECT_EQ(regions[0].outer.size(), 4U);
    ASSERT_EQ(regions[0].holes.size(), 1U);
    EXPECT_GT(regions[0].holes[0].size(), 8U);

    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(30.0, 0.0, 0.0)),
        0
    );
    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(0.0, 0.0, 0.0)),
        -1
    );
    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(80.0, 0.0, 0.0)),
        -1
    );
}

TEST_F(SketchObjectTest, holeLayoutNestedIslandRegions)
{
    addRectangle(*getObject(), -50.0, -30.0, 50.0, 30.0);
    addCircle(*getObject(), 0.0, 0.0, 20.0);
    addCircle(*getObject(), 0.0, 0.0, 5.0);

    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 2U);
    // Larger region first: outer rectangle minus the middle circle.
    ASSERT_EQ(regions[0].holes.size(), 1U);
    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(35.0, 0.0, 0.0)),
        0
    );
    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(12.0, 0.0, 0.0)),
        -1
    );
    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(0.0, 0.0, 0.0)),
        1
    );
}

TEST_F(SketchObjectTest, holeLayoutExtractsLoopFromArcAndLine)
{
    // A D-shaped closed loop made of one open arc and one line segment, as
    // produced when an outer contour is assembled from several open curves.
    addArc(*getObject(), 0.0, 0.0, 20.0, 0.0, std::numbers::pi);
    addLine(*getObject(), -20.0, 0.0, 20.0, 0.0);

    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 1U);
    EXPECT_GT(regions[0].outer.size(), 8U);
    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(0.0, 10.0, 0.0)),
        0
    );
    EXPECT_EQ(
        findHoleLayoutRegionAtPoint(regions, Base::Vector3d(0.0, -5.0, 0.0)),
        -1
    );

    HoleLayoutParams params = circleParams();
    params.minSize = 5.0;
    params.maxSpan = 12.0;
    params.borderDistance = 1.5;
    params.minSpacing = 2.0;
    const auto result = computeHoleLayout(*getObject(), {0}, params);
    ASSERT_TRUE(result.ok) << result.error;
    EXPECT_GT(result.holeCount, 0);
    EXPECT_EQ(result.skippedRegionCount, 0);
    EXPECT_EQ(getObject()->Constraints.getSize(), 0U);
}

TEST_F(SketchObjectTest, holeLayoutTriangulatesRegionWithHole)
{
    addRectangle(*getObject(), -50.0, -30.0, 50.0, 30.0);
    addCircle(*getObject(), 0.0, 0.0, 10.0);
    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 1U);
    const auto triangles = triangulateHoleLayoutRegion(regions[0]);
    ASSERT_FALSE(triangles.empty());

    double triangleArea = 0.0;
    for (const auto& tri : triangles) {
        const P2 a {tri[0].x, tri[0].y};
        const P2 b {tri[1].x, tri[1].y};
        const P2 c {tri[2].x, tri[2].y};
        triangleArea += 0.5 * std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
        const P2 centroid {(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0};
        EXPECT_TRUE(pointInPolygon(centroid, regions[0].outer));
        EXPECT_FALSE(pointInPolygon(centroid, regions[0].holes[0]));
    }
    const double expectedArea = 100.0 * 60.0 - std::numbers::pi * 10.0 * 10.0;
    EXPECT_NEAR(triangleArea, expectedArea, expectedArea * 0.01);
}

TEST_F(SketchObjectTest, holeLayoutCirclePatternRespectsConstraints)
{
    addRectangle(*getObject(), 0.0, 0.0, 90.0, 55.0);
    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 1U);
    const auto params = circleParams();
    const auto result = computeHoleLayout(*getObject(), {0}, params);
    ASSERT_TRUE(result.ok) << result.error;
    ASSERT_EQ(result.regions.size(), 1U);
    EXPECT_FALSE(result.regions[0].skipped) << result.regions[0].message;
    EXPECT_GT(result.holeCount, 3);
    EXPECT_EQ(result.holeCount, static_cast<int>(result.preview.size()));
    EXPECT_EQ(result.holeCount, static_cast<int>(result.regions[0].holes.size()));
    EXPECT_EQ(result.generated.size(), static_cast<std::size_t>(result.holeCount));
    EXPECT_EQ(result.skippedRegionCount, 0);
    EXPECT_EQ(getObject()->getInternalGeometry().size(), 4U);
    EXPECT_EQ(getObject()->Constraints.getSize(), 0U);

    const auto& holes = result.regions[0].holes;
    for (std::size_t i = 0; i < holes.size(); ++i) {
        const auto& hole = holes[i];
        EXPECT_EQ(hole.pattern, HolePattern::Circle);
        EXPECT_GE(hole.span, params.minSize - 1e-6);
        EXPECT_LE(hole.span, params.maxSpan + 1e-6);
        EXPECT_NEAR(hole.span, hole.minorSpan, 1e-6);
        ASSERT_GE(hole.outline.size(), 3U);
        ASSERT_TRUE(
            result.generated[i]
            && result.generated[i]->is<Part::GeomCircle>()
        );
        for (const auto& v : hole.outline) {
            const P2 p {v.x, v.y};
            EXPECT_TRUE(pointInPolygon(p, regions[0].outer));
            EXPECT_GE(distanceToRectangleBoundary(p, 0.0, 0.0, 90.0, 55.0), 2.0 - 1e-3);
        }
    }
    for (std::size_t i = 0; i < holes.size(); ++i) {
        for (std::size_t j = i + 1; j < holes.size(); ++j) {
            EXPECT_GE(
                polygonPerimeterDistanceMinimum(holes[i].outline, holes[j].outline),
                params.minSpacing - 1e-3
            );
        }
    }
}

TEST_F(SketchObjectTest, holeLayoutAllPatternsGenerateValidHoles)
{
    addRectangle(*getObject(), 0.0, 0.0, 90.0, 55.0);
    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 1U);

    const std::array<HolePattern, 6> patterns {
        HolePattern::Circle,
        HolePattern::RoundedTriangle,
        HolePattern::Slot,
        HolePattern::RoundedRectangle,
        HolePattern::RegularHexagon,
        HolePattern::Ellipse,
    };
    for (HolePattern pattern : patterns) {
        HoleLayoutParams params = circleParams();
        params.pattern = pattern;
        params.minSize = 6.0;
        params.maxSpan = 14.0;
        params.borderDistance = 2.0;
        params.minSpacing = 3.0;
        params.cornerRadiusMin = 0.3;
        params.cornerRadiusMax = 1.2;
        if (pattern == HolePattern::Slot) {
            params.cornerRadiusMin = 0.8;
            params.cornerRadiusMax = 2.0;
        }
        const auto result = computeHoleLayout(*getObject(), {0}, params);
        ASSERT_TRUE(result.ok) << static_cast<int>(pattern) << ": " << result.error;
        ASSERT_GT(result.holeCount, 0) << static_cast<int>(pattern);
        EXPECT_EQ(result.holeCount, static_cast<int>(result.preview.size()));
        EXPECT_FALSE(result.generated.empty());
        EXPECT_EQ(getObject()->Constraints.getSize(), 0U);
        if (pattern == HolePattern::Circle) {
            EXPECT_TRUE(result.generated.front()->is<Part::GeomCircle>());
        }
        else if (pattern == HolePattern::Ellipse) {
            EXPECT_TRUE(result.generated.front()->is<Part::GeomEllipse>());
        }

        for (const auto& hole : result.regions[0].holes) {
            EXPECT_EQ(hole.pattern, pattern);
            EXPECT_GE(hole.span, params.minSize - 1e-5);
            EXPECT_LE(hole.span, params.maxSpan + 1e-5);
            EXPECT_TRUE(std::isfinite(hole.center.x));
            EXPECT_TRUE(std::isfinite(hole.center.y));
            ASSERT_GE(hole.outline.size(), 3U);
            for (const auto& v : hole.outline) {
                const P2 p {v.x, v.y};
                EXPECT_TRUE(pointInPolygon(p, regions[0].outer));
                EXPECT_GE(distanceToRectangleBoundary(p, 0.0, 0.0, 90.0, 55.0), 2.0 - 2e-3);
            }
            if (pattern != HolePattern::Circle && pattern != HolePattern::Ellipse) {
                EXPECT_GE(hole.cornerRadius, params.cornerRadiusMin - 1e-5);
                EXPECT_LE(hole.cornerRadius, params.cornerRadiusMax + 1e-5);
            }
        }
    }
}

TEST_F(SketchObjectTest, holeLayoutCornerRadiiVaryWithinRange)
{
    addRectangle(*getObject(), 0.0, 0.0, 110.0, 70.0);
    HoleLayoutParams params = circleParams();
    params.pattern = HolePattern::RoundedRectangle;
    params.minSize = 7.0;
    params.maxSpan = 16.0;
    params.borderDistance = 2.0;
    params.minSpacing = 3.0;
    params.cornerRadiusMin = 0.4;
    params.cornerRadiusMax = 2.0;
    const auto result = computeHoleLayout(*getObject(), {0}, params);
    ASSERT_TRUE(result.ok) << result.error;
    const auto& holes = result.regions[0].holes;
    ASSERT_GT(holes.size(), 3U);
    double minR = std::numeric_limits<double>::infinity();
    double maxR = -std::numeric_limits<double>::infinity();
    for (const auto& hole : holes) {
        EXPECT_GE(hole.cornerRadius, params.cornerRadiusMin - 1e-5);
        EXPECT_LE(hole.cornerRadius, params.cornerRadiusMax + 1e-5);
        minR = std::min(minR, hole.cornerRadius);
        maxR = std::max(maxR, hole.cornerRadius);
    }
    EXPECT_GT(maxR - minR, 0.05);
}

TEST_F(SketchObjectTest, holeLayoutEllipseAdaptsAspectToNarrowSpace)
{
    addRectangle(*getObject(), 0.0, 0.0, 120.0, 12.0);
    HoleLayoutParams params = circleParams();
    params.pattern = HolePattern::Ellipse;
    params.minSize = 6.0;
    params.maxSpan = 30.0;
    params.borderDistance = 2.0;
    params.minSpacing = 2.0;
    const auto result = computeHoleLayout(*getObject(), {0}, params);
    ASSERT_TRUE(result.ok) << result.error;
    ASSERT_GT(result.holeCount, 0);
    bool foundElongated = false;
    for (const auto& hole : result.regions[0].holes) {
        EXPECT_LE(hole.minorSpan, hole.span + 1e-4);
        if (hole.minorSpan < hole.span * 0.75) {
            foundElongated = true;
        }
    }
    EXPECT_TRUE(foundElongated);
}

TEST_F(SketchObjectTest, holeLayoutRegularHexagonStaysRegular)
{
    addRectangle(*getObject(), 0.0, 0.0, 90.0, 55.0);
    HoleLayoutParams params = circleParams();
    params.pattern = HolePattern::RegularHexagon;
    params.minSize = 7.0;
    params.maxSpan = 15.0;
    params.borderDistance = 2.0;
    params.minSpacing = 3.0;
    params.cornerRadiusMin = 0.0;
    params.cornerRadiusMax = 0.0;
    const auto result = computeHoleLayout(*getObject(), {0}, params);
    ASSERT_TRUE(result.ok) << result.error;
    ASSERT_GT(result.holeCount, 0);
    for (const auto& hole : result.regions[0].holes) {
        ASSERT_EQ(hole.outline.size(), 6U);
        EXPECT_LE(hole.span, params.maxSpan + 1e-5);
        EXPECT_GE(hole.span, params.minSize - 1e-5);
        const auto pts = toP2(hole.outline);
        double first = vdist(pts[0], pts[1]);
        EXPECT_GT(first, 0.0);
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const double side = vdist(pts[i], pts[(i + 1) % pts.size()]);
            EXPECT_NEAR(side, first, 1e-4 * first);
        }
        EXPECT_NEAR(first * 2.0, hole.span, hole.span * 1e-3);
    }
}

TEST_F(SketchObjectTest, holeLayoutAvoidsExistingHoleAndSolidLineObstacles)
{
    addRectangle(*getObject(), 0.0, 0.0, 120.0, 80.0);
    addCircle(*getObject(), 60.0, 40.0, 10.0);
    const int line = addLine(*getObject(), 20.0, 10.0, 20.0, 70.0);
    (void)line;
    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 1U);

    HoleLayoutParams params = circleParams();
    params.minSize = 6.0;
    params.maxSpan = 14.0;
    params.borderDistance = 2.0;
    params.minSpacing = 3.0;
    const auto result = computeHoleLayout(*getObject(), {0}, params);
    ASSERT_TRUE(result.ok) << result.error;
    ASSERT_GT(result.holeCount, 0);

    const P2 ca {60.0, 40.0};
    const P2 la {20.0, 10.0};
    const P2 lb {20.0, 70.0};
    for (const auto& hole : result.regions[0].holes) {
        const P2 c {hole.center.x, hole.center.y};
        EXPECT_GE(vdist(c, ca) - 10.0, params.borderDistance + hole.span * 0.5 - 0.05);
        EXPECT_GE(pointSegmentDistance(c, la, lb) - hole.span * 0.5, params.borderDistance - 0.05);
        for (const auto& v : hole.outline) {
            const P2 p {v.x, v.y};
            EXPECT_GE(pointSegmentDistance(p, la, lb), params.borderDistance - 2e-3);
            EXPECT_GE(vdist(p, ca), 10.0 + params.borderDistance - 2e-3);
        }
    }
}

TEST_F(SketchObjectTest, holeLayoutSkipsSmallRegionAndGeneratesOthers)
{
    addRectangle(*getObject(), 0.0, 0.0, 100.0, 60.0);
    addRectangle(*getObject(), 140.0, 0.0, 143.0, 3.0);
    const auto regions = extractHoleLayoutRegions(*getObject());
    ASSERT_EQ(regions.size(), 2U);

    HoleLayoutParams params = circleParams();
    params.minSize = 8.0;
    params.maxSpan = 16.0;
    params.borderDistance = 2.0;
    params.minSpacing = 3.0;
    const auto result = computeHoleLayout(*getObject(), {0, 1}, params);
    ASSERT_TRUE(result.ok) << result.error;
    ASSERT_EQ(result.regions.size(), 2U);
    EXPECT_GT(result.regions[0].holeCount, 0);
    EXPECT_TRUE(result.regions[1].skipped);
    EXPECT_EQ(result.regions[1].holeCount, 0);
    EXPECT_EQ(result.skippedRegionCount, 1);
    EXPECT_GT(result.holeCount, 0);
    EXPECT_EQ(result.holeCount, result.regions[0].holeCount);
    EXPECT_FALSE(result.generated.empty());
    EXPECT_NE(result.regions[1].message.find("skipped"), std::string::npos);
    EXPECT_NE(result.summary.find("Skipped 1 region"), std::string::npos);
}

TEST_F(SketchObjectTest, holeLayoutRejectsInvalidParametersAndSelections)
{
    addRectangle(*getObject(), 0.0, 0.0, 50.0, 40.0);
    HoleLayoutParams params = circleParams();

    HoleLayoutParams bad = params;
    bad.minSize = 0.0;
    EXPECT_FALSE(computeHoleLayout(*getObject(), {0}, bad).ok);

    bad = params;
    bad.maxSpan = 1.0;
    EXPECT_FALSE(computeHoleLayout(*getObject(), {0}, bad).ok);

    bad = params;
    bad.borderDistance = -1.0;
    EXPECT_FALSE(computeHoleLayout(*getObject(), {0}, bad).ok);

    bad = params;
    bad.minSpacing = -1.0;
    EXPECT_FALSE(computeHoleLayout(*getObject(), {0}, bad).ok);

    bad = params;
    bad.pattern = HolePattern::RoundedRectangle;
    bad.cornerRadiusMin = 2.0;
    bad.cornerRadiusMax = 1.0;
    EXPECT_FALSE(computeHoleLayout(*getObject(), {0}, bad).ok);

    bad = params;
    bad.pattern = HolePattern::Slot;
    bad.cornerRadiusMin = 0.0;
    bad.cornerRadiusMax = 0.0;
    EXPECT_FALSE(computeHoleLayout(*getObject(), {0}, bad).ok);

    EXPECT_FALSE(computeHoleLayout(*getObject(), {}, params).ok);
    EXPECT_FALSE(computeHoleLayout(*getObject(), {-1}, params).ok);
    EXPECT_FALSE(computeHoleLayout(*getObject(), {12}, params).ok);
}
