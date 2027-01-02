// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include <FCConfig.h>

#include <Mod/Part/App/Geometry.h>
#include <Mod/Sketcher/App/GeometryFacade.h>
#include <Mod/Sketcher/App/SketchObject.h>
#include <Mod/Sketcher/App/SmoothEnvelope.h>

#include "SketcherTestHelpers.h"

using namespace SketcherTestHelpers;
using namespace Sketcher;

namespace
{

struct P
{
    double x = 0.0;
    double y = 0.0;
};

double dist(const P& a, const P& b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

double distToSegment(const P& p, const P& a, const P& b)
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double l2 = dx * dx + dy * dy;
    double t = 0.0;
    if (l2 > 1e-20) {
        t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.0, 1.0);
    }
    return dist(p, {a.x + dx * t, a.y + dy * t});
}

bool pointInPolygon(const P& p, const std::vector<Base::Vector3d>& poly)
{
    bool inside = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const P a {poly[j].x, poly[j].y};
        const P b {poly[i].x, poly[i].y};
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

bool isAllowedCurve(const Part::Geometry* geo)
{
    return geo
        && (geo->is<Part::GeomLineSegment>() || geo->is<Part::GeomArcOfCircle>()
            || geo->is<Part::GeomCircle>());
}

void expectAllowedExactCurves(
    const std::vector<std::unique_ptr<Part::Geometry>>& generated
)
{
    ASSERT_FALSE(generated.empty());
    for (const auto& geo : generated) {
        ASSERT_NE(geo, nullptr);
        EXPECT_TRUE(isAllowedCurve(geo.get()));
        EXPECT_FALSE(geo->is<Part::GeomBSplineCurve>());
        EXPECT_FALSE(geo->is<Part::GeomEllipse>());
    }
}

int clusterIndex(std::vector<P>& clusters, const P& p, double tol)
{
    for (std::size_t i = 0; i < clusters.size(); ++i) {
        if (dist(clusters[i], p) <= tol) {
            return static_cast<int>(i);
        }
    }
    clusters.push_back(p);
    return static_cast<int>(clusters.size() - 1);
}

void expectClosedExactContour(
    const std::vector<std::unique_ptr<Part::Geometry>>& generated,
    double tol = 1e-4
)
{
    if (generated.size() == 1 && generated.front()->is<Part::GeomCircle>()) {
        return;
    }
    std::vector<P> clusters;
    std::vector<int> counts;
    int segments = 0;
    for (const auto& geo : generated) {
        if (!geo || geo->is<Part::GeomCircle>()) {
            continue;
        }
        const auto* bounded = dynamic_cast<const Part::GeomBoundedCurve*>(geo.get());
        ASSERT_NE(bounded, nullptr);
        ++segments;
        const Base::Vector3d a = bounded->getStartPoint();
        const Base::Vector3d b = bounded->getEndPoint();
        const int ia = clusterIndex(clusters, {a.x, a.y}, tol);
        const int ib = clusterIndex(clusters, {b.x, b.y}, tol);
        if (counts.size() < clusters.size()) {
            counts.resize(clusters.size(), 0);
        }
        ++counts[static_cast<std::size_t>(ia)];
        ++counts[static_cast<std::size_t>(ib)];
        EXPECT_NE(ia, ib);
        (void)ib;
    }
    ASSERT_GT(segments, 0);
    EXPECT_EQ(counts.size(), static_cast<std::size_t>(segments));
    for (int count : counts) {
        EXPECT_EQ(count, 2);
    }
}

bool curveHasEndpointAt(
    const Part::GeomCurve* curve,
    const P& target,
    double tol = 1e-4
)
{
    const auto* bounded = dynamic_cast<const Part::GeomBoundedCurve*>(curve);
    if (!bounded) {
        return false;
    }
    const Base::Vector3d s = bounded->getStartPoint();
    const Base::Vector3d e = bounded->getEndPoint();
    return dist({s.x, s.y}, target) <= tol || dist({e.x, e.y}, target) <= tol;
}

bool curveEndpointTangentHorizontal(
    const Part::GeomCurve* curve,
    const P& target,
    double tol = 1e-4,
    double tangentTol = 1e-3
)
{
    if (!curve) {
        return false;
    }
    const double u0 = curve->getFirstParameter();
    const double u1 = curve->getLastParameter();
    struct End
    {
        Base::Vector3d p;
        Base::Vector3d d;
    };
    const std::vector<End> ends {
        {curve->value(u0), curve->firstDerivativeAtParameter(u0)},
        {curve->value(u1), curve->firstDerivativeAtParameter(u1)},
    };
    for (const auto& end : ends) {
        if (dist({end.p.x, end.p.y}, target) > tol) {
            continue;
        }
        const double len = std::hypot(end.d.x, end.d.y);
        if (len <= 1e-12) {
            continue;
        }
        if (std::abs(end.d.y) / len <= tangentTol) {
            return true;
        }
    }
    return false;
}

std::vector<P> pointsNearSegment(
    const std::vector<Base::Vector3d>& pts,
    const P& a,
    const P& b,
    double tol
)
{
    std::vector<P> out;
    for (const auto& v : pts) {
        const P p {v.x, v.y};
        if (distToSegment(p, a, b) <= tol) {
            out.push_back(p);
        }
    }
    return out;
}

bool anyGeneratedArcWithCenterRadius(
    const std::vector<std::unique_ptr<Part::Geometry>>& generated,
    const P& center,
    double radius,
    double tol = 1e-4
)
{
    for (const auto& geo : generated) {
        if (!geo || !geo->is<Part::GeomArcOfCircle>()) {
            continue;
        }
        const auto* arc = static_cast<const Part::GeomArcOfCircle*>(geo.get());
        const Base::Vector3d c = arc->getCenter();
        if (dist({c.x, c.y}, center) <= tol
            && std::abs(arc->getRadius() - radius) <= tol) {
            return true;
        }
    }
    return false;
}

bool generatedContainsGuideLine(
    const std::vector<std::unique_ptr<Part::Geometry>>& generated,
    const P& a,
    const P& b,
    double tol = 1e-4
)
{
    for (const auto& geo : generated) {
        if (!geo || !geo->is<Part::GeomLineSegment>()) {
            continue;
        }
        const auto* line = static_cast<const Part::GeomLineSegment*>(geo.get());
        const Base::Vector3d s = line->getStartPoint();
        const Base::Vector3d e = line->getEndPoint();
        const P ps {s.x, s.y};
        const P pe {e.x, e.y};
        const bool match = (dist(ps, a) <= tol && dist(pe, b) <= tol)
            || (dist(ps, b) <= tol && dist(pe, a) <= tol);
        if (match) {
            return true;
        }
    }
    return false;
}

}  // namespace

TEST_F(SketchObjectTest, smoothEnvelopeSingleCircle)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 10.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    ASSERT_EQ(res.generated.size(), 1U);
    ASSERT_TRUE(res.generated.front()->is<Part::GeomCircle>());
    const auto* circleGeo = static_cast<const Part::GeomCircle*>(res.generated.front().get());
    EXPECT_NEAR(circleGeo->getRadius(), 12.0, 1e-5);
    const Base::Vector3d c = circleGeo->getCenter();
    EXPECT_NEAR(c.x, 0.0, 1e-5);
    EXPECT_NEAR(c.y, 0.0, 1e-5);
    EXPECT_EQ(getObject()->getInternalGeometry().size(), 1U);
    EXPECT_EQ(getObject()->Constraints.getSize(), 0U);
    EXPECT_GT(res.preview.size(), 16U);

    for (const auto& p : res.preview) {
        const double radius = std::hypot(p.x, p.y);
        EXPECT_NEAR(radius, 12.0, 1e-3);
    }
}

TEST_F(SketchObjectTest, smoothEnvelopeTwoFarHolesExactContour)
{
    const int c1 = addCircle(*getObject(), -20.0, 0.0, 5.0);
    const int c2 = addCircle(*getObject(), 20.0, 0.0, 5.0);
    const auto res = computeSmoothEnvelope(*getObject(), {c1, c2}, 2.0, 0.5);
    ASSERT_TRUE(res.ok) << res.error;
    expectAllowedExactCurves(res.generated);
    expectClosedExactContour(res.generated);

    for (const auto& p : res.preview) {
        const double d1 = std::hypot(p.x + 20.0, p.y);
        const double d2 = std::hypot(p.x - 20.0, p.y);
        EXPECT_GE(d1, 7.0 - 2e-3);
        EXPECT_GE(d2, 7.0 - 2e-3);
    }
    auto left = std::minmax_element(
        res.preview.begin(),
        res.preview.end(),
        [](const Base::Vector3d& a, const Base::Vector3d& b) { return a.x < b.x; }
    );
    EXPECT_LT(left.first->x, -26.5);
    EXPECT_GT(left.second->x, 26.5);
    EXPECT_TRUE(pointInPolygon({0.0, 0.0}, res.preview));
}

TEST_F(SketchObjectTest, smoothEnvelopeOverlappingHolesUnion)
{
    const int c1 = addCircle(*getObject(), 0.0, 0.0, 8.0);
    const int c2 = addCircle(*getObject(), 6.0, 0.0, 8.0);
    const auto res = computeSmoothEnvelope(*getObject(), {c1, c2}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    expectAllowedExactCurves(res.generated);
    expectClosedExactContour(res.generated);
    for (const auto& p : res.preview) {
        const double d1 = std::hypot(p.x, p.y);
        const double d2 = std::hypot(p.x - 6.0, p.y);
        EXPECT_GE(std::min(d1, d2), 10.0 - 2e-3);
    }
}

TEST_F(SketchObjectTest, smoothEnvelopeSelectingOneLoopSegmentExpandsWholeLoop)
{
    const int l0 = addLine(*getObject(), -10.0, -8.0, 10.0, -8.0);
    const int l1 = addLine(*getObject(), 10.0, -8.0, 10.0, 8.0);
    const int l2 = addLine(*getObject(), 10.0, 8.0, -10.0, 8.0);
    const int l3 = addLine(*getObject(), -10.0, 8.0, -10.0, -8.0);
    const auto res = computeSmoothEnvelope(*getObject(), {l2}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    expectAllowedExactCurves(res.generated);
    expectClosedExactContour(res.generated);
    EXPECT_GE(res.generated.size(), 4U);
    bool hasLine = false;
    bool hasArc = false;
    for (const auto& geo : res.generated) {
        hasLine = hasLine || geo->is<Part::GeomLineSegment>();
        hasArc = hasArc || geo->is<Part::GeomArcOfCircle>();
    }
    EXPECT_TRUE(hasLine);
    EXPECT_TRUE(hasArc);
    // The rectangular loop is selected as a hole through one selected edge.
    for (const auto& p : res.preview) {
        const double dx = std::max(std::abs(p.x) - 10.0, 0.0);
        const double dy = std::max(std::abs(p.y) - 8.0, 0.0);
        const double outside = std::hypot(dx, dy);
        EXPECT_GE(outside, 2.0 - 2e-3);
    }
    (void)l0;
    (void)l1;
    (void)l3;
}

TEST_F(SketchObjectTest, smoothEnvelopeGuideEdgeExactAndTangent)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    const int guide = addLine(*getObject(), -20.0, 15.0, 20.0, 15.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle, guide}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    expectAllowedExactCurves(res.generated);
    EXPECT_FALSE(generatedContainsGuideLine(res.generated, {-20.0, 15.0}, {20.0, 15.0}));

    const P a {-20.0, 15.0};
    const P b {20.0, 15.0};
    bool endpointAtA = false;
    bool endpointAtB = false;
    bool tangentAtA = false;
    bool tangentAtB = false;
    for (const auto& geo : res.generated) {
        const auto* curve = dynamic_cast<const Part::GeomCurve*>(geo.get());
        ASSERT_NE(curve, nullptr);
        endpointAtA = endpointAtA || curveHasEndpointAt(curve, a);
        endpointAtB = endpointAtB || curveHasEndpointAt(curve, b);
        tangentAtA = tangentAtA || curveEndpointTangentHorizontal(curve, a);
        tangentAtB = tangentAtB || curveEndpointTangentHorizontal(curve, b);
    }
    EXPECT_TRUE(endpointAtA);
    EXPECT_TRUE(endpointAtB);
    EXPECT_TRUE(tangentAtA);
    EXPECT_TRUE(tangentAtB);
    // Endpoint caps have radius hf = d / 2 and stay tangent to the guide.
    EXPECT_TRUE(anyGeneratedArcWithCenterRadius(res.generated, {20.0, 14.0}, 1.0));
    EXPECT_TRUE(anyGeneratedArcWithCenterRadius(res.generated, {-20.0, 14.0}, 1.0));

    // Original guide remains unchanged; generated geometry closes the contour.
    EXPECT_EQ(getObject()->getInternalGeometry().size(), 2U);
    EXPECT_EQ(getObject()->Constraints.getSize(), 0U);
    EXPECT_TRUE(pointInPolygon({0.0, 0.0}, res.preview));
    const auto guidePts = pointsNearSegment(res.preview, a, b, 1e-5);
    EXPECT_GE(guidePts.size(), 2U);
}

TEST_F(SketchObjectTest, smoothEnvelopeGuidePriorityCloserThanOffset)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 10.0);
    const int guide = addLine(*getObject(), -5.0, 11.0, 5.0, 11.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle, guide}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    expectAllowedExactCurves(res.generated);
    EXPECT_FALSE(generatedContainsGuideLine(res.generated, {-5.0, 11.0}, {5.0, 11.0}));
    EXPECT_TRUE(pointInPolygon({0.0, 0.0}, res.preview));
    const auto guidePts = pointsNearSegment(
        res.preview,
        {-5.0, 11.0},
        {5.0, 11.0},
        1e-5
    );
    EXPECT_GE(guidePts.size(), 2U);

    const P a {-5.0, 11.0};
    const P b {5.0, 11.0};
    bool endpointAtA = false;
    bool endpointAtB = false;
    bool tangentAtA = false;
    bool tangentAtB = false;
    for (const auto& geo : res.generated) {
        const auto* curve = dynamic_cast<const Part::GeomCurve*>(geo.get());
        if (!curve) {
            continue;
        }
        endpointAtA = endpointAtA || curveHasEndpointAt(curve, a);
        endpointAtB = endpointAtB || curveHasEndpointAt(curve, b);
        tangentAtA = tangentAtA || curveEndpointTangentHorizontal(curve, a);
        tangentAtB = tangentAtB || curveEndpointTangentHorizontal(curve, b);
    }
    EXPECT_TRUE(endpointAtA);
    EXPECT_TRUE(endpointAtB);
    EXPECT_TRUE(tangentAtA);
    EXPECT_TRUE(tangentAtB);
}

TEST_F(SketchObjectTest, smoothEnvelopeAvoidsObstacleBetweenFarHoles)
{
    const int c1 = addCircle(*getObject(), -15.0, 0.0, 5.0);
    const int c2 = addCircle(*getObject(), 15.0, 0.0, 5.0);
    const int obstacle = addLine(*getObject(), 0.0, -10.0, 0.0, 10.0);
    const auto res = computeSmoothEnvelope(*getObject(), {c1, c2}, 2.0, 0.5);
    ASSERT_TRUE(res.ok) << res.error;
    expectAllowedExactCurves(res.generated);
    expectClosedExactContour(res.generated);
    (void)obstacle;

    const P oa {0.0, -10.0};
    const P ob {0.0, 10.0};
    for (const auto& p : res.preview) {
        const P pt {p.x, p.y};
        EXPECT_GE(distToSegment(pt, oa, ob), 2.0 - 2e-3);
    }
    EXPECT_TRUE(pointInPolygon({-15.0, 0.0}, res.preview));
    EXPECT_TRUE(pointInPolygon({15.0, 0.0}, res.preview));
    EXPECT_FALSE(pointInPolygon({0.0, 0.0}, res.preview));
}

TEST_F(SketchObjectTest, smoothEnvelopeMultipleDisconnectedGuides)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    const int top = addLine(*getObject(), -15.0, 12.0, 15.0, 12.0);
    const int bottom = addLine(*getObject(), 15.0, -12.0, -15.0, -12.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle, top, bottom}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    expectAllowedExactCurves(res.generated);
    EXPECT_GT(res.generated.size(), 4U);
    EXPECT_FALSE(
        generatedContainsGuideLine(res.generated, {-15.0, 12.0}, {15.0, 12.0})
    );
    EXPECT_FALSE(
        generatedContainsGuideLine(res.generated, {15.0, -12.0}, {-15.0, -12.0})
    );
    EXPECT_EQ(getObject()->getInternalGeometry().size(), 3U);
    EXPECT_TRUE(pointInPolygon({0.0, 0.0}, res.preview));
    EXPECT_GE(pointsNearSegment(res.preview, {-15.0, 12.0}, {15.0, 12.0}, 1e-5).size(), 2U);
    EXPECT_GE(pointsNearSegment(res.preview, {15.0, -12.0}, {-15.0, -12.0}, 1e-5).size(), 2U);
}

TEST_F(SketchObjectTest, smoothEnvelopeConstructionGeometryIgnored)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    Part::GeomCircle constructionCircle;
    constructionCircle.setCenter(Base::Vector3d(7.0, 0.0, 0.0));
    constructionCircle.setRadius(1.0);
    const int c = getObject()->addGeometry(&constructionCircle, true);
    const auto res = computeSmoothEnvelope(*getObject(), {circle}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    ASSERT_EQ(res.generated.size(), 1U);
    ASSERT_TRUE(res.generated.front()->is<Part::GeomCircle>());
    const auto* circleGeo = static_cast<const Part::GeomCircle*>(res.generated.front().get());
    EXPECT_NEAR(circleGeo->getRadius(), 7.0, 1e-5);
    (void)c;
}

TEST_F(SketchObjectTest, smoothEnvelopeRejectsGuideCrossingHole)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    const int guide = addLine(*getObject(), -10.0, 0.0, 10.0, 0.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle, guide}, 2.0, 1.0);
    EXPECT_FALSE(res.ok);
    EXPECT_FALSE(res.error.empty());
    EXPECT_TRUE(res.generated.empty());
}

TEST_F(SketchObjectTest, smoothEnvelopeRejectsGuideCrossingObstacle)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    const int guide = addLine(*getObject(), -15.0, 12.0, 15.0, 12.0);
    const int obstacle = addLine(*getObject(), 0.0, 8.0, 0.0, 20.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle, guide}, 2.0, 1.0);
    EXPECT_FALSE(res.ok);
    EXPECT_FALSE(res.error.empty());
    EXPECT_TRUE(res.generated.empty());
    (void)obstacle;
}

TEST_F(SketchObjectTest, smoothEnvelopeRejectsHoleObstacleTooClose)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    const int obstacle = addLine(*getObject(), 8.0, -10.0, 8.0, 10.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle}, 2.0, 1.0);
    EXPECT_FALSE(res.ok);
    EXPECT_FALSE(res.error.empty());
    EXPECT_TRUE(res.generated.empty());
    (void)obstacle;
}

TEST_F(SketchObjectTest, smoothEnvelopeRejectsInvalidParameters)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    EXPECT_FALSE(computeSmoothEnvelope(*getObject(), {circle}, 0.0, 1.0).ok);
    EXPECT_FALSE(computeSmoothEnvelope(*getObject(), {circle}, 2.0, -1.0).ok);
    EXPECT_FALSE(computeSmoothEnvelope(*getObject(), {}, 2.0, 1.0).ok);
}

TEST_F(SketchObjectTest, smoothEnvelopeRejectsEllipseGeometry)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    Part::GeomEllipse ellipse;
    setupEllipse(ellipse);
    getObject()->addGeometry(&ellipse);
    const auto res = computeSmoothEnvelope(*getObject(), {circle}, 2.0, 1.0);
    EXPECT_FALSE(res.ok);
    EXPECT_TRUE(res.generated.empty());
    EXPECT_NE(
        res.error.find("Only lines, circles, and circular arcs are supported"),
        std::string::npos
    ) << res.error;
}

TEST_F(SketchObjectTest, smoothEnvelopeRejectsBSplineGeometry)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 5.0);
    auto spline = createTypicalNonPeriodicBSpline();
    getObject()->addGeometry(spline.get());
    const auto res = computeSmoothEnvelope(*getObject(), {circle}, 2.0, 1.0);
    EXPECT_FALSE(res.ok);
    EXPECT_TRUE(res.generated.empty());
    EXPECT_NE(
        res.error.find("Only lines, circles, and circular arcs are supported"),
        std::string::npos
    ) << res.error;
}
