// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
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

const Part::GeomBSplineCurve* asBSpline(const Part::Geometry* geo)
{
    if (!geo || !geo->is<Part::GeomBSplineCurve>()) {
        return nullptr;
    }
    return static_cast<const Part::GeomBSplineCurve*>(geo);
}

std::vector<P> sampleCurve(const Part::GeomCurve* curve, int count)
{
    std::vector<P> out;
    const double u0 = curve->getFirstParameter();
    const double u1 = curve->getLastParameter();
    out.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        const double u = u0 + (u1 - u0) * static_cast<double>(i) / (count - 1);
        const Base::Vector3d v = curve->value(u);
        out.push_back({v.x, v.y});
    }
    return out;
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

}  // namespace

TEST_F(SketchObjectTest, smoothEnvelopeSingleCircle)
{
    const int circle = addCircle(*getObject(), 0.0, 0.0, 10.0);
    const auto res = computeSmoothEnvelope(*getObject(), {circle}, 2.0, 1.0);
    ASSERT_TRUE(res.ok) << res.error;
    ASSERT_EQ(res.generated.size(), 1U);
    const auto* curve = asBSpline(res.generated.front().get());
    ASSERT_NE(curve, nullptr);
    EXPECT_TRUE(curve->isPeriodic());
    EXPECT_TRUE(GeometryFacade::getFacade(curve)->isBSplineInfoHidden());
    EXPECT_EQ(getObject()->getInternalGeometry().size(), 1U);
    EXPECT_EQ(getObject()->Constraints.getSize(), 0U);
    EXPECT_GT(res.preview.size(), 16U);

    for (const auto& p : res.preview) {
        const double radius = std::hypot(p.x, p.y);
        EXPECT_GE(radius, 12.0 - 2e-3);
        EXPECT_LE(radius, 13.5);
    }
}

TEST_F(SketchObjectTest, smoothEnvelopeTwoFarHolesSinglePeriodicCurve)
{
    const int c1 = addCircle(*getObject(), -20.0, 0.0, 5.0);
    const int c2 = addCircle(*getObject(), 20.0, 0.0, 5.0);
    const auto res = computeSmoothEnvelope(*getObject(), {c1, c2}, 2.0, 0.5);
    ASSERT_TRUE(res.ok) << res.error;
    ASSERT_EQ(res.generated.size(), 1U);
    const auto* curve = asBSpline(res.generated.front().get());
    ASSERT_NE(curve, nullptr);
    EXPECT_TRUE(curve->isPeriodic());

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
    ASSERT_EQ(res.generated.size(), 1U);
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
    ASSERT_EQ(res.generated.size(), 1U);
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
    ASSERT_EQ(res.generated.size(), 1U);
    const auto* curve = asBSpline(res.generated.front().get());
    ASSERT_NE(curve, nullptr);
    EXPECT_FALSE(curve->isPeriodic());
    EXPECT_TRUE(GeometryFacade::getFacade(curve)->isBSplineInfoHidden());

    const double u0 = curve->getFirstParameter();
    const double u1 = curve->getLastParameter();
    const Base::Vector3d pStart = curve->value(u0);
    const Base::Vector3d pEnd = curve->value(u1);
    const P a {-20.0, 15.0};
    const P b {20.0, 15.0};
    const P s {pStart.x, pStart.y};
    const P e {pEnd.x, pEnd.y};
    const bool forward = dist(s, a) < 1e-5 && dist(e, b) < 1e-5;
    const bool backward = dist(s, b) < 1e-5 && dist(e, a) < 1e-5;
    EXPECT_TRUE(forward || backward);

    const Base::Vector3d dStart = curve->firstDerivativeAtParameter(u0);
    const Base::Vector3d dEnd = curve->firstDerivativeAtParameter(u1);
    const double tangentTol = 1e-3;
    EXPECT_NEAR(std::abs(dStart.x) / std::hypot(dStart.x, dStart.y), 1.0, tangentTol);
    EXPECT_NEAR(std::abs(dEnd.x) / std::hypot(dEnd.x, dEnd.y), 1.0, tangentTol);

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
    ASSERT_EQ(res.generated.size(), 1U);
    EXPECT_TRUE(pointInPolygon({0.0, 0.0}, res.preview));
    const auto guidePts = pointsNearSegment(
        res.preview,
        {-5.0, 11.0},
        {5.0, 11.0},
        1e-5
    );
    EXPECT_GE(guidePts.size(), 2U);
}

TEST_F(SketchObjectTest, smoothEnvelopeAvoidsObstacleBetweenFarHoles)
{
    const int c1 = addCircle(*getObject(), -15.0, 0.0, 5.0);
    const int c2 = addCircle(*getObject(), 15.0, 0.0, 5.0);
    const int obstacle = addLine(*getObject(), 0.0, -10.0, 0.0, 10.0);
    const auto res = computeSmoothEnvelope(*getObject(), {c1, c2}, 2.0, 0.5);
    ASSERT_TRUE(res.ok) << res.error;
    ASSERT_EQ(res.generated.size(), 1U);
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
    ASSERT_EQ(res.generated.size(), 2U);
    for (const auto& geo : res.generated) {
        const auto* curve = asBSpline(geo.get());
        ASSERT_NE(curve, nullptr);
        EXPECT_FALSE(curve->isPeriodic());
    }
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
    EXPECT_EQ(res.generated.size(), 1U);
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
