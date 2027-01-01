// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileCopyrightText: 2026 FreeCAD contributors
// SPDX-FileNotice: Part of the FreeCAD project.

#include <gtest/gtest.h>

#include <cmath>

#include <FCConfig.h>

#include <Mod/Part/App/Geometry.h>
#include <Mod/Sketcher/App/GeometryFacade.h>
#include <Mod/Sketcher/App/SketchObject.h>

#include "SketcherTestHelpers.h"


namespace
{

int addLine(Sketcher::SketchObject* sketch, double x1, double y1, double x2, double y2)
{
    Part::GeomLineSegment line;
    line.setPoints(Base::Vector3d(x1, y1, 0.0), Base::Vector3d(x2, y2, 0.0));
    return sketch->addGeometry(&line);
}

int addCircle(Sketcher::SketchObject* sketch, double cx, double cy, double radius)
{
    Part::GeomCircle circle;
    circle.setCenter(Base::Vector3d(cx, cy, 0.0));
    circle.setRadius(radius);
    return sketch->addGeometry(&circle);
}

bool pointsNear(const Base::Vector3d& first, const Base::Vector3d& second, double tolerance = 1e-5)
{
    return (first - second).Length() <= tolerance;
}

void addClosedSquare(Sketcher::SketchObject* sketch)
{
    addLine(sketch, 0.0, 0.0, 1.0, 0.0);
    addLine(sketch, 1.0, 0.0, 1.0, 1.0);
    addLine(sketch, 1.0, 1.0, 0.0, 1.0);
    addLine(sketch, 0.0, 1.0, 0.0, 0.0);
}

}  // namespace

TEST_F(SketchObjectTest, cleanupClosedSquareIsUntouched)
{
    addClosedSquare(getObject());

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 0);
    EXPECT_EQ(getObject()->Geometry.getSize(), 4);
}

TEST_F(SketchObjectTest, cleanupOpenChainIsDeleted)
{
    addLine(getObject(), 0.0, 0.0, 1.0, 0.0);
    addLine(getObject(), 1.0, 0.0, 1.0, 1.0);
    addLine(getObject(), 1.0, 1.0, 0.0, 1.0);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 3);
    EXPECT_EQ(getObject()->Geometry.getSize(), 0);
}

TEST_F(SketchObjectTest, cleanupConstructionGeometryIsIgnoredAndPreserved)
{
    addLine(getObject(), 0.0, 0.0, 1.0, 0.0);
    addLine(getObject(), 1.0, 0.0, 1.0, 1.0);
    addLine(getObject(), 1.0, 1.0, 0.0, 1.0);

    // Construction line closes the missing side geometrically, but must not help closure.
    Part::GeomLineSegment construction;
    construction.setPoints(Base::Vector3d(0.0, 1.0, 0.0), Base::Vector3d(0.0, 0.0, 0.0));
    getObject()->addGeometry(&construction, true);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 3);
    ASSERT_EQ(getObject()->Geometry.getSize(), 1);
    EXPECT_TRUE(
        Sketcher::GeometryFacade::getConstruction(getObject()->getGeometry(0))
    );
}

TEST_F(SketchObjectTest, cleanupIsolatedSegmentInsideCircleIsDeleted)
{
    addCircle(getObject(), 0.0, 0.0, 10.0);
    addLine(getObject(), -1.0, 0.0, 1.0, 0.0);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 1);
    ASSERT_EQ(getObject()->Geometry.getSize(), 1);
    EXPECT_TRUE(getObject()->getGeometry(0)->is<Part::GeomCircle>());
}

TEST_F(SketchObjectTest, cleanupDanglingBranchIsDeletedAndLoopKept)
{
    addClosedSquare(getObject());
    addLine(getObject(), 0.0, 0.0, -1.0, 0.0);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 1);
    ASSERT_EQ(getObject()->Geometry.getSize(), 4);
    for (int index = 0; index < getObject()->Geometry.getSize(); ++index) {
        EXPECT_NE(getObject()->getGeometry(index), nullptr);
    }
}

TEST_F(SketchObjectTest, cleanupOverextendedEdgeIsTrimmedAtTContact)
{
    // Square with the top edge extending past the right corner.
    addLine(getObject(), 0.0, 0.0, 1.0, 0.0);
    addLine(getObject(), 1.0, 0.0, 1.0, 1.0);
    addLine(getObject(), 0.0, 1.0, 0.0, 0.0);
    const int topId = addLine(getObject(), 0.0, 1.0, 2.0, 1.0);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 1);
    ASSERT_EQ(getObject()->Geometry.getSize(), 4);

    const Base::Vector3d start = getObject()->getPoint(topId, Sketcher::PointPos::start);
    const Base::Vector3d end = getObject()->getPoint(topId, Sketcher::PointPos::end);
    EXPECT_TRUE(pointsNear(start, Base::Vector3d(0.0, 1.0, 0.0)));
    EXPECT_TRUE(pointsNear(end, Base::Vector3d(1.0, 1.0, 0.0)));
}

TEST_F(SketchObjectTest, cleanupPreservesOnlyOldConstraintsWhenTrimming)
{
    addLine(getObject(), 0.0, 0.0, 1.0, 0.0);
    addLine(getObject(), 1.0, 0.0, 1.0, 1.0);
    addLine(getObject(), 0.0, 1.0, 0.0, 0.0);
    const int topId = addLine(getObject(), 0.0, 1.0, 2.0, 1.0);

    Sketcher::Constraint horizontal;
    horizontal.Type = Sketcher::Horizontal;
    horizontal.First = topId;
    horizontal.FirstPos = Sketcher::PointPos::none;
    horizontal.Second = Sketcher::GeoEnum::GeoUndef;
    horizontal.SecondPos = Sketcher::PointPos::none;
    getObject()->addConstraint(&horizontal);
    ASSERT_EQ(getObject()->Constraints.getSize(), 1);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 1);
    ASSERT_EQ(getObject()->Constraints.getSize(), 1);
    const Sketcher::Constraint* remaining = getObject()->Constraints[0];
    EXPECT_EQ(remaining->Type, Sketcher::Horizontal);
    EXPECT_EQ(remaining->First, topId);
}

TEST_F(SketchObjectTest, cleanupLineCrossingCircleKeepsLargerRegionOnly)
{
    addCircle(getObject(), 0.0, 0.0, 10.0);
    const int lineId = addLine(getObject(), -20.0, 0.0, 20.0, 0.0);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 2);
    ASSERT_EQ(getObject()->Geometry.getSize(), 2);

    // The circle becomes one arc (the larger half) and the line becomes the chord.
    EXPECT_TRUE(getObject()->getGeometry(0)->is<Part::GeomArcOfCircle>());
    const auto* chord = getObject()->getGeometry<Part::GeomLineSegment>(lineId);
    ASSERT_NE(chord, nullptr);
    const Base::Vector3d start = getObject()->getPoint(lineId, Sketcher::PointPos::start);
    const Base::Vector3d end = getObject()->getPoint(lineId, Sketcher::PointPos::end);
    EXPECT_NEAR(std::abs(start.x), 10.0, 1e-5);
    EXPECT_NEAR(std::abs(end.x), 10.0, 1e-5);
    EXPECT_NEAR(std::abs(start.x - end.x), 20.0, 1e-5);
}

TEST_F(SketchObjectTest, cleanupAdjacentRectanglesKeepsLargerRegion)
{
    // Left rectangle 1x1 and right rectangle 2x1 share the vertical edge at x = 1.
    addLine(getObject(), 0.0, 0.0, 1.0, 0.0);  // left bottom
    addLine(getObject(), 0.0, 1.0, 1.0, 1.0);  // left top
    addLine(getObject(), 0.0, 0.0, 0.0, 1.0);  // left outer
    addLine(getObject(), 1.0, 0.0, 1.0, 1.0);  // shared vertical
    addLine(getObject(), 1.0, 0.0, 3.0, 0.0);  // right bottom
    addLine(getObject(), 1.0, 1.0, 3.0, 1.0);  // right top
    addLine(getObject(), 3.0, 0.0, 3.0, 1.0);  // right outer

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 3);
    ASSERT_EQ(getObject()->Geometry.getSize(), 4);

    // All remaining geometry belongs to the larger right rectangle (x >= 1).
    for (int index = 0; index < getObject()->Geometry.getSize(); ++index) {
        const Base::Vector3d start = getObject()->getPoint(index, Sketcher::PointPos::start);
        const Base::Vector3d end = getObject()->getPoint(index, Sketcher::PointPos::end);
        EXPECT_GE(start.x, 1.0 - 1e-5);
        EXPECT_GE(end.x, 1.0 - 1e-5);
    }
}

TEST_F(SketchObjectTest, cleanupDeletesCompletelyUnusedPointInsideCircle)
{
    addCircle(getObject(), 0.0, 0.0, 10.0);
    Part::GeomPoint point(Base::Vector3d(2.0, 3.0, 0.0));
    getObject()->addGeometry(&point);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 1);
    ASSERT_EQ(getObject()->Geometry.getSize(), 1);
    EXPECT_TRUE(getObject()->getGeometry(0)->is<Part::GeomCircle>());
}

TEST_F(SketchObjectTest, cleanupKeepsPointTouchingRetainedCurve)
{
    addCircle(getObject(), 0.0, 0.0, 10.0);
    Part::GeomPoint point(Base::Vector3d(10.0, 0.0, 0.0));
    getObject()->addGeometry(&point);

    EXPECT_EQ(getObject()->removeUnclosedGeometry(), 0);
    EXPECT_EQ(getObject()->Geometry.getSize(), 2);
}
