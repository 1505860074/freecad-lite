// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileCopyrightText: 2026 FreeCAD contributors
// SPDX-FileNotice: Part of the FreeCAD project.

#include <gtest/gtest.h>

#include <Mod/Sketcher/Gui/SketchViewOrientation.h>

#include <Base/Rotation.h>
#include <Base/Vector3D.h>

#include <cmath>

namespace
{
constexpr double pi = 3.14159265358979323846;

void expectVectorNear(const Base::Vector3d& actual, const Base::Vector3d& expected)
{
    EXPECT_NEAR(actual.x, expected.x, 1e-9);
    EXPECT_NEAR(actual.y, expected.y, 1e-9);
    EXPECT_NEAR(actual.z, expected.z, 1e-9);
}

void expectRotationAxes(
    const Base::Rotation& rotation,
    const Base::Vector3d& expectedX,
    const Base::Vector3d& expectedY,
    const Base::Vector3d& expectedZ
)
{
    expectVectorNear(rotation.multVec(Base::Vector3d(1.0, 0.0, 0.0)), expectedX);
    expectVectorNear(rotation.multVec(Base::Vector3d(0.0, 1.0, 0.0)), expectedY);
    expectVectorNear(rotation.multVec(Base::Vector3d(0.0, 0.0, 1.0)), expectedZ);
}
}  // namespace

TEST(SketchViewOrientation, XYPlaneKeepsCameraOrientationWhenAlreadyAligned)
{
    const Base::Rotation sketchRotation;
    const Base::Rotation cameraRotation;

    const Base::Rotation result = SketcherGui::computeSketchViewRotation(
        sketchRotation,
        cameraRotation
    );

    expectRotationAxes(
        result,
        Base::Vector3d(1.0, 0.0, 0.0),
        Base::Vector3d(0.0, 1.0, 0.0),
        Base::Vector3d(0.0, 0.0, 1.0)
    );
}

TEST(SketchViewOrientation, XYPlaneKeepsYAxisDownWhenCurrentViewIsInverted)
{
    const Base::Rotation sketchRotation;
    const Base::Rotation cameraRotation(Base::Vector3d(0.0, 0.0, 1.0), pi);

    const Base::Rotation result = SketcherGui::computeSketchViewRotation(
        sketchRotation,
        cameraRotation
    );

    // World +Y must still point down on screen after rotating to the sketch plane.
    expectRotationAxes(
        result,
        Base::Vector3d(-1.0, 0.0, 0.0),
        Base::Vector3d(0.0, -1.0, 0.0),
        Base::Vector3d(0.0, 0.0, 1.0)
    );
}

TEST(SketchViewOrientation, XYPlaneAlignsTiltedCameraWithoutChangingYDirection)
{
    const Base::Rotation sketchRotation;
    const Base::Rotation cameraRotation(Base::Vector3d(1.0, 0.0, 0.0), pi / 3.0);

    const Base::Rotation result = SketcherGui::computeSketchViewRotation(
        sketchRotation,
        cameraRotation
    );

    expectRotationAxes(
        result,
        Base::Vector3d(1.0, 0.0, 0.0),
        Base::Vector3d(0.0, 1.0, 0.0),
        Base::Vector3d(0.0, 0.0, 1.0)
    );
}

TEST(SketchViewOrientation, VerticalSketchKeepsProjectedCurrentUpDirection)
{
    // Sketch local Z points to world +Y; local Y points to world -Z.
    const Base::Rotation sketchRotation(Base::Vector3d(1.0, 0.0, 0.0), -pi / 2.0);
    // Camera tilted around X: its up vector projects onto the sketch plane along +Z.
    const Base::Rotation cameraRotation(Base::Vector3d(1.0, 0.0, 0.0), pi / 6.0);

    const Base::Rotation result = SketcherGui::computeSketchViewRotation(
        sketchRotation,
        cameraRotation
    );

    expectRotationAxes(
        result,
        Base::Vector3d(-1.0, 0.0, 0.0),
        Base::Vector3d(0.0, 0.0, 1.0),
        Base::Vector3d(0.0, 1.0, 0.0)
    );
}

TEST(SketchViewOrientation, PreservesCameraRightDirectionWhenUpIsParallelToNormal)
{
    const Base::Rotation sketchRotation;
    // Camera axes map to world as right = +Y, up = +Z, view = +X. The camera up axis is parallel
    // to the sketch normal, so the in-plane up direction cannot be projected from it.
    const Base::Rotation cameraRotation = Base::Rotation::makeRotationByAxes(
        Base::Vector3d(0.0, 1.0, 0.0),
        Base::Vector3d(0.0, 0.0, 1.0),
        Base::Vector3d(1.0, 0.0, 0.0),
        "ZYX"
    );

    const Base::Rotation result = SketcherGui::computeSketchViewRotation(
        sketchRotation,
        cameraRotation
    );

    // Screen right stays +Y and the view is now perpendicular to the sketch plane.
    expectRotationAxes(
        result,
        Base::Vector3d(0.0, 1.0, 0.0),
        Base::Vector3d(-1.0, 0.0, 0.0),
        Base::Vector3d(0.0, 0.0, 1.0)
    );
}
