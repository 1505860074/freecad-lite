# SPDX-License-Identifier: LGPL-2.1-or-later

add_executable(Sketcher_tests_run
        Constraint.cpp
        OpenGeometryCleanup.cpp
        OpenProfileAnalysis.cpp
        SketcherTestHelpers.cpp
        SketchObject.cpp
        SketchObjectChanges.cpp
        SketchObjectFaceProjection.cpp
        SketchObjectSymmetric.cpp
        SmoothEnvelope.cpp
        HoleLayout.cpp
)

add_subdirectory(planegcs)
