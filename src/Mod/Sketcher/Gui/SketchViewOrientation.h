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
 *   License along with FreeCAD. If not, see                                  *
 *   <https://www.gnu.org/licenses/>.                                         *
 *                                                                            *
 ******************************************************************************/

#pragma once

#include <Base/Rotation.h>
#include <Base/Vector3D.h>

namespace SketcherGui
{

/**
 * Computes the camera orientation used when entering sketch edit mode.
 *
 * The camera still looks perpendicular to the sketch plane, but instead of forcing the sketch
 * local +Y axis to screen-up, the current camera's up direction is projected onto the sketch
 * plane. This preserves the current roll of the view when rotating the camera to the plane.
 */
inline Base::Rotation computeSketchViewRotation(
    const Base::Rotation& sketchRotation,
    const Base::Rotation& cameraRotation
)
{
    constexpr double minProjectedLength = 1.0e-6;

    const Base::Vector3d sketchNormal = sketchRotation.multVec(Base::Vector3d(0.0, 0.0, 1.0));
    const Base::Vector3d cameraUp = cameraRotation.multVec(Base::Vector3d(0.0, 1.0, 0.0));
    Base::Vector3d viewUp = cameraUp - sketchNormal * (cameraUp * sketchNormal);

    if (viewUp.Length() <= minProjectedLength) {
        // The current up direction is parallel to the sketch normal. Preserve the current right
        // direction instead; since the camera right axis is perpendicular to its up axis, it
        // lies in the sketch plane in this case.
        const Base::Vector3d cameraRight = cameraRotation.multVec(Base::Vector3d(1.0, 0.0, 0.0));
        Base::Vector3d viewRight = cameraRight - sketchNormal * (cameraRight * sketchNormal);
        if (viewRight.Length() <= minProjectedLength) {
            // No usable current camera direction remains: use the sketch orientation.
            viewUp = sketchRotation.multVec(Base::Vector3d(0.0, 1.0, 0.0));
        }
        else {
            viewRight.Normalize();
            viewUp = sketchNormal.Cross(viewRight);
        }
    }

    viewUp.Normalize();
    return Base::Rotation::makeRotationByAxes(
        Base::Vector3d(),
        viewUp,
        sketchNormal,
        "ZYX"
    );
}

}  // namespace SketcherGui
