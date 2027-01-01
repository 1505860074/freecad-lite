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
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of            *
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.                      *
 *   See the GNU Lesser General Public License for more details.              *
 *                                                                            *
 *   You should have received a copy of the GNU Lesser General Public         *
 *   License along with FreeCAD. If not, see https://www.gnu.org/licenses     *
 *                                                                            *
 ******************************************************************************/

#pragma once

#include <utility>
#include <vector>

#include <Precision.hxx>

#include <Mod/Sketcher/SketcherGlobal.h>

#include "GeoList.h"


namespace Sketcher
{

/** @brief A curve that must be replaced by one or more trimmed pieces.
 *
 *  Parameters are expressed in the parameter domain of the original curve. For a closed curve,
 *  an interval may wrap around the seam; in that case the second parameter can be greater than
 *  the original last parameter by one period.
 */
struct OpenGeometryCleanupTrim
{
    int geoId = -1;
    bool closedCurve = false;
    std::vector<std::pair<double, double>> keptParameterRanges;
};

/** @brief Result of analysing which geometry is not part of any kept closed profile. */
struct OpenGeometryCleanupPlan
{
    std::vector<int> deleteGeoIds;
    std::vector<OpenGeometryCleanupTrim> trimActions;

    bool isEmpty() const
    {
        return deleteGeoIds.empty() && trimActions.empty();
    }
};

/** @brief Analyses a sketch for open geometry and dangling pieces.
 *
 *  The analyser splits all non-construction, non-internal curves at every intersection (endpoint
 *  contacts, T contacts, crossings and overlapping segments), removes bridges, extracts bounded
 *  faces and resolves shared edges globally by keeping the larger perimeter. It never adds new
 *  constraints; the caller is responsible for migrating valid existing constraints.
 *
 *  Construction geometry, internal alignment geometry and external geometry are ignored.
 */
class SketcherExport OpenGeometryCleanupAnalyzer
{
public:
    static OpenGeometryCleanupPlan analyze(
        const GeoListFacade& geolistfacade,
        double tolerance = Precision::Confusion()
    );
};

}  // namespace Sketcher
