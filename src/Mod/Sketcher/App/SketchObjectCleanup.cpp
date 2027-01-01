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

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <vector>

#include <Geom_BSplineCurve.hxx>
#include <Precision.hxx>

#include <Mod/Part/App/Geometry.h>

#include <App/Expression.h>
#include <App/ObjectIdentifier.h>
#include <App/PropertyExpressionEngine.h>
#include <Base/Tools.h>
#include <Base/Vector3D.h>

#include "GeoEnum.h"
#include "GeometryFacade.h"
#include "OpenGeometryCleanup.h"
#include "SketchObject.h"


namespace Sketcher
{

namespace
{

void copySketchGeometryAttributes(const Part::Geometry* source, Part::Geometry* target)
{
    auto sourceFacade = GeometryFacade::getFacade(source);
    auto targetFacade = GeometryFacade::getFacade(target);
    if (!sourceFacade || !targetFacade) {
        return;
    }

    targetFacade->setConstruction(sourceFacade->getConstruction());
    targetFacade->setBlocked(sourceFacade->getBlocked());
    targetFacade->setGeometryLayerId(sourceFacade->getGeometryLayerId());
    targetFacade->setInternalType(sourceFacade->getInternalType());
}

Part::Geometry* createTrimmedPiece(
    const Part::GeomCurve* curve,
    bool closedCurve,
    double firstParameter,
    double lastParameter
)
{
    // GeomBSplineCurve::Trim() rejects parameters beyond the last knot, while a closed
    // periodic B-spline can have a kept interval that wraps across the seam.
    if (closedCurve && curve->is<Part::GeomBSplineCurve>()
        && lastParameter > curve->getLastParameter()) {
        const auto bspline = static_cast<const Part::GeomBSplineCurve*>(curve);
        const Handle(Geom_BSplineCurve) basis
            = Handle(Geom_BSplineCurve)::DownCast(bspline->handle());
        if (!basis.IsNull()) {
            const Handle(Geom_BSplineCurve) segment
                = Handle(Geom_BSplineCurve)::DownCast(basis->Copy());
            if (!segment.IsNull()) {
                segment->Segment(firstParameter, lastParameter);
                return new Part::GeomBSplineCurve(segment);
            }
        }
    }

    return curve->createArc(firstParameter, lastParameter);
}

bool pointTouchesCurve(
    const Base::Vector3d& point,
    const Part::GeomCurve* curve,
    double tolerance
)
{
    try {
        double parameter = 0.0;
        if (!curve->closestParameter(point, parameter)) {
            return false;
        }
        const Base::Vector3d closestPoint = curve->value(parameter);
        return (closestPoint - point).Length() <= tolerance;
    }
    catch (...) {
        return false;
    }
}

}  // namespace

int SketchObject::removeUnclosedGeometry(DeleteOptions options)
{
    Base::StateLocker lock(managedoperation, true);

    const OpenGeometryCleanupPlan plan
        = OpenGeometryCleanupAnalyzer::analyze(getGeoListFacade());

    int changedCount = 0;
    std::vector<int> deleteIds = plan.deleteGeoIds;
    std::vector<int> internalGeoIdsToDelete;

    // Process trims from highest GeoId downwards. replaceGeometries() keeps the original GeoId for
    // the first piece and appends extra pieces at the end, so original GeoIds stay stable until
    // all trims are applied.
    std::vector<OpenGeometryCleanupTrim> trims = plan.trimActions;
    std::sort(trims.begin(), trims.end(), [](const auto& first, const auto& second) {
        return first.geoId > second.geoId;
    });

    for (const OpenGeometryCleanupTrim& action : trims) {
        const int geoId = action.geoId;
        const Part::Geometry* oldGeometry = getGeometry(geoId);
        const Part::GeomCurve* oldCurve = getGeometry<Part::GeomCurve>(geoId);
        if (!oldGeometry || !oldCurve || action.keptParameterRanges.empty()) {
            continue;
        }

        std::vector<Part::Geometry*> newGeometries;
        newGeometries.reserve(action.keptParameterRanges.size());
        bool creationFailed = false;
        for (const auto& [firstParameter, lastParameter] : action.keptParameterRanges) {
            try {
                std::unique_ptr<Part::Geometry> piece(
                    createTrimmedPiece(oldCurve, action.closedCurve, firstParameter, lastParameter)
                );
                if (!piece) {
                    creationFailed = true;
                    break;
                }
                copySketchGeometryAttributes(oldGeometry, piece.get());
                newGeometries.push_back(piece.release());
            }
            catch (...) {
                creationFailed = true;
                break;
            }
        }

        if (creationFailed || newGeometries.empty()) {
            for (Part::Geometry* geometry : newGeometries) {
                delete geometry;
            }
            continue;
        }

        const int pieceCount = static_cast<int>(newGeometries.size());
        std::vector<int> newIds;
        newIds.reserve(pieceCount);
        newIds.push_back(geoId);
        for (int index = 1; index < pieceCount; ++index) {
            newIds.push_back(getHighestCurveIndex() + index);
        }

        const bool oldIsClosed = action.closedCurve;
        const bool oldIsConic = oldGeometry->isDerivedFrom<Part::GeomConic>()
            || oldGeometry->isDerivedFrom<Part::GeomArcOfConic>();

        const double oldFirst = oldCurve->getFirstParameter();
        const double oldLast = oldCurve->getLastParameter();
        const double parameterTolerance = 1e-8;
        bool keepStart = false;
        bool keepEnd = false;
        if (!oldIsClosed) {
            for (const auto& [firstParameter, lastParameter] : action.keptParameterRanges) {
                if (std::fabs(firstParameter - oldFirst) <= parameterTolerance) {
                    keepStart = true;
                }
                if (std::fabs(lastParameter - oldLast) <= parameterTolerance) {
                    keepEnd = true;
                }
            }
        }

        const auto& allConstraints = Constraints.getValues();
        std::vector<int> oldConstraintIds;
        getConstraintIndices(geoId, oldConstraintIds);

        std::vector<Constraint*> newConstraints;
        std::map<Constraint*, int> newToOldConstraint;
        std::vector<int> constraintIdsToDelete;
        std::vector<const Part::Geometry*> newGeometriesConst(
            newGeometries.begin(),
            newGeometries.end()
        );

        for (int constraintId : oldConstraintIds) {
            const Constraint* constraint = allConstraints[constraintId];
            if (!constraint) {
                continue;
            }

            if (constraint->Type == ConstraintType::InternalAlignment) {
                if (oldIsConic) {
                    if (constraint->Second != newIds.front()) {
                        Constraint* copy = constraint->copy();
                        copy->Second = newIds.front();
                        newConstraints.push_back(copy);
                        newToOldConstraint[copy] = constraintId;
                        constraintIdsToDelete.push_back(constraintId);
                    }
                    // Otherwise the internal alignment still references the same parent GeoId.
                }
                else {
                    const int internalGeoId
                        = constraint->First == geoId ? constraint->Second : constraint->First;
                    if (internalGeoId >= 0 && internalGeoId != geoId) {
                        internalGeoIdsToDelete.push_back(internalGeoId);
                    }
                    constraintIdsToDelete.push_back(constraintId);
                }
                continue;
            }

            if (constraint->Type == ConstraintType::Block) {
                // Every remaining piece stays fixed where the blocked original curve was.
                for (int newId : newIds) {
                    Constraint* copy = constraint->copy();
                    copy->substituteIndex(geoId, newId);
                    newConstraints.push_back(copy);
                    newToOldConstraint[copy] = constraintId;
                }
                constraintIdsToDelete.push_back(constraintId);
                continue;
            }

            const bool involvesStart
                = constraint->involvesGeoIdAndPosId(geoId, PointPos::start);
            const bool involvesEnd = constraint->involvesGeoIdAndPosId(geoId, PointPos::end);
            const bool involvesMid = constraint->involvesGeoIdAndPosId(geoId, PointPos::mid);
            const bool involvesWhole = constraint->involvesGeoIdAndPosId(geoId, PointPos::none);

            if ((involvesStart && !keepStart) || (involvesEnd && !keepEnd)) {
                constraintIdsToDelete.push_back(constraintId);
                continue;
            }

            if ((involvesStart || involvesEnd) && !involvesWhole) {
                // Start constraints stay on the original GeoId (first piece). Kept end constraints
                // either stay on the original GeoId (single piece) or are transferred below.
                continue;
            }

            if (involvesMid && !oldIsConic) {
                constraintIdsToDelete.push_back(constraintId);
                continue;
            }

            if (involvesMid && oldIsConic && !involvesWhole) {
                // The center of conics is preserved on the first piece (same GeoId).
                continue;
            }

            if (involvesWhole) {
                const std::size_t before = newConstraints.size();
                deriveConstraintsForPieces(
                    geoId,
                    newIds,
                    newGeometriesConst,
                    constraint,
                    newConstraints,
                    false
                );
                for (std::size_t index = before; index < newConstraints.size(); ++index) {
                    newToOldConstraint[newConstraints[index]] = constraintId;
                }
                constraintIdsToDelete.push_back(constraintId);
                continue;
            }

            constraintIdsToDelete.push_back(constraintId);
        }

        std::map<Constraint*, std::shared_ptr<App::Expression>> expressionBackup;
        const int constraintCountBefore = Constraints.getSize();
        for (const auto& [newConstraint, oldConstraintId] : newToOldConstraint) {
            if (oldConstraintId >= 0 && oldConstraintId < constraintCountBefore) {
                auto expressionInfo = getExpression(Constraints.createPath(oldConstraintId));
                if (expressionInfo.expression) {
                    expressionBackup[newConstraint]
                        = std::shared_ptr<App::Expression>(expressionInfo.expression->copy());
                }
            }
        }

        if (!constraintIdsToDelete.empty()) {
            std::sort(constraintIdsToDelete.begin(), constraintIdsToDelete.end());
            constraintIdsToDelete.erase(
                std::unique(constraintIdsToDelete.begin(), constraintIdsToDelete.end()),
                constraintIdsToDelete.end()
            );
            delConstraints(constraintIdsToDelete, DeleteOption::NoSolve);
        }

        // For a multi-piece result the original end now lives on the last piece. Preserved end
        // constraints are redirected without adding any new constraints.
        if (!oldIsClosed && keepEnd && pieceCount > 1) {
            transferConstraints(geoId, PointPos::end, newIds.back(), PointPos::end, true);
        }

        replaceGeometries({geoId}, newGeometries);

        if (!newConstraints.empty()) {
            const int lastAddedIndex = addConstraints(newConstraints);
            const int firstAddedIndex
                = lastAddedIndex - static_cast<int>(newConstraints.size()) + 1;
            for (std::size_t index = 0; index < newConstraints.size(); ++index) {
                const auto found = expressionBackup.find(newConstraints[index]);
                if (found != expressionBackup.end()) {
                    setExpression(
                        Constraints.createPath(firstAddedIndex + static_cast<int>(index)),
                        found->second
                    );
                }
            }
        }

        for (Constraint* constraint : newConstraints) {
            delete constraint;
        }

        ++changedCount;
    }

    for (int internalGeoId : internalGeoIdsToDelete) {
        deleteIds.push_back(internalGeoId);
    }

    if (!deleteIds.empty()) {
        deleteIds.erase(
            std::remove_if(
                deleteIds.begin(),
                deleteIds.end(),
                [this](int geoId) { return geoId < 0 || geoId >= Geometry.getSize(); }
            ),
            deleteIds.end()
        );
        std::sort(deleteIds.begin(), deleteIds.end());
        deleteIds.erase(std::unique(deleteIds.begin(), deleteIds.end()), deleteIds.end());
        if (!deleteIds.empty()) {
            delGeometries(deleteIds, DeleteOption::NoSolve);
        }
    }

    changedCount += static_cast<int>(plan.deleteGeoIds.size());

    // Delete Point geometries that are not referenced by any constraint and do not touch any
    // remaining curve geometry. Construction points and internal alignment points are ignored.
    std::vector<int> isolatedPointIds;
    const auto& geometries = Geometry.getValues();
    for (int index = 0; index < static_cast<int>(geometries.size()); ++index) {
        const Part::Geometry* geometry = geometries[index];
        if (!geometry || !geometry->is<Part::GeomPoint>()) {
            continue;
        }

        auto facade = GeometryFacade::getFacade(geometry);
        if (!facade || facade->getConstruction() || facade->isInternalAligned()) {
            continue;
        }

        bool referenced = false;
        for (const Constraint* constraint : Constraints.getValues()) {
            if (constraint && constraint->involvesGeoId(index)) {
                referenced = true;
                break;
            }
        }
        if (referenced) {
            continue;
        }

        const Base::Vector3d point = getPoint(geometry, PointPos::start);
        bool touchesGeometry = false;
        for (int otherIndex = 0; otherIndex < static_cast<int>(geometries.size()); ++otherIndex) {
            if (otherIndex == index) {
                continue;
            }
            const Part::Geometry* otherGeometry = geometries[otherIndex];
            if (!otherGeometry) {
                continue;
            }
            auto otherFacade = GeometryFacade::getFacade(otherGeometry);
            if (otherFacade && otherFacade->isInternalAligned()) {
                continue;
            }
            if (!otherGeometry->isDerivedFrom<Part::GeomCurve>()) {
                continue;
            }
            if (pointTouchesCurve(
                    point,
                    static_cast<const Part::GeomCurve*>(otherGeometry),
                    Precision::Confusion()
                )) {
                touchesGeometry = true;
                break;
            }
        }

        if (!touchesGeometry) {
            isolatedPointIds.push_back(index);
        }
    }

    if (!isolatedPointIds.empty()) {
        changedCount += static_cast<int>(isolatedPointIds.size());
        delGeometries(isolatedPointIds, DeleteOption::NoSolve);
    }

    if (changedCount > 0 && noRecomputes && !options.testFlag(DeleteOption::NoSolve)) {
        solve(options.testFlag(DeleteOption::UpdateGeometry));
    }

    return changedCount;
}

}  // namespace Sketcher
