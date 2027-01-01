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
#include <cstdint>
#include <functional>
#include <numeric>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

#include <GeomAPI.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <Geom2dAPI_InterCurveCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Geometry.hxx>
#include <IntRes2d_IntersectionSegment.hxx>
#include <Precision.hxx>
#include <gp.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt2d.hxx>

#include <Base/Exception.h>
#include <Base/Precision.h>
#include <Base/Vector3D.h>
#include <Mod/Part/App/Geometry.h>

#include "GeoList.h"
#include "OpenGeometryCleanup.h"


namespace Sketcher
{

namespace
{

constexpr double kParamTolerance = 1e-8;
constexpr int kCurveSamples = 16;

bool isClosedCurve(const Part::Geometry* geometry)
{
    return geometry->is<Part::GeomCircle>() || geometry->is<Part::GeomEllipse>()
        || (geometry->is<Part::GeomBSplineCurve>()
            && static_cast<const Part::GeomBSplineCurve*>(geometry)->isPeriodic());
}

struct CurveData
{
    int geoId = -1;
    const Part::Geometry* geometry = nullptr;
    const Part::GeomCurve* curve = nullptr;
    Handle(Geom_Curve) curve3d;
    Handle(Geom2d_Curve) curve2d;
    bool closed = false;
    double first = 0.0;
    double last = 0.0;
    double period = 0.0;
    std::vector<double> splitParams;
    bool unsplitClosed = false;
};

struct Edge
{
    int curveIndex = -1;
    double paramStart = 0.0;
    double paramEnd = 0.0;
    double evalStart = 0.0;
    double evalEnd = 0.0;
    Base::Vector3d startPoint;
    Base::Vector3d endPoint;
    double length = 0.0;
    int startVertex = -1;
    int endVertex = -1;
    bool duplicate = false;
    bool kept = false;
};

struct Face
{
    std::vector<int> halfEdges;
    std::vector<int> edges;
    std::vector<int> vertices;
    double perimeter = 0.0;
    double area = 0.0;
};

struct CellKey
{
    std::int64_t x;
    std::int64_t y;

    bool operator==(const CellKey& other) const
    {
        return x == other.x && y == other.y;
    }
};

struct CellKeyHash
{
    std::size_t operator()(const CellKey& key) const noexcept
    {
        const auto hasher = std::hash<std::int64_t>();
        const std::size_t hx = hasher(key.x);
        const std::size_t hy = hasher(key.y);
        return hx ^ (hy + 0x9e3779b97f4a7c15ULL + (hx << 6) + (hx >> 2));
    }
};

double normalizeClosedParameter(const CurveData& curve, double parameter)
{
    if (!curve.closed || curve.period <= 0.0) {
        return parameter;
    }

    double relative = std::fmod(parameter - curve.first, curve.period);
    if (relative < 0.0) {
        relative += curve.period;
    }
    if (relative >= curve.period) {
        relative = 0.0;
    }
    return curve.first + relative;
}

Base::Vector3d evaluatePoint(const CurveData& curve, double parameter)
{
    if (curve.closed) {
        parameter = normalizeClosedParameter(curve, parameter);
    }
    return curve.curve->value(parameter);
}

Base::Vector3d pointAlong(const CurveData& curve, const Edge& edge, double fraction)
{
    const double parameter = edge.paramStart + fraction * (edge.paramEnd - edge.paramStart);
    return evaluatePoint(curve, parameter);
}

double curveLength(const CurveData& curve, double first, double last)
{
    try {
        if (!curve.closed) {
            return curve.curve->length(first, last);
        }

        if (last <= curve.last) {
            return curve.curve->length(first, last);
        }

        // Wrapping interval: integrate in two pieces inside the parameter range.
        double length = 0.0;
        if (first < curve.last - kParamTolerance) {
            length += curve.curve->length(first, curve.last);
        }
        const double wrappedEnd = last - curve.period;
        if (wrappedEnd > curve.first + kParamTolerance) {
            length += curve.curve->length(curve.first, wrappedEnd);
        }
        return length;
    }
    catch (...) {
        return (evaluatePoint(curve, last) - evaluatePoint(curve, first)).Length();
    }
}

void collectParametersForPoint(
    const CurveData& curve,
    const gp_Pnt2d& point2d,
    double tolerance,
    std::vector<double>& parameters
)
{
    const Base::Vector3d point3d(point2d.X(), point2d.Y(), 0.0);
    const gp_Pnt point3(point3d.x, point3d.y, point3d.z);

    auto addCandidate = [&](double candidate) {
        if (curve.closed) {
            candidate = normalizeClosedParameter(curve, candidate);
        }
        else {
            candidate = std::clamp(candidate, curve.first, curve.last);
        }

        try {
            const Base::Vector3d onCurve = evaluatePoint(curve, candidate);
            if ((onCurve - point3d).Length() <= tolerance) {
                parameters.push_back(candidate);
            }
        }
        catch (...) {
            // Ignore a parameter evaluation that is not on the curve.
        }
    };

    try {
        GeomAPI_ProjectPointOnCurve projector(point3, curve.curve3d);
        for (int index = 1; index <= projector.NbPoints(); ++index) {
            addCandidate(projector.Parameter(index));
        }
    }
    catch (...) {
        // Fall back to the Part curve projection below.
    }

    if (parameters.empty()) {
        try {
            double candidate = 0.0;
            if (curve.curve->closestParameter(point3d, candidate)) {
                addCandidate(candidate);
            }
        }
        catch (...) {
            // A degenerate curve yields no projection.
        }
    }
}

void recordSplitParameter(CurveData& curve, double parameter)
{
    if (!curve.closed) {
        if (parameter > curve.first + kParamTolerance
            && parameter < curve.last - kParamTolerance) {
            curve.splitParams.push_back(parameter);
        }
        return;
    }

    double normalized = normalizeClosedParameter(curve, parameter);
    if (curve.last - normalized <= kParamTolerance) {
        normalized = curve.first;
    }
    curve.splitParams.push_back(normalized);
}

void sortAndUniqueParameters(std::vector<double>& parameters)
{
    if (parameters.empty()) {
        return;
    }

    std::sort(parameters.begin(), parameters.end());
    std::vector<double> unique;
    unique.reserve(parameters.size());
    for (double parameter : parameters) {
        if (unique.empty() || std::fabs(parameter - unique.back()) > kParamTolerance) {
            unique.push_back(parameter);
        }
    }
    parameters = std::move(unique);
}

bool edgesCoincide(
    const CurveData& firstCurve,
    const Edge& first,
    const CurveData& secondCurve,
    const Edge& second,
    double tolerance
)
{
    const double fractions[] = {0.25, 0.5, 0.75};
    bool sameDirection = true;
    bool oppositeDirection = true;

    for (double fraction : fractions) {
        const Base::Vector3d firstPoint = pointAlong(firstCurve, first, fraction);
        const Base::Vector3d secondPoint = pointAlong(secondCurve, second, fraction);
        const Base::Vector3d secondReverse = pointAlong(secondCurve, second, 1.0 - fraction);

        if ((firstPoint - secondPoint).Length() > tolerance) {
            sameDirection = false;
        }
        if ((firstPoint - secondReverse).Length() > tolerance) {
            oppositeDirection = false;
        }
        if (!sameDirection && !oppositeDirection) {
            return false;
        }
    }

    return sameDirection || oppositeDirection;
}

}  // namespace

OpenGeometryCleanupPlan OpenGeometryCleanupAnalyzer::analyze(
    const GeoListFacade& geolistfacade,
    double tolerance
)
{
    OpenGeometryCleanupPlan plan;
    tolerance = std::max(tolerance, Precision::Confusion());
    const double projectionTolerance = tolerance;
    const gp_Pln sketchPlane {gp::XOY()};

    std::vector<CurveData> curves;
    curves.reserve(geolistfacade.geomlist.size());

    for (std::size_t index = 0; index < geolistfacade.geomlist.size(); ++index) {
        const int geoId = geolistfacade.getGeoIdFromGeomListIndex(static_cast<int>(index));
        if (geoId < 0) {
            continue;
        }

        const GeometryFacade* facade = geolistfacade.getGeometryFacadeFromGeoId(geoId);
        if (!facade || facade->getConstruction() || facade->isInternalAligned()) {
            continue;
        }

        const Part::Geometry* geometry = facade->getGeometry();
        if (!geometry || !geometry->isDerivedFrom<Part::GeomCurve>()) {
            continue;
        }

        Handle(Geom_Curve) curve3d = Handle(Geom_Curve)::DownCast(geometry->handle());
        if (curve3d.IsNull()) {
            continue;
        }

        Handle(Geom2d_Curve) curve2d;
        try {
            curve2d = GeomAPI::To2d(curve3d, sketchPlane);
        }
        catch (...) {
            continue;
        }
        if (curve2d.IsNull()) {
            continue;
        }

        CurveData curve;
        curve.geoId = geoId;
        curve.geometry = geometry;
        curve.curve = static_cast<const Part::GeomCurve*>(geometry);
        curve.curve3d = curve3d;
        curve.curve2d = curve2d;
        curve.closed = isClosedCurve(geometry);
        try {
            curve.first = curve.curve->getFirstParameter();
            curve.last = curve.curve->getLastParameter();
        }
        catch (...) {
            continue;
        }
        curve.period = curve.closed ? curve.last - curve.first : 0.0;
        if (curve.closed && curve.period <= 0.0) {
            curve.closed = false;
        }
        curves.push_back(std::move(curve));
    }

    if (curves.empty()) {
        return plan;
    }

    // Collect all pairwise intersections (including endpoint contacts and overlapping segments).
    const int curveCount = static_cast<int>(curves.size());
    for (int firstIndex = 0; firstIndex < curveCount; ++firstIndex) {
        for (int secondIndex = firstIndex + 1; secondIndex < curveCount; ++secondIndex) {
            CurveData& firstCurve = curves[firstIndex];
            CurveData& secondCurve = curves[secondIndex];

            std::vector<gp_Pnt2d> candidatePoints;

            try {
                Geom2dAPI_InterCurveCurve intersector;
                intersector.Init(firstCurve.curve2d, secondCurve.curve2d, tolerance);

                for (int pointIndex = 1; pointIndex <= intersector.NbPoints(); ++pointIndex) {
                    candidatePoints.push_back(intersector.Point(pointIndex));
                }

                const auto& geometricIntersector = intersector.Intersector();
                for (int segmentIndex = 1; segmentIndex <= geometricIntersector.NbSegments();
                     ++segmentIndex) {
                    const IntRes2d_IntersectionSegment& segment
                        = geometricIntersector.Segment(segmentIndex);
                    if (segment.HasFirstPoint()) {
                        candidatePoints.push_back(segment.FirstPoint().Value());
                    }
                    if (segment.HasLastPoint()) {
                        candidatePoints.push_back(segment.LastPoint().Value());
                    }
                }
            }
            catch (...) {
                // Keep endpoint contact detection below as a fallback.
            }

            // OCCT's intersector can miss tangential endpoint contacts; add curve endpoints
            // explicitly and let the projection checks decide whether they lie on both curves.
            for (const CurveData* curve : {&firstCurve, &secondCurve}) {
                try {
                    const Base::Vector3d start = evaluatePoint(*curve, curve->first);
                    const Base::Vector3d end = evaluatePoint(*curve, curve->last);
                    candidatePoints.emplace_back(start.x, start.y);
                    candidatePoints.emplace_back(end.x, end.y);
                }
                catch (...) {
                    // Ignore degenerate endpoint evaluation.
                }
            }

            for (const gp_Pnt2d& point : candidatePoints) {
                std::vector<double> firstParameters;
                collectParametersForPoint(
                    firstCurve,
                    point,
                    projectionTolerance,
                    firstParameters
                );
                if (firstParameters.empty()) {
                    continue;
                }

                std::vector<double> secondParameters;
                collectParametersForPoint(
                    secondCurve,
                    point,
                    projectionTolerance,
                    secondParameters
                );
                if (secondParameters.empty()) {
                    continue;
                }

                for (double parameter : firstParameters) {
                    recordSplitParameter(firstCurve, parameter);
                }
                for (double parameter : secondParameters) {
                    recordSplitParameter(secondCurve, parameter);
                }
            }
        }
    }

    // Self-intersections of a single curve also create graph vertices.
    for (CurveData& curve : curves) {
        std::vector<gp_Pnt2d> candidatePoints;
        try {
            Geom2dAPI_InterCurveCurve selfIntersector(curve.curve2d, tolerance);
            for (int pointIndex = 1; pointIndex <= selfIntersector.NbPoints(); ++pointIndex) {
                candidatePoints.push_back(selfIntersector.Point(pointIndex));
            }

            const auto& geometricIntersector = selfIntersector.Intersector();
            for (int segmentIndex = 1; segmentIndex <= geometricIntersector.NbSegments();
                 ++segmentIndex) {
                const IntRes2d_IntersectionSegment& segment
                    = geometricIntersector.Segment(segmentIndex);
                if (segment.HasFirstPoint()) {
                    candidatePoints.push_back(segment.FirstPoint().Value());
                }
                if (segment.HasLastPoint()) {
                    candidatePoints.push_back(segment.LastPoint().Value());
                }
            }
        }
        catch (...) {
            // Not every curve type supports self-intersection analysis.
        }

        // Add the curve endpoints so that an endpoint touching the curve interior is detected even
        // if OCCT misses endpoint self-contacts.
        try {
            const Base::Vector3d start = evaluatePoint(curve, curve.first);
            const Base::Vector3d end = evaluatePoint(curve, curve.last);
            candidatePoints.emplace_back(start.x, start.y);
            candidatePoints.emplace_back(end.x, end.y);
        }
        catch (...) {
            // Ignore degenerate endpoint evaluation.
        }

        for (const gp_Pnt2d& point : candidatePoints) {
            std::vector<double> parameters;
            collectParametersForPoint(curve, point, projectionTolerance, parameters);
            if (parameters.size() < 2) {
                continue;
            }

            std::sort(parameters.begin(), parameters.end());
            std::vector<double> distinct;
            for (double parameter : parameters) {
                if (distinct.empty()
                    || std::fabs(parameter - distinct.back()) > kParamTolerance) {
                    distinct.push_back(parameter);
                }
            }
            if (distinct.size() < 2) {
                continue;
            }

            for (double parameter : distinct) {
                recordSplitParameter(curve, parameter);
            }
        }
    }

    for (CurveData& curve : curves) {
        sortAndUniqueParameters(curve.splitParams);
    }

    // Build curve pieces.
    std::vector<Edge> edges;
    for (int curveIndex = 0; curveIndex < curveCount; ++curveIndex) {
        CurveData& curve = curves[curveIndex];

        if (curve.closed) {
            if (curve.splitParams.size() < 2) {
                curve.unsplitClosed = true;
                continue;
            }

            const std::vector<double>& params = curve.splitParams;
            const int count = static_cast<int>(params.size());
            for (int index = 0; index < count; ++index) {
                Edge edge;
                edge.curveIndex = curveIndex;
                edge.paramStart = params[index];
                edge.evalStart = params[index];
                if (index + 1 < count) {
                    edge.paramEnd = params[index + 1];
                    edge.evalEnd = params[index + 1];
                }
                else {
                    edge.paramEnd = params[0] + curve.period;
                    edge.evalEnd = params[0];
                }

                edge.length = curveLength(curve, edge.paramStart, edge.paramEnd);
                if (edge.length <= tolerance) {
                    continue;
                }
                edge.startPoint = evaluatePoint(curve, edge.evalStart);
                edge.endPoint = evaluatePoint(curve, edge.evalEnd);
                edges.push_back(std::move(edge));
            }
            continue;
        }

        std::vector<double> params;
        params.reserve(curve.splitParams.size() + 2);
        params.push_back(curve.first);
        params.insert(params.end(), curve.splitParams.begin(), curve.splitParams.end());
        params.push_back(curve.last);

        for (std::size_t index = 0; index + 1 < params.size(); ++index) {
            const double firstParam = params[index];
            const double lastParam = params[index + 1];
            if (lastParam - firstParam <= kParamTolerance) {
                continue;
            }

            Edge edge;
            edge.curveIndex = curveIndex;
            edge.paramStart = firstParam;
            edge.paramEnd = lastParam;
            edge.evalStart = firstParam;
            edge.evalEnd = lastParam;
            edge.length = curveLength(curve, firstParam, lastParam);
            if (edge.length <= tolerance) {
                continue;
            }
            edge.startPoint = evaluatePoint(curve, firstParam);
            edge.endPoint = evaluatePoint(curve, lastParam);
            edges.push_back(std::move(edge));
        }
    }

    // Cluster edge endpoints into graph vertices.
    const int edgeCount = static_cast<int>(edges.size());
    const int endpointCount = edgeCount * 2;
    std::vector<Base::Vector3d> endpointPositions(endpointCount);
    for (int edgeIndex = 0; edgeIndex < edgeCount; ++edgeIndex) {
        endpointPositions[2 * edgeIndex] = edges[edgeIndex].startPoint;
        endpointPositions[2 * edgeIndex + 1] = edges[edgeIndex].endPoint;
    }

    std::vector<int> parent(endpointCount);
    std::iota(parent.begin(), parent.end(), 0);

    auto findRoot = [&parent](int element) {
        int root = element;
        while (parent[root] != root) {
            root = parent[root];
        }
        while (parent[element] != root) {
            const int next = parent[element];
            parent[element] = root;
            element = next;
        }
        return root;
    };

    auto unite = [&parent, &findRoot](int first, int second) {
        const int firstRoot = findRoot(first);
        const int secondRoot = findRoot(second);
        if (firstRoot != secondRoot) {
            parent[secondRoot] = firstRoot;
        }
    };

    const double toleranceSquared = tolerance * tolerance;
    auto cellKey = [tolerance](const Base::Vector3d& point) {
        return CellKey {
            static_cast<std::int64_t>(std::floor(point.x / tolerance)),
            static_cast<std::int64_t>(std::floor(point.y / tolerance)),
        };
    };

    std::unordered_map<CellKey, std::vector<int>, CellKeyHash> grid;
    grid.reserve(static_cast<std::size_t>(std::max(1, endpointCount)) * 2);

    for (int endpoint = 0; endpoint < endpointCount; ++endpoint) {
        const Base::Vector3d& position = endpointPositions[endpoint];
        const CellKey key = cellKey(position);
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                const auto found = grid.find(CellKey {key.x + dx, key.y + dy});
                if (found == grid.end()) {
                    continue;
                }
                for (int other : found->second) {
                    const Base::Vector3d& otherPosition = endpointPositions[other];
                    const double deltaX = position.x - otherPosition.x;
                    const double deltaY = position.y - otherPosition.y;
                    if (deltaX * deltaX + deltaY * deltaY <= toleranceSquared) {
                        unite(endpoint, other);
                    }
                }
            }
        }
        grid[key].push_back(endpoint);
    }

    std::vector<int> rootToVertex(endpointCount, -1);
    std::vector<Base::Vector3d> vertexPositions;
    for (int endpoint = 0; endpoint < endpointCount; ++endpoint) {
        const int root = findRoot(endpoint);
        if (rootToVertex[root] == -1) {
            rootToVertex[root] = static_cast<int>(vertexPositions.size());
            vertexPositions.push_back(endpointPositions[endpoint]);
        }
    }

    int vertexCount = static_cast<int>(vertexPositions.size());
    for (int edgeIndex = 0; edgeIndex < edgeCount; ++edgeIndex) {
        edges[edgeIndex].startVertex
            = rootToVertex[findRoot(2 * edgeIndex)];
        edges[edgeIndex].endVertex
            = rootToVertex[findRoot(2 * edgeIndex + 1)];
    }

    // Remove coincident/duplicate edges deterministically (keep the first one).
    for (int firstIndex = 0; firstIndex < edgeCount; ++firstIndex) {
        if (edges[firstIndex].duplicate) {
            continue;
        }
        for (int secondIndex = firstIndex + 1; secondIndex < edgeCount; ++secondIndex) {
            if (edges[secondIndex].duplicate) {
                continue;
            }
            const int firstStart = edges[firstIndex].startVertex;
            const int firstEnd = edges[firstIndex].endVertex;
            const int secondStart = edges[secondIndex].startVertex;
            const int secondEnd = edges[secondIndex].endVertex;
            const bool sameOrder = firstStart == secondStart && firstEnd == secondEnd;
            const bool reverseOrder = firstStart == secondEnd && firstEnd == secondStart;
            if (!sameOrder && !reverseOrder) {
                continue;
            }

            if (edgesCoincide(
                    curves[edges[firstIndex].curveIndex],
                    edges[firstIndex],
                    curves[edges[secondIndex].curveIndex],
                    edges[secondIndex],
                    projectionTolerance
                )) {
                edges[secondIndex].duplicate = true;
            }
        }
    }

    // Find bridge edges (dangling branches) and exclude them before face extraction.
    std::vector<std::vector<std::pair<int, int>>> graphAdjacency(vertexCount);
    for (int edgeIndex = 0; edgeIndex < edgeCount; ++edgeIndex) {
        if (edges[edgeIndex].duplicate) {
            continue;
        }
        const Edge& edge = edges[edgeIndex];
        graphAdjacency[edge.startVertex].emplace_back(edge.endVertex, edgeIndex);
        if (edge.endVertex != edge.startVertex) {
            graphAdjacency[edge.endVertex].emplace_back(edge.startVertex, edgeIndex);
        }
        else {
            graphAdjacency[edge.startVertex].emplace_back(edge.startVertex, edgeIndex);
        }
    }

    std::vector<int> discovery(vertexCount, -1);
    std::vector<int> low(vertexCount, 0);
    std::vector<char> isBridge(edgeCount, false);
    int discoveryTimer = 0;

    std::function<void(int, int)> bridgeDfs = [&](int vertex, int parentEdge) {
        discovery[vertex] = low[vertex] = discoveryTimer++;
        for (const auto& [neighbor, edgeIndex] : graphAdjacency[vertex]) {
            if (edgeIndex == parentEdge) {
                continue;
            }
            if (discovery[neighbor] == -1) {
                bridgeDfs(neighbor, edgeIndex);
                low[vertex] = std::min(low[vertex], low[neighbor]);
                if (low[neighbor] > discovery[vertex]) {
                    isBridge[edgeIndex] = true;
                }
            }
            else {
                low[vertex] = std::min(low[vertex], discovery[neighbor]);
            }
        }
    };

    for (int vertex = 0; vertex < vertexCount; ++vertex) {
        if (discovery[vertex] == -1) {
            bridgeDfs(vertex, -1);
        }
    }

    // Build the graph of unique, non-bridge edges.
    struct HalfEdge
    {
        int edgeIndex = -1;
        int fromVertex = -1;
        int toVertex = -1;
        double angle = 0.0;
    };

    std::vector<HalfEdge> halfEdges;
    std::vector<std::vector<int>> outgoing(vertexCount);

    auto edgeDirection = [&curves, &edges](const Edge& edge, bool atStart) {
        Base::Vector3d direction;
        try {
            const Base::Vector3d base = atStart ? edge.startPoint : edge.endPoint;
            Base::Vector3d sample
                = atStart ? pointAlong(curves[edge.curveIndex], edge, 0.001)
                          : pointAlong(curves[edge.curveIndex], edge, 0.999);
            direction = sample - base;
            if (direction.Length() <= 1e-12) {
                sample = atStart ? pointAlong(curves[edge.curveIndex], edge, 0.01)
                                 : pointAlong(curves[edge.curveIndex], edge, 0.99);
                direction = sample - base;
            }
            if (direction.Length() <= 1e-12) {
                direction = atStart ? edge.endPoint - edge.startPoint
                                    : edge.startPoint - edge.endPoint;
            }
        }
        catch (...) {
            direction = atStart ? edge.endPoint - edge.startPoint
                                : edge.startPoint - edge.endPoint;
        }

        return direction;
    };

    for (int edgeIndex = 0; edgeIndex < edgeCount; ++edgeIndex) {
        if (edges[edgeIndex].duplicate || isBridge[edgeIndex]) {
            continue;
        }
        const Edge& edge = edges[edgeIndex];
        const Base::Vector3d startDirection = edgeDirection(edge, true);
        const Base::Vector3d endDirection = edgeDirection(edge, false);

        const int forwardId = static_cast<int>(halfEdges.size());
        HalfEdge forward;
        forward.edgeIndex = edgeIndex;
        forward.fromVertex = edge.startVertex;
        forward.toVertex = edge.endVertex;
        forward.angle = std::atan2(startDirection.y, startDirection.x);
        halfEdges.push_back(forward);

        HalfEdge reverse;
        reverse.edgeIndex = edgeIndex;
        reverse.fromVertex = edge.endVertex;
        reverse.toVertex = edge.startVertex;
        reverse.angle = std::atan2(endDirection.y, endDirection.x);
        halfEdges.push_back(reverse);

        outgoing[edge.startVertex].push_back(forwardId);
        outgoing[edge.endVertex].push_back(forwardId + 1);
    }

    for (auto& list : outgoing) {
        std::sort(list.begin(), list.end(), [&halfEdges](int first, int second) {
            if (halfEdges[first].angle != halfEdges[second].angle) {
                return halfEdges[first].angle < halfEdges[second].angle;
            }
            return first < second;
        });
    }

    std::vector<int> positionInOutgoing(halfEdges.size(), -1);
    for (int vertex = 0; vertex < vertexCount; ++vertex) {
        for (std::size_t position = 0; position < outgoing[vertex].size(); ++position) {
            positionInOutgoing[outgoing[vertex][position]] = static_cast<int>(position);
        }
    }

    // Traverse all faces of the planar graph.
    std::vector<char> visited(halfEdges.size(), false);
    std::vector<Face> faces;

    for (std::size_t startHalfEdge = 0; startHalfEdge < halfEdges.size(); ++startHalfEdge) {
        if (visited[startHalfEdge]) {
            continue;
        }

        Face face;
        int current = static_cast<int>(startHalfEdge);
        std::size_t guard = 0;
        bool hasPreviousPoint = false;
        Base::Vector3d firstPoint;
        Base::Vector3d previousPoint;

        auto appendPoint = [&face, &firstPoint, &previousPoint, &hasPreviousPoint](
                               const Base::Vector3d& point) {
            if (!hasPreviousPoint) {
                firstPoint = point;
                previousPoint = point;
                hasPreviousPoint = true;
                return;
            }
            face.area += 0.5
                * (previousPoint.x * point.y - point.x * previousPoint.y);
            previousPoint = point;
        };

        do {
            if (current < 0 || current >= static_cast<int>(halfEdges.size())
                || visited[current]) {
                break;
            }
            visited[current] = true;
            face.halfEdges.push_back(current);

            const HalfEdge& halfEdge = halfEdges[current];
            const Edge& edge = edges[halfEdge.edgeIndex];
            const bool forward = (current % 2 == 0);
            face.perimeter += edge.length;
            face.edges.push_back(halfEdge.edgeIndex);

            for (int sample = 0; sample <= kCurveSamples; ++sample) {
                double fraction = static_cast<double>(sample) / kCurveSamples;
                if (!forward) {
                    fraction = 1.0 - fraction;
                }
                appendPoint(pointAlong(curves[edge.curveIndex], edge, fraction));
            }

            const int twin = current ^ 1;
            const int targetVertex = halfEdge.toVertex;
            const auto& list = outgoing[targetVertex];
            const int position = positionInOutgoing[twin];
            if (list.empty() || position < 0) {
                break;
            }
            const int nextPosition
                = (position - 1 + static_cast<int>(list.size())) % static_cast<int>(list.size());
            current = list[nextPosition];

            if (current == static_cast<int>(startHalfEdge)) {
                break;
            }
            if (++guard > halfEdges.size() * 2) {
                break;
            }
        } while (true);

        if (face.halfEdges.empty()) {
            continue;
        }

        // Close the polygon back to its first sampled point.
        if (hasPreviousPoint) {
            face.area += 0.5
                * (previousPoint.x * firstPoint.y - firstPoint.x * previousPoint.y);
        }

        std::sort(face.edges.begin(), face.edges.end());
        face.edges.erase(std::unique(face.edges.begin(), face.edges.end()), face.edges.end());

        for (int halfEdgeIndex : face.halfEdges) {
            face.vertices.push_back(halfEdges[halfEdgeIndex].fromVertex);
        }
        std::sort(face.vertices.begin(), face.vertices.end());
        face.vertices.erase(
            std::unique(face.vertices.begin(), face.vertices.end()),
            face.vertices.end()
        );

        faces.push_back(std::move(face));
    }

    // Bounded faces are traversed counter-clockwise and have positive signed area.
    const double areaTolerance = tolerance * tolerance;
    std::vector<int> boundedFaces;
    for (int faceIndex = 0; faceIndex < static_cast<int>(faces.size()); ++faceIndex) {
        if (faces[faceIndex].area > areaTolerance) {
            boundedFaces.push_back(faceIndex);
        }
    }

    std::sort(
        boundedFaces.begin(),
        boundedFaces.end(),
        [&faces](int firstIndex, int secondIndex) {
            const Face& first = faces[firstIndex];
            const Face& second = faces[secondIndex];
            if (first.perimeter != second.perimeter) {
                return first.perimeter > second.perimeter;
            }
            if (first.edges != second.edges) {
                return first.edges < second.edges;
            }
            return first.halfEdges < second.halfEdges;
        }
    );

    // Keep larger closed regions and reject regions sharing edges with kept regions.
    std::vector<char> edgeOwned(edgeCount, false);
    std::vector<char> vertexUsed(vertexCount, false);

    for (int faceIndex : boundedFaces) {
        const Face& face = faces[faceIndex];
        bool conflicts = false;
        for (int edgeIndex : face.edges) {
            if (edgeOwned[edgeIndex]) {
                conflicts = true;
                break;
            }
        }
        if (conflicts) {
            continue;
        }

        int sharedVertices = 0;
        for (int vertex : face.vertices) {
            if (vertexUsed[vertex]) {
                ++sharedVertices;
            }
        }
        if (sharedVertices >= 2) {
            continue;
        }

        for (int edgeIndex : face.edges) {
            edgeOwned[edgeIndex] = true;
            edges[edgeIndex].kept = true;
        }
        for (int vertex : face.vertices) {
            vertexUsed[vertex] = true;
        }
    }

    // Translate kept edge intervals back into per-curve trim/delete actions.
    std::vector<std::vector<int>> curveEdges(curveCount);
    for (int edgeIndex = 0; edgeIndex < edgeCount; ++edgeIndex) {
        curveEdges[edges[edgeIndex].curveIndex].push_back(edgeIndex);
    }

    for (int curveIndex = 0; curveIndex < curveCount; ++curveIndex) {
        const CurveData& curve = curves[curveIndex];
        if (curve.unsplitClosed) {
            continue;
        }

        const std::vector<int>& indices = curveEdges[curveIndex];
        if (indices.empty()) {
            plan.deleteGeoIds.push_back(curve.geoId);
            continue;
        }

        int keptCount = 0;
        for (int edgeIndex : indices) {
            if (edges[edgeIndex].kept) {
                ++keptCount;
            }
        }

        if (keptCount == static_cast<int>(indices.size())) {
            continue;
        }
        if (keptCount == 0) {
            plan.deleteGeoIds.push_back(curve.geoId);
            continue;
        }

        std::vector<std::pair<double, double>> intervals;
        for (int edgeIndex : indices) {
            if (!edges[edgeIndex].kept) {
                continue;
            }
            intervals.emplace_back(edges[edgeIndex].paramStart, edges[edgeIndex].paramEnd);
        }
        std::sort(intervals.begin(), intervals.end());

        std::vector<std::pair<double, double>> merged;
        for (const auto& interval : intervals) {
            if (!merged.empty()
                && std::fabs(interval.first - merged.back().second) <= kParamTolerance) {
                merged.back().second = interval.second;
            }
            else {
                merged.push_back(interval);
            }
        }

        if (curve.closed && merged.size() >= 2) {
            const double firstStart = merged.front().first;
            const double lastEnd = merged.back().second;
            if (std::fabs((lastEnd - curve.period) - firstStart) <= kParamTolerance) {
                const double wrapStart = merged.back().first;
                const double wrapEnd = merged.front().second + curve.period;
                merged.erase(merged.begin());
                merged.pop_back();
                merged.emplace_back(wrapStart, wrapEnd);
                std::sort(merged.begin(), merged.end());
            }
        }

        if (merged.empty()) {
            plan.deleteGeoIds.push_back(curve.geoId);
            continue;
        }

        if (!curve.closed && merged.size() == 1
            && std::fabs(merged.front().first - curve.first) <= kParamTolerance
            && std::fabs(merged.front().second - curve.last) <= kParamTolerance) {
            continue;
        }

        OpenGeometryCleanupTrim action;
        action.geoId = curve.geoId;
        action.closedCurve = curve.closed;
        action.keptParameterRanges = std::move(merged);
        plan.trimActions.push_back(std::move(action));
    }

    return plan;
}

}  // namespace Sketcher
