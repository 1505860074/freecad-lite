// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#include "HoleLayout.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <clipper2/clipper.h>

#include <Mod/Part/App/Geometry.h>

#include "GeometryFacade.h"
#include "SketchObject.h"

namespace Sketcher
{

namespace
{

using namespace Clipper2Lib;

constexpr double kPi = std::numbers::pi;
constexpr int kClipperPrecision = 6;
constexpr double kInf = 1e30;

struct V2
{
    double x = 0.0;
    double y = 0.0;
};

inline V2 operator+(const V2& a, const V2& b)
{
    return {a.x + b.x, a.y + b.y};
}
inline V2 operator-(const V2& a, const V2& b)
{
    return {a.x - b.x, a.y - b.y};
}
inline V2 operator-(const V2& a)
{
    return {-a.x, -a.y};
}
inline V2 operator*(const V2& a, double s)
{
    return {a.x * s, a.y * s};
}
inline V2 operator*(double s, const V2& a)
{
    return a * s;
}
inline V2 operator/(const V2& a, double s)
{
    return {a.x / s, a.y / s};
}
inline double dot(const V2& a, const V2& b)
{
    return a.x * b.x + a.y * b.y;
}
inline double cross(const V2& a, const V2& b)
{
    return a.x * b.y - a.y * b.x;
}
inline double length2(const V2& a)
{
    return dot(a, a);
}
inline double length(const V2& a)
{
    return std::sqrt(length2(a));
}
inline double dist2(const V2& a, const V2& b)
{
    return length2(a - b);
}
inline double dist(const V2& a, const V2& b)
{
    return std::sqrt(dist2(a, b));
}
inline bool near(const V2& a, const V2& b, double tol)
{
    return dist2(a, b) <= tol * tol;
}
inline V2 normalized(const V2& a, const V2& fallback = {1.0, 0.0})
{
    const double l = length(a);
    return l > 1e-15 ? a / l : fallback;
}
inline V2 rotate(const V2& p, double angle)
{
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {p.x * c - p.y * s, p.x * s + p.y * c};
}

struct BBox
{
    double minX = kInf;
    double minY = kInf;
    double maxX = -kInf;
    double maxY = -kInf;

    bool valid() const
    {
        return minX <= maxX && minY <= maxY;
    }
    void add(const V2& p)
    {
        minX = std::min(minX, p.x);
        minY = std::min(minY, p.y);
        maxX = std::max(maxX, p.x);
        maxY = std::max(maxY, p.y);
    }
    void add(const BBox& b)
    {
        if (!b.valid()) {
            return;
        }
        minX = std::min(minX, b.minX);
        minY = std::min(minY, b.minY);
        maxX = std::max(maxX, b.maxX);
        maxY = std::max(maxY, b.maxY);
    }
    bool contains(const V2& p, double eps = 0.0) const
    {
        return p.x >= minX - eps && p.x <= maxX + eps && p.y >= minY - eps
            && p.y <= maxY + eps;
    }
    bool overlaps(const BBox& other, double eps = 0.0) const
    {
        return minX <= other.maxX + eps && maxX >= other.minX - eps && minY <= other.maxY + eps
            && maxY >= other.minY - eps;
    }
    BBox expanded(double d) const
    {
        return {minX - d, minY - d, maxX + d, maxY + d};
    }
    double width() const
    {
        return maxX - minX;
    }
    double height() const
    {
        return maxY - minY;
    }
};

using VPath = std::vector<V2>;
using VPaths = std::vector<VPath>;

std::vector<Base::Vector3d> toPointPath(const VPath& path)
{
    std::vector<Base::Vector3d> out;
    out.reserve(path.size());
    for (const auto& p : path) {
        out.emplace_back(p.x, p.y, 0.0);
    }
    return out;
}

VPath toVPath(const std::vector<Base::Vector3d>& points)
{
    VPath out;
    out.reserve(points.size());
    for (const auto& p : points) {
        out.push_back({p.x, p.y});
    }
    return out;
}

BBox pathBounds(const VPath& path)
{
    BBox box;
    for (const auto& p : path) {
        box.add(p);
    }
    return box;
}

void removeConsecutiveDuplicates(VPath& path, double eps = 1e-9)
{
    VPath out;
    out.reserve(path.size());
    for (const auto& p : path) {
        if (out.empty() || !near(out.back(), p, eps)) {
            out.push_back(p);
        }
    }
    path.swap(out);
}

VPath sanitizeClosed(VPath path, double eps = 1e-9)
{
    removeConsecutiveDuplicates(path, eps);
    if (path.size() > 2 && near(path.front(), path.back(), eps)) {
        path.pop_back();
    }
    return path;
}

double signedArea(const VPath& path)
{
    if (path.size() < 3) {
        return 0.0;
    }
    double a = 0.0;
    for (std::size_t i = 0; i < path.size(); ++i) {
        const V2& p = path[i];
        const V2& q = path[(i + 1) % path.size()];
        a += p.x * q.y - q.x * p.y;
    }
    return 0.5 * a;
}

void ensureCCW(VPath& path)
{
    if (signedArea(path) < 0.0) {
        std::reverse(path.begin(), path.end());
    }
}

V2 centroidOfPath(const VPath& path)
{
    V2 c {0.0, 0.0};
    if (path.empty()) {
        return c;
    }
    for (const auto& p : path) {
        c = c + p;
    }
    return c / static_cast<double>(path.size());
}

bool pointOnSegment(const V2& p, const V2& a, const V2& b, double eps = 1e-9)
{
    const V2 ab = b - a;
    const double l2 = length2(ab);
    if (l2 <= eps * eps) {
        return dist2(p, a) <= eps * eps;
    }
    const double t = dot(p - a, ab) / l2;
    if (t < -eps || t > 1.0 + eps) {
        return false;
    }
    const V2 q = a + ab * std::clamp(t, 0.0, 1.0);
    return dist2(p, q) <= eps * eps;
}

enum class PointLoc
{
    Outside,
    Inside,
    On
};

PointLoc locatePointInPath(const V2& p, const VPath& poly, double tol = 1e-9)
{
    if (poly.size() < 3) {
        return PointLoc::Outside;
    }
    bool inside = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const V2& a = poly[j];
        const V2& b = poly[i];
        if (pointOnSegment(p, a, b, tol)) {
            return PointLoc::On;
        }
        const bool crosses = ((a.y > p.y) != (b.y > p.y));
        if (crosses) {
            const double xint = a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y);
            if (p.x < xint) {
                inside = !inside;
            }
        }
    }
    return inside ? PointLoc::Inside : PointLoc::Outside;
}

bool pointStrictlyInsidePolygon(const V2& p, const VPath& poly)
{
    return locatePointInPath(p, poly, 1e-10) == PointLoc::Inside;
}

double pointSegmentDistance(const V2& p, const V2& a, const V2& b)
{
    const V2 ab = b - a;
    const double l2 = length2(ab);
    double t = 0.0;
    if (l2 > 1e-24) {
        t = std::clamp(dot(p - a, ab) / l2, 0.0, 1.0);
    }
    return dist(p, a + ab * t);
}

bool segmentsIntersect(const V2& a, const V2& b, const V2& c, const V2& d)
{
    const auto orient = [](const V2& p, const V2& q, const V2& r) {
        const double v = cross(q - p, r - p);
        const double scale = std::max({1.0, length(q - p), length(r - p)});
        const double eps = 1e-12 * scale * scale;
        if (v > eps) {
            return 1;
        }
        if (v < -eps) {
            return -1;
        }
        return 0;
    };
    const int o1 = orient(a, b, c);
    const int o2 = orient(a, b, d);
    const int o3 = orient(c, d, a);
    const int o4 = orient(c, d, b);
    if (o1 != o2 && o3 != o4) {
        return true;
    }
    if (o1 == 0 && pointOnSegment(c, a, b, 1e-9)) {
        return true;
    }
    if (o2 == 0 && pointOnSegment(d, a, b, 1e-9)) {
        return true;
    }
    if (o3 == 0 && pointOnSegment(a, c, d, 1e-9)) {
        return true;
    }
    if (o4 == 0 && pointOnSegment(b, c, d, 1e-9)) {
        return true;
    }
    return false;
}

double segmentSegmentDistance(const V2& a, const V2& b, const V2& c, const V2& d)
{
    if (segmentsIntersect(a, b, c, d)) {
        return 0.0;
    }
    return std::min(
        std::min(pointSegmentDistance(a, c, d), pointSegmentDistance(b, c, d)),
        std::min(pointSegmentDistance(c, a, b), pointSegmentDistance(d, a, b))
    );
}

double pointPathDistance(const V2& p, const VPath& path, bool closed)
{
    if (path.empty()) {
        return kInf;
    }
    if (path.size() == 1) {
        return dist(p, path[0]);
    }
    const std::size_t nseg = closed ? path.size() : path.size() - 1;
    double best = kInf;
    for (std::size_t i = 0; i < nseg; ++i) {
        best = std::min(best, pointSegmentDistance(p, path[i], path[(i + 1) % path.size()]));
    }
    return best;
}

double segmentPathDistance(const V2& a, const V2& b, const VPath& path, bool closed)
{
    if (path.empty()) {
        return kInf;
    }
    if (path.size() == 1) {
        return pointSegmentDistance(path[0], a, b);
    }
    const std::size_t nseg = closed ? path.size() : path.size() - 1;
    double best = kInf;
    for (std::size_t i = 0; i < nseg; ++i) {
        best = std::min(
            best,
            segmentSegmentDistance(a, b, path[i], path[(i + 1) % path.size()])
        );
        if (best <= 0.0) {
            return 0.0;
        }
    }
    return best;
}

inline PathD toPathD(const VPath& path)
{
    PathD out;
    out.reserve(path.size());
    for (const auto& p : path) {
        out.emplace_back(p.x, p.y);
    }
    return out;
}

VPaths pathsFromClipper(const PathsD& paths)
{
    VPaths out;
    out.reserve(paths.size());
    for (const auto& path : paths) {
        VPath p;
        p.reserve(path.size());
        for (const auto& pt : path) {
            p.push_back({pt.x, pt.y});
        }
        p = sanitizeClosed(std::move(p), 1e-8);
        if (p.size() >= 3) {
            out.push_back(std::move(p));
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// Sketch curve sampling

struct CurveSample
{
    VPath pts;
    bool closed = false;
};

V2 geomValue(const Part::GeomCurve* curve, double u)
{
    const Base::Vector3d v = curve->value(u);
    return {v.x, v.y};
}

void adaptiveSampleRange(
    const Part::GeomCurve* curve,
    double u0,
    double u1,
    const V2& p0,
    const V2& p1,
    double tol,
    int depth,
    VPath& out
)
{
    const double um = 0.5 * (u0 + u1);
    const V2 pm = geomValue(curve, um);
    const double deviation = pointSegmentDistance(pm, p0, p1);
    if (depth >= 15 || std::abs(u1 - u0) <= 1e-12 || deviation <= tol) {
        out.push_back(p1);
        return;
    }
    adaptiveSampleRange(curve, u0, um, p0, pm, tol, depth + 1, out);
    adaptiveSampleRange(curve, um, u1, pm, p1, tol, depth + 1, out);
}

bool sampleCurveGeometry(
    const Part::Geometry* geo,
    double tol,
    double connTol,
    CurveSample& out,
    std::string& error
)
{
    const auto* curve = dynamic_cast<const Part::GeomCurve*>(geo);
    if (!curve) {
        error = "Geometry is not a curve.";
        return false;
    }
    const double u0 = curve->getFirstParameter();
    const double u1 = curve->getLastParameter();
    if (!std::isfinite(u0) || !std::isfinite(u1) || std::abs(u1 - u0) <= 1e-15) {
        error = "Invalid curve parameter range.";
        return false;
    }

    VPath pts;
    if (geo->is<Part::GeomLineSegment>()) {
        pts.push_back(geomValue(curve, u0));
        pts.push_back(geomValue(curve, u1));
    }
    else {
        const bool periodic = geo->is<Part::GeomBSplineCurve>()
            && static_cast<const Part::GeomBSplineCurve*>(geo)->isPeriodic();
        const int initial = periodic ? 16 : 8;
        pts.reserve(static_cast<std::size_t>(initial) + 8);
        V2 prev = geomValue(curve, u0);
        pts.push_back(prev);
        for (int i = 1; i <= initial; ++i) {
            const double u = u0 + (u1 - u0) * static_cast<double>(i) / initial;
            const V2 cur = geomValue(curve, u);
            adaptiveSampleRange(
                curve,
                u0 + (u1 - u0) * static_cast<double>(i - 1) / initial,
                u,
                prev,
                cur,
                tol,
                0,
                pts
            );
            prev = cur;
        }
    }
    removeConsecutiveDuplicates(pts, 1e-10);
    if (pts.size() < 2) {
        error = "Curve is degenerate.";
        return false;
    }

    bool closed = SketchObject::isClosedCurve(geo);
    if (!closed && pts.size() >= 3 && near(pts.front(), pts.back(), connTol)) {
        if (std::abs(signedArea(VPath(pts.begin(), pts.end() - 1))) > connTol * connTol) {
            closed = true;
        }
    }
    if (closed) {
        if (pts.size() >= 2 && near(pts.front(), pts.back(), connTol)) {
            pts.pop_back();
        }
        removeConsecutiveDuplicates(pts, 1e-10);
        if (pts.size() < 3) {
            error = "Closed curve is degenerate.";
            return false;
        }
        out.pts = std::move(pts);
        out.closed = true;
    }
    else {
        out.pts = std::move(pts);
        out.closed = false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Closed loop and region extraction

struct ObstaclePolyline
{
    VPath pts;
    bool closed = false;
    BBox box;
};

struct LoopCandidate
{
    VPath pts;
    BBox box;
    double area = 0.0;
};

struct OpenEdge
{
    int n0 = -1;
    int n1 = -1;
    VPath pts;  // endpoints correspond to n0 -> n1
};

VPath walkSimpleCycle(
    int startEdge,
    const std::vector<OpenEdge>& edges,
    const std::vector<std::vector<int>>& adjacency,
    int startNode
)
{
    VPath out;
    int current = startNode;
    int edge = startEdge;
    std::set<int> used;
    while (edge >= 0 && !used.count(edge)) {
        used.insert(edge);
        const OpenEdge& e = edges[edge];
        VPath pts;
        if (current == e.n0) {
            pts = e.pts;
            current = e.n1;
        }
        else {
            pts.assign(e.pts.rbegin(), e.pts.rend());
            current = e.n0;
        }
        if (out.empty()) {
            out = pts;
        }
        else {
            for (std::size_t i = 1; i < pts.size(); ++i) {
                out.push_back(pts[i]);
            }
        }
        if (current == startNode) {
            break;
        }
        int nextEdge = -1;
        for (int candidate : adjacency[current]) {
            if (!used.count(candidate)) {
                nextEdge = candidate;
                break;
            }
        }
        edge = nextEdge;
    }
    return sanitizeClosed(std::move(out), 1e-8);
}

VPath cycleFromEdges(
    const std::vector<int>& cycleEdges,
    const std::vector<int>& cycleNodes,
    const std::vector<OpenEdge>& edges
)
{
    VPath out;
    for (std::size_t i = 0; i < cycleEdges.size(); ++i) {
        const OpenEdge& e = edges[cycleEdges[i]];
        const int from = cycleNodes[i % cycleNodes.size()];
        VPath pts;
        if (from == e.n0) {
            pts = e.pts;
        }
        else {
            pts.assign(e.pts.rbegin(), e.pts.rend());
        }
        if (out.empty()) {
            out = pts;
        }
        else {
            for (std::size_t j = 1; j < pts.size(); ++j) {
                out.push_back(pts[j]);
            }
        }
    }
    return sanitizeClosed(std::move(out), 1e-8);
}

bool loopsApproximatelyEqual(const VPath& a, const VPath& b, double tol)
{
    if (a.size() < 3 || b.size() < 3) {
        return false;
    }
    const BBox ba = pathBounds(a);
    const BBox bb = pathBounds(b);
    if (!ba.overlaps(bb.expanded(tol)) || !bb.overlaps(ba.expanded(tol))) {
        return false;
    }
    const double aa = std::abs(signedArea(a));
    const double ab = std::abs(signedArea(b));
    if (std::abs(aa - ab) > std::max(1e-6, 1e-4 * std::max(aa, ab))) {
        return false;
    }
    const std::size_t samples = 12;
    for (std::size_t k = 0; k < samples; ++k) {
        const std::size_t ia = k * a.size() / samples;
        const std::size_t ib = k * b.size() / samples;
        if (pointPathDistance(a[ia], b, true) > tol
            || pointPathDistance(b[ib], a, true) > tol) {
            return false;
        }
    }
    return true;
}

VPaths unionLoops(const std::vector<VPath>& loops)
{
    PathsD input;
    for (VPath p : loops) {
        p = sanitizeClosed(std::move(p), 1e-8);
        if (p.size() < 3) {
            continue;
        }
        ensureCCW(p);
        input.push_back(toPathD(p));
    }
    if (input.empty()) {
        return {};
    }
    const PathsD result = Union(input, FillRule::NonZero, kClipperPrecision);
    VPaths out;
    for (auto& p : pathsFromClipper(result)) {
        if (p.size() >= 3 && std::abs(signedArea(p)) > 1e-10) {
            ensureCCW(p);
            out.push_back(std::move(p));
        }
    }
    return out;
}

std::vector<LoopCandidate> extractLoops(
    const std::vector<ObstaclePolyline>& obstacles,
    const std::vector<bool>& isClosedCurveList,
    double connTol,
    double areaEps
)
{
    std::vector<LoopCandidate> loops;

    // Single closed curves.
    for (std::size_t i = 0; i < obstacles.size(); ++i) {
        if (!isClosedCurveList[i]) {
            continue;
        }
        VPath p = sanitizeClosed(obstacles[i].pts, 1e-8);
        if (p.size() >= 3 && std::abs(signedArea(p)) > areaEps) {
            ensureCCW(p);
            LoopCandidate lc;
            lc.box = pathBounds(p);
            lc.area = std::abs(signedArea(p));
            lc.pts = std::move(p);
            loops.push_back(std::move(lc));
        }
    }

    // Open curves joined into graph components.
    std::vector<const ObstaclePolyline*> openCurves;
    for (std::size_t i = 0; i < obstacles.size(); ++i) {
        if (!isClosedCurveList[i]) {
            openCurves.push_back(&obstacles[i]);
        }
    }
    if (openCurves.empty()) {
        return loops;
    }

    // Cluster endpoints.
    std::vector<V2> nodePos;
    auto nodeFor = [&](const V2& p) {
        for (std::size_t i = 0; i < nodePos.size(); ++i) {
            if (near(nodePos[i], p, connTol)) {
                return static_cast<int>(i);
            }
        }
        nodePos.push_back(p);
        return static_cast<int>(nodePos.size() - 1);
    };

    std::vector<OpenEdge> edges;
    edges.reserve(openCurves.size());
    for (const auto* curve : openCurves) {
        if (curve->pts.size() < 2) {
            continue;
        }
        OpenEdge e;
        e.n0 = nodeFor(curve->pts.front());
        e.n1 = nodeFor(curve->pts.back());
        e.pts = curve->pts;
        if (e.n0 == e.n1) {
            // An open parametric curve whose endpoints touch but has no area is not a loop.
            continue;
        }
        edges.push_back(std::move(e));
    }
    if (edges.empty()) {
        return loops;
    }

    std::vector<std::vector<int>> nodeEdges(nodePos.size());
    for (std::size_t ei = 0; ei < edges.size(); ++ei) {
        nodeEdges[edges[ei].n0].push_back(static_cast<int>(ei));
        nodeEdges[edges[ei].n1].push_back(static_cast<int>(ei));
    }

    // Connected components of edges.
    std::vector<bool> edgeVisited(edges.size(), false);
    for (std::size_t seedEdge = 0; seedEdge < edges.size(); ++seedEdge) {
        if (edgeVisited[seedEdge]) {
            continue;
        }
        std::vector<int> componentEdges;
        std::queue<int> q;
        q.push(static_cast<int>(seedEdge));
        edgeVisited[seedEdge] = true;
        std::set<int> componentNodes;
        while (!q.empty()) {
            const int e = q.front();
            q.pop();
            componentEdges.push_back(e);
            componentNodes.insert(edges[e].n0);
            componentNodes.insert(edges[e].n1);
            for (int node : {edges[e].n0, edges[e].n1}) {
                for (int ne : nodeEdges[node]) {
                    if (!edgeVisited[static_cast<std::size_t>(ne)]) {
                        edgeVisited[static_cast<std::size_t>(ne)] = true;
                        q.push(ne);
                    }
                }
            }
        }

        // Prune dangling degree-1 branches.
        std::set<int> activeEdges(componentEdges.begin(), componentEdges.end());
        std::map<int, int> degree;
        for (int e : activeEdges) {
            degree[edges[e].n0]++;
            degree[edges[e].n1]++;
        }
        std::queue<int> leafQueue;
        for (const auto& [node, deg] : degree) {
            if (deg <= 1) {
                leafQueue.push(node);
            }
        }
        while (!leafQueue.empty()) {
            const int node = leafQueue.front();
            leafQueue.pop();
            if (degree[node] > 1) {
                continue;
            }
            std::vector<int> incident;
            for (int e : activeEdges) {
                if (edges[e].n0 == node || edges[e].n1 == node) {
                    incident.push_back(e);
                }
            }
            for (int e : incident) {
                activeEdges.erase(e);
                const int other = edges[e].n0 == node ? edges[e].n1 : edges[e].n0;
                if (--degree[node] == 1) {
                    leafQueue.push(node);
                }
                if (--degree[other] == 1) {
                    leafQueue.push(other);
                }
            }
        }
        if (activeEdges.empty()) {
            continue;
        }

        // Local adjacency over active edges.
        std::map<int, std::vector<int>> activeAdj;
        for (int e : activeEdges) {
            activeAdj[edges[e].n0].push_back(e);
            activeAdj[edges[e].n1].push_back(e);
        }

        bool allDegreeTwo = true;
        for (const auto& [node, inc] : activeAdj) {
            if (inc.size() != 2) {
                allDegreeTwo = false;
                break;
            }
        }
        if (allDegreeTwo) {
            std::vector<std::vector<int>> activeNodeEdges(nodePos.size());
            for (int e : activeEdges) {
                activeNodeEdges[edges[e].n0].push_back(e);
                activeNodeEdges[edges[e].n1].push_back(e);
            }
            const int firstEdge = *activeEdges.begin();
            const int startNode = edges[firstEdge].n0;
            VPath poly = walkSimpleCycle(firstEdge, edges, activeNodeEdges, startNode);
            if (poly.size() >= 3 && std::abs(signedArea(poly)) > areaEps) {
                ensureCCW(poly);
                LoopCandidate lc;
                lc.box = pathBounds(poly);
                lc.area = std::abs(signedArea(poly));
                lc.pts = std::move(poly);
                if (!std::any_of(loops.begin(), loops.end(), [&](const LoopCandidate& other) {
                        return loopsApproximatelyEqual(lc.pts, other.pts, connTol * 10.0);
                    })) {
                    loops.push_back(std::move(lc));
                }
            }
            continue;
        }

        // General component: enumerate simple cycles (bounded heuristic count).
        struct LocalCycle
        {
            std::vector<int> edges;
            std::vector<int> nodes;  // global node ids, one per edge start
            VPath polygon;
        };
        std::vector<LocalCycle> cycles;
        std::set<std::string> seenCycleKeys;
        constexpr int kMaxCycles = 512;
        for (const auto& [startGlobal, startIncident] : activeAdj) {
            (void)startIncident;
            std::set<int> visitedNodes;
            std::set<int> usedEdges;
            visitedNodes.insert(startGlobal);
            std::vector<int> currentEdges;
            std::vector<int> currentNodes;
            currentNodes.push_back(startGlobal);
            std::function<void(int)> dfsPath = [&](int curGlobal) {
                if (static_cast<int>(cycles.size()) >= kMaxCycles) {
                    return;
                }
                const auto adjIt = activeAdj.find(curGlobal);
                if (adjIt == activeAdj.end()) {
                    return;
                }
                for (int e : adjIt->second) {
                    if (static_cast<int>(cycles.size()) >= kMaxCycles) {
                        return;
                    }
                    if (usedEdges.count(e)) {
                        continue;
                    }
                    const int otherGlobal = edges[e].n0 == curGlobal ? edges[e].n1 : edges[e].n0;
                    if (otherGlobal == startGlobal) {
                        if (currentEdges.empty()) {
                            continue;
                        }
                        std::vector<int> cycleEdges = currentEdges;
                        cycleEdges.push_back(e);
                        std::vector<int> sorted = cycleEdges;
                        std::sort(sorted.begin(), sorted.end());
                        std::string key;
                        key.reserve(sorted.size() * 5);
                        for (int id : sorted) {
                            key += std::to_string(id);
                            key.push_back(',');
                        }
                        if (seenCycleKeys.insert(key).second) {
                            LocalCycle lc;
                            lc.edges = cycleEdges;
                            lc.nodes = currentNodes;
                            lc.polygon = cycleFromEdges(lc.edges, lc.nodes, edges);
                            if (lc.polygon.size() >= 3
                                && std::abs(signedArea(lc.polygon)) > areaEps) {
                                ensureCCW(lc.polygon);
                                cycles.push_back(std::move(lc));
                            }
                        }
                        continue;
                    }
                    if (otherGlobal < startGlobal) {
                        continue;
                    }
                    if (visitedNodes.count(otherGlobal) || usedEdges.count(e)) {
                        continue;
                    }
                    usedEdges.insert(e);
                    visitedNodes.insert(otherGlobal);
                    currentEdges.push_back(e);
                    currentNodes.push_back(otherGlobal);
                    dfsPath(otherGlobal);
                    currentNodes.pop_back();
                    currentEdges.pop_back();
                    visitedNodes.erase(otherGlobal);
                    usedEdges.erase(e);
                }
            };
            dfsPath(startGlobal);
        }

        // Group cycles that share edges and merge their union.
        const std::size_t nc = cycles.size();
        std::vector<int> parent(nc);
        std::iota(parent.begin(), parent.end(), 0);
        std::function<int(int)> findRoot = [&](int a) {
            while (parent[a] != a) {
                parent[a] = parent[parent[a]];
                a = parent[a];
            }
            return a;
        };
        auto unite = [&](int a, int b) {
            a = findRoot(a);
            b = findRoot(b);
            if (a != b) {
                parent[b] = a;
            }
        };
        std::map<int, int> edgeOwner;
        for (std::size_t ci = 0; ci < nc; ++ci) {
            for (int e : cycles[ci].edges) {
                auto it = edgeOwner.find(e);
                if (it == edgeOwner.end()) {
                    edgeOwner[e] = static_cast<int>(ci);
                }
                else {
                    unite(it->second, static_cast<int>(ci));
                }
            }
        }
        std::map<int, std::vector<int>> groups;
        for (std::size_t ci = 0; ci < nc; ++ci) {
            groups[findRoot(static_cast<int>(ci))].push_back(static_cast<int>(ci));
        }
        for (const auto& [root, members] : groups) {
            (void)root;
            std::vector<VPath> groupLoops;
            for (int ci : members) {
                groupLoops.push_back(cycles[ci].polygon);
            }
            if (groupLoops.size() == 1) {
                VPath poly = std::move(groupLoops.front());
                if (poly.size() >= 3 && std::abs(signedArea(poly)) > areaEps) {
                    ensureCCW(poly);
                    LoopCandidate lc;
                    lc.box = pathBounds(poly);
                    lc.area = std::abs(signedArea(poly));
                    lc.pts = std::move(poly);
                    if (!std::any_of(loops.begin(), loops.end(), [&](const LoopCandidate& other) {
                            return loopsApproximatelyEqual(lc.pts, other.pts, connTol * 10.0);
                        })) {
                        loops.push_back(std::move(lc));
                    }
                }
            }
            else {
                for (VPath& poly : unionLoops(groupLoops)) {
                    if (poly.size() >= 3 && std::abs(signedArea(poly)) > areaEps) {
                        LoopCandidate lc;
                        lc.box = pathBounds(poly);
                        lc.area = std::abs(signedArea(poly));
                        lc.pts = std::move(poly);
                        if (!std::any_of(
                                loops.begin(),
                                loops.end(),
                                [&](const LoopCandidate& other) {
                                    return loopsApproximatelyEqual(
                                        lc.pts,
                                        other.pts,
                                        connTol * 10.0
                                    );
                                }
                            )) {
                            loops.push_back(std::move(lc));
                        }
                    }
                }
            }
        }
    }
    return loops;
}

void buildRegionsFromLoops(
    std::vector<LoopCandidate>& loops,
    double areaEps,
    std::vector<HoleLayoutRegion>& regions
)
{
    // Remove duplicates and degenerate loops.
    std::vector<LoopCandidate> cleaned;
    for (auto& lc : loops) {
        lc.pts = sanitizeClosed(std::move(lc.pts), 1e-8);
        if (lc.pts.size() < 3) {
            continue;
        }
        lc.box = pathBounds(lc.pts);
        lc.area = std::abs(signedArea(lc.pts));
        if (lc.area <= areaEps) {
            continue;
        }
        ensureCCW(lc.pts);
        bool duplicate = false;
        for (const auto& other : cleaned) {
            if (loopsApproximatelyEqual(lc.pts, other.pts, 1e-4)) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) {
            cleaned.push_back(std::move(lc));
        }
    }
    loops = std::move(cleaned);
    if (loops.empty()) {
        return;
    }

    const int n = static_cast<int>(loops.size());
    std::vector<int> parent(n, -1);
    for (int i = 0; i < n; ++i) {
        int bestParent = -1;
        for (int j = 0; j < n; ++j) {
            if (i == j || loops[j].area <= loops[i].area * (1.0 + 1e-9)) {
                continue;
            }
            if (!loops[j].box.overlaps(loops[i].box)) {
                continue;
            }
            const VPath& inner = loops[i].pts;
            const VPath& outer = loops[j].pts;
            const std::size_t sampleCount = std::min<std::size_t>(inner.size(), 16);
            bool anyInside = false;
            bool anyOutside = false;
            for (std::size_t k = 0; k < sampleCount; ++k) {
                const std::size_t idx = k * inner.size() / sampleCount;
                const PointLoc loc = locatePointInPath(inner[idx], outer, 1e-9);
                if (loc == PointLoc::Outside) {
                    anyOutside = true;
                    break;
                }
                if (loc == PointLoc::Inside) {
                    anyInside = true;
                }
            }
            if (anyOutside || !anyInside) {
                continue;
            }
            if (bestParent < 0 || loops[j].area < loops[bestParent].area) {
                bestParent = j;
            }
        }
        parent[i] = bestParent;
    }
    std::vector<int> depth(n, 0);
    for (int i = 0; i < n; ++i) {
        int p = parent[i];
        int d = 0;
        std::set<int> guard;
        while (p >= 0 && guard.insert(p).second) {
            ++d;
            p = parent[p];
        }
        depth[i] = d;
    }

    struct RegionTmp
    {
        HoleLayoutRegion region;
        double area = 0.0;
        V2 centroid;
    };
    std::vector<RegionTmp> tmps;
    for (int i = 0; i < n; ++i) {
        if (depth[i] % 2 != 0) {
            continue;
        }
        RegionTmp rt;
        rt.region.outer = toPointPath(loops[i].pts);
        rt.area = loops[i].area;
        for (int j = 0; j < n; ++j) {
            if (parent[j] == i) {
                rt.region.holes.push_back(toPointPath(loops[j].pts));
                rt.area -= loops[j].area;
            }
        }
        if (rt.area <= areaEps) {
            continue;
        }
        rt.centroid = centroidOfPath(loops[i].pts);
        tmps.push_back(std::move(rt));
    }
    std::sort(tmps.begin(), tmps.end(), [](const RegionTmp& a, const RegionTmp& b) {
        if (std::abs(a.area - b.area) > 1e-9 * std::max(a.area, b.area)) {
            return a.area > b.area;
        }
        if (std::abs(a.centroid.x - b.centroid.x) > 1e-9) {
            return a.centroid.x < b.centroid.x;
        }
        return a.centroid.y < b.centroid.y;
    });
    regions.reserve(tmps.size());
    for (auto& t : tmps) {
        regions.push_back(std::move(t.region));
    }
}

struct AnalyzedSketch
{
    std::vector<HoleLayoutRegion> regions;
    std::vector<ObstaclePolyline> obstacles;
    double diagonal = 1.0;
    double sampleTol = 0.005;
    double connTol = 1e-5;
    double areaEps = 1e-8;
};

void analyzeSketch(const SketchObject& sketch, AnalyzedSketch& out)
{
    const auto& internal = sketch.getInternalGeometry();
    double minX = kInf;
    double minY = kInf;
    double maxX = -kInf;
    double maxY = -kInf;

    struct RawCurve
    {
        const Part::Geometry* geo = nullptr;
    };
    std::vector<RawCurve> usable;
    for (const Part::Geometry* geo : internal) {
        if (!geo || GeometryFacade::getConstruction(geo) || geo->is<Part::GeomPoint>()) {
            continue;
        }
        const Base::BoundBox3d bb = geo->getBoundBox();
        if (bb.IsValid()) {
            minX = std::min(minX, bb.MinX);
            maxX = std::max(maxX, bb.MaxX);
            minY = std::min(minY, bb.MinY);
            maxY = std::max(maxY, bb.MaxY);
        }
        usable.push_back({geo});
    }
    if (!std::isfinite(minX) || !std::isfinite(minY) || !std::isfinite(maxX)
        || !std::isfinite(maxY)) {
        return;
    }
    const double w = maxX - minX;
    const double h = maxY - minY;
    out.diagonal = std::max(1e-6, std::sqrt(w * w + h * h));
    out.sampleTol = std::clamp(out.diagonal * 5e-5, 1e-4, 0.01);
    out.connTol = std::max(1e-5, out.diagonal * 1e-6);
    out.areaEps = std::max(1e-8, out.connTol * out.connTol);

    std::vector<bool> closedFlags;
    std::vector<LoopCandidate> rawLoops;
    for (const auto& raw : usable) {
        CurveSample sample;
        std::string error;
        if (!sampleCurveGeometry(raw.geo, out.sampleTol, out.connTol, sample, error)) {
            continue;
        }
        ObstaclePolyline obs;
        obs.pts = sample.pts;
        obs.closed = sample.closed;
        obs.box = pathBounds(obs.pts);
        if (obs.pts.size() >= 2 && obs.box.valid()) {
            out.obstacles.push_back(std::move(obs));
            closedFlags.push_back(sample.closed);
        }
    }
    if (out.obstacles.empty()) {
        return;
    }

    rawLoops = extractLoops(out.obstacles, closedFlags, out.connTol, out.areaEps);
    buildRegionsFromLoops(rawLoops, out.areaEps, out.regions);
}

bool pointInRegion(const HoleLayoutRegion& region, const V2& p)
{
    if (region.outer.size() < 3) {
        return false;
    }
    const VPath outer = toVPath(region.outer);
    const BBox outerBox = pathBounds(outer);
    if (!outerBox.contains(p, 1e-9)) {
        return false;
    }
    const PointLoc outerLoc = locatePointInPath(p, outer, 1e-9);
    if (outerLoc == PointLoc::Outside) {
        return false;
    }
    for (const auto& hole : region.holes) {
        if (hole.size() < 3) {
            continue;
        }
        if (locatePointInPath(p, toVPath(hole), 1e-9) != PointLoc::Outside) {
            return false;
        }
    }
    return true;
}

VPath regionOuter(const HoleLayoutRegion& region)
{
    VPath p;
    p.reserve(region.outer.size());
    for (const auto& v : region.outer) {
        p.push_back({v.x, v.y});
    }
    ensureCCW(p);
    return p;
}

VPaths regionHoles(const HoleLayoutRegion& region)
{
    VPaths holes;
    for (const auto& h : region.holes) {
        VPath p;
        p.reserve(h.size());
        for (const auto& v : h) {
            p.push_back({v.x, v.y});
        }
        p = sanitizeClosed(std::move(p), 1e-9);
        if (p.size() >= 3) {
            ensureCCW(p);
            holes.push_back(std::move(p));
        }
    }
    return holes;
}

// ---------------------------------------------------------------------------
// Shape construction

struct LocalArc
{
    V2 center;
    double radius = 0.0;
    double startAngle = 0.0;
    double sweep = 0.0;
};

struct ShapeBuild
{
    bool valid = false;
    HolePattern pattern = HolePattern::Circle;
    V2 center;
    double angle = 0.0;
    double span = 0.0;
    double ratio = 1.0;
    double cornerRadius = 0.0;
    // Circle/ellipse data
    double radius = 0.0;
    double majorRadius = 0.0;
    double minorRadius = 0.0;
    // World geometry of rounded polygon shapes
    std::vector<std::pair<V2, V2>> lines;
    std::vector<LocalArc> arcs;
    VPath contour;
    BBox box;
};

int arcSegmentCount(double radius, double sweep, double tol)
{
    if (radius <= 1e-12 || sweep <= 1e-12) {
        return 2;
    }
    const double ratio = std::clamp(1.0 - tol / radius, -1.0, 1.0);
    double dTheta = 2.0 * std::acos(ratio);
    if (!std::isfinite(dTheta) || dTheta < 1e-3) {
        dTheta = 0.05;
    }
    dTheta = std::min(dTheta, kPi / 4.0);
    const int count = static_cast<int>(std::ceil(sweep / dTheta));
    return std::clamp(count, 2, 96);
}

int fullCircleSegmentCount(double radius, double tol)
{
    if (radius <= 1e-12) {
        return 32;
    }
    const double ratio = std::clamp(1.0 - tol / radius, -1.0, 1.0);
    double dTheta = 2.0 * std::acos(ratio);
    if (!std::isfinite(dTheta) || dTheta <= 1e-5) {
        dTheta = 2.0 * kPi / 720.0;
    }
    const int count = static_cast<int>(std::ceil(2.0 * kPi / dTheta));
    return std::clamp(count, 32, 720);
}

struct RoundedPolygon
{
    bool valid = false;
    double actualRadius = 0.0;
    std::vector<std::pair<V2, V2>> lines;
    std::vector<LocalArc> arcs;
    VPath contour;
};

RoundedPolygon buildRoundedPolygon(const VPath& basePts, double requestedRadius, double tol)
{
    RoundedPolygon out;
    const std::size_t n = basePts.size();
    if (n < 3) {
        return out;
    }
    VPath base = basePts;
    ensureCCW(base);

    std::vector<double> theta(n, 0.0);
    std::vector<double> tanHalf(n, 0.0);
    std::vector<double> sinHalf(n, 0.0);
    std::vector<V2> uDir(n);
    std::vector<V2> wDir(n);
    std::vector<V2> bisector(n);
    for (std::size_t i = 0; i < n; ++i) {
        const V2 prev = base[(i + n - 1) % n];
        const V2 v = base[i];
        const V2 next = base[(i + 1) % n];
        const V2 u = normalized(prev - v);
        const V2 w = normalized(next - v);
        const double cosT = std::clamp(dot(u, w), -1.0, 1.0);
        const double t = std::acos(cosT);
        if (t <= 1e-7 || kPi - t <= 1e-7) {
            return out;
        }
        theta[i] = t;
        tanHalf[i] = std::tan((kPi - t) * 0.5);
        sinHalf[i] = std::sin(t * 0.5);
        uDir[i] = u;
        wDir[i] = w;
        const V2 bis = u + w;
        if (length2(bis) <= 1e-20) {
            return out;
        }
        bisector[i] = normalized(bis);
    }

    double maxR = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t j = (i + 1) % n;
        const double edgeLen = dist(base[i], base[j]);
        const double denom = tanHalf[i] + tanHalf[j];
        if (denom > 1e-12) {
            maxR = std::min(maxR, edgeLen / denom);
        }
    }
    if (!std::isfinite(maxR)) {
        maxR = 0.0;
    }
    const double r = std::clamp(requestedRadius, 0.0, maxR);
    out.actualRadius = r;

    std::vector<V2> tPrev(n);
    std::vector<V2> tNext(n);
    std::vector<V2> arcCenter(n);
    for (std::size_t i = 0; i < n; ++i) {
        const V2 v = base[i];
        const double t = r * tanHalf[i];
        tPrev[i] = v + uDir[i] * t;
        tNext[i] = v + wDir[i] * t;
        arcCenter[i] = v + bisector[i] * (r / sinHalf[i]);
    }

    // Exact line segments along the original polygon edges.
    out.lines.reserve(n);
    if (r <= 1e-10) {
        for (std::size_t i = 0; i < n; ++i) {
            out.lines.emplace_back(base[i], base[(i + 1) % n]);
        }
    }
    else {
        for (std::size_t i = 0; i < n; ++i) {
            const V2 a = tNext[i];
            const V2 b = tPrev[(i + 1) % n];
            if (dist2(a, b) > 1e-20) {
                out.lines.emplace_back(a, b);
            }
        }
    }

    // Arcs and sampled contour.
    out.arcs.reserve(n);
    out.contour.clear();
    if (r <= 1e-10) {
        out.contour = base;
    }
    else {
        for (std::size_t i = 0; i < n; ++i) {
            out.contour.push_back(tPrev[i]);
            const V2 relStart = tPrev[i] - arcCenter[i];
            const V2 relEnd = tNext[i] - arcCenter[i];
            const double start = std::atan2(relStart.y, relStart.x);
            double sweep = std::atan2(cross(relStart, relEnd), dot(relStart, relEnd));
            if (sweep <= 1e-12) {
                sweep += 2.0 * kPi;
            }
            LocalArc arc;
            arc.center = arcCenter[i];
            arc.radius = r;
            arc.startAngle = start;
            arc.sweep = sweep;
            out.arcs.push_back(arc);

            const int segs = arcSegmentCount(r, sweep, tol);
            for (int k = 1; k <= segs; ++k) {
                const double ang = start + sweep * k / segs;
                out.contour.push_back(arcCenter[i] + V2(std::cos(ang), std::sin(ang)) * r);
            }
        }
    }
    removeConsecutiveDuplicates(out.contour, 1e-10);
    if (out.contour.size() > 2 && near(out.contour.front(), out.contour.back(), 1e-10)) {
        out.contour.pop_back();
    }
    if (out.contour.size() < 3) {
        return out;
    }
    out.valid = true;
    return out;
}

void transformRoundedToWorld(
    const RoundedPolygon& rp,
    const V2& center,
    double angle,
    ShapeBuild& out
)
{
    out.lines.clear();
    out.lines.reserve(rp.lines.size());
    for (const auto& [a, b] : rp.lines) {
        out.lines.emplace_back(rotate(a, angle) + center, rotate(b, angle) + center);
    }
    out.arcs.clear();
    out.arcs.reserve(rp.arcs.size());
    for (const auto& arc : rp.arcs) {
        LocalArc world;
        world.center = rotate(arc.center, angle) + center;
        world.radius = arc.radius;
        world.startAngle = arc.startAngle + angle;
        world.sweep = arc.sweep;
        out.arcs.push_back(world);
    }
    out.contour.clear();
    out.contour.reserve(rp.contour.size());
    for (const auto& p : rp.contour) {
        out.contour.push_back(rotate(p, angle) + center);
    }
    out.box = pathBounds(out.contour);
}

double maxPairDistance(const VPath& pts)
{
    double best = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        for (std::size_t j = i + 1; j < pts.size(); ++j) {
            best = std::max(best, dist2(pts[i], pts[j]));
        }
    }
    return std::sqrt(best);
}

ShapeBuild buildShape(
    HolePattern pattern,
    const V2& center,
    double span,
    double ratio,
    double cornerRadius,
    double angle,
    double tol
)
{
    ShapeBuild out;
    out.pattern = pattern;
    out.center = center;
    out.angle = angle;
    out.span = span;
    out.ratio = ratio;
    out.cornerRadius = cornerRadius;
    if (!std::isfinite(span) || span <= 1e-9) {
        return out;
    }

    if (pattern == HolePattern::Circle) {
        const double r = span * 0.5;
        out.radius = r;
        out.majorRadius = r;
        out.minorRadius = r;
        out.ratio = 1.0;
        out.cornerRadius = 0.0;
        const int n = fullCircleSegmentCount(r, tol);
        out.contour.reserve(n);
        for (int i = 0; i < n; ++i) {
            const double t = 2.0 * kPi * i / n;
            out.contour.push_back(center + V2(std::cos(t), std::sin(t)) * r);
        }
        out.box = pathBounds(out.contour);
        out.valid = out.contour.size() >= 3;
        return out;
    }

    if (pattern == HolePattern::Ellipse) {
        const double a = span * 0.5;
        const double r = std::clamp(ratio, 0.05, 1.0);
        const double b = a * r;
        out.radius = 0.0;
        out.majorRadius = a;
        out.minorRadius = b;
        out.ratio = r;
        out.cornerRadius = 0.0;
        const int n = fullCircleSegmentCount(a, tol);
        out.contour.reserve(n);
        const double ca = std::cos(angle);
        const double sa = std::sin(angle);
        for (int i = 0; i < n; ++i) {
            const double t = 2.0 * kPi * i / n;
            const V2 local {a * std::cos(t), b * std::sin(t)};
            out.contour.push_back({
                center.x + local.x * ca - local.y * sa,
                center.y + local.x * sa + local.y * ca,
            });
        }
        out.box = pathBounds(out.contour);
        out.valid = out.contour.size() >= 3;
        return out;
    }

    if (pattern == HolePattern::Slot) {
        const double r = cornerRadius;
        if (r <= 1e-9 || span < 2.0 * r - 1e-9) {
            return out;
        }
        VPath base {
            {-span * 0.5, -r},
            {span * 0.5, -r},
            {span * 0.5, r},
            {-span * 0.5, r},
        };
        RoundedPolygon rp = buildRoundedPolygon(base, r, tol);
        if (!rp.valid) {
            return out;
        }
        out.cornerRadius = rp.actualRadius;
        out.ratio = rp.actualRadius * 2.0 / span;
        transformRoundedToWorld(rp, center, angle, out);
        out.valid = out.contour.size() >= 3;
        return out;
    }

    if (pattern == HolePattern::RoundedRectangle) {
        const double r = std::clamp(ratio, 0.05, 1.0);
        const double major = span * 0.5;
        const double minor = span * r * 0.5;
        VPath base {
            {-major, -minor},
            {major, -minor},
            {major, minor},
            {-major, minor},
        };
        RoundedPolygon rp = buildRoundedPolygon(base, cornerRadius, tol);
        if (!rp.valid) {
            return out;
        }
        out.cornerRadius = rp.actualRadius;
        out.ratio = r;
        transformRoundedToWorld(rp, center, angle, out);
        out.valid = out.contour.size() >= 3;
        return out;
    }

    if (pattern == HolePattern::RegularHexagon) {
        const double targetR = span * 0.5;
        const double rReq = std::clamp(cornerRadius, 0.0, targetR - 1e-12);
        const double virtualR = targetR + rReq * (2.0 / std::sqrt(3.0) - 1.0);
        VPath base;
        base.reserve(6);
        for (int i = 0; i < 6; ++i) {
            const double t = kPi / 3.0 * i;
            base.push_back({virtualR * std::cos(t), virtualR * std::sin(t)});
        }
        RoundedPolygon rp = buildRoundedPolygon(base, rReq, tol);
        if (!rp.valid) {
            return out;
        }
        // The analytic virtual radius above keeps the caliper diameter at span
        // even after rounding. Guard against numerical drift by measuring.
        const double measured = maxPairDistance(rp.contour);
        if (measured > 1e-9 && std::abs(measured - span) > 1e-6 * span) {
            const double scale = span / measured;
            base.clear();
            for (int i = 0; i < 6; ++i) {
                const double t = kPi / 3.0 * i;
                base.push_back(
                    {virtualR * scale * std::cos(t), virtualR * scale * std::sin(t)}
                );
            }
            rp = buildRoundedPolygon(base, rReq, tol);
            if (!rp.valid) {
                return out;
            }
        }
        out.cornerRadius = rp.actualRadius;
        out.ratio = 1.0;
        transformRoundedToWorld(rp, center, angle, out);
        out.valid = out.contour.size() >= 3;
        return out;
    }

    // RoundedTriangle
    {
        const double aspect = std::clamp(ratio > 0.0 ? ratio : 1.1547, 0.75, 2.6);
        out.ratio = aspect;
        double baseScale = span / aspect;
        RoundedPolygon finalPoly;
        for (int iter = 0; iter < 4; ++iter) {
            VPath base {
                {-aspect * 0.5 * baseScale, -0.5 * baseScale},
                {aspect * 0.5 * baseScale, -0.5 * baseScale},
                {0.0, 0.5 * baseScale},
            };
            RoundedPolygon rp = buildRoundedPolygon(base, cornerRadius, tol);
            if (!rp.valid) {
                return out;
            }
            const BBox b = pathBounds(rp.contour);
            const double actualSpan = std::max(b.width(), b.height());
            if (actualSpan <= 1e-9) {
                return out;
            }
            finalPoly = std::move(rp);
            if (iter == 3 || std::abs(actualSpan - span) <= 1e-6 * span) {
                break;
            }
            baseScale *= span / actualSpan;
        }
        if (!finalPoly.valid) {
            return out;
        }
        out.cornerRadius = finalPoly.actualRadius;
        transformRoundedToWorld(finalPoly, center, angle, out);
        out.valid = out.contour.size() >= 3;
        return out;
    }
}

// ---------------------------------------------------------------------------
// Spatial segment index

struct Segment
{
    V2 a;
    V2 b;
    BBox box;
};

class SegmentIndex
{
public:
    void build(const std::vector<ObstaclePolyline>& obstacles, const BBox& clipBox, double cellSize)
    {
        segments_.clear();
        for (const auto& curve : obstacles) {
            if (!curve.box.overlaps(clipBox, 1e-9)) {
                continue;
            }
            const std::size_t n = curve.pts.size();
            if (n < 2) {
                continue;
            }
            const std::size_t segCount = curve.closed ? n : n - 1;
            for (std::size_t i = 0; i < segCount; ++i) {
                Segment s;
                s.a = curve.pts[i];
                s.b = curve.pts[(i + 1) % n];
                if (near(s.a, s.b, 1e-12)) {
                    continue;
                }
                s.box = pathBounds({s.a, s.b});
                segments_.push_back(s);
            }
        }
        bounds_ = clipBox;
        cellSize_ = std::max(cellSize, 1e-6);
        cols_ = std::max(1, static_cast<int>(std::ceil(bounds_.width() / cellSize_)) + 1);
        rows_ = std::max(1, static_cast<int>(std::ceil(bounds_.height() / cellSize_)) + 1);
        if (static_cast<long long>(cols_) * rows_ > 2500000LL) {
            const double factor = std::sqrt(
                static_cast<double>(static_cast<long long>(cols_) * rows_) / 2000000.0
            );
            cellSize_ *= factor;
            cols_ = std::max(1, static_cast<int>(std::ceil(bounds_.width() / cellSize_)) + 1);
            rows_ = std::max(1, static_cast<int>(std::ceil(bounds_.height() / cellSize_)) + 1);
        }
        cells_.assign(static_cast<std::size_t>(cols_) * rows_, {});
        for (int si = 0; si < static_cast<int>(segments_.size()); ++si) {
            const Segment& s = segments_[si];
            const int x0 = std::clamp(
                static_cast<int>(std::floor((s.box.minX - bounds_.minX) / cellSize_)),
                0,
                cols_ - 1
            );
            const int x1 = std::clamp(
                static_cast<int>(std::floor((s.box.maxX - bounds_.minX) / cellSize_)),
                0,
                cols_ - 1
            );
            const int y0 = std::clamp(
                static_cast<int>(std::floor((s.box.minY - bounds_.minY) / cellSize_)),
                0,
                rows_ - 1
            );
            const int y1 = std::clamp(
                static_cast<int>(std::floor((s.box.maxY - bounds_.minY) / cellSize_)),
                0,
                rows_ - 1
            );
            for (int y = y0; y <= y1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    cells_[static_cast<std::size_t>(y) * cols_ + x].push_back(si);
                }
            }
        }
        marks_.assign(segments_.size(), 0);
        stamp_ = 0;
    }

    void query(const BBox& box, std::vector<int>& out) const
    {
        out.clear();
        if (segments_.empty() || !box.overlaps(bounds_, 1e-9)) {
            return;
        }
        ++stamp_;
        if (stamp_ == std::numeric_limits<int>::max()) {
            std::fill(marks_.begin(), marks_.end(), 0);
            stamp_ = 1;
        }
        const int x0 = std::clamp(
            static_cast<int>(std::floor((box.minX - bounds_.minX) / cellSize_)),
            0,
            cols_ - 1
        );
        const int x1 = std::clamp(
            static_cast<int>(std::floor((box.maxX - bounds_.minX) / cellSize_)),
            0,
            cols_ - 1
        );
        const int y0 = std::clamp(
            static_cast<int>(std::floor((box.minY - bounds_.minY) / cellSize_)),
            0,
            rows_ - 1
        );
        const int y1 = std::clamp(
            static_cast<int>(std::floor((box.maxY - bounds_.minY) / cellSize_)),
            0,
            rows_ - 1
        );
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                for (int si : cells_[static_cast<std::size_t>(y) * cols_ + x]) {
                    if (marks_[static_cast<std::size_t>(si)] == stamp_) {
                        continue;
                    }
                    if (!segments_[static_cast<std::size_t>(si)].box.overlaps(box, 1e-9)) {
                        continue;
                    }
                    marks_[static_cast<std::size_t>(si)] = stamp_;
                    out.push_back(si);
                }
            }
        }
    }

    const std::vector<Segment>& segments() const
    {
        return segments_;
    }

private:
    std::vector<Segment> segments_;
    BBox bounds_;
    double cellSize_ = 1.0;
    int cols_ = 1;
    int rows_ = 1;
    std::vector<std::vector<int>> cells_;
    mutable std::vector<int> marks_;
    mutable int stamp_ = 0;
};

struct ShapeSpec
{
    HolePattern pattern = HolePattern::Circle;
    V2 center;
    double span = 0.0;
    double ratio = 1.0;
    double cornerRadius = 0.0;
    double angle = 0.0;
};

ShapeSpec specFromBuild(const ShapeBuild& b)
{
    ShapeSpec s;
    s.pattern = b.pattern;
    s.center = b.center;
    s.span = b.span;
    s.ratio = b.ratio;
    s.cornerRadius = b.cornerRadius;
    s.angle = b.angle;
    return s;
}

ShapeBuild buildShape(const ShapeSpec& spec, double tol)
{
    return buildShape(
        spec.pattern,
        spec.center,
        spec.span,
        spec.ratio,
        spec.cornerRadius,
        spec.angle,
        tol
    );
}

// ---------------------------------------------------------------------------
// Shape validation and placement

struct PlacedHole
{
    ShapeBuild build;
    BBox box;
};

struct LayoutContext
{
    const HoleLayoutRegion* region = nullptr;
    const std::vector<ObstaclePolyline>* obstacles = nullptr;
    SegmentIndex index;
    std::vector<PlacedHole> placed;
    HoleLayoutParams params;
    double sampleTol = 0.005;
    double shapeTol = 0.002;
    double borderMargin = 0.0;
    double spacingMargin = 0.0;
    VPath outer;
    VPaths holes;
    BBox regionBox;
    mutable std::map<std::string, double> cornerSpanCache;

    void initialize(
        const HoleLayoutRegion& r,
        const std::vector<ObstaclePolyline>& obs,
        const HoleLayoutParams& p,
        double sketchTol,
        double diagonal
    )
    {
        region = &r;
        obstacles = &obs;
        params = p;
        sampleTol = sketchTol;
        shapeTol = std::clamp(diagonal * 5e-5, 5e-4, 0.02);
        borderMargin = shapeTol + sampleTol + 1e-5;
        spacingMargin = 2.0 * shapeTol + 1e-5;
        outer = regionOuter(r);
        holes = regionHoles(r);
        regionBox = pathBounds(outer);
        const double maxDim = std::max(regionBox.width(), regionBox.height());
        const double cell = std::max(maxDim / 40.0, std::min(p.maxSpan, 1e6) / 2.0);
        index.build(obs, regionBox, std::max(cell, 1e-3));
    }

    bool centerInsideRegion(const V2& p) const
    {
        if (locatePointInPath(p, outer, 1e-9) != PointLoc::Inside) {
            return false;
        }
        for (const auto& h : holes) {
            if (locatePointInPath(p, h, 1e-9) != PointLoc::Outside) {
                return false;
            }
        }
        return true;
    }

    bool cornerRadiusInRange(const ShapeBuild& b) const
    {
        if (params.pattern == HolePattern::Circle || params.pattern == HolePattern::Ellipse) {
            return true;
        }
        return b.cornerRadius >= params.cornerRadiusMin - 1e-7
            && b.cornerRadius <= params.cornerRadiusMax + 1e-7;
    }

    double minCornerSpan(HolePattern pattern, double ratio) const
    {
        if (pattern == HolePattern::Circle || pattern == HolePattern::Ellipse
            || pattern == HolePattern::Slot) {
            return 0.0;
        }
        const double minR = params.cornerRadiusMin;
        if (minR <= 0.0) {
            return 0.0;
        }
        std::ostringstream keyStream;
        keyStream << static_cast<int>(pattern) << ':' << ratio << ':' << minR;
        const std::string key = keyStream.str();
        auto it = cornerSpanCache.find(key);
        if (it != cornerSpanCache.end()) {
            return it->second;
        }
        double result = 0.0;
        if (pattern == HolePattern::RoundedRectangle) {
            const double r = std::clamp(ratio, 0.05, 1.0);
            result = 2.0 * minR / r;
        }
        else if (pattern == HolePattern::RegularHexagon) {
            // Maximum fillet radius of a regular hexagon is its inradius
            // (sqrt(3)/4 of the caliper span).
            result = minR * 4.0 / std::sqrt(3.0);
        }
        else {
            // Rounded triangle: find the smallest span whose maximum fillet
            // radius reaches the requested minimum corner radius.
            auto cornerOk = [&](double span) {
                ShapeBuild b = buildShape(
                    pattern,
                    {0.0, 0.0},
                    span,
                    ratio,
                    minR,
                    0.0,
                    shapeTol
                );
                return b.valid && b.cornerRadius >= minR - 1e-7
                    && b.cornerRadius <= params.cornerRadiusMax + 1e-7;
            };
            if (cornerOk(params.maxSpan)) {
                double lo = 0.0;
                double hi = params.maxSpan;
                for (int i = 0; i < 14; ++i) {
                    const double mid = 0.5 * (lo + hi);
                    if (cornerOk(mid)) {
                        hi = mid;
                    }
                    else {
                        lo = mid;
                    }
                }
                result = hi;
            }
            else {
                result = params.maxSpan + 1.0;
            }
        }
        cornerSpanCache[key] = result;
        return result;
    }

    bool shapeValid(const ShapeBuild& b) const
    {
        if (!b.valid || b.contour.size() < 3) {
            return false;
        }
        if (!centerInsideRegion(b.center)) {
            return false;
        }
        const double borderReq = params.borderDistance + borderMargin;
        const BBox expandBox = b.box.expanded(borderReq + 1e-6);
        std::vector<int> segIds;
        index.query(expandBox, segIds);
        const auto& segs = index.segments();
        for (int si : segIds) {
            const Segment& s = segs[static_cast<std::size_t>(si)];
            if (pointStrictlyInsidePolygon(s.a, b.contour)
                || pointStrictlyInsidePolygon(s.b, b.contour)) {
                return false;
            }
            for (std::size_t i = 0; i < b.contour.size(); ++i) {
                const V2& p = b.contour[i];
                const V2& q = b.contour[(i + 1) % b.contour.size()];
                if (segmentSegmentDistance(p, q, s.a, s.b) < borderReq) {
                    return false;
                }
            }
        }

        const double spacingReq = params.minSpacing + spacingMargin;
        for (const auto& placed : placed) {
            if (!placed.box.overlaps(b.box, spacingReq + 1e-6)) {
                continue;
            }
            if (pointStrictlyInsidePolygon(b.center, placed.build.contour)) {
                return false;
            }
            for (const auto& v : placed.build.contour) {
                if (pointStrictlyInsidePolygon(v, b.contour)) {
                    return false;
                }
            }
            for (std::size_t i = 0; i < b.contour.size(); ++i) {
                const V2& p = b.contour[i];
                const V2& q = b.contour[(i + 1) % b.contour.size()];
                for (std::size_t j = 0; j < placed.build.contour.size(); ++j) {
                    const V2& r = placed.build.contour[j];
                    const V2& s = placed.build.contour[(j + 1) % placed.build.contour.size()];
                    if (segmentSegmentDistance(p, q, r, s) < spacingReq) {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    bool shapeValid(const ShapeSpec& spec) const
    {
        return shapeValid(buildShape(spec, shapeTol));
    }

    /// Compute the maximum span of a circle at center for the current obstacles
    /// and placed holes using exact point-to-curve distances.
    double fitCircleMaxSpan(const V2& center) const
    {
        if (!centerInsideRegion(center)) {
            return 0.0;
        }
        double best = kInf;
        std::vector<int> segIds;
        const BBox queryBox = regionBox.expanded(params.maxSpan + params.borderDistance + 1.0);
        index.query(queryBox, segIds);
        const auto& segs = index.segments();
        for (int si : segIds) {
            const Segment& s = segs[static_cast<std::size_t>(si)];
            best = std::min(best, pointSegmentDistance(center, s.a, s.b));
        }
        double radius = best - params.borderDistance - borderMargin;
        for (const auto& placed : placed) {
            double d = kInf;
            for (std::size_t i = 0; i < placed.build.contour.size(); ++i) {
                d = std::min(
                    d,
                    pointSegmentDistance(
                        center,
                        placed.build.contour[i],
                        placed.build.contour[(i + 1) % placed.build.contour.size()]
                    )
                );
            }
            if (pointStrictlyInsidePolygon(center, placed.build.contour)) {
                return 0.0;
            }
            radius = std::min(radius, d - params.minSpacing - spacingMargin);
        }
        radius = std::min(radius, params.maxSpan * 0.5);
        if (!std::isfinite(radius) || radius <= 0.0) {
            return 0.0;
        }
        return radius * 2.0;
    }
};

// ---------------------------------------------------------------------------
// Region validation helpers

bool validateParams(const HoleLayoutParams& params, std::string& error)
{
    const auto finite = [](double v) {
        return std::isfinite(v);
    };
    if (!finite(params.minSize) || params.minSize <= 0.0) {
        error = "Minimum size must be greater than zero.";
        return false;
    }
    if (!finite(params.maxSpan) || params.maxSpan < params.minSize - 1e-12) {
        error = "Maximum span must be greater than or equal to the minimum size.";
        return false;
    }
    if (!finite(params.borderDistance) || params.borderDistance < 0.0) {
        error = "Border distance cannot be negative.";
        return false;
    }
    if (!finite(params.minSpacing) || params.minSpacing < 0.0) {
        error = "Minimum hole spacing cannot be negative.";
        return false;
    }
    if (params.pattern != HolePattern::Circle && params.pattern != HolePattern::Ellipse) {
        if (!finite(params.cornerRadiusMin) || params.cornerRadiusMin < 0.0
            || !finite(params.cornerRadiusMax)
            || params.cornerRadiusMax < params.cornerRadiusMin - 1e-12) {
            error = "Corner radius range is invalid (maximum must be >= minimum and both >= 0).";
            return false;
        }
        if (params.pattern == HolePattern::Slot && params.cornerRadiusMax <= 1e-9) {
            error = "Slot pattern requires a positive corner radius range (slot width is 2 x radius).";
            return false;
        }
        const double minRequired = params.cornerRadiusMin;
        if (minRequired > 0.0) {
            double maxPossible = 0.0;
            switch (params.pattern) {
                case HolePattern::Slot:
                case HolePattern::RoundedRectangle:
                    maxPossible = params.maxSpan * 0.5;
                    break;
                case HolePattern::RegularHexagon:
                    maxPossible = params.maxSpan * std::sqrt(3.0) * 0.25;
                    break;
                case HolePattern::RoundedTriangle:
                    maxPossible = params.maxSpan * 0.5;
                    break;
                default:
                    maxPossible = params.maxSpan;
                    break;
            }
            if (minRequired > maxPossible + 1e-9) {
                error = "Corner radius minimum is too large for the selected pattern and maximum span.";
                return false;
            }
        }
    }
    return true;
}

}  // namespace

std::vector<HoleLayoutRegion> extractHoleLayoutRegions(const SketchObject& sketch)
{
    AnalyzedSketch analyzed;
    analyzeSketch(sketch, analyzed);
    return analyzed.regions;
}

int findHoleLayoutRegionAtPoint(
    const std::vector<HoleLayoutRegion>& regions,
    const Base::Vector3d& point
)
{
    const V2 p {point.x, point.y};
    for (std::size_t i = 0; i < regions.size(); ++i) {
        if (pointInRegion(regions[i], p)) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

std::vector<std::array<Base::Vector3d, 3>> triangulateHoleLayoutRegion(
    const HoleLayoutRegion& region
)
{
    std::vector<std::array<Base::Vector3d, 3>> triangles;
    if (region.outer.size() < 3) {
        return triangles;
    }
    VPath outer = regionOuter(region);
    if (outer.size() < 3) {
        return triangles;
    }
    // Clipper2's triangulation expects a positive-area (CCW) outer loop and
    // negative-area (CW) inner hole loops.
    Clipper2Lib::PathsD paths;
    paths.push_back(toPathD(outer));
    for (VPath hole : regionHoles(region)) {
        std::reverse(hole.begin(), hole.end());
        paths.push_back(toPathD(hole));
    }
    Clipper2Lib::PathsD solution;
    const Clipper2Lib::TriangulateResult tr
        = Clipper2Lib::Triangulate(paths, kClipperPrecision, solution, true);
    if (tr != Clipper2Lib::TriangulateResult::success) {
        return triangles;
    }
    triangles.reserve(solution.size());
    for (const auto& tri : solution) {
        if (tri.size() != 3) {
            continue;
        }
        std::array<Base::Vector3d, 3> t;
        for (int i = 0; i < 3; ++i) {
            t[static_cast<std::size_t>(i)]
                = Base::Vector3d(tri[static_cast<std::size_t>(i)].x, tri[static_cast<std::size_t>(i)].y, 0.0);
        }
        triangles.push_back(t);
    }
    return triangles;
}

// ---------------------------------------------------------------------------
// Grid-based heuristic packing

namespace
{

void edt1D(const double* f, double* d, int n, int* v, double* z)
{
    constexpr double BIG = 1e100;
    constexpr double INF = 1e12;
    int k = 0;
    v[0] = 0;
    z[0] = -BIG;
    z[1] = BIG;
    for (int q = 1; q < n; ++q) {
        double s = 0.0;
        for (;;) {
            const int p = v[k];
            const double fq = std::min(f[q], INF);
            const double fp = std::min(f[p], INF);
            s = ((fq + static_cast<double>(q) * q)
                 - (fp + static_cast<double>(p) * p))
                / (2.0 * static_cast<double>(q - p));
            if (s <= z[k] && k > 0) {
                --k;
            }
            else {
                break;
            }
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = BIG;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) {
            ++k;
        }
        const int p = v[k];
        const double diff = static_cast<double>(q - p);
        const double val = diff * diff + std::min(f[p], INF);
        d[q] = val >= INF * 0.5 ? INF : val;
    }
}

std::vector<double> distanceTransform(
    const std::vector<uint8_t>& mask,
    int nx,
    int ny,
    double cell
)
{
    const int total = nx * ny;
    std::vector<double> dist(static_cast<std::size_t>(total), kInf);
    if (total <= 0) {
        return dist;
    }
    bool anySeed = false;
    for (uint8_t m : mask) {
        if (m) {
            anySeed = true;
            break;
        }
    }
    if (!anySeed) {
        return dist;
    }
    constexpr double INF = 1e12;
    const int maxN = std::max(nx, ny);
    std::vector<double> f(static_cast<std::size_t>(maxN), INF);
    std::vector<double> tmp(static_cast<std::size_t>(maxN), INF);
    std::vector<double> d(static_cast<std::size_t>(maxN), INF);
    std::vector<double> z(static_cast<std::size_t>(maxN) + 2, 0.0);
    std::vector<int> v(static_cast<std::size_t>(maxN), 0);
    std::vector<double> intermediate(static_cast<std::size_t>(total), INF);

    for (int y = 0; y < ny; ++y) {
        for (int x = 0; x < nx; ++x) {
            f[static_cast<std::size_t>(x)]
                = mask[static_cast<std::size_t>(y) * nx + x] ? 0.0 : INF;
        }
        edt1D(f.data(), d.data(), nx, v.data(), z.data());
        for (int x = 0; x < nx; ++x) {
            intermediate[static_cast<std::size_t>(y) * nx + x] = d[static_cast<std::size_t>(x)];
        }
    }
    for (int x = 0; x < nx; ++x) {
        for (int y = 0; y < ny; ++y) {
            f[static_cast<std::size_t>(y)]
                = intermediate[static_cast<std::size_t>(y) * nx + x];
        }
        edt1D(f.data(), d.data(), ny, v.data(), z.data());
        for (int y = 0; y < ny; ++y) {
            const double sq = d[static_cast<std::size_t>(y)];
            dist[static_cast<std::size_t>(y) * nx + x]
                = sq >= INF * 0.5 ? kInf : std::sqrt(sq) * cell;
        }
    }
    (void)tmp;
    return dist;
}

double patternStopRhoFraction(HolePattern pattern)
{
    switch (pattern) {
        case HolePattern::Circle:
            return 0.48;
        case HolePattern::Ellipse:
            return 0.10;
        case HolePattern::RoundedRectangle:
            return 0.12;
        case HolePattern::Slot:
            return 0.03;
        case HolePattern::RegularHexagon:
            return 0.40;
        case HolePattern::RoundedTriangle:
            return 0.07;
    }
    return 0.05;
}

struct SeedInfo
{
    bool ok = false;
    V2 point;
    int anchorIdx = -1;
    double maxRho = 0.0;
};

class GridField
{
public:
    int nx = 0;
    int ny = 0;
    double cell = 1.0;
    double minX = 0.0;
    double minY = 0.0;
    BBox bounds;
    std::vector<uint8_t> inRegion;
    std::vector<uint8_t> baseMask;
    std::vector<uint8_t> placedMask;
    std::vector<uint8_t> dead;
    std::vector<double> baseDist;
    std::vector<double> placedDist;
    bool hasPlacedCells = false;

    int cellIndex(const V2& p) const
    {
        if (nx <= 0 || ny <= 0) {
            return -1;
        }
        const int ix = static_cast<int>(std::floor((p.x - minX) / cell));
        const int iy = static_cast<int>(std::floor((p.y - minY) / cell));
        if (ix < 0 || ix >= nx || iy < 0 || iy >= ny) {
            return -1;
        }
        return iy * nx + ix;
    }

    V2 cellCenter(int idx) const
    {
        const int ix = idx % nx;
        const int iy = idx / nx;
        return {minX + (ix + 0.5) * cell, minY + (iy + 0.5) * cell};
    }

    void markSegment(std::vector<uint8_t>& mask, const V2& a, const V2& b)
    {
        const double dx = (b.x - a.x) / cell;
        const double dy = (b.y - a.y) / cell;
        const int steps = std::max(1, static_cast<int>(std::ceil(std::max(std::abs(dx), std::abs(dy)) / 0.32)));
        for (int k = 0; k <= steps; ++k) {
            const double t = static_cast<double>(k) / steps;
            const V2 p {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
            const int ix = std::clamp(
                static_cast<int>(std::floor((p.x - minX) / cell)),
                0,
                nx - 1
            );
            const int iy = std::clamp(
                static_cast<int>(std::floor((p.y - minY) / cell)),
                0,
                ny - 1
            );
            mask[static_cast<std::size_t>(iy) * nx + ix] = 1;
        }
    }

    void build(
        const HoleLayoutRegion& region,
        const AnalyzedSketch& analyzed,
        double borderDistance,
        double minSize
    )
    {
        inRegion.clear();
        baseMask.clear();
        placedMask.clear();
        dead.clear();
        baseDist.clear();
        placedDist.clear();

        const VPath outer = regionOuter(region);
        const VPaths holes = regionHoles(region);
        bounds = pathBounds(outer);
        if (!bounds.valid()) {
            return;
        }
        const double w = std::max(bounds.width(), 1e-6);
        const double h = std::max(bounds.height(), 1e-6);
        cell = std::max(1e-4, minSize / 4.5);
        double nxD = std::ceil(w / cell);
        double nyD = std::ceil(h / cell);
        const double maxCells = 90000.0;
        if (nxD * nyD > maxCells) {
            cell = std::sqrt(w * h / maxCells);
            nxD = std::ceil(w / cell);
            nyD = std::ceil(h / cell);
        }
        cell = std::max(cell, std::max(w, h) / 420.0);
        nx = std::max(1, static_cast<int>(std::ceil(w / cell)));
        ny = std::max(1, static_cast<int>(std::ceil(h / cell)));
        minX = bounds.minX;
        minY = bounds.minY;
        const int total = nx * ny;
        inRegion.assign(static_cast<std::size_t>(total), 0);
        baseMask.assign(static_cast<std::size_t>(total), 0);
        placedMask.assign(static_cast<std::size_t>(total), 0);
        dead.assign(static_cast<std::size_t>(total), 0);
        placedDist.assign(static_cast<std::size_t>(total), kInf);
        hasPlacedCells = false;

        // Scanline fill of outer minus holes using even-odd rule over all
        // boundary loops.
        std::vector<double> xs;
        for (int iy = 0; iy < ny; ++iy) {
            const double y = minY + (iy + 0.5) * cell;
            xs.clear();
            auto addLoop = [&](const VPath& poly) {
                if (poly.size() < 3) {
                    return;
                }
                for (std::size_t i = 0; i < poly.size(); ++i) {
                    const V2& a = poly[i];
                    const V2& b = poly[(i + 1) % poly.size()];
                    if ((a.y <= y && b.y > y) || (b.y <= y && a.y > y)) {
                        const double t = (y - a.y) / (b.y - a.y);
                        xs.push_back(a.x + (b.x - a.x) * t);
                    }
                }
            };
            addLoop(outer);
            for (const auto& hole : holes) {
                addLoop(hole);
            }
            std::sort(xs.begin(), xs.end());
            for (std::size_t k = 0; k + 1 < xs.size(); k += 2) {
                const double x0 = xs[k];
                const double x1 = xs[k + 1];
                if (x1 <= x0) {
                    continue;
                }
                int ix0 = static_cast<int>(
                    std::ceil((x0 - minX) / cell - 0.5)
                );
                int ix1 = static_cast<int>(
                    std::ceil((x1 - minX) / cell - 0.5)
                );
                ix0 = std::clamp(ix0, 0, nx);
                ix1 = std::clamp(ix1, 0, nx);
                for (int ix = ix0; ix < ix1; ++ix) {
                    inRegion[static_cast<std::size_t>(iy) * nx + ix] = 1;
                }
            }
        }

        // Rasterize original curves as distance-field sources.
        const BBox expanded = bounds.expanded(cell * 2.0);
        for (const auto& obs : analyzed.obstacles) {
            if (!obs.box.overlaps(expanded)) {
                continue;
            }
            const std::size_t n = obs.pts.size();
            if (n < 2) {
                continue;
            }
            const std::size_t segCount = obs.closed ? n : n - 1;
            for (std::size_t i = 0; i < segCount; ++i) {
                markSegment(baseMask, obs.pts[i], obs.pts[(i + 1) % n]);
            }
        }
        baseDist = distanceTransform(baseMask, nx, ny, cell);
        (void)borderDistance;
    }

    double rhoAt(int idx, const HoleLayoutParams& params) const
    {
        if (idx < 0 || idx >= static_cast<int>(inRegion.size())) {
            return -1.0;
        }
        if (!inRegion[static_cast<std::size_t>(idx)] || dead[static_cast<std::size_t>(idx)]) {
            return -1.0;
        }
        double rho = baseDist[static_cast<std::size_t>(idx)] - params.borderDistance;
        if (rho <= 0.0) {
            return rho;
        }
        if (hasPlacedCells) {
            rho = std::min(
                rho,
                placedDist[static_cast<std::size_t>(idx)] - params.minSpacing
            );
        }
        return rho;
    }

    bool allowedPoint(const V2& p, const HoleLayoutParams& params, double lenient) const
    {
        const int idx = cellIndex(p);
        if (idx < 0 || !inRegion[static_cast<std::size_t>(idx)]) {
            return false;
        }
        if (baseDist[static_cast<std::size_t>(idx)] < params.borderDistance - lenient) {
            return false;
        }
        if (hasPlacedCells
            && placedDist[static_cast<std::size_t>(idx)] < params.minSpacing - lenient) {
            return false;
        }
        return true;
    }

    bool findBestSeed(const HoleLayoutParams& params, SeedInfo& out) const
    {
        double maxRho = -kInf;
        int maxIdx = -1;
        const int total = nx * ny;
        for (int idx = 0; idx < total; ++idx) {
            if (!inRegion[static_cast<std::size_t>(idx)]
                || dead[static_cast<std::size_t>(idx)]) {
                continue;
            }
            const double r = rhoAt(idx, params);
            if (r > maxRho) {
                maxRho = r;
                maxIdx = idx;
            }
        }
        if (maxIdx < 0) {
            return false;
        }
        const double stopRho
            = params.minSize * patternStopRhoFraction(params.pattern) - cell * 0.25;
        if (maxRho <= 0.0 || maxRho < std::max(stopRho, 0.0)) {
            return false;
        }
        const double threshold = maxRho - std::max(0.65 * cell, 0.06 * maxRho);
        std::vector<uint8_t> visited(static_cast<std::size_t>(total), 0);
        std::queue<int> q;
        q.push(maxIdx);
        visited[static_cast<std::size_t>(maxIdx)] = 1;
        double sumX = 0.0;
        double sumY = 0.0;
        int count = 0;
        while (!q.empty()) {
            const int idx = q.front();
            q.pop();
            const V2 c = cellCenter(idx);
            sumX += c.x;
            sumY += c.y;
            ++count;
            const int ix = idx % nx;
            const int iy = idx / nx;
            const int neighbors[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
            for (const auto& off : neighbors) {
                const int nix = ix + off[0];
                const int niy = iy + off[1];
                if (nix < 0 || nix >= nx || niy < 0 || niy >= ny) {
                    continue;
                }
                const int nidx = niy * nx + nix;
                if (visited[static_cast<std::size_t>(nidx)]) {
                    continue;
                }
                if (rhoAt(nidx, params) < threshold) {
                    continue;
                }
                visited[static_cast<std::size_t>(nidx)] = 1;
                q.push(nidx);
            }
        }
        out.ok = true;
        out.anchorIdx = maxIdx;
        out.maxRho = maxRho;
        out.point = count > 0 ? V2 {sumX / count, sumY / count} : cellCenter(maxIdx);
        return true;
    }

    void markDead(const V2& point, double radius)
    {
        const int ix0 = std::clamp(
            static_cast<int>(std::floor((point.x - radius - minX) / cell)),
            0,
            nx - 1
        );
        const int ix1 = std::clamp(
            static_cast<int>(std::floor((point.x + radius - minX) / cell)),
            0,
            nx - 1
        );
        const int iy0 = std::clamp(
            static_cast<int>(std::floor((point.y - radius - minY) / cell)),
            0,
            ny - 1
        );
        const int iy1 = std::clamp(
            static_cast<int>(std::floor((point.y + radius - minY) / cell)),
            0,
            ny - 1
        );
        const double r2 = radius * radius;
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) {
                const V2 c {minX + (ix + 0.5) * cell, minY + (iy + 0.5) * cell};
                if (dist2(c, point) <= r2) {
                    dead[static_cast<std::size_t>(iy) * nx + ix] = 1;
                }
            }
        }
    }

    void rasterizePlaced(const ShapeBuild& build)
    {
        hasPlacedCells = true;
        BBox box = build.box;

        const int ix0 = std::clamp(
            static_cast<int>(std::floor((box.minX - minX) / cell)) - 1,
            0,
            nx - 1
        );
        const int ix1 = std::clamp(
            static_cast<int>(std::floor((box.maxX - minX) / cell)) + 1,
            0,
            nx - 1
        );
        const int iy0 = std::clamp(
            static_cast<int>(std::floor((box.minY - minY) / cell)) - 1,
            0,
            ny - 1
        );
        const int iy1 = std::clamp(
            static_cast<int>(std::floor((box.maxY - minY) / cell)) + 1,
            0,
            ny - 1
        );
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) {
                const V2 c {minX + (ix + 0.5) * cell, minY + (iy + 0.5) * cell};
                if (pointStrictlyInsidePolygon(c, build.contour)
                    || locatePointInPath(c, build.contour, 1e-9) == PointLoc::On) {
                    placedMask[static_cast<std::size_t>(iy) * nx + ix] = 1;
                }
            }
        }
        for (std::size_t i = 0; i < build.contour.size(); ++i) {
            markSegment(
                placedMask,
                build.contour[i],
                build.contour[(i + 1) % build.contour.size()]
            );
        }
    }

    void updatePlacedDist()
    {
        placedDist = distanceTransform(placedMask, nx, ny, cell);
    }
};

bool gridShapeFits(
    const GridField& grid,
    const ShapeSpec& spec,
    const HoleLayoutParams& params,
    double lenient
)
{
    const double gridTol = std::max(grid.cell * 0.35, 1e-4);
    const ShapeBuild build = buildShape(spec, gridTol);
    if (!build.valid || build.contour.size() < 3) {
        return false;
    }
    if (params.pattern != HolePattern::Circle && params.pattern != HolePattern::Ellipse) {
        if (build.cornerRadius < params.cornerRadiusMin - 1e-7
            || build.cornerRadius > params.cornerRadiusMax + 1e-7) {
            return false;
        }
    }
    if (!grid.allowedPoint(build.center, params, lenient)) {
        return false;
    }
    for (const V2& p : build.contour) {
        if (!grid.allowedPoint(p, params, lenient)) {
            return false;
        }
    }
    const std::size_t step = std::max<std::size_t>(1, build.contour.size() / 10);
    for (std::size_t i = 0; i < build.contour.size(); i += step) {
        const V2 mid = build.center + (build.contour[i] - build.center) * 0.55;
        if (!grid.allowedPoint(mid, params, lenient)) {
            return false;
        }
        const V2 inner = build.center + (build.contour[i] - build.center) * 0.25;
        if (!grid.allowedPoint(inner, params, lenient)) {
            return false;
        }
    }
    return true;
}

double patternScore(HolePattern pattern, double span, double ratio, double cornerRadius)
{
    switch (pattern) {
        case HolePattern::Circle:
            return span * span;
        case HolePattern::Ellipse:
            return span * span * std::clamp(ratio, 0.05, 1.0);
        case HolePattern::Slot:
            return span * std::max(2.0 * cornerRadius, 1e-9);
        case HolePattern::RoundedRectangle:
            return span * span * std::clamp(ratio, 0.05, 1.0);
        case HolePattern::RegularHexagon:
            return span * span * 0.8660254037844386;
        case HolePattern::RoundedTriangle:
            return span * span / std::max(ratio, 0.5);
    }
    return span * span;
}

double hash01(const V2& p, int index)
{
    double v = std::sin(p.x * 12.9898 + p.y * 78.233 + index * 37.719) * 43758.5453123;
    v -= std::floor(v);
    if (!std::isfinite(v)) {
        v = 0.0;
    }
    return std::clamp(v, 0.0, 1.0);
}

double chooseCornerRadius(const HoleLayoutParams& params, int holeIndex, const V2& seed)
{
    if (params.pattern == HolePattern::Circle || params.pattern == HolePattern::Ellipse) {
        return 0.0;
    }
    const double rMin = params.cornerRadiusMin;
    const double rMax = params.cornerRadiusMax;
    if (rMax <= rMin + 1e-12) {
        return rMax;
    }
    double u = 0.5 + 0.6180339887498949 * (holeIndex + 1)
        + 0.11 * hash01(seed, holeIndex + 3);
    u -= std::floor(u);
    u = std::clamp(u, 0.0, 1.0);
    return rMin + (rMax - rMin) * u;
}

std::vector<double> candidateRadii(
    const HoleLayoutParams& params,
    double target,
    const V2& seed,
    int holeIndex
)
{
    if (params.pattern == HolePattern::Circle || params.pattern == HolePattern::Ellipse) {
        return {0.0};
    }
    std::vector<double> radii;
    const double rMin = params.cornerRadiusMin;
    const double rMax = params.cornerRadiusMax;
    if (params.pattern == HolePattern::Slot && target <= 1e-9) {
        target = std::min(rMax, std::max(rMin, 1e-4));
    }
    radii.push_back(target);
    if (target > rMin + 1e-9) {
        radii.push_back(rMin);
    }
    if (params.pattern == HolePattern::Slot && rMin <= 1e-9) {
        const double positiveFallback = std::min(rMax, std::max(1e-4, rMax * 0.05));
        if (positiveFallback > 1e-9 && positiveFallback <= rMax + 1e-9
            && std::abs(positiveFallback - target) > 1e-9) {
            radii.push_back(positiveFallback);
        }
    }
    // Keep only values within the requested range.
    radii.erase(
        std::remove_if(
            radii.begin(),
            radii.end(),
            [&](double r) {
                return r < rMin - 1e-9 || r > rMax + 1e-9
                    || (params.pattern == HolePattern::Slot && r <= 1e-9);
            }
        ),
        radii.end()
    );
    if (radii.empty()) {
        radii.push_back(std::max(target, rMin));
    }
    (void)seed;
    (void)holeIndex;
    return radii;
}

bool exactSpecFits(
    const LayoutContext& ctx,
    const ShapeSpec& spec,
    ShapeBuild* outBuild = nullptr
)
{
    ShapeBuild b = buildShape(spec, ctx.shapeTol);
    if (!b.valid || b.contour.size() < 3) {
        return false;
    }
    if (!ctx.cornerRadiusInRange(b)) {
        return false;
    }
    if (!ctx.shapeValid(b)) {
        return false;
    }
    if (outBuild) {
        *outBuild = std::move(b);
    }
    return true;
}

bool fitHoleAtSeed(
    LayoutContext& ctx,
    const GridField& grid,
    const V2& seed,
    int holeIndex,
    ShapeSpec& outSpec,
    double& outScore
)
{
    const HoleLayoutParams& params = ctx.params;
    if (!ctx.centerInsideRegion(seed)) {
        return false;
    }
    const double lenient = grid.cell * 0.45;
    const double targetR = chooseCornerRadius(params, holeIndex, seed);
    const std::vector<double> radii = candidateRadii(params, targetR, seed, holeIndex);
    double bestScore = -1.0;
    bool found = false;
    ShapeSpec bestSpec;

    for (double radiusChoice : radii) {
        if (params.pattern == HolePattern::Circle) {
            const double maxL = ctx.fitCircleMaxSpan(seed);
            double span = std::min(params.maxSpan, maxL);
            if (span < params.minSize - 1e-8) {
                continue;
            }
            ShapeSpec spec;
            spec.pattern = HolePattern::Circle;
            spec.center = seed;
            spec.span = span;
            spec.ratio = 1.0;
            spec.cornerRadius = 0.0;
            spec.angle = 0.0;
            if (!exactSpecFits(ctx, spec)) {
                // Conservative re-check with a short binary search.
                double lo = params.minSize;
                double hi = span;
                if (!exactSpecFits(
                        ctx,
                        ShapeSpec {params.pattern, seed, lo, 1.0, 0.0, 0.0}
                    )) {
                    continue;
                }
                for (int it = 0; it < 8; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    if (exactSpecFits(
                            ctx,
                            ShapeSpec {params.pattern, seed, mid, 1.0, 0.0, 0.0}
                        )) {
                        lo = mid;
                    }
                    else {
                        hi = mid;
                    }
                }
                spec.span = lo;
            }
            const double score = patternScore(params.pattern, spec.span, 1.0, 0.0);
            if (score > bestScore) {
                bestScore = score;
                bestSpec = spec;
                found = true;
            }
            continue;
        }

        std::vector<double> ratios;
        switch (params.pattern) {
            case HolePattern::Ellipse:
                ratios = {1.0, 0.80, 0.62, 0.46, 0.32};
                break;
            case HolePattern::RoundedRectangle:
                ratios = {1.0, 0.80, 0.62, 0.46, 0.32};
                break;
            case HolePattern::RoundedTriangle:
                ratios = {1.0, 1.25, 1.55, 1.9};
                break;
            case HolePattern::RegularHexagon:
            case HolePattern::Slot:
                ratios = {1.0};
                break;
            default:
                ratios = {1.0};
                break;
        }

        struct Candidate
        {
            ShapeSpec spec;
            double minSpan = 0.0;
            double approxMax = 0.0;
            double score = 0.0;
        };
        std::vector<Candidate> candidates;
        for (double ratio : ratios) {
            double radiusMinSpan = 0.0;
            if (params.pattern == HolePattern::Slot) {
                radiusMinSpan = 2.0 * radiusChoice;
            }
            else {
                radiusMinSpan = ctx.minCornerSpan(params.pattern, ratio);
            }
            const double minSpan = std::max(params.minSize, radiusMinSpan);
            if (minSpan > params.maxSpan + 1e-9) {
                continue;
            }
            for (int ai = 0; ai < 12; ++ai) {
                const double angle = ai * kPi / 12.0;
                auto gridFitsSpan = [&](double span) {
                    ShapeSpec spec;
                    spec.pattern = params.pattern;
                    spec.center = seed;
                    spec.span = span;
                    spec.ratio = ratio;
                    spec.cornerRadius = radiusChoice;
                    spec.angle = angle;
                    return gridShapeFits(grid, spec, params, lenient);
                };
                if (!gridFitsSpan(minSpan)) {
                    continue;
                }
                double approxMax = params.maxSpan;
                if (!gridFitsSpan(params.maxSpan)) {
                    double lo = minSpan;
                    double hi = params.maxSpan;
                    for (int it = 0; it < 7; ++it) {
                        const double mid = 0.5 * (lo + hi);
                        if (gridFitsSpan(mid)) {
                            lo = mid;
                        }
                        else {
                            hi = mid;
                        }
                    }
                    approxMax = lo;
                }
                if (approxMax < minSpan - 1e-9) {
                    continue;
                }
                Candidate c;
                c.spec = ShapeSpec {
                    params.pattern,
                    seed,
                    approxMax,
                    ratio,
                    radiusChoice,
                    angle,
                };
                c.minSpan = minSpan;
                c.approxMax = approxMax;
                c.score = patternScore(params.pattern, approxMax, ratio, radiusChoice);
                candidates.push_back(c);
            }
        }
        std::sort(
            candidates.begin(),
            candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.score > b.score; }
        );
        const std::size_t maxToTry = std::min<std::size_t>(candidates.size(), 16);
        for (std::size_t ci = 0; ci < maxToTry; ++ci) {
            const Candidate& cand = candidates[ci];
            const double minSpan = cand.minSpan;
            const double upperPad = std::max(grid.cell * 1.6, cand.approxMax * 0.06);
            const double upper = std::min(params.maxSpan, cand.approxMax + upperPad);
            ShapeSpec loSpec = cand.spec;
            loSpec.span = minSpan;
            if (!exactSpecFits(ctx, loSpec)) {
                continue;
            }
            double exactMax = minSpan;
            ShapeSpec upperSpec = cand.spec;
            upperSpec.span = upper;
            if (exactSpecFits(ctx, upperSpec)) {
                exactMax = upper;
            }
            else {
                double lo = minSpan;
                double hi = upper;
                for (int it = 0; it < 9; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    ShapeSpec midSpec = cand.spec;
                    midSpec.span = mid;
                    if (exactSpecFits(ctx, midSpec)) {
                        lo = mid;
                    }
                    else {
                        hi = mid;
                    }
                }
                exactMax = lo;
            }
            if (exactMax < params.minSize - 1e-7) {
                continue;
            }
            const ShapeBuild probe = buildShape(
                ShapeSpec {params.pattern, seed, exactMax, cand.spec.ratio, radiusChoice, cand.spec.angle},
                ctx.shapeTol
            );
            if (!probe.valid) {
                continue;
            }
            const double exactScore = patternScore(
                params.pattern,
                exactMax,
                probe.ratio,
                probe.cornerRadius
            );
            if (!found || exactScore > bestScore) {
                bestScore = exactScore;
                bestSpec = ShapeSpec {
                    params.pattern,
                    seed,
                    exactMax,
                    probe.ratio,
                    radiusChoice,
                    cand.spec.angle,
                };
                found = true;
            }
            // Candidates are sorted by the grid estimate; the first exact
            // placement is already a good fit and keeps previews responsive.
            break;
        }
        if (found) {
            // The primary (varied) radius variant already produced a valid
            // placement; no need to try fallback corner radii.
            break;
        }
    }

    if (!found) {
        return false;
    }
    outSpec = bestSpec;
    outScore = bestScore;
    return true;
}

double minorSpanForBuild(const ShapeBuild& b)
{
    switch (b.pattern) {
        case HolePattern::Circle:
            return b.span;
        case HolePattern::Ellipse:
            return 2.0 * b.minorRadius;
        case HolePattern::Slot:
            return 2.0 * b.cornerRadius;
        case HolePattern::RoundedRectangle:
            return b.span * b.ratio;
        case HolePattern::RegularHexagon:
            return b.span * std::sqrt(3.0) * 0.5;
        case HolePattern::RoundedTriangle: {
            double minX = kInf;
            double minY = kInf;
            double maxX = -kInf;
            double maxY = -kInf;
            const double c = std::cos(-b.angle);
            const double s = std::sin(-b.angle);
            for (const V2& p : b.contour) {
                const double x = p.x * c - p.y * s;
                const double y = p.x * s + p.y * c;
                minX = std::min(minX, x);
                maxX = std::max(maxX, x);
                minY = std::min(minY, y);
                maxY = std::max(maxY, y);
            }
            return std::min(maxX - minX, maxY - minY);
        }
    }
    return b.span;
}

void appendShapeGeometry(
    const ShapeBuild& b,
    HolePattern pattern,
    std::vector<std::unique_ptr<Part::Geometry>>& out
)
{
    const Base::Vector3d center(b.center.x, b.center.y, 0.0);
    if (pattern == HolePattern::Circle) {
        auto circle = std::make_unique<Part::GeomCircle>();
        circle->setRadius(b.radius);
        circle->setCenter(center);
        out.push_back(std::move(circle));
        return;
    }
    if (pattern == HolePattern::Ellipse) {
        auto ellipse = std::make_unique<Part::GeomEllipse>();
        ellipse->setMajorRadius(b.majorRadius);
        ellipse->setMinorRadius(b.minorRadius);
        ellipse->setMajorAxisDir(
            Base::Vector3d(std::cos(b.angle), std::sin(b.angle), 0.0)
        );
        ellipse->setCenter(center);
        out.push_back(std::move(ellipse));
        return;
    }
    for (const auto& [a, c] : b.lines) {
        if (dist2(a, c) <= 1e-14) {
            continue;
        }
        auto line = std::make_unique<Part::GeomLineSegment>();
        line->setPoints(
            Base::Vector3d(a.x, a.y, 0.0),
            Base::Vector3d(c.x, c.y, 0.0)
        );
        out.push_back(std::move(line));
    }
    for (const auto& arc : b.arcs) {
        if (arc.radius <= 1e-10 || arc.sweep <= 1e-10) {
            continue;
        }
        auto aoc = std::make_unique<Part::GeomArcOfCircle>();
        aoc->setCenter(Base::Vector3d(arc.center.x, arc.center.y, 0.0));
        aoc->setRange(arc.startAngle, arc.startAngle + arc.sweep, true);
        aoc->setRadius(arc.radius);
        out.push_back(std::move(aoc));
    }
}

HoleLayoutRegionResult layoutRegion(
    const HoleLayoutRegion& region,
    const AnalyzedSketch& analyzed,
    const HoleLayoutParams& params,
    std::vector<std::unique_ptr<Part::Geometry>>& generated,
    std::vector<std::vector<Base::Vector3d>>& preview,
    std::vector<ShapeBuild>& sharedPlaced
)
{
    HoleLayoutRegionResult result;
    if (region.outer.size() < 3) {
        result.skipped = true;
        result.message = "Region skipped: degenerate boundary.";
        return result;
    }

    LayoutContext ctx;
    ctx.initialize(region, analyzed.obstacles, params, analyzed.sampleTol, analyzed.diagonal);
    ctx.placed.reserve(sharedPlaced.size());
    for (const auto& build : sharedPlaced) {
        ctx.placed.push_back(PlacedHole {build, build.box});
    }

    GridField grid;
    grid.build(region, analyzed, params.borderDistance, params.minSize);
    if (grid.nx <= 0 || grid.ny <= 0) {
        result.skipped = true;
        result.message = "Region skipped: empty area.";
        return result;
    }
    if (!sharedPlaced.empty()) {
        for (const auto& build : sharedPlaced) {
            grid.rasterizePlaced(build);
        }
        grid.updatePlacedDist();
    }

    // Label connected free-space components for skipped pocket reporting.
    const int totalCells = grid.nx * grid.ny;
    std::vector<int> component(totalCells, -1);
    struct ComponentInfo
    {
        int cells = 0;
        bool hasHole = false;
    };
    std::vector<ComponentInfo> components;
    for (int start = 0; start < totalCells; ++start) {
        if (component[static_cast<std::size_t>(start)] >= 0
            || !grid.inRegion[static_cast<std::size_t>(start)]
            || grid.baseDist[static_cast<std::size_t>(start)]
                < params.borderDistance - grid.cell * 0.25) {
            continue;
        }
        const int compId = static_cast<int>(components.size());
        components.push_back(ComponentInfo {});
        std::queue<int> q;
        q.push(start);
        component[static_cast<std::size_t>(start)] = compId;
        while (!q.empty()) {
            const int idx = q.front();
            q.pop();
            components[static_cast<std::size_t>(compId)].cells++;
            const int ix = idx % grid.nx;
            const int iy = idx / grid.nx;
            const int offsets[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
            for (const auto& off : offsets) {
                const int nx2 = ix + off[0];
                const int ny2 = iy + off[1];
                if (nx2 < 0 || nx2 >= grid.nx || ny2 < 0 || ny2 >= grid.ny) {
                    continue;
                }
                const int nidx = ny2 * grid.nx + nx2;
                if (component[static_cast<std::size_t>(nidx)] >= 0
                    || !grid.inRegion[static_cast<std::size_t>(nidx)]
                    || grid.baseDist[static_cast<std::size_t>(nidx)]
                        < params.borderDistance - grid.cell * 0.25) {
                    continue;
                }
                component[static_cast<std::size_t>(nidx)] = compId;
                q.push(nidx);
            }
        }
    }

    int holeIndex = 0;
    int attempts = 0;
    int consecutiveFailures = 0;
    const int maxHoles = 2000;
    const int maxAttempts = 1600;
    bool placedAny = false;

    while (attempts < maxAttempts && holeIndex < maxHoles) {
        SeedInfo seed;
        if (!grid.findBestSeed(params, seed)) {
            break;
        }
        ++attempts;
        if (!ctx.centerInsideRegion(seed.point)) {
            // Plateau centroid may fall outside for concave pockets.
            if (seed.anchorIdx >= 0) {
                seed.point = grid.cellCenter(seed.anchorIdx);
            }
            if (!ctx.centerInsideRegion(seed.point)) {
                grid.markDead(grid.cellCenter(seed.anchorIdx), grid.cell * 1.5);
                ++consecutiveFailures;
                if (consecutiveFailures >= 48) {
                    break;
                }
                continue;
            }
        }

        ShapeSpec fitted;
        double score = 0.0;
        if (!fitHoleAtSeed(ctx, grid, seed.point, holeIndex, fitted, score)) {
            grid.markDead(
                seed.point,
                std::max(grid.cell * 1.1, params.minSize * 0.18)
            );
            ++consecutiveFailures;
            if (consecutiveFailures >= 48) {
                break;
            }
            continue;
        }
        consecutiveFailures = 0;

        ShapeSpec finalSpec = fitted;
        const double factor = 0.94 + 0.06 * hash01(seed.point, holeIndex + 31);
        const double varied = std::max(params.minSize, fitted.span * factor);
        if (varied < fitted.span) {
            finalSpec.span = varied;
        }
        ShapeBuild finalBuild = buildShape(finalSpec, ctx.shapeTol);
        auto finalAcceptable = [&](const ShapeBuild& b) {
            return b.valid && ctx.cornerRadiusInRange(b) && ctx.shapeValid(b);
        };
        if (!finalAcceptable(finalBuild)) {
            finalSpec = fitted;
            finalBuild = buildShape(finalSpec, ctx.shapeTol);
        }
        if (!finalAcceptable(finalBuild)) {
            // Should be rare; fall back to the exact validated fit.
            grid.markDead(seed.point, grid.cell * 1.1);
            continue;
        }

        ctx.placed.push_back(PlacedHole {finalBuild, finalBuild.box});
        sharedPlaced.push_back(finalBuild);
        grid.rasterizePlaced(finalBuild);
        grid.updatePlacedDist();

        HoleLayoutHole hole;
        hole.pattern = params.pattern;
        hole.center = Base::Vector3d(finalBuild.center.x, finalBuild.center.y, 0.0);
        hole.span = finalBuild.span;
        hole.minorSpan = minorSpanForBuild(finalBuild);
        hole.cornerRadius = finalBuild.cornerRadius;
        hole.angle = finalBuild.angle;
        hole.outline.reserve(finalBuild.contour.size());
        for (const V2& p : finalBuild.contour) {
            hole.outline.emplace_back(p.x, p.y, 0.0);
        }
        preview.push_back(hole.outline);
        appendShapeGeometry(finalBuild, params.pattern, generated);
        result.holes.push_back(std::move(hole));
        result.holeCount++;

        const int anchorCell = grid.cellIndex(seed.point);
        if (anchorCell >= 0
            && component[static_cast<std::size_t>(anchorCell)] >= 0) {
            components[static_cast<std::size_t>(
                component[static_cast<std::size_t>(anchorCell)]
            )].hasHole = true;
        }
        else if (seed.anchorIdx >= 0
                 && component[static_cast<std::size_t>(seed.anchorIdx)] >= 0) {
            components[static_cast<std::size_t>(
                component[static_cast<std::size_t>(seed.anchorIdx)]
            )].hasHole = true;
        }
        placedAny = true;
        ++holeIndex;
    }

    result.skipped = result.holes.empty();
    if (result.skipped) {
        result.message = "Region skipped: no hole of the requested minimum size fits.";
        return result;
    }
    int skippedPockets = 0;
    for (const auto& comp : components) {
        if (!comp.hasHole && comp.cells >= 3) {
            ++skippedPockets;
        }
    }
    result.skippedPockets = skippedPockets;
    if (skippedPockets > 0) {
        result.message = "Generated " + std::to_string(result.holeCount)
            + " hole(s); " + std::to_string(skippedPockets)
            + " narrow sub-region(s) skipped.";
    }
    else {
        result.message = "Generated " + std::to_string(result.holeCount) + " hole(s).";
    }
    return result;
}

}  // namespace

HoleLayoutResult computeHoleLayout(
    const SketchObject& sketch,
    const std::vector<int>& selectedRegionIndices,
    const HoleLayoutParams& params
)
{
    HoleLayoutResult result;
    if (!validateParams(params, result.error)) {
        return result;
    }
    if (selectedRegionIndices.empty()) {
        result.error = "Select at least one closed planar region.";
        return result;
    }

    AnalyzedSketch analyzed;
    analyzeSketch(sketch, analyzed);
    if (analyzed.regions.empty()) {
        result.error = "The sketch has no closed planar regions.";
        return result;
    }

    std::set<int> seenIndices;
    std::vector<int> indices;
    for (int idx : selectedRegionIndices) {
        if (idx < 0 || idx >= static_cast<int>(analyzed.regions.size())) {
            result.error = "Invalid region selection.";
            return result;
        }
        if (seenIndices.insert(idx).second) {
            indices.push_back(idx);
        }
    }

    result.regions.reserve(indices.size());
    std::vector<ShapeBuild> sharedPlaced;
    for (int idx : indices) {
        HoleLayoutRegionResult rr = layoutRegion(
            analyzed.regions[static_cast<std::size_t>(idx)],
            analyzed,
            params,
            result.generated,
            result.preview,
            sharedPlaced
        );
        result.holeCount += rr.holeCount;
        if (rr.skipped) {
            ++result.skippedRegionCount;
        }
        result.skippedPocketCount += rr.skippedPockets;
        result.regions.push_back(std::move(rr));
    }

    result.ok = true;
    std::ostringstream summary;
    summary << "Generated " << result.holeCount << " hole(s) in "
            << (indices.size() - static_cast<std::size_t>(result.skippedRegionCount))
            << " region(s).";
    if (result.skippedRegionCount > 0) {
        summary << " Skipped " << result.skippedRegionCount
                << " region(s) that could not fit the minimum hole size.";
    }
    if (result.skippedPocketCount > 0) {
        summary << " " << result.skippedPocketCount
                << " narrow sub-region(s) were skipped.";
    }
    if (result.holeCount == 0) {
        summary.clear();
        summary << "No holes generated: no selected region can fit the minimum hole size.";
    }
    result.summary = summary.str();
    return result;
}

}  // namespace Sketcher
