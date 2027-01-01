// SPDX-License-Identifier: LGPL-2.1-or-later
// SPDX-FileNotice: Part of the FreeCAD project.

#include "SmoothEnvelope.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <utility>

#include <GeomAPI_Interpolate.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_HArray1OfPnt.hxx>

#include <clipper2/clipper.h>

#include <Mod/Part/App/Geometry.h>

#include "GeometryFacade.h"
#include "SketchObject.h"

namespace Sketcher
{

namespace
{

using namespace Clipper2Lib;

constexpr int kClipperPrecision = 6;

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
inline V2 normalized(const V2& a, const V2& fallback = {1.0, 0.0})
{
    const double l = length(a);
    if (l <= 1e-15) {
        return fallback;
    }
    return a / l;
}
inline V2 leftNormal(const V2& dir)
{
    return {-dir.y, dir.x};
}
inline V2 rightNormal(const V2& dir)
{
    return {dir.y, -dir.x};
}
inline bool near(const V2& a, const V2& b, double tol)
{
    return dist2(a, b) <= tol * tol;
}

using VPath = std::vector<V2>;
using VPaths = std::vector<VPath>;

inline PointD toPoint(const V2& p)
{
    return PointD(p.x, p.y);
}
inline V2 fromPoint(const PointD& p)
{
    return {p.x, p.y};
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
inline PathsD toPathsD(const VPaths& paths)
{
    PathsD out;
    out.reserve(paths.size());
    for (const auto& path : paths) {
        out.push_back(toPathD(path));
    }
    return out;
}

void removeConsecutiveDuplicates(VPath& path, double eps = 1e-9)
{
    if (path.empty()) {
        return;
    }
    VPath out;
    out.reserve(path.size());
    for (const auto& p : path) {
        if (out.empty() || !near(out.back(), p, eps)) {
            out.push_back(p);
        }
    }
    path.swap(out);
}

VPath sanitizePath(VPath path, bool closed)
{
    removeConsecutiveDuplicates(path);
    if (closed && path.size() > 2 && near(path.front(), path.back(), 1e-8)) {
        path.pop_back();
    }
    return path;
}

VPaths pathsFromClipper(const PathsD& paths, bool closed = true)
{
    VPaths out;
    out.reserve(paths.size());
    for (const auto& path : paths) {
        VPath p;
        p.reserve(path.size());
        for (const auto& pt : path) {
            p.push_back(fromPoint(pt));
        }
        p = sanitizePath(std::move(p), closed);
        if (p.size() >= 2) {
            out.push_back(std::move(p));
        }
    }
    return out;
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

double polylineLength(const VPath& path, bool closed = false)
{
    double len = 0.0;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        len += dist(path[i], path[i + 1]);
    }
    if (closed && path.size() > 1) {
        len += dist(path.back(), path.front());
    }
    return len;
}

struct ClosestPoint
{
    V2 point;
    double distance = std::numeric_limits<double>::infinity();
    std::size_t segment = 0;
    double t = 0.0;
};

ClosestPoint closestOnSegment(const V2& p, const V2& a, const V2& b)
{
    const V2 ab = b - a;
    const double l2 = length2(ab);
    double t = 0.0;
    if (l2 > 1e-24) {
        t = std::clamp(dot(p - a, ab) / l2, 0.0, 1.0);
    }
    const V2 q = a + ab * t;
    return {q, dist(p, q), 0, t};
}

ClosestPoint closestOnPolyline(const V2& p, const VPath& path, bool closed)
{
    ClosestPoint best;
    if (path.empty()) {
        return best;
    }
    if (path.size() == 1) {
        best.point = path[0];
        best.distance = dist(p, path[0]);
        return best;
    }
    const std::size_t nseg = closed ? path.size() : path.size() - 1;
    for (std::size_t i = 0; i < nseg; ++i) {
        const V2& a = path[i];
        const V2& b = path[(i + 1) % path.size()];
        ClosestPoint c = closestOnSegment(p, a, b);
        if (c.distance < best.distance) {
            c.segment = i;
            best = c;
        }
    }
    return best;
}

int orient2d(const V2& a, const V2& b, const V2& c, double eps = 1e-12)
{
    const double v = cross(b - a, c - a);
    if (v > eps) {
        return 1;
    }
    if (v < -eps) {
        return -1;
    }
    return 0;
}

bool pointOnSegment(const V2& p, const V2& a, const V2& b, double eps = 1e-9)
{
    if (orient2d(a, b, p, eps) != 0) {
        return false;
    }
    return p.x >= std::min(a.x, b.x) - eps && p.x <= std::max(a.x, b.x) + eps
        && p.y >= std::min(a.y, b.y) - eps && p.y <= std::max(a.y, b.y) + eps;
}

bool segmentsIntersect(const V2& a, const V2& b, const V2& c, const V2& d, double eps = 1e-9)
{
    const int o1 = orient2d(a, b, c, eps);
    const int o2 = orient2d(a, b, d, eps);
    const int o3 = orient2d(c, d, a, eps);
    const int o4 = orient2d(c, d, b, eps);
    if (o1 != o2 && o3 != o4) {
        return true;
    }
    if (o1 == 0 && pointOnSegment(c, a, b, eps)) {
        return true;
    }
    if (o2 == 0 && pointOnSegment(d, a, b, eps)) {
        return true;
    }
    if (o3 == 0 && pointOnSegment(a, c, d, eps)) {
        return true;
    }
    if (o4 == 0 && pointOnSegment(b, c, d, eps)) {
        return true;
    }
    return false;
}

double pointSegmentDistance(const V2& p, const V2& a, const V2& b)
{
    return closestOnSegment(p, a, b).distance;
}

double pointPolylineDistance(const V2& p, const VPath& path, bool closed)
{
    if (path.empty()) {
        return std::numeric_limits<double>::infinity();
    }
    if (path.size() == 1) {
        return dist(p, path[0]);
    }
    double best = std::numeric_limits<double>::infinity();
    const std::size_t nseg = closed ? path.size() : path.size() - 1;
    for (std::size_t i = 0; i < nseg; ++i) {
        best = std::min(best, pointSegmentDistance(p, path[i], path[(i + 1) % path.size()]));
    }
    return best;
}

double segmentSegmentDistance(const V2& a, const V2& b, const V2& c, const V2& d)
{
    if (segmentsIntersect(a, b, c, d, 1e-12)) {
        return 0.0;
    }
    return std::min(
        std::min(pointSegmentDistance(a, c, d), pointSegmentDistance(b, c, d)),
        std::min(pointSegmentDistance(c, a, b), pointSegmentDistance(d, a, b))
    );
}

double segmentPolylineDistance(const V2& a, const V2& b, const VPath& path, bool closed)
{
    if (path.empty()) {
        return std::numeric_limits<double>::infinity();
    }
    if (path.size() == 1) {
        return pointSegmentDistance(path[0], a, b);
    }
    double best = std::numeric_limits<double>::infinity();
    const std::size_t nseg = closed ? path.size() : path.size() - 1;
    for (std::size_t i = 0; i < nseg; ++i) {
        best = std::min(best, segmentSegmentDistance(a, b, path[i], path[(i + 1) % path.size()]));
        if (best == 0.0) {
            break;
        }
    }
    return best;
}

enum class PointLoc
{
    Outside,
    Inside,
    On
};

PointLoc locatePointInPath(const V2& p, const VPath& poly, double tol = 1e-8)
{
    if (poly.size() < 3) {
        return PointLoc::Outside;
    }
    bool inside = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const V2& a = poly[j];
        const V2& b = poly[i];
        if (pointSegmentDistance(p, a, b) <= tol) {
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

PointLoc locatePointInPaths(const V2& p, const VPaths& paths, double tol = 1e-8)
{
    for (const auto& path : paths) {
        PointLoc l = locatePointInPath(p, path, tol);
        if (l != PointLoc::Outside) {
            return l;
        }
    }
    return PointLoc::Outside;
}

VPaths keepOuterPaths(const VPaths& paths, double areaEps)
{
    VPaths out;
    for (const auto& raw : paths) {
        VPath p = sanitizePath(raw, true);
        if (p.size() >= 3 && signedArea(p) > areaEps) {
            out.push_back(std::move(p));
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// Clipper wrappers

VPaths clipperUnion(const VPaths& inputs, double areaEps)
{
    VPaths filtered;
    for (const auto& raw : inputs) {
        VPath p = sanitizePath(raw, true);
        if (p.size() < 3) {
            continue;
        }
        ensureCCW(p);
        if (signedArea(p) > areaEps) {
            filtered.push_back(std::move(p));
        }
    }
    if (filtered.empty()) {
        return {};
    }
    PathsD result = Union(toPathsD(filtered), FillRule::NonZero, kClipperPrecision);
    return keepOuterPaths(pathsFromClipper(result), areaEps);
}

VPaths clipperDifference(const VPaths& subject, const VPaths& clips, double areaEps)
{
    VPaths subj;
    for (const auto& raw : subject) {
        VPath p = sanitizePath(raw, true);
        if (p.size() >= 3) {
            ensureCCW(p);
            if (signedArea(p) > areaEps) {
                subj.push_back(std::move(p));
            }
        }
    }
    VPaths clp;
    for (const auto& raw : clips) {
        VPath p = sanitizePath(raw, true);
        if (p.size() < 3) {
            continue;
        }
        ensureCCW(p);
        if (signedArea(p) > areaEps) {
            clp.push_back(std::move(p));
        }
    }
    if (subj.empty() || clp.empty()) {
        return subj;
    }
    PathsD result =
        Difference(toPathsD(subj), toPathsD(clp), FillRule::NonZero, kClipperPrecision);
    return keepOuterPaths(pathsFromClipper(result), areaEps);
}

VPaths clipperOffsetClosed(const VPath& rawPath, double delta, double arcTol)
{
    VPath path = sanitizePath(rawPath, true);
    if (path.size() < 3 || std::abs(delta) < 1e-12) {
        return {};
    }
    ensureCCW(path);
    PathsD input {toPathD(path)};
    PathsD result = InflatePaths(
        input,
        delta,
        JoinType::Round,
        EndType::Polygon,
        2.0,
        kClipperPrecision,
        arcTol
    );
    return keepOuterPaths(pathsFromClipper(result), 1e-12);
}

VPaths clipperOffsetOpen(const VPaths& rawPaths, double delta, double arcTol)
{
    if (rawPaths.empty() || delta <= 1e-12) {
        return {};
    }
    VPaths input;
    for (const auto& raw : rawPaths) {
        VPath p;
        for (const auto& pt : raw) {
            if (p.empty() || !near(p.back(), pt, 1e-10)) {
                p.push_back(pt);
            }
        }
        if (p.size() >= 2) {
            input.push_back(std::move(p));
        }
    }
    if (input.empty()) {
        return {};
    }
    PathsD result = InflatePaths(
        toPathsD(input),
        delta,
        JoinType::Round,
        EndType::Round,
        2.0,
        kClipperPrecision,
        arcTol
    );
    return keepOuterPaths(pathsFromClipper(result, true), 1e-12);
}

// ---------------------------------------------------------------------------
// Polyline simplification

VPath simplifyOpen(const VPath& pts, double tolerance)
{
    if (pts.size() <= 2) {
        return pts;
    }
    VPath out;
    out.reserve(pts.size());

    std::vector<std::pair<std::size_t, std::size_t>> stack;
    stack.emplace_back(0, pts.size() - 1);
    std::vector<bool> keep(pts.size(), false);
    keep.front() = true;
    keep.back() = true;

    while (!stack.empty()) {
        auto [first, last] = stack.back();
        stack.pop_back();
        double maxD = -1.0;
        std::size_t maxIdx = first;
        for (std::size_t i = first + 1; i < last; ++i) {
            const double d = pointSegmentDistance(pts[i], pts[first], pts[last]);
            if (d > maxD) {
                maxD = d;
                maxIdx = i;
            }
        }
        if (maxD > tolerance && maxIdx > first && maxIdx < last) {
            keep[maxIdx] = true;
            stack.emplace_back(first, maxIdx);
            stack.emplace_back(maxIdx, last);
        }
    }
    for (std::size_t i = 0; i < keep.size(); ++i) {
        if (keep[i]) {
            out.push_back(pts[i]);
        }
    }
    return out;
}

VPath simplifyClosed(VPath path, double tolerance, std::size_t maxPoints)
{
    path = sanitizePath(std::move(path), true);
    if (path.size() <= 4) {
        return path;
    }

    double tol = tolerance;
    for (int attempt = 0; attempt < 12; ++attempt) {
        const std::size_t n = path.size();
        // Pick two well separated vertices by farthest point probing.
        std::size_t ia = 0;
        double best = -1.0;
        for (std::size_t i = 0; i < n; ++i) {
            const double d = dist2(path[0], path[i]);
            if (d > best) {
                best = d;
                ia = i;
            }
        }
        std::size_t ib = ia;
        best = -1.0;
        for (std::size_t i = 0; i < n; ++i) {
            const double d = dist2(path[ia], path[i]);
            if (d > best) {
                best = d;
                ib = i;
            }
        }
        if (ia == ib) {
            break;
        }

        VPath chain1;
        for (std::size_t i = ia;; i = (i + 1) % n) {
            chain1.push_back(path[i]);
            if (i == ib) {
                break;
            }
        }
        VPath chain2;
        for (std::size_t i = ib;; i = (i + 1) % n) {
            chain2.push_back(path[i]);
            if (i == ia) {
                break;
            }
        }
        VPath s1 = simplifyOpen(chain1, tol);
        VPath s2 = simplifyOpen(chain2, tol);
        VPath merged = s1;
        for (std::size_t i = 1; i + 1 < s2.size(); ++i) {
            merged.push_back(s2[i]);
        }
        removeConsecutiveDuplicates(merged);
        if (merged.size() > 2 && near(merged.front(), merged.back(), 1e-9)) {
            merged.pop_back();
        }
        if (merged.size() >= 4 && merged.size() <= maxPoints) {
            return merged;
        }
        if (merged.size() < 4 && merged.size() >= 3) {
            return merged;
        }
        tol *= 1.8;
    }

    // Last resort: uniformly resample the closed boundary.
    path = sanitizePath(std::move(path), true);
    VPath result;
    const double total = polylineLength(path, true);
    const std::size_t count = std::min<std::size_t>(maxPoints, std::max<std::size_t>(8, path.size()));
    if (total <= 1e-12) {
        return path;
    }
    double step = total / static_cast<double>(count);
    double target = 0.0;
    double acc = 0.0;
    for (std::size_t i = 0; i < path.size() && result.size() < count; ++i) {
        const V2& a = path[i];
        const V2& b = path[(i + 1) % path.size()];
        const double segLen = dist(a, b);
        while (target <= acc + segLen && result.size() < count) {
            const double t = segLen > 1e-15 ? (target - acc) / segLen : 0.0;
            result.push_back(a + (b - a) * t);
            target += step;
        }
        acc += segLen;
    }
    removeConsecutiveDuplicates(result);
    return result;
}

// ---------------------------------------------------------------------------
// Geometry sampling

struct CurveSample
{
    VPath pts;
    bool closed = false;
    V2 startTan {1.0, 0.0};
    V2 endTan {1.0, 0.0};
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

bool sampleGeometry(
    const Part::Geometry* geo,
    double tol,
    double connTol,
    CurveSample& out,
    std::string& error
)
{
    const auto* curve = dynamic_cast<const Part::GeomCurve*>(geo);
    if (!curve) {
        error = "Selected geometry is not a curve.";
        return false;
    }
    const double u0 = curve->getFirstParameter();
    const double u1 = curve->getLastParameter();
    if (!std::isfinite(u0) || !std::isfinite(u1) || std::abs(u1 - u0) <= 1e-15) {
        error = "Invalid sketch curve.";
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
        VPath samples;
        samples.reserve(static_cast<std::size_t>(initial) + 8);
        V2 prev = geomValue(curve, u0);
        samples.push_back(prev);
        for (int i = 1; i <= initial; ++i) {
            const double u = u0 + (u1 - u0) * static_cast<double>(i) / initial;
            V2 cur = geomValue(curve, u);
            adaptiveSampleRange(curve, u0 + (u1 - u0) * (i - 1) / initial, u, prev, cur, tol, 0, samples);
            prev = cur;
        }
        pts = std::move(samples);
    }
    removeConsecutiveDuplicates(pts, 1e-10);
    if (pts.size() < 2) {
        error = "Sketch curve is degenerate.";
        return false;
    }

    const bool closedCurve = SketchObject::isClosedCurve(geo);
    bool closed = closedCurve;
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
            error = "Closed sketch curve is degenerate.";
            return false;
        }
        out.pts = std::move(pts);
        out.closed = true;
        return true;
    }

    Base::Vector3d d0 = curve->firstDerivativeAtParameter(u0);
    Base::Vector3d d1 = curve->firstDerivativeAtParameter(u1);
    V2 t0 {d0.x, d0.y};
    V2 t1 {d1.x, d1.y};
    if (length(t0) <= 1e-12) {
        t0 = pts[1] - pts[0];
    }
    if (length(t1) <= 1e-12) {
        t1 = pts.back() - pts[pts.size() - 2];
    }
    out.pts = std::move(pts);
    out.closed = false;
    out.startTan = normalized(t0);
    out.endTan = normalized(t1);
    return true;
}

struct RawGeometry
{
    int id = -1;
    const Part::Geometry* geo = nullptr;
    bool construction = false;
    bool point = false;
    CurveSample sample;
};

struct ObstacleCurve
{
    VPath pts;
    bool closed = false;
};

struct GuideInput
{
    VPath pts;
    V2 startTan {1.0, 0.0};
    V2 endTan {1.0, 0.0};
    std::vector<int> geoIds;
};

struct PreparedSketch
{
    VPaths holePolygons;
    std::vector<ObstacleCurve> obstacles;
    std::vector<GuideInput> guides;
    double diagonal = 1.0;
};

struct EndpointNode
{
    V2 position;
};

void buildOpenNodes(
    const std::vector<std::size_t>& openIndices,
    const std::vector<RawGeometry>& geos,
    double connTol,
    std::vector<EndpointNode>& nodes,
    std::vector<std::pair<int, int>>& edgeNodes
)
{
    edgeNodes.resize(geos.size(), {-1, -1});
    auto nodeFor = [&](const V2& p) {
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (near(nodes[i].position, p, connTol)) {
                return static_cast<int>(i);
            }
        }
        nodes.push_back({p});
        return static_cast<int>(nodes.size() - 1);
    };
    for (std::size_t idx : openIndices) {
        const VPath& pts = geos[idx].sample.pts;
        edgeNodes[idx].first = nodeFor(pts.front());
        edgeNodes[idx].second = nodeFor(pts.back());
    }
}

bool isSimpleCycleComponent(
    int startEdge,
    const std::vector<std::size_t>& openIndices,
    const std::vector<RawGeometry>& geos,
    const std::vector<std::pair<int, int>>& edgeNodes,
    const std::vector<std::vector<int>>& adjacency,
    std::vector<int>& componentEdges
)
{
    std::set<int> visitedEdges;
    std::queue<int> q;
    q.push(startEdge);
    visitedEdges.insert(startEdge);
    while (!q.empty()) {
        const int e = q.front();
        q.pop();
        const int n0 = edgeNodes[e].first;
        const int n1 = edgeNodes[e].second;
        for (int node : {n0, n1}) {
            if (node < 0) {
                continue;
            }
            for (int ne : adjacency[node]) {
                if (!visitedEdges.count(ne)) {
                    visitedEdges.insert(ne);
                    q.push(ne);
                }
            }
        }
    }
    (void)openIndices;
    (void)geos;
    componentEdges.assign(visitedEdges.begin(), visitedEdges.end());

    // Every node in this edge component must have degree two.
    std::map<int, int> degree;
    for (int e : componentEdges) {
        const int n0 = edgeNodes[e].first;
        const int n1 = edgeNodes[e].second;
        if (n0 < 0 || n1 < 0 || n0 == n1) {
            return false;
        }
        degree[n0]++;
        degree[n1]++;
    }
    if (componentEdges.size() < 1 || componentEdges.size() != degree.size()) {
        // A simple cycle has as many edges as distinct vertices.
        // Exception: two parallel edges between two vertices (2 edges, 2 nodes)
        // is already covered by equality.
        return false;
    }
    for (const auto& [n, d] : degree) {
        (void)n;
        if (d != 2) {
            return false;
        }
    }
    return true;
}

VPath reconstructCyclePoints(
    const std::vector<int>& componentEdges,
    const std::vector<RawGeometry>& geos,
    const std::vector<std::pair<int, int>>& edgeNodes,
    const std::vector<std::vector<int>>& adjacency,
    double connTol
)
{
    if (componentEdges.empty()) {
        return {};
    }
    const int startEdge = componentEdges.front();
    const int startNode = edgeNodes[startEdge].first;
    std::set<int> used;
    const std::set<int> allowed(componentEdges.begin(), componentEdges.end());
    VPath result;
    int currentNode = startNode;
    int currentEdge = startEdge;
    std::vector<int> ordered;
    ordered.reserve(componentEdges.size());
    for (std::size_t step = 0; step < componentEdges.size(); ++step) {
        if (used.count(currentEdge)) {
            return {};
        }
        ordered.push_back(currentEdge);
        used.insert(currentEdge);
        const int n0 = edgeNodes[currentEdge].first;
        const int n1 = edgeNodes[currentEdge].second;
        currentNode = (currentNode == n0) ? n1 : n0;
        int nextEdge = -1;
        for (int e : adjacency[currentNode]) {
            if (allowed.count(e) && !used.count(e)) {
                nextEdge = e;
                break;
            }
        }
        if (nextEdge < 0) {
            if (currentNode != startNode || used.size() != componentEdges.size()) {
                return {};
            }
            break;
        }
        currentEdge = nextEdge;
    }
    if (used.size() != componentEdges.size()) {
        return {};
    }

    // Walk the ordered edges from startNode again, appending oriented points.
    int node = startNode;
    for (int e : ordered) {
        if (!allowed.count(e)) {
            return {};
        }
        const RawGeometry& rg = geos[e];
        const VPath& pts = rg.sample.pts;
        const int n0 = edgeNodes[e].first;
        const int n1 = edgeNodes[e].second;
        VPath oriented;
        if (node == n0) {
            oriented = pts;
            node = n1;
        }
        else if (node == n1) {
            oriented.assign(pts.rbegin(), pts.rend());
            node = n0;
        }
        else {
            return {};
        }
        for (const auto& p : oriented) {
            if (result.empty() || !near(result.back(), p, connTol)) {
                result.push_back(p);
            }
        }
    }
    if (result.size() > 2 && near(result.front(), result.back(), connTol)) {
        result.pop_back();
    }
    return result;
}

bool buildGuideChain(
    const std::vector<int>& componentEdges,
    const std::vector<RawGeometry>& geos,
    const std::vector<std::pair<int, int>>& edgeNodes,
    const std::vector<std::vector<int>>& adjacency,
    double connTol,
    GuideInput& guide,
    std::string& error
)
{
    std::map<int, int> degree;
    for (int e : componentEdges) {
        degree[edgeNodes[e].first]++;
        degree[edgeNodes[e].second]++;
    }
    std::vector<int> endpoints;
    for (const auto& [node, deg] : degree) {
        if (deg == 1) {
            endpoints.push_back(node);
        }
        else if (deg != 2) {
            error = "Selected guide geometry branches; select a simple open chain.";
            return false;
        }
    }
    if (endpoints.size() != 2) {
        error = "Selected open guide geometry does not form a simple open chain.";
        return false;
    }

    const std::set<int> allowed(componentEdges.begin(), componentEdges.end());
    std::vector<int> ordered;
    std::set<int> used;
    int currentNode = endpoints.front();
    while (used.size() < componentEdges.size()) {
        int nextEdge = -1;
        for (int e : adjacency[currentNode]) {
            if (allowed.count(e) && !used.count(e)) {
                nextEdge = e;
                break;
            }
        }
        if (nextEdge < 0) {
            error = "Could not order selected guide geometry.";
            return false;
        }
        ordered.push_back(nextEdge);
        used.insert(nextEdge);
        const int n0 = edgeNodes[nextEdge].first;
        const int n1 = edgeNodes[nextEdge].second;
        currentNode = (currentNode == n0) ? n1 : n0;
    }

    // Walk the ordered edges with orientations and endpoint tangents.
    guide = GuideInput {};
    bool firstPiece = true;
    int node = endpoints.front();
    for (int e : ordered) {
        const RawGeometry& rg = geos[e];
        guide.geoIds.push_back(rg.id);
        const bool forward = (node == edgeNodes[e].first);
        if (!forward && node != edgeNodes[e].second) {
            error = "Selected guide chain is disconnected.";
            return false;
        }
        VPath oriented;
        V2 st, et;
        if (forward) {
            oriented = rg.sample.pts;
            st = rg.sample.startTan;
            et = rg.sample.endTan;
            node = edgeNodes[e].second;
        }
        else {
            oriented.assign(rg.sample.pts.rbegin(), rg.sample.pts.rend());
            st = -rg.sample.endTan;
            et = -rg.sample.startTan;
            node = edgeNodes[e].first;
        }
        if (firstPiece) {
            guide.startTan = normalized(st);
            firstPiece = false;
        }
        // Backward traversal negates tangents; the end tangent always comes from
        // the last piece's traversal direction.
        guide.endTan = normalized(et);
        for (const auto& p : oriented) {
            if (guide.pts.empty() || !near(guide.pts.back(), p, connTol)) {
                guide.pts.push_back(p);
            }
        }
    }
    if (guide.pts.size() < 2) {
        error = "Selected guide chain is degenerate.";
        return false;
    }
    return true;
}

bool prepareSketch(
    const SketchObject& sketch,
    const std::vector<int>& selectedGeoIds,
    double distance,
    PreparedSketch& prepared,
    std::string& error,
    double& sampleTol,
    double& connTol
)
{
    const auto& internal = sketch.getInternalGeometry();
    const std::size_t ngeo = internal.size();
    if (ngeo == 0) {
        error = "The sketch contains no geometry.";
        return false;
    }

    double minX = std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity();
    double maxX = -std::numeric_limits<double>::infinity();
    double maxY = -std::numeric_limits<double>::infinity();
    auto includeBox = [&](const Part::Geometry* geo) {
        if (!geo) {
            return;
        }
        const Base::BoundBox3d bb = geo->getBoundBox();
        if (!bb.IsValid()) {
            return;
        }
        minX = std::min(minX, bb.MinX);
        maxX = std::max(maxX, bb.MaxX);
        minY = std::min(minY, bb.MinY);
        maxY = std::max(maxY, bb.MaxY);
    };

    std::vector<bool> construction(ngeo, false);
    std::vector<bool> isPoint(ngeo, false);
    for (std::size_t i = 0; i < ngeo; ++i) {
        const Part::Geometry* geo = internal[i];
        if (!geo) {
            continue;
        }
        construction[i] = GeometryFacade::getConstruction(geo);
        isPoint[i] = geo->is<Part::GeomPoint>();
        if (!construction[i] && !isPoint[i]) {
            includeBox(geo);
        }
    }
    if (!std::isfinite(minX) || !std::isfinite(minY) || !std::isfinite(maxX)
        || !std::isfinite(maxY)) {
        error = "No usable sketch geometry found.";
        return false;
    }
    const double dx = maxX - minX;
    const double dy = maxY - minY;
    double diag = std::sqrt(dx * dx + dy * dy);
    if (!std::isfinite(diag) || diag < 1e-6) {
        diag = 1e-3;
    }
    prepared.diagonal = diag;
    sampleTol = std::clamp(diag * 5e-5, 1e-4, 0.02);
    connTol = std::max(1e-5, diag * 1e-6);

    std::set<int> selected;
    for (int id : selectedGeoIds) {
        if (id >= 0 && static_cast<std::size_t>(id) < ngeo) {
            selected.insert(id);
        }
    }
    if (selected.empty()) {
        error = "Select holes and/or guide curves from the sketch first.";
        return false;
    }

    std::vector<RawGeometry> geos(ngeo);
    for (std::size_t i = 0; i < ngeo; ++i) {
        const Part::Geometry* geo = internal[i];
        geos[i].id = static_cast<int>(i);
        geos[i].geo = geo;
        geos[i].construction = construction[i];
        geos[i].point = isPoint[i];
        if (!geo || construction[i] || isPoint[i]) {
            continue;
        }
        if (!sampleGeometry(geo, sampleTol, connTol, geos[i].sample, error)) {
            error = "Sketch geometry " + std::to_string(i + 1) + ": " + error;
            return false;
        }
    }

    std::vector<std::size_t> openIndices;
    for (std::size_t i = 0; i < ngeo; ++i) {
        if (!construction[i] && !isPoint[i] && !geos[i].sample.closed) {
            openIndices.push_back(i);
        }
    }
    std::vector<EndpointNode> nodes;
    std::vector<std::pair<int, int>> edgeNodes;
    buildOpenNodes(openIndices, geos, connTol, nodes, edgeNodes);
    std::vector<std::vector<int>> adjacency(nodes.size());
    for (std::size_t i : openIndices) {
        const int n0 = edgeNodes[i].first;
        const int n1 = edgeNodes[i].second;
        if (n0 >= 0 && n1 >= 0) {
            adjacency[n0].push_back(static_cast<int>(i));
            adjacency[n1].push_back(static_cast<int>(i));
        }
    }

    bool anyUsableSelection = false;
    for (int id : selected) {
        if (!construction[id] && !isPoint[id]) {
            anyUsableSelection = true;
            break;
        }
    }
    if (!anyUsableSelection) {
        error = "The selection only contains construction geometry or points.";
        return false;
    }

    std::set<int> holeIds;
    std::set<int> guideIds;

    // Closed geometries selected directly are holes.
    for (int id : selected) {
        if (!construction[id] && !isPoint[id] && geos[id].sample.closed) {
            holeIds.insert(id);
        }
    }

    // Selecting one edge of a simple closed loop expands to the entire loop.
    for (int id : selected) {
        if (construction[id] || isPoint[id] || geos[id].sample.closed) {
            continue;
        }
        std::vector<int> compEdges;
        if (isSimpleCycleComponent(
                id,
                openIndices,
                geos,
                edgeNodes,
                adjacency,
                compEdges
            )) {
            for (int e : compEdges) {
                holeIds.insert(e);
            }
        }
    }

    // A cycle formed only by selected open curves is also a hole.
    {
        std::set<int> selectedOpen;
        for (int id : selected) {
            if (!construction[id] && !isPoint[id] && !geos[id].sample.closed
                && !holeIds.count(id)) {
                selectedOpen.insert(id);
            }
        }
        std::set<int> visited;
        for (int start : selectedOpen) {
            if (visited.count(start)) {
                continue;
            }
            std::vector<int> comp;
            std::queue<int> q;
            q.push(start);
            visited.insert(start);
            while (!q.empty()) {
                int e = q.front();
                q.pop();
                comp.push_back(e);
                for (int node : {edgeNodes[e].first, edgeNodes[e].second}) {
                    if (node < 0) {
                        continue;
                    }
                    for (int ne : adjacency[node]) {
                        if (selectedOpen.count(ne) && !visited.count(ne)) {
                            visited.insert(ne);
                            q.push(ne);
                        }
                    }
                }
            }
            std::map<int, int> deg;
            for (int e : comp) {
                deg[edgeNodes[e].first]++;
                deg[edgeNodes[e].second]++;
            }
            bool cycle = comp.size() >= 2 && comp.size() == deg.size();
            for (const auto& [n, d] : deg) {
                (void)n;
                if (d != 2) {
                    cycle = false;
                }
            }
            if (cycle) {
                for (int e : comp) {
                    holeIds.insert(e);
                }
            }
        }
    }

    // Build hole polygons.
    for (int id : holeIds) {
        const RawGeometry& rg = geos[id];
        if (rg.sample.closed) {
            VPath poly = sanitizePath(rg.sample.pts, true);
            if (poly.size() < 3) {
                error = "A selected hole loop is degenerate.";
                return false;
            }
            ensureCCW(poly);
            prepared.holePolygons.push_back(std::move(poly));
        }
    }
    {
        std::set<int> visitedOpenHole;
        for (int id : holeIds) {
            if (geos[id].sample.closed || visitedOpenHole.count(id)) {
                continue;
            }
            std::vector<int> comp;
            std::queue<int> q;
            q.push(id);
            visitedOpenHole.insert(id);
            while (!q.empty()) {
                int e = q.front();
                q.pop();
                comp.push_back(e);
                for (int node : {edgeNodes[e].first, edgeNodes[e].second}) {
                    if (node < 0) {
                        continue;
                    }
                    for (int ne : adjacency[node]) {
                        if (holeIds.count(ne) && !geos[ne].sample.closed
                            && !visitedOpenHole.count(ne)) {
                            visitedOpenHole.insert(ne);
                            q.push(ne);
                        }
                    }
                }
            }
            std::map<int, int> deg;
            for (int e : comp) {
                deg[edgeNodes[e].first]++;
                deg[edgeNodes[e].second]++;
            }
            bool cycle = comp.size() >= 2 && comp.size() == deg.size();
            for (const auto& [n, d] : deg) {
                (void)n;
                if (d != 2) {
                    cycle = false;
                }
            }
            if (!cycle) {
                error = "Could not identify a closed loop for the selected hole geometry.";
                return false;
            }
            VPath poly = reconstructCyclePoints(comp, geos, edgeNodes, adjacency, connTol);
            if (poly.size() < 3) {
                error = "A selected hole loop is degenerate.";
                return false;
            }
            ensureCCW(poly);
            prepared.holePolygons.push_back(std::move(poly));
        }
    }
    if (prepared.holePolygons.empty()) {
        error = "Select at least one closed hole loop (or one segment of a closed loop).";
        return false;
    }

    // Selected open curves not identified as holes are guide chains.
    {
        std::set<int> selectedOpen;
        for (int id : selected) {
            if (!construction[id] && !isPoint[id] && !geos[id].sample.closed
                && !holeIds.count(id)) {
                selectedOpen.insert(id);
            }
        }
        std::set<int> visited;
        for (int start : selectedOpen) {
            if (visited.count(start)) {
                continue;
            }
            std::vector<int> comp;
            std::queue<int> q;
            q.push(start);
            visited.insert(start);
            while (!q.empty()) {
                int e = q.front();
                q.pop();
                comp.push_back(e);
                for (int node : {edgeNodes[e].first, edgeNodes[e].second}) {
                    if (node < 0) {
                        continue;
                    }
                    for (int ne : adjacency[node]) {
                        if (selectedOpen.count(ne) && !visited.count(ne)) {
                            visited.insert(ne);
                            q.push(ne);
                        }
                    }
                }
            }
            GuideInput guide;
            if (!buildGuideChain(
                    comp,
                    geos,
                    edgeNodes,
                    adjacency,
                    connTol,
                    guide,
                    error
                )) {
                return false;
            }
            for (int e : guide.geoIds) {
                guideIds.insert(e);
            }
            prepared.guides.push_back(std::move(guide));
        }
    }

    // Every other ordinary curve is an obstacle.
    for (std::size_t i = 0; i < ngeo; ++i) {
        if (construction[i] || isPoint[i]) {
            continue;
        }
        if (holeIds.count(static_cast<int>(i)) || guideIds.count(static_cast<int>(i))) {
            continue;
        }
        const RawGeometry& rg = geos[i];
        VPath poly = sanitizePath(rg.sample.pts, rg.sample.closed);
        if (poly.size() < 2) {
            continue;
        }
        prepared.obstacles.push_back({std::move(poly), rg.sample.closed});
    }

    (void)distance;
    return true;
}

// ---------------------------------------------------------------------------
// Guide helpers

struct GuideWork
{
    VPath pts;
    V2 startTan {1.0, 0.0};
    V2 endTan {1.0, 0.0};
    VPath underside;
    VPath strip;
    VPath cut;
    double length = 0.0;
};

void reverseGuide(GuideWork& g)
{
    std::reverse(g.pts.begin(), g.pts.end());
    std::swap(g.startTan, g.endTan);
    g.startTan = -g.startTan;
    g.endTan = -g.endTan;
}

VPath offsetPolylineOneSide(
    const VPath& pts,
    double offset,
    bool leftSide,
    VPath* offsetPointsOut = nullptr
)
{
    VPath q(pts.size());
    for (std::size_t i = 0; i < pts.size(); ++i) {
        V2 prevDir;
        V2 nextDir;
        if (i > 0) {
            prevDir = normalized(pts[i] - pts[i - 1]);
        }
        if (i + 1 < pts.size()) {
            nextDir = normalized(pts[i + 1] - pts[i]);
        }
        V2 n;
        if (i == 0) {
            n = leftSide ? leftNormal(nextDir) : rightNormal(nextDir);
        }
        else if (i + 1 == pts.size()) {
            n = leftSide ? leftNormal(prevDir) : rightNormal(prevDir);
        }
        else {
            const V2 lprev = leftSide ? leftNormal(prevDir) : rightNormal(prevDir);
            const V2 lnext = leftSide ? leftNormal(nextDir) : rightNormal(nextDir);
            V2 sum = lprev + lnext;
            if (length2(sum) < 1e-16) {
                n = lprev;
            }
            else {
                const V2 unitSum = normalized(sum);
                const double proj = dot(unitSum, lprev);
                const double scale = proj > 0.25 ? 1.0 / proj : 4.0;
                n = unitSum * std::min(scale, 3.0);
            }
        }
        q[i] = pts[i] + n * offset;
    }
    if (offsetPointsOut) {
        *offsetPointsOut = q;
    }
    VPath poly;
    poly.reserve(pts.size() * 2);
    poly.insert(poly.end(), pts.begin(), pts.end());
    for (auto it = q.rbegin(); it != q.rend(); ++it) {
        poly.push_back(*it);
    }
    poly = sanitizePath(std::move(poly), true);
    ensureCCW(poly);
    return poly;
}

double leftSideScore(const GuideWork& g, const VPaths& holes)
{
    double score = 0.0;
    for (const auto& hole : holes) {
        for (const auto& hp : hole) {
            ClosestPoint c = closestOnPolyline(hp, g.pts, false);
            if (c.distance <= 1e-9) {
                continue;
            }
            V2 tangent {1.0, 0.0};
            if (g.pts.size() >= 2) {
                const std::size_t seg =
                    std::min(c.segment, g.pts.size() - (g.pts.size() > 1 ? 2 : 1));
                tangent = normalized(g.pts[seg + 1] - g.pts[seg]);
            }
            const double side = cross(tangent, hp - c.point);
            if (side > 1e-12) {
                score += 1.0;
            }
            else if (side < -1e-12) {
                score -= 1.0;
            }
        }
    }
    return score;
}

VPath buildGuideCut(const GuideWork& g, double width, double arcTol)
{
    // Build a one-sided exterior cut from segment quads plus corner wedges.
    VPaths shapes;
    const double W = width;
    const std::size_t n = g.pts.size();
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const V2 a = g.pts[i];
        const V2 b = g.pts[i + 1];
        if (near(a, b, 1e-12)) {
            continue;
        }
        const V2 dir = normalized(b - a);
        const V2 rn = rightNormal(dir);
        VPath quad {a, b, b + rn * W, a + rn * W};
        ensureCCW(quad);
        shapes.push_back(std::move(quad));
    }
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const V2 prevDir = normalized(g.pts[i] - g.pts[i - 1]);
        const V2 nextDir = normalized(g.pts[i + 1] - g.pts[i]);
        const V2 rp = rightNormal(prevDir);
        const V2 rn = rightNormal(nextDir);
        if (dot(rp, rn) > 0.999999) {
            continue;
        }
        VPath tri {g.pts[i], g.pts[i] + rp * W, g.pts[i] + rn * W};
        if (std::abs(signedArea(tri)) > 1e-12) {
            ensureCCW(tri);
            shapes.push_back(std::move(tri));
        }
    }
    VPaths united = clipperUnion(shapes, 1e-12);
    if (united.empty()) {
        return {};
    }
    // There should be one connected exterior wedge; keep the largest path if
    // numerical quirks produced several.
    std::size_t best = 0;
    double bestArea = -1.0;
    for (std::size_t i = 0; i < united.size(); ++i) {
        const double a = signedArea(united[i]);
        if (a > bestArea) {
            bestArea = a;
            best = i;
        }
    }
    (void)arcTol;
    return united[best];
}

void buildGuideDerivedGeometry(GuideWork& g, double hf, double cutWidth, double arcTol)
{
    g.length = polylineLength(g.pts, false);
    g.strip = offsetPolylineOneSide(g.pts, hf, true, &g.underside);
    g.cut = buildGuideCut(g, cutWidth, arcTol);
}

// Sample a polyline by arclength, linearly interpolating within segments.
VPath samplePolylineByCount(const VPath& path, int count)
{
    VPath out;
    if (path.empty() || count <= 0) {
        return out;
    }
    if (path.size() == 1) {
        out.push_back(path[0]);
        return out;
    }
    const double total = polylineLength(path, false);
    if (total <= 1e-12) {
        out.push_back(path.front());
        return out;
    }
    out.reserve(static_cast<std::size_t>(count));
    for (int k = 0; k < count; ++k) {
        const double target = total * static_cast<double>(k) / static_cast<double>(count - 1);
        double acc = 0.0;
        bool found = false;
        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            const double segLen = dist(path[i], path[i + 1]);
            if (target <= acc + segLen + 1e-12 || i + 2 == path.size()) {
                const double t = segLen > 1e-15 ? std::clamp((target - acc) / segLen, 0.0, 1.0)
                                                : 0.0;
                out.push_back(path[i] + (path[i + 1] - path[i]) * t);
                found = true;
                break;
            }
            acc += segLen;
        }
        if (!found) {
            out.push_back(path.back());
        }
    }
    removeConsecutiveDuplicates(out);
    return out;
}

// ---------------------------------------------------------------------------
// Path finding around forbidden curves

struct ForbiddenCurve
{
    VPath pts;
    bool closed = false;
    double clearance = 0.0;
};

bool segmentClearOfForbidden(
    const V2& a,
    const V2& b,
    const std::vector<ForbiddenCurve>& forbidden,
    double eps
)
{
    for (const auto& fc : forbidden) {
        if (fc.pts.empty()) {
            continue;
        }
        if (segmentPolylineDistance(a, b, fc.pts, fc.closed) < fc.clearance - eps) {
            return false;
        }
    }
    return true;
}

VPath collectForbiddenVertices(
    const std::vector<ForbiddenCurve>& forbidden,
    double arcTol,
    double areaEps
)
{
    VPath vertices;
    for (const auto& fc : forbidden) {
        if (fc.pts.empty() || fc.clearance <= 1e-12) {
            continue;
        }
        if (fc.closed) {
            VPaths outer = clipperOffsetClosed(fc.pts, fc.clearance, arcTol);
            for (const auto& p : outer) {
                vertices.insert(vertices.end(), p.begin(), p.end());
            }
            if (signedArea(fc.pts) > 4.0 * fc.clearance * fc.clearance) {
                VPaths inner = clipperOffsetClosed(fc.pts, -fc.clearance, arcTol);
                for (const auto& p : inner) {
                    if (signedArea(p) > areaEps) {
                        vertices.insert(vertices.end(), p.begin(), p.end());
                    }
                }
            }
        }
        else {
            VPaths outer = clipperOffsetOpen({fc.pts}, fc.clearance, arcTol);
            for (const auto& p : outer) {
                vertices.insert(vertices.end(), p.begin(), p.end());
            }
        }
    }
    return vertices;
}

struct PathMetrics
{
    std::vector<double> arcAtVertex;
    double total = 0.0;
};

PathMetrics computePathMetrics(const VPath& path)
{
    PathMetrics m;
    const std::size_t n = path.size();
    m.arcAtVertex.assign(n, 0.0);
    for (std::size_t i = 1; i < n; ++i) {
        m.arcAtVertex[i] = m.arcAtVertex[i - 1] + dist(path[i - 1], path[i]);
    }
    if (n > 1) {
        m.total = m.arcAtVertex.back() + dist(path.back(), path.front());
    }
    return m;
}

V2 pointOnClosedPathAt(const VPath& path, const PathMetrics& m, double s)
{
    if (path.empty()) {
        return {};
    }
    if (m.total <= 1e-12) {
        return path.front();
    }
    double x = std::fmod(s, m.total);
    if (x < 0.0) {
        x += m.total;
    }
    for (std::size_t i = 0; i < path.size(); ++i) {
        const std::size_t j = (i + 1) % path.size();
        const double segLen = dist(path[i], path[j]);
        const double segStart = m.arcAtVertex[i];
        if (x <= segStart + segLen + 1e-12 || i + 1 == path.size()) {
            const double t = segLen > 1e-15 ? std::clamp((x - segStart) / segLen, 0.0, 1.0)
                                            : 0.0;
            return path[i] + (path[j] - path[i]) * t;
        }
    }
    return path.front();
}

VPath sampleClosedPath(const VPath& path, int maxCount)
{
    VPath out;
    if (path.empty()) {
        return out;
    }
    const PathMetrics m = computePathMetrics(path);
    if (m.total <= 1e-12) {
        return path;
    }
    const int count = std::max(8, maxCount);
    out.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        out.push_back(pointOnClosedPathAt(path, m, m.total * static_cast<double>(i) / count));
    }
    return out;
}

double pathLength(const VPath& path)
{
    return polylineLength(path, false);
}

struct DijkstraResult
{
    bool found = false;
    VPath path;
    double cost = std::numeric_limits<double>::infinity();
};

DijkstraResult visibilityShortestPath(
    const std::vector<V2>& nodes,
    const std::vector<int>& sources,
    const std::set<int>& targets,
    const std::vector<ForbiddenCurve>& forbidden,
    double eps
)
{
    DijkstraResult result;
    const std::size_t n = nodes.size();
    if (n == 0 || sources.empty() || targets.empty()) {
        return result;
    }
    const double inf = std::numeric_limits<double>::infinity();
    std::vector<double> distv(n, inf);
    std::vector<int> prev(n, -1);
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
    for (int s : sources) {
        if (s < 0 || static_cast<std::size_t>(s) >= n) {
            continue;
        }
        distv[s] = 0.0;
        prev[s] = -2;
        pq.emplace(0.0, s);
    }
    std::vector<bool> done(n, false);
    while (!pq.empty()) {
        auto [du, u] = pq.top();
        pq.pop();
        if (done[u]) {
            continue;
        }
        done[u] = true;
        if (targets.count(u)) {
            result.found = true;
            result.cost = du;
            VPath rev;
            int cur = u;
            while (cur >= 0) {
                rev.push_back(nodes[cur]);
                cur = prev[cur];
            }
            std::reverse(rev.begin(), rev.end());
            result.path = std::move(rev);
            return result;
        }
        for (std::size_t v = 0; v < n; ++v) {
            if (done[v] || v == static_cast<std::size_t>(u)) {
                continue;
            }
            const double nd = du + dist(nodes[u], nodes[v]);
            if (nd >= distv[v]) {
                continue;
            }
            if (!segmentClearOfForbidden(nodes[u], nodes[v], forbidden, eps)) {
                continue;
            }
            distv[v] = nd;
            prev[v] = u;
            pq.emplace(nd, static_cast<int>(v));
        }
    }
    return result;
}

bool findPathBetweenComponents(
    const VPath& aComp,
    const VPath& bComp,
    const std::vector<ForbiddenCurve>& forbidden,
    const VPath& forbiddenVertices,
    double eps,
    VPath& outPath
)
{
    const VPath samplesA = sampleClosedPath(aComp, 36);
    const VPath samplesB = sampleClosedPath(bComp, 36);

    // Fast direct attempt among the closest boundary sample pairs.
    struct Pair
    {
        double d;
        int ia;
        int ib;
    };
    std::vector<Pair> pairs;
    pairs.reserve(samplesA.size() * samplesB.size());
    for (std::size_t ia = 0; ia < samplesA.size(); ++ia) {
        for (std::size_t ib = 0; ib < samplesB.size(); ++ib) {
            pairs.push_back({dist(samplesA[ia], samplesB[ib]), static_cast<int>(ia), static_cast<int>(ib)});
        }
    }
    const std::size_t directLimit = std::min<std::size_t>(pairs.size(), 24);
    std::partial_sort(
        pairs.begin(),
        pairs.begin() + static_cast<std::ptrdiff_t>(directLimit),
        pairs.end(),
        [](const Pair& p, const Pair& q) { return p.d < q.d; }
    );
    for (std::size_t k = 0; k < directLimit; ++k) {
        const V2& a = samplesA[pairs[k].ia];
        const V2& b = samplesB[pairs[k].ib];
        if (segmentClearOfForbidden(a, b, forbidden, eps)) {
            outPath = {a, b};
            return true;
        }
    }

    // Visibility graph: component samples + obstacle buffer vertices.
    std::vector<V2> nodes;
    nodes.reserve(samplesA.size() + samplesB.size() + forbiddenVertices.size());
    std::vector<int> sources;
    std::set<int> targets;
    for (const auto& p : samplesA) {
        sources.push_back(static_cast<int>(nodes.size()));
        nodes.push_back(p);
    }
    for (const auto& p : samplesB) {
        targets.insert(static_cast<int>(nodes.size()));
        nodes.push_back(p);
    }
    for (const auto& p : forbiddenVertices) {
        nodes.push_back(p);
    }
    DijkstraResult res =
        visibilityShortestPath(nodes, sources, targets, forbidden, eps);
    if (!res.found) {
        return false;
    }
    outPath = std::move(res.path);
    return true;
}

bool connectComponents(
    VPaths& region,
    const std::vector<ForbiddenCurve>& forbidden,
    double corridorHalfWidth,
    double arcTol,
    double areaEps,
    double eps,
    std::string& error
)
{
    region = keepOuterPaths(region, areaEps);
    if (region.empty()) {
        error = "Internal error: empty envelope region.";
        return false;
    }
    if (corridorHalfWidth <= 1e-10) {
        if (region.size() > 1) {
            error = "Offset distance is too small to bridge separate holes.";
            return false;
        }
        return true;
    }
    const VPath forbiddenVertices = collectForbiddenVertices(forbidden, arcTol, areaEps);
    int guard = 0;
    while (region.size() > 1) {
        if (++guard > 256) {
            error = "Could not connect all holes into a single contour.";
            return false;
        }
        double bestLen = std::numeric_limits<double>::infinity();
        VPath bestPath;
        std::size_t bestA = 0;
        std::size_t bestB = 0;
        for (std::size_t i = 0; i < region.size(); ++i) {
            for (std::size_t j = i + 1; j < region.size(); ++j) {
                VPath candidate;
                if (!findPathBetweenComponents(
                        region[i],
                        region[j],
                        forbidden,
                        forbiddenVertices,
                        eps,
                        candidate
                    )) {
                    continue;
                }
                const double l = pathLength(candidate);
                if (l < bestLen) {
                    bestLen = l;
                    bestPath = std::move(candidate);
                    bestA = i;
                    bestB = j;
                }
            }
        }
        (void)bestA;
        (void)bestB;
        if (bestPath.size() < 2) {
            error = "Obstacles prevent connecting all selected holes into one contour.";
            return false;
        }
        VPaths corridors = clipperOffsetOpen({bestPath}, corridorHalfWidth, arcTol);
        if (corridors.empty()) {
            error = "Failed to construct a bridge between holes.";
            return false;
        }
        VPaths merged = region;
        merged.insert(merged.end(), corridors.begin(), corridors.end());
        region = clipperUnion(merged, areaEps);
        if (region.size() > 1 && bestLen <= 1e-9) {
            error = "Obstacles prevent connecting all selected holes into one contour.";
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Constraints validation

bool guideIntersectsHole(const GuideInput& guide, const VPaths& holes, double eps)
{
    for (const auto& hole : holes) {
        for (const auto& p : guide.pts) {
            const PointLoc loc = locatePointInPath(p, hole, eps);
            if (loc != PointLoc::Outside) {
                return true;
            }
        }
        for (std::size_t i = 0; i + 1 < guide.pts.size(); ++i) {
            for (std::size_t j = 0; j < hole.size(); ++j) {
                if (segmentsIntersect(
                        guide.pts[i],
                        guide.pts[i + 1],
                        hole[j],
                        hole[(j + 1) % hole.size()],
                        eps
                    )) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool guideIntersectsObstacle(const GuideInput& guide, const std::vector<ObstacleCurve>& obstacles)
{
    for (const auto& obs : obstacles) {
        for (std::size_t i = 0; i + 1 < guide.pts.size(); ++i) {
            const std::size_t nseg = obs.closed ? obs.pts.size() : obs.pts.size() - 1;
            for (std::size_t j = 0; j < nseg; ++j) {
                if (segmentsIntersect(
                        guide.pts[i],
                        guide.pts[i + 1],
                        obs.pts[j],
                        obs.pts[(j + 1) % obs.pts.size()],
                        1e-9
                    )) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool polylineSelfIntersects(const VPath& pts, bool closed)
{
    const std::size_t nseg = closed ? pts.size() : pts.size() - 1;
    for (std::size_t i = 0; i < nseg; ++i) {
        const V2& a = pts[i];
        const V2& b = pts[(i + 1) % pts.size()];
        for (std::size_t j = i + 1; j < nseg; ++j) {
            if (j == i + 1) {
                continue;
            }
            if (closed && i == 0 && j + 1 == nseg) {
                continue;
            }
            const V2& c = pts[j];
            const V2& d = pts[(j + 1) % pts.size()];
            if (segmentsIntersect(a, b, c, d, 1e-10)) {
                return true;
            }
        }
    }
    return false;
}

bool obstacleInsideOrCrossingRegion(
    const std::vector<ObstacleCurve>& obstacles,
    const VPaths& region,
    double tol,
    std::string& reason
)
{
    for (const auto& obs : obstacles) {
        const std::size_t nseg = obs.closed ? obs.pts.size() : obs.pts.size() - 1;
        for (const auto& p : obs.pts) {
            const PointLoc l = locatePointInPaths(p, region, tol);
            if (l == PointLoc::Inside) {
                reason = "An obstacle lies inside the generated contour.";
                return true;
            }
            if (l == PointLoc::On) {
                reason = "The contour touches an obstacle.";
                return true;
            }
        }
        for (std::size_t i = 0; i < nseg; ++i) {
            const V2& a = obs.pts[i];
            const V2& b = obs.pts[(i + 1) % obs.pts.size()];
            for (const auto& rp : region) {
                for (std::size_t j = 0; j < rp.size(); ++j) {
                    const V2& c = rp[j];
                    const V2& d = rp[(j + 1) % rp.size()];
                    if (segmentsIntersect(a, b, c, d, 1e-10)) {
                        reason = "Obstacles intersect the generated contour.";
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

bool holeInsideRegion(const VPaths& holes, const VPaths& region, double tol, std::string& reason)
{
    for (const auto& hole : holes) {
        for (const auto& p : hole) {
            const PointLoc l = locatePointInPaths(p, region, tol);
            if (l == PointLoc::Outside) {
                reason = "The generated contour does not enclose every selected hole.";
                return true;
            }
            if (l == PointLoc::On) {
                reason = "The generated contour touches a selected hole.";
                return true;
            }
        }
    }
    return false;
}

bool keepHoleComponents(
    VPaths& region,
    const VPaths& holes,
    double tol,
    std::string& error
)
{
    for (const auto& hole : holes) {
        for (const auto& hp : hole) {
            bool found = false;
            for (const auto& rp : region) {
                const PointLoc l = locatePointInPath(hp, rp, tol);
                if (l == PointLoc::Inside) {
                    found = true;
                    break;
                }
                if (l == PointLoc::On) {
                    error = "The contour touches a selected hole.";
                    return false;
                }
            }
            if (!found) {
                error = "A guide edge or obstacle cuts off a selected hole from the contour.";
                return false;
            }
        }
    }
    if (region.size() <= 1) {
        return true;
    }
    VPaths kept;
    for (const auto& rp : region) {
        bool hasHole = false;
        for (const auto& hole : holes) {
            if (!hole.empty() && locatePointInPath(hole.front(), rp, tol) == PointLoc::Inside) {
                hasHole = true;
                break;
            }
        }
        if (hasHole) {
            kept.push_back(rp);
        }
    }
    if (kept.empty()) {
        error = "No contour component contains the selected holes.";
        return false;
    }
    region = std::move(kept);
    return true;
}

bool minimumObstacleHoleDistance(
    const VPaths& holes,
    const std::vector<ObstacleCurve>& obstacles,
    double& minDistance
)
{
    minDistance = std::numeric_limits<double>::infinity();
    for (const auto& hole : holes) {
        for (const auto& obs : obstacles) {
            const std::size_t nseg = obs.closed ? obs.pts.size() : obs.pts.size() - 1;
            for (std::size_t i = 0; i < hole.size(); ++i) {
                const V2& a = hole[i];
                const V2& b = hole[(i + 1) % hole.size()];
                for (std::size_t j = 0; j < nseg; ++j) {
                    const V2& c = obs.pts[j];
                    const V2& d = obs.pts[(j + 1) % obs.pts.size()];
                    minDistance =
                        std::min(minDistance, segmentSegmentDistance(a, b, c, d));
                }
            }
        }
    }
    return std::isfinite(minDistance);
}

// ---------------------------------------------------------------------------
// Fitting

V2 curveTangentAt(const Part::GeomCurve* curve, double u)
{
    const Base::Vector3d d = curve->firstDerivativeAtParameter(u);
    return normalized(V2 {d.x, d.y});
}

V2 curveValueAt(const Part::GeomCurve* curve, double u)
{
    const Base::Vector3d v = curve->value(u);
    return {v.x, v.y};
}

VPath sampleCurvePolyline(const Part::GeomCurve* curve, int count)
{
    VPath out;
    const double u0 = curve->getFirstParameter();
    const double u1 = curve->getLastParameter();
    const int n = std::max(8, count);
    out.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        const double u = u0 + (u1 - u0) * static_cast<double>(i) / static_cast<double>(n - 1);
        out.push_back(curveValueAt(curve, u));
    }
    removeConsecutiveDuplicates(out, 1e-10);
    return out;
}

std::unique_ptr<Part::GeomBSplineCurve> makeClosedSpline(
    VPath boundary,
    double fitTol,
    std::string& error
)
{
    boundary = simplifyClosed(std::move(boundary), fitTol, 320);
    if (boundary.size() < 4) {
        // Resample to at least four distinct points.
        VPath tmp = boundary;
        boundary.clear();
        const PathMetrics m = computePathMetrics(tmp);
        if (m.total <= 1e-10) {
            error = "Generated contour is degenerate.";
            return nullptr;
        }
        for (int i = 0; i < 8; ++i) {
            boundary.push_back(pointOnClosedPathAt(tmp, m, m.total * i / 8.0));
        }
    }
    try {
        Handle(TColgp_HArray1OfPnt) pts = new TColgp_HArray1OfPnt(1, static_cast<int>(boundary.size()));
        for (std::size_t i = 0; i < boundary.size(); ++i) {
            pts->SetValue(static_cast<int>(i) + 1, gp_Pnt(boundary[i].x, boundary[i].y, 0.0));
        }
        const double tol = std::max(1e-7, fitTol * 0.05);
        GeomAPI_Interpolate interp(pts, true, tol);
        interp.Perform();
        if (!interp.IsDone()) {
            error = "Failed to fit a closed smooth curve to the contour.";
            return nullptr;
        }
        return std::make_unique<Part::GeomBSplineCurve>(interp.Curve());
    }
    catch (const Standard_Failure& e) {
        error = std::string("Failed to fit a closed smooth curve: ") + e.GetMessageString();
        return nullptr;
    }
}

std::unique_ptr<Part::GeomBSplineCurve> makeOpenSpline(
    VPath pts,
    const V2& startTan,
    const V2& endTan,
    double fitTol,
    std::string& error
)
{
    removeConsecutiveDuplicates(pts, std::max(1e-9, fitTol * 0.05));
    if (pts.size() < 2) {
        error = "Generated connector is degenerate.";
        return nullptr;
    }
    if (pts.size() > 2) {
        pts = simplifyOpen(pts, fitTol);
        for (int attempt = 0; pts.size() > 160 && attempt < 8; ++attempt) {
            pts = simplifyOpen(pts, fitTol * std::pow(2.0, attempt + 1));
        }
    }
    try {
        Handle(TColgp_HArray1OfPnt) ptsArr = new TColgp_HArray1OfPnt(1, static_cast<int>(pts.size()));
        for (std::size_t i = 0; i < pts.size(); ++i) {
            ptsArr->SetValue(static_cast<int>(i) + 1, gp_Pnt(pts[i].x, pts[i].y, 0.0));
        }
        const double tol = std::max(1e-7, fitTol * 0.05);
        GeomAPI_Interpolate interp(ptsArr, false, tol);
        const V2 t0 = normalized(startTan);
        const V2 t1 = normalized(endTan);
        interp.Load(gp_Vec(t0.x, t0.y, 0.0), gp_Vec(t1.x, t1.y, 0.0), true);
        interp.Perform();
        if (!interp.IsDone()) {
            error = "Failed to fit a smooth connector to the guide edge.";
            return nullptr;
        }
        return std::make_unique<Part::GeomBSplineCurve>(interp.Curve());
    }
    catch (const Standard_Failure& e) {
        error = std::string("Failed to fit a connector spline: ") + e.GetMessageString();
        return nullptr;
    }
}

struct GuideSpan
{
    std::size_t guideIndex = 0;
    double startS = 0.0;
    double endS = 0.0;
};

struct Projection
{
    double arclength = 0.0;
    double distance = std::numeric_limits<double>::infinity();
    V2 point;
};

Projection projectPointToClosedPath(const V2& p, const VPath& path, const PathMetrics& m)
{
    Projection best;
    for (std::size_t i = 0; i < path.size(); ++i) {
        const std::size_t j = (i + 1) % path.size();
        ClosestPoint c = closestOnSegment(p, path[i], path[j]);
        if (c.distance < best.distance) {
            best.distance = c.distance;
            best.point = c.point;
            best.arclength = m.arcAtVertex[i] + c.t * dist(path[i], path[j]);
        }
    }
    return best;
}

VPath extractClosedIntervalPoints(
    const VPath& boundary,
    const PathMetrics& m,
    double s0,
    double s1,
    const V2& startPoint,
    const V2& endPoint
)
{
    VPath out;
    out.push_back(startPoint);
    if (m.total <= 1e-12 || s1 <= s0 + 1e-10) {
        out.push_back(endPoint);
        return out;
    }
    const long long k0 = static_cast<long long>(std::floor(s0 / m.total)) - 1;
    const long long k1 = static_cast<long long>(std::ceil(s1 / m.total)) + 1;
    for (long long k = k0; k <= k1; ++k) {
        for (std::size_t i = 0; i < boundary.size(); ++i) {
            const double s = m.arcAtVertex[i] + static_cast<double>(k) * m.total;
            if (s > s0 + 1e-8 && s < s1 - 1e-8) {
                out.push_back(boundary[i]);
            }
        }
    }
    out.push_back(endPoint);
    removeConsecutiveDuplicates(out, 1e-9);
    return out;
}

V2 polylineTangentAt(const VPath& pts, std::size_t idx)
{
    if (pts.size() < 2) {
        return {1.0, 0.0};
    }
    if (idx == 0) {
        return normalized(pts[1] - pts[0]);
    }
    if (idx + 1 >= pts.size()) {
        return normalized(pts.back() - pts[pts.size() - 2]);
    }
    V2 t = normalized(pts[idx + 1] - pts[idx - 1]);
    if (length2(t) < 1e-20) {
        t = normalized(pts[idx + 1] - pts[idx]);
    }
    return t;
}

V2 cubicBezierPoint(const V2& p0, const V2& p1, const V2& p2, const V2& p3, double u)
{
    const double v = 1.0 - u;
    return p0 * (v * v * v) + p1 * (3.0 * v * v * u) + p2 * (3.0 * v * u * u)
        + p3 * (u * u * u);
}

// Build interpolation points for a connector between two guide endpoints.
// Near each endpoint a cubic Bezier blend matches the guide tangent and the
// tangent of the offset contour, avoiding inward oscillation of the fitted
// spline when the endpoint tangent differs strongly from the boundary.
VPath buildConnectorFitPoints(
    const VPath& raw,
    const V2& startTan,
    const V2& endTan,
    double trimDistance
)
{
    if (raw.size() <= 2) {
        return raw;
    }
    const double total = polylineLength(raw, false);
    if (total <= 1e-10) {
        return {raw.front(), raw.back()};
    }
    const double trim = std::min(trimDistance, total * 0.22);
    std::vector<double> cum(raw.size(), 0.0);
    for (std::size_t i = 1; i < raw.size(); ++i) {
        cum[i] = cum[i - 1] + dist(raw[i - 1], raw[i]);
    }
    std::vector<std::size_t> kept;
    for (std::size_t i = 1; i + 1 < raw.size(); ++i) {
        if (cum[i] >= trim && total - cum[i] >= trim) {
            kept.push_back(i);
        }
    }
    if (kept.empty()) {
        return {raw.front(), raw.back()};
    }

    const V2 A = raw.front();
    const V2 B = raw.back();
    const std::size_t firstKeep = kept.front();
    const std::size_t lastKeep = kept.back();
    const int blendSamples = 12;

    VPath out;
    out.reserve(raw.size() + static_cast<std::size_t>(blendSamples) * 2);
    out.push_back(A);
    {
        const V2 P = raw[firstKeep];
        const V2 tP = polylineTangentAt(raw, firstKeep);
        const double D = dist(A, P);
        const V2 c1 = A + normalized(startTan) * (D / 3.0);
        const V2 c2 = P - tP * (D / 3.0);
        for (int s = 1; s < blendSamples; ++s) {
            out.push_back(cubicBezierPoint(A, c1, c2, P, static_cast<double>(s) / blendSamples));
        }
    }
    for (std::size_t i = firstKeep; i <= lastKeep; ++i) {
        out.push_back(raw[i]);
    }
    {
        const V2 P = raw[lastKeep];
        const V2 tP = polylineTangentAt(raw, lastKeep);
        const double D = dist(P, B);
        const V2 c1 = P + tP * (D / 3.0);
        const V2 c2 = B - normalized(endTan) * (D / 3.0);
        for (int s = 1; s < blendSamples; ++s) {
            out.push_back(cubicBezierPoint(P, c1, c2, B, static_cast<double>(s) / blendSamples));
        }
    }
    out.push_back(B);
    removeConsecutiveDuplicates(out, 1e-9);
    return out;
}

// ---------------------------------------------------------------------------
// Main builder

struct BuildParams
{
    double d = 1.0;
    double r = 0.0;
    double dClear = 1.0;
    double sampleTol = 0.005;
    double fitTol = 0.002;
    double buildMargin = 0.01;
    double arcTol = 0.005;
    double areaEps = 1e-8;
    double diag = 1.0;
    double hf = 0.5;
    double guideTol = 0.01;
    double clearTol = 1e-3;
    double connEps = 1e-5;
};

bool extractGuideSpans(
    const VPath& boundary,
    const PathMetrics& metrics,
    const std::vector<GuideWork>& guides,
    const BuildParams& p,
    std::vector<GuideSpan>& spans,
    std::string& error
)
{
    spans.clear();
    const double L = metrics.total;
    for (std::size_t gi = 0; gi < guides.size(); ++gi) {
        const GuideWork& g = guides[gi];
        if (g.pts.size() < 2) {
            error = "Guide geometry is degenerate.";
            return false;
        }
        const Projection ps = projectPointToClosedPath(g.pts.front(), boundary, metrics);
        const Projection pe = projectPointToClosedPath(g.pts.back(), boundary, metrics);
        if (ps.distance > p.guideTol || pe.distance > p.guideTol) {
            error = "A guide edge is no longer on the generated outer contour.";
            return false;
        }
        double delta = pe.arclength - ps.arclength;
        while (delta < -1e-9) {
            delta += L;
        }
        while (delta >= L - 1e-9 && L > 1e-9) {
            delta -= L;
        }
        const double guideLen = std::max(g.length, 1e-12);
        if (std::abs(delta - guideLen) > std::max(p.guideTol * 8.0, guideLen * 0.05)) {
            error = "A guide edge could not be matched to the outer contour in order.";
            return false;
        }
        // Verify guide samples project into the expected interval and close to it.
        const int sampleCount =
            std::clamp(static_cast<int>(std::ceil(guideLen / std::max(p.sampleTol, 1e-4))), 4, 160);
        const VPath samples = samplePolylineByCount(g.pts, sampleCount);
        for (const auto& sp : samples) {
            const Projection pr = projectPointToClosedPath(sp, boundary, metrics);
            if (pr.distance > p.guideTol) {
                error = "A guide edge could not be preserved on the outer contour.";
                return false;
            }
            double dlt = pr.arclength - ps.arclength;
            while (dlt < -1e-9) {
                dlt += L;
            }
            if (dlt > delta + p.guideTol * 3.0 && dlt < L - p.guideTol * 3.0) {
                error = "Guide edges overlap or are out of order on the outer contour.";
                return false;
            }
        }
        // Any boundary vertices in the guide interval must lie on the guide.
        for (std::size_t k = 0; k < 3; ++k) {
            const double shift = static_cast<double>(k) * L;
            for (std::size_t i = 0; i < boundary.size(); ++i) {
                const double s = metrics.arcAtVertex[i] + shift;
                if (s > ps.arclength + p.guideTol && s < ps.arclength + delta - p.guideTol) {
                    if (pointPolylineDistance(boundary[i], g.pts, false) > p.guideTol * 3.0) {
                        error = "The outer contour deviates from a guide edge.";
                        return false;
                    }
                }
            }
        }
        spans.push_back({gi, ps.arclength, ps.arclength + delta});
    }

    // Spans must not overlap cyclically.
    if (spans.size() > 1) {
        std::sort(spans.begin(), spans.end(), [](const GuideSpan& a, const GuideSpan& b) {
            return a.startS < b.startS;
        });
        for (std::size_t i = 0; i < spans.size(); ++i) {
            const double lenI = spans[i].endS - spans[i].startS;
            if (lenI <= 0.0 || lenI >= L - 1e-7) {
                error = "A guide edge covers the entire contour or has invalid length.";
                return false;
            }
            for (std::size_t j = 0; j < spans.size(); ++j) {
                if (i == j) {
                    continue;
                }
                double delta = spans[j].startS - spans[i].startS;
                while (delta < 0.0) {
                    delta += L;
                }
                while (delta >= L) {
                    delta -= L;
                }
                if (delta < lenI - 1e-5) {
                    error = "Guide edges overlap on the outer contour.";
                    return false;
                }
            }
        }
    }
    return true;
}

bool validateOutputContour(
    const VPath& preview,
    const std::vector<bool>& pointIsGuide,
    const VPaths& holes,
    const std::vector<ObstacleCurve>& obstacles,
    const std::vector<V2>& guideEndpoints,
    const BuildParams& p,
    std::string& error
)
{
    if (preview.size() < 4) {
        error = "Generated contour is degenerate.";
        return false;
    }
    if (polylineSelfIntersects(preview, true)) {
        error = "The generated contour self-intersects; reduce the smoothing radius or offset.";
        return false;
    }
    if (signedArea(preview) <= 0.0) {
        error = "Internal error: generated contour has wrong orientation.";
        return false;
    }

    // Holes strictly inside.
    for (const auto& hole : holes) {
        for (const auto& hp : hole) {
            const PointLoc l = locatePointInPath(hp, preview, 1e-8);
            if (l != PointLoc::Inside) {
                error = "The generated contour does not strictly enclose every selected hole.";
                return false;
            }
        }
        for (std::size_t i = 0; i < hole.size(); ++i) {
            const V2& a = hole[i];
            const V2& b = hole[(i + 1) % hole.size()];
            for (std::size_t j = 0; j < preview.size(); ++j) {
                const V2& c = preview[j];
                const V2& d = preview[(j + 1) % preview.size()];
                if (segmentsIntersect(a, b, c, d, 1e-10)) {
                    error = "The generated contour crosses a selected hole.";
                    return false;
                }
            }
        }
    }

    // Obstacles strictly outside.
    for (const auto& obs : obstacles) {
        for (const auto& op : obs.pts) {
            if (locatePointInPath(op, preview, 1e-8) != PointLoc::Outside) {
                error = "An obstacle is not strictly outside the generated contour.";
                return false;
            }
        }
        const std::size_t nseg = obs.closed ? obs.pts.size() : obs.pts.size() - 1;
        for (std::size_t i = 0; i < nseg; ++i) {
            const V2& a = obs.pts[i];
            const V2& b = obs.pts[(i + 1) % obs.pts.size()];
            for (std::size_t j = 0; j < preview.size(); ++j) {
                const V2& c = preview[j];
                const V2& d = preview[(j + 1) % preview.size()];
                if (segmentsIntersect(a, b, c, d, 1e-10)) {
                    error = "The generated contour crosses an obstacle.";
                    return false;
                }
            }
        }
    }

    // Clearance validation on generated parts, allowing guide endpoints a small
    // transition zone (guide edges themselves may be closer than d by design).
    const double blendRadius = std::max(p.hf * 2.0, p.sampleTol * 8.0);
    const double required = std::max(0.0, p.d - p.clearTol);
    for (std::size_t i = 0; i < preview.size(); ++i) {
        if (pointIsGuide[i]) {
            continue;
        }
        const V2& pt = preview[i];
        bool nearGuideEndpoint = false;
        for (const auto& gp : guideEndpoints) {
            if (dist(pt, gp) <= blendRadius) {
                nearGuideEndpoint = true;
                break;
            }
        }
        if (nearGuideEndpoint) {
            continue;
        }
        for (const auto& hole : holes) {
            const double dd = pointPolylineDistance(pt, hole, true);
            if (dd < required) {
                double nearestEndpoint = std::numeric_limits<double>::infinity();
                for (const auto& gp : guideEndpoints) {
                    nearestEndpoint = std::min(nearestEndpoint, dist(pt, gp));
                }
                error = "The generated contour is closer than the offset distance to a hole (idx "
                    + std::to_string(i) + "/" + std::to_string(preview.size()) + " pt ("
                    + std::to_string(pt.x) + ", " + std::to_string(pt.y) + ") clearance "
                    + std::to_string(dd) + " required " + std::to_string(required)
                    + " endpointDist " + std::to_string(nearestEndpoint) + ")";
                return false;
            }
        }
        for (const auto& obs : obstacles) {
            const double dd = pointPolylineDistance(pt, obs.pts, obs.closed);
            if (dd < required) {
                error = "The generated contour is closer than the offset distance to an obstacle.";
                return false;
            }
        }
    }
    return true;
}

}  // namespace

SmoothEnvelopeResult computeSmoothEnvelope(
    const SketchObject& sketch,
    const std::vector<int>& selectedGeoIds,
    double distance,
    double smoothing
)
{
    SmoothEnvelopeResult result;
    if (!std::isfinite(distance) || distance <= 0.0) {
        result.error = "Outer offset distance must be greater than zero.";
        return result;
    }
    if (!std::isfinite(smoothing) || smoothing < 0.0) {
        result.error = "Smoothing radius cannot be negative.";
        return result;
    }

    PreparedSketch prepared;
    double sampleTol = 0.005;
    double connTol = 1e-4;
    std::string error;
    if (!prepareSketch(
            sketch,
            selectedGeoIds,
            distance,
            prepared,
            error,
            sampleTol,
            connTol
        )) {
        result.error = error;
        return result;
    }
    (void)connTol;

    BuildParams p;
    p.d = distance;
    p.r = smoothing;
    p.diag = prepared.diagonal;
    p.sampleTol = sampleTol;
    p.buildMargin = std::max(0.0015, sampleTol * 2.2);
    p.arcTol = std::min(sampleTol, std::max(1e-4, p.buildMargin * 0.08));
    p.fitTol = std::max(0.0005, sampleTol * 0.5);
    p.dClear = distance + p.buildMargin;
    p.hf = 0.5 * p.dClear;
    p.guideTol = std::max(0.0015, sampleTol * 4.0);
    p.clearTol = std::max(1e-4, sampleTol * 0.35);
    p.connEps = std::max(1e-5, sampleTol * 0.05);
    const double areaEps = std::max(1e-8, std::pow(std::max(p.guideTol * 0.1, 1e-5), 2));

    // Fill the union of selected holes (nested/overlapping selection).
    VPaths holes = clipperUnion(prepared.holePolygons, areaEps);
    if (holes.empty()) {
        result.error = "Selected hole loops are degenerate.";
        return result;
    }

    // Basic conflict checks between input categories.
    for (const auto& guide : prepared.guides) {
        if (guideIntersectsHole(guide, holes, 1e-8)) {
            result.error = "A guide edge crosses or touches a selected hole.";
            return result;
        }
        if (polylineSelfIntersects(guide.pts, false)) {
            result.error = "A selected guide edge is self-intersecting.";
            return result;
        }
        if (guideIntersectsObstacle(guide, prepared.obstacles)) {
            result.error = "A guide edge crosses or touches an obstacle.";
            return result;
        }
    }
    for (const auto& obs : prepared.obstacles) {
        for (const auto& op : obs.pts) {
            for (const auto& hole : holes) {
                if (locatePointInPath(op, hole, 1e-8) != PointLoc::Outside) {
                    result.error = "An obstacle lies inside or touches a selected hole.";
                    return result;
                }
            }
        }
        const std::size_t nseg = obs.closed ? obs.pts.size() : obs.pts.size() - 1;
        for (std::size_t j = 0; j < nseg; ++j) {
            const V2& a = obs.pts[j];
            const V2& b = obs.pts[(j + 1) % obs.pts.size()];
            for (const auto& hole : holes) {
                for (std::size_t k = 0; k < hole.size(); ++k) {
                    if (segmentsIntersect(a, b, hole[k], hole[(k + 1) % hole.size()], 1e-9)) {
                        result.error = "An obstacle intersects a selected hole.";
                        return result;
                    }
                }
            }
        }
    }
    double minHoleObstacle = std::numeric_limits<double>::infinity();
    if (minimumObstacleHoleDistance(holes, prepared.obstacles, minHoleObstacle)
        && minHoleObstacle < 2.0 * distance - 1e-7) {
        result.error = "Not enough space between a selected hole and an obstacle (needs at least "
                      "2 x offset distance).";
        return result;
    }

    // Build inflated hole blobs.
    VPaths holeBlobs;
    for (const auto& hole : holes) {
        VPaths inflated = clipperOffsetClosed(hole, p.dClear, p.arcTol);
        for (auto& path : inflated) {
            holeBlobs.push_back(std::move(path));
        }
    }
    VPaths region = clipperUnion(holeBlobs, areaEps);
    if (region.empty()) {
        result.error = "Failed to offset the selected holes.";
        return result;
    }

    // Forbidden curves used while bridging hole blobs.
    std::vector<ForbiddenCurve> baseForbidden;
    for (const auto& obs : prepared.obstacles) {
        baseForbidden.push_back({obs.pts, obs.closed, p.dClear + p.hf});
    }
    for (const auto& guide : prepared.guides) {
        baseForbidden.push_back({guide.pts, false, p.hf + p.connEps});
    }

    if (!connectComponents(
            region,
            baseForbidden,
            p.hf,
            p.arcTol,
            areaEps,
            p.connEps + p.arcTol,
            error
        )) {
        result.error = error;
        return result;
    }

    auto applyClosing = [&](const VPaths& input, double radius) -> VPaths {
        if (radius <= 1e-10) {
            return input;
        }
        VPaths expanded;
        for (const auto& path : input) {
            VPaths out = clipperOffsetClosed(path, radius, p.arcTol);
            for (auto& q : out) {
                expanded.push_back(std::move(q));
            }
        }
        VPaths expandedUnion = clipperUnion(expanded, areaEps);
        if (expandedUnion.empty()) {
            return {};
        }
        VPaths closed;
        for (const auto& path : expandedUnion) {
            VPaths out = clipperOffsetClosed(path, -radius, p.arcTol);
            for (auto& q : out) {
                closed.push_back(std::move(q));
            }
        }
        return clipperUnion(closed, areaEps);
    };

    VPaths baseSmooth = applyClosing(region, p.r);
    if (baseSmooth.empty()) {
        result.error = "Smoothing radius is too large for the selected geometry.";
        return result;
    }
    region = std::move(baseSmooth);

    // Prepare guide geometry and orient each chain so the holes lie on its left.
    std::vector<GuideWork> guides;
    guides.reserve(prepared.guides.size());
    for (const auto& gi : prepared.guides) {
        GuideWork g;
        g.pts = gi.pts;
        g.startTan = gi.startTan;
        g.endTan = gi.endTan;
        buildGuideDerivedGeometry(g, p.hf, 0.0, p.arcTol);
        if (leftSideScore(g, holes) < 0.0) {
            reverseGuide(g);
        }
        const double cutWidth =
            std::max(p.diag * 4.0, 100.0) + p.r * 4.0 + p.d * 4.0;
        buildGuideDerivedGeometry(g, p.hf, cutWidth, p.arcTol);
        if (g.cut.size() < 3 || g.strip.size() < 3) {
            result.error = "Failed to construct geometry around a guide edge.";
            return result;
        }
        guides.push_back(std::move(g));
    }

    // Process guides: cut the exterior side, fill the interior side toward the
    // existing region, and cut again so the guide itself stays exactly exposed.
    std::vector<ForbiddenCurve> guideObstacles;
    for (const auto& obs : prepared.obstacles) {
        guideObstacles.push_back({obs.pts, obs.closed, p.hf + p.connEps});
    }
    VPaths processedCuts;
    for (auto& g : guides) {
        region = clipperDifference(region, {g.cut}, areaEps);
        if (region.empty()) {
            result.error = "A guide edge cuts away the entire envelope.";
            return result;
        }
        if (!keepHoleComponents(region, holes, 1e-8, error)) {
            result.error = error;
            return result;
        }
        processedCuts.push_back(g.cut);
        const int sampleCount = std::clamp(
            static_cast<int>(std::ceil(g.length / std::max(p.hf * 0.75, 1e-6))),
            2,
            600
        );
        const VPath undersideSamples = samplePolylineByCount(g.underside, sampleCount);
        VPaths additions;
        additions.push_back(g.strip);
        VPaths bridgeSegments;
        for (const auto& q : undersideSamples) {
            const PointLoc loc = locatePointInPaths(q, region, 1e-7);
            if (loc == PointLoc::Inside) {
                continue;
            }
            // Closest boundary point on the current envelope.
            double best = std::numeric_limits<double>::infinity();
            V2 target;
            for (const auto& rp : region) {
                for (std::size_t i = 0; i < rp.size(); ++i) {
                    ClosestPoint c = closestOnSegment(q, rp[i], rp[(i + 1) % rp.size()]);
                    if (c.distance < best) {
                        best = c.distance;
                        target = c.point;
                    }
                }
            }
            if (!std::isfinite(best) || best <= 1e-9) {
                continue;
            }
            // The capsule around this bridge must not contain obstacle geometry.
            if (!segmentClearOfForbidden(q, target, guideObstacles, 0.0)) {
                continue;
            }
            bridgeSegments.push_back({q, target});
        }
        if (!bridgeSegments.empty()) {
            VPaths buffers = clipperOffsetOpen(bridgeSegments, p.hf, p.arcTol);
            for (auto& bp : buffers) {
                additions.push_back(std::move(bp));
            }
        }
        VPaths support = clipperUnion(additions, areaEps);
        VPaths merged = region;
        merged.insert(merged.end(), support.begin(), support.end());
        region = clipperUnion(merged, areaEps);
        region = clipperDifference(region, processedCuts, areaEps);
        if (region.empty()) {
            result.error = "A guide edge conflicts with the selected holes or obstacles.";
            return result;
        }
        if (!keepHoleComponents(region, holes, 1e-8, error)) {
            result.error = error;
            return result;
        }
    }

    // If some guide support did not yet reach the rest, connect remaining pieces.
    if (region.size() > 1 && !guides.empty()) {
        std::vector<ForbiddenCurve> connectForbidden;
        for (const auto& obs : prepared.obstacles) {
            connectForbidden.push_back({obs.pts, obs.closed, p.dClear + p.hf});
        }
        for (const auto& g : guides) {
            connectForbidden.push_back({g.pts, false, p.hf - 1e-5});
        }
        if (!connectComponents(
                region,
                connectForbidden,
                p.hf,
                p.arcTol,
                areaEps,
                p.connEps + p.arcTol,
                error
            )) {
            result.error = error;
            return result;
        }
    }

    // Final smoothing, then restore exact guide edges.
    if (p.r > 1e-10) {
        VPaths smoothed = applyClosing(region, p.r);
        if (smoothed.empty()) {
            result.error = "Smoothing radius is too large for the selected geometry.";
            return result;
        }
        region = std::move(smoothed);
    }
    if (!guides.empty()) {
        region = clipperDifference(region, processedCuts, areaEps);
        if (region.empty()) {
            result.error = "Smoothing radius is too large to keep the guide edges on the contour.";
            return result;
        }
        if (!keepHoleComponents(region, holes, 1e-8, error)) {
            result.error = error;
            return result;
        }
    }
    region = keepOuterPaths(region, areaEps);
    if (region.size() != 1) {
        result.error = "Unable to form a single closed outer contour (obstacles or smoothing "
                       "radius may split or enclose the region).";
        return result;
    }
    VPath boundary = sanitizePath(region.front(), true);
    ensureCCW(boundary);
    if (boundary.size() < 3) {
        result.error = "Generated contour is degenerate.";
        return result;
    }

    // Guide exposure check.
    for (const auto& g : guides) {
        const VPath samplePts = samplePolylineByCount(
            g.pts,
            std::clamp(
                static_cast<int>(std::ceil(g.length / std::max(p.sampleTol * 2.0, 1e-4))),
                3,
                120
            )
        );
        for (std::size_t si = 0; si < samplePts.size(); ++si) {
            const V2& pt = samplePts[si];
            ClosestPoint cp = closestOnPolyline(pt, g.pts, false);
            const std::size_t segIdx =
                std::min(cp.segment, g.pts.size() >= 2 ? g.pts.size() - 2 : 0);
            V2 dir = normalized(g.pts[segIdx + 1] - g.pts[segIdx]);
            V2 ln = leftNormal(dir);
            V2 rn = rightNormal(dir);
            const double onBoundary = pointPolylineDistance(pt, boundary, true);
            if (onBoundary > p.guideTol * 2.0) {
                result.error = "A guide edge is not preserved on the final contour.";
                return result;
            }
            // Endpoints lie at a corner of the contour; a perpendicular offset
            // from an endpoint can land exactly on the end cap boundary.
            if (si == 0 || si + 1 == samplePts.size()) {
                continue;
            }
            const double epsIn = std::min(p.hf * 0.5, std::max(p.sampleTol, 1e-3));
            const double epsOut = std::max(p.sampleTol * 0.25, 1e-4);
            const PointLoc inLoc = locatePointInPath(pt + ln * epsIn, boundary, 1e-8);
            const PointLoc outLoc = locatePointInPath(pt + rn * epsOut, boundary, 1e-8);
            if (inLoc != PointLoc::Inside) {
                result.error = "A guide edge has no contour interior on its inner side.";
                return result;
            }
            if (outLoc != PointLoc::Outside) {
                result.error = "A guide edge is covered on its outer side; check for overlapping "
                               "guides or obstacles.";
                return result;
            }
        }
    }

    // Check obstacles against the polygonal region before fitting.
    if (obstacleInsideOrCrossingRegion(prepared.obstacles, region, 1e-8, error)) {
        if (p.r > 1e-10) {
            result.error = "Smoothing radius is too large or an obstacle conflicts with the "
                           "contour: "
                + error;
        }
        else {
            result.error = error;
        }
        return result;
    }
    if (holeInsideRegion(holes, region, 1e-8, error)) {
        result.error = error;
        return result;
    }

    // Ensure the polygonal boundary itself respects the requested clearance from
    // obstacles (ignoring guide edges, which are explicitly allowed closer).
    for (const auto& bp : boundary) {
        bool onGuide = false;
        for (const auto& g : guides) {
            if (pointPolylineDistance(bp, g.pts, false) <= p.guideTol * 1.5) {
                onGuide = true;
                break;
            }
        }
        if (onGuide) {
            continue;
        }
        for (const auto& obs : prepared.obstacles) {
            if (pointPolylineDistance(bp, obs.pts, obs.closed) < p.d - p.clearTol) {
                result.error = "Smoothing radius is too large: the contour gets closer than the "
                               "offset distance to an obstacle.";
                return result;
            }
        }
    }

    const PathMetrics metrics = computePathMetrics(boundary);
    if (metrics.total <= 1e-10) {
        result.error = "Generated contour has zero length.";
        return result;
    }

    VPath previewPath;
    std::vector<bool> previewIsGuide;

    if (guides.empty()) {
        auto curve = makeClosedSpline(boundary, p.fitTol, error);
        if (!curve) {
            result.error = error;
            return result;
        }
        const int sampleCount = std::clamp(
            static_cast<int>(std::ceil(metrics.total / std::max(p.sampleTol * 2.0, 1e-3))),
            64,
            600
        );
        previewPath = sampleCurvePolyline(curve.get(), sampleCount);
        if (previewPath.size() > 2 && near(previewPath.front(), previewPath.back(), 1e-7)) {
            previewPath.pop_back();
        }
        previewIsGuide.assign(previewPath.size(), false);
        result.generated.push_back(
            std::unique_ptr<Part::Geometry>(std::move(curve))
        );
    }
    else {
        std::vector<GuideSpan> spans;
        if (!extractGuideSpans(boundary, metrics, guides, p, spans, error)) {
            result.error = error;
            return result;
        }
        const double L = metrics.total;
        std::vector<V2> guideEndpoints;
        for (const auto& g : guides) {
            guideEndpoints.push_back(g.pts.front());
            guideEndpoints.push_back(g.pts.back());
        }

        // Build connectors in boundary order.
        struct ConnectorData
        {
            VPath sample;
            bool valid = false;
        };
        std::vector<ConnectorData> connectors(spans.size());
        for (std::size_t i = 0; i < spans.size(); ++i) {
            const std::size_t gi = spans[i].guideIndex;
            const std::size_t ni = spans[(i + 1) % spans.size()].guideIndex;
            double s0 = spans[i].endS;
            double s1 = spans[(i + 1) % spans.size()].startS;
            while (s1 < s0 - 1e-7) {
                s1 += L;
            }
            const GuideWork& gOut = guides[gi];
            const GuideWork& gIn = guides[ni];
            const V2 startPt = gOut.pts.back();
            const V2 endPt = gIn.pts.front();
            if (dist(startPt, endPt) <= std::max(1e-4, p.sampleTol * 0.1)
                && s1 - s0 <= std::max(p.guideTol * 4.0, 1e-3)) {
                // Guides meet directly; no connector curve is needed.
                connectors[i].sample = {startPt, endPt};
                connectors[i].valid = true;
                continue;
            }
            VPath raw =
                extractClosedIntervalPoints(boundary, metrics, s0, s1, startPt, endPt);
            VPath fitPts = buildConnectorFitPoints(
                raw,
                gOut.endTan,
                gIn.startTan,
                std::max(p.hf * 1.4, p.sampleTol * 8.0)
            );
            if (fitPts.size() < 2) {
                result.error = "A generated connector between guide edges is degenerate.";
                return result;
            }
            auto connector = makeOpenSpline(fitPts, gOut.endTan, gIn.startTan, p.fitTol, error);
            if (!connector) {
                result.error = error;
                return result;
            }
            // Verify tangent directions at endpoints.
            const double u0 = connector->getFirstParameter();
            const double u1 = connector->getLastParameter();
            const V2 cStartTan = curveTangentAt(connector.get(), u0);
            const V2 cEndTan = curveTangentAt(connector.get(), u1);
            if (dot(cStartTan, normalized(gOut.endTan)) < 0.999
                || dot(cEndTan, normalized(gIn.startTan)) < 0.999) {
                result.error = "Could not fit a tangent-continuous connector to the guide edges.";
                return result;
            }
            const double cLen = dist(startPt, endPt) + polylineLength(fitPts, false);
            const int sampleCount = std::clamp(
                static_cast<int>(std::ceil(cLen / std::max(p.sampleTol * 2.0, 1e-3))),
                24,
                360
            );
            VPath sample = sampleCurvePolyline(connector.get(), sampleCount);
            // Snap endpoints exactly to the guide endpoints.
            if (!sample.empty()) {
                sample.front() = startPt;
                sample.back() = endPt;
            }
            connectors[i].sample = std::move(sample);
            connectors[i].valid = true;
            result.generated.push_back(
                std::unique_ptr<Part::Geometry>(std::move(connector))
            );
        }

        // Assemble preview contour in the order guide0 -> connector0 -> guide1 ...
        // Spans are already sorted along the boundary, so span i's guide starts
        // the sequence.
        for (std::size_t i = 0; i < spans.size(); ++i) {
            const std::size_t gi = spans[i].guideIndex;
            const GuideWork& g = guides[gi];
            for (const auto& pt : g.pts) {
                if (previewPath.empty() || !near(previewPath.back(), pt, 1e-8)) {
                    previewPath.push_back(pt);
                    previewIsGuide.push_back(true);
                }
            }
            if (connectors[i].valid && connectors[i].sample.size() >= 2) {
                for (std::size_t k = 1, end = connectors[i].sample.size() - 1; k < end; ++k) {
                    const V2& pt = connectors[i].sample[k];
                    if (previewPath.empty() || !near(previewPath.back(), pt, 1e-8)) {
                        previewPath.push_back(pt);
                        previewIsGuide.push_back(false);
                    }
                }
            }
        }
        removeConsecutiveDuplicates(previewPath, 1e-8);
        // Keep isGuide flags aligned with duplicate removal.
        if (previewPath.size() != previewIsGuide.size()) {
            // Re-synchronise conservatively by classifying each point against guides.
            previewIsGuide.resize(previewPath.size(), false);
            for (std::size_t i = 0; i < previewPath.size(); ++i) {
                bool onGuide = false;
                for (const auto& g : guides) {
                    if (pointPolylineDistance(previewPath[i], g.pts, false)
                        <= std::max(p.sampleTol * 0.5, 1e-6)) {
                        onGuide = true;
                        break;
                    }
                }
                previewIsGuide[i] = onGuide;
            }
        }
        // Remove any duplicated closing point; preview is an open cyclic list.
        if (previewPath.size() > 2 && near(previewPath.front(), previewPath.back(), 1e-7)) {
            previewPath.pop_back();
            previewIsGuide.pop_back();
        }

        if (!validateOutputContour(
                previewPath,
                previewIsGuide,
                holes,
                prepared.obstacles,
                guideEndpoints,
                p,
                error
            )) {
                result.error = error;
                return result;
            }
    }

    if (guides.empty()) {
        // Validate the single closed spline preview as well.
        std::vector<bool> flags(previewPath.size(), false);
        std::string valError;
        if (!validateOutputContour(
                previewPath,
                flags,
                holes,
                prepared.obstacles,
                {},
                p,
                valError
            )) {
            result.error = valError;
            return result;
        }
    }

    if (result.generated.empty()) {
        result.error = "No generated geometry was produced.";
        return result;
    }

    result.preview.clear();
    result.preview.reserve(previewPath.size());
    for (const auto& pt : previewPath) {
        result.preview.emplace_back(pt.x, pt.y, 0.0);
    }
    result.ok = true;
    return result;
}

}  // namespace Sketcher
