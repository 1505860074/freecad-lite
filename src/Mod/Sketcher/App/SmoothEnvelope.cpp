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
#include <memory>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <Geom_Circle.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Handle.hxx>
#include <TopAbs_State.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <Mod/Part/App/Geometry.h>
#include <Mod/Part/App/TopoShape.h>

#include "GeometryFacade.h"
#include "SketchObject.h"

namespace Sketcher
{

namespace
{

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;

const char* const kUnsupportedInputError =
    "Only lines, circles, and circular arcs are supported; other curve types are not "
    "accepted.";
const char* const kUnsupportedOutputError =
    "Internal error: generated geometry contains an unsupported curve type.";
const char* const kGeomOperationError =
    "Internal error: geometric operation failed while building the contour.";

// ---------------------------------------------------------------------------
// Small 2D helpers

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
inline double normalizeAngle(double a)
{
    double r = std::fmod(a, kTwoPi);
    if (r < 0.0) {
        r += kTwoPi;
    }
    return r;
}

using VPath = std::vector<V2>;
using VPaths = std::vector<VPath>;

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

// ---------------------------------------------------------------------------
// Exact primitive representation

struct Primitive
{
    enum class Kind
    {
        Line,
        Arc,
        Circle
    };

    Kind kind = Kind::Line;
    // Line endpoints (traversal reference direction p0 -> p1).
    V2 p0;
    V2 p1;
    // Circle / arc data. Circle parameter starts at angle 0, CCW.
    V2 center;
    double radius = 0.0;
    // Canonical CCW arc range [a0, a1], a1 > a0 and a1 - a0 < 2*pi.
    double a0 = 0.0;
    double a1 = 0.0;
};

inline V2 arcPoint(const V2& center, double radius, double angle)
{
    return {center.x + radius * std::cos(angle), center.y + radius * std::sin(angle)};
}

inline V2 arcPoint(const Primitive& prim, double angle)
{
    return arcPoint(prim.center, prim.radius, angle);
}

struct OrientedPrimitive
{
    Primitive prim;
    // For lines: true traverses p0 -> p1, false p1 -> p0.
    // For arcs: true traverses canonical CCW a0 -> a1, false CW a1 -> a0.
    bool forward = true;

    V2 start() const
    {
        if (prim.kind == Primitive::Kind::Line) {
            return forward ? prim.p0 : prim.p1;
        }
        return forward ? arcPoint(prim, prim.a0) : arcPoint(prim, prim.a1);
    }

    V2 end() const
    {
        if (prim.kind == Primitive::Kind::Line) {
            return forward ? prim.p1 : prim.p0;
        }
        return forward ? arcPoint(prim, prim.a1) : arcPoint(prim, prim.a0);
    }

    V2 startTangent() const
    {
        if (prim.kind == Primitive::Kind::Line) {
            V2 d = normalized(prim.p1 - prim.p0);
            return forward ? d : -d;
        }
        const double a = forward ? prim.a0 : prim.a1;
        const V2 t {-std::sin(a), std::cos(a)};
        return forward ? t : -t;
    }

    V2 endTangent() const
    {
        if (prim.kind == Primitive::Kind::Line) {
            return startTangent();
        }
        const double a = forward ? prim.a1 : prim.a0;
        const V2 t {-std::sin(a), std::cos(a)};
        return forward ? t : -t;
    }

    double length() const
    {
        if (prim.kind == Primitive::Kind::Line) {
            return dist(prim.p0, prim.p1);
        }
        if (prim.kind == Primitive::Kind::Arc) {
            return prim.radius * (prim.a1 - prim.a0);
        }
        return kTwoPi * prim.radius;
    }

    void reverse()
    {
        if (prim.kind != Primitive::Kind::Circle) {
            forward = !forward;
        }
    }
};

double pointDistanceToPrimitive(const V2& p, const Primitive& prim)
{
    if (prim.kind == Primitive::Kind::Line) {
        return pointSegmentDistance(p, prim.p0, prim.p1);
    }
    if (prim.kind == Primitive::Kind::Circle) {
        return std::abs(dist(p, prim.center) - prim.radius);
    }
    const double d = dist(p, prim.center);
    const double ang = std::atan2(p.y - prim.center.y, p.x - prim.center.x);
    const double delta = normalizeAngle(ang - prim.a0);
    const double span = prim.a1 - prim.a0;
    if (delta <= span + 1e-12) {
        return std::abs(d - prim.radius);
    }
    const V2 a = arcPoint(prim, prim.a0);
    const V2 b = arcPoint(prim, prim.a1);
    return std::min(dist(p, a), dist(p, b));
}

int arcSampleCount(double radius, double angleSpan, double tol)
{
    if (angleSpan <= 1e-12 || radius <= 1e-12) {
        return 2;
    }
    double ratio = 1.0 - tol / radius;
    ratio = std::clamp(ratio, -1.0, 1.0);
    double step = 2.0 * std::acos(ratio);
    if (!(step > 1e-3) || !std::isfinite(step)) {
        step = kPi / 36.0;
    }
    step = std::clamp(step, 1e-3, kPi / 18.0);
    const int count = static_cast<int>(std::ceil(angleSpan / step));
    return std::clamp(count, 2, 512);
}

VPath sampleOrientedPrimitive(const OrientedPrimitive& op, double tol)
{
    VPath out;
    if (op.prim.kind == Primitive::Kind::Line) {
        out.push_back(op.start());
        out.push_back(op.end());
        return out;
    }
    if (op.prim.kind == Primitive::Kind::Circle) {
        const int n = std::clamp(arcSampleCount(op.prim.radius, kTwoPi, tol), 48, 512);
        out.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const double a = kTwoPi * static_cast<double>(i) / static_cast<double>(n);
            out.push_back(arcPoint(op.prim, a));
        }
        return out;
    }
    const double span = op.prim.a1 - op.prim.a0;
    const int n = arcSampleCount(op.prim.radius, span, tol);
    out.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        const double a = op.forward ? op.prim.a0 + span * t : op.prim.a1 - span * t;
        out.push_back(arcPoint(op.prim, a));
    }
    return out;
}

VPath sampleOrientedPrimitives(
    const std::vector<OrientedPrimitive>& prims,
    double tol,
    double joinTol = 1e-8
)
{
    VPath out;
    for (const auto& op : prims) {
        VPath pts = sampleOrientedPrimitive(op, tol);
        for (const auto& p : pts) {
            if (out.empty() || !near(out.back(), p, joinTol)) {
                out.push_back(p);
            }
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// Exact OCCT helpers

gp_Pnt toPnt(const V2& p)
{
    return gp_Pnt(p.x, p.y, 0.0);
}

gp_Circ makeGpCircle(const V2& center, double radius)
{
    gp_Ax2 axis(gp_Pnt(center.x, center.y, 0.0), gp_Dir(0.0, 0.0, 1.0), gp_Dir(1.0, 0.0, 0.0));
    return gp_Circ(axis, radius);
}

bool makeLineEdge(const V2& a, const V2& b, TopoDS_Edge& out, std::string& error)
{
    try {
        if (dist(a, b) <= 1e-12) {
            error = "Generated contour is degenerate.";
            return false;
        }
        BRepBuilderAPI_MakeEdge mk(toPnt(a), toPnt(b));
        if (!mk.IsDone()) {
            error = kGeomOperationError;
            return false;
        }
        out = mk.Edge();
        return true;
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
}

bool makeArcEdge(
    const V2& center,
    double radius,
    double a0,
    double a1,
    bool reverse,
    TopoDS_Edge& out,
    std::string& error
)
{
    try {
        if (!(radius > 1e-12) || !(a1 > a0 + 1e-12)) {
            error = "Generated contour is degenerate.";
            return false;
        }
        BRepBuilderAPI_MakeEdge mk(makeGpCircle(center, radius), a0, a1);
        if (!mk.IsDone()) {
            error = kGeomOperationError;
            return false;
        }
        TopoDS_Edge edge = mk.Edge();
        if (reverse) {
            edge = TopoDS::Edge(edge.Reversed());
        }
        out = edge;
        return true;
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
}

bool makeCircleEdge(const V2& center, double radius, TopoDS_Edge& out, std::string& error)
{
    try {
        if (!(radius > 1e-12)) {
            error = "Generated contour is degenerate.";
            return false;
        }
        BRepBuilderAPI_MakeEdge mk(makeGpCircle(center, radius));
        if (!mk.IsDone()) {
            error = kGeomOperationError;
            return false;
        }
        out = mk.Edge();
        return true;
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
}

bool makeWireFromEdges(
    const std::vector<TopoDS_Edge>& edges,
    TopoDS_Wire& out,
    std::string& error
)
{
    try {
        if (edges.empty()) {
            error = "Generated contour is degenerate.";
            return false;
        }
        BRepBuilderAPI_MakeWire mk;
        for (const auto& e : edges) {
            mk.Add(e);
        }
        if (!mk.IsDone()) {
            error = "Generated contour is degenerate.";
            return false;
        }
        out = mk.Wire();
        return true;
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
}

bool makeFaceFromWire(const TopoDS_Wire& wire, TopoDS_Face& out, std::string& error)
{
    try {
        const gp_Pln plane(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
        BRepBuilderAPI_MakeFace mk(plane, wire, Standard_True);
        if (!mk.IsDone()) {
            error = "Generated contour is degenerate.";
            return false;
        }
        out = mk.Face();
        return true;
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
}

bool makeCircleFace(const V2& center, double radius, TopoDS_Face& out, std::string& error)
{
    TopoDS_Edge edge;
    if (!makeCircleEdge(center, radius, edge, error)) {
        return false;
    }
    TopoDS_Wire wire;
    if (!makeWireFromEdges({edge}, wire, error)) {
        return false;
    }
    return makeFaceFromWire(wire, out, error);
}

bool makePolygonFace(std::vector<V2> pts, TopoDS_Face& out, std::string& error)
{
    if (pts.size() > 1 && near(pts.front(), pts.back(), 1e-10)) {
        pts.pop_back();
    }
    VPath clean;
    clean.reserve(pts.size());
    for (const auto& p : pts) {
        if (clean.empty() || !near(clean.back(), p, 1e-10)) {
            clean.push_back(p);
        }
    }
    if (clean.size() > 1 && near(clean.front(), clean.back(), 1e-10)) {
        clean.pop_back();
    }
    if (clean.size() < 3) {
        error = "Generated contour is degenerate.";
        return false;
    }
    if (signedArea(clean) < 0.0) {
        std::reverse(clean.begin(), clean.end());
    }
    std::vector<TopoDS_Edge> edges;
    edges.reserve(clean.size());
    for (std::size_t i = 0; i < clean.size(); ++i) {
        TopoDS_Edge edge;
        if (!makeLineEdge(clean[i], clean[(i + 1) % clean.size()], edge, error)) {
            return false;
        }
        edges.push_back(edge);
    }
    TopoDS_Wire wire;
    if (!makeWireFromEdges(edges, wire, error)) {
        return false;
    }
    return makeFaceFromWire(wire, out, error);
}

// Builds a circular sector/annular sector between radii rIn and rOut over the
// canonical CCW angular interval [a0, a1].
bool makeAnnularSectorFace(
    const V2& center,
    double rIn,
    double rOut,
    double a0,
    double a1,
    TopoDS_Face& out,
    std::string& error
)
{
    if (!(rOut > 1e-12) || rIn < -1e-12 || a1 <= a0 + 1e-12) {
        error = "Generated contour is degenerate.";
        return false;
    }
    rIn = std::max(0.0, rIn);
    if (rIn > rOut - 1e-12) {
        error = "Generated contour is degenerate.";
        return false;
    }
    if (a1 - a0 >= kTwoPi - 1e-9) {
        if (rIn <= 1e-12) {
            return makeCircleFace(center, rOut, out, error);
        }
        error = kGeomOperationError;
        return false;
    }

    std::vector<TopoDS_Edge> edges;
    TopoDS_Edge outer;
    if (!makeArcEdge(center, rOut, a0, a1, false, outer, error)) {
        return false;
    }
    edges.push_back(outer);
    const V2 outerEnd = arcPoint(center, rOut, a1);
    const V2 outerStart = arcPoint(center, rOut, a0);
    if (rIn <= 1e-12) {
        TopoDS_Edge l1;
        TopoDS_Edge l2;
        if (!makeLineEdge(outerEnd, center, l1, error)
            || !makeLineEdge(center, outerStart, l2, error)) {
            return false;
        }
        edges.push_back(l1);
        edges.push_back(l2);
    }
    else {
        const V2 innerEnd = arcPoint(center, rIn, a1);
        const V2 innerStart = arcPoint(center, rIn, a0);
        TopoDS_Edge radialEnd;
        TopoDS_Edge inner;
        TopoDS_Edge radialStart;
        if (!makeLineEdge(outerEnd, innerEnd, radialEnd, error)
            || !makeArcEdge(center, rIn, a0, a1, true, inner, error)
            || !makeLineEdge(innerStart, outerStart, radialStart, error)) {
            return false;
        }
        edges.push_back(radialEnd);
        edges.push_back(inner);
        edges.push_back(radialStart);
    }
    TopoDS_Wire wire;
    if (!makeWireFromEdges(edges, wire, error)) {
        return false;
    }
    return makeFaceFromWire(wire, out, error);
}

// Builds one side of an oriented arc sweep. For an arc, the left side is
// inward when traversing CCW and outward when traversing CW.
bool appendArcSweepFaces(
    const Primitive& prim,
    bool forward,
    bool leftSide,
    double width,
    double diag,
    std::vector<TopoDS_Face>& out,
    std::string& error
)
{
    const double r = prim.radius;
    const double a0 = prim.a0;
    const double a1 = prim.a1;
    const bool inward = (leftSide == forward);
    auto addSector = [&](double rIn, double rOut, double s0, double s1) -> bool {
        if (s1 - s0 <= 1e-12 || rOut - rIn <= 1e-12) {
            return true;
        }
        const double span = s1 - s0;
        if (span > kTwoPi + 1e-9) {
            // Split unusually wide sweep sectors.
            const double mid0 = s0 + 0.5 * span;
            const double mid1 = s1 - 0.5 * span;
            TopoDS_Face f0;
            TopoDS_Face f1;
            if (!makeAnnularSectorFace(prim.center, rIn, rOut, s0, mid0, f0, error)
                || !makeAnnularSectorFace(prim.center, rIn, rOut, mid1, s1, f1, error)) {
                return false;
            }
            out.push_back(f0);
            out.push_back(f1);
            return true;
        }
        TopoDS_Face face;
        if (!makeAnnularSectorFace(prim.center, rIn, rOut, s0, s1, face, error)) {
            return false;
        }
        out.push_back(face);
        return true;
    };

    if (!inward) {
        return addSector(r, r + width, a0, a1);
    }

    const double low = r - width;
    if (low >= -1e-12) {
        return addSector(std::max(0.0, low), r, a0, a1);
    }
    // The inward offset crosses the centre. The sweep is the union of the
    // disk sector up to the arc and the opposite sector at the remaining
    // distance.
    if (!addSector(0.0, r, a0, a1)) {
        return false;
    }
    return addSector(0.0, -low, a0 + kPi, a1 + kPi);
}

bool appendLineSweepFace(
    const V2& a,
    const V2& b,
    bool leftSide,
    double width,
    std::vector<TopoDS_Face>& out,
    std::string& error
)
{
    if (dist(a, b) <= 1e-12 || width <= 1e-12) {
        return true;
    }
    const V2 dir = normalized(b - a);
    const V2 n = leftSide ? leftNormal(dir) : rightNormal(dir);
    const std::vector<V2> pts {a, b, b + n * width, a + n * width};
    TopoDS_Face face;
    if (!makePolygonFace(pts, face, error)) {
        return false;
    }
    out.push_back(face);
    return true;
}

// ---------------------------------------------------------------------------
// Contour extraction and exact face construction

struct ContourSegment
{
    bool isArc = false;
    bool fullCircle = false;
    bool forward = true;
    bool isGuide = false;

    // Line geometry uses start/end (and p0/p1 are kept in sync).
    V2 p0;
    V2 p1;
    // Arc geometry.
    V2 center;
    double radius = 0.0;
    double a0 = 0.0;
    double a1 = 0.0;

    // Exact traversal endpoints for this segment.
    V2 start;
    V2 end;

    double length() const
    {
        if (fullCircle) {
            return kTwoPi * radius;
        }
        if (isArc) {
            return radius * (a1 - a0);
        }
        return dist(start, end);
    }

    void reverse()
    {
        if (fullCircle) {
            return;
        }
        if (isArc) {
            forward = !forward;
        }
        else {
            std::swap(p0, p1);
        }
        std::swap(start, end);
    }
};

struct Contour
{
    std::vector<ContourSegment> segs;
    bool singleCircle = false;
};

struct EdgeGeom
{
    bool fullCircle = false;
    bool isArc = false;
    V2 p0;
    V2 p1;
    V2 center;
    double radius = 0.0;
    double a0 = 0.0;
    double a1 = 0.0;
};

bool canonicalArcFromPoints(
    const V2& center,
    const V2& p0,
    const V2& p1,
    const V2& pm,
    double& a0,
    double& a1
)
{
    const double ang0 = normalizeAngle(std::atan2(p0.y - center.y, p0.x - center.x));
    const double ang1 = normalizeAngle(std::atan2(p1.y - center.y, p1.x - center.x));
    const double angm = normalizeAngle(std::atan2(pm.y - center.y, pm.x - center.x));
    const double span = normalizeAngle(ang1 - ang0);
    const double midSpan = normalizeAngle(angm - ang0);
    if (span <= 1e-10) {
        return false;
    }
    if (midSpan <= span + 1e-8) {
        a0 = ang0;
        a1 = ang0 + span;
    }
    else {
        const double comp = kTwoPi - span;
        if (comp <= 1e-10) {
            return false;
        }
        a0 = ang1;
        a1 = ang1 + comp;
    }
    return a1 > a0 + 1e-10;
}

bool edgeToGeom(
    const TopoDS_Edge& edge,
    double diag,
    EdgeGeom& out,
    bool& keep,
    std::string& error
)
{
    keep = true;
    try {
        BRepAdaptor_Curve curve(edge);
        const GeomAbs_CurveType type = curve.GetType();
        const double u0 = curve.FirstParameter();
        const double u1 = curve.LastParameter();
        if (!std::isfinite(u0) || !std::isfinite(u1)) {
            error = "Generated contour is degenerate.";
            return false;
        }
        const double mergeTol = std::max(1e-5, diag * 1e-7);
        if (type == GeomAbs_Line) {
            const gp_Pnt pa = curve.Value(u0);
            const gp_Pnt pb = curve.Value(u1);
            const V2 a {pa.X(), pa.Y()};
            const V2 b {pb.X(), pb.Y()};
            if (dist(a, b) <= std::max(1e-9, diag * 1e-11)) {
                keep = false;
                return true;
            }
            out = EdgeGeom {};
            out.isArc = false;
            out.fullCircle = false;
            out.p0 = a;
            out.p1 = b;
            return true;
        }
        if (type == GeomAbs_Circle) {
            const gp_Circ circ = curve.Circle();
            const gp_Pnt c = circ.Location();
            const V2 center {c.X(), c.Y()};
            const double radius = circ.Radius();
            if (!std::isfinite(radius) || radius <= 1e-12) {
                error = "Generated contour is degenerate.";
                return false;
            }
            const gp_Pnt pa = curve.Value(u0);
            const gp_Pnt pb = curve.Value(u1);
            const gp_Pnt pm = curve.Value(0.5 * (u0 + u1));
            const V2 a {pa.X(), pa.Y()};
            const V2 b {pb.X(), pb.Y()};
            const V2 m {pm.X(), pm.Y()};
            const double paramSpan = std::abs(u1 - u0);
            const bool full = paramSpan >= kTwoPi - 1e-4
                || (dist(a, b) <= mergeTol && paramSpan > kPi);
            out = EdgeGeom {};
            out.isArc = true;
            out.center = center;
            out.radius = radius;
            if (full) {
                out.fullCircle = true;
                out.a0 = 0.0;
                out.a1 = kTwoPi;
                out.p0 = arcPoint(center, radius, 0.0);
                out.p1 = out.p0;
                return true;
            }
            double a0 = 0.0;
            double a1 = 0.0;
            if (!canonicalArcFromPoints(center, a, b, m, a0, a1)) {
                keep = false;
                return true;
            }
            if (radius * (a1 - a0) <= std::max(1e-9, diag * 1e-11)) {
                keep = false;
                return true;
            }
            out.fullCircle = false;
            out.a0 = a0;
            out.a1 = a1;
            out.p0 = arcPoint(center, radius, a0);
            out.p1 = arcPoint(center, radius, a1);
            return true;
        }
        error = kUnsupportedOutputError;
        return false;
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
}

bool extractContourFromWire(
    const TopoDS_Wire& wire,
    double diag,
    Contour& out,
    std::string& error
)
{
    out = Contour {};
    std::vector<EdgeGeom> geoms;
    try {
        for (TopExp_Explorer exp(wire, TopAbs_EDGE); exp.More(); exp.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(exp.Current());
            EdgeGeom geom;
            bool keep = true;
            if (!edgeToGeom(edge, diag, geom, keep, error)) {
                return false;
            }
            if (keep) {
                geoms.push_back(geom);
            }
        }
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
    if (geoms.empty()) {
        error = "Generated contour is degenerate.";
        return false;
    }
    if (geoms.size() == 1 && geoms[0].fullCircle) {
        out.singleCircle = true;
        ContourSegment seg;
        seg.isArc = true;
        seg.fullCircle = true;
        seg.forward = true;
        seg.center = geoms[0].center;
        seg.radius = geoms[0].radius;
        seg.a0 = 0.0;
        seg.a1 = kTwoPi;
        seg.p0 = geoms[0].p0;
        seg.p1 = geoms[0].p1;
        seg.start = geoms[0].p0;
        seg.end = geoms[0].p0;
        out.segs.push_back(seg);
        return true;
    }
    for (const auto& g : geoms) {
        if (g.fullCircle) {
            error = "Generated contour is degenerate.";
            return false;
        }
    }

    const double mergeTol = std::max(1e-5, diag * 1e-7);
    std::vector<V2> vertices;
    auto vertexId = [&](const V2& p) {
        for (std::size_t i = 0; i < vertices.size(); ++i) {
            if (dist(vertices[i], p) <= mergeTol) {
                return static_cast<int>(i);
            }
        }
        vertices.push_back(p);
        return static_cast<int>(vertices.size() - 1);
    };

    struct TempEdge
    {
        EdgeGeom geom;
        int a = -1;
        int b = -1;
    };
    std::vector<TempEdge> edges;
    edges.reserve(geoms.size());
    for (const auto& g : geoms) {
        const int a = vertexId(g.p0);
        const int b = vertexId(g.p1);
        if (a == b) {
            continue;
        }
        edges.push_back({g, a, b});
    }
    if (edges.empty()) {
        error = "Generated contour is degenerate.";
        return false;
    }
    const int nvert = static_cast<int>(vertices.size());
    std::vector<std::vector<int>> adjacency(static_cast<std::size_t>(nvert));
    for (std::size_t i = 0; i < edges.size(); ++i) {
        adjacency[static_cast<std::size_t>(edges[i].a)].push_back(static_cast<int>(i));
        adjacency[static_cast<std::size_t>(edges[i].b)].push_back(static_cast<int>(i));
    }
    for (const auto& adj : adjacency) {
        if (adj.size() != 2) {
            error = "Generated contour is degenerate.";
            return false;
        }
    }

    const std::size_t edgeCount = edges.size();
    std::vector<bool> used(edgeCount, false);
    std::vector<ContourSegment> segs;
    segs.reserve(edgeCount);
    int currentVertex = edges[0].a;
    int currentEdge = 0;
    const int startVertex = currentVertex;
    for (std::size_t step = 0; step < edgeCount; ++step) {
        if (used[static_cast<std::size_t>(currentEdge)]) {
            error = "Generated contour is degenerate.";
            return false;
        }
        used[static_cast<std::size_t>(currentEdge)] = true;
        const TempEdge& te = edges[static_cast<std::size_t>(currentEdge)];
        const bool forward = (currentVertex == te.a);
        const int nextVertex = forward ? te.b : te.a;

        ContourSegment seg;
        seg.isArc = te.geom.isArc;
        seg.fullCircle = false;
        seg.forward = true;
        if (seg.isArc) {
            seg.forward = forward;
            seg.center = te.geom.center;
            seg.radius = te.geom.radius;
            seg.a0 = te.geom.a0;
            seg.a1 = te.geom.a1;
            seg.p0 = te.geom.p0;
            seg.p1 = te.geom.p1;
            seg.start = forward ? seg.p0 : seg.p1;
            seg.end = forward ? seg.p1 : seg.p0;
        }
        else {
            const V2 a = vertices[static_cast<std::size_t>(currentVertex)];
            const V2 b = vertices[static_cast<std::size_t>(nextVertex)];
            seg.p0 = a;
            seg.p1 = b;
            seg.start = a;
            seg.end = b;
        }
        segs.push_back(seg);

        currentVertex = nextVertex;
        if (step + 1 == edgeCount) {
            if (currentVertex != startVertex) {
                error = "Generated contour is degenerate.";
                return false;
            }
            break;
        }
        int nextEdge = -1;
        for (int e : adjacency[static_cast<std::size_t>(currentVertex)]) {
            if (!used[static_cast<std::size_t>(e)]) {
                nextEdge = e;
                break;
            }
        }
        if (nextEdge < 0) {
            error = "Generated contour is degenerate.";
            return false;
        }
        currentEdge = nextEdge;
    }

    double area = 0.0;
    for (const auto& seg : segs) {
        if (seg.isArc) {
            const double delta = seg.forward ? (seg.a1 - seg.a0) : -(seg.a1 - seg.a0);
            area += 0.5
                * (seg.center.x * (seg.end.y - seg.start.y)
                   - seg.center.y * (seg.end.x - seg.start.x)
                   + seg.radius * seg.radius * delta);
        }
        else {
            area += 0.5 * cross(seg.start, seg.end);
        }
    }
    if (area < 0.0) {
        std::reverse(segs.begin(), segs.end());
        for (auto& seg : segs) {
            seg.reverse();
        }
        area = -area;
    }
    if (std::abs(area) <= 1e-12) {
        error = "Generated contour is degenerate.";
        return false;
    }
    out.segs = std::move(segs);
    return true;
}

bool buildFaceFromContour(const Contour& contour, TopoDS_Face& out, std::string& error)
{
    if (contour.segs.empty()) {
        error = "Generated contour is degenerate.";
        return false;
    }
    if (contour.singleCircle) {
        const auto& seg = contour.segs.front();
        return makeCircleFace(seg.center, seg.radius, out, error);
    }
    std::vector<TopoDS_Edge> edges;
    edges.reserve(contour.segs.size());
    for (const auto& seg : contour.segs) {
        TopoDS_Edge edge;
        if (seg.isArc) {
            if (!makeArcEdge(seg.center, seg.radius, seg.a0, seg.a1, !seg.forward, edge, error)) {
                return false;
            }
        }
        else {
            if (!makeLineEdge(seg.start, seg.end, edge, error)) {
                return false;
            }
        }
        edges.push_back(edge);
    }
    TopoDS_Wire wire;
    if (!makeWireFromEdges(edges, wire, error)) {
        return false;
    }
    return makeFaceFromWire(wire, out, error);
}

double distancePointToArcGeom(
    const V2& center,
    double radius,
    double a0,
    double a1,
    const V2& p
)
{
    const double d = dist(p, center);
    const double ang = std::atan2(p.y - center.y, p.x - center.x);
    const double delta = normalizeAngle(ang - a0);
    if (delta <= (a1 - a0) + 1e-12) {
        return std::abs(d - radius);
    }
    return std::min(dist(p, arcPoint(center, radius, a0)), dist(p, arcPoint(center, radius, a1)));
}

double distancePointToSegment(const ContourSegment& seg, const V2& p)
{
    if (seg.fullCircle) {
        return std::abs(dist(p, seg.center) - seg.radius);
    }
    if (seg.isArc) {
        return distancePointToArcGeom(seg.center, seg.radius, seg.a0, seg.a1, p);
    }
    return pointSegmentDistance(p, seg.start, seg.end);
}

struct Region
{
    std::vector<TopoDS_Face> faces;

    bool empty() const
    {
        return faces.empty();
    }
    int size() const
    {
        return static_cast<int>(faces.size());
    }
};

bool shapeToRegion(
    const TopoDS_Shape& shape,
    double diag,
    Region& out,
    std::string& error
)
{
    out.faces.clear();
    if (shape.IsNull()) {
        return true;
    }
    TopoDS_Shape refined = shape;
    try {
        refined = Part::TopoShape(shape).removeSplitter();
    }
    catch (...) {
        refined = shape;
    }
    if (refined.IsNull()) {
        refined = shape;
    }
    try {
        for (TopExp_Explorer exp(refined, TopAbs_FACE); exp.More(); exp.Next()) {
            const TopoDS_Face face = TopoDS::Face(exp.Current());
            GProp_GProps props;
            BRepGProp::SurfaceProperties(face, props);
            if (!(props.Mass() > 1e-10)) {
                continue;
            }
            const TopoDS_Wire outer = BRepTools::OuterWire(face);
            if (outer.IsNull()) {
                continue;
            }
            Contour contour;
            if (!extractContourFromWire(outer, diag, contour, error)) {
                return false;
            }
            TopoDS_Face clean;
            if (!buildFaceFromContour(contour, clean, error)) {
                return false;
            }
            out.faces.push_back(clean);
        }
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
    return true;
}

bool makeRegionFromFaces(
    const std::vector<TopoDS_Face>& faces,
    double diag,
    Region& out,
    std::string& error
)
{
    out.faces.clear();
    if (faces.empty()) {
        return true;
    }
    TopoDS_Shape shape;
    if (faces.size() == 1) {
        shape = faces.front();
    }
    else {
        try {
            std::vector<TopoDS_Shape> tools;
            tools.reserve(faces.size() - 1);
            for (std::size_t i = 1; i < faces.size(); ++i) {
                tools.push_back(faces[i]);
            }
            shape = Part::TopoShape(faces.front()).fuse(tools);
        }
        catch (...) {
            error = kGeomOperationError;
            return false;
        }
        if (shape.IsNull()) {
            error = kGeomOperationError;
            return false;
        }
    }
    return shapeToRegion(shape, diag, out, error);
}

bool fuseRegions(
    const Region& a,
    const Region& b,
    double diag,
    Region& out,
    std::string& error
)
{
    if (a.empty()) {
        out = b;
        return true;
    }
    if (b.empty()) {
        out = a;
        return true;
    }
    std::vector<TopoDS_Face> faces;
    faces.reserve(a.faces.size() + b.faces.size());
    faces.insert(faces.end(), a.faces.begin(), a.faces.end());
    faces.insert(faces.end(), b.faces.begin(), b.faces.end());
    return makeRegionFromFaces(faces, diag, out, error);
}

bool cutRegion(
    const Region& subject,
    const Region& tool,
    double diag,
    Region& out,
    std::string& error
)
{
    out.faces.clear();
    if (subject.empty() || tool.empty()) {
        out = subject;
        return true;
    }
    std::vector<TopoDS_Shape> tools;
    tools.reserve(tool.faces.size());
    for (const auto& face : tool.faces) {
        tools.push_back(face);
    }
    for (const auto& face : subject.faces) {
        TopoDS_Shape result;
        try {
            result = Part::TopoShape(face).cut(tools);
        }
        catch (...) {
            error = kGeomOperationError;
            return false;
        }
        if (result.IsNull()) {
            continue;
        }
        Region part;
        if (!shapeToRegion(result, diag, part, error)) {
            return false;
        }
        for (auto& f : part.faces) {
            out.faces.push_back(std::move(f));
        }
    }
    return true;
}

bool offsetRegion(
    const Region& input,
    double delta,
    double diag,
    Region& out,
    std::string& error
)
{
    out.faces.clear();
    if (input.empty()) {
        return true;
    }
    if (std::abs(delta) <= 1e-12) {
        out = input;
        return true;
    }
    std::vector<TopoDS_Face> faces;
    for (const auto& face : input.faces) {
        Part::TopoShape offsetShape;
        try {
            offsetShape = Part::TopoShape(face).makeElementOffset2D(
                delta,
                Part::JoinType::arc,
                Part::FillType::noFill,
                Part::OpenResult::noOpenResult,
                false
            );
        }
        catch (...) {
            error = kGeomOperationError;
            return false;
        }
        if (offsetShape.isNull()) {
            continue;
        }
        Region part;
        if (!shapeToRegion(offsetShape.getShape(), diag, part, error)) {
            return false;
        }
        for (auto& f : part.faces) {
            faces.push_back(std::move(f));
        }
    }
    if (faces.empty()) {
        return true;
    }
    return makeRegionFromFaces(faces, diag, out, error);
}

bool applyClosing(
    const Region& input,
    double radius,
    double diag,
    Region& out,
    std::string& error
)
{
    if (radius <= 1e-10) {
        out = input;
        return true;
    }
    Region expanded;
    if (!offsetRegion(input, radius, diag, expanded, error)) {
        return false;
    }
    if (expanded.empty()) {
        out.faces.clear();
        return true;
    }
    Region closed;
    if (!offsetRegion(expanded, -radius, diag, closed, error)) {
        return false;
    }
    out = std::move(closed);
    return true;
}

bool makeCapsuleFace(
    const V2& a,
    const V2& b,
    double radius,
    TopoDS_Face& out,
    std::string& error
)
{
    if (radius <= 1e-12) {
        error = "Generated contour is degenerate.";
        return false;
    }
    if (dist(a, b) <= 1e-12) {
        return makeCircleFace(a, radius, out, error);
    }
    const V2 dir = normalized(b - a);
    const V2 n = leftNormal(dir);
    const double alpha = std::atan2(n.y, n.x);
    const V2 p1 = a - n * radius;
    const V2 p2 = b - n * radius;
    const V2 p3 = b + n * radius;
    const V2 p4 = a + n * radius;
    std::vector<TopoDS_Edge> edges;
    TopoDS_Edge e1;
    TopoDS_Edge e2;
    TopoDS_Edge e3;
    TopoDS_Edge e4;
    if (!makeLineEdge(p1, p2, e1, error)
        || !makeArcEdge(b, radius, alpha + kPi, alpha + kTwoPi, false, e2, error)
        || !makeLineEdge(p3, p4, e3, error)
        || !makeArcEdge(a, radius, alpha, alpha + kPi, false, e4, error)) {
        return false;
    }
    edges.push_back(e1);
    edges.push_back(e2);
    edges.push_back(e3);
    edges.push_back(e4);
    TopoDS_Wire wire;
    if (!makeWireFromEdges(edges, wire, error)) {
        return false;
    }
    return makeFaceFromWire(wire, out, error);
}

// ---------------------------------------------------------------------------
// Sketch input parsing

struct CurveSample
{
    VPath pts;
    bool closed = false;
    V2 startTan {1.0, 0.0};
    V2 endTan {1.0, 0.0};
};

struct RawGeometry
{
    int id = -1;
    const Part::Geometry* geo = nullptr;
    bool construction = false;
    bool point = false;
    Primitive prim;
    CurveSample sample;
};

struct HoleLoop
{
    bool isCircle = false;
    V2 center;
    double radius = 0.0;
    std::vector<OrientedPrimitive> prims;
    VPath poly;
};

struct ObstacleCurve
{
    VPath pts;
    bool closed = false;
    Primitive prim;
};

struct GuideInput
{
    VPath pts;
    V2 startTan {1.0, 0.0};
    V2 endTan {1.0, 0.0};
    std::vector<int> geoIds;
    std::vector<OrientedPrimitive> prims;
};

struct PreparedSketch
{
    std::vector<HoleLoop> holes;
    std::vector<ObstacleCurve> obstacles;
    std::vector<GuideInput> guides;
    double diagonal = 1.0;
};

struct EndpointNode
{
    V2 position;
};

bool parseExactCurve(
    const Part::Geometry* geo,
    double sampleTol,
    double connTol,
    Primitive& prim,
    CurveSample& sample,
    std::string& error
)
{
    const auto* curve = dynamic_cast<const Part::GeomCurve*>(geo);
    if (!curve) {
        error = "Selected geometry is not a curve.";
        return false;
    }

    const bool isLine = geo->is<Part::GeomLineSegment>();
    const bool isCircle = geo->is<Part::GeomCircle>();
    const bool isArc = geo->is<Part::GeomArcOfCircle>();
    if (!isLine && !isCircle && !isArc) {
        error = kUnsupportedInputError;
        return false;
    }

    try {
        if (isLine) {
            const auto* line = static_cast<const Part::GeomLineSegment*>(geo);
            const Base::Vector3d a = line->getStartPoint();
            const Base::Vector3d b = line->getEndPoint();
            if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x)
                || !std::isfinite(b.y)) {
                error = "Sketch curve is degenerate.";
                return false;
            }
            const V2 pa {a.x, a.y};
            const V2 pb {b.x, b.y};
            if (dist(pa, pb) <= 1e-12) {
                error = "Sketch curve is degenerate.";
                return false;
            }
            prim = Primitive {};
            prim.kind = Primitive::Kind::Line;
            prim.p0 = pa;
            prim.p1 = pb;
            sample = CurveSample {};
            sample.pts = {pa, pb};
            sample.closed = false;
            sample.startTan = normalized(pb - pa);
            sample.endTan = sample.startTan;
            return true;
        }

        if (isCircle) {
            const auto* circle = static_cast<const Part::GeomCircle*>(geo);
            const Base::Vector3d c = circle->getCenter();
            const double radius = circle->getRadius();
            if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(radius)
                || radius <= 1e-12) {
                error = "Closed sketch curve is degenerate.";
                return false;
            }
            prim = Primitive {};
            prim.kind = Primitive::Kind::Circle;
            prim.center = {c.x, c.y};
            prim.radius = radius;
            sample = CurveSample {};
            sample.closed = true;
            OrientedPrimitive op;
            op.prim = prim;
            op.forward = true;
            sample.pts = sampleOrientedPrimitive(op, sampleTol);
            ensureCCW(sample.pts);
            if (sample.pts.size() < 3) {
                error = "Closed sketch curve is degenerate.";
                return false;
            }
            return true;
        }

        const auto* arc = static_cast<const Part::GeomArcOfCircle*>(geo);
        const Base::Vector3d c = arc->getCenter();
        const double radius = arc->getRadius();
        if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(radius)
            || radius <= 1e-12) {
            error = "Sketch curve is degenerate.";
            return false;
        }
        const double u0 = arc->getFirstParameter();
        const double u1 = arc->getLastParameter();
        if (!std::isfinite(u0) || !std::isfinite(u1) || std::abs(u1 - u0) <= 1e-15) {
            error = "Invalid sketch curve.";
            return false;
        }
        const Base::Vector3d p0 = arc->value(u0);
        const Base::Vector3d p1 = arc->value(u1);
        const Base::Vector3d pm = arc->value(0.5 * (u0 + u1));
        if (!std::isfinite(p0.x) || !std::isfinite(p0.y) || !std::isfinite(p1.x)
            || !std::isfinite(p1.y) || !std::isfinite(pm.x) || !std::isfinite(pm.y)) {
            error = "Sketch curve is degenerate.";
            return false;
        }
        const V2 center {c.x, c.y};
        const V2 a0p {p0.x, p0.y};
        const V2 a1p {p1.x, p1.y};
        const V2 amp {pm.x, pm.y};
        const double paramSpan = std::abs(u1 - u0);
        const bool closed = SketchObject::isClosedCurve(geo)
            || (dist(a0p, a1p) <= connTol && paramSpan > kPi);
        if (closed) {
            prim = Primitive {};
            prim.kind = Primitive::Kind::Circle;
            prim.center = center;
            prim.radius = radius;
            sample = CurveSample {};
            sample.closed = true;
            OrientedPrimitive op;
            op.prim = prim;
            op.forward = true;
            sample.pts = sampleOrientedPrimitive(op, sampleTol);
            ensureCCW(sample.pts);
            if (sample.pts.size() < 3) {
                error = "Closed sketch curve is degenerate.";
                return false;
            }
            return true;
        }
        double a0 = 0.0;
        double a1 = 0.0;
        if (!canonicalArcFromPoints(center, a0p, a1p, amp, a0, a1)) {
            error = "Sketch curve is degenerate.";
            return false;
        }
        if (radius * (a1 - a0) <= 1e-12) {
            error = "Sketch curve is degenerate.";
            return false;
        }
        prim = Primitive {};
        prim.kind = Primitive::Kind::Arc;
        prim.center = center;
        prim.radius = radius;
        prim.a0 = a0;
        prim.a1 = a1;
        sample = CurveSample {};
        sample.closed = false;
        OrientedPrimitive op;
        op.prim = prim;
        op.forward = true;
        sample.pts = sampleOrientedPrimitive(op, sampleTol);
        if (sample.pts.size() < 2) {
            error = "Sketch curve is degenerate.";
            return false;
        }
        sample.startTan = op.startTangent();
        sample.endTan = op.endTangent();
        return true;
    }
    catch (...) {
        error = "Sketch curve is degenerate.";
        return false;
    }
}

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
    (void)openIndices;
    (void)geos;
    std::set<int> visitedEdges;
    std::queue<int> q;
    q.push(startEdge);
    visitedEdges.insert(startEdge);
    while (!q.empty()) {
        const int e = q.front();
        q.pop();
        const int n0 = edgeNodes[static_cast<std::size_t>(e)].first;
        const int n1 = edgeNodes[static_cast<std::size_t>(e)].second;
        for (int node : {n0, n1}) {
            if (node < 0) {
                continue;
            }
            for (int ne : adjacency[static_cast<std::size_t>(node)]) {
                if (!visitedEdges.count(ne)) {
                    visitedEdges.insert(ne);
                    q.push(ne);
                }
            }
        }
    }
    componentEdges.assign(visitedEdges.begin(), visitedEdges.end());
    std::map<int, int> degree;
    for (int e : componentEdges) {
        const int n0 = edgeNodes[static_cast<std::size_t>(e)].first;
        const int n1 = edgeNodes[static_cast<std::size_t>(e)].second;
        if (n0 < 0 || n1 < 0 || n0 == n1) {
            return false;
        }
        degree[n0]++;
        degree[n1]++;
    }
    if (componentEdges.size() < 1 || componentEdges.size() != degree.size()) {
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

bool reconstructCycleOriented(
    const std::vector<int>& componentEdges,
    const std::vector<RawGeometry>& geos,
    const std::vector<std::pair<int, int>>& edgeNodes,
    const std::vector<std::vector<int>>& adjacency,
    std::vector<OrientedPrimitive>& prims
)
{
    prims.clear();
    if (componentEdges.empty()) {
        return false;
    }
    const int startEdge = componentEdges.front();
    const int startNode = edgeNodes[static_cast<std::size_t>(startEdge)].first;
    std::set<int> used;
    const std::set<int> allowed(componentEdges.begin(), componentEdges.end());
    std::vector<int> ordered;
    ordered.reserve(componentEdges.size());
    int currentNode = startNode;
    int currentEdge = startEdge;
    for (std::size_t step = 0; step < componentEdges.size(); ++step) {
        if (used.count(currentEdge)) {
            return false;
        }
        ordered.push_back(currentEdge);
        used.insert(currentEdge);
        const int n0 = edgeNodes[static_cast<std::size_t>(currentEdge)].first;
        const int n1 = edgeNodes[static_cast<std::size_t>(currentEdge)].second;
        currentNode = (currentNode == n0) ? n1 : n0;
        int nextEdge = -1;
        for (int e : adjacency[static_cast<std::size_t>(currentNode)]) {
            if (allowed.count(e) && !used.count(e)) {
                nextEdge = e;
                break;
            }
        }
        if (nextEdge < 0) {
            if (currentNode != startNode || used.size() != componentEdges.size()) {
                return false;
            }
            break;
        }
        currentEdge = nextEdge;
    }
    if (used.size() != componentEdges.size()) {
        return false;
    }
    int node = startNode;
    for (int e : ordered) {
        const RawGeometry& rg = geos[static_cast<std::size_t>(e)];
        const int n0 = edgeNodes[static_cast<std::size_t>(e)].first;
        const int n1 = edgeNodes[static_cast<std::size_t>(e)].second;
        bool forward = false;
        if (node == n0) {
            forward = true;
            node = n1;
        }
        else if (node == n1) {
            forward = false;
            node = n0;
        }
        else {
            return false;
        }
        OrientedPrimitive op;
        op.prim = rg.prim;
        op.forward = forward;
        prims.push_back(op);
    }
    return true;
}

bool buildGuideChain(
    const std::vector<int>& componentEdges,
    const std::vector<RawGeometry>& geos,
    const std::vector<std::pair<int, int>>& edgeNodes,
    const std::vector<std::vector<int>>& adjacency,
    double sampleTol,
    GuideInput& guide,
    std::string& error
)
{
    std::map<int, int> degree;
    for (int e : componentEdges) {
        degree[edgeNodes[static_cast<std::size_t>(e)].first]++;
        degree[edgeNodes[static_cast<std::size_t>(e)].second]++;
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
        for (int e : adjacency[static_cast<std::size_t>(currentNode)]) {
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
        const int n0 = edgeNodes[static_cast<std::size_t>(nextEdge)].first;
        const int n1 = edgeNodes[static_cast<std::size_t>(nextEdge)].second;
        currentNode = (currentNode == n0) ? n1 : n0;
    }

    guide = GuideInput {};
    int node = endpoints.front();
    for (int e : ordered) {
        const RawGeometry& rg = geos[static_cast<std::size_t>(e)];
        guide.geoIds.push_back(rg.id);
        const bool forward = (node == edgeNodes[static_cast<std::size_t>(e)].first);
        if (!forward && node != edgeNodes[static_cast<std::size_t>(e)].second) {
            error = "Selected guide chain is disconnected.";
            return false;
        }
        OrientedPrimitive op;
        op.prim = rg.prim;
        op.forward = forward;
        guide.prims.push_back(op);
        node = forward ? edgeNodes[static_cast<std::size_t>(e)].second
                       : edgeNodes[static_cast<std::size_t>(e)].first;
    }
    if (guide.prims.empty()) {
        error = "Selected guide chain is degenerate.";
        return false;
    }
    guide.pts = sampleOrientedPrimitives(guide.prims, sampleTol);
    if (guide.pts.size() < 2) {
        error = "Selected guide chain is degenerate.";
        return false;
    }
    guide.startTan = guide.prims.front().startTangent();
    guide.endTan = guide.prims.back().endTangent();
    return true;
}

bool prepareSketch(
    const SketchObject& sketch,
    const std::vector<int>& selectedGeoIds,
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
        if (!parseExactCurve(geo, sampleTol, connTol, geos[i].prim, geos[i].sample, error)) {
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
            adjacency[static_cast<std::size_t>(n0)].push_back(static_cast<int>(i));
            adjacency[static_cast<std::size_t>(n1)].push_back(static_cast<int>(i));
        }
    }

    bool anyUsableSelection = false;
    for (int id : selected) {
        if (!construction[static_cast<std::size_t>(id)]
            && !isPoint[static_cast<std::size_t>(id)]) {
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
    for (int id : selected) {
        if (!construction[static_cast<std::size_t>(id)]
            && !isPoint[static_cast<std::size_t>(id)]
            && geos[static_cast<std::size_t>(id)].sample.closed) {
            holeIds.insert(id);
        }
    }
    for (int id : selected) {
        if (construction[static_cast<std::size_t>(id)]
            || isPoint[static_cast<std::size_t>(id)]
            || geos[static_cast<std::size_t>(id)].sample.closed) {
            continue;
        }
        std::vector<int> compEdges;
        if (isSimpleCycleComponent(id, openIndices, geos, edgeNodes, adjacency, compEdges)) {
            for (int e : compEdges) {
                holeIds.insert(e);
            }
        }
    }
    {
        std::set<int> selectedOpen;
        for (int id : selected) {
            if (!construction[static_cast<std::size_t>(id)]
                && !isPoint[static_cast<std::size_t>(id)]
                && !geos[static_cast<std::size_t>(id)].sample.closed && !holeIds.count(id)) {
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
                for (int node : {
                         edgeNodes[static_cast<std::size_t>(e)].first,
                         edgeNodes[static_cast<std::size_t>(e)].second
                     }) {
                    if (node < 0) {
                        continue;
                    }
                    for (int ne : adjacency[static_cast<std::size_t>(node)]) {
                        if (selectedOpen.count(ne) && !visited.count(ne)) {
                            visited.insert(ne);
                            q.push(ne);
                        }
                    }
                }
            }
            std::map<int, int> deg;
            for (int e : comp) {
                deg[edgeNodes[static_cast<std::size_t>(e)].first]++;
                deg[edgeNodes[static_cast<std::size_t>(e)].second]++;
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

    for (int id : holeIds) {
        const RawGeometry& rg = geos[static_cast<std::size_t>(id)];
        if (rg.sample.closed) {
            HoleLoop loop;
            if (rg.prim.kind == Primitive::Kind::Circle) {
                loop.isCircle = true;
                loop.center = rg.prim.center;
                loop.radius = rg.prim.radius;
            }
            else {
                error = "A selected hole loop is degenerate.";
                return false;
            }
            loop.poly = sanitizePath(rg.sample.pts, true);
            ensureCCW(loop.poly);
            if (loop.poly.size() < 3) {
                error = "A selected hole loop is degenerate.";
                return false;
            }
            prepared.holes.push_back(std::move(loop));
        }
    }
    {
        std::set<int> visitedOpenHole;
        for (int id : holeIds) {
            if (geos[static_cast<std::size_t>(id)].sample.closed || visitedOpenHole.count(id)) {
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
                for (int node : {
                         edgeNodes[static_cast<std::size_t>(e)].first,
                         edgeNodes[static_cast<std::size_t>(e)].second
                     }) {
                    if (node < 0) {
                        continue;
                    }
                    for (int ne : adjacency[static_cast<std::size_t>(node)]) {
                        if (holeIds.count(ne)
                            && !geos[static_cast<std::size_t>(ne)].sample.closed
                            && !visitedOpenHole.count(ne)) {
                            visitedOpenHole.insert(ne);
                            q.push(ne);
                        }
                    }
                }
            }
            std::map<int, int> deg;
            for (int e : comp) {
                deg[edgeNodes[static_cast<std::size_t>(e)].first]++;
                deg[edgeNodes[static_cast<std::size_t>(e)].second]++;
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
            std::vector<OrientedPrimitive> prims;
            if (!reconstructCycleOriented(comp, geos, edgeNodes, adjacency, prims)
                || prims.empty()) {
                error = "A selected hole loop is degenerate.";
                return false;
            }
            double loopArea = 0.0;
            for (const auto& op : prims) {
                const V2 s = op.start();
                const V2 e = op.end();
                if (op.prim.kind == Primitive::Kind::Line) {
                    loopArea += 0.5 * cross(s, e);
                }
                else {
                    const double span = op.prim.a1 - op.prim.a0;
                    const double delta = op.forward ? span : -span;
                    loopArea += 0.5
                        * (op.prim.center.x * (e.y - s.y) - op.prim.center.y * (e.x - s.x)
                           + op.prim.radius * op.prim.radius * delta);
                }
            }
            if (std::abs(loopArea) <= 1e-12) {
                error = "A selected hole loop is degenerate.";
                return false;
            }
            if (loopArea < 0.0) {
                std::reverse(prims.begin(), prims.end());
                for (auto& op : prims) {
                    op.reverse();
                }
            }
            HoleLoop loop;
            loop.isCircle = false;
            loop.prims = std::move(prims);
            loop.poly = sampleOrientedPrimitives(loop.prims, sampleTol);
            loop.poly = sanitizePath(std::move(loop.poly), true);
            ensureCCW(loop.poly);
            if (loop.poly.size() < 3) {
                error = "A selected hole loop is degenerate.";
                return false;
            }
            prepared.holes.push_back(std::move(loop));
        }
    }
    if (prepared.holes.empty()) {
        error = "Select at least one closed hole loop (or one segment of a closed loop).";
        return false;
    }

    {
        std::set<int> selectedOpen;
        for (int id : selected) {
            if (!construction[static_cast<std::size_t>(id)]
                && !isPoint[static_cast<std::size_t>(id)]
                && !geos[static_cast<std::size_t>(id)].sample.closed && !holeIds.count(id)) {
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
                for (int node : {
                         edgeNodes[static_cast<std::size_t>(e)].first,
                         edgeNodes[static_cast<std::size_t>(e)].second
                     }) {
                    if (node < 0) {
                        continue;
                    }
                    for (int ne : adjacency[static_cast<std::size_t>(node)]) {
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
                    sampleTol,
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
        prepared.obstacles.push_back({std::move(poly), rg.sample.closed, rg.prim});
    }
    return true;
}

// ---------------------------------------------------------------------------
// Exact input shapes, guide processing, and path finding

bool makeEdgeForOrientedPrimitive(
    const OrientedPrimitive& op,
    TopoDS_Edge& edge,
    std::string& error
)
{
    if (op.prim.kind == Primitive::Kind::Line) {
        return makeLineEdge(op.start(), op.end(), edge, error);
    }
    if (op.prim.kind == Primitive::Kind::Arc) {
        return makeArcEdge(
            op.prim.center,
            op.prim.radius,
            op.prim.a0,
            op.prim.a1,
            !op.forward,
            edge,
            error
        );
    }
    return makeCircleEdge(op.prim.center, op.prim.radius, edge, error);
}

bool makeHoleLoopFace(const HoleLoop& hole, TopoDS_Face& face, std::string& error)
{
    if (hole.isCircle) {
        return makeCircleFace(hole.center, hole.radius, face, error);
    }
    std::vector<TopoDS_Edge> edges;
    edges.reserve(hole.prims.size());
    for (const auto& op : hole.prims) {
        TopoDS_Edge edge;
        if (!makeEdgeForOrientedPrimitive(op, edge, error)) {
            return false;
        }
        edges.push_back(edge);
    }
    TopoDS_Wire wire;
    if (!makeWireFromEdges(edges, wire, error)) {
        return false;
    }
    return makeFaceFromWire(wire, face, error);
}

bool makeHoleLoopShape(const HoleLoop& hole, TopoDS_Shape& shape, std::string& error)
{
    if (hole.isCircle) {
        TopoDS_Edge edge;
        if (!makeCircleEdge(hole.center, hole.radius, edge, error)) {
            return false;
        }
        shape = edge;
        return true;
    }
    std::vector<TopoDS_Edge> edges;
    edges.reserve(hole.prims.size());
    for (const auto& op : hole.prims) {
        TopoDS_Edge edge;
        if (!makeEdgeForOrientedPrimitive(op, edge, error)) {
            return false;
        }
        edges.push_back(edge);
    }
    TopoDS_Wire wire;
    if (!makeWireFromEdges(edges, wire, error)) {
        return false;
    }
    shape = wire;
    return true;
}

bool makeObstacleShape(const ObstacleCurve& obs, TopoDS_Shape& shape, std::string& error)
{
    TopoDS_Edge edge;
    if (obs.prim.kind == Primitive::Kind::Line) {
        if (!makeLineEdge(obs.prim.p0, obs.prim.p1, edge, error)) {
            return false;
        }
    }
    else if (obs.prim.kind == Primitive::Kind::Arc) {
        if (!makeArcEdge(
                obs.prim.center,
                obs.prim.radius,
                obs.prim.a0,
                obs.prim.a1,
                false,
                edge,
                error
            )) {
            return false;
        }
    }
    else {
        if (!makeCircleEdge(obs.prim.center, obs.prim.radius, edge, error)) {
            return false;
        }
    }
    shape = edge;
    return true;
}

VPaths holePolygons(const std::vector<HoleLoop>& holes)
{
    VPaths out;
    out.reserve(holes.size());
    for (const auto& hole : holes) {
        out.push_back(hole.poly);
    }
    return out;
}

bool polylineSelfIntersects(const VPath& pts, bool closed)
{
    if (pts.size() < 3) {
        return false;
    }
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

bool minimumObstacleHoleDistanceExact(
    const std::vector<HoleLoop>& holes,
    const std::vector<ObstacleCurve>& obstacles,
    double& minDistance,
    std::string& error
)
{
    minDistance = std::numeric_limits<double>::infinity();
    if (holes.empty() || obstacles.empty()) {
        return true;
    }
    std::vector<TopoDS_Shape> holeShapes;
    holeShapes.reserve(holes.size());
    for (const auto& hole : holes) {
        TopoDS_Shape shape;
        if (!makeHoleLoopShape(hole, shape, error)) {
            return false;
        }
        holeShapes.push_back(shape);
    }
    for (const auto& obs : obstacles) {
        TopoDS_Shape obsShape;
        if (!makeObstacleShape(obs, obsShape, error)) {
            return false;
        }
        for (const auto& holeShape : holeShapes) {
            try {
                BRepExtrema_DistShapeShape dist(holeShape, obsShape);
                dist.Perform();
                if (dist.IsDone() && dist.NbSolution() > 0) {
                    minDistance = std::min(minDistance, dist.Value());
                }
            }
            catch (...) {
                error = kGeomOperationError;
                return false;
            }
        }
    }
    return true;
}

struct GuideWork
{
    VPath pts;
    V2 startTan {1.0, 0.0};
    V2 endTan {1.0, 0.0};
    std::vector<OrientedPrimitive> prims;
    double length = 0.0;
    Region stripRegion;
    Region cutRegion;
};

double leftSideScoreWork(const GuideWork& g, const VPaths& holes)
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

void reverseGuideWork(GuideWork& g, double sampleTol)
{
    std::reverse(g.prims.begin(), g.prims.end());
    for (auto& op : g.prims) {
        op.reverse();
    }
    g.pts = sampleOrientedPrimitives(g.prims, sampleTol);
    if (!g.prims.empty()) {
        g.startTan = g.prims.front().startTangent();
        g.endTan = g.prims.back().endTangent();
    }
}

bool buildGuideDerivedGeometry(
    GuideWork& g,
    double hf,
    double cutWidth,
    double diag,
    double sampleTol,
    std::string& error
)
{
    g.pts = sampleOrientedPrimitives(g.prims, sampleTol);
    g.length = 0.0;
    for (const auto& op : g.prims) {
        g.length += op.length();
    }
    g.startTan = g.prims.front().startTangent();
    g.endTan = g.prims.back().endTangent();

    std::vector<TopoDS_Face> stripFaces;
    std::vector<TopoDS_Face> cutFaces;
    for (const auto& op : g.prims) {
        if (op.prim.kind == Primitive::Kind::Line) {
            if (!appendLineSweepFace(
                    op.start(),
                    op.end(),
                    true,
                    hf,
                    stripFaces,
                    error
                )) {
                return false;
            }
            if (!appendLineSweepFace(
                    op.start(),
                    op.end(),
                    false,
                    cutWidth,
                    cutFaces,
                    error
                )) {
                return false;
            }
        }
        else {
            if (!appendArcSweepFaces(
                    op.prim,
                    op.forward,
                    true,
                    hf,
                    diag,
                    stripFaces,
                    error
                )) {
                return false;
            }
            if (!appendArcSweepFaces(
                    op.prim,
                    op.forward,
                    false,
                    cutWidth,
                    diag,
                    cutFaces,
                    error
                )) {
                return false;
            }
        }
    }

    for (std::size_t i = 0; i + 1 < g.prims.size(); ++i) {
        const V2 tIn = g.prims[i].endTangent();
        const V2 tOut = g.prims[i + 1].startTangent();
        const double delta =
            std::atan2(cross(tIn, tOut), dot(tIn, tOut));
        if (std::abs(delta) <= 1e-10) {
            continue;
        }
        const V2 vertex = g.prims[i].end();
        const V2 nLeft = leftNormal(tIn);
        const double angLeft = std::atan2(nLeft.y, nLeft.x);
        TopoDS_Face stripSector;
        if (!makeAnnularSectorFace(
                vertex,
                0.0,
                hf,
                angLeft + std::min(0.0, delta),
                angLeft + std::max(0.0, delta),
                stripSector,
                error
            )) {
            return false;
        }
        stripFaces.push_back(stripSector);

        const V2 nRight = rightNormal(tIn);
        const double angRight = std::atan2(nRight.y, nRight.x);
        TopoDS_Face cutSector;
        if (!makeAnnularSectorFace(
                vertex,
                0.0,
                cutWidth,
                angRight + std::min(0.0, delta),
                angRight + std::max(0.0, delta),
                cutSector,
                error
            )) {
            return false;
        }
        cutFaces.push_back(cutSector);
    }

    // Round, tangent-continuous caps at both guide endpoints on the interior side.
    {
        const V2 p = g.prims.front().start();
        const V2 t = g.prims.front().startTangent();
        const V2 n = leftNormal(t);
        const V2 c = p + n * hf;
        const double ang = std::atan2(-t.y, -t.x);
        TopoDS_Face cap;
        if (!makeAnnularSectorFace(c, 0.0, hf, ang, ang + 0.5 * kPi, cap, error)) {
            return false;
        }
        stripFaces.push_back(cap);
    }
    {
        const V2 q = g.prims.back().end();
        const V2 t = g.prims.back().endTangent();
        const V2 n = leftNormal(t);
        const V2 c = q + n * hf;
        const V2 toQ = -n;
        const double ang = std::atan2(toQ.y, toQ.x);
        TopoDS_Face cap;
        if (!makeAnnularSectorFace(c, 0.0, hf, ang, ang + 0.5 * kPi, cap, error)) {
            return false;
        }
        stripFaces.push_back(cap);
    }

    // Extend the one-sided exterior cut tangentially past chain endpoints. This
    // keeps the guide endpoint curvature smooth and tangent to the guide.
    {
        const V2 p = g.prims.front().start();
        const V2 t = g.prims.front().startTangent();
        if (!appendLineSweepFace(
                p - t * cutWidth,
                p,
                false,
                cutWidth,
                cutFaces,
                error
            )) {
            return false;
        }
        const V2 q = g.prims.back().end();
        const V2 tn = g.prims.back().endTangent();
        if (!appendLineSweepFace(
                q,
                q + tn * cutWidth,
                false,
                cutWidth,
                cutFaces,
                error
            )) {
            return false;
        }
    }

    if (!makeRegionFromFaces(stripFaces, diag, g.stripRegion, error)) {
        return false;
    }
    if (g.stripRegion.empty()) {
        error = "Failed to construct geometry around a guide edge.";
        return false;
    }
    if (!makeRegionFromFaces(cutFaces, diag, g.cutRegion, error)) {
        return false;
    }
    if (g.cutRegion.empty()) {
        error = "Failed to construct geometry around a guide edge.";
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Visibility path planning around forbidden curves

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

void addPointsOnCircle(VPath& out, const V2& center, double radius, int count)
{
    if (radius <= 1e-12 || count <= 0) {
        return;
    }
    out.reserve(out.size() + static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        const double a = kTwoPi * static_cast<double>(i) / static_cast<double>(count);
        out.push_back(arcPoint(center, radius, a));
    }
}

VPath collectForbiddenVertices(const std::vector<ForbiddenCurve>& forbidden)
{
    VPath vertices;
    for (const auto& fc : forbidden) {
        if (fc.pts.empty() || fc.clearance <= 1e-12) {
            continue;
        }
        const VPath pts = sanitizePath(fc.pts, fc.closed);
        if (pts.empty()) {
            continue;
        }
        const double r = fc.clearance * 1.15 + 1e-3;
        if (pts.size() == 1) {
            addPointsOnCircle(vertices, pts.front(), r, 12);
            continue;
        }
        if (!fc.closed) {
            addPointsOnCircle(vertices, pts.front(), r, 12);
            addPointsOnCircle(vertices, pts.back(), r, 12);
        }
        const std::size_t n = pts.size();
        const std::size_t stride = std::max<std::size_t>(1, n / 64);
        for (std::size_t i = 0; i < n; i += stride) {
            const V2 prev =
                fc.closed ? pts[(i + n - 1) % n] : pts[(i == 0) ? 0 : i - 1];
            const V2 next =
                fc.closed ? pts[(i + 1) % n] : pts[(i + 1 < n) ? i + 1 : n - 1];
            V2 tangent = next - prev;
            if (length2(tangent) <= 1e-20) {
                tangent = (i + 1 < n) ? (pts[i + 1] - pts[i]) : (pts[i] - pts[i - 1]);
            }
            const V2 nrm = leftNormal(normalized(tangent));
            vertices.push_back(pts[i] + nrm * r);
            vertices.push_back(pts[i] - nrm * r);
        }
        if (!fc.closed) {
            for (std::size_t i = 1; i + 1 < n; ++i) {
                const V2 d0 = normalized(pts[i] - pts[i - 1]);
                const V2 d1 = normalized(pts[i + 1] - pts[i]);
                const double turn = std::abs(std::atan2(cross(d0, d1), dot(d0, d1)));
                if (turn > 0.2) {
                    addPointsOnCircle(vertices, pts[i], r, 8);
                }
            }
        }
    }
    return vertices;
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
        distv[static_cast<std::size_t>(s)] = 0.0;
        prev[static_cast<std::size_t>(s)] = -2;
        pq.emplace(0.0, s);
    }
    std::vector<bool> done(n, false);
    while (!pq.empty()) {
        auto [du, u] = pq.top();
        pq.pop();
        if (done[static_cast<std::size_t>(u)]) {
            continue;
        }
        done[static_cast<std::size_t>(u)] = true;
        if (targets.count(u)) {
            result.found = true;
            result.cost = du;
            VPath rev;
            int cur = u;
            while (cur >= 0) {
                rev.push_back(nodes[static_cast<std::size_t>(cur)]);
                cur = prev[static_cast<std::size_t>(cur)];
            }
            std::reverse(rev.begin(), rev.end());
            result.path = std::move(rev);
            return result;
        }
        for (std::size_t v = 0; v < n; ++v) {
            if (done[v] || v == static_cast<std::size_t>(u)) {
                continue;
            }
            const double nd = du + dist(nodes[static_cast<std::size_t>(u)], nodes[v]);
            if (nd >= distv[v]) {
                continue;
            }
            if (!segmentClearOfForbidden(
                    nodes[static_cast<std::size_t>(u)],
                    nodes[v],
                    forbidden,
                    eps
                )) {
                continue;
            }
            distv[v] = nd;
            prev[v] = u;
            pq.emplace(nd, static_cast<int>(v));
        }
    }
    return result;
}

bool sampleContourEvenly(const Contour& contour, int count, VPath& out, std::string& error)
{
    out.clear();
    if (count <= 0) {
        error = "Generated contour is degenerate.";
        return false;
    }
    if (contour.singleCircle) {
        const auto& seg = contour.segs.front();
        out.reserve(static_cast<std::size_t>(count));
        for (int i = 0; i < count; ++i) {
            const double a = kTwoPi * static_cast<double>(i) / static_cast<double>(count);
            out.push_back(arcPoint(seg.center, seg.radius, a));
        }
        return true;
    }
    double total = 0.0;
    std::vector<double> lengths;
    lengths.reserve(contour.segs.size());
    for (const auto& seg : contour.segs) {
        const double l = seg.length();
        lengths.push_back(l);
        total += l;
    }
    if (total <= 1e-12) {
        error = "Generated contour is degenerate.";
        return false;
    }
    out.reserve(static_cast<std::size_t>(count));
    for (int k = 0; k < count; ++k) {
        const double target = total * static_cast<double>(k) / static_cast<double>(count);
        double accum = 0.0;
        std::size_t idx = 0;
        for (; idx + 1 < contour.segs.size(); ++idx) {
            if (target <= accum + lengths[idx] + 1e-12) {
                break;
            }
            accum += lengths[idx];
        }
        const ContourSegment& seg = contour.segs[idx];
        const double segLen = std::max(lengths[idx], 1e-15);
        const double t = std::clamp((target - accum) / segLen, 0.0, 1.0);
        if (seg.isArc) {
            const double span = seg.a1 - seg.a0;
            const double a = seg.forward ? seg.a0 + span * t : seg.a1 - span * t;
            out.push_back(arcPoint(seg.center, seg.radius, a));
        }
        else {
            out.push_back(seg.start + (seg.end - seg.start) * t);
        }
    }
    return true;
}

bool sampleFaceBoundary(
    const TopoDS_Face& face,
    int count,
    double diag,
    VPath& out,
    std::string& error
)
{
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    if (outer.IsNull()) {
        error = "Internal error: empty envelope region.";
        return false;
    }
    Contour contour;
    if (!extractContourFromWire(outer, diag, contour, error)) {
        return false;
    }
    return sampleContourEvenly(contour, count, out, error);
}

bool findPathBetweenComponents(
    const TopoDS_Face& aFace,
    const TopoDS_Face& bFace,
    double diag,
    const std::vector<ForbiddenCurve>& forbidden,
    const VPath& forbiddenVertices,
    double eps,
    VPath& outPath,
    std::string& error
)
{
    VPath samplesA;
    VPath samplesB;
    if (!sampleFaceBoundary(aFace, 36, diag, samplesA, error)
        || !sampleFaceBoundary(bFace, 36, diag, samplesB, error)) {
        return false;
    }
    if (samplesA.empty() || samplesB.empty()) {
        return false;
    }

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
            pairs.push_back(
                {dist(samplesA[ia], samplesB[ib]), static_cast<int>(ia), static_cast<int>(ib)}
            );
        }
    }
    const std::size_t directLimit = std::min<std::size_t>(pairs.size(), 24);
    if (directLimit > 0) {
        std::partial_sort(
            pairs.begin(),
            pairs.begin() + static_cast<std::ptrdiff_t>(directLimit),
            pairs.end(),
            [](const Pair& p, const Pair& q) {
                return p.d < q.d;
            }
        );
    }
    for (std::size_t k = 0; k < directLimit; ++k) {
        const V2& a = samplesA[static_cast<std::size_t>(pairs[k].ia)];
        const V2& b = samplesB[static_cast<std::size_t>(pairs[k].ib)];
        if (segmentClearOfForbidden(a, b, forbidden, eps)) {
            outPath = {a, b};
            return true;
        }
    }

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
    DijkstraResult res = visibilityShortestPath(nodes, sources, targets, forbidden, eps);
    if (!res.found) {
        return false;
    }
    outPath = std::move(res.path);
    return true;
}

bool connectComponents(
    Region& region,
    const std::vector<ForbiddenCurve>& forbidden,
    double corridorHalfWidth,
    double diag,
    std::string& error
)
{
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
    const VPath forbiddenVertices = collectForbiddenVertices(forbidden);
    const double eps = 1e-5;
    int guard = 0;
    while (region.size() > 1) {
        if (++guard > 256) {
            error = "Could not connect all holes into a single contour.";
            return false;
        }
        double bestLen = std::numeric_limits<double>::infinity();
        VPath bestPath;
        for (int i = 0; i < region.size(); ++i) {
            for (int j = i + 1; j < region.size(); ++j) {
                VPath candidate;
                std::string pathError;
                const bool found = findPathBetweenComponents(
                    region.faces[static_cast<std::size_t>(i)],
                    region.faces[static_cast<std::size_t>(j)],
                    diag,
                    forbidden,
                    forbiddenVertices,
                    eps,
                    candidate,
                    pathError
                );
                if (!pathError.empty()) {
                    error = pathError;
                    return false;
                }
                if (!found || candidate.size() < 2) {
                    continue;
                }
                double len = 0.0;
                for (std::size_t k = 0; k + 1 < candidate.size(); ++k) {
                    len += dist(candidate[k], candidate[k + 1]);
                }
                if (len < bestLen) {
                    bestLen = len;
                    bestPath = std::move(candidate);
                }
            }
        }
        if (bestPath.size() < 2) {
            error = "Obstacles prevent connecting all selected holes into one contour.";
            return false;
        }
        std::vector<TopoDS_Face> capsules;
        for (std::size_t k = 0; k + 1 < bestPath.size(); ++k) {
            if (dist(bestPath[k], bestPath[k + 1]) <= 1e-12) {
                continue;
            }
            TopoDS_Face cap;
            if (!makeCapsuleFace(
                    bestPath[k],
                    bestPath[k + 1],
                    corridorHalfWidth,
                    cap,
                    error
                )) {
                return false;
            }
            capsules.push_back(cap);
        }
        if (capsules.empty()) {
            error = "Failed to construct a bridge between holes.";
            return false;
        }
        Region corridor;
        if (!makeRegionFromFaces(capsules, diag, corridor, error) || corridor.empty()) {
            if (error.empty()) {
                error = "Failed to construct a bridge between holes.";
            }
            return false;
        }
        Region merged;
        if (!fuseRegions(region, corridor, diag, merged, error)) {
            if (error.empty()) {
                error = "Failed to construct a bridge between holes.";
            }
            return false;
        }
        region = std::move(merged);
        if (region.size() > 1 && bestLen <= 1e-9) {
            error = "Obstacles prevent connecting all selected holes into one contour.";
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Validation and guide sampling helpers

PointLoc classifyPointInFace(const TopoDS_Face& face, const V2& p, double tol)
{
    try {
        BRepClass_FaceClassifier classifier;
        classifier.Perform(face, toPnt(p), tol);
        switch (classifier.State()) {
            case TopAbs_IN:
                return PointLoc::Inside;
            case TopAbs_ON:
                return PointLoc::On;
            default:
                return PointLoc::Outside;
        }
    }
    catch (...) {
        return PointLoc::Outside;
    }
}

double pointDistanceToHoleLoop(const V2& p, const HoleLoop& hole)
{
    if (hole.isCircle) {
        return std::abs(dist(p, hole.center) - hole.radius);
    }
    double best = std::numeric_limits<double>::infinity();
    for (const auto& op : hole.prims) {
        best = std::min(best, pointDistanceToPrimitive(p, op.prim));
    }
    return best;
}

double pointDistanceToContour(const Contour& contour, const V2& p)
{
    double best = std::numeric_limits<double>::infinity();
    for (const auto& seg : contour.segs) {
        best = std::min(best, distancePointToSegment(seg, p));
    }
    return best;
}

double pointDistanceToGuideSegments(const Contour& contour, const V2& p, bool guideOnly)
{
    double best = std::numeric_limits<double>::infinity();
    for (const auto& seg : contour.segs) {
        if (guideOnly && !seg.isGuide) {
            continue;
        }
        best = std::min(best, distancePointToSegment(seg, p));
    }
    return best;
}

VPath sampleGuidePrimitive(const OrientedPrimitive& op, double step)
{
    VPath out;
    const double len = op.length();
    const int n = std::clamp(
        static_cast<int>(std::ceil(len / std::max(step, 1e-4))),
        2,
        160
    );
    out.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        if (op.prim.kind == Primitive::Kind::Line) {
            out.push_back(op.start() + (op.end() - op.start()) * t);
        }
        else if (op.prim.kind == Primitive::Kind::Arc) {
            const double span = op.prim.a1 - op.prim.a0;
            const double ang = op.forward ? op.prim.a0 + span * t : op.prim.a1 - span * t;
            out.push_back(arcPoint(op.prim, ang));
        }
    }
    return out;
}

void orientedPrimitivePointTangent(
    const OrientedPrimitive& op,
    double t,
    V2& point,
    V2& tangent
)
{
    if (op.prim.kind == Primitive::Kind::Line) {
        point = op.start() + (op.end() - op.start()) * t;
        tangent = op.startTangent();
        return;
    }
    const double span = op.prim.a1 - op.prim.a0;
    const double ang = op.forward ? op.prim.a0 + span * t : op.prim.a1 - span * t;
    point = arcPoint(op.prim, ang);
    const V2 ccw {-std::sin(ang), std::cos(ang)};
    tangent = op.forward ? ccw : -ccw;
}

bool keepHoleComponents(
    Region& region,
    const std::vector<HoleLoop>& holes,
    std::string& error
)
{
    if (region.empty()) {
        error = "No contour component contains the selected holes.";
        return false;
    }
    for (const auto& hole : holes) {
        bool found = false;
        for (const auto& p : hole.poly) {
            bool insideAny = false;
            for (const auto& face : region.faces) {
                const PointLoc loc = classifyPointInFace(face, p, 1e-7);
                if (loc == PointLoc::On) {
                    error = "The contour touches a selected hole.";
                    return false;
                }
                if (loc == PointLoc::Inside) {
                    insideAny = true;
                    break;
                }
            }
            if (insideAny) {
                found = true;
                break;
            }
        }
        if (!found) {
            error = "A guide edge or obstacle cuts off a selected hole from the contour.";
            return false;
        }
    }
    if (region.size() > 1) {
        std::vector<TopoDS_Face> kept;
        for (const auto& face : region.faces) {
            bool hasHole = false;
            for (const auto& hole : holes) {
                if (hole.poly.empty()) {
                    continue;
                }
                if (classifyPointInFace(face, hole.poly.front(), 1e-7) == PointLoc::Inside) {
                    hasHole = true;
                    break;
                }
            }
            if (hasHole) {
                kept.push_back(face);
            }
        }
        if (kept.empty()) {
            error = "No contour component contains the selected holes.";
            return false;
        }
        region.faces = std::move(kept);
    }
    return true;
}

bool subtractCuts(
    Region& region,
    const std::vector<Region>& cuts,
    double diag,
    std::string& error
)
{
    for (const auto& cut : cuts) {
        if (region.empty()) {
            return true;
        }
        Region next;
        if (!cutRegion(region, cut, diag, next, error)) {
            return false;
        }
        region = std::move(next);
    }
    return true;
}

bool validateGuideCoverageAndExposure(
    const Contour& contour,
    const std::vector<GuideWork>& guides,
    const TopoDS_Face& finalFace,
    double hf,
    double sampleTol,
    double guideTol,
    std::string& error
)
{
    const double sampleStep = std::clamp(sampleTol * 4.0, 0.002, 0.05);
    for (const auto& g : guides) {
        for (const auto& op : g.prims) {
            const VPath pts = sampleGuidePrimitive(op, sampleStep);
            for (const auto& p : pts) {
                if (pointDistanceToContour(contour, p) > guideTol * 2.0) {
                    error = "A guide edge is no longer on the generated outer contour.";
                    return false;
                }
                if (pointDistanceToGuideSegments(contour, p, true) > guideTol * 2.0) {
                    error = "A guide edge is not preserved on the final contour.";
                    return false;
                }
            }
            const double epsIn = std::max(
                1e-6,
                std::min(hf * 0.5, std::max(sampleTol * 2.0, 1e-3))
            );
            const double epsOut = std::max(sampleTol * 0.25, 1e-4);
            const std::array<double, 5> fractions {0.15, 0.3, 0.5, 0.7, 0.85};
            for (double t : fractions) {
                V2 pt;
                V2 tan;
                orientedPrimitivePointTangent(op, t, pt, tan);
                const V2 ln = leftNormal(tan);
                const V2 rn = rightNormal(tan);
                const PointLoc inLoc = classifyPointInFace(finalFace, pt + ln * epsIn, 1e-7);
                if (inLoc != PointLoc::Inside) {
                    error = "A guide edge has no contour interior on its inner side.";
                    return false;
                }
                const PointLoc outLoc = classifyPointInFace(finalFace, pt + rn * epsOut, 1e-7);
                if (outLoc != PointLoc::Outside) {
                    error = "A guide edge is covered on its outer side; check for overlapping "
                            "guides or obstacles.";
                    return false;
                }
            }
        }
    }
    return true;
}

bool validateContourClearance(
    const Contour& contour,
    const std::vector<HoleLoop>& holes,
    const std::vector<ObstacleCurve>& obstacles,
    const std::vector<V2>& guideEndpoints,
    double distance,
    double hf,
    double sampleTol,
    double clearTol,
    std::string& error
)
{
    const double required = std::max(0.0, distance - clearTol);
    const double blendRadius = std::max(hf * 2.0, sampleTol * 8.0);
    const double step = std::clamp(sampleTol * 2.0, 0.004, 0.05);

    auto checkPoint = [&](const V2& p) -> bool {
        for (const auto& gp : guideEndpoints) {
            if (dist(p, gp) <= blendRadius) {
                return true;
            }
        }
        for (const auto& hole : holes) {
            if (pointDistanceToHoleLoop(p, hole) < required) {
                error = "The generated contour is closer than the offset distance to a hole.";
                return false;
            }
        }
        for (const auto& obs : obstacles) {
            if (pointDistanceToPrimitive(p, obs.prim) < required) {
                error = "Smoothing radius is too large: the contour gets closer than the "
                        "offset distance to an obstacle.";
                return false;
            }
        }
        return true;
    };

    for (const auto& seg : contour.segs) {
        if (seg.isGuide) {
            continue;
        }
        if (seg.fullCircle) {
            const int n = std::clamp(
                static_cast<int>(std::ceil(seg.length() / step)),
                64,
                2048
            );
            for (int i = 0; i < n; ++i) {
                const double a = kTwoPi * static_cast<double>(i) / static_cast<double>(n);
                if (!checkPoint(arcPoint(seg.center, seg.radius, a))) {
                    return false;
                }
            }
            continue;
        }
        const int n = std::clamp(
            static_cast<int>(std::ceil(seg.length() / step)),
            1,
            2048
        );
        for (int i = 0; i <= n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            V2 p;
            if (seg.isArc) {
                const double span = seg.a1 - seg.a0;
                const double a = seg.forward ? seg.a0 + span * t : seg.a1 - span * t;
                p = arcPoint(seg.center, seg.radius, a);
            }
            else {
                p = seg.start + (seg.end - seg.start) * t;
            }
            if (!checkPoint(p)) {
                return false;
            }
        }
    }
    return true;
}

bool validateFinalHolesAndObstacles(
    const TopoDS_Face& finalFace,
    const TopoDS_Wire& outerWire,
    const std::vector<HoleLoop>& holes,
    const std::vector<ObstacleCurve>& obstacles,
    double smoothing,
    std::string& error
)
{
    for (const auto& hole : holes) {
        for (const auto& p : hole.poly) {
            const PointLoc loc = classifyPointInFace(finalFace, p, 1e-7);
            if (loc == PointLoc::On) {
                error = "The generated contour crosses a selected hole.";
                return false;
            }
            if (loc != PointLoc::Inside) {
                error = "The generated contour does not strictly enclose every selected hole.";
                return false;
            }
        }
    }
    for (const auto& obs : obstacles) {
        std::string reason;
        bool bad = false;
        for (const auto& p : obs.pts) {
            const PointLoc loc = classifyPointInFace(finalFace, p, 1e-7);
            if (loc == PointLoc::Inside) {
                reason = "An obstacle lies inside the generated contour.";
                bad = true;
                break;
            }
            if (loc == PointLoc::On) {
                reason = "The contour touches an obstacle.";
                bad = true;
                break;
            }
        }
        if (!bad) {
            TopoDS_Shape obsShape;
            std::string shapeError;
            if (makeObstacleShape(obs, obsShape, shapeError)) {
                try {
                    BRepExtrema_DistShapeShape dist(obsShape, outerWire);
                    dist.Perform();
                    if (dist.IsDone() && dist.NbSolution() > 0 && dist.Value() <= 1e-6) {
                        reason = "Obstacles intersect the generated contour.";
                        bad = true;
                    }
                }
                catch (...) {
                    error = kGeomOperationError;
                    return false;
                }
            }
        }
        if (bad) {
            if (smoothing > 1e-10) {
                error = "Smoothing radius is too large or an obstacle conflicts with the "
                        "contour: "
                    + reason;
            }
            else {
                error = reason;
            }
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Exact conflict checks and main flow helpers

bool guideTouchesHolesExact(
    const GuideInput& guide,
    const std::vector<HoleLoop>& holes,
    double diag,
    std::string& error,
    bool& touches
)
{
    touches = false;
    const double tol = std::max(1e-7, diag * 1e-9);
    std::vector<TopoDS_Face> holeFaces;
    holeFaces.reserve(holes.size());
    for (const auto& hole : holes) {
        TopoDS_Face face;
        if (!makeHoleLoopFace(hole, face, error)) {
            return false;
        }
        holeFaces.push_back(face);
    }
    for (const auto& op : guide.prims) {
        std::vector<V2> samples;
        if (op.prim.kind == Primitive::Kind::Line) {
            samples = {op.start(), (op.start() + op.end()) * 0.5, op.end()};
        }
        else if (op.prim.kind == Primitive::Kind::Arc) {
            const double span = op.prim.a1 - op.prim.a0;
            for (double t : {0.0, 0.25, 0.5, 0.75, 1.0}) {
                samples.push_back(arcPoint(op.prim, op.prim.a0 + span * t));
            }
            samples.push_back(op.start());
            samples.push_back(op.end());
        }
        else {
            const int n = 16;
            for (int i = 0; i < n; ++i) {
                samples.push_back(
                    arcPoint(op.prim, kTwoPi * static_cast<double>(i) / static_cast<double>(n))
                );
            }
        }
        for (const auto& face : holeFaces) {
            for (const auto& p : samples) {
                if (classifyPointInFace(face, p, 1e-7) != PointLoc::Outside) {
                    touches = true;
                    return true;
                }
            }
            TopoDS_Edge edge;
            if (!makeEdgeForOrientedPrimitive(op, edge, error)) {
                return false;
            }
            try {
                BRepExtrema_DistShapeShape dist(edge, face);
                dist.Perform();
                if (dist.IsDone() && dist.NbSolution() > 0 && dist.Value() <= tol) {
                    touches = true;
                    return true;
                }
            }
            catch (...) {
                error = kGeomOperationError;
                return false;
            }
        }
    }
    return true;
}

bool guideTouchesObstaclesExact(
    const GuideInput& guide,
    const std::vector<ObstacleCurve>& obstacles,
    double diag,
    std::string& error,
    bool& touches
)
{
    touches = false;
    if (obstacles.empty()) {
        return true;
    }
    const double tol = std::max(1e-7, diag * 1e-9);
    std::vector<TopoDS_Shape> obstacleShapes;
    obstacleShapes.reserve(obstacles.size());
    for (const auto& obs : obstacles) {
        TopoDS_Shape shape;
        if (!makeObstacleShape(obs, shape, error)) {
            return false;
        }
        obstacleShapes.push_back(shape);
    }
    for (const auto& op : guide.prims) {
        TopoDS_Edge edge;
        if (!makeEdgeForOrientedPrimitive(op, edge, error)) {
            return false;
        }
        for (const auto& shape : obstacleShapes) {
            try {
                BRepExtrema_DistShapeShape dist(edge, shape);
                dist.Perform();
                if (dist.IsDone() && dist.NbSolution() > 0 && dist.Value() <= tol) {
                    touches = true;
                    return true;
                }
            }
            catch (...) {
                error = kGeomOperationError;
                return false;
            }
        }
    }
    return true;
}

VPath sampleGuideLeftOffset(const GuideWork& g, double hf, int count)
{
    VPath out;
    if (g.prims.empty() || count <= 0) {
        return out;
    }
    struct Piece
    {
        const OrientedPrimitive* op = nullptr;
        double startLen = 0.0;
        double endLen = 0.0;
    };
    std::vector<Piece> pieces;
    pieces.reserve(g.prims.size());
    double total = 0.0;
    for (const auto& op : g.prims) {
        const double len = std::max(op.length(), 0.0);
        Piece piece;
        piece.op = &op;
        piece.startLen = total;
        total += len;
        piece.endLen = total;
        if (len > 1e-14) {
            pieces.push_back(piece);
        }
    }
    if (pieces.empty() || total <= 1e-12) {
        return out;
    }
    out.reserve(static_cast<std::size_t>(std::max(count, 2)));
    const int samples = std::max(count, 2);
    for (int k = 0; k < samples; ++k) {
        const double target = total * static_cast<double>(k) / static_cast<double>(samples - 1);
        const Piece* piece = &pieces.back();
        for (const auto& candidate : pieces) {
            if (target <= candidate.endLen + 1e-12) {
                piece = &candidate;
                break;
            }
        }
        const double len = std::max(piece->endLen - piece->startLen, 1e-15);
        const double t = std::clamp((target - piece->startLen) / len, 0.0, 1.0);
        V2 p;
        V2 tangent;
        orientedPrimitivePointTangent(*piece->op, t, p, tangent);
        out.push_back(p + leftNormal(tangent) * hf);
    }
    return out;
}

bool capsuleClearOfObstacles(
    const V2& a,
    const V2& b,
    double radius,
    const std::vector<ObstacleCurve>& obstacles,
    double gap,
    std::string& error,
    bool& clear
)
{
    clear = true;
    if (obstacles.empty()) {
        return true;
    }
    TopoDS_Face capsule;
    if (!makeCapsuleFace(a, b, radius, capsule, error)) {
        return false;
    }
    for (const auto& obs : obstacles) {
        TopoDS_Shape obsShape;
        if (!makeObstacleShape(obs, obsShape, error)) {
            return false;
        }
        try {
            BRepExtrema_DistShapeShape dist(capsule, obsShape);
            dist.Perform();
            if (dist.IsDone() && dist.NbSolution() > 0 && dist.Value() < gap - 1e-9) {
                clear = false;
                return true;
            }
        }
        catch (...) {
            error = kGeomOperationError;
            return false;
        }
    }
    return true;
}

bool closestPointOnRegionBoundary(
    const Region& region,
    const V2& q,
    double& distance,
    V2& target,
    std::string& error
)
{
    distance = std::numeric_limits<double>::infinity();
    bool found = false;
    try {
        BRepBuilderAPI_MakeVertex mkVertex(toPnt(q));
        if (!mkVertex.IsDone()) {
            error = kGeomOperationError;
            return false;
        }
        const TopoDS_Shape vertex = mkVertex.Vertex();
        for (const auto& face : region.faces) {
            BRepExtrema_DistShapeShape dist(vertex, face);
            dist.Perform();
            if (!dist.IsDone() || dist.NbSolution() <= 0) {
                continue;
            }
            const double value = dist.Value();
            if (value < distance) {
                const gp_Pnt p = dist.PointOnShape2(1);
                if (std::isfinite(p.X()) && std::isfinite(p.Y())) {
                    distance = value;
                    target = {p.X(), p.Y()};
                    found = true;
                }
            }
        }
    }
    catch (...) {
        error = kGeomOperationError;
        return false;
    }
    return found;
}

bool pointInsideAnyFace(const Region& region, const V2& p, double tol)
{
    for (const auto& face : region.faces) {
        if (classifyPointInFace(face, p, tol) == PointLoc::Inside) {
            return true;
        }
    }
    return false;
}

bool contourSegmentPointAt(const ContourSegment& seg, double t, V2& out)
{
    if (seg.fullCircle || (seg.isArc && seg.fullCircle)) {
        out = arcPoint(seg.center, seg.radius, kTwoPi * t);
        return true;
    }
    if (seg.isArc) {
        const double span = seg.a1 - seg.a0;
        const double a = seg.forward ? seg.a0 + span * t : seg.a1 - span * t;
        out = arcPoint(seg.center, seg.radius, a);
        return true;
    }
    out = seg.start + (seg.end - seg.start) * t;
    return true;
}

bool splitContourAtPoints(Contour& contour, const std::vector<V2>& points, double tol)
{
    if (points.empty() || contour.singleCircle || contour.segs.empty()) {
        return true;
    }
    std::vector<ContourSegment> result;
    result.reserve(contour.segs.size() + points.size());
    for (const auto& seg : contour.segs) {
        if (seg.fullCircle) {
            result.push_back(seg);
            continue;
        }
        if (!seg.isArc) {
            const V2 start = seg.start;
            const V2 end = seg.end;
            const double len = dist(start, end);
            if (len <= 1e-12) {
                continue;
            }
            std::vector<double> ts;
            for (const auto& p : points) {
                if (dist(p, start) <= tol * 2.0 || dist(p, end) <= tol * 2.0) {
                    continue;
                }
                const ClosestPoint cp = closestOnSegment(p, start, end);
                if (cp.distance > tol) {
                    continue;
                }
                const double along = cp.t * len;
                if (along <= tol || len - along <= tol) {
                    continue;
                }
                ts.push_back(cp.t);
            }
            std::sort(ts.begin(), ts.end());
            std::vector<double> uniqueTs;
            for (double t : ts) {
                if (uniqueTs.empty() || t - uniqueTs.back() > 1e-9) {
                    uniqueTs.push_back(t);
                }
            }
            if (uniqueTs.empty()) {
                result.push_back(seg);
                continue;
            }
            double prev = 0.0;
            for (double t : uniqueTs) {
                ContourSegment piece = seg;
                piece.start = start + (end - start) * prev;
                piece.end = start + (end - start) * t;
                piece.p0 = piece.start;
                piece.p1 = piece.end;
                result.push_back(piece);
                prev = t;
            }
            ContourSegment last = seg;
            last.start = start + (end - start) * prev;
            last.end = end;
            last.p0 = last.start;
            last.p1 = last.end;
            result.push_back(last);
            continue;
        }

        const double span = seg.a1 - seg.a0;
        if (!(span > 1e-12) || !(seg.radius > 1e-12)) {
            continue;
        }
        std::vector<double> deltas;
        for (const auto& p : points) {
            if (dist(p, seg.start) <= tol * 2.0 || dist(p, seg.end) <= tol * 2.0) {
                continue;
            }
            const double radial = std::abs(dist(p, seg.center) - seg.radius);
            if (radial > tol) {
                continue;
            }
            const double ang = std::atan2(p.y - seg.center.y, p.x - seg.center.x);
            const double delta = normalizeAngle(ang - seg.a0);
            if (delta <= 1e-10 || delta >= span - 1e-10) {
                continue;
            }
            if (seg.radius * delta <= tol || seg.radius * (span - delta) <= tol) {
                continue;
            }
            deltas.push_back(delta);
        }
        std::sort(deltas.begin(), deltas.end());
        std::vector<double> uniqueDeltas;
        for (double d : deltas) {
            if (uniqueDeltas.empty() || d - uniqueDeltas.back() > 1e-9) {
                uniqueDeltas.push_back(d);
            }
        }
        if (uniqueDeltas.empty()) {
            result.push_back(seg);
            continue;
        }
        std::vector<std::pair<double, double>> intervals;
        intervals.reserve(uniqueDeltas.size() + 1);
        double prev = 0.0;
        for (double d : uniqueDeltas) {
            intervals.emplace_back(prev, d);
            prev = d;
        }
        intervals.emplace_back(prev, span);
        if (!seg.forward) {
            std::reverse(intervals.begin(), intervals.end());
        }
        for (const auto& [d0, d1] : intervals) {
            const double width = d1 - d0;
            if (width <= 1e-12) {
                continue;
            }
            ContourSegment piece = seg;
            const double b0 = seg.a0 + d0;
            piece.a0 = normalizeAngle(b0);
            piece.a1 = piece.a0 + width;
            piece.p0 = arcPoint(piece.center, piece.radius, piece.a0);
            piece.p1 = arcPoint(piece.center, piece.radius, piece.a1);
            piece.start = piece.forward ? piece.p0 : piece.p1;
            piece.end = piece.forward ? piece.p1 : piece.p0;
            result.push_back(piece);
        }
    }
    contour.segs = std::move(result);
    return !contour.segs.empty();
}

double signedAngleNear(double target, double reference)
{
    return std::atan2(std::sin(target - reference), std::cos(target - reference));
}

void snapContourGuideEndpoints(
    Contour& contour,
    const std::vector<V2>& guideEndpoints,
    double snapTol
)
{
    if (guideEndpoints.empty() || contour.singleCircle) {
        return;
    }
    auto nearestGuideEndpoint = [&](const V2& p, V2& out) {
        double best = snapTol;
        bool found = false;
        for (const auto& gp : guideEndpoints) {
            const double d = dist(p, gp);
            if (d <= best) {
                best = d;
                out = gp;
                found = true;
            }
        }
        return found;
    };
    for (auto& seg : contour.segs) {
        if (seg.fullCircle) {
            continue;
        }
        V2 snapped;
        if (!seg.isArc) {
            if (nearestGuideEndpoint(seg.start, snapped)) {
                seg.start = snapped;
            }
            if (nearestGuideEndpoint(seg.end, snapped)) {
                seg.end = snapped;
            }
            seg.p0 = seg.start;
            seg.p1 = seg.end;
            continue;
        }
        auto snapArcEndpoint = [&](bool atStart, const V2& target) {
            const bool canonicalStartTouched = (atStart == seg.forward);
            const double oldAngle = canonicalStartTouched ? seg.a0 : seg.a1;
            const double targetAngle = std::atan2(
                target.y - seg.center.y,
                target.x - seg.center.x
            );
            const double diff = signedAngleNear(targetAngle, oldAngle);
            const double span = seg.a1 - seg.a0;
            if (canonicalStartTouched) {
                seg.a0 += diff;
                if (seg.a1 <= seg.a0 + 1e-12) {
                    seg.a0 = seg.a1 - span;
                }
            }
            else {
                seg.a1 += diff;
                if (seg.a1 <= seg.a0 + 1e-12) {
                    seg.a1 = seg.a0 + span;
                }
            }
        };
        if (nearestGuideEndpoint(seg.start, snapped)) {
            snapArcEndpoint(true, snapped);
        }
        if (nearestGuideEndpoint(seg.end, snapped)) {
            snapArcEndpoint(false, snapped);
        }
        const double shiftedA0 = normalizeAngle(seg.a0);
        const double span = seg.a1 - seg.a0;
        seg.a0 = shiftedA0;
        seg.a1 = shiftedA0 + span;
        seg.p0 = arcPoint(seg.center, seg.radius, seg.a0);
        seg.p1 = arcPoint(seg.center, seg.radius, seg.a1);
        seg.start = seg.forward ? seg.p0 : seg.p1;
        seg.end = seg.forward ? seg.p1 : seg.p0;
    }
}

bool segmentOnGuidePrimitive(const ContourSegment& seg, const Primitive& prim, double tol)
{
    if (seg.fullCircle) {
        return false;
    }
    const std::array<double, 5> fractions {0.0, 0.25, 0.5, 0.75, 1.0};
    for (double t : fractions) {
        V2 p;
        contourSegmentPointAt(seg, t, p);
        if (pointDistanceToPrimitive(p, prim) > tol) {
            return false;
        }
    }
    return true;
}

void markGuideSegments(Contour& contour, const std::vector<GuideWork>& guides, double tol)
{
    for (auto& seg : contour.segs) {
        seg.isGuide = false;
        if (seg.fullCircle) {
            continue;
        }
        for (const auto& g : guides) {
            bool matched = false;
            for (const auto& op : g.prims) {
                if (segmentOnGuidePrimitive(seg, op.prim, tol)) {
                    matched = true;
                    break;
                }
            }
            if (matched) {
                seg.isGuide = true;
                break;
            }
        }
    }
}

bool buildPreviewContour(
    const Contour& contour,
    double step,
    std::vector<Base::Vector3d>& preview,
    std::string& error
)
{
    preview.clear();
    if (contour.segs.empty()) {
        error = "Generated contour is degenerate.";
        return false;
    }
    const double safeStep = std::clamp(step, 1e-3, 0.05);
    if (contour.singleCircle) {
        const auto& seg = contour.segs.front();
        const int n = std::clamp(
            static_cast<int>(std::ceil(kTwoPi * seg.radius / safeStep)),
            64,
            512
        );
        preview.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const V2 p = arcPoint(
                seg.center,
                seg.radius,
                kTwoPi * static_cast<double>(i) / static_cast<double>(n)
            );
            preview.emplace_back(p.x, p.y, 0.0);
        }
        return true;
    }
    std::size_t total = 0;
    for (const auto& seg : contour.segs) {
        int n = 1;
        if (seg.isArc) {
            const double span = seg.fullCircle ? kTwoPi : (seg.a1 - seg.a0);
            n = arcSampleCount(seg.radius, span, safeStep * 0.5);
            if (seg.fullCircle) {
                n = std::max(n, 48);
            }
            n = std::clamp(n, 2, 256);
        }
        else {
            n = std::clamp(
                static_cast<int>(std::ceil(seg.length() / safeStep)),
                1,
                64
            );
        }
        total += static_cast<std::size_t>(n);
    }
    preview.reserve(total);
    for (const auto& seg : contour.segs) {
        int n = 1;
        if (seg.isArc) {
            const double span = seg.fullCircle ? kTwoPi : (seg.a1 - seg.a0);
            n = arcSampleCount(seg.radius, span, safeStep * 0.5);
            if (seg.fullCircle) {
                n = std::max(n, 48);
            }
            n = std::clamp(n, 2, 256);
        }
        else {
            n = std::clamp(
                static_cast<int>(std::ceil(seg.length() / safeStep)),
                1,
                64
            );
        }
        for (int i = 0; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            V2 p;
            contourSegmentPointAt(seg, t, p);
            preview.emplace_back(p.x, p.y, 0.0);
        }
    }
    if (preview.size() < 3) {
        error = "Generated contour is degenerate.";
        return false;
    }
    return true;
}

std::vector<std::unique_ptr<Part::Geometry>> buildEnvelopeGeometry(
    const Contour& contour,
    std::string& error
)
{
    std::vector<std::unique_ptr<Part::Geometry>> out;
    if (contour.segs.empty()) {
        error = "Generated contour is degenerate.";
        return out;
    }
    if (contour.singleCircle) {
        const auto& seg = contour.segs.front();
        auto circle = std::make_unique<Part::GeomCircle>();
        circle->setCenter(Base::Vector3d(seg.center.x, seg.center.y, 0.0));
        circle->setRadius(seg.radius);
        out.push_back(std::move(circle));
        return out;
    }
    for (const auto& seg : contour.segs) {
        if (seg.isGuide) {
            continue;
        }
        if (seg.isArc) {
            if (seg.fullCircle) {
                auto circle = std::make_unique<Part::GeomCircle>();
                circle->setCenter(Base::Vector3d(seg.center.x, seg.center.y, 0.0));
                circle->setRadius(seg.radius);
                out.push_back(std::move(circle));
                continue;
            }
            double a0 = normalizeAngle(seg.a0);
            double span = seg.a1 - seg.a0;
            double a1 = a0 + span;
            try {
                Handle(Geom_Circle) basis = new Geom_Circle(
                    makeGpCircle(seg.center, seg.radius)
                );
                Handle(Geom_TrimmedCurve) trimmed = new Geom_TrimmedCurve(basis, a0, a1);
                auto arc = std::make_unique<Part::GeomArcOfCircle>();
                arc->setHandle(trimmed);
                arc->reverseIfReversed();
                out.push_back(std::move(arc));
            }
            catch (...) {
                error = kGeomOperationError;
                return {};
            }
        }
        else {
            if (dist(seg.start, seg.end) <= 1e-12) {
                continue;
            }
            auto line = std::make_unique<Part::GeomLineSegment>();
            line->setPoints(
                Base::Vector3d(seg.start.x, seg.start.y, 0.0),
                Base::Vector3d(seg.end.x, seg.end.y, 0.0)
            );
            out.push_back(std::move(line));
        }
    }
    return out;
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
    if (!prepareSketch(sketch, selectedGeoIds, prepared, error, sampleTol, connTol)) {
        result.error = error;
        return result;
    }
    (void)connTol;

    const double d = distance;
    const double r = smoothing;
    const double diag = prepared.diagonal;
    const double margin = std::max(0.001, sampleTol);
    const double hf = 0.5 * d;
    const double clearTol = std::max(1e-4, sampleTol * 0.35);
    const double connEps = std::max(1e-5, sampleTol * 0.05);
    const double guideTol = std::max(1e-4, std::min(0.01, sampleTol * 0.5));

    // Build the filled union of selected holes.
    std::vector<TopoDS_Face> individualHoleFaces;
    individualHoleFaces.reserve(prepared.holes.size());
    for (const auto& hole : prepared.holes) {
        TopoDS_Face face;
        if (!makeHoleLoopFace(hole, face, error)) {
            result.error = error;
            return result;
        }
        individualHoleFaces.push_back(face);
    }
    Region holeRegion;
    if (!makeRegionFromFaces(individualHoleFaces, diag, holeRegion, error)) {
        result.error = error;
        return result;
    }
    if (holeRegion.empty()) {
        result.error = "Selected hole loops are degenerate.";
        return result;
    }
    const VPaths holePolys = holePolygons(prepared.holes);

    // Basic conflict checks between input categories.
    for (const auto& guide : prepared.guides) {
        bool touchesHole = false;
        if (!guideTouchesHolesExact(guide, prepared.holes, diag, error, touchesHole)) {
            result.error = error;
            return result;
        }
        if (touchesHole) {
            result.error = "A guide edge crosses or touches a selected hole.";
            return result;
        }
        if (polylineSelfIntersects(guide.pts, false)) {
            result.error = "A selected guide edge is self-intersecting.";
            return result;
        }
        bool touchesObstacle = false;
        if (!guideTouchesObstaclesExact(
                guide,
                prepared.obstacles,
                diag,
                error,
                touchesObstacle
            )) {
            result.error = error;
            return result;
        }
        if (touchesObstacle) {
            result.error = "A guide edge crosses or touches an obstacle.";
            return result;
        }
    }
    for (const auto& obs : prepared.obstacles) {
        for (const auto& face : individualHoleFaces) {
            for (const auto& p : obs.pts) {
                const PointLoc loc = classifyPointInFace(face, p, std::max(1e-7, diag * 1e-9));
                if (loc != PointLoc::Outside) {
                    result.error = "An obstacle lies inside or touches a selected hole.";
                    return result;
                }
            }
            TopoDS_Shape obsShape;
            if (!makeObstacleShape(obs, obsShape, error)) {
                result.error = error;
                return result;
            }
            try {
                BRepExtrema_DistShapeShape dist(obsShape, face);
                dist.Perform();
                if (dist.IsDone() && dist.NbSolution() > 0
                    && dist.Value() <= std::max(1e-7, diag * 1e-9)) {
                    result.error = "An obstacle intersects a selected hole.";
                    return result;
                }
            }
            catch (...) {
                result.error = kGeomOperationError;
                return result;
            }
        }
    }
    double minHoleObstacle = std::numeric_limits<double>::infinity();
    if (!minimumObstacleHoleDistanceExact(
            prepared.holes,
            prepared.obstacles,
            minHoleObstacle,
            error
        )) {
        result.error = error;
        return result;
    }
    if (std::isfinite(minHoleObstacle) && minHoleObstacle < 2.0 * d - 1e-7) {
        result.error = "Not enough space between a selected hole and an obstacle (needs at least "
                      "2 x offset distance).";
        return result;
    }

    // Inflate the hole region by the exact offset distance with exact round joins.
    Region region;
    if (!offsetRegion(holeRegion, d, diag, region, error)) {
        result.error = error;
        return result;
    }
    if (region.empty()) {
        result.error = "Failed to offset the selected holes.";
        return result;
    }

    // Forbidden curves used while bridging inflated hole components.
    std::vector<ForbiddenCurve> baseForbidden;
    for (const auto& obs : prepared.obstacles) {
        baseForbidden.push_back({obs.pts, obs.closed, d + hf + margin});
    }
    for (const auto& guide : prepared.guides) {
        baseForbidden.push_back({guide.pts, false, hf + connEps});
    }
    if (!connectComponents(region, baseForbidden, hf, diag, error)) {
        result.error = error;
        return result;
    }

    // Round valleys with a morphological closing.
    if (r > 1e-10) {
        Region smoothed;
        if (!applyClosing(region, r, diag, smoothed, error)) {
            result.error = error;
            return result;
        }
        if (smoothed.empty()) {
            result.error = "Smoothing radius is too large for the selected geometry.";
            return result;
        }
        region = std::move(smoothed);
    }

    // Prepare exact guide strips and exterior cuts, orienting each chain so the
    // selected holes lie on its left-hand side.
    std::vector<GuideWork> guides;
    guides.reserve(prepared.guides.size());
    for (const auto& gi : prepared.guides) {
        GuideWork g;
        g.pts = gi.pts;
        g.startTan = gi.startTan;
        g.endTan = gi.endTan;
        g.prims = gi.prims;
        if (leftSideScoreWork(g, holePolys) < 0.0) {
            reverseGuideWork(g, sampleTol);
        }
        const double cutWidth = std::max(diag * 4.0, 100.0) + r * 4.0 + d * 4.0;
        if (!buildGuideDerivedGeometry(g, hf, cutWidth, diag, sampleTol, error)) {
            result.error = error;
            return result;
        }
        guides.push_back(std::move(g));
    }

    // Apply guides one by one: cut the exterior side, attach the interior strip
    // to the existing region with exact capsule bridges, then re-cut so the
    // guide itself remains exposed.
    std::vector<Region> processedCuts;
    processedCuts.reserve(guides.size());
    for (auto& g : guides) {
        Region cutResult;
        if (!cutRegion(region, g.cutRegion, diag, cutResult, error)) {
            result.error = error;
            return result;
        }
        region = std::move(cutResult);
        if (region.empty()) {
            result.error = "A guide edge cuts away the entire envelope.";
            return result;
        }
        if (!keepHoleComponents(region, prepared.holes, error)) {
            result.error = error;
            return result;
        }
        processedCuts.push_back(g.cutRegion);

        const int sampleCount = std::clamp(
            static_cast<int>(std::ceil(g.length / std::max(hf * 0.75, 1e-6))),
            2,
            600
        );
        const VPath underside = sampleGuideLeftOffset(g, hf, sampleCount);
        std::vector<TopoDS_Face> capsuleFaces;
        for (const auto& q : underside) {
            if (pointInsideAnyFace(region, q, 1e-7)) {
                continue;
            }
            double best = std::numeric_limits<double>::infinity();
            V2 target;
            if (!closestPointOnRegionBoundary(region, q, best, target, error)) {
                if (!error.empty()) {
                    result.error = error;
                    return result;
                }
                continue;
            }
            if (!std::isfinite(best) || best <= 1e-9) {
                continue;
            }
            bool clear = true;
            if (!capsuleClearOfObstacles(
                    q,
                    target,
                    hf,
                    prepared.obstacles,
                    connEps,
                    error,
                    clear
                )) {
                result.error = error;
                return result;
            }
            if (!clear) {
                continue;
            }
            TopoDS_Face capsule;
            if (!makeCapsuleFace(q, target, hf, capsule, error)) {
                result.error = error;
                return result;
            }
            capsuleFaces.push_back(capsule);
        }

        std::vector<TopoDS_Face> additions = g.stripRegion.faces;
        additions.insert(additions.end(), capsuleFaces.begin(), capsuleFaces.end());
        Region support;
        if (!makeRegionFromFaces(additions, diag, support, error)) {
            result.error = error;
            return result;
        }
        if (support.empty()) {
            result.error = "Failed to construct geometry around a guide edge.";
            return result;
        }
        Region merged;
        if (!fuseRegions(region, support, diag, merged, error)) {
            result.error = error;
            return result;
        }
        region = std::move(merged);
        if (!subtractCuts(region, processedCuts, diag, error)) {
            result.error = error;
            return result;
        }
        if (region.empty()) {
            result.error = "A guide edge conflicts with the selected holes or obstacles.";
            return result;
        }
        if (!keepHoleComponents(region, prepared.holes, error)) {
            result.error = error;
            return result;
        }
    }

    // If guide support did not connect every remaining component, bridge them.
    if (region.size() > 1 && !guides.empty()) {
        std::vector<ForbiddenCurve> connectForbidden;
        for (const auto& obs : prepared.obstacles) {
            connectForbidden.push_back({obs.pts, obs.closed, d + hf + margin});
        }
        for (const auto& g : guides) {
            connectForbidden.push_back({g.pts, false, std::max(0.0, hf - 1e-5)});
        }
        if (!connectComponents(region, connectForbidden, hf, diag, error)) {
            result.error = error;
            return result;
        }
    }

    // Final smoothing, then restore exact guide edges.
    if (r > 1e-10) {
        Region smoothed;
        if (!applyClosing(region, r, diag, smoothed, error)) {
            result.error = error;
            return result;
        }
        if (smoothed.empty()) {
            result.error = "Smoothing radius is too large for the selected geometry.";
            return result;
        }
        region = std::move(smoothed);
    }
    if (!guides.empty()) {
        if (!subtractCuts(region, processedCuts, diag, error)) {
            result.error = error;
            return result;
        }
        if (region.empty()) {
            result.error = "Smoothing radius is too large to keep the guide edges on the contour.";
            return result;
        }
        if (!keepHoleComponents(region, prepared.holes, error)) {
            result.error = error;
            return result;
        }
    }
    if (region.size() != 1) {
        result.error = "Unable to form a single closed outer contour (obstacles or smoothing "
                      "radius may split or enclose the region).";
        return result;
    }

    const TopoDS_Face finalFace = region.faces.front();
    const TopoDS_Wire finalWire = BRepTools::OuterWire(finalFace);
    if (finalWire.IsNull()) {
        result.error = "Generated contour is degenerate.";
        return result;
    }
    Contour contour;
    if (!extractContourFromWire(finalWire, diag, contour, error)) {
        result.error = error;
        return result;
    }
    if (contour.segs.empty()) {
        result.error = "Generated contour is degenerate.";
        return result;
    }

    std::vector<V2> guideEndpoints;
    std::vector<V2> guideSplitPoints;
    for (const auto& g : guides) {
        if (g.prims.empty()) {
            continue;
        }
        guideEndpoints.push_back(g.prims.front().start());
        guideEndpoints.push_back(g.prims.back().end());
        for (const auto& op : g.prims) {
            guideSplitPoints.push_back(op.start());
            guideSplitPoints.push_back(op.end());
        }
    }
    const double splitTol = std::max(1e-5, diag * 1e-8);
    const double snapTol = std::max(1e-5, diag * 1e-7);
    const double guideMatchTol = std::max(1e-5, diag * 1e-8);
    if (!splitContourAtPoints(contour, guideSplitPoints, splitTol)) {
        result.error = "Generated contour is degenerate.";
        return result;
    }
    snapContourGuideEndpoints(contour, guideEndpoints, snapTol);
    markGuideSegments(contour, guides, guideMatchTol);

    if (!validateGuideCoverageAndExposure(
            contour,
            guides,
            finalFace,
            hf,
            sampleTol,
            guideTol,
            error
        )) {
        result.error = error;
        return result;
    }
    if (!validateFinalHolesAndObstacles(
            finalFace,
            finalWire,
            prepared.holes,
            prepared.obstacles,
            r,
            error
        )) {
        result.error = error;
        return result;
    }
    if (!validateContourClearance(
            contour,
            prepared.holes,
            prepared.obstacles,
            guideEndpoints,
            d,
            hf,
            sampleTol,
            clearTol,
            error
        )) {
        result.error = error;
        return result;
    }

    result.generated = buildEnvelopeGeometry(contour, error);
    if (!error.empty()) {
        result.error = error;
        result.generated.clear();
        return result;
    }
    if (result.generated.empty()) {
        result.error = "No generated geometry was produced.";
        return result;
    }

    if (!buildPreviewContour(
            contour,
            std::clamp(sampleTol * 2.0, 0.002, 0.05),
            result.preview,
            error
        )) {
        result.error = error;
        return result;
    }
    result.ok = true;
    return result;
}

}  // namespace Sketcher
