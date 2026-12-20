// Small C ABI so Humble and Isaac's bundled Python can use the same checks.
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkPairDetector.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h>
#include <BulletCollision/NarrowPhaseCollision/btPointCollector.h>
#include <BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h>
#include <LinearMath/btAabbUtil2.h>
#include <memory>
#include <vector>

struct Hull {
    int body;
    btConvexHullShape shape;
    btVector3 lo, hi;
};
using Hulls = std::vector<std::unique_ptr<Hull>>;

extern "C" Hulls* create_hulls() { return new Hulls; }
extern "C" void free_hulls(Hulls* hulls) { delete hulls; }

extern "C" void add_hull(Hulls* hulls, int body, const double* points, int count) {
    auto hull = std::make_unique<Hull>();
    hull->body = body;
    auto& shape = hull->shape;
    shape.setMargin(0);
    for (int i = 0; i < count; ++i, points += 3)
        shape.addPoint(btVector3(points[0], points[1], points[2]), false);
    shape.recalcLocalAabb();
    shape.optimizeConvexHull();
    shape.recalcLocalAabb();
    hulls->push_back(std::move(hull));
}

// Frames are row-major (sample, body, 3, 4). Return the first unsafe sample
// and the two hull indices. A missing distance result also blocks motion.
extern "C" int first_contact(Hulls* hulls, const double* frames, int samples,
                             const int* parents, int bodies, double gap, int* hit) {
    std::vector<btTransform> world(bodies);
    const btVector3 pad(gap, gap, gap);
    btVoronoiSimplexSolver simplex;
    btGjkEpaPenetrationDepthSolver epa;
    for (int k = 0; k < samples; ++k) {
        for (auto& t : world) {
            const auto* m = frames;
            t.setBasis(btMatrix3x3(m[0],m[1],m[2], m[4],m[5],m[6], m[8],m[9],m[10]));
            t.setOrigin(btVector3(m[3], m[7], m[11]));
            frames += 12;
        }
        for (size_t i = 0; i < hulls->size(); ++i) {
            auto& a = *(*hulls)[i];
            a.shape.getAabb(world[a.body], a.lo, a.hi);
            const auto lo = a.lo - pad, hi = a.hi + pad;
            for (size_t j = 0; j < i; ++j) {
                auto& b = *(*hulls)[j];
                if (a.body == b.body || parents[a.body] == b.body || parents[b.body] == a.body)
                    continue;
                if (!TestAabbAgainstAabb2(lo, hi, b.lo, b.hi)) continue;
                btGjkPairDetector gjk(&a.shape, &b.shape, &simplex, &epa);
                btGjkPairDetector::ClosestPointInput input;
                input.m_transformA = world[a.body];
                input.m_transformB = world[b.body];
                btPointCollector out;
                gjk.getClosestPoints(input, out, nullptr);
                if (!out.m_hasResult || !(out.m_distance > gap)) {
                    hit[0] = i;
                    hit[1] = j;
                    return k;
                }
            }
        }
    }
    return -1;
}
