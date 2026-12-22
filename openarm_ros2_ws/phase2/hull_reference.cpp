// Offline inter-arm reference. Consume the same hull data and local FK
// matrices as CollisionGuard, ignore torso and self pairs for this comparison.
#include "../src/openarm_custom_ik/hulls.cpp"
#include <cmath>
#include <limits>
extern "C" double arm_gap(Hulls* shapes, const double* m, int* nearest){
    btTransform pose[15];
    for(auto& t:pose){
        t.setBasis(btMatrix3x3(m[0],m[1],m[2], m[4],m[5],m[6], m[8],m[9],m[10]));
        t.setOrigin(btVector3(m[3],m[7],m[11]));
        m+=12;
    }
    std::vector<Hull*> arms[2];
    for(auto& a:*shapes){
        if(a->body<1 || a->body>14)continue;
        a->shape.getAabb(pose[a->body],a->lo,a->hi);
        arms[a->body>7].push_back(a.get());
    }
    double best=std::numeric_limits<double>::infinity();
    btVoronoiSimplexSolver simplex;
    btGjkEpaPenetrationDepthSolver epa;
    for(auto* a:arms[1])for(auto* b:arms[0]){
        const btVector3 pad(std::max(0.,best),std::max(0.,best),std::max(0.,best));
        if(!TestAabbAgainstAabb2(a->lo-pad,a->hi+pad,b->lo,b->hi))continue;
        btGjkPairDetector detector(&a->shape,&b->shape,&simplex,&epa);
        btGjkPairDetector::ClosestPointInput input;
        input.m_transformA=pose[a->body];
        input.m_transformB=pose[b->body];
        btPointCollector out;
        detector.getClosestPoints(input,out,nullptr);
        if(!out.m_hasResult)return std::numeric_limits<double>::quiet_NaN();
        if(out.m_distance<best){
            best=out.m_distance;
            nearest[0]=a->body-7;
            nearest[1]=b->body;
        }
    }
    return best;
}
