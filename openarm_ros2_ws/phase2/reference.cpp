// Independent FCL 0.7 reference, used only for offline comparisons.
#include <fcl/narrowphase/detail/primitive_shape_algorithm/capsule_capsule.h>
using namespace fcl;
static Transform3d pose(const Vector3d& a,const Vector3d& b){
    Transform3d T=Transform3d::Identity();
    T.translation()=(a+b)*.5;
    if((b-a).norm()>0.)
        T.linear()=Eigen::Quaterniond::FromTwoVectors(Vector3d::UnitZ(), b-a).toRotationMatrix();
    return T;
}
extern "C" int compare(int n,const double* raw,double* out){
    for(int i=0;i<n;i++,raw+=14,out+=2){
        const Vector3d a(raw), b(raw+3), c(raw+6), d(raw+9);
        Vector3d p,q;
        double s,t;
        out[0]=std::sqrt(detail::closestPtSegmentSegment(a,b,c,d,&s,&t,&p,&q));
        Capsule<double> x(raw[12],(b-a).norm()),y(raw[13],(d-c).norm());
        if(!detail::capsuleCapsuleDistance(x,pose(a,b),y,pose(c,d),out+1,&p,&q))return 0;
    }
    return 1;
}
