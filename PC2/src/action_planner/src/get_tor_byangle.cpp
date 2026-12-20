// Four-motor full-limit rigid static torque evaluator -- 2026-12-16
// Distribution: this single C++11 file contains all geometry, mass/COM,
// closure frames and 923 initialization seeds. No runtime data files,
// MATLAB, Eigen or downloaded dependencies are required.
// This is the original corrected 39-mm mechanism, not the R-S-R redesign.
// See --help / --mapping / --self-test. Define FOURARM_NO_MAIN to use as library.
// Masses updated per user; geometry, COM, limits and solver are retained.
// Numeric limits and model-review statuses are intentionally retained.

// Self-contained C++11 core. Generated model data functions are defined below
// this header in the distributable single-file program.
#ifndef FOURARM_SOLVER_CORE_HPP
#define FOURARM_SOLVER_CORE_HPP
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace fourarm {
static const double kPi = 3.141592653589793238462643383279502884;
static const double kLengthScale = 0.21;
static const double kPositionTolerance = 2e-5;
static const double kAngleTolerance = 1e-4;
static const double kJointTolerance = 1e-6;
static const double kRankRelativeTolerance = 1e-4;
inline double nanValue() { return std::numeric_limits<double>::quiet_NaN(); }
inline double radians(double d) { return d * kPi / 180.0; }
inline double degrees(double r) { return r * 180.0 / kPi; }

struct Vec3 {
    double x, y, z;
    Vec3() : x(0), y(0), z(0) {}
    Vec3(double a, double b, double c) : x(a), y(b), z(c) {}
    double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};
inline Vec3 operator+(const Vec3& a, const Vec3& b) { return Vec3(a.x+b.x,a.y+b.y,a.z+b.z); }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return Vec3(a.x-b.x,a.y-b.y,a.z-b.z); }
inline Vec3 operator*(const Vec3& a, double s) { return Vec3(a.x*s,a.y*s,a.z*s); }
inline Vec3 operator*(double s, const Vec3& a) { return a*s; }
inline Vec3 operator/(const Vec3& a, double s) { return a*(1.0/s); }
inline double dot(const Vec3& a, const Vec3& b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);
}
inline double norm(const Vec3& v) { return std::sqrt(dot(v,v)); }
inline Vec3 normalized(const Vec3& v) {
    const double n = norm(v);
    if (!(n > 0) || !std::isfinite(n)) throw std::runtime_error("Invalid model axis.");
    return v/n;
}

struct Mat3 {
    double a[3][3];
    Mat3() { for (int i=0;i<3;++i) for (int j=0;j<3;++j) a[i][j]=(i==j?1.0:0.0); }
    double* operator[](int i) { return a[i]; }
    const double* operator[](int i) const { return a[i]; }
    Vec3 column(int i) const { return Vec3(a[0][i],a[1][i],a[2][i]); }
};
inline Vec3 operator*(const Mat3& A,const Vec3& v) {
    return Vec3(A[0][0]*v.x+A[0][1]*v.y+A[0][2]*v.z,
                A[1][0]*v.x+A[1][1]*v.y+A[1][2]*v.z,
                A[2][0]*v.x+A[2][1]*v.y+A[2][2]*v.z);
}
inline Mat3 operator*(const Mat3& A,const Mat3& B) {
    Mat3 C;
    for(int i=0;i<3;++i) for(int j=0;j<3;++j) {
        C[i][j]=0;
        for(int k=0;k<3;++k) C[i][j]+=A[i][k]*B[k][j];
    }
    return C;
}
inline Mat3 transpose(const Mat3& A) {
    Mat3 T;
    for(int i=0;i<3;++i) for(int j=0;j<3;++j) T[i][j]=A[j][i];
    return T;
}
inline Mat3 axisRotation(const Vec3& axis,double q) {
    const Vec3 a=normalized(axis); const double c=std::cos(q),s=std::sin(q),t=1-c;
    Mat3 R;
    R[0][0]=c+a.x*a.x*t; R[0][1]=a.x*a.y*t-a.z*s; R[0][2]=a.x*a.z*t+a.y*s;
    R[1][0]=a.y*a.x*t+a.z*s; R[1][1]=c+a.y*a.y*t; R[1][2]=a.y*a.z*t-a.x*s;
    R[2][0]=a.z*a.x*t-a.y*s; R[2][1]=a.z*a.y*t+a.x*s; R[2][2]=c+a.z*a.z*t;
    return R;
}
inline Mat3 rpyRotation(const Vec3& v) {
    return axisRotation(Vec3(0,0,1),v.z)*axisRotation(Vec3(0,1,0),v.y)*axisRotation(Vec3(1,0,0),v.x);
}
struct Transform {
    Mat3 R; Vec3 p;
    Transform() {}
    Transform(const Mat3& r,const Vec3& t) : R(r),p(t) {}
};
inline Transform operator*(const Transform& A,const Transform& B) { return Transform(A.R*B.R,A.p+A.R*B.p); }
inline Transform inverse(const Transform& T) { const Mat3 R=transpose(T.R); return Transform(R,R*(T.p*(-1))); }
inline Vec3 point(const Transform& T,const Vec3& p) { return T.p+T.R*p; }

struct Matrix {
    int rows, cols;
    std::vector<double> values;
    Matrix(int r=0,int c=0,double fill=0.0) : rows(r),cols(c),values(static_cast<std::size_t>(r*c),fill) {}
    double& operator()(int i,int j) { return values[static_cast<std::size_t>(i*cols+j)]; }
    double operator()(int i,int j) const { return values[static_cast<std::size_t>(i*cols+j)]; }
    static Matrix identity(int n) { Matrix I(n,n); for(int i=0;i<n;++i) I(i,i)=1; return I; }
};
inline double norm(const std::vector<double>& v) { double s=0; for(std::size_t i=0;i<v.size();++i) s+=v[i]*v[i]; return std::sqrt(s); }

// One-sided Jacobi SVD: B = A*V; columns of B become orthogonal.
// This does not form A^T A, preserving the small singular values used by the
// original rounded-geometry rank test. Full V is returned even for wide A.
struct SVD { Matrix U,V; std::vector<double> singular; bool converged; };
inline SVD jacobiSVD(const Matrix& input) {
    Matrix B=input,V=Matrix::identity(input.cols);
    double frobenius2=0;
    for(std::size_t i=0;i<B.values.size();++i) frobenius2+=B.values[i]*B.values[i];
    const double eps=std::numeric_limits<double>::epsilon();
    const double negligible2=frobenius2*eps*eps;
    bool converged=false;
    for(int sweep=0;sweep<160;++sweep) {
        bool changed=false;
        for(int p=0;p<input.cols-1;++p) for(int q=p+1;q<input.cols;++q) {
            double alpha=0,beta=0,gamma=0;
            for(int i=0;i<input.rows;++i) {
                alpha+=B(i,p)*B(i,p); beta+=B(i,q)*B(i,q); gamma+=B(i,p)*B(i,q);
            }
            // Sub-machine-precision columns are already numerical null modes.
            if(alpha<=negligible2 || beta<=negligible2) continue;
            if(std::abs(gamma)<=8*eps*std::sqrt(alpha)*std::sqrt(beta)) continue;
            const double zeta=(beta-alpha)/(2*gamma);
            const double t=(zeta>=0?1.0:-1.0)/(std::abs(zeta)+std::hypot(1.0,zeta));
            const double c=1/std::sqrt(1+t*t),s=c*t;
            for(int i=0;i<input.rows;++i) {
                const double bp=B(i,p),bq=B(i,q);
                B(i,p)=c*bp-s*bq; B(i,q)=s*bp+c*bq;
            }
            for(int i=0;i<input.cols;++i) {
                const double vp=V(i,p),vq=V(i,q);
                V(i,p)=c*vp-s*vq; V(i,q)=s*vp+c*vq;
            }
            changed=true;
        }
        if(!changed) { converged=true; break; }
    }
    std::vector<double> raw(input.cols,0);
    std::vector<int> order(input.cols);
    for(int j=0;j<input.cols;++j) {
        order[j]=j;
        for(int i=0;i<input.rows;++i) raw[j]=std::hypot(raw[j],B(i,j));
    }
    std::stable_sort(order.begin(),order.end(),[&](int a,int b){return raw[a]>raw[b];});
    SVD out; out.U=Matrix(input.rows,input.cols);out.V=Matrix(input.cols,input.cols);
    out.singular.resize(input.cols);out.converged=converged;
    for(int j=0;j<input.cols;++j) {
        const int source=order[j];out.singular[j]=raw[source];
        for(int i=0;i<input.cols;++i) out.V(i,j)=V(i,source);
        if(raw[source]>0) for(int i=0;i<input.rows;++i) out.U(i,j)=B(i,source)/raw[source];
    }
    return out;
}

// Small dense solve with partial pivoting, used only for the damped passive
// Gauss-Newton step. Static minimum-norm allocation uses SVD instead.
inline bool linearSolve(Matrix A,std::vector<double> b,std::vector<double>& x) {
    const int n=A.rows;
    if(A.cols!=n || static_cast<int>(b.size())!=n) return false;
    double scale=0;
    for(std::size_t i=0;i<A.values.size();++i) scale=std::max(scale,std::abs(A.values[i]));
    if(!(scale>0) || !std::isfinite(scale)) return false;
    for(int k=0;k<n;++k) {
        int pivot=k;
        for(int i=k+1;i<n;++i) if(std::abs(A(i,k))>std::abs(A(pivot,k))) pivot=i;
        if(std::abs(A(pivot,k))<=std::numeric_limits<double>::epsilon()*scale*0.1) return false;
        if(pivot!=k) { for(int j=k;j<n;++j) std::swap(A(k,j),A(pivot,j)); std::swap(b[k],b[pivot]); }
        for(int i=k+1;i<n;++i) {
            const double mult=A(i,k)/A(k,k);A(i,k)=0;
            for(int j=k+1;j<n;++j) A(i,j)-=mult*A(k,j);
            b[i]-=mult*b[k];
        }
    }
    x.assign(n,0);
    for(int i=n-1;i>=0;--i) {
        double rhs=b[i];for(int j=i+1;j<n;++j) rhs-=A(i,j)*x[j];
        x[i]=rhs/A(i,i);if(!std::isfinite(x[i])) return false;
    }
    return true;
}

struct Link { const char* name; double mass; Vec3 com; };
struct Joint { const char* name;int parent,child,qIndex;Vec3 xyz,rpy,axis;double lower,upper; };
struct ClosureInput { int a,b;Vec3 O,X,Z; };
std::vector<Link> embeddedLinks();
std::vector<Joint> embeddedJoints();
std::vector<ClosureInput> embeddedClosures();
std::vector<std::array<double,13> > embeddedSeeds();

struct State {
    bool initialized;
    std::array<double,13> q;
    State() : initialized(false) { q.fill(0); }
};
struct Result {
    bool valid, modelRequiresReview;
    std::string status;
    std::array<double,13> qRad;
    std::array<double,4> inputAnglesDeg,holdingOutputNm,holdingMotorNm,loadMotorNm,terminalAnglesRad;
    int localDOF,attempts,iterations;
    double maxPositionM,maxAngleRad,staticResidual,constraintTangentResidual;
    std::vector<double> constraintSingularValues;
    Result() : valid(false),modelRequiresReview(true),status("UNINITIALIZED"),localDOF(-1),attempts(0),iterations(0),
               maxPositionM(nanValue()),maxAngleRad(nanValue()),staticResidual(nanValue()),constraintTangentResidual(nanValue()) {
        qRad.fill(nanValue());inputAnglesDeg.fill(nanValue());terminalAnglesRad.fill(nanValue());
        holdingOutputNm.fill(nanValue());holdingMotorNm.fill(nanValue());loadMotorNm.fill(nanValue());
    }
};

class Solver {
    struct Closure { int a,b;Transform localA,localB; };
    struct Kinematics {
        std::vector<Transform> T;
        std::array<Vec3,13> axis,origin;
    };
    struct ClosureValues {
        Matrix C;
        std::vector<double> residual;
        double maxPosition,maxAngle;
        ClosureValues() : C(18,13),residual(18,0),maxPosition(0),maxAngle(0) {}
    };
    std::vector<Link> links_;
    std::vector<Joint> joints_;
    std::vector<Transform> fixed_;
    std::vector<Closure> closures_;
    std::vector<int> order_;
    std::vector<std::array<bool,13> > ancestors_;
    std::array<double,13> lower_,upper_;
    std::vector<std::array<double,13> > seeds_;
    std::array<int,4> motors_;
    std::vector<int> passive_;
    int maxIterations_;

    Kinematics forward(const std::array<double,13>& q) const {
        Kinematics k;k.T.resize(links_.size());
        for(std::size_t oi=0;oi<order_.size();++oi) {
            const int ji=order_[oi];const Joint& j=joints_[ji];
            Transform H=k.T[j.parent]*fixed_[ji];
            if(j.qIndex>=0) {
                k.axis[j.qIndex]=H.R*j.axis;k.origin[j.qIndex]=H.p;
                H=H*Transform(axisRotation(j.axis,q[j.qIndex]),Vec3());
            }
            k.T[j.child]=H;
        }
        return k;
    }
    void jacobianColumn(int link,const Vec3& p,int j,const Kinematics& k,Vec3& v,Vec3& w) const {
        v=Vec3();w=Vec3();
        if(ancestors_[link][j]) { w=k.axis[j];v=cross(w,p-k.origin[j]); }
    }
    ClosureValues constraints(const Kinematics& k) const {
        ClosureValues d;
        for(std::size_t ci=0;ci<closures_.size();++ci) {
            const Closure& c=closures_[ci];const Transform A=k.T[c.a]*c.localA,B=k.T[c.b]*c.localB;
            const Vec3 za=A.R.column(2),zb=B.R.column(2),ep=A.p-B.p,ez=za-zb;
            d.maxPosition=std::max(d.maxPosition,norm(ep));
            d.maxAngle=std::max(d.maxAngle,std::atan2(norm(cross(za,zb)),dot(za,zb)));
            const int r=static_cast<int>(ci)*6;
            for(int v=0;v<3;++v) { d.residual[r+v]=ep[v]/kLengthScale;d.residual[r+3+v]=ez[v]; }
            for(int j=0;j<13;++j) {
                Vec3 va,wa,vb,wb;jacobianColumn(c.a,A.p,j,k,va,wa);jacobianColumn(c.b,B.p,j,k,vb,wb);
                const Vec3 dp=(va-vb)/kLengthScale,dz=cross(wa,za)-cross(wb,zb);
                for(int v=0;v<3;++v) { d.C(r+v,j)=dp[v];d.C(r+3+v,j)=dz[v]; }
            }
        }
        return d;
    }
    bool finiteAngles(const std::array<double,4>& theta) const {
        for(int i=0;i<4;++i) if(!std::isfinite(theta[i])) return false;
        return true;
    }
    Result reject(const Result& diagnostic,const std::string& status) const {
        Result r=diagnostic;r.valid=false;r.status=status;
        r.holdingOutputNm.fill(nanValue());r.holdingMotorNm.fill(nanValue());r.loadMotorNm.fill(nanValue());
        return r;
    }
public:
    explicit Solver(int maxIterations=100) : links_(embeddedLinks()),joints_(embeddedJoints()),seeds_(embeddedSeeds()),maxIterations_(maxIterations) {
        motors_={{0,4,7,10}};
        if(links_.empty() || maxIterations_<1 || maxIterations_>1000) throw std::runtime_error("Invalid model or solver settings.");
        ancestors_.resize(links_.size());for(std::size_t i=0;i<ancestors_.size();++i) ancestors_[i].fill(false);
        lower_.fill(-std::numeric_limits<double>::infinity());upper_.fill(std::numeric_limits<double>::infinity());
        std::vector<bool> known(links_.size(),false),done(joints_.size(),false);known[0]=true;
        fixed_.resize(joints_.size());
        for(std::size_t i=0;i<joints_.size();++i) {
            Joint& j=joints_[i];j.axis=normalized(j.axis);fixed_[i]=Transform(rpyRotation(j.rpy),j.xyz);
            if(j.parent<0 || j.child<0 || j.parent>=static_cast<int>(links_.size()) || j.child>=static_cast<int>(links_.size()) || j.qIndex>=13)
                throw std::runtime_error("Invalid embedded joint indices.");
        }
        while(order_.size()<joints_.size()) {
            bool progress=false;
            for(std::size_t i=0;i<joints_.size();++i) if(!done[i] && known[joints_[i].parent]) {
                const Joint& j=joints_[i];
                if(known[j.child]) throw std::runtime_error("Embedded model is not a tree.");
                ancestors_[j.child]=ancestors_[j.parent];
                if(j.qIndex>=0) { ancestors_[j.child][j.qIndex]=true;lower_[j.qIndex]=j.lower;upper_[j.qIndex]=j.upper; }
                known[j.child]=true;done[i]=true;order_.push_back(static_cast<int>(i));progress=true;
            }
            if(!progress) throw std::runtime_error("Embedded model is disconnected.");
        }
        for(int i=0;i<4;++i) { lower_[motors_[i]]=radians(-14);upper_[motors_[i]]=radians(60); }
        for(int j=0;j<13;++j) if(std::find(motors_.begin(),motors_.end(),j)==motors_.end()) passive_.push_back(j);
        std::array<double,13> zero;zero.fill(0);const Kinematics k=forward(zero);
        const std::vector<ClosureInput> input=embeddedClosures();
        if(input.size()!=3) throw std::runtime_error("Expected exactly three loop closures.");
        for(std::size_t i=0;i<input.size();++i) {
            const ClosureInput& c=input[i];const Vec3 z=normalized(c.Z-c.O);
            const Vec3 x=normalized((c.X-c.O)-z*dot(z,c.X-c.O)),y=cross(z,x);
            Mat3 R;for(int a=0;a<3;++a){R[a][0]=x[a];R[a][1]=y[a];R[a][2]=z[a];}
            const Transform H(R,c.O);Closure cc;cc.a=c.a;cc.b=c.b;
            cc.localA=inverse(k.T[c.a])*H;cc.localB=inverse(k.T[c.b])*H;closures_.push_back(cc);
        }
        if(seeds_.empty()) seeds_.push_back(zero);
    }

    // Evaluate a complete 13-angle assembly without altering any coordinate.
    // Used for regression and for explicit known-assembly initialization.
    Result evaluate(const std::array<double,13>& q) const {
        Result r;r.qRad=q;r.attempts=1;
        for(int i=0;i<4;++i) r.inputAnglesDeg[i]=degrees(q[motors_[i]]);
        for(int j=0;j<13;++j) if(!std::isfinite(q[j])) return reject(r,"INVALID_ASSEMBLY_STATE");
        const Kinematics k=forward(q);const ClosureValues d=constraints(k);
        r.maxPositionM=d.maxPosition;r.maxAngleRad=d.maxAngle;
        if(d.maxPosition>kPositionTolerance || d.maxAngle>kAngleTolerance) return reject(r,"NO_ACCEPTED_CLOSED_POSE");
        for(int j=0;j<13;++j) if(q[j]<lower_[j]-kJointTolerance || q[j]>upper_[j]+kJointTolerance) return reject(r,"JOINT_LIMIT");
        r.terminalAnglesRad[0]=q[3];
        for(std::size_t i=0;i<closures_.size();++i) {
            const Closure& c=closures_[i];const Transform A=k.T[c.a]*c.localA,B=k.T[c.b]*c.localB;
            const Mat3 relative=transpose(A.R)*B.R;
            r.terminalAnglesRad[i+1]=std::atan2(relative[1][0],relative[0][0]);
        }
        for(int i=0;i<4;++i) if(std::abs(r.terminalAnglesRad[i])>radians(15)+kJointTolerance) return reject(r,"TERMINAL_JOINT_LIMIT");
        const SVD sc=jacobiSVD(d.C);
        if(!sc.converged) return reject(r,"SVD_DID_NOT_CONVERGE");
        r.constraintSingularValues=sc.singular;
        int rank=0;const double cutoff=kRankRelativeTolerance*sc.singular[0];
        for(int j=0;j<13;++j) if(sc.singular[j]>cutoff) ++rank;
        const int dof=13-rank;r.localDOF=dof;r.modelRequiresReview=(dof!=3);
        if(dof==0) return reject(r,"LOCKED_MODEL");
        if(dof>4) return reject(r,"UNDERACTUATED");
        Matrix Z(13,dof);double tangent2=0;
        for(int j=0;j<dof;++j) {
            for(int i=0;i<13;++i) Z(i,j)=sc.V(i,rank+j);
            for(int row=0;row<d.C.rows;++row) {
                double value=0;for(int i=0;i<13;++i)value+=d.C(row,i)*Z(i,j);
                tangent2+=value*value;
            }
        }
        r.constraintTangentResidual=std::sqrt(tangent2);
        std::array<double,13> Q;Q.fill(0);
        const Vec3 gravity(0,0,-9.81);
        for(std::size_t li=1;li<links_.size();++li) {
            const Vec3 p=point(k.T[li],links_[li].com),force=gravity*links_[li].mass;
            for(int j=0;j<13;++j) if(ancestors_[li][j]) Q[j]+=dot(cross(k.axis[j],p-k.origin[j]),force);
        }
        Matrix A(dof,4);std::vector<double> b(dof,0);
        for(int i=0;i<dof;++i) {
            for(int j=0;j<4;++j) A(i,j)=Z(motors_[j],i);
            for(int j=0;j<13;++j) b[i]-=Z(j,i)*Q[j];
        }
        const SVD sa=jacobiSVD(A);
        if(!sa.converged) return reject(r,"SVD_DID_NOT_CONVERGE");
        const double aTolerance=std::max(dof,4)*std::numeric_limits<double>::epsilon()*std::max(1.0,sa.singular[0]);
        int rankA=0;for(int j=0;j<4;++j) if(sa.singular[j]>aTolerance) ++rankA;
        if(rankA<dof) return reject(r,"UNDERACTUATED");
        std::array<double,4> tau;tau.fill(0);
        for(int mode=0;mode<rankA;++mode) {
            double projection=0;for(int i=0;i<dof;++i) projection+=sa.U(i,mode)*b[i];
                  for(int j=0;j<4;++j) tau[j]+=sa.V(j,mode)*projection/sa.singular[mode];
        }
        std::vector<double> equilibrium(dof,0);
        for(int i=0;i<dof;++i) { equilibrium[i]=-b[i];for(int j=0;j<4;++j) equilibrium[i]+=A(i,j)*tau[j]; }
        r.staticResidual=norm(equilibrium);
        if(!std::isfinite(r.staticResidual) || r.staticResidual>1e-9*(1+norm(b))) return reject(r,"NO_FEASIBLE_TORQUE_ALLOCATION");
        for(int j=0;j<4;++j) {
            if(!std::isfinite(tau[j])) return reject(r,"NONFINITE_TORQUE");
/*乘个系数*/
            tau[j] = tau[j] * 1.17;
/*乘个系数*/
            r.holdingOutputNm[j]=tau[j];r.holdingMotorNm[j]=tau[j]/6.0;r.loadMotorNm[j]=-tau[j]/6.0;
        }
        r.valid=true;r.status=r.modelRequiresReview?"MODEL_REVIEW_REQUIRED_DIAGNOSTIC_ONLY":"IDEAL_STATIC_MODEL_SOLUTION";
        return r;
    }

    // Explicit known-assembly initialization. Never trusts a saved torque;
    // recompute closure, limits, and statics before committing the new state.
    Result initializeKnown(const std::array<double,13>& q,State& state) const {
        Result result=evaluate(q);
        if(result.valid) { state.q=q;state.initialized=true; }
        return result;
    }

    // Hold ALL FOUR measured motor angles exactly. Only nine passive angles
    // are optimized; a failure leaves the supplied state unchanged.
    Result step(const std::array<double,4>& outputDeg,State& state) const {
        Result info;info.inputAnglesDeg=outputDeg;info.attempts=1;
        if(!finiteAngles(outputDeg)) return reject(info,"INVALID_INPUT");
        for(int i=0;i<4;++i) if(outputDeg[i]<-14-1e-10 || outputDeg[i]>60+1e-10) return reject(info,"OUTPUT_MOTOR_LIMIT");
        if(!state.initialized) return reject(info,"ASSEMBLY_STATE_REQUIRED");
        for(int j=0;j<13;++j) if(!std::isfinite(state.q[j]) || state.q[j]<lower_[j]-kJointTolerance || state.q[j]>upper_[j]+kJointTolerance)
            return reject(info,"INVALID_ASSEMBLY_STATE");
        std::array<double,13> q=state.q;
        for(int i=0;i<4;++i) q[motors_[i]]=radians(outputDeg[i]);
        double lambda=1e-5;int iteration=0;
        for(;iteration<=maxIterations_;++iteration) {
            const Kinematics k=forward(q);const ClosureValues d=constraints(k);
            info.maxPositionM=d.maxPosition;info.maxAngleRad=d.maxAngle;info.iterations=iteration;info.qRad=q;
            if(d.maxPosition<=kPositionTolerance && d.maxAngle<=kAngleTolerance) break;
            if(iteration==maxIterations_) return reject(info,"NO_ACCEPTED_CLOSED_POSE");
            const int n=static_cast<int>(passive_.size());Matrix H(n,n);std::vector<double> rhs(n,0),delta;
            for(int i=0;i<n;++i) {
                for(int row=0;row<18;++row) rhs[i]-=d.C(row,passive_[i])*d.residual[row];
                for(int j=0;j<n;++j) for(int row=0;row<18;++row) H(i,j)+=d.C(row,passive_[i])*d.C(row,passive_[j]);
                H(i,i)+=lambda;
            }
            if(!linearSolve(H,rhs,delta)) { lambda=std::min(1e8,lambda*10);continue; }
            const double length=norm(delta);if(length>0.2) for(std::size_t j=0;j<delta.size();++j) delta[j]*=0.2/length;
            bool accepted=false;
            for(int ls=0;ls<=8;++ls) {
                const double fraction=std::ldexp(1.0,-ls);std::array<double,13> trial=q;
                for(int j=0;j<n;++j) { const int index=passive_[j];trial[index]=std::min(upper_[index],std::max(lower_[index],q[index]+fraction*delta[j])); }
                const ClosureValues test=constraints(forward(trial));
                if(norm(test.residual)<norm(d.residual)) { q=trial;lambda=std::max(1e-10,lambda/3);accepted=true;break; }
            }
            if(!accepted) lambda=std::min(1e8,lambda*10);
        }
        Result result=evaluate(q);result.inputAnglesDeg=outputDeg;result.iterations=iteration;result.attempts=1;
        if(result.valid) { state.q=q;state.initialized=true; }
        return result;
    }

    // Cold start: finite search in embedded, checked assembly seeds. It is not
    // a global existence/uniqueness proof. Warm requests retain assembly state.
    Result solve(const std::array<double,4>& outputDeg,State& state) const {
        if(state.initialized) return step(outputDeg,state);
        Result info;info.inputAnglesDeg=outputDeg;
        if(!finiteAngles(outputDeg)) return reject(info,"INVALID_INPUT");
        for(int i=0;i<4;++i) if(outputDeg[i]<-14-1e-10 || outputDeg[i]>60+1e-10) return reject(info,"OUTPUT_MOTOR_LIMIT");
        std::vector<double> distance(seeds_.size(),0);std::vector<std::size_t> order(seeds_.size());
        for(std::size_t i=0;i<seeds_.size();++i) {
            order[i]=i;for(int j=0;j<4;++j) { const double d=degrees(seeds_[i][motors_[j]])-outputDeg[j];distance[i]+=d*d; }
        }
        std::stable_sort(order.begin(),order.end(),[&](std::size_t a,std::size_t b){return distance[a]<distance[b];});
        std::vector<std::size_t> chosen;
        for(std::size_t i=0;i<std::min<std::size_t>(8,order.size());++i) chosen.push_back(order[i]);
        for(std::size_t i=8;i<order.size() && chosen.size()<12;++i) {
            bool separated=true;
            for(std::size_t j=0;j<chosen.size();++j) {
                double d2=0;for(int k=0;k<13;++k) { const double d=seeds_[order[i]][k]-seeds_[chosen[j]][k];d2+=d*d; }
                if(std::sqrt(d2)<=radians(5)) { separated=false;break; }
            }
            if(separated) chosen.push_back(order[i]);
        }
        bool found=false;Result accepted,last;State acceptedState;
        for(std::size_t i=0;i<chosen.size();++i) {
            State trial;trial.initialized=true;trial.q=seeds_[chosen[i]];
            Result candidate=step(outputDeg,trial);candidate.attempts=static_cast<int>(i+1);last=candidate;
            if(!candidate.valid) continue;
            if(!found) { accepted=candidate;acceptedState=trial;found=true; }
            else {
                double maxDifference=0;for(int j=0;j<13;++j) maxDifference=std::max(maxDifference,std::abs(trial.q[j]-acceptedState.q[j]));
                if(maxDifference>radians(0.5)) return reject(candidate,"AMBIGUOUS_ASSEMBLY_PROVIDE_PREVIOUS_STATE");
            }
        }
        if(!found) {
            last.inputAnglesDeg=outputDeg;last.attempts=static_cast<int>(chosen.size());
            return reject(last,"NO_ACCEPTED_CLOSED_POSE_FOUND");
        }
        accepted.attempts=static_cast<int>(chosen.size());state=acceptedState;return accepted;
    }
};
} // namespace fourarm
#endif

namespace fourarm {
std::vector<Link> embeddedLinks() { return {
  {"arm_base_link",25.754000000000001,Vec3(0.030127999999999999,-0.032153000000000001,-0.10390000000000001)},
  {"upper_arm_Link_1",0.30690000000000001,Vec3(0.098588999999999996,-0.0013569000000000001,0.00053976999999999996)},
  {"forearm_Link_1",0.16669999999999999,Vec3(0.083376391673023603,0.00313681983426409,3.0689139562944899e-09)},
  {"cross_Link_1",0.075041999999999998,Vec3(0.0087515220123573507,1.3089383854580899e-08,-5.0976865506591204e-09)},
  {"platform_Link",2.8498320000000001,Vec3(1.8929936991041201e-05,-0.0101635408145846,-0.0060611241495640601)},
  {"platform_axis_frame_1",0,Vec3(0,0,0)},
  {"upper_arm_Link_2",0.30690000000000001,Vec3(0.098589471525723296,-0.00135685834957974,-0.00053977233591630995)},
  {"forearm_Link_2",0.16669999999999999,Vec3(0.083376400207190504,0.0031368051279457901,1.04716693649642e-10)},
  {"cross_Link_2",0.075041999999999998,Vec3(0.0087515220567940793,1.41126586944429e-08,-5.0894947978275001e-09)},
  {"upper_arm_Link_3",0.30690000000000001,Vec3(0.098589472431074798,-0.00135686891772174,0.00053976941547934098)},
  {"forearm_Link_3",0.16669999999999999,Vec3(0.083376399263458606,0.0031368051926259602,3.6419797178055501e-09)},
  {"cross_Link_3",0.075041999999999998,Vec3(0.0087515220123635107,-1.30893839656032e-08,5.0976095566923602e-09)},
  {"upper_arm_Link_4",0.30690000000000001,Vec3(0.098589476111765897,-0.0013568593280038901,-0.00053977251776357604)},
  {"forearm_Link_4",0.16669999999999999,Vec3(0.083376391942039593,0.0031368195374196898,1.05701380981316e-09)},
  {"cross_Link_4",0.075041999999999998,Vec3(0.0087515220567941903,-1.41126587083207e-08,5.0894700953651997e-09)},
  {"roll_arm_Link",0,Vec3(0,0,0)},
}; }
std::vector<Joint> embeddedJoints() { return {
  {"motor_joint_1",0,1,0,Vec3(-0.10682,0.0035331999999999998,0.43558999999999998),Vec3(0.79039000000000004,0.69211,-1.1348),Vec3(0,0,1),0,1.0535000000000001},
  {"elow_joint_1",1,2,1,Vec3(0.20999999999999999,0,0),Vec3(3.1415999999999999,0,2.8384),Vec3(0,0,1),0,1.58842415224},
  {"cross_joint_1",2,3,2,Vec3(0.20999999999999999,0,0),Vec3(3.1415999999999999,0,1.1057999999999999),Vec3(0,0,1),-0.78539999999999999,1.1041000000000001},
  {"platform_joint",3,5,3,Vec3(0.039000258205670435,-0.23999999999999999,0),Vec3(1.5708,0.78539999999999999,1.5708),Vec3(-0.70711000000000002,-0.70711000000000002,0),-0.26179999999999998,0.26179999999999998},
  {"platform_frame_restore",5,4,-1,Vec3(-3.6362137888693362e-08,1.5061651549834938e-08,0.013999741794274238),Vec3(0,0,0),Vec3(0,0,1),-std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()},
  {"motor_joint_2",0,6,4,Vec3(0.12912000000000001,0.0035331999999999998,0.15440000000000001),Vec3(0.92691999999999997,-0.44563999999999998,-2.2574000000000001),Vec3(0,0,1),0,1.0535000000000001},
  {"elbow_joint_2",6,7,5,Vec3(0.20999999999999999,0,0),Vec3(3.1415999999999999,0,2.8384),Vec3(0,0,1),0,1.58842415224},
  {"cross_joint_2",7,8,6,Vec3(0.20999999999999999,0,0),Vec3(-3.1415999999999999,0,1.1057999999999999),Vec3(0,0,1),-0.78539999999999999,1.1041000000000001},
  {"motor_joint_3",0,9,7,Vec3(0.12912000000000001,-0.36353000000000002,0.15440999999999999),Vec3(2.2147000000000001,-0.44563999999999998,2.2574000000000001),Vec3(0,0,1),0,1.0535000000000001},
  {"elbow_joint_3",9,10,8,Vec3(0.210000005040478,0,0),Vec3(-3.14159265358979,0,2.8384010272302098),Vec3(0,0,1),0,1.58842415224},
  {"cross_joint_3",10,11,9,Vec3(0.21000000000998401,0,0),Vec3(3.14159265358925,0,1.1057834019586901),Vec3(0,0,1),-0.78539999999999999,1.1041000000000001},
  {"motor_joint_4",0,12,10,Vec3(-0.10682,-0.36353000000000002,0.43558999999999998),Vec3(2.3512,0.69211,1.1348),Vec3(0,0,1),0,1.0535000000000001},
  {"elbow_joint_4",12,13,11,Vec3(0.21000000504046601,0,0),Vec3(3.14159265358979,0,2.8384007749588802),Vec3(0,0,1),0,1.58842415224},
  {"cross_joint_4",13,14,12,Vec3(0.21000000001001501,0,0),Vec3(-3.14159265358979,0,1.1057807749433399),Vec3(0,0,1),-0.78539999999999999,1.1041000000000001},
  {"roll_joint",0,15,-1,Vec3(-0.028615958689855898,0.27300000000002,0.32699999998851198),Vec3(1.5707963267949201,0,0),Vec3(0,0,1),-std::numeric_limits<double>::infinity(),std::numeric_limits<double>::infinity()},
}; }
std::vector<ClosureInput> embeddedClosures() { return {
  {8,4,Vec3(0.19633029999999999,-0.0102945,0.2288501),Vec3(0.20705490000000001,-0.0102945,0.23784910000000001),Vec3(0.19178510000000001,-0.017365600000000002,0.2342668)},
  {11,4,Vec3(0.19633029999999999,-0.34970580000000001,0.2288501),Vec3(0.20705490000000001,-0.34970580000000001,0.23784910000000001),Vec3(0.19042150000000002,-0.34051340000000002,0.23589179999999998)},
  {14,4,Vec3(-0.0218391,-0.34970580000000001,0.48885420000000002),Vec3(-0.011114499999999999,-0.34970580000000001,0.49785320000000005),Vec3(-0.015930300000000001,-0.34051340000000002,0.48181240000000003)},
}; }
std::vector<std::array<double,13> > embeddedSeeds() { return {
  {{0,0,0,0,0,0,0,0,0,0,0,0,0}},
  {{1.573770205400146e-05,2.3782580096955074e-05,1.1865509191947794e-05,0.00010989285435687802,0.00023587815546336947,0.00013253981016891144,-0.00021351369987300696,8.2594136065853587e-06,1.7058251029530077e-05,6.3319537763024904e-06,-0.00018863116588713742,0,0.00026563984062935581}},
  {{0.0002410256635324792,0.00011810688325913919,-0.00021683209086435589,-5.3955741763677967e-08,1.0363962616964544e-05,9.8690985395700176e-06,-1.7617462278761335e-06,-0.00018492842429515061,0,0.00023491656741024235,1.0361180137153254e-05,9.912743027160801e-06,-1.7825478614889533e-06}},
  {{2.4251802661653162e-05,2.4006742741681869e-05,4.3270748311570224e-06,-0.0001124972807747093,-0.00018375634383821214,0,0.00025041296829961024,1.7131347785012895e-05,1.9612847080135248e-05,-1.2749294213836919e-06,0.00024529666517157986,0.0001377361589551034,-0.00022147578189108416}},
  {{0.097348059268149156,0.072212038148228713,-0.025136021218753558,4.7332212444286258e-07,0.097342332932330522,0.072212627334474311,-0.025129705984686172,0.097343517666951457,0.072212515688644285,-0.025131002683203254,0.097349232815382644,0.072211925136466085,-0.025137308946897498}},
  {{0.048466708245917166,0.044625352028793606,0.020838800846038081,1.3651362898631081e-07,0.095753320415009571,0.070866418576546103,-0.02488661905064591,0.13729139842038163,0.097824869507523851,-0.064146703557010035,0.09575943413604554,0.070866205780751909,-0.024893343120496545}},
  {{-0.007681695706231755,0.018018470440886836,0.075045455043803042,-3.8796821730709777e-07,0.094207145105465073,0.069562094712673744,-0.024644398228811093,0.17274175048805029,0.12403521765887703,-0.098051836148343799,0.094212802642992255,0.069562552148726559,-0.024650565599653399}},
  {{-0.052314379662709826,2.8714827216701818e-05,0.11901398067409777,-8.8074593937732425e-07,0.093146837269398999,0.068670839870182576,-0.024475036616424386,0.19534939203764742,0.14276254285506362,-0.11925772718181921,0.093152406644418276,0.068671865810696106,-0.024481045552459908}},
  {{0.095757951258112442,0.070865951468066846,-0.024891890541413213,0.024680624190946385,0.13729046785743176,0.097825621418111824,-0.06414502049452607,0.095754733643580475,0.070866485359309575,-0.024888453741974011,0.048470449867430918,0.044624940253118694,0.020834622853639656}},
  {{0.094210549652038428,0.069561658389773517,-0.024648481359577052,0.049345749792480541,0.17274104356218298,0.12403664548470779,-0.098049700447402799,0.094209240838280098,0.069562622533673873,-0.02464719673834154,-0.0076752737213219785,0.018017694567289091,0.075038226178508319}},
  {{0.093143510023860579,0.068665480026602749,-0.024477300215617004,0.066767561524454289,0.19546941946518656,0.14286915388306259,-0.11936736315069268,0.093143853877092411,0.068666958927780963,-0.024477830080672242,-0.052567979276622524,0,0.11926468680911255}},
  {{0.14021828840168113,0.10058247140910952,-0.064315985100060855,6.4529996539091001e-07,0.098972119743859971,0.073599405920842131,-0.025372909828571402,0.052067494347455674,0.04732675215263122,0.019939404794089306,0.098980078706825098,0.073598397586991104,-0.025381651759599874}},
  {{0.17812460687131312,0.12959160523010665,-0.097878305103541743,6.8209165423215289e-07,0.10063992526672512,0.075024855979592034,-0.025615389065149926,0.00050242784325836001,0.023335868051489291,0.072178717921692725,0.10064914080209018,0.075023698854574591,-0.025625454038900056}},
  {{0.21189973806634069,0.15911632453179744,-0.12676388365906979,6.0768796747682322e-07,0.10234326465700097,0.076487273358941468,-0.025856373638586502,-0.058473657389098849,0.00044236282299396314,0.13289645916477821,0.10235387742304565,0.076486101239399501,-0.025867889263678379}},
  {{0.21264927498977473,0.15981456119347778,-0.1273921132933834,6.0712348598630977e-07,0.1023834995691303,0.076521897793876456,-0.025861987208295877,-0.059947403083953701,0,0.13442828439339077,0.10239413827363986,0.07652072166515328,-0.02587353027039151}},
  {{0.098978734541376359,0.073598604176921184,-0.025380047690189221,-0.024679688311823517,0.052065924499116879,0.047326252816953726,0.019940475361876743,0.098973555494226442,0.073599388506152233,-0.025374129512473767,0.14021750838434816,0.10058259068253711,-0.064315105457361493}},
  {{0.10064720829093134,0.075023714893580007,-0.025623134785386029,-0.049344817252213173,0.00050029646635190664,0.023334768822629002,0.072179749870632054,0.1006419730150909,0.075025184600144429,-0.025616883113350152,0.17812195391246904,0.12959189412447028,-0.097875378756623416}},
  {{0.10235097947716751,0.076485673893515793,-0.025864488102726998,-0.073979977442570455,-0.058476556630660342,0.00044069552100957734,0.13289769066302012,0.10234626725344995,0.076488181243400927,-0.025858472380799392,0.21189543235668962,0.15911674152443939,-0.12675917316885152}},
  {{0.1023912567709627,0.076520290152479145,-0.02587013673548786,-0.074556904639413474,-0.05995028557916416,0,0.13442947376092296,0.10238650615131305,0.076522830435004741,-0.02586407022693259,0.2126448152661661,0.15981499121175538,-0.12738721715186424}},
  {{0.17566574930563209,0.1458911532473568,-0.029774587167566723,7.0191605193328874e-07,0.17565645964266255,0.14589212499116741,-0.029764373595645814,0.17565824575552494,0.14589197328878345,-0.029766311749448229,0.17566771484691712,0.14589095447217243,-0.029776782376904135}},
  {{0.13520935095288678,0.11754504598998013,0.0070158623709344406,5.0905509897212096e-07,0.1743755615845767,0.14452854419168956,-0.029846773269047319,0.20954959807948922,0.17210878563280801,-0.062120991581454087,0.17438617774802936,0.14452777183977475,-0.029858482059817518}},
  {{0.089816803555787764,0.089988026937592072,0.049516536145465431,1.819949267132742e-07,0.17308503843455411,0.14320111040377909,-0.029883363121839302,0.24016725095152694,0.19883790905240817,-0.090674664604884353,0.17309521523076293,0.14320088257028024,-0.029894560562488549}},
  {{0.038656620759611675,0.06338810466064719,0.098711974040708,-3.0404848334979144e-07,0.17183366649844289,0.14191775674741575,-0.029914946642075457,0.2679844235272188,0.2260010131755594,-0.11596390890100983,0.1718436639419082,0.14191823697096664,-0.029925883175636058}},
  {{-0.019288429403196174,0.037945113458911252,0.15580443979338598,-9.609354861540365e-07,0.17062305479394788,0.14067980481261644,-0.029941819178239196,0.29336742657014253,0.25352662904104761,-0.13841170159733085,0.17063316509565593,0.1406811337640253,-0.029952784682417063}},
  {{-0.085159812603921831,0.013905336177086367,0.22216709506101917,-1.7942596703697432e-06,0.16945467090815003,0.13948843631252134,-0.029964284752691403,0.31662909584154275,0.28135320831631672,-0.15837783988441986,0.16946521585134758,0.13949070629632107,-0.029975610957359552}},
  {{-0.12998068289894416,0,0.26808790664458726,-2.4334042470757634e-06,0.1687601755509941,0.13878308193156108,-0.029975702866172956,0.3299623160464667,0.29854974197976836,-0.16952997580610885,0.16877114522377773,0.13878596459439987,-0.02998743954246047}},
  {{0.17438415908759949,0.14452763335228597,-0.029856409157037009,0.024680857734535423,0.20954809014176839,0.17210962134575181,-0.062118647050359042,0.17437756248262098,0.14452853173800911,-0.029849243534772453,0.13521327979097006,0.1175446301675095,0.0070115013672340659}},
  {{0.17309258328739224,0.14320015475291176,-0.029892003397260725,0.049346000395667743,0.24016599035353384,0.1988394349392496,-0.09067187691205339,0.17308760502311507,0.14320153213688369,-0.029886666556264617,0.089823019804426488,0.089987312932882438,0.049509585915291039}},
  {{0.17184004793422322,0.14191666499422859,-0.029922468794282314,0.073981175048137074,0.26798338535801314,0.22600325894312329,-0.11596062343845047,0.17183716886866757,0.1419188772478272,-0.029919422661206698,0.038665358226749068,0.063387022108832763,0.09870212974564771}},
  {{0.17062821270520523,0.14067850394956541,-0.029948141324617254,0.098571579166429765,0.29336660764947303,0.25352963610403573,-0.13840787377834429,0.17062786783227094,0.14068187132740614,-0.029947805284707529,-0.019276933056237736,0.037943584846547369,0.15579138553685065}},
  {{0.16945860682661262,0.13948686938593324,-0.029969372657962026,0.12310262589272623,0.31662851466766473,0.28135703669893813,-0.15837342818560965,0.16946117303434363,0.13949166775572694,-0.02997211207887604,-0.085145330478350753,0.013903279018964468,0.22215052082686401}},
  {{0.1687706899758887,0.13879253691041224,-0.029975182027730262,0.13819715745441855,0.33005058734473441,0.29866364991573546,-0.16958477748714851,0.16877641217364409,0.13879457107620996,-0.02998494103641109,-0.13022858738389237,0,0.26837175546618403}},
  {{0.21206406385424292,0.17490976101811637,-0.061834475554605965,7.503909783070714e-07,0.17706698089184383,0.14730968870571717,-0.029757461166777001,0.13812993202453366,0.12030253353044439,0.0068527604654911329,0.17707911291895834,0.1473083215731211,-0.029770789054782722}},
  {{0.24489144520565542,0.20447546676910561,-0.089761297977701562,7.0067344064519804e-07,0.17846406031815962,0.1487601089434559,-0.029704226306763015,0.096251601605947104,0.095440827567783118,0.04853452915674332,0.17847719150695793,0.14875866440366339,-0.029718584076027128}},
  {{0.27471152229978069,0.23450196621078864,-0.11419005593866664,5.6206064658078885e-07,0.17989267470859216,0.15024803657040517,-0.029644965806036701,0.049411105344256759,0.071452265252556518,0.096021640408004191,0.17990691210496731,0.15024663144176209,-0.029660448443597161}},
  {{0.30195705624122376,0.26491231127043363,-0.13561565658471197,3.5248755558544458e-07,0.18135068803978349,0.15177154788399264,-0.029579479419593591,-0.0031251409485578566,0.048503997426492917,0.15020002721942449,0.18136609891123961,0.15177027231806636,-0.029596144457136778}},
  {{0.32698923668998542,0.2956409703728084,-0.15445023496822702,8.8690100999152257e-08,0.18283589799005326,0.15332862735251218,-0.02950759254009707,-0.06214536038610214,0.026795734111776395,0.21204303665240637,0.18285251222073995,0.15332754434207188,-0.029525462736212191}},
  {{0.35011030508417618,0.32663155591217452,-0.17103811799035198,-2.1424076848515413e-07,0.18434604958430045,0.15491717920153336,-0.029429157474372639,-0.12844420295728173,0.0065644837919651431,0.28256802529831759,0.18436386349058548,0.15491632591254983,-0.029448224656566171}},
  {{0.35774929267532096,0.33745797623974072,-0.17633360640660756,-3.2306173796840015e-07,0.18487647852106745,0.15547641717675487,-0.02940033723952297,-0.15331877921520892,0,0.30929022131998135,0.18489469399998582,0.1554756411220099,-0.029419805162216369}},
  {{0.17707720870315594,0.14730853260356594,-0.029768597432138146,-0.024679476693441525,0.13812778024334615,0.12030206841463609,0.0068544473944664452,0.17706892069615887,0.14730962450747917,-0.029759254714118642,0.21206405484243135,0.17490977196629975,-0.061834468910914792}},
  {{0.17847481416062816,0.14875863441327739,-0.029715827017367118,-0.049344620705725033,0.096248974168373552,0.095439740509900922,0.048536069505280999,0.17846645862833868,0.14876040679180733,-0.029706140655342456,0.24488975967144011,0.20447561545452378,-0.089759474519055971}},
  {{0.17990374983142554,0.15024610848507411,-0.029656827603699979,-0.07397979820315996,0.049407854997083445,0.071450583144853752,0.096023208332014956,0.17989581876544505,0.15024893226935421,-0.029647269125970942,0.27470832968031128,0.23450221794848128,-0.11418662023685626}},
  {{0.18136188201708081,0.15176903382062482,-0.029591400231166895,-0.098570207171787758,-0.0031292101070997218,0.0485017542697408,0.15020185264174088,0.18135482545111997,0.15177324996091515,-0.029582402016995989,0.30195250913968807,0.26491263949843402,-0.13561078816334632}},
  {{0.1828470196908408,0.15332540358670438,-0.029519379339436144,-0.12310126144427384,-0.062150500251228438,0.026792974189779162,0.21204541578158997,0.18284123179252124,0.15333131229582972,-0.029511321749404542,0.32698347253273652,0.29564135636054761,-0.15444409028327388}},
  {{0.18435692678277887,0.15491313591886993,-0.029440632969633188,-0.14755865889293926,-0.12845072464624385,0.0065612650357127463,0.2825713272209438,0.18435273554610229,0.15492098876430693,-0.029433834783370853,0.35010344764181511,0.32663198841935404,-0.17103083230522659}},
  {{0.18488724159242043,0.15547206671556779,-0.029411679073963533,-0.15604157421421319,-0.15332590196845255,0,0.30929396568026785,0.18488363588645032,0.15548062513693817,-0.029405349615187478,0.35774204936772885,0.337458405383948,-0.17632592285990364}},
  {{0.24304269883910648,0.22077736985658947,-0.022265327505830459,7.6419408960451458e-07,0.24303069223951917,0.22077862518730881,-0.022252094697023484,0.24303282144991462,0.22077842526407082,-0.02225442447420509,0.24304492720756032,0.22077715764442685,-0.022267795716494725}},
  {{0.20784763612648549,0.19180646254448583,0.0086389981203888397,6.8018135214843932e-07,0.24188378807889793,0.21939198558416587,-0.022491587039823114,0.27297144092432374,0.24750936548640445,-0.050142255674297628,0.24189746871473977,0.21939081782798678,-0.022506698401999082}},
  {{0.16911088278560893,0.16352819378507896,0.043762633860549023,4.8171932612977349e-07,0.24074721645722774,0.21804417940108589,-0.022702537482360341,0.30044016673818369,0.27471290967593831,-0.075072587276288294,0.24076050437296187,0.21804346062550356,-0.022717206346885663}},
  {{0.12631249889134472,0.13606559474070551,0.083733603267873324,1.5641161903188675e-07,0.23964600429601091,0.21674111068493201,-0.022904039410648395,0.32574718021996846,0.30232406805186401,-0.097403625937960772,0.23965909184024312,0.21674099439812908,-0.022918444771748262}},
  {{0.078832571951561972,0.10956024765491809,0.12929859939423294,-3.035953061751273e-07,0.23858149828498293,0.21548412190860988,-0.023096101413295527,0.34914260923036339,0.33028265978567001,-0.11743087863411625,0.23859459324118557,0.215484749343229,-0.023110441442648059}},
  {{0.025977090912693242,0.084180849050794079,0.18130574374202257,-9.0231527020324316e-07,0.23755492221964875,0.21427441098030134,-0.023278760023608278,0.3708449077138723,0.35853563738007477,-0.13541126071029597,0.2375682430973812,0.21427589573250691,-0.023293250173643993}},
  {{-0.033005291800633919,0.060128369085842813,0.24069305164240937,-1.6384771617585903e-06,0.23656736965729364,0.2131130271860906,-0.023452077791159112,0.39104479717778917,0.38703598969853042,-0.15156820238909499,0.23658114140745526,0.21311543638132671,-0.023466950078860096}},
  {{-0.098883250702071948,0.03764097361340784,0.30845340972133506,-2.5033841931160035e-06,0.23561979772223993,0.21200086864096659,-0.023616141191225789,0.40990888369754735,0.41574184698869965,-0.16609622574023014,0.23563424778468928,0.21200420013747215,-0.023631644664986396}},
  {{-0.17236640510298873,0.016997397634145702,0.38556162850638109,-3.4779070362527117e-06,0.23471302242493625,0.21093868103973384,-0.023771058747873511,0.42758288930206495,0.44461575328993103,-0.17916496495418657,0.2347283764768254,0.21094283673613848,-0.023787460440053827}},
  {{-0.24427900636043659,0.00048971741185992537,0.46239071282360195,-4.405395558516671e-06,0.23394365676966067,0.21003911693356128,-0.023900883606782754,0.4423642026914052,0.47033174002357997,-0.18965444482207858,0.23395999103287593,0.21004381848630499,-0.02391831550398282}},
  {{0.24189516175899034,0.21939076334403002,-0.022504280008644038,0.024680933856625523,0.27296962225927557,0.24751026144092322,-0.050139539937851238,0.24188609903655961,0.21939191819610759,-0.022494395457891211,0.20785160110855613,0.19180605240093482,0.0086346109878096249}},
  {{0.24075768065460765,0.21804286260351247,-0.022714388715503547,0.049346084406084546,0.30043861465844413,0.27471451481055315,-0.075069428626304127,0.24075002332140547,0.21804452598581656,-0.022706095202563146,0.16911683102856498,0.16352753848683277,0.043756016018044588}},
  {{0.2396554425382211,0.21673959428201439,-0.022914927010155302,0.073981268349306406,0.32574587490503154,0.30232640923752113,-0.097399977697465293,0.23964960839083338,0.21674213099734535,-0.022908615532424289,0.12632061086219146,0.13606463507653144,0.08372451469715804}},
  {{0.23858982863528164,0.21548232002973905,-0.023105930857800012,0.098571684008948363,0.34914154524614732,0.33028577058210146,-0.11742670182742315,0.2385861934739863,0.21548605811886182,-0.023101954449151224,0.078843033849511787,0.10955891759693852,0.1292867874953198}},
  {{0.23756210307043049,0.21427225691061508,-0.023287467687714111,0.12310274531570457,0.37084409373707256,0.35853956177559648,-0.13540652004601636,0.23756099006793926,0.21427747885520956,-0.023286131698382711,0.025990087436115025,0.084179076648977863,0.18129095150365368}},
  {{0.23657340480191758,0.21311047099344868,-0.023459633407797959,0.14756014987120053,0.39104425676191856,0.38704078681903792,-0.15156286231557087,0.23657507729375937,0.21311740792250694,-0.023461188858627784,-0.032989588556115203,0.060126077991228009,0.24067503033820692}},
  {{0.23562474069748859,0.21199787222151931,-0.023622549246946772,0.1719299439366391,0.40990865703687324,0.41574759689811935,-0.1660902464079802,0.23562939842429373,0.21200670120369516,-0.023627189275151204,-0.09886469680054652,0.037638085321903311,0.30843193683473352}},
  {{0.23471697986725079,0.21093521053494804,-0.023776358695258602,0.19619858373051216,0.42758303588644786,0.44462256375882803,-0.17915829810292438,0.2347247582537558,0.21094605476007103,-0.023784217685445787,-0.17234490450503176,0.0169938343430866,0.38553653051263237}},
  {{0.23402230472585869,0.21015805417866301,-0.023862998125635922,0.21780552917411172,0.44256103294880622,0.47068296121605124,-0.18968288966569657,0.23406145356033081,0.21014933063829092,-0.023911827441029352,-0.24434609527920614,0.00047123445527689649,0.46261641297606587}},
  {{0.27523267278676361,0.25035113509159712,-0.04956171233121167,7.4141956681163707e-07,0.24425705593306207,0.22221574904329655,-0.022041455154493881,0.21036603613816074,0.1946100956495356,0.0089242243892680741,0.24427201335150447,0.22221413357842121,-0.022057898224973421}},
  {{0.30475327481068193,0.28043073688155523,-0.073667864362167823,6.309963697207787e-07,0.24549052399369592,0.22368835756272198,-0.021802406819154668,0.17453483679808257,0.16908371440090092,0.043894192704589767,0.24550631253731808,0.22368671649589306,-0.021819687583391801}},
  {{0.33197121673798691,0.31094566937251761,-0.095006059676133334,4.4598140606925261e-07,0.24675291091875975,0.22519901867713812,-0.021554177315273572,0.13514894920004974,0.14430825022373214,0.083139800204012584,0.24676961917959442,0.22519745654655846,-0.021572373030202957}},
  {{0.3571809779694407,0.34183179594255869,-0.11392011279901725,2.0110834449283988e-07,0.24804239265409669,0.22674577612951513,-0.021296909699056839,0.091752934962315721,0.12040568284476989,0.12722366349238129,0.24806007819890882,0.22674437292329513,-0.021316069248530026}},
  {{0.38063431155042921,0.37303310281482482,-0.13070320474798791,-8.9513132279154707e-08,0.24935708132390774,0.22832658083472557,-0.021030776227871476,0.043856607205368103,0.097517657257827933,0.17676302866709198,0.24937577176270162,0.22832539140180219,-0.02105092139871087}},
  {{0.40254676739816331,0.40450031158985816,-0.14560586175291229,-4.1290819837930335e-07,0.25069503692444178,0.22993930302450838,-0.020755977188308686,-0.0090477505876894078,0.075808218909061323,0.23241535568161051,0.2507147324075123,0.22993835816154798,-0.020777105140513154}},
  {{0.42310331040918758,0.43618978354824239,-0.15884273393966539,-7.5760763881351006e-07,0.25205427929503399,0.2315817449965332,-0.020472739579972143,-0.067453867768803938,0.055466037617759957,0.29484909036653678,0.25207495608130326,0.23158105378765204,-0.020494826212623204}},
  {{0.4424630925119894,0.46806265526773527,-0.17059829281871244,-1.113861751996934e-06,0.25343280019955761,0.23325165425666528,-0.020181315712997142,-0.13179006943730362,0.036705325461215715,0.36469322630378409,0.25345441486592357,0.23325120721363757,-0.020204319554782187}},
  {{0.46076347227076608,0.50008415600449474,-0.18103159012956041,-1.4737036152459039e-06,0.25482857532876679,0.23494673682862069,-0.019881981744648666,-0.20234309378100804,0.019764248396324811,0.44245959042131483,0.25485106919623224,0.23494650940598774,-0.019905847999095325}},
  {{0.47073854990065661,0.5184322855961232,-0.18628261245149852,-3.1490073561044005e-06,0.25573078848249603,0.2360538575978478,-0.019675624890923695,-0.24434609527920614,0.011184601110077913,0.48951010759717728,0.25575650843572889,0.23605683929095636,-0.019702301475053422}},
  {{0.24426979718827782,0.22221433896148557,-0.022055379637965101,-0.024679411292617526,0.2103635719038382,0.19460964824410096,0.0089262416818410625,0.24425927489880078,0.22221565935775581,-0.022043573987337868,0.27523316540739629,0.25035107101428139,-0.049562278896290397}},
  {{0.24550368749332085,0.22368664056188381,-0.021816692976230154,-0.049344562559361899,0.17453194554540213,0.16908262696948245,0.043895996679121203,0.24549311996639042,0.22368864499885768,-0.021804565010004936,0.30475225894795011,0.28043078396229171,-0.073666809551019077}},
  {{0.24676631392153783,0.22519684841064105,-0.021568646975278407,-0.073979747944287855,0.13514553340147448,0.14430654913629892,0.083141514766712915,0.24675613660077661,0.22519992091548627,-0.021556603104930693,0.33196882671635763,0.31094579827808083,-0.095003547394668333}},
  {{0.24805585528114493,0.22674300961183194,-0.021311386372326196,-0.098570165960146769,0.091748868327044,0.12040339936553969,0.12722544621415266,0.24804646911734762,0.22674750524345957,-0.021299801727290554,0.35717733672493429,0.34183198436081857,-0.11391628850379419}},
  {{0.24937043363434419,0.22832308414691752,-0.021045091071361023,-0.12310123081036507,0.043851730496553255,0.097514829480984083,0.1767650769010477,0.249362193050922,0.22832931825538602,-0.021034298692264183,0.38062953170595665,0.37303333521619869,-0.13069819677222866}},
  {{0.25070812490997291,0.22993495626822338,-0.020769974145834869,-0.14755864041552938,-0.0090536326308740724,0.075804893762488446,0.23241791164369546,0.25070132897718705,0.2299431964893279,-0.020760257080904843,0.40254095234286252,0.40450057891490204,-0.14559978270280879}},
  {{0.25206696951324709,0.23157644615732734,-0.020486279418878799,-0.17192844129177323,-0.067460986559786801,0.055462272922234157,0.29485244332222332,0.2520618566257245,0.23158690750392608,-0.020477865965584704,0.4230965552818422,0.43619008286267125,-0.15883568202666831}},
  {{0.25344498287812339,0.2332453217326515,-0.020194278796110791,-0.1961970896037917,-0.13179868705033204,0.036701191889525711,0.36469770903416709,0.25344172890442102,0.23325816489023898,-0.020187340830426399,0.44245548501564325,0.46806298940389651,-0.17059035303576228}},
  {{0.25484016587742492,0.23493931047823099,-0.019894269481566872,-0.22035150778641069,-0.20235348852369264,0.019759830972075461,0.44246556629279049,0.25483888552287931,0.23495464321507223,-0.019888923612279282,0.46075509329099701,0.50008453319528579,-0.18102283523752313}},
  {{0.25566800215857505,0.23596448036705112,-0.019697436204944161,-0.23385273095516057,-0.24434609527920614,0.011218847424038027,0.48951353097843758,0.25568268442451031,0.23597058680713506,-0.019715990574404402,0.47064621187955014,0.51817112303886514,-0.18633032646161229}},
  {{0.30360289386871897,0.2967884408018488,-0.0068144537836172334,7.3302550392055995e-07,0.30358889548368262,0.29678990727938503,-0.0067990047135754088,0.30359121219873419,0.29678967246553756,-0.0068015571283256901,0.30360526967056456,0.29678820569265524,-0.0068170838824790289}},
  {{0.27191866535317272,0.26724937092005435,0.020010879410809635,7.2433917304680503e-07,0.30252273989386846,0.29538120362634596,-0.0071413434422705202,0.33085043172523199,0.32401081040316504,-0.03151980169861561,0.302538622626495,0.29537973354095459,-0.0071589139927138749}},
  {{0.23757119662511533,0.23835095974026738,0.050125090861117189,6.1671510510061493e-07,0.30148374131814859,0.29401329689425654,-0.0074699963449108937,0.35617568475661704,0.35168581567979884,-0.053835202552783373,0.30149927203323157,0.29401220150362228,-0.0074871816562049375}},
  {{0.20020761102879184,0.21018956477624365,0.083962469360917211,4.0278073938681103e-07,0.30047762903895048,0.29269080480412613,-0.0077860561182468988,0.37977134522919953,0.37975839102488729,-0.073993474849743973,0.30049296330030406,0.29269022794256611,-0.0078029966264382888}},
  {{0.15942738073413548,0.18287335431561444,0.12201690967513922,7.7234241304684954e-08,0.29950558604545963,0.29141508874093863,-0.0080893471790308511,0.40181650759298032,0.40817592112602924,-0.092211526986090378,0.29952088782165948,0.2914151665567018,-0.0081061939958083067}},
  {{0.11478735321467977,0.1565276064275439,0.16484225665973709,-3.6225508689859145e-07,0.29856868327317404,0.29018736226590808,-0.0083797342234106908,0.4224705786865276,0.43689121246464524,-0.10868137356774853,0.29858411990142042,0.29018821228041791,-0.0083966460222601094}},
  {{0.065808327881561046,0.13129757108772019,0.21304865876243556,-9.1453438236349846e-07,0.29766787380704451,0.28900868647629768,-0.0086571215822979775,0.44187529957702615,0.4658617893078465,-0.12357292926736463,0.29768361145742928,0.28901039529226269,-0.008674262310991972}},
  {{0.011990362633485626,0.10735132982441888,0.26729018593898579,-1.5742550476182589e-06,0.29680398811276282,0.28787996684792772,-0.0089214521386790195,0.4601566824969946,0.49504930578931178,-0.13703659850044209,0.29682018796740961,0.28788257644188714,-0.0089389898039636609}},
  {{-0.047158600698011005,0.084882201239039196,0.32823867070110713,-2.3308432005899476e-06,0.29597773046302578,0.2868019515755007,-0.0091727059544718451,0.47742680786701047,0.52441905691947965,-0.14920562241053284,0.29599454558996735,0.28680544414519998,-0.0091908124636874144}},
  {{-0.11207530856928011,0.064109917183380577,0.39653751306300616,-3.167107305052385e-06,0.29518967675853219,0.28577523131311411,-0.0094108987830947982,0.49378545709475236,0.55393957280354045,-0.16019817399873693,0.29520724941315341,0.285779512984145,-0.0094297504888522614}},
  {{-0.18306986353403332,0.045279378881014437,0.47272915608853283,-4.057608944753696e-06,0.29444027399518202,0.28480024006894811,-0.0096360806519989167,0.50932157568272785,0.58358228230946396,-0.17011920917960405,0.29445873287225655,0.28480512458365298,-0.0096558588441305153}},
  {{-0.23851213946358241,0.032968635900395095,0.53323190881786942,-4.7174032847315743e-06,0.2939201877621776,0.2841244217530533,-0.0097915849461527316,0.52013934086010383,0.60518139062910059,-0.1767090824793521,0.29393935856361025,0.28412956399971095,-0.0098121497400480845}},
  {{0.30253615495772745,0.29537974463266969,-0.0071562932087470338,0.024680908396989436,0.33084843674028985,0.32401175468559934,-0.031516861106102585,0.3025252169663652,0.29538109016471975,-0.0071443401254195418,0.27192259991476186,0.26724896549097321,0.020006529903680199}},
  {{0.30149635572918254,0.29401170682863809,-0.0074842216475159117,0.049346063171203304,0.3561739716942251,0.35168748778054976,-0.053831815748540818,0.30148666088708287,0.29401357942433853,-0.0074736772433937736,0.23757687386884627,0.2383503497856482,0.050118792555262276}},
  {{0.30048932795210459,0.29268896829481222,-0.0077994408321818429,0.07398125186719591,0.37976989939988087,0.37976081785117366,-0.073989600252790902,0.30048125285724231,0.29269174079624216,-0.0077906477753728956,0.20021517231964234,0.21018870015175539,0.083954030561941423}},
  {{0.29951628174037692,0.29141291010663828,-0.0081017963134295545,0.098571673137530347,0.40181532470748205,0.40817913410163958,-0.09220712890398694,0.29951016415490339,0.29141691762367677,-0.0080950631942076513,0.15943697269228055,0.18287217907834302,0.12200612762299287}},
  {{0.29857831895474918,0.29018476648071401,-0.0083911761947253246,0.12310274124702322,0.42246966461401692,0.43689524987432149,-0.10867641960937663,0.29857444828258412,0.29019029750937864,-0.0083867690622707967,0.11479912400133988,0.15652605926831525,0.16482892168858115}},
  {{0.29767642640896852,0.28900561833454486,-0.0086675094568090354,0.14756015408254952,0.44187467063025154,0.46586669908601536,-0.12356738783837042,0.29767503729188438,0.28901290891603648,-0.0086656460759074235,0.065822421426711616,0.13129558603769939,0.21303256080377464}},
  {{0.29681147020536508,0.28787638831198659,-0.0089307639126212281,0.17192995797350363,0.46015636625417961,0.49505514884292673,-0.13703043630162118,0.29681273932906477,0.28788561930321688,-0.0089316108270250574,0.0120069103664928,0.10734883733267801,0.26727112391040075}},
  {{0.29598419137297016,0.2867978373976206,-0.0091809439731570935,0.19619860866513414,0.47742684451818584,0.52442591101703895,-0.14919880189518686,0.29598823723836759,0.28680913462677643,-0.0091846161620229363,-0.047139490823928924,0.084879129686079982,0.32821646505999702}},
  {{0.29519520290822548,0.2857705631572105,-0.0094180883833717144,0.22035302786827685,0.49378590123145238,0.5539475369133029,-0.16019065082545347,0.29520208805857562,0.28578400002122345,-0.0094246510569347946,-0.1120535654866824,0.064106194784565779,0.39651202120853762}},
  {{0.29444498824955462,0.28479499957440269,-0.0096422680441308698,0.24438065487760249,0.50932249831617282,0.58359148099024383,-0.17011092984293805,0.29445472328118316,0.28481060151328724,-0.0096517399740699561,-0.18304546786774192,0.045274935723227827,0.47270028930812796}},
  {{0.29392441344240194,0.28411873804948345,-0.0097971028083192972,0.26175187358801194,0.52014064722261044,0.60519156579610611,-0.17670020880930573,0.29393616520396448,0.28413589791057553,-0.0098086409195156429,-0.23848594094122355,0.032963636788059678,0.53320069480745369}},
  {{0.33294963306333597,0.32689449750333938,-0.03073531114391722,6.5411106931162251e-07,0.3046941432005042,0.29824711206328008,-0.0064471624812886333,0.27418480752732732,0.27009641762344028,0.020591778318990107,0.30471113763111518,0.29824530848831493,-0.0064658645344021042}},
  {{0.36022386267043338,0.35748854913869244,-0.052080643345953942,4.975883989698855e-07,0.30582368668047571,0.29974171408280287,-0.0060821844730425852,0.24237087490697184,0.24399755340684356,0.050971999922959782,0.30584140043967362,0.29973992568732877,-0.0061015948254706997}},
  {{0.38567017195119396,0.38851033764319792,-0.071140352658714809,2.7633492792132432e-07,0.30698040855065628,0.30127494644001263,-0.0057057115102525794,0.20787898247545794,0.21858002987960934,0.084681556201784219,0.30699891851980138,0.30127326849300062,-0.0057258961150620565}},
  {{0.40949892474347122,0.41990434669512017,-0.088165517966291962,3.0413897654165471e-09,0.30816267998607461,0.30284482356412451,-0.0053181103368739645,0.17041099390915695,0.1939392677001055,0.12209920286027337,0.30818203726900967,0.30284332824706323,-0.0053391122701574346}},
  {{0.43189362329431658,0.45162118775663135,-0.10337444442688037,-3.0991176651947091e-07,0.30936881035559921,0.30444926578164799,-0.0049197802319955117,0.12964879029970694,0.1701834241106841,0.16363663043334553,0.30938904073018925,0.30444800154095975,-0.0049416203221015441}},
  {{0.45301444092117832,0.48361670967294773,-0.11695715453683066,-6.5098261054408962e-07,0.31059705758961498,0.30608611171760153,-0.0045111503031197726,0.085262191284735361,0.14743493816699713,0.20973215639238954,0.31061816330074571,0.30608510419444551,-0.0045338288711776293}},
  {{0.47300137110999152,0.51585127908238571,-0.12907932161434865,-1.0098674378175645e-06,0.31184563893003681,0.30775313137952853,-0.0040926766345551887,0.036922678662366336,0.12583187408001889,0.26083840967705668,0.31186760151123744,0.30775238555433704,-0.0041161760849597719}},
  {{0.49197699013526058,0.5482892002415487,-0.13988567351108036,-1.3777507298081483e-06,0.31311274192884403,0.30944803974404705,-0.0036648393592483021,-0.015674960041503132,0.10552875518519966,0.31740158202329155,0.31313552567318143,0.30944754288374732,-0.0036891272977962286}},
  {{0.5100488558158236,0.58089824772424004,-0.14950291511301372,-1.7474079987641063e-06,0.31439653553043284,0.31116851063420731,-0.0032281396964720286,-0.072780946104690339,0.086696431535902424,0.37982966653996658,0.31442009123302855,0.31116823564113982,-0.0032531722536888342}},
  {{0.52731157686821573,0.61364929002184809,-0.15804222555049419,-2.1131827815638936e-06,0.31569518106471656,0.3129121906701578,-0.0027830969746940873,-0.13454738410148759,0.069520361856871563,0.44844766561286314,0.3157194497128965,0.31291209948967585,-0.0028088220577829311}},
  {{0.53939457701551896,0.637518966645931,-0.16362675442508273,-2.3725889651947854e-06,0.31664696959914201,0.31419225422853209,-0.0024548281740488947,-0.18234746974298702,0.058192820054951258,0.5022914238604953,0.31667171215102768,0.31419226492254976,-0.0024810177841334763}},
  {{0.30470873290859635,0.29824550670596472,-0.0064631452709559157,-0.024679442901389816,0.27418216511459398,0.27009598259366174,0.020593986356100994,0.3046965308293611,0.29824700808380117,-0.006449483531070669,0.33295047231384167,0.32689437739688293,-0.030736278351776204}},
  {{0.30583862237750803,0.29973980885566431,-0.0060984539270330686,-0.049344598179347443,0.24236783518746122,0.24399646345759132,0.0509739500298165,0.30582640960277435,0.29974200437347931,-0.0060845009074065402,0.36022333554252334,0.35748851956089045,-0.052080152367231146}},
  {{0.3069955229114904,0.30127258621146519,-0.0057221078357750114,-0.073979787830508847,0.20787547760010483,0.21857831191303684,0.084683343137722814,0.30698369617679166,0.30127587052689353,-0.0057082233935419353,0.38566838722420521,0.38851037336428951,-0.071138537649424793}},
  {{0.30817780881106915,0.30284185713985728,-0.0053344755870398369,-0.098570210585358184,0.17040693780166846,0.19393695227296831,0.12210094327278265,0.30816673485522439,0.30284659629969729,-0.0053209931907491279,0.40949598340550492,0.41990442863142463,-0.088162499130147648}},
  {{0.30938379861899573,0.30444555150799957,-0.0049359632437790272,-0.12310128082208524,0.1296440764191136,0.17018054676030794,0.16363846642045174,0.30937380333400533,0.30445207214450581,-0.0049231805311641778,0.43188961924037056,0.45162130284079888,-0.10337032884556126}},
  {{0.31061176457065826,0.3060815223221548,-0.0045270109555651285,-0.14755869656840143,0.085256690825270168,0.14743154071865355,0.20973425860893855,0.31060312504538418,0.30609010358842387,-0.0045151828398100812,0.45300946167478567,0.48361685064801474,-0.11695203709885292}},
  {{0.3118599421602663,0.30774755773802231,-0.0041080891871086156,-0.171928504297131,0.036916239882967661,0.12582800594429133,0.26084097930129363,0.3118528818741339,0.30775842628610378,-0.004097423721484663,0.47299549850692241,0.51585144423022367,-0.12907328597136483}},
  {{0.31312653981415695,0.30944139338808968,-0.0036796947363584472,-0.19619715984293098,-0.015682510352261085,0.10552447461176333,0.31740485054446727,0.31312122692457617,0.30945472139922803,-0.003670351672057634,0.49197030092893695,0.5482893930580246,-0.139878793008966}},
  {{0.31440974862840781,0.3111607249372878,-0.0032423466891425951,-0.22035158484641751,-0.072789797704633064,0.086691806722402731,0.37983389194208406,0.31440629705509959,0.31117663098123566,-0.0032344384510610523,0.51004142218401682,0.58089847655615645,-0.14949525366227356}},
  {{0.31570775209336971,0.31290322075072952,-0.0027965824148819237,-0.24437921821125153,-0.13455773342723176,0.069515471716666347,0.44845312327367604,0.31570622495860884,0.31292177309844932,-0.0027901770972160217,0.52730346681854201,0.61364956767766121,-0.15803383842149363}},
  {{0.3166590669531883,0.31418241871587477,-0.00246776143685459,-0.2617504229098358,-0.18235899091060345,0.058187787812943238,0.50229790922058604,0.31665892803904722,0.31420290272546031,-0.0024624444716396876,0.53938599982177826,0.63751929659250361,-0.16361784259451381}},
  {{0.35975893414589855,0.37395263811985063,0.014193703846485557,6.3388875383258971e-07,0.35974340410035011,0.37395427363546013,0.014210858505457316,0.35974582620604378,0.3739540098387425,0.014208171502596813,0.35976139445942684,0.37395237368901174,0.01419096553754037}},
  {{0.33052498064558627,0.34385413058679443,0.038009324949309684,6.8146088134955687e-07,0.35874063464369188,0.37252227210926731,0.013781811130475689,0.38514156055673232,0.40167328803552432,-0.0081484527547319614,0.35875818059192144,0.37252055280510959,0.013762366451200761}},
  {{0.29920599446243118,0.31437129118494378,0.064510627085532513,6.427444659012179e-07,0.35776526950877968,0.37113319124112615,0.013368326579742034,0.40896878077135251,0.42984199582290256,-0.028472119959224738,0.35778249196261963,0.37113178579639206,0.013349225922872189}},
  {{0.26555811015302433,0.28558264285794105,0.094005052643512235,5.1158714720790071e-07,0.35682115760393651,0.36979025429516998,0.012969792955675465,0.43137618098809299,0.45840946735355032,-0.046947237709649252,0.35683818972965692,0.36978929868052995,0.012950919517676757}},
  {{0.22930962504669461,0.25757532621677948,0.12683664368676206,2.8425604659098747e-07,0.35590937550757351,0.36849484118447168,0.012586511613965594,0.45249676983448495,0.48732858571095727,-0.063739130325028093,0.35592635560216757,0.36849446607678515,0.012567741914869634}},
  {{0.19016413631466142,0.23044797696320474,0.16338585315008405,-4.0411703200582312e-08,0.35503089453803699,0.36724818115636254,0.012218734904055903,0.4724508996082834,0.51655653550056746,-0.078996379895585236,0.35504796116654358,0.36724850320469582,0.012199942117088325}},
  {{0.14780401789152015,0.20431236382482076,0.20406777384822081,-4.6086616239042837e-07,0.35418657582804719,0.36605134785788918,0.01186666601951158,0.49134730390157716,0.54605433980318119,-0.092852394948304495,0.35420386346054095,0.3660524605404154,0.011847722674395818}},
  {{0.10189777652847834,0.17929503247462503,0.24932649112316882,-9.7267957173781242e-07,0.35337716637305944,0.36490525586611783,0.011530459402377109,0.50928414551917744,0.575786465836299,-0.10542691748511036,0.35339480178030791,0.36490722007216553,0.011511239211469822}},
  {{0.052113076176073782,0.15553876355176285,0.29962357737823697,-1.5682766705864159e-06,0.35260329616379144,0.36381065874261787,0.011210221611976197,0.52635003133577474,0.60572049089861058,-0.11682743279160634,0.35262139567017931,0.3638134931314338,0.011190600323299502}},
  {{-0.0018624119925123557,0.13320353058230441,0.35541825639727875,-2.2365008690145298e-06,0.35186547650530753,0.36276814861312184,0.010906012559015844,0.54262496893800305,0.63582682035150706,-0.12715046451938933,0.35188414404174789,0.36277181982299461,0.010885867913684092}},
  {{-0.060290098511104347,0.11246648491736352,0.41713652865797995,-2.9620125722540244e-06,0.35116409961514949,0.36177815719462547,0.010617847007489377,0.55818125213712577,0.6660784500167648,-0.13648274924654205,0.35118342538982378,0.3617825701760134,0.010597058058450739}},
  {{-0.10562789358588834,0.098513192322606205,0.46589223453506301,-3.5127087823441873e-06,0.35067751460442087,0.36109195608700267,0.010418519866585324,0.56907073121366836,0.68813523380377861,-0.14268664488261995,0.35069736486510439,0.36109680621158624,0.010397188862836852}},
  {{0.35875561697356656,0.37252061925071822,0.013765116490403261,0.024680810993681204,0.38513945739132899,0.40167427537903005,-0.0081453607266744159,0.35874320395900944,0.37252211390053275,0.013778699526223558,0.33052886239152646,0.34385372477845427,0.0380050293979717}},
  {{0.35777953218090319,0.37113137693035109,0.013352266667354383,0.04934596832012806,0.40896697252716668,0.42984372825157663,-0.028468577452224982,0.35776823534832852,0.37113341123013777,0.013364585441487309,0.29921142559773589,0.31437071126223781,0.064504606837776701}},
  {{0.35683458880841701,0.3697881548057218,0.012954477488623627,0.073981159792901638,0.4313746574830799,0.45841197294830849,-0.04694320647686475,0.35682475661739926,0.36979110953689548,0.012965224543917919,0.26556520298661374,0.285581845727511,0.093997152194385203}},
  {{0.35592188663040003,0.36849235295031885,0.01257203267705459,0.098571584197826773,0.45249552891043071,0.48733189605082949,-0.063734576650493688,0.35591383112341918,0.36849657029255622,0.012580931474179626,0.22931849600137699,0.25757426400962807,0.1268266986385477}},
  {{0.35504242309102407,0.36724522227634543,0.012205165192976828,0.12310265594250915,0.47244994697704024,0.516560687318673,-0.078991272783513367,0.35503641114752021,0.36725099680412132,0.012211977643956443,0.1901749038725212,0.23044659731665071,0.16337369255442244}},
  {{0.35419708730582256,0.36604785802071216,0.011854058036899328,0.14756007305140717,0.49134665327232407,0.54605937684730732,-0.09284670438882936,0.35419333478942966,0.36605543078775743,0.011858589598648243,0.14781679940371864,0.2043106102682091,0.20405322379171306}},
  {{0.35338665513743739,0.36490119475121696,0.011518845531518119,0.17192988194706291,0.5092838190171981,0.57579244098176952,-0.10542061275948494,0.35338532402784928,0.36491075053343747,0.011520947772336617,0.1019126836312868,0.17929284497784281,0.24930937987626248}},
  {{0.3526117855156683,0.36380600305097976,0.011199614940019377,0.1961985383465249,0.52635006021734587,0.60572746854969639,-0.11682048078538883,0.35261298381872591,0.36381767051314184,0.011199185746664151,0.052130208618477919,0.15553607929994809,0.2996037423674941}},
  {{0.35187301810896432,0.36276288796256484,0.010896408298282379,0.22035296368370738,0.54262539458351089,0.63583487912349534,-0.12714282803382751,0.35187680211268446,0.36277674229006912,0.010893390086445725,-0.0018429741506685235,0.13320028501614173,0.35539555308269516}},
  {{0.35117077238477268,0.36177228919271437,0.010609224369528231,0.24438059655569966,0.55818212725841287,0.66608768559894926,-0.13647438534409542,0.35117715069418942,0.36178835660378933,0.01060360077926588,-0.060268304096123042,0.11246261301474332,0.41711084105566137}},
  {{0.35068362299515221,0.36108564254131692,0.01041057851370677,0.26175179929234349,0.56907196068064037,0.68814538572548978,-0.14267771725593018,0.35069184806932774,0.36110329974730337,0.010403091688529093,-0.10560442464968062,0.098508831125370191,0.46586439027711107}},
  {{0.38713522791790672,0.40460219956792265,-0.0072132044639922083,5.0808612915131654e-07,0.36078032670698534,0.37543263059379567,0.014652187431312729,0.33262696967730304,0.34674556682174801,0.038798767442315675,0.36079887402893845,0.37543067317188905,0.014631748848196305}},
  {{0.41284501729059353,0.43573783273035788,-0.026452516214013219,3.1391267228335416e-07,0.36184203070620813,0.37695045904512814,0.015108241959972743,0.30360266099316952,0.32010748469109174,0.06585014881741115,0.36186122274781196,0.37694855195977789,0.015087183628519263}},
  {{0.43706599339162044,0.46730602509770658,-0.043740489895302839,6.2205136408960646e-08,0.36292975577329123,0.37850754959643412,0.015577576955097632,0.27248468564047928,0.29411170648508278,0.09560753511383302,0.36294966122150979,0.37850578081785052,0.015555840963344086}},
  {{0.4599542392021308,0.49925758957594402,-0.059267594399997271,-2.3571598752709195e-07,0.36404200008775872,0.38010188752684038,0.016059670124232737,0.23906907257966245,0.26883661767342232,0.12833848165748099,0.36406266523301339,0.38010032290502538,0.016037217811268621}},
  {{0.48164829768208606,0.53154818319379438,-0.073202130114967401,-5.6866512280279206e-07,0.36517720149106975,0.38173136251601175,0.016553963660603108,0.20314076762666156,0.24436932526392982,0.16433056410151017,0.36519865037578214,0.38173004511673858,0.016530775302615357}},
  {{0.50227114223434199,0.56413771983258776,-0.085692854648772285,-9.2611893325289988e-07,0.3663337469937083,0.38339378125832696,0.017059867986481684,0.16447806003805676,0.22080653546894391,0.20388789750262429,0.36635598280715065,0.38339273220834874,0.017035941472255949}},
  {{0.52193199653728184,0.59698988722413215,-0.096871350440377188,-1.2986240280761047e-06,0.36750998269033225,0.38508688077816422,0.017576765650590801,0.12285972294787033,0.19825531970405652,0.24732482666038919,0.36753299013205587,0.38508610129246051,0.017552114375078882}},
  {{0.54072798331459226,0.63007175150756123,-0.10685412985224224,-1.6780613569872699e-06,0.36870422396465863,0.38680834227575073,0.018104015301664861,0.078075733593900867,0.17683362769618394,0.29495577988296173,0.36872797223606718,0.38680781647948154,0.018078665560161956}},
  {{0.55874559907863552,0.6633534345899057,-0.11574448894514322,-2.0577677306552021e-06,0.36991476583705535,0.38855580530047457,0.018640955683246911,0.029942463849499702,0.15667034583703104,0.34708019320433459,0.36993921191938484,0.38855550346077872,0.018614943850201106}},
  {{0.57606202193082223,0.69680785161253356,-0.12363412920975718,-2.4325335972721604e-06,0.37113989329175329,0.39032688203067317,0.019186909613671071,-0.021676948337586145,0.13790463145790435,0.4039615246198921,0.37116498521445529,0.39032676386437593,0.019160279351650319}},
  {{0.5882434130970372,0.72120890705857088,-0.12878566065546185,-2.698284624192405e-06,0.37203818307378006,0.39162710404849477,0.019588833131558295,-0.061404220163016957,0.12523184131675488,0.44838720819864292,0.37206370565135566,0.39162708700351406,0.019561785807753942}},
  {{0.36079634189292564,0.37543086633824668,0.014634608998496458,-0.024679544277900055,0.33262421546738957,0.34674514409439139,0.038801099763405844,0.36078282966340391,0.37543251811893719,0.014649724053618246,0.38713632374851009,0.40460203433367931,-0.0072144721425210128}},
  {{0.36185833550560809,0.37694840062696305,0.015090432671182388,-0.049344702043343826,0.30359952814784474,0.32010639467076296,0.065852192159614006,0.36184485094115254,0.37695076125420196,0.015105806685285206,0.41284486712828555,0.4357377427935416,-0.026452461591983761}},
  {{0.36294619372878789,0.37850503435569988,0.015559682709966971,-0.073979894307295374,0.27248112550988463,0.29410997711629033,0.095609366079339161,0.36293310629856856,0.37850850812509657,0.015574990869754534,0.43706468687237643,0.4673059884056141,-0.043739224756308225}},
  {{0.36405841802649885,0.38009875722919784,0.016041834903255989,-0.098570319890452007,0.23906502428212095,0.26883427977303909,0.12834019195868376,0.36404607008567313,0.38010371981289148,0.016056775481627726,0.45995186063701315,0.49925758954590743,-0.059265219727292019}},
  {{0.36519345495644745,0.38172746895626913,0.016536325252359801,-0.12310139325104193,0.2031361568936676,0.24436641352052241,0.16433226271431101,0.36518215169876139,0.38173425647987297,0.016550628060524389,0.48164492652405588,0.53154820868907093,-0.073198736582852336}},
  {{0.36634970485103296,0.38338899107113733,0.017042554303627395,-0.14755881247736219,0.16447279828716926,0.2208030893752414,0.20388971252476543,0.36633970692892359,0.38339789196266555,0.01705598686714032,0.50226685356271317,0.56413776505497837,-0.08568852321433075}},
  {{0.36752553066011678,0.38508107916187739,0.017559891845164016,-0.17192862406165144,0.12285370689707696,0.19825138443078133,0.24732690656958828,0.36751704970594179,0.38509232905806684,0.017572263117734816,0.521926861520569,0.59698995152665701,-0.096866152993439758}},
  {{0.36871926695892643,0.38680143546809387,0.018087681793594452,-0.19619728378029536,0.07806884585494514,0.17682925490250428,0.29495829375275717,0.36871246394437845,0.38681521515181227,0.018098843473915802,0.54072206962722114,0.63007183913680431,-0.10684812988951245}},
  {{0.36992922909336545,0.3885477217755296,0.018625247119897687,-0.22035171308597748,0.029934575068785489,0.15666559438852518,0.34708332928001073,0.36992421523067132,0.38856415786838527,0.018635092833335944,0.55873897125926886,0.6633535543732243,-0.11573774224110762}},
  {{0.37115372239710426,0.39031757249504501,0.019171894697999715,-0.24437935050552073,-0.021685975125406275,0.1378995679851337,0.40396548652251757,0.37115056213772679,0.39033674046570177,0.019180357427953341,0.57605474167941384,0.69680801660750424,-0.12362668446417203}},
  {{0.37205153845285655,0.39161689376829684,0.019574352158972613,-0.26175054658403252,-0.061414139754524519,0.12522659690827456,0.44839187998637969,0.37204972599791841,0.39163805766868898,0.01958180246767207,0.5882356855092824,0.72120911689823364,-0.12877771878842978}},
  {{0.41303992669459927,0.45235645399461943,0.039316527502545641,4.8025661938431267e-07,0.41302318266456217,0.45235823678422832,0.039335046378280988,0.41302568159324926,0.45235794431147375,0.039332253676938662,0.41304245786018345,0.45235616223718944,0.039313694215910848}},
  {{0.38554980803234379,0.42167866035293289,0.060809028006709447,5.7457899987531191e-07,0.41206221119322828,0.45090164175499226,0.038839586793207981,0.43709426950580621,0.48060599988643787,0.018831550369745015,0.41208107106542124,0.45089970214825204,0.038818642742570658}},
  {{0.3563844625036236,0.39160870682551135,0.084569576201112592,5.9163564969613235e-07,0.4111285552714849,0.44948943087210408,0.038361241635890206,0.459864395830196,0.50930876390236646,9.9032301810649264e-05,0.41114710810496607,0.44948775198430152,0.038340614768276618}},
  {{0.32536889047663381,0.36221292986021103,0.11082456180019137,5.260412064356823e-07,0.41022508811273073,0.44812416967473434,0.037899714034118459,0.48144780803667442,0.53842025313259401,-0.01700808082247195,0.41024345237700094,0.44812288145867096,0.03787930342796552}},
  {{0.29231136486960518,0.33356413693735615,0.13982371821000084,3.7501919368980464e-07,0.40935281529562123,0.44680725734231319,0.03745539615405552,0.50194620798514711,0.5678976757550539,-0.032619481525289137,0.40937111297613932,0.44680648596406786,0.037435096244528274}},
  {{0.25700571678424533,0.30574325373210576,0.17183955447436883,1.3813742442999812e-07,0.40851264149361544,0.44553993956409693,0.037028624498333003,0.52145298966382048,0.59770177730888308,-0.046853232722464909,0.40853099350218708,0.44553979988537312,0.037008328306166127}},
  {{0.21923359517820853,0.2788402821695542,0.2071661216481972,-1.8271464424897126e-07,0.40770536608808916,0.44432330343730647,0.036619679226717335,0.54005375012273893,0.62779653540187819,-0.059816651940146584,0.4077238881604226,0.4443238915445844,0.036599281076593645}},
  {{0.17876869231441611,0.25295524959214138,0.24611580128515606,-5.8339600851293501e-07,0.40693167972102817,0.44315827383478218,0.036228784102776836,0.55782684630006452,0.65814889574000013,-0.07160719688128285,0.40695047905712628,0.44315965983718836,0.036208181605356958}},
  {{0.13538370933909422,0.22819905283466116,0.2890132448088264,-1.057564694738093e-06,0.40619216187561774,0.44204561131300985,0.035856106998207501,0.57484396502579405,0.6887285454976958,-0.082313322933247085,0.40621133464278736,0.44204783251238439,0.035835202189095444}},
  {{0.08886097687445782,0.20469404859537341,0.33618539967658495,-1.5966527075764139e-06,0.40548727955478664,0.44098591158803985,0.035501760879741648,0.59117068458534128,0.71950771976795258,-0.092015294666842412,0.40550690924527905,0.44098896605343907,0.035480460530266322}},
  {{0.039007696083218468,0.18257417510085255,0.38794644137312945,-2.1897362260744469e-06,0.40481738710300164,0.439979606550503,0.035165805206336782,0.60686701421235811,0.75046103690293164,-0.10078594138167488,0.40483754363984137,0.43998344714457066,0.035144020431085263}},
  {{0.00061472207771573787,0.16745489952013318,0.42859133453394743,-2.6461707164378998e-06,0.40435275563083689,0.43928211099210984,0.034933251996911691,0.61790758273992186,0.77304656968905283,-0.10661216903300727,0.40437332950637611,0.43928646287051976,0.034911062636992826}},
  {{0.41207844266658827,0.45089981871293311,0.03882148676865637,0.024680658620299067,0.43709209144341621,0.48060702898288532,0.018834759235534234,0.41206483601294147,0.4509014360077459,0.038836393076738571,0.38555363641631824,0.42167824732490145,0.060804779555797897}},
  {{0.4111441263106867,0.449487417617146,0.038343706706766574,0.049345817656925695,0.45986252439667524,0.50931055402588843,0.00010269588047372949,0.41113153463931401,0.44948958462489741,0.038357466068965208,0.35638968242170055,0.3916081418478729,0.084563783317484792}},
  {{0.41023988974036424,0.44812183527252702,0.037882847916034024,0.073981010938129088,0.48144623694874755,0.53842283410930369,-0.017003926437853662,0.41022864184945668,0.44812494105517126,0.03789517994350651,0.32537559239547825,0.36221217530283556,0.11081709632968965}},
  {{0.40936675943930628,0.44680449153113355,0.037439287157397645,0.098571437310671944,0.50194493745410418,0.56790108041909049,-0.032614803733364332,0.40935714952105856,0.44680888570727545,0.037449939788587946,0.29231964223257267,0.33356315125484209,0.13981444510763955}},
  {{0.40852566349192976,0.44553665460640518,0.037013344027662765,0.12310251124715028,0.52145202633827914,0.59770604279201012,-0.046848001065782519,0.40851794293577409,0.44554263819813189,0.037022100349816553,0.257015664784989,0.30574199171053584,0.17182833327992045}},
  {{0.40771742611336809,0.44431943447896416,0.036605281151207307,0.14755993083668328,0.54005310718211719,0.62780170450989159,-0.059810836821225059,0.40771179804061375,0.44432725390020761,0.036611964001858517,0.2192453088659316,0.27883869519280152,0.2071528086514651}},
  {{0.4069427632090718,0.44315377785423271,0.03621530492772556,0.17192974255468316,0.55782654370671014,0.65815501843898916,-0.071600768327648168,0.40693937982387818,0.4431636221128698,0.036219779196416488,0.17878226388597723,0.25295328596156524,0.24610025256071316}},
  {{0.4062022791239453,0.44204046484053483,0.035843566713564416,0.19619840213732362,0.57484402994264483,0.6887356805352598,-0.082306249393354514,0.40620124168794386,0.44205246571479456,0.035845739492349336,0.13539922449465283,0.22819665818712523,0.28899532028931629}},
  {{0.40549646468299405,0.4409801074418967,0.035490164332047644,0.22035283096738981,0.59117115195824199,0.71951593644230671,-0.092007541823182673,0.40549782571301723,0.44099434216256739,0.035489983235748555,0.088878510168440159,0.20469116646352759,0.33616496837733456}},
  {{0.40482569655990619,0.43997314987839203,0.035155143834055658,0.24438046746793135,0.60686792749850982,0.75047041696003436,-0.10077747098249548,0.40482946372670653,0.4399896457190231,0.035152593913761798,0.039027305305752484,0.18257074764122613,0.38792338775837204}},
  {{0.40436047867690506,0.4392751882541796,0.034923251259438286,0.26175166191963284,0.6179088446316594,0.77305684780524708,-0.10660314738253465,0.40436596302076544,0.43929330743406575,0.034919001725557376,0.00063584140679730987,0.16745104509694714,0.4285663481933828}},
  {{0.43901988315908441,0.4835850079073663,0.0198849483174156,3.1471900127193403e-07,0.41401559414970446,0.45386058778037625,0.039844891298602678,0.38754330726762781,0.42461772257889291,0.061754586975435559,0.41403538614077245,0.45385849623507613,0.039823045664561088}},
  {{0.46363197180169796,0.51530869192961859,0.0023313873921494248,8.7644289367908817e-08,0.41503285673556678,0.45540382234915233,0.040370803913565047,0.36051459232755056,0.39743879579736674,0.08626953091395767,0.41505324500524604,0.45540181438169791,0.040348399102966385}},
  {{0.48700974546641462,0.54747958325864987,-0.013510685703523017,-1.9145884011200128e-07,0.4160753922308314,0.45698702294311161,0.040911446064932647,0.33180399327805499,0.37088282043272536,0.11305934478332202,0.41609643932362189,0.45698518052962944,0.040888430341665172}},
  {{0.50927262751153701,0.58005356293310228,-0.027790012150499917,-5.1221845384796973e-07,0.41714178311802669,0.4586081440933017,0.041466180835737713,0.30126692463414767,0.3450164105832183,0.14232042702846484,0.41716353145225293,0.45860652766794985,0.041442519169444136}},
  {{0.5305282846382452,0.61299050180018289,-0.040639802298282506,-8.6430166732234637e-07,0.41823055249077085,0.46026504300448973,0.042034333125359646,0.26875292515608734,0.31991241859954289,0.17426150573904353,0.41825302436134687,0.46026369081531809,0.042010007029884125}},
  {{0.5508737400866619,0.64625387153065084,-0.05217930583581417,-1.2379340390261451e-06,0.41934017299384935,0.46195549237884742,0.042615194140021642,0.23410848102008222,0.29565042914400791,0.20910137752866609,0.41936337173832799,0.46195442130548642,0.042590200595693364}},
  {{0.57039644335483108,0.67981042155118143,-0.062515269345139152,-1.6243058400352705e-06,0.42046907618009283,0.46367719395158774,0.043208026050025029,0.19718126512273643,0.27231717649820009,0.24706515030666759,0.42049298825594644,0.46367640147839012,0.043182375712354081}},
  {{0.58917527352736665,0.71362991289989686,-0.071743266643233425,-2.0158403527272829e-06,0.42161566217329816,0.46542779256921152,0.043812066727789124,0.15782617589564352,0.25000681119398283,0.28837853196489277,0.42164025983482972,0.4654272595417272,0.043785781673676825}},
  {{0.60728146508381897,0.74768490069530991,-0.079948898496888021,-2.406323327290408e-06,0.42277830949984618,0.46720489060867693,0.044426534501596525,0.11591356438213249,0.22882091493484866,0.33325967459935807,0.42280355376000939,0.46720458439892854,0.044399645766400042}},
  {{0.62477945268804502,0.78195055780608558,-0.08720886511943525,-2.7909113727171756e-06,0.4239553849352431,0.4690060625159726,0.045050632877222198,0.071339971934451005,0.20886813307022312,0.38190812066558222,0.42398122853828452,0.46900594026901837,0.045023178002552983}},
  {{0.63714495477883326,0.80696605170331603,-0.091930063775085211,-3.0635131677052282e-06,0.42481871564939966,0.47032842724944735,0.045509656040365304,0.037249715424101423,0.19521070283551392,0.41971214169083482,0.42484495974588088,0.47032840515473251,0.045481817559808735}},
  {{0.41403275524581878,0.45385868816795122,0.039826021523713347,-0.02467969945840159,0.38754047244617995,0.42461731477766645,0.061757015016128604,0.41401818908639321,0.45386046967184124,0.039842312141195553,0.43902118312877253,0.48358480368673101,0.019883438296273887}},
  {{0.41505026613187196,0.45540163518150428,0.040351745279441069,-0.049344858927541708,0.36051139061841375,0.39743771032851877,0.086271647851073621,0.41503576625562127,0.45540414327161999,0.040368264714462046,0.46363212859124819,0.51530855253752683,0.0023310862185537185}},
  {{0.41609290110759939,0.45698437859454133,0.040892333566953612,-0.073980052962416762,0.33180038927578193,0.37088108659878155,0.11306121533245825,0.41607881752762715,0.45698802705810931,0.040908784583124094,0.48700883404004991,0.54747948914415001,-0.013509872609565331}},
  {{0.41715924605124105,0.45860487777816972,0.04144714753419932,-0.09857048042637874,0.30126287435029059,0.34501406002160201,0.14232212682901232,0.41714590359304349,0.45861005153565182,0.041463253596854543,0.50927071925057255,0.58005349950671525,-0.027788170824167832}},
  {{0.41824783249173308,0.46026100044011264,0.042015506338203716,-0.12310155581592026,0.26874837546482822,0.31990948609104025,0.17426312271600819,0.418235521307049,0.46026804446163333,0.042031019303459212,0.53052544766445642,0.61299045949646336,-0.04063701049040104}},
  {{0.41935714577763955,0.461950534622391,0.042596692162908963,-0.14755897725022787,0.23410336924445413,0.29564695332860824,0.2091030130210402,0.4193461143642141,0.46195974566083903,0.042611397902356254,0.55087003959495773,0.64625384578270872,-0.05217563337027855}},
  {{0.42048563343226386,0.46367120112484045,0.043189955591486986,-0.17192879123815141,0.19717551892369303,0.27231320050411445,0.2470669198060442,0.42047608437921924,0.46368282254584092,0.043203677383936448,0.57039194192858667,0.67981041267750186,-0.062510778546638474}},
  {{0.42163171370148211,0.46542066632212947,0.043794521159096482,-0.19619745354695797,0.15781971368069156,0.25000238318372831,0.28838056525162958,0.42162380209733108,0.46543488598885846,0.043807120911471653,0.58917003142062341,0.71362992591209862,-0.07173801281092558}},
  {{0.42279378427163383,0.4671965553071713,0.04440959293324348,-0.22035188557794311,0.11590629650601345,0.22881608856373675,0.33326211499924496,0.4227876184874938,0.46721350621872282,0.044420970474665609,0.60727554046326382,0.74768494504200467,-0.079942930401868201}},
  {{0.42397023109795628,0.46899646525091926,0.045034360000196845,-0.2443795257437584,0.071331803007557149,0.20886296783633032,0.38191112309047942,0.42396587551382398,0.46901622846216995,0.045044450809269512,0.62477290183403633,0.78195064707145379,-0.087202225506702064}},
  {{0.42483308975489747,0.470317899499749,0.045493898704606149,-0.26175071735084404,0.037240842181786346,0.19520533312821281,0.41971564199948808,0.42483005550689579,0.4703397191667103,0.045503042341465405,0.6371379756365716,0.8069661828030168,-0.091922949335985063}},
  {{0.4644553941289547,0.53213084335977878,0.067675449655880057,2.8216952351692315e-07,0.46443764923329695,0.53213276086674721,0.067695105950098589,0.46444021303313426,0.53213243755848538,0.067692217348337982,0.46445799073559829,0.53213052312593845,0.06767252432539482}},
  {{0.43821782306090645,0.50083207494958382,0.087294427994112425,4.1770308379906494e-07,0.46350338545876313,0.53064915602144913,0.067145909841536067,0.4875620333023572,0.56095662566861892,0.048714412581378284,0.46352332617281927,0.5306470091272093,0.067123711557052115}},
  {{0.41060970925046303,0.47014632785644261,0.10888195141857328,4.8267531431430087e-07,0.46259633601006261,0.52921116015557201,0.066615153041685138,0.50959392541311077,0.5902491393720789,0.031309877803481295,0.46261597520728032,0.52920922426811523,0.066593257078774545}},
  {{0.38150152883724886,0.44013090307769226,0.1326098981691714,4.7213747492211621e-07,0.46171881915993052,0.52782101779638002,0.066102770920568543,0.5306221144413793,0.61996806077195632,0.015365419364820707,0.46173826522609396,0.52781941847193314,0.066081087769617533}},
  {{0.35075355723801244,0.41084809666889205,0.15866548775961345,3.8388100501464765e-07,0.4608717926535158,0.52648014891924899,0.065609224700401703,0.55072628568374216,0.65007429405423445,0.00077705728197934661,0.46089115670519093,0.52647900906851053,0.065587661281709717}},
  {{0.31821765917580752,0.38236618131825401,0.18725054265793778,2.1789800850345085e-07,0.46005611606497882,0.52518981701475798,0.065134914534869373,0.56998062848695408,0.6805317513631125,-0.012550900148382163,0.46007550761220534,0.52518925009536122,0.065113377237630138}},
  {{0.28373893387877519,0.35475996636720875,0.2185804710973305,-2.3721338196953345e-08,0.45927254676516571,0.52395112387593257,0.064680178452162063,0.58845405802179185,0.71130715768684649,-0.024706341226531665,0.45929206984484838,0.5239512273674749,0.064658575739570234}},
  {{0.24715845939413675,0.32811133918583929,0.25288212890312561,-3.3696881482355962e-07,0.45852173680596042,0.52276500587245145,0.064245291978220639,0.60621049329531251,0.74236988075731314,-0.035769863727999958,0.45854148683111057,0.52276585529694475,0.064223536356546054}},
  {{0.20831750078250824,0.30250973347703886,0.29039014046941458,-7.1611551311039249e-07,0.45780423079822685,0.52163223178652141,0.063830468382862798,0.62330916716624152,0.77369178434487429,-0.04581529249091873,0.45782429224392096,0.52163387540426887,0.063808477633983993}},
  {{0.16706359964412129,0.27805244521750477,0.33134118154724607,-1.1538733407984814e-06,0.45712046483934177,0.5205534022465419,0.063435859484095289,0.63980495103088719,0.80524710292468316,-0.05491018580908217,0.457140909770125,0.5205558564513173,0.063413557160607092}},
  {{0.12325897903318274,0.2548446865608533,0.3759656796091233,-1.6414855027059423e-06,0.45647076651790902,0.5195289507456099,0.063061556947163172,0.65574868209262838,0.83701233555470544,-0.063116320199169129,0.45649165387265644,0.51953219613215096,0.063038872212828501}},
  {{0.089769571837557058,0.23883142519264422,0.41081301539558857,-2.0206928588552565e-06,0.45602021907702561,0.51881889154466854,0.062802360793895479,0.66701362274829235,0.86021124103297086,-0.068553542687510627,0.45604145626042597,0.5188226761131246,0.062779357440118921}},
  {{0.46352064562369771,0.53064717372487658,0.067126635494859366,0.024680461490860017,0.48755979446428399,0.56095769774637061,0.048717725390905943,0.46350604921500821,0.5306488973101684,0.067142644512580507,0.43822160811085115,0.50083164693521387,0.0872902085023569}},
  {{0.46261297748296437,0.52920895724789629,0.066596388982010174,0.049345621773850386,0.5095920042334684,0.590250987381016,0.031313649200406288,0.46259931455986181,0.52921124063347791,0.06661134834692356,0.41061475472926517,0.47014576325946045,0.10887633412418474}},
  {{0.46173473518699609,0.52781845678062711,0.066084615392288507,0.073980816344118294,0.53062050806851879,0.61997071666975356,0.015369684142005418,0.4617223207611853,0.52782169795568623,0.06609826652405075,0.38150790855786049,0.44013016854250447,0.13260277587266239}},
  {{0.46088689598639454,0.52647711356579607,0.065591762095034589,0.098571244078382567,0.55072499673055164,0.6500777925961656,0.00078184756019139957,0.46087601179245796,0.52648167020279724,0.065603872569053576,0.35076134704464529,0.41084715561208557,0.15865674800575055}},
  {{0.46007034123970103,0.52518621446076152,0.065118214042763509,0.12310231948079603,0.56997966506080633,0.68053613118791156,-0.012545553863514891,0.46006122792819243,0.52519239458797662,0.065128583845010926,0.31822693616216607,0.38236499418063469,0.18724006877051586}},
  {{0.45928585130563859,0.52394688525810074,0.064664293514096111,0.14755974067198055,0.58845343383243354,0.71131246242843749,-0.024700409039618693,0.45927870325219111,0.52395494113443464,0.064672759254667006,0.28374977518417788,0.35475849084093719,0.21856814361198323}},
  {{0.45853410143413886,0.52276008558647091,0.064230260472505046,0.17192955415472139,0.60621022784641265,0.74237616019183361,-0.035763315397475084,0.45852906424356527,0.52277021085281128,0.064236697485164723,0.24717094049550373,0.32810953043614238,0.25286782750028292}},
  {{0.45781565880730024,0.52162660556561502,0.063816313432328339,0.19619821568097781,0.62330928603732361,0.77369909558951444,-0.045808096511447204,0.45781282932712464,0.52163893542874473,0.063820635896127811,0.20833169321075345,0.3025075443900076,0.29037374651078501}},
  {{0.45713098082614517,0.52054706431455477,0.063422590738246604,0.22035264662562287,0.63980548625418066,0.80525551170435439,-0.054902308521392162,0.45713040928683496,0.520561678285691,0.06342475011438356,0.16707956807757596,0.2780498267108466,0.3313225813003382}},
  {{0.45648041467656086,0.51952191032970574,0.063049172186287208,0.24438028536253509,0.65574967262228578,0.83702191754121902,-0.063107724920115155,0.45648210846150378,0.51953883690743907,0.063049154355833761,0.12327677776444927,0.25484158799042406,0.37594476819624506}},
  {{0.45602927752089512,0.51881135586929772,0.062790606332919052,0.26175147537355542,0.66701496761972823,0.8602217246710514,-0.068544398267273807,0.45603258975165378,0.5188299425277032,0.062789023800381608,0.089788717895559977,0.23882795173352561,0.41079038432077514}},
  {{0.48944611020908535,0.56399195545121428,0.049865668612326795,8.0776268599325627e-08,0.46540178993329534,0.53366228633377433,0.068260408380780804,0.44014034291218929,0.50382365231009896,0.088363482004461022,0.46542262583369304,0.53366007160508444,0.068237367019584494}},
  {{0.51329878540151075,0.59636675329215505,0.033722634482172872,-1.7685922452176976e-07,0.46639078636137682,0.53523386467566636,0.06884294216390735,0.41456316797129472,0.47607848996541113,0.11086065098088334,0.46641218981274313,0.53523176766085578,0.068819382015610123}},
  {{0.53611667656157425,0.62921221314579112,0.019115011918611459,-4.8214083765413339e-07,0.46740461077260687,0.53684620253587367,0.069441441256022751,0.38760833596465244,0.44895098645509723,0.13532317030253505,0.46742663947939483,0.53684430008328687,0.069417315590389786}},
  {{0.5579935987733573,0.66248865801111634,0.0059241099526022587,-8.2536224613019544e-07,0.46844190154815601,0.53849722091697227,0.070055179602166437,0.35917038380393052,0.42249905191780152,0.16189961208116016,0.46846459463579077,0.53849556858596126,0.070030456522288967}},
  {{0.5790153703012989,0.69615983301302964,-0.0059575590713905925,-1.1968098705114092e-06,0.4695012381624234,0.54018474150845475,0.070683390517384884,0.32914104309345293,0.39678521883185114,0.19074619170949803,0.46952461612253632,0.5401833729769272,0.070658052862151405}},
  {{0.59926043899706583,0.73019265608974027,-0.016627223203453983,-1.5872721606634329e-06,0.47058114974928061,0.54190649973127325,0.071325271748264599,0.29741119917963471,0.37187690623270669,0.22202514101835857,0.47060521548102202,0.5419054276334917,0.071299316161599333}},
  {{0.61880051474525732,0.76455701197434622,-0.026172754116806887,-1.9884400788706273e-06,0.4716801240901114,0.54366015850669025,0.071979990715156206,0.26387365233093646,0.34784662539763528,0.25590221754652226,0.47170486480312374,0.54365937640586481,0.071953426064705533}},
  {{0.63770118747428339,0.79922558480653061,-0.034673513371526805,-2.3931736115077919e-06,0.47279661691704139,0.54544332257840722,0.072646689842788645,0.22842686171171789,0.32477208444122979,0.2925431260277308,0.47282200660502155,0.54544280771001663,0.072619535214554429}},
  {{0.65602251819513113,0.83417372486202079,-0.042201133093380125,-2.7956328618627594e-06,0.47392906139954666,0.54725355318455882,0.073324491906085087,0.19097984918089592,0.30273613616036188,0.33210861880724535,0.47395506358965056,0.54725326960159959,0.073296774403638451}},
  {{0.67381959609901243,0.86937934526533867,-0.048820227728325005,-3.1912907168064868e-06,0.4750758776667372,0.54908838285587847,0.074012505334021234,0.15145840639214542,0.28182649956808664,0.37474806164569724,0.47510244818742664,0.54908828465241788,0.073984257881083454}},
  {{0.68645057555961086,0.89510870561419453,-0.053093034294892615,-3.4715967775977884e-06,0.47591722086951449,0.55043551242207966,0.074518279160421405,0.12141460149747034,0.26739371952876562,0.40773027701934728,0.47594417174285419,0.55043551376010713,0.074489670983970663}},
  {{0.4654199071045485,0.53366026708755265,0.068240452403999882,-0.024679898730859125,0.44013743974072173,0.50382326366059127,0.088365997729530799,0.46540447001436525,0.53366216382007658,0.068257721548719064,0.48944758441984798,0.56399171544351789,0.049863949059900214}},
  {{0.46640912265595075,0.53523156721596532,0.06882282895562393,-0.049345059464743102,0.41455990513224961,0.47607741490702893,0.11086283963933852,0.46639378916114116,0.53523421004779259,0.068840300426068396,0.51329920523029171,0.59636657194245724,0.033722028693850332}},
  {{0.4674230226253745,0.53684345038995318,0.069421296924410902,-0.073980254805386239,0.3876046877162127,0.4489492559022894,0.13532508855808678,0.46740812892097305,0.53684726301774355,0.069438696076438655,0.53611610552380939,0.62921207292805892,0.019115438806560869}},
  {{0.46846024886760435,0.53849384279613899,0.070035128350468864,-0.098570683637602227,0.35916631816338129,0.42249669872099183,0.1619013247802451,0.4684461072795662,0.5384992196480658,0.070052199415031727,0.55799209806422201,0.66248854598409357,0.0059254953317356123}},
  {{0.46951938911890095,0.54018057707590306,0.070663551182800016,-0.12310176047707275,0.32913652162740148,0.39678227846826597,0.19074777278087804,0.46950627901289999,0.54018787203086838,0.070680064337932502,0.57901299903114367,0.69615974095455091,-0.0059552825838226926}},
  {{0.47059898482614432,0.54190140450974134,0.071305754822653278,-0.14755918345874078,0.29740617688673138,0.37187341738971563,0.22202667417250385,0.47058714590679929,0.54191092248615114,0.071321511371372187,0.59925725442861544,0.73019258054008407,-0.016624116380692396}},
  {{0.47169753917825347,0.5436540076422518,0.071960896017674914,-0.17192899910118736,0.26386807770976944,0.34784263045293823,0.25590379668657304,0.47168716738955985,0.54366599933678383,0.07197573151709781,0.61879657251356335,0.7645569541874685,-0.026168871390224072}},
  {{0.47281352534696719,0.5454360133175421,0.072628104933635876,-0.19619766317122714,0.22842067713314143,0.32476762984724894,0.29254485526027268,0.47280477131290022,0.54545067304367056,0.072641890333577319,0.63769654177904889,0.79922555061735934,-0.034668903154626091}},
  {{0.47394539491606735,0.54724500605948689,0.073306491249881034,-0.22035209705358541,0.19097299170942483,0.3027312727383934,0.33211061191393265,0.47393836464352612,0.54726247236897019,0.073319132267760143,0.65601722196181012,0.83417372448513949,-0.042195838143321576}},
  {{0.47509158644233224,0.54907854168693515,0.073995150153587555,-0.24437973912072197,0.15145080921936291,0.28182128271051587,0.37475044085114456,0.47508634386783344,0.5490989002815222,0.074006585220668442,0.67381370110991057,0.8693793930443332,-0.048814285526988056}},
  {{0.47593245953660884,0.55042471469458176,0.074501421687582253,-0.26175092838676806,0.12140643052773348,0.26738828479641719,0.40773301019995073,0.47592852442158734,0.55044718972381235,0.074511966416845876,0.68644427134168273,0.89510879611694083,-0.053086635616838011}},
  {{0.51472270934324649,0.61344398470313011,0.098721275968596853,4.5806769993383237e-08,0.51470411096879476,0.61344603104780193,0.098741915708068798,0.51470673759045904,0.61344567308404196,0.098738929435315065,0.51472537239986149,0.61344363295772419,0.098718253765142386}},
  {{0.48937739153392323,0.58146416822124558,0.1167669530660085,2.1966037732752277e-07,0.51378539007104607,0.61193215788279576,0.098146889673021848,0.53716647195251366,0.64290878841295174,0.081062136878325697,0.51380625281470194,0.61192980524693219,0.098123598444026502}},
  {{0.46289781572958888,0.5501135317938477,0.13656104947932945,3.2808695256235182e-07,0.51289387210372961,0.6104650658953914,0.09757148515746368,0.5587037966011581,0.67286173692843043,0.064812603976999755,0.51291442883398397,0.61046287463553373,0.097548491341084384}},
  {{0.43518554109080809,0.51944212528978428,0.15823710909548616,3.6632673488661849e-07,0.5120315420822823,0.60904685118548418,0.097015821466125404,0.57938680221009642,0.70326636470250892,0.049899034906941142,0.51205189414337804,0.60904494387289154,0.096993044165386566}},
  {{0.40613592030119228,0.489503962498196,0.18193899191129467,3.3248151292702769e-07,0.51119932590658135,0.60767895667317218,0.096480414995863947,0.59927931870840057,0.73408702539593429,0.03623675450967221,0.51121957705507426,0.60767745424329622,0.096457770302605786}},
  {{0.3756395539959872,0.46035762852292378,0.2078200969151949,2.2675716637007787e-07,0.51039805287187889,0.60636266551121132,0.095965716436454768,0.61844157418219214,0.76529072399449605,0.023747125166230839,0.51041830513830244,0.60636168087357711,0.095943120268039764}},
  {{0.34358355794279904,0.43206659340591674,0.23604247651822616,5.1321566531992723e-08,0.50962845187978423,0.60509909578706167,0.09547210942901907,0.63693025740715614,0.79684700466704417,0.012357304134392167,0.50964880188200612,0.60509872784438223,0.095449479989049221}},
  {{0.30985349116829997,0.40469950355346068,0.26677526461742657,-1.8992937415570415e-07,0.50889114855125961,0.60388919673614272,0.09499990994996288,0.65479863651631842,0.82872785406618121,0.0019999634176488387,0.50891168449623059,0.60388952509827198,0.094977169629262975}},
  {{0.27433612822315923,0.37833041741566698,0.30019220087424692,-4.9164073124535805e-07,0.50818666331156559,0.60273374654275003,0.09454936637018925,0.67209671603591781,0.86090761980530806,-0.0073870096575124411,0.50820746280461893,0.60273482708051729,0.094526442994777735}},
  {{0.23692327750615622,0.35303893912159739,0.33646800239442398,-8.4725109576635472e-07,0.5075154104955355,0.60163335176808219,0.094120660130807693,0.68887141888076853,0.89336294346394496,-0.015860817800539155,0.50753653916645569,0.60163521302968148,0.094097487550813555}},
  {{0.19751684904038261,0.32891018881777317,0.37577331765953481,-1.2491915478066195e-06,0.5068776984925808,0.60058844839821146,0.093713906975820202,0.70516678337412553,0.92607270729983748,-0.02347405543383814,0.50689920936338728,0.60059108883152257,0.093690425060181784}},
  {{0.16758954289965949,0.31216041964392599,0.40632204178369324,-1.5650458278737506e-06,0.50643552133552161,0.59986423008115708,0.093432178221162773,0.71672948685704296,0.94998716796351457,-0.028493482904894882,0.50645733513740521,0.5998674163141422,0.093408437618366785}},
  {{0.51380352216777714,0.6119300179200301,0.098126600569234196,0.024680225886745986,0.53716417551398743,0.64290990651072388,0.081065553497763052,0.5137880874083568,0.61193183874752755,0.098143550340544061,0.48938114823311374,0.58146371672252573,0.1167627388237551}},
  {{0.51291141251645633,0.61046267059887904,0.097551662643538997,0.049345387145003208,0.55870182851275407,0.67286364511804342,0.064816482652943888,0.51289684551283532,0.61046506343359386,0.09756764485714825,0.46290272209531147,0.5501129532377329,0.13655555782927137}},
  {{0.51204838562180433,0.60904405681652862,0.096996558734546573,0.073980582706747344,0.57938516274172136,0.70326909742452048,0.049903409793407169,0.51203499191556601,0.6090474294785958,0.097011333158406099,0.43519165804748089,0.5194413897207828,0.15823024914298947}},
  {{0.51121538603984462,0.60767564146486108,0.096461792543444697,0.098571011464260241,0.59927801288498606,0.73409061985131085,0.036241657760948384,0.51120343883250774,0.60768036050228458,0.09647514323256931,0.40614331006568777,0.48950303727243855,0.18193066878533762}},
  {{0.51041326386913666,0.60635873195728551,0.095947800825284812,0.12310208793785711,0.61844061189021016,0.76529522111920811,0.023752587806040129,0.51040299648970811,0.6063651131200406,0.095959541906892695,0.37564827955386654,0.46035647857888257,0.207810212563033}},
  {{0.509642769894737,0.60509447145659201,0.095454952787051683,0.14755951026416994,0.63692965353705777,0.79685245010049377,0.012363356883005701,0.5096343708028005,0.60510277344259622,0.095464932355327964,0.34359368223874276,0.43206518148451306,0.23603093073564585}},
  {{0.50890455171173465,0.60388383371327803,0.094983550151380491,0.17192932496014232,0.65479841114492021,0.82873429911533536,0.0020066374746507349,0.50889816211033745,0.60389425526235307,0.094991652204860194,0.30986507596305113,0.40469779037902354,0.26676195637411737}},
  {{0.50819915097286594,0.60272761969220157,0.094533827787911973,0.1961979877870989,0.67209689465511224,0.86091512241587553,-0.0073796818699547739,0.50819486484978627,0.60274029977889043,0.094539972335570793,0.27434923257681093,0.37832836186111174,0.30017702999806128}},
  {{0.50752700185106558,0.60162645608938725,0.094105954826140412,0.22035242011988715,0.68887203267932862,0.89337156921459215,-0.015852801924760497,0.50752486807698238,0.60164147672618373,0.094110096433215482,0.23693795586093078,0.35303649838841117,0.33645087167211474}},
  {{0.5068884307473599,0.60058079575703649,0.093700036181989826,0.24438006031641815,0.7051678695768655,0.92608253043322419,-0.02346531448461214,0.506888456749784,0.60059818678426991,0.093702161311642856,0.19753314889760956,0.32890731866228295,0.37575413539073754}},
  {{0.50644566522947765,0.59985604718618502,0.09341890562260359,0.26175124783183717,0.71673093982419767,0.94999790970241127,-0.028484188264852463,0.50644723497929545,0.59987513987029317,0.093419580247274911,0.16760704339633134,0.31215721584835493,0.40630132662629564}},
  {{0.53902901673107884,0.64600802813347125,0.082298834646393648,-1.8976137924966743e-07,0.51565183142729365,0.61500644438613727,0.099354540201745986,0.49125580753513881,0.58451459197756983,0.11793895771880489,0.5156735795036772,0.61500411167553337,0.099330438148882885}},
  {{0.56238156707574927,0.67911340843029999,0.067386507514495986,-4.7731510276882429e-07,0.51662446537339313,0.61661002145980726,0.099985447732642521,0.46673748327725467,0.55615906593518272,0.1387669127066434,0.5166467682354724,0.61660784386453615,0.099960851991616986}},
  {{0.58486225285330207,0.7127217206611165,0.05387894239320333,-8.0890931410392629e-07,0.51762172063926526,0.61825525974940976,0.10063342652658663,0.44107571378060423,0.52842705148644842,0.16133185899462585,0.51764463203666822,0.61825330955914382,0.10060829457719368}},
  {{0.60654660421619522,0.74679756149762311,0.041680006905495934,-1.1753012571150535e-06,0.51864227149316555,0.6199400429980485,0.10129767755929535,0.41419171894041196,0.50136958294748313,0.18574880990084583,0.51866582763403812,0.6199383711746056,0.10127198028376731}},
  {{0.62750470853085083,0.78130859940290665,0.030701867621019979,-1.5672281383109109e-06,0.51968473335833631,0.62166215334973818,0.10197735886450368,0.3860057542388356,0.47504122875829863,0.2121374929123416,0.51970895285263086,0.62166078901585464,0.10195108046160911}},
  {{0.64780155603612666,0.81622543326053598,0.020864435038658445,-1.9759063879623395e-06,0.520747671139003,0.62341928463369778,0.10267159105649611,0.3564385445249636,0.44950021129423856,0.24062110370482076,0.52077255598589001,0.62341823597392998,0.10264472819423143}},
  {{0.66749741402729257,0.85152148149177231,0.012094813756425916,-2.3934244766297585e-06,0.52182960797354194,0.62520905638910285,0.10337946304769699,0.32541320074190694,0.4248084801821711,0.27132452749547453,0.52185514536951771,0.62520831267061039,0.1033520234222903}},
  {{0.68664821283186617,0.88717289971105939,0.0043267732883017678,-2.8130043611239964e-06,0.52292903431035476,0.62702902845614927,0.104100037863963,0.29285770837172886,0.40103171289836576,0.3043719120591335,0.5229551990006962,0.62702856280728414,0.10407203837237426}},
  {{0.70530593222766369,0.92315852496468165,-0.002499750482300923,-3.2291301364193857e-06,0.52404441717764683,0.62887671592658456,0.10483235847788337,0.25870807029097764,0.37823920971926539,0.33988347619100312,0.52407117407067649,0.62887648850610645,0.10480382321237401}},
  {{0.72351898098039091,0.95945984481150171,-0.0084391171259880805,-3.637560598676414e-06,0.5251742095029851,0.63074960422638038,0.10557545359530253,0.22291216653492454,0.35650364328709222,0.37797145087489376,0.52520151630215128,0.63074956546105199,0.10554641184121606}},
  {{0.73649896054408537,0.98602393086117346,-0.012226196271532607,-3.9267729051891964e-06,0.52600322719873593,0.63212473884750864,0.10612155687433183,0.19585173446922929,0.34141782198880272,0.40731724952718629,0.52603090248823314,0.63212479988920145,0.10609216873603022}},
  {{0.51567077376412962,0.61500431621769658,0.099333637933258223,-0.024680136081406744,0.49125283771812739,0.58451422787861251,0.11794156482604515,0.51565459938083313,0.61500631776473003,0.099351743075300439,0.53903064934400369,0.64600775359763674,0.082296922468661493}},
  {{0.51664360811833177,0.61660762886299303,0.099964411778439441,-0.049345297820444431,0.46673415800169765,0.55615800810163085,0.13876918121110704,0.51662757263052095,0.61661039675440343,0.099982697032268308,0.56238222302372665,0.67911319044736773,0.067385629198533914}},
  {{0.51764092364413339,0.61825241920331542,0.10061237546810609,-0.073980494194487018,0.44107201472402907,0.52842533269285064,0.16133384000059964,0.51762535372510643,0.61825638790115822,0.10063058541382142,0.58486198658810751,0.71272154340811233,0.053879027629761961}},
  {{0.51866139813150092,0.61993657644006994,0.10127672814554756,-0.098570924099618762,0.41418762310850599,0.50136723758602808,0.1857505608079375,0.5186465974946004,0.61994215061672819,0.10129462476087203,0.60654546880952098,0.74679741346662964,0.04168099107659836}},
  {{0.51970365515991623,0.62165789408955274,0.10195662282151458,-0.12310200206148003,0.38600123396128727,0.47503829345551674,0.21213907803534349,0.51968989573902524,0.62166543711149291,0.10197399203367902,0.62750275585795912,0.78130847359752786,0.030703691813652914}},
  {{0.52076627170854994,0.62341408237260387,0.1026511723418362,-0.14755942622312918,0.35643356751198974,0.449496725410579,0.24062259471553074,0.5207537871474841,0.62342390771436573,0.10266782882758148,0.64779883695505502,0.81622532730013519,0.020867045970959865}},
  {{0.52184778598107473,0.62520278105919913,0.10335945570641886,-0.17192924310830457,0.32540773025849246,0.42480448619827327,0.27132600363339748,0.52183676763706344,0.62521514693138391,0.10337524579706735,0.6674939785395575,0.85152139762146717,0.012098163628204591}},
  {{0.52294670545199562,0.62702157273885106,0.10408052456728473,-0.19619790848430882,0.29285170360116791,0.40102725669737105,0.3043734600489732,0.52293730085456192,0.62703667987499068,0.10409532731345005,0.68664411021790372,0.88717284472549263,0.0043308195705334456}},
  {{0.52406151511404975,0.62886799645151403,0.10481340975122598,-0.22035234372929763,0.25870148697174128,0.37823434077600943,0.33988518979385152,0.52405382860958416,0.62888598872531676,0.10482713635842834,0.70530121115597777,0.9231585100611801,-0.0024950453024369969}},
  {{0.52519068587119977,0.63073956156805422,0.10555712767961642,-0.24437998719910806,0.22290495796240609,0.35649841477189664,0.3779734299893629,0.52518478104604061,0.63076052893192036,0.10556971962686393,0.72351368959338502,0.95945988539264049,-0.0084337858275688911}},
  {{0.52601923549682328,0.6321137161675412,0.10610371112015503,-0.26175117523270602,0.1958440456470821,0.34141236938218583,0.40731948285823211,0.52601463512739244,0.63213686183666762,0.10611546390810414,0.73649327946454224,0.98602401893697655,-0.012220423400707248}},
  {{0.56438439984457078,0.69650127154428665,0.13211687390671611,-2.2365536032215605e-07,0.56436504208880234,0.69650344316730795,0.13213839471536312,0.56436772740245844,0.6965030462735462,0.13213531062187622,0.5643871226737901,0.69650087710912423,0.13211374842926094}},
  {{0.53965365648028485,0.66376293894934724,0.14878945903541416,-1.3898312232599856e-08,0.56345377556665266,0.69495569466188445,0.13150202230842514,0.58639089711739834,0.72668438319720829,0.11561330666812254,0.56347545080278449,0.69495312863367675,0.13147774248302496}},
  {{0.5139784958251945,0.63167979691328413,0.16704663490668514,1.3586100226644666e-07,0.56256912997829123,0.69345549527877781,0.13088661709906871,0.60763066005354838,0.75738479867339714,0.10040880217424,0.56259048513366716,0.69345303822712012,0.1308626381921828}},
  {{0.48728292787302785,0.60029602978222341,0.18699362744642417,2.1943999975559773e-07,0.56171358105736469,0.69200534144536319,0.13029221046481509,0.62814272037591046,0.7885703462145629,0.086447097876436493,0.561734712625924,0.6920031142323767,0.13026845832014916}},
  {{0.45948660892311249,0.56965862251931199,0.20874296421872152,2.3507057562070299e-07,0.56088803448580682,0.69060670172400251,0.12971936504293244,0.64797936283124202,0.82020890498493115,0.073658589292587631,0.56090904135093955,0.69060482457615047,0.12969576275561057}},
  {{0.43050673664778516,0.53981820186745055,0.23241348882325294,1.8302402185630159e-07,0.56009330000161572,0.6892608812429234,0.12916857357469638,0.66719060266160113,0.85227079587399501,0.06197816754169997,0.56011427943750292,0.68925946758746681,0.12914504413772729}},
  {{0.40025905251704069,0.5108291873687415,0.2581295774778859,6.5450638509172117e-08,0.5593300877809142,0.68796901632417351,0.12864025733890636,0.68582416407262137,0.88472873873995073,0.051345130131363298,0.55935113188484697,0.68796816710302489,0.12861672596202006}},
  {{0.36865926399313975,0.48274992085967128,0.28601991108233427,-1.1388071708155653e-07,0.55859900571401511,0.68673207065148456,0.12813476535147017,0.70392551100046896,0.9175578202751532,0.041703053293124327,0.55862019850195876,0.68673186941504727,0.12811116128230055}},
  {{0.33562498269934687,0.45564275239038882,0.31621568383125986,-3.4988817009394627e-07,0.55790055764059665,0.68555083305546916,0.12765237428600873,0.72153791734143435,0.95073547318756002,0.032999640071745495,0.55792197292507795,0.6855513419931728,0.12762863204561944}},
  {{0.30107828024676353,0.42957405362755569,0.34884811715720915,-6.364766192935568e-07,0.55723514258775508,0.68442591695728494,0.12719328906059332,0.7387025665933854,0.98424146711455385,0.025186555230631534,0.55725684265074515,0.68442717388946284,0.12716934908417421}},
  {{0.26494895965211718,0.40461412204105934,0.38404514386609118,-9.6679380078071742e-07,0.55660305502586493,0.68335776146596372,0.12675764403315709,0.75545867319739113,1.0180579115910997,0.018219255511793559,0.55662509001714822,0.68335977772735312,0.12673345276998013}},
  {{0.23767339766651771,0.38721717309483333,0.41129494230420227,-1.229647873325134e-06,0.55616482419338142,0.68261744641326749,0.12645586511215148,0.76739823896400949,1.0428134947406593,0.013664089887401826,0.55618712643084334,0.68262000478527107,0.12643146138179731}},
  {{0.56347266584806299,0.69495339099414022,0.13148082863633773,0.024679955630465749,0.58638853975418448,0.72668555182525907,0.11561683493771122,0.56345650744624554,0.69495530573624342,0.1314985986256656,0.53965740196062761,0.66376245463589956,0.14878522342052353}},
  {{0.56258744242293846,0.69345289471424276,0.13086585473186096,0.049345117699288364,0.60762864158534513,0.75738677105467234,0.1004127956170887,0.56257209927554097,0.69345539770395948,0.13088272749282073,0.51398329576349255,0.6316791897754408,0.16704122140153532}},
  {{0.56173121143059557,0.69200229409762415,0.13027196779944564,0.073980314074293951,0.62814104402766713,0.78857315965989017,0.086451590561572533,0.56171698296513872,0.69200580414379487,0.13028771918877968,0.487288833077065,0.60029527262991911,0.18698695804894849}},
  {{0.56090489674029365,0.69060308051794173,0.12969971869133173,0.09857074365602525,0.64797803609678684,0.82021259965740434,0.073663613867355593,0.56089205064920311,0.69060797407379027,0.12971414719936283,0.45949367092643401,0.56965768589235966,0.20873495793587674}},
  {{0.56010932834197691,0.68925658435415382,0.12914958721642694,0.12310182097336862,0.66718963747983384,0.85227541571267373,0.061983755980389021,0.56009809323748427,0.68926318576776524,0.12916251934687042,0.43051500734770226,0.53981705432899985,0.23240406232628449}},
  {{0.55934523766447708,0.68796396811559801,0.12862198126187319,0.14755924417133887,0.6858235770153569,0.88473433236184362,0.051351314450520699,0.55933579821632506,0.68797254323261803,0.12863327515332748,0.40026858360569734,0.51082779573141579,0.2581186458972905}},
  {{0.5586132538635511,0.6867262212113483,0.12811723662410676,0.17192905977426981,0.70392532347484271,0.91756444185333352,0.041709866228348332,0.55860574849000677,0.68673697440767201,0.12812678385101844,0.36867010615332757,0.48274825035150476,0.28600738897834649}},
  {{0.5579139012195008,0.68554415654561607,0.12763561745992166,0.19619772354857334,0.7215381558130427,0.95074318331406604,0.033007115718328907,0.55790842215229552,0.68555723093451815,0.12764334313037343,0.33563718454313712,0.45564076677920673,0.31620148638058476}},
  {{0.55724759773138477,0.68441840904326146,0.12717731727736634,0.2203521568699191,0.73870326283835896,0.98425033366425996,0.025194729655968168,0.55724419308994444,0.6844338893563614,0.12718317867961554,0.30109188698407441,0.42957171533023136,0.34883216159542196}},
  {{0.5566146549357327,0.6833494361239637,0.12674246040158005,0.244379798090058,0.75545986459148562,1.0180680106051576,0.018228167350043987,0.55661333233938859,0.68336735362674206,0.12674644453028069,0.26496401148871052,0.40461139224683551,0.384027351215391}},
  {{0.55617583577328522,0.68260855027440759,0.12644124825312564,0.26175098413371767,0.76739981444647531,1.0428245393243862,0.013673565067152581,0.55617600161819358,0.68262821761414394,0.12644388127884287,0.2376895224307804,0.38721414111203933,0.41127577515645741}},
  {{0.58824804336345593,0.72985664791078897,0.11692842771579677,-4.9473671101631955e-07,0.56530628152456008,0.69809958061344923,0.13279324319185945,0.54150845192015662,0.66687999688278032,0.15005171872114514,0.56532885652290255,0.69809713102448123,0.13276816361059096}},
  {{0.61131093520551594,0.76379012557601944,0.10313385625418314,-8.1286478516767444e-07,0.56627189456460303,0.69973958108566481,0.13346760940766897,0.51775109115043771,0.63785295070258263,0.16944719034560146,0.56629502550379252,0.69973732950766709,0.13344204911828839}},
  {{0.63364038428583414,0.79826846459387202,0.09064755441015053,-1.1719870861349594e-06,0.56726212166375101,0.70142227427310366,0.13416008339404142,0.49303747597110198,0.60946507998613642,0.1904081263242797,0.56728585898099082,0.70142028880021934,0.1341340034981259}},
  {{0.65529876944171683,0.8332607682832327,0.079391047762201641,-1.5631717108040291e-06,0.56827565804957547,0.70314550203549986,0.13486980336476626,0.46730749238021069,0.58176160149896794,0.21302505632857388,0.56830003529196949,0.70314382911450535,0.13484317723392078}},
  {{0.67634484676761941,0.86873905583447453,0.069292184873117155,-1.977478603692151e-06,0.56931113977626535,0.70490700199771272,0.13559586233169818,0.44050118806397282,0.55479052424155995,0.23739135620766574,0.56933617358176702,0.70490566602735583,0.13556867549962556}},
  {{0.6968339365217926,0.90467821602420095,0.060284836110375307,-2.4064500186099737e-06,0.57036715190796006,0.70670442109853859,0.13633731401947199,0.41255985767833331,0.52860267318599374,0.26360225443127588,0.57039284299243642,0.70670342543533637,0.13630956337497913}},
  {{0.71681814872575678,0.94105598601069407,0.052308582079334365,-2.8424950861065665e-06,0.57144223713657438,0.7085353299006929,0.13709317898979217,0.38342743252640626,0.50325167580222874,0.29175349370150805,0.57146857206881452,0.70853465897540713,0.13706487142740248}},
  {{0.73634663461378724,0.97785295544452977,0.04530840542232753,-3.279144261534197e-06,0.57253490473033397,0.7103972374837485,0.13786245087395924,0.35305221905809164,0.47879389437808634,0.32193958563545166,0.57256185822583816,0.71039685966300581,0.13783360159388325}},
  {{0.75546585481709949,1.0150525962227084,0.039234396022541168,-3.7111726905928633e-06,0.57364363968557175,0.71228760670857227,0.13864410262843183,0.32138902469027675,0.45528828359453921,0.35425159888651597,0.57367117714777094,0.71228747753190469,0.13861473327803467}},
  {{0.774219858155206,1.0526413185585148,0.034041476917231549,-4.1346094183876279e-06,0.57476691193918283,0.71420386962095272,0.13943709274232924,0.28840169624308132,0.43279614940008465,0.38877443094796887,0.57479499201202666,0.71420393508987801,0.13940722956507373}},
  {{0.78764079766169837,1.0801898191728914,0.030797853571479152,-4.4343272230921176e-06,0.57559128275774785,0.71561092408559213,0.14001976234962324,0.26359036998753876,0.41712629482622726,0.41528708879094917,0.57561972689779006,0.71561109106900367,0.13998955969775442}},
  {{0.56532595857886681,0.69809735087884262,0.13277148962005228,-0.024680407842095499,0.54150541106537498,0.66687966382155317,0.15005442809593481,0.56530914597934956,0.69809944964868265,0.13279032652775585,0.5882498277074184,0.72985633872759903,0.11692632932768417}},
  {{0.56629176297197681,0.69973710692594715,0.13344573922026631,-0.049345570427511067,0.51774769705801149,0.63785191791183882,0.16944955290046015,0.56627512221643883,0.69973999210284532,0.13346473856970972,0.61131181193155337,0.76378987490936701,0.10313272458630393}},
  {{0.56728204320866593,0.70141936466172106,0.13413820853927724,-0.073980767669644301,0.4930337162973214,0.60946338237447117,0.1904101893185795,0.56726589490908363,0.70142348272387312,0.1341571318827314,0.63364040059516635,0.79826825813299662,0.090647327923864318}},
  {{0.56829549805635649,0.70314197160697689,0.13484803407180909,-0.098571198470485816,0.46730335119659294,0.58175927532021865,0.21302687195755765,0.56828014048391817,0.70314773862313351,0.13486665910125994,0.65529797187809902,0.83326059585580514,0.079391669710030671}},
  {{0.56933077166431389,0.70490267714969856,0.13557430414128327,-0.12310227736086421,0.44049664598157839,0.55478760766601576,0.23739298204834697,0.56931647210381375,0.70491046698412529,0.13559243078505925,0.67634328137364885,0.86873891166058248,0.069293603397284895}},
  {{0.57038646104407065,0.70669914516458343,0.1363160652276236,-0.14755970248792735,0.41255489200936007,0.52859920674725613,0.26360375372647826,0.57037344940179668,0.70670928068130612,0.13633352011848962,0.69683164898631933,0.90467809887871531,0.060287004258986678}},
  {{0.57146112377525837,0.70852896710260471,0.1370723286500134,-0.17192952037786999,0.38342201752039556,0.5032477027236294,0.29175493544875714,0.57144958864252293,0.70854171465843085,0.13708896783194818,0.71681518451147264,0.94105589929142364,0.052311457748238886}},
  {{0.57255328594326327,0.71038967552228016,0.13784207743327392,-0.19619818679802625,0.35304632625918497,0.47878946078969364,0.3219410444454418,0.57254337305923808,0.71040524269041994,0.13785778735810289,0.73634303906092846,0.97785290715435891,0.045311951234801966}},
  {{0.57366145028816373,0.71227875799704599,0.13862427320300474,-0.22035262312309917,0.32138262346851565,0.45528343865483301,0.35425315457235507,0.57365326313858622,0.71229729418256216,0.13863897021410357,0.75546167322429747,1.015052598881891,0.039238579161830552}},
  {{0.57478410450998596,0.71419367128635425,0.1394178629799237,-0.24438026770067758,0.28839475455575209,0.43279094533548479,0.38877616780244623,0.57477770666301942,0.71421527070916968,0.13943149157420021,0.77421513584217672,1.0526413890682684,0.034046268928332082}},
  {{0.57560800975800863,0.71559972442493147,0.14000099492848703,-0.26175145510391612,0.26358301778072518,0.41712086607529802,0.41528900953964731,0.57560292285237791,0.7156235678869437,0.1400138324261255,0.78763570615466871,1.0801899463452433,0.030803075717565291}},
  {{0.61388049231930486,0.78155001992012008,0.16766953224002196,-5.2467595356500702e-07,0.61386044390111938,0.78155231864056163,0.16769186426321822,0.61386319186655991,0.7815518768661508,0.16768867243104818,0.61388327735504111,0.78154957257053603,0.16766628952746992}},
  {{0.58953753043661472,0.74795715558070941,0.18309980184708607,-2.7939574192992712e-07,0.61294939493766554,0.77996700662535223,0.1670176943596027,0.63563772146860043,0.8125497811579202,0.15223188041312227,0.61297180691079411,0.77996421128272986,0.16699248955792065}},
  {{0.56440889450871767,0.71505488517105298,0.19999132475877027,-8.8696603675350836e-08,0.61206437848941231,0.77842887406812822,0.16636470437461015,0.65674895213550744,0.84410395066060939,0.13800966203590645,0.61208644669856205,0.77842612986599913,0.16633981126119171}},
  {{0.53843484053096902,0.68288310473878966,0.2184287901770646,3.8820068635055906e-08,0.61120858801352329,0.77694212929102735,0.16573392450065594,0.67724400080383973,0.87618619828743527,0.12496166928960278,0.61123040582396548,0.77693955660435265,0.16570927433986854}},
  {{0.51155212354538371,0.65148234804892424,0.23850117573047511,1.013828402442698e-07,0.61038291789275179,0.77550826974133746,0.16512595795560139,0.69716681115966606,0.90876833773061338,0.11303057327525896,0.61040458124748864,0.7755059893746612,0.16510147934721789}},
  {{0.48369653333961971,0.62089620021709968,0.26030169128127306,9.9219492438657129e-08,0.6095881664716245,0.77412862528436988,0.16454133409656954,0.71656004862312539,0.94182456480089327,0.1021624898495534,0.60960976997426475,0.77412675239456397,0.16451695544937914}},
  {{0.45480369551721889,0.59117133177674186,0.28392707991007837,3.4390523748892789e-08,0.60882503256013509,0.77280435276120596,0.16398050666819358,0.73546504212797559,0.9753314821893001,0.092306994619471741,0.60884666596685943,0.77280299129207164,0.16395615838918134}},
  {{0.42481015085079954,0.56235751477101914,0.30947661941729265,-8.9483363740550796e-08,0.60809411282887915,0.77153643211861511,0.16344385285522925,0.75392177405513972,1.0092681344241985,0.083417103203126314,0.60811585818167435,0.77153567006694801,0.16341946909447011}},
  {{0.39365476472843081,0.53450760553638532,0.33705075652218536,-2.6754587194891591e-07,0.60739590015736267,0.7703256641894185,0.16293167309851603,0.77196890938511586,1.0436160547717643,0.075449228115871694,0.60741782968032143,0.77032556987168133,0.16290719296493625}},
  {{0.36128051890317769,0.50767747502130856,0.36674930179808368,-4.9403116832210645e-07,0.60673078297625405,0.76917267016564328,0.16244419162216245,0.78964385698098649,1.0783593257757884,0.068363121661078302,0.60675295775204974,0.76917328951473873,0.16241955985773515}},
  {{0.32763673285272538,0.48192586334263665,0.39866911423443463,-7.6255260660534664e-07,0.60609904561592709,0.76807789276092397,0.16198155761557245,0.80698285757818344,1.1134846552754818,0.062121812592833926,0.60612151497787026,0.76807924757800583,0.16195672477364081}},
  {{0.30237283635760259,0.4639274886745659,0.42330582027593572,-9.798914908026359e-07,0.60566109709833604,0.76731914948621993,0.16166105894835642,0.81939018254864415,1.1392389528360345,0.058097603270599187,0.60568380425516255,0.76732103739964208,0.16163605250553797}},
  {{0.61296895955375652,0.77996452622672585,0.16699567053819458,0.024679652886400859,0.63563529582159894,0.81255100619860976,0.15223553358290134,0.61295216585837176,0.77996653646170311,0.16701417057188261,0.58954128258240635,0.74795662800968332,0.18309551641309374}},
  {{0.61208336661233353,0.77842604573504115,0.1663430828931737,0.049344815664488194,0.65674687589043912,0.84410599279997611,0.13801378321780319,0.61206734734102708,0.77842866642808983,0.16636074682929622,0.56441361779786825,0.71505423392306477,0.19998594395258451}},
  {{0.61122689582086442,0.77693879691042789,0.16571278905193357,0.073980012743657037,0.67724228010541199,0.87618909817664781,0.1249662929729617,0.61121194705338477,0.77694245929939543,0.16572940743382097,0.53844057773312404,0.68288230494200475,0.21842224636000043}},
  {{0.61040045957189859,0.775504301012932,0.16510538119976315,0.098570443029043164,0.69716545610524905,0.90877213908203258,0.11303573305291699,0.61038684596158754,0.77550939272221997,0.16512076569790707,0.51155891771917594,0.65148137287868857,0.23849339902715633}},
  {{0.60960487622841641,0.77412391428190774,0.16452137660009822,0.12310152105408106,0.71655907350726744,0.9418293153077506,0.10216821909416032,0.60959282377563528,0.77413076932186997,0.16453536502792529,0.48370442757990328,0.62089502121352347,0.26029261014955857}},
  {{0.60884086555924943,0.77279882094588281,0.16396121648521156,0.14755894496815958,0.73546446568558344,0.97533723441937681,0.092313327135202655,0.6088305568382939,0.77280771315807129,0.16397367617636446,0.45481273254259064,0.59116991908252969,0.28391662179085531}},
  {{0.60810904514267683,0.77153002791542569,0.16342526569685467,0.17192876129938622,0.75392161970574723,1.009274946683685,0.083424073846407598,0.60810061704938978,0.7715411679425157,0.16343609518598939,0.42482037241452564,0.56235583729454941,0.30946471148641302}},
  {{0.60740992787457315,0.77031836134485021,0.16291381299465441,0.19619742581670116,0.77196920548476311,1.0436239919474448,0.075456873386630777,0.60740347171560127,0.77033189686180115,0.16292294211102101,0.39366621084160497,0.53450563105601123,0.3370373265718285}},
  {{0.60674392066539118,0.7691644651690992,0.16242707195695669,0.2203518598961304,0.78964463709138211,1.0783684601731776,0.06837148027239584,0.6067394842275593,0.76918048386042415,0.16243446056548747,0.36129322686595244,0.50767517025486864,0.36673427927576446}},
  {{0.60611132435170612,0.76806880163439606,0.16196518241138447,0.24437950188636681,0.80698416076441892,1.1134950674760469,0.062130926030851949,0.60610891548544321,0.76808733626024417,0.16197081810951308,0.32765073609767653,0.48192319400963762,0.39865243146305807}},
  {{0.60567278338085706,0.7673094405276949,0.16164522012968413,0.26175068702250692,0.81939189168997906,1.1392503468729887,0.058107294456094423,0.6056718240472162,0.76732978179386957,0.16164959381117086,0.30238780231170537,0.46392454003938333,0.42328789559198787}},
  {{0.63750342748870736,0.81580601927984531,0.15362241492521253,-8.3329593771451539e-07,0.6148030745833245,0.78319065005761568,0.16838753862255521,0.59138536173562939,0.75115026866931578,0.18444508103458582,0.61482642405224197,0.78318808144386998,0.16836152744766922}},
  {{0.66045814780113288,0.85068649604922297,0.14088301396662423,-1.1837372357558256e-06,0.61576951147126213,0.78487239733111491,0.16910284454212443,0.5681513593376134,0.72137306099519383,0.20256703297005133,0.61579343109980511,0.78487007743469295,0.16907635564610313}},
  {{0.68280194158763852,0.88616512284910609,0.1293826550649686,-1.5725503112180335e-06,0.61676073364576123,0.78659802504972032,0.16983727257993225,0.54411615547056513,0.69226023962359107,0.22212460716513061,0.61678527106209247,0.78659601798900314,0.1698102702071386}},
  {{0.70458787919676524,0.92221617449800886,0.11905734378315327,-1.9909927858096492e-06,0.61777544547829677,0.78836532762150924,0.17058990434741783,0.51923288318293936,0.66385172400061421,0.24318978892528353,0.61780063175841871,0.78836367526094375,0.17056236408131617}},
  {{0.72586678917822589,0.95881689638721979,0.10984808242625588,-2.4303458182221401e-06,0.61881229145987127,0.79017199216903666,0.17135977396901511,0.49345554582579654,0.63618973303520654,0.26583620834636729,0.61883814117842617,0.79017071385985738,0.17133168257879494}},
  {{0.74668736581732209,0.99594755816922764,0.10170074820792628,-2.8823976306256459e-06,0.61986986431699065,0.79201561237278728,0.17214587434744333,0.46673985533602136,0.60931873949597493,0.2901383244157526,0.61989637657900243,0.79201470610691804,0.17211722899032136}},
  {{0.76709632120791882,1.0335915347546969,0.094565957411888418,-3.3398200482904197e-06,0.62094671357216857,0.79389370310178464,0.17294716365355695,0.43904426927458584,0.58328539518544487,0.31617037791092906,0.62097387380788005,0.79389314777325981,0.17291797058115096}},
  {{0.78713857294308587,1.0717354175005609,0.088398928027767623,-3.7964148325199501e-06,0.62204135444488762,0.79580371564830465,0.17376257193597647,0.41033124856843045,0.55813841540423303,0.3440050789835315,0.6220691367017086,0.79580347404773144,0.17373284488409194}},
  {{0.8068574612880397,1.1103691590314839,0.083159351034072973,-4.247229732831996e-06,0.62315227696529474,0.79774305334930029,0.17459100776060074,0.38056875291236564,0.53392840933922492,0.37371199851124187,0.62318064643050042,0.79774307551486789,0.1745607662005999}},
  {{0.82629499216942759,1.1494862560689099,0.078811278873317639,-4.6885618421300947e-06,0.62427795515813134,0.79970908735604407,0.17543136480329449,0.34973198180269843,0.51070764130954771,0.40535563967483995,0.62430687068204105,0.79970931395383582,0.17540063220780075}},
  {{0.84026455605318473,1.178208785702104,0.076193060976491297,-5.0008789400300181e-06,0.62510421356728307,0.80115277313014965,0.17604877864786608,0.32664471030359876,0.49448761593516199,0.42959407078205036,0.62513349604931989,0.80115310509649895,0.17601770649909831}},
  {{0.61482342492939279,0.78318832377947789,0.16836499637307714,-0.024680711943667451,0.59138224180099219,0.75114997434869712,0.18444790843040937,0.61480604814515549,0.78319051422126762,0.16838448873929349,0.63750536319262341,0.81580567426246953,0.15362012940685274}},
  {{0.61579005365206918,0.78486985486129113,0.16908019749411418,-0.049345875277751125,0.5681478871381227,0.72137206232572049,0.202569507952475,0.615772879108344,0.78487285072317969,0.1690998392872336,0.66045923828602726,0.85068621583243298,0.14088163900982184}},
  {{0.61678133012200298,0.78659506717026217,0.16981462658699562,-0.073981073286421672,0.54411232371570883,0.69225857397207846,0.22212677439832862,0.61676467532412005,0.78659932860218262,0.16983419490120177,0.68280222822711611,0.88616489456947023,0.1293821364114297}},
  {{0.61779596223785238,0.78836176090366472,0.17056736369752742,-0.09857150487483822,0.51922868176990378,0.66384942983000794,0.24319169698774748,0.61778012275439254,0.78836771693768304,0.17058665064254555,0.70458740328556058,0.92221598934384541,0.11905763129991839}},
  {{0.61883260255567307,0.79016763530914047,0.17133743860404732,-0.12310258457634145,0.49345096204900901,0.63618685045166723,0.26583791006745966,0.61881784346379998,0.79017567173451597,0.17135625698854981,0.72586559207939227,0.95881674991080768,0.10984913027154541}},
  {{0.61988985570933341,0.79201030156429308,0.1721238374661371,-0.14756001053986886,0.46673487411577524,0.60931531066520672,0.2901398770621863,0.61987640525930454,0.7920207518803658,0.17214202496377792,0.74668548909794663,0.9959474505103898,0.10170251492026094}},
  {{0.6209662860665669,0.79388729614278153,0.17292550983430019,-0.17192982929239065,0.43903887343061393,0.58328146462282027,0.31617184320200009,0.62095433176677695,0.79390043588724379,0.1729429315089307,0.76709380675464667,1.0335914707729765,0.094568405928077345}},
  {{0.62206042562664865,0.79579609463943002,0.17374137585026592,-0.1961984966005986,0.41032541917079646,0.55813403015136087,0.34400652291551281,0.62205011269517241,0.79581213903201131,0.17375792508841734,0.78713546305557924,1.0717354068248359,0.088402025640353293}},
  {{0.62317078213884403,0.79773412598834914,0.17457033348276188,-0.22035293383660884,0.38056246974607133,0.53392361904358343,0.37371349097127782,0.62316221406256567,0.79775323054129554,0.17458593151765275,0.80685379875345631,1.1103692160445371,0.083163069302564077}},
  {{0.62429584738660648,0.79969878695982344,0.17541126566723181,-0.24438057934284221,0.34972522398332689,0.5107024982239684,0.40535725382386878,0.62428908819481843,0.79972105051552989,0.1754258599662783,0.82629082032449064,1.1494863998500056,0.07881559350561583}},
  {{0.62512164388436964,0.80114145232105594,0.17602912315415717,-0.26175176646542259,0.3266375962623968,0.49448225253399974,0.42959581889990855,0.6251162107291901,0.80116603131225861,0.17604297352415604,0.84026003717885933,1.1782090008501693,0.076197798204801229}},
  {{0.66359181296558245,0.86888826016681353,0.20529645488084469,-8.5656733446364367e-07,0.66357112246934291,0.86889069230018978,0.20531955373132929,0.66357394125269165,0.86889019809146184,0.20531623843039376,0.66359466697282299,0.86888774895598919,0.20529307629798743}},
  {{0.63944133345399745,0.83432304813445712,0.2195618914907565,-5.7470284003759313e-07,0.66265422335922819,0.86726399572037849,0.20460983198451166,0.68526690855934114,0.90082607935320413,0.19087899161651725,0.66267732012003655,0.8672609468095196,0.20458373491663473}},
  {{0.6146427002223247,0.80049358506825075,0.23519621913687727,-3.4207995733627987e-07,0.66176233161891818,0.86568210101418208,0.20391993048229062,0.70640407226761703,0.93336423612055974,0.17761482734554207,0.66178505077559835,0.86567903722307737,0.20389416224250084}},
  {{0.58914842598292294,0.76743745592279689,0.25226955619878461,-1.7046209231287269e-07,0.66090000127664428,0.86415314730217907,0.20325345586146509,0.727027386602348,0.96648509267338123,0.16547717773645762,0.66092243454489574,0.86415018976941937,0.20322795216343542}},
  {{0.56290728346065733,0.73518877197982935,0.27085244014210091,-6.1728137590798072e-08,0.66006812264752235,0.8626786647480077,0.20261104854936721,0.74717503022263132,1.0001652191025516,0.15441923531259039,0.6600903646783528,0.86267593622701344,0.20258574241888083}},
  {{0.53586810636920801,0.70378438062181758,0.2910182991726849,-1.5777329627178044e-08,0.65926748923747536,0.86126001119433626,0.2019932711958298,0.76688470640213902,1.0343836927743171,0.14439695962958465,0.65928963372539173,0.86125762994638067,0.20196809528682003}},
  {{0.50798042732545723,0.67326380376028661,0.31284282073852071,-3.0694250742116472e-08,0.65849879433311609,0.85989836665039665,0.20140060676311161,0.7861935834674626,1.0691222029061589,0.13536917342522037,0.65852093051053251,0.85989644086309025,0.20137549542959168}},
  {{0.47919530739091121,0.64366916442233468,0.33640311333723055,-1.0302537198235848e-07,0.65776262848531264,0.85859472938754522,0.20083345745792641,0.80513828132680187,1.1043651707109743,0.12729763147246165,0.65778483823978018,0.85859335245865631,0.20080834842954479}},
  {{0.44946638511635723,0.61504509006006702,0.36177662164241953,-2.2811380035499385e-07,0.65705947794576214,0.85734991372211511,0.20029214446784965,0.82375489864629703,1.1400998887333695,0.12014707187782959,0.65708183368766793,0.85734916059321764,0.20026698004568388}},
  {{0.41875117161360953,0.58743857907976749,0.3890397543266213,-4.0044137662738827e-07,0.65638972409548468,0.85616454952913601,0.1997769084519519,0.84207907663230064,1.1763166834491467,0.11388525853308212,0.65641228739934865,0.85616447410660201,0.19975163620830885}},
  {{0.38701261361463385,0.56089881491367799,0.4182661864386536,-6.1393834694100992e-07,0.65575364387608548,0.85503908348439928,0.19928791072970592,0.86014609680658327,1.213009105951268,0.10848302266125792,0.65577646483601015,0.85503971707182247,0.19926248374999991}},
  {{0.36329407873741387,0.54231453017862419,0.44077161994227976,-7.9107453196389139e-07,0.65531272048317823,0.85425909864781735,0.198949134872799,0.87313168738096625,1.2399649742818435,0.10508211929248273,0.6553357531773375,0.85426025327116628,0.1989235693087974}},
  {{0.6626743996892378,0.86726131840635257,0.20458702509737367,0.02467931860265225,0.68526440461122584,0.90082736813399278,0.19088278704276035,0.66265703969811562,0.86726343035768716,0.20460618812120246,0.63944511021759909,0.83432246531331622,0.21955752619756541}},
  {{0.66178192016799986,0.86567901223526045,0.20389750150729477,0.049344482028498712,0.70640192825041426,0.93336635515076705,0.17761909340601198,0.66176530463538663,0.86568176497124538,0.20391588241653474,0.61464737382156154,0.80049287252184909,0.23519082677393469}},
  {{0.66091889815426574,0.86414948449392082,0.2032314837189495,0.073979679745294125,0.72702561167340729,0.96648808654193552,0.16548194984529357,0.66090332223825932,0.86415332346239682,0.20324888700293653,0.58915403274395906,0.76743659080729587,0.25226307760374367}},
  {{0.6600862420398389,0.8626742903528487,0.20258960178075175,0.098570110660805205,0.74717363731956465,1.0001691357954012,0.15442454849568119,0.66007196950139013,0.86267961590549136,0.20260585164018588,0.56291385965320473,0.73518772972633495,0.27084481448917519}},
  {{0.65928476537424552,0.8612548153208619,0.20197240698929461,0.12310118931066977,0.76688371256083443,1.0343885846346921,0.14440284916800605,0.65927202141192909,0.86126197243078562,0.20198735201221396,0.53587568803302077,0.70378313527963976,0.29100946448886905}},
  {{0.65851518237339945,0.85989226812503727,0.20138037057961888,0.14755861384632613,0.78619301013439036,1.0691281275746456,0.13537567548425464,0.65850414890330689,0.85990153966012683,0.20139388689166404,0.50798904996583394,0.67326232824971854,0.31283271446007899}},
  {{0.65777810440196127,0.85858767531841196,0.20081388320447005,0.17192843079752898,0.80513815466840588,1.1043721920422311,0.12730478371009935,0.65776891784690728,0.85859927894961541,0.2008258760392464,0.47920500553352502,0.64366743070129806,0.33639167292094091}},
  {{0.6570740375636851,0.85734187780582072,0.20027325512678945,0.19619709593410861,0.82375524986318094,1.1401080776994972,0.12015491403494388,0.65706678897110138,0.85735596627699728,0.20028365891796357,0.44947719171670336,0.615043069219259,0.36176378525103509}},
  {{0.65640338148202504,0.85615552939649087,0.1997587170543208,0.22035153063173593,0.842079942290338,1.1763261190513041,0.11389383301466487,0.65639811860888841,0.85617219362336061,0.19976749426795168,0.4187631173223858,0.58743624138899608,0.38902546160998691}},
  {{0.6557664292949259,0.8550290974018302,0.19927042155522018,0.24437917323687577,0.86014751920021504,1.2130198761695627,0.10849237512347112,0.65576316019467973,0.8550483717215227,0.1992775605493424,0.38702572590632722,0.56089612984587767,0.41825037942970106}},
  {{0.6553249035108546,0.85424843950465978,0.19893215219205684,0.26175035779484818,0.87313354268467891,1.239976772965462,0.10509206917925434,0.65532305969254256,0.85426958834927502,0.19893811151832064,0.36330805825426987,0.5423115811176753,0.44075468146157765}},
  {{0.6871541605521484,0.90417954575405612,0.192345208340615,-1.2056179948761978e-06,0.6645226718402254,0.87057966926498187,0.20605698237310255,0.641296708096871,0.83760360096645958,0.22098706719941949,0.66454676766307041,0.87057697657704314,0.20603005716223219}},
  {{0.71016755568332091,0.94015263392101611,0.18063974388174203,-1.5910983417408215e-06,0.66549700582537996,0.87230959644079098,0.20681259074898636,0.61838624398709352,0.80697786300830887,0.23793695067703174,0.6655216991671814,0.87230721360958874,0.20678518229473267}},
  {{0.73268331335431569,0.97679127849748792,0.17012743879301437,-2.0126731316012641e-06,0.6664964675901569,0.87408478166635262,0.20758835426227465,0.59480770085156565,0.77705188317206375,0.25622470579345313,0.66652180370697411,0.87408276895862669,0.20756042951430739}},
  {{0.75474833015056597,1.0140761442789994,0.16075686237504677,-2.4616893717514099e-06,0.66751976069431773,0.87590296524800759,0.20838330114479769,0.57052360110937228,0.74786036549331192,0.2759077130752603,0.6675457683567988,0.87590135976084815,0.20835483758859788}},
  {{0.77640841108435388,1.0519911948549934,0.15248075866691335,-2.9295666752460324e-06,0.66856552772242051,0.87776177665548338,0.20919640975437168,0.54549780803557735,0.71944002319984413,0.29704423701452021,0.66859221936629032,0.87776059223231573,0.20916739519472291}},
  {{0.79770835938996154,1.0905238746469637,0.14525607070122351,-3.4082762271087047e-06,0.66963235839403312,0.87965874869601435,0.21002661516849161,0.51969617875486862,0.69182947622085778,0.31969273857204228,0.66965973123876743,0.87965797727561612,0.20999704691731816}},
  {{0.81869211816415,1.1296653316656073,0.13904395685848481,-3.8907101220738595e-06,0.67071879813176727,0.88159133250755828,0.21087281601834695,0.49308735098763024,0.6650691271690008,0.34391102917572614,0.67074683604540331,0.88159094658418347,0.21084269962899496}},
  {{0.83940295953836841,1.1694106886370712,0.13380981195976838,-4.3709191151856458e-06,0.6718233569818598,0.88355691318245111,0.21173388145536515,0.46564367362418907,0.63920100763242049,0.3697552472997962,0.67185203282453509,0.88355686898777441,0.21170322917227741}},
  {{0.85988371967490185,1.2097593719859272,0.12952330488831792,-4.8442200178797481e-06,0.67294451875805239,0.88555282579692718,0.21260865815612767,0.43734228726732299,0.61426858567869591,0.39727864179149219,0.67297379693913151,0.88555306681603652,0.21257748724577841}},
  {{0.88017708060486122,1.2507155107891932,0.12615844434131476,-5.3071913981174116e-06,0.67408075026487568,0.88757637160035086,0.2134959772838175,0.40816635464260115,0.59031652469678197,0.42653015166695901,0.67411058928642975,0.88757683208756888,0.21346430838758521}},
  {{0.89482844275692341,1.2808588756619954,0.12427926398992563,-5.6348595929900875e-06,0.67491486937822054,0.88906239173145896,0.21414786647741896,0.38641451045803898,0.57355498863232168,0.44889164394349573,0.67494508612992865,0.88906296454649714,0.21411585081824333}},
  {{0.66454365584492459,0.870577249793686,0.20603368962906565,-0.024681047501497539,0.64129349876530772,0.83760335460629876,0.22099003216448537,0.6645257701501216,0.87057952790089055,0.20605378226455731,0.6871562518639095,0.90417916280419519,0.1923427292607858}},
  {{0.66551819216771435,0.87230699968253234,0.20678920081466984,-0.049346211525443578,0.61838268270202412,0.80697690924317145,0.23793955985986151,0.6655005363804174,0.87231010027796185,0.20680943456290948,0.71016885929354923,0.94015232691601369,0.18063812895590156}},
  {{0.66651771829480722,0.87408179930403707,0.20756496714230654,-0.073981410239356213,0.59480378480484031,0.77705026222712548,0.2562270022339716,0.66650060949749612,0.87408619832428081,0.2075851338635194,0.7326838659743069,0.97679103609775797,0.17012663995277702}},
  {{0.66754094126942654,0.87589939480304513,0.20836001547050995,-0.098571842550043032,0.57051932523874527,0.74785811844788974,0.27590974292756787,0.66752467484471112,0.87590553627206269,0.2083799209893808,0.75474816890374752,1.0140759592095294,0.16075683519883341}},
  {{0.66858651173665296,0.87775742811044211,0.20917332017241522,-0.12310292299163469,0.54549316529638936,0.71943719252905691,0.29704604981587845,0.66857135282832303,0.87776571162321693,0.20919278957265022,0.77640757366017776,1.0519910642833075,0.15248146260476758}},
  {{0.6696530313617397,0.87965345011900176,0.21000381008379135,-0.14756034971330903,0.51969116039601038,0.69182610619994434,0.31969438737001049,0.66963920853864034,0.87966422149258616,0.21002269158930181,0.79770688418625357,1.0905238004792066,0.14525746922980581}},
  {{0.67073906049440246,0.88158493436396435,0.21085037582016458,-0.17193016924153917,0.49308194685084816,0.66506526414603084,0.34391257050024482,0.67072676181981616,0.88159847976413808,0.2108685431482859,0.81869004441096505,1.1296653207583678,0.13904601757039414}},
  {{0.6718431260848301,0.88354929118205106,0.21171187729383031,-0.19619883734153168,0.46563787249123684,0.63919670018390029,0.36975674097035849,0.67183249753978469,0.88356583466502392,0.21172923052573819,0.83940032740379522,1.1694107529356748,0.13381250659734278}},
  {{0.67296372983017538,0.88554388228246261,0.21258715127526501,-0.22035327538261945,0.43733607728226254,0.61426388466707249,0.39728015055121163,0.67295487583468294,0.88556358639302546,0.21260361641562012,0.85988057035839571,1.2097595286095566,0.1295266093365835}},
  {{0.67409935649609776,0.88756603561351144,0.21347501886551051,-0.24438092170276401,0.40815972383668081,0.59031148324949967,0.42653174063582955,0.67409234213816493,0.88758900448364308,0.21349054634506889,0.88017345642747313,1.2507157820899091,0.12616233859772125}},
  {{0.67493301954490814,0.88905101905458472,0.21412733153895974,-0.26175210877479749,0.38640756788513086,0.57354973623493677,0.44889333179309721,0.67492735456175734,0.8890763822881329,0.21414216336149869,0.89482449650782692,1.2808592406179464,0.12428357812184612}},
  {{0.71387307397053257,0.95887748707698173,0.2450044245766296,-1.2192495975616109e-06,0.71385177277414735,0.95888006285083394,0.24502826671390424,0.71385467188886531,0.95887950697323932,0.24502480918259564,0.71387600422887576,0.95887689813868493,0.24500088805968626}},
  {{0.68973680233440271,0.92319539579681864,0.25813877036541916,-8.9878509207905359e-07,0.71292407614842102,0.95720837033866168,0.24428432764995137,0.73562487946626942,0.99190449202798403,0.23159943344409142,0.71294782286265967,0.95720503432279536,0.24425734584335709}},
  {{0.66507555122496131,0.88830476275093528,0.27257454595273961,-6.2206558959314377e-07,0.71201902854151367,0.95557559758533606,0.24355667648239857,0.75693876409619343,1.0255879080139025,0.21930380740241612,0.71204235257645265,0.9555721693958521,0.2435300462550839}},
  {{0.63985204409927654,0.8542438357997596,0.28837231814275355,-4.048864704981212e-07,0.71114408454598388,0.953997578256362,0.24285372175193182,0.77783704224310568,1.0599237121810019,0.20810614152501722,0.71116707736073115,0.95399418116428825,0.24282738252887889}},
  {{0.61402324870482605,0.82103979371510316,0.30558749687078768,-2.4931885889454631e-07,0.71030013662147307,0.95247587973465109,0.24217613942360205,0.79835443283597729,1.0948946407348155,0.1979692541778052,0.71032289311822461,0.95247263997940601,0.24215002786173881}},
  {{0.5875469641863037,0.78872249965636132,0.32427756068975139,-1.5545532985915758e-07,0.70948797899537608,0.95101189161666466,0.24152452366321842,0.8185259216123244,1.1304863295669321,0.1888583809766321,0.70951059359712954,0.95100893216213722,0.24149857581962703}},
  {{0.56038231746697842,0.75732434600536636,0.34450147321250585,-1.2156827051727012e-07,0.70870830431265908,0.94960682012766773,0.24089938478750833,0.83838673584401713,1.1666875339122154,0.18074135173025974,0.70873086740334634,0.94960425494364376,0.24087353808230444}},
  {{0.53249039738126513,0.72688009691088651,0.36631895628603323,-1.443857872708588e-07,0.70796170118606494,0.94826168418509016,0.24030114809504877,0.85797236825133782,1.2034903793543203,0.17358875276955579,0.70798429615881697,0.94825961341942022,0.24027534292249778}},
  {{0.5038350407346881,0.69742671893919628,0.38978959544337505,-2.1943206598211281e-07,0.70724865270436976,0.94697731319034151,0.2397301535428211,0.87731864876047572,1.2408906521064114,0.16737408460936956,0.70727135375473971,0.94697581943604758,0.23970433444757794}},
  {{0.4743837827799367,0.66900318933604541,0.41497175405476439,-3.4138071207773099e-07,0.70656953593657645,0.94575434659426283,0.23918665621968294,0.89646186432202968,1.2788881382162467,0.16207392496988302,0.70659240663172485,0.94575349230057593,0.2391607726176487}},
  {{0.44410898084856676,0.64165027043890344,0.44192127547248033,-5.0438006249299433e-07,0.70592462244216381,0.94459323523474659,0.2386708275606943,0.91543892891285283,1.3174870237915481,0.15766810763581215,0.70594771501220532,0.94459306118851649,0.23864483403518411}},
  {{0.4215839100274022,0.62247253171185202,0.46263979028379432,-6.4499874208532074e-07,0.70547761045673552,0.9437885804219891,0.23831345887052258,0.92914431500531691,1.3459137707243558,0.15501828795535749,0.70550089033086649,0.94378891329941439,0.23828735998792139}},
  {{0.71294481679881816,0.95720546782939964,0.24426076251868684,0.024678952740247808,0.73562228529633134,0.99190585354848937,0.23160339206188119,0.71292694508216858,0.95720769258320415,0.24428053986320353,0.68974062140202996,0.92319474355450915,0.25813429327389437}},
  {{0.71203915659450157,0.95557220387836317,0.24353346765304715,0.049344116778734036,0.75693654043181768,1.0255901127933407,0.21930823908958752,0.71202201007429933,0.95557511042417964,0.24355251150968069,0.66508019944630148,0.8883039690975606,0.2725690978220966}},
  {{0.71116349561312542,0.95399352397475801,0.24283094314525483,0.073979315094027581,0.77783520148625573,1.0599268095275716,0.208111083169989,0.71114737079908874,0.95399757418601738,0.24284907176957657,0.63985755261790478,0.85424287977598234,0.28836584688126971}},
  {{0.71031874467977363,0.95247102193071431,0.24215385518168855,0.098569746595551816,0.79835299113440183,1.094898683847086,0.19797474280859603,0.71030390643471075,0.95247663081815193,0.24217090516460327,0.61402964831964713,0.82103865277584365,0.30557994915070263}},
  {{0.70950571831931342,0.95100611650693845,0.24150278726561838,0.12310082581952801,0.81852489926505623,1.130491376586799,0.18886445440953969,0.70949239270502629,0.95101364161935509,0.24151861788036774,0.58755428524016073,0.78872115004324883,0.32426888243060614}},
  {{0.70872513030268325,0.94960004414560206,0.24087823872689296,0.14755825091782343,0.83838615770532399,1.1666936489759141,0.18074804921821053,0.70871349988272192,0.94960977865645291,0.24089273486049789,0.56039058962123622,0.75732276301774593,0.34449161007659052}},
  {{0.70797759017933071,0.94825385348320657,0.24028062405987821,0.17192806842029293,0.85797226413763261,1.2034976336420746,0.17359611564605784,0.70796779183964442,0.94826602304170737,0.24029369767845879,0.53249964927168625,0.72687825508042114,0.36630785419630296}},
  {{0.70726360092895812,0.94696840183869424,0.23971027301969872,0.19619673409630278,0.87731905387093223,1.240899124906627,0.16738215693311692,0.7072557260322897,0.94698316489955059,0.23972186326179018,0.50384529950798462,0.69742459212225127,0.38977720113875491}},
  {{0.70658355781351223,0.94574435378794164,0.23916743140942942,0.22035116932019042,0.89646281968980579,1.2788979180348774,0.1620827541836723,0.70657765432247266,0.94576180486643047,0.23917750350999759,0.47439507351578697,0.66900075074611254,0.41495801570037}},
  {{0.70593774845167889,0.94458218184258314,0.23865226249835106,0.24437881243583223,0.91544048190921723,1.3174982095499856,0.15767774526080067,0.70593382455254283,0.94460235699143646,0.23866080580990495,0.44412132587646957,0.64164749264515575,0.44190614334148509}},
  {{0.7054901169524892,0.94377678809813292,0.23829536986296315,0.26174999662980897,0.92914633437291194,1.3459260447471935,0.15502854934395413,0.70548760803972566,0.9437989199122524,0.23830281222775396,0.42159703864063758,0.62246949826984221,0.4626236184314369}},
  {{0.73754666790232926,0.99537144792349297,0.23314460320766106,-1.6128020914009758e-06,0.7148204470473456,0.96063106183153868,0.24581062487422498,0.69161329400706628,0.92657724972967948,0.25964413017890442,0.71484528019888183,0.96062823708977896,0.24578277998948755}},
  {{0.76078270096852396,1.0326174903250072,0.22248945501258532,-2.0370298564394962e-06,0.71580953574198425,0.96241702828574627,0.24660754094030635,0.66884845281425398,0.89498076588376185,0.27547764491573412,0.71583500785260923,0.96241458815440928,0.2465791998832661}},
  {{0.78363101633899712,1.0706148647467522,0.21300332203665842,-2.4953866020280488e-06,0.71682427077331645,0.96424986451051065,0.24742570326049781,0.64553422405202654,0.86413107924474586,0.29257737891943525,0.71685042516069808,0.96424786547660346,0.24739683523353567}},
  {{0.80613521012396483,1.1093526502888644,0.2046464883587554,-2.9792246064600637e-06,0.71786334593332535,0.96612724875410705,0.2482640876061043,0.62163959312542649,0.83405733108703295,0.31098868697075877,0.71789020924852287,0.96612572287234744,0.24823467160646054}},
  {{0.82833888750751095,1.1488239630718378,0.19738305037707154,-3.4800346128157651e-06,0.71892539252470689,0.96804674426210158,0.24912161730289409,0.59713523609496488,0.80479057459521619,0.33075736073308465,0.71895297503374012,0.96804569928486883,0.24909164182804686}},
  {{0.85028579912211244,1.189026335323655,0.19118109153289345,-3.9899231785043409e-06,0.72000898751872,0.97000581382491569,0.24999717014595871,0.57199402494180474,0.77636361616529503,0.35192903277687132,0.72003728435251524,0.97000523479989387,0.24996663234711916}},
  {{0.87202004514620279,1.2299621698260339,0.18601286789714863,-4.5019763046567909e-06,0.72111266218769454,0.97200183518297367,0.25088958557184121,0.54619162592235559,0.74881084373271034,0.37454847131526781,0.7211416553297233,0.97200168717335811,0.25085848999247867}},
  {{0.89358635001542353,1.2716392880929428,0.18185502077652316,-5.0104889219848355e-06,0.72223491110501292,0.97403211709468251,0.25179767197758329,0.51970719451165892,0.72216803577117938,0.39865875512074189,0.72226457184361015,0.97403234861149024,0.25176602903652073}},
  {{0.91503041442255151,1.3140715960193075,0.17868883399731425,-5.5110631561844179e-06,0.72337420138057251,0.97609391583403959,0.2527202140884397,0.49252416748253203,0.69647214428935178,0.42430032080754354,0.7234044929584571,0.97609446257631116,0.25268803846184634}},
  {{0.93639935604324542,1.3572798982941916,0.17650055622896371,-6.000595608743871e-06,0.72452898198485483,0.97818445186222835,0.25365598028750475,0.46463114830348429,0.67176104493186073,0.45150987889874405,0.72455986221949265,0.9781852404204443,0.25362328931852918}},
  {{0.95190610209682813,1.3891762712839431,0.17551900048588109,-6.3472966642805313e-06,0.72537683217623439,0.9797197919406534,0.25434346160650201,0.44391698310530292,0.65444675702539046,0.47228093978787666,0.72540811020195584,0.97972070428689062,0.25431040875751132}},
  {{0.71484204230491433,0.96062855129907176,0.2457866003655092,-0.024681414599480336,0.69160998347939695,0.9265770625603954,0.25964725575732595,0.71482368844681532,0.96063091429493441,0.24580725467901196,0.73754892274268524,0.99537102408406419,0.23314191961335834}},
  {{0.71583135498719219,0.96241439316832533,0.24658342367658548,-0.049346579280619772,0.66884479051026136,0.89497987018419145,0.27548041340807466,0.71581325574831478,0.9624175927712354,0.24660421550084016,0.7607842223884973,1.0326171593467779,0.22248759817922192}},
  {{0.7168461745706185,0.96424688625282684,0.24740158737636542,-0.073981778664913012,0.64553021134226385,0.86412951860761289,0.29257983255420028,0.71682864921068423,0.96425141686235172,0.24742232313547594,0.78363183740324316,1.0706146170752004,0.21300224933002257}},
  {{0.71788519825815689,0.96612371460669355,0.24824006609212695,-0.098572211659997216,0.62163522953314543,0.83405514971218586,0.310990870436888,0.71786854443753056,0.96613003782469586,0.24826056515065234,0.80613536476302583,1.1093524805745736,0.20464616047806944}},
  {{0.71894706543645648,0.96804245425462776,0.24909777955356813,-0.12310329279936265,0.59713051962008656,0.80478781784542697,0.33075932141079245,0.71893155061996949,0.96805098590231753,0.24911787913149694,0.8283384106956917,1.1488238706323779,0.19738343163953667}},
  {{0.72003036514330843,0.97000058670727096,0.24997359983214093,-0.14756072023100478,0.57198895237663938,0.77636033097725321,0.35193082083170091,0.72001622020679579,0.97001168711231978,0.24999315860740398,0.85028472704778035,1.1890263245371719,0.19118215009823147}},
  {{0.72113364379194123,0.9719955130015564,0.25086635895960785,-0.17193054047949891,0.54618619317444017,0.7488070788908201,0.37455013964772887,0.72112105903769974,0.97200948087725092,0.2508852592523112,0.87201841536949498,1.2299622504560097,0.18601457593600992}},
  {{0.72225541315804387,0.97402456824166184,0.25177485675800682,-0.19619920930721629,0.51970139695410256,0.72216384206108908,0.39866035916821124,0.72224453669033017,0.97404163809817124,0.25179300533876053,0.89358420161713004,1.2716394755593887,0.18185735459411254}},
  {{0.72339415860784473,0.97608503657367829,0.25269786872518618,-0.2203536480794259,0.49251800035454851,0.69646757455287123,0.42430191819750818,0.72338509681402774,0.97610537929255015,0.25271519640763945,0.91502778815384533,1.3140719116432364,0.17869177412930148}},
  {{0.72454834751120356,0.97817416647537281,0.25363415384050403,-0.24438129512844128,0.46462460718376047,0.67175615404581146,0.45151152895336261,0.72454116725879714,0.97819789247324951,0.25365061409403228,0.93639629449092199,1.3572803695517046,0.176504087531277}},
  {{0.72539575120193678,0.97970845770791082,0.2543220364590299,-0.26175248234381865,0.44391016885322659,0.65444167024051936,0.47228266514173806,0.72538995204977486,0.97973466669386411,0.25433785236158163,0.95190274812342801,1.3891768696710438,0.17552295546754412}},
  {{0.76507959140873505,1.0519619622049936,0.2868823870197621,-1.6134609990986293e-06,0.76505769695759329,1.0519646961665503,0.28690696666860699,0.76506068658923621,1.0519640672372741,0.28690334532110867,0.76508260478938861,1.0519612775737777,0.28687866674453494}},
  {{0.74078433407238198,1.014984276871556,0.29888011979126028,-1.2515185578329166e-06,0.76411536989166473,1.0502451848389527,0.28612981848847791,0.7870698210580569,1.0862691017174682,0.27451910155803089,0.76413974410352359,1.0502415169403398,0.28610193713056958}},
  {{0.71607809112281173,0.97886553128505205,0.31213277467900818,-9.2741204478583023e-07,0.76319065328272506,1.0485527109211616,0.28536210421431824,0.80871787638752579,1.1213007520392042,0.26323753913053799,0.76321454678266998,1.0485488585464855,0.28533460205398087}},
  {{0.69093363877577008,0.94364946856300647,0.32669635632156424,-6.6204673341875465e-07,0.76229680467892147,1.0469171269426167,0.28462045820119741,0.83004956022391019,1.1570747807386796,0.25304469207353392,0.76232031010686596,1.0469132170901394,0.28459327780425386}},
  {{0.66531300386572112,0.90935518790967318,0.34261313600179982,-4.577566004740909e-07,0.76143472434172821,1.0453400427975164,0.28390559162994922,0.85109850679939991,1.1935824245492201,0.24391296397571444,0.76145793843240195,1.0453362070046439,0.28387867270051675}},
  {{0.63917971189287215,0.87600472385151862,0.35992703728378905,-3.1488103324259168e-07,0.76060521220315536,1.0438228842266084,0.28321812960642667,0.87189944012720721,1.2308186488685504,0.23581718168363069,0.76062823177578698,1.0438192520799123,0.28319141100902739}},
  {{0.61249914866191735,0.84362277879503544,0.37868307492298126,-2.3191275942551178e-07,0.75980896455571489,1.0423668871573895,0.28255860898493385,0.89248823443896919,1.2687825628527494,0.22873488196798886,0.75983188284128034,1.0423635803182303,0.28253203059941856}},
  {{0.58523902770628911,0.81223646869674149,0.39892669787400775,-2.0577033683472675e-07,0.75904657165396505,1.0409730937377331,0.28192747711332439,0.91290203849622786,1.3074779042280116,0.22264660726185334,0.75906947521987278,1.0409702208814162,0.28190098138104014}},
  {{0.55736996899835944,0.78187507195771311,0.42070302033610951,-2.3214200434587214e-07,0.75831851628405422,1.0396423501443002,0.28132509146650242,0.93317946946603092,1.3469136128110277,0.21753622444431917,0.75834148270593793,1.0396400030422237,0.28129862454421384}},
  {{0.52886619312175043,0.75256977184530904,0.44405592636746999,-3.0584842599685567e-07,0.75762517333892387,1.0383753062130745,0.28075172012060834,0.95336088512813721,1.3871045171725702,0.21339128293195844,0.75764826966047794,1.038373557022219,0.28072523261708715}},
  {{0.49970633228380573,0.72435338273088745,0.46902703647438659,-4.2118172874428042e-07,0.75696681040911151,1.0371724168919112,0.28020754301131551,0.97348874745305092,1.4280721665723666,0.21020343167172439,0.75699009234244741,1.0371713165829832,0.28018099032996707}},
  {{0.47809944938994803,0.70455509636971536,0.4882068152460467,-5.2773339136323488e-07,0.75651051170083772,1.036338851294073,0.27983053798722629,0.98810497324865054,1.4583413821212137,0.20848524137412722,0.75653395694570502,1.0363382420943428,0.27980391268090121}},
  {{0.76413663826738998,1.0502420189208961,0.28610550033670706,0.0246785543607724,0.78706712322433936,1.0862705470479339,0.2745232478982611,0.7641182985754309,1.0502443731532147,0.28612585875352431,0.74078821267693384,1.0149835379497378,0.2988754963336579}},
  {{0.76321126894461999,1.0485489530501151,0.28533812167028688,0.049343718994754322,0.80871555966545716,1.1213030534654034,0.26324216077098128,0.76319364636756926,1.0485520440219518,0.28535779162712122,0.71608273573634429,0.97886463279204139,0.312127225196144}},
  {{0.76231666235106998,1.0469126004270572,0.2845968797899282,0.073978917887053214,0.83004764066054604,1.1570779933366175,0.2530498280249005,0.76230005703280901,1.0469169092322934,0.28461569366025047,0.69093907639983565,0.94364839143857027,0.32668983476557689}},
  {{0.76145373761684143,1.0453345990666818,0.28388247668429301,0.098569349948608914,0.85109700430501667,1.1935866079941837,0.24391865397980561,0.76143841750983321,1.0453405578140837,0.28390028379004356,0.66531926089361748,0.90935391154636025,0.34260559539050151}},
  {{0.76062331544167594,1.0438164056181307,0.28319552747860421,0.12310042971470436,0.8718983789958602,1.2308238686531694,0.23582346691210151,0.76060950911736602,1.0438243864749428,0.2832121981076991,0.63918681405171796,0.8760032265037786,0.35991843016752856}},
  {{0.7598261136485791,1.0423592879306065,0.28253655877575906,0.1475578553360451,0.89248764388295088,1.2687888915408108,0.2287418057430268,0.75981400559681067,1.0423695960075974,0.28255198689594507,0.61250712084897951,0.84362103787341192,0.37867335384138845}},
  {{0.75906274374312399,1.0409643194606304,0.28190600786670889,0.17192767334091941,0.91290195320340917,1.3074854227542501,0.22265421579987998,0.75905247221819749,1.0409771896156232,0.28192011248868543,0.58524789371922437,0.81223446095477225,0.39891581581167096}},
  {{0.75833370861125782,1.0396323757211394,0.28130422274545641,0.19619633949649337,0.93317993019794498,1.3469224118570131,0.21754456763484767,0.75832536583471022,1.0396479729795782,0.28131694802176799,0.55737975116145999,0.78187277358600404,0.42069093118967915}},
  {{0.7576394014356912,1.0383641328861852,0.28073146286477435,0.2203507751739717,0.9533619393860544,1.3871146986697578,0.21340041517537847,0.75763303578381458,1.0383825559003854,0.28074277711123519,0.52887691181520802,0.75256715849520506,0.44404258543965247}},
  {{0.75698010585151942,1.0371600685682503,0.28018790057359255,0.2443784187127801,0.97349045024927061,1.4280838454049973,0.21021341281143385,0.7569757255526498,1.0371813553821505,0.28019779445892579,0.49971800538670524,0.72435042949396289,0.46901240101035457}},
  {{0.75652316175020562,1.0363256840615132,0.27981133911223155,0.26174960272165826,0.98810718503677475,1.4583542274838481,0.20849588192194871,0.75652020037882661,1.0363490282670644,0.27982021017300279,0.47811183159856535,0.70455188904479471,0.48819121595324777}},
  {{0.78904007775184459,1.0898698528119424,0.27614959834875957,-2.0568752250471564e-06,0.76605333016551713,1.0537934871448633,0.28774019619210622,0.74269559205400304,1.0184845348035838,0.30046911722740716,0.76607890759582298,1.0537905190620407,0.28771140543354601}},
  {{0.81267114115226835,1.128615977098002,0.26659950171127988,-2.5246215267371786e-06,0.76706431292990285,1.0556452476145921,0.2885810394379778,0.71990788759993085,0.9857647357148871,0.315202179999024,0.76709058672616082,1.0556427565930608,0.288551733083174}},
  {{0.83602700793798745,1.1682241301883576,0.25821659600291241,-3.024853939258364e-06,0.76810165390850749,1.0575457836807751,0.28944432088667654,0.69668108694844133,0.95385304168284646,0.33115247850998969,0.76812866595162965,1.0575438224978317,0.28941446986433478}},
  {{0.85915102913165653,1.2086951151429846,0.25097313434862151,-3.5488610595475055e-06,0.76916402851542953,1.059492701942669,0.29032896278847148,0.67298822019883908,0.92277217831538139,0.34835490718116063,0.76919180360286299,1.0594912972789197,0.29029854707446051}},
  {{0.88208782700401622,1.250035194127596,0.24484534210678888,-4.0881539126145916e-06,0.77025004768184779,1.0614834890582578,0.29123383209556347,0.64880432610575112,0.89254690591082564,0.36684460209379571,0.77027859397755416,1.0614826418875374,0.29120284032500426}},
  {{0.90488357234706673,1.2922568145714448,0.23981379776281431,-4.6349455331697752e-06,0.77135826611024416,1.0635155267156917,0.2921577477034264,0.62410682952772301,0.86320379204964659,0.38665640412286412,0.77138757657805712,1.0635152142150037,0.29212617627031096}},
  {{0.92758636797411398,1.3353794924699922,0.23586386796987402,-5.1825114932146847e-06,0.77248719102358621,1.0655861075077471,0.29309948796807267,0.59887598734129721,0.83477098247884496,0.40782424866925282,0.77251724560048252,1.0655862861111358,0.29306733974406868}},
  {{0.95024675646110512,1.3794308984233321,0.23298622498523788,-5.7254127824734671e-06,0.77363529130003994,1.0676924515084523,0.29405779838691409,0.57309540229475064,0.80727796433116039,0.43038047588602546,0.77366605952679024,1.0676930606658956,0.29402508120915272}},
  {{0.97291837878020304,1.4244482079483141,0.23117748198439433,-6.2595861869351784e-06,0.77480100685685582,1.0698317233079968,0.2950313993408325,0.54675260223860223,0.7807553159641778,0.45435505765145345,0.77483245069346307,1.0698326895227892,0.29499812441065443}},
  {{0.99565882273504192,1.4704798007717272,0.23044099255578715,-6.7823246260399609e-06,0.77598275813172268,1.0720010492383854,0.2960189938057205,0.51983967916402385,0.75523443791914646,0.47977474085261446,0.77601483473097965,1.0720022900239501,0.29598517411371617}},
  {{1.0122599531537859,1.5045955736889975,0.23058445255983681,-7.1531413713022447e-06,0.776850530826388,1.073594409113229,0.29674457781010777,0.49992680498238623,0.73733867409134601,0.49916303451800353,0.77688303722192253,1.0735957918152133,0.29671037157290209}},
  {{0.76607552874196017,1.0537908868105326,0.28771544220822326,-0.024681814209294006,0.74269216753449341,1.0184844208236148,0.30047243023186782,0.76605673579873435,1.0537933329599751,0.28773663323221088,0.78904250726150194,1.0898693842422618,0.27614669518609225}},
  {{0.76708677020229776,1.0556425933839204,0.28855619516706715,-0.049346979532888947,0.71990411189899728,0.9857639146308943,0.31520513674755568,0.76706825330269268,1.055645886094861,0.28857752478847587,0.81267288995829423,1.1286156255170725,0.26659739669558968}},
  {{0.76812422801055513,1.0575428453703988,0.2894194743026362,-0.0739821795697235,0.69667696553869984,0.95385156112152514,0.33115512116273971,0.76810631128078721,1.0575475009074957,0.28944076387024709,0.83602810642982683,1.1682238883617502,0.25821525149654595}},
  {{0.76918658089901382,1.0594892550622546,0.29030420098409382,-0.09857261322802964,0.67298375700256463,0.92277008624975598,0.34835727980105785,0.76916956684896054,1.0594957559067368,0.290325283752355,0.85915150903740534,1.208694980370207,0.25097251590353081}},
  {{0.77027244794866678,1.0614793222148411,0.29120923898934054,-0.12310369503891792,0.64879952387184714,0.89254425125460657,0.36684675086294699,0.77025660874294111,1.0614881035217143,0.29122996464850037,0.88208772161669791,1.2500351688254927,0.24484541882172772}},
  {{0.77138039615426712,1.0635104479534532,0.29213340203902877,-0.1475611231472338,0.62410169018955852,0.86320062509793527,0.38665837742420794,0.77136596710153837,1.0635218873972632,0.29215364003428196,0.90488291675501109,1.2922569068171341,0.23981454259712262}},
  {{0.77250894825777083,1.0655799492274718,0.29307546172180504,-0.17193094407335985,0.59887051236957689,0.83476735520585166,0.40782609703008482,0.77249612373040988,1.0655943605762024,0.29309510326477806,0.92758519929364036,1.3353797165080359,0.23586525801929847}},
  {{0.77365659085692773,1.0676850737906936,0.29403415564494789,-0.19619961357406529,0.57308959306450935,0.80727393056541263,0.43038225178492778,0.77364552259532737,1.0677027041501037,0.29405311445723448,0.95024511408167966,1.379431275163538,0.23298824173587124}},
  {{0.77482178276698055,1.0698230156406381,0.295008195654126,-0.22035405300710603,0.54674646043171027,0.78075093146650365,0.45435681519263055,0.77481258031448264,1.0698440459892478,0.29502640759109017,0.97291630464050871,1.4244487654972025,0.23118011156921545}},
  {{0.7760029635784762,1.0719909307955009,0.29599627598470379,-0.24438170069467252,0.51983320722881521,0.75522976038988188,0.47977653531255277,0.77599569645511535,1.0720154792161631,0.29601369775759429,0.99565636165687776,1.4704805750573597,0.23044422604650375}},
  {{0.77687030548105596,1.0735832362893598,0.2967222365786028,-0.26175288829029536,0.49992009601629528,0.73733382294024896,0.49916489045638918,0.77686446027255096,1.073610368738491,0.29673907037252517,1.0122572374110099,1.5045965263688885,0.23058812325890957}},
  {{0.81759285829822925,1.1486973067323587,0.3311044706882455,-2.0407540114990025e-06,0.81757037605608107,1.1487002185835857,0.33112979844305285,0.81757346649894402,1.1486995023395392,0.33112598869975629,0.817595960193785,1.1486965024714142,0.33110053619034552}},
  {{0.79295928155463447,1.1102000130678555,0.34192090859961005,-1.6336273696967435e-06,0.81661105108368282,1.1469319687739543,0.33032088684579702,0.83999814847228005,1.1845309716140864,0.31985264400610053,0.81663603905888182,1.1469279096496239,0.33029206926153715}},
  {{0.76802361171516964,1.0726424821597407,0.35396420500824155,-1.2577001802341608e-06,0.81565943695384191,1.1451686315773104,0.32950917172684641,0.86215616701501274,1.2211718957453723,0.309670392202756,0.8156838706529721,1.1451642758544089,0.32948076495521017}},
  {{0.74277081889230923,1.0360820922746548,0.36729179991261118,-9.4038518002159506e-07,0.81473970983793242,1.143464735051108,0.32872505668723223,0.88410399374957993,1.2586737474426064,0.30058922527635196,0.81476368469939153,1.1434602154221609,0.32869700599810392}},
  {{0.71716509529994488,1.0005278394780992,0.38193369608046845,-6.8433730675265936e-07,0.81385278324585097,1.1418219378282337,0.32796928895142941,0.9058770608893475,1.2970401728124656,0.29259215820543416,0.81387639959945446,1.1418173933671707,0.32794153669184661}},
  {{0.69117283326367707,0.96599231556816678,0.39792150751959815,-4.9018473567934275e-07,0.81299946751614038,1.1402417068842492,0.32724252497651496,0.92751300642951173,1.3362801600799306,0.28566512668418509,0.81302282642288115,1.1402372761901585,0.32721501243734558}},
  {{0.66476284066146185,0.93249127964609846,0.41528788360389796,-3.5666329125853335e-07,0.81218046653137743,1.1387253118002869,0.32654532815835008,0.94905191770990882,1.3764088307599072,0.27979746673678368,0.81220366593450766,1.1387211266398993,0.32651799731215658}},
  {{0.63790664793079788,0.90004326947458024,0.43406587818621917,-2.8088378056566931e-07,0.81139637536114206,1.1372738207714705,0.32587816750397064,0.97053668172609897,1.4174483944751504,0.27498245446249592,0.81141950682832875,1.137270000659717,0.32585096247717182}},
  {{0.61057890529021064,0.86866923929964968,0.45428825105946391,-2.5867860873387905e-07,0.81064767888783718,1.1358880984426456,0.32524141723785571,0.99201346463524409,1.4594293175448843,0.27121793425772606,0.81067082511108579,1.1358847464228932,0.32521428543322378}},
  {{0.5827578684300152,0.8383922125426837,0.47598669132215132,-2.8497376713702367e-07,0.80993475145342786,1.1345688056215191,0.32463535729496962,1.0135323518571506,1.5023917732248482,0.26850707259066414,0.80995798456002832,1.1345660053296289,0.32460825013471711}},
  {{0.55442596920890275,0.80923693889788773,0.49919095514244816,-3.5414160565798093e-07,0.80925785753736823,1.1333164008708172,0.3240601746430235,1.0351481934527746,1.5463874675488078,0.26685928710115103,0.80928123817133935,1.1333142148214164,0.32403304794855153}},
  {{0.53828338969342593,0.79331255247946064,0.51282722809057812,1.7833988031757339e-08,0.80886003286100439,1.1325815263097125,0.32372531328164666,1.0471975511965976,1.5713908986612015,0.26639022902761827,0.80888291162741599,1.1325786880685842,0.32369852126308241}},
  {{0.81663281777784058,1.1469284881986035,0.33029580195415736,0.024678121598625955,0.83999533215720512,1.1845325145214918,0.31985700667705358,0.81661404584957198,1.1469309955639013,0.33031672204885049,0.7929632362975183,1.1101991657660946,0.34191610039594528}},
  {{0.81568049261521292,1.1451644307034754,0.32948440027458309,0.049343286822474214,0.86215374238138942,1.2211743072572427,0.30967523211260356,0.81566244211282402,1.1451677480599498,0.32950467530715305,0.76802827186832345,1.0726414492884144,0.3539585054062695}},
  {{0.81475994794721007,1.1434596292104051,0.3287006612133862,0.073978486279765707,0.88410198111573568,1.258677089849179,0.30059458437831582,0.81474292510732793,1.1434642604705121,0.32872013859639315,0.74277620823076473,1.0360808568850082,0.36728516820479373}},
  {{0.81387211687195815,1.141815772479372,0.32794532341468269,0.098568918883920595,0.90587548474646362,1.2970445140304387,0.29259807990138598,0.81385639486688344,1.1418221700010842,0.32796386605575134,0.71717123671481109,1.0005263829789397,0.38192609080452017}},
  {{0.81301783118068227,1.1402343604263092,0.32721903406659553,0.12309999916715318,0.92751189612845153,1.3362855751504574,0.28567165663710792,0.81300364284733417,1.1402429136533505,0.32723652404578008,0.69117974875626986,0.96599061818634124,0.39791288692548976}},
  {{0.8121978168914169,1.1387166964983297,0.32652234707956096,0.14755742527661347,0.94905130819646255,1.376415403455987,0.27980465374428376,0.81218535000384784,1.1387277246307828,0.3265386881415287,0.66477055123183471,0.93248932075241264,0.41527820608999666}},
  {{0.81141269081573175,1.1372638819631946,0.32585572217823733,0.17192724373622917,0.97053661434458249,1.4174562190516369,0.27499035140449718,0.81140208595476837,1.1372776307325771,0.32587084099574332,0.63791517336532388,0.90004102778864192,0.43405510271543341}},
  {{0.81066295829130897,1.1358768123183987,0.3252195248470936,0.19619591030758046,0.99201398803517338,1.4594385006950119,0.27122659914741332,0.81065430911298464,1.1358934545466188,0.32523337113424888,0.61058826385223652,0.86866669298911603,0.45427633756696495}},
  {{0.80994901215991488,1.13455617593612,0.32461402706889353,0.22035034635449122,1.0135335230550118,1.5024024363437203,0.26851656977703348,0.80994236767993855,1.1345758152700642,0.32462657271442302,0.58276807646200945,0.83838933924005266,0.47597360112944287}},
  {{0.80927113300960785,1.1333024549591397,0.32403940879729054,0.24437799020641263,1.035150079122513,1.5463997494489876,0.26686968869466304,0.80926650141741163,1.1333251320131248,0.32405064624217805,0.55443704065731303,0.80923371566135249,0.49917665139310818}},
  {{0.80887191384195023,1.132553098109242,0.32369043912004242,0.25779072719950558,1.0471975511965976,1.5713776724691719,0.26638952548205402,0.80886535551854177,1.1325942425043922,0.3237217488011368,0.53827787727247567,0.79332718489273024,0.51284814920406363}},
  {{0.84203282076341845,1.1882914440576282,0.32157844676097047,-2.5409153273601477e-06,0.81860579622487395,1.1506294182380905,0.33202369506292134,0.79492002426792963,1.1138401633911399,0.3436003134997615,0.81863213927567358,1.1506262914259771,0.33199391227129271}},
  {{0.86625268873825234,1.2288300781988704,0.31323205546275018,-3.0581911859097628e-06,0.81964662558709145,1.1525593288872835,0.33291287399817832,0.77193909889382883,1.0798041742047617,0.35721040705608209,0.81967374146624727,1.1525567947862658,0.33288255058229338}},
  {{0.89031964609488601,1.2703767092392901,0.30607653720667782,-3.6066964537668057e-06,0.82071475082459766,1.1545402990972959,0.33382583551289924,0.74862644181023907,1.0466560128497038,0.37201009462529422,0.82074268064646538,1.1545384069169093,0.33379494345349198}},
  {{0.9142806321603052,1.3129493839244322,0.30009780049716922,-4.1776067866802948e-06,0.82180882014441847,1.1565698521271472,0.33476144539640018,0.72495688183764573,1.0144104424923568,0.38802450946644351,0.82183758729750245,1.1565686228402801,0.33472996487947215}},
  {{0.93818561153096636,1.3565742746840335,0.29528663863556898,-4.7624265894941651e-06,0.82292741469703823,1.1586453853591168,0.33571851088407134,0.70090762857003408,0.98308468022607121,0.40527907361172361,0.82295702551261807,1.1586448124094537,0.33568642979977875}},
  {{0.96208817169867789,1.4012870864767639,0.29163947094305726,-5.3534765096881549e-06,0.82406905697273325,1.1607641857527016,0.33669578824234336,0.67645852495283787,0.95269806877558072,0.42379898498717339,0.82409950241132246,1.1607642373571136,0.33666310120555443}},
  {{0.98604632371487932,1.4471348199323628,0.28915924047730701,-5.9442558061184669e-06,0.82523221971558824,1.162923446253086,0.33769199065019428,0.65159235621906886,0.92327176403171374,0.44360866077247596,0.82526347781145903,1.1629240688830202,0.33765869766701334}},
  {{1.0101235634419743,1.4941780129308295,0.28785653350051948,-6.5296634139244455e-06,0.82641533524342481,1.165120282948005,0.33870579626413083,0.62629521146229317,0.89482843093161013,0.46473113256803195,0.82644737401247403,1.1651214055142496,0.33867190118160656}},
  {{1.0343902769984583,1.5424936342696209,0.28775101133849668,-7.1060859765711115e-06,0.82761680503029289,1.1673517527149919,0.33973585635979331,0.600556893069085,0.86739194125364194,0.48718739112042753,0.82764958556295853,1.1673532910005429,0.33970136522432864}},
  {{1.0471942496296194,1.5683230643053352,0.28818292229727344,-7.4023642381695672e-06,0.82825248173570531,1.1685326091179866,0.34028105576656215,0.5869067017615418,0.85344057816690988,0.49947976662057553,0.82828563159620627,1.168534325105504,0.34024625621665755}},
  {{0.81862860326601739,1.1506267288068486,0.33199819900714195,-0.024682248220737984,0.79491647231895735,1.1138401405336538,0.34360384532478738,0.8186093905366133,1.150629257328398,0.3320199135446783,0.84203543922663138,1.1882909259428225,0.3215753048540958}},
  {{0.81966974208571941,1.1525566800925047,0.33288728976866166,-0.049347414183323689,0.77193519745079042,1.0798034492300679,0.35721358592382357,0.8196508230318178,1.1525600593954233,0.3329091485920791,0.86625467954371704,1.228829710658963,0.31322969221936697}},
  {{0.82073803155713643,1.1545374474655647,0.33380024433157551,-0.073982614863157076,0.74862220059626883,1.046654638318123,0.37201296337877898,0.82071973813826515,1.1545422200644724,0.33382208469795488,0.89032103801480189,1.2703764883432755,0.30607491990955071}},
  {{0.82183212311469356,1.1565665597010029,0.33473592789573303,-0.098573049169553797,0.72495230924353393,1.0144084710326271,0.38802711235572507,0.82181476554930966,1.1565732332228278,0.33475759788805937,0.91428145587850196,1.3129493109166275,0.3000968996875894}},
  {{0.82295060620394223,1.1586414276393204,0.33569314498190839,-0.12310413162822532,0.70090273209628762,0.98308216520376357,0.40528145651923708,0.82293446402440396,1.1586504606030263,0.33571450763348887,0.93818589996050605,1.3565743567672452,0.29528642857799864}},
  {{0.82409201599308624,1.1607593585482023,0.33667064727452262,-0.14756156037707233,0.67645331162334954,0.95269506479765154,0.42380119551741813,0.82407733135049854,1.1607711496710849,0.33669158358805351,0.96208796033214028,1.4012873376153074,0.29163993007902667}},
  {{0.82525484136483496,1.1629175710547699,0.33766714186891716,-0.17193138192733015,0.65158683298214348,0.92326832730323549,0.44361074820640684,0.82524181480433556,1.1629324524474491,0.33768755264366257,0.98604565101306052,1.4471352616943001,0.2891603518802166}},
  {{0.8264375331976791,1.165113210633639,0.33868129976071204,-0.19620005202346769,0.62628938559992831,0.89482461949112568,0.4647331476878539,0.82642632186246634,1.1651314448302952,0.33870110626512179,1.0101224712866586,1.4941786754255122,0.28785828536162372}},
  {{0.82763851291408708,1.1673433655830157,0.3397117644202502,-0.22035449200637849,0.60055077263833057,0.86738781511883478,0.48718938591277755,0.82762923092321639,1.1673651460155439,0.33973090804615869,1.0343888112505883,1.5424945572681943,0.28775339753027279}},
  {{0.82824600784593561,1.1684607941474374,0.34022282871758891,-0.23308775905798929,0.58670436365669398,0.85322318435823252,0.49961064257072962,0.82823533923409431,1.1685022178255842,0.34026308185793813,1.0471975511965976,1.5684449938090974,0.2881651640909223}},
  {{0.87184997224190586,1.2497938859905955,0.37794394378412921,-2.5035820127891649e-06,0.8718268965733299,1.2497970019883717,0.37797004671551238,0.87183009759129049,1.2497961801476745,0.37796602050216627,0.87185316499408749,1.2497929291069241,0.37793975835007115}},
  {{0.84668021985745623,1.2094909006303733,0.38749085796575611,-2.0467280618800158e-06,0.87085062917788381,1.24798320504662,0.3771325053365111,0.89487737278057811,1.2874808706589151,0.36792331864721223,0.87087622262786435,1.2479786753551521,0.377102691076319}},
  {{0.82131548694134648,1.1702236044748435,0.39825345209047275,-1.6132782005041536e-06,0.86986356815438237,1.2461345241345432,0.37627085339029415,0.91775499965041174,1.3260761913783841,0.35897585519842912,0.86988851443668369,1.2461295593595987,0.37624148436004479}},
  {{0.79575847195194527,1.132077062519131,0.41029911696490157,-1.2390404443675717e-06,0.86890972318050907,1.244348378738247,0.37543856787703278,0.94054371208147114,1.3656931012868623,0.35116886089083005,0.86893412250372803,1.2443431198237893,0.37540959174003141}},
  {{0.76997243631061218,1.0950467945222417,0.42364530984887772,-9.2703433962862013e-07,0.86799002651450896,1.242626483546271,0.37463643393000245,0.96328486494541277,1.4063544553152598,0.34449863686439391,0.8680139849234324,1.2426210799949007,0.37460779545607126}},
  {{0.74392374175774412,1.0591332066426704,0.43831148968913497,-6.7820572034035618e-07,0.8671053035264632,1.2409703526205431,0.37386514060886933,0.98602383161060769,1.44809160303134,0.33896574478928004,0.86712892852295809,1.2409649551300657,0.3738367833602757}},
  {{0.71758187897084869,1.0243408999495329,0.45431846501984396,-4.9154468046208586e-07,0.86625626942900558,1.2393812935817772,0.37312527849606208,1.008810649811269,1.4909459852528857,0.33457588960586621,0.86627966587577099,1.2393760471579263,0.37309714642438679}},
  {{0.69091959316340856,0.99067806861458119,0.47168773131662733,-3.6434652084291005e-07,0.86544352695708093,1.2378604036013496,0.3724173383091875,1.0317008942266754,1.5349711415890293,0.33134098972596099,0.86546679357088052,1.2378554416388645,0.37238937713165055}},
  {{0.67266520601328739,0.9684965994091711,0.48421430636149948,-3.4401156726494146e-07,0.8649090907916096,1.2368606610270112,0.37195375786853574,1.0471975511965976,1.5654088211552182,0.32981941292073191,0.86493239109328623,1.2368560680888001,0.37192584770691905}},
  {{0.870872868528203,1.247979340434668,0.37710661962868136,0.024677651512198546,0.89487442177509335,1.2874825285735279,0.36792793131869661,0.87085369450540517,1.2479820339498215,0.37712809559941968,0.84668426640235084,1.2094899166981574,0.38748582101441886}},
  {{0.86988501541858698,1.2461297739238055,0.37624525413907128,0.049342817324523482,0.91775245070161793,1.3260787297188594,0.35898094655402923,0.86986658170995634,1.2461333751178902,0.37626612932951592,0.82132017873515817,1.1702223990018674,0.39824754795752287}},
  {{0.86893027027359437,1.2443425494233307,0.37541331080353385,0.073978017333745261,0.94054159073513666,1.3656965916212045,0.35117447693367237,0.86891289204787758,1.244347589786424,0.37543344927708006,0.79576383042865073,1.1320756211626668,0.41029230989217935}},
  {{0.86800958588128885,1.2426194141150304,0.37461156685339025,0.098568450458745557,0.96328320150614266,1.4063589763687143,0.34450482599105664,0.86799354398535089,1.2426263704492739,0.37463084658187595,0.76997848168147098,1.0950451009982891,0.42363756336166364}},
  {{0.86712380996623994,1.2409619173573998,0.37384070285877424,0.12309953122452491,0.98602266209200917,1.4480972426672833,0.33897255882185517,0.86710934352504243,1.2409711999631683,0.37385901903988134,0.74393049306491199,1.0591312432664095,0.43830276708546623}},
  {{0.86627368067708144,1.2393714028407223,0.37310130074401832,0.14755695776965663,1.0088100170077483,1.4909528427123859,0.33458338496113588,0.86626098231791959,1.2393833479674936,0.3731185680649341,0.71758935402480639,1.0243386480079251,0.4543087298043133}},
  {{0.86545982314324477,1.2378490027431912,0.3723938427659706,0.17192677660726585,1.0317008489543349,1.5349793300790635,0.33134922876404804,0.8654490368928387,1.2378638693754918,0.37240999657369112,0.69092780837649814,0.99067550859702258,0.47167694759625145}},
  {{0.86492021868578151,1.2368373164278894,0.37192077321829975,0.188376631148165,1.0471975511965976,1.565406423202681,0.32981990401224326,0.86491214164685137,1.2368612702709016,0.37194617451526479,0.67267585984188338,0.96851694717250914,0.48421863507690122}},
  {{0.89699586474231785,1.2914350923508633,0.36975905136892995,-3.0693176840555397e-06,0.87292016173571996,1.2518603583544425,0.37894030910099219,0.84870740198867445,1.2132985708976378,0.38927134302050537,0.87294730581227697,1.2518570519315375,0.37890946679701537}},
  {{0.92203708803528772,1.334153475672232,0.36277105406342752,-3.6436849779165434e-06,0.87400027561337224,1.2538844735087662,0.37988444595105819,0.82534890366776936,1.1776978525091768,0.40169428021058928,0.87402829284622974,1.2538819064110276,0.37985303345886046}},
  {{0.9470674732527864,1.3780781464966951,0.35703014789205945,-4.2485521091058004e-06,0.87510890259133167,1.2559624325212349,0.38085393065993622,0.8017688838109891,1.1430896484702591,0.41530128772907687,0.87513783433503733,1.2559606507330832,0.3808219200806584}},
  {{0.9721431909222229,1.4232540083474488,0.35253986693308681,-4.8749663561083027e-06,0.87624465405555907,1.2580916608626211,0.38184756765038358,0.77794155277862587,1.1094781442103596,0.43010753955994485,0.87627452309491616,1.2580906794235922,0.38181493822506268}},
  {{0.99732632811891009,1.4697392233856086,0.3493108717517126,-5.5144428024410053e-06,0.87740607101693768,1.2602694508584491,0.38286409896458662,0.75384403880775142,1.0768708547979871,0.44612883705611828,0.87743688253203345,1.2602692549662593,0.38283083642537646}},
  {{1.0226862124076841,1.5176080950632951,0.34736244010481698,-6.1594697478816187e-06,0.87859163269055385,1.262492977689861,0.38390221222214588,0.72945649600089146,1.045278127906436,0.46338107191977029,0.87862337630463783,1.2624935255051859,0.38386830768907854}},
  {{1.0471943412672136,1.5648027534375399,0.34672433197690056,-6.7739205467692485e-06,0.87974741522109368,1.2646611015781555,0.38491467687253211,0.70583012446583193,1.0160049001426088,0.48105885328856074,0.87978002487266072,1.2646622933193636,0.38488015506833551}},
  {{0.87294359528119581,1.2518575803640613,0.37891404381855787,-0.024682719588190377,0.84870370890699265,1.2132986628837645,0.38927513112139883,0.87292397343700967,1.2518601914382688,0.37893627949351943,0.89699868985926434,1.2914345187504646,0.36975564698796337}},
  {{0.87402409006821846,1.2538818630897102,0.37985809665011577,-0.049347886189383121,0.82534486481558744,1.1776972525735638,0.40169772182617774,0.8740047749621116,1.2538853212782086,0.37988048668661295,0.92203934128695542,1.3341530992681037,0.36276841914920793}},
  {{0.8751329485243885,1.2559597309726047,0.38082757085619601,-0.073983087498176781,0.80176451357622347,1.1430884153682574,0.41530442723254696,0.87511428343397657,1.2559646108148208,0.38084997017648525,0.94706918314492783,1.3780779684425364,0.35702825507586461}},
  {{0.87626878522888707,1.2580886148107067,0.38182127058432275,-0.098573522426595492,0.77793686438627552,1.1094763364806532,0.43011042227723145,0.87625109145987901,1.2580954547074212,0.38184354377766577,0.97214438869161413,1.4232540361896644,0.35253869250395181}},
  {{0.87743014979806466,1.260265820890677,0.38283793566516794,-0.12310460548829795,0.75383904485609843,1.076868531563868,0.44613150952998409,0.87741371742517626,1.2602751080548491,0.38285996066710853,0.99732704823141616,1.4697394722196806,0.34931039631176225}},
  {{0.87861553479573806,1.2624885458820705,0.38387624978886037,-0.14756203480517713,0.72945120896323679,1.0452753495036771,0.4633835820347656,0.87860061570280545,1.2625007049788781,0.38389792056894195,1.0226864931595609,1.5176085888526745,0.34736264928785321}},
  {{0.87977104883284762,1.2646557262616591,0.38488896380546556,-0.17088667969389054,0.70582456926556758,1.0160017467988232,0.48106125357438156,0.87975776614957013,1.2646709516395596,0.38491021472140374,1.0471942333828446,1.5648034982468744,0.34672518671434266}},
  {{0.9283831632414753,1.3561850096655745,0.42780188672809366,-3.0054924134334587e-06,0.9283594772443281,1.356188364856729,0.42782881012718033,0.92836279710980407,1.3561874133025991,0.42782453501745971,0.92838644344655818,1.3561838527669441,0.42779740460994925}},
  {{0.90244495738508546,1.3137021471433263,0.43593736707226771,-2.4934949296093259e-06,0.92737090803137434,1.3543408619664608,0.42696983738484162,0.95229323246212938,1.3961743453707849,0.41920093350722543,0.92739710044492274,1.3543357533557567,0.42693893726715554}},
  {{0.87641969756191906,1.2723674912446548,0.44529312814424021,-1.9953025085801938e-06,0.92633765522996403,1.3523874532079179,0.42604960351948973,0.97615753111486914,1.4371967585544267,0.41169389093427222,0.92636308257843847,1.352381735289524,0.42601918400550609}},
  {{0.85033907712888313,1.2323187213630296,0.455960170285932,-1.557777534962785e-06,0.92533934798999629,1.350500414496852,0.42516084218824879,1.000082119423239,1.4794670804641972,0.40540443297364637,0.92536411783843953,1.3504942399654127,0.42513085317321664}},
  {{0.82416153089454347,1.1935322380683704,0.46794165819408384,-1.1843262974330812e-06,0.92437694305088935,1.3486815250739999,0.4243043792418873,1.0241211360228244,1.523039948392173,0.40034785935249301,0.92440116989218712,1.3486750577702247,0.42427476793018321}},
  {{0.79897117993577071,1.1575327685766204,0.48062538751160705,-9.6826333718431776e-07,0.9234870332654892,1.347000022993817,0.4235147677247742,1.0471975511965976,1.5659472364122533,0.39668660212616935,0.92351100408252162,1.3469936800203304,0.42348538514685413}},
  {{0.92739359405619304,1.3543365172618929,0.42694309231746985,0.024677139771822332,0.95229012903077559,1.3961761409062576,0.41920583656840066,0.92737404491622133,1.3543394433643434,0.42696513322323182,0.90244910981498039,1.3137009883262807,0.43593204892886611}},
  {{0.92635943828800282,1.3523820066350827,0.42602310802692128,0.049342306162762258,0.97615483959378002,1.4371994449223211,0.41169927323035077,0.92634066656056613,1.3523859715955715,0.42604459691992663,0.87642443299816564,1.2723660615925283,0.44528695579699418}},
  {{0.92536011815269659,1.3504936625867132,0.42513464401443218,0.073977506689214614,1.0000798720644699,1.479470741581506,0.40541034615017962,0.92534245145193172,1.3504992319920655,0.42515546416116962,0.85034441563814223,1.2323170100802721,0.45595311289400159}},
  {{0.92439661208108825,1.3486732996029285,0.4242785190159733,0.098567940282659444,1.024119370870209,1.5230446777224533,0.40035435880485237,0.92438034196993479,1.3486809805050586,0.42429856578750952,0.82416749083272489,1.1935302317718934,0.46793368403822222}},
  {{0.92350058079513742,1.3469786773981356,0.42347800974011307,0.12205793199153692,1.0471975511965976,1.5659444912050899,0.39668476762928373,0.92348771563318932,1.3469953605536655,0.42350834234026641,0.79898433066468777,1.1575648381364769,0.48064091357033129}},
  {{0.95452059953126056,1.4003685480236407,0.42116777273712913,-3.6482783159717658e-06,0.92953789089297967,1.3584386627946812,0.42890093052203038,0.90455937079106175,1.3177138978883092,0.43783470069721658,0.92956588636045123,1.3584351480053931,0.42886893617206223}},
  {{0.98068116933802763,1.4457982159599529,0.41577171378104827,-4.2893740289087878e-06,0.93066919040689911,1.3605785152393368,0.42990966399594843,0.88060954493600241,1.2802198085595362,0.44895559425332732,0.93069819074021221,1.3605759288638155,0.4298770668975061}},
  {{1.007008797932254,1.4927145701234648,0.41172524788783255,-4.9610405039682642e-06,0.9318305869974185,1.3627756820595445,0.43094563033086875,0.85655841860529947,1.2438584715048735,0.46128057493726249,0.93186063545068143,1.3627740676531406,0.43091240133384634}},
  {{1.0335784831096417,1.5412072407867325,0.40905780861025715,-5.6542505902324817e-06,0.9330206441790907,1.3650274728064613,0.43200756544982316,0.83237652503796189,1.2086190774738028,0.47481349917736448,0.93305176446910398,1.365026839602097,0.43197368103753442}},
  {{1.0471909597509188,1.5664714198010312,0.40824401342119876,-6.0101582006606582e-06,0.93363547662708335,1.3661909991976728,0.43255635905924611,0.82003846618182785,1.191151766710707,0.482149745932973,0.9336671411029831,1.3661908517424854,0.43252213547702567}},
  {{0.92956198301804305,1.3584357972382761,0.42887385340667245,-0.02468323263028922,0.90455552320956401,1.3177141373120498,0.43783879107643553,0.92954195462025957,1.3584384921361767,0.42889661856623562,0.95452365309956488,1.4003679116670837,0.42116407669971812}},
  {{0.93069376291809747,1.3605759897315193,0.42988251291957985,-0.049348399857320868,0.88060535881477686,1.2802193742389552,0.44895934909581986,0.93067404853629143,1.3605795170678079,0.42990544643341766,0.9806837130642605,1.44579784238135,0.41576879073699086}},
  {{0.93185548560777576,1.362773220531589,0.43091846968644393,-0.073983601749290778,0.85655391378497259,1.2438574302489893,0.46128404121743682,0.93183644419028089,1.362778194704737,0.43094144696424558,1.0070108620941558,1.4927144688849066,0.41172307709762151}},
  {{0.93304571795133906,1.3650248044659641,0.43198045968866228,-0.0985740372241974,0.83237172036458162,1.2086174956301017,0.4748167244095845,0.93302768613051712,1.3650318022947907,0.43200336453153809,1.0335801020941111,1.5412074302381107,0.40905637401170336}},
  {{0.93365390134153148,1.3661724599358851,0.43251754317458957,-0.11114452027721962,0.81993018452768418,1.1910006573595433,0.48221206471126254,0.93363751877654244,1.36618755609617,0.43255248934676993,1.0471975511965976,1.5665664443309506,0.40822950787347145}},
  {{0.9880226883969544,1.4694425913570073,0.48141990285393521,-3.6079384193392802e-06,0.98799866570342687,1.4694464079436076,0.48144774649536587,0.98800232839943325,1.4694452511843235,0.48144292290844909,0.98802647039018998,1.4694415492210464,0.48141507413371654}},
  {{0.96088334882778992,1.4239722035063807,0.48776903223109241,-2.9779985444668968e-06,0.98686873329042424,1.4672920704260624,0.48042316690473846,1.013025620977259,1.5120769557720264,0.47437115503586302,0.98689551463503999,1.4672862299124509,0.4803910533011575}},
  {{0.93390988110841811,1.3800822651017941,0.49551771817718354,-2.4058909468533138e-06,0.98577493094630964,1.4652069292696184,0.47943169732776353,1.038241239434692,1.556204366787092,0.46861779096258888,0.9858007955343645,1.4652002552670265,0.47940009755079649}},
  {{0.9242681424499859,1.3646829432498044,0.49857694591138491,-1.8916274891504886e-06,0.98536503844616974,1.4644266112430231,0.47906326247454334,1.0471975511965976,1.5722453408623656,0.46687962832097524,0.9853900818197967,1.4644187733634297,0.47903205835779034}},
  {{0.98689183367835975,1.4672871078689573,0.48039547103650548,0.024676580194284224,1.0130223456452598,1.5120789192223509,0.47437639830989059,0.98687193628389391,1.4672903335663245,0.48041810433298471,0.96088761819223489,1.4239708154299897,0.48776336731176773}},
  {{0.98579697619231987,1.4652005754049551,0.47940419589869837,0.049341747001284082,1.0382383846687055,1.5562072286025521,0.46862351234390387,0.98577791753917043,1.465205018783218,0.47942633613223351,0.933914665799781,1.3800805382544412,0.49551119885106343}},
  {{0.98538475422557492,1.4644076112104814,0.4790225184148611,0.058156331777505899,1.0471975511965976,1.5722387840476924,0.46687380416438112,0.98536539282333635,1.4644263117396605,0.47906265222656624,0.92426027647238429,1.3646914331683626,0.49859574836572229}},
  {{1.0153962884624903,1.5165768015929546,0.47650033808813591,-4.286658236197881e-06,0.98916350169589617,1.4716676289790867,0.48250434021679883,0.96311211231598126,1.4282382160200577,0.48980627647561858,0.98919241623172993,1.4716638650045593,0.48247106897308289}},
  {{1.0430854195292578,1.5654823075285218,0.47305155645299396,-5.0070999801068653e-06,0.9903619448847748,1.4739532914592992,0.48359179374792,0.9383051005677292,1.3884012717842744,0.49944150047465585,0.9903920395273228,1.4739507055131393,0.48355788673488032}},
  {{1.0471975511965976,1.572892435688598,0.47266689551644064,-5.0743539018376584e-06,0.99054095406572495,1.4742947509882689,0.48375431039437899,0.93462794208627453,1.3826023038864699,0.50097664988852697,0.99057114990258188,1.4742922104520317,0.48372033365961864}},
  {{0.98918830150488057,1.4716646785218983,0.48247639085174865,-0.024683793686308051,0.96310809841958955,1.4282386498147979,0.48981072793930058,0.98916786088624975,1.4716674599273876,0.48249970545271748,1.0153995977301957,1.5165760937843991,0.47649631430545958}},
  {{0.9903873647317567,1.4739509205122046,0.48356379306403818,-0.049348961359460833,0.93830076139017282,1.3884010628962828,0.499445634210125,0.99036723764443957,1.4739545038635695,0.48358729295249664,1.0430882927930658,1.5654819573395136,0.47304832660508828}},
  {{0.99056813443885017,1.4742956305088606,0.48372778405066358,-0.053007988028695704,0.93462299595156428,1.3826019151605506,0.50098327830689671,0.9905480912194421,1.4742993890122407,0.48375129714044157,1.0471975511965976,1.5729005245013679,0.4726651042522873}},
  {{1.0192134325328708,1.5290175630873335,0.50980413237042532,-3.9071726973177026e-06,1.0191891137207443,1.5290215789715138,0.50983246586977071,1.0191928617368997,1.5290203174239756,0.5098274519800865,1.0192173006678624,1.5290164146819798,0.50979910910741355}},
  {{1.0352264175707109,1.5596887341844745,0.52446231700586354,-4.0650419738754049e-06,1.0352019628699056,1.5596928682901046,0.52449090911406682,1.0352057644883812,1.5596915462655696,0.52448578100709686,1.0352303495887551,1.5596875450393035,0.52445719049152251}},
  {{1.0433043444322099,1.5751745269203079,0.53187026966089457,-4.0574794045898347e-06,1.0432793175736219,1.5751784625315015,0.5318989850488216,1.0432827700765734,1.5751771730696158,0.53189423852161211,1.0433076114014459,1.5751727253262513,0.53186511875168951}},
  {{1.0453857977736152,1.579176134815693,0.53379035965732324,-4.1426465472960985e-06,1.0453611250499895,1.5791802766761647,0.53381911366528167,1.0453648626645418,1.5791789316775311,0.53381402651455512,1.0453895855978521,1.5791747583179481,0.53378517040180296}},
  {{1.0464114027356286,1.5811451370236549,0.53473374535762841,-4.1643223328559566e-06,1.0463867873434334,1.5811493219458261,0.53476251844137923,1.0463905769593953,1.5811479643757795,0.53475736669042617,1.0464152863553815,1.5811438372275421,0.53472854721160334}},
  {{1.0469241572891252,1.5821295413576737,0.53520538951992491,-4.1749994990252931e-06,1.0468995697100054,1.5821337471442696,0.53523417183732869,1.0469033848015972,1.5821323834154661,0.53522898844507716,1.0469280875009372,1.5821282784178476,0.53520018656975077}},
  {{1.0471805349471959,1.5826217442607304,0.53544121195063099,-4.1803432115090606e-06,1.0471559613049346,1.5826259604940287,0.5354699988789593,1.0471597891567479,1.5826245936820988,0.53546479963995253,1.0471844884963029,1.5826204997821296,0.53543600658987167}},
  {{1.0471975511965976,1.58265035380292,0.53546291564985737,-3.106540090299254e-06,1.0471772333586091,1.5826671358009434,0.53548864828730869,1.0471784913572586,1.5826711654851719,0.53548220362468979,1.0471975511965976,1.5826559636964719,0.53545696294837275}},
  {{1.0471975511965976,1.5826432543758819,0.53546098847381951,-1.4623833774561185e-06,1.0471791934874732,1.5826708078202043,0.53548884049798384,1.0471814027227535,1.5826799696165208,0.53548208817840581,1.0471975511965976,1.582654055360414,0.53545870629241343}},
  {{0.13962634015954636,0.1102116473374917,-0.029297413434984574,-0.064178559518396947,0.017453292519943295,0.042689201252554647,0.089415274269398798,0.14008204252778123,0.11045885023376718,-0.029740123255817093,0.23004241388944482,0.18244834105405164,-0.11177344408813365}},
  {{0.14660765716752369,0.11685301375333748,-0.029720102662845568,-0.0682473679548323,0.017453292519943295,0.044943778768518045,0.095738493416770321,0.14671272075514022,0.11692920579144335,-0.029817668407765761,0.24055374729082052,0.19381870287090602,-0.11498305284847583}},
  {{0.15358897417550102,0.12366406303899014,-0.029819945761621423,-0.072512936091446309,0.017453292519943295,0.047327576468241705,0.10238806113550797,0.15394321208169354,0.12389249635089654,-0.030155245659071087,0.25140806495057277,0.20577701233033771,-0.11814481658311014}},
  {{0.16057029118347829,0.13054155198881037,-0.02999557898712531,-0.076696342804032952,0.017453292519943295,0.049710519034965484,0.10895424113409427,0.16066274047571855,0.13061548155807728,-0.030079968658450976,0.26178844169528243,0.21757866290690714,-0.12090678908345848}},
  {{0.16755160819145562,0.1375584329661792,-0.029963213677312941,-0.080996137987483841,0.017453292519943295,0.052185807570238177,0.11572933187349782,0.1676328245210314,0.13762551082662747,-0.030036794988226905,0.27227278613186717,0.22975656810093059,-0.12351303292363147}},
  {{0.17453292519943295,0.14469247096078752,-0.029809069046090646,-0.085352224317276792,0.017453292519943295,0.054724996266779451,0.12262462463649969,0.17461759993270895,0.14476278756169039,-0.029885677919910036,0.28269575272142106,0.24214959570041558,-0.12589907613408241}},
  {{0.18151424220741028,0.15194888407425816,-0.02951114076858086,-0.089778980420772855,0.017453292519943295,0.057336909511489419,0.12966340254362718,0.18168589894758019,0.15206763887896979,-0.029671911327081042,0.29310211891103283,0.25479917944600095,-0.12808272162080397}},
  {{0.18849555921538758,0.15934014141968875,-0.029017756817196663,-0.094311131998523132,0.017453292519943295,0.060040915918143832,0.13689995119136519,0.18898494293489704,0.15963602453020825,-0.029485961033980549,0.30358882410128418,0.26780292100541886,-0.13009822341497809}},
  {{0.1954768762233649,0.16678563392084791,-0.028659516958820408,-0.098722917320213641,0.017453292519943295,0.06272038351705532,0.14399073854889574,0.19555741285370457,0.16685715227519937,-0.028731364732788488,0.31356000349733831,0.28054085175383792,-0.13174279955755824}},
  {{0.20245819323134223,0.17438052044864866,-0.02804306269572477,-0.10328313585818678,0.017453292519943295,0.065514231330425637,0.15134482953397449,0.20254878436059581,0.17445806704632758,-0.028124669923115648,0.32374249595996035,0.29375211197051559,-0.13327427538434142}},
  {{0.20943951023931953,0.18209079353133756,-0.02730673080218823,-0.10789694957476476,0.017453292519943295,0.068374449971434714,0.15881891774502002,0.20955880689095235,0.18218335422920309,-0.027416744320651339,0.33388794650059334,0.30717784626720362,-0.13460786170130776}},
  {{0.13962634015954636,0.11018002266736528,-0.029416200986598574,-0.060954185104509152,0.024434609527920613,0.045820944637268012,0.082341132781634033,0.13971612897245522,0.11024670556326292,-0.029499200603387184,0.22592253962904141,0.17862215805213408,-0.1082551793097201}},
  {{0.14660765716752369,0.11685546675551027,-0.029711127530316683,-0.065114516179698864,0.024434609527920613,0.048105803783847496,0.088786362866670965,0.14673952507072702,0.11694524079654062,-0.029834983383976766,0.23682079682767546,0.19021752995898833,-0.11171843754751828}},
  {{0.15358897417550102,0.12368169144151454,-0.029750117785403075,-0.069425139494793953,0.024434609527920613,0.05049764924909763,0.095489147411667141,0.15414236809129445,0.12402168652371488,-0.030277424852264812,0.24789862126107728,0.20227911129066606,-0.1150456013160942}},
  {{0.16057029118347829,0.1305424119722203,-0.029991937493042155,-0.073566029339636838,0.024434609527920613,0.052845050259536459,0.10197715265964795,0.16067312349028146,0.13062233000610823,-0.030086305046516031,0.2582462959742069,0.21394673868641625,-0.11786626527365857}},
  {{0.16755160819145562,0.13755873424778303,-0.029962326092370348,-0.077866482074343032,0.024434609527920613,0.055306747492936639,0.10873930011242877,0.16763528553449955,0.1376270396054507,-0.030038338174243503,0.2688182519058151,0.22610862569863388,-0.12057678751940656}},
  {{0.17453292519943295,0.14469214737117186,-0.029810731639504109,-0.082223092829067895,0.024434609527920613,0.057832502845062153,0.11562167805878551,0.17461266049710297,0.14475961775677867,-0.029882597411517449,0.27932460168042406,0.2384858437561001,-0.12306254230657422}},
  {{0.18151424220741028,0.15194317438999408,-0.029534341641722563,-0.086637156287027436,0.024434609527920613,0.060424294684971964,0.12262757680341776,0.18161896483942641,0.15202483740532394,-0.029630318784025229,0.28977510407934887,0.25108378149898447,-0.12532921286676293}},
  {{0.18849555921538758,0.15932325624594465,-0.029086454153301199,-0.091140031420771428,0.024434609527920613,0.063099550356043171,0.12980593864994244,0.18878618651058415,0.15950929101901679,-0.029362160318819778,0.30025928407471181,0.26399047567877398,-0.12740980191380546}},
  {{0.1954768762233649,0.16678544484361099,-0.028660392863606231,-0.095599733625736039,0.024434609527920613,0.065790305356884418,0.13695615711632561,0.19555492721355744,0.16685553793292096,-0.028729831546467761,0.31042991419046106,0.27684398851707259,-0.12918638706790017}},
  {{0.20245819323134223,0.17438000132739351,-0.02804539083910982,-0.10016009084637222,0.024434609527920613,0.068571212192286651,0.14429743841100512,0.20254153701403205,0.17445388335830683,-0.028119822365702662,0.32068095660483814,0.29004031209005549,-0.13080148071010869}},
  {{0.20943951023931953,0.18208957386584931,-0.027312269986799694,-0.10477252621831887,0.024434609527920613,0.0714179006523223,0.15175659883617465,0.20954083837484844,0.18217350583489014,-0.027404329925310788,0.33088787531855701,0.30344741538416181,-0.13221376854817823}},
  {{0.13962634015954636,0.11018193857646129,-0.029409259533739993,-0.057762825647625977,0.031415926535897934,0.049066583996991202,0.075414104442425883,0.13973737680354212,0.11025898468730794,-0.02951321700203223,0.2219588563410522,0.17497308608922973,-0.10474921772357426}},
  {{0.14660765716752369,0.11686335132274779,-0.029681975982756369,-0.061942590545715701,0.031415926535897934,0.051345315079065361,0.081872672754653208,0.14682618632604275,0.11699744833063866,-0.029890729035005482,0.23301922608062869,0.186599382997614,-0.10836313081211255}},
  {{0.15358897417550102,0.12372448232540321,-0.02958299687280172,-0.066351872079468938,0.031415926535897934,0.053770873189492245,0.088708049872031638,0.15461720747596927,0.1243300646835044,-0.030568223742905368,0.24447735854555969,0.19890844354973913,-0.1119219934033502}},
  {{0.16057029118347829,0.13054713113851277,-0.029972662589513172,-0.070394942524383289,0.031415926535897934,0.056054114301423173,0.095033858154252401,0.16072807268657541,0.13065821461839028,-0.030119941536985335,0.25463344187820319,0.21029055238154459,-0.11473855443528823}},
  {{0.16755160819145562,0.13755844733977177,-0.029963435529025587,-0.074684639980044126,0.031415926535897934,0.058495422097937795,0.10176481385295837,0.16763213610224648,0.13762502490780071,-0.030036402303651778,0.26526313079338504,0.22240386149729632,-0.11754458681233466}},
  {{0.17453292519943295,0.14475711892544815,-0.029557960512237746,-0.079120873190941382,0.031415926535897934,0.061138829750803383,0.1088446156406641,0.17522247888216252,0.14524534045182133,-0.030194469202479344,0.27620359110624093,0.23514783435576853,-0.12017830530475954}},
  {{0.18151424220741028,0.15194139427875442,-0.029541912770067832,-0.083456475507474634,0.031415926535897934,0.063584280601602663,0.11562554151827924,0.18159675394195338,0.15201080018850269,-0.029616382775503318,0.28638818001256328,0.24734531122210079,-0.12250005576227994}},
  {{0.18849555921538758,0.15931411381143151,-0.02912388897108056,-0.087941411971988348,0.031415926535897934,0.066235719076640054,0.12276204697887058,0.18867819342864614,0.15944013267415671,-0.029295065065725254,0.29690176422272435,0.26018480355759371,-0.12465921250005033}},
  {{0.1954768762233649,0.16682337480661186,-0.028503562008377174,-0.092535445692537549,0.031415926535897934,0.068982442316354572,0.13010322992270762,0.19600092282700621,0.16714657891898224,-0.029003680112874752,0.30750317007122446,0.27339134772042328,-0.12664852942039764}},
  {{0.20245819323134223,0.17437969658100039,-0.028046775979282842,-0.0969899562722117,0.031415926535897934,0.071693881604171492,0.13726865119367865,0.20253743518579967,0.17445136014618054,-0.028117188742727582,0.31754269923298789,0.28627904533748982,-0.1282543503039901}},
  {{0.20943951023931953,0.18208879636497019,-0.027315782367941601,-0.10160238306099036,0.031415926535897934,0.074526816233010162,0.14471403742340766,0.20952977652650287,0.1821672113949378,-0.027396853204953872,0.32781630384714217,0.29966998019359475,-0.12974947206131607}},
  {{0.13962634015954636,0.11019292709039498,-0.029368987739566414,-0.054539242610338677,0.038397243543875255,0.052396736337212056,0.068539403499311161,0.13985810167832444,0.11033073680061303,-0.029591495881548052,0.21794633394523166,0.17132939373344586,-0.10115685214581817}},
  {{0.14660765716752369,0.11688734183793364,-0.029593268342966422,-0.058757132796990651,0.038397243543875255,0.054677486974812929,0.075038190037307329,0.14708760748739891,0.11715648376122763,-0.030057858818306651,0.22922897345169557,0.18303538137976727,-0.10495154430116119}},
  {{0.15358897417550102,0.12363964118379873,-0.02991561705124008,-0.062879928798467016,0.038397243543875255,0.056946847433351246,0.081430187267911569,0.15368915333826955,0.12371425994550243,-0.030008259061693875,0.23994517762835577,0.19454988197695877,-0.10827588018342267}},
  {{0.16057029118347829,0.13056073347348798,-0.029918455467648972,-0.067194671857067303,0.038397243543875255,0.059346402357215895,0.088144664515967058,0.16088246549696264,0.13075852755566836,-0.030214639006854255,0.25098267312331068,0.20664462763404462,-0.11153354206057656}},
  {{0.16755160819145562,0.13755849028351175,-0.029962689052326106,-0.071451716997217016,0.038397243543875255,0.061755169764216605,0.094810328616954154,0.16763540702134788,0.13762653560585561,-0.030038884994185947,0.26161009103352634,0.21864815921107802,-0.11441433268413957}},
  {{0.17453292519943295,0.14473455786877071,-0.029650470145887547,-0.075881728123173661,0.038397243543875255,0.064341043746925203,0.10182710986897973,0.17502718451356059,0.14506650742900445,-0.030108085718399312,0.27253501462006535,0.23126945594325501,-0.11714903442276862}},
  {{0.18151424220741028,0.15184217032408878,-0.029855929380153839,-0.080011617966450344,0.038397243543875255,0.066673545975120693,0.10828834510041385,0.18095745989096151,0.15143669015330039,-0.02933643976818984,0.28250674766882788,0.24295467594852427,-0.11956440386476731}},
  {{0.18849555921538758,0.15930932136463169,-0.029143784754983484,-0.084704440755327362,0.038397243543875255,0.069446412049998282,0.11575438604355456,0.18862073125730036,0.15940329609022919,-0.029259366222348301,0.29348701798374566,0.25635880369544839,-0.12183343003967487}},
  {{0.1954768762233649,0.16680870600061184,-0.028563968400840384,-0.089273758170358111,0.038397243543875255,0.072164696872077536,0.12304226644165049,0.19582752087943994,0.167034768623081,-0.028896384111032441,0.30409939458559493,0.26947819916009608,-0.12389600334518279}},
  {{0.20245819323134223,0.17437950703035834,-0.02804766120122653,-0.093771119966440164,0.038397243543875255,0.074883772485966574,0.13025838618977528,0.20253498002136794,0.17444971905192924,-0.028115704568691061,0.31432352212022252,0.28246626002674768,-0.12562911949934732}},
  {{0.20943951023931953,0.18208828646000291,-0.027318081707212002,-0.09838467994395679,0.038397243543875255,0.077702560572990839,0.13769075186124652,0.20952279579140129,0.18216305157220469,-0.027392268660999589,0.32466851273031622,0.29584280289995629,-0.12721114516286369}},
  {{0.13962634015954636,0.1102129306309898,-0.029296290958951636,-0.051281174047746951,0.045378560551852569,0.055813059662388545,0.061716415075811701,0.14007005236928963,0.11046083882703112,-0.029726060250432083,0.21387648297883299,0.16768811699037356,-0.097470283584903158}},
  {{0.14660765716752369,0.11685145591914016,-0.02972620638029037,-0.055363287928941886,0.045378560551852569,0.058009538931527452,0.067994898090423167,0.14669594467806435,0.11691798157245534,-0.029807655939377668,0.2248401875256423,0.17900653252328361,-0.10119757485949399}},
  {{0.15358897417550102,0.12364321788102957,-0.02990263117924254,-0.059591638712106064,0.045378560551852569,0.060313146453360049,0.074526895377781927,0.15372634733727217,0.12373757432477918,-0.030031572202877437,0.23598843254104043,0.19078028325501831,-0.10480046095293906}},
  {{0.16057029118347829,0.13058901420500713,-0.029808003508538253,-0.063978140471122644,0.045378560551852569,0.062731221685264307,0.081331812063838729,0.16119377423678949,0.13096232369793256,-0.030404333217122537,0.24733081520517336,0.20304708746936731,-0.10826286334205848}},
  {{0.16755160819145562,0.13756093250912982,-0.029952190767014605,-0.068171550299962372,0.045378560551852569,0.0650907210979704,0.087884425198440613,0.16766716314071897,0.1376460518393971,-0.030059198278557159,0.25786932654387368,0.21485489529712068,-0.11118669294405117}},
  {{0.17453292519943295,0.14465419902549298,-0.029927124855748725,-0.072451381275270191,0.045378560551852569,0.067537603323370693,0.094612159974886548,0.17444920575885642,0.14455070014093543,-0.029849651821436833,0.2684962075181207,0.22696652018882113,-0.11398284402644483}},
  {{0.18151424220741028,0.15190232277672086,-0.029666904319368474,-0.076870194796742564,0.045378560551852569,0.070064293542628012,0.10155668351219801,0.18134488726151618,0.15178192298416998,-0.02950752577085845,0.27918963042911499,0.23949984670853686,-0.11656073307911752}},
  {{0.18849555921538758,0.15930686211188205,-0.029154269358901849,-0.081422116164559452,0.045378560551852569,0.072730622126649991,0.10877491965042736,0.18859024255075807,0.15938381470477564,-0.029240362496153291,0.28999607704312569,0.25249590911733205,-0.11892302460445364}},
  {{0.1954768762233649,0.16679878164493767,-0.028604959455652942,-0.0859742286339166,0.045378560551852569,0.075423373891926548,0.11601995555507087,0.19571062970696887,0.16695877664063732,-0.028824450291253832,0.30064097707914705,0.26554744643549838,-0.12106866887108191}},
  {{0.20245819323134223,0.17442869984590961,-0.027847601551634432,-0.090638482280447741,0.045378560551852569,0.078214085974096459,0.12347539267356104,0.20307723347864406,0.17482258680737559,-0.028435951192059994,0.31137860299052622,0.27897706198575301,-0.12304139940711672}},
  {{0.20943951023931953,0.18208793955242736,-0.027319649044245376,-0.095117765094377194,0.045378560551852569,0.080946673919521414,0.13068662763971847,0.20951825253144193,0.18216018342317628,-0.027389399089611115,0.32144024539996396,0.29196374505610101,-0.12459501496351724}},
  {{0.13962634015954636,0.11021603278433674,-0.029286146962200391,-0.047921504216010921,0.052359877559829883,0.059286098425732604,0.054848460644068155,0.14009286780628202,0.11047948287761741,-0.029737294664603939,0.20953156355681507,0.16387383574201661,-0.093579969187304948}},
  {{0.14660765716752369,0.11685449152659907,-0.029715289032383765,-0.052010555006261658,0.052359877559829883,0.061466990742658295,0.06111831110801997,0.14672752809804765,0.11693749497281632,-0.02982763023384585,0.22063066515771163,0.17518448524218902,-0.097457378453996504}},
  {{0.15358897417550102,0.1236523315388319,-0.029869412158492641,-0.056260270629199069,0.052359877559829883,0.063762245520633837,0.06766334762748788,0.15382048262514675,0.12379737288443855,-0.030090039389611342,0.23195159154340053,0.18699019164428096,-0.10122238312906236}},
  {{0.16057029118347829,0.130540853418186,-0.029999014442190202,-0.060498335857871365,0.052359877559829883,0.066088307458369591,0.074227431135400368,0.16065622382601824,0.13060868513759874,-0.030077626752449856,0.24296481503528553,0.19883016993510755,-0.10463364690779497}},
  {{0.16755160819145562,0.13756723786719718,-0.029926758600967648,-0.064846074153619523,0.052359877559829883,0.06850587852243338,0.080992840969848129,0.16774056306011642,0.13769305842285121,-0.030104735149009649,0.25404539950380356,0.21103233040973868,-0.10785990436978983}},
  {{0.17453292519943295,0.1445546523506647,-0.030265197156928929,-0.068912809296031469,0.052359877559829883,0.070772336917826417,0.087326996117851288,0.17374354893476474,0.14392237065820132,-0.029533834948052021,0.26428466296605435,0.22247014629768075,-0.11072911569538739}},
  {{0.18151424220741028,0.1519407879054743,-0.02954380596009094,-0.073614251045208939,0.052359877559829883,0.073495338261379967,0.094750520429582583,0.18159751584111189,0.15200779497168054,-0.02961893665795742,0.27568915312635456,0.23583958602318875,-0.11346462021769334}},
  {{0.18849555921538758,0.15907257431280827,-0.029859504085530099,-0.077644500685067827,0.052359877559829883,0.075830614591913509,0.1011187798849271,0.18735733889640416,0.15811481182257556,-0.028805764225944948,0.28547389718248117,0.24730943646535203,-0.11581247663779165}},
  {{0.1954768762233649,0.16679190245111652,-0.028633460901712572,-0.082630662628844706,0.052359877559829883,0.078757897826282855,0.10902950192940516,0.195630103255923,0.16690582583134711,-0.028775283864056422,0.29711133425198033,0.26158473997769544,-0.11815807288637356}},
  {{0.20245819323134223,0.17441088541028646,-0.027920836917866704,-0.08726855765123441,0.052359877559829883,0.081517119253490367,0.11642692792608811,0.20287179917342171,0.17468656758327789,-0.028311149658360225,0.30785685836686477,0.27491985571010513,-0.12020668207591921}},
  {{0.20943951023931953,0.18208769365563085,-0.027320766125234996,-0.091800081664168351,0.052359877559829883,0.084260826284798238,0.12370177625832737,0.20951519731631019,0.18215811145087632,-0.027387570747018402,0.318127438314179,0.2880310165754611,-0.12189724948645971}},
  {{0.13962634015954636,0.11018783456681237,-0.029388766691067929,-0.044423955721594285,0.059341194567807204,0.062801736176370068,0.047885131462174282,0.13979472245379856,0.11029564674571803,-0.029548583225534147,0.20479401780000411,0.15979321383059192,-0.089425394708553471}},
  {{0.14660765716752369,0.11686812051577439,-0.029666124600056788,-0.04862469936902853,0.059341194567807204,0.065016150497501618,0.054300343128993019,0.14686667894363467,0.11702581702591554,-0.029914017439548756,0.2163694458695283,0.17137313985543565,-0.093621694488993795}},
  {{0.15358897417550102,0.12367127929051594,-0.029800655537869643,-0.052894664931834222,0.059341194567807204,0.067301346191303471,0.060855597170801232,0.15401214873459798,0.12392138838832407,-0.030207524435963209,0.22786136241824245,0.1832063678231961,-0.097550445167669642}},
  {{0.16057029118347829,0.13054174038958336,-0.029995950352970039,-0.057094233352613481,0.059341194567807204,0.069588746313867467,0.06734245379647287,0.16066470339667976,0.13061415931176149,-0.030082832841136581,0.23886097676349125,0.19491648461722863,-0.10103939522441485}},
  {{0.16755160819145562,0.13757674707412834,-0.029889493858581875,-0.061471519042569818,0.059341194567807204,0.07200162706292855,0.074132776366838585,0.16784520578178563,0.13776181212502323,-0.030168396962917003,0.25012636367788194,0.20717326592973817,-0.10442543538309985}},
  {{0.17453292519943295,0.14469171983510562,-0.029811914450329376,-0.065799603474458332,0.059341194567807204,0.074427856975615936,0.080886965249295478,0.17461298833389552,0.1447572994044494,-0.029884602286147463,0.2610001484358993,0.21936307392634491,-0.10743737708566163}},
  {{0.18151424220741028,0.15199183877917138,-0.029382253954513472,-0.070313087891168205,0.059341194567807204,0.077005108802029806,0.087977995150561525,0.18192879911470952,0.15230338228146548,-0.029765154342531259,0.27217156468690612,0.23216859905065959,-0.11031690091241958}},
  {{0.18849555921538758,0.15925053140976847,-0.029306859414919999,-0.074578251094642958,0.059341194567807204,0.079509761898794704,0.094750327589516875,0.18847435884194502,0.15912256589039725,-0.029289715323164038,0.2825519962388679,0.24433941223065317,-0.11279427613393729}},
  {{0.1954768762233649,0.16678728173728227,-0.028652718763826322,-0.079239338046576846,0.059341194567807204,0.082169059653750653,0.10206796137056356,0.19557646866029429,0.16686991272115295,-0.028742956606858487,0.2935004415908587,0.25758262219327804,-0.11515791360989325}},
  {{0.20245819323134223,0.17439676724165054,-0.027978469472691617,-0.083855918708443639,0.059341194567807204,0.084898404450430384,0.10941406853612942,0.20271328653401138,0.17457931689468309,-0.028216407563778828,0.30426880149905966,0.2708357147766951,-0.11728994041320188}},
  {{0.20943951023931953,0.18214518160335033,-0.027092602532698129,-0.088586299973602678,0.059341194567807204,0.087727458524663252,0.11697397648204047,0.21009404446850216,0.18258535611212218,-0.027709848181456938,0.31513087971688203,0.28447395584845314,-0.11924462641390958}},
  {{0.13962634015954636,0.11018271141069842,-0.029412749188888268,-0.040919018183394371,0.066322511575784518,0.06642499275048519,0.041022112670229566,0.13970888082509247,0.11025005611957106,-0.02948949770469933,0.20008899630319471,0.15579537919154132,-0.085213245100330751}},
  {{0.14660765716752369,0.11687848368846146,-0.029629472375643177,-0.045169044254133969,0.066322511575784518,0.068642312262298569,0.047489556066773395,0.14696556273961386,0.1170920430816563,-0.02997298624018192,0.21193798826573079,0.16747807171289325,-0.089629673363467804}},
  {{0.15358897417550102,0.12370223117829893,-0.029689347728974663,-0.049497919897468989,0.066322511575784518,0.070934851555388326,0.054111141493079752,0.15431563002345822,0.12412255732765307,-0.03039021812986617,0.22372650407777106,0.17944023669542528,-0.093785075082619462}},
  {{0.16057029118347829,0.13054314901863659,-0.029991026923269729,-0.053631876514475853,0.066322511575784518,0.073169299776233349,0.060479337926317572,0.16067805283945238,0.13062301141122831,-0.030090868469692833,0.23463198946798366,0.19094609058033879,-0.097318450093780651}},
  {{0.16755160819145562,0.13758594577999347,-0.029854171575004772,-0.058036795107014108,0.066322511575784518,0.075575360597032695,0.067290510383865854,0.16794199930336745,0.13782694485210098,-0.030226200403044669,0.24607911613928948,0.203250651740188,-0.10086611934163317}},
  {{0.17453292519943295,0.14469173382921874,-0.029811786393143146,-0.062347784261989725,0.066322511575784518,0.077972125973502435,0.073998099274696166,0.17461403410651169,0.14475750014708419,-0.029885584521969974,0.25700467208252015,0.21536643506545544,-0.10398672296210733}},
  {{0.18151424220741028,0.15208944243510986,-0.029078798150866121,-0.067034382874767831,0.066322511575784518,0.080632826203184488,0.081346406166045854,0.1825502886320361,0.15285607700035847,-0.030039818747910878,0.26880051827008283,0.22867868331416166,-0.10715709912461721}},
  {{0.18849555921538758,0.15946636045865778,-0.028642808420844403,-0.071510841503414219,0.066322511575784518,0.083299018701337726,0.088491219348494632,0.18981570330678255,0.16033052904720968,-0.029871311342526879,0.27972404047384414,0.24148929050077106,-0.10974891206329231}},
  {{0.1954768762233649,0.1667851008066091,-0.02866219029514061,-0.075799060057179929,0.066322511575784518,0.085659058773797453,0.095136335632394972,0.19555074696998906,0.16685201191096821,-0.028727876862878705,0.28980507245287451,0.25354069392013057,-0.11206416612326911}},
  {{0.20245819323134223,0.17438611455490013,-0.02802158790651799,-0.080398263555805066,0.066322511575784518,0.088359546909280537,0.10243610930453745,0.20259816909476958,0.17449878652355011,-0.028149389156289159,0.30060848843613569,0.2667211549536106,-0.11428640436631583}},
  {{0.20943951023931953,0.1821208704917239,-0.027190716442228251,-0.085096611272713618,0.066322511575784518,0.091151864931738519,0.10992706224303331,0.20983152061821636,0.1824023536062864,-0.027556561191223728,0.31146497432819026,0.28024624306577894,-0.11631643324499957}},
  {{0.13962634015954636,0.11023092890781182,-0.029237577704180836,-0.037486389339692949,0.073303828583761846,0.070199490281486809,0.03438276650008687,0.14020022992176151,0.11056913147617489,-0.029788744070831628,0.19565534301966592,0.15209987935406483,-0.081042570203164868}},
  {{0.14660765716752369,0.11687647225892757,-0.02963760382519863,-0.041619564881076154,0.073303828583761846,0.072337248272256932,0.040653677706220831,0.14693810619256334,0.11707769925064383,-0.029953774733335287,0.20725847605812822,0.1634387028270137,-0.085440032585504977}},
  {{0.15358897417550102,0.12373863941502683,-0.029560247248515213,-0.046051269623828064,0.073303828583761846,0.074656614287749293,0.04740502920469012,0.15465661409297243,0.12435649927815313,-0.030589976869676135,0.2194874925152136,0.1756447753867845,-0.089894967368701034}},
  {{0.16057029118347829,0.13054453361098761,-0.029986252284179924,-0.05010814325210293,0.073303828583761846,0.076831546268377515,0.053636537368417142,0.16069060444388819,0.1306316203214965,-0.030098224313138796,0.23026724588032924,0.18691388948257456,-0.093462177858687226}},
  {{0.16755160819145562,0.13758927359909212,-0.029841808513529796,-0.054525855378841248,0.073303828583761846,0.079222108102914052,0.060445001899164234,0.16797406438229373,0.13784976350288408,-0.030244504240943465,0.24185632769839077,0.19922401788507935,-0.097159028279621848}},
  {{0.17453292519943295,0.14469130884783224,-0.029813761818942054,-0.058834930100543394,0.073303828583761846,0.081595621775112079,0.067127418509242753,0.17460823625739599,0.14475377818631729,-0.029881983400132078,0.25288195869573377,0.21130505489446885,-0.10041253308657033}},
  {{0.18151424220741028,0.15194505034826922,-0.029530645102531332,-0.063287523837550666,0.073303828583761846,0.084081203316131087,0.074065617766588182,0.18162286340867781,0.15203103762325301,-0.029630023537602797,0.26405912672121523,0.2238474689731326,-0.10349990458326405}},
  {{0.18849555921538758,0.15931118708078698,-0.029140980074062496,-0.067782471413610101,0.073303828583761846,0.086627959580444877,0.081107348802490403,0.18862068021576991,0.15940760161260431,-0.029256093646897772,0.27511243378818667,0.23657546726579395,-0.10632018659292766}},
  {{0.1954768762233649,0.16678677987437743,-0.028656644492971554,-0.072311760165232455,0.073303828583761846,0.089231810138241441,0.088240477856668942,0.19556628202995424,0.16686173582561353,-0.028737587207602479,0.28603057344941674,0.24946725500760875,-0.10887581544664637}},
  {{0.20245819323134223,0.17437996189052143,-0.028046426019301119,-0.076896529015820059,0.073303828583761846,0.091903940204634826,0.095497383307881711,0.20253586731532244,0.17445187738230963,-0.028115345961308331,0.29687875120484664,0.26258172165346572,-0.11119430011631252}},
  {{0.20943951023931953,0.18210166841090475,-0.027267101385491009,-0.0815659142665702,0.073303828583761846,0.094660142457263258,0.10292310456903464,0.20963512325480957,0.18225930014495817,-0.027446071852335156,0.30773922727825098,0.27600071415016808,-0.11330529987426192}},
  {{0.13962634015954636,0.11020589945404584,-0.029326396241463593,-0.0338065808536177,0.080285145591739146,0.073973954240588294,0.02749604489453563,0.13995659451543335,0.1104088417606249,-0.029641627554738568,0.19047336464648168,0.14785760874911139,-0.076422992215683758}},
  {{0.14660765716752369,0.1168641085702414,-0.029682181184354856,-0.037980101404875663,0.080285145591739146,0.076106346932073549,0.033801959280042274,0.1468141951462251,0.11699732236751172,-0.029878047513288951,0.20234155621057293,0.15926894063806396,-0.081053374535049169}},
  {{0.15358897417550102,0.12363799867534943,-0.029922154159098806,-0.042203711416260656,0.080285145591739146,0.078300188959184849,0.040219403838449151,0.15367255943673247,0.12370207147395477,-0.029999090003047308,0.21405628122595272,0.17088291285061469,-0.085377729083227202}},
  {{0.16057029118347829,0.13054477378864021,-0.029985634049718445,-0.046518481493584882,0.080285145591739146,0.080576487883189635,0.046810499091967619,0.16069174215927481,0.13063271384088293,-0.030098668997313546,0.22575154951079088,0.18281108411749758,-0.089459623957650253}},
  {{0.16755160819145562,0.13758218213944307,-0.029869119906493179,-0.05092559560469679,0.080285145591739146,0.082938487660494331,0.053579756826052538,0.16789842494385235,0.13779945702377147,-0.030198977693962736,0.23741967438666417,0.19506091810111975,-0.093285173565371513}},
  {{0.17453292519943295,0.14469183418892015,-0.029812907768760631,-0.055262700334250632,0.080285145591739146,0.085302261149217337,0.060280504858577583,0.17460807583430055,0.14475516653387505,-0.029880791254885679,0.2486364875400541,0.20718660280665924,-0.096713282753413135}},
  {{0.18151424220741028,0.1519528643120262,-0.029502720565232461,-0.059741797771050632,0.080285145591739146,0.087778268005850452,0.067235673160164211,0.18169308820820101,0.15208226486783485,-0.029669161276658206,0.25999004272103543,0.2197713416396736,-0.099961258805823419}},
  {{0.18849555921538758,0.15932207981700081,-0.029101100689836085,-0.064252415295903573,0.080285145591739146,0.09031066434970228,0.074278743634229177,0.18872352100838299,0.15948079618145317,-0.029314757974867857,0.27118140370808524,0.23251340666792261,-0.10292122633093735}},
  {{0.1954768762233649,0.16679546069279977,-0.028624533244662839,-0.068783596909832004,0.080285145591739146,0.092893488088580667,0.081392737103396964,0.19565221468212482,0.16692033750422455,-0.028788382061164276,0.28219405155249161,0.24538229981962403,-0.1055961487783581}},
  {{0.20245819323134223,0.17438097169432773,-0.028043181908919974,-0.073355682105877409,0.080285145591739146,0.095537160060395157,0.088608446631011431,0.20255102567693994,0.17445661868513479,-0.028128032919997641,0.29309347456785934,0.25843415239810724,-0.10801575514557504}},
  {{0.20943951023931953,0.182089707338215,-0.027313918959242688,-0.077997833757524393,0.080285145591739146,0.098257190963947763,0.095970637467035297,0.20952442806547952,0.18217059187206167,-0.027389266327629298,0.30396396525814129,0.27175042877485284,-0.11021212736553765}},
  {{0.13962634015954636,0.11020537133897022,-0.029329095112003118,-0.030118213387746062,0.087266462599716474,0.077866308631300687,0.020718705201589069,0.13994499424651177,0.11040412514465098,-0.0296325938407127,0.18530795021316954,0.14370750882196243,-0.071719300623221016}},
  {{0.14660765716752369,0.11685383276573612,-0.029718604196894049,-0.034279372277985651,0.087266462599716474,0.079966883578322004,0.026980428762905767,0.14671686994463648,0.11693137671153798,-0.029820541163854717,0.19727649536516717,0.15504915078361139,-0.076507352916392671}},
  {{0.15358897417550102,0.12374898795373529,-0.029530291843095642,-0.038807442746223296,0.087266462599716474,0.08228136142457565,0.033823240738361932,0.15469816553596649,0.12441286295890124,-0.030594813830149298,0.21006549465264238,0.16744272639666516,-0.081431116324208658}},
  {{0.16057029118347829,0.13054312730849618,-0.029991683902171329,-0.042859300809172982,0.087266462599716474,0.084405734600039153,0.039999242735896813,0.16067561544750963,0.13062169002662599,-0.030089184351119305,0.22107239474397747,0.17863162405428207,-0.085300742772979665}},
  {{0.16755160819145562,0.13756648776021718,-0.029929163145999034,-0.047239087140733903,0.087266462599716474,0.086729201832045438,0.04670256643229477,0.16773559774431121,0.13768866786448158,-0.030102621878386044,0.23277889026497531,0.19077276138063334,-0.08924596928625754}},
  {{0.17453292519943295,0.14469907162353104,-0.02978846343649031,-0.051643532459787103,0.087266462599716474,0.089101350275619495,0.053479122839297684,0.17466612129722728,0.14479979634753939,-0.029911444735248736,0.2443044157755741,0.20304802297825503,-0.092900642993239621}},
  {{0.18151424220741028,0.15197221123232413,-0.029433155671387282,-0.056162228539656654,0.087266462599716474,0.091573093483285573,0.060469693156162144,0.18186762830007625,0.15221005719735961,-0.029766158705717322,0.25587443999706772,0.21570910157379072,-0.096328411387053031}},
  {{0.18849555921538758,0.15934564451946762,-0.029014844782751299,-0.060692485886622079,0.087266462599716474,0.094092014352365444,0.067518974362500581,0.18894354207537511,0.15963933304046302,-0.029438966345377113,0.26721722420801641,0.22847455446042753,-0.099436098984800658}},
  {{0.1954768762233649,0.1668166412478064,-0.028545898812444643,-0.065226377785806061,0.087266462599716474,0.096653206622841645,0.074614060631571638,0.1958577318323956,0.16706456638245273,-0.02890715876148197,0.27832845471765566,0.24132136920770661,-0.10223440609549826}},
  {{0.20245819323134223,0.17439389602471311,-0.02799454554047015,-0.069785715703596429,0.087266462599716474,0.099267439890150008,0.081787548971429314,0.2026862291380517,0.1745448832138852,-0.028210720283032915,0.28928043492754402,0.25430907893699528,-0.10475793004524736}},
  {{0.20943951023931953,0.18208901146058457,-0.027316471159312621,-0.074400573201841402,0.087266462599716474,0.10195036878961727,0.089085242692882483,0.20953552303687145,0.18216327998327486,-0.02740585531272164,0.3001620098067756,0.26752115673545596,-0.10704219057720832}},
  {{0.143116998663535,0.11351294686756741,-0.029542108734908371,-0.064629500074101107,0.020943951023931952,0.045376563939274216,0.08906280177543674,0.14333694230951766,0.11364594607749039,-0.029752582235502065,0.23337885513806297,0.18627387733415551,-0.11173517024822782}},
  {{0.15009831567151236,0.12032301885177361,-0.029477086164742667,-0.069024770314412218,0.020943951023931952,0.047798458750084032,0.095880546132958211,0.15118390900675913,0.12096512401418971,-0.030516564376050243,0.24477477711771592,0.19854252849290308,-0.11525825947425117}},
  {{0.15707963267948966,0.12708346045905455,-0.029940893120013922,-0.073024381105478556,0.020943951023931952,0.050066431956517311,0.10214758771361465,0.15725184284662577,0.12720505595672307,-0.03010163476785406,0.25478485994849964,0.20980742205701619,-0.11800253727273873}},
  {{0.16406094968746696,0.13403500211147462,-0.029995997372776743,-0.077278757140752746,0.020943951023931952,0.052494767174703992,0.10883024461622139,0.16414273431193893,0.13410196181392262,-0.030070270598116452,0.2652969249362398,0.22182264655138148,-0.12075370473391035}},
  {{0.17104226669544431,0.14111094128562904,-0.029901079575460406,-0.081609054570159892,0.020943951023931952,0.054996232859193972,0.11566202265330246,0.17112368469438474,0.14117873363599076,-0.02997471159664351,0.27579799385655335,0.23410570729500554,-0.12330202650038183}},
  {{0.17802358370342158,0.14830303147408036,-0.029687691719605981,-0.085992898033003959,0.020943951023931952,0.057561021513972035,0.12261067896816119,0.17811361941593146,0.14837649632708697,-0.029769456753409008,0.28623124349667595,0.24659764531005202,-0.12562720533024638}},
  {{0.18500490071139894,0.1556205543905923,-0.029317756182462639,-0.090455727296539903,0.020943951023931952,0.060203527114394473,0.12971617381047637,0.18522350832324158,0.15576557649888753,-0.029523947179895198,0.29667120375826017,0.25937015392444218,-0.12775764395649178}},
  {{0.19198621771937624,0.16307662919009194,-0.028736926744693223,-0.095034098433762759,0.020943951023931952,0.06294410307367887,0.13703562122149451,0.19260503517382357,0.16344720008623986,-0.029329868767291087,0.30721841020238871,0.27252604884087955,-0.12972782201467306}},
  {{0.19896753472735354,0.17056849113618006,-0.028366880765645721,-0.099440839757755833,0.020943951023931952,0.065632730636110748,0.14413035651062089,0.19904907645465125,0.1706409855083392,-0.02843962698683792,0.31711875015968621,0.28527430684292238,-0.13128602056358005}},
  {{0.2059488517353309,0.1782207517417673,-0.027692185095974285,-0.10402712149908214,0.020943951023931952,0.068452970873209784,0.15153690818988752,0.2060439424293711,0.17830103350566676,-0.027778160568251987,0.32731310155854659,0.29858325067132813,-0.13275774000959303}},
  {{0.143116998663535,0.11353234175023215,-0.029469950927674793,-0.061511978764535236,0.027925268031909273,0.04860160277988082,0.082189108173350636,0.14355432342992316,0.11377499319882607,-0.029893705367533083,0.22967252963720619,0.18276717385344599,-0.10841813469254659}},
  {{0.15009831567151236,0.12023163927387263,-0.02983321609633308,-0.065613643984844719,0.027925268031909273,0.050867355138942839,0.088556376733243833,0.15019821764743327,0.12030565056344217,-0.029925658162718617,0.24030398307604423,0.19422636948698177,-0.1116919043058523}},
  {{0.15707963267948966,0.12709333429002098,-0.029901384487037191,-0.069891552575231858,0.027925268031909273,0.053254178084589571,0.095221269397808131,0.15736411576518819,0.12727833060279303,-0.030170282765222843,0.25121358831684348,0.20622111987576575,-0.11488481822852456}},
  {{0.16406094968746696,0.13403509356629278,-0.029995543032749351,-0.074122192497787204,0.027925268031909273,0.055655992168890007,0.10185359049393496,0.16414388340159466,0.13410288036016793,-0.030070884759908934,0.26174686713239292,0.21815289107348912,-0.11771684049986045}},
  {{0.17104226669544431,0.14111135903844602,-0.029899782919683746,-0.078455782112650002,0.027925268031909273,0.058144834775624051,0.10867603694823701,0.1711270485132628,0.14118102938159491,-0.029976683425862422,0.27234208934384141,0.23042673206724743,-0.12037182732356183}},
  {{0.17802358370342158,0.14830216394289741,-0.029691568620207245,-0.082838548935661172,0.027925268031909273,0.060694956671161086,0.11560893635297165,0.17810208094307073,0.14836926645145718,-0.029762167073020918,0.28285363910255873,0.24289801983033424,-0.12279486673578409}},
  {{0.18500490071139894,0.15561337373443385,-0.029347058244017756,-0.087286243635902178,0.027925268031909273,0.063315604871408637,0.12267735800442085,0.185138887586005,0.1557114873373466,-0.02947132565944497,0.2933308053459075,0.2556116261659736,-0.12500619854870348}},
  {{0.19198621771937624,0.16305741506343158,-0.028815512750095834,-0.091832983759491962,0.027925268031909273,0.066025671293007973,0.12993448500835389,0.19237779078090914,0.16330207276397163,-0.0291884144038492,0.30386921429862607,0.26866335244540923,-0.12703993812579084}},
  {{0.19896753472735354,0.1705682531610303,-0.028367971274168721,-0.096294251874604511,0.027925268031909273,0.068728980426142838,0.13709869781432579,0.19904590876421105,0.17063898839729635,-0.028437629041225158,0.31398472888069889,0.28154541084922319,-0.12873430364041533}},
  {{0.2059488517353309,0.17822011926284212,-0.027695031429892891,-0.10088062012287401,0.027925268031909273,0.071535887880446833,0.1444919938879132,0.20603502112171604,0.17829592700590025,-0.027772157255860203,0.32424675804295872,0.29483886607764165,-0.13028926656540607}},
  {{0.143116998663535,0.1135013173548466,-0.029585641588344092,-0.058211164595947065,0.034906585039886591,0.051835181604300895,0.075140383468074987,0.14320596538337665,0.11356788846193898,-0.029667795773019156,0.22544315484041783,0.17885964169716861,-0.10479530014972363}},
  {{0.15009831567151236,0.12023474039432125,-0.029821904083123622,-0.062404557413974,0.034906585039886591,0.054129931955926379,0.081628565442426526,0.15023132695643598,0.12032590980631616,-0.029946743236646069,0.23646258723408042,0.19054283691052445,-0.10832497094631149}},
  {{0.15707963267948966,0.12711843554168886,-0.02980258023876663,-0.066746687316247832,0.034906585039886591,0.056532823846696473,0.088373905997003011,0.15764444467349187,0.12746089681860437,-0.030341758789771127,0.24765333042472973,0.20269088994466825,-0.11171009250116591}},
  {{0.16406094968746696,0.1340367148782329,-0.029988490906516833,-0.070918215766493348,0.034906585039886591,0.058889299552626874,0.094901625158936978,0.16416462167430301,0.13411612069457782,-0.030083831023653376,0.25810820371789772,0.21444152849728834,-0.11458558288317498}},
  {{0.17104226669544431,0.14113443701365966,-0.029773239310272991,-0.07526387497794651,0.034906585039886591,0.061471156996785285,0.10183174017010985,0.17161079977640792,0.14144202165663916,-0.030302709985610823,0.26896416368840004,0.22687383952478832,-0.11735778107204448}},
  {{0.17802358370342158,0.14830641487171908,-0.029663968063531564,-0.079606615849885778,0.034906585039886591,0.063908778163894564,0.10860900331058042,0.17817039559455672,0.14842663874531326,-0.029796487120215539,0.27943448890669792,0.23914257177911519,-0.11989926350736119}},
  {{0.18500490071139894,0.15561030763664013,-0.029359872283104348,-0.084078084560865782,0.034906585039886591,0.066501216440307445,0.11567345252639726,0.18510163915033009,0.15568776245101643,-0.029448083466645389,0.28993165711083613,0.25183121213471937,-0.12217926509731196}},
  {{0.19198621771937624,0.16304579714081402,-0.028863231681597497,-0.088603683524916696,0.034906585039886591,0.069185267009072876,0.12288329967058649,0.19224040786436628,0.16321383300772946,-0.029103202702817278,0.30049069916907606,0.26480629750529955,-0.12428901561812412}},
  {{0.19896753472735354,0.17062136394079733,-0.028149700646893448,-0.093247967974491835,0.034906585039886591,0.071970237761213529,0.13031309995012438,0.19965671086475306,0.17104461339452559,-0.028807954708073218,0.31116244175049201,0.27817616054895333,-0.12623571936983435}},
  {{0.2059488517353309,0.17821972555769006,-0.027696811558210872,-0.097686785025593484,0.034906585039886591,0.074685059094880463,0.13746600594144293,0.2060296717205832,0.17829269742862042,-0.027768676607512241,0.32110392459547338,0.29104485348191073,-0.12774660338780819}},
  {{0.143116998663535,0.11350416553476725,-0.029575329034364835,-0.054941396721322699,0.041887902047863912,0.055185400952306361,0.068239529713623723,0.14323664714444378,0.11358623914192284,-0.02968761366850662,0.22136273755972641,0.17512789343188789,-0.10117687553779717}},
  {{0.15009831567151236,0.12024419876584531,-0.029787135286633258,-0.059156663888101091,0.041887902047863912,0.057473701530482535,0.074743169545208016,0.15033243102153526,0.12038832903708326,-0.030010763848933385,0.23255395101388499,0.18684658009698774,-0.10486474463307714}},
  {{0.15707963267948966,0.12707525101895681,-0.029973685495574411,-0.063361336330696419,0.041887902047863912,0.05979257777163724,0.081266669616508497,0.1571671417865117,0.12714360354136353,-0.030053879691563347,0.2434438005416778,0.19860099071166878,-0.10820480428607628}},
  {{0.16406094968746696,0.13404321162555469,-0.029962006630497119,-0.067674021804521561,0.041887902047863912,0.062201137580032685,0.087988011363691665,0.16424119857005107,0.13416522137863263,-0.030131309894232947,0.25440083905870953,0.21071110175264754,-0.11136450780039206}},
  {{0.17104226669544431,0.14100466904560643,-0.030230052007776165,-0.071758137672912281,0.041887902047863912,0.064558353716041017,0.094432086730222603,0.17064879882568271,0.14058664500697102,-0.029869088782339855,0.2646854484255029,0.22228394069811297,-0.11416320834045225}},
  {{0.17802358370342158,0.14832134438728461,-0.029624916316977234,-0.076410511344246188,0.041887902047863912,0.06720174559231186,0.10172508258595306,0.17824981818304192,0.1484942255250222,-0.029832467534455877,0.27592747196177647,0.23545934928292081,-0.11687942612524679}},
  {{0.18500490071139894,0.15537198242283753,-0.030105256218223075,-0.080355078766618265,0.041887902047863912,0.069443722172058311,0.10791244776494188,0.18364648432471239,0.15432974128631377,-0.028843976766954101,0.28546657745069687,0.24663826620983231,-0.11918504891451447}},
  {{0.19198621771937624,0.16303874825359221,-0.028892406915431778,-0.085336330093952667,0.041887902047863912,0.072420358065644758,0.11586962145313678,0.19215665195643578,0.16315978719253318,-0.029051397276174205,0.29705638193700074,0.26093039686111424,-0.1214631477198201}},
  {{0.19896753472735354,0.17060299495326556,-0.02822548037111982,-0.089952002668472877,0.041887902047863912,0.075174271584967436,0.1232395776410677,0.19944004647502964,0.17090420753757599,-0.028674319586784767,0.30772869317091678,0.27420167696845477,-0.12348021739913621}},
  {{0.2059488517353309,0.17821946888265258,-0.027697986479181452,-0.09444398489894805,0.041887902047863912,0.077902021583843725,0.13045884741695157,0.20602632741612986,0.17829053582908086,-0.027766601428362934,0.3178803738452588,0.28719911977192919,-0.12512598220377175}},
  {{0.143116998663535,0.11351798014686848,-0.029525063394389889,-0.051641861272807489,0.048869219055841226,0.05862506493601731,0.061398393590741611,0.14338311040744522,0.11367618121316592,-0.029780608870887099,0.21724148809430399,0.17141183850119804,-0.097472198620072434}},
  {{0.15009831567151236,0.12026948908512104,-0.029694362551601367,-0.055892097023047128,0.048869219055841226,0.060912255377064496,0.067935952452526552,0.15059896243960144,0.12055512127452736,-0.03017801218906108,0.22864674622054149,0.18319978406001308,-0.1013398838915895}},
  {{0.15707963267948966,0.12707651779333312,-0.029969214256861568,-0.060041671633389332,0.048869219055841226,0.063186018426142951,0.074359133973962974,0.15717976762083177,0.12715160203406178,-0.030061735254669927,0.23946752810714983,0.19478227599378184,-0.10472758791709348}},
  {{0.16406094968746696,0.13405770658660837,-0.029904741015822252,-0.064395742284598476,0.048869219055841226,0.065597415192076819,0.081124794187497018,0.16440358170063674,0.13427097477472777,-0.030230724025263889,0.25064155053287623,0.20698129200363546,-0.10805684768089692}},
  {{0.17104226669544431,0.14111097033374834,-0.029900221887364915,-0.068679435081885731,0.048869219055841226,0.068011441611849605,0.087822355697654619,0.17112925433885534,0.14118032921621396,-0.029979601294367518,0.26136564267978601,0.21905501931249266,-0.11099075503995071}},
  {{0.17802358370342158,0.14829739367729156,-0.029706960454929855,-0.07306435998949351,0.048869219055841226,0.070513346539920724,0.094709318116941998,0.17807960101672921,0.14834132846771875,-0.029757080064824717,0.27215024885354322,0.23146882832221305,-0.11374662528393166}},
  {{0.18500490071139894,0.1554841347013427,-0.029751822735198497,-0.077277128996564262,0.048869219055841226,0.072937988742473328,0.10134758590386717,0.18436629198967,0.15497619467642568,-0.029158624464273687,0.28236106372564151,0.24343731963632417,-0.11620253169179866}},
  {{0.19198621771937624,0.16303440843666608,-0.02891058422127395,-0.082024315294367059,0.048869219055841226,0.075730141897661765,0.10888601301690475,0.19210458560045471,0.16312602855582789,-0.029019282233926434,0.29354846152987918,0.25702015795455657,-0.11855339157381299}},
  {{0.19896753472735354,0.17058950074689971,-0.028281095844531343,-0.086618323543002404,0.048869219055841226,0.078455619565918303,0.11620573566700447,0.19928266986768114,0.17080101268831518,-0.028578049792298155,0.30424122032028417,0.27021060743741815,-0.12064994269979232}},
  {{0.2059488517353309,0.17828575433676502,-0.027430545412716355,-0.091333010697540823,0.048869219055841226,0.081284093046276956,0.12374947650953812,0.20673733107168801,0.17878964390668731,-0.028179643585615633,0.31504845130916537,0.28380398334421192,-0.12257905950601349}},
  {{0.143116998663535,0.11353465299582306,-0.029465176825726858,-0.048289978052658562,0.055850536063818547,0.062146115342892799,0.054586294393665004,0.1435516083862565,0.11378385666299717,-0.029884667352796677,0.21300549600531665,0.16765454162280269,-0.093641671070372107}},
  {{0.15009831567151236,0.12023024184838872,-0.02983867843681233,-0.052406608465083951,0.055850536063818547,0.064348394490052807,0.060905107089518636,0.15018377003060299,0.12029555661536295,-0.029917325884907572,0.22410544427982906,0.17905785074172961,-0.097454842334624189}},
  {{0.15707963267948966,0.12707956734590234,-0.02995825744893986,-0.056669050744230232,0.055850536063818547,0.066658300144205471,0.067477489838713933,0.15721035618265464,0.12717131617986957,-0.030080541030989706,0.23538185024256453,0.19091725688838976,-0.10113432115546098}},
  {{0.16406094968746696,0.13408066832095214,-0.029815901877168281,-0.061082245791587324,0.055850536063818547,0.069080408943336447,0.074313100106056587,0.16465083988825568,0.1344347682275597,-0.030380079750183329,0.24682610249417486,0.20325206162202017,-0.10465725489981546}},
  {{0.17104226669544431,0.14111289074323838,-0.02989207356965231,-0.065316631066087913,0.055850536063818547,0.071450602571256752,0.080917416276682003,0.17115406475732708,0.14119540007341547,-0.029995588186784612,0.2575057728421753,0.21516658551170431,-0.10765653507771898}},
  {{0.17802358370342158,0.14827103556320992,-0.029796647710939733,-0.069644195927733479,0.055850536063818547,0.073884702715878325,0.087679284478408864,0.17789360644573174,0.14817444682118194,-0.029674664767633564,0.26828447343513351,0.2273836707861247,-0.11054589660619982}},
  {{0.18500490071139894,0.15559015098822659,-0.029416291844416489,-0.074115102310390424,0.055850536063818547,0.076491828779271298,0.094758089202811438,0.18504983931485422,0.1555905739061102,-0.029457320499105401,0.27914712817137011,0.24011889923714083,-0.11314499638056606}},
  {{0.19198621771937624,0.16303182587653789,-0.028921648111748303,-0.078663499075846632,0.055850536063818547,0.079115166299882439,0.10192886795112263,0.19207294315895626,0.16310538658399013,-0.028999830317896397,0.28995567180973425,0.25306695336714097,-0.11555295460234241}},
  {{0.19896753472735354,0.17057937110550486,-0.028322725839495477,-0.083241231108064376,0.055850536063818547,0.08181398591870892,0.10920555525197911,0.19916661857319862,0.17072361489770449,-0.028507928765775448,0.30068487823922446,0.26618997983905129,-0.11773699980792722}},
  {{0.2059488517353309,0.17826283409442567,-0.027524495298999158,-0.087924680920003995,0.055850536063818547,0.084607788170336484,0.11668319593796894,0.20647632034638486,0.17861497381548186,-0.028022309102455931,0.31148712345458618,0.27967462777936974,-0.11973843113508165}},
  {{0.143116998663535,0.11353355967229098,-0.029470257432189981,-0.044832657480915306,0.062831853071795854,0.065726099266322405,0.047727620473126196,0.14353073910148559,0.11377517378932743,-0.029868514791168189,0.20848341591530115,0.16371789525812444,-0.089598896425089766}},
  {{0.15009831567151236,0.12023192585682467,-0.029832728459717326,-0.048964347978546985,0.062831853071795854,0.067914927568404171,0.054048068061108373,0.15020057377539436,0.12030620497800368,-0.029927769633338229,0.21974813589279601,0.17513268212373392,-0.093580447779489234}},
  {{0.15707963267948966,0.12708522961055491,-0.029937908832722317,-0.05324378870876207,0.062831853071795854,0.070212541185113872,0.060625171496404368,0.15726622053006134,0.12720804506028258,-0.030114387052416626,0.23118688763745993,0.18700991011081011,-0.097421463860386956}},
  {{0.16406094968746696,0.13410792528939694,-0.029712252847946638,-0.057720373723860519,0.062831853071795854,0.072646426772358871,0.067536041074279754,0.16493365796953871,0.13462572813956902,-0.030548344907478698,0.24291528461285189,0.19949072766718642,-0.10114600724317648}},
  {{0.17104226669544431,0.14111545890999527,-0.029881709457368781,-0.061897804681004386,0.062831853071795854,0.074967676036202413,0.074034365768208515,0.17118416002285855,0.14121452637071166,-0.030014373503226787,0.25353222986963059,0.2112233392088686,-0.10420743169976837}},
  {{0.17802358370342158,0.14827893564628866,-0.029779928154272262,-0.066225397182273368,0.062831853071795854,0.077358349052666794,0.080753312263566593,0.17792692740234645,0.14820116557096272,-0.02969011092004083,0.26451158552922061,0.22341642648165316,-0.10732151771690866}},
  {{0.18500490071139894,0.15572212173766173,-0.029002928404584398,-0.07093192295969758,0.062831853071795854,0.080141076429588037,0.088243114123709304,0.18589134845950822,0.15634546189033291,-0.029825345624962432,0.27597640281082875,0.23686066841796286,-0.11004931030605535}},
  {{0.19198621771937624,0.16303088825840703,-0.028926175264145825,-0.075251947819043014,0.062831853071795854,0.082577213110047482,0.094998029834986397,0.192059750475332,0.16309678026979602,-0.028991684532128473,0.28627263789823826,0.24906832443651009,-0.11245698259619098}},
  {{0.19896753472735354,0.17057206037076952,-0.028352679104228225,-0.079817619668210674,0.062831853071795854,0.085250516221884579,0.10223706509901687,0.19908502734928477,0.17066772774054523,-0.028459615057548186,0.29705142840382026,0.26213406099867453,-0.11473576676404042}},
  {{0.2059488517353309,0.17824398436546945,-0.027600985737420959,-0.084474489494356486,0.062831853071795854,0.088011075526997926,0.10965472681149405,0.20626879163621406,0.17847247470974739,-0.027899674475623287,0.30786246108233017,0.2755214063164062,-0.11681655317919806}},
  {{0.143116998663535,0.11351220495614139,-0.029547502331119215,-0.04126314866032145,0.069813170079773182,0.069365256532771438,0.040815883026914274,0.14331169970992977,0.11363632044007835,-0.029732458547129817,0.20365259803942717,0.15958736066008627,-0.085329034945633042}},
  {{0.15009831567151236,0.12023679148118542,-0.029815445690982115,-0.045468203787245767,0.069813170079773182,0.071567201557484514,0.047222893879999665,0.15024797594483064,0.12033734912535252,-0.029956467246711013,0.21527292994948191,0.17116697318586396,-0.089574819995269755}},
  {{0.15707963267948966,0.12709291097823111,-0.02991054565854304,-0.049762521985710718,0.069813170079773182,0.073850144518425143,0.053800212710764184,0.1573394928621582,0.12725757040154811,-0.030157839706034199,0.22687124854544827,0.18305445144130783,-0.093580039072872157}},
  {{0.16406094968746696,0.13403527878932156,-0.029995876279316568,-0.054034200961578273,0.069813170079773182,0.076159682962124664,0.060381386538889525,0.16414432895378164,0.13410180416598216,-0.030072026873352371,0.23811915376361178,0.1949488944934408,-0.097205133498913784}},
  {{0.17104226669544431,0.14111658323645096,-0.029877286986533934,-0.058415714507818045,0.069813170079773182,0.07856201699275471,0.067165304149686009,0.17119676068070852,0.14122267352318482,-0.030022147576385907,0.24942326667668854,0.20720869493081981,-0.10063102909127754}},
  {{0.17802358370342158,0.14830230237995704,-0.029692105923117159,-0.062812872921310228,0.069813170079773182,0.08101085004139208,0.074011250584527219,0.17810079262836367,0.14836791237282226,-0.029761704298324834,0.26051889000119482,0.21957944969921508,-0.10375301373053784}},
  {{0.18500490071139894,0.15561219296327417,-0.029355689240662172,-0.067283058049970798,0.069813170079773182,0.083536052330824645,0.081006665091258659,0.18510758862939658,0.15569492006239088,-0.029449310261251457,0.27157483920298109,0.23221890228421421,-0.10663972177175687}},
  {{0.19198621771937624,0.1630324954559661,-0.028920876976604653,-0.071790300261394602,0.069813170079773182,0.086119491391460801,0.088097350228744056,0.19207338003193988,0.16310624768265697,-0.028999568565574535,0.28250101108521003,0.24502898631252856,-0.10926305434760189}},
  {{0.19896753472735354,0.17056813764593645,-0.028368941777272162,-0.076347267225908205,0.069813170079773182,0.088767955542168014,0.095302787971852002,0.19904279111690854,0.17063702948907764,-0.02843577045888002,0.29334042652310754,0.25804516354444063,-0.11164326448635967}},
  {{0.2059488517353309,0.17822935685549435,-0.027659633943101898,-0.080981104213239521,0.069813170079773182,0.09149611376712731,0.10266488994851676,0.20611516675386515,0.17836280057002876,-0.027811738960496823,0.3041712588221599,0.27134354954866075,-0.11380965198910394}},
  {{0.143116998663535,0.11357813019686498,-0.029306191233560999,-0.037847584212553909,0.07679448708775051,0.073196288132396883,0.034250215090016786,0.14399841152385848,0.11406655582382295,-0.030164359542130474,0.19934252375135594,0.15598008822192982,-0.081210853851389819}},
  {{0.15009831567151236,0.12024450756937749,-0.02978828184857801,-0.041915346535403943,0.07679448708775051,0.075307055371083051,0.040428589587467013,0.15032024973252492,0.12038649137581668,-0.029999068756740271,0.21066933846377789,0.16715664619277207,-0.085428714689311805}},
  {{0.15707963267948966,0.1270991998422091,-0.029888640852633097,-0.046214903197119406,0.07679448708775051,0.077569237208980193,0.046990379833114576,0.15739538794355154,0.12729736634944241,-0.03018957774558826,0.22240177259595525,0.17902650234513037,-0.089590904011165151}},
  {{0.16406094968746696,0.13403526882593497,-0.02999603618843635,-0.050480018836360788,0.07679448708775051,0.079852602052868218,0.053538806527681115,0.16414408157256979,0.13410144778060687,-0.030072008803058093,0.233742559851354,0.1908722629770559,-0.093350989042691651}},
  {{0.17104226669544431,0.14111438088375447,-0.029885982910268057,-0.054863768045017962,0.07679448708775051,0.082233400044034594,0.060303406320778137,0.17117263449916828,0.14120659461042162,-0.030007632115108287,0.24515932559481723,0.20310787034657532,-0.096915952993642279}},
  {{0.17802358370342158,0.14830460265924758,-0.029684392908576513,-0.059280078859022763,0.07679448708775051,0.084669213114639777,0.067155508383525644,0.17811923454801351,0.14838196600651241,-0.02977153289359908,0.25641320438668924,0.21550101808513705,-0.10019297472264413}},
  {{0.18500490071139894,0.15561860680390749,-0.029332542145987964,-0.063768146860489483,0.07679448708775051,0.087181497671874095,0.074155915524543786,0.18516662022855016,0.15573737366894741,-0.029482651191970372,0.26761539575871651,0.2281608604538137,-0.10322344453131002}},
  {{0.19198621771937624,0.16303900000618315,-0.028897083803204195,-0.068282791063753234,0.07679448708775051,0.08974714901175844,0.081236223977488545,0.1921359339204787,0.16314973867074348,-0.029035951919315503,0.2786524646975464,0.24096361461186713,-0.10597241453255461}},
  {{0.19896753472735354,0.17056961904168469,-0.028364078520929946,-0.072833570600522313,0.07679448708775051,0.092371019533065452,0.088410846288820746,0.19905877355135132,0.1706451907725326,-0.028447007533656032,0.28956136147188555,0.25393565662680684,-0.10846001943941437}},
  {{0.2059488517353309,0.17822051241373663,-0.027694710181598293,-0.077446759092662257,0.07679448708775051,0.095067022661384629,0.09572004508498419,0.20602982591896271,0.1782964654117741,-0.027766537901237585,0.3004199816482595,0.26715022623691864,-0.11071726372803727}},
  {{0.143116998663535,0.11351430677436493,-0.029544964917611487,-0.034037710577769067,0.08377580409572781,0.076953034165113954,0.027215577934093755,0.14329583778116792,0.11364112484648814,-0.029712268795868538,0.19386631179311653,0.15142327431500674,-0.076481378894710086}},
  {{0.15009831567151236,0.12024304403972338,-0.029794003320995972,-0.03827447109486224,0.08377580409572781,0.079122855755705268,0.033622188453966244,0.15030251198346739,0.12037625172360684,-0.029987334110767927,0.20583644254186778,0.16302186612315978,-0.081089714244130279}},
  {{0.15707963267948966,0.1270989317969228,-0.029890493277199594,-0.042586521639202631,0.08377580409572781,0.081366175844554731,0.04017760750681211,0.15738620725553995,0.12729418956814567,-0.030182011080754204,0.21773251644179037,0.1748909787594437,-0.085428777276003481}},
  {{0.16406094968746696,0.13411433149620913,-0.029691527242492483,-0.047068483808235702,0.08377580409572781,0.083735803338238032,0.047029488866981023,0.16497260598289759,0.13466419778187336,-0.030563211935888891,0.22979705494732297,0.18729617923451122,-0.08957036055762839}},
  {{0.17104226669544431,0.14111018958282098,-0.029902978193438724,-0.05124355237665932,0.08377580409572781,0.085985740665838903,0.053454183329592356,0.17112464992133042,0.14117507846478675,-0.029978388670857909,0.24074513790650265,0.19892830301187411,-0.093061093039675399}},
  {{0.17802358370342158,0.14831297030583562,-0.029655010576769471,-0.055700313633652965,0.08377580409572781,0.088417822152182066,0.060343063243768758,0.1781917895740571,0.14843580733314271,-0.029811291256741528,0.25222208585440453,0.21139995440788828,-0.096523187162900259}},
  {{0.18500490071139894,0.15563373100670261,-0.029277601889576278,-0.060213947603173917,0.08377580409572781,0.09091984063580856,0.06735881733574034,0.18530623185681383,0.15583830742166913,-0.029561176509955094,0.26359510940232533,0.22409948039130131,-0.099710416890762918}},
  {{0.19198621771937624,0.16305488617337946,-0.028838437006941706,-0.064738819437634737,0.08377580409572781,0.09346803619791777,0.074431922055634564,0.19228828581064192,0.16325736781809541,-0.029123468363358548,0.27475322530208918,0.23690110123102293,-0.10259181831339835}},
  {{0.19896753472735354,0.17058045411736256,-0.028323630837696713,-0.069284628042608376,0.08377580409572781,0.09606692175383641,0.08157657177525604,0.19916902121336902,0.17071882797781887,-0.028513265566895714,0.28573676436212814,0.24983090931914292,-0.10519131158726192}},
  {{0.2059488517353309,0.17822078880922637,-0.027693968345866026,-0.073878039063759421,0.08377580409572781,0.098730267190144161,0.088833258855048322,0.20604321830639102,0.1782960016585183,-0.0277808965369475,0.29662700233845679,0.26296268411698182,-0.10754311487881538}},
  {{0.1853892510882893,0.15601749761886455,-0.029331959397263109,-0.085870517929678675,0.031555175455704312,0.065108930487859776,0.11942503188843687,0.18550530655312128,0.15610571030061082,-0.029438859922471371,0.29215098597862738,0.25435717368001781,-0.12366508774610009}},
  {{0.20925724998093315,0.18188562950238912,-0.027338387535131823,-0.098659420688120364,0.037544093336250729,0.077236362103018721,0.13835244460798021,0.20934091915897682,0.18196057590868545,-0.027412956354601847,0.3247882080317635,0.29596132785785734,-0.12748705652541795}},
  {{0.15558352673117509,0.12560365288034447,-0.029936302695426645,-0.057775838631665681,0.051693858130037115,0.064083516599887758,0.070166172220748668,0.15572174428300872,0.12569904252476574,-0.030065959093423866,0.23546523158511135,0.19068913137519206,-0.10255261616381522}},
  {{0.14871899102947209,0.11891563139346384,-0.029709161465281988,-0.058503567560262981,0.041564809795174844,0.056876064028271812,0.073815574901458139,0.14906325539315168,0.11911654803881179,-0.030040592705696506,0.23063680312571039,0.18477384945010814,-0.10436727903211857}},
  {{0.15757856087525127,0.12758779261416131,-0.02991249742093129,-0.043399927064824401,0.082788676458157198,0.080980331452821075,0.041592287131228284,0.15784150472285491,0.12775755608971701,-0.030161999583135049,0.21920353354533725,0.17629925661333889,-0.086304912586760277}},
  {{0.15064610543077078,0.12076367354518933,-0.029851156958759315,-0.067768989627851398,0.023906291740627531,0.049206708902367169,0.09307004946158548,0.15073697702862737,0.1208331331674616,-0.029934733559072568,0.24331557235789711,0.19725265260696179,-0.1138325526546604}},
  {{0.16545517408898777,0.13543884347135704,-0.029986522015802774,-0.075375292478361958,0.027063526212698606,0.055754197214043323,0.10406663760832471,0.16553630229245736,0.13550554303487411,-0.030060129097871792,0.26430895689115697,0.2210424423329802,-0.11864247986554712}},
  {{0.15251432319126099,0.12258643937478221,-0.029897227620893144,-0.045470172542770776,0.072672930431007018,0.073853531895042457,0.046651422032794918,0.15260468667288105,0.12265441703557023,-0.029980686788997304,0.21735629754777011,0.17353544177658731,-0.089291676654494168}},
  {{0.14534251584176863,0.11563941270741009,-0.029659876238597296,-0.037342276514329587,0.080006601450165624,0.075551584363522786,0.032887898088646443,0.14548194003668408,0.11573395534379696,-0.02979102202586054,0.20032537287369095,0.15728871726739377,-0.080379571520774268}},
  {{0.20315560122332704,0.17514553359408774,-0.027975051823551478,-0.10365213060269567,0.017654700871727342,0.065884190239347551,0.15188237809393165,0.20324768997799816,0.1752239176270898,-0.028058127746604471,0.32467033361198139,0.29497705471552982,-0.13334616833361437}},
  {{0.1462357866867991,0.1164993445239693,-0.02969036601614243,-0.051178693230487141,0.053626801441344123,0.061986296685666541,0.059538841574897451,0.14638828659022154,0.11659951486833667,-0.029834574175559216,0.21926956119503929,0.17388256305241989,-0.09656634532842448}},
  {{0.19928555957212055,0.17092336037753483,-0.028303254229086194,-0.082280660786506879,0.058249372221726325,0.08311049200377324,0.10714262739934827,0.19946050058830772,0.17105375680858059,-0.028465185317678512,0.29993553249365806,0.26540485468578479,-0.11681218176374367}},
  {{0.17474171819651121,0.14496545822513521,-0.029572354108695631,-0.079653783836461309,0.030493858566924339,0.060782170613025779,0.1099426724392574,0.17538214856155887,0.14542283686629251,-0.030162704820237037,0.27694806822449525,0.23596534314922363,-0.12063808501572884}},
  {{0.18148733074922785,0.15192865682279272,-0.029489761749500222,-0.058692722647100543,0.082302321227256794,0.088854460372594535,0.065245631512673041,0.18170191487566847,0.15208019635169012,-0.029690320334470496,0.25875939831486416,0.21854467256223012,-0.098908226159802104}},
  {{0.1732745642462053,0.14339510990522139,-0.029834423222034213,-0.073969068421232839,0.040614783127549292,0.064878865297893287,0.098235392382792136,0.17350184859102991,0.14350031128409177,-0.03004605559418853,0.26925449802606638,0.22756056722693332,-0.11566532128301796}},
  {{0.1626614818761323,0.13270960991908565,-0.029692651933525833,-0.059441480503868778,0.057614951022790822,0.069530663374867699,0.071358336069113668,0.1636058397276399,0.13326675327263388,-0.03059793701771019,0.24382436901621665,0.20006968572471812,-0.10319728722495222}},
  {{0.18266563030751201,0.15323594193925019,-0.029207280590478515,-0.070039874986953285,0.061526738677444522,0.078573667999206565,0.087088088797883004,0.18333775599142449,0.15373011368776168,-0.029829639302963319,0.27294031974670124,0.23321397607618535,-0.10976723995786412}},
  {{0.17605080962003553,0.14625782078985491,-0.029765238309034898,-0.059881188184864632,0.073137217777504177,0.082042120562976356,0.068786784385886993,0.17612418442012878,0.1463202350950483,-0.029831366586266998,0.25541484916398466,0.2141064776547055,-0.10119025726417821}},
  {{0.14562493238438168,0.11593345264590105,-0.029589722877172889,-0.042738453459385199,0.069962476872164295,0.070250592218611727,0.043027271404494728,0.1459888344056173,0.11615168741842506,-0.02993868408269746,0.20789121411918887,0.16376125815594816,-0.086869113420741551}},
  {{0.20580921545873601,0.17809430403183096,-0.027597360677657015,-0.085412345210057375,0.060752214012033838,0.086932466490321228,0.11159367011510968,0.20617839072237093,0.17835212572229081,-0.027943281966416982,0.30873205470057058,0.27648915366253723,-0.11765631210933283}},
  {{0.18017734224798651,0.15043173779721122,-0.029950777260628121,-0.081789447389063449,0.032593259186377087,0.063469052582259863,0.11266485064904437,0.17954245435920368,0.1499796998951205,-0.029357099220270633,0.2833260419711518,0.24356308696941226,-0.12155298117131934}},
  {{0.20780850913320456,0.18029050795937171,-0.027447251629417607,-0.081723352720367098,0.070820849375281381,0.092746953395081405,0.10365033627908328,0.20800794228538474,0.18044788763296235,-0.027630309590789964,0.306527350934579,0.27433543066471033,-0.11391614843662927}},
  {{0.18199486524034331,0.15245419514371589,-0.029487046559135453,-0.060898307230954081,0.078624953150217919,0.08706362677492889,0.06933772741870721,0.18215613699917024,0.15257272550132034,-0.029636706809621025,0.26173786091668666,0.22161419268192534,-0.10102272802215481}},
  {{0.17015242976376138,0.14020301594980333,-0.029918365995867651,-0.077982412090055755,0.027745599368183931,0.057742254660515378,0.10797975356916255,0.17023720658473529,0.14027248924110505,-0.029995308406270984,0.27108666295029832,0.22894647433480406,-0.12012328663812512}},
  {{0.16870035695136473,0.13872480276137461,-0.029943445603094185,-0.069651529498460429,0.043752379380831923,0.064710152090381598,0.090609998075909928,0.16879114556783723,0.13879637815336152,-0.030026470982994196,0.26051809356202787,0.21775064626448612,-0.11241967078700858}},
  {{0.20045048811278313,0.17218377843099752,-0.028236535476008559,-0.076133573018513936,0.072185525694295663,0.090552611080479545,0.094501393902829467,0.20052435805443386,0.17225203979590195,-0.028302049129129349,0.29436463801224294,0.25944339481737294,-0.11105555088574758}},
  {{0.1623553899895924,0.13233974636501272,-0.029937445814963964,-0.06685793970823567,0.041429603243388222,0.061400573140846224,0.086829716513322955,0.16262004246500042,0.13250981517341806,-0.030188027696999471,0.25206079260609932,0.20805474475312033,-0.11086478678255984}},
  {{0.14685823619760974,0.11709380767579712,-0.029732512378978348,-0.053626129609899507,0.049319321142139896,0.060031510156357507,0.064338953926590156,0.14695428038188302,0.11716434336614227,-0.029821562722419689,0.22287610232790522,0.17726762597612947,-0.099235241585711245}},
  {{0.1636116329454225,0.13366804539870339,-0.029674429205065144,-0.046007243199112861,0.085290629786544128,0.084424545566636075,0.045142171146011642,0.16457361385074942,0.13424826709906995,-0.030594223630229359,0.22808280604055609,0.18564649822804954,-0.088444559169093898}},
  {{0.1568945652581048,0.12689367671492613,-0.029966737597950939,-0.060046800655131259,0.048623196833330634,0.06300299305624904,0.074427259838546631,0.15699571930637796,0.12696928318786588,-0.030060256138543368,0.23931766245824612,0.19460235439335222,-0.10476277291622957}},
  {{0.20183520100885011,0.17369738791373451,-0.028106060734962322,-0.097312515169218641,0.029814046010648208,0.070721605015369823,0.13822081334395531,0.20191466958782511,0.17376910303863896,-0.028176709328219699,0.31735216757440798,0.28596148931510529,-0.12870393288415258}},
  {{0.19043363824246573,0.16137039239742657,-0.029033707297248634,-0.076430139733494204,0.058373358232678321,0.079769912215539973,0.097827416159603192,0.19050907695871011,0.16143705846089765,-0.029101106501811861,0.28624495325556326,0.24875198088935066,-0.11392383360326964}},
  {{0.18500593531218812,0.15561480215924228,-0.029350190108591738,-0.066120826191921195,0.072133087438338989,0.084738094241114725,0.078726565688440137,0.18512248483931026,0.155705982201372,-0.029457078552932517,0.27026963679462301,0.23087493234827697,-0.10551626602011688}},
  {{0.16956668710147063,0.13960586957043411,-0.029930547059670708,-0.075617655145417309,0.032113780059255366,0.059536805877707363,0.10304136399132971,0.16964875722574227,0.13967367078197193,-0.030004916573343168,0.26797459619078401,0.22558093013736669,-0.11801200389347409}},
  {{0.14421237327586828,0.11455615051827474,-0.029607877330376974,-0.065572915682118676,0.020265994611440623,0.045422880373935118,0.090730463929688435,0.14437530802081444,0.11466097160022069,-0.029762316296116226,0.23540114632076956,0.18840866923274657,-0.11256605797312819}},
  {{0.17223796269238509,0.14233484586123937,-0.029872024750293488,-0.078277508057023118,0.029952943337410703,0.059503803133802345,0.10782905794546384,0.1723222497939273,0.14240449190143883,-0.029948390444799453,0.27313051193487015,0.23146908181451437,-0.11993962826305093}},
  {{0.16774025279948451,0.13775931487900819,-0.029920852413691464,-0.06431086068583812,0.053714112309183541,0.069242376468065386,0.079839896721229514,0.16793865207462763,0.13789040074432765,-0.030107958623773405,0.25358357299081813,0.21061175153140108,-0.10728344919216397}},
  {{0.20583338481455055,0.17809362175001511,-0.027702644836755341,-0.10526038313182762,0.018007945253816972,0.067128622479918174,0.15438183462566157,0.20593346695667933,0.17817631407295512,-0.027793597902111632,0.32841305023144057,0.29992176864707787,-0.13375243986842339}},
  {{0.15804080806317494,0.12804542040661254,-0.02990809657967361,-0.069030513685340217,0.031089816259516755,0.055046833205901743,0.092988347255033452,0.15833563944147594,0.12823537417786707,-0.030187144844088718,0.25101239800371455,0.20619875405885651,-0.11384496482717514}},
  {{0.15788615492761821,0.12788507238039851,-0.029940566408256365,-0.050565151952304634,0.069176924965476644,0.073775090320828379,0.05516401563527195,0.15808663912930684,0.12801657599860297,-0.03013031399094197,0.22854998681728139,0.18475971684087891,-0.094356123335947478}},
  {{0.20742132530610813,0.17985395547826394,-0.027518843848377827,-0.07969395060408381,0.074311858153750271,0.09436912040600845,0.099752012790041658,0.2075473816453399,0.1799628465243866,-0.027632587380597633,0.30405136407388866,0.27147624846562879,-0.11226986353640005}},
  {{0.17119166634615501,0.14126719761108783,-0.02988221666396083,-0.062825678307678365,0.061137772925006294,0.07415897338967524,0.075847610500858961,0.1713226735912767,0.1413602084261695,-0.030004353382938002,0.25474155074552557,0.21244715055436808,-0.10512080840634673}},
  {{0.18015756467124722,0.15053247790828234,-0.029576504501621068,-0.071572681109313349,0.054833884353188853,0.074219831248111046,0.09095938440573563,0.18029256042566752,0.15064106160307841,-0.029699665327153107,0.27231505679052953,0.23204336973066847,-0.11184510973354712}},
  {{0.1905106060527158,0.1614776044832969,-0.028924358026782331,-0.092116960856996707,0.025187657312913916,0.064223805735944994,0.13115418318013802,0.19088644506783797,0.16171219135056444,-0.029282301756829374,0.30294533032359827,0.26737430837856896,-0.12768905134078834}},
  {{0.15625658030274978,0.126345623382879,-0.029636676435937443,-0.064668730960333071,0.038517380853600854,0.058013169046776641,0.084165731405476979,0.15726020799389898,0.12693531738330252,-0.030598767500929849,0.24469309174112136,0.19963050397516294,-0.10973250743149528}},
  {{0.20585019581597111,0.17811070498362133,-0.02770754597681974,-0.096568380514544652,0.037185776282267151,0.075687907794687814,0.13507125710697571,0.20592966095267276,0.17818291081310733,-0.027778091601551994,0.31991459499249497,0.28960607299152535,-0.12687764792996478}},
  {{0.15931435831938759,0.12929285548450814,-0.029983706517626024,-0.074678239397516763,0.020260663718174931,0.050526257036161148,0.10494451564116573,0.15942327408073229,0.12937679882444339,-0.030083833473997901,0.25848248277477925,0.2139635151203032,-0.11919788505606507}},
  {{0.15122569368459871,0.12136069402952541,-0.029747582642945719,-0.055494149688105968,0.051076211945191553,0.062367295236639572,0.066786021777260451,0.15165664630481621,0.12161085174281361,-0.030162919930388415,0.22908103457130979,0.18383523420971812,-0.10074074402816677}},
  {{0.18059783849221228,0.15099047033919485,-0.029559835984665227,-0.060155639983862884,0.07831754458666644,0.086397863406049283,0.06823668979690109,0.18073792996305485,0.15109585561327873,-0.029689281535772008,0.25966692133558816,0.21925914130206167,-0.10056415729387148}},
  {{0.16091614300827659,0.13089179566181541,-0.029974630604046867,-0.070265920637168119,0.03215575540831641,0.056517146682663236,0.094628038840789144,0.16107124143175716,0.13100118710634989,-0.030119357994326183,0.25477020022655439,0.21049189866657442,-0.11454494384049269}},
}; }
} // namespace fourarm

// Command-line layer and embedded regression references are excluded when
// this file is included in another C++ program with FOURARM_NO_MAIN defined.
#ifndef FOURARM_NO_MAIN
#include <iostream>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <cstdlib>

namespace fourarm_cli {
using namespace fourarm;
struct Reference { std::array<double,4> output; int dof; };
static const Reference reference[] = {
  {{{0.98414034158948671,1.1608105293172883,1.1607124775577555,0.98404664869448633}},3},
  {{{0.98426070490840156,1.1612318149536331,1.1608270919145764,0.98359004034312858}},3},
  {{{0.98460597275161998,1.1609127297782778,1.1603496683086538,0.9841562363123505}},3},
  {{{0.98426226270194483,1.1604449799283254,1.1608197298244793,0.98457796288915966}},3},
  {{{1.2224807111114258,1.3708464267667693,1.3707280238827639,1.2223665797490451}},3},
  {{{1.076785497672281,1.3028356255904516,1.4763932478641117,1.3027041276217668}},2},
  {{{0.92428014169579065,1.323863180986611,1.5585146571400161,1.3239134234026912}},2},
  {{{0.81891479320096705,1.3452817257795688,1.6004725909349526,1.345371605809204}},2},
  {{{1.302119007839927,1.4766513507029277,1.3034768451744843,1.0765273973296938}},2},
  {{{1.323432010412309,1.5587012480241649,1.3244268575531835,0.92409736352122496}},2},
  {{{1.3450785424618246,1.6008013278980158,1.3459540089924396,0.81824321550037549}},2},
  {{{1.3505438780385794,1.3066502953819021,1.2497257254670058,1.3072630596947012}},2},
  {{{1.4536854855787118,1.3316376870776825,1.1248571024879372,1.3320369446351696}},2},
  {{{1.5299765861730144,1.366374559233102,1.0072089591408924,1.3666861003871944}},2},
  {{{1.5314077753419844,1.3672837652122083,1.0046868661284163,1.3675937801101232}},2},
  {{{1.3069420376041438,1.249701509269985,1.3069747834785672,1.3505630059764118}},2},
  {{{1.3316597136521175,1.124899057443618,1.3319928166488624,1.4536356970677402}},2},
  {{{1.3663083558969753,1.0072683597973302,1.3667064856140041,1.5299061514613619}},2},
  {{{1.3672163418708541,1.0047483138918354,1.3676150818120558,1.53133603796504}},2},
  {{{1.4241123114726144,1.5517100350738513,1.5515737250775967,1.4239794206130028}},3},
  {{{1.2842515050485226,1.4914442552806781,1.6602888700059526,1.4913641631408092}},2},
  {{{1.1375497199952622,1.5053091407143464,1.7508141717139742,1.5053679769165746}},2},
  {{{0.99194134565211933,1.5272038718594725,1.8205573755529705,1.5273026162702021}},2},
  {{{0.85368208407552626,1.5536652125273143,1.870163505010128,1.5537747907237434}},2},
  {{{0.72652427465759983,1.5812444909407455,1.9026392880850387,1.5813508615919325}},2},
  {{{0.65467062407292276,1.5974573998195691,1.9158260776377916,1.5975567977814613}},2},
  {{{1.4908480037520224,1.6605435018315406,1.4920033738747447,1.2839961414699868}},2},
  {{{1.5049384598220312,1.7510098595110624,1.5058057354714169,1.1373556866945194}},2},
  {{{1.5269286292921216,1.820731592158509,1.5276682001873298,0.99177262107682718}},2},
  {{{1.5534532423973733,1.8703252487401691,1.5540988700713008,0.85353176743077086}},2},
  {{{1.5810819862339742,1.9027924585898688,1.5816453133418307,0.72639105346746013}},2},
  {{{1.5974400335914238,1.9160579993742823,1.5979505910668288,0.65422125048173929}},2},
  {{{1.5501428039947696,1.4955473386775202,1.4308549110453692,1.4960259636525715}},2},
  {{{1.6567805543077465,1.5135677209873206,1.3056420895618619,1.5138838330084876}},2},
  {{{1.7420823289556875,1.5388996918635094,1.184048958801156,1.5391492659911858}},2},
  {{{1.8070912609119372,1.5681354809926393,1.0724523149994518,1.5683416753547235}},2},
  {{{1.8548828413956493,1.5979706387604018,0.97482924478955268,1.598143193322437}},2},
  {{{1.8893608703208695,1.6257594251176997,0.89276992278562306,1.6259040843945942}},2},
  {{{1.8989097125425953,1.6345912473679978,0.86795332435785599,1.6347273093418633}},2},
  {{{1.4957277015049064,1.4308711176915401,1.4958408408443087,1.5501226273381858}},2},
  {{{1.5135356812410476,1.3057123627128975,1.5138882535939535,1.6567042570093902}},2},
  {{{1.5387976294358863,1.1841323839158111,1.5392024248105574,1.7419901950285235}},2},
  {{{1.568001983637388,1.0725378419091087,1.5684067882853681,1.8069934856472167}},2},
  {{{1.5978226344798763,0.97491217157277532,1.598205272262293,1.8547832444760588}},2},
  {{{1.6256058979305521,0.89284801347320075,1.6259560682345742,1.8892609278146981}},2},
  {{{1.6344369004084094,0.868032905396948,1.6347747891656503,1.8988085264405368}},2},
  {{{1.5880291883421229,1.6979556621844565,1.6978025401231438,1.5878793492441587}},3},
  {{{1.456930019545454,1.6444382595996534,1.8041175481603673,1.6443968955108752}},2},
  {{{1.3195605475531447,1.6527524395608759,1.8966239454044158,1.6528145322745411}},2},
  {{{1.1814778710869402,1.6666468702306512,1.97304206168464,1.6667403216669343}},2},
  {{{1.0475422120740554,1.6840676091296118,2.0330963676112859,1.6841711664287728}},2},
  {{{0.92132846214856978,1.7027812297859406,2.078174888067573,1.7028845097467864}},2},
  {{{0.80485076877600148,1.7207411106732473,2.1106977569674856,1.7208378737078123}},2},
  {{{0.6986824157446283,1.7363159228778091,2.1334688092250702,1.7364021299553458}},2},
  {{{0.60231558841077082,1.7483615203930662,2.1491852244398277,1.7484345800414975}},2},
  {{{0.52417098170684118,1.7555403608213505,2.1590812235406882,1.7556005366595433}},2},
  {{{1.6439478238079668,1.8043710643468098,1.6449214547354711,1.4566749988921976}},2},
  {{{1.6524385488361697,1.8968280533041286,1.6531845176522948,1.3193559246785622}},2},
  {{{1.6664102121635997,1.9732282548295166,1.6670545248412407,1.1812933401424925}},2},
  {{{1.6838841228706736,2.0332720557819401,1.6844526147051531,1.0473720892251412}},2},
  {{{1.7026409744239055,2.0783431146300111,1.7031417165867548,0.92117187391274824}},2},
  {{{1.7206382221080494,2.1108604864988521,1.7210750410541784,0.80470817897155511}},2},
  {{{1.7362460043152301,2.1336278063224565,1.7366219329044406,0.69855453639946741}},2},
  {{{1.7483208901547258,2.1493423099313964,1.7486390752473422,0.6022029307041622}},2},
  {{{1.7558260590487542,2.1595122230020345,1.7560469440217386,0.52387882354601267}},2},
  {{{1.7080652876717073,1.6486647964822447,1.5820106225064956,1.6490358475061697}},2},
  {{{1.8131843846467359,1.661221333499449,1.4619184654317254,1.6614700734469299}},2},
  {{{1.9016242635834109,1.6787561106855258,1.3432298691544511,1.6789547523233452}},2},
  {{{1.9734986444072709,1.6991859772276232,1.2308547961198759,1.6993517024041231}},2},
  {{{2.0303753606696664,1.7203246861893065,1.1284230788259895,1.7204645399364351}},2},
  {{{2.0746527645833552,1.7402336699705787,1.0381004430534646,1.740351717880847}},2},
  {{{2.1089757059576275,1.7574021522015413,0.96072071132365755,1.7575013482082085}},2},
  {{{2.1358207027321203,1.7707866089607804,0.89607467242946259,1.770869382158917}},2},
  {{{2.1572711187259515,1.7797601629963737,0.84322639497293195,1.7798286155570191}},2},
  {{{2.1679279333834804,1.7829490898800135,0.8182857583300216,1.7829842886897274}},2},
  {{{1.6487682106599924,1.582061941091863,1.6489233090862025,1.7080115561366527}},2},
  {{{1.6611581391641972,1.4620145557713369,1.6615035453896334,1.8130848989853925}},2},
  {{{1.6786371908048978,1.3433360214513923,1.6790247380935219,1.9015130050613567}},2},
  {{{1.6990418299045662,1.230961458274358,1.6994292817408709,1.9733842128666597}},2},
  {{{1.7201691150721226,1.1285260414978417,1.720537608884805,2.0302609674256429}},2},
  {{{1.7400743190741337,1.038197578398403,1.7404143433535453,2.0745396289569111}},2},
  {{{1.7572435942226516,0.96081102656694073,1.7575505825469113,2.1088641019799814}},2},
  {{{1.7706316069461914,0.89615790874306356,1.7709039337466788,2.1357104149009971}},2},
  {{{1.7796103202538187,0.84330279188914681,1.7798481640409258,2.1571616860494385}},2},
  {{{1.7827726444040501,0.81842677782047013,1.7829424047007516,2.1675494368526333}},2},
  {{{1.7169900499290125,1.8102171852558226,1.8100489452519857,1.7168247944412509}},3},
  {{{1.5963862857082753,1.7635000323037866,1.9107348778281401,1.7634771207949878}},2},
  {{{1.4702958236869463,1.7676289611935734,2.0010281316516325,1.7676861277170157}},2},
  {{{1.3425370706710555,1.7752415587162844,2.0790437773204866,1.7753241373009701}},2},
  {{{1.2166959456708417,1.7851453002485451,2.1441471385954349,1.785237166097515}},2},
  {{{1.0957362045230401,1.7959578161159475,2.1968079357686383,1.7960510586929324}},2},
  {{{0.98174179616016322,1.8063046452106184,2.2383079350201793,1.806394440337308}},2},
  {{{0.87586524987960623,1.814976057931206,2.2703846646888701,1.8150592011752076}},2},
  {{{0.77843591744402729,1.8210138550735298,2.2949088545183449,1.8210881946680157}},2},
  {{{0.68916183419736787,1.8237330783502541,2.3136487144721323,1.8237972442412471}},2},
  {{{0.60736814409698392,1.8226978015969151,2.328131804055543,1.8227510612070268}},2},
  {{{0.55217277378137197,1.8194554856284189,2.3366950731013554,1.8195007115110411}},2},
  {{{1.7630914424769342,1.9109873946943778,1.7639134149705513,1.5961315246748067}},2},
  {{{1.7673618408711087,2.0012394782228937,1.7680008513485428,1.4700819072193392}},2},
  {{{1.7750377755688544,2.0792400819603447,1.7755950687197271,1.3423388730951857}},2},
  {{{1.7849861623729955,2.1443344252033909,1.785482227298699,1.2165089074249829}},2},
  {{{1.7958358595285386,2.1969885665317435,1.7962766093121396,1.0955598219250173}},2},
  {{{1.806215619790043,2.2384833578252938,1.8066033899945186,0.98157674088975588}},2},
  {{{1.8149167834276723,2.2705561606535465,1.8152532644244681,0.87571246574167327}},2},
  {{{1.8209815645232255,2.2950777647309568,1.8212686536024332,0.7782962414270842}},2},
  {{{1.823725242876826,2.3138164902067353,1.8239652111837117,0.68903581518098245}},2},
  {{{1.8227121231950916,2.3282999948048277,1.8229075490369933,0.60725595141413746}},2},
  {{{1.819484481228679,2.3368645726630297,1.8196494322463497,0.55207044945076333}},2},
  {{{1.8287514182168592,1.7678129990600073,1.7019448204686776,1.7681085945270139}},2},
  {{{1.9290736022931911,1.7762659712582367,1.5900697047940249,1.7764655933887101}},2},
  {{{2.016480207340503,1.7877179462854493,1.4783786369859819,1.7878785067749701}},2},
  {{{2.0906850739463927,1.800914145110585,1.3704983887629056,1.8010490527469476}},2},
  {{{2.1523805802343157,1.8144620944265597,1.2693951073500056,1.814576735963104}},2},
  {{{2.2029282279139766,1.8270357011061125,1.1771839339449135,1.8271331055923417}},2},
  {{{2.2440245457170884,1.8375054135125362,1.0951145968159004,1.8375877540899559}},2},
  {{{2.2774205906238674,1.844999341509459,1.0236747160530859,1.845068417333851}},2},
  {{{2.304728746443804,1.8489092149524007,0.96274735574826187,1.8489666130883622}},2},
  {{{2.327316162175384,1.8488612458968576,0.91177564447404724,1.8489083933018846}},2},
  {{{2.3413934891349082,1.8462361720220848,0.88051143539247023,1.8462767082316929}},2},
  {{{1.7678722624559953,1.702028059674183,1.7680379262614907,1.8286673780944886}},2},
  {{{1.7761907189142976,1.5901896638894859,1.7765108436283013,1.9289530024960642}},2},
  {{{1.7875968800556985,1.4785061362487004,1.7879521839394519,2.0163514627535961}},2},
  {{{1.8007718611800199,1.3706252144217919,1.8011279445582702,2.0905554049383008}},2},
  {{{1.8143099826976496,1.2695174987550539,1.8146509533821542,2.1522526836708979}},2},
  {{{1.8268802974414657,1.177299874427675,1.8271976435818422,2.2028031097002421}},2},
  {{{1.8373508068389319,1.0952230382471673,1.837640007095823,2.2439023927761599}},2},
  {{{1.8448481367146221,1.0237752606935417,1.8451071587642192,2.2773011514295587}},2},
  {{{1.8487630260263126,0.96284007518876469,1.8489914674129031,2.3046115384231234}},2},
  {{{1.8487209978644688,0.91186094805632611,1.848919520284219,2.3272005979732446}},2},
  {{{1.8461004577386353,0.88059176500533876,1.8462781685985741,2.3412787579875189}},2},
  {{{1.8154983911948566,1.8919294041694792,1.891747721618414,1.8153192745096176}},3},
  {{{1.7062047972910117,1.8524950993141605,1.98500037270893,1.852470184496458}},2},
  {{{1.5922254262863493,1.8534860164590974,2.070464039301366,1.8535301375352393}},2},
  {{{1.4761881004668616,1.8562704250317019,2.1466613016087543,1.8563373504461629}},2},
  {{{1.360663525475706,1.8601703335023168,2.2128742854316985,1.8602465968547095}},2},
  {{{1.2479414689103867,1.8643616991167211,2.2690932163318567,1.8644407810338648}},2},
  {{{1.1398435750544573,1.86797290860562,2.3158889481406972,1.8680508411179033}},2},
  {{{1.0376359678182021,1.8701782742610251,2.3542300873929816,1.8702523898848549}},2},
  {{{0.94203362043656158,1.8702644010594898,2.3852927197381755,1.8703328577898224}},2},
  {{{0.85327286381882939,1.8676648270812506,2.4102972798963429,1.8677263828114472}},2},
  {{{0.77122425272601769,1.8619669178470581,2.4303896744168685,1.8620208026976974}},2},
  {{{0.71562315666642773,1.8557273324245469,2.4424815107041669,1.8557754023179955}},2},
  {{{1.8521436218402947,1.9852508308857477,1.8528444288559209,1.7059514761181018}},2},
  {{{1.8532542251453257,2.0706811460299646,1.8538026249643924,1.592003979010423}},2},
  {{{1.8560925645879955,2.1468660033855183,1.8565735777813603,1.4759784276085366}},2},
  {{{1.8600307338985647,2.2130712814967786,1.8604616334700914,1.3604621799652619}},2},
  {{{1.8642542543332239,2.2692842524694248,1.864639849073181,1.2477483095614921}},2},
  {{{1.8678942823602851,2.3160750408413264,1.8682361754912542,1.1396594410551397}},2},
  {{{1.870126037354005,2.3544121352460814,1.8704251751161316,1.0374619478879001}},2},
  {{{1.870236426551197,2.3854716944414966,1.8704939061914281,0.94187074084423672}},2},
  {{{1.8676591036781027,2.4104742708939644,1.8678763853984763,0.85312193393776314}},2},
  {{{1.8619815183334778,2.430565876885606,1.8621604110490382,0.77108578575472275}},2},
  {{{1.8557554637378053,2.4426579333808034,1.8559078525731516,0.7154938585562397}},2},
  {{{1.9178208292472934,1.8568962042799266,1.7928169098515994,1.8571467945867581}},2},
  {{{2.0113576079186783,1.8623189000339209,1.6907306184330779,1.8624865391168304}},2},
  {{{2.0949583135022052,1.8691454426392509,1.5882442213392991,1.8692800617262313}},2},
  {{{2.1682051781317346,1.8766298443144092,1.4879779413858576,1.8767431879141601}},2},
  {{{2.2313156034960411,1.8839089684404868,1.3922207665236452,1.8840056915722827}},2},
  {{{2.2849929449193636,1.8901179057136213,1.3027853043621063,1.8902005457715758}},2},
  {{{2.3302454683791773,1.8944716603412279,1.2209534094535748,1.8945419777250745}},2},
  {{{2.3682147522934778,1.8963155191887324,1.1474944216012162,1.8963749432371724}},2},
  {{{2.4000382353774961,1.8951463261039005,1.0827295270434834,1.8951961133101234}},2},
  {{{2.426754779981795,1.8906112117136302,1.0266169809940671,1.8906524996846463}},2},
  {{{2.4434738711506681,1.8850782719671493,0.99110390566157691,1.8851140561333488}},2},
  {{{1.8569390744172742,1.792929933278536,1.8570914691666172,1.9177084843139931}},2},
  {{{1.862246529690587,1.6908727432430719,1.8625296945703893,2.0112173668914104}},2},
  {{{1.8690331294215881,1.5883915878027801,1.8693474418692537,2.0948132765546355}},2},
  {{{1.87649844073283,1.4881236463712808,1.8768151410389193,2.1680612617834383}},2},
  {{{1.8837682230694666,1.3923615127630298,1.8840737840489332,2.2311750269016217}},2},
  {{{1.889973538687862,1.3029192188423069,1.8902604170304549,2.2848565213122982}},2},
  {{{1.8943273739816888,1.2210794270483381,1.8945912663596634,2.3301133116094053}},2},
  {{{1.8961737809221471,1.1476120388581696,1.8964124544485965,2.3680865875428632}},2},
  {{{1.8950087585725381,1.0828386657025604,1.8952213954245296,2.3999135720404041}},2},
  {{{1.8904788296595341,1.026717888720085,1.8906655896485198,2.4266330209937741}},2},
  {{{1.8849499864508219,0.99119914761230532,1.8851185119195835,2.4433538335020231}},2},
  {{{1.8882437824259228,1.947239225491318,1.9470457891706563,1.8880524067055047}},3},
  {{{1.7904325614989334,1.9156874016139938,2.0318870193516179,1.915642400117284}},2},
  {{{1.6887189832838885,1.9143133973373554,2.1109487784906897,1.9143373689153074}},2},
  {{{1.5849017793086158,1.9134027627558932,2.1830957621584304,1.9134501525468273}},2},
  {{{1.4807893977183231,1.9125800971507405,2.2476500611046801,1.9126380078901297}},2},
  {{{1.3780771309325457,1.9113742004734562,2.3043762199101061,1.9114365941244704}},2},
  {{{1.278225386887206,1.9092615297276103,2.3534299334905628,1.9093248171420318}},2},
  {{{1.1823836448024325,1.9057168976214136,2.3952695054752255,1.9057786824656535}},2},
  {{{1.0913622523755195,1.9002556876749144,2.430551948236181,1.9003142956533394}},2},
  {{{1.0056459957063193,1.8924626286141717,2.4600324253465531,1.8925168904354066}},2},
  {{{0.92543848676864837,1.882006464128406,2.4844797330943384,1.8820555955935052}},2},
  {{{0.87061953569824302,1.8725985348868841,2.4994976704473277,1.872643634570843}},2},
  {{{1.9153708600158144,2.0321337435561313,1.9159777499090769,1.790182513046864}},2},
  {{{1.91410617889804,2.1111699905362906,1.9145794486648635,1.6884920217956194}},2},
  {{{1.9132440579390995,2.1833071952897947,1.9136595736658986,1.584682877858349}},2},
  {{{1.9124553444221795,2.2478550902353298,1.9128288511961133,1.4805762475630257}},2},
  {{{1.9112777867612254,2.3045759953122951,1.9116137506533912,1.3778699653318556}},2},
  {{{1.9091905022425415,2.3536250797264393,1.9094903215217942,1.2780252029339783}},2},
  {{{1.9056692071572265,2.3954605912918687,1.905933520948992,1.1821916394106089}},2},
  {{{1.9002295882935047,2.4307396352884134,1.9004590583793153,1.0911795758375953}},2},
  {{{1.8924564672776507,2.460217503142526,1.8926520292403539,1.0054736245424036}},2},
  {{{1.8820186216230479,2.4846631073786574,1.8821815224628082,0.92527715496292895}},2},
  {{{1.8726229500542788,2.4996804260563255,1.8727631279536003,0.87046652302249183}},2},
  {{{1.9805961239868541,1.9201805309926399,1.85792974730925,1.9204124605402362}},2},
  {{{2.0662222857249528,1.9233707183589046,1.7662928622776177,1.9235211680733302}},2},
  {{{2.1442508936286275,1.9267047588740889,1.6740533536992552,1.9268239794909485}},2},
  {{{2.2142578514494065,1.9297476630200243,1.5830795884348299,1.9298475633692496}},2},
  {{{2.2762205037686529,1.9319775595315805,1.4950789080159546,1.9320628373527724}},2},
  {{{2.3304472882931888,1.9328520940431515,1.4114999719011811,1.9329252334638793}},2},
  {{{2.3774832274549302,1.9318560022050846,1.3334797310555764,1.9319186436130082}},2},
  {{{2.4180115382039333,1.9285349707535264,1.2618306880151859,1.9285883846118939}},2},
  {{{2.4527658397649383,1.9225155471140338,1.1970588419271231,1.9225608151027596}},2},
  {{{2.4824610073227196,1.9135126766934285,1.1394008564924964,1.9135507622567665}},2},
  {{{2.5012354502614693,1.9049854629306733,1.1019867910396959,1.9050188939780377}},2},
  {{{1.9202293726802928,1.8580709769144119,1.9203508954418738,1.9804568390034871}},2},
  {{{1.9233126436448653,1.7664555852529005,1.9235514870041339,2.0660635871368953}},2},
  {{{1.9266091715270695,1.6742190512656645,1.9268776608925653,2.1440905704094342}},2},
  {{{1.9296335643038427,1.5832426992253084,1.929906632509679,2.2141005178981708}},2},
  {{{1.9318537739615982,1.4952366366902075,1.9321196056031231,2.2760679031109512}},2},
  {{{1.9327238253395014,1.4116506329371228,1.932975687631963,2.3303000436430534}},2},
  {{{1.9317266810760674,1.3336222877254613,1.9319605468775891,2.3773413841607804}},2},
  {{{1.9284069574283635,1.2619645729902844,1.9286205317480178,2.4178748058592547}},2},
  {{{1.9223904680899628,1.1971838598458986,1.9225826648616253,2.4526337307382553}},2},
  {{{1.9133916218994849,1.1395171124280112,1.913562220942147,2.4823329280878066}},2},
  {{{1.9048677497776001,1.1020968980740458,1.9050229356506958,2.5011099012763576}},2},
  {{{1.9393018409818441,1.9799539745650394,1.9797504163335777,1.939099791026174}},3},
  {{{1.852812853435692,1.9569428995591212,2.0557248979892484,1.9568626184874283}},2},
  {{{1.7631481542620597,1.9537692460611533,2.1274749733163318,1.9537671336706399}},2},
  {{{1.6715308039263024,1.9500194532970172,2.1941377607691219,1.9500441994494879}},2},
  {{{1.5792139352321874,1.9454924837073835,2.2551209078404835,1.9455300499780555}},2},
  {{{1.4874153693494416,1.9399337999716542,2.3101014339551003,1.9399778891550417}},2},
  {{{1.3972438231198474,1.9330487028554815,2.3590077288207518,1.9330957127285522}},2},
  {{{1.3096448593369401,1.9245273130714893,2.4019793234045514,1.9245748949771908}},2},
  {{{1.225369933149929,1.9140683783305308,2.4393138155210519,1.9141148991307069}},2},
  {{{1.1449682940990029,1.9013983094201909,2.4714100014713924,1.9014426091011729}},2},
  {{{1.0687984532774046,1.8862840502685492,2.4987146250182408,1.8863253136564413}},2},
  {{{1.0162286997267069,1.8736632067272769,2.5158043147780211,1.8737019129986281}},2},
  {{{1.9566425549844282,2.0559658969793775,1.9571785015403715,1.8525682261559699}},2},
  {{{1.9535772560109201,2.1276985377418303,1.9539889167651168,1.7629177987334939}},2},
  {{{1.9498738890417187,2.1943542667001403,1.9502336520519874,1.6713049214881228}},2},
  {{{1.9453783622175205,2.2553323768312699,1.9457017638451124,1.578991402883664}},2},
  {{{1.9398453370174427,2.3103084226730073,1.9401370511636489,1.4871968152075845}},2},
  {{{1.9329829349487126,2.3592104890455952,1.9332445134010379,1.3970304041868407}},2},
  {{{1.9244822927945193,2.4021781241188829,1.9247143686666162,1.3094378644486762}},2},
  {{{1.9140425333911657,2.4395090440337128,1.914245601884522,1.2251706020887969}},2},
  {{{1.9013901956897297,2.4716021844302594,1.901564900566828,1.1447777187720114}},2},
  {{{1.8862922616138831,2.4989044149976043,1.8864394776726467,1.0686175204649557}},2},
  {{{1.8736823687081399,2.5159928319719915,1.873810344842038,1.0160551973257592}},2},
  {{{2.0215560235010663,1.9615214446458378,1.9006294424623082,1.9617566361411476}},2},
  {{{2.0986910487094064,1.9630558382523231,1.8195879058052771,1.9632014156130713}},2},
  {{{2.1700590921225964,1.9637432514458386,1.7379604404195053,1.9638559002290876}},2},
  {{{2.2352807255247664,1.9633388929972804,1.6570678244037833,1.9634322091787537}},2},
  {{{2.2942235215537248,1.961535980221792,1.5781552251777298,1.9616153347505834}},2},
  {{{2.3469694921927715,1.9580072312093706,1.5023311964452202,1.9580754012462787}},2},
  {{{2.3937671572194459,1.9524315155771597,1.4305277759976287,1.9524902487418625}},2},
  {{{2.4349777454819144,1.9445142457716769,1.3634813875808431,1.944564818209318}},2},
  {{{2.4710230811027496,1.9340014911028587,1.3017316557087588,1.9340449341462393}},2},
  {{{2.5023403468882037,1.9206880058183031,1.2456336018333405,1.9207252041129865}},2},
  {{{2.5223674905575852,1.9091697065594584,1.2085351414596417,1.9092028724945418}},2},
  {{{1.9615939538017249,1.9007976266925009,1.9616716678295754,2.0213908126158397}},2},
  {{{1.9630207585100685,1.8197697631183554,1.9632106520166559,2.0985149285502169}},2},
  {{{1.9636702616084476,1.7381429309285856,1.9638903974817321,2.1698844146175116}},2},
  {{{1.9632467201358137,1.6572467838247684,1.9634741034852969,2.2351107661183272}},2},
  {{{1.9614331456119196,1.5783284048047899,1.9616570698535984,2.2940595294123001}},2},
  {{{1.9578986998090446,1.5024971429238108,1.9581130368846795,2.346811890007507}},2},
  {{{1.9523205660194165,1.4306855261693194,1.9525215500401814,2.3936159173740967}},2},
  {{{1.9444031707321807,1.3636303533797762,1.9445885203338389,2.4348325630517156}},2},
  {{{1.9338919212324195,1.3018715622970443,1.9340603910239651,2.4708834776120088}},2},
  {{{1.9205810900776574,1.2457644404958743,1.9207321889892686,2.5022057425946662}},2},
  {{{1.9090652065302178,1.2086595242287654,1.909203742318931,2.5222361243099476}},2},
  {{{1.9719923050600359,1.9932605199183804,1.9930484150976571,1.9717811304905279}},3},
  {{{1.8965014335050936,1.9794643678846766,2.0600010356015073,1.979336256205011}},2},
  {{{1.8184893458973019,1.9749068028477195,2.1239354866127522,1.9748737090938429}},2},
  {{{1.7387801895057646,1.9689591452784689,2.1841987796153015,1.9689587397575552}},2},
  {{{1.658230129001536,1.9615169955970422,2.2402920140081122,1.9615327123028843}},2},
  {{{1.5776925214054456,1.9524545006526757,2.2918746944493158,1.9524791866584026}},2},
  {{{1.4979759192127544,1.9416206468827579,2.3387600864888176,1.9416503697853029}},2},
  {{{1.4198099191330256,1.9288498204494653,2.3808983852867036,1.928882095345414}},2},
  {{{1.3438213297203743,1.9139738176280296,2.4183514110347946,1.9140069448452846}},2},
  {{{1.2705217177847434,1.8968327335078734,2.4512628238373297,1.8968655034656594}},2},
  {{{1.2003058804056064,1.8772836270950544,2.4798276044278929,1.8773151688562677}},2},
  {{{1.1513921689712368,1.8615012916010851,2.4979788712584914,1.8615315439114957}},2},
  {{{1.9791647916401598,2.0602341612673554,1.9796486135623699,1.8962645139352037}},2},
  {{{1.9747222128143112,2.1241596013773321,1.9750835970597806,1.8182577331779277}},2},
  {{{1.9688216011716975,2.1844186956205593,1.9691339625129645,1.738549531273111}},2},
  {{{1.9614098736087997,2.2405083538594432,1.9616895695149765,1.6580005494601788}},2},
  {{{1.9523713316598499,2.2920874131254125,1.9526236477564916,1.5774650697956476}},2},
  {{{1.9415581618107636,2.3389690717620781,1.9417850478373102,1.4977519207404035}},2},
  {{{1.9288059677562572,2.3811036245890267,1.929008253271381,1.4195907484194608}},2},
  {{{1.9139470410604065,2.4185530402904565,1.9141252432170024,1.3436082967333327}},2},
  {{{1.896821675919194,2.4514611309402992,1.89697632181305,1.2703159986327064}},2},
  {{{1.8772870056346727,2.4800230115628339,1.8774187533506206,1.200108473023854}},2},
  {{{1.861514344368576,2.4981724966810184,1.8616300013555349,1.1512013162700829}},2},
  {{{2.0442420111408577,1.984108204411589,1.9238552810034029,1.9843646547777252}},2},
  {{{2.1126330605056514,1.9843979588856897,1.8532840427911337,1.9845487900671595}},2},
  {{{2.1766894615810308,1.9830583371612254,1.7822628808808543,1.9831717100033943}},2},
  {{{2.23609030734728,1.9799610317193241,1.7117201620285136,1.9800534805700769}},2},
  {{{2.290661278395925,1.9749318424118201,1.6425497636213018,1.9750099217289068}},2},
  {{{2.3403596175859174,1.9677811474758218,1.5755752118075759,1.9678482009711706}},2},
  {{{2.385250339238798,1.9583188444813957,1.5115233411436932,1.9583769028570932}},2},
  {{{2.425477880133359,1.9463658049953321,1.4510080642531262,1.9464162767185726}},2},
  {{{2.4612368143378363,1.9317625630150854,1.3945236790106532,1.9318065259092208}},2},
  {{{2.4927444788804993,1.9143752643506726,1.3424461869126758,1.9144136001906256}},2},
  {{{2.5130939396627761,1.8999359423221234,1.3075283967447506,1.8999706745567273}},2},
  {{{1.9842183748636433,1.9240493835361523,1.9842426782827387,2.0440516764365695}},2},
  {{{1.9843925861629033,1.8534836666164016,1.9845305629977634,2.1124404681270348}},2},
  {{{1.9830123653799712,1.7824606645328427,1.9831828886262797,2.1765013308732941}},2},
  {{{1.9798942008681184,1.7119134025450478,1.980075037688791,2.2359085188025292}},2},
  {{{1.974852890602308,1.6427368021079181,1.9750339239844439,2.2904865585880909}},2},
  {{{1.9676950456811246,1.5757548674214357,1.9678705424950262,2.3401921706677182}},2},
  {{{1.9582288342954197,1.5116947651160835,1.9583952361990458,2.3850900533280317}},2},
  {{{1.9462741570657347,1.4511706881516409,1.9464292263906982,2.4253244305773998}},2},
  {{{1.9316709195506927,1.3946771860894847,1.9318133227192729,2.4610897323275789}},2},
  {{{1.9142848212815278,1.3425904868542442,1.9144138814939298,2.4926032039472035}},2},
  {{{1.8998469126934558,1.3076660718672515,1.8999661711339888,2.5129565006515326}},2},
  {{{1.9888970512265904,1.9896737143962671,1.9894545675718138,1.9886782423664087}},3},
  {{{1.9240195189418818,1.9857676080074051,2.0473903765501049,1.9855812847936818}},2},
  {{{1.8571991789518205,1.9801365672565494,2.1032427518781134,1.9800684241146653}},2},
  {{{1.7889863435800966,1.9724737364179301,2.1565167303480837,1.9724461079704392}},2},
  {{{1.7199582226283223,1.9627239163603833,2.2067973523102169,1.9627165813417011}},2},
  {{{1.6506996071343463,1.9508337016258912,2.2537576651929832,1.950838169519407}},2},
  {{{1.5817808412284873,1.9367372009383506,2.2971585130540726,1.9367489528639166}},2},
  {{{1.5137383738650145,1.9203588922620038,2.3368422438081384,1.9203751567109251}},2},
  {{{1.4470594863576789,1.9016188767545261,2.3727215429133861,1.901637797316075}},2},
  {{{1.3821721579769193,1.8804383746320441,2.4047649792964481,1.8804586404090133}},2},
  {{{1.3194403775668848,1.8567447066045064,2.4329809400943923,1.8567653655929979}},2},
  {{{1.2753885018182651,1.8379181421220836,2.4510982241304067,1.8379386396341699}},2},
  {{{1.9854562153315793,2.0476134019322614,1.9859031014159085,1.9237926472250646}},2},
  {{{1.9799529265561433,2.1034655915649876,1.980273312028525,1.8569684223526586}},2},
  {{{1.9723399458783659,2.1567383867172887,1.972611843187366,1.788753052672013}},2},
  {{{1.9626207339770572,2.2070169921281471,1.9628621305533904,1.7197238402621189}},2},
  {{{1.9507535701511627,2.2539746266886622,1.9509706659431854,1.6504656349225546}},2},
  {{{1.9366763211205147,2.297372321939458,1.9368716335544907,1.5815487857126598}},2},
  {{{1.9203149546594862,2.3370526166146033,1.9204896453097873,1.5135096959019987}},2},
  {{{1.9015902227487413,2.3729283790032021,1.9017449596012006,1.4468355559273451}},2},
  {{{1.8804236390864797,2.4049683435959279,1.8805589586606137,1.3819542160886789}},2},
  {{{1.8567426547573269,2.4331810388187818,1.8568591179336307,1.3192295063708408}},2},
  {{{1.8379245472220007,2.4512961424935327,1.8380277409956443,1.2751833522684528}},2},
  {{{2.0513443404219078,1.990443263946724,1.93000603176706,1.9907357582010468}},2},
  {{{2.1109240882509708,1.9897785965366468,1.8696552470580254,1.9899430158500195}},2},
  {{{2.1672888154565499,1.986860996484944,1.809049642056755,1.9869811315582444}},2},
  {{{2.2201721066418196,1.981633421260514,1.7488406621654597,1.9817297744603481}},2},
  {{{2.2693894375214914,1.974000812154878,1.6896637042101559,1.9740815370175198}},2},
  {{{2.3148308503915116,1.9638574085292371,1.6321184498780312,1.9639266336308756}},2},
  {{{2.3564491788612525,1.9510957231208828,1.5767531457610939,1.9511558996004716}},2},
  {{{2.394245432052188,1.9356127783875259,1.5240534861717236,1.9356655446753954}},2},
  {{{2.4282529317958041,1.9173150237306829,1.4744361764843392,1.9173615788161993}},2},
  {{{2.4585215889157124,1.8961221101399268,1.4282467865959749,1.8961633921860122}},2},
  {{{2.4781982153685695,1.8788714023622799,1.3969976480287905,1.8789093488645687}},2},
  {{{1.9906022835777692,1.9302251759180939,1.9905658932970642,2.0511295385603407}},2},
  {{{1.9898082340117977,1.8698713618098581,1.9898922889716151,2.1107159116805829}},2},
  {{{1.9868454932220092,1.8092612796293603,1.9869657793693378,2.1670881147064813}},2},
  {{{1.98159457555219,1.7490466481673428,1.9817285742366155,2.2199793010721409}},2},
  {{{1.9739480090257953,1.6898630087800361,1.9740857603743289,2.2692046976521705}},2},
  {{{1.9637958352224429,1.6323101989883633,1.9639318077548436,2.3146541396889835}},2},
  {{{1.9510286899060441,1.5769366397375695,1.9511594629472695,2.3562802855966636}},2},
  {{{1.9355425815802101,1.5242282116548977,1.9356659622378423,2.3940840018680305}},2},
  {{{1.9172433306661836,1.4746018095320814,1.9173579383694008,2.4280985009670597}},2},
  {{{1.8960501576167703,1.428403187258813,1.8961551906281053,2.4583736166916292}},2},
  {{{1.8787998450502601,1.3971473559651955,1.8788976924918612,2.47805456682751}},2},
  {{{1.9919554924104992,1.9710937414616632,1.9708690207262354,1.991730507359774}},3},
  {{{1.9373027210928293,1.9777477227737983,2.0198604380836236,1.9774944956943756}},2},
  {{{1.8812152893411778,1.9712801453931206,2.0674915629158299,1.9711735105806509}},2},
  {{{1.8240560498990877,1.9622698829349305,2.1133798604542684,1.9622132614466292}},2},
  {{{1.7662106608672861,1.9506817429314853,2.157177299585828,1.9506503301618912}},2},
  {{{1.7080725269472072,1.9364989548991485,2.1985794982442566,1.9364825292849779}},2},
  {{{1.6500328688223298,1.9197012763373362,2.2373261599864351,1.919694523894443}},2},
  {{{1.592471076506927,1.9002638646780157,2.2731989292424442,1.9002636042051526}},2},
  {{{1.5357464926283961,1.8781590461287361,2.3060167592281196,1.8781631893829931}},2},
  {{{1.4801922417037365,1.853358788947683,2.3356293222305351,1.8533658791641712}},2},
  {{{1.4261114515949098,1.8258373081876496,2.3619091138581663,1.8258462887189664}},2},
  {{{1.3878994639580673,1.8041227620430103,2.3788474019895052,1.8041326131392339}},2},
  {{{1.9774142556043686,2.0200710859150348,1.9778363572969118,1.9370882621365488}},2},
  {{{1.9710921749574688,2.0677112856464586,1.9713790324664235,1.8809874700711882}},2},
  {{{1.9621363292839018,2.1136015755219,1.9623733968613293,1.8238222087632203}},2},
  {{{1.9505799530776016,2.1573986515343888,1.9507874895979664,1.7659736387840184}},2},
  {{{1.9364199611552884,2.1987991872328232,1.9366053128457354,1.7078343136708334}},2},
  {{{1.9196405742282658,2.2375433457184277,1.9198069472474042,1.6497951696772382}},2},
  {{{1.9002187697339346,2.2734130618038448,1.9003677492562112,1.5922354442863049}},2},
  {{{1.8781277077374183,2.3062275097257352,1.878260199758893,1.5355143537799456}},2},
  {{{1.8533397609108422,2.3358365417209557,1.8534563998534661,1.4799648909468928}},2},
  {{{1.8258293436083803,2.3621128002165492,1.8259306814467069,1.4258900379234758}},2},
  {{{1.8041221002428631,2.3790485838643041,1.8042126909740273,1.387683002246735}},2},
  {{{2.0448357117300535,1.9824089740229884,1.920941870293247,1.9827497778882923}},2},
  {{{2.0956301308627423,1.9809918319908366,1.8705240970056847,1.981176767959189}},2},
  {{{2.1440809719329312,1.9768183567946809,1.8200698880008199,1.9769503041810537}},2},
  {{{2.189964001580599,1.9698747831879371,1.7700395028246698,1.9699790690024388}},2},
  {{{2.2330953187302676,1.960110575100017,1.7208843233514703,1.9601972951337434}},2},
  {{{2.2733269781788934,1.9474670292256315,1.6730372027443983,1.9475412742148375}},2},
  {{{2.3105408065422393,1.9318836377825579,1.626904103317196,1.9319483884501851}},2},
  {{{2.3446406774878041,1.9133016238581804,1.5828576469352373,1.9133588247742566}},2},
  {{{2.3755438501906592,1.8916666694028135,1.5412327632475107,1.8917176984671911}},2},
  {{{2.4031719614350475,1.8669311927944676,1.5023244050148996,1.8669770904662264}},2},
  {{{2.4211442924095334,1.8469924713279136,1.4759058648858081,1.8470351712893789}},2},
  {{{1.9826259620320097,1.9211853104186001,1.9825231717591649,2.0445969849017716}},2},
  {{{1.9810608137339383,1.8707555137284637,1.9810894482652401,2.0954072070565664}},2},
  {{{1.9768361520907527,1.8202940079226098,1.9769058179383838,2.1438685683057419}},2},
  {{{1.9698661015325929,1.7702567489190451,1.9699531577898801,2.1897610042183251}},2},
  {{{1.9600858035348891,1.7210943301004651,1.9601800930508309,2.2329013064940377}},2},
  {{{1.947431749794222,1.6732394313561729,1.9475277735618532,2.2731416500674397}},2},
  {{{1.9318413239895598,1.6270980315878454,1.9319357261017478,2.310363833231087}},2},
  {{{1.9132546447674788,1.5830428462939594,1.9133452617987949,2.3444716619072539}},2},
  {{{1.8916167353450188,1.5414089329536029,1.8917021597913315,2.3753823252676791}},2},
  {{{1.8668795810851855,1.5024913851204162,1.8669589266690234,2.4030174021788766}},2},
  {{{1.8469402593666124,1.4760661516014808,1.8470148696942732,2.4209944398202152}},2},
  {{{1.9825580735470201,1.9388790216750589,1.9386501626492514,1.9823283411579469}},3},
  {{{1.9377763025291022,1.9567649102540443,1.9787812251123722,1.9564373538381021}},2},
  {{{1.892003391792076,1.9496467920093483,2.0181053046715842,1.9494986726578609}},2},
  {{{1.8454763970545991,1.9395742326133327,2.0563131640065908,1.9394870397699426}},2},
  {{{1.7984546002781747,1.926513942063204,2.0931036505889704,1.9264575103736274}},2},
  {{{1.7512009408809084,1.9104630012772936,2.128191285626261,1.9104250515560108}},2},
  {{{1.7039792396046689,1.8914205016061225,2.1613058517883141,1.8913947527834594}},2},
  {{{1.6570506426502669,1.869384360624754,2.1921913055953826,1.8693671203855857}},2},
  {{{1.6106703670482383,1.8443515212636816,2.2206035806287132,1.8443404071154783}},2},
  {{{1.565085103430665,1.8163190392788919,2.2463073826178812,1.8163124107495467}},2},
  {{{1.5205312947660832,1.7852855258769675,2.269072173618186,1.7852822006623941}},2},
  {{{1.488936610413482,1.760856718421929,2.2836372977960915,1.7608552288597652}},2},
  {{{1.9564009781971528,1.978977163628725,1.956807932576585,1.9375766525002043}},2},
  {{{1.9494501848882697,2.0183200434991204,1.9497094266272805,1.8917805719325427}},2},
  {{{1.9394380374060476,2.0565332323409371,1.9396447442222926,1.845244045117822}},2},
  {{{1.926411441697041,2.0933250946945141,1.9265886581352698,1.7982170422754884}},2},
  {{{1.9103835547142867,2.1284121396567621,1.9105399549888149,1.7509606948830603}},2},
  {{{1.8913587592455676,2.1615248993591303,1.8914983271800898,1.7037382312503457}},2},
  {{{1.8693371715112255,2.1924077285343566,1.8694619787772107,1.6568105270295828}},2},
  {{{1.8443167737487471,2.2208168235741521,1.8444280231652683,1.6104326290551652}},2},
  {{{1.8162951496238218,2.2465170850795291,1.8163936345989533,1.5648510867136591}},2},
  {{{1.7852711874913416,2.2692781256673737,1.7853575145949743,1.5203022050174937}},2},
  {{{1.7608485808193457,2.283840456342316,1.7609264241891391,1.4887117833656596}},2},
  {{{2.0260973457078744,1.9613526390110934,1.8980330362497255,1.9617520930681001}},2},
  {{{2.068164875287037,1.9593193758423524,1.8572761204749391,1.9595306833822499}},2},
  {{{2.1085593477872289,1.954116767574926,1.8167033810131832,1.954264824875166}},2},
  {{{2.1470825695431959,1.9457567659399024,1.7766482109418111,1.9458724499053399}},2},
  {{{2.1835497388971543,1.9342107397007615,1.7374370011003313,1.9343063773710523}},2},
  {{{2.2177856631671378,1.9194419034020875,1.6993855053584648,1.9195236948964545}},2},
  {{{2.249620735228179,1.9014109232928782,1.6627952181434575,1.901482467641409}},2},
  {{{2.2788861382369965,1.8800782707912886,1.6279504141923902,1.8801418792576097}},2},
  {{{2.3054084049462222,1.8554058912583957,1.5951160124203967,1.855463165791716}},2},
  {{{2.3290035150435426,1.8273586999861231,1.5645363157641015,1.827410818943551}},2},
  {{{2.3441970663348091,1.8048465439673123,1.5438607543561635,1.8048955011747654}},2},
  {{{1.9616352248944451,1.8983001438570353,1.9614613699515857,2.0258351332132332}},2},
  {{{1.9594313987879788,1.8575217286928096,1.9594033180546313,2.0679279941392097}},2},
  {{{1.954170329035827,1.8169386755524861,1.9541889809950781,2.1083360915322511}},2},
  {{{1.9457801896640072,1.7768752831740249,1.9458201419099357,2.1468702139818912}},2},
  {{{1.9342157095580712,1.7376561823086401,1.9342663193124878,2.1833472345796641}},2},
  {{{1.9194345474546997,1.6995966154854818,1.9194902043159936,2.2175924205031214}},2},
  {{{1.9013949616439463,1.6629979351002235,1.9014523055028427,2.249436288830954}},2},
  {{{1.8800561900249606,1.6281444182529887,1.8801130636798198,2.2787100337638377}},2},
  {{{1.8553794651038233,1.5953010515802899,1.8554344404082312,2.305240161026703}},2},
  {{{1.8273292506765773,1.5647122362141634,1.8273813817452604,2.3288426150983561}},2},
  {{{1.804815547860197,1.544030017622795,1.8048652266701688,2.3440411600023618}},2},
  {{{1.9616326111923148,1.8939194753278343,1.8936878946319098,1.9613995422552761}},3},
  {{{1.9264255449122443,1.9237197848398639,1.9250136213438178,1.9233113887123992}},2},
  {{{1.8906122072112499,1.9161023731384303,1.9559454742771432,1.9159100774966007}},2},
  {{{1.8543486329740608,1.9051936883941303,1.986212235666186,1.905074447517362}},2},
  {{{1.8178172562010719,1.8909510584854528,2.0155380818589941,1.8908686804329196}},2},
  {{{1.7811987119591439,1.8733709343516871,2.0436447693548208,1.8733108056005432}},2},
  {{{1.7446732746311064,1.8524543112782776,2.0702497938084456,1.8524090395272641}},2},
  {{{1.7084208871381859,1.8282023973215769,2.0950648240161795,1.8281676947389895}},2},
  {{{1.6726210622043838,1.8006162613803787,2.1177936898209353,1.8005893993018083}},2},
  {{{1.6374528857291084,1.7696975206155814,2.1381298566862896,1.7696766431001336}},2},
  {{{1.6030952324443479,1.7354494909674032,2.1557533954040524,1.7354332719685981}},2},
  {{{1.5787431276587358,1.7084818047777819,2.1666650682068243,1.7084683391620394}},2},
  {{{1.9233184959917189,1.9251924352591427,1.9237178326701201,1.9262431632207193}},2},
  {{{1.9158936293381086,1.9561533147193062,1.9161298092545922,1.8903964587818263}},2},
  {{{1.905052515469021,1.9864289070993493,1.9052322828033597,1.8541197973033878}},2},
  {{{1.890846127478542,2.015757944761102,1.8909957284685008,1.8175812401354494}},2},
  {{{1.87328971178366,2.0438651561385002,1.8734192935159815,1.7809586068649967}},2},
  {{{1.8523904877160482,2.0704690947577484,1.8525048788363461,1.744431252143122}},2},
  {{{1.8281522819840079,2.0952819435726284,1.8282540846512445,1.7081787194633353}},2},
  {{{1.8005774272038064,2.1180078402215088,1.8006681806745024,1.6723802997226218}},2},
  {{{1.7696682020949415,2.1383404599420666,1.7697489002884075,1.6372149219188383}},2},
  {{{1.7354282842596744,2.1559600252671953,1.7354996329084149,1.6028613257669551}},2},
  {{{1.7084657288904381,2.1668686036522691,1.7085306429761835,1.5785128914705333}},2},
  {{{1.9960176134990268,1.9281605009436704,1.8622142588223221,1.9286275074609278}},2},
  {{{2.0294066991917967,1.9255968062219087,1.8308954801159976,1.9258395404070361}},2},
  {{{2.0616253870045722,1.919518056082103,1.7999715134732657,1.9196859658189478}},2},
  {{{2.0924831558169359,1.9099506291552297,1.7696983182987405,1.910080769327158}},2},
  {{{2.121784673238325,1.8968727042700093,1.7403245275185566,1.8969798824973552}},2},
  {{{2.1493252769700693,1.8802519851142847,1.7120913801951092,1.880343636427428}},2},
  {{{2.1748871136059114,1.8600515116958485,1.6852320326471335,1.8601319275496357}},2},
  {{{2.1982348040901512,1.8362316510689147,1.6599709780968348,1.8363035587465446}},2},
  {{{2.2191104999431528,1.8087513777141715,1.636523709014756,1.8088166391146305}},2},
  {{{2.2372282811990001,1.7775694929881398,1.6150966802136038,1.7776294521718783}},2},
  {{{2.2484809489179653,1.7525694962214351,1.6009089266899066,1.752626254968529}},2},
  {{{1.9285152754521406,1.8625045187006939,1.9282663416390882,1.9957322505356698}},2},
  {{{1.9257551873636329,1.8311542378820174,1.9256690850087086,2.0291566044981493}},2},
  {{{1.919609689187892,1.8002167273114777,1.9195767468013962,2.0613921106448494}},2},
  {{{1.9100080399090842,1.7699338231317625,1.9100004965319148,2.0922622806267626}},2},
  {{{1.8969091206054209,1.7405513824426926,1.8969156142162247,2.1215744838126902}},2},
  {{{1.8802742096764249,1.7123097836348202,1.8802888983970443,2.1491248712063737}},2},
  {{{1.8600635842887294,1.6854418804142215,1.8600830420437948,2.1746958717507496}},2},
  {{{1.8362362175044,1.6601720781689842,1.8362582674021066,2.1980521995052844}},2},
  {{{1.80875029680417,1.6367158787613996,1.8087734879768156,2.2189360246388041}},2},
  {{{1.7775641400175888,1.6152797940509027,1.777587480811466,2.2370614172786829}},2},
  {{{1.7525617193039349,1.6010854282314828,1.7525847307617839,2.2483192803440009}},2},
  {{{1.9297036710795268,1.8366865942479704,1.8364537128488327,1.9294686794740878}},3},
  {{{1.9038481661223665,1.8791062769234514,1.8589664962977543,1.8786111511007997}},2},
  {{{1.8777186198428939,1.8711181829429395,1.8813789262904981,1.8708791921234031}},2},
  {{{1.8514225145429077,1.8595580827391132,1.903422622271584,1.8594053388136538}},2},
  {{{1.8251043786546992,1.8443668961348458,1.9248238022486188,1.8442575950666689}},2},
  {{{1.7989013914455372,1.825531275634636,1.9452934376546474,1.8254482293171248}},2},
  {{{1.7729474327062151,1.8030426380025752,1.9645236159593287,1.8029772196726166}},2},
  {{{1.747375171550233,1.7768920485653783,1.98218451903924,1.7768393037760639}},2},
  {{{1.7223178493050868,1.7470698009817858,1.9979211004372266,1.7470266116492594}},2},
  {{{1.6979109635545637,1.7135662353493304,2.0113493001557905,1.7135305037684838}},2},
  {{{1.6742939117192102,1.6763731427521555,2.0220516946559881,1.6763433841502735}},2},
  {{{1.6577127215050373,1.6470331186832887,2.0278595385363922,1.6470069971839432}},2},
  {{{1.8786619602960588,1.8591256345712444,1.8790593802110005,1.9036856302013927}},2},
  {{{1.8708944871692059,1.8815778695395775,1.8711109322694703,1.877512068493953}},2},
  {{{1.8594100674266649,1.9036340695217135,1.8595653417243405,1.8511992528560979}},2},
  {{{1.8442581518916947,1.9250403256826409,1.8443820413840231,1.8248720014830275}},2},
  {{{1.825447189921352,1.9455116221673998,1.8255514312471499,1.7986636143600481}},2},
  {{{1.8029758451085429,1.9647414320814132,1.8030661633720619,1.7727067036985373}},2},
  {{{1.7768382574887662,1.9824005751896496,1.7769178164205177,1.7471333994397311}},2},
  {{{1.7470262253908126,1.9981343601668453,1.747096927040765,1.7220766620790369}},2},
  {{{1.7135308927722848,2.0115589504293676,1.7135939590257885,1.6976718109902089}},2},
  {{{1.6763445022681811,2.0222570710400993,1.6764007682111974,1.6740581071126113}},2},
  {{{1.6470085443813409,2.0280614457249211,1.647060256671399,1.6574801111467121}},2},
  {{{1.9550574460046415,1.8833087353993501,1.8140266729085466,1.8838511550918471}},2},
  {{{1.9797731210853637,1.8802584847632133,1.7919983381986462,1.8805371258553778}},2},
  {{{2.0036738845945772,1.8733963377030416,1.770558529657505,1.8735874531099019}},2},
  {{{2.0265561178015585,1.8627554609910166,1.7499254296311222,1.8629028426009646}},2},
  {{{2.0481975572906927,1.8483102864722492,1.7303089523512123,1.8484314438892224}},2},
  {{{2.0683509642840727,1.8300204023765589,1.7119128661944514,1.8301241159435535}},2},
  {{{2.0867388819641861,1.8078370114278786,1.6949359645141167,1.8079283289846604}},2},
  {{{2.1030477581938043,1.7817049228961315,1.6795731122354105,1.7817870291822997}},2},
  {{{2.1169210624177444,1.7515637553785721,1.6660162978162614,1.7516388014964872}},2},
  {{{2.1279511080900009,1.7173491380771844,1.6544557498304371,1.7174186557780797}},2},
  {{{2.1339171527367005,1.6898971530449833,1.6474166516057389,1.6899633847901709}},2},
  {{{1.8837416106018448,1.8143396885569398,1.8834139350896233,1.9547491508598174}},2},
  {{{1.8804663740034295,1.7922692612241262,1.8803207584924644,1.9795105088723255}},2},
  {{{1.8735283573096422,1.7708124425710683,1.8734429058339026,2.0034314027779838}},2},
  {{{1.8628488380006802,1.7501679929631033,1.8627930300893214,2.0263275656761768}},2},
  {{{1.848380003042247,1.7305419840690355,1.8483415691854106,2.0479805142543239}},2},
  {{{1.830074046023989,1.7121369602728473,1.8300468141872712,2.0681441920833645}},2},
  {{{1.8078790059681504,1.6951512483876836,1.8078594307933062,2.0865415888479069}},2},
  {{{1.7817381120312188,1.6797795357303877,1.7817239713907855,2.1028593305296734}},2},
  {{{1.7515901054016152,1.6662137635236931,1.7515799188475891,2.1167409528035606}},2},
  {{{1.717370088609163,1.6546441781190473,1.7173628247355119,2.1277787860154329}},2},
  {{{1.6899148926978371,1.6475984926906291,1.6899092708363059,2.1337501549146087}},2},
  {{{1.8869223474810659,1.7672548208070376,1.7670220944335084,1.8866868780880299}},3},
  {{{1.8702827628747811,1.8230364946422899,1.7806174384834677,1.8224491095624071}},2},
  {{{1.8536545290376658,1.8147935234834844,1.7942995818727623,1.8145053711487134}},2},
  {{{1.8371192267881078,1.802738773782196,1.8077628279157085,1.8025510132906546}},2},
  {{{1.8208158543706094,1.7867924672770552,1.8207086864457322,1.7866551515285263}},2},
  {{{1.8048708109213574,1.7669257435751105,1.8328121162563253,1.7668188953129682}},2},
  {{{1.789403866852344,1.7431129683785369,1.8437154674715046,1.7430266185892438}},2},
  {{{1.7745315352497373,1.7153259399713001,1.8530228752648414,1.7152544068778037}},2},
  {{{1.7603700015283541,1.6835336131004892,1.8602939943359114,1.6834733531848975}},2},
  {{{1.7470378623584835,1.6477033361118087,1.8650367597597273,1.6476519885764398}},2},
  {{{1.7346587284241812,1.6078028793402845,1.8666988700932945,1.6077587889234342}},2},
  {{{1.728137946812639,1.583710263854575,1.8661903162494862,1.5836690381026894}},2},
  {{{1.8225445079795717,1.7807541347024831,1.8229440281644773,1.8701428492036885}},2},
  {{{1.8145526686841356,1.7944874903826442,1.8147515266621301,1.8534594147146559}},2},
  {{{1.8025824822380372,1.8079670989858296,1.8027147453494505,1.83690368521479}},2},
  {{{1.7866788400339435,1.8209199804072558,1.7867781072317208,1.8205892917552902}},2},
  {{{1.7668379265091263,1.8330262107274391,1.7669176175631387,1.8046376260382981}},2},
  {{{1.7430424564051921,1.8439298739390311,1.7431092324726902,1.7891668203356925}},2},
  {{{1.7152677908509795,1.8532358738243881,1.7153253988024202,1.7742926975251099}},2},
  {{{1.683484645056516,1.8605042680863819,1.6835353663721586,1.7601310960027001}},2},
  {{{1.6476613212598092,1.8652432248505326,1.6477066226556796,1.7468004076551686}},2},
  {{{1.6077661359329485,1.8669005798991722,1.6078070007572454,1.7344241012134551}},2},
  {{{1.5836649232141762,1.8664162286432509,1.5837314476225044,1.7278827225718589}},2},
  {{{1.9032802246215053,1.8268854943122292,1.7536382298912301,1.8275104794254065}},2},
  {{{1.9192521350170402,1.8233543503150427,1.7408522702428204,1.8236729949427164}},2},
  {{{1.9346259409326942,1.8157477457416291,1.7288277926538771,1.8159651759650195}},2},
  {{{1.949159999541535,1.804099876487907,1.7177793441844376,1.8042671352418265}},2},
  {{{1.9625807055480373,1.788373290399828,1.7079124501625207,1.788510792739459}},2},
  {{{1.9745729180158902,1.7685094650618949,1.6994273196582341,1.7686274374139772}},2},
  {{{1.9847714064424602,1.7444360454590322,1.6925214328353411,1.7445403494952811}},2},
  {{{1.9927508318050278,1.7160689112124934,1.687391924070142,1.7161632253730903}},2},
  {{{1.9980134692385558,1.6833133558527869,1.6842379141804649,1.6834001451244933}},2},
  {{{1.999492421216029,1.664383613613424,1.6834427617713792,1.664467189135824}},2},
  {{{1.8274020106336506,1.7539737403945759,1.8269920307709733,1.9029490714257491}},2},
  {{{1.8236149282700918,1.7411344207619801,1.8234079528097475,1.9189776478604983}},2},
  {{{1.8159226463381806,1.7290891963064112,1.8157832804322271,1.9343750502881958}},2},
  {{{1.804231460507397,1.7180275798641984,1.804126081075643,1.9489246190602463}},2},
  {{{1.7884784759505881,1.7081501273138879,1.7883937560482723,1.9623576675286889}},2},
  {{{1.7685967206113684,1.6996554429800537,1.768526078371,1.9743606246014009}},2},
  {{{1.7445102362548286,1.6927403714776745,1.7444499622745739,1.9845688773290286}},2},
  {{{1.7161331152659958,1.6876017792837423,1.7160809184653074,1.9925573526690679}},2},
  {{{1.6833696703775183,1.6844386846644364,1.6833240310859461,1.997828440729954}},2},
  {{{1.6642709360785131,1.6836030457810989,1.6642576692038842,1.9994301973442441}},2},
  {{{1.8330625732484185,1.6852880341427929,1.6850569936547524,1.8328281387092338}},3},
  {{{1.8256080261754315,1.7552317350164406,1.6894895511314325,1.7545466669102274}},2},
  {{{1.8184092267357634,1.7468460705360935,1.6940962746017105,1.7465062140315857}},2},
  {{{1.8115351367163688,1.7344369237854087,1.6984810710479956,1.7342124807914894}},2},
  {{{1.8051485355368391,1.7179014213463335,1.7022867943666085,1.7177348023332022}},2},
  {{{1.7993944852412362,1.6971918523506355,1.7051160131165064,1.6970600927861674}},2},
  {{{1.7944082111794888,1.6722609168591902,1.706521076167155,1.6721526086368879}},2},
  {{{1.7903195603912072,1.6430553104043113,1.7059937658032858,1.6429639917853138}},2},
  {{{1.7881108128252667,1.6208514349125758,1.7042943119868998,1.6207693812307453}},2},
  {{{1.7546883546249443,1.6896007049020672,1.7550923016123132,1.8254938282833773}},2},
  {{{1.7465864321045208,1.6942707924319702,1.7467686130917928,1.8182279883293051}},2},
  {{{1.7342713488508199,1.6986760191469417,1.7343810418865895,1.8113296288012535}},2},
  {{{1.7177821562877511,1.7024907664927251,1.7178569883544257,1.8049301229696442}},2},
  {{{1.6970996566887984,1.7053238988522623,1.6971548033545438,1.7991683208426064}},2},
  {{{1.6721860728149938,1.706729868861985,1.6722291601835342,1.7941774128267052}},2},
  {{{1.6429921803631296,1.7062013631237789,1.6430275519129101,1.7900863924079871}},2},
  {{{1.620790967156905,1.7045135072230824,1.6208270510179972,1.7878745868540544}},2},
  {{{1.8403413962413375,1.7585773376009874,1.6808355046590828,1.759291632376571}},2},
  {{{1.8473852861276681,1.7545308706182301,1.6773743100584415,1.7548934068402544}},2},
  {{{1.8539031094399205,1.7461640723842031,1.6748248758590651,1.7464108211124669}},2},
  {{{1.8595821275731494,1.7335068761154875,1.6734308619402858,1.7336966229686745}},2},
  {{{1.8640602371810113,1.7165024692809501,1.6734267930253757,1.7166587297658995}},2},
  {{{1.8669104970656749,1.6950648455790958,1.6750433948299717,1.6951993885641139}},2},
  {{{1.8676464588290775,1.6702980458190757,1.6783215789020749,1.6704181397886595}},2},
  {{{1.7591829588039181,1.6811934185678044,1.7586869654973747,1.8399872655265774}},2},
  {{{1.7548475648734814,1.6776667857799707,1.7545768202442524,1.8470995000871955}},2},
  {{{1.7463847299485096,1.6750925424791185,1.746189346416136,1.853644586833457}},2},
  {{{1.7336793740381049,1.6736833254179362,1.7335223593287092,1.8593407773790209}},2},
  {{{1.7166458224074117,1.6736674899113908,1.7165126755811677,1.8638320986548997}},2},
  {{{1.6951884893178737,1.6752737540740439,1.6950721557962214,1.8666935895183423}},2},
  {{{1.6704078897936925,1.6785426275765216,1.6703039473640873,1.8674391895811442}},2},
  {{{1.7674743269041238,1.589978922561772,1.5897512301175187,1.7672425575976296}},3},
  {{{1.7693034889981634,1.6749684242720613,1.5845674777414274,1.6741800636134827}},2},
  {{{1.7715986537150075,1.6665591323843343,1.5795451725989325,1.6661647899002887}},2},
  {{{1.7744177070591032,1.653930721029075,1.5741174296319707,1.6536676481444745}},2},
  {{{1.77797706647684,1.6369564298996768,1.5678196453455566,1.6367589036418537}},2},
  {{{1.7822343817230033,1.6166163623679104,1.560540059424077,1.6164573700091986}},2},
  {{{1.6743708242736715,1.5846494730045135,1.6747796285023075,1.7692185948283901}},2},
  {{{1.6662797067743578,1.5797036052685096,1.6664446732966574,1.7714340520813592}},2},
  {{{1.6537553283555295,1.5743006065765284,1.6538416446358417,1.7742248271517533}},2},
  {{{1.6368311282240449,1.5680138903224738,1.6368806063365358,1.7777694158725785}},2},
  {{{1.6165115038452469,1.5607559431599798,1.616537984873383,1.7820170232311967}},2},
  {{{1.765425129116944,1.6776069896870152,1.5949764402678228,1.6784172371044961}},2},
  {{{1.7631862274524777,1.6729614258319265,1.6010996362794219,1.6733717145244895}},2},
  {{{1.7603205468469685,1.663753436981239,1.608261846833732,1.6640325533544997}},2},
  {{{1.7563945185011753,1.6500023245109035,1.6167722627653747,1.6502172906709174}},2},
  {{{1.7538346830230855,1.6412544591344262,1.62170658049103,1.6414482287874046}},2},
  {{{1.6783074396332671,1.5953568979073744,1.6777212801996322,1.765047619719041}},2},
  {{{1.6733381943094605,1.6014015593399822,1.6730004054665848,1.7628896246468235}},2},
  {{{1.6640233927842774,1.6085344836710429,1.6637688683751826,1.760055142993372}},2},
  {{{1.6502192087844954,1.6170273785706495,1.6500073922329022,1.7561480739887689}},2},
  {{{1.6414096144671262,1.6219841342037589,1.6412184085904757,1.7536182807587286}},2},
  {{{1.6887356328381975,1.4795990431809969,1.4793764137992345,1.6885085649457579}},3},
  {{{1.7003521255677674,1.5809547832465782,1.4641145778549707,1.580056933184633}},2},
  {{{1.7123844708384692,1.5726629127235658,1.4485755855908091,1.5722108199672378}},2},
  {{{1.7168559119102977,1.5687119928194135,1.4429352885661979,1.5683242371999686}},2},
  {{{1.580301134672057,1.4641629889987176,1.5807128122855845,1.7003008991899096}},2},
  {{{1.5723634550149903,1.4487147088780621,1.5725087598273659,1.7122397785252605}},2},
  {{{1.5684509731102441,1.4431029136311961,1.5685692551186785,1.7166929440234064}},2},
  {{{1.677097886865101,1.5825939377631784,1.4948838482462092,1.5835070512765941}},2},
  {{{1.6649543020716844,1.5771942625254258,1.5111083025119691,1.5776563587820625}},2},
  {{{1.6631016367294524,1.5759704866098905,1.5135937580818963,1.5764015023511493}},2},
  {{{1.5833956690991691,1.495287336130215,1.5827143067385749,1.6766961538637384}},2},
  {{{1.5776360323943308,1.5114188072008172,1.5772265487797061,1.6646472139079993}},2},
  {{{1.5763808945056739,1.5139223214742674,1.575990160236159,1.6627737865766339}},2},
  {{{1.6439825541472333,1.4182492360974459,1.418029954460742,1.6437585160737451}},3},
  {{{1.6201027772209347,1.3858475372418908,1.3856301370890323,1.6198804784658467}},3},
  {{{1.607839486509268,1.3692873381380266,1.3690712787740513,1.6076178365371023}},3},
  {{{1.6046445979458781,1.3649844079285516,1.3647683580560122,1.604423391471814}},3},
  {{{1.6030703409546148,1.3628645953449865,1.3626486266327242,1.6028492904559786}},3},
  {{{1.6022824919601533,1.3618040150516662,1.3615880879707605,1.6020615189831975}},3},
  {{{1.6018883670060304,1.361273529532304,1.3610576232472316,1.6016674328258587}},3},
  {{{1.6018573586516245,1.3612315843195568,1.361011168800194,1.6016358838018891}},3},
  {{{1.6018605986069405,1.3612294053941614,1.36100519578579,1.6016368258224685}},3},
  {{{1.4403194849135748,1.1386846964577815,1.4372296917353389,1.6068244787770707}},2},
  {{{1.45911299697099,1.1341922961960469,1.4585730566455566,1.6373194816274856}},2},
  {{{1.4808288021682927,1.1297272010112906,1.4783001680718195,1.6685801083030942}},2},
  {{{1.4997097876234582,1.1253781011854234,1.4992522735803269,1.6985547161641843}},2},
  {{{1.5197215097889609,1.1210937098479419,1.51936171976668,1.7286388602515943}},2},
  {{{1.5396049911898366,1.116901047269103,1.5392174155817102,1.7583895900020234}},2},
  {{{1.5596345140906702,1.1128219413845726,1.5585979653438347,1.7879218882491452}},2},
  {{{1.5804776476449871,1.108872532554471,1.5770714524508416,1.8174922594751777}},2},
  {{{1.5974982451101551,1.1050468995960736,1.5971373618613176,1.8453502780183875}},2},
  {{{1.6161692537481906,1.1013720436601897,1.6157356684046589,1.8735726583132422}},2},
  {{{1.6345276187097422,1.0978518704904014,1.633891409935744,1.9014210010816337}},2},
  {{{1.4351196599888121,1.1545103044836456,1.4346872461335416,1.5964330586179021}},2},
  {{{1.4557807676353063,1.1498379898961473,1.4550384698776404,1.6280415801771086}},2},
  {{{1.4783488891712402,1.1451755985760466,1.4742907820238813,1.6600017635045152}},2},
  {{{1.4962996583728216,1.1406060502125821,1.4957581619807339,1.689996205036659}},2},
  {{{1.5162949362944544,1.1360969972094412,1.5159144028382576,1.720414618899246}},2},
  {{{1.5361811792871682,1.1316709108457634,1.5358292765379746,1.7504836360345934}},2},
  {{{1.5559631545459569,1.1273504385606823,1.5554275877053672,1.7802177842703426}},2},
  {{{1.5762420124088647,1.1231509448480717,1.574315510109082,1.8098490081886303}},2},
  {{{1.5942879473161826,1.1190753245676597,1.5939447660344013,1.8383440366421782}},2},
  {{{1.6130273684297118,1.1151451362068001,1.6126448387700933,1.8668234258204177}},2},
  {{{1.6314382539398129,1.111366763009153,1.63092700034483,1.8949023620009078}},2},
  {{{1.4318437825802783,1.1707682530884616,1.4312502527444599,1.5861733598234526}},2},
  {{{1.4527836234853964,1.1659145489549061,1.4513961070797747,1.6183253520961802}},2},
  {{{1.4772675444870675,1.1610717805819262,1.4695745858445382,1.651397453589319}},2},
  {{{1.4931309798942267,1.1562698211511595,1.492163159447907,1.6810156946718895}},2},
  {{{1.5128495960307617,1.1515365098765866,1.5124895125594169,1.711697437433193}},2},
  {{{1.5358052414667578,1.1471545442774247,1.5303770737949174,1.7431154765813506}},2},
  {{{1.5524992935859565,1.1423129507399716,1.5521282378738677,1.7721548530024083}},2},
  {{{1.57242380132565,1.1378620982232115,1.571303289590311,1.80194873955914}},2},
  {{{1.5932170962372463,1.1335358761139158,1.5895219911341165,1.8317592311567832}},2},
  {{{1.6098661275743336,1.1293418880032684,1.6095127335823129,1.8596988217404242}},2},
  {{{1.6283403030718413,1.1253001378391829,1.6279066910493776,1.8880335704949385}},2},
  {{{1.4291226333333138,1.1874518852016935,1.4276381798507209,1.5754974102188348}},2},
  {{{1.4506962795348846,1.1824270133133621,1.4473684243289464,1.608355170163134}},2},
  {{{1.4691668128918236,1.177387227398047,1.4686510259631043,1.639669185837211}},2},
  {{{1.4904821594782236,1.1723764377384596,1.488329720267034,1.6716876644693479}},2},
  {{{1.5094509903412592,1.1674183536640783,1.5090645577101662,1.7024823921529739}},2},
  {{{1.5313657502290048,1.1626851989896867,1.5277192733512137,1.7339773020566318}},2},
  {{{1.5456880559672543,1.1577245952964443,1.5508930864703061,1.762491216466898}},2},
  {{{1.5688366286314499,1.1530131165966684,1.5681449450518963,1.7936957807563942}},2},
  {{{1.5891403837081886,1.1484247417145181,1.5867370735373074,1.82361951664082}},2},
  {{{1.6066842881947141,1.1439709081560907,1.6063483854551266,1.8521738134296133}},2},
  {{{1.6252261901370997,1.1396609074324544,1.624842024364058,1.8807881411819729}},2},
  {{{1.4269377186228407,1.2045619430711025,1.4238800265904636,1.5643610622280018}},2},
  {{{1.4454906028326131,1.1993516588011481,1.4450546524992136,1.5965676981910448}},2},
  {{{1.4660061263884112,1.1941360272036474,1.4652055114072688,1.6291286535577327}},2},
  {{{1.4886489489106127,1.1889338840202712,1.4841113959536252,1.6620899408850425}},2},
  {{{1.506218305535483,1.1837466099549849,1.5055903278857119,1.6927829271873283}},2},
  {{{1.5248437494323395,1.1786977689793872,1.5263023953855044,1.7236018560203064}},2},
  {{{1.5444069005410821,1.1735691679853653,1.5462480491008648,1.7542282869049306}},2},
  {{{1.5653744953360236,1.1686106578709399,1.5649093099141664,1.7850224801980938}},2},
  {{{1.5853178359036768,1.1637594662398592,1.5837890260494523,1.8151328817884653}},2},
  {{{1.6061621520468954,1.1590248494750677,1.6016790493523196,1.845225471429174}},2},
  {{{1.6220940523259517,1.1544576419761334,1.6217423217240445,1.87314067967484}},2},
  {{{1.4239405336908533,1.2220795601593828,1.4206901321731784,1.5522152794754682}},2},
  {{{1.442439458050325,1.2167106118928603,1.4417599069107465,1.5849275632475261}},2},
  {{{1.4631963176641225,1.2113206132091117,1.4616815274061035,1.6180820761547727}},2},
  {{{1.4826438385991405,1.2059131563919188,1.4822283324035104,1.6503249725950564}},2},
  {{{1.5032293969486268,1.2005240030024911,1.5020409911760848,1.6825955939420385}},2},
  {{{1.5177016272616402,1.1951558804173203,1.5253780378791788,1.7124105117102701}},2},
  {{{1.5424228166568255,1.1898862674499318,1.5420605610731926,1.7451865327239}},2},
  {{{1.554720605744879,1.1849255483049812,1.5658459002005658,1.7735831948916068}},2},
  {{{1.5816610309263388,1.1795463030473747,1.5807376506637816,1.806238203794863}},2},
  {{{1.6019672121541484,1.1745387626765558,1.5990247455625741,1.836453628763399}},2},
  {{{1.6189457199035395,1.1696983969951653,1.6186158957018151,1.8650659821249451}},2},
  {{{1.4194929563227492,1.2399771583396926,1.4184292570184573,1.5387800613555331}},2},
  {{{1.440022204514958,1.2344936009261565,1.4382935398677028,1.5728229434602494}},2},
  {{{1.4609556901364753,1.2289409387356114,1.4579875705347503,1.6065761444264184}},2},
  {{{1.4794325976065148,1.2233407982751889,1.4789456698042829,1.638955233573465}},2},
  {{{1.5004462991564362,1.2177521340785542,1.4984544519366836,1.6718717795165741}},2},
  {{{1.5193307123541886,1.2121647998486582,1.5189704217364131,1.7035450667678951}},2},
  {{{1.5409506243672915,1.2066327166588569,1.5377098374958005,1.7357450265025862}},2},
  {{{1.5574335150380965,1.2014599128630365,1.5588752566390327,1.7659865319469443}},2},
  {{{1.5781334066064077,1.1957907340218501,1.577615969539224,1.7968923210117802}},2},
  {{{1.5979805001987011,1.1905116301400314,1.5962387735880106,1.8272871004807867}},2},
  {{{1.6187302754615362,1.185338431571175,1.6138588512624468,1.8576154877553446}},2},
  {{{1.4162873807552849,1.2582496153120013,1.4157908874014036,1.5250307699928054}},2},
  {{{1.4375307844783025,1.2526906582755482,1.4350432849882857,1.5599442726073072}},2},
  {{{1.459375108058091,1.2469990362087942,1.4540987606757958,1.5946052014539811}},2},
  {{{1.4763291551074318,1.2412050354649655,1.4757319006518741,1.6269443105168808}},2},
  {{{1.4976885330852132,1.2354302997641169,1.4949484739151839,1.6605073740230023}},2},
  {{{1.5160688352721214,1.2296160349914451,1.5156971395119896,1.6924720994388025}},2},
  {{{1.5411713513674863,1.223788961473697,1.5325649369920975,1.726268168256025}},2},
  {{{1.5614032652522702,1.2184789219622303,1.5512695451959819,1.7581891078787688}},2},
  {{{1.5747505863291988,1.2124968960745615,1.5744301127911651,1.7870704642645991}},2},
  {{{1.5941950009240513,1.206948468575453,1.5933381022099022,1.8176942422603259}},2},
  {{{1.6142855027018856,1.2014951688346589,1.611415812968644,1.8481314365308827}},2},
  {{{1.4159618334729187,1.27703195682801,1.411826395188565,1.5115787620336385}},2},
  {{{1.4345551795481815,1.2712820089137238,1.4322514774927475,1.5460977121855031}},2},
  {{{1.4581051632136794,1.2654940847920435,1.450221731365829,1.5819935574709381}},2},
  {{{1.4733219165373315,1.2595000154252263,1.4726180309742813,1.6142503817130556}},2},
  {{{1.4946879395154387,1.2535528592440468,1.4916937982990377,1.6483633667211068}},2},
  {{{1.5128401864860885,1.2475171906924962,1.5125054443540991,1.6807546074463966}},2},
  {{{1.5327548768842947,1.2415160133212315,1.5321509548078762,1.7133465536639083}},2},
  {{{1.5524061088933325,1.2355592662026607,1.5516825121653959,1.7453764534361371}},2},
  {{{1.5715907654840138,1.2296669500263915,1.5711538043721771,1.7767704664667912}},2},
  {{{1.5906684761124972,1.2238525353170679,1.5903058237648247,1.8076667769500969}},2},
  {{{1.6101401751532827,1.2181235108077433,1.6087978555629046,1.8382562068796289}},2},
  {{{1.4122484383735052,1.2960604138544103,1.4099140142567783,1.4959886991737659}},2},
  {{{1.4312607142438063,1.2902475593187817,1.4298658420071226,1.5313083422917531}},2},
  {{{1.4503847355212574,1.2842860671129475,1.4499370227674775,1.5661554398959057}},2},
  {{{1.4703753593076778,1.2782169853380296,1.4696496799387915,1.6008216149285148}},2},
  {{{1.4912497034713681,1.2721071577487033,1.488829356889025,1.6353261009469855}},2},
  {{{1.509726619691101,1.2658619829828435,1.5093783957120521,1.6683862261204569}},2},
  {{{1.5299500189172162,1.259638953754072,1.528785895744788,1.7016187486018264}},2},
  {{{1.5497322400255635,1.253444301689788,1.5482026997799934,1.734195135246712}},2},
  {{{1.5688135299644843,1.24730055339704,1.567718150405345,1.7660200857043089}},2},
  {{{1.5875365022602319,1.2412245214828803,1.5870841291324205,1.7972250740424944}},2},
  {{{1.606403573816517,1.235225016647584,1.605960001623608,1.8280019814897357}},2},
  {{{1.4098891440180306,1.3154652907244035,1.4076171615531714,1.4800166457326713}},2},
  {{{1.4282801508668277,1.3095774702639882,1.4275916813553771,1.5157795213135903}},2},
  {{{1.4528153483043236,1.3036712871470801,1.4445602797960777,1.5533226616506837}},2},
  {{{1.4674787124064319,1.2973437424654968,1.4668616405358776,1.5866151787181335}},2},
  {{{1.4875051129920478,1.2910745323543473,1.4863257822955569,1.6214031167266594}},2},
  {{{1.5070167631897176,1.284640466021393,1.5061917260263198,1.6554392298298535}},2},
  {{{1.5277597608650038,1.2782084601180974,1.5252131743152362,1.6894266919261518}},2},
  {{{1.5477157886249882,1.2717845850462768,1.5444611120361456,1.7225994398217721}},2},
  {{{1.5666825752169422,1.2653951847626024,1.5639988090352015,1.754885195037156}},2},
  {{{1.5850276978428466,1.2590623162011327,1.5835656798713384,1.7864238229130518}},2},
  {{{1.6032702257954516,1.2527979608348767,1.6028119799012488,1.8174127109182887}},2},
  {{{1.447706183603293,1.1442488823425112,1.4463220117305955,1.6173104313582225}},2},
  {{{1.4726149213471429,1.1396579575540895,1.4644353735378992,1.6500475228370493}},2},
  {{{1.4882866613712058,1.1351605914713756,1.4871917073973102,1.6792008947385226}},2},
  {{{1.5079830731115824,1.1307304672997927,1.5076163433184382,1.7094912753713345}},2},
  {{{1.5279745112677192,1.1263741374755942,1.5276115842858013,1.7395841776630303}},2},
  {{{1.5477831701197977,1.122117460271175,1.5473561892025187,1.7693191781743229}},2},
  {{{1.5679007003968506,1.1179787376856376,1.5665144668018933,1.7988893321592105}},2},
  {{{1.5890184129921849,1.1139725471221134,1.5846410324504294,1.8285579937049965}},2},
  {{{1.605289474192189,1.1100885710695887,1.604920608371718,1.8561185631855435}},2},
  {{{1.6238305297622715,1.1063621335653393,1.6233642926457441,1.8842710793983064}},2},
  {{{1.4453318589593369,1.1602098648606181,1.4423470769491638,1.6079078492757417}},2},
  {{{1.4641055807000229,1.1554472275611967,1.4635981031288168,1.6388516710473879}},2},
  {{{1.485390024830328,1.1507153780408175,1.483428669578809,1.6703952217617344}},2},
  {{{1.5045432646901193,1.1460643282268319,1.504163183564347,1.7008489267310003}},2},
  {{{1.5245713631575912,1.1414788605073662,1.5241800292230641,1.731297057066707}},2},
  {{{1.5443489630946896,1.1369840627353758,1.5440065128412159,1.7613385236926025}},2},
  {{{1.564169080787746,1.1325990916130997,1.5634151057518693,1.7910922734222539}},2},
  {{{1.5846766674543449,1.1283371841999807,1.5819879668657746,1.8208050699399676}},2},
  {{{1.6021038015848761,1.124201678676656,1.6017574693055563,1.8490533992256306}},2},
  {{{1.6207111819336202,1.12021589534288,1.6203076699653269,1.877462519947571}},2},
  {{{1.440269604541067,1.1765840781653727,1.4398364011598017,1.5968920235731694}},2},
  {{{1.4608580549926824,1.1716418113977352,1.460099116935438,1.6289618228710561}},2},
  {{{1.4833559303424673,1.1667131081593431,1.4792445348873331,1.6613698089433229}},2},
  {{{1.5012174008277002,1.1618374724801144,1.5006752352583155,1.6917357098848218}},2},
  {{{1.5230085367459443,1.1574088110208125,1.51932637558745,1.7232755112758118}},2},
  {{{1.5413262324172259,1.1523702996673215,1.5403769589885454,1.75299608127757}},2},
  {{{1.5606554623760525,1.1476564482081599,1.5601787950705976,1.782939040623585}},2},
  {{{1.580744348522588,1.1431378808075237,1.57907998635726,1.8127908914008384}},2},
  {{{1.6018686198843657,1.1387453621678787,1.5969116324350581,1.8427103198633576}},2},
  {{{1.6175739009104952,1.1344952139291364,1.6172083295988204,1.8702778641625548}},2},
  {{{1.4371191267889034,1.193391753266285,1.4364527023432911,1.5859682822220433}},2},
  {{{1.457999874341861,1.1882707987436241,1.4564822139972489,1.6186182006588823}},2},
  {{{1.4775510865098074,1.1831489154540682,1.477129824739013,1.6503852744771046}},2},
  {{{1.4981936531325986,1.1780549988469382,1.4970651353592912,1.6821916363398908}},2},
  {{{1.5143756211023989,1.1732540526804824,1.5192314357640315,1.7122795119521572}},2},
  {{{1.5383723039044059,1.1680702785798633,1.5367663799771245,1.7442574684768981}},2},
  {{{1.5492456246029795,1.1632275917708721,1.5617200531837416,1.7716971284710519}},2},
  {{{1.577055465562422,1.1583813469965591,1.5760170169839716,1.8044272227224389}},2},
  {{{1.5976143007759023,1.1537209595314344,1.5942703548377493,1.8344325534410724}},2},
  {{{1.6144171503287985,1.1492086820841436,1.6140754387970015,1.862691904263148}},2},
  {{{1.434622344563639,1.2106259011777876,1.4328643587340344,1.5746274335217072}},2},
  {{{1.4560257791802516,1.2053377697587397,1.4525113527736857,1.6079735579830845}},2},
  {{{1.4742804502052749,1.2000175144545966,1.47375795992263,1.6397209047412533}},2},
  {{{1.4956327840372894,1.194721183514597,1.4932611497253536,1.6722447613389593}},2},
  {{{1.514395761015036,1.1894504756488244,1.5139862090455309,1.7034018244765889}},2},
  {{{1.5340816227797258,1.1842434192170355,1.5339759782817393,1.7345333687074977}},2},
  {{{1.5497750270740778,1.1791867130421845,1.555987785296548,1.7639792256703684}},2},
  {{{1.5735124920056474,1.1740740146459079,1.5728635994131508,1.7956495015245542}},2},
  {{{1.5936234933509246,1.1691458091792912,1.5914582748580153,1.8258099267258694}},2},
  {{{1.6147748976481668,1.1643347953112861,1.6089651273170709,1.8559917794966609}},2},
  {{{1.4323424171766783,1.2282823263426701,1.4293163240264906,1.5626643926686181}},2},
  {{{1.4507854545055188,1.2228145755893902,1.4503617810675908,1.5954131668384046}},2},
  {{{1.4711677389795819,1.2173236712234234,1.4704068515954947,1.6284737896339361}},2},
  {{{1.493543626436963,1.2118404169562875,1.4892738074036649,1.6618637670793859}},2},
  {{{1.5111819047526078,1.2063390304153088,1.5105836655354528,1.6930489367522839}},2},
  {{{1.529792653242519,1.2008437726809167,1.5313233547554477,1.7242323812318998}},2},
  {{{1.5501355314059617,1.1956251726932896,1.5504014358226461,1.7556481956056988}},2},
  {{{1.5700699039749628,1.1902214875136816,1.5696576278233254,1.7864111102687592}},2},
  {{{1.5898186670513075,1.1850259988749594,1.588529431536237,1.8167855206940973}},2},
  {{{1.610340007994937,1.1799367884254457,1.6064904537402025,1.8470578476149653}},2},
  {{{1.4292567561896901,1.2463394195583883,1.426362098105844,1.5496532497546798}},2},
  {{{1.4477721948395612,1.2407234941215723,1.447211834626092,1.582989485913505}},2},
  {{{1.4682653521183555,1.2350644065622001,1.4670720247573585,1.6166277965412412}},2},
  {{{1.4916941576131113,1.2294155025958473,1.4852457823474621,1.6509247242497294}},2},
  {{{1.5080452730934564,1.2236787570746455,1.5072150604426384,1.6821076644015136}},2},
  {{{1.5268363053803933,1.2178288806436881,1.5281081877853524,1.7137831672636588}},2},
  {{{1.5514216240716592,1.2125127737113599,1.544396700794423,1.7470405946548591}},2},
  {{{1.5667283789178952,1.2068281152494016,1.5664134290764371,1.7766814720278108}},2},
  {{{1.5861762134667579,1.2013668264661925,1.5855098033120985,1.8073212095107347}},2},
  {{{1.6061391292307425,1.1960017948221795,1.6038668670231289,1.837737682852576}},2},
  {{{1.4253331544983068,1.2647745250649307,1.424051848589365,1.5355437098493885}},2},
  {{{1.4450315933306397,1.25904781196023,1.4441010109233885,1.5699220765882693}},2},
  {{{1.4655517188271074,1.2532348923783001,1.4637892636925329,1.6041373066872522}},2},
  {{{1.4846382776804643,1.2473569128731756,1.4842275609650997,1.6373305772144147}},2},
  {{{1.5048872532998394,1.2414677497339417,1.5039556390584115,1.6705043184387618}},2},
  {{{1.5243426870750048,1.2355621200044697,1.5239902677863502,1.7028994747775499}},2},
  {{{1.5441446227795521,1.2296984295869775,1.5435935892714336,1.7349745546393427}},2},
  {{{1.5635410768149172,1.2238964943157107,1.5631184538442784,1.7664486718157881}},2},
  {{{1.582731143384166,1.2181720763057147,1.5823949112281199,1.7973997892548113}},2},
  {{{1.6021849303315738,1.2125344212369265,1.6011006684144411,1.8280073640242698}},2},
  {{{1.4258743965823184,1.2837777334377005,1.4195624139944454,1.5223281925497747}},2},
  {{{1.4425550568128382,1.2777785836475333,1.441061870802002,1.5561689481690746}},2},
  {{{1.4628713856868731,1.271826830432341,1.4606665676529311,1.5909044793306406}},2},
  {{{1.4815768904229298,1.2657772348492577,1.4811585666293379,1.6245250391490236}},2},
  {{{1.5016293159525482,1.2597001173935247,1.5008748434504791,1.658171026956317}},2},
  {{{1.5212571633051319,1.2535747476879242,1.5207497425485568,1.691150118260625}},2},
  {{{1.5412334630699893,1.2474769727052419,1.5402145301785368,1.723784773184984}},2},
  {{{1.5606317825356026,1.2414269222346799,1.55972356349415,1.755726565762437}},2},
  {{{1.5795895930888855,1.2354432827677042,1.5791431351352205,1.7870300277896292}},2},
  {{{1.5985602477874477,1.2295371926153766,1.5981612747941742,1.8178685238137342}},2},
  {{{1.4201462192644876,1.3027731986489466,1.4188724166747575,1.505835632917476}},2},
  {{{1.4397906085935852,1.2968933680850183,1.4384100958321135,1.5414800929312273}},2},
  {{{1.4600037675223203,1.2908257304246853,1.4578491173204142,1.5768062629073667}},2},
  {{{1.4826432755561023,1.2847623502362044,1.4758759683994327,1.6125385973184203}},2},
  {{{1.4983588074316707,1.2783648678445361,1.4979586368044329,1.6451017456529631}},2},
  {{{1.5185323347868505,1.272031970707703,1.5174410714377049,1.6788417110386016}},2},
  {{{1.5387962197133038,1.2657090881909607,1.5366763848395737,1.7121125145441372}},2},
  {{{1.5582215859058477,1.2594172861396027,1.5561283802384711,1.7445648579439745}},2},
  {{{1.5769464843153418,1.253179303155916,1.5756659631085983,1.7762534437760595}},2},
  {{{1.5954304335535492,1.2470097189306821,1.5949744864753332,1.8073533727617452}},2},
  {{{1.5634200765161628,1.1401279399734898,1.5627996718741373,1.7885423861346934}},2},
  {{{1.6251281863533835,1.1379924616516053,1.6247413502749153,1.8809541238543335}},2},
  {{{1.4688143404271103,1.2081219890820032,1.4680011633158832,1.6283258610960458}},2},
  {{{1.4546792237464232,1.1885054847341989,1.4523455156578167,1.6129498481769766}},2},
  {{{1.4615877888131903,1.2876738928871851,1.4597692285625994,1.5812459347974073}},2},
  {{{1.4676435053688486,1.1459580908181419,1.467206067137538,1.6467548697930896}},2},
  {{{1.5089700126789509,1.1432316904263733,1.5086063655261555,1.7080412710239965}},2},
  {{{1.4504460254783025,1.2646450437342016,1.4499613624870109,1.5761075207987452}},2},
  {{{1.4274647922169448,1.2905371685449369,1.4265717011426258,1.5253734364619069}},2},
  {{{1.6179265064555537,1.101404048603658,1.6174822132687803,1.8761821282562881}},2},
  {{{1.4409531317647926,1.2201944891781014,1.4400287952505462,1.5810238271562271}},2},
  {{{1.5894552203659043,1.190350197882319,1.5883475498513715,1.8149670966042875}},2},
  {{{1.5365948382826957,1.1449933246675577,1.5315572974592642,1.7450547549219679}},2},
  {{{1.5291573820087416,1.2649829801021375,1.5277095755352341,1.6980104858905543}},2},
  {{{1.5251020015489101,1.1686539224608323,1.5240119321584045,1.7250384737850486}},2},
  {{{1.4904554831499857,1.2173678132211474,1.4834593273567327,1.6531729558385067}},2},
  {{{1.5445135318088992,1.2110859310179172,1.5391036804072864,1.7381249135870522}},2},
  {{{1.5172132580855147,1.2457784183438678,1.5168896253443556,1.6881523440901112}},2},
  {{{1.4332570155577598,1.2631428613975868,1.4307123652219607,1.5479981376067868}},2},
  {{{1.6069548940392875,1.1912721669717332,1.6043080673621133,1.8399494639912282}},2},
  {{{1.5443078303622473,1.1458256524609629,1.550124421566522,1.7636781854086201}},2},
  {{{1.6069053205057486,1.2134626334454723,1.6055470184775738,1.8346940105322651}},2},
  {{{1.5319566453526317,1.2548646190162254,1.5309335533623549,1.7067108157995619}},2},
  {{{1.5221181720242825,1.1416637968038696,1.5217271964526649,1.7276586909925142}},2},
  {{{1.5101782529897727,1.1790641118304392,1.5097393603276834,1.7002079152241987}},2},
  {{{1.5856866536720002,1.2227645785484396,1.5853600194996691,1.8004679090378022}},2},
  {{{1.4939212836001685,1.1782134978029437,1.4921410130709907,1.6753184922775757}},2},
  {{{1.4444336859769609,1.2089077560862735,1.4439356411215059,1.5912404986271071}},2},
  {{{1.4809870928337905,1.2893306932463338,1.4738342413536933,1.6073744943619808}},2},
  {{{1.4738664900358212,1.1995561988102657,1.4733364176819721,1.6392542085923762}},2},
  {{{1.6089298611383553,1.1264091465571187,1.608575013194198,1.8588247303155356}},2},
  {{{1.5645213888519842,1.1973593719002162,1.5641944333485331,1.7761377633239122}},2},
  {{{1.5431447532713385,1.2355548386621473,1.5424833816446522,1.731318718414641}},2},
  {{{1.5182900080104951,1.1517436864948962,1.5179179202024757,1.7196368881278248}},2},
  {{{1.4509776352275372,1.1420058599962766,1.4500107110032685,1.6230339212693703}},2},
  {{{1.5269872967150537,1.1451594406399379,1.5265985590280333,1.7339906619482159}},2},
  {{{1.5031722646666943,1.2036839912036572,1.5019116557785079,1.6814054159167566}},2},
  {{{1.6248348434840678,1.1007194657749508,1.6243337728109499,1.8865674596520214}},2},
  {{{1.4866635202630067,1.1572535520220901,1.4846291834859398,1.6704473445769561}},2},
  {{{1.4678409791738865,1.2508850388172645,1.4665310146228518,1.6090967779825411}},2},
  {{{1.6039014787971611,1.2222221561226732,1.6031268021660621,1.8279701875866992}},2},
  {{{1.5092098959598201,1.2193089053332735,1.5084636187941303,1.6855013766781057}},2},
  {{{1.5377430823509259,1.1967891659911294,1.5369009713707984,1.7357428505605723}},2},
  {{{1.5818377216914659,1.1235210884530915,1.5792715425451789,1.8175827620604346}},2},
  {{{1.4813969174258608,1.1757636809367817,1.4739191280129522,1.6532889963193109}},2},
  {{{1.6162835227586561,1.139310849895717,1.6159276345226552,1.8674429174101188}},2},
  {{{1.494770952692255,1.1322439995666072,1.4941791276571115,1.6897159281926168}},2},
  {{{1.457930277452687,1.2099513648793767,1.4549280852524586,1.6094909305856886}},2},
  {{{1.5280580733777811,1.2552931611188476,1.5271998449882422,1.7006675678332923}},2},
  {{{1.4937528255352279,1.1577185835283021,1.4928069282284486,1.681555831861022}},2},
};
struct ColdReference { std::array<double,4> theta,output; };
static const ColdReference coldReference[] = {
  {{{0,0,0,0}},{{0.98414034158948671,1.1608105293172883,1.1607124775577555,0.98404664869448633}}},
  {{{29.49143886490701,29.490373256545119,29.490523750880861,29.491591446811654}},{{1.9719923050600359,1.9932605199183804,1.9930484150976571,1.9717811304905279}}},
  {{{59.999999999999993,59.998948180745636,59.99907476060315,59.999999999999993}},{{1.6018605986069405,1.3612294053941614,1.36100519578579,1.6016368258224685}}},
};
static const ColdReference unseenReference[] = {
  {{{-14,13.403984176758685,25.346568275923335,13.405672972628652}},{{0.52411987800237547,1.755599146176239,2.1591160324162839,1.7555466416263099}}},
  {{{14.648697480227971,-14,14.64953871209975,26.96604158451813}},{{1.7827726444040501,0.81842677782047013,1.7829424047007516,2.1675494368526333}}},
  {{{10,3,9.9547720715867083,15.142395777992324}},{{1.5177016272616402,1.1951558804173203,1.5253780378791788,1.7124105117102701}}},
  {{{35,25,35.00220015924728,43.047443341258592}},{{1.9412132702435394,1.6318944318760205,1.9411673790843424,2.3100527211108921}}},
  {{{35,25,9.15220650930417,25.002374144383541}},{{2.4424376030528352,1.9315024082491197,1.2609098458948995,1.9314537303044401}}},
  {{{50,45,50.000653141544575,54.882997573649988}},{{1.7439843795551895,1.6771593008555923,1.743838846250447,1.8620956257452956}}},
  {{{50,45,39.703860725133055,45.003820266236033}},{{2.0003573058648536,1.8474838419684378,1.7437916593380056,1.8476295634090885}}},
  {{{20.123000000000001,15.456,20.127692665317923,24.009930681304187}},{{1.8520315860311871,1.6002089323645179,1.8516344608613167,2.0558328006133717}}},
  {{{20.123000000000001,15.456,9.4664937844667509,15.460799894059283}},{{1.9456508865369397,1.7224283135753171,1.4016804021269853,1.7220479867033489}}},
};


static void mapping() {
    std::cout << "Motor  Model joint      Driven link       MATLAB q  Front view\n"
              << "1      motor_joint_1    upper_arm_Link_1   q(1)      upper right\n"
              << "2      motor_joint_2    upper_arm_Link_2   q(5)      lower right\n"
              << "3      motor_joint_3    upper_arm_Link_3   q(8)      lower left\n"
              << "4      motor_joint_4    upper_arm_Link_4   q(11)     upper left\n"
              << "Front view: stand on plate +normal side and look toward the plate; gravity-opposite is up.\n"
              << "These positions refer to the exported pose of the original model.\n"
              << "New coordinate = [-1,+1,-1,+1] * original URDF coordinate (angle AND torque).\n";
}
static void help() {
    std::cout << "Four-motor full-limit rigid static torque evaluator (C++11)\n"
              << "Usage: motor_torque [--rad] [--urdf] q1 q2 q3 q4\n"
              << "       motor_torque                  (interactive, retains assembly state)\n"
              << "       motor_torque --mapping\n"
              << "       motor_torque --self-test\n"
              << "Default input: four REDUCER OUTPUT angles, degrees, symmetricNormalPositive.\n"
              << "--rad changes input units only. --urdf converts input signs from original URDF.\n"
              << "Inputs must each lie in [-14,60] degrees AFTER sign conversion AND admit closure.\n"
              << "No averaging, torque interpolation, or polynomial extrapolation is used.\n"
              << "Interactive commands: reset (cold start), quit. Enter exactly four numbers per row.\n"
              << "Model: original corrected 39-mm mechanism, not the later proposed R-S-R redesign.\n"
              << "Default loads: built-in masses/COMs, gravity [0,0,-9.81], no payload/external wrench.\n"
              << "Allocation: equal-weight minimum squared output holding torques; gearing 6:1, efficiency 1.\n"
              << "Model results are not measured individual torques or a control-stability certificate.\n";
}
static bool parseFour(std::string line,std::array<double,4>& theta) {
    for(std::size_t i=0;i<line.size();++i) if(line[i]==',' || line[i]=='[' || line[i]==']') line[i]=' ';
    std::istringstream input(line);
    for(int i=0;i<4;++i) {
        std::string token;if(!(input>>token)) return false;
        char* end=0;theta[i]=std::strtod(token.c_str(),&end);
        if(end==token.c_str() || *end!='\0' || !std::isfinite(theta[i])) return false;
    }
    std::string extra;return !(input>>extra);
}
static void convert(std::array<double,4>& t,bool rad,bool urdf) {
    const int signs[4]={-1,1,-1,1};
    for(int i=0;i<4;++i) { if(rad)t[i]=degrees(t[i]); if(urdf)t[i]*=signs[i]; }
}
static void printResult(const Result& r,double milliseconds) {
    std::cout << std::setprecision(10) << "Status: " << r.status
              << "\nNumerically accepted: " << (r.valid?"yes":"no") << "\n";
    if(!r.valid) {
        std::cout << "No new torque result. Previous assembly state is unchanged.\n"
                  << "Solver failure does not prove physical unreachability.\n";
    } else {
        std::cout << "All torque signs below use symmetricNormalPositive coordinates.\n"
                  << "Motor  Output angle [deg]  Holding OUTPUT [Nm]  Holding ROTOR [Nm]  Load on ROTOR [Nm]\n";
        for(int i=0;i<4;++i) std::cout << (i+1) << "      " << std::setw(18) << r.inputAnglesDeg[i]
             << "  " << std::setw(19) << r.holdingOutputNm[i]
             << "  " << std::setw(18) << r.holdingMotorNm[i]
             << "  " << std::setw(18) << r.loadMotorNm[i] << "\n";
        std::cout << "Local DOF: " << r.localDOF << "; allocation: minimum squared output torque\n"
                  << "Terminal R4 angles [deg]:";
        for(int i=0;i<4;++i) std::cout << " " << degrees(r.terminalAnglesRad[i]);
        std::cout << "\nFull assembly state [rad], for saving/initializeKnown:\n";
        for(int i=0;i<13;++i) std::cout << (i?" ":"") << std::setprecision(17) << r.qRad[i];
        std::cout << "\n";
    }
    std::cout << std::setprecision(8) << "Closure: " << r.maxPositionM*1000 << " mm / " << degrees(r.maxAngleRad)
              << " deg; attempts: " << r.attempts << "; final iterations: " << r.iterations
              << "; elapsed: " << milliseconds << " ms\n";
    if(r.valid) std::cout << "Virtual-work residual: " << r.staticResidual << " Nm\n"
                         << "Static numerical estimate only; hardware validation and stability are not certified.\n";
}
static bool noTorques(const Result& r) {
    if(r.valid)return false;
    for(int i=0;i<4;++i) if(!std::isnan(r.holdingOutputNm[i]) || !std::isnan(r.holdingMotorNm[i]) || !std::isnan(r.loadMotorNm[i]))return false;
    return true;
}
static int selfTest() {
    Solver solver;const std::vector<std::array<double,13> > seeds=embeddedSeeds();
    int failures=0,passed=0;double maxOutputError=0,maxResidual=0;
    const std::size_t refCount=sizeof(reference)/sizeof(reference[0]);
    if(seeds.size()!=refCount) {std::cerr<<"Reference count mismatch\n";return 1;}
    for(std::size_t k=0;k<seeds.size();++k) {
        const Result r=solver.evaluate(seeds[k]);double error=0;
        for(int j=0;j<4;++j)error=std::max(error,std::abs(r.holdingOutputNm[j]-reference[k].output[j]));
        bool ok=r.valid && r.localDOF==reference[k].dof && error<1e-7;
        if(ok)++passed;else {++failures;std::cout<<"FAIL seed "<<k<<" status="<<r.status<<" err="<<error<<" DOF="<<r.localDOF<<"\n";}
        if(r.valid) {maxOutputError=std::max(maxOutputError,error);maxResidual=std::max(maxResidual,r.staticResidual);}
    }
    std::cout << "MATLAB assembly regression: " << passed << "/" << seeds.size()
              << "; max output-torque difference [Nm]: " << std::setprecision(12) << maxOutputError
              << "; max equilibrium residual [Nm]: " << maxResidual << "\n";
    for(std::size_t k=0;k<sizeof(coldReference)/sizeof(coldReference[0]);++k) {
        State s;Result r=solver.solve(coldReference[k].theta,s);double err=0;
        for(int j=0;j<4;++j)err=std::max(err,std::abs(r.holdingOutputNm[j]-coldReference[k].output[j]));
        bool ok=r.valid && err<1e-6;
        if(!ok)++failures;
        std::cout<<(ok?"PASS":"FAIL")<<" cold symmetric "<<coldReference[k].theta[0]<<" deg, error="<<err<<", status="<<r.status<<"\n";
    }
    // These are held-out input combinations from the prior MATLAB solver;
    // its finite closure tolerances allow small initial-seed differences.
    for(std::size_t k=0;k<sizeof(unseenReference)/sizeof(unseenReference[0]);++k) {
        State s;Result r=solver.solve(unseenReference[k].theta,s);double err=0;
        for(int j=0;j<4;++j)err=std::max(err,std::abs(r.holdingOutputNm[j]-unseenReference[k].output[j]));
        bool ok=r.valid && err<0.0001;
        if(!ok)++failures;
        std::cout<<(ok?"PASS":"FAIL")<<" held-out four-angle case "<<k+1<<", output error="<<err<<", status="<<r.status<<"\n";
    }
    State trajectory;int trajectoryPassed=0;
    for(int d=0;d<=60;++d) {
        const std::array<double,4> theta={{double(d),double(d),double(d),double(d)}};
        Result r=solver.solve(theta,trajectory);
        if(r.valid)++trajectoryPassed;else {++failures;std::cout<<"FAIL warm trajectory "<<d<<" "<<r.status<<"\n";break;}
    }
    std::cout<<"Warm symmetric trajectory accepted: "<<trajectoryPassed<<"/61\n";
    const State before=trajectory;
    const std::array<double,4> invalid={{61,0,0,0}};
    Result r=solver.solve(invalid,trajectory);
    bool ok=noTorques(r) && trajectory.initialized==before.initialized && trajectory.q==before.q && r.status=="OUTPUT_MOTOR_LIMIT";
    if(!ok)++failures;
    std::cout<<(ok?"PASS":"FAIL")<<" out-of-limit rejection, NaNs, state retention\n";
    std::array<double,4> nonfinite={{nanValue(),0,0,0}};r=solver.solve(nonfinite,trajectory);
    ok=noTorques(r)&&r.status=="INVALID_INPUT"&&trajectory.q==before.q;
    if(!ok)++failures;
    std::cout<<(ok?"PASS":"FAIL")<<" nonfinite rejection\n";
    std::array<double,13> bad=before.q;bad[0]=nanValue();r=solver.initializeKnown(bad,trajectory);
    ok=noTorques(r)&&trajectory.q==before.q;
    if(!ok)++failures;
    std::cout<<(ok?"PASS":"FAIL")<<" invalid known-state rejection\n";
    // All four measurements remain fixed, including in an inconsistent request.
    const std::array<double,4> incompatible={{0,60,0,60}};State cold; r=solver.solve(incompatible,cold);
    ok=noTorques(r)&&!cold.initialized;
    if(!ok)++failures;
    std::cout<<(ok?"PASS":"FAIL")<<" tested incompatible input, no stale torque: "<<r.status<<"\n";
    std::cout<<(failures?"SELF_TEST_FAILED":"ALL_SELF_TESTS_PASSED")<<" failures="<<failures<<"\n";
    return failures?1:0;
}
} // namespace fourarm_cli

int main(int argc,char** argv) {
    using namespace fourarm;using namespace fourarm_cli;
    try {
        bool rad=false,urdf=false;std::string values;
        for(int i=1;i<argc;++i) {
            const std::string a=argv[i];
            if(a=="--self-test")return selfTest();
            if(a=="--mapping"){mapping();return 0;}
            if(a=="--help"||a=="-h"){help();return 0;}
            if(a=="--rad")rad=true;
            else if(a=="--urdf")urdf=true;
            else {if(!values.empty())values+=" ";values+=a;}
        }
        Solver solver;State state;
        if(!values.empty()) {
            std::array<double,4> theta;
            if(!parseFour(values,theta)){std::cerr<<"Enter exactly four finite output-shaft angles.\n";return 2;}
            convert(theta,rad,urdf);
            const auto begin=std::chrono::steady_clock::now();const Result r=solver.solve(theta,state);
            printResult(r,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count());
            return r.valid?0:2;
        }
        help();mapping();std::string line;
        while(true) {
            std::cout<<"\nFour output angles"<<(rad?" [rad]":" [deg]")<<" (or reset/quit): "<<std::flush;
            if(!std::getline(std::cin,line)||line=="quit"||line=="exit")break;
            if(line=="reset"){state=State();std::cout<<"Assembly state cleared. Next input uses the embedded seed search.\n";continue;}
            if(line.empty())continue;
            std::array<double,4> theta;
            if(!parseFour(line,theta)){std::cout<<"Invalid input: exactly four finite numbers are required.\n";continue;}
            convert(theta,rad,urdf);
            const auto begin=std::chrono::steady_clock::now();const Result r=solver.solve(theta,state);
            printResult(r,std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count());
        }
        return 0;
    } catch(const std::exception& e){std::cerr<<"Error: "<<e.what()<<"\n";return 3;}
}
#endif // FOURARM_NO_MAIN
