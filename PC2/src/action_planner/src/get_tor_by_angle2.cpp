#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include "action_planner/get_tor_by_angle2.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <mutex>
#include <string>
#include <vector>

using namespace Eigen;

#ifndef FOURARM_TORQUE_SCALE
#define FOURARM_TORQUE_SCALE 6.0
#endif

struct Link { double mass; std::array<double,3> com,rpy; };
struct Joint { const char* name; int parent,child; std::array<double,3> xyz,rpy,axis; double lo,hi; bool continuous; };
struct Closure { int parent,child; double A[4][4],B[4][4]; };
static const Link links[]={
  {15, {-0.013780099573231499, 0.00069938857700933398, 0.056377237664089697}, {0, 0, 0}},
  {0.29820000000000002, {-0.088677363680352603, 0.0094008247739882506, 0.0048862784670909102}, {0, 0, 0}},
  {0.15840000000000001, {0.085550465351800706, 0.0026372779813545401, 2.88002124502792e-09}, {0, 0, 0}},
  {0.074999999999999997, {-0.012776318589049301, -3.5753204218725303e-08, 2.1728228823557901e-07}, {0, 0, 0}},
  {0.29820000000000002, {-0.089170777549177696, 0.00078915516151953401, 0.00488627657086087}, {0, 0, 0}},
  {0.15840000000000001, {0.085550465351800706, -0.0026372779813545301, -2.8800212489326898e-09}, {0, 0, 0}},
  {0.074999999999999997, {-0.012776318589049301, -3.57532042190214e-08, 2.1728228826186599e-07}, {0, 0, 0}},
  {0.29820000000000002, {-0.0886773636803527, 0.0094008247739882592, 0.0048862784670909397}, {0, 0, 0}},
  {0.15840000000000001, {0.085550465351800706, 0.0026372779813545301, 2.8800212431842999e-09}, {0, 0, 0}},
  {0.074999999999999997, {-0.012776318589049301, -3.57532042190214e-08, 2.17282288235694e-07}, {0, 0, 0}},
  {0.29820000000000002, {-0.089170777549177599, 0.00078915516151953802, 0.00488627657086087}, {0, 0, 0}},
  {0.15840000000000001, {0.085550465351800706, -0.0026372779813545401, -2.8800212508954401e-09}, {0, 0, 0}},
  {0.074999999999999997, {-0.012776318589049301, 3.5753204232837599e-08, -2.17282288234831e-07}, {0, 0, 0}},
  {2.8498320000000001, {-1.2300958016701701e-05, 0.0091726908638602792, -0.013139185145711999}, {0, 0, 0}},
  {1, {0, 0, -0.0085787424974267303}, {0, 0, 0}},
  {1, {0, 0, -0.0085787424974267303}, {0, 0, 0}},
  {1, {0, 0, -0.0085787424974267303}, {0, 0, 0}},
  {1, {0, 0, -0.0085787424974267303}, {0, 0, 0}},
  {0.25, {0, 0, 0}, {0, 0, 0}},
  {0.25, {0, 0, 0}, {0, 0, 0}},
  {0.25, {0, 0, 0}, {0, 0, 0}},
  {0.25, {0, 0, 0}, {0, 0, 0}},
};
static const Joint joints[]={
  {"upper_arm_joint_1", 0, 1, {-0.17119464773819501, 4.4549780531255599e-13, 0.45764231658578802}, {1.5707963267949001, -1.1489553788189, 3.14159265358979}, {0, 0, -1}, -0.244346095279206, 1.48352986419518, false},
  {"forearm_joint_1", 1, 2, {-0.20862572422522299, 0.023985562533996599, 0}, {0, 0, 0.193425078353547}, {0, 0, 1}, 0, 2.443460952792061, false},
  {"cross_joint_1", 2, 3, {0.210000000012318, 2.6295209499399599e-13, 0}, {0, 0, -2.0405121579701802}, {0, 0, -1}, -0.78539816339744795, 1.09955742875643, false},
  {"upper_arm_joint_2", 0, 4, {-0.0040698686512995897, 0.259999999646575, 0.25847076069748998}, {-0.69166364341729702, -0.103751079234133, 1.44638433381888}, {0, 0, 1}, -0.244346095279206, 1.48352986419518, false},
  {"forearm_joint_2", 4, 5, {-0.21000000004128599, 1.6474270558841699e-10, 0}, {0, 0, -0.30789184750596599}, {0, 0, -1}, 0, 2.443460952792061, false},
  {"cross_joint_2", 5, 6, {0.210000000012318, -2.6136037778457002e-13, 0}, {0, 0, 2.04051213881589}, {0, 0, 1}, -0.78539816339744795, 1.09955742875643, false},
  {"upper_arm_joint_4", 0, 7, {-0.0040698686513057697, -0.260000000549582, 0.25847076069748498}, {0.67916171848254403, -0.17625655499627199, -1.35691235087115}, {0, 0, -1}, -0.244346095279206, 1.48352986419518, false},
  {"forearm_joint_4", 7, 8, {-0.20862572422522299, 0.023985562533996901, 0}, {0, 0, 0.19342507785180699}, {0, 0, 1}, 0, 2.443460952792061, false},
  {"cross_joint_4", 8, 9, {0.210000000012318, 2.61776711418804e-13, 0}, {0, 0, -2.0405121527879801}, {0, 0, -1}, -0.78539816339744795, 1.09955742875643, false},
  {"upper_arm_joint_3", 0, 10, {0.163054909070737, 4.4495657158805102e-13, 0.059299206435707401}, {-1.5707963267949001, 0.71084067388762595, 0}, {0, 0, 1}, -0.244346095279206, 1.48352986419518, false},
  {"forearm_joint_3", 10, 11, {-0.21000000004128999, 1.64745855846249e-10, 0}, {0, 0, -0.30789184618288301}, {0, 0, -1}, 0, 2.443460952792061, false},
  {"cross_joint_3", 11, 12, {0.21000000001229799, -2.7683411119028299e-13, 3.7653240514268799e-14}, {0, 0, 2.0405121250873202}, {0, 0, 1}, -0.78539816339744795, 1.09955742875643, false},
  {"platform_joint_1", 3, 13, {-0.038999999999994102, -0.239999999983768, 0}, {-1.5707963267949001, 1.5707963267948899, 0}, {0, 0, -1}, -0.26179938779914902, 0.26179938779914902, false},
  {"wheel_steer_joint_1", 0, 14, {0.38200000000350398, 0.34500000000009201, 0.0070000000000000496}, {0, 0, -2.1495059616529599}, {0, 0, 1}, -1000000000, 1000000000, true},
  {"wheel_spin_joint_1", 14, 18, {0, 0, -0.037999999999999999}, {1.5707963267949001, 0.57870963485806304, -3.14159265358979}, {0, 0, 1}, -1000000000, 1000000000, true},
  {"wheel_steer_joint_2", 0, 15, {-0.38200000003513401, 0.34499999986971203, 0.0069999999999999498}, {0, 0, -2.1495059616529599}, {0, 0, 1}, -1000000000, 1000000000, true},
  {"wheel_spin_joint_2", 15, 19, {0, 0, -0.037999999999999999}, {1.5707963267949001, 0.57870963485806304, -3.14159265358979}, {0, 0, 1}, -1000000000, 1000000000, true},
  {"wheel_steer_joint_4", 0, 16, {-0.38200000001915901, -0.34500000001199799, 0.0069999999999999498}, {0, 0, -2.0811788083476301}, {0, 0, 1}, -1000000000, 1000000000, true},
  {"wheel_spin_joint_4", 16, 20, {0, 0, -0.037999999999999999}, {1.5707963267949001, 0.62136938812208797, 3.14159265358979}, {0, 0, 1}, -1000000000, 1000000000, true},
  {"wheel_steer_joint_3", 0, 17, {0.38200000000373802, -0.34499999999259201, 0.0070000000000000496}, {0, 0, -2.1495059616529599}, {0, 0, 1}, -1000000000, 1000000000, true},
  {"wheel_spin_joint_3", 17, 21, {0, 0, -0.037999999999999798}, {-1.5707963267949001, -0.089502307333640202, 0}, {0, 0, 1}, -1000000000, 1000000000, true},
};
static const Closure closures[]={
  {6, 13, {{-1.5659149801937383e-15,-1,1.6927239982677534e-15,-0.038999999999994123},{1.7469671680635036e-15,1.6927239982677503e-15,1,8.3266726846886741e-17},{-1,1.5900052274282196e-15,1.7697936951533357e-15,3.1641356201816961e-15},{0,0,0,1}}, {{4.6095123394717707e-16,1.9853960872069182e-15,1,-0.23999999999184077},{1.9580556208461386e-15,1,-1.985396087206919e-15,-3.382849556032852e-13},{-1.0000000000000002,2.0419937228090986e-15,6.8732624614380725e-16,-8.0393747214912992e-12},{0,0,0,1}}},
  {9, 13, {{-2.884384185400706e-16,-1.0000000000000002,-2.7649454847422808e-16,-0.038999999999994456},{2.0609856598002576e-15,-2.7649454847422882e-16,1,-2.7755575615628914e-17},{-1.0000000000000002,4.1296319664965609e-16,2.0972586914626518e-15,2.5393576130738893e-13},{0,0,0,1}}, {{7.7496972568393047e-16,4.3933116080565675e-17,1,0.23999999999181745},{7.3200803501855607e-18,1.0000000000000002,-4.3933116080565767e-17,-3.3834046675451646e-13},{-1.0000000000000002,-7.3200803501855607e-18,1.014791242453124e-15,-7.7887696292577857e-12},{0,0,0,1}}},
  {12, 13, {{2.3782985932373639e-15,1,4.8159341644738205e-18,-0.039000000000000784},{-8.4856516848913219e-17,-4.8159341644738205e-18,-1,-1.3877787807814457e-17},{-1,2.3782985932373635e-15,-4.7260193978878931e-17,7.9614488411744145e-15},{0,0,0,1}}, {{1,-1.3810940508695481e-15,1.9058752616809985e-15,-3.940896680356318e-14},{-1.3810940508695509e-15,-1.0000000000000002,1.4267500413837815e-15,2.7755575615628914e-16},{1.9773070359600038e-15,-1.4242458951980707e-15,-1,-0.23999999999988558},{0,0,0,1}}},
};
constexpr int NL=sizeof(links)/sizeof(links[0]), NJ=sizeof(joints)/sizeof(joints[0]), NC=sizeof(closures)/sizeof(closures[0]);
constexpr int motor[4]={0,3,9,6}; // Preserve the supplied real-world numbering.
constexpr int input0=0,input1=3;
Matrix4d pose(const std::array<double,3>& xyz,const std::array<double,3>& r){Matrix4d t=Matrix4d::Identity();t.block<3,3>(0,0)=(AngleAxisd(r[2],Vector3d::UnitZ())*AngleAxisd(r[1],Vector3d::UnitY())*AngleAxisd(r[0],Vector3d::UnitX())).toRotationMatrix();t.block<3,1>(0,3)=Vector3d(xyz[0],xyz[1],xyz[2]);return t;}
std::vector<Matrix4d> fk(const VectorXd& q){std::vector<Matrix4d> T(NL,Matrix4d::Identity());std::vector<bool> done(NJ,false);int left=NJ;while(left){bool progress=false;for(int k=0;k<NJ;k++){if(done[k])continue;const auto& j=joints[k];Matrix4d origin=pose(j.xyz,j.rpy);Vector3d a(j.axis[0],j.axis[1],j.axis[2]);a.normalize();Matrix4d rot=Matrix4d::Identity();rot.block<3,3>(0,0)=AngleAxisd(q[k],a).toRotationMatrix();T[j.child]=T[j.parent]*origin*rot;done[k]=true;left--;progress=true;}if(!progress)throw std::runtime_error("URDF tree invalid");}return T;}
VectorXd residual(const VectorXd& q){auto T=fk(q);VectorXd r(6*NC);for(int c=0;c<NC;c++){Matrix4d A=T[closures[c].parent],B=T[closures[c].child];for(int i=0;i<4;i++)for(int k=0;k<4;k++){A(i,k)=T[closures[c].parent](i,0)*closures[c].A[0][k]+T[closures[c].parent](i,1)*closures[c].A[1][k]+T[closures[c].parent](i,2)*closures[c].A[2][k]+T[closures[c].parent](i,3)*closures[c].A[3][k];B(i,k)=T[closures[c].child](i,0)*closures[c].B[0][k]+T[closures[c].child](i,1)*closures[c].B[1][k]+T[closures[c].child](i,2)*closures[c].B[2][k]+T[closures[c].child](i,3)*closures[c].B[3][k];}Vector3d d=A.block<3,1>(0,3)-B.block<3,1>(0,3),zA=A.block<3,1>(0,2),zB=B.block<3,1>(0,2);r.segment<3>(6*c)=1000*d;r.segment<3>(6*c+3)=100*zA.cross(zB);}return r;}
double potential(const VectorXd& q){auto T=fk(q);double U=0;for(int i=0;i<NL;i++){Vector3d c(links[i].com[0],links[i].com[1],links[i].com[2]);const Matrix4d linkPose=T[i]*pose({0,0,0},links[i].rpy);Vector3d world=linkPose.block<3,3>(0,0)*c+linkPose.block<3,1>(0,3);U+=links[i].mass*9.80665*world.z();}return U;}
bool solveClosureAt(VectorXd& q,const std::vector<int>& free,double target0,double target1,double& err){
  q[input0]=target0;q[input1]=target1;double lambda=1e-2;
  for(int it=0;it<150;it++){
    VectorXd r=residual(q);double oldNorm=r.norm();MatrixXd J(r.size(),free.size());double eps=1e-6;
    for(int k=0;k<(int)free.size();k++){int i=free[k];double old=q[i];double probe=std::min(joints[i].hi,old+eps);if(probe==old)probe=std::max(joints[i].lo,old-eps);q[i]=probe;J.col(k)=(residual(q)-r)/(probe-old);q[i]=old;}
    MatrixXd H=J.transpose()*J+lambda*MatrixXd::Identity(free.size(),free.size());VectorXd step=H.ldlt().solve(-J.transpose()*r);VectorXd previous=q;
    for(int k=0;k<(int)free.size();k++){int i=free[k];q[i]=std::clamp(q[i]+step[k],joints[i].lo,joints[i].hi);}
    double newNorm=residual(q).norm();if(newNorm<oldNorm){lambda=std::max(1e-9,lambda*.4);if(newNorm<1e-7)break;}else{q=previous;lambda=std::min(1e10,lambda*8);if(lambda>=1e10)break;}
  }
  err=residual(q).norm();return std::isfinite(err)&&err<=0.05;
}
bool solveClosureContinuation(VectorXd& q,const std::vector<int>& free,double targetAdeg,double targetBdeg,double& err,int& steps,double& failedAdeg,double& failedBdeg){
  // Start at the URDF zero pose and track the closed branch in <=1 degree input increments.
  steps=std::max(1,(int)std::ceil(std::max(std::abs(targetAdeg),std::abs(targetBdeg))));
  for(int s=0;s<=steps;s++){double f=(double)s/steps;double aDeg=targetAdeg*f,bDeg=targetBdeg*f;if(!solveClosureAt(q,free,aDeg*M_PI/180.0,bDeg*M_PI/180.0,err)){failedAdeg=aDeg;failedBdeg=bDeg;return false;}}
  return true;
}
namespace fourarm2 {
std::array<double, 4> solve(double upperArmJoint1Deg,
                            double upperArmJoint2Deg,
                            double upperArmJoint3ReferenceDeg,
                            double upperArmJoint4ReferenceDeg,
                            int* errorCode,
                            bool diagnostics)
{
    constexpr int kSuccess = 0;
    constexpr int kComputationError = 1;
    constexpr int kInvalidInput = 2;
    constexpr int kClosureNotFound = 3;
    constexpr int kUnexpectedDof = 4;
    std::array<double, 4> output{};
    auto report = [&](int code, const char* status, double residual = 0.0) {
        if (errorCode != nullptr) {
            *errorCode = code;
        }
        if (diagnostics) {
            std::cerr << "get_tor_by_angle2 status=" << status << " (" << code << ')';
            if (code == kClosureNotFound) {
                std::cerr << ", closure residual=" << residual;
            }
            std::cerr << '\n';
        }
    };

    try {
        const double a = upperArmJoint1Deg;
        const double b = upperArmJoint2Deg;

        const double c = upperArmJoint3ReferenceDeg;
        const double d = upperArmJoint4ReferenceDeg;
        if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || !std::isfinite(d)
            || a < -14.0 || a > 85.0 || b < -14.0 || b > 85.0
            || c < -14.0 || c > 85.0 || d < -14.0 || d > 85.0) {
            report(kInvalidInput, "INVALID_INPUT");
            return output;
        }

        std::vector<int> free;
        for (int i = 0; i < NJ; ++i) {
            if (i != input0 && i != input1 && !joints[i].continuous) free.push_back(i);
        }

        // Serialize this solver and retain the last closed branch for warm starts.
        static std::mutex cacheMutex;
        static VectorXd cachedQ;
        static bool cacheValid = false;
        std::lock_guard<std::mutex> cacheLock(cacheMutex);

        VectorXd q = VectorXd::Zero(NJ);
        double err = 0.0;
        bool closureSolved = false;
        if (cacheValid) {
            q = cachedQ;
            closureSolved = solveClosureAt(
                q, free, a * M_PI / 180.0, b * M_PI / 180.0, err);
            if (closureSolved) {
                double maxDelta = 0.0;
                for (int i : free) maxDelta = std::max(maxDelta, std::abs(q[i] - cachedQ[i]));
                closureSolved = maxDelta <= 15.0 * M_PI / 180.0;
            }
        }
        if (!closureSolved) {
            q.setZero();
            int steps = 0;
            double failedA = 0.0, failedB = 0.0;
            closureSolved = solveClosureContinuation(
                q, free, a, b, err, steps, failedA, failedB);
        }
        if (!closureSolved) {
            report(kClosureNotFound, "CLOSURE_NOT_FOUND", err);
            return output;
        }

        if (diagnostics) {
            std::cerr << std::fixed << std::setprecision(5)
                      << "reference joint_3=" << c << " deg, prediction="
                      << q[motor[2]] * 180.0 / M_PI << " deg, delta="
                      << c - q[motor[2]] * 180.0 / M_PI << " deg\n"
                      << "reference joint_4=" << d << " deg, prediction="
                      << q[motor[3]] * 180.0 / M_PI << " deg, delta="
                      << d - q[motor[3]] * 180.0 / M_PI << " deg\n";
        }

        VectorXd grad(NJ);
        const double potentialAtQ = potential(q);
        double eps = 1e-6;
        for (int i = 0; i < NJ; i++) {
            if (joints[i].continuous) {
                grad[i] = 0;
                continue;
            }

            double old = q[i];
            const double baseEnergy = potentialAtQ;
            double probe = std::min(joints[i].hi, old + eps);
            if (probe == old) {
                probe = std::max(joints[i].lo, old - eps);
            }
            q[i] = probe;
            grad[i] = (potential(q) - baseEnergy) / (probe - old);
            q[i] = old;
        } // finite-difference gravity gradient

        std::vector<int> active;
        for (int i = 0; i < NJ; i++) {
            if (!joints[i].continuous) {
                active.push_back(i);
            }
        }

        MatrixXd Jc(6 * NC, active.size());
        VectorXd r0 = residual(q);
        for (int k = 0; k < static_cast<int>(active.size()); k++) {
            int i = active[k];
            double old = q[i];
            double probe = std::min(joints[i].hi, old + eps);
            if (probe == old) {
                probe = std::max(joints[i].lo, old - eps);
            }
            q[i] = probe;
            Jc.col(k) = (residual(q) - r0) / (probe - old);
            q[i] = old;
        }

        MatrixXd H = Jc.transpose() * Jc;
        SelfAdjointEigenSolver<MatrixXd> es(H);
        if (es.info() != Success) {
            throw std::runtime_error("eigen solve failed");
        }

        double mx = es.eigenvalues().cwiseAbs().maxCoeff();
        std::vector<int> ids;
        for (int i = 0; i < es.eigenvalues().size(); i++) {
            if (std::abs(es.eigenvalues()[i]) < std::max(1e-8, mx * 1e-8)) {
                ids.push_back(i);
            }
        }
        if (ids.empty()) {
            report(kUnexpectedDof, "UNEXPECTED_DOF");
            return output;
        }

        const int dof = static_cast<int>(ids.size());
        MatrixXd B(dof, 4);
        VectorXd g(dof);
        for (int d = 0; d < dof; d++) {
            int col = ids[d];
            g[d] = 0;
            for (int k = 0; k < static_cast<int>(active.size()); k++) {
                g[d] += es.eigenvectors()(k, col) * grad[active[k]];
            }
            for (int k = 0; k < 4; k++) {
                auto it = std::find(active.begin(), active.end(), motor[k]);
                if (it == active.end()) {
                    throw std::runtime_error("motor coordinate missing");
                }
                B(d, k) = es.eigenvectors()(std::distance(active.begin(), it), col);
            }
        }

        MatrixXd gram = B * B.transpose();
        SelfAdjointEigenSolver<MatrixXd> allocationSolver(gram);
        if (allocationSolver.info() != Success) {
            throw std::runtime_error("motor allocation solve failed");
        }
        const double gramMax = allocationSolver.eigenvalues().cwiseAbs().maxCoeff();
        VectorXd projected = VectorXd::Zero(dof);
        for (int k = 0; k < dof; ++k) {
            const double value = allocationSolver.eigenvalues()[k];
            if (value > std::max(1e-12, gramMax * 1e-10)) {
                projected += allocationSolver.eigenvectors().col(k)
                           * (allocationSolver.eigenvectors().col(k).dot(-g) / value);
            }
        }
        const Vector4d tau = B.transpose() * projected;
        // Motor wiring mapping: swap channels 3 and 4, then reverse direction.
        output[0] = -FOURARM_TORQUE_SCALE*tau[0];
        output[1] = -FOURARM_TORQUE_SCALE*tau[1];
        output[2] = -FOURARM_TORQUE_SCALE*tau[3];
        output[3] = -FOURARM_TORQUE_SCALE*tau[2];

        cachedQ = q;
        cacheValid = true;
        report(kSuccess, "OK");
        if (diagnostics) {
            std::cerr << std::fixed << std::setprecision(5)
                      << "closure residual metric=" << err << "\n";
        }
        return output;
    } catch (const std::exception& e) {
        report(kComputationError, "COMPUTATION_ERROR");
        if (diagnostics) {
            std::cerr << e.what() << '\n';
        }
        return output;
    }
}

} // namespace fourarm2
