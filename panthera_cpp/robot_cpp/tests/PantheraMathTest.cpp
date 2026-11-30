#include "panthera/Panthera.hpp"
#include <iostream>
#include <filesystem>
#include <fstream>
#include <limits>

using panthera::Panthera;
void check(bool ok,const char* message) {if(!ok)throw std::runtime_error(message);}
template<class F> void rejects(F f,const char* message) {bool thrown=false;try{f();}catch(const std::exception&){thrown=true;}check(thrown,message);}
void verify(const std::string& config) {
    Panthera robot(config,Panthera::ConnectionMode::ModelOnly);
    check(!robot.isHardwareConnected()&&robot.isModelLoaded(),"ModelOnly initialization");
    int n=robot.getMotorCount();check(n==6,"six joints");
    std::vector<double> q{.2,.8,.9,-.2,.1,.2},v{.1,-.2,.15,.07,-.05,.03},a{.2,.1,-.1,.05,.04,.02};
    auto fk=robot.forwardKinematics(q);auto J=robot.getJacobian(q);
    for(int i=0;i<n;++i) {
        auto plus=q,minus=q;plus[i]+=1e-6;minus[i]-=1e-6;
        auto f1=robot.forwardKinematics(plus),f0=robot.forwardKinematics(minus);
        check(((f1.position-f0.position)/2e-6-J.col(i).head<3>()).norm()<1e-6,"Jacobian translation finite difference");
        check((pinocchio::log3(f1.rotation*f0.rotation.transpose())/2e-6-J.col(i).tail<3>()).norm()<1e-6,"Jacobian rotation finite difference");
    }
    check(std::isfinite(robot.getManipulability(q)),"finite manipulability");
    auto pinv=Panthera::computeDampedPseudoinverse(J,.01);
    check(pinv.rows()==6&&pinv.cols()==6&&pinv.allFinite(),"damped inverse");
    auto seed=q;seed[0]+=.05;seed[1]-=.05;
    auto ik=robot.inverseKinematics(fk.position,&fk.rotation,seed,1000,1e-5);
    check(ik.size()==6,"pose IK converges");
    auto ikfk=robot.forwardKinematics(ik);
    check((ikfk.position-fk.position).norm()<1e-5&&(ikfk.rotation-fk.rotation).norm()<3e-5,"pose IK accuracy");
    auto positionOnly=robot.inverseKinematics(fk.position,nullptr,q,1000,1e-6);
    check(positionOnly.size()==6,"position-only IK");
    for(int i=0;i<n;i++)check(std::abs(positionOnly[i]-q[i])<1e-10,"position-only IK does not constrain rotation");
    auto mass=robot.getMassMatrix(q);check((mass-mass.transpose()).norm()<1e-10,"mass symmetry");
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(mass);check(eigen.eigenvalues().minCoeff()>0,"positive definite mass");
    auto inertia=robot.getInertiaTerms(q,a),c=robot.getCoriolisVector(q,v),g=robot.getGravity(q),tau=robot.getDynamics(q,v,a);
    for(int i=0;i<n;i++)check(std::abs(tau[i]-inertia[i]-c[i]-g[i])<1e-8,"RNEA = M*a + C*v + G");
    // Reference Pinocchio projection: catches accidental first-six indexing for reordered joint names.
    auto cfg=YAML::LoadFile(config);auto path=std::filesystem::path(config).parent_path()/cfg["urdf"]["file_path"].as<std::string>();
    pinocchio::Model model;pinocchio::urdf::buildModel(path.string(),model);pinocchio::Data data(model);
    Eigen::VectorXd qp=Eigen::VectorXd::Zero(model.nq);std::vector<int> ids;
    for(int i=0;i<n;i++){auto id=model.getJointId(cfg["kinematics"]["joint_names"][i].as<std::string>());ids.push_back(id);qp[model.joints[id].idx_q()]=q[i];}
    auto refg=pinocchio::computeGeneralizedGravity(model,data,qp);
    for(int i=0;i<n;i++)check(std::abs(g[i]-refg[model.joints[ids[i]].idx_v()])<1e-9,"gravity index projection");
    auto friction=robot.getFrictionCompensation({.2},{.06},{0},.15);check(friction.size()==1&&std::abs(friction[0]-.06)<1e-12,"scalar gripper friction");
    auto rotation=Panthera::rotationMatrixFromEuler(.1,-.2,.3);auto euler=Panthera::rotationMatrixToEuler(rotation);
    check(std::abs(euler[0]-.1*180/M_PI)<1e-9,"Euler conversion units");
    auto end=q;end[0]+=.01;auto endfk=robot.forwardKinematics(end);
    auto cart=robot.computeCartesianPath({{fk.position,fk.rotation},{endfk.position,endfk.rotation}},false,q);
    check(cart.fraction==1&&cart.positions.size()>=2,"Cartesian path completes");
    check((robot.forwardKinematics(cart.positions.back()).position-endfk.position).norm()<1e-4,"Cartesian end point");
    auto times=robot.computeTimeParameterization({q,end},2);
    auto spline=robot.smoothTrajectorySpline({q,end},times);
    check(spline.timestamps.front()==0&&spline.timestamps.back()==2,"spline endpoints included");
    check(std::abs(spline.positions.front()[0]-q[0])<1e-10&&std::abs(spline.positions.back()[0]-end[0])<1e-10,"spline endpoint positions");
    check(std::abs(spline.velocities.front()[0])<1e-10&&std::abs(spline.velocities.back()[0])<1e-10,"clamped spline velocities");
    check(std::abs(spline.positions[spline.positions.size()/2][0]-(q[0]+end[0])/2)<1e-5,"spline midpoint");
    robot.validateTrajectory(spline);
    std::vector<std::vector<double>> dense;
    for(int i=0;i<=100;++i){auto point=q;point[0]+=.1*i/100;dense.push_back(point);}
    auto denseTimes=robot.computeTimeParameterization(dense,2);
    check(std::abs(denseTimes.back()-2)<1e-10,"dense path retains requested duration");
    robot.validateTrajectory(robot.smoothTrajectorySpline(dense,denseTimes));
    auto automatic=robot.computeTimeParameterization(dense);
    check(automatic.back()<3,"dense path does not accumulate stop/start delays");
    robot.validateTrajectory(robot.smoothTrajectorySpline(dense,automatic));
    auto excessive=spline;excessive.velocities[1][0]=100;
    rejects([&]{robot.validateTrajectory(excessive);},"excessive sample velocity rejected");
    check(robot.inverseKinematics(Eigen::Vector3d(100,100,100),nullptr,q,20,1e-4,.01,true,false).empty(),"unreachable IK returns empty");
    auto partial=robot.computeCartesianPath({{fk.position,fk.rotation},{fk.position+Eigen::Vector3d(0,0,2),fk.rotation}},false,q);
    check(partial.fraction>=0&&partial.fraction<1&&!partial.positions.empty(),"partial path preserves reached points");
    rejects([&]{robot.getCurrentPos();},"offline state rejected");
    rejects([&]{robot.posVelMaxTorque(q,v);},"offline control rejected");
    rejects([&]{robot.getGravity({1,2});},"short joint vector rejected");
    rejects([&]{robot.getFrictionCompensation({.1,.2},{.1},{.1});},"friction mismatch rejected");
    rejects([&]{robot.computeTimeParameterization({q,end},.00001);},"impossible duration rejected");
    rejects([&]{robot.smoothTrajectorySpline({q,end},{0,0});},"duplicate timestamps rejected");
    rejects([&]{robot.computeCartesianPath({{fk.position,fk.rotation},{endfk.position,endfk.rotation}},true,q);},"unsupported collision checking rejected");
    std::vector<double> po,ve,ac;
    rejects([&]{Panthera::septicInterpolation(q,end,0,0,po,ve,ac);},"zero duration rejected");
    rejects([&]{Panthera::clipTorque({1,2},{1});},"torque dimensions rejected");
    rejects([&]{auto bad=q;bad[0]=std::numeric_limits<double>::quiet_NaN();robot.forwardKinematics(bad);},"NaN rejected");
    std::cout<<"PASS: "<<config<<" (FK/Jacobian/IK/dynamics/Cartesian/spline/validation)\n";
}
int main(int argc,char** argv) {
    try {check(argc>=2,"Pass a config path");verify(argv[1]);if(argc>2)verify(argv[2]);return 0;}
    catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
