#include "panthera_c_api.h"
#include "example_com_options.hpp"
#include "../../panthera_cpp/motor_cpp/src/hardware/serial_port_utils.hpp"
#include "panthera/third_party/json.hpp"
#include "panthera/TrajectoryStudio.hpp"
#include "panthera/Panthera.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <mutex>
#include <regex>
#include <stdexcept>

namespace {
thread_local std::string last_error;
thread_local std::string json_result;
std::map<uint64_t,std::unique_ptr<hightorque_robot::robot>> motor_robots;
std::mutex gate;
std::map<uint64_t, std::unique_ptr<panthera::Panthera>> robots;
uint64_t next_handle = 1;
template<class F> int boundary(F operation) noexcept {
    try { std::lock_guard<std::mutex> lock(gate); last_error.clear(); operation(); return 0; }
    catch (const std::exception& e) { last_error = e.what(); return -1; }
    catch (...) { last_error = "Unknown native exception"; return -2; }
}
void require(bool ok, const char* text) { if (!ok) throw std::invalid_argument(text); }
panthera::Panthera& robot(uint64_t handle) {
    auto it = robots.find(handle);
    require(it != robots.end(), "Invalid or closed robot handle");
    return *it->second;
}
void inputs(const double* p, int length, int expected) {
    require(length == expected && (expected == 0 || p), "Incorrect input length");
    for (int i=0; i<length; ++i) require(std::isfinite(p[i]), "Input contains NaN or infinity");
}
std::vector<double> vec(const double* p, int offset=0) { return {p+offset, p+offset+6}; }
void output(const std::vector<double>& values, double* p, int capacity) {
    require(p && capacity >= static_cast<int>(values.size()), "Output buffer too small");
    std::copy(values.begin(), values.end(), p);
}
void validate_config(const std::string& path) {
    auto config=YAML::LoadFile(path);
    require(config["kinematics"]["joint_names"].size()==6, "This bridge supports six joints plus a gripper");
    auto dir=std::filesystem::u8path(path).parent_path();
    auto motors=YAML::LoadFile((dir / config["robot"]["param_file"].as<std::string>()).u8string());
    auto ports=motors["robot"]["Serial_Ports"];
    require(ports && ports.size()>0, "Configure Serial_Ports before connecting");
    for (auto port: ports) require(std::regex_match(port.as<std::string>(), std::regex("COM[1-9][0-9]*", std::regex::icase)), "Set Serial_Ports to a real COM port, e.g. [COM5], in motor_param YAML");
    int count=0;
    for (auto board: motors["robot"]["CANboard"])
        for (auto port: board.second["CANport"]) count += port.second["motor"].size();
    require(count==7, "Current C++ Panthera requires six joints plus a gripper (7 configured motors)");
    int timeout=motors["robot"]["motor_timeout_ms"].as<int>(0);
    require(timeout>=0 && timeout<=32760, "Invalid motor_timeout_ms");
    for (auto key: {"lower", "upper"})
        require(config["robot"]["joint_limits"][key].size()==6, "Expected six joint limits");
    require(config["robot"]["max_torque"].size()==6, "Expected six max_torque values");
    require(config["robot"]["velocity_limits"].size()==6, "Expected six velocity_limits values");
    require(std::filesystem::exists(dir / config["urdf"]["file_path"].as<std::string>()), "URDF file is missing");
}
}
int pt_abi_version() { return 1; }
int pt_config_with_com(const char* source, const char* ports, const char* directory) {
    return boundary([&] {
        require(source && ports && directory, "Null COM configuration argument");
        const auto folder = std::filesystem::absolute(std::filesystem::u8path(directory));
        require(std::filesystem::is_directory(folder) && std::filesystem::is_empty(folder),
                "COM configuration output must be an existing empty directory");
        std::vector<std::string> selected;
        if (std::string(ports) == "AUTO") {
            const auto configPath = std::filesystem::absolute(std::filesystem::u8path(source));
            auto root = YAML::LoadFile(configPath.u8string());
            auto motor = root["robot"]["param_file"]
                ? YAML::LoadFile((configPath.parent_path() / root["robot"]["param_file"].as<std::string>()).u8string()) : root;
            const auto robot = motor["robot"];
            const bool special = robot["board_special_flag"].as<bool>(false);
            size_t count = 0;
            for (const auto& board : robot["CANboard"])
                count += board.second["CANport_num"].as<size_t>();
            require(count > 0, "No configured CAN ports");
            std::vector<std::pair<std::string, std::string>> found;
            for (const auto& port : serial::list_ports())
                if (hightorque_robot::detail::is_supported_board(port.hardware_id, special))
                    found.emplace_back(port.port, port.hardware_id);
            selected = hightorque_robot::detail::ports_by_usb_interface(found);
            require(selected.size() >= count, "Automatic COM detection found too few communication-board ports; connect the board or specify --com");
            selected.resize(count);
            std::cout << "Automatic COM selection:";
            for (const auto& port : selected) std::cout << ' ' << port;
            std::cout << std::endl;
        } else selected = panthera_example::parsePorts(ports);
        panthera_example::writeConfig(source, selected,
                                     folder / "config.yaml", folder / "motor.yaml");
    });
}
static std::map<uint64_t,std::unique_ptr<panthera::TrajectoryStudio>> studios;
int pt_studio_open(const char* config,const char* directory,int simulate,int execute,uint64_t* h){return boundary([&]{require(config&&directory&&h,"Invalid studio arguments");*h=0;auto s=std::make_unique<panthera::TrajectoryStudio>(config,directory,simulate!=0,execute!=0);*h=next_handle++;studios.emplace(*h,std::move(s));});}
int pt_studio_request(uint64_t h,const char* request,const char** response){return boundary([&]{require(request&&response,"Null request/response");json_result=studios.at(h)->request(request);*response=json_result.c_str();});}
int pt_studio_close(uint64_t h){return boundary([&]{require(studios.erase(h)==1,"Invalid studio handle");});}
const char* pt_last_error() { return last_error.c_str(); }
int pt_open(const char* config, uint64_t* handle) { return boundary([&] {
    require(config && handle, "Null config/handle"); *handle=0;
    std::string path(config); validate_config(path);
    auto instance=std::make_unique<panthera::Panthera>(path);
    require(instance->getMotorCount()==6 && instance->isModelLoaded(), "Robot/model initialization failed");
    *handle=next_handle++; robots.emplace(*handle, std::move(instance));
}); }
int pt_close(uint64_t handle) { return boundary([&] { require(robots.erase(handle)==1, "Invalid or closed robot handle"); }); }
int pt_state(uint64_t handle, double* values, int capacity) { return boundary([&] {
    require(values && capacity>=35, "State buffer must hold 35 doubles");
    auto& r=robot(handle);
    r.send_get_motor_state_cmd();
    // SDK receives asynchronously. Snapshot values are the latest cached feedback.
    auto states=r.getCurrentState(); states.push_back(r.getCurrentStateGripper());
    require(states.size()==7, "Unexpected motor count");
    for (int i=0;i<7;++i) {
        require(states[i], "Missing motor state");
        values[5*i]=states[i]->position; values[5*i+1]=states[i]->velocity;
        values[5*i+2]=states[i]->torque; values[5*i+3]=states[i]->mode; values[5*i+4]=states[i]->fault;
    }
}); }
int pt_control(uint64_t handle,int kind,const double* p,int length,double scalar) { return boundary([&] {
    auto& r=robot(handle); bool ok=true;
    switch(kind) {
    case 0: inputs(p,length,0); r.set_stop(); break;
    case 1: inputs(p,length,0); r.set_reset_zero(); break;
    case 2: inputs(p,length,18); ok=r.posVelMaxTorque(vec(p),vec(p,6),vec(p,12)); break;
    case 3: inputs(p,length,6); ok=r.jointVel(vec(p)); break;
    case 4: inputs(p,length,30); ok=r.posVelTorqueKpKd(vec(p),vec(p,6),vec(p,12),vec(p,18),vec(p,24)); break;
    case 5: inputs(p,length,12); require(std::isfinite(scalar)&&scalar>0,"Duration must be positive"); ok=r.jointsSyncArrival(vec(p),scalar,vec(p,6)); break;
    case 6: inputs(p,length,3); ok=r.gripperControl(p[0],p[1],p[2]); break;
    case 7: inputs(p,length,5); ok=r.gripperControlMIT(p[0],p[1],p[2],p[3],p[4]); break;
    default: throw std::invalid_argument("Unknown control command");
    }
    require(ok,"SDK rejected command (limits or invalid parameters)");
}); }
int pt_math(uint64_t handle,int kind,const double* p,int length,double* result,int capacity) { return boundary([&] {
    auto& r=robot(handle);
    switch(kind) {
    case 0: { inputs(p,length,6); require(result&&capacity>=16,"FK buffer too small"); auto fk=r.forwardKinematics(vec(p));
        for(int row=0;row<4;++row) for(int col=0;col<4;++col) result[row*4+col]=fk.transform(row,col); break; }
    case 1: { inputs(p,length,22); require(result&&capacity>=6,"IK buffer too small");
        Eigen::Vector3d pos(p[3],p[7],p[11]); Eigen::Matrix3d rot;
        for(int row=0;row<3;++row) for(int col=0;col<3;++col) rot(row,col)=p[row*4+col];
        auto q=r.inverseKinematics(pos,&rot,vec(p,16)); require(q.size()==6,"IK failed to converge"); output(q,result,capacity); break; }
    case 2: inputs(p,length,6); output(r.getGravity(vec(p)),result,capacity); break;
    case 3: inputs(p,length,19); require(p[18]>0,"Friction threshold must be positive"); output(r.getFrictionCompensation(vec(p),vec(p,6),vec(p,12),p[18]),result,capacity); break;
    case 4: { inputs(p,length,0); std::vector<double> low,high; r.getJointLimits(low,high); low.insert(low.end(),high.begin(),high.end()); output(low,result,capacity); break; }
    case 5: { inputs(p,length,9); auto q=r.inverseKinematics(Eigen::Vector3d(p[0],p[1],p[2]),nullptr,vec(p,3),1000,1e-4); require(q.size()==6,"Position-only IK failed to converge"); output(q,result,capacity); break; }
    case 6: { inputs(p,length,6); require(result&&capacity>=36,"Jacobian output capacity");auto J=r.getJacobian(vec(p));for(int i=0;i<6;i++)for(int j=0;j<6;j++)result[i*6+j]=J(i,j);break; }
    case 7: inputs(p,length,6);require(result&&capacity>=1,"Manipulability capacity");result[0]=r.getManipulability(vec(p));break;
    case 8: { inputs(p,length,13);auto J=r.getJacobian(vec(p));Eigen::Map<const Eigen::Matrix<double,6,1>> twist(p+6);Eigen::VectorXd v=panthera::Panthera::computeDampedPseudoinverse(J,p[12])*twist;output({v.data(),v.data()+v.size()},result,capacity);break; }
    default: throw std::invalid_argument("Unknown math command");
    }
}); }
int pt_interpolate(int order,const double* start,const double* end,const double* v0,const double* v1,int count,double duration,double time,double* result,int capacity) {
    return boundary([&] {
        require(count==6,"Interpolation requires six joints"); inputs(start,count,6); inputs(end,count,6);
        inputs(v0,count,6); inputs(v1,count,6); require(result&&capacity>=18,"Interpolation output needs 18 doubles");
        require(std::isfinite(duration)&&duration>0&&std::isfinite(time)&&time>=0&&time<=duration,"Invalid interpolation time/duration");
        std::vector<double> p,v,a;
        if(order==5) panthera::Panthera::quinticInterpolation(vec(start),vec(end),duration,time,p,v,a);
        else if(order==7) panthera::Panthera::septicInterpolation(vec(start),vec(end),duration,time,p,v,a);
        else if(order==8) panthera::Panthera::septicInterpolationWithVelocity(vec(start),vec(end),vec(v0),vec(v1),duration,time,p,v,a);
        else throw std::invalid_argument("Unknown interpolation order");
        p.insert(p.end(),v.begin(),v.end()); p.insert(p.end(),a.begin(),a.end()); output(p,result,capacity);
    });
}

int pt_open_model(const char* config,uint64_t* handle) { return boundary([&]{
    require(config&&handle,"Missing config/handle");*handle=0;
    auto r=std::make_unique<panthera::Panthera>(config,panthera::Panthera::ConnectionMode::ModelOnly);
    *handle=next_handle++;robots.emplace(*handle,std::move(r));
}); }
int pt_plan(uint64_t h,const double* poses,int count,const double* seed,double duration,int smooth,const char** json) { return boundary([&]{
    require(count>=2&&count<=10000&&json,"Invalid plan arguments");inputs(poses,count*16,count*16);inputs(seed,6,6);
    std::vector<panthera::Panthera::CartesianPose> waypoints;
    for(int i=0;i<count;i++){auto p=poses+i*16;panthera::Panthera::CartesianPose pose;pose.position=Eigen::Vector3d(p[3],p[7],p[11]);for(int a=0;a<3;a++)for(int b=0;b<3;b++)pose.rotation(a,b)=p[a*4+b];waypoints.push_back(pose);}
    auto& r=robot(h);auto path=r.computeCartesianPath(waypoints,false,vec(seed));
    require(path.fraction==1,"Cartesian path incomplete; no commands were sent");
    auto times=r.computeTimeParameterization(path.positions,duration);
    auto t=r.smoothTrajectorySpline(path.positions,times);
    require(smooth==1,"Only clamped spline plans are exposed through this API");r.validateTrajectory(t);
    json_result=nlohmann::json{{"Positions",t.positions},{"Velocities",t.velocities},{"Accelerations",t.accelerations},{"Timestamps",t.timestamps}}.dump();*json=json_result.c_str();
}); }
int pt_motor_open(const char* config,uint64_t* handle,int* count) {return boundary([&]{
    require(config&&handle&&count,"Missing motor open arguments");*handle=0;
    auto c=YAML::LoadFile(config);auto dir=std::filesystem::u8path(config).parent_path();
    auto path=c["robot"]["param_file"]?dir/c["robot"]["param_file"].as<std::string>():std::filesystem::u8path(config);
    auto m=YAML::LoadFile(path.u8string());auto ports=m["robot"]["Serial_Ports"];require(ports&&ports.size()>0,"Configure motor Serial_Ports explicitly");
    for(auto port:ports)require(std::regex_match(port.as<std::string>(),std::regex("COM[1-9][0-9]*",std::regex::icase)),"Invalid motor COM port");
    auto r=std::make_unique<hightorque_robot::robot>(config);*count=static_cast<int>(r->Motors.size());require(*count>0,"No motors configured");*handle=next_handle++;motor_robots.emplace(*handle,std::move(r));
});}
int pt_motor_close(uint64_t h){return boundary([&]{require(motor_robots.erase(h)==1,"Invalid motor handle");});}
int pt_motor_info(uint64_t h,const char** json){return boundary([&]{require(json,"Null output");auto& r=*motor_robots.at(h);nlohmann::json j={{"robot_name",r.robot_params.robot_name},{"motor_count",r.Motors.size()},{"canboards",r.robot_params.CANboard_num},{"timeout_ms",r.motor_timeout_ms},{"motors",nlohmann::json::array()}};for(auto m:r.Motors){auto v=m->get_version();j["motors"].push_back({{"name",m->get_motor_name()},{"type",m->get_motor_type()},{"version",{v->major,v->minor,v->patch}}});}json_result=j.dump();*json=json_result.c_str();});}
int pt_motor_timeout(uint64_t h,int milliseconds){return boundary([&]{require(milliseconds>=0&&milliseconds<=32760,"Invalid timeout");motor_robots.at(h)->set_timeout(static_cast<int16_t>(milliseconds));});}
int pt_motor_state(uint64_t h,double* state,int capacity){return boundary([&]{auto& r=*motor_robots.at(h);require(state&&capacity>=static_cast<int>(r.Motors.size()*5),"Motor state capacity");r.send_get_motor_state_cmd();for(size_t i=0;i<r.Motors.size();i++){auto s=r.Motors[i]->get_current_motor_state();state[5*i]=s->position;state[5*i+1]=s->velocity;state[5*i+2]=s->torque;state[5*i+3]=s->mode;state[5*i+4]=s->fault;}});}
int pt_motor_command(uint64_t h,int index,int kind,const double* p,int length){return boundary([&]{auto& r=*motor_robots.at(h);require(index>=0&&index<static_cast<int>(r.Motors.size()),"Motor index out of range");inputs(p,length,kind==6?3:kind==7?5:1);auto& m=*r.Motors[index];switch(kind){case 1:m.position(p[0]);break;case 2:m.velocity(p[0]);break;case 3:m.torque(p[0]);break;case 4:m.voltage(p[0]);break;case 5:m.current(p[0]);break;case 6:m.pos_vel_MAXtqe(p[0],p[1],p[2]);break;case 7:m.pos_vel_tqe_kp_kd(p[0],p[1],p[2],p[3],p[4]);break;default:throw std::invalid_argument("Unknown motor command");}});}
int pt_motor_system(uint64_t h,int kind){return boundary([&]{auto& r=*motor_robots.at(h);switch(kind){case 0:r.set_stop();break;case 1:r.motor_send_cmd();break;case 2:r.set_reset_zero();break;case 3:r.set_reset();break;case 4:r.set_brake();break;default:throw std::invalid_argument("Unknown motor system command");}});}
