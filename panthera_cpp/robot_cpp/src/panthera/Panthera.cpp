#include "panthera/Panthera.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <thread>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <random>
#include <stdexcept>
#include <limits>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/jacobian.hpp>

namespace panthera
{
namespace {
std::string checkLayout(const std::string& path) {
    auto config=YAML::LoadFile(path);
    if(!config["robot"]["gripper_installed"].as<bool>(true))
        throw std::invalid_argument("C++ gripper removal is not implemented; no serial port was opened");
    return path;
}
void require(bool condition, const char* message) {
    if (!condition) throw std::invalid_argument(message);
}
void checkVector(const std::vector<double>& v, size_t count, const char* message) {
    require(v.size() == count && std::all_of(v.begin(), v.end(), [](double x){return std::isfinite(x);}), message);
}
void positive(double x, const char* message) { require(std::isfinite(x) && x > 0, message); }
void checkRotation(const Eigen::Matrix3d& r) {
    require(r.allFinite() && (r.transpose()*r-Eigen::Matrix3d::Identity()).norm()<1e-6 && std::abs(r.determinant()-1)<1e-6, "Expected a proper rotation matrix");
}
void checkInterpolation(const std::vector<double>& a, const std::vector<double>& b, double duration, double time) {
    require(!a.empty(), "Empty interpolation input"); checkVector(a,a.size(),"Invalid start position");
    checkVector(b,a.size(),"Invalid end position"); positive(duration,"Duration must be positive");
    require(std::isfinite(time),"Invalid interpolation time");
}
}


// ==================== 构造函数和析构函数 ====================

Panthera::Panthera() : Panthera("../robot_param/Follower.yaml") {}
Panthera::Panthera(const std::string& path) : Panthera(path, ConnectionMode::Hardware) {}
Panthera::Panthera(const std::string& path, ConnectionMode mode)
    : hightorque_robot::robot(checkLayout(path), mode == ConnectionMode::Hardware),
      motor_count_(0), gripper_id_(0), model_loaded_(false), tool_offset_(0.14),
      gripper_limit_lower_(0), gripper_limit_upper_(0)
{
    hardware_connected_ = mode == ConnectionMode::Hardware;
    initialize(path);
}

Panthera::~Panthera()
{
}

// ==================== 初始化方法 ====================

void Panthera::initialize(const std::string& path)
{
    config_dir_ = std::filesystem::absolute(path).parent_path().string();
    // 先由关节名称确定数量，避免默认参数在 motor_count_=0 时生成空数组。
    auto config = YAML::LoadFile(path);
    motor_count_ = static_cast<int>(config["kinematics"]["joint_names"].size());
    require(motor_count_ > 0, "Missing kinematics.joint_names");
    // 本版本保留六关节+夹爪通信布局；不静默套用含夹爪质量的模型。
    require(config["robot"]["gripper_installed"].as<bool>(true), "C++ hardware layout currently requires a gripper; gripper removal is not implemented");
    if (hardware_connected_) require(Motors.size() == static_cast<size_t>(motor_count_ + 1), "Motor count must equal configured joints plus gripper");
    gripper_id_ = motor_count_ + 1;
    loadConfig(path);
    loadURDFModel();
    requireModel();
}

void Panthera::loadConfig(const std::string& config_path)
{
    try {
        config_ = YAML::LoadFile(config_path);
        std::cout << "配置文件加载成功: " << config_path << std::endl;

        // 读取关节限位
        if (config_["robot"] && config_["robot"]["joint_limits"]) {
            auto limits = config_["robot"]["joint_limits"];
            joint_limits_lower_ = limits["lower"].as<std::vector<double>>();
            joint_limits_upper_ = limits["upper"].as<std::vector<double>>();

            std::cout << "关节限位加载成功: lower=[";
            for (size_t i = 0; i < joint_limits_lower_.size(); ++i) {
                std::cout << joint_limits_lower_[i];
                if (i < joint_limits_lower_.size() - 1) std::cout << ", ";
            }
            std::cout << "], upper=[";
            for (size_t i = 0; i < joint_limits_upper_.size(); ++i) {
                std::cout << joint_limits_upper_[i];
                if (i < joint_limits_upper_.size() - 1) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
        } else {
            std::cerr << "警告: 配置文件中未找到joint_limits" << std::endl;
        }

        // 读取夹爪限位
        if (config_["robot"] && config_["robot"]["gripper_limits"]) {
            auto gripper_limits = config_["robot"]["gripper_limits"];
            gripper_limit_lower_ = gripper_limits["lower"].as<double>();
            gripper_limit_upper_ = gripper_limits["upper"].as<double>();

            std::cout << "夹爪限位加载成功: lower=" << gripper_limit_lower_
                      << ", upper=" << gripper_limit_upper_ << std::endl;
        } else {
            std::cerr << "警告: 配置文件中未找到gripper_limits" << std::endl;
        }

        // 读取关节名称
        if (config_["kinematics"] && config_["kinematics"]["joint_names"]) {
            joint_names_ = config_["kinematics"]["joint_names"].as<std::vector<std::string>>();
        }

        // 读取最大力矩
        if (config_["robot"] && config_["robot"]["max_torque"]) {
            max_torque_ = config_["robot"]["max_torque"].as<std::vector<double>>();
            std::cout << "最大力矩加载成功: [";
            for (size_t i = 0; i < max_torque_.size(); ++i) {
                std::cout << max_torque_[i];
                if (i < max_torque_.size() - 1) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
        } else {
            std::cerr << "警告: 配置文件中未找到max_torque，使用默认值[10.0] * " << motor_count_ << std::endl;
            max_torque_.assign(motor_count_, 10.0);
        }

        // 读取速度限幅
        if (config_["robot"] && config_["robot"]["velocity_limits"]) {
            velocity_limits_ = config_["robot"]["velocity_limits"].as<std::vector<double>>();
            std::cout << "速度限幅加载成功: [";
            for (size_t i = 0; i < velocity_limits_.size(); ++i) {
                std::cout << velocity_limits_[i];
                if (i < velocity_limits_.size() - 1) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
        } else {
            std::cerr << "警告: 配置文件中未找到velocity_limits，使用默认值[1.0] * " << motor_count_ << std::endl;
            velocity_limits_.assign(motor_count_, 1.0);
        }

        acceleration_limits_ = config_["robot"]["acceleration_limits"].as<std::vector<double>>(std::vector<double>(motor_count_,2.0));
        for (const auto* values : {&max_torque_, &velocity_limits_, &acceleration_limits_}) {
            checkVector(*values,motor_count_,"Invalid motor parameter vector");
            for (double x : *values) positive(x,"Motor limits must be positive");
        }
        if (!joint_limits_lower_.empty() || !joint_limits_upper_.empty()) {
            checkVector(joint_limits_lower_,motor_count_,"Invalid lower limits");
            checkVector(joint_limits_upper_,motor_count_,"Invalid upper limits");
            for (int i=0;i<motor_count_;++i) require(joint_limits_lower_[i]<joint_limits_upper_[i],"Invalid joint limit range");
        }
        auto cart = config_["moveit_cartesian"];
        if (cart) {
            eef_step_=cart["eef_step"].as<double>(0.002);
            jump_threshold_=cart["jump_threshold"].as<double>(1.5);
            resample_dt_=cart["resample_dt"].as<double>(0.01);
        }
        positive(eef_step_,"Invalid eef_step"); positive(jump_threshold_,"Invalid jump_threshold"); positive(resample_dt_,"Invalid resample_dt");
    } catch (const YAML::Exception& e) {
        std::cerr << "配置文件加载失败: " << e.what() << std::endl;
        throw;
    }
}

void Panthera::initializeMembers() { initialize("../robot_param/Follower.yaml"); }

bool Panthera::checkJointLimits(const std::vector<double>& pos)
{
    checkVector(pos,motor_count_,"Invalid joint positions");
    if (joint_limits_lower_.empty() || joint_limits_upper_.empty()) {
        return true; // 如果没有配置限位，直接通过
    }

    if (pos.size() != joint_limits_lower_.size()) {
        std::cerr << "错误: 位置数组大小与关节数不符" << std::endl;
        return false;
    }

    bool all_in_range = true;
    std::vector<int> out_indices;

    for (size_t i = 0; i < pos.size(); ++i) {
        if (pos[i] < joint_limits_lower_[i] || pos[i] > joint_limits_upper_[i]) {
            all_in_range = false;
            out_indices.push_back(i);
        }
    }

    if (!all_in_range) {
        std::cout << "\n" << std::string(60, '=') << std::endl;
        std::cout << "警告：检测到目标位置超出关节限位范围！" << std::endl;
        std::cout << "目标位置: [";
        for (size_t i = 0; i < pos.size(); ++i) {
            std::cout << pos[i];
            if (i < pos.size() - 1) std::cout << ", ";
        }
        std::cout << "]" << std::endl;

        std::cout << "限位下限: [";
        for (size_t i = 0; i < joint_limits_lower_.size(); ++i) {
            std::cout << joint_limits_lower_[i];
            if (i < joint_limits_lower_.size() - 1) std::cout << ", ";
        }
        std::cout << "]" << std::endl;

        std::cout << "限位上限: [";
        for (size_t i = 0; i < joint_limits_upper_.size(); ++i) {
            std::cout << joint_limits_upper_[i];
            if (i < joint_limits_upper_.size() - 1) std::cout << ", ";
        }
        std::cout << "]" << std::endl;

        for (int idx : out_indices) {
            std::cout << "  关节" << (idx + 1) << ": " << pos[idx]
                      << " 不在 [" << joint_limits_lower_[idx]
                      << ", " << joint_limits_upper_[idx] << "] 范围内" << std::endl;
        }
        std::cout << "控制指令已被拒绝，保护机械臂安全" << std::endl;
        std::cout << std::string(60, '=') << "\n" << std::endl;
        return false;
    }

    return true;
}

bool Panthera::checkGripperLimits(double pos)
{
    require(std::isfinite(pos),"Invalid gripper position");
    // 如果夹爪限位未设置（都为0），直接通过
    if (gripper_limit_lower_ == 0.0 && gripper_limit_upper_ == 0.0) {
        return true;
    }

    // 检查夹爪位置是否在限位范围内
    if (pos < gripper_limit_lower_ || pos > gripper_limit_upper_) {
        std::cout << "\n" << std::string(60, '=') << std::endl;
        std::cout << "警告：检测到夹爪目标位置超出限位范围！" << std::endl;
        std::cout << "目标位置: " << pos << std::endl;
        std::cout << "限位下限: " << gripper_limit_lower_ << std::endl;
        std::cout << "限位上限: " << gripper_limit_upper_ << std::endl;
        std::cout << "夹爪位置 " << pos << " 不在 ["
                  << gripper_limit_lower_ << ", " << gripper_limit_upper_ << "] 范围内" << std::endl;
        std::cout << "控制指令已被拒绝，保护夹爪安全" << std::endl;
        std::cout << std::string(60, '=') << "\n" << std::endl;
        return false;
    }

    return true;
}

// ==================== 状态获取接口 ====================

std::vector<motor_back_t*> Panthera::getCurrentState()
{
    requireHardware();
    std::vector<motor_back_t*> states(motor_count_);
    for (int i = 0; i < motor_count_; ++i) {
        states[i] = Motors[i]->get_current_motor_state();
    }
    return states;
}

std::vector<double> Panthera::getCurrentPos()
{
    requireHardware();
    std::vector<double> positions(motor_count_);
    for (int i = 0; i < motor_count_; ++i) {
        auto state = Motors[i]->get_current_motor_state();
        positions[i] = state->position;
    }
    return positions;
}

std::vector<double> Panthera::getCurrentVel()
{
    requireHardware();
    std::vector<double> velocities(motor_count_);
    for (int i = 0; i < motor_count_; ++i) {
        auto state = Motors[i]->get_current_motor_state();
        velocities[i] = state->velocity;
    }
    return velocities;
}

std::vector<double> Panthera::getCurrentTorque()
{
    requireHardware();
    std::vector<double> torques(motor_count_);
    for (int i = 0; i < motor_count_; ++i) {
        auto state = Motors[i]->get_current_motor_state();
        torques[i] = state->torque;
    }
    return torques;
}

motor_back_t* Panthera::getCurrentStateGripper()
{
    requireHardware();
    return Motors[gripper_id_ - 1]->get_current_motor_state();
}

double Panthera::getCurrentPosGripper()
{
    requireHardware();
    auto state = Motors[gripper_id_ - 1]->get_current_motor_state();
    return state->position;
}

double Panthera::getCurrentVelGripper()
{
    requireHardware();
    auto state = Motors[gripper_id_ - 1]->get_current_motor_state();
    return state->velocity;
}

double Panthera::getCurrentTorqueGripper()
{
    requireHardware();
    auto state = Motors[gripper_id_ - 1]->get_current_motor_state();
    return state->torque;
}

// ==================== 控制接口 ====================

bool Panthera::posVelMaxTorque(const std::vector<double>& pos,
                                const std::vector<double>& vel,
                                const std::vector<double>& max_torque,
                                bool is_wait,
                                double tolerance,
                                double timeout)
{
    checkVector(pos,motor_count_,"Invalid position"); checkVector(vel,motor_count_,"Invalid velocity");
    if(is_wait) {positive(tolerance,"Invalid tolerance");positive(timeout,"Invalid timeout");}
    if (!max_torque.empty()) { checkVector(max_torque,motor_count_,"Invalid torque limits"); for(double x:max_torque) positive(x,"Invalid torque limit"); }
    requireHardware();
    // 确定使用的最大力矩
    std::vector<double> torque_to_use;
    if (max_torque.empty()) {
        torque_to_use = max_torque_;
    } else {
        if (max_torque.size() != motor_count_) {
            std::cerr << "错误: 关节参数长度必须为 " << motor_count_ << std::endl;
            return false;
        }
        torque_to_use = max_torque;
    }

    // 检查参数长度
    if (pos.size() != motor_count_ || vel.size() != motor_count_) {
        std::cerr << "错误: 关节参数长度必须为 " << motor_count_ << std::endl;
        return false;
    }

    // 检查关节限位
    if (!checkJointLimits(pos)) {
        return false;
    }

    // 控制关节（除了夹爪电机）
    for (int i = 0; i < motor_count_; ++i) {
        Motors[i]->pos_vel_MAXtqe(pos[i], vel[i], torque_to_use[i]);
    }
    motor_send_cmd();

    if (is_wait) {
        return waitForPosition(pos, tolerance, timeout);
    }

    return true;
}

bool Panthera::jointVel(const std::vector<double>& vel)
{
    checkVector(vel,motor_count_,"Invalid velocity");
    requireHardware();
    // 参数检查
    if (vel.size() != motor_count_) {
        std::cerr << "错误: 目标速度长度必须为 " << motor_count_ << std::endl;
        return false;
    }

    // 复制速度向量以便可能的限幅处理
    std::vector<double> clipped_vel = vel;

    // 速度限幅检查
    if (!velocity_limits_.empty()) {
        bool out_of_limit = false;
        std::vector<int> out_indices;

        for (size_t i = 0; i < clipped_vel.size(); ++i) {
            double abs_vel = std::abs(clipped_vel[i]);
            if (abs_vel > velocity_limits_[i]) {
                out_of_limit = true;
                out_indices.push_back(i);
                // 限幅处理
                clipped_vel[i] = std::max(-velocity_limits_[i], std::min(velocity_limits_[i], clipped_vel[i]));
            }
        }

        if (out_of_limit) {
            std::cout << "\n" << std::string(60, '=') << std::endl;
            std::cout << "警告：检测到目标速度超出限幅范围！" << std::endl;
            std::cout << "目标速度: [";
            for (size_t i = 0; i < vel.size(); ++i) {
                std::cout << vel[i];
                if (i < vel.size() - 1) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
            std::cout << "速度限幅: ±[";
            for (size_t i = 0; i < velocity_limits_.size(); ++i) {
                std::cout << velocity_limits_[i];
                if (i < velocity_limits_.size() - 1) std::cout << ", ";
            }
            std::cout << "]" << std::endl;
            for (int idx : out_indices) {
                std::cout << "  关节" << (idx + 1) << ": " << vel[idx]
                          << " rad/s 超出限幅 ±" << velocity_limits_[idx] << " rad/s" << std::endl;
            }
            std::cout << "速度将被限制在安全范围内" << std::endl;
            std::cout << std::string(60, '=') << "\n" << std::endl;
        }
    }

    // 控制关节（除了夹爪电机）
    for (int i = 0; i < motor_count_; ++i) {
        Motors[i]->velocity(clipped_vel[i]);
    }
    motor_send_cmd();
    return true;
}

bool Panthera::jointsSyncArrival(const std::vector<double>& pos,
                                 double duration,
                                 const std::vector<double>& max_torque,
                                 bool is_wait,
                                 double tolerance,
                                 double timeout)
{
    checkVector(pos,motor_count_,"Invalid position"); positive(duration,"Invalid duration");
    requireHardware();
    // 参数检查
    if (pos.size() != motor_count_) {
        std::cerr << "错误: 目标位置长度必须为 " << motor_count_ << std::endl;
        return false;
    }
    if (duration <= 0) {
        std::cerr << "错误: 运动时间必须大于0，当前值: " << duration << std::endl;
        return false;
    }

    // 确定使用的最大力矩
    std::vector<double> torque_to_use;
    if (max_torque.empty()) {
        torque_to_use = max_torque_;
    } else {
        if (max_torque.size() != motor_count_) {
            std::cerr << "错误: 最大力矩长度必须为 " << motor_count_ << std::endl;
            return false;
        }
        torque_to_use = max_torque;
    }

    // 检查位置是否在限位范围内
    if (!checkJointLimits(pos)) {
        return false;
    }

    // 获取当前位置
    std::vector<double> current_pos = getCurrentPos();

    // 计算速度: v = (目标位置 - 当前位置) / 时间
    // 这样可以确保所有关节在duration时间内同时到达目标位置
    std::vector<double> vel(motor_count_);
    for (int i = 0; i < motor_count_; ++i) {
        vel[i] = (pos[i] - current_pos[i]) / duration;
    }

    // 调用单关节位置速度控制
    return posVelMaxTorque(pos, vel, torque_to_use, is_wait, tolerance, timeout);
}

bool Panthera::posVelTorqueKpKd(const std::vector<double>& pos,
                                 const std::vector<double>& vel,
                                 const std::vector<double>& torque,
                                 const std::vector<double>& kp,
                                 const std::vector<double>& kd)
{
    for (const auto* v : {&pos,&vel,&torque,&kp,&kd}) checkVector(*v,motor_count_,"Invalid MIT input");
    for (double x:kp) require(x>=0,"Negative Kp"); for(double x:kd) require(x>=0,"Negative Kd");
    requireHardware();
    // 检查参数长度
    if (pos.size() != motor_count_ || vel.size() != motor_count_ ||
        torque.size() != motor_count_ || kp.size() != motor_count_ ||
        kd.size() != motor_count_) {
        std::cerr << "错误: 关节参数长度必须为 " << motor_count_ << std::endl;
        return false;
    }

    // 检查关节限位
    if (!checkJointLimits(pos)) {
        return false;
    }

    // 控制关节（除了夹爪电机）
    for (int i = 0; i < motor_count_; ++i) {
        Motors[i]->pos_vel_tqe_kp_kd(pos[i], vel[i], torque[i], kp[i], kd[i]);
    }
    motor_send_cmd();

    return true;
}

// ==================== 夹爪控制接口 ====================

bool Panthera::gripperControl(double pos, double vel, double max_torque)
{
    require(std::isfinite(pos)&&std::isfinite(vel),"Invalid gripper command"); positive(max_torque,"Invalid gripper torque limit");
    requireHardware();
    // 检查夹爪限位
    if (!checkGripperLimits(pos)) {
        return false;
    }

    Motors[gripper_id_ - 1]->pos_vel_MAXtqe(pos, vel, max_torque);
    motor_send_cmd();
    return true;
}

bool Panthera::gripperControlMIT(double pos, double vel, double torque,
                                  double kp, double kd)
{
    require(std::isfinite(pos)&&std::isfinite(vel)&&std::isfinite(torque)&&std::isfinite(kp)&&std::isfinite(kd)&&kp>=0&&kd>=0,"Invalid gripper MIT command");
    requireHardware();
    // 检查夹爪限位
    if (!checkGripperLimits(pos)) {
        return false;
    }

    Motors[gripper_id_ - 1]->pos_vel_tqe_kp_kd(pos, vel, torque, kp, kd);
    motor_send_cmd();
    return true;
}

void Panthera::gripperOpen(double pos, double vel, double max_torque)
{
    gripperControl(pos, vel, max_torque);
}

void Panthera::gripperClose(double pos, double vel, double max_torque)
{
    gripperControl(pos, vel, max_torque);
}

// ==================== 位置检测接口 ====================

bool Panthera::checkPositionReached(const std::vector<double>& target_positions,
                                     double tolerance,
                                     std::vector<double>& position_errors)
{
    checkVector(target_positions,motor_count_,"Invalid target positions"); positive(tolerance,"Invalid tolerance");
    requireHardware();
    bool all_reached = true;
    position_errors.clear();
    position_errors.resize(motor_count_);

    send_get_motor_state_cmd();

    // 检查前N个关节（不包含夹爪）
    for (int i = 0; i < motor_count_; ++i) {
        auto state = Motors[i]->get_current_motor_state();
        double error = std::abs(state->position - target_positions[i]);
        position_errors[i] = error;
        if (error > tolerance) {
            all_reached = false;
        }
    }

    return all_reached;
}

bool Panthera::waitForPosition(const std::vector<double>& target_positions,
                                double tolerance,
                                double timeout)
{
    checkVector(target_positions,motor_count_,"Invalid target positions"); positive(tolerance,"Invalid tolerance"); positive(timeout,"Invalid timeout");
    requireHardware();
    auto start_time = std::chrono::steady_clock::now();

    while (true) {
        auto current_time = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            current_time - start_time).count() / 1000.0;

        if (elapsed >= timeout) {
            return false;
        }

        std::vector<double> errors;
        if (checkPositionReached(target_positions, tolerance, errors)) {
            return true;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// ==================== 摩擦补偿 ====================

std::vector<double> Panthera::getFrictionCompensation(
    const std::vector<double>& vel,
    const std::vector<double>& Fc,
    const std::vector<double>& Fv,
    double vel_threshold)
{
    std::vector<double> current_vel;

    // 如果未提供速度，使用当前速度
    if (vel.empty()) {
        current_vel = getCurrentVel();
    } else {
        current_vel = vel;
    }

    checkVector(current_vel,current_vel.size(),"Invalid friction velocity");
    require(!current_vel.empty(),"Empty friction velocity");
    checkVector(Fc,current_vel.size(),"Invalid Coulomb friction coefficients");
    checkVector(Fv,current_vel.size(),"Invalid viscous friction coefficients");
    positive(vel_threshold,"Invalid friction threshold");
    std::vector<double> tau_friction(current_vel.size());

    // 向量化计算摩擦力补偿
    for (size_t i = 0; i < current_vel.size(); ++i) {
        double v = current_vel[i];
        double fc = Fc[i];
        double fv = Fv[i];

        // 计算完整的摩擦模型（库伦 + 粘性）
        double full_friction = fc * std::copysign(1.0, v) + fv * v;

        // 低速区只使用粘性摩擦
        double low_speed_friction = fv * v;

        // 使用条件选择：|vel| < threshold 时用低速模型，否则用完整模型
        if (std::abs(v) < vel_threshold) {
            tau_friction[i] = low_speed_friction;
        } else {
            tau_friction[i] = full_friction;
        }
    }

    return tau_friction;
}

// ==================== 多项式轨迹插值 ====================

void Panthera::quinticInterpolation(
    const std::vector<double>& start_pos,
    const std::vector<double>& end_pos,
    double duration,
    double current_time,
    std::vector<double>& out_pos,
    std::vector<double>& out_vel,
    std::vector<double>& out_acc)
{
    checkInterpolation(start_pos,end_pos,duration,current_time);
    size_t n = start_pos.size();
    out_pos.resize(n);
    out_vel.resize(n);
    out_acc.resize(n);

    if (current_time <= 0) {
        out_pos = start_pos;
        std::fill(out_vel.begin(), out_vel.end(), 0.0);
        std::fill(out_acc.begin(), out_acc.end(), 0.0);
        return;
    }

    if (current_time >= duration) {
        out_pos = end_pos;
        std::fill(out_vel.begin(), out_vel.end(), 0.0);
        std::fill(out_acc.begin(), out_acc.end(), 0.0);
        return;
    }

    // 归一化时间
    double t = current_time / duration;
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;

    // 五次多项式系数 (位置)
    double a0 = 1.0 - 10.0 * t3 + 15.0 * t4 - 6.0 * t5;
    double a1 = 10.0 * t3 - 15.0 * t4 + 6.0 * t5;

    // 一阶导数系数 (速度)
    double da0 = -30.0 * t2 + 60.0 * t3 - 30.0 * t4;
    double da1 = 30.0 * t2 - 60.0 * t3 + 30.0 * t4;

    // 二阶导数系数 (加速度)
    double dda0 = -60.0 * t + 180.0 * t2 - 120.0 * t3;
    double dda1 = 60.0 * t - 180.0 * t2 + 120.0 * t3;

    // 向量化计算位置、速度、加速度
    for (size_t i = 0; i < n; ++i) {
        out_pos[i] = a0 * start_pos[i] + a1 * end_pos[i];
        out_vel[i] = (da0 * start_pos[i] + da1 * end_pos[i]) / duration;
        out_acc[i] = (dda0 * start_pos[i] + dda1 * end_pos[i]) / (duration * duration);
    }
}

void Panthera::septicInterpolation(
    const std::vector<double>& start_pos,
    const std::vector<double>& end_pos,
    double duration,
    double current_time,
    std::vector<double>& out_pos,
    std::vector<double>& out_vel,
    std::vector<double>& out_acc)
{
    checkInterpolation(start_pos,end_pos,duration,current_time);
    size_t n = start_pos.size();
    out_pos.resize(n);
    out_vel.resize(n);
    out_acc.resize(n);

    if (current_time <= 0) {
        out_pos = start_pos;
        std::fill(out_vel.begin(), out_vel.end(), 0.0);
        std::fill(out_acc.begin(), out_acc.end(), 0.0);
        return;
    }

    if (current_time >= duration) {
        out_pos = end_pos;
        std::fill(out_vel.begin(), out_vel.end(), 0.0);
        std::fill(out_acc.begin(), out_acc.end(), 0.0);
        return;
    }

    // 归一化时间
    double t = current_time / duration;
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;
    double t6 = t5 * t;
    double t7 = t6 * t;

    // 七次多项式系数 (位置)
    double a0 = 1.0 - 35.0 * t4 + 84.0 * t5 - 70.0 * t6 + 20.0 * t7;
    double a1 = 35.0 * t4 - 84.0 * t5 + 70.0 * t6 - 20.0 * t7;

    // 一阶导数系数 (速度)
    double da0 = -140.0 * t3 + 420.0 * t4 - 420.0 * t5 + 140.0 * t6;
    double da1 = 140.0 * t3 - 420.0 * t4 + 420.0 * t5 - 140.0 * t6;

    // 二阶导数系数 (加速度)
    double dda0 = -420.0 * t2 + 1680.0 * t3 - 2100.0 * t4 + 840.0 * t5;
    double dda1 = 420.0 * t2 - 1680.0 * t3 + 2100.0 * t4 - 840.0 * t5;

    // 向量化计算位置、速度、加速度
    for (size_t i = 0; i < n; ++i) {
        out_pos[i] = a0 * start_pos[i] + a1 * end_pos[i];
        out_vel[i] = (da0 * start_pos[i] + da1 * end_pos[i]) / duration;
        out_acc[i] = (dda0 * start_pos[i] + dda1 * end_pos[i]) / (duration * duration);
    }
}

void Panthera::septicInterpolationWithVelocity(
    const std::vector<double>& start_pos,
    const std::vector<double>& end_pos,
    const std::vector<double>& start_vel,
    const std::vector<double>& end_vel,
    double duration,
    double current_time,
    std::vector<double>& out_pos,
    std::vector<double>& out_vel,
    std::vector<double>& out_acc)
{
    checkInterpolation(start_pos,end_pos,duration,current_time);
    checkVector(start_vel,start_pos.size(),"Invalid start velocity"); checkVector(end_vel,start_pos.size(),"Invalid end velocity");
    size_t n = start_pos.size();
    out_pos.resize(n);
    out_vel.resize(n);
    out_acc.resize(n);

    if (current_time <= 0) {
        out_pos = start_pos;
        out_vel = start_vel;
        std::fill(out_acc.begin(), out_acc.end(), 0.0);
        return;
    }

    if (current_time >= duration) {
        out_pos = end_pos;
        out_vel = end_vel;
        std::fill(out_acc.begin(), out_acc.end(), 0.0);
        return;
    }

    // 归一化时间
    double t = current_time / duration;
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;
    double t6 = t5 * t;
    double t7 = t6 * t;

    // 向量化计算位置、速度、加速度
    for (size_t i = 0; i < n; ++i) {
        double p0 = start_pos[i];
        double p1 = end_pos[i];
        double v0 = start_vel[i] * duration;  // 转换为归一化速度
        double v1 = end_vel[i] * duration;

        // 通过矩阵求解得到的系数
        double a0 = p0;
        double a1 = v0;
        double a2 = 0.0;  // 起始加速度为0
        double a3 = 0.0;  // 起始加加速度为0
        double a4 = 35.0 * (p1 - p0) - 20.0 * v0 - 15.0 * v1;
        double a5 = -84.0 * (p1 - p0) + 45.0 * v0 + 39.0 * v1;
        double a6 = 70.0 * (p1 - p0) - 36.0 * v0 - 34.0 * v1;
        double a7 = -20.0 * (p1 - p0) + 10.0 * v0 + 10.0 * v1;

        // 计算位置
        out_pos[i] = a0 + a1 * t + a2 * t2 + a3 * t3 + a4 * t4 + a5 * t5 + a6 * t6 + a7 * t7;

        // 计算速度（一阶导数）
        out_vel[i] = (a1 + 2.0 * a2 * t + 3.0 * a3 * t2 + 4.0 * a4 * t3 +
                      5.0 * a5 * t4 + 6.0 * a6 * t5 + 7.0 * a7 * t6) / duration;

        // 计算加速度（二阶导数）
        out_acc[i] = (2.0 * a2 + 6.0 * a3 * t + 12.0 * a4 * t2 +
                      20.0 * a5 * t3 + 30.0 * a6 * t4 + 42.0 * a7 * t5) / (duration * duration);
    }
}

// ==================== 工具方法 ====================

void Panthera::getJointLimits(std::vector<double>& lower, std::vector<double>& upper) const
{
    lower = joint_limits_lower_;
    upper = joint_limits_upper_;
}

// ==================== 运动学和动力学实现 ====================

void Panthera::loadURDFModel()
{
    auto urdf = config_["urdf"];
    require(urdf && urdf["file_path"], "Missing URDF path");
    auto path = (std::filesystem::path(config_dir_) / urdf["file_path"].as<std::string>()).lexically_normal();
    pinocchio::urdf::buildModel(path.string(),model_);
    joint_ids_.clear();
    for (const auto& name : joint_names_) {
        require(model_.existJointName(name),"Configured joint does not exist in URDF");
        auto id=model_.getJointId(name);
        require(model_.joints[id].nq()==1 && model_.joints[id].nv()==1,"Only scalar revolute/prismatic joints are supported");
        require(std::find(joint_ids_.begin(),joint_ids_.end(),id)==joint_ids_.end(),"Duplicate joint name");
        joint_ids_.push_back(static_cast<int>(id));
    }
    auto frame=urdf["end_effector_link"].as<std::string>(joint_names_.back());
    require(model_.existFrame(frame),"End effector frame not found");
    end_effector_frame_id_=model_.getFrameId(frame);
    // 兼容旧 C++ joint6 + X方向0.14m工具；实体末端 link 使用URDF自身变换。
    tool_offset_=urdf["tool_offset"].as<double>(frame==joint_names_.back()?0.14:0.0);
    require(std::isfinite(tool_offset_),"Invalid tool offset");
    data_=pinocchio::Data(model_);
    model_loaded_=true;
}

Eigen::VectorXd Panthera::jointAnglesToPinocchioQ(const std::vector<double>& angles)
{
    requireModel(); checkVector(angles,joint_ids_.size(),"Invalid joint angles");
    Eigen::VectorXd q=pinocchio::neutral(model_);
    for(size_t i=0;i<joint_ids_.size();++i) q[model_.joints[joint_ids_[i]].idx_q()]=angles[i];
    return q;
}

std::vector<double> Panthera::pinocchioQToJointAngles(const Eigen::VectorXd& q)
{
    std::vector<double> joint_angles(joint_ids_.size());

    for (size_t i = 0; i < joint_ids_.size(); ++i) {
        int joint_id = joint_ids_[i];
        int idx = model_.joints[joint_id].idx_q();
        joint_angles[i] = q[idx];
    }

    return joint_angles;
}

Panthera::ForwardKinematicsResult Panthera::forwardKinematics(const std::vector<double>& angles)
{
    auto values=angles.empty()?getCurrentPos():angles;
    auto q=jointAnglesToPinocchioQ(values);
    pinocchio::forwardKinematics(model_,data_,q); pinocchio::updateFramePlacements(model_,data_);
    auto pose=data_.oMf[end_effector_frame_id_];
    ForwardKinematicsResult result;
    result.rotation=pose.rotation();
    result.position=pose.translation()+result.rotation*Eigen::Vector3d(tool_offset_,0,0);
    result.transform.block<3,3>(0,0)=result.rotation;
    result.transform.block<3,1>(0,3)=result.position;
    result.joint_angles=values;
    return result;
}

std::vector<double> Panthera::inverseKinematics(const Eigen::Vector3d& position,
    const Eigen::Matrix3d* rotation, const std::vector<double>& seed, int max_iter, double eps)
{
    return inverseKinematics(position,rotation,seed,max_iter,eps,0.01,true,true,8);
}

std::vector<double> Panthera::getGravity(const std::vector<double>& q)
{
    auto qp=jointAnglesToPinocchioQ(q.empty()?getCurrentPos():q);
    return selectJointVector(pinocchio::computeGeneralizedGravity(model_,data_,qp));
}

Eigen::MatrixXd Panthera::getCoriolis(const std::vector<double>& q, const std::vector<double>& v)
{
    auto qp=jointAnglesToPinocchioQ(q.empty()?getCurrentPos():q);
    auto vp=jointValuesToPinocchioV(v.empty()?getCurrentVel():v);
    return selectJointMatrix(pinocchio::computeCoriolisMatrix(model_,data_,qp,vp));
}

std::vector<double> Panthera::getCoriolisVector(const std::vector<double>& q, const std::vector<double>& v)
{
    auto velocity=v.empty()?getCurrentVel():v; checkVector(velocity,motor_count_,"Invalid velocity");
    Eigen::VectorXd result=getCoriolis(q,velocity)*Eigen::Map<const Eigen::VectorXd>(velocity.data(),velocity.size());
    return {result.data(),result.data()+result.size()};
}

Eigen::MatrixXd Panthera::getMassMatrix(const std::vector<double>& q)
{
    auto qp=jointAnglesToPinocchioQ(q.empty()?getCurrentPos():q);
    Eigen::MatrixXd mass=pinocchio::crba(model_,data_,qp);
    // CRBA 仅填上三角，必须补齐下三角。
    mass.triangularView<Eigen::StrictlyLower>()=mass.transpose().triangularView<Eigen::StrictlyLower>();
    return selectJointMatrix(mass);
}

std::vector<double> Panthera::getInertiaTerms(const std::vector<double>& q, const std::vector<double>& a)
{
    auto acceleration=a.empty()?std::vector<double>(motor_count_,0):a;
    checkVector(acceleration,motor_count_,"Invalid acceleration");
    Eigen::VectorXd result=getMassMatrix(q)*Eigen::Map<const Eigen::VectorXd>(acceleration.data(),acceleration.size());
    return {result.data(),result.data()+result.size()};
}

std::vector<double> Panthera::getDynamics(const std::vector<double>& q, const std::vector<double>& v, const std::vector<double>& a)
{
    auto qp=jointAnglesToPinocchioQ(q.empty()?getCurrentPos():q);
    auto vp=jointValuesToPinocchioV(v.empty()?getCurrentVel():v);
    auto ap=jointValuesToPinocchioV(a.empty()?std::vector<double>(motor_count_,0):a);
    return selectJointVector(pinocchio::rnea(model_,data_,qp,vp,ap));
}

std::vector<double> Panthera::rotationMatrixToEuler(const Eigen::Matrix3d& rotation)
{
    std::vector<double> euler(3);

    double sy = std::sqrt(rotation(0, 0) * rotation(0, 0) + rotation(1, 0) * rotation(1, 0));
    bool singular = sy < 1e-6;

    if (!singular) {
        euler[0] = std::atan2(rotation(2, 1), rotation(2, 2));  // Roll
        euler[1] = std::atan2(-rotation(2, 0), sy);           // Pitch
        euler[2] = std::atan2(rotation(1, 0), rotation(0, 0));  // Yaw
    } else {
        euler[0] = std::atan2(-rotation(1, 2), rotation(1, 1));
        euler[1] = std::atan2(-rotation(2, 0), sy);
        euler[2] = 0;
    }

    // 转换为度
    euler[0] = euler[0] * 180.0 / M_PI;
    euler[1] = euler[1] * 180.0 / M_PI;
    euler[2] = euler[2] * 180.0 / M_PI;

    return euler;
}

std::vector<double> Panthera::clipTorque(const std::vector<double>& torque, const std::vector<double>& max_torque)
{
    checkVector(torque,torque.size(),"Invalid torque"); checkVector(max_torque,torque.size(),"Invalid torque limits");
    for(double x:max_torque) require(x>=0,"Negative torque limit");
    std::vector<double> clipped(torque.size());
    for (size_t i = 0; i < torque.size(); ++i) {
        clipped[i] = std::max(-max_torque[i], std::min(max_torque[i], torque[i]));
    }
    return clipped;
}


void Panthera::requireHardware() const {
    if (!hardware_connected_) throw std::logic_error("ModelOnly mode cannot read hardware state or send control commands");
}
void Panthera::requireModel() const {
    if (!model_loaded_) throw std::logic_error("URDF model is not loaded");
}
Eigen::VectorXd Panthera::jointValuesToPinocchioV(const std::vector<double>& values) {
    requireModel(); checkVector(values,joint_ids_.size(),"Invalid joint velocity/acceleration");
    Eigen::VectorXd result=Eigen::VectorXd::Zero(model_.nv);
    for(size_t i=0;i<joint_ids_.size();++i) result[model_.joints[joint_ids_[i]].idx_v()]=values[i];
    return result;
}
Eigen::MatrixXd Panthera::selectJointMatrix(const Eigen::MatrixXd& matrix) const {
    Eigen::MatrixXd result(joint_ids_.size(),joint_ids_.size());
    for(size_t i=0;i<joint_ids_.size();++i) for(size_t j=0;j<joint_ids_.size();++j)
        result(i,j)=matrix(model_.joints[joint_ids_[i]].idx_v(),model_.joints[joint_ids_[j]].idx_v());
    return result;
}
std::vector<double> Panthera::selectJointVector(const Eigen::VectorXd& vector) const {
    std::vector<double> result(joint_ids_.size());
    for(size_t i=0;i<joint_ids_.size();++i) result[i]=vector[model_.joints[joint_ids_[i]].idx_v()];
    return result;
}
Eigen::MatrixXd Panthera::getJacobian(const std::vector<double>& angles) {
    auto q=jointAnglesToPinocchioQ(angles.empty()?getCurrentPos():angles);
    Eigen::MatrixXd full=Eigen::MatrixXd::Zero(6,model_.nv);
    pinocchio::computeFrameJacobian(model_,data_,q,end_effector_frame_id_,pinocchio::LOCAL_WORLD_ALIGNED,full);
    pinocchio::forwardKinematics(model_,data_,q); pinocchio::updateFramePlacements(model_,data_);
    Eigen::Vector3d offset=data_.oMf[end_effector_frame_id_].rotation()*Eigen::Vector3d(tool_offset_,0,0);
    Eigen::MatrixXd result(6,joint_ids_.size());
    for(size_t i=0;i<joint_ids_.size();++i) {
        result.col(i)=full.col(model_.joints[joint_ids_[i]].idx_v());
        result.col(i).head<3>()+=result.col(i).tail<3>().cross(offset);
    }
    return result;
}
double Panthera::getManipulability(const std::vector<double>& q) {
    auto J=getJacobian(q);
    return std::sqrt(std::max(0.0,(J*J.transpose()).determinant()));
}
Eigen::MatrixXd Panthera::computeDampedPseudoinverse(const Eigen::MatrixXd& J,double damping) {
    require(J.rows()>0&&J.cols()>0&&J.allFinite(),"Invalid Jacobian"); positive(damping,"Damping must be positive");
    Eigen::MatrixXd system=J*J.transpose()+damping*damping*Eigen::MatrixXd::Identity(J.rows(),J.rows());
    return J.transpose()*system.ldlt().solve(Eigen::MatrixXd::Identity(J.rows(),J.rows()));
}
Eigen::Matrix3d Panthera::rotationMatrixFromEuler(double roll,double pitch,double yaw) {
    require(std::isfinite(roll)&&std::isfinite(pitch)&&std::isfinite(yaw),"Invalid Euler angles");
    return (Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())).toRotationMatrix();
}
std::vector<double> Panthera::inverseKinematics(const Eigen::Vector3d& position,
    const Eigen::Matrix3d* rotation,const std::vector<double>& seed,int max_iter,double eps,
    double damping,bool adaptive,bool multi_init,int attempts) {
    requireModel(); require(position.allFinite(),"Invalid IK position"); if(rotation) checkRotation(*rotation);
    require(max_iter>0&&attempts>0,"Invalid IK iteration/attempt count"); positive(eps,"Invalid IK tolerance"); positive(damping,"Invalid damping");
    std::vector<double> initial=seed.empty()?(hardware_connected_?getCurrentPos():std::vector<double>(motor_count_,0)):seed;
    checkVector(initial,motor_count_,"Invalid IK seed");
    std::vector<double> lower=joint_limits_lower_,upper=joint_limits_upper_;
    if(lower.empty()) for(auto id:joint_ids_) {lower.push_back(model_.lowerPositionLimit[model_.joints[id].idx_q()]);upper.push_back(model_.upperPositionLimit[model_.joints[id].idx_q()]);}
    std::mt19937 random(42); // 可重复的多初始值搜索；首先使用调用者提供的 seed。
    for(int attempt=0;attempt<(multi_init?attempts:1);++attempt) {
        auto q=initial;
        for(int i=0;i<motor_count_;++i) {
            if(attempt==1) q[i]=0;
            else if(attempt==2) q[i]=(lower[i]+upper[i])*0.5;
            else if(attempt>2) q[i]=std::uniform_real_distribution<double>(lower[i],upper[i])(random);
            q[i]=std::clamp(q[i],lower[i],upper[i]);
        }
        for(int iteration=0;iteration<max_iter;++iteration) {
            auto fk=forwardKinematics(q);
            Eigen::VectorXd error(rotation?6:3);
            error.head<3>()=position-fk.position;
            if(rotation) error.tail<3>()=pinocchio::log3((*rotation)*fk.rotation.transpose());
            if(error.norm()<eps) return q;
            Eigen::MatrixXd J=getJacobian(q).topRows(rotation?6:3);
            double lambda=adaptive?damping*(1+1/(error.norm()+0.1)):damping;
            Eigen::VectorXd step=computeDampedPseudoinverse(J,lambda)*error;
            if(!step.allFinite()) break;
            if(step.norm()>1.0) step/=step.norm();
            // 回溯并投影到限位，避免一次大步越限就放弃可达目标。
            bool improved=false;
            for(double scale=1.0;scale>=1.0/128;scale*=0.5) {
                auto candidate=q;
                for(int j=0;j<motor_count_;++j) candidate[j]=std::clamp(q[j]+scale*step[j],lower[j],upper[j]);
                auto next=forwardKinematics(candidate);
                double norm=(position-next.position).squaredNorm();
                if(rotation) norm+=pinocchio::log3((*rotation)*next.rotation.transpose()).squaredNorm();
                if(norm<error.squaredNorm()) {q=std::move(candidate);improved=true;break;}
            }
            if(!improved) break;
        }
    }
    return {};
}
bool Panthera::moveJ(const std::vector<double>& pos,double duration,const std::vector<double>& torque,bool wait,double tolerance,double timeout) {
    return jointsSyncArrival(pos,duration,torque,wait,tolerance,timeout);
}
bool Panthera::gripperControlMIT(double pos,double vel,double torque,double kp,double kd,bool send) {
    requireHardware();
    require(std::isfinite(pos)&&std::isfinite(vel)&&std::isfinite(torque)&&std::isfinite(kp)&&std::isfinite(kd)&&kp>=0&&kd>=0,"Invalid gripper MIT command");
    if(!checkGripperLimits(pos)) return false;
    Motors[gripper_id_-1]->pos_vel_tqe_kp_kd(pos,vel,torque,kp,kd);
    if(send) motor_send_cmd();
    return true;
}

Panthera::CartesianPath Panthera::computeCartesianPath(const std::vector<CartesianPose>& points,bool avoid_collisions,const std::vector<double>& initial_q) {
    requireModel(); require(!avoid_collisions,"Collision checking is not implemented");
    require(points.size()>=2,"Cartesian path requires at least two poses");
    for(const auto& pose:points) {require(pose.position.allFinite(),"Invalid Cartesian position");checkRotation(pose.rotation);}
    auto seed=initial_q.empty()?(hardware_connected_?getCurrentPos():std::vector<double>(motor_count_,0)):initial_q;
    checkVector(seed,motor_count_,"Invalid Cartesian seed");
    CartesianPath result;
    seed=inverseKinematics(points[0].position,&points[0].rotation,seed,1000,1e-4,0.01,true,false);
    if(seed.empty()) return result;
    result.positions.push_back(seed); // 包含起点，避免执行首个插值点时发生跳跃。
    for(size_t segment=0;segment+1<points.size();++segment) {
        auto& a=points[segment];auto& b=points[segment+1];
        double angle=Eigen::AngleAxisd(b.rotation*a.rotation.transpose()).angle();
        double needed=std::max({1.0,std::ceil((b.position-a.position).norm()/eef_step_),std::ceil(angle/0.1)});
        require(needed<=100000,"Cartesian segment is too large"); int steps=static_cast<int>(needed);
        Eigen::Quaterniond qa(a.rotation),qb(b.rotation);
        for(int step=1;step<=steps;++step) {
            double t=static_cast<double>(step)/steps;
            Eigen::Vector3d pos=(1-t)*a.position+t*b.position;
            Eigen::Matrix3d rot=qa.slerp(t,qb).toRotationMatrix();
            auto q=inverseKinematics(pos,&rot,seed,1000,1e-4,0.01,true,false);
            bool jump=q.empty();
            if(!jump) for(int j=0;j<motor_count_;++j) if(std::abs(q[j]-seed[j])>jump_threshold_)jump=true;
            if(jump) {result.fraction=(segment+static_cast<double>(step-1)/steps)/(points.size()-1);return result;}
            result.positions.push_back(q);seed=q;
        }
    }
    result.fraction=1.0;return result;
}
std::vector<double> Panthera::computeTimeParameterization(const std::vector<std::vector<double>>& positions,double duration) {
    require(!positions.empty(),"Empty trajectory");require(std::isfinite(duration)&&duration>=0,"Invalid trajectory duration");
    for(const auto& p:positions) {checkVector(p,motor_count_,"Invalid trajectory point");require(checkJointLimits(p),"Trajectory exceeds joint limits");}
    if(positions.size()==1) return {0.0};
    // Honor Python demonstration durations when the continuous path satisfies limits.
    // Fit one continuous spline instead of charging a stop/start at every IK sample.
    const double step=resample_dt_;
    std::vector<double> baseTimes(positions.size());
    const double baseDuration=std::max(1.0,(positions.size()-1)*step);
    for(size_t i=0;i<baseTimes.size();++i) {
        // Ease only the whole path's endpoints, not every dense IK waypoint.
        const double progress=static_cast<double>(i)/(positions.size()-1);
        double low=0,high=1;
        for(int iteration=0;iteration<60;++iteration) {
            double t=(low+high)/2;
            if(t*t*(3-2*t)<progress)low=t;else high=t;
        }
        baseTimes[i]=baseDuration*(low+high)/2;
    }
    baseTimes.front()=0; baseTimes.back()=baseDuration;
    const auto base=smoothTrajectorySpline(positions,baseTimes);
    double scale=0;
    for(size_t i=0;i<base.timestamps.size();++i) {
        for(int j=0;j<motor_count_;++j) {
            scale=std::max(scale,std::abs(base.velocities[i][j])/velocity_limits_[j]);
            scale=std::max(scale,std::sqrt(std::abs(base.accelerations[i][j])/acceleration_limits_[j]));
            if(i) {
                // Cubic acceleration is linear between knots. This bounds velocity
                // between samples too, including an interior velocity extremum.
                double dt=base.timestamps[i]-base.timestamps[i-1];
                double acc=std::max(std::abs(base.accelerations[i][j]),std::abs(base.accelerations[i-1][j]));
                double velocity=std::max(std::abs(base.velocities[i][j]),std::abs(base.velocities[i-1][j]))+acc*dt/2;
                scale=std::max(scale,velocity/velocity_limits_[j]);
            }
        }
    }
    const double minimum=std::max(step,baseTimes.back()*scale*1.01);
    require(duration==0||duration+1e-9>=minimum,"Requested duration is too short for configured joint limits");
    const double total=duration>0?duration:minimum;
    std::vector<double> times(positions.size());
    for(size_t i=0;i<times.size();++i) times[i]=total*baseTimes[i]/baseDuration;
    return times;
}
Panthera::TimedTrajectory Panthera::smoothTrajectorySpline(const std::vector<std::vector<double>>& positions,const std::vector<double>& times) {
    require(!positions.empty()&&positions.size()==times.size(),"Invalid spline dimensions");
    for(const auto& p:positions)checkVector(p,motor_count_,"Invalid spline point");
    checkVector(times,times.size(),"Invalid spline timestamps");require(times.front()==0,"Trajectory must start at t=0");
    for(size_t i=1;i<times.size();++i)require(times[i]>times[i-1],"Timestamps must strictly increase");
    TimedTrajectory result;
    if(positions.size()==1) {result.positions=positions;result.timestamps=times;result.velocities={std::vector<double>(motor_count_,0)};result.accelerations=result.velocities;return result;}
    int n=static_cast<int>(positions.size());
    // clamped cubic spline：首尾速度为零，内部一阶、二阶导数连续。
    std::vector<double> lower(n,0),diag(n,0),upper(n,0);
    Eigen::MatrixXd rhs=Eigen::MatrixXd::Zero(n,motor_count_);
    double first=times[1]-times[0],last=times[n-1]-times[n-2];
    diag[0]=2*first;upper[0]=first;lower[n-1]=last;diag[n-1]=2*last;
    for(int j=0;j<motor_count_;++j) {rhs(0,j)=6*(positions[1][j]-positions[0][j])/first;rhs(n-1,j)=-6*(positions[n-1][j]-positions[n-2][j])/last;}
    for(int i=1;i<n-1;++i) {
        double h0=times[i]-times[i-1],h1=times[i+1]-times[i];
        lower[i]=h0;diag[i]=2*(h0+h1);upper[i]=h1;
        for(int j=0;j<motor_count_;++j)rhs(i,j)=6*((positions[i+1][j]-positions[i][j])/h1-(positions[i][j]-positions[i-1][j])/h0);
    }
    for(int i=1;i<n;++i) {double ratio=lower[i]/diag[i-1];diag[i]-=ratio*upper[i-1];rhs.row(i)-=ratio*rhs.row(i-1);}
    Eigen::MatrixXd second=rhs;
    second.row(n-1)/=diag[n-1];for(int i=n-2;i>=0;--i)second.row(i)=(rhs.row(i)-upper[i]*second.row(i+1))/diag[i];
    require(times.back()/resample_dt_<=1000000,"Resampled trajectory is too large");
    size_t segment=0;
    for(size_t sample=0;;++sample) {
        double t=std::min(times.back(),sample*resample_dt_);
        while(segment+2<times.size()&&t>times[segment+1])++segment;
        double h=times[segment+1]-times[segment],a=(times[segment+1]-t)/h,b=(t-times[segment])/h;
        std::vector<double> q(motor_count_),v(motor_count_),acc(motor_count_);
        for(int j=0;j<motor_count_;++j) {
            double m0=second(segment,j),m1=second(segment+1,j);
            q[j]=a*positions[segment][j]+b*positions[segment+1][j]+((a*a*a-a)*m0+(b*b*b-b)*m1)*h*h/6;
            v[j]=(positions[segment+1][j]-positions[segment][j])/h+((-3*a*a+1)*m0+(3*b*b-1)*m1)*h/6;
            acc[j]=a*m0+b*m1;
        }
        result.positions.push_back(q);result.velocities.push_back(v);result.accelerations.push_back(acc);result.timestamps.push_back(t);
        if(t>=times.back())break;
    }
    return result;
}
void Panthera::validateTrajectory(const TimedTrajectory& trajectory) const {
    size_t n=trajectory.positions.size();
    require(n>0&&trajectory.timestamps.size()==n&&trajectory.velocities.size()==n,"Invalid trajectory dimensions");
    require(trajectory.accelerations.empty()||trajectory.accelerations.size()==n,"Invalid acceleration dimensions");
    checkVector(trajectory.timestamps,n,"Invalid timestamps");require(trajectory.timestamps.front()==0,"Trajectory must start at t=0");
    for(size_t i=0;i<n;++i) {
        if(i)require(trajectory.timestamps[i]>trajectory.timestamps[i-1],"Timestamps must strictly increase");
        checkVector(trajectory.positions[i],motor_count_,"Invalid trajectory position");checkVector(trajectory.velocities[i],motor_count_,"Invalid trajectory velocity");
        if(!trajectory.accelerations.empty())checkVector(trajectory.accelerations[i],motor_count_,"Invalid trajectory acceleration");
        for(int j=0;j<motor_count_;++j) {
            double q=trajectory.positions[i][j];
            require(joint_limits_lower_.empty()||(q>=joint_limits_lower_[j]&&q<=joint_limits_upper_[j]),"Spline exceeds position limits");
            require(std::abs(trajectory.velocities[i][j])<=velocity_limits_[j]+1e-8,"Trajectory exceeds velocity limits");
            if(!trajectory.accelerations.empty())require(std::abs(trajectory.accelerations[i][j])<=acceleration_limits_[j]+1e-8,"Trajectory exceeds acceleration limits");
            if(i) {
                double dt=trajectory.timestamps[i]-trajectory.timestamps[i-1];
                require(std::abs(q-trajectory.positions[i-1][j])/dt<=velocity_limits_[j]+1e-8,"Trajectory displacement exceeds velocity limits");
                require(std::abs(trajectory.velocities[i][j]-trajectory.velocities[i-1][j])/dt<=acceleration_limits_[j]+1e-8,"Trajectory velocity change exceeds acceleration limits");
            }
        }
    }
}
bool Panthera::executeTrajectory(const TimedTrajectory& trajectory,const std::vector<double>& max_torque,const std::function<bool()>& cancel) {
    requireHardware();requireModel();validateTrajectory(trajectory);
    auto limits=max_torque.empty()?max_torque_:max_torque;checkVector(limits,motor_count_,"Invalid torque limits");for(double x:limits)positive(x,"Invalid torque limit");
    require(motor_count_==6,"Default trajectory gains require six joints");
    std::vector<double> kp{30,50,60,25,15,10},kd{3,5,6,2.5,1.5,1};
    auto current=getCurrentPos();
    for(int j=0;j<motor_count_;++j)require(std::abs(current[j]-trajectory.positions.front()[j])<=0.1,"Trajectory must start at the current position");
    auto start=std::chrono::steady_clock::now();
    try {
        for(size_t i=0;i<trajectory.positions.size();++i) {
            auto due=start+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(trajectory.timestamps[i]));
            while(std::chrono::steady_clock::now()<due) {
                if(cancel&&cancel()){set_stop();return false;}
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            if(cancel&&cancel()){set_stop();return false;}
            auto torque=clipTorque(getGravity(trajectory.positions[i]),limits);
            if(!posVelTorqueKpKd(trajectory.positions[i],trajectory.velocities[i],torque,kp,kd)){set_stop();return false;}
        }
    } catch(...) {set_stop();throw;}
    return true; // 保持末点；与 Python 一致，完成发送不等同于反馈已到位。
}
bool Panthera::moveL(const Eigen::Vector3d& position,const Eigen::Matrix3d* rotation,double duration,bool use_spline,const std::vector<double>& torque,const std::function<bool()>& cancel) {
    requireHardware();auto initial=getCurrentPos();auto fk=forwardKinematics(initial);
    CartesianPose start{fk.position,fk.rotation},end{position,rotation?*rotation:fk.rotation};
    auto path=computeCartesianPath({start,end},false,initial);
    if(path.fraction<1.0||path.positions.empty())return false; // 不执行未完成的路径。
    auto times=computeTimeParameterization(path.positions,duration);
    TimedTrajectory trajectory;
    if(use_spline)trajectory=smoothTrajectorySpline(path.positions,times);
    else {
        trajectory.positions=path.positions;trajectory.timestamps=times;
        trajectory.velocities.assign(path.positions.size(),std::vector<double>(motor_count_,0));
        for(size_t i=1;i+1<path.positions.size();++i)for(int j=0;j<motor_count_;++j)
            trajectory.velocities[i][j]=(path.positions[i+1][j]-path.positions[i-1][j])/(times[i+1]-times[i-1]);
    }
    // 平滑后再次校验，插值造成超限时拒绝，不静默裁剪笛卡尔路径。
    return executeTrajectory(trajectory,torque,cancel);
}

} // namespace panthera
