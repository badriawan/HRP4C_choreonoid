#include <cnoid/BodyMotion>
#include <cnoid/ForceSensor>
#include <cnoid/SimpleController>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr int jointCount = 32;

struct JointControl {
    cnoid::Link* link;
    double kp;
    double kd;
};

// Tune the baseline joint-space PD gains by the segments in HRP4C.body.
JointControl jointControl(cnoid::Link* link, double scale)
{
    const auto& name = link->name();
    if(name.find("TOE_") != std::string::npos || name.find("WRIST_") != std::string::npos || name.starts_with("NECK_")){
        return {link, 28.0 * scale, 0.8 * scale};
    }
    if(name.find("SHOULDER_") != std::string::npos || name.find("ELBOW_") != std::string::npos){
        return {link, 65.0 * scale, 2.0 * scale};
    }
    return {link, 140.0 * scale, 4.5 * scale};
}

double parseNumber(const std::string& value)
{
    std::size_t length = 0;
    const double number = std::stod(value, &length);
    if(length != value.size() || !std::isfinite(number)){
        throw std::invalid_argument("Invalid number: " + value);
    }
    return number;
}

double verticalForce(const cnoid::ForceSensor& sensor)
{
    return (sensor.link()->R() * sensor.R_local() * sensor.force()).z();
}

class HRP4CTrajectoryController : public cnoid::SimpleController {
public:
    bool initialize(cnoid::SimpleControllerIO* io) override
    {
        try {
            setup(io);
            return true;
        } catch(const std::exception& error) {
            io->os() << "HRP4CTrajectoryController: " << error.what() << '\n';
            return false;
        }
    }

    bool control() override
    {
        const double time = io_->currentTime();
        const double rate = reference_->frameRate();
        const int last = reference_->numFrames() - 1;
        const double elapsed = track_ ? std::max(0.0, time - settle_) : 0.0;
        const double frame = std::min(elapsed * rate, static_cast<double>(last));
        const int lower = static_cast<int>(frame);
        const auto before = reference_->frame(lower);
        const auto after = reference_->frame(std::min(lower + 1, last));
        const bool moving = track_ && time >= settle_ && lower < last;

        double sumSquares = 0.0;
        double maxError = 0.0;
        double maxEffortRatio = 0.0;
        int saturated = 0;

        for(int id = 0; id < jointCount; ++id){
            const auto& joint = joints_[id];
            auto& link = *joint.link;
            const double desired = std::lerp(before[id], after[id], frame - lower);
            const double desiredVelocity = moving ? (after[id] - before[id]) * rate : 0.0;
            const double error = desired - link.q();
            const double effort = joint.kp * error + joint.kd * (desiredVelocity - link.dq());
            link.u() = std::clamp(effort, link.u_lower(), link.u_upper());

            saturated += effort < link.u_lower() || effort > link.u_upper();
            sumSquares += error * error;
            maxError = std::max(maxError, std::abs(error));
            const double effortRatio = link.u() >= 0.0 ? link.u() / link.u_upper() : link.u() / link.u_lower();
            maxEffortRatio = std::max(maxEffortRatio, effortRatio);
        }

        if(log_.is_open()){
            const double tilt = std::acos(std::clamp(root_->R()(2, 2), -1.0, 1.0));
            log_ << time << ',' << frame / rate << ',' << std::sqrt(sumSquares / jointCount) << ','
                 << maxError << ',' << saturated << ',' << maxEffortRatio << ','
                 << root_->p().z() << ',' << tilt << ','
                 << verticalForce(*leftSensor_) << ',' << verticalForce(*rightSensor_) << '\n';
        }
        // The simulator owns the run duration, including the optional settle period.
        return true;
    }

    void stop() override
    {
        log_.close();
    }

private:
    void setup(cnoid::SimpleControllerIO* io)
    {
        io_ = io;
        track_ = false;
        settle_ = 0.0;
        double gainScale = 1.0;
        std::string motionPath;
        std::string logPath;

        for(const auto& option : io->options()){
            const auto split = option.find('=');
            if(split == std::string::npos){
                throw std::invalid_argument("Expected an option in key=value form: " + option);
            }
            const auto key = option.substr(0, split);
            const auto value = option.substr(split + 1);
            if(key == "motion"){
                motionPath = value;
            } else if(key == "log"){
                logPath = value;
            } else if(key == "mode" && (value == "hold" || value == "track")){
                track_ = (value == "track");
            } else if(key == "gain"){
                gainScale = parseNumber(value);
            } else if(key == "settle"){
                settle_ = parseNumber(value);
            } else {
                throw std::invalid_argument("Unknown option or invalid value: " + option);
            }
        }
        if(motionPath.empty() || gainScale <= 0.0 || settle_ < 0.0){
            throw std::invalid_argument("A motion path, positive gain and nonnegative settle time are required");
        }

        cnoid::BodyMotion motion;
        if(!motion.load(motionPath)){
            throw std::runtime_error("Could not load " + motionPath + ": " + motion.seqMessage());
        }
        motion.updateJointPosSeqWithBodyStateSeq();
        reference_ = motion.jointPosSeq();
        if(reference_->numParts() != jointCount || reference_->numFrames() == 0 ||
           !std::isfinite(reference_->frameRate()) || reference_->frameRate() <= 0.0){
            throw std::runtime_error("Expected a nonempty BodyMotion with 32 joints and a valid frame rate");
        }

        auto* body = io->body();
        if(body->numJoints() != jointCount){
            throw std::runtime_error("Expected the 32-joint HRP-4C model");
        }
        joints_.clear();
        for(int id = 0; id < jointCount; ++id){
            auto* link = body->joint(id);
            if(!link || link->jointId() != id || !link->isRevoluteJoint() || !link->hasJointEffortLimits() ||
               !std::isfinite(link->u_lower()) || !std::isfinite(link->u_upper()) ||
               link->u_lower() >= 0.0 || link->u_upper() <= 0.0){
                throw std::runtime_error("Missing revolute joint or finite effort limits at joint ID " + std::to_string(id));
            }
            joints_.push_back(jointControl(link, gainScale));
        }
        for(int index = 0; index < reference_->numFrames(); ++index){
            const auto frame = reference_->frame(index);
            for(int id = 0; id < jointCount; ++id){
                if(!std::isfinite(frame[id])){
                    throw std::runtime_error("Nonfinite joint target at frame " + std::to_string(index));
                }
            }
        }

        if(log_.is_open()){
            log_.close();
        }
        if(!logPath.empty()){
            root_ = body->rootLink();
            leftSensor_ = body->findDevice<cnoid::ForceSensor>("lfsensor");
            rightSensor_ = body->findDevice<cnoid::ForceSensor>("rfsensor");
            if(!leftSensor_ || !rightSensor_){
                throw std::runtime_error("Could not find the HRP-4C foot force sensors");
            }
            log_.open(logPath);
            if(!log_){
                throw std::runtime_error("Could not write " + logPath);
            }
            log_ << std::setprecision(12)
                 << "time_s,reference_time_s,rmse_rad,max_error_rad,saturated_joints,max_effort_ratio,"
                 << "waist_height_m,waist_tilt_rad,left_foot_sensor_world_z_n,right_foot_sensor_world_z_n\n";
            io->enableInput(root_, cnoid::Link::LinkPosition);
            io->enableInput(leftSensor_->link(), cnoid::Link::LinkPosition);
            io->enableInput(rightSensor_->link(), cnoid::Link::LinkPosition);
            io->enableInput(leftSensor_);
            io->enableInput(rightSensor_);
        }

        for(const auto& joint : joints_){
            joint.link->setActuationMode(cnoid::Link::JointEffort);
            io->enableInput(joint.link, cnoid::Link::JointDisplacement | cnoid::Link::JointVelocity);
            io->enableOutput(joint.link);
        }
    }

    cnoid::SimpleControllerIO* io_ = nullptr;
    cnoid::Link* root_ = nullptr;
    cnoid::ForceSensor* leftSensor_ = nullptr;
    cnoid::ForceSensor* rightSensor_ = nullptr;
    std::shared_ptr<cnoid::MultiValueSeq> reference_;
    std::vector<JointControl> joints_;
    std::ofstream log_;
    bool track_ = false;
    double settle_ = 0.0;
};

}

CNOID_IMPLEMENT_SIMPLE_CONTROLLER_FACTORY(HRP4CTrajectoryController)
