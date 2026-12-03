#include "pineapple_sdk2_bridge.h"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace {

// IMU output rates: PINEAPPLE_IMU_PROFILE if set, else the imu_profile of the
// configs that enable the IMU (they must agree), else baseline. Throws on a
// conflict or an unknown name, before any motor is enabled.
ImuOutputProfile ResolveImuProfile(const vector<MotorConfig> &platform_configs)
{
    std::string name;
    std::string source = "default";
    for (const auto &cfg : platform_configs)
    {
        if (!cfg.have_imu || cfg.imu_profile.empty()) continue;
        if (!name.empty() && cfg.imu_profile != name)
        {
            throw std::runtime_error("Config error: " + source + " sets imu_profile " + name + " but " +
                                     cfg.name + " sets " + cfg.imu_profile);
        }
        if (name.empty())
        {
            name = cfg.imu_profile;
            source = cfg.name;
        }
    }
    const char *env = std::getenv("PINEAPPLE_IMU_PROFILE");
    if (env != nullptr && *env != '\0')
    {
        name = env;
        source = "PINEAPPLE_IMU_PROFILE";
    }
    if (name.empty()) name = "baseline";

    ImuOutputProfile profile;
    try
    {
        profile = imuOutputProfile(name);
    }
    catch (const std::invalid_argument &e)
    {
        throw std::runtime_error("Config error (" + source + "): " + e.what());
    }
    std::cout << "[imu] profile=" << name << " q/gyro/accel_hz=" << profile.hz[0] << "/" << profile.hz[1]
              << "/" << profile.hz[2] << " (from " << source << ")" << std::endl;
    return profile;
}

} // namespace

PineappleSdk2Bridge::PineappleSdk2Bridge(const vector<MotorConfig> &platform_configs)
{
    xsens_imu_data = std::make_shared<ImuSharedData>();

    // The MTi is a robot-level device, not a per-platform one: any config that
    // declares it turns it on, so argument order cannot change whether
    // orientation gets published.
    have_imu_ = std::any_of(platform_configs.begin(), platform_configs.end(),
                            [](const MotorConfig &cfg) { return cfg.have_imu; });
    if (have_imu_ && !InitXsensIMU(ResolveImuProfile(platform_configs))) {
        CloseXsensIMU();
        throw std::runtime_error("IMU startup check failed; motors were not enabled");
    }
    if (!have_imu_) {
        // Publish a valid identity rather than the IDL's default {0,0,0,0},
        // which NaNs any consumer that normalizes the quaternion.
        low_state_go_.imu_state().quaternion()[0] = 1.0f;
    }

    dm_data_lists_.reserve(platform_configs.size());

    for (const auto &cfg : platform_configs)
    {
        size_t ctrl_idx = motor_controls_.size();
        dm_data_lists_.emplace_back();
        auto &dm_data = dm_data_lists_.back();
        for (size_t i = 0; i < cfg.can_id_list.size(); i++)
        {
            dm_data.push_back(damiao::DmActData{.motorType = static_cast<damiao::DM_Motor_Type>(cfg.motor_type[i]),
            .mode = damiao::MIT_MODE,
            .can_id=static_cast<uint16_t>(cfg.can_id_list[i]),
            .mst_id=static_cast<uint16_t>(cfg.mst_id_list[i])});
            ctrl_of_motor_.push_back(ctrl_idx);
        }
        motor_controls_.push_back(std::make_shared<damiao::Motor_Control>(nom_baud,dat_baud,
          cfg.dev_sn,&dm_data));

        can_id_list.insert(can_id_list.end(), cfg.can_id_list.begin(), cfg.can_id_list.end());
        mst_id_list.insert(mst_id_list.end(), cfg.mst_id_list.begin(), cfg.mst_id_list.end());
        motor_type.insert(motor_type.end(), cfg.motor_type.begin(), cfg.motor_type.end());
        motor_offset.insert(motor_offset.end(), cfg.motor_offset.begin(), cfg.motor_offset.end());
        direction.insert(direction.end(), cfg.direction.begin(), cfg.direction.end());
        pos_limit_.insert(pos_limit_.end(), cfg.pos_limit.begin(), cfg.pos_limit.end());

        if (cfg.set_zero)
        {
            for (auto can_id : cfg.can_id_list)
            {
                motor_controls_[ctrl_idx]->set_zero_position(*motor_controls_[ctrl_idx]->getMotor(can_id));
            }
        }
    }
    num_motor_ = can_id_list.size();

    last_fault_recovery_time_.resize(num_motor_, std::chrono::steady_clock::now());
    last_disconnect_log_time_.resize(num_motor_, std::chrono::steady_clock::now());

    low_cmd_go_suber_.reset(new ChannelSubscriber<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD));
    low_cmd_go_suber_->InitChannel(bind(&PineappleSdk2Bridge::LowCmdGoHandler, this, placeholders::_1), 1);

    low_state_go_puber_.reset(new ChannelPublisher<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    low_state_go_puber_->InitChannel();

    init_time_ = std::chrono::steady_clock::now();
    last_poll_time_ = init_time_;
    lowStatePuberThreadPtr = CreateRecurrentThreadEx("lowstate", UT_CPU_ID_NONE, 2000, &PineappleSdk2Bridge::PublishLowStateGo, this);

}

PineappleSdk2Bridge::~PineappleSdk2Bridge()
{
    is_running = false;


    if (low_cmd_go_suber_) {
        low_cmd_go_suber_->CloseChannel();
    }

    if (lowStatePuberThreadPtr) {
        std::static_pointer_cast<RecurrentThread>(lowStatePuberThreadPtr)->Wait(1000000);
        lowStatePuberThreadPtr.reset();
    }

    CloseXsensIMU();

}

void PineappleSdk2Bridge::SetMotorToZero()
{
    for (int i = 0; i < num_motor_; i++)
    {
        CtrlOf(i)->set_zero_position(*CtrlOf(i)->getMotor(can_id_list[i]));
    }
}

void PineappleSdk2Bridge::LowCmdGoHandler(const void *msg)
{
    if (!is_running) return;
    const unitree_go::msg::dds_::LowCmd_ *cmd = (const unitree_go::msg::dds_::LowCmd_ *)msg;
    for (int i = 0; i < num_motor_; i++)
    {
        auto motor = CtrlOf(i)->getMotor(can_id_list[i]);
        uint8_t err = motor->Get_ERR();
        if (err > 1) continue;

        double raw_cmd_q = cmd->motor_cmd()[i].q();
        double cur_pos = (motor->Get_Position() - motor_offset[i]) * direction[i];

        // Only snap the command to the limit once both the current joint pos and
        // the incoming cmd have reached the same side of the constraint, so cmds
        // that move away from the limit are still passed through unclamped.
        double joint_cmd_q = raw_cmd_q;
        if (cur_pos >= pos_limit_[i].upper && raw_cmd_q >= pos_limit_[i].upper)
        {
            joint_cmd_q = pos_limit_[i].upper;
        }
        else if (cur_pos <= pos_limit_[i].lower && raw_cmd_q <= pos_limit_[i].lower)
        {
            joint_cmd_q = pos_limit_[i].lower;
        }

        double cmd_q = joint_cmd_q * direction[i] + motor_offset[i];
        double cmd_dq = cmd->motor_cmd()[i].dq() * direction[i];
        double cmd_tau = cmd->motor_cmd()[i].tau() * direction[i];

        CtrlOf(i)->control_mit(*motor, cmd->motor_cmd()[i].kp(), cmd->motor_cmd()[i].kd(),
                                                            cmd_q, cmd_dq, cmd_tau);
    }
}

void PineappleSdk2Bridge::PublishLowStateGo()
{
    if (!is_running) return;

    auto poll_now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(poll_now - last_poll_time_).count() >= poll_interval_sec_)
    {
        last_poll_time_ = poll_now;
        for (int i = 0; i < num_motor_; i++)
        {
            auto motor = CtrlOf(i)->getMotor(can_id_list[i]);
            if (motor->GetTimeSinceLastFeedback() >= poll_interval_sec_)
            {
                CtrlOf(i)->refresh_motor_status(*motor);
            }
        }
    }

    for (uint16_t i = 0;i < num_motor_; i++)
    {
        auto motor = CtrlOf(i)->getMotor(can_id_list[i]);
        const auto feedback = motor->GetFeedback();
        double pos = feedback.q;
        double vel = feedback.dq;
        double tau = feedback.tau;
        uint8_t err = feedback.error;

        low_state_go_.motor_state()[i].q() = (pos - motor_offset[i]) * direction[i];
        low_state_go_.motor_state()[i].dq() = vel * direction[i];
        low_state_go_.motor_state()[i].tau_est() = tau * direction[i];
        low_state_go_.motor_state()[i].mode() = err;
        low_state_go_.motor_state()[i].temperature() = static_cast<uint8_t>(feedback.t_mos);

        if (!IsMotorConnected(i)) {
            auto now = std::chrono::steady_clock::now();
            double since_init = std::chrono::duration<double>(now - init_time_).count();
            double log_elapsed = std::chrono::duration<double>(now - last_disconnect_log_time_[i]).count();
            // Stay quiet during the startup grace window so motors have time to
            // report in before we declare them disconnected.
            if (since_init >= init_grace_sec_ && log_elapsed >= 2.0) {
                last_disconnect_log_time_[i] = now;
                std::cerr << "[Motor " << i << " CAN_ID=0x" << std::hex << can_id_list[i]
                          << std::dec << "] not connected (no feedback received)" << std::endl;
            }
        } else if (err > 1) {
            HandleMotorFault(i);
        }
    }
    
    if (have_imu_)
    {
        // One snapshot, so quaternion components can never be mixed across
        // two different device samples.
        const ImuSample imu = xsens_imu_data->load();

        for (int i = 0; i < 4; i++) {
            low_state_go_.imu_state().quaternion()[i] = imu.quaternion[i];
        }
        for (int i = 0; i < 3; i++) {
            low_state_go_.imu_state().gyroscope()[i] = imu.gyro[i];
            low_state_go_.imu_state().accelerometer()[i] = imu.accel[i];
        }
    }
    low_state_go_puber_->Write(low_state_go_);

}

bool PineappleSdk2Bridge::InitXsensIMU(const ImuOutputProfile &profile)
{
    xsens_control = XsControl::construct();
    XsPortInfoArray xsens_portInfoArray = XsScanner::scanPorts();
    for (auto const &portInfo : xsens_portInfoArray)
    {
        if (portInfo.deviceId().isMti() || portInfo.deviceId().isMtig())
        {
            xsens_mtPort = portInfo;
            break;
        }
    }
    if (xsens_mtPort.empty()) {
        std::cerr << "No MTi device found." << std::endl;
        return false;
    }
    if (!xsens_control->openPort(xsens_mtPort.portName().toStdString(), xsens_mtPort.baudrate())) {
        std::cerr << "Could not open IMU port." << std::endl;
        return false;
    }
    // Get the device object
    cout << "Found a device with ID: " << xsens_mtPort.deviceId().toString().toStdString() << " @ port: " << xsens_mtPort.portName().toStdString() << ", baudrate: " << XsBaud::rateToNumeric(xsens_mtPort.baudrate()) << endl;
	xsens_device = xsens_control->device(xsens_mtPort.deviceId());
	assert(xsens_device != 0);

	cout << "Device: " << xsens_device->productCode().toStdString() << ", with ID: " << xsens_device->deviceId().toString() << " opened." << endl;

    xsens_callback.setTarget(xsens_imu_data);
    xsens_device->addCallbackHandler(&xsens_callback);
    if (!configureXsens(*xsens_device, profile, xsens_mtPort.baudrate())) {
        std::cerr << "IMU configuration/readback failed." << std::endl;
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!verifyImuDelivery(*xsens_imu_data, profile, 1.0)) {
        std::cerr << "IMU delivery check failed." << std::endl;
        return false;
    }
    return true;
}

bool PineappleSdk2Bridge::IsMotorConnected(int motor_idx) const
{
    auto motor = CtrlOf(motor_idx)->getMotor(can_id_list[motor_idx]);
    return motor->GetTimeSinceLastFeedback() < feedback_timeout_sec_;
}

void PineappleSdk2Bridge::HandleMotorFault(int i)
{
    auto now = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(now - last_fault_recovery_time_[i]).count();
    if (elapsed < 2.0) {
        return;
    }
    last_fault_recovery_time_[i] = now;

    uint8_t err = CtrlOf(i)->getMotor(can_id_list[i])->Get_ERR();
    std::cerr << "[Motor " << i << " CAN_ID=0x" << std::hex << can_id_list[i]
              << "] fault ERR=0x" << static_cast<int>(err) << std::dec
              << " — sending clear+enable" << std::endl;

    CtrlOf(i)->control_cmd(can_id_list[i], 0xFB);
    usleep(5000);
    CtrlOf(i)->control_cmd(can_id_list[i], 0xFC);
}

void PineappleSdk2Bridge::CloseXsensIMU()
{
    if (xsens_control == nullptr) return;
    if (!xsens_mtPort.empty()) {
        xsens_control->closePort(xsens_mtPort.portName().toStdString());
    }
    xsens_control->destruct();
    xsens_control = nullptr;
}

