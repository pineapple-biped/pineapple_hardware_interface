#ifndef PINEAPPLE_MOTOR_CONFIG_HPP
#define PINEAPPLE_MOTOR_CONFIG_HPP

#include <cstdint>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

#include "yaml-cpp/yaml.h"
#include "../canfd/include/damiao.h"

struct MotorPosLimit {
    double lower;
    double upper;
};

// One platform = one USB2CANFD device (e.g. one leg, the wheel biped or the arm).
struct MotorConfig {
    std::string name;    // "<config path>" or "<config path> [<device name>]", for logs
    std::string dev_sn;  // USB2CANFD serial number, from scan_canfd_sn
    bool set_zero = false;
    bool have_imu = false;  // bring up the Xsens MTi and publish its orientation
    std::string imu_profile;  // IMU output rates (see src/imu/output_profile.hpp); empty = baseline
    std::vector<uint16_t> can_id_list;
    std::vector<uint16_t> mst_id_list;
    std::vector<int> motor_type;
    std::vector<double> motor_offset;
    std::vector<double> direction;
    std::vector<MotorPosLimit> pos_limit;
};

inline const std::unordered_map<std::string, int> kMotorTypeByName = {
    {"DM3507", damiao::DM3507},
    {"DM4310", damiao::DM4310},
    {"DM4310_48V", damiao::DM4310_48V},
    {"DM4340", damiao::DM4340},
    {"DM4340_48V", damiao::DM4340_48V},
    {"DM6006", damiao::DM6006},
    {"DM6248", damiao::DM6248},
    {"DM8006", damiao::DM8006},
    {"DM8009", damiao::DM8009},
    {"DM10010L", damiao::DM10010L},
    {"DM10010", damiao::DM10010},
    {"DMH3510", damiao::DMH3510},
    {"DMH6215", damiao::DMH6215},
    {"DMS3519", damiao::DMS3519},
    {"DMG6220", damiao::DMG6220},
};

// Value of `key` from the device node, else from the file's top level, else fallback.
template <typename T>
inline T DeviceOrFileValue(const YAML::Node &device, const YAML::Node &file, const char *key, T fallback)
{
    if (device[key]) return device[key].as<T>();
    if (file[key]) return file[key].as<T>();
    return fallback;
}

// Parse the motors of one USB2CANFD device. `where` names it in error messages.
// Returns false on any config error.
inline bool ParseMotorDevice(const YAML::Node &device, const YAML::Node &file, const std::string &where,
                             MotorConfig &motor_config)
{
    motor_config.dev_sn = device["dev_sn"] ? device["dev_sn"].as<std::string>() : "";
    if (motor_config.dev_sn.empty())
    {
        std::cerr << "Config error in " << where << ": dev_sn is missing or empty. "
                  << "Run ./scan_canfd_sn to list connected USB2CANFD serial numbers "
                  << "and fill the dev_sn field." << std::endl;
        return false;
    }

    // A device may override the file-wide set_zero. have_imu is optional: older
    // configs predate the field, and a robot without the MTi fitted should
    // still come up.
    motor_config.set_zero = DeviceOrFileValue(device, file, "set_zero", false);
    motor_config.have_imu = DeviceOrFileValue(device, file, "have_imu", false);
    // Checked by the bridge, so tools without the Xsens libs can still load configs.
    motor_config.imu_profile = DeviceOrFileValue(device, file, "imu_profile", std::string());
    for (const char *key : {"can_id", "mst_id", "motor_type", "motor_offset", "direction", "pos_limit"})
    {
        if (!device[key])
        {
            std::cerr << "Config error in " << where << ": " << key << " is missing" << std::endl;
            return false;
        }
    }
    motor_config.can_id_list = device["can_id"].as<std::vector<uint16_t>>();
    motor_config.mst_id_list = device["mst_id"].as<std::vector<uint16_t>>();
    for (const auto &type_node : device["motor_type"])
    {
        auto type_name = type_node.as<std::string>();
        auto it = kMotorTypeByName.find(type_name);
        if (it == kMotorTypeByName.end())
        {
            std::cerr << "Unknown motor_type \"" << type_name << "\" in " << where << std::endl;
            return false;
        }
        motor_config.motor_type.push_back(it->second);
    }
    motor_config.motor_offset = device["motor_offset"].as<std::vector<double>>();
    motor_config.direction = device["direction"].as<std::vector<double>>();
    for (const auto &limit : device["pos_limit"])
    {
        auto limit_pair = limit.as<std::vector<double>>();
        if (limit_pair.size() != 2)
        {
            std::cerr << "Config error in " << where << ": each pos_limit entry must be [lower, upper]"
                      << std::endl;
            return false;
        }
        motor_config.pos_limit.push_back({limit_pair[0], limit_pair[1]});
    }

    size_t num_motor = motor_config.can_id_list.size();
    if (num_motor == 0)
    {
        std::cerr << "Config error in " << where << ": can_id is empty" << std::endl;
        return false;
    }
    if (motor_config.mst_id_list.size() != num_motor ||
        motor_config.motor_type.size() != num_motor ||
        motor_config.motor_offset.size() != num_motor ||
        motor_config.direction.size() != num_motor ||
        motor_config.pos_limit.size() != num_motor)
    {
        std::cerr << "Config error in " << where << ": can_id, mst_id, motor_type, "
                  << "motor_offset, direction and pos_limit must all have the same length" << std::endl;
        return false;
    }
    // CAN IDs only need to be unique on one bus (one USB2CANFD), so the check
    // is per device: two legs on separate devices may reuse the same IDs.
    for (size_t i = 0; i < num_motor; i++)
    {
        for (size_t j = i + 1; j < num_motor; j++)
        {
            if (motor_config.can_id_list[i] == motor_config.can_id_list[j])
            {
                std::cerr << "Config error in " << where << ": can_id 0x" << std::hex
                          << motor_config.can_id_list[i] << std::dec << " is used twice on one bus"
                          << std::endl;
                return false;
            }
        }
    }
    return true;
}

// Load every USB2CANFD device a config file describes and append them to
// `devices` in joint order. A file either describes one device at its top level
// (config.yaml, config_arm.yaml) or lists several under `devices:`
// (config_v3.yaml: left_leg, right_leg). Returns false on any config error.
inline bool LoadMotorConfigs(const std::string &config_path, std::vector<MotorConfig> &devices)
{
    YAML::Node file = YAML::LoadFile(config_path);
    YAML::Node device_list = file["devices"];
    if (!device_list)
    {
        MotorConfig motor_config;
        motor_config.name = config_path;
        if (!ParseMotorDevice(file, file, config_path, motor_config)) return false;
        devices.push_back(std::move(motor_config));
        return true;
    }
    if (!device_list.IsSequence() || device_list.size() == 0)
    {
        std::cerr << "Config error in " << config_path << ": devices must be a non-empty list" << std::endl;
        return false;
    }
    for (size_t i = 0; i < device_list.size(); i++)
    {
        const YAML::Node &device = device_list[i];
        MotorConfig motor_config;
        std::string name = device["name"] ? device["name"].as<std::string>() : "device" + std::to_string(i);
        motor_config.name = config_path + " [" + name + "]";
        if (!ParseMotorDevice(device, file, motor_config.name, motor_config)) return false;
        devices.push_back(std::move(motor_config));
    }
    return true;
}

#endif
