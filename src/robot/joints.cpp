#include "robonex/robot/joints.hpp"

#include <stdexcept>


namespace robonex::robot {

namespace {

struct HardwareRow {
    int motor_id;
    const char* hardware_name;
    const char* motor_model;
    const char* group;
    double lower;
    double upper;
};

JointSpec make(const HardwareRow& row) {
    return JointSpec{row.motor_id, row.hardware_name, row.motor_model, row.group, row.lower, row.upper};
}

std::vector<JointSpec> build(const std::vector<HardwareRow>& rows) {
    std::vector<JointSpec> joints;
    for (const auto& row : rows) {
        joints.push_back(make(row));
    }
    return joints;
}

const JointSpec* find_in(const std::vector<JointSpec>& joints, int motor_id) {
    for (const auto& joint : joints) {
        if (joint.motor_id == motor_id) {
            return &joint;
        }
    }
    return nullptr;
}

}  // namespace

std::string JointSpec::channel() const { return channel_for_group(group); }

const std::vector<JointSpec>& actuated_joints() {
    static const std::vector<JointSpec> joints = build({
        {1, "left_hip_yaw", "rs02", "left_leg", -0.799361, 0.759218},
        {2, "left_hip_pitch", "rs03", "left_leg", -1.53938, 1.968731},
        {3, "left_hip_roll", "rs03", "left_leg", -2.513274, 0.225147},
        {4, "left_knee_pitch", "rs03", "left_leg", -1.092576, 0.0},
        {5, "left_ankle_upper", "rs02", "left_leg", -0.656244, 0.506145},
        {6, "left_ankle_lower", "rs02", "left_leg", -0.593412, 0.472984},
        {7, "right_hip_yaw", "rs02", "right_leg", -0.759218, 0.799361},
        {8, "right_hip_pitch", "rs03", "right_leg", -1.968731, 1.53938},
        {9, "right_hip_roll", "rs03", "right_leg", -0.225147, 2.513274},
        {10, "right_knee_pitch", "rs03", "right_leg", 0.0, 1.092576},
        {11, "right_ankle_upper", "rs02", "right_leg", -0.506145, 0.656244},
        {12, "right_ankle_lower", "rs02", "right_leg", -0.472984, 0.593412},
    });
    return joints;
}

const std::vector<JointSpec>& auxiliary_joints() {
    static const std::vector<JointSpec> joints = build({
        {16, "left_shoulder_pitch", "rs02", "left_arm", -1.483530, 3.054326},
        {17, "left_shoulder_roll", "rs10p", "left_arm", -1.535890, 0.052360},
        {18, "left_shoulder_yaw", "rs00", "left_arm", -1.535890, 1.466077},
        {19, "left_elbow", "rs00", "left_arm", -1.850049, 0.663225},
        {20, "left_wrist_roll", "rs05", "left_arm", -3.141593, 3.141593},
        {21, "right_shoulder_pitch", "rs02", "right_arm", -3.054326, 1.483530},
        {22, "right_shoulder_roll", "rs10p", "right_arm", -0.052360, 1.535890},
        {23, "right_shoulder_yaw", "rs00", "right_arm", -1.466077, 1.535890},
        {24, "right_elbow", "rs00", "right_arm", -0.663225, 1.850049},
        {25, "right_wrist_roll", "rs05", "right_arm", -3.141593, 3.141593},
        {26, "neck_yaw", "rs05", "head", -0.523599, 0.523599},
        {27, "neck_pitch", "rs05", "head", -0.324631, 0.591667},
    });
    return joints;
}

const std::vector<JointSpec>& all_motors() {
    static const std::vector<JointSpec> joints = [] {
        std::vector<JointSpec> all = actuated_joints();
        all.insert(all.end(), auxiliary_joints().begin(), auxiliary_joints().end());
        return all;
    }();
    return joints;
}

const JointSpec* joint_by_id(int motor_id) { return find_in(actuated_joints(), motor_id); }

const JointSpec* motor_by_id(int motor_id) { return find_in(all_motors(), motor_id); }

const JointSpec* joint_by_hardware_name(std::string_view hardware_name) {
    for (const auto& joint : actuated_joints()) {
        if (joint.hardware_name == hardware_name) {
            return &joint;
        }
    }
    return nullptr;
}

const std::vector<std::pair<std::string, std::string>>& hardware_name_aliases() {
    static const std::vector<std::pair<std::string, std::string>> aliases = {
        {"left_wrist_yaw", "left_wrist_roll"},
        {"right_wrist_yaw", "right_wrist_roll"},
    };
    return aliases;
}

const JointSpec* motor_by_hardware_name(std::string_view hardware_name) {
    for (const auto& [alias, name] : hardware_name_aliases()) {
        if (alias == hardware_name) {
            hardware_name = name;
            break;
        }
    }
    for (const auto& joint : all_motors()) {
        if (joint.hardware_name == hardware_name) {
            return &joint;
        }
    }
    return nullptr;
}

const std::vector<GroupIdRange>& group_id_ranges() {
    static const std::vector<GroupIdRange> ranges = {
        {"left_leg", 1, 7}, {"right_leg", 7, 13}, {"waist", 13, 16},
        {"left_arm", 16, 21}, {"right_arm", 21, 26}, {"head", 26, 29},
    };
    return ranges;
}

std::string channel_for_motor_id(int motor_id) {
    const JointSpec* joint = motor_by_id(motor_id);
    if (joint == nullptr) {
        throw std::invalid_argument("No CAN channel for motor ID " + std::to_string(motor_id));
    }
    return joint->channel();
}

std::vector<std::pair<std::string, std::vector<int>>> motor_ids_by_channel(const std::vector<JointSpec>& motors,
                                                                          const BusMap* mapping) {
    BusMap loaded;
    if (mapping == nullptr) {
        loaded = bus_map();
        mapping = &loaded;
    }
    std::vector<std::pair<std::string, std::vector<int>>> channels;
    for (const auto& joint : motors) {
        const std::string channel = channel_for_group(joint.group, mapping);
        auto found = channels.begin();
        while (found != channels.end() && found->first != channel) ++found;
        if (found == channels.end()) {
            channels.push_back({channel, {}});
            found = channels.end() - 1;
        }
        found->second.push_back(joint.motor_id);
    }
    return channels;
}

}  // namespace robonex::robot
