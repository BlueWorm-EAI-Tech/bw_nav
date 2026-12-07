#ifndef BW_SERIAL__V3_ARM_STARTUP_PRESET_HPP_
#define BW_SERIAL__V3_ARM_STARTUP_PRESET_HPP_

#include "protocol.hpp"

namespace bw_serial
{

// One-time defaults for the full-body V3 command, in wire coordinates.
// If auto-detection delays application, an earlier teleop input takes precedence
// for the fields it owns. Joint and gripper commands arrive on separate topics.
class V3ArmStartupPreset
{
public:
    explicit V3ArmStartupPreset(bool enabled = false)
        : seed_arm_axes_(enabled), seed_grippers_(enabled)
    {
    }

    void accept_arm_command() { seed_arm_axes_ = false; }
    void accept_gripper_command() { seed_grippers_ = false; }

    void apply(MantisCommandV3_t & command)
    {
        if (seed_arm_axes_)
        {
            command.left_joint_pos_0 = -0.11879F;
            command.left_joint_pos_1 = -0.00418418F;
            command.left_joint_pos_2 = 0.0077317F;
            command.left_joint_pos_3 = 1.38256F;
            command.left_joint_pos_4 = -0.00811519F;
            command.left_joint_pos_5 = 0.347329F;
            command.left_joint_pos_6 = 0.0012487F;
            command.right_joint_pos_0 = -0.15179F;
            command.right_joint_pos_1 = 0.0778465F;
            command.right_joint_pos_2 = 0.014894F;
            command.right_joint_pos_3 = 1.38294F;
            command.right_joint_pos_4 = -0.00146807F;
            command.right_joint_pos_5 = 0.446685F;
            command.right_joint_pos_6 = -0.00123962F;
            seed_arm_axes_ = false;
        }
        if (seed_grippers_)
        {
            command.left_joint_pos_7 = 0.0F;
            command.right_joint_pos_7 = 0.0F;
            seed_grippers_ = false;
        }
    }

private:
    bool seed_arm_axes_;
    bool seed_grippers_;
};

}  // namespace bw_serial

#endif  // BW_SERIAL__V3_ARM_STARTUP_PRESET_HPP_
