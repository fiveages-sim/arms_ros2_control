//
// Basic Joint Controller - StateHold Implementation
//
#include "basic_joint_controller/FSM/StateHold.h"

namespace basic_joint_controller
{
    arms_controller_common::FSMStateName StateHold::checkChange()
    {
        // Check FSM command for state transition
        // Supports: HOLD -> HOME (command 1), HOLD -> MOVEJ (command 3,4)
        // 5 = arm COMPLIANCE：默认也让 basic controller（灵巧手/夹爪）进入 MOVEJ，
        // 这样 COMPLIANCE 期间可直接向 <hand>/target_joint_position 发指令。
        switch (ctrl_interfaces_.fsm_command_)
        {
        case 1:
            return arms_controller_common::FSMStateName::HOME;
        case 3:
        case 4:
        case 5:
            return arms_controller_common::FSMStateName::MOVEJ;
        default:
            return arms_controller_common::FSMStateName::HOLD;
        }
    }
} // namespace basic_joint_controller
