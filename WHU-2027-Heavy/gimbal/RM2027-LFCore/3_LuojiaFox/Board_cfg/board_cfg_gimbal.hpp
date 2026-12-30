#pragma once
//编译云台板：mingw32-make board-gimbal -j4
// 云台 CAN3 收发与采样状态见 g_gimbal_status
namespace board_cfg {

constexpr RoleConfig kConfig = {
    BoardRole::kAimGimbal, // role

    10U, // self_board_id
    9U, // peer_board_id

    false, // has_chassis
    false, // has_yaw (CAN2 on the chassis)
    false, // has_pitch (CAN2 on the chassis)
    true, // has_shooter

    false, // has_rc_receiver
    false, // has_referee
    true, // has_mini_pc

    RcSource::kBoardLink, // rc_source
    50U, // link_timeout_ms
};

} // namespace board_cfg
