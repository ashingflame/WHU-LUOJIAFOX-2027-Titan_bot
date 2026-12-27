#pragma once

namespace board_cfg {

constexpr RoleConfig kConfig = {
    BoardRole::kChassisYaw, // role

    9U, // self_board_id
    10U, // peer_board_id

    true, // has_chassis
    false, // has_yaw
    false, // has_pitch
    false, // has_shooter

    true, // has_rc_receiver
    false, // has_referee
    false, // has_mini_pc

    RcSource::kDirect, // rc_source
    200U, // link_timeout_ms
};

} // namespace board_cfg
