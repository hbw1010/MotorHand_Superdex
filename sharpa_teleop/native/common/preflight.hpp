#pragma once
#include <stdexcept>

namespace motorhand::native {
// 仅用于设备明确报告失能、尚未尝试任何输出且连接清理成功的启动拒绝。
// 与 Web 服务的专用退出码保持一致，不能凭报错文案或未收到首帧推断。
struct PreflightRejected final : std::runtime_error {
    using std::runtime_error::runtime_error;
    static constexpr int exit_code = 20;
};
} // namespace motorhand::native
