// 编译探针:捕获超过内联负载时必须编译失败。
// 本文件不参与常规构建,只有 ctest 的 callback_overflow_probe 会拉起来;
// 它「编译失败」才说明约束生效,详见 Tests/CMakeLists.txt 末尾。
#include "unimux/core/callback.hpp"

namespace
{
struct OverBudget
{
    int a{0};
    int b{0};
    int c{0};
    int d{0};
    int e{0};
};

void probe()
{
    const OverBudget payload{};
    // 五个 int = 20 字节,超过默认 16 字节的内联负载
    const unimux::core::Callback<void()> callback{[payload] { (void)payload; }};
    (void)callback;
}
}    // namespace
