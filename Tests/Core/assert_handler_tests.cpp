// 断言失败处理链:处理器必须在 assert_fail 终止进程之前被调用。
// 进程由处理器自己结束,所以本测试按输出标记判定通过,不看退出码。
#include "unimux/core/assert.hpp"

#include <cstdio>
#include <cstdlib>

namespace
{
void on_fatal() noexcept
{
    std::fputs("fatal_handler_called\n", stdout);
    std::fflush(stdout);
    std::exit(0);
}
}    // namespace

int main()
{
    unimux::core::set_fatal_handler(&on_fatal);
    UNIMUX_ASSERT(false);
}
