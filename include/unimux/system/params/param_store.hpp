/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief unimux 库文件:include/unimux/system/params/param_store.hpp
================================================================================
 */
#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/pal/ports/flash.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <type_traits>

// 参数仓库:运行时可改、断电保留。
//
// 语义:
//   - 不持有值,只持有「指向装配层真实变量的指针 + 名字 + 范围」。
//     上位机改参数直接改到真实变量,不需要「改完再 apply」,也不为每个参数分配存储。
//   - 写入按 min/max 钳位;不需要钳位时把范围设成浮点数的极值。
//   - save / load 走 pal::FlashPort,偏移相对 region 起点;镜像按名字哈希逐条校验并拒绝含 NaN 的条目,
//     任何一条不通过就整幅拒绝,不动装配层的变量。
//   - 全部静态分配,不经过堆。
namespace unimux::system
{
// 单个参数。T 目前只支持 float:覆盖 PID、限幅、零偏、采样率这些场景。
template <class T>
struct Param
{
    const char *name{nullptr};
    T *value{nullptr};    // 指向装配层的真实变量,不拷贝
    T min{};
    T max{};
};

class ParamStore
{
public:
    static constexpr std::size_t MAX_PARAMS = 32U;

    // 镜像布局:头部 16 字节 + 每条 8 字节(名字哈希 4 + 值 4),小端。
    static constexpr std::size_t HEADER_BYTES = 16U;
    static constexpr std::size_t ENTRY_BYTES = 8U;
    static constexpr std::size_t IMAGE_BYTES = HEADER_BYTES + MAX_PARAMS * ENTRY_BYTES;

    // 支持的最大最小可写单位;超过就返回 Unsupported。
    static constexpr std::size_t MAX_WRITE_UNIT = 32U;
    static constexpr std::size_t BUFFER_BYTES = IMAGE_BYTES + MAX_WRITE_UNIT;

    static constexpr std::uint32_t MAGIC = 0x5058'4D55U;    // "UMXP"
    static constexpr std::uint32_t VERSION = 1U;

    // 返回参数下标。空名字、空指针或 min > max 返回 InvalidArgument;
    // 名字重复返回 Busy;表已满返回 Overflow;T 不是 float 返回 Unsupported。
    template <class T>
    [[nodiscard]] core::Result<std::size_t> add(const Param<T> &param) noexcept
    {
        using core::Source;
        using core::StatusCode;

        if constexpr (!std::is_same_v<T, float>)
        {
            return {StatusCode::Unsupported, Source::System};
        }
        else
        {
            if (param.name == nullptr || param.name[0] == '\0' || param.value == nullptr ||
                param.min > param.max)
            {
                return {StatusCode::InvalidArgument, Source::System};
            }
            if (count_ >= MAX_PARAMS)
            {
                return {StatusCode::Overflow, Source::System};
            }
            if (find(param.name).is_ok())
            {
                return {StatusCode::Busy, Source::System};
            }

            Slot &slot = slots_[count_];
            slot = Slot{};
            slot.name = param.name;
            slot.value = param.value;
            slot.min = param.min;
            slot.max = param.max;
            return count_++;
        }
    }

    // 按名字查下标;不在表里返回 OutOfRange。
    [[nodiscard]] core::Result<std::size_t> find(std::string_view name) const noexcept
    {
        for (std::size_t index = 0U; index < count_; ++index)
        {
            if (std::string_view{slots_[index].name} == name)
            {
                return index;
            }
        }
        return {core::StatusCode::OutOfRange, core::Source::System};
    }

    // 写入并钳位到 [min, max]。下标越界或值是 NaN 返回 InvalidArgument / OutOfRange。
    [[nodiscard]] core::Status set_float(std::size_t index, float value) noexcept
    {
        using core::Source;
        using core::StatusCode;

        if (index >= count_)
        {
            return {StatusCode::OutOfRange, Source::System};
        }
        if (value != value)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        Slot &slot = slots_[index];
        *slot.value = clamp(value, slot.min, slot.max);
        return core::Ok;
    }

    [[nodiscard]] core::Result<float> get_float(std::size_t index) const noexcept
    {
        if (index >= count_)
        {
            return {core::StatusCode::OutOfRange, core::Source::System};
        }
        return *slots_[index].value;
    }

    [[nodiscard]] std::size_t count() const noexcept
    {
        return count_;
    }

    [[nodiscard]] const char *name(std::size_t index) const noexcept
    {
        return index < count_ ? slots_[index].name : nullptr;
    }

    // 把当前值写进 Flash。offset 必须是擦除单元的起始偏移,长度由本类按最小可写单位补齐。
    [[nodiscard]] core::Status save(pal::FlashPort &flash, std::size_t offset) noexcept
    {
        using core::Source;
        using core::StatusCode;

        const std::size_t unit = flash.write_unit();
        if (unit == 0U || unit > MAX_WRITE_UNIT)
        {
            return {StatusCode::Unsupported, Source::System};
        }
        if (offset % unit != 0U)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        const core::Result<pal::EraseUnit> erase_unit = flash.erase_unit_at(offset);
        if (!erase_unit.is_ok())
        {
            return erase_unit.status();
        }
        if (erase_unit.value().start != offset)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }

        const std::size_t padded = round_up(HEADER_BYTES + count_ * ENTRY_BYTES, unit);
        const std::size_t erase_bytes = round_up(padded, erase_unit.value().size);
        if (offset + erase_bytes > flash.size())
        {
            return {StatusCode::OutOfRange, Source::System};
        }

        std::memset(buffer_, 0, padded);
        put_u32(buffer_, MAGIC);
        put_u32(buffer_ + 4U, VERSION);
        put_u32(buffer_ + 8U, static_cast<std::uint32_t>(count_));
        put_u32(buffer_ + 12U, 0U);
        for (std::size_t index = 0U; index < count_; ++index)
        {
            std::uint8_t *entry = buffer_ + HEADER_BYTES + index * ENTRY_BYTES;
            put_u32(entry, name_hash(slots_[index].name));
            put_f32(entry + 4U, *slots_[index].value);
        }
        put_u32(buffer_ + 12U, crc32(buffer_, padded));

        const core::Status erased = flash.erase(offset, erase_bytes);
        if (!erased.is_ok())
        {
            return erased;
        }
        return flash.write(offset, buffer_, padded);
    }

    // 从 Flash 恢复。镜像不可用时返回 NotReady,校验和不符返回 ChecksumError,
    // 版本、条目数或名字哈希对不上或条目值是 NaN 返回 InvalidArgument;任何一种情况都不改装配层的变量。
    [[nodiscard]] core::Status load(const pal::FlashPort &flash, std::size_t offset) noexcept
    {
        using core::Source;
        using core::StatusCode;

        const std::size_t unit = flash.write_unit();
        if (unit == 0U || unit > MAX_WRITE_UNIT)
        {
            return {StatusCode::Unsupported, Source::System};
        }
        if (offset % unit != 0U)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }

        // 先读头部拿到条目数,再按镜像实际长度读一次。
        const std::size_t header_bytes = round_up(HEADER_BYTES, unit);
        core::Status status = flash.read(offset, buffer_, header_bytes);
        if (!status.is_ok())
        {
            return status;
        }
        if (get_u32(buffer_) != MAGIC)
        {
            return {StatusCode::NotReady, Source::System};
        }
        if (get_u32(buffer_ + 4U) != VERSION)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        if (get_u32(buffer_ + 8U) != static_cast<std::uint32_t>(count_))
        {
            return {StatusCode::InvalidArgument, Source::System};
        }

        const std::size_t padded = round_up(HEADER_BYTES + count_ * ENTRY_BYTES, unit);
        if (padded > header_bytes)
        {
            status = flash.read(offset, buffer_, padded);
            if (!status.is_ok())
            {
                return status;
            }
        }

        const std::uint32_t expected = get_u32(buffer_ + 12U);
        put_u32(buffer_ + 12U, 0U);
        if (crc32(buffer_, padded) != expected)
        {
            return {StatusCode::ChecksumError, Source::System};
        }

        // 先整幅校验,再改值:任何一条名字对不上都不动装配层的变量。
        for (std::size_t index = 0U; index < count_; ++index)
        {
            const std::uint8_t *entry = buffer_ + HEADER_BYTES + index * ENTRY_BYTES;
            if (get_u32(entry) != name_hash(slots_[index].name))
            {
                return {StatusCode::InvalidArgument, Source::System};
            }
            // NaN 会原样穿过 clamp():两次比较都是 false。Inf 已被钳位,只有 NaN 要在这里拦。
            const float value = get_f32(entry + 4U);
            if (value != value)
            {
                return {StatusCode::InvalidArgument, Source::System};
            }
        }
        for (std::size_t index = 0U; index < count_; ++index)
        {
            const std::uint8_t *entry = buffer_ + HEADER_BYTES + index * ENTRY_BYTES;
            Slot &slot = slots_[index];
            *slot.value = clamp(get_f32(entry + 4U), slot.min, slot.max);
        }
        return core::Ok;
    }

    void reset() noexcept
    {
        for (std::size_t index = 0U; index < MAX_PARAMS; ++index)
        {
            slots_[index] = Slot{};
        }
        count_ = 0U;
    }

private:
    static_assert(sizeof(float) == 4U, "镜像格式假定 float 是 4 字节");

    struct Slot
    {
        const char *name{nullptr};
        float *value{nullptr};
        float min{};
        float max{};
    };

    [[nodiscard]] static constexpr std::size_t round_up(std::size_t value, std::size_t unit) noexcept
    {
        return ((value + unit - 1U) / unit) * unit;
    }

    [[nodiscard]] static constexpr float clamp(float value, float min, float max) noexcept
    {
        return value < min ? min : (value > max ? max : value);
    }

    // FNV-1a 32 位:名字不落进 Flash,只留哈希。
    [[nodiscard]] static std::uint32_t name_hash(const char *name) noexcept
    {
        std::uint32_t hash = 0x811C'9DC5U;
        for (const char *cursor = name; *cursor != '\0'; ++cursor)
        {
            hash ^= static_cast<std::uint8_t>(*cursor);
            hash *= 0x0100'0193U;
        }
        return hash;
    }

    // CRC-32(反射多项式 0xEDB88320),逐位实现,不占表。
    [[nodiscard]] static std::uint32_t crc32(const std::uint8_t *data, std::size_t size) noexcept
    {
        std::uint32_t crc = 0xFFFF'FFFFU;
        for (std::size_t index = 0U; index < size; ++index)
        {
            crc ^= data[index];
            for (int bit = 0; bit < 8; ++bit)
            {
                crc = (crc >> 1U) ^ (0xEDB8'8320U & (0U - (crc & 1U)));
            }
        }
        return ~crc;
    }

    static void put_u32(std::uint8_t *out, std::uint32_t value) noexcept
    {
        out[0] = static_cast<std::uint8_t>(value & 0xFFU);
        out[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
        out[2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
        out[3] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
    }

    [[nodiscard]] static std::uint32_t get_u32(const std::uint8_t *in) noexcept
    {
        return static_cast<std::uint32_t>(in[0]) | (static_cast<std::uint32_t>(in[1]) << 8U) |
               (static_cast<std::uint32_t>(in[2]) << 16U) |
               (static_cast<std::uint32_t>(in[3]) << 24U);
    }

    static void put_f32(std::uint8_t *out, float value) noexcept
    {
        std::uint32_t bits = 0U;
        std::memcpy(&bits, &value, sizeof(bits));
        put_u32(out, bits);
    }

    [[nodiscard]] static float get_f32(const std::uint8_t *in) noexcept
    {
        const std::uint32_t bits = get_u32(in);
        float value = 0.0F;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }

    Slot slots_[MAX_PARAMS]{};
    std::size_t count_{0U};
    std::uint8_t buffer_[BUFFER_BYTES]{};
};
}    // namespace unimux::system
