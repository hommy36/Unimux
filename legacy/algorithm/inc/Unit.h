#ifndef UNIT_H
#define UNIT_H

// ============================= 常量定义 ==============================

constexpr float UNIT_PI = 3.14159265358979323846f;
constexpr float STANDARD_GRAVITY_MPS2 = 9.80665f;

constexpr float SQRT_2 = 1.41421356f;

// ============================= 换算函数 ==============================

constexpr float Deg_To_Rad(const float deg)
{
    return deg * (UNIT_PI / 180.0f);
}

constexpr float Rad_To_Deg(const float rad)
{
    return rad * (180.0f / UNIT_PI);
}

constexpr float Rpm_To_Rads(const float rpm)
{
    return rpm * (2.0f * UNIT_PI / 60.0f);
}

constexpr float Rads_To_Rpm(const float rads)
{
    return rads * (60.0f / (2.0f * UNIT_PI));
}

constexpr float Dps_To_Rads(const float dps)    // dps:数据手册陀螺仪常见量纲,度每秒
{
    return Deg_To_Rad(dps);
}

constexpr float Rads_To_Dps(const float rads)
{
    return Rad_To_Deg(rads);
}

constexpr float G_To_Mps2(const float g)
{
    return g * STANDARD_GRAVITY_MPS2;
}

constexpr float Mps2_To_G(const float mps2)
{
    return mps2 / STANDARD_GRAVITY_MPS2;
}

#endif /* UNIT_H */
