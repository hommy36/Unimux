#ifndef STATISTICS_H
#define STATISTICS_H

#include <cstdint>

/*
 * 在线统计,两个类分工:
 * FullStatistics       全历史等权,校准/静态精度评估用(零偏、噪声要"从开机到现在"的全量统计)
 * FadeStatistics  指数遗忘,只看"最近 n 秒"的短期波动,运行期监测用
 * 都不保存历史样本,O(1) 内存,高频传感器流上可持续 update。
 */

// Welford 在线均值/方差:全历史等权,样本方差带 n-1 贝塞尔校正
class FullStatistics
{
public:
    void reset();                               // 重置样本数量、平均值和离差平方和
    bool update(float sample);                  // 加入一个新样本,无效样本返回 false

    uint32_t get_sample_count() const;
    float get_average() const;
    float get_sample_variance() const;          // 样本方差,分母 n-1;不足两个样本返回 0
    float get_population_variance() const;      // 总体方差,分母 n;无样本返回 0
    float get_standard_deviation() const;       // 样本标准差
    float get_average_standard_error() const;   // 平均值标准误差 std/sqrt(n)

private:
    uint32_t sample_count_ = 0U;
    float average_ = 0.0f;
    float squared_deviation_sum_ = 0.0f;        // 样本相对平均值的离差平方和
};

// 指数遗忘在线均值/方差:历史信息经过 tau 秒后权重约剩 exp(-1),给出的是指数加权总体方差,不做 n-1 校正
class FadeStatistics
{
public:
    bool init(float time_constant_s);           // 设置遗忘时间常数(s)并清空统计,非法参数返回 false
    void reset();                               // 清空已有样本,保留时间常数

    bool update(float sample, float dt_s);      // dt_s 为距上一样本的时间(s);无效输入返回 false

    bool is_configured() const;                 // 是否已成功 init()
    bool has_value() const;                     // 是否已有至少一个有效样本
    uint32_t get_sample_count() const;
    float get_time_constant_s() const;
    float get_average() const;
    float get_population_variance() const;
    float get_standard_deviation() const;

private:
    float time_constant_s_ = 0.0f;
    float average_ = 0.0f;
    float variance_ = 0.0f;
    uint32_t sample_count_ = 0U;
    bool configured_ = false;
    bool has_value_ = false;
};

#endif /* STATISTICS_H */
