# matrix.hpp

定长矩阵。尺寸由模板参数决定，行主序，元素一律 `float`，内联存储、无内部堆分配。

```cpp
template <std::size_t Rows, std::size_t Cols>
struct Matrix {
    std::array<float, Rows * Cols> data{};
};
```

`Matrix<3, 3>` 占 36 字节，内联存储、没有堆分配、没有虚函数。实际存储位置取决于对象本身放在哪里：局部变量在调用栈上，静态对象在静态区。

无堆分配不等于可以直接放进中断。15×15 求逆的增广工作数组是 1800 字节，加上调用链上的矩阵拷贝，需要按实际栈预算评估；耗时也要在板端用 DWT 测，主机数字不能直接搬。

## 为什么是定长

算法层不做内存分配，尺寸又几乎都是小矩阵（Kalman 的 2×2、4×4，姿态解算的 3×3），所以尺寸放进模板参数。编译期就能检查维度不匹配，运行时没有动态尺寸的开销。

## 元素访问

```cpp
float &operator()(std::size_t row, std::size_t col);
float operator()(std::size_t row, std::size_t col) const;
```

行主序：`m(r, c)` 对应 `data[r * Cols + c]`。越界触发 `UNIMUX_ASSERT`。

也可以直接聚合初始化：

```cpp
const Matrix<2, 2> m{{1.0f, 2.0f,
                      3.0f, 4.0f}};
```

## 运算符

| 写法 | 结果 |
|---|---|
| `a + b`、`a - b` | 逐元素加减，尺寸必须相同 |
| `-a` | 逐元素取反 |
| `a * s`、`s * a` | 标量乘 |
| `a / s` | 标量除，只拒绝除数恰好为 0 |
| `a += b`、`a -= b`、`a *= s` | 原地修改 |
| `a * b` | 矩阵乘，左侧列数必须等于右侧行数 |

矩阵乘的维度在编译期检查，`Matrix<2, 3>` 乘 `Matrix<4, 4>` 直接编译失败。

没有 `==`：浮点矩阵做相等比较几乎总是错的，需要比较时用逐元素差的最大绝对值。

## transposed / T

```cpp
constexpr Matrix<Cols, Rows> transposed() const;
constexpr Matrix<Cols, Rows> T() const;    // 别名
```

返回转置，类型随之交换行列数。`Matrix<2, 3>::transposed()` 得到 `Matrix<3, 2>`。

`T()` 是短别名，对应数学记号 `Aᵀ`，公式代码里用它可以少打几个字：

```cpp
P_ = A_ * P_ * A_.T() + Q_;
```

## identity / I

```cpp
static constexpr Matrix identity() requires (Rows == Cols);
static constexpr Matrix I() requires (Rows == Cols);    // 别名
```

单位矩阵。只有方阵能调用，非方阵调用是编译错误。

`I()` 是短别名，对应数学记号 I。

**宏风险**：C 的 `<complex.h>` 把 `I` 定义成宏，展开为 `1.0fi`。预处理是纯文本替换，`I()` 会变成 `1.0fi()`，报语法错误，且报错位置看起来在最正常的函数声明上。

- 本项目不包含 C 的 `<complex.h>`。
- C++ 的 `<complex>`、以及 GCC 的 C++ `<complex.h>` 包装都不定义 `I`，正常 C++ 代码安全。
- 如果某个翻译单元必须引入 C 的 `<complex.h>`，在该 `#include` 之后加一行 `#undef I`，或把 `matrix.hpp` 的包含放到它之前。

两套名字完全等价，按习惯选一个。

## determinant

```cpp
float determinant() const requires (Rows == Cols);
```

高斯消元求行列式，带部分主元选取。奇异矩阵返回 `0`。

中间结果按 float 逐次累乘，受浮点动态范围限制。元素量级相差很大时（例如 `diag(1e20, 1e20, 1e-20, 1e-20)`，真实行列式为 `1`），前两项相乘已经上溢成 `inf`，后面的小数无法把量级拉回来；反过来则可能先下溢成 `0`。需要稳健结果时，请在对数空间累加 `Σ log|主元|`，或先把矩阵缩放到温和量级再求 det。`inverse()` 不受此影响，闭式路径有自己的尺度归一化。

## inverse

```cpp
Matrix inverse() const requires (Rows == Cols);
```

按尺寸分两条路径：

| 尺寸 | 实现 |
|---|---|
| 1×1 | 直接取倒数，只拒绝精确的 0 |
| 2×2 | 闭式：`1/det * [[d, -b], [-c, a]]` |
| 3×3 | 闭式：伴随矩阵除以行列式 |
| 4×4 | 闭式：16 个 3×3 余子式组成伴随矩阵 |
| 5×5 及以上 | 带部分主元的高斯-约当消元 |

1×1 到 4×4 覆盖了 Kalman 和姿态解算的全部尺寸，都是直线代码，没有循环和主元搜索。4×4 的主机基准（x86-64，GCC 16，`-O2`）比通用消元快一倍，与 CMSIS-DSP 同尺寸求逆持平略快。M7 上的绝对耗时和比例需要在板端确认。

闭式路径先取 `max_abs()` 做尺度检查。尺度在 `[1e-9, 1e9]` 内直接计算，只多一次比较；超出时先把矩阵除以尺度，求逆后再除回。整体缩放不改变条件数，`1e-20 × I₂`、`1e-13 × I₃`、`1e-10 × I₄`、`1e10 × I₄` 都能正确求逆，不会因为行列式在 float 下溢出或下溢而失败。5×5 及以上逐主元归一化，本身就免疫整体缩放。

`inverse()` 入口先检查所有元素是否有限，含 `inf` 或 `NaN` 时直接返回 NaN 矩阵。这条检查对所有尺寸统一生效，避免 `1/inf = 0` 这类把异常输入伪装成合法结果的情况。

奇异矩阵返回各元素为 NaN 的矩阵，不返回 `bool`，也不修改输入。

奇异判据：

- **闭式路径**只拒绝行列式非有限或精确为 0。不用行列式大小判断奇异性——行列式是特征值的乘积，`diag(1, 0.005, 0.005, 0.005)` 的行列式只有 `1.25e-10`，但条件数仅 200，求逆完全稳定。近似奇异（行列式极小但非零）不会被拦下，识别它需要分解或条件数估计，闭式路径不做。
- **通用路径**用部分主元，主元绝对值不高于 `max|a| * MATRIX_SINGULAR_TOLERANCE` 时判为奇异。这是消元过程中的实际尺度。

需要严格判断病态时由调用方估计条件数。Kalman 的增益求解应走 Cholesky 分解，分解中主元自然暴露奇异性，不依赖 `inverse()` 的行列式判据。

调用方统一用 `is_finite()` 检查结果：

```cpp
const Matrix<4, 4> gain = innovation_covariance.inverse();
if (!gain.is_finite()) {
    // 放弃本拍更新
}
```

## is_finite

```cpp
bool is_finite() const;
```

所有元素都是有限值时为真。

## 示例

```cpp
// 2×2 求逆
const Matrix<2, 2> a{{4.0f, 7.0f,
                      2.0f, 6.0f}};
const Matrix<2, 2> inv = a.inverse();    // {{0.6, -0.7}, {-0.2, 0.4}}

// Kalman 里最常见的写法:矩阵-向量乘,结果是 3×1
const Matrix<3, 3> f{{1.0f, 0.01f, 0.0f,
                      0.0f, 1.0f, 0.01f,
                      0.0f, 0.0f, 1.0f}};
const Matrix<3, 1> x{{1.0f, 2.0f, 3.0f}};
const Matrix<3, 1> predicted = f * x;

const float value = predicted(0, 0);
```

## 大矩阵

15×15 这种尺寸不会完全展开，而是走“四个独立累加器 + 每 4 次一组”的内层循环：

```cpp
float sum0 = 0, sum1 = 0, sum2 = 0, sum3 = 0;
for (k = 0; k + 3 < Cols; k += 4) {
    sum0 += a[k] * b[k];
    sum1 += a[k + 1] * b[k + 1];
    sum2 += a[k + 2] * b[k + 2];
    sum3 += a[k + 3] * b[k + 3];
}
```

四个累加器互不依赖，M7 的 `vfma` 流水线可以连续发射。单累加器时每条乘加都要等上一条的结果，5 周期延迟会直接变成吞吐瓶颈。这是大矩阵上最有效的单点优化，小矩阵也能用同一份代码。

主机基准（x86-64，GCC 16，`-O2`）下 15×15 乘法与 CMSIS-DSP 持平（约 1.06 μs 对 1.11 μs）。主机有乱序执行和自动向量化，会掩盖依赖链，M7 上的收益需要用 DWT 实测，不能按这个比例外推。

5×5 以上的求逆走高斯-约当，做了两处裁剪：每列用倒数代替逐元素除法，消元从当前列开始而不是从头。15×15 的主机耗时约 2 μs，但 M7 上是软件循环、单发射标量 FPU，实际放大倍数未知，需要在板端测。如果协方差求逆变成热点，下一步是换 LU 分解，运算量约为高斯-约当的三分之二。

## solve / solve_spd

```cpp
template <std::size_t N, std::size_t M>
Matrix<N, M> solve(const Matrix<N, N> &a, const Matrix<N, M> &b);

template <std::size_t N, std::size_t M>
Matrix<N, M> solve_spd(const Matrix<N, N> &a, const Matrix<N, M> &b);
```

解 `A · X = B`，一次处理 `M` 个右端项。

| 函数 | 分解 | 前提 |
|---|---|---|
| `solve` | LU，部分主元 | `A` 可逆，不要求对称 |
| `solve_spd` | Cholesky | `A` 对称正定 |

需要解方程时用这两个，不要先 `inverse()` 再乘。显式求逆会把误差放大一次，`A` 条件数差时更明显。

失败返回 NaN 矩阵，与 `inverse()` 同一约定：

- `A` 或 `B` 含 `inf` / `NaN`
- `A` 全零
- LU 主元不高于 `max|a| · MATRIX_SINGULAR_TOLERANCE`
- Cholesky 对角开根号时 `sum <= 0`（非正定）
- 结果非有限

`solve_spd` 不检查对称性，只靠 Cholesky 过程暴露非正定；调用方负责保证前提。

运算量（N 维、M 个右端项）：LU 约 `2/3 N³ + 2N²M`，Cholesky 约 `1/3 N³ + 2N²M`，显式求逆加相乘是 `2N³ + N²M`。N 越大差距越明显，N=3 时主要在数值稳定性。

Kalman 的增益用 `solve_spd(innovation, H * P)` 解出 `Kᵀ`，因为 `(P Hᵀ)ᵀ = H P`。

## 使用注意

- 矩阵按值传递。尺寸大了之后拷贝成本上升，但算法层目前的矩阵都在 5×5 以内。
- `data` 是公开成员，方便初始化和遍历，但不要绕过 `operator()` 手工算下标。
- 不提供 `rows()` / `cols()`，尺寸直接用模板参数 `Rows`、`Cols`。
- 不提供动态尺寸版本。本库只覆盖编译期已知的小矩阵；确实需要变长矩阵时，在调用方另行选择容器或库。
- 矩阵元素全部 `float`，不开放标量类型模板参数。双精度只在主机工具里出现，不进入固件。
