# 固定尺寸矩阵与线性卡尔曼滤波

## 1. 四个文件各自负责什么

| 文件 | 职责 |
| --- | --- |
| [User_Files/1_Middleware/Algorithm/Matrix/alg_matrix.h](User_Files/1_Middleware/Algorithm/Matrix/alg_matrix.h) | 定义 `Class_Matrix_f32<行数, 列数>`，实现矩阵运算、转置、求逆以及零矩阵等模板工具。 |
| [User_Files/1_Middleware/Algorithm/Matrix/alg_matrix.cpp](User_Files/1_Middleware/Algorithm/Matrix/alg_matrix.cpp) | 实现固定尺寸的轴向量、旋转矩阵和叉乘函数，定义浮点比较阈值 `Matrix_Compare_Epsilon`，初值为 `1e-6f`。 |
| [User_Files/1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h](User_Files/1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h) | 定义 `Class_Filter_Kalman`，实现初始化、预测和更新。滤波器直接使用矩阵类完成运算。 |
| [User_Files/1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.cpp](User_Files/1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.cpp) | 当前只有头文件引用和预留段落。卡尔曼滤波是类模板，定义放在头文件里，调用方编译时就能看到对应维度的实现。 |

## 2. 从 `Class_Matrix_f32<2, 1>` 读起

`template<int row, int column>` 规定两个模板参数依次是行数和列数。`Class_Matrix_f32<2, 1>` 是两行一列的类型，因此既可以称为矩阵，也可以称为二维列向量。单独写这个类型只说明形状。写成 `Class_Matrix_f32<2, 1> vector;` 才会创建名为 `vector` 的对象，默认元素全为零。

内部用一维数组 `float Data[row * column]` 按行存储。第一次下标 `matrix[row_index]` 通过重载的 `operator[]` 取得该行起始地址，第二次下标再从该地址取元素。所以 `matrix[row_index][column_index]` 对应 `Data[row_index * column + column_index]`。对于两行一列的向量，X 和 Y 分量分别是 `[0][0]` 和 `[1][0]`。

| 操作 | 如何理解 |
| --- | --- |
| `left + right`、`left - right` | 两个同尺寸矩阵逐元素相加或相减。与标量相加或相减时，每个元素都加或减该标量。 |
| `left * right` | 计算矩阵乘法。左侧 $r\times k$、右侧 $k\times c$，结果是 $r\times c$。合法尺寸由模板参数约束。 |
| `matrix * scalar`、`matrix / scalar` | 对所有元素逐个缩放。除数绝对值不大于比较阈值时，`/` 返回原矩阵。 |
| `Get_Transpose()` | 交换行列，返回尺寸为 `<column, row>` 的新矩阵。 |
| `Get_Row()`、`Get_Column()` | 分别返回 `<1, column>` 和 `<row, 1>` 的新矩阵。部分源码返回值注释与实际签名不符，以签名为准。 |
| `Get_Trace()` | 对主对角线求和，项数取行数和列数的较小值。 |
| `Get_Inverse()` | 方阵接口，对增广矩阵 $[A\mid I]$ 做带行交换的高斯–约旦消元。 |
| `Get_Modulus()`、`Get_Normalization()` | 列向量接口，分别计算欧氏长度和单位向量。 |
| `Get_Cross_Matrix()`、`Get_Single_Value()` | 前者把三维列向量转成叉乘矩阵，后者提取 $1\times1$ 矩阵中的 `float`。 |

`Namespace_ALG_Matrix` 提供以下构造和向量操作。

| 函数 | 返回或计算结果 |
| --- | --- |
| `Zero<行, 列>()`、`Constant<行, 列>(value)` | 元素全零或全为指定值的矩阵。 |
| `Identity<行, 列>()` | 主对角线为 1，其余为 0。一般用相同行列数构造单位矩阵。 |
| `Axis_X_2d()`、`Axis_Y_2d()` 及三个 `Axis_*_3d()` | 对应坐标轴正方向的单位列向量。 |
| `From_Angle(angle)` | 二维旋转矩阵。以列向量右乘于该矩阵时，在 X 向右、Y 向上的坐标系里，正角度把 X 轴正方向转向 Y 轴正方向。 |
| `From_Axis_Angle(angle, axis)` | 三维旋转矩阵。调用前将 `axis` 设为单位向量。 |
| `From_Euler_Angle(yaw, pitch, roll)` | 三维旋转矩阵，按公式分解为 $R_z(\text{yaw})R_y(\text{pitch})R_x(\text{roll})$。作用在列向量上时最右侧矩阵先作用。 |
| `Operator_Dot()`、`Operator_Cross_2d()`、`Operator_Cross_3d()` | 点乘返回标量。二维叉乘返回把向量放进 XY 平面时叉积的 Z 分量，三维叉乘返回三维列向量。 |

旋转函数的角度统一使用弧度。下面用矩阵乘法把二维 X 轴单位向量旋转约 90°，并用转置构造行向量。

```cpp
#include "1_Middleware/Algorithm/Matrix/alg_matrix.h"

void MatrixExample()
{
    auto axis = Namespace_ALG_Matrix::Axis_X_2d();
    auto rotation = Namespace_ALG_Matrix::From_Angle(1.5707963268f);
    auto rotated = rotation * axis;
    auto as_row = rotated.Get_Transpose();

    (void)as_row;
}
```

`rotation` 是 $2\times2$，`axis` 和 `rotated` 是 $2\times1$，`as_row` 是 $1\times2$。在调试器中查看，`rotated[0][0]` 接近 `0`，`rotated[1][0]` 接近 `1`。对三角函数的浮点结果使用容差比较。

## 3. 卡尔曼滤波器中的矩阵

用 $n$ 表示状态维度，$m$ 表示输入维度，$p$ 表示测量维度。类模板的顺序是 `Class_Filter_Kalman<n, m, p>`，默认参数是 `<2, 1, 2>`。例如状态包含位置和速度，但传感器只测位置时，测量维度应显式设成 `1`。

| 成员 | 尺寸 | 作用 |
| --- | --- | --- |
| `Vector_X`、`Vector_X_Prior` | $n\times1$ | 当前状态估计、仅根据模型得到的先验状态。 |
| `Vector_U` | $m\times1$ | 当前预测周期的已知输入。 |
| `Vector_Z` | $p\times1$ | 当前周期的传感器测量。 |
| `Matrix_A` | $n\times n$ | 将上一周期的状态推进到当前周期。 |
| `Matrix_B` | $n\times m$ | 将已知输入转成对状态的增量。 |
| `Matrix_H` | $p\times n$ | 将状态映射到传感器可观测的量。 |
| `Matrix_Q` | $n\times n$ | 过程噪声协方差，表征模型每步新增的不确定性。 |
| `Matrix_R` | $p\times p$ | 测量噪声协方差，表征传感器的不确定性。 |
| `Matrix_P`、`Matrix_P_Prior` | $n\times n$ | 当前估计误差协方差、预测后的先验误差协方差。 |
| `Matrix_K` | $n\times p$ | 将测量残差映射到各状态分量的卡尔曼增益。 |

### 初始化

`Init(A, B, H, Q, R, P0, X0, U0)` 复制参数到滤波器。省略后三项时，初始误差协方差 `P0` 默认为单位矩阵，初始状态 `X0` 和输入 `U0` 默认为零向量。`Vector_Z` 在更新前由调用者填写。

### 预测

每轮先填本周期的 `Vector_U`，再调用 `TIM_Predict_PeriodElapsedCallback()`。程序把结果存入 `Vector_X_Prior` 和 `Matrix_P_Prior`。

$$
x^- = Ax + Bu, \qquad P^- = APA^\mathsf{T} + Q
$$

第一式用已知模型和输入预测状态。第二式把已有估计误差经过模型传播，再加入本周期的过程噪声协方差。

### 更新

将本周期的观测写入 `Vector_Z`，再调用 `TIM_Update_PeriodElapsedCallback()`。先用 $Hx^-$ 算模型预测的测量值，再用实际测量减去预测测量，得到残差 $z-Hx^-$。

$$
S = HP^-H^\mathsf{T}+R, \qquad K=P^-H^\mathsf{T}S^{-1}, \qquad x=x^-+K(z-Hx^-)
$$

$S$ 是残差协方差，尺寸为 $p\times p$，因此可以对它调用方阵接口 `Get_Inverse()`。$K$ 的结果尺寸为 $n\times p$，乘以 $p\times1$ 的残差后，得到与状态等长的修正向量。

最后更新 `Matrix_P`。实现使用约瑟夫形式，在浮点计算中有助于保留协方差的对称性和半正定性。`matrix_tmp` 对应公式里的 $I-KH$。

$$
P = (I-KH)P^-(I-KH)^\mathsf{T} + KRK^\mathsf{T}
$$

更新后的 `Vector_X` 和 `Matrix_P` 会成为下一次预测的起点。两个带 `TIM_` 前缀的方法由调用者按采样周期调用。

## 4. 示例：只测位置，同时估计位置和速度

假设一个物体沿直线运动。每个周期内加速度输入 $u$ 已知且视为恒定，传感器只测带噪声的位置。状态为 $x=[\text{位置},\text{速度}]^\mathsf{T}$，按离散运动学得到：

$$
A=\begin{bmatrix}1 & \Delta t\\0 & 1\end{bmatrix}, \qquad
B=\begin{bmatrix}\Delta t^2/2\\ \Delta t\end{bmatrix}, \qquad
H=\begin{bmatrix}1 & 0\end{bmatrix}
$$

下面取 $\Delta t=1\,\mathrm{s}$ 方便手算。输入单位为 $\mathrm{m/s^2}$，测量和估计位置的单位为 $\mathrm{m}$，估计速度的单位为 $\mathrm{m/s}$。示例的 `Q` 和 `R` 用于复算，实际值应根据对应系统的过程误差和测量误差选取。数组构造按行读入，`<2, 2>` 的输入依次是第一行的两项、第二行的两项。

```cpp
#include "1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h"

void PositionKalmanExample()
{
    constexpr float dt = 1.0f;
    const float transition_data[] = {1.0f, dt, 0.0f, 1.0f};
    const float input_data[] = {0.5f * dt * dt, dt};
    const float measurement_data[] = {1.0f, 0.0f};
    const float process_noise_data[] = {0.01f, 0.0f, 0.0f, 0.04f};
    const float measurement_noise_data[] = {0.25f};

    Class_Matrix_f32<2, 2> transition(transition_data);
    Class_Matrix_f32<2, 1> input_mapping(input_data);
    Class_Matrix_f32<1, 2> measurement_mapping(measurement_data);
    Class_Matrix_f32<2, 2> process_noise(process_noise_data);
    Class_Matrix_f32<1, 1> measurement_noise(measurement_noise_data);

    Class_Filter_Kalman<2, 1, 1> filter;
    filter.Init(transition, input_mapping, measurement_mapping,
                process_noise, measurement_noise);

    filter.Vector_U[0][0] = 1.0f;
    filter.TIM_Predict_PeriodElapsedCallback();

    filter.Vector_Z[0][0] = 1.2f;
    filter.TIM_Update_PeriodElapsedCallback();

    const float position_m = filter.Vector_X[0][0];
    const float velocity_mps = filter.Vector_X[1][0];
    (void)position_m;
    (void)velocity_mps;
}
```

| 第一轮的中间量 | 预期结果 |
| --- | --- |
| 默认初始状态 $x_0$ | $[0,\ 0]^\mathsf{T}$ |
| 先验状态 $x^-$ | $[0.5,\ 1.0]^\mathsf{T}$ |
| 先验协方差 $P^-$ | $\begin{bmatrix}2.01 & 1.00\\1.00 & 1.04\end{bmatrix}$ |
| 残差 $z-Hx^-$、残差协方差 $S$ | $0.7$、$2.26$ |
| 卡尔曼增益 $K$ | 约 $[0.88938,\ 0.44248]^\mathsf{T}$ |
| 更新后的 `position_m`、`velocity_mps` | 约 `1.12257`、`1.30973` |

这里没有直接测量速度。预测后的 `P` 对应的先验矩阵 `Matrix_P_Prior` 中，位置和速度之间的协方差为 `1.0`，因此位置残差会通过 `Matrix_K[1][0]` 修正速度。连续采样时把滤波器实例保存在跨周期存活的对象中，启动时调用一次 `Init()`，之后每周期执行示例中从写入 `Vector_U` 到读取 `Vector_X` 的部分。采样间隔变化时，模型和过程噪声需要按实际间隔处理。

## 5. 使用时容易踩的边界

- **下标和数据长度**。`operator[]` 没有越界检查，从数组构造时也没有检查元素数量。调用者需要保证行列合法、源数组至少有 `row * column` 个元素。
- **零向量归一化**。`Get_Normalization()` 直接除以模长，对零向量调用会产生无效浮点结果。调用前可检查 `Get_Modulus()`。
- **求逆失败回退**。`Get_Inverse()` 遇到绝对值不超过 `Matrix_Compare_Epsilon` 的最大候选主元时返回单位矩阵，而且没有独立的失败标记。卡尔曼更新直接使用该返回值，所以应确保 `S` 可逆且数值尺度合理。`Q`、`P` 应满足协方差的半正定要求，通常给 `R` 选正定矩阵，使 `S` 在理论上正定。`R` 的对角线填方差，已知标准差时要先平方。
- **缺测处理**。当前预测结果留在 `Vector_X_Prior` 和 `Matrix_P_Prior`。若应用选择在某周期只做预测，须把这两个先验结果写回 `Vector_X` 和 `Matrix_P`，下一轮才会从已推进的时间点继续预测。
- **比较运算符**。现有 `operator!=` 的模板参数无法从普通调用推导，声明返回矩阵而函数体返回 `bool`。比较时可使用 `!(left == right)`。