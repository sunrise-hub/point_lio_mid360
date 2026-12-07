#pragma once

/*
 * 二维匀速（Constant Velocity, CV）卡尔曼滤波器。
 *
 * 状态向量：
 *     x = [px, py, vx, vy]^T
 *
 * 量测向量：
 *     z = [px, py]^T
 *
 * 其中位置和速度都位于固定场地坐标系，而不是自车坐标系。
 * 自车运动不会直接进入滤波器，/cloud_registered 已经将点云转换到场地系。
 *
 * 本文件暂时同时存放类声明和实现，后续确定对外接口后再拆成头文件和源文件。
 * 该类不是线程安全的：如果以后点云回调和定时器在不同线程运行，
 * 调用方需要为同一个滤波器实例加锁。
 */

#include <Eigen/Dense>

#include <limits>
#include <optional>


class KalmanFilter {
public:
    // 一个完整的滤波器状态快照。
    // 发布定时器可以使用 propagatedTo() 得到该结构，而不用修改滤波器本身。
    struct Estimate {
        Eigen::Matrix<double, 4, 1> state;
        Eigen::Matrix<double, 4, 4> covariance;
        double timestamp_s = std::numeric_limits<double>::quiet_NaN();
    };

    /*
     * 构造滤波器。
     *
     * process_acceleration_std 是白噪声加速度模型中的加速度标准差，
     * 单位近似为 m/s^2。数值越大，滤波器越愿意相信目标会突然加速、
     * 减速或改变方向；数值越小，输出越平滑，但目标机动时滞后越明显。
     * 当前参数只是通用初始值，后续应根据 ROBOCON 小车实测轨迹调整。
     */
    explicit KalmanFilter(double process_acceleration_std = 1.0);

    /*
     * 用第一次观测初始化滤波器。
     *
     * px, py:
     *     初始位置，通常取目标点云簇的二维均值或包围盒中心。
     *
     * timestamp_s:
     *     该观测对应的绝对时间，单位为秒。
     *
     * position_variance:
     *     初始位置方差，单位 m^2。它不是点云簇点的方差，
     *     而应反映“簇中心作为车辆位置”的量测不确定度。
     *
     * velocity_variance:
     *     初始速度方差，单位 (m/s)^2。第一次观测无法直接得到速度，
     *     因此通常应设置得比较大。
     *
     * vx, vy:
     *     初始速度，单位 m/s。没有可靠初速度时保持默认值 0。
     */
    void initialize(double px,
                    double py,
                    double timestamp_s,
                    double position_variance,
                    double velocity_variance,
                    double vx = 0.0,
                    double vy = 0.0);

    //  清除所有状态，使滤波器回到“尚未初始化”状态 参数保持不变，因此同一辆车重新捕获后可以再次调用 initialize()。
    void reset();

    // predict步骤 
    bool predictTo(double timestamp_s);

    // 返回“如果从当前状态继续预测到 timestamp_s，会得到什么状态”，不修改滤波器内部状态 发布timer使用的接口 只读预测不会被下一次点云更新
    std::optional<Estimate> propagatedTo(double timestamp_s) const;

    /*
     * 使用二维位置观测执行卡尔曼更新。
     *
     * px, py:
     *     当前点云簇的位置量测，单位为米。
     *
     * timestamp_s:
     *     点云量测对应的绝对时间，单位为秒。函数会先把滤波器推进到该时间，
     *     随后执行更新；因此调用前是否已经 predictTo() 都可，但时间必须不乱序。
     *
     * position_variance_x, position_variance_y:
     *     该量测在 x、y 方向的方差，单位 m^2，用于构造量测噪声矩阵 R。
     *     这些值应由点云簇的离散程度、点数和可见表面偏差共同决定，
     *     不能仅使用“点的样本方差 / 点数”，否则通常会过度自信。
     *
     * 返回值：
     *     true  更新成功。
     *     false 输入非法、时间倒序或数值分解失败，状态可能已经推进到测量时间，
     *           但不会应用本次位置更新。
     *
     * 本函数不负责 Mahalanobis 门限和离群点拒绝。调用方应先完成候选筛选，
     * 再把最终选中的簇送入本函数。
     */
    bool update(double px,
                double py,
                double timestamp_s,
                double position_variance_x,
                double position_variance_y);

    //设置白噪声加速度标准差，单位 m/s^2。
    void setProcessAccelerationStd(double value);


    
//========================================================================================================

     /*
        上层可利用该矩阵计算 Mahalanobis 距离：
        nu = z - filter.predictedMeasurement();
        S  = filter.predictedMeasurementCovariance(rx, ry);
        d2 = nu.transpose() * S.ldlt().solve(nu);
     */
    Eigen::Matrix<double, 2, 2> predictedMeasurementCovariance( // 返回量测预测协方差 H*P*H^T + R，
        double position_variance_x,
        double position_variance_y) const;


    double processAccelerationStd() const;

    const Eigen::Matrix<double, 4, 1>& state() const;

    Eigen::Matrix<double, 2, 1> position() const;

    Eigen::Matrix<double, 2, 1> velocity() const;

    const Eigen::Matrix<double, 4, 4>& covariance() const;

    double timestamp_s() const;

    Eigen::Matrix<double, 2, 1> predictedMeasurement() const;

    const Eigen::Matrix<double, 2, 1>& lastInnovation() const;

    const Eigen::Matrix<double, 2, 2>& lastInnovationCovariance() const;

    double lastNormalizedInnovationSquared() const;

    bool isInitialized() const;


//========================================================================================================

private:
    /*
     * 根据时间间隔构造状态转移矩阵 F 和白噪声加速度过程噪声 Q。
     *
     * 对 x 和 y 两个方向分别有：
     *     p' = p + v*dt
     *     v' = v
     *
     * 连续白噪声加速度模型离散化后：
     *
     *           [ dt^4/4     0      dt^3/2     0    ]
     * Q = q_a^2 [   0      dt^4/4      0    dt^3/2 ]
     *           [ dt^3/2     0       dt^2      0    ]
     *           [   0      dt^3/2      0      dt^2  ]
     *
     * 其中 q_a 是加速度标准差 process_acceleration_std。
     */
    static void buildTransitionAndProcessNoise( // 根据新的dt构建F和Q
        double dt,
        double process_acceleration_std,
        Eigen::Matrix<double, 4, 4>& F,
        Eigen::Matrix<double, 4, 4>& Q);

    // 强制协方差矩阵严格对称。浮点矩阵乘法可能引入极小的非对称误差，每轮预测和更新后做一次对称化可以减少长期运行时的数值漂移。
    static void symmetrize(Eigen::Matrix<double, 4, 4>& matrix);

    // 这两个函数就是用来验证输入参数的合法性的
    static void validateFinite(double value, const char* name);
    static void validatePositive(double value, const char* name);

    
    double process_acceleration_std_; // 白噪声加速度标准差，单位 m/s^2。

    Eigen::Matrix<double, 4, 4> F_;   // 状态转移矩阵 F，根据每次预测的 dt 重新计算。
    
    Eigen::Matrix<double, 2, 4> H_;  // 观测矩阵 H，固定为只观测位置 px、py。

    Eigen::Matrix<double, 4, 4> Q_; // 最近一次预测使用的过程噪声协方差 Q。
    
    Eigen::Matrix<double, 2, 2> R_; // 最近一次更新使用的量测噪声协方差 R。  

    Eigen::Matrix<double, 4, 1> x_;  // 状态向量 [px, py, vx, vy]^T。
  
    Eigen::Matrix<double, 4, 4> P_;  // 状态误差协方差矩阵。

    Eigen::Matrix<double, 2, 1> last_innovation_;     // 最近一次更新的创新 供上层记录和调试
    Eigen::Matrix<double, 2, 2> last_innovation_covariance_;  //最近一次更新的创新协方差 同上
    double last_nis_;   //  Normalized Innovation Squared
    
    double timestamp_s_;    // 当前状态对应的绝对时间，单位为秒。
    
    bool initialized_;     // 是否已经用 initialize() 建立了有效状态。
};
