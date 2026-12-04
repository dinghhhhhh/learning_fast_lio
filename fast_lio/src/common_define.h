#ifndef COMMON_DEFINE_H
#define COMMON_DEFINE_H

#include <Eigen/Eigen>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <fast_lio/msg/pose6_d.hpp>

#include "so3_math.h"

using namespace std;
using namespace Eigen;

// 当前滤波器的状态在 use_ikfom.hpp，切空间 23 维。
#define PI_M (3.14159265358)
#define G_m_s2 (9.81)         // 初始化重力时用的重力加速度大小
#define LIDAR_SP_LEN    (2)
#define NUM_MATCH_POINTS    (5)

#define VEC_FROM_ARRAY(v)        v[0],v[1],v[2]
#define MAT_FROM_ARRAY(v)        v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]
#define DEBUG_FILE_DIR(name)     (string(string(ROOT_DIR) + "runtime_log/"+ name))

typedef fast_lio::msg::Pose6D Pose6D;
typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;
typedef vector<PointType, Eigen::aligned_allocator<PointType>>  PointVector;
typedef Vector3d V3D;
typedef Matrix3d M3D;
typedef Vector3f V3F;
typedef Matrix3f M3F;

#define MD(a,b)  Matrix<double, (a), (b)>
#define VF(a)    Matrix<float, (a), 1>

inline M3D Eye3d(M3D::Identity());
inline V3D Zero3d(0, 0, 0);

// 一帧要一起处理的数据。lidar 已按点的时间排好，curvature 是相对帧起点的毫秒。
// imu 覆盖从上一帧末尾到本帧雷达结束时刻。
struct MeasureGroup
{
    MeasureGroup()
    {
        lidar_beg_time_ = 0.0;
        this->lidar_.reset(new PointCloudXYZI());
    };
    double lidar_beg_time_;
    double lidar_end_time_;
    PointCloudXYZI::Ptr lidar_;
    deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_;
};

template<typename T>
auto setPose6d(const double t, const Matrix<T, 3, 1> &a, const Matrix<T, 3, 1> &g, \
                const Matrix<T, 3, 1> &v, const Matrix<T, 3, 1> &p, const Matrix<T, 3, 3> &R)
{
    Pose6D rot_kp;
    rot_kp.offset_time = t;
    for (int i = 0; i < 3; i++)
    {
        rot_kp.acc[i] = a(i);
        rot_kp.gyr[i] = g(i);
        rot_kp.vel[i] = v(i);
        rot_kp.pos[i] = p(i);
        for (int j = 0; j < 3; j++)  rot_kp.rot[i*3+j] = R(i,j);
    }
    return move(rot_kp);
}

inline float calcDist(PointType p1, PointType p2){
    float d = (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z);
    return d;
}

// 点到面残差用的平面。固定取 NUM_MATCH_POINTS（5）个近邻。
// 返回的 4 维向量是单位法向和 D，点到平面距离是 n·p + D。
template<typename T>
bool estiPlane(Matrix<T, 4, 1> &pca_result, const PointVector &point, const T &threshold)
{
    Matrix<T, NUM_MATCH_POINTS, 3> A;
    Matrix<T, NUM_MATCH_POINTS, 1> b;
    A.setZero();
    b.setOnes();
    b *= -1.0f;

    for (int j = 0; j < NUM_MATCH_POINTS; j++)
    {
        A(j,0) = point[j].x;
        A(j,1) = point[j].y;
        A(j,2) = point[j].z;
    }

    Matrix<T, 3, 1> normvec_ = A.colPivHouseholderQr().solve(b);

    T n = normvec_.norm();
    pca_result(0) = normvec_(0) / n;
    pca_result(1) = normvec_(1) / n;
    pca_result(2) = normvec_(2) / n;
    pca_result(3) = 1.0 / n;

    for (int j = 0; j < NUM_MATCH_POINTS; j++)
    {
        if (fabs(pca_result(0) * point[j].x + pca_result(1) * point[j].y + pca_result(2) * point[j].z + pca_result(3)) > threshold)
        {
            return false;
        }
    }
    return true;
}

inline double getTimeSec(const builtin_interfaces::msg::Time &time)
{
    return rclcpp::Time(time).seconds();
}

inline rclcpp::Time getRosTime(double timestamp)
{
    int32_t sec = std::floor(timestamp);
    auto nanosec_d = (timestamp - std::floor(timestamp)) * 1e9;
    uint32_t nanosec = nanosec_d;
    return rclcpp::Time(sec, nanosec);
}

#endif  // COMMON_DEFINE_H