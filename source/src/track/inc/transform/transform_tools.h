#pragma once
#include <sophus/se3.hpp>
#include <numbers>
#include <cmath>
#include <vector>
#include <map>
#include <opencv2/opencv.hpp>
#include <opencv2/core/matx.hpp>

namespace RM2026::transform_tools
{

// 内部采用弧度制，[-pi, pi)
class Angle
{
public:
    constexpr static double limit_rad(double angle)
    {
        double n = std::floor((angle + pi) / pi_2);
        return angle - n * pi_2;
    }

    constexpr static Angle from_rad(double angle)
    { return Angle(limit_rad(angle)); }
    constexpr static Angle from_degree(double angle)
    {
        angle = angle * std::numbers::pi_v<double> / 180.0;
        return Angle(limit_rad(angle));
    }
    constexpr static Angle from_ECS_degree(double angle)
    {
        angle = (angle - 4096.0) * 2.0 * std::numbers::pi_v<double> / 8192.0;
        return Angle(limit_rad(angle));
    }

    constexpr double to_rad() const
    { return m_angle; }
    constexpr double to_degree() const
    { return m_angle * 180.0 / std::numbers::pi_v<double>; }
    constexpr double to_ECS() const
    { return m_angle * 8192.0 / (2.0 * std::numbers::pi_v<double>) + 4096.0; }
    
    constexpr Angle operator-() const
    { return Angle(-m_angle); }

    constexpr Angle operator-(const Angle &other) const
    { return Angle(limit_rad(m_angle - other.m_angle)); }
    constexpr Angle& operator-=(const Angle &other)
    {
        m_angle = limit_rad(m_angle - other.m_angle);
        return *this;
    }
    constexpr Angle operator+(const Angle &other) const
    { return Angle(limit_rad(m_angle + other.m_angle)); }
    constexpr Angle& operator+=(const Angle &other)
    {
        m_angle = limit_rad(m_angle + other.m_angle);
        return *this;
    }

    constexpr Angle operator*(double val) const
    { return Angle(limit_rad(m_angle * val)); }
    constexpr friend Angle operator*(double val, const Angle &angle)
    { return angle * val; }
    constexpr Angle& operator*=(double val)
    {
        m_angle = limit_rad(m_angle * val);
        return *this;
    }

protected:
    constexpr Angle(double angle)
        : m_angle(angle)
    { }
    double m_angle;
    constexpr static double pi = std::numbers::pi_v<double>;
    constexpr static double pi_2 = 2.0 * std::numbers::pi_v<double>;
};

class SingleEulerAngle : public Angle
{
public:
    inline SingleEulerAngle(const Angle &angle) : Angle(angle) { }
    virtual Eigen::Matrix3d to_rotation_mat() = 0;
};

// 默认绕 y 轴旋转
class Yaw : public SingleEulerAngle
{
public:
    Yaw(const Angle &angle);
    virtual Eigen::Matrix3d to_rotation_mat() override;
};

// 默认绕 z 轴旋转
class Roll : public SingleEulerAngle
{
public:
    Roll(const Angle &angle);
    virtual Eigen::Matrix3d to_rotation_mat() override;
};

// 默认绕 x 轴旋转
class Pitch : public SingleEulerAngle
{
public:
    Pitch(const Angle &angle);
    virtual Eigen::Matrix3d to_rotation_mat() override;
};

class TF
{
public:
    TF();

    template<typename... EulerAngleType>
    TF(
        const Eigen::Vector3d &offset = Eigen::Vector3d::Zero(),
        EulerAngleType... euler_angles
    )
    { setTF(offset, euler_angles...); }

    TF(const Sophus::SE3d& transfer);

    template<typename... EulerAngleType>
    void setTF(
        const Eigen::Vector3d &offset,
        EulerAngleType... euler_angles
    )
    {
        set_offset(offset);
        if constexpr (sizeof...(EulerAngleType) != 0)
            set_rotation(euler_angles...);
    }
    const Sophus::SE3d& get_transfer() const;
    
    void set_offset(const Eigen::Vector3d &offset);
    Eigen::Vector3d get_offset() const;
    cv::Vec3d get_cv_offset() const;

    template<typename... EulerAngleType>
    void set_rotation(EulerAngleType... euler_angles)
    {
        static_assert(
            (std::is_base_of_v<SingleEulerAngle, EulerAngleType> && ...),
            "The TF class can only process the derived class of SingleEulerAngle"
        );
        Eigen::Matrix3d R = (euler_angles.to_rotation_mat() * ...);
        set_rotation(R);
    }
    void set_rotation(const Eigen::Matrix3d &rotation_mat);
    Eigen::Matrix3d get_rotation() const;
    cv::Vec3d get_cv_rotation() const;

    TF inversed();
    void inverse();

    Eigen::Vector3d operator*(const Eigen::Vector3d &point);
    TF operator*(const TF &other) const;
    TF& operator*=(const TF &other);

    // 坐标系不动，点动
    Eigen::Vector3d active_transform(const Eigen::Vector3d &point);
    // 点不动，坐标系改变
    Eigen::Vector3d passive_transform(const Eigen::Vector3d &point);

    // 统一用 yaw-pitch-roll 欧拉角，分别绑定 Y、X、Z 轴
    Yaw calculate_yaw() const;
    Pitch calculate_pitch() const;
    Roll calculate_roll() const;

public:
    /// @note 通过与人工计算结果的比对发现，Sophus::SE3d 只是如实地记录提供给其的矩阵和平移向量，\
    而不会主动将旋转矩阵视为过渡矩阵
    Sophus::SE3d m_transfer;
    Eigen::Matrix3d m_rotation;
    Eigen::Vector3d m_offset;
};

struct TFNode
{
    TFNode(TF tf, const char* frame_id, TFNode* parent_node);
    ~TFNode();
    TF tf;
    const char* frame_id;
    TFNode* parent_node;
    std::vector<TFNode*> children;
};

class TFTree
{
public:
    TFTree(const char* base_frame_id);
    ~TFTree();

    TFNode* find(const char* frame_id) const;
    void add_TF(const TF &tf, const char* parent_id, const char* frame_id);
    void remove(const char* frame_id);

    TF calculate_absolute_TF(const char* frame_id) const;
    TF calculate_relative_TF(const char* start_frame_id, const char* target_frame_id) const;

    TF& operator[](const char* frame_id);
    TF& get(const char* frame_id);
    const TF& operator[](const char* frame_id) const;
    const TF& get(const char* frame_id) const;

private:
    void remove_from_map(const char* frame_id);
    TF calculate_absolute_TF_impl(TFNode* node, const TF &accumulated_tf) const;

private:
    TFNode m_base;
    std::map<const char*, TFNode*> m_id_map;
};

Eigen::Vector3d cv2eigen(const cv::Point3d&);
Eigen::Vector3d cv2eigen(const cv::Vec3d&);
Eigen::Matrix3d cv2eigen(const cv::Mat&);
Eigen::Matrix3d cv2eigen(const cv::Matx33d&);
cv::Vec3d eigen2cv(const Eigen::Vector3d&);
cv::Mat eigen2cv(const Eigen::Matrix3d&);

} // namespace RM2026::transform_tools

namespace RM2026::transform_tools::literals
{

inline constexpr Angle operator "" _rad(long double angle)
{
    return Angle::from_rad(static_cast<double>(angle));
}

inline constexpr Angle operator "" _deg(long double angle)
{
    return Angle::from_degree(static_cast<double>(angle));
}

inline constexpr Angle operator "" _rad(unsigned long long angle)
{
    return Angle::from_rad(static_cast<double>(angle));
}

inline constexpr Angle operator "" _deg(unsigned long long angle)
{
    return Angle::from_degree(static_cast<double>(angle));
}

} // namespace RM2026::transform_tools::literals