#include <transform/transform_tools.h>
#include <opencv2/core/eigen.hpp>

namespace RM2026::transform_tools
{

Yaw::Yaw(const Angle &angle)
    : SingleEulerAngle(angle)
{

}

Eigen::Matrix3d Yaw::to_rotation_mat()
{
    return Eigen::AngleAxisd(m_angle, Eigen::Vector3d::UnitY()).matrix();
}

Roll::Roll(const Angle &angle)
    : SingleEulerAngle(angle)
{

}

Eigen::Matrix3d Roll::to_rotation_mat()
{
    return Eigen::AngleAxisd(m_angle, Eigen::Vector3d::UnitZ()).matrix();
}

Pitch::Pitch(const Angle &angle)
    : SingleEulerAngle(angle)
{
    
}

Eigen::Matrix3d Pitch::to_rotation_mat()
{
    return Eigen::AngleAxisd(m_angle, Eigen::Vector3d::UnitX()).matrix();
}


TF::TF() : m_rotation(Eigen::Matrix3d::Identity()), m_offset(Eigen::Vector3d::Zero())
{
}

TF::TF(const Sophus::SE3d &transfer)
{
    m_transfer = transfer;
    Eigen::Matrix3d T_inv = transfer.rotationMatrix();
    m_rotation = T_inv.inverse();
    m_offset = T_inv.inverse() * (-transfer.translation());
}

const Sophus::SE3d &TF::get_transfer() const
{
    return m_transfer;
}

void TF::set_offset(const Eigen::Vector3d &offset)
{
    m_offset = offset;
    m_transfer.translation() = -m_rotation.inverse() * offset;
}

Eigen::Vector3d TF::get_offset() const
{
    return m_offset;
}

cv::Vec3d TF::get_cv_offset() const
{
    Eigen::Vector3d offset = get_offset();
    cv::Vec3d result;
    cv::eigen2cv(offset, result);
    return result;
}

Eigen::Matrix3d TF::get_rotation() const
{
    return m_rotation;
}

cv::Vec3d TF::get_cv_rotation() const
{
    Eigen::Matrix3d rotation = get_rotation();
    cv::Mat cv_rotation_mat;
    cv::eigen2cv(rotation, cv_rotation_mat);
    cv::Vec3d result;
    cv::Rodrigues(cv_rotation_mat, result);
    return result;
}

void TF::set_rotation(const Eigen::Matrix3d &rotation_mat)
{
    m_rotation = rotation_mat;
    m_transfer.setRotationMatrix(m_rotation.inverse());
    m_transfer.translation() = -m_rotation.inverse() * m_offset;
}

TF TF::inversed()
{
    return TF(m_transfer.inverse());
}

void TF::inverse()
{
    m_transfer = m_transfer.inverse();
}

Eigen::Vector3d TF::operator*(const Eigen::Vector3d &point)
{
    return m_transfer * point;
}

TF TF::operator*(const TF &other) const
{
    return TF(m_transfer * other.m_transfer);
}

TF &TF::operator*=(const TF &other)
{
    m_transfer *= other.m_transfer;
    return *this;
}

Eigen::Vector3d TF::active_transform(const Eigen::Vector3d &point)
{
    return m_rotation * point + m_offset;
}

Eigen::Vector3d TF::passive_transform(const Eigen::Vector3d &point)
{
    return m_transfer * point;
}

Yaw TF::calculate_yaw() const
{
    Eigen::Matrix3d R = get_rotation();
    return Yaw(Angle::from_rad(std::atan2(R(0, 2), R(2, 2))));
}

Pitch TF::calculate_pitch() const
{
    Eigen::Matrix3d R = get_rotation();
    return Pitch(Angle::from_rad(std::asin(-R(1, 2))));
}

Roll TF::calculate_roll() const
{
    Eigen::Matrix3d R = get_rotation();
    return Roll(Angle::from_rad(std::atan2(R(1, 0), R(1, 1))));
}

TFNode::TFNode(TF tf, const char *frame_id, TFNode *parent_node)
    : tf(tf), frame_id(frame_id), parent_node(parent_node)
{
}

TFNode::~TFNode()
{
    for (const auto *p_child : children)
        delete p_child;
}


TFTree::TFTree(const char* base_frame_id)
    : m_base(TF(), base_frame_id, nullptr)
{
    if (base_frame_id == nullptr)
        throw std::runtime_error("The base frame must have an ID!");

    m_id_map[base_frame_id] = &m_base;
}

TFTree::~TFTree()
{
    
}

TFNode* TFTree::find(const char *frame_id) const
{
    auto iter = m_id_map.find(frame_id);
    if (iter == m_id_map.end())
        return nullptr;
    else
        return iter->second;
}

void TFTree::add_TF(const TF &tf, const char* parent_id, const char* frame_id)
{
    if (frame_id == nullptr)
        throw std::runtime_error("Error frame ID!");
    if (find(frame_id))
        throw std::runtime_error("The TF with same name has already existed!");
    
    TFNode* parent_node = find(parent_id);
    if (!parent_node)
        throw std::runtime_error("Error parent frame ID!");
    
    TFNode* node = new TFNode(tf, frame_id, parent_node);
    parent_node->children.push_back(node);
    m_id_map[frame_id] = node;
}

void TFTree::remove(const char* frame_id)
{
    TFNode* node = find(frame_id);
    if (!node)
        throw std::runtime_error("Error frame ID!");
    if (node->frame_id == m_base.frame_id)
        throw std::runtime_error("Failed to remove the base TF!");

    remove_from_map(frame_id);

    TFNode* parent = node->parent_node;
    auto iter = std::find(parent->children.begin(), parent->children.end(), node);
    parent->children.erase(iter);

    delete node;
}

TF TFTree::calculate_absolute_TF(const char *frame_id) const
{
    TFNode* node = find(frame_id);
    if (!node)
        throw std::runtime_error("Error frame ID!");
    
    return calculate_absolute_TF_impl(node, TF());
}

TF TFTree::calculate_relative_TF(const char *start_frame_id, const char *target_frame_id) const
{
    TF start_from_world = calculate_absolute_TF(start_frame_id);
    TF target_from_world = calculate_absolute_TF(target_frame_id);
    return target_from_world * start_from_world.inversed();
}

TF& TFTree::operator[](const char *frame_id)
{
    return get(frame_id);
}

TF& TFTree::get(const char *frame_id)
{
    TFNode* node = find(frame_id);
    if (!node)
        throw std::runtime_error("Error frame ID!");
    if (node->frame_id == m_base.frame_id)
        throw std::runtime_error("Failed to operate the base frame");
    
    return node->tf;
}

const TF& TFTree::operator[](const char *frame_id) const
{
    return get(frame_id);
}

const TF& TFTree::get(const char *frame_id) const
{
    TFNode* node = find(frame_id);
    if (!node)
        throw std::runtime_error("Error frame ID!");
    if (node->frame_id == m_base.frame_id)
        throw std::runtime_error("Failed to operate the base frame");
    
    return node->tf;
}

void TFTree::remove_from_map(const char* frame_id)
{
    TFNode* node = find(frame_id);

    m_id_map.erase(frame_id);
    for (const auto child : node->children)
        remove_from_map(child->frame_id);
}

TF TFTree::calculate_absolute_TF_impl(TFNode* node, const TF &accumulated_tf) const
{
    if (node == &m_base)
        return accumulated_tf * m_base.tf;
    else
        return calculate_absolute_TF_impl(node->parent_node, accumulated_tf * node->tf);
}


Eigen::Vector3d cv2eigen(const cv::Point3d &p)
{
    return Eigen::Vector3d(p.x, p.y, p.z);
}
Eigen::Vector3d cv2eigen(const cv::Vec3d &v)
{
    return Eigen::Vector3d(v[0], v[1], v[2]);
}
Eigen::Matrix3d cv2eigen(const cv::Mat &m)
{
    Eigen::Matrix3d result;
    cv::cv2eigen(m, result);
    return result;
}
Eigen::Matrix3d cv2eigen(const cv::Matx33d &m)
{
    Eigen::Matrix3d result;
    cv::cv2eigen(m, result);
    return result;
}
cv::Vec3d eigen2cv(const Eigen::Vector3d &v)
{
    return cv::Vec3d(v.x(), v.y(), v.z());
}
cv::Mat eigen2cv(const Eigen::Matrix3d &m)
{
    cv::Mat result;
    cv::eigen2cv(m, result);
    return result;
}

} // RM2026::transform_tools