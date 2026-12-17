// ============================ self_mask.h (Fixed for multi-dimensional scaling) ============================
#ifndef ROBOT_SELF_FILTER_SELF_MASK_
#define ROBOT_SELF_FILTER_SELF_MASK_

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <urdf/model.h>
#include <resource_retriever/retriever.hpp>
#include <string>
#include <vector>
#include <algorithm>
#include <limits>
#include <robot_self_filter/bodies.h>
#include <robot_self_filter/acquisition_tf.h>

namespace robot_self_filter
{

enum
{
  INSIDE  = 0,
  OUTSIDE = 1,
  SHADOW  = 2,
};

// Extended LinkInfo to allow multi-dimensional scale/padding
struct LinkInfo
{
  std::string name;

  // Whether this link rejects points whose sensor ray intersects its body.
  // Containment filtering remains enabled regardless of this setting.
  bool shadow = true;

  // Fallback single scale/padding
  double scale   = 1.0;
  double padding = 0.01;

  // For boxes
  std::vector<double> box_scale;    // [sx, sy, sz]
  std::vector<double> box_padding;  // [px, py, pz]

  // For cylinders
  std::vector<double> cylinder_scale;   // [rad_scale, vert_scale]
  std::vector<double> cylinder_padding; // [rad_pad,   vert_pad]
};

static inline tf2::Transform urdfPose2TFTransform(const urdf::Pose &pose)
{
  tf2::Quaternion q(pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w);
  tf2::Vector3 t(pose.position.x, pose.position.y, pose.position.z);
  return tf2::Transform(q, t);
}

static shapes::Shape* constructShape(const urdf::Geometry *geom)
{
  if (!geom) return nullptr;

  shapes::Shape *result = nullptr;
  switch (geom->type)
  {
    case urdf::Geometry::SPHERE:
    {
      const auto *sphere = dynamic_cast<const urdf::Sphere*>(geom);
      result = new shapes::Sphere(sphere->radius);
      break;
    }
    case urdf::Geometry::BOX:
    {
      const auto *box = dynamic_cast<const urdf::Box*>(geom);
      result = new shapes::Box(box->dim.x, box->dim.y, box->dim.z);
      break;
    }
    case urdf::Geometry::CYLINDER:
    {
      const auto *cyl = dynamic_cast<const urdf::Cylinder*>(geom);
      result = new shapes::Cylinder(cyl->radius, cyl->length);
      break;
    }
    case urdf::Geometry::MESH:
    {
      const auto *mesh = dynamic_cast<const urdf::Mesh*>(geom);
      if (mesh && !mesh->filename.empty())
      {
        resource_retriever::Retriever retriever;
        resource_retriever::MemoryResource res;
        try
        {
          res = retriever.get(mesh->filename);
        }
        catch (...)
        {
          return nullptr;
        }
        if (res.size > 0)
        {
          const std::string::size_type dot = mesh->filename.find_last_of('.');
          const std::string ext = dot == std::string::npos ? std::string() :
            mesh->filename.substr(dot);
          if (ext == ".dae" || ext == ".DAE")
            result = shapes::createMeshFromBinaryDAE(mesh->filename.c_str());
          else if (res.size <= std::numeric_limits<unsigned int>::max())
            result = shapes::createMeshFromBinaryStlData(
              reinterpret_cast<char*>(res.data.get()), static_cast<unsigned int>(res.size));
          else
            RCLCPP_ERROR(rclcpp::get_logger("robot_self_filter"),
              "Mesh resource is too large for the STL loader: %zu bytes", res.size);
        }
      }
      break;
    }
    default:
      break;
  }
  return result;
}

template <typename PointT>
class SelfMask
{
protected:
  struct SeeLink
  {
    SeeLink() : body(nullptr), unscaledBody(nullptr), volume(0.0), shadow(true),
                enabled(true), attached(false) {}
    std::string      name;
    bodies::Body    *body;
    bodies::Body    *unscaledBody;
    tf2::Transform   constTransf;
    double           volume;
    bool             shadow;
    bool             enabled;
    bool             attached;
  };

  struct SortBodies
  {
    bool operator()(const SeeLink &b1, const SeeLink &b2)
    {
      // Larger volumes first
      return b1.volume > b2.volume;
    }
  };

public:
  using PointCloud = pcl::PointCloud<PointT>;

  SelfMask(rclcpp::Node::SharedPtr node,
           tf2_ros::Buffer &tf_buffer,
           const std::vector<LinkInfo> &links)
    : node_(node)
    , tf_buffer_(tf_buffer)
  {
    if (!node_->has_parameter("transform_timeout"))
      node_->declare_parameter<double>("transform_timeout", 0.1);
    transform_timeout_ = node_->get_parameter("transform_timeout").as_double();
    if (!std::isfinite(transform_timeout_) || transform_timeout_ < 0.0)
      throw std::invalid_argument("transform_timeout must be finite and nonnegative");
    if (!configure(links))
    {
      freeMemory();
      throw std::runtime_error("Unable to configure complete self-filter collision model");
    }
  }

  ~SelfMask()
  {
    freeMemory();
  }

  void maskContainment(const PointCloud &data_in, std::vector<int> &mask)
  {
    mask.resize(data_in.points.size());
    if (bodies_.empty())
    {
      std::fill(mask.begin(), mask.end(), (int)OUTSIDE);
    }
    else
    {
      std_msgs::msg::Header header;
      pcl_conversions::fromPCL(data_in.header, header);
      assumeFrame(header);
      maskAuxContainment(data_in, mask);
    }
  }

  void maskIntersection(const PointCloud &data_in,
                        const std::string &sensor_frame,
                        const double min_sensor_dist,
                        std::vector<int> &mask,
                        const std::function<void(const tf2::Vector3&)> &intersectionCallback = nullptr)
  {
    mask.resize(data_in.points.size());
    if (bodies_.empty())
    {
      std::fill(mask.begin(), mask.end(), (int)OUTSIDE);
      return;
    }

    std_msgs::msg::Header header;
    pcl_conversions::fromPCL(data_in.header, header);

    assumeFrame(header, sensor_frame, min_sensor_dist);

    if (sensor_frame.empty())
      maskAuxContainment(data_in, mask);
    else
      maskAuxIntersection(data_in, mask, intersectionCallback);
  }

  void maskIntersection(const PointCloud &data_in,
                        const tf2::Vector3 &sensor_pos,
                        const double min_sensor_dist,
                        std::vector<int> &mask,
                        const std::function<void(const tf2::Vector3&)> &intersectionCallback = nullptr)
  {
    mask.resize(data_in.points.size());
    if (bodies_.empty())
    {
      std::fill(mask.begin(), mask.end(), (int)OUTSIDE);
      return;
    }

    std_msgs::msg::Header header;
    pcl_conversions::fromPCL(data_in.header, header);

    assumeFrame(header, sensor_pos, min_sensor_dist);
    maskAuxIntersection(data_in, mask, intersectionCallback);
  }

  void assumeFrame(const std_msgs::msg::Header &header)
  {
    for (auto &sl : bodies_)
    {
      if (!sl.enabled) continue;
      try
      {
        waitForAcquisitionTransform(header, sl.name);
        auto transform_stamped = acquisitionTransform(tf_buffer_, header, sl.name);
        tf2::Quaternion q(
            transform_stamped.transform.rotation.x,
            transform_stamped.transform.rotation.y,
            transform_stamped.transform.rotation.z,
            transform_stamped.transform.rotation.w);
        tf2::Vector3 t(
            transform_stamped.transform.translation.x,
            transform_stamped.transform.translation.y,
            transform_stamped.transform.translation.z);

        tf2::Transform tf2_transform(q, t);
        sl.body->setPose(tf2_transform * sl.constTransf);
        sl.unscaledBody->setPose(tf2_transform * sl.constTransf);
      }
      catch(const tf2::TransformException &error)
      {
        // Never classify a cloud using an old arm pose or an identity fallback.
        throw std::runtime_error("Acquisition-time TF unavailable for " + sl.name + ": " + error.what());
      }
    }
    computeBoundingSpheres();
  }

  void assumeFrame(const std_msgs::msg::Header &header,
                   const tf2::Vector3 &sensor_pos,
                   const double min_sensor_dist)
  {
    assumeFrame(header);
    sensor_pos_       = sensor_pos;
    min_sensor_dist_  = min_sensor_dist;
  }

  void assumeFrame(const std_msgs::msg::Header &header,
                   const std::string &sensor_frame,
                   const double min_sensor_dist)
  {
    assumeFrame(header);

    if (!sensor_frame.empty())
    {
      try
      {
        waitForAcquisitionTransform(header, sensor_frame);
        auto transform_stamped = acquisitionTransform(tf_buffer_, header, sensor_frame);
        tf2::Vector3 t(
            transform_stamped.transform.translation.x,
            transform_stamped.transform.translation.y,
            transform_stamped.transform.translation.z);
        sensor_pos_ = t;
      }
      catch(const tf2::TransformException &error)
      {
        throw std::runtime_error("Acquisition-time sensor TF unavailable: " + std::string(error.what()));
      }
    }
    else
    {
      sensor_pos_ = tf2::Vector3(0,0,0);
    }
    min_sensor_dist_ = min_sensor_dist;
  }

  int getMaskContainment(const tf2::Vector3 &pt) const
  {
    for (auto &sl : bodies_)
    {
      if (!sl.enabled) continue;
      if (sl.body->containsPoint(pt))
        return INSIDE;
    }
    return OUTSIDE;
  }

  int getMaskIntersection(const tf2::Vector3 &pt,
                          const std::function<void(const tf2::Vector3&)> &intersectionCallback = nullptr) const
  {
    for (auto &sl : bodies_)
      if (sl.enabled && sl.unscaledBody->containsPoint(pt))
        return INSIDE;

    tf2::Vector3 dir = sensor_pos_ - pt;
    double lng = dir.length();
    if (lng < min_sensor_dist_) return INSIDE;

    if (lng == 0.0) return getMaskContainment(pt);
    dir /= lng;
    for (auto &sl : bodies_)
    {
      if (!sl.enabled || !sl.shadow) continue;
      std::vector<tf2::Vector3> hits;
      if (sl.body->intersectsRay(pt, dir, &hits, 1))
      {
        tf2::Vector3 diff = sensor_pos_ - hits[0];
        if (dir.dot(diff) >= 0.0)
        {
          if (intersectionCallback) intersectionCallback(hits[0]);
          return SHADOW;
        }
      }
    }

    for (auto &sl : bodies_)
    {
      if (!sl.enabled) continue;
      if (sl.body->containsPoint(pt))
        return INSIDE;
    }
    return OUTSIDE;
  }

  void getLinkNames(std::vector<std::string> &frames) const
  {
    for (auto &sl : bodies_)
      frames.push_back(sl.name);
  }

  const std::vector<SeeLink>& getBodies() const
  {
    return bodies_;
  }

  void setAttachedBoxEnabled(bool enabled)
  {
    for (auto &sl : bodies_)
    {
      if (sl.attached)
      {
        sl.enabled = enabled;
        return;
      }
    }
  }

  bool hasAttachedBox() const
  {
    for (const auto &sl : bodies_)
      if (sl.attached) return true;
    return false;
  }

protected:
  void waitForAcquisitionTransform(const std_msgs::msg::Header &header, const std::string &link)
  {
    // TransformListener owns an independent spinning thread; allow same-stamp
    // arm TF to arrive shortly after the cloud without ever using latest TF.
    if (transform_timeout_ > 0.0)
      tf_buffer_.canTransform(header.frame_id, link,
        rclcpp::Time(header.stamp, node_->get_clock()->get_clock_type()),
        rclcpp::Duration::from_seconds(transform_timeout_));
  }

  void freeMemory()
  {
    for (auto &sl : bodies_)
    {
      if (sl.body)         delete sl.body;
      if (sl.unscaledBody) delete sl.unscaledBody;
    }
    bodies_.clear();
  }

  bool configure(const std::vector<LinkInfo> &links)
  {
    freeMemory();
    sensor_pos_ = tf2::Vector3(0, 0, 0);

    std::string content;
    if (!node_->get_parameter("robot_description", content) || content.empty())
    {
      RCLCPP_ERROR(node_->get_logger(), "Robot model not found!");
      return false;
    }
    auto urdfModel = std::make_shared<urdf::Model>();
    if (!urdfModel->initString(content))
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to parse URDF!");
      return false;
    }

    for (auto &linfo : links)
    {
      auto urdf_link = urdfModel->getLink(linfo.name);
      std::string urdf_link_name = linfo.name;
      std::string::size_type separator = urdf_link_name.find('/');
      while (!urdf_link && separator != std::string::npos)
      {
        urdf_link_name.erase(0, separator + 1U);
        urdf_link = urdfModel->getLink(urdf_link_name);
        separator = urdf_link_name.find('/');
      }
      if (!urdf_link)
      {
        RCLCPP_WARN(node_->get_logger(),
          "Self-filter link '%s' was not found in robot_description",
          linfo.name.c_str());
        return false;
      }

      const urdf::Link *link = urdf_link.get();
      if (!(link->collision && link->collision->geometry))
      {
        RCLCPP_WARN(node_->get_logger(),
          "Self-filter link '%s' has no collision geometry", urdf_link_name.c_str());
        return false;
      }

      // Collect collision geometry
      std::vector<urdf::CollisionSharedPtr> collisions = link->collision_array;
      if (collisions.empty() && link->collision)
        collisions.push_back(link->collision);

      for (auto &coll : collisions)
      {
        shapes::Shape *shape = constructShape(coll->geometry.get());
        if (!shape) return false;

        SeeLink sl;
        sl.name       = linfo.name;
        sl.shadow     = linfo.shadow;
        sl.constTransf = urdfPose2TFTransform(coll->origin);
        sl.body       = bodies::createBodyFromShape(shape);

        if (sl.body)
        {
          // handle shape type
          switch (sl.body->getType())
          {
            case shapes::SPHERE:
            {
              auto sph = dynamic_cast<bodies::Sphere*>(sl.body);
              // single scale/padding only
              sph->setScale(linfo.scale);
              sph->setPadding(linfo.padding);
              break;
            }
            case shapes::BOX:
            {
              auto bx = dynamic_cast<bodies::Box*>(sl.body);
              if (linfo.box_scale.size() == 3 && linfo.box_padding.size() == 3)
              {
                bx->setScale(linfo.box_scale[0],
                             linfo.box_scale[1],
                             linfo.box_scale[2]);
                bx->setPadding(linfo.box_padding[0],
                               linfo.box_padding[1],
                               linfo.box_padding[2]);
              }
              else
              {
                // fallback
                bx->setScale(linfo.scale, linfo.scale, linfo.scale);
                bx->setPadding(linfo.padding, linfo.padding, linfo.padding);
              }
              break;
            }
            case shapes::CYLINDER:
            {
              auto cyl = dynamic_cast<bodies::Cylinder*>(sl.body);
              if (linfo.cylinder_scale.size() == 2 && linfo.cylinder_padding.size() == 2)
              {
                cyl->setScale(linfo.cylinder_scale[0],
                              linfo.cylinder_scale[1]);
                cyl->setPadding(linfo.cylinder_padding[0],
                                linfo.cylinder_padding[1]);
              }
              else
              {
                // fallback
                cyl->setScale(linfo.scale, linfo.scale);
                cyl->setPadding(linfo.padding, linfo.padding);
              }
              break;
            }
            case shapes::MESH:
            {
              // Mesh scaling and padding are not currently configurable.
              break;
            }
            default:
              break;
          }

          // compute volume
          sl.volume        = sl.body->computeVolume();
          sl.unscaledBody  = bodies::createBodyFromShape(shape);

          bodies_.push_back(sl);
        }
        delete shape;
      }
    }

    if (!configureAttachedBox())
      return false;

    // Sort descending by volume
    std::sort(bodies_.begin(), bodies_.end(), SortBodies());

    bspheres_.resize(bodies_.size());
    bspheresRadius2_.resize(bodies_.size());
    unscaledBspheres_.resize(bodies_.size());
    unscaledBspheresRadius2_.resize(bodies_.size());
    return true;
  }

  bool configureAttachedBox()
  {
    auto get_string = [&](const std::string &name, const std::string &fallback) {
      if (!node_->has_parameter(name)) node_->declare_parameter<std::string>(name, fallback);
      return node_->get_parameter(name).as_string();
    };
    auto get_bool = [&](const std::string &name, bool fallback) {
      if (!node_->has_parameter(name)) node_->declare_parameter<bool>(name, fallback);
      return node_->get_parameter(name).as_bool();
    };
    auto get_vector = [&](const std::string &name, const std::vector<double> &fallback) {
      if (!node_->has_parameter(name)) node_->declare_parameter<std::vector<double>>(name, fallback);
      return node_->get_parameter(name).as_double_array();
    };

    const std::string frame = get_string("attached_box.frame", "");
    if (frame.empty())
      return true;

    const std::vector<double> size = get_vector("attached_box.size", {0.0, 0.0, 0.0});
    const std::vector<double> padding =
      get_vector("attached_box.padding", {0.01, 0.01, 0.01});
    if (size.size() != 3 || padding.size() != 3)
    {
      RCLCPP_ERROR(node_->get_logger(),
        "attached_box.size and attached_box.padding must each have 3 values");
      return false;
    }
    for (double value : size)
    {
      if (!std::isfinite(value) || value <= 0.0)
      {
        RCLCPP_ERROR(node_->get_logger(),
          "attached_box.size values must be positive and finite");
        return false;
      }
    }
    for (double value : padding)
    {
      if (!std::isfinite(value) || value < 0.0)
      {
        RCLCPP_ERROR(node_->get_logger(),
          "attached_box.padding values must be nonnegative and finite");
        return false;
      }
    }
    for (const auto &existing : bodies_)
    {
      if (existing.name == frame)
      {
        RCLCPP_ERROR(node_->get_logger(),
          "attached_box.frame '%s' conflicts with a selected URDF link", frame.c_str());
        return false;
      }
    }

    shapes::Shape *shape = new shapes::Box(size[0], size[1], size[2]);
    SeeLink sl;
    sl.name = frame;
    sl.shadow = get_bool("attached_box.shadow", false);
    sl.enabled = get_bool("attached_box.enabled", false);
    sl.attached = true;
    sl.constTransf.setIdentity();
    sl.body = bodies::createBodyFromShape(shape);
    auto *box = dynamic_cast<bodies::Box*>(sl.body);
    if (!box)
    {
      RCLCPP_ERROR(node_->get_logger(),
        "Unable to create attached box body for frame '%s'", frame.c_str());
      if (sl.body) delete sl.body;
      delete shape;
      return false;
    }
    box->setScale(1.0, 1.0, 1.0);
    box->setPadding(padding[0], padding[1], padding[2]);
    sl.volume = sl.body->computeVolume();
    sl.unscaledBody = bodies::createBodyFromShape(shape);
    delete shape;
    if (!sl.unscaledBody)
    {
      RCLCPP_ERROR(node_->get_logger(),
        "Unable to create unscaled attached box body for frame '%s'", frame.c_str());
      delete sl.body;
      return false;
    }
    bodies_.push_back(sl);
    return true;
  }

  void computeBoundingSpheres()
  {
    std::vector<bodies::BoundingSphere> activeSpheres;
    activeSpheres.reserve(bodies_.size());
    for (size_t i = 0; i < bodies_.size(); ++i)
    {
      bodies_[i].body->computeBoundingSphere(bspheres_[i]);
      bspheresRadius2_[i] = bspheres_[i].radius * bspheres_[i].radius;
      bodies_[i].unscaledBody->computeBoundingSphere(unscaledBspheres_[i]);
      unscaledBspheresRadius2_[i] =
        unscaledBspheres_[i].radius * unscaledBspheres_[i].radius;
      if (bodies_[i].enabled)
        activeSpheres.push_back(bspheres_[i]);
    }
    if (activeSpheres.empty())
    {
      mergedSphere_.center = tf2::Vector3(0.0, 0.0, 0.0);
      mergedSphere_.radius = 0.0;
    }
    else
    {
      bodies::mergeBoundingSpheres(activeSpheres, mergedSphere_);
    }
  }

  void maskAuxContainment(const PointCloud &data_in, std::vector<int> &mask)
  {
    // Merge bounding spheres for a quick cull (enabled bodies only)
    const bodies::BoundingSphere &bound = mergedSphere_;
    double radiusSq = bound.radius * bound.radius;

    for (size_t i = 0; i < data_in.points.size(); ++i)
    {
      tf2::Vector3 pt(data_in.points[i].x, data_in.points[i].y, data_in.points[i].z);
      int out = OUTSIDE;
      double dist2 = (pt - bound.center).length2();
      if (dist2 < radiusSq)
      {
        for (size_t body_index = 0; body_index < bodies_.size(); ++body_index)
        {
          if (!bodies_[body_index].enabled) continue;
          const double body_distance2 =
            (pt - bspheres_[body_index].center).length2();
          if (body_distance2 < bspheresRadius2_[body_index] &&
              bodies_[body_index].body->containsPoint(pt))
          {
            out = INSIDE;
            break;
          }
        }
      }
      mask[i] = out;
    }
  }

  void maskAuxIntersection(const PointCloud &data_in,
                           std::vector<int> &mask,
                           const std::function<void(const tf2::Vector3&)> &callback)
  {
    const bodies::BoundingSphere &bound = mergedSphere_;
    double radiusSq = bound.radius * bound.radius;
    std::vector<tf2::Vector3> hits;
    hits.reserve(2);

    for (size_t i = 0; i < data_in.points.size(); ++i)
    {
      tf2::Vector3 pt(data_in.points[i].x, data_in.points[i].y, data_in.points[i].z);
      int out = OUTSIDE;
      double dist2 = (pt - bound.center).length2();

      // Quick check if inside the unscaled shape
      if (dist2 < radiusSq)
      {
        for (size_t body_index = 0; body_index < bodies_.size(); ++body_index)
        {
          if (!bodies_[body_index].enabled) continue;
          const double body_distance2 =
            (pt - unscaledBspheres_[body_index].center).length2();
          if (body_distance2 < unscaledBspheresRadius2_[body_index] &&
              bodies_[body_index].unscaledBody->containsPoint(pt))
          {
            out = INSIDE;
            break;
          }
        }
      }

      if (out == OUTSIDE)
      {
        tf2::Vector3 dir = sensor_pos_ - pt;
        double lng = dir.length();
        if (lng < min_sensor_dist_)
        {
          out = INSIDE;
        }
        else
        {
          dir /= lng;
          // Ray intersect
          for (auto &sl : bodies_)
          {
            if (!sl.enabled || !sl.shadow) continue;
            hits.clear();
            if (sl.body->intersectsRay(pt, dir, &hits, 1))
            {
              tf2::Vector3 diff = sensor_pos_ - hits[0];
              if (dir.dot(diff) >= 0.0)
              {
                if (callback) callback(hits[0]);
                out = SHADOW;
                break;
              }
            }
          }
          if (out == OUTSIDE && dist2 < radiusSq)
          {
            for (size_t body_index = 0; body_index < bodies_.size(); ++body_index)
            {
              if (!bodies_[body_index].enabled) continue;
              const double body_distance2 =
                (pt - bspheres_[body_index].center).length2();
              if (body_distance2 < bspheresRadius2_[body_index] &&
                  bodies_[body_index].body->containsPoint(pt))
              {
                out = INSIDE;
                break;
              }
            }
          }
        }
      }
      mask[i] = out;
    }
  }

  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer        &tf_buffer_;

  double                   transform_timeout_{0.1};
  tf2::Vector3             sensor_pos_{0, 0, 0};
  double                   min_sensor_dist_{0.0};
  std::vector<SeeLink>     bodies_;
  bodies::BoundingSphere   mergedSphere_;
  std::vector<bodies::BoundingSphere> bspheres_;
  std::vector<double>      bspheresRadius2_;
  std::vector<bodies::BoundingSphere> unscaledBspheres_;
  std::vector<double>      unscaledBspheresRadius2_;
};

}  // namespace robot_self_filter

#endif  // ROBOT_SELF_FILTER_SELF_MASK_
