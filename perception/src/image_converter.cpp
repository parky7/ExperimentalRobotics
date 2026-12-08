#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <iostream>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.hpp>

#include "box_match.hpp"
#include "face_fit.hpp"

class ImageConverter : public rclcpp::Node
{
private:
  image_transport::Subscriber image_sub_;
  image_transport::Publisher image_pub_;
  image_transport::Subscriber depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;

  std::string window_name_;
  cv::Mat depth;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<
    geometry_msgs::msg::PointStamped
  >::SharedPtr object_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr box_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  double box_thickness_;
  perception::BoxModel box_model_;
  int min_region_pixels_ = 12;
  double depth_gate_ = 0.15;
  std::vector<int64_t> hsv_low_;
  std::vector<int64_t> hsv_high_;

  // Median depth in m over the middle of a region, away from its edges where depth mixes with the background.
  double regionDepth(const cv::Mat & mask, const cv::Rect & bounds) const
  {
    std::vector<uint16_t> samples;
    const int top = std::max(bounds.y + bounds.height / 5, 0);
    const int bottom = std::min({bounds.y + bounds.height * 4 / 5, depth.rows, mask.rows});
    const int left = std::max(bounds.x + bounds.width * 3 / 20, 0);
    const int right = std::min({bounds.x + bounds.width * 17 / 20, depth.cols, mask.cols});
    for (int v = top; v < bottom; ++v) {
      for (int u = left; u < right; ++u) {
        const uint16_t d_val = depth.at<uint16_t>(v, u);
        if (d_val != 0 && mask.at<uchar>(v, u) != 0) {
          samples.push_back(d_val);
        }
      }
    }
    return perception::median_depth(samples, 20);
  }

  // Cuts a region down to the pixels within depth_gate_ of its depth z and keeps the largest piece. Updates the
  // mask, bounds, outline and depth. False when nothing is left.
  bool gateByDepth(cv::Mat & mask, cv::Rect & bounds, std::vector<cv::Point> & outline, double & z) const
  {
    cv::Mat near = cv::Mat::zeros(mask.size(), CV_8UC1);
    const int bottom = std::min({bounds.y + bounds.height, depth.rows, mask.rows});
    const int right = std::min({bounds.x + bounds.width, depth.cols, mask.cols});
    for (int v = std::max(bounds.y, 0); v < bottom; ++v) {
      for (int u = std::max(bounds.x, 0); u < right; ++u) {
        const uint16_t d_val = depth.at<uint16_t>(v, u);
        if (d_val != 0 && mask.at<uchar>(v, u) != 0 && std::abs(d_val / 1000.0 - z) <= depth_gate_) {
          near.at<uchar>(v, u) = 255;
        }
      }
    }
    // Break the thin links left between the box and what touched it.
    cv::morphologyEx(near, near, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)));
    std::vector<std::vector<cv::Point>> pieces;
    cv::findContours(near, pieces, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (pieces.empty()) {
      return false;
    }
    std::size_t largest = 0;
    for (std::size_t k = 1; k < pieces.size(); ++k) {
      if (cv::contourArea(pieces[k]) > cv::contourArea(pieces[largest])) {
        largest = k;
      }
    }
    outline = pieces[largest];
    bounds = cv::boundingRect(outline);
    mask = cv::Mat::zeros(mask.size(), CV_8UC1);
    cv::drawContours(mask, pieces, static_cast<int>(largest), cv::Scalar(255), cv::FILLED);
    const double gated = regionDepth(mask, bounds);
    if (std::isfinite(gated)) {
      z = gated;
    }
    return bounds.width > 0 && bounds.height > 0;
  }

  // Fits the box face to depth points inside the detected outline, in base_link. Uses the middle of the outline
  // to stay clear of the edges, where depth mixes with the background.
  perception::FaceFit fitFaceInBase(
    const cv::Mat & face_mask, const cv::Rect & bounds, const std::string & camera_frame)
  {
    geometry_msgs::msg::TransformStamped camera_to_base;
    try {
      camera_to_base = tf_buffer_->lookupTransform("base_link", camera_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return perception::FaceFit{};
    }
    tf2::Transform transform;
    tf2::fromMsg(camera_to_base.transform, transform);

    std::vector<perception::FacePoint> points;
    const int top = bounds.y + bounds.height / 5;
    const int bottom = bounds.y + bounds.height * 4 / 5;
    const int left = bounds.x + bounds.width * 3 / 20;
    const int right = bounds.x + bounds.width * 17 / 20;
    const int rows = std::min({bottom, depth.rows, face_mask.rows});
    const int cols = std::min({right, depth.cols, face_mask.cols});
    for (int v = std::max(top, 0); v < rows; v += 2) {
      for (int u = std::max(left, 0); u < cols; u += 2) {
        const uint16_t d_val = depth.at<uint16_t>(v, u);
        if (d_val == 0 || face_mask.at<uchar>(v, u) == 0) {
          continue;
        }
        const double z = d_val / 1000.0;
        const tf2::Vector3 point = transform * tf2::Vector3((u - cx) * z / fx, (v - cy) * z / fy, z);
        points.push_back({point.x(), point.y()});
      }
    }
    return perception::fitFace(points);
  }

  void publishObjectInBase(
    double X,
    double Y,
    double Z,
    double angle,
    double width,
    double height,
    const perception::FaceFit &face,
    const std_msgs::msg::Header &image_header)
  {
    geometry_msgs::msg::PointStamped camera_point;

    camera_point.header = image_header;

    camera_point.point.x= X;
    camera_point.point.y= Y;
    camera_point.point.z = Z;

    try{
      geometry_msgs::msg::PointStamped robot_point;

      tf_buffer_->transform(
        camera_point,
        robot_point,
        "base_link"
      );

      object_pub_->publish(robot_point);

      // Face centre with the heading that points straight into the face, for docking. Without a face fit, point
      // along the line of sight and give the yaw a huge variance so box_docker ignores it.
      geometry_msgs::msg::PoseWithCovarianceStamped face_pose;
      face_pose.header = robot_point.header;
      face_pose.pose.pose.position = robot_point.point;
      tf2::Quaternion heading;
      heading.setRPY(
        0.0, 0.0, face.valid ? face.yaw : std::atan2(robot_point.point.y, robot_point.point.x));
      face_pose.pose.pose.orientation = tf2::toMsg(heading);
      face_pose.pose.covariance[35] = face.valid ? face.yaw_variance : 1e6;
      pose_pub_->publish(face_pose);

      geometry_msgs::msg::PoseStamped camera_pose;
      camera_pose.header = image_header;
      camera_pose.pose.position.x = X;
      camera_pose.pose.position.y = Y;
      camera_pose.pose.position.z = Z + box_thickness_ / 2.0;
      tf2::Quaternion rotation;
      rotation.setRPY(0.0, 0.0, angle);
      camera_pose.pose.orientation = tf2::toMsg(rotation);

      geometry_msgs::msg::PoseStamped robot_pose;
      tf_buffer_->transform(camera_pose, robot_pose, "base_link");

      visualization_msgs::msg::Marker box;
      box.header = robot_pose.header;
      box.ns = "detected_box";
      box.id = 0;
      box.type = visualization_msgs::msg::Marker::CUBE;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.pose = robot_pose.pose;
      box.scale.x = width;
      box.scale.y = height;
      box.scale.z = box_thickness_;
      box.color.r = 0.55f;
      box.color.g = 0.27f;
      box.color.b = 0.07f;
      box.color.a = 1.0f;
      box.lifetime.sec = 0;
      box.lifetime.nanosec = 500000000;
      box_pub_->publish(box);

      RCLCPP_INFO(
        this->get_logger(),
        "Object in base_link: X=%.3f Y=%.3f Z=%.3f",
        robot_point.point.x,
        robot_point.point.y,
        robot_point.point.z
      );

    }catch(const tf2::TransformException &ex){
      RCLCPP_WARN(
        this->get_logger(),
        "TF2 failed: %s",
        ex.what()
      );
    }
  }

public:
  ImageConverter()
  : Node("image_converter")
  {
    window_name_ = "Image window";
    cv::namedWindow(window_name_);
    box_thickness_ = this->declare_parameter<double>("box_thickness", 0.08);
    // The face the robot docks to. Brown regions of another size are ignored.
    box_model_.width = this->declare_parameter<double>("box_width", box_model_.width);
    box_model_.height = this->declare_parameter<double>("box_height", box_model_.height);
    box_model_.tolerance = this->declare_parameter<double>("size_tolerance", box_model_.tolerance);
    box_model_.min_fill = this->declare_parameter<double>("min_fill", box_model_.min_fill);
    min_region_pixels_ = this->declare_parameter<int>("min_region_pixels", min_region_pixels_);
    // Keep only pixels within this many m of a region's depth, so the box splits from brown things behind or
    // below it, such as a person holding it. 0 turns it off.
    depth_gate_ = this->declare_parameter<double>("depth_gate", depth_gate_);
    // OpenCV HSV: hue 0-180, saturation and value 0-255.
    hsv_low_ = this->declare_parameter<std::vector<int64_t>>("hsv_low", std::vector<int64_t>{0, 35, 15});
    hsv_high_ = this->declare_parameter<std::vector<int64_t>>("hsv_high", std::vector<int64_t>{25, 255, 95});
    if (hsv_low_.size() != 3 || hsv_high_.size() != 3) {
      throw std::invalid_argument("hsv_low and hsv_high need three values: hue, saturation, value");
    }
    RCLCPP_INFO(
      this->get_logger(), "Looking for a %.3f x %.3f m box face (width x height), within %.0f %%",
      box_model_.width, box_model_.height, box_model_.tolerance * 100.0);

    image_sub_ = image_transport::create_subscription(
      this,
      "/camera/camera/color/image_raw",
      std::bind(&ImageConverter::imageCb, this, std::placeholders::_1),
      "raw");

    image_pub_ = image_transport::create_publisher(this, "/image_converter/output_video");
    
    camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/camera/color/camera_info", 10, 
      std::bind(&ImageConverter::cameraCB, this, std::placeholders::_1));

    depth_sub_ = image_transport::create_subscription(
      this,
      "/camera/camera/aligned_depth_to_color/image_raw",
      std::bind(&ImageConverter::depthCB, this, std::placeholders::_1), "raw");
    
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(
        this->get_clock()
      );

      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
        *tf_buffer_
      );

      object_pub_ = this->create_publisher<
        geometry_msgs::msg::PointStamped
      >("/object_position", 10);
      box_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/object_box", 10);
      pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/object_pose", 10);
  }

  ~ImageConverter()
  {
    cv::destroyWindow(window_name_);
  }

  void cameraCB(const sensor_msgs::msg::CameraInfo::SharedPtr msg){
    fx = msg->k[0];
    fy = msg->k[4];
    cx = msg->k[2];
    cy = msg->k[5];
  }

  void depthCB(const sensor_msgs::msg::Image::ConstSharedPtr msg){
    cv_bridge::CvImagePtr cv_ptr;
    try{
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_16UC1);
      depth = cv_ptr->image;
    }
    catch (cv_bridge::Exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }
  }

  void imageCb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    cv::Mat imageHSV, output, denoised;
    cv::cvtColor(cv_ptr->image, imageHSV, cv::COLOR_BGR2HSV);
    cv::inRange(
      imageHSV,
      cv::Scalar(static_cast<double>(hsv_low_[0]), static_cast<double>(hsv_low_[1]), static_cast<double>(hsv_low_[2])),
      cv::Scalar(static_cast<double>(hsv_high_[0]), static_cast<double>(hsv_high_[1]), static_cast<double>(hsv_high_[2])),
      output);
    
    cv::Mat kernal = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5,5));
    cv::morphologyEx(output, denoised, cv::MORPH_CLOSE, kernal);

    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    
    cv::findContours(denoised.clone(), contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    // Choose the brown region whose size at its depth best matches the box. Other brown things and shadows make
    // many regions, and the largest is often not the box.
    int box_contour = -1;
    std::vector<cv::Point> box_outline;
    cv::Rect box_bounds;
    double best_mismatch = 0.0;
    double box_depth = 0.0;
    perception::Region box_region;
    cv::Mat box_mask;
    double largest_rejected = 0.0;
    char rejected_text[160] = "";
    if (!depth.empty() && fx > 0 && fy > 0) {
      for (size_t i = 0; i < contours.size(); i++) {
        cv::Rect bounds = cv::boundingRect(contours[i]);
        if (bounds.width < min_region_pixels_ || bounds.height < min_region_pixels_) {
          continue;
        }
        cv::Mat mask = cv::Mat::zeros(denoised.size(), CV_8UC1);
        cv::drawContours(mask, contours, static_cast<int>(i), cv::Scalar(255), cv::FILLED);
        double z = regionDepth(mask, bounds);
        if (!std::isfinite(z)) {
          continue;
        }
        std::vector<cv::Point> outline = contours[i];
        if (depth_gate_ > 0.0 && !gateByDepth(mask, bounds, outline, z)) {
          continue;
        }
        const perception::Region region = perception::size_region(
          bounds.x, bounds.y, bounds.width, bounds.height, cv::contourArea(outline), z, fx, fy,
          denoised.cols, denoised.rows);
        const double mismatch = perception::box_mismatch(region, box_model_);
        if (mismatch < 0.0) {
          cv::rectangle(cv_ptr->image, bounds, cv::Scalar(0, 0, 160), 1);  // Rejected: dark red outline.
          if (bounds.area() > largest_rejected) {
            largest_rejected = bounds.area();
            std::snprintf(
              rejected_text, sizeof(rejected_text), "%.2f x %.2f m at %.2f m, fill %.2f%s%s",
              region.width, region.height, z, region.fill, region.width_cut ? ", cut at the side" : "",
              region.height_cut ? ", cut at the top or bottom" : "");
          }
          continue;
        }
        if (box_contour < 0 || mismatch < best_mismatch) {
          box_contour = static_cast<int>(i);
          box_outline = outline;
          box_bounds = bounds;
          best_mismatch = mismatch;
          box_depth = z;
          box_region = region;
          box_mask = mask;
        }
      }
    }

    if (box_contour < 0 && largest_rejected > 0.0) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "No brown region matches the %.3f x %.3f m box. Largest: %s", box_model_.width, box_model_.height,
        rejected_text);
    }

    if (box_contour >= 0) {
      const cv::RotatedRect box_rect = cv::minAreaRect(box_outline);
      const cv::Rect bounds = box_bounds;
      // The middle of the bounding rectangle. Docking needs only its horizontal position, which is always in view.
      const cv::Point center(bounds.x + bounds.width / 2, bounds.y + bounds.height / 2);
      cv::Point2f corners[4];
      box_rect.points(corners);
      for(int i = 0; i < 4; i++){
        cv::line(cv_ptr->image, corners[i], corners[(i + 1) % 4], cv::Scalar(255,10,10), 2);
      }
      cv::circle(cv_ptr->image, center, 5, cv::Scalar(0,0,255), cv::FILLED);

      char size_text[64];
      std::snprintf(
        size_text, sizeof(size_text), "Box %.2f x %.2f m at %.2f m", box_region.width, box_region.height, box_depth);
      cv::putText(cv_ptr->image, size_text, cv::Point(5,15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0,255,0), 2);

      const double X = (center.x - cx) * box_depth / fx;
      const double Y = (center.y - cy) * box_depth / fy;
      std::string depth_text = "X: " + std::to_string(X) + " Y: " + std::to_string(Y);
      cv::putText(cv_ptr->image, depth_text, cv::Point(5, 35), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 255, 0), 2);

      const perception::FaceFit face = fitFaceInBase(box_mask, bounds, msg->header.frame_id);
      char face_text[64];
      if (face.valid) {
        std::snprintf(face_text, sizeof(face_text), "Face: %.1f deg +/- %.1f",
          face.yaw * 180.0 / CV_PI, std::sqrt(face.yaw_variance) * 180.0 / CV_PI);
      } else {
        std::snprintf(face_text, sizeof(face_text), "Face: no fit");
      }
      cv::putText(cv_ptr->image, face_text, cv::Point(5, 55), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 255, 255), 2);

      const double angle = box_rect.angle * CV_PI / 180.0;
      publishObjectInBase(X, Y, box_depth, angle, box_region.width, box_region.height, face, msg->header);
    }

    cv::imshow(window_name_, imageHSV);
    cv::imshow("rbg", cv_ptr->image);
    cv::imshow("denoised", denoised);
    cv::waitKey(3);

    image_pub_.publish(cv_ptr->toImageMsg());
  }
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ImageConverter>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}