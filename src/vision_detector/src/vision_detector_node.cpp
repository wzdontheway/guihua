/*
 * vision_detector_node.cpp
 *
 * ROS2 视觉检测节点：
 *   - YOLO 目标检测 (模拟模式 / 真实模式)
 *   - 深度图获取 3D 位置
 *   - 发布目标 PoseArray + TF
 *
 * 话题:
 *   订阅: /camera/color/image_raw   (彩色图)
 *         /camera/depth/image_raw   (深度图)
 *   发布: /vision/target_left       (左臂目标 PoseArray)
 *         /vision/target_right     (右臂目标 PoseArray)
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>

#include <vector>
#include <memory>
#include <string>
#include <mutex>
#include <rcpputils/filesystem_helper.hpp>

// ==================== 检测结果 ====================
struct GraspTarget {
    std::string label;
    float confidence;
    cv::Rect bbox;
    cv::Point3f position_3d;
    geometry_msgs::msg::Pose pose;
    bool valid = false;
};

// ==================== 相机内参 ====================
struct CameraIntrinsics {
    double fx = 615.9064697637939;
    double fy = 615.9121697856237;
    double cx = 640.3117956999217;
    double cy = 361.0630954417769;
    double depth_scale = 0.001f;

    cv::Point3f depthTo3D(int u, int v, float depth_mm) const {
        return cv::Point3f(
            (u - cx) * depth_mm / fx,
            (v - cy) * depth_mm / fy,
            depth_mm
        );
    }
};

// ==================== YOLO 检测器 ====================
class YoloDetector {
public:
    YoloDetector(const std::string& model_path) {
        if (!model_path.empty() && rcpputils::fs::exists(model_path)) {
            net_ = cv::dnn::readNet(model_path);
            net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
            net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
            loaded_ = true;
            RCLCPP_INFO(rclcpp::get_logger("YoloDetector"), "YOLO model loaded: %s", model_path.c_str());
        } else {
            RCLCPP_WARN(rclcpp::get_logger("YoloDetector"), "No YOLO model, using simulation mode");
            loaded_ = false;
        }
    }

    std::vector<GraspTarget> detect(const cv::Mat& color_img,
                                   const cv::Mat& depth_img,
                                   const CameraIntrinsics& intr,
                                   int max_detections = 2) {
        std::vector<GraspTarget> results;

        if (!loaded_ || color_img.empty()) {
            if (color_img.empty()) return results;

            int h = color_img.rows, w = color_img.cols;
            int cx = w / 2, cy = h / 2;

            GraspTarget sim;
            sim.label = "sim_target";
            sim.confidence = 0.95f;
            sim.bbox = cv::Rect(cx - 50, cy - 50, 100, 100);
            sim.valid = true;

            float avg_depth = 500.0f;
            if (!depth_img.empty()) {
                cv::Mat roi = depth_img(sim.bbox);
                if (!roi.empty()) {
                    avg_depth = cv::mean(roi).val[0] * intr.depth_scale * 1000.0f;
                    if (avg_depth <= 0 || std::isnan(avg_depth)) avg_depth = 500.0f;
                }
            }

            sim.position_3d = intr.depthTo3D(cx, cy, avg_depth);
            sim.pose.position.x = sim.position_3d.x / 1000.0;
            sim.pose.position.y = sim.position_3d.y / 1000.0;
            sim.pose.position.z = sim.position_3d.z / 1000.0;
            sim.pose.orientation.w = 1.0;
            results.push_back(sim);
            return results;
        }

        cv::Mat blob = cv::dnn::blobFromImage(color_img, 1/255.0, cv::Size(640, 640));
        net_.setInput(blob);
        std::vector<cv::Mat> outputs;
        net_.forward(outputs, net_.getUnconnectedOutLayersNames());

        cv::Mat det = outputs[0];
        det = det.reshape(1, det.total() / det.cols);

        std::vector<GraspTarget> all;
        for (int i = 0; i < det.rows; i++) {
            float* row = det.ptr<float>(i);
            float obj_conf = row[4];
            if (obj_conf < 0.5f) continue;

            int class_id = 0;
            float max_conf = row[5];
            for (int c = 1; c < det.cols - 4; c++) {
                if (row[5 + c] > max_conf) { max_conf = row[5 + c]; class_id = c; }
            }
            float total_conf = obj_conf * max_conf;
            if (total_conf < 0.5f) continue;

            int cx = int(row[0] * color_img.cols);
            int cy = int(row[1] * color_img.rows);
            int bw = int(row[2] * color_img.cols);
            int bh = int(row[3] * color_img.rows);

            GraspTarget tgt;
            tgt.label = std::to_string(class_id);
            tgt.confidence = total_conf;
            tgt.bbox = cv::Rect(cx - bw/2, cy - bh/2, bw, bh);
            tgt.valid = true;

            float depth_m = 0.5f;
            if (!depth_img.empty()) {
                int du = std::clamp(cx, 0, depth_img.cols - 1);
                int dv = std::clamp(cy, 0, depth_img.rows - 1);
                depth_m = depth_img.at<float>(dv, du) * intr.depth_scale;
                if (depth_m <= 0 || std::isnan(depth_m)) depth_m = 0.5f;
            }

            float depth_mm = depth_m * 1000.0f;
            tgt.position_3d = intr.depthTo3D(cx, cy, depth_mm);
            tgt.pose.position.x = tgt.position_3d.x / 1000.0;
            tgt.pose.position.y = tgt.position_3d.y / 1000.0;
            tgt.pose.position.z = tgt.position_3d.z / 1000.0;
            tgt.pose.orientation.w = 1.0;
            all.push_back(tgt);
        }

        std::sort(all.begin(), all.end(),
                  [](const GraspTarget& a, const GraspTarget& b) {
                      return a.confidence > b.confidence;
                  });

        for (int i = 0; i < std::min((int)all.size(), max_detections); i++) {
            results.push_back(all[i]);
        }
        return results;
    }

private:
    cv::dnn::Net net_;
    bool loaded_ = false;
};

// ==================== 视觉检测节点 ====================
class VisionDetectorNode : public rclcpp::Node {
public:
    VisionDetectorNode()
        : Node("vision_detector_node"),
          tf_broadcaster_(this) {

        this->declare_parameter("camera_topic", "/camera");
        this->declare_parameter("yolo_model_path", "");
        this->declare_parameter("max_detections", 2);
        this->declare_parameter("publish_tf", true);

        this->get_parameter("camera_topic", camera_topic_);
        this->get_parameter("yolo_model_path", yolo_model_path_);
        this->get_parameter("publish_tf", publish_tf_);

        RCLCPP_INFO(this->get_logger(), "============================================================");
        RCLCPP_INFO(this->get_logger(), " Vision Detector Node");
        RCLCPP_INFO(this->get_logger(), " Camera: %s", camera_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), " YOLO: %s",
                    yolo_model_path_.empty() ? "SIMULATION" : yolo_model_path_.c_str());
        RCLCPP_INFO(this->get_logger(), "============================================================");

        detector_ = std::make_unique<YoloDetector>(yolo_model_path_);

        std::string color_topic = camera_topic_ + "/color/image_raw";
        std::string depth_topic = camera_topic_ + "/depth/image_raw";

        color_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            color_topic, 10,
            std::bind(&VisionDetectorNode::colorCallback, this, std::placeholders::_1));
        depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            depth_topic, 10,
            std::bind(&VisionDetectorNode::depthCallback, this, std::placeholders::_1));

        target_left_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
            "/vision/target_left", 10);
        target_right_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
            "/vision/target_right", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&VisionDetectorNode::timerCallback, this));

        RCLCPP_INFO(this->get_logger(), " vision_detector_node ready");
    }

private:
    void colorCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        try {
            if (msg->encoding == "rgb8") {
                latest_color_ = cv::Mat(msg->height, msg->width, CV_8UC3,
                                        const_cast<uint8_t*>(&msg->data[0]), msg->step).clone();
                cv::cvtColor(latest_color_, latest_color_, cv::COLOR_RGB2BGR);
            } else if (msg->encoding == "bgr8") {
                latest_color_ = cv::Mat(msg->height, msg->width, CV_8UC3,
                                        const_cast<uint8_t*>(&msg->data[0]), msg->step).clone();
            } else if (msg->encoding == "mono8") {
                cv::Mat mono(msg->height, msg->width, CV_8UC1,
                              const_cast<uint8_t*>(&msg->data[0]), msg->step);
                cv::cvtColor(mono, latest_color_, cv::COLOR_GRAY2BGR);
            }
            new_data_available_ = true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "color callback error: %s", e.what());
        }
    }

    void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        try {
            if (msg->encoding == "32FC1") {
                latest_depth_ = cv::Mat(msg->height, msg->width, CV_32FC1,
                                        const_cast<uint8_t*>(&msg->data[0]), msg->step).clone();
            } else if (msg->encoding == "16UC1") {
                cv::Mat raw(msg->height, msg->width, CV_16UC1,
                            const_cast<uint8_t*>(&msg->data[0]), msg->step);
                raw.convertTo(latest_depth_, CV_32FC1, 0.001);
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "depth callback error: %s", e.what());
        }
    }

    void timerCallback() {
        std::unique_lock<std::mutex> lock(data_mutex_);
        if (!new_data_available_ || latest_color_.empty()) return;

        cv::Mat color = latest_color_.clone();
        cv::Mat depth = latest_depth_.clone();
        new_data_available_ = false;
        lock.unlock();

        auto detections = detector_->detect(color, depth, intrinsics_, 2);
        if (detections.empty()) return;

        geometry_msgs::msg::PoseArray left_arr, right_arr;
        left_arr.header.frame_id = camera_topic_ + "_link";
        right_arr.header.frame_id = camera_topic_ + "_link";

        for (size_t i = 0; i < detections.size(); i++) {
            auto& det = detections[i];
            det.pose.orientation.x = 0.707;
            det.pose.orientation.y = 0;
            det.pose.orientation.z = 0;
            det.pose.orientation.w = 0.707;

            if (i == 0) left_arr.poses.push_back(det.pose);
            else right_arr.poses.push_back(det.pose);

            if (publish_tf_) {
                std::string child = (i == 0) ? "target_left_grasp" : "target_right_grasp";
                geometry_msgs::msg::TransformStamped tf;
                tf.header.stamp = this->get_clock()->now();
                tf.header.frame_id = camera_topic_ + "_link";
                tf.child_frame_id = child;
                tf.transform.translation.x = det.pose.position.x;
                tf.transform.translation.y = det.pose.position.y;
                tf.transform.translation.z = det.pose.position.z;
                tf.transform.rotation = det.pose.orientation;
                tf_broadcaster_.sendTransform(tf);
            }
        }

        target_left_pub_->publish(left_arr);
        if (!right_arr.poses.empty()) target_right_pub_->publish(right_arr);

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "Detections: %zu", detections.size());
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;

    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr target_left_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr target_right_pub_;

    tf2_ros::TransformBroadcaster tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::unique_ptr<YoloDetector> detector_;
    CameraIntrinsics intrinsics_;

    cv::Mat latest_color_;
    cv::Mat latest_depth_;
    std::mutex data_mutex_;
    bool new_data_available_ = false;

    std::string camera_topic_;
    std::string yolo_model_path_;
    bool publish_tf_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VisionDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
