/*
 * File: vision_module.hpp
 * Purpose: 视觉感知模块 - 抽象接口与实现
 *
 * 【6D位姿估计原理】
 *
 * 1. 目标检测
 *    - 在图像中找到目标物体区域
 *    - 可用方法: YOLO, ArUco, 颜色分割, 边缘检测等
 *
 * 2. ArUco标记检测流程:
 *    - cv::aruco::detectMarkers() 检测标记
 *    - cv::aruco::estimatePoseSingleMarkers() 估计标记位姿
 *    - 标记与物体固连 → 物体位姿 = 标记位姿 × 偏移
 *
 * 3. 手眼标定变换流程:
 *    - T_base_obj = T_base_gripper × T_gripper_cam × T_cam_obj
 *    - T_base_gripper: 正运动学
 *    - T_gripper_cam: 手眼标定结果
 *    - T_cam_obj: 视觉算法结果
 *
 */
#ifndef VISION_MODULE_HPP
#define VISION_MODULE_HPP

#include <string>
#include <vector>
#include <cmath>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/dnn.hpp>
#include "JAKAZuRobot.h"
#include "handeye_transform.hpp"

/*
 * @brief 6D位姿估计基类
 */
class PoseEstimator {
public:
    virtual ~PoseEstimator() = default;

    /*
     * @brief 估计物体在相机坐标系下的位姿
     * @param output_pose 输出: 物体在相机坐标系下的位姿 (mm, rad)
     * @return true 成功, false 失败
     */
    virtual bool estimate(CartesianPose& output_pose) = 0;

    virtual bool is_target_valid() const = 0;
    virtual std::string get_target_name() const = 0;
};

/*
 * @brief 基于ArUco标记的6D位姿估计
 *
 * 原理:
 * - ArUco是带ID的方形标记，可被快速检测
 * - 已知标记物理尺寸，用PnP求解相机到标记的位姿
 * - 标记与物体固定连接 → 物体位姿 = 标记位姿 × 偏移
 *
 * 使用:
 *   ArucoPoseEstimator estimator;
 *   estimator.set_camera_params(fx, fy, cx, cy, k1, k2, p1, p2);
 *   estimator.set_marker_length(50.0);  // 标记边长 mm
 *   estimator.set_marker_to_obj(x, y, z);  // 标记到物体的偏移
 *   estimator.open_camera(0);  // 打开相机
 *
 *   CartesianPose pose;
 *   if (estimator.estimate(pose)) {
 *       // pose 是目标在相机下的位姿
 *   }
 */
class ArucoPoseEstimator : public PoseEstimator {
public:
    struct Config {
        float marker_length_mm = 50.0f;  // ArUco标记边长
        int dictionary_id = cv::aruco::DICT_6X6_250;
        // 标记到物体的偏移 (mm, 相机坐标系下)
        double marker_to_obj_x = 0.0;
        double marker_to_obj_y = 0.0;
        double marker_to_obj_z = 0.0;
        // 相机内参
        double fx = 615.9, fy = 615.9, cx = 640.3, cy = 361.1;
        double k1 = -0.0226, k2 = 0.0160, p1 = 0.00038, p2 = 0.00060;

        Config() {}
    };

    explicit ArucoPoseEstimator(const Config& config = Config{})
        : config_(config), camera_opened_(false), marker_detected_(false) {}

    ~ArucoPoseEstimator() { release(); }

    /*
     * @brief 设置相机内参
     */
    void set_camera_params(double fx, double fy, double cx, double cy,
                          double k1 = 0, double k2 = 0, double p1 = 0, double p2 = 0) {
        config_.fx = fx; config_.fy = fy; config_.cx = cx; config_.cy = cy;
        config_.k1 = k1; config_.k2 = k2; config_.p1 = p1; config_.p2 = p2;
        load_camera_matrix();
    }

    /*
     * @brief 设置标记边长 (mm)
     */
    void set_marker_length(float length_mm) { config_.marker_length_mm = length_mm; }

    /*
     * @brief 设置标记到物体的偏移 (mm)
     */
    void set_marker_to_obj(double x, double y, double z) {
        config_.marker_to_obj_x = x;
        config_.marker_to_obj_y = y;
        config_.marker_to_obj_z = z;
    }

    /*
     * @brief 设置标记字典
     */
    void set_dictionary(int dict_id) { config_.dictionary_id = dict_id; }

    /*
     * @brief 打开相机
     * @param device_id 相机设备号 (默认0)
     * @return true 成功
     */
    bool open_camera(int device_id = 0) {
        release();
        cap_.open(device_id, cv::CAP_V4L2);  // 使用V4L2驱动
        if (!cap_.isOpened()) {
            // 尝试不带 V4L2
            cap_.open(device_id);
        }
        if (!cap_.isOpened()) {
            std::cerr << "[ArucoPoseEstimator] 无法打开相机 device=" << device_id << std::endl;
            return false;
        }
        // 设置分辨率 1280x720
        cap_.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
        cap_.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
        camera_opened_ = true;
        load_camera_matrix();
        load_dist_coeffs();
        dictionary_ = cv::aruco::getPredefinedDictionary(config_.dictionary_id);
        detector_params_ = cv::aruco::DetectorParameters::create();
        std::cout << "[ArucoPoseEstimator] 相机已打开: " << device_id
                  << " (" << cap_.get(cv::CAP_PROP_FRAME_WIDTH) << "x"
                  << cap_.get(cv::CAP_PROP_FRAME_HEIGHT) << ")" << std::endl;
        return true;
    }

    /*
     * @brief 打开相机 (指定设备路径)
     */
    bool open_camera(const std::string& device_path) {
        release();
        cap_.open(device_path, cv::CAP_V4L2);
        if (!cap_.isOpened()) {
            cap_.open(device_path);
        }
        if (!cap_.isOpened()) {
            std::cerr << "[ArucoPoseEstimator] 无法打开相机: " << device_path << std::endl;
            return false;
        }
        camera_opened_ = true;
        load_camera_matrix();
        load_dist_coeffs();
        dictionary_ = cv::aruco::getPredefinedDictionary(config_.dictionary_id);
        detector_params_ = cv::aruco::DetectorParameters::create();
        return true;
    }

    void release() {
        if (cap_.isOpened()) cap_.release();
        camera_opened_ = false;
    }

    /*
     * @brief 估计物体在相机坐标系下的位姿
     * @param output_pose 输出: 物体在相机坐标系下的位姿 (mm, rad)
     * @return true 成功检测并估计, false 失败
     */
    bool estimate(CartesianPose& output_pose) override {
        if (!camera_opened_) {
            std::cerr << "[ArucoPoseEstimator] 相机未打开!" << std::endl;
            return false;
        }

        cv::Mat frame;
        cap_ >> frame;  // 获取一帧
        if (frame.empty()) {
            std::cerr << "[ArucoPoseEstimator] 获取图像失败" << std::endl;
            marker_detected_ = false;
            return false;
        }

        // 检测ArUco标记
        std::vector<int> marker_ids;
        std::vector<std::vector<cv::Point2f>> marker_corners, rejected;
        cv::aruco::detectMarkers(frame, dictionary_, marker_corners, marker_ids, detector_params_, rejected);

        if (marker_ids.empty()) {
            marker_detected_ = false;
            return false;
        }

        // 估计标记位姿
        std::vector<cv::Vec3d> rvecs, tvecs;
        cv::aruco::estimatePoseSingleMarkers(marker_corners, config_.marker_length_mm,
                                            camera_matrix_, dist_coeffs_, rvecs, tvecs);

        // 使用第一个检测到的标记
        // rvec: 旋转向量, tvec: 平移向量 (mm)
        cv::Vec3d rvec = rvecs[0];
        cv::Vec3d tvec = tvecs[0];

        marker_detected_ = true;
        last_rvec_ = rvec;
        last_tvec_ = tvec;

        // 将 tvec (标记中心在相机下) 加上偏移得到物体在相机下的位置
        // 简单处理: 直接用标记位置 + 偏移作为物体位置
        output_pose.tran.x = tvec[0] + config_.marker_to_obj_x;
        output_pose.tran.y = tvec[1] + config_.marker_to_obj_y;
        output_pose.tran.z = tvec[2] + config_.marker_to_obj_z;

        // 旋转向量转欧拉角 (CV周为ZYX顺序)
        // opencv 的 Rodrigues 转换: rvec -> 旋转矩阵 -> RPY
        cv::Mat rot_mat;
        cv::Rodrigues(rvec, rot_mat);

        // 旋转矩阵转欧拉角 (XYZ顺序, 即 Rx*Ry*Rz)
        double sy = std::sqrt(rot_mat.at<double>(0,0) * rot_mat.at<double>(0,0)
                            + rot_mat.at<double>(1,0) * rot_mat.at<double>(1,0));
        bool singular = sy < 1e-6;
        double rx, ry, rz;
        if (!singular) {
            rz = std::atan2(rot_mat.at<double>(1,0), rot_mat.at<double>(0,0));
            ry = std::atan2(-rot_mat.at<double>(2,0), sy);
            rx = std::atan2(rot_mat.at<double>(2,1), rot_mat.at<double>(2,2));
        } else {
            rx = std::atan2(-rot_mat.at<double>(1,2), rot_mat.at<double>(1,1));
            ry = std::atan2(-rot_mat.at<double>(2,0), sy);
            rz = 0;
        }

        output_pose.rpy.rx = rx;
        output_pose.rpy.ry = ry;
        output_pose.rpy.rz = rz;

        std::cout << "[ArucoPoseEstimator] 检测到标记 ID=" << marker_ids[0]
                  << " 位置: (" << output_pose.tran.x << ", " << output_pose.tran.y
                  << ", " << output_pose.tran.z << ") mm" << std::endl;

        return true;
    }

    bool is_target_valid() const override { return marker_detected_; }
    std::string get_target_name() const override { return "ArucoMarker"; }

    // 手动设置一个检测结果 (用于测试或从外部输入)
    void set_detection_result(double x, double y, double z,
                              double rx = 0, double ry = 0, double rz = 0) {
        marker_detected_ = true;
        last_tvec_ = cv::Vec3d(x, y, z);
        last_rvec_ = cv::Vec3d(rx, ry, rz);
    }

    bool is_camera_open() const { return camera_opened_; }

private:
    void load_camera_matrix() {
        camera_matrix_ = (cv::Mat_<double>(3,3) <<
            config_.fx, 0, config_.cx,
            0, config_.fy, config_.cy,
            0, 0, 1);
    }

    void load_dist_coeffs() {
        dist_coeffs_ = (cv::Mat_<double>(1,4) <<
            config_.k1, config_.k2, config_.p1, config_.p2);
    }

    Config config_;
    cv::VideoCapture cap_;
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;
    bool camera_opened_;
    bool marker_detected_;
    cv::Vec3d last_rvec_;
    cv::Vec3d last_tvec_;
    cv::Ptr<cv::aruco::Dictionary> dictionary_;
    cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
};

/*
 * @brief 模拟视觉检测（用于测试）
 */
class SimulatedPoseEstimator : public PoseEstimator {
public:
    SimulatedPoseEstimator() : detected_(true) {
        pose_.tran.x = 0.0;
        pose_.tran.y = -50.0;
        pose_.tran.z = 300.0;
        pose_.rpy.rx = 0.0;
        pose_.rpy.ry = 0.0;
        pose_.rpy.rz = 0.0;
    }

    bool estimate(CartesianPose& output_pose) override {
        if (!detected_) return false;
        output_pose = pose_;
        std::cout << "[SimVision] 模拟检测: X=" << pose_.tran.x
                  << " Y=" << pose_.tran.y << " Z=" << pose_.tran.z << " mm\n";
        return true;
    }

    bool is_target_valid() const override { return detected_; }
    std::string get_target_name() const override { return "SimulatedTarget"; }

    void set_target_pose(double x, double y, double z,
                        double rx = 0, double ry = 0, double rz = 0) {
        detected_ = true;
        pose_.tran.x = x;
        pose_.tran.y = y;
        pose_.tran.z = z;
        pose_.rpy.rx = rx;
        pose_.rpy.ry = ry;
        pose_.rpy.rz = rz;
    }

    void set_detected(bool d) { detected_ = d; }

private:
    bool detected_;
    CartesianPose pose_;
};

// ============================================================================
// YOLO 检测相关
// ============================================================================

struct BoundingBox {
    int class_id;
    std::string class_name;
    float confidence;
    float x, y, w, h;  // 归一化坐标 [0,1]
    float cx, cy;       // 中心点 (归一化)
    cv::Point3f depth_3d; // 3D位置 (mm, 相机坐标系)

    BoundingBox() : class_id(-1), confidence(0), x(0), y(0), w(0), h(0), cx(0), cy(0) {}
};

/*
 * @brief YOLO 目标检测器
 *
 * 使用 OpenCV DNN 运行 YOLOv3-tiny (COCO 80类)
 *
 * 使用:
 *   YOLODetector detector;
 *   detector.load("/path/to/yolov3-tiny.cfg", "/path/to/yolov3-tiny.weights", "/path/to/coco.names");
 *   std::vector<BoundingBox> boxes = detector.detect(frame);
 */
class YOLODetector {
public:
    YOLODetector() : conf_threshold_(0.5), nms_threshold_(0.4), inp_width_(416), inp_height_(416) {}

    /*
     * @brief 加载 YOLO 模型
     * @param config_file .cfg 配置文件路径
     * @param weights_file .weights 权重文件路径
     * @param names_file .names 类名文件路径
     * @return true 成功
     */
    bool load(const std::string& config_file,
              const std::string& weights_file,
              const std::string& names_file) {
        // 加载网络
        net_ = cv::dnn::readNet(config_file, weights_file);
        if (net_.empty()) {
            std::cerr << "[YOLODetector] 无法加载模型: " << config_file << std::endl;
            return false;
        }
        net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);

        // 加载类名
        std::ifstream ifs(names_file);
        if (!ifs.is_open()) {
            std::cerr << "[YOLODetector] 无法打开类名文件: " << names_file << std::endl;
            return false;
        }
        std::string line;
        while (std::getline(ifs, line)) {
            class_names_.push_back(line);
        }

        std::cout << "[YOLODetector] 加载成功: " << class_names_.size() << " 类" << std::endl;
        return true;
    }

    /*
     * @brief 检测图像中的物体
     * @param frame 输入 BGR 图像
     * @return 检测到的边界框列表
     */
    std::vector<BoundingBox> detect(const cv::Mat& frame) {
        std::vector<BoundingBox> boxes;

        // 转 blob
        cv::Mat blob;
        cv::dnn::blobFromImage(frame, blob, 1/255.0,
                                cv::Size(inp_width_, inp_height_),
                                cv::Scalar(0,0,0), true, false);
        net_.setInput(blob);

        // 前向传播
        std::vector<cv::Mat> outs;
        net_.forward(outs, getOutputNames());

        // 解析输出
        std::vector<cv::Rect> boxes_cv;
        std::vector<float> confidences;
        std::vector<int> class_ids;

        float frame_h = frame.rows;
        float frame_w = frame.cols;

        for (const auto& out : outs) {
            float* data = (float*)out.data;
            for (int i = 0; i < out.rows; ++i, data += out.cols) {
                cv::Mat scores = out.row(i).colRange(5, out.cols);
                cv::Point class_id_point;
                double max_score;
                cv::minMaxLoc(scores, 0, &max_score, 0, &class_id_point);

                if (max_score > conf_threshold_) {
                    float cx = data[0] * frame_w;
                    float cy = data[1] * frame_h;
                    float w = data[2] * frame_w;
                    float h = data[3] * frame_h;
                    float x = cx - w/2;
                    float y = cy - h/2;

                    BoundingBox bb;
                    bb.class_id = class_id_point.x;
                    bb.class_name = class_names_[class_id_point.x];
                    bb.confidence = max_score;
                    bb.x = x/frame_w; bb.y = y/frame_h;
                    bb.w = w/frame_w;   bb.h = h/frame_h;
                    bb.cx = cx/frame_w; bb.cy = cy/frame_w;
                    bb.x = bb.x > 0 ? bb.x : 0;
                    bb.y = bb.y > 0 ? bb.y : 0;

                    boxes_cv.push_back(cv::Rect((int)x, (int)y, (int)w, (int)h));
                    confidences.push_back(max_score);
                    class_ids.push_back(class_id_point.x);
                }
            }
        }

        // NMS
        std::vector<int> indices;
        cv::dnn::NMSBoxes(boxes_cv, confidences, conf_threshold_, nms_threshold_, indices);

        for (int idx : indices) {
            BoundingBox bb;
            cv::Rect& r = boxes_cv[idx];
            bb.class_id = class_ids[idx];
            bb.class_name = class_names_[class_ids[idx]];
            bb.confidence = confidences[idx];
            bb.x = (float)r.x / frame_w;
            bb.y = (float)r.y / frame_h;
            bb.w = (float)r.width / frame_w;
            bb.h = (float)r.height / frame_h;
            bb.cx = bb.x + bb.w/2;
            bb.cy = bb.y + bb.h/2;
            boxes.push_back(bb);
        }

        return boxes;
    }

    void setConfidenceThreshold(float t) { conf_threshold_ = t; }
    void setNMSThreshold(float t) { nms_threshold_ = t; }
    const std::vector<std::string>& classNames() const { return class_names_; }
    bool isLoaded() const { return !net_.empty(); }

private:
    std::vector<std::string> getOutputNames() {
        static std::vector<std::string> names;
        if (names.empty()) {
            names = net_.getUnconnectedOutLayersNames();
        }
        return names;
    }

    cv::dnn::Net net_;
    std::vector<std::string> class_names_;
    float conf_threshold_;
    float nms_threshold_;
    int inp_width_;
    int inp_height_;
};

// ============================================================================
// 深度图处理
// ============================================================================

/*
 * @brief 深度估计器
 *
 * 从深度图计算 3D 位置
 * 使用针孔相机模型:
 *   X = (u - cx) * Z / fx
 *   Y = (v - cy) * Z / fy
 */
class DepthEstimator {
public:
    DepthEstimator() : fx_(615.9), fy_(615.9), cx_(640.3), cy_(361.1) {}

    /*
     * @brief 设置相机内参
     */
    void setCameraParams(double fx, double fy, double cx, double cy) {
        fx_ = fx; fy_ = fy; cx_ = cx; cy_ = cy;
    }

    /*
     * @brief 从深度图获取指定像素的 3D 坐标
     * @param depth 深度图 (CV_32F or CV_16UC1, mm 为单位)
     * @param u, v 像素坐标
     * @return cv::Point3f 3D坐标 (mm), 如果无效返回全零
     */
    cv::Point3f get3DPoint(const cv::Mat& depth, int u, int v) const {
        if (depth.empty() || v < 0 || v >= depth.rows || u < 0 || u >= depth.cols) {
            return cv::Point3f(0,0,0);
        }

        float z;
        if (depth.type() == CV_32F) {
            z = depth.at<float>(v, u);
        } else if (depth.type() == CV_16UC1) {
            z = depth.at<uint16_t>(v, u);  // mm
        } else {
            z = depth.at<float>(v, u);
        }

        if (z <= 0 || z > 10000) {  // 超过10米视为无效
            return cv::Point3f(0,0,0);
        }

        float x = (u - cx_) * z / fx_;
        float y = (v - cy_) * z / fy_;
        return cv::Point3f(x, y, z);
    }

    /*
     * @brief 从深度图获取包围盒区域的平均 3D 位置
     * @param depth 深度图
     * @param x,y,w,h 归一化包围盒 (0~1)
     * @return cv::Point3f 平均3D坐标 (mm)
     */
    cv::Point3f get3DPointFromBox(const cv::Mat& depth,
                                   float x, float y, float w, float h) const {
        if (depth.empty()) return cv::Point3f(0,0,0);

        int img_w = depth.cols;
        int img_h = depth.rows;
        int x1 = std::max(0, (int)(x * img_w));
        int y1 = std::max(0, (int)(y * img_h));
        int x2 = std::min(img_w-1, (int)((x+w) * img_w));
        int y2 = std::min(img_h-1, (int)((y+h) * img_h));

        if (x2 <= x1 || y2 <= y1) return cv::Point3f(0,0,0);

        cv::Mat roi = depth(cv::Rect(x1, y1, x2-x1, y2-y1));
        cv::Scalar mean_z = cv::mean(roi);

        float z = mean_z[0];
        if (z <= 0 || z > 10000) {
            // 尝试取中心点
            int cu = (x1+x2)/2, cv = (y1+y2)/2;
            return get3DPoint(depth, cu, cv);
        }

        float cx = (x1 + x2) * 0.5f;
        float cy_pixel = (y1 + y2) * 0.5f;
        float px = (cx - cx_) * z / fx_;
        float py = (cy_pixel - cy_) * z / fy_;

        return cv::Point3f(px, py, z);
    }

    double fx_, fy_, cx_, cy_;
};

// ============================================================================
// 抓取检测器：YOLO + 深度图
// ============================================================================

/*
 * @brief 抓取检测器
 *
 * 结合 YOLO 检测和深度图，计算目标的 3D 位置
 *
 * 使用:
 *   GraspDetector grasp;
 *   grasp.loadYOLO(cfg, weights, names);
 *   grasp.setDepthCamera(fx, fy, cx, cy);
 *   grasp.selectTarget("bottle");  // 指定目标类别
 *   grasp.detect(rgb_frame, depth_frame);
 *   cv::Point3f pos = grasp.getTarget3D();  // 相机坐标系下位置 (mm)
 */
class GraspDetector {
public:
    GraspDetector()
        : selected_class_id_(-1), depth_ptr_(nullptr), initialized_(false) {}

    /*
     * @brief 加载 YOLO 模型
     */
    bool loadYOLO(const std::string& cfg, const std::string& weights,
                  const std::string& names) {
        bool ok = yolo_.load(cfg, weights, names);
        if (ok) initialized_ = true;
        return ok;
    }

    /*
     * @brief 设置深度相机内参
     */
    void setDepthCamera(double fx, double fy, double cx, double cy) {
        depth_.setCameraParams(fx, fy, cx, cy);
    }

    /*
     * @brief 设置深度相机内参 (从标定JSON文件，手动解析)
     * @param fx,fy,cx,cy 相机内参
     */
    void loadDepthParams(double fx, double fy, double cx, double cy) {
        depth_.setCameraParams(fx, fy, cx, cy);
    }

    /*
     * @brief 设置要追踪的目标类别名
     * @param class_name COCO类名，如 "bottle", "cup", "apple"
     */
    void selectTarget(const std::string& class_name) {
        const auto& names = yolo_.classNames();
        for (int i = 0; i < (int)names.size(); ++i) {
            if (names[i] == class_name) {
                selected_class_id_ = i;
                selected_class_name_ = class_name;
                std::cout << "[GraspDetector] 选择目标: " << class_name << " (id=" << i << ")" << std::endl;
                return;
            }
        }
        std::cerr << "[GraspDetector] 未找到类别: " << class_name << std::endl;
    }

    void selectTarget(int class_id) {
        selected_class_id_ = class_id;
        selected_class_name_ = yolo_.classNames()[class_id];
    }

    /*
     * @brief 执行检测
     * @param rgb RGB图像
     * @param depth 深度图像 (CV_32F 或 CV_16UC1, mm)
     * @return 检测到的目标数量
     */
    int detect(const cv::Mat& rgb, const cv::Mat& depth) {
        depth_ptr_ = &depth;
        detections_ = yolo_.detect(rgb);
        target_3d_ = cv::Point3f(0,0,0);

        // 过滤指定类别
        if (selected_class_id_ >= 0) {
            std::vector<BoundingBox> filtered;
            for (const auto& bb : detections_) {
                if (bb.class_id == selected_class_id_) {
                    filtered.push_back(bb);
                }
            }
            detections_.swap(filtered);
        }

        // 计算3D位置
        for (auto& bb : detections_) {
            cv::Point3f p3d = depth_.get3DPointFromBox(depth, bb.x, bb.y, bb.w, bb.h);
            bb.depth_3d = p3d;
            std::cout << "[GraspDetector] 检测到 " << bb.class_name
                      << " 置信=" << bb.confidence
                      << " 3D=(" << p3d.x << "," << p3d.y << "," << p3d.z << ") mm" << std::endl;
        }

        // 取最近的检测结果
        if (!detections_.empty()) {
            float min_z = 1e9;
            for (const auto& bb : detections_) {
                if (bb.depth_3d.z > 0 && bb.depth_3d.z < min_z) {
                    min_z = bb.depth_3d.z;
                    target_3d_ = bb.depth_3d;
                    best_detection_ = bb;
                }
            }
        }

        return detections_.size();
    }

    /*
     * @brief 获取目标 3D 位置 (相机坐标系, mm)
     */
    cv::Point3f getTarget3D() const { return target_3d_; }

    /*
     * @brief 获取最佳检测结果
     */
    const BoundingBox& getBestDetection() const { return best_detection_; }

    /*
     * @brief 获取所有检测结果
     */
    const std::vector<BoundingBox>& getDetections() const { return detections_; }

    bool isInitialized() const { return initialized_; }
    bool hasTarget() const { return target_3d_.z > 0; }

    // 扩大包围盒区域（用于抓取，取物体中心偏下方的点）
    void useLowerCenter(float ratio = 0.3f) {
        for (auto& bb : detections_) {
            float old_cy = bb.cy;
            bb.cy = std::min(1.0f, old_cy + bb.h * ratio);
        }
    }

private:
    YOLODetector yolo_;
    DepthEstimator depth_;
    std::vector<BoundingBox> detections_;
    BoundingBox best_detection_;
    cv::Point3f target_3d_;
    int selected_class_id_;
    std::string selected_class_name_;
    const cv::Mat* depth_ptr_;
    bool initialized_;
};

/*
 * @brief 网格水果筐检测器
 *
 * 原理：利用深度图边缘检测找矩形轮廓
 * - 网格筐边缘在深度图上有明显突变
 * - 找到方形轮廓的4个角点
 * - 计算筐中心位置和旋转角(yaw)
 *
 * 输出：X, Y, Z (mm) + Rz (rad)
 */
class GridCrateDetector {
public:
    struct CrateResult {
        cv::Point2f center;      // 图像2D中心
        cv::Point3f pos_3d;      // 相机坐标系3D位置 (mm)
        float rz;                // 绕Z轴旋转角 (rad)
        float width;             // 筐宽度 (mm)
        float height;            // 筐高度 (mm)
        bool detected;
    };

    GridCrateDetector() {
        // 默认筐尺寸 (mm)
        crate_width_ = 400.0f;
        crate_height_ = 300.0f;

        // 深度阈值 (mm) - 筐和背景深度差
        depth_threshold_ = 50.0f;

        // 相机内参 (默认, 会被实际使用时的深度图覆盖)
        fx_ = 456.0f; fy_ = 456.0f;
        cx_ = 320.0f; cy_ = 240.0f;
    }

    void setCrateSize(float width, float height) {
        crate_width_ = width;
        crate_height_ = height;
    }

    void setDepthThreshold(float thresh) { depth_threshold_ = thresh; }

    void setCameraIntrinsics(float fx, float fy, float cx, float cy) {
        fx_ = fx; fy_ = fy; cx_ = cx; cy_ = cy;
    }

    /*
     * @brief 检测网格筐
     * @param rgb RGB图像
     * @param depth 深度图 (CV_32F, mm)
     * @return 检测结果
     */
    CrateResult detect(const cv::Mat& rgb, const cv::Mat& depth) {
        CrateResult result = {};

        if (depth.empty()) {
            std::cerr << "[GridCrate] 深度图为空!\n";
            return result;
        }

        // 1. 深度图边缘检测
        cv::Mat depth_normalized;
        depth.convertTo(depth_normalized, CV_8UC1, 0.25);  // mm → 0-255

        cv::Mat edges;
        cv::Canny(depth_normalized, edges, 50, 150);

        // 2. 形态学处理 - 连接断开的边缘
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, {5, 5});
        cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel);

        // 3. 找轮廓
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(edges, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        // 4. 筛选最可能的矩形轮廓
        float best_score = 0;
        std::vector<cv::Point2f> best_corners;

        for (const auto& contour : contours) {
            if (contour.size() < 4) continue;

            // 近似多边形
            std::vector<cv::Point2f> approx;
            cv::approxPolyDP(contour, approx, arcLength(contour, true) * 0.02, true);

            // 只考虑4边形
            if (approx.size() != 4) continue;

            // 计算轮廓面积和长宽比
            float area = cv::contourArea(approx);
            if (area < 1000) continue;  // 面积太小跳过

            // 计算最小包围矩形
            cv::RotatedRect rect = cv::minAreaRect(approx);
            float w = rect.size.width;
            float h = rect.size.height;
            float aspect = std::max(w, h) / std::min(w, h);

            // 网格筐应该是接近方形的 (长宽比约1.0-1.5)
            if (aspect > 2.0) continue;

            // 计算评分：面积 + 接近正方形程度
            float score = area / (1.0f + std::abs(aspect - 1.0f));

            if (score > best_score) {
                best_score = score;
                best_corners = approx;
            }
        }

        if (best_corners.empty()) {
            std::cout << "[GridCrate] 未检测到网格筐轮廓\n";
            return result;
        }

        // 5. 按顺序排列4个角点 (左上、右上、右下、左下)
        orderCorners(best_corners);

        // 6. 获取角点处的深度值
        cv::Point3f p0 = get3DFrom2D(best_corners[0], depth);
        cv::Point3f p1 = get3DFrom2D(best_corners[1], depth);
        cv::Point3f p3 = get3DFrom2D(best_corners[3], depth);  // 左上

        // 7. 计算筐中心3D位置
        cv::Point2f img_center(0, 0);
        for (const auto& c : best_corners) img_center += c;
        img_center /= 4.0f;

        result.center = img_center;
        result.pos_3d = get3DFrom2D(img_center, depth);

        // 8. 计算旋转角 (使用上边向量)
        cv::Point2f top_edge_2d(p1.x - p0.x, p1.y - p0.y);
        result.rz = std::atan2(top_edge_2d.y, top_edge_2d.x);

        // 9. 计算实际尺寸
        float pixel_width = cv::norm(p1 - p0);
        float pixel_height = cv::norm(p3 - p0);
        result.width = pixel_width * result.pos_3d.z / fx_;
        result.height = pixel_height * result.pos_3d.z / fy_;

        result.detected = true;

        // 打印结果
        std::cout << "[GridCrate] 检测到网格筐:\n";
        std::cout << "  中心: (" << result.pos_3d.x << ", " << result.pos_3d.y
                  << ", " << result.pos_3d.z << ") mm\n";
        std::cout << "  旋转: " << (result.rz * 180.0 / M_PI) << " deg\n";
        std::cout << "  尺寸: " << result.width << " x " << result.height << " mm\n";

        // 在图像上画结果
        drawResult(rgb, best_corners, result);

        return result;
    }

private:
    void orderCorners(std::vector<cv::Point2f>& corners) {
        // 按X坐标分组（左边和右边）
        std::vector<cv::Point2f> left, right;
        for (const auto& c : corners) {
            if (c.x < 320) left.push_back(c);
            else right.push_back(c);
        }

        // 按Y坐标排序
        auto by_y = [](const cv::Point2f& a, const cv::Point2f& b) {
            return a.y < b.y;
        };
        std::sort(left.begin(), left.end(), by_y);
        std::sort(right.begin(), right.end(), by_y);

        // 重新排列: 左上、右上、右下、左下
        corners[0] = left[0];   // 左上
        corners[1] = right[0];  // 右上
        corners[2] = right[1]; // 右下
        corners[3] = left[1];   // 左下
    }

    cv::Point3f get3DFrom2D(const cv::Point2f& pt2d, const cv::Mat& depth) {
        // 确保点在图像范围内
        int x = cvRound(pt2d.x);
        int y = cvRound(pt2d.y);
        x = std::max(0, std::min(x, depth.cols - 1));
        y = std::max(0, std::min(y, depth.rows - 1));

        float z = depth.at<float>(y, x);
        if (z <= 0 || z > 5000) z = 400.0f;  // 默认值

        float x3d = (pt2d.x - cx_) * z / fx_;
        float y3d = (pt2d.y - cy_) * z / fy_;

        return cv::Point3f(x3d, y3d, z);
    }

    void drawResult(const cv::Mat& rgb,
                    const std::vector<cv::Point2f>& corners,
                    const CrateResult& result) {
        cv::Mat display = rgb.clone();

        // 画轮廓
        std::vector<std::vector<cv::Point>> cont(1);
        for (const auto& c : corners) cont[0].push_back(c);
        cv::drawContours(display, cont, 0, cv::Scalar(0, 255, 0), 2);

        // 画角点编号
        std::vector<std::string> labels = {"左上", "右上", "右下", "左下"};
        for (int i = 0; i < 4; i++) {
            cv::circle(display, corners[i], 5, cv::Scalar(0, 0, 255), -1);
            cv::putText(display, labels[i], corners[i] + cv::Point2f(5, -5),
                       cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);
        }

        // 画中心
        cv::circle(display, result.center, 8, cv::Scalar(255, 0, 0), -1);

        // 显示信息
        std::string info = cv::format("X=%.0f Y=%.0f Z=%.0f Rz=%.1fdeg",
            result.pos_3d.x, result.pos_3d.y, result.pos_3d.z,
            result.rz * 180.0 / M_PI);
        cv::putText(display, info, cv::Point(10, 30),
                   cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);

        cv::imshow("GridCrate Detection", display);
    }

    float crate_width_;
    float crate_height_;
    float depth_threshold_;
    float fx_, fy_, cx_, cy_;
};

#endif  // VISION_MODULE_HPP
