/**
 * @file human_detection_node.cpp
 * @brief Human detection node: subscribes to image, runs person detection,
 *        publishes boxes and optional Detection2DArray, debug image.
 *
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "human_detection/detection_utils.h"
#include "human_detection/image_utils.h"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "vision_service.h"
#ifdef HAVE_VISION_MSGS
#include "vision_msgs/msg/detection2_d_array.hpp"
#endif

class HumanDetectionNode : public rclcpp::Node {
    public:
    HumanDetectionNode() : Node("human_detection_node") {
        std::string config_path = declare_parameter<std::string>("config_path", "");
        const bool lazy_load = declare_parameter<bool>("lazy_load", true);
        score_threshold_ = declare_parameter<double>("score_threshold", 0.25);
        if (!std::isfinite(score_threshold_) || score_threshold_ < 0.0 ||
            score_threshold_ > 1.0) {
            throw std::runtime_error("score_threshold out of range, must be in [0, 1]");
        }
        image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
        debug_image_topic_ =
            declare_parameter<std::string>("debug_image_topic", "/human_detection/debug_image");
        boxes_topic_ = declare_parameter<std::string>("boxes_topic", "/human_detection/boxes");
        person_label_id_ = declare_parameter<int>("person_label_id", 0);
        person_label_name_ = declare_parameter<std::string>("person_label_name", "person");
        use_camera_ = declare_parameter<bool>("use_camera", true);
        camera_id_ = declare_parameter<int>("camera_id", 0);
        camera_fps_ = declare_parameter<double>("camera_fps", 30.0);
#ifdef HAVE_VISION_MSGS
        humans_topic_ = declare_parameter<std::string>("humans_topic", "/perception/humans");
#endif

        if (config_path.empty()) {
            config_path = GetDefaultConfigPath();
        }
        if (config_path.empty()) {
            throw std::runtime_error(
                "config_path is empty. Set config_path to vision model yaml "
                "(e.g. share/human_detection/config/yolov8.yaml)");
        }

        service_ = VisionService::Create(config_path, "", lazy_load);
        if (!service_) {
            throw std::runtime_error("VisionService::Create failed: " +
                                        VisionService::LastCreateError());
        }

        boxes_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(boxes_topic_, 10);
#ifdef HAVE_VISION_MSGS
        humans_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>(humans_topic_, 10);
#endif
        debug_pub_ = create_publisher<sensor_msgs::msg::Image>(debug_image_topic_,
                                                                rclcpp::SensorDataQoS());

        if (use_camera_) {
            image_pub_ = create_publisher<sensor_msgs::msg::Image>(image_topic_,
                                                                    rclcpp::SensorDataQoS());
            cap_.open(camera_id_);
            if (!cap_.isOpened()) {
                throw std::runtime_error("human_detection: cannot open camera id=" +
                                            std::to_string(camera_id_));
            }
            const int period_ms =
                (camera_fps_ > 1.0) ? static_cast<int>(1000.0 / camera_fps_) : 33;
            camera_timer_ = create_wall_timer(
                std::chrono::milliseconds(period_ms),
                std::bind(&HumanDetectionNode::OnCameraTimer, this));
            RCLCPP_INFO(get_logger(),
                        "human_detection_node: use_camera=true, publishing to %s, camera_id=%d",
                        image_topic_.c_str(), camera_id_);
        } else {
            image_sub_ = create_subscription<sensor_msgs::msg::Image>(
                image_topic_, rclcpp::SensorDataQoS(),
                std::bind(&HumanDetectionNode::OnImage, this, std::placeholders::_1));
            RCLCPP_INFO(get_logger(),
                        "human_detection_node: use_camera=false, subscribing to %s",
                        image_topic_.c_str());
        }

        RCLCPP_INFO(get_logger(), "human_detection_node started (person_label=%d), config=%s",
                    person_label_id_, config_path.c_str());
    }

    private:
    static std::string GetDefaultConfigPath() {
        try {
            return ament_index_cpp::get_package_share_directory("human_detection") +
                    "/config/yolov8.yaml";
        } catch (...) {
            return "";
        }
    }

    void OnCameraTimer() {
        std_msgs::msg::Header header;
        header.stamp = now();
        header.frame_id = "camera";
        sensor_msgs::msg::Image img_msg;
        if (!human_detection::CaptureCameraFrame(cap_, img_msg, header)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "camera read empty frame");
            return;
        }
        image_pub_->publish(img_msg);
        cv::Mat bgr = human_detection::ImageMsgToBgr(img_msg);
        if (bgr.empty()) return;
        ProcessFrame(img_msg.header, bgr);
    }

    void OnImage(const sensor_msgs::msg::Image::SharedPtr msg) {
        cv::Mat bgr = human_detection::ImageMsgToBgr(*msg);
        if (bgr.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                                    "invalid or unsupported image (encoding=%s)",
                                    msg->encoding.c_str());
            return;
        }
        ProcessFrame(msg->header, bgr);
    }

    void ProcessFrame(const std_msgs::msg::Header& header, const cv::Mat& bgr) {
        VisionServiceResponse response;
        if (service_->Infer(bgr, &response) != VISION_SERVICE_OK || !response.ok) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "infer failed: %s",
                                    service_->LastError().c_str());
            return;
        }

        std::vector<human_detection::DetectionBox> persons;
        persons.reserve(response.results.size());
        for (const auto& r : response.results) {
            const auto* det = std::get_if<vision::Detection>(&r);
            if (det == nullptr) continue;
            if (det->label == person_label_id_ &&
                det->score >= static_cast<float>(score_threshold_)) {
                human_detection::DetectionBox b;
                b.x1 = det->bbox.x1;
                b.y1 = det->bbox.y1;
                b.x2 = det->bbox.x2;
                b.y2 = det->bbox.y2;
                b.score = det->score;
                b.label = det->label;
                b.track_id = -1;
                b.class_name = person_label_name_;
                persons.push_back(b);
            }
        }

        boxes_pub_->publish(human_detection::EncodeBoxes(persons, "num_humans"));
#ifdef HAVE_VISION_MSGS
        humans_pub_->publish(human_detection::EncodeDetection2DArray(persons, header));
#endif
        PublishDebugImage(header, bgr, response);
    }

    void PublishDebugImage(const std_msgs::msg::Header& header, const cv::Mat& bgr,
                            const VisionServiceResponse& response) {
        cv::Mat out_image;
        if (service_->Draw(bgr, response, &out_image) != VISION_SERVICE_OK) return;
        if (out_image.empty() || out_image.rows != bgr.rows || out_image.cols != bgr.cols)
            return;
        debug_pub_->publish(human_detection::BgrToImageMsg(out_image, header, "bgr8"));
    }

    std::unique_ptr<VisionService> service_;
    double score_threshold_{0.25};
    int person_label_id_{0};
    std::string person_label_name_;
    std::string image_topic_, debug_image_topic_, boxes_topic_;
    bool use_camera_{true};
    int camera_id_{0};
    double camera_fps_{30.0};
    cv::VideoCapture cap_;
    rclcpp::TimerBase::SharedPtr camera_timer_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
#ifdef HAVE_VISION_MSGS
    std::string humans_topic_;
    rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr humans_pub_;
#endif
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr boxes_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<HumanDetectionNode>());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("human_detection_node"), "Exception: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
