#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>

#include <image_transport/image_transport.h>
#include <librealsense2/rs.hpp>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>

int main(int argc, char **argv) {
    ros::init(argc, argv, "limo_realsense_camera");
    ros::NodeHandle node;
    image_transport::ImageTransport images(node);
    auto rgb_pub = images.advertise("/camera/rgb/image_raw", 1);
    auto depth_pub = images.advertise("/camera/depth/image_raw", 1);
    auto info_pub = node.advertise<sensor_msgs::CameraInfo>("/camera/rgb/camera_info", 1, true);

    try {
        rs2::pipeline camera;
        rs2::config config;
        config.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_RGB8, 15);
        config.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 15);
        const auto profile = camera.start(config);
        const auto color_profile =
            profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
        const auto depth_profile =
            profile.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
        const auto color_model = color_profile.get_intrinsics();
        const auto depth_model = depth_profile.get_intrinsics();
        const auto transform = depth_profile.get_extrinsics_to(color_profile);
        sensor_msgs::CameraInfo info;
        info.header.frame_id = "realsense_color_optical_frame";
        info.width = color_model.width;
        info.height = color_model.height;
        info.distortion_model = "plumb_bob";
        if (color_model.model == RS2_DISTORTION_MODIFIED_BROWN_CONRADY) {
            info.distortion_model = "realsense_modified_brown_conrady";
        } else if (color_model.model == RS2_DISTORTION_INVERSE_BROWN_CONRADY) {
            info.distortion_model = "realsense_inverse_brown_conrady";
        } else if (color_model.model != RS2_DISTORTION_NONE &&
                   color_model.model != RS2_DISTORTION_BROWN_CONRADY) {
            info.distortion_model = "realsense_unsupported";
        }
        info.D.assign(color_model.coeffs, color_model.coeffs + 5);
        info.K[0] = info.P[0] = color_model.fx;
        info.K[2] = info.P[2] = color_model.ppx;
        info.K[4] = info.P[5] = color_model.fy;
        info.K[5] = info.P[6] = color_model.ppy;
        info.K[8] = info.P[10] = 1.;
        info.R[0] = info.R[4] = info.R[8] = 1.;
        info.header.stamp = ros::Time::now();
        info_pub.publish(info);
        ROS_INFO_STREAM("RealSense " << profile.get_device().get_info(RS2_CAMERA_INFO_NAME)
                        << " color fx/fy: " << color_model.fx << ", " << color_model.fy
                        << "; depth fx/fy: " << depth_model.fx << ", " << depth_model.fy
                        << "; depth-to-color translation (m): " << transform.translation[0]
                        << ", " << transform.translation[1] << ", " << transform.translation[2]);
        rs2::align register_to_color(RS2_STREAM_COLOR);

        while (ros::ok()) {
            const auto pair = camera.wait_for_frames(3500);
            const auto stamp = ros::Time::now();
            const auto aligned = register_to_color.process(pair);
            const auto color = aligned.get_color_frame();
            const auto depth = aligned.get_depth_frame();
            if (!color || !depth || color.get_width() != depth.get_width() ||
                color.get_height() != depth.get_height()) {
                continue;
            }

            sensor_msgs::Image rgb, distance;
            rgb.header.stamp = stamp;
            rgb.header.frame_id = "realsense_color_optical_frame";
            distance.header = rgb.header;
            rgb.width = distance.width = color.get_width();
            rgb.height = distance.height = color.get_height();
            rgb.encoding = sensor_msgs::image_encodings::RGB8;
            distance.encoding = sensor_msgs::image_encodings::TYPE_16UC1;
            rgb.step = rgb.width * 3;
            distance.step = distance.width * 2;
            rgb.data.resize(rgb.step * rgb.height);
            distance.data.resize(distance.step * distance.height);

            const auto *rgb_bytes = static_cast<const uint8_t *>(color.get_data());
            const auto *depth_bytes = static_cast<const uint8_t *>(depth.get_data());
            const auto mm_per_unit = depth.get_units() * 1000.0f;
            for (unsigned int row = 0; row < rgb.height; ++row) {
                std::memcpy(rgb.data.data() + row * rgb.step,
                            rgb_bytes + row * color.get_stride_in_bytes(), rgb.step);
                const auto *src = reinterpret_cast<const uint16_t *>(
                    depth_bytes + row * depth.get_stride_in_bytes());
                auto *dst = distance.data.data() + row * distance.step;
                for (unsigned int col = 0; col < distance.width; ++col) {
                    const auto mm = static_cast<uint16_t>(std::min(
                        65535L, std::lround(src[col] * mm_per_unit)));
                    dst[2 * col] = mm & 0xff;
                    dst[2 * col + 1] = mm >> 8;
                }
            }
            rgb_pub.publish(rgb);
            depth_pub.publish(distance);
            ros::spinOnce();
        }
    } catch (const std::exception &error) {
        if (ros::ok()) {
            ROS_ERROR_STREAM("RealSense capture failed: " << error.what());
            return 1;
        }
    }
    return 0;
}
