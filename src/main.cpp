#include <chrono>
#include <memory>
#include <iostream>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>

// CUDA
#include <thrust/host_vector.h>
#include <thrust/device_vector.h>
#include "filter.h"

class PclFilter : public rclcpp::Node
{
public:
    PclFilter() : Node("pointcloud_filter")
    {
        pcl_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/sensing/lidar/top/rectified/pointcloud", rclcpp::SensorDataQoS(), std::bind(&PclFilter::onPointcloud, this, std::placeholders::_1));
        pcl_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/sensing/filtered_pointcloud", 10);
    }

private:
    void onPointcloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        pcl::PointCloud<pcl::PointXYZI> cloud;
        pcl::fromROSMsg(*msg, cloud);

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ptr(new pcl::PointCloud<pcl::PointXYZI>(cloud));

        // Convert PCL cloud to a flat vector for GPU processing
        thrust::host_vector<float> input_cloud(cloud.size() * 3);
        for (size_t i = 0; i < cloud.size(); ++i)
        {
            input_cloud[3 * i] = cloud.points[i].x;
            input_cloud[3 * i + 1] = cloud.points[i].y;
            input_cloud[3 * i + 2] = cloud.points[i].z;
        }

        // Filtered cloud using CUDA
        thrust::host_vector<float> filtered_cloud;
        cc::filterPointCloudCUDA(input_cloud, filtered_cloud, 0.5, 1.0);

        // Create a new PCL cloud with the filtered data
        pcl::PointCloud<pcl::PointXYZ>::Ptr filt_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        for (size_t i = 0; i < filtered_cloud.size() / 3; ++i)
        {
            pcl::PointXYZ point(filtered_cloud[3 * i], filtered_cloud[3 * i + 1], filtered_cloud[3 * i + 2]);
            filt_cloud->emplace_back(point);
        }
        /* ========================================
         * CROPBOX
         * ========================================*/
        // pcl::PointCloud<pcl::PointXYZI> xyz_filtered_cloud;
        //  pcl::CropBox<pcl::PointXYZI> crop;
        //  crop.setInputCloud(cloud_ptr);
        //  Eigen::Vector4f min_point = Eigen::Vector4f(-50., -50., -50., 0);
        //  Eigen::Vector4f max_point = Eigen::Vector4f(50., 50., 1., 0);
        //  crop.setMin(min_point);
        //  crop.setMax(max_point);
        //  crop.filter(xyz_filtered_cloud);
        //  RCLCPP_WARN_STREAM_THROTTLE(this->get_logger(),
        //                              *this->get_clock(),
        //                              3000, "Input cloud points: " << cloud_ptr->size());

        // auto it = cloud_ptr->begin();
        // while (it != cloud_ptr->end())
        // {
        //     if (it->z > 1.)
        //     {
        //         it = cloud_ptr->erase(it);
        //     }
        //     else
        //     {
        //         it++;
        //     }
        // }
        // for (auto it = cloud_ptr->begin(); it != cloud_ptr->end(); it++)
        // {
        //     if (it->z < 1)
        //     {
        //         xyz_filtered_cloud.emplace_back(it->x, it->y, it->z);
        //     }
        // }
        sensor_msgs::msg::PointCloud2 output;
        RCLCPP_WARN_STREAM_THROTTLE(get_logger(), *get_clock(),
                                    3000, "Output cloud points: " << filt_cloud->size());

        pcl::toROSMsg(*filt_cloud, output);

        output.header.frame_id = msg->header.frame_id;
        output.header.stamp = msg->header.stamp;

        pcl_pub_->publish(output);
        return;
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcl_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcl_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PclFilter>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}