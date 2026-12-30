#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/console/time.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl_conversions/pcl_conversions.h>

using PointT               = pcl::PointXYZ;
using PointCloudT          = pcl::PointCloud<PointT>;

static int counter         = 0;
static bool next_iteration = false;
static PointCloudT::Ptr cloud_in (new PointCloudT);
static PointCloudT::Ptr cloud_tr (new PointCloudT);
static PointCloudT::Ptr cloud_icp (new PointCloudT);

void print4x4Matrix (const Eigen::Matrix4d& matrix)
{
    printf ("Rotation matrix :\n");
    printf ("    | %6.3f %6.3f %6.3f |\n", matrix (0, 0), matrix (0, 1), matrix (0, 2));
    printf ("R = | %6.3f %6.3f %6.3f |\n", matrix (1, 0), matrix (1, 1), matrix (1, 2));
    printf ("    | %6.3f %6.3f %6.3f |\n", matrix (2, 0), matrix (2, 1), matrix (2, 2));
    printf ("Translation vector :\n");
    printf ("t = < %6.3f, %6.3f, %6.3f >\n\n", matrix (0, 3), matrix (1, 3), matrix (2, 3));
}

void keyboardEventOccurred (const pcl::visualization::KeyboardEvent& event, void*)
{
    if (event.getKeySym() == "space" && event.keyDown())
    {
        next_iteration = true;
    }
}

void sweepMsgCallback (const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    PointCloudT cloud;
    pcl::fromROSMsg (*msg, cloud); // Convert ROS cloud to PCL.

    // RCLCPP_INFO (rclcpp::get_logger ("laser_motor_calibration"), "sweep_msg points=%zu", cloud.size());

    if (cloud.empty())
    {
        RCLCPP_WARN (rclcpp::get_logger ("laser_motor_calibration"), "Empty sweep message, skipping");
        return;
    }

    counter++; // Count nonempty sweeps.
    if (counter == 1)
    {
        *cloud_in = cloud; // Save the first sweep.
        RCLCPP_INFO (
            rclcpp::get_logger ("laser_motor_calibration"), "Captured cloud_in with %zu points", cloud_in->size());
    }
    else if (counter == 2)
    {
        *cloud_tr = cloud; // Save the second sweep.
        RCLCPP_INFO (
            rclcpp::get_logger ("laser_motor_calibration"), "Captured cloud_tr with %zu points", cloud_tr->size());
    }
}

constexpr double r2d (double angle)
{
    return angle / M_PI * 180.0; // Convert radians to degrees.
}

int main (int argc, char* argv[])
{
    rclcpp::init (argc, argv);
    auto node = rclcpp::Node::make_shared ("sweep_subscriber");
    RCLCPP_INFO (node->get_logger(), "Starting node ...");

    const auto input_topic = node->declare_parameter<std::string> (
        "input_topic", "/lidar/sweep_unaltered");
    auto sweep_sub = node->create_subscription<sensor_msgs::msg::PointCloud2> (
        input_topic, rclcpp::SensorDataQoS(), sweepMsgCallback);

    const auto limit = node->declare_parameter<std::int64_t> ("icp_max_iterations", 30);
    if (limit < 1 || limit > std::numeric_limits<int>::max())
    {
        RCLCPP_ERROR (node->get_logger(), "icp_max_iterations must be between 1 and %d",
            std::numeric_limits<int>::max());
        rclcpp::shutdown();
        return -1;
    }
    const int iterations = static_cast<int> (limit);
    const double speed = node->declare_parameter<double> ("motor_speed", 1.0);
    if (!std::isfinite(speed) || speed <= 0.0)
    {
        RCLCPP_ERROR (node->get_logger(), "motor_speed must be finite and positive (rad/s)");
        rclcpp::shutdown();
        return -1;
    }

    int num_clouds = 2; // Capture two sweeps.
    rclcpp::Rate rate (200);

    while (rclcpp::ok() && counter < num_clouds)
    {
        rclcpp::spin_some (node);
        rate.sleep();
    }

    pcl::console::TicToc time;
    time.tic();

    *cloud_icp = *cloud_tr; // Copy the second sweep for alignment.

    if (cloud_in->empty() || cloud_tr->empty())
    {
        RCLCPP_ERROR (
            node->get_logger(), "Cannot run ICP: cloud_in=%zu cloud_tr=%zu", cloud_in->size(), cloud_tr->size());
        rclcpp::shutdown();
        return -1;
    }

    pcl::IterativeClosestPoint<PointT, PointT> icp;
    icp.setMaximumIterations (iterations);
    icp.setInputSource (cloud_icp); // Set the cloud to align.
    icp.setInputTarget (cloud_in); // Set the reference cloud.
    icp.align (*cloud_icp); // Align the two sweeps.
    icp.setMaximumIterations (1); // Limit later alignment calls to one iteration.

    std::cout << "ICP iteration limit: " << iterations << " | Elapsed time: " << time.toc() << " ms\n";

    Eigen::Matrix4d transformation_matrix = Eigen::Matrix4d::Identity();

    if (icp.hasConverged()) // Check ICP convergence.
    {
        std::cout << "\nICP has converged, score is " << icp.getFitnessScore() << std::endl;
        transformation_matrix = icp.getFinalTransformation().cast<double>();
        print4x4Matrix (transformation_matrix);

        Eigen::Matrix3d rotation_matrix = transformation_matrix.block<3, 3> (0, 0);
        Eigen::Quaterniond quaternion (rotation_matrix);
        quaternion.normalize(); // Normalize the rotation quaternion.
        Eigen::Vector3d ea = quaternion.toRotationMatrix().eulerAngles (0, 1, 2); // Get X-Y-Z Euler angles.

        if (ea(0) > 1.0)
        {
            ea -=  Eigen::Vector3d{M_PI, M_PI, M_PI}; // Apply the existing angle adjustment.
        }
        std::cout << "Quaternion: " << quaternion.coeffs().transpose() << std::endl;
        std::cout << "Euler angles (roll, pitch, yaw): " << ea.transpose() << std::endl;

        double t_offset = (ea (0)) / speed / 2.0; // Estimate delay for opposite sweeps in seconds.

        RCLCPP_INFO (
            node->get_logger(),
            "CALIB_RESULT fitness=%.4f roll=%.4f° pitch=%.4f° yaw=%.4f° t_offset=%.4f ms",
            icp.getFitnessScore(),
            r2d(ea (0)),
            r2d(ea (1)),
            r2d(ea (2)),
            t_offset * 1000.0);
    }
    else
    {
        PCL_ERROR ("\nICP has not converged.\n");
        rclcpp::shutdown();
        return -1;
    }

    pcl::visualization::PCLVisualizer viewer ("ICP demo");
    int v1 (0), v2 (1);
    viewer.createViewPort (0.0, 0.0, 0.5, 1.0, v1);
    viewer.createViewPort (0.5, 0.0, 1.0, 1.0, v2);

    float bckgr_gray_level = 1.0f;
    float txt_gray_lvl     = 1.0f - bckgr_gray_level;

    pcl::visualization::PointCloudColorHandlerCustom<PointT> cloud_in_color_h (
        cloud_in,
        static_cast<int> (255 * txt_gray_lvl),
        static_cast<int> (255 * txt_gray_lvl),
        static_cast<int> (255 * txt_gray_lvl));
    pcl::visualization::PointCloudColorHandlerCustom<PointT> cloud_tr_color_h (cloud_tr, 20, 20, 255);
    pcl::visualization::PointCloudColorHandlerCustom<PointT> cloud_icp_color_h (cloud_icp, 255, 20, 20);

    viewer.addPointCloud (cloud_in, cloud_in_color_h, "cloud_in_v1", v1);
    viewer.addPointCloud (cloud_in, cloud_in_color_h, "cloud_in_v2", v2);
    viewer.addPointCloud (cloud_tr, cloud_tr_color_h, "cloud_tr_v1", v1);
    viewer.addPointCloud (cloud_icp, cloud_icp_color_h, "cloud_icp_v2", v2);

    viewer.addText (
        "Black: First sweep\nBlue: Second sweep before ICP",
        10,
        15,
        16,
        txt_gray_lvl,
        txt_gray_lvl,
        txt_gray_lvl,
        "icp_info_1",
        v1);
    viewer.addText (
        "Black: First sweep\nRed: Second sweep after ICP",
        10,
        15,
        16,
        txt_gray_lvl,
        txt_gray_lvl,
        txt_gray_lvl,
        "icp_info_2",
        v2);

    std::stringstream ss;
    ss << iterations;
    viewer.addText (
        "ICP iteration limit = " + ss.str(), 10, 60, 16, txt_gray_lvl, txt_gray_lvl, txt_gray_lvl, "iterations_cnt", v2);

    viewer.setBackgroundColor (bckgr_gray_level, bckgr_gray_level, bckgr_gray_level, v1);
    viewer.setBackgroundColor (bckgr_gray_level, bckgr_gray_level, bckgr_gray_level, v2);
    viewer.setCameraPosition (-3.68332, 2.94092, 5.71266, 0.289847, 0.921947, -0.256907, 0);
    viewer.setSize (1280, 1024);
    viewer.registerKeyboardCallback (&keyboardEventOccurred, nullptr);

    while (!viewer.wasStopped() && rclcpp::ok())
    {
        viewer.spinOnce(); // Refresh the viewer.
        rclcpp::spin_some (node);

    }

    rclcpp::shutdown();
    return 0;
}
