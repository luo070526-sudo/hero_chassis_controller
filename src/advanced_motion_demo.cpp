//
// Created by luoman on 2026/11/19.
//
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>

void move(ros::Publisher& publisher,
          double vx, double vy, double wz,
          double duration)
{
    geometry_msgs::Twist command;
    command.linear.x = vx;
    command.linear.y = vy;
    command.angular.z = wz;

    ros::Rate rate(20);
    const ros::Time end_time = ros::Time::now() + ros::Duration(duration);

    while (ros::ok() && ros::Time::now() < end_time)
    {
        publisher.publish(command);
        ros::spinOnce();
        rate.sleep();
    }
}

void stop(ros::Publisher& publisher, double duration = 1.0)
{
    move(publisher, 0.0, 0.0, 0.0, duration);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "advanced_motion_demo");
    ros::NodeHandle node_handle;

    ros::Publisher cmd_vel_publisher =
        node_handle.advertise<geometry_msgs::Twist>("/cmd_vel", 10);

    ROS_INFO("Waiting for the chassis controller...");
    ros::Duration(2.0).sleep();

    // 1. 右前方斜移
    ROS_INFO("Action 1: diagonal forward-right");
    move(cmd_vel_publisher, 0.4, -0.4, 0.0, 2.5);
    stop(cmd_vel_publisher);

    // 2. 左前方斜移
    ROS_INFO("Action 2: diagonal forward-left");
    move(cmd_vel_publisher, 0.4, 0.4, 0.0, 2.5);
    stop(cmd_vel_publisher);

    // 3. 平移过程中同时旋转
    ROS_INFO("Action 3: translation with rotation");
    move(cmd_vel_publisher, 0.35, 0.20, 0.6, 4.0);
    stop(cmd_vel_publisher);

    // 4. 完整圆周运动：角速度0.8 rad/s，约7.85秒转一圈
    ROS_INFO("Action 4: circular motion");
    move(cmd_vel_publisher, 0.4, 0.0, 0.8, 7.85);
    stop(cmd_vel_publisher);

    // 5. 八字运动：先左圆，再右圆
    ROS_INFO("Action 5: figure-eight, first circle");
    move(cmd_vel_publisher, 0.4, 0.0, 0.8, 7.85);

    ROS_INFO("Action 5: figure-eight, second circle");
    move(cmd_vel_publisher, 0.4, 0.0, -0.8, 7.85);
    stop(cmd_vel_publisher);

    // 6. 原地旋转一圈
    ROS_INFO("Action 6: rotate in place");
    move(cmd_vel_publisher, 0.0, 0.0, 1.0, 6.28);
    stop(cmd_vel_publisher);

    ROS_INFO("Advanced motion demonstration completed.");
    return 0;
}
