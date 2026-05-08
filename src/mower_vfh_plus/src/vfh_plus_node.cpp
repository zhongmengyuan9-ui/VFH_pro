/**
 * @file vfh_plus_node.cpp
 * @brief VFH+ (Vector Field Histogram Plus) 算法节点实现
 * 
 * 该节点实现了优化的VFH+算法，用于机器人导航和避障。
 * 算法将激光雷达数据划分为扇形区域，计算每个区域的障碍物距离，
 * 并根据目标方向、平滑性和安全性等因素选择最佳前进方向。
 */

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>


#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

/**
 * @class VfhPlusNode
 * @brief VFH+算法节点类
 * 
 * 实现VFH+算法的ROS2节点，负责机器人导航、避障和路径规划。
 */
class VfhPlusNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造函数，初始化所有参数和订阅器/发布器
   */
  VfhPlusNode() : Node("vfh_plus_node")
  {
    // 话题参数配置
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");  // 激光雷达数据话题
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");  // 里程计数据话题
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");  // 速度控制命令话题

    // RViz2 的 2D Nav Goal 默认发布 geometry_msgs/msg/PoseStamped 到 /goal_pose
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/goal_pose");  // 目标点话题

    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 15.0);  // 控制循环频率(Hz)

    // 扇形区域参数
    sector_angle_deg_ = declare_parameter<double>("sector_angle_deg", 5.0);  // 单个扇形角度(度)
    view_angle_deg_ = declare_parameter<double>("view_angle_deg", 150.0);    // 视野范围角度(度)

    // 机器人尺寸参数
    robot_radius_ = declare_parameter<double>("robot_radius", 0.28);    // 机器人半径(米)
    safety_margin_ = declare_parameter<double>("safety_margin", 0.18);  // 安全边距(米)

    // 距离参数
    min_range_ = declare_parameter<double>("min_range", 0.20);          // 最小有效距离(米)
    max_range_ = declare_parameter<double>("max_range", 5.0);           // 最大有效距离(米)
    inflation_max_range_ = declare_parameter<double>("inflation_max_range", 2.5);  // 膨胀距离的最大范围(米)
    binary_hist_low_threshold_ = declare_parameter<double>("binary_hist_low_threshold", 0.15);  // 二值直方图低阈值
    binary_hist_high_threshold_ = declare_parameter<double>("binary_hist_high_threshold", 0.35);  // 二值直方图高阈值

    // 目标点参数
    goal_tolerance_ = declare_parameter<double>("goal_tolerance", 0.25);      // 目标点容差(米)
    goal_slowdown_dist_ = declare_parameter<double>("goal_slowdown_dist", 1.0);  // 目标点减速距离(米)

    // 停止参数
    stop_distance_ = declare_parameter<double>("stop_distance", 0.42);          // 停止距离(米)
    emergency_stop_distance_ = declare_parameter<double>("emergency_stop_distance", 0.30);  // 紧急停止距离(米)
    front_stop_angle_deg_ = declare_parameter<double>("front_stop_angle_deg", 25.0);  // 前方停止角度(度)

    // 速度参数
    max_linear_speed_ = declare_parameter<double>("max_linear_speed", 0.35);  // 最大线速度(米/秒)
    min_linear_speed_ = declare_parameter<double>("min_linear_speed", 0.05);  // 最小线速度(米/秒)
    max_angular_speed_ = declare_parameter<double>("max_angular_speed", 1.2);  // 最大角速度(弧度/秒)

    // 控制参数
    heading_kp_ = declare_parameter<double>("heading_kp", 1.8);  // 航向控制比例系数
    turn_in_place_angle_deg_ = declare_parameter<double>("turn_in_place_angle_deg", 55.0);  // 原地转向角度阈值(度)

    // 代价函数权重
    cost_goal_ = declare_parameter<double>("cost_goal", 1.0);        // 目标方向代价权重
    cost_smooth_ = declare_parameter<double>("cost_smooth", 0.45);    // 平滑性代价权重
    cost_current_ = declare_parameter<double>("cost_current", 0.20);  // 当前方向代价权重
    cost_clearance_ = declare_parameter<double>("cost_clearance", 0.45);  // 安全距离代价权重

    // 恢复行为参数
    recovery_enabled_ = declare_parameter<bool>("recovery_enabled", true);  // 是否启用恢复行为
    recovery_turn_speed_ = declare_parameter<double>("recovery_turn_speed", 0.55);  // 恢复转向速度(弧度/秒)
    recovery_escape_time_ = declare_parameter<double>("recovery_escape_time", 1.2);  // 恢复持续时间(秒)

    // 目标点对齐参数
    align_to_goal_yaw_ = declare_parameter<bool>("align_to_goal_yaw", false);  // 是否对齐目标点朝向
    goal_yaw_tolerance_deg_ = declare_parameter<double>("goal_yaw_tolerance_deg", 8.0);  // 目标朝向容差(度)
    final_align_angular_speed_ = declare_parameter<double>("final_align_angular_speed", 0.45);  // 最终对齐角速度(弧度/秒)

    // 角度单位转换（度转弧度）
    sector_angle_ = deg2rad(sector_angle_deg_);        // 扇形角度(弧度)
    view_angle_ = deg2rad(view_angle_deg_);            // 视野角度(弧度)
    turn_in_place_angle_ = deg2rad(turn_in_place_angle_deg_);  // 原地转向角度阈值(弧度)

    binary_hist_low_threshold_ = clamp(binary_hist_low_threshold_, 0.0, 1.0);
    binary_hist_high_threshold_ = clamp(binary_hist_high_threshold_, 0.0, 1.0);
    if (binary_hist_low_threshold_ > binary_hist_high_threshold_) {
      std::swap(binary_hist_low_threshold_, binary_hist_high_threshold_);
      RCLCPP_WARN(
        get_logger(),
        "binary_hist_low_threshold is greater than binary_hist_high_threshold. Values swapped.");
    }

    // 计算扇形区域数量，确保至少有5个扇形
    num_sectors_ = std::max(5, static_cast<int>(std::round((2.0 * view_angle_) / sector_angle_))+1);
    if (num_sectors_ % 2 == 0) {
      num_sectors_ += 1;
    }
    // 重新计算扇形角度以确保均匀分布
    sector_angle_ = (2.0 * view_angle_) / static_cast<double>(num_sectors_ - 1);

    // 初始化扇形中心角度和距离数组
    sector_centers_.resize(num_sectors_);
    latest_sector_dist_.resize(num_sectors_, std::numeric_limits<double>::infinity());
    previous_blocked_sectors_.resize(num_sectors_, false);

    // 计算每个扇形的中心角度
    for (int i = 0; i < num_sectors_; ++i) {
      sector_centers_[i] = -view_angle_ + static_cast<double>(i) * sector_angle_;
    }

    // 创建速度命令发布器
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);

    // 创建激光数据订阅器
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&VfhPlusNode::scanCallback, this, std::placeholders::_1));

    // 创建里程计数据订阅器
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_,
      20,
      std::bind(&VfhPlusNode::odomCallback, this, std::placeholders::_1));

    // 创建目标点订阅器
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_,
      10,
      std::bind(&VfhPlusNode::goalCallback, this, std::placeholders::_1));

    // 创建控制循环定时器
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / control_rate_hz_),
      std::bind(&VfhPlusNode::controlLoop, this));

    // 初始化日志文件
    initLog();
    
    RCLCPP_INFO(get_logger(), "Optimized VFH+ node started.");
    RCLCPP_INFO(get_logger(), "Waiting for RViz2 2D Nav Goal on topic: %s", goal_topic_.c_str());
  }

private:
  /**
   * @brief 角度转换：度转弧度
   * @param deg 角度值(度)
   * @return 角度值(弧度)
   */
  static double deg2rad(double deg)
  {
    return deg * M_PI / 180.0;
  }

  /**
   * @brief 角度归一化，将角度限制在[-π, π]范围内
   * @param angle 输入角度(弧度)
   * @return 归一化后的角度(弧度)
   */
  static double normalizeAngle(double angle)
  {
    while (angle > M_PI) {
      angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI) {
      angle += 2.0 * M_PI;
    }
    return angle;
  }

  /**
   * @brief 数值限制函数，将值限制在指定范围内
   * @param value 输入值
   * @param lo 下限
   * @param hi 上限
   * @return 限制后的值
   */
  static double clamp(double value, double lo, double hi)
  {
    return std::max(lo, std::min(value, hi));
  }

  /**
   * @brief 从四元数中提取偏航角(yaw)
   * @param q 四元数
   * @return 偏航角(弧度)
   */
  static double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
  {
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  /**
   * @brief 里程计数据回调函数
   * @param msg 里程计消息
   */
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    current_x_ = msg->pose.pose.position.x;      // 当前x坐标
    current_y_ = msg->pose.pose.position.y;      // 当前y坐标
    current_yaw_ = yawFromQuaternion(msg->pose.pose.orientation);  // 当前偏航角

    // 记录实际速度（可选，用于日志记录）
    actual_linear_ = msg->twist.twist.linear.x;
    actual_angular_ = msg->twist.twist.angular.z;

    has_odom_ = true;                            // 标记已收到里程计数据
  }

  /**
   * @brief 目标点回调函数
   * @param msg 目标点消息
   */
  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_x_ = msg->pose.position.x;              // 目标点x坐标
    goal_y_ = msg->pose.position.y;              // 目标点y坐标
    goal_yaw_ = yawFromQuaternion(msg->pose.orientation);  // 目标点偏航角
    goal_frame_ = msg->header.frame_id;          // 目标点坐标系

    has_goal_ = true;                            // 标记已收到目标点
    goal_position_reached_ = false;              // 重置位置到达标志
    goal_yaw_reached_ = false;                   // 重置朝向到达标志

    last_selected_heading_ = 0.0;                // 重置上次选择的航向
    recovery_active_ = false;                    // 重置恢复行为状态
    recovery_until_ = now();                     // 重置恢复结束时间

    RCLCPP_INFO(
      get_logger(),
      "Received RViz2 goal: x=%.3f, y=%.3f, yaw=%.3f, frame=%s",
      goal_x_,
      goal_y_,
      goal_yaw_,
      goal_frame_.c_str());
  }

  /**
   * @brief 激光雷达数据回调函数
   * @param msg 激光雷达消息
   */
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // 重置所有扇形区域的距离为无穷大
    std::fill(
      latest_sector_dist_.begin(),
      latest_sector_dist_.end(),
      std::numeric_limits<double>::infinity());

    if (msg->ranges.empty()) {
      has_scan_ = false;
      return;
    }

    // 遍历所有激光点
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double range = msg->ranges[i];  // 当前激光点的距离

      if (!std::isfinite(range)) {
        continue;  // 跳过无效数据（NaN或无穷大）
      }

      // 检查距离是否在有效范围内
      if (range < std::max(min_range_, static_cast<double>(msg->range_min))) {
        continue;  // 距离过小，跳过
      }

      if (range > std::min(max_range_, static_cast<double>(msg->range_max))) {
        continue;  // 距离过大，跳过
      }

      // 计算激光点的角度
      const double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;

      // 检查角度是否在视野范围内
      if (angle < -view_angle_ || angle > view_angle_) {
        continue;  // 角度超出视野范围，跳过
      }

      // 计算对应的扇形区域索引
      int idx = static_cast<int>((angle + view_angle_) / sector_angle_);
      idx = std::clamp(idx, 0, num_sectors_ - 1);  // 限制索引在有效范围内

      // 更新该扇形区域的最小距离
      latest_sector_dist_[idx] = std::min(latest_sector_dist_[idx], range);
    }

    has_scan_ = true;  // 标记已收到激光数据
  }

  /**
   * @brief 计算机器人到目标点的距离
   * @return 到目标点的距离(米)
   */
  double distanceToGoal() const
  {
    const double dx = goal_x_ - current_x_;  // x方向距离差
    const double dy = goal_y_ - current_y_;  // y方向距离差
    return std::hypot(dx, dy);               // 欧几里得距离
  }

  /**
   * @brief 计算机器人坐标系下的目标方向
   * @return 目标方向相对于机器人前方的角度(弧度)
   */
  double goalHeadingInRobotFrame() const
  {
    const double dx = goal_x_ - current_x_;          // x方向距离差
    const double dy = goal_y_ - current_y_;          // y方向距离差
    const double goal_heading_world = std::atan2(dy, dx);  // 世界坐标系下的目标方向
    return normalizeAngle(goal_heading_world - current_yaw_);  // 转换到机器人坐标系
  }

  /**
   * @brief 检查前方是否被紧急阻塞
   * @return 如果前方有障碍物距离小于紧急停止距离，返回true
   */
  bool frontEmergencyBlocked() const
  {
    const double front_angle = deg2rad(front_stop_angle_deg_);  // 前方角度范围

    // 遍历所有扇形区域
    for (int i = 0; i < num_sectors_; ++i) {
      const double angle = sector_centers_[i];   // 扇形中心角度
      const double dist = latest_sector_dist_[i]; // 扇形最小距离

      if (!std::isfinite(dist)) {
        continue;  // 跳过无效距离
      }

      // 检查是否在前方角度范围内且距离小于紧急停止距离
      if (std::abs(angle) <= front_angle && dist <= emergency_stop_distance_) {
        return true;  // 前方被阻塞
      }
    }

    return false;  // 前方通畅
  }

  /**
   * @brief 计算连续极坐标障碍物密度直方图
   * @return 每个扇形的障碍物密度，范围[0, 1]
   */
  std::vector<double> computePolarHistogram() const
  {
    std::vector<double> polar_histogram(num_sectors_, 0.0);
    const double inflate_radius = robot_radius_ + safety_margin_;
    const double density_range = std::max(0.001, inflation_max_range_ - min_range_);

    for (int i = 0; i < num_sectors_; ++i) {
      const double dist = latest_sector_dist_[i];

      if (!std::isfinite(dist) || dist > inflation_max_range_) {
        continue;
      }

      const double spread = std::asin(
        clamp(inflate_radius / std::max(0.05, dist), 0.0, 0.999));
      const int spread_bins = static_cast<int>(std::ceil(spread / sector_angle_));
      const int left = std::max(0, i - spread_bins);
      const int right = std::min(num_sectors_ - 1, i + spread_bins);

      double density = 1.0;
      if (dist > stop_distance_) {
        const double closeness = clamp((inflation_max_range_ - dist) / density_range, 0.0, 1.0);
        density = closeness * closeness;
      }

      for (int j = left; j <= right; ++j) {
        polar_histogram[j] = std::min(1.0, polar_histogram[j] + density);
      }
    }

    return polar_histogram;
  }

  /**
   * @brief 计算被阻塞的扇形区域
   * @return 布尔向量，标记每个扇形是否被阻塞
   */
  std::vector<bool> computeBlockedSectors()
  {
    const auto polar_histogram = computePolarHistogram();
    std::vector<bool> blocked(num_sectors_, false);

    for (int i = 0; i < num_sectors_; ++i) {
      if (polar_histogram[i] >= binary_hist_high_threshold_) {
        blocked[i] = true;
      } else if (polar_histogram[i] <= binary_hist_low_threshold_) {
        blocked[i] = false;
      } else {
        blocked[i] = previous_blocked_sectors_[i];
      }
    }

    previous_blocked_sectors_ = blocked;

    return blocked;
  }

  /**
   * @brief 获取扇形区域的净空距离
   * @param sector_idx 扇形索引
   * @return 净空距离(米)，限制在有效范围内
   */
  double sectorClearance(int sector_idx) const
  {
    const double dist = latest_sector_dist_[sector_idx];  // 扇形最小距离

    if (!std::isfinite(dist)) {
      return max_range_;  // 无效距离返回最大范围
    }

    return clamp(dist, min_range_, max_range_);  // 限制在有效范围内
  }

  /**
   * @brief 选择最佳前进方向（VFH+核心算法）
   * @param goal_heading_robot 机器人坐标系下的目标方向
   * @param blocked 阻塞扇形标记
   * @return 是否找到可行方向及最佳方向角度
   */
  std::pair<bool, double> selectHeading(double goal_heading_robot, const std::vector<bool> & blocked)
  {
    bool found = false;                                        // 是否找到可行方向
    double best_heading = 0.0;                                 // 最佳方向角度
    double best_cost = std::numeric_limits<double>::infinity(); // 最小代价

    // 遍历所有扇形区域
    for (int i = 0; i < num_sectors_; ++i) {
      if (blocked[i]) {
        continue;  // 跳过阻塞的扇形
      }

      const double heading = sector_centers_[i];     // 当前扇形方向
      const double clearance = sectorClearance(i);   // 当前扇形净空距离

      // 计算各项代价
      const double goal_cost = std::abs(normalizeAngle(heading - goal_heading_robot));  // 目标方向代价
      const double smooth_cost = std::abs(normalizeAngle(heading - last_selected_heading_));  // 平滑性代价
      const double current_cost = std::abs(heading);  // 当前方向代价

      // 计算安全距离代价（距离越远代价越小）
      const double clearance_norm = clamp(clearance / max_range_, 0.0, 1.0);
      const double clearance_cost = 1.0 - clearance_norm;

      // 加权总代价
      double cost =
        cost_goal_ * goal_cost +
        cost_smooth_ * smooth_cost +
        cost_current_ * current_cost +
        cost_clearance_ * clearance_cost;

      // 额外偏好：如果目标方向附近是通的，就优先往目标走（降低代价）
      if (std::abs(normalizeAngle(heading - goal_heading_robot)) < deg2rad(15.0)) {
        cost *= 0.75;
      }

      // 选择代价最小的方向
      if (cost < best_cost) {
        best_cost = cost;
        best_heading = heading;
        found = true;
      }
    }

    return {found, best_heading};
  }

  /**
   * @brief 检查所有扇形是否都被阻塞
   * @param blocked 阻塞扇形标记
   * @return 如果所有扇形都被阻塞返回true
   */
  bool allBlocked(const std::vector<bool> & blocked) const
  {
    for (bool b : blocked) {
      if (!b) {
        return false;  // 发现未阻塞的扇形
      }
    }
    return true;  // 所有扇形都被阻塞
  }

  /**
   * @brief 统计左侧未阻塞的扇形数量
   * @param blocked 阻塞扇形标记
   * @return 左侧未阻塞扇形数量
   */
  int countFreeLeft(const std::vector<bool> & blocked) const
  {
    int count = 0;
    for (int i = 0; i < num_sectors_; ++i) {
      if (!blocked[i] && sector_centers_[i] > 0.0) {
        count++;  // 左侧（正角度）且未阻塞
      }
    }
    return count;
  }

  /**
   * @brief 统计右侧未阻塞的扇形数量
   * @param blocked 阻塞扇形标记
   * @return 右侧未阻塞扇形数量
   */
  int countFreeRight(const std::vector<bool> & blocked) const
  {
    int count = 0;
    for (int i = 0; i < num_sectors_; ++i) {
      if (!blocked[i] && sector_centers_[i] < 0.0) {
        count++;  // 右侧（负角度）且未阻塞
      }
    }
    return count;
  }

  /**
   * @brief 启动恢复行为（当机器人被困时）
   * @param blocked 阻塞扇形标记
   * @param goal_heading_robot 目标方向
   */
  void startRecovery(const std::vector<bool> & blocked, double goal_heading_robot)
  {
    const int left_free = countFreeLeft(blocked);   // 左侧未阻塞扇形数量
    const int right_free = countFreeRight(blocked); // 右侧未阻塞扇形数量

    // 根据可用空间选择恢复方向
    if (left_free > right_free) {
      recovery_direction_ = 1.0;   // 向左转
    } else if (right_free > left_free) {
      recovery_direction_ = -1.0;  // 向右转
    } else {
      // 两侧空间相等，根据目标方向选择
      recovery_direction_ = goal_heading_robot >= 0.0 ? 1.0 : -1.0;
    }

    recovery_active_ = true;  // 激活恢复行为
    recovery_until_ = now() + rclcpp::Duration::from_seconds(recovery_escape_time_);  // 设置恢复结束时间
  }

  /**
   * @brief 发布恢复行为控制命令
   */
  void publishRecoveryCmd()
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;  // 恢复期间停止前进
    cmd.angular.z = recovery_direction_ * recovery_turn_speed_;  // 按恢复方向转向
    cmd_pub_->publish(cmd);
  }

  /**
   * @brief 对齐目标点朝向
   * @return 是否已完成对齐
   */
  bool alignToGoalYaw()
  {
    if (!align_to_goal_yaw_) {
      goal_yaw_reached_ = true;  // 如果不要求对齐，直接标记为完成
      publishStop();
      return true;
    }

    const double yaw_error = normalizeAngle(goal_yaw_ - current_yaw_);  // 偏航角误差

    // 检查是否达到目标朝向精度
    if (std::abs(yaw_error) <= deg2rad(goal_yaw_tolerance_deg_)) {
      goal_yaw_reached_ = true;  // 标记朝向已对齐
      publishStop();
      return true;
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;  // 对齐期间停止前进

    // 计算角速度（比例控制）
    double wz = clamp(
      1.2 * yaw_error,
      -final_align_angular_speed_,
      final_align_angular_speed_);

    // 设置最小角速度，避免卡在死区
    // if (std::abs(wz) < 0.12) {
    //   wz = yaw_error > 0.0 ? 0.12 : -0.12;
    // }

    cmd.angular.z = wz;
    cmd_pub_->publish(cmd);

    return false;  // 对齐尚未完成
  }

    // 获取当前时间字符串，用于日志文件命名
  std::string getCurrentTimeForFileName() const
  {
    auto now_time = std::chrono::system_clock::now();
    std::time_t now_c = std::chrono::system_clock::to_time_t(now_time);

    std::tm tm_time{};
    localtime_r(&now_c, &tm_time);

    std::ostringstream oss;
    oss << std::put_time(&tm_time, "%Y%m%d_%H%M%S");
    return oss.str();
  }

  // 获取当前时间字符串，用于CSV日志记录
  std::string getCurrentTimeForCsv() const
  {
    auto now_time = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now_time.time_since_epoch()) % 1000;

    std::time_t now_c = std::chrono::system_clock::to_time_t(now_time);

    std::tm tm_time{};
    localtime_r(&now_c, &tm_time);

    std::ostringstream oss;
    oss << "'"
        << std::put_time(&tm_time, "%Y-%m-%d %H:%M:%S")
        << "."
        << std::setw(3)
        << std::setfill('0')
        << ms.count();

    return oss.str();
  }

  // 初始化日志文件
  void initLog()
  {
    const std::string file_name = "/home/q/CSV文件/motion_control_log_" + getCurrentTimeForFileName() + ".csv";

    log_file_.open(file_name, std::ios::out);

    if (!log_file_.is_open()) {
      RCLCPP_ERROR(get_logger(), "Failed to open log file: %s", file_name.c_str());
      return;
    }

    RCLCPP_INFO(get_logger(), "Motion log file: %s", file_name.c_str());

    log_file_ << "control_version,v1.0.0\n";
    log_file_ << "config,vfh_plus_log\n";

    log_file_
      << "time,"
      << "cmd_linear,"
      << "cmd_angular,"
      << "actual_linear,"
      << "actual_angular,"
      << "pos_x,"
      << "pos_y,"
      << "yaw,"
      << "progress_pct,"
      << "segment_index,"
      << "segment_total,"
      << "lookahead_x,"
      << "lookahead_y,"
      << "ref_x,"
      << "ref_y,"
      << "ref_yaw,"
      << "closest_x,"
      << "closest_y,"
      << "cross_track_error,"
      << "heading_error,"
      << "remaining_distance_m\n";
  }

  // 写入日志记录
  void writeLog(
    const geometry_msgs::msg::Twist & cmd,
    double goal_dist,
    double goal_heading_robot)
  {
    if (!log_file_.is_open()) {
      return;
    }

    log_file_
      << getCurrentTimeForCsv() << ","
      << std::fixed << std::setprecision(6)
      << cmd.linear.x << ","
      << cmd.angular.z << ","
      << actual_linear_ << ","
      << actual_angular_ << ","
      << current_x_ << ","
      << current_y_ << ","
      << current_yaw_ << ","
      << 0.0 << ","              // progress_pct
      << 0 << ","                // segment_index
      << 0 << ","                // segment_total
      << goal_x_ << ","          // lookahead_x
      << goal_y_ << ","          // lookahead_y
      << goal_x_ << ","          // ref_x
      << goal_y_ << ","          // ref_y
      << goal_yaw_ << ","        // ref_yaw
      << current_x_ << ","       // closest_x
      << current_y_ << ","       // closest_y
      << 0.0 << ","              // cross_track_error
      << goal_heading_robot << ","
      << goal_dist
      << "\n";

    log_file_.flush();
  }


  /**
   * @brief 发布停止命令
   */
  void publishStop()
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;   // 线速度为0
    cmd.angular.z = 0.0;  // 角速度为0
    cmd_pub_->publish(cmd);
  }

  /**
   * @brief 主控制循环（VFH+算法核心）
   */
  void controlLoop()
  {
    // 检查必要数据是否就绪
    if (!has_odom_ || !has_scan_) {
      publishStop();  // 数据不完整时停止
      return;
    }

    // 关键：没有 RViz2 目标点时，机器人绝不自动行走
    if (!has_goal_) {
      publishStop();
      return;
    }

    // 检查目标点坐标系（建议使用odom坐标系）
    if (!goal_frame_.empty() && goal_frame_ != "odom") {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        3000,
        "Goal frame is '%s'. This node assumes goal is in odom frame.",
        goal_frame_.c_str());
    }

    const double goal_dist = distanceToGoal();  // 计算到目标点的距离

    // 检查是否到达目标点位置
    if (goal_dist <= goal_tolerance_) {
      goal_position_reached_ = true;
    }

    // 如果已到达目标点位置，进行朝向对齐
    if (goal_position_reached_) {
      if (alignToGoalYaw()) {
        RCLCPP_INFO_THROTTLE(
          get_logger(),
          *get_clock(),
          3000,
          "Goal reached. Waiting for next RViz2 2D Nav Goal.");
      }
      return;
    }

    const double goal_heading_robot = goalHeadingInRobotFrame();  // 目标方向（机器人坐标系）
    const auto blocked = computeBlockedSectors();                 // 计算阻塞扇形

    // 处理恢复行为
    if (recovery_enabled_ && recovery_active_) {
      if (now() < recovery_until_) {
        publishRecoveryCmd();  // 恢复行为进行中
        return;
      }
      recovery_active_ = false;  // 恢复行为结束
    }

    // 检查是否需要启动恢复行为（完全阻塞或前方紧急阻塞）
    if (recovery_enabled_ && (allBlocked(blocked) || frontEmergencyBlocked())) {
      startRecovery(blocked, goal_heading_robot);
      publishRecoveryCmd();
      return;
    }

    // 选择最佳前进方向（VFH+核心）
    const auto [found_heading, selected_heading] = selectHeading(goal_heading_robot, blocked);

    // 如果没有找到可行方向
    if (!found_heading) {
      if (recovery_enabled_) {
        startRecovery(blocked, goal_heading_robot);  // 启动恢复行为
        publishRecoveryCmd();
      } else {
        publishStop();  // 直接停止
      }
      return;
    }

    //last_selected_heading_ = selected_heading;  // 记录选择的航向

    geometry_msgs::msg::Twist cmd;

    double heading_cmd = selected_heading;

    if (std::abs(heading_cmd) < deg2rad(3.0)) {
      heading_cmd = 0.0;
    }

    last_selected_heading_ = heading_cmd;    // 记录选择的航向

    // 计算角速度（比例控制）
    cmd.angular.z = clamp(
      heading_kp_ * heading_cmd,
      -max_angular_speed_,
      max_angular_speed_);

    // 计算线速度的各种因子
    const double heading_factor =
      clamp(std::cos(std::min(std::abs(selected_heading), M_PI / 2.0)), 0.0, 1.0);  // 航向因子

    const int selected_idx = headingToSectorIndex(selected_heading);  // 选择方向的扇形索引
    const double clearance = sectorClearance(selected_idx);           // 选择方向的净空距离

    const double clearance_factor =
      clamp((clearance - stop_distance_) / std::max(0.001, max_range_ - stop_distance_), 0.0, 1.0);  // 安全距离因子

    const double goal_factor =
      clamp(goal_dist / std::max(0.001, goal_slowdown_dist_), 0.15, 1.0);  // 目标距离因子

    // 计算最终线速度
    double linear = max_linear_speed_ * heading_factor * clearance_factor * goal_factor;

    // 如果转向角度过大，停止前进（原地转向）
    if (std::abs(selected_heading) > turn_in_place_angle_) {
      linear = 0.0;
    }

    // 设置最小线速度（避免低速抖动）
    if (linear > 0.0 && linear < min_linear_speed_ && clearance_factor > 0.35) {
      linear = min_linear_speed_;
    }

    cmd.linear.x = clamp(linear, 0.0, max_linear_speed_);  // 限制线速度范围

    cmd_pub_->publish(cmd);  // 发布控制命令

    writeLog(cmd, goal_dist, goal_heading_robot);  // 写入日志记录
  }

  /**
   * @brief 将航向角度转换为扇形索引
   * @param heading 航向角度(弧度)
   * @return 对应的扇形索引
   */
  int headingToSectorIndex(double heading) const
  {
    int idx = static_cast<int>((heading + view_angle_) / sector_angle_);  // 计算索引
    return std::clamp(idx, 0, num_sectors_ - 1);  // 限制在有效范围内
  }

private:
  // 话题名称参数
  std::string scan_topic_;      // 激光雷达数据话题
  std::string odom_topic_;      // 里程计数据话题
  std::string cmd_vel_topic_;   // 速度控制命令话题
  std::string goal_topic_;      // 目标点话题

  // 控制参数
  double control_rate_hz_;      // 控制循环频率(Hz)

  // 扇形区域参数
  double sector_angle_deg_;     // 单个扇形角度(度)
  double sector_angle_;         // 单个扇形角度(弧度)
  double view_angle_deg_;       // 视野范围角度(度)
  double view_angle_;           // 视野范围角度(弧度)
  int num_sectors_;             // 扇形区域数量

  // 机器人尺寸参数
  double robot_radius_;         // 机器人半径(米)
  double safety_margin_;        // 安全边距(米)

  // 距离参数
  double min_range_;            // 最小有效距离(米)
  double max_range_;            // 最大有效距离(米)
  double inflation_max_range_;  // 膨胀距离的最大范围(米)
  double binary_hist_low_threshold_;   // 二值直方图低阈值
  double binary_hist_high_threshold_;  // 二值直方图高阈值

  // 目标点参数
  double goal_tolerance_;       // 目标点容差(米)
  double goal_slowdown_dist_;   // 目标点减速距离(米)

  // 停止参数
  double stop_distance_;        // 停止距离(米)
  double emergency_stop_distance_;  // 紧急停止距离(米)
  double front_stop_angle_deg_; // 前方停止角度(度)

  // 速度参数
  double max_linear_speed_;     // 最大线速度(米/秒)
  double min_linear_speed_;     // 最小线速度(米/秒)
  double max_angular_speed_;    // 最大角速度(弧度/秒)

  // 控制参数
  double heading_kp_;           // 航向控制比例系数
  double turn_in_place_angle_deg_;  // 原地转向角度阈值(度)
  double turn_in_place_angle_;  // 原地转向角度阈值(弧度)

  // 代价函数权重
  double cost_goal_;            // 目标方向代价权重
  double cost_smooth_;          // 平滑性代价权重
  double cost_current_;         // 当前方向代价权重
  double cost_clearance_;       // 安全距离代价权重

  // 恢复行为参数
  bool recovery_enabled_;       // 是否启用恢复行为
  double recovery_turn_speed_;  // 恢复转向速度(弧度/秒)
  double recovery_escape_time_; // 恢复持续时间(秒)
  bool recovery_active_{false}; // 恢复行为是否激活
  double recovery_direction_{1.0};  // 恢复转向方向(1:左转, -1:右转)
  rclcpp::Time recovery_until_; // 恢复行为结束时间

  // 目标点对齐参数
  bool align_to_goal_yaw_;      // 是否对齐目标点朝向
  double goal_yaw_tolerance_deg_;  // 目标朝向容差(度)
  double final_align_angular_speed_;  // 最终对齐角速度(弧度/秒)

  // 数据状态标志
  bool has_scan_{false};        // 是否收到激光数据
  bool has_odom_{false};        // 是否收到里程计数据
  bool has_goal_{false};        // 是否收到目标点

  // 目标点状态标志
  bool goal_position_reached_{false};  // 是否到达目标点位置
  bool goal_yaw_reached_{false};       // 是否对齐目标点朝向

  // 当前位置信息
  double current_x_{0.0};       // 当前x坐标
  double current_y_{0.0};       // 当前y坐标
  double current_yaw_{0.0};     // 当前偏航角

  // 目标点信息
  double goal_x_{0.0};          // 目标点x坐标
  double goal_y_{0.0};          // 目标点y坐标
  double goal_yaw_{0.0};        // 目标点偏航角
  std::string goal_frame_;      // 目标点坐标系

  // 算法状态
  double last_selected_heading_{0.0};  // 上次选择的航向角度

  std::ofstream log_file_;  // 日志文件流

  double actual_linear_{0.0};  // 实际线速度(米/秒)
  double actual_angular_{0.0}; // 实际角速度(弧度/秒)


  // 扇形区域数据
  std::vector<double> sector_centers_;    // 扇形中心角度数组
  std::vector<double> latest_sector_dist_; // 扇形最小距离数组
  std::vector<bool> previous_blocked_sectors_; // 上一周期二值化阻塞状态

  // ROS2组件
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;    // 速度命令发布器
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;  // 激光数据订阅器
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;  // 里程计数据订阅器
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;  // 目标点订阅器
  rclcpp::TimerBase::SharedPtr timer_;    // 控制循环定时器
};

/**
 * @brief 主函数，启动VFH+节点
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return 程序退出码
 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);  // 初始化ROS2
  rclcpp::spin(std::make_shared<VfhPlusNode>());  // 创建并运行VFH+节点
  rclcpp::shutdown();        // 关闭ROS2
  return 0;
}