#include <cmath>
#include <memory>
#include <random>
#include <sbg_driver/msg/detail/sbg_ekf_nav__struct.hpp>
#include <sbg_driver/msg/detail/sbg_ekf_quat__struct.hpp>
#include <std_msgs/msg/detail/float64__struct.hpp>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "sbg_driver/msg/sbg_ekf_quat.hpp"
#include "sbg_driver/msg/sbg_ekf_nav.hpp"

using namespace std::chrono_literals;

class QuatConversionNode : public rclcpp::Node
{
public:
  QuatConversionNode()
  : Node("quat_conversion_node")
  {
    // Create Publisher for the extracted Z angle (Yaw)
    publisher_sbg_quat = this->create_publisher<sbg_driver::msg::SbgEkfQuat>(
      "/sbg/ekf_quat", 10);

    // Create publisher to extract arbitrary distance value
    publisher_distance = this->create_publisher<std_msgs::msg::Float64>(
      "/mausv/distance", 10);

    // Create Subscription to the Odometry topic
    subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/gz/odometry", 10, 
      std::bind(&QuatConversionNode::odom_callback, this, std::placeholders::_1));

    // GPS conversion

    // Initialize Parameters for the reference origin (using values sarasota)
    this->declare_parameter("ref_lat", 27.37502785979457);
    this->declare_parameter("ref_lon", -82.45251868595196);
    this->declare_parameter("ref_alt", -20.740567168107255);
    
    // [m^2] Measured: 10 min with the boat tied at the dock (2026-12-08 still_dock_2
    // bag, GNSS fix, no data lost): position std 0.29 m north, 0.28 m east. The boat
    // moves a little at the dock, so this is an upper bound of the INS error.
    this->declare_parameter("variance_x", 0.084);
    this->declare_parameter("variance_y", 0.080);
    this->declare_parameter("variance_z", 3.50);
    // A real INS position error wanders slowly (multipath, SBAS corrections) instead
    // of jumping at each fix: first-order Gauss-Markov with the variances above as its
    // steady-state variance. 0 gives the old white noise.
    // [s] Measured in the same bag: the autocorrelation falls to 1/e after 8.4 s
    // (north) and 9.8 s (east).
    this->declare_parameter("gps_noise_tau", 9.0);
    // Slow heading bias (magnetometer / EKF heading). 1 deg moves a buoy at 20 m by 35 cm.
    // 0.44 deg: SBG EKF yaw accuracy (1 sigma) in the 2026-11-13 bag, no dual-antenna heading.
    this->declare_parameter("heading_noise_std_deg", 0.44);
    // [s] Not measured: at the dock the yaw moved 3 deg in 3 min, but the boat swung
    // on its lines, so the bag cannot separate the INS error from real motion.
    this->declare_parameter("heading_noise_tau", 30.0);

    // The real SBG outputs its EKF solution at 200 Hz (log_ekf_nav: 1). 50 Hz keeps
    // the pose fresh enough that detections are not placed with a stale pose.
    timer_gps = this->create_wall_timer(
      20ms, std::bind(&QuatConversionNode::gps_callback, this)
    );

    // Initialize publisher
    gps_pub = this->create_publisher<sensor_msgs::msg::NavSatFix>("/imu/nav_sat_fix",10);

    // Publisher for sbg format of ekfNav
    publisher_sbg_nav = this->create_publisher<sbg_driver::msg::SbgEkfNav>(
      "/sbg/ekf_nav", 10);

    // Initialize random number generator for Gaussian noise
    unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();
    generator_.seed(seed);

    // Record start time
    start_time_ = this->now();

  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {

    // Gazebo gives the body (FLU) attitude in ENU. The real SBG and
    // usv_localization use the body (FRD) attitude in NED, the same frame as the
    // position in /sbg/ekf_nav. Without this, yaw is 0 when the boat points east.
    tf2::Quaternion q_enu(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w);
    const tf2::Quaternion enu_to_ned(M_SQRT1_2, M_SQRT1_2, 0.0, 0.0);
    const tf2::Quaternion flu_to_frd(1.0, 0.0, 0.0, 0.0);
    const rclcpp::Time now = this->now();
    const double dt = last_odom_time_.nanoseconds() ? (now - last_odom_time_).seconds() : 0.0;
    last_odom_time_ = now;
    const double heading_err = gauss_markov(heading_bias_,
      this->get_parameter("heading_noise_std_deg").as_double() * M_PI / 180.0,
      this->get_parameter("heading_noise_tau").as_double(), dt);
    tf2::Quaternion yaw_noise;
    yaw_noise.setRPY(0.0, 0.0, heading_err);
    tf2::Quaternion q = yaw_noise * enu_to_ned * q_enu * flu_to_frd;
    q.normalize();

    sbg_driver::msg::SbgEkfQuat out_msg = sbg_driver::msg::SbgEkfQuat();
    out_msg.header.stamp = now;
    out_msg.header.frame_id = "imu_link_ned";
    // Status fields like the real SBG (from main, 98a28b7)
    out_msg.status.solution_mode = 4; // 4 = NAV_POSITION (Valid Navigation Solution)
    out_msg.status.position_valid = true;
    out_msg.status.velocity_valid = true;
    out_msg.status.attitude_valid = true;
    out_msg.status.heading_valid = true;
    out_msg.status.mag_ref_used = true; // Using magnetometer heading over gps
    out_msg.status.gps1_pos_used = true;
    out_msg.status.gps1_vel_used = true;
    out_msg.status.gps1_hdt_used = false; // GPS heading does not work consistently in the real world
    out_msg.status.gps2_pos_used = false;
    out_msg.status.gps2_vel_used = false;
    out_msg.status.gps2_hdt_used = false;

    out_msg.quaternion.x = q.getX();
    out_msg.quaternion.y = q.getY();
    out_msg.quaternion.z = q.getZ();
    out_msg.quaternion.w = q.getW();


    // 4. Publish the angle
    publisher_sbg_quat->publish(out_msg);

    double current_x = msg->pose.pose.position.x;
    double distance = 18.3-current_x;
    std_msgs::msg::Float64 msg_distance = std_msgs::msg::Float64();
    msg_distance.data = distance;
    publisher_distance->publish(msg_distance);

    latest_odom_ = msg;

  }

  void gps_callback(){
    // Wait for first odometry measurement
    if(!latest_odom_){
      return;
    }

    // Retrieve parameters
    double ref_lat = this->get_parameter("ref_lat").as_double();
    double ref_lon = this->get_parameter("ref_lon").as_double();
    double ref_alt = this->get_parameter("ref_alt").as_double();
    double var_x = this->get_parameter("variance_x").as_double();
    double var_y = this->get_parameter("variance_y").as_double();
    double var_z = this->get_parameter("variance_z").as_double();

    const double tau = this->get_parameter("gps_noise_tau").as_double();
    const double dt = 0.02;  // timer_gps period

    // Extract Odometry positions (Assuming standard ENU: x=East, y=North, z=Up)
    double odom_x = latest_odom_->pose.pose.position.x;
    double odom_y = latest_odom_->pose.pose.position.y;
    double odom_z = latest_odom_->pose.pose.position.z;

    // Apply noise
    double noisy_x = odom_x + gauss_markov(gps_bias_[0], std::sqrt(var_x), tau, dt);
    double noisy_y = odom_y + gauss_markov(gps_bias_[1], std::sqrt(var_y), tau, dt);
    double noisy_z = odom_z + gauss_markov(gps_bias_[2], std::sqrt(var_z), tau, dt);

    // Earth radius in meters
    const double R = 6378137.0; 
    const double PI = 3.14159265358979323846;

    // Convert Cartesian (m) to Geodetic (Lat/Lon/Alt)
    double delta_lat = (noisy_y / R) * (180.0 / PI);
    double delta_lon = (noisy_x / (R * std::cos(ref_lat * PI / 180.0))) * (180.0 / PI);

    auto gps_msg = sensor_msgs::msg::NavSatFix();

    // Set Header
    gps_msg.header.stamp = this->now();
    gps_msg.header.frame_id = "imu_link_ned";

    // Set Status matching your sample
    gps_msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX; // 1
    gps_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GLONASS; // 2 (Based on your output)

    // Set Coordinates
    gps_msg.latitude = ref_lat + delta_lat;
    gps_msg.longitude = ref_lon + delta_lon;
    gps_msg.altitude = ref_alt + noisy_z;

    // Set Covariance (Row-major: [xx, xy, xz, yx, yy, yz, zx, zy, zz])
    gps_msg.position_covariance.fill(0.0);
    gps_msg.position_covariance[0] = var_x; // East/East
    gps_msg.position_covariance[4] = var_y; // North/North
    gps_msg.position_covariance[8] = var_z; // Up/Up
    gps_msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN; // 2

    gps_pub->publish(gps_msg);

    // PUBLISH SBG EKF NAV
    // ------------------------------------------------------------------------------
    auto sbg_nav_msg = sbg_driver::msg::SbgEkfNav();

    // --- Header ---
    sbg_nav_msg.header.stamp = gps_msg.header.stamp;
    // This topic will be filled using NED
    sbg_nav_msg.header.frame_id = "imu_link_ned"; 

    // --- Time Stamp ---
    auto time_since_start = this->now() - start_time_;
    sbg_nav_msg.time_stamp = time_since_start.nanoseconds() / 1000;

    // --- Coordinates ---
    sbg_nav_msg.latitude = gps_msg.latitude;
    sbg_nav_msg.longitude = gps_msg.longitude;
    sbg_nav_msg.altitude = gps_msg.altitude;
    
    // Undulation (Difference between WGS-84 Ellipsoid and MSL). 
    // In Sarasota, this is roughly -26.0 meters, but 0.0 is often fine for local simulation.
    sbg_nav_msg.undulation = 0.0; 

    // --- Velocity (ENU Convention) ---
    // Direct 1:1 mapping from standard ROS 2 Odometry, changing from ENU to NED
    sbg_nav_msg.velocity.x = latest_odom_->twist.twist.linear.y; // North
    sbg_nav_msg.velocity.y = latest_odom_->twist.twist.linear.x; // East
    sbg_nav_msg.velocity.z = -latest_odom_->twist.twist.linear.z; // Down

    // --- Position Accuracy (1-Sigma, NED Convention) ---
    // sqrt of variance gives the standard deviation
    sbg_nav_msg.position_accuracy.x = std::sqrt(var_y); // East std_dev
    sbg_nav_msg.position_accuracy.y = std::sqrt(var_x); // North std_dev
    sbg_nav_msg.position_accuracy.z = std::sqrt(var_z); // Vertical std_dev

    // --- Velocity Accuracy ---
    // Set to 0.05 for simplicity
    sbg_nav_msg.velocity_accuracy.x = 0.05; 
    sbg_nav_msg.velocity_accuracy.y = 0.05;
    sbg_nav_msg.velocity_accuracy.z = 0.05;

    // --- Sample values for the status fields ---   
    sbg_nav_msg.status.solution_mode = 4; // 4 = NAV_POSITION (Valid Navigation Solution)
    sbg_nav_msg.status.position_valid = true; // (position error < 10m)
    sbg_nav_msg.status.velocity_valid = true;
    sbg_nav_msg.status.attitude_valid = true; 
    sbg_nav_msg.status.heading_valid = true;
    sbg_nav_msg.status.mag_ref_used = true; // Using magnetometer heading over gps
    sbg_nav_msg.status.gps1_pos_used = true; // Simulating valid GPS signal
    sbg_nav_msg.status.gps1_vel_used = true;
    sbg_nav_msg.status.gps1_hdt_used = false; // GPS heading does not work consistently in the real world
    sbg_nav_msg.status.gps2_pos_used = false; // No second antenna used
    sbg_nav_msg.status.gps2_vel_used = false;
    sbg_nav_msg.status.gps2_hdt_used = false;

    publisher_sbg_nav->publish(sbg_nav_msg);
  }

  // First-order Gauss-Markov step: steady-state std sigma, correlation time tau.
  // tau <= 0 gives white noise.
  double gauss_markov(double & state, double sigma, double tau, double dt)
  {
    std::normal_distribution<double> w(0.0, 1.0);
    if (tau <= 0.0) {
      state = sigma * w(generator_);
      return state;
    }
    const double a = std::exp(-dt / tau);
    state = a * state + std::sqrt(1.0 - a * a) * sigma * w(generator_);
    return state;
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Publisher<sbg_driver::msg::SbgEkfQuat>::SharedPtr publisher_sbg_quat;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_distance;
  rclcpp::Publisher<sbg_driver::msg::SbgEkfNav>::SharedPtr publisher_sbg_nav;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub;
  rclcpp::TimerBase::SharedPtr timer_gps;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;

  std::default_random_engine generator_;
  double gps_bias_[3] = {0.0, 0.0, 0.0};
  double heading_bias_ = 0.0;
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time start_time_;
  
  
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QuatConversionNode>());
  rclcpp::shutdown();
  return 0;
}