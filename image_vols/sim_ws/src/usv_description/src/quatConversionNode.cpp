#include <functional>
#include <memory>
#include <algorithm>
#include <cmath>
#include <random>
#include <sbg_driver/msg/detail/sbg_ekf_nav__struct.hpp>
#include <sbg_driver/msg/detail/sbg_ekf_quat__struct.hpp>
#include <sensor_msgs/msg/detail/imu__struct.hpp>
#include <std_msgs/msg/detail/float64__struct.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "sbg_driver/msg/sbg_ekf_quat.hpp"
#include "sbg_driver/msg/sbg_ekf_nav.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "tf2/convert.h"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

class QuatConversionNode : public rclcpp::Node
{
public:
  QuatConversionNode()
  : Node("quat_conversion_node")
  {
    // Create Publisher for the extracted orientation
    publisher_sbg_quat = this->create_publisher<sbg_driver::msg::SbgEkfQuat>(
      "/sbg/ekf_quat", 10);

    // Create Subscription to the Odometry topic
    subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/gz/odometry", 10, 
      std::bind(&QuatConversionNode::odom_callback, this, std::placeholders::_1));

    // Subscribe to gazebo's ENU format IMU topic
    subscription_enu_imu = this->create_subscription<sensor_msgs::msg::Imu>("/imu/data_enu",
       10, std::bind(&QuatConversionNode::imu_callback,this,std::placeholders::_1));

    // Create publisher for NED IMU topic
    imu_ned_pub = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);

    // GPS conversion

    // Initialize Parameters for the reference origin (using values sarasota)
    this->declare_parameter("ref_lat", 27.37502785979457);
    this->declare_parameter("ref_lon", -82.45251868595196);
    this->declare_parameter("ref_alt", -20.740567168107255);
    
    // Extracted variances from gps measurements (based on SBG performance)
    this->declare_parameter("variance_x", 0.0028);
    this->declare_parameter("variance_y", 0.0030);
    this->declare_parameter("variance_z", 3.50);

    // INS drift toggle. Off by default: the node then behaves as before this change.
    // On: the position error wanders slowly instead of jumping at each fix
    // (first-order Gauss-Markov), and the heading in /sbg/ekf_quat gets a slow bias.
    // You can switch it live: ros2 param set /quat_conversion_node ins_noise true
    this->declare_parameter("ins_noise", false);
    // [m^2] Measured: 10 min with the boat tied at the dock (2026-12-08 still_dock_2
    // bag, GNSS fix): position std 0.29 m north, 0.28 m east. The boat moves a little
    // at the dock, so this is an upper bound of the INS error.
    this->declare_parameter("drift_variance_x", 0.084);
    this->declare_parameter("drift_variance_y", 0.080);
    // [s] Measured in the same bag: the autocorrelation falls to 1/e after 8.4 s
    // (north) and 9.8 s (east).
    this->declare_parameter("drift_tau", 9.0);
    // 0.44 deg: SBG EKF yaw accuracy (1 sigma) in the 2026-11-13 bag, no dual-antenna
    // heading. 1 deg moves a buoy at 20 m by 35 cm.
    this->declare_parameter("heading_noise_std_deg", 0.44);
    // [s] Not measured: at the dock the boat swung on its lines, so the bag cannot
    // separate the INS error from real motion.
    this->declare_parameter("heading_noise_tau", 30.0);

    timer_gps = this->create_wall_timer(
      100ms, std::bind(&QuatConversionNode::gps_callback, this)
    );

    // Initialize publisher
    gps_pub = this->create_publisher<sensor_msgs::msg::NavSatFix>("/imu/nav_sat_fix",10);

    // Publisher for sbg format of ekfNav
    publisher_sbg_nav = this->create_publisher<sbg_driver::msg::SbgEkfNav>(
      "/sbg/ekf_nav", 10);

    // Random number generator for Gaussian noise
    unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();
    generator_.seed(seed);
  }

private:
void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    // 1. Create a new Imu message and copy the original data (keeps timestamp, frame_id, etc.)
    sensor_msgs::msg::Imu imu_ned = *msg;

    // Update the gz timestamp
    current_time =  imu_ned.header.stamp;

    imu_ned.header.frame_id = msg->header.frame_id + "_ned";

    // 2. Translate Linear Acceleration (X -> Y, Y -> X, Z -> -Z)
    imu_ned.linear_acceleration.x = msg->linear_acceleration.y;
    imu_ned.linear_acceleration.y = msg->linear_acceleration.x;
    imu_ned.linear_acceleration.z = -msg->linear_acceleration.z;

    // 3. Translate Angular Velocity (X -> Y, Y -> X, Z -> -Z)
    imu_ned.angular_velocity.x = msg->angular_velocity.y;
    imu_ned.angular_velocity.y = msg->angular_velocity.x;
    imu_ned.angular_velocity.z = -msg->angular_velocity.z;

    // 4. Translate Orientation (Quaternion)
    // The transformation from ENU to NED is a Yaw of 90 degrees (pi/2) 
    // and a Roll of 180 degrees (pi).
    tf2::Quaternion q_enu, q_rot, q_ned;
    tf2::fromMsg(msg->orientation, q_enu);
    
    // Set rotation: Roll = pi, Pitch = 0, Yaw = pi/2
    q_rot.setRPY(M_PI, 0.0, M_PI_2);
    
    // Apply rotation to the quaternion
    q_ned = q_rot * q_enu;
    q_ned.normalize();
    
    // Convert back to ROS message format
    imu_ned.orientation.w = q_ned.w();
    imu_ned.orientation.x = q_ned.x();
    imu_ned.orientation.y = q_ned.y();
    imu_ned.orientation.z = q_ned.z();
    
    // 5. Translate Covariance Matrices
    auto rotate_covariance = [](const auto& in, auto& out) {
        if (in[0] == -1.0) { 
            // -1.0 indicates covariance is unknown, pass it through unchanged
            out = in;
            return;
        }
        // Apply covariance tensor transformation: C_ned = R * C_enu * R^T
        out[0] = in[4];   out[1] = in[3];   out[2] = -in[5];
        out[3] = in[1];   out[4] = in[0];   out[5] = -in[2];
        out[6] = -in[7];  out[7] = -in[6];  out[8] = in[8];
    };

    rotate_covariance(msg->orientation_covariance, imu_ned.orientation_covariance);
    rotate_covariance(msg->angular_velocity_covariance, imu_ned.angular_velocity_covariance);
    rotate_covariance(msg->linear_acceleration_covariance, imu_ned.linear_acceleration_covariance);

    // 6. Publish the converted message
    imu_ned_pub->publish(imu_ned);


    // Check for gps time initialization
    if(!last_gps.nanoseconds()){
      last_gps = current_time;
    }
    // Publish gps message at 25 gazebo hz
    if(current_time-last_gps >= 40ms){
      // Retrieve parameters
      double ref_lat = this->get_parameter("ref_lat").as_double();
      double ref_lon = this->get_parameter("ref_lon").as_double();
      double ref_alt = this->get_parameter("ref_alt").as_double();
      double var_x = this->get_parameter("variance_x").as_double();
      double var_y = this->get_parameter("variance_y").as_double();
      double var_z = this->get_parameter("variance_z").as_double();

      // Extract Odometry positions (Assuming standard ENU: x=East, y=North, z=Up)
      double odom_x = latest_odom_->pose.pose.position.x;
      double odom_y = latest_odom_->pose.pose.position.y;
      double odom_z = latest_odom_->pose.pose.position.z;

      double noisy_x, noisy_y, noisy_z;
      if (this->get_parameter("ins_noise").as_bool()) {
        // Slow drift. The reported covariance follows the drift variance.
        var_x = this->get_parameter("drift_variance_x").as_double();
        var_y = this->get_parameter("drift_variance_y").as_double();
        const double tau = this->get_parameter("drift_tau").as_double();
        const double dt = (current_time - last_gps).seconds();
        noisy_x = odom_x + gauss_markov(gps_bias_[0], std::sqrt(var_x), tau, dt);
        noisy_y = odom_y + gauss_markov(gps_bias_[1], std::sqrt(var_y), tau, dt);
        noisy_z = odom_z + gauss_markov(gps_bias_[2], std::sqrt(var_z), tau, dt);
      } else {
        // Toggle off: white noise, as before. The drift starts again from zero.
        gps_bias_[0] = gps_bias_[1] = gps_bias_[2] = 0.0;
        std::normal_distribution<double> noise_x(0.0, std::sqrt(var_x));
        std::normal_distribution<double> noise_y(0.0, std::sqrt(var_y));
        std::normal_distribution<double> noise_z(0.0, std::sqrt(var_z));
        noisy_x = odom_x + noise_x(generator_);
        noisy_y = odom_y + noise_y(generator_);
        noisy_z = odom_z + noise_z(generator_);
      }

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
      sbg_nav_msg.time_stamp = current_time.nanoseconds() / 1000;
      sbg_nav_msg.header.stamp = current_time;

      // --- Coordinates ---
      sbg_nav_msg.latitude = gps_msg.latitude;
      sbg_nav_msg.longitude = gps_msg.longitude;
      sbg_nav_msg.altitude = gps_msg.altitude;
      
      // Undulation (Difference between WGS-84 Ellipsoid and MSL). 
      // In Sarasota, this is roughly -26.0 meters, but 0.0 is often fine for local simulation.
      sbg_nav_msg.undulation = 0.0; 

      // --- Velocity (ENU Convention) ---
      // Direct 1:1 mapping from standard ROS 2 Odometry, changing from ENU to NED
      // sbg_nav_msg.velocity.x = latest_odom_->twist.twist.linear.y; // North
      // sbg_nav_msg.velocity.y = latest_odom_->twist.twist.linear.x; // East
      // sbg_nav_msg.velocity.z = -latest_odom_->twist.twist.linear.z; // Down

      const auto & q_msg= latest_odom_->pose.pose.orientation;
      tf2::Quaternion q(q_msg.x,q_msg.y,q_msg.z,q_msg.w);
      double roll,pitch,yaw_enu;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw_enu);
      const double x_b = latest_odom_->twist.twist.linear.x;
      const double y_b = latest_odom_->twist.twist.linear.y;
      const double c = std::cos(yaw_enu);
      const double s = std::sin(yaw_enu);
      const double v_north = x_b *s + y_b * c;
      const double v_east = x_b*c-y_b*s;
      sbg_nav_msg.velocity.x = v_north;
      sbg_nav_msg.velocity.y = v_east;
      sbg_nav_msg.velocity.z = -latest_odom_->twist.twist.linear.z;

      // --- Position Accuracy (1-Sigma, NED Convention) ---
      // sqrt of variance gives the standard deviation
      sbg_nav_msg.position_accuracy.x = std::sqrt(var_y); // East std_dev
      sbg_nav_msg.position_accuracy.y = std::sqrt(var_x); // North std_dev
      sbg_nav_msg.position_accuracy.z = std::sqrt(var_z); // Vertical std_dev

      // --- Velocity Accuracy ---
      // Set to 0.05 for simplicity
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
      
      last_gps = current_time;
    }
}

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {

    // Extract the quaternion from the Odometry message 
    tf2::Quaternion q_enu(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w
    );

    // Base frame: ENU (East-North-Up) to NED (North-East-Down) 
    // Requires a +90 deg Yaw, then a +180 deg Roll
    tf2::Quaternion q_enu_to_ned;
    q_enu_to_ned.setRPY(M_PI, 0.0, M_PI_2); 

    // Body frame: FLU (Forward-Left-Up) to FRD (Forward-Right-Down)
    // Requires a +180 deg Roll
    tf2::Quaternion q_flu_to_frd;
    q_flu_to_frd.setRPY(M_PI, 0.0, 0.0);

    // Apply the rotations to convert the quaternion
    // Slow heading bias, only with the INS drift toggle on.
    const rclcpp::Time stamp = msg->header.stamp;
    double heading_err = 0.0;
    if (this->get_parameter("ins_noise").as_bool()) {
      const double dt = last_odom_stamp_.nanoseconds() ? (stamp - last_odom_stamp_).seconds() : 0.0;
      heading_err = gauss_markov(heading_bias_,
        this->get_parameter("heading_noise_std_deg").as_double() * M_PI / 180.0,
        this->get_parameter("heading_noise_tau").as_double(), dt);
    } else {
      heading_bias_ = 0.0;
    }
    last_odom_stamp_ = stamp;
    tf2::Quaternion yaw_noise;
    yaw_noise.setRPY(0.0, 0.0, heading_err);

    tf2::Quaternion q_ned = yaw_noise * q_enu_to_ned * q_enu * q_flu_to_frd;
    q_ned.normalize(); // Good practice to prevent compounding floating point drift

    // 4. Populate the SBG message
    sbg_driver::msg::SbgEkfQuat out_msg;
    out_msg.quaternion.x = q_ned.getX();
    out_msg.quaternion.y = q_ned.getY();
    out_msg.quaternion.z = q_ned.getZ();
    out_msg.quaternion.w = q_ned.getW();
    
    // --- Time Stamps ---
    current_time = msg->header.stamp;
    out_msg.header.stamp = current_time;
    out_msg.time_stamp = current_time.nanoseconds() / 1000;

    // --- Sample values for the status fields ---   
    out_msg.status.solution_mode = 4; // 4 = NAV_POSITION (Valid Navigation Solution)
    out_msg.status.position_valid = true; // (position error < 10m)
    out_msg.status.velocity_valid = true;
    out_msg.status.attitude_valid = true; 
    out_msg.status.heading_valid = true;
    out_msg.status.mag_ref_used = true; // Using magnetometer heading over gps
    out_msg.status.gps1_pos_used = true; // Simulating valid GPS signal
    out_msg.status.gps1_vel_used = true;
    out_msg.status.gps1_hdt_used = false; // GPS heading does not work consistently in the real world
    out_msg.status.gps2_pos_used = false; // No second antenna used
    out_msg.status.gps2_vel_used = false;
    out_msg.status.gps2_hdt_used = false;


    // 4. Publish the angle
    publisher_sbg_quat->publish(out_msg);

    latest_odom_ = msg;

  }

  void gps_callback(){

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
    const double a = std::exp(-std::max(dt, 0.0) / tau);
    state = a * state + std::sqrt(1.0 - a * a) * sigma * w(generator_);
    return state;
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_enu_imu;
  rclcpp::Publisher<sbg_driver::msg::SbgEkfQuat>::SharedPtr publisher_sbg_quat;
  rclcpp::Publisher<sbg_driver::msg::SbgEkfNav>::SharedPtr publisher_sbg_nav;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_ned_pub;
  rclcpp::TimerBase::SharedPtr timer_gps;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;

  std::default_random_engine generator_;
  rclcpp::Time current_time;
  rclcpp::Time last_gps;
  rclcpp::Time last_odom_stamp_;
  double gps_bias_[3] = {0.0, 0.0, 0.0};
  double heading_bias_ = 0.0;
  
  
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QuatConversionNode>());
  rclcpp::shutdown();
  return 0;
}