
#include <x_vio_ros/node.h>

#include <sstream>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>


using namespace x;
namespace enc = sensor_msgs::image_encodings;

// node.cpp
Node::Node() : rclcpp::Node("x_vio_node"), rviz_publisher_(this)
{
  // Load parameters from ROS
  loadParams();

  // Set the estimator up with these parameters
  vio_.setUp(params_);

  // Set up inputs/outputs in ROS
  initPublishersSubscribers();

  // Initialize the filter at startup, if that parameter is enabled
  if (params_.init_at_startup)
  {
    RCLCPP_INFO(this->get_logger(), "Initializating xVIO");
    vio_.initAtTime(this->now().seconds());
  }

#ifdef DUAL_THREAD
  running_.store(true);
  visual_thread_ = std::thread([this]() {
    while (running_.load()) {
      processVision();
    }
  });
#endif
}

Node::~Node()
{
#ifdef DUAL_THREAD
  running_.store(false);
  if (visual_thread_.joinable()) {
    visual_thread_.join();
  }
#endif
}


/** \brief Load user parameters from ROS parameter server.
 *
 *  Parameters stored in params.yaml have been loaded on the ROS parameter
 *  server by the launch file. They are accessed via the node's parameter
 *  interface.
 */
void Node::loadParams()
{
  // Eigen is not supported by ROS' get_parameter function so we import these
  // variables as std::vectors first
  std::vector<double> p, v, b_w, b_a, q, p_ic, q_ic, q_sc, w_s;
  this->declare_parameter<bool>("verbose", false);
  this->declare_parameter<bool>("debug", false);
  this->declare_parameter<bool>("vio_lives", true);

  // Declare all parameters first (ROS 2 requires this before get_parameter)
  this->declare_parameter<std::vector<double>>("p", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("v", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("q", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("b_w", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("b_a", std::vector<double>{});

  this->declare_parameter<double>("cam1_fx", 0.0);
  this->declare_parameter<double>("cam1_fy", 0.0);
  this->declare_parameter<double>("cam1_cx", 0.0);
  this->declare_parameter<double>("cam1_cy", 0.0);
  this->declare_parameter<double>("cam1_s", 0.0);
  this->declare_parameter<int>("cam1_img_height", 0);
  this->declare_parameter<int>("cam1_img_width", 0);
  this->declare_parameter<std::vector<double>>("cam1_p_ic", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("cam1_q_ic", std::vector<double>{});
  this->declare_parameter<double>("cam1_time_offset", 0.0);
  this->declare_parameter<double>("sigma_img", 0.0);

  this->declare_parameter<double>("sigma_range", 0.0);

  this->declare_parameter<std::vector<double>>("q_sc", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("w_s", std::vector<double>{});

  this->declare_parameter<double>("n_a", 0.0);
  this->declare_parameter<double>("n_ba", 0.0);
  this->declare_parameter<double>("n_w", 0.0);
  this->declare_parameter<double>("n_bw", 0.0);

  this->declare_parameter<int>("fast_detection_delta", 0);
  this->declare_parameter<bool>("non_max_supp", false);
  this->declare_parameter<int>("block_half_length", 0);
  this->declare_parameter<int>("margin", 0);
  this->declare_parameter<int>("n_feat_min", 0);
  this->declare_parameter<int>("outlier_method", 0);
  this->declare_parameter<double>("outlier_param1", 0.0);
  this->declare_parameter<double>("outlier_param2", 0.0);
  this->declare_parameter<int>("n_tiles_h", 0);
  this->declare_parameter<int>("n_tiles_w", 0);
  this->declare_parameter<int>("max_feat_per_tile", 0);

  this->declare_parameter<int>("n_poses_max", 0);
  this->declare_parameter<int>("n_slam_features_max", 0);
  this->declare_parameter<double>("rho_0", 0.0);
  this->declare_parameter<double>("sigma_rho_0", 0.0);
  this->declare_parameter<int>("iekf_iter", 0);
  this->declare_parameter<double>("msckf_baseline", 0.0);
  this->declare_parameter<int>("min_track_length", 0);
  this->declare_parameter<double>("traj_timeout_gui", 0.0);
  this->declare_parameter<bool>("init_at_startup", false);

  // Read verbose and debug variables
  verbose_ = this->get_parameter("verbose").as_bool();
  debug_ = this->get_parameter("debug").as_bool();
  vio_lives_ = this->get_parameter("vio_lives").as_bool();

  // Import initial state or kill xVIO
  vio_lives_ = vio_lives_ && this->get_parameter("p", p);
  vio_lives_ = vio_lives_ && this->get_parameter("v", v);
  vio_lives_ = vio_lives_ && this->get_parameter("q", q);
  vio_lives_ = vio_lives_ && this->get_parameter("b_w", b_w);
  vio_lives_ = vio_lives_ && this->get_parameter("b_a", b_a);

  if (!vio_lives_ )
    RCLCPP_ERROR(this->get_logger(), "Initial state parameters are missing!");

  // Import camera calibration or kill xVIO.
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_fx", params_.cam_fx);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_fy", params_.cam_fy);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_cx", params_.cam_cx);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_cy", params_.cam_cy);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_s", params_.cam_s);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_img_height", params_.img_height);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_img_width", params_.img_width);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_p_ic", p_ic);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_q_ic", q_ic);
  vio_lives_ = vio_lives_ && this->get_parameter("cam1_time_offset", params_.time_offset);
  vio_lives_ = vio_lives_ && this->get_parameter("sigma_img", params_.sigma_img);

  if (!vio_lives_ )
    RCLCPP_ERROR(this->get_logger(), "Camera parameters are missing!");

  // Laser range finder
  vio_lives_ = vio_lives_ && this->get_parameter("sigma_range", params_.sigma_range);

  if (!vio_lives_ )
    RCLCPP_ERROR(this->get_logger(), "Laser range finder parameters are missing!");

  // Import sun sensor calibration or kill xVIO.
  vio_lives_ = vio_lives_ && this->get_parameter("q_sc", q_sc);
  vio_lives_ = vio_lives_ && this->get_parameter("w_s", w_s);

  if (!vio_lives_ )
    RCLCPP_ERROR(this->get_logger(), "Sun sensor parameters are missing!");

  // Import IMU parameters or kill xVIO
  vio_lives_ = vio_lives_ && this->get_parameter("n_a", params_.n_a);
  vio_lives_ = vio_lives_ && this->get_parameter("n_ba", params_.n_ba);
  vio_lives_ = vio_lives_ && this->get_parameter("n_w", params_.n_w);
  vio_lives_ = vio_lives_ && this->get_parameter("n_bw", params_.n_bw);

  if (!vio_lives_ )
    RCLCPP_ERROR(this->get_logger(), "IMU parameters are missing!");

  // Import visual front end parameters or kill xVIO
  vio_lives_ = vio_lives_ && this->get_parameter("fast_detection_delta", params_.fast_detection_delta);
  vio_lives_ = vio_lives_ && this->get_parameter("non_max_supp", params_.non_max_supp);
  vio_lives_ = vio_lives_ && this->get_parameter("block_half_length", params_.block_half_length);
  vio_lives_ = vio_lives_ && this->get_parameter("margin", params_.margin);
  vio_lives_ = vio_lives_ && this->get_parameter("n_feat_min", params_.n_feat_min);
  vio_lives_ = vio_lives_ && this->get_parameter("outlier_method", params_.outlier_method);
  vio_lives_ = vio_lives_ && this->get_parameter("outlier_param1", params_.outlier_param1);
  vio_lives_ = vio_lives_ && this->get_parameter("outlier_param2", params_.outlier_param2);
  vio_lives_ = vio_lives_ && this->get_parameter("n_tiles_h", params_.n_tiles_h);
  vio_lives_ = vio_lives_ && this->get_parameter("n_tiles_w", params_.n_tiles_w);
  vio_lives_ = vio_lives_ && this->get_parameter("max_feat_per_tile", params_.max_feat_per_tile);

  if (!vio_lives_ )
    RCLCPP_ERROR(this->get_logger(), "Visual front end parameters are missing!");

  // Import filter parameters or kill xVIO
  vio_lives_ = vio_lives_ && this->get_parameter("n_poses_max", params_.n_poses_max);
  vio_lives_ = vio_lives_ && this->get_parameter("n_slam_features_max", params_.n_slam_features_max);
  vio_lives_ = vio_lives_ && this->get_parameter("rho_0", params_.rho_0);
  vio_lives_ = vio_lives_ && this->get_parameter("sigma_rho_0", params_.sigma_rho_0);
  vio_lives_ = vio_lives_ && this->get_parameter("iekf_iter", params_.iekf_iter);
  vio_lives_ = vio_lives_ && this->get_parameter("msckf_baseline", params_.msckf_baseline);
  vio_lives_ = vio_lives_ && this->get_parameter("min_track_length", params_.min_track_length);
  vio_lives_ = vio_lives_ && this->get_parameter("traj_timeout_gui", params_.traj_timeout_gui);
  vio_lives_ = vio_lives_ && this->get_parameter("init_at_startup", params_.init_at_startup);

  if (!vio_lives_ )
    RCLCPP_ERROR(this->get_logger(), "Filter parameters are missing!");

  // Convert std::vectors to msc vectors and quaternions in params
  params_.p << p[0], p[1], p[2];
  params_.v << v[0], v[1], v[2];
  params_.q.w() = q[0];
  params_.q.x() = q[1];
  params_.q.y() = q[2];
  params_.q.z() = q[3];
  params_.q.normalize();
  params_.b_w << b_w[0], b_w[1], b_w[2];
  params_.b_a << b_a[0], b_a[1], b_a[2];
  params_.p_ic << p_ic[0], p_ic[1], p_ic[2];
  params_.q_ic.w() = q_ic[0];
  params_.q_ic.x() = q_ic[1];
  params_.q_ic.y() = q_ic[2];
  params_.q_ic.z() = q_ic[3];
  params_.q_ic.normalize();
  params_.q_sc.w() = q_sc[0];
  params_.q_sc.x() = q_sc[1];
  params_.q_sc.y() = q_sc[2];
  params_.q_sc.z() = q_sc[3];
  params_.q_sc.normalize();
  params_.w_s << w_s[0], w_s[1], w_s[2];
  params_.w_s.normalize();
}


/** Set xVIO subscribers/publishers for ROS.
 */
void Node::initPublishersSubscribers()
{
  // Initialize TF broadcaster
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  image_transport::ImageTransport it(*this);

  /***************
   * Subscribers *
   ***************/
  // Note: only one of the vision subscribers should actually be receiving data
  // during a given run, either images or matches. Although nothing technically
  // prevents the processing of both in the code, something has most likely
  // been set incorrectly by the user if this is happening.

  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "imu", 100, std::bind(&Node::imuCallback, this, std::placeholders::_1));

    img_sub_ = it.subscribe(
      "image_raw", 2,
      [this](const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
        visionImageCallback(msg);
      });

  matches_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      "features", 2, std::bind(&Node::visionMatchesCallback, this, std::placeholders::_1));

  sun_angle_sub_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "sun_angles", 2, std::bind(&Node::sunAngleCallback, this, std::placeholders::_1));

  /**************
   * Publishers *
   **************/
  pub_pose_with_cov_image_rate_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "pose_with_cov_image_rate", 2);

  rviz_publisher_.setUpPublishers(params_.n_poses_max,
                                  params_.n_slam_features_max);

  if(verbose_)
  {
    tracker_pub_ = it.advertise("tracker", 1);
    track_manager_pub_ = it.advertise("track_manager", 1);
    pub_pose_with_cov_imu_rate_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("pose_with_cov_imu_rate", 2);
    pub_tf_imu_rate_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("tf_imu_rate", 2);
    pub_tf_image_rate_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("tf_image_rate", 2);
    pub_traj_imu_rate_ = this->create_publisher<visualization_msgs::msg::Marker>("traj_imu_rate", 2);
    pub_traj_image_rate_ = this->create_publisher<visualization_msgs::msg::Marker>("traj_image_rate", 2);
    // TODO: Uncomment these publishers when the message types are available    
    // pub_state_image_rate_ = this->create_publisher<sensor_fusion_comm::msg::DoubleArrayStamped>("state_image_rate", 2);
    // pub_state_imu_rate_ = this->create_publisher<sensor_fusion_comm::msg::DoubleArrayStamped>("state_imu_rate", 2);
    // pub_cov_imu_rate_ = this->create_publisher<sensor_fusion_comm::msg::DoubleMatrixStamped>("cov_imu_rate", 2);
    // pub_cov_core_image_rate_ = this->create_publisher<sensor_fusion_comm::msg::DoubleMatrixStamped>("cov_core_image_rate", 2);
  }
}

void Node::imuCallback(const sensor_msgs::msg::Imu::SharedPtr imu_msg_ptr)
{
  // Stream IMU callback notification in Debug mode
  if(debug_){
    auto tid = (std::ostringstream{} << std::this_thread::get_id()).str();
    RCLCPP_INFO(this->get_logger(), "\033[1;33mIMU callback on core:\033[0m %d, thread: %s at timestamp: %f",
              sched_getcpu(),
              tid.c_str(),
              rclcpp::Time(imu_msg_ptr->header.stamp).seconds());
  }

  // Read accels
  Vector3 a_m(imu_msg_ptr->linear_acceleration.x,
              imu_msg_ptr->linear_acceleration.y,
              imu_msg_ptr->linear_acceleration.z);

  // Read gyros
  Vector3 w_m(imu_msg_ptr->angular_velocity.x,
              imu_msg_ptr->angular_velocity.y,
              imu_msg_ptr->angular_velocity.z);

  // Call xVIO IMU propagation
  const State propagated_state
    = vio_.processImu(rclcpp::Time(imu_msg_ptr->header.stamp).seconds(),
                      imu_seq_++,
                      w_m,
                      a_m);

  if(verbose_){
    // Publish at IMU rate
    if (propagated_state.getTime() != kInvalid)
    {
      publishImuRate(propagated_state);
    }
  }
}

/** \brief Image callback
 *
 * Handles threading and starts vision processing.
 */
void Node::visionImageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg)   
{
  if(debug_){
    std::stringstream img_stamp;
    img_stamp << std::setprecision(20) << rclcpp::Time(msg->header.stamp).seconds();  // was img_ptr_ (wrong var)
    std::cout << "\033[1;31mImage callback on core:\033[0m" << sched_getcpu()
              << ", thread: " << std::this_thread::get_id() << " at timestamp: " << img_stamp.str() << std::endl;
  }

#ifdef DUAL_THREAD
  // store the new data for processing and wake the processing thread
  {
    std::lock_guard<std::mutex> lock(img_mutex_);
    new_img_ = true;
    img_ptr_ = std::make_shared<sensor_msgs::msg::Image>(*msg);;
  }  // unlock the lock before waking the thread
  img_ready_condition_.notify_one();
#else
  img_ptr_ = std::make_shared<sensor_msgs::msg::Image>(*msg);;
  processVision();
#endif
}

/** \brief Visual matches callback
 *
 * Handles threading and start vision processing.
 */
void Node::visionMatchesCallback(const std_msgs::msg::Float64MultiArray::SharedPtr matches_ptr)
{
  if(debug_){
    std::cout << "\033[1;31mMatches callback on core:\033[0m" << sched_getcpu()
              << ", thread: " << std::this_thread::get_id() << std::endl;
  }

#ifdef DUAL_THREAD
  // store the new data for processing and wake the processing thread
  {
    std::lock_guard<std::mutex> lock(img_mutex_);
    new_img_ = true;
    matches_ptr_ = matches_ptr;
  }  // unlock the lock before waking the thread
  img_ready_condition_.notify_one();
#else
  matches_ptr_ = matches_ptr;
  processVision();
#endif
}

/** Range callback
 */
void Node::rangeCallback(const sensor_msgs::msg::Range::SharedPtr range_msg_ptr)
{
  // Stream IMU callback notification in Debug mode
 if(debug_){
    auto tid = (std::ostringstream{} << std::this_thread::get_id()).str();
    RCLCPP_INFO(this->get_logger(), "\033[1;33mRange callback on core:\033[0m %d, thread: %s at timestamp: %f",
              sched_getcpu(),
              tid.c_str(),
              rclcpp::Time(range_msg_ptr->header.stamp).seconds());
  }

  // Initialize XIO range measurement
  RangeMeasurement range;
  range.timestamp = rclcpp::Time(range_msg_ptr->header.stamp).seconds();
  range.range = range_msg_ptr->range;

  // Set it as last range measurement in xVIO
  vio_.setLastRangeMeasurement(range);
}


/** Sun angle callback
 */
void Node::sunAngleCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr sun_angle_msg_ptr)
{
  // Stream sun angle callback notification in Debug mode
  if(debug_){
    RCLCPP_INFO_STREAM(this->get_logger(), "\033[1;33mSun angle callback on core:\033[0m " << sched_getcpu()
                                                                << ", thread: " << std::this_thread::get_id()
                                                                << " at timestamp: " << rclcpp::Time(sun_angle_msg_ptr->header.stamp).seconds());
  }

  // Initialize XIO sun angle measurement
  SunAngleMeasurement angle;
  angle.timestamp = rclcpp::Time(sun_angle_msg_ptr->header.stamp).seconds();
  angle.x_angle = sun_angle_msg_ptr->vector.x;
  angle.y_angle = sun_angle_msg_ptr->vector.y;

  // Set it as last sun angle measurement in XIO
  vio_.setLastSunAngleMeasurement(angle);
}

void Node::publishImuRate(const State& state) const
{
    // Parse state
  const double t = state.getTime();
  const Vector3 p = state.getPosition();
  const Quaternion q = state.getOrientation();
  const Matrix& pose_cov = state.getPoseCovariance();

  // Just compute the header once for all messages
  geometry_msgs::msg::PoseWithCovarianceStamped msg_pose;
  msg_pose.header.stamp = this->now();
  msg_pose.header.frame_id = "world";
  msg_pose.pose.pose.position.x = p(0);
  msg_pose.pose.pose.position.y = p(1);
  msg_pose.pose.pose.position.z = p(2);
  msg_pose.pose.pose.orientation.w = q.w();
  msg_pose.pose.pose.orientation.x = q.x();
  msg_pose.pose.pose.orientation.y = q.y();
  msg_pose.pose.pose.orientation.z = q.z();
  eigen2RosPoseCov(pose_cov, msg_pose.pose.covariance);

  // Publishing
  if (pub_pose_with_cov_imu_rate_->get_subscription_count()) // pose
    pub_pose_with_cov_imu_rate_->publish(msg_pose);

  if (pub_tf_imu_rate_->get_subscription_count()) // transform
  {
    geometry_msgs::msg::TransformStamped msg_tf;
    msg_tf.header = msg_pose.header;
    msg_tf.child_frame_id = "xVIO";
    msg_tf.transform.translation.x = p(0);
    msg_tf.transform.translation.y = p(1);
    msg_tf.transform.translation.z = p(2);
    msg_tf.transform.rotation.w = q.w();
    msg_tf.transform.rotation.x = q.x();
    msg_tf.transform.rotation.y = q.y();
    msg_tf.transform.rotation.z = q.z();
    pub_tf_imu_rate_->publish(msg_tf);
  }

  static int msg_seq_imu = 0;
  if (pub_traj_imu_rate_->get_subscription_count()) // trajectory
  {
    visualization_msgs::msg::Marker msg_traj;
    InitTrajMsgAtScale(msg_traj, 0.008);
    msg_traj.header = msg_pose.header;
    msg_traj.id = msg_seq_imu++;
    msg_traj.pose.position = msg_pose.pose.pose.position;
    msg_traj.pose.orientation = msg_pose.pose.pose.orientation;
    msg_traj.lifetime = rclcpp::Duration::from_seconds(params_.traj_timeout_gui);
    pub_traj_imu_rate_->publish(msg_traj);
  }

  //TODO(jeff) Do xEKF state and cov getters and publishers
  // TODO(@Pedro-Roque): what Jeff said :)
/*
  if(pub_state_imu_rate_.getNumSubscribers()) // state
  {
    sensor_fusion_comm::DoubleArrayStamped msg_state;
    msg_state.header = msg_pose.header;
    msf_core::msf_double_array_type msf_double_array;
    state->ToFullStateStruct(msf_double_array);
    unsigned int n = msf_double_array.data.size();
    msg_state.data.resize(n);
    for (unsigned i=0; i<n; i++)
        msg_state.data[i] = msf_double_array.data[i];
    pub_state_imu_rate_.publish(msg_state);
  }
  // Covariance
  if(pub_cov_imu_rate_.getNumSubscribers())
  {
    //sensor_fusion_comm::DoubleMatrixStampedPtr msg(new sensor_fusion_comm::DoubleMatrixStamped);
    //msg->header = msg_pose.header;
    //msf_core::msf_double_matrix_type cov;
    //state->GetCoreCovariance(cov);
    //msg->cols = cov.cols;
    //msg->rows = cov.rows;
    //unsigned int n_core = cov.data.size();
    //msg->data.resize(n_core);
    //for (unsigned int i = 0; i < n_core; i++) {
    //    msg->data[i] = cov.data[i];
    //}
    //pub_cov_core_imu_rate_.publish(msg);
  }

  // TF broadcast
*/
  broadcastTf(p, q);
}

void Node::broadcastTf(const Vector3& p, const Quaternion& q) const
{
  geometry_msgs::msg::TransformStamped msgTf;
  msgTf.header.stamp = this->now();
  msgTf.header.frame_id = "world";
  msgTf.child_frame_id = "xVIO";

  msgTf.transform.translation.x = p(0);
  msgTf.transform.translation.y = p(1);
  msgTf.transform.translation.z = p(2);
  msgTf.transform.rotation.w = q.w();
  msgTf.transform.rotation.x = q.x();
  msgTf.transform.rotation.y = q.y();
  msgTf.transform.rotation.z = q.z();

  tf_broadcaster_->sendTransform(msgTf);
}

/** Publishes the SLAM features in rviz.
 */
void Node::publishSLAMFeatures(const State& state)
{
  // Delete all persistent features previously published in rviz
  // (Avoid tracking publishing IDs, make it clever if necessary)
  rviz_publisher_.deleteAllPersistentFeatures();

  const std::vector<Eigen::Vector3d> features = vio_.computeSLAMCartesianFeaturesForState(state);

  // Publish in rviz
  for (unsigned int i = 0; i < features.size(); i++)
  {
    const Eigen::Vector3d feature = features[i];
    rviz_publisher_.publishPersistentFeature(feature(0), feature(1), feature(2), i);
  }
}

void Node::publishImageRate(const State& state) const
{
  // Parse state
  const double t = state.getTime();
  const Vector3 p = state.getPosition();
  const Quaternion q = state.getOrientation();
  const Matrix& pose_cov = state.getPoseCovariance();

  // Just compute the header once for all messages
  geometry_msgs::msg::PoseWithCovarianceStamped msg_pose;
  msg_pose.header.stamp = rclcpp::Time(static_cast<int64_t>(t * 1e9));
  msg_pose.header.frame_id = "world";
  msg_pose.pose.pose.position.x = p(0);
  msg_pose.pose.pose.position.y = p(1);
  msg_pose.pose.pose.position.z = p(2);
  msg_pose.pose.pose.orientation.w = q.w();
  msg_pose.pose.pose.orientation.x = q.x();
  msg_pose.pose.pose.orientation.y = q.y();
  msg_pose.pose.pose.orientation.z = q.z();
  eigen2RosPoseCov(pose_cov, msg_pose.pose.covariance);

  // Publishing   Pose @ image rate
  if (pub_pose_with_cov_image_rate_->get_subscription_count()) // pose
    pub_pose_with_cov_image_rate_->publish(msg_pose);

  if(verbose_)
  {
    // Publishing   tf @ image rate
    // TODO: check if this needs to become a parameter
    if (false) // pub_tf_image_rate_->get_subscription_count()) // transform
    {
        geometry_msgs::msg::TransformStamped msg_tf;
        msg_tf.header = msg_pose.header;
        msg_tf.child_frame_id = "xVIO";
        msg_tf.transform.translation.x = p(0);
        msg_tf.transform.translation.y = p(1);
        msg_tf.transform.translation.z = p(2);
        msg_tf.transform.rotation.w = q.w();
        msg_tf.transform.rotation.x = q.x();
        msg_tf.transform.rotation.y = q.y();
        msg_tf.transform.rotation.z = q.z();
        pub_tf_image_rate_->publish(msg_tf);
    }
    
    static int msg_seq_img = 0;
    // Publishing traj @ image rate
    if (pub_traj_image_rate_->get_subscription_count()) // trajectory
    {
        visualization_msgs::msg::Marker msg_traj;
        InitTrajMsgAtScale(msg_traj, 0.02);
        msg_traj.header = msg_pose.header;
        msg_traj.id = msg_seq_img++;
        msg_traj.pose.position = msg_pose.pose.pose.position;
        msg_traj.pose.orientation = msg_pose.pose.pose.orientation;
        msg_traj.lifetime = rclcpp::Duration::from_seconds(params_.traj_timeout_gui);
        pub_traj_image_rate_->publish(msg_traj);
    }
    // TF broadcast
    broadcastTf(p, q);
  }
}

/** Initializes a trajectory marker message at a given scale.
 */
void Node::InitTrajMsgAtScale(visualization_msgs::msg::Marker& msg, const double scale) const
{
  msg.ns = "trajectory";
  msg.type = visualization_msgs::msg::Marker::CUBE;
  msg.action = visualization_msgs::msg::Marker::ADD;
  msg.scale.x = scale;
  msg.scale.y = scale;
  msg.scale.z = scale;
  msg.color.a = 1.0;
  msg.color.r = 0.;  // blue
  msg.color.g = 0.;
  msg.color.b = 0.5;
  msg.lifetime = rclcpp::Duration(0, 0);
}

void Node::eigen2RosPoseCov(
    const Matrix& cov_eigen,
    geometry_msgs::msg::PoseWithCovariance::_covariance_type& cov_ros) const {
  
  for(int r=0; r<6; r++) {
    for(int c=0; c<6; c++) {
      cov_ros[6*r+c] = cov_eigen(r,c);
    }
  }
}

/* Main node function*/
void Node::processVision()
{
#ifdef DUAL_THREAD
  while (rclcpp::ok())
  {
    // Check there is indeed new data, otherwise sleep the thread
    std::unique_lock<std::mutex> lock(img_mutex_);

    while (!new_img_)
    {
      img_ready_condition_.wait(lock);
    }
    new_img_ = false;
  #endif

    // Get data
    const sensor_msgs::msg::Image::SharedPtr img = img_ptr_;
    const std_msgs::msg::Float64MultiArray::SharedPtr matches_ptr = matches_ptr_;

    Time timestamp;
    TiledImage match_img, feature_img;
    State updated_state;
    if (img_ptr_ != nullptr) // new image message received
    {
      if(debug_){
        std::stringstream img_stamp;
        img_stamp << std::setprecision(20) << rclcpp::Time(img_ptr_->header.stamp).seconds();
        std::cout << "\033[1;31mStarting image processing on core:\033[0m" << sched_getcpu()
                    << ", thread: " << std::this_thread::get_id() << " at timestamp: " << img_stamp.str() << std::endl;
      }

      // Initialize two image objects: both pass the raw image data. They will be
      // modified by the tracker and track manager to plot matches and features
      // types, respectively.
      timestamp = rclcpp::Time(img->header.stamp).seconds();
      // NOTE: header.seq no longer exists in ROS 2. Using an internal
      // monotonically increasing counter as the frame number instead.
      const unsigned int frame_number = img_seq_++;
      cv_bridge::CvImageConstPtr cv_ptr;
      try
      {
        cv_ptr = cv_bridge::toCvShare(img, enc::MONO8);
      }
      catch (cv_bridge::Exception& e)
      {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
      }

      // Shallow copies
      match_img = TiledImage(cv_ptr->image, timestamp, frame_number,
                                params_.n_tiles_h,
                                params_.n_tiles_w,
                                params_.max_feat_per_tile);
      feature_img = TiledImage(match_img);

      updated_state = vio_.processImageMeasurement(timestamp,
                                                   frame_number,
                                                   match_img,
                                                   feature_img);

      if (debug_){
        std::stringstream img_stamp;
        img_stamp << std::setprecision(20) << rclcpp::Time(img_ptr_->header.stamp).seconds();
        std::cout << "\033[1;31mEnding image processing on core:\033[0m" << sched_getcpu()
                << ", thread: " << std::this_thread::get_id() << " at timestamp: " << img_stamp.str() << std::endl;
      }
    }
    else // new match message received
    {
      // Increment seq ID
      ++seq_;

      // Read timestamp
      timestamp = matches_ptr->data[3];

      if (debug_)
      {
        std::cout << "\033[1;31mMatches callback on core:\033[0m" << sched_getcpu()
                  << ", thread: " << std::this_thread::get_id() << " at timestamp: " << timestamp << std::endl;
      }

      // Initialize plain image to plot features on
      cv::Mat cv_match_img(params_.img_height,
                           params_.img_width,
                           CV_8UC1,
                           cv::Scalar(0));
      match_img = TiledImage(cv_match_img,
                                timestamp,
                                seq_,
                                params_.n_tiles_h,
                                params_.n_tiles_w,
                                params_.max_feat_per_tile);
      feature_img = TiledImage(match_img);

      // Convert ROS match message to std::vector (no ROS allowed beyond the wrapper)
      std::vector<double> matches = matches_ptr->data;

      // Pass matches to VIO
      updated_state = vio_.processMatchesMeasurement(timestamp,
                                                     seq_,
                                                     matches,
                                                     match_img,
                                                     feature_img);
    }

    // If the update has been successfully applied in the filter
    if (updated_state.getTime() != kInvalid)
    {
      // Publish state
      publishImageRate(updated_state);

      if(verbose_)
      {
        // Publish images to be displayed in the GUI
        const sensor_msgs::msg::Image::SharedPtr match_img_msg =
            cv_bridge::CvImage(std_msgs::msg::Header(), enc::BGR8, match_img).toImageMsg();
        tracker_pub_.publish(match_img_msg);

        const sensor_msgs::msg::Image::SharedPtr feature_img_msg =
            cv_bridge::CvImage(std_msgs::msg::Header(), enc::BGR8, feature_img).toImageMsg();
        track_manager_pub_.publish(feature_img_msg);

            // Publish 3D features
        publishSLAMFeatures(updated_state);
        Vector3dArray msckf_inliers, msckf_outliers;
        vio_.getMsckfFeatures(msckf_inliers, msckf_outliers);
        rviz_publisher_.publishMsckfFeatures(msckf_inliers, msckf_outliers);
      }
    }
#ifdef DUAL_THREAD
  }
#endif
}