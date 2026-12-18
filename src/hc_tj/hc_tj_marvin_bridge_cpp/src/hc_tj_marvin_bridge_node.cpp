#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <thread>
#include <sw/redis++/redis++.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "FxRobot.h"
#include "marvin_feedback.hpp"

namespace hc_tj_marvin_bridge {

namespace {
constexpr int kArmModeVerifyAttempts = 20;
constexpr int kArmModeVerifyIntervalMs = 100;
constexpr double kMillimetersToMeters = 0.001;

int sdk_arm_index(char arm) {
  return std::toupper(static_cast<unsigned char>(arm)) == 'B' ? 1 : 0;
}

geometry_msgs::msg::Pose matrix_to_pose(const Matrix4& matrix) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = matrix[0][3] * kMillimetersToMeters;
  pose.position.y = matrix[1][3] * kMillimetersToMeters;
  pose.position.z = matrix[2][3] * kMillimetersToMeters;

  const double trace = matrix[0][0] + matrix[1][1] + matrix[2][2];
  if (trace > 0.0) {
    const double s = 2.0 * std::sqrt(trace + 1.0);
    pose.orientation.w = 0.25 * s;
    pose.orientation.x = (matrix[2][1] - matrix[1][2]) / s;
    pose.orientation.y = (matrix[0][2] - matrix[2][0]) / s;
    pose.orientation.z = (matrix[1][0] - matrix[0][1]) / s;
  } else if (matrix[0][0] > matrix[1][1] && matrix[0][0] > matrix[2][2]) {
    const double s =
        2.0 * std::sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]);
    pose.orientation.w = (matrix[2][1] - matrix[1][2]) / s;
    pose.orientation.x = 0.25 * s;
    pose.orientation.y = (matrix[0][1] + matrix[1][0]) / s;
    pose.orientation.z = (matrix[0][2] + matrix[2][0]) / s;
  } else if (matrix[1][1] > matrix[2][2]) {
    const double s =
        2.0 * std::sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]);
    pose.orientation.w = (matrix[0][2] - matrix[2][0]) / s;
    pose.orientation.x = (matrix[0][1] + matrix[1][0]) / s;
    pose.orientation.y = 0.25 * s;
    pose.orientation.z = (matrix[1][2] + matrix[2][1]) / s;
  } else {
    const double s =
        2.0 * std::sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]);
    pose.orientation.w = (matrix[1][0] - matrix[0][1]) / s;
    pose.orientation.x = (matrix[0][2] + matrix[2][0]) / s;
    pose.orientation.y = (matrix[1][2] + matrix[2][1]) / s;
    pose.orientation.z = 0.25 * s;
  }
  return pose;
}

void sleep_ms(int ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
}  // namespace

void HcTjMarvinBridgeNode::bridge_sleep_ms(int ms) const {
  sleep_ms(ms);
}

void HcTjMarvinBridgeNode::update_arm_diag_snapshot(const MarvinFeedback& feedback) {
  const auto& dcss = feedback.state;
  for (size_t s = 0; s < arm_diag_.size(); ++s) {
    auto& diag = arm_diag_[s];
    diag.valid = true;
    diag.cur_state = static_cast<int>(dcss.m_State[s].m_CurState);
    diag.err_code = static_cast<int>(dcss.m_State[s].m_ERRCode);
    diag.imp_type = static_cast<int>(dcss.m_In[s].m_ImpType);
#ifdef HC_TJ_MARVIN_SDK_100343
    for (size_t j = 0; j < 7; ++j) {
      diag.servo_errs[j] = static_cast<int>(dcss.m_Out[s].m_Joint_Servo_Err_Code[j]);
    }
#else
    diag.servo_errs.fill(0);
#endif
  }
}

HcTjMarvinBridgeNode::HcTjMarvinBridgeNode(const std::string& config_path)
    : Node("hc_tj_marvin_bridge") {
  std::string resolved_config = config_path;
  if (resolved_config.empty()) {
    this->declare_parameter<std::string>("hardware_config_path", "");
    resolved_config = this->get_parameter("hardware_config_path").as_string();
  }
  if (resolved_config.empty()) {
    const auto share_dir =
        ament_index_cpp::get_package_share_directory("hc_tj_marvin_bridge_cpp");
    resolved_config = share_dir + "/config/hardware.yaml";
  }

  connect_arms_ = this->declare_parameter<bool>("connect_arms", true);
  const bool enable_arms_control =
      this->declare_parameter<bool>("enable_arms_control", true);
  const bool enable_left_arm_control =
      this->declare_parameter<bool>("enable_left_arm_control", true);
  const bool enable_right_arm_control =
      this->declare_parameter<bool>("enable_right_arm_control", true);
  const bool enable_waist = this->declare_parameter<bool>("enable_waist", true);
  const bool enable_waist_control =
      this->declare_parameter<bool>("enable_waist_control", true);

  load_config(resolved_config);
  left_arm_control_enabled_ =
      connect_arms_ && enable_arms_control && enable_left_arm_control;
  right_arm_control_enabled_ =
      connect_arms_ && enable_arms_control && enable_right_arm_control;
  waist_cfg_.enabled = waist_cfg_.enabled && enable_waist;
  waist_control_enabled_ = waist_cfg_.enabled && enable_waist_control;

  // 必须在 launch 参数覆盖腰部开关之后构造发布列表。否则 waist:=false 时
  // published_joint_names_ 仍会残留 3 个腰部关节，publish_joint_states()
  // 会从空的 waist_values 越界读取。
  arm_joint_count_ = connect_arms_ ? all_joint_names_.size() : 0;
  published_joint_names_.clear();
  if (connect_arms_) {
    published_joint_names_ = all_joint_names_;
  }
  if (waist_cfg_.enabled) {
    published_joint_names_.insert(published_joint_names_.end(), waist_cfg_.joints.begin(),
                                  waist_cfg_.joints.end());
  }

  validate_waist_config();
  build_joint_name_map();

  if (!connect_arms_) {
    RCLCPP_WARN(this->get_logger(), "connect_arms=false，跳过 Marvin 连接（仅腰部调试模式）");
  } else {
    kinematics_ready_ = initialize_kinematics();
    if (!kinematics_ready_) {
      RCLCPP_ERROR(this->get_logger(), "运动学初始化失败，末端位姿将不发布");
    }
    if (!connect_robot()) {
      RCLCPP_ERROR(this->get_logger(), "Marvin 机器人连接失败，节点将继续运行但无法下发控制");
    }
    RCLCPP_INFO(this->get_logger(), "机械臂控制：左臂=%s，右臂=%s（关闭时仍上报反馈）",
                left_arm_control_enabled_ ? "开启" : "只读",
                right_arm_control_enabled_ ? "开启" : "只读");
  }

  setup_ros_interfaces();
  control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", control_rate_hz_);
  if (!std::isfinite(control_rate_hz_) || control_rate_hz_ <= 0 || control_rate_hz_ > 1000)
    throw std::runtime_error("无效的状态发布频率");
  const auto period_ms = static_cast<int64_t>(1000.0 / control_rate_hz_);
  state_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(period_ms),
      std::bind(&HcTjMarvinBridgeNode::publish_joint_states, this));
  start_waist_thread();

  RCLCPP_INFO(this->get_logger(),
              "[hc_tj] Marvin 双臂桥接已启动，config: %s", resolved_config.c_str());
  RCLCPP_INFO(this->get_logger(),
              "joint_states %.0f Hz；启动自动回零=%s，手动复位用 /reset_robot",
              control_rate_hz_, auto_home_on_start_ ? "是" : "否");
  if (!waist_cfg_.enabled) {
    RCLCPP_INFO(this->get_logger(), "腰部集成关闭，joint_states 仅含 %zu 个双臂关节",
                arm_joint_count_);
  } else {
    RCLCPP_INFO(this->get_logger(),
                "腰部集成开启，joint_states 含 %zu 个关节（双臂 %zu + 腰部 %zu）",
                published_joint_names_.size(), arm_joint_count_, waist_cfg_.joints.size());
    if (waist_control_enabled_) {
      if (waist_cfg_.protocol == "speed_j") {
        RCLCPP_INFO(this->get_logger(),
                    "腰部控制开启：speed_j (action 26) -> redis %s:%d (%zu 路)，%.0fHz，"
                    "kp=%.2f，限速 %.1f deg/s",
                    waist_cfg_.redis_host.c_str(), waist_cfg_.redis_port,
                    waist_cfg_.channels.size(), waist_cfg_.command_rate_hz,
                    waist_cfg_.speed_j_kp, waist_cfg_.max_velocity_deg_s);
      } else {
        RCLCPP_INFO(this->get_logger(),
                    "腰部控制开启：servoJ (action 30) -> redis %s:%d/%s，%.0fHz，"
                    "限速 %.1f deg/s，看门狗 %d ms",
                    waist_cfg_.redis_host.c_str(), waist_cfg_.redis_port,
                    waist_cfg_.redis_key_command.c_str(), waist_cfg_.command_rate_hz,
                    waist_cfg_.max_velocity_deg_s, waist_cfg_.servo_timeout_ms);
      }
    } else {
      std::string status_keys;
      for (size_t i = 0; i < waist_cfg_.channels.size(); ++i) {
        if (i > 0) status_keys += ",";
        status_keys += waist_cfg_.channels[i].redis_key_status;
      }
      RCLCPP_INFO(this->get_logger(),
                  "腰部只读模式：从 redis %s:%d/[%s] 读取状态，不下发腰部命令",
                  waist_cfg_.redis_host.c_str(), waist_cfg_.redis_port,
                  status_keys.c_str());
    }
  }
}

HcTjMarvinBridgeNode::~HcTjMarvinBridgeNode() {
  cancel_waist();
  stop_waist_thread();
  if (state_timer_) {
    state_timer_->cancel();
    state_timer_.reset();
  }
  if (robot_connected_) {
    force_exit_all_drag();
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    OnRelease();
    robot_connected_ = false;
    RCLCPP_INFO(this->get_logger(), "Marvin SDK 连接已释放");
  }
}

bool HcTjMarvinBridgeNode::initialize_kinematics() {
  FX_INT32L type[2]{};
  FX_DOUBLE gravity[2][3]{};
  FX_DOUBLE dh[2][8][4]{};
  FX_DOUBLE pnva[2][7][4]{};
  FX_DOUBLE boundary[2][4][3]{};
  FX_DOUBLE mass[2][7]{};
  FX_DOUBLE mass_center[2][7][3]{};
  FX_DOUBLE inertia[2][7][6]{};

  std::vector<char> config_path(kinematics_config_path_.begin(),
                                kinematics_config_path_.end());
  config_path.push_back('\0');
  if (LOADMvCfg(config_path.data(), type, gravity, dh, pnva, boundary, mass,
                mass_center, inertia) != FX_TRUE) {
    RCLCPP_ERROR(this->get_logger(), "无法加载运动学配置: %s",
                 kinematics_config_path_.c_str());
    return false;
  }

  for (int arm = 0; arm < 2; ++arm) {
    if (FX_Robot_Init_Type(arm, type[arm]) != FX_TRUE ||
        FX_Robot_Init_Kine(arm, dh[arm]) != FX_TRUE ||
        FX_Robot_Init_Lmt(arm, pnva[arm], boundary[arm]) != FX_TRUE) {
      RCLCPP_ERROR(this->get_logger(), "SDK %c 臂运动学参数初始化失败",
                   arm == 0 ? 'A' : 'B');
      return false;
    }
    FX_Robot_Tool_Rmv(arm);
  }

  // 厂商 SDK 默认会在每次正运动学时打印
  // [FxRobot - FX_Robot_Kine_Piolt]。状态发布以 100 Hz 对双臂各算一次，
  // 会造成约 200 行/秒的无意义刷屏；关闭日志不影响运动学计算。
  FX_LOG_SWITCH(0);

  RCLCPP_INFO(this->get_logger(), "双臂运动学已初始化: %s",
              kinematics_config_path_.c_str());
  return true;
}

bool HcTjMarvinBridgeNode::connect_robot() {
  OnLocalLogOff();

  const bool init = OnLinkTo(robot_ip_[0], robot_ip_[1], robot_ip_[2], robot_ip_[3]);
  if (!init) {
    RCLCPP_ERROR(this->get_logger(),
                 "无法连接到 Marvin 控制器 %d.%d.%d.%d（端口可能被占用）",
                 robot_ip_[0], robot_ip_[1], robot_ip_[2], robot_ip_[3]);
    return false;
  }

  sleep_ms(200);
  const bool any_arm_control =
      left_arm_control_enabled_ || right_arm_control_enabled_;
  MarvinFeedback initial_fb{};
  const bool got_initial = OnGetBuf(&initial_fb.state);
  if (got_initial) {
    update_arm_diag_snapshot(initial_fb);
  }
  const auto& initial = initial_fb.state;
  if (!got_initial || !arm_status_ok(initial, left_arm_control_enabled_,
                                     right_arm_control_enabled_, hw_control_mode_, false)) {
    RCLCPP_ERROR(this->get_logger(), "Marvin 启动反馈异常，禁止自动清错和切换模式");
    OnRelease();
    return false;
  }

  robot_connected_ = true;
  if (any_arm_control && !setup_control_mode()) {
    RCLCPP_ERROR(this->get_logger(), "Marvin 控制模式指令提交失败，终止启动");
    OnRelease();
    robot_connected_ = false;
    return false;
  }

  int motion_tag = 0;
  int frame_update = 0;
  DCSS dcss{};
  for (int i = 0; i < 10; ++i) {
    {
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      OnGetBuf(&dcss);
    }
    if (dcss.m_Out[0].m_OutFrameSerial != 0 &&
        frame_update != dcss.m_Out[0].m_OutFrameSerial) {
      motion_tag++;
      frame_update = dcss.m_Out[0].m_OutFrameSerial;
    }
    sleep_ms(100);
  }

  if (motion_tag == 0) {
    RCLCPP_ERROR(this->get_logger(), "Marvin UDP 数据通道未就绪，请检查网络与防火墙");
    OnRelease();
    robot_connected_ = false;
    return false;
  }

  if (any_arm_control && !verify_control_mode()) {
    RCLCPP_ERROR(this->get_logger(), "Marvin 控制模式反馈验证失败，禁止回零和外部控制");
    OnRelease();
    robot_connected_ = false;
    return false;
  }

  RCLCPP_INFO(this->get_logger(), "Marvin 机器人连接成功 (%d.%d.%d.%d)",
              robot_ip_[0], robot_ip_[1], robot_ip_[2], robot_ip_[3]);
  return true;
}

bool HcTjMarvinBridgeNode::setup_control_mode() {
  if (!robot_connected_) {
    return false;
  }

  std::lock_guard<std::mutex> lock(sdk_mutex_);
  bool ok = true;
  const bool apply_left_tool = left_arm_control_enabled_ && left_cfg_.has_tool_params;
  const bool apply_right_tool = right_arm_control_enabled_ && right_cfg_.has_tool_params;
  if (apply_left_tool || apply_right_tool) {
    ok = OnClearSet() && ok;
    if (apply_left_tool) {
      ok = OnSetTool_A(left_cfg_.tool_kine.data(), left_cfg_.tool_dyn.data()) && ok;
      RCLCPP_INFO(this->get_logger(), "已下发左臂 (Arm A) 工具动力学参数: mass=%.3f kg",
                  left_cfg_.tool_dyn[0]);
    }
    if (apply_right_tool) {
      ok = OnSetTool_B(right_cfg_.tool_kine.data(), right_cfg_.tool_dyn.data()) && ok;
      RCLCPP_INFO(this->get_logger(), "已下发右臂 (Arm B) 工具动力学参数: mass=%.3f kg",
                  right_cfg_.tool_dyn[0]);
    }
    ok = OnSetSend() && ok;
    sleep_ms(200);
  }
  ok = OnClearSet() && ok;
  if (hw_control_mode_ == "impedance") {
    double k[7] = {8.0, 8.0, 7.0, 6.0, 4.0, 3.0, 2.0};
    double d[7] = {0.25, 0.25, 0.25, 0.20, 0.15, 0.12, 0.10};
#ifdef HC_TJ_MARVIN_SDK_100343
    if (left_arm_control_enabled_) {
      ok = OnSetJointLmt_A(joint_vel_ratio_, joint_acc_ratio_) && ok;
      ok = OnSetJointKD_A(k, d) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetJointLmt_B(joint_vel_ratio_, joint_acc_ratio_) && ok;
      ok = OnSetJointKD_B(k, d) && ok;
    }
    ok = OnSetSend() && ok;
    sleep_ms(200);
    ok = OnClearSet() && ok;
    if (left_arm_control_enabled_) {
      ok = OnSetTargetState_A(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_A(ARM_IMP_JOINT) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetTargetState_B(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_B(ARM_IMP_JOINT) && ok;
    }
    RCLCPP_INFO(this->get_logger(), "已提交启用机械臂的关节阻抗模式 (100343 两步切换)，速度/加速度 %d%%",
                joint_vel_ratio_);
#else
    if (left_arm_control_enabled_) {
      ok = OnSetTargetState_A(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_A(ARM_IMP_JOINT) && ok;
      ok = OnSetJointKD_A(k, d) && ok;
      ok = OnSetJointLmt_A(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetTargetState_B(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_B(ARM_IMP_JOINT) && ok;
      ok = OnSetJointKD_B(k, d) && ok;
      ok = OnSetJointLmt_B(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    RCLCPP_INFO(this->get_logger(), "已提交启用机械臂的关节阻抗模式，速度/加速度 %d%%",
                joint_vel_ratio_);
#endif
  } else {
    if (left_arm_control_enabled_) {
      ok = OnSetTargetState_A(ARM_STATE_POSITION) && ok;
      ok = OnSetJointLmt_A(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetTargetState_B(ARM_STATE_POSITION) && ok;
      ok = OnSetJointLmt_B(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    RCLCPP_INFO(this->get_logger(), "已提交启用机械臂的位置跟随模式，速度/加速度 %d%%",
                joint_vel_ratio_);
  }
  ok = OnSetSend() && ok;
  return ok;
}

bool HcTjMarvinBridgeNode::verify_control_mode() {
  const bool impedance = hw_control_mode_ == "impedance";
  const int expected_state = impedance ? ARM_STATE_TORQ : ARM_STATE_POSITION;
  for (int attempt = 0; attempt < kArmModeVerifyAttempts; ++attempt) {
    DCSS dcss{};
    {
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      OnGetBuf(&dcss);
    }
    const bool arm_a_ok = !left_arm_control_enabled_ ||
        (dcss.m_State[0].m_ERRCode == 0 &&
         dcss.m_State[0].m_CurState == expected_state &&
         (!impedance || dcss.m_In[0].m_ImpType == ARM_IMP_JOINT));
    const bool arm_b_ok = !right_arm_control_enabled_ ||
        (dcss.m_State[1].m_ERRCode == 0 &&
         dcss.m_State[1].m_CurState == expected_state &&
         (!impedance || dcss.m_In[1].m_ImpType == ARM_IMP_JOINT));
    if (arm_a_ok && arm_b_ok) {
      RCLCPP_INFO(this->get_logger(), "启用机械臂的%s反馈验证通过（State=%d%s）",
                  impedance ? "关节阻抗模式" : "位置模式", expected_state,
                  impedance ? ", ImpType=1" : "");
      return true;
    }
    sleep_ms(kArmModeVerifyIntervalMs);
  }

  MarvinFeedback mode_fb{};
  auto& dcss = mode_fb.state;
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (OnGetBuf(&dcss)) {
      update_arm_diag_snapshot(mode_fb);
    }
  }
  RCLCPP_ERROR(this->get_logger(),
               "控制模式验证失败：A(ERR=%d, State=%d, ImpType=%d)，"
               "B(ERR=%d, State=%d, ImpType=%d)，期望 State=%d%s",
               dcss.m_State[0].m_ERRCode, dcss.m_State[0].m_CurState,
               dcss.m_In[0].m_ImpType, dcss.m_State[1].m_ERRCode,
               dcss.m_State[1].m_CurState, dcss.m_In[1].m_ImpType,
               expected_state, impedance ? ", ImpType=1" : "");
  return false;
}

void HcTjMarvinBridgeNode::publish_hardware_ready(bool ready) {
  hardware_ready_.store(ready);
  if (!hardware_ready_pub_) {
    return;
  }
  std_msgs::msg::Bool msg;
  msg.data = ready;
  hardware_ready_pub_->publish(msg);
}

void HcTjMarvinBridgeNode::setup_ros_interfaces() {
  const std::string joint_states_topic =
      this->declare_parameter<std::string>("joint_states_topic", "/observation/joint_states");
  const std::string ee_poses_topic =
      this->declare_parameter<std::string>("ee_poses_topic", "/observation/ee_poses");
  const std::string ee_wrench_topic =
      this->declare_parameter<std::string>("ee_wrench_topic", "/observation/ee_wrenches");
  const std::string default_cmd_topic =
      smoother_cfg_.enabled ? smoother_cfg_.input_topic : "/control/joint_cmd";
  joint_cmd_topic_ =
      this->declare_parameter<std::string>("joint_cmd_topic", default_cmd_topic);
  const std::string hardware_ready_topic =
      this->declare_parameter<std::string>("hardware_ready_topic", "/status/hardware/ready");
  const std::string emergency_stop_topic =
      this->declare_parameter<std::string>("emergency_stop_topic", "/control/emergency_stop");
  const std::string base_command_topic =
      this->declare_parameter<std::string>("base_command_topic", "/action/base/command");
  const std::string drag_command_topic =
      this->declare_parameter<std::string>("drag_command_topic", "/control/arms/drag");
  const std::string clear_errors_topic =
      this->declare_parameter<std::string>("clear_errors_topic", "/control/arms/clear_errors");
  const std::string drag_status_topic =
      this->declare_parameter<std::string>("drag_status_topic", "/status/arms/drag");

  joint_state_pub_ =
      this->create_publisher<sensor_msgs::msg::JointState>(joint_states_topic, 10);
  ee_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
      ee_poses_topic, 10);
  ee_wrench_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      ee_wrench_topic, 10);
  joint_cmd_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_cmd_topic_, rclcpp::QoS(smoother_cfg_.enabled ? 4 : 1).reliable(),
      std::bind(&HcTjMarvinBridgeNode::joint_cmd_callback, this, std::placeholders::_1));
  if (smoother_cfg_.enabled) {
    RCLCPP_INFO(
        this->get_logger(),
        "C++ 100Hz 内置关节平滑器已启用: input=%s, tau=%.3fs, v_max=%.2frad/s, "
        "a_max=%.2frad/s^2, hold=%.2fs, stop=%.2fs",
        joint_cmd_topic_.c_str(), smoother_cfg_.limits.time_constant,
        smoother_cfg_.limits.max_velocity, smoother_cfg_.limits.max_acceleration,
        smoother_cfg_.input_timeout, smoother_cfg_.input_stop_timeout);
  }
  reset_service_ = this->create_service<std_srvs::srv::Trigger>(
      "reset_robot",
      std::bind(&HcTjMarvinBridgeNode::reset_service_callback, this, std::placeholders::_1,
                std::placeholders::_2));
  rclcpp::QoS ready_qos(rclcpp::KeepLast(1));
  ready_qos.reliable();
  ready_qos.transient_local();
  enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/control/hardware/enabled", rclcpp::QoS(10).reliable(),
      std::bind(&HcTjMarvinBridgeNode::enable_callback, this, std::placeholders::_1));
  emergency_stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      emergency_stop_topic, rclcpp::QoS(10).reliable(),
      std::bind(&HcTjMarvinBridgeNode::emergency_stop_callback, this, std::placeholders::_1));
  emergency_stop_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      emergency_stop_topic, rclcpp::QoS(10).reliable());
  base_stop_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      base_command_topic, 10);
  hardware_ready_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      hardware_ready_topic, ready_qos);
  drag_cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
      drag_command_topic, rclcpp::QoS(10).reliable(),
      std::bind(&HcTjMarvinBridgeNode::drag_command_callback, this, std::placeholders::_1));
  clear_err_cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
      clear_errors_topic, rclcpp::QoS(10).reliable(),
      std::bind(&HcTjMarvinBridgeNode::clear_errors_callback, this, std::placeholders::_1));
  drag_status_pub_ = this->create_publisher<std_msgs::msg::String>(
      drag_status_topic, rclcpp::QoS(10));
  publish_hardware_ready(false);
}

bool HcTjMarvinBridgeNode::feedback_live() {
  std::vector<double> waist;
  return feedback_ok_ && !waist_io_fault_.load() &&
         Clock::now() - last_feedback_ < std::chrono::milliseconds(500) &&
         waist_feedback(waist);
}

void HcTjMarvinBridgeNode::block_control(const char* reason, bool broadcast) {
  const bool rising = !stopped_;
  if (homing_) home_failed_ = true;
  homing_ = false;
  stopped_ = true;
  enabled_ = false;
  force_exit_all_drag();
  clear_smoother_stream();
  publish_hardware_ready(false);
  if (!rising) return;
  RCLCPP_ERROR(this->get_logger(), "停止控制，清除旧目标，需重新授权：%s", reason);
  if (broadcast) {
    std_msgs::msg::Bool stop;
    stop.data = true;
    emergency_stop_pub_->publish(stop);
    std_msgs::msg::Float64MultiArray zero;
    zero.data = {0., 0., 0.};
    base_stop_pub_->publish(zero);
  }
}

void HcTjMarvinBridgeNode::emergency_stop_callback(const std_msgs::msg::Bool::SharedPtr msg) {
  if (msg->data) {
    block_control("软件急停", false);
  } else if (stopped_) {
    // 不能用软件解除覆盖仍有效的物理错误，也不能预先排队解除。
    if (!feedback_live()) return;
    stopped_ = false;
    command_cutoff_ns_ = this->now().nanoseconds();
    smoother_last_target_stamp_ns_ = command_cutoff_ns_;
    clear_smoother_stream();
  }
}

void HcTjMarvinBridgeNode::enable_callback(const std_msgs::msg::Bool::SharedPtr msg) {
  if (!msg->data) {
    disable_seen_ = true;
    enabled_ = false;
    for (auto& arm : drag_) {
      if (arm.desired != 0) {
        arm.desired = 0;
        arm.retry_after = {};
      }
    }
    if (!homing_) clear_smoother_stream();
    return;
  }
  disable_seen_ = false;
  if (homing_) {
    block_control("回零期间收到普通控制授权", true);
    return;
  }
  // 两个 Bool 话题可乱序到达，解停与使能须同时满足才放行新目标。
  enabled_ = feedback_live() && !home_failed_;
  command_cutoff_ns_ = this->now().nanoseconds();
  smoother_last_target_stamp_ns_ = command_cutoff_ns_;
  clear_smoother_stream();
}

void HcTjMarvinBridgeNode::publish_end_effector_feedback(
    const std::array<std::array<double, 7>, 2>& joint_positions_deg,
    const std::array<std::array<double, 6>, 2>& cartesian_wrenches) {
  const auto stamp = this->now();

  if (kinematics_ready_) {
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = stamp;
    // PoseArray 顺序对应 controller_v2.yml: 右臂、左臂。每个位姿均相对
    // 厂商 SDK 中对应机械臂的基坐标系。
    poses.header.frame_id = "marvin_arm_base";
    poses.poses.reserve(2);

    for (const ArmSideConfig* cfg : {&right_cfg_, &left_cfg_}) {
      const int arm = sdk_arm_index(cfg->sdk_arm);
      FX_DOUBLE joints[7]{};
      for (size_t i = 0; i < 7; ++i) {
        joints[i] = joint_positions_deg[static_cast<size_t>(arm)][i];
      }
      Matrix4 matrix{};
      if (FX_Robot_Kine_FK(arm, joints, matrix) != FX_TRUE) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "SDK %c 臂正运动学计算失败", cfg->sdk_arm);
        return;
      }
      poses.poses.push_back(matrix_to_pose(matrix));
    }
    ee_pose_pub_->publish(poses);
  }

  std_msgs::msg::Float64MultiArray wrenches;
  wrenches.layout.dim.resize(2);
  wrenches.layout.dim[0].label = "arms:right,left";
  wrenches.layout.dim[0].size = 2;
  wrenches.layout.dim[0].stride = 12;
  wrenches.layout.dim[1].label = "wrench:Fx,Fy,Fz,Mx,My,Mz";
  wrenches.layout.dim[1].size = 6;
  wrenches.layout.dim[1].stride = 6;
  wrenches.data.reserve(12);
  for (const ArmSideConfig* cfg : {&right_cfg_, &left_cfg_}) {
    const int arm = sdk_arm_index(cfg->sdk_arm);
    for (size_t i = 0; i < 6; ++i) {
      wrenches.data.push_back(
          cartesian_wrenches[static_cast<size_t>(arm)][i]);
    }
  }
  ee_wrench_pub_->publish(wrenches);
}

void HcTjMarvinBridgeNode::publish_joint_states() {
  MarvinFeedback feedback;
  auto& dcss = feedback.state;
  std::array<std::array<double, 7>, 2> joint_positions_deg{};
  std::array<std::array<double, 6>, 2> cartesian_wrenches{};
  const auto now = Clock::now();
  bool drag_changed = false;
  if (connect_arms_) {
    const bool got_buf = robot_connected_ && OnGetBuf(&dcss);
    if (got_buf) {
      update_arm_diag_snapshot(feedback);
      drag_changed = observe_drag_feedback(feedback);
    }
    if (!got_buf ||
        !arm_status_ok(dcss, left_arm_control_enabled_, right_arm_control_enabled_, hw_control_mode_)) {
      const bool was_ok = feedback_ok_;
      feedback_ok_ = false;
      block_control("机械臂急停、故障、模式错误或无有效反馈", true);
      publish_drag_status(was_ok || drag_changed);
      return;
    }
    for (int arm = 0; arm < 2; ++arm) {
      const auto& out = dcss.m_Out[arm];
      if (arm_serial_[arm] != out.m_OutFrameSerial) {
        arm_serial_[arm] = out.m_OutFrameSerial;
        arm_advanced_[arm] = now;
      }
      if (now - arm_advanced_[arm] >= std::chrono::milliseconds(500)) {
        feedback_ok_ = false;
        block_control("机械臂输出帧序号停更", true);
        return;
      }
      for (size_t i = 0; i < 7; ++i) joint_positions_deg[arm][i] = out.m_FB_Joint_Pos[i];
      for (size_t i = 0; i < 6; ++i) cartesian_wrenches[arm][i] = out.m_EST_Cart_FN[i];
    }
  }

  std::vector<double> waist_values;
  if (waist_io_fault_.exchange(false) || !waist_feedback(waist_values)) {
    if (feedback_ok_ || homing_) block_control("腰部通信失败或反馈过期", true);
    else publish_hardware_ready(false);  // 首次等待反馈期间不触发急停
    feedback_ok_ = false;
    return;
  }
  if (feedback_ok_ && now - last_feedback_ >= std::chrono::milliseconds(500)) {
    block_control("控制状态回调超时", true);
  }
  last_feedback_ = now;
  feedback_ok_ = true;
  if (connect_arms_) publish_end_effector_feedback(joint_positions_deg, cartesian_wrenches);

  sensor_msgs::msg::JointState msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = "base_link";
  msg.name = published_joint_names_;
  const size_t n = published_joint_names_.size();
  const size_t arm_count = arm_joint_count_;
  msg.position.resize(n, 0.0);
  msg.velocity.resize(n, 0.0);
  msg.effort.resize(n, 0.0);

  const size_t expected_waist_count = n - std::min(n, arm_count);
  if (waist_values.size() != expected_waist_count) {
    RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "joint_states 发布列表不一致：期望 %zu 个腰部值，实际 %zu 个；本帧丢弃",
        expected_waist_count, waist_values.size());
    block_control("关节列表不匹配", true);
    return;
  }

  for (size_t i = 0; i < n; ++i) {
    if (i >= arm_count) {
      msg.position[i] = waist_values[i - arm_count];
      continue;
    }
    const auto it = joint_name_map_.find(all_joint_names_[i]);
    if (it == joint_name_map_.end()) {
      continue;
    }
    const bool is_left = it->second.first == "left";
    const int idx = it->second.second;
    if (idx < 0 || idx >= 7) {
      continue;
    }
    const auto& out = is_left ? dcss.m_Out[0] : dcss.m_Out[1];
    msg.position[i] = out.m_FB_Joint_Pos[idx] * kDeg2Rad;
    msg.velocity[i] = out.m_FB_Joint_Vel[idx] * kDeg2Rad;
    msg.effort[i] = out.m_EST_Joint_Force[idx];
  }

  joint_state_pub_->publish(msg);
  const bool dragging = arm_drag_active(0) || arm_drag_active(1);
  if (homing_ && dragging) {
    block_control("回零期间检测到拖拽模式", true);
    return;
  }
  const bool any_control_enabled =
      left_arm_control_enabled_ || right_arm_control_enabled_ || waist_control_enabled_;
  if (auto_home_on_start_ && !auto_home_started_ && any_control_enabled && !dragging &&
      !stopped_ && !homing_ && !home_failed_ &&
      (!waist_control_enabled_ || !waist_cfg_.rest_j_pos_deg.empty())) {
    auto_home_started_ = true;
    cancel_waist();
    homing_ = true;
    home_started_ = false;
    publish_hardware_ready(false);
    RCLCPP_INFO(this->get_logger(), "启动后自动回零至 rest_j_pos");
  }
  if (homing_) step_home(joint_positions_deg, waist_values);
  const bool ready_now = !stopped_ && !homing_ && !home_failed_ && feedback_live();
  publish_hardware_ready(ready_now);
  const bool drag_write = reconcile_drag(feedback, now);
  if (smoother_cfg_.enabled && !drag_write) {
    step_command_smoother(feedback, msg, now);
  }
  publish_drag_status(drag_changed || drag_write);
}

}  // namespace hc_tj_marvin_bridge
