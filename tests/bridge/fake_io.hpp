#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#define RCLCPP_INFO(...)
#define RCLCPP_WARN(...)
#define RCLCPP_ERROR(...)
#define RCLCPP_ERROR_THROTTLE(...)
#define RCLCPP_WARN_THROTTLE(...)
#define RCLCPP_INFO_THROTTLE(...)
#define MSG(t) using SharedPtr = std::shared_ptr<t>
struct Header { std::string frame_id; int64_t stamp{}; };
namespace std_msgs::msg {
struct String { MSG(String); std::string data; };
struct Bool { MSG(Bool); bool data{}; };
struct Float64MultiArray {
  MSG(Float64MultiArray);
  struct Dim { std::string label; int size, stride; };
  struct { std::vector<Dim> dim; } layout;
  std::vector<double> data;
};
}
namespace sensor_msgs::msg {
struct JointState {
  MSG(JointState); Header header;
  std::vector<std::string> name;
  std::vector<double> position, velocity, effort;
};
}
namespace geometry_msgs::msg {
struct Pose { struct { double x,y,z,w; } position, orientation; };
struct PoseArray { Header header; std::vector<Pose> poses; };
}
namespace std_srvs::srv {
struct Trigger { struct Request { MSG(Request); };
  struct Response { MSG(Response); bool success{}; std::string message; }; };
}
namespace ament_index_cpp { std::string get_package_share_directory(std::string) { return "."; } }
namespace rclcpp {
inline bool ok() { return true; }
struct KeepLast { explicit KeepLast(int) {} };
struct QoS { template<class T> QoS(T) {} QoS& reliable() { return *this; }
  QoS& transient_local() { return *this; } };
template<class T> struct Publisher {
  MSG(Publisher); std::vector<T> sent;
  void publish(const T& t) { sent.push_back(t); }
};
template<class T> struct Service { MSG(Service); };
template<class T> struct Subscription { MSG(Subscription); };
struct TimerBase { MSG(TimerBase); void cancel() {} };
using Bool = std_msgs::msg::Bool;
std::map<std::string,std::function<void(Bool::SharedPtr)>> signals;
std::map<std::string,bool> params;
struct Time { int64_t value; Time(int64_t n):value(n){} int64_t nanoseconds()const{return value;}
              operator int64_t() const {return value;} };
struct Node {
  Node(const char*){} virtual ~Node()=default;
  template<class T> T declare_parameter(std::string k,T v) {
    if constexpr (std::is_same_v<T,bool>) if(params.count(k)) return params[k];
    return v;
  }
  struct Parameter { std::string as_string(){return "";} };
  Parameter get_parameter(std::string){return {};}
  size_t count_publishers(const std::string&) const { return 1; }
  Time now(){return Time(std::chrono::system_clock::now().time_since_epoch().count());}
  template<class T> auto create_publisher(std::string, QoS){return std::make_shared<Publisher<T>>();}
  template<class T,class F> auto create_subscription(std::string topic, QoS, F f){
    if constexpr(std::is_same_v<T,Bool>) signals[topic]=f;
    return std::make_shared<Subscription<T>>();
  }
  template<class T,class F> auto create_service(std::string,F){return std::make_shared<Service<T>>();}
  template<class T,class F> auto create_wall_timer(T,F){return std::make_shared<TimerBase>();}
};
}
namespace sw::redis {
struct ConnectionOptions { std::string host; int port; std::chrono::milliseconds socket_timeout,connect_timeout; };
struct Redis {
  explicit Redis(ConnectionOptions={}){}
  std::map<std::string,std::string> values;
  std::vector<std::pair<std::string,nlohmann::json>> writes;
  void ping(){}
  std::optional<std::string> get(std::string k) {if(!values.count(k)) return {};return values[k];}
  void set(std::string k,std::string v){writes.emplace_back(k,nlohmann::json::parse(v));}
};
}
using FX_INT32L = int;
using FX_DOUBLE = double;
using Matrix4 = double[4][4];
enum {FX_TRUE=1, ARM_STATE_IDLE=0, ARM_STATE_POSITION=1, ARM_STATE_TORQ=3, ARM_STATE_ERROR=100, ARM_IMP_JOINT=1, ARM_ERR_Emcy=13};
struct DCSS {
  struct {int m_ERRCode{},m_CurState{ARM_STATE_TORQ};} m_State[2];
  struct {int m_ImpType{1},m_DragSpType{};} m_In[2];
  struct {int m_OutFrameSerial{1},m_TipDI{}; double m_FB_Joint_Pos[7]{},m_FB_Joint_Vel[7]{},
      m_EST_Joint_Force[7]{},m_EST_Cart_FN[6]{};} m_Out[2];
} feedback;
bool freeze_arm=false, send_ok=true;
int arm_a=0,arm_b=0;
bool OnGetBuf(DCSS* out) {
  if(!freeze_arm) for(auto& x:feedback.m_Out) ++x.m_OutFrameSerial;
  *out=feedback;return true;
}
// Record only committed SDK packets. The fake firmware acknowledges transitions
// only when a scenario advances feedback.m_In, independently of OnSetSend().
struct Packet {
  std::array<std::optional<int>, 2> drag{};
  std::array<std::optional<std::array<double, 7>>, 2> position{};
} staging;
std::vector<Packet> sent;
bool clear_ok=true, stage_ok=true;
bool sticky_err[2]{false, false};
int clear_calls[2]{0, 0};
bool OnClearSet() {
  if (!clear_ok) return false;
  staging = {};
  return true;
}
bool OnClearErr_A() {
  ++clear_calls[0];
  if (!sticky_err[0]) {
    feedback.m_State[0].m_ERRCode = 0;
    if (feedback.m_State[0].m_CurState == ARM_STATE_ERROR) feedback.m_State[0].m_CurState = ARM_STATE_IDLE;
  }
  return true;
}
bool OnClearErr_B() {
  ++clear_calls[1];
  if (!sticky_err[1]) {
    feedback.m_State[1].m_ERRCode = 0;
    if (feedback.m_State[1].m_CurState == ARM_STATE_ERROR) feedback.m_State[1].m_CurState = ARM_STATE_IDLE;
  }
  return true;
}
bool OnSetTargetState_A(int st) {
  if (!sticky_err[0] && feedback.m_State[0].m_ERRCode == 0) feedback.m_State[0].m_CurState = st;
  return true;
}
bool OnSetTargetState_B(int st) {
  if (!sticky_err[1] && feedback.m_State[1].m_ERRCode == 0) feedback.m_State[1].m_CurState = st;
  return true;
}
bool OnSetImpType_A(int t) { feedback.m_In[0].m_ImpType = t; return true; }
bool OnSetImpType_B(int t) { feedback.m_In[1].m_ImpType = t; return true; }
bool OnSetDragSpace_A(int mode){staging.drag[0]=mode;return stage_ok;}
bool OnSetDragSpace_B(int mode){staging.drag[1]=mode;return stage_ok;}
bool set_position(size_t side, double* q) {
  auto& dst = staging.position[side].emplace();
  std::copy_n(q, 7, dst.begin());
  return stage_ok;
}
bool OnSetJointCmdPos_A(double* q){++arm_a;return set_position(0,q);}
bool OnSetJointCmdPos_B(double* q){++arm_b;return set_position(1,q);}
bool OnSetSend(){
  if(!send_ok) return false;
  assert(!(staging.drag[0] || staging.drag[1]) ||
         !(staging.position[0] || staging.position[1]));
  sent.push_back(staging);
  return true;
}
#define FAKE(name) bool name(...){return true;}
FAKE(LOADMvCfg) FAKE(FX_Robot_Init_Type) FAKE(FX_Robot_Init_Kine)
FAKE(FX_Robot_Init_Lmt) FAKE(FX_Robot_Tool_Rmv) FAKE(FX_LOG_SWITCH) FAKE(FX_Robot_Kine_FK)
FAKE(OnLocalLogOff) FAKE(OnLinkTo) FAKE(OnRelease)
FAKE(OnSetTool_A) FAKE(OnSetTool_B)
FAKE(OnSetJointLmt_A) FAKE(OnSetJointLmt_B) FAKE(OnSetJointKD_A) FAKE(OnSetJointKD_B)
