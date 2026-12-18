using namespace hc_tj_marvin_bridge;
using namespace std::chrono_literals;
using Joint = sensor_msgs::msg::JointState;
using Trigger = std_srvs::srv::Trigger;
#include "drag_scenarios.hpp"
int main(int argc, char** argv) {
  assert(argc==4);
  const std::string test=argv[2];
  if(test=="readonly" || test=="drag_readonly") rclcpp::params["enable_left_arm_control"]=false;
  HcTjMarvinBridgeNode n(argv[1]);
  const bool cpp = std::string(argv[3]) == "cpp";
  assert(n.smoother_cfg_.enabled == cpp);
  assert(n.joint_cmd_topic_ == (cpp ? "/action/joint_states" : "/control/joint_cmd"));
  if (test != "startup_auto_home") n.auto_home_on_start_ = false;
  n.waist_redis_=std::make_unique<sw::redis::Redis>();
  auto& db=*n.waist_redis_;
  const bool large=n.waist_cfg_.joints.size()==4;
  const std::string first=large?"body_flex_status":"waist_status";
  const std::string last=large?"body_twist_status":first;
  n.waist_cfg_.state_timeout_sec=0.05;
  n.waist_cfg_.cmd_timeout_sec=0.02;
  n.waist_cfg_.home_timeout_sec=0.04;
  n.reset_interpolation_steps_=1;
  n.reset_interpolation_ms_=1;
  auto update=[&](bool skip_last=false) {
    const int64_t now=n.now().nanoseconds();
    if(!skip_last || large)
      db.values[first]=nlohmann::json{{"timestamp",now},{"joint",{0.,45.,0.}}}.dump();
    if(large && !skip_last)
      db.values[last]=nlohmann::json{{"timestamp",now},{"joint",{0.}}}.dump();
  };
  auto tick=[&](){n.waist_poll_status(); n.publish_joint_states();};
  auto ready=[&](){return n.hardware_ready_pub_->sent.back().data;};
  auto signal=[](const std::string& topic, bool v) {
    auto msg=std::make_shared<std_msgs::msg::Bool>(); msg->data=v;
    assert(rclcpp::signals.count(topic)); rclcpp::signals.at(topic)(msg);
  };
  auto enable=[&](bool v){signal("/control/hardware/enabled",v);};
  auto stop=[&](bool v){signal("/control/emergency_stop",v);};
  auto reset=[&](){ auto result=std::make_shared<Trigger::Response>();
      n.reset_service_callback({},result);return result->success; };
  auto msg=std::make_shared<Joint>();
  msg->name=n.published_joint_names_;msg->position.resize(msg->name.size(),0.01);
  auto send=[&](){
    msg->header.stamp=n.now();
    n.joint_cmd_callback(msg);
    // The integrated smoother dispatches on the next 100 Hz feedback tick.
    if(n.smoother_cfg_.enabled) tick();
  };
  auto waist=[&](){
#ifdef X1_ONLY
    n.waist_send_servoj();
#else
    n.waist_send_command();
#endif
  };
  auto stopped=[&]() {
    if(!large) { assert(db.writes.empty());return; }
    assert(db.writes.size()>=2);
    for(const auto& write:db.writes)
      for(auto& v:write.second.at("params").at("joint_speed")) assert(v.get<double>()==0.);
  };
  if(test=="missing") {
    db.values[first]=R"({"joint":[0,45,0]})"; if(large)db.values[last]=R"({"joint":[0]})";
    tick();tick();assert(!ready());assert(n.joint_state_pub_->sent.empty());return 0;
  }
  if(test=="startup_auto_home") {
    n.auto_home_on_start_=true;
    for(int j=0;j<7;j++){
      feedback.m_Out[0].m_FB_Joint_Pos[j]=n.left_cfg_.rest_j_pos[j]*kRad2Deg;
      feedback.m_Out[1].m_FB_Joint_Pos[j]=n.right_cfg_.rest_j_pos[j]*kRad2Deg;
    }
    feedback.m_Out[0].m_FB_Joint_Pos[0]-=0.02;
    update();tick();
    assert(n.homing_ && n.auto_home_started_ && !ready());
    feedback.m_Out[0].m_FB_Joint_Pos[0]=n.left_cfg_.rest_j_pos[0]*kRad2Deg;
    feedback.m_Out[0].m_FB_Joint_Pos[6]=n.left_cfg_.rest_j_pos[6]*kRad2Deg-0.6;
    const auto& t=n.waist_cfg_.rest_j_pos_deg;
    for(int i=0;i<5;i++){
      std::this_thread::sleep_for(2ms);
      const int64_t now_ns=n.now().nanoseconds();
      if(large){
        db.values[first]=nlohmann::json{{"timestamp",now_ns},{"joint",{t[0],t[1],t[2]}}}.dump();
        db.values[last]=nlohmann::json{{"timestamp",now_ns},{"joint",{t[3]}}}.dump();
      } else {
        db.values[first]=nlohmann::json{{"timestamp",now_ns},{"joint",{t[0],t[1],t[2]}}}.dump();
      }
      tick();waist();
    }
    assert(ready() && !n.homing_ && arm_a>0 && arm_b>0);
    return 0;
  }
  update();tick();update();tick();
  assert(ready());assert(!n.joint_state_pub_->sent.empty());
  assert(n.joint_state_pub_->sent.back().position.size()==(large?18u:17u));
  if(test.rfind("drag_",0)==0) {
    if (test == "drag_homing_guard") {
      enable(true);
      feedback.m_In[0].m_DragSpType = 1;
      tick();
      enable(false);
      assert(!reset());
      feedback.m_In[0].m_DragSpType = 0;
      tick();
      assert(!reset());  // Pending measured pose anchor still excludes homing.
      return 0;
    }
    run_drag_case(test,n,[&](){update();tick();},send,enable,stop);
    return 0;
  }
  if(test=="startup"){send();waist();assert(!arm_a&&!arm_b&&db.writes.empty());return 0;}
  if(test=="physical"){
    feedback.m_State[0].m_ERRCode=ARM_ERR_Emcy;
    tick();assert(!ready());stop(false);tick();assert(!ready());
    feedback.m_State[0].m_ERRCode=0;
    tick();assert(!ready());stop(false);tick();assert(ready());
    send();assert(!arm_a&&!arm_b);return 0;
  }
  if(test=="fault"){
    feedback.m_State[1].m_ERRCode=6;
    tick();assert(!ready());feedback.m_State[1].m_ERRCode=0;
    tick();assert(!ready());stop(false);tick();assert(ready());return 0;
  }
  if(test=="clear_fault_recover"){
    feedback.m_State[1].m_ERRCode=2;feedback.m_State[1].m_CurState=ARM_STATE_ERROR;
    feedback.m_Out[1].m_FB_Joint_Pos[0]=12.5;
    tick();assert(!ready());
    auto fault_st=nlohmann::json::parse(n.drag_status_pub_->sent.back().data);
    assert(fault_st["any_fault"].get<bool>());
    assert(fault_st["right"]["err_code"].get<int>()==2);
    assert(fault_st["right"]["has_error"].get<bool>());
    auto req=std::make_shared<std_msgs::msg::String>();
    req->data=R"({"side":"right"})";
    n.clear_errors_callback(req);
    assert(clear_calls[0]==0 && clear_calls[1]==1);
    auto ok_st=nlohmann::json::parse(n.drag_status_pub_->sent.back().data);
    assert(ok_st["clear_seq"].get<uint64_t>()==1 && ok_st["clear_ok"].get<bool>());
    assert(!ok_st["any_fault"].get<bool>());
    assert(ok_st["right"]["cur_state"].get<int>()==ARM_STATE_TORQ);
    assert(arm_b>0);
    tick();assert(!ready());
    stop(false);tick();assert(ready());return 0;
  }
  if(test=="clear_fault_sticky_emcy"){
    feedback.m_State[1].m_ERRCode=ARM_ERR_Emcy;sticky_err[1]=true;
    tick();assert(!ready());
    auto req=std::make_shared<std_msgs::msg::String>();
    req->data=R"({"side":"both"})";
    n.clear_errors_callback(req);
    auto st=nlohmann::json::parse(n.drag_status_pub_->sent.back().data);
    assert(st["clear_seq"].get<uint64_t>()==1 && !st["clear_ok"].get<bool>());
    assert(st["any_fault"].get<bool>());
    stop(false);tick();assert(!ready());return 0;
  }
  if(test=="stale" || test=="channel"){
    const auto count=n.joint_state_pub_->sent.size();
    std::this_thread::sleep_for(61ms);if(test=="channel")update(true);
    tick();assert(!ready());assert(n.joint_state_pub_->sent.size()==count);return 0;
  }
  enable(true);
  if(test=="nan"){
    msg->position[0]=NAN;send();waist();assert(!arm_a&&!arm_b&&db.writes.empty());return 0;
  }
  if(test=="frozen_arm"){
    freeze_arm=true;tick();std::this_thread::sleep_for(520ms);update();tick();
    assert(!ready());return 0;
  }
  if(test.rfind("reset_",0)==0){
    assert(!reset());enable(false);
    if(test=="reset_success"){
      for(int j=0;j<7;j++){
        feedback.m_Out[0].m_FB_Joint_Pos[j]=n.left_cfg_.rest_j_pos[j]*kRad2Deg;
        feedback.m_Out[1].m_FB_Joint_Pos[j]=n.right_cfg_.rest_j_pos[j]*kRad2Deg;
      }
      const auto& t=n.waist_cfg_.rest_j_pos_deg;
      db.values[first]=nlohmann::json{{"timestamp",n.now().nanoseconds()},{"joint",{t[0],t[1],t[2]}}}.dump();
      tick();
    }
    assert(reset());assert(!ready());assert(!reset());
    tick();waist();
    int before=arm_a+arm_b;
    if(test=="reset_stop") stop(true);
    if(test=="reset_fault") feedback.m_State[1].m_ERRCode=5;
    if(test=="reset_timeout"){ std::this_thread::sleep_for(45ms);update(); }
    for(int i=0;i<5;i++){std::this_thread::sleep_for(2ms);tick();waist();}
    if(test=="reset_success"){assert(ready());return 0;}
    feedback.m_State[1].m_ERRCode=0;update();tick();stop(false);tick();
    assert(!ready());assert(before==arm_a+arm_b);return 0;
  }
  if(test=="failed_send"){send_ok=false;send();tick();assert(!ready());return 0;}
  send();waist();
  assert(arm_b==1 && arm_a==(test=="readonly"?0:1));
  assert(!db.writes.empty());db.writes.clear();
  if(test=="readonly")return 0;
  if(test=="enable"){enable(false);send();waist();assert(arm_a==1);stopped();return 0;}
  if(test=="stop"){
    stop(true);tick();assert(!ready());send();waist();stopped();
    stop(false);tick();assert(ready());send();assert(arm_a==1);return 0;
  }
  if(test=="target_loss"){msg->name.resize(14);msg->position.resize(14);send();assert(arm_b==2);}
  if(test=="timeout")std::this_thread::sleep_for(25ms);
  waist();stopped();
}
