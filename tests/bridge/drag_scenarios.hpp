// Exercise real callbacks against independently advanced SDK input and output.
void run_drag_case(const std::string& test, HcTjMarvinBridgeNode& n,
                   const std::function<void()>& tick,
                   const std::function<void()>& send,
                   const std::function<void(bool)>& enable,
                   const std::function<void(bool)>& stop) {
  auto request = [&](const std::string& json) {
    auto msg = std::make_shared<std_msgs::msg::String>();
    msg->data = json;
    n.drag_command_callback(msg);
  };
  auto retry = [&]() {
    std::this_thread::sleep_for(55ms);
    tick();
  };
  auto status = [&]() {
    return nlohmann::json::parse(n.drag_status_pub_->sent.back().data);
  };
  const char* enter = R"({"left":true,"mode":1})";
  const char* leave = R"({"left":false,"mode":1})";
  auto& left = feedback.m_Out[0];
  auto& right = feedback.m_Out[1];
  auto& left_mode = feedback.m_In[0].m_DragSpType;
  auto& right_mode = feedback.m_In[1].m_DragSpType;
  sent.clear();

  if (test == "drag_denied") {
    request(enter);
    assert(sent.empty() && !n.arm_drag_active(0));
    enable(true);
    retry();
    assert(sent.empty());
    return;
  }
  enable(true);
  if (test == "drag_async_enter") {
    // Firmware enters drag after the last feedback tick and before the next
    // position request. The direct (external smoother) path must observe it too.
    left_mode = 1;
    send();
    for (const auto& p : sent) assert(!p.position[0]);
    assert(n.arm_drag_active(0));
    return;
  }
  if (test == "drag_not_ready") {
    n.publish_hardware_ready(false);
    request(enter);
    assert(sent.empty() && !n.arm_drag_active(0));
    return;
  }
  if (test == "drag_readonly") {
    request(enter);
    assert(sent.empty() && !n.arm_drag_active(0));
    request(R"({"both":true})");
    assert(sent.size() == 1 && !sent.back().drag[0] && sent.back().drag[1] == 1);
    return;
  }
  if (test == "drag_invalid") {
    for (auto raw : {"bad", "[]", "{}", R"({"left":true,"mode":0})",
                     R"({"left":true,"mode":"1"})", R"({"left":true,"right":1})"}) {
      request(raw);
      assert(sent.empty() && !n.arm_drag_active(0));
    }
    return;
  }
  if (test == "drag_button") {
    left.m_TipDI = 1;
    request(enter);
    assert(sent.empty() && !n.arm_drag_active(0));
    return;
  }
  if (test == "drag_velocity") {
    for (double velocity : {16., -16., double(NAN), double(INFINITY)}) {
      left.m_FB_Joint_Vel[6] = velocity;
      request(enter);
      assert(sent.empty() && !n.arm_drag_active(0));
      assert(!status()["left"]["stationary"].get<bool>());
    }
    return;
  }
  if (test == "drag_cross_guard") {
    // An eligible exit on one side never authorizes the other side's exit.
    left_mode = right_mode = 1;
    right.m_TipDI = 1;
    tick();
    assert(sent.size() == 1 && sent.back().drag[0] == 0 && !sent.back().drag[1]);
    left_mode = 0;
    right.m_TipDI = 0;
    right.m_FB_Joint_Vel[1] = NAN;
    retry();
    for (const auto& p : sent) assert(!p.drag[1]);
    return;
  }
  if (test == "drag_retry_guard") {
    clear_ok = false;
    request(enter);
    assert(sent.empty() && n.arm_drag_active(0));
    clear_ok = true;
    left.m_FB_Joint_Vel[3] = 20.;
    retry();
    assert(sent.empty());
    left.m_FB_Joint_Vel[3] = NAN;
    retry();
    assert(sent.empty());
    left.m_FB_Joint_Vel[3] = 0.;
    left.m_TipDI = 1;
    retry();
    assert(sent.empty());
    left.m_TipDI = 0;
    retry();
    assert(sent.size() == 1 && sent.back().drag[0] == 1);
    return;
  }
  if (test == "drag_disable_retry") {
    clear_ok = false;
    request(enter);
    enable(false);
    clear_ok = true;
    retry();
    enable(true);
    retry();
    for (const auto& p : sent) assert(p.drag[0] != 1 && !p.position[0]);
    assert(!n.arm_drag_active(0));
    return;
  }
  if (test == "drag_stage_failed" || test == "drag_send_failed") {
    stage_ok = test != "drag_stage_failed";
    send_ok = test != "drag_send_failed";
    request(enter);
    assert(n.stopped_ && !n.hardware_ready_.load());
    for (const auto& p : sent) assert(p.drag[0] != 1);
    return;
  }

  request(enter);
  assert(sent.size() == 1 && sent.back().drag[0] == 1 && !sent.back().drag[1]);
  left_mode = 1;
  tick();
  assert(n.arm_drag_active(0));
  sent.clear();
  if (test == "drag_exit_guard") {
    left.m_TipDI = 1;
    request(leave);
    left.m_TipDI = 0;
    left.m_FB_Joint_Vel[0] = 17.;
    request(leave);
    assert(sent.empty());
    send();
    assert(sent.size() == 1 && !sent.back().position[0] && sent.back().position[1]);
    return;
  }
  if (test == "drag_estop") {
    stop(true);
    assert(!sent.empty() && sent.back().drag[0] == 0 && !sent.back().drag[1]);
    left_mode = 0;
    tick();
    request(enter);
    for (const auto& p : sent) assert(!p.position[0] && p.drag[0] != 1);
    return;
  }
  if (test == "drag_disable") {
    enable(false);
    retry();
    assert(!sent.empty() && sent.back().drag[0] == 0 && !sent.back().drag[1]);
    left_mode = 0;
    tick();
    for (const auto& p : sent) assert(!p.position[0] && p.drag[0] != 1);
    return;
  }
  request(leave);
  assert(sent.size() == 1 && sent.back().drag[0] == 0);
  sent.clear();
  left_mode = 0;
  left.m_FB_Joint_Pos[1] = 8.;
  if (test == "drag_anchor_failed" || test == "drag_anchor_send_failed") {
    stage_ok = test != "drag_anchor_failed";
    send_ok = test != "drag_anchor_send_failed";
    tick();
    assert(n.stopped_ && !n.hardware_ready_.load() && n.arm_drag_active(0));
    assert(sent.empty());
    stage_ok = send_ok = true;
    stop(false);
    tick();
    assert(sent.empty());
    enable(true);
    tick();
  } else if (test == "drag_anchor_busy") {
    clear_ok = false;
    tick();
    assert(n.arm_drag_active(0));
    send();
    clear_ok = true;
    left.m_FB_Joint_Pos[1] = 9.;
    tick();
  } else if (test == "drag_anchor_guard") {
    left.m_TipDI = 1;
    tick();
    assert(n.arm_drag_active(0) && sent.empty());
    left.m_TipDI = 0;
    left.m_FB_Joint_Vel[2] = NAN;
    tick();
    assert(n.arm_drag_active(0) && sent.empty());
    left.m_FB_Joint_Vel[2] = 0.;
    tick();
  } else {
    assert(test == "drag_anchor_and_other");
    right_mode = 1;
    retry();
    tick();
    assert(std::any_of(sent.begin(), sent.end(), [](const Packet& p) {return p.drag[1] == 0;}));
  }
  assert(!n.arm_drag_active(0));
  const auto anchored = std::find_if(sent.begin(), sent.end(),
                                     [](const Packet& p) {return p.position[0].has_value();});
  assert(anchored != sent.end());
  assert(anchored->position[0].value()[1] == left.m_FB_Joint_Pos[1]);
  assert(!anchored->position[1] && !anchored->drag[0] && !anchored->drag[1]);
  sent.clear();
  tick();
  for (const auto& p : sent) assert(!p.position[0]);  // Never replay a pre-anchor target.
}
