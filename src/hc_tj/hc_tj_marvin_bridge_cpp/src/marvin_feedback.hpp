#pragma once

#include <cmath>
#include <string>

#include "MarvinSDK.h"

namespace hc_tj_marvin_bridge {

// One validated SDK sample per feedback cycle, shared by drag and joint control.
struct MarvinFeedback {
  DCSS state{};
};

inline bool arm_status_ok(const DCSS& dcss, bool left, bool right, const std::string& mode,
                          bool check_mode = true) {
  for (int a = 0; a < 2; ++a) {
    const auto& status = dcss.m_State[a];
    if (status.m_ERRCode == ARM_ERR_Emcy) return false;  // 只读侧物理急停也必须联动
    for (int j = 0; j < 7; ++j) {
      if (!std::isfinite(dcss.m_Out[a].m_FB_Joint_Pos[j])) return false;
    }
    if (!(a == 0 ? left : right)) continue;
    if (status.m_ERRCode != 0 || status.m_CurState == 100) return false;
    if (!check_mode) continue;
    const bool impedance = mode == "impedance";
    if (status.m_CurState != (impedance ? ARM_STATE_TORQ : ARM_STATE_POSITION) ||
        (impedance && dcss.m_In[a].m_ImpType != ARM_IMP_JOINT)) return false;
  }
  return true;
}

}  // namespace hc_tj_marvin_bridge
