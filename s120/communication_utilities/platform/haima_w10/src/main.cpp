#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <unordered_map>

#include "command_server.hpp"
#include "ecu_interface_canet.hpp"
#include "mw_interface.hpp"
#include "stopper.hpp"
#include "haima_w10.h"

namespace {

// W10: 5 x 20ms + body 100ms(vcan用20ms)；收超时统一取 10 倍周期。
constexpr int kControlCycleMs = 20;
constexpr int kStatusTimeoutMs = 200;
constexpr int kVehStateTimeoutMs = 1000;
constexpr double kStopSpeedMps = 0.1;
constexpr double kShiftBrakePercent = 20.0;
// R真预充（方案2，不改大架构）：把原来的bool预挂扩展成四段状态机。
// 实测依据（2026-09-17 can0.log）：R+6%约1s内 ThrotAct 0->5.6%、Tq 0->-6.95Nm，
// 扭矩通道是通的，车不动是被EPB(st=1)+上游60%刹车锁死。预充只解决“建扭”问题。
// IDLE -> PRIME_D(D全零clone) -> HOLD_D(D+6%保压) -> TRANS_N(N一拍300ms) -> GO_R(R首帧6%) -> DONE
// ABORT为安全出口：前窜/超时/用户回N/急停任一触发，回N+20%刹车。
constexpr double kRPrimeHoldPedpos = 6.0;   // D保段建扭油门，不要用0.5（MCU死区下必死）
constexpr int kRPrimeHoldMs = 1200;         // D确认后保持多久（上限，建扭提前走）
constexpr int kRPrimeNDwellMs = 300;        // N只停一拍，别长停（久了刚建的扭泄掉）
constexpr double kRPrimeAbortSpeed = 0.3;   // 前窜超0.3m/s直接刹停回N（m/s，report.v）
constexpr int kRPrimeTimeoutMs = 3000;      // 单段超时兜底
constexpr double kRPrimeThrotPct = 5.0;     // 建扭判定：ThrotAct>=5%
constexpr double kRPrimeTorqueNm = 3.0;     // 建扭判定：|MtrTorque|>=3Nm（R为负，用abs）
constexpr int kRPrimeMinHoldMs = 400;       // 保压下限：不足400ms即使有扭也不放，避免抖动
enum class RPrimeStage : uint8_t { IDLE, PRIME_D, HOLD_D, TRANS_N, GO_R, DONE, ABORT };
static RPrimeStage g_rprime_stage{RPrimeStage::IDLE};
static int64_t g_rprime_t0_ns{0};
static int64_t g_rprime_hold_start_ns{0};
static int64_t g_rprime_transn_start_ns{0};
inline const char *rprime_stage_string(RPrimeStage s) {
    switch (s) {
        case RPrimeStage::IDLE: return "IDLE";
        case RPrimeStage::PRIME_D: return "PRIME_D";
        case RPrimeStage::HOLD_D: return "HOLD_D";
        case RPrimeStage::TRANS_N: return "TRANS_N";
        case RPrimeStage::GO_R: return "GO_R";
        case RPrimeStage::DONE: return "DONE";
        case RPrimeStage::ABORT: return "ABORT";
        default: return "?";
    }
}
inline void rprime_enter(RPrimeStage s) {
    g_rprime_stage = s;
    g_rprime_t0_ns = get_now_ns();
    if (s == RPrimeStage::HOLD_D) {
        g_rprime_hold_start_ns = g_rprime_t0_ns;
    }
    if (s == RPrimeStage::TRANS_N) {
        g_rprime_transn_start_ns = g_rprime_t0_ns;
    }
}
inline bool rprime_in_hold() { return g_rprime_stage == RPrimeStage::HOLD_D; }
inline bool rprime_in_go_r() { return g_rprime_stage == RPrimeStage::GO_R; }
inline bool rprime_in_prime_d() { return g_rprime_stage == RPrimeStage::PRIME_D; }
inline bool rprime_in_transn() { return g_rprime_stage == RPrimeStage::TRANS_N; }
inline bool rprime_in_abort() { return g_rprime_stage == RPrimeStage::ABORT; }
// 克隆遥控换挡窗口：shifting && 静止时完全照抄遥控 N->D 瞬间报文。
// 进入段 payload：drive(ctrl=0,gear=D,pedpos=0,spd0=0,limit=0,usr=0) + brake(0) +
// park(0/0) + steer(0) + body(全0)。只活在换挡几百毫秒，确认 D 后切回自动分支。
inline bool is_clone_shift(bool shifting) {
    return shifting && (std::abs(global::report.v.load()) <= kStopSpeedMps);
}
// D/R 都算行车挡：油门保持/蠕行分支 D 和 R 同权（R 倒车与 D 前进同用 ctrl=0+pedpos）。
inline bool is_drive_gear(autonomous_proto::VehicleState_Gear_Mode gear) {
    return gear == autonomous_proto::VehicleState_Gear_Mode_D ||
           gear == autonomous_proto::VehicleState_Gear_Mode_R;
}
// 保 D / 1米围栏：已在 D + 有速度意图时积分 report.v，
// 到 1.0m 置 g_creep_done，drive 回 0、brake 给 20%。N 挡或重新 shifting 时清零。
// 保持段油门扫参：D 稳态下用油门模式(ctrl=0)+pedpos 让车动，遥控实测 ThrotAct=6% 即走。
// 上游 v>0 时 pedpos=max(5%, control.throttle)，避免 0 油门锁死。
// 调试围栏开关：=true 时放行保持段油门（无 10s 超时、无 1m 回 0），只保留 1.5m 硬围栏刹车。
constexpr bool kCreepDebugNoTimeout = true;
// 围栏总开关：=false 时关闭 1.0m 回 0 + 1.5m 硬刹，车一直走（Control 超时仍会停）。
// =true 时恢复 1m/1.5m 围栏。display 的 fence 行同步此开关。
constexpr bool kCreepFenceEnable = false;
// 生效值（保持默认行为不变，量产可经环境变量收敛，无需改代码）：
// HAIMA_W10_FENCE_ENABLE=1 启用 1m/1.5m 围栏；HAIMA_W10_FENCE_TIMEOUT=1 启用 10s 超时。
inline bool creep_fence_enabled() {
    static const bool v = [] {
        if (const char *e = std::getenv("HAIMA_W10_FENCE_ENABLE")) {
            return e[0] == '1' || e[0] == 'y' || e[0] == 'Y' || e[0] == 't' || e[0] == 'T';
        }
        return kCreepFenceEnable;
    }();
    return v;
}
inline bool creep_timeout_disabled() {
    static const bool v = [] {
        if (const char *e = std::getenv("HAIMA_W10_FENCE_TIMEOUT")) {
            const bool enable = (e[0] == '1' || e[0] == 'y' || e[0] == 'Y' || e[0] == 't' || e[0] == 'T');
            return !enable;
        }
        return kCreepDebugNoTimeout;
    }();
    return v;
}
// report.k 双源分存：steer 推导 vs 整车曲率分开存放，report.k 只写仲裁值。
static std::atomic<double> k_from_steer{0.0};
static std::atomic<double> k_from_dyn{0.0};
static std::atomic<int64_t> t_steer_ns{0};
static std::atomic<int64_t> t_dyn_ns{0};
inline void arbitrate_k() {
    const int64_t now = get_now_ns();
    const bool dyn_fresh = (now - t_dyn_ns.load()) < 100 * 1000000;
    global::report.k.store(dyn_fresh ? k_from_dyn.load() : k_from_steer.load());
}
constexpr double kHoldPedposMin = 5.0;
static std::atomic<double> g_creep_dist_m{0.0};
static int64_t g_creep_last_ns{0};
static std::atomic_bool g_creep_done{false};
constexpr double kCreepStopDistM = 1.0;
constexpr double kCreepFenceDistM = 1.5;
constexpr double kCreepTimeoutS = 10.0;
static int64_t g_creep_start_ns{0};
inline void update_creep_tracker(bool hold_d_and_moving) {
    const int64_t now_ns = get_now_ns();
    const auto gear =
        static_cast<autonomous_proto::VehicleState_Gear_Mode>(global::report.gear_mode.load());
    // shifting（换挡窗口/弹 N 瞬间）不清围栏，只在 N 挡清零，避免 D 内调试重启围栏。
    // hold_d_and_moving=true（D+上游有速度意图）才计时/积分，超时 10s 即 fence。
    if (gear == autonomous_proto::VehicleState_Gear_Mode_N) {
        g_creep_dist_m.store(0.0);
        g_creep_done.store(false);
        g_creep_last_ns = now_ns;
        g_creep_start_ns = now_ns;
        return;
    }
    if (g_creep_start_ns == 0) {
        g_creep_start_ns = now_ns;
    }
    if (g_creep_last_ns == 0) {
        g_creep_last_ns = now_ns;
    }
    double dt_s = static_cast<double>(now_ns - g_creep_last_ns) / 1e9;
    g_creep_last_ns = now_ns;
    if (dt_s < 0.0 || dt_s > 0.5) {
        dt_s = 0.0;
    }
    if (hold_d_and_moving && !g_creep_done.load()) {
        double d = g_creep_dist_m.load() + std::abs(global::report.v.load()) * dt_s;
        g_creep_dist_m.store(d);
        const double elapsed_s = static_cast<double>(now_ns - g_creep_start_ns) / 1e9;
        const bool timed_out = !creep_timeout_disabled() && elapsed_s >= kCreepTimeoutS;
        if (d >= kCreepStopDistM || timed_out) {
            g_creep_done.store(true);
        }
    }
}
// 实测（2026-09-15 域控实车）：+5度前轮角（正k）底盘执行后轮子向右。
// 上游k按左正约定，底盘协议角度按右正，需取反；零偏实测回中为0.0度。
constexpr double kSteerSign = -1.0;
constexpr double kSteerOffsetDeg = 0.0;

// Checksum 占位：sum(byte0..6) ^ 0xFF（与 s120c/nissan_z9 同式）。
// 等实车 candump 反推出后再回填；回填前实车只收不发。
uint8_t checksum_placeholder(const uint8_t *data) {
    uint8_t sum = 0;
    for (size_t i = 0; i < 7; ++i) {
        sum = static_cast<uint8_t>(sum + data[i]);
    }
    return static_cast<uint8_t>(sum ^ 0xffu);
}

bool checksum_valid_placeholder(const uint8_t *data) {
    return data[7] == checksum_placeholder(data);
}

// checksum 限频告警：占位算法未对齐实车时 50Hz 全失败会刷屏，2s 内只打一条，其余计数。
inline bool checksum_warn_throttled(uint32_t can_id) {
    static std::unordered_map<uint32_t, int64_t> last_ns{};
    static std::unordered_map<uint32_t, int> suppressed{};
    const int64_t now_ns = get_now_ns();
    auto it = last_ns.find(can_id);
    if (it != last_ns.end() && now_ns - it->second < 2000 * 1000000) {
        ++suppressed[can_id];
        return false;
    }
    auto sc = suppressed.find(can_id);
    const int dropped = (sc == suppressed.end()) ? 0 : sc->second;
    last_ns[can_id] = now_ns;
    suppressed[can_id] = 0;
    if (dropped > 0) {
        spdlog::warn("HAIMA_W10 {:08X} checksum invalid (and {} suppressed in last 2s)", can_id,
                     dropped);
        return false;
    }
    return true;
}

// RollCnt 连续性观测：只告警、不参与健康门/控制门，丢帧检测仍以超时为准。
inline void roll_gap_observe(uint32_t can_id, uint8_t roll) {
    static std::unordered_map<uint32_t, uint8_t> last_roll{};
    static std::unordered_map<uint32_t, bool> seen{};
    auto it = seen.find(can_id);
    if (it == seen.end() || !it->second) {
        last_roll[can_id] = roll;
        seen[can_id] = true;
        return;
    }
    const uint8_t expect = static_cast<uint8_t>((last_roll[can_id] + 1u) & 0x0fu);
    if (roll != expect && checksum_warn_throttled(can_id ^ 0x5A5A5A5Au)) {
        spdlog::warn("HAIMA_W10 {:08X} roll gap: expect {} got {}", can_id, expect, roll);
    }
    last_roll[can_id] = roll;
}

namespace feedback {

inline class WheelSpeed_Data {
public:
    std::atomic<double> front_left{};
    std::atomic<double> front_right{};
    std::atomic<double> rear_left{};
    std::atomic<double> rear_right{};
    std::atomic<bool> front_left_valid{};
    std::atomic<bool> front_right_valid{};
    std::atomic<bool> rear_left_valid{};
    std::atomic<bool> rear_right_valid{};
} wheel_speed_data{};

inline class TireState_Data {
public:
    struct Tire {
        std::atomic<double> pressure{};
        std::atomic<double> temperature{};
    };
    Tire front_left{};
    Tire front_right{};
    Tire rear_left{};
    Tire rear_right{};
} tire_state_data{};

inline class BodyStatus_Data {
public:
    std::atomic<int> acost_optic_work_mode{};
    std::atomic<bool> head_lamp{};
    std::atomic<bool> dbl_flash_lamp{};
    std::atomic<bool> turn_l_lamp{};
    std::atomic<bool> turn_r_lamp{};
    std::atomic<bool> back_lamp{};
    std::atomic<bool> run_lamp{};
    std::atomic<bool> brk_lamp{};
    std::atomic<bool> fog_lamp{};
    std::atomic<bool> width_lamp{};
    std::atomic<bool> high_beam_lamp{};
    std::atomic<bool> auto_lamp{};
    std::atomic<bool> exhbtn_mode{};
} body_data{};

inline class TripMeter_Data {
public:
    std::atomic<double> remain_mileage{};
    std::atomic<double> total_odo_meter{};
} trip_data{};

inline class Engine_Data {
public:
    std::atomic<double> torque_peak{};  // 电机峰值扭矩 Nm
    std::atomic<double> torque_rated{}; // 电机额定扭矩 Nm
} engine_data{};

}  // namespace feedback

std::atomic_bool severe_vehicle_fault{false};
std::atomic_bool longitudinal_fault{false};
std::atomic_bool steering_fault{false};
std::atomic_bool park_fault{false};
std::atomic_bool charge_interlock{false};
std::atomic_bool park_engaged{false};
// 0x2C5 CGW_BrakeStatus 原始反馈：brake[0] 是踏板位置 %，压力/TCS/ABS 另存。
static std::atomic<double> last_brk_presur{0.0}; // bar
static std::atomic_int last_tcs_function_st{0}; // 原值 0..3
static std::atomic_int last_abs_function_st{0}; // 原值 0..3
// 各子系统 WorkMode / 整车 RunMode 原始值确认状态机用：0xFF=未见过，0=Standby，3=Automatic。
std::atomic_int last_ehb_work_mode{0xff};
std::atomic_int last_eps_work_mode{0xff};
std::atomic_int last_mcu_work_mode{0xff};
std::atomic_int last_park_work_mode{0xff};
std::atomic_int last_veh_run_mode{0xff};
// 0x50 VCU_General_Status_1 缺帧标记：READY 前底盘不发该帧，未见过则不计入健康门。
// 定义在文件顶部，供 haima_w10_logic_check 与 recv_general_status 共用。
static bool general_status_seen{false};

enum class SubsystemConfirm : uint8_t { kUnknown, kRequesting, kConfirmed, kDegraded };

autonomous_proto::VehicleState_Gear_Mode requested_gear();
bool control_allowed();

std::atomic<SubsystemConfirm> longitudinal_confirm{SubsystemConfirm::kUnknown};
std::atomic<SubsystemConfirm> steering_confirm{SubsystemConfirm::kUnknown};
std::atomic<SubsystemConfirm> park_confirm{SubsystemConfirm::kUnknown};

bool autonomous_requested() { return global::marker.enable.autonomous.load(); }

bool chassis_is_automatic() {
    return global::report.mode.vehicle == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

bool longitudinal_confirmed() {
    return global::report.mode.speed == autonomous_proto::VehicleState_Mode_Enum_autonomous ||
           global::report.mode.brake == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

bool steering_confirmed() {
    return global::report.mode.steer == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

bool park_confirmed() {
    return global::report.mode.park == autonomous_proto::VehicleState_Mode_Enum_autonomous;
}

[[maybe_unused]] bool frame_fresh_snapshot(uint32_t can_id, int timeout_ms, int64_t now_ns) {
    for (auto &recver : EcuInterfaceCanet::recvers) {
        if (recver.can_id == can_id) {
            return duration_check(recver.last_ns.load(), timeout_ms, now_ns);
        }
    }
    return false;
}

bool longitudinal_enable() {
    return autonomous_requested() && global::marker.enable.speed.load() &&
           global::marker.enable.brake.load() && global::marker.enable.throttle.load() &&
           global::marker.enable.gear.load() && !charge_interlock.load() &&
           !longitudinal_fault.load();
}

bool steering_enable() {
    return autonomous_requested() && global::marker.enable.steer.load() && !charge_interlock.load() &&
           !steering_fault.load();
}

bool park_operation_needed() {
    // 注意：不能调用 control_allowed()，否则经 park_enable/platform_requests 形成递归。
    // 驻车动作需求只看车速与挡位/纵横使能：停稳且（请求 N 挡或纵横任一未使能）即认为需要驻车操作。
    const bool stopped = std::abs(global::report.v.load()) <= kStopSpeedMps;
    return stopped && (!longitudinal_enable() || !steering_enable() ||
                       requested_gear() == autonomous_proto::VehicleState_Gear_Mode_N);
}

bool park_enable() {
    return autonomous_requested() && global::marker.enable.park.load() && !charge_interlock.load() &&
           !park_fault.load() && park_operation_needed();
}

// Active 发送只看请求+互锁+子系统故障，不看 Veh_RunMode 反馈，避免启动自举死锁。
// 反馈只做确认状态机和目标值钳制。
bool platform_requests_control() { return longitudinal_enable() || steering_enable() || park_enable(); }

bool platform_owns_control() {
    return platform_requests_control() && (chassis_is_automatic() || longitudinal_confirmed() ||
                                           steering_confirmed() || park_confirmed());
}

bool control_allowed() {
    return platform_owns_control() && global::switcher.ecu_send_control.on(get_now_ns());
}

bool longitudinal_command_allowed() {
    return longitudinal_enable() && control_allowed();
}

bool steering_command_allowed() {
    return steering_enable() && control_allowed();
}

SubsystemConfirm update_confirm(bool enabled, bool confirmed) {
    if (!enabled) {
        return SubsystemConfirm::kUnknown;
    }
    if (confirmed) {
        return SubsystemConfirm::kConfirmed;
    }
    return SubsystemConfirm::kRequesting;
}

void update_confirmation_states() {
    const bool lon_enable = longitudinal_enable();
    const bool str_enable = steering_enable();
    const bool prk_enable = park_enable();
    longitudinal_confirm.store(update_confirm(lon_enable, longitudinal_confirmed()));
    steering_confirm.store(update_confirm(str_enable, steering_confirmed()));
    park_confirm.store(update_confirm(prk_enable, park_confirmed()));
    if (lon_enable && !longitudinal_confirmed() && longitudinal_fault.load()) {
        longitudinal_confirm.store(SubsystemConfirm::kDegraded);
    }
    if (str_enable && !steering_confirmed() && steering_fault.load()) {
        steering_confirm.store(SubsystemConfirm::kDegraded);
    }
    if (prk_enable && !park_confirmed() && park_fault.load()) {
        park_confirm.store(SubsystemConfirm::kDegraded);
    }
}

void haima_w10_logic_check() {
    // 0x50 READY 前不发送。缺帧时先刷新其时间戳再过默认健康检查，必须在
    // communication_default_logic_check 之前做：默认检查按 last_ns=0 判 0x50 超时，
    // 会把 all_ecu_recv_normal 拉 false， ecu_send_control 稳态每 15ms 被清零，
    // allowed 永远无法变 true。0x50 一旦出现过（general_status_seen）则恢复正常超时判定。
    if (!general_status_seen) {
        const int64_t precheck_ns = get_now_ns();
        for (auto &recver : EcuInterfaceCanet::recvers) {
            if (recver.can_id == HAIMA_W10_VCU_GENERAL_STATUS_1_FRAME_ID) {
                recver.last_ns = precheck_ns;
            }
        }
    }

    communication_default_logic_check();

    const auto now_ns = get_now_ns();
    update_confirmation_states();
    const bool generic_control_allowed = global::switcher.ecu_send_control.state.load();
    global::switcher.ecu_send_control.set_state(generic_control_allowed && platform_requests_control(), now_ns);
    global::switcher.ecu_send_control.update(now_ns);
}

autonomous_proto::VehicleState_Gear_Mode requested_gear() {
    switch (global::control.direction.load()) {
        case autonomous_proto::Control_Direction_Value_forward:
            return autonomous_proto::VehicleState_Gear_Mode_D;
        case autonomous_proto::Control_Direction_Value_backward:
            return autonomous_proto::VehicleState_Gear_Mode_R;
        default:
            return autonomous_proto::VehicleState_Gear_Mode_N;
    }
}

// R真预充状态机推进：make_longitudinal_target()入口每帧调一次，
// brake/park/steer/drive/body各路send_*共用同一状态（20ms周期，单调前进一步进）。
// 返回本帧有效挡位（预充期覆盖用户R）：PRIME_D/HOLD_D->D，TRANS_N/ABORT->N，GO_R->R。
// DONE/IDLE返回用户原始意图。ABORT为安全出口：前窜/超时/用户回N/急停任一触发，回N+20%刹车。
inline autonomous_proto::VehicleState_Gear_Mode rprime_tick_effective(
    autonomous_proto::VehicleState_Gear_Mode raw_desired,
    autonomous_proto::VehicleState_Gear_Mode actual) {
    const int64_t now_ns = get_now_ns();
    const double speed = std::abs(global::report.v.load());
    const bool stopped = speed <= kStopSpeedMps;
    const bool charging = charge_interlock.load();
    const bool emergency = severe_vehicle_fault.load() || longitudinal_fault.load();
    const bool want_r = (raw_desired == autonomous_proto::VehicleState_Gear_Mode_R);
    const bool brake_req = global::control.brake.load() > 0.01;
    const bool lon_en = longitudinal_enable();
    const auto elapsed_ms = [](int64_t t0, int64_t now) {
        return static_cast<int>(now >= t0 ? (now - t0) / 1000000 : 0);
    };
    switch (g_rprime_stage) {
        case RPrimeStage::IDLE:
        case RPrimeStage::DONE: {
            const bool done = (g_rprime_stage == RPrimeStage::DONE);
            if (!want_r && actual == autonomous_proto::VehicleState_Gear_Mode_N) {
                if (done) {
                    rprime_enter(RPrimeStage::IDLE);
                }
                return raw_desired;
            }
            if (done) {
                return raw_desired;
            }
            if (want_r && stopped && actual != autonomous_proto::VehicleState_Gear_Mode_R &&
                !charging && !emergency && !brake_req && lon_en) {
                rprime_enter(RPrimeStage::PRIME_D);
                return autonomous_proto::VehicleState_Gear_Mode_D;
            }
            return raw_desired;
        }
        case RPrimeStage::PRIME_D: {
            if (!want_r || emergency || speed > kRPrimeAbortSpeed) {
                rprime_enter(RPrimeStage::ABORT);
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            if (actual == autonomous_proto::VehicleState_Gear_Mode_D) {
                rprime_enter(RPrimeStage::HOLD_D);
                return autonomous_proto::VehicleState_Gear_Mode_D;
            }
            if (elapsed_ms(g_rprime_t0_ns, now_ns) > kRPrimeTimeoutMs) {
                rprime_enter(RPrimeStage::GO_R);
                return autonomous_proto::VehicleState_Gear_Mode_R;
            }
            return autonomous_proto::VehicleState_Gear_Mode_D;
        }
        case RPrimeStage::HOLD_D: {
            if (!want_r || emergency || speed > kRPrimeAbortSpeed) {
                rprime_enter(RPrimeStage::ABORT);
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            const int hold_ms = elapsed_ms(g_rprime_hold_start_ns, now_ns);
            const double throt = global::report.throttle.load();
            const double tq = std::abs(global::report.engine.torque.load());
            const bool built =
                hold_ms >= kRPrimeMinHoldMs && throt >= kRPrimeThrotPct && tq >= kRPrimeTorqueNm;
            if (built || hold_ms >= kRPrimeHoldMs ||
                elapsed_ms(g_rprime_t0_ns, now_ns) > kRPrimeTimeoutMs) {
                rprime_enter(RPrimeStage::TRANS_N);
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            return autonomous_proto::VehicleState_Gear_Mode_D;
        }
        case RPrimeStage::TRANS_N: {
            if (emergency || speed > kRPrimeAbortSpeed) {
                rprime_enter(RPrimeStage::ABORT);
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            if (!want_r) {
                rprime_enter(RPrimeStage::ABORT);
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            if (elapsed_ms(g_rprime_transn_start_ns, now_ns) >= kRPrimeNDwellMs ||
                elapsed_ms(g_rprime_t0_ns, now_ns) > kRPrimeTimeoutMs) {
                rprime_enter(RPrimeStage::GO_R);
                return autonomous_proto::VehicleState_Gear_Mode_R;
            }
            return autonomous_proto::VehicleState_Gear_Mode_N;
        }
        case RPrimeStage::GO_R: {
            if (emergency) {
                rprime_enter(RPrimeStage::ABORT);
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            if (!want_r) {
                rprime_enter(RPrimeStage::ABORT);
                return autonomous_proto::VehicleState_Gear_Mode_N;
            }
            if (actual == autonomous_proto::VehicleState_Gear_Mode_R) {
                rprime_enter(RPrimeStage::DONE);
                return raw_desired;
            }
            if (elapsed_ms(g_rprime_t0_ns, now_ns) > kRPrimeTimeoutMs) {
                rprime_enter(RPrimeStage::DONE);
                return raw_desired;
            }
            return autonomous_proto::VehicleState_Gear_Mode_R;
        }
        case RPrimeStage::ABORT: {
            if (actual == autonomous_proto::VehicleState_Gear_Mode_N && !want_r) {
                rprime_enter(RPrimeStage::IDLE);
                return raw_desired;
            }
            if (elapsed_ms(g_rprime_t0_ns, now_ns) > kRPrimeTimeoutMs) {
                rprime_enter(RPrimeStage::IDLE);
                return raw_desired;
            }
            return autonomous_proto::VehicleState_Gear_Mode_N;
        }
    }
    return raw_desired;
}

uint8_t gear_to_protocol(autonomous_proto::VehicleState_Gear_Mode gear) {
    switch (gear) {
        case autonomous_proto::VehicleState_Gear_Mode_D:
            return 1;
        case autonomous_proto::VehicleState_Gear_Mode_R:
            return 2;
        default:
            return 0;
    }
}

autonomous_proto::VehicleState_Gear_Mode protocol_to_gear(uint8_t gear) {
    switch (gear) {
        case 0:
            return autonomous_proto::VehicleState_Gear_Mode_N;
        case 1:
            return autonomous_proto::VehicleState_Gear_Mode_D;
        case 2:
            return autonomous_proto::VehicleState_Gear_Mode_R;
        default:
            return autonomous_proto::VehicleState_Gear_Mode_unknown;
    }
}

autonomous_proto::VehicleState_Mode_Enum work_mode_to_report(uint8_t mode) {
    switch (mode) {
        case 0:
            // DBC: 0=Standby，有车在但人开/未接管，按 manual 处理（此前误归 unknown 导致常显 unknown）。
            return autonomous_proto::VehicleState_Mode_Enum_manual_driving;
        case 1:
            return autonomous_proto::VehicleState_Mode_Enum_manual_driving;
        case 2:
            return autonomous_proto::VehicleState_Mode_Enum_remote_controller;
        case 3:
            return autonomous_proto::VehicleState_Mode_Enum_autonomous;
        default:
            return autonomous_proto::VehicleState_Mode_Enum_unknown;
    }
}

struct LongitudinalTarget {
    double speed_mps{0.0};
    double brake_percent{0.0};
    autonomous_proto::VehicleState_Gear_Mode gear{autonomous_proto::VehicleState_Gear_Mode_N};
    bool shifting{false};
};

LongitudinalTarget make_longitudinal_target() {
    LongitudinalTarget target{};
    const bool command_allowed = longitudinal_command_allowed();
    const bool charging = charge_interlock.load();
    const auto raw_desired =
        (longitudinal_enable() && !charging) ? requested_gear() : autonomous_proto::VehicleState_Gear_Mode_N;
    const auto actual_gear =
        static_cast<autonomous_proto::VehicleState_Gear_Mode>(global::report.gear_mode.load());
    // R真预充状态机：每帧推进一次，预充期用内部有效挡覆盖用户R。
    // 同一控制周期内brake/park/steer/drive/body各调一次，用10ms缓存保证单调单步。
    static int64_t last_tick_ns{0};
    static autonomous_proto::VehicleState_Gear_Mode last_raw{
        autonomous_proto::VehicleState_Gear_Mode_N};
    static autonomous_proto::VehicleState_Gear_Mode last_act{
        autonomous_proto::VehicleState_Gear_Mode_N};
    static autonomous_proto::VehicleState_Gear_Mode last_eff{
        autonomous_proto::VehicleState_Gear_Mode_N};
    const int64_t tick_now_ns = get_now_ns();
    const auto desired_gear =
        (tick_now_ns - last_tick_ns < 10 * 1000000 && raw_desired == last_raw && actual_gear == last_act)
            ? last_eff
            : ([&] {
                  const auto eff = rprime_tick_effective(raw_desired, actual_gear);
                  last_tick_ns = tick_now_ns;
                  last_raw = raw_desired;
                  last_act = actual_gear;
                  last_eff = eff;
                  return eff;
              })();
    const double actual_speed = std::abs(global::report.v.load());
    // HOLD_D/GO_R期间用内部6%建扭：无视上游brake（bridge超时常送20%），否则又被钳0。
    // 纵向失权时特赦失效：Control 超时/充电互锁下 rprime 不得压住 fail-safe 刹车。
    const bool rprime_amnesty =
        ((g_rprime_stage == RPrimeStage::HOLD_D || g_rprime_stage == RPrimeStage::GO_R) &&
         command_allowed && !charging);
    const double requested_brake = command_allowed ? std::clamp(global::control.brake.load(), 0.0, Config::max_brake)
                                                   : 0.0;

    target.gear = desired_gear;
    target.speed_mps = (command_allowed && !charging) ? std::abs(global::control.v.load()) : 0.0;
    target.brake_percent = (rprime_amnesty ? 0.0 : requested_brake);
    target.shifting = desired_gear != actual_gear;

    const bool must_stop = !command_allowed || charging || (!rprime_amnesty && requested_brake > 0.0) ||
                           target.shifting ||
                           desired_gear == autonomous_proto::VehicleState_Gear_Mode_N;
    // 保持段 D/R + 上游给油门（throttle>0，测试台架指令）：视为“油门蠕行意图”，
    // 忽略上游 brake（bridge 超时会送 20%），允许 send_drive_cmd 走油门保持分支。
    // HOLD_D/GO_R特赦：用内部6%而不是上游throttle，否则又被钳0。
    const bool hold_throttle_intent =
        (!must_stop && is_drive_gear(actual_gear) && !target.shifting &&
         global::control.throttle.load() >= 1.0 && !charging) ||
        (rprime_amnesty && is_drive_gear(actual_gear) && !target.shifting && !charging &&
         command_allowed);
    if (must_stop && !hold_throttle_intent) {
        target.speed_mps = 0.0;
    }
    if (hold_throttle_intent) {
        target.brake_percent = 0.0;
    }
    // ABORT安全出口：回N+20%刹车。
    if (g_rprime_stage == RPrimeStage::ABORT) {
        target.brake_percent = std::max(target.brake_percent, kShiftBrakePercent);
        target.speed_mps = 0.0;
    }

    if (target.shifting) {
        // 预充期TRANS_N/GO_R由状态机精确控时，不再走通用D<->R弹N逻辑，避免二次覆盖。
        const bool rprime_active =
            (g_rprime_stage != RPrimeStage::IDLE && g_rprime_stage != RPrimeStage::DONE);
        if (!rprime_active) {
            target.brake_percent = std::max(target.brake_percent, kShiftBrakePercent);
        } else if (g_rprime_stage == RPrimeStage::ABORT) {
            target.brake_percent = std::max(target.brake_percent, kShiftBrakePercent);
        } else {
            // PRIME_D/TRANS_N/GO_R换挡窗口：brake全0（照抄遥控N->D瞬间报文）。
            target.brake_percent = 0.0;
        }
        if (actual_speed > kStopSpeedMps) {
            target.gear = actual_gear;
        } else if (!rprime_active &&
                   ((actual_gear == autonomous_proto::VehicleState_Gear_Mode_D &&
                     desired_gear == autonomous_proto::VehicleState_Gear_Mode_R) ||
                    (actual_gear == autonomous_proto::VehicleState_Gear_Mode_R &&
                     desired_gear == autonomous_proto::VehicleState_Gear_Mode_D))) {
            target.gear = autonomous_proto::VehicleState_Gear_Mode_N;
        }
    }

    return target;
}

// 发送帧落盘：HAIMA_W10_TX_LOG=/tmp/path 时，把每个命令帧带时间戳写文件。
// 现场candump对照用，默认关闭，不影响实时性。
// 注意：ecu_send=false 时框架仍会调 send_* 生成帧但不发出，日志记的是“生成帧”。
inline void log_tx_frame(uint32_t can_id, const uint8_t *data, bool suppressed = false) {
    static FILE *fp = nullptr;
    static bool tried = false;
    if (!tried) {
        tried = true;
        if (const char *path = std::getenv("HAIMA_W10_TX_LOG")) {
            fp = std::fopen(path, "a");
            if (fp == nullptr) {
                spdlog::warn("HAIMA_W10 tx log open failed: {}", path);
            }
        }
    }
    if (fp == nullptr || data == nullptr) {
        return;
    }
    const auto now_ns = get_now_ns();
    std::fprintf(fp, "%lld %08X %02X%02X%02X%02X%02X%02X%02X%02X active=%u roll=%u chk=%02X%s\n",
                 static_cast<long long>(now_ns), can_id, data[0], data[1], data[2], data[3], data[4],
                 data[5], data[6], data[7], (data[0] >> 7) & 1u, data[6] & 0x0fu, data[7],
                 suppressed ? " suppressed" : "");
    std::fflush(fp);
}

uint8_t *send_brake_cmd();
uint8_t *send_drive_cmd();
uint8_t *send_park_cmd();
uint8_t *send_steer_cmd();
uint8_t *send_body_cmd();

// 一次控制周期内 brake/drive 共用同一纵向快照，避免两路各调一次 make_longitudinal_target
// 导致 shifting/gear 在两次调用间被插入帧改变。10ms 内复用，20ms 周期下同拍必然命中。
struct LongitudinalSnapshot {
    LongitudinalTarget target{};
    bool lon_cmd{false};
    bool charging{false};
    double throttle{0.0};
    int actual_gear{0};
    bool fail_safe{false};
};
inline const LongitudinalSnapshot &shared_longitudinal() {
    static LongitudinalSnapshot snap{};
    static int64_t last_ns{0};
    const int64_t now_ns = get_now_ns();
    if (now_ns - last_ns < 10 * 1000000) {
        return snap;
    }
    snap.target = make_longitudinal_target();
    snap.lon_cmd = longitudinal_command_allowed();
    snap.charging = charge_interlock.load();
    snap.throttle = global::control.throttle.load();
    snap.actual_gear =
        static_cast<int>(static_cast<autonomous_proto::VehicleState_Gear_Mode>(global::report.gear_mode.load()));
    snap.fail_safe = longitudinal_enable() && !snap.lon_cmd;
    last_ns = now_ns;
    return snap;
}

uint8_t *send_brake_cmd() {
    static haima_w10_mod_brake_cmd_t msg{};
    static uint8_t counter = 0;
    static BrakeStopper fail_safe_brake(60.0, 15.0, 3.0);
    static const bool initialized = [] { return haima_w10_mod_brake_cmd_init(&msg) == 0; }();
    (void)initialized;

    const auto &snap = shared_longitudinal();
    auto target = snap.target;
    target.brake_percent = std::max(target.brake_percent, fail_safe_brake.Get(get_now_ns(), snap.fail_safe));

    // 1米围栏：已到 1.0m / 超 1.5m，直接 20% 刹停并清速度意图（调试期 10s 超时已关闭）。
    // 保持段 D/R + 油门意图时围栏不刹：brake 保持 0，由油门分支负责驱动。
    // 预充HOLD_D/GO_R特赦：内部6%建扭时brake必须0，否则又被钳死。
    // 纵向失权时特赦与油门豁免同时失效，fail-safe 刹车优先。
    const bool rprime_amnesty_brk =
        ((g_rprime_stage == RPrimeStage::HOLD_D || g_rprime_stage == RPrimeStage::GO_R) &&
         snap.lon_cmd && !snap.charging);
    const double creep_d = g_creep_dist_m.load();
    const bool creep_fence = creep_fence_enabled() && (g_creep_done.load() || creep_d >= kCreepFenceDistM);
    const bool creep_hold_throttle =
        snap.lon_cmd &&
        is_drive_gear(static_cast<autonomous_proto::VehicleState_Gear_Mode>(snap.actual_gear)) &&
        !target.shifting && !snap.charging &&
        (snap.throttle >= 1.0 || rprime_amnesty_brk);
    if (creep_fence && !creep_hold_throttle &&
        is_drive_gear(static_cast<autonomous_proto::VehicleState_Gear_Mode>(snap.actual_gear))) {
        target.brake_percent = std::max(target.brake_percent, 20.0);
        target.speed_mps = 0.0;
    }

    // 克隆遥控换挡窗口：shifting && 静止时 brake 全 0，不要常 1 和 20%。
    // R真预充PRIME_D/TRANS_N/GO_R换挡窗口同样brake全0（make_longitudinal_target已置0，此处兜底）。
    const bool clone_shift = is_clone_shift(target.shifting);
    if (clone_shift) {
        target.brake_percent = 0.0;
    }

    msg.mod_brk_active = longitudinal_enable() ? 1 : 0;
    if (clone_shift) {
        msg.mod_brk_active = 0;
    }
    msg.mod_brk_ctrl_mode = 0;
    msg.mod_brk_tgt_pedpos = haima_w10_mod_brake_cmd_mod_brk_tgt_pedpos_encode(target.brake_percent);
    msg.mod_brk_tgt_press = haima_w10_mod_brake_cmd_mod_brk_tgt_press_encode(0.0);
    msg.mod_brk_cmd_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.mod_brk_cmd_checksum = 0;

    static uint8_t data[8];
    if (haima_w10_mod_brake_cmd_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.mod_brk_cmd_checksum = checksum_placeholder(data);
    haima_w10_mod_brake_cmd_pack(data, &msg, sizeof(data));
    global::final.brake = target.brake_percent;
    log_tx_frame(HAIMA_W10_MOD_BRAKE_CMD_FRAME_ID, data, !global::marker.ecu_send.load());
    return data;
}

uint8_t *send_park_cmd() {
    static haima_w10_mod_park_cmd_t msg{};
    static uint8_t counter = 0;
    static const bool initialized = [] { return haima_w10_mod_park_cmd_init(&msg) == 0; }();
    (void)initialized;

    const bool stopped = std::abs(global::report.v.load()) <= kStopSpeedMps;
    const bool request_park = park_operation_needed();

    // R真预充期驻车必须给释放边沿（active=1,enable=0），不能发0/0：
    // 实测R期间发0/0时1F9 st=1 NormalPark一直抱着，4个wheelspeed全0。
    // 预充HOLD_D/TRANS_N/GO_R照抄N->D行为：只发释放命令，不做驻车动作。
    const auto req_gear_now = requested_gear();
    const bool want_drive_now = (req_gear_now == autonomous_proto::VehicleState_Gear_Mode_D ||
                                 req_gear_now == autonomous_proto::VehicleState_Gear_Mode_R);
    if (want_drive_now && charge_interlock.load() && stopped) {
        // 充电互锁下上游仍要 D/R：动作保持释放分支不变，仅告警提示仅靠底盘 RunLock。
        if (checksum_warn_throttled(HAIMA_W10_MOD_PARK_CMD_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 charge interlock holds park released by raw direction");
        }
    }
    const bool rprime_release =
        (g_rprime_stage == RPrimeStage::PRIME_D || g_rprime_stage == RPrimeStage::HOLD_D ||
         g_rprime_stage == RPrimeStage::TRANS_N || g_rprime_stage == RPrimeStage::GO_R ||
         g_rprime_stage == RPrimeStage::DONE);
    if (want_drive_now || rprime_release) {
        msg.mod_prk_active = 1;
        msg.mod_prk_enable = 0;
    } else {
        msg.mod_prk_active = park_enable() ? 1 : 0;
        msg.mod_prk_enable = request_park ? 1 : 0;
    }
    msg.mod_prk_cmd_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.mod_prk_cmd_checksum = 0;

    static uint8_t data[8];
    if (haima_w10_mod_park_cmd_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.mod_prk_cmd_checksum = checksum_placeholder(data);
    haima_w10_mod_park_cmd_pack(data, &msg, sizeof(data));
    log_tx_frame(HAIMA_W10_MOD_PARK_CMD_FRAME_ID, data, !global::marker.ecu_send.load());
    return data;
}

uint8_t *send_steer_cmd() {
    static haima_w10_mod_steer_cmd_t msg{};
    static uint8_t counter = 0;
    static const bool initialized = [] { return haima_w10_mod_steer_cmd_init(&msg) == 0; }();
    (void)initialized;

    const bool command_allowed = steering_command_allowed();
    const double final_k = command_allowed ? global::control.k.load() : global::report.k.load();
    const double front_angle_rad =
        command_allowed ? std::atan(Config::wheel_base * final_k) : global::report.angle.load();
    const double front_angle_deg = kSteerSign * math_degrees(front_angle_rad) + kSteerOffsetDeg;

    // 克隆遥控：换挡期回中就 active=0（遥控摇杆回中 str_active=0），避免边打轮边换挡被拒。
    // 与 drive/brake 同口径：共用纵向快照的 shifting（有效挡≠实际挡），不再自算 actual!=requested。
    const bool clone_shift_str = is_clone_shift(shared_longitudinal().target.shifting);
    const double steer_deg_send = clone_shift_str ? 0.0 : front_angle_deg;
    msg.mod_str_active = steering_enable() ? 1 : 0;
    if (clone_shift_str) {
        msg.mod_str_active = 0;
    }
    msg.mod_str_ctrl_mode = 0;
    msg.mod_str_tgt_angle = haima_w10_mod_steer_cmd_mod_str_tgt_angle_encode(
        std::clamp(steer_deg_send, -90.0, 237.675));
    msg.mod_str_tgt_angle_spd = haima_w10_mod_steer_cmd_mod_str_tgt_angle_spd_encode(
        std::clamp(51.0, 0.0, 51.0));
    msg.mod_str_cmd_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.mod_str_cmd_checksum = 0;

    static uint8_t data[8];
    if (haima_w10_mod_steer_cmd_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.mod_str_cmd_checksum = checksum_placeholder(data);
    haima_w10_mod_steer_cmd_pack(data, &msg, sizeof(data));
    global::final.k = final_k;
    log_tx_frame(HAIMA_W10_MOD_STEER_CMD_FRAME_ID, data, !global::marker.ecu_send.load());
    return data;
}

uint8_t *send_drive_cmd() {
    static haima_w10_mod_drive_cmd0_t msg{};
    static uint8_t counter = 0;
    static const bool initialized = [] { return haima_w10_mod_drive_cmd0_init(&msg) == 0; }();
    (void)initialized;

    const auto &snap = shared_longitudinal();
    const auto target = snap.target;
    const double speed_limit_kph = std::clamp(Config::max_v * 3.6, 0.0, 100.0);

    // 克隆遥控进入 D：shifting && 静止时 ctrl=0 + pedpos=0 + spd0=0 + limit=0 + usr=0。
    // 确认 D 后（shifting=false）切回自动分支：ctrl=1 + 速度意图 + usr=1。
    // R真预充期覆盖：PRIME_D走全零clone；HOLD_D发D+内部6%保压建扭；
    // TRANS_N只活300ms；GO_R的R shifting首帧直接带6%，不发全零clone（GO_R是成败手）。
    // 纵向失权时 rprime/油门分支全部失效，强制走安全 else 分支（ctrl=1 速度0）。
    const bool clone_shift = is_clone_shift(target.shifting);
    const bool rprime_hold = (g_rprime_stage == RPrimeStage::HOLD_D) && snap.lon_cmd && !snap.charging;
    const bool rprime_go_r = (g_rprime_stage == RPrimeStage::GO_R) && target.shifting && snap.lon_cmd &&
                             !snap.charging;

    // 围栏 bookkeeping：D/R 下（无论 shifting 与否）只要上游有速度意图就开始计时，
    // 10s 超时即 fence，避免一直发大油门。距离积分只在 report.v>0 时累加。
    {
        const auto gear_now = static_cast<autonomous_proto::VehicleState_Gear_Mode>(snap.actual_gear);
        const bool in_d = is_drive_gear(gear_now);
        const bool want_move = in_d && (target.speed_mps > 0.01 || snap.throttle >= 1.0);
        update_creep_tracker(want_move);
    }
    // 保持段 D/R + 油门意图（上游 throttle>=1%）：油门模式 creep，
    // pedpos = throttle，上游 v 只做围栏计时，不管速度意图。
    // HOLD_D/GO_R特赦走内部6%分支，不走这儿，但保持分支也要认内部意图，
    // 否则R确认后上游throttle=0会被钳回速度模式。
    // 纵向失权（Control 超时/充电）时本分支关闭，fail-safe 刹车优先。
    const bool rprime_internal =
        snap.lon_cmd && !snap.charging &&
        (g_rprime_stage == RPrimeStage::HOLD_D || g_rprime_stage == RPrimeStage::GO_R ||
         g_rprime_stage == RPrimeStage::DONE);
    const bool creep_hold_throttle_drv =
        snap.lon_cmd && !target.shifting &&
        is_drive_gear(static_cast<autonomous_proto::VehicleState_Gear_Mode>(snap.actual_gear)) &&
        !snap.charging && (snap.throttle >= 1.0 || rprime_internal);
    const bool creep_fence_throttle =
        creep_fence_enabled() && (g_creep_done.load() || g_creep_dist_m.load() >= kCreepFenceDistM) &&
        !creep_hold_throttle_drv;
    const double speed_mps_send =
        (creep_fence_throttle &&
         is_drive_gear(static_cast<autonomous_proto::VehicleState_Gear_Mode>(snap.actual_gear)))
            ? 0.0
            : target.speed_mps;

    if (rprime_hold) {
        // HOLD_D保压：shifting=false，强制ctrl=0 + 内部6% + brake=0 + park释放，建扭用。
        msg.mod_drv_active = 1;
        msg.mod_drv_ctrl_mode = 0;
        msg.mod_drv_tgt_gear = gear_to_protocol(autonomous_proto::VehicleState_Gear_Mode_D);
        msg.mod_drv_tgt_pedpos =
            haima_w10_mod_drive_cmd0_mod_drv_tgt_pedpos_encode(kRPrimeHoldPedpos);
        msg.mod_drv_tgt_veh_spd0 = haima_w10_mod_drive_cmd0_mod_drv_tgt_veh_spd0_encode(0.0);
        msg.mod_drv_veh_spd_limit = haima_w10_mod_drive_cmd0_mod_drv_veh_spd_limit_encode(0.0);
        msg.mod_usr_cmd = 0;
        msg.mod_drive_takeover_confirm = 0;
        global::final.throttle = kRPrimeHoldPedpos;
    } else if (rprime_go_r) {
        // GO_R成败手：R shifting首帧直接带6%过去，复用D那套全零clone必挂挡不走。
        msg.mod_drv_active = 1;
        msg.mod_drv_ctrl_mode = 0;
        msg.mod_drv_tgt_gear = gear_to_protocol(autonomous_proto::VehicleState_Gear_Mode_R);
        msg.mod_drv_tgt_pedpos =
            haima_w10_mod_drive_cmd0_mod_drv_tgt_pedpos_encode(kRPrimeHoldPedpos);
        msg.mod_drv_tgt_veh_spd0 = haima_w10_mod_drive_cmd0_mod_drv_tgt_veh_spd0_encode(0.0);
        msg.mod_drv_veh_spd_limit = haima_w10_mod_drive_cmd0_mod_drv_veh_spd_limit_encode(0.0);
        msg.mod_usr_cmd = 0;
        msg.mod_drive_takeover_confirm = 0;
        global::final.throttle = kRPrimeHoldPedpos;
    } else if (clone_shift) {
        msg.mod_drv_active = 1;
        msg.mod_drv_ctrl_mode = 0;
        msg.mod_drv_tgt_gear = gear_to_protocol(target.gear);
        msg.mod_drv_tgt_pedpos = haima_w10_mod_drive_cmd0_mod_drv_tgt_pedpos_encode(0.0);
        msg.mod_drv_tgt_veh_spd0 = haima_w10_mod_drive_cmd0_mod_drv_tgt_veh_spd0_encode(0.0);
        msg.mod_drv_veh_spd_limit = haima_w10_mod_drive_cmd0_mod_drv_veh_spd_limit_encode(0.0);
        msg.mod_usr_cmd = 0;
        msg.mod_drive_takeover_confirm = 0;
        global::final.throttle = 0.0;
    } else if (creep_hold_throttle_drv && !creep_fence_throttle) {
        // 保持段 D+有油门意图：油门模式 creep，pedpos = throttle，brake 由 send_brake 给 0。
        // 预充DONE后上游throttle=0：走内部6%续住，避免回速度模式被钳0。
        // 上限 100%（D 挡测试里 50% 退模式 4，谨慎使用大油门）。
        const double pedpos =
            rprime_internal && snap.throttle < 1.0
                ? kRPrimeHoldPedpos
                : std::clamp(snap.throttle, 1.0, 100.0);
        msg.mod_drv_active = 1;
        msg.mod_drv_ctrl_mode = 0;
        msg.mod_drv_tgt_gear = gear_to_protocol(target.gear);
        msg.mod_drv_tgt_pedpos = haima_w10_mod_drive_cmd0_mod_drv_tgt_pedpos_encode(pedpos);
        msg.mod_drv_tgt_veh_spd0 = haima_w10_mod_drive_cmd0_mod_drv_tgt_veh_spd0_encode(0.0);
        msg.mod_drv_veh_spd_limit = haima_w10_mod_drive_cmd0_mod_drv_veh_spd_limit_encode(0.0);
        msg.mod_usr_cmd = 0;
        msg.mod_drive_takeover_confirm = 0;
        global::final.throttle = pedpos;
    } else if (!target.shifting &&
               is_drive_gear(static_cast<autonomous_proto::VehicleState_Gear_Mode>(snap.actual_gear)) &&
               target.speed_mps > 0.01 && !creep_fence_throttle && snap.lon_cmd) {
        // 保持段 D/R+有速度意图：油门模式 creep，pedpos 至少 5%，brake 由 send_brake 给 0。
        // 上限 100%，v 只作触发开关（当前版不发即走油门映射，v 大小不调油门）。
        const double pedpos = std::max(kHoldPedposMin, std::clamp(snap.throttle, 0.0, 100.0));
        msg.mod_drv_active = 1;
        msg.mod_drv_ctrl_mode = 0;
        msg.mod_drv_tgt_gear = gear_to_protocol(target.gear);
        msg.mod_drv_tgt_pedpos = haima_w10_mod_drive_cmd0_mod_drv_tgt_pedpos_encode(pedpos);
        msg.mod_drv_tgt_veh_spd0 = haima_w10_mod_drive_cmd0_mod_drv_tgt_veh_spd0_encode(0.0);
        msg.mod_drv_veh_spd_limit = haima_w10_mod_drive_cmd0_mod_drv_veh_spd_limit_encode(0.0);
        msg.mod_usr_cmd = 0;
        msg.mod_drive_takeover_confirm = 0;
        global::final.throttle = pedpos;
    } else {
        msg.mod_drv_active = longitudinal_enable() ? 1 : 0;
        msg.mod_drv_ctrl_mode = 1;
        msg.mod_drv_tgt_gear = gear_to_protocol(target.gear);
        msg.mod_drv_tgt_pedpos = haima_w10_mod_drive_cmd0_mod_drv_tgt_pedpos_encode(0.0);
        msg.mod_drv_tgt_veh_spd0 =
            haima_w10_mod_drive_cmd0_mod_drv_tgt_veh_spd0_encode(std::abs(speed_mps_send) * 3.6);
        msg.mod_drv_veh_spd_limit = haima_w10_mod_drive_cmd0_mod_drv_veh_spd_limit_encode(speed_limit_kph);
        msg.mod_usr_cmd = 0;
        msg.mod_drive_takeover_confirm = 0;
        global::final.throttle = 0.0;
    }
    msg.mod_drv_cmd0_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.mod_drv_cmd0_checksum = 0;

    static uint8_t data[8];
    if (haima_w10_mod_drive_cmd0_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.mod_drv_cmd0_checksum = checksum_placeholder(data);
    haima_w10_mod_drive_cmd0_pack(data, &msg, sizeof(data));

    global::final.v = target.speed_mps;
    global::final.gear = target.gear;
    global::final.acc = 0.0;
    global::report.gear_shifting = target.shifting;
    log_tx_frame(HAIMA_W10_MOD_DRIVE_CMD0_FRAME_ID, data, !global::marker.ecu_send.load());
    return data;
}

// Body 0x170：遥控一直在发，智驾之前缺这帧。换挡期发全 0 与遥控一致，
// 保持/蠕行期按 platform 是否请求控制给 lamp active（自动灯后续按需再点亮）。
// 与 drive/brake/steer 同口径：共用纵向快照的 shifting。
uint8_t *send_body_cmd() {
    static haima_w10_mod_body_cmd_t msg{};
    static uint8_t counter = 0;
    static const bool initialized = [] { return haima_w10_mod_body_cmd_init(&msg) == 0; }();
    (void)initialized;

    const bool clone_shift = is_clone_shift(shared_longitudinal().target.shifting);
    if (clone_shift) {
        msg.mod_lamp_cmd_active = 0;
        msg.mod_head_lamp_cmd = 0;
        msg.mod_dbl_flash_lamp_cmd = 0;
        msg.mod_turn_l_lamp_cmd = 0;
        msg.mod_turn_r_lamp_cmd = 0;
        msg.mod_back_lamp_cmd = 0;
        msg.mod_run_lamp_cmd = 0;
        msg.mod_brk_lamp_cmd = 0;
        msg.mod_fog_lamp_cmd = 0;
        msg.mod_width_lamp_cmd = 0;
        msg.mod_high_beam_lamp_cmd = 0;
        msg.mod_auto_lamp_cmd = 0;
        msg.mod_exhbtn_mode_lamp_cmd = 0;
    } else {
        msg.mod_lamp_cmd_active = platform_requests_control() ? 1 : 0;
        msg.mod_head_lamp_cmd = 0;
        msg.mod_dbl_flash_lamp_cmd = 0;
        msg.mod_turn_l_lamp_cmd = 0;
        msg.mod_turn_r_lamp_cmd = 0;
        msg.mod_back_lamp_cmd = 0;
        msg.mod_run_lamp_cmd = 0;
        msg.mod_brk_lamp_cmd = 0;
        msg.mod_fog_lamp_cmd = 0;
        msg.mod_width_lamp_cmd = 0;
        msg.mod_high_beam_lamp_cmd = 0;
        msg.mod_auto_lamp_cmd = 0;
        msg.mod_exhbtn_mode_lamp_cmd = 0;
    }
    msg.mod_lamp_cmd_roll_cnt = counter;
    counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
    msg.mod_lamp_cmd_checksum = 0;

    static uint8_t data[8];
    if (haima_w10_mod_body_cmd_pack(data, &msg, sizeof(data)) < 0) {
        return nullptr;
    }
    msg.mod_lamp_cmd_checksum = checksum_placeholder(data);
    haima_w10_mod_body_cmd_pack(data, &msg, sizeof(data));
    log_tx_frame(HAIMA_W10_MOD_BODY_CMD_FRAME_ID, data, !global::marker.ecu_send.load());
    return data;
}

uint8_t brake_status_data[8];
void recv_brake_status() {
    if (!checksum_valid_placeholder(brake_status_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_BRAKE_STATUS_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_BrakeStatus checksum invalid");
        }
        return;
    }
    haima_w10_cgw_brake_status_t msg{};
    if (haima_w10_cgw_brake_status_unpack(&msg, brake_status_data, sizeof(brake_status_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_BRAKE_STATUS_FRAME_ID, msg.cgw_brk_st_roll_cnt);
    global::report.mode.brake = work_mode_to_report(msg.cgw_ehb_work_mode);
    last_ehb_work_mode.store(msg.cgw_ehb_work_mode);
    global::report.brake =
        haima_w10_cgw_brake_status_cgw_ehb_brk_pedpos_decode(msg.cgw_ehb_brk_pedpos);
    last_brk_presur.store(haima_w10_cgw_brake_status_cgw_ehb_brk_presur_decode(msg.cgw_ehb_brk_presur));
    last_tcs_function_st.store(
        static_cast<int>(haima_w10_cgw_brake_status_cgw_tcs_function_st_decode(msg.cgw_tcs_function_st)));
    last_abs_function_st.store(
        static_cast<int>(haima_w10_cgw_brake_status_cgw_abs_function_st_decode(msg.cgw_abs_function_st)));
}

uint8_t park_status_data[8];
void recv_park_status() {
    if (!checksum_valid_placeholder(park_status_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_PARK_STATUS_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_ParkStatus checksum invalid");
        }
        return;
    }
    haima_w10_cgw_park_status_t msg{};
    if (haima_w10_cgw_park_status_unpack(&msg, park_status_data, sizeof(park_status_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_PARK_STATUS_FRAME_ID, msg.cgw_park_roll_cnt);
    global::report.mode.park = work_mode_to_report(msg.cgw_park_work_mode);
    last_park_work_mode.store(msg.cgw_park_work_mode);
    global::report.park = msg.cgw_park_st != 0;
    park_engaged = msg.cgw_park_st != 0;
}

uint8_t steer_status_data[8];
void recv_steer_status() {
    if (!checksum_valid_placeholder(steer_status_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_STEER_STATUS_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_SteerStatus checksum invalid");
        }
        return;
    }
    haima_w10_cgw_steer_status_t msg{};
    if (haima_w10_cgw_steer_status_unpack(&msg, steer_status_data, sizeof(steer_status_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_STEER_STATUS_FRAME_ID, msg.cgw_str_st_roll_cnt);
    const double protocol_angle_deg =
        haima_w10_cgw_steer_status_cgw_eps_str_whl_angle_decode(msg.cgw_eps_str_whl_angle);
    const double front_angle_rad = math_radians((protocol_angle_deg - kSteerOffsetDeg) / kSteerSign);
    const double angle_speed_degps =
        haima_w10_cgw_steer_status_cgw_eps_whl_spd_decode(msg.cgw_eps_whl_spd);

    global::report.mode.steer = work_mode_to_report(msg.cgw_eps_work_mode);
    last_eps_work_mode.store(msg.cgw_eps_work_mode);
    global::report.angle = front_angle_rad;
    global::report.steer = front_angle_rad;
    k_from_steer.store(std::tan(front_angle_rad) / Config::wheel_base);
    t_steer_ns.store(get_now_ns());
    arbitrate_k();
    global::report.angle_velocity = math_radians(angle_speed_degps / kSteerSign);
    global::report.steer_speed = angle_speed_degps / kSteerSign;
    global::report.steer_torque =
        haima_w10_cgw_steer_status_cgw_eps_str_trq_decode(msg.cgw_eps_str_trq);
}

uint8_t drive_status_data[8];
void recv_drive_status() {
    if (!checksum_valid_placeholder(drive_status_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_DRIVE_STATUS0_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_DriveStatus0 checksum invalid");
        }
        return;
    }
    haima_w10_cgw_drive_status0_t msg{};
    if (haima_w10_cgw_drive_status0_unpack(&msg, drive_status_data, sizeof(drive_status_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_DRIVE_STATUS0_FRAME_ID, msg.cgw_drv_st0_roll_cnt);
    const auto mode = work_mode_to_report(msg.cgw_mcu_work_mode);
    last_mcu_work_mode.store(msg.cgw_mcu_work_mode);
    global::report.mode.speed = mode;
    global::report.mode.throttle = mode;
    global::report.mode.gear = mode;
    global::report.gear_mode = protocol_to_gear(msg.cgw_mcu_gear_act);
    global::report.throttle =
        haima_w10_cgw_drive_status0_cgw_mcu_throt_act_decode(msg.cgw_mcu_throt_act);
    global::report.engine.rpm =
        haima_w10_cgw_drive_status0_cgw_mcu_mtr_spd_decode(msg.cgw_mcu_mtr_spd);
}

uint8_t drive_status1_data[8];
void recv_drive_status1() {
    if (!checksum_valid_placeholder(drive_status1_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_DRIVE_STATUS1_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_DriveStatus1 checksum invalid");
        }
        return;
    }
    haima_w10_cgw_drive_status1_t msg{};
    if (haima_w10_cgw_drive_status1_unpack(&msg, drive_status1_data, sizeof(drive_status1_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_DRIVE_STATUS1_FRAME_ID, msg.cgw_drv_st1_roll_cnt);
    global::report.engine.torque =
        haima_w10_cgw_drive_status1_cgw_mcu_mtr_torque_act_decode(msg.cgw_mcu_mtr_torque_act);
    feedback::engine_data.torque_peak =
        haima_w10_cgw_drive_status1_cgw_mcu_mtr_torque_peak_decode(msg.cgw_mcu_mtr_torque_peak);
    feedback::engine_data.torque_rated =
        haima_w10_cgw_drive_status1_cgw_mcu_mtr_torque_decode(msg.cgw_mcu_mtr_torque);
}

uint8_t vehicle_state_data[8];
void recv_vehicle_state() {
    if (!checksum_valid_placeholder(vehicle_state_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_VEH_STATE_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_VehState checksum invalid");
        }
        return;
    }
    haima_w10_cgw_veh_state_t msg{};
    if (haima_w10_cgw_veh_state_unpack(&msg, vehicle_state_data, sizeof(vehicle_state_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_VEH_STATE_FRAME_ID, msg.cgw_veh_st_roll_cnt);
    global::report.mode.vehicle = work_mode_to_report(msg.cgw_veh_run_mode);
    last_veh_run_mode.store(msg.cgw_veh_run_mode);
    const bool emergency_stop = msg.cgw_veh_emgcy_swh_st != 0 || msg.cgw_ad_emgcy_stop_st != 0;
    const bool can_bus_off = msg.cgw_can_bus_off_st != 0;
    const bool power_up_inhibit = msg.cgw_pwr_up_inhibit_flt != 0;
    const bool vehicle_level3 = msg.cgw_veh_err_level >= 3;
    const bool mcu_bad = msg.cgw_mcu_err_level >= 3;
    const bool ehb_bad = msg.cgw_ehb_err_level >= 3;
    const bool eps_bad = msg.cgw_eps_err_level >= 3;
    const bool epb_bad = msg.cgw_epb_err_level >= 3;
    longitudinal_fault = mcu_bad || ehb_bad || vehicle_level3 || emergency_stop || can_bus_off ||
                         power_up_inhibit;
    steering_fault = eps_bad || vehicle_level3 || emergency_stop || can_bus_off || power_up_inhibit;
    park_fault = epb_bad || vehicle_level3 || emergency_stop || can_bus_off || power_up_inhibit;
    severe_vehicle_fault = longitudinal_fault.load() || steering_fault.load() || park_fault.load();
    global::marker.platform_internal_error = severe_vehicle_fault.load();
    update_confirmation_states();
    if (msg.cgw_veh_run_lock_rsn == 1) {
        charge_interlock = true;
    }
}

uint8_t vehicle_dynamic_data[8];
void recv_vehicle_dynamic() {
    if (!checksum_valid_placeholder(vehicle_dynamic_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_VEH_DYNC_STATE_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_VehDyncState checksum invalid");
        }
        return;
    }
    haima_w10_cgw_veh_dync_state_t msg{};
    if (haima_w10_cgw_veh_dync_state_unpack(&msg, vehicle_dynamic_data, sizeof(vehicle_dynamic_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_VEH_DYNC_STATE_FRAME_ID, msg.cgw_veh_dync_roll_cnt);
    global::report.v =
        haima_w10_cgw_veh_dync_state_cgw_veh_longtdnal_spd_decode(msg.cgw_veh_longtdnal_spd) / 3.6;
    global::report.acc =
        haima_w10_cgw_veh_dync_state_cgw_veh_longtdnal_acc_spd_decode(msg.cgw_veh_longtdnal_acc_spd);
    k_from_dyn.store(haima_w10_cgw_veh_dync_state_cgw_veh_curvture_decode(msg.cgw_veh_curvture));
    t_dyn_ns.store(get_now_ns());
    arbitrate_k();
}

uint8_t battery_status_data[8];
void recv_battery_status() {
    if (!checksum_valid_placeholder(battery_status_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_BAT_STATUS_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_BatStatus checksum invalid");
        }
        return;
    }
    haima_w10_cgw_bat_status_t msg{};
    if (haima_w10_cgw_bat_status_unpack(&msg, battery_status_data, sizeof(battery_status_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_BAT_STATUS_FRAME_ID, msg.cgw_bat_info_roll_cnt);
    global::report.battery.soc =
        haima_w10_cgw_bat_status_cgw_bms_veh_bat_soc_decode(msg.cgw_bms_veh_bat_soc);
    global::report.battery.voltage =
        haima_w10_cgw_bat_status_cgw_bms_bat_volt_decode(msg.cgw_bms_bat_volt);
    global::report.battery.current =
        haima_w10_cgw_bat_status_cgw_bms_bat_curt_decode(msg.cgw_bms_bat_curt);
    global::report.battery.temperature =
        haima_w10_cgw_bat_status_cgw_bms_bat_temp_decode(msg.cgw_bms_bat_temp);
    const bool charging = msg.cgw_bms_chg_connect_st != 0 || msg.cgw_bms_chg_st != 0;
    if (charging) {
        charge_interlock = true;
    } else if (msg.cgw_bms_chg_connect_st == 0 && msg.cgw_bms_chg_st == 0) {
        bool locked_by_veh = false;
        if (checksum_valid_placeholder(vehicle_state_data)) {
            haima_w10_cgw_veh_state_t veh{};
            if (haima_w10_cgw_veh_state_unpack(&veh, vehicle_state_data, sizeof(vehicle_state_data)) == 0) {
                locked_by_veh = veh.cgw_veh_run_lock_rsn == 1;
            }
        }
        if (!locked_by_veh) {
            charge_interlock = false;
        }
    }
}

uint8_t general_status_data[8];
uint8_t body_status_data[8];
uint8_t fr_whl_spd_data[8];
uint8_t rr_whl_spd_data[8];
uint8_t ft_tire_state_data[8];
uint8_t rr_tire_state_data[8];
uint8_t trip_meter_data[8];
void recv_general_status() {
    if (!checksum_valid_placeholder(general_status_data)) {
        if (checksum_warn_throttled(HAIMA_W10_VCU_GENERAL_STATUS_1_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 VCU_General_Status_1 checksum invalid");
        }
        return;
    }
    haima_w10_vcu_general_status_1_t msg{};
    if (haima_w10_vcu_general_status_1_unpack(&msg, general_status_data, sizeof(general_status_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_VCU_GENERAL_STATUS_1_FRAME_ID, msg.veh_rdy_rll_cnt);
    // 0x50 缺帧（READY 前不发）时不再永久拉死 all_ecu_recv_normal，由本函数自行超时判断。
    general_status_seen = true;
    if (msg.bcu_chrg_sts == 1 || msg.bcu_chrg_sts == 2 || msg.bcu_chrg_sts == 3) {
        charge_interlock = true;
    }
}

// 0x20A BodyStatus：灯反馈，只解进 report，不参与使能/健康门。
void recv_body_status() {
    if (!checksum_valid_placeholder(body_status_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_BODY_STATUS_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_BodyStatus checksum invalid");
        }
        return;
    }
    haima_w10_cgw_body_status_t msg{};
    if (haima_w10_cgw_body_status_unpack(&msg, body_status_data, sizeof(body_status_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_BODY_STATUS_FRAME_ID, msg.cgw_body_status_roll_cnt);
    auto &body = feedback::body_data;
    body.acost_optic_work_mode = msg.cgw_acost_optic_work_mode;
    body.head_lamp = msg.cgw_head_lamp_st != 0;
    body.dbl_flash_lamp = msg.cgw_dbl_flash_lamp_st != 0;
    body.turn_l_lamp = msg.cgw_turn_l_lamp_st != 0;
    body.turn_r_lamp = msg.cgw_turn_r_lamp_st != 0;
    body.back_lamp = msg.cgw_back_lamp_st != 0;
    body.run_lamp = msg.cgw_run_lamp_st != 0;
    body.brk_lamp = msg.cgw_brk_lamp_st != 0;
    body.fog_lamp = msg.cgw_fog_lamp_st != 0;
    body.width_lamp = msg.cgw_width_lamp_st != 0;
    body.high_beam_lamp = msg.cgw_high_beam_lamp_st != 0;
    body.auto_lamp = msg.cgw_auto_lamp_st != 0;
    body.exhbtn_mode = msg.cgw_exhbtn_mode_st != 0;
}

// 0x2C6 前轮速：只解进 report，不参与使能/健康门。
void recv_fr_whl_spd() {
    if (!checksum_valid_placeholder(fr_whl_spd_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_VEH_FR_WHL_SPD_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_VehFrWhlSpd checksum invalid");
        }
        return;
    }
    haima_w10_cgw_veh_fr_whl_spd_t msg{};
    if (haima_w10_cgw_veh_fr_whl_spd_unpack(&msg, fr_whl_spd_data, sizeof(fr_whl_spd_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_VEH_FR_WHL_SPD_FRAME_ID, msg.cgw_ft_whl_spd_roll_cnt);
    auto &wheel = feedback::wheel_speed_data;
    wheel.front_left = haima_w10_cgw_veh_fr_whl_spd_cgw_veh_lf_ft_whl_spd_decode(msg.cgw_veh_lf_ft_whl_spd);
    wheel.front_right =
        haima_w10_cgw_veh_fr_whl_spd_cgw_veh_rt_ft_whl_spd_decode(msg.cgw_veh_rt_ft_whl_spd);
    wheel.front_left_valid = msg.cgw_veh_lf_ft_whl_spd_valid != 0;
    wheel.front_right_valid = msg.cgw_veh_rt_ft_whl_spd_valid != 0;
}

// 0x2C7 后轮速：只解进 report，不参与使能/健康门。
void recv_rr_whl_spd() {
    if (!checksum_valid_placeholder(rr_whl_spd_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_VEH_RR_WHL_SPD_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_VehRrWhlSpd checksum invalid");
        }
        return;
    }
    haima_w10_cgw_veh_rr_whl_spd_t msg{};
    if (haima_w10_cgw_veh_rr_whl_spd_unpack(&msg, rr_whl_spd_data, sizeof(rr_whl_spd_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_VEH_RR_WHL_SPD_FRAME_ID, msg.cgw_rr_whl_spd_roll_cnt);
    auto &wheel = feedback::wheel_speed_data;
    wheel.rear_left = haima_w10_cgw_veh_rr_whl_spd_cgw_veh_lf_rr_whl_spd_decode(msg.cgw_veh_lf_rr_whl_spd);
    wheel.rear_right =
        haima_w10_cgw_veh_rr_whl_spd_cgw_veh_rt_rr_whl_spd_decode(msg.cgw_veh_rt_rr_whl_spd);
    wheel.rear_left_valid = msg.cgw_veh_lf_rr_whl_spd_valid != 0;
    wheel.rear_right_valid = msg.cgw_veh_rt_rr_whl_spd_valid != 0;
}

// 0x24A 前胎压/温：只解进 report，不参与使能/健康门。
void recv_ft_tire_state() {
    if (!checksum_valid_placeholder(ft_tire_state_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_FT_TIRE_STATE_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_FtTireState checksum invalid");
        }
        return;
    }
    haima_w10_cgw_ft_tire_state_t msg{};
    if (haima_w10_cgw_ft_tire_state_unpack(&msg, ft_tire_state_data, sizeof(ft_tire_state_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_FT_TIRE_STATE_FRAME_ID, msg.cgw_ft_tire_state_roll_cnt);
    auto &tire = feedback::tire_state_data;
    tire.front_left.pressure =
        haima_w10_cgw_ft_tire_state_cgw_lf_ft_tire_pressure_decode(msg.cgw_lf_ft_tire_pressure);
    tire.front_left.temperature = haima_w10_cgw_ft_tire_state_cgw_lf_ft_tire_temp_decode(msg.cgw_lf_ft_tire_temp);
    tire.front_right.pressure =
        haima_w10_cgw_ft_tire_state_cgw_rt_ft_tire_pressure_decode(msg.cgw_rt_ft_tire_pressure);
    tire.front_right.temperature =
        haima_w10_cgw_ft_tire_state_cgw_rt_ft_tire_temp_decode(msg.cgw_rt_ft_tire_temp);
}

// 0x2A1 后胎压/温：只解进 report，不参与使能/健康门。
void recv_rr_tire_state() {
    if (!checksum_valid_placeholder(rr_tire_state_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_RR_TIRE_STATE_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_RrTireState checksum invalid");
        }
        return;
    }
    haima_w10_cgw_rr_tire_state_t msg{};
    if (haima_w10_cgw_rr_tire_state_unpack(&msg, rr_tire_state_data, sizeof(rr_tire_state_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_RR_TIRE_STATE_FRAME_ID, msg.cgw_rr_tire_state_roll_cnt);
    auto &tire = feedback::tire_state_data;
    tire.rear_left.pressure =
        haima_w10_cgw_rr_tire_state_cgw_lf_rr_tire_pressure_decode(msg.cgw_lf_rr_tire_pressure);
    tire.rear_left.temperature = haima_w10_cgw_rr_tire_state_cgw_lf_rr_tire_temp_decode(msg.cgw_lf_rr_tire_temp);
    tire.rear_right.pressure =
        haima_w10_cgw_rr_tire_state_cgw_rt_rr_tire_pressure_decode(msg.cgw_rt_rr_tire_pressure);
    tire.rear_right.temperature =
        haima_w10_cgw_rr_tire_state_cgw_rt_rr_tire_temp_decode(msg.cgw_rt_rr_tire_temp);
}

// 0x26A 里程：只解进 report，不参与使能/健康门。
void recv_trip_meter() {
    if (!checksum_valid_placeholder(trip_meter_data)) {
        if (checksum_warn_throttled(HAIMA_W10_CGW_TOTAL_TRIP_METER_FRAME_ID)) {
            spdlog::warn("HAIMA_W10 CGW_TotalTripMeter checksum invalid");
        }
        return;
    }
    haima_w10_cgw_total_trip_meter_t msg{};
    if (haima_w10_cgw_total_trip_meter_unpack(&msg, trip_meter_data, sizeof(trip_meter_data)) != 0) {
        return;
    }
    roll_gap_observe(HAIMA_W10_CGW_TOTAL_TRIP_METER_FRAME_ID, msg.cgw_total_trip_odo_roll_cnt);
    feedback::trip_data.remain_mileage =
        haima_w10_cgw_total_trip_meter_cgw_remain_mileage_decode(msg.cgw_remain_mileage);
    feedback::trip_data.total_odo_meter =
        haima_w10_cgw_total_trip_meter_cgw_total_odo_meter_decode(msg.cgw_total_odo_meter);
}

void prepare_vs(autonomous_proto::VehicleState &vs) {
    vs.Clear();
    default_prepare_vs_basic(vs);
    default_prepare_vs_engine(vs);
    default_prepare_vs_battery(vs);
    default_prepare_vs_info(vs, get_now_ns());

    const auto &r = global::report;
    // 扩展位约定：index 0 是 default_prepare_vs_basic 的原语义值，写入顺序与 bridge/上位机解析约定严格一致。

    // additional speed-related data: v[1..15]
    // 四轮轮速 km/h FL/FR/RL/RR
    vs.add_v(feedback::wheel_speed_data.front_left.load());
    vs.add_v(feedback::wheel_speed_data.front_right.load());
    vs.add_v(feedback::wheel_speed_data.rear_left.load());
    vs.add_v(feedback::wheel_speed_data.rear_right.load());
    // 四轮轮速有效性 0/1 FL/FR/RL/RR
    vs.add_v(feedback::wheel_speed_data.front_left_valid.load() ? 1.0 : 0.0);
    vs.add_v(feedback::wheel_speed_data.front_right_valid.load() ? 1.0 : 0.0);
    vs.add_v(feedback::wheel_speed_data.rear_left_valid.load() ? 1.0 : 0.0);
    vs.add_v(feedback::wheel_speed_data.rear_right_valid.load() ? 1.0 : 0.0);
    // 实际挡位 / 换挡中 / 命令挡位（档位为 Gear_Mode 枚举：N=1 D=2 R=3）
    vs.add_v(static_cast<double>(global::final.gear.load()));
    vs.add_v(static_cast<double>(r.gear_mode.load()));
    vs.add_v(r.gear_shifting.load() ? 1.0 : 0.0);
    // 剩余里程 km / 总里程 km
    vs.add_v(feedback::trip_data.remain_mileage.load());
    vs.add_v(feedback::trip_data.total_odo_meter.load());

    // additional throttle-related data: throttle[1]
    vs.add_throttle(global::final.throttle.load());
    vs.add_throttle(feedback::engine_data.torque_peak.load());
    vs.add_throttle(feedback::engine_data.torque_rated.load());

    // additional brake-related data: brake[1..12]
    vs.add_brake(global::final.brake.load());
    // EHB 制动压力 bar
    vs.add_brake(last_brk_presur.load());
    // EHB 工作模式原值 / EPB 工作模式原值 / 驻车状态 0/1
    vs.add_brake(park_engaged.load() ? 1.0 : 0.0);
    vs.add_brake(static_cast<double>(last_park_work_mode.load()));
    vs.add_brake(static_cast<double>(last_ehb_work_mode.load()));
    // TCS / ABS 功能状态 原值 0..3
    vs.add_acc(static_cast<double>(last_tcs_function_st.load()));
    vs.add_acc(static_cast<double>(last_abs_function_st.load()));
    // 四轮胎温 C FL/FR/RL/RR
    vs.add_brake(feedback::tire_state_data.front_left.temperature.load());
    vs.add_brake(feedback::tire_state_data.front_right.temperature.load());
    vs.add_brake(feedback::tire_state_data.rear_left.temperature.load());
    vs.add_brake(feedback::tire_state_data.rear_right.temperature.load());
    // 四轮胎压 kPa FL/FR/RL/RR
    vs.add_brake(feedback::tire_state_data.front_left.pressure.load());
    vs.add_brake(feedback::tire_state_data.front_right.pressure.load());
    vs.add_brake(feedback::tire_state_data.rear_left.pressure.load());
    vs.add_brake(feedback::tire_state_data.rear_right.pressure.load());

    // additional status-related data: acc[1..23]
    // acost 光工作模式
    vs.add_acc(static_cast<double>(feedback::body_data.acost_optic_work_mode.load()));
    // 灯状态 0/1: head/dbl_flash/turn_l/turn_r/back/run/brk/fog/width/high_beam/auto/exhbtn
    vs.add_acc(feedback::body_data.head_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.dbl_flash_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.turn_l_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.turn_r_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.back_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.run_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.brk_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.fog_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.width_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.high_beam_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.auto_lamp.load() ? 1.0 : 0.0);
    vs.add_acc(feedback::body_data.exhbtn_mode.load() ? 1.0 : 0.0);
    // MCU / EPS / 整车 RunMode 原值
    vs.add_acc(static_cast<double>(last_mcu_work_mode.load()));
    vs.add_acc(static_cast<double>(last_eps_work_mode.load()));
    vs.add_acc(static_cast<double>(last_veh_run_mode.load()));
    // 故障/互锁 0/1
    vs.add_acc(longitudinal_fault.load() ? 1.0 : 0.0);
    vs.add_acc(steering_fault.load() ? 1.0 : 0.0);
    vs.add_acc(park_fault.load() ? 1.0 : 0.0);
    vs.add_acc(charge_interlock.load() ? 1.0 : 0.0);
    vs.add_acc(severe_vehicle_fault.load() ? 1.0 : 0.0);
}

const char *confirm_string(SubsystemConfirm confirm) {
    switch (confirm) {
        case SubsystemConfirm::kRequesting:
            return "requesting";
        case SubsystemConfirm::kConfirmed:
            return "confirmed";
        case SubsystemConfirm::kDegraded:
            return "degraded";
        default:
            return "unknown";
    }
}

void add_on_display() {
    const auto now_ns = get_now_ns();
    // 逐门打点：任何一次进不去，必须能说出唯一一个 false 的门。
    const bool auto_sw = global::marker.enable.autonomous.load();
    const bool upr_steer = global::marker.enable.steer.load();
    const bool upr_speed = global::marker.enable.speed.load();
    const bool upr_gear = global::marker.enable.gear.load();
    const bool upr_thr = global::marker.enable.throttle.load();
    const bool upr_brk = global::marker.enable.brake.load();
    const bool upr_park = global::marker.enable.park.load();
    const bool ctrl_mode_ok = global::control.mode.load() == autonomous_proto::Control_Mode_Value_autonomous;
    const int direction = global::control.direction.load();
    const bool direction_ok =
        direction == autonomous_proto::Control_Direction_Value_forward ||
        direction == autonomous_proto::Control_Direction_Value_backward ||
        direction == autonomous_proto::Control_Direction_Value_neutral;
    const bool ctrl_recv_ok = duration_check(global::marker.last_control_recv_ns, 200, now_ns);
    const int64_t ctrl_age_ms =
        global::marker.last_control_recv_ns > 0
            ? (now_ns - global::marker.last_control_recv_ns) / ns_per_ms
            : -1;
    const bool send_on = global::marker.ecu_send.load();
    fmt::print("steer front deg: {:.2f} | k: {:.4f} (dyn:{:.4f} str:{:.4f}) | v: {:.2f} m/s\n",
               math_degrees(global::report.steer.load()), global::report.k.load(),
               k_from_dyn.load(), k_from_steer.load(), global::report.v.load());
    fmt::print("gear: {} shifting: {} park_engaged: {}\n",
               autonomous_proto::vehicle_state_gear_string(
                   static_cast<autonomous_proto::VehicleState_Gear_Mode>(global::report.gear_mode.load())),
               global::report.gear_shifting.load(), park_engaged.load());
    fmt::print("mode veh: {} steer: {} speed: {} gear: {}\n",
               autonomous_proto::vehicle_state_mode_string(
                   static_cast<autonomous_proto::VehicleState_Mode_Enum>(global::report.mode.vehicle.load())),
               autonomous_proto::vehicle_state_mode_string(
                   static_cast<autonomous_proto::VehicleState_Mode_Enum>(global::report.mode.steer.load())),
               autonomous_proto::vehicle_state_mode_string(
                   static_cast<autonomous_proto::VehicleState_Mode_Enum>(global::report.mode.speed.load())),
               autonomous_proto::vehicle_state_mode_string(
                   static_cast<autonomous_proto::VehicleState_Mode_Enum>(global::report.mode.gear.load())));
    fmt::print("gate auto:{} mode:{} dir:{}({}) ctrl_age:{}ms ecu_send:{} all_ecu:{}\n", auto_sw,
               ctrl_mode_ok, direction_ok, direction, ctrl_age_ms, send_on,
               global::marker.all_ecu_recv_normal);
    fmt::print("gate sw steer:{} speed:{} gear:{} thr:{} brk:{} park:{} internal_err:{}\n", upr_steer,
               upr_speed, upr_gear, upr_thr, upr_brk, upr_park,
               global::marker.platform_internal_error.load());
    for (auto &recver : EcuInterfaceCanet::recvers) {
        const int64_t age_ms = recver.last_ns.load() > 0 ? (now_ns - recver.last_ns.load()) / ns_per_ms : -1;
        fmt::print("gate can {:08X} fresh:{} age:{}ms cnt:{}\n", recver.can_id,
                   recver.check_pass ? "Y" : "N", age_ms, recver.recv_count.load());
    }
    fmt::print("charge_interlock: {} severe_fault: {} lon_fault: {} str_fault: {} park_fault: {}\n",
               charge_interlock.load(), severe_vehicle_fault.load(), longitudinal_fault.load(),
               steering_fault.load(), park_fault.load());
    fmt::print("req_ctrl: {} owns: {} allowed: {} lon_en: {} str_en: {} park_en: {}\n",
               platform_requests_control(), platform_owns_control(), control_allowed(),
               longitudinal_enable(), steering_enable(), park_enable());
    fmt::print("lon_cmd: {} str_cmd: {} lon_confirm: {} str_confirm: {} park_confirm: {}\n",
               longitudinal_command_allowed(), steering_command_allowed(),
               confirm_string(longitudinal_confirm.load()), confirm_string(steering_confirm.load()),
               confirm_string(park_confirm.load()));
    fmt::print("workmode raw ehb:{} eps:{} mcu:{} park:{} veh:{} general_seen:{}\n",
               last_ehb_work_mode.load(), last_eps_work_mode.load(), last_mcu_work_mode.load(),
               last_park_work_mode.load(), last_veh_run_mode.load(), general_status_seen);
    fmt::print("brake feed brk_presur:{:.0f}bar tcs:{} abs:{}\n", last_brk_presur.load(),
               last_tcs_function_st.load(), last_abs_function_st.load());
    fmt::print("clone_shift:{} creep_dist:{:.2f}m creep_done:{} fence:{} fenable:{}\n",
               is_clone_shift(global::report.gear_shifting.load()), g_creep_dist_m.load(),
               g_creep_done.load(),
               (creep_fence_enabled() &&
                (g_creep_done.load() || g_creep_dist_m.load() >= kCreepFenceDistM)),
               creep_fence_enabled());
    fmt::print("rprime:{} hold6:{:.1f}% hold{}ms dwell{}ms\n", rprime_stage_string(g_rprime_stage),
               kRPrimeHoldPedpos, kRPrimeHoldMs, kRPrimeNDwellMs);
}

}  // namespace

int main(int argc, char **argv) {
    autonomous_config.Init(argc, argv, AutonomousConfig::Module::communication_utilities);
    autonomous_log.Init(autonomous_config.communication);
    if (!Config::Load()) {
        spdlog::critical("HAIMA_W10 config load failed");
        return 1;
    }
    if (!EcuInterfaceCanet::Init()) {
        spdlog::critical("HAIMA_W10 ECU interface init failed");
        return 1;
    }
    if (!CommandServer::Init()) {
        spdlog::critical("HAIMA_W10 command server init failed");
        return 1;
    }

    if (!creep_fence_enabled() || creep_timeout_disabled()) {
        spdlog::warn("HAIMA_W10 creep fence debug config: fence={} timeout_disabled={}",
                     creep_fence_enabled(), creep_timeout_disabled());
    }

    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_BRAKE_STATUS_FRAME_ID, recv_brake_status,
                                     brake_status_data, HAIMA_W10_CGW_BRAKE_STATUS_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_PARK_STATUS_FRAME_ID, recv_park_status,
                                     park_status_data, HAIMA_W10_CGW_PARK_STATUS_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_STEER_STATUS_FRAME_ID, recv_steer_status,
                                     steer_status_data, HAIMA_W10_CGW_STEER_STATUS_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_DRIVE_STATUS0_FRAME_ID, recv_drive_status,
                                     drive_status_data, HAIMA_W10_CGW_DRIVE_STATUS0_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_DRIVE_STATUS1_FRAME_ID, recv_drive_status1,
                                     drive_status1_data, HAIMA_W10_CGW_DRIVE_STATUS1_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_VEH_STATE_FRAME_ID, recv_vehicle_state,
                                     vehicle_state_data, kVehStateTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_VEH_DYNC_STATE_FRAME_ID, recv_vehicle_dynamic,
                                     vehicle_dynamic_data,
                                     HAIMA_W10_CGW_VEH_DYNC_STATE_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_BAT_STATUS_FRAME_ID, recv_battery_status,
                                     battery_status_data, kVehStateTimeoutMs);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_VCU_GENERAL_STATUS_1_FRAME_ID, recv_general_status,
                                     general_status_data,
                                     HAIMA_W10_VCU_GENERAL_STATUS_1_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_BODY_STATUS_FRAME_ID, recv_body_status,
                                     body_status_data,
                                     HAIMA_W10_CGW_BODY_STATUS_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_VEH_FR_WHL_SPD_FRAME_ID, recv_fr_whl_spd,
                                     fr_whl_spd_data,
                                     HAIMA_W10_CGW_VEH_FR_WHL_SPD_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_VEH_RR_WHL_SPD_FRAME_ID, recv_rr_whl_spd,
                                     rr_whl_spd_data,
                                     HAIMA_W10_CGW_VEH_RR_WHL_SPD_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_FT_TIRE_STATE_FRAME_ID, recv_ft_tire_state,
                                     ft_tire_state_data,
                                     HAIMA_W10_CGW_FT_TIRE_STATE_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_RR_TIRE_STATE_FRAME_ID, recv_rr_tire_state,
                                     rr_tire_state_data,
                                     HAIMA_W10_CGW_RR_TIRE_STATE_CYCLE_TIME_MS * 10);
    EcuInterfaceCanet::RegisterRecver(0x08, HAIMA_W10_CGW_TOTAL_TRIP_METER_FRAME_ID, recv_trip_meter,
                                     trip_meter_data,
                                     HAIMA_W10_CGW_TOTAL_TRIP_METER_CYCLE_TIME_MS * 10);

    struct BrakeSender {};
    struct ParkSender {};
    struct SteerSender {};
    struct DriveSender {};
    struct BodySender {};
    EcuInterfaceCanet::RegisterSender<BrakeSender>(0x08, HAIMA_W10_MOD_BRAKE_CMD_FRAME_ID, send_brake_cmd,
                                                  kControlCycleMs);
    EcuInterfaceCanet::RegisterSender<ParkSender>(0x08, HAIMA_W10_MOD_PARK_CMD_FRAME_ID, send_park_cmd,
                                                 kControlCycleMs);
    EcuInterfaceCanet::RegisterSender<SteerSender>(0x08, HAIMA_W10_MOD_STEER_CMD_FRAME_ID, send_steer_cmd,
                                                  kControlCycleMs);
    EcuInterfaceCanet::RegisterSender<DriveSender>(0x08, HAIMA_W10_MOD_DRIVE_CMD0_FRAME_ID, send_drive_cmd,
                                                  kControlCycleMs);
    EcuInterfaceCanet::RegisterSender<BodySender>(0x08, HAIMA_W10_MOD_BODY_CMD_FRAME_ID, send_body_cmd,
                                                 HAIMA_W10_MOD_BODY_CMD_CYCLE_TIME_MS);

    EcuInterfaceCanet::Start();
    CommandServer::Start();
    DefaultDisplay<void(*)()>::SetAddonDisplay(add_on_display);
    MWInterface::Start(prepare_vs, haima_w10_logic_check);
    EcuInterfaceCanet::Stop();
    CommandServer::Stop();
    AutonomousLog::Shutdown();
    return 0;
}
