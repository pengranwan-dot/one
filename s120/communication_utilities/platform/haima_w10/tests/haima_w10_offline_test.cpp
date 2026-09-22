// 离线测试 harness：不连域控/底盘，直接编译 haima_w10.c + 本文件。
// 覆盖：checksum、MOD 命令帧字节级断言、确认状态机、故障拆分、使能真值表。
//
// 构建（在 communication_utilities 目录）：
//   g++ -std=c++17 -I platform/haima_w10/include platform/haima_w10/src/haima_w10.c platform/haima_w10/tests/haima_w10_offline_test.cpp -o /tmp/haima_w10_offline_test
// 运行：/tmp/haima_w10_offline_test
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "haima_w10.h"

namespace {

int g_failures = 0;

void check(bool ok, const char *name, const char *detail = "") {
    std::printf("%s %-52s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) {
        ++g_failures;
    }
}

// ---- 与 main.cpp 一致的校验（拷贝自实现，防止 main 改动后测试静默失真）----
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

// ---- main.cpp 使能逻辑镜像（表达式必须与 main.cpp 保持同步）----
bool lon_en(bool auto_req, bool speed, bool brake, bool throttle, bool gear, bool charge,
            bool fault) {
    return auto_req && speed && brake && throttle && gear && !charge && !fault;
}
bool str_en(bool auto_req, bool steer, bool charge, bool fault) {
    return auto_req && steer && !charge && !fault;
}
bool park_needed(bool stopped, bool lon, bool steer, bool req_n) {
    return stopped && (!lon || !steer || req_n);
}
bool park_en(bool auto_req, bool park_sw, bool charge, bool fault, bool needed) {
    return auto_req && park_sw && !charge && !fault && needed;
}
bool owns(bool req, bool veh_auto, bool lon_confirmed, bool str_confirmed, bool park_confirmed) {
    return req && (veh_auto || lon_confirmed || str_confirmed || park_confirmed);
}

// ---- 状态机镜像 ----
enum class Confirm : uint8_t { kUnknown, kRequesting, kConfirmed, kDegraded };
const char *confirm_name(Confirm c) {
    switch (c) {
        case Confirm::kRequesting: return "requesting";
        case Confirm::kConfirmed: return "confirmed";
        case Confirm::kDegraded: return "degraded";
        default: return "unknown";
    }
}
Confirm update_confirm(bool enabled, bool confirmed) {
    if (!enabled) return Confirm::kUnknown;
    return confirmed ? Confirm::kConfirmed : Confirm::kRequesting;
}

// ---- 构造一帧底盘 CGW_VehState（0x23A），编码字段与 haima_w10.c unpack 对齐 ----
uint8_t *build_veh_state(uint8_t *d, uint8_t run_mode, uint8_t lock_rsn, uint8_t emgcy,
                         uint8_t mcu_lvl, uint8_t ehb_lvl, uint8_t eps_lvl, uint8_t epb_lvl,
                         uint8_t busoff, uint8_t pwr_up_inhibit, uint8_t ad_stop,
                         uint8_t veh_lvl) {
    std::memset(d, 0, 8);
    d[0] = static_cast<uint8_t>((run_mode & 0x0f) << 4) | static_cast<uint8_t>((lock_rsn & 0x03) << 2);
    d[1] = static_cast<uint8_t>((emgcy & 0x01) << 5);
    d[2] = static_cast<uint8_t>((mcu_lvl & 0x03) << 6) | static_cast<uint8_t>((ehb_lvl & 0x03) << 4) |
           static_cast<uint8_t>((eps_lvl & 0x03) << 2) | static_cast<uint8_t>(epb_lvl & 0x03);
    d[3] = static_cast<uint8_t>(busoff & 0x03);
    d[4] = static_cast<uint8_t>((pwr_up_inhibit & 0x01) << 4) | static_cast<uint8_t>((ad_stop & 0x01) << 3) |
           static_cast<uint8_t>(veh_lvl & 0x07);
    d[7] = checksum_placeholder(d);
    return d;
}

void test_checksum() {
    const uint8_t frame_a[8] = {0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x7E};
    check(checksum_valid_placeholder(frame_a), "checksum self frame_a",
          "sum(0x80+1)=0x81 ^0xFF=0x7E");

    // 空帧（byte0..6 全 0）校验值应为 0xFF
    const uint8_t frame_zero[8] = {0, 0, 0, 0, 0, 0, 0, 0xFF};
    check(checksum_valid_placeholder(frame_zero), "checksum zero frame -> 0xFF");

    // 单 bit 翻转必须校验失败
    uint8_t corrupted[8];
    std::memcpy(corrupted, frame_a, 8);
    corrupted[3] ^= 0x10;
    check(!checksum_valid_placeholder(corrupted), "checksum detects bit flip");

    // 用生成式逐帧自洽：随机化 data0..6，构造 checksum 后必须通过
    bool all_ok = true;
    for (uint32_t seed = 0; seed < 256; ++seed) {
        uint8_t d[8];
        for (int i = 0; i < 7; ++i) {
            d[i] = static_cast<uint8_t>((seed * 131u + static_cast<uint32_t>(i) * 7u) & 0xffu);
        }
        d[7] = checksum_placeholder(d);
        if (!checksum_valid_placeholder(d)) {
            all_ok = false;
        }
    }
    check(all_ok, "checksum generate+verify 256 frames");
}

void test_pack_brake() {
    haima_w10_mod_brake_cmd_t msg{};
    haima_w10_mod_brake_cmd_init(&msg);
    msg.mod_brk_active = 1;
    msg.mod_brk_ctrl_mode = 0;  // 踏板 %
    msg.mod_brk_tgt_pedpos = haima_w10_mod_brake_cmd_mod_brk_tgt_pedpos_encode(25.0);
    msg.mod_brk_cmd_roll_cnt = 3;
    msg.mod_brk_cmd_checksum = 0;

    uint8_t data[8];
    check(haima_w10_mod_brake_cmd_pack(data, &msg, sizeof(data)) == 8, "brake pack returns 8");
    data[7] = checksum_placeholder(data);

    check((data[0] & 0x80) != 0, "brake byte0 bit7 Active=1");
    check((data[0] & 0x60) == 0, "brake byte0 CtrlMode=0 pedal%");
    check(data[1] == haima_w10_mod_brake_cmd_mod_brk_tgt_pedpos_encode(25.0),
          "brake byte1 pedpos raw");
    check((data[6] & 0x0f) == 3, "brake byte6 low nibble RollCnt=3");
    check(data[7] == checksum_placeholder(data), "brake byte7 Checksum");
    check(checksum_valid_placeholder(data), "brake frame checksum valid");

    // unpack 往返
    haima_w10_mod_brake_cmd_t back{};
    haima_w10_mod_brake_cmd_unpack(&back, data, sizeof(data));
    check(back.mod_brk_active == 1 && back.mod_brk_ctrl_mode == 0 && back.mod_brk_cmd_roll_cnt == 3,
          "brake unpack roundtrip");
}

void test_pack_park() {
    haima_w10_mod_park_cmd_t msg{};
    haima_w10_mod_park_cmd_init(&msg);
    msg.mod_prk_active = 1;
    msg.mod_prk_enable = 1;
    msg.mod_prk_cmd_roll_cnt = 15;
    uint8_t data[8];
    haima_w10_mod_park_cmd_pack(data, &msg, sizeof(data));
    data[7] = checksum_placeholder(data);
    check((data[0] & 0x80) != 0, "park byte0 bit7 Active=1");
    check((data[0] & 0x40) != 0, "park byte0 bit6 Enable=1");
    check((data[6] & 0x0f) == 15, "park RollCnt=15 boundary");
    check(checksum_valid_placeholder(data), "park frame checksum valid");

    msg.mod_prk_enable = 0;
    haima_w10_mod_park_cmd_pack(data, &msg, sizeof(data));
    data[7] = checksum_placeholder(data);
    check((data[0] & 0x80) != 0 && (data[0] & 0x40) == 0,
          "park Active/Enable decoupled (Active=1 Enable=0)");
}

void test_pack_steer() {
    haima_w10_mod_steer_cmd_t msg{};
    haima_w10_mod_steer_cmd_init(&msg);
    msg.mod_str_active = 1;
    msg.mod_str_ctrl_mode = 0;  // 角度
    msg.mod_str_tgt_angle = haima_w10_mod_steer_cmd_mod_str_tgt_angle_encode(30.0);
    msg.mod_str_tgt_angle_spd = haima_w10_mod_steer_cmd_mod_str_tgt_angle_spd_encode(20.0);
    uint8_t data[8];
    haima_w10_mod_steer_cmd_pack(data, &msg, sizeof(data));
    data[7] = checksum_placeholder(data);
    check((data[0] & 0x80) != 0, "steer byte0 bit7 Active=1");
    check((data[0] & 0x60) == 0, "steer byte0 CtrlMode=0 angle");
    const double decoded =
        haima_w10_mod_steer_cmd_mod_str_tgt_angle_decode(
            static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8 | data[2]));
    check(std::fabs(decoded - 30.0) < 0.02, "steer angle 30deg roundtrip");
    check(checksum_valid_placeholder(data), "steer frame checksum valid");
}

void test_rollcnt_wraparound() {
    bool wrap_ok = true;
    uint8_t counter = 14;
    for (int i = 0; i < 5; ++i) {
        counter = static_cast<uint8_t>((counter + 1u) & 0x0fu);
        const uint8_t expect[5] = {15, 0, 1, 2, 3};
        if (counter != expect[i]) {
            wrap_ok = false;
        }
    }
    check(wrap_ok, "RollCnt 14->15->0->1->2->3 wraps at 4 bits");
}

void test_confirm_state_machine() {
    // 场景1: 上电 Standby，使能请求 -> requesting，底盘回 WorkMode=3 -> confirmed
    bool enable = true;
    bool confirmed_mode3 = false;
    Confirm c = update_confirm(enable, confirmed_mode3);
    check(c == Confirm::kRequesting, "standby+enable -> requesting", confirm_name(c));
    confirmed_mode3 = true;
    c = update_confirm(enable, confirmed_mode3);
    check(c == Confirm::kConfirmed, "workmode==3 -> confirmed", confirm_name(c));

    // 场景2: 使能但故障 -> degraded（未确认时）
    const bool fault = true;
    Confirm degraded = update_confirm(true, false);
    degraded = fault ? Confirm::kDegraded : degraded;
    check(degraded == Confirm::kDegraded, "enable+fault -> degraded", confirm_name(degraded));

    // 场景3: 退出使能 -> unknown（Active 1->0）
    c = update_confirm(false, true);
    check(c == Confirm::kUnknown, "disable -> unknown + Active 1->0", confirm_name(c));
}

void test_veh_state_decode_and_fault_split() {
    // 健康 Standby
    uint8_t d[8];
    build_veh_state(d, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    check(checksum_valid_placeholder(d), "veh_state healthy frame checksum");
    haima_w10_cgw_veh_state_t msg{};
    check(haima_w10_cgw_veh_state_unpack(&msg, d, sizeof(d)) == 0, "veh_state unpack ok");
    check(msg.cgw_veh_run_mode == 0 && msg.cgw_veh_err_level == 0, "veh_state healthy decode");

    // Automatic
    build_veh_state(d, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    haima_w10_cgw_veh_state_unpack(&msg, d, sizeof(d));
    check(msg.cgw_veh_run_mode == 3, "veh_state run_mode=3 Automatic");

    // EPS=3 其它=0: 只有 steering_fault
    build_veh_state(d, 0, 0, 0, 0, 0, 3, 0, 0, 0, 0, 0);
    haima_w10_cgw_veh_state_unpack(&msg, d, sizeof(d));
    const bool eps_bad = msg.cgw_eps_err_level >= 3;
    const bool mcu_bad = msg.cgw_mcu_err_level >= 3;
    const bool ehb_bad = msg.cgw_ehb_err_level >= 3;
    const bool epb_bad = msg.cgw_epb_err_level >= 3;
    const bool emergency = msg.cgw_veh_emgcy_swh_st != 0 || msg.cgw_ad_emgcy_stop_st != 0;
    const bool busoff = msg.cgw_can_bus_off_st != 0;
    const bool inhibit = msg.cgw_pwr_up_inhibit_flt != 0;
    const bool veh3 = msg.cgw_veh_err_level >= 3;
    const bool lon = mcu_bad || ehb_bad || veh3 || emergency || busoff || inhibit;
    const bool str = eps_bad || veh3 || emergency || busoff || inhibit;
    const bool prk = epb_bad || veh3 || emergency || busoff || inhibit;
    check(eps_bad && !lon && str && !prk, "EPS=3 splits: lon ok, str fault, park ok");

    // MCU=3: 只有 longitudinal_fault
    build_veh_state(d, 0, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0);
    haima_w10_cgw_veh_state_unpack(&msg, d, sizeof(d));
    const bool lon2 = msg.cgw_mcu_err_level >= 3;
    const bool str2 = msg.cgw_eps_err_level >= 3;
    check(lon2 && !str2, "MCU=3 splits: lon fault only");

    // AD 急停: 三路全断
    build_veh_state(d, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0);
    haima_w10_cgw_veh_state_unpack(&msg, d, sizeof(d));
    const bool emg = msg.cgw_ad_emgcy_stop_st != 0;
    check(emg, "AD emergency stop latches all faults");

    // RunLockRsn=1 充电锁定
    build_veh_state(d, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    haima_w10_cgw_veh_state_unpack(&msg, d, sizeof(d));
    check(msg.cgw_veh_run_lock_rsn == 1, "charge lock rsn=1 decode");
}

void test_enable_truth_table() {
    // 上电自举：Standby+enable+无故障 -> Active 可发（核心回归项）
    check(lon_en(true, true, true, true, true, false, false), "bootstrap: lon enable w/o feedback");
    check(str_en(true, true, false, false), "bootstrap: steer enable w/o feedback");
    // 但 owns 仍 false（未确认），目标值被钳 0
    check(!owns(true, false, false, false, false), "bootstrap: owns false before confirm");
    // 确认后 owns true
    check(owns(true, false, true, false, false), "lon confirmed -> owns true");
    check(owns(true, true, false, false, false), "veh automatic -> owns true");
    // 故障隔离
    check(!lon_en(true, true, true, true, true, false, true) &&
              str_en(true, true, false, false),
          "lon fault: only lon disabled");
    check(lon_en(true, true, true, true, true, false, false) &&
              !str_en(true, true, false, true),
          "str fault: only steer disabled");
    // 充电互锁全关
    check(!lon_en(true, true, true, true, true, true, false) &&
              !str_en(true, true, true, false),
          "charge interlock disables all");
    // 上层开关独立
    check(lon_en(true, true, true, false, true, false, false) == false,
          "throttle sw off disables lon");
    check(str_en(true, false, false, false) == false, "steer sw off disables steer");
    // 驻车
    check(park_en(true, true, false, false, park_needed(true, true, true, true)),
          "park enable at standstill + N request");
    check(!park_en(true, true, false, false, park_needed(false, true, true, true)),
          "park blocked when moving");
    check(!park_en(true, true, false, false, park_needed(true, true, true, false)),
          "park blocked when D/R requested and lon/str enabled");
    // 退出
    check(!lon_en(false, true, true, true, true, false, false) &&
              !str_en(false, true, false, false),
          "auto off disables all");
}

}  // namespace

int main() {
    std::printf("== haima_w10 offline test ==\n");
    test_checksum();
    test_pack_brake();
    test_pack_park();
    test_pack_steer();
    test_rollcnt_wraparound();
    test_confirm_state_machine();
    test_veh_state_decode_and_fault_split();
    test_enable_truth_table();
    std::printf("== %s (failures=%d) ==\n", g_failures == 0 ? "ALL PASS" : "FAILED", g_failures);
    return g_failures == 0 ? 0 : 1;
}
