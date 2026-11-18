// 사용법: livox_mode <명령> [config.json]
//   status       현재 작동 상태 / 온도 / 부팅 후 모드 조회
//   sleep        대기(IDLE) 모드로 전환 (모터 정지)
//   normal       정상 스캔 모드로 전환
//   boot-idle    전원 연결 시 대기 모드로 시작하도록 설정 (라이다에 저장)
//   boot-default 전원 연결 시 바로 스캔 시작 (공장 기본값)
#include "livox_lidar_api.h"
#include "livox_lidar_def.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

static std::string g_cmd;
static std::atomic<int> g_done{0};

static const char* StateName(uint8_t s) {
  switch (s) {
    case 0x01: return "NORMAL(스캔 중)";
    case 0x02: return "IDLE(대기, 모터 정지)";
    case 0x03: return "SLEEP";
    case 0x04: return "ERROR";
    case 0x05: return "POWER-ON SELF TEST";
    case 0x06: return "MOTOR STARTING";
    case 0x07: return "MOTOR STOPPING";
    case 0x08: return "UPGRADE";
    default:   return "UNKNOWN";
  }
}

static void OnQuery(livox_status st, uint32_t, LivoxLidarDiagInternalInfoResponse* r, void*) {
  if (st != kLivoxLidarStatusSuccess || !r || r->ret_code != 0) {
    printf("조회 실패: status=%d ret=%d\n", st, r ? r->ret_code : -1);
    g_done = -1;
    return;
  }
  const uint8_t* p = r->data;
  for (int i = 0; i < r->param_num; ++i) {
    uint16_t key, len;
    memcpy(&key, p, 2);
    memcpy(&len, p + 2, 2);
    const uint8_t* v = p + 4;
    if (key == kKeyCurWorkState) printf("  현재 상태      : %s\n", StateName(v[0]));
    if (key == kKeyWorkMode) printf("  목표 모드      : %s\n", StateName(v[0]));
    if (key == kKeyWorkModeAfterBoot)
      printf("  부팅 후 모드   : %s\n", v[0] == 2 ? "IDLE(대기로 시작)" : v[0] == 1 ? "NORMAL" : "기본값(바로 스캔)");
    if (key == kKeyCoreTemp && len >= 4) {
      int32_t t;
      memcpy(&t, v, 4);
      printf("  내부 코어 온도 : %.1f °C\n", t / 100.0);
    }
    if (key == kKeyCurGlassHeatState) printf("  창 히터 상태   : %u\n", v[0]);
    if (key == kKeyStatusCode || key == kKeyHmsCode) {
      printf("  %s: ", key == kKeyStatusCode ? "상태 코드     " : "HMS 코드      ");
      for (int k = 0; k < len; ++k) printf("%02x", v[k]);
      printf("\n");
    }
    p += 4 + len;
  }
  g_done = 1;
}

static int g_push = 0;
static long JsonInt(const std::string& j, const char* key) {
  auto p = j.find(std::string("\"") + key + "\"");
  if (p == std::string::npos) return -1;
  p = j.find(':', p);
  return strtol(j.c_str() + p + 1, nullptr, 10);
}

static void OnPush(const uint32_t, const uint8_t, const char* info, void*) {
  if (g_cmd != "status" || !info || g_push++ > 0) return;
  std::string j(info);
  printf("  현재 상태   : %s\n", StateName((uint8_t)JsonInt(j, "cur_work_state")));
  printf("  목표 모드   : %s\n", StateName((uint8_t)JsonInt(j, "work_tgt_mode")));
  printf("  코어 온도   : %.1f °C\n", JsonInt(j, "core_temp") / 100.0);
  printf("  진단 상태   : %s\n", JsonInt(j, "lidar_diag_status") == 0 ? "정상" : "이상 있음");
  if (getenv("LIVOX_RAW")) printf("%s\n", info);
  g_done = 1;
}

static void OnResp(livox_status st, uint32_t, LivoxLidarAsyncControlResponse* r, void*) {
  if (st == kLivoxLidarStatusSuccess && r && r->ret_code == 0) {
    printf("OK: %s 적용 완료\n", g_cmd.c_str());
    g_done = 1;
  } else {
    printf("실패: status=%d ret=%d\n", st, r ? r->ret_code : -1);
    g_done = -1;
  }
}

static void OnInfo(const uint32_t handle, const LivoxLidarInfo* info, void*) {
  if (!info) return;
  printf("라이다: SN %s, IP %s\n", info->sn, info->lidar_ip);
  if (g_cmd == "status")
    ;  // 라이다가 1초마다 보내는 상태 메시지(OnPush)로 확인
  else if (g_cmd == "sleep")  // Mid-360 계열은 0x02(IDLE)가 대기 모드
    SetLivoxLidarWorkMode(handle, kLivoxLidarWakeUp, OnResp, nullptr);
  else if (g_cmd == "normal")
    SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, OnResp, nullptr);
  else if (g_cmd == "boot-idle")
    SetLivoxLidarWorkModeAfterBoot(handle, kLivoxLidarWorkModeAfterBootWakeUp, OnResp, nullptr);
  else if (g_cmd == "boot-default")
    SetLivoxLidarWorkModeAfterBoot(handle, kLivoxLidarWorkModeAfterBootDefault, OnResp, nullptr);
}

int main(int argc, char** argv) {
  const char* cmds[] = {"status", "sleep", "normal", "boot-idle", "boot-default"};
  bool ok = false;
  if (argc >= 2)
    for (auto c : cmds) ok |= !strcmp(argv[1], c);
  if (!ok) {
    printf("usage: %s status|sleep|normal|boot-idle|boot-default [config.json]\n", argv[0]);
    return 1;
  }
  g_cmd = argv[1];
  std::string cfg = argc > 2 ? argv[2]
      : std::string(getenv("HOME")) + "/livox_ws/src/livox_ros_driver2/config/MID360s_config.json";
  DisableLivoxSdkConsoleLogger();
  if (!LivoxLidarSdkInit(cfg.c_str())) {
    printf("SDK 초기화 실패 (드라이버가 이미 실행 중이면 먼저 끄세요)\n");
    return 1;
  }
  SetLivoxLidarInfoChangeCallback(OnInfo, nullptr);
  SetLivoxLidarInfoCallback(OnPush, nullptr);
  for (int i = 0; i < 100 && g_done == 0; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (g_done == 0) printf("타임아웃: 라이다를 찾지 못함\n");
  LivoxLidarSdkUninit();
  return g_done == 1 ? 0 : 1;
}
