/* Copyright (C) 2026 EzioRamesha / MaxHEN
 *
 * Standalone PS4 Adaptive Fan Control Payload (.elf & .bin) for GoldHEN / elfldr.
 * Uses 28-byte /dev/icc_fan GET-modify-SET with EMA filtering, dT/dt velocity
 * prediction, 4-zone adaptive bands, 2C hysteresis, and slew-rate limiting.
 * Includes a lightweight Web UI on port 9095 (http://<PS4_IP>:9095/).
 */

#include <arpa/inet.h>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

extern "C" int sceKernelGetCpuTemperature(int *cputemp);
extern "C" int sceKernelGetSocSensorTemperature(int sensorId, int *soctime);
extern "C" int sceNetCtlInit(void);
extern "C" void sceNetCtlTerm(void);
extern "C" int sceNetCtlGetInfo(int code, void *info);

namespace {

constexpr unsigned long kFanSetIoctl = 0xC01C8F07UL;
constexpr unsigned long kFanGetIoctl = 0xC01C8F08UL;
constexpr const char *kConfigPath = "/data/ps4_fan.cfg";
constexpr uint16_t kWebPort = 9095;
constexpr uint16_t kLockPort = 9096;

enum class FanMode { Adaptive = 0, Fixed = 1, Stock = 2 };

struct FanConfig {
  FanMode mode = FanMode::Adaptive;
  int target_temp = 68;
};

struct FanTelemetry {
  int raw_temp = 0;
  float ema_temp = 0.0f;
  int applied_threshold = 79;
  bool icc_ok = false;
  std::string last_err;
};

std::mutex g_mu;
FanConfig g_cfg;
FanTelemetry g_tel;
std::atomic<bool> g_running{true};

struct AdaptiveState {
  bool initialized = false;
  float ema_temp = 0.0f;
  float prev_raw_temp = 0.0f;
  bool in_max_zone = false;
  int applied_threshold = -1;

  void reset() {
    initialized = false;
    ema_temp = 0.0f;
    prev_raw_temp = 0.0f;
    in_max_zone = false;
    applied_threshold = -1;
  }
};
AdaptiveState g_adaptive;

int clamp_temp(int t) { return std::clamp(t, 45, 85); }

int read_apu_temp_c() {
  int t = 0;
  if (sceKernelGetCpuTemperature(&t) == 0 && t > 0 && t < 125)
    return t;
  if (sceKernelGetSocSensorTemperature(0, &t) == 0 && t > 0 && t < 125)
    return t;
  return -1;
}

void send_ps4_notify(const char *msg) {
  struct NotifyReq {
    int type;
    int reqId;
    int priority;
    int msgId;
    int targetId;
    int userId;
    int unk1;
    int unk2;
    int appId;
    int errorNum;
    int unk3;
    char useIconImageUri;
    char message[1024];
    char iconUri[1024];
    char unk[1024];
  };
  using NotifyFn = int (*)(int, const void *, size_t, int);
  NotifyFn fn = reinterpret_cast<NotifyFn>(
      ::dlsym(RTLD_DEFAULT, "sceKernelSendNotificationRequest"));
  if (!fn)
    return;
  NotifyReq req{};
  req.useIconImageUri = 0;
  std::snprintf(req.message, sizeof(req.message), "%s", msg ? msg : "");
  (void)fn(0, &req, sizeof(req), 0);
}

std::string get_ps4_ip() {
  union Info {
    char ip_address[16];
  } info{};
  if (sceNetCtlInit() == 0) {
    // SCE_NET_CTL_INFO_IP_ADDRESS = 14
    const int rc = sceNetCtlGetInfo(14, &info);
    sceNetCtlTerm();
    if (rc == 0 && info.ip_address[0] != '\0')
      return info.ip_address;
  }
  return "127.0.0.1";
}

void load_config() {
  std::lock_guard<std::mutex> lk(g_mu);
  FILE *fp = std::fopen(kConfigPath, "r");
  if (!fp)
    return;
  char line[128];
  while (std::fgets(line, sizeof(line), fp)) {
    int v = 0;
    if (std::sscanf(line, "mode=%d", &v) == 1 && v >= 0 && v <= 2)
      g_cfg.mode = static_cast<FanMode>(v);
    else if (std::sscanf(line, "target=%d", &v) == 1)
      g_cfg.target_temp = clamp_temp(v);
  }
  std::fclose(fp);
}

void save_config() {
  FanConfig copy;
  {
    std::lock_guard<std::mutex> lk(g_mu);
    copy = g_cfg;
  }
  FILE *fp = std::fopen(kConfigPath, "w");
  if (!fp)
    return;
  std::fprintf(fp, "mode=%d\ntarget=%d\n", static_cast<int>(copy.mode),
               copy.target_temp);
  std::fclose(fp);
}

bool write_icc_fan_threshold(int temp, std::string &err_out) {
  temp = clamp_temp(temp);
  const int fd = ::open("/dev/icc_fan", O_RDONLY, 0);
  if (fd < 0) {
    err_out = std::string("open /dev/icc_fan: ") + std::strerror(errno);
    return false;
  }
  // PS4 Syscon requires full 28-byte GET-modify-SET so PID/ramp bytes stay intact.
  uint8_t data[28]{};
  if (::ioctl(fd, kFanGetIoctl, data) < 0) {
    err_out = std::string("ioctl GET: ") + std::strerror(errno);
    ::close(fd);
    return false;
  }
  if (data[5] == static_cast<uint8_t>(temp)) {
    ::close(fd);
    err_out.clear();
    return true;
  }
  data[5] = static_cast<uint8_t>(temp);
  const int rc = ::ioctl(fd, kFanSetIoctl, data);
  const int e = errno;
  ::close(fd);
  if (rc < 0) {
    err_out = std::string("ioctl SET: ") + std::strerror(e);
    return false;
  }
  err_out.clear();
  return true;
}

int compute_adaptive_threshold(int target, int raw, AdaptiveState &st) {
  if (raw < 0)
    return target;
  const float raw_f = static_cast<float>(raw);
  if (!st.initialized) {
    st.initialized = true;
    st.ema_temp = raw_f;
    st.prev_raw_temp = raw_f;
    st.in_max_zone = (raw >= target);
    st.applied_threshold = std::min(79, target + 8);
  } else {
    st.ema_temp = 0.70f * st.ema_temp + 0.30f * raw_f;
  }
  const float dt = raw_f - st.prev_raw_temp;
  st.prev_raw_temp = raw_f;

  if (st.ema_temp >= static_cast<float>(target) || raw >= target + 1)
    st.in_max_zone = true;
  else if (st.ema_temp <= static_cast<float>(target - 2))
    st.in_max_zone = false;

  const int stock_max = 79;
  const float delta = static_cast<float>(target) - st.ema_temp;
  int desired = target;
  bool emergency = false;

  if (raw >= target + 4) {
    desired = clamp_temp(target - 2);
    emergency = true;
  } else if (st.in_max_zone) {
    desired = target;
  } else if (delta <= 3.0f) {
    const float t = std::clamp(delta / 3.0f, 0.0f, 1.0f);
    desired = target + static_cast<int>(std::lround(1.0f + t * 3.0f));
    if (dt >= 1.0f)
      desired -= 1;
  } else if (delta <= 8.0f) {
    const float t = std::clamp((delta - 3.0f) / 5.0f, 0.0f, 1.0f);
    desired = target + static_cast<int>(std::lround(5.0f + t * 7.0f));
    if (dt >= 1.5f)
      desired -= 1;
  } else {
    desired = target + 14;
  }

  desired = std::min(stock_max, clamp_temp(desired));
  if (!emergency && st.applied_threshold > 0) {
    if (desired < st.applied_threshold - 2)
      desired = st.applied_threshold - 2;
    else if (desired > st.applied_threshold + 1)
      desired = st.applied_threshold + 1;
  }
  st.applied_threshold = desired;
  return desired;
}

void *fan_worker(void *) {
  while (g_running.load(std::memory_order_acquire)) {
    FanConfig cfg;
    {
      std::lock_guard<std::mutex> lk(g_mu);
      cfg = g_cfg;
    }
    const int raw = read_apu_temp_c();
    int threshold = 79;
    std::string err;
    bool ok = true;
    if (cfg.mode == FanMode::Stock) {
      g_adaptive.reset();
      ok = write_icc_fan_threshold(79, err);
    } else if (cfg.mode == FanMode::Fixed) {
      g_adaptive.reset();
      threshold = clamp_temp(cfg.target_temp);
      ok = write_icc_fan_threshold(threshold, err);
    } else {
      threshold = compute_adaptive_threshold(cfg.target_temp, raw, g_adaptive);
      ok = write_icc_fan_threshold(threshold, err);
    }
    {
      std::lock_guard<std::mutex> lk(g_mu);
      g_tel.raw_temp = raw;
      g_tel.ema_temp = g_adaptive.initialized ? g_adaptive.ema_temp : static_cast<float>(raw);
      g_tel.applied_threshold = threshold;
      g_tel.icc_ok = ok;
      g_tel.last_err = err;
    }
    ::sleep(2);
  }
  return nullptr;
}

const char kHtml[] = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>PS4 Adaptive Fan Control</title>
<style>
body{margin:0;background:#090d16;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;display:grid;place-items:center;min-height:100vh;padding:16px}
.card{width:100%;max-width:440px;background:#111827;border:1px solid #1e293b;border-radius:16px;padding:20px;box-shadow:0 12px 32px rgba(0,0,0,.45)}
h1{margin:0 0 6px;font-size:20px;color:#38bdf8}.sub{font-size:12px;color:#94a3b8;margin-bottom:14px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:14px}
.stat{background:#0b1220;border:1px solid #1e293b;border-radius:12px;padding:10px;text-align:center}
.stat b{display:block;font-size:22px;color:#f8fafc;margin-top:2px}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:12px}
.btn{flex:1;padding:9px 10px;border-radius:10px;border:1px solid #334155;background:#1e293b;color:#f8fafc;font-weight:600;font-size:12px;cursor:pointer}
.btn.pri{background:#0284c7;border-color:#38bdf8}
input[type=range],select{width:100%;margin:8px 0 14px;padding:8px;border-radius:8px;background:#0b1220;color:#f8fafc;border:1px solid #334155}
</style></head><body>
<div class="card">
  <h1>❄️ PS4 Adaptive Fan Control</h1>
  <div class="sub">28-byte Syscon Servo • EMA + dT/dt Prediction • /data/ps4_fan.cfg</div>
  <div class="grid">
    <div class="stat"><span class="sub">APU Temp</span><b id="tRaw">--°C</b></div>
    <div class="stat"><span class="sub">Syscon Threshold</span><b id="tSet">--°C</b></div>
  </div>
  <label class="sub">Mode</label>
  <select id="modeSel">
    <option value="0">Adaptive Servo (Recommended)</option>
    <option value="1">Fixed Target Temp</option>
    <option value="2">Stock Sony (79°C)</option>
  </select>
  <label class="sub">Target Temperature: <b id="tVal">68</b>°C</label>
  <input id="tempRng" type="range" min="45" max="85" value="68">
  <div class="row">
    <button class="btn" onclick="preset(0,76)">🤫 Silent (76°C)</button>
    <button class="btn pri" onclick="preset(0,68)">⚖️ Balanced (68°C)</button>
    <button class="btn" onclick="preset(0,60)">❄️ Cool (60°C)</button>
    <button class="btn" onclick="preset(2,79)">🔄 Stock</button>
  </div>
  <div class="sub" id="statLine">Connecting...</div>
</div>
<script>
const $=id=>document.getElementById(id);
async function load(){
  try{
    const r=await fetch("/api/status");const d=await r.json();
    $("tRaw").textContent=(d.raw_temp>0?d.raw_temp:"--")+"°C";
    $("tSet").textContent=d.applied+"°C";
    if(!$("tempRng").matches(":active")){$("tempRng").value=d.target;$("tVal").textContent=d.target;}
    $("modeSel").value=String(d.mode);
    $("statLine").textContent=d.icc_ok?"Syscon OK • Saved to /data/ps4_fan.cfg":("Error: "+d.err);
  }catch{$("statLine").textContent="Disconnected";}
}
async function apply(mode,target){
  await fetch("/api/set",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({mode,target})});
  load();
}
function preset(m,t){$("modeSel").value=String(m);$("tempRng").value=t;$("tVal").textContent=t;apply(m,t);}
$("tempRng").oninput=()=>{$("tVal").textContent=$("tempRng").value;};
$("tempRng").onchange=()=>apply(Number($("modeSel").value),Number($("tempRng").value));
$("modeSel").onchange=()=>apply(Number($("modeSel").value),Number($("tempRng").value));
load();setInterval(load,2000);
</script></body></html>)HTML";

void send_http(int fd, int code, const char *ctype, const char *body, size_t len) {
  char hdr[256];
  const int n = std::snprintf(
      hdr, sizeof(hdr),
      "HTTP/1.1 %d OK\r\nContent-Type: %s\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
      code, ctype, len);
  if (n > 0) (void)::send(fd, hdr, static_cast<size_t>(n), 0);
  size_t off = 0;
  while (off < len) {
    const ssize_t w = ::send(fd, body + off, len - off, 0);
    if (w <= 0) break;
    off += static_cast<size_t>(w);
  }
}

void handle_http_client(int cfd) {
  struct timeval tv {2, 0};
  (void)::setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  (void)::setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  int yes = 1;
#ifdef SO_NOSIGPIPE
  (void)::setsockopt(cfd, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#endif
  std::string s;
  char req[2048]{};
  ssize_t n = ::recv(cfd, req, sizeof(req) - 1, 0);
  if (n <= 0) return;
  s.append(req, static_cast<size_t>(n));
  const size_t hdr_end = s.find("\r\n\r\n");
  if (hdr_end != std::string::npos) {
    size_t cl = 0;
    const size_t clp = s.find("Content-Length:");
    if (clp != std::string::npos && clp < hdr_end)
      cl = static_cast<size_t>(std::strtoul(s.c_str() + clp + 15, nullptr, 10));
    while (s.size() < hdr_end + 4 + cl && s.size() < 16384) {
      n = ::recv(cfd, req, sizeof(req) - 1, 0);
      if (n <= 0) break;
      s.append(req, static_cast<size_t>(n));
    }
  }
  if (s.rfind("GET /api/status", 0) == 0) {
    FanConfig cfg;
    FanTelemetry tel;
    {
      std::lock_guard<std::mutex> lk(g_mu);
      cfg = g_cfg;
      tel = g_tel;
    }
    std::string esc_err;
    for (char c : tel.last_err) {
      if (c == '"' || c == '\\') esc_err.push_back('\\');
      if (static_cast<unsigned char>(c) >= 0x20) esc_err.push_back(c);
    }
    char out[384];
    std::snprintf(out, sizeof(out),
                  "{\"mode\":%d,\"target\":%d,\"raw_temp\":%d,\"applied\":%d,\"icc_ok\":%s,\"err\":\"%s\"}",
                  static_cast<int>(cfg.mode), cfg.target_temp, tel.raw_temp,
                  tel.applied_threshold, tel.icc_ok ? "true" : "false",
                  esc_err.c_str());
    send_http(cfd, 200, "application/json", out, std::strlen(out));
    return;
  }
  if (s.rfind("POST /api/set", 0) == 0) {
    const size_t bp = s.find("\r\n\r\n");
    const std::string body = (bp == std::string::npos) ? "" : s.substr(bp + 4);
    int mode = -1, target = -1;
    const size_t mp = body.find("\"mode\":");
    if (mp != std::string::npos) mode = std::atoi(body.c_str() + mp + 7);
    const size_t tp = body.find("\"target\":");
    if (tp != std::string::npos) target = std::atoi(body.c_str() + tp + 9);
    {
      std::lock_guard<std::mutex> lk(g_mu);
      if (mode >= 0 && mode <= 2) g_cfg.mode = static_cast<FanMode>(mode);
      if (target >= 45 && target <= 85) g_cfg.target_temp = target;
    }
    save_config();
    send_http(cfd, 200, "application/json", "{\"ok\":true}", 11);
    return;
  }
  send_http(cfd, 200, "text/html; charset=utf-8", kHtml, sizeof(kHtml) - 1);
}

void *web_worker(void *) {
  const int lfd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (lfd < 0) return nullptr;
  const int one = 1;
  (void)::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in sin{};
  sin.sin_family = AF_INET;
  sin.sin_port = htons(kWebPort);
  sin.sin_addr.s_addr = htonl(INADDR_ANY);
  if (::bind(lfd, reinterpret_cast<sockaddr *>(&sin), sizeof(sin)) != 0 ||
      ::listen(lfd, 8) != 0) {
    ::close(lfd);
    return nullptr;
  }
  while (g_running.load(std::memory_order_acquire)) {
    pollfd pfd{lfd, POLLIN, 0};
    if (::poll(&pfd, 1, 500) <= 0) continue;
    const int cfd = ::accept(lfd, nullptr, nullptr);
    if (cfd >= 0) {
      handle_http_client(cfd);
      ::close(cfd);
    }
  }
  ::close(lfd);
  return nullptr;
}

} // namespace

int main() {
  // Single-instance UDP guard so re-sending the payload does not spawn duplicates.
  const int lock_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (lock_fd >= 0) {
    sockaddr_in laddr{};
    laddr.sin_family = AF_INET;
    laddr.sin_port = htons(kLockPort);
    laddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(lock_fd, reinterpret_cast<sockaddr *>(&laddr), sizeof(laddr)) != 0) {
      send_ps4_notify("PS4 Fan Control already running (WebUI :9095)");
      ::close(lock_fd);
      return 0;
    }
  }

  load_config();
  const std::string ip = get_ps4_ip();
  char toast[192]{};
  std::snprintf(toast, sizeof(toast),
                "PS4 Fan Control Active | Target: %dC | WebUI http://%s:%u/",
                g_cfg.target_temp, ip.c_str(), kWebPort);
  send_ps4_notify(toast);

  pthread_t fth{}, wth{};
  (void)::pthread_create(&fth, nullptr, fan_worker, nullptr);
  (void)::pthread_create(&wth, nullptr, web_worker, nullptr);

  if (fth) ::pthread_join(fth, nullptr);
  if (wth) ::pthread_join(wth, nullptr);
  if (lock_fd >= 0) ::close(lock_fd);
  return 0;
}
