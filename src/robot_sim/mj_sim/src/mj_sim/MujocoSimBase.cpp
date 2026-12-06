// MujocoSimBase.cpp
#include "mj_sim/MujocoSimBase.h"

#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#if defined(__linux__)
#include <dirent.h>
#include <glob.h>
#endif
#include <unistd.h>

#include "simulate/glfw_adapter.h"
#include "simulate/null_ui_adapter.h"

namespace {
const int kErrorLength = 1024;

// Upper bound of the UI font scale: Simulate's "Font" options offer 50%~300%, corresponding to levels 0..5.
constexpr int kMaxFontIndex = 5;

// Snap the target real-time factor (percent) onto Simulate's level table. Uses the same
// logarithmic scale as Simulate::LoadOnRenderThread's "choose the level from XML vis/global realtime",
// so that a YAML value of 50 lands exactly on the 50% level.
int NearestRealtimeIndex(double percent) {
  constexpr int kNumClicks =
      static_cast<int>(sizeof(mj::Simulate::percentRealTime) / sizeof(mj::Simulate::percentRealTime[0]));
  const double desired = std::log(percent);
  int best = 0;
  double min_error = std::numeric_limits<double>::max();
  for (int i = 0; i < kNumClicks; ++i) {
    const double error = std::abs(std::log(static_cast<double>(mj::Simulate::percentRealTime[i])) - desired);
    if (error < min_error) {
      min_error = error;
      best = i;
    }
  }
  return best;
}

// ---- GPU render backend (NVIDIA PRIME render offload) ----
//
// When the window defaults to the Intel iGPU, iGPU/Xorg rendering competes for CPU with the single-threaded physics thread,
// showing up as window frame drops and missed ticks in the 200 Hz state stream. Here __NV_PRIME_RENDER_OFFLOAD /
// __GLX_VENDOR_LIBRARY_NAME are set before GLFW/GLX is created, switching the window to the discrete GPU.
constexpr int kGpuOffloadDisabled = 0;
constexpr int kGpuOffloadAuto = 1;
constexpr int kGpuOffloadForced = 2;
constexpr const char* kPrimeOffloadEnv = "__NV_PRIME_RENDER_OFFLOAD";
constexpr const char* kGlxVendorEnv = "__GLX_VENDOR_LIBRARY_NAME";

const char* EnvNonEmpty(const char* name) {
  const char* value = std::getenv(name);
  return (value != nullptr && value[0] != '\0') ? value : nullptr;
}

bool StrCaseEqual(const char* value, const char* expected) {
  if (value == nullptr || expected == nullptr) {
    return false;
  }
  while (*value != '\0' && *expected != '\0') {
    if (std::tolower(static_cast<unsigned char>(*value)) !=
        std::tolower(static_cast<unsigned char>(*expected))) {
      return false;
    }
    ++value;
    ++expected;
  }
  return *value == '\0' && *expected == '\0';
}

bool EnvIsFalsy(const char* value) {
  return value != nullptr &&
         (std::strcmp(value, "0") == 0 || StrCaseEqual(value, "false") ||
          StrCaseEqual(value, "off") || StrCaseEqual(value, "no"));
}

// Only accept the local Unix socket form: ":N" or "unix:N". Remote/SSH-forwarded displays
// (host:N, localhost:N) are treated as unavailable, to avoid enabling PRIME by mistake under ssh -X.
bool ParseLocalDisplay(const char* display, long* number) {
  if (display == nullptr || number == nullptr) {
    return false;
  }
  const char* colon = std::strchr(display, ':');
  if (colon == nullptr) {
    return false;
  }
  const std::size_t prefix_len = static_cast<std::size_t>(colon - display);
  const bool local = (prefix_len == 0) ||
                     (prefix_len == 4 && std::strncmp(display, "unix", 4) == 0);
  if (!local) {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  const long parsed = std::strtol(colon + 1, &end, 10);
  if (end == colon + 1 || errno != 0 || parsed < 0 || parsed > 65535 ||
      (*end != '\0' && *end != '.')) {
    return false;
  }
  *number = parsed;
  return true;
}

#if defined(__linux__)
bool GlobHasMatch(const char* pattern) {
  glob_t matches{};
  const int rc = ::glob(pattern, 0, nullptr, &matches);
  const bool found = (rc == 0 && matches.gl_pathc > 0);
  ::globfree(&matches);
  return found;
}

// Scan /proc to check whether this display number is provided by Xvfb. Covers xvfb-run, and
// the "Xvfb :99" that scripts/run.sh starts directly when there is no DISPLAY.
bool XvfbOwnsDisplay(long display_number) {
  DIR* proc = ::opendir("/proc");
  if (proc == nullptr) {
    return false;
  }
  bool found = false;
  while (const dirent* entry = ::readdir(proc)) {
    if (entry->d_name[0] < '0' || entry->d_name[0] > '9') {
      continue;
    }
    char path[512];
    std::snprintf(path, sizeof(path), "/proc/%s/comm", entry->d_name);
    FILE* comm = std::fopen(path, "r");
    if (comm == nullptr) {
      continue;
    }
    char name[32] = {};
    const bool is_xvfb = std::fgets(name, sizeof(name), comm) != nullptr &&
                         std::strncmp(name, "Xvfb", 4) == 0;
    std::fclose(comm);
    if (!is_xvfb) {
      continue;
    }

    std::snprintf(path, sizeof(path), "/proc/%s/cmdline", entry->d_name);
    FILE* cmdline = std::fopen(path, "r");
    if (cmdline == nullptr) {
      continue;
    }
    char args[4096] = {};
    const std::size_t size = std::fread(args, 1, sizeof(args) - 1, cmdline);
    std::fclose(cmdline);
    for (std::size_t i = 0; i < size;) {
      const char* arg = args + i;
      const std::size_t len = std::strlen(arg);
      long parsed = -1;
      if (ParseLocalDisplay(arg, &parsed) && parsed == display_number) {
        found = true;
        break;
      }
      i += len + 1;
    }
    if (found) {
      break;
    }
  }
  ::closedir(proc);
  return found;
}
#endif

bool IsXvfbDisplay(long display_number) {
  const char* xauthority = EnvNonEmpty("XAUTHORITY");
  if (xauthority != nullptr && std::strstr(xauthority, "xvfb-run") != nullptr) {
    return true;
  }
#if defined(__linux__)
  return XvfbOwnsDisplay(display_number);
#else
  (void)display_number;
  return false;
#endif
}

bool IsWaylandSession() {
  const char* session = EnvNonEmpty("XDG_SESSION_TYPE");
  if (session != nullptr) {
    return std::strcmp(session, "x11") != 0;
  }
  return EnvNonEmpty("WAYLAND_DISPLAY") != nullptr;
}

// Returns nullptr if it can be enabled; otherwise returns the reason for skipping.
const char* AutoSkipReason() {
  const char* display = EnvNonEmpty("DISPLAY");
  if (display == nullptr) {
    return "DISPLAY not set";
  }
  long number = 0;
  if (!ParseLocalDisplay(display, &number)) {
    return "remote/non-local DISPLAY";
  }
  if (IsXvfbDisplay(number)) {
    return "virtual X display (Xvfb)";
  }
  if (IsWaylandSession()) {
    return "Wayland/non-X11 session";
  }
  if (::access("/dev/nvidia0", R_OK | W_OK) != 0) {
    return "/dev/nvidia0 missing or inaccessible";
  }
#if defined(__linux__)
  if (!GlobHasMatch("/usr/lib/*/libGLX_nvidia.so*") &&
      !GlobHasMatch("/usr/lib64/libGLX_nvidia.so*") &&
      !GlobHasMatch("/usr/lib/libGLX_nvidia.so*")) {
    return "libGLX_nvidia not found";
  }
#endif
  return nullptr;
}
}  // namespace

void ApplyGpuOffloadEnvironment(const SimViewerOptions& options) {
  // Applied only once per process: after the call during construction, the fallback call in Run() returns immediately.
  static std::atomic<bool> applied{false};
  if (applied.exchange(true)) {
    return;
  }

  int mode = options.gpu_offload;
  if (mode < kGpuOffloadDisabled || mode > kGpuOffloadForced) {
    std::cout << "[mj_sim] viewer.gpu_offload=" << mode
              << " invalid (expected 0..2), falling back to auto" << std::endl;
    mode = kGpuOffloadAuto;
  }

  const char* preset_offload = EnvNonEmpty(kPrimeOffloadEnv);
  const char* preset_vendor = EnvNonEmpty(kGlxVendorEnv);

  if (mode == kGpuOffloadDisabled) {
    const bool had_env = preset_offload != nullptr || preset_vendor != nullptr;
    ::unsetenv(kPrimeOffloadEnv);
    ::unsetenv(kGlxVendorEnv);
    std::cout << "[mj_sim] viewer.gpu_offload=0: PRIME render offload disabled"
              << (had_env ? " (external env cleared)" : "") << std::endl;
    return;
  }

  // Environment variables already set explicitly from outside take priority; only fill in the missing half.
  if (preset_offload != nullptr && EnvIsFalsy(preset_offload)) {
    std::cout << "[mj_sim] viewer.gpu_offload=" << mode
              << ": external env override kept (" << kPrimeOffloadEnv << "="
              << preset_offload << ")" << std::endl;
    return;
  }
  if (preset_vendor != nullptr) {
    if (preset_offload == nullptr && StrCaseEqual(preset_vendor, "nvidia")) {
      ::setenv(kPrimeOffloadEnv, "1", 1);
    }
    std::cout << "[mj_sim] viewer.gpu_offload=" << mode
              << ": external env override kept (" << kGlxVendorEnv << "="
              << preset_vendor << ")" << std::endl;
    return;
  }
  if (preset_offload != nullptr) {
    ::setenv(kGlxVendorEnv, "nvidia", 1);
    std::cout << "[mj_sim] viewer.gpu_offload=" << mode
              << ": external env override kept (" << kPrimeOffloadEnv << "="
              << preset_offload << ")" << std::endl;
    return;
  }

  if (mode == kGpuOffloadAuto) {
    if (const char* reason = AutoSkipReason(); reason != nullptr) {
      std::cout << "[mj_sim] viewer.gpu_offload=1: PRIME render offload skipped ("
                << reason << ")" << std::endl;
      return;
    }
  } else {
    // Force mode still sets them, but warns about obviously unusable environments.
    const char* display = EnvNonEmpty("DISPLAY");
    if (display == nullptr) {
      std::cout << "[mj_sim] viewer.gpu_offload=2: DISPLAY is unset; GLFW may fail"
                << std::endl;
    } else {
      long number = 0;
      if (ParseLocalDisplay(display, &number) && IsXvfbDisplay(number)) {
        std::cout << "[mj_sim] viewer.gpu_offload=2: forcing PRIME offload on Xvfb; "
                     "GLFW may fail"
                  << std::endl;
      }
    }
  }

  const int offload_rc = ::setenv(kPrimeOffloadEnv, "1", 1);
  const int vendor_rc = ::setenv(kGlxVendorEnv, "nvidia", 1);
  if (offload_rc != 0 || vendor_rc != 0) {
    std::cout << "[mj_sim] viewer.gpu_offload=" << mode
              << ": failed to set PRIME offload environment variables" << std::endl;
    return;
  }
  std::cout << "[mj_sim] viewer.gpu_offload=" << mode
            << ": PRIME render offload enabled (" << kPrimeOffloadEnv
            << "=1, " << kGlxVendorEnv << "=nvidia)" << std::endl;
}

MujocoSimBase* MujocoSimBase::controller_instance_ = nullptr;

MujocoSimBase::MujocoSimBase() : m_(nullptr), d_(nullptr), is_record_(false), running_(false) {
  // The MuJoCo control callback cannot carry user data, so the current instance is saved here for StaticComputeControl to forward to.
  controller_instance_ = this;
}

MujocoSimBase::~MujocoSimBase() {
  std::cout << "sim t4 end." << std::endl;
  running_ = false;
  if (physics_thread_.joinable()) {
    physics_thread_.join();
  }

  if (controller_instance_ == this) {
    controller_instance_ = nullptr;
  }

  if (d_)
    mj_deleteData(d_);
  if (m_)
    mj_deleteModel(m_);
}

void MujocoSimBase::Run() {
  std::printf("MuJoCo version %s\n", mj_versionString());
  if (mjVERSION_HEADER != mj_version()) {
    // A version mismatch between the headers and the shared library causes mismatched struct layouts, so terminate immediately.
    mju_error("Headers and library have different versions");
  }

  // Scan for MuJoCo plugins in the same directory as the executable, to support future custom actuators/sensors.
  ScanPluginLibraries();

  // Windowless (headless) mode: no window is created and OpenGL is never touched; the physics loop runs directly on
  // the current (main) thread. Under WSL2, WSLg's d3d12/swrast stack crashes under render load
  // (D3D12: Removing Device -> SIGSEGV, even taking down the host), so it is enabled automatically by default.
  if (DetectHeadlessMode()) {
    headless_ = true;
    std::printf("[mj_sim] headless mode: no window, no OpenGL; physics/ROS keep running.\n");
    std::printf("[mj_sim] set ZL_ROBOT_HEADLESS=0 to force the GLFW window instead.\n");
    RunHeadless();
    return;
  }

  // Window/GPU path: the PRIME offload environment variables must be set before the GLFW window is created.
  // The normal path already applied them during derived-class construction; it is called again here for future direct derived classes,
  // and the one-time guard inside the function ensures no repeated setenv/printing.
  ::ApplyGpuOffloadEnvironment(viewer_options_);

  mjvCamera cam;
  mjv_defaultCamera(&cam);
  mjvOption opt;
  mjv_defaultOption(&opt);
  mjvPerturb pert;
  mjv_defaultPerturb(&pert);

  sim_ = std::make_unique<mj::Simulate>(std::make_unique<mj::GlfwAdapter>(), &cam, &opt, &pert, false);
  // Must be applied before RenderLoop(): UI theme/font/vsync are read in when RenderLoop starts.
  ApplyStartupOptions();

  const char* filename = xml_path.c_str();
  std::cout << "It will load xml file at path: " << filename << std::endl;
  running_ = true;
  // The physics thread loads the model and advances the simulation; the current thread enters the GUI render loop.
  physics_thread_ = std::thread(&MujocoSimBase::RunPhysicsThread, this, filename);
  // Thread names make it easy to tell physics/render/ROS threads apart in /proc or a debugger (in a same-named process only the main thread has the name).
  pthread_setname_np(physics_thread_.native_handle(), "mj_physics");

  sim_->RenderLoop();
  running_ = false;

  if (physics_thread_.joinable()) {
    physics_thread_.join();
  }

  Cleanup();
}

bool MujocoSimBase::DetectHeadlessMode() {
  // 1) The explicit environment variable switch takes priority: ZL_ROBOT_HEADLESS=0/false/off/no forces window mode,
  //    any other non-empty value (1/true/on/yes/...) forces headless.
  const char* env = std::getenv("ZL_ROBOT_HEADLESS");
  if (env != nullptr && env[0] != '\0') {
    std::string value(env);
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    if (value == "0" || value == "false" || value == "off" || value == "no") {
      return false;
    }
    return true;
  }

  // 2) When not set explicitly, decide automatically from the environment: WSL2's WSLg goes through the Mesa d3d12/swrast translation
  //    layer, which loses the D3D12 device and segfaults under MuJoCo window render load, so WSL2
  //    defaults to headless. Run on native Ubuntu if you need the window.
  std::ifstream version("/proc/version");
  std::string line;
  if (std::getline(version, line)) {
    std::transform(line.begin(), line.end(), line.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    if (line.find("microsoft") != std::string::npos) {
      return true;
    }
  }
  return false;
}

void MujocoSimBase::RunHeadless() {
  const char* filename = xml_path.c_str();
  std::cout << "It will load xml file at path: " << filename << std::endl;

  running_ = true;

  // Load the model before creating Simulate: in headless mode there is no window to show a "loading" state,
  // and it also avoids leaving half-initialized objects behind when model loading fails.
  m_ = LoadModel(filename);
  if (m_ != nullptr) {
    d_ = mj_makeData(m_);
  }

  mjvCamera cam;
  mjv_defaultCamera(&cam);
  mjvOption opt;
  mjv_defaultOption(&opt);
  mjvPerturb pert;
  mjv_defaultPerturb(&pert);
  // Derived classes still rely on sim_'s non-GL capabilities such as mtx / exitrequest / depth camera slots,
  // so Simulate is created in headless mode too, just with the UI adapter replaced by NullUIAdapter.
  sim_ = std::make_unique<mj::Simulate>(std::make_unique<mj::NullUIAdapter>(), &cam, &opt, &pert,
                                        false);
  // headless still needs dynamics.start_paused/busywait/refresh_rate applied; viewer.* doesn't affect physics.
  ApplyStartupOptions();

  if (m_ != nullptr && d_ != nullptr) {
    // The initial pose must be written before LoadHeadless: loading copies a qpos cache and
    // the initial state of the history buffer.
    InitRobotState(d_);
    // Windowless load: only rebuild the data cache and history buffer; no scene/GL context/UI.
    sim_->LoadHeadless(m_, d_, filename);
    // Only after loading completes can the real-time factor level chosen by LoadOnRenderThread from the XML be overridden.
    ApplyPostLoadOptions();
    // Joint, actuator and sensor indices can only be parsed after the model loads successfully.
    InitInterface();
    InitCamera();
    // Run forward dynamics once from the initial state, to make sure sensors and derived quantities are valid.
    mj_forward(m_, d_);
  } else {
    std::printf("Model loading failed, simulation idles: %s\n", filename);
  }

  // The physics loop runs directly on the main thread: there is no render thread, and nobody calls RenderLoop.
  RunPhysicsLoop();

  running_ = false;
  Cleanup();
}

void MujocoSimBase::ApplyStartupOptions() {
  if (sim_ == nullptr) {
    return;
  }

  // ---- viewer: only affects the window and UI display ----
  const SimViewerOptions& v = viewer_options_;
  sim_->ui0_enable = v.ui0_enable ? 1 : 0;
  sim_->ui1_enable = v.ui1_enable ? 1 : 0;
  sim_->spacing = v.spacing;
  sim_->color = v.color;
  sim_->help = v.help ? 1 : 0;
  sim_->info = v.info ? 1 : 0;
  sim_->profiler = v.profiler ? 1 : 0;
  sim_->sensor = v.sensor ? 1 : 0;
  sim_->vsync = v.vsync ? 1 : 0;
  sim_->pause_update = v.pause_update ? 1 : 0;
  if (v.font >= 0) {
    // Font scale explicitly configured; at -1 (default) RenderLoop's DPI auto-inference is kept.
    if (v.font > kMaxFontIndex) {
      std::printf("viewer.font=%d 超出 0..%d，按 %d（300%%）处理\n", v.font, kMaxFontIndex, kMaxFontIndex);
    }
    sim_->font = std::min(v.font, kMaxFontIndex);
  }

  // ---- dynamics: only affects the physics thread's stepping pace and run state ----
  const SimDynamicsOptions& d = dynamics_options_;
  sim_->run = d.start_paused ? 0 : 1;
  sim_->busywait = d.busywait ? 1 : 0;
  sim_->refresh_rate = d.refresh_rate;
}

void MujocoSimBase::ApplyPostLoadOptions() {
  if (sim_ == nullptr) {
    return;
  }
  const double percent = dynamics_options_.realtime_percent;
  if (percent <= 0.0) {
    return;  // not configured: keep the level determined by vis/global realtime in the XML.
  }

  const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
  sim_->real_time_index = NearestRealtimeIndex(percent);
  // Tell the physics thread to realign the sync reference, so it doesn't chase historical steps at the new target factor right after switching levels.
  sim_->speed_changed = true;
  std::printf("dynamics.realtime_percent=%.1f%% -> Simulate 档位 %g%%\n", percent,
              static_cast<double>(mj::Simulate::percentRealTime[sim_->real_time_index]));
}

void MujocoSimBase::RunPhysicsThread(const char* filename) {
  if (filename != nullptr) {
    sim_->LoadMessage(filename);
    m_ = LoadModel(filename);
    if (m_) {
      // mjData holds the current simulation state, including qpos/qvel/ctrl/sensordata.
      d_ = mj_makeData(m_);
    }
    if (d_) {
      InitRobotState(d_);
      sim_->Load(m_, d_, filename);
      // Only after loading completes can the real-time factor level chosen by LoadOnRenderThread from the XML be overridden.
      ApplyPostLoadOptions();
      // Joint, actuator and sensor indices can only be parsed after the model loads successfully.
      InitInterface();
      InitCamera();
      // Run forward dynamics once from the initial state, to make sure sensors and derived quantities are valid.
      mj_forward(m_, d_);
    } else {
      sim_->LoadMessageClear();
    }
  }

  RunPhysicsLoop();
}

void MujocoSimBase::StaticComputeControl(const mjModel* m, mjData* d) {
  // MuJoCo calls a global function pointer; forward it here to the current instance's virtual function.
  if (controller_instance_) {
    controller_instance_->ComputeControl(m, d);
    // Right after writing ctrl, and before MuJoCo reads d->ctrl, do post-processing (actuation delay, etc.).
    controller_instance_->PostComputeControl(m, d);
  }
}

void MujocoSimBase::RunPhysicsLoop() {
  using Seconds = std::chrono::duration<double>;
  std::chrono::time_point<mj::Simulate::Clock> syncCPU;
  double sync_sim = 0;

  // Register the MuJoCo control callback. StaticComputeControl is called inside every mj_step.
  mjcb_control = StaticComputeControl;

  while (!sim_->exitrequest.load()) {
    if (sim_->uiloadrequest.load()) {
      // When the model is reloaded in the GUI, recreate mjModel/mjData and rebuild the derived class's interface indices.
      sim_->uiloadrequest.fetch_sub(1);
      sim_->LoadMessage(sim_->filename);
      mjModel* mnew = LoadModel(sim_->filename);
      mjData* dnew = nullptr;
      if (mnew)
        dnew = mj_makeData(mnew);
      if (dnew) {
        sim_->Load(mnew, dnew, sim_->filename);
        // A GUI reload also resets the real-time factor level, so apply it again here.
        ApplyPostLoadOptions();
        mj_deleteData(d_);
        mj_deleteModel(m_);
        m_ = mnew;
        d_ = dnew;
        InitRobotState(d_);
        // The joint/actuator addresses of the new model may change, so the interface mapping must be reinitialized.
        InitInterface();
        InitCamera();
        mj_forward(m_, d_);
      } else {
        sim_->LoadMessageClear();
      }
    }

    // Yield the CPU or sleep briefly depending on the GUI busywait setting.
    if (sim_->run && sim_->busywait) {
      std::this_thread::yield();
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    {
      const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
      if (m_) {
        // External reset (/robot/sim/reset): reset inside the physics thread, to avoid racing with mj_step.
        if (external_reset_requested_.exchange(false)) {
          mj_resetData(m_, d_);
          InitRobotState(d_);
          mj_forward(m_, d_);
          sync_sim = d_->time;
          syncCPU = mj::Simulate::Clock::now();
          sim_->speed_changed = false;
        }
        if (sim_->run) {
          // Before stepping, give the derived class a chance to publish state, read ROS commands or sync external data.
          ExchangeMessages(sync_sim);

          bool stepped = false;
          const auto startCPU = mj::Simulate::Clock::now();
          const auto elapsedCPU = startCPU - syncCPU;
          double elapsedSim = d_->time - sync_sim;
          double slowdown = 100 / sim_->percentRealTime[sim_->real_time_index];

          // When sim time and CPU time are clearly out of step, reset the sync reference to avoid chasing too many historical steps.
          bool misaligned = std::abs(Seconds(elapsedCPU).count() / slowdown - elapsedSim) > syncMisalign;

          if (elapsedSim < 0 || elapsedCPU.count() < 0 || syncCPU.time_since_epoch().count() == 0 || misaligned ||
              sim_->speed_changed) {
            syncCPU = startCPU;
            sync_sim = d_->time;
            sim_->speed_changed = false;
            stepped = StepAndRecord();
          } else {
            bool measured = false;
            double prevSim = d_->time;
            double refreshTime = simRefreshFraction / sim_->refresh_rate;

            // Within one display refresh period, advance as many physics steps as needed so the simulation approaches the target real-time factor.
            while (Seconds((d_->time - sync_sim) * slowdown) < mj::Simulate::Clock::now() - syncCPU &&
                   mj::Simulate::Clock::now() - startCPU < Seconds(refreshTime)) {
              if (!measured && elapsedSim) {
                sim_->measured_slowdown = std::chrono::duration<double>(elapsedCPU).count() / elapsedSim;
                measured = true;
              }
              stepped = StepAndRecord();
              if (d_->time < prevSim)
                break;
            }
          }

          if (stepped) {
            // Save the history trajectory, for the visualization/plot tools in the MuJoCo GUI.
            sim_->AddToHistory();
          }
        } else {
          // Still run forward while paused, so sensor displays are up to date after dragging, perturbations or UI changes.
          mj_forward(m_, d_);
          sim_->speed_changed = true;
        }
      }
    }
  }
}

mjModel* MujocoSimBase::LoadModel(const char* file) {
  char load_err[kErrorLength] = "";
  mjModel* mnew = nullptr;

  // Supports loading binary MJB or XML. robot_sim currently uses XML by default, which makes debugging the model config easier.
  if (std::strlen(file) > 4 && !std::strncmp(file + std::strlen(file) - 4, ".mjb", 4)) {
    mnew = mj_loadModel(file, nullptr);
    if (!mnew) {
      std::strcpy(load_err, "could not load binary model");
    }
  } else {
    mnew = mj_loadXML(file, nullptr, load_err, kErrorLength);
  }

  if (load_err[0]) {
    std::printf("Model loading warning: %s\n", load_err);
  }

  return mnew;
}

void MujocoSimBase::ScanPluginLibraries() {
  // First print the plugins already statically linked into the executable, to confirm plugin registration.
  int nplugin = mjp_pluginCount();
  if (nplugin) {
    std::printf("Built-in plugins:\n");
    for (int i = 0; i < nplugin; ++i) {
      std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
    }
  }
  const std::string sep = "/";

  // Then try to scan ${EXECDIR}/mujoco_plugin. ${EXECDIR} is the directory of the current executable.
  const std::string executable_dir = GetExecutableDir();
  if (executable_dir.empty()) {
    return;
  }

  const std::string plugin_dir = GetExecutableDir() + sep + MUJOCO_PLUGIN_DIR;
  mj_loadAllPluginLibraries(
      plugin_dir.c_str(), +[](const char* filename, int first, int count) {
        std::printf("Plugins registered by library '%s':\n", filename);
        for (int i = first; i < first + count; ++i) {
          std::printf("    %s\n", mjp_getPluginAtSlot(i)->name);
        }
      });
}

std::string MujocoSimBase::GetExecutableDir() {
  constexpr char kPathSep = '/';
  const char* path = "/proc/self/exe";

  std::string realpath = [&]() -> std::string {
    std::unique_ptr<char[]> realpath(nullptr);
    std::uint32_t buf_size = 128;
    bool success = false;
    while (!success) {
      realpath.reset(new (std::nothrow) char[buf_size]);
      if (!realpath) {
        std::cerr << "cannot allocate memory to store executable path\n";
        return "";
      }

      ssize_t written = readlink(path, realpath.get(), buf_size);
      if (written < buf_size) {
        realpath.get()[written] = '\0';
        success = true;
      } else if (written == -1) {
        if (errno == EINVAL) {
          // path is no longer a symlink; use it directly.
          return path;
        }

        std::cerr << "error while resolving executable path: " << strerror(errno) << '\n';
        return "";
      } else {
        // Buffer too small; grow it and retry.
        buf_size *= 2;
      }
    }
    return realpath.get();
  }();

  if (realpath.empty()) {
    return "";
  }

  for (std::size_t i = realpath.size() - 1; i > 0; --i) {
    if (realpath.c_str()[i] == kPathSep) {
      return realpath.substr(0, i);
    }
  }
  // Return empty when the executable directory can't be found, to avoid scanning for plugins from the filesystem root.
  return "";
}
