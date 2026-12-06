// MujocoSimBase.h
#ifndef MUJOCOSIMBASE_H
#define MUJOCOSIMBASE_H

#include <mujoco/mujoco.h>

#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "simulate/simulate.h"

#define MUJOCO_PLUGIN_DIR "mujoco_plugin"

extern "C" {
#if defined(_WIN32) || defined(__CYGWIN__)
#include <windows.h>
#else
#if defined(__APPLE__)
#include <mach-o/dyld.h>
#endif
#include <sys/errno.h>
#include <unistd.h>
#endif
}

namespace mj = ::mujoco;

// Sim runtime options: quantities independent of the robot model but configured per sim package.
// Filled in by derived classes from ROS parameters during construction (see sim_common/SimRuntimeOptions.hpp).
// Except viewer.gpu_offload, which must be applied before Simulate/GLFW is created, the rest are
// applied together by MujocoSimBase after Run() creates Simulate.
//
// Grouped by "scope of effect", to avoid piling all parameters into the same YAML level:
//   viewer   —— only affects the window and UI display; does not affect physics stepping or any topic;
//   dynamics —— only affects the physics thread's stepping pace and run state; does not change the model itself.
// Field defaults are the "behavior when not configured": except ui0_enable (left panel hidden by default), font
// (-1 = inferred automatically from the screen) and gpu_offload (1 = auto), the rest match Simulate's original defaults.
struct SimViewerOptions {
  // Left panel (File/Option/Simulation/Watch/Physics).
  // Off by default: not needed in the multi-robot scene; set true in the YAML for local single-robot debugging when you want the panel.
  bool ui0_enable{false};
  // Right panel (joint/actuator sliders). Models with > 100 joints or actuators don't build
  // this panel anyway (mjui's offscreen buffer height is limited by the OpenGL maximum).
  bool ui1_enable{false};
  // UI density: 0 = Tight, 1 = Wide.
  int spacing{0};
  // Color scheme: 0 = Default, 1 = Orange, 2 = White, 3 = Black.
  int color{0};
  // Font scale 0..5 (corresponding to 50%..300%); -1 = inferred automatically from screen DPI (ComputeFontScale).
  int font{-1};
  // Four overlay panels: help (F1), bottom-left info, CPU plot, sensor plot.
  bool help{false};
  bool info{false};
  bool profiler{false};
  bool sensor{false};
  // Vertical sync; when off, the render thread is no longer throttled by the display refresh rate.
  bool vsync{true};
  // Whether to keep refreshing the profiler/sensor plots while the simulation is paused.
  bool pause_update{true};
  // Window render backend: 0 = disable PRIME offload (clears the related environment variables in-process);
  // 1 = auto (default); 2 = force enable. The environment variables must be set before the GLFW window is created,
  // so ApplyGpuOffloadEnvironment() applies them during node construction; changing the parameter at runtime has no effect.
  int gpu_offload{1};
};

struct SimDynamicsOptions {
  // Pause immediately after startup (inspect the initial pose first, wait for the control side to be ready).
  bool start_paused{false};
  // How the physics thread waits: true = yield busy-wait (denser stepping, closer to real time);
  // false = sleep 1 ms (saves CPU; with multiple robots it doesn't compete with the render thread for cores).
  bool busywait{false};
  // Time budget per stepping round of the physics thread = simRefreshFraction / refresh_rate (see RunPhysicsLoop).
  int refresh_rate{60};
  // Target real-time factor (percent, e.g. 50 = 0.5x speed). <= 0 = use the vis/global realtime value from the XML.
  // Use it to slow down when multiple robots + multiple depth cameras can't keep up with 100%, instead of pressing - in the window.
  double realtime_percent{0.0};
};

// Call before creating mj::Simulate (glfwInit/glfwCreateWindow).
// Sets/clears __NV_PRIME_RENDER_OFFLOAD and __GLX_VENDOR_LIBRARY_NAME according to options.gpu_offload.
// Applied only once per process; should be called before the ROS executor thread starts.
void ApplyGpuOffloadEnvironment(const SimViewerOptions& options);

// Common base class of the MuJoCo simulation.
//
// This class only wraps the simulation lifecycle that is independent of the specific robot model:
// - load XML/MJB models;
// - create MuJoCo mjModel/mjData;
// - start the render loop and the physics thread;
// - register the MuJoCo control callback;
// - call the derived class to publish/receive messages at the appropriate sim ticks.
//
// How a specific robot initializes its pose, converts ROS commands into d->ctrl and publishes state
// is implemented by derived classes such as SimZ01Edm.
class MujocoSimBase {
  private:
    // The control callback of the MuJoCo C API is a static function pointer, so the current instance pointer must be saved
    // and then forwarded to the derived class's ComputeControl() through StaticComputeControl.
    static MujocoSimBase* controller_instance_;
    static void StaticComputeControl(const mjModel* m, mjData* d);

  public:
    MujocoSimBase();
    virtual ~MujocoSimBase();

    // Main run function: starts the physics thread and enters the MuJoCo GUI render loop on the current thread.
    void Run();

    // Get the simulation state, for external or derived-class diagnostics.
    bool IsRunning() const { return running_; }
    bool IsHeadlessMode() const { return headless_; }
    double GetSimTime() const { return d_ ? d_->time : 0.0; }

    // Request a "reset to the initial state" to run once on the physics thread:
    // mj_resetData + InitRobotState (base_z/initial joint angles set by the derived class) + mj_forward.
    // Called by SimNodeBase's /robot/sim/reset service; used by tests to bring the robot back to a repeatable
    // initial pose before switching motion models. Only sets an atomic flag; never touches mjData on the calling thread.
    void RequestReset() { external_reset_requested_.store(true); }

  protected:
    // Decide whether to use windowless mode: the explicit ZL_ROBOT_HEADLESS switch takes priority; when unset
    // it is enabled by default on WSL2 (/proc/version contains microsoft).
    // Derived-class constructors can call it before Run() (headless_ is not set yet at that point).
    static bool DetectHeadlessMode();

    // Robot-specific hooks that derived classes must implement.
    // InitRobotState: set the initial qpos/qvel;
    // ComputeControl: write actuator controls at every MuJoCo control step;
    // ExchangeMessages: publish ROS state or read external messages according to sim time.
    virtual void InitRobotState(mjData* d) = 0;
    virtual void ComputeControl(const mjModel* m, mjData* d) = 0;
    // Called right after every ComputeControl, when d->ctrl has just been written and MuJoCo has not yet read it to compute
    // actuator_force (mjcb_control fires before mj_fwdActuation). "Once per step" post-processing such as actuation delay
    // goes here: mjcb_control is a global function pointer, so this is the only single point.
    // Note it is called once per step with the Euler integrator (RK4 calls it 4 times).
    virtual void PostComputeControl(const mjModel* /*m*/, mjData* /*d*/) {}
    virtual void ExchangeMessages(double sync_sim) = 0;

    // Optional hooks: parse indices after model load, set up cameras, clean up on exit, offline recording.
    virtual void InitInterface() {}
    virtual void InitCamera() {}
    virtual void Cleanup() {}
    virtual void RecordData() {}

    std::string xml_path;
    // MuJoCo raw model and runtime data pointers. Created and freed by the base class; derived classes only use them and don't own them.
    mjModel* m_;
    mjData* d_;
    // MuJoCo's official simulate UI wrapper, used for window rendering, pause/run and model reload.
    std::unique_ptr<mj::Simulate> sim_;

    // Runtime options: filled in by derived classes from ROS parameters during construction, applied together in Run().
    SimViewerOptions viewer_options_;
    SimDynamicsOptions dynamics_options_;

    bool is_record_;

    // Maximum allowed deviation between sim time and CPU time; beyond it the sync reference is realigned.
    const double syncMisalign = 0.1;
    // Fraction of each refresh period used for physics stepping, so the render thread is not starved by the physics loop.
    const double simRefreshFraction = 0.7;

  private:
    void RunPhysicsThread(const char* filename);
    void RunPhysicsLoop();
    // Windowless run path: the main thread loads the model and runs the physics loop directly, never touching OpenGL.
    void RunHeadless();
    mjModel* LoadModel(const char* file);
    void ScanPluginLibraries();
    std::string GetExecutableDir();

    // Apply viewer/dynamics options. Must be called before RenderLoop(): spacing/color/font/vsync
    // are read once into the UI theme and render context when RenderLoop starts; changing them later has no effect.
    void ApplyStartupOptions();
    // Called after the model is loaded. Only model-related items need to wait for loading: realtime_percent has to override
    // the level chosen by LoadOnRenderThread from the XML vis/global realtime.
    void ApplyPostLoadOptions();

    bool running_;
    // Windowless mode: no render thread; the physics loop runs on the main thread.
    bool headless_{false};
    std::thread physics_thread_;
    // External reset request (set by the ROS thread, consumed by the physics thread).
    std::atomic<bool> external_reset_requested_{false};

    bool StepAndRecord() {
        // Advance MuJoCo physics by one step. RecordData is off by default; derived classes enable it as needed.
        mj_step(m_, d_);
        // if (is_record_) {
        //   RecordData();
        // }
        return true;
    }
};

#endif
