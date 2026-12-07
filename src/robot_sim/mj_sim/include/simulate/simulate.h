// Copyright 2021 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MUJOCO_SIMULATE_SIMULATE_H_
#define MUJOCO_SIMULATE_SIMULATE_H_

#include <mujoco/mjui.h>
#include <mujoco/mujoco.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <ratio>
#include <string>
#include <utility>
#include <vector>

#include "platform_ui_adapter.h"

namespace mujoco {

// The viewer itself doesn't require a reentrant mutex, however we use it in
// order to provide a Python sync API that doesn't require separate locking
// (since sync is by far the most common operation), but that also won't
// deadlock if called when a lock is already held by the user script on the
// same thread.
class SimulateMutex : public std::recursive_mutex {};
using MutexLock = std::unique_lock<std::recursive_mutex>;

// Simulate states not contained in MuJoCo structures
class Simulate {
  public:
  using Clock = std::chrono::steady_clock;
  static_assert(std::ratio_less_equal_v<Clock::period, std::milli>);

  static constexpr int kMaxGeom = 20000;

  // create object and initialize the simulate ui
  Simulate(std::unique_ptr<PlatformUIAdapter> platform_ui_adapter, mjvCamera* cam, mjvOption* opt, mjvPerturb* pert,
           bool is_passive);

  // Synchronize mjModel and mjData state with UI inputs, and update
  // visualization.
  void Sync();

  void UpdateHField(int hfieldid);
  void UpdateMesh(int meshid);
  void UpdateTexture(int texid);

  // Request that the Simulate UI display a "loading" message
  // Called prior to Load or LoadMessageClear
  void LoadMessage(const char* displayed_filename);

  // Request that the Simulate UI thread render a new model
  void Load(mjModel* m, mjData* d, const char* displayed_filename);

  // Clear the loading message
  // Can be called instead of Load to clear the message without
  // requesting the UI load a model
  void LoadMessageClear(void);

  // functions below are used by the renderthread
  // load mjb or xml model that has been requested by load()
  void LoadOnRenderThread();

  // 无窗口模式加载：只重建物理/历史缓冲，不创建场景、GL 上下文或 UI。
  // 由物理线程（主线程）调用，禁止与 LoadOnRenderThread 同时使用。
  void LoadHeadless(mjModel* m, mjData* d, const char* displayed_filename);

  // render the ui to the window
  void Render();

  // loop to render the UI (must be called from main thread because of MacOS)
  void RenderLoop();

  // Video recording of the 3D viewport (thread-safe requests; the GL read and the ffmpeg pipe are on the render
  // thread). Start: frames (at most 30 per wall-clock second) are piped to `ffmpeg ... <path>` (libx264, mp4).
  // Stop: closes the pipe. A viewport size change during recording stops it.
  void RequestRecordStart(const std::string& path);
  void RequestRecordStop();

  // Camera change for the window, applied on the render thread. track=false: free camera looking at lookat;
  // track=true: tracking camera on body `trackbodyid`.
  struct ViewRequest {
    bool track = false;
    int trackbodyid = 0;
    double lookat[3] = {0, 0, 0};
    double distance = 0, azimuth = 0, elevation = 0;
  };
  void RequestView(const ViewRequest& req);

  // add state to history buffer
  void AddToHistory();

  // constants
  static constexpr int kMaxFilenameLength = 1000;

  // whether the viewer is operating in passive mode, where it cannot assume
  // that it has exclusive access to mjModel, mjData, and various mjv objects
  bool is_passive_ = false;

  // model and data to be visualized
  mjModel* mnew_ = nullptr;
  mjData* dnew_ = nullptr;

  mjModel* m_ = nullptr;
  mjData* d_ = nullptr;

  int ncam_ = 0;
  int nkey_ = 0;
  int state_size_ = 0;      // number of mjtNums in a history buffer state
  int nhistory_ = 0;        // number of states saved in history buffer
  int history_cursor_ = 0;  // cursor pointing at last saved state

  std::vector<int> body_parentid_;

  std::vector<int> jnt_type_;
  std::vector<int> jnt_group_;
  std::vector<int> jnt_qposadr_;
  std::vector<std::optional<std::pair<mjtNum, mjtNum>>> jnt_range_;
  std::vector<std::string> jnt_names_;

  std::vector<int> actuator_group_;
  std::vector<std::optional<std::pair<mjtNum, mjtNum>>> actuator_ctrlrange_;
  std::vector<std::string> actuator_names_;

  std::vector<mjtNum> history_;  // history buffer (nhistory x state_size)

  // mjModel and mjData fields that can be modified by the user through the GUI
  std::vector<mjtNum> qpos_;
  std::vector<mjtNum> qpos_prev_;
  std::vector<mjtNum> ctrl_;
  std::vector<mjtNum> ctrl_prev_;

  mjvSceneState scnstate_;
  mjOption mjopt_prev_;
  mjvOption opt_prev_;
  mjvCamera cam_prev_;
  int warn_vgeomfull_prev_;

  // pending GUI-driven actions, to be applied at the next call to Sync
  struct {
    std::optional<std::string> save_xml;
    std::optional<std::string> save_mjb;
    std::optional<std::string> print_model;
    std::optional<std::string> print_data;
    bool reset;
    bool align;
    bool copy_pose;
    bool load_from_history;
    bool load_key;
    bool save_key;
    bool zero_ctrl;
    int newperturb;
    bool select;
    mjuiState select_state;
    bool ui_update_simulation;
    bool ui_update_physics;
    bool ui_update_rendering;
    bool ui_update_joint;
    bool ui_update_ctrl;
    bool ui_remake_ctrl;
  } pending_ = {};

  SimulateMutex mtx;
  std::condition_variable_any cond_loadrequest;

  int frames_ = 0;
  std::chrono::time_point<Clock> last_fps_update_;
  double fps_ = 0;
  double ui_fps_limit_ = 0;  // ZL_ROBOT_UI_FPS>0 时的软件限帧（帧/秒），0=不限
  bool fps_log_ = false;     // ZL_ROBOT_UI_FPS_LOG=1 时把帧率周期写日志（[mj_sim][ui] fps=...）

  // recording (see RequestRecordStart) and view requests
  void ApplyViewRequest();
  void HandleRecording(const mjrRect& rect);
  void StopRecording(const char* why);
  std::mutex rec_mtx_;
  int rec_req_ = 0;  // 1 = start, 2 = stop (guarded by rec_mtx_)
  std::string rec_req_path_;
  std::FILE* rec_pipe_ = nullptr;  // render thread only
  std::string rec_path_;
  int rec_w_ = 0, rec_h_ = 0, rec_full_w_ = 0, rec_full_h_ = 0;
  std::chrono::steady_clock::time_point rec_last_frame_;
  std::vector<unsigned char> rec_rgb_, rec_out_;
  std::mutex view_mtx_;
  bool view_pending_ = false;
  ViewRequest view_req_;

  // options
  // 这些量由 MujocoSimBase::ApplyStartupOptions() 从 ROS 参数（viewer.* 分组）写入，
  // 必须在 RenderLoop() 之前设置：spacing/color/font/vsync 由 RenderLoop 启动时读入。
  int spacing = 0;
  int color = 0;
  // 字体档位 0..5（50%..300%）；<0 = 由 ComputeFontScale 按屏幕 DPI 自动推断。
  int font = -1;
  int ui0_enable = 0;
  int ui1_enable = 0;
  int help = 0;
  int info = 0;
  int profiler = 0;
  int sensor = 0;
  int pause_update = 1;
  int fullscreen = 0;
  int vsync = 1;
  int busywait = 0;

  // keyframe index
  int key = 0;

  // index of history-scrubber slider
  int scrub_index = 0;

  // simulation
  int run = 1;

  // atomics for cross-thread messages
  std::atomic_int exitrequest = 0;
  std::atomic_int droploadrequest = 0;
  std::atomic_int screenshotrequest = 0;
  std::atomic_int uiloadrequest = 0;

  // loadrequest
  //   3: display a loading message
  //   2: render thread asked to update its model
  //   1: showing "loading" label, about to load
  //   0: model loaded or no load requested.
  int loadrequest = 0;

  // strings
  char load_error[kMaxFilenameLength] = "";
  char dropfilename[kMaxFilenameLength] = "";
  char filename[kMaxFilenameLength] = "";
  char previous_filename[kMaxFilenameLength] = "";

  // time synchronization
  int real_time_index = 0;
  bool speed_changed = true;
  float measured_slowdown = 1.0;
  // logarithmically spaced real-time slow-down coefficients (percent)
  static constexpr float percentRealTime[] = {100, 80, 66,  50,  40, 33, 25,  20, 16, 13,  10,  8,  6.6, 5.0, 4, 3.3,
                                              2.5, 2,  1.6, 1.3, 1,  .8, .66, .5, .4, .33, .25, .2, .16, .13, .1};

  // control noise
  double ctrl_noise_std = 0.0;
  double ctrl_noise_rate = 0.0;

  // watch
  char field[mjMAXUITEXT] = "qpos";
  int index = 0;

  // physics: need sync
  int disable[mjNDISABLE] = {0};
  int enable[mjNENABLE] = {0};
  int enableactuator[mjNGROUP] = {0};

  // rendering: need sync
  int camera = 0;

  // abstract visualization
  mjvScene scn;
  mjvCamera& cam;
  mjvOption& opt;
  mjvPerturb& pert;
  mjvFigure figconstraint = {};
  mjvFigure figcost = {};
  mjvFigure figtimer = {};
  mjvFigure figsize = {};
  mjvFigure figsensor = {};

  // additional user-defined visualization geoms (used in passive mode)
  mjvScene* user_scn = nullptr;

  // OpenGL rendering and UI
  int refresh_rate = 60;
  int window_pos[2] = {0};
  int window_size[2] = {0};
  std::unique_ptr<PlatformUIAdapter> platform_ui;
  mjuiState& uistate;
  mjUI ui0 = {};
  mjUI ui1 = {};

  // Constant arrays needed for the option section of UI and the UI interface
  // TODO setting the size here is not ideal
  const mjuiDef def_option[13] = {{mjITEM_SECTION, "Option", 1, nullptr, "AO"},
                                  {mjITEM_CHECKINT, "Help", 2, &this->help, " #290"},
                                  {mjITEM_CHECKINT, "Info", 2, &this->info, " #291"},
                                  {mjITEM_CHECKINT, "Profiler", 2, &this->profiler, " #292"},
                                  {mjITEM_CHECKINT, "Sensor", 2, &this->sensor, " #293"},
                                  {mjITEM_CHECKINT, "Pause update", 2, &this->pause_update, ""},
#ifdef __APPLE__
                                  {mjITEM_CHECKINT, "Fullscreen", 0, &this->fullscreen, " #294"},
#else
                                  {mjITEM_CHECKINT, "Fullscreen", 1, &this->fullscreen, " #294"},
#endif
                                  {mjITEM_CHECKINT, "Vertical Sync", 1, &this->vsync, ""},
                                  {mjITEM_CHECKINT, "Busy Wait", 1, &this->busywait, ""},
                                  {mjITEM_SELECT, "Spacing", 1, &this->spacing, "Tight\nWide"},
                                  {mjITEM_SELECT, "Color", 1, &this->color, "Default\nOrange\nWhite\nBlack"},
                                  {mjITEM_SELECT, "Font", 1, &this->font, "50 %\n100 %\n150 %\n200 %\n250 %\n300 %"},
                                  {mjITEM_END}};

  // simulation section of UI
  const mjuiDef def_simulation[14] = {{mjITEM_SECTION, "Simulation", 1, nullptr, "AS"},
                                      {mjITEM_RADIO, "", 5, &this->run, "Pause\nRun"},
                                      {mjITEM_BUTTON, "Reset", 2, nullptr, " #259"},
                                      {mjITEM_BUTTON, "Reload", 5, nullptr, "CL"},
                                      {mjITEM_BUTTON, "Align", 2, nullptr, "CA"},
                                      {mjITEM_BUTTON, "Copy pose", 2, nullptr, "CC"},
                                      {mjITEM_SLIDERINT, "Key", 3, &this->key, "0 0"},
                                      {mjITEM_BUTTON, "Load key", 3},
                                      {mjITEM_BUTTON, "Save key", 3},
                                      {mjITEM_SLIDERNUM, "Noise scale", 5, &this->ctrl_noise_std, "0 2"},
                                      {mjITEM_SLIDERNUM, "Noise rate", 5, &this->ctrl_noise_rate, "0 2"},
                                      {mjITEM_SEPARATOR, "History", 1},
                                      {mjITEM_SLIDERINT, "", 5, &this->scrub_index, "0 0"},
                                      {mjITEM_END}};

  // watch section of UI
  const mjuiDef def_watch[5] = {{mjITEM_SECTION, "Watch", 0, nullptr, "AW"},
                                {mjITEM_EDITTXT, "Field", 2, this->field, "qpos"},
                                {mjITEM_EDITINT, "Index", 2, &this->index, "1"},
                                {mjITEM_STATIC, "Value", 2, nullptr, " "},
                                {mjITEM_END}};

  // info strings
  char info_title[Simulate::kMaxFilenameLength] = {0};
  char info_content[Simulate::kMaxFilenameLength] = {0};

  // pending uploads
  std::condition_variable_any cond_upload_;
  int texture_upload_ = -1;
  int mesh_upload_ = -1;
  int hfield_upload_ = -1;

  // ---- 深度相机（多槽位）----
  // 单机器人仿真只需要 1 路深度相机，多机器人仿真（sim_z01_std_robocup）
  // 需要同时驱动多路。这里用固定数量的槽位统一承载，槽位 0 即原单相机行为。
  //
  // 线程约定（务必遵守，否则会死锁或读到撕裂的像素）：
  //   - 物理线程：RequestDepthCamera() 置请求位（持 sim_->mtx），
  //     TryTakeDepthFrame() 取帧；持 sim_->mtx 时 timeout 必须为 0。
  //   - 渲染线程分两段（同一线程）：
  //       BuildDepthCamScenes()     持 sim_->mtx，把 m_/d_ 快照到各槽位 mjvScene；
  //       RasterizeDepthCamFrames() 锁外栅格化/回读，只访问槽位场景与快照标量。
  // 像素缓冲只能经 TryTakeDepthFrame() 在 slot.mtx 保护下读取。
  // 锁序只允许 sim_->mtx -> slot.mtx；Raster 只取 slot.mtx，绝不能再取 sim_->mtx。
  static constexpr int kMaxDepthCameras = 8;

  struct DepthCameraSlot {
    std::atomic_int request{0};  // 请求一帧：物理线程置 1，渲染线程写完后清 0
    int cam_index{-1};           // MuJoCo 相机 id；-1 = 该槽位未配置
    int width{0};
    int height{0};
    std::vector<unsigned char> rgb;  // 渲染线程写、物理线程拷贝，受 mtx 保护
    std::vector<float> depth;
    double stamp_sec{0.0};   // 本帧场景快照时刻（system clock 秒，受 mtx 保护）
    unsigned int frame{0};  // 已完成帧计数（受 mtx 保护），用于判断是否是新帧
    std::mutex mtx;
    std::condition_variable cv;
    mjvScene scn{};  // 该槽位的专用场景
    bool scn_initialized{false};

    // 仅渲染线程访问的交接快照：BuildDepthCamScenes() 持 sim_->mtx 写入，
    // RasterizeDepthCamFrames() 在锁外消费，保证 Raster 完全不触碰 m_/d_。
    bool pending{false};
    bool pending_readback{false};
    int pending_width{0};
    int pending_height{0};
    double pending_stamp_sec{0.0};
    float pending_near_plane{0.0f};
    float pending_far_plane{0.0f};
  };

  // 配置一个槽位。返回 false 表示槽位号或相机 id 非法。
  bool ConfigureDepthCamera(int slot, int cam_index, int width, int height);
  // 参与渲染的槽位数（默认 1，与旧单相机行为一致）。
  void SetDepthCameraCount(int count);
  int GetDepthCameraCount() const;
  // 常驻预览（画在窗口角落）用哪个槽位；-1 = 不画预览。
  void SetDepthPreviewSlot(int slot);
  // 物理线程：请求槽位渲染一帧（非阻塞）。
  void RequestDepthCamera(int slot);
  // 物理线程：等待并取回比 last_frame 更新的一帧。超时返回 false，out 参数
  // 保持原样（调用方可沿用上一次的缓冲）。成功时 last_frame 更新为已取帧号，
  // stamp_sec 更新为该帧的场景快照时刻（system clock 秒），供发布端打内容时间戳。
  // 注意：调用方持 sim_->mtx 时 timeout 必须为 0；正数超时会让物理线程持锁睡到
  // 超时，而渲染线程构建深度场景同样需要 sim_->mtx，会把相机链路拖成"永远超时"。
  bool TryTakeDepthFrame(int slot, unsigned int& last_frame,
                         std::chrono::microseconds timeout,
                         std::vector<unsigned char>& rgb, std::vector<float>& depth,
                         int& width, int& height, double& stamp_sec);

  private:
  std::array<DepthCameraSlot, kMaxDepthCameras> depth_cams_;
  std::atomic_int depthcam_count{1};
  int depthcam_preview_slot{0};
  // 渲染线程、持 sim_->mtx：把 m_/d_ 快照到需要服务的槽位场景。
  void BuildDepthCamScenes();
  // 渲染线程、锁外：栅格化已构建的槽位场景，并按需回读像素。
  void RasterizeDepthCamFrames(const mjrRect& rect);
  // 槽位在窗口中的绘制区域（单槽位保持历史位置，多槽位左上角平铺）。
  // 宽高使用 Build 阶段的快照，避免读取正在被 ConfigureDepthCamera 修改的字段。
  mjrRect DepthCameraViewport(int slot, int width, int height, const mjrRect& rect) const;
};
}  // namespace mujoco

#endif
