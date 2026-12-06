// Copyright 2026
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

#ifndef MUJOCO_SIMULATE_NULL_UI_ADAPTER_H_
#define MUJOCO_SIMULATE_NULL_UI_ADAPTER_H_

#include <utility>

#include <mujoco/mujoco.h>

#include "platform_ui_adapter.h"

namespace mujoco {

// UI adapter for windowless (headless) mode: every interface is an empty implementation, never touching
// OpenGL/GLFW. Uses:
//   - no usable GL environment (e.g. WSL2's WSLg d3d12/swrast stack crashing under render load);
//   - pure batch/integration simulation: only physics, ROS topics and DDS are needed, no window.
//
// Once attached to Simulate: no window, no render thread, no depth camera pixels, but
// non-GL capabilities such as Simulate::mtx / exitrequest / depth camera slot configuration are all kept.
//
// Note: RefreshMjrContext must keep returning false -- the base class default implementation calls
// mjr_makeContext to create an OpenGL context, which must never run in headless mode.
class NullUIAdapter : public PlatformUIAdapter {
 public:
  NullUIAdapter();
  ~NullUIAdapter() override = default;

  std::pair<double, double> GetCursorPosition() const override;
  double GetDisplayPixelsPerInch() const override;
  std::pair<int, int> GetFramebufferSize() const override;
  std::pair<int, int> GetWindowSize() const override;
  bool IsGPUAccelerated() const override;
  void PollEvents() override;
  void SetClipboardString(const char* text) override;
  void SetVSync(bool enabled) override;
  void SetWindowTitle(const char* title) override;
  bool ShouldCloseWindow() const override;
  void SwapBuffers() override;
  void ToggleFullscreen() override;

  bool IsLeftMouseButtonPressed() const override;
  bool IsMiddleMouseButtonPressed() const override;
  bool IsRightMouseButtonPressed() const override;

  bool IsAltKeyPressed() const override;
  bool IsCtrlKeyPressed() const override;
  bool IsShiftKeyPressed() const override;

  bool IsMouseButtonDownEvent(int act) const override;
  bool IsKeyDownEvent(int act) const override;

  int TranslateKeyCode(int key) const override;
  mjtButton TranslateMouseButton(int button) const override;

  // Overrides the base class default implementation: does not create a GL context (mjr_makeContext).
  bool RefreshMjrContext(const mjModel* m, int fontscale) override;
};

}  // namespace mujoco

#endif  // MUJOCO_SIMULATE_NULL_UI_ADAPTER_H_
