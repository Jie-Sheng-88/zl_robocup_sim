// null_ui_adapter.cc
//
// Implementation of the windowless (headless) UI adapter: every interface is a no-op, never touching OpenGL/GLFW.

#include "null_ui_adapter.h"

#include <cstring>

namespace mujoco {

NullUIAdapter::NullUIAdapter() {
  // The base class constructor does not zero state_ (the GLFW path memsets it in RenderLoop),
  // so zero it explicitly here, guaranteeing any code that reads the UI state gets deterministic values.
  std::memset(&state_, 0, sizeof(state_));
}

std::pair<double, double> NullUIAdapter::GetCursorPosition() const { return {0.0, 0.0}; }

double NullUIAdapter::GetDisplayPixelsPerInch() const { return 96.0; }

std::pair<int, int> NullUIAdapter::GetFramebufferSize() const { return {0, 0}; }

std::pair<int, int> NullUIAdapter::GetWindowSize() const { return {0, 0}; }

bool NullUIAdapter::IsGPUAccelerated() const { return false; }

void NullUIAdapter::PollEvents() {}

void NullUIAdapter::SetClipboardString(const char* text) { (void)text; }

void NullUIAdapter::SetVSync(bool enabled) { (void)enabled; }

void NullUIAdapter::SetWindowTitle(const char* title) { (void)title; }

// The window never "should close": exit in headless mode is driven by Simulate::exitrequest.
bool NullUIAdapter::ShouldCloseWindow() const { return false; }

void NullUIAdapter::SwapBuffers() {}

void NullUIAdapter::ToggleFullscreen() {}

bool NullUIAdapter::IsLeftMouseButtonPressed() const { return false; }

bool NullUIAdapter::IsMiddleMouseButtonPressed() const { return false; }

bool NullUIAdapter::IsRightMouseButtonPressed() const { return false; }

bool NullUIAdapter::IsAltKeyPressed() const { return false; }

bool NullUIAdapter::IsCtrlKeyPressed() const { return false; }

bool NullUIAdapter::IsShiftKeyPressed() const { return false; }

bool NullUIAdapter::IsMouseButtonDownEvent(int act) const {
  (void)act;
  return false;
}

bool NullUIAdapter::IsKeyDownEvent(int act) const {
  (void)act;
  return false;
}

int NullUIAdapter::TranslateKeyCode(int key) const {
  (void)key;
  return 0;
}

mjtButton NullUIAdapter::TranslateMouseButton(int button) const {
  (void)button;
  return mjBUTTON_LEFT;
}

bool NullUIAdapter::RefreshMjrContext(const mjModel* m, int fontscale) {
  // Never call mjr_makeContext: creating an OpenGL context is not allowed in headless mode.
  (void)m;
  (void)fontscale;
  return false;
}

}  // namespace mujoco
