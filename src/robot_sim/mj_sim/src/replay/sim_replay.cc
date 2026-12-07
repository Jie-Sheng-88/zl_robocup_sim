// sim_replay: render highlight clips from a state log written by the simulator (/sim/statelog).
//
//   sim_replay --dir <statelog dir> --shots <shots.json> --out <file.mp4> [--width 1280 --height 720 --fps 30]
//
// <statelog dir> holds model.mjb, meta.json and state.bin (format: see MujocoSimBase.h). The shots are rendered in
// sequence into one mp4 (offscreen, through a hidden GLFW window, so an X display is needed; ffmpeg encodes).
//
// shots.json is a list of shots (or {"shots": [...]}):
//   {"t0": 12.0, "t1": 15.0,          sim-time window
//    "speed": 1.0,                    playback speed, 0.5 = slow motion
//    "camera": CAM, "camera_end": CAM (optional, interpolated over the shot),
//    "focus_robot": "robot_05",       optional: trail + ring overlays on this robot
//    "trail_s": 4.0,                  optional: path trail length of the focus robot (seconds)
//    "guard": {"own_goal_x": -7.0},   optional: line from the ball to the middle of that goal line
//    "target": [5.95, 0.0],           optional: magenta line from the ball to this world point (x, y)
//    "hold_s": 0.0}                   optional: freeze the last frame for this long
// CAM, angles in degrees in MuJoCo's free-camera convention (elevation -90 = straight down):
//   {"type":"free",   "lookat":[x,y,z], "distance":d, "azimuth":a, "elevation":e}
//   {"type":"track",  "body":"<body name or robot_0N>", "distance":d, "azimuth":a, "elevation":e}
//   {"type":"behind", "robot":"robot_0N", "distance":d, "elevation":e, "height":z}
//       azimuth follows the robot's heading; the camera looks at (robot x, y, height) over its shoulder.
// A marker on the ball is always drawn.

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

[[noreturn]] void Fail(const std::string& msg) {
  std::fprintf(stderr, "sim_replay: error: %s\n", msg.c_str());
  std::exit(2);
}

// ------------------------------------------------------------------ minimal JSON
struct Json {
  enum Type { Null, Bool, Num, Str, Arr, Obj } type = Null;
  bool b = false;
  double n = 0.0;
  std::string s;
  std::vector<Json> a;
  std::vector<std::pair<std::string, Json>> o;

  const Json* Get(const std::string& key) const {
    for (const auto& kv : o) {
      if (kv.first == key) return &kv.second;
    }
    return nullptr;
  }
  double Number(const std::string& key, double def) const {
    const Json* j = Get(key);
    if (j == nullptr) return def;
    if (j->type != Num) Fail("'" + key + "' must be a number");
    return j->n;
  }
  std::string String(const std::string& key, const std::string& def) const {
    const Json* j = Get(key);
    if (j == nullptr) return def;
    if (j->type != Str) Fail("'" + key + "' must be a string");
    return j->s;
  }
};

class JsonParser {
 public:
  explicit JsonParser(const std::string& text) : t_(text) {}
  Json Parse() {
    Json j = Value();
    Ws();
    if (i_ != t_.size()) Err("trailing characters");
    return j;
  }

 private:
  [[noreturn]] void Err(const std::string& what) {
    throw std::runtime_error("JSON error at offset " + std::to_string(i_) + ": " + what);
  }
  void Ws() {
    while (i_ < t_.size() && std::isspace(static_cast<unsigned char>(t_[i_]))) ++i_;
  }
  bool Eat(char c) {
    Ws();
    if (i_ < t_.size() && t_[i_] == c) {
      ++i_;
      return true;
    }
    return false;
  }
  void Expect(char c) {
    if (!Eat(c)) Err(std::string("expected '") + c + "'");
  }
  Json Value() {
    Ws();
    if (i_ >= t_.size()) Err("unexpected end");
    Json j;
    const char c = t_[i_];
    if (c == '{') {
      ++i_;
      j.type = Json::Obj;
      if (Eat('}')) return j;
      do {
        Ws();
        if (i_ >= t_.size() || t_[i_] != '"') Err("expected string key");
        std::string key = String();
        Expect(':');
        j.o.emplace_back(std::move(key), Value());
      } while (Eat(','));
      Expect('}');
    } else if (c == '[') {
      ++i_;
      j.type = Json::Arr;
      if (Eat(']')) return j;
      do {
        j.a.push_back(Value());
      } while (Eat(','));
      Expect(']');
    } else if (c == '"') {
      j.type = Json::Str;
      j.s = String();
    } else if (t_.compare(i_, 4, "true") == 0) {
      i_ += 4;
      j.type = Json::Bool;
      j.b = true;
    } else if (t_.compare(i_, 5, "false") == 0) {
      i_ += 5;
      j.type = Json::Bool;
    } else if (t_.compare(i_, 4, "null") == 0) {
      i_ += 4;
    } else {
      char* end = nullptr;
      j.n = std::strtod(t_.c_str() + i_, &end);
      if (end == t_.c_str() + i_) Err("unexpected character");
      i_ = static_cast<size_t>(end - t_.c_str());
      j.type = Json::Num;
    }
    return j;
  }
  std::string String() {
    ++i_;  // opening quote
    std::string out;
    while (i_ < t_.size() && t_[i_] != '"') {
      if (t_[i_] == '\\' && i_ + 1 < t_.size()) {
        ++i_;
        const char e = t_[i_];
        out += (e == 'n') ? '\n' : (e == 't') ? '\t' : e;  // \uXXXX is not needed here
      } else {
        out += t_[i_];
      }
      ++i_;
    }
    if (i_ >= t_.size()) Err("unterminated string");
    ++i_;
    return out;
  }
  const std::string& t_;
  size_t i_ = 0;
};

std::string ReadFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) Fail("cannot read " + path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

Json ParseJsonFile(const std::string& path) {
  const std::string text = ReadFile(path);
  try {
    return JsonParser(text).Parse();
  } catch (const std::exception& e) {
    Fail(path + ": " + e.what());
  }
}

// ------------------------------------------------------------------ state log
struct StateLog {
  int nq = 0;
  std::vector<double> t;     // sim time per record
  std::vector<double> qpos;  // nq per record
  size_t size() const { return t.size(); }
  const double* Q(size_t i) const { return &qpos[i * nq]; }
};

StateLog ReadStateLog(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) Fail("cannot open " + path);
  char magic[4];
  std::uint32_t version = 0;
  std::int32_t nq = 0;
  if (std::fread(magic, 1, 4, f) != 4 || std::memcmp(magic, "ZLST", 4) != 0) Fail(path + ": not a ZLST state log");
  if (std::fread(&version, 4, 1, f) != 1 || version != 1) Fail(path + ": unsupported version " + std::to_string(version));
  if (std::fread(&nq, 4, 1, f) != 1 || nq <= 0) Fail(path + ": bad nq");
  StateLog log;
  log.nq = nq;
  std::vector<double> rec(2 + nq);
  while (std::fread(rec.data(), sizeof(double), rec.size(), f) == rec.size()) {  // a truncated last record is dropped
    if (!log.t.empty() && rec[0] < log.t.back()) {
      Fail(path + ": sim time decreases at record " + std::to_string(log.t.size()) + " (" + std::to_string(log.t.back()) +
           " -> " + std::to_string(rec[0]) + "): the log contains a sim reset; log each stretch separately");
    }
    log.t.push_back(rec[0]);
    log.qpos.insert(log.qpos.end(), rec.begin() + 2, rec.end());
  }
  std::fclose(f);
  if (log.size() < 2) Fail(path + ": fewer than 2 records");
  return log;
}

// ------------------------------------------------------------------ camera
struct CamView {
  double lookat[3] = {0, 0, 0};
  double distance = 5, azimuth = 90, elevation = -45;
};

struct Scene {
  const mjModel* m;
  mjData* d;
  std::map<std::string, int> robot_body;  // robot_0N -> base body id
  int ball_body = -1;

  int BodyId(const std::string& name) const {
    auto it = robot_body.find(name);
    if (it != robot_body.end()) return it->second;
    const int id = mj_name2id(m, mjOBJ_BODY, name.c_str());
    if (id < 0) Fail("unknown body '" + name + "'");
    return id;
  }
};

double Heading(const Scene& sc, int body) {  // yaw of the body x axis
  const double* R = sc.d->xmat + 9 * body;
  return std::atan2(R[3], R[0]) * 180.0 / M_PI;
}

CamView ResolveCamera(const Json& cam, const Scene& sc) {
  if (cam.type != Json::Obj) Fail("camera must be an object");
  const std::string type = cam.String("type", "");
  CamView v;
  v.distance = cam.Number("distance", 5.0);
  v.azimuth = cam.Number("azimuth", 90.0);
  v.elevation = cam.Number("elevation", -45.0);
  if (type == "free") {
    const Json* la = cam.Get("lookat");
    if (la == nullptr || la->type != Json::Arr || la->a.size() != 3) Fail("free camera needs lookat [x,y,z]");
    for (int i = 0; i < 3; ++i) v.lookat[i] = la->a[i].n;
  } else if (type == "track") {
    const int id = sc.BodyId(cam.String("body", ""));
    for (int i = 0; i < 3; ++i) v.lookat[i] = sc.d->xpos[3 * id + i];
  } else if (type == "behind") {
    const int id = sc.BodyId(cam.String("robot", ""));
    v.azimuth = Heading(sc, id);
    v.lookat[0] = sc.d->xpos[3 * id];
    v.lookat[1] = sc.d->xpos[3 * id + 1];
    v.lookat[2] = cam.Number("height", 0.8);
  } else {
    Fail("camera type must be free, track or behind (got '" + type + "')");
  }
  return v;
}

double LerpAngle(double a, double b, double u) {
  double d = std::fmod(b - a, 360.0);
  if (d > 180.0) d -= 360.0;
  if (d < -180.0) d += 360.0;
  return a + d * u;
}

// ------------------------------------------------------------------ shots
struct Shot {
  double t0 = 0, t1 = 0, speed = 1.0, trail_s = 0.0, hold_s = 0.0;
  Json camera, camera_end;
  bool has_end = false;
  std::string focus;
  bool has_guard = false;
  double own_goal_x = 0.0;
  bool has_target = false;
  double target_x = 0.0, target_y = 0.0;
};

std::vector<Shot> ParseShots(const std::string& path, const StateLog& log) {
  Json root = ParseJsonFile(path);
  const Json* list = &root;
  if (root.type == Json::Obj) list = root.Get("shots");
  if (list == nullptr || list->type != Json::Arr || list->a.empty()) Fail(path + ": expected a non-empty list of shots");
  std::vector<Shot> shots;
  int k = 0;
  for (const Json& j : list->a) {
    ++k;
    const std::string tag = "shot " + std::to_string(k) + ": ";
    if (j.type != Json::Obj) Fail(tag + "not an object");
    Shot s;
    if (j.Get("t0") == nullptr || j.Get("t1") == nullptr) Fail(tag + "t0 and t1 are required");
    s.t0 = j.Number("t0", 0);
    s.t1 = j.Number("t1", 0);
    s.speed = j.Number("speed", 1.0);
    s.trail_s = j.Number("trail_s", 0.0);
    s.hold_s = j.Number("hold_s", 0.0);
    if (!(s.t1 > s.t0)) Fail(tag + "t1 must be > t0");
    if (!(s.speed > 0)) Fail(tag + "speed must be > 0");
    if (s.t0 < log.t.front() - 1e-6 || s.t1 > log.t.back() + 1e-6) {
      char buf[160];
      std::snprintf(buf, sizeof buf, "[%.2f, %.2f] is outside the logged sim time range [%.2f, %.2f]", s.t0, s.t1,
                    log.t.front(), log.t.back());
      Fail(tag + buf);
    }
    const Json* cam = j.Get("camera");
    if (cam == nullptr) Fail(tag + "camera is required");
    s.camera = *cam;
    if (const Json* ce = j.Get("camera_end")) {
      s.camera_end = *ce;
      s.has_end = true;
    }
    s.focus = j.String("focus_robot", "");
    if (const Json* g = j.Get("guard")) {
      if (g->type != Json::Obj || g->Get("own_goal_x") == nullptr) Fail(tag + "guard needs own_goal_x");
      s.has_guard = true;
      s.own_goal_x = g->Number("own_goal_x", 0.0);
    }
    if (const Json* tg = j.Get("target")) {
      if (tg->type != Json::Arr || tg->a.size() != 2) Fail(tag + "target needs [x, y]");
      s.has_target = true;
      s.target_x = tg->a[0].n;
      s.target_y = tg->a[1].n;
    }
    shots.push_back(std::move(s));
  }
  return shots;
}

// ------------------------------------------------------------------ overlays
void AddGeom(mjvScene* scn, int type, const double size[3], const double pos[3], const double mat[9], const float rgba[4]) {
  if (scn->ngeom >= scn->maxgeom) return;
  mjvGeom* g = scn->geoms + scn->ngeom;
  mjv_initGeom(g, type, size, pos, mat, rgba);
  g->category = mjCAT_DECOR;
  ++scn->ngeom;
}

void AddLine(mjvScene* scn, double width, const double a[3], const double b[3], const float rgba[4]) {
  if (scn->ngeom >= scn->maxgeom) return;
  mjvGeom* g = scn->geoms + scn->ngeom;
  const double size[3] = {width, width, width};
  const double id[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  mjv_initGeom(g, mjGEOM_CAPSULE, size, a, id, rgba);
  mjv_connector(g, mjGEOM_CAPSULE, width, a, b);
  g->category = mjCAT_DECOR;
  ++scn->ngeom;
}

void AddDisc(mjvScene* scn, double radius, double thick, const double pos[3], const float rgba[4]) {
  const double size[3] = {radius, thick, 0};
  const double id[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  AddGeom(scn, mjGEOM_CYLINDER, size, pos, id, rgba);
}

// ------------------------------------------------------------------ main
struct Args {
  std::string dir, shots, out;
  int width = 1280, height = 720, fps = 30;
};

Args ParseArgs(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) Fail("missing value after " + k);
      return argv[++i];
    };
    if (k == "--dir") a.dir = next();
    else if (k == "--shots") a.shots = next();
    else if (k == "--out") a.out = next();
    else if (k == "--width") a.width = std::atoi(next().c_str());
    else if (k == "--height") a.height = std::atoi(next().c_str());
    else if (k == "--fps") a.fps = std::atoi(next().c_str());
    else Fail("unknown option " + k);
  }
  if (a.dir.empty() || a.shots.empty() || a.out.empty()) {
    Fail("usage: sim_replay --dir <statelog dir> --shots <shots.json> --out <file.mp4> [--width 1280 --height 720 --fps 30]");
  }
  if (a.width <= 0 || a.height <= 0 || a.width % 2 || a.height % 2) Fail("width and height must be positive and even");
  if (a.fps <= 0 || a.fps > 240) Fail("fps must be in 1..240");
  if (a.out.find_first_of("'\"`$\\;&|<>\n") != std::string::npos) Fail("bad characters in --out path");
  return a;
}

}  // namespace

int main(int argc, char** argv) {
  const Args args = ParseArgs(argc, argv);

  // ---- inputs
  const Json meta = ParseJsonFile(args.dir + "/meta.json");
  const StateLog log = ReadStateLog(args.dir + "/state.bin");
  mjModel* m = mj_loadModel((args.dir + "/model.mjb").c_str(), nullptr);
  if (m == nullptr) Fail("cannot load " + args.dir + "/model.mjb");
  if (m->nq != log.nq) Fail("model nq " + std::to_string(m->nq) + " != state log nq " + std::to_string(log.nq));
  const std::vector<Shot> shots = ParseShots(args.shots, log);

  mjData* d = mj_makeData(m);
  mjData* d_trail = mj_makeData(m);  // kinematics at past times, for the trail
  Scene sc{m, d, {}, -1};
  if (const Json* robots = meta.Get("robots")) {
    for (const Json& r : robots->a) {
      const std::string name = r.String("name", "");
      const std::string body = r.String("body", "");
      const int id = body.empty() ? -1 : mj_name2id(m, mjOBJ_BODY, body.c_str());
      if (!name.empty() && id >= 0) sc.robot_body[name] = id;
    }
  }
  if (const Json* ball = meta.Get("ball")) sc.ball_body = mj_name2id(m, mjOBJ_BODY, ball->String("body", "soccer_ball").c_str());
  if (sc.ball_body < 0) sc.ball_body = mj_name2id(m, mjOBJ_BODY, "soccer_ball");
  if (sc.ball_body < 0) Fail("no ball body in the model / meta.json");
  for (const Shot& s : shots) {
    if (!s.focus.empty() && !sc.robot_body.count(s.focus)) Fail("focus_robot '" + s.focus + "' is not in meta.json");
  }

  // Quaternion parts of free/ball joints: nlerp between records (nearest record across a gap).
  std::vector<char> is_quat(m->nq, 0);
  std::vector<int> quat_adr;
  for (int j = 0; j < m->njnt; ++j) {
    const int adr = m->jnt_qposadr[j];
    if (m->jnt_type[j] == mjJNT_FREE) {
      for (int k = 3; k < 7; ++k) is_quat[adr + k] = 1;
      quat_adr.push_back(adr + 3);
    }
    if (m->jnt_type[j] == mjJNT_BALL) {
      for (int k = 0; k < 4; ++k) is_quat[adr + k] = 1;
      quat_adr.push_back(adr);
    }
  }

  // ---- GL: hidden window + offscreen buffer
  if (!glfwInit()) {
    Fail("glfwInit failed: GLFW needs an X display even for offscreen rendering (set DISPLAY; in the container run "
         "docker/sim.sh with DISPLAY set on the host)");
  }
  glfwWindowHint(GLFW_VISIBLE, 0);
  GLFWwindow* window = glfwCreateWindow(64, 64, "sim_replay", nullptr, nullptr);
  if (window == nullptr) Fail("cannot create the (hidden) GLFW window: is DISPLAY set and reachable?");
  glfwMakeContextCurrent(window);
  m->vis.global.offwidth = std::max(m->vis.global.offwidth, args.width);
  m->vis.global.offheight = std::max(m->vis.global.offheight, args.height);

  mjvOption opt;
  mjv_defaultOption(&opt);
  mjvScene scn;
  mjv_defaultScene(&scn);
  mjv_makeScene(m, &scn, 8000);
  mjrContext con;
  mjr_defaultContext(&con);
  mjr_makeContext(m, &con, mjFONTSCALE_100);
  mjr_setBuffer(mjFB_OFFSCREEN, &con);
  if (con.currentBuffer != mjFB_OFFSCREEN) Fail("offscreen framebuffer is not available");
  const mjrRect viewport = {0, 0, args.width, args.height};

  // ---- ffmpeg
  const std::string cmd = "ffmpeg -loglevel error -y -f rawvideo -pix_fmt rgb24 -s " + std::to_string(args.width) + "x" +
                          std::to_string(args.height) + " -framerate " + std::to_string(args.fps) +
                          " -i - -c:v libx264 -preset veryfast -crf 20 -pix_fmt yuv420p '" + args.out + "'";
  std::signal(SIGPIPE, SIG_IGN);
  std::FILE* pipe = popen(cmd.c_str(), "w");
  if (pipe == nullptr) Fail("cannot start ffmpeg");

  std::vector<unsigned char> rgb(3 * args.width * args.height), flipped(rgb.size());
  std::vector<std::array<double, 3>> base_cache;  // focus-robot base position per record (trail)
  std::vector<char> base_valid;
  int cached_body = -1;

  // Pose the main mjData at sim time t.
  size_t hint = 0;
  auto set_state = [&](double t) {
    size_t i = std::upper_bound(log.t.begin() + hint, log.t.end(), t) - log.t.begin();
    if (i > 0 && log.t[i - 1] > t) i = std::upper_bound(log.t.begin(), log.t.end(), t) - log.t.begin();
    i = std::min<size_t>(std::max<size_t>(i, 1), log.size() - 1);
    hint = i - 1;
    const size_t lo = i - 1, hi = i;
    const double span = log.t[hi] - log.t[lo];
    double u = span > 1e-12 ? (t - log.t[lo]) / span : 0.0;
    u = std::min(1.0, std::max(0.0, u));
    const bool gap = span > 0.25;  // recording paused / sim reset: do not blend across it
    const double* a = log.Q(lo);
    const double* b = log.Q(hi);
    for (int q = 0; q < m->nq; ++q) {
      d->qpos[q] = (is_quat[q] || gap) ? (u < 0.5 ? a[q] : b[q]) : a[q] + u * (b[q] - a[q]);
    }
    if (!gap) {  // quaternions: normalised lerp, on the shorter arc
      for (const int q0 : quat_adr) {
        double dot = 0.0;
        for (int k = 0; k < 4; ++k) dot += a[q0 + k] * b[q0 + k];
        const double sgn = dot < 0.0 ? -1.0 : 1.0;
        double nrm = 0.0;
        for (int k = 0; k < 4; ++k) {
          d->qpos[q0 + k] = a[q0 + k] + u * (sgn * b[q0 + k] - a[q0 + k]);
          nrm += d->qpos[q0 + k] * d->qpos[q0 + k];
        }
        nrm = std::sqrt(nrm);
        if (nrm > 1e-12) for (int k = 0; k < 4; ++k) d->qpos[q0 + k] /= nrm;
      }
    }
    d->time = t;
    mj_forward(m, d);
  };

  auto base_at = [&](int body, size_t rec) -> const std::array<double, 3>& {
    if (cached_body != body) {
      cached_body = body;
      base_cache.assign(log.size(), {0, 0, 0});
      base_valid.assign(log.size(), 0);
    }
    if (!base_valid[rec]) {
      std::memcpy(d_trail->qpos, log.Q(rec), sizeof(double) * m->nq);
      mj_kinematics(m, d_trail);
      for (int k = 0; k < 3; ++k) base_cache[rec][k] = d_trail->xpos[3 * body + k];
      base_valid[rec] = 1;
    }
    return base_cache[rec];
  };

  const float kYellow[4] = {1.0f, 0.9f, 0.1f, 1.0f};
  const float kRing[4] = {0.1f, 1.0f, 0.3f, 0.7f};
  const float kCyan[4] = {0.0f, 0.9f, 1.0f, 1.0f};
  const float kMagenta[4] = {1.0f, 0.1f, 0.9f, 1.0f};
  const float kBall[4] = {1.0f, 0.4f, 0.0f, 0.6f};

  auto render_frame = [&](const Shot& s, double t, double frac) {
    set_state(t);
    CamView v = ResolveCamera(s.camera, sc);
    if (s.has_end) {
      const CamView e = ResolveCamera(s.camera_end, sc);
      for (int k = 0; k < 3; ++k) v.lookat[k] += frac * (e.lookat[k] - v.lookat[k]);
      v.distance += frac * (e.distance - v.distance);
      v.azimuth = LerpAngle(v.azimuth, e.azimuth, frac);
      v.elevation += frac * (e.elevation - v.elevation);
    }
    mjvCamera cam;
    mjv_defaultFreeCamera(m, &cam);
    cam.type = mjCAMERA_FREE;
    for (int k = 0; k < 3; ++k) cam.lookat[k] = v.lookat[k];
    cam.distance = v.distance;
    cam.azimuth = v.azimuth;
    cam.elevation = v.elevation;
    mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scn);

    // ball marker: translucent sphere + ground disc
    const double* ball = d->xpos + 3 * sc.ball_body;
    const double bsize[3] = {0.2, 0, 0};
    const double id9[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    AddGeom(&scn, mjGEOM_SPHERE, bsize, ball, id9, kBall);
    const double bdisc[3] = {ball[0], ball[1], 0.012};
    AddDisc(&scn, 0.3, 0.004, bdisc, kBall);

    if (s.has_guard) {
      const double a[3] = {ball[0], ball[1], 0.05}, b[3] = {s.own_goal_x, 0.0, 0.05};
      AddLine(&scn, 0.02, a, b, kCyan);
    }
    if (s.has_target) {
      const double a[3] = {ball[0], ball[1], 0.05}, b[3] = {s.target_x, s.target_y, 0.05};
      AddLine(&scn, 0.02, a, b, kMagenta);
    }
    if (!s.focus.empty()) {
      const int body = sc.robot_body.at(s.focus);
      const double* p = d->xpos + 3 * body;
      const double ring[3] = {p[0], p[1], 0.01};
      AddDisc(&scn, 0.45, 0.005, ring, kRing);
      if (s.trail_s > 0.0) {
        const double t_from = std::max(log.t.front(), t - s.trail_s);
        size_t lo = std::lower_bound(log.t.begin(), log.t.end(), t_from) - log.t.begin();
        size_t hi = std::upper_bound(log.t.begin(), log.t.end(), t) - log.t.begin();
        const size_t step = 3;  // every 0.1 s is enough for a smooth trail
        double prev[3] = {0, 0, 0};
        bool have_prev = false;
        for (size_t r = lo; r < hi; r += step) {
          const auto& bp = base_at(body, r);
          const double cur[3] = {bp[0], bp[1], 0.04};
          if (have_prev && std::hypot(cur[0] - prev[0], cur[1] - prev[1]) < 3.0) AddLine(&scn, 0.025, prev, cur, kYellow);
          std::memcpy(prev, cur, sizeof prev);
          have_prev = true;
        }
        const double now[3] = {p[0], p[1], 0.04};
        if (have_prev) AddLine(&scn, 0.025, prev, now, kYellow);
      }
    }

    mjr_render(viewport, &scn, &con);
    mjr_readPixels(rgb.data(), nullptr, viewport, &con);
    const size_t row = 3 * static_cast<size_t>(args.width);
    for (int r = 0; r < args.height; ++r) {
      std::memcpy(&flipped[row * r], &rgb[row * (args.height - 1 - r)], row);
    }
    if (std::fwrite(flipped.data(), 1, flipped.size(), pipe) != flipped.size()) Fail("ffmpeg closed the pipe (see its message above)");
  };

  long total = 0;
  int shot_no = 0;
  for (const Shot& s : shots) {
    ++shot_no;
    const long n = std::max(1L, static_cast<long>(std::ceil((s.t1 - s.t0) / s.speed * args.fps)));
    for (long k = 0; k < n; ++k) {
      const double frac = n > 1 ? static_cast<double>(k) / (n - 1) : 0.0;
      render_frame(s, std::min(s.t1, s.t0 + k * s.speed / args.fps), frac);
      ++total;
    }
    const long hold = static_cast<long>(std::lround(s.hold_s * args.fps));
    for (long k = 0; k < hold; ++k) {  // freeze: same frame again
      if (std::fwrite(flipped.data(), 1, flipped.size(), pipe) != flipped.size()) Fail("ffmpeg closed the pipe");
      ++total;
    }
    std::printf("sim_replay: shot %d/%zu done (%ld frames so far)\n", shot_no, shots.size(), total);
  }

  const int rc = pclose(pipe);
  mjr_freeContext(&con);
  mjv_freeScene(&scn);
  mj_deleteData(d);
  mj_deleteData(d_trail);
  mj_deleteModel(m);
  glfwDestroyWindow(window);
  glfwTerminate();
  if (rc != 0) Fail("ffmpeg failed (exit status " + std::to_string(rc) + ")");
  std::printf("sim_replay: wrote %s (%ld frames, %.1f s)\n", args.out.c_str(), total, static_cast<double>(total) / args.fps);
  return 0;
}
