// Interactive KITTI player using Dear ImGui, GLFW and OpenGL 3.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <GLFW/glfw3.h>
#include <fmt/format.h>
#include <imgui.h>
#include <spdlog/spdlog.h>

#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "roadsense/player/render.hpp"
#include "roadsense/player/session.hpp"

namespace {

namespace fs = std::filesystem;
using rs::player::FrameInputs;
using rs::player::FrameResult;
using rs::player::Session;
using rs::player::Stages;

ImU32 rgb(std::uint32_t hex, int alpha = 255) {
  return IM_COL32((hex >> 16U) & 0xFFU, (hex >> 8U) & 0xFFU, hex & 0xFFU, alpha);
}

cv::Scalar bgr(std::uint32_t hex) {
  return {static_cast<double>(hex & 0xFFU), static_cast<double>((hex >> 8U) & 0xFFU),
          static_cast<double>((hex >> 16U) & 0xFFU)};
}

bool is_light(std::uint32_t hex) {
  const double r = (hex >> 16U) & 0xFFU;
  const double g = (hex >> 8U) & 0xFFU;
  const double b = hex & 0xFFU;
  return 0.299 * r + 0.587 * g + 0.114 * b > 150.0;
}

struct Palette {
  std::uint32_t paper;
  std::uint32_t panel;
  std::uint32_t ink;
  std::uint32_t muted;
  std::uint32_t line;
  std::uint32_t warn;
  std::array<std::uint32_t, 6> stage;  // SYNC RECTIFY CROP DESKEW VOXEL FILTER
  std::array<std::uint32_t, 3> trace;  // speed, yaw rate, acceleration
};

struct Look {
  const char* title_font;
  float title_px;
  const char* label_font;
  float label_px;
  const char* mono_font;
  float mono_px;
  float rounding;
  Palette light;
  Palette dark;
};

#ifndef RS_PLAYER_FONT_DIR
#define RS_PLAYER_FONT_DIR "apps/player/fonts"
#endif

const Look kLook = {
    RS_PLAYER_FONT_DIR "/GL-Nummernschild-Mtl.ttf",
    36.0F,
    RS_PLAYER_FONT_DIR "/din1451alt.ttf",
    24.0F,
    RS_PLAYER_FONT_DIR "/Go-Mono.ttf",
    14.0F,
    2.0F,
    {0xF4F4F1,
     0xE6E6E1,
     0x141414,
     0x6E6E6A,
     0xCFCFC9,
     0xC1121C,
     {0xC1121C, 0x0E518D, 0x2F7D32, 0xF2B700, 0x7A4A2A, 0x141414},
     {0xC1121C, 0x0E518D, 0x141414}},
    {0x1A1B1D,
     0x27292C,
     0xEDEDE8,
     0x8E8F8A,
     0x3A3C40,
     0xFF5A4E,
     {0xD7261E, 0x2F6FB5, 0x3D9446, 0xF2C200, 0x9A6440, 0xEDEDE8},
     {0xF2C200, 0x5B9BE0, 0xEDEDE8}},
};

struct StageChip {
  const char* label;
  const char* timing;  // StageTiming name whose cost is shown on the chip
  bool Stages::*flag;
};

constexpr std::array<StageChip, 6> kChips = {{
    {"SYNC", "", &Stages::sync},
    {"RECTIFY", "rectify", &Stages::rectify},
    {"CROP", "crop", &Stages::crop},
    {"DESKEW", "deskew", &Stages::deskew},
    {"VOXEL", "voxel", &Stages::voxel},
    {"FILTER", "", &Stages::filter},
}};

class Texture {
 public:
  Texture() = default;
  Texture(const Texture&) = delete;
  Texture& operator=(const Texture&) = delete;
  Texture(Texture&&) = delete;
  Texture& operator=(Texture&&) = delete;
  ~Texture() {
    if (id_ != 0) {
      glDeleteTextures(1, &id_);
    }
  }
  void upload(const cv::Mat& bgr) {
    cv::cvtColor(bgr, rgb_, cv::COLOR_BGR2RGB);
    if (id_ == 0) {
      glGenTextures(1, &id_);
    }
    glBindTexture(GL_TEXTURE_2D, id_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, rgb_.cols, rgb_.rows, 0, GL_RGB, GL_UNSIGNED_BYTE,
                 rgb_.data);
    w_ = rgb_.cols;
    h_ = rgb_.rows;
  }
  [[nodiscard]] ImTextureID id() const {
    // ImGui's OpenGL backend passes the GL texture name through its void* texture handle.
    return reinterpret_cast<ImTextureID>(  // NOLINT(performance-no-int-to-ptr)
        static_cast<std::intptr_t>(id_));
  }
  [[nodiscard]] float aspect() const {
    return h_ > 0 ? static_cast<float>(w_) / static_cast<float>(h_) : 1.0F;
  }

 private:
  GLuint id_ = 0;
  int w_ = 0;
  int h_ = 0;
  cv::Mat rgb_;
};

struct Fonts {
  ImFont* body = nullptr;
  ImFont* mono = nullptr;
  ImFont* title = nullptr;
  ImFont* big = nullptr;
};

Fonts load_fonts(const Look& look) {
  ImGuiIO& io = ImGui::GetIO();
  auto load = [&](const char* file, float px) -> ImFont* {
    return fs::exists(file) ? io.Fonts->AddFontFromFileTTF(file, px) : nullptr;
  };
  Fonts f;
  f.body = load(look.label_font, 18.0F);
  f.mono = load(look.mono_font, look.mono_px);
  f.title = load(look.title_font, look.title_px);
  f.big = load(look.label_font, look.label_px);
  if (f.body == nullptr) {
    spdlog::warn("player fonts not found in {}, using the ImGui default font", RS_PLAYER_FONT_DIR);
    f.body = io.Fonts->AddFontDefault();
  }
  f.mono = f.mono != nullptr ? f.mono : f.body;
  f.title = f.title != nullptr ? f.title : f.body;
  f.big = f.big != nullptr ? f.big : f.body;
  return f;
}

void apply_style(const Look& look, const Palette& c, bool dark) {
  ImGuiStyle& st = ImGui::GetStyle();
  if (dark) {
    ImGui::StyleColorsDark(&st);
  } else {
    ImGui::StyleColorsLight(&st);
  }
  st.WindowPadding = ImVec2(18, 14);
  st.FrameRounding = look.rounding;
  st.GrabRounding = look.rounding;
  st.ItemSpacing = ImVec2(10, 8);
  st.Colors[ImGuiCol_WindowBg] = ImColor(rgb(c.paper));
  st.Colors[ImGuiCol_Text] = ImColor(rgb(c.ink));
  st.Colors[ImGuiCol_FrameBg] = ImColor(rgb(c.panel));
  st.Colors[ImGuiCol_FrameBgHovered] = ImColor(rgb(c.line));
  st.Colors[ImGuiCol_FrameBgActive] = ImColor(rgb(c.line));
  st.Colors[ImGuiCol_SliderGrab] = ImColor(rgb(c.ink));
  st.Colors[ImGuiCol_SliderGrabActive] = ImColor(rgb(c.stage[0]));
  st.Colors[ImGuiCol_Button] = ImColor(rgb(c.ink));
  st.Colors[ImGuiCol_ButtonHovered] = ImColor(rgb(c.muted));
  st.Colors[ImGuiCol_ButtonActive] = ImColor(rgb(c.stage[0]));
}

double stage_ms(const FrameResult& r, std::string_view name) {
  double ms = 0.0;
  for (const auto& t : r.timings) {
    if (t.name == name) {
      ms += t.ms;
    }
  }
  return ms;
}

/// Stage toggle drawn as a sign plate: filled with an inner border when on, outlined when off.
bool chip(const StageChip& c, std::uint32_t colour, bool on, const std::string& sub, ImVec2 size,
          const Fonts& f, const Look& look, const Palette& pal, int key) {
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  ImGui::PushID(c.label);
  const bool clicked = ImGui::InvisibleButton("chip", size);
  const bool hover = ImGui::IsItemHovered();
  ImGui::PopID();
  const ImVec2 q(p.x + size.x, p.y + size.y);
  const ImU32 fg = is_light(colour) ? rgb(0x141414) : rgb(0xFFFFFF);
  if (on) {
    dl->AddRectFilled(p, q, rgb(colour, hover ? 225 : 255), look.rounding);
    dl->AddRect(ImVec2(p.x + 4, p.y + 4), ImVec2(q.x - 4, q.y - 4), fg, look.rounding, 0, 1.5F);
  } else {
    dl->AddRectFilled(p, q, rgb(pal.panel), look.rounding);
    dl->AddRect(p, q, rgb(colour, hover ? 255 : 150), look.rounding, 0, 2.0F);
  }
  const ImU32 text = on ? fg : rgb(pal.muted);
  const std::string k = std::to_string(key);
  ImGui::PushFont(f.big);
  dl->AddText(ImVec2(p.x + 14, p.y + 9), text, c.label);
  ImGui::PopFont();
  ImGui::PushFont(f.mono);
  dl->AddText(ImVec2(p.x + 14, p.y + size.y - 24), text, sub.c_str());
  dl->AddText(ImVec2(q.x - 20, p.y + 10), text, k.c_str());
  ImGui::PopFont();
  return clicked;
}

/// Whole-drive signal with the current time marked.
void trace_plot(const char* label, const char* unit, const std::vector<float>& t,
                const std::vector<float>& raw, const std::vector<float>& shown, double now,
                double value, std::uint32_t colour, ImVec2 size, const Fonts& f,
                const Palette& pal) {
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 p = ImGui::GetCursorScreenPos();
  ImGui::Dummy(size);
  if (t.size() < 2) {
    return;
  }
  const auto [lo_it, hi_it] = std::minmax_element(raw.begin(), raw.end());
  float lo = *lo_it;
  float hi = *hi_it;
  const float pad = std::max(0.1F, 0.1F * (hi - lo));
  lo -= pad;
  hi += pad;
  const float t0 = t.front();
  const float t1 = t.back();
  const float top = p.y + 26.0F;
  const float h = size.y - 30.0F;
  auto xy = [&](float tt, float v) {
    return ImVec2(p.x + (tt - t0) / (t1 - t0) * size.x, top + (hi - v) / (hi - lo) * h);
  };
  dl->AddLine(ImVec2(p.x, top + h), ImVec2(p.x + size.x, top + h), rgb(pal.line));
  auto poly = [&](const std::vector<float>& v, ImU32 col, float thick) {
    std::vector<ImVec2> pts;
    pts.reserve(t.size() / 2 + 1);
    for (std::size_t i = 0; i < t.size(); i += 2) {
      pts.push_back(xy(t[i], v[i]));
    }
    dl->AddPolyline(pts.data(), static_cast<int>(pts.size()), col, 0, thick);
  };
  if (&shown != &raw) {
    poly(raw, rgb(pal.muted, 90), 1.0F);
  }
  poly(shown, rgb(colour), 2.0F);
  const float x = xy(static_cast<float>(now), 0.0F).x;
  dl->AddLine(ImVec2(x, top - 4), ImVec2(x, top + h), rgb(pal.ink), 1.5F);
  ImGui::PushFont(f.mono);
  dl->AddText(ImVec2(p.x, p.y), rgb(pal.muted), label);
  ImGui::PopFont();
  ImGui::PushFont(f.big);
  const std::string v = fmt::format("{:+.1f} {}", value, unit);
  const ImVec2 ts = ImGui::CalcTextSize(v.c_str());
  dl->AddText(ImVec2(p.x + size.x - ts.x, p.y - 2), rgb(pal.ink), v.c_str());
  ImGui::PopFont();
}

std::optional<Stages> parse_stage_list(std::string_view list, Stages s, bool value) {
  while (!list.empty()) {
    const auto comma = list.find(',');
    const std::string_view name = list.substr(0, comma);
    bool found = false;
    for (const StageChip& c : kChips) {
      std::string lower = c.label;
      std::transform(lower.begin(), lower.end(), lower.begin(),
                     [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
      if (lower == name) {
        s.*c.flag = value;
        found = true;
      }
    }
    if (!found) {
      return std::nullopt;
    }
    list = comma == std::string_view::npos ? std::string_view{} : list.substr(comma + 1);
  }
  return s;
}

struct Options {
  fs::path drive;
  std::size_t frame = 0;
  Stages stages;
  int width = 1600;
  int height = 940;
  fs::path screenshot;
  bool dark = false;
};

std::optional<Options> parse_args(int argc, char** argv) {
  Options o;
  const std::vector<std::string_view> args(argv + 1, argv + argc);
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    const bool has_value = i + 1 < args.size();
    if (a == "--frame" && has_value) {
      o.frame = static_cast<std::size_t>(std::stoul(std::string(args[++i])));
    } else if ((a == "--off" || a == "--on") && has_value) {
      const auto s = parse_stage_list(args[++i], o.stages, a == "--on");
      if (!s) {
        spdlog::error("unknown stage in '{}'", args[i]);
        return std::nullopt;
      }
      o.stages = *s;
    } else if (a == "--size" && has_value) {
      if (std::sscanf(std::string(args[++i]).c_str(), "%dx%d", &o.width, &o.height) != 2) {
        spdlog::error("--size expects WxH");
        return std::nullopt;
      }
    } else if (a == "--theme" && has_value) {
      const std::string_view t = args[++i];
      if (t != "light" && t != "dark") {
        spdlog::error("--theme expects light or dark");
        return std::nullopt;
      }
      o.dark = t == "dark";
    } else if (a == "--screenshot" && has_value) {
      o.screenshot = std::string(args[++i]);
    } else if (o.drive.empty() && !a.starts_with("--")) {
      o.drive = std::string(a);
    } else {
      spdlog::error("unexpected argument '{}'", a);
      return std::nullopt;
    }
  }
  if (o.drive.empty()) {
    spdlog::error(
        "usage: roadsense_player EXTRACT_DIR [--frame N] [--off a,b] [--on voxel] "
        "[--theme light|dark] [--size WxH] [--screenshot out.png]");
    return std::nullopt;
  }
  return o;
}

bool save_screenshot(GLFWwindow* window, const fs::path& path) {
  int w = 0;
  int h = 0;
  glfwGetFramebufferSize(window, &w, &h);
  cv::Mat rgb_img(h, w, CV_8UC3);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadBuffer(GL_BACK);
  glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, rgb_img.data);
  cv::Mat bgr;
  cv::cvtColor(rgb_img, bgr, cv::COLOR_RGB2BGR);
  cv::flip(bgr, bgr, 0);
  return cv::imwrite(path.string(), bgr);
}

class Player {
 public:
  Player(const Session& s, const Options& o, const Fonts& f)
      : s_(s),
        stages_(o.stages),
        frame_(std::min(o.frame, s.frame_count() - 1)),
        f_(f),
        look_(kLook),
        dark_(o.dark) {
    apply_style(look_, palette(), dark_);
  }

  [[nodiscard]] const Palette& palette() const { return dark_ ? look_.dark : look_.light; }

  void draw(float width, float height) {
    update();
    const float pad = 18.0F;
    const float inner = width - 2.0F * pad;

    ImGui::PushFont(f_.title);
    ImGui::TextUnformatted("ROADSENSE");
    ImGui::PopFont();
    ImGui::SameLine();
    ImGui::PushFont(f_.mono);
    ImGui::SetCursorPosY(ImGui::GetCursorPosY() + 0.5F * (look_.title_px - look_.mono_px) - 2.0F);
    ImGui::TextColored(ImColor(rgb(palette().muted)), "%s  ·  image_0%d  ·  frame %3zu / %zu",
                       s_.drive().name.c_str(), s_.camera(), frame_, s_.frame_count() - 1);
    ImGui::PopFont();

    // Camera with projected LiDAR.
    const float cam_h = std::min(inner / camera_tex_.aspect(), 0.46F * height);
    const float cam_w = cam_h * camera_tex_.aspect();
    ImGui::SetCursorPosX(pad + 0.5F * (inner - cam_w));
    ImGui::Image(camera_tex_.id(), ImVec2(cam_w, cam_h));

    const float timeline_h = 44.0F;
    const float row_h = height - ImGui::GetCursorPosY() - timeline_h - pad;
    const float bev = std::max(row_h, 120.0F);
    ImGui::Image(bev_tex_.id(), ImVec2(bev, bev));
    ImGui::SameLine(0, 22);
    const float rest = inner - bev - 22.0F;
    const float pipe_w = 0.48F * rest;
    ImGui::BeginGroup();
    draw_pipeline(pipe_w, bev);
    ImGui::EndGroup();
    ImGui::SameLine(0, 26);
    ImGui::BeginGroup();
    draw_sensors(rest - pipe_w - 26.0F, bev);
    ImGui::EndGroup();

    draw_timeline(inner);
    handle_keys();
  }

 private:
  void update() {
    if (playing_ &&
        std::chrono::steady_clock::now() - last_step_ >= std::chrono::milliseconds(100)) {
      frame_ = (frame_ + 1) % s_.frame_count();
      last_step_ = std::chrono::steady_clock::now();
    }
    if (!inputs_ || inputs_->frame != frame_ || inputs_->synced != stages_.sync) {
      auto in = s_.load(frame_, stages_.sync);
      if (!in) {
        error_ = in.error().describe();
        return;
      }
      inputs_ = std::move(*in);
      dirty_ = true;
    }
    if (dirty_ || !(stages_ == shown_stages_)) {
      auto r = s_.process(*inputs_, stages_);
      if (!r) {
        error_ = r.error().describe();
        return;
      }
      error_.clear();
      result_ = std::move(*r);
      shown_stages_ = stages_;
      camera_tex_.upload(rs::player::draw_projection(*result_));
      const Palette& c = palette();
      bev_tex_.upload(rs::player::draw_bird_eye(
          s_, *result_, stages_.filter,
          {.size_px = 640, .palette = {bgr(c.paper), bgr(c.ink), bgr(c.line)}}));
      dirty_ = false;
    }
  }

  void draw_pipeline(float w, float h) {
    const float gap = 10.0F;
    const ImVec2 size((w - gap) / 2.0F, std::min(74.0F, (h - 120.0F) / 3.0F - gap));
    for (std::size_t i = 0; i < kChips.size(); ++i) {
      const StageChip& c = kChips[i];
      std::string sub;
      if (c.flag == &Stages::sync) {
        sub = fmt::format("lidar {:+.1f} ms", inputs_ ? inputs_->sweep_offset_ms : 0.0);
      } else if (c.flag == &Stages::filter) {
        sub = fmt::format("{} gnss outliers", s_.gnss_outliers());
      } else if (result_ && stages_.*c.flag) {
        sub = fmt::format("{:.1f} ms", stage_ms(*result_, c.timing));
      } else {
        sub = "off";
      }
      if (i % 2 == 1) {
        ImGui::SameLine(0, gap);
      }
      if (chip(c, palette().stage[i], stages_.*c.flag, sub, size, f_, look_, palette(),
               static_cast<int>(i) + 1)) {
        stages_.*c.flag = !(stages_.*c.flag);
      }
    }
    if (!result_) {
      return;
    }
    ImGui::Dummy(ImVec2(0, 6));
    ImGui::PushFont(f_.mono);
    const auto stat = [&](const char* k, const std::string& v) {
      ImGui::TextColored(ImColor(rgb(palette().muted)), "%-8s", k);
      ImGui::SameLine();
      ImGui::TextUnformatted(v.c_str());
    };
    double total = 0.0;
    for (const auto& t : result_->timings) {
      total += t.ms;
    }
    stat("points", fmt::format("{} -> {} -> {} in view", result_->raw_points, result_->cloud.size(),
                               result_->projected.size()));
    stat("deskew", stages_.deskew ? fmt::format("max {:.2f} m", result_->max_deskew_m) : "off");
    stat("frame", fmt::format("{:.1f} ms C++ (read + stages)", total));
    for (const auto& wmsg : result_->warnings) {
      ImGui::TextColored(ImColor(rgb(palette().warn)), "%s", wmsg.c_str());
    }
    if (!error_.empty()) {
      ImGui::TextColored(ImColor(rgb(palette().warn)), "%s", error_.c_str());
    }
    ImGui::PopFont();
  }

  void draw_sensors(float w, float h) {
    const rs::player::SensorTrace& raw = s_.trace(false);
    const rs::player::SensorTrace& shown = s_.trace(stages_.filter);
    const double now = inputs_ ? s_.seconds(inputs_->image_time) : 0.0;
    const ImVec2 size(w, h / 3.0F - 10.0F);
    const double speed = result_ ? result_->speed_kmh : 0.0;
    const double yaw = result_ ? result_->yaw_rate_dps : 0.0;
    const double acc = result_ ? result_->accel_mps2 : 0.0;
    const Palette& c = palette();
    trace_plot("SPEED", "km/h", raw.t_s, raw.speed_kmh, shown.speed_kmh, now, speed, c.trace[0],
               size, f_, c);
    trace_plot("YAW RATE", "°/s", raw.t_s, raw.yaw_rate_dps, shown.yaw_rate_dps, now, yaw,
               c.trace[1], size, f_, c);
    trace_plot("ACCEL", "m/s²", raw.t_s, raw.accel_mps2, shown.accel_mps2, now, acc, c.trace[2],
               size, f_, c);
  }

  void draw_timeline(float w) {
    ImGui::PushFont(f_.big);
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(ImColor(rgb(palette().paper))));
    if (ImGui::Button(playing_ ? "PAUSE" : "PLAY", ImVec2(96, 36))) {
      playing_ = !playing_;
    }
    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(ImColor(rgb(palette().panel))));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(ImColor(rgb(palette().line))));
    const bool theme_clicked = ImGui::Button(dark_ ? "LIGHT" : "DARK", ImVec2(96, 36));
    ImGui::PopStyleColor(2);
    // Toggle after the pop: popping would restore the previous theme's button colours.
    if (theme_clicked) {
      toggle_theme();
    }
    ImGui::PopFont();
    ImGui::SameLine();
    int f = static_cast<int>(frame_);
    ImGui::SetNextItemWidth(w - 2.0F * 96.0F - 10.0F - 120.0F);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(8, 9));
    if (ImGui::SliderInt("##t", &f, 0, static_cast<int>(s_.frame_count()) - 1, "")) {
      frame_ = static_cast<std::size_t>(f);
    }
    ImGui::PopStyleVar();
    ImGui::SameLine();
    ImGui::PushFont(f_.big);
    ImGui::Text("%5.1f s", inputs_ ? s_.seconds(inputs_->image_time) : 0.0);
    ImGui::PopFont();
  }

  void toggle_theme() {
    dark_ = !dark_;
    apply_style(look_, palette(), dark_);
    dirty_ = true;
  }

  void handle_keys() {
#if IMGUI_VERSION_NUM >= 18700
    if (ImGui::IsKeyPressed(ImGuiKey_T)) {
#else
    if (ImGui::IsKeyPressed(static_cast<int>(GLFW_KEY_T))) {
#endif
      toggle_theme();
    }
    if (ImGui::IsKeyPressed(ImGui::GetKeyIndex(ImGuiKey_Space))) {
      playing_ = !playing_;
    }
    if (ImGui::IsKeyPressed(ImGui::GetKeyIndex(ImGuiKey_RightArrow))) {
      frame_ = std::min(frame_ + 1, s_.frame_count() - 1);
    }
    if (ImGui::IsKeyPressed(ImGui::GetKeyIndex(ImGuiKey_LeftArrow)) && frame_ > 0) {
      --frame_;
    }
    for (std::size_t i = 0; i < kChips.size(); ++i) {
#if IMGUI_VERSION_NUM >= 18700
      if (ImGui::IsKeyPressed(static_cast<ImGuiKey>(ImGuiKey_1 + static_cast<int>(i)))) {
#else
      if (ImGui::IsKeyPressed(static_cast<int>(GLFW_KEY_1 + static_cast<int>(i)))) {
#endif
        stages_.*kChips[i].flag = !(stages_.*kChips[i].flag);
      }
    }
  }

  const Session& s_;
  Stages stages_;
  Stages shown_stages_;
  std::size_t frame_ = 0;
  const Fonts& f_;
  const Look& look_;
  bool dark_ = false;
  bool playing_ = false;
  bool dirty_ = true;
  std::chrono::steady_clock::time_point last_step_ = std::chrono::steady_clock::now();
  std::optional<FrameInputs> inputs_;
  std::optional<FrameResult> result_;
  std::string error_;
  Texture camera_tex_;
  Texture bev_tex_;
};

int run(const Options& o) {
  auto session = Session::open(o.drive);
  if (!session) {
    spdlog::error("{}", session.error().describe());
    return 1;
  }
  if (glfwInit() == GLFW_FALSE) {
    spdlog::error("GLFW init failed (no display? use xvfb-run)");
    return 1;
  }
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  GLFWwindow* window = glfwCreateWindow(o.width, o.height, "RoadSense player", nullptr, nullptr);
  if (window == nullptr) {
    spdlog::error("could not create an OpenGL 3.0 window");
    glfwTerminate();
    return 1;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::GetIO().IniFilename = nullptr;
  const Fonts fonts = load_fonts(kLook);
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 130");

  int code = 0;
  {
    Player player(*session, o, fonts);
    int rendered = 0;
    while (glfwWindowShouldClose(window) == 0) {
      glfwPollEvents();
      ImGui_ImplOpenGL3_NewFrame();
      ImGui_ImplGlfw_NewFrame();
      ImGui::NewFrame();
      int w = 0;
      int h = 0;
      glfwGetWindowSize(window, &w, &h);
      ImGui::SetNextWindowPos(ImVec2(0, 0));
      ImGui::SetNextWindowSize(ImVec2(static_cast<float>(w), static_cast<float>(h)));
      ImGui::Begin("player", nullptr,
                   ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                       ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
      player.draw(static_cast<float>(w), static_cast<float>(h));
      ImGui::End();
      ImGui::Render();
      int fw = 0;
      int fh = 0;
      glfwGetFramebufferSize(window, &fw, &fh);
      glViewport(0, 0, fw, fh);
      const ImVec4 bg = ImColor(rgb(player.palette().paper));
      glClearColor(bg.x, bg.y, bg.z, 1.0F);
      glClear(GL_COLOR_BUFFER_BIT);
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      if (!o.screenshot.empty() && ++rendered == 3) {
        code = save_screenshot(window, o.screenshot) ? 0 : 1;
        spdlog::info("screenshot {} -> {}", code == 0 ? "written" : "FAILED",
                     o.screenshot.string());
        glfwSetWindowShouldClose(window, GLFW_TRUE);
      }
      glfwSwapBuffers(window);
    }
  }
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwDestroyWindow(window);
  glfwTerminate();
  return code;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto o = parse_args(argc, argv);
    return o ? run(*o) : 2;
  } catch (const std::exception& e) {
    spdlog::error("{}", e.what());
    return 1;
  }
}
