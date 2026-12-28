#include "mower_core/grid_map.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace mower_core {

namespace {

struct Pose6 {
  double x{0}, y{0}, z{0}, r{0}, p{0}, yaw{0};
};

Pose6 parsePose6(const std::string& text) {
  std::istringstream iss(text);
  Pose6 out;
  iss >> out.x >> out.y >> out.z >> out.r >> out.p >> out.yaw;
  return out;
}

Pose6 composePlanar(const Pose6& a, const Pose6& b) {
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return Pose6{
      a.x + c * b.x - s * b.y,
      a.y + s * b.x + c * b.y,
      a.z + b.z,
      a.r + b.r,
      a.p + b.p,
      a.yaw + b.yaw,
  };
}

struct TagBlock {
  std::string name;
  std::string body;
};

std::vector<TagBlock> findNamedBlocks(const std::string& xml, const std::string& tag) {
  std::vector<TagBlock> out;
  const std::string open_prefix = "<" + tag + " ";
  const std::string close_tag = "</" + tag + ">";
  size_t pos = 0;
  while (true) {
    const size_t start = xml.find(open_prefix, pos);
    if (start == std::string::npos) break;
    const size_t gt = xml.find(">", start + open_prefix.size());
    if (gt == std::string::npos) break;
    const std::string attrs = xml.substr(start + open_prefix.size(), gt - (start + open_prefix.size()));
    std::string name;
    const size_t npos = attrs.find("name=\"");
    if (npos != std::string::npos) {
      const size_t nend = attrs.find("\"", npos + 6);
      if (nend != std::string::npos) {
        name = attrs.substr(npos + 6, nend - (npos + 6));
      }
    }
    if (!attrs.empty() && attrs.back() == '/') {
      pos = gt + 1;
      continue;
    }
    const size_t end = xml.find(close_tag, gt + 1);
    if (end == std::string::npos) break;
    out.push_back(TagBlock{name, xml.substr(gt + 1, end - (gt + 1))});
    pos = end + close_tag.size();
  }
  return out;
}

std::string extractTagText(const std::string& block, const std::string& tag) {
  const std::string open = "<" + tag + ">";
  const std::string close = "</" + tag + ">";
  const auto p1 = block.find(open);
  if (p1 == std::string::npos) return "";
  const auto p2 = block.find(close, p1 + open.size());
  if (p2 == std::string::npos) return "";
  return block.substr(p1 + open.size(), p2 - (p1 + open.size()));
}

// 1D squared distance transform (Felzenszwalb & Huttenlocher, O(N))
void edt1D(const std::vector<float>& f, int n, std::vector<float>& d,
           std::vector<int>& v, std::vector<float>& z) {
  int k = 0;
  v[0] = 0;
  z[0] = -std::numeric_limits<float>::infinity();
  z[1] = std::numeric_limits<float>::infinity();
  for (int q = 1; q < n; ++q) {
    float s = 0.0f;
    while (true) {
      const int vk = v[k];
      s = ((f[q] + static_cast<float>(q * q)) - (f[vk] + static_cast<float>(vk * vk))) /
          static_cast<float>(2 * q - 2 * vk);
      if (s > z[k]) break;
      --k;
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = std::numeric_limits<float>::infinity();
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < static_cast<float>(q)) ++k;
    const float diff = static_cast<float>(q - v[k]);
    d[q] = diff * diff + f[v[k]];
  }
}

struct ObstacleShape {
  enum Type { kBox, kCylinder } type{kBox};
  Pose6 pose;
  double sx{0}, sy{0}, sz{0};
  double radius{0};
  bool is_lawn_visual{false};
};

}  // namespace

GridMap::GridMap(int width, int height, double resolution, Eigen::Vector2d origin)
    : width_(width),
      height_(height),
      resolution_(resolution),
      origin_(std::move(origin)),
      raw_blocked_(static_cast<size_t>(width * height), 0),
      keepout_(static_cast<size_t>(width * height), 0),
      inflated_blocked_(static_cast<size_t>(width * height), 0),
      lawn_mask_(static_cast<size_t>(width * height), 0),
      clearance_m_(static_cast<size_t>(width * height), 100.0f) {}

GridIndex GridMap::worldToCell(const Eigen::Vector2d& xy) const noexcept {
  const int col = static_cast<int>(std::floor((xy.x() - origin_.x()) / resolution_));
  const int row = static_cast<int>(std::floor((xy.y() - origin_.y()) / resolution_));
  return GridIndex{row, col};
}

Eigen::Vector2d GridMap::cellToWorld(int row, int col) const noexcept {
  return Eigen::Vector2d(origin_.x() + (static_cast<double>(col) + 0.5) * resolution_,
                         origin_.y() + (static_cast<double>(row) + 0.5) * resolution_);
}

bool GridMap::isRawBlocked(int row, int col) const noexcept {
  if (!inBounds(row, col)) return true;
  const size_t i = static_cast<size_t>(idx(row, col));
  return raw_blocked_[i] != 0 || keepout_[i] != 0;
}

bool GridMap::isInflatedBlocked(int row, int col) const noexcept {
  if (!inBounds(row, col)) return true;
  return inflated_blocked_[static_cast<size_t>(idx(row, col))] != 0;
}

bool GridMap::isInflatedFreeWorld(const Eigen::Vector2d& xy) const noexcept {
  const auto rc = worldToCell(xy);
  return !isInflatedBlocked(rc.row, rc.col);
}

bool GridMap::isLawn(int row, int col) const noexcept {
  if (!inBounds(row, col)) return false;
  return lawn_mask_[static_cast<size_t>(idx(row, col))] != 0;
}

float GridMap::clearanceAt(int row, int col) const noexcept {
  if (!inBounds(row, col)) return 0.0f;
  return clearance_m_[static_cast<size_t>(idx(row, col))];
}

float GridMap::clearanceWorld(const Eigen::Vector2d& xy) const noexcept {
  const auto rc = worldToCell(xy);
  return clearanceAt(rc.row, rc.col);
}

void GridMap::setRawObstacle(int row, int col, bool occupied) {
  if (inBounds(row, col)) {
    raw_blocked_[static_cast<size_t>(idx(row, col))] = occupied ? 1 : 0;
  }
}

void GridMap::addKeepoutBox(double xmin, double xmax, double ymin, double ymax) {
  for (int r = 0; r < height_; ++r) {
    for (int c = 0; c < width_; ++c) {
      const auto p = cellToWorld(r, c);
      if (p.x() >= xmin && p.x() <= xmax && p.y() >= ymin && p.y() <= ymax) {
        keepout_[static_cast<size_t>(idx(r, c))] = 1;
      }
    }
  }
  rebuildDistanceAndInflation(inflation_radius_);
}

void GridMap::computeExactEDT() {
  constexpr float kInf = 1e12f;
  const int n = width_ * height_;
  std::vector<float> grid_sq(static_cast<size_t>(n), kInf);
  bool any_obs = false;
  for (int i = 0; i < n; ++i) {
    if (raw_blocked_[static_cast<size_t>(i)] || keepout_[static_cast<size_t>(i)]) {
      grid_sq[static_cast<size_t>(i)] = 0.0f;
      any_obs = true;
    }
  }
  if (!any_obs) {
    std::fill(clearance_m_.begin(), clearance_m_.end(), 100.0f);
    return;
  }

  const int max_dim = std::max(width_, height_);
  std::vector<float> f(static_cast<size_t>(max_dim));
  std::vector<float> d(static_cast<size_t>(max_dim));
  std::vector<int> v(static_cast<size_t>(max_dim));
  std::vector<float> z(static_cast<size_t>(max_dim + 1));

  // Pass 1: columns
  for (int c = 0; c < width_; ++c) {
    for (int r = 0; r < height_; ++r) {
      f[static_cast<size_t>(r)] = grid_sq[static_cast<size_t>(idx(r, c))];
    }
    edt1D(f, height_, d, v, z);
    for (int r = 0; r < height_; ++r) {
      grid_sq[static_cast<size_t>(idx(r, c))] = d[static_cast<size_t>(r)];
    }
  }
  // Pass 2: rows
  for (int r = 0; r < height_; ++r) {
    for (int c = 0; c < width_; ++c) {
      f[static_cast<size_t>(c)] = grid_sq[static_cast<size_t>(idx(r, c))];
    }
    edt1D(f, width_, d, v, z);
    for (int c = 0; c < width_; ++c) {
      const float dist_cells = std::sqrt(std::max(0.0f, d[static_cast<size_t>(c)]));
      clearance_m_[static_cast<size_t>(idx(r, c))] =
          dist_cells * static_cast<float>(resolution_);
    }
  }
}

void GridMap::rebuildDistanceAndInflation(double inflation_radius) {
  inflation_radius_ = inflation_radius;
  computeExactEDT();
  const float thresh = static_cast<float>(inflation_radius);
  for (size_t i = 0; i < clearance_m_.size(); ++i) {
    inflated_blocked_[i] =
        (raw_blocked_[i] || keepout_[i] || clearance_m_[i] <= thresh) ? 1 : 0;
  }
}

bool GridMap::isSegmentFree(const Eigen::Vector2d& a,
                            const Eigen::Vector2d& b,
                            double min_clearance) const noexcept {
  const double dist = (b - a).norm();
  const int steps = std::max(1, static_cast<int>(std::ceil(dist / (resolution_ * 0.40))));
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const Eigen::Vector2d p = a + t * (b - a);
    if (min_clearance < 0.0) {
      if (!isInflatedFreeWorld(p)) return false;
    } else {
      if (clearanceWorld(p) < static_cast<float>(min_clearance)) return false;
    }
  }
  return true;
}

bool GridMap::isPoseCollisionFree(const Pose2D& pose,
                                  const RobotFootprint& fp,
                                  double extra_margin) const noexcept {
  const Eigen::Vector2d center(pose.x, pose.y);
  const float center_clr = clearanceWorld(center);
  if (center_clr <= 0.0f) return false;
  // Fast O(1) ESDF accept when clearly outside circumscribed radius
  if (center_clr >= static_cast<float>(fp.circumscribed_radius + extra_margin + resolution_)) {
    return true;
  }
  // Exact 610x450mm oriented box perimeter check for narrow passages / docking
  const auto corners = fp.cornersWorld(pose, extra_margin);
  for (size_t i = 0; i < 4; ++i) {
    const auto& p0 = corners[i];
    const auto& p1 = corners[(i + 1) % 4];
    const double len = (p1 - p0).norm();
    const int samples = std::max(2, static_cast<int>(std::ceil(len / (resolution_ * 0.5))));
    for (int k = 0; k <= samples; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(samples);
      const auto rc = worldToCell(p0 + t * (p1 - p0));
      if (isRawBlocked(rc.row, rc.col)) return false;
    }
  }
  return true;
}

int GridMap::countLawnCells() const noexcept {
  int cnt = 0;
  for (auto v : lawn_mask_) cnt += (v != 0 ? 1 : 0);
  return cnt;
}

int GridMap::countFreeCells() const noexcept {
  int cnt = 0;
  for (auto v : inflated_blocked_) cnt += (v == 0 ? 1 : 0);
  return cnt;
}

GridMap GridMap::fromSdfFile(const std::string& sdf_path,
                             double resolution,
                             double inflation_radius,
                             double margin_bounds) {
  std::ifstream ifs(sdf_path);
  if (!ifs) {
    throw std::runtime_error("Cannot open SDF file: " + sdf_path);
  }
  std::stringstream buffer;
  buffer << ifs.rdbuf();
  const std::string xml = buffer.str();

  std::vector<ObstacleShape> shapes;
  double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;

  for (const auto& mb : findNamedBlocks(xml, "model")) {
    const std::string& model_name = mb.name;
    const std::string& body = mb.body;
    if (model_name.find("moving_") != std::string::npos ||
        model_name.find("wet_grass") != std::string::npos ||
        model_name.find("gentle_slope") != std::string::npos) {
      continue;
    }

    // Model-level pose sits before first <link
    const auto link_pos = body.find("<link");
    const std::string header = link_pos == std::string::npos ? body : body.substr(0, link_pos);
    const Pose6 model_pose = parsePose6(extractTagText(header, "pose"));

    const bool is_lawn_model =
        (model_name == "south_grass" || model_name == "north_grass");
    if (is_lawn_model) {
      for (const auto& vb : findNamedBlocks(body, "visual")) {
        const std::string& vbody = vb.body;
        const std::string size_str = extractTagText(vbody, "size");
        if (size_str.empty()) continue;
        const Pose6 vpose = composePlanar(model_pose, parsePose6(extractTagText(vbody, "pose")));
        std::istringstream siss(size_str);
        ObstacleShape sh;
        sh.type = ObstacleShape::kBox;
        sh.pose = vpose;
        sh.is_lawn_visual = true;
        siss >> sh.sx >> sh.sy >> sh.sz;
        shapes.push_back(sh);
        xmin = std::min(xmin, vpose.x - sh.sx * 0.5);
        xmax = std::max(xmax, vpose.x + sh.sx * 0.5);
        ymin = std::min(ymin, vpose.y - sh.sy * 0.5);
        ymax = std::max(ymax, vpose.y + sh.sy * 0.5);
      }
    }

    for (const auto& cb : findNamedBlocks(body, "collision")) {
      const std::string& cbody = cb.body;
      if (cbody.find("<plane>") != std::string::npos) continue;
      const Pose6 cpose = composePlanar(model_pose, parsePose6(extractTagText(cbody, "pose")));

      if (cbody.find("<box>") != std::string::npos) {
        std::istringstream siss(extractTagText(cbody, "size"));
        ObstacleShape sh;
        sh.type = ObstacleShape::kBox;
        sh.pose = cpose;
        siss >> sh.sx >> sh.sy >> sh.sz;
        // Ignore flat floor pads lower than 3cm unless dock/curb
        if (cpose.z + sh.sz * 0.5 < 0.03) continue;
        shapes.push_back(sh);
        const double cy = std::abs(std::cos(cpose.yaw));
        const double sy = std::abs(std::sin(cpose.yaw));
        const double ext_x = 0.5 * (cy * sh.sx + sy * sh.sy);
        const double ext_y = 0.5 * (sy * sh.sx + cy * sh.sy);
        xmin = std::min(xmin, cpose.x - ext_x);
        xmax = std::max(xmax, cpose.x + ext_x);
        ymin = std::min(ymin, cpose.y - ext_y);
        ymax = std::max(ymax, cpose.y + ext_y);
      } else if (cbody.find("<cylinder>") != std::string::npos ||
                 cbody.find("<sphere>") != std::string::npos) {
        ObstacleShape sh;
        sh.type = ObstacleShape::kCylinder;
        sh.pose = cpose;
        sh.radius = std::stod(extractTagText(cbody, "radius"));
        shapes.push_back(sh);
        xmin = std::min(xmin, cpose.x - sh.radius);
        xmax = std::max(xmax, cpose.x + sh.radius);
        ymin = std::min(ymin, cpose.y - sh.radius);
        ymax = std::max(ymax, cpose.y + sh.radius);
      }
    }
  }

  if (shapes.empty()) {
    throw std::runtime_error("No valid collision shapes parsed from SDF: " + sdf_path);
  }

  xmin -= margin_bounds;
  ymin -= margin_bounds;
  xmax += margin_bounds;
  ymax += margin_bounds;
  const int w = static_cast<int>(std::ceil((xmax - xmin) / resolution));
  const int h = static_cast<int>(std::ceil((ymax - ymin) / resolution));

  GridMap grid(w, h, resolution, Eigen::Vector2d(xmin, ymin));
  const double half_cell = 0.5 * resolution;

  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      const Eigen::Vector2d p = grid.cellToWorld(r, c);
      const size_t i = static_cast<size_t>(grid.idx(r, c));
      for (const auto& sh : shapes) {
        const double dx = p.x() - sh.pose.x;
        const double dy = p.y() - sh.pose.y;
        if (sh.type == ObstacleShape::kBox) {
          const double ca = std::cos(sh.pose.yaw);
          const double sa = std::sin(sh.pose.yaw);
          const double ux = ca * dx + sa * dy;
          const double uy = -sa * dx + ca * dy;
          const double pad = sh.is_lawn_visual ? 0.0 : half_cell * 0.7;
          if (std::abs(ux) <= sh.sx * 0.5 + pad && std::abs(uy) <= sh.sy * 0.5 + pad) {
            if (sh.is_lawn_visual) {
              grid.lawn_mask_[i] = 1;
            } else {
              grid.raw_blocked_[i] = 1;
            }
          }
        } else {
          if (std::hypot(dx, dy) <= sh.radius + half_cell * 0.7) {
            grid.raw_blocked_[i] = 1;
          }
        }
      }
    }
  }

  grid.rebuildDistanceAndInflation(inflation_radius);
  return grid;
}


void GridMap::setLawnCell(int row, int col, bool is_lawn) {
  if (!inBounds(row, col)) return;
  lawn_mask_[idx(row, col)] = is_lawn ? 1 : 0;
}

GridMap GridMap::fromOccupancyMatrix(int width,
                                     int height,
                                     double resolution,
                                     Eigen::Vector2d origin,
                                     const std::vector<uint8_t>& blocked,
                                     double inflation_radius) {
  if (width <= 0 || height <= 0 || resolution <= 0.0 ||
      blocked.size() != static_cast<size_t>(width) * static_cast<size_t>(height)) {
    throw std::runtime_error("Invalid arguments to GridMap::fromOccupancyMatrix");
  }
  GridMap grid(width, height, resolution, origin);
  for (size_t i = 0; i < blocked.size(); ++i) {
    grid.raw_blocked_[i] = blocked[i] ? 1 : 0;
    grid.lawn_mask_[i] = blocked[i] ? 0 : 1;
  }
  grid.rebuildDistanceAndInflation(inflation_radius);
  return grid;
}

namespace {

std::string trimCopy(const std::string& s) {
  size_t a = 0;
  while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
  size_t b = s.size();
  while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
  return s.substr(a, b - a);
}

std::string nextPgmToken(std::istream& is) {
  std::string tok;
  while (is >> tok) {
    if (!tok.empty() && tok[0] == '#') {
      std::string skip;
      std::getline(is, skip);
      continue;
    }
    return tok;
  }
  return "";
}

}  // namespace

GridMap GridMap::fromRosMapYaml(const std::string& yaml_path,
                                double inflation_radius,
                                bool unknown_as_obstacle) {
  std::ifstream yifs(yaml_path);
  if (!yifs) {
    throw std::runtime_error("Failed to open ROS map YAML: " + yaml_path);
  }

  std::string image_rel;
  double resolution = 0.05;
  double ox = 0.0, oy = 0.0;
  int negate = 0;
  double occ_thresh = 0.65;
  double free_thresh = 0.196;

  std::string line;
  while (std::getline(yifs, line)) {
    const auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    const std::string key = trimCopy(line.substr(0, colon));
    std::string val = trimCopy(line.substr(colon + 1));
    if (val.size() >= 2 &&
        ((val.front() == '"' && val.back() == '"') ||
         (val.front() == '\'' && val.back() == '\''))) {
      val = val.substr(1, val.size() - 2);
    }
    if (key == "image") {
      image_rel = val;
    } else if (key == "resolution") {
      resolution = std::stod(val);
    } else if (key == "negate") {
      negate = std::stoi(val);
    } else if (key == "occupied_thresh") {
      occ_thresh = std::stod(val);
    } else if (key == "free_thresh") {
      free_thresh = std::stod(val);
    } else if (key == "origin") {
      for (char& ch : val) {
        if (ch == '[' || ch == ']' || ch == ',') ch = ' ';
      }
      std::istringstream iss(val);
      iss >> ox >> oy;
    }
  }

  if (image_rel.empty()) {
    throw std::runtime_error("ROS map YAML missing 'image' field: " + yaml_path);
  }

  std::filesystem::path img_path(image_rel);
  if (img_path.is_relative()) {
    img_path = std::filesystem::path(yaml_path).parent_path() / img_path;
  }

  std::ifstream pifs(img_path, std::ios::binary);
  if (!pifs) {
    throw std::runtime_error("Failed to open PGM map image: " + img_path.string());
  }

  const std::string magic = nextPgmToken(pifs);
  if (magic != "P5" && magic != "P2") {
    throw std::runtime_error("Unsupported PGM magic '" + magic + "' in " + img_path.string());
  }
  const int w = std::stoi(nextPgmToken(pifs));
  const int h = std::stoi(nextPgmToken(pifs));
  const int maxval = std::stoi(nextPgmToken(pifs));
  if (w <= 0 || h <= 0 || maxval <= 0 || maxval > 65535) {
    throw std::runtime_error("Invalid PGM header in " + img_path.string());
  }

  GridMap grid(w, h, resolution, Eigen::Vector2d(ox, oy));

  if (magic == "P5") {
    // Consume single whitespace separator after maxval
    pifs.get();
    const size_t n_pix = static_cast<size_t>(w) * static_cast<size_t>(h);
    std::vector<uint8_t> buf(maxval > 255 ? n_pix * 2 : n_pix);
    pifs.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    if (!pifs) {
      throw std::runtime_error("Truncated P5 PGM payload in " + img_path.string());
    }
    for (int py = 0; py < h; ++py) {
      const int row = h - 1 - py;  // PGM row 0 is top (max Y); GridMap row 0 is bottom (min Y)
      for (int px = 0; px < w; ++px) {
        const size_t src_i = static_cast<size_t>(py) * static_cast<size_t>(w) + static_cast<size_t>(px);
        const int pix = (maxval > 255)
                            ? ((static_cast<int>(buf[2 * src_i]) << 8) | static_cast<int>(buf[2 * src_i + 1]))
                            : static_cast<int>(buf[src_i]);
        const double norm = static_cast<double>(pix) / static_cast<double>(maxval);
        const double occ = negate ? norm : (1.0 - norm);
        const size_t dst_i = static_cast<size_t>(grid.idx(row, px));
        if (occ > occ_thresh) {
          grid.raw_blocked_[dst_i] = 1;
          grid.lawn_mask_[dst_i] = 0;
        } else if (occ < free_thresh) {
          grid.raw_blocked_[dst_i] = 0;
          grid.lawn_mask_[dst_i] = 1;
        } else {
          // Unknown cell
          grid.raw_blocked_[dst_i] = unknown_as_obstacle ? 1 : 0;
          grid.lawn_mask_[dst_i] = 0;
        }
      }
    }
  } else {
    for (int py = 0; py < h; ++py) {
      const int row = h - 1 - py;
      for (int px = 0; px < w; ++px) {
        const int pix = std::stoi(nextPgmToken(pifs));
        const double norm = static_cast<double>(pix) / static_cast<double>(maxval);
        const double occ = negate ? norm : (1.0 - norm);
        const size_t dst_i = static_cast<size_t>(grid.idx(row, px));
        if (occ > occ_thresh) {
          grid.raw_blocked_[dst_i] = 1;
          grid.lawn_mask_[dst_i] = 0;
        } else if (occ < free_thresh) {
          grid.raw_blocked_[dst_i] = 0;
          grid.lawn_mask_[dst_i] = 1;
        } else {
          grid.raw_blocked_[dst_i] = unknown_as_obstacle ? 1 : 0;
          grid.lawn_mask_[dst_i] = 0;
        }
      }
    }
  }

  grid.rebuildDistanceAndInflation(inflation_radius);
  return grid;
}

}  // namespace mower_core
