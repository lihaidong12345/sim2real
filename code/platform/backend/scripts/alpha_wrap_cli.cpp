// CGAL Alpha Wrap CLI(票98 刀A:visual.obj 水密收缩包裹前置)。
// 用法: alpha_wrap_cli <in.off> <out.obj> <alpha> <offset>
//   alpha = 特征分辨率(小于该尺度的凹腔/细节被抹平,对齐 0.25m 规划格起步 0.25)
//   offset = 包络离输入表面的距离(机体半径+重建噪声裕度,起步 0.15-0.3)
// 输入=OFF(trimesh export 产物;自解析,CGAL IO 读取器对大 OBJ 挑食故绕开)。
// 构建见同目录 build_alpha_wrap.sh(WSL,headers-only libcgal-dev)。
#include <array>
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/alpha_wrap_3.h>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point = K::Point_3;
using Mesh = CGAL::Surface_mesh<Point>;

static bool read_off_soup(const std::string& path,
                          std::vector<Point>& points,
                          std::vector<std::array<std::size_t, 3>>& tris)
{
  std::ifstream in(path);
  if (!in) return false;
  std::string line;
  std::string token;
  do {
    if (!std::getline(in, line)) return false;
    std::istringstream ls(line);
    if (ls >> token) break;
  } while (true);
  if (token != "OFF" && token != "COFF") return false;

  std::size_t nv = 0, nf = 0, ne = 0;
  for (;;) {
    std::string rest;
    std::getline(in, rest);
    std::istringstream ls(rest);
    if (ls >> nv >> nf >> ne) break;
    if (in.eof()) return false;
  }
  points.reserve(nv);
  for (std::size_t i = 0; i < nv; ++i) {
    double x, y, z;
    in >> x >> y >> z;
    points.emplace_back(x, y, z);
  }
  for (std::size_t i = 0; i < nf; ++i) {
    int cnt;
    if (!(in >> cnt) || cnt < 3) return false;
    std::vector<std::size_t> idx(cnt);
    for (int k = 0; k < cnt; ++k) in >> idx[k];
    for (int k = 1; k + 1 < cnt; ++k) {  // 扇形三角化
      if (idx[0] == idx[k] || idx[0] == idx[k + 1] || idx[k] == idx[k + 1])
        continue;  // 退化面丢弃
      tris.push_back({idx[0], idx[k], idx[k + 1]});
    }
  }
  return static_cast<bool>(in) || in.eof();
}

static bool write_obj(const std::string& path, const Mesh& mesh)
{
  std::ofstream out(path);
  if (!out) return false;
  out << "# alpha wrap (票98 刀A)\n";
  std::vector<std::size_t> vids(mesh.number_of_vertices());
  std::size_t n = 0;
  for (const auto& v : mesh.vertices()) {
    const Point& p = mesh.point(v);
    out << "v " << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
    vids[v] = ++n;
  }
  for (const auto& f : mesh.faces()) {
    out << 'f';
    for (const auto& v : CGAL::vertices_around_face(mesh.halfedge(f), mesh))
      out << ' ' << vids[v];
    out << '\n';
  }
  return static_cast<bool>(out);
}

int main(int argc, char** argv)
{
  if (argc != 5) {
    std::cerr << "usage: " << argv[0] << " <in.off> <out.obj> <alpha> <offset>\n";
    return 1;
  }
  const std::string in_path = argv[1];
  const std::string out_path = argv[2];
  const double alpha = std::stod(argv[3]);
  const double offset = std::stod(argv[4]);
  if (alpha <= 0 || offset <= 0) {
    std::cerr << "alpha/offset must be > 0\n";
    return 1;
  }

  auto t0 = std::chrono::steady_clock::now();
  std::vector<Point> points;
  std::vector<std::array<std::size_t, 3>> tris;
  if (!read_off_soup(in_path, points, tris)) {
    std::cerr << "failed to read " << in_path << "\n";
    return 1;
  }
  auto t1 = std::chrono::steady_clock::now();
  std::cout << "input: " << points.size() << " verts / " << tris.size()
            << " tris, load " << std::chrono::duration<double>(t1 - t0).count() << "s\n";

  Mesh wrap;
  CGAL::alpha_wrap_3(points, tris, alpha, offset, wrap);
  auto t2 = std::chrono::steady_clock::now();
  std::cout << "wrap: " << wrap.number_of_vertices() << " verts / "
            << wrap.number_of_faces() << " faces, alpha=" << alpha
            << " offset=" << offset << ", compute "
            << std::chrono::duration<double>(t2 - t1).count() << "s\n";

  if (!write_obj(out_path, wrap)) {
    std::cerr << "failed to write " << out_path << "\n";
    return 1;
  }
  std::cout << "written " << out_path << " in "
            << std::chrono::duration<double>(std::chrono::steady_clock::now() - t2).count()
            << "s\n";
  return 0;
}
