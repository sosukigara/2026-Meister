// Ultra-fast incremental ROS 2 Ninja build orchestrator and domain-isolated /proc cleaner for Meister 2026.
//
// Fast path when packages are already configured with Ninja + --symlink-install:
//   1. Loads cached package build-dependency graph (validated by package.xml & dir mtimes).
//   2. Scans target package source trees in parallel (<1-2 ms).
//   3. Non-compiled edits (.yaml/.py/.js/.html/.urdf/.sdf) are already symlinked into install/ -> 0 ms skip.
//   4. Compiled edits run `ninja -C ros/build/<pkg>` directly (skipping redundant cmake_install.cmake)
//      with ccache depend-mode + mold, propagating dirty downstream ONLY on header/IDL interface changes.
//   5. Exits with code 42 to hand off to colcon whenever CMake reconfiguration is needed
//      (CMakeLists.txt/package.xml updated, files added/removed, BUILD_TYPE/BUILD_TESTING changed, etc.).
//
// Also provides `--clean-stale <domain_id> [--quiet] [custom_pat]`:
//   Single-pass /proc cleaner (~1-2 ms) strictly isolated to ROS_DOMAIN_ID=<domain_id>.

#include <dirent.h>
#include <regex.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

constexpr int kFallbackExitCode = 42;
constexpr int kEnvRefreshExitCode = 43;
constexpr const char *kGraphCacheMagic = "MEISTER_PKG_GRAPH_V2";
constexpr const char *kStampMagic = "MEISTER_STAMP_V2";
constexpr std::size_t kMaxCachedDirs = 65536;
constexpr std::size_t kMaxCachedPkgs = 4096;

struct DirId {
  dev_t dev;
  ino_t ino;
  bool operator==(const DirId &other) const { return dev == other.dev && ino == other.ino; }
};

struct DirIdHash {
  std::size_t operator()(const DirId &id) const {
    return std::hash<uint64_t>{}(static_cast<uint64_t>(id.dev)) ^
           (std::hash<uint64_t>{}(static_cast<uint64_t>(id.ino)) << 1);
  }
};

bool DebugEnabled() {
  static const bool enabled = []() {
    const char *e = std::getenv("MEISTER_BUILD_DEBUG");
    return e != nullptr && std::strcmp(e, "1") == 0;
  }();
  return enabled;
}

void DebugLog(const std::string &msg) {
  if (DebugEnabled()) std::cerr << "[meister_fast_build] " << msg << "\n";
}

int64_t StatMtimeNs(const struct stat &st) {
  return static_cast<int64_t>(st.st_mtim.tv_sec) * 1000000000LL +
         static_cast<int64_t>(st.st_mtim.tv_nsec);
}

bool GetStatMtimeNs(const std::string &path, int64_t &out_ns, mode_t *out_mode = nullptr) {
  struct stat st {};
  if (::stat(path.c_str(), &st) != 0) return false;
  out_ns = StatMtimeNs(st);
  if (out_mode) *out_mode = st.st_mode;
  return true;
}

bool DirExists(const std::string &path) {
  struct stat st {};
  return ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

bool FileExists(const std::string &path) {
  struct stat st {};
  return ::stat(path.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}

uint64_t Fnv1aUpdate(uint64_t h, std::string_view s) {
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ULL;
  }
  return h;
}

bool EndsWith(std::string_view s, std::string_view suffix) {
  return s.size() >= suffix.size() &&
         s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

bool IsInterfaceFile(std::string_view name) {
  return EndsWith(name, ".h") || EndsWith(name, ".hh") || EndsWith(name, ".hpp") ||
         EndsWith(name, ".hxx") || EndsWith(name, ".inl") || EndsWith(name, ".msg") ||
         EndsWith(name, ".srv") || EndsWith(name, ".action") || EndsWith(name, ".idl");
}

bool IsCompiledFile(std::string_view name) {
  return EndsWith(name, ".c") || EndsWith(name, ".cc") || EndsWith(name, ".cpp") ||
         EndsWith(name, ".cxx") || EndsWith(name, ".cu") || EndsWith(name, ".tpp") ||
         EndsWith(name, ".ipp") || EndsWith(name, ".inc") || EndsWith(name, ".s") ||
         EndsWith(name, ".S") || IsInterfaceFile(name);
}

bool IsCmakeInputFile(std::string_view name) {
  return name == "CMakeLists.txt" || EndsWith(name, ".cmake");
}

bool IsPackageXmlFile(std::string_view name) {
  return name == "package.xml";
}

bool IsStaleWatchFile(std::string_view name) {
  return name == "CMakeLists.txt" || EndsWith(name, ".cpp") || EndsWith(name, ".hpp") ||
         EndsWith(name, ".h") || EndsWith(name, ".c") || EndsWith(name, ".py") ||
         EndsWith(name, ".yaml") || EndsWith(name, ".yml") || EndsWith(name, ".xacro") ||
         EndsWith(name, ".urdf") || EndsWith(name, ".sdf");
}

bool ShouldSkipDir(std::string_view name) {
  return name == "." || name == ".." || name == ".git" || name == "build" ||
         name == "install" || name == "log" || name == "__pycache__" || name == ".cache" ||
         name == ".pio";
}

bool ShouldSkipTempFile(std::string_view name) {
  return name.empty() || name[0] == '.' || EndsWith(name, "~") || EndsWith(name, ".swp") ||
         EndsWith(name, ".tmp") || EndsWith(name, ".pyc");
}

void TouchLastBuildStamp(const std::string &ws_dir) {
  const std::string path = ws_dir + "/install/.meister_last_build";
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT, 0644);
  if (fd >= 0) {
    ::futimens(fd, nullptr);
    ::close(fd);
  }
}

int RunCheckStale(const std::string &src_root, const std::string &ws_dir) {
  int64_t setup_mt = 0;
  int64_t last_mt = 0;
  const bool has_setup = GetStatMtimeNs(ws_dir + "/install/setup.bash", setup_mt);
  const bool has_last = GetStatMtimeNs(ws_dir + "/install/.meister_last_build", last_mt);
  if (!has_setup && !has_last) return 0;
  const int64_t ref_mt = std::max(setup_mt, last_mt);

  struct Frame {
    std::string rel;
    int depth;
  };
  std::vector<Frame> stack;
  std::unordered_set<DirId, DirIdHash> visited_dirs;
  struct stat root_st {};
  if (::stat(src_root.c_str(), &root_st) != 0 || !S_ISDIR(root_st.st_mode)) return 0;
  visited_dirs.insert({root_st.st_dev, root_st.st_ino});
  stack.push_back({"", 0});

  while (!stack.empty()) {
    Frame cur = std::move(stack.back());
    stack.pop_back();
    const std::string cur_full = cur.rel.empty() ? src_root : (src_root + "/" + cur.rel);
    DIR *dp = ::opendir(cur_full.c_str());
    if (!dp) continue;
    while (struct dirent *ent = ::readdir(dp)) {
      std::string_view name(ent->d_name);
      if (ShouldSkipDir(name)) continue;
      const std::string child_rel =
          cur.rel.empty() ? std::string(name) : (cur.rel + "/" + std::string(name));
      const std::string child_full = src_root + "/" + child_rel;
      struct stat st {};
      if (::stat(child_full.c_str(), &st) != 0) continue;
      if (S_ISDIR(st.st_mode)) {
        if (cur.depth < 6 && visited_dirs.insert({st.st_dev, st.st_ino}).second) {
          stack.push_back({child_rel, cur.depth + 1});
        }
      } else if (S_ISREG(st.st_mode)) {
        if (!ShouldSkipTempFile(name) && IsStaleWatchFile(name) && StatMtimeNs(st) > ref_mt) {
          std::cout << child_rel << "\n";
          ::closedir(dp);
          return 0;
        }
      }
    }
    ::closedir(dp);
  }
  return 0;
}

struct PkgInfo {
  std::string name;
  std::string src_dir;
  int64_t pkg_xml_mtime_ns = 0;
  std::vector<std::string> raw_deps;
  std::vector<int> ws_deps;
  int level = 0;
};

struct DirStamp {
  std::string path;
  int64_t mtime_ns = 0;
};

// Extract only build-time dependencies (not exec_depend/test_depend) to avoid false downstream rebuilds.
bool ParsePackageXml(const std::string &xml_path, PkgInfo &out) {
  std::ifstream in(xml_path);
  if (!in) return false;
  std::ostringstream ss;
  ss << in.rdbuf();
  std::string content = ss.str();

  for (std::size_t pos = 0; (pos = content.find("<!--", pos)) != std::string::npos;) {
    const std::size_t end = content.find("-->", pos + 4);
    if (end == std::string::npos) {
      content.erase(pos);
      break;
    }
    content.erase(pos, end + 3 - pos);
  }

  auto extract_tags = [&](const std::string &tag, std::vector<std::string> &dst) {
    const std::string open_prefix = "<" + tag;
    const std::string close_tag = "</" + tag + ">";
    std::size_t pos = 0;
    while ((pos = content.find(open_prefix, pos)) != std::string::npos) {
      const std::size_t after = pos + open_prefix.size();
      if (after >= content.size()) break;
      const char ch = content[after];
      if (ch != '>' && !std::isspace(static_cast<unsigned char>(ch))) {
        pos = after;
        continue;
      }
      const std::size_t gt = content.find('>', after);
      if (gt == std::string::npos) break;
      if (gt > after && content[gt - 1] == '/') {
        pos = gt + 1;
        continue;
      }
      const std::size_t close = content.find(close_tag, gt + 1);
      if (close == std::string::npos) break;
      std::string val = content.substr(gt + 1, close - (gt + 1));
      std::size_t l = 0;
      while (l < val.size() && std::isspace(static_cast<unsigned char>(val[l]))) ++l;
      std::size_t r = val.size();
      while (r > l && std::isspace(static_cast<unsigned char>(val[r - 1]))) --r;
      if (r > l) dst.emplace_back(val.substr(l, r - l));
      pos = close + close_tag.size();
    }
  };

  std::vector<std::string> names;
  extract_tags("name", names);
  if (names.empty()) return false;
  out.name = names[0];

  const char *dep_tags[] = {
      "depend", "build_depend", "build_export_depend", "buildtool_depend",
      "buildtool_export_depend"};
  for (const char *tag : dep_tags) {
    extract_tags(tag, out.raw_deps);
  }
  std::sort(out.raw_deps.begin(), out.raw_deps.end());
  out.raw_deps.erase(std::unique(out.raw_deps.begin(), out.raw_deps.end()), out.raw_deps.end());
  return true;
}

void DiscoverPackagesRec(const std::string &dir, std::vector<PkgInfo> &pkgs,
                         std::vector<DirStamp> &scanned_dirs,
                         std::unordered_set<DirId, DirIdHash> &visited_dirs) {
  struct stat dir_st {};
  if (::stat(dir.c_str(), &dir_st) != 0 || !S_ISDIR(dir_st.st_mode)) return;
  if (!visited_dirs.insert({dir_st.st_dev, dir_st.st_ino}).second) return;
  const int64_t dir_mtime = StatMtimeNs(dir_st);

  if (FileExists(dir + "/COLCON_IGNORE") || FileExists(dir + "/AMENT_IGNORE")) return;

  const std::string pkg_xml = dir + "/package.xml";
  int64_t xml_mtime = 0;
  if (GetStatMtimeNs(pkg_xml, xml_mtime)) {
    PkgInfo info;
    info.src_dir = dir;
    info.pkg_xml_mtime_ns = xml_mtime;
    if (ParsePackageXml(pkg_xml, info)) {
      pkgs.push_back(std::move(info));
    }
    return;
  }

  scanned_dirs.push_back({dir, dir_mtime});

  DIR *dp = ::opendir(dir.c_str());
  if (!dp) return;
  std::vector<std::string> subdirs;
  while (struct dirent *ent = ::readdir(dp)) {
    std::string_view name(ent->d_name);
    if (ShouldSkipDir(name)) continue;
    std::string full = dir + "/" + std::string(name);
    struct stat st {};
    if (::stat(full.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) {
      subdirs.push_back(std::move(full));
    }
  }
  ::closedir(dp);
  std::sort(subdirs.begin(), subdirs.end());
  for (const auto &sub : subdirs) {
    DiscoverPackagesRec(sub, pkgs, scanned_dirs, visited_dirs);
  }
}

bool ComputeTopoLevels(std::vector<PkgInfo> &pkgs) {
  std::unordered_map<std::string, int> name_to_idx;
  name_to_idx.reserve(pkgs.size() * 2);
  for (int i = 0; i < static_cast<int>(pkgs.size()); ++i) {
    name_to_idx[pkgs[i].name] = i;
  }

  std::vector<std::vector<int>> dependents(pkgs.size());
  std::vector<int> indeg(pkgs.size(), 0);
  for (int i = 0; i < static_cast<int>(pkgs.size()); ++i) {
    pkgs[i].ws_deps.clear();
    for (const auto &d : pkgs[i].raw_deps) {
      auto it = name_to_idx.find(d);
      if (it != name_to_idx.end() && it->second != i) {
        pkgs[i].ws_deps.push_back(it->second);
        dependents[it->second].push_back(i);
        indeg[i]++;
      }
    }
  }

  std::queue<int> q;
  for (int i = 0; i < static_cast<int>(pkgs.size()); ++i) {
    if (indeg[i] == 0) {
      pkgs[i].level = 0;
      q.push(i);
    }
  }

  int visited = 0;
  while (!q.empty()) {
    const int u = q.front();
    q.pop();
    ++visited;
    for (int v : dependents[u]) {
      pkgs[v].level = std::max(pkgs[v].level, pkgs[u].level + 1);
      if (--indeg[v] == 0) q.push(v);
    }
  }
  return visited == static_cast<int>(pkgs.size());
}

bool LoadGraphCache(const std::string &cache_path, const std::string &src_root,
                    std::vector<PkgInfo> &pkgs) {
  std::ifstream in(cache_path);
  if (!in) return false;
  std::string line;
  if (!std::getline(in, line) || line != kGraphCacheMagic) return false;
  if (!std::getline(in, line) || line != src_root) return false;

  std::size_t n_dirs = 0;
  if (!(in >> n_dirs) || n_dirs > kMaxCachedDirs) return false;
  std::getline(in, line);
  for (std::size_t i = 0; i < n_dirs; ++i) {
    int64_t cached_mtime = 0;
    if (!(in >> cached_mtime)) return false;
    if (in.get() != '\t') return false;
    std::string dpath;
    if (!std::getline(in, dpath)) return false;
    int64_t cur_mtime = 0;
    if (!GetStatMtimeNs(dpath, cur_mtime) || cur_mtime != cached_mtime) return false;
  }

  std::size_t n_pkgs = 0;
  if (!(in >> n_pkgs) || n_pkgs == 0 || n_pkgs > kMaxCachedPkgs) return false;
  std::getline(in, line);
  pkgs.clear();
  pkgs.reserve(n_pkgs);
  for (std::size_t i = 0; i < n_pkgs; ++i) {
    PkgInfo p;
    std::size_t n_deps = 0;
    if (!(in >> p.level >> p.pkg_xml_mtime_ns >> n_deps)) return false;
    if (p.level < 0 || static_cast<std::size_t>(p.level) >= n_pkgs || n_deps > n_pkgs) return false;
    if (in.get() != '\t') return false;
    if (!std::getline(in, p.name, '\t')) return false;
    if (!std::getline(in, p.src_dir)) return false;
    p.ws_deps.resize(n_deps);
    if (n_deps > 0) {
      for (std::size_t j = 0; j < n_deps; ++j) {
        if (!(in >> p.ws_deps[j])) return false;
        if (p.ws_deps[j] < 0 || static_cast<std::size_t>(p.ws_deps[j]) >= n_pkgs) return false;
      }
      std::getline(in, line);
    }
    int64_t cur_xml_mtime = 0;
    if (!GetStatMtimeNs(p.src_dir + "/package.xml", cur_xml_mtime) ||
        cur_xml_mtime != p.pkg_xml_mtime_ns) {
      return false;
    }
    pkgs.push_back(std::move(p));
  }
  return !pkgs.empty();
}

void SaveGraphCache(const std::string &cache_path, const std::string &src_root,
                    const std::vector<DirStamp> &dirs, const std::vector<PkgInfo> &pkgs) {
  const std::string tmp = cache_path + "." + std::to_string(::getpid()) + ".tmp";
  std::ofstream out(tmp);
  if (!out) return;
  out << kGraphCacheMagic << '\n' << src_root << '\n';
  out << dirs.size() << '\n';
  for (const auto &d : dirs) {
    out << d.mtime_ns << '\t' << d.path << '\n';
  }
  out << pkgs.size() << '\n';
  for (const auto &p : pkgs) {
    out << p.level << ' ' << p.pkg_xml_mtime_ns << ' ' << p.ws_deps.size() << '\t'
        << p.name << '\t' << p.src_dir << '\n';
    if (!p.ws_deps.empty()) {
      for (std::size_t j = 0; j < p.ws_deps.size(); ++j) {
        if (j > 0) out << ' ';
        out << p.ws_deps[j];
      }
      out << '\n';
    }
  }
  out.close();
  if (!out || ::rename(tmp.c_str(), cache_path.c_str()) != 0) {
    ::unlink(tmp.c_str());
  }
}

struct TreeScan {
  int64_t compile_mtime_ns = 0;
  int64_t interface_mtime_ns = 0;
  int64_t cmake_mtime_ns = 0;
  int64_t pkg_xml_mtime_ns = 0;
  uint64_t file_list_hash = 14695981039346656037ULL;
  std::vector<std::string> all_files;
};

void ScanTreeRec(const std::string &base, const std::string &rel, TreeScan &out,
                 std::unordered_set<DirId, DirIdHash> &visited_dirs) {
  const std::string cur = rel.empty() ? base : (base + "/" + rel);
  struct stat cur_st {};
  if (::stat(cur.c_str(), &cur_st) != 0 || !S_ISDIR(cur_st.st_mode)) return;
  if (!visited_dirs.insert({cur_st.st_dev, cur_st.st_ino}).second) return;
  DIR *dp = ::opendir(cur.c_str());
  if (!dp) return;
  while (struct dirent *ent = ::readdir(dp)) {
    std::string_view name(ent->d_name);
    if (ShouldSkipDir(name)) continue;
    const std::string child_rel = rel.empty() ? std::string(name) : (rel + "/" + std::string(name));
    const std::string child_full = base + "/" + child_rel;
    struct stat st {};
    if (::stat(child_full.c_str(), &st) != 0) continue;
    if (S_ISDIR(st.st_mode)) {
      ScanTreeRec(base, child_rel, out, visited_dirs);
    } else if (S_ISREG(st.st_mode)) {
      if (ShouldSkipTempFile(name)) continue;
      out.all_files.push_back(child_rel);
      const int64_t mt = StatMtimeNs(st);
      if (IsPackageXmlFile(name) && mt > out.pkg_xml_mtime_ns) {
        out.pkg_xml_mtime_ns = mt;
      } else if (IsCmakeInputFile(name) && mt > out.cmake_mtime_ns) {
        out.cmake_mtime_ns = mt;
      }
      if (IsCompiledFile(name)) {
        if (mt > out.compile_mtime_ns) out.compile_mtime_ns = mt;
        if (IsInterfaceFile(name) && mt > out.interface_mtime_ns) {
          out.interface_mtime_ns = mt;
        }
      }
    }
  }
  ::closedir(dp);
}

TreeScan ScanPackageTree(const std::string &dir) {
  TreeScan res;
  std::unordered_set<DirId, DirIdHash> visited_dirs;
  ScanTreeRec(dir, "", res, visited_dirs);
  std::sort(res.all_files.begin(), res.all_files.end());
  uint64_t h = 14695981039346656037ULL;
  for (const auto &f : res.all_files) {
    h = Fnv1aUpdate(h, f);
    h = Fnv1aUpdate(h, "\n");
  }
  res.file_list_hash = h;
  return res;
}

int64_t ScanMaxMtimeOnly(const std::string &dir) {
  int64_t max_mt = 0;
  std::vector<std::string> stack;
  std::unordered_set<DirId, DirIdHash> visited_dirs;
  struct stat root_st {};
  if (::stat(dir.c_str(), &root_st) == 0 && S_ISDIR(root_st.st_mode)) {
    visited_dirs.insert({root_st.st_dev, root_st.st_ino});
    stack.push_back(dir);
  }
  while (!stack.empty()) {
    std::string cur = std::move(stack.back());
    stack.pop_back();
    DIR *dp = ::opendir(cur.c_str());
    if (!dp) continue;
    while (struct dirent *ent = ::readdir(dp)) {
      std::string_view name(ent->d_name);
      if (ShouldSkipDir(name)) continue;
      std::string full = cur + "/" + std::string(name);
      struct stat st {};
      if (::stat(full.c_str(), &st) != 0) continue;
      if (S_ISDIR(st.st_mode)) {
        if (visited_dirs.insert({st.st_dev, st.st_ino}).second) {
          stack.push_back(std::move(full));
        }
      } else if (S_ISREG(st.st_mode)) {
        const int64_t mt = StatMtimeNs(st);
        if (mt > max_mt) max_mt = mt;
      }
    }
    ::closedir(dp);
  }
  return max_mt;
}

struct BuildStamp {
  bool valid = false;
  int64_t compile_mtime_ns = 0;
  int64_t interface_mtime_ns = 0;
  int64_t fw_mtime_ns = 0;
  int64_t ninja_mtime_ns = 0;
  int64_t dep_iface_max_ns = 0;
  uint64_t file_list_hash = 0;
  int64_t cmake_cache_mtime_ns = 0;
  std::string build_type;
  std::string build_testing;
};

BuildStamp ReadBuildStamp(const std::string &path) {
  BuildStamp s;
  std::ifstream in(path);
  if (!in) return s;
  std::string magic;
  if (!(in >> magic) || magic != kStampMagic) return s;
  if (!(in >> s.compile_mtime_ns >> s.interface_mtime_ns >> s.fw_mtime_ns >>
        s.ninja_mtime_ns >> s.dep_iface_max_ns >> s.file_list_hash >>
        s.cmake_cache_mtime_ns >> s.build_type >> s.build_testing)) {
    return s;
  }
  s.valid = true;
  return s;
}

void WriteBuildStamp(const std::string &path, const BuildStamp &s) {
  const std::string tmp = path + "." + std::to_string(::getpid()) + ".tmp";
  std::ofstream out(tmp);
  if (!out) return;
  out << kStampMagic << ' ' << s.compile_mtime_ns << ' ' << s.interface_mtime_ns << ' '
      << s.fw_mtime_ns << ' ' << s.ninja_mtime_ns << ' ' << s.dep_iface_max_ns << ' '
      << s.file_list_hash << ' ' << s.cmake_cache_mtime_ns << ' '
      << s.build_type << ' ' << s.build_testing << '\n';
  out.close();
  if (!out || ::rename(tmp.c_str(), path.c_str()) != 0) {
    ::unlink(tmp.c_str());
  }
}

bool ValidateCmakeCache(const std::string &cache_path, const std::string &src_root,
                        const std::string &want_build_type, const std::string &want_testing) {
  std::ifstream in(cache_path);
  if (!in) return false;
  std::string line, home_dir, gen, btype, btest;
  while (std::getline(in, line)) {
    if (line.rfind("CMAKE_HOME_DIRECTORY:INTERNAL=", 0) == 0) {
      home_dir = line.substr(30);
    } else if (line.rfind("CMAKE_GENERATOR:INTERNAL=", 0) == 0) {
      gen = line.substr(25);
    } else if (line.rfind("CMAKE_BUILD_TYPE:STRING=", 0) == 0) {
      btype = line.substr(24);
    } else if (line.rfind("BUILD_TESTING:BOOL=", 0) == 0) {
      btest = line.substr(19);
    }
    if (!home_dir.empty() && !gen.empty() && !btype.empty() && !btest.empty()) break;
  }
  if (gen != "Ninja") return false;
  if (!want_build_type.empty() && btype != want_build_type) return false;
  if (!want_testing.empty() && !btest.empty() && btest != want_testing) return false;
  const std::string p1 = src_root + "/";
  return home_dir.rfind(p1, 0) == 0;
}

bool UnquoteBashWord(std::string_view raw, std::string &out) {
  out.clear();
  out.reserve(raw.size());
  for (std::size_t i = 0; i < raw.size();) {
    if (raw[i] == '$' && i + 1 < raw.size() && raw[i + 1] == '\'') {
      i += 2;
      bool closed = false;
      while (i < raw.size()) {
        if (raw[i] == '\'') {
          ++i;
          closed = true;
          break;
        }
        if (raw[i] == '\\' && i + 1 < raw.size()) {
          const char c = raw[++i];
          switch (c) {
            case 'n': out.push_back('\n'); break;
            case 't': out.push_back('\t'); break;
            case 'r': out.push_back('\r'); break;
            case '\\': out.push_back('\\'); break;
            case '\'': out.push_back('\''); break;
            default: out.push_back(c); break;
          }
          ++i;
        } else {
          out.push_back(raw[i++]);
        }
      }
      if (!closed) return false;
    } else if (raw[i] == '\'') {
      ++i;
      bool closed = false;
      while (i < raw.size()) {
        if (raw[i] == '\'') {
          ++i;
          closed = true;
          break;
        }
        out.push_back(raw[i++]);
      }
      if (!closed) return false;
    } else if (raw[i] == '\\' && i + 1 < raw.size()) {
      out.push_back(raw[i + 1]);
      i += 2;
    } else {
      out.push_back(raw[i++]);
    }
  }
  return true;
}

bool LoadCachedEnv(const std::string &ws_dir, const std::string &ros_setup) {
  if (const char *cur_ament = std::getenv("AMENT_PREFIX_PATH")) {
    if (std::string_view(cur_ament).find(ws_dir + "/install") != std::string_view::npos) {
      return true;
    }
  }
  const std::string cache = ws_dir + "/install/.meister_launch_env_cache.sh";
  int64_t cache_mt = 0;
  if (!GetStatMtimeNs(cache, cache_mt)) return false;

  const std::string deps[] = {
      ros_setup,
      ws_dir + "/install/setup.bash",
      ws_dir + "/install/local_setup.bash",
  };
  for (const auto &d : deps) {
    int64_t mt = 0;
    if (!d.empty() && GetStatMtimeNs(d, mt) && mt > cache_mt) return false;
  }

  std::ifstream in(cache);
  if (!in) return false;
  std::string line, val;
  bool has_ws = false;
  while (std::getline(in, line)) {
    if (line.rfind("export ", 0) != 0) continue;
    const std::size_t eq = line.find('=', 7);
    if (eq == std::string::npos) continue;
    const std::string key = line.substr(7, eq - 7);
    if (!UnquoteBashWord(std::string_view(line).substr(eq + 1), val)) continue;
    if (key == "AMENT_PREFIX_PATH" && val.find(ws_dir + "/install") != std::string::npos) {
      has_ws = true;
    }
    ::setenv(key.c_str(), val.c_str(), 1);
  }
  return has_ws;
}

// Under --symlink-install, binaries/libs in install/ symlink directly to build/<pkg>/,
// so running ninja default target (without cmake_install.cmake) updates install/ instantaneously.
// When CMakeLists.txt changes or files are added/removed, pass run_install=true so ninja
// triggers RERUN_CMAKE + cmake_install.cmake for just that package (~1s vs ~16s colcon).
int RunNinjaBuild(const std::string &ninja_bin, const std::string &build_dir, int jobs,
                  bool run_install = false) {
  pid_t pid = ::fork();
  if (pid < 0) return 1;
  if (pid == 0) {
    std::string j_arg = "-j" + std::to_string(std::max(1, jobs));
    if (run_install) {
      const char *argv[] = {ninja_bin.c_str(), "-C", build_dir.c_str(), j_arg.c_str(),
                            "install", nullptr};
      ::execv(ninja_bin.c_str(), const_cast<char *const *>(argv));
    } else {
      const char *argv[] = {ninja_bin.c_str(), "-C", build_dir.c_str(), j_arg.c_str(), nullptr};
      ::execv(ninja_bin.c_str(), const_cast<char *const *>(argv));
    }
    _exit(127);
  }
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0) {
    if (errno != EINTR) return 1;
  }
  int rc = 1;
  if (WIFEXITED(status)) {
    rc = WEXITSTATUS(status);
  } else if (WIFSIGNALED(status)) {
    rc = 128 + WTERMSIG(status);
  }
  // Avoid colliding with internal sentinel codes handled by ./build.
  if (rc == kFallbackExitCode || rc == kEnvRefreshExitCode) {
    return 1;
  }
  return rc;
}

std::unordered_set<pid_t> CollectAncestorPids() {
  std::unordered_set<pid_t> skip;
  pid_t cur = ::getpid();
  char buf[512];
  for (int depth = 0; depth < 64 && cur > 1; ++depth) {
    skip.insert(cur);
    char path[64];
    std::snprintf(path, sizeof(path), "/proc/%d/stat", static_cast<int>(cur));
    const int fd = ::open(path, O_RDONLY);
    if (fd < 0) break;
    const ssize_t n = ::read(fd, buf, sizeof(buf) - 1);
    ::close(fd);
    if (n <= 0) break;
    buf[n] = '\0';
    const char *rparen = std::strrchr(buf, ')');
    if (!rparen) break;
    char state = 0;
    long ppid_l = 0;
    if (std::sscanf(rparen + 1, " %c %ld", &state, &ppid_l) != 2) break;
    if (ppid_l <= 1 || ppid_l == cur) break;
    cur = static_cast<pid_t>(ppid_l);
  }
  return skip;
}

bool ProcessInDomain(long pid_l, std::string_view domain_kv) {
  char path[64];
  std::snprintf(path, sizeof(path), "/proc/%ld/environ", pid_l);
  const int fd = ::open(path, O_RDONLY);
  if (fd < 0) return false;
  char buf[32768];
  std::string carry;
  bool skip_until_nul = false;
  bool saw_domain_var = false;
  constexpr std::string_view kDomainPrefix = "ROS_DOMAIN_ID=";
  while (true) {
    const ssize_t n = ::read(fd, buf, sizeof(buf));
    if (n <= 0) break;
    std::size_t start = 0;
    for (ssize_t i = 0; i < n; ++i) {
      if (buf[i] == '\0') {
        if (skip_until_nul) {
          skip_until_nul = false;
          carry.clear();
        } else if (carry.empty()) {
          const std::string_view entry(buf + start, static_cast<std::size_t>(i) - start);
          if (entry == domain_kv) {
            ::close(fd);
            return true;
          }
          if (entry.size() >= kDomainPrefix.size() &&
              entry.compare(0, kDomainPrefix.size(), kDomainPrefix) == 0) {
            saw_domain_var = true;
          }
        } else {
          carry.append(buf + start, static_cast<std::size_t>(i) - start);
          if (carry == domain_kv) {
            ::close(fd);
            return true;
          }
          if (carry.size() >= kDomainPrefix.size() &&
              carry.compare(0, kDomainPrefix.size(), kDomainPrefix) == 0) {
            saw_domain_var = true;
          }
          carry.clear();
        }
        start = static_cast<std::size_t>(i) + 1;
      }
    }
    if (!skip_until_nul && start < static_cast<std::size_t>(n)) {
      const std::size_t rem = static_cast<std::size_t>(n) - start;
      if (carry.size() + rem > 65536) {
        carry.clear();
        skip_until_nul = true;
      } else {
        carry.append(buf + start, rem);
      }
    }
  }
  ::close(fd);
  if (!skip_until_nul && !carry.empty()) {
    if (carry == domain_kv) return true;
    if (carry.size() >= kDomainPrefix.size() &&
        carry.compare(0, kDomainPrefix.size(), kDomainPrefix) == 0) {
      saw_domain_var = true;
    }
  }
  return domain_kv == "ROS_DOMAIN_ID=0" && !saw_domain_var;
}

int RunCleanStale(std::string_view target_domain, bool quiet, std::string_view custom_pat) {
  const auto skip_pids = CollectAncestorPids();
  const std::string domain_kv = "ROS_DOMAIN_ID=" + std::string(target_domain);

  static constexpr std::string_view kTargetPats[] = {
      "ros-args", "ros2 launch", "ros2 run", "ros2 bag record", "ros2 daemon", "ros2-daemon",
      "gz sim", "gz launch", "slam_toolbox", "umeonigiri_webnav_server", "robot_state_publisher",
      "ros_gz_bridge", "parameter_bridge", "rviz2", "component_container",
      "meister_component_container", "lifecycle_manager", "bt_navigator", "controller_server",
      "planner_server", "smoother_server", "behavior_server", "waypoint_follower",
      "velocity_smoother", "map_server", "amcl", "param_dashboard", "smartphone_receiver",
      "unified_udp_bridge", "gamepad_command_to_joy", "mode_and_goal_manager", "monitor_node",
      "detection_node", "pc_camera", "d500_node", "arm_gazebo_bridge", "auto_grasp_node",
      "sim_target_detector", "nav_mode_manager", "chassis_4ws_gazebo_bridge",
      "active_suspension_controller", "umeonigiri_foc_bridge", "umeonigiri_imu_bridge",
      "umeonigiri_serial_bridge", "yolo_grasp_node",
  };
  static constexpr std::string_view kRosAlivePats[] = {
      "ros2", "component_container", "meister_component_container", "/opt/ros/", "--ros-args",
  };

  auto matches_any = [](std::string_view cmd, const std::string_view *pats, std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
      if (cmd.find(pats[i]) != std::string_view::npos) return true;
    }
    return false;
  };

  regex_t custom_re{};
  bool custom_re_ok = false;
  if (!custom_pat.empty()) {
    const std::string pat_str(custom_pat);
    const int reg_rc = ::regcomp(&custom_re, pat_str.c_str(), REG_EXTENDED | REG_NOSUB);
    if (reg_rc != 0) {
      char errbuf[256];
      ::regerror(reg_rc, &custom_re, errbuf, sizeof(errbuf));
      std::cerr << "meister_fast_build: invalid --pattern regex '" << pat_str << "': " << errbuf << "\n";
      return 2;
    }
    custom_re_ok = true;
  }
  struct RegexGuard {
    regex_t *re;
    bool active;
    ~RegexGuard() {
      if (active) ::regfree(re);
    }
  } custom_re_guard{&custom_re, custom_re_ok};

  auto is_target_cmd = [&](std::string_view cmd) {
    if (!custom_pat.empty()) {
      if (custom_re_ok) {
        const std::string cmd_str(cmd);
        return ::regexec(&custom_re, cmd_str.c_str(), 0, nullptr, 0) == 0;
      }
      return cmd.find(custom_pat) != std::string_view::npos;
    }
    return matches_any(cmd, kTargetPats, std::size(kTargetPats));
  };

  std::vector<pid_t> targets;
  bool other_ros_alive = false;

  auto scan_proc = [&](bool collect_targets) {
    if (collect_targets) targets.clear();
    other_ros_alive = false;
    DIR *dp = ::opendir("/proc");
    if (!dp) return;
    char chunk[4096];
    std::string cmd_buf;
    cmd_buf.reserve(4096);
    while (struct dirent *ent = ::readdir(dp)) {
      const char *dname = ent->d_name;
      if (dname[0] < '0' || dname[0] > '9') continue;
      char *end = nullptr;
      const long pid_l = std::strtol(dname, &end, 10);
      if (!end || *end != '\0') continue;
      const pid_t pid = static_cast<pid_t>(pid_l);
      if (skip_pids.count(pid) > 0) continue;

      char path[64];
      std::snprintf(path, sizeof(path), "/proc/%ld/cmdline", pid_l);
      const int fd = ::open(path, O_RDONLY);
      if (fd < 0) continue;
      cmd_buf.clear();
      constexpr std::size_t kMaxCmdlineBytes = 128 * 1024;
      while (cmd_buf.size() < kMaxCmdlineBytes) {
        const ssize_t n = ::read(fd, chunk, sizeof(chunk));
        if (n <= 0) break;
        const std::size_t take = std::min<std::size_t>(static_cast<std::size_t>(n), kMaxCmdlineBytes - cmd_buf.size());
        cmd_buf.append(chunk, take);
      }
      ::close(fd);
      if (cmd_buf.empty()) continue;
      for (char &ch : cmd_buf) {
        if (ch == '\0') ch = ' ';
      }
      const std::string_view cmd(cmd_buf);

      if (collect_targets && is_target_cmd(cmd)) {
        if (ProcessInDomain(pid_l, domain_kv)) {
          targets.push_back(pid);
          continue;
        }
      }
      if (matches_any(cmd, kRosAlivePats, std::size(kRosAlivePats)) ||
          matches_any(cmd, kTargetPats, std::size(kTargetPats))) {
        other_ros_alive = true;
      }
    }
    ::closedir(dp);
  };

  const char *clean_shm_env = std::getenv("MEISTER_CLEAN_SHM");
  const bool clean_shm = (clean_shm_env != nullptr && std::strcmp(clean_shm_env, "1") == 0);

  // FastDDS leaves both shared-memory segments (fastrtps_*) and their mutex semaphores
  // (sem.fastrtps_*); clean both when no other ROS stack is alive.
  auto is_stale_shm_name = [](const char *name) {
    return std::strncmp(name, "fastrtps_", 9) == 0 ||
           std::strncmp(name, "sem.fastrtps_", 13) == 0;
  };

  scan_proc(true);
  if (targets.empty()) {
    if (!quiet) {
      std::cout << "==> domain " << target_domain << " に残存プロセスはありません\n";
    }
    if (clean_shm && !other_ros_alive) {
      DIR *shm = ::opendir("/dev/shm");
      if (shm) {
        while (struct dirent *ent = ::readdir(shm)) {
          if (is_stale_shm_name(ent->d_name)) {
            std::string full = std::string("/dev/shm/") + ent->d_name;
            ::unlink(full.c_str());
          }
        }
        ::closedir(shm);
      }
    }
    return 0;
  }

  if (!quiet) {
    std::cout << "==> ROS 関連プロセスを SIGINT で graceful 終了...\n";
  }
  for (pid_t p : targets) ::kill(p, SIGINT);

  auto is_live_non_zombie = [](pid_t p) -> bool {
    if (::kill(p, 0) != 0) return false;
    char spath[64];
    std::snprintf(spath, sizeof(spath), "/proc/%d/stat", static_cast<int>(p));
    const int fd = ::open(spath, O_RDONLY);
    if (fd < 0) return false;
    char sbuf[512];
    const ssize_t n = ::read(fd, sbuf, sizeof(sbuf) - 1);
    ::close(fd);
    if (n <= 0) return false;
    sbuf[n] = '\0';
    const char *rparen = std::strrchr(sbuf, ')');
    if (!rparen) return true;
    char state = 0;
    if (std::sscanf(rparen + 1, " %c", &state) != 1) return true;
    return state != 'Z' && state != 'X';
  };

  auto alive_count = [&]() {
    std::size_t cnt = 0;
    for (pid_t p : targets) {
      if (is_live_non_zombie(p)) ++cnt;
    }
    return cnt;
  };

  for (int i = 0; i < 150 && alive_count() > 0; ++i) ::usleep(10000);
  if (alive_count() > 0) {
    if (!quiet) {
      std::cout << "==> 残存プロセスを SIGKILL で強制終了...\n";
    }
    for (pid_t p : targets) {
      if (is_live_non_zombie(p)) ::kill(p, SIGKILL);
    }
    for (int i = 0; i < 50 && alive_count() > 0; ++i) ::usleep(10000);
  }

  const std::size_t left = alive_count();
  if (!quiet) {
    if (left == 0) {
      std::cout << "==> domain " << target_domain << " の ROS 関連プロセスを全て停止しました\n";
    } else {
      std::cout << "==> 警告: domain " << target_domain << " に " << left << " プロセスが残っています\n";
    }
  }

  scan_proc(false);
  if (clean_shm && !other_ros_alive) {
    DIR *shm = ::opendir("/dev/shm");
    if (shm) {
      while (struct dirent *ent = ::readdir(shm)) {
        if (is_stale_shm_name(ent->d_name)) {
          std::string full = std::string("/dev/shm/") + ent->d_name;
          ::unlink(full.c_str());
        }
      }
      ::closedir(shm);
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc >= 4 && std::strcmp(argv[1], "--check-stale") == 0) {
    return RunCheckStale(argv[2], argv[3]);
  }
  if (argc >= 2 && std::strcmp(argv[1], "--clean-stale") == 0) {
    std::string_view domain = "5";
    bool quiet = false;
    bool has_domain = false;
    std::string_view custom;
    for (int idx = 2; idx < argc; ++idx) {
      if (std::strcmp(argv[idx], "--quiet") == 0) {
        quiet = true;
      } else if (!has_domain) {
        domain = argv[idx];
        has_domain = true;
      } else if (custom.empty()) {
        custom = argv[idx];
      }
    }
    return RunCleanStale(domain, quiet, custom);
  }

  bool stamp_only = false;
  int argi = 1;
  if (argi < argc && std::strcmp(argv[argi], "--stamp-only") == 0) {
    stamp_only = true;
    ++argi;
  }
  if (argc - argi < 7) {
    std::cerr << "Usage: meister_fast_build [--stamp-only] <SRC_ROOT> <WS> <NINJA_BIN> <REPO_ROOT> <BUILD_TYPE> <BUILD_TESTING> <ROS_SETUP> [pkg...]\n";
    return 2;
  }
  const std::string src_root = argv[argi++];
  const std::string ws_dir = argv[argi++];
  const std::string ninja_bin = argv[argi++];
  const std::string repo_root = argv[argi++];
  const std::string build_type = argv[argi++];
  const std::string build_testing = argv[argi++];
  const std::string ros_setup = argv[argi++];

  std::vector<std::string> requested;
  for (int i = argi; i < argc; ++i) requested.emplace_back(argv[i]);
  const bool build_all =
      requested.empty() || (requested.size() == 1 && requested[0] == "all");

  // 1. Load or build package build-dependency graph.
  const std::string graph_cache = ws_dir + "/install/.meister_pkg_graph_v2.cache";
  std::vector<PkgInfo> pkgs;
  if (!LoadGraphCache(graph_cache, src_root, pkgs)) {
    std::vector<DirStamp> dirs;
    std::unordered_set<DirId, DirIdHash> visited_dirs;
    DiscoverPackagesRec(src_root, pkgs, dirs, visited_dirs);
    if (pkgs.empty() || !ComputeTopoLevels(pkgs)) return kFallbackExitCode;
    SaveGraphCache(graph_cache, src_root, dirs, pkgs);
  }

  std::unordered_map<std::string, int> name_to_idx;
  name_to_idx.reserve(pkgs.size() * 2);
  for (int i = 0; i < static_cast<int>(pkgs.size()); ++i) {
    name_to_idx[pkgs[i].name] = i;
  }

  std::vector<int> targets;
  if (build_all) {
    targets.resize(pkgs.size());
    for (int i = 0; i < static_cast<int>(pkgs.size()); ++i) targets[i] = i;
  } else {
    std::unordered_set<int> seen_targets;
    for (const auto &r : requested) {
      auto it = name_to_idx.find(r);
      if (it == name_to_idx.end()) return kFallbackExitCode;
      if (seen_targets.insert(it->second).second) {
        targets.push_back(it->second);
      }
    }
  }

  // 2. Shared firmware protocol sources (only compiled by umeonigiri_serial_bridge).
  int64_t fw_mtime_ns = 0;
  for (int idx : targets) {
    if (pkgs[idx].name == "umeonigiri_serial_bridge") {
      fw_mtime_ns = std::max(fw_mtime_ns, ScanMaxMtimeOnly(repo_root + "/firmware/main_board/include"));
      fw_mtime_ns = std::max(fw_mtime_ns, ScanMaxMtimeOnly(repo_root + "/firmware/main_board/src"));
      fw_mtime_ns = std::max(fw_mtime_ns, ScanMaxMtimeOnly(repo_root + "/firmware/m5stack_imu/include"));
      fw_mtime_ns = std::max(fw_mtime_ns, ScanMaxMtimeOnly(repo_root + "/firmware/m5stack_imu/src"));
      break;
    }
  }

  if (stamp_only) {
    int max_lvl = 0;
    for (int idx : targets) max_lvl = std::max(max_lvl, pkgs[idx].level);
    std::vector<std::vector<int>> lvls(max_lvl + 1);
    for (int idx : targets) lvls[pkgs[idx].level].push_back(idx);
    std::vector<int64_t> iface_times(pkgs.size(), 0);
    for (int i = 0; i < static_cast<int>(pkgs.size()); ++i) {
      BuildStamp prev = ReadBuildStamp(ws_dir + "/build/" + pkgs[i].name + "/.meister_build_stamp_v2");
      if (prev.valid) iface_times[i] = prev.interface_mtime_ns;
    }
    for (int lvl = 0; lvl <= max_lvl; ++lvl) {
      for (int idx : lvls[lvl]) {
        const auto &pkg = pkgs[idx];
        const std::string bdir = ws_dir + "/build/" + pkg.name;
        int64_t ninja_mt = 0, cache_mt = 0;
        if (!GetStatMtimeNs(bdir + "/build.ninja", ninja_mt) ||
            !GetStatMtimeNs(bdir + "/CMakeCache.txt", cache_mt) ||
            !DirExists(ws_dir + "/install/" + pkg.name)) {
          continue;
        }
        TreeScan sc = ScanPackageTree(pkg.src_dir);
        BuildStamp ns;
        ns.valid = true;
        ns.compile_mtime_ns = sc.compile_mtime_ns;
        ns.interface_mtime_ns = sc.interface_mtime_ns;
        ns.fw_mtime_ns = (pkg.name == "umeonigiri_serial_bridge") ? fw_mtime_ns : 0;
        ns.ninja_mtime_ns = ninja_mt;
        ns.file_list_hash = sc.file_list_hash;
        ns.cmake_cache_mtime_ns = cache_mt;
        ns.build_type = build_type;
        ns.build_testing = build_testing;
        int64_t dep_max = 0;
        for (int dep : pkg.ws_deps) dep_max = std::max(dep_max, iface_times[dep]);
        ns.dep_iface_max_ns = dep_max;
        WriteBuildStamp(bdir + "/.meister_build_stamp_v2", ns);
        iface_times[idx] = ns.interface_mtime_ns;
      }
    }
    TouchLastBuildStamp(ws_dir);
    return 0;
  }

  // 3. Scan target packages in parallel and classify clean / dirty / fallback.
  struct PkgCheck {
    bool is_target = false;
    bool dirty = false;
    bool iface_dirty = false;
    bool need_install = false;
    bool need_fallback = false;
    int64_t ninja_mtime_ns = 0;
    int64_t cmake_cache_mtime_ns = 0;
    TreeScan scan;
    BuildStamp stamp;
  };
  std::vector<PkgCheck> checks(pkgs.size());
  for (int idx : targets) checks[idx].is_target = true;

  for (int idx : targets) {
    for (int dep : pkgs[idx].ws_deps) {
      if (!checks[dep].is_target && !checks[dep].stamp.valid) {
        checks[dep].stamp = ReadBuildStamp(ws_dir + "/build/" + pkgs[dep].name + "/.meister_build_stamp_v2");
      }
    }
  }

  std::atomic<bool> any_fallback{false};
  auto check_one = [&](int idx) {
    auto &ck = checks[idx];
    const auto &pkg = pkgs[idx];
    const std::string bdir = ws_dir + "/build/" + pkg.name;
    const std::string ninja_file = bdir + "/build.ninja";
    const std::string cache_file = bdir + "/CMakeCache.txt";
    const std::string idir = ws_dir + "/install/" + pkg.name;

    if (!GetStatMtimeNs(ninja_file, ck.ninja_mtime_ns) ||
        !GetStatMtimeNs(cache_file, ck.cmake_cache_mtime_ns) || !DirExists(idir)) {
      DebugLog("fallback: missing ninja/cache/install for " + pkg.name);
      ck.need_fallback = true;
      any_fallback.store(true, std::memory_order_relaxed);
      return;
    }

    ck.stamp = ReadBuildStamp(bdir + "/.meister_build_stamp_v2");
    if (ck.stamp.valid &&
        (ck.stamp.build_type != build_type || ck.stamp.build_testing != build_testing)) {
      DebugLog("fallback: build_type/testing changed for " + pkg.name);
      ck.need_fallback = true;
      any_fallback.store(true, std::memory_order_relaxed);
      return;
    }
    if (!ck.stamp.valid || ck.stamp.cmake_cache_mtime_ns != ck.cmake_cache_mtime_ns) {
      if (!ValidateCmakeCache(cache_file, src_root, build_type, build_testing)) {
        DebugLog("fallback: invalid CMakeCache for " + pkg.name);
        ck.need_fallback = true;
        any_fallback.store(true, std::memory_order_relaxed);
        return;
      }
    }

    ck.scan = ScanPackageTree(pkg.src_dir);

    if (ck.scan.pkg_xml_mtime_ns > ck.ninja_mtime_ns) {
      DebugLog("fallback: package.xml newer than build.ninja for " + pkg.name);
      ck.need_fallback = true;
      any_fallback.store(true, std::memory_order_relaxed);
      return;
    }

    if (ck.scan.cmake_mtime_ns > ck.ninja_mtime_ns) {
      DebugLog("fast-reconfigure: CMakeLists.txt/.cmake newer than build.ninja for " + pkg.name);
      ck.dirty = true;
      ck.need_install = true;
    }

    if (ck.stamp.valid && ck.stamp.file_list_hash != ck.scan.file_list_hash) {
      DebugLog("fast-install: file list changed for " + pkg.name);
      ck.dirty = true;
      ck.need_install = true;
    }

    const int64_t pkg_fw_mt = (pkg.name == "umeonigiri_serial_bridge") ? fw_mtime_ns : 0;
    if (!ck.stamp.valid || ck.scan.compile_mtime_ns != ck.stamp.compile_mtime_ns ||
        pkg_fw_mt != ck.stamp.fw_mtime_ns || ck.ninja_mtime_ns != ck.stamp.ninja_mtime_ns) {
      ck.dirty = true;
    }
    if (!ck.stamp.valid || ck.scan.interface_mtime_ns != ck.stamp.interface_mtime_ns) {
      ck.iface_dirty = true;
    }
  };

  if (targets.size() >= 4) {
    const unsigned int hw = std::max(2u, std::min<unsigned int>(8u, std::thread::hardware_concurrency()));
    std::atomic<std::size_t> next{0};
    std::vector<std::thread> workers;
    workers.reserve(hw);
    for (unsigned int t = 0; t < hw; ++t) {
      workers.emplace_back([&]() {
        while (!any_fallback.load(std::memory_order_relaxed)) {
          const std::size_t k = next.fetch_add(1, std::memory_order_relaxed);
          if (k >= targets.size()) break;
          check_one(targets[k]);
        }
      });
    }
    for (auto &w : workers) w.join();
  } else {
    for (int idx : targets) {
      check_one(idx);
      if (any_fallback.load(std::memory_order_relaxed)) break;
    }
  }

  if (any_fallback.load(std::memory_order_relaxed)) {
    return kFallbackExitCode;
  }

  int max_level = 0;
  for (int idx : targets) max_level = std::max(max_level, pkgs[idx].level);
  std::vector<std::vector<int>> levels(max_level + 1);
  for (int idx : targets) levels[pkgs[idx].level].push_back(idx);

  // Propagate dirty downstream ONLY when an upstream build dependency's headers/IDL changed.
  bool any_dirty = false;
  for (int lvl = 0; lvl <= max_level; ++lvl) {
    for (int idx : levels[lvl]) {
      auto &ck = checks[idx];
      int64_t dep_iface_max = 0;
      for (int dep : pkgs[idx].ws_deps) {
        if (checks[dep].iface_dirty) {
          ck.dirty = true;
          ck.iface_dirty = true;
        }
        if (!checks[dep].is_target && !checks[dep].stamp.valid) {
          checks[dep].stamp =
              ReadBuildStamp(ws_dir + "/build/" + pkgs[dep].name + "/.meister_build_stamp_v2");
        }
        const int64_t dep_imt = checks[dep].is_target ? checks[dep].scan.interface_mtime_ns
                                                      : checks[dep].stamp.interface_mtime_ns;
        dep_iface_max = std::max(dep_iface_max, dep_imt);
      }
      if (ck.stamp.valid && dep_iface_max != ck.stamp.dep_iface_max_ns) {
        ck.dirty = true;
      }
      if (ck.dirty) any_dirty = true;
    }
  }

  if (!any_dirty) {
    return 0;
  }

  if (!LoadCachedEnv(ws_dir, ros_setup)) {
    return kEnvRefreshExitCode;
  }
  // High-hit-rate ccache configuration (depend mode skips redundant preprocessor pass).
  ::setenv("CCACHE_NOHASHDIR", "1", 0);
  ::setenv("CCACHE_BASEDIR", repo_root.c_str(), 0);
  ::setenv("CCACHE_DEPEND", "1", 0);
  ::setenv("CCACHE_SLOPPINESS", "include_file_ctime,include_file_mtime,time_macros,file_stat_matches,pch_defines", 0);
  ::setenv("CCACHE_COMPILERCHECK", "content", 0);

  int total_cpus = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
  if (const char *env_workers = std::getenv("MEISTER_WORKERS");
      env_workers != nullptr && env_workers[0] != '\0') {
    char *end = nullptr;
    const long parsed = std::strtol(env_workers, &end, 10);
    if (end != env_workers && *end == '\0' && parsed >= 1 && parsed <= 128) {
      total_cpus = static_cast<int>(parsed);
    }
  } else {
    // Cap parallel C++ build workers on <= 9 GiB RAM boards (e.g. Orange Pi 5 Max 8 GiB) to avoid OOM.
    std::ifstream meminfo("/proc/meminfo");
    std::string key;
    unsigned long long kb = 0;
    while (meminfo >> key >> kb) {
      if (key == "MemTotal:") {
        if (kb <= 9ULL * 1024ULL * 1024ULL) {
          total_cpus = std::min(total_cpus, 4);
        }
        break;
      }
      meminfo.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    }
  }

  for (int lvl = 0; lvl <= max_level; ++lvl) {
    std::vector<int> dirty_in_lvl;
    for (int idx : levels[lvl]) {
      if (checks[idx].dirty) dirty_in_lvl.push_back(idx);
    }
    if (dirty_in_lvl.empty()) continue;

    const int n_parallel = std::min<int>(static_cast<int>(dirty_in_lvl.size()), total_cpus);
    const int jobs_per_pkg = std::max(1, total_cpus / n_parallel);

    std::atomic<std::size_t> next{0};
    std::atomic<int> first_rc{0};
    std::vector<std::thread> workers;
    workers.reserve(n_parallel);
    for (int w = 0; w < n_parallel; ++w) {
      workers.emplace_back([&]() {
        while (first_rc.load(std::memory_order_relaxed) == 0) {
          const std::size_t k = next.fetch_add(1, std::memory_order_relaxed);
          if (k >= dirty_in_lvl.size()) break;
          const int idx = dirty_in_lvl[k];
          const std::string bdir = ws_dir + "/build/" + pkgs[idx].name;
          auto &ck = checks[idx];
          const int rc = RunNinjaBuild(ninja_bin, bdir, jobs_per_pkg, ck.need_install);
          if (rc != 0) {
            int expected = 0;
            first_rc.compare_exchange_strong(expected, rc);
            return;
          }
          if (ck.need_install) {
            GetStatMtimeNs(bdir + "/build.ninja", ck.ninja_mtime_ns);
            GetStatMtimeNs(bdir + "/CMakeCache.txt", ck.cmake_cache_mtime_ns);
          }
          BuildStamp ns;
          ns.valid = true;
          ns.compile_mtime_ns = ck.scan.compile_mtime_ns;
          ns.interface_mtime_ns = ck.scan.interface_mtime_ns;
          ns.fw_mtime_ns = (pkgs[idx].name == "umeonigiri_serial_bridge") ? fw_mtime_ns : 0;
          ns.ninja_mtime_ns = ck.ninja_mtime_ns;
          ns.file_list_hash = ck.scan.file_list_hash;
          ns.cmake_cache_mtime_ns = ck.cmake_cache_mtime_ns;
          ns.build_type = build_type;
          ns.build_testing = build_testing;
          int64_t dep_max = 0;
          for (int dep : pkgs[idx].ws_deps) {
            const int64_t dep_imt = checks[dep].is_target ? checks[dep].scan.interface_mtime_ns
                                                          : checks[dep].stamp.interface_mtime_ns;
            dep_max = std::max(dep_max, dep_imt);
          }
          ns.dep_iface_max_ns = dep_max;
          WriteBuildStamp(bdir + "/.meister_build_stamp_v2", ns);
          ck.stamp = ns;
        }
      });
    }
    for (auto &w : workers) w.join();

    if (first_rc.load() != 0) {
      return first_rc.load();
    }
  }

  TouchLastBuildStamp(ws_dir);
  return 0;
}
