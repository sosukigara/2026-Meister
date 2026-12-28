// Direct in-process ROS 2 composable node loader for Meister ./launch.
//
// Replaces component_container_mt + DDS LoadNode RPCs with a single C++ process:
//   1. Reads a pre-compiled length-prefixed V2 manifest in one buffered read (<1 ms).
//   2. Resolves unique shared libraries and dlopens them in parallel concurrently
//      with rclcpp::init().
//   3. Instantiates all composable nodes in parallel via NodeFactory with exact
//      name, namespace, --params-file, remappings, typed parameter overrides, and
//      intra-process flags, then releases manifest metadata before spin.
//   4. Spins on MultiThreadedExecutor with guaranteed reverse-order teardown.

#include <sched.h>
#include <unistd.h>

#include <ament_index_cpp/get_resource.hpp>
#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

constexpr std::size_t kMaxManifestStringBytes = 16u * 1024u * 1024u;
constexpr std::size_t kMaxArrayElements = 1000000u;

struct ParamOverride {
  std::string name;
  rclcpp::ParameterValue value;
};

struct NodeSpec {
  std::string package;
  std::string plugin;
  std::string library;
  std::string name;
  std::string ns;
  bool use_intra_process = false;
  std::vector<std::string> param_files;
  std::vector<std::pair<std::string, std::string>> remappings;
  std::vector<ParamOverride> params;
};

class ManifestCursor {
 public:
  explicit ManifestCursor(std::string buf)
      : buf_(std::move(buf)), cur_(buf_.data()), end_(buf_.data() + buf_.size()) {}

  std::string_view ReadToken() {
    SkipWs();
    const char *start = cur_;
    while (cur_ < end_ && !std::isspace(static_cast<unsigned char>(*cur_))) {
      ++cur_;
    }
    return std::string_view(start, static_cast<std::size_t>(cur_ - start));
  }

  int64_t ReadInt(const char *what) {
    SkipWs();
    if (cur_ >= end_) {
      throw std::runtime_error(std::string("manifest: unexpected EOF reading ") + what);
    }
    char *next = nullptr;
    errno = 0;
    const long long val = std::strtoll(cur_, &next, 10);
    if (errno != 0 || next == cur_ ||
        (next < end_ && !std::isspace(static_cast<unsigned char>(*next)))) {
      throw std::runtime_error(std::string("manifest: bad ") + what);
    }
    cur_ = next;
    return static_cast<int64_t>(val);
  }

  double ReadDouble(const char *what) {
    SkipWs();
    if (cur_ >= end_) {
      throw std::runtime_error(std::string("manifest: unexpected EOF reading ") + what);
    }
    char *next = nullptr;
    errno = 0;
    const double val = std::strtod(cur_, &next);
    if (errno == ERANGE || next == cur_ ||
        (next < end_ && !std::isspace(static_cast<unsigned char>(*next)))) {
      throw std::runtime_error(std::string("manifest: bad ") + what);
    }
    cur_ = next;
    return val;
  }

  std::size_t ReadCount(const char *what, std::size_t limit) {
    const int64_t n = ReadInt(what);
    if (n < 0 || static_cast<std::size_t>(n) > limit) {
      throw std::runtime_error(std::string("manifest: out-of-range ") + what);
    }
    return static_cast<std::size_t>(n);
  }

  std::string ReadLenPrefixed() {
    const std::size_t len = ReadCount("string length", kMaxManifestStringBytes);
    if (cur_ >= end_ || (*cur_ != ' ' && *cur_ != '\n')) {
      throw std::runtime_error("manifest: expected separator after string length");
    }
    ++cur_;
    if (static_cast<std::size_t>(end_ - cur_) < len) {
      throw std::runtime_error("manifest: unexpected EOF reading string payload");
    }
    std::string out(cur_, len);
    cur_ += len;
    return out;
  }

 private:
  void SkipWs() {
    while (cur_ < end_ && std::isspace(static_cast<unsigned char>(*cur_))) {
      ++cur_;
    }
  }

  std::string buf_;
  const char *cur_;
  const char *end_;
};

template <typename T, typename ElemFn>
rclcpp::ParameterValue ReadArrayParam(ManifestCursor &cur, const char *tag, ElemFn &&read_elem) {
  const std::size_t n = cur.ReadCount(tag, kMaxArrayElements);
  std::vector<T> arr;
  arr.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    arr.push_back(read_elem());
  }
  return rclcpp::ParameterValue(std::move(arr));
}

std::vector<NodeSpec> ParseManifest(const std::string &path) {
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) {
    throw std::runtime_error("cannot open manifest: " + path);
  }
  const auto sz = in.tellg();
  if (sz < 0) {
    throw std::runtime_error("cannot stat manifest: " + path);
  }
  std::string buf(static_cast<std::size_t>(sz), '\0');
  in.seekg(0);
  if (sz > 0 && !in.read(buf.data(), sz)) {
    throw std::runtime_error("failed reading manifest: " + path);
  }

  ManifestCursor cur(std::move(buf));
  const auto magic = cur.ReadToken();
  const bool is_v2 = (magic == "MEISTER_MANIFEST_V2");
  if (!is_v2) {
    throw std::runtime_error("unsupported manifest header: " + std::string(magic));
  }

  std::vector<NodeSpec> specs;
  NodeSpec *node = nullptr;

  while (true) {
    const auto tag = cur.ReadToken();
    if (tag.empty()) {
      throw std::runtime_error("manifest: unexpected EOF before END tag");
    }
    if (tag == "END") {
      break;
    }
    if (tag == "NODE") {
      specs.emplace_back();
      node = &specs.back();
      node->package = cur.ReadLenPrefixed();
      node->plugin = cur.ReadLenPrefixed();
      node->library = cur.ReadLenPrefixed();
      node->name = cur.ReadLenPrefixed();
      node->ns = cur.ReadLenPrefixed();
      node->use_intra_process = (cur.ReadInt("intra_process flag") != 0);
      continue;
    }
    if (!node) {
      throw std::runtime_error("manifest: record before NODE: " + std::string(tag));
    }
    if (tag == "PFILE") {
      node->param_files.push_back(cur.ReadLenPrefixed());
    } else if (tag == "REMAP") {
      std::string from = cur.ReadLenPrefixed();
      std::string to = cur.ReadLenPrefixed();
      node->remappings.emplace_back(std::move(from), std::move(to));
    } else if (tag == "PBOOL") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), rclcpp::ParameterValue(cur.ReadInt("PBOOL") != 0)});
    } else if (tag == "PINT") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), rclcpp::ParameterValue(cur.ReadInt("PINT"))});
    } else if (tag == "PDOUBLE") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), rclcpp::ParameterValue(cur.ReadDouble("PDOUBLE"))});
    } else if (tag == "PSTR") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), rclcpp::ParameterValue(cur.ReadLenPrefixed())});
    } else if (tag == "PBOOL_ARR") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), ReadArrayParam<bool>(cur, "PBOOL_ARR", [&] {
                                return cur.ReadInt("PBOOL_ARR elem") != 0;
                              })});
    } else if (tag == "PINT_ARR") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), ReadArrayParam<int64_t>(cur, "PINT_ARR", [&] {
                                return cur.ReadInt("PINT_ARR elem");
                              })});
    } else if (tag == "PDOUBLE_ARR") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), ReadArrayParam<double>(cur, "PDOUBLE_ARR", [&] {
                                return cur.ReadDouble("PDOUBLE_ARR elem");
                              })});
    } else if (tag == "PSTR_ARR") {
      std::string k = cur.ReadLenPrefixed();
      node->params.push_back({std::move(k), ReadArrayParam<std::string>(cur, "PSTR_ARR", [&] {
                                return cur.ReadLenPrefixed();
                              })});
    } else {
      throw std::runtime_error("manifest: unknown tag: " + std::string(tag));
    }
  }
  return specs;
}

using PkgPluginMap = std::unordered_map<std::string, std::unordered_map<std::string, std::string>>;

const std::string &ResolveLibraryPath(
    const std::string &package, const std::string &plugin, PkgPluginMap &pkg_cache) {
  auto it = pkg_cache.find(package);
  if (it == pkg_cache.end()) {
    std::string content, base_path;
    if (!ament_index_cpp::get_resource("rclcpp_components", package, content, &base_path)) {
      throw std::runtime_error("rclcpp_components resource not found for package: " + package);
    }
    std::unordered_map<std::string, std::string> plugins;
    std::size_t pos = 0;
    while (pos < content.size()) {
      const std::size_t nl = content.find('\n', pos);
      const std::size_t end = (nl == std::string::npos) ? content.size() : nl;
      const std::size_t sep = content.find(';', pos);
      if (sep != std::string::npos && sep < end) {
        std::string entry = content.substr(pos, sep - pos);
        std::string rel = content.substr(sep + 1, end - sep - 1);
        if (!rel.empty() && rel.back() == '\r') rel.pop_back();
        plugins.emplace(
            std::move(entry), (!rel.empty() && rel[0] == '/') ? std::move(rel) : (base_path + "/" + rel));
      }
      pos = (nl == std::string::npos) ? content.size() : nl + 1;
    }
    it = pkg_cache.emplace(package, std::move(plugins)).first;
  }
  auto pit = it->second.find(plugin);
  if (pit == it->second.end()) {
    throw std::runtime_error("plugin '" + plugin + "' not registered in package '" + package + "'");
  }
  return pit->second;
}

std::string FindMatchingFactoryClass(
    const std::vector<std::string> &classes, const std::string &plugin) {
  const std::string templated = "rclcpp_components::NodeFactoryTemplate<" + plugin + ">";
  for (const auto &cl : classes) {
    if (cl == plugin || cl == templated) return cl;
  }
  const std::string alt = "rclcpp_components::NodeFactoryTemplate<::" + plugin + ">";
  for (const auto &cl : classes) {
    if (cl == alt) return cl;
  }
  throw std::runtime_error("NodeFactory class not found in library for plugin: " + plugin);
}

double ElapsedMs(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

unsigned int ResolveExecutorThreads(unsigned int cli_threads = 0) {
  if (const char *env = std::getenv("MEISTER_CONTAINER_THREADS")) {
    char *end = nullptr;
    errno = 0;
    const long parsed = std::strtol(env, &end, 10);
    if (errno == 0 && end != env && *end == '\0' && parsed > 0 && parsed <= 1024) {
      return static_cast<unsigned int>(parsed);
    }
  }
  if (cli_threads > 0 && cli_threads <= 1024) {
    return cli_threads;
  }
  // Cap default executor threads at 4 (or tighter CPU affinity mask) to suppress
  // MultiThreadedExecutor wait_mutex_ / rcl_wait futex contention under 250 Hz /clock.
  cpu_set_t mask;
  CPU_ZERO(&mask);
  if (sched_getaffinity(0, sizeof(mask), &mask) == 0) {
    const int allowed = CPU_COUNT(&mask);
    if (allowed > 0) {
      return std::clamp(static_cast<unsigned int>(allowed), 1u, 4u);
    }
  }
  return std::clamp(std::thread::hardware_concurrency(), 1u, 4u);
}

struct ThreadJoinGuard {
  std::vector<std::thread> &threads;
  ~ThreadJoinGuard() {
    for (auto &t : threads) {
      if (t.joinable()) t.join();
    }
  }
};

// Handle SIGINT/SIGTERM ourselves instead of letting rclcpp shut down the context while
// lifecycle nodes are still running: a context shutdown mid-teardown makes nav2 nodes
// race their bond timers (CRITICAL FAILURE / invalid lifecycle transitions).
volatile std::sig_atomic_t g_stop_signal = 0;

void HandleStopSignal(int) {
  g_stop_signal = 1;
}

}  // namespace

int main(int argc, char **argv) {
  const auto t_start = std::chrono::steady_clock::now();
  const char *prof_env = std::getenv("MEISTER_LAUNCH_PROFILE");
  const bool profile = (prof_env != nullptr && std::strcmp(prof_env, "1") == 0);

  std::string manifest_path;
  unsigned int cli_threads = 0;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--manifest") == 0 && i + 1 < argc) {
      manifest_path = argv[++i];
    } else if (std::strcmp(argv[i], "--threads") == 0 && i + 1 < argc) {
      char *end = nullptr;
      errno = 0;
      const long parsed = std::strtol(argv[++i], &end, 10);
      if (errno == 0 && end != nullptr && *end == '\0' && parsed > 0 && parsed <= 1024) {
        cli_threads = static_cast<unsigned int>(parsed);
      }
    } else if (std::strcmp(argv[i], "-p") == 0 && i + 1 < argc &&
               std::strncmp(argv[i + 1], "thread_num:=", 12) == 0) {
      char *end = nullptr;
      errno = 0;
      const long parsed = std::strtol(argv[i + 1] + 12, &end, 10);
      if (errno == 0 && end != nullptr && *end == '\0' && parsed > 0 && parsed <= 1024 &&
          cli_threads == 0) {
        cli_threads = static_cast<unsigned int>(parsed);
      }
    }
  }
  if (manifest_path.empty()) {
    std::cerr << "Usage: meister_component_container --manifest <path> [--threads <N>]\n";
    return 2;
  }

  std::vector<NodeSpec> specs;
  try {
    specs = ParseManifest(manifest_path);
  } catch (const std::exception &e) {
    std::cerr << "[meister_fast_container] " << e.what() << "\n";
    return 1;
  }
  if (specs.empty()) {
    std::cerr << "[meister_fast_container] manifest contains no nodes: " << manifest_path << "\n";
    return 1;
  }
  if (profile) {
    std::cerr << "[meister_fast_container] manifest parsed (" << specs.size()
              << " nodes): " << ElapsedMs(t_start) << " ms\n";
  }

  PkgPluginMap pkg_cache;
  std::vector<std::size_t> spec_lib_idx(specs.size());
  std::vector<std::string> unique_libs;
  std::unordered_map<std::string, std::size_t> lib_index;
  try {
    for (std::size_t i = 0; i < specs.size(); ++i) {
      const std::string &lib = !specs[i].library.empty()
                                   ? specs[i].library
                                   : ResolveLibraryPath(specs[i].package, specs[i].plugin, pkg_cache);
      auto [it, inserted] = lib_index.try_emplace(lib, unique_libs.size());
      if (inserted) unique_libs.push_back(lib);
      spec_lib_idx[i] = it->second;
    }
  } catch (const std::exception &e) {
    std::cerr << "[meister_fast_container] " << e.what() << "\n";
    return 1;
  }
  pkg_cache.clear();
  lib_index.clear();

  const unsigned int exec_threads = ResolveExecutorThreads(cli_threads);
  std::vector<std::unique_ptr<class_loader::ClassLoader>> loaded_libs(unique_libs.size());
  std::atomic<std::size_t> next_lib{0};
  std::atomic<bool> dlopen_failed{false};
  std::mutex dlopen_err_mu;
  std::exception_ptr dlopen_err;
  std::vector<std::thread> dlopen_threads;
  ThreadJoinGuard dlopen_join_guard{dlopen_threads};

  // Start dlopen workers BEFORE rclcpp::init() so shared-library loading overlaps DDS context init.
  if (!unique_libs.empty()) {
    const std::size_t workers =
        std::max<std::size_t>(1, std::min<std::size_t>(exec_threads, unique_libs.size()));
    dlopen_threads.reserve(workers);
    for (std::size_t t = 0; t < workers; ++t) {
      dlopen_threads.emplace_back([&]() {
        while (!dlopen_failed.load(std::memory_order_relaxed)) {
          const std::size_t idx = next_lib.fetch_add(1, std::memory_order_relaxed);
          if (idx >= unique_libs.size()) break;
          try {
            loaded_libs[idx] = std::make_unique<class_loader::ClassLoader>(unique_libs[idx]);
          } catch (...) {
            dlopen_failed.store(true, std::memory_order_relaxed);
            std::lock_guard<std::mutex> lk(dlopen_err_mu);
            if (!dlopen_err) dlopen_err = std::current_exception();
          }
        }
      });
    }
  }

  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, HandleStopSignal);
  std::signal(SIGTERM, HandleStopSignal);

  for (auto &t : dlopen_threads) {
    if (t.joinable()) t.join();
  }
  if (dlopen_err) {
    try {
      std::rethrow_exception(dlopen_err);
    } catch (const std::exception &e) {
      std::cerr << "[meister_fast_container] failed to load component library: " << e.what() << "\n";
    } catch (...) {
      std::cerr << "[meister_fast_container] failed to load component library: unknown exception\n";
    }
    loaded_libs.clear();
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
  if (profile) {
    std::cerr << "[meister_fast_container] rclcpp::init + " << unique_libs.size()
              << " libs dlopened: " << ElapsedMs(t_start) << " ms\n";
  }

  const std::size_t n_nodes = specs.size();
  std::vector<std::string> node_plugins;
  node_plugins.reserve(n_nodes);
  for (const auto &spec : specs) node_plugins.push_back(spec.plugin);
  std::vector<std::shared_ptr<rclcpp_components::NodeFactory>> factories(n_nodes);
  std::vector<rclcpp_components::NodeInstanceWrapper> wrappers(n_nodes);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), exec_threads);
  std::size_t added_nodes = 0;

  auto teardown = [&](int exit_code) {
    executor.cancel();
    for (std::size_t i = added_nodes; i-- > 0;) {
      if (auto base_iface = wrappers[i].get_node_base_interface()) {
        executor.remove_node(base_iface);
      }
    }
    added_nodes = 0;
    // Run rclcpp's shutdown while every node is still referenced by its wrapper.
    // Nav2's LifecycleManager::onRclPreshutdown() resets its own service thread, whose
    // executor holds a shared_ptr back to the node; without the wrapper reference the
    // callback would drop the last reference to itself and double-free mid-callback.
    // Creating LifecycleManagers before other nodes also registers their pre-shutdown
    // callbacks first (FIFO), so bond timers are dropped before nodes deactivate.
    if (rclcpp::ok()) rclcpp::shutdown();
    // Do not destroy nav2 node instances after shutdown: bt_navigator's callback groups
    // crash in CallbackGroup::~CallbackGroup() once the context is shut down. rclcpp
    // pre-shutdown callbacks have already deactivated/cleaned every managed node, and the
    // OS reclaims the remaining process memory on _exit.
    std::cout.flush();
    std::cerr.flush();
    std::fflush(nullptr);
    ::_exit(exit_code);
  };

  try {
    std::vector<std::vector<std::string>> avail_classes(unique_libs.size());
    std::vector<bool> avail_loaded(unique_libs.size(), false);
    std::unordered_map<std::string, std::string> factory_class_cache;
    factory_class_cache.reserve(n_nodes);

    for (std::size_t i = 0; i < n_nodes; ++i) {
      const std::size_t li = spec_lib_idx[i];
      if (!avail_loaded[li]) {
        avail_classes[li] = loaded_libs[li]->getAvailableClasses<rclcpp_components::NodeFactory>();
        avail_loaded[li] = true;
      }
      const std::string key = std::to_string(li) + "|" + specs[i].plugin;
      auto it = factory_class_cache.find(key);
      if (it == factory_class_cache.end()) {
        it = factory_class_cache.emplace(key, FindMatchingFactoryClass(avail_classes[li], specs[i].plugin)).first;
      }
      factories[i] = loaded_libs[li]->createInstance<rclcpp_components::NodeFactory>(it->second);
    }

    std::atomic<std::size_t> next_idx{0};
    std::atomic<bool> create_failed{false};
    std::mutex err_mu;
    std::exception_ptr first_err;

    auto create_node_at = [&](std::size_t i) {
      if (create_failed.load(std::memory_order_relaxed)) return;
      const auto &spec = specs[i];
      try {
        rclcpp::NodeOptions options;
        options.use_intra_process_comms(spec.use_intra_process);

        std::vector<std::string> ros_args;
        ros_args.reserve(5 + spec.param_files.size() * 2 + spec.remappings.size() * 2);
        ros_args.emplace_back("--ros-args");
        if (!spec.name.empty()) {
          ros_args.emplace_back("-r");
          ros_args.emplace_back("__node:=" + spec.name);
        }
        if (!spec.ns.empty()) {
          ros_args.emplace_back("-r");
          ros_args.emplace_back("__ns:=" + spec.ns);
        }
        for (const auto &pf : spec.param_files) {
          if (!pf.empty()) {
            ros_args.emplace_back("--params-file");
            ros_args.emplace_back(pf);
          }
        }
        for (const auto &rm : spec.remappings) {
          ros_args.emplace_back("-r");
          ros_args.emplace_back(rm.first + ":=" + rm.second);
        }
        options.arguments(std::move(ros_args));

        for (const auto &p : spec.params) {
          options.append_parameter_override(p.name, p.value);
        }
        wrappers[i] = factories[i]->create_node_instance(options);
      } catch (const std::exception &e) {
        create_failed.store(true, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lk(err_mu);
        if (!first_err) {
          first_err = std::make_exception_ptr(std::runtime_error(
              "[" + spec.package + "/" + spec.plugin + " (" + spec.name + ")] " + e.what()));
        }
      } catch (...) {
        create_failed.store(true, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lk(err_mu);
        if (!first_err) {
          first_err = std::make_exception_ptr(std::runtime_error(
              "[" + spec.package + "/" + spec.plugin + " (" + spec.name + ")] unknown exception"));
        }
      }
    };

    // Lifecycle managers must register their pre-shutdown callbacks before managed
    // lifecycle nodes (rclcpp runs pre-shutdown callbacks in registration/FIFO order).
    std::vector<bool> precreated(n_nodes, false);
    for (std::size_t i = 0; i < n_nodes; ++i) {
      if (node_plugins[i].find("LifecycleManager") != std::string::npos) {
        create_node_at(i);
        precreated[i] = true;
      }
    }

    const std::size_t worker_count =
        std::max<std::size_t>(1, std::min<std::size_t>(exec_threads, n_nodes));
    std::vector<std::thread> workers;
    workers.reserve(worker_count);
    ThreadJoinGuard workers_join_guard{workers};

    auto worker_fn = [&]() {
      while (!create_failed.load(std::memory_order_relaxed)) {
        const std::size_t i = next_idx.fetch_add(1, std::memory_order_relaxed);
        if (i >= n_nodes) break;
        if (precreated[i]) continue;
        create_node_at(i);
      }
    };

    for (std::size_t t = 0; t < worker_count; ++t) workers.emplace_back(worker_fn);
    for (auto &t : workers) t.join();
    if (first_err) std::rethrow_exception(first_err);

    for (std::size_t i = 0; i < n_nodes; ++i) {
      auto base_iface = wrappers[i].get_node_base_interface();
      if (!base_iface) {
        throw std::runtime_error("null node base interface for plugin: " + specs[i].plugin);
      }
      executor.add_node(base_iface);
      ++added_nodes;
    }
  } catch (const std::exception &e) {
    std::cerr << "[meister_fast_container] node creation failed: " << e.what() << "\n";
    teardown(1);
    return 1;
  } catch (...) {
    std::cerr << "[meister_fast_container] node creation failed: unknown exception\n";
    teardown(1);
    return 1;
  }

  specs.clear();
  specs.shrink_to_fit();
  unique_libs.clear();
  unique_libs.shrink_to_fit();
  spec_lib_idx.clear();
  spec_lib_idx.shrink_to_fit();

  if (profile) {
    std::cerr << "[meister_fast_container] all " << wrappers.size()
              << " nodes instantiated & ready to spin: " << ElapsedMs(t_start) << " ms\n";
  }

  // Signal handler only sets g_stop_signal; cancel the executor from a normal thread so
  // the shutdown path never runs inside a signal handler.
  std::thread stop_watcher([&executor]() {
    while (!g_stop_signal) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    executor.cancel();
  });
  try {
    executor.spin();
  } catch (const std::exception &e) {
    g_stop_signal = 1;
    stop_watcher.join();
    std::cerr << "[meister_fast_container] executor error: " << e.what() << "\n";
    teardown(1);
  } catch (...) {
    g_stop_signal = 1;
    stop_watcher.join();
    std::cerr << "[meister_fast_container] executor error: unknown exception\n";
    teardown(1);
  }
  g_stop_signal = 1;
  stop_watcher.join();

  teardown(0);
  return 0;
}
