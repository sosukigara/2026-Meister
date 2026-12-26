// Tiny LD_PRELOAD shim for gz-sim: skip blocking TopicInfo() discovery checks for
// "/stats" and "/clock" only. All other topics forward to the real gz-transport
// Node::TopicInfo implementation. No gz headers are required.

#include <atomic>
#include <cstddef>
#include <dlfcn.h>
#include <string>

namespace {

constexpr const char* kTopicInfoSymbol =
    "_ZNK2gz9transport3v134Node9TopicInfoERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEERSt6vectorINS1_16MessagePublisherESaISC_EESF_";

using TopicInfoFn = bool (*)(const void*, const std::string&, void*, void*);

std::atomic<TopicInfoFn> g_real_topic_info{nullptr};

TopicInfoFn resolve_real_topic_info() {
    TopicInfoFn fn = g_real_topic_info.load(std::memory_order_acquire);
    if (fn != nullptr) {
        return fn;
    }
    fn = reinterpret_cast<TopicInfoFn>(dlsym(RTLD_NEXT, kTopicInfoSymbol));
    if (fn != nullptr) {
        g_real_topic_info.store(fn, std::memory_order_release);
    }
    return fn;
}

}  // namespace

extern "C" bool meister_gz_topic_info(const void* self,
                                      const std::string& topic,
                                      void* publishers,
                                      void* subscribers)
    asm("_ZNK2gz9transport3v134Node9TopicInfoERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEERSt6vectorINS1_16MessagePublisherESaISC_EESF_");

extern "C" bool meister_gz_topic_info(const void* self,
                                      const std::string& topic,
                                      void* publishers,
                                      void* subscribers) {
    if (topic == "/stats" || topic == "/clock") {
        // Caller passes fresh empty vectors; leaving them untouched is equivalent
        // to "no publishers/subscribers discovered" without blocking on discovery.
        return true;
    }
    TopicInfoFn fn = resolve_real_topic_info();
    if (fn == nullptr) {
        return true;
    }
    return fn(self, topic, publishers, subscribers);
}
