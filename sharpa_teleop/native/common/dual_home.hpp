#pragma once
#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <thread>
#include <utility>

namespace motorhand::native {
// 两端均准备好后才放行。回零期间不依赖已暂停的遥操主循环转发急停。
template<class HandHome, class GloveHome>
void run_dual_home(HandHome hand, GloveHome glove, const std::atomic<bool>* stop,
                   const std::atomic<bool>* force_stop) {
    using namespace std::chrono_literals;
    auto stopped = [&] { return (stop && stop->load()) || (force_stop && force_stop->load()); };
    if (stopped()) throw std::runtime_error("双端回零已取消");
    std::atomic<bool> cancel{false};
    std::promise<bool> start;
    auto gate = start.get_future().share();
    auto run = [&](auto& home) {
        if (!gate.get() || cancel || stopped()) return;
        try { home(std::as_const(cancel)); }
        catch (...) { cancel = true; throw; }
    };
    auto hand_task = std::async(std::launch::async, [&] { run(hand); });
    std::future<void> glove_task;
    try {
        glove_task = std::async(std::launch::async, [&] { run(glove); });
    } catch (...) {
        start.set_value(false);
        throw;
    }
    const auto deadline = std::chrono::steady_clock::now() + 4s;
    start.set_value(!stopped());
    while (hand_task.wait_for(0ms) != std::future_status::ready ||
           glove_task.wait_for(0ms) != std::future_status::ready) {
        if (stopped() || std::chrono::steady_clock::now() >= deadline) cancel = true;
        std::this_thread::sleep_for(2ms);
    }
    std::string failures;
    auto collect = [&](std::future<void>& task, const char* side) {
        try { task.get(); }
        catch (const std::exception& error) { failures += std::string(side) + error.what() + "。"; }
        catch (...) { failures += std::string(side) + "未知异常。"; }
    };
    collect(hand_task, "灵巧手回零失败，");
    collect(glove_task, "手套回零失败，");
    if (!failures.empty()) throw std::runtime_error(failures);
    if (cancel || stopped()) throw std::runtime_error("双端回零被取消或超时");
}
} // namespace motorhand::native
