#pragma once

#include <atomic>
#include <cstdint>

namespace kdtree::util {

    /**
     * Same job as std::once_flag + std::call_once, minus the syscall. glibc's pthread_once (behind call_once) does a
     * FUTEX_WAKE every time it finishes, even if nobody waits, and the tree runs it once per node. This one only
     * touches the kernel when another thread really waits (C++20 atomic wait/notify).
     * Same semantics as call_once: concurrent callers block until the first one is done, if fn throws the next
     * caller gets to try again.
     */
    class LightOnce {
        static constexpr uint8_t TODO = 0;
        static constexpr uint8_t RUNNING = 1;
        static constexpr uint8_t DONE = 2;

        std::atomic<uint8_t> _state{TODO};

    public:
        /**
         * Whether fn already ran to completion. Acquire, so everything fn wrote is visible afterward.
         */
        [[nodiscard]] bool done() const;

        /**
         * Runs fn exactly once over all callers, later or concurrent callers return after it finished.
         */
        template<typename Fn>
        void call(Fn &&fn) {
            while (true) {
                uint8_t state = _state.load(std::memory_order_acquire);
                if (state == DONE) {
                    return;
                }
                if (state == TODO && _state.compare_exchange_strong(state, RUNNING, std::memory_order_acquire)) {
                    try {
                        fn();
                    } catch (...) {
                        //let the next one try, same as call_once
                        _state.store(TODO, std::memory_order_release);
                        _state.notify_all();
                        throw;
                    }
                    _state.store(DONE, std::memory_order_release);
                    _state.notify_all();
                    return;
                }
                //somebody else is on it, sleep till the state moves away from RUNNING
                _state.wait(RUNNING, std::memory_order_acquire);
            }
        }
    };

}// namespace kdtree::util
