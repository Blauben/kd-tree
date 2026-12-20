#include "KDTree/util/LightOnce.h"

namespace kdtree::util {

    bool LightOnce::done() const {
        return _state.load(std::memory_order_acquire) == DONE;
    }

}// namespace kdtree::util
