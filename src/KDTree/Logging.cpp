#include "KDTree/Logging.h"

namespace kdtree {

    KDTreeLogger::KDTreeLogger()
        : _logger(spdlog::stdout_color_mt<spdlog::synchronous_factory>("KDTREE_LOGGER")) {
        _logger->set_level(static_cast<spdlog::level::level_enum>(SPDLOG_ACTIVE_LEVEL));
    }

    std::shared_ptr<spdlog::logger> KDTreeLogger::getLogger() const {
        return _logger;
    }

    KDTreeLogger &KDTreeLogger::defaultLogger() {
        static KDTreeLogger instance;
        return instance;
    }

}// namespace kdtree
