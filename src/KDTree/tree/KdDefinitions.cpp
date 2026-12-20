#include "KDTree/tree/KdDefinitions.h"

namespace kdtree {

    std::ostream &operator<<(std::ostream &os, const Direction &direction) {
        switch (direction) {
            case Direction::X:
                os << "X";
                break;
            case Direction::Y:
                os << "Y";
                break;
            case Direction::Z:
                os << "Z";
                break;
        }
        return os;
    }

    Vertex normal(const Direction direction) {
        const auto axis = static_cast<size_t>(direction);
        if (axis >= constants::DIMENSIONS) {
            throw std::invalid_argument{"Unknown Direction enum value used during normal fetching."};
        }
        Vertex result{};
        result[axis] = 1.0;
        return result;
    }
}// namespace kdtree
