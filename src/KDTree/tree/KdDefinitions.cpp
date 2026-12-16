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
        switch (direction) {
            case Direction::X:
                return {1, 0, 0};
            case Direction::Y:
                return {0, 1, 0};
            case Direction::Z:
                return {0, 0, 1};
            default:
                throw std::invalid_argument{"Unknown Direction enum value used during normal fetching."};
        }
    }
}// namespace kdtree
