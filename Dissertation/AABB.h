#pragma once
#include "Vec2.h"

struct AABB {
    Vec2 min, max;
    AABB() {}
    AABB(Vec2 min, Vec2 max) : min(min), max(max) {}
    bool overlaps(const AABB& o) const {
        if (max.x < o.min.x || min.x > o.max.x) return false;
        if (max.y < o.min.y || min.y > o.max.y) return false;
        return true;
    }
};