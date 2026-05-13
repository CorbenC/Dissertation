#pragma once
#include "Vec2.h"

struct CollisionInfo {
    int bodyA = -1, bodyB = -1;
    Vec2 normal;
    float depth = 0.0f;
    bool valid = false;
};