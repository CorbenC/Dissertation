#pragma once
#include "Vec2.h"
#include "AABB.h"
#include <string>
#include <algorithm>

struct RigidBody {
    Vec2 position;
    Vec2 velocity;
    Vec2 forceAccum;
    float mass;
    float invMass;
    float radius;
    bool isStatic;
    float restitution;
    std::string label;

    RigidBody(float x, float y, float mass, float radius = 0.5f,
        float restitution = 0.6f, std::string label = "")
        : position(x, y), velocity(0.0f, 0.0f), forceAccum(0.0f, 0.0f),
        mass(mass), invMass(mass > 0.0f ? 1.0f / mass : 0.0f),
        radius(radius), isStatic(mass <= 0.0f), restitution(restitution),
        label(label)
    {
    }

    void applyForce(const Vec2& force) { if (!isStatic) forceAccum += force; }
    void clearForces() { forceAccum = Vec2(0.0f, 0.0f); }

    AABB getAABB() const {
        return AABB(Vec2(position.x - radius, position.y - radius),
            Vec2(position.x + radius, position.y + radius));
    }

    float kineticEnergy() const { return 0.5f * mass * velocity.lengthSq(); }
    float speed() const { return velocity.length(); }

    void syncRadius() {
        radius = 0.2f + mass * 0.15f;
        radius = std::min(std::max(radius, 0.2f), 0.9f);
    }
};