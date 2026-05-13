#pragma once
#include "Vec2.h"
#include "RigidBody.h"
#include "CollisionInfo.h"
#include <vector>

class PhysicsWorld {
public:
    Vec2 gravity;
    std::vector<RigidBody> bodies;
    std::vector<CollisionInfo> contacts;
    int totalCollisions = 0;

    PhysicsWorld(Vec2 gravity = Vec2(0.0f, -9.81f));

    int addBody(float x, float y, float mass, float radius = 0.5f,
        float restitution = 0.6f, const std::string& label = "");

    void integrate(float dt);
    std::vector<std::pair<int, int>> broadphase() const;
    void narrowphase(const std::vector<std::pair<int, int>>& pairs);
    void resolveCollisions();
    void step(float dt);

    float totalKineticEnergy() const;
    int bodyAt(Vec2 worldPos) const;
};