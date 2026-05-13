#include "PhysicsWorld.h"
#include <cmath>
#include <algorithm>

PhysicsWorld::PhysicsWorld(Vec2 gravity) : gravity(gravity) {}

int PhysicsWorld::addBody(float x, float y, float mass, float radius,
    float restitution, const std::string& label) {
    bodies.emplace_back(x, y, mass, radius, restitution, label);
    return (int)bodies.size() - 1;
}

void PhysicsWorld::integrate(float dt) {
    for (auto& body : bodies) {
        if (body.isStatic) { body.clearForces(); continue; }
        Vec2 accel = body.forceAccum * body.invMass;
        body.velocity += accel * dt;
        body.position += body.velocity * dt;
        body.clearForces();
    }
}

std::vector<std::pair<int, int>> PhysicsWorld::broadphase() const {
    std::vector<std::pair<int, int>> pairs;
    for (size_t i = 0; i < bodies.size(); ++i)
        for (size_t j = i + 1; j < bodies.size(); ++j)
            if (bodies[i].getAABB().overlaps(bodies[j].getAABB()))
                pairs.push_back({ (int)i, (int)j });
    return pairs;
}

void PhysicsWorld::narrowphase(const std::vector<std::pair<int, int>>& pairs) {
    contacts.clear();
    for (size_t p = 0; p < pairs.size(); ++p) {
        int idxA = pairs[p].first;
        int idxB = pairs[p].second;
        const RigidBody& A = bodies[idxA];
        const RigidBody& B = bodies[idxB];
        Vec2 delta = B.position - A.position;
        float distSq = delta.lengthSq();
        float minDist = A.radius + B.radius;
        if (distSq >= minDist * minDist) continue;
        float dist = std::sqrt(distSq);
        CollisionInfo m;
        m.bodyA = idxA; m.bodyB = idxB;
        m.depth = minDist - dist;
        m.normal = (dist > 1e-9f) ? delta / dist : Vec2(1.0f, 0.0f);
        m.valid = true;
        contacts.push_back(m);
    }
}

void PhysicsWorld::resolveCollisions() {
    totalCollisions = (int)contacts.size();
    for (const auto& m : contacts) {
        if (!m.valid) continue;
        RigidBody& A = bodies[m.bodyA];
        RigidBody& B = bodies[m.bodyB];
        float totalInvMass = A.invMass + B.invMass;
        if (totalInvMass < 1e-9f) continue;
        float corrMag = std::max(m.depth - 0.005f, 0.0f) * 0.5f / totalInvMass;
        Vec2 corr = m.normal * corrMag;
        if (!A.isStatic) A.position -= corr * A.invMass;
        if (!B.isStatic) B.position += corr * B.invMass;
        Vec2 relVel = B.velocity - A.velocity;
        float relVelN = relVel.dot(m.normal);
        if (relVelN > 0.0f) continue;
        float e = std::min(A.restitution, B.restitution);
        float impulseMag = -(1.0f + e) * relVelN / totalInvMass;
        Vec2 impulse = m.normal * impulseMag;
        if (!A.isStatic) A.velocity -= impulse * A.invMass;
        if (!B.isStatic) B.velocity += impulse * B.invMass;
    }
}

void PhysicsWorld::step(float dt) {
    for (auto& body : bodies) {
        if (!body.isStatic) body.applyForce(gravity * body.mass);
    }
    integrate(dt);
    auto pairs = broadphase();
    narrowphase(pairs);
    resolveCollisions();

    const float LEFT = -7.5f;
    const float RIGHT = 7.5f;
    const float BOTTOM = -5.0f;

    for (auto& body : bodies) {
        if (body.isStatic) continue;
        float e = body.restitution * 0.8f;
        if (body.position.x - body.radius < LEFT) {
            body.position.x = LEFT + body.radius;
            if (body.velocity.x < 0.0f) body.velocity.x = -body.velocity.x * e;
        }
        if (body.position.x + body.radius > RIGHT) {
            body.position.x = RIGHT - body.radius;
            if (body.velocity.x > 0.0f) body.velocity.x = -body.velocity.x * e;
        }
        if (body.position.y - body.radius < BOTTOM) {
            body.position.y = BOTTOM + body.radius;
            if (body.velocity.y < 0.0f) body.velocity.y = -body.velocity.y * e;
        }
    }
}

float PhysicsWorld::totalKineticEnergy() const {
    float total = 0.0f;
    for (const auto& b : bodies) total += b.kineticEnergy();
    return total;
}

int PhysicsWorld::bodyAt(Vec2 worldPos) const {
    for (int i = (int)bodies.size() - 1; i >= 0; --i) {
        Vec2 diff = worldPos - bodies[i].position;
        if (diff.lengthSq() <= bodies[i].radius * bodies[i].radius)
            return i;
    }
    return -1;
}