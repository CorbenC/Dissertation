#include "Tests.h"
#include "Vec2.h"
#include "AABB.h"
#include "RigidBody.h"
#include "CollisionInfo.h"
#include "PhysicsWorld.h"
#include <iostream>
#include <cmath>
#include <cassert>

static int testsPassed = 0;
static int testsFailed = 0;

static void check(bool condition, const char* testName) {
    if (condition) {
        std::cout << "[PASS] " << testName << "\n";
        ++testsPassed;
    }
    else {
        std::cout << "[FAIL] " << testName << "\n";
        ++testsFailed;
    }
}

static bool approxEqual(float a, float b, float eps = 1e-4f) {
    return std::fabs(a - b) < eps;
}

// Vec2 tests
static void testVec2Addition() {
    Vec2 a(1.0f, 2.0f), b(3.0f, 4.0f);
    Vec2 result = a + b;
    check(approxEqual(result.x, 4.0f) && approxEqual(result.y, 6.0f),
        "Vec2: addition");
}

static void testVec2Subtraction() {
    Vec2 a(5.0f, 3.0f), b(2.0f, 1.0f);
    Vec2 result = a - b;
    check(approxEqual(result.x, 3.0f) && approxEqual(result.y, 2.0f),
        "Vec2: subtraction");
}

static void testVec2ScalarMultiply() {
    Vec2 a(2.0f, 3.0f);
    Vec2 result = a * 2.0f;
    check(approxEqual(result.x, 4.0f) && approxEqual(result.y, 6.0f),
        "Vec2: scalar multiply");
}

static void testVec2DotProduct() {
    Vec2 a(1.0f, 0.0f), b(0.0f, 1.0f);
    check(approxEqual(a.dot(b), 0.0f), "Vec2: dot product of perpendicular vectors is 0");
}

static void testVec2Length() {
    Vec2 a(3.0f, 4.0f);
    check(approxEqual(a.length(), 5.0f), "Vec2: length (3,4) = 5");
}

static void testVec2Normalised() {
    Vec2 a(3.0f, 4.0f);
    Vec2 n = a.normalised();
    check(approxEqual(n.length(), 1.0f), "Vec2: normalised vector has length 1");
}

static void testVec2ZeroNormalised() {
    Vec2 a(0.0f, 0.0f);
    Vec2 n = a.normalised();
    check(approxEqual(n.x, 0.0f) && approxEqual(n.y, 0.0f),
        "Vec2: normalising zero vector returns zero");
}

// AABB tests
static void testAABBOverlap() {
    AABB a(Vec2(0.0f, 0.0f), Vec2(2.0f, 2.0f));
    AABB b(Vec2(1.0f, 1.0f), Vec2(3.0f, 3.0f));
    check(a.overlaps(b), "AABB: overlapping boxes detected");
}

static void testAABBNoOverlap() {
    AABB a(Vec2(0.0f, 0.0f), Vec2(1.0f, 1.0f));
    AABB b(Vec2(2.0f, 2.0f), Vec2(3.0f, 3.0f));
    check(!a.overlaps(b), "AABB: non-overlapping boxes not detected");
}

static void testAABBTouching() {
    // Boxes that share an edge should not overlap (strict less-than check)
    AABB a(Vec2(0.0f, 0.0f), Vec2(1.0f, 1.0f));
    AABB b(Vec2(1.0f, 0.0f), Vec2(2.0f, 1.0f));
    check(a.overlaps(b), "AABB: touching boxes at edge are considered overlapping");
}


// RigidBody tests
static void testRigidBodyInvMass() {
    RigidBody body(0.0f, 0.0f, 2.0f);
    check(approxEqual(body.invMass, 0.5f), "RigidBody: inverse mass = 1/mass");
}

static void testRigidBodyStaticZeroMass() {
    RigidBody body(0.0f, 0.0f, 0.0f);
    check(body.isStatic, "RigidBody: zero mass body is static");
}

static void testRigidBodyKineticEnergy() {
    RigidBody body(0.0f, 0.0f, 2.0f);
    body.velocity = Vec2(3.0f, 0.0f);
    // KE = 0.5 * 2 * 9 = 9
    check(approxEqual(body.kineticEnergy(), 9.0f), "RigidBody: kinetic energy = 0.5mv^2");
}

static void testRigidBodyGetAABB() {
    RigidBody body(0.0f, 0.0f, 1.0f, 0.5f);
    AABB box = body.getAABB();
    check(approxEqual(box.min.x, -0.5f) && approxEqual(box.max.x, 0.5f),
        "RigidBody: AABB matches radius");
}

static void testRigidBodyApplyForce() {
    RigidBody body(0.0f, 0.0f, 1.0f);
    body.applyForce(Vec2(5.0f, 0.0f));
    check(approxEqual(body.forceAccum.x, 5.0f), "RigidBody: applyForce accumulates correctly");
}

static void testRigidBodyClearForces() {
    RigidBody body(0.0f, 0.0f, 1.0f);
    body.applyForce(Vec2(5.0f, 3.0f));
    body.clearForces();
    check(approxEqual(body.forceAccum.x, 0.0f) && approxEqual(body.forceAccum.y, 0.0f),
        "RigidBody: clearForces resets accumulator");
}

static void testRigidBodySyncRadius() {
    RigidBody body(0.0f, 0.0f, 2.0f);
    body.mass = 3.0f;
    body.syncRadius();
    float expected = 0.2f + 3.0f * 0.15f; // = 0.65
    check(approxEqual(body.radius, expected), "RigidBody: syncRadius updates radius with mass");
}

// PhysicsWorld tests
static void testPhysicsWorldAddBody() {
    PhysicsWorld world;
    int idx = world.addBody(0.0f, 0.0f, 1.0f);
    check(idx == 0 && world.bodies.size() == 1, "PhysicsWorld: addBody returns correct index");
}

static void testPhysicsWorldGravity() {
    PhysicsWorld world(Vec2(0.0f, -9.81f));
    world.addBody(0.0f, 10.0f, 1.0f, 0.5f, 0.0f);
    float initialY = world.bodies[0].position.y;
    world.step(1.0f / 60.0f);
    check(world.bodies[0].position.y < initialY, "PhysicsWorld: gravity pulls body downward");
}

static void testPhysicsWorldElasticCollision() {
    // Equal mass elastic collision: A moving, B stationary
    // Place balls close enough to collide immediately
    PhysicsWorld world(Vec2(0.0f, 0.0f)); // no gravity
    int idxA = world.addBody(-0.5f, 0.0f, 1.0f, 0.49f, 1.0f, "A");
    int idxB = world.addBody(0.5f, 0.0f, 1.0f, 0.49f, 1.0f, "B");
    world.bodies[idxA].velocity = Vec2(4.0f, 0.0f);
    world.bodies[idxB].velocity = Vec2(0.0f, 0.0f);

    // Step enough frames for collision and separation
    for (int i = 0; i < 60; ++i) world.step(1.0f / 60.0f);

    float vA = world.bodies[idxA].velocity.x;
    float vB = world.bodies[idxB].velocity.x;

    // B should be moving right, A should have near-zero or negative velocity
    check(vB > 1.0f && vA < vB,
        "PhysicsWorld: elastic equal-mass collision transfers velocity");
}

static void testPhysicsWorldEnergyConservation() {
    // Elastic collision should conserve kinetic energy
    PhysicsWorld world(Vec2(0.0f, 0.0f));
    int idxA = world.addBody(-0.5f, 0.0f, 1.0f, 0.49f, 1.0f, "A");
    int idxB = world.addBody(0.5f, 0.0f, 1.0f, 0.49f, 1.0f, "B");
    world.bodies[idxA].velocity = Vec2(4.0f, 0.0f);
    float initialKE = world.totalKineticEnergy();

    for (int i = 0; i < 60; ++i) world.step(1.0f / 60.0f);

    float finalKE = world.totalKineticEnergy();
    // Allow small tolerance for numerical error
    check(approxEqual(initialKE, finalKE, 0.5f),
        "PhysicsWorld: elastic collision conserves kinetic energy");
}

static void testPhysicsWorldInelasticEnergyLoss() {
    // Inelastic collision (restitution < 1) should lose energy
    PhysicsWorld world(Vec2(0.0f, 0.0f));
    world.addBody(-1.0f, 0.0f, 1.0f, 0.49f, 0.5f, "A");
    world.addBody(1.0f, 0.0f, 1.0f, 0.49f, 0.5f, "B");
    world.bodies[0].velocity = Vec2(4.0f, 0.0f);
    float initialKE = world.totalKineticEnergy();

    for (int i = 0; i < 200; ++i) world.step(1.0f / 60.0f);

    check(world.totalKineticEnergy() < initialKE,
        "PhysicsWorld: inelastic collision loses kinetic energy");
}

static void testPhysicsWorldBodyAt() {
    PhysicsWorld world;
    world.addBody(0.0f, 0.0f, 1.0f, 0.5f);
    int hit = world.bodyAt(Vec2(0.1f, 0.1f));
    int miss = world.bodyAt(Vec2(5.0f, 5.0f));
    check(hit == 0 && miss == -1, "PhysicsWorld: bodyAt returns correct index");
}

static void testPhysicsWorldBroadphase() {
    PhysicsWorld world;
    world.addBody(0.0f, 0.0f, 1.0f, 0.5f);
    world.addBody(0.5f, 0.0f, 1.0f, 0.5f); // overlapping
    world.addBody(5.0f, 0.0f, 1.0f, 0.5f); // far away
    auto pairs = world.broadphase();
    check(pairs.size() == 1, "PhysicsWorld: broadphase finds only overlapping pair");
}

// Run all tests
void runTests() {
    std::cout << "\n=== UNIT TESTS ===\n\n";

    std::cout << "-- Vec2 --\n";
    testVec2Addition();
    testVec2Subtraction();
    testVec2ScalarMultiply();
    testVec2DotProduct();
    testVec2Length();
    testVec2Normalised();
    testVec2ZeroNormalised();

    std::cout << "\n-- AABB --\n";
    testAABBOverlap();
    testAABBNoOverlap();
    testAABBTouching();

    std::cout << "\n-- RigidBody --\n";
    testRigidBodyInvMass();
    testRigidBodyStaticZeroMass();
    testRigidBodyKineticEnergy();
    testRigidBodyGetAABB();
    testRigidBodyApplyForce();
    testRigidBodyClearForces();
    testRigidBodySyncRadius();

    std::cout << "\n-- PhysicsWorld --\n";
    testPhysicsWorldAddBody();
    testPhysicsWorldGravity();
    testPhysicsWorldElasticCollision();
    testPhysicsWorldEnergyConservation();
    testPhysicsWorldInelasticEnergyLoss();
    testPhysicsWorldBodyAt();
    testPhysicsWorldBroadphase();

    std::cout << "\n=== RESULTS: "
        << testsPassed << " passed, "
        << testsFailed << " failed ===\n\n";
}