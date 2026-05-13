// Physics Engine - iteration 1
// started this by just getting basic movement working first
// going to add collisions later once i understand the maths better

#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>

// 2D vector - need this for basically everything
struct Vec2 {
    float x, y;

    // constructors
    Vec2() : x(0.0f), y(0.0f) {}
    Vec2(float x, float y) : x(x), y(y) {}

    // maths operators
    Vec2 operator+(const Vec2& other) const { return Vec2(x + other.x, y + other.y); }
    Vec2 operator-(const Vec2& other) const { return Vec2(x - other.x, y - other.y); }
    Vec2 operator*(float scalar) const { return Vec2(x * scalar, y * scalar); }
    Vec2 operator/(float scalar) const { return Vec2(x / scalar, y / scalar); }

    Vec2& operator+=(const Vec2& other) {
        x += other.x;
        y += other.y;
        return *this;
    }
    Vec2& operator-=(const Vec2& other) {
        x -= other.x;
        y -= other.y;
        return *this;
    }

    float dot(const Vec2& other) const {
        return x * other.x + y * other.y;
    }

    float length() const {
        return std::sqrt(x * x + y * y);
    }

    float lengthSq() const { return x * x + y * y; }

    Vec2 normalised() const {
        float len = length();
        if (len < 1e-9f) return Vec2(0.0f, 0.0f); // avoid dividing by zero
        return Vec2(x / len, y / len);
    }

    void print() const {
        std::cout << "(" << std::fixed << std::setprecision(4) << x << ", " << y << ")";
    }
};

// represents one physics object in the simulation
struct RigidBody {
    Vec2 position;
    Vec2 velocity;
    Vec2 forceAccum; // forces get added up here each frame then cleared
    float mass;
    float invMass; // storing 1/mass because we divide by mass constantly
    float radius;
    bool isStatic; // static bodies dont move (infinite mass basically)

    RigidBody(float x, float y, float mass, float radius = 0.5f)
        : position(x, y), velocity(0.0f, 0.0f), forceAccum(0.0f, 0.0f),
        mass(mass), invMass(mass > 0.0f ? 1.0f / mass : 0.0f),
        radius(radius), isStatic(mass <= 0.0f)
    {
    }

    void applyForce(const Vec2& force) {
        if (!isStatic)
            forceAccum += force;
    }

    void clearForces() {
        forceAccum = Vec2(0.0f, 0.0f);
    }

    float kineticEnergy() const {
        return 0.5f * mass * velocity.lengthSq();
    }
};

class PhysicsWorld {
public:
    Vec2 gravity;
    std::vector<RigidBody> bodies;

    PhysicsWorld(Vec2 gravity = Vec2(0.0f, -9.81f)) : gravity(gravity) {}

    RigidBody& addBody(float x, float y, float mass, float radius = 0.5f) {
        bodies.emplace_back(x, y, mass, radius);
        return bodies.back();
    }

    void step(float dt) {
        // apply gravity to everything
        for (auto& body : bodies) {
            if (!body.isStatic) {
                body.applyForce(gravity * body.mass); // F = ma so F = mg
            }
        }

        // integrate - using euler method (from the lectures)
        // update position first using current velocity then update velocity
        // NOTE: this is wrong actually - should update velocity first
        // but i didnt realise until testing. see iteration 2 for the fix
        for (auto& body : bodies) {
            if (body.isStatic) {
                body.clearForces();
                continue;
            }

            Vec2 acceleration = body.forceAccum * body.invMass; // a = F/m

            body.position += body.velocity * dt;  // x = x + v*dt
            body.velocity += acceleration * dt;   // v = v + a*dt

            body.clearForces();
        }
    }

    float totalKineticEnergy() const {
        float total = 0.0f;
        for (const auto& b : bodies)
            total += b.kineticEnergy();
        return total;
    }
};

int main() {
    std::cout << "Iteration 1 - basic rigid body test\n\n";

    PhysicsWorld world(Vec2(0.0f, -9.81f));

    // drop a 1kg ball from height 10
    world.addBody(0.0f, 10.0f, 1.0f, 0.5f);

    // dt is 1/60 to simulate 60fps
    const float dt = 1.0f / 60.0f;
    const int totalSteps = 300;

    // comparing simulated KE against what it should be (mgh)
    std::cout << std::left
        << std::setw(10) << "Step"
        << std::setw(18) << "Position Y"
        << std::setw(18) << "Velocity Y"
        << std::setw(20) << "Total KE (Sim)"
        << std::setw(20) << "Expected KE"
        << "\n";
    std::cout << std::string(86, '-') << "\n";

    for (int i = 0; i < totalSteps; ++i) {
        world.step(dt);

        if (i % 30 == 0) {
            float t = (i + 1) * dt; // not actually used but might need later
            float simY = world.bodies[0].position.y;
            float simVY = world.bodies[0].velocity.y;
            float simKE = world.totalKineticEnergy();
            float distDropped = 10.0f - simY;
            // expected KE from conservation of energy: KE = mgh
            float expectedKE = (distDropped > 0.0f) ? 1.0f * 9.81f * distDropped : 0.0f;

            std::cout << std::left
                << std::setw(10) << i + 1
                << std::setw(18) << std::fixed << std::setprecision(5) << simY
                << std::setw(18) << simVY
                << std::setw(20) << simKE
                << std::setw(20) << expectedKE
                << "\n";
        }
    }

    // the simulated KE is slightly higher than expected and keeps growing
    // i think this is because of the euler integration method being unstable
    // going to look into semi-implicit euler for the next iteration
    std::cout << "\nthe simulated KE is growing over time which shouldnt happen\n";
    std::cout << "energy should be conserved (minus any losses) but its increasing\n";
    std::cout << "this is a problem with explicit euler integration - will fix next\n";

    return 0;
}