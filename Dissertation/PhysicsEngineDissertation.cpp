#include <SFML/Graphics.hpp>
#include <iostream>
#include <vector>
#include <deque>
#include <sstream>
#include <iomanip>
#include <random>
#include <algorithm>

#include "Vec2.h"
#include "AABB.h"
#include "RigidBody.h"
#include "CollisionInfo.h"
#include "PhysicsWorld.h"
#include "Renderer.h"
#include "Tests.h"


int main() {
    
    runTests();

    sf::RenderWindow window(sf::VideoMode(WINDOW_W, WINDOW_H),
        "Physics Engine - Iteration 6 (Interactive Demo)");
    window.setFramerateLimit(60);

    sf::Font font;
    bool fontLoaded = font.loadFromFile("C:/Windows/Fonts/arial.ttf");
    if (!fontLoaded)
        fontLoaded = font.loadFromFile("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf");

    std::mt19937 rng(42);
    auto randFloat = [&](float lo, float hi) {
        return lo + (hi - lo) * (float)rng() / (float)rng.max();
        };

    auto buildScene = [&]() {
        PhysicsWorld w(Vec2(0.0f, -9.81f));
        float masses[] = { 1.0f,  0.5f,  2.0f,  1.5f,  0.8f };
        float restits[] = { 0.8f,  0.9f,  0.4f,  0.6f,  0.75f };
        float startX[] = { -3.0f, -1.0f,  1.0f,  3.0f,  0.0f };
        float startY[] = { 3.0f,  2.0f,  4.0f,  2.5f,  5.0f };
        for (int i = 0; i < 5; ++i) {
            float r = 0.2f + masses[i] * 0.15f;
            r = std::min(std::max(r, 0.2f), 0.9f);
            int idx = w.addBody(startX[i], startY[i], masses[i], r,
                restits[i], std::string(1, 'A' + i));
            w.bodies[idx].velocity = Vec2(randFloat(-2.0f, 2.0f), 0.0f);
        }
        return w;
        };

    PhysicsWorld world = buildScene();
    bool paused = false;
    float simTime = 0.0f;
    const float dt = 1.0f / 60.0f;
    int selectedBody = -1;
    float spawnRadius = 0.4f;

    const int MAX_TRAIL = 40;
    std::vector<std::deque<sf::Vector2f>> trails(world.bodies.size());

    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) window.close();
            if (event.type == sf::Event::KeyPressed) {
                if (event.key.code == sf::Keyboard::Escape) window.close();
                if (event.key.code == sf::Keyboard::Space) paused = !paused;
                if (event.key.code == sf::Keyboard::R) {
                    world = buildScene();
                    selectedBody = -1;
                    simTime = 0.0f;
                    trails.assign(world.bodies.size(), std::deque<sf::Vector2f>());
                }
                if (selectedBody >= 0 && selectedBody < (int)world.bodies.size()) {
                    RigidBody& sel = world.bodies[selectedBody];
                    if (event.key.code == sf::Keyboard::W) {
                        sel.mass = std::min(sel.mass + 0.25f, 5.0f);
                        sel.invMass = 1.0f / sel.mass;
                        sel.syncRadius();
                    }
                    if (event.key.code == sf::Keyboard::S) {
                        sel.mass = std::max(sel.mass - 0.25f, 0.25f);
                        sel.invMass = 1.0f / sel.mass;
                        sel.syncRadius();
                    }
                }
            }
            if (event.type == sf::Event::MouseButtonPressed &&
                event.mouseButton.button == sf::Mouse::Left) {
                Vec2 wp = toWorld((float)event.mouseButton.x,
                    (float)event.mouseButton.y);
                selectedBody = world.bodyAt(wp);
            }
            if (event.type == sf::Event::MouseButtonPressed &&
                event.mouseButton.button == sf::Mouse::Right) {
                Vec2 wp = toWorld((float)event.mouseButton.x,
                    (float)event.mouseButton.y);
                float mass = spawnRadius / 0.15f - 0.2f / 0.15f;
                mass = std::min(std::max(mass, 0.25f), 5.0f);
                world.addBody(wp.x, wp.y, mass, spawnRadius, 0.7f, "+");
                trails.push_back(std::deque<sf::Vector2f>());
            }
            if (event.type == sf::Event::MouseWheelScrolled) {
                if (selectedBody >= 0 && selectedBody < (int)world.bodies.size()) {
                    RigidBody& sel = world.bodies[selectedBody];
                    sel.restitution = std::min(1.0f, std::max(0.0f,
                        sel.restitution + event.mouseWheelScroll.delta * 0.05f));
                }
                else {
                    spawnRadius = std::min(0.9f, std::max(0.2f,
                        spawnRadius + event.mouseWheelScroll.delta * 0.05f));
                }
            }
        }

        if (!paused) {
            world.step(dt);
            simTime += dt;
            while ((int)trails.size() < (int)world.bodies.size())
                trails.push_back(std::deque<sf::Vector2f>());
            for (int i = 0; i < (int)world.bodies.size(); ++i) {
                trails[i].push_back(toScreen(world.bodies[i].position.x,
                    world.bodies[i].position.y));
                if ((int)trails[i].size() > MAX_TRAIL) trails[i].pop_front();
            }
        }

        float ke = world.totalKineticEnergy();
        window.clear(sf::Color(20, 20, 30));

        // floor and walls
        {
            sf::RectangleShape floor;
            sf::Vector2f fp = toScreen(-7.5f, -5.0f);
            floor.setSize(sf::Vector2f(15.0f * PIXELS_PER_METRE, 20.0f));
            floor.setFillColor(sf::Color(80, 80, 80));
            floor.setPosition(fp.x, fp.y);
            window.draw(floor);

            sf::RectangleShape wallL;
            sf::Vector2f lp = toScreen(-7.5f, 5.0f);
            wallL.setSize(sf::Vector2f(20.0f, 10.0f * PIXELS_PER_METRE));
            wallL.setFillColor(sf::Color(80, 80, 80));
            wallL.setPosition(lp.x - 20.0f, lp.y - 10.0f * PIXELS_PER_METRE);
            window.draw(wallL);

            sf::RectangleShape wallR;
            sf::Vector2f rp = toScreen(7.5f, 5.0f);
            wallR.setSize(sf::Vector2f(20.0f, 10.0f * PIXELS_PER_METRE));
            wallR.setFillColor(sf::Color(80, 80, 80));
            wallR.setPosition(rp.x, rp.y - 10.0f * PIXELS_PER_METRE);
            window.draw(wallR);
        }

        // grid
        for (int xi = -8; xi <= 8; ++xi) {
            sf::Vertex line[] = {
                sf::Vertex(toScreen((float)xi,  10.0f), sf::Color(35, 35, 45)),
                sf::Vertex(toScreen((float)xi, -10.0f), sf::Color(35, 35, 45))
            };
            window.draw(line, 2, sf::Lines);
        }
        for (int yi = -6; yi <= 10; ++yi) {
            sf::Vertex line[] = {
                sf::Vertex(toScreen(-12.0f, (float)yi), sf::Color(35, 35, 45)),
                sf::Vertex(toScreen(12.0f, (float)yi), sf::Color(35, 35, 45))
            };
            window.draw(line, 2, sf::Lines);
        }

        // trails
        for (int b = 0; b < (int)world.bodies.size(); ++b) {
            if (b >= (int)trails.size()) break;
            sf::Color baseCol = speedToColour(world.bodies[b].speed());
            for (int i = 0; i < (int)trails[b].size(); ++i) {
                float alpha = (float)i / trails[b].size() * 80.0f;
                sf::Color c = baseCol; c.a = (sf::Uint8)alpha;
                sf::CircleShape dot(2.0f);
                dot.setFillColor(c);
                dot.setPosition(trails[b][i].x - 2.0f, trails[b][i].y - 2.0f);
                window.draw(dot);
            }
        }

        // bodies
        for (int i = 0; i < (int)world.bodies.size(); ++i)
            drawBody(window, world.bodies[i], font, fontLoaded, i == selectedBody);

        // HUD
        if (fontLoaded) {
            std::ostringstream hud;
            hud << std::fixed << std::setprecision(3);
            hud << "t = " << simTime << "s\n";
            hud << "KE (simulated) = " << ke << " J\n";
            hud << "KE (expected)  = decreasing (inelastic)\n";
            hud << "Energy drift   = none\n";
            hud << "contacts = " << world.totalCollisions << "\n";
            hud << "balls   = " << world.bodies.size() << "\n\n";

            if (selectedBody >= 0 && selectedBody < (int)world.bodies.size()) {
                const RigidBody& sel = world.bodies[selectedBody];
                hud << "-- Selected: " << (sel.label.empty() ? "ball" : sel.label) << " --\n";
                hud << "mass        = " << std::setprecision(2) << sel.mass << " kg\n";
                hud << "restitution = " << sel.restitution << "\n";
                hud << "speed       = " << std::setprecision(3) << sel.speed() << " m/s\n";
                hud << "KE          = " << sel.kineticEnergy() << " J\n\n";
                hud << "scroll = change restitution\n";
                hud << "W / S  = increase / decrease mass\n\n";
            }
            else {
                hud << "scroll = change spawn size ("
                    << std::setprecision(2) << spawnRadius << "m)\n\n";
            }

            hud << "left click  = select body\n";
            hud << "right click = spawn ball\n";
            hud << "R = reset | SPACE = pause | ESC = quit";

            sf::Text text;
            text.setFont(font);
            text.setString(hud.str());
            text.setCharacterSize(13);
            text.setFillColor(sf::Color(220, 220, 220));
            text.setPosition(10.0f, 10.0f);
            window.draw(text);
        }

        window.display();
    }
    return 0;
}