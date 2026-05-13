#pragma once
#include <SFML/Graphics.hpp>
#include "RigidBody.h"
#include "Vec2.h"

const int WINDOW_W = 800;
const int WINDOW_H = 600;
const float PIXELS_PER_METRE = 50.0f;

sf::Vector2f toScreen(float x, float y);
Vec2 toWorld(float screenX, float screenY);
sf::Color speedToColour(float speed, float maxSpeed = 10.0f);
void drawBody(sf::RenderWindow& window, const RigidBody& body,
    sf::Font& font, bool fontLoaded, bool selected);