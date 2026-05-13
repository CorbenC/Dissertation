#include "Renderer.h"
#include <algorithm>

sf::Vector2f toScreen(float x, float y) {
    return sf::Vector2f(WINDOW_W / 2.0f + x * PIXELS_PER_METRE,
        WINDOW_H / 2.0f - y * PIXELS_PER_METRE);
}

Vec2 toWorld(float screenX, float screenY) {
    return Vec2((screenX - WINDOW_W / 2.0f) / PIXELS_PER_METRE,
        -(screenY - WINDOW_H / 2.0f) / PIXELS_PER_METRE);
}

sf::Color speedToColour(float speed, float maxSpeed) {
    float t = std::min(speed / maxSpeed, 1.0f);
    if (t < 0.5f) {
        float s = t * 2.0f;
        return sf::Color(
            (sf::Uint8)(20 + s * 80),
            (sf::Uint8)(100 + s * 80),
            (sf::Uint8)(255 - s * 155)
        );
    }
    else {
        float s = (t - 0.5f) * 2.0f;
        return sf::Color(
            (sf::Uint8)(100 + s * 155),
            (sf::Uint8)(180 - s * 140),
            (sf::Uint8)(100 - s * 80)
        );
    }
}

void drawBody(sf::RenderWindow& window, const RigidBody& body,
    sf::Font& font, bool fontLoaded, bool selected) {
    float r = body.radius * PIXELS_PER_METRE;
    sf::CircleShape circle(r);

    sf::Color col = speedToColour(body.speed());
    circle.setFillColor(col);

    if (selected) {
        circle.setOutlineColor(sf::Color::White);
        circle.setOutlineThickness(3.0f);
    }
    else {
        circle.setOutlineColor(sf::Color(255, 255, 255, 60));
        circle.setOutlineThickness(1.0f);
    }

    sf::Vector2f sp = toScreen(body.position.x, body.position.y);
    circle.setPosition(sp.x - r, sp.y - r);
    window.draw(circle);

    if (fontLoaded && !body.label.empty()) {
        sf::Text lbl;
        lbl.setFont(font);
        lbl.setString(body.label);
        lbl.setCharacterSize(11);
        lbl.setFillColor(sf::Color::White);
        lbl.setPosition(sp.x - 5.0f, sp.y - 7.0f);
        window.draw(lbl);
    }
}