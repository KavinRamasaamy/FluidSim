#include <iostream>
#include <random>
#include <SFML/Graphics.hpp>
#include <cmath>

constexpr float gravityVal = 9.8f;
constexpr float radius = 5.0f;
constexpr int ball_num = 1000;
constexpr float mass = 1.0f;
constexpr float massMult = 1.0f/mass;
constexpr float viscosityCoeff = 0.1f;
constexpr float smoothingRadius = radius * 4;
constexpr float smoothingRadiusSquared = smoothingRadius * smoothingRadius;

const float spikyVal = static_cast<float>(-30 / (std::pow(smoothingRadius, 5) * sf::priv::pi));
const float poly6Val = static_cast<float>(4 / (std::pow(smoothingRadius, 8) * sf::priv::pi));
const float viscosityLaplacianVal = 20.0f / (sf::priv::pi * std::pow(smoothingRadius, 5));

constexpr float intersectionLimitSquared = radius * radius * 4;

constexpr float stiffness = 2000.0f;
constexpr float restDensity = 1.0f;

float deltaTime = 1.0f / 144.0f;
float frameTimer = 0.0f;
int frameCounter = 0;

constexpr sf::Vector2u window_size = {1600, 800};
constexpr auto window_size_f = static_cast<sf::Vector2f>(window_size);

constexpr float cellSize = smoothingRadius;
const int cellColumns = static_cast<int>(std::ceil(window_size_f.x / cellSize));
const int cellRows = static_cast<int>(std::ceil(window_size_f.y / cellSize));

float cellHeight = window_size_f.y/static_cast<float>(cellRows);
float cellWidth = window_size_f.x/static_cast<float>(cellColumns);
int cellsWithinSmoothingRange = 2;

bool is_paused;
bool mousePressed = false;
auto mouseLocation = sf::Vector2i(0, 0);

sf::VertexArray va(sf::PrimitiveType::Triangles, ball_num * 6);
sf::Texture circleTexture(R"(C:\Users\hp\CLionProjects\FluidSim\circle.png)");

struct Ball {
    sf::Vector2f pos;
    sf::Vector2f velocity;
    sf::Vector2f forces;
    sf::Color color;

    float density = 0.0f;
    float heatKelvin = 293.0f;
    float pressure = 0.0f;
};

void gravity(std::vector<Ball>* balls ) {
    for (auto& ball : *balls) {
        ball.forces.y += gravityVal;
    }
}

void boundsCheck(std::vector<Ball>* balls) {
    for (auto& ball : *balls) {
        if (ball.pos.y + radius > window_size_f.y) {
            ball.pos.y = window_size_f.y - radius;
            ball.velocity.y = -ball.velocity.y;
            ball.velocity.y = ball.velocity.y * 0.7f;
        }
        else if (ball.pos.y - radius < 0.0f) {
            ball.pos.y = radius;
            ball.velocity.y = -ball.velocity.y;
            ball.velocity.y = ball.velocity.y * 0.7f;
        }
        if (ball.pos.x + radius > window_size_f.x) {
            ball.pos.x = window_size_f.x - radius;
            ball.velocity.x = -ball.velocity.x;
            ball.velocity.x = ball.velocity.x * 0.7f;
        }
        else if (ball.pos.x - radius < 0.0f) {
            ball.pos.x = radius;
            ball.velocity.x = -ball.velocity.x;
            ball.velocity.x = ball.velocity.x * 0.7f;
        }
    }
}


void ballBatching(std::vector<std::vector<Ball*>>* grid, std::vector<Ball>* balls) {

    // Clear grid
    for (auto& cell : *grid) {
        cell.clear();
    }

    // Assign balls
    for (auto& ball : *balls) {
        const int colIdx = static_cast<int>(ball.pos.x / cellWidth);
        const int rowIdx = static_cast<int>(ball.pos.y / cellHeight);

        if (colIdx >= 0 && colIdx < cellColumns && rowIdx >= 0 && rowIdx < cellRows) {

            const int index = rowIdx * cellColumns + colIdx;
            (*grid)[index].push_back(&ball);
        }
    }
}
void reset(std::vector<Ball>* balls) {
    for (auto& ball : *balls) {
        ball.density = 0.0f;
        ball.forces = {0.0f, 0.0f}; // Reset forces too!
    }
}
void batchedCollision(const std::vector<std::vector<Ball*>>* grid) {

    for (auto& cell : *grid) {
        for (auto* ball : cell) {
            ball->color = sf::Color::White;
        }
    }
    for (int cellIdx = 0; cellIdx < grid->size(); cellIdx++) {
        auto& cell = (*grid)[cellIdx];
        if (cell.empty()) continue;
        for (int i = 0; i < cell.size(); i++) {
            Ball* ball1 = cell[i];
            for (int j = i+1; j < cell.size(); j++) {
                Ball* ball2 = cell[j];
                sf::Vector2f delta = ball1->pos - ball2->pos;
                if ((delta.x * delta.x + delta.y * delta.y) < intersectionLimitSquared) {
                    ball1->color = sf::Color::Red;
                    ball2->color = sf::Color::Red;
                }
            }
        }
        if (cellIdx + 1 < grid->size()) {
            auto& neighbor = (*grid)[cellIdx+1];

            if (!neighbor.empty()) {
                for (const auto ball1 : cell) {
                    for (const auto ball2 : neighbor) {
                        sf::Vector2f delta = ball1->pos - ball2->pos;
                        if ((delta.x * delta.x + delta.y * delta.y) < intersectionLimitSquared) {
                            ball1->color = sf::Color::Red;
                            ball2->color = sf::Color::Red;
                        }
                    }
                }
            }

            if (cellIdx + cellColumns < grid->size()) {

                auto& neighbor = (*grid)[cellIdx + cellColumns];

                if (!neighbor.empty()) {
                    for (const auto ball1 : cell) {
                        for (const auto ball2 : neighbor) {
                            sf::Vector2f delta = ball1->pos - ball2->pos;
                            if ((delta.x * delta.x + delta.y * delta.y) < intersectionLimitSquared) {
                                ball1->color = sf::Color::Red;
                                ball2->color = sf::Color::Red;
                            }
                        }
                    }
                }

                if (cellIdx + cellColumns + 1 < grid->size()) {

                    auto& neighbor = (*grid)[cellIdx + cellColumns + 1];

                    if (!neighbor.empty()) {
                        for (const auto ball1 : cell) {
                            for (const auto ball2 : neighbor) {
                                sf::Vector2f delta = ball1->pos - ball2->pos;
                                if ((delta.x * delta.x + delta.y * delta.y) < intersectionLimitSquared) {
                                    ball1->color = sf::Color::Red;
                                    ball2->color = sf::Color::Red;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
void collisionCalc(Ball* ball1, Ball* ball2) {
    sf::Vector2f delta = ball1->pos - ball2->pos;
    if ((delta.x * delta.x + delta.y * delta.y) < intersectionLimitSquared) {
        ball1->color = sf::Color::Red;
        ball2->color = sf::Color::Red;
    }
}
void batchedCollisionLoop(const std::vector<std::vector<Ball*>>* grid) {
    for (auto& cell : *grid) {
        for (auto* ball : cell) {
            ball->color = sf::Color::White;
        }
    }
    for (int cellIdx = 0; cellIdx < grid->size(); cellIdx++) {
        auto& cell = (*grid)[cellIdx];
        if (cell.empty()) continue;
        for (int i = 0; i < cell.size(); i++) {
            Ball* ball1 = cell[i];
            for (int j = i+1; j < cell.size(); j++) {
                Ball* ball2 = cell[j];
                collisionCalc(ball1, ball2);
            }
        }
        std::vector<int> indexes{cellIdx + 1, cellIdx + cellColumns - 1, cellIdx + cellColumns, cellIdx + cellColumns + 1};
        for (int index : indexes) {
            if (index < grid->size()) {
                auto& neighbor = (*grid)[index];
                if (!neighbor.empty()) {
                    for (const auto ball1 : cell) {
                        for (const auto ball2 : neighbor) {
                            collisionCalc(ball1, ball2);
                        }
                    }
                }
            }
        }
    }
}

void processEvents(sf::Window& window) {
    while (const std::optional event = window.pollEvent())
    {
        if (event->is<sf::Event::Closed>()){
            window.close();
        }
        else if (event->getIf<sf::Event::KeyPressed>()){
            if (event->getIf<sf::Event::KeyPressed>()->code == sf::Keyboard::Key::Escape)
            {
                window.close();
            }
            if (event->getIf<sf::Event::KeyPressed>()->code == sf::Keyboard::Key::Space)
            {
                is_paused = !is_paused;
            }
        }
        mousePressed = sf::Mouse::isButtonPressed(sf::Mouse::Button::Left);
        mouseLocation = sf::Mouse::getPosition(window);

    }
}

void addBall(const sf::Vector2f pos, const sf::Color color, int index) {

    index *= 6;
    float left   = pos.x - radius;
    float right  = pos.x + radius;
    float top    = pos.y - radius;
    float bottom = pos.y + radius;

    const sf::Vector2u texSize = circleTexture.getSize();

    float u1 = 0;
    float v1 = 0;
    auto u2 = static_cast<float>(texSize.x);
    auto v2 = static_cast<float>(texSize.y);

    // triangle 1
    va[index].position = {left,  top};
    va[index].color = color;
    va[index].texCoords = {u1, v1};

    index++; //second point

    va[index].position = {right, top};
    va[index].color = color;
    va[index].texCoords = {u2, v1};

    index++; //third

    va[index].position = {right, bottom};
    va[index].color = color;
    va[index].texCoords = {u2, v2};

    index++; // 2nd triangle

    va[index].position = {left,  top};
    va[index].color = color;
    va[index].texCoords = {u1, v1};

    index++;

    va[index].position = {right, bottom};
    va[index].color = color;
    va[index].texCoords = {u2, v2};

    index++;

    va[index].position = {left,  bottom};
    va[index].color = color;
    va[index].texCoords = {u1, v2};
}


float spikyKernel(const float dist) { //pressure
    const float val = smoothingRadius - dist;
    return spikyVal*val*val;
}
float poly6Kernel(const float dist) { //density
    const float val = smoothingRadiusSquared-dist*dist;
    return poly6Val*val*val*val;
}

sf::Vector2f calculateGradSpiky(sf::Vector2f delta, float dist) {
    const float val = smoothingRadius - dist;
    return (delta / dist)*spikyVal*val*val;
}

float calculateViscosityLaplacian(float r) {
    if (r >= smoothingRadius) return 0.0f;
    return viscosityLaplacianVal * (smoothingRadius - r);
}

void densityCalculation(const std::vector<std::vector<Ball*>>* grid) {
    for (int cellIdx = 0; cellIdx < grid->size(); cellIdx++) {
        auto& cell = (*grid)[cellIdx];
        if (cell.empty()) continue;
        for (int i = 0; i < cell.size(); i++) {
            Ball* ball1 = cell[i];
            for (int j = i+1; j < cell.size(); j++) {
                Ball* ball2 = cell[j];
                const sf::Vector2f delta = ball1->pos - ball2->pos;
                if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) { //todo add zero dist logic
                    continue;
                }

                const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                ball1->density += poly6Kernel(dist);
                ball2->density += poly6Kernel(dist);
            }
        }
        if (cellIdx + 1 < grid->size()) {
            auto& neighbor = (*grid)[cellIdx+1];

            if (!neighbor.empty()) {
                for (const auto ball1 : cell) {
                    for (const auto ball2 : neighbor) {
                        const sf::Vector2f delta = ball1->pos - ball2->pos;
                        if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
                            continue; //todo solve 0 chance
                        }

                        const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                        ball1->density += poly6Kernel(dist);
                        ball2->density += poly6Kernel(dist);
                    }
                }
            }

            if (cellIdx + cellColumns < grid->size()) {

                auto& neighbor = (*grid)[cellIdx+cellColumns];

                if (!neighbor.empty()) {
                    for (const auto ball1 : cell) {
                        for (const auto ball2 : neighbor) {
                            const sf::Vector2f delta = ball1->pos - ball2->pos;
                            if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
                                continue; //todo
                            }

                            const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                            ball1->density += poly6Kernel(dist);
                            ball2->density += poly6Kernel(dist);
                        }
                    }
                }

                if (cellIdx + cellColumns + 1 < grid->size()) {

                    auto& neighbor = (*grid)[cellIdx+1+cellColumns];

                    if (!neighbor.empty()) {
                        for (const auto ball1 : cell) {
                            for (const auto ball2 : neighbor) {
                                const sf::Vector2f delta = ball1->pos - ball2->pos;
                                if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
                                    continue;
                                }

                                const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                                ball1->density += poly6Kernel(dist);
                                ball2->density += poly6Kernel(dist);
                            }
                        }
                    }
                }
            }
        }
    }
}

void pressureCalculation(std::vector<Ball>* balls) {
    for (auto& ball : *balls){
        ball.pressure = stiffness * std::max(0.0f, ball.density - restDensity);
    }
}

void forceCalculation(const std::vector<std::vector<Ball*>>* grid) {
    for (int cellIdx = 0; cellIdx < grid->size(); cellIdx++) {
        auto& cell = (*grid)[cellIdx];
        if (cell.empty()) continue;
        for (int i = 0; i < cell.size(); i++) {
            Ball* ball1 = cell[i];
            for (int j = i+1; j < cell.size(); j++) {
                Ball* ball2 = cell[j];
                const sf::Vector2f delta = ball1->pos - ball2->pos;
                if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
                    continue;
                }

                const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                float sharedPressure = (ball1->pressure + ball2->pressure) / 2.0f;
                sf::Vector2f gradW = calculateGradSpiky(delta, dist);

                float den1 = std::max(ball1->density, restDensity); // Use restDensity as a minimum
                float den2 = std::max(ball2->density, restDensity);
                sf::Vector2f presForce = -1.0f * (sharedPressure / (den1 * den2)) * gradW;

                // --- 2. Viscosity Force ---
                // Formula: mu * m * (Vj - Vi) / rhoj * laplacianW
                sf::Vector2f relVel = ball2->velocity - ball1->velocity;
                float laplaceW = calculateViscosityLaplacian(dist);
                sf::Vector2f viscForce = viscosityCoeff * (relVel / den2) * laplaceW;

                // Sum and apply (Acceleration = Force / Mass. Assuming Mass = 1 for now)
                sf::Vector2f totalForce = presForce + viscForce;

                ball1->forces += totalForce;
                ball2->forces -= totalForce;
            }
        }
        if (cellIdx + 1 < grid->size()) {
            auto& neighbor = (*grid)[cellIdx+1];

            if (!neighbor.empty()) {
                for (auto ball1 : cell) {
                    for (const auto ball2 : neighbor) {
                        const sf::Vector2f delta = ball1->pos - ball2->pos;
                        if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
                            continue;
                        }

                        const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                        float sharedPressure = (ball1->pressure + ball2->pressure) / 2.0f;
                        sf::Vector2f gradW = calculateGradSpiky(delta, dist);

                        float den1 = std::max(ball1->density, restDensity);
                        float den2 = std::max(ball2->density, restDensity);
                        sf::Vector2f presForce = -1.0f * (sharedPressure / (den1 * den2)) * gradW;

                        // --- 2. Viscosity Force ---
                        // Formula: mu * m * (Vj - Vi) / rhoj * laplacianW
                        sf::Vector2f relVel = ball2->velocity - ball1->velocity;
                        float laplaceW = calculateViscosityLaplacian(dist);
                        sf::Vector2f viscForce = viscosityCoeff * (relVel / den2) * laplaceW;

                        // Sum and apply (Acceleration = Force / Mass. Assuming Mass = 1 for now)
                        sf::Vector2f totalForce = presForce + viscForce;

                        ball1->forces += totalForce;
                        ball2->forces -= totalForce;
                    }
                }
            }

            if (cellIdx + cellColumns < grid->size()) {

                auto& neighbor = (*grid)[cellIdx + cellColumns];

                if (!neighbor.empty()) {
                    for (const auto ball1 : cell) {
                        for (const auto ball2 : neighbor) {
                            const sf::Vector2f delta = ball1->pos - ball2->pos;
                            if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
                                continue;
                            }

                            const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);
                            float sharedPressure = (ball1->pressure + ball2->pressure) / 2.0f;
                            sf::Vector2f gradW = calculateGradSpiky(delta, dist);

                            float den1 = std::max(ball1->density, restDensity);
                            float den2 = std::max(ball2->density, restDensity);
                            sf::Vector2f presForce = -1.0f * (sharedPressure / (den1 * den2)) * gradW;

                            // --- 2. Viscosity Force ---
                            // Formula: mu * m * (Vj - Vi) / rhoj * laplacianW
                            sf::Vector2f relVel = ball2->velocity - ball1->velocity;
                            float laplaceW = calculateViscosityLaplacian(dist);
                            sf::Vector2f viscForce = viscosityCoeff * (relVel / den2) * laplaceW;

                            // Sum and apply (Acceleration = Force / Mass. Assuming Mass = 1 for now)
                            sf::Vector2f totalForce = presForce + viscForce;

                            ball1->forces += totalForce;
                            ball2->forces -= totalForce;
                        }
                    }
                }

                if (cellIdx + cellColumns + 1 < grid->size()) {

                    auto& neighbor = (*grid)[cellIdx + cellColumns + 1];

                    if (!neighbor.empty()) {
                        for (const auto ball1 : cell) {
                            for (const auto ball2 : neighbor) {
                                const sf::Vector2f delta = ball1->pos - ball2->pos;
                                if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
                                    continue;
                                }

                                const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                                float sharedPressure = (ball1->pressure + ball2->pressure) / 2.0f;
                                sf::Vector2f gradW = calculateGradSpiky(delta, dist);

                                float den1 = std::max(ball1->density, restDensity);
                                float den2 = std::max(ball2->density, restDensity);
                                sf::Vector2f presForce = -1.0f * (sharedPressure / (den1 * den2)) * gradW;

                                // --- 2. Viscosity Force ---
                                // Formula: mu * m * (Vj - Vi) / rhoj * laplacianW
                                sf::Vector2f relVel = ball2->velocity - ball1->velocity;
                                float laplaceW = calculateViscosityLaplacian(dist);
                                sf::Vector2f viscForce = viscosityCoeff * (relVel / den2) * laplaceW;

                                // Sum and apply (Acceleration = Force / Mass. Assuming Mass = 1 for now)
                                sf::Vector2f totalForce = presForce + viscForce;

                                ball1->forces += totalForce;
                                ball2->forces -= totalForce;
                            }
                        }
                    }
                }
            }
        }
    }
}
void densityCalc(Ball* ball1, Ball* ball2) {
    const sf::Vector2f delta = ball1->pos - ball2->pos;
    if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) { //todo add zero dist logic
        return;
    }

    const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

    ball1->density += poly6Kernel(dist);
    ball2->density += poly6Kernel(dist);
}
void forceCalc(Ball* ball1, Ball* ball2) {
    const sf::Vector2f delta = ball1->pos - ball2->pos;
    if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) {
        return;
    }

    const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

    float sharedPressure = (ball1->pressure + ball2->pressure) / 2.0f;
    sf::Vector2f gradW = calculateGradSpiky(delta, dist);

    float den1 = std::max(ball1->density, restDensity); // Use restDensity as a minimum
    float den2 = std::max(ball2->density, restDensity);
    sf::Vector2f presForce = -1.0f * (sharedPressure / (den1 * den2)) * gradW;

    // --- 2. Viscosity Force ---
    // Formula: mu * m * (Vj - Vi) / rhoj * laplacianW
    sf::Vector2f relVel = ball2->velocity - ball1->velocity;
    float laplaceW = calculateViscosityLaplacian(dist);
    sf::Vector2f viscForce = viscosityCoeff * (relVel / den2) * laplaceW;

    // Sum and apply (Acceleration = Force / Mass. Assuming Mass = 1 for now)
    sf::Vector2f totalForce = presForce + viscForce;

    ball1->forces += totalForce;
    ball2->forces -= totalForce;
}


int main(){
    auto window = sf::RenderWindow(sf::VideoMode({window_size.x, window_size.y}), "CMake SFML Project");
    std::vector<Ball> balls;
    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<float> xpos(100.f, window_size_f.x - 100.f);
    std::uniform_real_distribution<float> ypos(100.f, window_size_f.y / 2.f);

    sf::Font font;
    if (!font.openFromFile(R"(C:\Coding\cmake-sfml-project-master\data\arial.ttf)")) {
        std::cerr << "Failed to load font\n";
    }

    sf::Text fpsText(font);
    fpsText.setCharacterSize(16);
    fpsText.setFillColor(sf::Color::White);
    fpsText.setPosition({10.f, 10.f});
    sf::Clock clock;
    float fps = 0.f;

    for (int i = 0; i < ball_num; ++i) {
        balls.push_back(Ball{{xpos(rng), ypos(rng)},});
    }
    //Grid
    std::vector<std::vector<Ball*>> grid(std::vector<std::vector<Ball*>>(cellColumns*cellRows)) ;
    std::vector<std::vector<Ball*>>* gridP= &grid;

    while (window.isOpen()){

        processEvents(window);
        if (is_paused) {
            clock.restart();
            continue;
        }
        reset(&balls);

        //group them
        ballBatching(gridP, &balls);

        // Repulsion force
        //batchedRepulsion(gridP);

        //Density
        densityCalculation(gridP);

        //Pressure
        pressureCalculation(&balls);

        //Gravity
        gravity(&balls);

        //Force
        forceCalculation(gridP);

        // if(mousePressed) {
        //     mousePull(&balls);
        // }

        //Collision
        boundsCheck(&balls);

        batchedCollision(gridP);

        for (auto& ball : balls) {
            ball.velocity += ball.forces * massMult * deltaTime;
            ball.velocity = ball.velocity * 0.994f;
            ball.pos += ball.velocity;
        }

        window.clear();

        for (int i = 0; i < balls.size(); ++i) {
            addBall(balls[i].pos, balls[i].color, i);
        }

        sf::RenderStates states;
        states.texture = &circleTexture;

        window.draw(va, states);

        deltaTime = clock.restart().asSeconds();
        frameTimer += deltaTime;
        frameCounter++;
        if (frameTimer > 0.1) {
            fps = static_cast<float>(frameCounter) / frameTimer;
            frameCounter = 0;
            frameTimer = 0;
            fpsText.setString("FPS: " + std::to_string(static_cast<int>(fps)));
        }

        window.draw(fpsText);

        window.display();
    }
}

