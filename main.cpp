#include <iostream>
#include <random>
#include <SFML/Graphics.hpp>
#include <cmath>
#include <algorithm>
#include <execution>

constexpr float gravityVal = 100.0f;
constexpr float pi = 3.14159f;
constexpr float radius = 1.0f;
constexpr int ball_num = 100000;
constexpr float mass = 1.0f;
constexpr float massMult = 1.0f/mass;
constexpr float viscosityCoeff = 0.3f;
constexpr float smoothingRadius = radius * 10;
constexpr float smoothingRadiusSquared = smoothingRadius * smoothingRadius;
constexpr float intersectionLimitSquared = radius * radius * 4;

const float spikyVal = static_cast<float>(-30 / (std::pow(smoothingRadius, 5) * pi));
const float poly6Val = static_cast<float>(4 / (std::pow(smoothingRadius, 8) * pi));
const float viscosityLaplacianVal = static_cast<float>(20.0f / (pi * std::pow(smoothingRadius, 5)));

constexpr float stiffness = 40000.0f;
constexpr float restDensity = 0.001f;

float deltaTime = 1.0f / 144.0f;
float timeStep = 0.0005f;
float frameTimer = 0.0f;
int frameCounter = 0;

constexpr sf::Vector2u window_size = {1600, 800};
constexpr auto window_size_f = static_cast<sf::Vector2f>(window_size);

constexpr float cellSize = smoothingRadius;

const int cellColumns = static_cast<int>(std::ceil(window_size_f.x / cellSize));
const int cellRows = static_cast<int>(std::ceil(window_size_f.y / cellSize));
const int cellNum = cellRows * cellColumns;
const int neighbors[4] = {1, cellColumns - 1, cellColumns, cellColumns + 1};

float cellHeight = window_size_f.y/static_cast<float>(cellRows);
float cellWidth = window_size_f.x/static_cast<float>(cellColumns);

sf::VertexArray va(sf::PrimitiveType::Triangles, ball_num * 6);
sf::Texture circleTexture(R"(C:\Users\hp\CLionProjects\FluidSim\circle.png)");

sf::Vector2i mousePos;
bool mousePressed = false;

struct SpatialPair {
    uint32_t ballIdx;
    uint32_t cellIdx;
};

std::vector<SpatialPair> spatialPairs(ball_num);
std::vector<int> ballToGrid(ball_num);
std::vector<uint32_t> cellPos(cellNum * 2, 0xFFFFFFFF);

struct ParticleData {
    std::vector<sf::Vector2f> pos;
    std::vector<sf::Vector2f> velocity;
    std::vector<sf::Vector2f> forces;
    std::vector<float> density;
    std::vector<float> pressure;
    std::vector<sf::Color> color;

    void resize(int n) {
        pos.resize(n);
        velocity.resize(n);
        forces.resize(n);
        density.resize(n);
        pressure.resize(n);
        color.resize(n);
    }
};


void reorderParticles(ParticleData& pd) {

    static ParticleData temp;
    if (temp.pos.size() != ball_num) temp.resize(ball_num);

    for (int i = 0; i < ball_num; i++) {
        uint32_t oldIdx = spatialPairs[i].ballIdx;

        temp.pos[i] = pd.pos[oldIdx];
        temp.velocity[i] = pd.velocity[oldIdx];
        temp.color[i] = pd.color[oldIdx];
    }

    pd.pos.swap(temp.pos);
    pd.velocity.swap(temp.velocity);
    pd.color.swap(temp.color);
}

void ballBatching(ParticleData& data, const std::vector<int>& indices) {
    std::fill(std::execution::par, cellPos.begin(), cellPos.end(), 0xFFFFFFFF);

    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int i) {

        int colIdx = static_cast<int>(data.pos[i].x / cellWidth);
        int rowIdx = static_cast<int>(data.pos[i].y / cellHeight);

        colIdx = std::clamp(colIdx, 0, cellColumns - 1);
        rowIdx = std::clamp(rowIdx, 0, cellRows - 1);

        const uint32_t index = rowIdx * cellColumns + colIdx;
        spatialPairs[i] = { static_cast<uint32_t>(i), index };
    });

    std::sort(std::execution::par, spatialPairs.begin(), spatialPairs.end(), [](SpatialPair& a, SpatialPair& b) {
        return a.cellIdx < b.cellIdx;
    });
    
    for (int i = 0; i < ball_num; i++) {
        uint32_t cellIdx = spatialPairs[i].cellIdx;
        ballToGrid[i] = cellIdx;

        if (cellPos[2*cellIdx] != 0xFFFFFFFF) {
            cellPos[2*cellIdx+1] += 1;
        }
        else {
            cellPos[2*cellIdx] = i;
            cellPos[2*cellIdx+1] = 1;
        }
    }

    reorderParticles(data);
    // CellPos 2i = start ball, 2i + 1 = end ball
}

void collisionCalc(ParticleData& pd, int& index, int& index2) {
    sf::Vector2f delta = {pd.pos[index].x - pd.pos[index2].x, pd.pos[index].y - pd.pos[index2].y};
    if ((delta.x * delta.x + delta.y * delta.y) < intersectionLimitSquared) {
        pd.color[index] = sf::Color::Red;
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
                //todo
            }
        }
        mousePressed = sf::Mouse::isButtonPressed(sf::Mouse::Button::Left);
        if (mousePressed) {
            mousePos = sf::Mouse::getPosition(window);
        }
    }
}

void drawSetup(){
    const sf::Vector2u texSize = circleTexture.getSize();

    float u1 = 0;
    float v1 = 0;
    auto u2 = static_cast<float>(texSize.x);
    auto v2 = static_cast<float>(texSize.y);

    for (int i = 0; i < ball_num; i++) {

        int index = 6 * i;

        va[index].texCoords = {u1, v1};

        index++; //second point

        va[index].texCoords = {u2, v1};

        index++; //third

        va[index].texCoords = {u2, v2};

        index++; // 2nd triangle

        va[index].texCoords = {u1, v1};

        index++;

        va[index].texCoords = {u2, v2};

        index++;

        va[index].texCoords = {u1, v2};
    }
}

void addBall(const sf::Vector2f pos, const sf::Color color, int index) {
    index *= 6;
    float left = pos.x - radius;
    float right = pos.x + radius;
    float top = pos.y - radius;
    float bottom = pos.y + radius;

    // triangle 1
    va[index].position = {left,  top};
    va[index].color = color;

    index++; //second point

    va[index].position = {right, top};
    va[index].color = color;

    index++; //third

    va[index].position = {right, bottom};
    va[index].color = color;

    index++; // 2nd triangle

    va[index].position = {left,  top};
    va[index].color = color;

    index++;

    va[index].position = {right, bottom};
    va[index].color = color;

    index++;

    va[index].position = {left,  bottom};
    va[index].color = color;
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

void densityCalc(ParticleData& pd, int& index, int& index2) {
    const sf::Vector2f delta = {pd.pos[index].x -pd.pos[index2].x, pd.pos[index].y -pd.pos[index2].y};
    if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared) {
        return;
    }

    const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

    pd.density[index] += poly6Kernel(dist);
}

void densityCalculationLoop(ParticleData& data, std::vector<int>& indices) {
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int& i) {

        int myCellIdx = ballToGrid[i];

        int neighborOffsets[9] = {
            0, -1, 1, -cellColumns, cellColumns,
            -cellColumns - 1, -cellColumns + 1,
            cellColumns - 1, cellColumns + 1
        };

        int currentX = myCellIdx % cellColumns;

        for (int offset : neighborOffsets) {
            int nIdx = myCellIdx + offset;

            if (nIdx < 0 || nIdx >= cellNum) continue;

            int neighborX = nIdx % cellColumns;
            if (std::abs(neighborX - currentX) > 1) continue;

            int start = cellPos[nIdx * 2];
            if (start == 0xFFFFFFFF) continue;
            int count = cellPos[nIdx * 2 + 1];

            for (int j = start; j < start + count; j++) {

                if (i == j) continue;

                densityCalc(data, i, j);
            }
        }
    });
}

void pressureCalculation(ParticleData& pd, std::vector<int>& indices) {
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int& i) {
        pd.pressure[i] = stiffness * (pd.density[i] - restDensity);
    });
}

void forceCalc(ParticleData& pd, int& index, int& index2) {
    sf::Vector2f delta = {pd.pos[index].x - pd.pos[index2].x, pd.pos[index].y - pd.pos[index2].y};
    float distSq = delta.x * delta.x + delta.y * delta.y;

    if (distSq > smoothingRadiusSquared) return;


    if (distSq == 0.0f) {
        if (index > index2) {
            delta = {0.01f, 0.01f};
        } else {
            delta = {-0.01f, -0.01f};
        }
        distSq = delta.x * delta.x + delta.y * delta.y;
    }

    const float dist = std::sqrt(distSq);

    float sharedPressure = (pd.pressure[index] + pd.pressure[index2]) / 2.0f;
    sf::Vector2f gradW = calculateGradSpiky(delta, dist);

    float den1 = std::max(pd.density[index], restDensity);
    float den2 = std::max(pd.density[index2], restDensity);
    sf::Vector2f presForce = -1.0f * (sharedPressure / (den1 * den2)) * gradW;

    sf::Vector2f relVel = pd.velocity[index] - pd.velocity[index2];
    float laplaceW = calculateViscosityLaplacian(dist);
    sf::Vector2f viscForce = viscosityCoeff * (relVel / den2) * laplaceW;

    sf::Vector2f totalForce = presForce + viscForce;

    pd.forces[index] += totalForce;
}

void forceCalculationLoop(ParticleData& pd, std::vector<int>& indices) {
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int& i) {

        pd.color[i] = sf::Color::White;

        int myCellIdx = ballToGrid[i];

        int neighborOffsets[9] = {
            0, -1, 1, -cellColumns, cellColumns,
            -cellColumns - 1, -cellColumns + 1,
            cellColumns - 1, cellColumns + 1
        };

        int currentX = myCellIdx % cellColumns;

        for (int offset : neighborOffsets) {
            int nIdx = myCellIdx + offset;

            if (nIdx < 0 || nIdx >= cellNum) continue;

            int neighborX = nIdx % cellColumns;
            if (std::abs(neighborX - currentX) > 1) continue;

            int start = cellPos[nIdx * 2];
            if (start == 0xFFFFFFFF) continue;
            int count = cellPos[nIdx * 2 + 1];

            for (int j = start; j < start + count; j++) {

                if (i == j) continue;

                forceCalc(pd, i, j);
                collisionCalc(pd, i, j);
            }
        }
    });
}

// void mousePull(std::vector<Ball>* Balls) {
//     sf::Vector2f mousePosF(static_cast<float>(mousePos.x), static_cast<float>(mousePos.y));
//
//     int colIdx = static_cast<int>(mousePosF.x / cellWidth);
//     int rowIdx = static_cast<int>(mousePosF.y / cellHeight);
//
//     if (colIdx < 0 || colIdx >= cellColumns || rowIdx < 0 || rowIdx >= cellRows) return;
//
//     float pullRadius = smoothingRadius * 5.0f;
//     float pullRadiusSq = pullRadius * pullRadius;
//     int cellsWithinMouse = static_cast<int>(pullRadius / cellSize) + 1;
//
//     for (int i = rowIdx - cellsWithinMouse; i <= rowIdx + cellsWithinMouse; i++) {
//         if (i < 0 || i >= cellRows) continue;
//
//         for (int j = colIdx - cellsWithinMouse; j <= colIdx + cellsWithinMouse; j++) {
//             if (j < 0 || j >= cellColumns) continue;
//
//             int nIdx = i * cellColumns + j;
//
//             int start = cellPos[nIdx * 2];
//             if (start == 0xFFFFFFFF) continue;
//             int count = cellPos[nIdx * 2 + 1];
//
//             for (int k = start; k < start + count; k++) {
//                 Ball& ball = (*Balls)[k];
//
//                 sf::Vector2f delta = {
//                     mousePosF.x - ball.pos.x,
//                     mousePosF.y - ball.pos.y
//                 };
//
//                 float distSq = delta.x * delta.x + delta.y * delta.y;
//
//                 if (distSq > 0.0001f && distSq < pullRadiusSq) {
//                     float dist = std::sqrt(distSq);
//                     sf::Vector2f dir = delta / dist;
//
//                     float pullStrength = 5000.0f * (1.0f - (dist / pullRadius));
//
//                     ball.forces += dir * pullStrength;
//                 }
//             }
//         }
//     }
// }

void integrateAndReset(ParticleData& pd, std::vector<int>& indices) {
    const float selfDensity = mass * poly6Kernel(0.0f);
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int& i) {

        pd.forces[i].y += gravityVal;

        pd.velocity[i] += pd.forces[i] * massMult * timeStep;
        pd.velocity[i] *= 0.9999f;
        pd.pos[i] += pd.velocity[i] * timeStep;

        if (pd.pos[i].y + radius > window_size_f.y) {
            pd.pos[i].y = window_size_f.y - radius;
            pd.velocity[i].y = -pd.velocity[i].y;
            pd.velocity[i].y = pd.velocity[i].y * 0.5f;
        }
        else if (pd.pos[i].y - radius < 0.0f) {
            pd.pos[i].y = radius;
            pd.velocity[i].y = -pd.velocity[i].y;
            pd.velocity[i].y = pd.velocity[i].y * 0.5f;
        }
        if (pd.pos[i].x + radius > window_size_f.x) {
            pd.pos[i].x = window_size_f.x - radius;
            pd.velocity[i].x = -pd.velocity[i].x;
            pd.velocity[i].x = pd.velocity[i].x * 0.5f;
        }
        else if (pd.pos[i].x - radius < 0.0f) {
            pd.pos[i].x = radius;
            pd.velocity[i].x = -pd.velocity[i].x;
            pd.velocity[i].x = pd.velocity[i].x * 0.5f;
        }

        pd.density[i] = selfDensity;
        pd.forces[i] = {0.0f, 0.0f};
    });
}

int main(){
    auto window = sf::RenderWindow(sf::VideoMode({window_size.x, window_size.y}), "CMake SFML Project");

    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<float> xpos(500.f, window_size_f.x - 100.f);
    std::uniform_real_distribution<float> ypos(1, window_size_f.y/2);

    ParticleData particles;
    particles.resize(ball_num);
    std::vector<int> indices;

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
        particles.pos[i] = {xpos(rng), ypos(rng)};
        particles.velocity[i] ={0,0};
        particles.density[i] = 0;
        particles.forces[i]={0,0};
        particles.color[i] = sf::Color::White;
        particles.pressure[i] = 0;
        indices.push_back(i);
    }

    drawSetup();

    while (window.isOpen()){

        processEvents(window);

        //group them
        ballBatching(particles, indices);

        //Density
        densityCalculationLoop(particles, indices);

        // if (mousePressed) {
        //     mousePull(&balls);
        // }

        //Pressure
        pressureCalculation(particles, indices);

        //Force
        forceCalculationLoop(particles, indices);

        integrateAndReset(particles, indices);

        window.clear();

        for (int i = 0; i < ball_num; i++) {
            addBall(particles.pos[i], particles.color[i], i);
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

