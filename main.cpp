#include <iostream>
#include <random>
#include <SFML/Graphics.hpp>
#include <cmath>
#include <algorithm>
#include <execution>

constexpr float gravityVal = 100.0f;
constexpr float pi = 3.14159f;
constexpr float radius = 2.0f;
constexpr float mass = 1.0f;
constexpr float massMult = 1.0f/mass;
constexpr float viscosityCoeff = 0.02f;
constexpr float smoothingRadius = radius * 10;
constexpr float smoothingRadiusSquared = smoothingRadius * smoothingRadius;
constexpr float intersectionLimitSquared = radius * radius * 4;
constexpr float gradientRate = 200;

const float spikyVal = static_cast<float>(-30 / (std::pow(smoothingRadius, 5) * pi));
const float nearSpikyVal = static_cast<float>(-45.0f / (std::pow(smoothingRadius, 6) * pi));
const float poly6Val = static_cast<float>(4 / (std::pow(smoothingRadius, 8) * pi));
const float viscosityLaplacianVal = static_cast<float>(20.0f / (pi * std::pow(smoothingRadius, 5)));

constexpr float stiffness = 800.0f;
constexpr float nearStiffness = 500.0f;
constexpr float restDensity = 0.002f;
constexpr float xsphStrength = 0.005f;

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

constexpr int fluidParticlesNum = 10000;
constexpr int wallXNum = (window_size_f.x - 2 * radius) / radius*2;
constexpr int wallYNum = (window_size_f.y - 2 * radius) / radius*2;
constexpr int wallParticlesNum = wallXNum * 2 + wallYNum * 2;
constexpr int particlesNum = fluidParticlesNum + wallParticlesNum;

sf::VertexArray va(sf::PrimitiveType::Triangles, particlesNum * 6);
sf::Texture circleTexture(R"(C:\Users\hp\CLionProjects\FluidSim\circle.png)");

sf::Vector2i mousePos;
bool mousePressed = false;

struct SpatialPair {
    uint32_t ballIdx;
    uint32_t cellIdx;
};

std::vector<SpatialPair> spatialPairs(particlesNum);
std::vector<int> ballToGrid(particlesNum);
std::vector<uint32_t> cellPos(cellNum * 2, 0xFFFFFFFF);

struct ParticleData {
    std::vector<float> posX, posY;

    std::vector<float> velX, velY;

    std::vector<float> xsphX, xsphY;

    std::vector<float> forceX, forceY;

    std::vector<float> density;
    std::vector<float> pressure;

    std::vector<float> nearDensity;
    std::vector<float> nearPressure;

    std::vector<sf::Color> color;

    std::vector<bool> isGhost;

    void resize(int n) {
        posX.resize(n);
        posY.resize(n);

        velX.resize(n);
        velY.resize(n);

        xsphX.resize(n);
        xsphY.resize(n);

        forceX.resize(n);
        forceY.resize(n);

        density.resize(n);
        pressure.resize(n);

        nearDensity.resize(n);
        nearPressure.resize(n);

        color.resize(n);
        isGhost.resize(n);
    }
};

sf::Color heatMap(float t)
{
    t = std::clamp(t, 0.0f, 1.0f);

    if (t < 0.25f)
        return sf::Color(0, static_cast<int>(255 * (t * 4)), 255);

    if (t < 0.5f)
        return sf::Color(
            0,
            255,
            static_cast<int>(255 * (1.0f - (t - 0.25f) * 4))
        );

    if (t < 0.75f)
        return sf::Color(
            static_cast<int>((t - 0.5f) * 4 * 255),
            255,
            0
        );

    return sf::Color(
        255,
        static_cast<int>(255 * (1.0f - (t - 0.75f) * 4)),
        0
    );
}

static ParticleData temp;

void ballBatching(ParticleData& pd, std::vector<int>& indices) {
    // Clear grid
    std::fill(std::execution::par, cellPos.begin(), cellPos.end(), 0xFFFFFFFF);


    // Assign balls
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int i) {

        int colIdx = static_cast<int>(pd.posX[i] / cellWidth);
        int rowIdx = static_cast<int>(pd.posY[i] / cellHeight);

        colIdx = std::clamp(colIdx, 0, cellColumns - 1);
        rowIdx = std::clamp(rowIdx, 0, cellRows - 1);

        const uint32_t index = rowIdx * cellColumns + colIdx;
        spatialPairs[i] = { static_cast<uint32_t>(i), index };
    });

    std::sort(std::execution::par, spatialPairs.begin(), spatialPairs.end(), [](const SpatialPair& a, const SpatialPair& b) {
        return a.cellIdx < b.cellIdx;
    });

    for (int i = 0; i < particlesNum; i++) {
        uint32_t cellIdx = spatialPairs[i].cellIdx;
        if (cellPos[2*cellIdx] != 0xFFFFFFFF) {
            cellPos[2*cellIdx+1] += 1;
        }
        else {
            cellPos[2*cellIdx] = i;
            cellPos[2*cellIdx+1] = 1;
        }
    }

    if (temp.posX.size() != particlesNum)
        temp.resize(particlesNum);

    for (int i = 0; i < particlesNum; i++) {
        int oldIdx = spatialPairs[i].ballIdx;
        temp.posX[i] = pd.posX[oldIdx];
        temp.posY[i] = pd.posY[oldIdx];

        temp.velX[i] = pd.velX[oldIdx];
        temp.velY[i] = pd.velY[oldIdx];

        temp.isGhost[i] = pd.isGhost[oldIdx];
        temp.color[i] = pd.color[oldIdx];

        ballToGrid[i] = spatialPairs[i].cellIdx;
    }

    pd.posX.swap(temp.posX);
    pd.posY.swap(temp.posY);

    pd.velX.swap(temp.velX);
    pd.velY.swap(temp.velY);

    pd.color.swap(temp.color);
    pd.isGhost.swap(temp.isGhost);
}

// void collisionCalc(ParticleData& pd, int i, int j) {
//     float dx = pd.posX[i] - pd.posX[j];
//     float dy = pd.posY[i] - pd.posY[j];
//     if (dx * dx + dy * dy < intersectionLimitSquared) {
//         pd.color[i] = sf::Color::Red;
//     }
// }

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

void addBall(const sf::Vector2f pos, const sf::Color color, int index) {
    index *= 6;
    float left = pos.x - radius;
    float right = pos.x + radius;
    float top = pos.y - radius;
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

sf::Vector2f calculateGradNearSpiky(sf::Vector2f delta, float dist) {
    if (dist < 1e-6f) return {0.f, 0.f};

    float overlap = smoothingRadius - dist;
    float gradientMagnitude = nearSpikyVal * overlap * overlap;

    return (delta / dist) * gradientMagnitude;
}

float poly6Kernel(const float dist) { //density
    const float val = smoothingRadiusSquared-dist*dist;
    return poly6Val*val*val*val;
}

sf::Vector2f calculateGradSpiky(sf::Vector2f delta, float dist) {
    if (dist < 1e-6f) return {0.f, 0.f};

    const float val = smoothingRadius - dist;
    return (delta / dist)*spikyVal*val*val;
}

float calculateViscosityLaplacian(float r) {
    if (r >= smoothingRadius) return 0.0f;
    return viscosityLaplacianVal * (smoothingRadius - r);
}

void densityCalc(ParticleData& pd, int i, int j) {
    float dx = pd.posX[i] - pd.posX[j];
    float dy = pd.posY[i] - pd.posY[j];
    if (dx * dx + dy * dy > smoothingRadiusSquared) {
        return;
    }

    const float dist = std::sqrt(dx * dx + dy * dy);

    pd.density[i] += mass * poly6Kernel(dist);

    float overlap = smoothingRadius - dist;
    pd.nearDensity[i] += mass * (overlap * overlap * overlap);
}

void densityCalculationLoop(ParticleData& pd, std::vector<int>& indices) {
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int i) {

        // Find which cell THIS ball is in
        int myCellIdx = ballToGrid[i];

        // We must check our own cell (0) AND the 8 surrounding neighbors
        const int neighborOffsets[9] = {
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

                densityCalc(pd, i, j);
            }
        }
    });
}

void pressureCalculation(ParticleData& pd, std::vector<int>& indices) {
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int i) {
        pd.pressure[i] =std::max(0.0f, stiffness * (pd.density[i] - restDensity));
        pd.nearPressure[i] = nearStiffness * pd.nearDensity[i];
    });
}

void forceCalc(ParticleData& pd, int i, int j) {
    float dx = pd.posX[i] - pd.posX[j];
    float dy = pd.posY[i] - pd.posY[j];

    if (dx * dx + dy * dy > smoothingRadiusSquared) return;


    if (dx * dx + dy * dy == 0.0f) {
        if (i > j) {
            dx = 0.1;
            dy = 0.1;
        } else {
            dx = -0.1;
            dy = -0.1;
        }
    }

    const float dist = std::sqrt(dx * dx + dy * dy);

    float sharedNearPressure = (pd.nearPressure[i] + pd.nearPressure[j]) / 2.0f;
    sf::Vector2f nearForce = -mass * sharedNearPressure * calculateGradNearSpiky({dx, dy}, dist);

    float sharedPressure = (pd.pressure[i] + pd.pressure[j]) / 2.0f;
    sf::Vector2f gradW = calculateGradSpiky({dx, dy}, dist);

    float den1 = std::max(pd.density[i], restDensity);
    float den2 = std::max(pd.density[j], restDensity);
    sf::Vector2f presForce = -mass * (sharedPressure / (den1 * den2)) * gradW;

    sf::Vector2f relVel = {pd.velX[j] - pd.velX[i], pd.velY[j] - pd.velY[i]};

    if (!pd.isGhost[i]) {
        float xsphWeight = poly6Kernel(dist);

        pd.xsphX[i] += xsphStrength * relVel.x * xsphWeight / den2;
        pd.xsphY[i] += xsphStrength * relVel.y * xsphWeight / den2;
    }

    float laplaceW = calculateViscosityLaplacian(dist);

    sf::Vector2f viscForce = mass * viscosityCoeff * (relVel / den2) * laplaceW;

    sf::Vector2f totalForce = presForce + nearForce + viscForce;

    if (!pd.isGhost[i]) {
        pd.forceX[i] += totalForce.x;
        pd.forceY[i] += totalForce.y;
    }
}

void forceCalculationLoop(ParticleData& pd, std::vector<int>& indices) {
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int i) {

        int myCellIdx = ballToGrid[i];

        const int neighborOffsets[9] = {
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
                //collisionCalc(pd, i, j);
            }
        }
    });
}

void mousePull(ParticleData& pd, std::vector<int>& indices) {
    sf::Vector2f mousePosF(static_cast<float>(mousePos.x), static_cast<float>(mousePos.y));

    int colIdx = static_cast<int>(mousePosF.x / cellWidth);
    int rowIdx = static_cast<int>(mousePosF.y / cellHeight);

    if (colIdx < 0 || colIdx >= cellColumns || rowIdx < 0 || rowIdx >= cellRows) return;

    float pullRadius = smoothingRadius * 5.0f;
    float pullRadiusSq = pullRadius * pullRadius;
    int cellsWithinMouse = static_cast<int>(pullRadius / cellSize) + 1;

    for (int i = rowIdx - cellsWithinMouse; i <= rowIdx + cellsWithinMouse; i++) {
        if (i < 0 || i >= cellRows) continue;

        for (int j = colIdx - cellsWithinMouse; j <= colIdx + cellsWithinMouse; j++) {
            if (j < 0 || j >= cellColumns) continue;

            int nIdx = i * cellColumns + j;

            int start = cellPos[nIdx * 2];
            if (start == 0xFFFFFFFF) continue;
            int count = cellPos[nIdx * 2 + 1];

            for (int k = start; k < start + count; k++) {

                sf::Vector2f delta = {
                    mousePosF.x - pd.posX[k],
                    mousePosF.y - pd.posY[k]
                };

                float distSq = delta.x * delta.x + delta.y * delta.y;

                if (distSq > 0.0001f && distSq < pullRadiusSq) {
                    float dist = std::sqrt(distSq);
                    sf::Vector2f dir = delta / dist;

                    float pullStrength = 400.0f * (1.0f - (dist / pullRadius));

                    pd.forceX[k] += dir.x * pullStrength;
                    pd.forceY[k] += dir.y * pullStrength;
                }
            }
        }
    }
}

void integrateAndReset(ParticleData& pd, std::vector<int>& indices) {
    const float selfDensity = mass * poly6Kernel(0.0f);
    std::for_each(std::execution::par, indices.begin(), indices.end(), [&](int i) {

        if (!pd.isGhost[i]) {

            //Gravity
            pd.forceY[i] += gravityVal * mass;

            //Integration
            pd.velX[i] += pd.forceX[i] * massMult * timeStep;
            pd.velY[i] += pd.forceY[i] * massMult * timeStep;

            pd.velX[i] += pd.xsphX[i];
            pd.velY[i] += pd.xsphY[i];

            pd.posX[i] += pd.velX[i] * timeStep;
            pd.posY[i] += pd.velY[i] * timeStep;
        }

        pd.density[i] = selfDensity;
        pd.nearDensity[i] = 0.0f;

        pd.pressure[i] = 0.0f;
        pd.nearPressure[i] = 0.0f;

        pd.forceX[i]= 0.0f;
        pd.forceY[i]= 0.0f;

        pd.xsphX[i] = 0.0f;
        pd.xsphY[i] = 0.0f;
        if (!pd.isGhost[i]) {
            pd.color[i] = heatMap(sqrt(pd.velX[i]*pd.velX[i] + pd.velY[i]*pd.velY[i])/gradientRate);
        }
    });
}

int main(){
    auto window = sf::RenderWindow(sf::VideoMode({window_size.x, window_size.y}), "CMake SFML Project");

    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<float> xpos(500, window_size_f.x - 100.f);
    std::uniform_real_distribution<float> ypos(10, window_size_f.y - 600.f);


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

    ParticleData particles;
    particles.resize(particlesNum);

    std::vector<int> indices(particlesNum);

    for (int i = 0; i < particlesNum; i++) {
        indices[i] = i;
    }

    for (int i = 0; i < fluidParticlesNum; ++i) {
        particles.posX[i] = xpos(rng);
        particles.posY[i] = ypos(rng);

        particles.velX[i] = 0.0f;
        particles.velY[i] = 0.0f;

        particles.forceX[i] = 0.0f;
        particles.forceY[i] = 0.0f;

        particles.density[i] = 0.0f;
        particles.pressure[i] = 0.0f;

        particles.color[i] = sf::Color::Blue;

        particles.isGhost[i] = false;
    }

    int i = fluidParticlesNum;
    for (float x = radius; x < window_size_f.x - radius; x += (window_size_f.x - 2 * radius )/ wallXNum){
        particles.posX[i] = x;
        particles.posY[i] = radius;

        particles.velX[i] = 0.0f;
        particles.velY[i] = 0.0f;

        particles.forceX[i] = 0.0f;
        particles.forceY[i] = 0.0f;

        particles.density[i] = 0.0f;
        particles.pressure[i] = 0.0f;

        particles.color[i] = sf::Color::White;

        particles.isGhost[i] = true;
        i++;
    }
    for (float x = radius; x < window_size_f.x - radius; x += (window_size_f.x - 2 * radius) / wallXNum){
        particles.posX[i] = x;
        particles.posY[i] = window_size_f.y - radius;

        particles.velX[i] = 0.0f;
        particles.velY[i] = 0.0f;

        particles.forceX[i] = 0.0f;
        particles.forceY[i] = 0.0f;

        particles.density[i] = 0.0f;
        particles.pressure[i] = 0.0f;

        particles.color[i] = sf::Color::White;

        particles.isGhost[i] = true;
        i++;
    }
    for (float y = radius; y < window_size_f.y - radius; y += (window_size_f.y - 2 * radius) / wallYNum){
        particles.posX[i] = radius;
        particles.posY[i] = y;

        particles.velX[i] = 0.0f;
        particles.velY[i] = 0.0f;

        particles.forceX[i] = 0.0f;
        particles.forceY[i] = 0.0f;

        particles.density[i] = 0.0f;
        particles.pressure[i] = 0.0f;

        particles.color[i] = sf::Color::White;

        particles.isGhost[i] = true;
        i++;
    }
    for (float y = radius; y < window_size_f.y - radius; y += (window_size_f.y - 2 * radius) / wallYNum){
        particles.posX[i] = window_size_f.x - radius;
        particles.posY[i] = y;

        particles.velX[i] = 0.0f;
        particles.velY[i] = 0.0f;

        particles.forceX[i] = 0.0f;
        particles.forceY[i] = 0.0f;

        particles.density[i] = 0.0f;
        particles.pressure[i] = 0.0f;

        particles.color[i] = sf::Color::White;

        particles.isGhost[i] = true;
        i++;
    }

    while (window.isOpen()){

        processEvents(window);

        //group them
        ballBatching(particles, indices);

        //Density
        densityCalculationLoop(particles, indices);

        if (mousePressed) {
            mousePull(particles, indices);
        }

        //Pressure
        pressureCalculation(particles, indices);

        //Force
        forceCalculationLoop(particles, indices);

        integrateAndReset(particles, indices);

        window.clear();

        for (int i = 0; i < particlesNum; i++) {
            addBall({particles.posX[i], particles.posY[i]}, particles.color[i], i);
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

