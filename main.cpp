#include <iostream>
#include <random>
#include <SFML/Graphics.hpp>
#include <cmath>

//todo make everything arrays
//todo Make stuff uints

constexpr float gravityVal = 100.0f;
constexpr float pi = 3.14159f;
constexpr float radius = 5.0f;
constexpr int ball_num = 1000;
constexpr float mass = 1.0f;
constexpr float massMult = 1.0f/mass;
constexpr float viscosityCoeff = 0.3f;
constexpr float smoothingRadius = radius * 10;
constexpr float smoothingRadiusSquared = smoothingRadius * smoothingRadius;
constexpr float intersectionLimitSquared = radius * radius * 4;

const float spikyVal = static_cast<float>(-30 / (std::pow(smoothingRadius, 5) * pi));
const float poly6Val = static_cast<float>(4 / (std::pow(smoothingRadius, 8) * pi));
const float viscosityLaplacianVal = static_cast<float>(20.0f / (pi * std::pow(smoothingRadius, 5)));

constexpr float stiffness = 80000.0f;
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

float cellHeight = window_size_f.y/static_cast<float>(cellRows);
float cellWidth = window_size_f.x/static_cast<float>(cellColumns);

sf::VertexArray va(sf::PrimitiveType::Triangles, ball_num * 6);
sf::Texture circleTexture(R"(C:\Users\hp\CLionProjects\FluidSim\circle.png)");

sf::Vector2i mousePos;
bool mousePressed = false;



struct SpatialPair {
    // uint32_t ballIdx;
    // uint32_t cellIdx;
    int ballIdx;
    int cellIdx;
};

std::vector<SpatialPair> spatialPairs(ball_num);
std::vector<int> cellPos(cellNum * 2, 0xFFFFFFFF);

struct Ball {
    sf::Vector2f pos;
    sf::Vector2f velocity;
    sf::Vector2f forces;
    sf::Color color;

    float density = 0.0f;
    float heatKelvin = 273.15f;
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
            ball.velocity.y = ball.velocity.y * 0.3f;
        }
        else if (ball.pos.y - radius < 0.0f) {
            ball.pos.y = radius;
            ball.velocity.y = -ball.velocity.y;
            ball.velocity.y = ball.velocity.y * 0.3f;
        }
        if (ball.pos.x + radius > window_size_f.x) {
            ball.pos.x = window_size_f.x - radius;
            ball.velocity.x = -ball.velocity.x;
            ball.velocity.x = ball.velocity.x * 0.3f;
        }
        else if (ball.pos.x - radius < 0.0f) {
            ball.pos.x = radius;
            ball.velocity.x = -ball.velocity.x;
            ball.velocity.x = ball.velocity.x * 0.3f;
        }
    }
}

void ballBatching(std::vector<Ball>* balls) {
    // Clear grid
    std::fill(cellPos.begin(), cellPos.end(), 0xFFFFFFFF);

    // Assign balls
    for (int i = 0; i < balls->size(); i++) {
        int colIdx = static_cast<int>((*balls)[i].pos.x / cellWidth);
        int rowIdx = static_cast<int>((*balls)[i].pos.y / cellHeight);

        colIdx = std::clamp(colIdx, 0, cellColumns - 1);
        rowIdx = std::clamp(rowIdx, 0, cellRows - 1);

        const int index = rowIdx * cellColumns + colIdx;
        spatialPairs[i] = { i, index };
    }

    std::sort(spatialPairs.begin(), spatialPairs.end(), [](const SpatialPair& a, const SpatialPair& b)
        {return a.cellIdx < b.cellIdx;});

    for (int i = 0; i < ball_num; i++) {
        int cellIdx = spatialPairs[i].cellIdx;
        if (cellPos[2*cellIdx] != 0xFFFFFFFF) {
            cellPos[2*cellIdx+1] += 1;
        }
        else {
            cellPos[2*cellIdx] = i;
            cellPos[2*cellIdx+1] = 1;
        }
    }
    //cellPos 2i = start ball, 2i + 1 = end ball
}

void collisionCalc(Ball* ball1, Ball* ball2) {
    sf::Vector2f delta = ball1->pos - ball2->pos;
    if ((delta.x * delta.x + delta.y * delta.y) < intersectionLimitSquared) {
        ball1->color = sf::Color::Red;
        ball2->color = sf::Color::Red;
    }
}

void batchedCollisionLoop(std::vector<Ball>* Balls) {
    //the grid pos thing is 2x for the start and 2x + 1 for count
    for (Ball& ball : *Balls) {
        ball.color = sf::Color::White;
    }
    for (int cellIdx = 0; cellIdx < cellNum; cellIdx++) {
        if (cellPos[cellIdx*2]==0xFFFFFFFF) continue; //if start Pos empty skip
        for (int i = 0; i < cellPos[cellIdx*2+1]; i++) {

            int spatialIdx = i + cellPos[cellIdx * 2];
            int actualBallIdx = spatialPairs[spatialIdx].ballIdx; // Get the original index
            Ball* ball1 = &(*Balls)[actualBallIdx];

            for (int j = i+1; j < cellPos[cellIdx*2+1]; j++) {

                spatialIdx = j + cellPos[cellIdx * 2];
                actualBallIdx = spatialPairs[spatialIdx].ballIdx; // Get the original index

                Ball* ball2 = &(*Balls)[actualBallIdx];
                collisionCalc(ball1, ball2);
            }
        }

        std::vector<int> indexes{cellIdx + 1, cellIdx + cellColumns - 1, cellIdx + cellColumns, cellIdx + cellColumns + 1};

        for (int neighborIndex : indexes) {
            if (neighborIndex >= cellNum) continue;
            if (cellPos[neighborIndex*2]==0xFFFFFFFF) continue;
            for (int i = 0; i < cellPos[cellIdx*2+1]; i++) {

                int spatialIdx = i + cellPos[cellIdx * 2];
                int actualBallIdx = spatialPairs[spatialIdx].ballIdx;
                Ball* ball1 = &(*Balls)[actualBallIdx];

                for (int j = 0; j < cellPos[neighborIndex*2+1]; j++) {

                    spatialIdx = j + cellPos[neighborIndex * 2];
                    actualBallIdx = spatialPairs[spatialIdx].ballIdx;
                    Ball* ball2 = &(*Balls)[actualBallIdx];

                    collisionCalc(ball1, ball2);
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

void densityCalc(Ball* ball1, Ball* ball2) {
    const sf::Vector2f delta = ball1->pos - ball2->pos;
    if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared || delta.x * delta.x + delta.y * delta.y == 0.0f) { //todo add zero dist logic
        return;
    }

    const float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

    ball1->density += poly6Kernel(dist);
    ball2->density += poly6Kernel(dist);
}

void densityCalculationLoop(std::vector<Ball>* Balls) {
    for (int cellIdx = 0; cellIdx < cellNum; cellIdx++) {
        if (cellPos[cellIdx*2]==0xFFFFFFFF) continue; //if start Pos empty skip
        for (int i = 0; i < cellPos[cellIdx*2+1]; i++) {

            int spatialIdx = i + cellPos[cellIdx * 2];
            int actualBallIdx = spatialPairs[spatialIdx].ballIdx; // Get the original index
            Ball* ball1 = &(*Balls)[actualBallIdx];

            for (int j = i+1; j < cellPos[cellIdx*2+1]; j++) {

                spatialIdx = j + cellPos[cellIdx * 2];
                actualBallIdx = spatialPairs[spatialIdx].ballIdx; // Get the original index

                Ball* ball2 = &(*Balls)[actualBallIdx];
                densityCalc(ball1, ball2);
            }
        }

        std::vector<int> indexes{cellIdx + 1, cellIdx + cellColumns - 1, cellIdx + cellColumns, cellIdx + cellColumns + 1};

        for (int neighborIndex : indexes) {
            if (neighborIndex >= cellNum) continue;
            if (cellPos[neighborIndex*2]==0xFFFFFFFF) continue;
            for (int i = 0; i < cellPos[cellIdx*2+1]; i++) {

                int spatialIdx = i + cellPos[cellIdx * 2];
                int actualBallIdx = spatialPairs[spatialIdx].ballIdx;
                Ball* ball1 = &(*Balls)[actualBallIdx];

                for (int j = 0; j < cellPos[neighborIndex*2+1]; j++) {

                    spatialIdx = j + cellPos[neighborIndex * 2];
                    actualBallIdx = spatialPairs[spatialIdx].ballIdx;
                    Ball* ball2 = &(*Balls)[actualBallIdx];

                    densityCalc(ball1, ball2);
                }
            }
        }
    }
}

void pressureCalculation(std::vector<Ball>* balls) {
    for (auto& ball : *balls){
        ball.pressure = stiffness * (ball.density - restDensity);
    }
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

void forceCalculationLoop(std::vector<Ball>* Balls) {
    for (int cellIdx = 0; cellIdx < cellNum; cellIdx++) {
        if (cellPos[cellIdx*2]==0xFFFFFFFF) continue; //if start Pos empty skip
        for (int i = 0; i < cellPos[cellIdx*2+1]; i++) {

            int spatialIdx = i + cellPos[cellIdx * 2];
            int actualBallIdx = spatialPairs[spatialIdx].ballIdx; // Get the original index
            Ball* ball1 = &(*Balls)[actualBallIdx];

            for (int j = i+1; j < cellPos[cellIdx*2+1]; j++) {

                spatialIdx = j + cellPos[cellIdx * 2];
                actualBallIdx = spatialPairs[spatialIdx].ballIdx; // Get the original index

                Ball* ball2 = &(*Balls)[actualBallIdx];
                forceCalc(ball1, ball2);
            }
        }

        std::vector<int> indexes{cellIdx + 1, cellIdx + cellColumns - 1, cellIdx + cellColumns, cellIdx + cellColumns + 1};

        for (int neighborIndex : indexes) {
            if (neighborIndex >= cellNum) continue;
            if (cellPos[neighborIndex*2]==0xFFFFFFFF) continue;
            for (int i = 0; i < cellPos[cellIdx*2+1]; i++) {

                int spatialIdx = i + cellPos[cellIdx * 2];
                int actualBallIdx = spatialPairs[spatialIdx].ballIdx;
                Ball* ball1 = &(*Balls)[actualBallIdx];

                for (int j = 0; j < cellPos[neighborIndex*2+1]; j++) {

                    spatialIdx = j + cellPos[neighborIndex * 2];
                    actualBallIdx = spatialPairs[spatialIdx].ballIdx;
                    Ball* ball2 = &(*Balls)[actualBallIdx];

                    forceCalc(ball1, ball2);
                }
            }
        }
    }
}

void reset(std::vector<Ball>* balls) {
    const float selfDensity = mass * poly6Kernel(0.0f);
    for (auto& ball : *balls) {
        ball.density = selfDensity; // Start with self-density!
        ball.forces = {0.0f, 0.0f};
    }
}

//todo use cell pos

// void mousePull() {
//     const int colIdx = static_cast<int>(mousePos.x / cellWidth);
//     const int rowIdx = static_cast<int>(mousePos.y / cellHeight);
//
//     if (colIdx >= 0 && colIdx < cellColumns && rowIdx >= 0 && rowIdx < cellRows) return;
//
//     const int pullDist = smoothingRadiusSquared*10;
//
//     int cellsWithingMouse = pullDist/cellSize + 1;
//
//     for (int i = rowIdx - cellsWithingMouse; i < rowIdx + cellsWithingMouse; i++) {
//         if (i < 0 || i >= cellRows) continue;
//
//         for (int j = colIdx - cellsWithingMouse; j < colIdx + cellsWithingMouse; j++) {
//             if (j < 0 || j >= cellColumns) continue;
//             if ((*grid)[i * cellColumns + j].empty()) continue; //use cellPos
//
//             for (auto & k : (*grid)[i * cellColumns + j]) {
//                 float posX = k->pos.x;
//                 float posY = k->pos.y;
//
//                 sf::Vector2f delta = {
//                     mousePos.x - posX,
//                     mousePos.y - posY
//                 };
//
//                 if (delta.x * delta.x + delta.y * delta.y > smoothingRadiusSquared*10 || delta.x * delta.x + delta.y * delta.y == 0.0f) {
//                     continue;
//                 }
//
//                 float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);
//
//                 sf::Vector2f dir = delta / dist;
//
//                 k->forces += dir * 1000.0f;
//
//             }
//         }
//     }
//
// }
int main(){
    auto window = sf::RenderWindow(sf::VideoMode({window_size.x, window_size.y}), "CMake SFML Project");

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

    std::vector<Ball> balls;
    balls.reserve(ball_num);

    for (int i = 0; i < ball_num; ++i) {
        balls.push_back(Ball{{xpos(rng), ypos(rng)},});
    }

    while (window.isOpen()){

        processEvents(window);

        reset(&balls);

        //group them
        ballBatching(&balls);

        //Density
        densityCalculationLoop(&balls);

        // if (mousePressed) {
        //     mousePull(gridPosP);
        // }

        //Pressure
        pressureCalculation(&balls);

        //Gravity
        gravity(&balls);

        //Force
        forceCalculationLoop(&balls);

        //Collision
        boundsCheck(&balls);

        batchedCollisionLoop(&balls);

        for (auto& ball : balls) {
            ball.velocity += ball.forces * massMult * timeStep;
            ball.velocity *= 0.9999f;
            ball.pos += ball.velocity * timeStep;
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

