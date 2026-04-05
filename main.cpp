#include <iostream>
#include <random>
#include <SFML/Graphics.hpp>
#include <cmath>

constexpr float gravityVal = 9.8f;
constexpr float radius = 10.0f;
constexpr int ball_num = 1000;
constexpr float repulsiveForce = 100.0f;
constexpr float smoothingRadius = radius * 3;
float frameTimer = 0.0f;
int frameCounter = 0;
bool is_paused;
bool mousePressed = false;
constexpr int cellRows = 4;
constexpr int cellColumns = 4;

sf::Vector2u const window_size = {1600, 800};
sf::Vector2f const window_size_f = static_cast<sf::Vector2f>(window_size);
int cellHeight = (int)(window_size.y/cellRows);
int cellWidth = (int)(window_size.x/cellColumns);
sf::Vector2i mouseLocation = sf::Vector2i(0, 0);
uint32_t max_framerate = 144;
float const dt = 1.0f / static_cast<float>(max_framerate);
int cellsWithinSmoothingRange = std::ceil(smoothingRadius / static_cast<float>(cellHeight))+1;
std::vector<sf::CircleShape> circles(ball_num, sf::CircleShape());
sf::VertexArray va(sf::PrimitiveType::Triangles, ball_num * 6);
sf::Texture circleTexture;


// Ball object has 3 properties position, velocity and color
struct Ball {
    sf::Vector2f pos = {0.f,0.f};
    sf::Vector2f velocity = {0.f,0.f};
    sf::Color color = sf::Color::White;
};

void gravity(std::vector<Ball>* balls ) {
    for (auto& ball : *balls) {
        ball.velocity.y += gravityVal * dt;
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

void repulsion(std::vector<Ball>* balls) {
    for (int i = 0; i < balls->size(); i++) {
        for (int j = i+1; j < balls->size(); j++) {
            Ball& ball1 = (*balls)[i];
            Ball& ball2 = (*balls)[j];
            sf::Vector2f delta = ball1.pos - ball2.pos;

            float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

            if (dist > smoothingRadius || dist == 0.0f) continue;

            // Normalize direction
            sf::Vector2f dir = delta / dist;

            float adjustedDist = dist - 2*radius;
            if (adjustedDist < 1) adjustedDist = 1;
            // If within smoothing radius, apply repulsion
            float strength = 6*radius/std::pow(adjustedDist, 2);

            // Apply force
            ball1.velocity += dir * strength * dt;
            ball2.velocity -= dir * strength * dt;
        }
    }
}

void collision(std::vector<Ball>* balls) {
    for (auto& ball : *balls) {
        ball.color = sf::Color::White;
    }
    for (int i = 0; i < balls->size(); i++) {
        Ball& ball1 = (*balls)[i];
        for (int j = i+1; j < balls->size(); j++) {
            Ball& ball2 = (*balls)[j];

            sf::Vector2f delta = ball1.pos - ball2.pos;

            delta.x = delta.x * delta.x;
            delta.y = delta.y * delta.y;
            //Dostance
            float distance = sqrt(delta.x + delta.y);
            if (distance < radius*2) {
                ball1.color = sf::Color::Red;
                ball2.color = sf::Color::Red;
                break;
            }
        }
    }
}

void mousePull(std::vector<Ball>* balls){
    for (auto& ball : *balls) {
        sf::Vector2f delta = {
            mouseLocation.x - ball.pos.x,
            mouseLocation.y - ball.pos.y
        };

        float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);
        if (dist > smoothingRadius* 10|| dist == 0.0f) continue;

        sf::Vector2f dir = delta / dist;

        float strength = repulsiveForce * 10 / dist * dist;

        ball.velocity += dir * strength * dt;
    }
}

void mousePos() {
    std::cout << "x: " << mouseLocation.x << "    Y: " << mouseLocation.y << std::endl;
}

void ballBatching(std::vector<std::vector<std::vector<Ball*>>>* grid, std::vector<Ball>* balls) {

    // Clear grid
    for (auto& row : *grid) {
        for (auto& cell : row) {
            cell.clear();
        }
    }

    // Assign balls
    for (auto& ball : *balls) {
        int posX = ball.pos.x;
        int posY = ball.pos.y;

        int colIdx = posX / cellWidth;
        int rowIdx = posY / cellHeight;

        // Bounds check
        if (rowIdx >= 0 && rowIdx < grid->size() && colIdx >= 0 && colIdx < (*grid)[rowIdx].size()) {
            (*grid)[rowIdx][colIdx].push_back(&ball);
        }
    }
}

void batchedCollision(std::vector<std::vector<std::vector<Ball*>>>* grid) {

    int rows = grid->size();
    int cols = (*grid)[0].size();

    for (auto& row : *grid) {
        for (auto& cell : row) { // Col idx
            for (auto* ball : cell) {
                ball->color = sf::Color::White;
            }
        }
    }

    for (int row = 0; row < rows; row++) {
        for (int col = 0; col < cols; col++) {

            auto& cell = (*grid)[row][col];

            // Check within same cell
            for (int i = 0; i < cell.size(); i++) {
                for (int j = i + 1; j < cell.size(); j++) {

                    Ball* ball1 = cell[i];
                    Ball* ball2 = cell[j];

                    sf::Vector2f delta = ball1->pos - ball2->pos;
                    float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                    if (dist < radius * 2) {
                        ball1->color = sf::Color::Red;
                        ball2->color = sf::Color::Red;
                    }
                }
            }

            // Check neighbor cells
            for (int dy = 0; dy <= 1; dy++) {
                for (int dx = 0; dx <= 1; dx++) {

                    if (dx == 0 && dy == 0) continue;

                    int nRow = row + dy;
                    int nCol = col + dx;

                    // Bounds check
                    if (nRow < 0 || nRow >= rows || nCol < 0 || nCol >= cols)
                        continue;

                    auto& neighbor = (*grid)[nRow][nCol];

                    for (auto* ball1 : cell) {
                        for (auto* ball2 : neighbor) {

                            sf::Vector2f delta = ball1->pos - ball2->pos;
                            float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                            if (dist < radius * 2) {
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

void batchedRepulsion(std::vector<std::vector<std::vector<Ball*>>>* grid) {
    int rows = grid->size();
    int cols = (*grid)[0].size();

    for (int row = 0; row < rows; row++) {
        for (int col = 0; col < cols; col++) {
            auto& cell = (*grid)[row][col];

            // Check within same cell
            for (int i = 0; i < cell.size(); i++) {
                for (int j = i + 1; j < cell.size(); j++) {

                    Ball* ball1 = cell[i];
                    Ball* ball2 = cell[j];

                    sf::Vector2f delta = ball1->pos - ball2->pos;
                    float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                    if (dist > smoothingRadius || dist == 0.0f) continue;

                    // Normalize direction
                    sf::Vector2f dir = delta / dist;

                    float adjustedDist = dist - 2*radius;
                    if (adjustedDist < 1) adjustedDist = 1;
                    // If within smoothing radius, apply repulsion
                    float strength = 6*radius/std::pow(adjustedDist, 2);

                    // Apply force
                    ball1->velocity += dir * strength * dt;
                    ball2->velocity -= dir * strength * dt;
                }
            }
            //todo other cells
            // Check neighbor cells
            for (int dy = 0; dy <= cellsWithinSmoothingRange; dy++) {
                for (int dx = 0; dx <= cellsWithinSmoothingRange; dx++) {

                    if (dx == 0 && dy == 0) continue;

                    int nRow = row + dy;
                    int nCol = col + dx;

                    // Bounds check
                    if (nRow < 0 || nRow >= rows || nCol < 0 || nCol >= cols)
                        continue;

                    auto& neighbor = (*grid)[nRow][nCol];

                    for (auto & i : cell) {
                        for (auto & j : neighbor) {
                            Ball& ball1 = *i;
                            Ball& ball2 = *j;
                            sf::Vector2f delta = ball1.pos - ball2.pos;

                            float dist = std::sqrt(delta.x * delta.x + delta.y * delta.y);

                            if (dist > smoothingRadius || dist == 0.0f) continue;

                            // Normalize direction
                            sf::Vector2f dir = delta / dist;

                            float adjustedDist = dist - 2*radius;
                            if (adjustedDist < 1) adjustedDist = 1;
                            // If within smoothing radius, apply repulsion
                            float strength = 6*radius/(adjustedDist * adjustedDist);

                            // Apply force
                            ball1.velocity += dir * strength * dt;
                            ball2.velocity -= dir * strength * dt;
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

void addBall(sf::Vector2f pos, sf::Color color, int index) {

    index *= 6;
    float left   = pos.x - radius;
    float right  = pos.x + radius;
    float top    = pos.y - radius;
    float bottom = pos.y + radius;

    sf::Vector2u texSize = circleTexture.getSize();

    float u1 = 0;
    float v1 = 0;
    float u2 = texSize.x;
    float v2 = texSize.y;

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



int main(){
    auto window = sf::RenderWindow(sf::VideoMode({window_size.x, window_size.y}), "CMake SFML Project");
    window.setVerticalSyncEnabled(false);
    window.setFramerateLimit(0);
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
    std::vector<std::vector<std::vector<Ball*>>> grid(cellRows, std::vector<std::vector<Ball*>>(cellColumns)) ;
    std::vector<std::vector<std::vector<Ball*>>>* gridP= &grid;

    for (auto & circle : circles) {
        circle.setRadius(radius);
        circle.setOrigin({circle.getRadius(), circle.getRadius()});
    }

    circleTexture.loadFromFile("C:\\Users\\hp\\CLionProjects\\FluidSim\\circle.png");

    while (window.isOpen()){

        processEvents(window);
        if (is_paused) {
            clock.restart();
            continue;
        }

        //Gravity
        gravity(&balls);

        //Collision
        boundsCheck(&balls);

        //group them
        ballBatching(gridP, &balls);

        // Repulsion force
        batchedRepulsion(gridP);

        if(mousePressed) {
            mousePull(&balls);
        }

        batchedCollision(gridP);

        for (auto& ball : balls) {
            ball.velocity = ball.velocity * 0.9999f;
            ball.pos += ball.velocity * dt;
        }

        window.clear();

        for (int i = 0; i < balls.size(); ++i) {
            addBall(balls[i].pos, balls[i].color, i);
        }

        sf::RenderStates states;
        states.texture = &circleTexture;

        window.draw(va, states);

        float deltaTime = clock.restart().asSeconds();
        frameTimer += deltaTime;
        frameCounter++;
        if (frameTimer > 0.1) {
            fps = frameCounter / frameTimer;
            frameCounter = 0;
            frameTimer = 0;
            fpsText.setString("FPS: " + std::to_string(static_cast<int>(fps)));
        }

        window.draw(fpsText);

        window.display();
    }
}

