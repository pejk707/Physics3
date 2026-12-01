#include <SFML/Graphics.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

constexpr int regularHz = 60;
constexpr int fastHz = 240;
constexpr double gravity = 600.0;
constexpr double speed = 2000.0;
constexpr double bounce = 0.8;
constexpr int solverPasses = 12;
constexpr int contactLimit = 16;
constexpr double epsilon = 1e-9;

enum Mode { Discrete, Ccd, Multi };
const Mode modes[] = {Discrete, Ccd, Multi};
const char* names[] = {"Discrete", "CCD", "Multi-rate"};

struct Body {
    double x, y, w, h;
    double vx = 0, vy = 0;
    double inverseMass = 1;
};

struct Hit {
    double nx, ny;
    double depth = 0;
    double time = 0;
};

struct Scene {
    std::vector<Body> walls, blocks, projectiles;
    bool stack = false;
    bool launch = true;
    int frame = 0;
    int hits = 0, limited = 0;
    double firstHit = -1, firstVx = 0;
    bool tunneled = false, mark = false;
    double markX = 0, markY = 0;
    Body previous{};
};

Scene makeScene(bool stack) {
    Scene scene;
    scene.stack = stack;
    if (stack) {
        for (int column = 0; column < 3; ++column) {
            const double x = 100.0 + 100 * column;
            scene.walls.push_back({x, 260, 40, 40, 0, 0, 0});
            const int count = column == 0 ? 4 : 3;
            for (int level = 0; level < count; ++level) {
                scene.blocks.push_back({x + 10, 235.0 - 25 * level, 20, 20});
            }
        }
        scene.projectiles.push_back({25, 248, 4, 4, speed, 0, 4});
    } else {
        scene.walls.push_back({100, 0, 10, 100, 0, 0, 0});
        scene.projectiles.push_back({86, 48, 4, 4, speed, 0, 4});
    }
    scene.previous = scene.projectiles.front();
    return scene;
}

void move(Body& body, double dt) {
    body.x += body.vx * dt;
    body.y += body.vy * dt;
}

bool overlap(const Body& a, const Body& b, Hit& hit) {
    const double left = a.x + a.w - b.x;
    const double right = b.x + b.w - a.x;
    const double top = a.y + a.h - b.y;
    const double bottom = b.y + b.h - a.y;
    const double x = std::min(left, right);
    const double y = std::min(top, bottom);
    if (x <= 0 || y <= 0) {
        return false;
    }
    hit = x <= y ? Hit{left <= right ? -1.0 : 1.0, 0, x}
                 : Hit{0, top <= bottom ? -1.0 : 1.0, y};
    return true;
}

bool sweepAxis(double a1, double a2, double b1, double b2,
               double velocity, double& enter, double& exit) {
    if (std::abs(velocity) < epsilon) {
        if (a2 <= b1 || a1 >= b2) {
            return false;
        }
        exit = std::numeric_limits<double>::infinity();
        enter = -exit;
        return true;
    }
    const double t1 = (b1 - a2) / velocity;
    const double t2 = (b2 - a1) / velocity;
    enter = std::min(t1, t2);
    exit = std::max(t1, t2);
    return true;
}

bool sweepAabb(const Body& a, const Body& b, double dt, Hit& hit) {
    double enterX, exitX, enterY, exitY;
    if (!sweepAxis(a.x, a.x + a.w, b.x, b.x + b.w, a.vx, enterX, exitX)
        || !sweepAxis(a.y, a.y + a.h, b.y, b.y + b.h, a.vy, enterY, exitY)) {
        return false;
    }
    const double enter = std::max(enterX, enterY);
    const double exit = std::min(exitX, exitY);
    if (enter < -epsilon || enter > exit || enter > dt || exit <= 0) {
        return false;
    }
    hit = enterX >= enterY ? Hit{a.vx > 0 ? -1.0 : 1.0, 0}
                          : Hit{0, a.vy > 0 ? -1.0 : 1.0};
    hit.time = std::max(0.0, enter);
    return true;
}

bool resolve(Body& a, Body& b, const Hit& hit, double e, bool holdPosition) {
    const double total = a.inverseMass + b.inverseMass;
    const double share = holdPosition ? 1.0 : a.inverseMass / total;
    a.x += hit.nx * hit.depth * share;
    a.y += hit.ny * hit.depth * share;
    b.x -= hit.nx * hit.depth * (1 - share);
    b.y -= hit.ny * hit.depth * (1 - share);

    const double approach = (a.vx - b.vx) * hit.nx + (a.vy - b.vy) * hit.ny;
    if (approach >= -epsilon) {
        return false;
    }
    const double impulse = -(1 + e) * approach / total;
    a.vx += hit.nx * impulse * a.inverseMass;
    a.vy += hit.ny * impulse * a.inverseMass;
    b.vx -= hit.nx * impulse * b.inverseMass;
    b.vy -= hit.ny * impulse * b.inverseMass;
    return true;
}

void stepBlocks(Scene& scene, double dt) {
    for (Body& block : scene.blocks) {
        block.vy += gravity * dt;
        move(block, dt);
    }
    for (int pass = 0; pass < solverPasses; ++pass) {
        for (std::size_t i = 0; i < scene.blocks.size(); ++i) {
            Body& block = scene.blocks[i];
            Hit hit{};
            for (Body& wall : scene.walls) {
                if (overlap(block, wall, hit)) {
                    resolve(block, wall, hit, 0, true);
                }
            }
            for (std::size_t j = 0; j < i; ++j) {
                Body& other = scene.blocks[j];
                if (overlap(block, other, hit)) {
                    resolve(block, other, hit, 0, false);
                }
            }
        }
    }
}

void recordHit(Scene& scene, const Body& body, const Hit& hit, double time) {
    if (scene.hits == 0) {
        scene.firstHit = time;
        scene.firstVx = body.vx;
    }
    ++scene.hits;
    scene.mark = true;
    scene.markX = hit.nx < 0 ? body.x + body.w : hit.nx > 0 ? body.x : body.x + body.w / 2;
    scene.markY = hit.ny < 0 ? body.y + body.h : hit.ny > 0 ? body.y : body.y + body.h / 2;
}

void discreteContact(Scene& scene, Body& a, Body& b, const Body& old, double time, double e) {
    Hit hit{};
    if (!overlap(a, b, hit)) {
        return;
    }
    // Use the side occupied before the step when the projectile has penetrated far.
    if (old.x + old.w <= b.x) {
        hit = {-1, 0, a.x + a.w - b.x};
    } else if (old.x >= b.x + b.w) {
        hit = {1, 0, b.x + b.w - a.x};
    } else if (old.y + old.h <= b.y) {
        hit = {0, -1, a.y + a.h - b.y};
    } else if (old.y >= b.y + b.h) {
        hit = {0, 1, b.y + b.h - a.y};
    }
    if (resolve(a, b, hit, e, true)) {
        recordHit(scene, a, hit, time);
    }
}

void stepDiscrete(Scene& scene, Body& body, double dt, double endTime, double e) {
    const Body old = body;
    move(body, dt);
    for (Body& wall : scene.walls) {
        discreteContact(scene, body, wall, old, endTime, e);
    }
    for (Body& block : scene.blocks) {
        discreteContact(scene, body, block, old, endTime, e);
    }
}

void findContact(Body& body, std::vector<Body>& targets, double remaining,
                 Body*& target, Hit& nearest) {
    for (Body& other : targets) {
        Hit hit{};
        if (sweepAabb(body, other, remaining, hit)
            && (target == nullptr || hit.time < nearest.time)) {
            nearest = hit;
            target = &other;
        }
    }
}

void stepCcd(Scene& scene, Body& body, double dt, double start, double e) {
    double remaining = dt;
    for (int count = 0; count < contactLimit && remaining > epsilon; ++count) {
        Body* target = nullptr;
        Hit hit{};
        findContact(body, scene.walls, remaining, target, hit);
        findContact(body, scene.blocks, remaining, target, hit);
        if (target == nullptr) {
            move(body, remaining);
            return;
        }
        move(body, hit.time);
        remaining -= hit.time;
        hit.depth = 1e-7;
        if (resolve(body, *target, hit, e, true)) {
            recordHit(scene, body, hit, start + dt - remaining);
        }
    }
    if (remaining > epsilon) {
        ++scene.limited;
    }
}

using Clock = std::chrono::steady_clock;
double milliseconds(Clock::duration elapsed) {
    return std::chrono::duration<double, std::milli>(elapsed).count();
}

struct Timing {
    double all, blocks, fast;
    int substeps;
};

Timing step(Scene& scene, Mode mode, int hz = regularHz, double e = bounce) {
    const auto start = Clock::now();
    const double dt = 1.0 / hz;
    const double t = scene.frame * dt;
    scene.previous = scene.projectiles.front();
    scene.mark = false;
    stepBlocks(scene, dt);
    const auto blocksDone = Clock::now();
    const bool launched = scene.launch && (!scene.stack || scene.frame >= hz);
    const int substeps = launched && mode == Multi ? fastHz / hz : 0;
    const int hits = scene.hits;
    if (launched) {
        for (Body& body : scene.projectiles) {
            if (mode == Ccd) {
                stepCcd(scene, body, dt, t, e);
            } else {
                const int count = mode == Multi ? substeps : 1;
                for (int i = 1; i <= count; ++i) {
                    stepDiscrete(scene, body, dt / count, t + i * dt / count, e);
                }
            }
        }
    }
    if (!scene.stack && launched && scene.hits == hits) {
        const Body& wall = scene.walls.front();
        Hit crossing{};
        if (scene.projectiles.front().x >= wall.x + wall.w
            && sweepAabb(scene.previous, wall, dt, crossing)) {
            scene.tunneled = true;
        }
    }
    ++scene.frame;
    const auto end = Clock::now();
    return {milliseconds(end - start), milliseconds(blocksDone - start),
            milliseconds(end - blocksDone), substeps};
}

bool sameBodies(const std::vector<Body>& a, const std::vector<Body>& b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i].x != b[i].x || a[i].y != b[i].y
            || a[i].vx != b[i].vx || a[i].vy != b[i].vy) {
            return false;
        }
    }
    return true;
}

bool sameState(const Scene& a, const Scene& b) {
    return sameBodies(a.blocks, b.blocks) && sameBodies(a.projectiles, b.projectiles)
        && a.hits == b.hits && a.firstHit == b.firstHit && a.firstVx == b.firstVx
        && a.limited == b.limited && a.tunneled == b.tunneled;
}

bool near(double a, double b) {
    return std::abs(a - b) < 1e-5;
}

int checkPhysics() {
    bool ok = true;
    auto check = [&](bool passed, const char* test) {
        std::cout << (passed ? "PASS " : "FAIL ") << test << '\n';
        ok = ok && passed;
    };
    Scene a = makeScene(false);
    step(a, Discrete);
    check(a.tunneled && a.hits == 0 && near(a.projectiles.front().x, 119.3333333),
          "tunneling at 60 Hz");

    a = makeScene(false);
    step(a, Ccd);
    check(a.hits == 1 && near(a.firstHit, 0.005) && near(a.firstVx, -1600)
          && near(a.projectiles.front().x, 77.3333333), "CCD and remainder");

    a = makeScene(false);
    const auto timing = step(a, Multi);
    check(timing.substeps == 4 && a.hits == 1 && near(a.firstHit, 1.0 / 120)
          && near(a.projectiles.front().x, 82.6666667), "four substeps");

    a = makeScene(false);
    a.projectiles.front() = {86, 108, 4, 4, 2000, -1000, 4};
    step(a, Ccd);
    check(near(a.firstHit, 0.008) && near(a.projectiles.front().vy, 800)
          && near(a.projectiles.front().vx, 2000), "diagonal hit");

    a = makeScene(false);
    a.projectiles.front().y = 120;
    step(a, Ccd);
    check(a.hits == 0 && near(a.projectiles.front().x, 119.3333333), "miss");

    a = makeScene(false);
    a.projectiles.front() = {120, 48, 4, 4, -2000, 0, 4};
    step(a, Ccd);
    check(near(a.firstHit, 0.005) && near(a.firstVx, 1600), "hit from right");

    a = makeScene(false);
    a.walls.push_back({60, 0, 10, 100, 0, 0, 0});
    a.projectiles.front().vx = 6000;
    step(a, Ccd, 60, 1);
    check(a.hits >= 3 && a.limited == 0, "multiple hits in one step");

    a = makeScene(false);
    a.projectiles.front().vx = 10000;
    step(a, Multi);
    check(a.tunneled && a.hits == 0, "multi-rate can still tunnel");

    for (Mode mode : modes) {
        a = makeScene(true);
        Scene b = a;
        bool same = true;
        for (int i = 0; i < 360; ++i) {
            step(a, mode);
            step(b, mode);
            same = same && sameState(a, b);
        }
        check(a.walls.size() == 3 && a.blocks.size() == 10 && a.projectiles.size() == 1
              && a.hits > 0 && a.limited == 0 && same, names[mode]);
    }
    return ok ? 0 : 1;
}

double maxPenetration(const Scene& scene) {
    double depth = 0;
    for (std::size_t i = 0; i < scene.blocks.size(); ++i) {
        Hit hit{};
        for (const Body& wall : scene.walls) {
            if (overlap(scene.blocks[i], wall, hit)) {
                depth = std::max(depth, hit.depth);
            }
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (overlap(scene.blocks[i], scene.blocks[j], hit)) {
                depth = std::max(depth, hit.depth);
            }
        }
    }
    return depth;
}

int benchmark(const char* path) {
    constexpr int runs = 5;
    constexpr int frames = 360;
    std::ofstream out(path);
    if (!out) {
        return 1;
    }
    out << std::fixed << std::setprecision(9);
    out << "scene,mode,runs,frames,total_ms,slow_ms,fast_ms,substeps,hit_ms,hit_vx,"
           "first_x,deterministic,stack_drift_px,max_penetration_px,hits,capped\n";
    for (bool stack : {false, true}) {
        for (Mode mode : modes) {
            Scene warm = makeScene(stack);
            for (int i = 0; i < frames; ++i) {
                step(warm, mode);
            }
            Timing sum{};
            std::vector<Scene> reference;
            bool deterministic = true;
            Scene scene;
            double firstX = 0;
            for (int run = 0; run < runs; ++run) {
                scene = makeScene(stack);
                for (int i = 0; stack && i < regularHz; ++i) {
                    step(scene, mode);
                }
                for (int i = 0; i < frames; ++i) {
                    const Timing t = step(scene, mode);
                    sum.all += t.all;
                    sum.blocks += t.blocks;
                    sum.fast += t.fast;
                    sum.substeps += t.substeps;
                    if (i == 0) {
                        firstX = scene.projectiles.front().x;
                    }
                    if (run == 0) {
                        reference.push_back(scene);
                    } else {
                        deterministic = deterministic && sameState(scene, reference[i]);
                    }
                }
            }
            double drift = 0, depth = 0;
            if (stack) {
                Scene idle = makeScene(true);
                idle.launch = false;
                for (int i = 0; i < 120; ++i) {
                    step(idle, mode);
                }
                const auto settled = idle.blocks;
                for (int i = 120; i < frames; ++i) {
                    step(idle, mode);
                    for (std::size_t j = 0; j < settled.size(); ++j) {
                        drift = std::max(drift, std::hypot(idle.blocks[j].x - settled[j].x,
                                                          idle.blocks[j].y - settled[j].y));
                    }
                    depth = std::max(depth, maxPenetration(idle));
                }
            }
            const char* label = mode == Discrete ? "Discrete 60 Hz"
                              : mode == Ccd ? "CCD 60 Hz" : "Multi-rate 60 / 240 Hz";
            out << (stack ? "stack" : "control") << ',' << label << ',' << runs << ','
                << runs * frames << ',' << sum.all << ',' << sum.blocks << ',' << sum.fast
                << ',' << sum.substeps << ',' << scene.firstHit * 1000 << ',' << scene.firstVx
                << ',' << firstX << ',' << deterministic << ',' << drift << ',' << depth
                << ',' << scene.hits << ',' << scene.limited << '\n';
        }
    }
    std::cout << "Saved " << path << '\n';
    return out ? 0 : 1;
}

// A plain SFML view of the same scene used by the tests.
constexpr unsigned screenW = 720;
constexpr unsigned screenH = 480;

std::string number(double value) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << value;
    return out.str();
}

void text(sf::RenderTarget& window, const sf::Font& font, const std::string& value,
          float x, float y, unsigned size = 17) {
    sf::Text label(value, font, size);
    label.setPosition(x, y);
    label.setFillColor(sf::Color(28, 36, 47));
    window.draw(label);
}

void draw(sf::RenderTarget& window, const sf::Font& font, const Scene& scene,
          Mode mode, int hz, int substeps) {
    window.clear(sf::Color(242, 245, 248));
    const std::string rate = std::to_string(hz) + (mode == Multi ? " + 240 Hz" : " Hz");
    text(window, font, std::string(names[mode]) + "   " + rate, 20, 12, 24);
    text(window, font, scene.stack ? "Full scene: 3 supports, 10 blocks, 1 projectile"
                                   : "Control: speed " + number(speed) + " px/s, wall 10 px",
         20, 47);

    const float scale = scene.stack ? 1.3f : 2.6f;
    const float offsetX = scene.stack ? 110.f : 85.f;
    const float offsetY = scene.stack ? -17.f : 87.f;
    auto rectangle = [&](const Body& b, sf::Color color) {
        sf::RectangleShape shape({static_cast<float>(b.w) * scale,
                                  static_cast<float>(b.h) * scale});
        shape.setPosition(offsetX + static_cast<float>(b.x) * scale,
                          offsetY + static_cast<float>(b.y) * scale);
        shape.setFillColor(color);
        shape.setOutlineColor(sf::Color(70, 84, 98));
        shape.setOutlineThickness(-1);
        window.draw(shape);
    };

    for (const Body& wall : scene.walls) {
        rectangle(wall, sf::Color(164, 177, 188));
    }
    if (!scene.stack && scene.frame == 1) {
        const Body& a = scene.previous;
        const Body& b = scene.projectiles.front();
        sf::Vertex trail[] = {
            {{offsetX + static_cast<float>(a.x + 2) * scale,
              offsetY + static_cast<float>(a.y + 2) * scale}, sf::Color(180, 75, 55)},
            {{offsetX + static_cast<float>(b.x + 2) * scale,
              offsetY + static_cast<float>(b.y + 2) * scale}, sf::Color(180, 75, 55)}
        };
        window.draw(trail, 2, sf::Lines);
        rectangle(a, sf::Color(245, 209, 157));
        text(window, font, "start", offsetX + static_cast<float>(a.x) * scale - 5, 232, 12);
        text(window, font, "end", offsetX + static_cast<float>(b.x) * scale - 3, 251, 12);
    }
    for (const Body& block : scene.blocks) {
        rectangle(block, sf::Color(92, 170, 213));
    }
    for (const Body& projectile : scene.projectiles) {
        rectangle(projectile, sf::Color(240, 154, 43));
    }
    if (scene.mark) {
        sf::CircleShape marker(4);
        marker.setFillColor(sf::Color(196, 37, 31));
        marker.setPosition(offsetX + static_cast<float>(scene.markX) * scale - 4,
                           offsetY + static_cast<float>(scene.markY) * scale - 4);
        window.draw(marker);
    }

    sf::RectangleShape footer({720, 96});
    footer.setPosition(0, 384);
    footer.setFillColor(sf::Color(225, 232, 238));
    window.draw(footer);
    const Body& p = scene.projectiles.front();
    std::string status = scene.tunneled ? "Tunneled" : "No contact";
    if (scene.firstHit >= 0) {
        status = "Contact: " + number(scene.firstHit * 1000.0) + " ms";
    }
    text(window, font, "X: " + number(p.x) + "    VX: " + number(p.vx)
        + "    |    " + status + "    |    Fast steps: " + std::to_string(substeps), 20, 392, 16);
    text(window, font, "t = " + number(1000.0 * scene.frame / hz) + " ms", 20, 417, 15);
    text(window, font, "1-3 Mode   Tab Scene   Space Pause   N Step   H Rate   R Reset",
         20, 447, 14);
}

int run(const sf::Font& font) {
    sf::RenderWindow window(sf::VideoMode(screenW, screenH), "Physics3");
    window.setFramerateLimit(60);
    window.setKeyRepeatEnabled(false);
    sf::Clock clock;
    Mode mode = Discrete;
    bool stack = false, paused = true;
    int hz = regularHz, substeps = 0;
    Scene scene = makeScene(stack);
    double accumulator = 0;
    while (window.isOpen()) {
        const double elapsed = std::min(0.1, static_cast<double>(clock.restart().asSeconds()));
        bool reset = false;
        sf::Event event{};
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) {
                window.close();
            }
            if (event.type != sf::Event::KeyPressed) {
                continue;
            }
            switch (event.key.code) {
            case sf::Keyboard::Num1: mode = Discrete; reset = true; break;
            case sf::Keyboard::Num2: mode = Ccd; reset = true; break;
            case sf::Keyboard::Num3: mode = Multi; reset = true; break;
            case sf::Keyboard::Tab: stack = !stack; reset = true; break;
            case sf::Keyboard::H: hz = hz == 60 ? 120 : 60; reset = true; break;
            case sf::Keyboard::R: reset = true; break;
            case sf::Keyboard::Space: paused = !paused; break;
            case sf::Keyboard::N:
                if (paused) {
                    substeps = step(scene, mode, hz).substeps;
                }
                break;
            case sf::Keyboard::Escape: window.close(); break;
            default: break;
            }
        }
        if (!window.isOpen()) {
            break;
        }
        if (reset) {
            scene = makeScene(stack);
            paused = true;
            accumulator = 0;
            substeps = 0;
        }
        if (!paused) {
            accumulator += elapsed;
            while (accumulator >= 1.0 / hz && !paused) {
                substeps = step(scene, mode, hz).substeps;
                accumulator -= 1.0 / hz;
                if (!stack && scene.frame == 1) {
                    paused = true;
                    accumulator = 0;
                }
            }
        }
        draw(window, font, scene, mode, hz, substeps);
        window.display();
    }
    return 0;
}

int main(int argc, char** argv) {
    const std::string option = argc > 1 ? argv[1] : "";
    if (option == "--check") {
        return checkPhysics();
    }
    if (option == "--benchmark") {
        return benchmark(argc > 2 ? argv[2] : "benchmark.csv");
    }
    sf::Font font;
    bool loaded = false;
    for (const char* path : {"arial.ttf", "C:/Windows/Fonts/arial.ttf",
                             "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                             "/System/Library/Fonts/Supplemental/Arial.ttf"}) {
        if (std::filesystem::exists(path) && font.loadFromFile(path)) {
            loaded = true;
            break;
        }
    }
    if (!loaded) {
        std::cerr << "Place a font named arial.ttf next to the program.\n";
        return 1;
    }
    return run(font);
}
