
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <vector>
#include <algorithm>
struct Vector2 {
    double x;
    double y;
};

struct Robot {
    Vector2 position;
    Vector2 velocity;
};

struct Obstacle {
    Vector2 position;
    double radius;
};

class SwarmSimulation {
public:
    SwarmSimulation(int robotCount, int worldSize)
        : worldSize(worldSize), rng(std::random_device{}()) {
        std::uniform_real_distribution<double> spawn(10.0, worldSize - 10.0);

        for (int i = 0; i < robotCount; ++i) {
            robots.push_back({
                {spawn(rng), spawn(rng)},
                {0.0, 0.0}
            });
        }

        obstacles = {
            {{worldSize * 0.35, worldSize * 0.45}, 12.0},
            {{worldSize * 0.65, worldSize * 0.60}, 15.0},
            {{worldSize * 0.50, worldSize * 0.25}, 10.0}
        };
    }

    void update(double dt) {
        for (Robot& robot : robots) {
            Vector2 direction = {0.8, 0.3};

            for (const Obstacle& obstacle : obstacles) {
                double dx = robot.position.x - obstacle.position.x;
                double dy = robot.position.y - obstacle.position.y;
                double distance = std::sqrt(dx * dx + dy * dy);

                if (distance < obstacle.radius + 18.0 && distance > 0.01) {
                    direction.x += dx / distance * 2.5;
                    direction.y += dy / distance * 2.5;
                }
            }

            double length = std::sqrt(
                direction.x * direction.x +
                direction.y * direction.y
            );

            if (length > 0.0) {
                robot.velocity.x = direction.x / length * 20.0;
                robot.velocity.y = direction.y / length * 20.0;
            }

            robot.position.x += robot.velocity.x * dt;
            robot.position.y += robot.velocity.y * dt;

            if (robot.position.x < 5 || robot.position.x > worldSize - 5)
                robot.velocity.x *= -1;

            if (robot.position.y < 5 || robot.position.y > worldSize - 5)
                robot.velocity.y *= -1;

            robot.position.x = std::max(5.0, std::min(robot.position.x, worldSize - 5.0));
            robot.position.y = std::max(5.0, std::min(robot.position.y, worldSize - 5.0));
        }
    }

    void saveSnapshot(std::ofstream& file, int step) const {
        for (std::size_t i = 0; i < robots.size(); ++i) {
            file << step << ","
                 << i << ","
                 << robots[i].position.x << ","
                 << robots[i].position.y << "\n";
        }
    }

    void run(int steps) {
        std::ofstream file("results/swarm_data.csv");

        if (!file.is_open()) {
            std::cerr << "Could not open results/swarm_data.csv\n";
            return;
        }

        file << "step,robot,x,y\n";

        for (int step = 0; step < steps; ++step) {
            update(0.1);
            saveSnapshot(file, step);
        }

        std::cout << "Simulation complete!\n";
        std::cout << "Robots: " << robots.size() << "\n";
        std::cout << "Steps: " << steps << "\n";
        std::cout << "Output: results/swarm_data.csv\n";
    }

private:
    int worldSize;
    std::vector<Robot> robots;
    std::vector<Obstacle> obstacles;
    std::mt19937 rng;
};

int main() {
    SwarmSimulation simulation(20, 100);
    simulation.run(500);

    return 0;
}
