
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <utility>
#include <vector>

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
        const double separationDistance = 9.0;
        const double neighborDistance = 20.0;
        const double maxSpeed = 20.0;

        std::vector<Robot> nextRobots = robots;

        for (std::size_t i = 0; i < robots.size(); ++i) {
            const Robot& robot = robots[i];

            Vector2 direction = {0.8, 0.3};
            Vector2 separation = {0.0, 0.0};
            Vector2 alignment = {0.0, 0.0};
            Vector2 center = {0.0, 0.0};

            int nearbyRobots = 0;

            for (std::size_t j = 0; j < robots.size(); ++j) {
                if (i == j) {
                    continue;
                }

                double dx = robot.position.x - robots[j].position.x;
                double dy = robot.position.y - robots[j].position.y;
                double distance = std::hypot(dx, dy);

                if (distance < separationDistance && distance > 0.001) {
                    double strength =
                        (separationDistance - distance) / separationDistance;

                    separation.x += (dx / distance) * strength;
                    separation.y += (dy / distance) * strength;
                }

                if (distance < neighborDistance) {
                    alignment.x += robots[j].velocity.x;
                    alignment.y += robots[j].velocity.y;

                    center.x += robots[j].position.x;
                    center.y += robots[j].position.y;

                    nearbyRobots++;
                }
            }

            // Separation: avoid crowding nearby robots.
            direction.x += separation.x * 3.0;
            direction.y += separation.y * 3.0;

            if (nearbyRobots > 0) {
                alignment.x /= nearbyRobots;
                alignment.y /= nearbyRobots;

                center.x /= nearbyRobots;
                center.y /= nearbyRobots;

                // Alignment: follow the average direction of neighbors.
                direction.x += alignment.x * 0.025;
                direction.y += alignment.y * 0.025;

                // Cohesion: move gently toward the local group center.
                double cohesionX = center.x - robot.position.x;
                double cohesionY = center.y - robot.position.y;
                double cohesionLength = std::hypot(cohesionX, cohesionY);

                if (cohesionLength > 0.001) {
                    direction.x += cohesionX / cohesionLength * 0.8;
                    direction.y += cohesionY / cohesionLength * 0.8;
                }
            }

            // Obstacle avoidance.
            for (const Obstacle& obstacle : obstacles) {
                double dx = robot.position.x - obstacle.position.x;
                double dy = robot.position.y - obstacle.position.y;
                double distance = std::hypot(dx, dy);

                double safeRange = obstacle.radius + 10.0;

                if (distance < safeRange && distance > 0.001) {
                    double strength = (safeRange - distance) / safeRange;

                    direction.x += dx / distance * strength * 4.0;
                    direction.y += dy / distance * strength * 4.0;
                }
            }

            // Boundary protection.
            const double boundaryMargin = 12.0;

            if (robot.position.x < boundaryMargin) direction.x += 2.0;
            if (robot.position.x > worldSize - boundaryMargin) direction.x -= 2.0;
            if (robot.position.y < boundaryMargin) direction.y += 2.0;
            if (robot.position.y > worldSize - boundaryMargin) direction.y -= 2.0;

            // Convert steering direction into velocity.
            double length = std::hypot(direction.x, direction.y);

            if (length > 0.001) {
                nextRobots[i].velocity.x = direction.x / length * maxSpeed;
                nextRobots[i].velocity.y = direction.y / length * maxSpeed;
            }

            nextRobots[i].position.x += nextRobots[i].velocity.x * dt;
            nextRobots[i].position.y += nextRobots[i].velocity.y * dt;

            // Keep robots inside the world.
            if (nextRobots[i].position.x < 5 ||
                nextRobots[i].position.x > worldSize - 5) {
                nextRobots[i].velocity.x *= -1;
            }

            if (nextRobots[i].position.y < 5 ||
                nextRobots[i].position.y > worldSize - 5) {
                nextRobots[i].velocity.y *= -1;
            }

            nextRobots[i].position.x = std::max(
                5.0, std::min(nextRobots[i].position.x, worldSize - 5.0)
            );

            nextRobots[i].position.y = std::max(
                5.0, std::min(nextRobots[i].position.y, worldSize - 5.0)
            );
        }

        robots = std::move(nextRobots);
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
