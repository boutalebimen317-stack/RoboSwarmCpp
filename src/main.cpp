
#include <algorithm>
#include <chrono>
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

struct SwarmMetrics {
    double minimumDistance = 0.0;
    double averageNearestDistance = 0.0;
    double averageSpeed = 0.0;
    int closePairs = 0;
};

class SwarmSimulation {
public:
    SwarmSimulation(int robotCount, int worldSize)
        : worldSize(worldSize), rng(std::random_device{}()) {

        std::uniform_real_distribution<double> spawn(
            10.0, worldSize - 10.0
        );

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

                    separation.x += dx / distance * strength;
                    separation.y += dy / distance * strength;
                }

                if (distance < neighborDistance) {
                    alignment.x += robots[j].velocity.x;
                    alignment.y += robots[j].velocity.y;

                    center.x += robots[j].position.x;
                    center.y += robots[j].position.y;

                    nearbyRobots++;
                }
            }

            direction.x += separation.x * 3.0;
            direction.y += separation.y * 3.0;

            if (nearbyRobots > 0) {
                alignment.x /= nearbyRobots;
                alignment.y /= nearbyRobots;

                center.x /= nearbyRobots;
                center.y /= nearbyRobots;

                direction.x += alignment.x * 0.025;
                direction.y += alignment.y * 0.025;

                double cohesionX = center.x - robot.position.x;
                double cohesionY = center.y - robot.position.y;
                double cohesionLength = std::hypot(cohesionX, cohesionY);

                if (cohesionLength > 0.001) {
                    direction.x += cohesionX / cohesionLength * 0.8;
                    direction.y += cohesionY / cohesionLength * 0.8;
                }
            }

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

            const double boundaryMargin = 12.0;

            if (robot.position.x < boundaryMargin) direction.x += 2.0;
            if (robot.position.x > worldSize - boundaryMargin) direction.x -= 2.0;
            if (robot.position.y < boundaryMargin) direction.y += 2.0;
            if (robot.position.y > worldSize - boundaryMargin) direction.y -= 2.0;

            double length = std::hypot(direction.x, direction.y);

            if (length > 0.001) {
                nextRobots[i].velocity.x = direction.x / length * maxSpeed;
                nextRobots[i].velocity.y = direction.y / length * maxSpeed;
            }

            nextRobots[i].position.x += nextRobots[i].velocity.x * dt;
            nextRobots[i].position.y += nextRobots[i].velocity.y * dt;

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

    SwarmMetrics calculateMetrics() const {
        SwarmMetrics metrics;

        if (robots.size() < 2) {
            return metrics;
        }

        double totalNearestDistance = 0.0;
        double totalSpeed = 0.0;
        double minimumDistance = worldSize * 2.0;

        for (std::size_t i = 0; i < robots.size(); ++i) {
            double nearestDistance = worldSize * 2.0;

            for (std::size_t j = i + 1; j < robots.size(); ++j) {
                double dx = robots[i].position.x - robots[j].position.x;
                double dy = robots[i].position.y - robots[j].position.y;

                double distance = std::hypot(dx, dy);

                minimumDistance = std::min(minimumDistance, distance);
                nearestDistance = std::min(nearestDistance, distance);

                if (distance < 5.0) {
                    metrics.closePairs++;
                }
            }

            // Include robots checked earlier in the pair loop.
            for (std::size_t j = 0; j < i; ++j) {
                double dx = robots[i].position.x - robots[j].position.x;
                double dy = robots[i].position.y - robots[j].position.y;

                nearestDistance = std::min(
                    nearestDistance, std::hypot(dx, dy)
                );
            }

            totalNearestDistance += nearestDistance;

            totalSpeed += std::hypot(
                robots[i].velocity.x,
                robots[i].velocity.y
            );
        }

        metrics.minimumDistance = minimumDistance;
        metrics.averageNearestDistance =
            totalNearestDistance / robots.size();

        metrics.averageSpeed = totalSpeed / robots.size();

        return metrics;
    }

    void saveSnapshot(std::ofstream& file, int step) const {
        for (std::size_t i = 0; i < robots.size(); ++i) {
            file << step << ","
                 << i << ","
                 << robots[i].position.x << ","
                 << robots[i].position.y << "\n";
        }
    }

    void saveMetrics(std::ofstream& file, int step) const {
        SwarmMetrics metrics = calculateMetrics();

        file << step << ","
             << metrics.minimumDistance << ","
             << metrics.averageNearestDistance << ","
             << metrics.closePairs << ","
             << metrics.averageSpeed << "\n";
    }

    void run(int steps) {
        std::ofstream positionFile("results/swarm_data.csv");
        std::ofstream metricsFile("results/swarm_metrics.csv");

        if (!positionFile.is_open() || !metricsFile.is_open()) {
            std::cerr << "Could not open output CSV files.\n";
            return;
        }

        positionFile << "step,robot,x,y\n";

        metricsFile
            << "step,minimum_distance,average_nearest_distance,"
            << "close_pairs,average_speed\n";

        const double dt = 0.1;

        auto startTime = std::chrono::steady_clock::now();

        for (int step = 0; step < steps; ++step) {
            update(dt);
            saveSnapshot(positionFile, step);
            saveMetrics(metricsFile, step);
        }

        auto endTime = std::chrono::steady_clock::now();

        double executionTime =
            std::chrono::duration<double>(endTime - startTime).count();

        std::cout << "Simulation complete!\n";
        std::cout << "Robots: " << robots.size() << "\n";
        std::cout << "Steps: " << steps << "\n";
        std::cout << "Minimum distance: "
                  << calculateMetrics().minimumDistance << "\n";
        std::cout << "Execution time: "
                  << executionTime << " seconds\n";
        std::cout << "Position data: results/swarm_data.csv\n";
        std::cout << "Metrics data: results/swarm_metrics.csv\n";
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
