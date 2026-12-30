
#define ROBOSWARM_TEST
#include "../src/main.cpp"

#include <cassert>
#include <cmath>
#include <iostream>

void testEmptySwarm() {
    SwarmSimulation simulation(0, 100);

    SwarmMetrics metrics = simulation.calculateMetrics();

    assert(metrics.minimumDistance == 0.0);
    assert(metrics.averageNearestDistance == 0.0);
    assert(metrics.averageSpeed == 0.0);
    assert(metrics.closePairs == 0);
}

void testSingleRobot() {
    SwarmSimulation simulation(1, 100);

    SwarmMetrics metrics = simulation.calculateMetrics();

    assert(metrics.minimumDistance == 0.0);
    assert(metrics.averageNearestDistance == 0.0);
    assert(metrics.averageSpeed == 0.0);
}

void testMultipleRobots() {
    SwarmSimulation simulation(20, 100);

    SwarmMetrics metrics = simulation.calculateMetrics();

    assert(std::isfinite(metrics.minimumDistance));
    assert(std::isfinite(metrics.averageNearestDistance));
    assert(std::isfinite(metrics.averageSpeed));

    assert(metrics.minimumDistance >= 0.0);
    assert(metrics.averageNearestDistance >= 0.0);
    assert(metrics.averageSpeed >= 0.0);
}

void testRobotSpeedAfterUpdates() {
    SwarmSimulation simulation(20, 100);

    for (int step = 0; step < 100; ++step) {
        simulation.update(0.1);

        SwarmMetrics metrics = simulation.calculateMetrics();

        assert(std::isfinite(metrics.averageSpeed));
        assert(metrics.averageSpeed <= 20.001);
    }
}

void testLongSimulation() {
    SwarmSimulation simulation(20, 100);

    for (int step = 0; step < 500; ++step) {
        simulation.update(0.1);
    }

    SwarmMetrics metrics = simulation.calculateMetrics();

    assert(std::isfinite(metrics.minimumDistance));
    assert(std::isfinite(metrics.averageNearestDistance));
    assert(std::isfinite(metrics.averageSpeed));
}

int main() {
    testEmptySwarm();
    testSingleRobot();
    testMultipleRobots();
    testRobotSpeedAfterUpdates();
    testLongSimulation();

    std::cout << "All RoboSwarmCpp tests passed!\n";

    return 0;
}
