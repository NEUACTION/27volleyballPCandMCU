#pragma once

#include <array>

namespace fourarm2 {

// Error codes returned through errorCode by solve().
enum ErrorCode {
    OK = 0,
    COMPUTATION_ERROR = 1,
    INVALID_INPUT = 2,
    CLOSURE_NOT_FOUND = 3,
    UNEXPECTED_DOF = 4,
};

// Inputs are upper_arm_joint_1 and upper_arm_joint_2 angles in degrees.
// Returns four gravity-hold motor torques in N.m. On failure, returns zeros.
// Set diagnostics to true to print the status code and additional failure data.
std::array<double, 4> solve(double upperArmJoint1Deg,
                            double upperArmJoint2Deg,
                            int* errorCode = nullptr,
                            bool diagnostics = false);

} // namespace fourarm2
