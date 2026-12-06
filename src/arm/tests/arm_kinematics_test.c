#include <assert.h>
#include <math.h>
#include <stddef.h>

#include "kinematics/arm_kinematics.h"

static arm_kinematics_solution_t solve_and_check(arm_kinematics_cartesian_t target,
                                                 arm_kinematics_solution_t seed) {
	arm_kinematics_solution_t solution;
	arm_kinematics_cartesian_t actual;
	assert(arm_kinematics_inverse(&target, &seed, &solution, NULL));
	arm_kinematics_forward(&solution, &actual);
	const float xy_error_mm = hypotf(actual.x_mm - target.x_mm, actual.y_mm - target.y_mm);
	assert(hypotf(xy_error_mm, actual.z_mm - target.z_mm) <= 3.0f);
	assert(fabsf(solution.joint_deg[0]) <= 120.0f);
	return solution;
}

int main(void) {
	const arm_kinematics_solution_t home = {0};
	// These targets used to report success after clamping yaw to +/-120 degrees.
	solve_and_check((arm_kinematics_cartesian_t){-100.0f, 0.0f, 350.0f}, home);
	solve_and_check((arm_kinematics_cartesian_t){-100.0f, 10.0f, 350.0f}, home);
	solve_and_check((arm_kinematics_cartesian_t){-100.0f, -10.0f, 350.0f}, home);

	// A sweep through the base axis can bend through the same plane.
	arm_kinematics_solution_t pose =
		solve_and_check((arm_kinematics_cartesian_t){0.0f, 100.0f, 350.0f}, home);
	const float starting_yaw_deg = pose.joint_deg[0];
	for (int y_mm = 90; y_mm >= -100; y_mm -= 10) {
		pose = solve_and_check((arm_kinematics_cartesian_t){0.0f, (float)y_mm, 350.0f}, pose);
		assert(fabsf(pose.joint_deg[0] - starting_yaw_deg) < 0.1f);
	}

	// Changing Z on the base axis leaves the previous yaw in place.
	pose = solve_and_check((arm_kinematics_cartesian_t){0.0f, 0.0f, 380.0f}, pose);
	assert(fabsf(pose.joint_deg[0] - starting_yaw_deg) < 0.1f);
	return 0;
}
