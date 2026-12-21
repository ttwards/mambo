/* SPDX-License-Identifier: Apache-2.0 */

#include <math.h>
#include <mambo/urdf.h>
#include <zephyr/drivers/chassis.h>
#include <zephyr/drivers/motor.h>
#include <zephyr/ztest.h>

#define BASE         DT_NODELABEL(chassis)
#define DEV          DEVICE_DT_GET(BASE)
#define MOTOR(label) ((struct motor *)DEVICE_DT_GET(DT_NODELABEL(label))->data)
#define EPS          1e-5f

BUILD_ASSERT(MAMBO_URDF_HAS(BASE, offset_geometry));
BUILD_ASSERT(!MAMBO_URDF_HAS(BASE, rolling_fk));
BUILD_ASSERT(MAMBO_URDF_HAS(DT_NODELABEL(fl), wheel_offset));
BUILD_ASSERT(!MAMBO_URDF_HAS(DT_NODELABEL(rl), wheel_offset));

struct motor {
	motor_status_t actual;
	motor_setpoint_t command;
};

static int read_motor(const struct device *dev, motor_status_t *status)
{
	*status = ((struct motor *)dev->data)->actual;
	return 0;
}

static int write_motor(const struct device *dev, motor_setpoint_t *command)
{
	((struct motor *)dev->data)->command = *command;
	return 0;
}

static const struct motor_driver_api motor_api = {.motor_get = read_motor,
						  .motor_set = write_motor};

#define DT_DRV_COMPAT dji_motor
#define DEFINE_MOTOR(inst)                                                                         \
	static struct motor motor_##inst = {.actual.online = true};                                \
	DEVICE_DT_INST_DEFINE(inst, NULL, NULL, &motor_##inst, NULL, POST_KERNEL, 80, &motor_api);

DT_INST_FOREACH_STATUS_OKAY(DEFINE_MOTOR)

void cchassis_resolve(chassis_data_t *data, const chassis_cfg_t *cfg);

static struct motor *const steer[] = {MOTOR(srr), MOTOR(sfl), MOTOR(sfr), MOTOR(srl)};
static struct motor *const drive[] = {MOTOR(drr), MOTOR(dfl), MOTOR(dfr), MOTOR(drl)};
static chassis_data_t state;

static void *setup(void)
{
	/* Let the thread start, then step the same resolver synchronously. */
	k_msleep(120);
	chassis_set_enabled(DEV, false);
	k_msleep(10);
	return NULL;
}

static void reset(void *fixture)
{
	ARG_UNUSED(fixture);
	state = (chassis_data_t){0};
	for (size_t i = 0; i < ARRAY_SIZE(steer); i++) {
		*steer[i] = (struct motor){.actual.online = true};
		*drive[i] = (struct motor){.actual.online = true};
	}
	MOTOR(sfr)->actual.angle = 345;
}

static void resolve(float vx, float vy, float yaw)
{
	state.set_status = (chassis_status_t){.speedX = -vy, .speedY = vx, .gyro = yaw};
	cchassis_resolve(&state, DEV->config);
}

static void check_twist(float vx, float vy, float yaw)
{
	zassert_within(state.chassis_status.speedX, vx, EPS);
	zassert_within(state.chassis_status.speedY, vy, EPS);
	zassert_within(state.chassis_status.gyro, yaw, EPS);
}

ZTEST(offset, test_steering_alone)
{
	/* FR has a -50 mm lateral offset, a -Z axis and two inverted motors.
	 * A +2 rad/s fork rotation needs +0.10 m/s at the wheel, even at rest.
	 */
	MOTOR(sfr)->actual.rpm = RADPS2RPM(2.0f);
	MOTOR(dfr)->actual.rpm = -RADPS2RPM(0.1f / 0.05f);
	resolve(0, 0, 0);
	check_twist(0, 0, 0);
	zassert_within(MOTOR(dfr)->command.rpm, -RADPS2RPM(2.0f), EPS);
}

ZTEST(offset, test_short_branch_and_zero_drive)
{
	/* For FR the yaw term adds +0.05 m/s to either signed root. */
	resolve(-1.2f, -0.25f, 1);
	zassert_within(MOTOR(dfr)->command.rpm, RADPS2RPM(0.95f / 0.05f), 1e-4f);
	resolve(-0.23f, -0.29f, 1);
	zassert_within(MOTOR(dfr)->command.rpm, 0, 1e-4f);
	/* A zero rolling speed still requires steering. */
	zassert_within(MOTOR(sfr)->command.angle + 15, 53.1301f, 1e-3f);
}

ZTEST(offset, test_mixed_motion)
{
	/* Check both components of the physical wheel velocity independently
	 * before feeding the resulting motor commands back to the estimator.
	 */
	const float px[] = {-0.25f, 0.25f, 0.25f, -0.25f};
	const float py[] = {-0.2f, 0.2f, -0.2f, 0.2f};
	const float dx[] = {-0.02f, -0.03f, 0, 0};
	const float dy[] = {0, 0.04f, -0.05f, 0};
	const float rates[] = {0.7f, -1.5f, 2, 0};
	const float twists[][3] = {{1, 0, 0}, {0, 0, 1}, {-0.8f, 0.4f, -1.2f}};

	for (size_t k = 0; k < ARRAY_SIZE(twists); k++) {
		float vx = twists[k][0], vy = twists[k][1], yaw = twists[k][2];

		for (size_t i = 0; i < ARRAY_SIZE(steer); i++) {
			steer[i]->actual.rpm = RADPS2RPM(i == 0 ? -rates[i] : rates[i]);
		}
		resolve(vx, vy, yaw);
		for (size_t i = 0; i < ARRAY_SIZE(steer); i++) {
			float raw = steer[i]->command.angle;
			float angle = i == 0 ? -raw : (i == 2 ? raw + 15 : raw);
			float c = cosf(angle * PI / 180), s = sinf(angle * PI / 180);
			float speed = RPM2RADPS(drive[i]->command.rpm) * (i == 2 ? -0.05f : 0.05f);
			float h = yaw + rates[i];

			zassert_within(speed * (i == 1 ? -s : c),
				       vx - yaw * py[i] - h * (s * dx[i] + c * dy[i]), EPS);
			zassert_within(speed * (i == 1 ? c : s),
				       vy + yaw * px[i] + h * (c * dx[i] - s * dy[i]), EPS);
			steer[i]->actual.angle = fmodf(raw + 360, 360);
			drive[i]->actual.rpm = drive[i]->command.rpm;
		}
		resolve(vx, vy, yaw);
		check_twist(vx, vy, yaw);
	}
}

ZTEST(offset, test_infeasible_lateral_velocity)
{
	/* FL needs 0.08 m/s sideways but its pivot moves at only 0.01 m/s.
	 * The closest heading is perpendicular. Only the -h * left term remains.
	 */
	MOTOR(sfl)->actual.rpm = RADPS2RPM(2.0f);
	resolve(0, 0.01f, 0);
	zassert_within(MOTOR(sfl)->command.angle, 90, 1e-3f);
	zassert_within(MOTOR(dfl)->command.rpm, -RADPS2RPM(0.06f / 0.05f), EPS);
}

ZTEST(offset, test_coincident_centres)
{
	chassis_cfg_t cfg = *(const chassis_cfg_t *)DEV->config;
	/* Put each pivot opposite its zero-angle displacement. */
	const float right[] = {0, 0.04f, -0.05f, 0};
	const float forward[] = {0.02f, 0.03f, 0, 0};

	for (size_t i = 0; i < ARRAY_SIZE(steer); i++) {
		cfg.pos_X_offset[i] = right[i];
		cfg.pos_Y_offset[i] = forward[i];
	}
	cchassis_resolve(&state, &cfg);
	zassert_true(isnan(state.chassis_status.speedX));
	zassert_true(isnan(state.chassis_status.speedY));
	zassert_true(isnan(state.chassis_status.gyro));
	MOTOR(srr)->actual.angle = 90;
	cchassis_resolve(&state, &cfg);
	check_twist(0, 0, 0);
}

ZTEST(offset, test_missing_rate_and_recovery)
{
	MOTOR(sfl)->actual.rpm = NAN;
	resolve(1, 0, 0);
	zassert_true(isnan(state.chassis_status.gyro));
	for (size_t i = 0; i < ARRAY_SIZE(drive); i++) {
		zassert_equal(drive[i]->command.target, MOTOR_TARGET_SPEED);
		zassert_equal(drive[i]->command.rpm, 0);
	}
	MOTOR(sfl)->actual.rpm = 0;
	MOTOR(dfr)->actual.online = false;
	resolve(1, 0, 0);
	zassert_true(isnan(state.chassis_status.speedX));
	MOTOR(dfr)->actual.online = true;
	MOTOR(srl)->actual.rpm = NAN; /* A centred wheel needs no steering rate. */
	resolve(0, 0, 0);
	check_twist(0, 0, 0);
}

ZTEST_SUITE(offset, NULL, setup, reset, NULL, NULL);
