#include <math.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "motion_estimator.h"

#define DEFAULT_GRAVITY      9.80665f
#define DEG_TO_RAD           0.01745329252f
#define MAX_DT               0.2f

/* Fine deadband to filter out white noise only when stationary */
#define ACCEL_NOISE_FLOOR    0.18f

/* Strict stationary duration before locking velocity to zero (ZUPT) */
#define ZUPT_LOCK_TIME_S     0.18f

/* Physical safety boundary on the simulator grid (in meters) */
#define MAX_POS_M            50.0f

#define GYRO_MOVEMENT_THRESHOLD 2.0f
#define GYRO_IDLE_THRESHOLD     1.5f
#define ACCEL_REST_MAGNITUDE    9.81f
#define ACCEL_MOVEMENT_DELTA    0.22f
#define ACCEL_IDLE_DELTA        0.18f
#define MOVEMENT_PERSISTENCE_MS 500
#define IDLE_PERSISTENCE_MS     2000

static struct motion_estimate estimate;

/* Gravity bias in the world frame learned while stationary */
static float bias_world_ax = 0.0f;
static float bias_world_ay = 0.0f;
static float bias_world_az = DEFAULT_GRAVITY;

/* Heading (Yaw) reference captured at initialization / reset */
static float ref_yaw_deg = 0.0f;
static bool ref_yaw_initialized = false;

static float zupt_timer_s = 0.0f;
static bool state_initialized = false;
static bool previous_gps_available = false;
static bool motion_active = false;
static int64_t movement_start_ms = 0;
static int64_t idle_start_ms = 0;

static float clamp_pos(float val)
{
    if (val > MAX_POS_M) {
        return MAX_POS_M;
    }
    if (val < -MAX_POS_M) {
        return -MAX_POS_M;
    }
    return val;
}

void motion_estimator_init(void)
{
    memset(&estimate, 0, sizeof(estimate));
    bias_world_ax = 0.0f;
    bias_world_ay = 0.0f;
    bias_world_az = DEFAULT_GRAVITY;
    ref_yaw_deg = 0.0f;
    ref_yaw_initialized = false;
    zupt_timer_s = 0.0f;
    state_initialized = false;
    previous_gps_available = false;
}

bool motion_estimator_update_motion_detection(const struct imu_message *imu,
                                              bool log_state_changes)
{
    if (imu == NULL) {
        return false;
    }

    const struct mpu6050_data *m = &imu->measurements;
    float gyro_magnitude = sqrtf(m->gx * m->gx +
                                 m->gy * m->gy +
                                 m->gz * m->gz);
    float accel_magnitude = sqrtf(m->ax * m->ax +
                                  m->ay * m->ay +
                                  m->az * m->az);
    float accel_delta = fabsf(accel_magnitude - ACCEL_REST_MAGNITUDE);

    bool movement_detected =
        (gyro_magnitude > GYRO_MOVEMENT_THRESHOLD) ||
        (accel_delta > ACCEL_MOVEMENT_DELTA);

    bool stationary =
        (gyro_magnitude < GYRO_IDLE_THRESHOLD) &&
        (accel_delta < ACCEL_IDLE_DELTA);

    int64_t now = k_uptime_get();

    if (!motion_active) {
        idle_start_ms = 0;

        if (movement_detected) {
            if (movement_start_ms == 0) {
                movement_start_ms = now;
            }

            if (now - movement_start_ms >= MOVEMENT_PERSISTENCE_MS) {
                motion_active = true;
                movement_start_ms = 0;
                if (log_state_changes) {
                    printk("[MOTION] Movement detected\n");
                }
            }
        } else {
            movement_start_ms = 0;
        }
    } else {
        movement_start_ms = 0;

        if (stationary) {
            if (idle_start_ms == 0) {
                idle_start_ms = now;
            }

            if (now - idle_start_ms >= IDLE_PERSISTENCE_MS) {
                motion_active = false;
                idle_start_ms = 0;
                if (log_state_changes) {
                    printk("[MOTION] Movement stopped\n");
                }
            }
        } else {
            idle_start_ms = 0;
        }
    }

    return stationary;
}

void motion_estimator_update(const struct imu_message *imu,
                             float dt,
                             bool stationary,
                             bool gps_available)
{
    if (imu == NULL || dt <= 0.0f || dt > MAX_DT) {
        return;
    }

    if (!state_initialized || gps_available != previous_gps_available) {
        /* Define local origin at startup and whenever GPS fix status changes */
        memset(&estimate, 0, sizeof(estimate));
        ref_yaw_deg = imu->yaw;
        ref_yaw_initialized = true;
        zupt_timer_s = 0.0f;
        state_initialized = true;
        previous_gps_available = gps_available;
    }

    if (gps_available) {
        return;
    }

    /* Lock the initial yaw as the +X reference axis for the simulator */
    if (!ref_yaw_initialized) {
        ref_yaw_deg = imu->yaw;
        ref_yaw_initialized = true;
    }

    float relative_yaw = imu->yaw - ref_yaw_deg;

    float roll  = imu->roll     * DEG_TO_RAD;
    float pitch = imu->pitch    * DEG_TO_RAD;
    float yaw   = relative_yaw  * DEG_TO_RAD;

    float cr = cosf(roll);
    float sr = sinf(roll);
    float cp = cosf(pitch);
    float sp = sinf(pitch);
    float cy = cosf(yaw);
    float sy = sinf(yaw);

    float ax = imu->measurements.ax;
    float ay = imu->measurements.ay;
    float az = imu->measurements.az;

    /* Project sensor frame measurements into the reference-aligned world frame */
    float world_ax =
        (cy * cp) * ax +
        (cy * sp * sr - sy * cr) * ay +
        (cy * sp * cr + sy * sr) * az;

    float world_ay =
        (sy * cp) * ax +
        (sy * sp * sr + cy * cr) * ay +
        (sy * sp * cr - cy * sr) * az;

    float world_az =
        (-sp) * ax +
        (cp * sr) * ay +
        (cp * cr) * az;

    /* Learn residual bias across all 3 axes only when completely stationary */
    if (stationary) {
        bias_world_ax = 0.92f * bias_world_ax + 0.08f * world_ax;
        bias_world_ay = 0.92f * bias_world_ay + 0.08f * world_ay;
        bias_world_az = 0.92f * bias_world_az + 0.08f * world_az;
    }

    /* Net linear acceleration */
    float lin_ax = world_ax - bias_world_ax;
    float lin_ay = world_ay - bias_world_ay;
    float lin_az = world_az - bias_world_az;

    /* Filter out noise floor when stationary */
    if (stationary) {
        if (fabsf(lin_ax) < ACCEL_NOISE_FLOOR) {
            lin_ax = 0.0f;
        }
        if (fabsf(lin_ay) < ACCEL_NOISE_FLOOR) {
            lin_ay = 0.0f;
        }
        if (fabsf(lin_az) < ACCEL_NOISE_FLOOR) {
            lin_az = 0.0f;
        }
    }

    estimate.ax = lin_ax;
    estimate.ay = lin_ay;
    estimate.az = lin_az;

    /* Confirmed stop detection (ZUPT): resets velocity to 0 while keeping position (x, y, z) */
    if (stationary && lin_ax == 0.0f && lin_ay == 0.0f && lin_az == 0.0f) {
        zupt_timer_s += dt;
        if (zupt_timer_s >= ZUPT_LOCK_TIME_S) {
            estimate.vx = 0.0f;
            estimate.vy = 0.0f;
            estimate.vz = 0.0f;
            return;
        }
    } else {
        zupt_timer_s = 0.0f;
    }

    /* Symmetric trapezoidal integration (without artificial damping during motion) */
    float prev_vx = estimate.vx;
    float prev_vy = estimate.vy;
    float prev_vz = estimate.vz;

    estimate.vx += lin_ax * dt;
    estimate.vy += lin_ay * dt;
    estimate.vz += lin_az * dt;

    /* Update cumulative position relative to the reference */
    estimate.x = clamp_pos(estimate.x + 0.5f * (prev_vx + estimate.vx) * dt);
    estimate.y = clamp_pos(estimate.y + 0.5f * (prev_vy + estimate.vy) * dt);
    estimate.z = clamp_pos(estimate.z + 0.5f * (prev_vz + estimate.vz) * dt);
}

void motion_estimator_get(struct motion_estimate *output)
{
    if (output != NULL) {
        *output = estimate;
    }
}

bool motion_estimator_is_moving(void)
{
    return motion_active;
}