#ifndef MOTION_ESTIMATOR_H
#define MOTION_ESTIMATOR_H

#include <stdbool.h>
#include "mpu_sensor.h"

struct motion_estimate {
    float ax;
    float ay;
    float az;

    float vx;
    float vy;
    float vz;

    float x;
    float y;
    float z;
};

void motion_estimator_init(void);

void motion_estimator_update(const struct imu_message *imu,
                             float dt,
                             bool stationary,
                             bool gps_available);

void motion_estimator_get(struct motion_estimate *estimate);

bool motion_estimator_is_moving(void);

/* Update movement state and return whether this IMU sample is stationary. */
bool motion_estimator_update_motion_detection(const struct imu_message *imu,
                                              bool log_state_changes);

#endif /* MOTION_ESTIMATOR_H */