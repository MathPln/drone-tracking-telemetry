
#ifndef SIMU_PROTOCOL_H
#define SIMU_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

#include "gps_sensor.h"
#include "ldr_sensor.h"
#include "mpu_sensor.h"
#include "temp_hum_sensor.h"

/* SIMU frame dimensions */
#define SIMU_FRAME_LENGTH       221U
#define SIMU_FRAME_BUFFER_SIZE  (SIMU_FRAME_LENGTH + 1U)

#define SIMU_FLAG_GPS_INVALID       0x0002U
#define SIMU_FLAG_INERTIAL_ESTIMATE 0x0040U
#define SIMU_FLAG_IMU_ERROR         0x0001U
#define SIMU_FLAG_LDR_ERROR         0x0004U
#define SIMU_FLAG_ENV_ERROR         0x0008U
#define SIMU_FLAG_CRASH             0x0010U

/* Data required to generate one SIMU frame */
struct simu_data {
    uint16_t sequence;
    uint64_t timestamp_ms;

    struct gps_data gps;
    struct imu_message imu;
    struct ldr_data ldr;
    struct env_data env;

    /* Local position and velocity */
    float x, y, z;
    float vx, vy, vz;

    /* Tracker state: IDLE____, FLYING__, or PROBLEM_ */
    const char *state;

    /* 16-bit status flags */
    uint16_t flags;
};

/* Build one complete ASCII SIMU frame */
int simu_build_frame(const struct simu_data *data,
                     char *buffer,
                     size_t buffer_size);

uint16_t simu_build_flags(bool gps_ok,
                          bool imu_fault,
                          bool gps_fault,
                          bool ldr_fault,
                          bool env_fault,
                          bool crash_active);

#endif /* SIMU_PROTOCOL_H */
