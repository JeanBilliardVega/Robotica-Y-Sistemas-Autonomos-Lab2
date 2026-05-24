#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/distance_sensor.h>
#include <stdio.h>
#include <math.h>

#define TIME_STEP 64
#define MAX_SPEED 6.28
#define WHEEL_RADIUS 0.0205
#define AXLE_LENGTH 0.052
#define OBSTACLE_RAW_THRESHOLD 250   // ← Cambiado: ahora si raw > 300 hay obstáculo

// Filtro de Kalman 1D (para valores raw)
typedef struct {
    double raw_est;
    double P, Q, R;
} Kalman;

void kalman_init(Kalman *k, double raw0) {
    k->raw_est = raw0;
    k->P = 1.0;
    k->Q = 0.01;
    k->R = 0.05;
}

void kalman_predict(Kalman *k, double delta_raw) {
    k->P += k->Q;
}

void kalman_update(Kalman *k, double z) {
    double K = k->P / (k->P + k->R);
    k->raw_est += K * (z - k->raw_est);
    k->P *= (1.0 - K);
}

int main(int argc, char **argv) {
    wb_robot_init();

    WbDeviceTag left_motor = wb_robot_get_device("left wheel motor");
    WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
    wb_motor_set_position(left_motor, INFINITY);
    wb_motor_set_position(right_motor, INFINITY);

    WbDeviceTag left_encoder = wb_robot_get_device("left wheel sensor");
    WbDeviceTag right_encoder = wb_robot_get_device("right wheel sensor");
    wb_position_sensor_enable(left_encoder, TIME_STEP);
    wb_position_sensor_enable(right_encoder, TIME_STEP);

    WbDeviceTag ps_left = wb_robot_get_device("ps7");
    WbDeviceTag ps_right = wb_robot_get_device("ps0");
    wb_distance_sensor_enable(ps_left, TIME_STEP);
    wb_distance_sensor_enable(ps_right, TIME_STEP);

    Kalman kalman;
    kalman_init(&kalman, 50.0);  // valor bajo = sin obstáculo

    double prev_left_enc = 0.0, prev_right_enc = 0.0;
    wb_robot_step(TIME_STEP);
    prev_left_enc = wb_position_sensor_get_value(left_encoder);
    prev_right_enc = wb_position_sensor_get_value(right_encoder);

    enum { FORWARD, TURNING, COOLDOWN } state = FORWARD;
    int turn_counter = 0, cooldown_counter = 0;
    int TURN_DURATION = 18, COOLDOWN_STEPS = 20;
    double forward_speed = 3.0, turn_speed = 4.0;

    printf("Umbral: raw > %d = obstáculo\n", OBSTACLE_RAW_THRESHOLD);

    while (wb_robot_step(TIME_STEP) != -1) {
        double left_enc = wb_position_sensor_get_value(left_encoder);
        double right_enc = wb_position_sensor_get_value(right_encoder);
        prev_left_enc = left_enc;
        prev_right_enc = right_enc;

        double rawL = wb_distance_sensor_get_value(ps_left);
        double rawR = wb_distance_sensor_get_value(ps_right);
        double raw_max = (rawL > rawR) ? rawL : rawR;

        kalman_predict(&kalman, 0);
        if (rawL > 20 && rawR > 20) kalman_update(&kalman, raw_max);
        double raw_est = kalman.raw_est;

        static int log_cnt = 0;
        if (++log_cnt >= 10) {
            log_cnt = 0;
            printf("raw_est=%.0f | raw L=%.0f R=%.0f | state=%d\n", raw_est, rawL, rawR, state);
        }

        if (state == FORWARD) {
            // Cambio clave: detectar cuando raw_est o raw_max es MAYOR al umbral
            if (raw_est > OBSTACLE_RAW_THRESHOLD || raw_max > OBSTACLE_RAW_THRESHOLD) {
                printf("Obstáculo! raw_max=%.0f -> Girando\n", raw_max);
                state = TURNING;
                turn_counter = TURN_DURATION;
                wb_motor_set_velocity(left_motor, 0);
                wb_motor_set_velocity(right_motor, 0);
            } else {
                wb_motor_set_velocity(left_motor, forward_speed);
                wb_motor_set_velocity(right_motor, forward_speed);
            }
        }
        else if (state == TURNING) {
            if (turn_counter > 0) {
                wb_motor_set_velocity(left_motor,  turn_speed);
                wb_motor_set_velocity(right_motor, -turn_speed);
                turn_counter--;
            } else {
                state = COOLDOWN;
                cooldown_counter = COOLDOWN_STEPS;
                printf("Giro completado. Avanzando sin detectar.\n");
                kalman_init(&kalman, 50.0);
            }
        }
        else if (state == COOLDOWN) {
            if (cooldown_counter > 0) {
                wb_motor_set_velocity(left_motor, forward_speed);
                wb_motor_set_velocity(right_motor, forward_speed);
                cooldown_counter--;
            } else {
                state = FORWARD;
                printf("Reactivando detección.\n");
            }
        }
    }

    wb_robot_cleanup();
    return 0;
}