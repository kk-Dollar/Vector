# pragma once

/* 
 * Motor Driver for Two-Wheel Robot with L298N Motor Driver
 * 
 * Pin Configuration:
 * Motor A (Left):  ENA (PWM) -> GPIO 14, IN1 -> GPIO 27, IN2 -> GPIO 26
 * Motor B (Right): ENB (PWM) -> GPIO 12, IN3 -> GPIO 25, IN4 -> GPIO 33
 */

void motor_driver_init(void);
void motor_driver_set_velocity(double left_rad_s, double right_rad_s);
void motor_driver_stop(void);
void motor_driver_test(void);