#include <Arduino.h>

// Configuración de motores
#define MOTOR_1_PWM 5
#define MOTOR_1_DIR_A 4
#define MOTOR_1_DIR_B 3

#define MOTOR_2_PWM 6
#define MOTOR_2_DIR_A 7
#define MOTOR_2_DIR_B 8

#define BRIDGE_STBY 9

// Configuración de IRs
const int IR_SENSOR_PINS[] = {A0, A1, A2, A3, A4, A5, A6, A7};
const int IR_SENSORS_QTY = 8;

// Configuración de velocidades
int velocidadBase = 180;
int velocidadMaxima = 255;
int velocidadMinima = 100;

// Corrección PID
float Kp = 35.0;    // Proporcional - Respuesta inmediata
float Ki = 0.01;    // Integral - Corrige error acumulado
float Kd = 25.0;    // Derivativo - Anticipación y suavizado

// Configuración de sensores
int sensorMin[IR_SENSORS_QTY];
int sensorMax[IR_SENSORS_QTY];
int umbral[IR_SENSORS_QTY];
