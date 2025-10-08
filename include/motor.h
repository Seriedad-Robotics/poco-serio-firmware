/**
 * Controlador para motor con doble puente H (TB6612FNG)
 */
#include <config.h>

/**
 * Handler para motor
 * @param pwmPin Pin PWM para velocidad
 * @param dirAPin Pin de dirección A
 * @param dirBPin Pin de dirección B
 */
class Motor {
    public:
        Motor(int pwmPin, int dirAPin, int dirBPin) : _pwmPin(pwmPin), _pinA(dirAPin), _pinB(dirBPin) {}
        void setSpeed(int speed);
        void stop();
        void init();
    private:
        int _pinA;
        int _pinB;
        int _pwmPin;
        int _stbyPin = BRIDGE_STBY;
};

/**
 * Inicializa los pines del motor
 */
void Motor::init() {
    pinMode(_pwmPin, OUTPUT);
    pinMode(_pinA, OUTPUT);
    pinMode(_pinB, OUTPUT);
    pinMode(_stbyPin, OUTPUT);
    digitalWrite(_stbyPin, HIGH); // Activar puente H
}

/**
 * Establece la velocidad del motor
 * @param speed Velocidad (-255 a 255)
 */
void Motor::setSpeed(int speed) {
    if (speed > 0) {
        analogWrite(_pwmPin, speed);
        digitalWrite(_pinA, HIGH);
        digitalWrite(_pinB, LOW);
    } else if (speed < 0) {
        analogWrite(_pwmPin, -speed);
        digitalWrite(_pinA, LOW);
        digitalWrite(_pinB, HIGH);
    } else {
        stop();
    }
    digitalWrite(_stbyPin, HIGH); // Activar puente H
}

/**
 * Detiene el motor
 */
void Motor::stop() {
    analogWrite(_pwmPin, 0);
    digitalWrite(_pinA, LOW);
    digitalWrite(_pinB, LOW);
    digitalWrite(_stbyPin, LOW); // Desactivar puente H
}