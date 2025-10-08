#include <Arduino.h>

/**
 * Handler para el array de sensores infrarrojos
 */
class Infrarred {
    private:
        const int* _pins;
        int* _lastValues;
        int _qty;
    public:
        Infrarred(const int* pins, int qty) : _pins(pins), _qty(qty) {
            _lastValues = new int[_qty];

            for (int i = 0; i < qty; i++) {
                _lastValues[i] = -1; // Inicializar con valor inválido
            }
        }

        ~Infrarred() {
            delete[] _lastValues;
        }

        int* readSensors();
        void init();
        int readSensor(int index);
};

/**
 * Inicializa los pines de los sensores como entradas
 */
void Infrarred::init() {
    for (int i = 0; i < _qty; i++) {
        pinMode(_pins[i], INPUT);
    }
}

/**
 * Lee un sensor específico y almacena el valor en el array
 * @param index Índice del sensor a leer
 * @returns Valor del sensor, si no se ha leído aún, devuelve -1
 */
int Infrarred::readSensor(int index) {
    if (index < 0 || index >= _qty) {
        return -1; // Índice inválido
    }
    _lastValues[index] = analogRead(_pins[index]);
    return _lastValues[index];
}

/**
 * Lee todos los sensores y almacena los valores en el array proporcionado
 * @returns Array con los valores de los sensores, si no se ha leído aún, devuelve -1
 */
int* Infrarred::readSensors() {
    for (int i = 0; i < _qty; i++) {
        _lastValues[i] = analogRead(_pins[i]);
    }

    return _lastValues;
}

