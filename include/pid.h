/**
 * Handler para corrección PID
 * @param p Ganancia proporcional
 * @param i Ganancia integral
 * @param d Ganancia derivativa
 */
class PID {
    public:
        PID(float p, float i, float d) : Kp(p), Ki(i), Kd(d), prevError(0), integral(0) {}
    
        /**
         * Calcula la salida del PID
         * @param setpoint Valor objetivo
         * @param measured Valor medido
         * @param dt Intervalo de tiempo desde la última llamada (en segundos)
         * @return Valor de corrección
         */
        float compute(float setpoint, float measured, float dt) {
            float error = setpoint - measured;
            integral += error * dt;
            float derivative = (error - prevError) / dt;
            prevError = error;
            return (Kp * error) + (Ki * integral) + (Kd * derivative);
        }
    
    private:
        float Kp;
        float Ki;
        float Kd;
        float prevError;
        float integral;
};