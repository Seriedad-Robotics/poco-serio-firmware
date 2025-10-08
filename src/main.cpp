#include <config.h>
#include <pid.h>
#include <motor.h>
#include <infrarred.h> 

PID pid(Kp, Ki, Kd);

Motor leftMotor(MOTOR_1_PWM, MOTOR_1_DIR_A, MOTOR_1_DIR_B);
Motor rightMotor(MOTOR_2_PWM, MOTOR_2_DIR_A, MOTOR_2_DIR_B);

Infrarred irSensors(IR_SENSOR_PINS, IR_SENSORS_QTY);

void setMotorsSpeed(int leftSpeed, int rightSpeed) {
    leftMotor.setSpeed(leftSpeed);
    rightMotor.setSpeed(rightSpeed);
}

void stopMotors() {
    leftMotor.stop();
    rightMotor.stop();
}

void calibrateIrSensors() {
  Serial.println("[Calibración] Calibrando sensores...");
  Serial.println("[Calibración] Mueve el robot sobre la línea");
  
  // Inicializar valores
  for (int i = 0; i < IR_SENSORS_QTY; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }
  
  // Calibrar durante 5 segundos
  unsigned long tiempoInicio = millis();
  while (millis() - tiempoInicio < 5000) {
    for (int i = 0; i < IR_SENSORS_QTY; i++) {
      int valor = irSensors.readSensor(i);
      
      if (valor < sensorMin[i]) sensorMin[i] = valor;
      if (valor > sensorMax[i]) sensorMax[i] = valor;
    }
    
    // Mover ligeramente para calibrar
    if ((millis() - tiempoInicio) % 1000 < 500) {
      setMotorsSpeed(100, -100);
    } else {
      setMotorsSpeed(-100, 100);
    }
    
    delay(10);
  }
  
  stopMotors();
  
  // Calcular umbrales
  for (int i = 0; i < IR_SENSORS_QTY; i++) {
    umbral[i] = (sensorMin[i] + sensorMax[i]) / 2;
  }
  
  Serial.println("Calibración completa!");
}

// // Calibración de sensores

// ============= CONFIGURACIÓN INICIAL =============
void setup() {
  Serial.begin(115200);

  // Inicializar motores
  leftMotor.init();
  rightMotor.init();

  // Inicializar sensores IR
  irSensors.init();

  // Calibración automática
  calibrateIrSensors();
}

// ============= BUCLE PRINCIPAL =============
void loop() {
  // Leer posición de la línea
  float posicion = leerLinea();
  
  // Calcular error (0 = centrado, -1000 a 1000 = desviación)
  error = posicion;
  
  // Control PID
  integral += error;
  integral = constrain(integral, -5000, 5000); // Anti-windup
  
  derivativo = error - errorAnterior;
  
  correccion = (Kp * error) + (Ki * integral) + (Kd * derivativo);
  
  errorAnterior = error;
  
  // Ajuste dinámico de velocidad según el error
  int velocidadActual = velocidadBase;
  float errorAbs = abs(error);
  
  if (errorAbs > 400) {
    // Curva cerrada - reducir velocidad
    velocidadActual = map(errorAbs, 400, 1000, velocidadBase, velocidadMinima);
  } else if (errorAbs < 100) {
    // Recta - aumentar velocidad
    velocidadActual = velocidadMaxima;
  }
  
  // Calcular velocidades de cada motor
  int velocidadIzq = velocidadActual + correccion;
  int velocidadDer = velocidadActual - correccion;
  
  // Limitar velocidades
  velocidadIzq = constrain(velocidadIzq, -255, 255);
  velocidadDer = constrain(velocidadDer, -255, 255);
  
  // Aplicar velocidades a los motores
  moverMotores(velocidadIzq, velocidadDer);
  
  // Debug (comentar en competencia para mayor velocidad)
  // debugInfo(posicion, velocidadIzq, velocidadDer);
}

// ============= LECTURA DE SENSORES =============
float leerLinea() {
  int valores[NUM_SENSORES];
  int suma = 0;
  int pesoTotal = 0;
  bool lineaDetectada = false;
  
  // Leer todos los sensores
  for (int i = 0; i < NUM_SENSORES; i++) {
    valores[i] = analogRead(SENSOR_PINS[i]);
    
    // Normalizar (0 = blanco, 1000 = negro)
    valores[i] = map(valores[i], sensorMin[i], sensorMax[i], 0, 1000);
    valores[i] = constrain(valores[i], 0, 1000);
    
    if (valores[i] > 300) {
      lineaDetectada = true;
    }
  }
  
  // Si no se detecta línea, mantener última dirección
  if (!lineaDetectada) {
    return errorAnterior;
  }
  
  // Calcular posición ponderada
  for (int i = 0; i < NUM_SENSORES; i++) {
    int peso = i * 1000; // Peso de posición
    suma += valores[i] * peso;
    pesoTotal += valores[i];
  }
  
  if (pesoTotal == 0) {
    return errorAnterior;
  }
  
  // Calcular posición (-1000 a 1000, 0 = centro)
  float posicion = (float)suma / (float)pesoTotal;
  posicion = posicion - ((NUM_SENSORES - 1) * 1000 / 2);
  
  return posicion;
}

// ============= FUNCIONES DE DEBUG =============
void debugInfo(float posicion, int velIzq, int velDer) {
  Serial.print("Pos: ");
  Serial.print(posicion);
  Serial.print(" | Error: ");
  Serial.print(error);
  Serial.print(" | VelIzq: ");
  Serial.print(velIzq);
  Serial.print(" | VelDer: ");
  Serial.println(velDer);
}

// ============= FUNCIONES AVANZADAS =============

// Detección de marcas especiales (inicio/fin)
bool detectarMarca() {
  int sensoresActivos = 0;
  for (int i = 0; i < NUM_SENSORES; i++) {
    int valor = analogRead(SENSOR_PINS[i]);
    if (valor > umbral[i]) {
      sensoresActivos++;
    }
  }
  
  // Si todos los sensores detectan negro = marca
  return (sensoresActivos >= NUM_SENSORES - 1);
}

// Función para ajuste adaptativo de PID
void ajustarPID(float errorPromedio) {
  // Aumentar Kp en curvas, reducir en rectas
  if (abs(errorPromedio) > 300) {
    Kp = 40.0;
    Kd = 30.0;
  } else {
    Kp = 35.0;
    Kd = 25.0;
  }
}