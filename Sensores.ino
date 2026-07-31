#include <Wire.h>
#include <Adafruit_INA219.h>
#include "HX711.h"
#include <math.h>

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

// ===================== PINES =====================
const uint8_t PIN_HX_DT = 32;
const uint8_t PIN_HX_SCK = 33;
const uint8_t PIN_ENCODER = 25;
const uint8_t PIN_NTC = 39;
const uint8_t PIN_PWM = 14;
const uint8_t PIN_FASE1 = 13;
const uint8_t PIN_PARO = 15;
const uint8_t PIN_FASE2 = 23;
const uint8_t PIN_SDA = 21;
const uint8_t PIN_SCL = 22;

Adafruit_INA219 ina219;
HX711 balanza;

// ===================== ESTADOS =====================
enum Estado {
  LISTO,
  FASE1_TORQUE,
  ESPERANDO_FASE2,
  FASE2_VELOCIDAD,
  DETENIDO,
  FINALIZADO,
  ALARMA_TEMPERATURA
};

Estado estado = LISTO;
bool faseActiva = false;
uint8_t faseActual = 0; // 0 ninguna, 1 torque, 2 velocidad

// ===================== PWM =====================
const uint32_t PWM_FREQ = 1000;
const uint8_t PWM_RES = 8;
const uint8_t PWM_CANAL = 0;
const uint8_t nivelesPWM[] = {25, 50, 75, 100};
const uint32_t duracionEtapa[] = {5000, 5000, 5000, 5000};
const uint8_t NUM_ETAPAS = 4;
uint8_t etapa = 0;
uint8_t pwmActual = 0;
uint32_t inicioFase = 0;
uint32_t inicioEtapa = 0;
uint32_t finFase = 0;

// ===================== ENCODER =====================
const float PULSOS_POR_REV = 20.0f;
volatile uint32_t pulsos = 0;
uint32_t pulsosPrevios = 0;
uint32_t tiempoEncoderPrevio = 0;
const uint32_t INTERVALO_ENCODER = 500;
float rpm = 0.0f;
float velocidadAngular = 0.0f;

// ===================== HX711 =====================
const float FACTOR_HX711 = 393.3f;
const float GRAVEDAD = 9.80665f;
bool hxDisponible = false;
float brazoCm = 10.0f;
float brazoM = 0.10f;
float masaG = 0.0f;
float fuerzaN = 0.0f;
float torqueNm = 0.0f;
const float SIGNO_TORQUE = 1.0f; // usa -1.0 si sale invertido

// ===================== INA219 =====================
bool inaDisponible = false;
const float R_SHUNT = 0.1f;
const float ZONA_MUERTA_A = 0.001f;
const uint32_t REINTENTO_INA_MS = 2000;
uint32_t ultimoReintentoINA = 0;
float voltaje = 0.0f;
float corriente = 0.0f;
float potenciaElectrica = 0.0f;

// ===================== NTC =====================
const float R_SERIE = 10000.0f;
const float R_NOMINAL = 10000.0f;
const float T_NOMINAL = 25.0f;
const float BETA = 3950.0f;
const int ADC_MAX = 4095;
const float LIMITE_DELTA_T = 20.0f;
float temperaturaInicial = 0.0f;
float temperatura = 0.0f;
float deltaT = 0.0f;
bool tempBaseDefinida = false;

// Se calcula en MATLAB combinando ambas fases por nivel PWM.
float potenciaMecanica = 0.0f;

// ===================== SERIAL =====================
const uint32_t INTERVALO_ENVIO = 200;
uint32_t ultimoEnvio = 0;

// ===================== BOTONES =====================
struct Boton {
  uint8_t pin;
  bool lecturaAnterior;
  bool estable;
  uint32_t ultimoCambio;
};

Boton bFase1 = {PIN_FASE1, HIGH, HIGH, 0};
Boton bParo  = {PIN_PARO, HIGH, HIGH, 0};
Boton bFase2 = {PIN_FASE2, HIGH, HIGH, 0};
const uint32_t ANTIRREBOTE = 50;

void IRAM_ATTR contarPulso() {
  pulsos++;
}

const char* nombreEstado() {
  switch (estado) {
    case LISTO: return "LISTO";
    case FASE1_TORQUE: return "FASE1_TORQUE";
    case ESPERANDO_FASE2: return "ESPERANDO_FASE2";
    case FASE2_VELOCIDAD: return "FASE2_VELOCIDAD";
    case DETENIDO: return "DETENIDO";
    case FINALIZADO: return "FINALIZADO";
    case ALARMA_TEMPERATURA: return "ALARMA_TEMPERATURA";
    default: return "DESCONOCIDO";
  }
}

void evento(const char* texto) {
  Serial.print("EVENTO,");
  Serial.println(texto);
}

void aplicarPWM(uint8_t porcentaje) {
  porcentaje = constrain(porcentaje, 0, 100);
  pwmActual = porcentaje;
  uint32_t duty = map(porcentaje, 0, 100, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_PWM, duty);
#else
  ledcWrite(PWM_CANAL, duty);
#endif
}

void configurarPWM() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM, PWM_FREQ, PWM_RES);
#else
  ledcSetup(PWM_CANAL, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_PWM, PWM_CANAL);
#endif
  aplicarPWM(0);
}

float leerNTC() {
  int adc = analogRead(PIN_NTC);
  if (adc <= 0 || adc >= ADC_MAX) return NAN;

  float rNTC = R_SERIE * ((float)adc / ((float)ADC_MAX - adc));
  if (rNTC <= 0.0f) return NAN;

  float invT = log(rNTC / R_NOMINAL) / BETA;
  invT += 1.0f / (T_NOMINAL + 273.15f);
  return (1.0f / invT) - 273.15f;
}

void actualizarTemperatura() {
  float t = leerNTC();
  if (!isnan(t)) {
    temperatura = t;
    deltaT = tempBaseDefinida ? temperatura - temperaturaInicial : 0.0f;
  }
}

void reiniciarEncoder() {
  noInterrupts();
  pulsos = 0;
  interrupts();
  pulsosPrevios = 0;
  tiempoEncoderPrevio = millis();
  rpm = 0.0f;
  velocidadAngular = 0.0f;
}

void actualizarEncoder() {
  if (!faseActiva || faseActual != 2) {
    rpm = 0.0f;
    velocidadAngular = 0.0f;
    return;
  }

  uint32_t ahora = millis();
  if (ahora - tiempoEncoderPrevio < INTERVALO_ENCODER) return;

  uint32_t actuales;
  noInterrupts();
  actuales = pulsos;
  interrupts();

  uint32_t diferencia = actuales - pulsosPrevios;
  float dt = (ahora - tiempoEncoderPrevio) / 1000.0f;

  if (dt > 0.0f) {
    float revoluciones = diferencia / PULSOS_POR_REV;
    rpm = (revoluciones / dt) * 60.0f;
    velocidadAngular = rpm * 2.0f * PI / 60.0f;
  }

  pulsosPrevios = actuales;
  tiempoEncoderPrevio = ahora;
}

void actualizarHX711() {
  if (!faseActiva || faseActual != 1) {
    masaG = 0.0f;
    fuerzaN = 0.0f;
    torqueNm = 0.0f;
    return;
  }

  if (!hxDisponible || !balanza.is_ready()) return;

  masaG = balanza.get_units(3);
  if (fabs(masaG) < 0.5f) masaG = 0.0f;

  fuerzaN = (masaG / 1000.0f) * GRAVEDAD;
  torqueNm = SIGNO_TORQUE * fuerzaN * brazoM;
}

void hacerTara() {
  if (faseActiva) {
    Serial.println("ERROR,TARA_NO_PERMITIDA_DURANTE_FASE");
    return;
  }
  if (!hxDisponible || !balanza.wait_ready_timeout(2000)) {
    Serial.println("ERROR,HX711_NO_DISPONIBLE");
    return;
  }

  aplicarPWM(0);
  balanza.tare(20);
  masaG = 0.0f;
  fuerzaN = 0.0f;
  torqueNm = 0.0f;
  evento("TARA_REALIZADA");
}

void actualizarINA219() {
  if (!inaDisponible) {
    uint32_t ahora = millis();
    if (ahora - ultimoReintentoINA >= REINTENTO_INA_MS) {
      ultimoReintentoINA = ahora;
      inaDisponible = ina219.begin();
      if (inaDisponible) {
        ina219.setCalibration_32V_2A();
        evento("INA219_RECONECTADO");
      }
    }

    voltaje = 0.0f;
    corriente = 0.0f;
    potenciaElectrica = 0.0f;
    return;
  }

  float busV = ina219.getBusVoltage_V();
  float shuntmV = ina219.getShuntVoltage_mV();

  if (isnan(busV) || isnan(shuntmV)) {
    Serial.println("ERROR,LECTURA_INA219_INVALIDA");
    return;
  }

  float shuntV = shuntmV / 1000.0f;
  voltaje = busV + shuntV;
  corriente = fabs(shuntV / R_SHUNT);
  if (corriente < ZONA_MUERTA_A) corriente = 0.0f;
  potenciaElectrica = voltaje * corriente;
}

void configurarBrazo(float cm) {
  if (faseActiva) {
    Serial.println("ERROR,BRAZO_NO_MODIFICABLE_DURANTE_FASE");
    return;
  }
  if (cm <= 0.0f || cm > 100.0f) {
    Serial.println("ERROR,LONGITUD_BRAZO_INVALIDA");
    return;
  }

  brazoCm = cm;
  brazoM = cm / 100.0f;
  Serial.print("EVENTO,BRAZO_CONFIGURADO,");
  Serial.println(brazoCm, 2);
}

void prepararFase(uint8_t numero) {
  faseActual = numero;
  faseActiva = true;
  etapa = 0;
  inicioFase = millis();
  inicioEtapa = inicioFase;
  finFase = 0;
  potenciaMecanica = 0.0f;

  if (numero == 1) {
    rpm = 0.0f;
    velocidadAngular = 0.0f;
  } else {
    masaG = 0.0f;
    fuerzaN = 0.0f;
    torqueNm = 0.0f;
    reiniciarEncoder();
  }

  aplicarPWM(nivelesPWM[0]);
}

void iniciarFase1() {
  if (faseActiva) {
    Serial.println("AVISO,YA_HAY_UNA_FASE_ACTIVA");
    return;
  }
  if (estado != LISTO && estado != DETENIDO) {
    Serial.println("ERROR,FASE1_NO_PERMITIDA_EN_ESTADO_ACTUAL");
    return;
  }
  if (!hxDisponible) {
    Serial.println("ERROR,HX711_REQUERIDO_PARA_FASE1");
    return;
  }

  float t = leerNTC();
  if (isnan(t)) {
    Serial.println("ERROR,TEMPERATURA_NO_DISPONIBLE");
    return;
  }

  temperatura = t;
  temperaturaInicial = t;
  deltaT = 0.0f;
  tempBaseDefinida = true;
  estado = FASE1_TORQUE;
  prepararFase(1);

  Serial.print("EVENTO,FASE1_INICIADA,BRAZO_CM,");
  Serial.print(brazoCm, 2);
  Serial.print(",PWM,");
  Serial.println(pwmActual);
}

void iniciarFase2() {
  if (faseActiva) {
    Serial.println("AVISO,YA_HAY_UNA_FASE_ACTIVA");
    return;
  }
  if (estado != ESPERANDO_FASE2) {
    Serial.println("ERROR,PRIMERO_DEBE_COMPLETAR_FASE1");
    return;
  }

  estado = FASE2_VELOCIDAD;
  prepararFase(2);
  Serial.print("EVENTO,FASE2_INICIADA,PWM,");
  Serial.println(pwmActual);
}

void terminarFase() {
  uint8_t terminada = faseActual;
  aplicarPWM(0);
  faseActiva = false;
  faseActual = 0;
  finFase = millis();

  if (terminada == 1) {
    estado = ESPERANDO_FASE2;
    evento("FASE1_COMPLETADA");
    evento("MONTE_ENCODER_Y_PRESIONE_FASE2");
  } else if (terminada == 2) {
    estado = FINALIZADO;
    evento("FASE2_COMPLETADA");
    evento("ENSAYO_FINALIZADO");
  }
}

void detener(const char* motivo) {
  uint8_t faseDetenida = faseActual;
  aplicarPWM(0);
  faseActiva = false;
  faseActual = 0;
  finFase = millis();
  estado = DETENIDO;
  rpm = 0.0f;
  velocidadAngular = 0.0f;
  potenciaMecanica = 0.0f;

  Serial.print("EVENTO,PRUEBA_DETENIDA,MOTIVO,");
  Serial.print(motivo);
  Serial.print(",FASE,");
  Serial.println(faseDetenida);
}

void detenerPorTemperatura() {
  uint8_t faseDetenida = faseActual;
  aplicarPWM(0);
  faseActiva = false;
  faseActual = 0;
  finFase = millis();
  estado = ALARMA_TEMPERATURA;

  Serial.print("EVENTO,ALARMA_TEMPERATURA,FASE,");
  Serial.print(faseDetenida);
  Serial.print(",TEMPERATURA_C,");
  Serial.print(temperatura, 2);
  Serial.print(",DELTA_T_C,");
  Serial.println(deltaT, 2);
}

void actualizarSecuencia() {
  if (!faseActiva) return;
  uint32_t ahora = millis();
  if (ahora - inicioEtapa < duracionEtapa[etapa]) return;

  etapa++;
  if (etapa >= NUM_ETAPAS) {
    terminarFase();
    return;
  }

  aplicarPWM(nivelesPWM[etapa]);
  inicioEtapa = ahora;

  Serial.print("EVENTO,NUEVA_ETAPA,FASE,");
  Serial.print(faseActual);
  Serial.print(",ETAPA,");
  Serial.print(etapa + 1);
  Serial.print(",PWM,");
  Serial.println(pwmActual);
}

float tiempoFase() {
  if (faseActiva) return (millis() - inicioFase) / 1000.0f;
  if (inicioFase > 0 && finFase >= inicioFase) {
    return (finFase - inicioFase) / 1000.0f;
  }
  return 0.0f;
}

void enviarDatos() {
  uint32_t ahora = millis();
  if (ahora - ultimoEnvio < INTERVALO_ENVIO) return;
  ultimoEnvio = ahora;

  Serial.print("DATA,");
  Serial.print(faseActual); Serial.print(',');
  Serial.print(tiempoFase(), 2); Serial.print(',');
  Serial.print(pwmActual); Serial.print(',');
  Serial.print(voltaje, 3); Serial.print(',');
  Serial.print(corriente, 5); Serial.print(',');
  Serial.print(potenciaElectrica, 5); Serial.print(',');
  Serial.print(masaG, 2); Serial.print(',');
  Serial.print(fuerzaN, 5); Serial.print(',');
  Serial.print(torqueNm, 6); Serial.print(',');
  Serial.print(rpm, 2); Serial.print(',');
  Serial.print(velocidadAngular, 3); Serial.print(',');
  Serial.print(potenciaMecanica, 5); Serial.print(',');
  Serial.print(temperatura, 2); Serial.print(',');
  Serial.print(deltaT, 2); Serial.print(',');
  Serial.println(nombreEstado());
}

void reiniciarSistema() {
  aplicarPWM(0);
  faseActiva = false;
  faseActual = 0;
  etapa = 0;
  inicioFase = 0;
  inicioEtapa = 0;
  finFase = 0;
  masaG = fuerzaN = torqueNm = 0.0f;
  potenciaMecanica = 0.0f;
  tempBaseDefinida = false;
  deltaT = 0.0f;
  reiniciarEncoder();
  estado = LISTO;
  evento("SISTEMA_REINICIADO");
}

void procesarSerial() {
  if (!Serial.available()) return;

  String comando = Serial.readStringUntil('\n');
  comando.trim();
  if (comando.length() == 0) return;

  String c = comando;
  c.toUpperCase();

  if (c == "START_FASE1" || c == "FASE1") iniciarFase1();
  else if (c == "START_FASE2" || c == "FASE2") iniciarFase2();
  else if (c == "STOP") detener("MATLAB");
  else if (c == "TARE") hacerTara();
  else if (c == "CLEAR") evento("LIMPIAR_GRAFICAS");
  else if (c == "RESET") reiniciarSistema();
  else if (c == "STATUS") {
    Serial.print("EVENTO,ESTADO_ACTUAL,");
    Serial.println(nombreEstado());
  }
  else if (c.startsWith("BRAZO_CM,")) {
    configurarBrazo(comando.substring(9).toFloat());
  }
  else {
    Serial.print("ERROR,COMANDO_DESCONOCIDO,");
    Serial.println(comando);
  }
}

bool presionado(Boton &b) {
  bool lectura = digitalRead(b.pin);
  if (lectura != b.lecturaAnterior) {
    b.ultimoCambio = millis();
    b.lecturaAnterior = lectura;
  }

  if (millis() - b.ultimoCambio >= ANTIRREBOTE) {
    if (lectura != b.estable) {
      b.estable = lectura;
      if (b.estable == LOW) return true;
    }
  }
  return false;
}

void leerBotones() {
  if (presionado(bFase1)) iniciarFase1();
  if (presionado(bParo)) detener("PULSADOR_FISICO");
  if (presionado(bFase2)) iniciarFase2();
}

void actualizarSensores() {
  actualizarINA219();
  actualizarTemperatura();

  if (faseActiva && faseActual == 1) {
    actualizarHX711();
    rpm = 0.0f;
    velocidadAngular = 0.0f;
  } else if (faseActiva && faseActual == 2) {
    actualizarEncoder();
    masaG = fuerzaN = torqueNm = 0.0f;
  } else {
    masaG = fuerzaN = torqueNm = 0.0f;
    rpm = velocidadAngular = 0.0f;
  }

  potenciaMecanica = 0.0f;
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);

  pinMode(PIN_FASE1, INPUT_PULLUP);
  pinMode(PIN_PARO, INPUT_PULLUP);
  pinMode(PIN_FASE2, INPUT_PULLUP);
  pinMode(PIN_ENCODER, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER), contarPulso, RISING);
  analogReadResolution(12);
  Wire.begin(PIN_SDA, PIN_SCL);

  inaDisponible = ina219.begin();
  if (inaDisponible) {
    ina219.setCalibration_32V_2A();
    evento("INA219_DETECTADO");
  } else {
    Serial.println("AVISO,INA219_NO_DETECTADO_REINTENTANDO");
  }

  balanza.begin(PIN_HX_DT, PIN_HX_SCK);
  balanza.set_scale(FACTOR_HX711);
  hxDisponible = balanza.wait_ready_timeout(3000);

  if (hxDisponible) {
    balanza.tare(20);
    evento("HX711_DETECTADO");
    evento("TARA_REALIZADA");
  } else {
    Serial.println("ERROR,HX711_NO_DETECTADO");
  }

  configurarPWM();
  reiniciarEncoder();

  temperatura = leerNTC();
  if (isnan(temperatura)) {
    temperatura = 0.0f;
    Serial.println("ERROR,NTC_NO_DISPONIBLE");
  }

  Serial.println("CABECERA,fase,tiempo_fase_s,pwm_pct,voltaje_V,corriente_A,potencia_electrica_W,masa_g,fuerza_N,torque_Nm,rpm,velocidad_rad_s,potencia_mecanica_W,temperatura_C,deltaT_C,estado");
  Serial.print("EVENTO,BRAZO_PREDETERMINADO,");
  Serial.println(brazoCm, 2);
  evento("SISTEMA_LISTO");
}

void loop() {
  procesarSerial();
  leerBotones();
  actualizarSecuencia();
  actualizarSensores();

  if (faseActiva && tempBaseDefinida && deltaT >= LIMITE_DELTA_T) {
    detenerPorTemperatura();
  }

  enviarDatos();
}