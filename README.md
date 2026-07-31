# 🚗 Banco de Pruebas Universal para Caracterización de Motores DC

Este proyecto consiste en un **banco de pruebas dinámico y estático** diseñado para la caracterización eléctrica, térmica y mecánica de motores de corriente continua (desde micromotores reductores hasta motores tipo RS-550 con un diámetro máximo de 50 mm). 

El sistema integra una estructura mecánica impresa en 3D con un mecanismo flotante de medición de torque, un circuito impreso (PCB) a medida basado en el microcontrolador **ESP32**, y una **aplicación en MATLAB** para la adquisición, procesamiento y visualización de datos en tiempo real.

---

## 📸 Características Principales

* **Mordaza Universal Adaptable (hasta 50 mm Ø):** Mecanismo de prensa híbrido (PETG + TPU) que se amolda a diversas geometrías de motor sin dañarlos.
* **Medición Directa de Torque Reacción:** Diseño de estator flotante en forma de "dona" con brazo de palanca hacia una celda de carga.
* **Procesamiento en Tiempo Real:** Adquisición simultánea de voltaje, corriente, RPM, torque y temperatura.
* **Interfaz Dual de Control:** Operación en paralelo mediante botones físicos en el chasís o desde la interfaz gráfica en MATLAB.
* **Sistema de Seguridad Activo:** Monitoreo térmico continuo mediante sonda NTC con corte automático por sobrecalentamiento.

---

## 🛠️ Arquitectura del Sistema

### 1. Diseño Mecánico y Estructura

El diseño mecánico responde a la necesidad de aislar y medir las fuerzas generadas por el motor sin meter fricción parasitaria en las mediciones:

* **Estructura y Carcasa:** Diseñada a medida e impresa en **PETG** por su alta resistencia mecánica y estabilidad térmica.
* **Mordaza Tipo Prensa Flotante:**
  * Compuesta por dos piezas principales rígidas en PETG con geometría interna tipo "dona".
  * **Interiores de Agarre en TPU:** Incorpora un par de laminillas flexibles de **5 mm de espesor impresas en TPU**, atornilladas en "sándwich" entre las piezas de PETG. Al apretar los tornillos, el TPU se deforma, generando fricción constante y adaptándose a formas cilíndricas o irregulares sin deslizar.
* **Mecanismo de Medición de Torque (Principio de Reacción):**
  * El eje del motor se conecta a un **encoder óptico** mediante un acople flexible.
  * La mordaza no está fija a la base; descansa sobre un rodamiento/soporte libre que permite la rotación angular del conjunto mordaza-estator.
  * Al bloquear el eje (freno o bloqueo), la fuerza ejercida por el rotor intenta hacer girar el cuerpo (estator) del motor.
  * La parte superior de la mordaza cuenta con una extensión lateral (brazo de palanca) que impacta directamente sobre una **celda de carga (HX711)**, midiendo el torque exacto de reacción en newton-metro ($\text{N}\cdot\text{m}$).

---

### 2. Hardware Electrónico (PCB Personalizada)

El cerebro del sistema es un **ESP32-DevKitC** montado sobre una PCB dedicada que organiza las señales de potencia y sensores:

* **Etapa de Potencia y Control:**
  * Regulador **LM7805** para alimentación limpia de la lógica y periféricos.
  * Transistor **MOSFET IRLZ44N** controlado por PWM para modulación de velocidad e inercia.
  * Diodo de protección Schottky **1N5822** para absorción de patadas inductivas del motor.
* **Sensórica Integrada:**
  * **Celda de Carga + Módulo HX711:** Medición de torque.
  * **Encoder Óptico:** Medición de velocidad angular (RPM).
  * **Sensor INA219 (I2C):** Lectura de voltaje y corriente consumida bajo carga.
  * **Sonda NTC 100k$\Omega$:** Monitoreo de temperatura en la carcasa del motor.
  * **Pantalla LCD 16x2 (I2C):** Despliegue local de parámetros básicos.

---

### 3. Interfaz de Control y Seguridad

El banco puede ser operado de forma híbrida e intuitiva:

#### Control Físico en el Chasís (3 Botones):
1. **Paro de Emergencia (E-Stop):** Interrumpe de inmediato la señal PWM al MOSFET y suspende el flujo de corriente al motor ante cualquier anomalía.
2. **Inicio de Prueba:** Arranca la secuencia programada de caracterización o rampas de aceleración.
3. **Reset / Limpiar Datos:** Restablece los contadores, tara la celda de carga y limpia el búfer de lecturas.

#### Monitoreo Térmico de Seguridad:
El firmware del ESP32 lee constantemente la sonda NTC colocada sobre el motor. Si la temperatura sobrepasa el límite crítico de operación, el software **corta de forma autónoma la alimentación del motor**, evitando que la armadura o las escobillas sufran daños permanentes por sobrecarga térmica.

---

## 💻 Aplicación MATLAB (Tiempo Real)

Se desarrolló una interfaz gráfica (GUI) en **MATLAB App Designer** que se comunica vía Serial/UART con el ESP32:

* **Visualización en Vivo:** Gráficas en tiempo real de Curva Torque vs. RPM, Consumo de Corriente ($I$), Voltaje ($V$) y Elevación de Temperatura ($^\circ\text{C}$).
* **Control Espejo:** La app permite ejecutar las mismas acciones que los botones físicos (Inicio, Paro de Emergencia y Reset) directamente desde la computadora.
* **Exportación de Datos:** Procesamiento de datos para cálculo de eficiencia ($\eta$), potencia mecánica de salida ($P_{out}$) y generación automática de reportes en formato `.csv` o `.mat`.

---

## 🚀 Instrucciones de Uso Rápido

1. **Montaje:** Colocar el motor dentro de la mordaza de TPU, ajustar los tornillos laterales de apriete y alinear el eje al encoder mediante el acople flexible.
2. **Conexión:** Alimentar la PCB con la fuente principal de 12V DC y conectar el ESP32 a la PC mediante USB.
3. **Ejecución en MATLAB:**
   * Abrir la aplicación de MATLAB.
   * Seleccionar el puerto COM asignado al ESP32.
   * Presionar **Conectar**.
4. **Prueba:** Presionar el botón físico de **Inicio** o presionar **Start** en la app para comenzar la adquisición de datos.
