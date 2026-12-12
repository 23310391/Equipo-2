# Estimación y control de torque de un motor de CD con ESP32

> **Proyecto del 3er parcial** ·
> Equipo: Lomas Pérez Santiago y Covarrubias Sánchez Estefhany Betzabe
>  · Materia: Microrobotica · CETI · 

---

## 1. Descripción del proyecto

En un motor de corriente directa (CD) el **torque es proporcional a la corriente** que circula por la armadura:

```
τ = Kt · I
```

donde:

| Símbolo | Significado | Unidades |
|---------|-------------|----------|
| τ | Torque entregado por el eje | N·m |
| Kt | Constante de torque del motor | N·m/A |
| I | Corriente del motor | A |

Gracias a esta relación es posible **estimar el torque sin un sensor de torque**: basta medir la corriente. Este proyecto hace dos cosas:

1. **Medición y calibración:** calibrar un sensor de corriente (ACS712-05B), obtener la constante Kt del motor y graficar corriente y torque estimado en tiempo real.
2. **Control de torque:** implementar un lazo de control **PI de corriente** en un ESP32. El usuario indica un *torque objetivo*, el ESP32 lo convierte a *corriente objetivo* (`I = τ / Kt`) y ajusta el PWM del puente H para mantenerla, incluso si el eje es frenado con la mano o una carga.

---

## 2. Materiales y hardware

| Componente | Función |
|------------|---------|
| ESP32 (MicroPython) | Microcontrolador: lee sensores, ejecuta el control y genera el PWM |
| Driver de motor BTS7960 (IBT-2), puente H | Maneja la potencia del motor en ambos sentidos |
| Motor de CD con encoder | Actuador; el encoder entrega posición/velocidad |
| Sensor de corriente ACS712-05B | Mide la corriente del motor (±5 A, 185 mV/A) |
| Sensor infrarrojo | Detecta la posición de inicio (home) |
| Fuente de alimentación para el motor | Alimentación de potencia del puente H |
| Brazo + masa conocida | Para el cálculo experimental de Kt |

---

## 3. Conexiones

### 3.1 Tabla de pines del ESP32

| Constante en el código | GPIO | Conectado a | Descripción |
|------------------------|------|-------------|-------------|
| `PIN_RPWM` | 25 | BTS7960 – RPWM | PWM de giro en un sentido |
| `PIN_LPWM` | 26 | BTS7960 – LPWM | PWM de giro en el sentido contrario |
| `PIN_R_EN` | 27 | BTS7960 – R_EN | Habilitación del lado derecho |
| `PIN_L_EN` | 14 | BTS7960 – L_EN | Habilitación del lado izquierdo |
| `PIN_ENC_A` | 32 | Encoder – canal A | Señal de cuadratura A |
| `PIN_ENC_B` | 33 | Encoder – canal B | Señal de cuadratura B |
| `PIN_ACS` | 34 | ACS712 – OUT | Salida analógica del sensor de corriente |
| `PIN_SENSOR` | 18 | Sensor infrarrojo | Sensor de inicio (home) |

```python
PIN_RPWM = 25
PIN_LPWM = 26
PIN_R_EN = 27
PIN_L_EN = 14

PIN_ENC_A = 32
PIN_ENC_B = 33
PIN_ACS = 34
PIN_SENSOR = 18
```

### 3.2 Notas de cableado

- **Puente H:** `RPWM`/`LPWM` reciben el PWM; `R_EN`/`L_EN` se ponen en alto para habilitar el driver.
- **ACS712 en serie con el motor:** la corriente del motor debe pasar por las terminales del sensor para poder medirla.
- **Nivel de voltaje del ADC:** el ACS712 se alimenta a 5 V y su salida llega hasta ~5 V, pero el ADC del ESP32 solo tolera **3.3 V**. Se debe usar un **divisor de voltaje** en la salida del sensor (_[indicar valores de resistencias usados]_) y compensarlo en el cálculo.
- **GPIO 34** es solo entrada y pertenece al ADC1, por lo que funciona correctamente aun con WiFi apagado.
- **Tierras comunes:** ESP32, driver y sensores deben compartir GND.

## 4. Calibración del sensor de corriente (ACS712-05B)

### Resultados de calibración

| Parámetro | Valor |
|-----------|-------|
| Offset (mV) | 1650 |
| Sensibilidad (mV/A) | 0.066 |
| Ruido (± A) antes del filtro | 0.15 |
| Ruido (± A) después del filtro | 0.02 |

---

## 5. Cálculo de Kt (constante de torque)
5.1 Método con hoja de datos

Con los datos de bloqueo del motor (torque y corriente con el rotor detenido), la constante de torque se aproxima como:

$$K_t \approx \frac{\tau_{bloqueo}}{I_{bloqueo}}$$

Conversión de unidades: la hoja de datos da el torque en kg·cm, por lo que se convierte a N·m (1 kg·cm = 0.0980665 N·m):

$$\tau_{bloqueo} = 5.2\ \text{kg·cm} \times 0.0980665\ \frac{\text{N·m}}{\text{kg·cm}} = 0.5099\ \text{N·m}$$

Cálculo de Kt:

$$K_t \approx \frac{\tau_{bloqueo}}{I_{bloqueo}} = \frac{5.2\ \text{kg·cm}}{2.2\ \text{A}} = \frac{0.5099\ \text{N·m}}{2.2\ \text{A}} = \mathbf{0.2317}\ \frac{\text{N·m}}{\text{A}}$$
Dato (hoja de datos del motor)	Valor
Torque de bloqueo $\tau_{bloqueo}$	5.2 kg·cm = 0.5099 N·m
Corriente de bloqueo $I_{bloqueo}$	2.2 A
Kt (hoja de datos)	0.2317 N·m/A

---
## 6. Explicación del control de torque

El sistema implementado es un controlador en lazo cerrado Proporcional-Integral (PI) de corriente de armadura, el cual regula indirectamente el torque mecánico del motor aprovechando su relación lineal con la corriente:

$$\tau = K_t \cdot I$$
```
                 ┌───────────┐   I_obj   ┌────┐  PWM  ┌────────┐   ┌───────┐
 τ_objetivo ───► │ ÷ Kt      │ ────────► │ PI │ ────► │ BTS7960│──►│ Motor │──► τ
                 └───────────┘      ▲    └────┘       └────────┘   └───┬───┘
                                    │ (−)                              │ I
                                    │        ┌────────────────┐        │
                                    └─────── │ ACS712 + filtro │ ◄─────┘
                                             └────────────────┘
```
                                             └────────────────┘
### 6.1 Funcionamiento del lazo de control (paso a paso)

Cada 40 ms ($T_s = 0.04\ \text{s}$), el ESP32 ejecuta cinco etapas secuenciales:

1. **Conversión de referencia (torque a corriente):** el usuario fija un torque deseado en N·m y el controlador lo traduce a la corriente necesaria mediante la constante de torque del motor:

   $$I_{objetivo} = \frac{\tau_{objetivo}}{K_t}$$

2. **Retroalimentación y filtrado:** el sensor ACS712 mide el voltaje proporcional a la corriente real que circula por el motor. El código promedia 120 lecturas del ADC, resta el voltaje de reposo ($V_{cero}$) y aplica un filtro pasa-bajas exponencial para obtener una corriente limpia ($I_{medida}$) sin el ruido de conmutación del puente H.

3. **Cálculo del error:** se compara la corriente deseada contra la medida en ese instante:

   $$Error = I_{objetivo} - I_{medida}$$

4. **Ley de control PI:** el algoritmo calcula el porcentaje de ciclo de trabajo (PWM de −100 % a +100 %) sumando dos acciones:

   $$Salida_{PWM} = K_p \cdot Error + Integral$$

   - **Acción proporcional ($K_p \cdot Error$):** reacciona de forma inmediata al tamaño del error actual. Si se frena el eje de golpe, $K_p$ ajusta el PWM al instante.
   - **Acción integral ($K_i \sum Error \cdot dt$):** acumula el error a lo largo del tiempo para eliminar el error en estado estacionario, logrando que el torque estimado alcance exactamente la línea del torque objetivo. Incluye saturación (anti-windup) para que el acumulador no exceda el 100 %.

5. **Actuación (puente H):** la señal de control modula el PWM a 20 kHz en los pines `RPWM` o `LPWM` (según el signo del torque pedido), variando el voltaje promedio aplicado a las bobinas.

### 6.2 ¿Por qué se usa un control PI y no un PID?

En lazos de control de corriente/torque se omite el término derivativo ($K_d$) por dos razones técnicas:

- **Dinámica eléctrica rápida:** la constante de tiempo eléctrica del motor ($L/R$) es muy pequeña (del orden de milisegundos), por lo que la corriente responde casi instantáneamente a los cambios de voltaje sin requerir predicción derivativa.
- **Sensibilidad al ruido:** la derivada amplifica cualquier variación brusca de alta frecuencia. Dado que la lectura del ACS712 tiene ruido residual de la conmutación PWM, un término $K_d$ provocaría vibraciones e inestabilidad en el motor.

### 6.3 Principio físico de compensación

El voltaje en un motor de CD cumple la ecuación:

$$V_{aplicado} = I \cdot R + K_e \cdot \omega$$

donde $K_e \cdot \omega$ es la fuerza contraelectromotriz (Back-EMF), proporcional a la velocidad de giro.

Cuando se frena el eje con la mano, la velocidad cae y la Back-EMF disminuye; si el PWM fuera fijo, la corriente se dispararía y el torque aumentaría. El controlador PI detecta ese incremento en la corriente medida y reduce automáticamente el ciclo de trabajo del PWM para compensar la caída de velocidad, manteniendo la corriente —y por ende la fuerza sobre la mano— constante.

---
## 7. Resultados y gráficas
## 7.1 Clase 1: corriente medida y torque estimado

Corriente medida y torque estimado
<img width="1600" height="254" alt="image" src="https://github.com/user-attachments/assets/23183fad-b089-4565-80ee-e159684b4fb5" />

Línea azul: corriente medida (A).
Línea roja: torque estimado (N·m), calculado como $\tau = K_t \cdot I$.

Con el motor girando libre, la corriente se mantiene muy baja (cercana a 0.05 A) y el torque estimado es casi cero. Al frenar el eje, la corriente sube de forma notoria (hasta alrededor de 0.55–0.6 A) y el torque estimado sube con ella, hasta alrededor de 0.13 N·m. Al soltar el eje, ambas señales regresan a su valor de reposo. Se aprecian dos eventos de frenado (aprox. entre las muestras 75–230 y 365–480).

Esto confirma la relación del proyecto: al aumentar la corriente, aumenta el torque. La curva roja tiene la misma forma que la azul, escalada por $K_t$.
---

Esto confirma la relación del proyecto: **al aumentar la corriente, aumenta el torque**. La curva roja tiene la misma forma que la azul, escalada por $K_t$.

### 7.2 Clase 2: torque objetivo vs. torque estimado

<img width="1600" height="253" alt="image" src="https://github.com/user-attachments/assets/9c369fe2-c403-4783-84ac-6134cac40a07" />

- **Línea azul:** torque objetivo (N·m).
- **Línea roja:** torque estimado (N·m).

La prueba se realizó con un torque objetivo de **0.1 N·m**. Análisis por tramos (el eje X son muestras):

| Muestras | Etapa | Qué ocurre |
|:--------:|-------|------------|
| 50 – 230 | Reposo | El torque objetivo es 0 N·m y el torque estimado se mantiene estable sobre cero, lo que confirma que el offset del sensor ACS712 quedó bien calibrado. |
| 230 – 280 | Respuesta transitoria al escalón | Al pedir 0.1 N·m, el controlador PI responde de inmediato con un leve sobretiro (llega a ~0.11 N·m y oscila una vez) y se estabiliza en menos de 2 segundos. |
| 280 – 750 | Control con carga (eje frenado con la mano) | El PI ajusta el PWM dinámicamente para mantener el torque estimado en 0.1 N·m con error prácticamente nulo. Cerca de la muestra 640 hay una ligera variación en la fuerza aplicada con la mano, que el lazo corrige de inmediato. Este tramo demuestra que el control de torque funciona. |
| 750 – 995 | Liberación del eje (giro en vacío) | Se retira la carga y el eje gira libre. El motor acelera y su fuerza contraelectromotriz (Back-EMF) limita la corriente que puede entrar, incluso con el PWM al 100 %. El torque se estabiliza en ~0.02 N·m, el necesario para vencer la fricción interna. Un motor de CD no puede desarrollar un torque elevado si no tiene una carga contra la cual ejercer fuerza. |
| 995 en adelante | Apagado | La consigna regresa a 0 N·m, el PWM se corta y el torque estimado vuelve limpiamente a cero. |

| Métrica | Valor |
|---------|-------|
| Torque objetivo de prueba | 0.1 N·m |
| Sobretiro máximo | ~0.11 N·m (aprox. 10 %) |
| Error en estado estable (con carga) | Prácticamente nulo |
| Tiempo de establecimiento | Menos de 2 s |
| Comportamiento al frenar el eje | Mantiene 0.1 N·m, corrigiendo las variaciones de la fuerza aplicada |
| Comportamiento sin carga | Se estabiliza en ~0.02 N·m (límite por Back-EMF y fricción interna) |

---

## Materiales
### Motor con encoder 170RMP 12v
  Descripción:
  Este motorreductor es ideal para construir robots y proyecto exigentes donde la fuerza y velocidad son un factor clave. Cuenta con un 
  motor DC de 12V de alta
  potencia, una caja de engranes de 170RPM, cuyo diámetro es de 25mm y con un eje de salida en forma de «D»  de 4mm de diámetro. Además 
  cuenta con un decodificador
  en cuadratura o encoder efecto hall que le facilita la lectura de los pulsos por revolución.
  
  <img width="600" height="604" alt="image" src="https://github.com/user-attachments/assets/20b5f5ab-05dd-4bc4-a224-803ab1265343" />

  Especificaciones
  - Tensión de funcionamiento: 12V.
  - Velocidad sin carga: 170 RPM.
  - Corriente de funcionamiento: Sin carga 50mA, Pico 1.2A
  - Torque: 1.2 kg-cm.
  - Relación de engranaje: 49:1.
  - Peso: 88 g.
  - Resolución del encoder (Hall): 539PPR
  - Longitud del cable: 20 cm.
    
  <img width="844" height="788" alt="image" src="https://github.com/user-attachments/assets/4c3a5597-79a4-4ffd-b288-b9e3a4d98e45" />

### Puente H BTS7960
  Descricpión: 
  El BTS7960 Driver Puente H 43A es un modulo para controlar motores de alta potencia, con protección térmica contra sobrecorriente capaz 
  de manejar 
  corrientes elevadas (hasta 43A en picos). Cuenta con aislamiento y protección hacia microcontrolador.
  El BTS7960 Driver Puente H 43A es ideal en aplicaciones donde se necesita controlar el movimiento o la fuerza de un motor para robots 
  de servicio, robots   
  industriales, controlar la dirección y velocidad de motores de corriente continua (DC): vehículos eléctricos pequeños (como scooters, 
  bicicletas eléctricas, y 
  vehículos de juguete), motores de alto rendimiento que requieren gran potencia; el driver puede ser controlado mediante una señal de 
  modulación por ancho de 
  pulso (PWM) para ajustar la velocidad del motor, lo que lo hace ideal para aplicaciones que requieren control preciso de la velocidad.

  Especificaciones: 
  - Tipo: Puente H
  - Modelo: HW-039
  - Controlador: BTS7960
  - Voltaje: 5.5V a 27V DC
  - Alimentación: 5.5V a 27V
  - Control: 3.3V a 5V TTL
  - Corriente: 43A máx.
  - Corriente de consumo: 2mA (3mA máx.)
  - Frecuencia PWM: 25 kHz
  - Control: PWM (2 entradas)
  - Protección contra sobre-voltaje
  - Apagado térmico de protección y por caída de voltaje
  - Dimensiones: 50 mm x 50 mm
  - Peso: 57.72g
    
  <img width="800" height="572" alt="image" src="https://github.com/user-attachments/assets/8690ec8b-e9ff-4016-bb0c-bd915f511729" />


### Sensor de corriente ACS712 30A
  Descripción:
  El sensor de corriente ACS712 30A es un módulo basado en el circuito integrado ACS712 de Allegro Microsystems, diseñado para medir 
  corrientes tanto AC como DC 
  de hasta ±30 amperios. Su funcionamiento se basa en el efecto Hall, que permite detectar el campo magnético generado por la corriente 
  que circula a través de un 
  conductor interno, sin necesidad de contacto directo con la línea de alta corriente. El sensor convierte esta información en una señal 
  de voltaje analógica 
  proporcional a la corriente detectada, la cual puede ser leída fácilmente por un microcontrolador o sistema de adquisición de datos. Es 
  ideal para sistemas de 
  protección de circuitos, control de motores, fuentes de alimentación, monitoreo de consumo energético, inversores solares, y proyectos 
  de automatización 
  industrial o doméstica. Gracias a su salida analógica proporcional a la corriente detectada, es compatible con diversas tarjetas de 
  programación y desarrollo.

  Especificaciones: 
  - Modelo: ACS712ELCTR-30A-T.
  - Sensor de corriente: ACS712.
  - Voltaje de Trabajo: 5 VDC.
  - Rango Máximo: (+/-) 30 A.
  - Salida análoga: 100 mV/A.
  - Salida cuando no detecta corriente: 2 VCC.
  - Sensibilidad: 66 mV/A.
  - Resistencia interna: 1.2 mΩ.
  - Indicador: LED.
  - Mínimo voltaje de aislamiento entre pines 1-4 a pines 5-8: 2.1 kVRM.
  - Dimensiones: 30 mm x 13 mm x 10 mm.
  - Peso: 4 g.
    
    <img width="472" height="173" alt="image" src="https://github.com/user-attachments/assets/902aa5b8-4f88-495d-a461-17c8ae4d27a1" />

### Esp32
Especificaciones:
  - Procesador : Microprocesador Tensilica Xtensa LX6 de 32 bits y doble núcleo.
  - Velocidad de reloj : Hasta 240 MHz para una ejecución rápida de las tareas.
  - Conectividad : Wi-Fi integrado (802.11 b/g/n) y Bluetooth (4.2 y BLE).
  - Memoria : 520 KB de SRAM, con soporte para memoria Flash externa.
  - Pines GPIO : 36 pines GPIO que admiten entrada/salida digital y analógica.
  - Tensión de funcionamiento : 3,3 V (con soporte para reguladores externos).
  - Eficiencia energética : Modos de bajo consumo para un funcionamiento energéticamente eficiente.
  Estas características convierten al módulo ESP32 en un potente microcontrolador capaz de gestionar tareas complejas como la adquisición
  de datos en tiempo real, el procesamiento de señales y la comunicación inalámbrica. Si bien suele compararse con las placas Raspberry
  Pi Pico o Arduino, su conectividad inalámbrica integrada le otorga una clara ventaja para aplicaciones de IoT.

  <img width="640" height="318" alt="image" src="https://github.com/user-attachments/assets/5e0b214f-767f-44d5-a0f1-b4d203a7cf35" />

### Fuente de poder 12V 10A 120W
  Especificaciones:
  Modelo: 12V-120W
  Voltaje de entrada: 110 220 VAC 15 %
  Tensión de salida: 12 VDC
  Especificación: 12 V10 A 120 W
  Voltaje de salida de CC: 12 V
  Error de voltaje de salida: 5 %
  Corriente nominal de salida: 10 A
  Estabilidad de entrada: 0.5%
  Carga estable: 1%
  Eficiencia: 85%
  Rango ajustable para voltaje DC: + 10 %, - 5 %
  Temperatura De trabajo: - 10 60C
  Temperatura de almacenamiento: - 20 85C
  Humedad ambiente: 0 95 % Sin Condensación
  Peso neto: 410g
  Material de Shell: caja del Metal / Aluminio
  
  <img width="1196" height="1200" alt="image" src="https://github.com/user-attachments/assets/d81adaf0-0bbe-4b8c-a5f1-a7e969168750" />


### Sensor HR0062
  Descripción: Cuando el módulo detecta un obstáculo delante de la señal, podrá ver una luz verde en el indicador de nivel de la placa,   
  mientras que la señal de salida continua de nivel bajo señala el puerto, el módulo detecta la distancia 2 ~ 30cm, cuenta con un ángulo 
  de detección de 35°.
  La distancia de detección aumenta cuando se ajusta el potenciómetro en el sentido de las agujas de reloj, mientras que en sentido 
  contrario el potenciómetro se ajusta para reducir la distancia de detección.
  
  Especificaciones:
  - VCC: voltaje externo 3.3V-5V (puede conectarse directamente a 5v MCU y 3.3v MCU)
  - GND: GND externo
  - OUT: interfaz de salida digital de tarjetas pequeñas (0 y 1)
  - Conexión: VCC-VCC, GND-GND, OUT-IO.
  - Se estabiliza usando el comparador LM393
  - Puede utilizarse para módulos de alimentación de 3-5V DC. Cuando se enciende la alimentación, el led de encendido rojo se enciende.
  - Agujeros para tornillo de 3mm, instalación fija fácil
  - Dimensiones: 31 * 15mm
    
  <img width="600" height="600" alt="image" src="https://github.com/user-attachments/assets/d6d72926-ac83-4587-8d02-34ae4991243b" />

  ## Conclusiones

- _[El torque puede estimarse a partir de la corriente gracias a la relación τ = Kt·I.]_
- _[Kt obtenido vs. hoja de datos y a qué se debe la diferencia.]_
- _[Desempeño del control PI y limitaciones observadas.]_


## Referencias

- Hoja de datos del ACS712: https://www.allegromicro.com/-/media/files/datasheets/acs712-datasheet.pdf
- Teleplot para VS Code: https://marketplace.visualstudio.com/items?itemName=alexnesnes.teleplot

