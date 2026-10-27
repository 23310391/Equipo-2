from machine import Pin, PWM, ADC, disable_irq, enable_irq
from math import exp
import time

# ---------- Pines ----------
PIN_RPWM, PIN_LPWM = 25, 26
PIN_R_EN, PIN_L_EN = 27, 14
PIN_ENC_A, PIN_ENC_B = 32, 33   # los dos canales del encoder
PIN_ACS = 34                    # salida del ACS712 (divisor 10k/20k)

# ---------- Sensor ACS712 ----------
SENSIBILIDAD = 0.185            # V por amperio: 0.185 (5 A), 0.100 (20 A), 0.066 (30 A)
FACTOR_DIVISOR = 20000 / (10000 + 20000)   # divisor 10k / 20k
MUESTRAS_ADC = 100              # muestras por lectura
SENTIDO_CORRIENTE = 1           # -1 si sale negativa con potencia positiva

# ---------- Exponencial ----------
TIPO = "carga"                  # "carga", "descarga" o "crecimiento"
RPM_PICO = 170                 # RPM máximas de la curva
TAU = 0.5                  # TAU pequeño = curvatura exponencial más pronunciada
DURACION = 4            # Duración de cada ciclo
REPETICIONES = 1               # Repeticiones
SENTIDO_GIRO = 1                # -1 invierte el sentido de giro

# ---------- Control sin PID ----------
RPM_MAX_ESTIMADA = 170          # RPM al 100 % de PWM
AJUSTE = 1.0                    # % que cambia la corrección por periodo
TOLERANCIA_RPM = 3
LIMITE_CORRECCION = 20          # % máximo de corrección
RPM_ZONA_MUERTA = 8             # por debajo de estas RPM apaga el motor

# ---------- Encoder ----------
PULSOS_POR_VUELTA = 370
MIN_PULSO_US = 150              # ignora pulsos separados menos de 150 us (ruido)
SENTIDO_ENCODER = 1             # -1 si las RPM salen con el signo contrario

# ---------- Otros parámetros ----------
FREC_PWM = 20000
TS_MS = 100                     # periodo de muestreo (ms)

# ---------- Hardware ----------
Pin(PIN_R_EN, Pin.OUT).value(1)
Pin(PIN_L_EN, Pin.OUT).value(1)
rpwm = PWM(Pin(PIN_RPWM), freq=FREC_PWM, duty_u16=0)
lpwm = PWM(Pin(PIN_LPWM), freq=FREC_PWM, duty_u16=0)

enc_a = Pin(PIN_ENC_A, Pin.IN, Pin.PULL_UP)
enc_b = Pin(PIN_ENC_B, Pin.IN, Pin.PULL_UP)

adc = ADC(Pin(PIN_ACS))
adc.atten(ADC.ATTN_11DB)        # rango ~0 a 3.1 V

contador = 0
ultimo_pulso_us = 0

def contar_pulso(pin):
    global contador, ultimo_pulso_us
    ahora = time.ticks_us()
    if time.ticks_diff(ahora, ultimo_pulso_us) < MIN_PULSO_US:
        return
    ultimo_pulso_us = ahora
    if enc_b.value():
        contador -= SENTIDO_ENCODER
    else:
        contador += SENTIDO_ENCODER

enc_a.irq(trigger=Pin.IRQ_RISING, handler=contar_pulso)

def leer_contador():
    estado = disable_irq()
    valor = contador
    enable_irq(estado)
    return valor

def mover_motor(potencia):
    """potencia en % de -100 a 100 (el signo define el sentido)"""
    potencia = max(-100, min(100, potencia))
    duty = int(abs(potencia) * 65535 / 100)
    if potencia >= 0:
        lpwm.duty_u16(0)
        rpwm.duty_u16(duty)
    else:
        rpwm.duty_u16(0)
        lpwm.duty_u16(duty)

# ---------- Lectura de corriente ----------
def voltaje_sensor():
    """Voltaje en la salida del ACS712 (ya deshecho el divisor)."""
    total = 0
    for _ in range(MUESTRAS_ADC):
        try:
            total += adc.read() / 1_000_000
        except AttributeError:
            total += adc.read() * 3.3 / 4095
        time.sleep_us(137)
    return total / MUESTRAS_ADC / FACTOR_DIVISOR

# Cero con el motor parado
time.sleep_ms(500)
t0 = time.ticks_ms()
v_cero = voltaje_sensor()
t_lectura_ms = time.ticks_diff(time.ticks_ms(), t0)   # lo que tarda la lectura
escala_vcc = (2 * v_cero) / 5.0

def leer_corriente():
    """Corriente en amperios."""
    return SENTIDO_CORRIENTE * (voltaje_sensor() - v_cero) / (SENSIBILIDAD * escala_vcc)

def rpm_exponencial(tc):
    """RPM objetivo según el tipo de exponencial. tc = segundos dentro de la curva."""
    if TIPO == "carga":                 # sube y se aplana hacia RPM_PICO
        return RPM_PICO * (1 - exp(-tc / TAU))
    if TIPO == "descarga":              # arranca en RPM_PICO y decae hacia 0
        return RPM_PICO * exp(-tc / TAU)
    # "crecimiento": sube cada vez más rápido y llega a RPM_PICO al final
    return RPM_PICO * (exp(tc / TAU) - 1) / (exp(DURACION / TAU) - 1)

# ---------- Programa principal ----------
try:
    duracion_total = REPETICIONES * DURACION

    correccion = 0
    rpm = 0.0
    cuenta_anterior = leer_contador()
    t_inicio = time.ticks_ms()
    t_anterior = t_inicio

    # Nombres de las series para MicroPico Plotter
    print("rpm_objetivo, rpm_real, corriente")

    while True:
        t = time.ticks_diff(time.ticks_ms(), t_inicio) / 1000
        if t >= duracion_total:
            break

        rpm_objetivo = rpm_exponencial(t % DURACION)

        if rpm_objetivo < RPM_ZONA_MUERTA:
            correccion = 0
            potencia = 0
        else:
            error = rpm_objetivo - rpm
            if error > TOLERANCIA_RPM:
                correccion += AJUSTE
            elif error < -TOLERANCIA_RPM:
                correccion -= AJUSTE
            correccion = max(-LIMITE_CORRECCION, min(LIMITE_CORRECCION, correccion))
            potencia = rpm_objetivo * 100 / RPM_MAX_ESTIMADA + correccion
            potencia = max(0, min(100, potencia))

        mover_motor(SENTIDO_GIRO * potencia)

        # Espera compensando el tiempo de lectura de la corriente
        time.sleep_ms(max(0, TS_MS - t_lectura_ms))
        corriente = leer_corriente()

        # RPM medidas con los dos canales
        ahora = time.ticks_ms()
        dt = time.ticks_diff(ahora, t_anterior) / 1000
        t_anterior = ahora
        cuenta = leer_contador()
        rpm = SENTIDO_GIRO * (cuenta - cuenta_anterior) / PULSOS_POR_VUELTA / dt * 60
        cuenta_anterior = cuenta

        # Impresión de valores para MicroPico Plotter
        print(f"{rpm_objetivo:.1f}, {rpm:.1f}, {corriente:.2f}")

    mover_motor(0)
finally:
    mover_motor(0)
    rpwm.deinit()
    lpwm.deinit()