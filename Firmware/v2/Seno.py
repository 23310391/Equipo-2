from machine import Pin, PWM, ADC, disable_irq, enable_irq
from math import sin, pi
import time

# ---------- Pines ----------
PIN_RPWM, PIN_LPWM = 25, 26
PIN_R_EN, PIN_L_EN = 27, 14
PIN_ENC_A, PIN_ENC_B = 32, 33   # los dos canales del encoder
PIN_IS_R, PIN_IS_L = 34, 35     # sensado de corriente del BTS7960
PIN_SENSOR = 18                 # sensor infrarrojo (posición 0)

# ---------- Encoder ----------
PULSOS_POR_VUELTA = 370
MIN_PULSO_US = 50               # ignora pulsos separados menos de 50 us (ruido)
SENTIDO_ENCODER = 1             # pon -1 si las RPM salen con el signo contrario al giro

# ---------- Onda senoidal ----------
RPM_PICO = 100                  # RPM máximas (en cada sentido)
PERIODO = 10                    # segundos por ciclo completo
CICLOS = 2                      # cuántos ciclos hace
SENTIDO_GIRO = 1                # -1 invierte cuál sentido es el "positivo"
RPM_ZONA_MUERTA = 8             # por debajo de estas RPM apaga el motor (cruce por cero)

# ---------- Control sin PID ----------
FREC_PWM = 20000
TS_MS = 100                     # periodo de muestreo (ms)
RPM_MAX_ESTIMADA = 170          # RPM al 100 % de PWM
AJUSTE = 1.0                    # % que cambia la corrección por periodo
TOLERANCIA_RPM = 3
LIMITE_CORRECCION = 20          # % máximo de corrección

# ---------- Sensado de corriente (BTS7960) ----------
R_IS = 4700                     # ohmios de la resistencia IS a GND
K_ILIS = 8500
MUESTRAS_ADC = 20               # muestras por lectura
DUTY_MINIMO = 0.05

# ---------- Posición 0 con sensor ----------
USAR_SENSOR_CERO = True
SENTIDO_BUSQUEDA = 1            # 1 = potencia positiva cruda (RPWM), -1 = contraria
POTENCIA_BUSQUEDA = 25
DETECTA_EN = 0                  # valor que da el sensor cuando detecta la marca

# ---------- Hardware ----------
Pin(PIN_R_EN, Pin.OUT).value(1)
Pin(PIN_L_EN, Pin.OUT).value(1)
rpwm = PWM(Pin(PIN_RPWM), freq=FREC_PWM, duty_u16=0)
lpwm = PWM(Pin(PIN_LPWM), freq=FREC_PWM, duty_u16=0)
sensor = Pin(PIN_SENSOR, Pin.IN)

enc_a = Pin(PIN_ENC_A, Pin.IN, Pin.PULL_UP)
enc_b = Pin(PIN_ENC_B, Pin.IN, Pin.PULL_UP)

adc_r = ADC(Pin(PIN_IS_R))
adc_l = ADC(Pin(PIN_IS_L))
adc_r.atten(ADC.ATTN_0DB)
adc_l.atten(ADC.ATTN_0DB)

contador = 0
ultimo_pulso_us = 0

def contar_pulso(pin):
    global contador, ultimo_pulso_us
    ahora = time.ticks_us()
    if time.ticks_diff(ahora, ultimo_pulso_us) < MIN_PULSO_US:
        return
    ultimo_pulso_us = ahora
    # El canal B determina el sentido real de giro del motor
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
def leer_voltaje(adc):
    total = 0
    for _ in range(MUESTRAS_ADC):
        try:
            total += adc.read_uv() / 1_000_000
        except AttributeError:
            total += adc.read() * 1.1 / 4095
        time.sleep_us(100)
    return total / MUESTRAS_ADC

time.sleep_ms(300)
offset_r = leer_voltaje(adc_r)
offset_l = leer_voltaje(adc_l)

def leer_corriente(potencia):
    duty = abs(potencia) / 100
    if duty < DUTY_MINIMO:
        return 0.0
    v_r = max(0, leer_voltaje(adc_r) - offset_r)
    v_l = max(0, leer_voltaje(adc_l) - offset_l)
    return (v_r + v_l) / R_IS * K_ILIS / duty

# ---------- Búsqueda del cero con el sensor ----------
def sensor_detecta():
    for _ in range(3):
        if sensor.value() != DETECTA_EN:
            return False
        time.sleep_ms(1)
    return True

def buscar_cero(tiempo_max=6):
    mover_motor(SENTIDO_BUSQUEDA * POTENCIA_BUSQUEDA)
    t_inicio = time.ticks_ms()

    while sensor_detecta():
        if time.ticks_diff(time.ticks_ms(), t_inicio) > tiempo_max * 1000:
            mover_motor(0)
            return False
        time.sleep_ms(2)

    while not sensor_detecta():
        if time.ticks_diff(time.ticks_ms(), t_inicio) > tiempo_max * 1000:
            mover_motor(0)
            return False
        time.sleep_ms(1)

    mover_motor(0)
    time.sleep_ms(300)
    return True

# ---------- Programa principal ----------
try:
    if USAR_SENSOR_CERO:
        if not buscar_cero():
            raise SystemExit
        time.sleep(1)

    posicion = 0.0              # grados respecto al cero
    correccion = 0
    rpm = 0.0
    cuenta_anterior = leer_contador()
    t_inicio = time.ticks_ms()
    t_anterior = t_inicio
    duracion_total = CICLOS * PERIODO

    # 1. Nombres de las series para MicroPico Plotter
    print("rpm_objetivo, rpm_real, corriente")

    while True:
        t = time.ticks_diff(time.ticks_ms(), t_inicio) / 1000.0
        if t >= duracion_total:
            break

        # RPM objetivo: seno con signo
        rpm_objetivo = RPM_PICO * sin(2 * pi * t / PERIODO)

        if abs(rpm_objetivo) < RPM_ZONA_MUERTA:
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
            potencia = max(-100, min(100, potencia))

        mover_motor(SENTIDO_GIRO * potencia)

        # Espera de muestreo
        time.sleep_ms(TS_MS)

        # Medición de tiempo real transcurrido
        ahora = time.ticks_ms()
        dt = time.ticks_diff(ahora, t_anterior) / 1000.0
        t_anterior = ahora

        cuenta = leer_contador()
        pulsos = cuenta - cuenta_anterior
        cuenta_anterior = cuenta

        # Cálculo de RPM reales y Posición usando los 2 canales (pulsos trae signo)
        if dt > 0:
            rpm = (pulsos / PULSOS_POR_VUELTA) / dt * 60.0
        else:
            rpm = 0.0

        posicion += (pulsos / PULSOS_POR_VUELTA) * 360.0

        # Lectura de corriente
        corriente = leer_corriente(potencia)

        # 2. Impresión de valores para MicroPico Plotter
        print(f"{rpm_objetivo:.1f}, {rpm:.1f}, {corriente:.2f}")

    mover_motor(0)
except SystemExit:
    pass
finally:
    mover_motor(0)
    rpwm.deinit()
    lpwm.deinit()