from machine import Pin, PWM, ADC, disable_irq, enable_irq
import time

# ---------- Pines ----------
PIN_RPWM, PIN_LPWM = 25, 26
PIN_R_EN, PIN_L_EN = 27, 14
PIN_ENC_A, PIN_ENC_B = 32, 33
PIN_ACS = 34                    # salida del ACS712 (divisor 10k/20k)

# ---------- Sensor ACS712 ----------
SENSIBILIDAD = 0.185            # V por amperio: 0.185 (5 A), 0.100 (20 A), 0.066 (30 A)
FACTOR_DIVISOR = 20000 / (10000 + 20000)   # divisor 10k / 20k
MUESTRAS_ADC = 100              # muestras por lectura
SENTIDO_CORRIENTE = 1           # -1 si la corriente sale negativa con potencia positiva

# ---------- Parámetros ----------
PULSOS_POR_VUELTA = 274
FREC_PWM = 20000
TS_MS = 100                 # periodo de muestreo (ms)

# ---------- Onda Trapezoidal ----------
RPM_MIN = 15.0              # base inferior del trapecio
RPM_MAX = 155.0             # meseta superior del trapecio
T_RAMPA = 2.0               # segundos que tarda la subida y la bajada
T_MESETA = 3.0              # segundos que mantiene el valor alto y el bajo
CICLOS = 3                  # cuántos trapecios completos hace

# ---------- Control sin PID ----------
RPM_MAX_ESTIMADA = 170      # RPM que da el motor al 100 %
AJUSTE_AUTOMATICO = True    # False = lazo abierto puro
AJUSTE = 1.0                # % que cambia la corrección por periodo
TOLERANCIA_RPM = 3          # no corrige si está dentro de ±3 RPM
LIMITE_CORRECCION = 20      # % máximo que puede sumar o restar la corrección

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

def contar_pulso(pin):
    global contador
    if enc_b.value():
        contador -= 1
    else:
        contador += 1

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
t_lectura_ms = time.ticks_diff(time.ticks_ms(), t0)   # lo que tarda una lectura
escala_vcc = (2 * v_cero) / 5.0

def leer_corriente():
    """Corriente en amperios."""
    return SENTIDO_CORRIENTE * (voltaje_sensor() - v_cero) / (SENSIBILIDAD * escala_vcc)

# ---------- Función para calcular perfil Trapezoidal ----------
def calcular_rpm_trapecio(t_fase, t_rampa, t_meseta, rpm_min, rpm_max):
    # Etapa 1: Rampa de subida
    if t_fase < t_rampa:
        return rpm_min + (rpm_max - rpm_min) * (t_fase / t_rampa)
    # Etapa 2: Meseta superior (alto)
    elif t_fase < (t_rampa + t_meseta):
        return rpm_max
    # Etapa 3: Rampa de bajada
    elif t_fase < (2 * t_rampa + t_meseta):
        t_bajada = t_fase - (t_rampa + t_meseta)
        return rpm_max - (rpm_max - rpm_min) * (t_bajada / t_rampa)
    # Etapa 4: Meseta inferior (bajo)
    else:
        return rpm_min

# ---------- Programa principal ----------
try:
    correccion = 0
    rpm = 0.0
    cuenta_anterior = leer_contador()
    t_inicio = time.ticks_ms()
    t_anterior = t_inicio

    periodo_total = 2 * T_RAMPA + 2 * T_MESETA
    duracion_total = CICLOS * periodo_total

    # 1. Nombres de las series para MicroPico Plotter (se imprime UNA sola vez)
    print("rpm_esperada, rpm_real, corriente")

    while True:
        ahora = time.ticks_ms()
        t = time.ticks_diff(ahora, t_inicio) / 1000.0
        if t >= duracion_total:
            break

        # Posición del tiempo dentro del ciclo actual
        t_fase = t % periodo_total

        # Generación de la forma de onda trapezoidal
        rpm_objetivo = calcular_rpm_trapecio(t_fase, T_RAMPA, T_MESETA, RPM_MIN, RPM_MAX)

        # Ajuste por escalones sobre la potencia estimada
        if AJUSTE_AUTOMATICO:
            error = rpm_objetivo - rpm
            if error > TOLERANCIA_RPM:
                correccion += AJUSTE
            elif error < -TOLERANCIA_RPM:
                correccion -= AJUSTE
            correccion = max(-LIMITE_CORRECCION, min(LIMITE_CORRECCION, correccion))

        potencia = rpm_objetivo * 100 / RPM_MAX_ESTIMADA + correccion
        mover_motor(potencia)

        # Espera compensando el tiempo de lectura de corriente
        time.sleep_ms(max(0, TS_MS - t_lectura_ms))
        corriente = leer_corriente()

        # Medición de RPM
        ahora_medicion = time.ticks_ms()
        dt = time.ticks_diff(ahora_medicion, t_anterior) / 1000.0
        t_anterior = ahora_medicion
        cuenta = leer_contador()

        if dt > 0:
            rpm = (cuenta - cuenta_anterior) / PULSOS_POR_VUELTA / dt * 60.0
        cuenta_anterior = cuenta

        # 2. Impresión de valores separados por comas para MicroPico Plotter
        print(f"{rpm_objetivo:.1f}, {rpm:.1f}, {corriente:.2f}")

finally:
    mover_motor(0)
    rpwm.deinit()
    lpwm.deinit()