from machine import Pin, PWM, ADC, disable_irq, enable_irq
import time, random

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
PULSOS_POR_VUELTA = 600
FREC_PWM = 20000
TS_MS = 100                 # periodo de muestreo (ms)
POT_MIN = 30                # % mínimo (arriba de la zona muerta del motor)
POT_MAX = 100               # % máximo
CAMBIA_CADA = 1             # periodos antes de generar un nuevo valor aleatorio
DURACION_S = 60             # duración de la prueba (segundos)
RPM_MAX_ESTIMADA = 170      # RPM teóricas al 100% de potencia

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
    """potencia en % de 0 a 100 (solo sentido positivo)"""
    potencia = max(0, min(100, potencia))
    duty = int(potencia * 65535 / 100)
    lpwm.duty_u16(0)
    rpwm.duty_u16(duty)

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

# ---------- Programa principal ----------
potencia = 0
cuenta_anterior = leer_contador()
t_inicio = time.ticks_ms()
t_anterior = t_inicio
ciclo = 0

try:
    # 1. Nombres de las series para MicroPico Plotter (se imprime UNA sola vez)
    print("rpm_esperada, rpm_real, corriente")

    while time.ticks_diff(time.ticks_ms(), t_inicio) < DURACION_S * 1000:
        # Nueva potencia aleatoria
        if ciclo % CAMBIA_CADA == 0:
            potencia = random.randint(POT_MIN, POT_MAX)
        mover_motor(potencia)
        ciclo += 1

        # RPM esperadas teóricas según el % de potencia
        rpm_esperada = (potencia / 100.0) * RPM_MAX_ESTIMADA

        # Espera compensando el tiempo de lectura de la corriente
        time.sleep_ms(max(0, TS_MS - t_lectura_ms))
        corriente = leer_corriente()

        # Cálculo de RPM reales
        ahora = time.ticks_ms()
        dt = time.ticks_diff(ahora, t_anterior) / 1000.0
        t_anterior = ahora
        cuenta = leer_contador()
        rpm_real = (cuenta - cuenta_anterior) / PULSOS_POR_VUELTA / dt * 60
        cuenta_anterior = cuenta

        # 2. Impresión de valores separados por comas para MicroPico Plotter
        print(f"{rpm_esperada:.1f}, {rpm_real:.1f}, {corriente:.2f}")

finally:
    mover_motor(0)
    rpwm.deinit()
    lpwm.deinit()