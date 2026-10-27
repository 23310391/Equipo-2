from machine import Pin, PWM, ADC, disable_irq, enable_irq
import sys, select, time

# ---------- Pines ----------
PIN_RPWM, PIN_LPWM = 25, 26
PIN_R_EN, PIN_L_EN = 27, 14
PIN_ENC_A, PIN_ENC_B = 32, 33
PIN_ACS = 34                    # salida del ACS712 (a través del divisor 10k/20k)

# ---------- Parámetros ----------
PULSOS_POR_VUELTA = 600
FREC_PWM = 20000
TS_MS = 100             # periodo de actualización
PASO_RAMPA = 10         # % máximo que cambia la potencia por periodo

# ---------- Sensor ACS712 ----------
SENSIBILIDAD = 0.185            # V por amperio: 0.185 (5 A), 0.100 (20 A), 0.066 (30 A)
FACTOR_DIVISOR = 20000 / (10000 + 20000)   # divisor 10k / 20k
MUESTRAS_ADC = 100              # muestras por lectura (promedian el rizado del PWM)
SENTIDO_CORRIENTE = 1           # pon -1 si la corriente sale negativa con potencia positiva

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

# Cero con el motor parado (equivale a la mitad de la alimentación del sensor)
time.sleep_ms(500)
t0 = time.ticks_ms()
v_cero = voltaje_sensor()
t_lectura_ms = time.ticks_diff(time.ticks_ms(), t0)   # lo que tarda una lectura
escala_vcc = (2 * v_cero) / 5.0     # corrige si el "5 V" real es menor (ej. 4.7 V)
print(f"Cero del sensor: {v_cero:.3f} V (esperado ~2.5 V)")

def leer_corriente():
    """Corriente en amperios (positiva con potencia positiva)."""
    return SENTIDO_CORRIENTE * (voltaje_sensor() - v_cero) / (SENSIBILIDAD * escala_vcc)

# ---------- Lectura no bloqueante de la terminal ----------
sondeo = select.poll()
sondeo.register(sys.stdin, select.POLLIN)

def leer_comando():
    if sondeo.poll(0):
        linea = sys.stdin.readline().strip()
        try:
            return float(linea)
        except ValueError:
            print("Escribe un número entre -100 y 100")
    return None

# ---------- Programa principal ----------
print("Escribe una potencia (-100 a 100) y presiona Enter. 0 = parar.")

potencia_objetivo = 0
potencia_actual = 0
cuenta_anterior = leer_contador()
t_anterior = time.ticks_ms()

print("potencia_esperada, potencia_real, rpm, corriente")

try:
    while True:
        comando = leer_comando()
        if comando is not None:
            potencia_objetivo = max(-100, min(100, comando))

        # Rampa suave hacia la potencia pedida
        if potencia_actual < potencia_objetivo:
            potencia_actual = min(potencia_actual + PASO_RAMPA, potencia_objetivo)
        elif potencia_actual > potencia_objetivo:
            potencia_actual = max(potencia_actual - PASO_RAMPA, potencia_objetivo)
        mover_motor(potencia_actual)

        # Espera descontando lo que tarda la lectura de corriente,
        # para que el periodo siga siendo de ~TS_MS
        time.sleep_ms(max(0, TS_MS - t_lectura_ms))
        corriente = leer_corriente()

        # Cálculo de RPM
        ahora = time.ticks_ms()
        dt = time.ticks_diff(ahora, t_anterior) / 1000
        t_anterior = ahora
        cuenta = leer_contador()
        rpm = (cuenta - cuenta_anterior) / PULSOS_POR_VUELTA / dt * 60
        cuenta_anterior = cuenta

        print(f"{potencia_objetivo:.1f}, {potencia_actual:.1f}, {rpm:.1f}, {corriente:.2f}")
        
finally:
    mover_motor(0)
    rpwm.deinit()
    lpwm.deinit()